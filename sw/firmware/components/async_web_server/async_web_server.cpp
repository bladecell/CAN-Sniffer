#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>

#include <cstdio>

#include <new>
#include "async_web_server.hpp"
#include "heap_admission.hpp"
#include "log_gate.hpp"
#include "header_deadline.hpp"
#include "socket_reclaim.hpp"
#include "ws_broadcast_dispatch.hpp"
#include "ws_session.hpp"

#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "lwip/sys.h"
#include "esp_timer.h"

static const char* TAG = "ASYNC_WEB_SERVER";

// The one WebSocket client that receives frames. Written in the HTTPD task, read by it and by stop().
static std::atomic<int> wsActiveFd{-1};
// Guards the PID frame ring in the dispatcher: a few dozen bytes copied per hold.
static portMUX_TYPE wsLowLock = portMUX_INITIALIZER_UNLOCKED;

// A peer that went away fails every send until its socket closes: one line per 5 s, not one per frame.
static LogGate& sendFailLogGate()
{
    static LogGate gate(5000);
    return gate;
}

// Set by start() from Config; read in the httpd task by the backend.
static bool (*bulkSubscribedFn)(int fd) = nullptr;

// Per-socket state for the reclaim rule (socket_reclaim.hpp), indexed by fd. httpd task only, except sockBusy, which a
// worker clears when its request completes, and openSockets, which a worker reads.
static std::atomic<bool> sockBusy[FD_SETSIZE];
static bool              sockClosing[FD_SETSIZE];
static bool              sockServed[FD_SETSIZE];
static uint32_t          sockLastUseMs[FD_SETSIZE];
static uint32_t          sockHeadStartMs[FD_SETSIZE];  // header_deadline.hpp; 0 = no request head in progress
static std::atomic<int>  openSockets{0};
static std::atomic<bool> reclaimQueued{false};  // at most one reclaim job in httpd's small control queue
static constexpr uint64_t kReclaimRetryUs = 1000ULL * 1000;

static bool validFd(int fd) { return fd >= 0 && fd < FD_SETSIZE; }
static uint32_t nowMs() { return static_cast<uint32_t>(esp_timer_get_time() / 1000); }

static LogGate& reclaimLogGate()
{
    static LogGate gate(5000);
    return gate;
}

// True when a send to `fd` would not block: lwIP reports a TCP socket writable only with more free send buffer
// (TCP_SNDLOWAT) than the largest frame sent here.
static bool socketWritable(int fd)
{
    if (fd < 0 || fd >= FD_SETSIZE) { return false; }
    fd_set writeSet;
    FD_ZERO(&writeSet);
    FD_SET(fd, &writeSet);
    timeval noWait = {};
    return select(fd + 1, nullptr, &writeSet, nullptr, &noWait) == 1;
}

struct WsBroadcastBackend
{
    httpd_handle_t* server;

    // Frame copies only go to httpd_queue_work and send(); no ISR or cache-off code touches them, so PSRAM first
    // (internal RAM is the scarce pool, card 0230). Without PSRAM the second choice is internal.
    void* allocate(size_t size)
    {
        return heap_caps_malloc_prefer(size, 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    void release(void* ptr) { heap_caps_free(ptr); }
    bool queue(void (*callback)(void*), void* arg)
    {
        return httpd_queue_work(*server, callback, arg) == ESP_OK;
    }
    void lock() { taskENTER_CRITICAL(&wsLowLock); }
    void unlock() { taskEXIT_CRITICAL(&wsLowLock); }
    int active() { return wsActiveFd.load(); }
    bool ready(int fd) { return httpd_ws_get_fd_info(*server, fd) == HTTPD_WS_CLIENT_WEBSOCKET; }
    bool writable(int fd) { return socketWritable(fd); }
    bool subscribed(int fd) { return bulkSubscribedFn != nullptr && bulkSubscribedFn(fd); }
    uint32_t nowMs() { return static_cast<uint32_t>(esp_timer_get_time() / 1000); }
    bool send(int fd, uint8_t* payload, size_t len)
    {
        httpd_ws_frame_t frame = {};
        frame.final = true;
        frame.type = HTTPD_WS_TYPE_BINARY;
        frame.payload = payload;
        frame.len = len;
        const esp_err_t err = httpd_ws_send_frame_async(*server, fd, &frame);
        if (err != ESP_OK)
        {
            uint32_t suppressed = 0;
            if (sendFailLogGate().allow(nowMs(), suppressed))
            {
                ESP_LOGW(TAG, "WS send to #%d failed: %s (%u more in the last interval)", fd, esp_err_to_name(err),
                         static_cast<unsigned>(suppressed));
            }
            return false;
        }
        // HTTPD counts only received requests as use. Without this a WebSocket that mostly listens becomes the least
        // recently used session and is purged when the socket table fills.
        (void)httpd_sess_update_lru_counter(*server, fd);
        return true;
    }
    void evict(int fd)
    {
        ESP_LOGW(TAG, "WS client #%d cannot take frames for %u ms, closing", fd,
                 static_cast<unsigned>(ws_broadcast::SendHealth::kEvictAfterMs));
        const esp_err_t err = httpd_sess_trigger_close(*server, fd);
        if (err != ESP_OK) { ESP_LOGW(TAG, "WS evict of #%d not queued: %s", fd, esp_err_to_name(err)); }
    }
};

static ws_broadcast::Dispatcher<WsBroadcastBackend> wsDispatcher;


// One line per 5 s however many broadcasts are refused; the count of swallowed ones rides on the next line.
static LogGate wsDropLogGate(5000);

static void logBroadcastDrop(ws_broadcast::Result result)
{
    uint32_t suppressed = 0;
    if (wsDropLogGate.allow(static_cast<uint32_t>(esp_timer_get_time() / 1000), suppressed))
    {
        ESP_LOGW(TAG, "WS broadcast dropped: %u (%u more in the last interval)", static_cast<unsigned>(result),
                 static_cast<unsigned>(suppressed));
    }
}

esp_err_t AsyncWebServer::sendError(httpd_req_t* req, int status, const char* reason, const char* code,
                                    uint32_t retryAfterS)
{
    status = http_error::errorStatus(status);
    char body[http_error::kBodyMax];
    if (http_error::buildBody(body, sizeof(body), status, reason, code) == 0)
    {
        return ESP_ERR_INVALID_SIZE;
    }

    esp_err_t err = httpd_resp_set_status(req, http_error::statusLine(status));
    if (err == ESP_OK)
    {
        err = httpd_resp_set_type(req, "application/json");
    }
    if (err == ESP_OK)
    {
        err = httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    }
    char retryBuf[12];
    if (retryAfterS == 0)
    {
        retryAfterS = http_error::retryAfterS(status);
    }
    if (err == ESP_OK && retryAfterS != 0)
    {
        (void)snprintf(retryBuf, sizeof(retryBuf), "%u", static_cast<unsigned>(retryAfterS));
        err = httpd_resp_set_hdr(req, "Retry-After", retryBuf);  // retryBuf lives until the send below
    }
    return err == ESP_OK ? httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN) : err;
}

AsyncWebServer::AsyncWebServer() : server_(NULL), request_queue(NULL)
{
}

AsyncWebServer::~AsyncWebServer()
{
    stop();
}

esp_err_t AsyncWebServer::start(Config config)
{
    running_        = true;
    stoppedWorkers_ = 0;
    poisonsQueued_  = 0;
    failedWorkers_  = 0;
    readyWorkers_   = 0;

    shutdown_sem_ = xSemaphoreCreateCounting(config.async_worker_task_num, 0);
    if (!shutdown_sem_)
    {
        running_ = false;
        return ESP_ERR_NO_MEM;
    }

    worker_handles.reserve(config.async_worker_task_num);
    esp_err_t err = start_workers(config.async_worker_task_num, config.async_worker_stack_size,
                                  config.async_worker_task_priority, config.worker_core_id);
    if (err == ESP_OK && worker_handles.empty())
    {
        err = ESP_ERR_NO_MEM;
    }
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to start async workers: %s", esp_err_to_name(err));
        stop();  // frees the queue, semaphore and any worker that did start
        return err;
    }

    // Routes must not go live while a worker may still fail its semaphore check, or requests would queue for nobody.
    // worker_handles is complete here and not touched again until stop(). Bounded: 1 s, polled every 10 ms.
    for (int waited = 0; readyWorkers_.load() < worker_handles.size() && waited < 100; waited++)
    {
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    config.httpd_config.max_open_sockets = config.max_open_sockets;
    // No IDF LRU purge: with every HTTP socket busy it closes the WebSocket (WS-DROP). openSocket and the workers close
    // the oldest idle HTTP socket instead; with none idle a newcomer waits in the listen backlog.
    config.httpd_config.lru_purge_enable = false;
    config.httpd_config.open_fn          = &AsyncWebServer::openSocket;
    const esp_timer_create_args_t reclaimTimerArgs = {
        .callback              = [](void*) { getInstance().queueReclaim(); },
        .arg                   = nullptr,
        .dispatch_method       = ESP_TIMER_TASK,
        .name                  = "sock_reclaim",
        .skip_unhandled_events = true,
    };
    err = esp_timer_create(&reclaimTimerArgs, &reclaimTimer_);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to create socket reclaim timer: %s", esp_err_to_name(err));
        reclaimTimer_ = nullptr;
        stop();
        return err;
    }
    maxOpenSockets_ = config.max_open_sockets;
    openSockets.store(0);
    reclaimQueued.store(false);
    for (int fd = 0; fd < FD_SETSIZE; fd++)
    {
        sockBusy[fd].store(false);
        sockClosing[fd]   = false;
        sockServed[fd]    = false;
        sockLastUseMs[fd] = 0;
        sockHeadStartMs[fd] = 0;
    }
    config.httpd_config.stack_size       = 8192;

    max_requests_per_sec_ = config.max_requests_per_sec;
    socketClosedHook_     = config.on_socket_closed;
    requestFilter_        = config.request_filter;
    bulkSubscribedFn      = config.bulk_subscribed;
    config.httpd_config.close_fn = &AsyncWebServer::closeSocket;

    server_ = NULL;
    err     = httpd_start(&server_, &config.httpd_config);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to start server: %s", esp_err_to_name(err));
        server_ = NULL;
        stop();
        return err;
    }
    ESP_LOGI(TAG, "Server started successfully.");
    if (!wsDispatcher.start())
    {
        stop();
        return ESP_ERR_INVALID_STATE;
    }
    return ESP_OK;
}

esp_err_t AsyncWebServer::openSocket(httpd_handle_t server, int sockfd)
{
    if (validFd(sockfd))
    {
        sockBusy[sockfd].store(false);
        sockClosing[sockfd]   = false;
        sockServed[sockfd]    = false;
        sockLastUseMs[sockfd] = nowMs();
        sockHeadStartMs[sockfd] = 0;
        httpd_sess_set_recv_override(server, sockfd, &AsyncWebServer::recvWithHeadDeadline);
    }
    openSockets.fetch_add(1);
    getInstance().reclaimIfFull(sockfd);
    return ESP_OK;
}

// B27: httpd reads a request head in blocking blocks on its one task, and each received byte restarts the recv timeout,
// so a client trickling bytes would hold every other socket. Fail the socket once a head has been arriving for longer
// than header_deadline::kMaxHeadMs. Bodies (a worker reads them while the socket is busy) and WebSocket frames pass.
int AsyncWebServer::recvWithHeadDeadline(httpd_handle_t server, int sockfd, char* buf, size_t len, int flags)
{
    const int n = recv(sockfd, buf, len, flags);
    if (n < 0)
    {
        return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR ? HTTPD_SOCK_ERR_TIMEOUT : HTTPD_SOCK_ERR_FAIL;
    }
    if (!validFd(sockfd) || sockBusy[sockfd].load() || (flags & MSG_PEEK) != 0)
    {
        return n;
    }
    if (n > 0 && httpd_ws_get_fd_info(server, sockfd) != HTTPD_WS_CLIENT_WEBSOCKET &&
        header_deadline::expired(sockHeadStartMs[sockfd], true, nowMs()))
    {
        ESP_LOGW(TAG, "Request head on #%d too slow, closing", sockfd);
        return HTTPD_SOCK_ERR_FAIL;
    }
    return n;
}

// httpd task. Read side only: httpd then reads EOF and deletes the session through its normal close path, after the
// request in flight if one slipped in. Not httpd_sess_trigger_close (the queued delete does not re-check for a request
// that arrived meanwhile) and not SHUT_RDWR (lwIP's close path may wait in this task for unsent data).
void AsyncWebServer::reclaimIfFull(int newFd)
{
    int    fds[CONFIG_LWIP_MAX_SOCKETS];
    size_t count = maxOpenSockets_ < CONFIG_LWIP_MAX_SOCKETS ? maxOpenSockets_ : CONFIG_LWIP_MAX_SOCKETS;
    if (server_ == nullptr || count == 0 || httpd_get_client_list(server_, &count, fds) != ESP_OK)
    {
        return;
    }
    socket_reclaim::Slot slots[CONFIG_LWIP_MAX_SOCKETS];
    for (size_t i = 0; i < count; i++)
    {
        const int fd = fds[i];
        if (!validFd(fd))
        {
            slots[i] = {-1, false, false, false, 0, false};
            continue;
        }
        const bool ws = httpd_ws_get_fd_info(server_, fd) == HTTPD_WS_CLIENT_WEBSOCKET;
        slots[i]      = {fd, ws, sockBusy[fd].load(), sockClosing[fd], sockLastUseMs[fd], sockServed[fd]};
    }
    const int victim = socket_reclaim::pickVictim(slots, count, maxOpenSockets_, newFd, nowMs());
    if (victim < 0)
    {
        // Full with nothing to close yet: look again shortly, since a full table accepts nobody until a slot frees.
        if (count >= maxOpenSockets_ && reclaimTimer_ != nullptr && !esp_timer_is_active(reclaimTimer_))
        {
            (void)esp_timer_start_once(reclaimTimer_, kReclaimRetryUs);
        }
        return;
    }
    sockClosing[victim] = true;
    (void)shutdown(victim, SHUT_RD);
    uint32_t suppressed = 0;
    if (reclaimLogGate().allow(nowMs(), suppressed))
    {
        ESP_LOGI(TAG, "Socket table full, closed idle #%d (%u more in the last interval)", victim,
                 static_cast<unsigned>(suppressed));
    }
}

void AsyncWebServer::reclaimWork(void*)
{
    reclaimQueued.store(false);
    getInstance().reclaimIfFull(-1);
}

void AsyncWebServer::queueReclaim()
{
    if (server_ != nullptr && !reclaimQueued.exchange(true) &&
        httpd_queue_work(server_, &AsyncWebServer::reclaimWork, nullptr) != ESP_OK)
    {
        reclaimQueued.store(false);
    }
}

// httpd close_fn replaces the default close(), so it must close the socket itself.
void AsyncWebServer::closeSocket(httpd_handle_t, int sockfd)
{
    close(sockfd);
    if (validFd(sockfd))
    {
        sockBusy[sockfd].store(false);
        sockClosing[sockfd] = false;
    }
    if (openSockets.load() > 0)
    {
        openSockets.fetch_sub(1);
    }
    AsyncWebServer& self = getInstance();
    if (self.socketClosedHook_ != nullptr)
    {
        self.socketClosedHook_(sockfd);
    }
}

esp_err_t AsyncWebServer::stop()
{
    wsDispatcher.stop();
    wsActiveFd.store(-1);
    running_ = false;

    // Drain workers FIRST, while the server is still alive, so their request
    // data stays valid. Each worker exits after the poison pill (or when the
    // current request finishes) and gives shutdown_sem_ exactly once.
    // running_ stays false after a timed-out stop on purpose: the server is draining, new requests get 503 and the
    // supervisor either retries stop() or restarts. One pill per worker over all attempts, so a retry queues none twice.
    if (request_queue)
    {
        AsyncRequest poison = {};
        while (poisonsQueued_ < worker_handles.size() &&
               xQueueSend(request_queue, &poison, pdMS_TO_TICKS(100)) == pdTRUE)
        {
            poisonsQueued_++;
        }
    }

    // Bounded: a worker stuck in a handler must not hang the caller (the supervisor retries and caps its attempts).
    // Nothing is freed on timeout; calling stop() again waits for the workers that are still running.
    if (shutdown_sem_)
    {
        const int64_t deadline = esp_timer_get_time() + STOP_WAIT_US;
        while (stoppedWorkers_ < worker_handles.size())
        {
            const int64_t left = deadline - esp_timer_get_time();
            if (left <= 0 || xSemaphoreTake(shutdown_sem_, pdMS_TO_TICKS(left / 1000)) != pdTRUE)
            {
                ESP_LOGE(TAG, "%u of %u async workers still busy, server not stopped",
                         static_cast<unsigned>(worker_handles.size() - stoppedWorkers_),
                         static_cast<unsigned>(worker_handles.size()));
                return ESP_ERR_TIMEOUT;
            }
            stoppedWorkers_++;
        }
    }

    // Workers leave on the poison pill or when running_ drops, so requests may still sit in the queue (ASYNC-2).
    // Answer each with 503 and release it, while httpd is still alive.
    drainQueue();

    // Admission covers producers still submitting as well as queued callbacks.
    // Keep HTTPD and server_ alive until every accepted payload has been freed.
    const int64_t wsDeadline = esp_timer_get_time() + STOP_WAIT_US;
    while (wsDispatcher.pending() != 0)
    {
        if (esp_timer_get_time() >= wsDeadline)
        {
            ESP_LOGE(TAG, "WS broadcasts still draining, server not stopped");
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    // The reclaim timer queues httpd work: gone before httpd is. Bounded wait for a callback already running.
    if (reclaimTimer_ != nullptr)
    {
        if (esp_timer_stop_blocking(reclaimTimer_, pdMS_TO_TICKS(500)) != ESP_OK)
        {
            ESP_LOGE(TAG, "Socket reclaim timer callback still running, server not stopped");
            return ESP_ERR_TIMEOUT;
        }
        (void)esp_timer_delete(reclaimTimer_);
        reclaimTimer_ = nullptr;
    }

    // Now safe to stop the httpd server: no worker is touching its data.
    if (server_)
    {
        httpd_stop(server_);
        server_ = NULL;
    }

    worker_handles.clear();
    stoppedWorkers_ = 0;
    poisonsQueued_  = 0;

    if (shutdown_sem_)
    {
        vSemaphoreDelete(shutdown_sem_);
        shutdown_sem_ = NULL;
    }
    if (request_queue)
    {
        vQueueDelete(request_queue);
        request_queue = NULL;
    }

    for (RouteContext* ctx : route_contexts)
    {
        delete ctx;
    }
    route_contexts.clear();

    return ESP_OK;
}

// Caller guarantees no worker is running. Poison pills have no request and are discarded.
void AsyncWebServer::drainQueue()
{
    if (!request_queue)
    {
        return;
    }
    AsyncRequest job;
    while (xQueueReceive(request_queue, &job, 0) == pdTRUE)
    {
        if (job.req == nullptr)
        {
            continue;
        }
        sendError(job.req, 503, "Server is shutting down", http_error::kShuttingDown);
        httpd_req_async_handler_complete(job.req);
    }
}

esp_err_t AsyncWebServer::registerRoute(const char* uri, httpd_method_t method, AsyncHandler func, void* arg)
{
    // 1. Allocate memory to hold the function pointer
    RouteContext* ctx = new (std::nothrow) RouteContext;
    if (!ctx)
    {
        ESP_LOGE(TAG, "Out of memory registering %s", uri);
        return ESP_ERR_NO_MEM;
    }
    ctx->handler      = func;
    ctx->arg          = arg;

    httpd_uri_t http_uri = {};
    http_uri.uri         = uri;
    http_uri.method      = method;
    http_uri.handler     = async_handler;  // Point to our static shim (see below)
    http_uri.user_ctx    = ctx;            // Store our context here

    esp_err_t err = httpd_register_uri_handler(server_, &http_uri);
    if (err != ESP_OK)
    {
        delete ctx;
        ESP_LOGE(TAG, "Failed to register handler for %s", uri);
        return err;
    }
    route_contexts.push_back(ctx);
    return ESP_OK;
}

esp_err_t AsyncWebServer::async_handler(httpd_req_t* req)
{
    ESP_LOGD(TAG, "%s uri: %s", get_method_str(req->method), req->uri);

    AsyncWebServer& self = AsyncWebServer::getInstance();
    const int       fd   = httpd_req_to_sockfd(req);
    if (validFd(fd))
    {
        sockLastUseMs[fd] = nowMs();
        sockServed[fd]    = true;
        sockHeadStartMs[fd] = 0;  // the head is complete
    }

    // First netconn call of this thread allocates its lwIP semaphore from internal RAM; NULL there crashes inside IDF.
    if (!heap_admission::threadSemReady(sys_thread_sem_get))
    {
        ESP_LOGE(TAG, "httpd task: no lwIP thread semaphore, internal RAM exhausted");
        sendError(req, 503, "Low memory, retry shortly", http_error::kBusy, heap_admission::kRetryAfterS);
        return ESP_OK;
    }
    const size_t internalFree = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    if (!heap_admission::admit(internalFree, req->uri))
    {
        ESP_LOGW(TAG, "Low internal RAM (%u B free), refusing %s", static_cast<unsigned>(internalFree), req->uri);
        sendError(req, 503, "Low memory, retry shortly", http_error::kBusy, heap_admission::kRetryAfterS);
        return ESP_OK;
    }

    if (self.requestFilter_ != nullptr && !self.requestFilter_(req, static_cast<RouteContext*>(req->user_ctx)->arg))
    {
        return ESP_OK;  // the filter answered
    }

    // add to the async request queue
    if (self.queue_request(req) == ESP_OK)
    {
        return ESP_OK;
    }
    else
    {
        ESP_LOGW(TAG, "Server overload, dropping request to %s", req->uri);
        sendError(req, 503, "Server busy, no background workers available", http_error::kBusy);
        return ESP_OK;
    }
}

esp_err_t AsyncWebServer::queue_request(httpd_req_t* req)
{
    if (running_ && heap_admission::allWorkersDown(failedWorkers_.load(), worker_handles.size()))
    {
        sendError(req, 503, "No request workers available", http_error::kBusy, heap_admission::kRetryAfterS);
        return ESP_OK;
    }
    if (!running_)
    {
        // Server is stopping; reject new work synchronously instead of detaching it.
        sendError(req, 503, "Server is shutting down", http_error::kShuttingDown);
        return ESP_OK;
    }

    httpd_req_t* copy = NULL;

    // 1. Detach the request first
    if (httpd_req_async_handler_begin(req, &copy) != ESP_OK)
    {
        return ESP_FAIL;
    }

    int64_t now = esp_timer_get_time();
    if (now - window_start_us_ >= 1000000)
    {
        window_start_us_       = now;
        req_count_this_window_ = 0;
    }
    req_count_this_window_++;

    if (req_count_this_window_ > max_requests_per_sec_)
    {
        ESP_LOGW(TAG, "Rate limit exceeded, uri=%s", copy->uri);
        sendError(copy, 429, "Rate limit exceeded", http_error::kRateLimited);
        httpd_req_async_handler_complete(copy);
        return ESP_OK;
    }

    RouteContext* ctx = (RouteContext*)req->user_ctx;

    AsyncRequest job;
    job.req           = copy;
    job.handler       = ctx->handler;
    job.arg           = ctx->arg;
    job.start_time_us = esp_timer_get_time();

    // 2. Let the FreeRTOS Queue act as the gatekeeper. Busy before the send: a worker may finish it at once.
    const int fd = httpd_req_to_sockfd(copy);
    if (validFd(fd))
    {
        sockBusy[fd].store(true);
    }
    if (xQueueSend(request_queue, &job, 0) != pdTRUE)
    {
        if (validFd(fd))
        {
            sockBusy[fd].store(false);
        }
        ESP_LOGW(TAG, "Server busy, internal queue full.");
        sendError(copy, 503, "Server busy", http_error::kBusy);
        httpd_req_async_handler_complete(copy);
        return ESP_OK;
    }

    return ESP_OK;
}

// each worker thread loops forever, processing requests
void AsyncWebServer::worker_task()
{
    AsyncRequest async_req;

    // Same NULL as the httpd task: a worker without its semaphore must not touch sockets. Leave; stop() still counts it.
    const bool semOk = heap_admission::threadSemReady(sys_thread_sem_get);
    if (!semOk)
    {
        ESP_LOGE(TAG, "async worker exits: no lwIP thread semaphore (internal RAM exhausted)");
        failedWorkers_.fetch_add(1);
    }
    readyWorkers_.fetch_add(1);

    while (semOk && running_)
    {
        if (xQueueReceive(request_queue, &async_req, portMAX_DELAY) != pdTRUE)
        {
            continue;
        }

        if (!async_req.handler && !async_req.req)
        {
            break;  // poison pill — exit loop
        }

        if (async_req.handler && async_req.req)
        {
            char uri_buf[128];
            strlcpy(uri_buf, async_req.req->uri, sizeof(uri_buf));
            const int fd = httpd_req_to_sockfd(async_req.req);

            if (async_req.handler(async_req.req, async_req.arg) == kAbortResponse)
            {
                // The detached request still owns the session. Shutdown now; HTTPD will
                // retire it normally after completion, without a queued close by fd.
                const int ownedFd = httpd_req_to_sockfd(async_req.req);
                if (ownedFd >= 0 && shutdown(ownedFd, SHUT_RDWR) != 0 && errno != ENOTCONN)
                {
                    ESP_LOGW(TAG, "Failed to shut down incomplete response: errno %d", errno);
                }
            }

            int64_t duration_us = esp_timer_get_time() - async_req.start_time_us;
            ESP_LOGI(TAG, "%s processed in %.2f ms", uri_buf, duration_us / 1000.0f);

            // Idle before complete: the reply is sent, and once complete runs httpd may start this socket's next
            // keep-alive request, whose busy mark a later clear would wipe.
            if (validFd(fd))
            {
                sockBusy[fd].store(false);
            }
            if (async_req.req->aux != NULL)
            {
                esp_err_t err = httpd_req_async_handler_complete(async_req.req);
                if (err != ESP_OK)
                {
                    ESP_LOGE(TAG, "failed to complete async req: %s", esp_err_to_name(err));
                }
            }
            else
            {
                ESP_LOGW(TAG, "Request already closed, skipping complete.");
            }
            // The socket is idle now; if the table is full, free a slot so a waiting connection can be accepted.
            if (openSockets.load() >= maxOpenSockets_)
            {
                queueReclaim();
            }
        }
    }

    xSemaphoreGive(shutdown_sem_);
    vTaskDelete(NULL);
}

size_t AsyncWebServer::revive_workers()
{
    size_t created = 0;
    for (size_t n = failedWorkers_.load(); n > 0 && running_; n--)
    {
        // The dead worker left one give on shutdown_sem_; take it back so stop() counts only live workers.
        (void)xSemaphoreTake(shutdown_sem_, 0);
        failedWorkers_.fetch_sub(1);
        TaskHandle_t hdl = NULL;
        if (xTaskCreatePinnedToCore(worker_task_wrapper, "async_req_worker", workerStack_, this, workerPrio_, &hdl,
                                    workerCore_) != pdPASS)
        {
            failedWorkers_.fetch_add(1);
            (void)xSemaphoreGive(shutdown_sem_);
            ESP_LOGE(TAG, "Failed to restart async worker");
            break;
        }
        created++;
    }
    return created;
}

void AsyncWebServer::worker_task_wrapper(void* arg)
{
    AsyncWebServer* instance = (AsyncWebServer*)arg;
    instance->worker_task();
    vTaskDelete(NULL);  // defensive: worker_task() should already self-delete
}

// start worker threads
esp_err_t AsyncWebServer::start_workers(uint8_t num_workers, uint32_t stack_size, uint8_t priority, int core_id)
{
    workerStack_ = stack_size;
    workerPrio_  = priority;
    workerCore_  = core_id;
    // create queue
    uint8_t queue_depth = num_workers * 2;
    request_queue       = xQueueCreate(queue_depth, sizeof(AsyncWebServer::AsyncRequest));
    if (request_queue == NULL)
    {
        ESP_LOGE(TAG, "Failed to create request_queue");
        return ESP_FAIL;
    }

    // start worker tasks
    for (int i = 0; i < num_workers; i++)
    {
        TaskHandle_t hdl = NULL;

        BaseType_t created =
            xTaskCreatePinnedToCore(worker_task_wrapper, "async_req_worker", stack_size, this, priority, &hdl, core_id);

        if (created != pdPASS || hdl == NULL)
        {
            ESP_LOGE(TAG, "Failed to start async worker %d", i);
            continue;
        }

        worker_handles.push_back({hdl});
    }

    return ESP_OK;
}

const char* AsyncWebServer::get_method_str(int method)
{
    switch (method)
    {
        case HTTP_GET:
            return "GET";
        case HTTP_POST:
            return "POST";
        case HTTP_PUT:
            return "PUT";
        case HTTP_DELETE:
            return "DELETE";
        case HTTP_HEAD:
            return "HEAD";
        case HTTP_PATCH:
            return "PATCH";
        default:
            return "UNKNOWN";
    }
}

esp_err_t AsyncWebServer::registerSocketRoute(const char* uri, esp_err_t (*handler)(httpd_req_t* r), void* ctx,
                                              esp_err_t (*preHandshake)(httpd_req_t* r),
                                              esp_err_t (*postHandshake)(httpd_req_t* r))
{
    httpd_uri_t http_uri = {};

    http_uri.uri                      = uri;
    http_uri.method                   = HTTP_GET;
    http_uri.handler                  = handler;
    http_uri.user_ctx                 = ctx;
    http_uri.is_websocket             = true;
    http_uri.handle_ws_control_frames = true;
#ifdef CONFIG_HTTPD_WS_PRE_HANDSHAKE_CB_SUPPORT
    http_uri.ws_pre_handshake_cb = preHandshake;
#endif
#ifdef CONFIG_HTTPD_WS_POST_HANDSHAKE_CB_SUPPORT
    http_uri.ws_post_handshake_cb = postHandshake;
#endif

    esp_err_t err = httpd_register_uri_handler(server_, &http_uri);

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to register WS handler for %s", uri);
    }
    return err;
}

void AsyncWebServer::wsBroadcast(httpd_ws_frame_t* ws_pkt, bool low)
{
    if (!ws_pkt)
    {
        return;
    }
    const WsBroadcastBackend   backend{&server_};
    const ws_broadcast::Result result = low ? wsDispatcher.submitLow(backend, ws_pkt->payload, ws_pkt->len)
                                            : wsDispatcher.submit(backend, ws_pkt->payload, ws_pkt->len);
    if (result != ws_broadcast::Result::accepted && result != ws_broadcast::Result::stopped)
    {
        logBroadcastDrop(result);
    }
}

AsyncWebServer::WsSend AsyncWebServer::wsBroadcastBulk(const uint8_t* data, size_t len, uint16_t units, int targetFd)
{
    using Dispatcher = ws_broadcast::Dispatcher<WsBroadcastBackend>;
    const ws_broadcast::Result result =
        wsDispatcher.submit(WsBroadcastBackend{&server_}, data, len, Dispatcher::Class::bulk, units, targetFd);
    switch (result)
    {
        case ws_broadcast::Result::accepted:
            return WsSend::accepted;
        case ws_broadcast::Result::full:
            return WsSend::busy;  // expected under load: the caller keeps the data and retries
        case ws_broadcast::Result::stopped:
            return WsSend::dropped;
        default:
            logBroadcastDrop(result);
            return WsSend::dropped;
    }
}

uint32_t AsyncWebServer::takeBulkSkipped()
{
    return wsDispatcher.takeBulkSkipped();
}

void AsyncWebServer::setActiveWsClient(int fd)
{
    wsActiveFd.store(fd);
}

int AsyncWebServer::activeWsClient() const
{
    return wsActiveFd.load();
}

void AsyncWebServer::wsClose(int fd, uint16_t code)
{
    if (!server_ || fd < 0) { return; }
    uint8_t          payload[2];
    httpd_ws_frame_t frame = {};
    frame.final            = true;
    frame.type             = HTTPD_WS_TYPE_CLOSE;
    frame.len              = ws_session::closePayload(code, payload);
    frame.payload          = frame.len ? payload : nullptr;
    // Best effort. The socket stays open: closing it now with the peer's ping unread resets the connection and the
    // browser never sees the code. The peer echoes the close and httpd closes the socket then.
    if (socketWritable(fd)) { (void)httpd_ws_send_frame_async(server_, fd, &frame); }
}

#pragma once

#include <atomic>
#include <cstdint>
#include <limits>
#include <vector>

#include "esp_http_server.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "http_error.hpp"


class AsyncWebServer
{
public:
    AsyncWebServer();
    ~AsyncWebServer();

    struct Config
    {
        httpd_config_t httpd_config               = HTTPD_DEFAULT_CONFIG();
        uint8_t        async_worker_task_num      = 5;
        uint8_t        max_open_sockets           = 5;
        uint8_t        async_worker_task_priority = 5;
        uint32_t       async_worker_stack_size    = 8192;
        int            worker_core_id             = tskNO_AFFINITY;
        uint32_t       max_requests_per_sec       = 50;
        // Called from the httpd task for every socket that closes, clean or not (peer reset, timeout, idle reclaim),
        // after the socket is closed. Lets callers drop per-connection state. Must not block.
        void (*on_socket_closed)(int fd) = nullptr;
        // Runs in the httpd task for every REST request, before the rate limit and before the request is queued.
        // `routeArg` is the arg given to registerRoute(). Return false after answering the request itself (sendError);
        // the request is then dropped. Must not block: it delays every socket.
        bool (*request_filter)(httpd_req_t* req, void* routeArg) = nullptr;
        // Bulk broadcasts (wsBroadcastBulk) go only to sockets for which this returns true. Runs in the httpd task, like
        // on_socket_closed, so state both callbacks share needs no lock. Null: no socket is subscribed.
        bool (*bulk_subscribed)(int fd) = nullptr;
    };

    static AsyncWebServer& getInstance()
    {
        static AsyncWebServer instance;
        return instance;
    }

    using AsyncHandler = esp_err_t (*)(httpd_req_t* req, void* arg);

    // Return only from a worker handler that has attempted an incomplete response.
    static constexpr esp_err_t kAbortResponse = std::numeric_limits<esp_err_t>::min();

    struct AsyncRequest
    {
        AsyncHandler handler;
        httpd_req_t* req;
        void*        arg;
        int64_t      start_time_us;
    };

    struct RouteContext
    {
        AsyncHandler handler;
        void*        arg;
    };

    static const char* get_method_str(int method);

    // The one way to answer an error: valid reason phrase, Content-Type application/json, body
    // {"status":"error","reason","code"} (http_error.hpp), Retry-After for 429/503. A null reason or code uses the
    // status default; retryAfterS 0 uses the status default too. Works on detached async requests as well.
    static esp_err_t sendError(httpd_req_t* req, int status, const char* reason = nullptr, const char* code = nullptr,
                               uint32_t retryAfterS = 0);

    esp_err_t        queue_request(httpd_req_t* req);
    static esp_err_t async_handler(httpd_req_t* req);

    esp_err_t start(Config config);
    // Waits at most STOP_WAIT_US for the workers. ESP_ERR_TIMEOUT: a worker is still in a handler, nothing was freed and
    // the server keeps running; call again later.
    esp_err_t stop();
    // Workers that exited at start-up because lwIP had no memory for their thread semaphore. While every worker is gone
    // REST requests get 503. revive_workers() starts a replacement for each (the new ones check again) and returns how
    // many tasks it created. Call from one task at a time (the supervisor's 60 s tick); never from the httpd task.
    size_t failed_workers() const { return failedWorkers_.load(); }
    size_t revive_workers();
    // Registration failures (no memory, httpd table full) are returned so start-up can fail instead of booting with a hole.
    esp_err_t registerRoute(const char* uri, httpd_method_t method, AsyncHandler func, void* arg);

    // IDF never calls `handler` for the upgrade GET, only for frames. `preHandshake` runs before the 101 response (return
    // non-OK to refuse and close), `postHandshake` right after it. Both need CONFIG_HTTPD_WS_{PRE,POST}_HANDSHAKE_CB_SUPPORT.
    esp_err_t registerSocketRoute(const char* uri, esp_err_t (*handler)(httpd_req_t* r), void* ctx = NULL,
                                  esp_err_t (*preHandshake)(httpd_req_t* r)  = nullptr,
                                  esp_err_t (*postHandshake)(httpd_req_t* r) = nullptr);

    // Queues a frame for the active WebSocket client (normal broadcast, up to 125 bytes). `low`: a PID update (at most
    // 32 bytes). PID updates wait in their own buffer and cannot push a status frame out. Best effort: dropped (and
    // logged at most every 5 s) when the budget is spent.
    void wsBroadcast(httpd_ws_frame_t* ws_pkt, bool low = false);

    // Bulk broadcast for the raw CAN stream: up to 257 bytes, one pending slot of its own (status and PID updates keep
    // theirs), and a client whose socket has no room is skipped instead of blocking the HTTP task. `units` (frames in the
    // payload) is added to takeBulkSkipped() when the client was skipped. busy: no slot now, retry later and keep the data.
    enum class WsSend { accepted, busy, dropped };
    // `targetFd` >= 0 sends to that socket only (a reply to one requester), whether subscribed or not, and only while it
    // is the active client; -1 sends to the active client if it is subscribed (Config::bulk_subscribed).
    WsSend   wsBroadcastBulk(const uint8_t* data, size_t len, uint16_t units, int targetFd = -1);
    // Units of bulk broadcasts that found the client unable to take them, since the last call.
    uint32_t takeBulkSkipped();

    // The one WebSocket client that receives frames, -1 for none.
    void setActiveWsClient(int fd);
    int  activeWsClient() const;
    // Sends a close frame with `code` (ws_session.hpp) if the socket can take it now, then closes the session.
    // HTTPD task only.
    void wsClose(int fd, uint16_t code);

    struct WorkerHandle
    {
        TaskHandle_t task;
    };

private:
    AsyncWebServer(const AsyncWebServer&)            = delete;
    AsyncWebServer& operator=(const AsyncWebServer&) = delete;

    httpd_handle_t server_;

    static constexpr int64_t STOP_WAIT_US = 3LL * 1000 * 1000;

    volatile bool     running_      = false;
    std::atomic<size_t> failedWorkers_{0};  // workers that left at start-up for want of an lwIP thread semaphore
    std::atomic<size_t> readyWorkers_{0};   // workers that finished the semaphore check, either way
    uint32_t          workerStack_ = 0;
    uint8_t           workerPrio_  = 0;
    int               workerCore_  = tskNO_AFFINITY;
    size_t            poisonsQueued_  = 0;  // poison pills queued since start(), at most one per worker
    size_t            stoppedWorkers_ = 0;  // workers that gave shutdown_sem_ since start()
    SemaphoreHandle_t shutdown_sem_ = NULL;

    // Async requests are queued here while they wait to
    // be processed by the workers
    QueueHandle_t request_queue;
    // Each worker has its own thread
    std::vector<WorkerHandle>  worker_handles;
    std::vector<RouteContext*> route_contexts;

    esp_err_t   start_workers(uint8_t num_workers, uint32_t stack_size, uint8_t priority, int core_id);
    void        drainQueue();
    void        worker_task();
    static void worker_task_wrapper(void* arg);

    void (*socketClosedHook_)(int fd) = nullptr;
    bool (*requestFilter_)(httpd_req_t* req, void* routeArg) = nullptr;
    static void closeSocket(httpd_handle_t hd, int sockfd);
    // Full socket table: close the oldest idle HTTP socket, never the WebSocket or a busy one (socket_reclaim.hpp).
    static esp_err_t openSocket(httpd_handle_t hd, int sockfd);
    // Fails a socket whose request head trickles in (header_deadline.hpp, B27).
    static int recvWithHeadDeadline(httpd_handle_t hd, int sockfd, char* buf, size_t len, int flags);
    static void      reclaimWork(void* arg);
    void             reclaimIfFull(int newFd);
    void             queueReclaim();  // any task; at most one reclaim job waits in httpd's control queue
    uint8_t          maxOpenSockets_ = 0;
    // One-shot retry while the table is full and nothing can be reclaimed yet (all busy, or fresh connections inside
    // their grace). Without it, sockets that never send keep a full table full: httpd stops accepting while full.
    esp_timer_handle_t reclaimTimer_ = nullptr;

    uint32_t max_requests_per_sec_  = 50;
    uint32_t req_count_this_window_ = 0;
    int64_t  window_start_us_       = 0;
};

#include "ota.hpp"

#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <cstring>
#include <mutex>

#include "esp_app_desc.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace ota
{
static const char* TAG = "ota";

namespace
{
constexpr size_t kBufferMin = 512;
constexpr size_t kBufferMax = 32768;

struct Instance
{
  Config                 cfgBuf[2];  // init writes the idle one, then publishes it: a handler never sees a half-written Config
  std::atomic<int>       cfgIdx{0};
  const Config&          cfg() const { return cfgBuf[cfgIdx.load()]; }
  std::atomic<bool>      up{false};
  Gate                   gate;
  Progress               progress;
  char                   project[33];
  char                   running[33];
  uint16_t               chipId = 0;
  const esp_partition_t* www[2] = {nullptr, nullptr};
  std::mutex             mx;  // guards active
  Active                 active;
  char                   uri[3][64];
  httpd_uri_t            routes[3];
};

Instance& inst()
{
  static Instance i;
  return i;
}

void copyText(char* dst, size_t cap, const char* src)
{
  const size_t n = strnlen(src, cap - 1);
  memcpy(dst, src, n);
  dst[n] = '\0';
}

// ---------------------------------------------------------------- web slots

int slotRead(void* ctx, int slot, size_t off, uint8_t* buf, size_t len)
{
  auto* i = static_cast<Instance*>(ctx);
  if (slot < 0 || slot > 1 || i->www[slot] == nullptr) { return -1; }
  return esp_partition_read(i->www[slot], off, buf, len) == ESP_OK ? 0 : -1;
}

// Caller holds no lock; the CRC pass reads at most one slot's payload.
Active scanWww(Instance& i)
{
  uint8_t   scratch[1024];
  SlotReader r{&i, slotRead, {i.www[0] != nullptr ? i.www[0]->size : 0, i.www[1] != nullptr ? i.www[1]->size : 0}};
  WebPolicy  pol{i.project, i.cfg().fwApi};
  return scanSlots(r, pol, scratch, sizeof(scratch));
}

bool wwwConfigured(const Instance& i) { return i.www[0] != nullptr && i.www[1] != nullptr; }

void findWww(Instance& i)
{
  i.www[0] = i.www[1] = nullptr;
  const char* prefix = i.cfg().wwwPartitionPrefix;
  if (prefix == nullptr || prefix[0] == '\0') { return; }
  for (int s = 0; s < 2; ++s)
  {
    char label[17];  // partition labels are at most 16 characters
    if (snprintf(label, sizeof(label), "%s_%d", prefix, s) >= static_cast<int>(sizeof(label))) { return; }
    i.www[s] = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, label);
  }
  if (!wwwConfigured(i)) { i.www[0] = i.www[1] = nullptr; }
}

// ---------------------------------------------------------------- receive operations

struct Run
{
  Instance*              inst;
  httpd_req_t*           req;
  const esp_partition_t* fwPart = nullptr;
  esp_ota_handle_t       fwHandle = 0;
  int                    slot = -1;
  uint32_t               seq = 0;
};

int opRecv(void* c, uint8_t* buf, size_t len)
{
  auto*     r = static_cast<Run*>(c);
  const int n = httpd_req_recv(r->req, reinterpret_cast<char*>(buf), len);
  if (n > 0) { return n; }
  return n == HTTPD_SOCK_ERR_TIMEOUT ? 0 : -1;
}

int64_t opNow(void*) { return esp_timer_get_time() / 1000; }

Verdict opVerify(void* c, const ImageInfo& info, const char** why)
{
  Instance* i = static_cast<Run*>(c)->inst;
  if (i->cfg().verify == nullptr) { return Verdict::Ok; }
  return i->cfg().verify(i->cfg().ctx, info, why);
}

int opFwBegin(void* c, size_t size)
{
  auto* r = static_cast<Run*>(c);
  r->fwPart = esp_ota_get_next_update_partition(nullptr);
  if (r->fwPart == nullptr) { return 1; }
  const esp_err_t e = esp_ota_begin(r->fwPart, size, &r->fwHandle);
  if (e != ESP_OK)
  {
    ESP_LOGE(TAG, "esp_ota_begin: %s", esp_err_to_name(e));
    return 2;
  }
  return 0;
}

int opFwWrite(void* c, const uint8_t* d, size_t n)
{
  const esp_err_t e = esp_ota_write(static_cast<Run*>(c)->fwHandle, d, n);
  if (e != ESP_OK) { ESP_LOGE(TAG, "esp_ota_write: %s", esp_err_to_name(e)); }
  return e == ESP_OK ? 0 : 2;
}

int opFwEnd(void* c)
{
  auto*           r = static_cast<Run*>(c);
  const esp_err_t e = esp_ota_end(r->fwHandle);
  if (e != ESP_OK)
  {
    ESP_LOGE(TAG, "esp_ota_end: %s", esp_err_to_name(e));
    return e == ESP_ERR_OTA_VALIDATE_FAILED ? 1 : 2;
  }
  const esp_err_t b = esp_ota_set_boot_partition(r->fwPart);
  if (b != ESP_OK)
  {
    ESP_LOGE(TAG, "esp_ota_set_boot_partition: %s", esp_err_to_name(b));
    return 2;
  }
  return 0;
}

void opFwAbort(void* c) { (void)esp_ota_abort(static_cast<Run*>(c)->fwHandle); }

int opWwwBegin(void* c, size_t total, uint32_t* seq)
{
  auto*     r = static_cast<Run*>(c);
  Instance* i = r->inst;
  Active    a;
  {
    std::lock_guard<std::mutex> lock(i->mx);
    a = i->active;
  }
  r->slot = targetSlot(a);
  const esp_partition_t* part = i->www[r->slot];
  if (part == nullptr) { return 1; }
  r->seq = nextSeq(a);
  if (r->seq == 0 || total > part->size) { return 2; }
  const size_t sector = part->erase_size;
  const size_t span   = (total + sector - 1) / sector * sector;
  const esp_err_t e   = esp_partition_erase_range(part, 0, span);
  if (e != ESP_OK)
  {
    ESP_LOGE(TAG, "erase %s: %s", part->label, esp_err_to_name(e));
    return 2;
  }
  *seq = r->seq;
  return 0;
}

int opWwwWrite(void* c, size_t off, const uint8_t* d, size_t n)
{
  auto* r = static_cast<Run*>(c);
  return esp_partition_write(r->inst->www[r->slot], off, d, n) == ESP_OK ? 0 : 2;
}

// The sequence word is the last write. It is read back through the full scan, so the new slot only counts once the whole
// bundle verifies from flash.
int opWwwCommit(void* c, uint32_t seq)
{
  auto*     r = static_cast<Run*>(c);
  Instance* i = r->inst;
  uint8_t   word[4];
  wr32(word, seq);
  if (esp_partition_write(i->www[r->slot], kSeqOffset, word, sizeof(word)) != ESP_OK) { return 2; }
  const Active a = scanWww(*i);
  if (a.slot != r->slot || a.seq != seq)
  {
    ESP_LOGE(TAG, "web slot %d did not verify after commit", r->slot);
    return 2;
  }
  std::lock_guard<std::mutex> lock(i->mx);
  i->active = a;
  return 0;
}

void opWwwAbort(void*) {}  // the target slot keeps its sequence word erased, so it is never served

// ---------------------------------------------------------------- HTTP

const char* http_status(int status)
{
  switch (status)
  {
    case 202: return "202 Accepted";
    case 400: return "400 Bad Request";
    case 404: return "404 Not Found";
    case 408: return "408 Request Timeout";
    case 409: return "409 Conflict";
    case 413: return "413 Content Too Large";
    case 415: return "415 Unsupported Media Type";
    case 422: return "422 Unprocessable Entity";
    case 503: return "503 Service Unavailable";
    case 500: return "500 Internal Server Error";
    default: return "200 OK";
  }
}

esp_err_t sendError(httpd_req_t* req, Err e, const char* why = nullptr)
{
  const Http h = httpFor(e);
  if (h.status == 0) { return ESP_FAIL; }  // the client is gone
  char         body[kErrorBodyMax];
  const size_t n = errorBody(h, why, body, sizeof(body));
  (void)httpd_resp_set_status(req, http_status(h.status));
  (void)httpd_resp_set_type(req, "application/json");
  (void)httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  if (h.status == 408 || h.status == 500 || h.status == 422) { (void)httpd_resp_set_hdr(req, "Connection", "close"); }
  return httpd_resp_send(req, n > 0 ? body : "{\"status\":\"error\"}", n > 0 ? static_cast<ssize_t>(n) : HTTPD_RESP_USE_STRLEN);
}

esp_err_t sendJson(httpd_req_t* req, int status, const char* body, size_t n)
{
  (void)httpd_resp_set_status(req, http_status(status));
  (void)httpd_resp_set_type(req, "application/json");
  (void)httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, body, static_cast<ssize_t>(n));
}

// Restart once the reply has gone out. A trip that started during the upload is not cut: wait (at most 30 min) while the app
// says an update would not be allowed now, so the recorder finishes first. The new image is already the boot image.
void restartWhenSafe()
{
  const Config& c = inst().cfg();
  vTaskDelay(pdMS_TO_TICKS(c.rebootDelayMs));
  for (int waited = 0; waited < 1800 && c.mayStart != nullptr; ++waited)
  {
    const char* why = nullptr;
    if (c.mayStart(c.ctx, &why)) { break; }
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
  if (c.reboot != nullptr) { c.reboot(c.ctx); } else { esp_restart(); }
}

void rebootTask(void*)
{
  restartWhenSafe();
  vTaskDelete(nullptr);
}

esp_err_t handleUpload(httpd_req_t* req, Target target)
{
  Instance& i = inst();
  if (!i.up.load()) { return sendError(req, Err::Unavailable); }  // before init: no Config to read yet
  if (i.cfg().authorize == nullptr || !i.cfg().authorize(req, i.cfg().ctx)) { return ESP_OK; }  // it answered
  if (!i.gate.tryEnter()) { return sendError(req, Err::Busy); }
  // A successful update keeps the gate for good: until the restart no second upload can erase the slot just committed, and the
  // Rebooting progress stays latched.
  struct Leave
  {
    Gate& g;
    bool  keep = false;
    ~Leave()
    {
      if (!keep) { g.leave(); }
    }
  } leave{i.gate};

  if (!i.up.load()) { return sendError(req, Err::Unavailable); }
  if (target == Target::Www && !wwwConfigured(i)) { return sendError(req, Err::NotFound); }

  char       ct[64] = {};
  const size_t ctLen = httpd_req_get_hdr_value_len(req, "Content-Type");
  if (ctLen == 0 || ctLen >= sizeof(ct) || httpd_req_get_hdr_value_str(req, "Content-Type", ct, sizeof(ct)) != ESP_OK ||
      !contentTypeIsOctet(ct))
  {
    return sendError(req, Err::BadContentType);
  }
  if (req->content_len == 0) { return sendError(req, Err::BadLength); }
  if (req->content_len > 0xFFFFFFFFu) { return sendError(req, Err::TooLarge); }

  Policy pol{};
  pol.idleMs         = i.cfg().idleTimeoutMs;
  pol.totalMs        = i.cfg().totalTimeoutMs;
  pol.project        = i.project;
  pol.chipId         = i.chipId;
  pol.runningVersion = i.running;
  pol.fwApi          = i.cfg().fwApi;
  if (target == Target::Firmware)
  {
    const esp_partition_t* next = esp_ota_get_next_update_partition(nullptr);
    if (next == nullptr) { return sendError(req, Err::Unavailable); }
    pol.maxFirmware = i.cfg().maxImage != 0 ? std::min<size_t>(i.cfg().maxImage, next->size) : next->size;
  }
  else
  {
    pol.maxWww = std::min<size_t>(i.www[0]->size, i.www[1]->size);
  }

  const char* why = nullptr;
  if (i.cfg().mayStart != nullptr && !i.cfg().mayStart(i.cfg().ctx, &why)) { return sendError(req, Err::Refused, why); }

  uint8_t* buf = static_cast<uint8_t*>(heap_caps_malloc(i.cfg().bufferSize, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  if (buf == nullptr) { return sendError(req, Err::Unavailable); }

  if (i.cfg().onBegin != nullptr) { i.cfg().onBegin(i.cfg().ctx, target); }
  ESP_LOGI(TAG, "%s update, %u bytes", target == Target::Firmware ? "firmware" : "web", static_cast<unsigned>(req->content_len));

  Run run{&i, req};
  Ops ops;
  ops.ctx   = &run;
  ops.recv  = opRecv;
  ops.nowMs = opNow;
  ops.verify = opVerify;
  ops.fwBegin = opFwBegin; ops.fwWrite = opFwWrite; ops.fwEnd = opFwEnd; ops.fwAbort = opFwAbort;
  ops.wwwBegin = opWwwBegin; ops.wwwWrite = opWwwWrite; ops.wwwCommit = opWwwCommit; ops.wwwAbort = opWwwAbort;

  const Result res = receive(target, static_cast<uint32_t>(req->content_len), pol, ops, buf, i.cfg().bufferSize, i.progress);
  heap_caps_free(buf);
  if (i.cfg().onEnd != nullptr) { i.cfg().onEnd(i.cfg().ctx, target, res.err == Err::None); }

  if (res.err != Err::None)
  {
    ESP_LOGW(TAG, "update failed: %s", codeOf(res.err) != nullptr ? codeOf(res.err) : "client gone");
    return sendError(req, res.err, res.why);
  }

  leave.keep = true;
  const bool haveTask = xTaskCreate(rebootTask, "ota_reboot", 3072, nullptr, 5, nullptr) == pdPASS;
  static const char ok[] = "{\"status\":\"success\",\"state\":\"rebooting\"}";
  const esp_err_t sent = sendJson(req, 202, ok, sizeof(ok) - 1);
  if (!haveTask)
  {
    ESP_LOGE(TAG, "no task for the restart; restarting from the handler");
    restartWhenSafe();  // the sleep hold must not outlive a failed restart
  }
  return sent;
}

esp_err_t statusHandler(httpd_req_t* req)
{
  Instance& i = inst();
  if (!i.up.load()) { return sendError(req, Err::Unavailable); }
  if (i.cfg().authorize == nullptr || !i.cfg().authorize(req, i.cfg().ctx)) { return ESP_OK; }
  const Status st = status();
  char         body[200];
  const size_t n = statusJson(i.progress, st.pendingVerify, st.webValid ? st.webVersion : nullptr, body, sizeof(body));
  if (n == 0) { return sendError(req, Err::Unavailable); }
  return sendJson(req, 200, body, n);
}

esp_err_t routeFirmware(httpd_req_t* req) { return handleFirmware(req); }
esp_err_t routeWww(httpd_req_t* req) { return handleWww(req); }
esp_err_t routeStatus(httpd_req_t* req) { return handleStatus(req); }
}  // namespace

// ---------------------------------------------------------------- public API

esp_err_t init(const Config& config)
{
  Instance& i = inst();
  if (config.authorize == nullptr || config.bufferSize < kBufferMin || config.bufferSize > kBufferMax)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!i.gate.tryEnter()) { return ESP_ERR_INVALID_STATE; }  // an update (or another init) is running
  struct Leave
  {
    Gate& g;
    ~Leave() { g.leave(); }
  } leave{i.gate};
  if (i.up.load()) { return ESP_ERR_INVALID_STATE; }

  const int idle = 1 - i.cfgIdx.load();
  i.cfgBuf[idle] = config;
  i.cfgIdx.store(idle);  // handlers read it only after seeing up == true, set at the end
  const esp_app_desc_t* desc = esp_app_get_description();
  if (desc == nullptr) { return ESP_FAIL; }
  const char* project = config.projectName != nullptr ? config.projectName : desc->project_name;
  copyText(i.project, sizeof(i.project), project);
  copyText(i.running, sizeof(i.running), desc->version);

  const esp_partition_t* running = esp_ota_get_running_partition();
  uint8_t                head[24];
  if (running == nullptr) { return ESP_ERR_NOT_FOUND; }
  esp_err_t e = esp_partition_read(running, 0, head, sizeof(head));
  if (e != ESP_OK) { return e; }
  i.chipId = rd16(head + 12);

  findWww(i);
  {
    std::lock_guard<std::mutex> lock(i.mx);
    i.active = wwwConfigured(i) ? scanWww(i) : Active{};
  }
  if (wwwConfigured(i))
  {
    ESP_LOGI(TAG, "web slot %d active (seq %u)", i.active.slot, static_cast<unsigned>(i.active.seq));
  }
  i.progress.target = Target::None;
  i.progress.error  = Err::None;
  i.progress.bytes  = 0;
  i.progress.total  = 0;
  i.progress.state  = State::Idle;
  i.up = true;
  return ESP_OK;
}

esp_err_t deinit()
{
  Instance& i = inst();
  if (!i.gate.tryEnter()) { return ESP_ERR_INVALID_STATE; }
  i.up = false;
  i.gate.leave();
  return ESP_OK;
}

bool running() { return inst().up.load(); }

Status status()
{
  Instance& i = inst();
  Status    s{};
  s.state         = i.progress.state.load();
  s.target        = i.progress.target.load();
  s.bytes         = i.progress.bytes.load();
  s.total         = i.progress.total.load();
  s.error         = i.progress.error.load();
  s.pendingVerify = pendingVerify();
  std::lock_guard<std::mutex> lock(i.mx);
  s.webValid = i.active.slot >= 0;
  if (s.webValid) { memcpy(s.webVersion, i.active.version, sizeof(s.webVersion)); }
  return s;
}

esp_err_t markValid() { return esp_ota_mark_app_valid_cancel_rollback(); }

esp_err_t rollback() { return esp_ota_mark_app_invalid_rollback_and_reboot(); }

bool pendingVerify()
{
  const esp_partition_t* p = esp_ota_get_running_partition();
  esp_ota_img_states_t   st;
  return p != nullptr && esp_ota_get_state_partition(p, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY;
}

esp_err_t handleFirmware(httpd_req_t* req, void*)
{
  return handleUpload(req, Target::Firmware);
}
esp_err_t handleWww(httpd_req_t* req, void*) { return handleUpload(req, Target::Www); }
esp_err_t handleStatus(httpd_req_t* req, void*) { return statusHandler(req); }

esp_err_t registerRoutes(httpd_handle_t server)
{
  Instance& i = inst();
  if (server == nullptr || !i.up.load()) { return ESP_ERR_INVALID_STATE; }
  const char* prefix = i.cfg().routePrefix != nullptr ? i.cfg().routePrefix : "/api/v1/ota";
  const char* names[3]    = {"/firmware", "/www", "/status"};
  httpd_method_t methods[3] = {HTTP_POST, HTTP_POST, HTTP_GET};
  esp_err_t (*fns[3])(httpd_req_t*) = {routeFirmware, routeWww, routeStatus};
  for (int k = 0; k < 3; ++k)
  {
    if (snprintf(i.uri[k], sizeof(i.uri[k]), "%s%s", prefix, names[k]) >= static_cast<int>(sizeof(i.uri[k])))
    {
      return ESP_ERR_INVALID_SIZE;
    }
    i.routes[k] = httpd_uri_t{};
    i.routes[k].uri     = i.uri[k];
    i.routes[k].method  = methods[k];
    i.routes[k].handler = fns[k];
  }
  for (int k = 0; k < 3; ++k)
  {
    esp_err_t e = httpd_register_uri_handler(server, &i.routes[k]);
    if (e != ESP_OK)
    {
      for (int j = 0; j < k; ++j) { (void)httpd_unregister_uri_handler(server, i.uri[j], methods[j]); }
      return e;
    }
  }
  return ESP_OK;
}

esp_err_t unregisterRoutes(httpd_handle_t server)
{
  Instance& i = inst();
  if (server == nullptr) { return ESP_ERR_INVALID_ARG; }
  const httpd_method_t methods[3] = {HTTP_POST, HTTP_POST, HTTP_GET};
  esp_err_t first = ESP_OK;
  for (int k = 0; k < 3; ++k)
  {
    if (i.uri[k][0] == '\0') { continue; }
    const esp_err_t e = httpd_unregister_uri_handler(server, i.uri[k], methods[k]);
    if (e != ESP_OK && first == ESP_OK) { first = e; }
  }
  return first;
}

bool wwwOpen(WwwView* view)
{
  Instance& i = inst();
  if (view == nullptr || !i.up.load()) { return false; }
  std::lock_guard<std::mutex> lock(i.mx);
  if (i.active.slot < 0) { return false; }
  view->slot   = i.active.slot;
  view->length = i.active.length;
  return true;
}

esp_err_t wwwRead(const WwwView& view, size_t offset, void* buf, size_t len)
{
  Instance& i = inst();
  if (!i.up.load() || view.slot < 0 || view.slot > 1 || i.www[view.slot] == nullptr) { return ESP_ERR_INVALID_STATE; }
  if (buf == nullptr || offset > view.length || len > view.length - offset) { return ESP_ERR_INVALID_ARG; }
  return esp_partition_read(i.www[view.slot], kWebHeaderBytes + offset, buf, len);
}

}  // namespace ota

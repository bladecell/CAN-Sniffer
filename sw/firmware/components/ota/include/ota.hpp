#pragma once

// Reusable OTA component (docs/ota.md). Firmware update over HTTP (POST <prefix>/firmware), optional two-slot web bundle
// (POST <prefix>/www), progress (GET <prefix>/status), pending-verify and rollback. Depends on ESP-IDF only: the app injects
// authorization, the safe-to-start check and the sleep hold through Config.
//
// The handlers have the (httpd_req_t*, void*) shape of AsyncWebServer routes, so an app that runs handlers on its own
// workers registers them in its route table. An app with a plain esp_http_server calls registerRoutes() instead. A handler
// blocks for the whole upload, so it must run on a task, not on the httpd task, when other requests must stay responsive.

#include <cstddef>
#include <cstdint>

#include "esp_err.h"
#include "esp_http_server.h"
#include "sdkconfig.h"

#include "ota_core.hpp"

namespace ota
{
#ifndef CONFIG_OTA_BUFFER_SIZE
#define CONFIG_OTA_BUFFER_SIZE 4096
#endif
#ifndef CONFIG_OTA_IDLE_TIMEOUT_S
#define CONFIG_OTA_IDLE_TIMEOUT_S 15
#endif
#ifndef CONFIG_OTA_TOTAL_TIMEOUT_S
#define CONFIG_OTA_TOTAL_TIMEOUT_S 300
#endif
#ifndef CONFIG_OTA_REBOOT_DELAY_MS
#define CONFIG_OTA_REBOOT_DELAY_MS 1000
#endif
#ifndef CONFIG_OTA_WWW_PARTITION_PREFIX
#define CONFIG_OTA_WWW_PARTITION_PREFIX ""
#endif

struct Config
{
  void* ctx = nullptr;  // passed back to every callback below

  // Required. Called first in every handler. Return true to go on; return false after having answered the request itself
  // (401/403). init() refuses a Config without it, so a route can never be open by omission.
  bool (*authorize)(httpd_req_t* req, void* ctx) = nullptr;

  // Optional. Return false and set *why (static text, shown to the client) when starting now is unsafe. Runs after the
  // single-flight gate, before any byte is read.
  bool (*mayStart)(void* ctx, const char** why) = nullptr;

  // Optional. onBegin runs once the update is admitted, onEnd when it finished for any reason (ok = the new image or
  // bundle is committed and a restart is scheduled). Typical use: hold the device awake.
  void (*onBegin)(void* ctx, Target target) = nullptr;
  void (*onEnd)(void* ctx, Target target, bool ok) = nullptr;

  // Optional policy on the image head, before anything is erased: Downgrade, Reject (why = static text) or Ok.
  Verdict (*verify)(void* ctx, const ImageInfo& info, const char** why) = nullptr;

  // Optional. Restart the device; default esp_restart(). Runs from a short-lived task after the reply was sent.
  void (*reboot)(void* ctx) = nullptr;

  const char* routePrefix = "/api/v1/ota";  // only used by registerRoutes()
  const char* projectName = nullptr;         // image project_name must equal this; nullptr: the running app's
  uint16_t    fwApi       = 1;               // this firmware's web API level: a bundle that needs more is refused
  const char* wwwPartitionPrefix = CONFIG_OTA_WWW_PARTITION_PREFIX;  // "" or nullptr: no web update
  size_t      maxImage    = 0;                                       // 0: the size of the inactive app slot
  size_t      bufferSize  = CONFIG_OTA_BUFFER_SIZE;
  uint32_t    idleTimeoutMs  = CONFIG_OTA_IDLE_TIMEOUT_S * 1000u;
  uint32_t    totalTimeoutMs = CONFIG_OTA_TOTAL_TIMEOUT_S * 1000u;
  uint32_t    rebootDelayMs  = CONFIG_OTA_REBOOT_DELAY_MS;
};

// ESP_ERR_INVALID_ARG: no authorize callback or a buffer outside 512..32768 bytes. ESP_ERR_INVALID_STATE: already running.
// Other errors: the running image or the partition table could not be read; the component stays down and every handler
// answers 503.
esp_err_t init(const Config& config);
// ESP_ERR_INVALID_STATE while an update is running (try again later). Idempotent when not running.
esp_err_t deinit();
bool      running();

struct Status
{
  State       state;
  Target      target;
  uint32_t    bytes;
  uint32_t    total;
  Err         error;
  bool        pendingVerify;
  bool        webValid;
  char        webVersion[kWebVersionLen + 1];
};
Status status();

// Self-test passed: keep this image. ESP_ERR_NOT_SUPPORTED/INVALID_STATE come straight from esp_ota_ops (rollback disabled,
// image already valid).
esp_err_t markValid();
// Self-test failed: mark this image invalid and reboot into the previous one. Returns only on failure.
esp_err_t rollback();
bool      pendingVerify();

// HTTP handlers. `arg` is unused.
esp_err_t handleFirmware(httpd_req_t* req, void* arg = nullptr);
esp_err_t handleWww(httpd_req_t* req, void* arg = nullptr);
esp_err_t handleStatus(httpd_req_t* req, void* arg = nullptr);

// Plain esp_http_server apps: registers the three routes under Config::routePrefix. Needs three free handler slots.
esp_err_t registerRoutes(httpd_handle_t server);
esp_err_t unregisterRoutes(httpd_handle_t server);

// Web bundle serving. wwwOpen() returns false when the build has no web slots or no slot holds a valid bundle. The view is a
// snapshot: the slot it names is not erased by an update (updates write the other slot), but a second update would be.
struct WwwView
{
  int      slot;
  uint32_t length;  // payload bytes (gzip)
};
bool      wwwOpen(WwwView* view);
esp_err_t wwwRead(const WwwView& view, size_t offset, void* buf, size_t len);

}  // namespace ota

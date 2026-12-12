// Recorder wire rules shared by REST and WebSocket (R4). Hardware-free, host-tested.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <initializer_list>

#include "accel_timer.hpp"
#include "cJSON.h"
#include "esp_err.h"
#include "recorder_core.hpp"
#include "trip_trigger.hpp"

namespace recorder_http
{
constexpr uint8_t kMsgTypeRecorder  = 0x04;
constexpr size_t  kStateFrameBytes  = 16;

// POST /recorder/start body: an object whose only key is an optional "pids" array (at most 32) of
// {pid: 0..65535, min_interval_ms?: 0..60000}; nothing else. `out` must hold kMaxPids entries.
// n = 0 means "the PIDs OBD2 currently polls". False for anything else.
inline bool integerIn(const cJSON* v, double lo, double hi, double& out)
{
  if (!cJSON_IsNumber(v) || !std::isfinite(v->valuedouble) || v->valuedouble < lo || v->valuedouble > hi ||
      v->valuedouble != std::floor(v->valuedouble))
  {
    return false;
  }
  out = v->valuedouble;
  return true;
}

inline bool parseStart(const cJSON* body, recorder_core::PidSel* out, size_t& n)
{
  n = 0;
  if (!cJSON_IsObject(body) || out == nullptr) { return false; }
  for (const cJSON* k = body->child; k != nullptr; k = k->next)
  {
    if (k->string == nullptr || std::strcmp(k->string, "pids") != 0) { return false; }
  }
  const cJSON* pids = cJSON_GetObjectItemCaseSensitive(body, "pids");
  if (pids == nullptr) { return true; }
  if (!cJSON_IsArray(pids)) { return false; }
  for (const cJSON* item = pids->child; item != nullptr; item = item->next)
  {
    if (n == recorder_core::kMaxPids || !cJSON_IsObject(item)) { return false; }
    double pid = 0, spacing = 0;
    bool   havePid = false;
    for (const cJSON* f = item->child; f != nullptr; f = f->next)
    {
      if (f->string != nullptr && std::strcmp(f->string, "pid") == 0) { havePid = integerIn(f, 0, 65535, pid); if (!havePid) { return false; } }
      else if (f->string != nullptr && std::strcmp(f->string, "min_interval_ms") == 0)
      {
        if (!integerIn(f, 0, recorder_core::kMaxSpacingMs, spacing)) { return false; }
      }
      else { return false; }
    }
    if (!havePid) { return false; }
    out[n++] = {static_cast<uint16_t>(pid), static_cast<uint16_t>(spacing)};
  }
  return true;
}

// PATCH /recorder body: an object with "trigger" ("manual"|"auto") and/or "continuous_polling" (bool), at least one, each at
// most once, nothing else. Anything else is false and leaves `out` unspecified.
struct TriggerPatch
{
  bool              hasMode       = false;
  trip_trigger::Mode mode         = trip_trigger::Mode::Manual;
  bool              hasContinuous = false;
  bool              continuous    = false;
};

inline bool parseTriggerPatch(const cJSON* body, TriggerPatch& out)
{
  out = {};
  if (!cJSON_IsObject(body)) { return false; }
  for (const cJSON* k = body->child; k != nullptr; k = k->next)
  {
    if (k->string == nullptr) { return false; }
    if (std::strcmp(k->string, "trigger") == 0)
    {
      if (out.hasMode || !cJSON_IsString(k) || !trip_trigger::parseMode(k->valuestring, out.mode)) { return false; }
      out.hasMode = true;
    }
    else if (std::strcmp(k->string, "continuous_polling") == 0)
    {
      if (out.hasContinuous || !cJSON_IsBool(k)) { return false; }
      out.hasContinuous = true;
      out.continuous    = cJSON_IsTrue(k);
    }
    else { return false; }
  }
  return out.hasMode || out.hasContinuous;
}

// HTTP status for Recorder::start(). ESP_ERR_NOT_FINISHED = a session is live (recording, stopping, or paused by a card
// error), so a client must stop first (409); ESP_ERR_NOT_ALLOWED = start cooldown (429 + Retry-After); ESP_ERR_INVALID_STATE = the recorder is not initialized (503).
inline int startHttpStatus(esp_err_t err)
{
  switch (err)
  {
    case ESP_OK: return 200;
    case ESP_ERR_NOT_FINISHED: return 409;
    case ESP_ERR_NOT_ALLOWED: return 429;
    case ESP_ERR_INVALID_ARG: return 422;
    case ESP_ERR_INVALID_STATE:
    case ESP_ERR_NOT_FOUND:
    case ESP_ERR_TIMEOUT:
    case ESP_FAIL: return 503;  // ESP_FAIL: the first trip file could not be opened (the reason is in last_error)
    default: return 500;
  }
}

struct StateFields
{
  recorder_core::State state;
  uint32_t             trip;
  uint32_t             rows;
  uint32_t             dropped;
  bool                 hasError;
};

// 0x04, length 14, state (0 idle, 1 recording, 2 stopping, 3 error), u32 trip, u32 rows, u32 dropped (little-endian), error flag.
inline void encodeStateFrame(uint8_t* out, const StateFields& f)
{
  size_t o = 0;
  out[o++] = kMsgTypeRecorder;
  out[o++] = kStateFrameBytes - 2;
  out[o++] = static_cast<uint8_t>(f.state);
  for (const uint32_t v : {f.trip, f.rows, f.dropped})
  {
    for (int shift = 0; shift < 32; shift += 8) { out[o++] = static_cast<uint8_t>(v >> shift); }
  }
  out[o++] = f.hasError ? 1 : 0;
}

// 0-100 km/h (P3-R7). Arm result of Recorder::armAccel() as an HTTP answer. Disarm is idempotent and has no refusals besides
// ESP_ERR_INVALID_STATE (recorder not running, 503).
struct AccelHttp
{
  int         status;
  const char* code;    // machine-readable, null on success
  const char* reason;  // short English text, null on success
};

inline AccelHttp accelArmHttp(esp_err_t err)
{
  switch (err)
  {
    case ESP_OK: return {200, nullptr, nullptr};
    case ESP_ERR_NOT_FINISHED: return {409, "ACCEL_ACTIVE", "A 0-100 run is already armed, running or being saved"};
    case ESP_ERR_INVALID_RESPONSE: return {409, "NO_SPEED", "No speed reading; turn polling on and wait for the speed to update"};
    case ESP_ERR_NOT_ALLOWED: return {409, "MOVING", "Speed must be 0 to arm"};
    case ESP_ERR_NOT_FOUND: return {503, "NO_SD", "SD card not mounted"};
    case ESP_ERR_INVALID_STATE: return {503, "NOT_RUNNING", "Recorder is not running"};
    case ESP_ERR_TIMEOUT: return {503, "BUSY", "Recorder busy"};
    default: return {500, "ACCEL_FAILED", "Could not arm the 0-100 timer"};
  }
}

constexpr uint8_t  kMsgTypeAccel    = 0x07;
constexpr size_t   kAccelFrameBytes = 19;
constexpr uint32_t kAccelNoResult   = 0xFFFFFFFFu;
constexpr uint16_t kAccelNoSpeed    = 0xFFFFu;

struct AccelFields
{
  accel_timer::State  state;
  accel_timer::Reason reason;
  bool                hasResult;
  uint32_t            resultMs;
  uint32_t            elapsedMs;
  bool                hasSpeed;
  float               speedKmh;
  uint32_t            run;       // perf file number of the saved run, 0 when none
  bool                hasError;  // the last save failed
};

// 0x07, length 17, state (0 idle, 1 armed, 2 running, 3 done, 4 aborted), reason (0 none, 1 disarmed, 2 bad_data, 3 stale,
// 4 bus_lost, 5 speed_zero, 6 timeout), u32 result_ms (0xFFFFFFFF none), u32 elapsed_ms, u16 speed in 0.1 km/h (0xFFFF unknown),
// u32 run, error flag. All little-endian.
inline void encodeAccelFrame(uint8_t* out, const AccelFields& f)
{
  size_t o = 0;
  auto   put32 = [&](uint32_t v)
  {
    for (int shift = 0; shift < 32; shift += 8) { out[o++] = static_cast<uint8_t>(v >> shift); }
  };
  uint16_t speed = kAccelNoSpeed;
  if (f.hasSpeed && std::isfinite(f.speedKmh) && f.speedKmh >= 0.0f)
  {
    const float tenths = f.speedKmh * 10.0f;
    speed              = tenths >= 65000.0f ? 65000 : static_cast<uint16_t>(std::lround(tenths));
  }
  out[o++] = kMsgTypeAccel;
  out[o++] = kAccelFrameBytes - 2;
  out[o++] = static_cast<uint8_t>(f.state);
  out[o++] = static_cast<uint8_t>(f.reason);
  put32(f.hasResult ? f.resultMs : kAccelNoResult);
  put32(f.elapsedMs);
  out[o++] = static_cast<uint8_t>(speed);
  out[o++] = static_cast<uint8_t>(speed >> 8);
  put32(f.run);
  out[o++] = f.hasError ? 1 : 0;
}
}  // namespace recorder_http

#pragma once

// App-side OTA decisions (OTA-4, OTA-5, OTA-6): when an update may start, the downgrade rule and the post-update self-test.
// Pure, no ESP-IDF includes beyond the shared headers, host-tested in test_ota_policy.cpp. The ota component never sees
// the supervisor or the recorder: webserver.cpp feeds these answers into ota::Config.

#include <cstddef>
#include <cstdint>

#include "ota_core.hpp"
#include "recorder_core.hpp"
#include "supervisor_core.hpp"

namespace ota_policy
{
// nullptr: an update may start. Otherwise the text shown to the user (409 OTA_REFUSED).
inline const char* refusal(recorder_core::State recorder, supervisor::State device)
{
  if (recorder == recorder_core::State::Recording || recorder == recorder_core::State::Stopping)
  {
    return "A trip is being recorded";
  }
  if (device != supervisor::State::NOT_CONNECTED && device != supervisor::State::RUNNING)
  {
    return "Device is not ready";
  }
  return nullptr;
}

constexpr int kUnordered = 2;

namespace detail
{
// "v1.2.3-4-gabc" -> 1, 2, 3. Missing minor or patch count as 0. False when there is no leading number.
inline bool parse(const char* s, uint32_t out[3])
{
  if (s == nullptr) { return false; }
  if (*s == 'v' || *s == 'V') { ++s; }
  out[0] = out[1] = out[2] = 0;
  for (int part = 0; part < 3; ++part)
  {
    if (*s < '0' || *s > '9')
    {
      return false;  // no number where one is required ("dev", "1.", "1.x")
    }
    uint64_t v = 0;
    while (*s >= '0' && *s <= '9')
    {
      v = v * 10 + static_cast<uint64_t>(*s - '0');
      if (v > 0xFFFFFFu) { return false; }
      ++s;
    }
    out[part] = static_cast<uint32_t>(v);
    if (*s != '.') { return true; }
    ++s;
  }
  return true;
}
}  // namespace detail

// -1, 0, 1 for a < b, a == b, a > b on MAJOR.MINOR.PATCH (a leading v and anything after the patch number are ignored).
// kUnordered when either side does not start with a number: git-describe style or "dev" builds cannot be ordered.
inline int compareVersions(const char* a, const char* b)
{
  uint32_t x[3], y[3];
  if (!detail::parse(a, x) || !detail::parse(b, y)) { return kUnordered; }
  for (int i = 0; i < 3; ++i)
  {
    if (x[i] != y[i]) { return x[i] < y[i] ? -1 : 1; }
  }
  return 0;
}

// The verify callback of ota::Config. Only the firmware version is ordered; a web bundle has its own version line.
inline ota::Verdict verdict(const ota::ImageInfo& info, const char** why)
{
  if (info.target == ota::Target::Firmware && compareVersions(info.version, info.running) == -1)
  {
    if (why != nullptr) { *why = "Version is older than the running firmware"; }
    return ota::Verdict::Downgrade;
  }
  return ota::Verdict::Ok;
}

// Post-update self-test (docs/ota.md): the new image is kept only when the supervisor got past start-up without an error,
// the web server is up and the CAN driver started. An image that reaches this point is marked valid; one that does not reaches
// the deadline (or the ERROR state) and is rolled back.
struct Snapshot
{
  supervisor::State device;
  supervisor::Phase web;
  supervisor::Phase can;
};
enum class SelfTest : uint8_t { Wait, Pass, Fail };
constexpr uint32_t kSelfTestTimeoutMs = 90000;

inline SelfTest selfTest(const Snapshot& s, uint32_t elapsedMs)
{
  if (s.device == supervisor::State::ERROR) { return SelfTest::Fail; }
  if ((s.device == supervisor::State::NOT_CONNECTED || s.device == supervisor::State::RUNNING) &&
      s.web == supervisor::Phase::ACTIVE && s.can == supervisor::Phase::ACTIVE)
  {
    return SelfTest::Pass;
  }
  return elapsedMs >= kSelfTestTimeoutMs ? SelfTest::Fail : SelfTest::Wait;
}

}  // namespace ota_policy

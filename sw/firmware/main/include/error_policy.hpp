#pragma once

// Supervisor ERROR-state policy (P2.9e, SUP-1). No ESP-IDF includes, so host tests include it directly.
// ERROR blinks the LED for kBlinkS, shuts the modules down, then deep-sleeps backoffS(n) and reboots. n is the number of
// recovery episodes, kept in RTC memory; it grows the sleep so a permanent fault is retried at most once per
// kMaxBackoffS instead of looping and draining the car battery.
// The same counter also counts crash resets (panic, task WDT, interrupt WDT; not brownout) read at boot (ROB-4). From the
// 2nd consecutive crash, boot deep-sleeps crashBackoffS(n) before any component starts.
// Cleared by: kStableTicks seconds in NOT_CONNECTED/RUNNING without ERROR (a crash or ERROR inside that window keeps
// escalating), and a successful orderly teardown before normal sleep. Completed startup and ERROR cleanup never clear it
// (docs/decisions.md, 2026-12-06, superseding the 2026-10-20 clear point).

#include <cstdint>

namespace error_policy
{
constexpr uint32_t kBlinkS       = 30;
constexpr uint32_t kBaseBackoffS = 60;
constexpr uint32_t kMaxBackoffS  = 3600;
constexpr uint32_t kMaxCount     = 16;
constexpr uint32_t kMagic        = 0xE220B007u;
constexpr uint32_t kStableTicks  = 300;  // supervisor steps (1 s each) in NOT_CONNECTED/RUNNING before the count is cleared
constexpr uint32_t kMaxNvsResets = 3;  // factory resets in a row before the supervisor goes to ERROR instead

constexpr uint32_t nextCount(uint32_t count)
{
  return count < kMaxCount ? count + 1 : kMaxCount;
}

// Factory reset + reboot on a corrupt NVS key partition shares the consecutive-failure count with the ERROR restarts, so
// a reset that does not cure the corruption cannot loop forever.
constexpr bool nvsResetAllowed(uint32_t count)
{
  return count < kMaxNvsResets;
}

constexpr uint32_t backoffS(uint32_t count)
{
  if (count >= kMaxCount)
  {
    return kMaxBackoffS;
  }
  const uint32_t s = kBaseBackoffS << count;  // count < 16: at most 60 << 15, no overflow
  return s > kMaxBackoffS ? kMaxBackoffS : s;
}

// esp_reset_reason_t values counted as a crash: ESP_RST_PANIC 4, ESP_RST_INT_WDT 5, ESP_RST_TASK_WDT 6 (supervisor.cpp
// static_asserts them). Brownout, power-on, software, deep-sleep, the other watchdog (7) and CPU lockup (15, intentionally)
// are not crashes.
constexpr bool isCrashReset(int reason)
{
  return reason >= 4 && reason <= 6;
}

// Boot sleep after the count has been incremented for this crash: none for the first crash, then backoffS(n - 2), so the
// 2nd crash waits kBaseBackoffS and the wait doubles per crash up to kMaxBackoffS.
constexpr uint32_t crashBackoffS(uint32_t count)
{
  return count < 2 ? 0 : backoffS(count - 2);
}

// RTC memory holds garbage after a power-on: trust the count only when the magic matches, and bound it.
constexpr uint32_t validCount(uint32_t magic, uint32_t count)
{
  if (magic != kMagic)
  {
    return 0;
  }
  return count > kMaxCount ? kMaxCount : count;
}
}  // namespace error_policy

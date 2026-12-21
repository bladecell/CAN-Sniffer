#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

#include "esp_err.h"
#include "power_settings.hpp"
#include "supervisor_registry.hpp"

namespace supervisor
{
constexpr uint8_t  kWakeButton = 1u << 0;
constexpr uint8_t  kWakeCan    = 1u << 1;
constexpr uint32_t kLoopMs = 1000;
constexpr uint32_t kInactiveTicks = 60;
constexpr float kAlternatorVoltage = static_cast<float>(power_settings::Config{}.stay_awake_voltage_mv) / 1000.0f;
constexpr float kLongSleepVoltage = static_cast<float>(power_settings::Config{}.low_battery_voltage_mv) / 1000.0f;
// Sleep holds: volatile reasons not to take the automatic inactivity sleep (never persisted, cleared when the device sleeps).
// Each lasts at most kHoldTimeoutMs from the moment it was set (except kHoldOta, which the update itself releases); a low battery does not override them (decision 2026-10-30).
constexpr uint8_t  kHoldUser = 1u << 0;  // POST /system/keep_awake
constexpr uint8_t  kHoldWs   = 1u << 1;  // at least one WebSocket client is connected
constexpr uint8_t  kHoldOta  = 1u << 2;  // a firmware or web update is running: never expires, refuses manual sleep and button stop
constexpr uint32_t kHoldTimeoutMs = 30u * 60u * 1000u;
enum class State { UNINITIALIZED, STARTING, NOT_CONNECTED, RUNNING, STOPPING, SLEEPING, ERROR };
enum class StopAck { NONE, PENDING, SLEEP_READY, RECOVERY };
// Task watchdog actions for the supervisor task (ROB-3).
enum class Watch { SUBSCRIBE, UNSUBSCRIBE, FEED };

// Executed synchronously on init's caller only after registry admission. The
// application owns NVS/section loading; the core stores only its returned error
// and the copied power-settings snapshot. No callback/context is retained.
struct SettingsBootstrap
{
  void* context = nullptr;
  esp_err_t (*initialize)(void*) = nullptr;
};

// The policy reader runs once on init's caller after successful bootstrap. Other
// lifecycle operations run on the supervisor task (or inline failed-task recovery).
// Lock/unlock and atomic request/state methods are shared with other tasks.
struct Operations
{
  void* context;
  void (*lock)(void*);
  void (*unlock)(void*);
  esp_err_t (*createTask)(void*);
  bool (*busConnected)(void*);
  bool (*probeBus)(void*);
  float (*voltage)(void*);
  esp_err_t (*prepareSleep)(void*, uint64_t);
  esp_err_t (*finishSleep)(void*);
  void (*delayMs)(void*, uint32_t);
  esp_err_t (*standby)(void*, bool);
  esp_err_t (*ledInit)(void*);
  esp_err_t (*ledDeinit)(void*);
  void (*blink)(void*);
  uint32_t (*readFailures)(void*);
  void (*writeFailures)(void*, uint32_t);
  void (*deepSleep)(void*, uint32_t);
  void (*report)(void*, const char*, esp_err_t, bool);
  power_settings::Config (*powerSettings)(void*);
  // Monotonic milliseconds (wraps at 2^32), for hold expiry. Null: holds never expire.
  uint32_t (*nowMs)(void*) = nullptr;
  // Sleeps for up to `ms`; `sources` is a mask of kWakeButton and kWakeCan armed besides the timer. Returns true when a button
  // press ended it early (a CAN wake returns false: the bus probe decides). Null: plain delayMs, timer wake only.
  bool (*waitWake)(void*, uint32_t, uint8_t) = nullptr;
  // esp_reset_reason() of this boot as an int. Null: no crash accounting (host tests that do not care).
  int (*resetReason)(void*) = nullptr;
  // Task watchdog hook for the calling (supervisor) task. Null: no watchdog (host tests that do not care). An error is never
  // fatal: a failed SUBSCRIBE is retried on the next step, a failed UNSUBSCRIBE or FEED is ignored.
  esp_err_t (*watch)(void*, Watch) = nullptr;
};

class Core
{
public:
  explicit Core(const Operations& operations) : ops_(operations)
  {
    for (size_t i = 0; i < legacy_.size(); ++i)
    {
      legacy_[i].name = Registry::legacyName(i);
    }
  }
  // Registration/init are single-owner boot calls, not ISR APIs. Status and sleep
  // admission may run concurrently; callbacks always execute outside the lock.
  esp_err_t registerComponent(const Descriptor& descriptor);
  esp_err_t init(const SettingsBootstrap& bootstrap);
  const auto& legacySetupSteps() const { return legacy_; }
  // Supervisor task only. Brackets work the task loop does outside step() that has no 1.7 s bound (SD status, worker revive):
  // pause returns whether the task was subscribed, resume restores that.
  bool pauseWatchdog() { const bool was = watched_; watchdog(false); return was; }
  void resumeWatchdog(bool was)
  {
    if (was)
    {
      watchdog(true);
    }
  }
  // One legacy supervisor iteration. Caller retains the 1 s delay plus bounded SD
  // status poll; inactivity/error timers count iterations, not wall-clock deadlines.
  void step();  // also runs the stable-run clear of the restart counter (error_policy::kStableTicks)
  State state() const { return state_.load(); }
  void disconnected();
  bool requestStop();
  // Internal mailbox only: no blocking API, waiter handle or caller-owned storage.
  // SLEEP_READY acknowledges teardown, not supervisor task exit or permanent shutdown.
  StopAck stopAcknowledgment() const { return stopAck_.load(); }
  Lifecycle status(Id id) const;
  power_settings::Config powerPolicy() const;
  // Replaces the running policy (sleep_enabled and both voltage thresholds) without a reboot. The supervisor task reads it
  // from a copy taken under the lock each iteration, so a change is seen at the next step and never half-applied.
  // ESP_ERR_INVALID_ARG: power_settings::check refuses it (the old policy stays). ESP_ERR_INVALID_STATE: before init.
  esp_err_t setPolicy(const power_settings::Config& policy);
  // `bit` is exactly kHoldUser, kHoldWs or kHoldOta (anything else is ignored). Setting the user hold again renews its timeout. The
  // WebSocket hold arms at most once per wake period (cleared only when the core reaches SLEEPING): it is requested by
  // unauthenticated clients, so reconnecting must not re-arm it after expiry or after the last client closed.
  void setHold(uint8_t bit, bool on);
  // True while the hold is set and younger than kHoldTimeoutMs.
  bool holdActive(uint8_t bit) const;
  uint32_t reserveSleepRequest();
  bool finishSleepRequest(uint32_t token, bool responseSent);

private:
  esp_err_t initialize(Id id, bool boot = false);
  esp_err_t deinit(Id id);
  void ledInit();
  bool ledStop();
  bool shutdown(bool recovery = false);
  esp_err_t standby(bool enabled);
  void sleepCycle();
  void stepOnce();
  void countCrashAndBackOff();
  void enterError();
  void recover();
  void watchdog(bool want);
  void feed();
  void invalidateSleepReservation();

  struct Hold
  {
    enum class Policy : uint8_t { RENEWABLE, ONCE_PER_WAKE, UPDATE };

    void set(bool on, uint32_t now);
    bool activeAt(uint32_t now);
    bool blocksExplicitSleep() const { return policy == Policy::UPDATE && active; }
    void reset() { active = armedThisWake = false; }

    const uint8_t bit;
    const Policy policy;
    bool active = false;
    bool armedThisWake = false;
    uint32_t sinceMs = 0;
  };
  Hold* findHold(uint8_t bit) const;
  uint32_t holdNowMs() const { return ops_.nowMs != nullptr ? ops_.nowMs(ops_.context) : 0; }
  bool holdBlocksExplicitSleepLocked() const;
  bool anyHold() const;
  void clearHolds();

  Registry registry_{};
  std::array<SetupStep, kLegacyCount> legacy_{};
  Lifecycle settings_{};
  Operations ops_;
  power_settings::Config policy_{};
  std::atomic<State> state_{State::UNINITIALIZED};
  std::atomic<StopAck> stopAck_{StopAck::NONE};
  uint32_t inactiveTicks_ = 0;
  // State is under ops_.lock. Scan order preserves short-circuit expiry on inactivity checks.
  mutable std::array<Hold, 3> holds_{{
    {kHoldUser, Hold::Policy::RENEWABLE},
    {kHoldWs, Hold::Policy::ONCE_PER_WAKE},
    {kHoldOta, Hold::Policy::UPDATE},
  }};
  uint32_t errorTicks_ = 0;
  uint32_t stableTicks_ = 0;  // consecutive steps in NOT_CONNECTED/RUNNING; the counter clears once at kStableTicks
  uint8_t stopAttempts_ = 0;
  bool recoveryIssued_ = false;
  bool ledOff_ = false;
  uint32_t sleepReservation_ = 0;
  uint32_t nextSleepReservation_ = 0;
  bool admitting_ = false;
  bool watched_ = false;  // supervisor task only: subscribed to the task watchdog
};
}

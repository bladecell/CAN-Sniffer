#pragma once

#include "fixed_text.hpp"
#include <array>
#include <atomic>
#include <cstdint>
#include <string>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "storage_paths.hpp"
#include "supervisor_core.hpp"

#define SUPERVISOR_TASK_STACK_SIZE 4096
#define SUPERVISOR_TASK_CORE_ID 1
#define PID_DEF_DB_PATH "/defaults/pid_def.json"
#define DTC_DESC_DB_PATH "/sdcard/config/dtcs.bin"
#define SLEEP_TRANSITION_TIMER_S supervisor::kInactiveTicks
#define LONG_SLEEP_VOLTAGE_LIMIT supervisor::kLongSleepVoltage

class SUPERVISOR
{
public:
    struct PidDefinitionSaveResult
    {
        // Set only when the bounded SD operation lease could not be acquired.
        esp_err_t error;
        bool      sd_card_busy;
    };

    struct Config
    {
        std::string            pid_def_path  = PID_DEF_DB_PATH;
        std::string            dtc_desc_path = DTC_DESC_DB_PATH;
        std::string            dashboards_path = storage_paths::kDefaultDashboards;
        power_settings::Config power{};
    };

    using State         = supervisor::State;
    using SetupFunction = supervisor::Id;
    using SetupStep     = supervisor::SetupStep;

    static SUPERVISOR& getInstance()
    {
        static SUPERVISOR instance;
        return instance;
    }

    const char* setup_function_to_string(SetupFunction func) const;
    esp_err_t   get_setup_result(SetupFunction func) const;
    const auto& get_setup_steps() const
    {
        return core_.legacySetupSteps();
    }

    esp_err_t registerComponent(const supervisor::Descriptor& descriptor)
    {
        return core_.registerComponent(descriptor);
    }
    esp_err_t init(const supervisor::SettingsBootstrap& bootstrap);
    // Request the usual ordered sleep cycle, without blocking a teardown dependency.
    void     stop();
    uint32_t reserve_sleep_request();
    void     finish_sleep_request(uint32_t token, bool responseSent);

    // Power policy and sleep holds, applied to the running supervisor (docs/power.md). The policy is validated here; the caller
    // has already stored it. Holds are volatile (supervisor_core.hpp kHold*).
    esp_err_t apply_power_policy(const power_settings::Config& policy) { return core_.setPolicy(policy); }
    void      set_sleep_hold(uint8_t bit, bool on) { core_.setHold(bit, on); }
    bool      sleep_hold_active(uint8_t bit) const { return core_.holdActive(bit); }

    uint32_t          get_uptime_seconds() const;
    const char*       get_restart_reason() const;
    void              get_MAC_address(char (&out)[18]) const;
    float             get_battery_voltage() const;
    void              restart_system();
    SUPERVISOR::State get_state() const
    {
        return core_.state();
    }

    supervisor::Lifecycle get_lifecycle_status(SetupFunction id) const
    {
        return core_.status(id);
    }

    // Paths are validated to <= 255 bytes; a FixedText copy avoids a throwing std::string allocation.
    // The active PID file can change at runtime (set_active_pid_def_path), so reads and the swap share a spinlock; the
    // copy and the pointer swap are short and never allocate.
    FixedText<256> get_pid_def_path() const
    {
        FixedText<256> t;
        portENTER_CRITICAL(&pidPathLock_);
        t.set(_config.pid_def_path.c_str());
        portEXIT_CRITICAL(&pidPathLock_);
        return t;
    }
    FixedText<256> get_dtc_desc_path() const
    {
        FixedText<256> t;
        t.set(_config.dtc_desc_path.c_str());
        return t;
    }
    void set_pid_def_path(const std::string& path)
    {
        std::string next(path);
        portENTER_CRITICAL(&pidPathLock_);
        _config.pid_def_path.swap(next);
        portEXIT_CRITICAL(&pidPathLock_);
    }
    // Persists `path` as pid_def_path in NVS, then makes it the live path. ESP_ERR_INVALID_ARG for a path outside the
    // three roots or longer than 255 bytes; nothing changes on error.
    esp_err_t set_active_pid_def_path(const char* path);
    void set_dtc_desc_path(const std::string& path)
    {
        _config.dtc_desc_path = path;
    }
    // Read by every GET/PUT /dashboards and changed live by PATCH /settings, so it shares the PID path spinlock.
    FixedText<256> get_dashboards_path() const
    {
        FixedText<256> t;
        portENTER_CRITICAL(&pidPathLock_);
        t.set(_config.dashboards_path.c_str());
        portEXIT_CRITICAL(&pidPathLock_);
        return t;
    }
    void set_dashboards_path(const std::string& path)
    {
        std::string next(path);
        portENTER_CRITICAL(&pidPathLock_);
        _config.dashboards_path.swap(next);
        portEXIT_CRITICAL(&pidPathLock_);
    }

    esp_err_t               load_config_from_nvs();
    PidDefinitionSaveResult save_pid_def_to_json(const char* path);
    // `path` under /sdcard, /defaults or /userdata. Only /sdcard takes the SD lease; /defaults is read-only.
    esp_err_t               load_pid_def_from_json(const char* path, bool bootOverride = false);
    esp_err_t               copy_file(const char* src_path, const char* dest_path);

    // Application event only: the core guards RUNNING -> NOT_CONNECTED.
    void notify_disconnected() { core_.disconnected(); }
    // Settings-loading task path only. Applies the existing bounded factory-reset
    // policy, then restarts; no caller can read or mutate raw RTC recovery state.
    esp_err_t recover_corrupt_settings(const char* section);

private:
    // Tasks and callbacks retain this address for the lifetime of the firmware.
    SUPERVISOR();
    ~SUPERVISOR()                            = default;
    SUPERVISOR(const SUPERVISOR&)            = delete;
    SUPERVISOR& operator=(const SUPERVISOR&) = delete;

    void                          task();
    static void                   taskWrapper(void* param);
    static supervisor::Operations operations(SUPERVISOR* self);

    TaskHandle_t         xTaskHandle   = nullptr;
    portMUX_TYPE         lifecycleMux_ = portMUX_INITIALIZER_UNLOCKED;
    Config               _config       = {};
    mutable portMUX_TYPE pidPathLock_  = portMUX_INITIALIZER_UNLOCKED;

    supervisor::Core core_;
};

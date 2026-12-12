#include "application_components.hpp"

#include "battery.hpp"
#include "can_driver.hpp"
#include "esp_littlefs.h"
#include "esp_log.h"
#include "esp_pm.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "led_status.hpp"
#include "obd2.hpp"
#include "obd2_simulator.hpp"
#include "can_mode_service.hpp"
#include "recorder.hpp"
#include "sd_card.hpp"
#include "settings.hpp"
#include "settings_merge.hpp"
#include "storage_paths.hpp"
#include "supervisor.hpp"
#include "utilities.h"
#include "webserver.hpp"
#include "wifi.hpp"

namespace
{
// Preserve the existing log tag while moving ownership of the wiring.
const char* const     TAG         = "SUPERVISOR";
esp_pm_lock_handle_t  powerLock   = nullptr;
constexpr const char* MOUNT_POINT = "/sdcard";
}  // namespace

namespace application_components
{
esp_err_t stopSdCard(void*)
{
    return SDCard::getInstance().deinit();
}

esp_err_t stopBattery(void*)
{
    battery_deinit();
    return ESP_OK;
}

esp_err_t stopCan(void*)
{
    return CanDriver::getInstance().deinit();
}

esp_err_t stopObd(void*)
{
    can_mode_service::reset(false);  // OBD2 is going down; its stop clears the polling flag, nothing to restore
    return OBD2::getInstance().deinit();
}

esp_err_t stopWifi(void*)
{
    return WIFI::getInstance().deinit();
}

esp_err_t stopWebserver(void*)
{
    can_mode_service::reset(true);  // the page that owned Raw mode is gone
    return stop_web_server();
}

esp_err_t stopRecorder(void*)
{
    return Recorder::getInstance().deinit();
}

esp_err_t setupRecorder(void*)
{
    auto& recorder = Recorder::getInstance();
    // The automatic trigger starts and polls only in Monitor mode, under the same lock as POST /recorder/start.
    recorder.setModeGate(
        [](void (*action)(void*), void* ctx)
        {
            return can_mode_service::run(can_mode_service::Requirement::monitor,
                                         [&](bool)
                                         {
                                             action(ctx);
                                             return false;
                                         }) == can_mode_service::Run::ran;
        });
    trip_trigger::Config trigger;
    if (const esp_err_t err = Settings::getInstance().getRecorderTrigger(trigger); err != ESP_OK)
    {
        ESP_LOGW(TAG, "Recorder trigger not loaded (%s); manual trips only", esp_err_to_name(err));
        trigger = trip_trigger::Config{};
    }
    recorder.setTrigger(trigger);
    return recorder.init();
}

esp_err_t setupPowerManagement(void*)
{
    esp_pm_config_t pm_config = {.max_freq_mhz = 240, .min_freq_mhz = 40, .light_sleep_enable = true};

    esp_err_t err = esp_pm_configure(&pm_config);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to configure power management: %s", esp_err_to_name(err));
        return err;
    }

    err = esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "no_sleep", &powerLock);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to create power lock: %s", esp_err_to_name(err));
        powerLock = nullptr;
        return err;
    }

    err = esp_pm_lock_acquire(powerLock);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to acquire power lock: %s", esp_err_to_name(err));
        esp_pm_lock_delete(powerLock);
        powerLock = nullptr;
        return err;
    }

    return ESP_OK;
}

esp_err_t releasePowerLock()
{
    return powerLock ? esp_pm_lock_release(powerLock) : ESP_OK;
}

esp_err_t acquirePowerLock()
{
    return powerLock ? esp_pm_lock_acquire(powerLock) : ESP_OK;
}

esp_err_t bootstrapSettings(void*)
{
    esp_err_t err = Settings::getInstance().init();
    if (err != ESP_OK)
    {
        return err;
    }
    return SUPERVISOR::getInstance().load_config_from_nvs();
}

// Mounts one LittleFS partition. Value-init then assign: IDF 6 littlefs has a conditional blockdev member.
static esp_err_t mountLittlefs(const char* base, const char* label, bool readOnly)
{
    esp_vfs_littlefs_conf_t conf{};
    conf.base_path              = base;
    conf.partition_label        = label;
    conf.read_only              = readOnly;
    conf.format_if_mount_failed = !readOnly;  // userdata: first boot finds an erased partition
    const esp_err_t err         = esp_vfs_littlefs_register(&conf);
    if (err == ESP_OK)
    {
        ESP_LOGI("FS", "%s partition mounted at %s%s", label, base, readOnly ? " (read-only)" : "");
    }
    return err;
}

// These mounts are retained across sleep (decisions.md, deinit exceptions): no deinit. The UI is not a file system any more:
// it is a raw web bundle in www_0/www_1, read by the ota component (docs/ota.md).
esp_err_t setupFlashFilesystem(void*)
{
    // A failed mount disables that feature only: no default PID file / DTC descriptions, no saved user PID files.
    if (mountLittlefs(storage_paths::kDefaults, "defaults", true) != ESP_OK)
    {
        ESP_LOGE("FS", "Failed to mount the defaults partition; built-in PID file and DTC descriptions unavailable");
    }
    if (mountLittlefs(storage_paths::kUserdata, "userdata", false) != ESP_OK)
    {
        ESP_LOGE("FS", "Failed to mount the userdata partition; PID files cannot be saved to flash");
    }

    return ESP_OK;
}

esp_err_t setupWebserver(void*)
{
    return setup_web_server();
}

// A missing key preserves other saved keys. Operational errors use defaults;
// only partition corruption invokes the supervisor's bounded recovery policy.
template <class Cfg, class Get, class Store, class SetDefault>
static esp_err_t load_section(const char* name, Cfg& cfg, const Cfg& defaults, Get get, Store store,
                              SetDefault setDefault)
{
    esp_err_t err = get(cfg);

    if (err == ESP_ERR_NVS_NOT_FOUND)
    {
        ESP_LOGI(TAG, "%s config incomplete or first boot. Keeping valid stored keys, defaulting the rest.", name);
        err = settings_merge::recoverMissing(cfg, defaults, ESP_ERR_NVS_NOT_FOUND, get, store, setDefault);
    }
    else if (err == ESP_ERR_NVS_CORRUPT_KEY_PART)
    {
        return SUPERVISOR::getInstance().recover_corrupt_settings(name);
    }

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Reading %s config failed (%s); using defaults for this boot", name, esp_err_to_name(err));
        cfg = defaults;
    }
    return ESP_OK;
}

esp_err_t setupWifi(void*)
{
    Settings&    settings = Settings::getInstance();
    WIFI::Config config;
    esp_err_t    err = load_section(
        "WIFI", config, Settings::defaultWifiConfig(), [&](WIFI::Config& c) { return settings.getWifiConfig(c); },
        [&](const WIFI::Config& c) { return settings.setWifiConfig(c); }, [&] { settings.setDefaultWifiConfig(); });
    if (err != ESP_OK)
    {
        return err;
    }

    err = WIFI::getInstance().init(config);
    if (err != ESP_OK)
    {
        return err;
    }
    return WIFI::getInstance().start();
}

esp_err_t setupCan(void*)
{
    Settings&         settings = Settings::getInstance();
    CanDriver::Config config;
    esp_err_t         err = load_section(
        "CAN", config, Settings::defaultCanConfig(), [&](CanDriver::Config& c) { return settings.getCanConfig(c); },
        [&](const CanDriver::Config& c) { return settings.setCanConfig(c); }, [&] { settings.setDefaultCanConfig(); });
    if (err != ESP_OK)
    {
        return err;
    }

    if (config.debug)
    {
        CanDriver::getInstance().setSimHooks(start_sim_task, stop_sim_task, sim_notify);
    }
    else
    {
        CanDriver::getInstance().setSimHooks(nullptr, nullptr, nullptr);
    }

    esp_err_t ret = CanDriver::getInstance().init(config);
    CanDriver::getInstance().setRxCallback(LedStatus::staticBlink, nullptr);

    if (ret != ESP_OK || !CanDriver::getInstance().isInitialized())
    {
        ESP_LOGE(TAG, "Failed to initialize CAN driver");
        return ret;
    }

    ESP_LOGI(TAG, "CAN driver initialized");

    return ESP_OK;
}

// Applies the stored auto_poll setting (default on). Polling still follows the bus. A read error leaves the default (on).
static void applyStoredAutoPoll()
{
    SUPERVISOR::Config cfg;
    if (const esp_err_t err = Settings::getInstance().getSupervisorConfig(cfg); err != ESP_OK)
    {
        ESP_LOGW(TAG, "Auto poll setting not read (%s); using on", esp_err_to_name(err));
        cfg.power.auto_poll = true;
    }
    if (const esp_err_t err = OBD2::getInstance().setAutoPoll(cfg.power.auto_poll); err != ESP_OK)
    {
        ESP_LOGW(TAG, "Auto poll not applied: %s", esp_err_to_name(err));
    }
}

esp_err_t setupObd(void*)
{
    auto& obd = OBD2::getInstance();

    // VIN and DTC subscriptions are reinstalled after each successful teardown.
    obd.connected_subscribe(
        [](bool connected)
        {
            if (!connected)
            {
                return;
            }

            auto& obd2 = OBD2::getInstance();

            esp_err_t err = obd2.requestVIN();
            if (err != ESP_OK)
            {
                ESP_LOGW(TAG, "VIN request failed: %s", esp_err_to_name(err));
            }

            const uint8_t dtc_modes[] = {MODE_DTCS, MODE_PENDING_DTCS, MODE_PERMANENT_DTCS};
            for (const uint8_t mode : dtc_modes)
            {
                err = obd2.requestDTC(mode);
                if (err != ESP_OK)
                {
                    ESP_LOGW(TAG, "DTC mode 0x%02X request failed: %s", mode, esp_err_to_name(err));
                }
            }

            ESP_LOGI(TAG, "DTC request sent, waiting for response...");
        });

    obd.connected_subscribe(
        [](bool connected)
        {
            if (!connected)
            {
                ESP_LOGI(TAG, "OBD disconnected.");
                SUPERVISOR::getInstance().notify_disconnected();
            }
        });

    esp_err_t ret = obd.init();

    vTaskDelay(pdMS_TO_TICKS(1000));

    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize OBD2 interface: %s", esp_err_to_name(ret));
        return ret;
    }

    // The core PIDs exist with or without an SD card or a PID file.
    const esp_err_t coreRet = obd.replacePIDDefinitions({});
    if (coreRet != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to install the core PIDs: %s", esp_err_to_name(coreRet));
    }

    // The active file is the NVS pid_def_path: flash (/defaults, /userdata) or the SD card. A failed or missing load
    // leaves the core PIDs installed above; nothing is written or created.
    const auto pidPath = SUPERVISOR::getInstance().get_pid_def_path();
    ret                = SUPERVISOR::getInstance().load_pid_def_from_json(pidPath.c_str(), true);
    if (ret != ESP_OK)
    {
        ESP_LOGW(TAG, "PID file %s not loaded (%s), core PIDs only", pidPath.c_str(), esp_err_to_name(ret));
        applyStoredAutoPoll();
        return ESP_OK;  // degrade: the core PIDs stay active, polling still works
    }

    applyStoredAutoPoll();
    ESP_LOGI(TAG, "OBD2 interface initialized");

    return ESP_OK;
}

esp_err_t setupBattery(void*)
{
    return battery_init();
}

esp_err_t setupSdCard(void*)
{
    SDCard::Config config;
    config.miso_pin               = MISO;
    config.mosi_pin               = MOSI;
    config.sclk_pin               = SCLK;
    config.cd_pin                 = SD_DETECT;
    config.base_path              = MOUNT_POINT;
    config.slot                   = SDMMC_HOST_SLOT_1;
    config.max_files              = 5;
    config.format_if_mount_failed = false;

    SDCard::getInstance().on_mount(
        []()
        {
            auto& sd = SDCard::getInstance();
            if (sd.create_directory("/config") != ESP_OK)
            {
                ESP_LOGE(TAG, "Failed to create /config directory");
            }

            if (sd.create_directory("/logs") != ESP_OK)
            {
                ESP_LOGE("SD_CALLBACK", "Failed to create /logs directory");
            }
        });

    esp_err_t ret = SDCard::getInstance().init(config);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize SD card: %s", esp_err_to_name(ret));
        return ret;
    }

    if (SDCard::getInstance().is_mounted())
    {
        ESP_LOGI(TAG, "SD card initialized and mounted at %s", config.base_path);
    }
    else
    {
        ESP_LOGW(TAG, "SD card driver ready, no card mounted (insert a card; SD features disabled)");
    }

    return ESP_OK;
}
}  // namespace application_components

// The existing member still owns its configuration; only the settings-loading
// implementation is colocated with the application's other section loaders.
esp_err_t SUPERVISOR::load_config_from_nvs()
{
    Settings& settings = Settings::getInstance();
    return application_components::load_section(
        "System", _config, Settings::defaultSupervisorConfig(), [&](Config& c)
        { return settings.getSupervisorConfig(c); }, [&](const Config& c) { return settings.setSupervisorConfig(c); },
        [&] { settings.setDefaultSupervisorConfig(); });
}

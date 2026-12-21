#include "middleware.hpp"

#include <sys/stat.h>

#include <cerrno>
#include <cinttypes>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <new>
#include <string>
#include <unordered_set>
#include <vector>

#include "cJSON.h"
#include "crash_dump.hpp"
#include "esp_app_desc.h"
#include "dashboards_store.hpp"
#include "dtc_db.hpp"
#include "fixed_text.hpp"
#include "power_settings_json.hpp"
#include "can_config_limits.hpp"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_littlefs.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "http_error.hpp"
#include "can_capture.hpp"
#include "in_use_guard.hpp"
#include "sd_move.hpp"
#include "can_capture_core.hpp"
#include "can_mode_http.hpp"
#include "can_mode_service.hpp"
#include "keep_awake_http.hpp"
#include "log_gate.hpp"
#include "obd2.hpp"
#include "raw_tx_policy.hpp"
#include "recorder.hpp"
#include "recorder_http.hpp"
#include "pid_apply.hpp"
#include "pid_file_store.hpp"
#include "pid_json.hpp"
#include "response_rules.hpp"
#include "sd_card.hpp"
#include "settings.hpp"
#include "sd_path.hpp"
#include "settings_patch.hpp"
#include "settings_validation.hpp"
#include "single_flight.hpp"
#include "storage_paths.hpp"
#include "stored_file_sd.hpp"
#include "string"
#include "supervisor.hpp"
#include "utilities.h"
#include "wifi.hpp"

static const char* TAG = "MIDDLEWARE";

namespace
{

static MiddlewareJsonResult json_result(cJSON* body, int status = 200)
{
    return {body, status};
}

// {"status":"error","reason","code"} (http_error.hpp). A null code is filled from the HTTP status when the body is sent
// (ensure_error_fields in webserver.cpp), so only esp_err based errors name theirs here.
static cJSON* json_error_body(const char* reason, const char* code = nullptr)
{
    cJSON* root = cJSON_CreateObject();
    if (root != nullptr)
    {
        cJSON_AddStringToObject(root, "status", "error");
        if (reason != nullptr)
        {
            cJSON_AddStringToObject(root, "reason", reason);
        }
        if (code != nullptr)
        {
            cJSON_AddStringToObject(root, "code", code);
        }
    }
    return root;
}

using http_error::Fault;

static int status_for_error(esp_err_t err, int invalid_arg_status = 400, Fault fault = Fault::Local)
{
    return http_error::statusForError(err, invalid_arg_status, fault);
}

static MiddlewareJsonResult sd_operation_error(esp_err_t err)
{
    // ESP_ERR_TIMEOUT returned by acquire_operation() means the SD operation
    // mutex is contended. It is not an ECU/request timeout.
    if (err == ESP_ERR_TIMEOUT)
    {
        return json_result(json_error_body("SD card busy"), 503);
    }

    return json_result(json_error_body(esp_err_to_name(err), esp_err_to_name(err)), status_for_error(err));
}

static bool is_confirmed_missing_errno(int error_number)
{
    return error_number == ENOENT || error_number == ENOTDIR;
}

static MiddlewareJsonResult dtc_db_io_error(cJSON* root, const char* prefix, const char* path, const char* suffix, int http_status)
{
    FixedText<256> reason;
    reason.set(prefix).append(path).append(suffix);
    cJSON_AddStringToObject(root, "status", "error");
    cJSON_AddStringToObject(root, "reason", reason.c_str());
    cJSON_AddNumberToObject(root, "dtc_count", 0);
    return json_result(root, http_status);
}

constexpr TickType_t SD_OPERATION_TIMEOUT = pdMS_TO_TICKS(1000);

}  // namespace

MiddlewareJsonResult m_wifi_scan_start()
{
    uint32_t id = 0;
    const auto result = WIFI::getInstance().startScan(id);
    if (result != WIFI::ScanStartResult::Started)
    {
        const int status = result == WIFI::ScanStartResult::Cooldown ? 429 :
                           result == WIFI::ScanStartResult::NoMemory ? 500 : 503;
        const char* reason = result == WIFI::ScanStartResult::Cooldown ? "Wi-Fi scan cooldown" :
                             result == WIFI::ScanStartResult::Busy ? "Wi-Fi scan busy" :
                             result == WIFI::ScanStartResult::NoMemory ? "Wi-Fi scan allocation failed" : "Wi-Fi scan unavailable";
        return {json_error_body(reason), status, status == 429 ? 10u : 0u};
    }
    cJSON* root = cJSON_CreateObject();
    if (!root || !cJSON_AddStringToObject(root, "state", "scanning") || !cJSON_AddNumberToObject(root, "scan_id", id))
    {
        cJSON_Delete(root);
        return {nullptr, 500};
    }
    return {root, 202};
}

MiddlewareJsonResult m_wifi_scan_get()
{
    WIFI::ScanSnapshot snapshot;
    esp_err_t err = WIFI::getInstance().getScan(snapshot);
    if (err != ESP_OK) { return {json_error_body("Wi-Fi scan unavailable"), 503}; }
    if (snapshot.state == WIFI::ScanState::Failed)
    {
        return {json_error_body(esp_err_to_name(snapshot.error), esp_err_to_name(snapshot.error)),
                snapshot.error == ESP_ERR_NO_MEM ? 500 : 503};
    }

    cJSON* root = cJSON_CreateObject();
    cJSON* list = root ? cJSON_AddArrayToObject(root, "networks") : nullptr;
    const char* state = snapshot.state == WIFI::ScanState::Scanning ? "scanning" :
                        snapshot.state == WIFI::ScanState::Complete ? "complete" : "idle";
    if (!list || !cJSON_AddStringToObject(root, "state", state) ||
        !cJSON_AddNumberToObject(root, "scan_id", snapshot.id) ||
        !cJSON_AddNumberToObject(root, "age_ms", snapshot.state == WIFI::ScanState::Complete ?
                                  (esp_timer_get_time() - snapshot.completedUs) / 1000 : 0) ||
        !cJSON_AddBoolToObject(root, "truncated", snapshot.truncated))
    {
        cJSON_Delete(root);
        return {nullptr, 500};
    }
    for (uint16_t i = 0; i < snapshot.count; ++i)
    {
        const auto& item = snapshot.networks[i];
        cJSON* entry = cJSON_CreateObject();
        if (!entry || !cJSON_AddStringToObject(entry, "ssid", item.ssid) ||
            !cJSON_AddStringToObject(entry, "ssid_hex", item.ssidHex) ||
            !cJSON_AddNumberToObject(entry, "rssi", item.rssi) ||
            !cJSON_AddNumberToObject(entry, "auth_mode", item.authMode) ||
            !cJSON_AddNumberToObject(entry, "channel", item.channel) || !cJSON_AddItemToArray(list, entry))
        {
            cJSON_Delete(entry);
            cJSON_Delete(root);
            return {nullptr, 500};
        }
    }
    return {root, 200};
}

cJSON* single_pid_def_get(uint16_t pid, esp_err_t* operation_error)
{
    // Create a local struct to hold the snapshot
    PIDDefinitionData def;

    esp_err_t err = OBD2::getInstance().getDef(pid, def);
    if (operation_error != nullptr)
    {
        *operation_error = err;
    }
    if (err != ESP_OK)
    {
        return nullptr;
    }

    cJSON* item = cJSON_CreateObject();
    if (item == nullptr)
    {
        ESP_LOGE(TAG, "OOM building PID definition");
        if (operation_error != nullptr)
        {
            *operation_error = ESP_ERR_NO_MEM;
        }
        return nullptr;
    }

    // Use the struct data - no more mutex calls here
    cJSON_AddNumberToObject(item, "pid", def.pid);
    cJSON_AddNumberToObject(item, "mode", def.mode);
    cJSON_AddNumberToObject(item, "id", def.id);
    cJSON_AddNumberToObject(item, "length", def.len);
    cJSON_AddStringToObject(item, "name", def.name.c_str());
    cJSON_AddStringToObject(item, "unit", def.unit.c_str());
    cJSON_AddStringToObject(item, "description", def.description.c_str());
    cJSON_AddNumberToObject(item, "minValue", def.minValue);
    cJSON_AddNumberToObject(item, "maxValue", def.maxValue);
    cJSON_AddNumberToObject(item, "priority", def.priority);
    cJSON_AddNumberToObject(item, "update_interval_ms", def.updateInterval_ms);
    cJSON_AddNumberToObject(item, "color", def.color);
    cJSON_AddStringToObject(item, "icon", def.icon.c_str());
    cJSON_AddStringToObject(item, "formula", def.formula.c_str());

    return item;
}

cJSON* single_pid_data_get(uint16_t pid, esp_err_t* operation_error)
{
    PIDData_t data;

    esp_err_t err = OBD2::getInstance().getData(pid, data);
    if (operation_error != nullptr)
    {
        *operation_error = err;
    }
    if (err != ESP_OK)
    {
        return nullptr;
    }

    cJSON* item = cJSON_CreateObject();
    if (item == nullptr)
    {
        ESP_LOGE(TAG, "OOM building PID data");
        if (operation_error != nullptr)
        {
            *operation_error = ESP_ERR_NO_MEM;
        }
        return nullptr;
    }

    cJSON_AddNumberToObject(item, "id", data.id);
    cJSON_AddNumberToObject(item, "pid", pid);
    cJSON_AddNumberToObject(item, "value", data.value);
    cJSON_AddNumberToObject(item, "lastUpdated", data.lastUpdated);
    cJSON_AddBoolToObject(item, "isSupported", data.isSupported);
    cJSON_AddBoolToObject(item, "isValid", data.isValid);
    cJSON_AddNumberToObject(item, "update_interval_ms", data.updateInterval_ms);

    return item;
}

MiddlewareJsonResult m_pid_def_get(int filter_id)
{
    if (filter_id >= 0)
    {
        // One PID: the bare object, no list wrapper allocated.
        esp_err_t item_error = ESP_OK;
        cJSON*    item       = single_pid_def_get((uint16_t)filter_id, &item_error);
        return item != nullptr ? json_result(item) : json_result(nullptr, status_for_error(item_error, 404));
    }

    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        ESP_LOGE(TAG, "OOM building PID def response");
        return json_result(nullptr, 500);
    }

    cJSON* data_array = cJSON_CreateArray();
    if (data_array == nullptr)
    {
        cJSON_Delete(root);
        ESP_LOGE(TAG, "OOM building PID def array");
        return json_result(nullptr, 500);
    }
    int count = 0;

    {
        std::vector<PIDDefinitionData> definitions;
        esp_err_t                      err = OBD2::getInstance().getDefinitionSnapshot(definitions);
        if (err != ESP_OK)
        {
            cJSON_Delete(data_array);
            cJSON_Delete(root);
            return json_result(nullptr, status_for_error(err, 503));
        }
        for (const auto& definition : definitions)
        {
            cJSON* item = cJSON_CreateObject();
            if (item != nullptr)
            {
                cJSON_AddNumberToObject(item, "pid", definition.pid);
                cJSON_AddNumberToObject(item, "mode", definition.mode);
                cJSON_AddNumberToObject(item, "id", definition.id);
                cJSON_AddNumberToObject(item, "length", definition.len);
                cJSON_AddStringToObject(item, "name", definition.name.c_str());
                cJSON_AddStringToObject(item, "unit", definition.unit.c_str());
                cJSON_AddStringToObject(item, "description", definition.description.c_str());
                cJSON_AddNumberToObject(item, "minValue", definition.minValue);
                cJSON_AddNumberToObject(item, "maxValue", definition.maxValue);
                cJSON_AddNumberToObject(item, "priority", definition.priority);
                cJSON_AddNumberToObject(item, "update_interval_ms", definition.updateInterval_ms);
                cJSON_AddNumberToObject(item, "color", definition.color);
                cJSON_AddStringToObject(item, "icon", definition.icon.c_str());
                cJSON_AddStringToObject(item, "formula", definition.formula.c_str());
                cJSON_AddItemToArray(data_array, item);
                count++;
            }
            else
            {
                cJSON_Delete(data_array);
                cJSON_Delete(root);
                return json_result(nullptr, 500);
            }
        }
    }

    cJSON_AddItemToObject(root, "data", data_array);
    cJSON_AddNumberToObject(root, "count", count);

    return json_result(root);
}

MiddlewareJsonResult m_pid_data_get(int filter_id)
{
    if (filter_id >= 0)
    {
        // One PID: the bare object, no list wrapper allocated.
        esp_err_t item_error = ESP_OK;
        cJSON*    item       = single_pid_data_get((uint16_t)filter_id, &item_error);
        return item != nullptr ? json_result(item) : json_result(nullptr, status_for_error(item_error, 404));
    }

    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        ESP_LOGE(TAG, "OOM building PID data response");
        return json_result(nullptr, 500);
    }

    cJSON* data_array = cJSON_CreateArray();
    if (data_array == nullptr)
    {
        cJSON_Delete(root);
        ESP_LOGE(TAG, "OOM building PID data array");
        return json_result(nullptr, 500);
    }
    int count = 0;

    {
        std::vector<std::pair<uint16_t, PIDData_t>> data;
        esp_err_t                                   err = OBD2::getInstance().getDataSnapshot(data);
        if (err != ESP_OK)
        {
            cJSON_Delete(data_array);
            cJSON_Delete(root);
            return json_result(nullptr, status_for_error(err, 503));
        }
        for (const auto& [pid, snapshot] : data)
        {
            cJSON* item = cJSON_CreateObject();
            if (item != nullptr)
            {
                cJSON_AddNumberToObject(item, "id", snapshot.id);
                cJSON_AddNumberToObject(item, "pid", pid);
                cJSON_AddNumberToObject(item, "value", snapshot.value);
                cJSON_AddNumberToObject(item, "lastUpdated", snapshot.lastUpdated);
                cJSON_AddBoolToObject(item, "isSupported", snapshot.isSupported);
                cJSON_AddBoolToObject(item, "isValid", snapshot.isValid);
                cJSON_AddNumberToObject(item, "update_interval_ms", snapshot.updateInterval_ms);
                cJSON_AddItemToArray(data_array, item);
                count++;
            }
            else
            {
                cJSON_Delete(data_array);
                cJSON_Delete(root);
                return json_result(nullptr, 500);
            }
        }
    }

    cJSON_AddItemToObject(root, "data", data_array);
    cJSON_AddNumberToObject(root, "count", count);

    return json_result(root);
}

static void add_auto_poll_state(cJSON* root)
{
    cJSON_AddBoolToObject(root, "auto_poll", OBD2::getInstance().isAutoPoll());
    cJSON_AddBoolToObject(root, "polling", OBD2::getInstance().isPolling());
}

static MiddlewareJsonResult auto_poll_set_unchecked(bool on)
{
    const esp_err_t err = OBD2::getInstance().setAutoPoll(on);
    if (err != ESP_OK)
    {
        return json_result(json_error_body(esp_err_to_name(err), esp_err_to_name(err)), 503);
    }
    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }
    add_auto_poll_state(root);
    return json_result(root, 200);
}

// Turning polling on is refused in Raw mode (like POST /recorder/start) and runs under the mode lock, so a switch to Raw
// cannot slip in between. Turning it off is always allowed.
MiddlewareJsonResult m_auto_poll_set(bool on)
{
    if (!on)
    {
        return auto_poll_set_unchecked(false);
    }
    MiddlewareJsonResult result = json_result(nullptr, 500);
    const auto           gate   = can_mode_service::run(can_mode_service::Requirement::pollOn,
                                                  [&](bool)
                                                  {
                                                      result = auto_poll_set_unchecked(true);
                                                      return false;
                                                  });
    if (gate == can_mode_service::Run::notAllowed)
    {
        return json_result(json_error_body("Raw CAN mode is active; leave it first", "RAW_MODE"), 409);
    }
    if (gate == can_mode_service::Run::busy)
    {
        return json_result(json_error_body("A CAN mode change is in progress", "BUSY"), 503);
    }
    return result;
}

MiddlewareJsonResult m_can_bus_get()
{
    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }

    const auto& nodeConfig = CanDriver::getInstance().getNodeConfig();
    const auto& config     = CanDriver::getInstance().getConfig();
    const auto& state      = CanDriver::getInstance().getState();

    const char* can_bus_state_name[] = {"not_initialized", "bus_off", "not_connected", "connected"};

    // Add CAN bus information to the JSON object
    cJSON_AddStringToObject(root, "state", can_bus_state_name[static_cast<int>(state)]);
    cJSON_AddNumberToObject(root, "bitrate", nodeConfig.bit_timing.bitrate);
    cJSON_AddStringToObject(root, "rs_mode",
                            config.rs_mode == CanDriver::RS_MODE::HIGH_SPEED ? "high_speed" : "slope_control");
    cJSON_AddBoolToObject(root, "debug_mode", config.debug);
    cJSON_AddBoolToObject(root, "initialized", CanDriver::getInstance().isInitialized());
    cJSON_AddBoolToObject(root, "bus_connected", CanDriver::getInstance().isBusConnected());

    cJSON* node_status = cJSON_CreateObject();

    auto        status            = CanDriver::getInstance().getStatus();
    const char* twai_state_name[] = {"error_active", "error_warning", "error_passive", "bus_off"};

    cJSON_AddStringToObject(node_status, "twai_error_state", twai_state_name[status.state]);
    cJSON_AddNumberToObject(node_status, "tx_error_count", status.tx_error_count);
    cJSON_AddNumberToObject(node_status, "rx_error_count", status.rx_error_count);
    cJSON_AddItemToObject(root, "node_status", node_status);

    return json_result(root);
}

MiddlewareJsonResult m_obdii_get()
{
    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }

    // Add OBD-II information to the JSON object
    add_auto_poll_state(root);
    cJSON_AddBoolToObject(root, "pid_initialized", OBD2::getInstance().isPidInit());
    cJSON_AddNumberToObject(root, "pid_def_count", OBD2::getInstance().getPIDDEFSize());
    cJSON_AddNumberToObject(root, "pid_data_count", OBD2::getInstance().getPIDDataSize());
    cJSON_AddNumberToObject(root, "poll_task_utilization", OBD2::getInstance().getPollTaskUtilization());
    cJSON_AddStringToObject(root, "pid_def_path", SUPERVISOR::getInstance().get_pid_def_path().c_str());
    cJSON_AddStringToObject(root, "dtc_desc_path", SUPERVISOR::getInstance().get_dtc_desc_path().c_str());

    cJSON*               supported_pids = cJSON_CreateObject();
    supportedPIDsGroup_t supportedPIDsGroup;
    OBD2::getInstance().getSupportedPids(supportedPIDsGroup);
    cJSON_AddNumberToObject(supported_pids, "count", supportedPIDsGroup.numberOfSupportedPIDs);
    cJSON* groups = cJSON_CreateArray();
    for (int i = 0; i < SUPPORTED_PIDS_GROUP_COUNT; ++i)
    {
        cJSON_AddItemToArray(groups, cJSON_CreateNumber(supportedPIDsGroup.pidGroup[i]));
    }
    cJSON_AddItemToObject(supported_pids, "groups", groups);

    cJSON_AddItemToObject(root, "supported_pids", supported_pids);

    return json_result(root);
}

MiddlewareJsonResult m_system_get()
{
    // card_present() is a GPIO read and needs no SD lease, so a long transfer cannot fail this call (WEB-6).
    const bool sd_card_detected = SDCard::getInstance().card_present();

    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }

    cJSON_AddNumberToObject(root, "api_version", API_VERSION);
    cJSON_AddBoolToObject(root, "keep_awake", SUPERVISOR::getInstance().sleep_hold_active(supervisor::kHoldUser));
    cJSON_AddStringToObject(root, "app_version", APP_VERSION_STRING);
    cJSON_AddNumberToObject(root, "uptime_s", SUPERVISOR::getInstance().get_uptime_seconds());
    cJSON_AddStringToObject(root, "restart_reason", SUPERVISOR::getInstance().get_restart_reason());
    char mac[18];
    SUPERVISOR::getInstance().get_MAC_address(mac);
    cJSON_AddStringToObject(root, "mac", mac);
    cJSON_AddNumberToObject(root, "state", static_cast<uint32_t>(SUPERVISOR::getInstance().get_state()));
    // 0 = unknown (ADC unavailable or a conversion failed); the frontend ignores values at or below 1 V.
    const float battery_v = SUPERVISOR::getInstance().get_battery_voltage();
    cJSON_AddNumberToObject(root, "battery_voltage", std::isnan(battery_v) ? 0.0 : battery_v);
    cJSON_AddBoolToObject(root, "sd_card_detected", sd_card_detected);
    cJSON_AddBoolToObject(root, "sd_card_unavailable", SDCard::getInstance().unavailable());

    cJSON* component_status = cJSON_CreateArray();
    for (const auto& step : SUPERVISOR::getInstance().get_setup_steps())
    {
        cJSON* comp_obj = cJSON_CreateObject();
        cJSON_AddStringToObject(comp_obj, "name", step.name);
        cJSON_AddStringToObject(comp_obj, "status", esp_err_to_name(step.result));

        cJSON_AddItemToArray(component_status, comp_obj);
    }

    cJSON_AddItemToObject(root, "component_status", component_status);

    // Open like the rest of /system, so the UI can tell the user before login; the details are under the gated /system/coredump.
    const crash_dump::Info dump  = crash_dump::info();
    cJSON*                 crash = cJSON_AddObjectToObject(root, "crash");
    if (crash != nullptr)
    {
        char id[9];
        (void)snprintf(id, sizeof(id), "%08" PRIx32, dump.id);
        cJSON_AddBoolToObject(crash, "present", dump.present);
        cJSON_AddNumberToObject(crash, "size", dump.size);
        cJSON_AddStringToObject(crash, "id", dump.present ? id : "");
    }

    // No per-task stacks here: uxTaskGetSystemState scans every stack in a kernel critical section, and a flood of
    // GET /system with it starved IDLE0 into task watchdog resets (WDT-3). The supervisor logs them ~60 s after boot.
    cJSON_AddNumberToObject(root, "heap_free", esp_get_free_heap_size());
    cJSON_AddNumberToObject(root, "heap_min_free", esp_get_minimum_free_heap_size());
    cJSON_AddNumberToObject(root, "heap_internal_free", heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    cJSON_AddNumberToObject(root, "heap_internal_min", heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));

    return json_result(root);
}

// GET /system/coredump (CRASH-REP2): what the stored dump says, plus the running app, so a report names both builds.
MiddlewareJsonResult m_coredump_get()
{
    const crash_dump::Info dump = crash_dump::info();
    cJSON*                 root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }
    char hex[11];
    cJSON_AddBoolToObject(root, "present", dump.present);
    if (dump.present)
    {
        (void)snprintf(hex, sizeof(hex), "%08" PRIx32, dump.id);
        cJSON_AddStringToObject(root, "id", hex);
        cJSON_AddNumberToObject(root, "size", dump.size);
        cJSON_AddBoolToObject(root, "valid", dump.valid);
        cJSON_AddStringToObject(root, "panic_reason", dump.reason);
        cJSON_AddStringToObject(root, "task", dump.task);
        (void)snprintf(hex, sizeof(hex), "0x%08" PRIx32, dump.pc);
        cJSON_AddStringToObject(root, "pc", dump.summary ? hex : "");
        cJSON_AddStringToObject(root, "elf_sha256", dump.elfSha);
    }
    cJSON_AddStringToObject(root, "app_version", APP_VERSION_STRING);
    cJSON_AddStringToObject(root, "app_elf_sha256", esp_app_get_elf_sha256_str());  // same length as the dump's
    cJSON_AddStringToObject(root, "restart_reason", SUPERVISOR::getInstance().get_restart_reason());
    return json_result(root);
}

static void reboot_delayed_task(void* arg)
{
    vTaskDelay(pdMS_TO_TICKS(500));
    SUPERVISOR::getInstance().restart_system();
}

uint32_t m_system_sleep_reserve()
{
    return SUPERVISOR::getInstance().reserve_sleep_request();
}

void m_system_sleep_finish(uint32_t token, bool responseSent)
{
    SUPERVISOR::getInstance().finish_sleep_request(token, responseSent);
}

// POST /system/keep_awake: the volatile user hold on the automatic inactivity sleep (30 min cap, not persisted).
MiddlewareJsonResult m_keep_awake_set(const cJSON* payload)
{
    bool enabled = false;
    if (!keep_awake_http::parseBody(payload, enabled))
    {
        return json_result(json_error_body("Body must be {\"enabled\": true|false}", "BAD_JSON"), 422);
    }
    SUPERVISOR::getInstance().set_sleep_hold(supervisor::kHoldUser, enabled);
    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }
    cJSON_AddBoolToObject(root, "keep_awake", SUPERVISOR::getInstance().sleep_hold_active(supervisor::kHoldUser));
    return json_result(root, 200);
}

MiddlewareJsonResult m_system_reboot()
{
    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        ESP_LOGE(TAG, "OOM building reboot response");
        return json_result(nullptr, 500);
    }

    cJSON_AddStringToObject(root, "status", "success");

    BaseType_t result = xTaskCreate(reboot_delayed_task, "sys_reboot", 2048, NULL, 5, NULL);
    if (result != pdPASS)
    {
        ESP_LOGW(TAG, "Failed to create reboot task");
        cJSON_ReplaceItemInObject(root, "status", cJSON_CreateString("error"));
        cJSON_AddStringToObject(root, "reason", "Failed to create reboot task");
        return json_result(root, 500);
    }

    return json_result(root, 202);
}

MiddlewareJsonResult m_sdcard_info_get()
{
    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }

    auto operation = SDCard::getInstance().acquire_operation(SD_OPERATION_TIMEOUT, false, true);
    if (!operation)
    {
        cJSON_Delete(root);
        return sd_operation_error(operation.status());
    }

    SDCard::SDInfo sd_info;

    SDCard::getInstance().get_sd_info(sd_info);

    cJSON_AddStringToObject(root, "name", sd_info.name);
    cJSON_AddStringToObject(root, "mount_path", sd_info.mount_path);
    cJSON_AddNumberToObject(root, "capacity", sd_info.capacity_mb);
    cJSON_AddNumberToObject(root, "used_space_mb", sd_info.used_space_mb);
    cJSON_AddNumberToObject(root, "max_freq_mhz", sd_info.max_freq_mhz);
    cJSON_AddBoolToObject(root, "is_sdio", sd_info.is_sdio);
    cJSON_AddBoolToObject(root, "is_mmc", sd_info.is_mmc);
    cJSON_AddBoolToObject(root, "is_mounted", sd_info.is_mounted);
    cJSON_AddBoolToObject(root, "is_present", sd_info.is_present);
    cJSON_AddBoolToObject(root, "unavailable", SDCard::getInstance().unavailable());

    return json_result(root);
}

MiddlewareJsonResult m_sdcard_format_post()
{
    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }

    bool admitted = false;
    const esp_err_t ret = SDCard::getInstance().format_sdcard(SD_OPERATION_TIMEOUT, &admitted);
    if (!admitted)
    {
        cJSON_Delete(root);
        return sd_operation_error(ret);
    }

    if (ret == ESP_OK)
    {
        cJSON_AddStringToObject(root, "status", "success");
    }
    else
    {
        cJSON_AddStringToObject(root, "status", "error");
        cJSON_AddStringToObject(root, "reason", esp_err_to_name(ret));
    }

    const int status = ret == ESP_OK ? 200
                                     : (ret == ESP_ERR_NOT_FOUND || ret == ESP_ERR_INVALID_STATE ? 503
                                        : ret == ESP_ERR_INVALID_ARG                             ? 400
                                                                                                 : 500);
    return json_result(root, status);
}

MiddlewareJsonResult m_sdcard_file_tree_get(const char* path, const sd_tree::Limits& limits)
{
    auto& sd        = SDCard::getInstance();
    auto  operation = sd.acquire_operation(SD_OPERATION_TIMEOUT, true);
    if (!operation)
    {
        return sd_operation_error(operation.status());
    }

    cJSON*    root       = nullptr;
    esp_err_t tree_error = sd.get_file_tree(path, limits, root);
    if (tree_error != ESP_OK)
    {
        cJSON_Delete(root);

        // Keep the directory-tree error distinct from its JSON body. A
        // missing path is a confirmed 404; acquisition failures were handled
        // above, while filesystem/resource/hot-removal failures are 500.
        const int status = tree_error == ESP_ERR_NOT_FOUND                                        ? 404
                           : tree_error == ESP_ERR_INVALID_ARG                                    ? 400
                           : tree_error == ESP_ERR_TIMEOUT || tree_error == ESP_ERR_INVALID_STATE ? 503
                                                                                                  : 500;
        return json_result(json_error_body(esp_err_to_name(tree_error), esp_err_to_name(tree_error)), status);
    }

    if (root == nullptr)
    {
        return json_result(json_error_body(esp_err_to_name(ESP_ERR_NO_MEM), esp_err_to_name(ESP_ERR_NO_MEM)), 500);
    }

    cJSON_AddStringToObject(root, "status", "success");
    return json_result(root);
}

// Caller holds the SD operation lease, so the card cannot be remounted between the lookups and the write.
bool sd_path_in_use(const char* path)
{
    const auto resolve = [](const char* prefix, char* name, size_t cap)
    {
        const esp_err_t err = SDCard::getInstance().resolve_name(prefix, name, cap);
        return err == ESP_OK ? in_use_guard::Lookup::Found
               : err == ESP_ERR_NOT_FOUND ? in_use_guard::Lookup::Missing
                                          : in_use_guard::Lookup::Error;
    };
    char busy[48];
    if (can_capture_service::activePath(busy, sizeof(busy)) && in_use_guard::hits(path, busy, resolve))
    {
        return true;
    }
    char json[48];
    if (Recorder::getInstance().activeFiles(busy, json) &&
        (in_use_guard::hits(path, busy, resolve) || in_use_guard::hits(path, json, resolve)))
    {
        return true;
    }
    const FixedText<256> active = SUPERVISOR::getInstance().get_pid_def_path();
    return in_use_guard::hitsActivePid(path, active.c_str(), resolve);
}

MiddlewareJsonResult m_sd_file_in_use()
{
    return json_result(json_error_body("That file is in use", "IN_USE"), 409);
}

MiddlewareJsonResult m_sdcard_file_delete_delete(const char* path)
{
    auto& sd        = SDCard::getInstance();
    auto  operation = sd.acquire_operation(SD_OPERATION_TIMEOUT, true);
    if (!operation)
    {
        return sd_operation_error(operation.status());
    }
    if (sd_path_in_use(path))
    {
        return m_sd_file_in_use();
    }

    const size_t    path_len = strlen(path);
    const esp_err_t err = path_len > 0 && path[path_len - 1] == '/' ? sd.delete_directory(path) : sd.delete_file(path);
    if (err == ESP_OK)
    {
        return json_result(nullptr, 204);
    }

    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }
    cJSON_AddStringToObject(root, "status", "error");
    cJSON_AddStringToObject(root, "reason", esp_err_to_name(err));

    // ESP_ERR_INVALID_SIZE: directory nests deeper than sd_tree::kMaxDepth (or its paths are too long). Not "busy".
    // ESP_ERR_INVALID_SIZE: directory nests deeper than sd_tree::kMaxDepth (or its paths are too long).
    // ESP_ERR_TIMEOUT (503 via status_for_error): the 30 s delete deadline ended; part of the content is already gone.
    const int status = err == ESP_ERR_INVALID_SIZE ? 422 : status_for_error(err, 400);
    return json_result(root, status);
}

MiddlewareJsonResult m_vin_get()
{
    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }

    cJSON_AddStringToObject(root, "vin", OBD2::getInstance().getVIN().c_str());

    return json_result(root);
}

MiddlewareJsonResult m_dtc_get(int mode)
{
    cJSON* root  = cJSON_CreateObject();
    cJSON* items = cJSON_CreateArray();
    if (root == nullptr || items == nullptr)
    {
        cJSON_Delete(root);
        cJSON_Delete(items);
        return json_result(nullptr, 500);
    }
    int  global_count      = 0;
    bool allocation_failed = false;

    const bool valid_mode = mode == -1 || mode == MODE_DTCS || mode == MODE_PENDING_DTCS || mode == MODE_PERMANENT_DTCS;

    auto add_dtc_section = [&](int target_mode, const char* name)
    {
        if (mode == -1 || mode == target_mode)
        {
            global_count++;

            cJSON* item    = cJSON_CreateObject();
            cJSON* section = cJSON_CreateArray();
            if (item == nullptr || section == nullptr)
            {
                cJSON_Delete(item);
                cJSON_Delete(section);
                allocation_failed = true;
                return;
            }
            int dtc_count = 0;

            std::vector<std::string> dtc = OBD2::getInstance().getDTC(static_cast<uint8_t>(target_mode));

            for (const auto& d : dtc)
            {
                cJSON_AddItemToArray(section, cJSON_CreateString(d.c_str()));
                dtc_count++;
            }

            cJSON_AddNumberToObject(item, "mode", target_mode);
            cJSON_AddStringToObject(item, "type", name);
            cJSON_AddItemToObject(item, "dtc", section);
            cJSON_AddNumberToObject(item, "dtc_count", dtc_count);

            cJSON_AddItemToArray(items, item);
        }
    };

    add_dtc_section(MODE_DTCS, "confirmed_dtcs");
    add_dtc_section(MODE_PENDING_DTCS, "pending_dtcs");
    add_dtc_section(MODE_PERMANENT_DTCS, "permanent_dtcs");

    if (allocation_failed)
    {
        cJSON_Delete(items);
        cJSON_Delete(root);
        return json_result(nullptr, 500);
    }

    cJSON_AddItemToObject(root, "dtcs", items);
    cJSON_AddNumberToObject(root, "count", global_count);
    cJSON_AddStringToObject(root, "status", valid_mode ? "success" : "error");
    if (!valid_mode)
    {
        cJSON_AddStringToObject(root, "reason", "Unsupported DTC mode");
    }

    return json_result(root, valid_mode ? 200 : 422);
}

struct DtcDbFile
{
    stored_file::DeviceFile file = stored_file::deviceFile();
    dtc_db::Header          header{false, false, 0, nullptr};
    esp_err_t               lease_error = ESP_OK;
    bool                    flash_busy  = false;
    int                     open_errno  = 0;

    bool usable() const { return file.get() != nullptr && header.valid; }

    // Opens `path` and checks the header against the file size (fstat: no FAT chain walk). Cost: one 128-byte read.
    void open(const char* path)
    {
        header      = {false, false, 0, nullptr};
        open_errno  = 0;
        const auto medium = stored_file::mediumFor(path);
        lease_error = file.enter(path, medium, SD_OPERATION_TIMEOUT);
        flash_busy = medium == stored_file::Medium::Flash && lease_error == ESP_ERR_INVALID_STATE;
        if (lease_error != ESP_OK)
        {
            header.reason = flash_busy ? "Stored file busy" :
                            lease_error == ESP_ERR_TIMEOUT ? "SD card busy" : "SD card not available";
            return;
        }
        open_errno = file.openRead();
        if (open_errno != 0)
        {
            header.reason = is_confirmed_missing_errno(open_errno) ? "File not found" : "Failed to open the file";
            return;
        }
        struct stat st = {};
        uint8_t     head[dtc_db::kRecordSize];
        if (fstat(fileno(file.get()), &st) != 0 || st.st_size < 0)
        {
            header.reason = "Failed to read the file size";
            return;
        }
        const bool   has_head = st.st_size >= static_cast<off_t>(sizeof(head));
        const size_t got      = has_head ? fread(head, 1, sizeof(head), file.get()) : 0;
        if (has_head && got != sizeof(head))
        {
            header.reason = "Failed to read the file";
            return;
        }
        header = dtc_db::check(head, got, static_cast<uint64_t>(st.st_size));
    }
};

// Opens the first usable candidate (the configured path, then /defaults/dtcs.bin). `skipped` is the configured path and
// why it was passed over (busy, unreadable or invalid; not when it is absent), or nullptr. On failure db describes the last candidate. The paths point into `configured`.
static void dtc_db_open_active(const FixedText<256>& configured, DtcDbFile& db, const char*& path, const char*& skipped,
                               const char*& skipped_reason)
{
    const char*  candidates[2]   = {nullptr, nullptr};
    const size_t candidate_count = storage_paths::dtcCandidates(configured.c_str(), candidates);
    skipped                      = nullptr;
    skipped_reason               = nullptr;
    for (size_t i = 0; i < candidate_count; i++)
    {
        path = candidates[i];
        db.open(path);
        if (db.usable() || db.flash_busy)
        {
            return;
        }
        // A file that is simply absent (or a card that is not mounted) is the normal "use the built-in copy" case.
        const bool absent = (db.lease_error != ESP_OK && db.lease_error != ESP_ERR_TIMEOUT) ||
                            (db.open_errno != 0 && is_confirmed_missing_errno(db.open_errno));
        if (i + 1 < candidate_count && !absent)
        {
            skipped        = path;
            skipped_reason = db.header.reason;
        }
    }
}

MiddlewareJsonResult m_dtc_description_get(const char* target_codes[], size_t count)
{
    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        ESP_LOGE(TAG, "OOM building DTC description response");
        return json_result(nullptr, 500);
    }

    // An override that is missing, busy or invalid falls through to the built-in copy. Do not add OBD or settings calls
    // while db is open: it may hold the SD lease.
    const FixedText<256> configured = SUPERVISOR::getInstance().get_dtc_desc_path();
    DtcDbFile   db;
    const char* path           = storage_paths::kDefaultDtcs;
    const char* skipped        = nullptr;
    const char* skipped_reason = nullptr;
    dtc_db_open_active(configured, db, path, skipped, skipped_reason);
    if (skipped != nullptr)
    {
        ESP_LOGW(TAG, "DTC file %s skipped: %s", skipped, skipped_reason);
    }

    if (!db.usable())
    {
        if (db.flash_busy)
        {
            cJSON_Delete(root);
            return json_result(json_error_body("Stored file busy", "BUSY"), 503);
        }
        if (db.lease_error != ESP_OK)
        {
            cJSON_Delete(root);
            return sd_operation_error(db.lease_error);
        }
        const bool     missing = db.open_errno != 0 && is_confirmed_missing_errno(db.open_errno);
        FixedText<96> suffix;
        suffix.set(": ").append(db.header.reason != nullptr ? db.header.reason : "not usable");
        return dtc_db_io_error(root, "DTC file ", path, missing ? " not found" : suffix.c_str(), missing ? 404 : 500);
    }

    cJSON* dtcs_array = cJSON_CreateArray();
    if (dtcs_array == nullptr)
    {
        cJSON_Delete(root);
        ESP_LOGE(TAG, "OOM building DTC description array");
        return json_result(nullptr, 500);
    }

    FILE* const f    = db.file.get();
    auto        read = [f](uint32_t offset, char* out, size_t len) {
        return fseek(f, static_cast<long>(offset), SEEK_SET) == 0 && fread(out, 1, len, f) == len && ferror(f) == 0;
    };
    char desc_buf[dtc_db::kDescBuf];

    for (size_t i = 0; i < count; i++)
    {
        cJSON* item = cJSON_CreateObject();
        if (item == nullptr)
        {
            cJSON_Delete(dtcs_array);
            cJSON_Delete(root);
            ESP_LOGE(TAG, "OOM building DTC description item");
            return json_result(nullptr, 500);
        }
        cJSON_AddStringToObject(item, "dtc", target_codes[i]);

        const dtc_db::Lookup look = dtc_db::find(read, db.header.count, target_codes[i], desc_buf);
        if (look == dtc_db::Lookup::ReadError)
        {
            cJSON_Delete(item);
            cJSON_Delete(dtcs_array);
            return dtc_db_io_error(root, "Failed to read file ", path, "", 500);
        }
        cJSON_AddStringToObject(item, "description", look == dtc_db::Lookup::Found ? desc_buf : "Description not found");
        cJSON_AddItemToArray(dtcs_array, item);
    }

    if (db.file.close() != 0)
    {
        cJSON_Delete(dtcs_array);
        return dtc_db_io_error(root, "Failed to close file ", path, "", 500);
    }

    cJSON_AddStringToObject(root, "status", "success");
    cJSON_AddNumberToObject(root, "dtc_count", count);
    cJSON_AddItemToObject(root, "dtcs", dtcs_array);
    return json_result(root);
}

MiddlewareJsonResult m_dtc_db_get(const char* path)
{
    const FixedText<256> configured = SUPERVISOR::getInstance().get_dtc_desc_path();
    DtcDbFile   db;
    const char* reported       = path;
    const char* skipped        = nullptr;
    const char* skipped_reason = nullptr;
    if (path != nullptr)
    {
        db.open(path);
        if (!db.flash_busy && db.lease_error != ESP_OK)
        {
            return sd_operation_error(db.lease_error);
        }
    }
    else
    {
        dtc_db_open_active(configured, db, reported, skipped, skipped_reason);
    }
    db.file.reset();
    if (db.flash_busy)
    {
        return json_result(json_error_body("Stored file busy", "BUSY"), 503);
    }

    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }
    cJSON_AddStringToObject(root, "status", "success");
    cJSON_AddStringToObject(root, "path", reported);
    cJSON_AddBoolToObject(root, "valid", db.header.valid);
    cJSON_AddStringToObject(root, "format", db.header.v1 ? "v1" : "unknown");
    cJSON_AddNumberToObject(root, "count", db.header.count);
    if (db.header.reason != nullptr)
    {
        cJSON_AddStringToObject(root, "reason", db.header.reason);
    }
    if (skipped != nullptr)
    {
        cJSON* s = cJSON_AddObjectToObject(root, "skipped");
        if (s == nullptr)
        {
            cJSON_Delete(root);
            return json_result(nullptr, 500);
        }
        cJSON_AddStringToObject(s, "path", skipped);
        cJSON_AddStringToObject(s, "reason", skipped_reason != nullptr ? skipped_reason : "Not usable");
    }
    return json_result(root);
}

// REST routes that put OBD requests on the bus (OBD_REQUEST_ROUTES in api_routes.hpp) run only in Monitor mode. The guard
// checks the mode under the mode lock and, while it lives, keeps Raw mode from starting; it is held for the whole request.
static bool obd_request_refused(const can_mode_service::ObdRequestGuard& guard, MiddlewareJsonResult& out)
{
    switch (guard.state())
    {
        case can_mode_service::ObdRequestGuard::State::allowed:
            return false;
        case can_mode_service::ObdRequestGuard::State::rawMode:
            out = json_result(json_error_body("Raw CAN mode is active; leave it first", "RAW_MODE"), 409);
            return true;
        default:
            out = json_result(json_error_body("A CAN mode change is in progress", "BUSY"), 503);
            return true;
    }
}

MiddlewareJsonResult m_vin_request()
{
    const can_mode_service::ObdRequestGuard modeGuard;
    MiddlewareJsonResult                    refused = json_result(nullptr, 500);
    if (obd_request_refused(modeGuard, refused))
    {
        return refused;
    }
    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }
    esp_err_t err = OBD2::getInstance().requestVIN();

    if (err == ESP_OK)
    {
        cJSON_AddStringToObject(root, "status", "success");
    }
    else
    {
        cJSON_AddStringToObject(root, "status", "error");
        cJSON_AddStringToObject(root, "reason", esp_err_to_name(err));
    }

    return json_result(root, err == ESP_OK ? 200 : status_for_error(err, 503, Fault::Bus));
}

MiddlewareJsonResult m_dtc_request(int mode)
{
    const can_mode_service::ObdRequestGuard modeGuard;
    MiddlewareJsonResult                    refused = json_result(nullptr, 500);
    if (obd_request_refused(modeGuard, refused))
    {
        return refused;
    }
    const bool supported_mode = mode == MODE_DTCS || mode == MODE_PENDING_DTCS || mode == MODE_PERMANENT_DTCS;
    if (mode != -1 && !supported_mode)
    {
        cJSON* root = cJSON_CreateObject();
        if (root == nullptr)
        {
            return json_result(nullptr, 500);
        }

        cJSON_AddStringToObject(root, "status", "error");
        cJSON_AddStringToObject(root, "reason", "Unsupported DTC mode");
        return json_result(root, 422);
    }

    // A DTC request blocks its worker for up to ~11 s (all modes) or 500 ms+ per mode: one request at a time over all modes, so
    // concurrent refreshes cannot starve the REST workers (WEB-7). Invalid modes above do not take the slot.
    static SingleFlight dtcFlight;
    SingleFlight::Guard slot(dtcFlight);
    if (!slot.held())
    {
        MiddlewareJsonResult busy = json_result(json_error_body("Another DTC request is already running", http_error::kBusy), 503);
        busy.retry_after_s        = 5;
        return busy;
    }

    if (mode != -1)
    {
        const esp_err_t err = OBD2::getInstance().requestDTC(mode);

        cJSON* root = cJSON_CreateObject();
        if (root == nullptr)
        {
            return json_result(nullptr, 500);
        }
        if (err == ESP_OK)
        {
            cJSON_AddStringToObject(root, "status", "success");
            // add DTC data here
        }
        else
        {
            cJSON_AddStringToObject(root, "status", "error");
            cJSON_AddStringToObject(root, "reason", esp_err_to_name(err));
        }
        return json_result(root, err == ESP_OK ? 200 : status_for_error(err, 422, Fault::Bus));
    }

    struct DtcRequestResult
    {
        uint8_t     mode;
        const char* name;
        esp_err_t   error;
    } results[] = {{MODE_DTCS, "confirmed", ESP_OK},
                   {MODE_PENDING_DTCS, "pending", ESP_OK},
                   {MODE_PERMANENT_DTCS, "permanent", ESP_OK}};

    int       success_count = 0;
    esp_err_t first_error   = ESP_OK;
    for (auto& result : results)
    {
        result.error = OBD2::getInstance().requestDTC(result.mode);
        if (result.error == ESP_OK)
        {
            success_count++;
        }
        else if (first_error == ESP_OK)
        {
            first_error = result.error;
        }
    }

    cJSON* root             = cJSON_CreateObject();
    cJSON* successful_modes = cJSON_CreateArray();
    cJSON* failed_modes     = cJSON_CreateArray();
    if (root == nullptr || successful_modes == nullptr || failed_modes == nullptr)
    {
        cJSON_Delete(root);
        cJSON_Delete(successful_modes);
        cJSON_Delete(failed_modes);
        return json_result(nullptr, 500);
    }

    FixedText<> failure_reason;
    failure_reason.set("DTC request failed for:");
    bool has_failures = false;
    for (const auto& result : results)
    {
        if (result.error == ESP_OK)
        {
            cJSON_AddItemToArray(successful_modes, cJSON_CreateNumber(result.mode));
            continue;
        }

        cJSON* failed_mode = cJSON_CreateObject();
        if (failed_mode == nullptr)
        {
            cJSON_Delete(root);
            cJSON_Delete(successful_modes);
            cJSON_Delete(failed_modes);
            return json_result(nullptr, 500);
        }
        cJSON_AddNumberToObject(failed_mode, "mode", result.mode);
        cJSON_AddStringToObject(failed_mode, "error", esp_err_to_name(result.error));
        cJSON_AddItemToArray(failed_modes, failed_mode);

        failure_reason.append(has_failures ? ", " : " ").append(result.name).append(" (").append(esp_err_to_name(result.error)).append(")");
        has_failures = true;
    }

    cJSON_AddItemToObject(root, "successful_modes", successful_modes);
    cJSON_AddItemToObject(root, "failed_modes", failed_modes);

    if (success_count == static_cast<int>(sizeof(results) / sizeof(results[0])))
    {
        cJSON_AddStringToObject(root, "status", "success");
        return json_result(root, 200);
    }
    if (success_count > 0)
    {
        cJSON_AddStringToObject(root, "status", "partial_success");
        cJSON_AddStringToObject(root, "reason", failure_reason.c_str());
        return json_result(root, 200);
    }

    cJSON_AddStringToObject(root, "status", "error");
    cJSON_AddStringToObject(root, "reason", failure_reason.c_str());
    return json_result(root, status_for_error(first_error, 422, Fault::Bus));
}

MiddlewareJsonResult m_clear_dtc_request()
{
    const can_mode_service::ObdRequestGuard modeGuard;
    MiddlewareJsonResult                    refused = json_result(nullptr, 500);
    if (obd_request_refused(modeGuard, refused))
    {
        return refused;
    }
    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }

    // Authorisation is the caller's job: the route is gated by a Bearer session (api_routes.hpp). No second token.
    esp_err_t err = OBD2::getInstance().requestClearDTCs();

    if (err == ESP_OK)
    {
        cJSON_AddStringToObject(root, "status", "success");
    }
    else
    {
        cJSON_AddStringToObject(root, "status", "error");
        cJSON_AddStringToObject(root, "reason", esp_err_to_name(err));
    }

    return json_result(root, err == ESP_OK ? 200 : status_for_error(err, 503, Fault::Bus));
}

MiddlewareJsonResult m_static_pid_request()
{
    const can_mode_service::ObdRequestGuard modeGuard;
    MiddlewareJsonResult                    refused = json_result(nullptr, 500);
    if (obd_request_refused(modeGuard, refused))
    {
        return refused;
    }
    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }
    OBD2::getInstance().pollRequestStaticPids();

    cJSON_AddStringToObject(root, "status", "success");

    return json_result(root, 200);
}

esp_err_t pid_stream_packet_get(uint16_t pid, uint8_t* out_packet)
{
    size_t offset = 0;

    // 8 bit message type
    out_packet[offset++] = MSG_TYPE_PID;

    // Length
    out_packet[offset++] = PID_STREAM_PACKET_SIZE - 2;

    // 32 bit pid
    out_packet[offset++] = (pid >> 0) & 0xFF;
    out_packet[offset++] = (pid >> 8) & 0xFF;
    out_packet[offset++] = (pid >> 16) & 0xFF;
    out_packet[offset++] = (pid >> 24) & 0xFF;

    // float value
    uint32_t float_bits;
    float    float_value = OBD2::getInstance().getValue(pid);
    memcpy(&float_bits, &float_value, sizeof(float_value));
    out_packet[offset++] = (float_bits >> 0) & 0xFF;
    out_packet[offset++] = (float_bits >> 8) & 0xFF;
    out_packet[offset++] = (float_bits >> 16) & 0xFF;
    out_packet[offset++] = (float_bits >> 24) & 0xFF;

    // 32 bit lastUpdated
    uint32_t lastUpdated = OBD2::getInstance().getLastUpdated(pid);
    out_packet[offset++] = (lastUpdated >> 0) & 0xFF;
    out_packet[offset++] = (lastUpdated >> 8) & 0xFF;
    out_packet[offset++] = (lastUpdated >> 16) & 0xFF;
    out_packet[offset++] = (lastUpdated >> 24) & 0xFF;

    // 32 bit interval
    uint32_t updateInterval_ms = OBD2::getInstance().getUpdateInterval(pid);
    out_packet[offset++]       = (updateInterval_ms >> 0) & 0xFF;
    out_packet[offset++]       = (updateInterval_ms >> 8) & 0xFF;
    out_packet[offset++]       = (updateInterval_ms >> 16) & 0xFF;
    out_packet[offset++]       = (updateInterval_ms >> 24) & 0xFF;

    // 8 bit isSupported
    out_packet[offset++] = OBD2::getInstance().isSup(pid) ? 1 : 0;

    // 8 bit isValid
    out_packet[offset++] = OBD2::getInstance().isValid(pid) ? 1 : 0;

    return ESP_OK;
}

esp_err_t can_status_packet_get(uint8_t* out_packet)
{
    size_t offset = 0;

    // 8 bit message type
    out_packet[offset++] = MSG_TYPE_CAN_STATUS;

    // Length
    out_packet[offset++] = CAN_STATUS_PACKET_SIZE - 2;

    // 8 bit state
    const auto& state    = CanDriver::getInstance().getState();
    out_packet[offset++] = static_cast<uint8_t>(state);

    // float utilization
    float    utilization = OBD2::getInstance().getPollTaskUtilization();
    uint32_t float_bits;
    memcpy(&float_bits, &utilization, sizeof(utilization));
    out_packet[offset++] = (float_bits >> 0) & 0xFF;
    out_packet[offset++] = (float_bits >> 8) & 0xFF;
    out_packet[offset++] = (float_bits >> 16) & 0xFF;
    out_packet[offset++] = (float_bits >> 24) & 0xFF;

    // float battery voltage
    float battery_voltage = SUPERVISOR::getInstance().get_battery_voltage();
    if (std::isnan(battery_voltage))
    {
        battery_voltage = 0.0f;  // unknown
    }
    memcpy(&float_bits, &battery_voltage, sizeof(battery_voltage));
    out_packet[offset++] = (float_bits >> 0) & 0xFF;
    out_packet[offset++] = (float_bits >> 8) & 0xFF;
    out_packet[offset++] = (float_bits >> 16) & 0xFF;
    out_packet[offset++] = (float_bits >> 24) & 0xFF;

    // 8 bit isBusConnected
    out_packet[offset++] = CanDriver::getInstance().isBusConnected() ? 1 : 0;

    return ESP_OK;
}

MiddlewareJsonResult m_pid_def_delete(int filter_id)
{
    const esp_err_t err = OBD2::getInstance().removePID(filter_id);
    if (err == ESP_OK)
    {
        return json_result(nullptr, 204);
    }

    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }
    cJSON_AddStringToObject(root, "status", "error");
    cJSON_AddStringToObject(root, "reason", esp_err_to_name(err));
    return json_result(root, status_for_error(err, 404));
}

static cJSON* pid_put_error(const char* reason)
{
    cJSON* root = cJSON_CreateObject();
    if (root != nullptr)
    {
        cJSON_AddStringToObject(root, "status", "error");
        cJSON_AddStringToObject(root, "reason", reason);
    }
    return root;
}

static auto pid_save_step(SUPERVISOR& sup)
{
    return [&sup](const char* path) {
        const SUPERVISOR::PidDefinitionSaveResult r = sup.save_pid_def_to_json(path);
        return pid_apply::SaveOutcome{r.error, r.sd_card_busy};
    };
}

static auto pid_persist_step(SUPERVISOR& sup)
{
    return [&sup](const char* path) { return sup.set_active_pid_def_path(path); };
}

// Error answer of a failed pid save, shared by POST /pid_def/save and PUT /pid_def. Only call when r.error != ESP_OK or
// r.pathNotPersisted.
static MiddlewareJsonResult pid_save_failure(const pid_apply::Result& r)
{
    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }
    cJSON_AddStringToObject(root, "status", "error");
    if (r.error == ESP_OK)
    {
        // The copy is on flash, but NVS still names the read-only file.
        cJSON_AddStringToObject(root, "reason", "Saved, but pid_def_path was not updated");
        cJSON_AddStringToObject(root, "pid_def_path", r.target);
        return json_result(root, 500);
    }
    cJSON_AddStringToObject(root, "reason", r.sdBusy ? "SD card busy" : esp_err_to_name(r.error));
    const int status =
        r.sdBusy || r.error == ESP_ERR_INVALID_STATE ? 503 : status_for_error(r.error, 400);
    return json_result(root, status);
}

// Parse and replace the live set; saves to the active file only when `save` is set (PUT), never for a load.
static cJSON* pid_def_apply(cJSON* data, int* http_status, bool save)
{
    if (http_status != nullptr)
    {
        *http_status = 204;
    }

    std::vector<PIDDefinitionData> definitions;
    const pidjson::ParseResult     parsed = pidjson::parse(data, definitions, heap_caps_get_free_size(MALLOC_CAP_8BIT));
    if (!parsed.ok)
    {
        if (http_status != nullptr)
        {
            *http_status = parsed.httpStatus;
        }
        return pid_put_error(parsed.reason);
    }

    SUPERVISOR& sup     = SUPERVISOR::getInstance();
    auto        replace = [&]() { return OBD2::getInstance().replacePIDDefinitions(definitions); };
    const pid_apply::Result saved =
        save ? pid_apply::replaceAndSave(sup.get_pid_def_path().c_str(), replace, pid_save_step(sup),
                                         pid_persist_step(sup))
             : pid_apply::replaceOnly(replace);

    if (!saved.replaced)
    {
        if (http_status != nullptr)
        {
            *http_status = status_for_error(saved.error, 422);
        }
        return pid_put_error(esp_err_to_name(saved.error));
    }

    // The live set is replaced. A failed save leaves it live and answers like POST /pid_def/save.
    if (saved.error != ESP_OK || saved.pathNotPersisted)
    {
        MiddlewareJsonResult failure = pid_save_failure(saved);
        if (http_status != nullptr)
        {
            *http_status = failure.http_status;
        }
        return failure.body;
    }

    // There is deliberately no success JSON tree.
    if (http_status != nullptr)
    {
        *http_status = 204;
    }
    return nullptr;
}

cJSON* m_pid_def_put(cJSON* data, int* http_status)
{
    return pid_def_apply(data, http_status, true);
}

cJSON* m_pid_def_replace(cJSON* data, int* http_status)
{
    return pid_def_apply(data, http_status, false);
}

MiddlewareJsonResult m_pid_def_post(cJSON* data)
{
    if (data == nullptr || !cJSON_IsArray(data))
    {
        return json_result(json_error_body("Payload must be a JSON array"), 400);
    }

    int success_count  = 0;
    int error_count    = 0;
    int failure_status = 422;

    cJSON* added_array  = cJSON_CreateArray();
    cJSON* failed_array = cJSON_CreateArray();
    if (added_array == nullptr || failed_array == nullptr)
    {
        cJSON_Delete(added_array);
        cJSON_Delete(failed_array);
        return json_result(nullptr, 500);
    }

    cJSON* item = nullptr;

    cJSON_ArrayForEach(item, data)
    {
        if (!cJSON_IsObject(item))
        {
            cJSON* fail_obj = cJSON_CreateObject();
            cJSON_AddNullToObject(fail_obj, "pid");
            cJSON_AddStringToObject(fail_obj, "error", esp_err_to_name(ESP_ERR_INVALID_ARG));
            cJSON_AddItemToArray(failed_array, fail_obj);

            error_count++;
            continue;
        }

        cJSON* pid      = cJSON_GetObjectItem(item, "pid");
        // Same field rules as PUT and the SD load (pid_json.cpp); only the optional fields and the interval floor differ.
        PIDDefinitionData def   = {};
        const bool        valid = pidjson::parseAddItem(item, def);
        if (!valid)
        {
            cJSON* fail_obj = cJSON_CreateObject();
            if (cJSON_IsNumber(pid) && std::isfinite(pid->valuedouble) && pid->valuedouble >= 0 &&
                pid->valuedouble <= std::numeric_limits<uint16_t>::max() &&
                std::floor(pid->valuedouble) == pid->valuedouble)
            {
                cJSON_AddNumberToObject(fail_obj, "pid", pid->valuedouble);
            }
            else
            {
                cJSON_AddNullToObject(fail_obj, "pid");
            }
            cJSON_AddStringToObject(fail_obj, "error", esp_err_to_name(ESP_ERR_INVALID_ARG));
            cJSON_AddItemToArray(failed_array, fail_obj);
            error_count++;
            continue;
        }

        const uint16_t parsed_pid = def.pid;
        esp_err_t      err        = OBD2::getInstance().addPID(
            def.id, def.mode, def.pid, def.len, std::move(def.name), std::move(def.unit), std::move(def.description),
            std::move(def.formula), def.minValue, def.maxValue, def.priority, def.updateInterval_ms, def.color,
            std::move(def.icon));

        if (err == ESP_OK)
        {
            cJSON_AddItemToArray(added_array, cJSON_CreateNumber(parsed_pid));
            success_count++;
        }
        else
        {
            cJSON* fail_obj = cJSON_CreateObject();
            cJSON_AddNumberToObject(fail_obj, "pid", parsed_pid);
            cJSON_AddStringToObject(fail_obj, "error", esp_err_to_name(err));
            cJSON_AddItemToArray(failed_array, fail_obj);
            error_count++;
            const int item_status = status_for_error(err, 422);
            if (item_status == 503 || item_status == 500)
            {
                failure_status = item_status;
            }
        }
    }

    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        cJSON_Delete(added_array);
        cJSON_Delete(failed_array);
        return json_result(nullptr, 500);
    }

    cJSON_AddItemToObject(root, "added", added_array);
    cJSON_AddItemToObject(root, "failed", failed_array);

    if (error_count > 0 && success_count == 0)
    {
        cJSON_AddStringToObject(root, "status", "error");
        cJSON_AddStringToObject(root, "reason", "All items failed validation or hardware addition.");
    }
    else if (error_count > 0)
    {
        cJSON_AddStringToObject(root, "status", "partial_success");
        cJSON_AddStringToObject(root, "reason", "Some items were added, but others encountered errors.");
    }
    else
    {
        cJSON_AddStringToObject(root, "status", "success");
    }

    return json_result(root, (error_count > 0 && success_count == 0) ? failure_status : 200);
}

static constexpr const char* kPidPathReason = "pid_def_path must be under /sdcard, /defaults or /userdata";

// Save writes the PID file at pid_def_path (default: the active one). A path under /defaults is read-only: the file is
// written as a copy under /userdata (storage_paths::saveAsTarget) and that copy becomes the active pid_def_path.
MiddlewareJsonResult m_pid_def_save(cJSON* payload)
{
    SUPERVISOR&    sup    = SUPERVISOR::getInstance();
    FixedText<256> target = sup.get_pid_def_path();

    if (payload != nullptr)
    {
        if (!cJSON_IsObject(payload))
        {
            return json_result(json_error_body("Payload must be a JSON object"), 400);
        }

        cJSON* obj = cJSON_GetObjectItemCaseSensitive(payload, "pid_def_path");
        if (!cJSON_IsString(obj) || obj->valuestring == nullptr)
        {
            return json_result(json_error_body("Missing or invalid 'pid_def_path' in payload"), 400);
        }
        if (!settings_validation::sdPathValid(obj->valuestring) || !storage_paths::valid(obj->valuestring))
        {
            return json_result(json_error_body(kPidPathReason), 400);
        }
        target.set(obj->valuestring);
    }

    pid_apply::Result r;
    if (!pid_apply::resolveTarget(target.c_str(), r.target, sizeof(r.target), r.saveAs))
    {
        return json_result(json_error_body("Cannot derive a /userdata name for the read-only file"), 400);
    }
    pid_apply::saveTarget(r, pid_save_step(sup), pid_persist_step(sup));

    if (r.error != ESP_OK || r.pathNotPersisted)
    {
        return pid_save_failure(r);
    }

    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }
    cJSON_AddStringToObject(root, "status", "success");
    cJSON_AddStringToObject(root, "pid_def_path", r.target);
    cJSON_AddBoolToObject(root, "saved_as", r.saveAs);
    return json_result(root, 200);
}

constexpr size_t kMaxPidFiles = 48;

// Appends "<dir>/<name>.json" regular files of one flat directory to `files`. A missing directory adds nothing.
static bool list_pid_dir(const char* dir, cJSON* files, size_t& count, bool& truncated, bool& busy)
{
    bool ok = true;
    const esp_err_t listed = stored_file::listDevice(dir, SD_OPERATION_TIMEOUT, [&](const char* name)
    {
        if (!storage_paths::listableName(name))
        {
            return true;
        }
        char path[storage_paths::kListNameMax + 20];
        if (!storage_paths::joinPath(dir, name, path, sizeof(path)))
        {
            return true;
        }
        struct stat st;
        if (stat(path, &st) != 0 || !S_ISREG(st.st_mode))
        {
            return true;
        }
        if (count >= kMaxPidFiles)
        {
            truncated = true;
            return false;
        }
        cJSON* item = cJSON_CreateObject();
        if (item == nullptr)
        {
            ok = false;
            return false;
        }
        cJSON_AddItemToArray(files, item);  // owned by the array from here on
        count++;
        if (cJSON_AddStringToObject(item, "path", path) == nullptr ||
            cJSON_AddNumberToObject(item, "size", static_cast<double>(st.st_size)) == nullptr ||
            cJSON_AddStringToObject(item, "root", storage_paths::rootName(path)) == nullptr ||
            cJSON_AddBoolToObject(item, "read_only", storage_paths::readOnly(path)) == nullptr)
        {
            ok = false;
            return false;
        }
        return true;
    });
    busy = busy || listed == ESP_ERR_TIMEOUT;
    return ok;
}

// GET /pid_files: *.json in /defaults, /userdata and /sdcard/config (flat), at most kMaxPidFiles. A missing mount or card
// just contributes nothing; a busy card answers 503 rather than a short list.
MiddlewareJsonResult m_pid_files_get()
{
    cJSON* root  = cJSON_CreateObject();
    cJSON* files = root != nullptr ? cJSON_AddArrayToObject(root, "files") : nullptr;
    if (files == nullptr)
    {
        cJSON_Delete(root);
        return json_result(nullptr, 500);
    }
    size_t count     = 0;
    bool   truncated = false;
    bool   busy      = false;
    const bool ok = list_pid_dir(storage_paths::kDefaults, files, count, truncated, busy) &&
                    list_pid_dir(storage_paths::kUserdata, files, count, truncated, busy) &&
                    list_pid_dir("/sdcard/config", files, count, truncated, busy);
    if (ok && busy)
    {
        cJSON_Delete(root);
        return json_result(json_error_body("SD card busy", "BUSY"), 503);
    }
    const FixedText<256> active = SUPERVISOR::getInstance().get_pid_def_path();
    if (!ok || cJSON_AddStringToObject(root, "status", "success") == nullptr ||
        cJSON_AddStringToObject(root, "pid_def_path", active.c_str()) == nullptr ||
        cJSON_AddBoolToObject(root, "truncated", truncated) == nullptr)
    {
        cJSON_Delete(root);
        return json_result(nullptr, 500);
    }
    return json_result(root, 200);
}

static MiddlewareJsonResult pid_file_problem(pid_file_store::Status s, const char* reason = nullptr, int http = 0)
{
    const pid_file_store::Problem p = pid_file_store::describe(s);
    return json_result(json_error_body(reason != nullptr ? reason : p.reason, p.code), http != 0 ? http : p.http);
}

// PUT /pid_files/userdata/<name>: validate the body as a PID array and store its canonical JSON (temp file and rename).
MiddlewareJsonResult m_pid_file_put(const char* rest, const cJSON* array)
{
    pid_file_store::Ref ref;
    if (!pid_file_store::parseRest(rest, ref))
    {
        return pid_file_problem(pid_file_store::Status::BadName);
    }
    if (ref.defaults)
    {
        return pid_file_problem(pid_file_store::Status::ReadOnly);
    }
    SingleFlight::Guard slot(pid_file_store::flight());
    if (!slot.held())
    {
        return json_result(json_error_body("Another PID file change is running", "BUSY"), 503);
    }
    size_t total = 0;
    size_t used  = 0;
    if (esp_littlefs_info("userdata", &total, &used) != ESP_OK || used > total)
    {
        return pid_file_problem(pid_file_store::Status::IoError);
    }
    const char* reason = nullptr;
    int         http   = 0;
    size_t      count  = 0;
    const auto  st     = pid_file_store::put(pid_file_store::Dirs{}, ref, array, total - used, &reason, &http, &count,
                                              heap_caps_get_free_size(MALLOC_CAP_8BIT));
    if (st != pid_file_store::Status::Ok && st != pid_file_store::Status::Created)
    {
        return pid_file_problem(st, reason, http);
    }
    char path[storage_paths::kListNameMax + 20];
    cJSON* root = cJSON_CreateObject();
    if (root == nullptr || !pid_file_store::pathFor(pid_file_store::Dirs{}, ref, path, sizeof(path)) ||
        cJSON_AddStringToObject(root, "status", "success") == nullptr ||
        cJSON_AddStringToObject(root, "path", path) == nullptr ||
        cJSON_AddBoolToObject(root, "created", st == pid_file_store::Status::Created) == nullptr ||
        cJSON_AddNumberToObject(root, "count", static_cast<double>(count)) == nullptr)
    {
        cJSON_Delete(root);
        return json_result(nullptr, 500);
    }
    return json_result(root, response_rules::putStatus(st == pid_file_store::Status::Created));
}

static MiddlewareJsonResult dashboards_problem(dashboards_store::Status s)
{
    const dashboards_store::Problem p = dashboards_store::describe(s);
    return json_result(json_error_body(p.reason, p.code), p.http);
}

// PUT /dashboards: `body` is the raw request body (len bytes, already capped and budget-checked). Stored as received at
// dashboards_path; an SD target holds the SD lease for the whole write.
MiddlewareJsonResult m_dashboards_put(const char* body, size_t len)
{
    // Shared with GET /dashboards: a read's recover() must never run between this write's two renames.
    SingleFlight::Guard slot(dashboards_store::flight());
    if (!slot.held())
    {
        return dashboards_problem(dashboards_store::Status::Busy);
    }
    FixedText<256> path = SUPERVISOR::getInstance().get_dashboards_path();
    if (!dashboards_store::settingValid(path.c_str()))
    {
        path.set(storage_paths::kDefaultDashboards);
    }
    auto file = stored_file::deviceFile();
    const auto quota = [](size_t& freeBytes)
    {
        size_t total = 0;
        size_t used  = 0;
        if (esp_littlefs_info("userdata", &total, &used) != ESP_OK || used > total)
        {
            return false;
        }
        freeBytes = total - used;
        return true;
    };
    const auto target = dashboards_store::prepareWrite(file, path.c_str(), SD_OPERATION_TIMEOUT, quota);
    if (target.sdError != ESP_OK)
    {
        return json_result(json_error_body(target.sdError == ESP_ERR_TIMEOUT ? "SD card busy" : "SD card not available",
                                           "SD_UNAVAILABLE"), 503);
    }
    if (target.status != dashboards_store::Status::Ok)
    {
        return dashboards_problem(target.status);
    }
    const auto st = dashboards_store::put(slot, file, path.c_str(), body, len, target.freeBytes);
    file.reset();
    if (st != dashboards_store::Status::Ok && st != dashboards_store::Status::Created)
    {
        return dashboards_problem(st);
    }
    cJSON* root = cJSON_CreateObject();
    if (root == nullptr || cJSON_AddStringToObject(root, "status", "success") == nullptr ||
        cJSON_AddStringToObject(root, "path", path.c_str()) == nullptr ||
        cJSON_AddBoolToObject(root, "created", st == dashboards_store::Status::Created) == nullptr)
    {
        cJSON_Delete(root);
        return json_result(nullptr, 500);
    }
    return json_result(root, response_rules::putStatus(st == dashboards_store::Status::Created));
}

// The pid_def_path the next boot loads (NVS). A settings PATCH changes it without touching the running path; on a read
// error fall back to the running one.
static FixedText<256> storedPidPath()
{
    SUPERVISOR::Config cfg;
    FixedText<256>     t = SUPERVISOR::getInstance().get_pid_def_path();
    if (Settings::getInstance().getSupervisorConfig(cfg) == ESP_OK)
    {
        t.set(cfg.pid_def_path.c_str());
    }
    return t;
}

// DELETE /pid_files/userdata/<name>: 204. The running or stored pid_def_path file is refused with 409 ACTIVE_FILE.
MiddlewareJsonResult m_pid_file_delete(const char* rest)
{
    pid_file_store::Ref ref;
    if (!pid_file_store::parseRest(rest, ref))
    {
        return pid_file_problem(pid_file_store::Status::BadName);
    }
    SingleFlight::Guard slot(pid_file_store::flight());
    if (!slot.held())
    {
        return json_result(json_error_body("Another PID file change is running", "BUSY"), 503);
    }
    const FixedText<256> active = SUPERVISOR::getInstance().get_pid_def_path();
    const FixedText<256> stored = storedPidPath();
    const auto           st     = pid_file_store::remove(pid_file_store::Dirs{}, ref, active.c_str(), stored.c_str());
    return st == pid_file_store::Status::Ok ? json_result(nullptr, 204) : pid_file_problem(st);
}

// Load replaces the live PID set from pid_def_path (default: the running one). A loaded path that differs from the
// running or the stored one becomes the active pid_def_path once the load succeeded, so the next boot loads it.
MiddlewareJsonResult m_pid_def_load(cJSON* payload)
{
    esp_err_t      ret     = ESP_OK;
    FixedText<256> target  = SUPERVISOR::getInstance().get_pid_def_path();
    bool           repoint = strcmp(target.c_str(), storedPidPath().c_str()) != 0;

    if (payload != nullptr)
    {
        if (!cJSON_IsObject(payload))
        {
            return json_result(json_error_body("Payload must be a JSON object"), 400);
        }

        cJSON* obj = cJSON_GetObjectItemCaseSensitive(payload, "pid_def_path");
        if (!cJSON_IsString(obj) || obj->valuestring == nullptr)
        {
            return json_result(json_error_body("Missing or invalid 'pid_def_path' in payload"), 400);
        }
        if (!settings_validation::sdPathValid(obj->valuestring) || !storage_paths::valid(obj->valuestring))
        {
            return json_result(json_error_body(kPidPathReason), 400);
        }
        target.set(obj->valuestring);
        repoint = strcmp(target.c_str(), storedPidPath().c_str()) != 0 || strcmp(target.c_str(), SUPERVISOR::getInstance().get_pid_def_path().c_str()) != 0;
    }

    ret = SUPERVISOR::getInstance().load_pid_def_from_json(target.c_str());

    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }

    if (ret == ESP_OK && repoint)
    {
        const esp_err_t persisted = SUPERVISOR::getInstance().set_active_pid_def_path(target.c_str());
        if (persisted != ESP_OK)
        {
            cJSON_AddStringToObject(root, "status", "error");
            cJSON_AddStringToObject(root, "reason", "Loaded, but pid_def_path was not saved");
            return json_result(root, 500);
        }
    }

    if (ret == ESP_OK)
    {
        cJSON_AddStringToObject(root, "status", "success");
        cJSON_AddStringToObject(root, "pid_def_path", target.c_str());
    }
    else
    {
        cJSON_AddStringToObject(root, "status", "error");
        cJSON_AddStringToObject(root, "reason", esp_err_to_name(ret));
    }

    const int status = ret == ESP_OK ? 200
                                     : (ret == ESP_ERR_NOT_FOUND                                 ? 404
                                        : ret == ESP_ERR_INVALID_ARG                             ? 400
                                        : ret == ESP_ERR_TIMEOUT || ret == ESP_ERR_INVALID_STATE ? 503
                                                                                                 : 500);
    return json_result(root, status);
}

// Body {"source","destination"} of /sd_card/copy and /sd_card/move to two absolute paths (272 bytes each: "/sdcard/" plus a
// path of at most 255 characters, the settings path limit). Paths are relative to the SD mount point, like the <path> of
// /sd_card/file. Hostile or directory paths are refused before any file is touched. Returns false with the 400 in `bad`.
static bool sd_two_paths(cJSON* payload, char (&src_path)[272], char (&dest_path)[272], MiddlewareJsonResult& bad)
{
    if (payload == nullptr || !cJSON_IsObject(payload))
    {
        bad = json_result(json_error_body("Payload must be a JSON object"), 400);
        return false;
    }
    cJSON* src_node  = cJSON_GetObjectItem(payload, "source");
    cJSON* dest_node = cJSON_GetObjectItem(payload, "destination");
    if (!cJSON_IsString(src_node) || !cJSON_IsString(dest_node))
    {
        bad = json_result(json_error_body("Missing or invalid 'source' or 'destination'"), 400);
        return false;
    }
    if (!sd_path::absoluteFile("/sdcard", src_node->valuestring, src_path, sizeof(src_path)) ||
        !sd_path::absoluteFile("/sdcard", dest_node->valuestring, dest_path, sizeof(dest_path)))
    {
        bad = json_result(json_error_body("source and destination must be valid relative file paths"), 400);
        return false;
    }
    return true;
}

// POST /sd_card/move: one rename() on the card (files only), refused when the destination exists (409 EXISTS) or either
// path is in use (409 IN_USE). A destination in a missing directory is 400.
MiddlewareJsonResult m_sd_card_move(cJSON* payload)
{
    char                 src_path[272];
    char                 dest_path[272];
    MiddlewareJsonResult bad;
    if (!sd_two_paths(payload, src_path, dest_path, bad))
    {
        return bad;
    }

    sd_move::Status st;
    {
        auto operation = SDCard::getInstance().acquire_operation(SD_OPERATION_TIMEOUT, true);
        if (!operation)
        {
            return sd_operation_error(operation.status());
        }
        st = sd_move::run(src_path, dest_path, sd_path_in_use);
        if (st == sd_move::Status::Ok || st == sd_move::Status::Failed)
        {
            SDCard::getInstance().report_io(st == sd_move::Status::Ok ? ESP_OK : ESP_FAIL);
        }
    }
    using S = sd_move::Status;
    switch (st)
    {
        case S::Ok:
        {
            cJSON* root = cJSON_CreateObject();
            if (root == nullptr)
            {
                return json_result(nullptr, 500);
            }
            cJSON_AddStringToObject(root, "status", "success");
            return json_result(root, 200);
        }
        case S::InUse:    return m_sd_file_in_use();
        case S::Exists:   return json_result(json_error_body("A file with that name exists", "EXISTS"), 409);
        case S::NotFound: return json_result(json_error_body("Source file not found"), 404);
        case S::NotAFile: return json_result(json_error_body("Only files can be moved"), 400);
        case S::SameFile: return json_result(json_error_body("source and destination are the same file"), 400);
        case S::NoParent: return json_result(json_error_body("Destination folder not found"), 400);
        case S::Failed:   break;
    }
    return json_result(json_error_body("Move failed"), 500);
}

MiddlewareJsonResult m_sd_card_copy(cJSON* payload)
{
    char                 src_path[272];
    char                 dest_path[272];
    MiddlewareJsonResult bad;
    if (!sd_two_paths(payload, src_path, dest_path, bad))
    {
        return bad;
    }
    esp_err_t err = ESP_OK;
    {
        // Admission failure is a 503; only an admitted transfer can time out.
        auto file = stored_file::deviceFile();
        const auto admission = file.enter(dest_path, stored_file::Medium::Sd, SD_OPERATION_TIMEOUT);
        if (admission != ESP_OK)
        {
            return sd_operation_error(admission);
        }
        if (sd_path_in_use(dest_path))
        {
            return m_sd_file_in_use();
        }

        struct stat source_stat;
        if (stat(src_path, &source_stat) != 0)
        {
            const int stat_errno = errno;
            if (is_confirmed_missing_errno(stat_errno))
            {
                return json_result(json_error_body("Source file not found"), 404);
            }
            return json_result(json_error_body("Failed to inspect source file"), 500);
        }

        err = sd_move::sameName(src_path, dest_path) ? ESP_ERR_INVALID_ARG : file.copy(src_path);
    }

    if (err == ESP_OK)
    {
        ESP_LOGI("FileOps", "Successfully copied %s to %s", src_path, dest_path);
    }
    else
    {
        ESP_LOGE("FileOps", "Copy %s -> %s failed: %s", src_path, dest_path, esp_err_to_name(err));
    }

    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }

    if (err == ESP_OK)
    {
        cJSON_AddStringToObject(root, "status", "success");
    }
    else
    {
        cJSON_AddStringToObject(root, "status", "error");
        cJSON_AddStringToObject(root, "reason", esp_err_to_name(err));
    }

    const int status = err == ESP_OK ? 200 : (err == ESP_ERR_INVALID_ARG ? 400 : status_for_error(err, 500));
    return json_result(root, status);
}

MiddlewareJsonResult m_settings_get()
{
    cJSON* root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }

    esp_err_t read_error = ESP_OK;

    // 1. Wifi Settings
    WIFI::Config wifi_cfg;
    esp_err_t    wifi_error = Settings::getInstance().getWifiConfig(wifi_cfg);
    if (wifi_error == ESP_OK)
    {
        cJSON* wifi_settings = cJSON_CreateObject();
        cJSON_AddStringToObject(wifi_settings, "ssid", wifi_cfg.ssid.c_str());
        // cJSON_AddStringToObject(wifi_settings, "password", wifi_cfg.password.c_str());
        cJSON_AddNumberToObject(wifi_settings, "channel", wifi_cfg.channel);
        cJSON_AddNumberToObject(wifi_settings, "max_connections", wifi_cfg.max_connections);
        cJSON_AddNumberToObject(wifi_settings, "auth_mode", static_cast<int>(wifi_cfg.auth_mode));
        cJSON_AddBoolToObject(wifi_settings, "ssid_hidden", wifi_cfg.ssid_hidden);
        cJSON_AddBoolToObject(wifi_settings, "pmf_required", wifi_cfg.pmf_required);
        cJSON_AddNumberToObject(wifi_settings, "gtk_rekey_interval", wifi_cfg.gtk_rekey_interval);
        cJSON_AddStringToObject(wifi_settings, "sta_ssid", wifi_cfg.sta_ssid.c_str());
        // cJSON_AddStringToObject(wifi_settings, "sta_password", wifi_cfg.sta_password.c_str());
        cJSON_AddNumberToObject(wifi_settings, "sta_auth_mode", static_cast<int>(wifi_cfg.sta_auth_mode));
        cJSON_AddNumberToObject(wifi_settings, "mode", static_cast<int>(wifi_cfg.mode));
        cJSON_AddNumberToObject(wifi_settings, "sta_max_retry", wifi_cfg.sta_max_retry);

        cJSON_AddItemToObject(root, "wifi", wifi_settings);
    }
    else
    {
        read_error = wifi_error;
    }

    // 2. CAN Settings
    CanDriver::Config can_cfg;
    esp_err_t         can_error = Settings::getInstance().getCanConfig(can_cfg);
    if (can_error == ESP_OK)
    {
        cJSON* can_settings = cJSON_CreateObject();
        cJSON_AddNumberToObject(can_settings, "bitrate", static_cast<uint32_t>(can_cfg.bitrate));
        cJSON_AddNumberToObject(can_settings, "tx_pin", can_cfg.tx_pin);
        cJSON_AddNumberToObject(can_settings, "rx_pin", can_cfg.rx_pin);
        cJSON_AddNumberToObject(can_settings, "lbk_pin", can_cfg.lbk_pin);
        cJSON_AddNumberToObject(can_settings, "rs_pin", can_cfg.rs_pin);
        cJSON_AddBoolToObject(can_settings, "debug", can_cfg.debug);
        cJSON_AddNumberToObject(can_settings, "rs_mode", static_cast<uint8_t>(can_cfg.rs_mode));
        cJSON_AddNumberToObject(can_settings, "tx_queue_depth", can_cfg.tx_queue_depth);
        cJSON_AddNumberToObject(can_settings, "rx_queue_size", can_cfg.rx_queue_size);
        cJSON_AddBoolToObject(can_settings, "filter", can_cfg.filter);

        cJSON* mfilter_json = cJSON_CreateObject();
        cJSON_AddNumberToObject(mfilter_json, "id", can_cfg.mfilter_cfg.id);
        cJSON_AddNumberToObject(mfilter_json, "mask", can_cfg.mfilter_cfg.mask);
        cJSON_AddBoolToObject(mfilter_json, "is_ext", can_cfg.mfilter_cfg.is_ext);
        cJSON_AddItemToObject(can_settings, "mfilter_cfg", mfilter_json);

        cJSON_AddItemToObject(root, "can", can_settings);
    }
    else if (read_error == ESP_OK)
    {
        read_error = can_error;
    }

    // 3. System Settings
    SUPERVISOR::Config supervisor_cfg;
    esp_err_t          supervisor_error = Settings::getInstance().getSupervisorConfig(supervisor_cfg);
    if (supervisor_error == ESP_OK)
    {
        cJSON* sup_settings = cJSON_CreateObject();
        cJSON_AddStringToObject(sup_settings, "pid_def_path", supervisor_cfg.pid_def_path.c_str());
        cJSON_AddStringToObject(sup_settings, "dtc_desc_path", supervisor_cfg.dtc_desc_path.c_str());
        cJSON_AddStringToObject(sup_settings, "dashboards_path", supervisor_cfg.dashboards_path.c_str());
        if (power_settings::append(sup_settings, supervisor_cfg.power))
        {
            cJSON_AddItemToObject(root, "system", sup_settings);
        }
        else
        {
            cJSON_Delete(sup_settings);
            read_error = ESP_ERR_NO_MEM;
        }
    }
    else if (read_error == ESP_OK)
    {
        read_error = supervisor_error;
    }

    return json_result(root, read_error == ESP_OK ? 200 : 500);
}

static bool cj_str(cJSON* obj, const char* key, std::string& out)
{
    cJSON* n = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (cJSON_IsString(n) && n->valuestring)
    {
        out = n->valuestring;
        return true;
    }
    return false;
}

template <typename T>
static bool cj_bool(cJSON* obj, const char* key, T& out)
{
    cJSON* n = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (cJSON_IsBool(n))
    {
        out = static_cast<T>(cJSON_IsTrue(n));
        return true;
    }
    return false;
}

// Reads the fields of one settings section. A number must be an integer inside [lo, hi] and pass `valid` before it is
// cast: the double -> integer/enum cast of NaN, inf or an out-of-range value is undefined behaviour. The first bad field
// sets `err`; later fields are skipped.
struct SettingsFields
{
    cJSON*        obj;
    size_t        n = 0;
    FixedText<96> err;

    explicit SettingsFields(cJSON* o) : obj(o) {}

    template <typename T>
    void num(const char* key, double lo, double hi, bool (*valid)(int64_t), T& dst)
    {
        cJSON* v = err.empty() ? cJSON_GetObjectItemCaseSensitive(obj, key) : nullptr;
        if (v == nullptr)
        {
            return;
        }
        int64_t x = 0;
        if (!cJSON_IsNumber(v) || !settings_validation::checkedInt(v->valuedouble, lo, hi, x))
        {
            err.set(key).append(" must be an integer in range");
        }
        else if (valid != nullptr && !valid(x))
        {
            err.set(key).append(" has an unsupported value");
        }
        else
        {
            dst = static_cast<T>(x);
            n++;
        }
    }

    void str(const char* key, std::string& dst) { n += err.empty() && cj_str(obj, key, dst); }

    template <typename T>
    void flag(const char* key, T& dst) { n += err.empty() && cj_bool(obj, key, dst); }
};

constexpr double kU8Max  = 255;
constexpr double kU32Max = 4294967295.0;

static SettingsFields apply_wifi_settings(cJSON* s, WIFI::Config& c)
{
    namespace sv = settings_validation;
    SettingsFields f(s);
    f.str("ssid", c.ssid);
    f.str("password", c.password);
    f.str("sta_ssid", c.sta_ssid);
    f.str("sta_password", c.sta_password);
    f.num("channel", 0, kU8Max, sv::channelValid, c.channel);
    f.num("max_connections", 0, kU8Max, sv::maxConnValid, c.max_connections);
    f.num("auth_mode", 0, kU8Max, sv::wifiAuthValid, c.auth_mode);
    f.flag("ssid_hidden", c.ssid_hidden);
    f.flag("pmf_required", c.pmf_required);
    f.num("gtk_rekey_interval", 0, kU32Max, nullptr, c.gtk_rekey_interval);
    f.num("sta_auth_mode", 0, kU8Max, sv::wifiAuthValid, c.sta_auth_mode);
    f.num("mode", 0, kU8Max, sv::wifiModeValid, c.mode);
    f.num("sta_max_retry", 0, kU8Max, nullptr, c.sta_max_retry);
    return f;
}

static SettingsFields apply_can_settings(cJSON* s, CanDriver::Config& c)
{
    namespace sv = settings_validation;
    SettingsFields f(s);
    f.num("bitrate", 0, kU32Max, sv::bitrateValid, c.bitrate);
    f.num("tx_pin", -1000, 1000, sv::gpioUsable, c.tx_pin);
    f.num("rx_pin", -1000, 1000, sv::gpioUsable, c.rx_pin);
    f.num("lbk_pin", -1000, 1000, sv::gpioUsable, c.lbk_pin);
    f.num("rs_pin", -1000, 1000, sv::gpioUsable, c.rs_pin);
    f.flag("debug", c.debug);
    f.num("rs_mode", 0, kU8Max, sv::rsModeValid, c.rs_mode);
    f.num("tx_queue_depth", 0, kU32Max, [](int64_t v) { return can_limits::txQueueDepthValid(static_cast<double>(v)); }, c.tx_queue_depth);
    f.num("rx_queue_size", 0, kU32Max, [](int64_t v) { return can_limits::rxQueueSizeValid(static_cast<double>(v)); }, c.rx_queue_size);
    f.flag("filter", c.filter);

    cJSON* m = cJSON_GetObjectItemCaseSensitive(s, "mfilter_cfg");
    if (cJSON_IsObject(m))
    {
        SettingsFields mf(m);
        mf.num("id", 0, kU32Max, nullptr, c.mfilter_cfg.id);
        mf.num("mask", 0, kU32Max, nullptr, c.mfilter_cfg.mask);
        bool is_ext = c.mfilter_cfg.is_ext;
        mf.flag("is_ext", is_ext);
        c.mfilter_cfg.is_ext = is_ext;
        f.n += mf.n;
        if (f.err.empty())
        {
            f.err = mf.err;
        }
    }
    return f;
}

static SettingsFields apply_system_settings(cJSON* s, SUPERVISOR::Config& c)
{
    SettingsFields f(s);
    f.str("pid_def_path", c.pid_def_path);
    f.str("dtc_desc_path", c.dtc_desc_path);
    f.str("dashboards_path", c.dashboards_path);
    const auto power = power_settings::patch(s, c.power);
    f.n += power.count;
    if (power.error != nullptr)
    {
        f.err.set(power.error);
    }
    return f;
}

// Rejects the section (nothing saved for it) on a bad field or an invalid merged section.
template <typename Cfg>
static bool section_ok(const SettingsFields& f, const Cfg& cfg, const char* (*check)(const Cfg&), FixedText<>& reason)
{
    const char* why = !f.err.empty() ? f.err.c_str() : (f.n != 0 ? check(cfg) : nullptr);
    if (why == nullptr)
    {
        return true;
    }
    reason.set(why);
    return false;
}

// Reads the stored section, merges the fields of `fields` into it and saves it. Invalid leaves the store untouched.
template <typename Cfg>
static settings_patch::Outcome patch_section(cJSON* fields, esp_err_t (Settings::*get)(Cfg&), esp_err_t (Settings::*set)(const Cfg&),
                                             SettingsFields (*apply)(cJSON*, Cfg&), const char* (*check)(const Cfg&), FixedText<>& reason)
{
    using settings_patch::Outcome;
    Cfg       cfg;
    esp_err_t res = (Settings::getInstance().*get)(cfg);
    if (res != ESP_OK)
    {
        reason.set(esp_err_to_name(res));
        return Outcome::Failed;
    }
    const SettingsFields f = apply(fields, cfg);
    if (!section_ok(f, cfg, check, reason))
    {
        return Outcome::Invalid;
    }
    if (f.n == 0)
    {
        reason.set("no valid settings fields");
        return Outcome::Invalid;
    }
    res = (Settings::getInstance().*set)(cfg);
    if (res != ESP_OK)
    {
        reason.set(esp_err_to_name(res));
        return Outcome::Failed;
    }
    return Outcome::Saved;
}

// Saved auto_poll takes effect at once. Off always applies. On respects the mode gate: in Raw mode nothing is applied (the value
// is stored and used at the next OBD start). OBD stopped (INVALID_STATE) is the same: the stored value is applied at start.
static bool apply_auto_poll_live(bool on)
{
    auto fine = [](esp_err_t e) { return e == ESP_OK || e == ESP_ERR_INVALID_STATE; };
    if (!on)
    {
        return fine(OBD2::getInstance().setAutoPoll(false));
    }
    bool       applied = true;
    const auto gate    = can_mode_service::run(can_mode_service::Requirement::pollOn,
                                            [&](bool)
                                            {
                                                applied = fine(OBD2::getInstance().setAutoPoll(true));
                                                return false;
                                            });
    return gate == can_mode_service::Run::notAllowed || (gate != can_mode_service::Run::busy && applied);
}

// `liveApplyFailed` is set when a saved system section could not be applied to the running supervisor: the values are in NVS
// and take effect after a reboot, so the response says restart_required.
static settings_patch::Outcome patch_one_section(const char* name, cJSON* fields, FixedText<>& reason, bool& liveApplyFailed)
{
    using settings_patch::Outcome;
    using settings_patch::Section;
    if (!cJSON_IsObject(fields))
    {
        reason.set("section must be a JSON object");
        return Outcome::Invalid;
    }
    switch (settings_patch::sectionOf(name))
    {
        case Section::Wifi:
            return patch_section<WIFI::Config>(fields, &Settings::getWifiConfig, &Settings::setWifiConfig, apply_wifi_settings,
                                               Settings::checkWifiConfig, reason);
        case Section::Can:
            return patch_section<CanDriver::Config>(fields, &Settings::getCanConfig, &Settings::setCanConfig, apply_can_settings,
                                                    Settings::checkCanConfig, reason);
        case Section::System:
        {
            const Outcome outcome = patch_section<SUPERVISOR::Config>(fields, &Settings::getSupervisorConfig, &Settings::setSupervisorConfig,
                                                                      apply_system_settings, Settings::checkSupervisorConfig, reason);
            if (outcome == Outcome::Saved)
            {
                // Saved: now the running supervisor uses the new sleep_enabled and voltage thresholds too, without a reboot.
                SUPERVISOR::Config stored;
                if (Settings::getInstance().getSupervisorConfig(stored) == ESP_OK)
                {
                    SUPERVISOR::getInstance().set_dashboards_path(stored.dashboards_path);
                    const esp_err_t applied = SUPERVISOR::getInstance().apply_power_policy(stored.power);
                    if (applied != ESP_OK)
                    {
                        ESP_LOGW(TAG, "Power policy saved but not applied live: %s", esp_err_to_name(applied));
                        liveApplyFailed = true;
                    }
                    if (cJSON_GetObjectItemCaseSensitive(fields, "auto_poll") != nullptr && !apply_auto_poll_live(stored.power.auto_poll))
                    {
                        ESP_LOGW(TAG, "Auto poll saved but not applied live");
                        liveApplyFailed = true;
                    }
                }
                else
                {
                    liveApplyFailed = true;
                }
            }
            return outcome;
        }
        case Section::Unknown:
            break;
    }
    reason.set("unknown settings section");
    return Outcome::Unknown;
}

MiddlewareJsonResult m_settings_set(cJSON* payload)
{
    if (payload == nullptr)
    {
        return json_result(json_error_body("Payload cannot be null"), 400);
    }
    if (!cJSON_IsObject(payload))
    {
        return json_result(json_error_body("Payload must be a JSON object keyed by section"), 400);
    }

    size_t n = 0;
    for (cJSON* c = payload->child; c != nullptr; c = c->next)
    {
        n++;
    }
    if (!settings_patch::sectionCountOk(n))
    {
        return json_result(json_error_body(n == 0 ? "No settings sections" : "Too many settings sections"), 400);
    }

    std::string_view names[settings_patch::kMaxSections];
    const char*      rawNames[settings_patch::kMaxSections] = {};
    size_t           k                                      = 0;
    for (cJSON* c = payload->child; c != nullptr && k < settings_patch::kMaxSections; c = c->next)
    {
        rawNames[k] = c->string != nullptr ? c->string : "";
        names[k]    = rawNames[k];
        k++;
    }
    if (const size_t dup = settings_patch::firstDuplicate(names, k); dup < k)
    {
        cJSON* body = json_error_body("Duplicate settings section");
        cJSON* errs = cJSON_CreateArray();
        cJSON* e    = cJSON_CreateObject();
        if (body == nullptr || errs == nullptr || e == nullptr)
        {
            cJSON_Delete(body);
            cJSON_Delete(errs);
            cJSON_Delete(e);
            return json_result(nullptr, 500);
        }
        cJSON_AddStringToObject(e, "field", rawNames[dup]);
        cJSON_AddStringToObject(e, "reason", "duplicate settings section");
        cJSON_AddItemToArray(errs, e);
        cJSON_AddBoolToObject(body, "restart_required", false);
        cJSON_AddItemToObject(body, "errors", errs);
        return json_result(body, 400);
    }

    settings_patch::Outcome outcomes[settings_patch::kMaxSections]     = {};
    bool                    needsRestart[settings_patch::kMaxSections] = {};
    cJSON*                  errors = cJSON_CreateArray();
    cJSON*                  root   = cJSON_CreateObject();
    if (errors == nullptr || root == nullptr)
    {
        cJSON_Delete(errors);
        cJSON_Delete(root);
        return json_result(nullptr, 500);
    }

    size_t i = 0;
    for (cJSON* c = payload->child; c != nullptr && i < n; c = c->next, i++)
    {
        FixedText<> reason;
        bool liveApplyFailed = false;
        outcomes[i]          = patch_one_section(c->string != nullptr ? c->string : "", c, reason, liveApplyFailed);
        switch (settings_patch::sectionOf(c->string != nullptr ? c->string : ""))
        {
            case settings_patch::Section::System:
                // The power fields are applied live; only the path fields need a reboot.
                for (const cJSON* k = c->child; k != nullptr; k = k->next)
                {
                    needsRestart[i] = needsRestart[i] || (k->string != nullptr && settings_patch::systemKeyNeedsRestart(k->string));
                }
                needsRestart[i] = needsRestart[i] || liveApplyFailed;
                break;
            case settings_patch::Section::Wifi:
            case settings_patch::Section::Can:
                needsRestart[i] = true;
                break;
            default:
                break;
        }
        if (outcomes[i] != settings_patch::Outcome::Saved)
        {
            cJSON* e = cJSON_CreateObject();
            if (e != nullptr)
            {
                cJSON_AddStringToObject(e, "field", c->string != nullptr ? c->string : "");
                cJSON_AddStringToObject(e, "reason", reason.c_str());
                cJSON_AddItemToArray(errors, e);
            }
        }
    }

    const int status = settings_patch::httpStatus(outcomes, n);
    cJSON_AddStringToObject(root, "status", status == 200 ? "success" : "error");
    if (status != 200)
    {
        const cJSON* first = cJSON_GetArrayItem(errors, 0);
        const cJSON* why   = first != nullptr ? cJSON_GetObjectItemCaseSensitive(first, "reason") : nullptr;
        cJSON_AddStringToObject(root, "reason", settings_patch::topReason(cJSON_IsString(why) ? why->valuestring : nullptr));
    }
    cJSON_AddBoolToObject(root, "restart_required", settings_patch::restartRequired(outcomes, needsRestart, n));
    if (status != 200)
    {
        cJSON_AddItemToObject(root, "errors", errors);
    }
    else
    {
        cJSON_Delete(errors);
    }
    return json_result(root, status);
}

// ---------------------------------------------------------------------------------------------------------------------
// Recorder (R4)
// ---------------------------------------------------------------------------------------------------------------------
static bool add_accel_json(cJSON* root)
{
    const Recorder::AccelStatus a    = Recorder::getInstance().getAccelStatus();
    cJSON*                      obj  = cJSON_AddObjectToObject(root, "accel");
    bool                        ok   = obj != nullptr;
    ok = ok && cJSON_AddStringToObject(obj, "state", accel_timer::stateName(a.state)) != nullptr;
    ok = ok && (a.reason == accel_timer::Reason::None ? cJSON_AddNullToObject(obj, "reason")
                                                      : cJSON_AddStringToObject(obj, "reason", accel_timer::reasonName(a.reason))) != nullptr;
    ok = ok && (a.hasResult ? cJSON_AddNumberToObject(obj, "result_ms", a.resultMs) : cJSON_AddNullToObject(obj, "result_ms")) != nullptr;
    ok = ok && cJSON_AddNumberToObject(obj, "elapsed_ms", a.elapsedMs) != nullptr;
    ok = ok && (a.hasSpeed ? cJSON_AddNumberToObject(obj, "speed_kmh", a.speedKmh) : cJSON_AddNullToObject(obj, "speed_kmh")) != nullptr;
    ok = ok && cJSON_AddNumberToObject(obj, "run", a.run) != nullptr &&
         cJSON_AddNumberToObject(obj, "target_kmh", accel_timer::kTargetKmh) != nullptr;
    ok = ok && (a.lastError == ESP_OK ? cJSON_AddNullToObject(obj, "error") : cJSON_AddStringToObject(obj, "error", esp_err_to_name(a.lastError))) != nullptr;
    return ok;
}

static cJSON* recorder_status_json(bool success)
{
    const Recorder::Status st = Recorder::getInstance().getStatus();
    cJSON*                 root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return nullptr;
    }
    bool ok = !success || cJSON_AddStringToObject(root, "status", "success") != nullptr;
    ok = ok && cJSON_AddStringToObject(root, "state", recorder_core::stateName(st.state)) != nullptr;
    ok = ok && (st.lastError == ESP_OK ? cJSON_AddNullToObject(root, "last_error")
                                       : cJSON_AddStringToObject(root, "last_error", esp_err_to_name(st.lastError))) != nullptr;
    ok = ok && cJSON_AddNumberToObject(root, "trip", st.trip) != nullptr &&
         cJSON_AddNumberToObject(root, "rows", st.rows) != nullptr &&
         cJSON_AddNumberToObject(root, "dropped", st.dropped) != nullptr &&
         cJSON_AddNumberToObject(root, "file_bytes", st.fileBytes) != nullptr;
    const trip_trigger::Config trigger = Recorder::getInstance().getTrigger();
    ok = ok && cJSON_AddStringToObject(root, "trigger", trip_trigger::modeName(trigger.mode)) != nullptr &&
         cJSON_AddBoolToObject(root, "continuous_polling", trigger.continuousPolling) != nullptr;
    ok = ok && add_accel_json(root);
    if (!ok)
    {
        cJSON_Delete(root);
        return nullptr;
    }
    return root;
}

MiddlewareJsonResult m_recorder_get()
{
    cJSON* root = recorder_status_json(false);
    return json_result(root, root != nullptr ? 200 : 500);
}

// Saves to NVS first, then applies: a failed save changes nothing. The two keys are written together, so a body with one
// key keeps the other at its current value.
MiddlewareJsonResult m_recorder_patch(const recorder_http::TriggerPatch& patch)
{
    auto&                recorder = Recorder::getInstance();
    trip_trigger::Config next     = recorder.getTrigger();
    if (patch.hasMode)
    {
        next.mode = patch.mode;
    }
    if (patch.hasContinuous)
    {
        next.continuousPolling = patch.continuous;
    }
    const esp_err_t err = Settings::getInstance().setRecorderTrigger(next);
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "Recorder trigger not saved: %s", esp_err_to_name(err));
        return json_result(json_error_body("Could not save the recorder settings"), 503);
    }
    recorder.setTrigger(next);
    cJSON* root = recorder_status_json(true);
    return json_result(root, root != nullptr ? 200 : 500);
}

static MiddlewareJsonResult recorder_start_unchecked(const recorder_core::PidSel* pids, size_t n)
{
    Recorder::Config config;
    if (n > recorder_core::kMaxPids || (n > 0 && pids == nullptr))
    {
        return json_result(json_error_body("Invalid PID list"), 422);
    }
    for (size_t i = 0; i < n; ++i)
    {
        config.pids[i] = pids[i];
    }
    config.pidCount = n;

    const esp_err_t err = Recorder::getInstance().start(config);
    if (err == ESP_OK)
    {
        cJSON* root = recorder_status_json(true);
        return json_result(root, root != nullptr ? 200 : 500);
    }
    const int status = recorder_http::startHttpStatus(err);
    const char* reason = err == ESP_ERR_INVALID_ARG    ? "Invalid PID list"
                         : err == ESP_ERR_NOT_FINISHED ? "Recorder is already running; stop it first"
                         : err == ESP_ERR_NOT_ALLOWED  ? "Recorder start cooldown"
                         : err == ESP_ERR_NOT_FOUND    ? "SD card not mounted"
                         : err == ESP_ERR_TIMEOUT      ? "Recorder busy"
                         : err == ESP_FAIL             ? "SD card could not be written"
                         : status == 503               ? "Recorder is not running"
                                                       : "Recorder start failed";
    MiddlewareJsonResult result = json_result(json_error_body(reason), status);
    if (err == ESP_ERR_NOT_ALLOWED)
    {
        result.retry_after_s = (Recorder::getInstance().startRetryAfterMs() + 999) / 1000;  // whole seconds, rounded up
    }
    return result;
}

// Runs under the mode lock, so a switch to Raw cannot slip in between the mode check and the start (Recorder::start turns
// polling on before its state shows Recording; Raw entry would otherwise see an idle recorder and switch polling off).
MiddlewareJsonResult m_recorder_start(const recorder_core::PidSel* pids, size_t n)
{
    MiddlewareJsonResult result = json_result(nullptr, 500);
    const auto           gate   = can_mode_service::run(can_mode_service::Requirement::monitor,
                                                  [&](bool)
                                                  {
                                                      result = recorder_start_unchecked(pids, n);
                                                      return false;
                                                  });
    if (gate == can_mode_service::Run::notAllowed)
    {
        return json_result(json_error_body("Raw CAN mode is active; leave it first", "RAW_MODE"), 409);
    }
    if (gate == can_mode_service::Run::busy)
    {
        return json_result(json_error_body("A CAN mode change is in progress", "BUSY"), 503);
    }
    return result;
}

static MiddlewareJsonResult can_mode_state_result()
{
    cJSON* root = cJSON_CreateObject();
    cJSON* list = cJSON_CreateArray();
    if (root == nullptr || list == nullptr)
    {
        cJSON_Delete(root);
        cJSON_Delete(list);
        return json_result(nullptr, 500);
    }
    const can_mode_service::Snapshot snap = can_mode_service::get();
    cJSON_AddStringToObject(root, "mode", snap.name);
    cJSON_AddBoolToObject(root, "isotp_flow_control", snap.fc);
    cJSON_AddBoolToObject(root, "obd_parsing", snap.parsing);
    for (size_t i = 0; i < can_mode_service::modeCount(); ++i)
    {
        cJSON* name = cJSON_CreateString(can_mode_service::modeName(i));
        if (name == nullptr || !cJSON_AddItemToArray(list, name))
        {
            cJSON_Delete(name);
            cJSON_Delete(list);
            cJSON_Delete(root);
            return json_result(nullptr, 500);
        }
    }
    if (!cJSON_AddItemToObject(root, "modes", list))
    {
        cJSON_Delete(list);
        cJSON_Delete(root);
        return json_result(nullptr, 500);
    }
    return json_result(root, 200);
}

MiddlewareJsonResult m_can_mode_get()
{
    return can_mode_state_result();
}

MiddlewareJsonResult m_can_mode_set(const cJSON* payload)
{
    const char* mode    = nullptr;
    bool        fc      = false;
    bool        parsing = false;
    if (!can_mode_http::parseBody(payload, mode, fc, parsing))
    {
        return json_result(json_error_body(can_mode_http::reason(can_mode::Status::unknownMode), "BAD_JSON"), 422);
    }
    const can_mode::Status status = can_mode_service::set(mode, fc, parsing);
    if (status != can_mode::Status::ok)
    {
        return json_result(json_error_body(can_mode_http::reason(status), can_mode_http::code(status)),
                           can_mode_http::httpStatus(status));
    }
    return can_mode_state_result();
}

static MiddlewareJsonResult can_sender_status_result(int status)
{
    const can_mode_service::SenderStatus st   = can_mode_service::senderStatus();
    cJSON*                               root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }
    cJSON_AddBoolToObject(root, "running", st.running);
    cJSON_AddNumberToObject(root, "sent", st.sent);
    cJSON_AddNumberToObject(root, "total", st.total);
    cJSON_AddNumberToObject(root, "period_ms", st.periodMs);
    if (st.error != nullptr)
    {
        cJSON_AddStringToObject(root, "error", st.error);
    }
    return json_result(root, status);
}

MiddlewareJsonResult m_can_sender_get()
{
    return can_sender_status_result(200);
}

MiddlewareJsonResult m_can_sender_stop()
{
    can_mode_service::stopSender();
    return can_sender_status_result(200);
}

// {"frames":[...],"period_ms":n,"repeat":n}: starts the raw sender. 200 with its status.
static MiddlewareJsonResult can_sender_start(const cJSON* payload)
{
    // 32 frames of 540 bytes would be too big for the stack of a worker: it is a static inside the sender, copied here once.
    static raw_tx::Plan plan;
    // The static is shared: one start at a time, or a second request overwrites the plan before startSender copies it.
    static SingleFlight startFlight;
    SingleFlight::Guard slot(startFlight);
    if (!slot.held())
    {
        return json_result(json_error_body("Another sender start is in progress", "BUSY"), 503);
    }
    const raw_tx::Error parsed = raw_tx::parsePlan(payload, plan);
    if (parsed != raw_tx::Error::none)
    {
        return json_result(json_error_body(raw_tx::reason(parsed), raw_tx::code(parsed)), raw_tx::httpStatus(parsed));
    }
    using S = can_mode_service::SenderStart;
    switch (can_mode_service::startSender(plan))
    {
        case S::started: return can_sender_status_result(200);
        case S::notRawMode: return json_result(json_error_body("Enter Raw mode first (POST /api/v1/can/mode)", "NOT_RAW_MODE"), 409);
        case S::recording: return json_result(json_error_body("The recorder is recording; stop it first", "RECORDING"), 409);
        case S::polling: return json_result(json_error_body("Polling is on; Raw mode needs it off", "POLLING_ACTIVE"), 409);
        case S::running: return json_result(json_error_body("A sender is running; stop it first", "SENDER_RUNNING"), 409);
        case S::noTask: return json_result(json_error_body("No memory for the sender", "NO_MEMORY"), 503);
        default: return json_result(json_error_body("A CAN mode change is in progress", "BUSY"), 503);
    }
}

MiddlewareJsonResult m_can_send(const cJSON* payload)
{
    if (cJSON_IsObject(payload) && cJSON_GetObjectItemCaseSensitive(payload, "frames") != nullptr)
    {
        return can_sender_start(payload);
    }
    static LogGate sendGate(raw_tx::kMinIntervalMs);  // one raw send per 250 ms, device wide

    raw_tx::Request req{};
    const raw_tx::Error parsed = raw_tx::parse(payload, req);
    if (parsed != raw_tx::Error::none)
    {
        return json_result(json_error_body(raw_tx::reason(parsed), raw_tx::code(parsed)), raw_tx::httpStatus(parsed));
    }

    // The mode check, the recorder and polling checks and the send all run under the mode lock: Raw mode cannot end, and a
    // recording or polling cannot start, between the checks and the frame.
    MiddlewareJsonResult result = json_result(nullptr, 500);
    const auto           gate   = can_mode_service::run(
        can_mode_service::Requirement::rawSend,
        [&](bool fc)
        {
            const Recorder::State recorderState = Recorder::getInstance().getState();
            if (recorderState == Recorder::State::Recording || recorderState == Recorder::State::Stopping)
            {
                result = json_result(json_error_body("The recorder is recording; stop it first", "RECORDING"), 409);
                return false;
            }
            if (OBD2::getInstance().isAutoPoll())
            {
                result = json_result(json_error_body("Polling is on; Raw mode needs it off", "POLLING_ACTIVE"), 409);
                return false;
            }
            uint32_t suppressed = 0;
            if (!sendGate.allow(static_cast<uint32_t>(esp_timer_get_time() / 1000), suppressed))
            {
                result               = json_result(json_error_body("One raw send per 250 ms", "RATE_LIMITED"), 429);
                result.retry_after_s = 1;
                return false;
            }
            const esp_err_t err = OBD2::getInstance().sendRawFrame(req.id, req.data, req.len, fc);
            if (err != ESP_OK)
            {
                // TX_TIMEOUT: the frame was queued and may still go out later; it cannot be withdrawn.
                const char* reason = err == ESP_ERR_NOT_FINISHED  ? "A diagnostic request or the bus is busy"
                                     : err == ESP_ERR_TIMEOUT     ? "The frame was not confirmed in time and may still be sent"
                                     : err == ESP_FAIL            ? "The frame could not be sent"
                                     : err == ESP_ERR_INVALID_ARG ? "Invalid frame"
                                                                  : "CAN bus is down";
                const char* code   = err == ESP_ERR_NOT_FINISHED  ? "BUSY"
                                     : err == ESP_ERR_TIMEOUT     ? "TX_TIMEOUT"
                                     : err == ESP_FAIL            ? "TX_FAILED"
                                     : err == ESP_ERR_INVALID_ARG ? "BAD_DATA"
                                                                  : "BUS_DOWN";
                result               = json_result(json_error_body(reason, code), err == ESP_ERR_INVALID_ARG ? 422 : 503);
                result.retry_after_s = err == ESP_ERR_NOT_FINISHED ? 1 : 0;
                return false;
            }
            cJSON* root = cJSON_CreateObject();
            if (root == nullptr)
            {
                result = json_result(nullptr, 500);
                return true;
            }
            cJSON_AddStringToObject(root, "status", "sent");
            result = json_result(root, 200);
            return true;  // counts as activity for the idle timeout
        });
    if (gate == can_mode_service::Run::notAllowed)
    {
        return json_result(json_error_body("Enter Raw mode first (POST /api/v1/can/mode)", "NOT_RAW_MODE"), 409);
    }
    if (gate == can_mode_service::Run::busy)
    {
        return json_result(json_error_body("A CAN mode change is in progress", "BUSY"), 503);
    }
    return result;
}

static MiddlewareJsonResult can_capture_status_result()
{
    const can_capture_service::Status st   = can_capture_service::status();
    cJSON*                            root = cJSON_CreateObject();
    if (root == nullptr)
    {
        return json_result(nullptr, 500);
    }
    cJSON_AddStringToObject(root, "state", st.running ? "capturing" : "idle");
    if (st.file[0] != '\0')
    {
        cJSON_AddStringToObject(root, "file", st.file);
    }
    cJSON_AddNumberToObject(root, "rows", st.rows);
    cJSON_AddNumberToObject(root, "bytes", st.bytes);
    cJSON_AddNumberToObject(root, "dropped", st.dropped);
    if (st.ended != nullptr)
    {
        cJSON_AddStringToObject(root, "ended", st.ended);
    }
    if (st.error != nullptr)
    {
        cJSON_AddStringToObject(root, "error", st.error);
    }
    return json_result(root, 200);
}

MiddlewareJsonResult m_can_capture_get()
{
    return can_capture_status_result();
}

MiddlewareJsonResult m_can_capture_start()
{
    using S = can_capture_service::Start;
    switch (can_capture_service::start())
    {
        case S::started: return can_capture_status_result();
        case S::streamOff: return json_result(json_error_body("The raw stream is off; subscribe with 0xB0 first", "STREAM_OFF"), 409);
        case S::running: return json_result(json_error_body("A capture is running", "CAPTURE_RUNNING"), 409);
        case S::noCard: return json_result(json_error_body("No SD card, or it is busy", "NO_SD"), 503);
        case S::noMemory: return json_result(json_error_body("No memory for the capture", "NO_MEMORY"), 503);
        default: return json_result(json_error_body("The capture file could not be created", "SD_ERROR"), 503);
    }
}

MiddlewareJsonResult m_can_capture_stop()
{
    if (can_capture_service::stop() != ESP_OK)
    {
        return json_result(json_error_body("The capture is still closing; try again", "BUSY"), 503);
    }
    return can_capture_status_result();
}

MiddlewareJsonResult m_can_captures_get()
{
    static can_capture_service::FileInfo files[can_capture::kMaxListed];
    size_t                               count     = 0;
    bool                                 truncated = false;
    const esp_err_t                      err       = can_capture_service::list(files, can_capture::kMaxListed, count, truncated);
    if (err != ESP_OK)
    {
        return json_result(json_error_body("The SD card could not be read", "NO_SD"), 503);
    }
    cJSON* root = cJSON_CreateObject();
    cJSON* list = cJSON_AddArrayToObject(root, "captures");
    if (root == nullptr || list == nullptr)
    {
        cJSON_Delete(root);
        return json_result(nullptr, 500);
    }
    for (size_t i = 0; i < count; i++)
    {
        cJSON* item = cJSON_CreateObject();
        if (item == nullptr)
        {
            cJSON_Delete(root);
            return json_result(nullptr, 500);
        }
        cJSON_AddItemToArray(list, item);
        if (cJSON_AddStringToObject(item, "name", files[i].name) == nullptr || cJSON_AddNumberToObject(item, "bytes", files[i].bytes) == nullptr)
        {
            cJSON_Delete(root);
            return json_result(nullptr, 500);
        }
    }
    cJSON_AddBoolToObject(root, "truncated", truncated);
    return json_result(root, 200);
}

MiddlewareJsonResult m_can_capture_delete(const char* name)
{
    using R = can_capture_service::Remove;
    switch (can_capture_service::remove(name))
    {
        case R::removed:
        {
            cJSON* root = cJSON_CreateObject();
            if (root == nullptr)
            {
                return json_result(nullptr, 500);
            }
            cJSON_AddStringToObject(root, "status", "deleted");
            return json_result(root, 200);
        }
        case R::badName: return json_result(json_error_body("Name must be cap_NNNNNN.csv", "BAD_NAME"), 400);
        case R::notFound: return json_result(json_error_body("No such capture", "NOT_FOUND"), 404);
        case R::inUse: return json_result(json_error_body("That capture is running; stop it first", "CAPTURE_RUNNING"), 409);
        case R::noCard: return json_result(json_error_body("No SD card, or it is busy", "NO_SD"), 503);
        default: return json_result(json_error_body("The file could not be deleted", "SD_ERROR"), 500);
    }
}

MiddlewareJsonResult m_recorder_stop()
{
    const esp_err_t err = Recorder::getInstance().stop();
    if (err == ESP_ERR_TIMEOUT)
    {
        return json_result(json_error_body("Recorder is still stopping"), 503);
    }
    if (err != ESP_OK)
    {
        return json_result(json_error_body(esp_err_to_name(err), esp_err_to_name(err)), status_for_error(err));
    }
    cJSON* root = recorder_status_json(true);
    return json_result(root, root != nullptr ? 200 : 500);
}

MiddlewareJsonResult m_recorder_accel_arm()
{
    const esp_err_t err = Recorder::getInstance().armAccel();
    if (err != ESP_OK)
    {
        const recorder_http::AccelHttp h = recorder_http::accelArmHttp(err);
        return json_result(json_error_body(h.reason, h.code), h.status);
    }
    cJSON* root = recorder_status_json(true);
    return json_result(root, root != nullptr ? 200 : 500);
}

MiddlewareJsonResult m_recorder_accel_disarm()
{
    const esp_err_t err = Recorder::getInstance().disarmAccel();
    if (err != ESP_OK)
    {
        const recorder_http::AccelHttp h = recorder_http::accelArmHttp(err);
        return json_result(json_error_body(h.reason, h.code), h.status);
    }
    cJSON* root = recorder_status_json(true);
    return json_result(root, root != nullptr ? 200 : 500);
}

MiddlewareJsonResult m_recorder_trips_get()
{
    constexpr size_t   kMaxEntries = recorder_core::kMaxListedTrips + recorder_core::kMaxListedPerf;
    Recorder::TripInfo* trips = new (std::nothrow) Recorder::TripInfo[kMaxEntries];
    if (trips == nullptr)
    {
        return json_result(json_error_body("Out of memory"), 500);
    }
    struct Free { Recorder::TripInfo* p; ~Free() { delete[] p; } } freeTrips{trips};
    size_t             count     = 0;
    bool               truncated = false;
    const esp_err_t    err       = Recorder::getInstance().listTrips(trips, kMaxEntries, count, truncated);
    if (err != ESP_OK)
    {
        return sd_operation_error(err);
    }
    cJSON* root = cJSON_CreateObject();
    cJSON* list = root != nullptr ? cJSON_AddArrayToObject(root, "trips") : nullptr;
    bool   ok   = list != nullptr;
    for (size_t i = 0; ok && i < count; ++i)
    {
        char name[24];
        cJSON* item = cJSON_CreateObject();
        const bool perf = trips[i].kind == Recorder::Kind::Perf;
        if (item == nullptr || !(perf ? accel_timer::formatPerfName(name, sizeof(name), trips[i].index, false)
                                      : recorder_core::formatTripName(name, sizeof(name), trips[i].index, false)))
        {
            cJSON_Delete(item);
            ok = false;
            break;
        }
        cJSON_AddItemToArray(list, item);
        ok = cJSON_AddNumberToObject(item, "index", trips[i].index) != nullptr &&
             cJSON_AddStringToObject(item, "name", name) != nullptr &&
             cJSON_AddNumberToObject(item, "size", trips[i].bytes) != nullptr &&
             cJSON_AddBoolToObject(item, "sidecar", trips[i].sidecar) != nullptr &&
             cJSON_AddStringToObject(item, "kind", perf ? "perf" : "trip") != nullptr;
        if (ok && perf)
        {
            ok = (trips[i].hasResult ? cJSON_AddNumberToObject(item, "result_ms", trips[i].resultMs)
                                     : cJSON_AddNullToObject(item, "result_ms")) != nullptr;
        }
    }
    ok = ok && cJSON_AddNumberToObject(root, "count", static_cast<double>(count)) != nullptr &&
         cJSON_AddBoolToObject(root, "truncated", truncated) != nullptr;
    if (!ok)
    {
        cJSON_Delete(root);
        return json_result(nullptr, 500);
    }
    return json_result(root, 200);
}

esp_err_t accel_state_packet_get(uint8_t* out_packet)
{
    if (out_packet == nullptr)
    {
        return ESP_ERR_INVALID_ARG;
    }
    const Recorder::AccelStatus a = Recorder::getInstance().getAccelStatus();
    recorder_http::encodeAccelFrame(out_packet, {a.state, a.reason, a.hasResult, a.resultMs, a.elapsedMs, a.hasSpeed, a.speedKmh, a.run,
                                                 a.lastError != ESP_OK});
    return ESP_OK;
}

esp_err_t recorder_state_packet_get(uint8_t* out_packet)
{
    if (out_packet == nullptr)
    {
        return ESP_ERR_INVALID_ARG;
    }
    const Recorder::Status st = Recorder::getInstance().getStatus();
    recorder_http::encodeStateFrame(out_packet, {st.state, st.trip, st.rows, st.dropped, st.lastError != ESP_OK});
    return ESP_OK;
}

// main.cpp
#include "application_components.hpp"
#include "cJSON.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "error_policy.hpp"
#include "esp_sleep.h"
#include "led_status.hpp"
#include "esp_timer.h"
#include "ota.hpp"
#include "ota_policy.hpp"
#include "production_components.hpp"
#include "supervisor.hpp"
#include "utilities.h"

static const char* TAG = "APP_MAIN";

static esp_err_t registerComponents(SUPERVISOR& supervisor)
{
    for (const auto& component : production_components::descriptors())
    {
        const esp_err_t error = supervisor.registerComponent(component);
        if (error != ESP_OK)
        {
            return error;
        }
    }
    return ESP_OK;
}

static const char* resetReasonName(esp_reset_reason_t r)
{
    switch (r)
    {
        case ESP_RST_POWERON:
            return "POWERON";
        case ESP_RST_EXT:
            return "EXT";
        case ESP_RST_SW:
            return "SW";
        case ESP_RST_PANIC:
            return "PANIC";
        case ESP_RST_INT_WDT:
            return "INT_WDT";
        case ESP_RST_TASK_WDT:
            return "TASK_WDT";
        case ESP_RST_WDT:
            return "WDT";
        case ESP_RST_DEEPSLEEP:
            return "DEEPSLEEP";
        case ESP_RST_BROWNOUT:
            return "BROWNOUT";
        case ESP_RST_SDIO:
            return "SDIO";
        case ESP_RST_USB:
            return "USB";
        case ESP_RST_JTAG:
            return "JTAG";
        case ESP_RST_EFUSE:
            return "EFUSE";
        case ESP_RST_PWR_GLITCH:
            return "PWR_GLITCH";
        case ESP_RST_CPU_LOCKUP:
            return "CPU_LOCKUP";
        default:
            return "UNKNOWN";
    }
}

// A freshly updated image runs pending-verify until this passes (docs/ota.md). The device stays awake meanwhile; a pass keeps
// the image, a fail or a reset before it returns to the previous one.
static void runOtaSelfTest()
{
    if (!ota::pendingVerify())
    {
        return;
    }
    auto&         supervisor = SUPERVISOR::getInstance();
    const int64_t start      = esp_timer_get_time() / 1000;
    supervisor.set_sleep_hold(supervisor::kHoldOta, true);
    for (;;)
    {
        const ota_policy::Snapshot snapshot{supervisor.get_state(),
                                            supervisor.get_lifecycle_status(supervisor::Id::WEBSERVER).phase,
                                            supervisor.get_lifecycle_status(supervisor::Id::CAN).phase,
                                            ota::running()};
        const auto verdict = ota_policy::selfTest(snapshot, static_cast<uint32_t>(esp_timer_get_time() / 1000 - start));
        if (verdict == ota_policy::SelfTest::Pass)
        {
            ESP_LOGI(TAG, "OTA self-test passed: image marked valid (%s)", esp_err_to_name(ota::markValid()));
            break;
        }
        if (verdict == ota_policy::SelfTest::Fail)
        {
            ESP_LOGE(TAG, "OTA self-test failed: rolling back to the previous image");
            const esp_err_t error = ota::rollback();  // returns only when it could not
            ESP_LOGE(TAG, "Rollback not possible: %s; keeping this image", esp_err_to_name(error));
            (void)ota::markValid();
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    supervisor.set_sleep_hold(supervisor::kHoldOta, false);
}

// cJSON builds a tree of tiny nodes (under SPIRAM_MALLOC_ALWAYSINTERNAL), so a 3.5 KB GET /pid_def took 24 KB of internal RAM
// and page-load bursts dropped it under the 8 KiB admission floor (card 0230). Trees are only built and freed from tasks, so
// PSRAM first; without PSRAM the second choice is internal. heap_caps_free releases either.
static void* cjsonAlloc(size_t size)
{
    return heap_caps_malloc_prefer(size, 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}

// ----- app_main --------------------------------------------------------------
extern "C" void app_main(void)
{
    cJSON_Hooks cjsonHooks = {cjsonAlloc, heap_caps_free};
    cJSON_InitHooks(&cjsonHooks);
    const esp_reset_reason_t reason = esp_reset_reason();
    ESP_LOGI(TAG, "Reset reason: %s (%d), free heap %u, min free heap %u", resetReasonName(reason), (int)reason,
             (unsigned)esp_get_free_heap_size(), (unsigned)esp_get_minimum_free_heap_size());
    esp_log_level_set("CAN_DRIVER", ESP_LOG_DEBUG);
    LedStatus& led = LedStatus::getInstance();
    if (led.init(LED_GPIO) != ESP_OK)
    {
        ESP_LOGW(TAG, "LED init failed; running without status LED");
    }
    // esp_log_level_set("ASYNC_WEB_SERVER", ESP_LOG_DEBUG);

    auto&     supervisor = SUPERVISOR::getInstance();
    esp_err_t error      = registerComponents(supervisor);
    if (error == ESP_OK)
    {
        // Admission runs before this synchronous infrastructure stage; ordinary
        // component initialization remains on the supervisor task afterward.
        error = supervisor.init({nullptr, application_components::bootstrapSettings});
    }
    if (error != ESP_OK)
    {
        ESP_LOGE(TAG, "Startup rejected: %s", esp_err_to_name(error));
        // No supervisor task exists to manage power, so nothing else would ever sleep. Rejection is deterministic:
        // deep sleep at the longest backoff and retry on timer wake. Task-creation failure already ran recovery.
        (void)led.deinit();
        if (esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(error_policy::kMaxBackoffS) * 1000000ULL) == ESP_OK)
        {
            esp_deep_sleep_start();
        }
        ESP_LOGE(TAG, "Deep sleep unavailable; idling");
        while (1)
        {
            vTaskDelay(portMAX_DELAY);
        }
    }

    runOtaSelfTest();

    while (SUPERVISOR::getInstance().get_state() != SUPERVISOR::State::RUNNING)
    {
        vTaskDelay(pdMS_TO_TICKS(250));
    }

    ESP_LOGI(TAG, "Started");

    while (1)
    {
        vTaskDelay(1000);
    }
}

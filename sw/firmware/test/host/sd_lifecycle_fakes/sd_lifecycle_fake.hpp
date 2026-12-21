#pragma once

#include "esp_err.h"
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <sys/stat.h>

using TickType_t = uint32_t;
using TaskHandle_t = const int*;
constexpr auto portMAX_DELAY = std::numeric_limits<TickType_t>::max();
constexpr int pdTRUE = 1;
constexpr TickType_t pdMS_TO_TICKS(TickType_t ms) { return ms; }

namespace sd_fake
{
inline constexpr int task1 = 1;
inline constexpr int task2 = 2;
inline TaskHandle_t task = &task1;
inline TickType_t tick = 0;
inline TickType_t gate_wait = 0;
inline bool fail_lease_alloc = false;
inline bool present = true;
inline esp_err_t mount_result = ESP_OK;
inline esp_err_t unmount_result = ESP_OK;
inline esp_err_t format_result = ESP_OK;
inline std::function<void()> during_format;
inline std::function<void()> during_mkdir;
inline bool config_dir = false;
inline bool logs_dir = false;

inline bool* directory(const char* path)
{
    if (std::strcmp(path, "/fake-sd/config") == 0) { return &config_dir; }
    if (std::strcmp(path, "/fake-sd/logs") == 0) { return &logs_dir; }
    return nullptr;
}

inline int stat_path(const char* path, struct stat* st)
{
    if (const bool* exists = directory(path); exists && *exists)
    {
        st->st_mode = S_IFDIR;
        return 0;
    }
    errno = ENOENT;
    return -1;
}

inline int mkdir_path(const char* path, mode_t)
{
    if (during_mkdir) { during_mkdir(); }
    if (bool* exists = directory(path))
    {
        *exists = true;
        return 0;
    }
    errno = ENOENT;
    return -1;
}
}

struct StaticSemaphore_t
{
    TaskHandle_t owner = nullptr;
    unsigned depth = 0;
    bool dynamic = false;
};
using SemaphoreHandle_t = StaticSemaphore_t*;
inline SemaphoreHandle_t xSemaphoreCreateRecursiveMutex()
{
    return sd_fake::fail_lease_alloc ? nullptr : new StaticSemaphore_t{nullptr, 0, true};
}
inline SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t* m) { return m; }
inline void vSemaphoreDelete(SemaphoreHandle_t m) { if (m->dynamic) { delete m; } }
inline TaskHandle_t xSemaphoreGetMutexHolder(SemaphoreHandle_t m) { return m->owner; }
inline int xSemaphoreTakeRecursive(SemaphoreHandle_t m, TickType_t timeout)
{
    if (m->owner != 0 && m->owner != sd_fake::task)
    {
        sd_fake::tick += timeout;
        return 0;
    }
    m->owner = sd_fake::task;
    ++m->depth;
    return pdTRUE;
}
inline void xSemaphoreGiveRecursive(SemaphoreHandle_t m)
{
    if (--m->depth == 0) { m->owner = 0; }
}
inline int xSemaphoreTake(SemaphoreHandle_t m, TickType_t timeout)
{
    const int acquired = xSemaphoreTakeRecursive(m, timeout);
    if (acquired == pdTRUE) { sd_fake::tick += sd_fake::gate_wait; }
    return acquired;
}
inline void xSemaphoreGive(SemaphoreHandle_t m) { xSemaphoreGiveRecursive(m); }
inline TaskHandle_t xTaskGetCurrentTaskHandle() { return sd_fake::task; }
inline TickType_t xTaskGetTickCount() { return sd_fake::tick; }
inline void vTaskDelay(TickType_t ticks) { sd_fake::tick += ticks; }

using gpio_num_t = int;
constexpr gpio_num_t GPIO_NUM_NC = -1;
constexpr int GPIO_MODE_INPUT = 0;
constexpr int GPIO_PULLUP_ONLY = 0;
inline void gpio_reset_pin(gpio_num_t) {}
inline void gpio_set_direction(gpio_num_t, int) {}
inline void gpio_set_pull_mode(gpio_num_t, int) {}
inline int gpio_get_level(gpio_num_t) { return !sd_fake::present; }
inline int64_t esp_timer_get_time() { return int64_t(sd_fake::tick) * 1000; }

struct sdmmc_host_t { int slot, max_freq_khz; };
inline sdmmc_host_t SDMMC_HOST_DEFAULT() { return {}; }
struct sdmmc_slot_config_t { int clk, cmd, d0, d1, d2, d3, gpio_cd, gpio_wp, width, flags; };
struct sdmmc_card_t
{
    struct { char name[16]; } cid;
    struct { unsigned capacity, sector_size; } csd;
    unsigned max_freq_khz;
    bool is_sdio, is_mmc;
};
struct esp_vfs_fat_mount_config_t
{
    bool format_if_mount_failed;
    int max_files;
    unsigned allocation_unit_size;
    bool disk_status_check_enable;
};
inline esp_err_t esp_vfs_fat_sdmmc_mount(const char*, const sdmmc_host_t*, const sdmmc_slot_config_t*,
                                        const esp_vfs_fat_mount_config_t*, sdmmc_card_t** card)
{
    static sdmmc_card_t fake_card{};
    *card = sd_fake::mount_result == ESP_OK ? &fake_card : nullptr;
    return sd_fake::mount_result;
}
inline esp_err_t esp_vfs_fat_sdcard_unmount(const char*, sdmmc_card_t*) { return sd_fake::unmount_result; }
inline esp_err_t esp_vfs_fat_sdcard_format(const char*, sdmmc_card_t*)
{
    if (sd_fake::during_format) { sd_fake::during_format(); }
    if (sd_fake::format_result == ESP_OK)
    {
        sd_fake::config_dir = false;
        sd_fake::logs_dir = false;
    }
    return sd_fake::format_result;
}
inline esp_err_t esp_vfs_fat_info(const char*, uint64_t*, uint64_t*) { return ESP_OK; }

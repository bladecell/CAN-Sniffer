#include "sd_card.hpp"

#include <dirent.h>
#include <errno.h>
#include <limits.h>
#include <string.h>
#include <unistd.h>

#include <cstddef>
#include <memory>
#include <new>
#include <utility>

#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "delete_tree.hpp"
#include "tree_scan.hpp"
#include "sd_format.hpp"
#include "sd_path.hpp"
#include "esp_vfs_fat.h"

static const char* TAG = "SD_CARD";

namespace
{

// SD-2: the supervisor polls the card detect pin every second; it must not queue behind a long transfer.
constexpr TickType_t STATUS_LEASE_TIMEOUT = pdMS_TO_TICKS(250);
constexpr TickType_t DEINIT_LEASE_TIMEOUT = pdMS_TO_TICKS(5000);
// Recursive delete holds the lease the whole time.
constexpr int64_t DELETE_DEADLINE_US = 30LL * 1000 * 1000;

}  // namespace

esp_err_t SDCard::validate_relative_path(const char* path, bool allow_root)
{
    return sd_path::validRelative(path, allow_root) ? ESP_OK : ESP_ERR_INVALID_ARG;
}

SDCard::SDCard() : lifecycle_mutex(xSemaphoreCreateMutexStatic(&lifecycle_storage))
{
    ensure_operation_mutex();
}

SDCard::~SDCard()
{
    {
        Lifecycle lifecycle(*this, portMAX_DELAY);
        if (lifecycle.status() == ESP_OK && card != nullptr && mount_path != nullptr)
        {
            ESP_LOGI(TAG, "Cleaning up and unmounting filesystem from %s...", mount_path);
            esp_err_t ret = unmount_locked(lifecycle);
            if (ret == ESP_OK)
            {
                ESP_LOGI(TAG, "Filesystem successfully unmounted during destruction.");
            }
            else
            {
                ESP_LOGE(TAG, "Failed to unmount filesystem during destruction: %s", esp_err_to_name(ret));
            }
            mount_path = nullptr;
        }
    }

    vSemaphoreDelete(lifecycle_mutex);
    if (operation_mutex != nullptr)
    {
        vSemaphoreDelete(operation_mutex);
    }
}

SDCard::Operation::Operation(SDCard* owner, TaskHandle_t owner_task, esp_err_t status, bool mounted) :
    owner_(owner), owner_task_(owner_task), status_(status), mounted_(mounted)
{
}

SDCard::Operation::Operation(Operation&& other) noexcept
{
    if (other.owned_by_current_task())
    {
        owner_            = other.owner_;
        owner_task_       = other.owner_task_;
        status_           = other.status_;
        mounted_          = other.mounted_;
        file_             = std::exchange(other.file_, nullptr);
        other.owner_      = nullptr;
        other.owner_task_ = nullptr;
        other.status_     = ESP_ERR_INVALID_STATE;
        other.mounted_    = false;
    }
    else
    {
        status_ = (other.status_ == ESP_OK) ? ESP_ERR_INVALID_STATE : other.status_;
    }
}

SDCard::Operation& SDCard::Operation::operator=(Operation&& other) noexcept
{
    if (this == &other)
    {
        return *this;
    }

    const TaskHandle_t current_task = xTaskGetCurrentTaskHandle();

    // Moving an operation from another task must not release this operation
    // before rejecting the source. Either object may represent one recursive
    // mutex level, so leave both untouched when task affinity is violated.
    if ((owner_ != nullptr && owner_task_ != current_task) ||
        (other.owner_ != nullptr && other.owner_task_ != current_task))
    {
        ESP_LOGE(TAG, "Refusing to move-assign SD operation across tasks");
        return *this;
    }

    release();
    owner_            = other.owner_;
    owner_task_       = other.owner_task_;
    status_           = other.status_;
    mounted_          = other.mounted_;
    file_             = std::exchange(other.file_, nullptr);
    other.owner_      = nullptr;
    other.owner_task_ = nullptr;
    other.status_     = ESP_ERR_INVALID_STATE;
    other.mounted_    = false;

    return *this;
}

SDCard::Operation::~Operation()
{
    release();
}

bool SDCard::Operation::acquired() const
{
    return owned_by_current_task();
}

SDCard::Operation::operator bool() const
{
    return acquired();
}

esp_err_t SDCard::Operation::status() const
{
    return (owner_ != nullptr && !owned_by_current_task()) ? ESP_ERR_INVALID_STATE : status_;
}

bool SDCard::Operation::mounted() const
{
    return acquired() && mounted_;
}

bool SDCard::Operation::owned_by_current_task() const
{
    return owner_ != nullptr && status_ == ESP_OK && owner_task_ == xTaskGetCurrentTaskHandle();
}

void SDCard::Operation::release()
{
    if (owner_ != nullptr)
    {
        if (owned_by_current_task())
        {
            sd_file::closeBefore(file_, [this](esp_err_t err) {
                if (err != ESP_OK)
                {
                    ESP_LOGE(TAG, "Failed to close SD file: %s", esp_err_to_name(err));
                }
                xSemaphoreGiveRecursive(owner_->operation_mutex);
            });
        }
        else
        {
            ESP_LOGE(TAG, "Refusing to release SD operation from a non-owner task");
            // The lease stays held, but the stream handle must not leak.
            sd_file::closeBefore(file_, [](esp_err_t) {});
        }
        owner_      = nullptr;
        owner_task_ = nullptr;
        status_     = ESP_ERR_INVALID_STATE;
        mounted_    = false;
    }
}

bool SDCard::ensure_operation_mutex()
{
    SemaphoreHandle_t current = operation_mutex.load();
    if (current != nullptr)
    {
        return true;
    }

    // The constructor can fail to allocate. Concurrent retries must not install different lease mutexes.
    SemaphoreHandle_t created = xSemaphoreCreateRecursiveMutex();
    if (created == nullptr)
    {
        return operation_mutex != nullptr;
    }
    if (!operation_mutex.compare_exchange_strong(current, created))
    {
        vSemaphoreDelete(created);
    }
    return true;
}

SDCard::Lifecycle::Lifecycle(SDCard& owner, TickType_t timeout) : sd(owner)
{
    const TaskHandle_t task = xTaskGetCurrentTaskHandle();
    const SemaphoreHandle_t lease = sd.operation_mutex.load();
    // Reject inverted acquisition and callback reentry rather than waiting on ourselves.
    if ((lease != nullptr && xSemaphoreGetMutexHolder(lease) == task) ||
        xSemaphoreGetMutexHolder(sd.lifecycle_mutex) == task)
    {
        return;
    }

    const TickType_t start = xTaskGetTickCount();
    if (xSemaphoreTake(sd.lifecycle_mutex, timeout) != pdTRUE)
    {
        operation = Operation(nullptr, nullptr, ESP_ERR_TIMEOUT, false);
        return;
    }

    gate_held = true;
    const TickType_t elapsed = xTaskGetTickCount() - start;
    const TickType_t remaining = timeout == portMAX_DELAY ? timeout : elapsed < timeout ? timeout - elapsed : 0;
    operation = sd.acquire_operation(remaining, false, true);
}

SDCard::Lifecycle::~Lifecycle()
{
    operation.release();
    if (!gate_held)
    {
        return;
    }

    // Registration and subsequent transitions stay behind the gate until the batch is delivered.
    for (size_t i = 0; i < count; ++i)
    {
        const auto& callback = events[i] ? sd.mount_callback : sd.unmount_callback;
        if (callback)
        {
            callback();
        }
    }
    xSemaphoreGive(sd.lifecycle_mutex);
}

SDCard::Operation SDCard::acquire_operation(TickType_t timeout, bool require_mounted, bool allow_unavailable)
{
    if (!allow_unavailable && health.unavailable())
    {
        return Operation(nullptr, nullptr, ESP_ERR_INVALID_STATE, false);
    }

    if (!ensure_operation_mutex())
    {
        return Operation(nullptr, nullptr, ESP_ERR_NO_MEM, false);
    }

    if (xSemaphoreTakeRecursive(operation_mutex, timeout) != pdTRUE)
    {
        return Operation(nullptr, nullptr, ESP_ERR_TIMEOUT, false);
    }

    if (!allow_unavailable && health.unavailable())  // tripped while this caller waited for the mutex
    {
        xSemaphoreGiveRecursive(operation_mutex);
        return Operation(nullptr, nullptr, ESP_ERR_INVALID_STATE, false);
    }

    const bool mounted = card != nullptr;
    if (require_mounted && !mounted)
    {
        xSemaphoreGiveRecursive(operation_mutex);
        return Operation(nullptr, nullptr, ESP_ERR_INVALID_STATE, false);
    }

    return Operation(this, xTaskGetCurrentTaskHandle(), ESP_OK, mounted);
}

esp_err_t SDCard::report_io(esp_err_t err)
{
    if (health.reportIo(err))
    {
        // No unmount here: the caller still holds open FILE handles on this volume. update_card_status() unmounts once the
        // lease is free, and retries every loop until it works.
        ESP_LOGE(TAG, "SD card: %d consecutive I/O timeouts, marked unavailable (unmount follows)", sd_health::kTimeoutLimit);
    }
    return err;
}

bool SDCard::unavailable() const
{
    return health.unavailable();
}

sd_health::State SDCard::health_state() const
{
    return health.state();
}

bool SDCard::take_state_change(sd_health::State& out)
{
    return health.takeChange(out);
}

/* SD Card Management */

esp_err_t SDCard::init(const SDCard::Config& config)
{
    Lifecycle lifecycle(*this, portMAX_DELAY);
    if (lifecycle.status() != ESP_OK)
    {
        return lifecycle.status();
    }

    mount_path = config.base_path;
    mount_directories = config.mount_directories;

    // Mount Settings
    mount_config.format_if_mount_failed   = config.format_if_mount_failed;
    mount_config.max_files                = config.max_files;
    mount_config.allocation_unit_size     = 16 * 1024;
    mount_config.disk_status_check_enable = false;

    cd_pin = config.cd_pin;

    gpio_reset_pin(cd_pin);
    gpio_set_direction(cd_pin, GPIO_MODE_INPUT);
    gpio_set_pull_mode(cd_pin, GPIO_PULLUP_ONLY);

    // Native Host Configuration
    host              = SDMMC_HOST_DEFAULT();
    host.slot         = config.slot;
    host.max_freq_khz = MAX_FREQUENCY_KHZ;

    // Slot Configuration
    slot_config.clk = config.sclk_pin;
    slot_config.cmd = config.mosi_pin;
    slot_config.d0  = config.miso_pin;

    slot_config.d1 = GPIO_NUM_NC;
    slot_config.d2 = GPIO_NUM_NC;
    slot_config.d3 = GPIO_NUM_NC;

    slot_config.gpio_cd = GPIO_NUM_NC;
    slot_config.gpio_wp = GPIO_NUM_NC;
    slot_config.width   = 1;
    slot_config.flags   = 0;

    last_stable_state = !card_present();

    update_status_locked(lifecycle);

    if (is_mounted())
    {
        print_card_status();
    }

    ESP_LOGI(TAG, "SDCard driver initialized");
    return ESP_OK;
}

esp_err_t SDCard::deinit()
{
    Lifecycle lifecycle(*this, DEINIT_LEASE_TIMEOUT);
    if (lifecycle.status() != ESP_OK)
    {
        return lifecycle.status();
    }

    if (cd_pin == GPIO_NUM_NC && card == nullptr)
    {
        return ESP_OK;
    }

    esp_err_t ret = unmount_locked(lifecycle);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "SD deinit: unmount failed: %s", esp_err_to_name(ret));
        return ret;
    }

    if (cd_pin != GPIO_NUM_NC)
    {
        gpio_reset_pin(cd_pin);
        cd_pin = GPIO_NUM_NC;
    }
    last_stable_state = false;
    health.noteDeinit();
    return ESP_OK;
}

bool SDCard::card_present()
{
    // A GPIO read needs no lease; taking it made the supervisor wait behind every file transfer (SD-2).
    return cd_pin != GPIO_NUM_NC && gpio_get_level(cd_pin) == 0;
}

void SDCard::update_card_status()
{
    // Bounded: while a download, upload or delete holds the lease a card is in use, so skip this round.
    Lifecycle lifecycle(*this, STATUS_LEASE_TIMEOUT);
    if (lifecycle.status() == ESP_OK)
    {
        update_status_locked(lifecycle);
    }
}

void SDCard::update_status_locked(Lifecycle& lifecycle)
{
    if (cd_pin == GPIO_NUM_NC)
    {
        return;
    }

    if (health.unavailable() && card != nullptr)
    {
        const esp_err_t ret = unmount_locked(lifecycle);
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "Unmount of the unavailable card failed: %s (retrying)", esp_err_to_name(ret));
        }
    }

    bool current_raw = card_present();

    if (current_raw != last_stable_state)
    {
        // Small debounce delay
        vTaskDelay(pdMS_TO_TICKS(100));

        if (card_present() == current_raw)
        {
            last_stable_state = current_raw;

            if (last_stable_state)
            {
                ESP_LOGI(TAG, "SD Card detected, mounting...");
                mount_locked(lifecycle);
            }
            else
            {
                ESP_LOGI(TAG, "SD Card removed, unmounting...");
                unmount_locked(lifecycle);
                health.noteRemoved();
            }
        }
    }
    else if (current_raw && health.unavailable() && health.retryDue(static_cast<uint32_t>(esp_timer_get_time() / 1000)))
    {
        // Still inserted but marked unavailable: try again on a long backoff (a reinsert or a format also clears it).
        ESP_LOGW(TAG, "SD card unavailable, trying to mount again");
        if (unmount_locked(lifecycle) == ESP_OK)
        {
            mount_locked(lifecycle);
        }
    }
}

esp_err_t SDCard::mount_sdcard()
{
    Lifecycle lifecycle(*this, portMAX_DELAY);
    return lifecycle.status() == ESP_OK ? mount_locked(lifecycle) : lifecycle.status();
}

esp_err_t SDCard::mount_locked(Lifecycle& lifecycle)
{
    if (card != nullptr)
    {
        return ESP_OK;
    }

    esp_err_t ret = esp_vfs_fat_sdmmc_mount(mount_path, &host, &slot_config, &mount_config, &card);
    if (ret != ESP_OK)
    {
        card = nullptr;
        return ret;
    }

    health.noteMounted();  // clears unavailable so provisioning can use the normal directory operation

    for (const char* path : mount_directories)
    {
        if (create_directory(path) != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to provision mount directory %s", path);
        }
    }
    lifecycle.note_mount();

    return ret;
}

esp_err_t SDCard::unmount_sdcard()
{
    Lifecycle lifecycle(*this, portMAX_DELAY);
    return lifecycle.status() == ESP_OK ? unmount_locked(lifecycle) : lifecycle.status();
}

esp_err_t SDCard::unmount_locked(Lifecycle& lifecycle)
{
    if (card == nullptr)
    {
        return ESP_OK;
    }

    esp_err_t ret = esp_vfs_fat_sdcard_unmount(mount_path, card);

    if (ret != ESP_OK)
    {
        return ret;
    }

    card = nullptr;
    health.noteUnmounted(sd_health::Reason::Unmounted);

    lifecycle.note_unmount();

    return ESP_OK;
}

esp_err_t SDCard::format_sdcard(TickType_t timeout, bool* admitted)
{
    Lifecycle lifecycle(*this, timeout);
    const esp_err_t admission = lifecycle.status();
    if (admitted != nullptr)
    {
        *admitted = admission == ESP_OK;
    }
    if (admission != ESP_OK)
    {
        return admission;
    }

    esp_err_t ret = sd_format::mountForFormat(
        cd_pin != GPIO_NUM_NC, [this] { return card_present(); }, [this, &lifecycle] { return mount_locked(lifecycle); });
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Cannot format: Mount failed (%s)", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "Formatting SD card...");
    ret = esp_vfs_fat_sdcard_format(mount_path, card);

    if (ret == ESP_OK)
    {
        unmount_locked(lifecycle);
        ret = mount_locked(lifecycle);
    }

    return ret;
}

bool SDCard::is_mounted()
{
    // One pointer read, no lease: callers that need the mount to stay put hold their own lease.
    return card != nullptr;
}

void SDCard::get_sd_info(SDCard::SDInfo& sd_info)
{
    Operation operation = acquire_operation(portMAX_DELAY, false, true);
    if (!operation)
    {
        return;
    }

    sd_info.is_mounted = is_mounted();
    sd_info.is_present = card_present();

    uint64_t total_bytes = 0;
    uint64_t free_bytes  = 0;

    if (mount_path != nullptr)
    {
        esp_vfs_fat_info(mount_path, &total_bytes, &free_bytes);
        strncpy(sd_info.mount_path, mount_path, sizeof(sd_info.mount_path) - 1);
        sd_info.mount_path[sizeof(sd_info.mount_path) - 1] = '\0';
    }
    else
    {
        sd_info.mount_path[0] = '\0';
    }

    sd_info.used_space_mb = (total_bytes >= free_bytes) ? ((total_bytes - free_bytes) / (1024ULL * 1024)) : 0;

    if (card != nullptr)
    {
        strncpy(sd_info.name, card->cid.name, sizeof(sd_info.name) - 1);
        sd_info.name[sizeof(sd_info.name) - 1] = '\0';

        sd_info.capacity_mb  = ((uint64_t)card->csd.capacity * card->csd.sector_size) / (1024ULL * 1024);
        sd_info.max_freq_mhz = card->max_freq_khz / 1000;
        sd_info.is_sdio      = card->is_sdio;
        sd_info.is_mmc       = card->is_mmc;
    }
    else
    {
        sd_info.name[0]      = '\0';
        sd_info.capacity_mb  = 0;
        sd_info.max_freq_mhz = 0;
        sd_info.is_sdio      = 0;
        sd_info.is_mmc       = 0;
    }
}

void SDCard::print_card_status()
{
    Operation operation = acquire_operation(portMAX_DELAY);
    if (!operation)
    {
        return;
    }

    SDCard::SDInfo sd_info;

    get_sd_info(sd_info);

    ESP_LOGI(TAG, "--- SD Card Info ---");
    ESP_LOGI(TAG, "Present: %s", sd_info.is_present ? "true" : "false");
    ESP_LOGI(TAG, "Mounted: %s", sd_info.is_mounted ? "true" : "false");
    if (sd_info.is_mounted)
    {
        ESP_LOGI(TAG, "Name: %s", sd_info.name);
        ESP_LOGI(TAG, "Type: %s", (sd_info.is_sdio) ? "SDIO" : (sd_info.is_mmc) ? "MMC" : "SDSC/SDHC/SDXC");
        ESP_LOGI(TAG, "Capacity: %llu MB", sd_info.capacity_mb);
        ESP_LOGI(TAG, "Used Space: %llu MB", sd_info.used_space_mb);  // Changed to %llu
        ESP_LOGI(TAG, "Speed: %u MHz", (unsigned int)sd_info.max_freq_mhz);
    }
}

void SDCard::on_mount(Callback cb)
{
    // The gate alone orders registration against delivery; card state and lease availability are transient.
    Lifecycle lifecycle(*this, portMAX_DELAY);
    if (!lifecycle.holds_gate())
    {
        return;
    }

    mount_callback = std::move(cb);
}

void SDCard::on_unmount(Callback cb)
{
    // The gate alone orders registration against delivery; card state and lease availability are transient.
    Lifecycle lifecycle(*this, portMAX_DELAY);
    if (!lifecycle.holds_gate())
    {
        return;
    }

    unmount_callback = std::move(cb);
}

/* Filesystem Management */

esp_err_t SDCard::create_file(const char* relative_path)
{
    Operation operation = acquire_operation(portMAX_DELAY);
    if (!operation)
    {
        return operation.status();
    }

    const size_t buffer_size = PATH_MAX;
    std::unique_ptr<char[]> filepath(new (std::nothrow) char[buffer_size]());
    if (!filepath)
    {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = get_absolute_path(relative_path, filepath.get(), buffer_size);

    if (err != ESP_OK)
    {
        return err;
    }

    struct stat st;
    if (stat(filepath.get(), &st) == 0 && S_ISREG(st.st_mode))
    {
        return ESP_OK;
    }

    FILE* f = fopen(filepath.get(), "w");
    if (f == nullptr)
    {
        ESP_LOGE(TAG, "Failed to create file %s: %s", filepath.get(), strerror(errno));
        return ESP_FAIL;
    }
    if (fclose(f) != 0)
    {
        ESP_LOGE(TAG, "Failed to close new file %s: %s", filepath.get(), strerror(errno));
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t SDCard::create_directory(const char* relative_path)
{
    Operation operation = acquire_operation(portMAX_DELAY);
    if (!operation)
    {
        return operation.status();
    }

    const size_t buffer_size = PATH_MAX;
    std::unique_ptr<char[]> filepath(new (std::nothrow) char[buffer_size]());
    if (!filepath)
    {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = get_absolute_path(relative_path, filepath.get(), buffer_size);

    if (err != ESP_OK)
    {
        return err;
    }

    struct stat st;

    if (stat(filepath.get(), &st) == 0)
    {
        if (S_ISDIR(st.st_mode))
        {
            return ESP_OK;  // Already exists
        }
    }

    if (mkdir(filepath.get(), 0777) != 0)
    {
        ESP_LOGE(TAG, "Failed to create directory %s: %s", filepath.get(), strerror(errno));
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t SDCard::delete_file(const char* relative_path)
{
    Operation operation = acquire_operation(portMAX_DELAY);
    if (!operation)
    {
        return operation.status();
    }

    const size_t buffer_size = PATH_MAX;
    std::unique_ptr<char[]> filepath(new (std::nothrow) char[buffer_size]());
    if (!filepath)
    {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = get_absolute_path(relative_path, filepath.get(), buffer_size);

    if (err != ESP_OK)
    {
        return err;
    }

    struct stat st;
    if (stat(filepath.get(), &st) != 0)
    {
        const int stat_errno = errno;
        if (stat_errno == ENOENT || stat_errno == ENOTDIR)
        {
            return ESP_ERR_NOT_FOUND;
        }

        ESP_LOGE(TAG, "Failed to stat file %s (errno: %d)", filepath.get(), stat_errno);
        return ESP_FAIL;
    }

    if (unlink(filepath.get()) != 0)
    {
        ESP_LOGE(TAG, "Failed to delete file %s: %s", filepath.get(), strerror(errno));
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t SDCard::delete_directory(const char* relative_path)
{
    Operation operation = acquire_operation(portMAX_DELAY);
    if (!operation)
    {
        return operation.status();
    }

    // Deleting the mount point is never a valid directory operation. This
    // guard is deliberately below the REST layer as a final safety boundary.
    if (validate_relative_path(relative_path, false) != ESP_OK)
    {
        return ESP_ERR_INVALID_ARG;
    }

    // One heap path buffer shared by every level of the walk (sd_tree::deleteTree keeps no per-level path on the stack).
    const size_t buffer_size = PATH_MAX;
    std::unique_ptr<char[]> filepath(new (std::nothrow) char[buffer_size]);
    if (!filepath)
    {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = get_absolute_path(relative_path, filepath.get(), buffer_size);

    if (err != ESP_OK)
    {
        return err;
    }

    struct stat st;

    if (stat(filepath.get(), &st) != 0)
    {
        const int stat_errno = errno;
        if (stat_errno == ENOENT || stat_errno == ENOTDIR)
        {
            return ESP_ERR_NOT_FOUND;
        }

        ESP_LOGE(TAG, "Failed to stat directory %s (errno: %d)", filepath.get(), stat_errno);
        return ESP_FAIL;
    }

    if (!S_ISDIR(st.st_mode))
    {
        return ESP_ERR_NOT_FOUND;
    }

    size_t len = strlen(filepath.get());
    while (len > 1 && filepath[len - 1] == '/')
    {
        filepath[--len] = '\0';
    }

    const sd_tree::Deadline deadline = {esp_timer_get_time, esp_timer_get_time() + DELETE_DEADLINE_US};
    switch (sd_tree::deleteTree(filepath.get(), buffer_size, len, 0, &deadline))
    {
        case sd_tree::Result::Ok:
            return ESP_OK;
        case sd_tree::Result::TimedOut:
            ESP_LOGE(TAG, "Deleting %s took longer than %d s, stopped", relative_path, static_cast<int>(DELETE_DEADLINE_US / 1000000));
            return ESP_ERR_TIMEOUT;
        case sd_tree::Result::TooDeep:
            ESP_LOGE(TAG, "Directory %s nests deeper than %d levels", relative_path, sd_tree::kMaxDepth);
            return ESP_ERR_INVALID_SIZE;
        case sd_tree::Result::PathTooLong:
            ESP_LOGE(TAG, "Path under %s is too long to delete", relative_path);
            return ESP_ERR_INVALID_SIZE;
        default:
            ESP_LOGE(TAG, "Failed to delete directory %s", relative_path);
            return ESP_FAIL;
    }
}

esp_err_t SDCard::write_file(const char* relative_path, const void* data, size_t size, bool append)
{
    Operation operation = acquire_operation(portMAX_DELAY);
    if (!operation)
    {
        return operation.status();
    }

    const size_t buffer_size = PATH_MAX;
    std::unique_ptr<char[]> filepath(new (std::nothrow) char[buffer_size]());
    if (!filepath)
    {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = get_absolute_path(relative_path, filepath.get(), buffer_size);

    if (err != ESP_OK)
    {
        return err;
    }

    if (data == nullptr || size == 0)
    {
        return ESP_ERR_INVALID_ARG;
    }

    const char* mode = append ? "a" : "w";

    FILE* f = fopen(filepath.get(), mode);
    if (f == nullptr)
    {
        const int open_errno = errno;
        ESP_LOGE(TAG, "Failed to open file %s in mode '%s'", filepath.get(), mode);
        return report_io(sd_health::ioError(open_errno));
    }

    int io_errno = 0;  // errno of the first failed step; EIO and ETIMEDOUT count towards the health trip
    size_t written = fwrite(data, 1, size, f);
    if (written != size)
    {
        io_errno = errno;
    }

    bool flushed = (fflush(f) == 0);
    if (!flushed)
    {
        if (io_errno == 0) { io_errno = errno; }
        ESP_LOGE(TAG, "Flush failed for %s: %s", filepath.get(), strerror(errno));
    }
    if (fsync(fileno(f)) != 0)
    {
        if (io_errno == 0) { io_errno = errno; }
        ESP_LOGE(TAG, "Hardware sync failed for %s!", filepath.get());
        flushed = false;
    }
    const bool closed = (fclose(f) == 0);
    if (!closed)
    {
        if (io_errno == 0) { io_errno = errno; }
        ESP_LOGE(TAG, "Close failed for %s: %s", filepath.get(), strerror(errno));
    }

    if (written != size)
    {
        ESP_LOGE(TAG, "Write incomplete! Wrote %zu/%zu bytes to %s", written, size, filepath.get());
        return report_io(sd_health::ioError(io_errno));
    }
    if (!flushed || !closed)
    {
        return report_io(sd_health::ioError(io_errno));
    }

    ESP_LOGI(TAG, "Successfully %s %zu bytes to %s", append ? "appended" : "wrote", size, filepath.get());
    return report_io(ESP_OK);
}

esp_err_t SDCard::read_file(const char* relative_path, void* buffer, size_t max_size, size_t* bytes_read)
{
    Operation operation = acquire_operation(portMAX_DELAY);
    if (!operation)
    {
        return operation.status();
    }

    const size_t buffer_size = PATH_MAX;
    std::unique_ptr<char[]> filepath(new (std::nothrow) char[buffer_size]());
    if (!filepath)
    {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = get_absolute_path(relative_path, filepath.get(), buffer_size);

    if (err != ESP_OK)
    {
        return err;
    }

    if (buffer == nullptr || max_size == 0)
    {
        return ESP_ERR_INVALID_ARG;
    }

    FILE* f = fopen(filepath.get(), "r");
    if (f == nullptr)
    {
        ESP_LOGE(TAG, "Failed to open file for reading: %s", filepath.get());
        return ESP_FAIL;
    }

    size_t     read_len = fread(buffer, 1, max_size, f);
    const bool read_err = ferror(f) != 0;

    (void)fclose(f);  // read-only handle, nothing to lose on close failure

    if (read_err)
    {
        const int read_errno = errno;
        ESP_LOGE(TAG, "Read error on %s", filepath.get());
        return report_io(sd_health::ioError(read_errno));
    }

    if (bytes_read != nullptr)
    {
        *bytes_read = read_len;
    }

    ESP_LOGI(TAG, "Successfully read %zu bytes from %s", read_len, filepath.get());
    return ESP_OK;
}

esp_err_t SDCard::get_file_tree(const char* relative_path, const sd_tree::Limits& limits, cJSON*& tree)
{
    tree = nullptr;
    if (relative_path == nullptr || !limits.valid())
    {
        return ESP_ERR_INVALID_ARG;
    }

    Operation operation = acquire_operation(portMAX_DELAY);
    if (!operation)
    {
        return operation.status();
    }

    sd_tree::Budget budget(limits);
    const esp_err_t err = scan_directory_locked(relative_path, 0, budget, tree);
    if (err != ESP_OK)
    {
        return err;
    }
    if (cJSON_AddBoolToObject(tree, "truncated", budget.truncated()) == nullptr)
    {
        cJSON_Delete(tree);
        tree = nullptr;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

esp_err_t SDCard::scan_directory_locked(const char* relative_path, int level, sd_tree::Budget& budget, cJSON*& tree)
{
    return sd_tree::scanDirectory(
        relative_path, level, budget, tree,
        [this](const char* rel, char* out, size_t size) { return get_absolute_path(rel, out, size); },
        [](const char* path, struct stat* st) { return stat(path, st); });
}

esp_err_t SDCard::get_absolute_path(const char* relative_path, char* out_buf, size_t out_size)
{
    if (operation_mutex == nullptr || xSemaphoreGetMutexHolder(operation_mutex) != xTaskGetCurrentTaskHandle() ||
        unavailable())
    {
        return ESP_ERR_INVALID_STATE;
    }

    switch (sd_path::absolutePath(mount_path, relative_path, out_buf, out_size))
    {
        case sd_path::JoinResult::Ok:
            return ESP_OK;
        case sd_path::JoinResult::TooLong:
            return ESP_ERR_NO_MEM;
        default:
            return ESP_ERR_INVALID_ARG;
    }
}

bool SDCard::is_path_under(const char* path, const char* root)
{
    return sd_path::isUnder(path, root);
}

esp_err_t SDCard::Operation::open_file(const char* relative_path, const char* mode)
{
    if (!acquired())
    {
        return status();
    }
    if (file_ != nullptr || owner_->unavailable())
    {
        return ESP_ERR_INVALID_STATE;
    }

    if (mode == nullptr || relative_path == nullptr)
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (!mounted())
    {
        ESP_LOGE(TAG, "SD Card not mounted");
        return ESP_FAIL;
    }

    if (strlen(relative_path) <= 1)
    {
        return ESP_FAIL;
    }

    const size_t buffer_size = PATH_MAX;
    std::unique_ptr<char[]> filepath(new (std::nothrow) char[buffer_size]());
    if (!filepath)
    {
        return ESP_ERR_NO_MEM;
    }

    const esp_err_t err = owner_->get_absolute_path(relative_path, filepath.get(), buffer_size);

    if (err != ESP_OK)
    {
        return err;
    }

    file_ = fopen(filepath.get(), mode);

    if (file_ == nullptr)
    {
        ESP_LOGE(TAG, "Failed to open file '%s' in mode '%s'", filepath.get(), mode);
        return ESP_FAIL;
    }

    return ESP_OK;
}

esp_err_t SDCard::Operation::close_file()
{
    esp_err_t result = status();
    close_file_then([&result](esp_err_t err) { result = err; });
    return result;
}

esp_err_t SDCard::Operation::write_chunk(const char* chunk, size_t len)
{
    if (!acquired())
    {
        return status();
    }
    if (file_ == nullptr || owner_->unavailable())
    {
        return ESP_ERR_INVALID_STATE;
    }

    if (chunk == nullptr && len != 0)
    {
        return ESP_FAIL;
    }

    if (len != 0 && fwrite(chunk, 1, len, file_) != len)
    {
        return owner_->report_io(sd_health::ioError(errno));
    }

    return owner_->report_io(ESP_OK);
}

esp_err_t SDCard::Operation::read_chunk(char* chunk, size_t max_len, size_t& bytes_read)
{
    bytes_read = 0;
    if (!acquired())
    {
        return status();
    }
    if (file_ == nullptr || owner_->unavailable())
    {
        return ESP_ERR_INVALID_STATE;
    }
    if (chunk == nullptr)
    {
        return ESP_ERR_INVALID_ARG;
    }

    const esp_err_t result = sd_file::read(file_, chunk, max_len, bytes_read);
    return result != ESP_OK || bytes_read != 0 ? owner_->report_io(result) : result;
}

esp_err_t SDCard::Operation::flush_file()
{
    if (!acquired())
    {
        return status();
    }
    return file_ == nullptr ? ESP_ERR_INVALID_STATE : sd_file::flush(file_);
}

esp_err_t SDCard::get_file_stat(const char* relative_path, struct stat* st)
{
    Operation operation = acquire_operation(portMAX_DELAY);
    if (!operation)
    {
        return operation.status();
    }

    const size_t buffer_size = PATH_MAX;
    std::unique_ptr<char[]> filepath(new (std::nothrow) char[buffer_size]());
    if (!filepath)
    {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = get_absolute_path(relative_path, filepath.get(), buffer_size);

    if (err != ESP_OK)
    {
        return err;
    }

    if (filepath.get() == nullptr || st == nullptr)
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (stat(filepath.get(), st) != 0)
    {
        if (errno == ENOENT || errno == ENOTDIR)
        {
            ESP_LOGD(TAG, "File does not exist: %s", filepath.get());
            return ESP_ERR_NOT_FOUND;
        }

        ESP_LOGE(TAG, "Failed to stat file %s (errno: %d)", filepath.get(), errno);
        return ESP_FAIL;
    }

    return ESP_OK;
}

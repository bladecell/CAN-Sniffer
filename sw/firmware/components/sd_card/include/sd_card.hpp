#pragma once

#include <sys/stat.h>

#include <array>
#include <atomic>
#include <functional>
#include <span>

#include "cJSON.h"
#include "driver/gpio.h"
#include "driver/sdmmc_host.h"
#include "esp_err.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sd_file.hpp"
#include "sd_health.hpp"
#include "sdmmc_cmd.h"
#include "soc/gpio_num.h"
#include "tree_limits.hpp"

#define MAX_FREQUENCY_KHZ 20000

class SDCard
{
public:
    // Owns one recursive SD operation. A lease is task-affine: it must be
    // acquired, used, moved, and destroyed by the same FreeRTOS task. A
    // cross-task lease is invalid and its destructor deliberately does not
    // release the recursive mutex. Acquire this before any non-SD lock.
    class Operation
    {
    public:
        Operation(const Operation&)            = delete;
        Operation& operator=(const Operation&) = delete;
        Operation(Operation&& other) noexcept;
        Operation& operator=(Operation&& other) noexcept;
        ~Operation();

        // True only while this operation owns the SD mutex in this task.
        bool acquired() const;
        explicit operator bool() const;
        // ESP_OK, ESP_ERR_TIMEOUT, or the reason acquisition/use was refused.
        esp_err_t status() const;
        // Mounted-state snapshot taken while the operation was acquired.
        bool mounted() const;

        // One file per operation, closed before releasing the lease on every exit.
        esp_err_t open_file(const char* relative_path, const char* mode);
        esp_err_t read_chunk(char* chunk, size_t max_len, size_t& bytes_read);
        esp_err_t write_chunk(const char* chunk, size_t len);
        esp_err_t flush_file();
        esp_err_t close_file();

        // Runs after close (including a failed close) with this task's lease still held.
        template <typename AfterClose>
        void close_file_then(AfterClose after_close)
        {
            if (owned_by_current_task())
            {
                sd_file::closeBefore(file_, after_close);
            }
        }

    private:
        friend class SDCard;

        Operation(SDCard* owner, TaskHandle_t owner_task, esp_err_t status, bool mounted);
        bool owned_by_current_task() const;
        void release();

        SDCard*      owner_      = nullptr;
        TaskHandle_t owner_task_ = nullptr;
        esp_err_t    status_     = ESP_ERR_INVALID_STATE;
        bool         mounted_    = false;
        FILE*        file_       = nullptr;
    };

    struct Config
    {
        gpio_num_t  miso_pin;  // DAT0
        gpio_num_t  mosi_pin;  // CMD
        gpio_num_t  sclk_pin;  // CLK
        gpio_num_t  cd_pin;    // Card Detect
        const char* base_path;
        int         slot;
        int         max_files;
        bool        format_if_mount_failed;
        // Best-effort provisioning before admitting file I/O. Backing storage must outlive the card configuration.
        std::span<const char* const> mount_directories{};
    };

    struct SDInfo
    {
        char     name[32];
        char     mount_path[32];
        uint64_t capacity_mb;
        uint64_t used_space_mb;
        uint32_t max_freq_mhz;
        bool     is_sdio;
        bool     is_mmc;
        bool     is_mounted;
        bool     is_present;
    };

    esp_err_t init(const SDCard::Config& config);
    // Unmounts and releases the card-detect pin. Bounded wait for the lease (ESP_ERR_TIMEOUT: a transfer is running, retry).
    // After it, update_card_status() and card_present() do nothing until init() runs again. The supervisor calls it in
    // STOPPING and init() again on a wake with a live bus.
    esp_err_t deinit();

    // Acquires the SD mutex for a caller-specified time. If require_mounted is
    // true, a successful operation also guarantees mounted() is true.
    // While the card is unavailable (3 consecutive I/O timeouts, sd_health.hpp) it returns ESP_ERR_INVALID_STATE at once,
    // without waiting for the mutex, unless `allow_unavailable` is set (mount, format and status paths that bring it back).
    Operation acquire_operation(TickType_t timeout, bool require_mounted = false, bool allow_unavailable = false);

    // Feeds the health counter with the result of a card transfer: ESP_OK resets it, ESP_ERR_TIMEOUT counts, the rest is
    // ignored. The third consecutive timeout marks the card unavailable and unmounts it. Returns `err` unchanged.
    esp_err_t report_io(esp_err_t err);
    bool      unavailable() const;
    sd_health::State health_state() const;
    // True once per mount, unmount, removal or trip, with the state after it. Single consumer (the supervisor loop), which
    // broadcasts WebSocket frame 0x06 outside the SD lease.
    bool take_state_change(sd_health::State& out);

    // Lifecycle entry points must not be called with an Operation held by this task.
    esp_err_t mount_sdcard();
    esp_err_t unmount_sdcard();
    // `admitted` distinguishes a lease/gate failure from the same error returned by the card driver.
    esp_err_t format_sdcard(TickType_t timeout = portMAX_DELAY, bool* admitted = nullptr);

    void get_sd_info(SDCard::SDInfo& sd_info);
    bool is_mounted();

    void print_card_status();

    bool card_present();
    void update_card_status();

    esp_err_t create_file(const char* relative_path);
    esp_err_t create_directory(const char* relative_path);
    esp_err_t delete_file(const char* relative_path);
    esp_err_t delete_directory(const char* relative_path);
    esp_err_t write_file(const char* relative_path, const void* data, size_t size, bool append);
    esp_err_t read_file(const char* relative_path, void* buffer, size_t max_size, size_t* bytes_read);
    esp_err_t get_file_stat(const char* relative_path, struct stat* st);
    // Stored (long) name of the entry `relative_path` names, resolving 8.3 aliases and trailing dots/spaces. ESP_OK with the
    // name in `name`, ESP_ERR_NOT_FOUND when confirmed absent, any other error when it cannot be told (not mounted, I/O).
    esp_err_t resolve_name(const char* relative_path, char* name, size_t cap);
    // Builds a directory tree while retaining the caller's SD operation. The
    // output is only populated on success; filesystem failures are returned
    // to the caller instead of being represented as an empty tree.
    // `limits` bounds depth and entry count (tree_limits.hpp). The root object gets "truncated": true when entries were
    // left out (limit reached, or a directory below `limits.depth` was not listed); such a directory node has
    // "truncated": true and no children.
    esp_err_t get_file_tree(const char* relative_path, const sd_tree::Limits& limits, cJSON*& tree);
    // Uses the configured mount path under the caller's existing operation. Does not acquire a lease or do I/O.
    esp_err_t get_absolute_path(const char* relative_path, char* out_buf, size_t out_size);

    // Validates a decoded, slash-separated path relative to the SD mount point.
    static esp_err_t validate_relative_path(const char* path, bool allow_root = true);
    static bool is_path_under(const char* path, const char* root);

    typedef std::function<void()> Callback;

    // Synchronous ordered events, delivered after the whole lifecycle operation releases its lease.
    // Callbacks can take file leases, but cannot start another lifecycle operation or change registration.
    // A compound format may report several events; callbacks see the final state, not intermediate mounts.
    void on_mount(Callback cb);
    void on_unmount(Callback cb);

    SDCard();
    ~SDCard();

    static SDCard& getInstance()
    {
        static SDCard instance;
        return instance;
    }

private:
    SDCard(const SDCard&)            = delete;
    SDCard& operator=(const SDCard&) = delete;
    SDCard(SDCard&&)                 = delete;
    SDCard& operator=(SDCard&&)      = delete;

    class Lifecycle
    {
    public:
        Lifecycle(SDCard& sd, TickType_t timeout);
        ~Lifecycle();
        Lifecycle(const Lifecycle&) = delete;
        Lifecycle& operator=(const Lifecycle&) = delete;

        esp_err_t status() const { return operation.status(); }
        bool holds_gate() const { return gate_held; }
        void note_mount() { note(true); }
        void note_unmount() { note(false); }

    private:
        void note(bool mounted) { if (count < events.size()) { events[count++] = mounted; } }

        SDCard& sd;
        bool gate_held = false;
        Operation operation{nullptr, nullptr, ESP_ERR_INVALID_STATE, false};
        // Format is the longest sequence: initial mount, unmount, remount.
        std::array<bool, 3> events{};
        size_t count = 0;
    };

    bool ensure_operation_mutex();
    esp_err_t mount_locked(Lifecycle& lifecycle);
    esp_err_t unmount_locked(Lifecycle& lifecycle);
    void update_status_locked(Lifecycle& lifecycle);
    esp_err_t scan_directory_locked(const char* relative_path, int level, sd_tree::Budget& budget, cJSON*& tree);

    bool       last_stable_state = false;
    gpio_num_t cd_pin            = GPIO_NUM_NC;

    sdmmc_card_t*              card         = nullptr;
    sdmmc_host_t               host         = {};
    esp_vfs_fat_mount_config_t mount_config = {};
    sdmmc_slot_config_t        slot_config  = {};
    const char*                mount_path   = nullptr;
    std::span<const char* const> mount_directories{};

    Callback mount_callback;
    Callback unmount_callback;
    StaticSemaphore_t lifecycle_storage;
    std::atomic<SemaphoreHandle_t> operation_mutex{nullptr};
    const SemaphoreHandle_t lifecycle_mutex;
    sd_health::Tracker health;
};

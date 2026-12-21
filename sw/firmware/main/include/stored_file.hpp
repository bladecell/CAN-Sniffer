#pragma once

#include <dirent.h>
#include <optional>
#include <string_view>
#include <utility>

#if defined(ESP_PLATFORM) && !defined(__linux__)
#include "freertos/FreeRTOS.h"
#else
#include <mutex>
#endif

#include "atomic_file.hpp"
#include "sd_health.hpp"
#include "storage_paths.hpp"

namespace stored_file
{

enum class Medium { Sd, Flash, ReadOnly };

inline Medium mediumFor(const char* path)
{
  const std::string_view name = path != nullptr ? path : "";
  const auto onMount = [&](std::string_view root) {
    return name == root || (name.starts_with(root) && name[root.size()] == '/');
  };
  return onMount(storage_paths::kSdcard) ? Medium::Sd :
         onMount(storage_paths::kDefaults) ? Medium::ReadOnly : Medium::Flash;
}

inline bool missing(int error) { return error == ENOENT || error == ENOTDIR; }

namespace detail
{
// LittleFS accepts repeated separators and ".". Compare components without
// changing the path passed to POSIX (in particular, a trailing separator).
inline std::string_view nextComponent(std::string_view& path)
{
  while (!path.empty())
  {
    const size_t split = path.find('/');
    const auto part = path.substr(0, split);
    path.remove_prefix(split == path.npos ? path.size() : split + 1);
    if (!part.empty() && part != ".")
    {
      return part;
    }
  }
  return {};
}

inline bool samePath(std::string_view a, std::string_view b)
{
  for (;;)
  {
    const auto part = nextComponent(a);
    if (part != nextComponent(b)) { return false; }
    if (part.empty()) { return true; }
  }
}

// Only registry metadata is protected here. No waiting for a file owner,
// VFS calls, callbacks, or SD acquisition inside this critical section.
#if defined(ESP_PLATFORM) && !defined(__linux__)
inline portMUX_TYPE registryLock = portMUX_INITIALIZER_UNLOCKED;
struct RegistryGuard
{
  RegistryGuard() { portENTER_CRITICAL(&registryLock); }
  ~RegistryGuard() { portEXIT_CRITICAL(&registryLock); }
};
#else
inline std::mutex registryLock;
struct RegistryGuard
{
  std::lock_guard<std::mutex> guard{registryLock};
};
#endif

class FlashLease
{
public:
  bool acquire(const char* path)
  {
    const RegistryGuard guard;
    for (auto* entry = head_; entry != nullptr; entry = entry->next_)
    {
      if (samePath(entry->path_, path)) { return false; }
    }
    path_ = path;
    next_ = head_;
    head_ = this;
    return true;
  }

  void release()
  {
    if (path_ == nullptr) { return; }
    const RegistryGuard guard;
    auto** entry = &head_;
    while (*entry != this) { entry = &(*entry)->next_; }
    *entry = next_;
    path_ = nullptr;
  }

private:
  inline static FlashLease* head_ = nullptr;
  FlashLease* next_ = nullptr;
  const char* path_ = nullptr;
};

inline esp_err_t atomicStatus(atomic_file::Result result)
{
  switch (result)
  {
    case atomic_file::Result::Ok: return ESP_OK;
    case atomic_file::Result::PathTooLong: return ESP_ERR_INVALID_ARG;
    case atomic_file::Result::NoMem: return ESP_ERR_NO_MEM;
    case atomic_file::Result::TimedOut: return ESP_ERR_TIMEOUT;
    default: return ESP_FAIL;
  }
}
}

struct NoCard
{
  struct Operation { esp_err_t status() const { return ESP_ERR_INVALID_STATE; } };
  Operation acquire_operation(uint32_t, bool) { return {}; }
  void report_io(esp_err_t) {}
};

struct NoClock
{
  int64_t operator()() const { return 0; }
};

// One synchronous, task-affine transaction. While admitted, the selected
// volume/path remains protected until after any open file is closed.
template <class Card, class Clock>
class File
{
public:
  explicit File(Card& card, Clock clock = {}) : card_(card), clock_(clock) {}
  File(const File&) = delete;
  File& operator=(const File&) = delete;
  ~File() { reset(); }

  esp_err_t enter(const char* path, Medium medium, uint32_t wait = 0)
  {
    reset();
    if (path == nullptr || *path == '\0' || strlen(path) >= sizeof(path_)) { return ESP_ERR_INVALID_ARG; }
    if (medium == Medium::Sd)
    {
      sd_.emplace(card_.acquire_operation(wait, true));
      const auto status = sd_->status();
      if (status != ESP_OK)
      {
        sd_.reset();
        return status;
      }
    }
    memcpy(path_, path, strlen(path) + 1);
    if (medium == Medium::Flash && !flash_.acquire(path_))
    {
      path_[0] = '\0';
      return ESP_ERR_INVALID_STATE;
    }
    medium_ = medium;
    return ESP_OK;
  }

  void reset()
  {
    (void)close();
    flash_.release();
    sd_.reset();
    path_[0] = '\0';
  }

  esp_err_t enterRead(const char* path, Medium medium, uint32_t wait = 0)
  {
    const auto admission = enter(path, medium, wait);
    if (admission == ESP_OK && medium != Medium::ReadOnly) { atomic_file::recover(path_); }
    return admission;
  }

  int stat(struct stat& st) const { return ::stat(path_, &st); }
  int openRead(const char* mode = "rb")
  {
    (void)close();
    errno = 0;
    file_ = fopen(path_, mode);
    return file_ == nullptr ? (errno != 0 ? errno : EIO) : 0;
  }
  FILE* get() const { return file_; }
  esp_err_t readExact(char* data, size_t size)
  {
    if (file_ == nullptr || fread(data, 1, size, file_) != size || ferror(file_) != 0 ||
        fgetc(file_) != EOF || ferror(file_) != 0)
    {
      return ESP_FAIL;
    }
    struct stat after;
    return fstat(fileno(file_), &after) == 0 && after.st_size >= 0 &&
           static_cast<uintmax_t>(after.st_size) == size ? ESP_OK : ESP_FAIL;
  }

  int close()
  {
    FILE* file = std::exchange(file_, nullptr);
    return file == nullptr ? 0 : fclose(file);
  }

  // Only callers with an existing timed-transfer policy feed SD health.
  esp_err_t replace(const char* data, size_t size, bool bounded = false)
  {
    if (path_[0] == '\0' || medium_ == Medium::ReadOnly) { return ESP_ERR_INVALID_STATE; }
    return transfer(bounded, [&](auto expired) { return atomic_file::write(path_, data, size, expired); });
  }

  // Copy is SD-to-SD: the same lease protects both paths, including FAT aliases.
  esp_err_t copy(const char* source)
  {
    if (!sd_) { return ESP_ERR_INVALID_STATE; }
    return transfer(true, [&](auto expired) { return atomic_file::copy(source, path_, expired); });
  }

  // Flat, synchronous iteration. The caller owns entry selection and caps.
  template <class Visit>
  static esp_err_t list(Card& card, const char* dir, Medium medium, uint32_t wait, Visit visit)
  {
    // A flat listing does not recover or mutate files; do not reserve a flash path.
    File listing(card);
    const auto status = listing.enter(dir, medium == Medium::Sd ? Medium::Sd : Medium::ReadOnly, wait);
    if (status != ESP_OK) { return status; }
    DIR* entries = opendir(dir);
    if (entries == nullptr) { return missing(errno) ? ESP_ERR_NOT_FOUND : ESP_FAIL; }
    while (const auto* entry = readdir(entries))
    {
      if (!visit(entry->d_name)) { break; }
    }
    return closedir(entries) == 0 ? ESP_OK : ESP_FAIL;
  }

private:
  template <class Transfer>
  esp_err_t transfer(bool bounded, Transfer perform)
  {
    const int64_t deadline = bounded ? clock_() + sd_health::kOpDeadlineUs : 0;
    const auto expired = [&] { return bounded && clock_() >= deadline; };
    const auto result = detail::atomicStatus(perform(expired));
    if (bounded && sd_) { card_.report_io(result); }
    return result;
  }

  Card& card_;
  Clock clock_;
  std::optional<decltype(std::declval<Card&>().acquire_operation(uint32_t{}, true))> sd_;
  detail::FlashLease flash_;
  FILE* file_ = nullptr;
  Medium medium_ = Medium::ReadOnly;
  char path_[272]{}; // SD copy's absolute path buffer size.
};

using FlashFile = File<NoCard, NoClock>;
inline NoCard noCard;
inline FlashFile flashFile() { return FlashFile(noCard); }
}

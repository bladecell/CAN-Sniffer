// dashboards_store.hpp: the dashboards layout document (DASH-FLASH.1). It lives on flash at
// /userdata/ui/dashboards.json; the setting dashboards_path may point it at an /sdcard/ file instead. The firmware only
// checks that the body is one JSON object and stores the bytes as received. Host tests use temp directories.
#pragma once

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string_view>

#include <sys/stat.h>
#include <unistd.h>

#include "cJSON.h"
#include "settings_validation.hpp"
#include "single_flight.hpp"
#include "storage_paths.hpp"
#include "stored_file.hpp"

namespace dashboards_store
{

// Body and stored file cap, the same as a PID file.
constexpr size_t kBodyMax = 64 * 1024;
// Free flash kept besides the new file: LittleFS metadata and the old copy that lives until the rename.
constexpr size_t kSpaceHeadroom = 8 * 1024;

enum class Status
{
  Ok,
  Created,
  BadBody,
  TooLarge,
  StoreFull,
  NotFound,
  NoMem,
  IoError,
  Busy,  // another read or write holds flight()
};

// Preserve route-local admission for dashboard reads and writes. The stored-file handle protects the selected file
// from other callers; the GET keeps both guards until the stream ends.
inline SingleFlight& flight()
{
  static SingleFlight f;
  return f;
}

struct Problem
{
  int         http;
  const char* code;
  const char* reason;
};

inline Problem describe(Status s)
{
  switch (s)
  {
    case Status::BadBody: return {400, "BAD_BODY", "The dashboards document must be one JSON object"};
    case Status::TooLarge: return {413, "TOO_LARGE", "The dashboards document is larger than 64 KiB"};
    case Status::StoreFull: return {409, "STORE_FULL", "No room for the dashboards document on the device"};
    case Status::NotFound: return {404, "NOT_FOUND", "No dashboards document stored"};
    case Status::NoMem: return {500, "NO_MEMORY", "Out of memory"};
    case Status::Busy: return {503, "BUSY", "The dashboards document is being read or saved"};
    default: return {500, "IO_ERROR", "The dashboards document could not be read or written"};
  }
}

// dashboards_path: exactly the flash default, or an /sdcard/ path to a "<name>.json" file (any case) that passes the
// settings path rules (no "..", no control characters, at most 255 bytes).
inline bool settingValid(std::string_view p)
{
  if (p == storage_paths::kDefaultDashboards)
  {
    return true;
  }
  constexpr std::string_view kSd = "/sdcard/";
  if (p.substr(0, kSd.size()) != kSd || !settings_validation::sdPathValid(p) || p.back() == '/')
  {
    return false;
  }
  const size_t slash = p.rfind('/');
  const std::string_view name = p.substr(slash + 1);
  if (name.size() <= 5)
  {
    return false;
  }
  const std::string_view ext = name.substr(name.size() - 5);
  constexpr char want[] = ".json";
  for (size_t i = 0; i < 5; i++)
  {
    const char c = ext[i] >= 'A' && ext[i] <= 'Z' ? static_cast<char>(ext[i] + 32) : ext[i];
    if (c != want[i])
    {
      return false;
    }
  }
  return true;
}

// Read order: the SD override (when configured and valid), then the flash default. Returns the count (1 or 2).
inline size_t candidates(const char* configured, const char* (&out)[2])
{
  size_t n = 0;
  if (configured != nullptr && strcmp(configured, storage_paths::kDefaultDashboards) != 0 && settingValid(configured))
  {
    out[n++] = configured;
  }
  out[n++] = storage_paths::kDefaultDashboards;
  return n;
}

// Opens `path` for reading after finishing an interrupted save. Not a regular file: NotFound. Above kBodyMax: TooLarge.
template <class File>
inline Status openRead(File& file, size_t& size)
{
  size = 0;
  struct stat st;
  if (file.stat(st) != 0 || !S_ISREG(st.st_mode))
  {
    return Status::NotFound;
  }
  if (st.st_size < 0 || static_cast<size_t>(st.st_size) > kBodyMax)
  {
    return Status::TooLarge;
  }
  if (file.openRead() != 0)
  {
    return Status::IoError;
  }
  size = static_cast<size_t>(st.st_size);
  return Status::Ok;
}

// Only an unavailable candidate (mapped to NotFound by the opener) or a missing file falls through.
// A file that exists but is too large or unreadable is that error, so a later PUT never overwrites it unseen.
// `served` is the path that was opened. `slot` must hold flight() (Busy otherwise).
template <class Open>
inline Status openFirst(const SingleFlight::Guard& slot, const char* const* paths, size_t n, Open open, const char*& served)
{
  served = nullptr;
  if (!slot.held())
  {
    return Status::Busy;
  }
  Status last = Status::NotFound;
  for (size_t i = 0; i < n; i++)
  {
    last = open(paths[i]);
    if (last == Status::Ok)
    {
      served = paths[i];
    }
    if (last != Status::NotFound)
    {
      return last;
    }
  }
  return last;
}

// True when text[0..len) is exactly one JSON object, with optional whitespace around it.
inline bool isOneObject(const char* text, size_t len)
{
  if (text == nullptr || len == 0)
  {
    return false;
  }
  const char* end  = nullptr;
  cJSON*      root = cJSON_ParseWithLengthOpts(text, len, &end, 0);
  const bool  obj  = root != nullptr && cJSON_IsObject(root) && end != nullptr && end >= text && end <= text + len;
  cJSON_Delete(root);
  if (!obj)
  {
    return false;
  }
  for (; end < text + len; ++end)
  {
    if (*end != ' ' && *end != '\t' && *end != '\r' && *end != '\n')
    {
      return false;
    }
  }
  return true;
}

struct WriteTarget
{
  Status status = Status::Ok;
  esp_err_t sdError = ESP_OK;
  size_t freeBytes = SIZE_MAX;
};

template <class File, class Quota>
WriteTarget prepareWrite(File& file, const char* path, uint32_t wait, Quota quota)
{
  const auto medium = stored_file::mediumFor(path);
  const auto admission = file.enter(path, medium, wait);
  if (admission != ESP_OK)
  {
    return medium == stored_file::Medium::Sd ? WriteTarget{Status::IoError, admission} : WriteTarget{Status::Busy};
  }
  WriteTarget target;
  // The actual volume decides the lease; the legacy path predicate still decides the quota.
  if (!storage_paths::usesSdCard(path) && !quota(target.freeBytes))
  {
    target.status = Status::IoError;
  }
  return target;
}

// Validates `body` and stores it as received through a temp file and rename. The parent directory is created when
// missing (one level: /userdata/ui). `freeBytes` is the quota budget. Created: a new file; Ok: replaced.
// `slot` must hold flight() (Busy otherwise).
template <class File>
inline Status put(const SingleFlight::Guard& slot, File& file, const char* path, const char* body, size_t len, size_t freeBytes)
{
  if (!slot.held())
  {
    return Status::Busy;
  }
  if (len > kBodyMax)
  {
    return Status::TooLarge;
  }
  if (!isOneObject(body, len))
  {
    return Status::BadBody;
  }
  if (path == nullptr || strlen(path) > atomic_file::kPathMax)
  {
    return Status::IoError;
  }
  if (freeBytes < len + kSpaceHeadroom)
  {
    return Status::StoreFull;
  }
  char dir[atomic_file::kPathMax + 1];
  memcpy(dir, path, strlen(path) + 1);
  char* slash = strrchr(dir, '/');
  if (slash != nullptr && slash != dir)
  {
    *slash = '\0';
    if (mkdir(dir, 0755) != 0 && errno != EEXIST)
    {
      return Status::IoError;
    }
  }
  struct stat st;
  const bool  exists = file.stat(st) == 0;
  if (exists && !S_ISREG(st.st_mode))
  {
    return Status::IoError;
  }
  switch (file.replace(body, len))
  {
    case ESP_OK: return exists ? Status::Ok : Status::Created;
    case ESP_ERR_NO_MEM: return Status::NoMem;
    default: return Status::IoError;
  }
}

}  // namespace dashboards_store

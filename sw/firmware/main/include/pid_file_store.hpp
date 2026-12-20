// pid_file_store.hpp: read, write and delete of PID files in /defaults (read only) and /userdata (CFG-FILES.1).
// POSIX and cJSON only, no ESP-IDF: host tests run it on temp directories. Every name and body is hostile input.
#pragma once

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include <sys/stat.h>
#include <unistd.h>
#include <dirent.h>

#include "atomic_file.hpp"
#include "cJSON.h"
#include "input_limits.hpp"
#include "pid_json.hpp"
#include "single_flight.hpp"
#include "storage_paths.hpp"

namespace pid_file_store
{

// Stored size cap, the same as PUT /pid_def.
constexpr size_t kBodyMax = 64 * 1024;
// New files in /userdata stop here; replacing an existing file always works. GET /pid_files lists at most 48 in all.
constexpr size_t kMaxUserFiles = 32;
// Free flash kept besides the new file: LittleFS metadata and the old copy that lives until the rename.
constexpr size_t kSpaceHeadroom = 8 * 1024;

struct Dirs
{
  const char* defaults = storage_paths::kDefaults;
  const char* userdata = storage_paths::kUserdata;
};

struct Ref
{
  bool defaults = false;  // else /userdata
  char name[storage_paths::kListNameMax + 1] = {};
};

enum class Status
{
  Ok,
  Created,
  BadName,
  ReadOnly,
  BadBody,   // not a valid PID array; `reason` and `httpStatus` say why
  TooLarge,
  StoreFull,
  NotFound,
  IsActive,
  NoMem,
  IoError,
  Busy,  // another PID file read, write or delete holds flight()
};

// One PID file read, write or delete at a time. A read runs atomic_file::recover(), which must never see a write between
// its two renames, so openRead, put and remove need a held Guard on this slot, and a GET keeps it until its stream ends.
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

// The HTTP answer for a failed Status (BadBody carries its own status and reason from the parser).
inline Problem describe(Status s)
{
  switch (s)
  {
    case Status::BadName: return {400, "BAD_NAME", "Name must be <name>.json, 6..69 characters of A-Za-z0-9._-, not starting with '.'"};
    case Status::ReadOnly: return {403, "READ_ONLY", "Files under /defaults are read-only"};
    case Status::BadBody: return {400, "BAD_BODY", "Not a valid PID definition array"};
    case Status::TooLarge: return {413, "TOO_LARGE", "The PID file is larger than 64 KiB"};
    case Status::StoreFull: return {409, "STORE_FULL", "No room for another PID file on the device"};
    case Status::NotFound: return {404, "NOT_FOUND", "No such PID file"};
    case Status::IsActive: return {409, "ACTIVE_FILE", "This is the active PID file; activate another one first"};
    case Status::NoMem: return {500, "NO_MEMORY", "Out of memory"};
    case Status::Busy: return {503, "BUSY", "Another PID file change or read is running"};
    default: return {500, "IO_ERROR", "The PID file could not be read or written"};
  }
}

// "<stem>.json", 6..69 characters, not hidden, only [A-Za-z0-9._-]: no separators, no escapes to decode.
inline bool nameOk(const char* name)
{
  if (!storage_paths::listableName(name))
  {
    return false;
  }
  for (const char* p = name; *p != '\0'; ++p)
  {
    const char c = *p;
    if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '-'))
    {
      return false;
    }
  }
  return true;
}

// `rest` is "userdata/<name>" or "defaults/<name>" (the URI after /api/v1/pid_files/, query already refused).
inline bool parseRest(const char* rest, Ref& out)
{
  out = Ref{};
  if (rest == nullptr)
  {
    return false;
  }
  const char* name = nullptr;
  if (strncmp(rest, "userdata/", 9) == 0)
  {
    name = rest + 9;
  }
  else if (strncmp(rest, "defaults/", 9) == 0)
  {
    out.defaults = true;
    name         = rest + 9;
  }
  if (name == nullptr || !nameOk(name))
  {
    out = Ref{};
    return false;
  }
  memcpy(out.name, name, strlen(name) + 1);
  return true;
}

inline bool pathFor(const Dirs& d, const Ref& r, char* out, size_t cap)
{
  return storage_paths::joinPath(r.defaults ? d.defaults : d.userdata, r.name, out, cap);
}

// Listable regular files in dir, counted up to `limit`.
inline size_t countFiles(const char* dir, size_t limit)
{
  DIR* d = opendir(dir);
  if (d == nullptr)
  {
    return 0;
  }
  size_t n = 0;
  while (n < limit)
  {
    const struct dirent* e = readdir(d);
    if (e == nullptr)
    {
      break;
    }
    char path[storage_paths::kListNameMax + 270];
    struct stat st;
    if (storage_paths::listableName(e->d_name) && storage_paths::joinPath(dir, e->d_name, path, sizeof(path)) &&
        stat(path, &st) == 0 && S_ISREG(st.st_mode))
    {
      ++n;
    }
  }
  closedir(d);
  return n;
}

// Validates `array` as a PID definition array and stores it as the canonical JSON (same serializer as save) through a
// temp file and rename. `freeBytes` is the free space of the volume, `freeHeap` the free heap (see pidjson::parse). Created: a new file; Ok: replaced.
inline Status put(const Dirs& dirs, const Ref& ref, const cJSON* array, size_t freeBytes, const char** reason,
                  int* httpStatus, size_t* count, size_t freeHeap = SIZE_MAX)
{
  if (ref.defaults)
  {
    return Status::ReadOnly;
  }
  char path[storage_paths::kListNameMax + 270];
  if (!nameOk(ref.name) || !pathFor(dirs, ref, path, sizeof(path)))
  {
    return Status::BadName;
  }
  std::vector<PIDDefinitionData> defs;
  const pidjson::ParseResult     parsed = pidjson::parse(array, defs, freeHeap);
  if (!parsed.ok)
  {
    *reason     = parsed.reason;
    *httpStatus = parsed.httpStatus;
    return Status::BadBody;
  }
  cJSON* out = pidjson::serialize(defs);
  if (out == nullptr)
  {
    return Status::NoMem;
  }
  char* text = cJSON_PrintUnformatted(out);
  cJSON_Delete(out);
  if (text == nullptr)
  {
    return Status::NoMem;
  }
  const size_t len = strlen(text);
  Status       st  = Status::Ok;
  struct stat  fs;
  if (len > kBodyMax)
  {
    st = Status::TooLarge;
  }
  else if (stat(path, &fs) == 0 && !S_ISREG(fs.st_mode))
  {
    st = Status::IoError;
  }
  else
  {
    const bool exists = stat(path, &fs) == 0;
    if ((!exists && countFiles(dirs.userdata, kMaxUserFiles) >= kMaxUserFiles) || freeBytes < len + kSpaceHeadroom)
    {
      st = Status::StoreFull;
    }
    else
    {
      switch (atomic_file::write(path, text, len))
      {
        case atomic_file::Result::Ok:
          st = exists ? Status::Ok : Status::Created;
          break;
        case atomic_file::Result::NoMem:
          st = Status::NoMem;
          break;
        default:
          st = Status::IoError;
          break;
      }
    }
  }
  free(text);
  if (st == Status::Ok || st == Status::Created)
  {
    *count = defs.size();
  }
  return st;
}

// Deletes one /userdata file. The running pid_def_path file and the stored one (NVS, loaded next boot; a settings PATCH
// can make them differ) are refused: the next boot would find no file to load.
inline Status remove(const Dirs& dirs, const Ref& ref, const char* activePath, const char* storedPath = nullptr)
{
  if (ref.defaults)
  {
    return Status::ReadOnly;
  }
  char path[storage_paths::kListNameMax + 270];
  if (!nameOk(ref.name) || !pathFor(dirs, ref, path, sizeof(path)))
  {
    return Status::BadName;
  }
  if ((activePath != nullptr && strcmp(activePath, path) == 0) || (storedPath != nullptr && strcmp(storedPath, path) == 0))
  {
    return Status::IsActive;
  }
  struct stat st;
  if (stat(path, &st) != 0 || !S_ISREG(st.st_mode))
  {
    return Status::NotFound;
  }
  return unlink(path) == 0 ? Status::Ok : Status::IoError;
}

// Opens one file for reading. Files above PID_FILE_MAX (the load limit) are refused. `slot` must hold flight() for /userdata (Busy otherwise).
inline Status openRead(const SingleFlight::Guard& slot, const Dirs& dirs, const Ref& ref, FILE*& f, size_t& size)
{
  f    = nullptr;
  size = 0;
  char path[storage_paths::kListNameMax + 270];
  if (!nameOk(ref.name) || !pathFor(dirs, ref, path, sizeof(path)))
  {
    return Status::BadName;
  }
  if (!ref.defaults)
  {
    if (!slot.held())
    {
      return Status::Busy;
    }
    atomic_file::recover(path);
  }
  struct stat st;
  if (stat(path, &st) != 0 || !S_ISREG(st.st_mode))
  {
    return Status::NotFound;
  }
  if (st.st_size < 0 || static_cast<size_t>(st.st_size) > input_limits::PID_FILE_MAX)
  {
    return Status::TooLarge;
  }
  f = fopen(path, "rb");
  if (f == nullptr)
  {
    return Status::IoError;
  }
  size = static_cast<size_t>(st.st_size);
  return Status::Ok;
}

}  // namespace pid_file_store

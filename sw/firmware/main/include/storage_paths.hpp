// storage_paths.hpp: the three file roots (FLASHDEF-2..4). No ESP-IDF includes, so host tests feed it hostile strings.
//   /sdcard    SD card, writable, absent without a card (needs the SD operation lease)
//   /defaults  read-only LittleFS image built into the flash (partition "defaults")
//   /userdata  writable LittleFS (partition "userdata"), formatted on first mount, never part of the flash image
#pragma once

#include <cstddef>
#include <cstring>

#include "sd_path.hpp"

namespace storage_paths
{

constexpr const char* kSdcard   = "/sdcard";
constexpr const char* kDefaults = "/defaults";
constexpr const char* kUserdata = "/userdata";

constexpr const char* kDefaultPidDef = "/defaults/pid_def.json";
constexpr const char* kDefaultDtcs   = "/defaults/dtcs.bin";
// Dashboards layout document (DASH-FLASH.1). /userdata/ui is a subfolder, so the flat PID file listing never sees it.
constexpr const char* kDefaultDashboards = "/userdata/ui/dashboards.json";

// Longest file stem of a save-as copy; "/userdata/" + stem + ".json" stays far below the 255 byte path limit.
constexpr size_t kStemMax = 64;

inline bool under(const char* path, const char* root)
{
  // The root itself and a bare trailing slash are not files.
  return sd_path::isUnder(path, root) && strlen(path) > strlen(root) + 1;
}

inline bool usesSdCard(const char* path) { return under(path, kSdcard); }
inline bool readOnly(const char* path) { return under(path, kDefaults); }
inline bool valid(const char* path)
{
  return under(path, kSdcard) || under(path, kDefaults) || under(path, kUserdata);
}

// Target of a save-as for a path under /defaults: "/userdata/<stem>.json". The stem is the source's file name without
// its extension, characters outside [A-Za-z0-9._-] replaced by '_', at most kStemMax characters; an empty stem becomes
// "pid_def". The same source always gives the same target, so a later save-as overwrites the earlier copy. False (and
// out[0] = 0) for a source that is not a valid read-only file or when the result does not fit cap.
inline bool saveAsTarget(const char* src, char* out, size_t cap)
{
  if (out == nullptr || cap == 0)
  {
    return false;
  }
  out[0] = '\0';
  if (src == nullptr || !readOnly(src))
  {
    return false;
  }
  const char* name = strrchr(src, '/') + 1;
  size_t      stem = strlen(name);
  if (const char* dot = strrchr(name, '.'); dot != nullptr)
  {
    stem = static_cast<size_t>(dot - name);
  }
  if (stem > kStemMax)
  {
    stem = kStemMax;
  }
  if (stem == 0)
  {
    name = "pid_def";
    stem = strlen(name);
  }
  const size_t rootLen = strlen(kUserdata);
  if (rootLen + 1 + stem + 5 + 1 > cap)
  {
    return false;
  }
  memcpy(out, kUserdata, rootLen);
  out[rootLen] = '/';
  char* w      = out + rootLen + 1;
  for (size_t i = 0; i < stem; i++)
  {
    const char c  = name[i];
    const bool ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' ||
                    c == '_' || c == '-';
    w[i] = ok ? c : '_';
  }
  constexpr char kExt[] = ".json";
  for (size_t i = 0; i < sizeof(kExt); i++)  // includes the NUL
  {
    w[stem + i] = kExt[i];
  }
  return true;
}

// DTC description files in lookup order: the configured path (the SD override) when it is under a root, then the
// built-in /defaults/dtcs.bin. Returns the count (1 or 2) written to out.
inline size_t dtcCandidates(const char* configured, const char* (&out)[2])
{
  size_t n = 0;
  if (valid(configured) && strcmp(configured, kDefaultDtcs) != 0)
  {
    out[n++] = configured;
  }
  out[n++] = kDefaultDtcs;
  return n;
}

// Longest file name the PID file listing reports (the same bound as a save-as name: stem + ".json").
constexpr size_t kListNameMax = kStemMax + 5;

// A directory entry the PID file listing may report: "<stem>.json" (any case), 6..69 characters, not hidden, no
// separators or control characters.
inline bool listableName(const char* name)
{
  if (name == nullptr || name[0] == '.' || strchr(name, '/') != nullptr || !sd_path::validRelative(name, false))
  {
    return false;
  }
  const size_t n = strlen(name);
  if (n < 6 || n > kListNameMax)
  {
    return false;
  }
  const char* ext = name + n - 5;
  const char  want[] = ".json";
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

// "<dir>/<name>" into out; false (out[0] = 0) when it does not fit cap or an argument is null.
inline bool joinPath(const char* dir, const char* name, char* out, size_t cap)
{
  if (out == nullptr || cap == 0)
  {
    return false;
  }
  out[0] = '\0';
  if (dir == nullptr || name == nullptr)
  {
    return false;
  }
  const size_t d = strlen(dir);
  const size_t n = strlen(name);
  if (d + 1 + n + 1 > cap)
  {
    return false;
  }
  memcpy(out, dir, d);
  out[d] = '/';
  memcpy(out + d + 1, name, n);
  out[d + 1 + n] = '\0';
  return true;
}

// "sdcard", "defaults" or "userdata" for a path under that root, else nullptr.
inline const char* rootName(const char* path)
{
  if (under(path, kSdcard))
  {
    return "sdcard";
  }
  if (under(path, kDefaults))
  {
    return "defaults";
  }
  return under(path, kUserdata) ? "userdata" : nullptr;
}

}  // namespace storage_paths

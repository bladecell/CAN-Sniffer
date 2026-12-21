// Decides whether a generic SD write (PUT, DELETE, copy destination) would hit a file a component is using. Pure: no ESP-IDF.
#pragma once

#include <cctype>
#include <cstddef>
#include <cstring>

#include "storage_paths.hpp"

namespace in_use_guard
{

// Skips a leading "/sdcard" mount prefix. Other paths keep their form.
inline const char* afterMount(const char* p)
{
  constexpr char kMount[] = "/sdcard";
  if (strncmp(p, kMount, sizeof(kMount) - 1) == 0 && p[sizeof(kMount) - 1] == '/') { return p + sizeof(kMount) - 1; }
  return p;
}

inline bool sameText(const char* a, const char* b, size_t n)
{
  for (size_t i = 0; i < n; ++i)
  {
    if (std::tolower(static_cast<unsigned char>(a[i])) != std::tolower(static_cast<unsigned char>(b[i]))) { return false; }
  }
  return true;
}

// `request` is the path of a write, `busy` the path of a file in use. Both may carry "/sdcard" and a leading "/". True when
// the request is that file, or a directory (trailing '/') that contains it. FAT is case-insensitive, so the compare is too.
inline bool hits(const char* request, const char* busy)
{
  if (request == nullptr || busy == nullptr || busy[0] == '\0') { return false; }
  request = afterMount(request);
  busy    = afterMount(busy);
  while (*request == '/') { ++request; }
  while (*busy == '/') { ++busy; }
  const size_t rl = strlen(request);
  const size_t bl = strlen(busy);
  if (rl == 0) { return true; }  // the card root contains everything
  if (request[rl - 1] == '/') { return bl >= rl && sameText(request, busy, rl); }
  return rl == bl && sameText(request, busy, rl);
}

inline bool hitsActivePid(const char* request, const char* active)
{
  return storage_paths::usesSdCard(active) && hits(request, active);
}

}  // namespace in_use_guard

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

// Answer of the directory lookup for one path prefix.
enum class Lookup
{
  Found,    // the entry exists; `name` holds its stored (long) name
  Missing,  // confirmed absent (no file or no parent directory)
  Error,    // could not tell: card unmounted, lease lost, I/O error
};

// Never resolves: names are compared textually (after FAT trimming). Used by tests with a real temp directory.
inline Lookup noLookup(const char*, char*, size_t) { return Lookup::Missing; }

constexpr size_t kMaxComponents = 16;
constexpr size_t kMaxPath       = 272;

// A path as FAT sees it: components with trailing dots and spaces removed (FatFS drops them), each replaced by the stored
// name when the entry exists, so 8.3 aliases and case variants become the one real name.
struct Canon
{
  char   buf[kMaxPath];
  size_t start[kMaxComponents];
  size_t len[kMaxComponents];
  size_t count;
  bool   dir;  // request ended in '/'
};

// False when the path cannot be tied to a name: too deep or long, a component that trims to nothing, or a lookup error.
// The caller treats that as in use.
template <class Resolve>
bool canonicalize(const char* path, Resolve resolve, Canon& c)
{
  c.count = 0;
  c.dir   = false;
  size_t used    = 0;
  bool   missing = false;  // below a missing entry nothing exists, so the rest stays textual
  path           = afterMount(path);
  while (*path == '/') { ++path; }
  while (*path != '\0')
  {
    const char* end = strchr(path, '/');
    size_t      n   = end == nullptr ? strlen(path) : static_cast<size_t>(end - path);
    c.dir           = end != nullptr;
    const char* next = end == nullptr ? path + n : end + 1;
    while (n > 0 && (path[n - 1] == '.' || path[n - 1] == ' ')) { --n; }
    if (n == 0 || c.count == kMaxComponents || used + 1 + n >= kMaxPath) { return false; }
    c.buf[used] = '/';
    memcpy(c.buf + used + 1, path, n);
    c.buf[used + 1 + n] = '\0';
    if (!missing)
    {
      char         name[kMaxPath];
      const Lookup r = resolve(c.buf, name, sizeof(name));
      if (r == Lookup::Error) { return false; }
      if (r == Lookup::Found)
      {
        n = strlen(name);
        if (n == 0 || used + 1 + n >= kMaxPath) { return false; }
        memcpy(c.buf + used + 1, name, n);
        c.buf[used + 1 + n] = '\0';
      }
      else { missing = true; }
    }
    c.start[c.count] = used + 1;
    c.len[c.count]   = n;
    ++c.count;
    used += 1 + n;
    path = next;
    while (*path == '/') { ++path; }  // callers validate; stay safe on doubled slashes
  }
  return true;
}

// `request` is the path of a write, `busy` the path of a file in use. Both may carry "/sdcard" and a leading "/". True when
// the request is that file, or a directory (trailing '/') that contains it, under any name FAT gives it: case, trailing dots
// and spaces, 8.3 alias (found through `resolve(prefix, name, cap)`, which needs the SD lease). Any doubt is a hit.
template <class Resolve>
bool hits(const char* request, const char* busy, Resolve resolve)
{
  if (request == nullptr || busy == nullptr || busy[0] == '\0') { return false; }
  Canon r;
  Canon b;
  if (!canonicalize(request, resolve, r) || !canonicalize(busy, resolve, b)) { return true; }
  if (r.count == 0) { return true; }  // the card root contains everything
  if (r.count > b.count || (!r.dir && r.count != b.count)) { return false; }
  for (size_t i = 0; i < r.count; ++i)
  {
    if (r.len[i] != b.len[i] || !sameText(r.buf + r.start[i], b.buf + b.start[i], r.len[i])) { return false; }
  }
  return true;
}

inline bool hits(const char* request, const char* busy) { return hits(request, busy, noLookup); }

template <class Resolve>
bool hitsActivePid(const char* request, const char* active, Resolve resolve)
{
  return storage_paths::usesSdCard(active) && hits(request, active, resolve);
}

inline bool hitsActivePid(const char* request, const char* active) { return hitsActivePid(request, active, noLookup); }

}  // namespace in_use_guard

// POST /sd_card/move decision: one rename() on the card, never a copy. Pure (POSIX only, no ESP-IDF), so a host test runs it
// on a temp dir. Paths are the absolute, already validated ones from sd_path::absoluteFile. The caller holds the SD lease.
#pragma once

#include <sys/stat.h>

#include <cerrno>
#include <cstdio>

#include "in_use_guard.hpp"

namespace sd_move
{

enum class Status
{
  Ok,
  SameFile,   // 400: source and destination name the same file (FAT ignores case)
  InUse,      // 409 IN_USE: source or destination is a file a component is using
  NotFound,   // 404: source missing
  NotAFile,   // 400: source is a directory (files only)
  Exists,     // 409 EXISTS: destination exists, a rename never replaces it
  NoParent,   // 400: destination directory is missing
  Failed,     // 500: the card refused the rename
};

inline bool sameName(const char* a, const char* b)
{
  size_t n = 0;
  while (a[n] != '\0' && b[n] != '\0') { ++n; }
  return a[n] == b[n] && in_use_guard::sameText(a, b, n);
}

// `inUse(path)` tells whether a component is using that path (sd_path_in_use on the device).
template <class InUse>
Status run(const char* source, const char* destination, InUse inUse)
{
  if (sameName(source, destination)) { return Status::SameFile; }
  if (inUse(source) || inUse(destination)) { return Status::InUse; }
  struct stat st;
  if (stat(source, &st) != 0) { return (errno == ENOENT || errno == ENOTDIR) ? Status::NotFound : Status::Failed; }
  if (!S_ISREG(st.st_mode)) { return Status::NotAFile; }
  if (stat(destination, &st) == 0) { return Status::Exists; }
  if (rename(source, destination) == 0) { return Status::Ok; }
  switch (errno)
  {
    case EEXIST:  return Status::Exists;
    case ENOENT:
    case ENOTDIR: return Status::NoParent;
    default:      return Status::Failed;
  }
}

}  // namespace sd_move

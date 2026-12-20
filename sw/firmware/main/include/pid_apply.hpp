// pid_apply.hpp: loading a file only replaces the live set. PUT /pid_def replaces the live set, then saves it to the active file in the same call.
// A /defaults file is read-only: the save goes to its /userdata copy, which becomes the active path.
#pragma once

#include <cstddef>
#include <cstring>

#include "esp_err.h"
#include "storage_paths.hpp"

namespace pid_apply
{

struct SaveOutcome
{
  esp_err_t error;
  bool      busy;  // the bounded SD operation lease could not be had
};

struct Result
{
  esp_err_t error            = ESP_OK;  // first failure: replace, then save
  bool      replaced         = false;   // the live set was replaced (stays so when the save fails)
  bool      sdBusy           = false;
  bool      saveAs           = false;
  bool      pathNotPersisted = false;   // the copy is written but NVS still names the read-only file
  char      target[256]      = "";      // file written (or tried)
};

// Resolves the file to write for `path`: a read-only path becomes its /userdata copy. False when none can be derived.
inline bool resolveTarget(const char* path, char* out, size_t cap, bool& saveAs)
{
  saveAs = false;
  if (path == nullptr || out == nullptr || cap == 0)
  {
    return false;
  }
  if (!storage_paths::valid(path))
  {
    return false;
  }
  if (storage_paths::readOnly(path))
  {
    saveAs = true;
    return storage_paths::saveAsTarget(path, out, cap);
  }
  if (strlen(path) >= cap)
  {
    return false;
  }
  strcpy(out, path);
  return true;
}

// Save step shared with POST /pid_def/save: write `target` (already resolved), repoint the active path after a save-as.
template <class Save, class Persist>
void saveTarget(Result& r, Save save, Persist persist)
{
  const SaveOutcome s = save(r.target);
  r.error             = s.error;
  r.sdBusy            = s.busy;
  if (s.error == ESP_OK && r.saveAs && persist(r.target) != ESP_OK)
  {
    r.pathNotPersisted = true;
  }
}

// Load path (boot, POST /pid_def/load): replace the live set only. Never writes a file or repoints the active path.
template <class Replace>
Result replaceOnly(Replace replace)
{
  Result r;
  r.error = replace();
  r.replaced = r.error == ESP_OK;
  return r;
}

template <class Replace, class Save, class Persist>
Result replaceAndSave(const char* activePath, Replace replace, Save save, Persist persist)
{
  Result r = replaceOnly(replace);
  if (!r.replaced)
  {
    return r;
  }
  if (!resolveTarget(activePath, r.target, sizeof(r.target), r.saveAs))
  {
    r.error = ESP_ERR_INVALID_ARG;
    return r;
  }
  saveTarget(r, save, persist);
  return r;
}

}  // namespace pid_apply

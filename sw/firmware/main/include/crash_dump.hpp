#pragma once

#include <cstddef>
#include <cstdint>

#include "esp_err.h"

// The core dump the panic handler left in the coredump partition (CRASH-REP2). Read once at the first call and cached: the
// partition only changes at a panic (which reboots) or through erase(). Holds no driver, task or heap after a call returns.
namespace crash_dump
{
struct Info
{
  bool     present = false;  // a dump is stored, valid or not
  bool     valid   = false;  // its checksum matched; the fields below are read only from a valid dump
  uint32_t size    = 0;      // image bytes, checksum included
  uint32_t id      = 0;      // last 4 bytes of the image (its checksum): differs from one dump to the next
  bool     summary = false;  // task, pc and elf_sha were read
  uint32_t pc      = 0;
  char     task[16]   = {};
  char     elfSha[17] = {};  // the crashed app's ELF SHA-256 prefix (CONFIG_APP_RETRIEVE_LEN_ELF_SHA hex digits)
  char     reason[160] = {};  // panic reason text, empty when the dump has none
};

// A copy of the cached state.
Info info();

// Calls `sink` with consecutive chunks of the whole image under the dump lock, so an erase cannot run in between.
// `ready` can stop before each read (ESP_ERR_TIMEOUT). Sink failure is returned unchanged.
// ESP_ERR_NOT_FOUND: no dump. ESP_ERR_INVALID_STATE: another stream or an erase holds the dump.
esp_err_t stream(bool (*ready)(void* ctx), esp_err_t (*sink)(void* ctx, const void* data, size_t len), void* ctx);

// Erases the partition (about 1-3 s of flash erase). ESP_ERR_INVALID_STATE: a stream holds the dump.
esp_err_t erase();
}  // namespace crash_dump

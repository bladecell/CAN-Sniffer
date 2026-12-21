#include "crash_dump.hpp"

#include <atomic>
#include <cstdlib>
#include <cstring>

#include "crash_dump_text.hpp"
#include "esp_core_dump.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

namespace crash_dump
{
namespace
{
const char* const TAG = "crash_dump";

constexpr size_t kChunk = 2048;

Info              s_info;
bool              s_loaded = false;
std::atomic<bool> s_busy{false};  // a stream or an erase owns the partition

SemaphoreHandle_t cacheLock()
{
  static StaticSemaphore_t buffer;
  static SemaphoreHandle_t handle = xSemaphoreCreateMutexStatic(&buffer);
  return handle;
}

const esp_partition_t* partition()
{
  return esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_COREDUMP, nullptr);
}

// Fills s_info from flash. The summary is parsed only from a dump whose checksum matched.
void load()
{
  s_info = Info{};
  size_t addr = 0;
  size_t size = 0;
  const esp_partition_t* part = partition();
  if (part == nullptr || esp_core_dump_image_get(&addr, &size) != ESP_OK || size < sizeof(uint32_t) || size > part->size)
  {
    return;
  }
  s_info.present = true;
  s_info.size    = static_cast<uint32_t>(size);
  (void)esp_partition_read(part, size - sizeof(uint32_t), &s_info.id, sizeof(s_info.id));
  s_info.valid = esp_core_dump_image_check() == ESP_OK;
  if (!s_info.valid)
  {
    ESP_LOGW(TAG, "Stored core dump is corrupt (%u bytes)", static_cast<unsigned>(size));
    return;
  }
  auto* summary = static_cast<esp_core_dump_summary_t*>(calloc(1, sizeof(esp_core_dump_summary_t)));
  if (summary != nullptr && esp_core_dump_get_summary(summary) == ESP_OK)
  {
    s_info.summary = true;
    s_info.pc      = summary->exc_pc;
    crash_dump_text::copyPrintable(s_info.task, sizeof(s_info.task), summary->exc_task, sizeof(summary->exc_task));
    crash_dump_text::copyPrintable(s_info.elfSha, sizeof(s_info.elfSha), reinterpret_cast<const char*>(summary->app_elf_sha256),
                                   sizeof(summary->app_elf_sha256));
  }
  free(summary);
  char reason[sizeof(s_info.reason)] = {};
  if (esp_core_dump_get_panic_reason(reason, sizeof(reason)) == ESP_OK)
  {
    crash_dump_text::copyPrintable(s_info.reason, sizeof(s_info.reason), reason, sizeof(reason));
  }
  ESP_LOGW(TAG, "Core dump stored: %u bytes, task %s, %s", static_cast<unsigned>(size), s_info.task, s_info.reason);
}

bool acquire()
{
  bool expected = false;
  return s_busy.compare_exchange_strong(expected, true);
}
}  // namespace

Info info()
{
  SemaphoreHandle_t lock = cacheLock();
  xSemaphoreTake(lock, portMAX_DELAY);
  if (!s_loaded)
  {
    load();
    s_loaded = true;
  }
  const Info copy = s_info;
  xSemaphoreGive(lock);
  return copy;
}

esp_err_t stream(bool (*ready)(void* ctx), esp_err_t (*sink)(void* ctx, const void* data, size_t len), void* ctx)
{
  if (ready == nullptr || sink == nullptr)
  {
    return ESP_ERR_INVALID_ARG;
  }
  if (!ready(ctx))
  {
    return ESP_ERR_TIMEOUT;
  }
  const Info current = info();
  if (!ready(ctx))
  {
    return ESP_ERR_TIMEOUT;
  }
  const esp_partition_t* part = partition();
  if (!current.present || part == nullptr)
  {
    return ESP_ERR_NOT_FOUND;
  }
  if (!acquire())
  {
    return ESP_ERR_INVALID_STATE;
  }
  esp_err_t err = ESP_OK;
  auto* chunk = static_cast<uint8_t*>(malloc(kChunk));
  if (chunk == nullptr)
  {
    err = ESP_ERR_NO_MEM;
  }
  for (uint32_t offset = 0; err == ESP_OK && offset < current.size;)
  {
    if (!ready(ctx))
    {
      err = ESP_ERR_TIMEOUT;
      break;
    }
    const size_t n = current.size - offset < kChunk ? current.size - offset : kChunk;
    err = esp_partition_read(part, offset, chunk, n);
    if (err == ESP_OK)
    {
      err = sink(ctx, chunk, n);
    }
    offset += n;
  }
  free(chunk);
  s_busy.store(false);
  return err;
}

esp_err_t erase()
{
  if (!acquire())
  {
    return ESP_ERR_INVALID_STATE;
  }
  const esp_err_t err = esp_core_dump_image_erase();
  SemaphoreHandle_t lock = cacheLock();
  xSemaphoreTake(lock, portMAX_DELAY);
  s_loaded = false;  // read the partition again: after a failed erase it may hold half a dump
  xSemaphoreGive(lock);
  s_busy.store(false);
  ESP_LOGI(TAG, "Core dump erase: %s", esp_err_to_name(err));
  return err;
}
}  // namespace crash_dump

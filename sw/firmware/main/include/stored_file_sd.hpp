#pragma once

#include "esp_timer.h"
#include "sd_card.hpp"
#include "stored_file.hpp"

namespace stored_file
{
struct Clock
{
  int64_t operator()() const { return esp_timer_get_time(); }
};
using DeviceFile = File<SDCard, Clock>;
inline DeviceFile deviceFile() { return DeviceFile(SDCard::getInstance()); }

template <class Visit>
esp_err_t listDevice(const char* dir, uint32_t wait, Visit visit)
{
  return DeviceFile::list(SDCard::getInstance(), dir, mediumFor(dir), wait, visit);
}
}

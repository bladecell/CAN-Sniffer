#pragma once

#include "power_settings.hpp"
#include "cJSON.h"
#include "settings_validation.hpp"
#include <cstddef>
#include <cstring>

namespace power_settings
{
struct PatchResult
{
  size_t count;
  const char* error;
};

inline PatchResult patch(const cJSON* json, Config& config)
{
  if (!cJSON_IsObject(json)) { return {0, "system settings must be an object"}; }
  Config candidate = config;
  bool seen[9]{};
  size_t count = 0;
  for (const cJSON* item = json->child; item != nullptr; item = item->next)
  {
    if (item->string == nullptr) { continue; }
    int field = -1;
    if (strcmp(item->string, "stay_awake_voltage_mv") == 0) { field = 0; }
    else if (strcmp(item->string, "low_battery_voltage_mv") == 0) { field = 1; }
    else if (strcmp(item->string, "sleep_enabled") == 0) { field = 2; }
    else if (strcmp(item->string, "auto_poll") == 0) { field = 3; }
    else if (strcmp(item->string, "inactivity_timeout_s") == 0) { field = 4; }
    else if (strcmp(item->string, "sleep_interval_s") == 0) { field = 5; }
    else if (strcmp(item->string, "low_battery_sleep_interval_s") == 0) { field = 6; }
    else if (strcmp(item->string, "button_wake") == 0) { field = 7; }
    else if (strcmp(item->string, "can_wake") == 0) { field = 8; }
    if (field < 0) { continue; }
    if (seen[field]) { return {0, "duplicate power setting"}; }
    seen[field] = true;
    if (field == 2 || field == 3 || field == 7 || field == 8)
    {
      if (!cJSON_IsBool(item))
      {
        return {0, field == 2 ? "sleep_enabled must be a boolean" : field == 3 ? "auto_poll must be a boolean" : field == 7 ? "button_wake must be a boolean" : "can_wake must be a boolean"};
      }
      (field == 2 ? candidate.sleep_enabled : field == 3 ? candidate.auto_poll : field == 7 ? candidate.button_wake : candidate.can_wake) =
        cJSON_IsTrue(item);
    }
    else if (field >= 4 && field <= 6)
    {
      int64_t value = 0;
      const bool inactivity = field == 4;
      if (!cJSON_IsNumber(item) || !settings_validation::checkedInt(item->valuedouble, inactivity ? 10 : 5, 3600, value))
      {
        return {0, inactivity ? "inactivity_timeout_s must be an integer in 10..3600" : "sleep intervals must be integers in 5..3600 s"};
      }
      (field == 4 ? candidate.inactivity_timeout_s : field == 5 ? candidate.sleep_interval_s : candidate.low_battery_sleep_interval_s) =
        static_cast<uint32_t>(value);
    }
    else
    {
      int64_t value = 0;
      if (!cJSON_IsNumber(item) || !settings_validation::checkedInt(item->valuedouble, 9000, 16000, value))
      {
        return {0, "voltage thresholds must be integers in 9000..16000 mV"};
      }
      if (field == 0) { candidate.stay_awake_voltage_mv = static_cast<uint32_t>(value); }
      else { candidate.low_battery_voltage_mv = static_cast<uint32_t>(value); }
    }
    ++count;
  }
  if (const char* error = check(candidate)) { return {0, error}; }
  config = candidate;
  return {count, nullptr};
}

inline bool append(cJSON* object, const Config& c)
{
  return cJSON_AddNumberToObject(object, "stay_awake_voltage_mv", c.stay_awake_voltage_mv) != nullptr &&
         cJSON_AddNumberToObject(object, "low_battery_voltage_mv", c.low_battery_voltage_mv) != nullptr &&
         cJSON_AddBoolToObject(object, "sleep_enabled", c.sleep_enabled) != nullptr &&
         cJSON_AddBoolToObject(object, "auto_poll", c.auto_poll) != nullptr &&
         cJSON_AddNumberToObject(object, "inactivity_timeout_s", c.inactivity_timeout_s) != nullptr &&
         cJSON_AddNumberToObject(object, "sleep_interval_s", c.sleep_interval_s) != nullptr &&
         cJSON_AddNumberToObject(object, "low_battery_sleep_interval_s", c.low_battery_sleep_interval_s) != nullptr &&
         cJSON_AddBoolToObject(object, "button_wake", c.button_wake) != nullptr &&
         cJSON_AddBoolToObject(object, "can_wake", c.can_wake) != nullptr;
}
}

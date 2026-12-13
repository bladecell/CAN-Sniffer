#pragma once

#include "power_settings.hpp"
#include "esp_log.h"
#include "nvs.h"

namespace power_settings
{
inline bool useDefault(esp_err_t error)
{
  return error == ESP_ERR_NVS_NOT_FOUND || error == ESP_ERR_NVS_TYPE_MISMATCH || error == ESP_ERR_NVS_INVALID_LENGTH;
}

// Getters return actual typed NVS results. New keys are optional for legacy devices;
// malformed values never trigger a write or erase from this read path. Power settings are
// non-critical: any read error except partition corruption (which keeps the section's bounded
// recovery) logs and degrades to defaults so boot continues.
template <class GetU32, class GetU8>
esp_err_t read(Config& c, GetU32 getU32, GetU8 getU8)
{
  static const char* TAG = "POWER_SETTINGS";
  Config candidate;
  uint32_t awake = 0, low = 0;
  uint8_t enabled = 0;
  bool awakeOk = false, lowOk = false;
  const esp_err_t a = getU32("p_awake_mv", awake);
  const esp_err_t l = getU32("p_low_mv", low);
  const esp_err_t e = getU8("p_sleep", enabled);
  uint8_t poll = 1;
  const esp_err_t p = getU8("auto_poll", poll);
  uint32_t inactivity = 0, interval = 0, lowInterval = 0;
  uint8_t button = 1;
  uint8_t canWake = 0;
  const esp_err_t ti = getU32("p_inact_s", inactivity);
  const esp_err_t ts = getU32("p_slp_s", interval);
  const esp_err_t tl = getU32("p_lslp_s", lowInterval);
  const esp_err_t tb = getU8("p_btn", button);
  const esp_err_t tc = getU8("p_canwk", canWake);
  for (const esp_err_t error : {a, l, e, p, ti, ts, tl, tb, tc})
  {
    if (error == ESP_ERR_NVS_CORRUPT_KEY_PART) { return error; }
    if (error != ESP_OK && !useDefault(error))
    {
      ESP_LOGE(TAG, "Power settings read failed (%s); using defaults", esp_err_to_name(error));
      c = Config{};
      return ESP_OK;
    }
  }
  if (a == ESP_OK && voltageValid(awake)) { candidate.stay_awake_voltage_mv = awake; awakeOk = true; }
  if (l == ESP_OK && voltageValid(low)) { candidate.low_battery_voltage_mv = low; lowOk = true; }
  if (e == ESP_OK && enabled <= 1) { candidate.sleep_enabled = enabled != 0; }
  if (p == ESP_OK && poll <= 1) { candidate.auto_poll = poll != 0; }  // missing or bad: stays on
  // Each new key falls back to its default alone when missing or out of range.
  if (ti == ESP_OK && inactivityValid(inactivity)) { candidate.inactivity_timeout_s = inactivity; }
  if (ts == ESP_OK && intervalValid(interval)) { candidate.sleep_interval_s = interval; }
  if (tl == ESP_OK && intervalValid(lowInterval)) { candidate.low_battery_sleep_interval_s = lowInterval; }
  if (tb == ESP_OK && button <= 1) { candidate.button_wake = button != 0; }
  if (tc == ESP_OK && canWake <= 1) { candidate.can_wake = canWake != 0; }
  if (check(candidate) != nullptr)
  {
    const Config defaults;
    ESP_LOGW(TAG, "Thresholds inconsistent (p_awake_mv %u%s, p_low_mv %u%s); using defaults %u/%u",
             static_cast<unsigned>(candidate.stay_awake_voltage_mv), awakeOk ? "" : " default",
             static_cast<unsigned>(candidate.low_battery_voltage_mv), lowOk ? "" : " default",
             static_cast<unsigned>(defaults.stay_awake_voltage_mv),
             static_cast<unsigned>(defaults.low_battery_voltage_mv));
    candidate.stay_awake_voltage_mv = defaults.stay_awake_voltage_mv;
    candidate.low_battery_voltage_mv = defaults.low_battery_voltage_mv;
  }
  c = candidate;
  return ESP_OK;
}

// The containing settings section commits only after paths and power fields succeed.
template <class SetU32, class SetU8>
esp_err_t write(const Config& c, SetU32 setU32, SetU8 setU8)
{
  if (check(c) != nullptr) { return ESP_ERR_INVALID_ARG; }
  esp_err_t error = setU32("p_awake_mv", c.stay_awake_voltage_mv);
  if (error != ESP_OK) { return error; }
  error = setU32("p_low_mv", c.low_battery_voltage_mv);
  if (error != ESP_OK) { return error; }
  error = setU8("p_sleep", c.sleep_enabled ? 1 : 0);
  if (error != ESP_OK) { return error; }
  error = setU8("auto_poll", c.auto_poll ? 1 : 0);
  if (error != ESP_OK) { return error; }
  error = setU32("p_inact_s", c.inactivity_timeout_s);
  if (error != ESP_OK) { return error; }
  error = setU32("p_slp_s", c.sleep_interval_s);
  if (error != ESP_OK) { return error; }
  error = setU32("p_lslp_s", c.low_battery_sleep_interval_s);
  if (error != ESP_OK) { return error; }
  error = setU8("p_btn", c.button_wake ? 1 : 0);
  if (error != ESP_OK) { return error; }
  return setU8("p_canwk", c.can_wake ? 1 : 0);
}
}

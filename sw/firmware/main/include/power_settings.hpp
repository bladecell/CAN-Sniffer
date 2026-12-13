#pragma once

#include <cstdint>

namespace power_settings
{
struct Config
{
  uint32_t stay_awake_voltage_mv = 13200;
  uint32_t low_battery_voltage_mv = 11400;
  bool sleep_enabled = true;
  bool auto_poll = true;  // OBD polling at OBD start (boot and every wake); NVS key auto_poll
  uint32_t inactivity_timeout_s = 60;       // bus down this long (and voltage at or below stay-awake) before sleep
  uint32_t sleep_interval_s = 10;           // timer wake interval
  uint32_t low_battery_sleep_interval_s = 60;  // timer wake interval below low_battery_voltage_mv
  bool button_wake = true;                  // BOOT button (GPIO0) wakes the light sleep
  bool can_wake = false;                    // CAN RX activity wakes the light sleep (the transceiver receiver stays active in standby)
};

constexpr bool inactivityValid(uint32_t s) { return s >= 10 && s <= 3600; }
constexpr bool intervalValid(uint32_t s) { return s >= 5 && s <= 3600; }

constexpr bool voltageValid(uint32_t mv) { return mv >= 9000 && mv <= 16000; }

inline const char* check(const Config& c)
{
  if (!voltageValid(c.stay_awake_voltage_mv) || !voltageValid(c.low_battery_voltage_mv))
  {
    return "voltage thresholds must be integers in 9000..16000 mV";
  }
  if (!inactivityValid(c.inactivity_timeout_s)) { return "inactivity_timeout_s must be an integer in 10..3600"; }
  if (!intervalValid(c.sleep_interval_s) || !intervalValid(c.low_battery_sleep_interval_s))
  {
    return "sleep intervals must be integers in 5..3600 s";
  }
  if (c.low_battery_voltage_mv >= c.stay_awake_voltage_mv)
  {
    return "low_battery_voltage_mv must be below stay_awake_voltage_mv";
  }
  return nullptr;
}

}

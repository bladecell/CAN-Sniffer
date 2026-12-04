// The fixed folders on the SD card, relative to the mount (docs/sd-card.md). None of them is a setting.
export const SD_DIRS = {
  config: "config",
  send: "config/send",
  rules: "config/rules",
  trips: "logs/trips",
  captures: "logs/captures",
} as const;

export const RULES_FILE = `${SD_DIRS.rules}/rules.json`;

/** The card copy of the DTC descriptions. The firmware falls back to /defaults/dtcs.bin when it is absent. */
export const DTC_FILE = `${SD_DIRS.config}/dtcs.bin`;

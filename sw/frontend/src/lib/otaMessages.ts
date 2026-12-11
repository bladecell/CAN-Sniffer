import { ApiError } from "./api";
import type { OtaTarget } from "./types";

/** Short, user-facing text for each OTA error code (docs/api.md, OTA). OTA_REFUSED and OTA_REJECTED carry the device's own reason. */
const messages: Record<string, string> = {
  OTA_BUSY: "Another update is running.",
  OTA_WRONG_PROJECT: "Built for another project.",
  OTA_WRONG_CHIP: "Built for another chip.",
  OTA_DOWNGRADE: "Older than the installed firmware. Downgrades are refused.",
  OTA_BAD_CRC: "The file is damaged. Its checksum does not match.",
  OTA_INCOMPATIBLE: "Needs newer firmware. Update the firmware first.",
  OTA_FLASH_FAILED: "Writing to flash failed. The running firmware is unchanged.",
  OTA_UNAVAILABLE: "Updates are not available right now.",
  REQUEST_TIMEOUT: "The upload stalled. Try again.",
  TOO_LARGE: "The file is too large for this device.",
  NOT_FOUND: "This build has no web interface slots.",
  UNAUTHORIZED: "Session ended. Log in and try again.",
};

export function otaErrorText(error: unknown, target: OtaTarget): string {
  if (error instanceof ApiError) {
    if (error.code === "OTA_BAD_IMAGE") return target === "www" ? "Not a valid web interface file." : "Not a valid firmware file.";
    if (error.code && messages[error.code]) return messages[error.code];
    return error.message;
  }
  return error instanceof Error ? error.message : "Update failed.";
}

// The DTC description file. The card copy (config/dtcs.bin) wins when it exists; otherwise the firmware uses the built-in copy in flash.
import { formatBytes } from "./recorderView";
import type { SdEntry } from "./sdBrowser";

export const DTC_UPLOAD_MAX = 4 * 1024 * 1024;
const DTC_NAME = "dtcs.bin";

/** Size of the card override in a `config` folder listing, or null when there is none. */
export function dtcOverrideSize(entries: readonly SdEntry[]): number | null {
  const hit = entries.find((e) => !e.dir && e.name === DTC_NAME);
  return hit ? hit.size : null;
}

export function dtcSourceText(overrideSize: number | null): string {
  return overrideSize === null ? "Built in" : `SD override, ${formatBytes(overrideSize)}`;
}

export function checkDtcUpload(size: number): string | null {
  if (size <= 0) return "The file is empty.";
  if (size > DTC_UPLOAD_MAX) return "The file is larger than 4 MiB.";
  return null;
}

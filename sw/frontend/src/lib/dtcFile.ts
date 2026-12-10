// The DTC description file (system.dtc_desc_path, docs/api.md). The firmware tries that path first, then the
// built-in flash copy, so a missing card file falls back to the built-in descriptions.
import type { SdEntry } from "./sdBrowser";

export const DTC_BUILTIN = "/defaults/dtcs.bin";

export const dtcSourceText = (path: string): string => (path === DTC_BUILTIN ? "Built-in" : path);

/** Firmware path of a card-relative file from the SD browser. */
export const dtcPathOf = (rel: string): string => `/sdcard/${rel}`;

/** Mirrors the firmware check: an /sdcard/, /defaults/ or /userdata/ path, no `..`, at most 255 bytes. */
export function checkDtcPath(path: string): string | null {
  if (!["/sdcard/", "/defaults/", "/userdata/"].some((root) => path.startsWith(root))) return "Not a card or flash path.";
  if (path.split("/").includes("..")) return "No .. parts.";
  return new TextEncoder().encode(path).length <= 255 ? null : "Use at most 255 bytes.";
}

export const isBinEntry = (e: SdEntry): boolean => !e.dir && /\.bin$/i.test(e.name);

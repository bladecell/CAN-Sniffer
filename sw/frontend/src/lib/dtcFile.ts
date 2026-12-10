// The DTC description file (system.dtc_desc_path, docs/api.md). The firmware tries that path first, then the
// built-in flash copy, so a missing card file falls back to the built-in descriptions.
import { formatBytes } from "./recorderView";
import type { SdEntry } from "./sdBrowser";
import { DTC_FILE } from "./sdPaths";

export const DTC_UPLOAD_MAX = 4 * 1024 * 1024;
export const DTC_BUILTIN = "/defaults/dtcs.bin";
const CARD = "/sdcard/";
/** The firmware default when the setting was never saved, and where Upload writes. */
export const DTC_CARD_DEFAULT = `${CARD}${DTC_FILE}`;

/** Size of the named file in a folder listing, or null when there is none. */
export function fileSize(entries: readonly SdEntry[], name: string): number | null {
  const hit = entries.find((e) => !e.dir && e.name === name);
  return hit ? hit.size : null;
}

/** `size`: bytes, null when the file is missing, undefined when not read. */
export function dtcSourceText(path: string, size: number | null | undefined): string {
  if (path === DTC_BUILTIN) return "Built-in";
  if (size === null) return `${path} not found, built-in in use`;
  return size === undefined ? path : `${path}, ${formatBytes(size)}`;
}

/** Mirrors the firmware check: an /sdcard/, /defaults/ or /userdata/ path, no `..`, at most 255 bytes. */
export function checkDtcPath(path: string): string | null {
  if (!["/sdcard/", "/defaults/", "/userdata/"].some((root) => path.startsWith(root))) return "Not a card or flash path.";
  if (path.split("/").includes("..")) return "No .. parts.";
  return new TextEncoder().encode(path).length <= 255 ? null : "Use at most 255 bytes.";
}

/** Card-relative path for the SD routes, or null when the path is not on the card. */
export const cardRelative = (path: string): string | null => (path.startsWith(CARD) ? path.slice(CARD.length) : null);

/** Folder the picker opens at: the current card file's folder, else `config`. */
export function dtcBrowseStart(path: string): string[] {
  const rel = cardRelative(path);
  return rel === null ? DTC_FILE.split("/").slice(0, -1) : rel.split("/").slice(0, -1).filter(Boolean);
}

export const isBinEntry = (e: SdEntry): boolean => !e.dir && /\.bin$/i.test(e.name);

export function checkDtcUpload(size: number): string | null {
  if (size <= 0) return "The file is empty.";
  if (size > DTC_UPLOAD_MAX) return "The file is larger than 4 MiB.";
  return null;
}

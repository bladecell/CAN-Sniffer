// The DTC description file (system.dtc_desc_path, docs/api.md). The firmware tries that path first, then the
// built-in flash copy, so a missing card file falls back to the built-in descriptions.
import type { SdEntry } from "./sdBrowser";
import type { DtcDbResponse } from "./types";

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

const isObj = (v: unknown): v is Record<string, unknown> => typeof v === "object" && v !== null;

/** GET /api/v1/dtc/db reply, or null when it does not have the documented shape. */
export function parseDtcDb(v: unknown): DtcDbResponse | null {
  if (!isObj(v) || typeof v.path !== "string" || typeof v.valid !== "boolean" || typeof v.count !== "number") return null;
  if (v.reason !== undefined && typeof v.reason !== "string") return null;
  const s = v.skipped;
  if (s !== undefined && !(isObj(s) && typeof s.path === "string" && typeof s.reason === "string")) return null;
  return v as unknown as DtcDbResponse;
}

export type DtcDbView = { text: string; problem: { label: string; detail: string } | null };

/** The Storage row: source and code count, plus a warning when the configured file is not used or nothing is valid. */
export function dtcDbView(r: DtcDbResponse): DtcDbView {
  const source = dtcSourceText(r.path);
  if (!r.valid) {
    const text = `${source}: ${r.reason ?? "Not a valid file"}`;
    return { text, problem: { label: "No descriptions", detail: `${text}.` } };
  }
  const text = `${source} · ${r.count} ${r.count === 1 ? "code" : "codes"}`;
  const s = r.skipped;
  return { text, problem: s ? { label: "Card file skipped", detail: `${dtcSourceText(s.path)} was skipped: ${s.reason}.` } : null };
}

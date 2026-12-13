// Summary of a recorded trip, from its sidecar (docs/sd-card.md). The sidecar is an SD card file, so every field is checked.
import { SIDECAR_MAX_BYTES } from "./tripPids";

export interface TripMeta {
  /** Null for a 0-100 run: its sidecar has no PID list. */
  pidCount: number | null;
  /** Recording length in ms, or null when the ends are missing or inverted. */
  durationMs: number | null;
  rows: number | null;
  dropped: number | null;
  complete: boolean;
  fw: string;
  vin: string;
}

const count = (v: unknown) => (typeof v === "number" && Number.isInteger(v) && v >= 0 ? v : null);
const label = (v: unknown) => (typeof v === "string" ? v.trim().slice(0, 64) : "");

export function parseTripMeta(source: string): TripMeta | null {
  if (source.length > SIDECAR_MAX_BYTES) return null;
  let doc: unknown;
  try {
    doc = JSON.parse(source);
  } catch {
    return null;
  }
  if (doc === null || typeof doc !== "object") return null;
  const d = doc as Record<string, unknown>;
  if (d.kind === "perf") {
    return { pidCount: null, durationMs: null, rows: count(d.samples), dropped: count(d.dropped_samples), complete: true, fw: label(d.fw), vin: label(d.vin) };
  }
  if (!Array.isArray(d.pids)) return null;
  const start = count(d.start_ms);
  const end = count(d.end_ms);
  return {
    pidCount: d.pids.length,
    durationMs: start !== null && end !== null && end >= start ? end - start : null,
    rows: count(d.rows),
    dropped: count(d.dropped),
    complete: d.complete === true,
    fw: label(d.fw),
    vin: label(d.vin),
  };
}

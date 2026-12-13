import { describe, expect, test as it } from "bun:test";
import { parseTripMeta } from "./tripMeta";

describe("parseTripMeta", () => {
  it("reads a finished sidecar", () => {
    const s = JSON.stringify({ version: 1, file: "trip_000001.csv", fw: "1.2.0", vin: "V1", start_ms: 1000, end_ms: 61000, rows: 90, dropped: 2, complete: true, pids: [{ pid: 12 }, { pid: 13 }] });
    expect(parseTripMeta(s)).toEqual({ pidCount: 2, durationMs: 60000, rows: 90, dropped: 2, complete: true, fw: "1.2.0", vin: "V1" });
  });
  it("tolerates missing and bad fields", () => {
    const m = parseTripMeta('{"pids":[],"start_ms":5,"end_ms":1,"rows":-1,"complete":"yes"}');
    expect(m).toMatchObject({ pidCount: 0, durationMs: null, rows: null, complete: false });
  });
  it("reads a 0-100 run sidecar", () => {
    const s = JSON.stringify({ version: 1, kind: "perf", file: "perf_000001.csv", fw: "1.2.0", result_ms: 3870, samples: 120, dropped_samples: 0 });
    expect(parseTripMeta(s)).toEqual({ pidCount: null, durationMs: null, rows: 120, dropped: 0, complete: true, fw: "1.2.0", vin: "" });
  });
  it("rejects non-sidecars", () => {
    expect(parseTripMeta("nope")).toBeNull();
    expect(parseTripMeta("[]")).toBeNull();
    expect(parseTripMeta('{"a":1}')).toBeNull();
  });
});

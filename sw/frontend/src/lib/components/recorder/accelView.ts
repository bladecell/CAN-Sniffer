import type { AccelReason, AccelStatus } from "../../types";
import type { AccelFrame } from "../../wsFrames";

export const ACCEL_IDLE: AccelStatus = {
  state: "idle",
  reason: null,
  result_ms: null,
  elapsed_ms: 0,
  speed_kmh: null,
  run: 0,
  target_kmh: 100,
  error: null,
};

/** Folds a 0x07 frame into the last known status. A save error keeps any text already known. */
export function mergeAccelFrame(prev: AccelStatus | null, frame: AccelFrame): AccelStatus {
  const base = prev ?? ACCEL_IDLE;
  return {
    ...base,
    state: frame.state,
    reason: frame.reason,
    result_ms: frame.resultMs,
    elapsed_ms: frame.elapsedMs,
    speed_kmh: frame.speedKmh,
    run: frame.run,
    error: frame.saveError ? (base.error ?? "save failed") : null,
  };
}

const ABORT_TEXT: Record<AccelReason, string> = {
  disarmed: "Cancelled",
  bad_data: "Bad speed data",
  stale: "Speed data stopped",
  bus_lost: "CAN bus lost",
  speed_zero: "Speed back to 0",
  timeout: "No 100 km/h within 30 s",
};

const ARM_ERROR: Record<string, string> = {
  ACCEL_ACTIVE: "A run is already armed or still being saved.",
  NO_SPEED: "No speed reading yet; wait for the speed to update",
  MOVING: "The car is moving. Stop it before arming.",
  NO_SD: "Insert an SD card first.",
  NOT_RUNNING: "The device is not ready. Try again.",
  BUSY: "The SD card is busy. Try again.",
  ACCEL_FAILED: "Could not start the timer.",
};

/** The message for a refused arm, by the firmware code (docs/api.md). */
export function accelErrorText(code: string | undefined): string {
  return (code !== undefined && ARM_ERROR[code]) || "Could not arm the timer.";
}

/** Why a run cannot start now, or null when it can. Shared by the Recorder page and the dashboard card. */
export function runBlock(online: boolean, sdPresent: boolean): string | null {
  if (!online) return "Not connected";
  return sdPresent ? null : "No SD card";
}

export interface AccelButton {
  label: string;
  /** True while a run is armed or running: the button cancels it. */
  active: boolean;
  disabled: boolean;
}

/** The one 0-100 button. Start when idle, Run again once a run ended, Cancel while it is armed or running. */
export function accelButton(accel: AccelStatus | null, online: boolean, blocked: string | null, busy: boolean): AccelButton {
  const state = accel?.state ?? "idle";
  const active = state === "armed" || state === "running";
  const label = active ? "Cancel" : state === "idle" ? "Start" : "Run again";
  return { label, active, disabled: busy || (active ? !online : blocked !== null) };
}

export interface AccelStatusLine {
  tone: "ok" | "warn" | "crit" | "muted" | "acc";
  icon?: string;
  text: string;
  rest?: string;
}

/** The status line of the run. An idle timer that cannot start says why. */
export function accelStatus(accel: AccelStatus | null, blocked: string | null): AccelStatusLine {
  switch (accel?.state ?? "idle") {
    case "armed":
      return { tone: "acc", icon: "stopwatch", text: "Waiting", rest: "for the car to move" };
    case "running":
      return { tone: "acc", icon: "gauge", text: "Running" };
    case "done":
      return { tone: "ok", icon: "circle-check", text: "Done", rest: "OBD speed based" };
    case "aborted":
      return { tone: "crit", icon: "circle-xmark", text: "Aborted", rest: accel?.reason ? ABORT_TEXT[accel.reason] : "" };
    default:
      return blocked ? { tone: "warn", icon: "alert-circle", text: "Can't start", rest: blocked } : { tone: "muted", text: "Ready" };
  }
}

/** The live speed (whole km/h) and the time: elapsed while running, the result once done. */
export function accelReadout(accel: AccelStatus | null): { speed: number; ms: number } {
  const state = accel?.state ?? "idle";
  if (state === "done") return { speed: accel?.target_kmh ?? 100, ms: accel?.result_ms ?? 0 };
  const speed = accel?.speed_kmh;
  return { speed: speed === null || speed === undefined || !Number.isFinite(speed) ? 0 : Math.floor(speed), ms: accel?.elapsed_ms ?? 0 };
}

/** Fill of each of the ten 10 km/h segments, 0 to 1. */
export function barFill(kmh: number): number[] {
  const speed = Number.isFinite(kmh) ? kmh : 0;
  return Array.from({ length: 10 }, (_, i) => Math.min(1, Math.max(0, speed / 10 - i)));
}

export function formatSeconds(ms: number): string {
  return `${(ms / 1000).toFixed(2)} s`;
}

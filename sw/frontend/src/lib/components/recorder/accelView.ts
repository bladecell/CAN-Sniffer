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
  speed_zero: "Car stopped before 100 km/h",
  timeout: "No 100 km/h within 30 s",
};

const ARM_ERROR: Record<string, string> = {
  ACCEL_ACTIVE: "A run is already armed or still being saved.",
  NO_SPEED: "No speed reading. Turn Auto poll on first.",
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

export function formatSeconds(ms: number): string {
  return `${(ms / 1000).toFixed(2)} s`;
}

export function formatSpeed(kmh: number | null): string {
  return kmh === null ? "No speed" : `${kmh.toFixed(1)} km/h`;
}

export interface AccelView {
  headline: string;
  details: string[];
  /** Status icon, when the state needs one. */
  icon?: string;
  tone: "ok" | "warn" | "crit" | "muted";
  button: "arm" | "cancel";
  buttonLabel: string;
  buttonDisabled: boolean;
}

/** What the 0-100 card shows and what its one button does. Offline, the button is disabled. */
export function accelView(accel: AccelStatus | null, online: boolean): AccelView {
  const state = accel?.state ?? "idle";
  const active = state === "armed" || state === "running";
  const button = active ? "cancel" : "arm";
  const buttonLabel = active ? "Cancel" : state === "idle" ? "Arm" : "Arm again";
  const buttonDisabled = !online;
  switch (state) {
    case "armed":
      return { headline: "Waiting for the car to move", details: [], tone: "muted", button, buttonLabel, buttonDisabled };
    case "running":
      return {
        headline: "Running",
        details: [formatSpeed(accel?.speed_kmh ?? null), formatSeconds(accel?.elapsed_ms ?? 0)],
        icon: "circle-solid",
        tone: "crit",
        button,
        buttonLabel,
        buttonDisabled,
      };
    case "done":
      return {
        headline: formatSeconds(accel?.result_ms ?? 0),
        details: ["OBD speed based"],
        icon: "circle-check",
        tone: "ok",
        button,
        buttonLabel,
        buttonDisabled,
      };
    case "aborted":
      return {
        headline: "Aborted",
        details: accel?.reason ? [ABORT_TEXT[accel.reason]] : [],
        icon: "alert-circle",
        tone: "warn",
        button,
        buttonLabel,
        buttonDisabled,
      };
    default:
      return { headline: "Ready", details: [], tone: "muted", button, buttonLabel, buttonDisabled };
  }
}

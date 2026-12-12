import { describe, expect, test } from "bun:test";
import { ACCEL_IDLE, accelErrorText, accelView, formatSeconds, formatSpeed, mergeAccelFrame } from "./accelView";
import type { AccelFrame } from "../../wsFrames";
import type { AccelStatus } from "../../types";

const status = (over: Partial<AccelStatus>): AccelStatus => ({ ...ACCEL_IDLE, ...over });

describe("mergeAccelFrame", () => {
  const frame: AccelFrame = { kind: "accel", state: "running", reason: null, resultMs: null, elapsedMs: 1500, speedKmh: 30, run: 0, saveError: false };

  test("takes the frame fields over the previous status", () => {
    expect(mergeAccelFrame(status({ state: "armed", run: 4 }), frame)).toEqual({
      ...ACCEL_IDLE,
      state: "running",
      reason: null,
      result_ms: null,
      elapsed_ms: 1500,
      speed_kmh: 30,
      run: 0,
      error: null,
    });
  });
  test("starts from idle when there is no status yet", () => {
    expect(mergeAccelFrame(null, { ...frame, state: "armed" }).state).toBe("armed");
  });
  test("a save error keeps the previous error text, or marks one", () => {
    const done = { ...frame, state: "done" as const, resultMs: 8420, saveError: true };
    expect(mergeAccelFrame(status({ error: "ESP_ERR_NO_MEM" }), done).error).toBe("ESP_ERR_NO_MEM");
    expect(mergeAccelFrame(null, done).error).toBe("save failed");
  });
  test("no save error clears the error", () => {
    expect(mergeAccelFrame(status({ error: "ESP_ERR_NO_MEM" }), frame).error).toBeNull();
  });
});

describe("accelView", () => {
  test("idle and online offers Arm", () => {
    expect(accelView(null, true)).toMatchObject({ headline: "Ready", details: [], button: "arm", buttonLabel: "Arm", buttonDisabled: false });
  });
  test("offline disables Arm", () => {
    expect(accelView(null, false)).toMatchObject({ button: "arm", buttonDisabled: true });
  });
  test("armed waits for the car and offers Cancel", () => {
    expect(accelView(status({ state: "armed" }), true)).toMatchObject({ headline: "Waiting for the car to move", button: "cancel", buttonLabel: "Cancel", buttonDisabled: false });
  });
  test("running shows live speed and elapsed time", () => {
    expect(accelView(status({ state: "running", speed_kmh: 42.1, elapsed_ms: 3200 }), true)).toMatchObject({
      headline: "Running",
      details: ["42.1 km/h", "3.20 s"],
      button: "cancel",
    });
  });
  test("done shows the result labelled OBD speed based and offers Arm again", () => {
    expect(accelView(status({ state: "done", result_ms: 8420, run: 3 }), true)).toMatchObject({
      headline: "8.42 s",
      details: ["OBD speed based"],
      button: "arm",
      buttonLabel: "Arm again",
    });
  });
  test("aborted shows the reason in short text", () => {
    expect(accelView(status({ state: "aborted", reason: "timeout" }), true)).toMatchObject({ headline: "Aborted", details: ["No 100 km/h within 30 s"] });
    expect(accelView(status({ state: "aborted", reason: "disarmed" }), true)).toMatchObject({ details: ["Cancelled"] });
  });
  test("Cancel is disabled offline", () => {
    expect(accelView(status({ state: "running" }), false)).toMatchObject({ button: "cancel", buttonDisabled: true });
  });
});

describe("accelErrorText", () => {
  test("maps each arm refusal to a short message", () => {
    expect(accelErrorText("NO_SPEED")).toBe("No speed reading. Turn Auto poll on first.");
    expect(accelErrorText("MOVING")).toBe("The car is moving. Stop it before arming.");
    expect(accelErrorText("NO_SD")).toBe("Insert an SD card first.");
    expect(accelErrorText("ACCEL_ACTIVE")).toBe("A run is already armed or still being saved.");
  });
  test("unknown or missing code gets the generic message", () => {
    expect(accelErrorText("SOMETHING_NEW")).toBe("Could not arm the timer.");
    expect(accelErrorText(undefined)).toBe("Could not arm the timer.");
  });
});

describe("formatting", () => {
  test("seconds with two decimals", () => {
    expect(formatSeconds(8420)).toBe("8.42 s");
    expect(formatSeconds(0)).toBe("0.00 s");
  });
  test("speed with one decimal, unknown when null", () => {
    expect(formatSpeed(42.14)).toBe("42.1 km/h");
    expect(formatSpeed(null)).toBe("No speed");
  });
});

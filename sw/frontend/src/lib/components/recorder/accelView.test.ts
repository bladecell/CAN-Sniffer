import { describe, expect, test } from "bun:test";
import { ACCEL_IDLE, accelButton, accelErrorText, accelReadout, accelStatus, barFill, formatSeconds, mergeAccelFrame, runBlock } from "./accelView";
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

describe("runBlock", () => {
  test("offline is the reason, then a missing card", () => {
    expect(runBlock(false, true)).toBe("Not connected");
    expect(runBlock(true, false)).toBe("No SD card");
    expect(runBlock(true, true)).toBeNull();
  });
});

describe("accelButton", () => {
  test("idle offers Start, Run again after a finished run", () => {
    expect(accelButton(null, true, null, false)).toEqual({ label: "Start", active: false, disabled: false });
    expect(accelButton(status({ state: "done" }), true, null, false)).toMatchObject({ label: "Run again", active: false });
    expect(accelButton(status({ state: "aborted", reason: "timeout" }), true, null, false)).toMatchObject({ label: "Run again" });
  });
  test("idle is disabled when the run cannot start", () => {
    expect(accelButton(null, true, "No SD card", false).disabled).toBe(true);
  });
  test("armed and running offer Cancel, enabled even when a start would be blocked", () => {
    expect(accelButton(status({ state: "armed" }), true, "No SD card", false)).toEqual({ label: "Cancel", active: true, disabled: false });
    expect(accelButton(status({ state: "running" }), true, null, false)).toMatchObject({ label: "Cancel", active: true });
  });
  test("Cancel is disabled offline", () => {
    expect(accelButton(status({ state: "running" }), false, "Not connected", false).disabled).toBe(true);
  });
  test("busy disables the button", () => {
    expect(accelButton(null, true, null, true).disabled).toBe(true);
  });
});

describe("accelStatus", () => {
  test("idle is Ready, or Can't start with the reason", () => {
    expect(accelStatus(null, null)).toMatchObject({ tone: "muted", text: "Ready" });
    expect(accelStatus(null, "No SD card")).toEqual({ tone: "warn", icon: "alert-circle", text: "Can't start", rest: "No SD card" });
  });
  test("armed waits for the car to move", () => {
    expect(accelStatus(status({ state: "armed" }), null)).toMatchObject({ text: "Waiting", rest: "for the car to move" });
  });
  test("running shows Running in accent", () => {
    expect(accelStatus(status({ state: "running" }), null)).toMatchObject({ tone: "acc", text: "Running" });
  });
  test("done is Done, OBD speed based, in ok", () => {
    expect(accelStatus(status({ state: "done", result_ms: 8420 }), null)).toMatchObject({ tone: "ok", text: "Done", rest: "OBD speed based" });
  });
  test("aborted shows the reason in short text, in critical", () => {
    expect(accelStatus(status({ state: "aborted", reason: "timeout" }), null)).toMatchObject({ tone: "crit", text: "Aborted", rest: "No 100 km/h within 30 s" });
    expect(accelStatus(status({ state: "aborted", reason: "speed_zero" }), null)).toMatchObject({ rest: "Speed back to 0" });
    expect(accelStatus(status({ state: "aborted", reason: "disarmed" }), null)).toMatchObject({ rest: "Cancelled" });
  });
});

describe("accelReadout", () => {
  test("running shows live speed and elapsed time", () => {
    expect(accelReadout(status({ state: "running", speed_kmh: 42.4, elapsed_ms: 3200 }))).toEqual({ speed: 42, ms: 3200 });
  });
  test("done shows 100 km/h and the result time", () => {
    expect(accelReadout(status({ state: "done", result_ms: 8420, elapsed_ms: 8420 }))).toEqual({ speed: 100, ms: 8420 });
  });
  test("idle reads zero", () => {
    expect(accelReadout(null)).toEqual({ speed: 0, ms: 0 });
  });
});

describe("barFill", () => {
  test("ten segments, each 10 km/h, filled to the speed", () => {
    expect(barFill(0)).toEqual(Array(10).fill(0));
    expect(barFill(25)).toEqual([1, 1, 0.5, 0, 0, 0, 0, 0, 0, 0]);
    expect(barFill(100)).toEqual(Array(10).fill(1));
  });
  test("clamps and treats a missing speed as zero", () => {
    expect(barFill(150)).toEqual(Array(10).fill(1));
    expect(barFill(-5)).toEqual(Array(10).fill(0));
    expect(barFill(Number.NaN)).toEqual(Array(10).fill(0));
  });
});

describe("accelErrorText", () => {
  test("maps each arm refusal to a short message", () => {
    expect(accelErrorText("NO_SPEED")).toBe("No speed reading yet; wait for the speed to update");
    expect(accelErrorText("MOVING")).toBe("The car is moving. Stop it before arming.");
    expect(accelErrorText("NO_SD")).toBe("Insert an SD card first.");
    expect(accelErrorText("ACCEL_ACTIVE")).toBe("A run is already armed or still being saved.");
  });
  test("unknown or missing code gets the generic message", () => {
    expect(accelErrorText("SOMETHING_NEW")).toBe("Could not arm the timer.");
    expect(accelErrorText(undefined)).toBe("Could not arm the timer.");
  });
});

describe("formatSeconds", () => {
  test("seconds with two decimals", () => {
    expect(formatSeconds(8420)).toBe("8.42 s");
    expect(formatSeconds(0)).toBe("0.00 s");
  });
});

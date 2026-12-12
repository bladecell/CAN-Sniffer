import { describe, expect, test } from "bun:test";
import { parseWsFrame } from "./wsFrames";

function pidFrame(len = 20) {
  const b = new Uint8Array(len);
  const v = new DataView(b.buffer);
  b[0] = 0x02;
  b[1] = 18;
  if (len >= 20) {
    v.setUint32(2, 0x0c, true);
    v.setFloat32(6, 1500.5, true);
    v.setUint32(10, 1234, true);
    v.setUint32(14, 256, true);
    b[18] = 1;
    b[19] = 1;
  }
  return b.buffer;
}

function statusFrame(len = 12) {
  const b = new Uint8Array(len);
  const v = new DataView(b.buffer);
  b[0] = 0x03;
  b[1] = 10;
  if (len >= 12) {
    b[2] = 3;
    v.setFloat32(3, 0.5, true);
    v.setFloat32(7, 12.5, true);
    b[11] = 1;
  }
  return b.buffer;
}

describe("parseWsFrame", () => {
  test("empty frame returns null instead of throwing", () => {
    expect(parseWsFrame(new ArrayBuffer(0))).toBeNull();
  });
  test("non-binary data returns null", () => {
    expect(parseWsFrame("hello")).toBeNull();
    expect(parseWsFrame(null)).toBeNull();
  });
  test("parses a 20 byte PID packet", () => {
    expect(parseWsFrame(pidFrame())).toEqual({
      kind: "pid", pid: 0x0c, value: 1500.5, lastUpdated: 1234, rate: 256, isSupported: true, isValid: true,
    });
  });
  test("rejects PID packets that are short or long", () => {
    expect(parseWsFrame(pidFrame(19))).toBeNull();
    expect(parseWsFrame(pidFrame(21))).toBeNull();
    expect(parseWsFrame(pidFrame(2))).toBeNull();
  });
  test("rejects a PID packet whose length byte disagrees", () => {
    const b = new Uint8Array(pidFrame());
    b[1] = 17;
    expect(parseWsFrame(b.buffer)).toBeNull();
  });
  test("parses a 12 byte CAN status packet", () => {
    expect(parseWsFrame(statusFrame())).toEqual({
      kind: "canStatus", state: 3, utilization: 0.5, batteryVoltage: 12.5, busConnected: true,
    });
  });
  test("rejects CAN status packets of the wrong size", () => {
    expect(parseWsFrame(statusFrame(11))).toBeNull();
    expect(parseWsFrame(statusFrame(13))).toBeNull();
    expect(parseWsFrame(statusFrame(1))).toBeNull();
  });
  test("pong is one byte", () => {
    expect(parseWsFrame(new Uint8Array([0xa3]).buffer)).toEqual({ kind: "pong" });
    expect(parseWsFrame(new Uint8Array([0xa3, 0]).buffer)).toBeNull();
  });
  test("unknown type returns null", () => {
    expect(parseWsFrame(new Uint8Array([0x55, 1, 2]).buffer)).toBeNull();
  });
});

function accelFrame(overrides: Partial<{ state: number; reason: number; result: number; elapsed: number; speed: number; run: number; save: number; len: number; total: number }> = {}) {
  const o = { state: 2, reason: 0, result: 0xffffffff, elapsed: 3200, speed: 421, run: 7, save: 0, len: 17, total: 19, ...overrides };
  const b = new Uint8Array(o.total);
  const v = new DataView(b.buffer);
  b[0] = 0x07;
  b[1] = o.len;
  b[2] = o.state;
  b[3] = o.reason;
  v.setUint32(4, o.result, true);
  v.setUint32(8, o.elapsed, true);
  v.setUint16(12, o.speed, true);
  v.setUint32(14, o.run, true);
  b[18] = o.save;
  return b.buffer;
}

describe("accel (0-100) frame", () => {
  test("running frame with speed and no result", () => {
    expect(parseWsFrame(accelFrame())).toEqual({ kind: "accel", state: "running", reason: null, resultMs: null, elapsedMs: 3200, speedKmh: 42.1, run: 7, saveError: false });
  });
  test("done frame carries the result and a save error flag", () => {
    expect(parseWsFrame(accelFrame({ state: 3, result: 8420, save: 1 }))).toEqual({ kind: "accel", state: "done", reason: null, resultMs: 8420, elapsedMs: 3200, speedKmh: 42.1, run: 7, saveError: true });
  });
  test("aborted frame maps the reason and unknown speed", () => {
    expect(parseWsFrame(accelFrame({ state: 4, reason: 6, speed: 0xffff }))).toMatchObject({ state: "aborted", reason: "timeout", speedKmh: null });
  });
  test("every reason index maps, 0 is no reason", () => {
    const reasons = [null, "disarmed", "bad_data", "stale", "bus_lost", "speed_zero", "timeout"];
    reasons.forEach((reason, i) => expect(parseWsFrame(accelFrame({ state: 4, reason: i }))).toMatchObject({ reason }));
  });
  test("rejects wrong size, wrong length byte, unknown state or reason, and a flag above 1", () => {
    expect(parseWsFrame(accelFrame({ total: 18 }))).toBeNull();
    expect(parseWsFrame(accelFrame({ len: 16 }))).toBeNull();
    expect(parseWsFrame(accelFrame({ state: 5 }))).toBeNull();
    expect(parseWsFrame(accelFrame({ reason: 7 }))).toBeNull();
    expect(parseWsFrame(accelFrame({ save: 2 }))).toBeNull();
  });
});

describe("recorder state frame", () => {
  test("parses the fixed 16 byte 0x04 frame and rejects other sizes", () => {
    const bytes = new Uint8Array([0x04, 14, 1, 0x04, 0x03, 0x02, 0x01, 0x0d, 0x0c, 0x0b, 0x0a, 0x44, 0x33, 0x22, 0x11, 1]);
    expect(parseWsFrame(bytes.buffer)).toEqual({ kind: "recorder", state: "recording", trip: 0x01020304, rows: 0x0a0b0c0d, dropped: 0x11223344, hasError: true });
    expect(parseWsFrame(bytes.slice(0, 15).buffer)).toBeNull();
    const badState = bytes.slice(); badState[2] = 9;
    expect(parseWsFrame(badState.buffer)).toBeNull();
    const badLen = bytes.slice(); badLen[1] = 13;
    expect(parseWsFrame(badLen.buffer)).toBeNull();
  });
});

describe("sleep notice frame", () => {
  test("parses the 3 byte 0x05 frame and rejects other sizes, lengths and reasons", () => {
    const bytes = new Uint8Array([0x05, 1, 1]);
    expect(parseWsFrame(bytes.buffer)).toEqual({ kind: "sleep" });
    expect(parseWsFrame(bytes.slice(0, 2).buffer)).toBeNull();
    expect(parseWsFrame(new Uint8Array([0x05, 2, 1]).buffer)).toBeNull();
    expect(parseWsFrame(new Uint8Array([0x05, 1, 9]).buffer)).toBeNull();
  });
});

describe("SD card state frame", () => {
  test("parses the 5 byte 0x06 frame", () => {
    expect(parseWsFrame(new Uint8Array([0x06, 3, 1, 0, 0]).buffer)).toEqual({ kind: "sdCard", mounted: true, unavailable: false, reason: "mounted" });
    expect(parseWsFrame(new Uint8Array([0x06, 3, 0, 0, 1]).buffer)).toEqual({ kind: "sdCard", mounted: false, unavailable: false, reason: "removed" });
    expect(parseWsFrame(new Uint8Array([0x06, 3, 0, 1, 2]).buffer)).toEqual({ kind: "sdCard", mounted: false, unavailable: true, reason: "io-timeouts" });
    expect(parseWsFrame(new Uint8Array([0x06, 3, 0, 0, 3]).buffer)).toEqual({ kind: "sdCard", mounted: false, unavailable: false, reason: "unmounted" });
  });
  test("rejects 0x06 frames of the wrong size, length or values", () => {
    expect(parseWsFrame(new Uint8Array([0x06, 3, 1, 0]).buffer)).toBeNull();
    expect(parseWsFrame(new Uint8Array([0x06, 3, 1, 0, 0, 0]).buffer)).toBeNull();
    expect(parseWsFrame(new Uint8Array([0x06, 2, 1, 0, 0]).buffer)).toBeNull();
    expect(parseWsFrame(new Uint8Array([0x06, 3, 2, 0, 0]).buffer)).toBeNull();
    expect(parseWsFrame(new Uint8Array([0x06, 3, 0, 2, 2]).buffer)).toBeNull();
    expect(parseWsFrame(new Uint8Array([0x06, 3, 0, 0, 4]).buffer)).toBeNull();
  });
});

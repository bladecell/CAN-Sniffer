import { describe, expect, test } from "bun:test";
import { idSub, isEcuId } from "./canIds";

describe("ecu ids in the id list", () => {
  test("isEcuId is true only for response-pattern ids", () => {
    expect(isEcuId(0x7e8, false)).toBe(true);
    expect(isEcuId(0x18daf110, true)).toBe(true);
    expect(isEcuId(0x7df, false)).toBe(false);
    expect(isEcuId(0x7e0, false)).toBe(false);
    expect(isEcuId(0x7e8, true)).toBe(false);
  });

  test("an ECU id shows its request id as the sub line", () => {
    expect(idSub(0x7e8, false, "")).toBe("request 7E0");
    expect(idSub(0x18daf110, true, "")).toBe("request 18DA10F1");
  });

  test("other ids show the name, else standard or extended", () => {
    expect(idSub(0x3e8, false, "RPM")).toBe("RPM");
    expect(idSub(0x3e8, false, "")).toBe("standard");
    expect(idSub(0x1234, true, "")).toBe("extended");
  });
});

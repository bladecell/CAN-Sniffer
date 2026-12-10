import { describe, expect, test } from "bun:test";
import { displayId, idMatches, idSub, isEcuId } from "./canIds";

describe("ecu ids in the id list", () => {
  test("isEcuId is true only for response-pattern ids", () => {
    expect(isEcuId(0x7e8, false)).toBe(true);
    expect(isEcuId(0x18daf110, true)).toBe(true);
    expect(isEcuId(0x7df, false)).toBe(false);
    expect(isEcuId(0x7e0, false)).toBe(false);
    expect(isEcuId(0x7e8, true)).toBe(false);
  });

  test("an ECU id shows its request id as the sub line", () => {
    expect(idSub(0x7e8, false, "")).toBe("request 0x7E0");
    expect(idSub(0x18daf110, true, "")).toBe("request 0x18DA10F1");
  });

  test("other ids show the name, else standard or extended", () => {
    expect(idSub(0x3e8, false, "RPM")).toBe("RPM");
    expect(idSub(0x3e8, false, "")).toBe("standard");
    expect(idSub(0x1234, true, "")).toBe("extended");
  });
});

describe("ids as shown in the list", () => {
  test("displayId adds the 0x prefix", () => {
    expect(displayId(0x7e8, false)).toBe("0x7E8");
    expect(displayId(0x18daf110, true)).toBe("0x18DAF110");
    expect(displayId(0x12, false)).toBe("0x012");
  });

  test("the filter matches with or without 0x, any case and spaces", () => {
    expect(idMatches(0x7e8, false, "7E8")).toBe(true);
    expect(idMatches(0x7e8, false, "0x7e8")).toBe(true);
    expect(idMatches(0x7e8, false, " 0X 7E ")).toBe(true);
    expect(idMatches(0x7e8, false, "7E9")).toBe(false);
    expect(idMatches(0x7e8, false, "")).toBe(true);
  });
});

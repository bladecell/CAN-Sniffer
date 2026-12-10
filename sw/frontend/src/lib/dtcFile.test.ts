import { describe, expect, test } from "bun:test";
import { DTC_BUILTIN, checkDtcPath, dtcPathOf, dtcSourceText, isBinEntry } from "./dtcFile";
import type { SdEntry } from "./sdBrowser";

const file = (name: string, size: number): SdEntry => ({ name, dir: false, size });

describe("DTC description file", () => {
  test("built-in is the flash copy", () => {
    expect(DTC_BUILTIN).toBe("/defaults/dtcs.bin");
  });

  test("the source line is Built-in or the path", () => {
    expect(dtcSourceText(DTC_BUILTIN)).toBe("Built-in");
    expect(dtcSourceText("/sdcard/config/dtcs.bin")).toBe("/sdcard/config/dtcs.bin");
  });

  test("a card file maps to its /sdcard path", () => {
    expect(dtcPathOf("config/dtcs.bin")).toBe("/sdcard/config/dtcs.bin");
    expect(dtcPathOf("a.bin")).toBe("/sdcard/a.bin");
  });

  test("paths follow the firmware rules", () => {
    expect(checkDtcPath("/sdcard/config/dtcs.bin")).toBeNull();
    expect(checkDtcPath("/defaults/dtcs.bin")).toBeNull();
    expect(checkDtcPath("/userdata/a.bin")).toBeNull();
    expect(checkDtcPath("/tmp/a.bin")).not.toBeNull();
    expect(checkDtcPath("sdcard/a.bin")).not.toBeNull();
    expect(checkDtcPath("/sdcard/../defaults/a.bin")).not.toBeNull();
    expect(checkDtcPath("/sdcard/" + "a".repeat(248))).not.toBeNull();
    expect(checkDtcPath("/sdcard/" + "a".repeat(247))).toBeNull();
  });

  test("only .bin files can be the DTC file", () => {
    expect(isBinEntry(file("dtcs.bin", 1))).toBe(true);
    expect(isBinEntry(file("VAG.BIN", 1))).toBe(true);
    expect(isBinEntry(file("pid.json", 1))).toBe(false);
    expect(isBinEntry(file("dtcs.bin.tmp", 1))).toBe(false);
    expect(isBinEntry({ name: "x.bin", dir: true, size: 0 })).toBe(false);
  });
});

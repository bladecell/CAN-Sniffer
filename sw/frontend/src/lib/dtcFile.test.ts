import { describe, expect, test } from "bun:test";
import { DTC_BUILTIN, checkDtcPath, dtcDbView, dtcPathOf, dtcSourceText, isBinEntry, parseDtcDb } from "./dtcFile";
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

  test("the file check reply is parsed or refused", () => {
    expect(parseDtcDb({ status: "success", path: DTC_BUILTIN, valid: true, format: "v1", count: 3071 })?.count).toBe(3071);
    expect(parseDtcDb({ path: DTC_BUILTIN, valid: true, count: "3" })).toBeNull();
    expect(parseDtcDb(null)).toBeNull();
    const s = parseDtcDb({ path: DTC_BUILTIN, valid: true, format: "v1", count: 1, skipped: { path: "/sdcard/a.bin", reason: "Bad" } });
    expect(s?.skipped).toEqual({ path: "/sdcard/a.bin", reason: "Bad" });
    expect(parseDtcDb({ path: DTC_BUILTIN, valid: true, count: 1, skipped: { path: 1 } })).toBeNull();
  });

  test("the row shows the source and count, and a problem with its reason", () => {
    expect(dtcDbView({ status: "success", path: DTC_BUILTIN, valid: true, format: "v1", count: 3071 })).toEqual({ text: "Built-in · 3071 codes", problem: null });
    expect(dtcDbView({ status: "success", path: "/sdcard/x.bin", valid: true, format: "v1", count: 1 })).toEqual({ text: "/sdcard/x.bin · 1 code", problem: null });
    expect(
      dtcDbView({ status: "success", path: DTC_BUILTIN, valid: true, format: "v1", count: 3071, skipped: { path: "/sdcard/x.bin", reason: "No records" } }),
    ).toEqual({ text: "Built-in · 3071 codes", problem: { label: "Card file skipped", detail: "/sdcard/x.bin was skipped: No records." } });
    expect(dtcDbView({ status: "success", path: DTC_BUILTIN, valid: false, format: "unknown", count: 0, reason: "File not found" })).toEqual({
      text: "Built-in: File not found",
      problem: { label: "No descriptions", detail: "Built-in: File not found." },
    });
  });
});

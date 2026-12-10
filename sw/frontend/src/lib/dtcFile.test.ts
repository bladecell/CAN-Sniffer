import { describe, expect, test } from "bun:test";
import { DTC_BUILTIN, DTC_CARD_DEFAULT, DTC_UPLOAD_MAX, cardRelative, checkDtcPath, checkDtcUpload, dtcBrowseStart, dtcSourceText, fileSize, isBinEntry } from "./dtcFile";
import type { SdEntry } from "./sdBrowser";

const file = (name: string, size: number): SdEntry => ({ name, dir: false, size });

describe("DTC description file", () => {
  test("built-in is the flash copy and the card default is config/dtcs.bin", () => {
    expect(DTC_BUILTIN).toBe("/defaults/dtcs.bin");
    expect(DTC_CARD_DEFAULT).toBe("/sdcard/config/dtcs.bin");
  });

  test("a listing gives the size of the named file, not a folder", () => {
    expect(fileSize([file("dtcs.bin", 412_000), file("pid.json", 9)], "dtcs.bin")).toBe(412_000);
    expect(fileSize([{ name: "dtcs.bin", dir: true, size: 0 }], "dtcs.bin")).toBeNull();
    expect(fileSize([file("dtcs.bin.tmp", 5)], "dtcs.bin")).toBeNull();
    expect(fileSize([], "dtcs.bin")).toBeNull();
  });

  test("the source line names the built-in copy, or the path with its size", () => {
    expect(dtcSourceText(DTC_BUILTIN, undefined)).toBe("Built-in");
    expect(dtcSourceText(DTC_CARD_DEFAULT, 412_000)).toBe("/sdcard/config/dtcs.bin, 412 kB");
    expect(dtcSourceText("/userdata/d.bin", undefined)).toBe("/userdata/d.bin");
    expect(dtcSourceText(DTC_CARD_DEFAULT, null)).toBe("/sdcard/config/dtcs.bin not found, built-in in use");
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

  test("card paths map to and from the browser's card-relative paths", () => {
    expect(cardRelative("/sdcard/config/dtcs.bin")).toBe("config/dtcs.bin");
    expect(cardRelative(DTC_BUILTIN)).toBeNull();
    expect(dtcBrowseStart("/sdcard/vag/codes/a.bin")).toEqual(["vag", "codes"]);
    expect(dtcBrowseStart("/sdcard/a.bin")).toEqual([]);
    expect(dtcBrowseStart(DTC_BUILTIN)).toEqual(["config"]);
  });

  test("the picker offers only .bin files", () => {
    expect(isBinEntry(file("dtcs.bin", 1))).toBe(true);
    expect(isBinEntry(file("VAG.BIN", 1))).toBe(true);
    expect(isBinEntry(file("pid.json", 1))).toBe(false);
    expect(isBinEntry(file("dtcs.bin.tmp", 1))).toBe(false);
    expect(isBinEntry({ name: "x.bin", dir: true, size: 0 })).toBe(false);
  });

  test("uploads are refused when empty or over 4 MiB", () => {
    expect(DTC_UPLOAD_MAX).toBe(4 * 1024 * 1024);
    expect(checkDtcUpload(0)).not.toBeNull();
    expect(checkDtcUpload(400_000)).toBeNull();
    expect(checkDtcUpload(DTC_UPLOAD_MAX)).toBeNull();
    expect(checkDtcUpload(DTC_UPLOAD_MAX + 1)).not.toBeNull();
  });
});

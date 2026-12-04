import { describe, expect, test } from "bun:test";
import { DTC_UPLOAD_MAX, checkDtcUpload, dtcOverrideSize, dtcSourceText } from "./dtcFile";
import type { SdEntry } from "./sdBrowser";

const file = (name: string, size: number): SdEntry => ({ name, dir: false, size });

describe("DTC description file", () => {
  test("the card override is the file named dtcs.bin, not a folder", () => {
    expect(dtcOverrideSize([file("dtcs.bin", 412_000), file("pid.json", 9)])).toBe(412_000);
    expect(dtcOverrideSize([{ name: "dtcs.bin", dir: true, size: 0 }])).toBeNull();
    expect(dtcOverrideSize([file("dtcs.bin.tmp", 5)])).toBeNull();
    expect(dtcOverrideSize([])).toBeNull();
  });

  test("the source line names the built-in copy or the card override with its size", () => {
    expect(dtcSourceText(null)).toBe("Built in");
    expect(dtcSourceText(412_000)).toBe("SD override, 412 kB");
  });

  test("uploads are refused when empty or over 4 MiB", () => {
    expect(DTC_UPLOAD_MAX).toBe(4 * 1024 * 1024);
    expect(checkDtcUpload(0)).not.toBeNull();
    expect(checkDtcUpload(400_000)).toBeNull();
    expect(checkDtcUpload(DTC_UPLOAD_MAX)).toBeNull();
    expect(checkDtcUpload(DTC_UPLOAD_MAX + 1)).not.toBeNull();
  });
});

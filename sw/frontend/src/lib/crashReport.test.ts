import { describe, expect, test } from "bun:test";
import { CRASH_REPORT_EMAIL, buildReport, crashMailto, markDumpSeen, reportFileName, seenDumpId } from "./crashReport";
import type { CoredumpSummary } from "./types";

const summary: CoredumpSummary = {
  present: true,
  id: "a1b2c3d4",
  size: 4,
  valid: true,
  panic_reason: "LoadProhibited",
  task: "obd2_poll",
  pc: "0x4008abcd",
  elf_sha256: "0123456789",
  app_version: "1.2.4",
  app_elf_sha256: "0123456789",
  restart_reason: "Panic reset",
};

describe("crash report file", () => {
  test("holds the reason, firmware, ELF SHA and the dump bytes", () => {
    const report = JSON.parse(buildReport(summary, new Uint8Array([0, 1, 254, 255]), new Date(0)));
    expect(report.app_version).toBe("1.2.4");
    expect(report.crash).toMatchObject({ panic_reason: "LoadProhibited", task: "obd2_poll", elf_sha256: "0123456789" });
    expect(report.core_dump.bytes).toBe(4);
    expect(Array.from(Buffer.from(report.core_dump.data, "base64"))).toEqual([0, 1, 254, 255]);
  });

  test("encodes a dump larger than one chunk", () => {
    const dump = new Uint8Array(0x8000 * 2 + 3).map((_, i) => i & 0xff);
    const report = JSON.parse(buildReport(summary, dump, new Date(0)));
    expect(Buffer.from(report.core_dump.data, "base64").equals(Buffer.from(dump))).toBe(true);
  });

  test("file name keeps only the hex id", () => {
    expect(reportFileName(summary)).toBe("can-sniffer-crash-a1b2c3d4.json");
    expect(reportFileName({ ...summary, id: "../x" })).toBe("can-sniffer-crash-.json");
  });
});

describe("crash mail", () => {
  test("prefills subject and body, names the file to attach", () => {
    const url = new URL(crashMailto(summary, "f.json", "owner@example.com"));
    expect(url.protocol).toBe("mailto:");
    expect(decodeURIComponent(url.pathname)).toBe("owner@example.com");
    expect(url.searchParams.get("subject")).toBe("CAN Sniffer crash report 1.2.4 a1b2c3d4");
    expect(url.searchParams.get("body")).toContain("Reason: LoadProhibited");
    expect(url.searchParams.get("body")).toContain("Attach f.json");
  });

  test("addresses the owner by default", () => {
    expect(decodeURIComponent(new URL(crashMailto(summary, "f.json")).pathname)).toBe(CRASH_REPORT_EMAIL);
    expect(CRASH_REPORT_EMAIL).toContain("@");
  });

  test("falls back to the restart reason when the dump has none", () => {
    const url = new URL(crashMailto({ ...summary, panic_reason: "" }, "f.json", ""));
    expect(url.searchParams.get("body")).toContain("Reason: Panic reset");
  });
});

describe("seen dump", () => {
  test("remembers the id", () => {
    const map = new Map<string, string>();
    const storage = { getItem: (k: string) => map.get(k) ?? null, setItem: (k: string, v: string) => void map.set(k, v) };
    expect(seenDumpId(storage)).toBeNull();
    markDumpSeen(storage, "a1b2c3d4");
    expect(seenDumpId(storage)).toBe("a1b2c3d4");
  });

  test("survives storage that throws", () => {
    const storage = {
      getItem: () => { throw new Error("denied"); },
      setItem: () => { throw new Error("denied"); },
    };
    expect(seenDumpId(storage)).toBeNull();
    expect(() => markDumpSeen(storage, "x")).not.toThrow();
  });
});

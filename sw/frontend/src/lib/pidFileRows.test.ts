import { describe, expect, test } from "bun:test";
import { buildRows, formatSize, newFileCandidates, newFileTargets, pickDefinitions, sdConfigRelative, sourceLabel, validNewName } from "./pidFileRows";
import type { PidDefinition } from "./types";
import type { PidFile, PidFileList } from "./pidFiles";

const file = (root: PidFile["root"], name: string, over: Partial<PidFile> = {}): PidFile => ({
  path: `${{ defaults: "/defaults", userdata: "/userdata", sdcard: "/sdcard/config" }[root]}/${name}`,
  name,
  size: 100,
  root,
  readOnly: root === "defaults",
  ...over,
});
const list = (files: PidFile[], activePath = ""): PidFileList => ({ activePath, truncated: false, files });

describe("buildRows", () => {
  test("one flat list ordered Device, SD card, Built in, then by name", () => {
    const rows = buildRows(
      list([file("defaults", "base.json"), file("sdcard", "b.json"), file("userdata", "z.json"), file("sdcard", "a.json"), file("userdata", "m.json")]),
    );
    expect(rows.map((r) => r.path)).toEqual(["/userdata/m.json", "/userdata/z.json", "/sdcard/config/a.json", "/sdcard/config/b.json", "/defaults/base.json"]);
    expect(rows.map((r) => r.source)).toEqual(["Device", "Device", "SD card", "SD card", "Built in"]);
  });

  test("a non-PID file such as dashboards.json is kept", () => {
    expect(buildRows(list([file("sdcard", "dashboards.json")])).map((r) => r.name)).toEqual(["dashboards.json"]);
  });

  test("marks the file in use by path", () => {
    const rows = buildRows(list([file("userdata", "a.json"), file("defaults", "a.json")], "/defaults/a.json"));
    expect(rows.map((r) => r.active)).toEqual([false, true]);
  });

  test("built-in files cannot be saved to or deleted", () => {
    const [row] = buildRows(list([file("defaults", "base.json")]));
    expect(row).toMatchObject({ canSave: false, canDelete: false });
  });

  test("the active file can be saved to but not deleted", () => {
    const [row] = buildRows(list([file("userdata", "a.json")], "/userdata/a.json"));
    expect(row).toMatchObject({ canSave: true, canDelete: false });
  });

  test("an ordinary file can be saved to and deleted", () => {
    expect(buildRows(list([file("sdcard", "a.json")]))[0]).toMatchObject({ canSave: true, canDelete: true });
  });

  test("a read-only flag from the device wins on any root", () => {
    expect(buildRows(list([file("userdata", "a.json", { readOnly: true })]))[0]).toMatchObject({ canSave: false, canDelete: false });
  });
});

describe("labels and paths", () => {
  test("source labels", () => {
    expect([sourceLabel("userdata"), sourceLabel("sdcard"), sourceLabel("defaults")]).toEqual(["Device", "SD card", "Built in"]);
  });
  test("sdConfigRelative gives the card-relative path the file API takes", () => {
    expect(sdConfigRelative("a.json")).toBe("/config/a.json");
  });
  test("formatSize", () => {
    expect([formatSize(0), formatSize(1023), formatSize(1536), formatSize(3 * 1024 * 1024)]).toEqual(["0 B", "1023 B", "1.5 KB", "3.0 MB"]);
  });
});

describe("validNewName", () => {
  const rows = buildRows(list([file("userdata", "Car.json"), file("sdcard", "Track.json")]));
  test("adds .json and accepts dots, dashes and underscores", () => {
    expect(validNewName("my.car-1_a", "userdata", rows)).toEqual({ ok: true, name: "my.car-1_a.json" });
    expect(validNewName(" winter.json ", "sdcard", rows)).toEqual({ ok: true, name: "winter.json" });
  });
  test("refuses empty, separators, spaces, hidden and long names", () => {
    for (const bad of ["", "  ", "a/b", "a\\b", "a b", ".hidden", "..", "x".repeat(65), "é"]) {
      expect(validNewName(bad, "userdata", rows).ok).toBe(false);
      expect(validNewName(bad, "sdcard", rows).ok).toBe(false);
    }
    expect(validNewName("x".repeat(64), "userdata", rows).ok).toBe(true);
  });
  test("a name taken in the same target is refused", () => {
    expect(validNewName("Car", "userdata", rows)).toEqual({ ok: false, reason: "A file with this name exists." });
  });
  test("the same name in the other target is fine", () => {
    expect(validNewName("Car", "sdcard", rows).ok).toBe(true);
    expect(validNewName("Track", "userdata", rows).ok).toBe(true);
  });
  test("the card is case-insensitive, the device is not", () => {
    expect(validNewName("track", "sdcard", rows).ok).toBe(false);
    expect(validNewName("car", "userdata", rows).ok).toBe(true);
  });
  test("the device holds at most 32 files", () => {
    const full = buildRows(list(Array.from({ length: 32 }, (_, i) => file("userdata", `f${i}.json`))));
    expect(validNewName("new", "userdata", full)).toEqual({ ok: false, reason: "The device holds at most 32 files." });
    expect(validNewName("new", "sdcard", full).ok).toBe(true);
  });
});

describe("newFileTargets", () => {
  test("the card is offered when mounted or not yet known", () => {
    expect(newFileTargets(true, false).sdcard).toBeNull();
    expect(newFileTargets(undefined, false).sdcard).toBeNull();
  });
  test("the card is disabled with a reason when absent or unavailable", () => {
    expect(newFileTargets(false, false).sdcard).toBe("No SD card.");
    expect(newFileTargets(false, true).sdcard).toBe("SD card unavailable.");
  });
  test("the device is always offered", () => {
    expect(newFileTargets(false, true).userdata).toBeNull();
  });
});

describe("newFileCandidates", () => {
  const r = (pid: number, loaded: boolean, selected: boolean) => ({ def: { pid } as PidDefinition, loaded, selected });
  test("offers every loaded PID and preselects the ticked ones", () => {
    const out = newFileCandidates([r(1, true, true), r(2, true, false), r(3, false, true), r(4, true, true)]);
    expect(out.defs.map((d) => d.pid)).toEqual([1, 2, 4]);
    expect([...out.preselected]).toEqual([1, 4]);
  });
  test("preselects all loaded PIDs when none is ticked", () => {
    const out = newFileCandidates([r(1, true, false), r(2, true, false), r(3, false, false)]);
    expect([...out.preselected]).toEqual([1, 2]);
  });
  test("nothing loaded gives nothing to choose", () => {
    expect(newFileCandidates([r(1, false, true)])).toEqual({ defs: [], preselected: new Set() });
    expect(newFileCandidates([])).toEqual({ defs: [], preselected: new Set() });
  });
});

describe("pickDefinitions", () => {
  const d = (pid: number) => ({ pid }) as PidDefinition;
  test("keeps list order and drops PIDs not chosen", () => {
    expect(pickDefinitions([d(3), d(1), d(2)], new Set([2, 3])).map((x) => x.pid)).toEqual([3, 2]);
    expect(pickDefinitions([d(1)], new Set())).toEqual([]);
  });
});

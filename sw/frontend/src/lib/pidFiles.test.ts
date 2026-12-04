import { describe, expect, test } from "bun:test";
import {
  canPick,
  groupPidFiles,
  interpretLoad,
  interpretSave,
  needsSaveCopy,
  parsePidFileList,
  sdNote,
  type PidFile,
  type PidFileList,
} from "./pidFiles";

const file = (path: string, read_only: boolean, size = 100) => ({
  path,
  size,
  root: path.startsWith("/defaults/") ? "defaults" : path.startsWith("/userdata/") ? "userdata" : "sdcard",
  read_only,
});

const body = (overrides: Record<string, unknown> = {}) => ({
  status: "success",
  pid_def_path: "/defaults/pid_def.json",
  truncated: false,
  files: [file("/defaults/pid_def.json", true), file("/userdata/mine.json", false), file("/sdcard/config/car.json", false)],
  ...overrides,
});

const listOf = (files: PidFile[], activePath: string): PidFileList => ({ activePath, truncated: false, files });
const pf = (path: string, readOnly: boolean): PidFile => {
  const root = path.startsWith("/defaults/") ? "defaults" : path.startsWith("/userdata/") ? "userdata" : "sdcard";
  return { path, name: path.slice(path.lastIndexOf("/") + 1), size: 1, root, readOnly };
};

describe("parsePidFileList", () => {
  test("reads the active path, truncation and each file with its name and root", () => {
    const result = parsePidFileList(body({ truncated: true }));
    expect(result.ok).toBe(true);
    if (!result.ok) return;
    expect(result.list.activePath).toBe("/defaults/pid_def.json");
    expect(result.list.truncated).toBe(true);
    expect(result.list.files[1]).toEqual({ path: "/userdata/mine.json", name: "mine.json", size: 100, root: "userdata", readOnly: false });
  });

  test("refuses a body that is not the list shape", () => {
    expect(parsePidFileList(null).ok).toBe(false);
    expect(parsePidFileList([]).ok).toBe(false);
    expect(parsePidFileList(body({ files: "x" })).ok).toBe(false);
    expect(parsePidFileList(body({ pid_def_path: 4 })).ok).toBe(false);
    expect(parsePidFileList(body({ truncated: "no" })).ok).toBe(false);
  });

  test("refuses a file whose root or path does not match", () => {
    const badRoot = body({ files: [{ path: "/defaults/a.json", size: 1, root: "flash", read_only: true }] });
    const badPrefix = body({ files: [{ path: "/userdata/a.json", size: 1, root: "defaults", read_only: true }] });
    const traversal = body({ files: [{ path: "/sdcard/../x.json", size: 1, root: "sdcard", read_only: false }] });
    const badSize = body({ files: [{ path: "/sdcard/a.json", size: -1, root: "sdcard", read_only: false }] });
    const noName = body({ files: [{ path: "/sdcard/", size: 1, root: "sdcard", read_only: false }] });
    for (const bad of [badRoot, badPrefix, traversal, badSize, noName]) {
      expect(parsePidFileList(bad).ok).toBe(false);
    }
  });

  test("refuses more files than the device lists", () => {
    const files = Array.from({ length: 49 }, (_, i) => file(`/sdcard/config/f${i}.json`, false));
    expect(parsePidFileList(body({ files })).ok).toBe(false);
  });
});

describe("groupPidFiles", () => {
  test("orders the groups Built in, Device, SD card and drops empty ones", () => {
    const groups = groupPidFiles([pf("/sdcard/config/car.json", false), pf("/defaults/pid_def.json", true)]);
    expect(groups.map((g) => g.label)).toEqual(["Built in", "SD card"]);
    expect(groups[0].files.map((f) => f.name)).toEqual(["pid_def.json"]);
  });
});

describe("canPick", () => {
  test("refuses the file in use and anything while a load or save is in flight", () => {
    expect(canPick("/userdata/mine.json", "/defaults/pid_def.json", false)).toBe(true);
    expect(canPick("/defaults/pid_def.json", "/defaults/pid_def.json", false)).toBe(false);
    expect(canPick("/userdata/mine.json", "/defaults/pid_def.json", true)).toBe(false);
  });
});

describe("needsSaveCopy", () => {
  test("offers a copy when the active file is read only", () => {
    const files = [pf("/defaults/pid_def.json", true), pf("/userdata/mine.json", false)];
    expect(needsSaveCopy(listOf(files, "/defaults/pid_def.json"))).toBe(true);
    expect(needsSaveCopy(listOf(files, "/userdata/mine.json"))).toBe(false);
  });

  test("falls back to the path when the active file is not in the list", () => {
    expect(needsSaveCopy(listOf([], "/defaults/pid_def.json"))).toBe(true);
    expect(needsSaveCopy(listOf([], "/sdcard/config/car.json"))).toBe(false);
  });
});

describe("interpretSave", () => {
  test("a save to a writable file keeps the active path", () => {
    expect(interpretSave(200, { status: "success", pid_def_path: "/sdcard/config/car.json", saved_as: false })).toEqual({
      kind: "saved",
      path: "/sdcard/config/car.json",
    });
  });

  test("a copy of a read-only file becomes the active path", () => {
    expect(interpretSave(200, { status: "success", pid_def_path: "/userdata/pid_def_1.json", saved_as: true })).toEqual({
      kind: "copied",
      path: "/userdata/pid_def_1.json",
    });
  });

  test("a copy that exists but was not made active is reported with its path", () => {
    const outcome = interpretSave(500, { status: "error", reason: "Saved, but pid_def_path was not updated", pid_def_path: "/userdata/pid_def_1.json" });
    expect(outcome).toEqual({ kind: "copy-only", path: "/userdata/pid_def_1.json", reason: "Saved, but pid_def_path was not updated" });
  });

  test("other failures carry the device reason, or the status when there is none", () => {
    expect(interpretSave(503, { status: "error", reason: "SD card busy" })).toEqual({ kind: "failed", reason: "SD card busy" });
    expect(interpretSave(500, null)).toEqual({ kind: "failed", reason: "HTTP 500." });
    expect(interpretSave(200, { status: "success" })).toEqual({ kind: "failed", reason: "HTTP 200." });
  });
});

describe("interpretLoad", () => {
  test("a successful load reports the path the device now uses", () => {
    expect(interpretLoad(200, { status: "success", pid_def_path: "/userdata/mine.json" }, "/userdata/mine.json")).toEqual({
      kind: "loaded",
      path: "/userdata/mine.json",
    });
  });

  test("a load that was not saved as the startup file is its own outcome", () => {
    const body = { status: "error", reason: "Loaded, but pid_def_path was not saved" };
    expect(interpretLoad(500, body, "/userdata/mine.json")).toEqual({ kind: "loaded-not-saved", path: "/userdata/mine.json" });
  });

  test("a refused load keeps the device reason", () => {
    expect(interpretLoad(404, { status: "error", reason: "ESP_ERR_NOT_FOUND" }, "/sdcard/config/gone.json")).toEqual({
      kind: "failed",
      reason: "ESP_ERR_NOT_FOUND",
    });
  });
});

describe("sdNote", () => {
  test("says the card is not mounted only when no card file is listed", () => {
    expect(sdNote([pf("/defaults/pid_def.json", true)], false)).toBe("The SD card is not mounted. Files on it are not listed.");
    expect(sdNote([pf("/sdcard/config/car.json", false)], false)).toBeNull();
    expect(sdNote([], true)).toBeNull();
    expect(sdNote([], undefined)).toBeNull();
  });
});

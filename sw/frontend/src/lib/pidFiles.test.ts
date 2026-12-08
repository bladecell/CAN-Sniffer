import { describe, expect, test } from "bun:test";
import {
  interpretLoad,
  parsePidFileList,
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

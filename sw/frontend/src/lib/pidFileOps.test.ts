import { describe, expect, test } from "bun:test";
import { activateFile, createFile, deleteFile, readDefs, writeDefs, type FileOpsApi } from "./pidFileOps";
import type { FileRow } from "./pidFileRows";
import type { PidDefinition } from "./types";

const json = (status: number, body: unknown) => new Response(JSON.stringify(body), { status, headers: { "Content-Type": "application/json" } });
const row = (root: FileRow["root"], name = "a.json", over: Partial<FileRow> = {}): FileRow => ({
  path: root === "sdcard" ? `/sdcard/config/${name}` : `/${root}/${name}`,
  name,
  size: 10,
  root,
  readOnly: root === "defaults",
  source: "",
  active: false,
  canSave: true,
  canDelete: true,
  ...over,
});
const pid = { id: 1, mode: 1, pid: 12, length: 2, name: "RPM", unit: "rpm", desc: "", formula: "getPID(A,B)", minV: null, maxV: null, priority: 5, interval: 512, color: 1, icon: "" };
const defs = [pid] as unknown as PidDefinition[];

function fake(over: Partial<Record<keyof FileOpsApi, (...a: any[]) => Promise<Response>>> = {}) {
  const calls: string[] = [];
  const base: FileOpsApi = {
    getPidFile: async (root, name) => (calls.push(`get ${root}/${name}`), new Response(JSON.stringify([pid]))),
    putPidFile: async (name) => (calls.push(`put ${name}`), json(200, { status: "success" })),
    deletePidFile: async (name) => (calls.push(`del ${name}`), new Response(null, { status: 204 })),
    downloadSdFile: async (path) => (calls.push(`dl ${path}`), new Response(JSON.stringify([pid]))),
    uploadSdFile: async (path) => (calls.push(`up ${path}`), json(200, { status: "success" })),
    deleteSdFile: async (path) => (calls.push(`sddel ${path}`), new Response(null, { status: 204 })),
    loadPidDefinitions: async (path) => (calls.push(`load ${path}`), json(200, { status: "success", pid_def_path: path })),
    ...over,
  };
  return { api: base, calls };
}

describe("readDefs", () => {
  test("device and built-in files go through /pid_files, card files through /sd_card/file", async () => {
    const f = fake();
    expect((await readDefs(f.api, row("userdata"))).ok).toBe(true);
    expect((await readDefs(f.api, row("defaults", "base.json"))).ok).toBe(true);
    expect((await readDefs(f.api, row("sdcard"))).ok).toBe(true);
    expect(f.calls).toEqual(["get userdata/a.json", "get defaults/base.json", "dl /config/a.json"]);
  });
  test("a file that is not a PID list fails with the reason", async () => {
    const f = fake({ downloadSdFile: async () => new Response(JSON.stringify({ dashboards: [] })) });
    expect(await readDefs(f.api, row("sdcard", "dashboards.json"))).toEqual({ ok: false, reason: "Not a PID list (a JSON array)." });
  });
  test("an empty list, bad JSON, 404 and a network failure each give a reason", async () => {
    expect(await readDefs(fake({ getPidFile: async () => new Response("[]") }).api, row("userdata"))).toEqual({ ok: false, reason: "The file holds no PIDs." });
    expect(await readDefs(fake({ getPidFile: async () => new Response("{") }).api, row("userdata"))).toEqual({ ok: false, reason: "Not valid JSON." });
    expect(await readDefs(fake({ getPidFile: async () => json(404, {}) }).api, row("userdata"))).toEqual({ ok: false, reason: "The file is gone." });
    expect(await readDefs(fake({ getPidFile: async () => Promise.reject(new TypeError("x")) }).api, row("userdata"))).toEqual({
      ok: false,
      reason: "The device did not answer.",
    });
  });
});

describe("writeDefs", () => {
  test("a device file is replaced with PUT, a card file with an upload", async () => {
    const f = fake();
    expect(await writeDefs(f.api, row("userdata"), defs)).toEqual({ ok: true });
    expect(await writeDefs(f.api, row("sdcard"), defs)).toEqual({ ok: true });
    expect(f.calls).toEqual(["put a.json", "up /config/a.json"]);
  });
  test("a built-in file is never written", async () => {
    const f = fake();
    expect((await writeDefs(f.api, row("defaults"), defs)).ok).toBe(false);
    expect(f.calls).toEqual([]);
  });
  test("firmware refusals become short reasons", async () => {
    const put = (status: number, body: unknown = {}) => writeDefs(fake({ putPidFile: async () => json(status, body) }).api, row("userdata"), defs);
    expect(await put(409, { code: "STORE_FULL" })).toEqual({ ok: false, reason: "The device storage is full." });
    expect(await put(403)).toEqual({ ok: false, reason: "The file is read only." });
    expect(await put(503)).toEqual({ ok: false, reason: "The device is busy. Try again." });
    expect(await put(422, { reason: "PID 1: bad formula" })).toEqual({ ok: false, reason: "PID 1: bad formula" });
    expect(await put(500)).toEqual({ ok: false, reason: "HTTP 500." });
  });
  test("a card write error keeps the firmware reason", async () => {
    const f = fake({ uploadSdFile: async () => json(500, { status: "error", reason: "Card is full" }) });
    expect(await writeDefs(f.api, row("sdcard"), defs)).toEqual({ ok: false, reason: "Card is full" });
  });
});

describe("card 503", () => {
  test("a 503 that names the card keeps the firmware reason", async () => {
    const f = fake({ uploadSdFile: async () => json(503, { status: "error", reason: "SD card busy" }), deleteSdFile: async () => json(503, { reason: "SD Card not mounted" }) });
    expect(await writeDefs(f.api, row("sdcard"), defs)).toEqual({ ok: false, reason: "SD card busy" });
    expect(await deleteFile(f.api, row("sdcard"))).toEqual({ ok: false, reason: "SD Card not mounted" });
  });
});

describe("createFile", () => {
  test("writes to the chosen target", async () => {
    const f = fake();
    expect(await createFile(f.api, "userdata", "n.json", defs)).toEqual({ ok: true });
    expect(await createFile(f.api, "sdcard", "n.json", defs)).toEqual({ ok: true });
    expect(f.calls).toEqual(["put n.json", "up /config/n.json"]);
  });
});

describe("deleteFile", () => {
  test("device file via DELETE, card file via the file API", async () => {
    const f = fake();
    expect(await deleteFile(f.api, row("userdata"))).toEqual({ ok: true });
    expect(await deleteFile(f.api, row("sdcard"))).toEqual({ ok: true });
    expect(f.calls).toEqual(["del a.json", "sddel /config/a.json"]);
  });
  test("a file that cannot be deleted never reaches the device", async () => {
    const f = fake();
    expect((await deleteFile(f.api, row("userdata", "a.json", { canDelete: false }))).ok).toBe(false);
    expect(f.calls).toEqual([]);
  });
  test("the firmware refusing the active file is explained", async () => {
    const f = fake({ deletePidFile: async () => json(409, { status: "error", code: "ACTIVE_FILE", reason: "x" }) });
    expect(await deleteFile(f.api, row("userdata"))).toEqual({ ok: false, reason: "The file is in use. Make another file active first." });
  });
  test("404 and busy", async () => {
    expect(await deleteFile(fake({ deletePidFile: async () => json(404, {}) }).api, row("userdata"))).toEqual({ ok: false, reason: "The file is gone." });
    expect(await deleteFile(fake({ deletePidFile: async () => json(503, {}) }).api, row("userdata"))).toEqual({
      ok: false,
      reason: "The device is busy. Try again.",
    });
  });
});

describe("activateFile", () => {
  test("loads by path", async () => {
    const f = fake();
    expect(await activateFile(f.api, row("sdcard"))).toEqual({ kind: "loaded", path: "/sdcard/config/a.json" });
    expect(f.calls).toEqual(["load /sdcard/config/a.json"]);
  });
  test("a file that does not parse is a failure with the reason", async () => {
    const f = fake({ loadPidDefinitions: async () => json(422, { status: "error", reason: "Not a PID list" }) });
    expect(await activateFile(f.api, row("sdcard", "dashboards.json"))).toEqual({ kind: "failed", reason: "Not a PID list" });
  });
});

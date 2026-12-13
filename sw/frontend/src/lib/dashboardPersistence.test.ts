import { describe, expect, test } from "bun:test";
import {
  boundedText, checkDashboardsFile, checkDashboardsPath, saveToCard, SD_DASHBOARDS, createDashboardPersistence, DASHBOARDS_DEVICE, dashboardsSourceText, isJsonEntry, LEGACY_SD_PATH, LOCAL_KEY, MAX_DOC_BYTES,
  type DashboardsApi,
} from "./dashboardPersistence";
import type { DashboardsDoc } from "./dashboardModel";

const docAt = (updatedAt: number, name = "D"): DashboardsDoc => ({ version: 1, updatedAt, dashboards: [{ id: "d" + updatedAt, name, sections: [] }] });

type Remote = string | number | "throw" | undefined;

/** Fake firmware: `device` is the GET /dashboards body (or a status), `legacy` the old SD file. */
function setup(opts: { local?: string; device?: Remote; legacy?: Remote; putStatus?: number; now?: number } = {}) {
  const store = new Map<string, string>();
  if (opts.local !== undefined) store.set(LOCAL_KEY, opts.local);
  let device = opts.device;
  const legacy = opts.legacy;
  const calls: string[] = [];
  const reply = (v: Remote) => {
    if (v === "throw") throw new Error("net");
    if (typeof v === "number") return new Response("{}", { status: v });
    return v === undefined ? new Response('{"error":"NOT_FOUND"}', { status: 404 }) : new Response(v);
  };
  const api: DashboardsApi = {
    async get() { calls.push("get"); return reply(device); },
    async put(json) {
      calls.push("put");
      if (opts.putStatus) return new Response("{}", { status: opts.putStatus });
      device = json;
      return new Response('{"status":"success"}');
    },
    async readLegacy(path) { calls.push(`legacy ${path}`); return reply(legacy); },
  };
  const p = createDashboardPersistence({
    storage: { getItem: (k) => store.get(k) ?? null, setItem: (k, v) => void store.set(k, v) },
    api,
    now: () => opts.now ?? 1000,
  });
  return { p, store, calls, device: () => device };
}

describe("paths", () => {
  test("device default, source text, card files", () => {
    expect(DASHBOARDS_DEVICE).toBe("/userdata/ui/dashboards.json");
    expect(dashboardsSourceText(DASHBOARDS_DEVICE)).toBe("Device");
    expect(dashboardsSourceText("/sdcard/ui/d.json")).toBe("/sdcard/ui/d.json");
    expect(checkDashboardsPath("/sdcard/ui/d.json")).toBeNull();
    expect(checkDashboardsPath("/sdcard/ui/d.txt")).not.toBeNull();
    expect(checkDashboardsPath("/tmp/d.json")).not.toBeNull();
    expect(checkDashboardsPath("/sdcard/../userdata/d.json")).not.toBeNull();
    expect(checkDashboardsPath("/sdcard/" + "a".repeat(243) + ".json")).not.toBeNull();
    expect(isJsonEntry({ name: "a.JSON", dir: false, size: 1 })).toBe(true);
    expect(isJsonEntry({ name: "a.json", dir: true, size: 0 })).toBe(false);
  });
});

describe("card file", () => {
  test("a card file is checked before it is chosen", async () => {
    expect(await checkDashboardsFile(async () => new Response(JSON.stringify(docAt(3))))).toBeNull();
    expect(await checkDashboardsFile(async () => new Response("{bad"))).toBe("Not a dashboards file.");
    expect(await checkDashboardsFile(async () => new Response('{"pids":[]}'))).toBe("Not a dashboards file.");
    expect(await checkDashboardsFile(async () => new Response("x".repeat(64 * 1024 + 1)))).toContain("64 KB");
    expect(await checkDashboardsFile(async () => new Response("", { status: 503 }))).toContain("503");
    expect(await checkDashboardsFile(async () => { throw new Error("offline"); })).toBe("offline");
  });
  test("saving to the card uploads the document to config/ui/dashboards.json", async () => {
    expect(SD_DASHBOARDS).toBe("/sdcard/config/ui/dashboards.json");
    const sent: string[] = [];
    const upload = async (path: string, blob: Blob) => { sent.push(path, await blob.text()); return new Response("{}"); };
    expect(await saveToCard(docAt(4), upload)).toBeNull();
    expect(sent[0]).toBe("config/ui/dashboards.json");
    expect(JSON.parse(sent[1]).updatedAt).toBe(4);
    expect(await saveToCard(docAt(4), async () => new Response("", { status: 507 }))).toContain("507");
    expect(await saveToCard(docAt(4), async () => { throw new Error("offline"); })).toBe("offline");
    const calls: string[] = [];
    expect(await saveToCard(docAt(4, "ž".repeat(33_000)), async (p) => { calls.push(p); return new Response("{}"); })).toContain("64 KB");
    expect(calls).toEqual([]);
  });
});

describe("local copy", () => {
  test("round trip, corrupt and absent give null", () => {
    const { p, store } = setup();
    expect(p.loadLocal()).toBeNull();
    p.saveLocal(docAt(3));
    expect(p.loadLocal()?.updatedAt).toBe(3);
    store.set(LOCAL_KEY, "{garbage");
    expect(p.loadLocal()).toBeNull();
  });
  test("a throwing storage never throws out", () => {
    const p = createDashboardPersistence({
      storage: { getItem: () => { throw new Error("denied"); }, setItem: () => { throw new Error("quota"); } },
      api: { get: async () => new Response(""), put: async () => new Response(""), readLegacy: async () => new Response("") },
      now: () => 1,
    });
    expect(p.loadLocal()).toBeNull();
    expect(p.saveLocal(docAt(1))).toBe(false);
  });
});

describe("save", () => {
  test("logged out: local only", async () => {
    const { p, calls, store } = setup();
    expect(await p.save(docAt(5), false)).toEqual({ sd: "skipped" });
    expect(calls).toEqual([]);
    expect(store.has(LOCAL_KEY)).toBe(true);
  });
  test("logged in: one PUT of the document", async () => {
    const { p, calls, device } = setup();
    expect(await p.save(docAt(5), true)).toEqual({ sd: "saved" });
    expect(calls).toEqual(["put"]);
    expect(JSON.parse(device() as string).updatedAt).toBe(5);
  });
  test("firmware errors come back as messages", async () => {
    for (const [status, text] of [[409, "full"], [413, "too large"], [503, "SD card"], [500, "500"]] as const) {
      const r = await setup({ putStatus: status }).p.save(docAt(1), true);
      expect(r.sd).toBe("failed");
      expect(r.message?.toLowerCase()).toContain(text.toLowerCase());
    }
  });
  test("a rejected request is a message, not a throw", async () => {
    const p = createDashboardPersistence({
      storage: { getItem: () => null, setItem: () => {} },
      api: { get: async () => new Response(""), put: async () => { throw new Error("offline"); }, readLegacy: async () => new Response("") },
      now: () => 1,
    });
    expect(await p.save(docAt(2), true)).toEqual({ sd: "failed", message: "offline" });
  });
  test("over 64 KiB is refused before sending, counted in UTF-8 bytes", async () => {
    expect(MAX_DOC_BYTES).toBe(64 * 1024);
    // 33 000 two-byte letters: under 64K characters, over 64 KiB of UTF-8.
    const big = docAt(5, "ž".repeat(33_000));
    const json = JSON.stringify(big);
    expect(new TextEncoder().encode(json).length).toBeGreaterThan(64 * 1024);
    expect(json.length).toBeLessThan(64 * 1024);
    const { p, calls, store } = setup();
    const r = await p.save(big, true);
    expect(r.sd).toBe("failed");
    expect(r.message).toContain("64 KB");
    expect(calls).toEqual([]);
    expect(store.has(LOCAL_KEY)).toBe(true);
  });
});

describe("sync", () => {
  test("before login the device copy is read but nothing is written", async () => {
    const a = setup({ local: JSON.stringify(docAt(9, "local")), device: JSON.stringify(docAt(5, "dev")) });
    const r = await a.p.sync(false);
    expect(r.doc.dashboards[0].name).toBe("local");
    expect(a.calls).toEqual(["get"]);
    const b = setup({ local: JSON.stringify(docAt(5, "local")), device: JSON.stringify(docAt(9, "dev")) });
    expect((await b.p.sync(false)).source).toBe("device");
    expect(JSON.parse(b.store.get(LOCAL_KEY)!).updatedAt).toBe(9);
    const c = setup({ local: JSON.stringify(docAt(5)) });
    expect((await c.p.sync(false)).source).toBe("local");
    expect(c.calls).toEqual(["get"]);
  });
  test("newer device copy wins and refreshes the local copy", async () => {
    const { p, store, calls } = setup({ local: JSON.stringify(docAt(5, "local")), device: JSON.stringify(docAt(9, "dev")) });
    const r = await p.sync(true);
    expect(r.source).toBe("device");
    expect(r.doc.dashboards[0].name).toBe("dev");
    expect(JSON.parse(store.get(LOCAL_KEY)!).updatedAt).toBe(9);
    expect(calls).toEqual(["get"]);
  });
  test("newer local wins and is PUT when logged in", async () => {
    const { p, device } = setup({ local: JSON.stringify(docAt(9, "local")), device: JSON.stringify(docAt(5, "dev")) });
    expect((await p.sync(true)).source).toBe("local");
    expect(JSON.parse(device() as string).dashboards[0].name).toBe("local");
  });
  test("equal timestamps keep the device copy", async () => {
    const { p } = setup({ local: JSON.stringify(docAt(5, "local")), device: JSON.stringify(docAt(5, "dev")) });
    expect((await p.sync(true)).doc.dashboards[0].name).toBe("dev");
  });
  test("404 after login migrates the old SD file once; the SD file is only read", async () => {
    const { p, calls, device, store } = setup({ legacy: JSON.stringify(docAt(7, "sd")) });
    const r = await p.sync(true);
    expect(r.doc.dashboards[0].name).toBe("sd");
    expect(calls).toEqual(["get", `legacy ${LEGACY_SD_PATH}`, "put"]);
    expect(JSON.parse(device() as string).dashboards[0].name).toBe("sd");
    expect(JSON.parse(store.get(LOCAL_KEY)!).updatedAt).toBe(7);
    calls.length = 0;
    await p.sync(true);
    expect(calls).toEqual(["get"]);
  });
  test("migration keeps a newer local copy over the old SD file", async () => {
    const { p, device } = setup({ local: JSON.stringify(docAt(9, "local")), legacy: JSON.stringify(docAt(7, "sd")) });
    expect((await p.sync(true)).doc.dashboards[0].name).toBe("local");
    expect(JSON.parse(device() as string).dashboards[0].name).toBe("local");
  });
  test("404 with no usable SD file seeds from the local copy; nothing at all gives the default, unstored", async () => {
    for (const legacy of [undefined, "{bad"] as const) {
      const a = setup({ local: JSON.stringify(docAt(5, "local")), legacy });
      expect((await a.p.sync(true)).doc.dashboards[0].name).toBe("local");
      expect(JSON.parse(a.device() as string).updatedAt).toBe(5);
    }
    const b = setup({ now: 42 });
    const r = await b.p.sync(true);
    expect(r.source).toBe("default");
    expect(r.doc.dashboards[0].name).toBe("Driving");
    expect(b.device()).toBeUndefined();
    expect(b.store.has(LOCAL_KEY)).toBe(false);
    expect(b.p.initial().source).toBe("default");
  });
  test("a failed SD read does not seed the device, so the next sync can still migrate", async () => {
    for (const legacy of [500, "throw"] as const) {
      const a = setup({ local: JSON.stringify(docAt(5, "local")), legacy });
      const r = await a.p.sync(true);
      expect(r.doc.dashboards[0].name).toBe("local");
      expect(r.source).toBe("local");
      expect(a.device()).toBeUndefined();
    }
  });
  test("a failed migration write is reported as local, not device", async () => {
    const r = await setup({ legacy: JSON.stringify(docAt(7, "sd")), putStatus: 503 }).p.sync(true);
    expect(r.doc.dashboards[0].name).toBe("sd");
    expect(r.source).toBe("local");
  });
  test("404 before login does not read the SD card or write", async () => {
    const { p, calls } = setup({ local: JSON.stringify(docAt(5)), legacy: JSON.stringify(docAt(7)) });
    await p.sync(false);
    expect(calls).toEqual(["get"]);
  });
  test("an unreadable device copy is flagged and never overwritten", async () => {
    for (const device of ["{not json", '{"dashboards":[]}', 500, 401, "throw"] as const) {
      const a = setup({ local: JSON.stringify(docAt(5, "local")), device });
      const r = await a.p.sync(true);
      expect(r.doc.dashboards[0].name).toBe("local");
      expect(r.unreadable).toBe(true);
      expect(a.calls).toEqual(["get"]);
    }
  });
});

describe("initial", () => {
  test("local copy or default, synchronous", () => {
    expect(setup({ local: JSON.stringify(docAt(5, "local")) }).p.initial().doc.dashboards[0].name).toBe("local");
    expect(setup({ local: "junk" }).p.initial().source).toBe("default");
  });
});

describe("download size guard", () => {
  /** A chunked body with no Content-Length that never ends on its own. */
  function endless() {
    let pulls = 0;
    let cancelled = false;
    const body = new ReadableStream<Uint8Array>({
      pull(c) { pulls++; c.enqueue(new Uint8Array(16 * 1024).fill(0x20)); },
      cancel() { cancelled = true; },
    });
    return { res: new Response(body), pulls: () => pulls, cancelled: () => cancelled };
  }
  test("boundedText stops reading and cancels past the limit", async () => {
    const e = endless();
    expect(await boundedText(e.res, 100 * 1024)).toBeNull();
    expect(e.cancelled()).toBe(true);
    expect(e.pulls()).toBeLessThan(10);
  });
  test("boundedText returns a body under the limit, multi-byte characters intact", async () => {
    expect(await boundedText(new Response("žluťoučký kůň"), 1024)).toBe("žluťoučký kůň");
    expect(await boundedText(new Response(null), 1024)).toBe("");
  });
  test("oversized device reply is cancelled and flagged, local copy kept", async () => {
    const e = endless();
    const store = new Map([[LOCAL_KEY, JSON.stringify(docAt(5, "local"))]]);
    const p = createDashboardPersistence({
      storage: { getItem: (k) => store.get(k) ?? null, setItem: (k, v) => void store.set(k, v) },
      api: { get: async () => e.res, put: async () => new Response("{}"), readLegacy: async () => new Response("", { status: 404 }) },
      now: () => 1000,
    });
    const r = await p.sync(true);
    expect(r.doc.dashboards[0].name).toBe("local");
    expect(r.unreadable).toBe(true);
    expect(e.cancelled()).toBe(true);
    expect(e.pulls()).toBeLessThan(64 / 16 + 3);
  });
});

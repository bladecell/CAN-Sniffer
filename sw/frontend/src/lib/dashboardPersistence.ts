// Where the dashboards document lives: the device (GET/PUT /api/v1/dashboards) and localStorage (always).
// Nothing here throws; failures come back as values so a bad file or network never blocks the page.
import { defaultDashboards, parseDashboards, type DashboardsDoc } from "./dashboardModel";
import type { SdEntry } from "./sdBrowser";

/** system.dashboards_path default: the device flash. Any other value is an /sdcard/ path. */
export const DASHBOARDS_DEVICE = "/userdata/ui/dashboards.json";
/** Where the layout lived before it moved to the device. Read once to migrate, never written or deleted. */
export const LEGACY_SD_PATH = "config/dashboards.json";
/** Where "Save to SD card" writes the layout, in a subfolder so the flat PID file listing never shows it. */
export const SD_DASHBOARDS = "/sdcard/config/ui/dashboards.json";
const SD_DASHBOARDS_REL = "config/ui/dashboards.json";
export const LOCAL_KEY = "can-sniffer.dashboards";
/** The firmware's PUT limit, in UTF-8 bytes. */
export const MAX_DOC_BYTES = 64 * 1024;

export const dashboardsSourceText = (path: string): string => (path === DASHBOARDS_DEVICE ? "Device" : path);

/** Mirrors the firmware check for a card file: an /sdcard/ .json path, no `..`, at most 255 bytes. */
export function checkDashboardsPath(path: string): string | null {
  if (!path.startsWith("/sdcard/") || !/\.json$/i.test(path)) return "Not a .json file on the card.";
  if (path.split("/").includes("..")) return "No .. parts.";
  return new TextEncoder().encode(path).length <= 255 ? null : "Use at most 255 bytes.";
}

export const isJsonEntry = (e: SdEntry): boolean => !e.dir && /\.json$/i.test(e.name);

export interface DashboardsApi {
  /** GET /api/v1/dashboards (open). */
  get(): Promise<Response>;
  /** PUT /api/v1/dashboards (gated). */
  put(json: string): Promise<Response>;
  /** Download of an SD card file (gated). */
  readLegacy(path: string): Promise<Response>;
}
export interface TextStorage {
  getItem(key: string): string | null;
  setItem(key: string, value: string): void;
}
export interface PersistenceDeps { storage: TextStorage; api: DashboardsApi; now(): number }

export type DashboardSource = "device" | "local" | "default";
/** Result of the device write. Named `sd` for the page, which predates the device store. */
export type SdSave = "saved" | "skipped" | "failed";
type RemoteRead = { status: "ok"; doc: DashboardsDoc } | { status: "missing" | "invalid" | "error" };

const msg = (e: unknown) => (e instanceof Error && e.message ? e.message : "Request failed.");

const PUT_ERRORS: Record<number, string> = {
  409: "Device storage is full.",
  413: "The layout is too large for the device.",
  503: "The SD card is not available.",
};

/**
 * Body text, or null once it passes `maxBytes`. Replies may come chunked, with no Content-Length,
 * so the size is counted while reading and the download is cancelled at the limit.
 */
export async function boundedText(res: Response, maxBytes: number): Promise<string | null> {
  if (!res.body) return "";
  const reader = res.body.getReader();
  const decoder = new TextDecoder();
  let text = "";
  let bytes = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) return text + decoder.decode();
    bytes += value.byteLength;
    if (bytes > maxBytes) {
      await reader.cancel().catch(() => undefined);
      return null;
    }
    text += decoder.decode(value, { stream: true });
  }
}

async function readDoc(request: () => Promise<Response>): Promise<RemoteRead> {
  try {
    const res = await request();
    if (res.status === 404) return { status: "missing" };
    if (!res.ok) return { status: "error" };
    const text = await boundedText(res, MAX_DOC_BYTES);
    const doc = text === null ? null : parseDashboards(text);
    return doc ? { status: "ok", doc } : { status: "invalid" };
  } catch {
    return { status: "error" };
  }
}

/** `a` unless `b` is strictly newer. */
/** UTF-8 JSON of the document, or a message when it is over the firmware limit. */
function docJson(doc: DashboardsDoc): { json: string } | { message: string } {
  const json = JSON.stringify(doc);
  const bytes = new TextEncoder().encode(json).length;
  return bytes > MAX_DOC_BYTES ? { message: `The layout is ${Math.ceil(bytes / 1024)} KB, over the 64 KB limit. Remove some cards or dashboards.` } : { json };
}

/** Null when the download is a usable dashboards document, else a short reason. */
export async function checkDashboardsFile(download: () => Promise<Response>): Promise<string | null> {
  try {
    const res = await download();
    if (!res.ok) return `Could not read the file (HTTP ${res.status}).`;
    const text = await boundedText(res, MAX_DOC_BYTES);
    if (text === null) return "The file is over the 64 KB limit.";
    return parseDashboards(text) ? null : "Not a dashboards file.";
  } catch (e) {
    return msg(e);
  }
}

/** Writes the document to the card file (overwrites). Null on success, else a message. */
export async function saveToCard(doc: DashboardsDoc, upload: (path: string, blob: Blob) => Promise<Response>): Promise<string | null> {
  const out = docJson(doc);
  if ("message" in out) return out.message;
  try {
    const res = await upload(SD_DASHBOARDS_REL, new Blob([out.json], { type: "application/json" }));
    return res.ok ? null : `Upload failed (HTTP ${res.status}).`;
  } catch (e) {
    return msg(e);
  }
}

const newer = (a: DashboardsDoc | null, b: DashboardsDoc | null) => (a && (!b || a.updatedAt >= b.updatedAt) ? a : b);

export function createDashboardPersistence({ storage, api, now }: PersistenceDeps) {
  function loadLocal(): DashboardsDoc | null {
    try {
      return parseDashboards(storage.getItem(LOCAL_KEY));
    } catch {
      return null;
    }
  }

  function saveLocal(doc: DashboardsDoc): boolean {
    try {
      storage.setItem(LOCAL_KEY, JSON.stringify(doc));
      return true;
    } catch {
      return false;
    }
  }

  /** One PUT; the firmware writes atomically. Returns a failure message, or null. */
  async function writeDevice(doc: DashboardsDoc): Promise<string | null> {
    const out = docJson(doc);
    if ("message" in out) return out.message;
    try {
      const res = await api.put(out.json);
      return res.ok ? null : (PUT_ERRORS[res.status] ?? `Save failed (HTTP ${res.status}).`);
    } catch (e) {
      return msg(e);
    }
  }

  /** Always saves locally; saves to the device only when logged in. */
  async function save(doc: DashboardsDoc, loggedIn: boolean): Promise<{ sd: SdSave; message?: string }> {
    saveLocal(doc);
    if (!loggedIn) return { sd: "skipped" };
    const message = await writeDevice(doc);
    return message === null ? { sd: "saved" } : { sd: "failed", message };
  }

  /** Before the device answers: the local copy, else the default template. */
  function initial(): { doc: DashboardsDoc; source: "local" | "default" } {
    const local = loadLocal();
    return local ? { doc: local, source: "local" } : { doc: defaultDashboards(now()), source: "default" };
  }

  /**
   * The newest copy wins; a tie keeps the device's. Writes only when logged in. A 404 after login migrates the old
   * SD file (if newer than the local copy) or seeds from the local copy. An unreadable device copy is never overwritten.
   */
  async function sync(loggedIn: boolean): Promise<{ doc: DashboardsDoc; source: DashboardSource; unreadable: boolean }> {
    const local = loadLocal();
    const remote = await readDoc(api.get);
    const unreadable = remote.status === "invalid" || remote.status === "error";
    if (remote.status === "ok") {
      if (local && local.updatedAt > remote.doc.updatedAt) {
        if (loggedIn) await writeDevice(local);
        return { doc: local, source: "local", unreadable };
      }
      saveLocal(remote.doc);
      return { doc: remote.doc, source: "device", unreadable };
    }
    let best = local;
    let stored = false;
    if (remote.status === "missing" && loggedIn) {
      const legacy = await readDoc(() => api.readLegacy(LEGACY_SD_PATH));
      best = newer(legacy.status === "ok" ? legacy.doc : null, local);
      if (best) saveLocal(best);
      // A failed card read (busy, absent) writes nothing, so a later sync can still migrate the card file.
      if (best && legacy.status !== "error") stored = (await writeDevice(best)) === null;
    }
    if (best) return { doc: best, source: stored ? "device" : "local", unreadable };
    // Nothing stored anywhere: not saved either, so the page keeps offering the starting layouts until one is chosen.
    return { doc: defaultDashboards(now()), source: "default", unreadable };
  }

  return { loadLocal, saveLocal, save, initial, sync };
}

// PID files the device can load: GET /api/v1/pid_files and the save and load replies. Pure, so it is unit-tested
// (pidFiles.test.ts). The bodies are device replies: every field is checked, and a reply that does not fit gives a
// reason, never a throw.

export const PID_FILE_ROOTS = ["defaults", "userdata", "sdcard"] as const;
export type PidFileRoot = (typeof PID_FILE_ROOTS)[number];

/** The device lists at most this many files (firmware kMaxPidFiles). */
export const MAX_PID_FILES = 48;

/** The one folder on the card the device lists and the Configuration files tab uses. */
export const SD_CONFIG = "/sdcard/config";

const ROOT_PREFIX: Record<PidFileRoot, string> = { defaults: "/defaults/", userdata: "/userdata/", sdcard: "/sdcard/" };

export interface PidFile {
  path: string;
  name: string;
  size: number;
  root: PidFileRoot;
  readOnly: boolean;
}

export interface PidFileList {
  activePath: string;
  truncated: boolean;
  files: PidFile[];
}

export type PidFileListResult = { ok: true; list: PidFileList } | { ok: false; reason: string };

type Json = Record<string, unknown>;
const isObject = (value: unknown): value is Json => typeof value === "object" && value !== null && !Array.isArray(value);
const INVALID = "Invalid response.";

/** The file name at the end of a device path. */
export function baseName(path: string): string {
  return path.slice(path.lastIndexOf("/") + 1);
}

function readFile(item: unknown): PidFile {
  if (!isObject(item) || typeof item.path !== "string" || typeof item.root !== "string") throw new Error(INVALID);
  if (typeof item.size !== "number" || !Number.isFinite(item.size) || item.size < 0) throw new Error(INVALID);
  if (typeof item.read_only !== "boolean") throw new Error(INVALID);
  const root = PID_FILE_ROOTS.find((candidate) => candidate === item.root);
  if (root === undefined || !item.path.startsWith(ROOT_PREFIX[root]) || item.path.includes("..")) throw new Error(INVALID);
  const name = baseName(item.path);
  if (name === "") throw new Error(INVALID);
  return { path: item.path, name, size: item.size, root, readOnly: item.read_only };
}

/** The body of GET /api/v1/pid_files. */
export function parsePidFileList(body: unknown): PidFileListResult {
  try {
    if (!isObject(body) || typeof body.pid_def_path !== "string" || typeof body.truncated !== "boolean" || !Array.isArray(body.files)) {
      throw new Error(INVALID);
    }
    if (body.files.length > MAX_PID_FILES) throw new Error(INVALID);
    return { ok: true, list: { activePath: body.pid_def_path, truncated: body.truncated, files: body.files.map(readFile) } };
  } catch (e) {
    return { ok: false, reason: e instanceof Error ? e.message : INVALID };
  }
}

export type LoadOutcome = { kind: "loaded"; path: string } | { kind: "loaded-not-saved"; path: string } | { kind: "failed"; reason: string };

const LOAD_NOT_SAVED = "Loaded, but pid_def_path was not saved";

/** The device's reason for a refused call, or its status when it gave none. */
function reasonOf(status: number, body: unknown): string {
  return isObject(body) && typeof body.reason === "string" ? body.reason : `HTTP ${status}.`;
}

/** Reply of POST /pid_def/load. The reply to a load that was not saved names no path, so the requested one is used. */
export function interpretLoad(status: number, body: unknown, requested: string): LoadOutcome {
  if (status === 200 && isObject(body) && body.status === "success" && typeof body.pid_def_path === "string") {
    return { kind: "loaded", path: body.pid_def_path };
  }
  if (status === 500 && isObject(body) && body.reason === LOAD_NOT_SAVED) return { kind: "loaded-not-saved", path: requested };
  return { kind: "failed", reason: reasonOf(status, body) };
}

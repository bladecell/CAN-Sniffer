// PID files the device can load: GET /api/v1/pid_files and the save and load replies. Pure, so it is unit-tested
// (pidFiles.test.ts). The bodies are device replies: every field is checked, and a reply that does not fit gives a
// reason, never a throw.

export const PID_FILE_ROOTS = ["defaults", "userdata", "sdcard"] as const;
export type PidFileRoot = (typeof PID_FILE_ROOTS)[number];

/** The device lists at most this many files (firmware kMaxPidFiles). */
export const MAX_PID_FILES = 48;

const ROOT_PREFIX: Record<PidFileRoot, string> = { defaults: "/defaults/", userdata: "/userdata/", sdcard: "/sdcard/" };
const ROOT_LABEL: Record<PidFileRoot, string> = { defaults: "Built in", userdata: "Device", sdcard: "SD card" };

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

export interface PidFileGroup {
  root: PidFileRoot;
  label: string;
  files: PidFile[];
}

/** The groups that hold files, in the device's order: Built in, Device, SD card. */
export function groupPidFiles(files: readonly PidFile[]): PidFileGroup[] {
  return PID_FILE_ROOTS.map((root) => ({ root, label: ROOT_LABEL[root], files: files.filter((f) => f.root === root) })).filter(
    (group) => group.files.length > 0,
  );
}

/** A row can be picked when nothing is in flight and it is not the file in use. */
export function canPick(path: string, activePath: string, busy: boolean): boolean {
  return !busy && path !== activePath;
}

/** The active file is read only, so a change needs a copy. Falls back to the path when the list does not show it. */
export function needsSaveCopy(list: PidFileList): boolean {
  const active = list.files.find((f) => f.path === list.activePath);
  return active ? active.readOnly : list.activePath.startsWith(ROOT_PREFIX.defaults);
}

/** The note for an SD card that is not mounted, when no card file is listed. Null otherwise. */
export function sdNote(files: readonly PidFile[], mounted: boolean | undefined): string | null {
  if (mounted !== false || files.some((f) => f.root === "sdcard")) return null;
  return "The SD card is not mounted. Files on it are not listed.";
}

export type SaveOutcome =
  | { kind: "saved"; path: string }
  | { kind: "copied"; path: string }
  | { kind: "copy-only"; path: string; reason: string }
  | { kind: "failed"; reason: string };

export type LoadOutcome = { kind: "loaded"; path: string } | { kind: "loaded-not-saved"; path: string } | { kind: "failed"; reason: string };

const LOAD_NOT_SAVED = "Loaded, but pid_def_path was not saved";

/** The device's reason for a refused call, or its status when it gave none. */
function reasonOf(status: number, body: unknown): string {
  return isObject(body) && typeof body.reason === "string" ? body.reason : `HTTP ${status}.`;
}

/** Reply of POST /pid_def/save. A copy made from a read-only file is `copied`; a copy NVS did not switch to is `copy-only`. */
export function interpretSave(status: number, body: unknown): SaveOutcome {
  if (status === 200 && isObject(body) && body.status === "success" && typeof body.pid_def_path === "string") {
    return body.saved_as === true ? { kind: "copied", path: body.pid_def_path } : { kind: "saved", path: body.pid_def_path };
  }
  if (status === 500 && isObject(body) && typeof body.pid_def_path === "string") {
    return { kind: "copy-only", path: body.pid_def_path, reason: reasonOf(status, body) };
  }
  return { kind: "failed", reason: reasonOf(status, body) };
}

/** Reply of POST /pid_def/load. The reply to a load that was not saved names no path, so the requested one is used. */
export function interpretLoad(status: number, body: unknown, requested: string): LoadOutcome {
  if (status === 200 && isObject(body) && body.status === "success" && typeof body.pid_def_path === "string") {
    return { kind: "loaded", path: body.pid_def_path };
  }
  if (status === 500 && isObject(body) && body.reason === LOAD_NOT_SAVED) return { kind: "loaded-not-saved", path: requested };
  return { kind: "failed", reason: reasonOf(status, body) };
}

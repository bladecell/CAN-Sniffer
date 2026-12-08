// What each Configuration files action does for each source: Device and Built in files go through /pid_files,
// card files through /sd_card/file. Every function answers with a reason and never throws. Pure of the DOM, so it is
// unit-tested (pidFileOps.test.ts) against a fake API.
import { interpretLoad, type LoadOutcome } from "./pidFiles";
import { MAX_PID_FILE_BYTES, parsePidFile, serializePidFile } from "./sdPidFiles";
import { sdConfigRelative, type FileRow, type NewTarget } from "./pidFileRows";
import type { PidDefinition } from "./types";

export interface FileOpsApi {
  getPidFile(root: "userdata" | "defaults", name: string): Promise<Response>;
  putPidFile(name: string, defs: unknown[]): Promise<Response>;
  deletePidFile(name: string): Promise<Response>;
  downloadSdFile(path: string): Promise<Response>;
  uploadSdFile(path: string, file: Blob): Promise<Response>;
  deleteSdFile(path: string): Promise<Response>;
  loadPidDefinitions(path: string): Promise<Response>;
}

export type DefsResult = { ok: true; defs: PidDefinition[] } | { ok: false; reason: string };
export type OpResult = { ok: true } | { ok: false; reason: string };

const NO_ANSWER = "The device did not answer.";

async function bodyOf(response: Response): Promise<{ code?: string; reason?: string }> {
  const body: unknown = await response.json().catch(() => null);
  if (typeof body !== "object" || body === null) return {};
  const { code, reason } = body as Record<string, unknown>;
  return { code: typeof code === "string" ? code : undefined, reason: typeof reason === "string" && reason.trim() !== "" ? reason.trim() : undefined };
}

/** A short reason for a refused call: the common statuses first, the firmware's own words for the rest. */
async function refusal(response: Response): Promise<string> {
  const { code, reason } = await bodyOf(response);
  switch (response.status) {
    case 403:
      return "The file is read only.";
    case 404:
      return "The file is gone.";
    case 409:
      if (code === "ACTIVE_FILE") return "The file is in use. Make another file active first.";
      if (code === "STORE_FULL") return "The device storage is full.";
      break;
    case 413:
      return "The PIDs are larger than 64 KiB.";
    case 503:
      return reason && /card/i.test(reason) ? reason : "The device is busy. Try again.";
  }
  return reason ?? `HTTP ${response.status}.`;
}

const failure = (e: unknown): string => (e instanceof TypeError || !(e instanceof Error) ? NO_ANSWER : e.message);

/** A file's PIDs. Any failure, including a file that is not a PID list, is the reason for its row. */
export async function readDefs(api: FileOpsApi, row: FileRow): Promise<DefsResult> {
  try {
    const response = row.root === "sdcard" ? await api.downloadSdFile(sdConfigRelative(row.name)) : await api.getPidFile(row.root, row.name);
    if (!response.ok) return { ok: false, reason: await refusal(response) };
    if (Number(response.headers.get("content-length")) > MAX_PID_FILE_BYTES) return { ok: false, reason: "The file is larger than 64 KiB." };
    const defs = parsePidFile(await response.text());
    return defs.length === 0 ? { ok: false, reason: "The file holds no PIDs." } : { ok: true, defs };
  } catch (e) {
    return { ok: false, reason: failure(e) };
  }
}

async function write(api: FileOpsApi, root: NewTarget, name: string, defs: PidDefinition[]): Promise<OpResult> {
  try {
    const text = serializePidFile(defs);
    if (new TextEncoder().encode(text).byteLength > MAX_PID_FILE_BYTES) {
      return { ok: false, reason: "The PIDs are larger than 64 KiB." };
    }
    const response =
      root === "sdcard"
        ? await api.uploadSdFile(sdConfigRelative(name), new Blob([text], { type: "application/json" }))
        : await api.putPidFile(name, JSON.parse(text));
    return response.ok ? { ok: true } : { ok: false, reason: await refusal(response) };
  } catch (e) {
    return { ok: false, reason: failure(e) };
  }
}

/** Replaces an existing file with these PIDs. A built-in or read-only file is refused here too. */
export function writeDefs(api: FileOpsApi, row: FileRow, defs: PidDefinition[]): Promise<OpResult> {
  if (!row.canSave || row.root === "defaults") return Promise.resolve({ ok: false, reason: "The file is read only." });
  return write(api, row.root, row.name, defs);
}

export const createFile = write;

export async function deleteFile(api: FileOpsApi, row: FileRow): Promise<OpResult> {
  if (!row.canDelete || row.root === "defaults") return { ok: false, reason: row.active ? "The file is in use. Make another file active first." : "The file is read only." };
  try {
    const response = row.root === "sdcard" ? await api.deleteSdFile(sdConfigRelative(row.name)) : await api.deletePidFile(row.name);
    return response.ok ? { ok: true } : { ok: false, reason: await refusal(response) };
  } catch (e) {
    return { ok: false, reason: failure(e) };
  }
}

/** Makes the file the one the device uses (POST /pid_def/load). */
export async function activateFile(api: FileOpsApi, row: FileRow): Promise<LoadOutcome> {
  try {
    const response = await api.loadPidDefinitions(row.path);
    return interpretLoad(response.status, await response.json().catch(() => null), row.path);
  } catch {
    return { kind: "failed", reason: NO_ANSWER };
  }
}

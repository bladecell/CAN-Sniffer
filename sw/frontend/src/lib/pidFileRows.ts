// The Configuration files list: PID files from every source as rows, new-file names and targets. Pure, so it is
// unit-tested (pidFileRows.test.ts).
import { SD_CONFIG, type PidFile, type PidFileList, type PidFileRoot } from "./pidFiles";
import type { PidDefinition } from "./types";

export type NewTarget = "userdata" | "sdcard";

/** The device keeps at most this many files in /userdata (firmware STORE_FULL). */
export const MAX_USERDATA_FILES = 32;
/** A file name is 6..69 characters including ".json" (firmware). */
const MAX_STEM = 64;

const LABEL: Record<PidFileRoot, string> = { defaults: "Built in", userdata: "Device", sdcard: "SD card" };
const ORDER: Record<PidFileRoot, number> = { userdata: 0, sdcard: 1, defaults: 2 };

export const sourceLabel = (root: PidFileRoot): string => LABEL[root];

export interface FileRow extends PidFile {
  source: string;
  active: boolean;
  canSave: boolean;
  /** The file in use cannot be deleted; neither can a read-only one. */
  canDelete: boolean;
}

/** Every listed file as one row, Device first, then SD card, then Built in, each by name. */
export function buildRows(list: PidFileList): FileRow[] {
  return list.files
    .map((file) => {
      const active = file.path === list.activePath;
      return { ...file, source: LABEL[file.root], active, canSave: !file.readOnly, canDelete: !file.readOnly && !active };
    })
    .sort((a, b) => ORDER[a.root] - ORDER[b.root] || a.name.localeCompare(b.name));
}

/** The card-relative path the /sd_card/file API takes for a file in the config folder. */
export const sdConfigRelative = (name: string): string => `${SD_CONFIG.slice("/sdcard".length)}/${name}`;

export function formatSize(bytes: number): string {
  if (bytes < 1024) return `${bytes} B`;
  if (bytes < 1024 * 1024) return `${(bytes / 1024).toFixed(1)} KB`;
  return `${(bytes / 1024 / 1024).toFixed(1)} MB`;
}

export type NewNameResult = { ok: true; name: string } | { ok: false; reason: string };

/** A new file's name: ".json" is added. The card ignores case, so a name that differs only in case is taken. */
export function validNewName(input: string, target: NewTarget, rows: readonly FileRow[]): NewNameResult {
  const stem = input.trim().replace(/\.json$/i, "");
  if (stem === "") return { ok: false, reason: "Enter a name." };
  if (!/^[A-Za-z0-9._-]+$/.test(stem)) return { ok: false, reason: "Use letters, digits, . - and _." };
  if (stem.startsWith(".")) return { ok: false, reason: "Do not start with a dot." };
  if (stem.length > MAX_STEM) return { ok: false, reason: `At most ${MAX_STEM} characters.` };
  const name = `${stem}.json`;
  const same = rows.filter((row) => row.root === target);
  const taken = target === "sdcard" ? same.some((row) => row.name.toLowerCase() === name.toLowerCase()) : same.some((row) => row.name === name);
  if (taken) return { ok: false, reason: "A file with this name exists." };
  if (target === "userdata" && same.length >= MAX_USERDATA_FILES) return { ok: false, reason: `The device holds at most ${MAX_USERDATA_FILES} files.` };
  return { ok: true, name };
}

/** Why a target cannot be chosen, or null when it can. The card is open until the device says it is absent. */
export function newFileTargets(mounted: boolean | undefined, unavailable: boolean): Record<NewTarget, string | null> {
  return { userdata: null, sdcard: unavailable ? "SD card unavailable." : mounted === false ? "No SD card." : null };
}

/** The part of a PID row New file reads. */
interface PidChoice {
  def: PidDefinition;
  loaded: boolean;
  selected: boolean;
}

/** The PIDs New file offers: every loaded one, with the ticked ones chosen (all of them when none is ticked). */
export function newFileCandidates(rows: readonly PidChoice[]): { defs: PidDefinition[]; preselected: Set<number> } {
  const loaded = rows.filter((row) => row.loaded);
  const ticked = loaded.filter((row) => row.selected);
  return { defs: loaded.map((row) => row.def), preselected: new Set((ticked.length > 0 ? ticked : loaded).map((row) => row.def.pid)) };
}

/** The definitions whose PID is chosen, in list order. */
export const pickDefinitions = (defs: readonly PidDefinition[], chosen: ReadonlySet<number>): PidDefinition[] => defs.filter((def) => chosen.has(def.pid));

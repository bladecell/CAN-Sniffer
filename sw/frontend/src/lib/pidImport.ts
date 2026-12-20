// Classifies the PIDs of a file against the PID set, and picks the ones to import. Pure, so it is unit-tested
// (pidImport.test.ts). Nothing here touches the device or the store.
import type { PidDefinition } from "./types";
import { samePidDefinition } from "./pidDefinition";
import { MAX_PID_NAME_LENGTH, validatePidDefinitionSet } from "./pidValidation";
import { isIdValidForMode, isLengthValidForPid, isModeValidForPid, isValidFormula, isValidHex } from "./pidInputRules";

/**
 * new: not in the set. changed: in the set and differs (or not loaded). identical: in the set, same properties.
 */
export type PidImportStatus = "new" | "changed" | "identical";

export interface PidImportItem {
  def: PidDefinition;
  status: PidImportStatus;
}

/** The part of a PID row the classification reads. */
export interface CurrentPid {
  def: PidDefinition;
  loaded: boolean;
}

/** Each file PID in file order, with its status against the current set. Matches by PID number. */
export function classifyPidImport(incoming: PidDefinition[], current: CurrentPid[]): PidImportItem[] {
  const byPid = new Map(current.map((row) => [row.def.pid, row]));
  return incoming.map((def) => {
    const row = byPid.get(def.pid);
    if (!row) return { def, status: "new" };
    const same = row.loaded && samePidDefinition(row.def, def);
    return { def, status: same ? "identical" : "changed" };
  });
}

/** The import summary: how many PIDs are added to the set and how many replace one in it. */
export function pidImportCounts(items: PidImportItem[]): { added: number; changed: number } {
  return {
    added: items.filter((item) => item.status === "new").length,
    changed: items.filter((item) => item.status === "changed").length,
  };
}

/** The definitions whose PID is chosen, in file order. */
export function chosenDefinitions(items: PidImportItem[], chosen: ReadonlySet<number>): PidDefinition[] {
  return items.filter((item) => chosen.has(item.def.pid)).map((item) => item.def);
}

const MAX_PID_DESCRIPTION_LENGTH = 256;

const hexOf = (value: number, pad = 2) => `0x${value.toString(16).toUpperCase().padStart(pad, "0")}`;

/** The first form rule a PID breaks, as a short field name, or null when the editor would accept it. */
export function pidImportProblem(def: PidDefinition): string | null {
  const pid = hexOf(def.pid, 2);
  const mode = hexOf(def.mode, 2);
  if (validatePidDefinitionSet([def])) return "values";
  if (!isValidHex(pid)) return "PID";
  // The firmware only caps these (pid_json.cpp), so the editor's charset rules do not apply to a file.
  if (!def.name || def.name.length > MAX_PID_NAME_LENGTH) return "name";
  if (def.description.length > MAX_PID_DESCRIPTION_LENGTH) return "description";
  if (!isModeValidForPid(pid, mode)) return "mode";
  if (!isLengthValidForPid(pid, def.length, mode)) return "length";
  if (!isIdValidForMode(mode, hexOf(def.id, 3))) return "id";
  if (!isValidFormula(mode, def.formula)) return "formula";
  return null;
}

/** Pure: the skipped PIDs as a toast line, at most three names. */
export function skippedNote(skipped: SkippedPid[]): string {
  if (skipped.length === 0) return "";
  const shown = skipped.slice(0, 3).map((s) => `${s.name} (${s.problem})`).join(", ");
  const more = skipped.length > 3 ? ` and ${skipped.length - 3} more` : "";
  return ` ${skipped.length} PID${skipped.length === 1 ? "" : "s"} skipped: ${shown}${more}.`;
}

export interface SkippedPid {
  name: string;
  problem: string;
}

/** Splits file PIDs into the ones the editor would accept and the skipped ones with the field that failed. */
export function splitValidPids(defs: PidDefinition[]): { valid: PidDefinition[]; skipped: SkippedPid[] } {
  const valid: PidDefinition[] = [];
  const skipped: SkippedPid[] = [];
  for (const def of defs) {
    const problem = pidImportProblem(def);
    if (problem) skipped.push({ name: def?.name ?? "?", problem });
    else valid.push(def);
  }
  return { valid, skipped };
}

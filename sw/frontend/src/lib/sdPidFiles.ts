// PID list files: parsing and writing. Pure, so it is unit-tested
// (sdPidFiles.test.ts). Files on the card are hostile input: every parse path returns a reason, never throws
// anything else.
import type { PidDefinition } from "./types";
import { normalizePidDefinition, serializePidDefinition } from "./pidDefinition";
import { MAX_PID_DEFINITIONS, validatePidDefinitionSet } from "./pidValidation";

/** The device accepts at most 64 KiB for a PID list (PUT /pid_def). Files are capped at the same size. */
export const MAX_PID_FILE_BYTES = 64 * 1024;

const pidHex = (pid: number) => `0x${pid.toString(16).toUpperCase().padStart(4, "0")}`;

/** A PID list file: a JSON array of PID objects. Throws an Error whose message is the reason it was refused. */
export function parsePidFile(text: string): PidDefinition[] {
  if (new TextEncoder().encode(text).byteLength > MAX_PID_FILE_BYTES) throw new Error("The file is larger than 64 KiB.");
  let raw: unknown;
  try {
    raw = JSON.parse(text);
  } catch {
    throw new Error("Not valid JSON.");
  }
  if (!Array.isArray(raw)) throw new Error("Not a PID list (a JSON array).");
  if (raw.length > MAX_PID_DEFINITIONS) throw new Error(`More than ${MAX_PID_DEFINITIONS} PIDs.`);

  const defs = raw.map((item, index) => {
    try {
      return normalizePidDefinition(item);
    } catch (e) {
      throw new Error(`PID ${index + 1}: ${e instanceof Error ? e.message : "invalid"}`);
    }
  });
  const problem = validatePidDefinitionSet(defs);
  if (problem) throw new Error(problem);

  const seen = new Set<number>();
  for (const def of defs) {
    if (seen.has(def.pid)) throw new Error(`Two PIDs share ${pidHex(def.pid)}.`);
    seen.add(def.pid);
  }
  return defs;
}

/** The file text for a PID list. Compact, so 256 PIDs stay under the 64 KiB cap. */
export function serializePidFile(defs: PidDefinition[]): string {
  return JSON.stringify(defs.map(serializePidDefinition));
}

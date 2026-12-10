import type { SdTreeNode } from "./types";

export interface SdEntry {
  name: string;
  dir: boolean;
  size: number;
}

const MAX_ENTRIES = 512;

/** Entries of a `GET /sd_card/tree/<path>?depth=0` reply: folders first, then by name. Hostile input is skipped, not trusted. */
export function parseListing(body: unknown): { entries: SdEntry[]; truncated: boolean } {
  const obj = typeof body === "object" && body !== null ? (body as Partial<SdTreeNode> & { truncated?: unknown }) : {};
  const out: SdEntry[] = [];
  for (const raw of (Array.isArray(obj.children) ? obj.children : []).slice(0, MAX_ENTRIES)) {
    if (typeof raw !== "object" || raw === null) continue;
    const dir = Array.isArray(raw.children);
    const name = typeof raw.name === "string" ? raw.name : typeof raw.path === "string" ? raw.path.replace(/\/+$/, "").split("/").pop() : "";
    if (!name || /[/\\]/.test(name)) continue;
    out.push({ name, dir, size: typeof raw.size === "number" && raw.size >= 0 ? raw.size : 0 });
  }
  out.sort((a, b) => Number(b.dir) - Number(a.dir) || a.name.localeCompare(b.name));
  return { entries: out, truncated: obj.truncated === true };
}

/** Card-relative path of an entry inside a folder (`parts` are the folder names from the card root). */
export const entryPath = (parts: string[], name: string): string => [...parts, name].join("/");

/** PUT /sd_card/file body cap (docs/api.md). */
export const SD_UPLOAD_MAX = 4 * 1024 * 1024;

/** Where an upload goes in the folder shown, and whether it replaces a file there. */
export function uploadPlan(parts: string[], entries: readonly SdEntry[], file: { name: string; size: number }): { path: string; overwrite: boolean } | { error: string } {
  const { name, size } = file;
  if (/[/\\\x00-\x1f]/.test(name) || name.startsWith(".") || name.length > 64) return { error: "Not a valid file name." };
  if (size <= 0) return { error: "The file is empty." };
  if (size > SD_UPLOAD_MAX) return { error: "The file is larger than 4 MiB." };
  const hit = entries.find((e) => e.name === name);
  if (hit?.dir) return { error: "A folder with this name exists." };
  return { path: entryPath(parts, name), overwrite: hit !== undefined };
}

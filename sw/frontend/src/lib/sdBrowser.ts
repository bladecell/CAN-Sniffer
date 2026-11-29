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

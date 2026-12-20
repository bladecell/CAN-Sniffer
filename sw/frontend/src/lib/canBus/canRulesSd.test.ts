import { describe, expect, test } from "bun:test";
import { createRulesSd, DIRTY_KEY } from "./canRulesSd";
import { exportRules } from "./canRulesIo";

const oldFile = exportRules([]);
const newFile = exportRules([{ id: "x", name: "n", formula: "", match: { id: 0x7e8, idMask: 0x7ff, ext: false, bytes: [] } }]);

function setup(card: { text: string | null; up: boolean }) {
  const mem = new Map<string, string>();
  const uploads: string[] = [];
  const storage = { getItem: (k: string) => mem.get(k) ?? null, setItem: (k: string, v: string) => void mem.set(k, v), removeItem: (k: string) => void mem.delete(k) };
  const api = {
    mkdir: async () => new Response("{}", { status: card.up ? 200 : 503 }),
    upload: async (f: Blob) => { uploads.push(await f.text()); return new Response("{}"); },
    download: async () => (card.text === null ? new Response("", { status: 404 }) : new Response(card.text)),
  };
  return { mem, uploads, sd: createRulesSd({ storage, api }) };
}
const flush = () => new Promise((r) => setTimeout(r, 0));

describe("rules SD sync", () => {
  test("an edit not yet written to the card survives a sync with an older file and is uploaded", async () => {
    const card = { text: oldFile, up: false };
    const { mem, uploads, sd } = setup(card);
    sd.write(newFile);
    await flush();
    expect(mem.get(DIRTY_KEY)).toBe("1");
    card.up = true;
    expect(await sd.pull(newFile, true)).toBeNull();
    await flush();
    expect(uploads).toEqual([newFile]);
    expect(mem.has(DIRTY_KEY)).toBe(false);
  });

  test("the flag survives a reload", async () => {
    const card = { text: oldFile, up: false };
    const a = setup(card);
    a.sd.write(newFile);
    await flush();
    const b = createRulesSd({ storage: { getItem: (k) => a.mem.get(k) ?? null, setItem: () => {}, removeItem: () => {} }, api: { mkdir: async () => new Response("{}"), upload: async () => new Response("{}"), download: async () => new Response(oldFile) } });
    expect(await b.pull(newFile, true)).toBeNull();
  });

  test("a synced copy adopts the card's file", async () => {
    const { sd } = setup({ text: newFile, up: true });
    expect(await sd.pull(oldFile, false)).toBe(newFile);
  });

  test("no file on the card: local rules are copied over", async () => {
    const { uploads, sd } = setup({ text: null, up: true });
    expect(await sd.pull(newFile, true)).toBeNull();
    await flush();
    expect(uploads).toEqual([newFile]);
  });

  test("a save while the download is pending ends up on the card, not the older snapshot", async () => {
    const mem = new Map<string, string>();
    const uploads: string[] = [];
    let release!: () => void;
    const gate = new Promise<void>((r) => { release = r; });
    const sd = createRulesSd({
      storage: { getItem: (k) => mem.get(k) ?? null, setItem: (k, v) => void mem.set(k, v), removeItem: (k) => void mem.delete(k) },
      api: {
        mkdir: async () => new Response("{}"),
        upload: async (f) => { uploads.push(await f.text()); return new Response("{}"); },
        download: async () => { await gate; return new Response(oldFile); },
      },
    });
    sd.write(oldFile);
    await flush();
    uploads.length = 0;
    const pulling = sd.pull(oldFile, true);
    sd.write(newFile);
    release();
    expect(await pulling).toBeNull();
    await flush();
    expect(uploads[uploads.length - 1]).toBe(newFile);
    expect(uploads).not.toContain(oldFile);
    expect(mem.has(DIRTY_KEY)).toBe(false);
  });
});

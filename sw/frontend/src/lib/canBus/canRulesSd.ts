// The SD copy of the rules. A local edit counts as unsynced (persisted flag) until a write to the card succeeds, and an unsynced copy wins over the card's file.
import { parseRules } from "./canRulesIo";

export const DIRTY_KEY = "can-sniffer.canRules.unsynced";

export interface RulesSdDeps {
  storage: { getItem(key: string): string | null; setItem(key: string, value: string): void; removeItem(key: string): void };
  api: { mkdir(): Promise<Response>; upload(file: Blob): Promise<Response>; download(): Promise<Response> };
}

export function createRulesSd({ storage, api }: RulesSdDeps) {
  const store = (fn: () => void) => { try { fn(); } catch { /* Storage blocked: the flag lasts for this page only. */ } };
  let unsynced = ((): boolean => { try { return storage.getItem(DIRTY_KEY) === "1"; } catch { return false; } })();
  let latest = 0;
  // One write at a time, in order.
  let queue: Promise<unknown> = Promise.resolve();

  /** Marks the rules unsynced and writes them; the mark clears only when this is the newest write and the card took it. */
  function write(text: string) {
    const mine = ++latest;
    unsynced = true;
    store(() => storage.setItem(DIRTY_KEY, "1"));
    queue = queue.then(async () => {
      try {
        const dir = await api.mkdir();
        if (!dir.ok) return;
        const up = await api.upload(new Blob([text]));
        if (!up.ok || mine !== latest) return;
        unsynced = false;
        store(() => storage.removeItem(DIRTY_KEY));
      } catch {
        // No card, busy or not signed in: stays unsynced, retried on the next sync.
      }
    });
  }

  /** Returns the card's rules text to adopt, or null to keep the local rules (also when they were just queued for the card). */
  async function pull(localText: string, hasLocal: boolean): Promise<string | null> {
    const seen = latest;
    try {
      const res = await api.download();
      // A save during the download is newer than `localText` and than the card's file, and is already queued.
      if (latest !== seen) return null;
      if (res.status === 404) {
        if (hasLocal || unsynced) write(localText);
        return null;
      }
      if (!res.ok) return null;
      const text = await res.text();
      if (!parseRules(text).ok) return null;
      if (unsynced) {
        write(localText);
        return null;
      }
      return text;
    } catch {
      return null;
    }
  }

  return { write, pull };
}

// The rules the user made. The SD card file (/config/rules/rules.json) is the shared copy; localStorage is this browser's cache. Import and export use the same format.
import { compileRules, RULE_CAP, type Rule, type RuleDraft } from "./canRules";
import { exportRules, parseRules } from "./canRulesIo";
import { firmwareApi } from "../firmwareApi.svelte";
import { RULES_FILE, SD_DIRS } from "../sdPaths";

const KEY = "can-sniffer.canRules";

export function newRuleId(): string {
  return `r${Date.now().toString(36)}${Math.random().toString(36).slice(2, 7)}`;
}

function loadRules(): Rule[] {
  try {
    const text = localStorage.getItem(KEY);
    if (text === null) return [];
    const parsed = parseRules(text);
    return parsed.ok ? parsed.rules.map((draft) => ({ id: newRuleId(), ...draft })) : [];
  } catch {
    // Storage blocked or unreadable: start with no rules.
    return [];
  }
}

// One write at a time, in order. A missing card or session only skips the SD copy; the browser copy still holds the rules.
let sdQueue: Promise<unknown> = Promise.resolve();
function writeSd(text: string) {
  sdQueue = sdQueue.then(async () => {
    try {
      const dir = await firmwareApi.createSdDirectory(SD_DIRS.rules);
      if (dir.ok) await firmwareApi.uploadSdFile(RULES_FILE, new Blob([text]));
    } catch {
      // No card, busy or not signed in.
    }
  });
}

function saveRules(rules: readonly Rule[]) {
  const text = exportRules(rules);
  try {
    localStorage.setItem(KEY, text);
  } catch {
    // Not saved (quota, private mode): the rules last for this page only.
  }
  writeSd(text);
}

export type SaveResult = { ok: true } | { ok: false; reason: string };

class RulesStore {
  list = $state.raw<Rule[]>(loadRules());
  /** Recompiled whenever the list changes; the capture model reads it per batch. */
  compiled = $derived(compileRules(this.list));

  private commit(next: Rule[]) {
    this.list = next;
    saveRules(next);
  }

  /** `id` lets the editor keep one stable row key from the first keystroke to the saved rule. */
  add(draft: RuleDraft, id: string = newRuleId()): SaveResult {
    if (this.list.length >= RULE_CAP) return { ok: false, reason: `At most ${RULE_CAP} rules` };
    this.commit([...this.list, { id, ...draft }]);
    return { ok: true };
  }

  update(id: string, draft: RuleDraft): SaveResult {
    if (!this.list.some((r) => r.id === id)) return { ok: false, reason: "That rule no longer exists" };
    this.commit(this.list.map((r) => (r.id === id ? { id, ...draft } : r)));
    return { ok: true };
  }

  /** Pauses or resumes a rule without touching the rest of it. */
  setEnabled(id: string, on: boolean) {
    this.commit(this.list.map((r) => {
      if (r.id !== id) return r;
      const { enabled: _old, ...rest } = r;
      return on ? rest : { ...rest, enabled: false };
    }));
  }

  remove(id: string) {
    this.commit(this.list.filter((r) => r.id !== id));
  }

  /** Replaces every rule (import). The caller has validated the drafts. */
  replaceAll(drafts: readonly RuleDraft[]) {
    this.commit(drafts.map((draft) => ({ id: newRuleId(), ...draft })));
  }

  /** Loads the SD file once the device answers: it wins over the browser copy. No file yet: the browser's rules are copied to the card. */
  async syncFromSd() {
    try {
      const res = await firmwareApi.downloadSdFile(RULES_FILE);
      if (res.status === 404) {
        if (this.list.length > 0) writeSd(exportRules(this.list));
        return;
      }
      if (!res.ok) return;
      const text = await res.text();
      const parsed = parseRules(text);
      if (!parsed.ok) return;
      this.list = parsed.rules.map((draft) => ({ id: newRuleId(), ...draft }));
      try {
        localStorage.setItem(KEY, text);
      } catch {
        // Cache only.
      }
    } catch {
      // No card, busy or not signed in: keep the browser copy.
    }
  }

  exportText(): string {
    return exportRules(this.list);
  }
}

export const rulesStore = new RulesStore();

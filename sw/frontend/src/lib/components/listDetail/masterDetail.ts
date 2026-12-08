import type { Snippet } from "svelte";

/** What MasterDetail hands a row to spread onto a ListRow. */
export interface RowCtl {
  selected: boolean;
  open: boolean;
  onpress: () => void;
  attrs: Record<string, string | boolean | undefined>;
  body: Snippet;
}

/** Wide screens mark the row shown in the detail pane (aria-current); the phone accordion marks the open one (aria-expanded). */
export function rowAttrs(phone: boolean, id: string, current: boolean, expanded: boolean, panelId: string): Record<string, string | boolean | undefined> {
  return phone ? { id, "aria-expanded": expanded, "aria-controls": expanded ? panelId : undefined } : { id, "aria-current": current };
}

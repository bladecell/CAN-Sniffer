export type RowTone = "accent" | "ok" | "warn" | "crit";

interface RowState {
  selected: boolean;
  compact?: boolean;
  dim?: boolean;
  phone?: boolean;
  open?: boolean;
}

/** Class list for a list row (rules in list.css). */
export const rowClass = ({ selected, compact = false, dim = false, phone = false, open = false }: RowState): string =>
  ["sb-row", selected && "sel", compact && "compact", dim && "off", phone && "phone", open && "open"].filter(Boolean).join(" ");

const toneColor: Record<RowTone, string> = { accent: "var(--accent)", ok: "var(--ok)", warn: "var(--warn)", crit: "var(--crit)" };

/** Bar colour: a colour the row carries (a PID or ID colour), else white (--text) until selected, then the row's tone. */
export const barColor = (selected: boolean, tone: RowTone = "accent", color?: string): string => color ?? (selected ? toneColor[tone] : "var(--text)");

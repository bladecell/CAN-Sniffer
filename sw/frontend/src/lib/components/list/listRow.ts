export type RowTone = "accent" | "ok" | "warn" | "crit";

interface RowState {
  selected: boolean;
  compact?: boolean;
  disabled?: boolean;
  phone?: boolean;
}

/** Class list for a list row (rules in list.css). */
export const rowClass = ({ selected, compact = false, disabled = false, phone = false }: RowState): string =>
  ["sb-row", selected && "sel", compact && "compact", disabled && "off", phone && "phone"].filter(Boolean).join(" ");

const toneColor: Record<RowTone, string> = { accent: "var(--accent)", ok: "var(--ok)", warn: "var(--warn)", crit: "var(--crit)" };

/** Bar colour: white (--text) until selected, then the row's tone. */
export const barColor = (selected: boolean, tone: RowTone = "accent"): string => (selected ? toneColor[tone] : "var(--text)");

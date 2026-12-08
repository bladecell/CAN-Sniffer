export type RowTone = "accent" | "ok" | "warn" | "crit";

interface RowState {
  selected: boolean;
  tone?: RowTone;
  compact?: boolean;
  disabled?: boolean;
}

/** Class list for a list row. The tone only shows while selected; accent is the default and needs no class. */
export const rowClass = ({ selected, tone = "accent", compact = false, disabled = false }: RowState): string =>
  ["lr", selected && "sel", selected && tone !== "accent" && `t-${tone}`, compact && "compact", disabled && "off"].filter(Boolean).join(" ");

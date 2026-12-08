/** Short "how this page works" hints for the sidebar tabs. Edit the copy here. */
export const SIDEBAR_HINTS = {
  pids: "Select a plot, then tick PIDs to chart them. With no plot selected, a tap selects one PID to edit. On a phone, swipe a card left to edit or right to remove. The bottom button edits or removes the selected PIDs. Built-in PIDs are always present and cannot be edited or removed.",
  replayPids: "The PIDs recorded in the open trip. Select a plot, then tick PIDs to chart them. Definitions cannot be edited here; go back to live for that.",
  changes: "Ticked changes are applied: they are written to the device and saved. Revert puts a PID back to the device's copy. On a phone, swipe left to apply a change, right to revert it.",
  replays: "Pick a trip recorded on the SD card to plot its PIDs and play it back. Leave this tab to go back to the live view.",
} as const;

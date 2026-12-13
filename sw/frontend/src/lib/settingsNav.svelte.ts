import type { GroupId } from "./settingsModel";

/** A request to open a Settings group from elsewhere in the app; Settings consumes it and clears it. */
export const settingsNav = $state<{ group: GroupId | null; target: string | null }>({ group: null, target: null });

/** Opens Settings at `group` and scrolls the element with id `target` into view. */
export function openSettings(group: GroupId, target: string | null = null) {
  settingsNav.group = group;
  settingsNav.target = target;
  window.location.hash = "settings";
}

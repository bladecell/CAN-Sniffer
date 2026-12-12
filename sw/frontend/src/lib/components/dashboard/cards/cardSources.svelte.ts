// Lifetimes for the data a card reads. Called from a card's setup; the cleanup runs when the card unmounts.
import { untrack } from "svelte";
import { connectionStore } from "$lib/connectionStore.svelte";
import { vehicleStore } from "$lib/vehicleStore.svelte";

/**
 * Runs `load` on mount and on each reconnect, and never while the device cannot answer. Reads inside `load` are not tracked.
 */
export function loadWhileMounted(load: () => unknown): void {
  $effect(() => {
    if (connectionStore.reachable) untrack(() => void load());
  });
}

/**
 * Sources for a card that shows PID values: the live stream stays on while the card is mounted,
 * the PID definitions (names, colours, ranges) and the OBD2 status (for "Polling off") are loaded.
 * The stream is not OBD polling: the dashboard never starts that.
 */
export function pidSources(): void {
  $effect(() => connectionStore.acquireStream());
  loadWhileMounted(() => {
    if (vehicleStore.pidDefinitions.length === 0) void vehicleStore.loadDefinitions();
    void vehicleStore.getObd2Status();
  });
}

<script lang="ts">
  import { untrack } from "svelte";
  import Switch from "$lib/components/Switch.svelte";
  import { connectionStore } from "$lib/connectionStore.svelte";
  import { vehicleStore } from "$lib/vehicleStore.svelte";
  import { recordingStore } from "$lib/recordingStore.svelte";
  import { settingsStore } from "$lib/settingsStore.svelte";
  import { GROUP, ROW, rowShown, type RowMeta } from "$lib/settingsModel";
  import type { RecorderTrigger } from "$lib/types";
  import SegControl from "./SegControl.svelte";
  import SettingRow from "./SettingRow.svelte";

  let { q }: { q: string } = $props();
  const show = (row: RowMeta) => rowShown(q, GROUP.recorder, row);
  // The stored auto poll (`system.auto_poll`): null until Settings has read it.
  const autoPoll = $derived(settingsStore.doc?.system.auto_poll ?? null);
  const rec = $derived(recordingStore.status);
  const online = $derived(connectionStore.reachable);
  // Trip controls need a loaded status and a device that answers.
  const tripsOff = $derived(!rec || !online);
  const TRIGGERS: readonly { value: RecorderTrigger; label: string }[] = [
    { value: "manual", label: "Manual" },
    { value: "auto", label: "Automatic" },
  ];

  // Applied by the firmware at once; the runtime state on the dashboard is re-read after the save.
  async function saveAutoPoll(on: boolean) {
    if (await settingsStore.save("system", { auto_poll: on }, false)) void vehicleStore.refreshObd2Status();
  }

  // Trip status is a device read: only while the device answers.
  $effect(() => {
    if (online) untrack(() => void recordingStore.refreshIfStale());
  });
</script>

<div class="st-sec">
  <h2>Polling</h2>
  <div class="st-list">
    {#if show(ROW.autoPoll)}
      <SettingRow title={ROW.autoPoll.title} hint="Keep polling the car and resume after ignition off/on." inline disabled={!online || autoPoll === null}>
        <Switch
          checked={autoPoll ?? false}
          disabled={!online || autoPoll === null || settingsStore.saving}
          aria-label={ROW.autoPoll.title}
          onchange={saveAutoPoll}
        />
      </SettingRow>
    {/if}
  </div>
</div>

{#if show(ROW.recTrigger) || show(ROW.recContinuous)}
  <div class="st-sec">
    <h2>Trips</h2>
    <div class="st-list">
      {#if show(ROW.recTrigger)}
        <SettingRow
          title={ROW.recTrigger.title}
          hint="Automatic starts a trip when the engine runs or the car moves, and stops it 60 s after both stop. Manual trips are never stopped automatically."
          disabled={tripsOff}
        >
          <SegControl
            label={ROW.recTrigger.title}
            options={TRIGGERS}
            value={rec?.trigger ?? "manual"}
            onChange={(v) => void recordingStore.saveSettings({ trigger: v })}
            disabled={tripsOff}
          />
        </SettingRow>
      {/if}
      {#if show(ROW.recContinuous)}
        <SettingRow
          title={ROW.recContinuous.title}
          hint="Keep polling while the bus is connected, so Automatic sees RPM and speed. Costs battery while parked."
          inline
          disabled={tripsOff}
        >
          <Switch
            checked={rec?.continuous_polling ?? false}
            disabled={tripsOff}
            aria-label={ROW.recContinuous.title}
            onchange={(on: boolean) => void recordingStore.saveSettings({ continuous_polling: on })}
          />
        </SettingRow>
      {/if}
    </div>
  </div>
{/if}

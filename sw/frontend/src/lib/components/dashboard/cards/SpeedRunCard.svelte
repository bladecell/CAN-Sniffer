<script lang="ts">
  import type { Card } from "$lib/dashboardModel";
  import { recordingStore } from "$lib/recordingStore.svelte";
  import { connectionStore } from "$lib/connectionStore.svelte";
  import SpeedRun from "$lib/components/recorder/SpeedRun.svelte";
  import { accelButton, runBlock } from "$lib/components/recorder/accelView";
  import { loadWhileMounted } from "./cardSources.svelte";

  let { card }: { card: Card } = $props();

  loadWhileMounted(async () => void recordingStore.refreshIfStale());
  const accel = $derived(recordingStore.status?.accel ?? null);
  const blocked = $derived(runBlock(connectionStore.reachable, recordingStore.tripsError !== "no-sd"));
  const run = $derived(accelButton(accel, connectionStore.reachable, blocked, recordingStore.accelBusy));
</script>

<div class="t">
  <span class="nm">0-100 km/h</span>
  {#if card.h >= 3 || (accel && accel.state !== "idle")}<SpeedRun {accel} {blocked} />{/if}
  <button type="button" class="btn" disabled={run.disabled} aria-busy={recordingStore.accelBusy} onclick={() => recordingStore.runAccel(run.active)}>
    {run.label}
  </button>
</div>

<style>
  .t {
    display: flex;
    flex-direction: column;
    gap: 8px;
    height: 100%;
    min-width: 0;
    padding: 8px 12px 10px;
    color: var(--text);
  }
  .t > .btn {
    margin-top: auto;
  }
  .nm {
    font-size: 0.8rem;
    font-weight: 700;
  }
</style>

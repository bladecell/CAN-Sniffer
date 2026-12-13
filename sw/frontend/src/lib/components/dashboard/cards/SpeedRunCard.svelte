<script lang="ts">
  import type { Card } from "$lib/dashboardModel";
  import { recordingStore } from "$lib/recordingStore.svelte";
  import { connectionStore } from "$lib/connectionStore.svelte";
  import Icon from "$lib/Icon.svelte";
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
  <div class="hd">
    <span class="nm">0-100 km/h</span>
    <button type="button" class="btn sm icon" title={run.label} aria-label={run.label} disabled={run.disabled} aria-busy={recordingStore.accelBusy} onclick={() => recordingStore.runAccel(run.active)}>
      <Icon name={run.active ? "square" : accel?.state === "idle" || !accel ? "play" : "reload"} size={20} />
    </button>
  </div>
  <div class="body"><SpeedRun {accel} {blocked} /></div>
</div>

<style>
  .t {
    display: flex;
    flex-direction: column;
    gap: 6px;
    height: 100%;
    min-width: 0;
    padding: 8px 12px 16px;
    color: var(--text);
    container-type: size;
    overflow: hidden;
  }
  /* Small card heights (3 rows is 192 px): tighten the body so nothing is cut off. */
  @container (max-height: 215px) {
    .hd {
      margin-bottom: -4px;
    }
    .body :global(.sr) {
      gap: 4px;
    }
    .body :global(.sr-rest) {
      display: none;
    }
    .body :global(.sr-bar i) {
      height: 14px;
    }
    .body :global(.sr-v) {
      font-size: clamp(1.1rem, 8cqi, 1.5rem);
    }
  }
  .body {
    display: grid;
    flex: 1;
    min-width: 0;
  }
  .hd {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    min-width: 0;
  }
  .nm {
    font-size: 0.8rem;
    font-weight: 700;
  }
</style>

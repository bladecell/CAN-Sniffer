<script lang="ts">
  import { ApiError } from "$lib/api";
  import { alertStore } from "$lib/alertStore.svelte";
  import { recordingStore } from "$lib/recordingStore.svelte";
  import Icon from "$lib/Icon.svelte";
  import { accelErrorText, accelView } from "./accelView";

  interface Props {
    online: boolean;
  }

  let { online }: Props = $props();

  const view = $derived(accelView(recordingStore.status?.accel ?? null, online));

  async function arm() {
    try {
      await recordingStore.armAccel();
    } catch (e) {
      alertStore.add(accelErrorText(e instanceof ApiError ? e.code : undefined), "error");
    }
  }

  async function disarm() {
    try {
      await recordingStore.disarmAccel();
    } catch {
      alertStore.add("Could not cancel the timer.", "error");
    }
  }
</script>

<section class="card rv-accel" aria-labelledby="accel-title">
  <div class="rv-accel-main">
    <h2 id="accel-title">0-100 km/h</h2>
    <p class="rv-status" role="status">
      {#if view.icon}<Icon name={view.icon} size={16} class="rv-t-{view.tone}" />{/if}
      {view.headline}
    </p>
    {#if view.details.length}
      <p class="rv-muted rv-num">
        {#each view.details as detail, i (i)}
          <span>{detail}</span>
        {/each}
      </p>
    {/if}
  </div>
  <div class="rv-acts">
    {#if view.button === "cancel"}
      <button type="button" class="btn" disabled={view.buttonDisabled || recordingStore.accelBusy} onclick={disarm}>{view.buttonLabel}</button>
    {:else}
      <button type="button" class="btn pri" disabled={view.buttonDisabled || recordingStore.accelBusy} onclick={arm}>{view.buttonLabel}</button>
    {/if}
  </div>
</section>

<style>
  .rv-accel {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    justify-content: space-between;
    gap: 12px 20px;
  }
  .rv-accel-main {
    display: grid;
    gap: 4px;
    min-width: 0;
  }
  .rv-accel-main h2 {
    margin: 0;
  }
  .rv-accel-main p {
    margin: 0;
  }
  .rv-accel-main .rv-muted {
    display: flex;
    flex-wrap: wrap;
    gap: 2px 14px;
  }
</style>

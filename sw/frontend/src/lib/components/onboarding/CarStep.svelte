<script lang="ts">
  import { onMount } from "svelte";
  import Icon from "$lib/Icon.svelte";
  import { parseJsonResponse } from "$lib/api";
  import { sanitizeVoltage } from "$lib/carBattery";
  import { firmwareApi } from "$lib/firmwareApi.svelte";
  import { parseCanBusStatus } from "$lib/guards";
  import { vehicleStore } from "$lib/vehicleStore.svelte";

  let { onNext, onBack }: { onNext: () => void; onBack: () => void } = $props();

  let status = $state<"checking" | "connected" | "silent" | "error">("checking");

  async function check() {
    status = "checking";
    try {
      const can = parseCanBusStatus(await parseJsonResponse<unknown>(await firmwareApi.canBus()));
      status = can.bus_connected ? "connected" : "silent";
    } catch {
      status = "error";
      return;
    }
    void vehicleStore.requestSystem();
    // A standard OBD request, sent only when the car answers.
    if (status === "connected") void vehicleStore.requestVin();
  }
  onMount(() => void check());

  const volts = $derived(sanitizeVoltage(vehicleStore.system.battery_voltage));
</script>

<h1 tabindex="-1" {@attach (el) => el.focus()}>Car</h1>

<div role="status">
  {#if status === "checking"}
    <span class="chip">Checking…</span>
  {:else if status === "connected"}
    <span class="chip c-ok"><Icon name="circle-check" size={14} />Car connected</span>
  {:else if status === "silent"}
    <span class="chip c-warn"><Icon name="triangle-exclamation" size={14} />No data from the car</span>
  {:else}
    <span class="chip c-crit"><Icon name="circle-xmark" size={14} />No answer from the device</span>
  {/if}
</div>

{#if status === "connected"}
  <dl class="ob-facts">
    <div><dt>VIN</dt><dd>{vehicleStore.vin || "-"}</dd></div>
    <div><dt>Battery</dt><dd>{volts === null ? "-" : `${volts.toFixed(1)} V`}</dd></div>
  </dl>
{:else if status === "silent"}
  <p>Turn the ignition on, then check again.</p>
{/if}

<div class="ob-actions">
  <button type="button" class="btn ob-lead" onclick={onBack}>Back</button>
  {#if status === "silent" || status === "error"}
    <button type="button" class="btn" onclick={check}>Check again</button>
  {/if}
  <button type="button" class="btn pri" onclick={onNext}>Continue</button>
</div>

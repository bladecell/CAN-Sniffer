<script lang="ts">
  import type { AccelStatus } from "$lib/types";
  import Icon from "$lib/Icon.svelte";
  import { accelReadout, accelStatus, barFill } from "./accelView";

  interface Props {
    accel: AccelStatus | null;
    /** Why a run cannot start now, or null. */
    blocked: string | null;
  }

  let { accel, blocked }: Props = $props();

  const line = $derived(accelStatus(accel, blocked));
  const readout = $derived(accelReadout(accel));
  const fill = $derived(barFill(readout.speed));
  // Bar colour follows the run: accent while it runs, ok when done, critical when aborted.
  const bar = $derived(accel?.state === "done" ? "ok" : accel?.state === "aborted" ? "bad" : "");
  const pulse = $derived(accel?.state === "armed");
</script>

<div class="sr">
  <p class="sr-status" class:t-acc={line.tone === "acc"} class:rv-t-ok={line.tone === "ok"} class:rv-t-warn={line.tone === "warn"} class:rv-t-crit={line.tone === "crit"} class:rv-t-muted={line.tone === "muted"} role="status">
    {#if line.icon}<Icon name={line.icon} size={20} />{/if}
    <span>{line.text}</span>
    {#if line.rest}<span class="sr-rest">{line.rest}</span>{/if}
  </p>
  <div class="sr-nums">
    <span class="sr-v rv-num">{readout.speed}<small> km/h</small></span>
    <span class="sr-v rv-num">{(readout.ms / 1000).toFixed(2)}<small> s</small></span>
  </div>
  <div class="sr-bar {bar}" class:pulse role="progressbar" aria-label="Speed" aria-valuemin={0} aria-valuemax={100} aria-valuenow={readout.speed}>
    {#each fill as f, i (i)}
      <i><s style="width: {f * 100}%"></s></i>
    {/each}
  </div>
  <div class="sr-ticks" aria-hidden="true"><span>0</span><span>50</span><span>100 km/h</span></div>
</div>

<style>
  .sr {
    display: grid;
    gap: 8px;
    min-width: 0;
  }
  .sr-status {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    gap: 2px 8px;
    font-size: 1rem;
    font-weight: 800;
  }
  .sr-rest {
    font-weight: 500;
    color: var(--muted);
  }
  .t-acc {
    color: var(--accent-text);
  }
  .sr-nums {
    display: flex;
    justify-content: space-between;
    align-items: end;
    gap: 12px;
  }
  .sr-nums > span:last-child {
    text-align: right;
  }
  .sr-v {
    font-size: 2rem;
    font-weight: 800;
    line-height: 1.05;
    letter-spacing: -0.02em;
  }
  .sr-v small {
    margin-left: 2px;
    font-size: 0.9rem;
    font-weight: 700;
    letter-spacing: 0;
    color: var(--muted);
  }
  .sr-bar {
    display: grid;
    grid-template-columns: repeat(10, minmax(0, 1fr));
    gap: 4px;
  }
  .sr-bar i {
    position: relative;
    display: block;
    height: 24px;
    border-radius: var(--r-xs);
    background: var(--ctl);
    overflow: hidden;
  }
  .sr-bar s {
    position: absolute;
    inset: 0 auto 0 0;
    border-radius: var(--r-xs);
    background: var(--accent);
  }
  .sr-bar.ok s {
    background: var(--ok);
  }
  .sr-bar.bad s {
    background: var(--crit-solid);
  }
  .sr-ticks {
    display: flex;
    justify-content: space-between;
    font-size: 0.8rem;
    color: var(--muted);
    font-variant-numeric: tabular-nums;
  }
  @media (prefers-reduced-motion: no-preference) {
    .sr-bar.pulse {
      animation: sr-pulse 1.4s ease-in-out infinite;
    }
    @keyframes sr-pulse {
      50% {
        opacity: 0.35;
      }
    }
  }
</style>

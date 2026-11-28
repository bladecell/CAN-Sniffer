<script lang="ts">
  import type { Card } from "$lib/dashboardModel";

  interface Props {
    card: Card;
    name: string;
    /** Word under the name: On, Off, Recording, Stopping, Error, No data. */
    word: string;
    on: boolean;
    /** Disabled when set: the one-line reason. */
    reason: string | null;
    /** A second line for a warning or an error from the device. */
    note?: string | null;
    /** Large live figure, shown from 3 rows: PIDs/s, or elapsed time. Null when there is none. */
    readout?: { value: string; unit: string | null } | null;
    onToggle: () => void;
  }

  let { card, name, word, on, reason, note = null, readout = null, onToggle }: Props = $props();
  const disabled = $derived(reason !== null);
  const labels = $derived(card.style === "button" ? ["Stop", "Start"] : ["Off", "On"]);
  const pick = (next: boolean) => next !== on && onToggle();
</script>

<div class="t" class:disabled>
  <div class="hd">
    <span class="nm">{name}</span>
    {#if reason}
      <span class="st why" id="{card.id}-reason" title={reason}>{reason}</span>
    {:else if (word !== "On" && word !== "Off") || note}
      {@const text = note ? `${word} ${note}` : word}
      <span class="st wd" title={text}>{text}</span>
    {/if}
  </div>
  <div class="seg eq" role="group" aria-label={name} aria-describedby={reason ? `${card.id}-reason` : undefined}>
    <button type="button" aria-pressed={!on} {disabled} onclick={() => pick(false)}>{labels[0]}</button>
    <button type="button" aria-pressed={on} {disabled} onclick={() => pick(true)}>{labels[1]}</button>
  </div>
  {#if readout && card.h >= 3}
    <div class="big"><span class="dv">{readout.value}</span>{#if readout.unit}<span class="u">{readout.unit}</span>{/if}</div>
  {/if}
</div>

<style>
  /* The content block sits in the middle of the card, so the switch is vertically centred. */
  .t {
    display: flex;
    flex-direction: column;
    justify-content: center;
    gap: 8px;
    height: 100%;
    min-width: 0;
    padding: 12px 16px;
    color: var(--text);
  }
  .nm {
    flex: 0 0 auto;
    max-width: 60%;
    min-width: 0;
    overflow: hidden;
    text-overflow: ellipsis;
    white-space: nowrap;
    font-size: 0.8rem;
    font-weight: 700;
  }
  .big {
    display: flex;
    flex-wrap: wrap;
    align-items: baseline;
    gap: 2px 6px;
    min-width: 0;
  }
  .dv {
    font-size: 1.6rem;
    font-weight: 800;
    line-height: 1.1;
    font-variant-numeric: tabular-nums;
  }
  .u {
    color: var(--muted);
    font-size: 0.8rem;
    font-weight: 700;
  }
  .wd {
    font-size: 0.78rem;
    font-weight: 700;
  }
  .t.disabled .nm,
  .t.disabled .wd {
    color: var(--muted);
  }
  .hd {
    display: flex;
    align-items: baseline;
    justify-content: space-between;
    gap: 8px;
    min-width: 0;
    height: 1.2rem;
    line-height: 1.2rem;
  }
  .st {
    flex: 0 1 auto;
    min-width: 0;
    overflow: hidden;
    text-overflow: ellipsis;
    white-space: nowrap;
    text-align: right;
  }
  .why {
    color: var(--muted);
    font-size: 0.78rem;
    font-weight: 600;
    text-overflow: ellipsis;
    white-space: nowrap;
  }
</style>

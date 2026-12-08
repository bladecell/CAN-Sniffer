<script lang="ts">
  import ListGroup from "$lib/components/list/ListGroup.svelte";
  import ListRow from "$lib/components/list/ListRow.svelte";
  import Icon from "$lib/Icon.svelte";
  import StateNote from "$lib/components/listDetail/StateNote.svelte";
  import SidebarHint from "$lib/components/telemetry/SidebarHint.svelte";
  import type { IdRow } from "$lib/canBus/canBusStore.svelte";
  import { activeLimitMs } from "$lib/canBus/canModel";
  import { formatId, idColorIndex, idSub, isEcuId } from "$lib/canBus/canIds";
  import { hzText } from "$lib/canBus/canFormat";

  interface Props {
    ids: IdRow[];
    now: number;
    selected: number | null;
    onselect: (key: number) => void;
    ondetails: (key: number) => void;
  }

  let { ids, now, selected, onselect, ondetails }: Props = $props();

  let text = $state("");
  let ecuOnly = $state(false);
  const needle = $derived(text.replace(/\s/g, "").toUpperCase());
  const shown = $derived(ids.filter((r) => (!needle || formatId(r.id, r.ext).includes(needle)) && (!ecuOnly || isEcuId(r.id, r.ext))));
  const isActive = (r: IdRow) => now - r.seenMs < activeLimitMs(r.gapMs);
  const active = $derived(shown.filter(isActive));
  const silent = $derived(shown.filter((r) => !isActive(r)));
  const silentTotal = $derived(ids.filter((r) => !isActive(r)).length);
</script>

<div class="cl">
  <div class="cl-top">
    <div>
      <div class="h-hint"><h2>IDs</h2><SidebarHint inline label="About the ID list" text="Every CAN ID seen on the bus. ECU IDs (OBD responses, 7E8-7EF and 18DAF1xx) carry an ECU tag and show the request ID. Active IDs are listed first; IDs that stopped sending move to Silent. Click selects an ID and highlights its frames, double-click or Details opens its byte view." /></div>
      <p class="muted">{ids.length} seen · {silentTotal} silent. Click selects, double-click opens details.</p>
    </div>
    <button class="btn sm" disabled={selected === null} onclick={() => selected !== null && ondetails(selected)}>Details</button>
  </div>
  <div class="cl-filter">
    <input class="in mono" placeholder="Filter, e.g. 7E8" aria-label="Filter IDs" bind:value={text} />
    <div class="seg sm" role="group" aria-label="Show">
      <button type="button" aria-pressed={!ecuOnly} onclick={() => (ecuOnly = false)}>All</button>
      <button type="button" aria-pressed={ecuOnly} onclick={() => (ecuOnly = true)}><Icon name="microchip" size={16} />ECU</button>
    </div>
  </div>

  <div class="cl-list">
    {#if ids.length === 0}
      <StateNote title="No frames yet" />
    {:else if shown.length === 0}
      <StateNote title="No ID matches" />
    {/if}

    {#if active.length > 0}
      <ListGroup title="Active" count={active.length}>
        {#each active as r (r.key)}
          {@render idRow(r)}
        {/each}
      </ListGroup>
    {/if}

    {#if silent.length > 0}
      <ListGroup title="Silent" count={silent.length}>
        {#each silent as r (r.key)}
          {@render idRow(r, true)}
        {/each}
      </ListGroup>
    {/if}
  </div>
</div>

{#snippet idRow(r: IdRow, quiet = false)}
  <ListRow
    compact
    mono
    dim={quiet}
    title={formatId(r.id, r.ext)}
    sub={idSub(r.id, r.ext, r.name)}
    color="var(--c{idColorIndex(r.key)})"
    selected={selected === r.key}
    onpress={() => onselect(r.key)}
    ondblclick={() => ondetails(r.key)}
  >
    {#snippet tags()}
      {#if isEcuId(r.id, r.ext)}<span class="chip"><Icon name="microchip" size={14} />ECU</span>{/if}
    {/snippet}
    {#snippet value()}<span class="sb-val">{quiet ? "silent" : hzText(r.gapMs > 1000 ? 1000 / r.gapMs : r.hz)}</span>{/snippet}
  </ListRow>
{/snippet}

<style>
  .cl {
    display: grid;
    gap: 12px;
    min-width: 0;
  }
  .cl-top {
    display: flex;
    align-items: flex-start;
    justify-content: space-between;
    gap: 10px;
  }
  .cl-top h2 {
    margin: 0;
  }
  .cl-top p {
    margin: 2px 0 0;
    font-size: 0.88rem;
  }
  .cl-filter {
    display: flex;
    gap: 8px;
    align-items: center;
  }
  .cl-filter .in {
    flex: 1;
    min-width: 0;
  }
  .cl-list {
    display: grid;
    gap: 6px;
    align-content: start;
    max-height: min(56vh, 520px);
    overflow: auto;
    padding-right: 2px;
  }
</style>

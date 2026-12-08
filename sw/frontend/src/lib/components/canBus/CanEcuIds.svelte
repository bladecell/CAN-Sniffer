<script lang="ts">
  import SidebarHint from "$lib/components/telemetry/SidebarHint.svelte";
  import ListGroup from "$lib/components/list/ListGroup.svelte";
  import ListRow from "$lib/components/list/ListRow.svelte";
  import StateNote from "$lib/components/listDetail/StateNote.svelte";
  import type { EcuRow } from "$lib/canBus/canModel";
  import { ageText, hzText } from "$lib/canBus/canFormat";
  import { formatId } from "$lib/canBus/canIds";

  interface Props {
    ecus: EcuRow[];
    now: number;
  }

  let { ecus, now }: Props = $props();
</script>

<div class="ce">
  <div>
    <div class="h-hint"><h2>ECU IDs</h2><SidebarHint inline label="About ECU IDs" text="Lists IDs that answer on the OBD response pattern (7E8-7EF, 18DAF1xx), with the request ID each one replies to. Passive: this tab sends nothing." /></div>
    <p class="muted">IDs that answer on the OBD response pattern (7E8-7EF, 18DAF1xx). Passive: nothing is sent.</p>
  </div>

  {#if ecus.length === 0}
    <StateNote title="No OBD responses yet">Silent ECUs leave this list after a minute.</StateNote>
  {:else}
    <ListGroup title="Answering" count={ecus.length}>
      {#each ecus as e (`${e.ext}-${e.id}`)}
        <ListRow mono title={formatId(e.id, e.ext)} sub="request {formatId(e.request, e.ext)}">
          {#snippet value()}<span class="sb-val"><span class="v">{hzText(e.hz)}</span><span class="u">DLC {e.dlc} · {ageText(e.seenMs, now)}</span></span>{/snippet}
        </ListRow>
      {/each}
    </ListGroup>
  {/if}
</div>

<style>
  .ce {
    display: grid;
    gap: 12px;
    min-width: 0;
  }
  .ce h2 {
    margin: 0;
  }
  .ce p {
    margin: 2px 12px 0 0;
    font-size: 0.88rem;
  }
</style>

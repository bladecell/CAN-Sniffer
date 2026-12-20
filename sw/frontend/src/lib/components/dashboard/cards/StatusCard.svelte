<script lang="ts">
  import { untrack } from "svelte";
  import type { Card, StatusItemKey } from "$lib/dashboardModel";
  import { auth } from "$lib/auth.svelte";
  import { connectionStore } from "$lib/connectionStore.svelte";
  import { settingsStore } from "$lib/settingsStore.svelte";
  import { sdCardStore } from "$lib/sdCardStore.svelte";
  import { vehicleStore } from "$lib/vehicleStore.svelte";
  import { statusItems, worstLevel } from "$lib/dashboardCardView";
  import { statusVisible } from "$lib/dashboardCardLayout";
  import { sdView } from "$lib/settingsModel";
  import { loadWhileMounted } from "./cardSources.svelte";
  import CardTitle from "./CardTitle.svelte";

  let { card }: { card: Card } = $props();

  loadWhileMounted(() => vehicleStore.requestSystem());
  // The bus bitrate is the one detail that comes from GET /can_bus, not from the WebSocket frame.
  loadWhileMounted(() => vehicleStore.getCanStatus());

  // Card space comes from GET /sd_card/info. A busy card (503) or a failed read leaves the detail out.
  loadWhileMounted(() => vehicleStore.requestSDInfo());
  const sdDetail = $derived.by(() => {
    const v = vehicleStore.sdInfo ? sdView(vehicleStore.sdInfo) : null;
    return v?.kind === "ok" ? `${v.usedGb} / ${v.totalGb} GB` : undefined;
  });

  // The Wi-Fi settings are gated: read them once the session is open, never before.
  $effect(() => {
    if (connectionStore.reachable && auth.canUseGated) untrack(() => void settingsStore.ensure());
  });

  const items = $derived(
    statusItems({
      canState: connectionStore.connected ? connectionStore.wsCanStatus.state : null,
      canBitrate: vehicleStore.canStatus?.bitrate ?? null,
      systemRead: vehicleStore.systemRead,
      sdCardDetected: vehicleStore.system.sd_card_detected,
      sdUnavailable: sdCardStore.unavailable,
      sdDetail,
      heapFree: vehicleStore.system.heap_free,
      heapMinFree: vehicleStore.system.heap_min_free,
      uptimeS: vehicleStore.system.uptime_s,
      withWifi: card.style === "list" || card.h >= 3,
      locked: !auth.canUseGated,
      wifi: settingsStore.doc?.wifi ?? null,
    }),
  );

  // Check, warning triangle and critical circle, so the tone never rests on colour alone.
  const TONE_PATH = {
    ok: "M12 2a10 10 0 1 0 0 20 10 10 0 0 0 0-20zm-1.2 14.4-4-4 1.4-1.4 2.6 2.6 5.6-5.6 1.4 1.4z",
    warn: "M12 3 22 20H2zm-1 6v5h2V9zm0 7v2h2v-2z",
    crit: "M12 2a10 10 0 1 0 0 20 10 10 0 0 0 0-20zm-1 5h2v6h-2zm0 8h2v2h-2z",
  } as const;
  // Rows the card's settings switched off are left out before the fit, so the rest fill the space.
  const offered = $derived(items.filter((i) => !card.hidden?.includes(i.key as StatusItemKey)));
  const worst = $derived(worstLevel(offered.map((i) => i.level)));
  const visible = $derived(statusVisible(offered.length, card.w, card.h, card.style));
  const shown = $derived(offered.slice(0, visible.shown));
</script>

<div class="s">
  <CardTitle name="Status" level={worst} warnWord="Warning" iconOnly={card.w < 4} />

  {#if card.style === "list"}
    <ul class="rows">
      {#each shown as it (it.key)}
        <li class:muted={it.muted}>
          <span class="ico">
            {#if it.tone}<svg class="ti {it.tone}" viewBox="0 0 24 24" aria-hidden="true"><path d={TONE_PATH[it.tone]} /></svg>{/if}
          </span>
          <span class="lb">{it.label}</span>
          <b class="vl {it.tone ?? ''}">{it.value}</b>
          {#if card.w >= 5 && it.detail}<span class="sd">{it.detail}</span>{/if}
        </li>
      {/each}
      {#if visible.more > 0}<li class="more">+{visible.more} more</li>{/if}
    </ul>
  {:else}
    <ul class="chips" style:--cols={card.w >= 6 ? 3 : 2}>
      {#each shown as it (it.key)}
        <li class:muted={it.muted}>
          <span class="lb">{it.label}</span>
          <span class="chip c-{it.tone ?? 'plain'}">
            {#if it.tone}<svg class="ti" viewBox="0 0 24 24" aria-hidden="true"><path d={TONE_PATH[it.tone]} /></svg>{/if}
            <span class="ct">{it.value}</span>
          </span>
          {#if card.h >= 4 && it.detail}<em>{it.detail}</em>{/if}
        </li>
      {/each}
      {#if visible.more > 0}<li class="more">+{visible.more} more</li>{/if}
    </ul>
  {/if}
</div>

<style>
  .s {
    display: flex;
    flex-direction: column;
    gap: 6px;
    height: 100%;
    min-width: 0;
    padding: 8px 12px 10px;
    color: var(--text);
  }
  .more {
    align-self: center;
    color: var(--muted);
    font-size: 0.78rem;
    font-weight: 700;
  }
  .ti {
    display: inline-block;
    flex: none;
    width: 1em;
    height: 1em;
    fill: currentColor;
  }
  .ti.ok,
  .vl.ok {
    color: var(--ok);
  }
  .ti.warn,
  .vl.warn {
    color: var(--warn);
  }
  .ti.crit,
  .vl.crit {
    color: var(--crit);
  }
  .lb {
    overflow: hidden;
    color: var(--muted);
    font-size: 0.74rem;
    font-weight: 700;
    line-height: 1.2;
    text-overflow: ellipsis;
    white-space: nowrap;
  }

  /* Chip grid: a label, then a pill tinted by the level (the mockup chip, not the whole cell). */
  .chips {
    display: grid;
    grid-template-columns: repeat(var(--cols, 2), minmax(0, 1fr));
    flex: 1;
    grid-auto-rows: min-content;
    align-content: start;
    gap: 6px 10px;
    min-height: 0;
    margin: 0;
    padding: 0;
    overflow: hidden;
    list-style: none;
  }
  .chips li {
    display: flex;
    flex-direction: column;
    gap: 2px;
    min-width: 0;
  }
  .chips li.more {
    align-self: center;
    grid-column: 1 / -1;
  }
  .chip {
    align-self: flex-start;
    max-width: 100%;
  }
  .chip .ct {
    min-width: 0;
    overflow: hidden;
    text-overflow: ellipsis;
  }
  .chips em {
    overflow: hidden;
    color: var(--muted);
    font-size: 0.74rem;
    font-style: normal;
    font-weight: 600;
    line-height: 1.2;
    text-overflow: ellipsis;
    white-space: nowrap;
  }
  .chips li.muted .chip {
    color: var(--muted);
    font-weight: 600;
  }

  /* List: icon, label, value and, from 5 columns, the detail. Dividers between rows, as the mockup. */
  .rows {
    display: grid;
    flex: 1;
    align-content: start;
    min-height: 0;
    margin: 0;
    padding: 0;
    overflow: hidden;
    list-style: none;
  }
  .rows li {
    display: flex;
    align-items: center;
    gap: 8px;
    min-width: 0;
    min-height: 32px;
    font-size: 0.88rem;
    border-top: 1px solid var(--hair);
  }
  .rows li:first-child {
    border-top: 0;
  }
  .rows li.more {
    display: block;
    min-height: 0;
    padding-left: 2px;
    border-top: 0;
  }
  .rows .ico {
    display: grid;
    flex: none;
    place-items: center;
    width: 14px;
    height: 14px;
  }
  .rows .ti {
    width: 1.15em;
    height: 1.15em;
  }
  .rows .lb {
    flex: 1;
    font-size: 0.88rem;
  }
  .rows .vl {
    min-width: 0;
    max-width: 46%;
    overflow: hidden;
    font-weight: 800;
    font-variant-numeric: tabular-nums;
    text-overflow: ellipsis;
    white-space: nowrap;
  }
  .rows li.muted .vl {
    color: var(--muted);
    font-weight: 600;
  }
  .rows .sd {
    flex: none;
    width: 104px;
    overflow: hidden;
    color: var(--muted);
    font-size: 0.78rem;
    font-weight: 600;
    text-align: right;
    text-overflow: ellipsis;
    white-space: nowrap;
  }
</style>

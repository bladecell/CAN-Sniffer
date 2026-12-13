<script module lang="ts">
  export type TableColumn = { key: string; label: string; w?: string; num?: boolean };
</script>

<script lang="ts">
  import type { Snippet } from "svelte";

  // The one table of the app. It owns the <table>, colgroup and header; rows come from the caller as <tr>/<td>.
  // "rows": separated rounded rows on --row (CAN frames). "rules": flat rows split by hairlines (stats).

  interface Props {
    columns: TableColumn[];
    variant?: "rows" | "rules";
    caption?: string;
    hideHead?: boolean;
    minWidth?: string;
    children: Snippet;
  }

  let { columns, variant = "rows", caption, hideHead = false, minWidth, children }: Props = $props();
</script>

<table class="tbl {variant}" style:min-width={minWidth}>
  {#if caption}<caption class="sr-only">{caption}</caption>{/if}
  <colgroup>
    {#each columns as c (c.key)}<col style:width={c.w} />{/each}
  </colgroup>
  <thead class:sr-only={hideHead}>
    <tr>
      {#each columns as c (c.key)}<th scope="col" class:num={c.num}>{c.label}</th>{/each}
    </tr>
  </thead>
  <tbody>{@render children()}</tbody>
</table>

<style>
  .tbl {
    width: 100%;
    table-layout: fixed;
    font-variant-numeric: tabular-nums;
    background: transparent;
  }
  .sr-only {
    position: absolute;
    width: 1px;
    height: 1px;
    overflow: hidden;
    clip-path: inset(50%);
    white-space: nowrap;
  }
  .tbl :global(thead),
  .tbl :global(tbody) {
    background: transparent;
  }

  .rows {
    border-collapse: separate;
    border-spacing: 0 4px;
    font-size: 0.92rem;
  }
  .rows :global(td) {
    padding: 9px 12px;
    background: var(--row);
    white-space: nowrap;
  }
  .rows :global(td:first-child) {
    border-radius: var(--r-ctl) 0 0 var(--r-ctl);
    position: relative;
  }
  .rows :global(td:last-child) {
    border-radius: 0 var(--r-ctl) var(--r-ctl) 0;
  }
  .rows :global(tbody tr:hover td) {
    background: var(--hov);
  }

  .rules {
    border-collapse: collapse;
  }
  .rules th {
    padding: 10px 6px 10px 0;
    text-align: left;
    color: var(--muted);
    font-weight: 700;
    font-size: 0.85rem;
    white-space: nowrap;
    background: transparent;
  }
  .rules th.num {
    text-align: right;
  }
  .rules :global(td) {
    padding: 8px 6px 8px 0;
    border-top: 1px solid var(--hair);
    background: transparent;
    white-space: nowrap;
  }
</style>

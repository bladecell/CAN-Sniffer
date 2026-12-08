<script lang="ts">
  import type { Snippet } from "svelte";
  import { slide } from "svelte/transition";
  import Icon from "$lib/Icon.svelte";
  import { accordion } from "../accordion";
  import "./list.css";

  /** A titled group of rows: header with icon and count, then the list. `collapsible` adds a chevron toggle. */
  interface Props {
    title: string;
    /** Accessible name of the list. Defaults to the title. */
    label?: string;
    icon?: string;
    count?: number;
    collapsible?: boolean;
    open?: boolean;
    children: Snippet;
  }

  let { title, label = title, icon, count, collapsible = false, open = $bindable(true), children }: Props = $props();
  const id = $props.id();
</script>

<section class="lg">
  {#if collapsible}
    <button type="button" class="lg-head" aria-expanded={open} aria-controls="lg-{id}" onclick={() => (open = !open)}>
      <span class="lg-chev"><Icon name="chevron-down" size={18} /></span>
      {#if icon}<Icon name={icon} size={18} />{/if}
      <span>{title}</span>
      {#if count !== undefined}<span class="lg-cnt">{count}</span>{/if}
    </button>
  {:else}
    <h3 class="lg-head">
      {#if icon}<Icon name={icon} size={18} />{/if}
      <span>{title}</span>
      {#if count !== undefined}<span class="lg-cnt">{count}</span>{/if}
    </h3>
  {/if}
  {#if open || !collapsible}
    <ul class="lg-list" id="lg-{id}" aria-label={label} transition:slide={accordion()}>
      {@render children()}
    </ul>
  {/if}
</section>

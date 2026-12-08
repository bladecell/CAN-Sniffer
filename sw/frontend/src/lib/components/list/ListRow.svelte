<script lang="ts">
  import type { Snippet } from "svelte";
  import type { Attachment } from "svelte/attachments";
  import { rowClass, type RowTone } from "./listRow";
  import "./list.css";

  /**
   * One list row, the same look in every list (list.css). Behaviour stays with the caller: pass `onpress` to make
   * the row a toggle button, `swipe` (the swipeRow attachment) for phone swipes, `body` for an expandable panel.
   */
  interface Props {
    title: string;
    /** Second line under the title. */
    sub?: string;
    /** Title and sub line in the mono font (IDs, hex). */
    mono?: boolean;
    selected?: boolean;
    /** Bar colour while selected. */
    tone?: RowTone;
    /** Dense live lists (CAN IDs). */
    compact?: boolean;
    /** Pressable but inert: aria-disabled, the press does nothing. */
    disabled?: boolean;
    /** Makes the row a button with aria-pressed. Without it the row is read-only. */
    onpress?: () => void;
    /** Attached to the sliding element, the one that moves on a swipe. */
    swipe?: Attachment<HTMLElement>;
    tags?: Snippet;
    value?: Snippet;
    /** Controls beside the row, outside the press target. */
    actions?: Snippet;
    /** Panel under the row (expand in place). */
    body?: Snippet;
  }

  let { title, sub = "", mono = false, selected = false, tone = "accent", compact = false, disabled = false, onpress, swipe, tags, value, actions, body }: Props = $props();

  const noSwipe: Attachment<HTMLElement> = () => {};
</script>

{#snippet main()}
  <i class="lr-bar"></i>
  <span class="lr-nm">
    <span class="lr-nl">
      <b class:mono>{title}</b>
      {@render tags?.()}
    </span>
    {#if sub}<span class="lr-sub" class:mono>{sub}</span>{/if}
  </span>
  {#if value}<span class="lr-val">{@render value()}</span>{/if}
{/snippet}

<li class={rowClass({ selected, tone, compact, disabled })} class:open={!!body}>
  <div class="lr-slide" {@attach swipe ?? noSwipe}>
    {#if onpress}
      <button type="button" class="lr-main" aria-pressed={selected} aria-disabled={disabled || undefined} onclick={() => !disabled && onpress()}>
        {@render main()}
      </button>
    {:else}
      <div class="lr-main">{@render main()}</div>
    {/if}
    {@render actions?.()}
  </div>
  {#if body}<div class="lr-body">{@render body()}</div>{/if}
</li>

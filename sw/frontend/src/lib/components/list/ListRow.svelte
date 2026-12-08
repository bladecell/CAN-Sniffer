<script lang="ts">
  import type { Snippet } from "svelte";
  import type { Attachment } from "svelte/attachments";
  import { barColor, rowClass, type RowTone } from "./listRow";
  import "./list.css";

  /**
   * One list row, the same look in every list (list.css, the rules the PID rows use). Behaviour stays with the
   * caller: `onpress` makes the row a toggle button, `swipe` is the swipeRow attachment, `behind` and `kbd` are the
   * swipe layers and their keyboard buttons.
   */
  interface Props {
    title: string;
    /** Second line under the title, in the mono font. */
    sub?: string;
    /** Title in the mono font (IDs). */
    mono?: boolean;
    /** The title wraps instead of truncating (file names). */
    wrap?: boolean;
    selected?: boolean;
    /** Bar colour while selected. */
    tone?: RowTone;
    /** A colour the row carries (PID or ID colour): the bar always shows it. */
    color?: string;
    /** Dense live lists only. */
    compact?: boolean;
    /** Pressable but inert: aria-disabled, the press does nothing. */
    disabled?: boolean;
    /** Faded, still pressable (a silent ID). */
    dim?: boolean;
    ondblclick?: () => void;
    phone?: boolean;
    /** Makes the row a button with aria-pressed. Without it the row is read-only. */
    onpress?: () => void;
    /** Attached to the sliding element, the one that moves on a swipe. */
    swipe?: Attachment<HTMLElement>;
    /** After the title, on the same line. */
    tags?: Snippet;
    /** Under the sub line (a row error). */
    note?: Snippet;
    value?: Snippet;
    /** Controls beside the row, outside the press target. */
    actions?: Snippet;
    /** Phone swipe layers, under the row. */
    behind?: Snippet;
    /** Keyboard buttons for the swipe actions. */
    kbd?: Snippet;
    /** Before the press target (a drag handle). */
    lead?: Snippet;
    /** A panel under the row. With `open` the row and the panel read as one card. */
    body?: Snippet;
    open?: boolean;
    /** Attributes for the press button when the list marks its state itself (aria-current, aria-expanded). Replaces aria-pressed. */
    attrs?: Record<string, string | boolean | undefined>;
  }

  let { title, sub = "", mono = false, wrap = false, selected = false, tone = "accent", color, compact = false, disabled = false, dim = false, ondblclick, phone = false, onpress, attrs, open = false, body, swipe, tags, note, value, actions, behind, lead, kbd }: Props = $props();

  const noSwipe: Attachment<HTMLElement> = () => {};
</script>

{#snippet main()}
  <i class="sb-sw" style:--sw={barColor(selected, tone, color)}></i>
  <span class="sb-nm">
    <span class="sb-nl">
      <b class:mono class:wrap>{title}</b>
      {@render tags?.()}
    </span>
    {#if sub}<span class="sb-hx">{sub}</span>{/if}
    {@render note?.()}
  </span>
  {@render value?.()}
{/snippet}

<li class={rowClass({ selected, compact, dim, phone, open })}>
  {@render behind?.()}
  <div class="sb-slide" {@attach swipe ?? noSwipe}>
    {@render lead?.()}
    {#if onpress}
      <button type="button" class="sb-main" class:nov={!value} aria-pressed={attrs ? undefined : selected} aria-disabled={disabled || undefined} onclick={() => !disabled && onpress()} {ondblclick} {...attrs}>
        {@render main()}
      </button>
    {:else}
      <div class="sb-main" class:nov={!value}>{@render main()}</div>
    {/if}
    {@render actions?.()}
  </div>
  {@render kbd?.()}
  {#if body}<div class="pc-after">{@render body()}</div>{/if}
</li>

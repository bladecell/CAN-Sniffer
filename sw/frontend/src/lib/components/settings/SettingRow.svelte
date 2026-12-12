<script lang="ts">
  import type { Snippet } from "svelte";
  import SidebarHint from "$lib/components/telemetry/SidebarHint.svelte";

  interface Props {
    title: string;
    hint?: string;
    /** "?" popup next to the title, for text that is not the subtitle. */
    help?: string;
    /** Small pill next to the title, e.g. "HW v2". */
    tag?: string;
    /** Status pill beside the title and subtitle, centered on both, e.g. Up to date. */
    badge?: Snippet;
    disabled?: boolean;
    /** Control goes under the text (text fields, segmented controls). */
    stack?: boolean;
    /** Switch and fact rows keep the control on the right on phones too. */
    inline?: boolean;
    /** Keeps its own box on phones, where other rows sit as plain text in the group's container. */
    boxed?: boolean;
    error?: string;
    children?: Snippet;
    /** Full-width content under the row, e.g. a result list; the control stays on the right. */
    below?: Snippet;
  }

  let { title, hint, help, tag, badge, disabled = false, stack = false, inline = false, boxed = false, error, children, below }: Props = $props();

  // The subtitle is one line. When it does not fit, it is hidden (still measured) and the title gets the i popup instead.
  let hintEl: HTMLElement | undefined = $state();
  let over = $state(false);
  $effect(() => {
    const el = hintEl;
    const box = el?.parentElement;
    if (!el || !box) return;
    const measure = () => (over = el.scrollWidth > el.clientWidth);
    measure();
    const ro = new ResizeObserver(measure);
    ro.observe(box);
    return () => ro.disconnect();
  });
</script>

<div class="st-row" class:stack class:dis={disabled} class:inl={inline} class:boxed aria-disabled={disabled || undefined}>
  <div class="st-rowhead">
    <div class="st-text">
      <span class="st-lab">{title}{#if tag}<span class="tag">{tag}</span>{/if}{#if help}<SidebarHint inline text={help} label="About {title}" />{:else if hint && over}<SidebarHint inline text={hint} label="About {title}" />{/if}</span>
      {#if hint}<span class="st-hint" class:over bind:this={hintEl}>{hint}</span>{/if}
      {#if error}<span class="st-bad" role="alert">{error}</span>{/if}
    </div>
    {#if badge}{@render badge()}{/if}
  </div>
  {#if children}<div class="st-ctl">{@render children()}</div>{/if}
  {#if below}<div class="st-below">{@render below()}</div>{/if}
</div>

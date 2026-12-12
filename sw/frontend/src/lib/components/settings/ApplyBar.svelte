<script lang="ts">
  import Icon from "$lib/Icon.svelte";

  interface Props {
    count: number;
    busy: boolean;
    /** Per-field errors block Apply. */
    blocked: boolean;
    onRevert: () => void;
    onApply: () => void;
    /** The device cannot take the save: edits stay as drafts. */
    offline?: boolean;
  }

  let { count, busy, blocked, onRevert, onApply, offline = false }: Props = $props();
</script>

{#if count > 0}
  <div class="st-apply float-layer" role="status">
    <span><b>{count}</b> unsaved {count === 1 ? "change" : "changes"}</span>
    <div class="actions">
      <button type="button" class="btn" onclick={onRevert} disabled={busy}>Revert</button>
      <button type="button" class="btn pri" onclick={onApply} disabled={busy || blocked || offline}>
        {#if busy}<Icon name="reload" size={16} />{/if}Apply
      </button>
    </div>
  </div>
{/if}

<style>
  .actions {
    display: flex;
    gap: 10px;
  }
</style>

<script lang="ts">
  import { dragHandle, dragHandleZone, type DndEvent } from "svelte-dnd-action";
  import { dashboardDocStore } from "$lib/dashboardDocStore.svelte";
  import type { Card, Section } from "$lib/dashboardModel";
  import { type SectionRef } from "$lib/dashboardGrid";
  import Icon from "$lib/Icon.svelte";
  import DashCard from "./DashCard.svelte";
  import { playCards, reduced, snapshotCards } from "./flip";

  interface Props {
    section: Section;
    index: number;
    sections: SectionRef[];
    editing: boolean;
    phone: boolean;
    /** Called when a drag ends in this zone with the zone's final card list. The page commits it. */
    onDrop: (sectionId: string, items: Card[]) => void;
    /** Opens the add-card sheet for this section. */
    onAdd: (sectionId: string) => void;
    onEdit: (cardId: string) => void;
    onSize: (cardId: string) => void;
    onError: (message: string) => void;
  }

  let { section, index, sections, editing, phone, onDrop, onAdd, onEdit, onSize, onError }: Props = $props();

  // Reordering animates the other cards aside; reduced motion turns it off.
  const FLIP_MS = reduced() ? 0 : 150;
  // The list the zone shows while a drag is in flight. Null means the store's list.
  let live = $state<Card[] | null>(null);
  const items = $derived(live ?? section.cards);

  // Resizing or moving a card animates it and the cards around it to their new places. A drag has its own animation.
  let grid = $state<HTMLElement>();
  let before: ReturnType<typeof snapshotCards> | null = null;
  let afterDrop = false;
  const layoutKey = $derived(items.map((c) => `${c.id}:${c.w}x${c.h}`).join(","));
  $effect.pre(() => {
    void layoutKey;
    before = grid && live === null && !afterDrop ? snapshotCards(grid) : null;
  });
  $effect(() => {
    void layoutKey;
    if (grid && before) playCards(grid, before);
    before = null;
    afterDrop = false;
  });
  const sectionLabel = $derived(section.title || `Section ${index + 1}`);
  let confirmDelete = $state(false);
  $effect(() => {
    if (!editing) confirmDelete = false;
  });

  function rename(title: string) {
    const err = dashboardDocStore.renameSection(section.id, title);
    if (err) onError(err);
    return err;
  }
  function duplicate() {
    const err = dashboardDocStore.duplicateSection(section.id);
    if (err) onError(err);
  }
  function remove() {
    if (section.cards.length > 0 && !confirmDelete) {
      confirmDelete = true;
      return;
    }
    confirmDelete = false;
    const err = dashboardDocStore.removeSection(section.id);
    if (err) onError(err);
  }
</script>

<section class="db-section" class:editing aria-label={sectionLabel}>
  {#if editing}
    <div class="db-sec-edit">
      <button type="button" class="db-icon db-sec-grip" use:dragHandle aria-label="Drag section {index + 1} to reorder." title="Drag to reorder">
        <svg viewBox="0 0 24 24" width="20" height="20" fill="currentColor" aria-hidden="true"><circle cx="9" cy="6" r="1.8" /><circle cx="15" cy="6" r="1.8" /><circle cx="9" cy="12" r="1.8" /><circle cx="15" cy="12" r="1.8" /><circle cx="9" cy="18" r="1.8" /><circle cx="15" cy="18" r="1.8" /></svg>
      </button>
      <input
        class="in db-sec-title"
        type="text"
        maxlength="60"
        placeholder="Section title (optional)"
        aria-label="Title for section {index + 1}"
        value={section.title}
        onchange={(e) => {
          if (rename(e.currentTarget.value)) e.currentTarget.value = section.title;
        }}
      />
      <button type="button" class="db-icon" aria-label="Duplicate section {index + 1}" onclick={duplicate}>
        <Icon name="copy" size={20} />
      </button>
      <button type="button" class="db-icon db-icon-danger" aria-label="Delete section {index + 1}" onclick={remove}>
        <Icon name="trash" size={20} />
      </button>
    </div>
    {#if confirmDelete}
      <div class="db-sec-confirm" role="alert">
        <span>This removes {section.cards.length} {section.cards.length === 1 ? "card" : "cards"} with it.</span>
        <button type="button" class="btn sm" onclick={() => (confirmDelete = false)}>Keep</button>
        <button type="button" class="btn sm fill-crit" onclick={remove}>Delete section</button>
      </div>
    {/if}
  {:else if section.title}
    <h2 class="db-sec-title-view">{section.title}</h2>
  {/if}

  <div
    bind:this={grid}
    class="db-grid"
    class:db-drop={editing}
    use:dragHandleZone={{ items, flipDurationMs: FLIP_MS, type: "cards", dragDisabled: !editing, dropTargetStyle: { outline: "2px dashed var(--accent)", outlineOffset: "-2px" } }}
    onconsider={(e: CustomEvent<DndEvent<Card>>) => (live = e.detail.items)}
    onfinalize={(e: CustomEvent<DndEvent<Card>>) => {
      afterDrop = true;
      onDrop(section.id, e.detail.items);
      live = null;
      setTimeout(() => (afterDrop = false), 0);
    }}
  >
    {#each items as card (card.id)}
      <DashCard
        {card}
        {editing}
        {phone}
        sectionId={section.id}
        index={section.cards.findIndex((c) => c.id === card.id)}
        sectionIndex={index}
        {sections}
        {onEdit}
        {onSize}
        {onError}
      />
    {/each}
  </div>
  {#if !editing && section.cards.length === 0}
    <p class="db-empty">No cards in this section yet.</p>
  {/if}
  {#if editing}
    <button type="button" class="db-sec-add" onclick={() => onAdd(section.id)}>
      <Icon name="plus" size={18} />Add card
    </button>
  {/if}
</section>

<style>
  .db-section {
    position: relative;
    display: grid;
    gap: 10px;
    min-width: 0;
    align-content: start;
  }
  /* Edit mode frames each section as a panel (mockup); view mode shows the cards on the page itself. */
  .db-section.editing {
    padding: 12px;
    border-radius: var(--r-card);
    isolation: isolate;
  }
  /* The panel's blur lives on a sibling-level layer so the blurred cards inside it keep theirs (DESIGN.md, blur blockers). */
  .db-section.editing::before {
    content: "";
    position: absolute;
    inset: 0;
    z-index: -1;
    border-radius: inherit;
    background: var(--row);
    -webkit-backdrop-filter: var(--card-blur);
    backdrop-filter: var(--card-blur);
  }
  .db-sec-edit {
    display: flex;
    align-items: center;
    gap: 2px;
    min-width: 0;
  }
  /* A title you edit in place: it reads as the section heading, not as a form field. */
  .db-sec-edit .db-sec-title {
    flex: 1 1 auto;
    min-width: 0;
    height: 40px;
    margin: 0;
    padding: 0 4px;
    border: 0;
    border-bottom: 1px solid var(--hair);
    border-radius: 0;
    background: transparent;
    box-shadow: none;
    color: var(--text);
    font-size: 1rem;
    font-weight: 800;
  }
  .db-sec-edit .db-sec-title::placeholder {
    color: var(--muted);
    font-weight: 600;
  }
  .db-sec-edit .db-sec-title:focus {
    border-bottom-color: var(--accent);
    outline: none;
  }
  .db-sec-edit .db-icon {
    width: 44px;
    height: 44px;
    min-height: 0;
    background: transparent;
  }
  .db-sec-grip {
    cursor: grab;
    touch-action: none;
  }
  .db-sec-edit .db-icon:hover {
    background: var(--ctl);
  }
  .db-icon-danger {
    color: var(--crit);
  }
  .db-sec-confirm {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    gap: 8px;
    color: var(--text);
    font-size: 0.9rem;
  }
  .db-sec-title-view {
    margin: 0 4px;
    color: var(--text);
    font-size: 1rem;
    font-weight: 800;
  }
  /* Edit mode shows the six columns the cards snap to (mockup). */
  .db-drop {
    border-radius: var(--r-track);
    background-image: repeating-linear-gradient(
      to right,
      color-mix(in srgb, var(--text) 6%, transparent) 0 calc((100% - 60px) / 6),
      transparent calc((100% - 60px) / 6) calc((100% - 60px) / 6 + 12px)
    );
  }
  .db-sec-add {
    display: flex;
    align-items: center;
    justify-content: center;
    gap: 8px;
    min-height: 48px;
    width: 100%;
    border: 0;
    border-radius: var(--r-track);
    background: var(--ctl);
    color: var(--ctl-text);
    font: 800 0.95rem/1 var(--font);
    cursor: pointer;
  }
  .db-sec-add:hover {
    background: var(--ctl-h2);
  }
  .db-empty {
    margin: 0;
    padding: 0 8px;
    color: var(--muted);
    font-size: 0.9rem;
  }
</style>

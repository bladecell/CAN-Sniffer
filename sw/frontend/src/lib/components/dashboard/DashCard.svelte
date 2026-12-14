<script lang="ts">
  import { tick } from "svelte";
  import { dragHandle } from "svelte-dnd-action";
  import SelectMenu from "$lib/components/SelectMenu.svelte";
  import { overlay } from "$lib/overlay";
  import { connectionStore } from "$lib/connectionStore.svelte";
  import "$lib/components/overlay.css";
  import type { SelectMenuOption } from "$lib/selectMenu";
  import { dashboardDocStore } from "$lib/dashboardDocStore.svelte";
  import { clampSize, type Card } from "$lib/dashboardModel";
  import type { CardInput } from "$lib/dashboardOps";
  import { columnPitch, keyResize, resizeTo, stepIndex, type SectionRef } from "$lib/dashboardGrid";
  import { editFaceName, STYLE_LABELS, TYPE_LABELS } from "$lib/dashboardCardForm";
  import { vehicleStore } from "$lib/vehicleStore.svelte";
  import { cardBodies } from "./cardRegistry";

  interface Props {
    card: Card;
    editing: boolean;
    phone: boolean;
    /** Where the card sits now: its section, its index in that section, and every section (for Move to and Shift + arrows). */
    sectionId: string;
    index: number;
    sectionIndex: number;
    sections: SectionRef[];
    onEdit: (cardId: string) => void;
    onSize: (cardId: string) => void;
    onError: (message: string) => void;
  }

  let { card, editing, phone, sectionId, index, sectionIndex, sections, onEdit, onSize, onError }: Props = $props();

  const Body = $derived(cardBodies[card.type]);
  // The face's second line names the style (mockup "Style ..."), so it differs from the card name.
  const styleLabel = $derived(STYLE_LABELS[card.style] ?? TYPE_LABELS[card.type]);
  const plural = (n: number, word: string) => `${n} ${word}${n === 1 ? "" : "s"}`;
  // Spoken after a keyboard move or resize. Screen readers get no other sign that the key did anything.
  let announcement = $state("");
  const clamp = (w: number, h: number) => clampSize(card, w, h);

  // The card's own fields, with a new size. Everything else is kept as it is.
  function withSize(w: number, h: number): CardInput {
    return { type: card.type, style: card.style, pids: card.pids, w, h, thresholds: card.thresholds, items: card.items, range: card.range };
  }

  // Edit mode draws a face (name, type and size) instead of the live card, as in the mockup. The names need the PID list.
  $effect(() => {
    if (editing && connectionStore.reachable && vehicleStore.pidDefinitions.length === 0) void vehicleStore.loadDefinitions();
  });
  const faceName = $derived(editFaceName(card, (pid) => vehicleStore.pidDefinitions.find((d) => d.pid === pid)?.name));

  function resize(w: number, h: number) {
    if (w === card.w && h === card.h) return;
    const err = dashboardDocStore.updateCard(card.id, withSize(w, h));
    if (err) onError(err);
  }

  // Pointer resize: snaps to whole columns and rows from the grid's own width.
  let drag: { x: number; y: number; w: number; h: number; pitch: number } | null = null;
  function resizeDown(e: PointerEvent) {
    const handle = e.currentTarget as HTMLElement;
    handle.setPointerCapture(e.pointerId);
    const grid = handle.closest<HTMLElement>(".db-grid");
    drag = { x: e.clientX, y: e.clientY, w: card.w, h: card.h, pitch: columnPitch(grid?.clientWidth ?? 0) };
  }
  function resizeMove(e: PointerEvent) {
    if (!drag) return;
    const next = resizeTo(clamp, { w: drag.w, h: drag.h }, e.clientX - drag.x, e.clientY - drag.y, drag.pitch);
    resize(next.w, next.h);
  }
  function resizeUp() {
    drag = null;
  }
  function resizeKey(e: KeyboardEvent) {
    const next = keyResize(clamp, { w: card.w, h: card.h }, e.key);
    if (!next) return;
    e.preventDefault();
    resize(next.w, next.h);
    announcement = `${faceName} is now ${plural(next.w, "column")} by ${plural(next.h, "row")}.`;
  }

  // Keyboard move: arrows reorder inside the section; Shift with up or down moves the card to the end of the next section.
  async function moveTo(sid: string, at: number) {
    const err = dashboardDocStore.moveCard(card.id, sid, at);
    if (err) {
      onError(err);
      return;
    }
    announcement = `${faceName} moved to position ${at + 1} in ${sections.find((s) => s.id === sid)?.label ?? "the section"}.`;
    await tick();
    document.querySelector<HTMLElement>(`[data-card="${card.id}"] .db-grip`)?.focus();
  }
  function gripKey(e: KeyboardEvent) {
    // Space and Enter belong to the library's own pick-up mode, which this grip does not use.
    if (e.key === " " || e.key === "Enter") {
      e.preventDefault();
      e.stopPropagation();
      return;
    }
    const vertical = e.key === "ArrowUp" || e.key === "ArrowDown";
    const dir = e.key === "ArrowUp" || e.key === "ArrowLeft" ? -1 : e.key === "ArrowDown" || e.key === "ArrowRight" ? 1 : 0;
    if (!dir) return;
    e.preventDefault();
    e.stopPropagation();
    if (e.shiftKey && vertical) {
      const next = sections[sectionIndex + dir];
      if (next) void moveTo(next.id, next.count);
      return;
    }
    const at = stepIndex(index, sections[sectionIndex]?.count ?? 0, dir);
    if (at !== null) void moveTo(sectionId, at);
  }

  // Fullscreen: hold the card (or right-click, or the corner button) to see it large in a sheet.
  let full = $state(false);
  let hold: { timer: number; x: number; y: number } | null = null;
  let swallowClick = false;
  const holdEnd = ["pointerup", "pointercancel", "dragstart"] as const;
  function holdCancel() {
    if (hold) clearTimeout(hold.timer);
    hold = null;
    for (const t of holdEnd) window.removeEventListener(t, holdCancel, true);
  }
  // A press on a control belongs to that control, never to fullscreen.
  // Hit-test the point as well: Firefox retargets a press on a disabled button to the card.
  function onControl(e: MouseEvent) {
    const skip = ".db-fs, dialog, button, a, input, select";
    return !!((e.target as Element).closest(skip) || document.elementFromPoint(e.clientX, e.clientY)?.closest(skip));
  }
  function holdDown(e: PointerEvent) {
    if (editing || e.button !== 0 || onControl(e)) return;
    holdCancel();
    // A release outside the card, or a drag, never reaches the card's own handlers.
    for (const t of holdEnd) window.addEventListener(t, holdCancel, true);
    hold = {
      x: e.clientX,
      y: e.clientY,
      timer: window.setTimeout(() => {
        holdCancel();
        swallowClick = true;
        full = true;
      }, 500),
    };
  }
  function holdMove(e: PointerEvent) {
    if (hold && Math.hypot(e.clientX - hold.x, e.clientY - hold.y) > 8) holdCancel();
  }
  // The release after a hold would press the control under the finger.
  function holdClick(e: MouseEvent) {
    if (!swallowClick) return;
    swallowClick = false;
    e.preventDefault();
    e.stopPropagation();
  }
  function holdMenu(e: MouseEvent) {
    // A touch long press arrives here too.
    if (editing || onControl(e)) return;
    e.preventDefault();
    full = true;
  }
  // Same card, big. Its own id keeps element ids unique while both are on screen.
  // A multi-gauge puts its legend beside the dial from 4 columns; on a phone it goes below, so the dial keeps the width.
  const bigCard = $derived<Card>({ ...card, id: `${card.id}-full`, w: phone && card.type === "gauge" ? 3 : 12, h: 8 });

  function duplicate() {
    const err = dashboardDocStore.duplicateCard(card.id);
    if (err) onError(err);
  }
  function remove() {
    const err = dashboardDocStore.removeCard(card.id);
    if (err) onError(err);
  }

  type CardAction = "edit" | "duplicate" | "size" | "remove" | `move:${string}`;
  const menuOptions = $derived<SelectMenuOption<CardAction>[]>([
    { value: "edit", label: "Edit" },
    { value: "duplicate", label: "Duplicate" },
    // Phones and one-row cards have no corner handle; the size sheet replaces it.
    ...(phone || card.h === 1 ? [{ value: "size" as CardAction, label: "Size..." }] : []),
    ...sections
      .filter((s) => s.id !== sectionId)
      .map((s) => ({ value: `move:${s.id}` as CardAction, label: `Move to ${s.label}` })),
    { value: "remove", label: "Remove", danger: true },
  ]);

  function onAction(action: CardAction) {
    if (action === "edit") onEdit(card.id);
    else if (action === "duplicate") duplicate();
    else if (action === "size") onSize(card.id);
    else if (action === "remove") remove();
    else {
      const target = sections.find((s) => `move:${s.id}` === action);
      if (target) void moveTo(target.id, target.count);
    }
  }
</script>

<!-- svelte-ignore a11y_no_static_element_interactions -->
<div
  class="db-card"
  onpointerdown={holdDown}
  onpointermove={holdMove}
  onpointerup={holdCancel}
  onpointercancel={holdCancel}
  onclickcapture={holdClick}
  oncontextmenu={holdMenu}
  class:edit={editing} class:short={editing && card.h === 1} data-card={card.id} data-type={card.type} style:grid-column="span {card.w}" style:grid-row="span {card.h}">
  <div class="db-body">
    {#if editing}
      <div class="db-face">
        <strong>{faceName}</strong>
        <span>{phone ? styleLabel : `${styleLabel} · ${card.w} × ${card.h}`}</span>
      </div>
    {:else}
      <Body {card} />
    {/if}
  </div>

  {#if !editing}
    <button type="button" class="db-fs" aria-label="Fullscreen, {faceName}" onclick={() => (full = true)}>
      <svg viewBox="0 0 24 24" width="18" height="18" aria-hidden="true"><path d="M14 4h6v6M10 20H4v-6M20 4l-6 6M4 20l6-6" /></svg>
    </button>
  {/if}

  {#if editing}
    <span class="sr-only" role="status" aria-live="polite">{announcement}</span>
    <button
      type="button"
      class="db-grip"
      use:dragHandle
      aria-label="Move {faceName}. Arrow keys move it in the section. Shift with up or down moves it to the next section."
      onkeydown={gripKey}
    >
      <svg viewBox="0 0 24 24" width="20" height="20" aria-hidden="true">
        <circle cx="9" cy="6" r="1.8" /><circle cx="15" cy="6" r="1.8" />
        <circle cx="9" cy="12" r="1.8" /><circle cx="15" cy="12" r="1.8" />
        <circle cx="9" cy="18" r="1.8" /><circle cx="15" cy="18" r="1.8" />
      </svg>
    </button>

    <div class="db-menu-wrap">
      <SelectMenu
        trigger="kebab"
        options={menuOptions}
        ariaLabel="Card menu, {faceName}"
        onChange={onAction}
      />
    </div>

    {#if card.h === 1}
      <!-- One-row cards drop the size handle (mockup); Size... is in the card menu. -->
    {:else if phone}
      <button type="button" class="db-sizechip" onclick={() => onSize(card.id)} aria-label="Size of {faceName}: {plural(card.w, "column")} by {plural(card.h, "row")}. Change">{card.w} × {card.h}</button>
    {:else}
      <button
        type="button"
        class="db-rz"
        aria-label="Resize {faceName}. Now {plural(card.w, "column")} by {plural(card.h, "row")}. Drag, or use arrow keys."
        onpointerdown={resizeDown}
        onpointermove={resizeMove}
        onpointerup={resizeUp}
        onpointercancel={resizeUp}
        onkeydown={resizeKey}
      >
        <svg viewBox="0 0 24 24" width="24" height="24" aria-hidden="true"><path d="M20 9 9 20M20 15l-5 5" /></svg>
      </button>
    {/if}
  {/if}

  <!-- Inside the card: the drag zone treats every sibling of a card as a card. -->
<dialog use:overlay={{ open: full, dismissible: true, onClose: () => (full = false) }} class="overlay db-fsv" aria-label={faceName}>
    {#if full}
      <button type="button" class="close" aria-label="Close fullscreen" onclick={() => (full = false)}>
        <svg viewBox="0 0 24 24" width="22" height="22" aria-hidden="true"><path d="M6 6l12 12M18 6 6 18" /></svg>
      </button>
      <div class="db-big"><Body card={bigCard} /></div>
    {/if}
  </dialog>
</div>

<style>
  .db-card {
    position: relative;
    display: flex;
    flex-direction: column;
    min-width: 0;
    border-radius: var(--r-card);
    background: var(--card);
    -webkit-backdrop-filter: var(--card-blur);
    backdrop-filter: var(--card-blur);
  }
  .db-card:not(.edit) {
    overflow: hidden;
  }
  .db-body {
    flex: 1;
    min-width: 0;
    min-height: 0;
    overflow: hidden;
    padding-top: 0;
  }
  /* Solid, so the column guides of the grid behind do not show through the card. */
  .db-card.edit {
    background: var(--float-solid);
    outline: 1px solid var(--hair);
    outline-offset: -1px;
  }
  .db-face {
    display: flex;
    flex-direction: column;
    justify-content: flex-end;
    gap: 1px;
    height: 100%;
    min-width: 0;
    padding: 44px 48px 8px 12px;
    color: var(--text);
    font-size: 0.8rem;
    line-height: 1.25;
  }
  .db-face strong {
    overflow: hidden;
    font-weight: 800;
    text-overflow: ellipsis;
    white-space: nowrap;
  }
  .db-face span {
    overflow: hidden;
    color: var(--muted);
    font-size: 0.72rem;
    font-weight: 600;
    text-overflow: ellipsis;
    white-space: nowrap;
  }
  /* One-row cards put the handles at the sides, on one line with the name (mockup: edit face, one row). */
  .db-card.short .db-face {
    justify-content: center;
    padding: 0 44px;
  }
  .db-card.short .db-face span {
    display: none;
  }

  .db-card.short .db-grip,
  .db-card.short .db-menu-wrap {
    top: 50%;
    transform: translateY(-50%);
  }
  .db-card.short .db-grip {
    left: 0;
  }
  .db-card.short .db-menu-wrap {
    right: 0;
  }
  .db-grip,
  .db-rz,
  .db-sizechip {
    position: absolute;
    touch-action: none;
    user-select: none;
    -webkit-user-select: none;
    font: inherit;
    color: var(--muted);
  }
  .db-grip,
  .db-rz {
    display: grid;
    place-items: center;
    width: 44px;
    height: 44px;
    margin: 0;
    padding: 0;
    border: 0;
    background: none;
  }
  .db-grip {
    top: 0;
    left: 0;
    cursor: grab;
  }
  .db-fs {
    position: absolute;
    top: 0;
    right: 0;
    display: grid;
    place-items: center;
    width: 44px;
    height: 44px;
    margin: 0;
    padding: 0;
    border: 0;
    background: none;
    color: var(--muted);
    opacity: 0;
    /* Keyboard only: hidden, it would sit on top of a card's own top-right control. Pointer users hold or right-click. */
    pointer-events: none;
  }
  .db-fs:focus-visible {
    opacity: 1;
    outline: 3px solid var(--focus);
    outline-offset: -3px;
  }
  .db-fs svg {
    fill: none;
    stroke: currentColor;
    stroke-width: 2;
    stroke-linecap: round;
    stroke-linejoin: round;
  }
  /* The whole viewport, opaque: nothing else on screen. */
  dialog.overlay.db-fsv[open] {
    inset: 0;
    translate: none;
    width: 100dvw;
    height: 100dvh;
    max-height: none;
    border-radius: 0;
    background: var(--float-solid);
    overflow: hidden;
    animation: none;
  }
  dialog.overlay.db-fsv::backdrop {
    background: none;
  }
  dialog.overlay.db-fsv .close {
    position: absolute;
    top: 8px;
    right: 8px;
    z-index: 1;
  }
  dialog.overlay.db-fsv .close svg {
    fill: none;
    stroke: currentColor;
    stroke-width: 2;
    stroke-linecap: round;
  }
  /* Fullscreen: every value card sits in the middle of the screen, number centred. */
  .db-big :global(.v:not(.oneRow)) {
    justify-content: center;
    align-items: center;
    gap: 16px;
  }
  .db-big :global(.v .sp.tall) {
    flex: none;
    align-self: stretch;
    height: min(36dvh, 260px);
  }
  .db-big :global(.v:not(.oneRow) .row) {
    margin: 0;
    justify-content: center;
  }
  /* Fullscreen: a bar card sits in the middle of the screen. */
  .db-big :global(.b:not(.one)) {
    justify-content: center;
    gap: 20px;
  }
  .db-big {
    flex: 1;
    min-height: 0;
    padding: 16px 56px 16px 16px;
  }
  .db-menu-wrap {
    position: absolute;
    top: 0;
    right: 0;
  }
  .db-rz {
    right: 0;
    bottom: 0;
    cursor: nwse-resize;
  }
  .db-grip:focus-visible,
  .db-rz:focus-visible,
  .db-sizechip:focus-visible {
    outline: 3px solid var(--focus);
    outline-offset: -3px;
  }
  .db-grip svg circle {
    fill: currentColor;
  }
  .db-rz svg path {
    fill: none;
    stroke: currentColor;
    stroke-width: 2.5;
    stroke-linecap: round;
  }
  .db-sizechip {
    right: 6px;
    bottom: 6px;
    min-height: 36px;
    min-width: 44px;
    padding: 0 10px;
    border: 0;
    border-radius: 99px;
    background: var(--ctl);
    color: var(--ctl-text);
    font-size: 0.8rem;
    font-weight: 800;
    font-variant-numeric: tabular-nums;
    cursor: pointer;
  }
  /* The chip stays 36px tall; the tap area grows to 44px around it. */
  .db-sizechip::after {
    content: "";
    position: absolute;
    inset: -4px 0;
  }
</style>

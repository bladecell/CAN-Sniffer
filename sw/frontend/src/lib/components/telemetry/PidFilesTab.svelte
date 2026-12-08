<script lang="ts">
  import { untrack } from "svelte";
  import { telemetryStore, type PidRow } from "$lib/telemetryStore.svelte";
  import { alertStore } from "$lib/alertStore.svelte";
  import { firmwareApi } from "$lib/firmwareApi.svelte";
  import { vehicleStore } from "$lib/vehicleStore.svelte";
  import { sdCardStore } from "$lib/sdCardStore.svelte";
  import { normalizePidDefinition } from "$lib/pidDefinition";
  import type { PidDefinition } from "$lib/types";
  import { classifyPidImport, pidImportCounts } from "$lib/pidImport";
  import { MAX_PID_FILES, parsePidFileList, type PidFileList } from "$lib/pidFiles";
  import { buildRows, formatSize, newFileCandidates, newFileTargets, pickDefinitions, validNewName, type FileRow, type NewTarget } from "$lib/pidFileRows";
  import { activateFile, createFile, deleteFile, readDefs, writeDefs } from "$lib/pidFileOps";
  import Dialog from "$lib/components/Dialog.svelte";
  import Sheet from "$lib/components/Sheet.svelte";
  import Icon from "$lib/Icon.svelte";
  import PidFileImportSheet from "./PidFileImportSheet.svelte";
  import { swipeRow } from "./swipeRow";
  import SidebarPanel from "./SidebarPanel.svelte";

  interface Props {
    /** Phone: a swipe left opens a file and right deletes it. The Open and Delete buttons are hidden. */
    phone?: boolean;
  }

  let { phone = false }: Props = $props();

  type Listing = { kind: "loading" } | { kind: "ok"; list: PidFileList } | { kind: "error"; reason: string };
  let listing = $state<Listing>({ kind: "loading" });
  let loadToken = 0;
  let selected = $state<string | null>(null);
  let busy = $state(false);
  /** The last failed action on a file, shown on its row. */
  let rowError = $state<{ path: string; text: string } | null>(null);
  let confirm = $state<"overwrite" | "delete" | null>(null);
  let newOpen = $state(false);
  let newName = $state("");
  let newError = $state("");
  let newTarget = $state<NewTarget>("userdata");
  /** The PIDs New file chose from, read when the sheet opened, and the ones chosen. */
  let newDefs = $state<PidDefinition[]>([]);
  let newPicked = $state<ReadonlySet<number>>(new Set());
  let pickOpen = $state(false);
  /** The file read by Open, listed in the import sheet until it is closed or imported. */
  let preview = $state<{ name: string; defs: PidDefinition[] } | null>(null);
  let importOpen = $state(false);

  const rows = $derived(listing.kind === "ok" ? buildRows(listing.list) : []);
  const row = $derived(rows.find((r) => r.path === selected));
  const pidCount = $derived(telemetryStore.local_piddef.filter((r) => r.loaded && r.selected).length);
  const targets = $derived(newFileTargets(sdCardStore.frame?.mounted, sdCardStore.unavailable));
  const ready = $derived(listing.kind === "ok" && !busy);
  const canOpen = $derived(ready && row !== undefined);
  const canActivate = $derived(ready && row !== undefined && !row.active);
  const canSave = $derived(ready && row !== undefined && row.canSave && pidCount > 0);
  const canDelete = $derived(ready && row !== undefined && row.canDelete);
  const canNew = $derived(ready && newFileCandidates(telemetryStore.local_piddef).defs.length > 0);
  const newChosen = $derived(pickDefinitions(newDefs, newPicked));

  const plural = (n: number, word: string) => `${n} ${word}${n === 1 ? "" : "s"}`;

  async function load() {
    const token = ++loadToken;
    let next: Listing;
    try {
      const response = await firmwareApi.pidFiles();
      const parsed = response.ok ? parsePidFileList(await response.json().catch(() => null)) : { ok: false as const, reason: `HTTP ${response.status}.` };
      next = parsed.ok ? { kind: "ok", list: parsed.list } : { kind: "error", reason: parsed.reason };
    } catch {
      next = { kind: "error", reason: "The device did not answer." };
    }
    if (token !== loadToken) return;
    listing = next;
    if (selected !== null && !(next.kind === "ok" && next.list.files.some((f) => f.path === selected))) selected = null;
  }

  // The list is read on open and again when the card is inserted or removed.
  $effect(() => {
    void sdCardStore.frame?.mounted;
    untrack(() => void load());
  });

  // The card went away while New file was open: fall back to the device.
  $effect(() => {
    if (targets.sdcard !== null && newTarget === "sdcard") newTarget = "userdata";
  });

  function pick(path: string) {
    selected = selected === path ? null : path;
    rowError = null;
  }

  /** The PIDs ticked on the PIDs tab, as the file holds them. */
  function selectedDefinitions(): PidDefinition[] {
    return telemetryStore.local_piddef.filter((r: PidRow) => r.loaded && r.selected).map((r) => normalizePidDefinition(r.def));
  }

  /** Open file: reads the file and lists its PIDs in a sheet. Nothing is added until the user imports them. */
  async function openFile(target = row) {
    if (!target || busy || listing.kind !== "ok") return;
    busy = true;
    const result = await readDefs(firmwareApi, target);
    busy = false;
    if (result.ok) {
      rowError = null;
      preview = { name: target.name, defs: result.defs };
      importOpen = true;
    } else {
      rowError = { path: target.path, text: `${result.reason} Nothing was added.` };
    }
  }

  /** The chosen PIDs go into the list as drafts, to review in Changes. The device is not touched. */
  function importChosen(chosen: PidDefinition[]) {
    if (!preview || chosen.length === 0) return;
    const { name } = preview;
    const { added, changed } = pidImportCounts(classifyPidImport(chosen, telemetryStore.local_piddef));
    telemetryStore.importPidDefinitions(chosen);
    importOpen = false;
    alertStore.add(
      added + changed === 0 ? `${name} matches your PIDs.` : `${name}: ${added} added, ${changed} changed. Review them in Changes.`,
      "success",
    );
  }

  async function makeActive() {
    if (!row || !canActivate) return;
    const target = row;
    busy = true;
    const outcome = await activateFile(firmwareApi, target);
    if (outcome.kind === "loaded") alertStore.add(`${target.name} is in use.`, "success");
    else if (outcome.kind === "loaded-not-saved") alertStore.add(`${target.name} is in use, but not as the startup file.`, "warning");
    else rowError = { path: target.path, text: `${outcome.reason} Nothing was changed.` };
    // A failed refresh is retried by the store itself, so its result is not shown here.
    if (outcome.kind !== "failed") await vehicleStore.refreshDefinitions().catch(() => false);
    await load();
    busy = false;
  }

  async function saveSelected() {
    confirm = null;
    if (!row || !canSave) return;
    const target = row;
    const count = pidCount;
    busy = true;
    const result = await writeDefs(firmwareApi, target, selectedDefinitions());
    busy = false;
    if (result.ok) alertStore.add(`Saved ${plural(count, "PID")} to ${target.name}`, "success");
    else alertStore.add(`Could not save ${target.name}: ${result.reason}`, "error");
    await load();
  }

  function closeNew() {
    newOpen = false;
    pickOpen = false;
    newName = "";
    newError = "";
  }

  function openNew() {
    if (!canNew) return;
    if (targets[newTarget] !== null) newTarget = "userdata";
    const { defs, preselected } = newFileCandidates(telemetryStore.local_piddef);
    newDefs = defs;
    newPicked = preselected;
    newOpen = true;
  }

  async function createNew() {
    if (!canNew || newChosen.length === 0) return;
    const name = validNewName(newName, newTarget, rows);
    if (!name.ok) {
      newError = name.reason;
      return;
    }
    busy = true;
    const result = await createFile(firmwareApi, newTarget, name.name, newChosen.map((def) => normalizePidDefinition(def)));
    busy = false;
    if (!result.ok) {
      newError = result.reason;
      return;
    }
    const created = newTarget === "sdcard" ? `/sdcard/config/${name.name}` : `/userdata/${name.name}`;
    closeNew();
    selected = created;
    alertStore.add(`Created ${name.name}`, "success");
    await load();
  }

  async function removeSelected() {
    confirm = null;
    if (!row || !canDelete) return;
    const target = row;
    busy = true;
    const result = await deleteFile(firmwareApi, target);
    busy = false;
    if (result.ok) {
      selected = null;
      alertStore.add(`Deleted ${target.name}`, "success");
    } else alertStore.add(`Could not delete ${target.name}: ${result.reason}`, "error");
    await load();
  }

  // Phone swipes act on the card they were made on.
  function swipeOpen(target: FileRow) {
    selected = target.path;
    void openFile(target);
  }
  function swipeDelete(target: FileRow) {
    selected = target.path;
    if (target.canDelete) confirm = "delete";
    else rowError = { path: target.path, text: target.active ? "The file is in use. Make another file active first." : "The file is read only." };
  }
</script>

<SidebarPanel>
  {#snippet header()}
    <h2>Configuration files</h2>
    <p class="sb-counts num">{listing.kind === "ok" ? plural(rows.length, "file") : "Reading files"}</p>
    <div class="sb-selrow"><span>{row ? "1 file selected" : "No file selected"}</span></div>
  {/snippet}

  {#if listing.kind === "loading"}
    <div class="sb-empty" role="status"><b>Reading files</b></div>
  {:else if listing.kind === "error"}
    <div class="sb-empty">
      <b>Could not read the files</b>{listing.reason}
      <div class="sb-act"><button type="button" class="btn" onclick={load}>Try again</button></div>
    </div>
  {:else if rows.length === 0}
    <div class="sb-empty"><b>No PID files</b></div>
  {:else}
    <ul class="sb-list" aria-label="Configuration files">
      {#each rows as file (file.path)}
        {@const on = selected === file.path}
        <li class="sb-row" class:sel={on} class:active={file.active} class:phone>
          {#if phone}
            <div class="sb-lay sb-lay-l sb-lay-del" aria-hidden="true">Delete</div>
            <div class="sb-lay sb-lay-r sb-lay-apply" aria-hidden="true">Open</div>
          {/if}
          <div class="sb-slide" {@attach swipeRow({ left: () => swipeOpen(file), right: () => swipeDelete(file) })}>
            <button type="button" class="sb-main file" aria-pressed={on} onclick={() => pick(file.path)}>
              <i class="sb-sw" class:off={!on} style:--sw={on ? "var(--accent)" : "transparent"}></i>
              <span class="sb-nm">
                <span class="sb-nl"><b class="fname">{file.name}</b></span>
                <span class="sb-hx">{file.source} · {formatSize(file.size)}</span>
                {#if file.active || file.readOnly}
                  <span class="tags">
                    {#if file.active}<span class="inuse">In use</span>{/if}
                    {#if file.readOnly}<span class="chip"><Icon name="lock" size={14} />Read only</span>{/if}
                  </span>
                {/if}
                {#if rowError?.path === file.path}
                  <span class="tel-msg bad" role="alert">{rowError.text}</span>
                {/if}
              </span>
            </button>
          </div>
          {#if phone}
            <!-- Keyboard path to the swipe actions. Hidden until focused, then the card slides to show the action. -->
            {#if file.canDelete}
              <button type="button" class="sb-sra sb-sra-l" onclick={() => swipeDelete(file)}>Delete {file.name}</button>
            {/if}
            <button type="button" class="sb-sra sb-sra-r" onclick={() => swipeOpen(file)}>Open {file.name}</button>
          {/if}
        </li>
      {/each}
    </ul>
    {#if listing.list.truncated}
      <p class="tel-note trunc">The list stops at {MAX_PID_FILES} files. Some are not shown.</p>
    {/if}
  {/if}

  {#snippet footer()}
    <button type="button" class="btn ft" class:pri={phone} aria-disabled={!canActivate} onclick={makeActive}>Make active</button>
    {#if !phone}
      <button type="button" class="btn pri ft" aria-disabled={!canOpen} onclick={() => openFile()}>Open file</button>
    {/if}
    <button type="button" class="btn ft" aria-disabled={!canSave} onclick={() => canSave && (confirm = "overwrite")}>Save selected PIDs</button>
    <button type="button" class="btn ft" aria-disabled={!canNew} onclick={openNew}>New file</button>
    {#if !phone}
      <button
        type="button"
        class="btn danger ft"
        aria-disabled={!canDelete}
        title={row?.active ? "The file is in use" : undefined}
        onclick={() => canDelete && (confirm = "delete")}
      >
        Delete file
      </button>
    {/if}
  {/snippet}
</SidebarPanel>

<Dialog
  open={confirm === "delete"}
  title="Delete {row?.name ?? 'this file'}?"
  message="This removes the file. The PIDs on the PIDs tab and on the device stay."
  confirmLabel="Delete file"
  danger
  onConfirm={removeSelected}
  onCancel={() => (confirm = null)}
/>
<Dialog
  open={confirm === "overwrite"}
  title="Overwrite {row?.name ?? 'this file'}?"
  message="The file will hold the {plural(pidCount, 'PID')} selected on the PIDs tab. What it holds now is replaced."
  confirmLabel="Overwrite file"
  danger
  onConfirm={saveSelected}
  onCancel={() => (confirm = null)}
/>

{#if preview}
  <PidFileImportSheet
    open={importOpen}
    fileName={preview.name}
    defs={preview.defs}
    current={telemetryStore.local_piddef}
    onImport={importChosen}
    onClose={() => (importOpen = false)}
  />
{/if}

{#if newOpen}
  <PidFileImportSheet
    mode="pick"
    open={pickOpen}
    title="Choose PIDs"
    confirmLabel="Use"
    fileName="New file"
    preselected={newPicked}
    defs={newDefs}
    current={telemetryStore.local_piddef}
    onImport={(chosen) => {
      newPicked = new Set(chosen.map((def) => def.pid));
      pickOpen = false;
    }}
    onClose={() => (pickOpen = false)}
  />
{/if}

<Sheet open={newOpen} title="New PID file" onClose={closeNew}>
  <form
    class="nf"
    onsubmit={(e) => {
      e.preventDefault();
      void createNew();
    }}
  >
    <span class="nf-l" id="nf-to">Save to</span>
    <div class="seg eq" role="group" aria-labelledby="nf-to">
      <button type="button" aria-pressed={newTarget === "userdata"} onclick={() => (newTarget = "userdata")}>Device</button>
      <button type="button" aria-pressed={newTarget === "sdcard"} disabled={targets.sdcard !== null} onclick={() => (newTarget = "sdcard")}>SD card</button>
    </div>
    {#if targets.sdcard}<p class="tel-note">{targets.sdcard}</p>{/if}
    <label for="nf-name">File name</label>
    <div class="nf-row">
      <input
        id="nf-name"
        class="in tel-mono"
        bind:value={newName}
        maxlength="64"
        autocomplete="off"
        autocapitalize="off"
        spellcheck="false"
        aria-invalid={newError === "" ? undefined : "true"}
        aria-describedby="nf-msg"
      />
      <span class="tel-mono">.json</span>
    </div>
    <button type="button" class="btn" onclick={() => (pickOpen = true)}>Choose PIDs ({newChosen.length} of {newDefs.length})</button>
    <p id="nf-msg" class="tel-msg" class:bad={newError !== ""} aria-live="polite">{newError}</p>
  </form>
  {#snippet footer()}
    <button type="button" class="btn" onclick={closeNew}>Cancel</button>
    <button type="button" class="btn pri" aria-disabled={!canNew || newChosen.length === 0} onclick={createNew}>Create file ({newChosen.length})</button>
  {/snippet}
</Sheet>

<style>
  .sb-act {
    margin-top: 14px;
  }
  .sb-empty .btn {
    display: inline-flex;
  }
  .sb-main.file {
    grid-template-columns: 6px minmax(0, 1fr);
  }
  .fname {
    overflow-wrap: anywhere;
    white-space: normal;
  }
  /* In use: a 3px accent bar on the card's left edge and accent text. The selection keeps its own swatch. */
  .sb-row.active .sb-slide {
    box-shadow: inset 3px 0 0 var(--accent);
  }
  .tags {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    gap: 4px 8px;
  }
  .inuse {
    font-size: 0.78rem;
    font-weight: 800;
    color: var(--accent-text);
  }
  .trunc {
    padding: 8px 6px 0;
  }
  .ft:last-child:nth-child(odd) {
    grid-column: 1 / -1;
  }
  .nf {
    display: grid;
    gap: 10px;
  }
  .nf label,
  .nf-l {
    font-size: 0.95rem;
    font-weight: 800;
  }
  .nf-row {
    display: grid;
    grid-template-columns: minmax(0, 1fr) auto;
    align-items: center;
    gap: 8px;
  }
  .nf p {
    margin: 0;
  }
</style>

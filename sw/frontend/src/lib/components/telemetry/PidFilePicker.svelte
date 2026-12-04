<script lang="ts">
  import { onMount } from "svelte";
  import Icon from "$lib/Icon.svelte";
  import { alertStore } from "$lib/alertStore.svelte";
  import { firmwareApi } from "$lib/firmwareApi.svelte";
  import { sdCardStore } from "$lib/sdCardStore.svelte";
  import { vehicleStore } from "$lib/vehicleStore.svelte";
  import {
    MAX_PID_FILES,
    baseName,
    canPick,
    groupPidFiles,
    interpretLoad,
    interpretSave,
    needsSaveCopy,
    parsePidFileList,
    sdNote,
    type PidFile,
    type PidFileList,
  } from "$lib/pidFiles";

  type PickerView = { kind: "loading" } | { kind: "ready"; list: PidFileList } | { kind: "error"; reason: string };
  let view = $state<PickerView>({ kind: "loading" });
  /** A load or a save is in flight: the list is not offered until it answers. */
  let busy = $state(false);
  // Only the newest read may write, so a slow older reply cannot overwrite a newer list.
  let readToken = 0;

  async function read() {
    const mine = ++readToken;
    try {
      const response = await firmwareApi.pidFiles();
      const parsed = response.ok ? parsePidFileList(await response.json().catch(() => null)) : { ok: false as const, reason: `HTTP ${response.status}.` };
      if (mine !== readToken) return;
      view = parsed.ok ? { kind: "ready", list: parsed.list } : { kind: "error", reason: parsed.reason };
    } catch {
      if (mine === readToken) view = { kind: "error", reason: "The device did not answer." };
    }
  }

  onMount(() => void read());

  async function load(file: PidFile) {
    if (view.kind !== "ready" || !canPick(file.path, view.list.activePath, busy)) return;
    busy = true;
    try {
      const response = await firmwareApi.loadPidDefinitions(file.path);
      const outcome = interpretLoad(response.status, await response.json().catch(() => null), file.path);
      if (outcome.kind === "loaded") alertStore.add(`Loaded ${file.name}.`, "success");
      else if (outcome.kind === "loaded-not-saved") alertStore.add(`Loaded ${file.name}, but not as the startup file.`, "warning");
      else alertStore.add(`Could not load ${file.name}: ${outcome.reason}`, "error");
      // A failed refresh is retried by the store itself, so its result is not shown here.
      if (outcome.kind !== "failed") await vehicleStore.refreshDefinitions().catch(() => false);
    } catch {
      alertStore.add(`Could not load ${file.name}. The device did not answer.`, "error");
    } finally {
      await read();
      busy = false;
    }
  }

  async function saveCopy() {
    if (busy) return;
    busy = true;
    try {
      const response = await firmwareApi.savePidDefinitions();
      const outcome = interpretSave(response.status, await response.json().catch(() => null));
      if (outcome.kind === "copied") alertStore.add(`Saved a copy as ${baseName(outcome.path)}. It is the active file now.`, "success");
      else if (outcome.kind === "copy-only") {
        alertStore.add(`Saved a copy as ${baseName(outcome.path)}, but the device still uses the built-in file.`, "warning");
      } else if (outcome.kind === "saved") alertStore.add(`Saved ${baseName(outcome.path)}.`, "success");
      else alertStore.add(`Save failed: ${outcome.reason}`, "error");
    } catch {
      alertStore.add("Save failed. The device did not answer.", "error");
    } finally {
      await read();
      busy = false;
    }
  }
</script>

<section class="fld" aria-labelledby="pf-h">
  <h3 id="pf-h">PID file</h3>
  {#if view.kind === "loading"}
    <p class="tel-note" role="status">Reading PID files.</p>
  {:else if view.kind === "error"}
    <p class="tel-msg bad" role="alert">{view.reason}</p>
    <button type="button" class="btn retry" onclick={read}>Try again</button>
  {:else}
    {@const list = view.list}
    {@const note = sdNote(list.files, sdCardStore.frame?.mounted)}
    <div class="pf-list" aria-busy={busy}>
      {#each groupPidFiles(list.files) as group (group.root)}
        <div class="grp" role="group" aria-label={group.label}>
          <p class="grp-h tel-note">{group.label}</p>
          {#each group.files as file (file.path)}
            {@const isActive = file.path === list.activePath}
            <button
              type="button"
              class="pf"
              class:active={isActive}
              aria-current={isActive ? "true" : undefined}
              aria-disabled={!canPick(file.path, list.activePath, busy)}
              onclick={() => load(file)}
            >
              <span class="pf-name tel-mono">{file.name}</span>
              <span class="pf-tags">
                {#if file.readOnly}<span class="chip"><Icon name="lock" size={14} />Read only</span>{/if}
                {#if isActive}<span class="tel-note">In use</span>{/if}
              </span>
            </button>
          {:else}
            <p class="tel-note bi-msg">No files here.</p>
          {/each}
        </div>
      {:else}
        <p class="tel-note bi-msg">No PID files found.</p>
      {/each}
    </div>
    {#if list.truncated}
      <p class="tel-note">The list stops at {MAX_PID_FILES} files. Some are not shown.</p>
    {/if}
    {#if note}
      <p class="tel-note">{note}</p>
    {/if}
    {#if needsSaveCopy(list)}
      <button type="button" class="btn save-copy" aria-disabled={busy} onclick={saveCopy}>
        <Icon name="floppy-disks" size={18} />Save a copy
      </button>
    {/if}
  {/if}
</section>

<style>
  .fld {
    display: grid;
    gap: 6px;
  }
  .fld h3 {
    margin: 0;
    font-size: 0.95rem;
    font-weight: 800;
  }
  .pf-list {
    display: grid;
    gap: 12px;
  }
  .grp {
    display: grid;
    gap: 4px;
  }
  .grp-h {
    padding: 0 6px;
    font-weight: 700;
  }
  .pf {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    min-height: 48px;
    padding: 0 12px;
    border: 0;
    border-radius: var(--r-sm);
    background: var(--row);
    color: var(--text);
    text-align: left;
    cursor: pointer;
  }
  .pf[aria-disabled='true'],
  .save-copy[aria-disabled='true'] {
    cursor: default;
  }
  /* Active: a 3px accent bar and accent text. The bar is the mark, so the row keeps its fill. */
  .pf.active {
    box-shadow: inset 3px 0 0 var(--accent);
  }
  .pf.active .pf-name {
    color: var(--accent-text);
    font-weight: 800;
  }
  .pf-name {
    min-width: 0;
  }
  .pf-tags {
    display: inline-flex;
    align-items: center;
    gap: 8px;
    flex: none;
  }
  .chip {
    font-size: 0.78rem;
  }
  .retry,
  .save-copy {
    justify-self: start;
    min-height: 44px;
  }
  @media (hover: hover) {
    .pf:not([aria-disabled='true']):hover {
      background: var(--hov);
    }
  }
  .bi-msg {
    padding: 0 6px;
  }
</style>

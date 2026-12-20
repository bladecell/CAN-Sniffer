<script lang="ts">
  import { untrack } from "svelte";
  import Icon from "$lib/Icon.svelte";
  import Sheet from "$lib/components/Sheet.svelte";
  import Dialog from "$lib/components/Dialog.svelte";
  import { alertStore } from "$lib/alertStore.svelte";
  import { ApiError, parseJsonResponseAllowEmpty } from "$lib/api";
  import { firmwareApi } from "$lib/firmwareApi.svelte";
  import { sdCardStore } from "$lib/sdCardStore.svelte";
  import { entryPath, parseListing, uploadPlan, type SdEntry } from "$lib/sdBrowser";
  import { formatBytes } from "$lib/recorderView";
  import { settingsStore } from "$lib/settingsStore.svelte";
  import { checkDtcPath, dtcPathOf, isBinEntry } from "$lib/dtcFile";
  import { checkDashboardsFile, checkDashboardsPath, isJsonEntry } from "$lib/dashboardPersistence";
  import { dashboardDocStore } from "$lib/dashboardDocStore.svelte";

  let { open, onClose }: { open: boolean; onClose: () => void } = $props();

  let parts = $state<string[]>([]);
  let entries = $state<SdEntry[]>([]);
  let truncated = $state(false);
  let status = $state<"loading" | "ok" | "nocard" | "error">("loading");
  let selecting = $state(false);
  let picked = $state<string[]>([]);
  let confirmDelete = $state(false);
  let busy = $state(false);
  let active = $state<string | null>(null);
  let nameDlg = $state<{ kind: "copy" | "rename"; value: string } | null>(null);
  let seq = 0;

  const errorText = (e: unknown) => (e instanceof Error ? e.message : String(e));

  async function load() {
    const mine = ++seq;
    // A shown listing stays up while the next folder loads, so changing folder does not blink.
    if (status !== "ok") status = "loading";
    try {
      const res = await firmwareApi.sdTree(parts.join("/"), { depth: 0, limit: 512 });
      if (mine !== seq) return;
      if (res.status === 404 && parts.length > 0) {
        entries = [];
        truncated = false;
        return void (status = "ok");
      }
      if (res.status === 503) return void (status = "nocard");
      if (!res.ok) return void (status = "error");
      ({ entries, truncated } = parseListing(await res.json()));
      status = "ok";
    } catch {
      if (mine === seq) status = "error";
    }
  }

  // Opening starts at the card root.
  $effect(() => {
    if (!open) return;
    untrack(() => {
      active = null;
      parts = [];
      selecting = false;
      picked = [];
      void load();
    });
  });

  function goTo(depth: number) {
    parts = parts.slice(0, depth);
    picked = [];
    active = null;
    void load();
  }

  function tap(e: SdEntry) {
    if (selecting) picked = picked.includes(e.name) ? picked.filter((n) => n !== e.name) : [...picked, e.name];
    else if (e.dir) {
      parts = [...parts, e.name];
      active = null;
      void load();
    } else active = e.name;
  }

  function toggleSelect() {
    selecting = !selecting;
    picked = [];
    active = null;
  }

  const cur = $derived(entries.find((e) => e.name === active) ?? null);
  /** Firmware path when the selected file can be the DTC file. */
  const curDtcPath = $derived.by(() => {
    if (!cur || !isBinEntry(cur)) return null;
    const path = dtcPathOf(entryPath(parts, cur.name));
    return checkDtcPath(path) === null ? path : null;
  });
  const dtcInUse = $derived(curDtcPath !== null && curDtcPath === settingsStore.doc?.system.dtc_desc_path);
  /** Firmware path when the selected file can be the dashboards file. */
  const curDashPath = $derived.by(() => {
    if (!cur || !isJsonEntry(cur)) return null;
    const path = dtcPathOf(entryPath(parts, cur.name));
    return checkDashboardsPath(path) === null ? path : null;
  });
  const dashInUse = $derived(curDashPath !== null && curDashPath === settingsStore.doc?.system.dashboards_path);
  /** The file is read and checked first, so a wrong .json is never made the layout file. */
  async function useAsDashboards(path: string, rel: string) {
    busy = true;
    const err = await checkDashboardsFile(() => firmwareApi.downloadSdFile(rel));
    busy = false;
    if (err) return void alertStore.add(`Not used: ${sdCardStore.explain(err)}`, "error");
    if (await settingsStore.save("system", { dashboards_path: path }, false)) void dashboardDocStore.sync();
  }
  const nameError = $derived.by(() => {
    const v = nameDlg?.value.trim() ?? "";
    if (v === "") return "Enter a name.";
    if (/[/\\\x00-\x1f]/.test(v) || v.startsWith(".") || v.length > 64) return "Not a valid file name.";
    if (entries.some((e) => e.name === v)) return "A file with this name exists.";
    return "";
  });
  const files = $derived(entries.filter((e) => picked.includes(e.name) && !e.dir));

  async function download() {
    for (const f of files) {
      try {
        const res = await firmwareApi.downloadSdFile(entryPath(parts, f.name));
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        const url = URL.createObjectURL(await res.blob());
        const a = document.createElement("a");
        a.href = url;
        a.download = f.name;
        a.click();
        setTimeout(() => URL.revokeObjectURL(url), 1_000);
      } catch (e) {
        alertStore.add(`Download failed: ${sdCardStore.explain(e)}`, "error");
        return;
      }
    }
  }

  async function saveName() {
    if (!nameDlg || !cur || nameError) return;
    const { kind, value } = nameDlg;
    const from = entryPath(parts, cur.name);
    const to = entryPath(parts, value.trim());
    nameDlg = null;
    busy = true;
    try {
      await parseJsonResponseAllowEmpty(await (kind === "copy" ? firmwareApi.copySdFile : firmwareApi.moveSdFile)(from, to));
      active = value.trim();
    } catch (err) {
      const text = err instanceof ApiError && err.code === "EXISTS" ? "A file with this name exists." : sdCardStore.explain(err);
      alertStore.add(`${kind === "copy" ? "Copy" : "Rename"} failed: ${text}`, "error");
    }
    busy = false;
    await load();
  }

  const ICONS: Record<string, string> = { csv: "file-csv", json: "file-code", bin: "file-binary", png: "file-image", jpg: "file-image", jpeg: "file-image", zip: "file-zipper" };
  const iconFor = (e: SdEntry) => (e.dir ? "folder-closed" : (ICONS[e.name.split(".").pop()?.toLowerCase() ?? ""] ?? "file-lines"));

  const copyName = (n: string) => n.replace(/(\.[^.]*)?$/, " copy$1");

  async function downloadOne(e: SdEntry) {
    picked = [e.name];
    await download();
    picked = [];
  }

  let fileInput: HTMLInputElement | undefined = $state();
  let replace = $state<{ path: string; file: File } | null>(null);
  function chooseUpload(e: Event) {
    const input = e.currentTarget as HTMLInputElement;
    const file = input.files?.[0];
    input.value = "";
    if (!file) return;
    const plan = uploadPlan(parts, entries, file);
    if ("error" in plan) return void alertStore.add(plan.error, "error");
    if (plan.overwrite) replace = { path: plan.path, file };
    else void upload(plan.path, file);
  }
  async function upload(path: string, file: File) {
    replace = null;
    busy = true;
    try {
      await parseJsonResponseAllowEmpty(await firmwareApi.uploadSdFile(path, file));
      alertStore.add(`Uploaded ${file.name}`, "success");
    } catch (err) {
      alertStore.add(`Upload failed: ${sdCardStore.explain(err)}`, "error");
    }
    busy = false;
    await load();
  }

  async function remove() {
    confirmDelete = false;
    busy = true;
    let failed = 0;
    for (const e of entries.filter((x) => picked.includes(x.name))) {
      try {
        await parseJsonResponseAllowEmpty(await firmwareApi.deleteSdFile(entryPath(parts, e.name), e.dir));
      } catch (err) {
        failed++;
        alertStore.add(`Could not delete ${e.name}: ${sdCardStore.explain(err)}`, "error");
      }
    }
    busy = false;
    picked = [];
    active = null;
    if (failed === 0) alertStore.add("Deleted", "success");
    await load();
  }
</script>

<Sheet {open} title="Files" {onClose}>
  <nav class="sdb-crumbs" aria-label="Folder">
    {#each ["SD card", ...parts] as name, i (i)}
      {#if i > 0}<span class="sdb-sep" aria-hidden="true">/</span>{/if}
      <button type="button" class="sdb-crumb" aria-current={i === parts.length ? "page" : undefined} onclick={() => goTo(i)}>{name}</button>
    {/each}
    <button type="button" class="chip sdb-sel" aria-pressed={selecting} onclick={toggleSelect}>{selecting ? "Done" : "Select"}</button>
  </nav>

  <div class="sdb">
    <div class="sdb-main">
      {#if status === "loading"}
        <p class="sdb-none">Reading the card</p>
      {:else if status === "nocard"}
        <p class="sdb-none">No card, or the card is busy.</p>
      {:else if status === "error"}
        <p class="sdb-none">Could not read the folder.</p>
        <button type="button" class="btn" onclick={load}><Icon name="reload" size={16} />Try again</button>
      {:else}
        <div class="sdb-list">
          {#if parts.length > 0}
            <button type="button" class="sdb-row" onclick={() => goTo(parts.length - 1)}>
              <Icon name="folder-arrow-up" size={20} />
              <span class="sdb-nm">Back</span>
            </button>
          {/if}
          {#each entries as e (e.name)}
            {@const on = picked.includes(e.name)}
            <button type="button" class="sdb-row" class:on class:act={!selecting && active === e.name} aria-pressed={selecting ? on : undefined} onclick={() => tap(e)}>
              {#if selecting}<span class="sdb-ck"><Icon name="check" size={14} /></span>{/if}
              <Icon name={iconFor(e)} size={20} />
              <span class="sdb-nm">{e.name}</span>
              {#if !e.dir}<span class="sdb-meta">{formatBytes(e.size)}</span>{:else}<Icon name="chevron-right" size={14} />{/if}
            </button>
          {/each}
          {#if entries.length === 0}<p class="sdb-none">Empty folder</p>{/if}
        </div>
        {#if truncated}<p class="sdb-none">Only the first {entries.length} entries are shown.</p>{/if}
      {/if}
    </div>
    {#if cur && !selecting}
      <aside class="sdb-detail" aria-label="Selected item">
        <Icon name={iconFor(cur)} size={28} />
        <h3>{cur.name}</h3>
        <dl><dt>Path</dt><dd>/{entryPath(parts, cur.name)}</dd><dt>Size</dt><dd>{formatBytes(cur.size)}</dd></dl>
        <div class="sdb-acts">
          {#if curDtcPath !== null}
            <button type="button" class="btn" disabled={busy || dtcInUse || !settingsStore.doc || settingsStore.saving} onclick={() => curDtcPath && settingsStore.save("system", { dtc_desc_path: curDtcPath })}><Icon name="check" size={16} />{dtcInUse ? "DTC file in use" : "Use as DTC file"}</button>
          {/if}
          {#if curDashPath !== null}
            <button type="button" class="btn" disabled={busy || dashInUse || !settingsStore.doc || settingsStore.saving} onclick={() => curDashPath && useAsDashboards(curDashPath, entryPath(parts, cur.name))}><Icon name="check" size={16} />{dashInUse ? "Dashboards file in use" : "Use as dashboards file"}</button>
          {/if}
          <button type="button" class="btn" disabled={busy} onclick={() => downloadOne(cur)}><Icon name="download" size={16} />Download</button>
          <button type="button" class="btn" disabled={busy} onclick={() => (nameDlg = { kind: "copy", value: copyName(cur.name) })}><Icon name="copy" size={16} />Copy</button>
          <button type="button" class="btn" disabled={busy} onclick={() => (nameDlg = { kind: "rename", value: cur.name })}><Icon name="pen-to-square" size={16} />Rename</button>
          <button type="button" class="btn danger" disabled={busy} onclick={() => { picked = [cur.name]; confirmDelete = true; }}><Icon name="trash" size={16} />Delete</button>
        </div>
      </aside>
    {/if}
  </div>

  {#snippet footer()}
    {#if selecting}
      <span class="sdb-count">{picked.length} selected</span>
      <button type="button" class="btn" disabled={files.length === 0 || busy} onclick={download}><Icon name="download" size={16} />Download</button>
      <button type="button" class="btn danger" disabled={picked.length === 0 || busy} onclick={() => (confirmDelete = true)}><Icon name="trash" size={16} />Delete</button>
    {:else}
      <button type="button" class="btn" disabled={status !== "ok" || busy} onclick={() => fileInput?.click()}><Icon name="upload" size={16} />Upload…</button>
      <input bind:this={fileInput} hidden type="file" onchange={chooseUpload} aria-label="Upload a file" />
    {/if}
  {/snippet}
</Sheet>

<Dialog
  open={nameDlg !== null}
  title={nameDlg?.kind === "copy" ? "Copy file" : "Rename file"}
  confirmLabel={nameDlg?.kind === "copy" ? "Copy" : "Rename"}
  onConfirm={saveName}
  onCancel={() => (nameDlg = null)}
>
  {#if nameDlg}
    <input class="in mono" type="text" aria-label="File name" aria-invalid={nameError ? "true" : undefined} bind:value={nameDlg.value} onkeydown={(e) => e.key === "Enter" && saveName()} />
    {#if nameError}<p class="sdb-err">{nameError}</p>{/if}
  {/if}
</Dialog>

<Dialog
  open={replace !== null}
  title="Replace {replace?.file.name}?"
  message="The file on the card is overwritten."
  confirmLabel="Replace"
  danger
  onConfirm={() => replace && upload(replace.path, replace.file)}
  onCancel={() => (replace = null)}
/>

<Dialog
  open={confirmDelete}
  title="Delete {picked.length} {picked.length === 1 ? 'item' : 'items'}?"
  message="Selected folders are deleted with everything inside. This cannot be undone."
  confirmLabel="Delete"
  danger
  onConfirm={remove}
  onCancel={() => { confirmDelete = false; if (!selecting) picked = []; }}
/>

<style>
  .sdb-crumbs { display: flex; flex-wrap: wrap; align-items: center; gap: 2px; margin-bottom: 12px; }
  .sdb-crumb { min-height: 44px; padding: 0 10px; border-radius: var(--r-sm); background: none; border: 0; color: inherit; cursor: pointer; }
  .sdb-crumb[aria-current] { font-weight: 700; }
  .sdb-sep { color: var(--muted); }
  .sdb-sel { margin-left: auto; }
  .sdb { display: grid; gap: 12px; }
  @media (min-width: 720px) { .sdb { grid-template-columns: minmax(0, 1fr) 280px; align-items: start; } .sdb-detail { position: sticky; top: 0; } }
  .sdb-list { display: grid; gap: 6px; }
  .sdb-row.act { color: var(--accent-text); }
  .sdb-row.act::before { content: ""; position: absolute; left: 0; top: 10px; bottom: 10px; width: 3px; border-radius: 2px; background: var(--accent); }
  .sdb-detail { display: grid; gap: 10px; padding: var(--pad-card, 16px); border-radius: var(--r-card, 20px); background: var(--card); -webkit-backdrop-filter: var(--card-blur); backdrop-filter: var(--card-blur); box-shadow: var(--shadow-card); }
  .sdb-detail h3 { margin: 0; overflow-wrap: anywhere; }
  .sdb-detail dl { display: grid; grid-template-columns: auto minmax(0, 1fr); gap: 4px 12px; margin: 0; }
  .sdb-detail dt { color: var(--muted); }
  .sdb-detail dd { margin: 0; text-align: right; overflow-wrap: anywhere; font-variant-numeric: tabular-nums; }
  .sdb-acts { display: grid; grid-template-columns: minmax(0, 1fr); gap: 8px; }
  .sdb-err { color: var(--crit, #ff9a8a); margin: 6px 0 0; font-size: 0.85rem; }
  .sdb-row { display: flex; align-items: center; gap: 12px; width: 100%; min-height: 56px; padding: 6px 14px; border: 0; border-radius: var(--r-sm); background: var(--row); color: inherit; text-align: left; cursor: pointer; position: relative; }
  .sdb-nm { flex: 1; min-width: 0; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
  .sdb-meta, .sdb-count { color: var(--muted); font-size: 0.85rem; font-variant-numeric: tabular-nums; white-space: nowrap; }
  .sdb-count { flex: 1; }
  .sdb-ck { display: grid; place-items: center; width: 24px; height: 24px; border-radius: var(--r-xs); background: var(--ctl); flex: none; }
  .sdb-ck :global(svg) { opacity: 0; }
  .sdb-row.on .sdb-ck { background: var(--accent); color: var(--on-accent); }
  .sdb-row.on .sdb-ck :global(svg) { opacity: 1; }
  .sdb-none { padding: 24px; text-align: center; color: var(--muted); font-weight: 700; }
  @media (prefers-reduced-motion: reduce) { * { transition: none; } }
</style>

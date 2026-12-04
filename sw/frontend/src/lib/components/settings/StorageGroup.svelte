<script lang="ts">
  import { onMount } from "svelte";
  import Icon from "$lib/Icon.svelte";
  import Dialog from "$lib/components/Dialog.svelte";
  import { alertStore } from "$lib/alertStore.svelte";
  import { parseJsonResponse } from "$lib/api";
  import { firmwareApi } from "$lib/firmwareApi.svelte";
  import { SD_UNAVAILABLE_TEXT, sdCardStore } from "$lib/sdCardStore.svelte";
  import { GROUP, ROW, anyShown, parseSdInfo, rowShown, sdView, type RowMeta, type SdInfoWire } from "$lib/settingsModel";
  import { checkDtcUpload, dtcOverrideSize, dtcSourceText } from "$lib/dtcFile";
  import { parseListing } from "$lib/sdBrowser";
  import SdBrowserSheet from "./SdBrowserSheet.svelte";
  import { DTC_FILE, SD_DIRS } from "$lib/sdPaths";
  import SettingRow from "./SettingRow.svelte";

  const FOLDERS = [
    { path: SD_DIRS.config, note: "PID file, DTC override" },
    { path: SD_DIRS.send, note: "saved frame sends" },
    { path: SD_DIRS.rules, note: "CAN rules" },
    { path: SD_DIRS.trips, note: "recorded trips" },
    { path: SD_DIRS.captures, note: "CAN captures" },
  ];

  let { q }: { q: string } = $props();
  const show = (row: RowMeta) => rowShown(q, GROUP.storage, row);
  const errorText = (e: unknown) => (e instanceof Error ? e.message : String(e));

  // GET /sd_card/info is open. 503 means the card is busy (the recorder or a format holds it): retry, not an error.
  type CardState = { kind: "loading" } | { kind: "busy" } | { kind: "error"; message: string } | { kind: "ok"; info: SdInfoWire };
  let card = $state<CardState>({ kind: "loading" });

  async function loadCard() {
    card = { kind: "loading" };
    try {
      const res = await firmwareApi.sdInfo();
      if (res.status === 503) {
        card = { kind: "busy" };
        return;
      }
      const info = parseSdInfo(await parseJsonResponse<unknown>(res));
      card = info === null ? { kind: "error", message: "Unexpected reply" } : { kind: "ok", info };
    } catch (e) {
      card = { kind: "error", message: errorText(e) };
    }
  }
  onMount(() => void loadCard());
  // The live frame says when the card was inserted, removed or given up: re-read the usage then.
  let lastMounted: boolean | undefined;
  $effect(() => {
    const mounted = sdCardStore.frame?.mounted;
    if (mounted !== undefined && lastMounted !== undefined && mounted !== lastMounted) void loadCard();
    lastMounted = mounted;
  });

  const view = $derived(card.kind === "ok" ? sdView(card.info) : null);
  const cardHint = $derived.by(() => {
    switch (card.kind) {
      case "loading":
        return "Reading the card";
      case "busy":
        return "The card is busy (recording or formatting). Try again in a moment.";
      case "error":
        return `Could not read the card: ${card.message}`;
      case "ok":
        if (view?.kind === "no-card") return "No card in the slot. Insert one, then check again.";
        if (view?.kind === "unavailable") return SD_UNAVAILABLE_TEXT;
        if (view?.kind === "not-mounted") return "The card is present but not mounted. Check the card, then check again.";
        return `${view?.kind === "ok" ? view.usedGb : ""} of ${view?.kind === "ok" ? view.totalGb : ""} GB used`;
    }
  });

  // DTC descriptions: the card copy when present, else the built-in copy. Read only while the card answers.
  const cardOk = $derived(view?.kind === "ok");
  let dtcOverride = $state<number | null>(null);
  let dtcRead = $state<"idle" | "ok" | "error">("idle");
  async function loadDtc() {
    try {
      const res = await firmwareApi.sdTree(SD_DIRS.config, { depth: 0, limit: 512 });
      if (res.status === 404) {
        dtcOverride = null;
      } else if (res.ok) {
        dtcOverride = dtcOverrideSize(parseListing(await res.json()).entries);
      } else {
        dtcRead = "error";
        return;
      }
      dtcRead = "ok";
    } catch {
      dtcRead = "error";
    }
  }
  $effect(() => {
    if (cardOk) void loadDtc();
  });
  const dtcText = $derived.by(() => {
    if (card.kind === "loading") return "Checking";
    if (!cardOk) return dtcSourceText(null);
    if (dtcRead === "error") return "Could not read the card";
    if (dtcRead === "idle") return "Checking";
    return dtcSourceText(dtcOverride);
  });

  let dtcInput: HTMLInputElement | undefined = $state();
  let dtcBusy = $state(false);
  let confirmDtc = $state(false);
  async function uploadDtc(e: Event) {
    const input = e.currentTarget as HTMLInputElement;
    const file = input.files?.[0];
    input.value = "";
    if (!file) return;
    const problem = checkDtcUpload(file.size);
    if (problem) return void alertStore.add(problem, "error");
    dtcBusy = true;
    try {
      await parseJsonResponse<unknown>(await firmwareApi.createSdDirectory(SD_DIRS.config));
      await parseJsonResponse<unknown>(await firmwareApi.uploadSdFile(DTC_FILE, file));
      alertStore.add("Descriptions replaced", "success");
      await loadDtc();
    } catch (err) {
      alertStore.add(`Upload failed: ${errorText(err)}`, "error");
    } finally {
      dtcBusy = false;
    }
  }
  async function removeDtc() {
    confirmDtc = false;
    dtcBusy = true;
    try {
      const res = await firmwareApi.deleteSdFile(DTC_FILE);
      if (!res.ok && res.status !== 404) await parseJsonResponse(res);
      alertStore.add("Built-in descriptions in use", "success");
      await loadDtc();
    } catch (err) {
      alertStore.add(`Remove failed: ${errorText(err)}`, "error");
    } finally {
      dtcBusy = false;
    }
  }

  let browsing = $state(false);
  let browseAt = $state<string[]>([]);
  const browse = (path: string) => {
    browseAt = path === "" ? [] : path.split("/");
    browsing = true;
  };
  let confirmFormat = $state(false);
  let formatting = $state(false);
  async function format() {
    confirmFormat = false;
    formatting = true;
    try {
      await parseJsonResponse<unknown>(await firmwareApi.formatSdCard());
      alertStore.add("SD card formatted", "success");
      await loadCard();
    } catch (e) {
      alertStore.add(`Format failed: ${errorText(e)}`, "error");
    } finally {
      formatting = false;
    }
  }
</script>

<div class="st-sec">
  <h2>Card</h2>
  {#if anyShown(q, GROUP.storage, [ROW.sdStatus, ROW.sdUsage])}
  <div class="st-list">
    {#if show(ROW.sdStatus) && sdCardStore.statusText}
      <SettingRow title={ROW.sdStatus.title} hint={sdCardStore.unavailable ? SD_UNAVAILABLE_TEXT : "Updates when the card is inserted or removed."}>
        <span class="st-val">{sdCardStore.statusText}</span>
      </SettingRow>
    {/if}
    {#if show(ROW.sdUsage)}
      <SettingRow title={ROW.sdUsage.title} hint={cardHint} stack>
        {#if view?.kind === "ok"}
          <div class="st-meter" role="meter" aria-label="Card used" aria-valuemin="0" aria-valuemax="100" aria-valuenow={view.percent}>
            <i style="width: {view.percent}%"></i>
          </div>
        {:else if card.kind === "busy" || card.kind === "error"}
          <button type="button" class="btn sm" onclick={loadCard}><Icon name="reload" size={16} />Check again</button>
        {/if}
      </SettingRow>
    {/if}
  </div>
  {/if}
</div>

<div class="st-sec">
  <h2>Files</h2>
  {#if anyShown(q, GROUP.storage, [ROW.sdFolders, ROW.dtcFile, ROW.sdBrowse, ROW.sdFormat])}
  <div class="st-list">
    {#if show(ROW.sdFolders)}
      <SettingRow title={ROW.sdFolders.title} stack>
        <div class="st-btns">
          {#each FOLDERS as f (f.path)}
            <button type="button" class="btn sm" onclick={() => browse(f.path)} disabled={!cardOk}><Icon name="folder-closed" size={16} />/{f.path}<span class="st-fnote">{f.note}</span></button>
          {/each}
        </div>
      </SettingRow>
    {/if}
    {#if show(ROW.dtcFile)}
      <SettingRow title={ROW.dtcFile.title} stack>
        <div class="st-btns">
          <span class="st-val">{dtcText}</span>
          <button type="button" class="btn sm" onclick={() => dtcInput?.click()} disabled={!cardOk || dtcBusy}><Icon name="upload" size={16} />Upload…</button>
          {#if dtcOverride !== null}
            <button type="button" class="btn sm danger" onclick={() => (confirmDtc = true)} disabled={dtcBusy}><Icon name="trash" size={16} />Remove</button>
          {/if}
          <button type="button" class="btn sm" onclick={() => browse(SD_DIRS.config)} disabled={!cardOk}><Icon name="folder-open" size={16} />Browse</button>
        </div>
        <input bind:this={dtcInput} hidden type="file" accept=".bin,application/octet-stream" onchange={uploadDtc} aria-label={ROW.dtcFile.title} />
      </SettingRow>
    {/if}
    {#if show(ROW.sdBrowse) && view?.kind === "ok"}
      <SettingRow title={ROW.sdBrowse.title}>
        <button type="button" class="btn" onclick={() => browse("")}><Icon name="folder-open" size={16} />Browse…</button>
      </SettingRow>
    {/if}
    {#if show(ROW.sdFormat)}
      <SettingRow title={ROW.sdFormat.title} hint="Erases every file on the card. Trips and PID files are lost.">
        <button type="button" class="btn danger" onclick={() => (confirmFormat = true)} disabled={formatting}>
          <Icon name="trash" size={16} />Format…
        </button>
      </SettingRow>
    {/if}
  </div>
  {/if}
</div>

<SdBrowserSheet open={browsing} start={browseAt} onClose={() => (browsing = false)} />

<Dialog
  open={confirmDtc}
  title="Remove the SD override?"
  message="The built-in descriptions are used again."
  confirmLabel="Remove override"
  danger
  onConfirm={removeDtc}
  onCancel={() => (confirmDtc = false)}
/>

<Dialog
  open={confirmFormat}
  title="Format the SD card?"
  message="Every file on the card is deleted for good, including trips and PID files. This cannot be undone."
  confirmLabel="Format card"
  danger
  onConfirm={format}
  onCancel={() => (confirmFormat = false)}
/>

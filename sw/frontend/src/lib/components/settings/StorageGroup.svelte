<script lang="ts">
  import { untrack } from "svelte";
  import Icon from "$lib/Icon.svelte";
  import Dialog from "$lib/components/Dialog.svelte";
  import { alertStore } from "$lib/alertStore.svelte";
  import { connectionStore } from "$lib/connectionStore.svelte";
  import { parseJsonResponse } from "$lib/api";
  import { firmwareApi } from "$lib/firmwareApi.svelte";
  import { SD_UNAVAILABLE_TEXT, sdCardStore } from "$lib/sdCardStore.svelte";
  import { settingsStore } from "$lib/settingsStore.svelte";
  import { GROUP, ROW, anyShown, parseSdInfo, rowShown, sdView, type RowMeta, type SdInfoWire, type SettingsDoc } from "$lib/settingsModel";
  import { DTC_BUILTIN, dtcDbView, dtcSourceText, parseDtcDb, type DtcDbView } from "$lib/dtcFile";
  import { DASHBOARDS_DEVICE, SD_DASHBOARDS, dashboardsSourceText, saveToCard } from "$lib/dashboardPersistence";
  import { dashboardDocStore } from "$lib/dashboardDocStore.svelte";
  import SdBrowserSheet from "./SdBrowserSheet.svelte";
  import SettingRow from "./SettingRow.svelte";

  let { q, doc, canUse }: { q: string; doc: SettingsDoc | null; canUse: boolean } = $props();
  const show = (row: RowMeta) => rowShown(q, GROUP.storage, row);
  const errorText = (e: unknown) => (e instanceof Error ? e.message : String(e));
  const online = $derived(connectionStore.reachable);

  // GET /sd_card/info is open. 503 means the card is busy (the recorder or a format holds it): retry, not an error.
  type CardState = { kind: "idle" } | { kind: "loading" } | { kind: "busy" } | { kind: "error"; message: string } | { kind: "ok"; info: SdInfoWire };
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
  // Read only while the device answers. Offline the card shows its idle state, not an error.
  $effect(() => {
    if (online) untrack(() => void loadCard());
    else card = { kind: "idle" };
  });
  // The live frame says when the card was inserted, removed or given up: re-read the usage then.
  let lastMounted: boolean | undefined;
  $effect(() => {
    const mounted = sdCardStore.frame?.mounted;
    if (mounted !== undefined && lastMounted !== undefined && mounted !== lastMounted && online) void loadCard();
    lastMounted = mounted;
  });
  // A sheet or dialog that would call the device closes when the link goes.
  $effect(() => {
    if (!online) {
      browsing = false;
      confirmFormat = false;
    }
  });

  const view = $derived(card.kind === "ok" ? sdView(card.info) : null);
  const cardHint = $derived.by(() => {
    switch (card.kind) {
      case "idle":
        return "Not connected";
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

  // DTC descriptions: system.dtc_desc_path. A card file is chosen in Browse files.
  const dtcPath = $derived(doc?.system.dtc_desc_path ?? null);
  // GET /dtc/db (gated) says which file lookups use, how many codes it has and why a card file was skipped.
  let dtcDb = $state<DtcDbView | null>(null);
  async function loadDtcDb() {
    try {
      const r = parseDtcDb(await parseJsonResponse<unknown>(await firmwareApi.dtcDb()));
      dtcDb = r === null ? null : dtcDbView(r);
    } catch {
      dtcDb = null;
    }
  }
  $effect(() => {
    if (online && canUse && dtcPath !== null) void loadDtcDb();
  });
  const dtcText = $derived(
    dtcPath === null
      ? !canUse ? "Log in to change" : settingsStore.loadError ? "Could not read the settings" : "Reading settings"
      : (dtcDb?.text ?? dtcSourceText(dtcPath)),
  );
  const dtcHelp = $derived(
    "Maps trouble codes such as P0301 to the text shown in Diagnostics. The built-in copy is used unless a valid .bin on the card is chosen in Browse files below." +
      (dtcDb?.problem ? ` ${dtcDb.problem.detail}` : ""),
  );

  // Dashboards layout: system.dashboards_path, the device flash unless a card .json is chosen in Browse files.
  const dashPath = $derived(doc?.system.dashboards_path ?? null);
  const dashText = $derived(
    dashPath !== null ? dashboardsSourceText(dashPath)
      : !canUse ? "Log in to change" : doc ? "Device" : settingsStore.loadError ? "Could not read the settings" : "Reading settings",
  );
  async function useDeviceDashboards() {
    if (await settingsStore.save("system", { dashboards_path: DASHBOARDS_DEVICE }, false)) void dashboardDocStore.sync();
  }
  // Copies the current layout to the card, then points the setting at it. The device copy stays.
  let savingToCard = $state(false);
  async function saveDashboardsToCard() {
    savingToCard = true;
    try {
      const dir = await firmwareApi.createSdDirectory("config/ui");
      if (!dir.ok) return void alertStore.add(`Not saved: ${sdCardStore.explain(`Folder failed (HTTP ${dir.status}).`)}`, "error");
      const err = await saveToCard(dashboardDocStore.current(), (path, blob) => firmwareApi.uploadSdFile(path, blob));
      if (err) return void alertStore.add(`Not saved: ${sdCardStore.explain(err)}`, "error");
      if (await settingsStore.save("system", { dashboards_path: SD_DASHBOARDS }, false)) void dashboardDocStore.sync();
    } finally {
      savingToCard = false;
    }
  }

  let browsing = $state(false);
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
          <button type="button" class="btn sm" onclick={loadCard} disabled={!online}><Icon name="reload" size={16} />Check again</button>
        {/if}
      </SettingRow>
    {/if}
  </div>
  {/if}
</div>

<div class="st-sec">
  <h2>Files</h2>
  {#if anyShown(q, GROUP.storage, [ROW.dtcFile, ROW.dashboardsFile, ROW.sdBrowse, ROW.sdFormat])}
  <div class="st-list">
    {#if show(ROW.dtcFile)}
      <SettingRow title={ROW.dtcFile.title} hint={dtcText} help={dtcHelp}>
        {#if dtcDb?.problem}<span class="chip c-warn"><Icon name="triangle-exclamation" size={14} />{dtcDb.problem.label}</span>{/if}
        <button type="button" class="btn sm" onclick={() => settingsStore.save("system", { dtc_desc_path: DTC_BUILTIN })} disabled={!online || dtcPath === null || dtcPath === DTC_BUILTIN || settingsStore.saving}>Use built-in</button>
      </SettingRow>
    {/if}
    {#if show(ROW.dashboardsFile)}
      <SettingRow title={ROW.dashboardsFile.title} hint={dashText} help="Stores your dashboards and their cards. The copy on the device is used unless a .json on the card is chosen in Browse files below.">
        {#if dashPath === DASHBOARDS_DEVICE}
          <button type="button" class="btn sm" onclick={saveDashboardsToCard} disabled={!online || view?.kind !== "ok" || sdCardStore.unavailable || savingToCard || settingsStore.saving}>Save to SD card</button>
        {/if}
        <button type="button" class="btn sm" onclick={useDeviceDashboards} disabled={!online || dashPath === null || dashPath === DASHBOARDS_DEVICE || settingsStore.saving}>Use device</button>
      </SettingRow>
    {/if}
    {#if show(ROW.sdBrowse) && view?.kind === "ok"}
      <SettingRow title={ROW.sdBrowse.title}>
        <button type="button" class="btn" onclick={() => (browsing = true)} disabled={!online}><Icon name="folder-open" size={16} />Browse…</button>
      </SettingRow>
    {/if}
    {#if show(ROW.sdFormat)}
      <SettingRow title={ROW.sdFormat.title} hint="Erases every file on the card. Trips and PID files are lost.">
        <button type="button" class="btn danger" onclick={() => (confirmFormat = true)} disabled={!online || formatting}>
          <Icon name="trash" size={16} />Format…
        </button>
      </SettingRow>
    {/if}
  </div>
  {/if}
</div>

<SdBrowserSheet open={browsing} onClose={() => (browsing = false)} />

<Dialog
  open={confirmFormat}
  title="Format the SD card?"
  message="Every file on the card is deleted for good, including trips and PID files. This cannot be undone."
  confirmLabel="Format card"
  danger
  onConfirm={format}
  onCancel={() => (confirmFormat = false)}
/>

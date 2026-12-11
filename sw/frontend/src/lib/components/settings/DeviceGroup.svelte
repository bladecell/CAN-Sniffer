<script lang="ts">
  import { onMount } from "svelte";
  import Icon from "$lib/Icon.svelte";
  import Dialog from "$lib/components/Dialog.svelte";
  import { alertStore } from "$lib/alertStore.svelte";
  import { parseJsonResponse } from "$lib/api";
  import { firmwareApi } from "$lib/firmwareApi.svelte";
  import { otaUpdate } from "$lib/otaUpdate.svelte";
  import type { OtaTarget } from "$lib/types";
  import { vehicleStore } from "$lib/vehicleStore.svelte";
  import { compareVersion, fetchLatestRelease, RELEASE_TARGETS, type LatestRelease, type ReleaseTarget } from "$lib/releaseCheck";
  import Checkbox from "$lib/components/Checkbox.svelte";
  import { settingsStore } from "$lib/settingsStore.svelte";
  import { GROUP, ROW, formatUptime, anyShown, rowShown, type RowMeta, type SettingsDoc } from "$lib/settingsModel";
  import SettingRow from "./SettingRow.svelte";

  let { q, doc }: { q: string; doc: SettingsDoc | null } = $props();
  const debug = $derived(doc?.can.debug ?? null);
  const show = (row: RowMeta) => rowShown(q, GROUP.device, row);
  const errorText = (e: unknown) => (e instanceof Error ? e.message : String(e));
  const KB = 1024;

  // GET /system is open (no login), so the figures load without a session.
  onMount(() => void vehicleStore.requestSystem());
  const sys = $derived(vehicleStore.system);
  const loaded = $derived(sys.api_version > 0);

  let pickTarget: OtaTarget = "firmware";
  let fileInput: HTMLInputElement | undefined = $state();
  let pending = $state<{ target: OtaTarget; file: File } | null>(null);
  const otaPhase = $derived(otaUpdate.phase);
  const otaBusy = $derived(otaPhase.kind !== "idle" && otaPhase.kind !== "error");
  const otaError = $derived(otaPhase.kind === "error" ? otaPhase.message : undefined);
  const otaMoving = $derived(otaPhase.kind === "downloading" || otaPhase.kind === "uploading");
  const otaPercent = $derived(otaPhase.kind === "downloading" || otaPhase.kind === "uploading" ? (otaPhase.total > 0 ? Math.floor((otaPhase.sent * 100) / otaPhase.total) : 0) : 0);
  const otaLine = $derived.by(() => {
    if (otaPhase.kind === "downloading") return `Downloading ${otaPhase.name}${otaPhase.total > 0 ? `, ${otaPercent}%` : ""}`;
    if (otaPhase.kind === "uploading") return `Uploading ${otaPhase.name}, ${otaPercent}%`;
    if (otaPhase.kind === "verifying") return `Checking ${otaPhase.name}`;
    if (otaPhase.kind === "rebooting") return otaPhase.target === "www" ? "Restarting. The page reloads when it is back." : "Restarting. The page reconnects when the device is back.";
    return "";
  });
  const kindLabel = (target: OtaTarget) => (target === "www" ? "web interface" : "firmware");
  const pendingTitle = $derived(pending ? `Install ${kindLabel(pending.target)}?` : "");
  const pendingMessage = $derived(
    pending ? `${pending.file.name} replaces the ${kindLabel(pending.target)}. ${pending.target === "www" ? "The page reloads when it is done." : "The device restarts when it is done."}` : undefined,
  );

  // The browser reads the public release feed; the device never contacts GitHub.
  let release = $state<LatestRelease | null>(null);
  let releaseError = $state("");
  let checking = $state(false);
  async function checkRelease() {
    checking = true;
    releaseError = "";
    try {
      release = await fetchLatestRelease();
    } catch (e) {
      release = null;
      releaseError = errorText(e);
    } finally {
      checking = false;
    }
  }
  const installedVersion = (target: ReleaseTarget) => (target === "firmware" ? sys.app_version : __WEB_VERSION__);
  /** Not a version (git hash) counts as an update: the installed build cannot be compared. */
  const releaseStatus = (target: ReleaseTarget) => {
    if (!release) return null;
    const cmp = compareVersion(installedVersion(target), release.version);
    return cmp === "older" || cmp === "unknown" ? "available" : "current";
  };
  const releaseLabel = { firmware: "Firmware", web: "Web interface" } satisfies Record<ReleaseTarget, string>;
  let installPending = $state<{ target: ReleaseTarget; version: string } | null>(null);
  const installTitle = $derived(installPending ? `Install ${releaseLabel[installPending.target].toLowerCase()} ${installPending.version}?` : "");
  const installMessage = $derived(
    installPending ? `Downloads it from GitHub, then replaces the ${releaseLabel[installPending.target].toLowerCase()}. ${installPending.target === "web" ? "The page reloads when it is done." : "The device restarts when it is done."}` : undefined,
  );

  function chosen(event: Event) {
    const input = event.currentTarget as HTMLInputElement;
    const file = input.files?.[0];
    input.value = "";
    if (file) pending = { target: pickTarget, file };
  }
  function confirmInstall() {
    const next = installPending;
    installPending = null;
    if (next) void otaUpdate.installRelease(next.target, next.version);
  }
  function confirmUpdate() {
    const next = pending;
    pending = null;
    if (next) void otaUpdate.start(next.target, next.file);
  }

  let confirmRestart = $state(false);
  let restarting = $state(false);
  async function restart() {
    confirmRestart = false;
    try {
      await parseJsonResponse<unknown>(await firmwareApi.reboot());
      restarting = true;
      alertStore.add("Restarting. Settings are kept.", "success");
    } catch (e) {
      alertStore.add(`Restart failed: ${errorText(e)}`, "error");
    }
  }
</script>

{#if anyShown(q, GROUP.device, [ROW.firmware, ROW.webUi, ROW.update])}
<div class="st-sec">
  <h2>Firmware</h2>
  <div class="st-list">
    {#if show(ROW.firmware)}
      <SettingRow title={ROW.firmware.title} hint={loaded ? `API version ${sys.api_version}` : "Reading the device"} inline>
        <span class="st-val">{loaded && sys.app_version ? sys.app_version : "Unknown"}</span>
      </SettingRow>
    {/if}
    {#if show(ROW.webUi)}
      <SettingRow title={ROW.webUi.title} inline><span class="st-val">{__WEB_VERSION__}</span></SettingRow>
    {/if}
    {#if show(ROW.update)}
      {#snippet progress()}
        {#if otaLine}
          {#if otaMoving}
            <div class="st-meter" role="progressbar" aria-label={otaPhase.kind === "downloading" ? "Download" : "Upload"} aria-valuemin="0" aria-valuemax="100" aria-valuenow={otaPercent}>
              <i style="width: {otaPercent}%"></i>
            </div>
          {/if}
          <p class="st-hint" aria-live="polite">{otaLine}</p>
        {/if}
      {/snippet}
      <SettingRow title={ROW.update.title} stack error={otaError} below={progress}>
        <div class="st-ctl">
          <button type="button" class="btn" onclick={() => { pickTarget = "firmware"; fileInput?.click(); }} disabled={otaBusy}>
            <Icon name="upload" size={16} />Firmware
          </button>
          <button type="button" class="btn" onclick={() => { pickTarget = "www"; fileInput?.click(); }} disabled={otaBusy}>
            <Icon name="upload" size={16} />Web interface
          </button>
        </div>
        <input bind:this={fileInput} type="file" accept=".bin" hidden onchange={chosen} />
      </SettingRow>
      {#snippet releaseDetails()}
        {#if release}
          {#each RELEASE_TARGETS as target (target)}
            {@const asset = release.assets[target]}
            <div class="st-rel">
              <span class="st-val">{releaseLabel[target]} {installedVersion(target) || "Unknown"}</span>
              {#if releaseStatus(target) === "available"}
                <span class="chip c-warn"><Icon name="download" size={14} />Update available</span>
              {:else if releaseStatus(target) === "current"}
                <span class="chip c-ok"><Icon name="check" size={14} />Up to date</span>
              {/if}
              {#if asset}
                {#if releaseStatus(target) === "available"}
                  <button type="button" class="btn sm pri" onclick={() => (installPending = { target, version: release?.version ?? "" })} disabled={otaBusy}>Install</button>
                {/if}
                <a class="btn sm" href={asset.url} rel="noopener">Download</a>
              {:else}
                <span class="st-hint">Not in this release</span>
              {/if}
            </div>
          {/each}
          {#if release.notes}<p class="st-notes">{release.notes}</p>{/if}
          <a class="st-hint" href={release.pageUrl} rel="noopener">Release page</a>
        {/if}
      {/snippet}
      <SettingRow title="Latest release" hint={release ? `v${release.version}` : undefined} error={releaseError} below={release ? releaseDetails : undefined}>
        <div class="st-ctl">
          <button type="button" class="btn" onclick={checkRelease} disabled={checking || otaBusy}>
            <Icon name="reload" size={16} />{checking ? "Checking" : "Check for updates"}
          </button>
        </div>
      </SettingRow>
    {/if}
  </div>
</div>
{/if}

{#if anyShown(q, GROUP.device, [ROW.uptime, ROW.lastReset, ROW.freeMemory, ROW.debugMode, ROW.restart])}
<div class="st-sec">
  <h2>System</h2>
  <div class="st-list">
    {#if show(ROW.uptime)}
      <SettingRow title={ROW.uptime.title} inline><span class="st-val">{loaded ? formatUptime(sys.uptime_s) : "-"}</span></SettingRow>
    {/if}
    {#if show(ROW.lastReset)}
      <SettingRow title={ROW.lastReset.title} inline><span class="st-val">{loaded && sys.restart_reason ? sys.restart_reason : "-"}</span></SettingRow>
    {/if}
    {#if show(ROW.freeMemory)}
      <SettingRow title={ROW.freeMemory.title} hint="All heaps, PSRAM included." inline>
        <span class="st-val">{loaded ? `${Math.round(sys.heap_free / KB)} KB` : "-"}</span>
      </SettingRow>
    {/if}
    {#if debug !== null && show(ROW.debugMode)}
      <SettingRow inline title={ROW.debugMode.title} hint="Loopback and a simulated bus instead of the car: fake data, and the device never sleeps. Takes effect after a restart.">
        <Checkbox aria-label={ROW.debugMode.title} checked={debug} disabled={settingsStore.saving} onchange={(v) => settingsStore.save("can", { debug: v })} />
      </SettingRow>
    {/if}
    {#if show(ROW.restart)}
      <SettingRow inline title={ROW.restart.title} hint="Keeps all settings. The page reconnects when the device is back." boxed>
        <button type="button" class="btn" onclick={() => (confirmRestart = true)} disabled={restarting || otaBusy}>
          <Icon name="reload" size={16} />Restart device
        </button>
      </SettingRow>
    {/if}
  </div>
</div>
{/if}

<Dialog
  open={confirmRestart}
  title="Restart the device?"
  message="The device restarts within a second. Logging and polling stop until it is back."
  confirmLabel="Restart"
  onConfirm={restart}
  onCancel={() => (confirmRestart = false)}
/>

<Dialog
  open={installPending !== null}
  title={installTitle}
  message={installMessage}
  confirmLabel="Install"
  onConfirm={confirmInstall}
  onCancel={() => (installPending = null)}
/>

<Dialog
  open={pending !== null}
  title={pendingTitle}
  message={pendingMessage}
  confirmLabel="Install"
  onConfirm={confirmUpdate}
  onCancel={() => (pending = null)}
/>

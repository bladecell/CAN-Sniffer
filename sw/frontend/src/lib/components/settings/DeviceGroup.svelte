<script lang="ts">
  import { untrack } from "svelte";
  import Icon from "$lib/Icon.svelte";
  import Dialog from "$lib/components/Dialog.svelte";
  import { alertStore } from "$lib/alertStore.svelte";
  import { connectionStore } from "$lib/connectionStore.svelte";
  import { parseJsonResponse } from "$lib/api";
  import { firmwareApi } from "$lib/firmwareApi.svelte";
  import { otaUpdate } from "$lib/otaUpdate.svelte";
  import type { OtaTarget } from "$lib/types";
  import { vehicleStore } from "$lib/vehicleStore.svelte";
  import { crashReport } from "$lib/crashReportStore.svelte";
  import { fetchReleases, rowState, type ReleaseFeed, type ReleaseTarget, type TargetRelease } from "$lib/releaseCheck";
  import Checkbox from "$lib/components/Checkbox.svelte";
  import { settingsStore } from "$lib/settingsStore.svelte";
  import { GROUP, ROW, formatInternalRam, formatUptime, anyShown, rowShown, type RowMeta, type SettingsDoc } from "$lib/settingsModel";
  import SettingRow from "./SettingRow.svelte";
  import { onboarding } from "$lib/onboardingState.svelte";

  let { q, doc }: { q: string; doc: SettingsDoc | null } = $props();
  const debug = $derived(doc?.can.debug ?? null);
  const show = (row: RowMeta) => rowShown(q, GROUP.device, row);
  const errorText = (e: unknown) => (e instanceof Error ? e.message : String(e));

  // GET /system is open (no login), so the figures load without a session. Only while the device answers.
  const online = $derived(connectionStore.reachable);
  $effect(() => {
    if (online) untrack(() => void vehicleStore.requestSystem());
    else {
      // Dialogs that would send a file or restart the device close with the link.
      confirmRestart = false;
      confirmErase = false;
      pending = null;
      installPending = null;
    }
  });
  const sys = $derived(vehicleStore.system);
  const crash = $derived(sys.crash?.present ? sys.crash : null);
  let confirmErase = $state(false);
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
  const otaTarget = $derived(otaPhase.kind === "idle" ? null : otaPhase.target);
  const kindLabel = (target: OtaTarget) => (target === "www" ? "app" : "firmware");
  const pendingTitle = $derived(pending ? `Install ${kindLabel(pending.target)}?` : "");
  const pendingMessage = $derived(
    pending ? `${pending.file.name} replaces the ${kindLabel(pending.target)}. ${pending.target === "www" ? "The page reloads when it is done." : "The device restarts when it is done."}` : undefined,
  );

  // The browser reads the public release list; the device never contacts GitHub.
  // Each row shows its own status after its own check; one list request serves both rows.
  let feed = $state<ReleaseFeed | null>(null);
  let checked = $state<Record<ReleaseTarget, boolean>>({ firmware: false, web: false });
  let checking = $state<ReleaseTarget | null>(null);
  let releaseError = $state("");
  let errorRow = $state<ReleaseTarget | null>(null);
  async function checkRelease(target: ReleaseTarget) {
    checking = target;
    releaseError = "";
    errorRow = null;
    checked[target] = false;
    try {
      feed = await fetchReleases();
      checked[target] = true;
    } catch (e) {
      releaseError = errorText(e);
      errorRow = target;
    } finally {
      checking = null;
    }
  }
  const installedVersion = (target: ReleaseTarget) => (target === "firmware" ? sys.app_version : __WEB_VERSION__);
  const releaseLabel = { firmware: "Firmware", web: "App" } satisfies Record<ReleaseTarget, string>;
  let installPending = $state<TargetRelease | null>(null);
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
    if (next) void otaUpdate.installRelease(next);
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

{#snippet uploadRow(target: OtaTarget, title: string)}
  <SettingRow inline boxed {title} error={otaTarget === target ? otaError : undefined} below={otaTarget === target && otaLine ? progress : undefined}>
    <button type="button" class="btn" onclick={() => { pickTarget = target; fileInput?.click(); }} disabled={otaBusy || !online}>
      <Icon name="upload" size={16} />Choose file
    </button>
  </SettingRow>
{/snippet}

{#snippet versionRow(target: ReleaseTarget, title: string, hint: string)}
  {@const rel = feed?.[target]}
  {@const state = rowState(installedVersion(target), rel, checked[target])}
  {#snippet badge()}
    {#if state === "current"}<span class="chip c-ok"><Icon name="check" size={14} />Up to date</span>{/if}
    {#if state === "update"}<span class="chip c-warn"><Icon name="download" size={14} />Update available</span>{/if}
    {#if state === "unavailable"}<span class="chip">Not available</span>{/if}
  {/snippet}
  <SettingRow inline boxed {title} {hint} {badge} error={errorRow === target ? releaseError : undefined}>
    {#if state === "update" && rel}
      <button type="button" class="btn pri" onclick={() => (installPending = rel)} disabled={otaBusy || !online}>Update</button>
    {:else}
      <button type="button" class="btn" onclick={() => checkRelease(target)} disabled={checking !== null || otaBusy}>
        <Icon name="reload" size={16} />{checking === target ? "Checking" : "Check for updates"}
      </button>
    {/if}
  </SettingRow>
{/snippet}

{#if anyShown(q, GROUP.device, [ROW.firmware, ROW.webUi])}
<div class="st-sec">
  <h2>Firmware</h2>
  <div class="st-list">
    {#if show(ROW.firmware)}
      {@render versionRow("firmware", ROW.firmware.title, loaded ? `${sys.app_version || "Unknown"} · API ${sys.api_version}` : online ? "Reading the device" : "Not connected")}
    {/if}
    {#if show(ROW.webUi)}
      {@render versionRow("web", ROW.webUi.title, __WEB_VERSION__ || "Unknown")}
    {/if}
  </div>
</div>
{/if}

{#if show(ROW.update)}
<div class="st-sec">
  <h2>Update</h2>
  <div class="st-list">
    {@render uploadRow("firmware", "Upload firmware")}
    {@render uploadRow("www", "Upload app")}
    <input bind:this={fileInput} type="file" accept=".bin" hidden onchange={chosen} />
  </div>
</div>
{/if}

{#if anyShown(q, GROUP.device, [ROW.uptime, ROW.lastReset, ROW.crashReport, ROW.freeMemory, ROW.debugMode, ROW.setup, ROW.restart])}
<div class="st-sec">
  <h2>System</h2>
  <div class="st-list">
    {#if show(ROW.uptime)}
      <SettingRow title={ROW.uptime.title} inline><span class="st-val">{loaded ? formatUptime(sys.uptime_s) : "-"}</span></SettingRow>
    {/if}
    {#if show(ROW.lastReset)}
      <SettingRow title={ROW.lastReset.title} inline><span class="st-val">{loaded && sys.restart_reason ? sys.restart_reason : "-"}</span></SettingRow>
    {/if}
    {#if show(ROW.crashReport)}
      {#if crash}
        <SettingRow inline boxed title={ROW.crashReport.title} hint="Crash reason, firmware, build ID and a memory copy. Sent only by you.">
          {#snippet badge()}<span class="chip c-crit"><Icon name="triangle-exclamation" size={14} />Stored</span>{/snippet}
          <button type="button" class="btn icon" id="crash-report" aria-label="Download report" title="Download report" aria-disabled={crashReport.busy} onclick={() => void crashReport.download()}>
            <Icon name="download" size={18} />
          </button>
          <button type="button" class="btn icon" aria-label="Email report" title="Email report" aria-disabled={crashReport.busy} onclick={() => void crashReport.email()}>
            <Icon name="paper-plane" size={18} />
          </button>
          <button type="button" class="btn icon danger" aria-label="Erase crash data" title="Erase crash data" aria-disabled={crashReport.busy || !online} onclick={() => !crashReport.busy && online && (confirmErase = true)}>
            <Icon name="trash" size={18} />
          </button>
        </SettingRow>
      {:else}
        <SettingRow title={ROW.crashReport.title} inline><span class="st-val" id="crash-report">{loaded ? "None" : "-"}</span></SettingRow>
      {/if}
    {/if}
    {#if show(ROW.freeMemory)}
      <SettingRow title={ROW.freeMemory.title} inline>
        <span class="st-val">{loaded ? formatInternalRam(sys.heap_internal_free, sys.heap_internal_min) : "-"}</span>
      </SettingRow>
    {/if}
    {#if debug !== null && show(ROW.debugMode)}
      <SettingRow inline title={ROW.debugMode.title} hint="Loopback and a simulated bus instead of the car: fake data, and the device never sleeps. Takes effect after a restart.">
        <Checkbox aria-label={ROW.debugMode.title} checked={debug} disabled={settingsStore.saving || !online} onchange={(v) => settingsStore.save("can", { debug: v })} />
      </SettingRow>
    {/if}
    {#if show(ROW.setup)}
      <SettingRow inline title={ROW.setup.title} boxed>
        <button type="button" class="btn" onclick={() => onboarding.start()} disabled={!online || otaBusy}>Run setup again</button>
      </SettingRow>
    {/if}
    {#if show(ROW.restart)}
      <SettingRow inline title={ROW.restart.title} hint="Keeps all settings. The page reconnects when the device is back." boxed>
        <button type="button" class="btn" onclick={() => (confirmRestart = true)} disabled={!online || restarting || otaBusy}>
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
  open={confirmErase}
  title="Erase the crash data?"
  message="The device forgets this crash. Download the report first if you want to keep it."
  confirmLabel="Erase"
  danger
  onConfirm={() => {
    confirmErase = false;
    void crashReport.erase();
  }}
  onCancel={() => (confirmErase = false)}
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

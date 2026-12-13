<script lang="ts">
  import { untrack } from "svelte";
  import { connectionStore } from "$lib/connectionStore.svelte";
  import { recordingStore } from "$lib/recordingStore.svelte";
  import { sdCardStore } from "$lib/sdCardStore.svelte";
  import { tripViewer } from "$lib/tripViewer.svelte";
  import { alertStore } from "$lib/alertStore.svelte";
  import { elapsedClock, formatBytes, sidecarName, tripRows, type TripRow } from "$lib/recorderView";
  import { parseTripMeta, type TripMeta } from "$lib/tripMeta";
  import { firmwareApi } from "$lib/firmwareApi.svelte";
  import { SD_DIRS } from "$lib/sdPaths";
  import { readTextLimited } from "$lib/tripCsv";
  import { SIDECAR_MAX_BYTES } from "$lib/tripPids";
  import Icon from "$lib/Icon.svelte";
  import Dialog from "$lib/components/Dialog.svelte";
  import ViewHeader from "$lib/components/listDetail/ViewHeader.svelte";
  import StatusLine from "$lib/components/listDetail/StatusLine.svelte";
  import StateNote from "$lib/components/listDetail/StateNote.svelte";
  import MasterDetail from "$lib/components/listDetail/MasterDetail.svelte";
  import ListRow from "$lib/components/list/ListRow.svelte";
  import SpeedRun from "$lib/components/recorder/SpeedRun.svelte";
  import { accelButton, formatSeconds, runBlock } from "$lib/components/recorder/accelView";
  import type { RowCtl } from "$lib/components/listDetail/masterDetail";

  const errorText = (e: unknown) => (e instanceof Error ? e.message : String(e));

  const rec = $derived(recordingStore.status);
  const recState = $derived(rec?.state ?? "idle");
  const recording = $derived(recState === "recording" || recState === "stopping");
  const trips = $derived(tripRows(recordingStore.trips, rec ? { state: recState, trip: rec.trip, fileBytes: rec.file_bytes } : null));
  // Every control here writes to or reads from the device: none while it cannot answer.
  const online = $derived(connectionStore.reachable);
  const sdMissing = $derived(recordingStore.tripsError === "no-sd");

  let selected = $state<string | null>(null);
  let pendingDelete = $state<TripRow | null>(null);
  let selectedRun = $state<string | null>(null);
  let mode = $state<"trip" | "zero">("trip");
  type RunRow = TripRow & { resultMs: number | null };
  const runs = $derived<RunRow[]>(recordingStore.runs.map((r) => ({ key: r.name, name: r.name, size: r.size, sidecar: r.sidecar, live: false, resultMs: r.result_ms })));
  const metaCache = new Map<string, TripMeta | null>();
  let meta = $state<{ name: string; value: TripMeta | null } | null>(null);
  const selectedName = $derived.by(() => {
    const t = mode === "zero" ? (runs.find((x) => x.key === selectedRun) ?? runs[0]) : (trips.find((x) => x.key === selected) ?? trips[0]);
    return t && !t.live && t.sidecar ? t.name : null;
  });
  // The sidecar of a finished trip never changes, so it is read once per name.
  $effect(() => {
    const name = selectedName;
    if (!name || !online) return;
    if (metaCache.has(name)) {
      meta = { name, value: metaCache.get(name) ?? null };
      return;
    }
    let stale = false;
    void (async () => {
      let value: TripMeta | null = null;
      try {
        const r = await firmwareApi.downloadSdFile(`${SD_DIRS.trips}/${sidecarName(name)}`);
        if (r.ok) value = parseTripMeta(await readTextLimited(r, SIDECAR_MAX_BYTES));
      } catch {}
      metaCache.set(name, value);
      if (!stale) meta = { name, value };
    })();
    return () => (stale = true);
  });
  const runBlocked = $derived(runBlock(online, !sdMissing));
  const run = $derived(accelButton(recordingStore.status?.accel ?? null, online, runBlocked, recordingStore.accelBusy));

  const line = $derived.by((): { tone: "crit" | "warn" | "muted"; icon?: string; text: string; rest: string } | null => {
    if (!online || !rec) return null;
    switch (recState) {
      case "recording":
        return {
          tone: "crit",
          icon: "circle-solid",
          text: "Recording",
          rest: `${rec.rows.toLocaleString("en")} rows, ${rec.dropped.toLocaleString("en")} dropped`,
        };
      case "stopping":
        return { tone: "muted", text: "Stopping…", rest: "Writing the last rows" };
      case "error":
        return { tone: "warn", icon: "alert-circle", text: "Recorder error", rest: rec.last_error ?? "" };
      default:
        return null;
    }
  });

  const primaryDisabled = $derived(!online || (recording ? recordingStore.busy || recState === "stopping" : recordingStore.busy || recordingStore.coolingDown));
  const primaryLabel = $derived(
    recording ? "Stop recording" : recordingStore.coolingDown ? `Start in ${recordingStore.cooldownLeft} s` : "Start recording",
  );

  function togglePrimary() {
    if (primaryDisabled) return;
    if (recording) void recordingStore.stop();
    else void recordingStore.start();
  }

  function retry() {
    void recordingStore.refresh();
    void recordingStore.loadTrips();
  }

  async function download(t: TripRow) {
    try {
      await recordingStore.download(t.name);
    } catch (e) {
      alertStore.add(`Failed to download ${t.name}: ${errorText(e)}`, "error");
    }
  }

  async function confirmDelete() {
    const t = pendingDelete;
    if (!t) return;
    pendingDelete = null;
    try {
      await recordingStore.deleteTrip(t.name, t.sidecar);
      alertStore.add(`Deleted ${t.name}`, "success");
    } catch (e) {
      alertStore.add(`Failed to delete ${t.name}: ${errorText(e)}`, "error");
    }
  }

  // Reads the recorder and the trip list only while the device answers, and again on reconnect.
  $effect(() => {
    if (!online) {
      // A delete that would go to the device closes with the link.
      pendingDelete = null;
      return;
    }
    untrack(() => {
      void recordingStore.refreshIfStale();
      void recordingStore.loadTripsIfStale();
    });
    return recordingStore.watchTrips();
  });

  // A finished or aborted run is saved on the card: read the list again once the timer leaves running.
  // A derived string, so a status refresh that changes nothing does not re-run the effect (it replaced `status` every few seconds).
  // The file number arrives after the state, once the save is done.
  const accelEnd = $derived.by(() => {
    const a = recordingStore.status?.accel;
    return a && (a.state === "done" || a.state === "aborted") ? `${a.state}:${a.run}` : "";
  });
  $effect(() => {
    if (online && accelEnd) untrack(() => void recordingStore.loadTrips());
  });

  // Countdown ticks only while a start is refused.
  $effect(() => {
    if (!recordingStore.coolingDown) return;
    const id = setInterval(() => (recordingStore.clock = Date.now()), 250);
    return () => clearInterval(id);
  });

  // The WebSocket frame has no file size, so GET /recorder is re-read while a trip is being written.
  $effect(() => {
    if (recording && online) return recordingStore.watchFileSize();
  });
</script>

<section class="rv-wrap">
  <ViewHeader title="Recorder">
    {#snippet status()}
      {#if mode === "trip" && line}<StatusLine tone={line.tone} icon={line.icon} text={line.text} rest={line.rest} />{/if}
    {/snippet}

    {#snippet actions()}
      <div class="seg" role="group" aria-label="Recorder mode">
        <button type="button" aria-pressed={mode === "trip"} onclick={() => (mode = "trip")}>Trip</button>
        <button type="button" aria-pressed={mode === "zero"} onclick={() => (mode = "zero")}>0-100 km/h</button>
      </div>
      {#if !online}<StatusLine tone="muted" icon="link-slash" text="Not connected" />{/if}
      {#if mode === "trip"}
        <button type="button" class="btn pri rv-primary" disabled={primaryDisabled} onclick={togglePrimary}>
          <Icon name={recording ? "square" : "circle-solid"} size={16} />
          {primaryLabel}
        </button>
      {:else}
        <button type="button" class="btn pri rv-primary" disabled={run.disabled} aria-busy={recordingStore.accelBusy} onclick={() => recordingStore.runAccel(run.active)}>
          <Icon name={run.active ? "square" : "gauge"} size={16} />
          {run.label}
        </button>
      {/if}
    {/snippet}
  </ViewHeader>

  {#if mode === "zero"}
    <div class="card rv-run"><SpeedRun accel={recordingStore.status?.accel ?? null} blocked={runBlocked} /></div>
    {#if runs.length === 0}
      <StateNote title="No runs yet" icon="stopwatch" role="status" />
    {:else}
      <MasterDetail items={runs} keyOf={(t) => t.key} label={(t) => t.name} bind:selected={selectedRun} listTitle="Runs" listHint="Newest first" detailLabel="Run details">
        {#snippet row(t: RunRow, ctl: RowCtl)}
          <ListRow {...ctl} mono title={t.name} sub={t.sidecar ? "Summary file saved" : "Summary file missing"}>
            {#snippet value()}<span class="sb-val">{t.resultMs === null ? "Aborted" : formatSeconds(t.resultMs)}</span>{/snippet}
          </ListRow>
        {/snippet}

        {#snippet detail(t: RunRow, full: boolean)}
          {#if full}<h2>{t.name}</h2>{/if}
          <dl class="rv-facts">
            <dt>Time</dt>
            <dd class="rv-num">{t.resultMs === null ? "Aborted before 100 km/h" : formatSeconds(t.resultMs)}</dd>
            <dt>CSV size</dt>
            <dd class="rv-num">{formatBytes(t.size)}</dd>
            {#if t.sidecar}
              <dt>Summary</dt>
              <dd>{sidecarName(t.name)}</dd>
            {/if}
            <dt>Data file</dt>
            <dd>{t.name}</dd>
            {#if meta && meta.name === t.name && !meta.value}
              <dt>Details</dt>
              <dd>Couldn't read the summary file</dd>
            {:else if meta && meta.name === t.name && meta.value}
              {@const m = meta.value}
              {#if m.rows !== null}
                <dt>Samples</dt>
                <dd class="rv-num">{m.rows.toLocaleString("en")}{m.dropped ? `, ${m.dropped.toLocaleString("en")} dropped` : ""}</dd>
              {/if}
              {#if m.vin}
                <dt>VIN</dt>
                <dd class="rv-num">{m.vin}</dd>
              {/if}
              {#if m.fw}
                <dt>Firmware</dt>
                <dd class="rv-num">{m.fw}</dd>
              {/if}
            {/if}
          </dl>
          <div class="rv-acts">
            <a class="btn pri" href="#telemetry" onclick={() => tripViewer.request(t.name)}>
              <Icon name="chart" size={16} />
              Open in Telemetry
            </a>
            <button type="button" class="btn" onclick={() => download(t)} disabled={!online}>
              <Icon name="save" size={16} />
              Download
            </button>
            <button type="button" class="btn danger" onclick={() => (pendingDelete = t)} disabled={!online}>
              <Icon name="trash" size={16} />
              Delete
            </button>
          </div>
        {/snippet}
      </MasterDetail>
    {/if}
  {:else if !online && trips.length === 0}
    <StateNote title="Not connected" icon="link-slash" role="status" />
  {:else if sdMissing}
    <StateNote title={sdCardStore.unavailable ? "SD card unavailable" : "SD card not available"} icon="alert-circle" tone="warn" role="alert">
      <p class="rv-muted">{sdCardStore.unavailable ? "The device stopped using the card after repeated errors, so recording is off. Reinsert the card, then check again." : "Trips are saved to the SD card, so recording is off and the trip list can't be read. Insert a card, or wait if it is busy, then check again."}</p>
      <div class="rv-acts">
        <button type="button" class="btn pri" onclick={retry} disabled={!online}>Check again</button>
      </div>
    </StateNote>
  {:else if recordingStore.tripsError === "failed" && trips.length === 0}
    <StateNote title="Trip list failed to load" icon="alert-circle" tone="warn" role="alert">
      <div class="rv-acts">
        <button type="button" class="btn pri" onclick={retry} disabled={!online}>Try again</button>
      </div>
    </StateNote>
  {:else if trips.length === 0 && recordingStore.tripsLoading}
    <StateNote title="Loading trips" spinning role="status" />
  {:else if trips.length === 0}
    <StateNote title="No trips yet" icon="file-doc" role="status">
      <p class="rv-muted">Press Start recording. Each recording saves one CSV file to the SD card, and it shows up here when you stop.</p>
    </StateNote>
  {:else}
    <MasterDetail
      items={trips}
      keyOf={(t) => t.key}
      label={(t) => t.name}
      bind:selected
      listTitle="Trips"
      listHint={recordingStore.tripsTruncated ? "Newest 100" : "Newest first"}
      detailLabel="Trip details"
    >
      {#snippet row(t: TripRow, ctl: RowCtl)}
        {@const tone = t.live ? "crit" : t.sidecar ? "ok" : "warn"}
        <ListRow {...ctl} mono title={t.name} sub={t.live ? "Writing to the SD card" : t.sidecar ? "Summary file saved" : "Summary file missing"}>
          {#snippet tags()}
            <span class="sb-tag k-{tone}"><Icon name={t.live ? "circle-solid" : t.sidecar ? "file-doc" : "alert-circle"} size={14} />{t.live ? "Recording" : t.sidecar ? "Saved" : "No summary"}</span>
          {/snippet}
          {#snippet value()}<span class="sb-val">{t.live ? "live" : formatBytes(t.size)}</span>{/snippet}
        </ListRow>
      {/snippet}

      {#snippet detail(t: TripRow, full: boolean)}
        {#if full}<h2>{t.name}</h2>{/if}
        <div class="rv-chips">
          {#if t.live}
            <span class="chip c-crit"><Icon name="circle-solid" size={12} />Recording</span>
          {:else if t.sidecar}
            <span class="chip c-ok"><Icon name="circle-check" size={14} />Summary saved</span>
          {:else}
            <span class="chip c-warn"><Icon name="alert-circle" size={14} />No summary file</span>
          {/if}
        </div>
        <dl class="rv-facts">
          <dt>CSV size</dt>
          <dd class="rv-num">{t.live ? "Writing" : formatBytes(t.size)}</dd>
          <dt>Summary</dt>
          <dd>{t.sidecar ? sidecarName(t.name) : "Missing. Power was cut or the card was removed mid-trip."}</dd>
          {#if !t.live}
            <dt>Data file</dt>
            <dd>{t.name}</dd>
          {/if}
          {#if meta && meta.name === t.name && !meta.value}
            <dt>Details</dt>
            <dd>Couldn't read the summary file</dd>
          {:else if meta && meta.name === t.name && meta.value}
            {@const m = meta.value}
            {#if m.pidCount !== null}
              <dt>PIDs</dt>
              <dd class="rv-num">{m.pidCount}</dd>
            {/if}
            {#if m.durationMs !== null}
              <dt>Time span</dt>
              <dd class="rv-num">{elapsedClock(m.durationMs)}</dd>
            {/if}
            {#if m.rows !== null}
              <dt>Rows</dt>
              <dd class="rv-num">{m.rows.toLocaleString("en")}{m.dropped ? `, ${m.dropped.toLocaleString("en")} dropped` : ""}</dd>
            {/if}
            {#if !m.complete}
              <dt>Ended</dt>
              <dd>Not closed cleanly (power cut or card removed)</dd>
            {/if}
            {#if m.vin}
              <dt>VIN</dt>
              <dd class="rv-num">{m.vin}</dd>
            {/if}
            {#if m.fw}
              <dt>Firmware</dt>
              <dd class="rv-num">{m.fw}</dd>
            {/if}
          {/if}
        </dl>
        {#if t.live}
          <p class="rv-muted">Still writing. Stop the recording to download or delete.</p>
        {:else}
          <div class="rv-acts">
            <a class="btn pri" href="#telemetry" onclick={() => tripViewer.request(t.name)}>
              <Icon name="chart" size={16} />
              Open in Telemetry
            </a>
            <button type="button" class="btn" onclick={() => download(t)} disabled={!online}>
              <Icon name="save" size={16} />
              Download
            </button>
            <button type="button" class="btn danger" onclick={() => (pendingDelete = t)} disabled={!online}>
              <Icon name="trash" size={16} />
              Delete
            </button>
          </div>
        {/if}
      {/snippet}
    </MasterDetail>
  {/if}
</section>

<Dialog
  open={pendingDelete !== null}
  title={pendingDelete ? `Delete ${pendingDelete.name}?` : ""}
  message={pendingDelete?.sidecar ? "Removes the CSV and its summary file from the SD card for good." : "Removes the CSV from the SD card for good."}
  confirmLabel={pendingDelete?.name.startsWith("perf_") ? "Delete run" : "Delete trip"}
  danger
  onConfirm={confirmDelete}
  onCancel={() => (pendingDelete = null)}
/>

<style>
  /* Same width in both modes, so the label change does not move the switch. */
  .rv-primary.btn {
    flex: 0 0 11.5rem;
    width: 11.5rem;
  }
  .rv-run {
    padding: var(--pad-card);
  }
</style>

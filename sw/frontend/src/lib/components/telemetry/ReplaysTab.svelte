<script lang="ts">
  import { untrack } from "svelte";
  import { connectionStore } from "$lib/connectionStore.svelte";
  import ListGroup from "$lib/components/list/ListGroup.svelte";
  import ListRow from "$lib/components/list/ListRow.svelte";
  import { recordingStore } from "$lib/recordingStore.svelte";
  import { tripViewer } from "$lib/tripViewer.svelte";
  import { formatBytes, replayRows } from "$lib/recorderView";
  import { formatSeconds } from "$lib/components/recorder/accelView";
  import SidebarHint from "./SidebarHint.svelte";
  import SidebarPanel from "./SidebarPanel.svelte";
  import { SIDEBAR_HINTS } from "./sidebarHints";

  interface Props {
    phone?: boolean;
    onPick: (name: string) => void;
  }

  let { onPick, phone = false }: Props = $props();

  const rec = $derived(recordingStore.status);
  let kind = $state<"trip" | "perf">("trip");
  const rows = $derived(
    kind === "perf"
      ? recordingStore.runs.map((r) => ({ key: r.name, name: r.name, size: r.size, sidecar: r.sidecar, resultMs: r.result_ms }))
      : replayRows(recordingStore.trips, rec ? { state: rec.state, trip: rec.trip, fileBytes: rec.file_bytes } : null).map((r) => ({ ...r, resultMs: null })),
  );
  const noun = $derived(kind === "perf" ? "run" : "recording");
  const open = $derived(tripViewer.trip?.name ?? null);
  const counts = $derived(
    recordingStore.tripsError === "no-sd"
      ? "No SD card"
      : rows.length === 0
        ? `No ${noun}s`
        : `${rows.length} ${noun}${rows.length === 1 ? "" : "s"}${kind === "trip" && recordingStore.tripsTruncated ? ", newest 100" : ""}`,
  );

  // Trip reads only while the device answers, and again on reconnect.
  const online = $derived(connectionStore.reachable);
  $effect(() => {
    if (!online) return;
    untrack(() => {
      void recordingStore.refreshIfStale();
      void recordingStore.loadTripsIfStale();
    });
    return recordingStore.watchTrips();
  });
</script>

<SidebarPanel>
  {#snippet header()}
    <SidebarHint text={SIDEBAR_HINTS.replays} />
    <h2>Replays</h2>
    <p class="sb-counts num">{counts}</p>
    <div class="seg eq" role="group" aria-label="Replay kind">
      <button type="button" aria-pressed={kind === "trip"} onclick={() => (kind = "trip")}>Trips</button>
      <button type="button" aria-pressed={kind === "perf"} onclick={() => (kind = "perf")}>0-100 runs</button>
    </div>
  {/snippet}

  {#if !online && rows.length === 0}
    <div class="sb-empty" role="status"><b>Not connected</b></div>
  {:else if recordingStore.tripsError === "no-sd"}
    <div class="sb-empty" role="alert"><b>SD card not available</b>Trips are saved on the SD card. Insert one, or wait if it is busy, then open this tab again.</div>
  {:else if recordingStore.tripsError === "failed" && rows.length === 0}
    <div class="sb-empty" role="alert">
      <b>The trip list failed to load</b>
      <button type="button" class="btn" disabled={!online} onclick={() => void recordingStore.loadTrips()}>Try again</button>
    </div>
  {:else if rows.length === 0 && recordingStore.tripsLoading}
    <div class="sb-empty" role="status"><b>Loading trips</b></div>
  {:else if rows.length === 0}
    <div class="sb-empty"><b>No {noun}s yet</b>{kind === "perf" ? "Run a 0-100 km/h timing on the Recorder page." : "Record a trip on the Recorder page. It shows up here once it is stopped."}</div>
  {:else}
    <ListGroup title={kind === "perf" ? "0-100 runs" : "Recorded trips"} bare>
      {#each rows as t (t.key)}
        <ListRow mono title={t.name} sub={t.sidecar ? "Summary saved" : "No summary file"} selected={open === t.name} disabled={tripViewer.loading} dim={tripViewer.loading} onpress={() => onPick(t.name)}>
          {#snippet value()}<span class="sb-val num">{t.resultMs !== null ? formatSeconds(t.resultMs) : formatBytes(t.size)}</span>{/snippet}
        </ListRow>
      {/each}
    </ListGroup>
  {/if}
</SidebarPanel>

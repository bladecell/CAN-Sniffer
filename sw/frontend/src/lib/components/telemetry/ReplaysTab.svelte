<script lang="ts">
  import { untrack } from "svelte";
  import { connectionStore } from "$lib/connectionStore.svelte";
  import ListGroup from "$lib/components/list/ListGroup.svelte";
  import ListRow from "$lib/components/list/ListRow.svelte";
  import { recordingStore } from "$lib/recordingStore.svelte";
  import { tripViewer } from "$lib/tripViewer.svelte";
  import { formatBytes, replayRows } from "$lib/recorderView";
  import SidebarHint from "./SidebarHint.svelte";
  import SidebarPanel from "./SidebarPanel.svelte";
  import { SIDEBAR_HINTS } from "./sidebarHints";

  interface Props {
    phone?: boolean;
    onPick: (name: string) => void;
  }

  let { onPick, phone = false }: Props = $props();

  const rec = $derived(recordingStore.status);
  const rows = $derived(replayRows(recordingStore.trips, rec ? { state: rec.state, trip: rec.trip, fileBytes: rec.file_bytes } : null));
  const open = $derived(tripViewer.trip?.name ?? null);
  const counts = $derived(
    recordingStore.tripsError === "no-sd"
      ? "No SD card"
      : rows.length === 0
        ? "No recordings"
        : `${rows.length} ${rows.length === 1 ? "recording" : "recordings"}${recordingStore.tripsTruncated ? ", newest 100" : ""}`,
  );

  // Trip reads only while the device answers, and again on reconnect.
  const online = $derived(connectionStore.reachable);
  $effect(() => {
    if (!online) return;
    untrack(() => {
      void recordingStore.refreshIfStale();
      void recordingStore.loadTrips();
    });
    return recordingStore.watchTrips();
  });
</script>

<SidebarPanel>
  {#snippet header()}
    <SidebarHint text={SIDEBAR_HINTS.replays} />
    <h2>Replays</h2>
    <p class="sb-counts num">{counts}</p>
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
    <div class="sb-empty"><b>No recordings yet</b>Record a trip on the Recorder page. It shows up here once it is stopped.</div>
  {:else}
    <ListGroup title="Recorded trips" bare>
      {#each rows as t (t.key)}
        <ListRow mono title={t.name} sub={t.sidecar ? "Summary saved" : "No summary file"} selected={open === t.name} disabled={tripViewer.loading} dim={tripViewer.loading} onpress={() => onPick(t.name)}>
          {#snippet value()}<span class="sb-val num">{formatBytes(t.size)}</span>{/snippet}
        </ListRow>
      {/each}
    </ListGroup>
  {/if}
</SidebarPanel>

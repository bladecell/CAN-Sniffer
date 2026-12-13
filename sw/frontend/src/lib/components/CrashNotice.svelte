<script lang="ts">
  import Icon from "$lib/Icon.svelte";
  import { parseJsonResponse } from "$lib/api";
  import { alertStore } from "$lib/alertStore.svelte";
  import { buildReport, crashMailto, markDumpSeen, reportFileName, seenDumpId } from "$lib/crashReport";
  import { firmwareApi } from "$lib/firmwareApi.svelte";
  import type { CoredumpSummary } from "$lib/types";
  import { vehicleStore } from "$lib/vehicleStore.svelte";

  // CRASH-REP3: shown once per stored dump. Answering it (download, erase or dismiss) remembers the dump's id.
  const storage = typeof localStorage === "undefined" ? undefined : localStorage;
  let seen = $state(seenDumpId(storage));
  let saved = $state<{ summary: CoredumpSummary; file: string } | null>(null);
  let busy = $state(false);

  const crash = $derived(vehicleStore.system.crash);
  const open = $derived(saved !== null || (crash?.present === true && crash.id !== "" && crash.id !== seen));

  const message = (e: unknown) => (e instanceof Error ? e.message : String(e));

  function remember(id: string | undefined) {
    if (!id) return;
    markDumpSeen(storage, id);
    seen = id;
  }

  function close() {
    remember(crash?.id);
    saved = null;
  }

  async function download() {
    busy = true;
    try {
      const summary = await parseJsonResponse<CoredumpSummary>(await firmwareApi.coredump());
      if (!summary.present) {
        alertStore.add("The device holds no crash data any more.", "info");
        close();
        return;
      }
      const raw = await firmwareApi.coredumpRaw();
      if (!raw.ok) await parseJsonResponse(raw);
      const dump = new Uint8Array(await raw.arrayBuffer());
      const file = reportFileName(summary);
      const url = URL.createObjectURL(new Blob([buildReport(summary, dump, new Date())], { type: "application/json" }));
      const link = document.createElement("a");
      link.href = url;
      link.download = file;
      link.click();
      URL.revokeObjectURL(url);
      remember(summary.id);
      saved = { summary, file };
    } catch (e) {
      alertStore.add(`Crash report failed: ${message(e)}`, "error");
    } finally {
      busy = false;
    }
  }

  async function erase() {
    busy = true;
    try {
      const res = await firmwareApi.eraseCoredump();
      if (res.status !== 204) await parseJsonResponse(res);
      alertStore.add("Crash data erased from the device.", "success");
      close();
    } catch (e) {
      alertStore.add(`Erase failed: ${message(e)}`, "error");
    } finally {
      busy = false;
    }
  }
</script>

{#if open}
  <section class="card crash" aria-labelledby="crash-title">
    <span class="chip c-crit"><Icon name="triangle-exclamation" size={14} />Crash</span>
    <h2 id="crash-title">The device restarted after a crash</h2>
    {#if saved}
      <p>Saved {saved.file}. Attach it to the email.</p>
      <div class="actions">
        <a class="btn pri" href={crashMailto(saved.summary, saved.file)}>Email report</a>
        <button type="button" class="btn danger" aria-disabled={busy} onclick={() => !busy && erase()}>Erase from device</button>
        <button type="button" class="btn" onclick={close}>Done</button>
      </div>
    {:else}
      <p>
        The report file holds the crash reason, firmware version, build ID and a copy of the device memory at the crash.
        Nothing leaves this browser unless you send it.
      </p>
      <div class="actions">
        <button type="button" class="btn pri" aria-disabled={busy} onclick={() => !busy && download()}>
          <Icon name="download" size={18} />Download report
        </button>
        <button type="button" class="btn" onclick={close}>Dismiss</button>
      </div>
    {/if}
  </section>
{/if}

<style>
  .crash {
    display: grid;
    gap: 10px;
    justify-items: start;
    margin: 0 0 1rem;
    padding: var(--pad-card);
  }
  .crash h2,
  .crash p {
    margin: 0;
  }
  .actions {
    display: flex;
    flex-wrap: wrap;
    gap: 8px;
  }
</style>

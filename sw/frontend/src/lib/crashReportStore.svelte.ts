import { parseJsonResponse } from "./api";
import { alertStore } from "./alertStore.svelte";
import { buildReport, crashMailto, markDumpSeen, reportFileName } from "./crashReport";
import { firmwareApi } from "./firmwareApi.svelte";
import type { CoredumpSummary } from "./types";
import { vehicleStore } from "./vehicleStore.svelte";

const message = (e: unknown) => (e instanceof Error ? e.message : String(e));

/** Settings > Device > Crash report (CRASH-REP3): saves the report file, opens the prefilled mail, erases the dump. */
class CrashReportStore {
  busy = $state(false);
  /** The summary and file name of the report saved this session, for the mail. */
  saved = $state<{ summary: CoredumpSummary; file: string } | null>(null);

  /** Saves the report file. Returns false when nothing was saved (the error is toasted). */
  async download(): Promise<boolean> {
    if (this.busy) return false;
    this.busy = true;
    try {
      const summary = await parseJsonResponse<CoredumpSummary>(await firmwareApi.coredump());
      if (!summary.present) {
        alertStore.add("The device holds no crash data.", "info");
        this.forget();
        return false;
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
      this.saved = { summary, file };
      if (summary.id) markDumpSeen(typeof localStorage === "undefined" ? undefined : localStorage, summary.id);
      return true;
    } catch (e) {
      alertStore.add(`Crash report failed: ${message(e)}`, "error");
      return false;
    } finally {
      this.busy = false;
    }
  }

  /** Opens the prefilled mail; saves the report first unless it was saved this session. */
  async email(): Promise<void> {
    if (!this.saved && !(await this.download())) return;
    if (this.saved) window.location.href = crashMailto(this.saved.summary, this.saved.file);
  }

  async erase(): Promise<void> {
    if (this.busy) return;
    this.busy = true;
    try {
      const res = await firmwareApi.eraseCoredump();
      if (res.status !== 204) await parseJsonResponse(res);
      alertStore.add("Crash data erased from the device.", "success");
      this.forget();
    } catch (e) {
      alertStore.add(`Erase failed: ${message(e)}`, "error");
    } finally {
      this.busy = false;
    }
  }

  /** The device no longer holds the dump: drop it from the cached /system too. */
  private forget() {
    this.saved = null;
    vehicleStore.system.crash = { present: false, size: 0, id: "" };
  }
}

export const crashReport = new CrashReportStore();

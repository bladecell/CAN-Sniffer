import { alertStore } from "./alertStore.svelte";
import { parseJsonResponse } from "./api";
import { firmwareApi } from "./firmwareApi.svelte";
import { otaErrorText } from "./otaMessages";
import { assetName, type ReleaseTarget } from "./releaseCheck";
import { fetchRelease, installErrorText } from "./releaseInstall";
import { vehicleStore } from "./vehicleStore.svelte";
import type { OtaStatus, OtaTarget, SystemStatus } from "./types";

export type OtaPhase =
  | { kind: "idle" }
  | { kind: "downloading"; target: OtaTarget; name: string; sent: number; total: number }
  | { kind: "uploading"; target: OtaTarget; name: string; sent: number; total: number }
  | { kind: "verifying"; target: OtaTarget; name: string }
  | { kind: "rebooting"; target: OtaTarget }
  | { kind: "error"; target: OtaTarget; message: string };

const RESTART_POLL_MS = 1_000;
const RESTART_TIMEOUT_MS = 90_000;
const wait = (ms: number) => new Promise((resolve) => setTimeout(resolve, ms));

let phase = $state<OtaPhase>({ kind: "idle" });

/** One update at a time. The device answers the upload only after it has written and checked the body. */
async function start(target: OtaTarget, file: File): Promise<void> {
  if (phase.kind !== "idle" && phase.kind !== "error") return;
  phase = { kind: "uploading", target, name: file.name, sent: 0, total: file.size };
  try {
    const response = await firmwareApi.otaUpload(target, file, (sent) => {
      if (phase.kind !== "uploading") return;
      phase = sent >= phase.total ? { kind: "verifying", target, name: file.name } : { ...phase, sent };
    });
    await parseJsonResponse<unknown>(response);
  } catch (e) {
    phase = { kind: "error", target, message: otaErrorText(e, target) };
    return;
  }
  phase = { kind: "rebooting", target };
  await waitForRestart(target);
}

/** The device restarts about a second after the reply. Poll until it answers with the restart done, then finish. */
async function waitForRestart(target: OtaTarget): Promise<void> {
  const deadline = Date.now() + RESTART_TIMEOUT_MS;
  while (Date.now() < deadline) {
    await wait(RESTART_POLL_MS);
    try {
      const status = await parseJsonResponse<OtaStatus>(await firmwareApi.otaStatus());
      if (status.state === "rebooting") continue;
      if (target === "www") {
        location.reload();
        return;
      }
      const system = await parseJsonResponse<SystemStatus>(await firmwareApi.system());
      vehicleStore.system = system;
      alertStore.add(`Firmware updated to ${system.app_version}.`, "success");
      phase = { kind: "idle" };
      return;
    } catch {
      // Still restarting: no answer yet. Keep polling until the deadline.
    }
  }
  phase = { kind: "error", target, message: "The device did not come back. Reload the page to check." };
}

/** One click from the release mirror: download and check, then the same upload and restart as a picked file. */
async function installRelease(release: ReleaseTarget, version: string): Promise<void> {
  if (phase.kind !== "idle" && phase.kind !== "error") return;
  const target: OtaTarget = release === "web" ? "www" : "firmware";
  const name = assetName(release, version);
  phase = { kind: "downloading", target, name, sent: 0, total: 0 };
  let blob: Blob;
  try {
    blob = await fetchRelease(release, version, (sent, total) => {
      if (phase.kind === "downloading") phase = { ...phase, sent, total };
    });
  } catch (e) {
    phase = { kind: "error", target, message: installErrorText(e) };
    return;
  }
  phase = { kind: "idle" };
  await start(target, new File([blob], name, { type: "application/octet-stream" }));
}

export const otaUpdate = {
  get phase() {
    return phase;
  },
  start,
  installRelease,
};

import type { CoredumpSummary } from "./types";

/** Where the Email button addresses the report. Empty: the mail opens without a recipient (CRASH-REP3, open in decisions.md). */
export const CRASH_REPORT_EMAIL = "";

const SEEN_KEY = "cs-crash-seen";

/** The id of the last dump the user answered the notice for, or null. */
export function seenDumpId(storage: Pick<Storage, "getItem"> | undefined): string | null {
  try {
    return storage?.getItem(SEEN_KEY) ?? null;
  } catch {
    return null;
  }
}

export function markDumpSeen(storage: Pick<Storage, "setItem"> | undefined, id: string): void {
  try {
    storage?.setItem(SEEN_KEY, id);
  } catch {
    // private mode or full storage: the notice comes back on the next visit
  }
}

export function reportFileName(summary: CoredumpSummary): string {
  return `can-sniffer-crash-${(summary.id ?? "none").replace(/[^0-9a-f]/gi, "")}.json`;
}

function base64(bytes: Uint8Array): string {
  let text = "";
  for (let i = 0; i < bytes.length; i += 0x8000) text += String.fromCharCode(...bytes.subarray(i, i + 0x8000));
  return btoa(text);
}

/** The report file: what the device says about the crash plus the raw dump, so it can be decoded with the matching ELF. */
export function buildReport(summary: CoredumpSummary, dump: Uint8Array, now: Date): string {
  return JSON.stringify(
    {
      report: "can-sniffer-crash",
      format: 1,
      created: now.toISOString(),
      app_version: summary.app_version,
      app_elf_sha256: summary.app_elf_sha256,
      restart_reason: summary.restart_reason,
      crash: {
        id: summary.id ?? "",
        panic_reason: summary.panic_reason ?? "",
        task: summary.task ?? "",
        pc: summary.pc ?? "",
        elf_sha256: summary.elf_sha256 ?? "",
        valid: summary.valid ?? false,
      },
      core_dump: {
        decode: "base64-decode data to coredump.bin, then idf.py coredump-info -c coredump.bin with the ELF whose SHA-256 starts with crash.elf_sha256",
        bytes: dump.length,
        data: base64(dump),
      },
    },
    null,
    2,
  );
}

/** A prefilled mail. Browsers cannot attach files to a mailto link, so the body asks for the downloaded file. */
export function crashMailto(summary: CoredumpSummary, fileName: string, to = CRASH_REPORT_EMAIL): string {
  const subject = `CAN Sniffer crash report ${summary.app_version} ${summary.id ?? ""}`.trim();
  const body = [
    `Firmware: ${summary.app_version} (ELF ${summary.elf_sha256 || "?"}, running ${summary.app_elf_sha256})`,
    `Reason: ${summary.panic_reason || summary.restart_reason}`,
    `Task: ${summary.task || "?"}`,
    "",
    `Attach ${fileName} from your downloads before sending.`,
  ].join("\n");
  return `mailto:${encodeURIComponent(to)}?subject=${encodeURIComponent(subject)}&body=${encodeURIComponent(body)}`;
}

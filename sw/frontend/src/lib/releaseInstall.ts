import { assetName, type TargetRelease } from "./releaseCheck";

/** Release mirror branch: the release script copies each version's files here. Files are immutable per version. */
export const MIRROR_URL = "https://raw.githubusercontent.com/bladecell/CAN-Sniffer/release-mirror";
export const SUMS_NAME = "SHA256SUMS";
/** ota_0 and ota_1 are 2 MB each (partitions.csv). A bigger download cannot be an image. */
export const MAX_IMAGE_BYTES = 2 * 1024 * 1024;

/** `tag` is the release tag, e.g. `fw-v1.2.4`: each target has its own folder. */
export const mirrorUrl = (tag: string, name: string) => `${MIRROR_URL}/${tag}/${name}`;

export type InstallErrorCode = "MISSING" | "OFFLINE" | "HTTP" | "TOO_LARGE" | "NO_ENTRY" | "CHECKSUM";
export class InstallError extends Error {
  constructor(
    message: string,
    readonly code: InstallErrorCode,
  ) {
    super(message);
  }
}

export function installErrorText(error: unknown): string {
  return error instanceof Error ? error.message : "Update failed.";
}

/** `sha256sum` lines: `<64 hex>  <name>`, or `<64 hex> *<name>` in binary mode. Returns the lowercase digest for `name`, or null. */
export function parseSha256Sums(text: string, name: string): string | null {
  for (const line of text.split(/\r?\n/)) {
    const m = /^([0-9a-fA-F]{64})[ \t]+\*?(.+)$/.exec(line.trim());
    if (m && m[2] === name) return m[1].toLowerCase();
  }
  return null;
}

/** Null when there is no SubtleCrypto: plain-http LAN pages. The caller then skips the check. */
export async function sha256Hex(data: Blob, subtle: SubtleCrypto | null): Promise<string | null> {
  if (!subtle) return null;
  const digest = new Uint8Array(await subtle.digest("SHA-256", await data.arrayBuffer()));
  return Array.from(digest, (b) => b.toString(16).padStart(2, "0")).join("");
}

export interface MirrorDeps {
  fetch?: (url: string) => Promise<Response>;
  /** Undefined: the page's crypto.subtle. Null: none (the test seam for plain http). */
  subtle?: SubtleCrypto | null;
}

const tooLarge = () => new InstallError("The download is too large for this device.", "TOO_LARGE");

async function getFile(url: string, fetchFn: (url: string) => Promise<Response>): Promise<Response> {
  let response: Response;
  try {
    response = await fetchFn(url);
  } catch {
    throw new InstallError("No internet from this browser.", "OFFLINE");
  }
  if (response.status === 404) throw new InstallError("This release is not on the mirror yet. Download the file and pick it below.", "MISSING");
  if (!response.ok) throw new InstallError(`The mirror answered ${response.status}.`, "HTTP");
  return response;
}

/** Reads the body as a stream so progress is known. Rejects over MAX_IMAGE_BYTES, and a dropped connection reads as OFFLINE. */
async function readBody(response: Response, onProgress: (sent: number, total: number) => void): Promise<Blob> {
  const total = Number(response.headers.get("Content-Length")) || 0;
  if (total > MAX_IMAGE_BYTES) throw tooLarge();
  if (!response.body) throw new InstallError("The mirror sent no file.", "HTTP");
  const reader = response.body.getReader();
  const parts: Uint8Array<ArrayBuffer>[] = [];
  let sent = 0;
  try {
    for (;;) {
      const { done, value } = await reader.read();
      if (done) break;
      sent += value.byteLength;
      if (sent > MAX_IMAGE_BYTES) {
        await reader.cancel();
        throw tooLarge();
      }
      parts.push(value);
      onProgress(sent, total);
    }
  } catch (e) {
    if (e instanceof InstallError) throw e;
    throw new InstallError("The download stopped. Check the connection.", "OFFLINE");
  }
  return new Blob(parts, { type: "application/octet-stream" });
}

/**
 * Fetches SHA256SUMS, then the release file, with progress. A digest mismatch throws CHECKSUM, so the caller
 * never uploads it. Without SubtleCrypto the file is returned unchecked; the device checks the image itself.
 */
export async function fetchRelease(
  release: Pick<TargetRelease, "target" | "tag" | "version">,
  onProgress: (sent: number, total: number) => void,
  deps: MirrorDeps = {},
): Promise<Blob> {
  const fetchFn = deps.fetch ?? ((url: string) => fetch(url));
  const name = assetName(release.target, release.version);
  const sums = await getFile(mirrorUrl(release.tag, SUMS_NAME), fetchFn);
  const expected = parseSha256Sums(await sums.text(), name);
  if (expected === null) throw new InstallError("The mirror's SHA256SUMS does not list this file.", "NO_ENTRY");
  const blob = await readBody(await getFile(mirrorUrl(release.tag, name), fetchFn), onProgress);
  const subtle = deps.subtle === undefined ? (globalThis.crypto?.subtle ?? null) : deps.subtle;
  const digest = await sha256Hex(blob, subtle);
  if (digest !== null && digest !== expected) throw new InstallError("The download does not match SHA256SUMS. Nothing was installed.", "CHECKSUM");
  return blob;
}

import { timedFetch } from "./fetchTimeout";

/** Public release feed. GitHub's API sends `Access-Control-Allow-Origin: *`, so the browser can read it. */
export const RELEASE_URL = "https://api.github.com/repos/bladecell/CAN-Sniffer/releases/latest";
/** Release assets are named `can-sniffer-<target>-<version>.bin` (tag `v<version>`). */
export const RELEASE_TARGETS = ["firmware", "web"] as const;
export type ReleaseTarget = (typeof RELEASE_TARGETS)[number];
/** `can-sniffer-fw-1.2.0.bin` or `can-sniffer-web-1.2.0.bin`. */
export const assetName = (target: ReleaseTarget, version: string) => `can-sniffer-${target === "firmware" ? "fw" : "web"}-${version}.bin`;
const NOTES_MAX = 1200;

export interface ReleaseAsset {
  name: string;
  /** `browser_download_url`. Release assets sit behind a redirect with no CORS header, so the browser cannot read the bytes (docs/ota.md). */
  url: string;
}
export interface LatestRelease {
  /** Tag without the leading `v`. */
  version: string;
  pageUrl: string;
  /** Plain text from the release body, cut to NOTES_MAX. Render as text only. */
  notes: string;
  assets: Partial<Record<ReleaseTarget, ReleaseAsset>>;
}

export type ReleaseErrorCode = "OFFLINE" | "NO_RELEASES" | "RATE_LIMIT" | "HTTP" | "BAD_REPLY";
export class ReleaseError extends Error {
  constructor(
    message: string,
    readonly code: ReleaseErrorCode,
  ) {
    super(message);
  }
}

/** Same rule as the firmware's ota_policy: MAJOR.MINOR[.PATCH], optional `v`, a `-`/`+` suffix is ignored. Anything else (git hash, `dev`) is not a version. */
export function parseVersion(text: string | null | undefined): [number, number, number] | null {
  const m = /^v?(\d+)\.(\d+)(?:\.(\d+))?(?:[-+].*)?$/.exec(text ?? "");
  if (!m) return null;
  return [Number(m[1]), Number(m[2]), Number(m[3] ?? 0)];
}

/** `unknown` when either side is not a version: the caller offers the update. */
export function compareVersion(installed: string | null | undefined, latest: string): "older" | "same" | "newer" | "unknown" {
  const a = parseVersion(installed);
  const b = parseVersion(latest);
  if (!a || !b) return "unknown";
  for (let i = 0; i < 3; i++) if (a[i] !== b[i]) return a[i] < b[i] ? "older" : "newer";
  return "same";
}

const bad = (): never => {
  throw new ReleaseError("Unexpected reply from GitHub.", "BAD_REPLY");
};

/** Reads the subset of GitHub's release object the UI uses. Throws BAD_REPLY on anything else. */
export function parseLatestRelease(json: unknown): LatestRelease {
  if (typeof json !== "object" || json === null) return bad();
  const r = json as Record<string, unknown>;
  if (typeof r.tag_name !== "string" || parseVersion(r.tag_name) === null) return bad();
  const version = r.tag_name.replace(/^v/, "");
  const assets: LatestRelease["assets"] = {};
  const list = Array.isArray(r.assets) ? r.assets : [];
  for (const target of RELEASE_TARGETS) {
    const name = assetName(target, version);
    const hit = list.find((a): a is { name: string; browser_download_url: string } => typeof a === "object" && a !== null && (a as { name?: unknown }).name === name && typeof (a as { browser_download_url?: unknown }).browser_download_url === "string");
    if (hit) assets[target] = { name, url: hit.browser_download_url };
  }
  const body = typeof r.body === "string" ? r.body.trim() : "";
  return {
    version,
    pageUrl: typeof r.html_url === "string" ? r.html_url : "https://github.com/bladecell/CAN-Sniffer/releases",
    notes: body.length > NOTES_MAX ? `${body.slice(0, NOTES_MAX).trimEnd()}…` : body,
    assets,
  };
}

/** Maps a non-OK reply to the short text the user sees. 403 and 429 are GitHub's rate limit. */
export function releaseHttpError(status: number): ReleaseError {
  if (status === 404) return new ReleaseError("No releases published yet.", "NO_RELEASES");
  if (status === 403 || status === 429) return new ReleaseError("GitHub rate limit reached. Try again later.", "RATE_LIMIT");
  return new ReleaseError(`GitHub answered ${status}.`, "HTTP");
}

type FetchFn = (url: string, init?: RequestInit) => Promise<Response>;

/** `fetchFn` is the test seam. A network or CORS failure surfaces as a TypeError from fetch, which becomes OFFLINE. */
export async function fetchLatestRelease(fetchFn: FetchFn = (url, init) => timedFetch(fetch, url, init)): Promise<LatestRelease> {
  let response: Response;
  try {
    response = await fetchFn(RELEASE_URL, { headers: { Accept: "application/vnd.github+json" } });
  } catch {
    throw new ReleaseError("No internet from this browser.", "OFFLINE");
  }
  if (!response.ok) throw releaseHttpError(response.status);
  let json: unknown;
  try {
    json = await response.json();
  } catch {
    return bad();
  }
  return parseLatestRelease(json);
}

import { timedFetch } from "./fetchTimeout";

/** Public release list. GitHub's API sends `Access-Control-Allow-Origin: *`, so the browser can read it. */
export const RELEASES_URL = "https://api.github.com/repos/bladecell/CAN-Sniffer/releases?per_page=30";
export const RELEASE_TARGETS = ["firmware", "web"] as const;
export type ReleaseTarget = (typeof RELEASE_TARGETS)[number];
/** Firmware and web ship separately: `fw-vX.Y.Z` and `web-vX.Y.Z` tags. */
export const TAG_PREFIX = { firmware: "fw-v", web: "web-v" } satisfies Record<ReleaseTarget, string>;
/** `can-sniffer-fw-1.2.0.bin` or `can-sniffer-web-1.2.0.bin`. */
export const assetName = (target: ReleaseTarget, version: string) => `can-sniffer-${target === "firmware" ? "fw" : "web"}-${version}.bin`;
const NOTES_MAX = 1200;

export interface ReleaseAsset {
  name: string;
  /** `browser_download_url`. Release assets sit behind a redirect with no CORS header, so the browser cannot read the bytes (docs/ota.md). */
  url: string;
}
export interface TargetRelease {
  target: ReleaseTarget;
  /** Full tag, e.g. `fw-v1.2.4`. Also the mirror folder name. */
  tag: string;
  /** MAJOR.MINOR.PATCH, no prefix. */
  version: string;
  pageUrl: string;
  /** Plain text from the release body, cut to NOTES_MAX. Render as text only. */
  notes: string;
  /** Null when this release has no file for the target. */
  asset: ReleaseAsset | null;
}
/** Newest non-draft, non-prerelease release per target. A target with no release is absent. */
export type ReleaseFeed = Partial<Record<ReleaseTarget, TargetRelease>>;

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

/** "available" when the installed build is older or not a version (offer the update); "current" otherwise. */
export function targetStatus(installed: string | null | undefined, release: TargetRelease): "available" | "current" {
  const cmp = compareVersion(installed, release.version);
  return cmp === "older" || cmp === "unknown" ? "available" : "current";
}

/** What a Device row shows: nothing before its check, "update" when there is a newer file to install, "unavailable" when the release has no file for it. */
export type RowState = "unchecked" | "current" | "update" | "unavailable";
export function rowState(installed: string | null | undefined, release: TargetRelease | undefined, checked: boolean): RowState {
  if (!checked) return "unchecked";
  if (!release) return "unavailable";
  if (targetStatus(installed, release) === "current") return "current";
  return release.asset ? "update" : "unavailable";
}

const bad = (): never => {
  throw new ReleaseError("Unexpected reply from GitHub.", "BAD_REPLY");
};

/** Keeps the newest release per target by tag prefix and semver. Drafts, prereleases and other tags are skipped. Throws BAD_REPLY when the reply is not a list. */
export function parseReleases(json: unknown): ReleaseFeed {
  if (!Array.isArray(json)) return bad();
  const feed: ReleaseFeed = {};
  for (const item of json) {
    if (typeof item !== "object" || item === null) continue;
    const r = item as Record<string, unknown>;
    if (r.draft === true || r.prerelease === true || typeof r.tag_name !== "string") continue;
    const tag = r.tag_name;
    const target = RELEASE_TARGETS.find((t) => tag.startsWith(TAG_PREFIX[t]));
    if (!target) continue;
    const version = tag.slice(TAG_PREFIX[target].length);
    if (!/^\d+\.\d+\.\d+$/.test(version)) continue;
    const current = feed[target];
    if (current && compareVersion(current.version, version) !== "older") continue;
    const name = assetName(target, version);
    const list = Array.isArray(r.assets) ? r.assets : [];
    const hit = list.find((a): a is { name: string; browser_download_url: string } => typeof a === "object" && a !== null && (a as { name?: unknown }).name === name && typeof (a as { browser_download_url?: unknown }).browser_download_url === "string");
    const body = typeof r.body === "string" ? r.body.trim() : "";
    feed[target] = {
      target,
      tag,
      version,
      pageUrl: typeof r.html_url === "string" ? r.html_url : "https://github.com/bladecell/CAN-Sniffer/releases",
      notes: body.length > NOTES_MAX ? `${body.slice(0, NOTES_MAX).trimEnd()}…` : body,
      asset: hit ? { name, url: hit.browser_download_url } : null,
    };
  }
  return feed;
}

/** Maps a non-OK reply to the short text the user sees. 403 and 429 are GitHub's rate limit. */
export function releaseHttpError(status: number): ReleaseError {
  if (status === 404) return new ReleaseError("No releases published yet.", "NO_RELEASES");
  if (status === 403 || status === 429) return new ReleaseError("GitHub rate limit reached. Try again later.", "RATE_LIMIT");
  return new ReleaseError(`GitHub answered ${status}.`, "HTTP");
}

type FetchFn = (url: string, init?: RequestInit) => Promise<Response>;

/** `fetchFn` is the test seam. A network or CORS failure surfaces as a TypeError from fetch, which becomes OFFLINE. */
export async function fetchReleases(fetchFn: FetchFn = (url, init) => timedFetch(fetch, url, init)): Promise<ReleaseFeed> {
  let response: Response;
  try {
    response = await fetchFn(RELEASES_URL, { headers: { Accept: "application/vnd.github+json" } });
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
  return parseReleases(json);
}

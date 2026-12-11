import { describe, expect, test } from "bun:test";
import { compareVersion, fetchReleases, parseReleases, parseVersion, RELEASES_URL, ReleaseError, releaseHttpError, rowState, targetStatus, type TargetRelease } from "./releaseCheck";

const asset = (name: string) => ({ name, browser_download_url: `https://github.com/x/${name}` });
/** A GitHub release object with the target's own file attached. */
const rel = (tag: string, extra: Record<string, unknown> = {}) => {
  const version = tag.replace(/^(fw|web)-v/, "");
  const kind = tag.startsWith("fw-") ? "fw" : "web";
  return {
    tag_name: tag,
    html_url: `https://github.com/bladecell/CAN-Sniffer/releases/tag/${tag}`,
    body: `Notes for ${tag}`,
    draft: false,
    prerelease: false,
    assets: [asset("SHA256SUMS"), asset(`can-sniffer-${kind}-${version}.bin`)],
    ...extra,
  };
};

const json = (body: unknown, status = 200) => new Response(JSON.stringify(body), { status, headers: { "Content-Type": "application/json" } });

describe("parseVersion and compareVersion", () => {
  test("reads MAJOR.MINOR[.PATCH] with an optional v and ignores a suffix", () => {
    expect(parseVersion("v1.2.3")).toEqual([1, 2, 3]);
    expect(parseVersion("1.2")).toEqual([1, 2, 0]);
    expect(parseVersion("1.2.0-3-gabc")).toEqual([1, 2, 0]);
  });

  test("git hashes, undotted numbers and empty values are not versions", () => {
    expect(parseVersion("192d51d")).toBeNull();
    expect(parseVersion("dev")).toBeNull();
    expect(parseVersion("12")).toBeNull();
    expect(parseVersion(undefined)).toBeNull();
    expect(parseVersion("")).toBeNull();
  });

  test("orders numerically, not as text", () => {
    expect(compareVersion("1.9.0", "1.10.0")).toBe("older");
    expect(compareVersion("1.2.0", "1.2.0")).toBe("same");
    expect(compareVersion("2.0.0", "1.9.9")).toBe("newer");
  });

  test("a non-version on either side is unknown", () => {
    expect(compareVersion("192d51d", "1.2.0")).toBe("unknown");
    expect(compareVersion("1.2.0", "dev")).toBe("unknown");
  });
});

describe("parseReleases", () => {
  test("picks the firmware and web release by tag prefix, each with its own asset and notes", () => {
    const feed = parseReleases([rel("fw-v1.2.4"), rel("web-v1.0.1")]);
    expect(feed.firmware).toMatchObject({ target: "firmware", tag: "fw-v1.2.4", version: "1.2.4", notes: "Notes for fw-v1.2.4" });
    expect(feed.firmware?.asset).toEqual({ name: "can-sniffer-fw-1.2.4.bin", url: "https://github.com/x/can-sniffer-fw-1.2.4.bin" });
    expect(feed.web).toMatchObject({ target: "web", tag: "web-v1.0.1", version: "1.0.1" });
    expect(feed.web?.asset?.name).toBe("can-sniffer-web-1.0.1.bin");
  });

  test("keeps the newest per target by semver, not by list order or text", () => {
    const feed = parseReleases([rel("fw-v1.9.0"), rel("fw-v1.10.0"), rel("fw-v1.2.0")]);
    expect(feed.firmware?.version).toBe("1.10.0");
  });

  test("a web release does not replace the firmware, even when it is newer", () => {
    const feed = parseReleases([rel("web-v3.0.0"), rel("fw-v1.2.4")]);
    expect(feed.firmware?.version).toBe("1.2.4");
    expect(feed.web?.version).toBe("3.0.0");
  });

  test("drafts and prereleases are skipped even when they are newer", () => {
    const feed = parseReleases([rel("fw-v2.0.0", { draft: true }), rel("fw-v1.9.0", { prerelease: true }), rel("fw-v1.2.4")]);
    expect(feed.firmware?.version).toBe("1.2.4");
  });

  test("a target with no release is absent, not invented", () => {
    const feed = parseReleases([rel("fw-v1.2.4")]);
    expect(feed.firmware).toBeDefined();
    expect(feed.web).toBeUndefined();
    expect(parseReleases([])).toEqual({});
  });

  test("the old single vX.Y.Z tags and other names are ignored", () => {
    expect(parseReleases([rel("v1.2.0"), rel("nightly"), rel("fw-1.2.0")])).toEqual({});
  });

  test("a tag whose version is not MAJOR.MINOR.PATCH is ignored", () => {
    expect(parseReleases([rel("fw-v1.2"), rel("fw-v1.2.0-rc1")])).toEqual({});
  });

  test("a release without its own file keeps asset null, and the notes are cut", () => {
    const feed = parseReleases([rel("web-v1.0.1", { assets: [asset("SHA256SUMS")], body: "a".repeat(5000) })]);
    expect(feed.web?.asset).toBeNull();
    expect(feed.web?.notes.length).toBeLessThanOrEqual(1201);
    expect(feed.web?.notes.endsWith("…")).toBe(true);
  });

  test("a file of the other target is not used as this target's asset", () => {
    const feed = parseReleases([rel("fw-v1.2.4", { assets: [asset("can-sniffer-web-1.2.4.bin")] })]);
    expect(feed.firmware?.asset).toBeNull();
  });

  test("a reply that is not a list is a bad reply, and bad items are skipped", () => {
    for (const bad of [null, "text", {}, { tag_name: "fw-v1.2.4" }]) {
      expect(() => parseReleases(bad)).toThrow(ReleaseError);
    }
    expect(parseReleases([null, "x", 3, rel("fw-v1.2.4")]).firmware?.version).toBe("1.2.4");
  });
});

describe("targetStatus", () => {
  const latest = parseReleases([rel("fw-v1.2.4")]).firmware as TargetRelease;

  test("an older installed build is offered the update, an equal or newer one is current", () => {
    expect(targetStatus("1.2.3", latest)).toBe("available");
    expect(targetStatus("1.2.4", latest)).toBe("current");
    expect(targetStatus("1.3.0", latest)).toBe("current");
  });

  test("an installed build that is not a version (git hash) is offered the update", () => {
    expect(targetStatus("192d51d", latest)).toBe("available");
  });
});

describe("mixed statuses per target", () => {
  test("one target can be current while the other has an update", () => {
    const feed = parseReleases([rel("fw-v1.2.4"), rel("web-v1.0.1")]);
    expect(feed.firmware && targetStatus("1.2.4", feed.firmware)).toBe("current");
    expect(feed.web && targetStatus("0.9.0", feed.web)).toBe("available");
  });
});

describe("releaseHttpError", () => {
  test("404 means no releases, 403 and 429 mean the rate limit", () => {
    expect(releaseHttpError(404)).toMatchObject({ code: "NO_RELEASES", message: "No releases published yet." });
    expect(releaseHttpError(403).code).toBe("RATE_LIMIT");
    expect(releaseHttpError(429).code).toBe("RATE_LIMIT");
    expect(releaseHttpError(500)).toMatchObject({ code: "HTTP", message: "GitHub answered 500." });
  });
});

describe("fetchReleases", () => {
  test("asks the public release list (per_page=30) and parses the reply", async () => {
    const calls: string[] = [];
    const feed = await fetchReleases(async (url) => {
      calls.push(url);
      return json([rel("fw-v1.2.4"), rel("web-v1.0.1")]);
    });
    expect(calls).toEqual([RELEASES_URL]);
    expect(RELEASES_URL).toBe("https://api.github.com/repos/bladecell/CAN-Sniffer/releases?per_page=30");
    expect(feed.firmware?.version).toBe("1.2.4");
    expect(feed.web?.version).toBe("1.0.1");
  });

  test("an empty list is no release for either target, not an error", async () => {
    expect(await fetchReleases(async () => json([]))).toEqual({});
  });

  test("no releases, rate limit, server error and bad JSON each get their own error", async () => {
    await expect(fetchReleases(async () => json({ message: "Not Found" }, 404))).rejects.toMatchObject({ code: "NO_RELEASES" });
    await expect(fetchReleases(async () => json({ message: "limit" }, 403))).rejects.toMatchObject({ code: "RATE_LIMIT" });
    await expect(fetchReleases(async () => json({}, 502))).rejects.toMatchObject({ code: "HTTP" });
    await expect(fetchReleases(async () => new Response("<html>", { status: 200 }))).rejects.toMatchObject({ code: "BAD_REPLY" });
  });

  test("a network or CORS failure is reported as no internet", async () => {
    const error = await fetchReleases(async () => {
      throw new TypeError("Failed to fetch");
    }).catch((e: unknown) => e);
    expect(error).toBeInstanceOf(ReleaseError);
    expect(error).toMatchObject({ code: "OFFLINE", message: "No internet from this browser." });
  });
});

describe("rowState", () => {
  const latest = parseReleases([rel("fw-v1.2.4")]).firmware as TargetRelease;
  const noFile = parseReleases([{ ...rel("fw-v1.2.4"), assets: [] }]).firmware as TargetRelease;

  test("no pill before the row's own check", () => {
    expect(rowState("1.2.3", latest, false)).toBe("unchecked");
  });

  test("current, update, or unavailable after the check", () => {
    expect(rowState("1.2.4", latest, true)).toBe("current");
    expect(rowState("1.2.3", latest, true)).toBe("update");
    expect(rowState("1.2.3", noFile, true)).toBe("unavailable");
    expect(rowState("1.2.3", undefined, true)).toBe("unavailable");
  });
});

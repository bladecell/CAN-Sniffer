import { describe, expect, test } from "bun:test";
import { RELEASE_URL, ReleaseError, compareVersion, fetchLatestRelease, parseLatestRelease, parseVersion, releaseHttpError } from "./releaseCheck";

const release = {
  tag_name: "v1.2.0",
  html_url: "https://github.com/bladecell/CAN-Sniffer/releases/tag/v1.2.0",
  body: "  Faster polling.\n<b>not html</b>  ",
  assets: [
    { name: "SHA256SUMS", browser_download_url: "https://github.com/x/SHA256SUMS" },
    { name: "can-sniffer-fw-1.2.0.bin", browser_download_url: "https://github.com/x/fw" },
    { name: "can-sniffer-web-1.2.0.bin", browser_download_url: "https://github.com/x/web" },
  ],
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
    expect(compareVersion("1.2.0", "v1.2.0")).toBe("same");
    expect(compareVersion("2.0.0", "1.9.9")).toBe("newer");
  });

  test("a non-version on either side is unknown", () => {
    expect(compareVersion("192d51d", "1.2.0")).toBe("unknown");
    expect(compareVersion("1.2.0", "dev")).toBe("unknown");
  });
});

describe("parseLatestRelease", () => {
  test("finds the firmware and web assets for the tag and keeps the notes as text", () => {
    const parsed = parseLatestRelease(release);
    expect(parsed.version).toBe("1.2.0");
    expect(parsed.assets.firmware).toEqual({ name: "can-sniffer-fw-1.2.0.bin", url: "https://github.com/x/fw" });
    expect(parsed.assets.web?.url).toBe("https://github.com/x/web");
    expect(parsed.notes).toBe("Faster polling.\n<b>not html</b>");
  });

  test("a missing asset is left out, not invented", () => {
    const parsed = parseLatestRelease({ ...release, assets: [release.assets[1]] });
    expect(parsed.assets.firmware).toBeDefined();
    expect(parsed.assets.web).toBeUndefined();
  });

  test("long notes are cut", () => {
    const parsed = parseLatestRelease({ ...release, body: "a".repeat(5000) });
    expect(parsed.notes.length).toBeLessThanOrEqual(1201);
    expect(parsed.notes.endsWith("…")).toBe(true);
  });

  test("a reply without a version tag is a bad reply", () => {
    for (const bad of [null, "text", {}, { tag_name: "nightly" }]) {
      expect(() => parseLatestRelease(bad)).toThrow(ReleaseError);
    }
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

describe("fetchLatestRelease", () => {
  test("asks the public release endpoint and parses the reply", async () => {
    const calls: string[] = [];
    const found = await fetchLatestRelease(async (url) => {
      calls.push(url);
      return json(release);
    });
    expect(calls).toEqual([RELEASE_URL]);
    expect(found.version).toBe("1.2.0");
  });

  test("no releases, rate limit, server error and bad JSON each get their own error", async () => {
    await expect(fetchLatestRelease(async () => json({ message: "Not Found" }, 404))).rejects.toMatchObject({ code: "NO_RELEASES" });
    await expect(fetchLatestRelease(async () => json({ message: "limit" }, 403))).rejects.toMatchObject({ code: "RATE_LIMIT" });
    await expect(fetchLatestRelease(async () => json({}, 502))).rejects.toMatchObject({ code: "HTTP" });
    await expect(fetchLatestRelease(async () => new Response("<html>", { status: 200 }))).rejects.toMatchObject({ code: "BAD_REPLY" });
  });

  test("a network or CORS failure is reported as no internet", async () => {
    const error = await fetchLatestRelease(async () => {
      throw new TypeError("Failed to fetch");
    }).catch((e: unknown) => e);
    expect(error).toBeInstanceOf(ReleaseError);
    expect(error).toMatchObject({ code: "OFFLINE", message: "No internet from this browser." });
  });
});

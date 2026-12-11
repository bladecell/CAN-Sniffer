import { describe, expect, test } from "bun:test";
import { fetchRelease, installErrorText, InstallError, MAX_IMAGE_BYTES, mirrorUrl, parseSha256Sums, sha256Hex } from "./releaseInstall";

const fw = new TextEncoder().encode("firmware-image");
const fwSha = new Bun.CryptoHasher("sha256").update(fw).digest("hex");
const sums = `${"0".repeat(64)}  can-sniffer-web-1.2.0.bin\n${fwSha}  can-sniffer-fw-1.2.0.bin\n`;

/** Fake mirror: serves SHA256SUMS and the firmware file, or the given status. */
const mirror = (opts: { sums?: string | number; file?: Uint8Array | number; headers?: Record<string, string>; throws?: boolean } = {}) =>
  async (url: string) => {
    if (opts.throws) throw new TypeError("Failed to fetch");
    if (url.endsWith("/SHA256SUMS")) {
      return typeof opts.sums === "number" ? new Response("", { status: opts.sums }) : new Response(opts.sums ?? sums);
    }
    if (typeof opts.file === "number") return new Response("", { status: opts.file });
    return new Response(opts.file ?? fw, { headers: opts.headers });
  };

describe("mirrorUrl and parseSha256Sums", () => {
  test("builds the immutable per-version path on the release-mirror branch", () => {
    expect(mirrorUrl("1.2.0", "SHA256SUMS")).toBe("https://raw.githubusercontent.com/bladecell/CAN-Sniffer/release-mirror/v1.2.0/SHA256SUMS");
  });

  test("finds the digest for the named file, lowercase, in text or binary mode", () => {
    expect(parseSha256Sums(`ABCDEF${"0".repeat(58)} *can-sniffer-fw-1.2.0.bin\r\n`, "can-sniffer-fw-1.2.0.bin")).toBe(`abcdef${"0".repeat(58)}`);
    expect(parseSha256Sums(sums, "can-sniffer-fw-1.2.0.bin")).toBe(fwSha);
  });

  test("a missing file, a short digest or a name prefix is no match", () => {
    expect(parseSha256Sums(sums, "can-sniffer-fw-1.2.1.bin")).toBeNull();
    expect(parseSha256Sums("abc  can-sniffer-fw-1.2.0.bin", "can-sniffer-fw-1.2.0.bin")).toBeNull();
    expect(parseSha256Sums(`${fwSha}  can-sniffer-fw-1.2.0.bin.old`, "can-sniffer-fw-1.2.0.bin")).toBeNull();
  });
});

describe("sha256Hex", () => {
  test("hashes with SubtleCrypto", async () => {
    expect(await sha256Hex(new Blob(["abc"]), globalThis.crypto.subtle)).toBe("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  });

  test("no SubtleCrypto (plain http) gives null, not a fake digest", async () => {
    expect(await sha256Hex(new Blob(["abc"]), null)).toBeNull();
  });
});

describe("fetchRelease", () => {
  test("returns the file with download progress when the digest matches", async () => {
    const progress: number[][] = [];
    const blob = await fetchRelease("firmware", "1.2.0", (sent, total) => progress.push([sent, total]), { fetch: mirror({ headers: { "Content-Length": String(fw.byteLength) } }) });
    expect(new Uint8Array(await blob.arrayBuffer())).toEqual(fw);
    expect(progress.at(-1)).toEqual([fw.byteLength, fw.byteLength]);
  });

  test("a digest mismatch throws CHECKSUM, so nothing is returned to upload", async () => {
    const error = await fetchRelease("web", "1.2.0", () => {}, { fetch: mirror({ file: new TextEncoder().encode("tampered") }) }).catch((e: unknown) => e);
    expect(error).toBeInstanceOf(InstallError);
    expect(error).toMatchObject({ code: "CHECKSUM" });
  });

  test("without SubtleCrypto the file is returned unchecked", async () => {
    const blob = await fetchRelease("firmware", "1.2.0", () => {}, { fetch: mirror(), subtle: null });
    expect(blob.size).toBe(fw.byteLength);
  });

  test("a release not mirrored yet (404) falls back with MISSING", async () => {
    await expect(fetchRelease("firmware", "1.2.0", () => {}, { fetch: mirror({ sums: 404 }) })).rejects.toMatchObject({ code: "MISSING" });
    await expect(fetchRelease("firmware", "1.2.0", () => {}, { fetch: mirror({ file: 404 }) })).rejects.toMatchObject({ code: "MISSING" });
  });

  test("no connection is OFFLINE", async () => {
    await expect(fetchRelease("firmware", "1.2.0", () => {}, { fetch: mirror({ throws: true }) })).rejects.toMatchObject({ code: "OFFLINE", message: "No internet from this browser." });
  });

  test("SHA256SUMS without this file is NO_ENTRY and nothing is downloaded", async () => {
    await expect(fetchRelease("firmware", "1.2.0", () => {}, { fetch: mirror({ sums: "" }) })).rejects.toMatchObject({ code: "NO_ENTRY" });
  });

  test("a declared size over the cap is refused before reading", async () => {
    await expect(
      fetchRelease("firmware", "1.2.0", () => {}, { fetch: mirror({ headers: { "Content-Length": String(MAX_IMAGE_BYTES + 1) } }) }),
    ).rejects.toMatchObject({ code: "TOO_LARGE" });
  });

  test("a body that grows past the cap is cut off with TOO_LARGE", async () => {
    const big = new Uint8Array(MAX_IMAGE_BYTES + 1);
    await expect(fetchRelease("firmware", "1.2.0", () => {}, { fetch: mirror({ file: big }) })).rejects.toMatchObject({ code: "TOO_LARGE" });
  });
});

describe("installErrorText", () => {
  test("shows the message of an install error and a generic line for anything else", () => {
    expect(installErrorText(new InstallError("No internet from this browser.", "OFFLINE"))).toBe("No internet from this browser.");
    expect(installErrorText("boom")).toBe("Update failed.");
  });
});

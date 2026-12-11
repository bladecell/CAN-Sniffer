import { describe, expect, test } from "bun:test";
import { parseJsonResponse, ApiError } from "./api";
import { xhrUpload } from "./xhrUpload";

/** Minimal XMLHttpRequest: the test drives the events. */
class FakeXhr {
  upload: { onprogress?: (e: { loaded: number }) => void } = {};
  onload?: () => void;
  onerror?: () => void;
  onabort?: () => void;
  status = 0;
  responseText = "";
  headers: Record<string, string> = {};
  method = "";
  url = "";
  sent?: Blob;
  open(method: string, url: string) { this.method = method; this.url = url; }
  setRequestHeader(name: string, value: string) { this.headers[name] = value; }
  send(body: Blob) { this.sent = body; }
}

describe("xhrUpload", () => {
  test("reports bytes sent and sends the body with OTA headers", async () => {
    const xhr = new FakeXhr();
    const progress: number[] = [];
    const body = new Blob(["0123456789"]);
    const pending = xhrUpload("/api/v1/ota/firmware", body, { authorization: "Bearer t", onProgress: (n) => progress.push(n) }, () => xhr as unknown as XMLHttpRequest);
    xhr.upload.onprogress?.({ loaded: 4 });
    xhr.upload.onprogress?.({ loaded: 10 });
    xhr.status = 202;
    xhr.responseText = '{"status":"success","state":"rebooting"}';
    xhr.onload?.();
    const response = await pending;
    expect(progress).toEqual([4, 10]);
    expect([xhr.method, xhr.url, xhr.sent]).toEqual(["POST", "/api/v1/ota/firmware", body]);
    expect(xhr.headers).toEqual({ "Content-Type": "application/octet-stream", Authorization: "Bearer t" });
    expect(response.status).toBe(202);
    expect(await parseJsonResponse<{ state: string }>(response)).toEqual({ status: "success", state: "rebooting" });
  });

  test("a refusal becomes an ApiError with the device code and reason", async () => {
    const xhr = new FakeXhr();
    const pending = xhrUpload("/api/v1/ota/www", new Blob(["x"]), {}, () => xhr as unknown as XMLHttpRequest);
    xhr.status = 409;
    xhr.responseText = '{"status":"error","code":"OTA_REFUSED","reason":"A recording is running."}';
    xhr.onload?.();
    const error = await parseJsonResponse(await pending).catch((e: unknown) => e);
    expect(error).toBeInstanceOf(ApiError);
    expect(error).toMatchObject({ message: "A recording is running.", code: "OTA_REFUSED" });
  });

  test("no reply (connection lost) rejects instead of resolving", async () => {
    const xhr = new FakeXhr();
    const pending = xhrUpload("/api/v1/ota/firmware", new Blob(["x"]), {}, () => xhr as unknown as XMLHttpRequest);
    xhr.onerror?.();
    await expect(pending).rejects.toThrow("No reply from the device.");
  });
});

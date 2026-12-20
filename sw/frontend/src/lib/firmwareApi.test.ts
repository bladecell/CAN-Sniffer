import { describe, expect, test } from "bun:test";
import { createFirmwareApi } from "./firmwareApi";

const noUpload = async () => new Response("{}");

describe("firmware API client", () => {
  test("exposes every non-auth REST operation from the firmware contract", async () => {
    const calls: string[] = [];
    const api = createFirmwareApi({
      upload: noUpload,
      fetch: async (url) => { calls.push(`open ${url}`); return new Response("{}"); },
      gatedFetch: async (url, init) => { calls.push(`${init?.method ?? "GET"} ${url}`); return new Response("{}"); },
    });
    await api.index(); await api.system(); await api.reboot(); await api.sleep(); await api.setKeepAwake(true); await api.canBus(); await api.obd2();
    await api.setAutoPoll(true); await api.pidDefinitions(); await api.getPidDefinition(7);
    await api.addPidDefinitions([]); await api.replacePidDefinitions([]); await api.deletePidDefinition(7);
    await api.savePidDefinitions(); await api.loadPidDefinitions(); await api.pidFiles(); await api.getPidFile("userdata", "a.json"); await api.putPidFile("a.json", []); await api.deletePidFile("a.json"); await api.pidData(); await api.getPidData(7);
    await api.requestStaticPid(); await api.vin(); await api.requestVin(); await api.dtc(); await api.dtc(3);
    await api.dtcDescriptions(["P0301"]); await api.dtcDb(); await api.dtcDb("/sdcard/a b.bin"); await api.requestDtc(); await api.requestDtc(10); await api.clearDtc();
    await api.sdInfo(); await api.sdTree(); await api.sdTree("logs", { depth: 2, limit: 20, offset: 4 });
    await api.downloadSdFile("logs/trip.csv"); await api.uploadSdFile("logs/trip.csv", new Blob());
    await api.createSdDirectory("logs/new"); await api.deleteSdFile("logs/trip.csv");
    await api.deleteSdFile("logs/old", true); await api.copySdFile("a", "b"); await api.moveSdFile("a", "b"); await api.formatSdCard();
    await api.getSettings(); await api.patchSettings({ can: {} }); await api.startWifiScan(); await api.wifiScan();
    await api.recorder(); await api.startRecorder(); await api.stopRecorder(); await api.recorderTrips(); await api.patchRecorder({ trigger: "auto" });
    await api.armAccel(); await api.disarmAccel();
    await api.coredump(); await api.coredumpRaw(); await api.eraseCoredump();
    expect(calls).toHaveLength(57);
    expect(calls).toContain("GET /api/v1/system/coredump");
    expect(calls).toContain("GET /api/v1/system/coredump/raw");
    expect(calls).toContain("DELETE /api/v1/system/coredump");
    expect(calls).toContain("GET /api/v1/dtc/db");
    expect(calls).toContain("GET /api/v1/dtc/db?path=%2Fsdcard%2Fa%20b.bin");
    expect(calls).toContain("POST /api/v1/recorder/accel/arm");
    expect(calls).toContain("POST /api/v1/recorder/accel/disarm");
    expect(calls.filter((call) => call === "GET /api/v1/settings" || call === "GET /api/v1/wifi/scan")).toHaveLength(2);
    expect(calls.some((call) => call.includes("/api/v1/req/clear_dtc"))).toBe(true);
    expect(calls).toContain("GET /api/v1/pid_files/userdata/a.json");
    expect(calls).toContain("PUT /api/v1/pid_files/userdata/a.json");
    expect(calls).toContain("DELETE /api/v1/pid_files/userdata/a.json");
  });

  test("dashboards: GET is open, PUT is gated and sends the text as JSON", async () => {
    const calls: Array<{ url: string; init?: RequestInit; gated: boolean }> = [];
    const api = createFirmwareApi({
      upload: noUpload,
      fetch: async (url, init) => { calls.push({ url, init, gated: false }); return new Response("{}"); },
      gatedFetch: async (url, init) => { calls.push({ url, init, gated: true }); return new Response("{}"); },
    });
    await api.dashboards();
    await api.putDashboards('{"version":1}');
    expect(calls[0]).toMatchObject({ url: "/api/v1/dashboards", gated: false });
    expect(calls[0].init?.method ?? "GET").toBe("GET");
    expect(calls[1]).toMatchObject({ url: "/api/v1/dashboards", gated: true, init: { method: "PUT", body: '{"version":1}' } });
    expect(new Headers(calls[1].init?.headers).get("content-type")).toBe("application/json");
  });

  test("retries a GET answered 503 and never a non-GET", async () => {
    const waits: number[] = [];
    const calls: string[] = [];
    const busy = () => new Response("{}", { status: 503, headers: { "Retry-After": "1" } });
    const api = createFirmwareApi({
      upload: noUpload,
      fetch: async (url, init) => { calls.push(`${init?.method ?? "GET"} ${url}`); return busy(); },
      gatedFetch: async (url, init) => { calls.push(`${init?.method ?? "GET"} ${url}`); return busy(); },
      sleep: async (ms) => void waits.push(ms),
    });
    await api.system();
    await api.setAutoPoll(true);
    await api.requestVin();
    await api.wifiScan();
    expect(calls).toEqual([
      "GET /api/v1/system", "GET /api/v1/system", "GET /api/v1/system",
      "PATCH /api/v1/obd2",
      "POST /api/v1/req/vin",
      "GET /api/v1/wifi/scan", "GET /api/v1/wifi/scan", "GET /api/v1/wifi/scan",
    ]);
    expect(waits).toEqual([1000, 2000, 1000, 2000]);
  });

  test("uses documented methods, routes, auth and binary response handling", async () => {
    const calls: Array<{ url: string; init?: RequestInit; gated: boolean }> = [];
    const response = () => new Response(JSON.stringify({ status: "success" }), { status: 200 });
    const api = createFirmwareApi({
      upload: noUpload,
      fetch: async (url, init) => { calls.push({ url, init, gated: false }); return response(); },
      gatedFetch: async (url, init) => { calls.push({ url, init, gated: true }); return response(); },
    });

    await api.pidData();
    await api.getPidDefinition(12);
    await api.addPidDefinitions([]);
    await api.loadPidDefinitions();
    await api.reboot();
    await api.copySdFile("a", "b");
    await api.moveSdFile("a", "b");
    await api.formatSdCard();
    await api.wifiScan();
    await api.getSettings();
    await api.patchSettings({ can: { bitrate: 500000 } });
    await api.startWifiScan();
    await api.downloadSdFile("a/b.csv");
    await api.uploadSdFile("a/b.csv", new Blob(["x"]));
    await api.recorder();
    await api.startRecorder();
    await api.startRecorder([{ pid: 12 }, { pid: 13, min_interval_ms: 500 }]);
    await api.stopRecorder();
    await api.recorderTrips();
    await api.patchRecorder({ trigger: "auto", continuous_polling: true });

    expect(calls.map(({ url, init, gated }) => [init?.method ?? "GET", url, gated])).toEqual([
      ["GET", "/api/v1/pid_data", false],
      ["GET", "/api/v1/pid_def/12", false],
      ["POST", "/api/v1/pid_def", true],
      ["POST", "/api/v1/pid_def/load", true],
      ["POST", "/api/v1/system/reboot", true],
      ["POST", "/api/v1/sd_card/copy", true],
      ["POST", "/api/v1/sd_card/move", true],
      ["POST", "/api/v1/sd_card/format", true],
      ["GET", "/api/v1/wifi/scan", true],
      ["GET", "/api/v1/settings", true],
      ["PATCH", "/api/v1/settings", true],
      ["POST", "/api/v1/wifi/scan", true],
      ["GET", "/api/v1/sd_card/file/a/b.csv?download=true", true],
      ["PUT", "/api/v1/sd_card/file/a/b.csv", true],
      ["GET", "/api/v1/recorder", false],
      ["POST", "/api/v1/recorder/start", true],
      ["POST", "/api/v1/recorder/start", true],
      ["POST", "/api/v1/recorder/stop", true],
      ["GET", "/api/v1/recorder/trips", true],
      ["PATCH", "/api/v1/recorder", true],
    ]);
    expect(calls[19].init?.body).toBe('{"trigger":"auto","continuous_polling":true}');
    expect(calls[15].init?.body).toBeUndefined();
    expect(calls[16].init?.body).toBe('{"pids":[{"pid":12},{"pid":13,"min_interval_ms":500}]}');
    expect(calls[6].init?.body).toBe('{"source":"a","destination":"b"}');
    expect(calls[12].init?.method).toBeUndefined();
    expect(calls[13].init?.body).toBeInstanceOf(Blob);
    expect(new Headers(calls[13].init?.headers).get("Content-Type")).toBe("application/octet-stream");
  });

  test("OTA: status is open; uploads go to the target route with progress and no retry", async () => {
    const calls: string[] = [];
    const sent: number[] = [];
    const api = createFirmwareApi({
      fetch: async (url) => { calls.push(`open ${url}`); return new Response("{}"); },
      gatedFetch: async () => new Response("{}"),
      upload: async (url, body, onProgress) => {
        calls.push(`upload ${url} ${body.size}`);
        onProgress(body.size);
        return new Response("{}", { status: 202 });
      },
    });
    await api.otaStatus();
    await api.otaUpload("firmware", new Blob(["abc"]), (n) => sent.push(n));
    await api.otaUpload("www", new Blob(["xy"]), () => {});
    expect(calls).toEqual(["open /api/v1/ota/status", "upload /api/v1/ota/firmware 3", "upload /api/v1/ota/www 2"]);
    expect(sent).toEqual([3]);
  });
});

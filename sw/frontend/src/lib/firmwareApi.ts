import { sdCardFileEndpoint } from "./api";
import { retryBusy } from "./retryBusy";
import type {
  CanBusStatus, CanModeStatus, CanSendStatus, CaptureList, CaptureStatus, RecorderSettingsPatch, RecorderStatus, RecorderTrips, DtcDbResponse, DtcDescriptionResponse, DtcResponse, Obd2StatusWire, PidDataWire, PidDefinitionWire,
  SDCardInfo, SdTreeNode, SystemStatus, OtaStatus, OtaTarget, CoredumpSummary,
} from "./types";

type Json = Record<string, unknown>;
export interface FirmwareApiDeps {
  fetch(url: string, init?: RequestInit): Promise<Response>;
  gatedFetch(url: string, init?: RequestInit): Promise<Response>;
  /** POSTs a raw body with upload progress (XMLHttpRequest, see xhrUpload.ts). Not retried. */
  upload(url: string, body: Blob, onProgress: (sent: number) => void): Promise<Response>;
  /** Test seam for the 503 retry wait. */
  sleep?(ms: number): Promise<void>;
}
export type FirmwareResponse<T> = Response & { readonly responseType?: T };
const jsonHeaders = { "Content-Type": "application/json" };
const body = (method: string, value?: unknown): RequestInit => ({
  method,
  ...(value === undefined ? {} : { headers: jsonHeaders, body: JSON.stringify(value) }),
});

/** Typed HTTP boundary for every documented non-auth firmware operation. It never executes calls by itself. */
export function createFirmwareApi(deps: FirmwareApiDeps) {
  /** GETs ride out a 503 (retryBusy); other methods are sent once, since a retry could repeat their effect. */
  const idempotent = (fetchFn: (url: string, init?: RequestInit) => Promise<Response>) => (url: string, init?: RequestInit) =>
    (init?.method ?? "GET") === "GET" ? retryBusy(() => fetchFn(url, init), { sleep: deps.sleep }) : fetchFn(url, init);
  const open = <T>(url: string, init?: RequestInit): Promise<FirmwareResponse<T>> => idempotent(deps.fetch)(url, init);
  const gated = <T>(url: string, init?: RequestInit): Promise<FirmwareResponse<T>> => idempotent(deps.gatedFetch)(url, init);
  return {
    index: () => open<string>("/"),
    system: () => open<SystemStatus>("/api/v1/system"),
    reboot: () => gated<Json>("/api/v1/system/reboot", body("POST")),
    sleep: () => gated<Json>("/api/v1/system/sleep", body("POST")),
    setKeepAwake: (enabled: boolean) => gated<{ keep_awake: boolean }>("/api/v1/system/keep_awake", body("POST", { enabled })),
    coredump: () => gated<CoredumpSummary>("/api/v1/system/coredump"),
    /** The raw image. 404 none stored, 503 BUSY another download or an erase. */
    coredumpRaw: () => gated("/api/v1/system/coredump/raw"),
    /** 204, also when none is stored. 503 BUSY while a download runs. */
    eraseCoredump: () => gated<void>("/api/v1/system/coredump", body("DELETE")),
    canBus: () => open<CanBusStatus>("/api/v1/can_bus"),
    canMode: () => open<CanModeStatus>("/api/v1/can/mode"),
    setCanMode: (mode: { mode: "monitor" | "raw"; isotp_flow_control?: boolean }) => gated<CanModeStatus>("/api/v1/can/mode", body("POST", mode)),
    canSend: () => open<CanSendStatus>("/api/v1/can/send"),
    canCapture: () => open<CaptureStatus>("/api/v1/can/capture"),
    startCapture: () => gated<CaptureStatus>("/api/v1/can/capture/start", body("POST")),
    stopCapture: () => gated<CaptureStatus>("/api/v1/can/capture/stop", body("POST")),
    captureList: () => gated<CaptureList>("/api/v1/can/captures"),
    downloadCapture: (name: string) => gated(`/api/v1/can/captures/${encodeURIComponent(name)}`),
    deleteCapture: (name: string) => gated<Json>(`/api/v1/can/captures/${encodeURIComponent(name)}`, body("DELETE")),
    /** One frame: `{status:"sent"}` once the frame left the controller. */
    sendCanFrame: (frame: { id: number; data: string }) => gated<Json>("/api/v1/can/send", body("POST", frame)),
    /** A sender plan: `{frames, period_ms, repeat}`. The reply is the sender status. */
    sendCanPlan: (plan: unknown) => gated<CanSendStatus>("/api/v1/can/send", body("POST", plan)),
    stopCanSend: () => gated<CanSendStatus>("/api/v1/can/send/stop", body("POST")),
    obd2: () => open<Obd2StatusWire>("/api/v1/obd2"),
    setAutoPoll: (on: boolean) => open<{ auto_poll: boolean; polling: boolean }>("/api/v1/obd2", body("PATCH", { auto_poll: on })),
    pidDefinitions: () => open<{ data: PidDefinitionWire[]; count: number }>("/api/v1/pid_def"),
    getPidDefinition: (pid: number) => open<PidDefinitionWire>(`/api/v1/pid_def/${pid}`),
    addPidDefinitions: (defs: unknown[]) => gated<Json>("/api/v1/pid_def", body("POST", defs)),
    replacePidDefinitions: (defs: unknown[]) => gated<void>("/api/v1/pid_def", body("PUT", defs)),
    deletePidDefinition: (pid: number) => gated<void>(`/api/v1/pid_def/${pid}`, body("DELETE")),
    /** PID files the device can load: built in, device and SD card. Auth-gated like the other SD listings. */
    pidFiles: () => gated<unknown>("/api/v1/pid_files"),
    /** The stored JSON of a device or built-in file. 400 BAD_NAME, 404, 413, 500. */
    getPidFile: (root: "userdata" | "defaults", name: string) => gated<unknown>(`/api/v1/pid_files/${root}/${encodeURIComponent(name)}`),
    /** Creates or replaces a device file from a PID array. 201 created, 200 replaced; 403 READ_ONLY, 409 STORE_FULL, 413, 415, 422, 503 BUSY. */
    putPidFile: (name: string, defs: unknown[]) => gated<Json>(`/api/v1/pid_files/userdata/${encodeURIComponent(name)}`, body("PUT", defs)),
    /** 204. 403 READ_ONLY, 404, 409 ACTIVE_FILE (the file in use), 503 BUSY. */
    deletePidFile: (name: string) => gated<void>(`/api/v1/pid_files/userdata/${encodeURIComponent(name)}`, body("DELETE")),
    savePidDefinitions: (pid_def_path?: string) => gated<Json>("/api/v1/pid_def/save", body("POST", pid_def_path === undefined ? undefined : { pid_def_path })),
    loadPidDefinitions: (pid_def_path?: string) => gated<Json>("/api/v1/pid_def/load", body("POST", pid_def_path === undefined ? undefined : { pid_def_path })),
    pidData: () => open<{ data: PidDataWire[]; count: number }>("/api/v1/pid_data"),
    getPidData: (pid: number) => open<PidDataWire>(`/api/v1/pid_data/${pid}`),
    requestStaticPid: () => open<Json>("/api/v1/req/static_pid", body("POST")),
    vin: () => open<{ vin: string }>("/api/v1/vin"),
    requestVin: () => open<Json>("/api/v1/req/vin", body("POST")),
    dtc: (mode?: 3 | 7 | 10) => open<DtcResponse>(`/api/v1/dtc${mode === undefined ? "" : `?mode=${mode}`}`),
    dtcDescriptions: (codes: readonly string[]) => open<DtcDescriptionResponse>(`/api/v1/dtc/descriptions?codes=${codes.map(encodeURIComponent).join(",")}`),
    /** No path: the file DTC lookups use. 400 BAD_PATH, 503 card busy or not mounted (a card path). */
    dtcDb: (path?: string) => gated<DtcDbResponse>(`/api/v1/dtc/db${path === undefined ? "" : `?path=${encodeURIComponent(path)}`}`),
    requestDtc: (mode?: 3 | 7 | 10) => open<Json>(`/api/v1/req/dtc${mode === undefined ? "" : `?mode=${mode}`}`, body("POST")),
    clearDtc: () => gated<Json>("/api/v1/req/clear_dtc", body("POST")),
    /** Open. 200 is the stored document (header X-Dashboards-Path: the file served), 404 when none is stored. */
    dashboards: () => open<unknown>("/api/v1/dashboards"),
    /** Body is the document JSON, at most 64 KiB. 400, 409 STORE_FULL, 413, 503 card unavailable. */
    putDashboards: (json: string) => gated<Json>("/api/v1/dashboards", { method: "PUT", headers: jsonHeaders, body: json }),
    sdInfo: () => open<SDCardInfo>("/api/v1/sd_card/info"),
    sdTree: (path = "", query: { depth?: number; limit?: number; offset?: number } = {}) => {
      const qs = new URLSearchParams(Object.entries(query).filter(([, v]) => v !== undefined).map(([k, v]) => [k, String(v)]));
      return gated<SdTreeNode>(`/api/v1/sd_card/tree${path ? `/${path.split("/").map(encodeURIComponent).join("/")}` : ""}${qs.size ? `?${qs}` : ""}`);
    },
    downloadSdFile: (path: string) => gated(sdCardFileEndpoint(path) + "?download=true"),
    uploadSdFile: (path: string, file: Blob) => gated(sdCardFileEndpoint(path), { method: "PUT", headers: { "Content-Type": "application/octet-stream" }, body: file }),
    createSdDirectory: (path: string) => gated(sdCardFileEndpoint(path, true), { method: "PUT", body: "" }),
    deleteSdFile: (path: string, directory = false) => gated(sdCardFileEndpoint(path, directory), body("DELETE")),
    copySdFile: (source: string, destination: string) => gated<Json>("/api/v1/sd_card/copy", body("POST", { source, destination })),
    /** One rename on the card, files only. 409 EXISTS (destination exists), 409 IN_USE, 404 source missing, 400 bad path, directory source or missing destination folder. */
    moveSdFile: (source: string, destination: string) => gated<Json>("/api/v1/sd_card/move", body("POST", { source, destination })),
    formatSdCard: () => gated<Json>("/api/v1/sd_card/format", body("POST")),
    getSettings: () => gated<Json>("/api/v1/settings"),
    patchSettings: (settings: Json) => gated<Json>("/api/v1/settings", body("PATCH", settings)),
    startWifiScan: () => gated<Json>("/api/v1/wifi/scan", body("POST")),
    wifiScan: () => gated<Json>("/api/v1/wifi/scan"),
    recorder: () => open<RecorderStatus>("/api/v1/recorder"),
    /** No `pids` records the PIDs OBD2 currently polls. 409 already recording, 429 start cooldown (Retry-After seconds), 422 bad list, 503 no card. */
    startRecorder: (pids?: readonly { pid: number; min_interval_ms?: number }[]) => gated<RecorderStatus & { status: "success" }>("/api/v1/recorder/start", body("POST", pids === undefined ? undefined : { pids })),
    /** At least one key. 422 bad body, 503 the NVS write failed (nothing changed). Replies with the new settings plus the GET fields. */
    patchRecorder: (settings: RecorderSettingsPatch) => gated<RecorderStatus & { status: "success" }>("/api/v1/recorder", body("PATCH", settings)),
    stopRecorder: () => gated<RecorderStatus & { status: "success" }>("/api/v1/recorder/stop", body("POST")),
    recorderTrips: () => gated<RecorderTrips>("/api/v1/recorder/trips"),
    /** 0-100 timer. 409 ACCEL_ACTIVE / NO_SPEED / MOVING, 503 NO_SD / NOT_RUNNING / BUSY, 500 ACCEL_FAILED. Replies with the GET fields. */
    armAccel: () => gated<RecorderStatus & { status: "success" }>("/api/v1/recorder/accel/arm", body("POST")),
    /** Idempotent. Replies with the GET fields. */
    disarmAccel: () => gated<RecorderStatus & { status: "success" }>("/api/v1/recorder/accel/disarm", body("POST")),
    /** Open, cheap. Poll it while an update runs. */
    otaStatus: () => open<OtaStatus>("/api/v1/ota/status"),
    /** Raw image or bundle (`/ota/firmware`, `/ota/www`). The reply comes once the device has written and checked the body. 409 OTA_BUSY, 409 OTA_REFUSED, 422 OTA_*. */
    otaUpload: (target: OtaTarget, file: Blob, onProgress: (sent: number) => void) => deps.upload(`/api/v1/ota/${target}`, file, onProgress),
  };
}

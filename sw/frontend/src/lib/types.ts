// src/lib/types.ts
import { SvelteMap } from "svelte/reactivity";
/**
 * CORE DASHBOARD TYPES
 */
export type CardType = "pid" | "battery" | "dtcs" | "overview" | "control";
export type ControlType = "record" | "log" | "request_static_data";
export type PidDisplayMode = "card" | "chart" | "gauge" | "bar";
export type SpecialDisplayMode = "default" | "compact" | "detailed";

export interface BaseGridItem {
  id: string;
  w: number;
  h: number;
  cardType: CardType;
}

export type GaugeStyle = "arc" | "donut" | "half" | "speedometer" | "gradient";
export const GAUGE_STYLES: readonly GaugeStyle[] = ["arc", "donut", "half", "speedometer", "gradient"];

/** Car battery card: glyph, bar, gauge or chart. */
export type BatteryDisplayMode = "glyph" | "bar" | "gauge" | "chart";
export const BATTERY_DISPLAY_MODES: readonly BatteryDisplayMode[] = ["glyph", "bar", "gauge", "chart"];
/** Bar styles. solid and zones (batteries: threshold bands, PIDs: equal thirds) are the originals. */
export type BarStyle = "solid" | "zones" | "segmented" | "gradient" | "marker";
export const BAR_STYLES: readonly BarStyle[] = ["solid", "zones", "segmented", "gradient", "marker"];

export interface ControlsGridItem extends BaseGridItem {
  cardType: "control";
  displayMode: SpecialDisplayMode;
  control_elements: ControlType[];
  color: string;
}

/**
 * DATA STRUCTURES
 */

export interface DtcData {
  confirmed: DtcModeData;
  pending: DtcModeData;
  permanent: DtcModeData;
}

export interface DtcModeData {
  mode: number;
  dtc_count: number;
  dtc: singleDtc[];
}

export interface singleDtc {
  dtc: string;
  description: string;
  mode: number;
}

export interface PidValue {
  value: number;
  lastUpdated: number;
  rate: number;
  isValid: boolean;
  isSupported: boolean;
}

export interface WsCanStatus {
  state: string;
  utilization: number;
  battery_voltage: number;
}

/** `GET /system`. `state` is the supervisor enum (docs/api.md). */
export interface SystemStatus {
  api_version: number;
  app_version: string;
  uptime_s: number;
  restart_reason: string;
  mac: string;
  state: number;
  /** Volatile user hold on automatic sleep (POST /system/keep_awake). Absent on older firmware. */
  keep_awake?: boolean;
  battery_voltage: number;
  sd_card_detected: boolean;
  /** Same flag as `unavailable` in GET /sd_card/info. */
  sd_card_unavailable: boolean;
  component_status: ComponentStatus[];
  heap_free: number;
  heap_min_free: number;
  /** Free internal RAM (bytes) and its low-water mark. Below 32 KiB REST routes answer 503 BUSY. */
  heap_internal_free: number;
  heap_internal_min: number;
  /** The stored core dump (CRASH-REP2). Absent on older firmware. `id` changes with every dump, `""` when none. */
  crash?: { present: boolean; size: number; id: string };
}

/** `GET /system/coredump` (gated). The optional fields come only with `present`. */
export interface CoredumpSummary {
  present: boolean;
  id?: string;
  size?: number;
  valid?: boolean;
  panic_reason?: string;
  task?: string;
  pc?: string;
  elf_sha256?: string;
  app_version: string;
  app_elf_sha256: string;
  restart_reason: string;
}

/** Wire response of GET /pid_def; optional bounds are serialized as null when unset. */
export interface PidDefinitionWire {
  pid: number;
  mode: number;
  id: number;
  length: number;
  name: string;
  unit: string;
  description: string;
  minValue: number | null;
  maxValue: number | null;
  priority: number;
  update_interval_ms: number;
  color: number;
  icon: string;
  formula: string;
  /** A core PID the firmware built in: read-only, cannot be edited or removed. */
  builtin?: boolean;
}

export type CanBusState = "not_initialized" | "bus_off" | "not_connected" | "connected";
export type TwaiErrorState = "error_active" | "error_warning" | "error_passive" | "bus_off";

/** `GET /can_bus` */
/** GET /api/v1/can/capture: the SD capture of the raw stream. `file` is the current or last capture. */
export interface CaptureStatus {
  state: "capturing" | "idle";
  file?: string;
  rows: number;
  bytes: number;
  dropped: number;
  ended?: "stop" | "stream" | "limit" | "error";
  error?: "NO_SD" | "SD_ERROR";
}

/** GET /api/v1/can/captures, newest first. */
export interface CaptureList {
  captures: { name: string; bytes: number }[];
  truncated: boolean;
}

/** GET /api/v1/can/send: the firmware sender (one plan at a time). */
export interface CanSendStatus {
  running: boolean;
  sent: number;
  total: number;
  period_ms: number;
  error?: string;
}

/** GET /api/v1/can/mode. `mode` is `monitor` or `raw`; unknown names are kept as strings. */
export interface CanModeStatus {
  mode: "monitor" | "raw" | (string & {});
  isotp_flow_control: boolean;
  obd_parsing: boolean;
  modes: string[];
}

export interface CanBusStatus {
  state: CanBusState | (string & {}); // unknown future states are kept as strings
  bitrate: number;
  rs_mode: "high_speed" | "slope_control";
  debug_mode: boolean;
  initialized: boolean;
  bus_connected: boolean;
  node_status: {
    twai_error_state: TwaiErrorState;
    tx_error_count: number;
    rx_error_count: number;
  };
}

/** One item of `GET /pid_data`. `value` is null when the formula result is NaN. */
export interface PidDataWire {
  id: number;
  pid: number;
  value: number | null;
  lastUpdated: number;
  isSupported: boolean;
  isValid: boolean;
  update_interval_ms: number;
}

/** `GET /dtc` without a query: one group per mode (3, 7, 10). */
export interface DtcGroupWire {
  mode: number;
  type: string;
  dtc: string[];
  dtc_count: number;
}

export interface DtcResponse {
  dtcs: DtcGroupWire[];
  count: number;
  status: string;
}

/** `GET /dtc/descriptions?codes=...` */
/** GET /api/v1/dtc/db: the DTC description file checked from its header and size. */
export interface DtcDbResponse {
  status: string;
  path: string;
  valid: boolean;
  format: "v1" | "unknown";
  count: number;
  reason?: string;
  /** The configured file, when it exists but lookups passed it over. */
  skipped?: { path: string; reason: string };
}

export interface DtcDescriptionResponse {
  status: string;
  dtc_count: number;
  dtcs: { dtc: string; description: string }[];
}

export interface ComponentStatus {
  name: string;
  status: string;
}

export interface SDCardInfo {
  name: string;
  mount_path: string;
  capacity: number;
  used_space_mb: number;
  max_freq_mhz: number;
  is_sdio: boolean;
  is_mmc: boolean;
  is_mounted: boolean;
  is_present: boolean;
  /** True after 3 consecutive I/O timeouts: the card is unmounted and every SD route answers 503. */
  unavailable: boolean;
}

/** One node of `GET /sd_card/tree`: a directory has `children`, a file has `size`. */
export interface SdTreeNode {
  name?: string;
  path: string;
  type?: string;
  size?: number;
  children?: SdTreeNode[];
}

export interface Alert {
  id: number;
  message: string;
  type: "info" | "success" | "warning" | "error";
  action?: { label: string; run: () => void };
}

export interface PidDefinition {
  id: number;
  mode: number;
  pid: number;
  length: number;
  name: string;
  unit: string;
  description: string;
  formula: string;
  minValue: number;
  maxValue: number;
  update_interval_ms: number;
  color: number; // Decimal color representation
  priority: number;
  icon: string;
  /** A core PID the firmware built in: read-only. Never sent back to the device. Missing means false. */
  builtin?: boolean;
}

export interface PidDataMetrics {
  min: number;
  max: number;
  label: string;
  id: string;
  description: string;
  unit: string;
  icon: string;
  color: string;
  updateInterval: number;
  formula: string;

  currentValue: number;
  isValid: boolean;
  isSupported: boolean;
  displayValue: string;
}

/** `GET /obd2` as sent: `groups` are 7 uint32 bitmaps. */
export interface Obd2StatusWire {
  auto_poll: boolean;
  polling: boolean;
  pid_initialized: boolean;
  pid_def_count: number;
  pid_data_count: number;
  poll_task_utilization: number;
  pid_def_path: string;
  dtc_desc_path: string;
  supported_pids: { count: number; groups: number[] };
}

/** The fields of `Obd2StatusWire` the frontend validates and keeps. */
export type Obd2StatusCore = Omit<Obd2StatusWire, "pid_def_path" | "dtc_desc_path">;

/** Store model: the bitmaps expanded to a PID -> supported map. */
export interface Obd2Status extends Omit<Obd2StatusCore, "supported_pids"> {
  supported_pids: SupportedPids;
}

export interface SupportedPids {
  count: number;
  groups: SvelteMap<number, boolean>;
}
/**
 * MODULE CONSTRAINTS AND CONFIGURATIONS
 */
export interface Dimension {
  w: number;
  h: number;
}

export interface Bounds {
  min: Dimension;
  max: Dimension;
}

// Using 'satisfies' preserves explicit literal structures without losing type verification
export const MODULE_CONFIGS = {
  pid: {
    card: { min: { w: 10, h: 7 }, max: { w: 20, h: 12 } },
    chart: { min: { w: 15, h: 12 }, max: { w: 60, h: 30 } },
    gauge: { min: { w: 12, h: 12 }, max: { w: 24, h: 24 } },
    bar: { min: { w: 10, h: 8 }, max: { w: 20, h: 15 } }
  },
  battery: {
    glyph: { min: { w: 10, h: 7 }, max: { w: 18, h: 12 } },
    bar: { min: { w: 10, h: 8 }, max: { w: 20, h: 15 } },
    gauge: { min: { w: 12, h: 12 }, max: { w: 24, h: 24 } },
    chart: { min: { w: 15, h: 12 }, max: { w: 60, h: 30 } },
  },
  dtcs: { min: { w: 14, h: 8 }, max: { w: 30, h: 20 } },
  overview: { min: { w: 17, h: 11 }, max: { w: 60, h: 20 } }
} satisfies Record<string, Bounds | Record<string, Bounds>>;

export type ModuleConfigs = typeof MODULE_CONFIGS;

/**
 * HELPER FUNCTIONS
 */
export function getModuleBounds(item: { cardType: CardType; displayMode?: string }): Bounds {
  const DEFAULT_BOUNDS: Bounds = MODULE_CONFIGS.pid.card;

  if (!item) return DEFAULT_BOUNDS;

  if (item.cardType === "pid") {
    return MODULE_CONFIGS.pid[item.displayMode as PidDisplayMode] ?? DEFAULT_BOUNDS;
  }
  if (item.cardType === "battery") {
    return MODULE_CONFIGS.battery[item.displayMode as BatteryDisplayMode] ?? MODULE_CONFIGS.battery.glyph;
  }

  // Safe runtime lookup without 'any' typecasting
  if (item.cardType in MODULE_CONFIGS) {
    const staticConfig = MODULE_CONFIGS[item.cardType as keyof Omit<ModuleConfigs, "pid" | "battery">];
    return staticConfig ?? DEFAULT_BOUNDS;
  }

  return DEFAULT_BOUNDS;
}


export interface DTCFaultProps {
  code: string;
  description: string;
  mode: 3 | 7 | 10 | number | string; // Keeps specific diagnostic modes explicitly listed
  priority?: string;
  status?: string;
  [key: string]: unknown; // Prefer 'unknown' over 'any' for safer dynamic index signature checking
}

/**
 * TABLE CONSTRAINTS
 */
export type ColumnType = "text" | "string" | "number" | "code" | "badge" | "checkbox" | "toggle";

export interface Column {
  label: string;
  key: string;
  type: ColumnType;
  unit?: string;
  width_px?: number;
  unitKey?: string;
  showTooltip?: boolean;
  tooltipKey?: string;
  colorKey?: string;
  hidden?: boolean;
  formatKey?: string;
  autoShowKey?: string;
  autoShowValue?: unknown;
  showHeaderToggle?: boolean;
  showHeaderLabel?: boolean;
}

export type RecorderState = "idle" | "recording" | "stopping" | "error";
export interface RecorderStatus {
  state: RecorderState;
  last_error: string | null;
  trip: number;
  rows: number;
  dropped: number;
  file_bytes: number;
  trigger: RecorderTrigger;
  continuous_polling: boolean;
  accel: AccelStatus;
}
export type RecorderTrigger = "manual" | "auto";
/** 0-100 km/h timer, `accel` in GET /recorder and WebSocket 0x07. docs/api.md, Recorder. */
export type AccelState = "idle" | "armed" | "running" | "done" | "aborted";
export type AccelReason = "disarmed" | "bad_data" | "stale" | "bus_lost" | "speed_zero" | "timeout";
export interface AccelStatus {
  state: AccelState;
  reason: AccelReason | null;
  result_ms: number | null;
  elapsed_ms: number;
  speed_kmh: number | null;
  run: number;
  target_kmh: 100;
  /** `esp_err` name of a failed save, or null. */
  error: string | null;
}
/** PATCH /recorder body: at least one key, nothing else. */
export type RecorderSettingsPatch = { trigger?: RecorderTrigger; continuous_polling?: boolean };
export interface RecorderTrips {
  /** `perf` is a 0-100 run (`perf_NNNNNN.csv`), not a trip. */
  trips: { index: number; name: string; size: number; sidecar: boolean; kind: "trip" | "perf"; /** Finished 0-100 time for a perf run, null for a trip or an unfinished run. */ result_ms: number | null }[];
  count: number;
  truncated: boolean;
}

/** `GET /api/v1/ota/status`. `target` is the update the state belongs to; `error` is the code of the last failed attempt. */
export type OtaTarget = "firmware" | "www";
export interface OtaStatus {
  state: "idle" | "receiving" | "verifying" | "rebooting" | "error";
  target: OtaTarget | null;
  bytes: number;
  total: number;
  error: string | null;
  pending_verify: boolean;
  web_version: string | null;
}

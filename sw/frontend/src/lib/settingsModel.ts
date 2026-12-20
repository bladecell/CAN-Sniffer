import { parseHex } from "./canBus/canRuleForm";
// Settings screen model: groups, rows, search, field checks and PATCH builders. Pure, so it runs under bun test.
// Limits mirror docs/api.md (Settings rules). The firmware still validates everything; these checks only stop bad
// input before it leaves the browser.

export type GroupId = "look" | "wifi" | "modem" | "can" | "sleep" | "recorder" | "storage" | "access" | "device";

export interface RowMeta {
  readonly title: string;
  /** Extra words the search matches besides the title. */
  readonly kw: string;
}

export interface GroupMeta {
  readonly id: GroupId;
  readonly title: string;
  readonly icon: string;
  readonly kw: string;
  readonly rows: readonly RowMeta[];
}

export const ROW = {
  theme: { title: "Theme", kw: "system light dark appearance" },
  accent: { title: "Accent", kw: "colour color orange yellow green teal blue violet rose neutral" },
  ctl: { title: "Control fill", kw: "strong clear contrast button field" },
  glass: { title: "Transparency", kw: "glass blur opaque see-through surfaces cards" },
  blur: { title: "Blur", kw: "glass blur frosted backdrop surfaces" },
  background: { title: "Background", kw: "wallpaper pattern contour lines topographic sound wave bars simple shiny blobs meteor streaks shooting stars shiny overlay facets circuit board traces pcb wave layers hexagon honeycomb phosphor glow cells polygon luminary network dots lines" },
  bgDensity: { title: "Density", kw: "background pattern density amount count size slider" },
  bgVariation: { title: "Pattern", kw: "background contour variation morph slider" },
  hotspotName: { title: "Network name", kw: "ssid hotspot access point" },
  hotspotPassword: { title: "Password", kw: "hotspot wpa key" },
  channel: { title: "Channel", kw: "wifi radio 2.4 ghz" },
  join: { title: "Join your Wi-Fi", kw: "station sta network internet time updates" },
  networks: { title: "Networks found", kw: "scan nearby ssid" },
  staSsid: { title: "Other network", kw: "hidden station sta ssid join" },
  staPassword: { title: "Network password", kw: "join station key" },
  modem: { title: "Modem", kw: "lte cellular hw v2" },
  apn: { title: "APN", kw: "lte cellular sim data" },
  mqtt: { title: "MQTT broker", kw: "mqtt cloud server" },
  gnss: { title: "GNSS position", kw: "gps location" },
  bitrate: { title: "Bitrate", kw: "baud speed kbps can bus obd" },
  rxQueue: { title: "Receive queue", kw: "frames buffer rx" },
  txQueue: { title: "Transmit queue", kw: "frames buffer tx send" },
  sleepAuto: { title: "Automatic sleep", kw: "sleep inactivity battery drain idle power off" },
  stayAwakeV: { title: "Stay awake above", kw: "voltage battery alternator engine running charging sleep" },
  lowBatteryV: { title: "Low battery below", kw: "voltage battery sleep longer cycle drain protect" },
  inactivityTimeout: { title: "Sleep after idle", kw: "inactivity timeout seconds bus down sleep delay" },
  sleepInterval: { title: "Wake check every", kw: "timer wake interval seconds probe cycle" },
  lowSleepInterval: { title: "Wake check on low battery", kw: "timer wake interval seconds low battery longer" },
  buttonWake: { title: "BOOT button wakes", kw: "button gpio0 wake source press" },
  canWake: { title: "CAN activity wakes", kw: "can bus traffic wake source rx transceiver battery drain" },
  sleepState: { title: "State", kw: "status supervisor running waiting sleeping live" },
  batteryNow: { title: "Battery voltage", kw: "voltage status live car" },
  keepAwake: { title: "Keep awake", kw: "stay awake hold 30 minutes prevent sleep" },
  sleepNow: { title: "Sleep now", kw: "sleep now suspend standby" },
  hwFilter: { title: "Hardware filter", kw: "filter mask acceptance id can controller" },
  autoPoll: { title: "Auto poll", kw: "keep polling resume ignition trip" },
  recTrigger: { title: "Start trips", kw: "recorder trigger manual automatic auto engine rpm speed drive" },
  recContinuous: { title: "Keep polling", kw: "recorder continuous polling auto poll bus connected trigger readings" },
  sdStatus: { title: "Card status", kw: "sd card inserted removed mounted eject status" },
  sdUsage: { title: "Card usage", kw: "storage capacity sd used full" },
  dtcFile: { title: "DTC descriptions file", kw: "dtc fault code description bin path built-in builtin source" },
  dashboardsFile: { title: "Dashboards file", kw: "dashboards layout json path device flash sd card" },
  sdBrowse: { title: "Browse files", kw: "files folders download delete browse sd card" },
  sdFormat: { title: "Format card", kw: "erase wipe destroy sd card" },
  session: { title: "Session", kw: "log out login" },
  savedPin: { title: "Saved PIN", kw: "remember forget pin browser" },
  changePin: { title: "Change PIN", kw: "pin password 6 digits" },
  firmware: { title: "Firmware", kw: "firmware version api" },
  webUi: { title: "App", kw: "app frontend web ui version" },
  update: { title: "Update", kw: "ota firmware app upload file bin" },
  uptime: { title: "Uptime", kw: "up running time" },
  lastReset: { title: "Last reset", kw: "restart reason boot" },
  crashReport: { title: "Crash report", kw: "crash panic watchdog core dump report email" },
  freeMemory: { title: "Internal RAM", kw: "heap ram memory internal sram free" },
  debugMode: { title: "Debug mode", kw: "debug loopback simulator fake data test bench" },
  setup: { title: "Setup", kw: "onboarding first run wizard start" },
  restart: { title: "Restart", kw: "reboot device reset" },
} satisfies Record<string, RowMeta>;

export const GROUP: Record<GroupId, GroupMeta> = {
  look: { id: "look", title: "Appearance", icon: "palette", kw: "theme accent colour control fill dark light transparency blur background", rows: [ROW.theme, ROW.accent, ROW.ctl, ROW.glass, ROW.blur, ROW.background, ROW.bgVariation, ROW.bgDensity] },
  wifi: {
    id: "wifi",
    title: "Wi-Fi",
    icon: "wifi",
    kw: "wifi hotspot ssid password channel scan network join",
    rows: [ROW.hotspotName, ROW.hotspotPassword, ROW.channel, ROW.join, ROW.networks, ROW.staSsid, ROW.staPassword],
  },
  modem: { id: "modem", title: "Cellular & GNSS", icon: "tower-cell", kw: "lte gnss mqtt apn cellular modem", rows: [ROW.modem, ROW.apn, ROW.mqtt, ROW.gnss] },
  can: { id: "can", title: "CAN bus", icon: "engine", kw: "bitrate baud queue obd can filter mask acceptance", rows: [ROW.bitrate, ROW.rxQueue, ROW.txQueue, ROW.hwFilter] },
  sleep: { id: "sleep", title: "Sleep", icon: "moon", kw: "sleep battery voltage idle power drain", rows: [ROW.sleepState, ROW.batteryNow, ROW.keepAwake, ROW.sleepAuto, ROW.inactivityTimeout, ROW.sleepInterval, ROW.sleepNow, ROW.stayAwakeV, ROW.lowBatteryV, ROW.lowSleepInterval, ROW.buttonWake, ROW.canWake] },
  recorder: { id: "recorder", title: "Recorder", icon: "route", kw: "recorder trip start polling trigger automatic", rows: [ROW.autoPoll, ROW.recTrigger, ROW.recContinuous] },
  storage: { id: "storage", title: "Storage", icon: "sd-card", kw: "sd card storage format folder library", rows: [ROW.sdStatus, ROW.sdUsage, ROW.dtcFile, ROW.dashboardsFile, ROW.sdBrowse, ROW.sdFormat] },
  access: { id: "access", title: "Access", icon: "lock", kw: "pin login log out password", rows: [ROW.session, ROW.savedPin, ROW.changePin] },
  device: { id: "device", title: "Device", icon: "bolt", kw: "firmware update restart reset uptime heap factory", rows: [ROW.firmware, ROW.webUi, ROW.update, ROW.uptime, ROW.lastReset, ROW.crashReport, ROW.freeMemory, ROW.debugMode, ROW.setup, ROW.restart] },
};

export const GROUP_IDS: readonly GroupId[] = ["look", "wifi", "modem", "can", "sleep", "recorder", "storage", "access", "device"];

/** Side rail and phone list sections, in order. */
export const RAIL: readonly { label: string; ids: readonly GroupId[] }[] = [
  { label: "Look", ids: ["look"] },
  { label: "Connections", ids: ["wifi", "modem", "can"] },
  { label: "System", ids: ["sleep", "recorder", "storage", "access", "device"] },
];

/** True when every word of the query appears in the text (case-insensitive). An empty query matches everything. */
export function matches(query: string, text: string): boolean {
  const terms = query.trim().toLowerCase().split(/\s+/).filter(Boolean);
  const haystack = text.toLowerCase();
  return terms.every((term) => haystack.includes(term));
}

/** A row shows when the query matches its own title or keywords, or the group's title or keywords (then all rows show). */
export function rowShown(query: string, group: GroupMeta, row: RowMeta): boolean {
  return matches(query, `${group.title} ${group.kw}`) || matches(query, `${row.title} ${row.kw}`);
}

/** A section shows when any of its rows does, so a filtered-out section leaves no heading behind. */
export function anyShown(query: string, group: GroupMeta, rows: readonly RowMeta[]): boolean {
  return rows.some((row) => rowShown(query, group, row));
}

/** Settings is read once per live connection. A failed read waits for a new connection or "Try again", never a loop. */
export function settingsLoadDue(s: { reachable: boolean; canUse: boolean; doc: unknown; loading: boolean; loadError: string | null }): boolean {
  return s.reachable && s.canUse && s.doc === null && !s.loading && s.loadError === null;
}

export function groupShown(query: string, group: GroupMeta): boolean {
  return matches(query, `${group.title} ${group.kw}`) || group.rows.some((row) => matches(query, `${row.title} ${row.kw}`));
}

const encoder = new TextEncoder();
export const byteLength = (text: string): number => encoder.encode(text).length;

/** Whole number from text, or null when it is not a plain decimal in range. */
export function parseIntField(text: string, min: number, max: number): number | null {
  const t = text.trim();
  if (!/^\d{1,9}$/.test(t)) return null;
  const n = Number(t);
  return n >= min && n <= max ? n : null;
}

export function checkSsid(ssid: string): string | null {
  const n = byteLength(ssid);
  return n >= 1 && n <= 32 ? null : "Use 1 to 32 bytes.";
}

export function checkStaSsid(ssid: string): string | null {
  return byteLength(ssid) <= 32 ? null : "Use up to 32 bytes.";
}

/** Blank keeps the saved password (the API never returns one). */
export function checkPassword(password: string): string | null {
  if (password === "") return null;
  const n = byteLength(password);
  return n >= 8 && n <= 63 ? null : "Use 8 to 63 bytes, or leave blank to keep the saved one.";
}

export function checkPidPath(path: string): string | null {
  if (!path.startsWith("/sdcard/")) return "Start with /sdcard/.";
  if (path.split("/").includes("..")) return "No .. parts.";
  return byteLength(path) <= 255 ? null : "Use at most 255 bytes.";
}

export const BITRATES = [125000, 250000, 500000, 1000000] as const;
export const bitrateLabel = (bps: number): string => (bps >= 1000000 ? `${bps / 1000000} Mbps` : `${bps / 1000} kbps`);

export const CHANNELS = Array.from({ length: 13 }, (_, i) => i + 1);

/** The controller acceptance filter (`can.filter`, `can.mfilter_cfg`). Applied at boot. */
export interface HwFilter {
  on: boolean;
  id: number;
  mask: number;
  is_ext: boolean;
}

export interface SettingsDoc {
  wifi: { ssid: string; channel: number; mode: number; sta_ssid: string; auth_mode?: number };
  can: { bitrate: number; rx_queue_size: number; tx_queue_depth: number; hwFilter: HwFilter | null; debug: boolean | null };
  system: { pid_def_path: string; dtc_desc_path: string | null; dashboards_path: string | null; power: PowerSettings | null; auto_poll: boolean | null };
}

export interface PowerSettings {
  sleep_enabled: boolean;
  stay_awake_voltage_mv: number;
  low_battery_voltage_mv: number;
  inactivity_timeout_s: number;
  sleep_interval_s: number;
  low_battery_sleep_interval_s: number;
  button_wake: boolean;
  can_wake: boolean;
}

const isObject = (v: unknown): v is Record<string, unknown> => typeof v === "object" && v !== null && !Array.isArray(v);
const str = (v: unknown): string | null => (typeof v === "string" ? v : null);
const num = (v: unknown): number | null => (typeof v === "number" && Number.isFinite(v) ? v : null);

/** Reads the GET /settings reply. Returns null when a field the screen uses is missing or the wrong type. */
export function parseSettingsDoc(raw: unknown): SettingsDoc | null {
  if (!isObject(raw) || !isObject(raw.wifi) || !isObject(raw.can) || !isObject(raw.system)) return null;
  const w = raw.wifi;
  const c = raw.can;
  const s = raw.system;
  const doc = {
    wifi: { ssid: str(w.ssid), channel: num(w.channel), mode: num(w.mode), sta_ssid: str(w.sta_ssid) },
    can: { bitrate: num(c.bitrate), rx_queue_size: num(c.rx_queue_size), tx_queue_depth: num(c.tx_queue_depth) },
    system: { pid_def_path: str(s.pid_def_path) },
  };
  const { ssid, channel, mode, sta_ssid } = doc.wifi;
  const { bitrate, rx_queue_size, tx_queue_depth } = doc.can;
  const { pid_def_path } = doc.system;
  if (ssid === null || channel === null || mode === null || sta_ssid === null) return null;
  if (bitrate === null || rx_queue_size === null || tx_queue_depth === null) return null;
  if (pid_def_path === null) return null;
  return {
    wifi: { ssid, channel, mode, sta_ssid, ...(num(w.auth_mode) !== null && { auth_mode: num(w.auth_mode)! }) },
    can: { bitrate, rx_queue_size, tx_queue_depth, hwFilter: parseHwFilter(c), debug: typeof c.debug === "boolean" ? c.debug : null },
    system: { pid_def_path, dtc_desc_path: str(s.dtc_desc_path), dashboards_path: str(s.dashboards_path), power: parsePower(s), auto_poll: typeof s.auto_poll === "boolean" ? s.auto_poll : null },
  };
}

/** Null when the firmware does not report the power fields: the sleep rows are then not shown. */
function parsePower(s: Record<string, unknown>): PowerSettings | null {
  const awake = num(s.stay_awake_voltage_mv);
  const low = num(s.low_battery_voltage_mv);
  if (typeof s.sleep_enabled !== "boolean" || awake === null || low === null) return null;
  // The four wake and trigger fields are newer than the voltage ones: older firmware falls back to its fixed values.
  return {
    sleep_enabled: s.sleep_enabled,
    stay_awake_voltage_mv: awake,
    low_battery_voltage_mv: low,
    inactivity_timeout_s: num(s.inactivity_timeout_s) ?? 60,
    sleep_interval_s: num(s.sleep_interval_s) ?? 10,
    low_battery_sleep_interval_s: num(s.low_battery_sleep_interval_s) ?? 60,
    button_wake: typeof s.button_wake === "boolean" ? s.button_wake : true,
    can_wake: typeof s.can_wake === "boolean" ? s.can_wake : false,
  };
}

/** Null when the filter keys are missing or the wrong type: the row is then not shown. */
function parseHwFilter(c: Record<string, unknown>): HwFilter | null {
  const m = c.mfilter_cfg;
  if (typeof c.filter !== "boolean" || !isObject(m) || typeof m.is_ext !== "boolean") return null;
  const id = num(m.id);
  const mask = num(m.mask);
  if (id === null || mask === null) return null;
  return { on: c.filter, id, mask, is_ext: m.is_ext };
}

export interface HwFilterDraft {
  on: boolean;
  /** Hex text, as the CAN Bus page shows ids. */
  id: string;
  mask: string;
  ext: boolean;
}

export function hwFilterDraft(f: HwFilter): HwFilterDraft {
  const digits = f.is_ext ? 8 : 3;
  const hex = (v: number) => v.toString(16).toUpperCase().padStart(digits, "0");
  return { on: f.on, id: hex(f.id), mask: hex(f.mask), ext: f.is_ext };
}

/**
 * What an id and mask accept, as a bit pattern (cleared mask bits show as x, grouped by 4 from the right) and a count.
 * Null while either hex value is empty, malformed or wider than 11 bits (29 when extended).
 */
export function hwFilterPreview(id: string, mask: string, ext: boolean): { pattern: string; count: number } | null {
  const bits = ext ? 29 : 11;
  const max = ext ? 0x1fffffff : 0x7ff;
  const i = parseHex(id, max);
  const m = parseHex(mask, max);
  if (i === null || m === null) return null;
  let pattern = "";
  let free = 0;
  for (let b = bits - 1; b >= 0; b--) {
    const care = ((m >>> b) & 1) === 1;
    if (!care) free++;
    pattern += care ? String((i >>> b) & 1) : "x";
    if (b > 0 && b % 4 === 0) pattern += " ";
  }
  return { pattern, count: 2 ** free };
}

/** Changed filter fields only. The mask config goes as one object. Ids are hex, 11 bits (29 when extended). */
export function buildHwFilterPatch(saved: HwFilter, d: HwFilterDraft): Built {
  const patch: Patch = {};
  const errors: Record<string, string> = {};
  if (d.on !== saved.on) patch.filter = d.on;
  const max = d.ext ? 0x1fffffff : 0x7ff;
  const id = parseHex(d.id, max);
  const mask = parseHex(d.mask, max);
  if (id === null || mask === null) {
    errors.mfilter_cfg = `ID and mask: hex up to ${d.ext ? "8" : "3"} digits`;
  } else if (id !== saved.id || mask !== saved.mask || d.ext !== saved.is_ext) {
    patch.mfilter_cfg = { id, mask, is_ext: d.ext };
  }
  return { patch, errors };
}

export interface WifiDraft {
  ssid: string;
  password: string;
  channel: number;
  join: boolean;
  staSsid: string;
  staPassword: string;
}

export function wifiDraft(s: SettingsDoc["wifi"]): WifiDraft {
  return { ssid: s.ssid, password: "", channel: s.channel, join: s.mode === 1 || s.mode === 3, staSsid: s.sta_ssid, staPassword: "" };
}

export type MFilterPatch = { id: number; mask: number; is_ext: boolean };
export type Patch = Record<string, string | number | boolean | MFilterPatch>;
export interface Built {
  patch: Patch;
  errors: Record<string, string>;
}

/** Changed wifi fields only, plus per-field errors. Mode is 1 STA, 2 AP, 3 AP+STA; "join" keeps STA on. */
export function buildWifiPatch(saved: SettingsDoc["wifi"], d: WifiDraft): Built {
  const patch: Patch = {};
  const errors: Record<string, string> = {};
  const ssidErr = d.ssid === saved.ssid ? null : checkSsid(d.ssid);
  if (ssidErr) errors.ssid = ssidErr;
  else if (d.ssid !== saved.ssid) patch.ssid = d.ssid;
  const pwErr = checkPassword(d.password);
  if (pwErr) errors.password = pwErr;
  else if (d.password !== "") {
    patch.password = d.password;
    // The firmware refuses a password on an open hotspot.
    if (saved.auth_mode === 0) patch.auth_mode = 3;
  }
  if (d.channel !== saved.channel) {
    if (CHANNELS.includes(d.channel)) patch.channel = d.channel;
    else errors.channel = "Pick 1 to 13.";
  }
  const joined = saved.mode === 1 || saved.mode === 3;
  if (d.join !== joined) patch.mode = d.join ? 3 : 2;
  const staErr = checkStaSsid(d.staSsid);
  if (staErr) errors.staSsid = staErr;
  else if (d.staSsid !== saved.sta_ssid) patch.sta_ssid = d.staSsid;
  const staPwErr = checkPassword(d.staPassword);
  if (staPwErr) errors.staPassword = staPwErr;
  else if (d.staPassword !== "") patch.sta_password = d.staPassword;
  return { patch, errors };
}

/** Queue fields are text inputs in the draft; saved values are numbers. */
export function buildCanPatch(saved: SettingsDoc["can"], d: { bitrate: number; rx: string; tx: string }): Built {
  const patch: Patch = {};
  const errors: Record<string, string> = {};
  if (d.bitrate !== saved.bitrate) {
    if ((BITRATES as readonly number[]).includes(d.bitrate)) patch.bitrate = d.bitrate;
    else errors.bitrate = "Pick a listed rate.";
  }
  const rx = parseIntField(d.rx, 1, 256);
  if (rx === null) errors.rx_queue_size = "Whole number from 1 to 256.";
  else if (rx !== saved.rx_queue_size) patch.rx_queue_size = rx;
  const tx = parseIntField(d.tx, 1, 64);
  if (tx === null) errors.tx_queue_depth = "Whole number from 1 to 64.";
  else if (tx !== saved.tx_queue_depth) patch.tx_queue_depth = tx;
  return { patch, errors };
}

export function buildPidPathPatch(saved: SettingsDoc["system"], path: string): Built {
  const error = checkPidPath(path);
  if (error) return { patch: {}, errors: { pid_def_path: error } };
  return { patch: path === saved.pid_def_path ? {} : { pid_def_path: path }, errors: {} };
}

export interface SleepDraft {
  enabled: boolean;
  /** Volts as typed, e.g. "13.2". */
  awake: string;
  low: string;
  /** Seconds as typed. */
  inactivity: string;
  interval: string;
  lowInterval: string;
  buttonWake: boolean;
  canWake: boolean;
}

export const voltsText = (mv: number) => (mv / 1000).toFixed(1);

export function sleepDraft(p: PowerSettings): SleepDraft {
  return { enabled: p.sleep_enabled, awake: voltsText(p.stay_awake_voltage_mv), low: voltsText(p.low_battery_voltage_mv),
    inactivity: String(p.inactivity_timeout_s),
    interval: String(p.sleep_interval_s),
    lowInterval: String(p.low_battery_sleep_interval_s),
    buttonWake: p.button_wake,
    canWake: p.can_wake,
  };
}

/** Volts text to whole mV, 9.0 to 16.0 V. Null when malformed or out of range. */
export function parseVolts(text: string): number | null {
  const t = text.trim().replace(",", ".");
  if (!/^\d{1,2}(\.\d{1,3})?$/.test(t)) return null;
  const mv = Math.round(Number(t) * 1000);
  return mv >= 9000 && mv <= 16000 ? mv : null;
}

/** Whole seconds in [min, max], or null. */
export function parseSeconds(text: string, min: number, max: number): number | null {
  const t = text.trim();
  if (!/^\d{1,4}$/.test(t)) return null;
  const n = Number(t);
  return n >= min && n <= max ? n : null;
}

export const INACTIVITY_RANGE = [10, 3600] as const;
export const INTERVAL_RANGE = [5, 3600] as const;
export const VOLT_MIN = 9;
export const VOLT_MAX = 16;

/** Changed power fields only. The low threshold must stay below the stay-awake one (the firmware checks the pair). */
export function buildSleepPatch(saved: PowerSettings, d: SleepDraft): Built {
  const patch: Patch = {};
  const errors: Record<string, string> = {};
  if (d.enabled !== saved.sleep_enabled) patch.sleep_enabled = d.enabled;
  const awake = parseVolts(d.awake);
  const low = parseVolts(d.low);
  if (awake === null) errors.stay_awake_voltage_mv = "Volts from 9.0 to 16.0.";
  if (low === null) errors.low_battery_voltage_mv = "Volts from 9.0 to 16.0.";
  if (awake !== null && low !== null && low >= awake) errors.low_battery_voltage_mv = "Must be below the stay-awake voltage.";
  if (awake !== null && awake !== saved.stay_awake_voltage_mv) patch.stay_awake_voltage_mv = awake;
  if (low !== null && low !== saved.low_battery_voltage_mv) patch.low_battery_voltage_mv = low;
  const seconds: [string, string, readonly [number, number], keyof PowerSettings, string][] = [
    [d.inactivity, "inactivity_timeout_s", INACTIVITY_RANGE, "inactivity_timeout_s", "Seconds from 10 to 3600."],
    [d.interval, "sleep_interval_s", INTERVAL_RANGE, "sleep_interval_s", "Seconds from 5 to 3600."],
    [d.lowInterval, "low_battery_sleep_interval_s", INTERVAL_RANGE, "low_battery_sleep_interval_s", "Seconds from 5 to 3600."],
  ];
  for (const [text, key, [min, max], field, message] of seconds) {
    const v = parseSeconds(text, min, max);
    if (v === null) errors[key] = message;
    else if (v !== saved[field]) patch[key] = v;
  }
  if (d.buttonWake !== saved.button_wake) patch.button_wake = d.buttonWake;
  if (d.canWake !== saved.can_wake) patch.can_wake = d.canWake;
  return { patch, errors };
}

/** `GET /system` state number (supervisor, docs/power.md) as a short phrase. */
export function supervisorStateText(state: number): string {
  return ["Not started", "Starting", "Waiting for the CAN bus", "Running", "Shutting down for sleep", "Sleeping", "Error"][state] ?? "Unknown";
}

/** "12.6 V", or "-" when the device has no reading. */
export const batteryText = (v: number | null | undefined) => (typeof v === "number" && Number.isFinite(v) ? `${v.toFixed(1)} V` : "-");

/** "3 h 12 min", "42 min", "17 s". */
export function formatUptime(seconds: number): string {
  const s = Math.max(0, Math.floor(seconds));
  const h = Math.floor(s / 3600);
  const m = Math.floor((s % 3600) / 60);
  if (h > 0) return `${h} h ${m} min`;
  if (m > 0) return `${m} min`;
  return `${s} s`;
}

/** Internal RAM in bytes: free now and the low-water mark since boot. "-" when the free figure is unknown. */
export function formatInternalRam(free: number, low: number): string {
  if (!(free > 0)) return "-";
  const kb = (bytes: number) => `${Math.round(bytes / 1024)} KB`;
  return low > 0 ? `${kb(free)} free · low ${kb(low)}` : `${kb(free)} free`;
}

export interface ScanNetwork {
  ssid: string;
  rssi: number;
  open: boolean;
}

export interface ScanReply {
  state: "idle" | "scanning" | "complete";
  networks: ScanNetwork[];
}

/** Reads GET /wifi/scan. Unknown states and malformed entries are dropped; at most 20 networks. */
export function parseScanReply(raw: unknown): ScanReply | null {
  if (!isObject(raw)) return null;
  const state = raw.state;
  if (state !== "idle" && state !== "scanning" && state !== "complete") return null;
  const list = Array.isArray(raw.networks) ? raw.networks : [];
  const networks: ScanNetwork[] = [];
  for (const entry of list.slice(0, 20)) {
    if (!isObject(entry)) continue;
    const ssid = str(entry.ssid);
    const rssi = num(entry.rssi);
    if (ssid === null || ssid === "" || rssi === null) continue;
    networks.push({ ssid, rssi, open: entry.auth_mode === 0 });
  }
  return { state, networks };
}

/** Joining a locked network needs a WPA password of 8 to 63 bytes (a blank one is not a join). */
export function checkJoinPassword(password: string): string | null {
  const n = byteLength(password);
  return n >= 8 && n <= 63 ? null : "Use 8 to 63 bytes.";
}

/** GET /sd_card/info (docs/api.md): capacity in MB, used_space_mb in MB, is_present is card detect, is_mounted the FAT mount. */
export interface SdInfoWire {
  capacity: number;
  used_space_mb: number;
  is_present: boolean;
  is_mounted: boolean;
  unavailable: boolean;
}

export function parseSdInfo(raw: unknown): SdInfoWire | null {
  if (!isObject(raw)) return null;
  const capacity = num(raw.capacity);
  const used = num(raw.used_space_mb);
  if (capacity === null || used === null || capacity < 0 || used < 0) return null;
  if (typeof raw.is_present !== "boolean" || typeof raw.is_mounted !== "boolean") return null;
  return { capacity, used_space_mb: used, is_present: raw.is_present, is_mounted: raw.is_mounted, unavailable: raw.unavailable === true };
}

export type SdView =
  | { kind: "no-card" }
  | { kind: "unavailable" }
  | { kind: "not-mounted" }
  | { kind: "ok"; usedGb: string; totalGb: string; percent: number };

const MB_PER_GB = 1024;

/** Card detect first (no card), then the mount (card present but unusable), then the meter. */
export function sdView(info: SdInfoWire): SdView {
  if (!info.is_present) return { kind: "no-card" };
  if (info.unavailable) return { kind: "unavailable" };
  if (!info.is_mounted || info.capacity <= 0) return { kind: "not-mounted" };
  const percent = Math.min(100, Math.round((info.used_space_mb / info.capacity) * 100));
  return {
    kind: "ok",
    usedGb: (info.used_space_mb / MB_PER_GB).toFixed(1),
    totalGb: (info.capacity / MB_PER_GB).toFixed(1),
    percent,
  };
}

/** The API drops scan results after 30 s; the client keeps its copy and marks it old after the same time. */
export const SCAN_STALE_MS = 30_000;

export function scanAge(scannedAt: number, now: number): { seconds: number; stale: boolean } {
  const ms = Math.max(0, now - scannedAt);
  return { seconds: Math.floor(ms / 1000), stale: ms > SCAN_STALE_MS };
}

const THEME_LABEL = { system: "System", light: "Light", dark: "Dark" } as const;

/** Why the settings document is not shown yet. */
export function settingsReading(canUse: boolean, reachable: boolean): string {
  if (!canUse) return "Log in to change";
  return reachable ? "Reading settings" : "Not connected";
}

export interface SummaryInput {
  theme: keyof typeof THEME_LABEL;
  accentLabel: string;
  doc: SettingsDoc | null;
  /** Shown when `doc` is missing: the `settingsReading` text. */
  reading: string;
  autoPoll: boolean | null | undefined;
  loggedIn: boolean;
  appVersion: string | null | undefined;
}

/** One-line state of a settings group, for the phone list and the wide header. */
export function groupSummary(id: GroupId, s: SummaryInput): string {
  const { doc, reading } = s;
  switch (id) {
    case "look":
      return `${THEME_LABEL[s.theme]}, ${s.accentLabel}`;
    case "wifi":
      return doc ? `Hotspot ${doc.wifi.ssid}` : reading;
    case "modem":
      return "Needs the HW v2 board";
    case "can":
      return doc ? `${bitrateLabel(doc.can.bitrate)} bus` : reading;
    case "sleep":
      return doc?.system.power ? (doc.system.power.sleep_enabled ? "Sleeps when idle" : "Stays awake") : reading;
    case "recorder":
      return s.autoPoll ? "Auto poll on" : "Auto poll off";
    case "storage":
      return "Card and DTC file";
    case "access":
      return s.loggedIn ? "Logged in" : "Log in to change";
    case "device":
      return s.appVersion ? `Firmware ${s.appVersion}` : "Firmware";
  }
}

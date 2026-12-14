import { describe, expect, test } from "bun:test";
import { createDashboardController } from "./dashboardController";
import { createDashboardPersistence } from "./dashboardPersistence";
import { needsOnboarding, onboardingWifiDraft, onboardingWifiPatch, saveDashboardChoice } from "./onboarding";

describe("needsOnboarding", () => {
  test("opens only for a device without a PIN", () => {
    expect((["unclaimed", "pending"] as const).map(needsOnboarding)).toEqual([true, true]);
    expect((["unknown", "claimed", "unavailable"] as const).map(needsOnboarding)).toEqual([false, false, false]);
  });
});

// The firmware default: STA mode with no network, which runs as an open hotspot.
const factory = { ssid: "Can Sniffer", channel: 6, mode: 1, sta_ssid: "", auth_mode: 0 };

describe("onboarding wifi", () => {
  test("a factory device starts on the hotspot and an untouched step changes nothing", () => {
    expect(onboardingWifiDraft(factory, {}).join).toBe(false);
    expect(onboardingWifiPatch(factory, {}, false)).toEqual({ patch: {}, errors: {} });
  });
  test("a hotspot password turns on WPA2", () => {
    expect(onboardingWifiPatch(factory, { password: "longenough" }, false).patch).toEqual({ password: "longenough", auth_mode: 3 });
  });
  test("joining keeps the hotspot on and ignores hotspot edits", () => {
    const out = onboardingWifiPatch(factory, { join: true, staSsid: "Home", staPassword: "secret123", password: "longenough" }, false);
    expect(out).toEqual({ patch: { mode: 3, sta_ssid: "Home", sta_password: "secret123" }, errors: {} });
  });
  test("joining an open network accepts it without a password", () => {
    const out = onboardingWifiPatch(factory, { join: true, staSsid: "Cafe" }, true);
    expect(out).toEqual({ patch: { mode: 3, sta_ssid: "Cafe", sta_auth_mode: 0 }, errors: {} });
  });
  test("joining needs a network, and a locked one needs its password", () => {
    expect(onboardingWifiPatch(factory, { join: true }, false).errors.staSsid).toBeDefined();
    expect(onboardingWifiPatch(factory, { join: true, staSsid: "Home" }, false).errors.staPassword).toBeDefined();
  });
  test("an already joined device left alone keeps its mode", () => {
    const saved = { ...factory, sta_ssid: "Home" };
    expect(onboardingWifiPatch(saved, {}, false)).toEqual({ patch: {}, errors: {} });
  });
});

function dashboards(stored: boolean) {
  const files = new Map<string, string>();
  const local = new Map<string, string>();
  let t = 100;
  const persistence = createDashboardPersistence({
    storage: { getItem: (k) => local.get(k) ?? null, setItem: (k, v) => void local.set(k, v) },
    api: {
      get: async () => (files.has("device") ? new Response(files.get("device")) : new Response("", { status: 404 })),
      put: async (json) => { if (stored) return new Response("", { status: 500 }); files.set("device", json); return new Response("{}"); },
      readLegacy: async () => new Response("", { status: 404 }),
    },
    now: () => t,
  });
  const c = createDashboardController({ persistence, isLoggedIn: () => true, now: () => ++t, onChange: () => {} });
  return { ...c, get view() { return c.view(); }, files };
}

describe("onboarding dashboard", () => {
  test("keep writes nothing", async () => {
    const store = dashboards(false);
    expect(await saveDashboardChoice(store, "keep")).toBeNull();
    expect(store.files.size).toBe(0);
  });
  test("on a fresh device the template becomes the only dashboard", async () => {
    const store = dashboards(false);
    expect(await saveDashboardChoice(store, "chart")).toBeNull();
    expect(store.view.dashboards.map((d) => d.name)).toEqual(["Chart view"]);
    expect(store.view.fresh).toBe(false);
  });
  test("empty on a fresh device has no sections", async () => {
    const store = dashboards(false);
    await saveDashboardChoice(store, "empty");
    expect(store.view.dashboards.length).toBe(1);
    expect(store.view.active.sections).toEqual([]);
  });
  test("an existing dashboard is never replaced: the template is added beside it", async () => {
    const store = dashboards(false);
    await saveDashboardChoice(store, "chart");
    const before = store.view.dashboards[0];
    await saveDashboardChoice(store, "minimal");
    expect(store.view.dashboards.map((d) => d.name)).toEqual(["Chart view", "Minimal"]);
    expect(store.view.dashboards[0]).toEqual(before);
    expect(store.view.active.name).toBe("Minimal");
  });
  test("a failed device write is reported", async () => {
    expect(await saveDashboardChoice(dashboards(true), "chart")).toBeString();
  });
});

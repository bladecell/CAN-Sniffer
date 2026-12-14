// First-run setup logic, without Svelte. The screens are in components/onboarding.
import type { AuthState } from "./auth";
import { buildWifiPatch, wifiDraft, type Built, type SettingsDoc, type WifiDraft } from "./settingsModel";
import { TEMPLATES, templateById, type TemplateId } from "./dashboardTemplates";
import type { createDashboardController } from "./dashboardController";

export const ONBOARDING_STEPS = [
  { id: "pin", label: "PIN" },
  { id: "wifi", label: "Wi-Fi" },
  { id: "car", label: "Car" },
  { id: "dashboard", label: "Dashboard" },
] as const;

export type DashboardChoice = "keep" | "empty" | TemplateId;
type Controller = ReturnType<typeof createDashboardController>;
type Store = Omit<Controller, "view"> & { readonly view: ReturnType<Controller["view"]> };

/** A device without a PIN is a new one. */
export const needsOnboarding = (state: AuthState): boolean => state === "unclaimed" || state === "pending";

/** The factory default is station mode with no network, which the device runs as a hotspot: show it as one. */
export function onboardingWifiDraft(saved: SettingsDoc["wifi"], edits: Partial<WifiDraft>): WifiDraft {
  const base = wifiDraft(saved);
  return { ...base, join: base.join && saved.sta_ssid !== "", ...edits };
}

/** Only what the chosen mode needs. An untouched step saves nothing, so it forces no restart. */
export function onboardingWifiPatch(saved: SettingsDoc["wifi"], edits: Partial<WifiDraft>, staOpen: boolean): Built {
  const draft = onboardingWifiDraft(saved, edits);
  // The fields of the other mode stay as saved.
  const other = draft.join ? { ssid: saved.ssid, password: "" } : { staSsid: saved.sta_ssid, staPassword: "" };
  const { patch, errors } = buildWifiPatch(saved, { ...draft, ...other });
  delete patch.mode;
  const newNetwork = draft.join && draft.staSsid !== saved.sta_ssid;
  if (edits.join === false && saved.mode !== 2) patch.mode = 2;
  // AP+STA keeps the hotspot on. A device already set to station only keeps that choice.
  if (draft.join && (saved.mode === 2 || (saved.sta_ssid === "" && edits.join))) patch.mode = 3;
  if (newNetwork && staOpen) patch.sta_auth_mode = 0;
  if (draft.join && draft.staSsid === "") errors.staSsid = "Pick a network.";
  else if (newNetwork && !staOpen && draft.staPassword === "") errors.staPassword = "Enter the password.";
  return { patch, errors };
}

/**
 * Saves the picked layout. A dashboard that already exists is never replaced: the template is added beside it.
 * Returns null, or why the device does not have it (the browser copy is kept and synced later).
 */
export async function saveDashboardChoice(store: Store, choice: DashboardChoice): Promise<string | null> {
  if (choice === "keep") return null;
  const template = choice === "empty" ? undefined : templateById(choice);
  store.startEdit();
  const { fresh, active } = store.view;
  const error = fresh
    ? (store.resetToTemplate(template ?? { ...TEMPLATES[0], sections: [] }) ?? (template ? store.renameDashboard(active.id, template.name) : null))
    : store.addDashboard(template?.name ?? "Dashboard", template);
  if (error) {
    store.cancel();
    return error;
  }
  await store.done();
  return store.view.save.sd === "saved" ? null : (store.view.save.message ?? "The layout is saved in this browser only.");
}

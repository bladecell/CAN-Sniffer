import { untrack } from "svelte";
import { auth } from "./auth.svelte";
import { createDashboardController } from "./dashboardController";
import { createDashboardPersistence } from "./dashboardPersistence";
import { firmwareApi } from "./firmwareApi.svelte";

// Reactive wrapper around the dashboard controller.
const persistence = createDashboardPersistence({
  storage: { getItem: (k) => localStorage.getItem(k), setItem: (k, v) => localStorage.setItem(k, v) },
  api: {
    get: () => firmwareApi.dashboards(),
    put: (json) => firmwareApi.putDashboards(json),
    readLegacy: (path) => firmwareApi.downloadSdFile(path),
  },
  now: () => Date.now(),
});

let version = $state(0);
const controller = createDashboardController({
  persistence,
  isLoggedIn: () => auth.canUseGated,
  now: () => Date.now(),
  onChange: () => {
    // Untracked: a change fired from inside an effect (sync after login) must not make that effect depend on `version`.
    untrack(() => {
      version += 1;
    });
  },
});

// GET /dashboards is open: read the device copy at once. `sync()` runs again after login to write and migrate.
void controller.sync();

/** Read `view` inside an effect or template; it re-runs on every change. Call `sync()` once the user is logged in, or when the dashboards file changes. */
export const dashboardDocStore = {
  ...controller,
  get view() {
    void version;
    return controller.view();
  },
};

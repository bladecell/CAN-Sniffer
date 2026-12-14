import type { AuthState } from "./auth";
import { needsOnboarding } from "./onboarding";

// Whether the setup flow is up. It opens by itself once per page load, for a device without a PIN.
let open = $state(false);
let again = $state(false);
let seen = false;

export const onboarding = {
  get open() {
    return open;
  },
  /** Started from Settings: leaving it is closing, not skipping. */
  get again() {
    return again;
  },
  auto(state: AuthState) {
    if (seen || !needsOnboarding(state)) return;
    seen = true;
    open = true;
  },
  start() {
    again = true;
    open = true;
  },
  close() {
    open = false;
  },
};

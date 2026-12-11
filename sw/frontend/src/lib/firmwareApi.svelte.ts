import { auth } from "./auth.svelte";
import { timedFetch } from "./fetchTimeout";
import { createFirmwareApi } from "./firmwareApi";
import { xhrUpload } from "./xhrUpload";

export const firmwareApi = createFirmwareApi({
  fetch: (url, init) => timedFetch(fetch, url, init),
  gatedFetch: (url, init) => auth.gatedFetch(url, init),
  upload: async (url, body, onProgress) => {
    if (!(await auth.ensureLogin())) throw new Error("Log in to update.");
    return xhrUpload(url, body, { authorization: auth.authHeader(), onProgress });
  },
});

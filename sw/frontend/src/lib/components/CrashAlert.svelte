<script lang="ts">
  import { alertStore } from "$lib/alertStore.svelte";
  import { markDumpSeen, seenDumpId } from "$lib/crashReport";
  import { openSettings } from "$lib/settingsNav.svelte";
  import { vehicleStore } from "$lib/vehicleStore.svelte";

  // CRASH-REP3: a toast that stays until closed. It comes back on the next visit until the report is opened (View), saved or
  // erased; closing it hides it for this visit only. View opens Settings > Device, where the report is managed.
  const storage = typeof localStorage === "undefined" ? undefined : localStorage;
  let shown: string | null = null;

  $effect(() => {
    const crash = vehicleStore.system.crash;
    if (!crash?.present || !crash.id || crash.id === shown || crash.id === seenDumpId(storage)) return;
    shown = crash.id;
    const id = crash.id;
    const alert = alertStore.add("The device restarted after a crash.", "warning", Infinity, {
      label: "View",
      run: () => {
        alertStore.remove(alert);
        markDumpSeen(storage, id);
        openSettings("device", "crash-report");
      },
    });
  });
</script>

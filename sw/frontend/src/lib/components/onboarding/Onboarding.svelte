<script lang="ts">
  import { parseJsonResponse } from "$lib/api";
  import { alertStore } from "$lib/alertStore.svelte";
  import { dashboardDocStore } from "$lib/dashboardDocStore.svelte";
  import { TEMPLATES } from "$lib/dashboardTemplates";
  import { firmwareApi } from "$lib/firmwareApi.svelte";
  import { ONBOARDING_STEPS, onboardingWifiDraft, onboardingWifiPatch, saveDashboardChoice, type DashboardChoice } from "$lib/onboarding";
  import { onboarding } from "$lib/onboardingState.svelte";
  import { settingsStore } from "$lib/settingsStore.svelte";
  import type { WifiDraft } from "$lib/settingsModel";
  import TemplatePicker from "$lib/components/dashboard/TemplatePicker.svelte";
  import PinStep from "./PinStep.svelte";
  import WifiStep from "./WifiStep.svelte";
  import CarStep from "./CarStep.svelte";
  import "./onboarding.css";

  let { onClose }: { onClose: (toDashboard: boolean) => void } = $props();

  // 0 is the welcome page, 1 to 4 are ONBOARDING_STEPS, 5 is the summary.
  const SUMMARY = ONBOARDING_STEPS.length + 1;
  let step = $state(0);
  const current = $derived(ONBOARDING_STEPS[step - 1]?.id);
  let skipped = $state({ wifi: false, dashboard: false });
  let wifiEdits = $state<Partial<WifiDraft>>({});
  let staOpen = $state(false);
  let picked = $state<DashboardChoice | null>(null);
  let busy = $state(false);
  /** Set once the reboot is accepted: what to do to get back. */
  let restarting = $state("");

  const next = () => step++;
  const back = () => step--;

  const dash = $derived(dashboardDocStore.view);
  const choice = $derived(picked ?? (dash.fresh ? TEMPLATES[0].id : "keep"));
  const extra = $derived(
    dash.fresh
      ? [{ id: "empty" as const, name: "Empty", summary: "Add your own cards." }]
      : [{ id: "keep" as const, name: "Keep current", summary: "Change nothing." }],
  );
  // The device copy decides whether this is the first dashboard, so it is read before the choice is made.
  $effect(() => {
    if (current === "dashboard") void dashboardDocStore.syncIfStale();
  });

  const wifi = $derived(settingsStore.doc?.wifi);
  const patch = $derived(!skipped.wifi && wifi ? onboardingWifiPatch(wifi, wifiEdits, staOpen).patch : {});
  const restart = $derived(Object.keys(patch).length > 0);
  const draft = $derived(wifi && onboardingWifiDraft(wifi, wifiEdits));
  const wifiName = $derived(!draft || skipped.wifi ? "Unchanged" : draft.join ? draft.staSsid : draft.ssid);
  const dashName = $derived(skipped.dashboard ? "Unchanged" : (TEMPLATES.find((t) => t.id === choice)?.name ?? extra[0].name));

  /** Read before saving: the save re-reads the settings and would change what the patch was built from. */
  function wayBack(): string {
    const { join, ssid, staSsid } = draft!;
    if (!join) return `Reconnect to ${ssid}, then reload.`;
    if ((patch.mode ?? wifi!.mode) === 1) return `Connect to ${staSsid}, then open the device's new address.`;
    return `The ${ssid} hotspot stays on. Reconnect to it, then reload.`;
  }

  async function finish() {
    busy = true;
    if (!skipped.dashboard) {
      const problem = await saveDashboardChoice(dashboardDocStore, choice);
      if (problem) alertStore.add(problem, "warning");
      // A second press must not add the dashboard again.
      skipped.dashboard = true;
    }
    if (!restart) return onClose(true);
    const hint = wayBack();
    if (!(await settingsStore.save("wifi", patch))) {
      busy = false;
      return;
    }
    try {
      await parseJsonResponse<unknown>(await firmwareApi.reboot());
      restarting = hint;
    } catch {
      alertStore.add("Saved. Restart the device to apply.", "warning");
      onClose(true);
    }
  }
</script>

<main class="ob">
  <div class="ob-top">
    <span>CAN Sniffer</span>
    {#if !restarting}
      <button type="button" class="btn" disabled={busy} onclick={() => onClose(false)}>{onboarding.again ? "Close" : "Skip setup"}</button>
    {/if}
  </div>

  {#if step > 0}
    <ol class="ob-steps" aria-label="Setup steps">
      {#each ONBOARDING_STEPS as s, i (s.id)}
        <li class={{ done: step > i + 1 }} aria-current={step === i + 1 ? "step" : undefined}>{s.label}</li>
      {/each}
    </ol>
  {/if}

  <section class="card ob-card">
    {#if step === 0}
      <h1 tabindex="-1" {@attach (el) => el.focus()}>Set up your device</h1>
      <ul class="ob-facts">
        {#each ONBOARDING_STEPS as s (s.id)}<li>{s.label}</li>{/each}
      </ul>
      <div class="ob-actions"><button type="button" class="btn pri" onclick={next}>Start setup</button></div>
    {:else if current === "pin"}
      <PinStep onNext={next} onBack={back} />
    {:else if current === "wifi"}
      <WifiStep bind:edits={wifiEdits} bind:staOpen onNext={() => { skipped.wifi = false; next(); }} onSkip={() => { skipped.wifi = true; next(); }} onBack={back} />
    {:else if current === "car"}
      <CarStep onNext={next} onBack={back} />
    {:else if current === "dashboard"}
      <h1 tabindex="-1" {@attach (el) => el.focus()}>Dashboard</h1>
      {#if dash.loading}
        <p role="status">Reading the dashboard…</p>
      {:else}
        <TemplatePicker value={choice} {extra} defaultTag={dash.fresh} onChange={(id) => (picked = id)} />
      {/if}
      <div class="ob-actions">
        <button type="button" class="btn ob-lead" onclick={back}>Back</button>
        <button type="button" class="btn" onclick={() => { skipped.dashboard = true; next(); }}>Skip</button>
        <button type="button" class="btn pri" disabled={dash.loading} onclick={() => { skipped.dashboard = false; next(); }}>Continue</button>
      </div>
    {:else if step === SUMMARY && restarting}
      <h1 tabindex="-1" {@attach (el) => el.focus()}>Restarting</h1>
      <p role="status">{restarting}</p>
      <div class="ob-actions"><button type="button" class="btn pri" onclick={() => location.reload()}>Reload</button></div>
    {:else}
      <h1 tabindex="-1" {@attach (el) => el.focus()}>Ready</h1>
      <dl class="ob-facts">
        <div><dt>PIN</dt><dd>Set</dd></div>
        <div><dt>Wi-Fi</dt><dd>{wifiName}</dd></div>
        <div><dt>Dashboard</dt><dd>{dashName}</dd></div>
      </dl>
      <div class="ob-actions">
        <button type="button" class="btn ob-lead" disabled={busy} onclick={back}>Back</button>
        <button type="button" class="btn pri" disabled={busy} onclick={finish}>{restart ? "Save and restart" : "Open dashboard"}</button>
      </div>
    {/if}
  </section>
</main>

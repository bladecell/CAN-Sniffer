<script lang="ts">
  import { untrack } from "svelte";
  import { auth } from "$lib/auth.svelte";
  import Icon from "$lib/Icon.svelte";
  import ListRow from "$lib/components/list/ListRow.svelte";
  import { settingsStore } from "$lib/settingsStore.svelte";
  import { wifiScanStore } from "$lib/wifiScanStore.svelte";
  import { onboardingWifiDraft, onboardingWifiPatch } from "$lib/onboarding";
  import type { ScanNetwork, WifiDraft } from "$lib/settingsModel";

  interface Props {
    edits: Partial<WifiDraft>;
    staOpen: boolean;
    onNext: () => void;
    onSkip: () => void;
    onBack: () => void;
  }
  let { edits = $bindable(), staOpen = $bindable(), onNext, onSkip, onBack }: Props = $props();

  $effect(() => {
    if (auth.canUseGated) untrack(() => void settingsStore.load());
  });
  const saved = $derived(settingsStore.doc?.wifi);
  const draft = $derived(saved ? onboardingWifiDraft(saved, edits) : null);
  const built = $derived(saved ? onboardingWifiPatch(saved, edits, staOpen) : null);
  const open = $derived(saved?.auth_mode === 0 && !draft?.password);

  let hidden = $state(false);

  function pick(n: ScanNetwork) {
    hidden = false;
    staOpen = n.open;
    edits.staSsid = n.ssid;
    edits.staPassword = "";
  }

  // A hidden network with no password is taken to be open.
  function typeHidden(name: string, password: string) {
    edits.staSsid = name;
    edits.staPassword = password;
    staOpen = password === "";
  }
</script>

<h1 tabindex="-1" {@attach (el) => el.focus()}>Wi-Fi</h1>

{#if draft && built}
  <div class="seg eq" role="group" aria-label="Wi-Fi mode">
    <button type="button" aria-pressed={!draft.join} onclick={() => (edits.join = false)}>Hotspot</button>
    <button type="button" aria-pressed={draft.join} onclick={() => (edits.join = true)}>Join my Wi-Fi</button>
  </div>

  {#if !draft.join}
    <label class="ob-label">Network name
      <input class="in" value={draft.ssid} aria-invalid={built.errors.ssid ? "true" : undefined} oninput={(e) => (edits.ssid = e.currentTarget.value)} />
    </label>
    {#if built.errors.ssid}<p class="ob-bad">{built.errors.ssid}</p>{/if}
    <label class="ob-label">Password
      <input class="in" type="password" autocomplete="new-password" placeholder={open ? "8 characters or more" : "Leave blank to keep"} value={draft.password} aria-invalid={built.errors.password ? "true" : undefined} oninput={(e) => (edits.password = e.currentTarget.value)} />
    </label>
    {#if built.errors.password}<p class="ob-bad">{built.errors.password}</p>{/if}
    {#if open}<span class="chip c-warn"><Icon name="triangle-exclamation" size={14} />Open network: anyone nearby can read the traffic</span>{/if}
  {:else}
    {#if wifiScanStore.error}<p class="ob-bad" role="alert">{wifiScanStore.error}</p>{/if}
    {#if wifiScanStore.networks.length > 0}
      <ul class="ob-nets" aria-label="Networks found">
        {#each wifiScanStore.networks as n (n.ssid)}
          <ListRow title={n.ssid} selected={!hidden && draft.staSsid === n.ssid} onpress={() => pick(n)}>
            {#snippet value()}
              <span class="ob-end">{n.rssi} dBm{#if !n.open}<Icon name="lock" size={14} />{/if}</span>
            {/snippet}
          </ListRow>
        {/each}
      </ul>
    {:else if wifiScanStore.scannedAt !== null && !wifiScanStore.scanning}
      <p role="status">No networks found.</p>
    {/if}
    <div class="ob-actions">
      <button type="button" class="btn" aria-pressed={hidden} onclick={() => { hidden = !hidden; typeHidden("", ""); }}>Hidden network</button>
      <button type="button" class="btn" disabled={wifiScanStore.scanning} onclick={() => wifiScanStore.scan()}>
        <Icon name="reload" size={16} />{wifiScanStore.scanning ? "Scanning" : "Scan"}
      </button>
    </div>
    {#if hidden}
      <label class="ob-label">Network name
        <input class="in" value={draft.staSsid} oninput={(e) => typeHidden(e.currentTarget.value, draft.staPassword)} />
      </label>
    {/if}
    {#if hidden || (draft.staSsid && !staOpen)}
      <label class="ob-label">Password
        <input class="in" type="password" autocomplete="off" value={draft.staPassword} oninput={(e) => (hidden ? typeHidden(draft.staSsid, e.currentTarget.value) : (edits.staPassword = e.currentTarget.value))} />
      </label>
      {#if draft.staPassword && built.errors.staPassword}<p class="ob-bad">{built.errors.staPassword}</p>{/if}
    {/if}
  {/if}
{:else if settingsStore.loadError}
  <p class="ob-bad" role="alert">{settingsStore.loadError}</p>
  <button type="button" class="btn" onclick={() => settingsStore.load()}>Try again</button>
{:else}
  <p role="status">Reading settings…</p>
{/if}

<div class="ob-actions">
  <button type="button" class="btn ob-lead" onclick={onBack}>Back</button>
  <button type="button" class="btn" onclick={onSkip}>Skip</button>
  <button type="button" class="btn pri" disabled={!built || Object.keys(built.errors).length > 0} onclick={onNext}>Continue</button>
</div>

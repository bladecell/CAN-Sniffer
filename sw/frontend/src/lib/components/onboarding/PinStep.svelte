<script lang="ts">
  import { auth } from "$lib/auth.svelte";
  import { errorText, isPin, type ClaimOutcome } from "$lib/auth";
  import Icon from "$lib/Icon.svelte";
  import PinField from "$lib/components/PinField.svelte";

  let { onNext, onBack }: { onNext: () => void; onBack: () => void } = $props();

  let pin = $state("");
  let repeat = $state("");
  let field = $state<"pin" | "repeat">("pin");
  let reveal = $state(false);
  const mismatch = $derived(repeat.length === 6 && pin !== repeat);

  let clock = $state(Date.now());
  $effect(() => {
    const id = setInterval(() => (clock = Date.now()), 500);
    return () => clearInterval(id);
  });
  const claimLeft = $derived(Math.max(0, Math.ceil((auth.view.claimExpiresAt - clock) / 1000)));

  const finalText: Record<ClaimOutcome, string> = {
    committed: "The PIN is set.",
    expired: "No BOOT press within 60 seconds, so no PIN was set.",
    conflict: "Another PIN setup started, so both were cancelled.",
    failed: "The device could not store the PIN. Nothing changed.",
    unknown: "The device gave no answer. If the PIN was set, log in with it.",
  };

  const title = $derived(
    auth.canUseGated
      ? "PIN set"
      : auth.view.claimPhase === "waiting"
        ? "Press BOOT on the device"
        : auth.view.claimPhase === "final"
          ? "PIN not set"
          : auth.view.claimPhase === "other"
            ? "Setup in progress"
            : auth.view.state === "claimed"
              ? "Log in"
              : "Choose a PIN",
  );

  async function claim(e: SubmitEvent) {
    e.preventDefault();
    if (pin !== repeat) return;
    await auth.startClaim(pin);
    pin = "";
    repeat = "";
  }
</script>

{#key title}
  <h1 tabindex="-1" {@attach (el) => el.focus()}>{title}</h1>
{/key}

{#if auth.canUseGated}
  <div class="ob-actions">
    <button type="button" class="btn ob-lead" onclick={onBack}>Back</button>
    <button type="button" class="btn pri" onclick={onNext}>Continue</button>
  </div>
{:else if auth.view.claimPhase === "waiting"}
  <p class="ob-count" aria-live="polite">{claimLeft} s</p>
  <div class="ob-actions">
    <button type="button" class="btn" onclick={() => auth.closeDialog()}>Cancel</button>
  </div>
{:else if auth.view.claimPhase === "final"}
  <p role="alert">{finalText[auth.view.claimOutcome ?? "unknown"]}</p>
  <div class="ob-actions">
    <button type="button" class="btn ob-lead" onclick={onBack}>Back</button>
    <button type="button" class="btn pri" onclick={() => auth.retryClaim()}>Start again</button>
  </div>
{:else if auth.view.claimPhase === "other"}
  <p>Another browser is setting a PIN. {claimLeft} s left.</p>
{:else if auth.view.state === "claimed"}
  <div class="ob-actions">
    <button type="button" class="btn ob-lead" onclick={onBack}>Back</button>
    <button type="button" class="btn pri" onclick={() => auth.ensureLogin()}>Log in</button>
  </div>
{:else if auth.view.state === "unavailable"}
  <p role="alert">{errorText("AUTH_UNAVAILABLE")}</p>
{:else}
  <form class="ob-form" onsubmit={claim}>
    <PinField id="ob-pin" label="6 digits" autocomplete="new-password" value={pin} onchange={(v) => (pin = v)} {reveal} active={field === "pin"} onfocus={() => (field = "pin")} autofocus />
    <PinField id="ob-repeat" label="Repeat PIN" autocomplete="new-password" value={repeat} onchange={(v) => (repeat = v)} {reveal} invalid={mismatch} active={field === "repeat"} onfocus={() => (field = "repeat")} />
    {#if mismatch}<p class="ob-bad" role="alert">The PINs do not match.</p>{/if}
    {#if auth.view.error}<p class="ob-bad" role="alert">{errorText(auth.view.error)}</p>{/if}
    <div class="ob-actions">
      <button type="button" class="btn ob-lead" onclick={onBack}>Back</button>
      <button type="button" class="btn" aria-pressed={reveal} onclick={() => (reveal = !reveal)}><Icon name={reveal ? "eye-slash" : "eye"} size={18} />Show</button>
      <button type="submit" class="btn pri" disabled={!isPin(pin) || pin !== repeat || auth.view.claimPhase !== "idle"}>Set PIN</button>
    </div>
  </form>
{/if}

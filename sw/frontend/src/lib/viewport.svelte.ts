import { MediaQuery } from "svelte/reactivity";

/** Single-column layout: below the 860px breakpoint. */
export const PHONE_QUERY = "max-width: 859px";

/** Reads synchronously on creation, so the first render already has the right layout. */
export const isPhone = new MediaQuery(PHONE_QUERY);

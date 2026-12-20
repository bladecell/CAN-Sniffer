import { expect, test } from "bun:test";
import { PHONE_QUERY } from "./viewport.svelte";

test("phone breakpoint is below 860px", () => {
  expect(PHONE_QUERY).toBe("max-width: 859px");
});

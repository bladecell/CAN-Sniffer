import { expect, test } from "bun:test";
import { rowAttrs } from "./masterDetail";

test("wide screens use aria-current, no aria-expanded", () => {
  expect(rowAttrs(false, "r1", true, false, "p1")).toEqual({ id: "r1", "aria-current": true });
});

test("phone uses aria-expanded and points at the panel only while open", () => {
  expect(rowAttrs(true, "r1", true, true, "p1")).toEqual({ id: "r1", "aria-expanded": true, "aria-controls": "p1" });
  expect(rowAttrs(true, "r1", true, false, "p1")).toEqual({ id: "r1", "aria-expanded": false, "aria-controls": undefined });
});

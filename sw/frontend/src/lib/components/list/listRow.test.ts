import { expect, test } from "bun:test";
import { rowClass } from "./listRow";

test("unselected row has no tone class even when a tone is given", () => {
  expect(rowClass({ selected: false, tone: "crit" })).toBe("lr");
});

test("selected row takes sel and no tone class for the default accent", () => {
  expect(rowClass({ selected: true })).toBe("lr sel");
});

test("selected row with a tone adds it, compact and disabled append", () => {
  expect(rowClass({ selected: true, tone: "warn", compact: true, disabled: true })).toBe("lr sel t-warn compact off");
});

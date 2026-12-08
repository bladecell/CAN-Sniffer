import { expect, test } from "bun:test";
import { barColor, rowClass } from "./listRow";

test("rowClass is sb-row plus the state classes in a fixed order", () => {
  expect(rowClass({ selected: false })).toBe("sb-row");
  expect(rowClass({ selected: true })).toBe("sb-row sel");
  expect(rowClass({ selected: true, compact: true, disabled: true, phone: true })).toBe("sb-row sel compact off phone");
});

test("the bar is white until selected, then takes the tone", () => {
  expect(barColor(false, "crit")).toBe("var(--text)");
  expect(barColor(true)).toBe("var(--accent)");
  expect(barColor(true, "warn")).toBe("var(--warn)");
});

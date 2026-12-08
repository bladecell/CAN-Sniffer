import { expect, test } from "bun:test";
import { readFileSync } from "node:fs";

const read = (p: string) => readFileSync(new URL(p, import.meta.url), "utf8");
const classes = ["sb-row", "sb-slide", "sb-main", "sb-sw", "sb-nm", "sb-nl", "sb-hx"];

test("ListRow and PidCard render the same row classes", () => {
  const row = read("./ListRow.svelte") + read("./listRow.ts");
  const card = read("../telemetry/PidCard.svelte");
  for (const c of classes) {
    expect(row).toContain(c);
    expect(card).toContain(c);
  }
});

test("the row rules live only in list.css", () => {
  const list = read("./list.css");
  const tel = read("../telemetry/telemetry.css");
  for (const c of ["sb-row", "sb-slide", "sb-main", "sb-sw", "sb-nm", "sb-hx"]) {
    expect(list).toContain(`.${c} {`);
    expect(tel).not.toContain(`\n.${c} {`);
  }
});

test("the row look keeps the PID values", () => {
  const list = read("./list.css");
  expect(list).toMatch(/\.sb-slide \{[^}]*padding: 0 12px;[^}]*background: var\(--row\)/s);
  expect(list).toMatch(/\.sb-main \{[^}]*min-height: 80px/s);
  expect(list).toMatch(/\.sb-row \{[^}]*border-radius: var\(--r-ctl\)/s);
});

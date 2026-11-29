import { describe, expect, it } from "bun:test";
import { entryPath, parseListing } from "./sdBrowser";

describe("parseListing", () => {
  it("sorts folders first and takes a folder name from its path", () => {
    const r = parseListing({ children: [{ name: "b.csv", type: "file", size: 5 }, { path: "logs/trips", children: [] }, { name: "a.json", size: 1 }], truncated: true });
    expect(r.entries.map((e) => [e.name, e.dir])).toEqual([["trips", true], ["a.json", false], ["b.csv", false]]);
    expect(r.truncated).toBe(true);
  });
  it("skips hostile entries", () => {
    const r = parseListing({ children: [null, 5, { name: "../x" }, { name: "" }, { name: "ok", size: -3 }] });
    expect(r.entries).toEqual([{ name: "ok", dir: false, size: 0 }]);
  });
  it("survives a non-object body", () => {
    expect(parseListing("x")).toEqual({ entries: [], truncated: false });
  });
});
describe("entryPath", () => {
  it("joins", () => expect(entryPath(["logs", "trips"], "a.csv")).toBe("logs/trips/a.csv"));
});

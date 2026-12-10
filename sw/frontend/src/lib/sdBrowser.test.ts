import { describe, expect, it } from "bun:test";
import { SD_UPLOAD_MAX, entryPath, parseListing, uploadPlan } from "./sdBrowser";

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

describe("uploadPlan", () => {
  const entries = [{ name: "config", dir: true, size: 0 }, { name: "a.bin", dir: false, size: 3 }];
  it("targets the folder shown", () => {
    expect(uploadPlan(["logs", "trips"], [], { name: "t.csv", size: 10 })).toEqual({ path: "logs/trips/t.csv", overwrite: false });
    expect(uploadPlan([], [], { name: "t.csv", size: 10 })).toEqual({ path: "t.csv", overwrite: false });
  });
  it("flags an existing file for a confirm", () => {
    expect(uploadPlan([], entries, { name: "a.bin", size: 1 })).toEqual({ path: "a.bin", overwrite: true });
  });
  it("refuses a folder name, an empty or oversize file and a bad name", () => {
    expect(uploadPlan([], entries, { name: "config", size: 1 })).toHaveProperty("error");
    expect(uploadPlan([], [], { name: "e.bin", size: 0 })).toHaveProperty("error");
    expect(uploadPlan([], [], { name: "big.bin", size: SD_UPLOAD_MAX + 1 })).toHaveProperty("error");
    expect(uploadPlan([], [], { name: "ok.bin", size: SD_UPLOAD_MAX })).toEqual({ path: "ok.bin", overwrite: false });
    expect(uploadPlan([], [], { name: ".hidden", size: 1 })).toHaveProperty("error");
    expect(uploadPlan([], [], { name: "a\\b", size: 1 })).toHaveProperty("error");
  });
});

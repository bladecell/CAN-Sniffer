import { MAX_PID_FILE_BYTES, parsePidFile, serializePidFile } from "./sdPidFiles";

const def = (over: Record<string, unknown> = {}) => ({
  id: 1,
  mode: 1,
  pid: 12,
  length: 2,
  name: "RPM",
  unit: "rpm",
  desc: "",
  formula: "getPID(A,B)",
  minV: null,
  maxV: null,
  priority: 5,
  interval: 512,
  color: 0x01aaff,
  icon: "",
  ...over,
});

describe("parsePidFile", () => {
  test("reads a PID array in the file shape", () => {
    const defs = parsePidFile(JSON.stringify([def(), def({ id: 2, pid: 13, name: "Speed" })]));
    expect(defs.map((d) => d.pid)).toEqual([12, 13]);
    expect(defs[0].name).toBe("RPM");
    expect(defs[0].update_interval_ms).toBe(512);
    expect(defs[0].description).toBe("");
  });

  test("accepts the short key names of older files", () => {
    const [d] = parsePidFile(JSON.stringify([{ id: 1, mode: 1, pid: 5, len: 1, name: "T", formula: "A-40", interval: 1000 }]));
    expect(d.length).toBe(1);
    expect(d.update_interval_ms).toBe(1000);
  });

  test("rejects hostile input with a reason and never throws anything else", () => {
    const bad = (text: string) => {
      try {
        parsePidFile(text);
        return "accepted";
      } catch (e) {
        return e instanceof Error ? e.message : "not an Error";
      }
    };
    expect(bad("{nope")).toBe("Not valid JSON.");
    expect(bad('{"pid":1}')).toBe("Not a PID list (a JSON array).");
    expect(bad("[1,2]")).toMatch(/^PID 1: /);
    expect(bad("[]")).toBe("accepted");
    expect(bad(JSON.stringify([def({ formula: "" })]))).toMatch(/formula/);
    expect(bad(JSON.stringify([def({ pid: "x" })]))).toMatch(/pid/);
    expect(bad(JSON.stringify([def({ interval: 3 })]))).toMatch(/update interval/);
    expect(bad(JSON.stringify([def(), def()]))).toMatch(/share 0x000C/);
    expect(bad(JSON.stringify(Array.from({ length: 257 }, (_, i) => def({ pid: i % 200, id: i }))))).toMatch(/256/);
    expect(bad("x".repeat(MAX_PID_FILE_BYTES + 1))).toMatch(/larger than 64 KiB/);
  });
});

describe("serializePidFile", () => {
  test("writes the file shape that parsePidFile reads back", () => {
    const defs = parsePidFile(JSON.stringify([def({ minV: 0, maxV: 100 })]));
    const text = serializePidFile(defs);
    expect(JSON.parse(text)[0]).toMatchObject({ pid: 12, interval: 512, desc: "", minV: 0, maxV: 100 });
    expect(parsePidFile(text)).toEqual(defs);
  });
});

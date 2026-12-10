import { describe, expect, test } from "bun:test";
import { bitStats, changedMasks, byIdRows, CanModel, changedMask, idActive, logRows, MAX_IDS, TABLE_ROWS } from "./canModel";
import { compileRules, type Rule } from "./canRules";
import { ecuRequestId, isObdId } from "./canIds";
import type { RawBatch, RawRecord } from "../wsFrames";

const rec = (id: number, data: number[], dt = 0, opts: Partial<RawRecord> = {}): RawRecord => ({
  dt,
  id,
  ext: false,
  rtr: false,
  tx: false,
  data: new Uint8Array(data),
  ...opts,
});
const batch = (records: RawRecord[], baseTs = 0): RawBatch => ({ dropped: 0, baseTs, records });

describe("time", () => {
  test("base plus running dt gives each frame its time", () => {
    const m = new CanModel();
    m.ingest(batch([rec(1, [0]), rec(1, [0], 100), rec(1, [0], -30)], 1000), 0);
    expect(m.log.map((r) => r.t)).toEqual([1000, 1100, 1070]);
    expect(m.startUs).toBe(1000);
  });

  test("the 32-bit device clock wraps without a jump", () => {
    const m = new CanModel();
    m.ingest(batch([rec(1, [0])], 0xfffffff0), 0);
    m.ingest(batch([rec(1, [0], 0x20)], 0x10), 0);
    expect(m.log[1].t - m.log[0].t).toBe(0x20 + 0x20);
    expect(m.log[1].t).toBeGreaterThan(m.log[0].t);
  });
});

describe("clearing the table", () => {
  test("reset empties the log and the clock restarts on the next frame", () => {
    const m = new CanModel();
    m.ingest(batch([rec(1, [0]), rec(2, [0], 50)], 1000), 0);
    m.reset();
    expect(m.log).toEqual([]);
    expect(m.ids.size).toBe(0);
    expect(m.startUs).toBeNull();
    m.ingest(batch([rec(3, [1])], 9000), 0);
    expect(m.startUs).toBe(9000);
    expect(m.log).toHaveLength(1);
  });
});

describe("changed bytes and ids", () => {
  test("changedMask marks differing bytes; first frame has none", () => {
    expect(changedMask([1, 2, 3], [1, 9, 3])).toBe(0b010);
    expect(changedMask([1], [1, 0, 0])).toBe(0b110);
  });

  test("the id entry tracks the last change, count and recent frames", () => {
    const m = new CanModel();
    m.ingest(batch([rec(0x100, [1, 2]), rec(0x100, [1, 3]), rec(0x100, [1, 3])]), 5000);
    const e = m.ids.get(0x100)!;
    expect(e.count).toBe(3);
    expect(e.changed).toBe(0);
    expect(e.recent.length).toBe(3);
    expect(e.seenMs).toBe(5000);
    expect(m.log.map((r) => r.changed)).toEqual([0, 0b10, 0]);
  });

  test("standard and extended with the same number are separate ids", () => {
    const m = new CanModel();
    m.ingest(batch([rec(0x7e8, [1]), rec(0x7e8, [1], 0, { ext: true })]), 0);
    expect(m.ids.size).toBe(2);
  });

  test("ids past the cap are counted and logged, not listed", () => {
    const m = new CanModel();
    const records = Array.from({ length: MAX_IDS + 5 }, (_, i) => rec(i, [0]));
    for (let i = 0; i < records.length; i += 16) m.ingest(batch(records.slice(i, i + 16)), 0);
    expect(m.ids.size).toBe(MAX_IDS);
    expect(m.untracked).toBe(5);
    expect(m.frames).toBe(MAX_IDS + 5);
  });
});

describe("log and table", () => {
  test("the log keeps about two tables of rows and the table shows the newest 500", () => {
    const m = new CanModel();
    for (let i = 0; i < 1500; i++) m.ingest(batch([rec(0x100 + (i % 3), [i & 0xff])]), 0);
    expect(m.log.length).toBeLessThanOrEqual(TABLE_ROWS * 2);
    const rows = logRows(m, "all");
    expect(rows.length).toBe(TABLE_ROWS);
    expect(rows[0].data[0]).toBe(1499 & 0xff);
  });

  test("hidden rows are logged but not shown; changed and obd filters", () => {
    const rules: Rule[] = [{ id: "h", name: "", match: { id: 0x5a0, ext: false, idMask: 0x7ff, bytes: [] }, formula: "" }];
    const m = new CanModel();
    m.setRules(compileRules(rules));
    m.ingest(batch([rec(0x5a0, [1]), rec(0x7e8, [1]), rec(0x7e8, [2])]), 0);
    expect(m.log.length).toBe(3);
    expect(logRows(m, "all").map((r) => r.id)).toEqual([0x7e8, 0x7e8]);
    expect(logRows(m, "changed").map((r) => r.data[0])).toEqual([2]);
    expect(logRows(m, "obd").length).toBe(2);
  });

  test("a keep predicate filters both tables", () => {
    const m = new CanModel();
    m.ingest(batch([rec(0x7e8, [1]), rec(0x123, [1])]), 0);
    expect(logRows(m, "all", (f) => f.id === 0x7e8).map((r) => r.id)).toEqual([0x7e8]);
    expect(byIdRows(m, "all", (f) => f.id === 0x123).map((r) => r.id)).toEqual([0x123]);
  });

  test("a formula rule fills the parsed column", () => {
    const m = new CanModel();
    m.setRules(compileRules([{ id: "e", name: "Engine speed", match: { id: 0xc9, ext: false, idMask: 0x7ff, bytes: [] }, formula: "(A*256+B)/4" }]));
    m.ingest(batch([rec(0xc9, [0x0b, 0xb8])]), 0);
    expect(m.log[0].parsed).toBe("Engine speed 750");
  });
});

describe("rates", () => {
  test("tick gives each id its frames per second and the frames per second history", () => {
    const m = new CanModel();
    m.ingest(batch([rec(1, [0]), rec(1, [0]), rec(2, [0])]), 0);
    m.tick(2);
    expect(m.ids.get(1)!.hz).toBe(1);
    expect(m.ids.get(2)!.hz).toBe(0.5);
    expect(m.fps).toEqual([1.5]);
    m.tick(1);
    expect(m.ids.get(1)!.hz).toBe(0);
  });
});

describe("ecu ids (passive)", () => {
  test("OBD responses map to their request ids", () => {
    expect(ecuRequestId(0x7e8, false)).toBe(0x7e0);
    expect(ecuRequestId(0x7ef, false)).toBe(0x7e7);
    expect(ecuRequestId(0x7f0, false)).toBeNull();
    expect(ecuRequestId(0x18daf110, true)).toBe(0x18da10f1);
    expect(ecuRequestId(0x18daf110, false)).toBeNull();
  });

  test("OBD id detection", () => {
    expect(isObdId(0x7df, false)).toBe(true);
    expect(isObdId(0x3e8, false)).toBe(false);
    expect(isObdId(0x18db33f1, true)).toBe(true);
  });
});

describe("by-id table", () => {
  test("one row per shown id, sorted, with the last frame and changed bytes", () => {
    const m = new CanModel();
    m.setRules(compileRules([{ id: "h", name: "", match: { id: 0x5a0, ext: false, idMask: 0x7ff, bytes: [] }, formula: "" }]));
    m.ingest(batch([rec(0x300, [1]), rec(0x100, [1, 2]), rec(0x100, [1, 9]), rec(0x5a0, [0])]), 0);
    const rows = byIdRows(m, "all");
    expect(rows.map((r) => r.id)).toEqual([0x100, 0x300]);
    expect(rows[0].data[1]).toBe(9);
    expect(rows[0].changed).toBe(0b10);
    expect(byIdRows(m, "changed").map((r) => r.id)).toEqual([0x100]);
  });

  test("capped at the table size", () => {
    const m = new CanModel();
    for (let i = 0; i < 700; i++) m.ingest(batch([rec(i, [0])]), 0);
    expect(byIdRows(m, "all").length).toBe(TABLE_ROWS);
  });
});

describe("activeLimitMs", () => {
  test("keeps 3 s for fast ids and stretches for slow ones", async () => {
    const { activeLimitMs } = await import("./canModel");
    expect(activeLimitMs(0)).toBe(3000);
    expect(activeLimitMs(100)).toBe(3000);
    expect(activeLimitMs(4000)).toBe(10000);
  });
});

describe("bit view", () => {
  test("everBits ORs every bit that flipped, per byte", () => {
    const m = new CanModel();
    m.ingest(batch([rec(0x0c1, [0x00, 0x00]), rec(0x0c1, [0x0f, 0x00]), rec(0x0c1, [0x05, 0x80])]), 0);
    expect(m.ids.get(0x0c1)!.everBits).toEqual([0x0f, 0x80, 0, 0, 0, 0, 0, 0]);
  });

  test("changes counts frames whose data differed from the previous frame of the id", () => {
    const m = new CanModel();
    m.ingest(batch([rec(1, [1]), rec(1, [1]), rec(1, [2]), rec(1, [2]), rec(1, [3, 0])]), 0);
    expect(m.ids.get(1)!.changes).toBe(2);
  });

  test("bitStats: flips in the last second are recent, older ones only ever", () => {
    const m = new CanModel();
    m.ingest(batch([rec(2, [0x00])]), 0);
    m.ingest(batch([rec(2, [0x01])]), 1000);
    m.ingest(batch([rec(2, [0x03])]), 1500);
    const e = m.ids.get(2)!;
    expect(bitStats(e, 2200)).toEqual({ ever: [0x03, 0, 0, 0, 0, 0, 0, 0], recent: [0x02, 0, 0, 0, 0, 0, 0, 0] });
    expect(bitStats(e, 2600).recent).toEqual([0, 0, 0, 0, 0, 0, 0, 0]);
    expect(bitStats(e, 2600).ever[0]).toBe(0x03);
  });

  test("log rows carry the changed mask against the previous frame of the same id", () => {
    const m = new CanModel();
    m.ingest(batch([rec(0xa, [1]), rec(0xb, [2]), rec(0xa, [3])]), 0);
    expect(m.log.map((r) => r.changed)).toEqual([0, 0, 1]);
  });
});

describe("recent frames", () => {
  test("changedMasks compares each frame with the next older one; the oldest has nothing to compare", () => {
    const newestFirst = [{ data: new Uint8Array([1, 3]) }, { data: new Uint8Array([1, 2]) }, { data: new Uint8Array([0, 2]) }];
    expect(changedMasks(newestFirst)).toEqual([0b10, 0b1, 0]);
    expect(changedMasks([])).toEqual([]);
  });
});

describe("active and silent", () => {
  // One frame of id `id` at client time `ms`.
  const at = (m: CanModel, id: number, ms: number) => m.ingest(batch([rec(id, [0])]), ms);

  test("a sporadic id (0x714) stays active between its uneven frames", () => {
    const m = new CanModel();
    for (const ms of [0, 5_000, 65_000, 70_000]) at(m, 0x714, ms);
    const e = m.ids.get(0x714)!;
    // The last gap is 5 s, but it has been quiet for 60 s before: 50 s of quiet is still normal for it.
    expect(idActive(e, 120_000)).toBe(true);
    at(m, 0x714, 130_000);
    expect(idActive(m.ids.get(0x714)!, 131_000)).toBe(true);
  });

  test("a periodic id goes silent 3 s after its last frame, no later", () => {
    const m = new CanModel();
    for (let ms = 0; ms <= 2_000; ms += 100) at(m, 0x100, ms);
    const e = m.ids.get(0x100)!;
    expect(idActive(e, 2_000 + 2_999)).toBe(true);
    expect(idActive(e, 2_000 + 3_000)).toBe(false);
  });

  test("an outage is forgotten after a few frames, so a periodic id does not lag going silent", () => {
    const m = new CanModel();
    at(m, 0x100, 0);
    for (let ms = 60_000; ms <= 61_000; ms += 100) at(m, 0x100, ms);
    expect(idActive(m.ids.get(0x100)!, 61_000 + 3_000)).toBe(false);
  });

  test("a long silence counts at most 60 s, so a stopped sporadic id goes silent", () => {
    const m = new CanModel();
    at(m, 0x200, 0);
    at(m, 0x200, 600_000);
    const e = m.ids.get(0x200)!;
    expect(idActive(e, 600_000 + 149_999)).toBe(true);
    expect(idActive(e, 600_000 + 150_000)).toBe(false);
  });
});

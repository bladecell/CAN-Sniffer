# UDS Client + DID Data Reader (uds) — Requirements

Component to create: `components/uds` (ESP-IDF C++, house conventions as `components/obd2`).
Purpose: after AutoScan classifies a module, expose the data it serves via **UDS 0x22
ReadDataByIdentifier** — the per-DID "Advanced Measuring Values" layer (VCDS's equivalent of its
`UDS_EV` evaluator + "Group UDS" pages), alongside the KWP group reads already covered in
`requirements/kwp.md`.

Companion docs: `requirements/tp20.md`, `requirements/kwp.md`, `requirements/vag_diag.md`,
`requirements/labels.md`. Background: `~/dev/vcds/re/AGENTS.md` fact #6 and the `UDS_EV`
analysis below. RFC 2119; every FR has a test requirement (TR).

---

## 1. Where the DID knowledge comes from (RE facts)

- VCDS's per-DID database lives in `UDS_EV/*.rod`: `IV_EV_<ECUfamily>_<variant>_<X>.rod` keyed by
  ECU family + variant + P/N pattern (filenames embed P/Ns like `EA906014` and platforms like
  `PQ35BRF`). Internal files `TTDOP.rod` (Data Object Properties = ODX DOPs: scaling/units),
  `STRUC.rod` (structures), `MUX.rod` (multiplexers), `Unit-*.rod`, `ReDir.rod` (redirects),
  `RX/RS/RM/RD/RF/RG.rod`. VCDS presents the result as **group-like pages** (strings
  `"Group UDS"`, `"Group UDS split %d"`) so one UI covers KWP groups and UDS DID sets.
- **RECOVERED 2026-11-06**: intact `UDS_EV/` (96 MB) from the official EN 25.3.2 installer inside
  `VCDS25_VIIPlusLoader_VAG-Coding.fr.rar`, and the `.rod` format is cracked — see
  `~/dev/vcds/re/AGENTS.md` facts #7 and #8 and `~/dev/vcds/re/tools/{rod_decode,rod_dsl}.py`.
  11,322/16,363 files are decoded into `~/dev/vcds/re/vcds/uds_ev_decoded_v2/` (incl. the full
  `TTDOP` DOP table, `MUX`, `STRUC`), and the **numeric DSL itself is mapped**: each line is
  `%06d,<value>` where `<value>` is alphabet-enciphered with `srand(object_id)` + a fixed
  Fisher-Yates shuffle (see `rod_dsl.py::decode_value`); the plain value = comma-separated
  fields (`i64 bound-lo | i64 bound-hi | i32 ref | i64` for TTDOP; MUX adds byte/bit extraction spec
  + three scaling floats). The generator utility must apply the same per-ID decipher before
  parsing. RESOLVED 2026-12-16 (re fact #12, `~/dev/vcds/re/docs/UDS_and_DSL.md`): TTDOP F1/F2 are
  **inclusive lower/upper bounds** (evaluator case 3 compares a sign-extended 32-bit value against
  the 64-bit bounds; missing F2 copies from F1), and the MUX scaling is
  **`(raw × multiplier + offset) / divisor`** — the three floats are stored as offset, multiplier,
  divisor (MUX +20/+28/+30; reject a zero divisor; the formula applies to evaluator types 0/9,
  not all types). Still open: F4 semantics.
- Labels (`labels_decoded/`) stay group-shaped even for UDS-era modules (e.g. `7E0-937-BCM-V1`):
  they do NOT contain DID tables. DID names/units must come from the DID database (§3), not from
  the label files.
- **Ident DIDs (VCDS-verified, re facts #10/#11)**: `22 F1 87` = VAG part number (VCDS correlates
  it with KWP `1A 9B`); `22 F1 91` ident pair; `22 04 A1` gateway installation list
  (`requirements/vag_diag.md` FR-2); `22 F1 B7` gateway BE-pair list path. VCDS itself attempts
  `22 F1 xx` before the KWP `1A xx` equivalent on some transports — the model for FR-6's
  `kwpMode22` probe.
- **DTC text is solved** (re facts #9/#13, `~/dev/vcds/re/docs/RD_TTTEXT_Join.md`): the wire-code →
  dictionary-ID transforms (legacy KWP 3-byte and UDS 4-byte paths), the Codes.dat dictionary and
  the family-row selection (one-based ordinal into global RD storage order) are fully traced;
  `re/tools/rod_dtc_bin.py` emits the device DTC database (format: `docs/sd-card.md`, "VAG DTC
  text database"). UDS DTC display uses the same file via the `0x44a010` 4-byte transform.

## 2. Transport and sessions

| Item | Decision |
|---|---|
| Transport | ISO-TP (ISO 15765-2) **physical addressing**, reusing the existing `components/obd2` ISO-TP + diag-bus arbitration. NOT TP 2.0 — the TP20 component stays KWP-only. |
| Timing | Own profile per `obd2_common.hpp`'s UDS note: N_* 1000 ms defaults, P2/P2* taken from the positive `0x10` response when present (else 50 ms / 5000 ms). Do NOT reuse the OBD-II emission profile values. |
| Sessions | Read-only default: try `0x22` in **default session** first; only send `10 03` (extended) for DIDs that answer NRC `0x7F 22 7F/31/33`-style "session required". Session auto-closes (idle timeout 5 s, `10 02` best-effort on teardown). |
| Security | `0x27` SecurityAccess is OUT of scope v1: DIDs answering NRC 0x33 are surfaced as `requiresSecurity`, never brute-forced. |
| Addressing | The VCDS static map is extracted (re fact #12, `~/dev/vcds/re/docs/UDS_and_DSL.md`): 129 primary + 11 alternate stride-20 rows `[logical, tpTarget, TX, RX-pair]` at table base 0x57aef0, selectable from the private archive via `re/tools/diagnostic_evidence.py`. The device ships only the BENCH-CONFIRMED subset (re open question #3). Quirks to respect: VCDS overrides logical address 0x98 to TX 0x7E8 before alternate selection, and RX is never derived by a fixed offset from TX. The module record from AutoScan carries `udsAddr` once known; until then UDS probing is opt-in per module. |

## 3. Per-ECU PID JSONs — generated offline, loaded by the device

**Design decision**: the device does NOT interpret evaluator/label data. A **PC-side utility**
(`vag-pid-gen`, separate tool) performs Stage 1 — P/N → family file → object IDs → TTDOP/STRUC/
MUX/UNIT/TTTEXT resolution + label join — and emits **one JSON per discovered ECU** to the SD
card. The device loads/streams these files; the browser renders them; nobody parses `.rod`,
`.lbl` or DSL text at runtime.

- **DB-1 Location**: `<mount>/vag/pids/<PN>_<family>.json` — one file per ECU found by AutoScan.
- **DB-2 Schema** (what the utility emits):
  ```json
  { "ecu":   { "addr": "01", "pn": "04E906027AK", "family": "EV_ECM…", "protocol": "KWP|UDS" },
    "poll":  { "dids": [10740, 10741], "groups": [1, 2, 3] },
    "values": [ { "did": 10740, "name": "Engine Speed", "unit": "rpm",
                  "formula": "raw*0.25", "page": "Engine" } ],
    "groups": [ { "group": 1, "fields": [ { "i": 1, "name": "Engine Speed (G28)",
                                             "spec": "640-800" } ] } ],
    "adaptations": [], "dtcs": [ { "code": "00415", "text": "…" } ] }
  ```
  `"poll"` = the compact numeric subset the device needs for its own polling; the rest is
  presentation data consumed by the frontend verbatim.
- **DB-3 Device runtime rules**:
  - The device MUST NOT build a full cJSON tree of the file (150 KB JSON ≈ 0.5–1 MB of tree —
    does not fit). Instead: extract the `"poll"` array with a targeted byte scan (find
    `"poll"` → read the integer array), and **stream the whole file verbatim** from SD to the
    HTTP response when the frontend asks for it (`GET /api/v1/vag/module/{addr}/defs`).
  - If no JSON exists for an ECU (first scan, new car): degrade — idents + DTCs + raw group/DID
    reads with no names, and surface `pids: false` so the frontend offers generation.
- **DB-4 Utility contract** (`vag-pid-gen`, PC-side, separate repo/tool):
  inputs = the device's AutoScan results (pulled from `GET /api/v1/vag/scan` over HTTP or a
  dumped file) + the decoded evaluator database (`~/dev/vcds/re/vcds/uds_ev_decoded/`) + the
  decoded labels; output = the per-ECU JSONs, pushed to the device via the file-manager upload
  or `POST /api/v1/vag/pids/{addr}`. Rollout: v1 of the utility bakes label-derived group
  definitions (works for all KWP modules today); v2 adds DIDs once the evaluator numeric-DSL
  semantics are mapped (the remaining RE step — see §1).
  **Reference implementation + fixture**: `~/dev/vcds/re/tools/vag_pid_gen.py` (v1,
  label-driven) and `requirements/fixtures/pids_01_03C906016CAX.json` — a complete generated
  example (1.4 TSI CAXA, 88 measuring groups / 305 fields / adaptations / basic settings /
  output tests, 67 KB) that implementers MUST treat as the schema ground truth.
- **DB-5 Seeding**: the generator is the only seeding path — no hand-maintained DID lists on
  the device; community/bench data feeds the *generator*, not the SD card.
- **DB-6 Reload**: `POST /api/v1/vag/pids/reload` re-scans `vag/pids/`; the device reloads the
  JSON for the currently-open module on next request. AutoScan completion MAY trigger a check
  for newly matching files.

## 4. Functional requirements

- **FR-1 Codec**: pure, host-testable `uds::codec` — build `22 XX XX`, parse positive `62 XX XX
  [data]` and negative `7F 22 [nrc]`; typed errors; no ESP-IDF includes (mirrors `kwp::codec`).
- **FR-2 Client**: `readDid(addr, did, out)` — one request/response with P2/P2* handling; single
  outstanding request per address (same concurrency rule as `kwp::KwpClient`).
- **FR-3 Session ladder**: default-session attempt → on session-type NRC retry once in `10 03`;
  never leave a session open (FR-2 teardown).
- **FR-4 Scan**: `scanDids(addr, list)` — sequential candidates, per-DID timeout, abortable;
  returns `{did, present, len, rawHex}` records; rate-limited (≥ 20 ms between requests).
- **FR-5 Integration**: AutoScan module result gains `uds: {classified, addr, didCount}` and the
  module view gets a Data tab: KWP modules → groups (existing), UDS-classified modules → DID
  values; both may coexist on hybrid modules (bench decides per module).
- **FR-6 KWP-over-TP2.0 probe** (bench item, cheap): some PQ35 modules MAY accept `22` inside the
  KWP session. One probe request per module during scan, result cached as `kwpMode22: bool`;
  negative/timeout → silent fallback to 0x21 groups. MUST be read-only and off by default
  (config flag).
- **FR-7 Safety**: this component is READ-ONLY by construction — no 0x2E/0x31/0x27 service is
  implemented at the codec level in v1 (compile-time absence, not a runtime guard).

## 5. API surface (X-macro additions)

| Route | Method | Returns |
|---|---|---|
| `/api/v1/vag/module/{addr}/data` | GET | DID reads (the frontend joins names/units/formulas from the module's PID JSON) |
| `/api/v1/vag/module/{addr}/data/scan` | POST | start/stop DID discovery (FR-4) |
| `/api/v1/vag/module/{addr}/defs` | GET | the module's PID JSON, **streamed verbatim from SD** (no parse, no tree) |
| `/api/v1/vag/pids/reload` | POST | re-scan `vag/pids/` |
| `/api/v1/vag/pids/{addr}` | POST | upload/replace a generated PID JSON |

WebSocket: reuse `vag_module_result`-style events; a `vag_did_value` event for live-polling pages
(frontend polls via WS at a configured interval ≤ 2 Hz).

## 6. Test requirements

- **TR-1 Host codec tests**: byte-exact `22`/`62`/`7F` frames, multi-frame DID payload
  reassembly is delegated to ISO-TP (assert the seam), NRC mapping table.
- **TR-2 Mock-transport tests** (`ITransport*` seam): session ladder, absent-DID handling,
  requiresSecurity surfacing, scan abort.
- **TR-3 Target loopback**: fake ECU answering `0x22` per script (incl. one DID requiring
  `10 03` first); assert the ladder and teardown.
- **TR-4 Bench validation (golf VI)**: engine ECU via legislated addresses: read 0xF187/0xF189
  ident DIDs; record which PQ35 modules answer `22` over TP2.0 (FR-6); capture the VAG-address →
  UDS CAN-ID map.

## 7. Acceptance criteria

1. TR-1..TR-3 pass; `-Werror` clean; no new tasks beyond the obd2 RX pump.
2. Bench: engine ident DIDs readable and displayed with names/units from the SD DID file;
   scan of the fallback DID list completes < 30 s and is abortable.
3. A module without UDS support degrades silently to the KWP group view (no user-visible errors).
4. No write service exists in the compiled firmware (verifiable by symbol/section inspection).

## 8. Out of scope (v1)

- SecurityAccess (0x27), RoutineControl (0x31), WriteDataByIdentifier (0x2E) — v1 is read-only.
- Blind DID enumeration, DID polling faster than 2 Hz, UDS-over-DoIP.
- Parsing `.rod` files on the device (PC-side decode only, if/when intact files are available).

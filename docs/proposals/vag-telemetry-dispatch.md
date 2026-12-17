# PROPOSAL: VAG datapoints in the OBD telemetry pipeline (phase 2.5)

> Status: **PROPOSED** — not decided. This documents the seam sketch discussed
> 2026-12-17 after the on-car proof that VAG UDS DID entries already work through
> the stock poll task. Nothing here is implemented; decide before starting
> firmware phase 2.5.

## Settled already (no work needed)

- **One storage map.** `PID_DEF` / `OBD2DataModel` stays a single keyspace — no
  per-mode map split. `getPID(pid)` cross-references, the 256-item budget, the
  uniqueness rule and the telemetry stream all keep one path.
- **mode 34 DID entries flow through the existing dispatch today** (proven:
  `{"id": 1812, "mode": 34, "pid": 8710, "len": 3, "formula": "A"}` polls a VAG
  module in default session). The `PollRequest` payload union already carries
  `mode/pid/len` — no schema or union change for UDS DIDs.
- **No session ladder** (uds.md §Security): session-required DIDs burn
  `retries_left` and drop via the existing invalid path.
- **pid_def.json carries OBD + UDS DID items only.** KWP groups ride the
  vag_diag / TP 2.0 pipeline (uds.md §3 per-ECU JSONs).

## 1. KWP group values → the shared live list

Goal: a group field read over TP 2.0 appears in the same values list / charts as
OBD PIDs and UDS DIDs, without inventing a second telemetry stream.

- `vag_diag` polls groups per module (`kwp::KwpClient::readGroup`, own cadence)
  and extracts the field words.
- **Write path**: one new data-model function, e.g.
  `OBD2DataModel::setExternalValue(uint16_t pid, float value)` next to `addPID`,
  reusing `withPidMapLock`. Entries are created via `addPID` like any other.
- **Mode for external entries**: NOT mode `0x45` — derived PIDs are evaluated by
  the receive task with `A..D = 0`, so a mode-45 item would store `0`. Proposal:
  `MODE_EXTERNAL_DATA = 0x46` — validation accepts it with `length 0`; the poll
  task never sends it; the receive task never evaluates it; values arrive only
  via `setExternalValue`.
- **Key scheme (open point)**: group fields need unique pids that cannot collide
  with mode-1 (1–255) or DID entries (DIDs legitimately reach `0xFFFF`).
  Recommendation: `pid = 0xF800 + group * 4 + (field − 1)` (→ `0xF800..0xFFFC`,
  a range real DIDs practically never use), uniqueness enforced by the existing
  `addPID` check. Alternative: allocate from a per-ECU offset table. Decide at
  implementation time against the real DID corpus.
- Formula for external entries: `"A"` (display-only; nothing evaluates it — same
  as the proven pid_def entries, where the raw word IS the value).

## 2. Shared-responder arbitration

Collision case: the VAG engine ECU answers OBD functional polls on `0x7E8` and
would also answer VAG UDS physical polls from `0x7E0` — the ISO-TP session table
is keyed by response ID and the quiet-gap logic cannot tell the streams apart.

- Hook: the diag-bus arbitration in `obd2_transport.cpp`.
- Minimal rule: **claim the response ID before a VAG exchange**; OBD functional
  polls whose derived responder matches an active VAG claim are deferred (one
  check in the poll dispatch, one claim-set in the transport layer).
- Only responders shared between OBD functional and VAG physical addressing are
  affected (engine `0x7E0/0x7E8` is the known one; bench confirms the rest).
- v1 fallback if this is judged over-engineering: the frontend simply doesn't
  schedule VAG DIDs on a module while OBD auto-poll runs — document it, add the
  arbitration later.

## 3. NRC surfacing (optional, cheap)

Store the last NRC per PID (one field in `PIDData_t` via the existing
`_setDataFieldWithLock`) so the frontend can show *requiresSecurity / not
supported* instead of a bare "invalid". No behavior change.

## Non-goals

- Map split by mode/transport (rejected: breaks `getPID`, telemetry merge).
- Session ladder, `transport` schema marker, per-transport poll tasks.
- pid_def schema changes for DIDs (the stock schema is proven).

## Effort estimate

| Piece | Size |
|---|---|
| `MODE_EXTERNAL_DATA` + `setExternalValue` + validation rule | small, contained in `obd2_data_model` + `pid_json` |
| vag_diag group poll → bridge | follows the existing vag_diag spec (phase 2) |
| Shared-responder claim set | small; transport-layer only |
| NRC status field | trivial |

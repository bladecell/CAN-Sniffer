# VAG Label Files (vag_labels) — Requirements

> **v2 revision note**: with the PID-JSON architecture (`requirements/uds.md` §3), label
> interpretation has moved **into the PC-side generator utility** (`vag-pid-gen`), which bakes
> group/field names, units and specs into the per-ECU JSONs. The on-device label loader and its
> API routes are only required for deployments that use stock `.lbl` files **without** generated
> JSONs; implement this component only if that fallback is wanted. The file grammar below stays
> authoritative — the generator consumes it.

Component to create: `components/vag_labels` (ESP-IDF C++, house conventions as
`components/obd2`). Purpose: interpret VCDS-format **label files** — the per-ECU measuring-block
titles, field descriptions, ranges/specs, adaptation-channel names and coding tables that turn
raw `kwp::readGroup` words into human-readable values ("Engine Speed (G28), Range 0...XXXX RPM").
The files live on the SD card exactly like the `AutoScan.txt` database
(`requirements/vag_diag.md` DB-1): stock files drop in unmodified, user-authored files override.

Format reference: real files from VCDS 25.3 `Labels/` (this spec's grammar was transcribed from
`06A-906-018-AEG.lbl`, `00-01.lbl`). Background: `~/dev/vcds/re/docs/VCDS_AutoScan_Analysis.md`.

RFC 2119 MUST/SHOULD/MAY. Each FR has a test requirement (TR).

Provenance note (one line, deliberate): the stock label files are third-party content — the
repository carries only grammar fixtures and user samples, never the stock database; stock files
stay on the owner's SD card.

---

## 1. Dependencies (existing code — do not modify)

| API | Use |
|---|---|
| `SDCard::Operation` lease, `sd_path::validRelative`, `atomic_file` (read-only use) | reading `vag/labels/**` |
| `api_routes.hpp` X-macro table | new routes (§5) |
| `vag_diag` scan results (last ident P/N per address) | optional resolver input (§4 FR-6); kept as a plain function call, no task/component coupling |

This component MUST NOT talk to CAN/tp20/kwp. It is a file interpreter: garbage in → typed error
out, never a crash (same discipline as the `vag_diag` DB parser, TR-1 there).

## 2. File format reference (from real VCDS 25.3 files)

Encoding: **Windows-1252** (stock EN files; © = 0xA9, ° = 0xB0) or **Windows-1251** (`Labels/RUS/`).
Literal `\n` two-character escape inside description fields. Lines end CRLF or LF — accept both.
The largest stock file observed is ~150 KB; expect 1–150 KB per file.

### 2.1 Line types (case-insensitive prefixes; `;` = comment to end of line)

```
; <comment>                                   comment / ignored (incl. ";A002,0," commented-out entries)
NNN,F,Title[,SubTitle[,Description]]          measuring block / basic-setting field
                                              NNN = group 001..255, F = 0 group title, 1..4 value fields
A NNN,F,Title[,SubTitle[,Description]]        adaptation channel (same shape, "A" prefix)
C nn,<free text>                              coding table line (C00, C01, ... free text with bit meanings)
L nn,<free text>                              long-coding ("coding-2") table line
O,<identifier>                                readiness profile reference (opaque string; e.g. "O,06A-906-018-AEG")
LC nn,<key>,<text>                            "Limited Coding Information" block (install-index files of
                                              ECUs without measuring-block labels; text after the key)
REDIRECT,<target-file>,<pn-pattern>[,<pattern>…]   redirect entry: P/N pattern(s) -> label file
```

- Field count on data lines is 3..5; an empty `Title`/`SubTitle`/`Description` segment is legal
  (`001,3,Lambda Control,Bank 1,` and `NNN,F,,` occur). Preserve empty segments as empty strings.
- `Description` may be empty while `SubTitle` is present, and vice versa. Never reorder.
- A line that is not a comment and matches none of the above is a **grammar error**: skip it,
  count it, keep its line number. Never abort the file.

### 2.2 Sections

Banner comments of the form `;---` delimit named sections; the section title line sits between
two banners (e.g. `; measuring blocks & basic setting`, `; adaptation`, `; coding`,
`; coding-2`, `; readiness`). The parser SHOULD tag each parsed line with its current section
(default `mb` before the first banner) so the frontend can render pages; it MUST NOT depend on
section titles for correctness — line-type prefixes (`A`/`C`/`L`/`O`) are authoritative.

### 2.3 Redirect files (the stock index mechanism)

Files named `NN-NN.lbl` (e.g. `00-01.lbl` = address 01) are "VCDS Redirect Files": their data
lines are `REDIRECT,<target-label-file>,<pn-pattern>[,<pattern>…]` entries mapping known part
numbers to the label file that documents them (target may itself be `.CLB` — see FR-7). Real
install-index files carry **multiple patterns per entry** (e.g. `REDIRECT,X.LBL,8S0-907-379-J,HW`
— the second pattern is a hardware-number match); patterns are space-padded to a fixed width in
the file and match after trailing-space trim. Redirect files are the
stock cascade's fallback tier; see §3.

## 3. Part-number → file matching cascade

Input: the ident part number as reported by the ECU (e.g. `06A906018AE`, spacing/format varies —
normalize by stripping non-alphanumerics, uppercase, then split `NNN NNN NNN XX` when 11+ chars).

1. **User override**: `<mount>/vag/labels/user/<candidate>` for each candidate below (a user file
   with the same name wins; also, a user file matching an earlier tier beats a stock file of a
   later tier — user dir is searched first at every tier).
2. **Exact filename**: `NNN-NNN-NNN-XX.lbl` from the P/N's own suffix.
3. **Suffix-relaxed**: `NNN-NNN-NNN-<anything>.lbl` — prefer `UNI`/`FIX`/`???`-style generic
   suffixes; deterministic order (alphabetical) MUST be specified and tested, no filesystem-order
   dependence.
4. **Redirect**: the redirect file `00-NN.lbl` for the module's VAG address (and `4E-NN.lbl`,
   seen in stock headers, as an alias); first `REDIRECT` entry whose normalized pattern matches
   the P/N wins. If the target is `.clb`/`.crd`, resolve to it and let FR-7 report it.
5. **None**: `{source: none}` — never an error; the frontend shows raw values (labels are
   presentation-only).

The exact cascade stock VCDS uses is now **verified from the binary** (`FUN_0045413f`):
`.\labels\User\` → `.\labels\<subdir>\` → `.\labels\`, each tier trying `.lbl` before `.clb`
(a `.crd`/`.rdn` variant set exists for coding-information files); generic per-address files
`<2ch>-<%02X>-<%02d>` (e.g. `03-01.clb`) are REDIRECT indexes mapping P/N patterns to label
files, and `UDS_EV\Chassis.clb` (plain CSV) maps chassis codes to P/N prefixes.

## 4. Functional requirements

- **FR-1 Pure parser**: `vag_labels::parser` — no ESP-IDF includes, allocation-free on the host
  path (caller-provided buffer), parses a label file image into sections/entries per §2. Typed
  errors (`MalformedLine{line}`, `UnsupportedFormat`, `TooLarge`), never throw, never abort.
- **FR-2 Charset**: transcode cp1252 and cp1251 to UTF-8 at parse time (single static mapping
  table; selected per directory — `RUS` dirs are cp1251, or auto-detect heuristics MAY refine
  this). Output must be valid UTF-8 for JSON; invalid input bytes → U+FFFD, count as a warning.
- **FR-3 SD loader**: index build = enumerate `vag/labels/` and `vag/labels/user/` (names + sizes
  only), parse redirect files into a pattern table. All SD access under `SDCard::Operation`
  (task-affine); file content is copied to RAM first, parsed after the lease is available to
  release — never parse from the filesystem callback while holding unrelated locks.
- **FR-4 Resolver**: `resolve(addr, pn) -> ResolveResult{source: user|stock|none, file,
  tier, kind: label|redirect_target|unsupported_encrypted}` per §3. O(1)-ish via the index;
  no directory scans per resolve.
- **FR-5 Content endpoint backing**: parse the resolved file on demand, cache the last parsed
  file only (static ≤ 256 KB buffer; ≤ 1 cached parse). Structured JSON form:
  `{groups:{NNN:{title, fields:[{title, subtitle, description}]}}, adaptation:{...}, coding:[...],
  coding2:[...], readiness, warnings, stats}`. Raw form: the file transcoded to UTF-8.
- **FR-6 vag_diag integration**: scan reports include a `Labels:` line per module with the
  resolver's result (`filename` or `none`), mirroring stock VCDS report layout. vag_diag calls
  the resolver; the dependency is one function, not a task.
- **FR-7 Encrypted stock formats**: the stock `.clb`/`.crd` files are TEA-CBC-protected binaries
  that decode **offline, on the PC** (`~/dev/vcds/re/tools/clb_decode.py` — format fully
  recovered from VCDS 25.3, 1675/1675 install files verified; see `re/AGENTS.md` fact #6). The
  device NEVER parses them: the recommended workflow converts `.clb` → `.lbl` text on the PC and
  drops the plaintext on the SD card. The resolver still reports a `.clb` found on the SD as
  `unsupported_encrypted` (with a UI hint pointing at the converter) — it MUST NOT be treated as
  a parse failure or fed to the text parser.
- **FR-8 Reload**: `POST reload` re-enumerates + re-indexes (mirrors vag_diag DB-6). Index build
  MUST be interruptible-safe (no partial index served: build aside, swap pointer).
- **FR-9 Lifecycle**: `init()` builds the index if the SD is mounted; if absent, the component
  is idle and every resolve returns `none` (no retry storm — recheck on reload or SD-mount
  callback only).

## 5. API surface (add to the `api_routes.hpp` X-macro table)

| Route | Method | Params | Returns |
|---|---|---|---|
| `/api/v1/vag/labels` | GET | — | `{stockCount, userCount, userFiles[], lastReloadMs}` |
| `/api/v1/vag/labels/reload` | POST | — | re-index |
| `/api/v1/vag/labels/resolve` | GET | `addr`, `pn` (or `addr` alone → last scan P/N) | `{source, file, tier, kind}` |
| `/api/v1/vag/labels/content` | GET | `file` (validated against the index — path traversal impossible by construction), `format=json\|text` | parsed labels or raw text |

Auth: same middleware/session rules as the rest of the API. No WebSocket events needed.

## 6. Non-functional requirements

- NRF-1 No heap churn per resolve: index + one file buffer + one parsed-cache, all static.
- NRF-2 Parse of a 150 KB file MUST complete well inside a normal HTTP request budget on target
  (single-pass, no backtracking).
- NRF-3 Log tag `vaglabels`; index build summary at INFO; per-file grammar warnings at DEBUG with
  filename+line; never log file content.
- NRF-4 Host-testable: parser + resolver + matching cascade compile without ESP-IDF (link-stub
  the SD layer behind a small `ILabelStore` seam for tests).

## 7. Test requirements

- **TR-1 Parser unit tests (host)**: fixture excerpts (committed, hand-trimmed — a few hundred
  lines, not the stock file) covering: 3/4/5-field lines, empty segments, `\n` escapes, A/C/L/O
  lines, commented-out entries, cp1251 bytes, CRLF and LF, banner sections, grammar-error lines
  (counted, skipped, line numbers preserved), 0-byte and 150 KB inputs.
- **TR-2 Matching cascade tests**: exact hit, user-override precedence, suffix-relaxed tier order
  (alphabetical, deterministic), redirect hit (incl. redirect→.clb → `unsupported_encrypted`),
  miss. Fixtures are synthetic files created by the test, not stock content.
- **TR-3 Charset tests**: known cp1252/cp1251 byte sequences → expected UTF-8 output.
- **TR-4 API tests**: extend the existing REST check script: resolve+content happy path, unknown
  file → 404, `../` traversal attempts → 400/404 (index-validated names), reload idempotency.
- **TR-5 Target test (loopback-friendly)**: fixture label dir on SD (or tmpfs mount), resolve +
  content for a fake module from the `vag_diag` TR-3 fake ECU; assert the report's `Labels:` line.

## 8. Acceptance criteria

1. TR-1..TR-4 pass on host CI; TR-5 passes on target.
2. Bench run: ident of a Golf VI module whose stock `.lbl` exists (e.g. airbag `1K0-909-605`) →
   `resolve` returns it, `content?format=json` returns the parsed groups, and the frontend
   renders group 001 titles instead of raw hex.
3. A module whose only stock file is `.clb` (engine `06J-906-026`, gateway `1K0-907-530`) →
   resolve returns `unsupported_encrypted`, UI shows raw values with the explanation, and a
   hand-authored user label file dropped into `vag/labels/user/` immediately (after reload)
   replaces it.
4. Malformed/hostile files on SD (truncated, binary, 1 MB, wrong extension) never crash or hang
   the device; each is counted and surfaced in the index summary.

## 9. Out of scope (v1)

- Parsing `.clb`/`.crd` **on the device** — those decode offline on the PC (`re/tools/clb_decode.py`);
  the SD card carries plaintext `.lbl` only.
- Label *editing* via the API (upload via the existing file manager out of scope; user files are
  managed externally, component is read-only).
- Measuring-value **formula evaluation** (scaling `/2.56`, offsets): the label `Description`
  carries ranges/specs as text; numeric transformation of raw values stays with the frontend
  (tinyexpr layer, per `requirements/vag_diag.md`). This component delivers text + structure only.
- Full line-type surface note: the stock grammar also uses `B…` (basic-setting groups),
  `RD/RJ/RM…` (readiness variants) and `M…/MC…` types per VCDS's line dispatcher
  (`FUN_004515fe`); the parser SHOULD carry unknown prefixed types through as raw strings
  instead of dropping them.

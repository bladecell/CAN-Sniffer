# SD card

The card is a FAT volume on the SDMMC peripheral (slot 1, 1-bit bus, max 20 MHz, `max_files` 5, allocation unit 16 KiB), mounted at `/sdcard` (`SDCard` in `components/sd_card/`, config in `SUPERVISOR::setup_sd_card`). Card detect is a GPIO that reads 0 when a card is present. The supervisor loop checks it once per second, waits 100 ms to debounce, then mounts or unmounts.

Settings are not on the card. Wi-Fi, CAN, supervisor and recorder trigger settings (`rec_trig`, `rec_cont`, set with `PATCH /api/v1/recorder`) are in NVS (namespace `storage`), see `GET /api/v1/settings` in `api.md`.

## Layout
```
/sdcard
├── config/              created on every mount if missing
│   ├── pid_def.json     optional PID config JSON (pid-config.md), only when the user selects it as `pid_def_path`. Written by POST /api/v1/pid_def/save for that path. Never created by the firmware on its own
│   ├── dtcs.bin         optional DTC description override (binary, below). Copied on by the user, never written by the firmware. Path is configurable
│   └── send/            saved CAN send sequences, `<name>.json`. Written by the web page (below), never by the firmware
├── vag/                 planned (VAG diagnostics, requirements/vag_diag.md — not implemented yet);
│   │                    user-provided or generated, dropped onto the card; the firmware only
│   │                    streams them, except the scan reports it writes itself
│   ├── autoscan.txt     chassis → address DB, stock VCDS format (requirements/vag_diag.md DB-2)
│   ├── labels/**.lbl    label files, stock VCDS plaintext format (requirements/labels.md)
│   ├── pids/            per-ECU PID JSONs from vag-pid-gen (requirements/uds.md §3)
│   ├── dtc.bin          VAG DTC text database (below)
│   └── scans/           scan reports written by the VAG scan (requirements/vag_diag.md DB-5)
└── logs/                created on every mount if missing
    ├── trips/           created by the recorder on its first write
    │   ├── trip_000001.csv     one trip: long-format samples (below)
    │   ├── trip_000001.json    its sidecar
    │   ├── perf_000001.csv     one 0-100 km/h run: t_ms,speed (below)
    │   └── perf_000001.json    its sidecar and result
    └── captures/        created by the first CAN capture
        └── cap_000001.csv      one raw CAN capture (below)
```
The paths of the two files are `pid_def_path` and `dtc_desc_path` in NVS. Defaults are in `sw/firmware/main/include/supervisor.hpp`: `pid_def_path` is `/defaults/pid_def.json` (flash, next section), `dtc_desc_path` is `/sdcard/config/dtcs.bin`. The REST file calls (`api.md`) can read, write, copy and delete any path on the card, so other files may exist.

The recorder (`components/recorder/`) is the only writer under `/logs/trips/`; the CAN capture (`main/src/can_capture.cpp`) is the only writer under `/logs/captures/`.

## Behaviour without a card
No card, or a card that is unreadable, never stops the boot: the SD step succeeds even with an empty slot, and mounting is retried by the 1 s card-detect loop. Per feature:
- PID database: the default file is on flash (`/defaults/pid_def.json`), so it loads without a card. Only a `pid_def_path` under `/sdcard` needs the card: its load fails, the PID database stays empty and OBD2 runs. A PID set that was loaded earlier stays in RAM if the card is removed later.
- `POST /pid_def/save` and `/pid_def/load`: 503 only for a path under `/sdcard`. `/defaults` and `/userdata` work without a card.
- DTC descriptions (`GET /dtc/descriptions?codes=`): the `dtc_desc_path` file is tried first, then `/defaults/dtcs.bin`, so they work with no card. 503 or 404 only when neither file can answer. DTC codes themselves still work, they just have no text.
- Trips, captures and the other logs stay SD-only: no card, no recording.
- SD REST routes (`/sd_card/…`, `/sd_card/copy`): 503, except `GET /sd_card/info` and `GET /system` which report `is_mounted`, `is_present`, `sd_card_detected` and `unavailable` (`sd_card_unavailable` in `/system`).
- All SD operations take one recursive mutex. A caller waits at most 250 ms to 5 s depending on the route, then gets 503 `SD card busy`.
- A full card shows up as a write error: upload returns 500 `Disk write failed` and removes the partial file if it created it. `pid_def/save` returns 500.
- A card that is present but fails to mount (blank, other file system, corrupt) is left untouched and reported as not mounted, because `format_if_mount_failed` is false. Format it explicitly with `POST /api/v1/sd_card/format`.
- `POST /sd_card/format` formats a mounted card and remounts it.
- **Unavailable card (hung card).** A card that stops answering makes each transfer wait for the SDMMC driver timeout while it holds the lease. `SDCard::report_io()` counts consecutive I/O timeouts (`EIO` or `ETIMEDOUT` from a write, read or fsync; `ESP_OK` resets the count). The third one marks the card `unavailable`; the unmount follows from the 1 s card-detect loop as soon as the lease is free (never while a transfer still has a file open; `close_file` always releases its handle). From then on `acquire_operation()` returns `ESP_ERR_INVALID_STATE` at once, without waiting for the mutex, so every SD route answers 503 immediately (`GET /sd_card/info`, `GET /system` and `POST /sd_card/format` still work). The recorder and the CAN capture write through `SDCard::write_file()`, so they report too and end in their normal error state. A removal or a successful (re)mount clears the flag. While the card stays inserted the card-detect loop tries one unmount and mount every 60 s. `POST /sd_card/format` mounts again as well. Logic: `components/sd_card/include/sd_health.hpp`.
- **3 s budget for save and copy.** `pid_def/save` and `POST /sd_card/copy` go through `atomic_file`, which takes an abort predicate (deadline 3 s from the start of the operation). It is checked per 2 KiB chunk, before the temp file is opened, after a failed write or fsync, and once more before the old file is touched. When it fires the temp file is removed, the destination stays as it was and the route answers 503 (it used to be 500). A timeout counts for the health trip above.
- Every change of mount state (mount, removal, unmount, unavailable) is broadcast as WebSocket frame `0x06`, and the frame is repeated at 1 Hz with the other status frames (`api.md`).
- The card stays mounted while the device is in the sleep state (`power.md`). It is not deinitialized before sleep.

## Flash storage: /defaults and /userdata
Two LittleFS partitions beside the web bundle slots (`partitions.csv`, `ota.md`), mounted by the `FLASH_FILESYSTEM` startup step and never unmounted (retained, `decisions.md` 2026-12-04).
- `/defaults` (`defaults`, 1 MB, read-only): built by CMake from `sw/firmware/default_storage/` (`dtcs.bin`, `pid_def.json`, `obd2_standard.json` placeholder) and rewritten by every full flash. Not writable at runtime.
- `/userdata` (`userdata`, 1 MB, read-write): PID JSON files, made by save-as (`api.md`, `POST /pid_def/save`) or by `PUT /pid_files/userdata/<name>`; at most 32, read and delete through `/pid_files/…` (the active file cannot be deleted). Also `/userdata/ui/dashboards.json`, the dashboards layout document (`GET`/`PUT /dashboards`, at most 64 KiB, at least 8 KiB of flash kept free); `/userdata/ui` is a subfolder, so the flat PID file listing never shows it. Formatted on its first mount (an erased partition); the build never flashes it, so normal flashes keep it. A failed mount disables only that feature.
- A failed `/defaults` mount leaves no default PIDs and no DTC text from flash; the rest runs.

## DTC description database
- Files: the `dtc_desc_path` file (`/sdcard/config/dtcs.bin` by default, `DTC_DESC_DB_PATH`) is tried first, then the built-in `/defaults/dtcs.bin`. A missing or unreadable override falls through to the built-in copy.
- Settings > Storage: the DTC row shows the source (Built-in or the path). Use built-in saves `dtc_desc_path` = `/defaults/dtcs.bin` and keeps any card file. In Browse files, Use as DTC file on a selected `.bin` saves its `/sdcard/…` path. Path changes apply after a restart.
- Format (version 1): fixed 128-byte records. Record 0 is the header, records 1..count are the codes. Multi-byte numbers are little-endian. There is no CRC (decided for DTC-BIN.1): the size check catches truncation, and a flipped byte only spoils one description.

Header (record 0):

| Offset | Size | Content |
|---|---|---|
| 0 | 4 | Magic `#DTC` (ASCII). `#` sorts before every code letter, so the header is never matched as a code |
| 4 | 1 | Format version, `1` |
| 5 | 1 | `0` |
| 6 | 2 | Record size, u16, `128` |
| 8 | 4 | Record count after the header, u32, 1 to 16384 |
| 12 | 116 | Reserved, written as zero, ignored on read |

Code record (records 1..count):

| Offset | Size | Content |
|---|---|---|
| 0 | 6 | DTC code as ASCII, 5 characters (`P0301`) padded with NUL to 6 bytes |
| 6 | 122 | Description, printable ASCII, padded with NUL |

- A file is valid only when the magic, version and record size match, the count is 1 to 16384, and the file size is exactly `128 × (1 + count)`. The size comes from `fstat`, and the check reads only the header. Files without the header (the format before DTC-BIN.1) are rejected. Logic: `main/include/dtc_db.hpp`, host test `test_dtc_db.cpp`.
- The cap of 16384 records (2 MB) bounds every lookup to 15 probes per code. Each seek stays inside a short FAT chain (fast seek is off), so no file can hold the SD lease for long.
- The records must be sorted by code, byte-wise ascending. An unsorted file gives wrong or missing descriptions, but the search stays bounded.
- Fallback: an override that is missing, busy, too small or too large, or has a bad header or a size mismatch, is skipped. The built-in `/defaults/dtcs.bin` answers instead, and the device logs a warning. `GET /api/v1/dtc/db` reports the reason (`api.md`).
- Lookup (`m_dtc_description_get` in `middleware.cpp`, `dtc_db::find`): binary search over records 1..count, comparing the first 5 bytes of each record to the requested code. Codes must be 5 characters, upper case, `[PBCU][0-3][0-9A-F]{3}`. Description bytes outside printable ASCII (0x20 to 0x7E) are returned as `?`, and the text ends at the first NUL. A code that is not in the file gives `"Description not found"`.
- Built by `sw/firmware/csv_to_bin.py` from `sw/firmware/obd-generic-dtc.csv` (two columns: code, description). The CSV holds the generic P0, B0, C0 and U0 code titles from OBDex (CC0-1.0, github.com/foerbsnavi/OBDex) and is regenerated with `python3 obdex_to_csv.py <dir with the *_enriched.yaml files>`. Manufacturer ranges (P1, B1, C1, U1 and so on) have no built-in text. Run it from `sw/firmware/` as `python3 csv_to_bin.py [csv] [out]`; the default output is `default_storage/dtcs.bin`. It rejects invalid or duplicate codes and more than 16384 rows, sorts by code, drops non-printable characters, cuts descriptions to 121 characters and writes the header. The built-in file has 5709 records (730880 bytes). To use your own, upload it to the card, for example with `PUT /api/v1/sd_card/file/config/dtcs.bin`.
- The file is read per request with a lock held for the whole lookup, so a lookup of 30 codes holds the SD mutex for the full time.

## VAG DTC text database (planned)
`/sdcard/vag/dtc.bin` — the VAG-code counterpart of the OBD database above, for the VAG
diagnostics stack (`requirements/vag_diag.md`, `requirements/uds.md`). Generated offline by
`~/dev/vcds/re/tools/rod_dtc_bin.py` from the private VCDS archive (vendor-derived text: the file
is personal-use, dropped onto the card by the user, never written by the firmware, never
committed). The firmware only streams it; the wire-code → key transform and lookup live in the
interpretation layer (`vag-interp` WASM), not in firmware code.

Format DTC1 v1 (as generated 2026-12-16: 34,716 direct IDs + 165 sub entries, 1,969,294 bytes):

- Header `<4sHHII>` little-endian: magic `DTC1`, header size 16, format version, record count,
  pool size in bytes.
- Rows sorted ascending by dictionary ID, binary-searched: `<IIBBH>` — u32 dictionary ID, u32
  pool offset, u8 text byte length (UTF-8, terminators excluded), u8 optional-literal byte
  length, u16 flags. The pool follows the last row; a text slice runs to the next offset or pool
  end.
- After the pool: u16 sub-entry count, then `<BH>` (u16 subtype key, u16 pool offset) pairs, then
  the sub-pool. Sub-entry IDs are `96000 + byte`, excluding dash placeholders. Never use a UDS
  status byte as the sub-index.
- Lookup input transforms (`~/dev/vcds/re/docs/RD_TTTEXT_Join.md` has the exact rules): legacy
  KWP path uses the 3-byte word directly except 0x4000–0x7FFF, which maps through the P/U bank
  conversion (+100000, `P%04d`/`%04x` banks, U banks OR 0xC000); the UDS path uses
  100000 + BE16 and tries `(word << 8) | byte2` first for 0x4000–0xBFFF. Family-specific
  overrides (per-family `[DTC]` ordinals into global RD rows) resolve via
  `re/tools/rod_family_dtc.py` and land in the per-ECU PID JSONs, not in this file.

## Fixed folders and the CAN rules file
The folders are fixed, not settings: `/config` (PID file, DTC bin, the legacy `/config/dashboards.json`), `/config/ui` (the optional dashboards override `dashboards.json`), `/config/send`, `/config/rules`, `/logs/trips`, `/logs/captures`. The frontend names them in `src/lib/sdPaths.ts`. Only the DTC file path (`dtc_desc_path`) and the dashboards file (`dashboards_path`: the flash default or an `/sdcard/` `.json` file; `GET /dashboards` falls back to flash when the card or file is missing) are settings. An older `/config/dashboards.json` is copied to flash by the frontend, not the firmware. Settings > Storage > Save to SD card writes the layout to `/config/ui/dashboards.json` (a subfolder, so the PID file listing never shows it) and then points `dashboards_path` at it; Use as dashboards file in Browse accepts only a valid dashboards document. The folders are created on first write, so Browse treats a missing one as empty.

`/config/rules/rules.json` holds the CAN page rules in the export format (`canRulesIo.ts`). The page writes it with the generic SD file routes after every change and reads it when the CAN page opens; it wins over the browser's localStorage copy, which is only a cache. When the file is missing, the browser's rules are copied to the card. The firmware never opens it.

## Saved send sequences
`/config/send/<name>.json`, one file per sequence, written and read by the CAN page's Send tab through the generic SD file routes (`api.md`). The firmware never opens them. `<name>` is `[A-Za-z0-9_-]{1,32}`; the page creates the folder on the first save and treats a missing folder as an empty list.

The content is the body of `POST /can/send` (plan):
```json
{"frames":[{"id":2015,"data":"02 01 0C"}],"period_ms":100,"repeat":0}
```
`frames` 1 to 32, `id` integer 0 to 2047, `data` 1 to 8 hex bytes, `period_ms` 10 to 3600000, `repeat` 0 to 65535 (0 = until stopped, absent = 1). The page checks every loaded file against these limits and refuses a bad one with a reason; files over 16 KB are not read. Export and Import on the same tab use the same JSON as a download or an upload.

## PID config file
JSON array, written as one line without whitespace by `save_pid_def_to_json`, with keys `id, mode, pid, length, name, unit, desc, formula, minV, maxV, priority, interval, color, icon`. Format and validation are in `pid-config.md`. The write is crash-safe (`atomic_file.hpp`): the data goes to `<path>.tmp`, is flushed and fsynced, then `<path>` is renamed to `<path>.bak`, the tmp file to `<path>`, and the bak file deleted. A failed write or rename keeps the previous file. After a power cut between the two renames `<path>` is missing for a moment: the next load (`atomic_file::recover`) restores it from `.tmp` (when `.bak` exists, which proves the tmp write had finished) or from `.bak`. A leftover `.tmp` or `.bak` next to the PID file is therefore normal after a power cut and can be deleted. Paths longer than 255 bytes are refused.

## Trip files (recorder)
Decision: `decisions.md`, 2026-10-24. Start, stop and list them over REST (`api.md`, Recorder).

**Names.** `/logs/trips/trip_NNNNNN.csv` and `trip_NNNNNN.json`, N a zero-padded 6-digit counter from 000001 to 999999. The recorder scans the folder once per boot for the highest number (CSV and JSON both count) and counts up from there. It never overwrites: if a file with the next number exists (card swapped), that number is skipped, and any other stat error refuses to record. If the folder holds 20000 or more entries the scan is capped and the recorder refuses to record (`ESP_ERR_INVALID_SIZE`) rather than risk reusing a number; when the counter passes 999999 it also refuses.

**CSV.** Header `t_ms,pid,value,valid`, then one row per PID update that passed the filter, LF line endings:
- `t_ms`: the update's receive time in ms since boot (32-bit, wraps after 49.7 days; a trip never spans a reboot).
- `pid`: the PID key in decimal, as in `pid_def.json` (`id`/`pid` of `GET /pid_def`). Names and units are in the sidecar.
- `value`: `%.8g` of the float. Empty when the PID is invalid, NaN or infinite. Eight significant digits keep a 32-bit float exact enough; exponent form starts at 1e8 (`123456780` is `1.2345678e+08`; `12345678` stays fixed).
- `valid`: `1`, or `0` with an empty value.
- A PID with a minimum spacing is thinned: an update less than that many ms after the last accepted one is not written. An update with the same `t_ms` as the last accepted one is dropped.
- The plot download (Download CSV in a telemetry plot, saved by the browser, not written to the card) uses the same four columns and value format, then `name,unit`. Its `t_ms` is the device ms since boot of each sample, the same clock as the trip column, so trip and plot rows line up. Rows are not thinned. It holds the samples in the plot's buffer for all the plot's PIDs, or only those in the visible window when zoomed. Its `name` and `unit` are quoted when needed and a leading `=`, `+`, `-` or `@` gets an apostrophe.

Rows are appended in batches (every 10 s or 8 KB, `kFlushMs` and `kBatchBytes` in `recorder_core.hpp`) with one open, write, `fsync` and close per batch. Recordings start at least 10 s apart (`kStartCooldownMs`) because rapid start/stop cycling wedged the V1_1 card. After a power cut up to about 10 s of rows are lost, and the last row can be cut short. The first file and its sidecar are created when the recording starts, before any row arrives; if that fails, `start` fails (503) and the state is `error`.

**Rotation.** A new file starts when the CSV would reach 8 MiB, when the definition (name, unit or formula; or its removal) of a selected PID changes (checked every 10 s), or after a write failure once the card works again. The old file gets a final sidecar where possible.

**Sidecar** `trip_NNNNNN.json`, written when the file is created (`"complete":false`) and rewritten when it is closed (`"complete":true`):
`{"version":1,"file","trip","fw","vin"?,"start_ms","end_ms","rows","dropped","complete","pids":[{"pid","name","unit","formula","min_interval_ms"}]}`. `rows` is the rows written to this file. `dropped` is cumulative for the recording run (queue overflow, a stuck card, a full line buffer), not per file. `vin` is present only when known. The PID table is the definitions at the time the file was opened. A trip file whose sidecar says `complete:false` ended in a power cut, a card removal, or a recorder that was stopped before the card came back.

**Card problems.** No card at start, or a card that cannot create the first file: `start` fails (503) and the state is `error` with `last_error`. Card removed or full while recording: the state becomes `error` with `last_error`, rows are buffered (8 KB) then dropped and counted, and the write is retried every 2 s; when it works again recording resumes in a new trip file. The recorder never stops the device or other features.

## 0-100 km/h runs (recorder)
Written by `Recorder` (`saveAccel`) into `/logs/trips/` next to the trips, when a run is `done` or aborted after the start (an abort before the start writes nothing; `api.md`, 0-100 km/h). A save needs a mounted card: without one the run is dropped and the REST/WebSocket state carries the error. The file is written once, at the end of the run, never during it.

**Names.** `perf_NNNNNN.csv` and `perf_NNNNNN.json`, own 6-digit counter 000001 to 999999, found by one scan per boot (CSV and JSON both count; a scan capped at 20000 entries refuses to save), never overwriting an existing file. The trip scan ignores these names and the perf scan ignores trips.

**CSV.** Header `t_ms,speed`, then one row per speed sample from the first moving sample: `t_ms` is ms since that sample (the first row is 0), `speed` is km/h with two decimals. At most 512 rows are kept (more are counted in `dropped_samples`).

**Sidecar.** `{"version":1,"kind":"perf","file","run","fw","status":"done"|"aborted","reason":null|"<abort reason>","result_ms":null|n,"target_kmh":100,"label":"OBD speed based","samples","dropped_samples","vin"?}`. `result_ms` is the interpolated 0-100 time and is `null` for an aborted run. The CSV is written first, so a CSV without a sidecar is a power cut between the two writes. `GET /recorder/trips` reads `result_ms` from this file (the first 512 bytes at most) for each listed run; no sidecar or an unparsable one reads as `null`. The whole listing (stats and sidecar reads) has a 1.5 s budget and stops at the first SD timeout or I/O error; the list is then partial and `truncated`.

**Float format caveat.** The firmware links Picolibc. The CSV relies on its `snprintf` handling `%.8g` for floats. This is verified under glibc on the host only; check a real trip file on the device after a firmware or toolchain change.

## CAN captures (raw stream)
Decision: `decisions.md`, UI3e-D4. Start, stop, list, download and delete over REST (`api.md`, CAN view mode, Capture).

**Names.** `/logs/captures/cap_NNNNNN.csv`, N a zero-padded 6-digit counter from 000001 to 999999. Each start scans the folder for the highest number and takes the next; it never overwrites (an existing file with that name refuses the start). A folder with 2000 or more entries refuses a new capture, and so does a counter past 999999. Only names of exactly this shape are accepted from a URL, so a path never reaches the card from a request.

**CSV.** Header `t_us,id,ext,rtr,dir,dlc,data`, then one row per frame, LF line endings:
- `t_us`: microseconds since the first frame of this capture (decimal; the 32-bit device clock of the stream is unwrapped). A TX frame's time is the TX-done time, so it can be a few microseconds before the RX frame written just before it.
- `id`: upper-case hex without prefix, 3 digits for a standard frame and 8 for an extended one.
- `ext`, `rtr`: `1` or `0`.
- `dir`: `RX` or `TX`.
- `dlc`: data bytes, 0 to 8 (0 for a remote frame).
- `data`: the bytes as contiguous upper-case hex, empty for 0 bytes.
Example: `250,7DF,0,0,TX,3,02010C`.

**Writing.** Rows go from the stream's drain task into a 6 KiB queue and a 4 KiB buffer, and the capture task appends them with one open, write, `fsync` and close per flush (2 KiB or 1 s). After a power cut up to about 1 s of rows is lost and the last row can be cut short. A full queue drops the whole batch and counts the rows (`dropped`). The file ends at 8 MiB (`kMaxFileBytes`), cut at a row boundary, with `ended:"limit"`.

**Card problems.** No card (not mounted or marked unavailable) ends the capture with `ended:"error"`, `NO_SD`; a full card or a failed write ends it with `SD_ERROR`. Rows not yet written are lost. A card removed mid-capture is the same. A busy lease (a download or upload holds it past the 1 s wait) does not end the capture: the 4 KiB buffer keeps its rows and every flush tries again; while it stays full the 6 KiB queue fills and whole batches are dropped and counted in `dropped`. On stop the final flush tries the lease 3 times, then gives up the unwritten rows.

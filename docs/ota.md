# OTA updates

Requirements: OTA-1, 4, 5, 6, 8, 10, 11, UI-OTA-*. D9 = C (web bundle in two slots, see below). D8 (signing) and the supply voltage check are deferred (`decisions.md`). Routes: `api.md`, OTA.

## Partition layout
`sw/firmware/partitions.csv` is the one layout for every board: 16 MB flash on HW v1.x (checked on the board with `esptool flash_id`) and HW v2 (ESP32-S3-MINI-1U-N16R2). `sdkconfig.defaults` selects it and the v2 overlay does not change it. The `coredump` partition is 256K; a typical ELF dump is about 50 KB (decisions.md, R6). No factory partition; the bootloader falls back between `ota_0` and `ota_1`. App at R5 (2026-10-11): 1205600 B with `COMPILER_OPTIMIZATION_PERF` (1101328 B with SIZE), 57% of a 2M slot. `tools/size-gate.sh` (run by `tools/ci.sh`) fails when the app exceeds the `ota_0` slot of the build in use and warns at 90%; `SIZE_GATE_LIMIT=<bytes>` overrides the slot size to test the gate.

| Name | Type | Subtype | Offset | Size | Notes |
|---|---|---|---|---|---|
| nvs | data | nvs | 0x9000 | 24K | |
| otadata | data | ota | 0xf000 | 8K | |
| phy_init | data | phy | 0x11000 | 4K | |
| ota_0 | app | ota_0 | 0x20000 | 2M | |
| ota_1 | app | ota_1 | 0x220000 | 2M | |
| coredump | data | coredump | 0x520000 | 256K | ELF format; a dump is about 50 KB |
| defaults | data | spiffs | 0x560000 | 1M | Read-only LittleFS image from `default_storage/` (DTC bin, default PID JSON). Built by CMake, flashed with the app, rewritten by every full flash. Whether OTA updates it is D9, like `www` |
| userdata | data | spiffs | 0x660000 | 1M | Writable LittleFS (saved PID JSON copies). Formatted on its first mount; no image, so a normal flash keeps it |
| www_0 | data | 0x40 | 0x760000 | 1M | Web bundle slot (raw, see below). Flashed with sequence 1 by every full flash |
| www_1 | data | 0x40 | 0x860000 | 1M | Web bundle slot. A full flash writes one erased sector to it, so a bundle from an earlier web update cannot outrank the fresh one |

0x420000 to 0x520000 (the old single `www` LittleFS, replaced by the two slots) and 0x960000 to 0x1000000 are unallocated. Changing the table moves partitions: reflash everything. `nvs` keeps its offset. A normal `idf.py flash` rewrites `www_0`, `www_1` and `defaults` and leaves `userdata` and `nvs` alone. A device flashed with an earlier table needs one full reflash (bootloader with rollback enabled, and the table changed: `www` is gone, `www_0` and `www_1` are new). Erasing the flash also erases `userdata` and NVS, so the saved PID files and the stored `pid_def_path` go.

## Component `components/ota` (OTA-10)
A reusable ESP-IDF component, namespace `ota`. It depends on ESP-IDF only (`app_update`, `esp_partition`, `esp_http_server`, `esp_timer`), never on `main/`, the supervisor, auth, settings or the recorder. Another project with only a Wi-Fi component and an HTTP server can use it for firmware OTA alone.
- Pure core, host-tested (`include/ota_image.hpp`, `include/ota_core.hpp`, `test_ota_core.cpp`): firmware image head check, web bundle header, slot choice, the receive loop with stall/total timeouts, single-flight gate, error and status JSON. Flash, network and clock are function pointers, so the tests fake them.
- Thin ESP wrapper (`ota.cpp`, `include/ota.hpp`): `esp_ota_*` and `esp_partition_*` as those operations, the three handlers, `registerRoutes()` for a plain `esp_http_server`, `markValid()`, `rollback()`, `pendingVerify()`.
- Injected through `ota::Config`: `authorize(req, ctx)` (required; init refuses a Config without it, so no route is open by omission), `mayStart(ctx, &why)`, `onBegin`/`onEnd` (sleep hold), `verify(ctx, info, &why)` (downgrade or other policy on the image head, before anything is erased), `reboot`, `routePrefix` (default `/api/v1/ota`), `projectName`, `fwApi`, `wwwPartitionPrefix` (empty: no web part), `maxImage`, `bufferSize`, `idleTimeoutMs`, `totalTimeoutMs`. Defaults come from `Kconfig` (`OTA_*`).
- Checks before the first erase: Content-Length present and within the inactive slot, `application/octet-stream`, image magic, app descriptor magic, `project_name`, chip id, `verify`. After the last byte: `esp_ota_end` (checksum, hash), then `esp_ota_set_boot_partition`. Any failure calls `esp_ota_abort` and leaves the running image and the boot partition alone (OTA-8).
- One update at a time (a second gets 409 `OTA_BUSY`). One receive buffer is allocated per update and freed at its end; the receive loop allocates nothing. A client that sends nothing for 15 s gets 408, an update over 5 min gets 408, a dropped connection aborts quietly. The restart runs from its own task about 1 s after the reply, never from the handler.
- Signing (D8) is deferred: there is no secure boot. `verify` is the hook where a signature or version policy goes later. The voltage check of OTA-6 is postponed with the supply-sense work: `mayStart` is the place for it.
- `deinit()` returns `ESP_ERR_INVALID_STATE` while an update runs; otherwise the component holds nothing but its configuration (no task, ISR or open handle between updates), so init/deinit cycles leak nothing.

## Update flow
1. `POST /api/v1/ota/firmware` (gated, raw image). Safe to start (OTA-6): `ota_policy::refusal` allows it only when no trip is recording or stopping and the supervisor is NOT_CONNECTED or RUNNING; otherwise 409 `OTA_REFUSED`. The voltage check is postponed (`decisions.md`). Admission takes the OTA sleep hold (`power.md`).
2. The first 288 bytes are checked before anything is erased: image and app descriptor magic, project name, chip id, then `ota_policy::verdict` (downgrade: only dotted release versions are ordered, see below). Then `esp_ota_begin` erases only the announced size of the inactive slot, and the body is written in sequence with `esp_ota_write`.
3. `esp_ota_end` verifies the image, `esp_ota_set_boot_partition` selects it, the reply `202` goes out and, about 1 s later, the supervisor restarts the device (`ota_reboot` task). Any failure before that aborts the write and leaves the running image and the boot partition untouched (OTA-8); the client gets the error JSON (`api.md`) and `GET /ota/status` keeps `state:"error"` and the `error` code until the next attempt.
4. The new image boots in pending-verify state (`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`) and runs the self-test below. If it fails, or the device resets before it passes, the bootloader returns to the previous image (OTA-4).
HTTPS download through the modem (OTA-2, v2) is not part of this work; `components/ota` takes the same image through its core when that arrives.

## Self-test
`runOtaSelfTest()` in `main.cpp` runs only when `ota::pendingVerify()` is true (after an update; a normal serial flash is not pending). It holds the device awake and polls every 500 ms (`ota_policy::selfTest`, host-tested):
- Pass: supervisor state NOT_CONNECTED or RUNNING (start-up finished, no car needed), component WEBSERVER ACTIVE, component CAN ACTIVE and `ota::running()` (an image whose updater did not start cannot take the next update). Then `ota::markValid()` (`esp_ota_mark_app_valid_cancel_rollback`).
- Fail: supervisor state ERROR, or no pass within 90 s. Then `ota::rollback()` (`esp_ota_mark_app_invalid_rollback_and_reboot`). If that cannot run (no earlier image), the image is kept and marked valid, and the error is logged.
SD card, Wi-Fi station link and the OBD2 bus are not part of the test: a missing card or an unplugged car must not undo an update.

## Web bundle (D9 = C, OTA-7, OTA-11)
The UI is not a file system. `tools/make_web_bundle.py` wraps `sw/frontend/dist/index.html.gz` into a bundle: a 64-byte header (layout in `api.md`, OTA) and the gzip payload. It lives in one of two slots, `www_0` and `www_1`.
- **Serving:** the active slot is the valid one with the highest sequence number (equal numbers: slot 0). Valid means: header parses, sequence committed (not `0xFFFFFFFF`), project name equals the firmware's, the bundle's firmware API level is not above the running firmware's, the payload fits the slot, and the payload CRC32 matches. The check runs when the web server starts and again after a web update. A newer slot that fails any check never hides a valid older one.
- **Update:** `POST /ota/www` checks the header before erasing (magic, format, project, API level, `Content-Length` = 64 + payload length, size), erases the inactive slot, writes header and payload with the sequence word still erased, compares the CRC32 of the received payload, then writes the sequence word (active sequence + 1) as the last flash write and re-reads the whole slot to confirm it validates. Until that last write the old slot keeps serving, so power loss at any point leaves the old UI (a slot without a sequence is a torn slot and is ignored). A failed update leaves the slot torn: `error` in `GET /ota/status`, old UI still served.
- **Matching firmware (OTA-7):** the bundle names the firmware API level it needs (`API_VERSION` in `utilities.h`, read by the build). A firmware that is older than that refuses the bundle (422 `OTA_INCOMPATIBLE`) and, after a firmware rollback, ignores an already stored bundle that needs more than it offers and serves the older slot. A newer firmware keeps serving an older bundle whose level it still honours (the REST API is additive within a level, `api.md`, Versioning). The UI shows both versions: firmware `app_version` from `GET /system`, web `web_version` from `GET /ota/status`.
- **Sequence:** 32 bits, one per web update; at `0xFFFFFFFE` the device refuses further web updates (`OTA_FLASH_FAILED`) until a full flash resets the counter.
- **Serving cost:** `index_handler` reads the slot in 1 KB chunks (`esp_partition_read`), so it needs no mapping window and no heap. A second web update while a page is still being read would erase the slot being read; the browser sees a truncated page and reloads.
- **Optional:** the component runs without the web part when `OTA_WWW_PARTITION_PREFIX` is empty (a project with only a firmware slot): `POST /ota/www` answers 404, `web_version` is null.
- **Flashing:** `idf.py flash` writes `build/www_0.bin` (sequence 1) and `build/www_1.bin` (one erased sector) next to the app. Sequence 1 on `www_0` and an erased `www_1` always give the freshly built UI, whatever earlier web updates left behind.

## Behaviour worth knowing
- **Downgrade rule:** `ota_policy::compareVersions` orders `MAJOR.MINOR[.PATCH]` (leading `v` and a `-`/`+` suffix are ignored) and only when each number ends at `.`, `-`, `+` or the end of the text. A git short hash (`192d51d`), an undotted number or `dev` is not a version and is never refused as a downgrade. The app descriptor version of an untagged build is such a hash, so a real downgrade check needs tagged versions (`git describe` giving `v1.2.4-...`) in `PROJECT_VER`; that is not set up yet.
- **After a good update** the single-flight gate stays taken and the status stays `rebooting` until the restart: a second `POST` gets 409 `OTA_BUSY` and cannot erase the slot that was just committed. The restart runs from the `ota_reboot` task; if that task cannot be created it runs from the handler after the reply, so the sleep hold never outlives a failed restart. The restart waits (at most 30 min) while `mayStart` says no, so a trip that started during the upload is finished first; the new image is already the boot image.
- **Before init** (web server not up yet) every OTA route answers 503 `OTA_UNAVAILABLE`.
- **Dev bypass builds** (`CONFIG_SNIFFER_AUTH_DEV_BYPASS`, `sdkconfig.dev`): the component is not started, so all three routes answer 503. Every gated route is open in those builds and nobody may write flash through them.

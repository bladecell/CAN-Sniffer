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
| www | data | spiffs | 0x420000 | 1M | Frontend, LittleFS, flashed with the app image build. Whether OTA also updates it is D9 |
| coredump | data | coredump | 0x520000 | 256K | ELF format; a dump is about 50 KB |
| defaults | data | spiffs | 0x560000 | 1M | Read-only LittleFS image from `default_storage/` (DTC bin, default PID JSON). Built by CMake, flashed with the app, rewritten by every full flash. Whether OTA updates it is D9, like `www` |
| userdata | data | spiffs | 0x660000 | 1M | Writable LittleFS (saved PID JSON copies). Formatted on its first mount; no image, so a normal flash keeps it |

0x760000 to 0x1000000 is unallocated. Changing the table moves partitions: reflash everything. `nvs` keeps its offset. A normal `idf.py flash` rewrites `www` and `defaults` and leaves `userdata` and `nvs` alone. A device flashed with an earlier table needs one full reflash (the table moved: `defaults` and `userdata` are new). Erasing the flash also erases `userdata` and NVS, so the saved PID files and the stored `pid_def_path` go.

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
2. The first 288 bytes are checked before anything is erased: image and app descriptor magic, project name, chip id, then `ota_policy::verdict` (downgrade). Then `esp_ota_begin` erases only the announced size of the inactive slot, and the body is written in sequence with `esp_ota_write`.
3. `esp_ota_end` verifies the image, `esp_ota_set_boot_partition` selects it, the reply `202` goes out and, about 1 s later, the supervisor restarts the device (`ota_reboot` task). Any failure before that aborts the write and leaves the running image and the boot partition untouched (OTA-8); the client gets the error JSON (`api.md`) and `GET /ota/status` keeps `state:"error"` and the `error` code until the next attempt.
4. The new image boots in pending-verify state (`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`) and runs the self-test below. If it fails, or the device resets before it passes, the bootloader returns to the previous image (OTA-4).
HTTPS download through the modem (OTA-2, v2) is not part of this work; `components/ota` takes the same image through its core when that arrives.

## Self-test
`runOtaSelfTest()` in `main.cpp` runs only when `ota::pendingVerify()` is true (after an update; a normal serial flash is not pending). It holds the device awake and polls every 500 ms (`ota_policy::selfTest`, host-tested):
- Pass: supervisor state NOT_CONNECTED or RUNNING (start-up finished, no car needed), component WEBSERVER ACTIVE and component CAN ACTIVE. Then `ota::markValid()` (`esp_ota_mark_app_valid_cancel_rollback`).
- Fail: supervisor state ERROR, or no pass within 90 s. Then `ota::rollback()` (`esp_ota_mark_app_invalid_rollback_and_reboot`). If that cannot run (no earlier image), the image is kept and marked valid, and the error is logged.
SD card, Wi-Fi station link and the OBD2 bus are not part of the test: a missing card or an unplugged car must not undo an update.

## Frontend versioning
TODO (OTA-C4).

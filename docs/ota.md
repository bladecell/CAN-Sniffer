# OTA updates (planned)

Requirements: OTA-1…9, UI-OTA-1/2. Open decisions: D8 (signing), D9 (server, trigger, frontend packaging).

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

## Update flow
1. Check that it's safe: no trip recording, supply voltage above TODO V, sleep blocked (OTA-6).
2. Receive the image: web upload (v1.2) or HTTPS download through the modem (v2).
3. Write it to the inactive slot with `esp_ota_*` and verify it: project name, chip, version, signature (OTA-5).
4. Set the boot partition and reboot.
5. The new image boots in pending-verify state. It runs the self-test, then calls `esp_ota_mark_app_valid_cancel_rollback()`. If the self-test fails or the device resets first, the bootloader rolls back (OTA-4). Needs `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`.

## Self-test
TODO: what has to pass before the image is marked valid (e.g. supervisor init done, web server up, CAN driver started).

## Frontend versioning
TODO (D9).

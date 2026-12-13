# Hardware

Pick the board in menuconfig (`CAN Sniffer` > `Hardware revision`) or in `sdkconfig.defaults`: `CONFIG_SNIFFER_HW_REV_V1_1`, `CONFIG_SNIFFER_HW_REV_V1_2` (default, the current board) or `CONFIG_SNIFFER_HW_REV_V2`. `sw/firmware/main/include/utilities.h` maps the choice to a pin set. v1.1 and v1.2 differ only in a few pin assignments, so the same firmware runs on both once the choice matches the board. To flash a v1.1 board, build with the tracked overlay `sdkconfig.defaults.v1_1` in its own build dir, which leaves the default build and `sdkconfig` alone: `idf.py -C sw/firmware -B build_v11 -D SDKCONFIG=build_v11/sdkconfig -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.defaults.v1_1" -p /dev/ttyACM0 flash`. For any other private override, put it in an untracked file and list it after the overlays. A v1.1 board running the V1_2 build reads the wrong card-detect pin and reports "SD Card removed". v2 has no pin set yet: selecting it stops the build with `#error`.

## Selecting v2
`sw/firmware/sdkconfig.defaults.v2` is an overlay on `sdkconfig.defaults` (the v1 values stay the default): V2 revision, quad PSRAM at 80 MHz. Flash (16 MB) and `partitions.csv` come from `sdkconfig.defaults`, the same table as v1. Build it in its own build dir with its own sdkconfig so the tracked `sdkconfig` is untouched: `idf.py -C sw/firmware -B build_v2 -D SDKCONFIG=build_v2/sdkconfig -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.defaults.v2" build`. Until the v2 pin map exists this stops at the V2 `#error`. For a size estimate, swap `CONFIG_SNIFFER_HW_REV_V2=y` for `CONFIG_SNIFFER_HW_REV_V1_2=y` in an untracked copy of the overlay. The firmware runs without PSRAM (`CONFIG_SPIRAM_IGNORE_NOTFOUND`).

## Revisions
| Feature | v1.2 | v2 |
|---|---|---|
| ESP32-S3 | ✓ | ✓ |
| CAN transceiver (SN65HVD233, receiver stays active in standby) | ✓ | ✓ |
| SD card | ✓ | ✓ |
| IMU (motion wake) | ✓ | ✓ |
| Ignition sense (optocoupler, OBD pin 1, VAG) | – | ✓ |
| LTE modem with GNSS (UART, AT) | – | ✓ |
| PSRAM | 8 MB octal (seen in the boot log) | 2 MB quad (ESP32-S3-MINI-1U-N16R2) |
| Flash size | 16 MB (`esptool flash_id`) | 16 MB (N16R2) |

## Pinout v1.2
| Signal | GPIO | Notes |
|---|---|---|
| CAN TX | 5 | |
| CAN RX | 4 | |
| CAN RS (transceiver slope/standby) | 6 | v1.1: 7 |
| CAN loopback (LBK) | 7 | v1.1: 6 |
| SD (SDMMC slot 1, 1-bit, 20 MHz) | DAT0 12, CMD 10, CLK 11 (no CS: SDMMC has none; D1 to D3 unused) | v1.1: DAT0 10, CMD 12, CLK 11 |
| SD detect | 13 | v1.1: 9 |
| LED | 47 | |
| BOOT button | 0 | Strapping pin (low at reset = download mode), so firmware only reads it: input with pull-up, interrupt on both edges, debounced 30 ms. Use: a press after a PIN was posted confirms the claim (`api.md`, Authentication), hold 10 s = PIN recovery (`api.md`, Authentication). Same pin on v1.1 and v1.2; v2 map not defined yet |
| IMU (I²C / SPI) | TODO | |
| IMU interrupt | TODO | must be an RTC GPIO for deep-sleep wake |
| OBD voltage sense (ADC) | TODO | divider ratio: TODO |

## Pinout v2
_To be added._

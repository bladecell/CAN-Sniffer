#!/usr/bin/env python3
"""Wraps the gzipped frontend into a web bundle for the ota component: a 64-byte header plus the payload.

Layout (little-endian, docs/api.md OTA): magic "CWWB", format u16 = 1, reserved u16, payload length u32, CRC32 of the payload
u32, project[24], version[16], required firmware API level u16, reserved u16, sequence u32. The sequence is left at
0xFFFFFFFF: the device writes it last, after the CRC check, so a half-written slot is never served. `--seq N` writes it here
instead, for the image the build flashes next to the firmware (the first bundle, sequence 1). `blank` makes the 4 KiB erased
sector the build flashes over the other slot, so a bundle left there by an earlier web update cannot outrank a fresh flash.
Parsed by components/ota/include/ota_image.hpp (parseWebHeader).
"""
import argparse
import re
import struct
import sys
import zlib

MAGIC = b"CWWB"
FORMAT = 1
PROJECT_LEN = 24
VERSION_LEN = 16
SEQ_UNSET = 0xFFFFFFFF


def build(payload: bytes, project: str, version: str, fw_api: int, seq: int | None = None) -> bytes:
    if not payload:
        raise ValueError("empty payload")
    if not project or len(project.encode()) >= PROJECT_LEN:
        raise ValueError(f"project must be 1..{PROJECT_LEN - 1} bytes")
    if not re.fullmatch(r"[A-Za-z0-9._+-]{1,%d}" % (VERSION_LEN - 1), version):
        raise ValueError(f"version must be 1..{VERSION_LEN - 1} characters of A-Za-z0-9._+-")
    if not 0 <= fw_api <= 0xFFFF:
        raise ValueError("fw-api must fit 16 bits")
    if seq is not None and not 1 <= seq < SEQ_UNSET:
        raise ValueError("seq must be 1..4294967294 (4294967295 is the unset marker)")
    header = (
        MAGIC
        + struct.pack("<HHII", FORMAT, 0, len(payload), zlib.crc32(payload) & 0xFFFFFFFF)
        + project.encode().ljust(PROJECT_LEN, b"\0")
        + version.encode().ljust(VERSION_LEN, b"\0")
        + struct.pack("<HHI", fw_api, 0, SEQ_UNSET if seq is None else seq)
    )
    assert len(header) == 64
    return header + payload


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("bundle", help="wrap a gzipped frontend")
    b.add_argument("input", help="gzipped frontend, e.g. sw/frontend/dist/index.html.gz")
    b.add_argument("output")
    b.add_argument("--project", required=True, help="firmware project name; the device refuses a bundle for another project")
    b.add_argument("--version", required=True, help="web version text shown in the UI")
    b.add_argument("--fw-api", type=int, required=True, help="firmware API level the bundle needs")
    b.add_argument("--seq", type=int, default=None, help="committed sequence number (default: unset, the device assigns it)")
    k = sub.add_parser("blank", help="4 KiB of erased flash")
    k.add_argument("output")
    a = ap.parse_args()
    try:
        if a.cmd == "blank":
            out = b"\xff" * 4096
        else:
            with open(a.input, "rb") as f:
                payload = f.read()
            out = build(payload, a.project, a.version, a.fw_api, a.seq)
        with open(a.output, "wb") as f:
            f.write(out)
    except (OSError, ValueError) as e:
        print(f"make_web_bundle: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

"""Web bundle format (docs/api.md, OTA): the header written by make_web_bundle.py must be the one components/ota parses."""
import importlib.util
import os
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
TOOL = os.path.join(HERE, "make_web_bundle.py")

# Same bytes as test_web_header_tool_output in test_ota_core.cpp (project can_sniffer, version 1.2.3, API 3, payload "123456789").
GOLDEN_HEADER_HEX = (
    "43575742" "0100" "0000" "09000000" "2639f4cb"
    "63616e5f736e6966666572" + "00" * 13  # project "can_sniffer", NUL padded to 24
    + "312e322e33" + "00" * 11  # version "1.2.3", NUL padded to 16
    + "0300" "0000" "ffffffff"
)


def run(payload: bytes, *args: str) -> bytes:
    with tempfile.TemporaryDirectory() as d:
        src, dst = os.path.join(d, "in.gz"), os.path.join(d, "out.bin")
        with open(src, "wb") as f:
            f.write(payload)
        subprocess.run([sys.executable, "-I", TOOL, "bundle", src, dst, *args], check=True, capture_output=True)
        with open(dst, "rb") as f:
            return f.read()


class MakeWebBundle(unittest.TestCase):
    def test_header_layout(self):
        payload = b"123456789"
        out = run(payload, "--project", "can_sniffer", "--version", "1.2.3", "--fw-api", "3")
        self.assertEqual(len(out), 64 + len(payload))
        self.assertEqual(out[:4], b"CWWB")
        fmt, rsv, length, crc = struct.unpack("<HHII", out[4:16])
        self.assertEqual((fmt, rsv, length), (1, 0, 9))
        self.assertEqual(crc, 0xCBF43926)  # CRC-32 check value of "123456789"
        self.assertEqual(out[16:40].rstrip(b"\0"), b"can_sniffer")
        self.assertEqual(out[40:56].rstrip(b"\0"), b"1.2.3")
        api, rsv2, seq = struct.unpack("<HHI", out[56:64])
        self.assertEqual((api, rsv2, seq), (3, 0, 0xFFFFFFFF))  # sequence left erased: the device writes it last
        self.assertEqual(out[64:], payload)

    def test_golden_header_bytes(self):
        out = run(b"123456789", "--project", "can_sniffer", "--version", "1.2.3", "--fw-api", "3")
        self.assertEqual(out[:64].hex(), GOLDEN_HEADER_HEX)

    def test_crc_matches_zlib(self):
        payload = bytes(range(256)) * 20
        out = run(payload, "--project", "p", "--version", "0.0.1", "--fw-api", "1")
        self.assertEqual(struct.unpack("<I", out[12:16])[0], zlib.crc32(payload) & 0xFFFFFFFF)

    def test_rejects_bad_inputs(self):
        for args in (
            ["--project", "x" * 24, "--version", "1", "--fw-api", "1"],
            ["--project", "p", "--version", "1.0 beta", "--fw-api", "1"],
            ["--project", "p", "--version", "v" * 16, "--fw-api", "1"],
            ["--project", "p", "--version", "1", "--fw-api", "70000"],
            ["--project", "", "--version", "1", "--fw-api", "1"],
        ):
            with self.assertRaises(subprocess.CalledProcessError, msg=str(args)):
                run(b"data", *args)

    def test_seq_option_writes_the_sequence_word(self):
        out = run(b"abc", "--project", "p", "--version", "1", "--fw-api", "1", "--seq", "1")
        self.assertEqual(struct.unpack("<I", out[60:64])[0], 1)
        for bad in ("0", "4294967295", "-3"):
            with self.assertRaises(subprocess.CalledProcessError, msg=bad):
                run(b"abc", "--project", "p", "--version", "1", "--fw-api", "1", "--seq", bad)

    def test_blank_is_one_erased_sector(self):
        with tempfile.TemporaryDirectory() as d:
            dst = os.path.join(d, "b.bin")
            subprocess.run([sys.executable, "-I", TOOL, "blank", dst], check=True, capture_output=True)
            with open(dst, "rb") as f:
                self.assertEqual(f.read(), b"\xff" * 4096)

    def test_rejects_empty_payload(self):
        with self.assertRaises(subprocess.CalledProcessError):
            run(b"", "--project", "p", "--version", "1", "--fw-api", "1")


if __name__ == "__main__":
    unittest.main()

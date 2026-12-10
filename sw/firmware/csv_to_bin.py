"""Builds the DTC description file (docs/sd-card.md) from a two-column CSV: code, description.

Usage, from sw/firmware/:  python3 csv_to_bin.py [obd-trouble-codes.csv] [default_storage/dtcs.bin]
"""
import csv
import re
import struct
import sys

RECORD_SIZE = 128
CODE_SIZE = 6
DESC_SIZE = RECORD_SIZE - CODE_SIZE
MAX_RECORDS = 16384
VERSION = 1
CODE_RE = re.compile(r'[PBCU][0-3][0-9A-F]{3}')

src = sys.argv[1] if len(sys.argv) > 1 else 'obd-trouble-codes.csv'
dst = sys.argv[2] if len(sys.argv) > 2 else 'default_storage/dtcs.bin'

with open(src, mode='r', encoding='utf-8') as f:
    rows = [(r[0].strip(), r[1].strip()) for r in csv.reader(f) if len(r) >= 2]

bad = [code for code, _ in rows if not CODE_RE.fullmatch(code)]
if bad:
    sys.exit(f'Invalid codes (need [PBCU][0-3][0-9A-F]{{3}}): {bad[:10]}')
rows.sort(key=lambda r: r[0])
dupes = sorted({a for (a, _), (b, _) in zip(rows, rows[1:]) if a == b})
if dupes:
    sys.exit(f'Duplicate codes: {dupes[:10]}')
if not 1 <= len(rows) <= MAX_RECORDS:
    sys.exit(f'Need 1 to {MAX_RECORDS} codes, got {len(rows)}')


def printable(text):
    return ''.join(c for c in text if 0x20 <= ord(c) <= 0x7E).encode('ascii')


header = b'#DTC' + struct.pack('<BBHI', VERSION, 0, RECORD_SIZE, len(rows))
with open(dst, mode='wb') as out:
    out.write(header.ljust(RECORD_SIZE, b'\0'))
    for code, desc in rows:
        out.write(code.encode('ascii').ljust(CODE_SIZE, b'\0') + printable(desc)[:DESC_SIZE - 1].ljust(DESC_SIZE, b'\0'))
    size = out.tell()

print(f'Packed {len(rows)} DTCs into {dst} ({size} bytes).')

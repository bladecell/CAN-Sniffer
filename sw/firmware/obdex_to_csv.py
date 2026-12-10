"""Builds obd-generic-dtc.csv (code, title) from the OBDex generic DTC data (CC0-1.0, github.com/foerbsnavi/OBDex).

Usage, from sw/firmware/:  python3 obdex_to_csv.py <dir with P0xxx/B0xxx/C0xxx/U0xxx_enriched.yaml> [obd-generic-dtc.csv]
Then run csv_to_bin.py on the result. Needs PyYAML.
"""
import csv
import sys

import yaml

FAMILIES = ('P0', 'B0', 'C0', 'U0')
ASCII = str.maketrans({'–': '-', '—': '-', '‘': "'", '’': "'", '“': '"', '”': '"', '°': ' deg'})

src = sys.argv[1]
dst = sys.argv[2] if len(sys.argv) > 2 else 'obd-generic-dtc.csv'
loader = getattr(yaml, 'CSafeLoader', yaml.SafeLoader)

rows = []
for family in FAMILIES:
    with open(f'{src}/{family}xxx_enriched.yaml', encoding='utf-8') as f:
        rows += [(e['code'], ' '.join(e['title']['en'].translate(ASCII).split())) for e in yaml.load(f, Loader=loader)]

with open(dst, 'w', encoding='utf-8', newline='') as f:
    csv.writer(f, quoting=csv.QUOTE_ALL, lineterminator='\n').writerows(sorted(rows))
print(f'Wrote {len(rows)} DTCs to {dst}.')

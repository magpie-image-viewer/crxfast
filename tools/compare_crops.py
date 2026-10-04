#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-2.1-only
"""Compares two directories of .crop dumps written by `crxbench dump` (or by a reference decoder
that writes the same format): int32 hdr[11], then the uint16 window, then the uint16 optical-black
strip. Prints the number of files, pixels and mismatching pixels.

    python tools/compare_crops.py REF_DIR TEST_DIR
"""

import sys, os, struct
import numpy as np

a, b = sys.argv[1], sys.argv[2]
files = sorted(f for f in os.listdir(a) if f.endswith('.crop'))
nfiles = 0
nbad = 0
npix = 0
nmis = 0
hdrbad = 0
missing = 0
for f in files:
    pa, pb = os.path.join(a, f), os.path.join(b, f)
    if not os.path.exists(pb):
        missing += 1
        print('MISSING', f)
        continue
    da, db = open(pa, 'rb').read(), open(pb, 'rb').read()
    nfiles += 1
    if da[:44] != db[:44] or len(da) != len(db):
        hdrbad += 1
        print('HEADER/SIZE differs', f)
        nbad += 1
        continue
    xa = np.frombuffer(da[44:], dtype=np.uint16)
    xb = np.frombuffer(db[44:], dtype=np.uint16)
    m = int(np.count_nonzero(xa != xb))
    npix += xa.size
    nmis += m
    if m:
        nbad += 1
        print('MISMATCH', f, m, 'of', xa.size)
print(
    f'files compared {nfiles} missing {missing} header/size differences {hdrbad} files with mismatches {nbad} pixels compared {npix} pixel mismatches {nmis}'
)

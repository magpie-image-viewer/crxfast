# SPDX-License-Identifier: LGPL-2.1-only
"""Runs `crxbench window` on every line of a list and reports per-ISO timings.

    python tools/window_all.py LIST path/to/crxbench

LIST lines are "path x0 y0 x1 y1 iso" with x0..y1 a sensor window (even values). Every window must
come out identical to LibRaw's decode; the timing column for LibRaw is the row-window decode with a
patched LibRaw (CRXBENCH_PATCHED_LIBRAW) and a full unpack otherwise.
"""

import sys, subprocess, re, collections

lst, B = sys.argv[1], sys.argv[2]
per = collections.defaultdict(lambda: [0, 0.0, 0.0])
bad = 0
n = 0
for line in open(lst):
    p, x0, y0, x1, y1, iso = line.split()[:6]
    out = subprocess.run([B, 'window', p, x0, y0, x1, y1, '1'], capture_output=True, text=True).stdout
    a = re.search(r'crxfast window rows \[\d+,\d+\): ([\d.]+) ms', out)
    b = re.search(r'libraw (?:window|unpack \(full frame\)): ([\d.]+) ms', out)
    ok = 'window: identical' in out
    if not (a and b and ok):
        bad += 1
        print('PROBLEM', p, out.strip().replace('\n', ' | '))
        continue
    n += 1
    e = per[int(iso)]
    e[0] += 1
    e[1] += float(a.group(1))
    e[2] += float(b.group(1))
tn = sum(e[0] for e in per.values())
ta = sum(e[1] for e in per.values())
tb = sum(e[2] for e in per.values())
print('iso      n   crxfast ms   libraw ms   speedup')
for iso in sorted(per):
    e = per[iso]
    print('%-6d %4d %11.2f %11.2f %8.2fx' % (iso, e[0], e[1] / e[0], e[2] / e[0], e[2] / e[1]))
print('all    %4d %11.2f %11.2f %8.2fx' % (tn, ta / tn, tb / tn, tb / ta))
print('files ok %d problems %d' % (n, bad))

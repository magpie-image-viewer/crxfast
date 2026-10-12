#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-2.1-only
"""Parity test of crxfast_shrink_hf against a numpy reference (float64), on synthetic Bayer mosaics.

No CR3 file is needed. CRXFAST_LIB selects the library as for python/crxfast.py. The reference is the one-level
LeGall 5/3 transform per CRX plane, the local Wiener gain clip(1 - k v g / E, 0, 1) on the three high bands and the
inverse, rounded to integers (the numpy prototype of the RAW Box shrink study, rewritten here). The contract: decoded
mosaic within 1 DN of the reference at every pixel and a mean absolute difference <= 0.05 DN, for all four CFA layouts,
mosaic origins of both parities, sizes with an odd trailing row or column, strengths 0, 1 and 1e9 (k -> infinity is
the pruned plane: finest level zeroed), one thread and several (identical), and in place (identical to out of place).

    CRXFAST_LIB=build/libcrxfast.so python tests/test_shrink.py
"""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir, 'python'))
import crxfast as cf  # noqa: E402

PHASE = {  # sensor phase (row, column) of CRX planes R, G1, G2, B per cfa_layout
    0: ((0, 0), (0, 1), (1, 0), (1, 1)),
    1: ((0, 1), (0, 0), (1, 1), (1, 0)),
    2: ((1, 0), (1, 1), (0, 0), (0, 1)),
    3: ((1, 1), (1, 0), (0, 1), (0, 0)),
}
LOW2, HIGH2 = 0.71875, 1.5
MAX_DN, MEAN_DN = 1, 0.05


def fwd(x):
    """one 5/3 analysis step along axis 0 (even length): (low, high)"""
    e, o = x[0::2], x[1::2]
    d = o - 0.5 * (e + np.concatenate([e[1:], e[-1:]], 0))
    return e + 0.25 * (np.concatenate([d[:1], d[:-1]], 0) + d), d


def inv(s, d):
    e = s - 0.25 * (np.concatenate([d[:1], d[:-1]], 0) + d)
    x = np.empty((2 * s.shape[0],) + s.shape[1:])
    x[0::2], x[1::2] = e, d + 0.5 * (e + np.concatenate([e[1:], e[-1:]], 0))
    return x


def mean3(x):
    p = np.pad(x, 1, mode='edge')
    return sum(p[i : i + x.shape[0], j : j + x.shape[1]] for i in range(3) for j in range(3)) / 9.0


def shrink_plane(p, black, a, b, k):
    lo, hi = (t.T for t in fwd(p.T))
    ll, lh = fwd(lo)
    hl, hh = fwd(hi)
    v = a * np.maximum(ll - black, 0.0) + b
    out = []
    for band, g2 in ((hl, HIGH2 * LOW2), (lh, LOW2 * HIGH2), (hh, HIGH2 * HIGH2)):
        out.append(band * np.clip(1.0 - k * v * g2 / np.maximum(mean3(band * band), 1e-9), 0.0, 1.0))
    hl, lh, hh = out
    return inv(inv(ll, lh).T, inv(hl, hh).T).T


def reference(m, cfa, origin, black, read_var, a, k):
    out = m.astype(np.float64).copy()
    for q in range(4):
        dy, dx = PHASE[cfa][q]
        oy, ox = (dy - origin[1]) & 1, (dx - origin[0]) & 1
        gy, gx = (origin[1] + oy - dy) // 2, (origin[0] + ox - dx) // 2
        r0, c0 = gy & 1, gx & 1
        sub = out[oy::2, ox::2]
        hp, wp = ((sub.shape[0] - r0) // 2) * 2, ((sub.shape[1] - c0) // 2) * 2
        if hp < 2 or wp < 2:
            continue
        blk = sub[r0 : r0 + hp, c0 : c0 + wp]
        res = shrink_plane(blk.copy(), black[q], a, read_var[q], k)
        sub[r0 : r0 + hp, c0 : c0 + wp] = np.clip(np.rint(res), 0, 65535)
        out[oy::2, ox::2] = sub
    return out


def scene(h, w, rng):
    """smooth gradient, a sharp edge and a fine texture patch, plus signal-dependent noise; uint16 mosaic"""
    y, x = np.mgrid[0:h, 0:w].astype(np.float64)
    s = 2000.0 + 6000.0 * (x / w) + 1500.0 * np.sin(y / 23.0)
    s += 4000.0 * (x > 0.6 * w) + 800.0 * np.sin(x * 1.3) * (y > 0.5 * h)
    n = rng.standard_normal((h, w)) * np.sqrt(0.9 * np.maximum(s - 512, 0) + 6.0)
    return np.clip(np.rint(s + n), 0, 16383).astype(np.uint16)


def main():
    lib = cf.load()
    if not hasattr(lib, 'crxfast_shrink_hf'):
        print('SKIP test_shrink: the library has no crxfast_shrink_hf')
        return 0
    if lib.crxfast_struct_size(cf.STRUCT_SHRINK_PARAMS) != cf.C.sizeof(cf.ShrinkParams):
        print('FAIL test_shrink: struct size %d, binding %d' % (lib.crxfast_struct_size(4), cf.C.sizeof(cf.ShrinkParams)))
        return 1
    rng = np.random.default_rng(52)
    black, read_var, a = (512.0, 511.0, 513.0, 512.5), (7.0, 6.5, 6.8, 7.5), 0.9
    fails, worst, tot_abs, tot_n, cases = 0, 0.0, 0.0, 0, 0
    for cfa in range(4):
        for origin, shape in (((0, 0), (192, 256)), ((4, 8), (130, 202)), ((3, 5), (131, 203)), ((1, 2), (100, 98))):
            m = scene(*shape, rng)
            for k in (1.0, 0.5, 0.0, 1e9):
                ref = reference(m, cfa, origin, black, read_var, a, k)
                out = cf.shrink_hf(lib, m, cfa, origin, black, read_var, a, k, threads=1)
                out4 = cf.shrink_hf(lib, m, cfa, origin, black, read_var, a, k, threads=4)
                inp = m.copy()
                cf.shrink_hf(lib, inp, cfa, origin, black, read_var, a, k, threads=1, out=inp)
                d = np.abs(out.astype(np.float64) - ref)
                worst, tot_abs, tot_n, cases = max(worst, d.max()), tot_abs + d.sum(), tot_n + d.size, cases + 1
                bad = []
                if d.max() > MAX_DN:
                    bad.append('max %g' % d.max())
                if d.mean() > MEAN_DN:
                    bad.append('mean %g' % d.mean())
                if not np.array_equal(out, out4):
                    bad.append('threads differ')
                if not np.array_equal(out, inp):
                    bad.append('in place differs')
                if k == 0.0 and not np.array_equal(out, m):
                    bad.append('k 0 is not the identity')
                if bad:
                    fails += 1
                    print('FAIL cfa %d origin %s shape %s k %g: %s' % (cfa, origin, shape, k, ', '.join(bad)))
    # a mosaic with no plane of 2 x 2 samples is copied; a bad layout or a negative slope is refused
    small = np.full((3, 3), 77, np.uint16)
    if not np.array_equal(cf.shrink_hf(lib, small, 0, (0, 0), black, read_var, a, 1.0), small):
        fails += 1
        print('FAIL: a tiny mosaic was changed')
    for bad_call in (
        lambda: cf.shrink_hf(lib, m, 4, (0, 0), black, read_var, a, 1.0),
        lambda: cf.shrink_hf(lib, m, 0, (0, 0), black, read_var, -1.0, 1.0),
    ):
        try:
            bad_call()
        except cf.CrxError as e:
            if e.status != cf.IC_E_ARG:
                fails += 1
                print('FAIL: wrong status', e.status)
        else:
            fails += 1
            print('FAIL: a bad call was accepted')
    print('test_shrink: %d cases, max |d| %.0f DN, mean |d| %.5f DN (contract: max <= %d, mean <= %g)'
          % (cases, worst, tot_abs / tot_n, MAX_DN, MEAN_DN))
    print('PASS test_shrink' if not fails else 'FAIL test_shrink: %d problems' % fails)
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())

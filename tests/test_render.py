#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-2.1-only
"""Parity test of crxfast_render against a numpy reference (full and pruned decode, several windows per frame).

Gated: it needs real CR3 files and does nothing (exit 0, "SKIP") unless CRXFAST_TEST_CR3 lists them, separated by
os.pathsep. CRXFAST_LIB selects the library as for python/crxfast.py. Each window is rendered by crxfast_render
(8 threads and 1 thread must agree byte for byte) and by a numpy implementation of the same pipeline on the mosaic of
crxfast_decode_window; the maximum absolute difference of the 8 bit output must be <= 1.

    CRXFAST_TEST_CR3=a.CR3:b.CR3 CRXFAST_LIB=build/libcrxfast.so python tests/test_render.py
"""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir, 'python'))
import crxfast as cf  # noqa: E402

N = cf.RENDER_LUT_N
PHASE_PLANE = {0: ((0, 1), (2, 3)), 1: ((1, 0), (3, 2)), 2: ((2, 3), (0, 1)), 3: ((3, 2), (1, 0))}  # plane per phase
COLOUR = (0, 1, 1, 2)  # colour index of a CRX plane
PRUNE_HF = 0x80


def make_lut():
    """sRGB gamma after an exposure gain of 1.5 and a soft shoulder, 8 bit (any monotonic table would do)."""
    v = np.arange(N, dtype=np.float64) / (N - 1) * 1.5
    v = np.where(v < 0.8, v, 0.8 + 0.2 * np.tanh((v - 0.8) / 0.2))
    g = np.where(v <= 0.0031308, 12.92 * v, 1.055 * np.power(v, 1 / 2.4) - 0.055)
    return (np.clip(g, 0, 1) * 255 + 0.5).astype(np.uint8)


def reference(f, box, lut, black, white, wb, mat, mask):
    """numpy render of the box: the pipeline of crxfast_render written with whole-array operations."""
    x0, y0, x1, y1 = box
    I = f.info
    wx0, wy0 = max(0, x0 - 2) & ~1, max(0, y0 - 2) & ~1
    wx1, wy1 = min(I.raw_width & ~1, (x1 + 3) & ~1), min(I.raw_height & ~1, (y1 + 3) & ~1)
    win = f.window(wx0, wy0, wx1, wy1, plane_mask=mask).astype(np.float32)
    # mosaic of the box plus pad: window rows/columns, mirrored where the pad leaves the sensor (parity kept)
    ys = np.arange(y0 - 2, y1 + 2)
    xs = np.arange(x0 - 2, x1 + 2)

    def mirror(i, lo, hi):
        i = np.where(i < lo, 2 * lo - i, i)
        return np.where(i >= hi, 2 * (hi - 1) - i, i)

    m = win[mirror(ys, wy0, wy1)[:, None] - wy0, mirror(xs, wx0, wx1)[None, :] - wx0]
    pl = np.array(PHASE_PLANE[I.cfa_layout])[ys[:, None] & 1, xs[None, :] & 1]  # plane index per pixel
    col = np.array(COLOUR)[pl]
    bk = np.array(black, np.float32)[pl]
    gain = (np.array(wb, np.float32)[col] / (np.float32(white) - np.array(black, np.float32)[pl])).astype(np.float32)
    m = np.clip((m - bk) * gain, 0, 1).astype(np.float32)
    h, w = y1 - y0, x1 - x0

    def conv(taps):
        out = np.zeros((h, w), np.float32)
        for dy, dx, wt in taps:
            out += np.float32(wt) * m[2 + dy : 2 + dy + h, 2 + dx : 2 + dx + w]
        return out

    p4 = ((-1, 0), (1, 0), (0, -1), (0, 1))
    p4d = ((-1, -1), (-1, 1), (1, -1), (1, 1))
    g_rb = conv([(0, 0, 4 / 8)] + [(a, b, 2 / 8) for a, b in p4] + [(2 * a, 2 * b, -1 / 8) for a, b in p4])
    row_taps = (
        [(0, 0, 5 / 8), (0, -1, 4 / 8), (0, 1, 4 / 8), (0, -2, -1 / 8), (0, 2, -1 / 8), (-2, 0, 0.5 / 8), (2, 0, 0.5 / 8)]
        + [(a, b, -1 / 8) for a, b in p4d]
    )
    c_row = conv(row_taps)
    c_col = conv([(b, a, wt) for a, b, wt in row_taps])
    c_c = conv([(0, 0, 6 / 8)] + [(a, b, 2 / 8) for a, b in p4d] + [(2 * a, 2 * b, -1.5 / 8) for a, b in p4])
    c = col[2:-2, 2:-2]
    ri = np.any(col == 0, axis=1)[2:-2]  # rows that hold red
    rrow, brow = ri[:, None] & (c == 1), ~ri[:, None] & (c == 1)
    ctr = m[2:-2, 2:-2]
    G = np.where(c == 1, ctr, g_rb)
    R = np.select([c == 0, rrow, brow], [ctr, c_row, c_col], c_c)
    B = np.select([c == 2, brow, rrow], [ctr, c_row, c_col], c_c)
    rgb = np.clip(np.stack([R, G, B], -1), 0, 1).astype(np.float32)
    o = np.clip(rgb @ np.asarray(mat, np.float32).reshape(3, 3).T, 0, 1)
    return lut[(o * np.float32(N - 1) + np.float32(0.5)).astype(np.int32)]


def check_frame(lib, path, lut):
    worst = 0
    with cf.Frame(lib, path) as f:
        I = f.info
        # CRX plane order R, G1, G2, B; canon_black is in LibRaw colour order R, G (red rows), B, G (blue rows)
        black = [I.canon_black[0], I.canon_black[1], I.canon_black[3], I.canon_black[2]]
        white = float(I.canon_white)
        wb = [I.cam_mul[0] / I.cam_mul[1], 1.0, I.cam_mul[2] / I.cam_mul[1]]
        mat = [I.rgb_cam[r][c] for r in range(3) for c in range(3)]
        cl, ct, cw, ch = I.cleft, I.ctop, I.cwidth, I.cheight
        boxes = [
            (cl + 1001, ct + 777, cl + 1001 + 341, ct + 777 + 203),  # odd origin and size, interior
            (cl + 2048, ct + 1024, cl + 2048 + 256, ct + 1024 + 160),  # even origin
            (0, 0, 97, 61),  # sensor corner: the pad is mirrored
            (I.raw_width - 64, I.raw_height - 48, I.raw_width, I.raw_height),  # far corner
            (cl, ct, cl + 640, ct + 480),  # crop corner, a real margin around it
        ]
        for mask in (15, 15 | PRUNE_HF):
            for box in boxes:
                ref = reference(f, box, lut, black, white, wb, mat, mask)
                a = f.render(box, lut, black, white, wb, mat, mask, threads=8)
                b = f.render(box, lut, black, white, wb, mat, mask, threads=1)
                assert np.array_equal(a, b), '%s mask %d box %s: 8 and 1 threads differ' % (path, mask, box)
                d = int(np.abs(a.astype(np.int16) - ref.astype(np.int16)).max())
                worst = max(worst, d)
                print('%s iso %d mask 0x%02x box %s: max abs diff %d (%d%% >0)' % (
                    os.path.basename(path), I.iso, mask, box, d, round(100 * np.mean(a != ref))))
                assert d <= 1, 'max abs diff %d > 1' % d
        # the whole crop (the contract case) once, 8 threads against 1 thread
        box = (cl, ct, cl + cw, ct + ch)
        a = f.render(box, lut, black, white, wb, mat, 15 | PRUNE_HF, threads=8)
        b = f.render(box, lut, black, white, wb, mat, 15 | PRUNE_HF, threads=1)
        assert np.array_equal(a, b), 'whole crop: 8 and 1 threads differ'
    return worst


def main():
    files = [p for p in os.environ.get('CRXFAST_TEST_CR3', '').split(os.pathsep) if p]
    if not files:
        print('SKIP test_render: CRXFAST_TEST_CR3 is not set')
        return 0
    lib = cf.load()
    lut = make_lut()
    worst = max(check_frame(lib, p, lut) for p in files)
    print('OK test_render: %d frames, max abs diff %d' % (len(files), worst))
    return 0


if __name__ == '__main__':
    sys.exit(main())

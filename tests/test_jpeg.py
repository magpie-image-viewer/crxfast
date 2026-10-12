#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-2.1-only
"""crxfast_encode_jpeg: the segmented, threaded JPEG decodes (PIL) to the same pixels as a single-pass libjpeg encode
(PIL, quality 92) for synthetic images of several sizes (the sizes that are not a multiple of 16 exercise the edge
padding of the last MCU column and row), every restart interval layout and 1 or 4 threads; the stream is one baseline
JPEG (SOF0, a DRI marker). No CR3 file needed. Skips (exit 0, "SKIP test_jpeg") when the library has no such export
or PIL is missing. CRXFAST_LIB selects the library as for python/crxfast.py.

    CRXFAST_LIB=build/libcrxfast.so python tests/test_jpeg.py
"""

import io
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir, 'python'))
import crxfast as cf  # noqa: E402

QUALITY = 92


def synth(rng, w, h):
    """a smooth gradient with noise: every block has non-trivial AC coefficients, the chroma varies"""
    y, x = np.mgrid[0:h, 0:w]
    a = np.stack([x * 255 // max(w, 1), y * 255 // max(h, 1), (x + y) * 7 % 256], -1).astype(np.float32)
    a += rng.normal(0, 12, a.shape)
    return np.clip(a, 0, 255).astype(np.uint8)


def main():
    try:
        from PIL import Image
    except ImportError:
        print('SKIP test_jpeg: PIL is not installed')
        return 0
    lib = cf.load()
    if not hasattr(lib, 'crxfast_encode_jpeg'):
        print('SKIP test_jpeg: the library has no crxfast_encode_jpeg')
        return 0
    rng = np.random.default_rng(7)
    n = 0
    for w, h in [(16, 16), (1, 1), (17, 33), (200, 100), (333, 177), (640, 48), (1024, 600)]:
        img = synth(rng, w, h)
        buf = io.BytesIO()
        Image.fromarray(img).save(buf, 'JPEG', quality=QUALITY)
        ref = np.asarray(Image.open(io.BytesIO(buf.getvalue())))
        mpr = (w + 15) // 16
        # 0 = automatic; 1, 2, 4, 3: restart intervals inside a row (a divisor of the MCUs per row is used);
        # mpr, 2 * mpr: whole MCU rows per segment
        for ri in (0, 1, 2, 3, 4, mpr, 2 * mpr):
            for threads in (1, 4):
                jpg = cf.encode_jpeg(lib, img, QUALITY, threads, ri)
                assert jpg[:2] == b'\xff\xd8' and jpg[-2:] == b'\xff\xd9', 'not a JPEG stream'
                assert b'\xff\xc0' in jpg[:700] and b'\xff\xdd\x00\x04' in jpg[:700], 'SOF0 or DRI missing'
                dec = np.asarray(Image.open(io.BytesIO(jpg)))
                assert dec.shape == ref.shape and np.array_equal(dec, ref), (
                    f'decoded pixels differ from the single-pass encode: {w}x{h} restart {ri} threads {threads}'
                )
                n += 1
    # strided input (a crop view of a larger array) is read in place
    big = synth(rng, 300, 200)
    crop = big[17:117, 21:221]
    sub = np.ascontiguousarray(crop)
    buf = io.BytesIO()
    Image.fromarray(sub).save(buf, 'JPEG', quality=QUALITY)
    ref = np.asarray(Image.open(io.BytesIO(buf.getvalue())))
    dec = np.asarray(Image.open(io.BytesIO(cf.encode_jpeg(lib, crop, QUALITY, 4))))
    assert np.array_equal(dec, ref), 'strided input differs'
    print(f'OK test_jpeg: {n + 1} encodes identical to the single-pass libjpeg encode')
    return 0


if __name__ == '__main__':
    sys.exit(main())

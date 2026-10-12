#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-2.1-only
"""crxfast_viewpass against the output of the numpy prototype (tests/data/viewpass_fixture.npz, made by
gen_viewpass_fixture.py): max abs difference on the uint8 output <= 1 level and mean <= 0.1 level for every case, the
measured noise scale within 0.5 % of the prototype's, the result independent of the thread count, and the argument
checks. No CR3 file needed. Skips (exit 0, "SKIP test_viewpass") when the library has no such export. CRXFAST_LIB
selects the library as for python/crxfast.py.

    CRXFAST_LIB=build/libcrxfast.so python tests/test_viewpass.py
"""

import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, os.pardir, 'python'))
import crxfast as cf  # noqa: E402

MAX_DIFF, MEAN_DIFF = 1, 0.1


def main():
    lib = cf.load()
    if not hasattr(lib, 'crxfast_viewpass'):
        print('SKIP test_viewpass: the library has no crxfast_viewpass')
        return 0
    fx = np.load(os.path.join(HERE, 'data', 'viewpass_fixture.npz'))
    worst_max, worst_mean = 0, 0.0
    for k, name in enumerate(fx['names']):
        img, ref = fx[f'in{k}'], fx[f'out{k}']
        flags, s_arg, s_ref = fx[f'meta{k}']
        res = []
        for threads in (1, 4):
            a = img.copy()
            s = cf.viewpass(lib, a, int(flags), float(s_arg), 0.0, threads)
            res.append(a)
            assert abs(s - s_ref) <= 0.005 * s_ref, f'{name}: noise scale {s} against {s_ref}'
        assert np.array_equal(res[0], res[1]), f'{name}: the output depends on the thread count'
        d = np.abs(res[0].astype(np.int16) - ref.astype(np.int16))
        mx, mean = int(d.max()), float(d.mean())
        print(
            f'  {name}: {img.shape[1]}x{img.shape[0]} flags {int(flags)} s {s:.3f} (prototype {s_ref:.3f}) max {mx} mean {mean:.4f}'
        )
        assert mx <= MAX_DIFF and mean <= MEAN_DIFF, f'{name}: max {mx} mean {mean:.4f} against the prototype'
        worst_max, worst_mean = max(worst_max, mx), max(worst_mean, mean)
    # strided input (a crop view of a larger array) is processed in place and leaves the rest alone
    big = fx['in0']
    wide = np.zeros((big.shape[0] + 8, big.shape[1] + 16, 3), np.uint8)
    wide[4:-4, 8:-8] = big
    sub = wide[4:-4, 8:-8]
    cf.viewpass(lib, sub, 7, 3.0, 0.0, 2)
    flat = big.copy()
    cf.viewpass(lib, flat, 7, 3.0, 0.0, 2)
    assert np.array_equal(sub, flat), 'strided input differs'
    assert not wide[:4].any() and not wide[-4:].any() and not wide[:, :8].any() and not wide[:, -8:].any(), (
        'wrote outside'
    )
    # flags 0 only measures; the cap limits a measured scale only
    a = big.copy()
    s0 = cf.viewpass(lib, a, 0, -1.0, 0.0, 1)
    assert np.array_equal(a, big) and s0 > 0, 'flags 0 changed pixels or measured nothing'
    assert cf.viewpass(lib, a, 0, -1.0, s0 / 2, 1) <= s0 / 2 + 1e-6, 'sigma_cap not applied'
    assert abs(cf.viewpass(lib, a, 0, 9.0, 1.0, 1) - 9.0) < 1e-6, 'sigma_cap applied to a given sigma'
    # tiny images and bad arguments
    for w, h in [(1, 1), (3, 5), (4, 4)]:
        t = np.random.default_rng(0).integers(0, 256, (h, w, 3), dtype=np.uint8)
        cf.viewpass(lib, t, 7, -1.0, 0.0, 1)
    try:
        cf.viewpass(lib, big.copy(), 8, 1.0)
        raise AssertionError('an unknown flag was accepted')
    except cf.CrxError:
        pass
    print(f'OK test_viewpass: {len(fx["names"])} cases, worst max diff {worst_max}, worst mean diff {worst_mean:.4f}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

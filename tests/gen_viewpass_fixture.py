#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-2.1-only
"""Writes tests/data/viewpass_fixture.npz: synthetic RGB8 images (slanted blurred edge, a grating, correlated luma and
chroma noise, clipped patches) and the output of the numpy prototype of the view pass (viewpass.py of the Magpie notes)
for each case. test_viewpass.py compares crxfast_viewpass to it. Run once, or when the prototype changes:

    python tests/gen_viewpass_fixture.py <path to viewpass.py>
"""

import importlib.util
import os
import sys

import numpy as np

# name: (width, height, noise amplitude, flags, s argument or None = measure)
CASES = {
    'all_measured': (130, 98, 3.0, 7, None),
    'all_s6_odd': (131, 99, 6.0, 7, 6.0),
    'chroma_only': (130, 98, 2.0, 1, 1.8),
    'sharpen_only': (97, 65, 1.0, 4, 3.0),
    'chroma_luma': (64, 64, 4.0, 3, 4.0),
    'luma_sharpen': (67, 45, 3.0, 6, 4.0),
}


def main():
    spec = importlib.util.spec_from_file_location('viewpass', sys.argv[1])
    vp = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(vp)
    out = {}
    for k, (w, h, amp, flags, s_arg) in enumerate(CASES.values()):
        big, _ = vp.synth_edge(1.0, noise=amp, chroma_noise=1.5 * amp, n=256, seed=k)
        img = big[:h, :w].copy()
        img[h // 8 : h // 8 + 6, w // 8 : w // 8 + 9] = 255  # a clipped patch (outside the noise estimate)
        img[h // 2 : h // 2 + 5, 3 * w // 4 : 3 * w // 4 + 7] = 0
        y, _, _ = vp.rgb_to_ycc(img)
        s = vp.estimate_noise_scale(y) if s_arg is None else s_arg
        p = vp.params_for(s)
        if not flags & 1:
            p['c_r'] = 0
        if not flags & 2:
            p['l_w'] = 0.0
        if not flags & 4:
            p['u_amount'] = 0.0
        out[f'in{k}'] = img
        out[f'out{k}'] = vp.view_pass(img, s=s, p=p)
        out[f'meta{k}'] = np.array([flags, -1.0 if s_arg is None else s_arg, s], np.float64)
    out['names'] = np.array(list(CASES))
    dest = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data', 'viewpass_fixture.npz')
    np.savez_compressed(dest, **out)
    print('wrote', dest)


if __name__ == '__main__':
    main()

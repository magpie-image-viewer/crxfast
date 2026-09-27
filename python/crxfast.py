# SPDX-License-Identifier: LGPL-2.1-only
"""ctypes binding to libcrxfast (see ../include/crxfast.h). Needs numpy.

    import crxfast
    lib = crxfast.load()                      # or crxfast.load('path/to/libcrxfast.so')
    with crxfast.Frame(lib, 'IMG_0001.CR3') as f:
        info = f.info                         # crxfast.Info (ctypes structure)
        bayer = f.window(3936, 2422, 4142, 2628, threads=4)   # uint16 (H, W), sensor coordinates
        full = f.full(threads=8)              # uint16 (raw_height, raw_width)

load() without a path looks for the library in the environment variable CRXFAST_LIB, then in
../build and ../build/Release next to this file.
"""
import ctypes as C
import os
import sys

import numpy as np

ABI_VERSION = 1


class Info(C.Structure):
    """Mirror of crxfast_info in crxfast.h (field order and types must match)."""
    _fields_ = [
        ('raw_width', C.c_int), ('raw_height', C.c_int), ('plane_width', C.c_int), ('plane_height', C.c_int),
        ('cleft', C.c_int), ('ctop', C.c_int), ('cwidth', C.c_int), ('cheight', C.c_int),
        ('left_margin', C.c_int), ('top_margin', C.c_int), ('width', C.c_int), ('height', C.c_int),
        ('nbits', C.c_int), ('maximum', C.c_int), ('cfa_layout', C.c_int), ('filters', C.c_uint),
        ('black', C.c_int), ('cblack', C.c_int * 4), ('canon_black', C.c_int * 4), ('canon_white', C.c_int),
        ('cam_mul', C.c_float * 4), ('pre_mul', C.c_float * 4), ('rgb_cam', (C.c_float * 4) * 3),
        ('cam_xyz', (C.c_float * 3) * 4), ('levels', C.c_int), ('nplanes', C.c_int), ('iso', C.c_int),
        ('shutter', C.c_float), ('aperture', C.c_float), ('focal_len', C.c_float),
        ('cr3_version', C.c_int), ('enc_type', C.c_int), ('tiles_x', C.c_int), ('tiles_y', C.c_int),
    ]


def library_names():
    if sys.platform == 'win32':
        return ['crxfast.dll', 'libcrxfast.dll']
    if sys.platform == 'darwin':
        return ['libcrxfast.dylib', 'libcrxfast.so']
    return ['libcrxfast.so']


def candidates():
    env = os.environ.get('CRXFAST_LIB')
    if env:
        return [env]
    root = os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir)
    return [os.path.normpath(os.path.join(root, d, n))
            for d in ('build', os.path.join('build', 'Release')) for n in library_names()]


def load(path=None):
    """Loads libcrxfast, declares the function signatures and checks the ABI version."""
    if path is None:
        found = [p for p in candidates() if os.path.isfile(p)]
        if not found:
            raise OSError('libcrxfast not found; tried: ' + ', '.join(candidates()))
        path = found[0]
    lib = C.CDLL(path)
    lib.crxfast_abi_version.restype = C.c_int
    lib.crxfast_info_size.restype = C.c_int
    if lib.crxfast_abi_version() != ABI_VERSION or lib.crxfast_info_size() != C.sizeof(Info):
        raise OSError('%s: ABI %d / info size %d, this binding expects ABI %d / info size %d'
                      % (path, lib.crxfast_abi_version(), lib.crxfast_info_size(), ABI_VERSION, C.sizeof(Info)))
    lib.crxfast_open.restype = C.c_void_p
    lib.crxfast_open.argtypes = [C.c_char_p]
    lib.crxfast_close.argtypes = [C.c_void_p]
    lib.crxfast_close.restype = None
    lib.crxfast_get_info.argtypes = [C.c_void_p, C.POINTER(Info)]
    lib.crxfast_decode_window.argtypes = [C.c_void_p] + [C.c_int] * 7 + [C.c_void_p, C.c_int]
    lib.crxfast_decode_full.argtypes = [C.c_void_p, C.c_int, C.c_int, C.c_void_p, C.c_int]
    lib.crxfast_last_rows.argtypes = [C.c_void_p, C.POINTER(C.c_int), C.POINTER(C.c_int)]
    lib.crxfast_last_rows.restype = None
    lib.crxfast_last_error.restype = C.c_char_p
    lib.crxfast_version.restype = C.c_char_p
    lib.crxfast_isa.restype = C.c_char_p
    return lib


def _err(lib):
    return lib.crxfast_last_error().decode(errors='replace')


def _encode(path):
    return os.fsencode(os.fspath(path))


def open(lib, path):
    h = lib.crxfast_open(_encode(path))
    if not h:
        raise RuntimeError('%s: %s' % (path, _err(lib)))
    return h


def close(lib, h):
    lib.crxfast_close(h)


def info(lib, h):
    i = Info()
    if lib.crxfast_get_info(h, C.byref(i)):
        raise RuntimeError(_err(lib))
    return i


def decode_window(lib, h, x0, y0, x1, y1, plane_mask=15, threads=1, guard=0, out=None):
    """Bayer mosaic of the sensor window [x0,x1) x [y0,y1) (all even) as uint16 (y1-y0, x1-x0).
    guard 0 selects the library default (32), which is what keeps the window bit-identical to a
    full-frame decode; smaller guards are not."""
    if out is None:
        out = np.zeros((y1 - y0, x1 - x0), dtype=np.uint16)
    if out.dtype != np.uint16 or out.shape != (y1 - y0, x1 - x0) or out.strides[1] != 2:
        raise ValueError('out must be a uint16 array of shape (y1-y0, x1-x0) with contiguous rows')
    r = lib.crxfast_decode_window(h, x0, y0, x1, y1, plane_mask, threads, guard,
                                  out.ctypes.data, out.strides[0] // 2)
    if r:
        raise RuntimeError(_err(lib))
    return out


def decode_full(lib, h, plane_mask=15, threads=1):
    i = info(lib, h)
    out = np.zeros((i.raw_height, i.raw_width), dtype=np.uint16)
    r = lib.crxfast_decode_full(h, plane_mask, threads, out.ctypes.data, i.raw_width)
    if r:
        raise RuntimeError(_err(lib))
    return out


class Frame:
    """One open CR3 file. Use as a context manager, or call close()."""

    def __init__(self, lib, path):
        self.lib = lib
        self.h = None
        self.h = open(lib, path)
        self.info = info(lib, self.h)

    def window(self, x0, y0, x1, y1, plane_mask=15, threads=1, out=None):
        return decode_window(self.lib, self.h, x0, y0, x1, y1, plane_mask, threads, 0, out)

    def full(self, plane_mask=15, threads=1):
        return decode_full(self.lib, self.h, plane_mask, threads)

    def close(self):
        if self.h:
            close(self.lib, self.h)
            self.h = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

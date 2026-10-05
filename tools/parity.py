#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-2.1-only
"""Parity check of crxfast builds: records every export's outputs on a fixed input set, then compares a new
build byte for byte. Reference files go to $MAGPIE_DATA/parity/crxfast/, never into the repository.

    python tools/parity.py record --lib <ref build>/libcrxfast.so --tag v3
    python tools/parity.py check  --lib <new build>/libcrxfast.so --tag v3
    python tools/parity.py tags   v3 default      # are two recorded tags byte-identical? (informational)

The decoder's instruction set is fixed at build time (CMake option CRXFAST_MARCH), so a build is recorded under a
tag instead of an ISA switch: `v3` is a build with -DCRXFAST_MARCH=x86-64-v3, `default` one without the option
(-march=native, so the result depends on the building machine). The tag is stored with crxfast_isa() of the
recorded build and check refuses a library whose crxfast_isa() differs.

Inputs: $MAGPIE_DATA/parity/inputs.json (written by the magpie parity baseline, Task 2.3 step 3): key
`f100_first12` (name, path, af_boxes "x0,y0,x1,y1" in embedded-JPEG pixels) and `pan_burst_2frames` (two paths;
their AF boxes are those of the f100 frames with the same names). A JPEG (the preview cut out of one CR3) and an
empty file for the error cases are written once to $MAGPIE_DATA/parity/inputs/.

AF-box window: the boxes in inputs.json are in embedded-JPEG pixels, that is relative to the visible image
(crxfast_info cleft, ctop = LibRaw raw_inset_crops[0]), and half-open [x0, x1) x [y0, y1). This is the mapping of
magpie's field/rawfeat.py box_window() without its analysis margin: sensor corner = box corner + (cleft, ctop), the
start rounded down and the end rounded up to even, clamped to the sensor. crxfast windows are half-open in sensor
coordinates with even edges.

Cases go through an adapter, `ADAPTERS[abi]`, never through the raw library. Each adapter method takes and returns
plain Python values and numpy arrays; ABI 2 is a second adapter class with the same method names that maps its
ic_status returns back to the ABI 1 numbers, so the cases and the recorded references stay unchanged.

Exit status 0 when every case matches. Prints one line per case: `REC <case> <tag>`, `OK <case> <tag>` or
`DIFF <case> <tag> <field> max_abs=<x> max_rel=<y> n=<count>`.

Exports and where they are covered: crxfast_open / close / get_info (info, window, errors), decode_window
(window, guard, errors), decode_full (full, errors), last_rows (window, guard, errors), get_camera_info and
camera_info_path (camera_info, errors), get_r5m2_meta and r5m2_meta_path (r5m2_meta, errors), r5m2_meta_size
(identity), abi_version, info_size, version and isa (identity: kept in the manifest, not compared, because they
describe the build and change on purpose with an ABI bump). Not compared: crxfast_last_error text (free text, and
the status codes already tell success from failure).
"""

import argparse
import ctypes as C
import hashlib
import json
import os
import sys

import numpy as np

SENTINEL = 0xFFFF  # a decoded 14-bit sample never has this value, so untouched pixels stay visible
THREAD_COUNTS = (1, 4)
PLANE_MASKS = (15, 1)
N_FULL = 3  # decode_full runs on the first N_FULL frames


# ------------------------------------------------------------------------------------------------ ABI 1 adapter


class Info1(C.Structure):
    """crxfast_info of ABI 1 (include/crxfast.h): field order and types must match."""

    _fields_ = [
        ('raw_width', C.c_int),
        ('raw_height', C.c_int),
        ('plane_width', C.c_int),
        ('plane_height', C.c_int),
        ('cleft', C.c_int),
        ('ctop', C.c_int),
        ('cwidth', C.c_int),
        ('cheight', C.c_int),
        ('left_margin', C.c_int),
        ('top_margin', C.c_int),
        ('width', C.c_int),
        ('height', C.c_int),
        ('nbits', C.c_int),
        ('maximum', C.c_int),
        ('cfa_layout', C.c_int),
        ('filters', C.c_uint),
        ('black', C.c_int),
        ('cblack', C.c_int * 4),
        ('canon_black', C.c_int * 4),
        ('canon_white', C.c_int),
        ('cam_mul', C.c_float * 4),
        ('pre_mul', C.c_float * 4),
        ('rgb_cam', (C.c_float * 4) * 3),
        ('cam_xyz', (C.c_float * 3) * 4),
        ('levels', C.c_int),
        ('nplanes', C.c_int),
        ('iso', C.c_int),
        ('shutter', C.c_float),
        ('aperture', C.c_float),
        ('focal_len', C.c_float),
        ('cr3_version', C.c_int),
        ('enc_type', C.c_int),
        ('tiles_x', C.c_int),
        ('tiles_y', C.c_int),
    ]


class Meta1(C.Structure):
    """crxfast_r5m2_meta of ABI 1."""

    _fields_ = [
        ('valid', C.c_uint32),
        ('power_on_time', C.c_uint32),
        ('capture_time', C.c_uint32),
        ('burst_shot_number', C.c_uint32),
        ('image_stabilization_mode', C.c_int32),
        ('format_file_number', C.c_uint16),
        ('power_on_directory_number', C.c_uint16),
        ('power_on_file_number', C.c_uint16),
        ('wake_file_number', C.c_uint16),
        ('af_tracking_area', C.c_uint16 * 4),
        ('af_sampling_rate', C.c_uint8),
        ('af_detected_subject', C.c_uint8),
        ('af_tracking_target', C.c_uint8),
        ('af_detected_parts', C.c_uint8),
        ('af_eye_used', C.c_uint8),
        ('reserved', C.c_uint8 * 3),
    ]


def _struct_dict(s, skip=()):
    """ctypes structure -> {field: numpy array}; arrays keep their shape and element type."""
    out = {}
    for name, typ in s._fields_:
        if name in skip:
            continue
        v = getattr(s, name)
        if hasattr(v, '_length_'):  # ctypes array, possibly nested
            ctype = typ
            while hasattr(ctype, '_length_'):
                ctype = ctype._type_
            dt = {C.c_int: np.int32, C.c_uint8: np.uint8, C.c_uint16: np.uint16, C.c_float: np.float32}[ctype]
            out[name] = np.array(v, dtype=dt)
        else:
            out[name] = np.asarray(v)
    return out


class Abi1:
    """Wrapper of libcrxfast ABI 1. Handles are opaque ints (or None); every call returns plain values or numpy."""

    def __init__(self, lib):
        self.lib = lib
        lib.crxfast_open.restype = C.c_void_p
        lib.crxfast_open.argtypes = [C.c_char_p]
        lib.crxfast_close.argtypes = [C.c_void_p]
        lib.crxfast_close.restype = None
        lib.crxfast_get_info.argtypes = [C.c_void_p, C.c_void_p]
        lib.crxfast_decode_window.argtypes = [C.c_void_p] + [C.c_int] * 7 + [C.c_void_p, C.c_int]
        lib.crxfast_decode_full.argtypes = [C.c_void_p, C.c_int, C.c_int, C.c_void_p, C.c_int]
        lib.crxfast_last_rows.argtypes = [C.c_void_p, C.c_void_p, C.c_void_p]
        lib.crxfast_last_rows.restype = None
        lib.crxfast_get_camera_info.argtypes = [C.c_void_p, C.c_void_p, C.c_int, C.c_void_p]
        lib.crxfast_get_r5m2_meta.argtypes = [C.c_void_p, C.c_void_p]
        lib.crxfast_camera_info_path.argtypes = [C.c_char_p, C.c_void_p, C.c_int, C.c_void_p]
        lib.crxfast_r5m2_meta_path.argtypes = [C.c_char_p, C.c_void_p]
        lib.crxfast_r5m2_meta_size.restype = C.c_int
        lib.crxfast_version.restype = C.c_char_p
        lib.crxfast_isa.restype = C.c_char_p
        if lib.crxfast_info_size() != C.sizeof(Info1) or lib.crxfast_r5m2_meta_size() != C.sizeof(Meta1):
            sys.exit('struct size mismatch: the library is not the ABI 1 this adapter knows')

    # -- build identity (manifest only)
    def identity(self):
        lib = self.lib
        return {
            'version': lib.crxfast_version().decode(),
            'isa': lib.crxfast_isa().decode(),
            'abi_version': lib.crxfast_abi_version(),
            'info_size': lib.crxfast_info_size(),
        }

    def r5m2_meta_size(self):
        return self.lib.crxfast_r5m2_meta_size()

    # -- handle
    def open(self, path):
        """handle (int) or None on failure"""
        return self.lib.crxfast_open(os.fsencode(path))

    def close(self, h):
        self.lib.crxfast_close(h)

    def info(self, h):
        """(status, {field: array}); h may be None to test the null-handle path"""
        i = Info1()
        r = self.lib.crxfast_get_info(h, C.byref(i))
        return r, _struct_dict(i)

    def window(self, h, x0, y0, x1, y1, plane_mask=15, threads=1, guard=0, stride=None):
        """(status, uint16 array (y1 - y0, stride or x1 - x0) pre-filled with SENTINEL); never raises"""
        w = max(x1 - x0, 1)
        stride = w if stride is None else stride
        out = np.full((max(y1 - y0, 1), max(stride, 1)), SENTINEL, np.uint16)
        r = self.lib.crxfast_decode_window(h, x0, y0, x1, y1, plane_mask, threads, guard, out.ctypes.data, stride)
        return r, out

    def full(self, h, plane_mask, threads, rows, cols, stride=None):
        stride = cols if stride is None else stride
        out = np.full((rows, max(stride, cols)), SENTINEL, np.uint16)
        r = self.lib.crxfast_decode_full(h, plane_mask, threads, out.ctypes.data, stride)
        return r, out

    def last_rows(self, h):
        rs, re = C.c_int(-7), C.c_int(-7)
        self.lib.crxfast_last_rows(h, C.byref(rs), C.byref(re))
        return rs.value, re.value

    # -- CTMD metadata
    def camera_info(self, h, cap, null_buf=False):
        """(status, first min(status, cap) bytes as uint8 array, big_endian) by handle"""
        buf = C.create_string_buffer(max(cap, 1))
        be = C.c_int(-7)
        r = self.lib.crxfast_get_camera_info(h, None if null_buf else buf, cap, C.byref(be))
        n = min(r, cap) if r > 1 else 0
        return r, np.frombuffer(buf.raw[:n], np.uint8).copy(), be.value

    def camera_info_path(self, path, cap, null_buf=False):
        """the same by path"""
        buf = C.create_string_buffer(max(cap, 1))
        be = C.c_int(-7)
        r = self.lib.crxfast_camera_info_path(os.fsencode(path), None if null_buf else buf, cap, C.byref(be))
        n = min(r, cap) if r > 1 else 0
        return r, np.frombuffer(buf.raw[:n], np.uint8).copy(), be.value

    def r5m2_meta(self, h):
        """(status, {field: array}) by handle; the struct is pre-filled with 0xA5 so unwritten fields show"""
        m = Meta1()
        C.memset(C.byref(m), 0xA5, C.sizeof(m))
        r = self.lib.crxfast_get_r5m2_meta(h, C.byref(m))
        return r, _struct_dict(m)

    def r5m2_meta_path(self, path):
        m = Meta1()
        C.memset(C.byref(m), 0xA5, C.sizeof(m))
        r = self.lib.crxfast_r5m2_meta_path(os.fsencode(path), C.byref(m))
        return r, _struct_dict(m)


class IcImage(C.Structure):
    """ic_image of imgcore/imgcore.h (stride in elements)."""

    _fields_ = [
        ('data', C.c_void_p),
        ('width', C.c_int32),
        ('height', C.c_int32),
        ('stride', C.c_ssize_t),
        ('pixel', C.c_int32),
        ('layout', C.c_int32),
    ]


class IcBox(C.Structure):
    """ic_box of imgcore/imgcore.h (half-open)."""

    _fields_ = [('x0', C.c_int32), ('y0', C.c_int32), ('x1', C.c_int32), ('y1', C.c_int32)]


IC_U16, IC_CFA_RGGB = 2, 3
# ic_status of imgcore.h -> the ABI 1 return value the references were recorded with. IC_E_ARG was -1; an
# unreadable or missing file was -2 (CTMD forms); an unsupported file was -2 and a decode failure -4 in the decode calls.
STATUS_TO_ABI1 = {0: 0, 1: 1, -1: -1, -4: -2, -5: -2, -6: -4}
CRXFAST_STRUCT_INFO, CRXFAST_STRUCT_R5M2_META = 1, 2


class Abi2:
    """Wrapper of libcrxfast ABI 2 with the methods and return values of Abi1, so the cases and the references
    recorded from ABI 1 stay valid: statuses are mapped back to the ABI 1 numbers (STATUS_TO_ABI1), a camera info
    length comes back as the status, a failed open as None. thread_map ({1: 0, 4: 0}) replaces the thread counts the
    cases ask for, to run the recorded keys with automatic threads (0)."""

    def __init__(self, lib, thread_map=None):
        self.lib = lib
        self.thread_map = thread_map or {}
        # AttributeError here (ABI 1 library: no crxfast_struct_size) is the proof that adapters are selected by ABI
        lib.crxfast_struct_size.restype = C.c_size_t
        lib.crxfast_struct_size.argtypes = [C.c_int32]
        lib.crxfast_open.restype = C.c_int32
        lib.crxfast_open.argtypes = [C.c_char_p, C.POINTER(C.c_void_p)]
        lib.crxfast_close.argtypes = [C.c_void_p]
        lib.crxfast_close.restype = None
        lib.crxfast_get_info.restype = C.c_int32
        lib.crxfast_get_info.argtypes = [C.c_void_p, C.c_void_p]
        lib.crxfast_decode_window.restype = C.c_int32
        lib.crxfast_decode_window.argtypes = [C.c_void_p, C.c_void_p, C.c_int32, C.c_int32, C.c_int32, C.c_void_p]
        lib.crxfast_decode_full.restype = C.c_int32
        lib.crxfast_decode_full.argtypes = [C.c_void_p, C.c_int32, C.c_int32, C.c_void_p]
        lib.crxfast_last_rows.restype = C.c_int32
        lib.crxfast_last_rows.argtypes = [C.c_void_p, C.c_void_p, C.c_void_p]
        lib.crxfast_get_camera_info.restype = C.c_int32
        lib.crxfast_get_camera_info.argtypes = [C.c_void_p, C.c_void_p, C.c_int32, C.c_void_p, C.c_void_p]
        lib.crxfast_get_r5m2_meta.restype = C.c_int32
        lib.crxfast_get_r5m2_meta.argtypes = [C.c_void_p, C.c_void_p]
        lib.crxfast_camera_info_path.restype = C.c_int32
        lib.crxfast_camera_info_path.argtypes = [C.c_char_p, C.c_void_p, C.c_int32, C.c_void_p, C.c_void_p]
        lib.crxfast_r5m2_meta_path.restype = C.c_int32
        lib.crxfast_r5m2_meta_path.argtypes = [C.c_char_p, C.c_void_p]
        lib.crxfast_version.restype = C.c_char_p
        lib.crxfast_isa.restype = C.c_char_p
        lib.crxfast_last_error.restype = C.c_char_p
        if lib.crxfast_struct_size(CRXFAST_STRUCT_INFO) != C.sizeof(Info1) or lib.crxfast_struct_size(
            CRXFAST_STRUCT_R5M2_META
        ) != C.sizeof(Meta1):
            sys.exit('struct size mismatch: the library is not the ABI 2 this adapter knows')

    @staticmethod
    def _st(r):
        return STATUS_TO_ABI1.get(r, r)

    def _th(self, threads):
        return self.thread_map.get(threads, threads)

    def last_error(self):
        return self.lib.crxfast_last_error().decode()

    # -- build identity (manifest only)
    def identity(self):
        lib = self.lib
        return {
            'version': lib.crxfast_version().decode(),
            'isa': lib.crxfast_isa().decode(),
            'abi_version': lib.crxfast_abi_version(),
            'info_size': lib.crxfast_struct_size(CRXFAST_STRUCT_INFO),
        }

    def r5m2_meta_size(self):
        return self.lib.crxfast_struct_size(CRXFAST_STRUCT_R5M2_META)

    # -- handle
    def open(self, path):
        """handle (int) or None on failure"""
        h = C.c_void_p()
        return h.value if self.lib.crxfast_open(os.fsencode(path), C.byref(h)) == 0 else None

    def close(self, h):
        self.lib.crxfast_close(h)

    def info(self, h):
        i = Info1()
        r = self.lib.crxfast_get_info(h, C.byref(i))
        return self._st(r), _struct_dict(i)

    def window(self, h, x0, y0, x1, y1, plane_mask=15, threads=1, guard=0, stride=None):
        w = max(x1 - x0, 1)
        stride = w if stride is None else stride
        out = np.full((max(y1 - y0, 1), max(stride, 1)), SENTINEL, np.uint16)
        im = IcImage(out.ctypes.data, w, out.shape[0], stride, IC_U16, IC_CFA_RGGB)
        box = IcBox(x0, y0, x1, y1)
        r = self.lib.crxfast_decode_window(h, C.byref(box), plane_mask, self._th(threads), guard, C.byref(im))
        return self._st(r), out

    def full(self, h, plane_mask, threads, rows, cols, stride=None):
        stride = cols if stride is None else stride
        out = np.full((rows, max(stride, cols)), SENTINEL, np.uint16)
        im = IcImage(out.ctypes.data, cols, rows, stride, IC_U16, IC_CFA_RGGB)
        r = self.lib.crxfast_decode_full(h, plane_mask, self._th(threads), C.byref(im))
        return self._st(r), out

    def last_rows(self, h):
        """(rs, re); (0, 0) when the call fails, which is what ABI 1 gave for a null handle"""
        rs, re = C.c_int32(-7), C.c_int32(-7)
        r = self.lib.crxfast_last_rows(h, C.byref(rs), C.byref(re))
        return (rs.value, re.value) if r == 0 else (0, 0)

    # -- CTMD metadata
    def _info_result(self, r, buf, cap, length, be):
        """ABI 1 shape: status = block length when there is one"""
        st = length.value if r == 0 else self._st(r)
        n = min(st, cap) if st > 1 else 0
        return st, np.frombuffer(buf.raw[:n], np.uint8).copy(), be.value

    def camera_info(self, h, cap, null_buf=False):
        buf = C.create_string_buffer(max(cap, 1))
        length, be = C.c_int32(-7), C.c_int32(-7)
        r = self.lib.crxfast_get_camera_info(h, None if null_buf else buf, cap, C.byref(length), C.byref(be))
        return self._info_result(r, buf, cap, length, be)

    def camera_info_path(self, path, cap, null_buf=False):
        buf = C.create_string_buffer(max(cap, 1))
        length, be = C.c_int32(-7), C.c_int32(-7)
        r = self.lib.crxfast_camera_info_path(
            os.fsencode(path), None if null_buf else buf, cap, C.byref(length), C.byref(be)
        )
        return self._info_result(r, buf, cap, length, be)

    def r5m2_meta(self, h):
        m = Meta1()
        C.memset(C.byref(m), 0xA5, C.sizeof(m))
        r = self.lib.crxfast_get_r5m2_meta(h, C.byref(m))
        return self._st(r), _struct_dict(m)

    def r5m2_meta_path(self, path):
        m = Meta1()
        C.memset(C.byref(m), 0xA5, C.sizeof(m))
        r = self.lib.crxfast_r5m2_meta_path(os.fsencode(path), C.byref(m))
        return self._st(r), _struct_dict(m)


ADAPTERS = {1: Abi1, 2: Abi2}


# ------------------------------------------------------------------------------------------------ inputs


def data_root():
    root = os.environ.get('MAGPIE_DATA')
    if not root:
        sys.exit('set MAGPIE_DATA (the reference outputs live in $MAGPIE_DATA/parity/crxfast)')
    return root


def store():
    d = os.path.join(data_root(), 'parity', 'crxfast')
    os.makedirs(d, exist_ok=True)
    return d


def make_odd_inputs(src):
    """(jpeg path, empty path, missing path) under $MAGPIE_DATA/parity/inputs; the JPEG is the first embedded JPEG
    of the CR3 `src` (from its SOI marker to the next EOI), cut once. The CR3 is only read."""
    d = os.path.join(data_root(), 'parity', 'inputs')
    os.makedirs(d, exist_ok=True)
    jpg = os.path.join(d, 'not_a_cr3.jpg')
    if not os.path.exists(jpg):
        with open(src, 'rb') as f:
            head = f.read(4 << 20)
        i = head.find(b'\xff\xd8\xff')
        j = head.find(b'\xff\xd9', i + 2)
        if i < 0 or j < 0:
            sys.exit('no embedded JPEG found in the first 4 MiB of ' + src)
        with open(jpg, 'wb') as f:
            f.write(head[i : j + 2])
    empty = os.path.join(d, 'empty.bin')
    if not os.path.exists(empty):
        open(empty, 'wb').close()
    return jpg, empty, os.path.join(d, 'does_not_exist.cr3')


def load_inputs():
    """list of dicts {key, path, box (x0,y0,x1,y1 in JPEG px)} (12 f100 frames, then 2 pan-burst frames), plus the
    odd-input paths"""
    with open(os.path.join(data_root(), 'parity', 'inputs.json')) as f:
        d = json.load(f)
    boxes = {}
    files = []
    for r in d['f100_first12']:
        box = tuple(int(v) for v in r['af_boxes'].split(';')[0].split(','))
        boxes[r['name']] = box
        files.append({'key': r['name'], 'path': r['path'], 'box': box})
    for p in d['pan_burst_2frames']:
        name = os.path.basename(p)
        files.append({'key': 'pan_' + name, 'path': p, 'box': boxes.get(name)})
    for r in files:
        if not os.path.isfile(r['path']):
            sys.exit('missing input ' + r['path'])
    return files, make_odd_inputs(files[0]['path'])


def even_clamp(lo, hi, size):
    """[lo, hi) rounded outwards to even and clamped to [0, size)"""
    return max(0, lo & ~1), min(size, (hi + 1) & ~1)


def windows(info, box):
    """name -> (x0, y0, x1, y1) in sensor coordinates (half-open, even), for one frame"""
    W, H = int(info['raw_width']), int(info['raw_height'])
    cx, cy = (W // 2 - 256) & ~1, (H // 2 - 256) & ~1
    w = {
        'centre': (cx, cy, cx + 512, cy + 512),
        'corner': (0, 0, 256, 256),
        'bottom': ((W // 2 - 512) & ~1, H - 64, (W // 2 + 512) & ~1, H),
    }
    if box is not None:
        cl, ct = int(info['cleft']), int(info['ctop'])
        x0, x1 = even_clamp(box[0] + cl, box[2] + cl, W)
        y0, y1 = even_clamp(box[1] + ct, box[3] + ct, H)
        w['afbox'] = (x0, y0, x1, y1)
    return w


# ------------------------------------------------------------------------------------------------ cases


def case_info(ad, files, odd):
    out = {}
    for fr in files:
        h = ad.open(fr['path'])
        r, info = ad.info(h)
        out[f'{fr["key"]}.status'] = r
        for k, v in info.items():
            out[f'{fr["key"]}.{k}'] = v
        ad.close(h)
    return out


def case_window(ad, files, odd):
    out = {}
    for fr in files:
        h = ad.open(fr['path'])
        info = ad.info(h)[1]
        for wn, (x0, y0, x1, y1) in windows(info, fr['box']).items():
            for mask in PLANE_MASKS:
                for th in THREAD_COUNTS:
                    k = f'{fr["key"]}.{wn}.m{mask}.t{th}'
                    r, arr = ad.window(h, x0, y0, x1, y1, mask, th, 0)
                    rs, re = ad.last_rows(h)
                    out[k] = arr
                    out[k + '.status'] = r
                    out[k + '.rows'] = np.array([rs, re], np.int32)
                    out[k + '.box'] = np.array([x0, y0, x1, y1], np.int32)
        ad.close(h)
    return out


def case_guard(ad, files, odd):
    """the guard argument (0 selects the default 32); the first N_FULL frames, centre window, plane mask 15"""
    out = {}
    for fr in files[:N_FULL]:
        h = ad.open(fr['path'])
        x0, y0, x1, y1 = windows(ad.info(h)[1], None)['centre']
        for g in (-1, 0, 8, 32, 64, 200):
            for th in THREAD_COUNTS:
                k = f'{fr["key"]}.g{g}.t{th}'
                r, arr = ad.window(h, x0, y0, x1, y1, 15, th, g)
                rs, re = ad.last_rows(h)
                out[k] = arr
                out[k + '.status'] = r
                out[k + '.rows'] = np.array([rs, re], np.int32)
        ad.close(h)
    return out


def case_full(ad, files, odd):
    out = {}
    for fr in files[:N_FULL]:
        h = ad.open(fr['path'])
        info = ad.info(h)[1]
        r, arr = ad.full(h, 15, 4, int(info['raw_height']), int(info['raw_width']))
        out[fr['key']] = arr
        out[fr['key'] + '.status'] = r
        out[fr['key'] + '.rows'] = np.array(ad.last_rows(h), np.int32)
        ad.close(h)
    return out


def case_camera_info(ad, files, odd):
    out = {}
    for fr in files:
        h = ad.open(fr['path'])
        for form in ('handle', 'path'):
            for cap in (0, 100, 8192):
                if form == 'handle':
                    r, data, be = ad.camera_info(h, cap)
                else:
                    r, data, be = ad.camera_info_path(fr['path'], cap)
                k = f'{fr["key"]}.{form}.cap{cap}'
                out[k + '.status'] = r
                out[k + '.bytes'] = data
                out[k + '.big_endian'] = be
        ad.close(h)
    return out


def case_r5m2_meta(ad, files, odd):
    out = {}
    for fr in files:
        h = ad.open(fr['path'])
        for form, (r, m) in (('handle', ad.r5m2_meta(h)), ('path', ad.r5m2_meta_path(fr['path']))):
            out[f'{fr["key"]}.{form}.status'] = r
            for k, v in m.items():
                out[f'{fr["key"]}.{form}.{k}'] = v
        ad.close(h)
    return out


def case_meta_size(ad, files, odd):
    return {'r5m2_meta_size': ad.r5m2_meta_size()}


def case_errors(ad, files, odd):
    """Status codes only. Open of a missing path, a JPEG and an empty file; argument errors on a good handle; the
    metadata calls on the odd paths; null handles and null buffers."""
    jpg, empty, missing = odd
    out = {}
    for name, p in (('missing', missing), ('jpeg', jpg), ('empty', empty)):
        out[f'open.{name}'] = int(ad.open(p) is not None)  # 1 when a handle came back (it must not)
        out[f'camera_info_path.{name}'] = ad.camera_info_path(p, 0)[0]
        out[f'camera_info_path.{name}.cap8192'] = ad.camera_info_path(p, 8192)[0]
        out[f'r5m2_meta_path.{name}'] = ad.r5m2_meta_path(p)[0]
    fr = files[0]
    h = ad.open(fr['path'])
    info = ad.info(h)[1]
    W, H = int(info['raw_width']), int(info['raw_height'])
    cases = {
        'odd_x0': (3, 0, 64, 64),
        'odd_y1': (0, 0, 64, 63),
        'empty_x': (64, 0, 64, 64),
        'empty_y': (0, 64, 64, 64),
        'inverted': (64, 64, 0, 0),
        'negative': (-2, 0, 64, 64),
        'right_edge_out': (0, 0, W + 2, 64),
        'bottom_edge_out': (0, 0, 64, H + 2),
        'whole_sensor': (0, 0, W, H),
    }
    for name, (x0, y0, x1, y1) in cases.items():
        if name == 'whole_sensor':  # valid, and decodes everything: only the status
            out[f'window.{name}'] = ad.window(h, x0, y0, x1, y1, 15, 4, 0)[0]
        else:
            out[f'window.{name}'] = ad.window(h, x0, y0, x1, y1, 15, 1, 0)[0]
    out['window.stride_short'] = ad.window(h, 0, 0, 64, 64, 15, 1, 0, stride=62)[0]
    out['window.mask0'] = ad.window(h, 0, 0, 64, 64, 0, 1, 0)[0]
    out['window.null_handle'] = ad.window(None, 0, 0, 64, 64, 15, 1, 0)[0]
    out['full.stride_short'] = ad.full(h, 15, 1, 8, 8, stride=W - 2)[0]
    out['full.null_handle'] = ad.full(None, 15, 1, 8, 8)[0]
    out['info.null_handle'] = ad.info(None)[0]
    out['last_rows.null_handle'] = np.array(ad.last_rows(None), np.int32)
    out['camera_info.null_handle'] = ad.camera_info(None, 0)[0]
    out['camera_info.null_buf'] = ad.camera_info(h, 100, True)[0]
    out['camera_info_path.null_buf'] = ad.camera_info_path(fr['path'], 100, True)[0]
    out['r5m2_meta.null_handle'] = ad.r5m2_meta(None)[0]
    ad.close(h)
    ad.close(None)  # crxfast_close(NULL) is a no-op; it must not crash
    return out


CASES = [
    ('info', case_info),
    ('window', case_window),
    ('guard', case_guard),
    ('full', case_full),
    ('errors', case_errors),
    ('camera_info', case_camera_info),
    ('r5m2_meta', case_r5m2_meta),
    ('meta_size', case_meta_size),
]


# ------------------------------------------------------------------------------------------------ driver


def flat(out):
    """case output dict -> {name: np.ndarray} (bytes become uint8 arrays, numbers 0-d arrays)"""
    res = {}
    for k, v in out.items():
        if isinstance(v, (bytes, bytearray)):
            v = np.frombuffer(bytes(v), np.uint8)
        res[k] = np.asarray(v)
    return res


def digest(arrays):
    """sha256 over names, dtypes, shapes and bytes (key order independent)"""
    h = hashlib.sha256()
    for k in sorted(arrays):
        v = arrays[k]
        h.update(f'{k}|{v.dtype.str}|{v.shape}|'.encode())
        h.update(np.ascontiguousarray(v).tobytes())
    return h.hexdigest()


def compare(ref, new):
    """-> list of (field, max_abs, max_rel, n_diff) for fields that differ"""
    bad = []
    for k in sorted(set(ref) | set(new)):
        if k not in ref or k not in new:
            bad.append((k, float('nan'), float('nan'), -1))
            continue
        a, b = ref[k], new[k]
        if a.shape != b.shape or a.dtype != b.dtype:
            bad.append((k, float('nan'), float('nan'), -1))
        elif a.tobytes() != b.tobytes():
            d = np.abs(a.astype(np.float64) - b.astype(np.float64))
            den = np.maximum(np.abs(a.astype(np.float64)), 1e-12)
            bad.append((k, float(np.nanmax(d)), float(np.nanmax(d / den)), int(np.count_nonzero(d))))
    return bad


def load_manifest(d):
    p = os.path.join(d, 'manifest.json')
    if os.path.exists(p):
        with open(p) as f:
            return json.load(f)
    return {}


def run_tags(a):
    m = load_manifest(store())
    t1, t2 = a.tags
    same = 0
    for name, _ in CASES:
        h1, h2 = m.get(f'{name}.{t1}'), m.get(f'{name}.{t2}')
        if h1 is None or h2 is None:
            print(f'MISSING {name}')
            continue
        same += h1 == h2
        print(f'{"SAME" if h1 == h2 else "DIFFERENT"} {name} {t1} {t2}')
    print(f'{same} of {len(CASES)} cases byte-identical between {t1} and {t2}')
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('mode', choices=['record', 'check', 'tags'])
    ap.add_argument('tags', nargs='*', help='for `tags`: the two tags to compare')
    ap.add_argument('--lib', help='path to libcrxfast.so (record, check)')
    ap.add_argument('--tag', default='default', help='name of the build: v3, default, ... (record, check)')
    ap.add_argument('--case', default='', help='run only cases whose name starts with this')
    ap.add_argument('--thread-map', default='', help='ABI 2 only: replace thread counts, e.g. 1:0,4:0 (0 = automatic)')
    ap.add_argument('--adapter', type=int, help='force this adapter instead of the one the library reports')
    a = ap.parse_args()
    if a.mode == 'tags':
        if len(a.tags) != 2:
            ap.error('tags needs two tag names')
        sys.exit(run_tags(a))
    if not a.lib:
        ap.error('--lib is required')
    lib = C.CDLL(a.lib)
    abi = a.adapter or lib.crxfast_abi_version()
    if abi not in ADAPTERS:
        sys.exit(f'no adapter for crxfast ABI {abi}')
    if a.thread_map:
        if abi != 2:
            sys.exit('--thread-map needs the ABI 2 adapter')
        ad = Abi2(lib, {int(k): int(v) for k, v in (p.split(':') for p in a.thread_map.split(','))})
    else:
        ad = ADAPTERS[abi](lib)
    ident = ad.identity()
    d = store()
    manifest = load_manifest(d)
    key = f'build.{a.tag}'
    if a.mode == 'record':
        manifest[key] = ident
    elif key not in manifest:
        sys.exit(f'tag {a.tag} was never recorded')
    elif manifest[key]['isa'] != ident['isa']:
        sys.exit(f'tag {a.tag} was recorded with isa {manifest[key]["isa"]}, this library reports {ident["isa"]}')
    files, odd = load_inputs()
    failed = 0
    for name, fn in CASES:
        if not name.startswith(a.case):
            continue
        out = flat(fn(ad, files, odd))
        f = os.path.join(d, f'{name}.{a.tag}.npz')
        if a.mode == 'record':
            np.savez_compressed(f, **out)
            manifest[f'{name}.{a.tag}'] = digest(out)
            print(f'REC {name} {a.tag}', flush=True)
            continue
        with np.load(f) as z:
            ref = {k: z[k] for k in z.files}
        bad = compare(ref, out)
        for k, mx, rel, n in bad:
            print(f'DIFF {name} {a.tag} {k} max_abs={mx:.6g} max_rel={rel:.6g} n={n}')
        failed += bool(bad)
        if not bad:
            print(f'OK {name} {a.tag}', flush=True)
    if a.mode == 'record':
        with open(os.path.join(d, 'manifest.json'), 'w') as f:
            json.dump(manifest, f, indent=1, sort_keys=True)
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()

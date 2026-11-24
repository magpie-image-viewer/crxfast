# SPDX-License-Identifier: LGPL-2.1-only
"""ctypes binding to libcrxfast (see ../include/crxfast/crxfast.h, ABI 2). Needs numpy.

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

ABI_VERSION = 2

# --- imgcore types (include imgcore/imgcore.h), kept identical to magpie field/imgapi.py (to be created from this
# copy): the structure fields, their order and the numbers below must match the header.
IC_OK, IC_E_ARG, IC_E_NOMEM, IC_E_SMALL, IC_E_IO, IC_E_FORMAT, IC_E_DECODE, IC_E_INTERNAL = (
    0,
    -1,
    -2,
    -3,
    -4,
    -5,
    -6,
    -7,
)
IC_U8, IC_U16, IC_F32 = 1, 2, 3  # ic_pixel


def encode_jpeg(lib, rgb, quality=92, threads=0, restart_mcus=0):
    """Baseline 4:2:0 JPEG bytes of a uint8 (h, w, 3) array (rows may be strided, pixels contiguous), encoded in
    segments on several threads; see crxfast_encode_jpeg in crxfast.h. Needs a library that exports it."""
    if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.strides[2] != 1 or rgb.strides[1] != 3:
        raise ValueError('rgb must be a uint8 array of shape (h, w, 3) with contiguous pixels')
    im = IcImage(rgb.ctypes.data, rgb.shape[1], rgb.shape[0], rgb.strides[0], IC_U8, IC_RGB8)
    buf, n = C.POINTER(C.c_uint8)(), C.c_size_t(0)
    _check(lib, lib.crxfast_encode_jpeg(C.byref(im), quality, threads, restart_mcus, C.byref(buf), C.byref(n)))
    try:
        return C.string_at(buf, n.value)
    finally:
        lib.crxfast_free(buf)


def viewpass(lib, rgb, flags=7, sigma=-1.0, sigma_cap=0.0, threads=0):
    """Light denoise and sharpening pass, in place, on a uint8 (h, w, 3) array (rows may be strided, pixels
    contiguous); returns the luma noise scale s that was used (sigma < 0 measures it, limited to sigma_cap when that
    is > 0). See crxfast_viewpass in crxfast.h. Needs a library that exports it (hasattr(lib, 'crxfast_viewpass'))."""
    if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.strides[2] != 1 or rgb.strides[1] != 3:
        raise ValueError('rgb must be a uint8 array of shape (h, w, 3) with contiguous pixels')
    im = IcImage(rgb.ctypes.data, rgb.shape[1], rgb.shape[0], rgb.strides[0], IC_U8, IC_RGB8)
    p = ViewpassParams(flags, threads, sigma, sigma_cap)
    s = C.c_float(0)
    _check(lib, lib.crxfast_viewpass(C.byref(im), C.byref(p), C.byref(s)))
    return s.value


IC_GREY, IC_RGB8, IC_CFA_RGGB = 1, 2, 3  # ic_layout
META_NA = 1  # CRXFAST_META_NA: not an error, the file has no such data
STRUCT_INFO, STRUCT_R5M2_META, STRUCT_RENDER_PARAMS, STRUCT_SHRINK_PARAMS, STRUCT_VIEWPASS_PARAMS = (
    1,
    2,
    3,
    4,
    5,
)  # enum crxfast_struct
SHRINK_PARAMS_VERSION = 1  # CRXFAST_SHRINK_PARAMS_VERSION
VIEWPASS_CHROMA, VIEWPASS_LUMA, VIEWPASS_SHARPEN = 1, 2, 4  # CRXFAST_VIEWPASS_* flags
RENDER_LUT_N = 16384  # CRXFAST_RENDER_LUT_N


class IcImage(C.Structure):
    """Mirror of ic_image: stride counts elements (not bytes) and may be negative."""

    _fields_ = [
        ('data', C.c_void_p),
        ('width', C.c_int32),
        ('height', C.c_int32),
        ('stride', C.c_ssize_t),
        ('pixel', C.c_int32),
        ('layout', C.c_int32),
    ]


class IcBox(C.Structure):
    """Mirror of ic_box: half-open [x0, x1) x [y0, y1)."""

    _fields_ = [('x0', C.c_int32), ('y0', C.c_int32), ('x1', C.c_int32), ('y1', C.c_int32)]


class CrxError(RuntimeError):
    """A failed call: .status is the negative ic_status."""

    def __init__(self, status, message):
        super().__init__(message)
        self.status = status


# bits of Meta.valid (CRXFAST_R5M2_* in crxfast/ctmd.h)
META_BITS = {
    'power_on_time': 0x001,
    'capture_time': 0x002,
    'format_file_number': 0x004,
    'power_on_file_number': 0x008,
    'wake_file_number': 0x010,
    'power_on_directory_number': 0x020,
    'burst_shot_number': 0x040,
    'image_stabilization_mode': 0x080,
    'af_tracking': 0x100,
    'af_sampling_rate': 0x200,
}


class Info(C.Structure):
    """Mirror of crxfast_info in crxfast/crxfast.h (field order and types must match)."""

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


class Meta(C.Structure):
    """Mirror of crxfast_r5m2_meta in crxfast/ctmd.h (field order and types must match)."""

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


class RenderParams(C.Structure):
    """Mirror of crxfast_render_params in crxfast/crxfast.h (field order and types must match)."""

    _fields_ = [
        ('plane_mask', C.c_int32),
        ('threads', C.c_int32),
        ('black', C.c_float * 4),
        ('white', C.c_float),
        ('wb', C.c_float * 3),
        ('rgb_cam', C.c_float * 9),
        ('lut', C.c_void_p),
    ]


class ShrinkParams(C.Structure):
    """Mirror of crxfast_shrink_params in crxfast/crxfast.h (field order and types must match)."""

    _fields_ = [
        ('version', C.c_int32),
        ('cfa_layout', C.c_int32),
        ('origin_x', C.c_int32),
        ('origin_y', C.c_int32),
        ('threads', C.c_int32),
        ('reserved', C.c_int32),
        ('black', C.c_float * 4),
        ('read_var', C.c_float * 4),
        ('slope', C.c_float),
        ('strength', C.c_float),
    ]


class ViewpassParams(C.Structure):
    """Mirror of crxfast_viewpass_params in crxfast/crxfast.h (field order and types must match)."""

    _fields_ = [
        ('flags', C.c_int32),
        ('threads', C.c_int32),
        ('sigma', C.c_float),
        ('sigma_cap', C.c_float),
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
    return [
        os.path.normpath(os.path.join(root, d, n))
        for d in ('build', os.path.join('build', 'Release'))
        for n in library_names()
    ]


def load(path=None):
    """Loads libcrxfast, declares the function signatures and checks the ABI version."""
    if path is None:
        found = [p for p in candidates() if os.path.isfile(p)]
        if not found:
            raise OSError('libcrxfast not found; tried: ' + ', '.join(candidates()))
        path = found[0]
    lib = C.CDLL(path)
    lib.crxfast_abi_version.restype = C.c_int32
    if lib.crxfast_abi_version() != ABI_VERSION:
        raise OSError('%s: ABI %d, this binding expects ABI %d' % (path, lib.crxfast_abi_version(), ABI_VERSION))
    lib.crxfast_struct_size.restype = C.c_size_t
    lib.crxfast_struct_size.argtypes = [C.c_int32]
    if lib.crxfast_struct_size(STRUCT_INFO) != C.sizeof(Info) or lib.crxfast_struct_size(STRUCT_R5M2_META) != C.sizeof(
        Meta
    ):
        raise OSError(
            '%s: struct sizes %d / %d, this binding expects %d / %d'
            % (
                path,
                lib.crxfast_struct_size(STRUCT_INFO),
                lib.crxfast_struct_size(STRUCT_R5M2_META),
                C.sizeof(Info),
                C.sizeof(Meta),
            )
        )
    for name in (
        'open',
        'get_info',
        'decode_window',
        'decode_full',
        'last_rows',
        'get_camera_info',
        'get_r5m2_meta',
        'camera_info_path',
        'r5m2_meta_path',
    ):
        getattr(lib, 'crxfast_' + name).restype = C.c_int32  # ic_status
    lib.crxfast_open.argtypes = [C.c_char_p, C.POINTER(C.c_void_p)]
    lib.crxfast_close.argtypes = [C.c_void_p]
    lib.crxfast_close.restype = None
    lib.crxfast_get_info.argtypes = [C.c_void_p, C.POINTER(Info)]
    lib.crxfast_decode_window.argtypes = [
        C.c_void_p,
        C.POINTER(IcBox),
        C.c_int32,
        C.c_int32,
        C.c_int32,
        C.POINTER(IcImage),
    ]
    lib.crxfast_decode_full.argtypes = [C.c_void_p, C.c_int32, C.c_int32, C.POINTER(IcImage)]
    if hasattr(lib, 'crxfast_render'):
        lib.crxfast_render.restype = C.c_int32
        lib.crxfast_render.argtypes = [C.c_void_p, C.POINTER(IcBox), C.POINTER(RenderParams), C.POINTER(IcImage)]
    if hasattr(lib, 'crxfast_shrink_hf'):
        lib.crxfast_shrink_hf.restype = C.c_int32
        lib.crxfast_shrink_hf.argtypes = [C.POINTER(IcImage), C.POINTER(ShrinkParams), C.POINTER(IcImage)]
    if hasattr(lib, 'crxfast_viewpass'):
        lib.crxfast_viewpass.restype = C.c_int32
        lib.crxfast_viewpass.argtypes = [C.POINTER(IcImage), C.POINTER(ViewpassParams), C.POINTER(C.c_float)]
        if lib.crxfast_struct_size(STRUCT_VIEWPASS_PARAMS) != C.sizeof(ViewpassParams):
            raise RuntimeError('%s: crxfast_viewpass_params size mismatch' % getattr(lib, '_name', 'crxfast'))
    if hasattr(lib, 'crxfast_encode_jpeg'):
        lib.crxfast_encode_jpeg.restype = C.c_int32
        lib.crxfast_encode_jpeg.argtypes = [
            C.POINTER(IcImage),
            C.c_int32,
            C.c_int32,
            C.c_int32,
            C.POINTER(C.POINTER(C.c_uint8)),
            C.POINTER(C.c_size_t),
        ]
        lib.crxfast_free.restype = None
        lib.crxfast_free.argtypes = [C.c_void_p]
    lib.crxfast_last_rows.argtypes = [C.c_void_p, C.POINTER(C.c_int32), C.POINTER(C.c_int32)]
    lib.crxfast_last_error.restype = C.c_char_p
    lib.crxfast_get_camera_info.argtypes = [
        C.c_void_p,
        C.c_char_p,
        C.c_int32,
        C.POINTER(C.c_int32),
        C.POINTER(C.c_int32),
    ]
    lib.crxfast_get_r5m2_meta.argtypes = [C.c_void_p, C.POINTER(Meta)]
    lib.crxfast_camera_info_path.argtypes = [
        C.c_char_p,
        C.c_char_p,
        C.c_int32,
        C.POINTER(C.c_int32),
        C.POINTER(C.c_int32),
    ]
    lib.crxfast_r5m2_meta_path.argtypes = [C.c_char_p, C.POINTER(Meta)]
    lib.crxfast_version.restype = C.c_char_p
    lib.crxfast_isa.restype = C.c_char_p
    return lib


def _err(lib):
    return lib.crxfast_last_error().decode(errors='replace')


def _encode(path):
    return os.fsencode(os.fspath(path))


def _check(lib, st, what=''):
    if st < 0:
        raise CrxError(st, (what + ': ' if what else '') + _err(lib))
    return st


def open(lib, path):
    h = C.c_void_p()
    _check(lib, lib.crxfast_open(_encode(path), C.byref(h)), str(path))
    return h.value


def close(lib, h):
    lib.crxfast_close(h)


def info(lib, h):
    i = Info()
    _check(lib, lib.crxfast_get_info(h, C.byref(i)))
    return i


def _bayer(arr):
    """ic_image over a uint16 array with contiguous rows (the row stride may be wider than the width)."""
    return IcImage(arr.ctypes.data, arr.shape[1], arr.shape[0], arr.strides[0] // 2, IC_U16, IC_CFA_RGGB)


def decode_window(lib, h, x0, y0, x1, y1, plane_mask=15, threads=1, guard=0, out=None):
    """Bayer mosaic of the sensor window [x0,x1) x [y0,y1) (all even) as uint16 (y1-y0, x1-x0).
    guard 0 selects the library default (32), which is what keeps the window bit-identical to a
    full-frame decode; smaller guards are not. threads 0 uses all cores."""
    if out is None:
        out = np.zeros((y1 - y0, x1 - x0), dtype=np.uint16)
    if out.dtype != np.uint16 or out.shape != (y1 - y0, x1 - x0) or out.strides[1] != 2:
        raise ValueError('out must be a uint16 array of shape (y1-y0, x1-x0) with contiguous rows')
    im = _bayer(out)
    _check(lib, lib.crxfast_decode_window(h, C.byref(IcBox(x0, y0, x1, y1)), plane_mask, threads, guard, C.byref(im)))
    return out


def decode_full(lib, h, plane_mask=15, threads=1):
    i = info(lib, h)
    out = np.zeros((i.raw_height, i.raw_width), dtype=np.uint16)
    im = _bayer(out)
    _check(lib, lib.crxfast_decode_full(h, plane_mask, threads, C.byref(im)))
    return out


def render(lib, h, box, lut, black, white, wb, rgb_cam, plane_mask=15, threads=1, out=None):
    """RGB8 render of the sensor box (x0, y0, x1, y1) as uint8 (y1-y0, x1-x0, 3); see crxfast_render in crxfast.h.
    black: 4 levels in CRX plane order R, G1, G2, B; wb: R, G, B multipliers; rgb_cam: 3 x 3 camera to linear sRGB;
    lut: uint8 array of RENDER_LUT_N entries."""
    x0, y0, x1, y1 = box
    lut = np.ascontiguousarray(lut, dtype=np.uint8)
    if lut.shape != (RENDER_LUT_N,):
        raise ValueError('lut must have %d entries' % RENDER_LUT_N)
    if out is None:
        out = np.zeros((y1 - y0, x1 - x0, 3), dtype=np.uint8)
    if out.dtype != np.uint8 or out.shape != (y1 - y0, x1 - x0, 3) or out.strides[2] != 1 or out.strides[1] != 3:
        raise ValueError('out must be a uint8 array of shape (y1-y0, x1-x0, 3) with contiguous rows')
    p = RenderParams()
    p.plane_mask, p.threads, p.white = plane_mask, threads, white
    p.black[:] = [float(v) for v in black]
    p.wb[:] = [float(v) for v in wb]
    p.rgb_cam[:] = [float(v) for v in np.asarray(rgb_cam, np.float32).reshape(9)]
    p.lut = lut.ctypes.data
    im = IcImage(out.ctypes.data, x1 - x0, y1 - y0, out.strides[0], IC_U8, IC_RGB8)
    _check(lib, lib.crxfast_render(h, C.byref(IcBox(x0, y0, x1, y1)), C.byref(p), C.byref(im)))
    return out


def shrink_hf(lib, mosaic, cfa_layout, origin, black, read_var, slope, strength=1.0, threads=1, out=None):
    """Noise-model shrink of the finest wavelet level of a decoded uint16 mosaic; see crxfast_shrink_hf in crxfast.h.
    origin: sensor (x, y) of the mosaic's pixel (0, 0); black and read_var: 4 values in CRX plane order R, G1, G2, B;
    slope: shot-noise slope; strength: k (1 = Wiener). out defaults to a new array; out=mosaic works in place."""
    if out is None:
        out = np.zeros_like(mosaic)
    for a in (mosaic, out):
        if a.dtype != np.uint16 or a.ndim != 2 or a.strides[1] != 2:
            raise ValueError('mosaic and out must be uint16 2-D arrays with contiguous rows')
    p = ShrinkParams()
    p.version, p.cfa_layout, p.origin_x, p.origin_y, p.threads = (
        SHRINK_PARAMS_VERSION,
        cfa_layout,
        origin[0],
        origin[1],
        threads,
    )
    p.black[:] = [float(v) for v in black]
    p.read_var[:] = [float(v) for v in read_var]
    p.slope, p.strength = float(slope), float(strength)
    _check(lib, lib.crxfast_shrink_hf(C.byref(_bayer(mosaic)), C.byref(p), C.byref(_bayer(out))))
    return out


def r5m2_meta(lib, path):
    """CTMD CameraInfo fields of an R5 Mark II file, read by path (no LibRaw open, about 0.01 ms warm).
    Returns a Meta, or None when the file is not an R5 Mark II / has no CameraInfo block; raises
    CrxError on a read error. Fields are valid only where the matching META_BITS bit is set in
    .valid. The path form does not check the camera model; the caller does."""
    m = Meta()
    r = _check(lib, lib.crxfast_r5m2_meta_path(_encode(path), C.byref(m)), str(path))
    return None if r == META_NA else m


def camera_info(lib, path):
    """Raw CameraInfo block (4608 bytes on the R5 Mark II) and its byte order ('<' or '>') by path,
    or None when not available."""
    be, n = C.c_int32(0), C.c_int32(0)
    r = _check(lib, lib.crxfast_camera_info_path(_encode(path), None, 0, C.byref(n), C.byref(be)), str(path))
    if r == META_NA:
        return None
    buf = C.create_string_buffer(n.value)
    _check(lib, lib.crxfast_camera_info_path(_encode(path), buf, n.value, C.byref(n), C.byref(be)), str(path))
    return buf.raw, ('>' if be.value else '<')


class Frame:
    """One open CR3 file. Use as a context manager, or call close()."""

    def __init__(self, lib, path):
        self.lib = lib
        self.h = None
        self.h = open(lib, path)
        self.info = info(lib, self.h)

    def window(self, x0, y0, x1, y1, plane_mask=15, threads=1, out=None):
        return decode_window(self.lib, self.h, x0, y0, x1, y1, plane_mask, threads, 0, out)

    def render(self, box, lut, black, white, wb, rgb_cam, plane_mask=15, threads=1, out=None):
        return render(self.lib, self.h, box, lut, black, white, wb, rgb_cam, plane_mask, threads, out)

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

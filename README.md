# crxfast

A fast decoder for Canon CR3 raw files (the CRX codec, C-RAW and full RAW) that decodes a
**window of the sensor** instead of the whole frame and returns the Bayer mosaic in sensor
coordinates. It is a shared library with a plain C API, so it can be used from C, C++ or Python
(ctypes binding included).

It was written for the Magpie focus viewer, which needs a few hundred pixels around the AF point of
thousands of frames: decoding only the rows up to the bottom of the window, with the samples
bit-identical to LibRaw's, cuts the decode time of such a window to about half of LibRaw's full
unpack at one thread, and further with threads.

What it does:

- parses the CR3 file itself (container, EXIF, Canon makernotes, colour data; see Credits)
  and reports sizes, crop, margins, CFA layout, black and white levels, white balance and colour
  matrices;
- decodes a sensor window `[x0, x1) x [y0, y1)` or the full sensor. Rows below the window are
  never read; rows above it are entropy-decoded only. Colour planes can be selected (for
  example green only);
- decodes the subband bitstreams and the per-plane inverse wavelet of one frame on several
  threads if asked to;
- reads the file with `pread()` (`ReadFile()` on Windows), opened read-only.

Tested on files from the Canon EOS R5 Mark II (single tile, 14 bit). Multi-tile
images (some other bodies) are rejected with an error rather than decoded untested.

## Build

Needs CMake 3.16 or newer and a C++17 compiler. The library has no dependency besides imgcore (fetched by
CMake). LibRaw is only needed for the reference tools, with `-DCRXFAST_LIBRAW_REFERENCE=ON`.

Linux / macOS:

    cmake -B build
    cmake --build build -j

Windows (Visual Studio 2019 or newer):

    cmake -B build
    cmake --build build --config Release

The result is `build/libcrxfast.so` (`build/Release/crxfast.dll` with Visual Studio,
`libcrxfast.dylib` on macOS) and the `crxbench` tool.

Options:

| Option | Default | Meaning |
|---|---|---|
| `CRXFAST_LIBRAW_REFERENCE` | `OFF` | Fetch LibRaw and build the reference tool `crxbench` (not part of the library) |
| `LIBRAW_DIR` | empty | With the reference option: compile this LibRaw source tree (0.21 or newer) instead of downloading the release |
| `CRXFAST_LIBRAW_VERSION` | `0.22.1` | With the reference option: LibRaw release tag to download |
| `CRXFAST_MARCH` | `native` (GCC/Clang), none (MSVC) | `-march` value (`x86-64-v3` for a library that runs on Intel Skylake and AMD Zen 1 and later), or `generic` for a portable build of the compiler's default target; with MSVC an `/arch:` value such as `AVX2` (`x86-64-v3` and `x86-64-v4` map to `AVX2` and `AVX512`) |
| `CRXFAST_TOOLS` | `ON` | Build `crxmeta` (and `crxbench` with the reference option) |
| `CRXFAST_BUILD_TESTS` | `OFF` | Build and register `test_prune` and `test_cpu_opt` and the Python tests (run with `ctest`) |
| `FETCHCONTENT_BASE_DIR` | inside the build dir | Where the downloads are kept (standard CMake option) |

**The default build runs only on the class of CPU that built it.** `-march=native` lets the compiler use every
instruction the building CPU has (AVX-512 on a Zen 4 or Zen 5, for instance), so a library built on one machine can
fail on an older or smaller CPU. For a library you copy to other machines build with `-DCRXFAST_MARCH=x86-64-v3`
(AVX2, BMI2, FMA: Intel Skylake and AMD Zen 1 and later, about the same speed) or `generic` (any x86-64 CPU).
A library whose ISA the running CPU lacks does not crash: `src/cpucheck.cpp` (the one file compiled without the
target flags) compares the ISA of the build with the CPU at load time (a message on stderr from GCC and Clang
builds) and at every call, and each call except `crxfast_close` and the getters of a handle returns
`CRXFAST_E_CPU` (-100) with the message `this crxfast build needs AVX-512 (avx512f ...) which this CPU lacks;
rebuild with CRXFAST_MARCH=x86-64-v3 or native on this machine` in `crxfast_last_error()`. `crxfast_check_cpu()` runs
the check alone. The environment variable `CRXFAST_TEST_CPU_FAIL=1` forces the failure (for tests; `ctest` runs
`test_cpu_check`). The Windows (MSVC) check uses CPUID and tests only the instruction sets `/arch:AVX2` and
`/arch:AVX512` emit; on other CPU architectures there is nothing to check.

`crxfast_isa()` reports what the library was compiled for (`znver5`, `znver4`, `x86-64-v4`,
`x86-64-v3`, `arm64` or `generic`). The hot loop is scalar integer code, so the target only buys a
few percent (BMI/LZCNT instructions); a `generic` build is fully supported and produces the same
pixels.

With the reference option, `LIBRAW_NOTHREADS` changes the layout of the LibRaw class, so a LibRaw given with
`LIBRAW_DIR` is compiled by this build rather than linked as a prebuilt library.

## API

See [include/crxfast/crxfast.h](include/crxfast/crxfast.h), [crxfast/ctmd.h](include/crxfast/ctmd.h)
and [crxfast/afring.h](include/crxfast/afring.h) for the full
description. ABI 2: every call returns an `ic_status` of [imgcore](https://github.com/magpie-image-viewer/imgcore)
(`IC_OK` 0, `IC_E_ARG` -1, `IC_E_NOMEM` -2, `IC_E_IO` -4, `IC_E_FORMAT` -5, `IC_E_DECODE` -6, ...), images and
boxes are `ic_image` and `ic_box`.

```c
ic_status crxfast_open(const char *path, crxfast_handle **out);   /* *out is NULL on failure */
ic_status crxfast_get_info(const crxfast_handle *h, crxfast_info *info);
ic_status crxfast_decode_window(crxfast_handle *h, const ic_box *win, int32_t plane_mask,
                                int32_t threads, int32_t guard, ic_image *out);   /* IC_U16 IC_CFA_RGGB */
ic_status crxfast_decode_full(crxfast_handle *h, int32_t plane_mask, int32_t threads, ic_image *out);
ic_status crxfast_last_rows(const crxfast_handle *h, int32_t *rs, int32_t *re);
void crxfast_close(crxfast_handle *h);
const char *crxfast_last_error(void);    /* per thread, set by a failed call */
const char *crxfast_version(void);
const char *crxfast_isa(void);
int32_t crxfast_abi_version(void);       /* CRXFAST_ABI_VERSION, 2 */
size_t  crxfast_struct_size(int32_t id); /* CRXFAST_STRUCT_INFO, CRXFAST_STRUCT_R5M2_META */

/* R5 Mark II CTMD CameraInfo (crxfast/ctmd.h); IC_OK, CRXFAST_META_NA (1, no data) or < 0 */
ic_status crxfast_get_camera_info(const crxfast_handle *h, uint8_t *buf, int32_t cap,
                                  int32_t *length, int32_t *big_endian);
ic_status crxfast_get_r5m2_meta(const crxfast_handle *h, crxfast_r5m2_meta *meta);
ic_status crxfast_camera_info_path(const char *path, uint8_t *buf, int32_t cap,
                                   int32_t *length, int32_t *big_endian);
ic_status crxfast_r5m2_meta_path(const char *path, crxfast_r5m2_meta *meta);

/* Optional Canon AF history as JSON (crxfast/afring.h); queried on demand */
ic_status crxfast_af_history_path(const char *path, char *buf, int32_t cap, int32_t *length);
```

- Coordinates are sensor coordinates (`raw_width` x `raw_height`, margins included) and must be
  even. `cleft`, `ctop`, `cwidth`, `cheight` in `crxfast_info` give the visible image inside the
  sensor.
- `plane_mask` bit p selects CRX plane p (0 = R, 1 = G1, 2 = G2, 3 = B for `cfa_layout` 0);
  pixels of planes that are not selected are left untouched in `out`. `out` is an `IC_U16`
  `IC_CFA_RGGB` image at least as large as the window (window pixel (x0, y0) lands at (0, 0)); its stride
  counts elements and may be negative. Green only is mask 6.
- `guard` is the number of extra sensor rows decoded above and below the window; pass 0 for the
  default of 32. The default is what makes a window identical to the same pixels of a full-frame
  decode; smaller guards are not.
- `threads` 0 uses all cores (a shared pool of the library), 1 decodes on the calling thread. For batches of
  frames, one frame per thread with `threads` = 1 gives the best throughput; more threads lower the
  latency of a single frame.
- A handle may be used by one thread at a time; different handles are independent.
- `crxfast_info.canon_black` holds Canon's per-channel black levels (makernote
  ChannelBlackLevel) in LibRaw colour-index order R, G, B, G2; `maximum` is the coded range
  (16383 for 14-bit files, the same as LibRaw's `white_level` before unpack) and `canon_white`
  Canon's NormalWhiteLevel. LibRaw computes its own black level from the optical-black area
  during `unpack()`, which crxfast does not run; see the header comment on `black`.

- R5 Mark II metadata: `crxfast_get_r5m2_meta()` fills a struct of raw numbers (burst shot
  number, power-on and capture time, file numbers, image stabilization mode, and the newest AF
  tracking record) with a `valid` mask; `crxfast_get_camera_info()` copies the raw 4608-byte
  CameraInfo block. Both are parsed on demand, so `crxfast_open()` is not slower. The handle
  forms return 1 for files whose model is not the R5 Mark II. The `_path` forms read the file
  directly with a few `pread` calls and no LibRaw open (about 0.01 ms warm against 3 ms for
  `crxfast_open()`); they do not check the model, the caller does. The ABI version is 2;
  `crxfast_version()` is `crxfast 0.3.0`. See
  [notes/r5m2-ctmd-meta.md](notes/r5m2-ctmd-meta.md). Check `crxfast_struct_size(CRXFAST_STRUCT_R5M2_META)` against
  your struct. `tools/crxmeta` prints the
  fields of files.

- CR3 metadata as JSON text: `crxfast_read_meta()` (open handle), `crxfast_read_meta_path()` (no open, about 0.1 ms
  warm) and `crxfast_read_meta_buf()` (header bytes the caller holds) read the CMT1, CMT2 and CMT3 TIFF blocks of the
  CR3 header and the Canon binary sub-directories in them, and write one JSON object with ExifTool's tag names
  and values (focus mode, AF boxes and sizes, lens, exposure, picture style, AF configuration and more; the list is in
  [include/crxfast/meta.h](include/crxfast/meta.h)). The output is NUL terminated; pass `buf` and `cap`, `*length`
  gets the size, and a too-small buffer returns `IC_E_SMALL` with nothing copied. Flags: `CRXFAST_META_PARTIAL`
  (a value missing from a table prints ExifTool's "Unknown (N)" instead of failing) and `CRXFAST_META_MORE` (the
  second tier: R5 Mark II and RF tags, lens limits, focus bracketing, `RawBitDepth`, focal-plane resolution, body and lens serial numbers, body firmware, CTMD
  keys of an R5 Mark II). Status `CRXFAST_META_UNSUPPORTED` (2) means the reader is unsure and the caller should ask
  ExifTool; `crxfast_last_error()` has the reason. The value tables are generated from ExifTool's Canon tables by
  `tools/gen_meta_tables.pl` (see [NOTICE.md](NOTICE.md)); building needs neither Perl nor ExifTool. No new struct and no ABI change:
  the ABI version stays 2.

- Canon AF history: `crxfast_af_history_path()` returns the available ring records, AF-image dimensions,
  source, layout and crop metadata as JSON. It reports absent, malformed and geometry-unavailable states
  separately; see [include/crxfast/afring.h](include/crxfast/afring.h) for the schema, supported bodies
  and limitations. The raw-centre meaning and crop mapping are unverified. Multi-image RAW Burst files
  use only the first CTMD sample; its association with later images is unverified.

- Shrink of the finest wavelet level: `crxfast_shrink_hf(in, params, out)` takes a decoded Bayer mosaic (a full decode
  of a window, `IC_U16` `IC_CFA_RGGB`) and a `crxfast_shrink_params` (parameters version 1: CFA layout, mosaic origin,
  per-plane black level and read variance, shot-noise slope `a`, strength `k`) and scales the three finest high bands
  of each plane's 5/3 transform by a local Wiener gain from the noise model `a m + b` before the inverse. It is the
  alternative to `CRXFAST_PRUNE_HF`, which zeroes those bands (`k` very large gives the same pixels to within
  0.35 DN rms); a window decoded once serves the unshrunk and the shrunk reading. In place is allowed, the result does not
  depend on `threads`. Check `crxfast_struct_size(CRXFAST_STRUCT_SHRINK_PARAMS)`; ABI version stays 2.
  `tests/test_shrink.py` (ctest `test_shrink`) compares it with a numpy reference.

Python:

```python
import sys; sys.path.insert(0, 'python')
import crxfast
lib = crxfast.load()            # CRXFAST_LIB, else build/ or build/Release/
with crxfast.Frame(lib, 'IMG_0001.CR3') as f:
    i = f.info
    bayer = f.window(3936, 2422, 4142, 2628, threads=4)   # numpy uint16 (206, 206)
```

`load()` checks `crxfast_abi_version()` and `crxfast_struct_size()` against the binding; a failed call raises `crxfast.CrxError` (`.status` is the `ic_status`). `crxfast.r5m2_meta(lib, path)` and `crxfast.camera_info(lib, path)` wrap the metadata calls (`None` when not available).

## Verification

crxfast is only useful if its pixels are exactly LibRaw's, so every change was checked pixel for
pixel. The comparison tools below (`crxbench`, `tools/window_all.py`) need a build with
`-DCRXFAST_LIBRAW_REFERENCE=ON`. The CR3 open (`src/cr3open.cpp`) was checked field for field against LibRaw's
on 1173 R1, R5 and R5 Mark II files, with 0 differences:

- **Windows around the AF point.** `crxbench dump LIST OUTDIR` decodes, for every file of a list,
  the window around a box plus a 32-pixel margin and the optical-black strip, and writes them in a
  simple dump format. The same dumps were produced by a reference decoder: LibRaw 0.22 with a small
  patch that restricts its CRX decoder to a row window and a plane mask (the patch is not part of
  this repository and is not needed to build or use crxfast).
  `python tools/compare_crops.py REF_DIR OUT_DIR` compares the two sets.
  On 765 R5 Mark II frames (ISO 400 to 12800): 307,530,360 pixels compared, **0 differences**,
  for builds targeting znver5, znver4, x86-64-v3 and generic x86-64, and with 8 threads inside
  each frame.
- **Full frame.** `crxbench full FILE [threads] [mask]` decodes the whole sensor and compares it
  with a stock LibRaw `unpack()` in the same process (all planes, or only the selected ones).
- **Single window.** `crxbench window FILE x0 y0 x1 y1 [threads]` compares a window with the same
  pixels of LibRaw's decode; `tools/window_all.py LIST crxbench` runs it over a list and reports
  timings per ISO.

The packaged build in this repository (`-march=native` and `generic`) reproduces the reference dumps of a 40-frame subset exactly (19,231,700 pixels, 0
differences, 1 and 8 threads per frame) and matches stock LibRaw's full-frame unpack.

## Performance

Measured on an AMD Zen 5 desktop, R5 Mark II files of 8480 x 5650 sensor pixels, a window around
the AF point with a 32-pixel margin, files in the page cache. "Decode" excludes
`crxfast_open()` (about 3-6 ms, mostly the container parsing).

| Case | crxfast | LibRaw 0.22 (patched row window) |
|---|---|---|
| Window decode, 1 thread, mean of 765 frames | 71 ms | 130 ms |
| Window, 40 frames, 1 frame at a time, throughput | 76-79 ms/frame | 134-135 ms/frame |
| Window, 40 frames, 8 frames in parallel | 13.8 ms/frame | 24 ms/frame |
| Window, 765 frames, 16 frames in parallel | 13.5-14.5 ms/frame | 20-22 ms/frame |
| Full sensor, 1 thread | 193 ms | 332 ms (stock `unpack()`) |
| Full sensor, 8-16 threads in one frame | 55-70 ms | - |

Threads inside one frame (window decode, mean of 40 frames): 1 thread 83.5 ms, 2 threads 53.8 ms,
4 threads 34.4 ms, 8 threads 29.5 ms, 16 threads 25.2 ms. Decoding only the two green planes
(mask 6) takes 37 ms on one thread and 15 ms on eight.

The cost of a window depends mostly on how far down the sensor its bottom edge is, because all rows
above it must be entropy-decoded; its width hardly matters.

By target (40 frames, 1 thread, decode only): znver5 69.1 ms, znver4 68.8 ms, x86-64-v3 73.5 ms,
generic 71.8 ms.

## Limitations

- Only single-tile, four-plane CRX images (encType 0 or 1) are decoded; other layouts return an
  error.
- On Windows, paths go through the ANSI code page (`CreateFileA`), so paths with characters outside it cannot be opened.
- The Windows (MSVC) build is written for but has not been compiled or tested yet.

## Licence

GNU Lesser General Public License version 2.1 only (`LGPL-2.1-only`), see [LICENSE](LICENSE).
The decoder is derived from LibRaw's `src/decoders/crx.cpp` (Copyright 2018-2019 Alexey
Danilchenko, Copyright 2019 Alex Tutubalin, LibRaw LLC). LibRaw's code was used in the development of
crxfast: the CRX decoder and the CR3 container and colour handling (`src/cr3open.cpp`, including the
Canon colour-matrix table that originates from Adobe) were ported from it, and the library no longer
links LibRaw. LibRaw is offered under the LGPL 2.1 or the CDDL 1.0; crxfast takes the LGPL 2.1. Details
and credits are in [NOTICE.md](NOTICE.md).

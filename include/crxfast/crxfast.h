/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast - fast windowed decoder for Canon CR3 (CRX codec) raw images.
 *
 * Copyright (C) 2018-2019 Alexey Danilchenko
 * Copyright (C) 2019 Alex Tutubalin, LibRaw LLC
 * The entropy decoder, dequantisation and inverse wavelet are derived from LibRaw's
 * src/decoders/crx.cpp; the CR3 container and colour handling of src/cr3open.cpp follows LibRaw's too.
 * This file is distributed under the GNU Lesser General Public
 * License version 2.1 only (see LICENSE and NOTICE.md).
 *
 * Container parsing (ISO BMFF boxes, EXIF, Canon makernotes, colour data) is done by the
 * library itself (src/cr3open.cpp); LibRaw is not linked. The decode reads the mdat bytes
 * directly with pread() (ReadFile() on Windows). The file is only ever opened for reading.
 *
 * Paths are passed to the operating system as narrow strings: UTF-8 bytes on Linux and macOS,
 * the ANSI code page on Windows (CreateFileA).
 *
 * Errors: a failed call returns a negative ic_status (IC_E_ARG for a bad argument, IC_E_IO when a file cannot be
 * opened or read, IC_E_FORMAT when the file is not a CR3 or its header is unsupported, IC_E_DECODE when the coded
 * data is corrupt, IC_E_NOMEM, IC_E_INTERNAL) and crxfast_last_error() holds the message for the calling thread.
 */
#ifndef CRXFAST_CRXFAST_H
#define CRXFAST_CRXFAST_H

#include "imgcore/imgcore.h"

#include <stddef.h>
#include <stdint.h>

/* Bumped whenever crxfast_info or a function signature changes (adding a function does not). ABI 2: every export
 * returns an ic_status (see imgcore/imgcore.h), images and boxes are ic_image and ic_box, threads 0 = all cores. */
#define CRXFAST_ABI_VERSION 2

/* plane_mask flags:
 * Bits 0..3 select planes (0 = R, 1 = G1, 2 = G2, 3 = B).
 * Bit 7 (0x80): CRXFAST_PRUNE_HF - prune Level 0 high-frequency subbands (bands 7, 8, 9).
 * Skips entropy decoding and dequantization of bands 7, 8, 9; synthesizes the smooth base. */
#define CRXFAST_PRUNE_HF 0x80

#ifdef _WIN32
#ifdef CRXFAST_BUILD_DLL
#define CRXFAST_API __declspec(dllexport)
#else
#define CRXFAST_API
#endif
#else
#define CRXFAST_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct crxfast_handle crxfast_handle;

typedef struct crxfast_info {
    int raw_width, raw_height;    /* sensor (Bayer mosaic) size, as LibRaw raw_width/raw_height */
    int plane_width, plane_height; /* raw_width/2, raw_height/2 */
    int cleft, ctop, cwidth, cheight; /* LibRaw raw_inset_crops[0]: the visible image within the sensor */
    int left_margin, top_margin, width, height; /* LibRaw sizes.left_margin, top_margin, width, height */
    int nbits;                    /* bit depth of the coded samples (14 for the R5 II) */
    int maximum;                  /* (1 << nbits) - 1 */
    int cfa_layout;               /* 0: RG/GB, 1: GR/BG, 2: GB/RG, 3: BG/GR (CRX plane order R, G1, G2, B) */
    unsigned filters;             /* LibRaw idata.filters */
    int black;                    /* LibRaw color.black after open: 0 for the R5 II. LibRaw::unpack() later sets
                                 * black = canon_black[0] (2048 on the R5 II); crxfast never runs unpack, so use
                                 * canon_black[] / canon_white for the levels of the decoded samples. */
    int cblack[4];                /* LibRaw color.cblack[0..3] after open */
    int canon_black[4];           /* Canon makernotes ChannelBlackLevel[0..3] in LibRaw colour-index order:
                                 * [0] R, [1] G on the red rows, [2] B, [3] G on the blue rows (LibRaw stores the
                                 * camera's R, G, G, B values through RGGB_2_RGBG) */
    int canon_white;              /* Canon makernotes NormalWhiteLevel */
    float cam_mul[4];             /* camera white balance multipliers (LibRaw color.cam_mul) */
    float pre_mul[4];             /* LibRaw color.pre_mul */
    float rgb_cam[3][4];          /* LibRaw color.rgb_cam */
    float cam_xyz[4][3];          /* LibRaw color.cam_xyz */
    int levels;                   /* wavelet levels (3 for C-RAW) */
    int nplanes;                  /* 4 */
    int iso;                      /* other.iso_speed */
    float shutter, aperture, focal_len;
    int cr3_version;              /* CRX header version (0x200) */
    int enc_type;                 /* CRX encType (0 for C-RAW) */
    int tiles_x, tiles_y;         /* CRX tile grid (1 x 1 for the R5 II) */
} crxfast_info;

enum crxfast_struct {
    CRXFAST_STRUCT_INFO = 1,
    CRXFAST_STRUCT_R5M2_META = 2,
    CRXFAST_STRUCT_RENDER_PARAMS = 3,
    CRXFAST_STRUCT_SHRINK_PARAMS = 4,
    CRXFAST_STRUCT_VIEWPASS_PARAMS = 5
};

/* CRXFAST_ABI_VERSION of the built library (2). */
CRXFAST_API int32_t crxfast_abi_version(void);
/* sizeof of the struct with this crxfast_struct id, for bindings to check; 0 for an unknown id. The meta struct is
 * declared in crxfast/ctmd.h. */
CRXFAST_API size_t crxfast_struct_size(int32_t id);
/* Message of the last failed call on the calling thread (empty after a success). */
CRXFAST_API const char *crxfast_last_error(void);
CRXFAST_API const char *crxfast_version(void);
/* Instruction set the library was compiled for: the CRXFAST_ISA build setting if one was given,
 * else derived from the compiler's target macros ("znver5", "znver4", "x86-64-v4", "x86-64-v3",
 * "arm64", "generic"). */
CRXFAST_API const char *crxfast_isa(void);

/* Status of every call (other than the getters above and crxfast_close) when this CPU lacks an instruction set the
 * library was compiled for (a -march=native build moved to an older CPU): CRXFAST_E_CPU, a code outside the ic_status
 * enum, with the missing features and the rebuild advice in crxfast_last_error(). The check runs before any code
 * compiled for the target ISA, so the call fails instead of raising SIGILL. */
#define CRXFAST_E_CPU (-100)
/* The same check on its own: IC_OK (0) when this CPU can run the library, else CRXFAST_E_CPU with the message in
 * crxfast_last_error(). A binding calls it once after loading the library. The environment variable
 * CRXFAST_TEST_CPU_FAIL=1 (any non-empty value except 0) makes it fail, for tests. */
CRXFAST_API ic_status crxfast_check_cpu(void);

/* Opens a CR3 file: parses the CR3 container and reads the CRX mdat header. On success *out is the handle
 * (release it with crxfast_close); on failure *out is NULL. */
CRXFAST_API ic_status crxfast_open(const char *path, crxfast_handle **out);
CRXFAST_API void crxfast_close(crxfast_handle *h);
CRXFAST_API ic_status crxfast_get_info(const crxfast_handle *h, crxfast_info *info);

/* Decodes the Bayer window *win (half-open, sensor coordinates, all even) into out: an IC_U16 IC_CFA_RGGB image of
 * at least win width x height; the window's pixel (x0, y0) lands at out (0, 0). Pixels of out beyond the window
 * are untouched.
 * plane_mask: bit p selects CRX plane p (0 = R, 1 = G1, 2 = G2, 3 = B); the pixels of planes
 * that are not selected are left untouched in out. Set CRXFAST_PRUNE_HF (0x80) to skip Level 0
 * high-frequency subbands (bands 7, 8, 9) and synthesize the smooth base.
 * Vertical window: the decoder produces plane rows [rs, re) with rs = max(0, (y0 - guard) / 2) & ~7
 * and re = (y1 + guard) / 2, exactly like the reference decoder (rows above rs are
 * entropy-decoded only, rows below re are never read). If re > plane_height - 16 the whole plane
 * height is decoded from row 0 (also as in the reference). guard <= 0 selects the default of 32.
 * threads: 0 = all cores, 1 = the calling thread only, n = up to n threads (shared pool of the library) for the
 * subband bitstreams and the per-plane wavelet. The output does not depend on it. */
CRXFAST_API ic_status crxfast_decode_window(crxfast_handle *h, const ic_box *win, int32_t plane_mask, int32_t threads,
                                            int32_t guard, ic_image *out);

/* Decodes the full sensor into out (an IC_U16 IC_CFA_RGGB image of at least raw_width x raw_height). */
CRXFAST_API ic_status crxfast_decode_full(crxfast_handle *h, int32_t plane_mask, int32_t threads, ic_image *out);

/* Plane rows produced by the last decode call: [rs, re) in plane coordinates. */
CRXFAST_API ic_status crxfast_last_rows(const crxfast_handle *h, int32_t *rs, int32_t *re);

/* Version of crxfast_shrink_params; crxfast_shrink_hf rejects another value. */
#define CRXFAST_SHRINK_PARAMS_VERSION 1

/* Parameters of crxfast_shrink_hf. Plane order is the CRX plane order (0 = R, 1 = G1, 2 = G2, 3 = B). The noise model of
 * a sample of plane p with local level m (sample units above black[p]) is the variance slope * m + read_var[p]. */
typedef struct crxfast_shrink_params {
    int32_t version; /* CRXFAST_SHRINK_PARAMS_VERSION */
    int32_t cfa_layout; /* cfa_layout of crxfast_info: which sensor phase holds which CRX plane */
    int32_t origin_x; /* sensor x of mosaic pixel (0, 0); the 5/3 pairing follows the plane index, so */
    int32_t origin_y; /* an odd start skips the first plane row / column (see below) */
    int32_t threads; /* 0 = all cores, 1 = the calling thread only (the four planes run in parallel) */
    int32_t reserved; /* 0 */
    float black[4]; /* black level of R, G1, G2, B in sample units */
    float read_var[4]; /* read-noise variance of R, G1, G2, B in sample units squared (the intercept b) */
    float slope; /* shot-noise slope a, sample units squared per sample unit (>= 0) */
    float strength; /* k of the gain: 1 = Wiener; 0 = no change; very large = the pruned decode (PRUNE_HF) */
} crxfast_shrink_params;

/* Shrinks the finest wavelet level (L0) of a decoded Bayer mosaic with a noise model (CRXFAST option alongside
 * CRXFAST_PRUNE_HF: PRUNE_HF zeroes that level, this keeps what stands above the noise). Every CRX plane gets one
 * level of the LeGall 5/3 transform that CRX codes (in floating point); every coefficient d of the three high bands
 * HL, LH, HH is scaled by clip(1 - k * v * g / E, 0, 1), with v = slope * max(LL - black, 0) + read_var the noise
 * variance of a plane sample, g the white-noise gain of the band (1.078125 for HL and LH, 2.25 for HH) and E the 3 x 3
 * mean of d^2 (edges replicated); then the inverse transform. For k -> infinity every coefficient becomes 0: the
 * pruned decode, to within the integer rounding of the codec (0.35 DN rms) when the input is a full decode. k = 0
 * returns the input. The transform runs on the decoded mosaic, not inside the entropy decoder, so one full decode of
 * a window serves both the unshrunk reading and the shrunk one.
 * in: the mosaic, an IC_U16 IC_CFA_RGGB image, normally from crxfast_decode_window with planes 15 (a full decode).
 * out: an IC_U16 IC_CFA_RGGB image of at least the same size; may be the same image as in. Pixels that the transform
 * does not reach (an odd trailing plane row or column, the first plane row or column of a window that does not start
 * on an even plane index) are copied unchanged. Results are rounded to the nearest integer and clipped to [0, 65535].
 * The output does not depend on threads. IC_E_ARG for a bad argument, parameter version, cfa_layout, origin or noise
 * parameter. */
CRXFAST_API ic_status crxfast_shrink_hf(const ic_image *in, const crxfast_shrink_params *p, ic_image *out);

/* Entries of the tone LUT of crxfast_render. */
#define CRXFAST_RENDER_LUT_N 16384

/* Parameters of crxfast_render. Plane order is the CRX plane order (0 = R, 1 = G1, 2 = G2, 3 = B), whatever the
 * cfa_layout; black[] therefore is not the canon_black[] order of crxfast_info (that one is R, G, B, G). */
typedef struct crxfast_render_params {
    int32_t plane_mask; /* 15 = full decode, 15 | CRXFAST_PRUNE_HF = pruned (the planes must all be selected) */
    int32_t threads; /* 0 = all cores, 1 = the calling thread only; used for the decode and for the render */
    float black[4]; /* black level of R, G1, G2, B in sample units */
    float white; /* white (saturation) level in sample units, above every black[] */
    float wb[3]; /* white balance multipliers of R, G, B (G = 1) */
    float rgb_cam[9]; /* row-major 3 x 3: white-balanced camera RGB -> linear sRGB */
    const uint8_t *lut; /* CRXFAST_RENDER_LUT_N entries: linear [0, 1] -> 8 bit output value; exposure, highlight
                         * shoulder and gamma are baked in by the caller */
} crxfast_render_params;

/* Renders the box *crop (half-open, sensor coordinates, any parity, normally cleft, ctop, cleft + cwidth,
 * ctop + cheight of the info) of the whole frame to out: an IC_U8 IC_RGB8 image of at least the box width x height;
 * the box pixel (x0, y0) lands at out (0, 0).
 * Pipeline: decode the box plus a 2 pixel pad (as crxfast_decode_window with the default guard; where the pad
 * leaves the sensor the mosaic is mirrored, keeping the colour phase) -> subtract black[plane] -> scale by
 * wb[colour] / (white - black[plane]) -> clip to [0, 1] (so a clipped highlight stays neutral) -> Malvar-He-Cutler
 * demosaic -> clip to [0, 1] -> rgb_cam -> clip to [0, 1] -> lut[round(v * (CRXFAST_RENDER_LUT_N - 1))].
 * The output does not depend on threads. */
CRXFAST_API ic_status crxfast_render(crxfast_handle *h, const ic_box *crop, const crxfast_render_params *p,
                                     ic_image *out);

/* crxfast_viewpass flags. */
#define CRXFAST_VIEWPASS_CHROMA 1 /* chroma noise reduction: guided filter of Cb and Cr with Y as guide */
#define CRXFAST_VIEWPASS_LUMA 2 /* very light luma noise reduction, only where the noise scale is 3 or more */
#define CRXFAST_VIEWPASS_SHARPEN 4 /* noise-cored unsharp mask on Y */

/* Parameters of crxfast_viewpass (crxfast_struct_size(CRXFAST_STRUCT_VIEWPASS_PARAMS)). */
typedef struct crxfast_viewpass_params {
    int32_t flags; /* CRXFAST_VIEWPASS_* bits; 0 changes no pixel (the noise scale is still measured when
                        * sigma < 0) */
    int32_t threads; /* 0 = all cores, 1 = the calling thread only; the output does not depend on it */
    float sigma; /* luma noise scale s in 8-bit output units (std of the flat mid tones); < 0 = measure it from
                        * the frame (robust high-pass estimate of Y), which needs a frame with its high band: use
                        * an ISO-based value for a pruned render */
    float sigma_cap; /* upper limit of a measured s (a frame of mostly fine texture reads high); <= 0 = no limit.
                        * Not applied to a given sigma */
} crxfast_viewpass_params;

/* Light denoise and sharpening pass on a finished IC_U8 IC_RGB8 image, in place (any stride), run before the JPEG
 * encode. It works in JPEG full-range BT.601 YCbCr and has three steps, each switched by a flag:
 *  - chroma: Cb and Cr are guided-filtered with Y as the guide at the 2 x 2 mean resolution (fast guided filter,
 *    statistics on the 4 x 4 mean grid, box radius 1 where s < 5 and 2 where s >= 5, eps = (3 s)^2, a and b upsampled
 *    bilinearly), then upsampled bilinearly to the full size;
 *  - luma (only when s >= 3): self-guided filter of Y, radius 1, eps = s^2, blended with weight 0.25;
 *  - sharpen: unsharp mask of Y, Gaussian sigma 0.8 (5 taps), amount 0.5, with the detail d cored as
 *    d^3 / (d^2 + (2 s)^2).
 * s is p->sigma, or measured when p->sigma < 0 (then limited to p->sigma_cap when that is > 0); if sigma_used is not
 * NULL it receives the s that was used. Chroma needs an image of at least 4 x 4 pixels (smaller images skip it).
 * Edges are replicated. Rows are processed in bands, so the call is not safe on two threads for the same image. */
CRXFAST_API ic_status crxfast_viewpass(ic_image *rgb, const crxfast_viewpass_params *p, float *sigma_used);

/* Optional export (absent from a library built without libjpeg, CRXFAST_JPEG=OFF): baseline JPEG of an IC_U8 IC_RGB8
 * image, 4:2:0, JFIF, quality 1..100 (libjpeg quality scale, standard tables, no optimized Huffman coding), the same
 * pixels as a single-pass libjpeg encode at that quality. The image is split into restart segments (DRI) that are
 * encoded on `threads` workers (0 = all cores) and joined into one stream; rows are read in place (any stride).
 * restart_mcus: restart interval in 16 x 16 pixel MCUs; 0 = the library's choice; otherwise a divisor of the MCUs
 * per row or a multiple of it (another value is rounded down to such a divisor).
 * On success *out is a malloc'd buffer of *out_size bytes that the caller releases with crxfast_free. */
CRXFAST_API ic_status crxfast_encode_jpeg(const ic_image *img, int32_t quality, int32_t threads, int32_t restart_mcus,
                                          uint8_t **out, size_t *out_size);
/* Releases a buffer returned by crxfast_encode_jpeg. */
CRXFAST_API void crxfast_free(void *p);

#ifdef __cplusplus
}
#endif
#endif

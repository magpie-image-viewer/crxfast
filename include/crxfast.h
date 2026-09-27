/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast - fast windowed decoder for Canon CR3 (CRX codec) raw images.
 *
 * Copyright (C) 2018-2019 Alexey Danilchenko
 * Copyright (C) 2019 Alex Tutubalin, LibRaw LLC
 * The entropy decoder, dequantisation and inverse wavelet are derived from LibRaw's
 * src/decoders/crx.cpp. This file is distributed under the GNU Lesser General Public
 * License version 2.1 only (see LICENSE and NOTICE.md).
 *
 * Container parsing (ISO BMFF boxes, EXIF, Canon makernotes, colour data) is delegated to
 * LibRaw's open_file(); the decode itself reads the mdat bytes directly with pread()
 * (ReadFile() on Windows) and never goes through LibRaw's datastream. The file is only ever
 * opened for reading.
 *
 * Paths are passed to the operating system as narrow strings: UTF-8 bytes on Linux and macOS,
 * the ANSI code page on Windows (CreateFileA and LibRaw's narrow open_file()).
 */
#ifndef CRXFAST_H
#define CRXFAST_H

#include <stdint.h>

/* Bumped whenever crxfast_info or a function signature changes. */
#define CRXFAST_ABI_VERSION 1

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

/* Opens a CR3 file: parses the container with LibRaw and reads the CRX mdat header.
 * Returns NULL on failure (see crxfast_last_error()). */
CRXFAST_API crxfast_handle *crxfast_open(const char *path);
CRXFAST_API void crxfast_close(crxfast_handle *h);
CRXFAST_API int crxfast_get_info(const crxfast_handle *h, crxfast_info *info);

/* Decodes the Bayer window [x0, x1) x [y0, y1) in sensor coordinates (all even) into out,
 * which must hold (y1 - y0) rows of out_stride uint16 elements (out_stride >= x1 - x0).
 * plane_mask: bit p selects CRX plane p (0 = R, 1 = G1, 2 = G2, 3 = B); the pixels of planes
 * that are not selected are left untouched in out.
 * Vertical window: the decoder produces plane rows [rs, re) with rs = max(0, (y0 - guard) / 2) & ~7
 * and re = (y1 + guard) / 2, exactly like the patched LibRaw reference (rows above rs are
 * entropy-decoded only, rows below re are never read). If re > plane_height - 16 the whole plane
 * height is decoded from row 0 (also as in the reference). guard <= 0 selects the default of 32.
 * threads: 0 or 1 = single-threaded; n > 1 uses n worker threads for the subband bitstreams and
 * the per-plane wavelet.
 * Returns 0 on success, negative on error. */
CRXFAST_API int crxfast_decode_window(crxfast_handle *h, int x0, int y0, int x1, int y1, int plane_mask,
                                      int threads, int guard, uint16_t *out, int out_stride);

/* Decodes the full sensor into out (raw_height rows of out_stride elements). */
CRXFAST_API int crxfast_decode_full(crxfast_handle *h, int plane_mask, int threads, uint16_t *out, int out_stride);

/* Plane rows produced by the last decode call: [rs, re) in plane coordinates. */
CRXFAST_API void crxfast_last_rows(const crxfast_handle *h, int *rs, int *re);

/* Message of the last failed call on the calling thread. */
CRXFAST_API const char *crxfast_last_error(void);
CRXFAST_API const char *crxfast_version(void);
/* CRXFAST_ABI_VERSION of the built library, and sizeof(crxfast_info), for bindings to check. */
CRXFAST_API int crxfast_abi_version(void);
CRXFAST_API int crxfast_info_size(void);
/* Instruction set the library was compiled for: the CRXFAST_ISA build setting if one was given,
 * else derived from the compiler's target macros ("znver5", "znver4", "x86-64-v4", "x86-64-v3",
 * "arm64", "generic"). */
CRXFAST_API const char *crxfast_isa(void);

#ifdef __cplusplus
}
#endif
#endif

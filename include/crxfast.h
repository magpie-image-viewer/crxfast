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

/* Bumped whenever crxfast_info or a function signature changes (adding a function does not). */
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

/* ---- R5 Mark II timed metadata (CTMD CameraInfo) ----
 *
 * The Canon CameraInfo block (maker-note tag 0x000d, 4608 bytes on the R5 Mark II) is not in the CR3 header: it is
 * in the first sample of the timed-metadata track (CTMD), record type 8, a TIFF maker-note IFD. These calls find
 * the sample from the moov box and read only about 12 KB of it plus the block itself, on demand; crxfast_open()
 * does not touch it, so windowed decodes pay nothing. Every offset is bounds-checked; a malformed file gives
 * CRXFAST_META_NA, never a crash.
 *
 * Return codes of the metadata calls below: 0 success, CRXFAST_META_NA (1) when the file has no such data (no CTMD
 * track, no type-8 record, no tag 0x000d block of the expected size, or, for the handle forms, a body other than
 * the R5 Mark II), a negative value for an invalid argument (-1) or a read error (-2; crxfast_last_error()).
 * The handle forms compare the Model LibRaw read with "EOS R5m2"; the path forms (no crxfast_open, about 0.3 ms
 * instead of 3 ms) cannot, so their caller checks the Model.
 */
#define CRXFAST_META_NA 1

/* crxfast_r5m2_meta.valid bits: the field is present (zero PowerOnTime, CaptureTime and file numbers count as
 * absent, as in ExifTool; the directory number, burst shot number and stabilization mode are present whenever the
 * block is). */
#define CRXFAST_R5M2_POWER_ON_TIME 0x001u
#define CRXFAST_R5M2_CAPTURE_TIME 0x002u
#define CRXFAST_R5M2_FORMAT_FILE_NUMBER 0x004u
#define CRXFAST_R5M2_POWER_ON_FILE_NUMBER 0x008u
#define CRXFAST_R5M2_WAKE_FILE_NUMBER 0x010u
#define CRXFAST_R5M2_POWER_ON_DIRECTORY_NUMBER 0x020u
#define CRXFAST_R5M2_BURST_SHOT_NUMBER 0x040u
#define CRXFAST_R5M2_IMAGE_STABILIZATION_MODE 0x080u
#define CRXFAST_R5M2_AF_TRACKING 0x100u /* all af_* fields; absent when the newest AF record is not a tracking one */

/* Fields of the CameraInfo block as raw numbers (the enumerations are for the caller to name). A field whose
 * valid bit is clear is zero. Offsets are CameraInfo offsets; multi-byte values use the byte order of the TIFF IFD
 * (little-endian on every file seen) except burst_shot_number, which is big-endian. */
typedef struct crxfast_r5m2_meta {
  uint32_t valid;              /* CRXFAST_R5M2_* bits */
  uint32_t power_on_time;      /* 0x084b u32: power-on moment, Unix-time encoding of the camera's local time (no zone) */
  uint32_t capture_time;       /* 0x084f u32: capture time, same encoding, whole seconds */
  uint32_t burst_shot_number;  /* 0x0f70 u32 big-endian: 1 for a single shot or the first of a burst, then +1 */
  int32_t image_stabilization_mode; /* 0x1122 s8: -1 n/a, 0 mode 1, 1 mode 2, 2 mode 3 */
  uint16_t format_file_number;         /* 0x0861 u16 */
  uint16_t power_on_directory_number;  /* 0x0867 u16 */
  uint16_t power_on_file_number;       /* 0x0865 u16 */
  uint16_t wake_file_number;           /* 0x0869 u16 */
  uint16_t af_tracking_area[4];        /* newest AF record + 0x94, four u16 */
  uint8_t af_sampling_rate;            /* record + 0x1a */
  uint8_t af_detected_subject;         /* record + 0x8b: 0 n/a, 1-4 none, 5 person, 6 cat, 7 dog or bird, 8 horse, 9 vehicle */
  uint8_t af_tracking_target;          /* record + 0x8f, low 4 bits: 0 n/a, 1 none, 2 head, 3 body, 4 face, 5 eye */
  uint8_t af_detected_parts;           /* (u16 at record + 0x92 & 0x7c) >> 2: bit 0 head, 1 body, 2 face, 3 eye, 4 both eyes */
  uint8_t af_eye_used;                 /* record + 0x9d, low 2 bits: 0 n/a, 1 left, 2 right, 3 unresolved */
  uint8_t reserved[3];
} crxfast_r5m2_meta;

/* Copies the raw CameraInfo block into buf (at most cap bytes) and returns its full length (0x1123 to 65536, 4608
 * on the R5 Mark II), so a result above cap means the copy was cut. *big_endian (may be NULL) receives 1 when the
 * TIFF byte order of the block is big-endian, else 0. Returns CRXFAST_META_NA or a negative value as above. */
CRXFAST_API int crxfast_get_camera_info(const crxfast_handle *h, uint8_t *buf, int cap, int *big_endian);
/* Parses the block into *meta; returns 0, CRXFAST_META_NA or a negative value. */
CRXFAST_API int crxfast_get_r5m2_meta(const crxfast_handle *h, crxfast_r5m2_meta *meta);
/* sizeof(crxfast_r5m2_meta), for bindings to check. */
CRXFAST_API int crxfast_r5m2_meta_size(void);
/* The same two calls on a path, without crxfast_open() and without the Model check. */
CRXFAST_API int crxfast_camera_info_path(const char *path, uint8_t *buf, int cap, int *big_endian);
CRXFAST_API int crxfast_r5m2_meta_path(const char *path, crxfast_r5m2_meta *meta);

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

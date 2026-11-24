/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast/ctmd.h - R5 Mark II timed metadata (CTMD CameraInfo) of libcrxfast, ABI 2. Include crxfast/crxfast.h
 * first or let this header do it. Distributed under the GNU Lesser General Public License version 2.1 only (see
 * LICENSE and NOTICE.md). */
#ifndef CRXFAST_CTMD_H
#define CRXFAST_CTMD_H

#include "crxfast/crxfast.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- R5 Mark II timed metadata (CTMD CameraInfo) ----
 *
 * The Canon CameraInfo block (maker-note tag 0x000d, 4608 bytes on the R5 Mark II) is not in the CR3 header: it is
 * in the first sample of the timed-metadata track (CTMD), record type 8, a TIFF maker-note IFD. These calls find
 * the sample from the moov box and read only about 12 KB of it plus the block itself, on demand; crxfast_open()
 * does not touch it, so windowed decodes pay nothing. Every offset is bounds-checked; a malformed file gives
 * CRXFAST_META_NA, never a crash.
 *
 * Status of the metadata calls below: IC_OK (0) on success, CRXFAST_META_NA (1, not an error) when the file has no
 * such data (no CTMD track, no type-8 record, no tag 0x000d block of the expected size, or, for the handle forms,
 * a body other than the R5 Mark II), IC_E_ARG for an invalid argument, IC_E_IO when the file cannot be opened or
 * read (crxfast_last_error() has the message).
 * The handle forms compare the Model read from the maker note with "EOS R5m2"; the path forms (no crxfast_open, about 0.3 ms
 * instead of 3 ms) cannot, so their caller checks the Model.
 */
#define CRXFAST_META_NA 1
/* Status of crxfast_af_history_path (crxfast/afring.h) only: the data is there but fails its checks. The metadata
 * calls of this header fold it into CRXFAST_META_NA. */
#define CRXFAST_META_MALFORMED 3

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
/* af_sampling_rate alone: set with CRXFAST_R5M2_AF_TRACKING, and also for a block that holds the 112-byte AF ring
 * (crxfast/afring.h, layout "112"), whose newest record carries the rate at the same offset (+0x1a) but none of the
 * other af_* fields is decoded */
#define CRXFAST_R5M2_AF_SAMPLING_RATE 0x200u

/* Fields of the CameraInfo block as raw numbers (the enumerations are for the caller to name). A field whose
 * valid bit is clear is zero. Offsets are CameraInfo offsets; multi-byte values use the byte order of the TIFF IFD
 * (little-endian on every file seen) except burst_shot_number, which is big-endian. */
typedef struct crxfast_r5m2_meta {
    uint32_t valid;              /* CRXFAST_R5M2_* bits */
    uint32_t power_on_time; /* 0x084b u32: power-on moment, Unix-time encoding of the camera's local time (no zone) */
    uint32_t capture_time; /* 0x084f u32: capture time, same encoding, whole seconds */
    uint32_t burst_shot_number; /* 0x0f70 u32 big-endian: 1 for a single shot or the first of a burst, then +1 */
    int32_t image_stabilization_mode; /* 0x1122 s8: -1 n/a, 0 mode 1, 1 mode 2, 2 mode 3 */
    uint16_t format_file_number; /* 0x0861 u16 */
    uint16_t power_on_directory_number; /* 0x0867 u16 */
    uint16_t power_on_file_number; /* 0x0865 u16 */
    uint16_t wake_file_number; /* 0x0869 u16 */
    uint16_t af_tracking_area[4]; /* newest AF record + 0x94, four u16 */
    uint8_t af_sampling_rate; /* record + 0x1a */
    uint8_t
        af_detected_subject; /* record + 0x8b: 0 n/a, 1-4 none, 5 person, 6 cat, 7 dog or bird, 8 horse, 9 vehicle */
    uint8_t af_tracking_target; /* record + 0x8f, low 4 bits: 0 n/a, 1 none, 2 head, 3 body, 4 face, 5 eye */
    uint8_t af_detected_parts; /* (u16 at record + 0x92 & 0x7c) >> 2: bit 0 head, 1 body, 2 face, 3 eye, 4 both eyes */
    uint8_t af_eye_used; /* record + 0x9d, low 2 bits: 0 n/a, 1 left, 2 right, 3 unresolved */
    uint8_t reserved[3];
} crxfast_r5m2_meta;

/* Copies the raw CameraInfo block into buf (at most cap bytes; buf may be NULL when cap is 0) and stores its full
 * length (0x1123 to 65536, 4608 on the R5 Mark II) in *length, so a length above cap means the copy was cut.
 * *length and *big_endian (both may be NULL) receive the length and 1 when the TIFF byte order of the block is
 * big-endian, else 0. Returns IC_OK, CRXFAST_META_NA (*length is 0) or a negative status as above. */
CRXFAST_API ic_status crxfast_get_camera_info(const crxfast_handle *h, uint8_t *buf, int32_t cap, int32_t *length,
                                              int32_t *big_endian);
/* Parses the block into *meta; returns IC_OK, CRXFAST_META_NA or a negative status. */
CRXFAST_API ic_status crxfast_get_r5m2_meta(const crxfast_handle *h, crxfast_r5m2_meta *meta);
/* The same two calls on a path, without crxfast_open() and without the Model check. */
CRXFAST_API ic_status crxfast_camera_info_path(const char *path, uint8_t *buf, int32_t cap, int32_t *length,
                                               int32_t *big_endian);
CRXFAST_API ic_status crxfast_r5m2_meta_path(const char *path, crxfast_r5m2_meta *meta);
/* sizeof(crxfast_r5m2_meta) is crxfast_struct_size(CRXFAST_STRUCT_R5M2_META). */

#ifdef __cplusplus
}
#endif
#endif

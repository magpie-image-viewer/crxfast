/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast/afring.h - the Canon AF tracking ring of libcrxfast, ABI 2. Include crxfast/crxfast.h first or let this
 * header do it. Distributed under the GNU Lesser General Public License version 2.1 only (see LICENSE and NOTICE.md). */
#ifndef CRXFAST_AFRING_H
#define CRXFAST_AFRING_H

#include "crxfast/ctmd.h"

#ifdef __cplusplus
extern "C" {
#endif

/* AF history exists, but its coordinate frame cannot be established. */
#define CRXFAST_AF_GEOMETRY_UNAVAILABLE 4

/* ---- AF tracking history (the ring of the CameraInfo block) as JSON text
 *
 * Some Canon CameraInfo blocks (4608 bytes) contain a ring with capacity for 12, 16 or 32 AF tracking samples: areas
 * and/or raw centre points. This call decodes available rings for drawing on the
 * picture; a file may have no usable ring, and sample spacing and total duration can vary. It is on demand and
 * optional: crxfast_open() and the metadata calls do not touch it, and a build or an older library without the export
 * is simply asked by name (the symbol is absent).
 *
 *   crxfast_af_history_path(path, buf, cap, &length)
 *
 * The output is NUL terminated; *length (may be NULL) receives its length without the NUL; when cap is smaller than
 * length + 1 nothing is copied, *length still receives the size needed and the call returns IC_E_SMALL (ask with buf
 * NULL and cap 0, or retry; about 3 KB is typical, 32 records of the R10 about 2 KB, at most about 6 KB).
 *
 * Status (the value is the return value; *length is 0 for every status but IC_OK and IC_E_SMALL, and
 * crxfast_last_error() has a reason text for every non-zero status):
 *    0 IC_OK                    JSON written, "records" has at least one entry.
 *    1 CRXFAST_META_NA          Unavailable, not an error: the data is not in this file, or this body is not
 *                               supported. Specifically: the Model is not in the table of supported bodies; the file
 *                               has no CameraInfo block in either CTMD or CMT3 (tag 0x000d); or the ring holds no
 *                               usable record (empty ring, or only records of another layout); or the stride of an
 *                               R7 ring is ambiguous (see layout "r7").
 *    4 CRXFAST_AF_GEOMETRY_UNAVAILABLE
 *                               Usable ring records exist, but AFInfo2 is missing, empty, or has zero image dimensions,
 *                               or valid nonzero AFInfo2 and AFInfo3 dimensions disagree. crxfast_last_error() is
 *                               "AFInfo2 image dimensions unavailable" or
 *                               "AFInfo2 and AFInfo3 image sizes differ; ring geometry is ambiguous", respectively.
 *    3 CRXFAST_META_MALFORMED   The data is there but fails its checks, so nothing is decoded: a CTMD or CMT3 structure
 *                               out of range, a CameraInfo block whose size is not 4608 bytes or whose header does not
 *                               match the ring layout of the body, a big-endian CameraInfo, an AFInfo2 whose size
 *                               field is wrong or whose value is truncated, a present CropInfo or AspectInfo
 *                               with an incompatible TIFF type or truncated value, or a CR3 header without CMT1 or CMT3.
 *   -1 IC_E_ARG                 path is NULL, cap is negative, or cap > 0 with buf NULL.
 *   -3 IC_E_SMALL               buf is too small; *length has the size needed.
 *   -4 IC_E_IO                  the file cannot be opened or read.
 *   -5 IC_E_FORMAT              the file is not a CR3 (no "ftypcrx " box at the start).
 * CRXFAST_E_CPU (-100) as for every export. The checks run in this order: arguments, file type, header blocks, body
 * (Model), CameraInfo block, ring, AF image size, crop/aspect tags; the first that fails decides the status.
 *
 * Bodies and sources. The layout depends on the body: it is chosen from the Model of the CMT1 block, never guessed
 * from the bytes, and the block header must then match it (only the R7 record size is read from the bytes, see
 * layout "r7", and a 168-byte body's block may hold the 112-byte ring instead, see layout "112"). Supported (Model
 * ends in the whole word):
 *    EOS R1, EOS R5m2, EOS R6 Mark III, EOS R8 Mark II  12 records of 168 bytes: area, raw point, target, focus;
 *                                                       or, on EOS R5m2 only, 18 of 112 bytes: area only
 *                                                       (UNVALIDATED)
 *    EOS R3, EOS R6m2, EOS R8, EOS R50                  16 records of 128 bytes: area, raw point, target
 *    EOS R10                                            32 records of 64 bytes: raw point only
 *    EOS R5, EOS R6                                     16 records of 128 bytes: area only
 *    EOS R7                                             16 records of 128 bytes: area, raw point (UNVALIDATED);
 *                                                       or 32 of 64 bytes: raw point only (UNVALIDATED)
 * EOS R5 Mark II and EOS R6 Mark II are accepted aliases for EOS R5m2 and EOS R6m2, respectively.
 * Any other body (RP, R, R7 Mark II, R100, R6 V, R50 V, ...) is CRXFAST_META_NA, however much its block looks like
 * one of these.
 * Precedence for every supported body: the timed-metadata track CameraInfo ("ctmd") wins over CMT3 (tag 0x000d,
 * "cmt3"). Only absence of CTMD CameraInfo allows CMT3 fallback. A malformed CTMD or CameraInfo is
 * CRXFAST_META_MALFORMED, not a reason to fall back.
 * Only the first CTMD sample is read. For multi-image RAW Burst CR3s, its association with later images is unverified.
 *
 * JSON (one object, no white space, keys in this order):
 *   {"af_width":W,"af_height":H,"source":"ctmd"|"cmt3","layout":L,"crop":C,"records":[R,...]}
 *   L        "168", "112", "128r3", "128r56", "64" or "r7"; the layout describes which fields the records can carry.
 *   C        {"margins":[left,right,top,bottom]|null,"aspect_code":int|null,"cropped_width":int|null,
 *             "cropped_height":int|null,"cropped_left":int|null,"cropped_top":int|null}.
 *            Values are the raw unsigned CropInfo (0x0098, TIFF SHORT, first four uint16 values) and AspectInfo
 *            (0x009a, TIFF LONG, first five uint32 values) entries, in maker-note byte order. A missing tag is null;
 *            missing trailing AspectInfo values are null, while present zeros remain zero. Present CropInfo needs
 *            at least four values and AspectInfo at least one; extra values are not interpreted. No crop transform
 *            is applied or implied; the mapping to a cropped or small-RAW image remains unverified.
 *   W, H     integers: the AF image size of AFInfo2 (AFImageWidth, AFImageHeight), pixels, from the file, never
 *            assumed. AFInfo3 is not used as a fallback: its relation to the ring coordinates is unverified.
 *            If both AFInfo2 and valid AFInfo3 have nonzero dimensions but differ, this call returns geometry-unavailable;
 *            AFInfo3 with missing, invalid or zero dimensions cannot corroborate the AFInfo2 size. The general
 *            metadata reader instead lets AFInfo3 override AFInfo2. The coordinate frame of every point below is this
 *            AF image as the sensor delivers it, landscape as W x H, origin at the top left, x to the right, y down,
 *            one unit = one AF image pixel. The EXIF
 *            Orientation is NOT applied. For an uncropped unrotated picture corresponding to the AF image, scale x
 *            and width by picture width / W, and y and height by picture height / H, then apply the picture's EXIF
 *            Orientation transformation to the geometry. Mapping to cropped or small-RAW pictures is unverified.
 *   R        {"age_ms":A,"area":AREA|null,"raw":RAW|null,"target":T|null,"target_code":int|null,"focus_mm":F|null},
 *            newest first.
 *   age_ms   number with exactly three decimals, >= 0: time before the newest listed usable record (the first record
 *            is 0.000), from the 32-bit microsecond stamps of the records. Records are not de-duplicated: several
 *            records can have the same age, and all are kept.
 *            Ages never decrease along the list. The 128- and 64-byte layouts end at an adjacent step over 1 s.
 *            The 168-byte layout has no 1 s cap: its modular steps are accumulated, including across wraps. A step
 *            of half a counter cycle or more is ambiguous with forward time, so it ends the list. The result assumes
 *            each accepted adjacent step is shorter than half a counter cycle; complete unseen wraps cannot be detected.
 *   AREA     {"cx":int,"cy":int,"w":int,"h":int}: the tracked box, centre and size in AF image pixels. null when the
 *            record has no box: w or h is 0, or a value is >= 8192 (not an area), or the layout has none (R10, the
 *            64-byte R7 records). Layout "112" lists only records with an area.
 *            For layout "64", null means the area field is unsupported; it does not indicate subject absence.
 *            No box is ever made up for zeros. A box may extend beyond the image.
 *   RAW      {"x":int,"y":int}: the raw centre (meaning unverified), SIGNED and relative to the AF image centre:
 *            the point on the AF image is (W/2 + x, H/2 + y). No IBIS correction is applied. null when the layout has
 *            none (R5, R6, layout "112"). Raw values can be present even when area is null.
 *            For the 64-byte layout (R10) and the 64-byte R7 records a record with |x| or |y| above 4000 is junk
 *            and is dropped.
 *   T        "None", "Head", "Body", "Face" or "Eye", the tracking target code (1 to 5) of the record; null when the
 *            layout has none (R10, R5, R6, R7, layout "112") or the code is 0 (n/a) or not understood (e.g. 16 on some R6 Mark II
 *            and R50 records). It is given independently of area: a record can have T "None" with an area.
 *   target_code  the original target field (low nibble for 168-byte records, full byte for R3 family); null when
 *            the layout has no target field. Unknown and zero codes are preserved.
 *   F        the AF focus distance step of the record: an integer in mm (the lower edge of a step of the lens's distance
 *            table, as the FocusDistanceLower of the lens data), or the string "inf" for infinity. null when the
 *            record has no distance yet (stored 0) or the layout has no verified field. Layout "168": u16 at +0x58,
 *            "inf" for 65500 to 65535 (65526 seen); equal to the FocusDistanceLower of the file in 1202 of 1494
 *            sampled R5 Mark II files, a neighbouring step in most of the others (the lens data is read at another
 *            moment). Layout "r7": u16 at +0x3e of a 128-byte record, "inf" for 0x3ff6 (unvalidated; the same as
 *            FocusDistanceLower in 27 of 28 R7 samples); null for 64-byte R7 records. Always null for the layouts
 *            "112", "128r3", "128r56" and "64". The key was added after the first ABI-2 builds: an older build omits it.
 * Layout "112" (read on the EOS R5m2 only; the other 168-byte bodies answer CRXFAST_META_NA for such a block) is
 * UNVALIDATED reverse engineering of the Magpie project on 3442 R5 Mark II files (12 % of an archive of 27,609; among
 * them every file with MeasuredEV < 0 and every Manual Focus file of the archive; the ExifTool fork notes it as the
 * 112-byte records of firmware 1.0.0 and of frames where the AF area did not move). It is decoded only when no record
 * of the block passes the 168-byte test (so the output for a block that holds any 168-byte record is the one of layout
 * "168") and at least the first two 112-byte slots hold records. Block: header bb bb, records of 112 bytes from 0x02,
 * 18 slots up to 0x7e2; a record has the marker 0x15 at +0, a type byte (0 or 1) at +1, the u32 microsecond stamp at +8
 * and the sampling rate at +0x1a. The walk ends at the first slot whose marker or type byte differs from the first
 * record's; the stamps follow the 168-byte rule. The area is at +0x62 (u16 cx, cy, w, h; the tail of the record is the
 * tail of the 168-byte record 0x32 bytes earlier); a record without an area (w or h 0, or a value >= 8192) is not
 * listed, and a ring without one is CRXFAST_META_NA (most of these files: no tracked area). On the sample, in all 250
 * files with an area it agreed with the AFInfo2 box within 71 AF image px in centre and size, but those files hold a
 * single box of one scene. raw, target, target_code and focus_mm are always null: the candidates (raw point +0x30 or
 * +0x34, target +0x5d) could not be verified against AFInfo2 or a 168-byte record (no sample is stored in both
 * layouts). The CTMD metadata (crxfast/ctmd.h, CRXFAST_R5M2_AF_SAMPLING_RATE) reads AFSamplingRate from the newest
 * 112-byte record (+0x1a): it matched the stamp cadence within 10 % in 3185 of the 3442 files and read 60 over 30 Hz
 * stamps in 167 (168-byte layout: 24148 of 24384 matched).
 * Area and raw are independent: each can be null while the other is set. A record with both null is never listed.
 * The 168-byte validity test checks bytes 0, 1, 0x57 and 0x78. The R3-family marker must be 0x05 on R3, 0x0d on
 * R6 II, R8 and R50; an out-of-range area makes the record ambiguous and it is skipped, including its raw point.
 * A zero width or height alone does not invalidate its raw point. R3-family zero-area raw points are retained here,
 * but the ExifTool fork skips those records, so their raw values have not been validated against that reference.
 * Other R3-family variants are not decoded. R5/R6 zero-area records are omitted because their raw field is unknown.
 * A missing R3-family marker ends the ring;
 * invalid 168-byte records are skipped. R10 has only a first-record marker and a raw-coordinate plausibility bound,
 * so an otherwise plausible zero-filled record cannot reliably be distinguished from a real duplicate.
 * Layout "r7" (EOS R7) is UNVALIDATED reverse engineering of the Magpie project on 44 sample files (no independent
 * reference yet). Block: header bb cc at 0x00 and bb bb at 0x22, records from 0x24 up to 0x824, where aa bb follows;
 * any of the three missing is CRXFAST_META_MALFORMED. Record: marker 0x07 at +0, a type byte at +1, two u16 frame
 * counters at +2 and +4 (not read), the u32 microsecond stamp at +8 and a candidate sampling-rate byte at +0x11 (not
 * read). The stride is chosen per file: 64 bytes (32 records; seen in some Manual Focus and One-Shot files) when
 * every odd half slot 0x24 + 64 + 128 k (k = 0 to 15) starts with 0x07 and the type byte of the first record, 128
 * bytes (16 records) when none does; a mix is ambiguous and the call returns CRXFAST_META_NA. A first record without the marker is CRXFAST_META_NA. The ring ends at the
 * first record whose marker or type byte differs from the first record's, or at an adjacent step over 1 s, as for the
 * other 128- and 64-byte layouts. Positions follow the R3 family (128-byte records) and the R10 (64-byte records): a
 * 128-byte record has the area at +0x4e (u16 cx, cy, w, h; a value >= 8192 skips the record, raw point included; w
 * or h 0 is no box) and the raw point at +0x70/+0x72 (s16); a 64-byte record has the raw point at +0x30/+0x32 (s16,
 * |x| or |y| over 4000 skips the record) and no area. No target field has been identified: target and target_code
 * are always null. On the 44 sample files the newest area agreed with the AFInfo2 box within 70 AF image pixels
 * (centre and size) in 22 of 26 AF files; the meaning of the raw point is unverified (64-byte raw: n = 2). The focus
 * distance at +0x3e (u16 mm) is output as focus_mm (see F). A ring without a usable record is CRXFAST_META_NA.
 * Partly filled R7 rings were not in the sample set; a partly filled 64-byte ring is refused as ambiguous. All 44 sample files had the ring
 * in the CTMD track; the CMT3 fallback for the R7 is implemented as for the other bodies but not seen on a real file.
 */
#define CRXFAST_AF_HISTORY_MAX_RECORDS 32

CRXFAST_API ic_status crxfast_af_history_path(const char *path, char *buf, int32_t cap, int32_t *length);

#ifdef __cplusplus
}
#endif
#endif

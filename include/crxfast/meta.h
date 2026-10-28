/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast/meta.h - the CR3 metadata reader of libcrxfast, ABI 2. Include crxfast/crxfast.h first or let this header
 * do it. Distributed under the GNU Lesser General Public License version 2.1 only (see LICENSE and NOTICE.md). The
 * Canon tag tables behind it are ExifTool's (Phil Harvey); see NOTICE.md. */
#ifndef CRXFAST_META_H
#define CRXFAST_META_H

#include "crxfast/ctmd.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- CR3 metadata as JSON text
 *
 * Reads the tags a focus analysis needs from the CR3 header (the CMT1 IFD0, CMT2 Exif IFD and CMT3 Canon maker-note
 * TIFF blocks of the Canon uuid box and the Canon binary sub-directories in them) and writes them as one JSON
 * object of ExifTool's tag names and values, like `exiftool -j` with a fixed tag list: numeric tags as the
 * ValueConv number (integers where the value is integral, else 15 significant digits), enumerations as the
 * PrintConv text. Text values are decoded as UTF-8 (invalid bytes become U+FFFD) and stripped of white space. The
 * conversions, conditions, directory validation (Canon::Validate: the first int16u of a binary directory is its
 * size, else ExifTool skips the directory) and tag priorities follow ExifTool 13.59. No file is written, and no
 * exiftool is needed.
 *
 * The output is NUL terminated. *length (may be NULL) receives its length without the NUL. When cap is smaller than
 * length + 1 nothing is copied, *length still receives the size needed and the call returns IC_E_SMALL, so a caller
 * can ask with buf NULL and cap 0, or retry with a larger buffer (about 3 KB is typical).
 *
 * Status: IC_OK (0); CRXFAST_META_UNSUPPORTED (2, not an error) when the reader is unsure and the caller should ask
 * ExifTool: a raw value missing from a table (strict mode), a tag source it does not model, no AF information, a
 * missing or malformed block (crxfast_last_error() has the reason); IC_E_SMALL as above; IC_E_ARG for an invalid
 * argument or unknown flag bits; IC_E_IO when a file cannot be opened or read.
 */
#define CRXFAST_META_UNSUPPORTED 2

/* flags */
/* Partial mode, for a machine without ExifTool: a raw value missing from a table becomes ExifTool's own "Unknown (N)"
 * text instead of CRXFAST_META_UNSUPPORTED, and a frame without AF information returns the other tags (no
 * ValidAFPoints). Without this flag the reader is strict. */
#define CRXFAST_META_PARTIAL 0x1
/* Also the keys of the second tier: the R5 Mark II and RF tags of the ExifTool fork branch canon-r5m2-makernotes that
 * stock ExifTool lacks (Extender, ExitPupilCode, CameraTemperature2, CameraTemperature3, BlackoutFreeShooting,
 * LensFocusDriveCount, LensDriveCount2, LensInitializationCount, and, on an R5 Mark II, the CTMD CameraInfo keys of
 * crxfast/ctmd.h: PowerOnTime, FormatFileNumber, PowerOnFileNumber, WakeFileNumber, PowerOnDirectoryNumber,
 * BurstShotNumber, ImageStabilizationMode, AFSamplingRate, AFDetectedSubject, AFTrackingTarget, AFDetectedParts,
 * AFTrackingArea, AFEyeUsed); the lens limits of CameraSettings (LensType as stored, MaxAperture and MinAperture as
 * f-numbers, MinFocalLength and MaxFocalLength in mm); FocusBracketing, FocusBracketingImageCount and
 * FocusBracketingFocusIncrement of the Canon FocusBracketingInfo directory; RawBitDepth, the bits per sample of the
 * CRX codec header (the CMP1 box of the moov box); the focal-plane resolution keys of the CMT2 Exif IFD
 * (FocalPlaneXResolution, FocalPlaneYResolution, FocalPlaneResolutionUnit as stored, ExifImageWidth,
 * ExifImageHeight); the body and lens serial numbers of the Exif IFD (SerialNumber, LensSerialNumber) and the body
 * firmware of the maker notes (CanonFirmwareVersion), as text; and Canon_0x0099_010c, the values of record 0x010c of the Custom Functions 2 directory as an
 * array of unsigned integers. A key whose source is absent is left out. The CTMD keys need the file: the buffer form
 * (no file) leaves them out. */
#define CRXFAST_META_MORE 0x2

/* The metadata of an open file: reads the header from the file behind h. */
CRXFAST_API ic_status crxfast_read_meta(const crxfast_handle *h, int32_t flags, char *buf, int32_t cap,
                                        int32_t *length);
/* The metadata of header bytes the caller already holds: head[0, n) is the CR3 up to its mdat box (without the
 * CTMD keys). */
CRXFAST_API ic_status crxfast_read_meta_buf(const uint8_t *head, size_t n, int32_t flags, char *buf, int32_t cap,
                                            int32_t *length);
/* The metadata of the file at path, without crxfast_open() (about 0.3 ms instead of 3 ms). */
CRXFAST_API ic_status crxfast_read_meta_path(const char *path, int32_t flags, char *buf, int32_t cap, int32_t *length);

#ifdef __cplusplus
}
#endif
#endif

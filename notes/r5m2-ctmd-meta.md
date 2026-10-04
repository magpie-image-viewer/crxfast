# R5 Mark II CTMD metadata in crxfast (0.2.0)

Implements the decoding described in `r5m2-burst-shot-number.md`: burst shot number, power-on
and capture time, file numbers, image stabilization mode and the newest AF tracking record,
read from the CameraInfo block of the CTMD track.

## What is exported

- `crxfast_r5m2_meta_path()` and `crxfast_camera_info_path()` read a file by path. They walk
  `moov/trak/mdia/minf/stbl` with `pread` (first trak whose first sample entry is CTMD, offset
  from `co64` or `stco`, size from `stsz`), read the first 12 KB of the CTMD sample, find the
  record of type 8 (a TIFF maker-note IFD) and take tag 0x000d (CameraInfo, 0x1123 to 65536
  bytes; 4608 on the R5 Mark II). No LibRaw open: about 0.01 ms warm.
- `crxfast_get_r5m2_meta()` and `crxfast_get_camera_info()` do the same for an open handle and
  return 1 (not available) unless the LibRaw model is `EOS R5m2` or `EOS R5 Mark II`.
  Parsing happens on the first call, so `crxfast_open()` costs the same as before.
- Every offset and length is bounds-checked against the file size and the buffers; any
  mismatch returns "not available" or a read error, never a partial struct. No byte-order
  assumption: values are assembled byte by byte, in the TIFF byte order of the IFD except the
  big-endian burst shot number.
- ABI version stays 1 (no signature changed); the version string is `crxfast 0.2.0`.

## Checks

- Equivalence with the Python reader of the Magpie viewer (`field/r5m2tags.py`, which follows the
  exiftool fork's `CameraInfoR5m2` table): 2297 frames from eight folders (2231 R5 Mark II,
  66 R8), every CTMD tag compared, and the raw 4608-byte block compared byte for byte through the
  path and the handle forms: 0 mismatches. The 66 R8 files return "not available" through the
  handle form.
- AddressSanitizer + UndefinedBehaviorSanitizer build: 50 real files and 71 truncated or
  byte-corrupted copies (made in scratch) through all four call forms: 0 reports.

## LensInitializationCount of 4608

This counter was called LensPowerOnCount until 2026-10-05. It counts lens initialisations
(one per power-on and one per IS switch flip); the camera reads it at power-on only.

Some frames show a LensInitializationCount of 4608 (0x1200) in the Magpie viewer. It is not a decoding
fault. LensInitializationCount, LensFocusDriveCount and LensDriveCount2 are not CTMD fields: they come
from the CMT3 LensInfo block (3-byte big-endian values at bytes 6, 9 and 12), so this library does
not export them. The RF100-500 counter really counts 4539 (12 Sep), 4608 (15 Sep), 4630 (24 Sep)
in step with the lens focus drive count, and the exiftool fork reads 4608 on the same frames.
The value happens to equal 0x1200.

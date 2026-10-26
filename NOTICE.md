# Notice and credits

crxfast is distributed under the GNU Lesser General Public License version 2.1 only
(`LGPL-2.1-only`); the full text is in [LICENSE](LICENSE), a copy of LibRaw's `LICENSE.LGPL`.

## Derived code: LibRaw `src/decoders/crx.cpp`

The CRX (Canon CR3) decoder in `src/` (`linedec.cpp`, `wavelet.cpp`, `qstep.cpp`, `header.cpp`, `bitstream.cpp`) is derived from the file
`src/decoders/crx.cpp` of LibRaw:

    Copyright (C) 2018-2019 Alexey Danilchenko
    Copyright (C) 2019 Alex Tutubalin, LibRaw LLC

The entropy decoder, the dequantisation and the inverse wavelet follow that code; crxfast
rewrote the bitstream reader, added row-window decoding, plane selection and threading, and
writes straight into a caller's buffer (the list of changes is at the top of
`src/internal.h`). Every output pixel is checked to be identical to LibRaw's decode (see the
README).

LibRaw offers its code under either the GNU LGPL version 2.1 or the Common Development and
Distribution License 1.0, at the user's choice. crxfast takes it under the LGPL version 2.1 and
does not offer the CDDL option.

## Derived tables: ExifTool

The metadata reader (`src/meta.cpp`) follows the conversions, conditions and tag priorities of ExifTool by Phil Harvey
(https://exiftool.org), version 13.59, which is distributed under the Perl Artistic License or the GNU GPL
(at the user's choice). `tools/gen_meta_tables.pl` reads ExifTool's Canon and Exif tables with a local ExifTool
checkout and writes `src/meta_tables.h` and `src/meta_tables.cpp`: the numbers and the texts ExifTool prints for them
(Canon Quality, FocusMode, MeteringMode, AFConfig and so on). Only these facts are taken, as data; no ExifTool
Perl code is part of crxfast, and building crxfast needs neither Perl nor ExifTool. Thanks to Phil Harvey and
the ExifTool contributors, whose reverse-engineering of the Canon maker notes makes this possible.

## Development history: LibRaw code in crxfast

LibRaw is no longer part of `libcrxfast`: the library does not link LibRaw, does not download it and
contains none of its object code. LibRaw's code was used in the development of crxfast, and parts of
it live on as source:

- The CRX decoder (see above).
- `src/cr3open.cpp` and `src/cr3open_data.h`: the CR3 container walk (ISO BMFF boxes, CMT1/CMT2/CMT3
  IFDs, the CRX track header, the CTMD track), the Canon maker-note tags that give sizes, crop,
  black and white levels, white balance and ISO/shutter/aperture/focal length, and the Canon
  tables (sensor sizes, camera ids, and the camera colour matrices) were ported from LibRaw
  0.22.1 (`src/metadata/canon.cpp`, `src/metadata/cr3_parser.cpp`, `src/metadata/identify.cpp`,
  `src/tables/colordata.cpp`, `src/tables/wblists.cpp`, `src/utils/open.cpp`). The colour matrices originate from Adobe's
  DNG Converter, as collected in dcraw by Dave Coffin and in LibRaw (`adobe_coeff`).
  Every field of `crxfast_info` is checked to be bit-identical to what LibRaw reports.

    Copyright (C) 2008-2025 LibRaw LLC (https://www.libraw.org)

LibRaw offers its code under either the GNU LGPL version 2.1 or the Common Development and
Distribution License 1.0; crxfast takes the LGPL version 2.1. LibRaw itself contains code from dcraw
(Dave Coffin), DCB and FBDD (Jacek Gozdz, BSD-style), the X3F library (Roland Karlsson, BSD-style) and
the Adobe DNG SDK (MIT); see the `COPYRIGHT` file of the LibRaw release.

With the CMake option `CRXFAST_LIBRAW_REFERENCE=ON` the build downloads LibRaw (or uses `LIBRAW_DIR`)
and builds only the reference tools that compare crxfast with LibRaw (`crxbench`). Nothing of it is
in the library.

## Other

- numpy is used by the Python binding and the tools (BSD-3-Clause).

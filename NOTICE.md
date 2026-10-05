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

## Linked library: LibRaw

`libcrxfast` links LibRaw statically and uses `LibRaw::open_file()` to parse the CR3 container,
EXIF data, Canon makernotes and colour data. LibRaw is not included in this repository: the CMake
build downloads the official release tarball (LibRaw 0.22.1 by default, checked against a SHA-256
hash) or compiles a LibRaw tree given with `LIBRAW_DIR`. LibRaw is

    Copyright (C) 2008-2025 LibRaw LLC (https://www.libraw.org)

and is used here under the GNU LGPL version 2.1. LibRaw itself contains code from dcraw
(Dave Coffin), DCB and FBDD (Jacek Gozdz, BSD-style), the X3F library (Roland Karlsson,
BSD-style) and the Adobe DNG SDK (MIT); see the `COPYRIGHT` file of the LibRaw release.

Because `libcrxfast` contains LibRaw, a binary of it must be distributed under the LGPL 2.1 with
LibRaw's notices, and anyone receiving it may rebuild it against a modified LibRaw with this
repository's CMake build (`LIBRAW_DIR`).

## Other

- numpy is used by the Python binding and the tools (BSD-3-Clause).

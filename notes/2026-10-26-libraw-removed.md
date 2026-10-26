# LibRaw removed from crxfast (2026-10-26)

What was derived from LibRaw 0.22.1 and what is gone.

Derived, kept as source (credits in NOTICE.md, README.md and the file headers):

- The CRX decoder (`bitstream.cpp`, `header.cpp`, `linedec.cpp`, `plane.cpp`, `qstep.cpp`, `wavelet.cpp`): unchanged by this work.
- `src/cr3open.cpp`: the CR3 container walk, the Canon maker-note tags that fill `crxfast_info`, the Canon part of identify
  (frame size table, margins, normalised model, filters, cam_mul check), `adobe_coeff`, `cam_xyz_coeff` and the
  inset-crop rules of `open_datastream`, written to give the values LibRaw gave, nothing more.
- `src/cr3open_data.h`: Canon sensor size table, Canon camera-id table, Canon colour matrices (148 entries, all of
  LibRaw's Canon `adobe_coeff` entries, which includes every CR3 body: R, Ra, RP, R3, R5, R5 C, R5 Mark II, R6, R6 Mark II,
  R7, R8, R10, R50, R100, R1, M50, M50 Mark II, M6 Mark II, M200, 90D, 250D, 850D, 1D X Mark III, G5 X Mark II,
  G7 X Mark III, SX70 HS). Matrices come from Adobe DNG Converter via dcraw and LibRaw.

Gone: the LibRaw FetchContent download, the `crxfast_libraw` static library, the `--exclude-libs` link option and the
patched-LibRaw `grab()` in `api.cpp`. `libcrxfast.so` has no LibRaw code (592 KB against 1.29 MB), the same 36 exports, the
same shared-library dependencies, ABI 2.

Kept behind `-DCRXFAST_LIBRAW_REFERENCE=ON` (off by default): LibRaw fetch and `crxbench` (and `tools/window_all.py`, which runs it).
`test_prune`, `test_cpu_opt` and `test_render_parity` do not use LibRaw headers and are built with `CRXFAST_BUILD_TESTS` alone.

Behaviour worth knowing:

- Unknown body (no entry in the colour table): `cam_xyz` and `rgb_cam` stay zero and `pre_mul` is the normalised `cam_mul`,
  as in LibRaw. No Canon CR3 body in LibRaw 0.22.1 is missing from the table.
- Bit-identity needed one decision: `cleft`/`ctop` are not tag 0x009a alone. LibRaw's `open_datastream` wipes an
  implausible Canon crop and then adds SensorInfo's DefaultCropAbsolute (or replaces the crop when there is no AspectInfo).
  The port does the same in `insetCrop()`, with ushort arithmetic.
- Not ported (cannot occur for CR3 with 14 bit CRX): the `raw_bps < 14` rescale of black and white levels, the older Canon
  colour-data layouts of CRW/CR2 bodies, DNG and sRAW branches.
- Errors: missing file `IC_E_IO` ("cannot open file for reading"), not a CR3 `IC_E_FORMAT` ("not a CR3 file"). The message text
  differs from the old "LibRaw open_file failed ..." text.

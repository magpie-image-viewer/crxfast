# R5 Mark II: burst shot number and power-on time (implemented in 0.2.0, see r5m2-ctmd-meta.md)

Two per-frame fields the Magpie viewer could use, for example to group a burst and show
"frame 12 of the burst" without relying on file numbers or capture-time gaps. Neither is
exposed by LibRaw, so crxfast does not report them yet.

Both live in the Canon CameraInfo block (makernote tag 0x000d, 4608 bytes). In R5 Mark II
CR3 files this block is not in CMT3. It is in the timed metadata: track 4 (CTMD), the first
sample, record type 8. Type 8 holds a little-endian TIFF makernote IFD (record tag 0x927c),
and tag 0x000d is in that IFD.

- **BurstShotNumber:** CameraInfo offset 0x0f70, uint32 big-endian.
  - 1 for single shots and for the first frame of a continuous burst, then +1 per frame.
  - Checked on 17,547 consecutive frame pairs: every pair either went +1 or reset to 1.
  - The highest value seen was 201.
  - Deleted frames leave matching gaps, so a culled burst still shows each frame's original
    position.
  - The FileInfo SequenceNumber is always 0 on this body, so it can't be used instead.
- **PowerOnTime:** CameraInfo offset 0x084b, uint32 little-endian.
  - The time the camera was switched on, stored as local time in Unix time format; there is no
    time-zone conversion.
  - Constant within a power session, so it separates power sessions.
  - Offset 0x084f holds the capture time in the same encoding, to whole seconds.

The same decoding is on the exiftool branch `canon-r5m2-makernotes` (Canon.pm,
`%Image::ExifTool::Canon::CameraInfoR5m2`). Reading the CTMD sample needs these boxes:
`moov/trak[3]/mdia/minf/stbl`, with `co64` for the sample offset and `stsz` for its size. The
sample is a list of records, each with a 12-byte little-endian header: uint32 size, uint16 type,
then 6 bytes skipped.

The CameraInfo layout is not fully stable. Its leading AF history ring uses 168-byte records on
almost every frame, but 112-byte records on a few. Offsets 0x084b and 0x0f70 read correctly in
both layouts on the frames checked.

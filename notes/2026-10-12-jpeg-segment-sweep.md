# crxfast_encode_jpeg: restart segment sweep

Frame: 8192 x 5464 RGB8 (R52_0199 raw render, the camera crop), q92, 4:2:0, 16 logical CPUs, libjpeg-turbo 3.2.0.
Baseline: PIL `Image.save(quality=92)`, 108 ms (plus 24 ms `fromarray`); crxfast on 1 thread: 73 ms.
MCU = 16 x 16 pixels = 768 bytes of RGB8. One MCU row = 512 MCUs = 393 KB (L2); 64 MCUs x 16 rows = 49 KB (L1, 48 KB).
Times: median of 15 interleaved rounds (encode call only), same process. Size = JPEG bytes against the single-pass
file (6501298 bytes). "identical" = decoded pixels equal to the PIL decode (checked on all the marked rows).

Segment layouts (global restart interval = segment size):

- strips N: N segments of whole MCU rows (one task each)
- rows u: tasks and segments of u MCU rows
- sub-image k: segment = a (k * 16)-px wide sub-image encoded as a JPEG of its own (one libjpeg run per segment)
- restart k: one libjpeg run per MCU row with the restart interval k MCUs set in libjpeg (it writes the RSTn itself)

Measured with the experimental build that had all four layouts (sub-image and restart are the same bytes):

    layout            T=8 ms   T=16 ms   size overhead
    strips N=T          19.8     14.0     +0.00 %
    rows u=1            14.7     10.6     +0.03 %
    rows u=2            15.4     10.6     +0.01 %
    rows u=4            18.9     15.9     +0.00 %
    sub-image k=256     18.3     15.3     +0.05 %
    sub-image k=128     14.8     11.0     +0.11 %
    sub-image k=64      15.6     11.3     +0.23 %
    restart   k=128     15.4     11.3     +0.11 %
    restart   k=64      15.4     11.4     +0.23 %
    restart   k=32      16.6     12.0     +0.46 %
    restart   k=16      18.2     13.3     +0.92 %
    sub-image k=8       28.1     15.0     +1.84 %    (first single-pass-per-segment sweep, noisy)
    sub-image k=4       37.3     21.0     +3.69 %

Single thread: strips 73.2, rows u=1 73.4, sub-image k=64 77.1, restart k=16 91.4 ms.

Result: one MCU row per task (restart interval = MCUs per row) is the fastest or tied, and the cheapest in size. A
sub-row restart interval costs size and, below 32 MCUs, time (the per-segment libjpeg start/finish and the extra
bytes); L1-sized segments gain nothing because the 393 KB row already fits L2 and the input is read once either way.
Strips of N = threads lose to imbalance. The decoded pixels are identical in every layout. 2D tiles across MCU rows
are impossible in one baseline scan (the scan is raster order).

What limits the call now: Huffman coding of the output bytes (time grows with file size: 11 ms at 6.5 MB, 17 ms at
24.5 MB on 16 threads) and the DCT; the final 25 MB copy into one buffer is serial on purpose (16 threads faulting the
fresh pages cost 8 ms more than one thread copying them).

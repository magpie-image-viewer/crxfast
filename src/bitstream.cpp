/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast bitstream.cpp - buffered bitstream reader.
 *
 * Derived from LibRaw src/decoders/crx.cpp:
 *   Copyright (C) 2018-2019 Alexey Danilchenko
 *   Copyright (C) 2019 Alex Tutubalin, LibRaw LLC
 * LibRaw offers that file under the GNU Lesser General Public License version 2.1 or the
 * Common Development and Distribution License 1.0, at the user's choice. crxfast takes it
 * under the LGPL version 2.1, and this file is distributed under the GNU Lesser General
 * Public License version 2.1 only (see LICENSE and NOTICE.md). See the change list in internal.h.
 */
#include "internal.h"

namespace crx {

/* first_chunk: bytes of the first read (the expected share of the stream, see setupPlane);
 * later refills read up to CHUNK_BYTES */
int br_init(Br *br, crx_fd fd, int64_t off, int64_t size, size_t first_chunk, size_t margin)
{
    memset(br, 0, sizeof(*br));
    br->fd = fd;
    br->next_off = off;
    br->remaining = size;
    br->margin = margin;
    if (first_chunk < 2 * margin) first_chunk = 2 * margin;
    if ((int64_t)first_chunk > size) first_chunk = (size_t)size;
    br->first = first_chunk;
    size_t cap = first_chunk > CHUNK_BYTES ? first_chunk : CHUNK_BYTES;
    if ((int64_t)cap > size) cap = (size_t)size;
    cap += margin;
    br->cap = cap;
    br->buf = (uint8_t *)malloc(cap + PAD_BYTES);
    if (!br->buf) return -1;
    memset(br->buf, 0, PAD_BYTES); /* an empty stream reads zeros */
    return 0;
}

void br_free(Br *br)
{
    free(br->buf);
    br->buf = 0;
}

/* Make sure at least br->margin bytes are buffered ahead of the bit position (or the stream is
 * exhausted). Called once per line. */
CRX_NOINLINE int br_refill(Br *br)
{
    size_t bytepos = (size_t)(br->bitpos >> 3);
    size_t keep = br->filled > bytepos ? br->filled - bytepos : 0;
    if (bytepos > br->filled) {
        br->error = 1;
        return -1;
    }
    if (keep && bytepos) memmove(br->buf, br->buf + bytepos, keep);
    br->filled = keep;
    br->bitpos &= 7;
    size_t want = br->cap - keep;
    if (br->first) {
        if (want > br->first) want = br->first;
        br->first = 0;
    } else if (want > CHUNK_BYTES) want = CHUNK_BYTES;
    if ((int64_t)want > br->remaining) want = (size_t)br->remaining;
    if (want) {
        int64_t got = crx_pread(br->fd, br->buf + keep, want, br->next_off);
        if (got < 0) {
            br->error = 2;
            return -1;
        }
        br->filled += (size_t)got;
        br->next_off += got;
        br->remaining -= got;
        if ((size_t)got < want) br->remaining = 0; /* EOF: reads past it return zeros */
    }
    memset(br->buf + br->filled, 0, PAD_BYTES);
    return 0;
}


/* Golomb-Rice symbol: unary zero count z (terminating 1 consumed), then k bits, or 21 bits for z >= 41. */
CRX_NOINLINE uint32_t rd_sym_slow(const uint8_t *buf, uint64_t &bp, int k, size_t limit_bytes)
{
    uint32_t z = 0;
    for (;;) {
        if ((bp >> 3) >= limit_bytes) return 0x7fffffff; /* ran off the stream: propagate as an escape code */
        uint64_t w = br_peek(buf, bp);
        if (w) {
            int c = clz64(w);
            z += c;
            bp += c + 1;
            break;
        }
        int valid = 64 - (int)(bp & 7);
        z += valid;
        bp += valid;
    }
    if (z >= 41) return rd_bits(buf, bp, 21);
    if (k) return rd_bits(buf, bp, k) | (z << k);
    return z;
}

} // namespace crx

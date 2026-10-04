/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast.cpp - fast windowed CRX (Canon CR3) decoder.
 *
 * Derived from LibRaw src/decoders/crx.cpp:
 *   Copyright (C) 2018-2019 Alexey Danilchenko
 *   Copyright (C) 2019 Alex Tutubalin, LibRaw LLC
 * LibRaw offers that file under the GNU Lesser General Public License version 2.1 or the
 * Common Development and Distribution License 1.0, at the user's choice. crxfast takes it
 * under the LGPL version 2.1, and this file is distributed under the GNU Lesser General
 * Public License version 2.1 only (see LICENSE and NOTICE.md).
 *
 * Changes against LibRaw:
 *  - the bitstream reader works on a memory buffer filled by pread() in large chunks, with a
 *    64-bit big-endian peek window (one unaligned load + clz per symbol, no per-symbol bounds
 *    checks; the buffer is zero padded and bounds are checked once per line);
 *  - the entropy decoders keep the bit position, kParam and sParam in locals;
 *  - row-window decoding (rows above the window are entropy-decoded only, rows below are not
 *    read) and plane selection, matching the behaviour of the patched LibRaw reference;
 *  - optional within-frame threading: every (plane, subband) bitstream is decoded by a worker
 *    into a coefficient buffer, then the per-plane inverse wavelet runs in parallel;
 *  - output goes straight into a caller-supplied uint16 window buffer.
 */
#include "crxfast.h"
#include "libraw/libraw.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <intrin.h>
#else
#include <fcntl.h>
#include <unistd.h>
#endif

#if defined(__GNUC__) || defined(__clang__)
#define CRX_INLINE inline __attribute__((always_inline))
#define CRX_NOINLINE __attribute__((noinline))
#define CRX_RESTRICT __restrict__
#define LIKELY(x) __builtin_expect(!!(x), 1)
#define UNLIKELY(x) __builtin_expect(!!(x), 0)
#elif defined(_MSC_VER)
#define CRX_INLINE __forceinline
#define CRX_NOINLINE __declspec(noinline)
#define CRX_RESTRICT __restrict
#define LIKELY(x) (x)
#define UNLIKELY(x) (x)
#else
#define CRX_INLINE inline
#define CRX_NOINLINE
#define CRX_RESTRICT
#define LIKELY(x) (x)
#define UNLIKELY(x) (x)
#endif

#define _abs(x) (((x) ^ ((int32_t)(x) >> 31)) - ((int32_t)(x) >> 31))
#define _min(a, b) ((a) < (b) ? (a) : (b))
#define _constrain(x, l, u) ((x) < (l) ? (l) : ((x) > (u) ? (u) : (x)))

namespace {

/* ------------------------------------------------------------------ portable bit helpers */
static CRX_INLINE uint64_t bswap64(uint64_t v)
{
#if defined(__GNUC__) || defined(__clang__)
    return __builtin_bswap64(v);
#elif defined(_MSC_VER)
    return _byteswap_uint64(v);
#else
    return ((v & 0xffull) << 56) | ((v & 0xff00ull) << 40) | ((v & 0xff0000ull) << 24) | ((v & 0xff000000ull) << 8) |
           ((v >> 8) & 0xff000000ull) | ((v >> 24) & 0xff0000ull) | ((v >> 40) & 0xff00ull) | (v >> 56);
#endif
}

/* count of leading zero bits, v != 0 */
static CRX_INLINE int clz64(uint64_t v)
{
#if defined(__GNUC__) || defined(__clang__)
    return __builtin_clzll(v);
#elif defined(_MSC_VER)
    unsigned long idx;
    _BitScanReverse64(&idx, v);
    return 63 - (int)idx;
#else
    int n = 0;
    while (!(v & (1ull << 63))) {
        v <<= 1;
        ++n;
    }
    return n;
#endif
}

static CRX_INLINE uint64_t ld64be(const uint8_t *p)
{
    uint64_t v;
    memcpy(&v, p, 8);
    return bswap64(v);
}

static uint32_t sgetn(int n, const uint8_t *s)
{
    uint32_t v = 0;
    while (n-- > 0) v = (v << 8) | *s++;
    return v;
}

/* ------------------------------------------------------------------ file access */
#ifdef _WIN32
typedef HANDLE crx_fd;
static const crx_fd CRX_BADFD = INVALID_HANDLE_VALUE;
static crx_fd crx_fopen(const char *path)
{ return CreateFileA(path, GENERIC_READ, FILE_SHARE_READ, NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL); }
static void crx_fclose(crx_fd fd) { CloseHandle(fd); }
static int64_t crx_pread(crx_fd fd, void *buf, size_t n, int64_t off)
{
    size_t done = 0;
    while (done < n) {
        OVERLAPPED ov;
        memset(&ov, 0, sizeof(ov));
        ov.Offset = (DWORD)((off + done) & 0xffffffffu);
        ov.OffsetHigh = (DWORD)((off + done) >> 32);
        DWORD want = (DWORD)_min(n - done, (size_t)(1u << 30)), got = 0;
        if (!ReadFile(fd, (char *)buf + done, want, &got, &ov)) {
            if (GetLastError() == ERROR_HANDLE_EOF) break;
            return done ? (int64_t)done : -1;
        }
        if (!got) break;
        done += got;
    }
    return (int64_t)done;
}
static void crx_willneed(crx_fd, int64_t, int64_t) {}
#else
typedef int crx_fd;
static const crx_fd CRX_BADFD = -1;
static crx_fd crx_fopen(const char *path) { return open(path, O_RDONLY); }
static void crx_fclose(crx_fd fd) { close(fd); }
static int64_t crx_pread(crx_fd fd, void *buf, size_t n, int64_t off)
{
    size_t done = 0;
    while (done < n) {
        ssize_t r = pread(fd, (char *)buf + done, n - done, off + done);
        if (r < 0) return done ? (int64_t)done : -1;
        if (r == 0) break;
        done += (size_t)r;
    }
    return (int64_t)done;
}
/* Asks the kernel to start reading [off, off + n) into the page cache without waiting for it. */
static void crx_willneed(crx_fd fd, int64_t off, int64_t n)
{
#if defined(POSIX_FADV_WILLNEED)
    (void)posix_fadvise(fd, (off_t)off, (off_t)n, POSIX_FADV_WILLNEED);
#elif defined(F_RDADVISE)
    struct radvisory ra;
    ra.ra_offset = (off_t)off;
    ra.ra_count = (int)_min(n, (int64_t)0x7fffffff);
    (void)fcntl(fd, F_RDADVISE, &ra);
#else
    (void)fd, (void)off, (void)n;
#endif
}
#endif

/* ------------------------------------------------------------------ bitstream */
/* Bytes that must be buffered ahead of the bit position before a line is decoded. A symbol takes
 * at most 64 bits (41 zeros + 1 + 21, or z + 1 + k with z <= 40 and k <= 15, plus a run flag),
 * and a run takes fewer bits than the columns it covers, so one line of w columns needs at most
 * 8 * w bytes; the slack covers the per-line run tail. */
static size_t lineMarginBytes(uint32_t width) { return (size_t)width * 8 + 4096; }
static const size_t PAD_BYTES = 64;       /* zero bytes after the buffered data (reads run up to ~40 past it) */
static const size_t SLOW_LIMIT_BYTES = 32; /* slow symbol paths stop this far past the buffered data */
static const size_t CHUNK_BYTES = 512 * 1024;

struct Br {
    uint8_t *buf;      /* allocation of cap + PAD_BYTES */
    size_t cap;
    size_t filled;     /* valid bytes in buf */
    uint64_t bitpos;   /* bit position in buf */
    int64_t next_off;  /* next file offset to read */
    int64_t remaining; /* bytes of this stream not yet read */
    size_t margin;     /* bytes kept buffered ahead of the bit position (lineMarginBytes) */
    size_t first;      /* size of the first read; 0 once it is done */
    crx_fd fd;
    int error;
};

/* first_chunk: bytes of the first read (the expected share of the stream, see setupPlane);
 * later refills read up to CHUNK_BYTES */
static int br_init(Br *br, crx_fd fd, int64_t off, int64_t size, size_t first_chunk, size_t margin)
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

static void br_free(Br *br)
{
    free(br->buf);
    br->buf = 0;
}

/* Make sure at least br->margin bytes are buffered ahead of the bit position (or the stream is
 * exhausted). Called once per line. */
static CRX_NOINLINE int br_refill(Br *br)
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

static CRX_INLINE int br_ensure(Br *br)
{
    if (LIKELY((br->filled << 3) - br->bitpos >= br->margin * 8 || br->remaining == 0)) return 0;
    return br_refill(br);
}

/* bit position sanity check after a line: reading beyond the buffered bytes means a corrupt stream */
static CRX_INLINE int br_check(Br *br) { return (br->bitpos >> 3) > br->filled ? -1 : 0; }

static CRX_INLINE uint64_t br_peek(const uint8_t *buf, uint64_t bp) { return ld64be(buf + (bp >> 3)) << (bp & 7); }

/* n in [1, 32] */
static CRX_INLINE uint32_t rd_bits(const uint8_t *buf, uint64_t &bp, int n)
{
    uint64_t w = br_peek(buf, bp);
    bp += n;
    return (uint32_t)(w >> (64 - n));
}

static CRX_INLINE uint32_t rd_bit(const uint8_t *buf, uint64_t &bp)
{
    uint32_t b = (buf[bp >> 3] >> (7 - (bp & 7))) & 1;
    ++bp;
    return b;
}

/* Golomb-Rice symbol: unary zero count z (terminating 1 consumed), then k bits, or 21 bits for z >= 41. */
static CRX_NOINLINE uint32_t rd_sym_slow(const uint8_t *buf, uint64_t &bp, int k, size_t limit_bytes)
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

static CRX_INLINE uint32_t rd_sym(const uint8_t *buf, uint64_t &bp, int k, size_t limit_bytes)
{
    uint64_t w = br_peek(buf, bp);
    if (LIKELY(w)) {
        int z = clz64(w);
        if (LIKELY(z < 41)) {
            if (LIKELY(z + k <= 55)) {
                w <<= z + 1;
                bp += z + 1 + k;
                return (uint32_t)((w >> 1) >> (63 - k)) | ((uint32_t)z << k);
            }
            bp += z + 1;
            if (k) return rd_bits(buf, bp, k) | ((uint32_t)z << k);
            return (uint32_t)z;
        }
        bp += z + 1;
        return rd_bits(buf, bp, 21);
    }
    return rd_sym_slow(buf, bp, k, limit_bytes);
}

static CRX_INLINE int32_t predictK(int32_t prevK, uint32_t bitCode, int32_t maxVal)
{
    int32_t newKParam =
        prevK - (bitCode < (uint32_t)(1 << prevK >> 1)) + ((bitCode >> prevK) > 2) + ((bitCode >> prevK) > 5);
    return !maxVal || newKParam < maxVal ? newKParam : maxVal;
}

/* ------------------------------------------------------------------ tables */
static const int32_t exCoefNumTbl[144] = {
    1, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0,
    1, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1, 1, 1, 1, 0, 0, 1, 0, 1, 0, 0, 0, 1, 2, 2, 1, 0, 0, 1, 1, 1, 1, 0, 0,
    1, 1, 1, 1, 0, 0, 1, 0, 1, 0, 0, 0, 1, 2, 2, 1, 0, 0, 1, 1, 1, 1, 0, 0, 1, 1, 1, 1, 1, 1, 1, 0, 1, 0, 1, 0,
    1, 2, 2, 2, 2, 1, 1, 1, 1, 2, 2, 1, 1, 1, 1, 2, 2, 1, 1, 0, 1, 1, 1, 1, 1, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1};

static const int32_t q_step_tbl[8] = {0x28, 0x2D, 0x33, 0x39, 0x40, 0x48, 0, 0};

static const uint32_t JS[32] = {1,    1,    1,     1,     2,     2,     2,      2,      4,      4,     4,
                                4,    8,    8,     8,     8,     0x10,  0x10,   0x20,   0x20,   0x40,  0x40,
                                0x80, 0x80, 0x100, 0x200, 0x400, 0x800, 0x1000, 0x2000, 0x4000, 0x8000};

static const uint32_t J[32] = {0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2,    2,    3,    3,    3,    3,
                               4, 4, 5, 5, 6, 6, 7, 7, 8, 9, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F};

/* ------------------------------------------------------------------ structures */
struct BandParam {
    Br br;
    int32_t subbandWidth;
    int32_t subbandHeight;
    int32_t roundedBitsMask;
    int32_t roundedBits;
    int32_t curLine;
    int32_t *lineBuf0;
    int32_t *lineBuf1;
    int32_t *lineBuf2;
    int32_t sParam;
    int32_t kParam;
    int32_t *paramData;
    int32_t *nonProgrData;
    bool supportsPartial;
};

struct Wavelet {
    int32_t *subband0Buf;
    int32_t *subband1Buf;
    int32_t *subband2Buf;
    int32_t *subband3Buf;
    int32_t *lineBuf[8];
    int16_t curLine;
    int16_t curH;
    int8_t fltTapH;
    int16_t height;
    int16_t width;
};

struct QStep {
    uint32_t *qStepTbl;
    int width;
    int height;
};

/* static (per file) subband description */
struct SubbandDesc {
    uint16_t width, height;
    int32_t qParam;
    int32_t qStepBase;
    uint32_t qStepMult;
    bool supportsPartial;
    int64_t dataSize;
    int64_t dataOffset;
    short rowStartAddOn, rowEndAddOn, colStartAddOn, colEndAddOn, levelShift;
};

struct CompDesc {
    int8_t compNumber;
    int64_t dataOffset;
    int32_t compSize;
    bool supportsPartial;
    int32_t roundedBitsMask;
    int8_t tileFlag;
    std::vector<SubbandDesc> bands;
};

struct TileDesc {
    int8_t tileFlag;
    int8_t tileNumber;
    int64_t dataOffset;
    int32_t tileSize;
    uint16_t width, height;
    bool hasQPData;
    uint32_t mdatQPDataSize;
    uint16_t mdatExtraSize;
    std::vector<CompDesc> comps;
    std::vector<QStep> qStep;      /* per level */
    std::vector<uint32_t> qStepData;
};

/* per decode, per subband state */
struct Subband {
    const SubbandDesc *d;
    BandParam *bandParam;
    int32_t *bandBuf;       /* one dequantised line */
    int32_t kParam;         /* only for the old (qParam) format */
    int32_t qParam;
    int64_t mdatOffset;
  /* prefetched lines (threaded mode) */
    int32_t *pre;
    int pre_count, pre_used;
};

struct PlaneComp {
    const CompDesc *d;
    std::vector<Subband> subBands;
    std::vector<Wavelet> wvlt;
    std::vector<int32_t> wvltData;
    int8_t tileFlag;
};

enum TileFlags {
    E_HAS_TILES_ON_THE_RIGHT = 1,
    E_HAS_TILES_ON_THE_LEFT = 2,
    E_HAS_TILES_ON_THE_BOTTOM = 4,
    E_HAS_TILES_ON_THE_TOP = 8
};

/* ------------------------------------------------------------------ line decoders */
/* Each decoder is the LibRaw one with the bitstream state, kParam and sParam held in locals. */

#define RD_SYM() rd_sym(buf, bp, k, lim)

static CRX_INLINE void decodeSymbolL1(BandParam *param, const uint8_t *buf, uint64_t &bp, int &k, size_t lim,
                                      int32_t doMedianPrediction, int32_t notEOL)
{
    if (doMedianPrediction) {
        int32_t symb[4];
        int32_t delta = param->lineBuf0[1] - param->lineBuf0[0];
        symb[2] = param->lineBuf1[0];
        symb[0] = symb[1] = delta + symb[2];
        symb[3] = param->lineBuf0[1];
        param->lineBuf1[1] = symb[(((param->lineBuf0[0] < param->lineBuf1[0]) ^ (delta < 0)) << 1) +
                                  ((param->lineBuf1[0] < param->lineBuf0[1]) ^ (delta < 0))];
    } else param->lineBuf1[1] = param->lineBuf0[1];

    uint32_t bitCode = RD_SYM();
    param->lineBuf1[1] += -(int32_t)(bitCode & 1) ^ (int32_t)(bitCode >> 1);
    if (notEOL) {
    /* unsigned arithmetic: the difference is often negative, and shifting a negative value left is
     * undefined before C++20 (the result is the same two's complement value) */
        int32_t nextDelta = (int32_t)(((uint32_t)param->lineBuf0[2] - (uint32_t)param->lineBuf0[1]) << 1);
        bitCode = (bitCode + _abs(nextDelta)) >> 1;
        ++param->lineBuf0;
    }
    k = predictK(k, bitCode, 15);
    ++param->lineBuf1;
}

static int decodeLineL1(BandParam *param)
{
    Br &br = param->br;
    const uint8_t *buf = br.buf;
    uint64_t bp = br.bitpos;
    size_t lim = br.filled + SLOW_LIMIT_BYTES;
    int k = param->kParam, s = param->sParam;
    int length = param->subbandWidth;

    param->lineBuf1[0] = param->lineBuf0[1];
    for (; length > 1; --length) {
        if (param->lineBuf1[0] != param->lineBuf0[1] || param->lineBuf1[0] != param->lineBuf0[2]) {
            decodeSymbolL1(param, buf, bp, k, lim, 1, 1);
        } else {
            int nSyms = 0;
            if (rd_bit(buf, bp)) {
                nSyms = 1;
                while (rd_bit(buf, bp)) {
                    nSyms += JS[s];
                    if (nSyms > length) {
                        nSyms = length;
                        break;
                    }
                    if (s < 31) ++s;
                    if (nSyms == length) break;
                }
                if (nSyms < length) {
                    if (J[s]) nSyms += rd_bits(buf, bp, J[s]);
                    if (s > 0) --s;
                    if (nSyms > length) return -1;
                }
                length -= nSyms;
                param->lineBuf0 += nSyms;
                while (nSyms-- > 0) {
                    param->lineBuf1[1] = param->lineBuf1[0];
                    ++param->lineBuf1;
                }
            }
            if (length > 0) decodeSymbolL1(param, buf, bp, k, lim, 0, (length > 1));
        }
    }
    if (length == 1) decodeSymbolL1(param, buf, bp, k, lim, 1, 0);
    param->lineBuf1[1] = param->lineBuf1[0] + 1;
    br.bitpos = bp;
    param->kParam = k;
    param->sParam = s;
    return 0;
}

static CRX_INLINE void decodeSymbolL1Rounded(BandParam *param, const uint8_t *buf, uint64_t &bp, int &k, size_t lim,
                                             int32_t doSym, int32_t doCode)
{
    int32_t sym = param->lineBuf0[1];
    if (doSym) {
        int32_t symb[4];
        int32_t deltaH = param->lineBuf0[1] - param->lineBuf0[0];
        symb[2] = param->lineBuf1[0];
        symb[0] = symb[1] = deltaH + symb[2];
        symb[3] = param->lineBuf0[1];
        sym = symb[(((param->lineBuf0[0] < param->lineBuf1[0]) ^ (deltaH < 0)) << 1) +
                   ((param->lineBuf1[0] < param->lineBuf0[1]) ^ (deltaH < 0))];
    }
    uint32_t bitCode = RD_SYM();
    int32_t code = -(int32_t)(bitCode & 1) ^ (int32_t)(bitCode >> 1);
    param->lineBuf1[1] = param->roundedBitsMask * 2 * code + (code >> 31) + sym;
    if (doCode) {
        if (param->lineBuf0[2] > param->lineBuf0[1])
            code = (param->lineBuf0[2] - param->lineBuf0[1] + param->roundedBitsMask - 1) >> param->roundedBits;
        else code = -((param->lineBuf0[1] - param->lineBuf0[2] + param->roundedBitsMask) >> param->roundedBits);
        k = predictK(k, (bitCode + 2 * _abs(code)) >> 1, 15);
    } else k = predictK(k, bitCode, 15);
    ++param->lineBuf1;
}

static int decodeLineRounded(BandParam *param)
{
    Br &br = param->br;
    const uint8_t *buf = br.buf;
    uint64_t bp = br.bitpos;
    size_t lim = br.filled + SLOW_LIMIT_BYTES;
    int k = param->kParam, s = param->sParam;
    int32_t valueReached = 0;

    param->lineBuf0[0] = param->lineBuf0[1];
    param->lineBuf1[0] = param->lineBuf0[1];
    int32_t length = param->subbandWidth;

    for (; length > 1; --length) {
        if (_abs(param->lineBuf0[2] - param->lineBuf0[1]) > param->roundedBitsMask) {
            decodeSymbolL1Rounded(param, buf, bp, k, lim, 1, 1);
            ++param->lineBuf0;
            valueReached = 1;
        } else if (valueReached || _abs(param->lineBuf0[0] - param->lineBuf1[0]) > param->roundedBitsMask) {
            decodeSymbolL1Rounded(param, buf, bp, k, lim, 1, 1);
            ++param->lineBuf0;
            valueReached = 0;
        } else {
            int nSyms = 0;
            if (rd_bit(buf, bp)) {
                nSyms = 1;
                while (rd_bit(buf, bp)) {
                    nSyms += JS[s];
                    if (nSyms > length) {
                        nSyms = length;
                        break;
                    }
                    if (s < 31) ++s;
                    if (nSyms == length) break;
                }
                if (nSyms < length) {
                    if (J[s]) nSyms += rd_bits(buf, bp, J[s]);
                    if (s > 0) --s;
                }
                if (nSyms > length) return -1;
            }
            length -= nSyms;
            param->lineBuf0 += nSyms;
            while (nSyms-- > 0) {
                param->lineBuf1[1] = param->lineBuf1[0];
                ++param->lineBuf1;
            }
            if (length > 1) {
                decodeSymbolL1Rounded(param, buf, bp, k, lim, 0, 1);
                ++param->lineBuf0;
                valueReached = _abs(param->lineBuf0[1] - param->lineBuf0[0]) > param->roundedBitsMask;
            } else if (length == 1) decodeSymbolL1Rounded(param, buf, bp, k, lim, 0, 0);
        }
    }
    if (length == 1) decodeSymbolL1Rounded(param, buf, bp, k, lim, 1, 0);
    param->lineBuf1[1] = param->lineBuf1[0] + 1;
    br.bitpos = bp;
    param->kParam = k;
    param->sParam = s;
    return 0;
}

static CRX_INLINE void zero32(int32_t *p, int n)
{
    if (n <= 8)
        for (int i = 0; i < n; i++) p[i] = 0;
    else memset(p, 0, (size_t)n * sizeof(int32_t));
}

/* the hot one: every subband except LL of a C-RAW file.
 *
 * Lean port of crxDecodeLineNoRefPrevLine. Facts used (all provable from the reference code):
 *  - kParam never exceeds 15 in this variant (the top line clamps to 15, every later k is
 *    either min(kp, 15) or kp + 1 <= lineBuf2[i + 1] - 1 <= 15 by induction), so a symbol with
 *    z < 41 zeros always fits in 56 bits: z + 1 + k <= 56;
 *  - for z < 41 the reference's bitCode >> k equals z, and bitCode < (1 << k >> 1) equals
 *    "z == 0 and the first payload bit is 0 and k != 0";
 *  - the run-length flag bits are read as one leading-ones count (the reference reads them one
 *    at a time; both stop at the same bit);
 *  - lineBuf1 receives the raw Golomb code (the reference stores its zigzag decode); it is only
 *    read as a zero / non-zero context by this line and the next, and decodeLine applies the
 *    zigzag when it copies the line out.
 *
 * Bit reader: acc holds the next 64 bits of the stream left-aligned, count of them are
 * accounted for (56..63 after every refill), p points at the byte holding bit count. Consuming
 * n <= 56 bits shifts acc and refills it branch-free from p; the refill load only depends on
 * the previous iteration, which keeps the load latency off the symbol-to-symbol chain. */
static const int8_t KD[64] = {0, 0, 0, 1, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,
                              2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,
                              2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2};

struct SlowSym {
    uint64_t bp;
    uint32_t code;
    int kp; /* -1: ran off the buffered bytes */
};

/* rare path: 41 or more zeros (escape), or a window that ran off the buffered bytes */
static CRX_NOINLINE SlowSym symSlow(const uint8_t *buf, uint64_t bp, int k, size_t lim)
{
    SlowSym r;
    uint32_t z = 0;
    for (;;) {
        if ((bp >> 3) >= lim) {
            r.bp = bp;
            r.code = 0;
            r.kp = -1;
            return r;
        }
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
    uint32_t code;
    if (z >= 41) code = rd_bits(buf, bp, 21);
    else if (k) code = rd_bits(buf, bp, k) | (z << k);
    else code = z;
    r.bp = bp;
    r.code = code;
    uint32_t zc = code >> k;
    r.kp = k - (code < (uint32_t)(1 << k >> 1)) + (zc > 2) + (zc > 5);
    return r;
}

#define RD_INIT(bp_)                                                                                                   \
    {                                                                                                                  \
        uint64_t b_ = (bp_);                                                                                           \
        p = buf + (b_ >> 3) + 7;                                                                                       \
        acc = ld64be(p - 7) << (b_ & 7);                                                                               \
        count = 56 - (int)(b_ & 7);                                                                                    \
        acc |= ld64be(p) >> count;                                                                                     \
        p += (63 - count) >> 3;                                                                                        \
        count |= 56;                                                                                                   \
    }
#define RD_BP() ((uint64_t)((p - buf) << 3) - (uint64_t)count)
/* n in [1, 56] */
#define RD_CONSUME(n_)                                                                                                 \
    {                                                                                                                  \
        int c_ = (n_);                                                                                                 \
        count -= c_;                                                                                                   \
        acc = (acc << c_) | (ld64be(p) >> count);                                                                      \
        p += (63 - count) >> 3;                                                                                        \
        count |= 56;                                                                                                   \
    }

/* Golomb-Rice symbol with parameter k (k <= 15): code and kp = crxPredictKParameter(k, code, 0) */
#define NR_SYM(code, kp)                                                                                               \
    {                                                                                                                  \
        uint64_t w_ = acc;                                                                                             \
        if (LIKELY((w_ >> 23) != 0)) {                                                                                 \
            int z_ = clz64(w_);                                                                                        \
            code = (uint32_t)(((w_ << (z_ + 1)) >> 1) >> (63 - k)) | ((uint32_t)z_ << k);                              \
            kp = k + KD[z_] - (int)(((w_ >> 62) == 2) & (k != 0));                                                     \
            RD_CONSUME(z_ + 1 + k);                                                                                    \
        } else {                                                                                                       \
            SlowSym r_ = symSlow(buf, RD_BP(), k, lim);                                                                \
            if (r_.kp < 0) return -1;                                                                                  \
            RD_INIT(r_.bp);                                                                                            \
            code = r_.code;                                                                                            \
            kp = r_.kp;                                                                                                \
        }                                                                                                              \
    }

/* k for the next column: min(kp, 15) when the column above is close, else kp + 1 */
#define NR_NEXTK(kp, above) (((above) - (kp) <= 1) ? ((kp) >= 15 ? 15 : (kp)) : (kp) + 1)

static CRX_NOINLINE int decodeLineNoRefPrevLine(BandParam *param)
{
    Br &br = param->br;
    const uint8_t *buf = br.buf;
    const size_t lim = br.filled + SLOW_LIMIT_BYTES;
    uint64_t acc;
    const uint8_t *p;
    int count;
    RD_INIT(br.bitpos);
    int k = param->kParam, s = param->sParam;
    const int W = param->subbandWidth;
    const int32_t *CRX_RESTRICT lb0 = param->lineBuf0;
    int32_t *CRX_RESTRICT lb1 = param->lineBuf1;
    int32_t *CRX_RESTRICT lb2 = param->lineBuf2;
    int32_t i = 0;
    int32_t prev = lb1[0]; /* lb1[i], the symbol just produced */
    int32_t n1 = lb0[1];   /* lb0[i + 1] */

    for (; i < W - 1; i++) {
        int32_t n2 = lb0[i + 2];
        if (n1 | n2 | prev) {
            uint32_t code;
            int kp;
            NR_SYM(code, kp);
            lb1[i + 1] = (int32_t)code;
            prev = (int32_t)code;
            k = NR_NEXTK(kp, lb2[i + 1]);
            n1 = n2;
        } else {
            int nSyms = 0;
            int flag = (int)(acc >> 63);
            RD_CONSUME(1);
            if (flag) {
                nSyms = 1;
                int c = clz64(~acc); /* run-length continuation bits, 63 at most */
                if (UNLIKELY(c > 55)) {
                    for (;;) {
                        int b = (int)(acc >> 63);
                        RD_CONSUME(1);
                        if (!b) break;
                        nSyms += JS[s];
                        if (i + nSyms > W) {
                            nSyms = W - i;
                            break;
                        }
                        if (s < 31) ++s;
                        if (i + nSyms == W) break;
                    }
                } else {
                    int consumed = c + 1; /* c ones and the terminating zero */
                    for (int j = 0; j < c; j++) {
                        nSyms += JS[s];
                        if (i + nSyms > W) {
                            nSyms = W - i;
                            consumed = j + 1;
                            break;
                        }
                        if (s < 31) ++s;
                        if (i + nSyms == W) {
                            consumed = j + 1;
                            break;
                        }
                    }
                    RD_CONSUME(consumed);
                }
                if (i + nSyms < W) {
                    if (J[s]) {
                        nSyms += (int)(acc >> (64 - J[s]));
                        RD_CONSUME(J[s]);
                    }
                    if (s > 0) --s;
                }
                if (i + nSyms > W) return -1;
                zero32(lb1 + i + 1, nSyms);
                zero32(lb2 + i, nSyms);
                i += nSyms;
            }
            if (i >= W - 1) {
                if (i == W - 1) {
                    uint32_t code;
                    int kp;
                    NR_SYM(code, kp);
                    lb1[i + 1] = (int32_t)(code + 1);
                    k = kp >= 15 ? 15 : kp;
                    lb2[i] = k;
                }
                i = W;
                break;
            }
            {
                uint32_t code;
                int kp;
                NR_SYM(code, kp);
                lb1[i + 1] = (int32_t)(code + 1);
                prev = (int32_t)(code + 1);
                k = NR_NEXTK(kp, lb2[i + 1]);
                n1 = lb0[i + 1];
            }
        }
        lb2[i] = k;
    }
    if (i == W - 1) {
        uint32_t code;
        int kp;
        NR_SYM(code, kp);
        lb1[i + 1] = (int32_t)code;
        k = kp >= 15 ? 15 : kp;
        lb2[i] = k;
    }
    br.bitpos = RD_BP();
    param->kParam = k;
    param->sParam = s;
    return 0;
}

/* zigzag decode of a raw-code line into bandBuf (the reference does this per symbol) */
static CRX_INLINE void unzigzag(int32_t *CRX_RESTRICT dst, const int32_t *CRX_RESTRICT src, int n)
{
    for (int i = 0; i < n; i++) {
        uint32_t c = (uint32_t)src[i];
        dst[i] = -(int32_t)(c & 1) ^ (int32_t)(c >> 1);
    }
}

static int decodeTopLineL1(BandParam *param)
{
    Br &br = param->br;
    const uint8_t *buf = br.buf;
    uint64_t bp = br.bitpos;
    size_t lim = br.filled + SLOW_LIMIT_BYTES;
    int k = param->kParam, s = param->sParam;
    param->lineBuf1[0] = 0;
    int32_t length = param->subbandWidth;

    for (; length > 1; --length) {
        if (param->lineBuf1[0]) param->lineBuf1[1] = param->lineBuf1[0];
        else {
            int nSyms = 0;
            if (rd_bit(buf, bp)) {
                nSyms = 1;
                while (rd_bit(buf, bp)) {
                    nSyms += JS[s];
                    if (nSyms > length) {
                        nSyms = length;
                        break;
                    }
                    if (s < 31) ++s;
                    if (nSyms == length) break;
                }
                if (nSyms < length) {
                    if (J[s]) nSyms += rd_bits(buf, bp, J[s]);
                    if (s > 0) --s;
                    if (nSyms > length) return -1;
                }
                length -= nSyms;
                while (nSyms-- > 0) {
                    param->lineBuf1[1] = param->lineBuf1[0];
                    ++param->lineBuf1;
                }
                if (length <= 0) break;
            }
            param->lineBuf1[1] = 0;
        }
        uint32_t bitCode = RD_SYM();
        param->lineBuf1[1] += -(int32_t)(bitCode & 1) ^ (int32_t)(bitCode >> 1);
        k = predictK(k, bitCode, 15);
        ++param->lineBuf1;
    }
    if (length == 1) {
        param->lineBuf1[1] = param->lineBuf1[0];
        uint32_t bitCode = RD_SYM();
        param->lineBuf1[1] += -(int32_t)(bitCode & 1) ^ (int32_t)(bitCode >> 1);
        k = predictK(k, bitCode, 15);
        ++param->lineBuf1;
    }
    param->lineBuf1[1] = param->lineBuf1[0] + 1;
    br.bitpos = bp;
    param->kParam = k;
    param->sParam = s;
    return 0;
}

static int decodeTopLineRounded(BandParam *param)
{
    Br &br = param->br;
    const uint8_t *buf = br.buf;
    uint64_t bp = br.bitpos;
    size_t lim = br.filled + SLOW_LIMIT_BYTES;
    int k = param->kParam, s = param->sParam;
    param->lineBuf1[0] = 0;
    int32_t length = param->subbandWidth;

    for (; length > 1; --length) {
        if (_abs(param->lineBuf1[0]) > param->roundedBitsMask) param->lineBuf1[1] = param->lineBuf1[0];
        else {
            int nSyms = 0;
            if (rd_bit(buf, bp)) {
                nSyms = 1;
                while (rd_bit(buf, bp)) {
                    nSyms += JS[s];
                    if (nSyms > length) {
                        nSyms = length;
                        break;
                    }
                    if (s < 31) ++s;
                    if (nSyms == length) break;
                }
                if (nSyms < length) {
                    if (J[s]) nSyms += rd_bits(buf, bp, J[s]);
                    if (s > 0) --s;
                    if (nSyms > length) return -1;
                }
            }
            length -= nSyms;
            while (nSyms-- > 0) {
                param->lineBuf1[1] = param->lineBuf1[0];
                ++param->lineBuf1;
            }
            if (length <= 0) break;
            param->lineBuf1[1] = 0;
        }
        uint32_t bitCode = RD_SYM();
        int32_t sVal = -(int32_t)(bitCode & 1) ^ (int32_t)(bitCode >> 1);
        param->lineBuf1[1] += param->roundedBitsMask * 2 * sVal + (sVal >> 31);
        k = predictK(k, bitCode, 15);
        ++param->lineBuf1;
    }
    if (length == 1) {
        uint32_t bitCode = RD_SYM();
        int32_t sVal = -(int32_t)(bitCode & 1) ^ (int32_t)(bitCode >> 1);
        param->lineBuf1[1] += param->roundedBitsMask * 2 * sVal + (sVal >> 31);
        k = predictK(k, bitCode, 15);
        ++param->lineBuf1;
    }
    param->lineBuf1[1] = param->lineBuf1[0] + 1;
    br.bitpos = bp;
    param->kParam = k;
    param->sParam = s;
    return 0;
}

static int decodeTopLineNoRefPrevLine(BandParam *param)
{
    Br &br = param->br;
    const uint8_t *buf = br.buf;
    uint64_t bp = br.bitpos;
    size_t lim = br.filled + SLOW_LIMIT_BYTES;
    int k = param->kParam, s = param->sParam;
    param->lineBuf0[0] = 0;
    param->lineBuf1[0] = 0;
    int32_t length = param->subbandWidth;
    for (; length > 1; --length) {
        if (param->lineBuf1[0]) {
            uint32_t bitCode = RD_SYM();
            param->lineBuf1[1] = -(int32_t)(bitCode & 1) ^ (int32_t)(bitCode >> 1);
            k = predictK(k, bitCode, 15);
        } else {
            int nSyms = 0;
            if (rd_bit(buf, bp)) {
                nSyms = 1;
                while (rd_bit(buf, bp)) {
                    nSyms += JS[s];
                    if (nSyms > length) {
                        nSyms = length;
                        break;
                    }
                    if (s < 31) ++s;
                    if (nSyms == length) break;
                }
                if (nSyms < length) {
                    if (J[s]) nSyms += rd_bits(buf, bp, J[s]);
                    if (s > 0) --s;
                    if (nSyms > length) return -1;
                }
            }
            length -= nSyms;
            while (nSyms-- > 0) {
                param->lineBuf2[0] = 0;
                param->lineBuf1[1] = 0;
                ++param->lineBuf1;
                ++param->lineBuf2;
            }
            if (length <= 0) break;
            uint32_t bitCode = RD_SYM();
            param->lineBuf1[1] = -(int32_t)((bitCode + 1) & 1) ^ (int32_t)((bitCode + 1) >> 1);
            k = predictK(k, bitCode, 15);
        }
        param->lineBuf2[0] = k;
        ++param->lineBuf2;
        ++param->lineBuf1;
    }
    if (length == 1) {
        uint32_t bitCode = RD_SYM();
        param->lineBuf1[1] = -(int32_t)(bitCode & 1) ^ (int32_t)(bitCode >> 1);
        k = predictK(k, bitCode, 15);
        param->lineBuf2[0] = k;
        ++param->lineBuf1;
    }
    param->lineBuf1[1] = 0;
    br.bitpos = bp;
    param->kParam = k;
    param->sParam = s;
    return 0;
}

/* decodes one subband line into bandBuf (no dequantisation) */
static int decodeLine(BandParam *param, int32_t *bandBuf)
{
    if (!param || !bandBuf) return -1;
    if (param->curLine >= param->subbandHeight) return -1;
    if (br_ensure(&param->br)) return -1;

    int32_t lineLength = param->subbandWidth + 2;
    int r;
    if (param->curLine == 0) {
        param->sParam = 0;
        param->kParam = 0;
        if (param->supportsPartial) {
            if (param->roundedBitsMask <= 0) {
                param->lineBuf0 = param->paramData;
                param->lineBuf1 = param->lineBuf0 + lineLength;
                int32_t *lineBuf = param->lineBuf1 + 1;
                r = decodeTopLineL1(param);
                if (r) return -1;
                memcpy(bandBuf, lineBuf, param->subbandWidth * sizeof(int32_t));
            } else {
                param->roundedBits = 1;
                if (param->roundedBitsMask & ~1) {
                    while (param->roundedBitsMask >> param->roundedBits) ++param->roundedBits;
                }
                param->lineBuf0 = param->paramData;
                param->lineBuf1 = param->lineBuf0 + lineLength;
                int32_t *lineBuf = param->lineBuf1 + 1;
                r = decodeTopLineRounded(param);
                if (r) return -1;
                memcpy(bandBuf, lineBuf, param->subbandWidth * sizeof(int32_t));
            }
        } else {
            param->lineBuf2 = param->nonProgrData;
            param->lineBuf0 = param->paramData;
            param->lineBuf1 = param->lineBuf0 + lineLength;
            int32_t *lineBuf = param->lineBuf1 + 1;
            r = decodeTopLineNoRefPrevLine(param);
            if (r) return -1;
            memcpy(bandBuf, lineBuf, param->subbandWidth * sizeof(int32_t));
        }
    } else {
        if (param->curLine & 1) {
            param->lineBuf1 = param->paramData;
            param->lineBuf0 = param->lineBuf1 + lineLength;
        } else {
            param->lineBuf0 = param->paramData;
            param->lineBuf1 = param->lineBuf0 + lineLength;
        }
        int32_t *lineBuf = param->lineBuf1 + 1;
        if (!param->supportsPartial) {
            param->lineBuf2 = param->nonProgrData;
            r = decodeLineNoRefPrevLine(param);
            if (r) return -1;
            unzigzag(bandBuf, lineBuf, param->subbandWidth);
        } else {
            if (param->roundedBitsMask <= 0) r = decodeLineL1(param);
            else r = decodeLineRounded(param);
            if (r) return -1;
            memcpy(bandBuf, lineBuf, param->subbandWidth * sizeof(int32_t));
        }
    }
    ++param->curLine;
    return br_check(&param->br);
}

static int updateQparam(Subband *subband)
{
    BandParam *p = subband->bandParam;
    const uint8_t *buf = p->br.buf;
    uint64_t bp = p->br.bitpos;
    size_t lim = p->br.filled + SLOW_LIMIT_BYTES;
    uint32_t bitCode;
  /* crxBitstreamGetZeros + (>= 23 ? 8 bits : kParam bits) */
    {
        uint32_t z = 0;
        for (;;) {
            if ((bp >> 3) >= lim) return -1;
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
        if (z >= 23) bitCode = rd_bits(buf, bp, 8);
        else if (subband->kParam) bitCode = rd_bits(buf, bp, subband->kParam) | (z << subband->kParam);
        else bitCode = z;
    }
    p->br.bitpos = bp;
    subband->qParam += -(int32_t)(bitCode & 1) ^ (int32_t)(bitCode >> 1);
    subband->kParam = predictK(subband->kParam, bitCode, 0);
    if (subband->kParam > 7) return -1;
    return 0;
}

static CRX_INLINE int getSubbandRow(const SubbandDesc *band, int row)
{
    return row < band->rowStartAddOn
               ? 0
               : (row < band->height - band->rowEndAddOn ? row - band->rowEndAddOn
                                                         : band->height - band->rowEndAddOn - band->rowStartAddOn - 1);
}

/* decode one line and dequantise it into bandBuf (LibRaw crxDecodeLineWithIQuantization) */
static int decodeLineIQ(Subband *band, const QStep *qStep, int32_t *bandBuf)
{
    const SubbandDesc *d = band->d;
    if (!d->dataSize) {
        memset(bandBuf, 0, d->width * sizeof(int32_t));
        return 0;
    }
    if (d->supportsPartial && !qStep && updateQparam(band)) return -1;
    if (decodeLine(band->bandParam, bandBuf)) return -1;
    if (d->width <= 0) return 0;

    if (qStep) {
        const uint32_t *qStepTblPtr = &qStep->qStepTbl[qStep->width * getSubbandRow(d, band->bandParam->curLine - 1)];
        const int32_t qStepBase = d->qStepBase;
        const uint32_t qStepMult = d->qStepMult;
        for (int i = 0; i < d->colStartAddOn; ++i) {
            int32_t quantVal = qStepBase + ((qStepTblPtr[0] * qStepMult) >> 3);
            bandBuf[i] *= _constrain(quantVal, 1, 0x168000);
        }
        const int sh = d->levelShift;
        const int e = d->width - d->colEndAddOn;
        for (int i = d->colStartAddOn; i < e; ++i) {
            int32_t quantVal = qStepBase + ((qStepTblPtr[(i - d->colStartAddOn) >> sh] * qStepMult) >> 3);
            bandBuf[i] *= _constrain(quantVal, 1, 0x168000);
        }
        int lastIdx = (d->width - d->colEndAddOn - d->colStartAddOn - 1) >> sh;
        for (int i = e; i < d->width; ++i) {
            int32_t quantVal = qStepBase + ((qStepTblPtr[lastIdx] * qStepMult) >> 3);
            bandBuf[i] *= _constrain(quantVal, 1, 0x168000);
        }
    } else {
        int32_t qScale = q_step_tbl[band->qParam % 6] >> (6 - band->qParam / 6);
        if (band->qParam / 6 >= 6) qScale = q_step_tbl[band->qParam % 6] * (1 << (band->qParam / 6 + 26));
        if (qScale != 1)
            for (int32_t i = 0; i < d->width; ++i) bandBuf[i] *= qScale;
    }
    return 0;
}

/* line source used by the wavelet: prefetched line if any, else decode now */
static CRX_INLINE int bandLine(Subband *band, const QStep *qStep)
{
    if (band->pre_used < band->pre_count) {
        memcpy(band->bandBuf, band->pre + (size_t)band->pre_used * band->d->width, band->d->width * sizeof(int32_t));
        ++band->pre_used;
        return 0;
    }
    return decodeLineIQ(band, qStep, band->bandBuf);
}

// clang-format off
/* ------------------------------------------------------------------ inverse 5/3 wavelet (verbatim from LibRaw) */
static void horizontal53(int32_t *lineBufLA, int32_t *lineBufLB, Wavelet *wavelet, uint32_t tileFlag)
{
  int32_t *band0Buf = wavelet->subband0Buf;
  int32_t *band1Buf = wavelet->subband1Buf;
  int32_t *band2Buf = wavelet->subband2Buf;
  int32_t *band3Buf = wavelet->subband3Buf;

  if (wavelet->width <= 1)
  {
    lineBufLA[0] = band0Buf[0];
    lineBufLB[0] = band2Buf[0];
  }
  else
  {
    if (tileFlag & E_HAS_TILES_ON_THE_LEFT)
    {
      lineBufLA[0] = band0Buf[0] - ((band1Buf[0] + band1Buf[1] + 2) >> 2);
      lineBufLB[0] = band2Buf[0] - ((band3Buf[0] + band3Buf[1] + 2) >> 2);
      ++band1Buf;
      ++band3Buf;
    }
    else
    {
      lineBufLA[0] = band0Buf[0] - ((band1Buf[0] + 1) >> 1);
      lineBufLB[0] = band2Buf[0] - ((band3Buf[0] + 1) >> 1);
    }
    ++band0Buf;
    ++band2Buf;

    for (int i = 0; i < wavelet->width - 3; i += 2)
    {
      int32_t delta = band0Buf[0] - ((band1Buf[0] + band1Buf[1] + 2) >> 2);
      lineBufLA[1] = band1Buf[0] + ((delta + lineBufLA[0]) >> 1);
      lineBufLA[2] = delta;

      delta = band2Buf[0] - ((band3Buf[0] + band3Buf[1] + 2) >> 2);
      lineBufLB[1] = band3Buf[0] + ((delta + lineBufLB[0]) >> 1);
      lineBufLB[2] = delta;

      ++band0Buf;
      ++band1Buf;
      ++band2Buf;
      ++band3Buf;
      lineBufLA += 2;
      lineBufLB += 2;
    }
    if (tileFlag & E_HAS_TILES_ON_THE_RIGHT)
    {
      int32_t deltaA = band0Buf[0] - ((band1Buf[0] + band1Buf[1] + 2) >> 2);
      lineBufLA[1] = band1Buf[0] + ((deltaA + lineBufLA[0]) >> 1);
      int32_t deltaB = band2Buf[0] - ((band3Buf[0] + band3Buf[1] + 2) >> 2);
      lineBufLB[1] = band3Buf[0] + ((deltaB + lineBufLB[0]) >> 1);
      if (wavelet->width & 1)
      {
        lineBufLA[2] = deltaA;
        lineBufLB[2] = deltaB;
      }
    }
    else if (wavelet->width & 1)
    {
      lineBufLA[1] = band1Buf[0] + ((lineBufLA[0] + band0Buf[0] - ((band1Buf[0] + 1) >> 1)) >> 1);
      lineBufLA[2] = band0Buf[0] - ((band1Buf[0] + 1) >> 1);
      lineBufLB[1] = band3Buf[0] + ((lineBufLB[0] + band2Buf[0] - ((band3Buf[0] + 1) >> 1)) >> 1);
      lineBufLB[2] = band2Buf[0] - ((band3Buf[0] + 1) >> 1);
    }
    else
    {
      lineBufLA[1] = lineBufLA[0] + band1Buf[0];
      lineBufLB[1] = lineBufLB[0] + band3Buf[0];
    }
  }
}

static int32_t *idwtGetLine(PlaneComp *comp, int32_t level)
{
  Wavelet &w = comp->wvlt[level];
  int32_t *result = w.lineBuf[(w.fltTapH - w.curH + 5) % 5 + 3];
  w.curH--;
  return result;
}

static int idwtDecode(PlaneComp *comp, int32_t level, const QStep *qStep)
{
  if (comp->wvlt[level].curH) return 0;

  Subband *sband = comp->subBands.data() + 3 * level;
  const QStep *qStepLevel = qStep ? qStep + level : 0;

  if (comp->wvlt[level].height - 3 <= comp->wvlt[level].curLine && !(comp->tileFlag & E_HAS_TILES_ON_THE_BOTTOM))
  {
    if (comp->wvlt[level].height & 1)
    {
      if (level)
      {
        if (idwtDecode(comp, level - 1, qStep)) return -1;
      }
      else if (bandLine(sband, qStepLevel))
        return -1;
      if (bandLine(sband + 1, qStepLevel)) return -1;
    }
  }
  else
  {
    if (level)
    {
      if (idwtDecode(comp, level - 1, qStep)) return -1;
    }
    else if (bandLine(sband, qStepLevel))
      return -1;
    if (bandLine(sband + 1, qStepLevel) || bandLine(sband + 2, qStepLevel) || bandLine(sband + 3, qStepLevel))
      return -1;
  }
  return 0;
}

static int idwtTransform(PlaneComp *comp, uint32_t level)
{
  Wavelet *wavelet = comp->wvlt.data() + level;
  if (wavelet->curH) return 0;

  if (wavelet->curLine >= wavelet->height - 3)
  {
    if (!(comp->tileFlag & E_HAS_TILES_ON_THE_BOTTOM))
    {
      if (wavelet->height & 1)
      {
        if (level)
        {
          if (!wavelet[-1].curH)
            if (idwtTransform(comp, level - 1)) return -1;
          wavelet->subband0Buf = idwtGetLine(comp, level - 1);
        }
        int32_t *band0Buf = wavelet->subband0Buf;
        int32_t *band1Buf = wavelet->subband1Buf;
        int32_t *lineBufH0 = wavelet->lineBuf[wavelet->fltTapH + 3];
        int32_t *lineBufH1 = wavelet->lineBuf[(wavelet->fltTapH + 1) % 5 + 3];
        int32_t *lineBufH2 = wavelet->lineBuf[(wavelet->fltTapH + 2) % 5 + 3];

        int32_t *lineBufL0 = wavelet->lineBuf[0];
        int32_t *lineBufL1 = wavelet->lineBuf[1];
        wavelet->lineBuf[1] = wavelet->lineBuf[2];
        wavelet->lineBuf[2] = lineBufL1;

        if (wavelet->width <= 1)
        {
          lineBufL0[0] = band0Buf[0];
        }
        else
        {
          if (comp->tileFlag & E_HAS_TILES_ON_THE_LEFT)
          {
            lineBufL0[0] = band0Buf[0] - ((band1Buf[0] + band1Buf[1] + 2) >> 2);
            ++band1Buf;
          }
          else
          {
            lineBufL0[0] = band0Buf[0] - ((band1Buf[0] + 1) >> 1);
          }
          ++band0Buf;
          for (int i = 0; i < wavelet->width - 3; i += 2)
          {
            int32_t delta = band0Buf[0] - ((band1Buf[0] + band1Buf[1] + 2) >> 2);
            lineBufL0[1] = band1Buf[0] + ((lineBufL0[0] + delta) >> 1);
            lineBufL0[2] = delta;
            ++band0Buf;
            ++band1Buf;
            lineBufL0 += 2;
          }
          if (comp->tileFlag & E_HAS_TILES_ON_THE_RIGHT)
          {
            int32_t delta = band0Buf[0] - ((band1Buf[0] + band1Buf[1] + 2) >> 2);
            lineBufL0[1] = band1Buf[0] + ((lineBufL0[0] + delta) >> 1);
            if (wavelet->width & 1) lineBufL0[2] = delta;
          }
          else if (wavelet->width & 1)
          {
            int32_t delta = band0Buf[0] - ((band1Buf[0] + 1) >> 1);
            lineBufL0[1] = band1Buf[0] + ((lineBufL0[0] + delta) >> 1);
            lineBufL0[2] = delta;
          }
          else
            lineBufL0[1] = band1Buf[0] + lineBufL0[0];
        }

        lineBufL0 = wavelet->lineBuf[0];
        lineBufL1 = wavelet->lineBuf[1];
        for (int32_t i = 0; i < wavelet->width; i++)
        {
          int32_t delta = lineBufL0[i] - ((lineBufL1[i] + 1) >> 1);
          lineBufH1[i] = lineBufL1[i] + ((delta + lineBufH0[i]) >> 1);
          lineBufH2[i] = delta;
        }
        wavelet->curH += 3;
        wavelet->curLine += 3;
        wavelet->fltTapH = (wavelet->fltTapH + 3) % 5;
      }
      else
      {
        int32_t *lineBufL2 = wavelet->lineBuf[2];
        int32_t *lineBufH0 = wavelet->lineBuf[wavelet->fltTapH + 3];
        int32_t *lineBufH1 = wavelet->lineBuf[(wavelet->fltTapH + 1) % 5 + 3];
        wavelet->lineBuf[1] = lineBufL2;
        wavelet->lineBuf[2] = wavelet->lineBuf[1];

        for (int32_t i = 0; i < wavelet->width; i++) lineBufH1[i] = lineBufH0[i] + lineBufL2[i];

        wavelet->curH += 2;
        wavelet->curLine += 2;
        wavelet->fltTapH = (wavelet->fltTapH + 2) % 5;
      }
    }
  }
  else
  {
    if (level)
    {
      if (!wavelet[-1].curH && idwtTransform(comp, level - 1)) return -1;
      wavelet->subband0Buf = idwtGetLine(comp, level - 1);
    }

    int32_t *band0Buf = wavelet->subband0Buf;
    int32_t *band1Buf = wavelet->subband1Buf;
    int32_t *band2Buf = wavelet->subband2Buf;
    int32_t *band3Buf = wavelet->subband3Buf;

    int32_t *lineBufL0 = wavelet->lineBuf[0];
    int32_t *lineBufL1 = wavelet->lineBuf[1];
    int32_t *lineBufL2 = wavelet->lineBuf[2];
    int32_t *lineBufH0 = wavelet->lineBuf[wavelet->fltTapH + 3];
    int32_t *lineBufH1 = wavelet->lineBuf[(wavelet->fltTapH + 1) % 5 + 3];
    int32_t *lineBufH2 = wavelet->lineBuf[(wavelet->fltTapH + 2) % 5 + 3];

    wavelet->lineBuf[1] = wavelet->lineBuf[2];
    wavelet->lineBuf[2] = lineBufL1;

    if (wavelet->width <= 1)
    {
      lineBufL0[0] = band0Buf[0];
      lineBufL1[0] = band2Buf[0];
    }
    else
    {
      if (comp->tileFlag & E_HAS_TILES_ON_THE_LEFT)
      {
        lineBufL0[0] = band0Buf[0] - ((band1Buf[0] + band1Buf[1] + 2) >> 2);
        lineBufL1[0] = band2Buf[0] - ((band3Buf[0] + band3Buf[1] + 2) >> 2);
        ++band1Buf;
        ++band3Buf;
      }
      else
      {
        lineBufL0[0] = band0Buf[0] - ((band1Buf[0] + 1) >> 1);
        lineBufL1[0] = band2Buf[0] - ((band3Buf[0] + 1) >> 1);
      }
      ++band0Buf;
      ++band2Buf;
      for (int i = 0; i < wavelet->width - 3; i += 2)
      {
        int32_t delta = band0Buf[0] - ((band1Buf[0] + band1Buf[1] + 2) >> 2);
        lineBufL0[1] = band1Buf[0] + ((delta + lineBufL0[0]) >> 1);
        lineBufL0[2] = delta;

        delta = band2Buf[0] - ((band3Buf[0] + band3Buf[1] + 2) >> 2);
        lineBufL1[1] = band3Buf[0] + ((delta + lineBufL1[0]) >> 1);
        lineBufL1[2] = delta;

        ++band0Buf;
        ++band1Buf;
        ++band2Buf;
        ++band3Buf;
        lineBufL0 += 2;
        lineBufL1 += 2;
      }
      if (comp->tileFlag & E_HAS_TILES_ON_THE_RIGHT)
      {
        int32_t deltaA = band0Buf[0] - ((band1Buf[0] + band1Buf[1] + 2) >> 2);
        lineBufL0[1] = band1Buf[0] + ((deltaA + lineBufL0[0]) >> 1);
        int32_t deltaB = band2Buf[0] - ((band3Buf[0] + band3Buf[1] + 2) >> 2);
        lineBufL1[1] = band3Buf[0] + ((deltaB + lineBufL1[0]) >> 1);
        if (wavelet->width & 1)
        {
          lineBufL0[2] = deltaA;
          lineBufL1[2] = deltaB;
        }
      }
      else if (wavelet->width & 1)
      {
        int32_t delta = band0Buf[0] - ((band1Buf[0] + 1) >> 1);
        lineBufL0[1] = band1Buf[0] + ((delta + lineBufL0[0]) >> 1);
        lineBufL0[2] = delta;
        delta = band2Buf[0] - ((band3Buf[0] + 1) >> 1);
        lineBufL1[1] = band3Buf[0] + ((delta + lineBufL1[0]) >> 1);
        lineBufL1[2] = delta;
      }
      else
      {
        lineBufL0[1] = lineBufL0[0] + band1Buf[0];
        lineBufL1[1] = lineBufL1[0] + band3Buf[0];
      }
    }

    lineBufL0 = wavelet->lineBuf[0];
    lineBufL1 = wavelet->lineBuf[1];
    lineBufL2 = wavelet->lineBuf[2];
    for (int32_t i = 0; i < wavelet->width; i++)
    {
      int32_t delta = lineBufL0[i] - ((lineBufL2[i] + lineBufL1[i] + 2) >> 2);
      lineBufH1[i] = lineBufL1[i] + ((delta + lineBufH0[i]) >> 1);
      lineBufH2[i] = delta;
    }
    if (wavelet->curLine >= wavelet->height - 3 && wavelet->height & 1)
    {
      wavelet->curH += 3;
      wavelet->curLine += 3;
      wavelet->fltTapH = (wavelet->fltTapH + 3) % 5;
    }
    else
    {
      wavelet->curH += 2;
      wavelet->curLine += 2;
      wavelet->fltTapH = (wavelet->fltTapH + 2) % 5;
    }
  }
  return 0;
}

static int idwtInitialize(PlaneComp *comp, int32_t level, const QStep *qStep)
{
  if (level == 0) return 0;

  for (int curLevel = 0, curBand = 0; curLevel < level; curLevel++, curBand += 3)
  {
    const QStep *qStepLevel = qStep ? qStep + curLevel : 0;
    Wavelet *wavelet = comp->wvlt.data() + curLevel;
    Subband *bands = comp->subBands.data();
    if (curLevel)
      wavelet[0].subband0Buf = idwtGetLine(comp, curLevel - 1);
    else if (bandLine(bands + curBand, qStepLevel))
      return -1;

    int32_t *lineBufH0 = wavelet->lineBuf[wavelet->fltTapH + 3];
    if (wavelet->height > 1)
    {
      if (bandLine(bands + curBand + 1, qStepLevel) || bandLine(bands + curBand + 2, qStepLevel) ||
          bandLine(bands + curBand + 3, qStepLevel))
        return -1;

      int32_t *lineBufL0 = wavelet->lineBuf[0];
      int32_t *lineBufL1 = wavelet->lineBuf[1];
      int32_t *lineBufL2 = wavelet->lineBuf[2];

      if (comp->tileFlag & E_HAS_TILES_ON_THE_TOP)
      {
        horizontal53(lineBufL0, wavelet->lineBuf[1], wavelet, comp->tileFlag);
        if (bandLine(bands + curBand + 3, qStepLevel) || bandLine(bands + curBand + 2, qStepLevel)) return -1;

        int32_t *band2Buf = wavelet->subband2Buf;
        int32_t *band3Buf = wavelet->subband3Buf;

        if (wavelet->width <= 1)
          lineBufL2[0] = band2Buf[0];
        else
        {
          if (comp->tileFlag & E_HAS_TILES_ON_THE_LEFT)
          {
            lineBufL2[0] = band2Buf[0] - ((band3Buf[0] + band3Buf[1] + 2) >> 2);
            ++band3Buf;
          }
          else
            lineBufL2[0] = band2Buf[0] - ((band3Buf[0] + 1) >> 1);
          ++band2Buf;
          for (int i = 0; i < wavelet->width - 3; i += 2)
          {
            int32_t delta = band2Buf[0] - ((band3Buf[0] + band3Buf[1] + 2) >> 2);
            lineBufL2[1] = band3Buf[0] + ((lineBufL2[0] + delta) >> 1);
            lineBufL2[2] = delta;
            ++band2Buf;
            ++band3Buf;
            lineBufL2 += 2;
          }
          if (comp->tileFlag & E_HAS_TILES_ON_THE_RIGHT)
          {
            int32_t delta = band2Buf[0] - ((band3Buf[0] + band3Buf[1] + 2) >> 2);
            lineBufL2[1] = band3Buf[0] + ((lineBufL2[0] + delta) >> 1);
            if (wavelet->width & 1) lineBufL2[2] = delta;
          }
          else if (wavelet->width & 1)
          {
            int32_t delta = band2Buf[0] - ((band3Buf[0] + 1) >> 1);
            lineBufL2[1] = band3Buf[0] + ((lineBufL2[0] + delta) >> 1);
            lineBufL2[2] = delta;
          }
          else
          {
            lineBufL2[1] = band3Buf[0] + lineBufL2[0];
          }
        }
        for (int32_t i = 0; i < wavelet->width; i++)
          lineBufH0[i] = lineBufL0[i] - ((lineBufL1[i] + lineBufL2[i] + 2) >> 2);
      }
      else
      {
        horizontal53(lineBufL0, wavelet->lineBuf[2], wavelet, comp->tileFlag);
        for (int i = 0; i < wavelet->width; i++) lineBufH0[i] = lineBufL0[i] - ((lineBufL2[i] + 1) >> 1);
      }

      if (idwtDecode(comp, curLevel, qStep) || idwtTransform(comp, curLevel)) return -1;
    }
    else
    {
      if (bandLine(bands + curBand + 1, qStepLevel)) return -1;

      int32_t *band0Buf = wavelet->subband0Buf;
      int32_t *band1Buf = wavelet->subband1Buf;

      if (wavelet->width <= 1)
        lineBufH0[0] = band0Buf[0];
      else
      {
        if (comp->tileFlag & E_HAS_TILES_ON_THE_LEFT)
        {
          lineBufH0[0] = band0Buf[0] - ((band1Buf[0] + band1Buf[1] + 2) >> 2);
          ++band1Buf;
        }
        else
          lineBufH0[0] = band0Buf[0] - ((band1Buf[0] + 1) >> 1);
        ++band0Buf;
        for (int i = 0; i < wavelet->width - 3; i += 2)
        {
          int32_t delta = band0Buf[0] - ((band1Buf[0] + band1Buf[1] + 2) >> 2);
          lineBufH0[1] = band1Buf[0] + ((lineBufH0[0] + delta) >> 1);
          lineBufH0[2] = delta;
          ++band0Buf;
          ++band1Buf;
          lineBufH0 += 2;
        }
        if (comp->tileFlag & E_HAS_TILES_ON_THE_RIGHT)
        {
          int32_t delta = band0Buf[0] - ((band1Buf[0] + band1Buf[1] + 2) >> 2);
          lineBufH0[1] = band1Buf[0] + ((lineBufH0[0] + delta) >> 1);
          lineBufH0[2] = delta;
        }
        else if (wavelet->width & 1)
        {
          int32_t delta = band0Buf[0] - ((band1Buf[0] + 1) >> 1);
          lineBufH0[1] = band1Buf[0] + ((lineBufH0[0] + delta) >> 1);
          lineBufH0[2] = delta;
        }
        else
        {
          lineBufH0[1] = band1Buf[0] + lineBufH0[0];
        }
      }
      ++wavelet->curLine;
      ++wavelet->curH;
      wavelet->fltTapH = (wavelet->fltTapH + 1) % 5;
    }
  }
  return 0;
}
// clang-format on

/* ------------------------------------------------------------------ QP data (LibRaw crxDecodeGolomb*, crxMakeQStep) */
static CRX_INLINE int32_t crxPrediction(int32_t left, int32_t top, int32_t deltaH, int32_t deltaV)
{
    /* selects among {left + deltaH, left + deltaH, left, top} without the stack array (whose store and
   * reload sat on the loop-carried chain through lineBuf1[0]) */
    int32_t t = ((left < top) ^ (deltaH < 0)) ? top : left;
    return ((deltaV < 0) ^ (deltaH < 0)) ? t : left + deltaH;
}

static uint32_t readQP(const uint8_t *buf, uint64_t &bp, size_t lim, int32_t kParam, int *err)
{
    uint32_t z = 0;
    for (;;) {
        if ((bp >> 3) >= lim) {
            *err = 1;
            return 0;
        }
        uint64_t w = br_peek(buf, bp);
        if (w) {
            int c = clz64(w);
            /* the peek holds at least 57 valid bits: when the unary part and the suffix both fit, take the
       * suffix from the same word instead of peeking again */
            if (z == 0 && c < 23 && c + 1 + kParam <= 57) {
                bp += (uint64_t)(c + 1 + kParam);
                if (!kParam) return (uint32_t)c;
                return (uint32_t)((w << (c + 1)) >> (64 - kParam)) | ((uint32_t)c << kParam);
            }
            z += c;
            bp += c + 1;
            break;
        }
        int valid = 64 - (int)(bp & 7);
        z += valid;
        bp += valid;
    }
    if (z >= 23) return rd_bits(buf, bp, 8);
    if (kParam) return rd_bits(buf, bp, kParam) | (z << kParam);
    return z;
}

static void golombTop(const uint8_t *buf, uint64_t &bp, size_t lim, int32_t width, int32_t *lineBuf, int32_t *kParam,
                      int *err)
{
    lineBuf[0] = 0;
    while (width-- > 0) {
        lineBuf[1] = lineBuf[0];
        uint32_t qp = readQP(buf, bp, lim, *kParam, err);
        lineBuf[1] += -(int32_t)(qp & 1) ^ (int32_t)(qp >> 1);
        *kParam = predictK(*kParam, qp, 7);
        ++lineBuf;
    }
    lineBuf[1] = lineBuf[0] + 1;
}

static void golombNormal(const uint8_t *buf, uint64_t &bp, size_t lim, int32_t width, int32_t *lineBuf0,
                         int32_t *lineBuf1, int32_t *kParam, int *err)
{
    lineBuf1[0] = lineBuf0[1];
    int32_t deltaH = lineBuf0[1] - lineBuf0[0];
    while (width-- > 0) {
        lineBuf1[1] = crxPrediction(lineBuf1[0], lineBuf0[1], deltaH, lineBuf0[0] - lineBuf1[0]);
        uint32_t qp = readQP(buf, bp, lim, *kParam, err);
        lineBuf1[1] += -(int32_t)(qp & 1) ^ (int32_t)(qp >> 1);
        if (width) {
            deltaH = lineBuf0[2] - lineBuf0[1];
            *kParam = predictK(*kParam, (qp + 2 * _abs(deltaH)) >> 1, 7);
            ++lineBuf0;
        } else *kParam = predictK(*kParam, qp, 7);
        ++lineBuf1;
    }
    lineBuf1[1] = lineBuf1[0] + 1;
}

#define MAXV(a, b) ((a) > (b) ? (a) : (b))

/* quantiser step for a quantisation value (LibRaw crxMakeQStep) */
static CRX_INLINE uint32_t qStepOf(int32_t quantVal)
{
    if (quantVal / 6 >= 6) return (uint32_t)q_step_tbl[quantVal % 6] << ((quantVal / 6 - 6) & 0x1f);
    return q_step_tbl[MAXV(0, quantVal % 6)] >> (6 - quantVal / 6);
}

/* qStepOf over a small range of values as a table: the two divisions per entry dominate the
 * table build otherwise (about a third of crxfast_open on a level-3 file) */
struct QStepLut {
    static const int32_t LO = -64, HI = 1024;
    uint32_t v[HI - LO];
    QStepLut()
    {
        for (int32_t q = LO; q < HI; ++q) v[q - LO] = qStepOf(q);
    }
    CRX_INLINE uint32_t operator()(int32_t q) const
    { return (uint32_t)(q - LO) < (uint32_t)(HI - LO) ? v[q - LO] : qStepOf(q); }
};

static int makeQStep(int levels, TileDesc *tile, const int32_t *qpTable)
{
    if (levels > 3 || levels < 1) return -1;
    const QStepLut lut;
    int qpWidth = (tile->width >> 3) + ((tile->width & 7) != 0);
    int qpHeight = (tile->height >> 1) + (tile->height & 1);
    int qpHeight4 = (tile->height >> 2) + ((tile->height & 3) != 0);
    int qpHeight8 = (tile->height >> 3) + ((tile->height & 7) != 0);
    uint32_t totalHeight = qpHeight;
    if (levels > 1) totalHeight += qpHeight4;
    if (levels > 2) totalHeight += qpHeight8;

    tile->qStepData.assign((size_t)totalHeight * qpWidth, 0);
    tile->qStep.assign(levels, QStep());
    uint32_t *qStepTbl = tile->qStepData.data();
    QStep *qStep = tile->qStep.data();
    switch (levels) {
    case 3:
        qStep->qStepTbl = qStepTbl;
        qStep->width = qpWidth;
        qStep->height = qpHeight8;
        for (int qpRow = 0; qpRow < qpHeight8; ++qpRow) {
            int row0Idx = qpWidth * _min(4 * qpRow, qpHeight - 1);
            int row1Idx = qpWidth * _min(4 * qpRow + 1, qpHeight - 1);
            int row2Idx = qpWidth * _min(4 * qpRow + 2, qpHeight - 1);
            int row3Idx = qpWidth * _min(4 * qpRow + 3, qpHeight - 1);
            for (int qpCol = 0; qpCol < qpWidth; ++qpCol, ++qStepTbl) {
                int32_t quantVal = qpTable[row0Idx++] + qpTable[row1Idx++] + qpTable[row2Idx++] + qpTable[row3Idx++];
                quantVal = ((quantVal < 0) * 3 + quantVal) >> 2;
                *qStepTbl = lut(quantVal);
            }
        }
        ++qStep;
        /* fall through */
    case 2:
        qStep->qStepTbl = qStepTbl;
        qStep->width = qpWidth;
        qStep->height = qpHeight4;
        for (int qpRow = 0; qpRow < qpHeight4; ++qpRow) {
            int row0Idx = qpWidth * _min(2 * qpRow, qpHeight - 1);
            int row1Idx = qpWidth * _min(2 * qpRow + 1, qpHeight - 1);
            for (int qpCol = 0; qpCol < qpWidth; ++qpCol, ++qStepTbl) {
                int32_t quantVal = (qpTable[row0Idx++] + qpTable[row1Idx++]) / 2;
                *qStepTbl = lut(quantVal);
            }
        }
        ++qStep;
        /* fall through */
    case 1:
        qStep->qStepTbl = qStepTbl;
        qStep->width = qpWidth;
        qStep->height = qpHeight;
        for (int qpRow = 0; qpRow < qpHeight; ++qpRow)
            for (int qpCol = 0; qpCol < qpWidth; ++qpCol, ++qStepTbl, ++qpTable) *qStepTbl = lut(*qpTable);
        break;
    }
    return 0;
}

/* ------------------------------------------------------------------ image description (header parsing) */
struct ImageDesc {
    int version;
    uint8_t nPlanes;
    uint16_t planeWidth, planeHeight;
    uint8_t subbandCount, levels, nBits, encType;
    uint8_t medianBits;
    uint8_t cfaLayout;
    uint8_t tileCols, tileRows;
    int64_t mdatOffset; /* start of the coded data (after the mdat header) */
    int hdrTileWidth, hdrTileHeight;
    std::vector<TileDesc> tiles;
};

static void setupSubbandIdx(int version, SubbandDesc *band, int level, short colStartIdx, short bandWidthExCoef,
                            short rowStartIdx, short bandHeightExCoef)
{
    if (version == 0x200) {
        band->rowStartAddOn = rowStartIdx;
        band->rowEndAddOn = bandHeightExCoef;
        band->colStartAddOn = colStartIdx;
        band->colEndAddOn = bandWidthExCoef;
        band->levelShift = 3 - level;
    } else {
        band->rowStartAddOn = band->rowEndAddOn = band->colStartAddOn = band->colEndAddOn = 0;
        band->levelShift = 0;
    }
}

static int processSubbands(ImageDesc *img, TileDesc *tile, CompDesc *comp)
{
    SubbandDesc *band = comp->bands.data() + img->subbandCount - 1;
    uint32_t bandHeight = tile->height;
    uint32_t bandWidth = tile->width;
    int32_t bandWidthExCoef = 0;
    int32_t bandHeightExCoef = 0;
    if (img->levels) {
        const int32_t *rowExCoef = exCoefNumTbl + 0x30 * (img->levels - 1) + 6 * (tile->width & 7);
        const int32_t *colExCoef = exCoefNumTbl + 0x30 * (img->levels - 1) + 6 * (tile->height & 7);
        for (int level = 0; level < img->levels; ++level) {
            int32_t widthOddPixel = bandWidth & 1;
            int32_t heightOddPixel = bandHeight & 1;
            bandWidth = (widthOddPixel + bandWidth) >> 1;
            bandHeight = (heightOddPixel + bandHeight) >> 1;

            int32_t bandWidthExCoef0 = 0, bandWidthExCoef1 = 0, bandHeightExCoef0 = 0, bandHeightExCoef1 = 0;
            int32_t colStartIdx = 0, rowStartIdx = 0;
            if (tile->tileFlag & E_HAS_TILES_ON_THE_RIGHT) {
                bandWidthExCoef0 = rowExCoef[2 * level];
                bandWidthExCoef1 = rowExCoef[2 * level + 1];
            }
            if (tile->tileFlag & E_HAS_TILES_ON_THE_LEFT) {
                ++bandWidthExCoef0;
                colStartIdx = 1;
            }
            if (tile->tileFlag & E_HAS_TILES_ON_THE_BOTTOM) {
                bandHeightExCoef0 = colExCoef[2 * level];
                bandHeightExCoef1 = colExCoef[2 * level + 1];
            }
            if (tile->tileFlag & E_HAS_TILES_ON_THE_TOP) {
                ++bandHeightExCoef0;
                rowStartIdx = 1;
            }

            band[0].width = bandWidth + bandWidthExCoef0 - widthOddPixel;
            band[0].height = bandHeight + bandHeightExCoef0 - heightOddPixel;
            setupSubbandIdx(img->version, band, level + 1, colStartIdx, bandWidthExCoef0 - colStartIdx, rowStartIdx,
                            bandHeightExCoef0 - rowStartIdx);

            band[-1].width = bandWidth + bandWidthExCoef1;
            band[-1].height = bandHeight + bandHeightExCoef0 - heightOddPixel;
            setupSubbandIdx(img->version, band - 1, level + 1, 0, bandWidthExCoef1, rowStartIdx,
                            bandHeightExCoef0 - rowStartIdx);

            band[-2].width = bandWidth + bandWidthExCoef0 - widthOddPixel;
            band[-2].height = bandHeight + bandHeightExCoef1;
            setupSubbandIdx(img->version, band - 2, level + 1, colStartIdx, bandWidthExCoef0 - colStartIdx, 0,
                            bandHeightExCoef1);

            band -= 3;
        }
        bandWidthExCoef = bandHeightExCoef = 0;
        if (tile->tileFlag & E_HAS_TILES_ON_THE_RIGHT) bandWidthExCoef = rowExCoef[2 * img->levels - 1];
        if (tile->tileFlag & E_HAS_TILES_ON_THE_BOTTOM) bandHeightExCoef = colExCoef[2 * img->levels - 1];
    }
    band->width = bandWidthExCoef + bandWidth;
    band->height = bandHeightExCoef + bandHeight;
    if (img->levels) setupSubbandIdx(img->version, band, img->levels, 0, bandWidthExCoef, 0, bandHeightExCoef);
    return 0;
}

static int readSubbandHeaders(ImageDesc *img, CompDesc *comp, const uint8_t **subbandMdatPtr, int32_t *mdatSize)
{
    if (!img->subbandCount) return 0;
    int32_t subbandOffset = 0;
    SubbandDesc *band = comp->bands.data();
    for (int curSubband = 0; curSubband < img->subbandCount; curSubband++, band++) {
        if (*mdatSize < 4) return -1;
        int hdrSign = sgetn(2, *subbandMdatPtr);
        int hdrSize = sgetn(2, *subbandMdatPtr + 2);
        if (*mdatSize < hdrSize + 4) return -1;
        if ((hdrSign != 0xFF03 || hdrSize != 8) && (hdrSign != 0xFF13 || hdrSize != 16)) return -1;
        int32_t subbandSize = sgetn(4, *subbandMdatPtr + 4);
        if (curSubband != ((*subbandMdatPtr)[8] & 0xF0) >> 4) return -1;

        band->dataOffset = subbandOffset;
        if (hdrSign == 0xFF03) {
            uint32_t bitData = sgetn(4, *subbandMdatPtr + 8);
            band->dataSize = subbandSize - (bitData & 0x7FFFF);
            band->supportsPartial = (bitData & 0x8000000) != 0;
            band->qParam = (bitData >> 19) & 0xFF;
            band->qStepBase = 0;
            band->qStepMult = 0;
        } else {
            if (sgetn(2, *subbandMdatPtr + 8) & 0xFFF) return -1;
            if (sgetn(2, *subbandMdatPtr + 18)) return -1;
            band->supportsPartial = false;
            band->qParam = 0;
            band->dataSize = subbandSize - sgetn(2, *subbandMdatPtr + 16);
            band->qStepBase = sgetn(4, *subbandMdatPtr + 12);
            band->qStepMult = sgetn(2, *subbandMdatPtr + 10);
        }
        subbandOffset += subbandSize;
        *subbandMdatPtr += hdrSize + 4;
        *mdatSize -= hdrSize + 4;
    }
    return 0;
}

static int readImageHeaders(ImageDesc *img, const uint8_t *mdatPtr, int32_t mdatHdrSize, int tileWidth, int tileHeight,
                            crx_fd fd)
{
    int nTiles = img->tileRows * img->tileCols;
    if (!nTiles) return -1;
    img->tiles.assign(nTiles, TileDesc());

    for (int curTile = 0; curTile < nTiles; curTile++) {
        TileDesc *tile = &img->tiles[curTile];
        tile->tileFlag = 0;
        tile->tileNumber = curTile;
        tile->tileSize = 0;
        tile->comps.assign(img->nPlanes, CompDesc());
        if ((curTile + 1) % img->tileCols) {
            tile->width = tileWidth;
            if (img->tileCols > 1) {
                tile->tileFlag = E_HAS_TILES_ON_THE_RIGHT;
                if (curTile % img->tileCols) tile->tileFlag |= E_HAS_TILES_ON_THE_LEFT;
            }
        } else {
            tile->width = img->planeWidth - tileWidth * (img->tileCols - 1);
            if (img->tileCols > 1) tile->tileFlag = E_HAS_TILES_ON_THE_LEFT;
        }
        if (curTile < nTiles - img->tileCols) {
            tile->height = tileHeight;
            if (img->tileRows > 1) {
                tile->tileFlag |= E_HAS_TILES_ON_THE_BOTTOM;
                if (curTile >= img->tileCols) tile->tileFlag |= E_HAS_TILES_ON_THE_TOP;
            }
        } else {
            tile->height = img->planeHeight - tileHeight * (img->tileRows - 1);
            if (img->tileRows > 1) tile->tileFlag |= E_HAS_TILES_ON_THE_TOP;
        }
        for (int c = 0; c < img->nPlanes; c++) {
            CompDesc *comp = &tile->comps[c];
            comp->compNumber = c;
            comp->supportsPartial = true;
            comp->tileFlag = tile->tileFlag;
            comp->bands.assign(img->subbandCount, SubbandDesc());
            for (int b = 0; b < img->subbandCount; b++) {
                comp->bands[b].supportsPartial = false;
                comp->bands[b].qParam = 4;
                comp->bands[b].dataSize = 0;
            }
        }
    }

    uint32_t tileOffset = 0;
    int32_t dataSize = mdatHdrSize;
    const uint8_t *dataPtr = mdatPtr;

    for (int curTile = 0; curTile < nTiles; ++curTile) {
        TileDesc *tile = &img->tiles[curTile];
        if (dataSize < 4) return -1;
        int hdrSign = sgetn(2, dataPtr);
        int hdrSize = sgetn(2, dataPtr + 2);
        if ((hdrSign != 0xFF01 || hdrSize != 8) && (hdrSign != 0xFF11 || (hdrSize != 8 && hdrSize != 16))) return -1;
        if (dataSize < hdrSize + 4) return -1;
        int tailSign = sgetn(2, dataPtr + 10);
        if ((hdrSize == 8 && tailSign) || (hdrSize == 16 && tailSign != 0x4000)) return -1;
        if (sgetn(2, dataPtr + 8) != (unsigned)curTile) return -1;
        dataSize -= hdrSize + 4;

        tile->tileSize = sgetn(4, dataPtr + 4);
        tile->dataOffset = tileOffset;
        if (hdrSize == 16) {
            if (sgetn(2, dataPtr + 18) != 0) return -1;
            tile->hasQPData = true;
            tile->mdatQPDataSize = sgetn(4, dataPtr + 12);
            tile->mdatExtraSize = sgetn(2, dataPtr + 16);
        } else {
            tile->hasQPData = false;
            tile->mdatQPDataSize = 0;
            tile->mdatExtraSize = 0;
        }
        dataPtr += hdrSize + 4;
        tileOffset += tile->tileSize;

        uint32_t compOffset = 0;
        for (int compNum = 0; compNum < img->nPlanes; ++compNum) {
            CompDesc *comp = &tile->comps[compNum];
            if (dataSize < 0xC) return -1;
            hdrSign = sgetn(2, dataPtr);
            hdrSize = sgetn(2, dataPtr + 2);
            if ((hdrSign != 0xFF02 && hdrSign != 0xFF12) || hdrSize != 8) return -1;
            if (compNum != dataPtr[8] >> 4) return -1;
            if (sgetn(3, dataPtr + 9) != 0) return -1;

            comp->compSize = sgetn(4, dataPtr + 4);
            int32_t compHdrRoundedBits = (dataPtr[8] >> 1) & 3;
            comp->supportsPartial = (dataPtr[8] & 8) != 0;
            comp->dataOffset = compOffset;
            comp->tileFlag = tile->tileFlag;
            compOffset += comp->compSize;
            dataSize -= 0xC;
            dataPtr += 0xC;
            comp->roundedBitsMask = 0;
            if (compHdrRoundedBits) {
                if (img->levels || !comp->supportsPartial) return -1;
                comp->roundedBitsMask = 1 << (compHdrRoundedBits - 1);
            }
            if (readSubbandHeaders(img, comp, &dataPtr, &dataSize) || processSubbands(img, tile, comp)) return -1;
        }
    }

    if (img->version != 0x200) return 0;

    /* QP tables */
    for (int curTile = 0; curTile < nTiles; ++curTile) {
        TileDesc *tile = &img->tiles[curTile];
        if (!tile->hasQPData) continue;
        std::vector<uint8_t> qpbuf(tile->mdatQPDataSize + PAD_BYTES, 0);
        int64_t got = crx_pread(fd, qpbuf.data(), tile->mdatQPDataSize, img->mdatOffset + tile->dataOffset);
        if (got != (int64_t)tile->mdatQPDataSize) return -1;
        const uint8_t *buf = qpbuf.data();
        uint64_t bp = 0;
        size_t lim = tile->mdatQPDataSize + PAD_BYTES;

        unsigned qpWidth = (tile->width >> 3) + ((tile->width & 7) != 0);
        unsigned qpHeight = (tile->height >> 1) + (tile->height & 1);
        unsigned long totalQP = qpHeight * qpWidth;
        std::vector<int32_t> qpTable(totalQP + 2 * (qpWidth + 2));
        int32_t *qpCurElem = qpTable.data();
        int32_t *qpLineBuf = qpTable.data() + totalQP;
        int32_t kParam = 0;
        int err = 0;
        for (unsigned qpRow = 0; qpRow < qpHeight; ++qpRow) {
            int32_t *qpLine0 = qpRow & 1 ? qpLineBuf + qpWidth + 2 : qpLineBuf;
            int32_t *qpLine1 = qpRow & 1 ? qpLineBuf : qpLineBuf + qpWidth + 2;
            if (qpRow) golombNormal(buf, bp, lim, qpWidth, qpLine0, qpLine1, &kParam, &err);
            else golombTop(buf, bp, lim, qpWidth, qpLine1, &kParam, &err);
            for (unsigned qpCol = 0; qpCol < qpWidth; ++qpCol) *qpCurElem++ = qpLine1[qpCol + 1] + 4;
        }
        if (err) return -1;
        if (makeQStep(img->levels, tile, qpTable.data())) return -1;
    }
    return 0;
}

} // namespace

/* ------------------------------------------------------------------ handle */
struct crxfast_handle {
    crx_fd fd;
    std::string path;
    std::string model; /* LibRaw idata.model, for the CTMD calls */
    crxfast_info info;
    ImageDesc img;
    int64_t data_offset, data_size;
    int mdatHdrSize;
    int last_rs, last_re;
};

static thread_local std::string g_err;
static void set_err(const std::string &s) { g_err = s; }

namespace {

struct LibRawOpen : public LibRaw {
    int grab(crxfast_handle *h)
    {
        auto &u = libraw_internal_data.unpacker_data;
        if (u.crx_track_selected < 0 || u.crx_track_selected >= LIBRAW_CRXTRACKS_MAXCOUNT) return -1;
        crx_data_header_t hdr = u.crx_header[u.crx_track_selected];
        if (u.data_size < (INT64)hdr.mdatHdrSize) return -1;
        if (hdr.nPlanes == 4) {
            hdr.f_width >>= 1;
            hdr.f_height >>= 1;
            hdr.tileWidth >>= 1;
            hdr.tileHeight >>= 1;
        }
        ImageDesc &img = h->img;
        img.version = hdr.version;
        img.planeWidth = hdr.f_width;
        img.planeHeight = hdr.f_height;
        if (hdr.tileWidth < 0x16 || hdr.tileHeight < 0x16 || img.planeWidth > 0x7FFF || img.planeHeight > 0x7FFF)
            return -1;
        img.hdrTileWidth = hdr.tileWidth;
        img.hdrTileHeight = hdr.tileHeight;
        img.tileCols = (img.planeWidth + hdr.tileWidth - 1) / hdr.tileWidth;
        img.tileRows = (img.planeHeight + hdr.tileHeight - 1) / hdr.tileHeight;
        img.levels = hdr.imageLevels;
        img.subbandCount = 3 * img.levels + 1;
        img.nPlanes = hdr.nPlanes;
        img.nBits = hdr.nBits;
        img.encType = hdr.encType;
        img.medianBits = hdr.medianBits;
        img.cfaLayout = hdr.cfaLayout;
        img.mdatOffset = u.data_offset + hdr.mdatHdrSize;
        h->data_offset = u.data_offset;
        h->data_size = u.data_size;
        h->mdatHdrSize = hdr.mdatHdrSize;

        crxfast_info &I = h->info;
        memset(&I, 0, sizeof(I));
        auto &S = imgdata.sizes;
        I.raw_width = S.raw_width;
        I.raw_height = S.raw_height;
        I.plane_width = img.planeWidth;
        I.plane_height = img.planeHeight;
        I.cleft = S.raw_inset_crops[0].cleft;
        I.ctop = S.raw_inset_crops[0].ctop;
        I.cwidth = S.raw_inset_crops[0].cwidth;
        I.cheight = S.raw_inset_crops[0].cheight;
        I.left_margin = S.left_margin;
        I.top_margin = S.top_margin;
        I.width = S.width;
        I.height = S.height;
        I.nbits = hdr.nBits;
        I.maximum = (1 << hdr.nBits) - 1;
        I.cfa_layout = hdr.cfaLayout;
        I.filters = imgdata.idata.filters;
        I.black = imgdata.color.black;
        for (int i = 0; i < 4; i++) {
            I.cblack[i] = imgdata.color.cblack[i];
            I.canon_black[i] = imgdata.makernotes.canon.ChannelBlackLevel[i];
            I.cam_mul[i] = imgdata.color.cam_mul[i];
            I.pre_mul[i] = imgdata.color.pre_mul[i];
        }
        I.canon_white = imgdata.makernotes.canon.NormalWhiteLevel;
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 4; c++) I.rgb_cam[r][c] = imgdata.color.rgb_cam[r][c];
        for (int r = 0; r < 4; r++)
            for (int c = 0; c < 3; c++) I.cam_xyz[r][c] = imgdata.color.cam_xyz[r][c];
        I.levels = img.levels;
        I.nplanes = img.nPlanes;
        I.iso = (int)imgdata.other.iso_speed;
        I.shutter = imgdata.other.shutter;
        I.aperture = imgdata.other.aperture;
        I.focal_len = imgdata.other.focal_len;
        I.cr3_version = hdr.version;
        I.enc_type = hdr.encType;
        I.tiles_x = img.tileCols;
        I.tiles_y = img.tileRows;
        return 0;
    }
};

/* ------------------------------------------------------------------ per-decode plane state */
struct PlaneJob {
    crxfast_handle *h;
    int plane;
    TileDesc *tile;
    CompDesc *comp;
    PlaneComp pc;
    std::vector<uint8_t> paramStore; /* BandParam + line buffers per band */
    std::vector<int32_t> bandLines; /* one line per band */
    std::vector<std::vector<int32_t>> pre;
    int rs, re;
    int err;
};

static int paramInit(BandParam *param, crx_fd fd, int64_t off, int64_t size, uint32_t subbandWidth,
                     uint32_t subbandHeight, bool supportsPartial, uint32_t roundedBitsMask, size_t firstChunk,
                     int32_t *paramData, int32_t *nonProgrData)
{
    param->paramData = paramData;
    param->nonProgrData = nonProgrData;
    param->subbandWidth = subbandWidth;
    param->subbandHeight = subbandHeight;
    param->roundedBits = 0;
    param->curLine = 0;
    param->roundedBitsMask = roundedBitsMask;
    param->supportsPartial = supportsPartial;
    param->sParam = param->kParam = 0;
    param->lineBuf0 = param->lineBuf1 = param->lineBuf2 = 0;
    if (br_init(&param->br, fd, off, size, firstChunk, lineMarginBytes(subbandWidth))) return -1;
    return 0;
}

/* rows of subband b needed to produce plane rows [0, re) (conservative) */
static int bandRowsNeeded(const ImageDesc &img, int b, int re, int height)
{
    int lvl = b == 0 ? 0 : (b - 1) / 3;
    int sh = img.levels - lvl;
    int n = (re >> sh) + 4;
    return n > height ? height : n;
}

static int setupPlane(PlaneJob *J)
{
    crxfast_handle *h = J->h;
    ImageDesc &img = h->img;
    TileDesc *tile = J->tile;
    CompDesc *comp = J->comp;
    PlaneComp &pc = J->pc;
    int nb = img.subbandCount;
    pc.d = comp;
    pc.tileFlag = comp->tileFlag;
    pc.subBands.assign(nb, Subband());

    /* line buffers for the bands */
    size_t lineTotal = 0;
    for (int b = 0; b < nb; b++) lineTotal += comp->bands[b].width;
    J->bandLines.assign(lineTotal + 8, 0);
    size_t paramBytes = 0;
    for (int b = 0; b < nb; b++) {
        uint32_t w = comp->bands[b].width;
        paramBytes += sizeof(BandParam) + sizeof(int32_t) * (2 * w + 4) + sizeof(int32_t) * w + 128;
    }
    J->paramStore.assign(paramBytes, 0);
    uint8_t *ps = J->paramStore.data();
    int32_t *lp = J->bandLines.data();
    int64_t tileMdatOffset =
        img.mdatOffset + tile->dataOffset + tile->mdatQPDataSize + tile->mdatExtraSize + comp->dataOffset;

    for (int b = 0; b < nb; b++) {
        Subband &sb = pc.subBands[b];
        const SubbandDesc &d = comp->bands[b];
        sb.d = &d;
        sb.bandBuf = lp;
        lp += d.width;
        sb.kParam = 0;
        sb.qParam = d.qParam;
        sb.mdatOffset = tileMdatOffset + d.dataOffset;
        sb.pre = 0;
        sb.pre_count = sb.pre_used = 0;
        sb.bandParam = 0;
        if (d.dataSize) {
            bool supportsPartial = false;
            uint32_t roundedBitsMask = 0;
            if (comp->supportsPartial && b == 0) {
                roundedBitsMask = comp->roundedBitsMask;
                supportsPartial = true;
            }
            ps = (uint8_t *)(((uintptr_t)ps + 63) & ~(uintptr_t)63); /* BandParam needs 8-byte alignment */
            BandParam *param = (BandParam *)ps;
            ps += sizeof(BandParam);
            ps = (uint8_t *)(((uintptr_t)ps + 63) & ~(uintptr_t)63);
            int32_t *paramData = (int32_t *)ps;
            ps += sizeof(int32_t) * (2 * d.width + 4);
            int32_t *nonProgr = supportsPartial ? 0 : (int32_t *)ps;
            ps += sizeof(int32_t) * d.width;
            /* first read: the share of the stream we expect to need for the row window (the coded size
       * of a row varies by a few percent around the mean), plus the line margin; a short estimate
       * only costs another refill */
            int need = bandRowsNeeded(img, b, J->re, d.height);
            size_t first = (size_t)((double)d.dataSize * (need + 1) / (d.height ? d.height : 1) * 1.04) +
                           lineMarginBytes(d.width) + 16 * 1024;
            if (paramInit(param, h->fd, sb.mdatOffset, d.dataSize, d.width, d.height, supportsPartial, roundedBitsMask,
                          first, paramData, nonProgr))
                return -1;
            sb.bandParam = param;
            /* start the read of every band now: the planes and bands are decoded one after the other,
       * so the reads of the later ones overlap the decoding of the earlier ones */
            crx_willneed(h->fd, sb.mdatOffset, (int64_t)param->br.first);
        }
    }

    /* wavelet transforms */
    if (img.levels) {
        pc.wvlt.assign(img.levels, Wavelet());
        size_t wsz = 0;
        for (int level = 0; level < img.levels; ++level)
            wsz += 8 * (level < img.levels - 1 ? comp->bands[3 * (level + 1) + 2].width : tile->width);
        pc.wvltData.assign(wsz + 8, 0);
        int32_t *paramData = pc.wvltData.data();
        pc.wvlt[0].subband0Buf = pc.subBands[0].bandBuf;
        for (int level = 0; level < img.levels; ++level) {
            int band = 3 * level + 1;
            int transformWidth;
            Wavelet &w = pc.wvlt[level];
            if (level >= img.levels - 1) {
                w.height = tile->height;
                transformWidth = tile->width;
            } else {
                w.height = comp->bands[band + 3].height;
                transformWidth = comp->bands[band + 4].width;
            }
            w.width = transformWidth;
            for (int i = 0; i < 8; i++) w.lineBuf[i] = paramData + (size_t)i * transformWidth;
            w.curLine = 0;
            w.curH = 0;
            w.fltTapH = 0;
            w.subband1Buf = pc.subBands[band].bandBuf;
            w.subband2Buf = pc.subBands[band + 1].bandBuf;
            w.subband3Buf = pc.subBands[band + 2].bandBuf;
            paramData += (size_t)8 * transformWidth;
        }
    }
    return 0;
}

static void freePlane(PlaneJob *J)
{
    for (auto &sb : J->pc.subBands)
        if (sb.bandParam) br_free(&sb.bandParam->br);
}

/* entropy-decode (and dequantise) rows [0, n) of one subband into its prefetch buffer;
 * rows below skipRows are decoded without dequantisation (they are never used) */
static int prefetchBand(PlaneJob *J, int b, int n, int skipRows)
{
    Subband &sb = J->pc.subBands[b];
    const SubbandDesc &d = *sb.d;
    const QStep *qs = 0;
    if (!J->tile->qStep.empty()) {
        int lvl = b == 0 ? 0 : (b - 1) / 3;
        qs = J->tile->qStep.data() + lvl;
    }
    if (n > d.height) n = d.height;
    J->pre[b].resize((size_t)n * d.width + 8);
    sb.pre = J->pre[b].data();
    for (int l = 0; l < n; l++) {
        int32_t *dst = sb.pre + (size_t)l * d.width;
        if (l < skipRows) {
            if (!d.dataSize) continue;
            if (decodeLine(sb.bandParam, dst)) return -1;
        } else if (decodeLineIQ(&sb, qs, dst)) return -1;
    }
    sb.pre_count = n;
    sb.pre_used = skipRows < n ? skipRows : n;
    return 0;
}

static CRX_INLINE void writeLine(crxfast_handle *h, int plane, int planeRow, int imageCol, const int32_t *lineData,
                                 int lineLength, int x0, int y0, int x1, int y1, uint16_t *out, int out_stride)
{
    ImageDesc &img = h->img;
    static const int dyx[4][4][2] = {
        /* cfa 0: R G / G B */ {{0, 0}, {0, 1}, {1, 0}, {1, 1}},
        /* cfa 1: G R / B G */ {{0, 1}, {0, 0}, {1, 1}, {1, 0}},
        /* cfa 2: G B / R G */ {{1, 0}, {1, 1}, {0, 0}, {0, 1}},
        /* cfa 3: B G / G R */ {{1, 1}, {1, 0}, {0, 1}, {0, 0}},
    };
    int dy = dyx[img.cfaLayout & 3][plane][0], dx = dyx[img.cfaLayout & 3][plane][1];
    int sy = 2 * planeRow + dy;
    if (sy < y0 || sy >= y1) return;
    /* columns: sensor col = 2*(imageCol+i) + dx in [x0, x1) */
    int i0 = (x0 - dx + 1) / 2 - imageCol;
    if (i0 < 0) i0 = 0;
    int i1 = (x1 - dx + 1) / 2 - imageCol;
    if (i1 > lineLength) i1 = lineLength;
    if (i1 <= i0) return;
    uint16_t *row = out + (size_t)(sy - y0) * out_stride;
    if (img.encType == 1) {
        int32_t maxVal = 1 << (img.nBits - 1);
        int32_t minVal = -maxVal;
        --maxVal;
        for (int i = i0; i < i1; i++)
            row[2 * (imageCol + i) + dx - x0] = (uint16_t)_constrain(lineData[i], minVal, maxVal);
    } else {
        int32_t median = 1 << (img.nBits - 1);
        int32_t maxVal = (1 << img.nBits) - 1;
        for (int i = i0; i < i1; i++) {
            int32_t v = median + lineData[i];
            row[2 * (imageCol + i) + dx - x0] = (uint16_t)_constrain(v, 0, maxVal);
        }
    }
}

/* inverse wavelet + output for plane rows [rs, re); if prefetch is false the band lines are decoded on demand */
static int runPlane(PlaneJob *J, bool prefetch, int x0, int y0, int x1, int y1, uint16_t *out, int out_stride)
{
    crxfast_handle *h = J->h;
    ImageDesc &img = h->img;
    TileDesc *tile = J->tile;
    PlaneComp &pc = J->pc;
    const QStep *qStep = tile->qStep.empty() ? 0 : tile->qStep.data();
    int rs = J->rs, re = J->re;
    int imageRow = 0, imageCol = 0; /* single tile */

    if (img.levels) {
        if (rs > 0 && !prefetch) {
            for (int b = 0; b < img.subbandCount; b++) {
                Subband &sb = pc.subBands[b];
                if (!sb.d->dataSize) continue;
                int lvl = b == 0 ? 0 : (b - 1) / 3;
                int n = rs >> (img.levels - lvl);
                for (int k = 0; k < n; k++)
                    if (decodeLine(sb.bandParam, sb.bandBuf)) return -1;
            }
        }
        if (idwtInitialize(&pc, img.levels, qStep)) return -1;
        for (int i = rs; i < re; ++i) {
            if (idwtDecode(&pc, img.levels - 1, qStep) || idwtTransform(&pc, img.levels - 1)) return -1;
            int32_t *lineData = idwtGetLine(&pc, img.levels - 1);
            writeLine(h, J->plane, imageRow + i, imageCol, lineData, tile->width, x0, y0, x1, y1, out, out_stride);
        }
    } else {
        Subband &sb = pc.subBands[0];
        if (!sb.d->dataSize) {
            memset(sb.bandBuf, 0, sb.d->width * sizeof(int32_t));
            return 0;
        }
        /* rows from re on are never written into the window: stop there (the bitstream is sequential, so the
     * rows above it still have to be decoded) */
        for (int i = 0; i < re; ++i) {
            if (decodeLine(sb.bandParam, sb.bandBuf)) return -1;
            writeLine(h, J->plane, imageRow + i, imageCol, sb.bandBuf, tile->width, x0, y0, x1, y1, out, out_stride);
        }
    }
    return 0;
}

struct Task {
    int job, band, rows, skip;
    size_t weight;
};

} // namespace

/* ------------------------------------------------------------------ CTMD CameraInfo (R5 Mark II) */
namespace {

/* Byte-order independent loads: they never assume the host's endianness or alignment. */
static CRX_INLINE uint32_t rd16(const uint8_t *p, bool be)
{ return be ? ((uint32_t)p[0] << 8 | p[1]) : ((uint32_t)p[1] << 8 | p[0]); }
static CRX_INLINE uint32_t rd32(const uint8_t *p, bool be)
{
    return be ? ((uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3])
              : ((uint32_t)p[3] << 24 | (uint32_t)p[2] << 16 | (uint32_t)p[1] << 8 | p[0]);
}

const int64_t CTMD_MOOV_MAX = 16 << 20; /* a moov box above this is not a CR3 header */
const int CTMD_FIRST_READ = 12288; /* bytes of the CTMD sample read first (the record list up to the IFD) */
const int CTMD_IFD_MAX = 4096; /* IFD entries read at most */
const uint32_t CAMINFO_MIN = 0x1123; /* smallest block that holds every field used (exiftool CameraInfoR5m2) */
const uint32_t CAMINFO_MAX = 65536;

/* One box inside a buffer: where its data starts and ends, and its 4-character type. */
struct Box {
    size_t data, end;
    uint32_t type;
};

const uint32_t FOURCC_moov = 0x6d6f6f76, FOURCC_trak = 0x7472616b, FOURCC_mdia = 0x6d646961, FOURCC_minf = 0x6d696e66,
               FOURCC_stbl = 0x7374626c, FOURCC_stsd = 0x73747364, FOURCC_stsz = 0x7374737a, FOURCC_co64 = 0x636f3634,
               FOURCC_stco = 0x7374636f, FOURCC_CTMD = 0x43544d44;

/* Reads the box header at buf[pos] (32-bit or 64-bit size; size 0 means up to limit). False when the box does not fit
 * in buf[pos, limit). */
static bool box_at(const uint8_t *buf, size_t pos, size_t limit, Box *b)
{
    if (pos > limit || limit - pos < 8) return false;
    uint64_t size = rd32(buf + pos, true);
    size_t hdr = 8;
    if (size == 1) {
        if (limit - pos < 16) return false;
        size = ((uint64_t)rd32(buf + pos + 8, true) << 32) | rd32(buf + pos + 12, true);
        hdr = 16;
    } else if (size == 0) size = limit - pos;
    if (size < hdr || size > limit - pos) return false;
    b->type = rd32(buf + pos + 4, true);
    b->data = pos + hdr;
    b->end = pos + (size_t)size;
    return true;
}

/* First child of type `type` in the container buf[from, to), or false. */
static bool find_child(const uint8_t *buf, size_t from, size_t to, uint32_t type, Box *out)
{
    for (size_t pos = from; pos < to;) {
        Box b;
        if (!box_at(buf, pos, to, &b)) return false;
        if (b.type == type) {
            *out = b;
            return true;
        }
        pos = b.end;
    }
    return false;
}

/* File offset and size of the first sample of the CTMD track, from the data of the moov box buf[0, n). The track is
 * the first trak whose stsd has a CTMD entry; its sample table gives the chunk offset (co64 or stco) and the size
 * (stsz). */
static bool ctmd_sample(const uint8_t *buf, size_t n, int64_t *off, int64_t *size)
{
    for (size_t pos = 0; pos < n;) {
        Box trak;
        if (!find_child(buf, pos, n, FOURCC_trak, &trak)) return false;
        pos = trak.end;
        Box mdia, minf, stbl, stsd, stsz, co;
        if (!find_child(buf, trak.data, trak.end, FOURCC_mdia, &mdia) ||
            !find_child(buf, mdia.data, mdia.end, FOURCC_minf, &minf) ||
            !find_child(buf, minf.data, minf.end, FOURCC_stbl, &stbl) ||
            !find_child(buf, stbl.data, stbl.end, FOURCC_stsd, &stsd))
            continue;
        /* stsd: version/flags 4, entry count 4, then the first entry: size 4, type 4 */
        if (stsd.end - stsd.data < 16 || rd32(buf + stsd.data + 12, true) != FOURCC_CTMD) continue;
        if (!find_child(buf, stbl.data, stbl.end, FOURCC_stsz, &stsz) || stsz.end - stsz.data < 12) continue;
        /* stsz: version/flags 4, uniform size 4, count 4, then one size per sample */
        uint32_t sz = rd32(buf + stsz.data + 4, true);
        if (!sz && stsz.end - stsz.data >= 16) sz = rd32(buf + stsz.data + 12, true);
        if (!sz) continue;
        /* co64 / stco: version/flags 4, count 4, then the first offset */
        if (find_child(buf, stbl.data, stbl.end, FOURCC_co64, &co)) {
            if (co.end - co.data < 16) continue;
            uint64_t o = ((uint64_t)rd32(buf + co.data + 8, true) << 32) | rd32(buf + co.data + 12, true);
            if (o >= (1ull << 62)) continue;
            *off = (int64_t)o;
        } else if (find_child(buf, stbl.data, stbl.end, FOURCC_stco, &co)) {
            if (co.end - co.data < 12) continue;
            *off = rd32(buf + co.data + 8, true);
        } else continue;
        *size = sz;
        return true;
    }
    return false;
}

/* The data of the moov box of the file, read whole. 0, CRXFAST_META_NA when absent or too large, -2 on a read error. */
static int read_moov(crx_fd fd, std::vector<uint8_t> &moov)
{
    int64_t pos = 0;
    for (int i = 0; i < 32; i++) /* ftyp, moov, ... the moov box is one of the first top-level boxes */
    {
        uint8_t hd[16];
        int64_t got = crx_pread(fd, hd, 16, pos);
        if (got < 0) return -2;
        if (got < 8) return CRXFAST_META_NA;
        uint64_t size = rd32(hd, true);
        uint32_t type = rd32(hd + 4, true);
        uint64_t hdr = 8;
        if (size == 1) {
            if (got < 16) return CRXFAST_META_NA;
            size = ((uint64_t)rd32(hd + 8, true) << 32) | rd32(hd + 12, true);
            hdr = 16;
        }
        if (size < hdr || size >= (1ull << 62))
            return CRXFAST_META_NA; /* size 0 (to the end of the file) ends the scan */
        if (type == FOURCC_moov) {
            if (size - hdr > (uint64_t)CTMD_MOOV_MAX) return CRXFAST_META_NA;
            moov.assign((size_t)(size - hdr), 0);
            if (moov.empty()) return CRXFAST_META_NA;
            got = crx_pread(fd, moov.data(), moov.size(), pos + (int64_t)hdr);
            if (got < 0) return -2;
            return (size_t)got == moov.size() ? 0 : CRXFAST_META_NA;
        }
        pos += (int64_t)size;
    }
    return CRXFAST_META_NA;
}

/* Reads sample bytes [a, a + n), relative to the sample at file offset off, into out: from the first read d when they
 * lie inside it, else from the file. 0, CRXFAST_META_NA when short or out of range, -2 on a read error. */
static int ctmd_get(crx_fd fd, int64_t off, const std::vector<uint8_t> &d, int64_t a, int64_t n,
                    std::vector<uint8_t> &out)
{
    if (a < 0 || n < 0 || a > ((int64_t)1 << 40) || n > (int64_t)CAMINFO_MAX) return CRXFAST_META_NA;
    out.assign((size_t)n, 0);
    if (a + n <= (int64_t)d.size()) {
        if (n) memcpy(out.data(), d.data() + a, (size_t)n);
        return 0;
    }
    int64_t got = crx_pread(fd, out.data(), (size_t)n, off + a);
    if (got < 0) return -2;
    return got == n ? 0 : CRXFAST_META_NA;
}

/* The CameraInfo block of the file behind fd, and its TIFF byte order. 0, CRXFAST_META_NA or -2. */
static int read_camera_info(crx_fd fd, std::vector<uint8_t> &ci, bool *be)
{
    std::vector<uint8_t> moov;
    int rc = read_moov(fd, moov);
    if (rc) return rc;
    int64_t off, size;
    if (!ctmd_sample(moov.data(), moov.size(), &off, &size) || size < 32) return CRXFAST_META_NA;
    std::vector<uint8_t> d((size_t)_min(size, (int64_t)CTMD_FIRST_READ));
    int64_t got = crx_pread(fd, d.data(), d.size(), off);
    if (got < 0) return -2;
    d.resize((size_t)got);
    /* the record list: a 12-byte little-endian header (u32 size, u16 type, 6 bytes); find the type-8 record */
    int64_t pos = 0, rs = 0;
    bool found = false;
    while (pos + 12 <= (int64_t)d.size()) {
        rs = rd32(d.data() + pos, false);
        uint32_t rt = rd16(d.data() + pos + 4, false);
        if (rs < 12 || pos + rs > size) return CRXFAST_META_NA;
        if (rt == 8) {
            found = true;
            break;
        }
        pos += rs;
    }
    if (!found) return CRXFAST_META_NA;
    int64_t t = pos + 20; /* the TIFF header follows 8 bytes after the record header */
    std::vector<uint8_t> hd, cnt, ent;
    if ((rc = ctmd_get(fd, off, d, t, 8, hd))) return rc;
    if (hd[0] == 'I' && hd[1] == 'I') *be = false;
    else if (hd[0] == 'M' && hd[1] == 'M') *be = true;
    else return CRXFAST_META_NA;
    int64_t ifd = t + rd32(hd.data() + 4, *be);
    if ((rc = ctmd_get(fd, off, d, ifd, 2, cnt))) return rc;
    int64_t n = _min((int64_t)rd16(cnt.data(), *be), (int64_t)CTMD_IFD_MAX);
    if ((rc = ctmd_get(fd, off, d, ifd + 2, 12 * n, ent))) return rc;
    for (int64_t k = 0; k < n; k++) {
        const uint8_t *e = ent.data() + 12 * k;
        if (rd16(e, *be) != 0x000D) continue;
        uint32_t typ = rd16(e + 2, *be), count = rd32(e + 4, *be);
        int64_t val = rd32(e + 8, *be);
        if (typ != 7 || count < CAMINFO_MIN || count > CAMINFO_MAX || t + val + (int64_t)count > pos + rs)
            return CRXFAST_META_NA;
        return ctmd_get(fd, off, d, t + val, count, ci);
    }
    return CRXFAST_META_NA;
}

/* Decodes a CameraInfo block (at least CAMINFO_MIN bytes, which covers every offset below) of byte order be. */
static void parse_meta(const uint8_t *ci, bool be, crxfast_r5m2_meta *m)
{
    memset(m, 0, sizeof(*m));
    uint32_t v;
    if ((v = rd32(ci + 0x084B, be))) {
        m->power_on_time = v;
        m->valid |= CRXFAST_R5M2_POWER_ON_TIME;
    }
    if ((v = rd32(ci + 0x084F, be))) {
        m->capture_time = v;
        m->valid |= CRXFAST_R5M2_CAPTURE_TIME;
    }
    if ((v = rd16(ci + 0x0861, be))) {
        m->format_file_number = (uint16_t)v;
        m->valid |= CRXFAST_R5M2_FORMAT_FILE_NUMBER;
    }
    if ((v = rd16(ci + 0x0865, be))) {
        m->power_on_file_number = (uint16_t)v;
        m->valid |= CRXFAST_R5M2_POWER_ON_FILE_NUMBER;
    }
    if ((v = rd16(ci + 0x0869, be))) {
        m->wake_file_number = (uint16_t)v;
        m->valid |= CRXFAST_R5M2_WAKE_FILE_NUMBER;
    }
    m->power_on_directory_number = (uint16_t)rd16(ci + 0x0867, be);
    m->burst_shot_number = rd32(ci + 0x0F70, true);
    m->image_stabilization_mode = (int32_t)ci[0x1122] - (ci[0x1122] > 127 ? 256 : 0);
    m->valid |=
        CRXFAST_R5M2_POWER_ON_DIRECTORY_NUMBER | CRXFAST_R5M2_BURST_SHOT_NUMBER | CRXFAST_R5M2_IMAGE_STABILIZATION_MODE;
    const uint8_t *r = ci + 2; /* the newest AF tracking record, 168 bytes */
    if (r[0] == 0x15 && r[1] == 0 && r[0x57] == 0 && r[0x78] == 0) {
        m->af_sampling_rate = r[0x1A];
        m->af_detected_subject = r[0x8B];
        m->af_tracking_target = r[0x8F] & 0x0F;
        m->af_detected_parts = (uint8_t)((rd16(r + 0x92, be) & 0x7C) >> 2);
        for (int i = 0; i < 4; i++) m->af_tracking_area[i] = (uint16_t)rd16(r + 0x94 + 2 * i, be);
        m->af_eye_used = r[0x9D] & 0x03;
        m->valid |= CRXFAST_R5M2_AF_TRACKING;
    }
}

/* The model ends in "EOS R5m2" (the maker-note name) or "EOS R5 Mark II" (LibRaw's name), as a whole word. */
static bool model_ends_with(const std::string &model, const char *tail)
{
    size_t n = strlen(tail);
    if (model.size() < n || model.compare(model.size() - n, n, tail) != 0) return false;
    return model.size() == n || !isalnum((unsigned char)model[model.size() - n - 1]);
}
static bool is_r5m2_model(const std::string &model)
{ return model_ends_with(model, "EOS R5m2") || model_ends_with(model, "EOS R5 Mark II"); }

static int block_of_fd(crx_fd fd, uint8_t *buf, int cap, int *big_endian)
{
    std::vector<uint8_t> ci;
    bool be = false;
    int rc = read_camera_info(fd, ci, &be);
    if (rc) return rc;
    if (big_endian) *big_endian = be ? 1 : 0;
    if (buf && cap > 0) memcpy(buf, ci.data(), _min(ci.size(), (size_t)cap));
    return (int)ci.size();
}

static int meta_of_fd(crx_fd fd, crxfast_r5m2_meta *meta)
{
    std::vector<uint8_t> ci;
    bool be = false;
    int rc = read_camera_info(fd, ci, &be);
    if (rc) return rc;
    parse_meta(ci.data(), be, meta);
    return 0;
}

/* Runs fn(fd, ...) on a file opened by path (the path forms of the exports). */
template <class F> static int with_path(const char *path, F fn)
{
    if (!path) {
        set_err("null path");
        return -1;
    }
    crx_fd fd = crx_fopen(path);
    if (fd == CRX_BADFD) {
        set_err("cannot open file for reading");
        return -2;
    }
    int rc = fn(fd);
    crx_fclose(fd);
    return rc;
}

} // namespace

/* ------------------------------------------------------------------ public API */
extern "C" {

CRXFAST_API const char *crxfast_version(void) { return "crxfast 0.2.0"; }

CRXFAST_API int crxfast_abi_version(void) { return CRXFAST_ABI_VERSION; }

CRXFAST_API int crxfast_info_size(void) { return (int)sizeof(crxfast_info); }

CRXFAST_API const char *crxfast_isa(void)
{
#if defined(CRXFAST_ISA)
    return CRXFAST_ISA;
#elif defined(__znver5__)
    return "znver5";
#elif defined(__znver4__)
    return "znver4";
#elif defined(__AVX512F__) && defined(__AVX512BW__)
    return "x86-64-v4";
#elif defined(__AVX2__) && (defined(__BMI2__) || defined(_MSC_VER))
    return "x86-64-v3";
#elif defined(__AVX2__)
    return "avx2";
#elif defined(__aarch64__) || defined(_M_ARM64)
    return "arm64";
#else
    return "generic";
#endif
}

CRXFAST_API int crxfast_get_camera_info(const crxfast_handle *h, uint8_t *buf, int cap, int *big_endian)
{
    if (!h || (cap > 0 && !buf)) {
        set_err("invalid argument");
        return -1;
    }
    if (!is_r5m2_model(h->model)) return CRXFAST_META_NA;
    int rc = block_of_fd(h->fd, buf, cap, big_endian);
    if (rc < 0) set_err("read error in the CTMD track");
    return rc;
}

CRXFAST_API int crxfast_get_r5m2_meta(const crxfast_handle *h, crxfast_r5m2_meta *meta)
{
    if (!h || !meta) {
        set_err("invalid argument");
        return -1;
    }
    if (!is_r5m2_model(h->model)) return CRXFAST_META_NA;
    int rc = meta_of_fd(h->fd, meta);
    if (rc < 0) set_err("read error in the CTMD track");
    return rc;
}

CRXFAST_API int crxfast_r5m2_meta_size(void) { return (int)sizeof(crxfast_r5m2_meta); }

CRXFAST_API int crxfast_camera_info_path(const char *path, uint8_t *buf, int cap, int *big_endian)
{
    if (cap > 0 && !buf) {
        set_err("invalid argument");
        return -1;
    }
    return with_path(path, [&](crx_fd fd) { return block_of_fd(fd, buf, cap, big_endian); });
}

CRXFAST_API int crxfast_r5m2_meta_path(const char *path, crxfast_r5m2_meta *meta)
{
    if (!meta) {
        set_err("invalid argument");
        return -1;
    }
    return with_path(path, [&](crx_fd fd) { return meta_of_fd(fd, meta); });
}

CRXFAST_API const char *crxfast_last_error(void) { return g_err.c_str(); }

CRXFAST_API crxfast_handle *crxfast_open(const char *path)
{
    crxfast_handle *h = new crxfast_handle();
    h->fd = CRX_BADFD;
    h->path = path;
    h->last_rs = h->last_re = 0;
    {
        LibRawOpen lr;
        int r = lr.open_file(path);
        if (r) {
            set_err(std::string("LibRaw open_file failed: ") + libraw_strerror(r));
            delete h;
            return 0;
        }
        if (lr.grab(h)) {
            set_err("not a CRX (CR3) raw or unsupported CRX header");
            delete h;
            return 0;
        }
        h->model = lr.imgdata.idata.model;
    }
    h->fd = crx_fopen(path);
    if (h->fd == CRX_BADFD) {
        set_err("cannot open file for reading");
        delete h;
        return 0;
    }
    std::vector<uint8_t> hdrBuf(h->mdatHdrSize);
    if (crx_pread(h->fd, hdrBuf.data(), h->mdatHdrSize, h->data_offset) != h->mdatHdrSize) {
        set_err("short read of the CRX mdat header");
        crxfast_close(h);
        return 0;
    }
    {
        int tileW = h->img.hdrTileWidth, tileH = h->img.hdrTileHeight;
        if (readImageHeaders(&h->img, hdrBuf.data(), h->mdatHdrSize, tileW, tileH, h->fd)) {
            set_err("CRX mdat header parse failed");
            crxfast_close(h);
            return 0;
        }
    }
    return h;
}

CRXFAST_API void crxfast_close(crxfast_handle *h)
{
    if (!h) return;
    if (h->fd != CRX_BADFD) crx_fclose(h->fd);
    delete h;
}

CRXFAST_API int crxfast_get_info(const crxfast_handle *h, crxfast_info *info)
{
    if (!h || !info) return -1;
    *info = h->info;
    return 0;
}

CRXFAST_API void crxfast_last_rows(const crxfast_handle *h, int *rs, int *re)
{
    if (rs) *rs = h ? h->last_rs : 0;
    if (re) *re = h ? h->last_re : 0;
}

static int decode_rows(crxfast_handle *h, int rs, int re, int x0, int y0, int x1, int y1, int plane_mask, int threads,
                       uint16_t *out, int out_stride)
{
    ImageDesc &img = h->img;
    if (img.tileCols * img.tileRows != 1) {
        set_err("multi-tile CRX images are not supported by crxfast (untested)");
        return -2;
    }
    if (img.encType == 3 || img.nPlanes != 4) {
        set_err("only 4-plane encType 0/1 CRX images are supported");
        return -2;
    }
    TileDesc *tile = &img.tiles[0];
    /* window rules of the patched LibRaw reference */
    if (re > tile->height) re = tile->height;
    rs &= ~7;
    if (rs < 0 || re > tile->height - 16) rs = 0;
    if (re < rs) re = rs;
    h->last_rs = rs;
    h->last_re = re;

    std::vector<PlaneJob> jobs;
    jobs.reserve(4);
    for (int p = 0; p < img.nPlanes; p++) {
        if (!((plane_mask >> p) & 1)) continue;
        jobs.emplace_back();
        PlaneJob &J = jobs.back();
        J.h = h;
        J.plane = p;
        J.tile = tile;
        J.comp = &tile->comps[p];
        J.rs = rs;
        J.re = re;
        J.err = 0;
        if (setupPlane(&J)) {
            for (auto &j : jobs) freePlane(&j);
            set_err("plane setup failed");
            return -3;
        }
    }

    int rc = 0;
    bool parallel = threads > 1 && jobs.size() > 0 && img.levels > 0;
    if (!parallel && threads > 1 && jobs.size() > 1) {
        /* no wavelet: every plane is one bitstream, so the planes run on their own threads */
        std::atomic<int> nextp{0};
        std::atomic<int> fail{0};
        auto pw = [&]() {
            for (;;) {
                int i = nextp.fetch_add(1);
                if (i >= (int)jobs.size()) break;
                if (runPlane(&jobs[i], false, x0, y0, x1, y1, out, out_stride)) fail.store(1);
            }
        };
        std::vector<std::thread> th;
        int np = _min((int)jobs.size(), threads);
        for (int t = 1; t < np; t++) th.emplace_back(pw);
        pw();
        for (auto &t : th) t.join();
        if (fail.load()) rc = -4;
    } else if (!parallel) {
        for (auto &J : jobs)
            if (runPlane(&J, false, x0, y0, x1, y1, out, out_stride)) {
                rc = -4;
                break;
            }
    } else {
        /* phase 1: every (plane, band) bitstream in parallel, biggest first */
        std::vector<Task> tasks;
        for (size_t j = 0; j < jobs.size(); j++) {
            jobs[j].pre.assign(img.subbandCount, std::vector<int32_t>());
            for (int b = 0; b < img.subbandCount; b++) {
                const SubbandDesc &d = jobs[j].comp->bands[b];
                int lvl = b == 0 ? 0 : (b - 1) / 3;
                int skip = rs > 0 ? (rs >> (img.levels - lvl)) : 0;
                int rows = bandRowsNeeded(img, b, re, d.height);
                Task t;
                t.job = (int)j;
                t.band = b;
                t.rows = rows;
                t.skip = skip;
                t.weight = (size_t)d.dataSize * (rows + 1) / (d.height ? d.height : 1);
                tasks.push_back(t);
            }
        }
        std::sort(tasks.begin(), tasks.end(), [](const Task &a, const Task &b) { return a.weight > b.weight; });
        std::atomic<int> next{0};
        std::atomic<int> fail{0};
        int nthr = threads;
        if (nthr > (int)tasks.size()) nthr = (int)tasks.size();
        auto worker = [&]() {
            for (;;) {
                int i = next.fetch_add(1);
                if (i >= (int)tasks.size()) break;
                const Task &t = tasks[i];
                if (prefetchBand(&jobs[t.job], t.band, t.rows, t.skip)) fail.store(1);
            }
        };
        std::vector<std::thread> th;
        for (int t = 1; t < nthr; t++) th.emplace_back(worker);
        worker();
        for (auto &t : th) t.join();
        if (fail.load()) rc = -4;
        else {
            /* phase 2: wavelet per plane */
            std::atomic<int> nextp{0};
            auto pw = [&]() {
                for (;;) {
                    int i = nextp.fetch_add(1);
                    if (i >= (int)jobs.size()) break;
                    if (runPlane(&jobs[i], true, x0, y0, x1, y1, out, out_stride)) fail.store(1);
                }
            };
            std::vector<std::thread> th2;
            int np = _min((int)jobs.size(), threads);
            for (int t = 1; t < np; t++) th2.emplace_back(pw);
            pw();
            for (auto &t : th2) t.join();
            if (fail.load()) rc = -4;
        }
    }
    for (auto &j : jobs) freePlane(&j);
    if (rc) set_err("CRX decode failed (corrupt or truncated stream?)");
    return rc;
}

CRXFAST_API int crxfast_decode_window(crxfast_handle *h, int x0, int y0, int x1, int y1, int plane_mask, int threads,
                                      int guard, uint16_t *out, int out_stride)
{
    if (!h || !out) return -1;
    if (guard <= 0) guard = 32;
    const crxfast_info &I = h->info;
    if ((x0 | y0 | x1 | y1) & 1 || x0 < 0 || y0 < 0 || x1 > I.raw_width || y1 > I.raw_height || x1 <= x0 || y1 <= y0) {
        set_err("window must be even-aligned and inside the sensor");
        return -1;
    }
    if (out_stride < x1 - x0) return -1;
    int rs = (y0 - guard) / 2;
    if (rs < 0) rs = 0;
    int re = (y1 + guard) / 2;
    return decode_rows(h, rs, re, x0, y0, x1, y1, plane_mask, threads, out, out_stride);
}

CRXFAST_API int crxfast_decode_full(crxfast_handle *h, int plane_mask, int threads, uint16_t *out, int out_stride)
{
    if (!h || !out) return -1;
    const crxfast_info &I = h->info;
    if (out_stride < I.raw_width) return -1;
    return decode_rows(h, 0, I.plane_height, 0, 0, I.raw_width, I.raw_height, plane_mask, threads, out, out_stride);
}

} // extern "C"

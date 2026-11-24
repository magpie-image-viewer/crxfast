/* SPDX-License-Identifier: LGPL-2.1-only */
/* internal.h - shared declarations of the crxfast decoder modules (not a public header).
 * The decoder began as one file, crxfast.cpp, split by section into the modules below.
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
 *    read) and plane selection (the window rules of the LibRaw-derived reference decoder);
 *  - optional within-frame threading: every (plane, subband) bitstream is decoded by a worker
 *    into a coefficient buffer, then the per-plane inverse wavelet runs in parallel;
#pragma once
 *  - output goes straight into a caller-supplied uint16 window buffer.
 */
#include "crxfast/ctmd.h"
#include "imgcore/imgcore.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX /* std::min / std::max in render.cpp and api.cpp */
#endif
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

/* cpucheck.cpp (compiled without the target ISA flags): NULL when this CPU can run the library, else the message
 * (missing features, rebuild advice). Computed once. */
extern "C" const char *crx_cpu_error(void);

/* ic::api_guard after the CPU check: an export fails with CRXFAST_E_CPU before any code built for the target ISA runs. */
template <class F> ic_status crx_api(F &&f) noexcept
{
    if (const char *m = crx_cpu_error()) {
        ic::set_error(m);
        return (ic_status)CRXFAST_E_CPU;
    }
    return ic::api_guard(static_cast<F &&>(f));
}

namespace crx {

/* ---- portable bit helpers */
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

/* a + b with two's-complement wrap-around, well defined for any int32 operands (corrupt streams can overflow) */
static CRX_INLINE int32_t wadd32(int32_t a, int32_t b) { return (int32_t)((uint32_t)a + (uint32_t)b); }

static uint32_t sgetn(int n, const uint8_t *s)
{
    uint32_t v = 0;
    while (n-- > 0) v = (v << 8) | *s++;
    return v;
}

/* ---- file access (io.cpp) */
#ifdef _WIN32
typedef HANDLE crx_fd;
static const crx_fd CRX_BADFD = INVALID_HANDLE_VALUE;
#else
typedef int crx_fd;
static const crx_fd CRX_BADFD = -1;
#endif
crx_fd crx_fopen(const char *path);
void crx_fclose(crx_fd fd);
/* Size of the open file in bytes, -1 on error. */
int64_t crx_fsize(crx_fd fd);
int64_t crx_pread(crx_fd fd, void *buf, size_t n, int64_t off);
/* Asks the kernel to start reading [off, off + n) into the page cache without waiting for it. */
void crx_willneed(crx_fd fd, int64_t off, int64_t n);

/* ---- bitstream (bitstream.cpp) */
/* ------------------------------------------------------------------ bitstream */
/* Bytes that must be buffered ahead of the bit position before a line is decoded. A symbol takes
 * at most 64 bits (41 zeros + 1 + 21, or z + 1 + k with z <= 40 and k <= 15, plus a run flag),
 * and a run takes fewer bits than the columns it covers, so one line of w columns needs at most
 * 8 * w bytes; the slack covers the per-line run tail. */
static size_t lineMarginBytes(uint32_t width) { return (size_t)width * 8 + 4096; }
static const size_t PAD_BYTES = 64; /* zero bytes after the buffered data (reads run up to ~40 past it) */
static const size_t SLOW_LIMIT_BYTES = 32; /* slow symbol paths stop this far past the buffered data */
static const size_t CHUNK_BYTES = 512 * 1024;

struct Br {
    uint8_t *buf; /* allocation of cap + PAD_BYTES */
    size_t cap;
    size_t filled; /* valid bytes in buf */
    uint64_t bitpos; /* bit position in buf */
    int64_t next_off; /* next file offset to read */
    int64_t remaining; /* bytes of this stream not yet read */
    size_t margin; /* bytes kept buffered ahead of the bit position (lineMarginBytes) */
    size_t first; /* size of the first read; 0 once it is done */
    crx_fd fd;
    int error;
};

int br_init(Br *br, crx_fd fd, int64_t off, int64_t size, size_t first_chunk, size_t margin);
void br_free(Br *br);
CRX_NOINLINE int br_refill(Br *br);
CRX_NOINLINE uint32_t rd_sym_slow(const uint8_t *buf, uint64_t &bp, int k, size_t limit_bytes);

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
    std::vector<QStep> qStep; /* per level */
    std::vector<uint32_t> qStepData;
};

/* per decode, per subband state */
struct Subband {
    const SubbandDesc *d;
    BandParam *bandParam;
    int32_t *bandBuf; /* one dequantised line */
    int32_t kParam; /* only for the old (qParam) format */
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
    bool prune_hf;
};

enum TileFlags {
    E_HAS_TILES_ON_THE_RIGHT = 1,
    E_HAS_TILES_ON_THE_LEFT = 2,
    E_HAS_TILES_ON_THE_BOTTOM = 4,
    E_HAS_TILES_ON_THE_TOP = 8
};

/* ---- image description (header.cpp) */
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
/* ---- noise-model shrink of the finest level (shrink.cpp) */
void shrink_mosaic(const ic_image *in, const crxfast_shrink_params &p, ic_image *out);

} // namespace crx

using namespace crx;

/* ---- handle (api.cpp) */
struct crxfast_handle {
    crx_fd fd;
    std::string path;
    std::string model; /* camera model name from the CR3 maker note, for the CTMD calls */
    crxfast_info info;
    ImageDesc img;
    int64_t data_offset, data_size;
    int mdatHdrSize;
    int last_rs, last_re;
};

/* ---- native CR3 open (cr3open.cpp) */
/* Parses the CR3 container and the Canon maker notes of h->fd, fills h->info, h->img, h->data_offset, h->data_size,
 * h->mdatHdrSize and h->model. Throws ic::error: IC_E_IO for a read error, IC_E_FORMAT for a file that is not a usable
 * CR3. */
void crx_cr3_open(crxfast_handle *h);

namespace crx {

/* ---- per-decode plane state (plane.cpp) */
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
    bool prune_hf;
    int err;
};


struct Task {
    int job, band, rows, skip;
    size_t weight;
};

void unzigzag(int32_t *CRX_RESTRICT dst, const int32_t *CRX_RESTRICT src, int n);
void unzigzag_scalar(int32_t *CRX_RESTRICT dst, const int32_t *CRX_RESTRICT src, int n);
#if defined(__AVX2__)
void unzigzag_avx2(int32_t *CRX_RESTRICT dst, const int32_t *CRX_RESTRICT src, int n);
#endif
#if defined(__AVX512F__) && defined(__AVX512BW__)
void unzigzag_avx512(int32_t *CRX_RESTRICT dst, const int32_t *CRX_RESTRICT src, int n);
#endif

void dequant_sh0_scalar(int32_t *bandBuf, const uint32_t *tblPtr, int32_t qStepBase, uint32_t qStepMult, int count);
#if defined(__AVX2__)
void dequant_sh0_avx2(int32_t *bandBuf, const uint32_t *tblPtr, int32_t qStepBase, uint32_t qStepMult, int count);
#endif
#if defined(__AVX512F__) && defined(__AVX512BW__)
void dequant_sh0_avx512(int32_t *bandBuf, const uint32_t *tblPtr, int32_t qStepBase, uint32_t qStepMult, int count);
#endif

/* line source used by the wavelet (linedec.cpp) */
int decodeLine(BandParam *param, int32_t *bandBuf);
int decodeLineIQ(Subband *band, const QStep *qStep, int32_t *bandBuf);

/* line source used by the wavelet: prefetched line if any, else decode now */
static CRX_INLINE int bandLine(Subband *band, const QStep *qStep)
{
    if (!band->bandParam && band->pre_count == 0) {
        memset(band->bandBuf, 0, band->d->width * sizeof(int32_t));
        return 0;
    }
    if (band->pre_used < band->pre_count) {
        memcpy(band->bandBuf, band->pre + (size_t)band->pre_used * band->d->width, band->d->width * sizeof(int32_t));
        ++band->pre_used;
        return 0;
    }
    return decodeLineIQ(band, qStep, band->bandBuf);
}

/* ---- wavelet (wavelet.cpp) */
int32_t *idwtGetLine(PlaneComp *comp, int32_t level);
int idwtDecode(PlaneComp *comp, int32_t level, const QStep *qStep);
int idwtTransform(PlaneComp *comp, uint32_t level);
int idwtInitialize(PlaneComp *comp, int32_t level, const QStep *qStep);

/* ---- QP data (qstep.cpp) */
void golombTop(const uint8_t *buf, uint64_t &bp, size_t lim, int32_t width, int32_t *lineBuf, int32_t *kParam,
               int *err);
void golombNormal(const uint8_t *buf, uint64_t &bp, size_t lim, int32_t width, int32_t *lineBuf0, int32_t *lineBuf1,
                  int32_t *kParam, int *err);
int makeQStep(int levels, TileDesc *tile, const int32_t *qpTable);

/* ---- image headers (header.cpp) */
int readImageHeaders(ImageDesc *img, const uint8_t *mdatPtr, int32_t mdatHdrSize, int tileWidth, int tileHeight,
                     crx_fd fd);

/* ---- planes (plane.cpp) */
int bandRowsNeeded(const ImageDesc &img, int b, int re, int height);
int setupPlane(PlaneJob *J);
void freePlane(PlaneJob *J);
int prefetchBand(PlaneJob *J, int b, int n, int skipRows);
int runPlane(PlaneJob *J, bool prefetch, int x0, int y0, int x1, int y1, uint16_t *out, int out_stride);

/* ---- render (render.cpp) */
void render_window(const uint16_t *win, ptrdiff_t wstride, int wx0, int wy0, int wx1, int wy1, int cfa_layout, int cx0,
                   int cy0, int cw, int ch, const crxfast_render_params &p, uint8_t *out, ptrdiff_t ostride,
                   int threads);

/* ---- CTMD CameraInfo (ctmd.cpp) */
int block_of_fd(crx_fd fd, uint8_t *buf, int cap, int *big_endian);
bool is_r5m2_model(const std::string &model);
int meta_of_fd(crx_fd fd, crxfast_r5m2_meta *meta);
/* The CameraInfo block of the CTMD track with "absent" (CRXFAST_META_NA) and "present but inconsistent"
 * (CRXFAST_META_MALFORMED) kept apart; 0, those two, or -2 on a read error. *why is a static reason text. */
int camera_info_ex(crx_fd fd, std::vector<uint8_t> &ci, bool *be, const char **why);

/* ---- AF tracking ring (afring.cpp) */
/* The ring layouts, by body. 168: R1, R5 Mark II, R6 Mark III, R8 Mark II (12 records of 168 bytes); 128 R3 style: R3,
 * R6 Mark II, R8, R50 (16 x 128, area and raw centre); 128 R5/R6: R5, R6 (16 x 128, area only); 64: R10 (32 x 64, raw
 * centre only); R7: R7 (16 x 128 or 32 x 64 by a per-file stride; area and raw centre, or raw centre only;
 * unvalidated). */
enum {
    AF_LAYOUT_NONE = 0,
    AF_LAYOUT_168 = 1,
    AF_LAYOUT_128_R3 = 2,
    AF_LAYOUT_128_R56 = 3,
    AF_LAYOUT_64 = 4,
    AF_LAYOUT_R7 = 5,
    AF_LAYOUT_112 = 6 /* the second R5 Mark II layout: never a body's layout, only what af_ring_decode found */
};
const size_t AF_CAMINFO_SIZE = 4608; /* the CameraInfo block of every supported body */
struct AfBody {
    int layout;
    uint8_t marker; /* R3-family (or R7) record marker verified for this body, otherwise 0 */
    bool ring112;   /* the body may write the 112-byte ring instead (R5 Mark II only) */
};
/* The body behind a CMT1 Model text (whole-word suffix such as "EOS R5m2"); false for any body not in the table. */
bool af_body_of_model(const std::string &model, AfBody *b);
struct AfRecord {
    uint64_t age_us; /* before the newest record, microseconds */
    bool has_area, has_raw;
    uint16_t area[4]; /* cx, cy, w, h */
    int16_t raw[2];   /* x, y, relative to the AF image centre */
    const char *target; /* "None", "Head", "Body", "Face", "Eye" or NULL */
    int target_code; /* raw code, or -1 when the layout has no target field */
    int focus;       /* AF focus distance step: mm (> 0), AF_FOCUS_INF for infinity, 0 for none or no field */
};
const int AF_FOCUS_INF = -1; /* AfRecord::focus of an infinity step */
struct AfCrop {
    bool has_margins;
    uint16_t margins[4]; /* left, right, top, bottom */
    bool has_aspect[5];
    uint32_t aspect[5]; /* aspect code, cropped width, height, left, top */
};
/* Decodes the ring of the CameraInfo block ci[0, n) of a body of the given layout, newest first. 0 with at least one
 * record in out, CRXFAST_META_NA when the block holds no usable record, CRXFAST_META_MALFORMED when the block does not
 * fit the layout (size, header). *why is a static reason text for the two. *decoded (may be NULL) receives the layout
 * that was decoded: `layout`, or AF_LAYOUT_112 for a 168-layout body whose block holds the 112-byte ring and that
 * may write it (ring112, AfBody::ring112). */
int af_ring_decode(int layout, uint8_t marker, const uint8_t *ci, size_t n, std::vector<AfRecord> &out,
                   const char **why, int *decoded = nullptr, bool ring112 = false);
/* True when the CameraInfo block ci[0, n) of a 168-layout body holds the 112-byte ring instead (no record passes the
 * 168-byte test, at least two 112-byte records). The CTMD metadata reads AFSamplingRate from it then. */
bool af_ring_is_112(const uint8_t *ci, size_t n);
/* The JSON text of the contract in crxfast/afring.h. */
std::string af_history_json(int width, int height, const char *source, int layout, const AfCrop &crop,
                            const std::vector<AfRecord> &recs);

/* Runs fn(fd) on a file opened by path (the path forms of the exports); throws ic::error when the path is null
 * (IC_E_ARG) or the file cannot be opened (IC_E_IO), and closes the file also when fn throws. */
template <class F> static ic_status with_path(const char *path, F fn)
{
    if (!path) throw ic::error(IC_E_ARG, "null path");
    crx_fd fd = crx_fopen(path);
    if (fd == CRX_BADFD) throw ic::error(IC_E_IO, "cannot open file for reading");
    struct Closer {
        crx_fd fd;
        ~Closer() { crx_fclose(fd); }
    } closer{fd};
    return fn(fd);
}


} // namespace crx

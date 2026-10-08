/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast linedec.cpp - line decoders.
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

#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__) || defined(_M_IX86)
#include <immintrin.h>
#endif

namespace crx {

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
static constexpr int8_t KD[64] = {0, 0, 0, 1, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,
                                  2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,
                                  2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2};

/* Venue 2: Multi-Symbol 10-bit LUT for Golomb-Rice Residuals (k in [0, 8], peek10 in [0, 1023]) */
struct LutTable {
    LutEntry entries[9][1024];
};

static constexpr LutTable initLut()
{
    LutTable t{};
    for (int k = 0; k <= 8; ++k) {
        for (uint32_t peek10 = 0; peek10 < 1024; ++peek10) {
            int z = 0;
            if (peek10 == 0) {
                z = 64;
            } else {
                for (int b = 9; b >= 0; --b) {
                    if ((peek10 >> b) & 1) break;
                    ++z;
                }
            }
            int L = z + 1 + k;
            if (L <= 10) {
                uint16_t code =
                    (uint16_t)(((uint32_t)z << k) | ((((uint32_t)peek10 << (z + 1)) >> (10 - k)) & ((1U << k) - 1U)));
                int kp = k + KD[z] - (int)(((peek10 >> 8) == 2) & (k != 0));
                t.entries[k][peek10].bits_consumed = (uint8_t)L;
                t.entries[k][peek10].kp = (uint8_t)kp;
                t.entries[k][peek10].code = code;
            } else {
                t.entries[k][peek10].bits_consumed = 0;
                t.entries[k][peek10].kp = 0;
                t.entries[k][peek10].code = 0;
            }
        }
    }
    return t;
}

static constexpr LutTable s_lut_storage = initLut();
const LutEntry (&s_lut)[9][1024] = s_lut_storage.entries;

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
            uint32_t peek10 = (uint32_t)(acc >> 54);
            if (LIKELY(k <= 8)) {
                const LutEntry &e = s_lut[k][peek10];
                if (LIKELY(e.bits_consumed != 0)) {
                    code = e.code;
                    kp = e.kp;
                    RD_CONSUME(e.bits_consumed);
                    goto sym_done;
                }
            }
            NR_SYM(code, kp);
        sym_done:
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

/* Venue 1: zigzag decode of a raw-code line into bandBuf (SIMD and scalar) */
void unzigzag_scalar(int32_t *CRX_RESTRICT dst, const int32_t *CRX_RESTRICT src, int n)
{
    for (int i = 0; i < n; i++) {
        uint32_t c = (uint32_t)src[i];
        dst[i] = -(int32_t)(c & 1) ^ (int32_t)(c >> 1);
    }
}

#if defined(__AVX2__)
void unzigzag_avx2(int32_t *CRX_RESTRICT dst, const int32_t *CRX_RESTRICT src, int n)
{
    int i = 0;
    const __m256i one256 = _mm256_set1_epi32(1);
    const __m256i zero256 = _mm256_setzero_si256();
    for (; i + 8 <= n; i += 8) {
        __m256i c = _mm256_loadu_si256((const __m256i *)(const void *)(src + i));
        __m256i lsb = _mm256_and_si256(c, one256);
        __m256i neg = _mm256_sub_epi32(zero256, lsb);
        __m256i srl = _mm256_srli_epi32(c, 1);
        __m256i res = _mm256_xor_si256(neg, srl);
        _mm256_storeu_si256((__m256i *)(void *)(dst + i), res);
    }
    for (; i < n; i++) {
        uint32_t c = (uint32_t)src[i];
        dst[i] = -(int32_t)(c & 1) ^ (int32_t)(c >> 1);
    }
}
#endif

#if defined(__AVX512F__) && defined(__AVX512BW__)
void unzigzag_avx512(int32_t *CRX_RESTRICT dst, const int32_t *CRX_RESTRICT src, int n)
{
    int i = 0;
    const __m512i one512 = _mm512_set1_epi32(1);
    const __m512i zero512 = _mm512_setzero_si512();
    for (; i + 16 <= n; i += 16) {
        __m512i c = _mm512_loadu_si512((const void *)(src + i));
        __m512i lsb = _mm512_and_si512(c, one512);
        __m512i neg = _mm512_sub_epi32(zero512, lsb);
        __m512i srl = _mm512_srli_epi32(c, 1);
        __m512i res = _mm512_xor_si512(neg, srl);
        _mm512_storeu_si512((void *)(dst + i), res);
    }
    for (; i < n; i++) {
        uint32_t c = (uint32_t)src[i];
        dst[i] = -(int32_t)(c & 1) ^ (int32_t)(c >> 1);
    }
}
#endif

void unzigzag(int32_t *CRX_RESTRICT dst, const int32_t *CRX_RESTRICT src, int n)
{
#if defined(__AVX512F__) && defined(__AVX512BW__)
    unzigzag_avx512(dst, src, n);
#elif defined(__AVX2__)
    unzigzag_avx2(dst, src, n);
#else
    unzigzag_scalar(dst, src, n);
#endif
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
int decodeLine(BandParam *param, int32_t *bandBuf)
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

/* Venue 1: vectorized dequantization for sh == 0 */
void dequant_sh0_scalar(int32_t *bandBuf, const uint32_t *tblPtr, int32_t qStepBase, uint32_t qStepMult, int count)
{
    for (int i = 0; i < count; ++i) {
        int32_t quantVal = qStepBase + ((tblPtr[i] * qStepMult) >> 3);
        bandBuf[i] *= _constrain(quantVal, 1, 0x168000);
    }
}

#if defined(__AVX2__)
void dequant_sh0_avx2(int32_t *bandBuf, const uint32_t *tblPtr, int32_t qStepBase, uint32_t qStepMult, int count)
{
    int i = 0;
    const __m256i mult256 = _mm256_set1_epi32((int)qStepMult);
    const __m256i base256 = _mm256_set1_epi32(qStepBase);
    const __m256i min256 = _mm256_set1_epi32(1);
    const __m256i max256 = _mm256_set1_epi32(0x168000);
    for (; i + 8 <= count; i += 8) {
        __m256i tbl = _mm256_loadu_si256((const __m256i *)(const void *)(tblPtr + i));
        __m256i prod = _mm256_mullo_epi32(tbl, mult256);
        __m256i shifted = _mm256_srli_epi32(prod, 3);
        __m256i quantVal = _mm256_add_epi32(base256, shifted);
        __m256i clamped = _mm256_max_epi32(min256, _mm256_min_epi32(quantVal, max256));
        __m256i buf = _mm256_loadu_si256((const __m256i *)(const void *)(bandBuf + i));
        __m256i res = _mm256_mullo_epi32(buf, clamped);
        _mm256_storeu_si256((__m256i *)(void *)(bandBuf + i), res);
    }
    for (; i < count; ++i) {
        int32_t quantVal = qStepBase + ((tblPtr[i] * qStepMult) >> 3);
        bandBuf[i] *= _constrain(quantVal, 1, 0x168000);
    }
}
#endif

#if defined(__AVX512F__) && defined(__AVX512BW__)
void dequant_sh0_avx512(int32_t *bandBuf, const uint32_t *tblPtr, int32_t qStepBase, uint32_t qStepMult, int count)
{
    int i = 0;
    const __m512i mult512 = _mm512_set1_epi32((int)qStepMult);
    const __m512i base512 = _mm512_set1_epi32(qStepBase);
    const __m512i min512 = _mm512_set1_epi32(1);
    const __m512i max512 = _mm512_set1_epi32(0x168000);
    for (; i + 16 <= count; i += 16) {
        __m512i tbl = _mm512_loadu_si512((const void *)(tblPtr + i));
        __m512i prod = _mm512_mullo_epi32(tbl, mult512);
        __m512i shifted = _mm512_srli_epi32(prod, 3);
        __m512i quantVal = _mm512_add_epi32(base512, shifted);
        __m512i clamped = _mm512_max_epi32(min512, _mm512_min_epi32(quantVal, max512));
        __m512i buf = _mm512_loadu_si512((const void *)(bandBuf + i));
        __m512i res = _mm512_mullo_epi32(buf, clamped);
        _mm512_storeu_si512((void *)(bandBuf + i), res);
    }
    for (; i < count; ++i) {
        int32_t quantVal = qStepBase + ((tblPtr[i] * qStepMult) >> 3);
        bandBuf[i] *= _constrain(quantVal, 1, 0x168000);
    }
}
#endif

/* decode one line and dequantise it into bandBuf (LibRaw crxDecodeLineWithIQuantization) */
int decodeLineIQ(Subband *band, const QStep *qStep, int32_t *bandBuf)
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
        if (sh == 0) {
            int count = e - d->colStartAddOn;
            if (count > 0) {
#if defined(__AVX512F__) && defined(__AVX512BW__)
                dequant_sh0_avx512(bandBuf + d->colStartAddOn, qStepTblPtr, qStepBase, qStepMult, count);
#elif defined(__AVX2__)
                dequant_sh0_avx2(bandBuf + d->colStartAddOn, qStepTblPtr, qStepBase, qStepMult, count);
#else
                dequant_sh0_scalar(bandBuf + d->colStartAddOn, qStepTblPtr, qStepBase, qStepMult, count);
#endif
            }
        } else {
            for (int i = d->colStartAddOn; i < e; ++i) {
                int32_t quantVal = qStepBase + ((qStepTblPtr[(i - d->colStartAddOn) >> sh] * qStepMult) >> 3);
                bandBuf[i] *= _constrain(quantVal, 1, 0x168000);
            }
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

} // namespace crx

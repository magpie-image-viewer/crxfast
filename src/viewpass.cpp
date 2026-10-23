/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast viewpass.cpp - light denoise and sharpening pass on a finished RGB8 frame (crxfast_viewpass).
 *
 * The maths is that of the numpy prototype (viewpass.py of the Magpie notes), run tile by tile so that every
 * intermediate plane stays in the cache of one core. JPEG full-range BT.601 YCbCr, 8-bit units:
 *   1. noise scale s: robust high-pass estimate of Y when the caller gives none;
 *   2. chroma: fast guided filter of the half-grid Cb and Cr (2 x 2 means), guide the half-grid Y, statistics on the
 *      4 x 4 mean grid; the filtered chroma is q = A Y + B on the half grid;
 *   3. luma: self-guided filter of Y (radius 1), blended with weight 0.25;
 *   4. output: cored unsharp mask of Y, Cb and Cr upsampled bilinearly to the full size, convert back to RGB8 in place.
 *
 * Passes over the frame:
 *   A (per tile): the 4 x 4 mean planes of Y, Cb, Cr (the only global planes), a copy of the 4 pixel ring around
 *      every tile (the tiles overwrite the image, so their neighbours read the ring from the copy), and the high-pass
 *      samples of the noise estimate. Then the median of the samples gives s.
 *   B (per tile): everything else, in per-thread buffers: Y with a halo, the guided coefficients of the chroma on
 *      the 4 x 4 grid, A and B on the half grid, the luma filter, the unsharp mask, the upsampled chroma and the RGB8
 *      rows. Stages are computed on the cells inside the image and padded by replication, which is what the clamped
 *      reads of the whole-plane version see. Box sums of the chroma statistics are accumulated in float.
 *
 * Distributed under the GNU Lesser General Public License version 2.1 only (see LICENSE and NOTICE.md).
 */
#include "internal.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <vector>

namespace crx {

namespace {

const int VP_TH = 64;  /* tile height: a multiple of 16 */
const int VP_TW = 512; /* tile width: a multiple of 16 */
const double VP_NOISE_FACTOR =
    1.4826 / 1.118; /* MAD to sigma, over the gain of the 4-neighbour high-pass at distance 2 */
const int VP_NOISE_STEP = 8;       /* the noise scale is read on every 8th row */
const float VP_CHROMA_EPS_K = 3.f; /* chroma guided filter: eps = (3 s)^2 */
const float VP_CHROMA_R_SWITCH = 5.f; /* box radius 1 below this s, 2 from it */
const float VP_LUMA_MIN_S = 3.f;   /* luma noise reduction runs from this s */
const float VP_LUMA_W = 0.25f;     /* luma noise reduction blend weight */
const float VP_USM_SIGMA = 0.8f;   /* unsharp mask Gaussian sigma in output pixels (5 taps) */
const float VP_USM_AMOUNT = 0.5f;
const float VP_USM_CORE = 2.f;     /* coring threshold (2 s)^2 */
const float VP_S_FLOOR = 0.5f;     /* s used for eps and coring is at least this */

/* Window geometry of the per-thread buffers (strides in elements). */
const int VP_YPAD = 4;                                   /* Y halo: guided filter 1 + 1, box 1, unsharp mask 2 */
const int VP_SW = (VP_TW + 2 * VP_YPAD + 15) & ~15;      /* Y window stride */
const int VP_SH = VP_TH + 2 * VP_YPAD;                   /* Y window rows */
const int VP_HS = (VP_TW / 2 + 8 + 7) & ~7;             /* half-grid window stride */
const int VP_HR = VP_TH / 2 + 4;                         /* half-grid window rows */
const int VP_QBAND = 8; /* rows of the quarter grid per band of the coefficient stages (scratch rows VP_QBAND + 8) */

static CRX_INLINE int clampi(int i, int lo, int hi) { return i < lo ? lo : (i > hi ? hi : i); }

/* Colour conversion, the float32 expressions of the prototype. */
static CRX_INLINE float luma_of(float r, float g, float b) { return 0.299f * r + 0.587f * g + 0.114f * b; }
static CRX_INLINE float cb_of(float r, float g, float b) { return -0.168736f * r - 0.331264f * g + 0.5f * b; }
static CRX_INLINE float cr_of(float r, float g, float b) { return 0.5f * r - 0.418688f * g - 0.081312f * b; }

/* Clamp to [0, 255], round half to even (like numpy.rint) by the 1.5 * 2^23 trick, which is exact below 2^22. */
static CRX_INLINE uint8_t to_u8(float v)
{
    v = std::max(v, 0.f);
    v = std::min(v, 255.f);
    const float M = 12582912.f;
    return (uint8_t)(int)((v + M) - M);
}

/* YCbCr to RGB8 for n pixels, written interleaved. */
static void yuv_out(const float *CRX_RESTRICT y, const float *CRX_RESTRICT cb, const float *CRX_RESTRICT cr,
                    uint8_t *CRX_RESTRICT out, int n)
{
    for (int x = 0; x < n; x++) {
        const float yv = y[x], b = cb[x], c = cr[x];
        out[3 * x] = to_u8(yv + 1.402f * c);
        out[3 * x + 1] = to_u8(yv - 0.344136f * b - 0.714136f * c);
        out[3 * x + 2] = to_u8(yv + 1.772f * b);
    }
}

/* Source taps of a bilinear x2 upsample onto n outputs from m inputs (sample centres at 0.5 + 2 i of the output
 * grid): input indices i0, i1 and the weight f of i1. The prototype's table, edge behaviour included: an output
 * before the first centre blends the first two inputs (weight 0.75 on the second). */
struct Up2Axis {
    std::vector<int> i0, i1;
    std::vector<float> f;
    Up2Axis(int n, int m) : i0((size_t)n), i1((size_t)n), f((size_t)n)
    {
        for (int i = 0; i < n; i++) {
            const double t = ((double)i - 0.5) / 2.0, fl = std::floor(t);
            const int a = clampi((int)fl, 0, m - 1);
            i0[(size_t)i] = a;
            i1[(size_t)i] = clampi(a + 1, 0, m - 1);
            f[(size_t)i] = (float)std::min(std::max(t - fl, 0.0), 1.0);
        }
    }
};

/* d[x - X0] for x in [X0, X1): the x2 bilinear row of the source s (index m - 1 is the last; s[idx - off] is valid
 * for the indices the outputs reach). Interior outputs follow the fixed 0.75 / 0.25 phases, which the compiler
 * vectorises; the few edge outputs use the table. Same expressions as the table form. */
static void up2_row(const float *CRX_RESTRICT s, int off, float *CRX_RESTRICT d, int X0, int X1, int m,
                    const Up2Axis &T)
{
    auto sc = [&](int x) {
        const float f = T.f[(size_t)x], g = 1.f - f;
        d[x - X0] = s[T.i0[(size_t)x] - off] * g + s[T.i1[(size_t)x] - off] * f;
    };
    int x = X0;
    const int lo = std::max(X0, 1), hi = std::min(X1, 2 * m - 1);
    for (; x < std::min(X1, lo); x++) sc(x);
    if (lo < hi) {
        if (!(x & 1)) sc(x++);
        const int np = (hi - x) / 2, j = ((x - 1) >> 1) - off;
        float *CRX_RESTRICT o = d + (x - X0);
        for (int k = 0; k < np; k++) {
            const float a = s[j + k], b = s[j + k + 1];
            o[2 * k] = a * 0.75f + b * 0.25f;
            o[2 * k + 1] = a * 0.25f + b * 0.75f;
        }
        x += 2 * np;
        if (x < hi) sc(x++);
    }
    for (; x < X1; x++) sc(x);
}

/* Normalised 5-tap Gaussian of sigma VP_USM_SIGMA as float. */
static void gauss5(float t[5])
{
    double k[5], sum = 0;
    for (int i = 0; i < 5; i++) {
        const double x = i - 2;
        k[i] = std::exp(-0.5 * (x / (double)VP_USM_SIGMA) * (x / (double)VP_USM_SIGMA));
        sum += k[i];
    }
    for (int i = 0; i < 5; i++) t[i] = (float)(k[i] / sum);
}

/* A pool of big work buffers kept between calls: fresh pages of a 45 Mpixel frame cost more in page faults than the
 * pass does in arithmetic. Blocks are 64-byte aligned, uninitialised, at most VP_POOL_KEEP bytes stay cached. */
const size_t VP_POOL_KEEP = (size_t)512 << 20;
struct BlockPool {
    struct Block {
        void *base;
        size_t cap;
    };
    std::mutex m;
    std::vector<Block> idle;
    size_t held = 0;
    Block get(size_t bytes)
    {
        {
            std::lock_guard<std::mutex> g(m);
            size_t best = idle.size();
            for (size_t i = 0; i < idle.size(); i++)
                if (idle[i].cap >= bytes && (best == idle.size() || idle[i].cap < idle[best].cap)) best = i;
            if (best < idle.size()) {
                Block b = idle[best];
                idle.erase(idle.begin() + (ptrdiff_t)best);
                held -= b.cap;
                return b;
            }
        }
        Block b;
        b.cap = bytes;
        b.base = std::malloc(bytes + 64);
        if (!b.base) throw std::bad_alloc();
        return b;
    }
    void put(Block b)
    {
        std::lock_guard<std::mutex> g(m);
        if (held + b.cap <= VP_POOL_KEEP) {
            idle.push_back(b);
            held += b.cap;
        } else {
            std::free(b.base);
        }
    }
};
static BlockPool &block_pool()
{
    static BlockPool *p = new BlockPool; /* never destroyed: no order problems at exit */
    return *p;
}

/* An array of n T from the pool (uninitialised, 64-byte aligned); returned to the pool by reset() or the destructor. */
template <class T> class PoolBuf {
  public:
    PoolBuf() = default;
    PoolBuf(const PoolBuf &) = delete;
    PoolBuf &operator=(const PoolBuf &) = delete;
    ~PoolBuf() { reset(); }
    void reset(size_t n = 0)
    {
        if (blk_.base) block_pool().put(blk_);
        blk_.base = nullptr;
        blk_.cap = 0;
        p_ = nullptr;
        if (n) {
            blk_ = block_pool().get(n * sizeof(T));
            p_ = (T *)(((uintptr_t)blk_.base + 63) & ~(uintptr_t)63);
        }
    }
    T *get() const { return p_; }

  private:
    BlockPool::Block blk_{nullptr, 0};
    T *p_ = nullptr;
};

/* A float buffer whose data pointer is 64-byte aligned. */
struct FBuf {
    std::vector<float> v;
    float *p = nullptr;
    void init(size_t n)
    {
        v.assign(n + 16, 0.f);
        p = (float *)(((uintptr_t)v.data() + 63) & ~(uintptr_t)63);
    }
};

/* Everything the two passes share. */
struct Run {
    uint8_t *rgb = nullptr;
    ptrdiff_t stride = 0;
    int W = 0, H = 0, nx = 0, ny = 0;
    bool chroma = false, luma = false, sharpen = false, ypath = false;
    int ring = 0; /* radius of the pixel ring copied around every tile */
    int hw = 0, hh = 0; /* half grid */
    int qw = 0, qh = 0; /* 4 x 4 mean grid */
    int cr = 1; /* chroma box radius */
    float eps_c = 0.f, eps_l = 0.f, core = 0.f;
    float taps[5] = {0, 0, 0, 0, 0};
    PoolBuf<float> gs, sb, sr; /* the 4 x 4 mean grid of Y, Cb, Cr */
    PoolBuf<float> cq; /* quarter-grid boxed chroma coefficients A, B per channel */
    float *pA[2] = {nullptr, nullptr}, *pB[2] = {nullptr, nullptr};
    PoolBuf<uint8_t> ringbuf;
    size_t ringsz = 0;
    Up2Axis txq{0, 1}, tyq{0, 1}; /* half grid from the 4 x 4 grid */
    Up2Axis txh{0, 1}, tyh{0, 1}; /* full size from the half grid */
};

/* ---------------------------------------------------------------- pass A */

/* Offsets of the four ring parts of a tile in its ring record: top, bottom, left, right. */
struct RingGeo {
    size_t top, bot, left, right;
    int tw; /* pixels per top or bottom ring row */
};
static RingGeo ring_geo(int R)
{
    RingGeo g;
    g.tw = VP_TW + 2 * R;
    g.top = 0;
    g.bot = (size_t)R * (size_t)g.tw * 3;
    g.left = 2 * g.bot;
    g.right = g.left + (size_t)VP_TH * (size_t)R * 3;
    return g;
}

/* Copies the ring pixels (those inside the image) of tile (X0, X1, Y0, Y1) from the image into its ring record. */
static void ring_store(const Run &r, uint8_t *rec, int X0, int X1, int Y0, int Y1)
{
    const int R = r.ring, W = r.W, H = r.H;
    const RingGeo g = ring_geo(R);
    const int cx0 = std::max(0, X0 - R), cx1 = std::min(W, X1 + R);
    for (int k = 0; k < R; k++) {
        const int yt = Y0 - R + k, yb = Y1 + k;
        if (yt >= 0)
            memcpy(rec + g.top + ((size_t)k * (size_t)g.tw + (size_t)(cx0 - (X0 - R))) * 3,
                   r.rgb + (ptrdiff_t)yt * r.stride + (ptrdiff_t)cx0 * 3, (size_t)(cx1 - cx0) * 3);
        if (yb < H)
            memcpy(rec + g.bot + ((size_t)k * (size_t)g.tw + (size_t)(cx0 - (X0 - R))) * 3,
                   r.rgb + (ptrdiff_t)yb * r.stride + (ptrdiff_t)cx0 * 3, (size_t)(cx1 - cx0) * 3);
    }
    const int lx0 = std::max(0, X0 - R), rx1 = std::min(W, X1 + R);
    for (int y = Y0; y < Y1; y++) {
        const uint8_t *row = r.rgb + (ptrdiff_t)y * r.stride;
        memcpy(rec + g.left + ((size_t)(y - Y0) * (size_t)R + (size_t)(lx0 - (X0 - R))) * 3, row + (ptrdiff_t)lx0 * 3,
               (size_t)(X0 - lx0) * 3);
        memcpy(rec + g.right + (size_t)(y - Y0) * (size_t)R * 3, row + (ptrdiff_t)X1 * 3, (size_t)(rx1 - X1) * 3);
    }
}

/* The 4 x 4 means of Y, Cb and Cr over the tile's cells, as the prototype takes them: the three planes of every
 * pixel, then 2 x 2 means twice, each summed ((a + b) + c) + d. */
static void quarter_tile(const Run &r, int X0, int X1, int Y0, int Y1)
{
    const int qx0 = X0 / 4, qx1 = std::min(r.qw, X1 / 4 + ((X1 == r.W) ? 1 : 0)), qy0 = Y0 / 4;
    const int qy1 = std::min(r.qh, (Y1 == r.H) ? (Y1 + 3) / 4 : Y1 / 4);
    const int nq = qx1 - qx0;
    if (nq <= 0) return;
    const int NQ = VP_TW / 4 + 4;
    float pl[4][3][4 * NQ], hf[2][3][2 * NQ];
    for (int qy = qy0; qy < qy1; qy++) {
        for (int k = 0; k < 4; k++) {
            const uint8_t *p = r.rgb + (ptrdiff_t)(4 * qy + k) * r.stride + (ptrdiff_t)qx0 * 12;
            float *Yp = pl[k][0], *Bp = pl[k][1], *Rp = pl[k][2];
            for (int i = 0; i < 4 * nq; i++) {
                const float R = (float)p[3 * i], G = (float)p[3 * i + 1], B = (float)p[3 * i + 2];
                Yp[i] = luma_of(R, G, B);
                Bp[i] = cb_of(R, G, B);
                Rp[i] = cr_of(R, G, B);
            }
        }
        for (int h = 0; h < 2; h++)
            for (int c = 0; c < 3; c++) {
                const float *a = pl[2 * h][c], *b = pl[2 * h + 1][c];
                float *o = hf[h][c];
                for (int x = 0; x < 2 * nq; x++) o[x] = 0.25f * (((a[2 * x] + b[2 * x]) + a[2 * x + 1]) + b[2 * x + 1]);
            }
        float *dst[3] = {r.gs.get() + (size_t)qy * (size_t)r.qw + (size_t)qx0,
                         r.sb.get() + (size_t)qy * (size_t)r.qw + (size_t)qx0,
                         r.sr.get() + (size_t)qy * (size_t)r.qw + (size_t)qx0};
        for (int c = 0; c < 3; c++) {
            const float *a = hf[0][c], *b = hf[1][c];
            float *o = dst[c];
            for (int x = 0; x < nq; x++) o[x] = 0.25f * (((a[2 * x] + b[2 * x]) + a[2 * x + 1]) + b[2 * x + 1]);
        }
    }
}

/* Order-preserving 32-bit key of a float and its histogram bin (the top VP_HB bits). */
const int VP_HB = 14;
const int VP_HN = 1 << VP_HB;
static CRX_INLINE uint32_t fkey(float v)
{
    uint32_t u;
    memcpy(&u, &v, 4);
    return (u & 0x80000000u) ? ~u : (u | 0x80000000u);
}
static CRX_INLINE int fbin(float v) { return (int)(fkey(v) >> (32 - VP_HB)); }

/* High-pass samples of the noise estimate in the tile: r = Y - mean of the 4 neighbours at distance 2, on rows 2, 10,
 * ..., columns 2 .. W - 3; NaN where the centre is clipped (at or below 8, at or above 247). res holds rowlen = W - 4
 * values per sampled row. T is scratch for 3 rows of Y (TW + 4 values each). */
static void noise_tile(const Run &r, float *res, int rowlen, float *T, uint32_t *hist, int X0, int X1, int Y0, int Y1)
{
    const int W = r.W, H = r.H;
    const int xa = std::max(2, X0), xb = std::min(W - 2, X1);
    if (xb <= xa) return;
    const int n = xb - xa;
    float *up = T, *c = T + VP_TW + 8, *dn = T + 2 * (VP_TW + 8);
    for (int y = Y0; y < Y1; y++) {
        if (y < 2 || y >= H - 2 || ((y - 2) % VP_NOISE_STEP) != 0) continue;
        float *o = res + (size_t)((y - 2) / VP_NOISE_STEP) * (size_t)rowlen + (size_t)(xa - 2);
        const uint8_t *pu = r.rgb + (ptrdiff_t)(y - 2) * r.stride + (ptrdiff_t)(xa - 2) * 3;
        const uint8_t *pc = r.rgb + (ptrdiff_t)y * r.stride + (ptrdiff_t)(xa - 2) * 3;
        const uint8_t *pd = r.rgb + (ptrdiff_t)(y + 2) * r.stride + (ptrdiff_t)(xa - 2) * 3;
        for (int i = 0; i < n + 4; i++) {
            up[i] = luma_of((float)pu[3 * i], (float)pu[3 * i + 1], (float)pu[3 * i + 2]);
            c[i] = luma_of((float)pc[3 * i], (float)pc[3 * i + 1], (float)pc[3 * i + 2]);
            dn[i] = luma_of((float)pd[3 * i], (float)pd[3 * i + 1], (float)pd[3 * i + 2]);
        }
        for (int i = 0; i < n; i++) {
            const float v = c[i + 2];
            const float nb = 0.25f * (up[i + 2] + dn[i + 2] + c[i] + c[i + 4]);
            o[i] = (v > 8.f && v < 247.f) ? v - nb : std::numeric_limits<float>::quiet_NaN();
        }
        for (int i = 0; i < n; i++)
            if (o[i] == o[i]) hist[fbin(o[i])]++;
    }
}

/* Median selection over the valid (non-NaN) values xf(res[i]) of the sample rows: a histogram of the top bits of the
 * order-preserving key finds the bucket of the median ranks, the values of that bucket (with the neighbour when the
 * median is a mean of two) are collected and partitioned. Exact, like nth_element on all values. hist holds one
 * histogram per worker; when have_hist is false it is filled here. Returns false when there is no value. */
template <class F>
static bool median_sel(const float *res, int nrows, int rowlen, int threads, int nworkers, F xf, double &out,
                       uint32_t *hist, bool have_hist)
{
    if (!have_hist)
        ic::parallel_for(threads, nrows, [&](int i, int wi) {
            const int BLK = 256; // MSVC is stupid and doesn't capture this properly
            uint32_t *h = hist + (size_t)wi * VP_HN;
            const float *p = res + (size_t)i * (size_t)rowlen;
            float t[BLK];
            for (int k0 = 0; k0 < rowlen; k0 += BLK) {
                const int nb = std::min(BLK, rowlen - k0);
                for (int k = 0; k < nb; k++) t[k] = xf(p[k0 + k]);
                for (int k = 0; k < nb; k++)
                    if (t[k] == t[k]) h[fbin(t[k])]++;
            }
        });
    std::vector<uint64_t> tot(VP_HN, 0);
    uint64_t n = 0;
    for (int w = 0; w < nworkers; w++) {
        const uint32_t *h = hist + (size_t)w * VP_HN;
        for (int b = 0; b < VP_HN; b++) tot[(size_t)b] += h[b];
    }
    for (int b = 0; b < VP_HN; b++) n += tot[(size_t)b];
    if (n == 0) return false;
    const uint64_t m = n / 2, mlo = (n & 1) ? m : m - 1; /* ranks of the median value(s) */
    int bl = -1, bm = -1;
    uint64_t cum = 0, base = 0;
    for (int b = 0; b < VP_HN; b++) {
        const uint64_t nxt = cum + tot[(size_t)b];
        if (bl < 0 && mlo < nxt) {
            bl = b;
            base = cum;
        }
        if (m < nxt) {
            bm = b;
            break;
        }
        cum = nxt;
    }
    const uint32_t ubl = (uint32_t)bl, span = (uint32_t)(bm - bl);
    std::vector<std::vector<float>> got((size_t)nworkers);
    for (auto &g : got) g.reserve(256);
    ic::parallel_for(threads, nrows, [&](int i, int wi) {
        const int BLK = 256; // MSVC is stupid and doesn't capture this properly
        std::vector<float> &g = got[(size_t)wi];
        const float *p = res + (size_t)i * (size_t)rowlen;
        float t[BLK];
        for (int k0 = 0; k0 < rowlen; k0 += BLK) {
            const int nb = std::min(BLK, rowlen - k0);
            for (int k = 0; k < nb; k++) t[k] = xf(p[k0 + k]);
            uint32_t hit = 0;
            for (int k = 0; k < nb; k++)
                hit |= (uint32_t)(t[k] == t[k]) & (uint32_t)((uint32_t)fbin(t[k]) - ubl <= span);
            if (hit)
                for (int k = 0; k < nb; k++)
                    if (t[k] == t[k] && (uint32_t)fbin(t[k]) - ubl <= span) g.push_back(t[k]);
        }
    });
    std::vector<float> L;
    for (auto &g : got) L.insert(L.end(), g.begin(), g.end());
    const size_t pos = (size_t)(m - base);
    std::nth_element(L.begin(), L.begin() + (ptrdiff_t)pos, L.end());
    const float hi = L[pos];
    if (n & 1) {
        out = (double)hi;
        return true;
    }
    const float lo = *std::max_element(L.begin(), L.begin() + (ptrdiff_t)pos);
    out = 0.5 * ((double)lo + (double)hi);
    return true;
}

/* Noise scale from the samples (hist: the per-worker histograms of the samples, filled by noise_tile); 0 when there
 * is none. */
static float noise_scale(const float *res, int nrows, int rowlen, int threads, int nworkers, uint32_t *hist)
{
    double med = 0;
    if (!median_sel(res, nrows, rowlen, threads, nworkers, [](float v) { return v; }, med, hist, true)) return 0.f;
    std::fill(hist, hist + (size_t)nworkers * VP_HN, 0u);
    double mad = 0;
    if (!median_sel(
            res, nrows, rowlen, threads, nworkers, [med](float v) { return (float)std::fabs((double)v - med); }, mad,
            hist, false))
        return 0.f;
    return (float)(VP_NOISE_FACTOR * mad);
}

/* ---------------------------------------------------------------- pass B */

struct Scratch {
    std::vector<uint8_t> inb; /* RGB8 window: tile body plus ring */
    FBuf Y, Aw, Bw, Y2; /* luma windows (origin = tile origin - VP_YPAD) */
    FBuf qc[2]; /* filtered chroma on the half grid */
    FBuf zq[4]; /* boxed a, b of the quarter grid stretched to the half grid width */
    FBuf hz[2]; /* the same stretched to the full width, one row per half-grid row */
    FBuf rowf; /* per-row float lines */
    std::vector<float> noise;
    Scratch()
    {
        inb.resize((size_t)(VP_TH + 2 * VP_YPAD) * (size_t)(VP_TW + 2 * VP_YPAD) * 3);
        Y.init((size_t)VP_SH * VP_SW);
        Aw.init((size_t)VP_SH * VP_SW);
        Bw.init((size_t)VP_SH * VP_SW);
        Y2.init((size_t)VP_SH * VP_SW);
        for (auto &q : qc) q.init((size_t)VP_HR * VP_HS);
        for (auto &q : zq) q.init((size_t)(VP_HR / 2 + 4) * VP_HS);
        for (auto &q : hz) q.init((size_t)VP_HR * (VP_TW + 16));
        rowf.init((size_t)16 * (VP_TW + 16));
        noise.resize((size_t)3 * (VP_TW + 8));
    }
};

/* Scratch of one worker of the quarter-grid stages (bands of VP_QBAND rows). */
struct QScratch {
    int qw = 0;
    std::vector<float> hs, tmp, ab[4];
    explicit QScratch(int w = 0) { init(w); }
    void init(int w)
    {
        if (w <= qw) return;
        qw = w;
        const size_t rows = (size_t)VP_QBAND + 8;
        for (auto &v : ab) v.resize(rows * (size_t)qw);
        hs.resize(6 * rows * (size_t)qw);
        tmp.resize(6 * ((size_t)qw + 8));
    }
};

/* Thread-local scratch buffers for viewpass workers to eliminate repeated per-invocation allocations */
static thread_local std::unique_ptr<Scratch> tl_vp_scratch;
static thread_local std::unique_ptr<QScratch> tl_vp_qscratch;

/* Guided filter of Cb and Cr by the 4 x 4 mean luma on the quarter grid, rows [y0, y1): the coefficients a, b.
 * One horizontal pass per row makes the six box sums (g, g g, cb, g cb, cr, g cr) from the padded row; one vertical
 * pass adds them in chunks and finishes a, b in registers, so no statistics plane is stored. Cb and Cr share the
 * sums of g. */
template <int RR> static void chroma_stage1_t(const Run &r, QScratch &Z, int y0, int y1)
{
    const int qw = r.qw, qh = r.qh;
    const int ry0 = std::max(0, y0 - RR), ry1 = std::min(qh, y1 + RR);
    const float inv = 1.f / (float)((2 * RR + 1) * (2 * RR + 1));
    const size_t plane = (size_t)(VP_QBAND + 8) * (size_t)qw;
    const int pw = qw + 2 * RR;
    float *hs[6], *pd[6];
    for (int k = 0; k < 6; k++) {
        hs[k] = Z.hs.data() + (size_t)k * plane;
        pd[k] = Z.tmp.data() + (size_t)k * (size_t)(qw + 8);
    }
    const float *src[3] = {r.gs.get(), r.sb.get(), r.sr.get()};
    /* pd: g, cb, cr padded; products g g, g cb, g cr padded */
    float *pg = pd[0], *pb = pd[1], *pr = pd[2], *pgg = pd[3], *pgb = pd[4], *pgr = pd[5];
    float *padded[3] = {pg, pb, pr};
    for (int ry = ry0; ry < ry1; ry++) {
        for (int c = 0; c < 3; c++) {
            const float *s = src[c] + (size_t)ry * (size_t)qw;
            float *p = padded[c];
            for (int k = 0; k < RR; k++) p[k] = s[0];
            memcpy(p + RR, s, (size_t)qw * sizeof(float));
            for (int k = 0; k < RR; k++) p[RR + qw + k] = s[qw - 1];
        }
        for (int i = 0; i < pw; i++) {
            pgg[i] = pg[i] * pg[i];
            pgb[i] = pg[i] * pb[i];
            pgr[i] = pg[i] * pr[i];
        }
        const float *in[6] = {pg, pgg, pb, pgb, pr, pgr};
        const size_t ro = (size_t)(ry - ry0) * (size_t)qw;
        for (int k = 0; k < 6; k++) {
            const float *t = in[k];
            float *h = hs[k] + ro;
            for (int i = 0; i < qw; i++) {
                float a = t[i];
                for (int j = 1; j <= 2 * RR; j++) a += t[i + j];
                h[i] = a;
            }
        }
    }
    const int CH = 128;
    float acc[6][CH];
    for (int y = y0; y < y1; y++) {
        const float *rows[6][2 * RR + 1];
        for (int j = -RR; j <= RR; j++) {
            const size_t ro = (size_t)(clampi(y + j, 0, qh - 1) - ry0) * (size_t)qw;
            for (int k = 0; k < 6; k++) rows[k][j + RR] = hs[k] + ro;
        }
        const size_t oo = (size_t)(y - y0) * (size_t)qw;
        float *a0 = Z.ab[0].data() + oo, *b0 = Z.ab[1].data() + oo;
        float *a1 = Z.ab[2].data() + oo, *b1 = Z.ab[3].data() + oo;
        for (int x0 = 0; x0 < qw; x0 += CH) {
            const int n = std::min(CH, qw - x0);
            for (int k = 0; k < 6; k++) {
                float *ak = acc[k];
                const float *q0 = rows[k][0] + x0;
                for (int i = 0; i < n; i++) ak[i] = q0[i];
                for (int j = 1; j <= 2 * RR; j++) {
                    const float *q = rows[k][j] + x0;
                    for (int i = 0; i < n; i++) ak[i] += q[i];
                }
            }
            for (int i = 0; i < n; i++) {
                const float mI = acc[0][i] * inv;
                const float var = acc[1][i] * inv - mI * mI;
                const float den = var + r.eps_c;
                const float mb = acc[2][i] * inv, mr = acc[4][i] * inv;
                const float ab = (acc[3][i] * inv - mI * mb) / den;
                const float ar = (acc[5][i] * inv - mI * mr) / den;
                a0[x0 + i] = ab;
                b0[x0 + i] = mb - ab * mI;
                a1[x0 + i] = ar;
                b1[x0 + i] = mr - ar * mI;
            }
        }
    }
}
static void chroma_stage1(const Run &r, QScratch &Z, int y0, int y1)
{
    if (r.cr == 1) chroma_stage1_t<1>(r, Z, y0, y1);
    else chroma_stage1_t<2>(r, Z, y0, y1);
}

/* Box mean of the four coefficient planes ab[0..3] (rows [ya, ..) of the band, stride qw) for the rows [y0, y1), into
 * the full planes dst[0..3] (stride qw): one horizontal pass per row, one chunked vertical pass. */
template <int RR> static void chroma_box4_t(const Run &r, QScratch &Z, int ya, int y0, int y1, float *const dst[4])
{
    const int qw = r.qw, qh = r.qh;
    const int ry0 = std::max(0, y0 - RR), ry1 = std::min(qh, y1 + RR);
    const float inv = 1.f / (float)((2 * RR + 1) * (2 * RR + 1));
    const size_t plane = (size_t)(VP_QBAND + 8) * (size_t)qw;
    float *hs[4];
    for (int k = 0; k < 4; k++) hs[k] = Z.hs.data() + (size_t)k * plane;
    float *tmp = Z.tmp.data();
    for (int ry = ry0; ry < ry1; ry++)
        for (int k = 0; k < 4; k++) {
            const float *s = Z.ab[k].data() + (size_t)(ry - ya) * (size_t)qw;
            for (int j = 0; j < RR; j++) tmp[j] = s[0];
            memcpy(tmp + RR, s, (size_t)qw * sizeof(float));
            for (int j = 0; j < RR; j++) tmp[RR + qw + j] = s[qw - 1];
            float *h = hs[k] + (size_t)(ry - ry0) * (size_t)qw;
            for (int i = 0; i < qw; i++) {
                float a = tmp[i];
                for (int j = 1; j <= 2 * RR; j++) a += tmp[i + j];
                h[i] = a;
            }
        }
    for (int y = y0; y < y1; y++) {
        for (int k = 0; k < 4; k++) {
            const float *rows[2 * RR + 1];
            for (int j = -RR; j <= RR; j++)
                rows[j + RR] = hs[k] + (size_t)(clampi(y + j, 0, qh - 1) - ry0) * (size_t)qw;
            float *d = dst[k] + (size_t)y * (size_t)qw;
            for (int i = 0; i < qw; i++) {
                float a = rows[0][i];
                for (int j = 1; j <= 2 * RR; j++) a += rows[j][i];
                d[i] = a * inv;
            }
        }
    }
}

/* The coefficients a, b of the rows [ya, yb) (stage 1), then the boxed A, B of the rows [y0, y1) inside them. */
static void chroma_band(const Run &r, QScratch &Z, int y0, int y1)
{
    const int ya = std::max(0, y0 - r.cr), yb = std::min(r.qh, y1 + r.cr);
    chroma_stage1(r, Z, ya, yb);
    float *dst[4] = {r.pA[0], r.pB[0], r.pA[1], r.pB[1]};
    if (r.cr == 1) chroma_box4_t<1>(r, Z, ya, y0, y1, dst);
    else chroma_box4_t<2>(r, Z, ya, y0, y1, dst);
}

/* The chroma guided filter on the tile: fills qc[0], qc[1] with q = A Y + B at the half cells [hxa, hxb] x [hya, hyb]
 * (origin hxa, hya, stride VP_HS): A and B from the boxed quarter-grid coefficients by bilinear x2, Y the 2 x 2 mean. */
static void chroma_tile(const Run &r, Scratch &S, int X0, int Y0, int hxa, int hxb, int hya, int hyb)
{
    const int qw = r.qw;
    /* half grid: yh from the Y window, A and B by bilinear x2 of the boxed a, b, q = A yh + B */
    const int nh = hxb - hxa + 1;
    const int yo = Y0 - VP_YPAD, xo = X0 - VP_YPAD;
    float *line = S.rowf.p;
    const int L = VP_TW + 16;
    float *yh = line;
    /* a and b first stretched across (the horizontal step of the bilinear x2), then along */
    const int qya = r.tyq.i0[(size_t)hya], qyb = r.tyq.i1[(size_t)hyb];
    for (int qy = qya; qy <= qyb; qy++)
        for (int c = 0; c < 2; c++) {
            up2_row(r.pA[c] + (size_t)qy * (size_t)qw, 0, S.zq[2 * c].p + (size_t)(qy - qya) * VP_HS, hxa, hxb + 1, qw,
                    r.txq);
            up2_row(r.pB[c] + (size_t)qy * (size_t)qw, 0, S.zq[2 * c + 1].p + (size_t)(qy - qya) * VP_HS, hxa, hxb + 1,
                    qw, r.txq);
        }
    for (int hy = hya; hy <= hyb; hy++) {
        const float *y0 = S.Y.p + (size_t)(2 * hy - yo) * VP_SW + (size_t)(2 * hxa - xo);
        const float *y1 = y0 + VP_SW;
        for (int k = 0; k < nh; k++) yh[k] = 0.25f * (((y0[2 * k] + y1[2 * k]) + y0[2 * k + 1]) + y1[2 * k + 1]);
        const int i0 = r.tyq.i0[(size_t)hy] - qya, i1 = r.tyq.i1[(size_t)hy] - qya;
        const float fy = r.tyq.f[(size_t)hy], gy = 1.f - fy;
        for (int c = 0; c < 2; c++) {
            const float *a0 = S.zq[2 * c].p + (size_t)i0 * VP_HS, *a1 = S.zq[2 * c].p + (size_t)i1 * VP_HS;
            const float *b0 = S.zq[2 * c + 1].p + (size_t)i0 * VP_HS, *b1 = S.zq[2 * c + 1].p + (size_t)i1 * VP_HS;
            float *tA = line + 3 * L, *tB = line + 4 * L;
            for (int k = 0; k < nh; k++) {
                tA[k] = a0[k] * gy + a1[k] * fy;
                tB[k] = b0[k] * gy + b1[k] * fy;
            }
            float *q = S.qc[c].p + (size_t)(hy - hya) * VP_HS;
            for (int k = 0; k < nh; k++) q[k] = tA[k] * yh[k] + tB[k];
        }
    }
}

/* Replicates the edge values of one window row into the columns outside the image: the row pointer p is indexed by
 * x - xo, the row holds the columns [xlo, xhi) of which those in [0, W) are valid. */
static CRX_INLINE void pad_cols(float *p, int xo, int xlo, int xhi, int W)
{
    for (int x = xlo; x < 0; x++) p[x - xo] = p[0 - xo];
    for (int x = W; x < xhi; x++) p[x - xo] = p[W - 1 - xo];
}

static void tile_run(const Run &r, Scratch &S, const uint8_t *ringrec, int X0, int X1, int Y0, int Y1)
{
    const int W = r.W, H = r.H, R = r.ring, bw = X1 - X0, bh = Y1 - Y0;
    const int yo = Y0 - VP_YPAD, xo = X0 - VP_YPAD;
    const int L = VP_TW + 16;
    /* the RGB8 window of the tile: pixel (y, x) at ibase + (y - Y0) istride + 3 (x - X0), for the rows Y0 - R ..
       Y1 + R - 1 and columns X0 - R .. X1 + R - 1 inside the image */
    const uint8_t *ibase;
    ptrdiff_t istride;
    if (R > 0) {
        const int IW = VP_TW + 2 * R;
        uint8_t *in = S.inb.data();
        istride = (ptrdiff_t)IW * 3;
        const RingGeo g = ring_geo(R);
        const int cx0 = std::max(0, X0 - R), cx1 = std::min(W, X1 + R);
        for (int k = 0; k < R; k++) {
            if (Y0 - R + k >= 0)
                memcpy(in + ((size_t)k * (size_t)IW + (size_t)(cx0 - (X0 - R))) * 3,
                       ringrec + g.top + ((size_t)k * (size_t)g.tw + (size_t)(cx0 - (X0 - R))) * 3,
                       (size_t)(cx1 - cx0) * 3);
            if (Y1 + k < H)
                memcpy(in + ((size_t)(R + bh + k) * (size_t)IW + (size_t)(cx0 - (X0 - R))) * 3,
                       ringrec + g.bot + ((size_t)k * (size_t)g.tw + (size_t)(cx0 - (X0 - R))) * 3,
                       (size_t)(cx1 - cx0) * 3);
        }
        const int lx0 = std::max(0, X0 - R), rx1 = std::min(W, X1 + R);
        for (int y = Y0; y < Y1; y++) {
            uint8_t *row = in + (size_t)(R + y - Y0) * (size_t)IW * 3;
            memcpy(row + (size_t)(lx0 - (X0 - R)) * 3,
                   ringrec + g.left + ((size_t)(y - Y0) * (size_t)R) * 3 + (size_t)(lx0 - (X0 - R)) * 3,
                   (size_t)(X0 - lx0) * 3);
            memcpy(row + (size_t)R * 3, r.rgb + (ptrdiff_t)y * r.stride + (ptrdiff_t)X0 * 3, (size_t)bw * 3);
            memcpy(row + (size_t)(R + bw) * 3, ringrec + g.right + (size_t)(y - Y0) * (size_t)R * 3,
                   (size_t)(rx1 - X1) * 3);
        }
        ibase = in + ((size_t)R * (size_t)IW + (size_t)R) * 3;
    } else {
        ibase = r.rgb + (ptrdiff_t)Y0 * r.stride + (ptrdiff_t)X0 * 3;
        istride = r.stride;
    }
    auto px = [&](int y, int x) { return ibase + (ptrdiff_t)(y - Y0) * istride + (ptrdiff_t)(x - X0) * 3; };
    auto wrow = [&](float *b, int y) { return b + (size_t)(y - yo) * VP_SW; }; /* indexed by x - xo */

    /* Y window */
    if (r.chroma || r.ypath) {
        const int xs = std::max(0, X0 - R), xe = std::min(W, X1 + R);
        for (int y = std::max(0, Y0 - R); y < std::min(H, Y1 + R); y++) {
            const uint8_t *p = px(y, xs);
            float *d = wrow(S.Y.p, y) + (xs - xo);
            for (int i = 0; i < xe - xs; i++) d[i] = luma_of((float)p[3 * i], (float)p[3 * i + 1], (float)p[3 * i + 2]);
            if (r.ypath) pad_cols(wrow(S.Y.p, y), xo, X0 - VP_YPAD, X1 + VP_YPAD, W);
        }
    }
    const float *Ys = S.Y.p; /* the luma the output stage reads */
    if (r.luma) {
        const int m = r.sharpen ? 3 : 1, n2 = r.sharpen ? 2 : 0;
        const float eps = r.eps_l;
        const int xa = std::max(0, X0 - m), xb = std::min(W, X1 + m);
        for (int y = std::max(0, Y0 - m); y < std::min(H, Y1 + m); y++) {
            const float *u = wrow(S.Y.p, clampi(y - 1, 0, H - 1)) + (xa - xo), *c = wrow(S.Y.p, y) + (xa - xo),
                        *d = wrow(S.Y.p, clampi(y + 1, 0, H - 1)) + (xa - xo);
            float *a = wrow(S.Aw.p, y) + (xa - xo), *b = wrow(S.Bw.p, y) + (xa - xo);
            /* float separable 3 x 3 box sums: down the three rows, then across three columns */
            for (int k0 = 0; k0 < xb - xa; k0 += 64) {
                const int kn = std::min(64, xb - xa - k0);
                float c1[66], c2[66];
                for (int t = 0; t < kn + 2; t++) {
                    const int k = k0 + t - 1;
                    const float vu = u[k], vc = c[k], vd = d[k];
                    c1[t] = (vu + vc) + vd;
                    c2[t] = (vu * vu + vc * vc) + vd * vd;
                }
                const float ninth = 1.0f / 9.0f;
                for (int t = 0; t < kn; t++) {
                    const int k = k0 + t;
                    const float mI = ((c1[t] + c1[t + 1]) + c1[t + 2]) * ninth;
                    const float m2 = ((c2[t] + c2[t + 1]) + c2[t + 2]) * ninth;
                    const float var = std::max(m2 - mI * mI, 0.0f);
                    const float av = var / (var + eps);
                    a[k] = av;
                    b[k] = mI - av * mI;
                }
            }
            pad_cols(wrow(S.Aw.p, y), xo, X0 - m, X1 + m, W);
            pad_cols(wrow(S.Bw.p, y), xo, X0 - m, X1 + m, W);
        }
        const int xa2 = std::max(0, X0 - n2), xb2 = std::min(W, X1 + n2);
        for (int y = std::max(0, Y0 - n2); y < std::min(H, Y1 + n2); y++) {
            const int ru = clampi(y - 1, 0, H - 1), rd = clampi(y + 1, 0, H - 1);
            const float *au = wrow(S.Aw.p, ru) + (xa2 - xo), *ac = wrow(S.Aw.p, y) + (xa2 - xo),
                        *ad = wrow(S.Aw.p, rd) + (xa2 - xo);
            const float *bu = wrow(S.Bw.p, ru) + (xa2 - xo), *bc = wrow(S.Bw.p, y) + (xa2 - xo),
                        *bd = wrow(S.Bw.p, rd) + (xa2 - xo);
            const float *yr = wrow(S.Y.p, y) + (xa2 - xo);
            float *o = wrow(S.Y2.p, y) + (xa2 - xo);
            const int kn2 = xb2 - xa2;
            for (int k0 = 0; k0 < kn2; k0 += 64) {
                const int kn = std::min(64, kn2 - k0);
                float va[66], vb[66];
                for (int t = 0; t < kn + 2; t++) {
                    const int k = k0 + t - 1;
                    va[t] = (au[k] + ac[k]) + ad[k];
                    vb[t] = (bu[k] + bc[k]) + bd[k];
                }
                for (int t = 0; t < kn; t++) {
                    const int k = k0 + t;
                    const float ma = ((va[t] + va[t + 1]) + va[t + 2]) * (1.0f / 9.0f);
                    const float mb = ((vb[t] + vb[t + 1]) + vb[t + 2]) * (1.0f / 9.0f);
                    const float q = ma * yr[k] + mb;
                    o[k] = yr[k] + VP_LUMA_W * (q - yr[k]);
                }
            }
            pad_cols(wrow(S.Y2.p, y), xo, X0 - n2, X1 + n2, W);
        }
        Ys = S.Y2.p;
    }

    /* chroma on the half grid */
    int hxa = 0, hya = 0;
    if (r.chroma) {
        hxa = r.txh.i0[(size_t)X0];
        const int hxb = r.txh.i1[(size_t)(X1 - 1)];
        hya = r.tyh.i0[(size_t)Y0];
        const int hyb = r.tyh.i1[(size_t)(Y1 - 1)];
        chroma_tile(r, S, X0, Y0, hxa, hxb, hya, hyb);
    }

    /* chroma stretched across: the horizontal step of the bilinear x2 first, as the prototype does */
    if (r.chroma)
        for (int hy = hya; hy <= r.tyh.i1[(size_t)(Y1 - 1)]; hy++)
            for (int c = 0; c < 2; c++)
                up2_row(S.qc[c].p + (size_t)(hy - hya) * VP_HS, hxa, S.hz[c].p + (size_t)(hy - hya) * (VP_TW + 16), X0,
                        X1, r.hw, r.txh);

    /* output rows */
    float *line = S.rowf.p;
    float *yrow = line, *vrow = line + L, *cbx = line + 2 * L, *crx = line + 3 * L;
    const float t0 = r.taps[0], t1 = r.taps[1], t2 = r.taps[2], t3 = r.taps[3], t4 = r.taps[4];
    for (int y = Y0; y < Y1; y++) {
        const uint8_t *src = px(y, X0);
        if (r.ypath) {
            const float *yr = wrow(const_cast<float *>(Ys), y) + (X0 - xo);
            if (r.sharpen) {
                const float *p0 = wrow(const_cast<float *>(Ys), clampi(y - 2, 0, H - 1)) + (X0 - 2 - xo);
                const float *p1 = wrow(const_cast<float *>(Ys), clampi(y - 1, 0, H - 1)) + (X0 - 2 - xo);
                const float *p2 = wrow(const_cast<float *>(Ys), y) + (X0 - 2 - xo);
                const float *p3 = wrow(const_cast<float *>(Ys), clampi(y + 1, 0, H - 1)) + (X0 - 2 - xo);
                const float *p4 = wrow(const_cast<float *>(Ys), clampi(y + 2, 0, H - 1)) + (X0 - 2 - xo);
                for (int k = 0; k < bw + 4; k++) {
                    float v = t0 * p0[k];
                    v += t1 * p1[k];
                    v += t2 * p2[k];
                    v += t3 * p3[k];
                    v += t4 * p4[k];
                    vrow[k] = v;
                }
                const float core = r.core;
                for (int x = 0; x < bw; x++) {
                    float bl = t0 * vrow[x];
                    bl += t1 * vrow[x + 1];
                    bl += t2 * vrow[x + 2];
                    bl += t3 * vrow[x + 3];
                    bl += t4 * vrow[x + 4];
                    float d = yr[x] - bl;
                    d = (d * (d * d)) / (d * d + core + 1e-12f);
                    yrow[x] = yr[x] + VP_USM_AMOUNT * d;
                }
            } else {
                for (int x = 0; x < bw; x++) yrow[x] = yr[x];
            }
        } else {
            for (int x = 0; x < bw; x++)
                yrow[x] = luma_of((float)src[3 * x], (float)src[3 * x + 1], (float)src[3 * x + 2]);
        }
        if (r.chroma) {
            const int i0 = r.tyh.i0[(size_t)y] - hya, i1 = r.tyh.i1[(size_t)y] - hya;
            const float fy = r.tyh.f[(size_t)y], gy = 1.f - fy;
            const float *c0 = S.hz[0].p + (size_t)i0 * (VP_TW + 16), *c1 = S.hz[0].p + (size_t)i1 * (VP_TW + 16);
            const float *d0 = S.hz[1].p + (size_t)i0 * (VP_TW + 16), *d1 = S.hz[1].p + (size_t)i1 * (VP_TW + 16);
            for (int k = 0; k < bw; k++) {
                cbx[k] = c0[k] * gy + c1[k] * fy;
                crx[k] = d0[k] * gy + d1[k] * fy;
            }
        } else {
            for (int x = 0; x < bw; x++) {
                const float rr = (float)src[3 * x], gg = (float)src[3 * x + 1], bb = (float)src[3 * x + 2];
                cbx[x] = cb_of(rr, gg, bb);
                crx[x] = cr_of(rr, gg, bb);
            }
        }
        yuv_out(yrow, cbx, crx, r.rgb + (ptrdiff_t)y * r.stride + (ptrdiff_t)X0 * 3, bw);
    }
}

} // namespace

/* Runs the pass in place on a validated image; returns the s used. */
static float viewpass_run(uint8_t *rgb, ptrdiff_t stride, int W, int H, const crxfast_viewpass_params &p)
{
    Run r;
    r.rgb = rgb;
    r.stride = stride;
    r.W = W;
    r.H = H;
    r.chroma = (p.flags & CRXFAST_VIEWPASS_CHROMA) && W >= 4 && H >= 4;
    const bool luma_flag = (p.flags & CRXFAST_VIEWPASS_LUMA) != 0;
    r.sharpen = (p.flags & CRXFAST_VIEWPASS_SHARPEN) != 0;
    const bool measure = p.sigma < 0.f;
    const int threads = p.threads;
    const int nworkers = ic::resolve_threads(threads, 0);
    r.ring = (luma_flag || r.sharpen) ? VP_YPAD : (r.chroma ? 2 : 0);
    r.nx = (W + VP_TW - 1) / VP_TW;
    r.ny = (H + VP_TH - 1) / VP_TH;
    const int ntiles = r.nx * r.ny;
    if (r.chroma) {
        r.hw = W / 2;
        r.hh = H / 2;
        r.qw = r.hw / 2;
        r.qh = r.hh / 2;
        const size_t nq = (size_t)r.qw * (size_t)r.qh;
        r.gs.reset(nq);
        r.sb.reset(nq);
        r.sr.reset(nq);
        r.txq = Up2Axis(r.hw, r.qw);
        r.tyq = Up2Axis(r.hh, r.qh);
        r.txh = Up2Axis(W, r.hw);
        r.tyh = Up2Axis(H, r.hh);
    }
    if (r.ring > 0) {
        r.ringsz = (size_t)3 * ((size_t)2 * (size_t)r.ring * (size_t)(VP_TW + 2 * r.ring) +
                                (size_t)2 * (size_t)VP_TH * (size_t)r.ring);
        r.ringbuf.reset(r.ringsz * (size_t)ntiles);
    }
    const bool noise = measure && W >= 5 && H >= 5 && (H - 4 + VP_NOISE_STEP - 1) / VP_NOISE_STEP > 0;
    const int nrows = noise ? (H - 4 + VP_NOISE_STEP - 1) / VP_NOISE_STEP : 0, rowlen = W - 4;
    PoolBuf<float> res;
    std::vector<uint32_t> nhist_flat;
    if (noise) {
        res.reset((size_t)nrows * (size_t)rowlen);
        nhist_flat.assign((size_t)nworkers * VP_HN, 0);
    }

    if (r.chroma || r.ring > 0 || noise)
        ic::parallel_for(threads, ntiles, [&](int t, int wi) {
            const int X0 = (t % r.nx) * VP_TW, Y0 = (t / r.nx) * VP_TH;
            const int X1 = std::min(W, X0 + VP_TW), Y1 = std::min(H, Y0 + VP_TH);
            if (r.ring > 0) ring_store(r, r.ringbuf.get() + (size_t)t * r.ringsz, X0, X1, Y0, Y1);
            if (r.chroma) { quarter_tile(r, X0, X1, Y0, Y1); }
            if (noise) {
                float T[3 * (VP_TW + 8)];
                noise_tile(r, res.get(), rowlen, T, nhist_flat.data() + (size_t)wi * VP_HN, X0, X1, Y0, Y1);
            }
        });

    /* 1. the noise scale */
    float s = p.sigma;
    if (measure) {
        s = noise ? noise_scale(res.get(), nrows, rowlen, threads, nworkers, nhist_flat.data()) : 0.f;
        if (p.sigma_cap > 0.f) s = std::min(s, p.sigma_cap);
    }
    if (p.flags == 0) return s;
    const float s_eff = std::max(s, VP_S_FLOOR);
    r.luma = luma_flag && s >= VP_LUMA_MIN_S;
    r.ypath = r.luma || r.sharpen;
    const float k = VP_CHROMA_EPS_K * s_eff;
    r.eps_c = k * k;
    r.cr = s < VP_CHROMA_R_SWITCH ? 1 : 2;
    r.eps_l = s * s;
    const float t = VP_USM_CORE * s_eff;
    r.core = t * t;
    gauss5(r.taps);
    res.reset();

    if (r.chroma) {
        const size_t nq = (size_t)r.qw * (size_t)r.qh;
        r.cq.reset(4 * nq);
        for (int c = 0; c < 2; c++) {
            r.pA[c] = r.cq.get() + (size_t)(2 * c) * nq;
            r.pB[c] = r.cq.get() + (size_t)(2 * c + 1) * nq;
        }
        const int nbands = (r.qh + VP_QBAND - 1) / VP_QBAND;
        ic::parallel_for(threads, nbands, [&](int bi, int) {
            if (!tl_vp_qscratch) {
                tl_vp_qscratch.reset(new QScratch(r.qw));
            } else {
                tl_vp_qscratch->init(r.qw);
            }
            const int y0 = bi * VP_QBAND;
            chroma_band(r, *tl_vp_qscratch, y0, std::min(r.qh, y0 + VP_QBAND));
        });
    }
    ic::parallel_for(threads, ntiles, [&](int ti, int) {
        if (!tl_vp_scratch) { tl_vp_scratch.reset(new Scratch()); }
        const int X0 = (ti % r.nx) * VP_TW, Y0 = (ti / r.nx) * VP_TH;
        const int X1 = std::min(W, X0 + VP_TW), Y1 = std::min(H, Y0 + VP_TH);
        tile_run(r, *tl_vp_scratch, r.ring > 0 ? r.ringbuf.get() + (size_t)ti * r.ringsz : nullptr, X0, X1, Y0, Y1);
    });

    return s;
}

} // namespace crx

extern "C" {

CRXFAST_API ic_status crxfast_viewpass(ic_image *rgb, const crxfast_viewpass_params *p, float *sigma_used)
{
    return crx_api([&]() -> ic_status {
        ic::require(rgb && rgb->data && p, "invalid argument");
        ic::require(rgb->pixel == IC_U8 && rgb->layout == IC_RGB8, "viewpass needs an IC_U8 IC_RGB8 image");
        ic::require(rgb->width > 0 && rgb->height > 0, "image size must be positive");
        ic::require(rgb->stride >= 3 * (ptrdiff_t)rgb->width, "image stride is smaller than a row");
        ic::require((p->flags & ~(CRXFAST_VIEWPASS_CHROMA | CRXFAST_VIEWPASS_LUMA | CRXFAST_VIEWPASS_SHARPEN)) == 0,
                    "unknown viewpass flag");
        const float s = crx::viewpass_run((uint8_t *)rgb->data, rgb->stride, rgb->width, rgb->height, *p);
        if (sigma_used) *sigma_used = s;
        return IC_OK;
    });
}

} // extern "C"

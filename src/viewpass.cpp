/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast viewpass.cpp - light denoise and sharpening pass on a finished RGB8 frame (crxfast_viewpass).
 *
 * A direct, plain version of the numpy prototype (viewpass.py of the Magpie notes): correctness first, written so
 * that each step is a function of a band of rows. Every stage reads its halo rows (clamped at the image edge, which
 * is what an edge-replicated filter sees) from whole planes that the previous stage finished, so a stage can later be
 * fused into tiles without changing a value. Float arithmetic follows the prototype's float32 operations in the same
 * order; box sums are accumulated in double like the prototype's cumulative sums.
 *
 * Stages (JPEG full-range BT.601 YCbCr, 8-bit units):
 *   1. noise scale s: robust high-pass estimate of Y when the caller gives none;
 *   2. planes: Y at full size, Y, Cb, Cr as 2 x 2 means (half grid);
 *   3. chroma: fast guided filter of the half-grid Cb and Cr, guide the half-grid Y, statistics on the 4 x 4 mean grid;
 *   4. luma: self-guided filter of Y (radius 1), blended with weight 0.25;
 *   5. output: cored unsharp mask of Y, Cb and Cr upsampled bilinearly to the full size, convert back to RGB8 in place.
 *
 * Distributed under the GNU Lesser General Public License version 2.1 only (see LICENSE and NOTICE.md).
 */
#include "internal.h"

#include <cmath>

namespace crx {

namespace {

const int VP_BAND = 64;            /* rows per task: even, so a band holds whole 2 x 2 blocks */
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

/* One float plane, row-major, no padding. */
struct Plane {
    int w = 0, h = 0;
    std::vector<float> v;
    Plane() = default;
    Plane(int w_, int h_) : w(w_), h(h_), v((size_t)w_ * (size_t)h_) {}
    float *row(int y) { return v.data() + (size_t)y * (size_t)w; }
    const float *row(int y) const { return v.data() + (size_t)y * (size_t)w; }
};

static CRX_INLINE int clampi(int i, int lo, int hi) { return i < lo ? lo : (i > hi ? hi : i); }

/* Runs f(y0, y1) over bands of VP_BAND rows of a plane of h rows. */
template <class F> static void par_rows(int threads, int h, F &&f)
{
    const int bands = (h + VP_BAND - 1) / VP_BAND;
    ic::parallel_for(threads, bands, [&](int i, int) { f(i * VP_BAND, std::min(h, (i + 1) * VP_BAND)); });
}

/* Colour conversion, the float32 expressions of the prototype. */
static CRX_INLINE float luma_of(float r, float g, float b) { return 0.299f * r + 0.587f * g + 0.114f * b; }
static CRX_INLINE float cb_of(float r, float g, float b) { return -0.168736f * r - 0.331264f * g + 0.5f * b; }
static CRX_INLINE float cr_of(float r, float g, float b) { return 0.5f * r - 0.418688f * g - 0.081312f * b; }

static CRX_INLINE uint8_t to_u8(float v)
{
    v = std::min(std::max(v, 0.f), 255.f);
    return (uint8_t)std::nearbyint(v); /* round half to even, like numpy.rint */
}

/* ---------------------------------------------------------------- stage 1: noise scale */

/* Robust std of white-ish luma noise from Y: r = Y - mean of the 4 neighbours at distance 2, on every 8th row from
 * row 2, columns 2 .. w - 3, skipping centres at or below 8 and at or above 247 (clipped black and white);
 * s = 1.4826 MAD(r) / 1.118. Returns 0 when there is no sample. */
static float estimate_noise(const Plane &Y, int threads)
{
    const int w = Y.w, h = Y.h;
    if (w < 5 || h < 5) return 0.f;
    const int nrows = (h - 2 - 2 + VP_NOISE_STEP - 1) / VP_NOISE_STEP; /* rows 2, 10, ... below h - 2 */
    if (nrows <= 0) return 0.f;
    std::vector<std::vector<float>> part((size_t)nrows);
    ic::parallel_for(threads, nrows, [&](int i, int) {
        const int y = 2 + i * VP_NOISE_STEP;
        const float *up = Y.row(y - 2), *dn = Y.row(y + 2), *c = Y.row(y);
        std::vector<float> &out = part[(size_t)i];
        out.reserve((size_t)w);
        for (int x = 2; x < w - 2; x++) {
            if (!(c[x] > 8.f && c[x] < 247.f)) continue;
            const float nb = 0.25f * (up[x] + dn[x] + c[x - 2] + c[x + 2]);
            out.push_back(c[x] - nb);
        }
    });
    std::vector<float> r;
    for (const auto &p : part) r.insert(r.end(), p.begin(), p.end());
    if (r.empty()) return 0.f;
    auto median = [](std::vector<float> &v) {
        const size_t n = v.size(), m = n / 2;
        std::nth_element(v.begin(), v.begin() + (ptrdiff_t)m, v.end());
        const float hi = v[m];
        if (n & 1) return (double)hi;
        const float lo = *std::max_element(v.begin(), v.begin() + (ptrdiff_t)m);
        return 0.5 * ((double)lo + (double)hi);
    };
    const double med = median(r);
    for (float &x : r) x = (float)std::fabs((double)x - med);
    return (float)(VP_NOISE_FACTOR * median(r));
}

/* ---------------------------------------------------------------- stage 2/3: planes and the chroma filter */

/* 2 x 2 mean, an odd last row and column dropped: 0.25 ((a00 + a10) + a01) + a11. */
static Plane half_plane(const Plane &a, int threads)
{
    Plane o(a.w / 2, a.h / 2);
    par_rows(threads, o.h, [&](int y0, int y1) {
        for (int y = y0; y < y1; y++) {
            const float *r0 = a.row(2 * y), *r1 = a.row(2 * y + 1);
            float *d = o.row(y);
            for (int x = 0; x < o.w; x++) d[x] = 0.25f * (((r0[2 * x] + r1[2 * x]) + r0[2 * x + 1]) + r1[2 * x + 1]);
        }
    });
    return o;
}

/* Mean over a (2r + 1) x (2r + 1) window, edges replicated, summed in double. */
static Plane box_plane(const Plane &a, int r, int threads)
{
    Plane o(a.w, a.h);
    const double norm = (double)((2 * r + 1) * (2 * r + 1));
    par_rows(threads, a.h, [&](int y0, int y1) {
        const int nr = y1 - y0 + 2 * r;
        std::vector<double> hs((size_t)nr * (size_t)a.w); /* horizontal sums of the source rows y0 - r .. y1 + r - 1 */
        for (int k = 0; k < nr; k++) {
            const float *s = a.row(clampi(y0 - r + k, 0, a.h - 1));
            double *d = &hs[(size_t)k * (size_t)a.w];
            for (int x = 0; x < a.w; x++) {
                double t = 0;
                for (int j = -r; j <= r; j++) t += (double)s[clampi(x + j, 0, a.w - 1)];
                d[x] = t;
            }
        }
        for (int y = y0; y < y1; y++) {
            float *d = o.row(y);
            for (int x = 0; x < a.w; x++) {
                double t = 0;
                for (int j = 0; j <= 2 * r; j++) t += hs[(size_t)(y - y0 + j) * (size_t)a.w + (size_t)x];
                d[x] = (float)(t / norm);
            }
        }
    });
    return o;
}

/* Elementwise o = f(a, b) on two planes of one size. */
template <class F> static Plane zip(const Plane &a, const Plane &b, int threads, F f)
{
    Plane o(a.w, a.h);
    par_rows(threads, a.h, [&](int y0, int y1) {
        for (int y = y0; y < y1; y++) {
            const float *p = a.row(y), *q = b.row(y);
            float *d = o.row(y);
            for (int x = 0; x < a.w; x++) d[x] = f(p[x], q[x]);
        }
    });
    return o;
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

/* One output pixel of the bilinear upsample from row pointers r0, r1 (input rows of the pixel) and column taps. */
static CRX_INLINE float up2_at(const float *r0, const float *r1, const Up2Axis &X, int x, float fy)
{
    const float fx = X.f[(size_t)x];
    const int a = X.i0[(size_t)x], b = X.i1[(size_t)x];
    const float top = r0[a] * (1.f - fx) + r0[b] * fx;
    const float bot = r1[a] * (1.f - fx) + r1[b] * fx;
    return top * (1.f - fy) + bot * fy;
}

/* Bilinear x2 upsample of a to w x h. */
static Plane up2_plane(const Plane &a, int w, int h, int threads)
{
    Plane o(w, h);
    const Up2Axis X(w, a.w), Yx(h, a.h);
    par_rows(threads, h, [&](int y0, int y1) {
        for (int y = y0; y < y1; y++) {
            const float *r0 = a.row(Yx.i0[(size_t)y]), *r1 = a.row(Yx.i1[(size_t)y]);
            float *d = o.row(y);
            for (int x = 0; x < w; x++) d[x] = up2_at(r0, r1, X, x, Yx.f[(size_t)y]);
        }
    });
    return o;
}

/* Fast guided filter (He and Sun 2015) of the half-grid planes cbh and crh with the half-grid guide yh: the box
 * statistics and the coefficients a, b on the 4 x 4 mean grid with radius r, a and b upsampled to the half grid,
 * q = A yh + B. The guide statistics are shared by the two channels. Outputs replace cbh and crh. */
static void chroma_filter(const Plane &yh, Plane &cbh, Plane &crh, int r, float eps, int threads)
{
    const Plane gs = half_plane(yh, threads);
    const Plane mI = box_plane(gs, r, threads);
    const Plane var = zip(box_plane(zip(gs, gs, threads, [](float p, float q) { return p * q; }), r, threads),
                          zip(mI, mI, threads, [](float p, float q) { return p * q; }), threads,
                          [](float p, float q) { return p - q; });
    for (Plane *c : {&cbh, &crh}) {
        const Plane ss = half_plane(*c, threads);
        const Plane mp = box_plane(ss, r, threads);
        const Plane cov = zip(box_plane(zip(gs, ss, threads, [](float p, float q) { return p * q; }), r, threads),
                              zip(mI, mp, threads, [](float p, float q) { return p * q; }), threads,
                              [](float p, float q) { return p - q; });
        const Plane a = zip(cov, var, threads, [eps](float cv, float vr) { return cv / (vr + eps); });
        const Plane b = zip(mp, zip(a, mI, threads, [](float p, float q) { return p * q; }), threads,
                            [](float p, float q) { return p - q; });
        const Plane A = up2_plane(box_plane(a, r, threads), yh.w, yh.h, threads);
        const Plane B = up2_plane(box_plane(b, r, threads), yh.w, yh.h, threads);
        Plane q(yh.w, yh.h);
        par_rows(threads, yh.h, [&](int y0, int y1) {
            for (int y = y0; y < y1; y++)
                for (int x = 0; x < yh.w; x++) q.row(y)[x] = A.row(y)[x] * yh.row(y)[x] + B.row(y)[x];
        });
        *c = std::move(q);
    }
}

/* ---------------------------------------------------------------- stage 4: luma noise reduction */

/* Self-guided filter of Y (guide = source, radius 1, eps), y' = y + w (q - y), for the rows [y0, y1) of Y into Yo.
 * Reads Y rows y0 - 2 .. y1 + 1 (clamped): the first 3 x 3 box needs one halo row, the second one more. */
static void luma_band(const Plane &Y, Plane &Yo, int y0, int y1, float eps)
{
    const int W = Y.w, H = Y.h, nr = y1 - y0 + 2;
    std::vector<float> A((size_t)nr * (size_t)W), B((size_t)nr * (size_t)W);
    std::vector<double> s1((size_t)W), s2((size_t)W);
    /* a and b of the rows y0 - 1 .. y1 (clamped) */
    for (int k = 0; k < nr; k++) {
        const int yy = clampi(y0 - 1 + k, 0, H - 1);
        for (int x = 0; x < W; x++) {
            double t1 = 0, t2 = 0;
            for (int j = -1; j <= 1; j++) {
                const float v = Y.row(clampi(yy + j, 0, H - 1))[x];
                t1 += (double)v;
                t2 += (double)(v * v);
            }
            s1[(size_t)x] = t1;
            s2[(size_t)x] = t2;
        }
        float *a = &A[(size_t)k * (size_t)W], *b = &B[(size_t)k * (size_t)W];
        for (int x = 0; x < W; x++) {
            double t1 = 0, t2 = 0;
            for (int j = -1; j <= 1; j++) {
                const int xx = clampi(x + j, 0, W - 1);
                t1 += s1[(size_t)xx];
                t2 += s2[(size_t)xx];
            }
            const float mI = (float)(t1 / 9.0), m2 = (float)(t2 / 9.0);
            const float var = m2 - mI * mI; /* cov of the guide with itself */
            const float av = var / (var + eps);
            a[x] = av;
            b[x] = mI - av * mI;
        }
    }
    for (int y = y0; y < y1; y++) {
        const float *yr = Y.row(y);
        float *o = Yo.row(y);
        for (int x = 0; x < W; x++) {
            double ta = 0, tb = 0;
            for (int i = 0; i < 3; i++)
                for (int j = -1; j <= 1; j++) {
                    const int xx = clampi(x + j, 0, W - 1);
                    ta += (double)A[(size_t)(y - y0 + i) * (size_t)W + (size_t)xx];
                    tb += (double)B[(size_t)(y - y0 + i) * (size_t)W + (size_t)xx];
                }
            const float q = (float)(ta / 9.0) * yr[x] + (float)(tb / 9.0);
            o[x] = yr[x] + VP_LUMA_W * (q - yr[x]);
        }
    }
}

/* ---------------------------------------------------------------- stage 5: sharpen and write the output */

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

/* Everything the output stage reads. */
struct OutCtx {
    uint8_t *rgb;
    ptrdiff_t stride;
    int W, H;
    const Plane *Y; /* luma to sharpen or write; NULL = from the input pixel */
    bool sharpen;
    float core; /* (2 s)^2 */
    const Plane *cbh, *crh; /* half-grid chroma to upsample; NULL = from the input pixel */
    Up2Axis *ax, *ay; /* taps of the full-size upsample from the half grid */
    float taps[5];
};

/* Output rows [y0, y1): Y' (cored unsharp mask of Y when sharpen), Cb and Cr upsampled or from the pixel, to RGB8. */
static void out_band(const OutCtx &C, int y0, int y1)
{
    const int W = C.W, H = C.H;
    std::vector<float> yrow((size_t)W), vrow((size_t)W);
    for (int y = y0; y < y1; y++) {
        uint8_t *px = C.rgb + (ptrdiff_t)y * C.stride;
        if (C.Y) {
            const float *yr = C.Y->row(y);
            if (C.sharpen) {
                const float *p[5];
                for (int i = 0; i < 5; i++) p[i] = C.Y->row(clampi(y - 2 + i, 0, H - 1));
                for (int x = 0; x < W; x++) {
                    float v = 0.f;
                    for (int i = 0; i < 5; i++) v += C.taps[i] * p[i][x];
                    vrow[(size_t)x] = v;
                }
                for (int x = 0; x < W; x++) {
                    float bl = 0.f;
                    for (int i = 0; i < 5; i++) bl += C.taps[i] * vrow[(size_t)clampi(x - 2 + i, 0, W - 1)];
                    float d = yr[x] - bl;
                    d = (d * (d * d)) / (d * d + C.core + 1e-12f);
                    yrow[(size_t)x] = yr[x] + VP_USM_AMOUNT * d;
                }
            } else {
                for (int x = 0; x < W; x++) yrow[(size_t)x] = yr[x];
            }
        }
        const float *c0b = nullptr, *c1b = nullptr, *c0r = nullptr, *c1r = nullptr;
        float fy = 0.f;
        if (C.cbh) {
            c0b = C.cbh->row(C.ay->i0[(size_t)y]);
            c1b = C.cbh->row(C.ay->i1[(size_t)y]);
            c0r = C.crh->row(C.ay->i0[(size_t)y]);
            c1r = C.crh->row(C.ay->i1[(size_t)y]);
            fy = C.ay->f[(size_t)y];
        }
        for (int x = 0; x < W; x++, px += 3) {
            const float r = (float)px[0], g = (float)px[1], b = (float)px[2];
            const float yv = C.Y ? yrow[(size_t)x] : luma_of(r, g, b);
            const float cb = C.cbh ? up2_at(c0b, c1b, *C.ax, x, fy) : cb_of(r, g, b);
            const float cr = C.cbh ? up2_at(c0r, c1r, *C.ax, x, fy) : cr_of(r, g, b);
            px[0] = to_u8(yv + 1.402f * cr);
            px[1] = to_u8(yv - 0.344136f * cb - 0.714136f * cr);
            px[2] = to_u8(yv + 1.772f * cb);
        }
    }
}

} // namespace

/* Runs the pass in place on a validated image; returns the s used. */
static float viewpass_run(uint8_t *rgb, ptrdiff_t stride, int W, int H, const crxfast_viewpass_params &p)
{
    const bool chroma = (p.flags & CRXFAST_VIEWPASS_CHROMA) && W >= 4 && H >= 4;
    bool luma = (p.flags & CRXFAST_VIEWPASS_LUMA) != 0;
    const bool sharpen = (p.flags & CRXFAST_VIEWPASS_SHARPEN) != 0;
    const bool measure = p.sigma < 0.f;
    const int threads = p.threads;

    /* Y at full size when it is read by more than the output stage (noise estimate, luma filter, unsharp mask);
     * the 2 x 2 mean planes of Y, Cb, Cr for the chroma filter, built in the same pass */
    const bool need_y = measure || luma || sharpen;
    Plane Y, yh, cbh, crh;
    if (need_y) Y = Plane(W, H);
    if (chroma) {
        yh = Plane(W / 2, H / 2);
        cbh = Plane(W / 2, H / 2);
        crh = Plane(W / 2, H / 2);
    }
    par_rows(threads, H, [&](int y0, int y1) {
        if (need_y)
            for (int y = y0; y < y1; y++) {
                const uint8_t *px = rgb + (ptrdiff_t)y * stride;
                float *d = Y.row(y);
                for (int x = 0; x < W; x++)
                    d[x] = luma_of((float)px[3 * x], (float)px[3 * x + 1], (float)px[3 * x + 2]);
            }
        if (chroma)
            for (int hy = y0 / 2; hy < std::min(H / 2, (y1 + 1) / 2); hy++) {
                const uint8_t *r0 = rgb + (ptrdiff_t)(2 * hy) * stride, *r1 = r0 + stride;
                for (int hx = 0; hx < W / 2; hx++) {
                    float v[3][4]; /* Y, Cb, Cr of the pixels 00, 10, 01, 11 (row, column) */
                    const uint8_t *q[4] = {r0 + 6 * hx, r1 + 6 * hx, r0 + 6 * hx + 3, r1 + 6 * hx + 3};
                    for (int k = 0; k < 4; k++) {
                        const float r = (float)q[k][0], g = (float)q[k][1], b = (float)q[k][2];
                        v[0][k] = luma_of(r, g, b);
                        v[1][k] = cb_of(r, g, b);
                        v[2][k] = cr_of(r, g, b);
                    }
                    yh.row(hy)[hx] = 0.25f * (((v[0][0] + v[0][1]) + v[0][2]) + v[0][3]);
                    cbh.row(hy)[hx] = 0.25f * (((v[1][0] + v[1][1]) + v[1][2]) + v[1][3]);
                    crh.row(hy)[hx] = 0.25f * (((v[2][0] + v[2][1]) + v[2][2]) + v[2][3]);
                }
            }
    });

    /* 1. the noise scale */
    float s = p.sigma;
    if (measure) {
        s = estimate_noise(Y, threads);
        if (p.sigma_cap > 0.f) s = std::min(s, p.sigma_cap);
    }
    if (p.flags == 0) return s;
    const float s_eff = std::max(s, VP_S_FLOOR);
    luma = luma && s >= VP_LUMA_MIN_S;

    /* 3. chroma */
    if (chroma) {
        const float k = VP_CHROMA_EPS_K * s_eff;
        chroma_filter(yh, cbh, crh, s < VP_CHROMA_R_SWITCH ? 1 : 2, k * k, threads);
    }

    /* 4. luma noise reduction into Y2 (Y itself when off) */
    Plane Y2;
    if (luma) {
        Y2 = Plane(W, H);
        const float eps = s * s;
        par_rows(threads, H, [&](int y0, int y1) { luma_band(Y, Y2, y0, y1, eps); });
    }

    /* 5. output */
    OutCtx C;
    C.rgb = rgb;
    C.stride = stride;
    C.W = W;
    C.H = H;
    C.Y = luma ? &Y2 : (need_y ? &Y : nullptr);
    C.sharpen = sharpen;
    const float t = VP_USM_CORE * s_eff;
    C.core = t * t;
    gauss5(C.taps);
    Up2Axis ax(chroma ? W : 0, chroma ? W / 2 : 1), ay(chroma ? H : 0, chroma ? H / 2 : 1);
    C.cbh = chroma ? &cbh : nullptr;
    C.crh = chroma ? &crh : nullptr;
    C.ax = &ax;
    C.ay = &ay;
    par_rows(threads, H, [&](int y0, int y1) { out_band(C, y0, y1); });
    return s;
}

} // namespace crx

extern "C" {

CRXFAST_API ic_status crxfast_viewpass(ic_image *rgb, const crxfast_viewpass_params *p, float *sigma_used)
{
    return ic::api_guard([&]() -> ic_status {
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

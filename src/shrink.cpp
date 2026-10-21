/* SPDX-License-Identifier: LGPL-2.1-only */
/* shrink.cpp - noise-model shrink of the finest wavelet level of a decoded Bayer mosaic (crxfast_shrink_hf).
 *
 * The CRX transform is the reversible LeGall 5/3 lifting wavelet. One level of it on a CRX plane (the half-resolution
 * samples of one Bayer colour) gives LL and three high bands. This file runs that level in floating point on the
 * decoded samples, scales the high bands by a local Wiener gain from the noise model, and inverts it. The float
 * transform of a decoded plane is not the codec's integer transform (the lifting steps round); the difference is the
 * integer rounding of the codec, 0.35 DN rms, which the shrink leaves where it stands.
 *
 * Equivalent filters: low (-1/8, 1/4, 3/4, 1/4, -1/8), high (-1/2, 1, -1/2). Lifting, with symmetric extension at the
 * end of a line and the first high sample reused on the left:
 *     d[i] = odd[i] - (even[i] + even[i + 1]) / 2          s[i] = even[i] + (d[i - 1] + d[i]) / 4
 * The numpy reference is the shrink of the shrink-box study (dwt53, shrink_l0 of its prototype). */
#include "internal.h"

#include <cmath>

namespace crx {
namespace {

/* white-noise variance gain of the analysis filters: sum of squared taps */
const float LOW_GAIN2 = 0.71875f;
const float HIGH_GAIN2 = 1.5f;
const float E_FLOOR = 1e-9f; /* E below this counts as 0 (the gain is then 0) */

/* sensor phase (row, column) of CRX plane p per cfa_layout; the same table as plane.cpp writeLine */
const int PLANE_PHASE[4][4][2] = {
    /* cfa 0: R G / G B */ {{0, 0}, {0, 1}, {1, 0}, {1, 1}},
    /* cfa 1: G R / B G */ {{0, 1}, {0, 0}, {1, 1}, {1, 0}},
    /* cfa 2: G B / R G */ {{1, 0}, {1, 1}, {0, 0}, {0, 1}},
    /* cfa 3: B G / G R */ {{1, 1}, {1, 0}, {0, 1}, {0, 0}},
};

/* One analysis step along x of every row of src (rows x w, w even): lo and hi are rows x w / 2. */
void fwd_x(const float *src, int rows, int w, float *lo, float *hi)
{
    const int n = w / 2;
    for (int y = 0; y < rows; y++) {
        const float *r = src + (size_t)y * w;
        float *s = lo + (size_t)y * n, *d = hi + (size_t)y * n;
        for (int i = 0; i < n; i++) {
            const float e = r[2 * i], er = i + 1 < n ? r[2 * i + 2] : e;
            d[i] = r[2 * i + 1] - 0.5f * (e + er);
        }
        for (int i = 0; i < n; i++) s[i] = r[2 * i] + 0.25f * ((i ? d[i - 1] : d[0]) + d[i]);
    }
}

/* Inverse of fwd_x: lo and hi are rows x n, dst is rows x 2n. */
void inv_x(const float *lo, const float *hi, int rows, int n, float *dst)
{
    for (int y = 0; y < rows; y++) {
        const float *s = lo + (size_t)y * n, *d = hi + (size_t)y * n;
        float *r = dst + (size_t)y * 2 * n;
        for (int i = 0; i < n; i++) r[2 * i] = s[i] - 0.25f * ((i ? d[i - 1] : d[0]) + d[i]);
        for (int i = 0; i < n; i++) {
            const float e = r[2 * i], er = i + 1 < n ? r[2 * i + 2] : e;
            r[2 * i + 1] = d[i] + 0.5f * (e + er);
        }
    }
}

/* One analysis step along y of src (h x n, h even): lo and hi are h / 2 x n. */
void fwd_y(const float *src, int h, int n, float *lo, float *hi)
{
    const int m = h / 2;
    for (int j = 0; j < m; j++) {
        const float *e = src + (size_t)2 * j * n, *o = e + n;
        const float *er = j + 1 < m ? e + (size_t)2 * n : e;
        float *d = hi + (size_t)j * n;
        for (int x = 0; x < n; x++) d[x] = o[x] - 0.5f * (e[x] + er[x]);
    }
    for (int j = 0; j < m; j++) {
        const float *e = src + (size_t)2 * j * n;
        const float *dl = hi + (size_t)(j ? j - 1 : 0) * n, *d = hi + (size_t)j * n;
        float *s = lo + (size_t)j * n;
        for (int x = 0; x < n; x++) s[x] = e[x] + 0.25f * (dl[x] + d[x]);
    }
}

/* Inverse of fwd_y: lo and hi are m x n, dst is 2m x n. */
void inv_y(const float *lo, const float *hi, int m, int n, float *dst)
{
    for (int j = 0; j < m; j++) {
        const float *dl = hi + (size_t)(j ? j - 1 : 0) * n, *d = hi + (size_t)j * n, *s = lo + (size_t)j * n;
        float *e = dst + (size_t)2 * j * n;
        for (int x = 0; x < n; x++) e[x] = s[x] - 0.25f * (dl[x] + d[x]);
    }
    for (int j = 0; j < m; j++) {
        const float *d = hi + (size_t)j * n, *e = dst + (size_t)2 * j * n;
        const float *er = j + 1 < m ? e + (size_t)2 * n : e;
        float *o = dst + (size_t)(2 * j + 1) * n;
        for (int x = 0; x < n; x++) o[x] = d[x] + 0.5f * (e[x] + er[x]);
    }
}

/* Scales the band d (h x w) by the local Wiener gain; ll is the LL band, same shape. t1 and t2 are scratch of the same
 * size. gain2 is the white-noise variance gain of the band. */
void shrink_band(float *d, const float *ll, int h, int w, float black, float slope, float read_var, float k,
                 float gain2, float *t1, float *t2)
{
    const size_t N = (size_t)h * w;
    for (size_t i = 0; i < N; i++) t1[i] = d[i] * d[i];
    /* 3 x 3 mean with edge replication: three-sum along x (t1 -> t2), then along y */
    for (int y = 0; y < h; y++) {
        const float *a = t1 + (size_t)y * w;
        float *b = t2 + (size_t)y * w;
        if (w >= 2) {
            b[0] = (a[0] + a[0]) + a[1];
            for (int x = 1; x < w - 1; x++) b[x] = (a[x - 1] + a[x]) + a[x + 1];
            b[w - 1] = (a[w - 2] + a[w - 1]) + a[w - 1];
        } else if (w == 1) {
            b[0] = (a[0] + a[0]) + a[0];
        }
    }
    for (int y = 0; y < h; y++) {
        const float *u = t2 + (size_t)(y > 0 ? y - 1 : 0) * w, *c = t2 + (size_t)y * w;
        const float *l = t2 + (size_t)(y + 1 < h ? y + 1 : h - 1) * w;
        float *e = t1 + (size_t)y * w;
        for (int x = 0; x < w; x++) e[x] = ((u[x] + c[x]) + l[x]) * (1.0f / 9.0f);
    }
    for (size_t i = 0; i < N; i++) {
        const float m = ll[i] > black ? ll[i] - black : 0.0f;
        const float v = slope * m + read_var;
        const float e = t1[i] > E_FLOOR ? t1[i] : E_FLOOR;
        float g = 1.0f - k * v * gain2 / e;
        g = g < 0.0f ? 0.0f : (g > 1.0f ? 1.0f : g);
        d[i] *= g;
    }
}

/* Thread-local scratch buffer for shrink_plane to eliminate all per-invocation heap allocations */
struct ShrinkScratch {
    std::vector<float> buf;
};
static thread_local ShrinkScratch tl_shrink_scratch;

/* One plane: gathers the used samples (rows r0.., columns c0.. of the plane that starts at pixel (oy, ox) of the mosaic,
 * count hp x wp, both even) from in, shrinks them, scatters the result to out. */
void shrink_plane(const uint16_t *in, ptrdiff_t istride, uint16_t *out, ptrdiff_t ostride, int oy, int ox, int r0,
                  int c0, int hp, int wp, float black, float slope, float read_var, float k)
{
    const int hh = hp / 2, wh = wp / 2;
    const size_t NP = (size_t)hp * wp, NB = (size_t)hh * wh, NH = (size_t)hp * wh;
    const size_t needed = NP + 2 * NH + 6 * NB;
    if (tl_shrink_scratch.buf.size() < needed) { tl_shrink_scratch.buf.resize(needed); }
    float *P = tl_shrink_scratch.buf.data();
    float *lo = P + NP;
    float *hi = lo + NH;
    float *ll = hi + NH;
    float *lh = ll + NB;
    float *hl = lh + NB;
    float *hx = hl + NB;
    float *t1 = hx + NB;
    float *t2 = t1 + NB;

    for (int j = 0; j < hp; j++) {
        const uint16_t *s = in + (ptrdiff_t)(oy + 2 * (r0 + j)) * istride + ox + 2 * c0;
        float *d = P + (size_t)j * wp;
        for (int i = 0; i < wp; i++) d[i] = (float)s[2 * i];
    }
    fwd_x(P, hp, wp, lo, hi);
    fwd_y(lo, hp, wh, ll, lh);
    fwd_y(hi, hp, wh, hl, hx); /* hl: high along x, low along y; hx: high along both */
    const float g_hl = HIGH_GAIN2 * LOW_GAIN2, g_hh = HIGH_GAIN2 * HIGH_GAIN2;
    shrink_band(hl, ll, hh, wh, black, slope, read_var, k, g_hl, t1, t2);
    shrink_band(lh, ll, hh, wh, black, slope, read_var, k, g_hl, t1, t2);
    shrink_band(hx, ll, hh, wh, black, slope, read_var, k, g_hh, t1, t2);
    inv_y(ll, lh, hh, wh, lo);
    inv_y(hl, hx, hh, wh, hi);
    inv_x(lo, hi, hp, wh, P);
    for (int j = 0; j < hp; j++) {
        uint16_t *d = out + (ptrdiff_t)(oy + 2 * (r0 + j)) * ostride + ox + 2 * c0;
        const float *s = P + (size_t)j * wp;
        for (int i = 0; i < wp; i++) {
            const float v = std::nearbyintf(s[i]);
            d[2 * i] = (uint16_t)(v < 0.0f ? 0.0f : (v > 65535.0f ? 65535.0f : v));
        }
    }
}

} // namespace

/* see crxfast_shrink_hf in crxfast.h */
void shrink_mosaic(const ic_image *in, const crxfast_shrink_params &p, ic_image *out)
{
    ic::ImageView<const uint16_t> vi = ic::ImageView<const uint16_t>::from(in, IC_CFA_RGGB);
    ic::ImageView<uint16_t> vo = ic::ImageView<uint16_t>::from(out, IC_CFA_RGGB);
    ic::require(vo.width >= vi.width && vo.height >= vi.height, "output image is smaller than the input");
    ic::require(p.version == CRXFAST_SHRINK_PARAMS_VERSION, "unsupported crxfast_shrink_params version");
    ic::require(p.cfa_layout >= 0 && p.cfa_layout <= 3, "cfa_layout must be 0 to 3");
    ic::require(p.origin_x >= 0 && p.origin_y >= 0, "mosaic origin must not be negative");
    ic::require(p.slope >= 0.f && p.strength >= 0.f && std::isfinite(p.slope) && std::isfinite(p.strength),
                "slope and strength must be finite and not negative");
    for (int q = 0; q < 4; q++)
        ic::require(std::isfinite(p.black[q]) && std::isfinite(p.read_var[q]) && p.read_var[q] >= 0.f,
                    "black levels must be finite and read variances finite and not negative");
    if (vo.data != vi.data) {
        for (int y = 0; y < vi.height; y++) memcpy(vo.row(y), vi.row(y), (size_t)vi.width * sizeof(uint16_t));
    }
    struct Job {
        int oy, ox, r0, c0, hp, wp;
    };
    Job jobs[4];
    int active[4], n_active = 0;
    for (int q = 0; q < 4; q++) {
        const int dy = PLANE_PHASE[p.cfa_layout][q][0], dx = PLANE_PHASE[p.cfa_layout][q][1];
        Job &j = jobs[q];
        j.oy = (dy - p.origin_y) & 1;
        j.ox = (dx - p.origin_x) & 1;
        /* global plane row / column of the first sample of this plane in the mosaic; its parity places the 5/3 pairs */
        const int gy = (p.origin_y + j.oy - dy) / 2, gx = (p.origin_x + j.ox - dx) / 2;
        j.r0 = gy & 1;
        j.c0 = gx & 1;
        const int nr = vi.height > j.oy ? (vi.height - j.oy + 1) / 2 : 0,
                  nc = vi.width > j.ox ? (vi.width - j.ox + 1) / 2 : 0;
        j.hp = nr > j.r0 ? ((nr - j.r0) / 2) * 2 : 0;
        j.wp = nc > j.c0 ? ((nc - j.c0) / 2) * 2 : 0;
        if (j.hp >= 2 && j.wp >= 2) active[n_active++] = q;
    }
    /* planes are disjoint pixels, so an in-place run is safe: a plane reads all of its samples before it writes */
    ic::parallel_for(p.threads, n_active, [&](int t, int) {
        const int q = active[t];
        const Job &j = jobs[q];
        shrink_plane(vi.data, vi.stride, vo.data, vo.stride, j.oy, j.ox, j.r0, j.c0, j.hp, j.wp, p.black[q], p.slope,
                     p.read_var[q], p.strength);
    });
}

} // namespace crx

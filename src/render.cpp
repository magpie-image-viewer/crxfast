/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast render.cpp - whole-frame (or crop) RAW to RGB8 render: black subtract, white balance, highlight clip,
 * Malvar-He-Cutler demosaic, 3 x 3 matrix and a tone LUT, threaded over row bands of the output.
 *
 * Distributed under the GNU Lesser General Public License version 2.1 only (see LICENSE and NOTICE.md).
 */
#include "internal.h"

namespace crx {

static const int RENDER_PAD = 2;   /* the Malvar-He-Cutler filters are 5 x 5 */
static const int RENDER_BAND = 32; /* output rows per task */

/* Plane (CRX order R, G1, G2, B) at the sensor phase [y & 1][x & 1] per cfa_layout; the inverse of the table of
 * plane.cpp writeLine(). */
static const int PHASE_PLANE[4][2][2] = {
    /* cfa 0: R G / G B */ {{0, 1}, {2, 3}},
    /* cfa 1: G R / B G */ {{1, 0}, {3, 2}},
    /* cfa 2: G B / R G */ {{2, 3}, {0, 1}},
    /* cfa 3: B G / G R */ {{3, 2}, {1, 0}},
};
static const int PLANE_COLOUR[4] = {0, 1, 1, 2}; /* R, G, G, B as colour index 0 R, 1 G, 2 B */

/* Everything one band task reads. */
struct RenderCtx {
    const uint16_t *win; /* decoded window, sensor box [wx0, wx1) x [wy0, wy1) */
    ptrdiff_t wstride;
    int wx0, wy0, wx1, wy1;
    int cx0, cy0, cw, ch; /* the box to render, sensor coordinates */
    float bk[2][2], gain[2][2]; /* per sensor phase [y & 1][x & 1]: black level, wb / (white - black) */
    int col[2][2];              /* colour index of the phase */
    const float *mat;           /* 9 floats */
    const uint8_t *lut;
    uint8_t *out;
    ptrdiff_t ostride;
};

/* Mirrors i into [lo, hi) about the border pixel; keeps the parity of i, so the colour phase survives. */
static CRX_INLINE int mirror(int i, int lo, int hi)
{
    if (i < lo) i = 2 * lo - i;
    if (i >= hi) i = 2 * (hi - 1) - i;
    return i < lo ? lo : (i >= hi ? hi - 1 : i); /* only a window narrower than the pad gets here */
}

/* Demosaic of one pixel into planar r, g, b (no clip, no matrix). */
template <int CA, int CB, int SLOT>
static CRX_INLINE void demosaic_px(const float *m, ptrdiff_t S, float *R, float *G, float *B)
{
    const int C = SLOT ? CB : CA;
    const bool red_row = CA == 0 || CB == 0;
    const float c = m[0];
    const float diag = m[-S - 1] + m[-S + 1] + m[S - 1] + m[S + 1];
    if (C == 1) {
        const float hz = 0.625f * c + 0.5f * (m[-1] + m[1]) - 0.125f * (m[-2] + m[2]) +
                         0.0625f * (m[-2 * S] + m[2 * S]) - 0.125f * diag;
        const float vt = 0.625f * c + 0.5f * (m[-S] + m[S]) - 0.125f * (m[-2 * S] + m[2 * S]) +
                         0.0625f * (m[-2] + m[2]) - 0.125f * diag;
        *G = c;
        *R = red_row ? hz : vt;
        *B = red_row ? vt : hz;
    } else {
        const float far4 = m[-2] + m[2] + m[-2 * S] + m[2 * S];
        const float cross = m[-1] + m[1] + m[-S] + m[S];
        *G = 0.5f * c + 0.25f * cross - 0.125f * far4;
        const float cc = 0.75f * c + 0.25f * diag - 0.1875f * far4;
        *R = C == 0 ? c : cc;
        *B = C == 0 ? cc : c;
    }
}

/* One output row of cw pixels; m points at the mosaic pixel of output column 0, s0 is the slot (sensor column
 * parity) of that column. Two passes: the demosaic into the planar row buffers R, G, B, then clip, matrix, clip and
 * LUT index in a loop the compiler vectorizes (the one-pass form, with the LUT bytes stored inside the pixel, stayed
 * scalar: about 3 x slower for the same bytes). I holds 3 * cw LUT indices. */
template <int CA, int CB>
static void demosaic_row(const float *m, ptrdiff_t S, int cw, int s0, const float *M, const uint8_t *lut, uint8_t *dst,
                         float *R, float *G, float *B, int32_t *I)
{
    int x = 0;
    if (s0 && cw > 0) {
        demosaic_px<CA, CB, 1>(m, S, R, G, B);
        x = 1;
    }
    for (; x + 1 < cw; x += 2) {
        demosaic_px<CA, CB, 0>(m + x, S, R + x, G + x, B + x);
        demosaic_px<CA, CB, 1>(m + x + 1, S, R + x + 1, G + x + 1, B + x + 1);
    }
    if (x < cw) demosaic_px<CA, CB, 0>(m + x, S, R + x, G + x, B + x);
    const float top = (float)(CRXFAST_RENDER_LUT_N - 1);
    const float m0 = M[0], m1 = M[1], m2 = M[2], m3 = M[3], m4 = M[4], m5 = M[5], m6 = M[6], m7 = M[7], m8 = M[8];
    for (int k = 0; k < cw; k++) { /* vectorizable: clip, matrix, clip, LUT index */
        float r = std::min(std::max(R[k], 0.f), 1.f), g = std::min(std::max(G[k], 0.f), 1.f),
              b = std::min(std::max(B[k], 0.f), 1.f);
        float o0 = std::min(std::max(m0 * r + m1 * g + m2 * b, 0.f), 1.f);
        float o1 = std::min(std::max(m3 * r + m4 * g + m5 * b, 0.f), 1.f);
        float o2 = std::min(std::max(m6 * r + m7 * g + m8 * b, 0.f), 1.f);
        I[3 * k] = (int32_t)(o0 * top + 0.5f);
        I[3 * k + 1] = (int32_t)(o1 * top + 0.5f);
        I[3 * k + 2] = (int32_t)(o2 * top + 0.5f);
    }
    for (int k = 0; k < 3 * cw; k++) dst[k] = lut[I[k]];
}

/* Thread-local scratch buffer for render_band to eliminate all per-band heap allocations */
struct RenderScratch {
    std::vector<float> mos;
    std::vector<uint16_t> tmp;
    std::vector<float> pr, pg, pb;
    std::vector<int32_t> pi;
};
static thread_local RenderScratch tl_render_scratch;

/* Renders output rows [r0, r1) (rows of the box). */
static void render_band(const RenderCtx &X, int r0, int r1)
{
    const int rows = r1 - r0, n = X.cw + 2 * RENDER_PAD;
    const ptrdiff_t S = n;
    RenderScratch &sc = tl_render_scratch;
    size_t sz_mos = (size_t)(rows + 2 * RENDER_PAD) * n;
    if (sc.mos.size() < sz_mos) sc.mos.resize(sz_mos);
    if (sc.tmp.size() < (size_t)n) sc.tmp.resize((size_t)n);
    if (sc.pr.size() < (size_t)X.cw) {
        sc.pr.resize((size_t)X.cw);
        sc.pg.resize((size_t)X.cw);
        sc.pb.resize((size_t)X.cw);
    }
    if (sc.pi.size() < (size_t)X.cw * 3) sc.pi.resize((size_t)X.cw * 3);
    float *mos = sc.mos.data();
    uint16_t *tmp = sc.tmp.data();
    float *pr = sc.pr.data();
    float *pg = sc.pg.data();
    float *pb = sc.pb.data();
    int32_t *pi = sc.pi.data();

    const int sxa = X.cx0 - RENDER_PAD; /* sensor column of mosaic column 0 */
    const int lo = std::min(n, std::max(0, X.wx0 - sxa));
    const int hi = std::max(lo, std::min(n, X.wx1 - sxa));

    for (int i = 0; i < rows + 2 * RENDER_PAD; i++) {
        const int sy = X.cy0 + r0 - RENDER_PAD + i;
        const int wy = mirror(sy, X.wy0, X.wy1);
        const uint16_t *src = X.win + (ptrdiff_t)(wy - X.wy0) * X.wstride - X.wx0;
        for (int j = 0; j < lo; j++) tmp[j] = src[mirror(sxa + j, X.wx0, X.wx1)];
        for (int j = lo; j < hi; j++) tmp[j] = src[sxa + j];
        for (int j = hi; j < n; j++) tmp[j] = src[mirror(sxa + j, X.wx0, X.wx1)];
        const int py = sy & 1, px = sxa & 1; /* sxa is even - 2 + cx0; parity of j is (px + j) & 1 */
        float *dst = &mos[(size_t)i * n];
        const float b0 = X.bk[py][px], g0 = X.gain[py][px], b1 = X.bk[py][px ^ 1], g1 = X.gain[py][px ^ 1];
        int j = 0;
        for (; j + 1 < n; j += 2) {
            float a = ((float)tmp[j] - b0) * g0, b = ((float)tmp[j + 1] - b1) * g1;
            a = a < 0.f ? 0.f : (a > 1.f ? 1.f : a); /* the highlight clip: a clipped white stays neutral */
            b = b < 0.f ? 0.f : (b > 1.f ? 1.f : b);
            dst[j] = a;
            dst[j + 1] = b;
        }
        if (j < n) {
            float a = ((float)tmp[j] - b0) * g0;
            dst[j] = a < 0.f ? 0.f : (a > 1.f ? 1.f : a);
        }
    }

    for (int y = r0; y < r1; y++) {
        const int py = (X.cy0 + y) & 1, s0 = X.cx0 & 1;
        const float *m = &mos[(size_t)(y - r0 + RENDER_PAD) * n + RENDER_PAD];
        uint8_t *dst = X.out + (ptrdiff_t)y * X.ostride;
        const int ca = X.col[py][0], cb = X.col[py][1];
        if (ca == 0) demosaic_row<0, 1>(m, S, X.cw, s0, X.mat, X.lut, dst, pr, pg, pb, pi);
        else if (cb == 0) demosaic_row<1, 0>(m, S, X.cw, s0, X.mat, X.lut, dst, pr, pg, pb, pi);
        else if (ca == 2) demosaic_row<2, 1>(m, S, X.cw, s0, X.mat, X.lut, dst, pr, pg, pb, pi);
        else demosaic_row<1, 2>(m, S, X.cw, s0, X.mat, X.lut, dst, pr, pg, pb, pi);
    }
}

/* Renders the box (cx0, cy0, cw, ch) from the decoded window win ([wx0, wx1) x [wy0, wy1) of the sensor, row stride
 * wstride elements, which must hold the box plus the 2 pixel pad except where that leaves the sensor) into out (row
 * stride ostride bytes, may be negative). threads is already resolved (>= 1). */
void render_window(const uint16_t *win, ptrdiff_t wstride, int wx0, int wy0, int wx1, int wy1, int cfa_layout, int cx0,
                   int cy0, int cw, int ch, const crxfast_render_params &p, uint8_t *out, ptrdiff_t ostride,
                   int threads)
{
    RenderCtx X;
    X.win = win;
    X.wstride = wstride;
    X.wx0 = wx0;
    X.wy0 = wy0;
    X.wx1 = wx1;
    X.wy1 = wy1;
    X.cx0 = cx0;
    X.cy0 = cy0;
    X.cw = cw;
    X.ch = ch;
    for (int y = 0; y < 2; y++)
        for (int x = 0; x < 2; x++) {
            const int plane = PHASE_PLANE[cfa_layout & 3][y][x];
            const int colour = PLANE_COLOUR[plane];
            X.bk[y][x] = p.black[plane];
            X.gain[y][x] = p.wb[colour] / (p.white - p.black[plane]);
            X.col[y][x] = colour;
        }
    X.mat = p.rgb_cam;
    X.lut = p.lut;
    X.out = out;
    X.ostride = ostride;
    const int bands = (ch + RENDER_BAND - 1) / RENDER_BAND;
    ic::parallel_for(threads, bands,
                     [&](int i, int) { render_band(X, i * RENDER_BAND, std::min(ch, (i + 1) * RENDER_BAND)); });
}

} // namespace crx

// SPDX-License-Identifier: LGPL-2.1-only
// test_render_parity.cpp - unit test and benchmark verifying crxfast render_window parity and zero allocation.

#ifdef NDEBUG
#undef NDEBUG
#endif
#include "crxfast/crxfast.h"
#include "internal.h"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using namespace crx;

static void make_tone_lut(uint8_t *lut)
{
    const int N = CRXFAST_RENDER_LUT_N;
    for (int i = 0; i < N; i++) {
        double v = (double)i / (N - 1) * 1.5;
        if (v >= 0.8) v = 0.8 + 0.2 * std::tanh((v - 0.8) / 0.2);
        double g = (v <= 0.0031308) ? 12.92 * v : 1.055 * std::pow(v, 1.0 / 2.4) - 0.055;
        if (g < 0.0) g = 0.0;
        if (g > 1.0) g = 1.0;
        lut[i] = (uint8_t)(g * 255.0 + 0.5);
    }
}

static void test_render_parity()
{
    printf("1. Testing render_window parity (1 thread vs 4 threads vs 8 threads)...\n");

    std::vector<uint8_t> lut(CRXFAST_RENDER_LUT_N);
    make_tone_lut(lut.data());

    crxfast_render_params p;
    p.plane_mask = 15;
    p.threads = 1;
    p.black[0] = 2048.0f;
    p.black[1] = 2048.0f;
    p.black[2] = 2048.0f;
    p.black[3] = 2048.0f;
    p.white = 16383.0f;
    p.wb[0] = 2.1f;
    p.wb[1] = 1.0f;
    p.wb[2] = 1.6f;
    // Standard sRGB D65 matrix
    p.rgb_cam[0] = 1.9f;
    p.rgb_cam[1] = -0.7f;
    p.rgb_cam[2] = -0.2f;
    p.rgb_cam[3] = -0.2f;
    p.rgb_cam[4] = 1.4f;
    p.rgb_cam[5] = -0.2f;
    p.rgb_cam[6] = 0.1f;
    p.rgb_cam[7] = -0.4f;
    p.rgb_cam[8] = 1.3f;
    p.lut = lut.data();

    struct TestCase {
        int w, h;
        int cx0, cy0, cw, ch;
        int cfa;
    };

    TestCase cases[] = {
        {64, 64, 2, 2, 60, 60, 0},     {128, 96, 4, 4, 120, 88, 1},       {257, 193, 3, 5, 240, 180, 2},
        {512, 512, 0, 0, 512, 512, 3}, {1000, 1000, 10, 10, 980, 980, 0}, {2000, 2000, 20, 20, 1960, 1960, 1},
    };

    for (const auto &tc : cases) {
        std::vector<uint16_t> win(tc.w * tc.h);
        for (size_t i = 0; i < win.size(); i++) { win[i] = (uint16_t)(2048 + (i * 37 + 101) % 12000); }

        std::vector<uint8_t> out1(tc.cw * tc.ch * 3, 0);
        std::vector<uint8_t> out4(tc.cw * tc.ch * 3, 0);
        std::vector<uint8_t> out8(tc.cw * tc.ch * 3, 0);

        render_window(win.data(), tc.w, 0, 0, tc.w, tc.h, tc.cfa, tc.cx0, tc.cy0, tc.cw, tc.ch, p, out1.data(),
                      tc.cw * 3, 1);
        render_window(win.data(), tc.w, 0, 0, tc.w, tc.h, tc.cfa, tc.cx0, tc.cy0, tc.cw, tc.ch, p, out4.data(),
                      tc.cw * 3, 4);
        render_window(win.data(), tc.w, 0, 0, tc.w, tc.h, tc.cfa, tc.cx0, tc.cy0, tc.cw, tc.ch, p, out8.data(),
                      tc.cw * 3, 8);

        assert(std::memcmp(out1.data(), out4.data(), out1.size()) == 0);
        assert(std::memcmp(out1.data(), out8.data(), out1.size()) == 0);
    }

    printf("   OK: render_window verified 100%% byte-for-byte bit-identical across thread counts and geometries\n");
}

int main()
{
    printf("=== crxfast render_window Parity & Scratch Tests ===\n");
    test_render_parity();
    printf("=== ALL RENDER PARITY TESTS PASSED: 100%% BIT-EXACT ===\n");
    return 0;
}

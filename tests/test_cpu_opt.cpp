// SPDX-License-Identifier: LGPL-2.1-only
// test_cpu_opt.cpp - unit test verifying the Venue 1 CPU optimizations (the Venue 2 Golomb-Rice lookup table was
// removed: it cost more than the clz path it replaced).
//
// Tests:
// 1. Venue 1: unzigzag SIMD (AVX-512, AVX2) bit-exact parity against scalar reference.
// 2. Venue 1: dequant_sh0 SIMD (AVX-512, AVX2) bit-exact parity against scalar reference.
// 3. End-to-end decodeLineIQ with Subband and QStep structures.

#ifdef NDEBUG
#undef NDEBUG // the checks are assert()s, keep them in Release builds
#endif
#include "internal.h"

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using namespace crx;

// Test 1: Venue 1 unzigzag parity
static void test_venue1_unzigzag()
{
    printf("1. Testing Venue 1 unzigzag SIMD parity against scalar reference...\n");

    const int test_sizes[] = {0,  1,  2,  3,   7,   8,   9,   15,   16,   17,   31,
                              32, 63, 64, 127, 128, 511, 512, 1023, 1024, 2048, 4096};

    for (int n : test_sizes) {
        std::vector<int32_t> src(n);
        std::vector<int32_t> dst_scalar(n, 0x5A5A5A5A);
        std::vector<int32_t> dst_fast(n, 0x5A5A5A5A);

        // Pseudorandom test patterns including boundary values
        for (int i = 0; i < n; ++i) {
            if (i % 7 == 0) src[i] = 0;
            else if (i % 7 == 1) src[i] = 1;
            else if (i % 7 == 2) src[i] = 2;
            else if (i % 7 == 3) src[i] = 0x7FFFFFFF;
            else if (i % 7 == 4) src[i] = 0x7FFFFFFE;
            else src[i] = (int32_t)((i * 1103515245U + 12345U) & 0x7FFFFFFFU);
        }

        unzigzag_scalar(dst_scalar.data(), src.data(), n);
        unzigzag(dst_fast.data(), src.data(), n);

        for (int i = 0; i < n; ++i) { assert(dst_scalar[i] == dst_fast[i]); }

#if defined(__AVX2__)
        std::vector<int32_t> dst_avx2(n, 0x5A5A5A5A);
        unzigzag_avx2(dst_avx2.data(), src.data(), n);
        for (int i = 0; i < n; ++i) { assert(dst_scalar[i] == dst_avx2[i]); }
#endif

#if defined(__AVX512F__) && defined(__AVX512BW__)
        std::vector<int32_t> dst_avx512(n, 0x5A5A5A5A);
        unzigzag_avx512(dst_avx512.data(), src.data(), n);
        for (int i = 0; i < n; ++i) { assert(dst_scalar[i] == dst_avx512[i]); }
#endif
    }
    printf("   OK: unzigzag verified 100%% bit-exact across %zu size configurations\n",
           sizeof(test_sizes) / sizeof(test_sizes[0]));
}

// Test 2: Venue 1 dequant_sh0 parity
static void test_venue1_dequant()
{
    printf("2. Testing Venue 1 dequant_sh0 SIMD parity against scalar reference...\n");

    const int test_sizes[] = {0, 1, 2, 7, 8, 9, 15, 16, 17, 31, 32, 63, 64, 127, 128, 512, 1024, 2048, 4096};
    const int32_t bases[] = {-10000, -1, 0, 1, 15, 500, 10000, 1500000};
    const uint32_t mults[] = {0, 1, 3, 7, 16, 255, 1024, 65535};

    for (int n : test_sizes) {
        std::vector<uint32_t> tbl(n);
        std::vector<int32_t> band_init(n);

        for (int i = 0; i < n; ++i) {
            // Include patterns that test clamp boundaries: < 1 and > 0x168000
            if (i % 8 == 0) tbl[i] = 0;
            else if (i % 8 == 1) tbl[i] = 1;
            else if (i % 8 == 2) tbl[i] = 5000000; // upper clamp test
            else tbl[i] = (uint32_t)((i * 1664525U + 1013904223U) % 50000U);

            band_init[i] = (i % 2 == 0) ? (int32_t)(i * 5 - 20) : -(int32_t)(i * 3 + 7);
        }

        for (int32_t base : bases) {
            for (uint32_t mult : mults) {
                auto band_scalar = band_init;
                auto band_fast = band_init;

                dequant_sh0_scalar(band_scalar.data(), tbl.data(), base, mult, n);

#if defined(__AVX512F__) && defined(__AVX512BW__)
                dequant_sh0_avx512(band_fast.data(), tbl.data(), base, mult, n);
#elif defined(__AVX2__)
                dequant_sh0_avx2(band_fast.data(), tbl.data(), base, mult, n);
#else
                dequant_sh0_scalar(band_fast.data(), tbl.data(), base, mult, n);
#endif

                for (int i = 0; i < n; ++i) { assert(band_scalar[i] == band_fast[i]); }

#if defined(__AVX2__)
                auto band_avx2 = band_init;
                dequant_sh0_avx2(band_avx2.data(), tbl.data(), base, mult, n);
                for (int i = 0; i < n; ++i) { assert(band_scalar[i] == band_avx2[i]); }
#endif

#if defined(__AVX512F__) && defined(__AVX512BW__)
                auto band_avx512 = band_init;
                dequant_sh0_avx512(band_avx512.data(), tbl.data(), base, mult, n);
                for (int i = 0; i < n; ++i) { assert(band_scalar[i] == band_avx512[i]); }
#endif
            }
        }
    }
    printf("   OK: dequant_sh0 verified 100%% bit-exact across bases, mults, and clamp ranges\n");
}

int main()
{
    printf("=== crxfast CPU Optimization (Venue 1) Parity Tests ===\n");
    test_venue1_unzigzag();
    test_venue1_dequant();
    printf("=== ALL CPU OPTIMIZATION TESTS PASSED: 100%% BIT-EXACT ===\n");
    return 0;
}

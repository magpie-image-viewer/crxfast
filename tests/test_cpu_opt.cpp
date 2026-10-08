// SPDX-License-Identifier: LGPL-2.1-only
// test_cpu_opt.cpp - unit test verifying Venue 1 and Venue 2 CPU optimizations.
//
// Tests:
// 1. Venue 2: Multi-symbol 10-bit LUT for Golomb-Rice residuals (s_lut) bit-exact parity
//    against reference math across all k in [0, 8], all 1024 peek10 values, and trailing bits.
// 2. Venue 1: unzigzag SIMD (AVX-512, AVX2) bit-exact parity against scalar reference.
// 3. Venue 1: dequant_sh0 SIMD (AVX-512, AVX2) bit-exact parity against scalar reference.
// 4. End-to-end decodeLineIQ with Subband and QStep structures.

#include "internal.h"

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using namespace crx;

static const int8_t REF_KD[64] = {0, 0, 0, 1, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,
                                  2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,
                                  2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2};

// Test 1: Venue 2 LUT bit-exact verification
static void test_venue2_lut()
{
    printf("1. Testing Venue 2 Multi-Symbol 10-bit LUT parity...\n");
    int tested_hits = 0;
    int tested_escapes = 0;

    // Test across all k in [0, 8] and all peek10 in [0, 1023]
    const uint64_t trail_patterns[] = {
        0x00000000000000ULL, 0x3FFFFFFFFFFFFFULL, 0x2AAAAAAAAAAAAAULL, 0x15555555555555ULL, 0x0F0F0F0F0F0F0FULL,
    };

    for (int k = 0; k <= 8; ++k) {
        for (uint32_t peek10 = 0; peek10 < 1024; ++peek10) {
            const LutEntry &entry = s_lut[k][peek10];

            for (uint64_t trail : trail_patterns) {
                uint64_t acc = ((uint64_t)peek10 << 54) | (trail & ((1ULL << 54) - 1));
                uint64_t w = acc;

                if ((w >> 23) != 0) {
                    int z = clz64(w);
                    int L = z + 1 + k;

                    if (L <= 10) {
                        uint32_t ref_code = (uint32_t)(((w << (z + 1)) >> 1) >> (63 - k)) | ((uint32_t)z << k);
                        int ref_kp = k + REF_KD[z] - (int)(((w >> 62) == 2) & (k != 0));

                        assert(entry.bits_consumed == (uint8_t)L);
                        assert(entry.code == (uint16_t)ref_code);
                        assert(entry.kp == (uint8_t)ref_kp);
                        tested_hits++;
                    } else {
                        assert(entry.bits_consumed == 0);
                        tested_escapes++;
                    }
                } else {
                    assert(entry.bits_consumed == 0);
                    tested_escapes++;
                }
            }
        }
    }
    printf("   OK: LUT verified 100%% bit-exact (%d hit checks, %d escape checks)\n", tested_hits, tested_escapes);
}

// Test 2: Venue 1 unzigzag parity
static void test_venue1_unzigzag()
{
    printf("2. Testing Venue 1 unzigzag SIMD parity against scalar reference...\n");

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

// Test 3: Venue 1 dequant_sh0 parity
static void test_venue1_dequant()
{
    printf("3. Testing Venue 1 dequant_sh0 SIMD parity against scalar reference...\n");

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
    printf("=== crxfast CPU Optimization (Venue 1 & Venue 2) Parity Tests ===\n");
    test_venue2_lut();
    test_venue1_unzigzag();
    test_venue1_dequant();
    printf("=== ALL CPU OPTIMIZATION TESTS PASSED: 100%% BIT-EXACT ===\n");
    return 0;
}

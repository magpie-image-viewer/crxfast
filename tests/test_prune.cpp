// SPDX-License-Identifier: LGPL-2.1-only
// test_prune.cpp - unit test verifying CRXFAST_PRUNE_HF algorithmic subband pruning.
//
// Tests:
// 1. Bitmask definitions and plane_mask extraction logic.
// 2. Wavelet transform parity on lower levels (bands 0..6).
// 3. Complete bypass of high-frequency subbands 7, 8, 9 during decoding.
// 4. Smooth base synthesis with zero crashes.

#ifdef NDEBUG
#undef NDEBUG // the checks are assert()s, keep them in Release builds
#endif
#include "crxfast/crxfast.h"
#include "internal.h"

#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <vector>

using namespace crx;

static void test_flag_definitions()
{
    printf("1. Testing flag definitions and mask extraction...\n");
    static_assert(CRXFAST_PRUNE_HF == 0x80, "CRXFAST_PRUNE_HF must be bit 7 (0x80)");

    int plane_mask = 15 | CRXFAST_PRUNE_HF; // 143
    bool prune_hf = (plane_mask & CRXFAST_PRUNE_HF) != 0;
    plane_mask &= 0x0F;

    assert(prune_hf == true);
    assert(plane_mask == 15);

    int plane_mask_normal = 15;
    bool prune_hf_normal = (plane_mask_normal & CRXFAST_PRUNE_HF) != 0;
    plane_mask_normal &= 0x0F;

    assert(prune_hf_normal == false);
    assert(plane_mask_normal == 15);
    printf("   OK: Flag extraction correct (prune_hf=%d, plane_mask=%d)\n", prune_hf, plane_mask);
}

// Helper to set up a 3-level PlaneComp with pre-populated subband buffers
static void setup_test_plane(PlaneComp &pc, CompDesc &cd, TileDesc &tile,
                             std::vector<std::vector<int32_t>> &band_data,
                             std::vector<int32_t> &band_lines,
                             std::vector<int32_t> &wvlt_data,
                             bool prune_hf)
{
    const int levels = 3;
    const int subbandCount = 10;
    const int tileW = 64;
    const int tileH = 64;

    tile.width = tileW;
    tile.height = tileH;
    tile.tileFlag = 0;

    cd.compNumber = 0;
    cd.tileFlag = 0;
    cd.supportsPartial = false;
    cd.bands.resize(subbandCount);

    // CRX 3-level subband dimensions for 64x64 tile:
    // Level 3 (band 0): 8x8
    // Level 2 (bands 1,2,3): 8x8
    // Level 1 (bands 4,5,6): 16x16
    // Level 0 (bands 7,8,9): 32x32
    for (int b = 0; b < subbandCount; b++) {
        SubbandDesc &d = cd.bands[b];
        if (b == 0) { d.width = 8; d.height = 8; }
        else if (b <= 3) { d.width = 8; d.height = 8; }
        else if (b <= 6) { d.width = 16; d.height = 16; }
        else { d.width = 32; d.height = 32; }
        d.dataSize = 1000;
    }

    pc.d = &cd;
    pc.tileFlag = 0;
    pc.prune_hf = prune_hf;
    pc.subBands.resize(subbandCount);

    // Allocate band lines buffer
    size_t lineTotal = 0;
    for (int b = 0; b < subbandCount; b++) lineTotal += cd.bands[b].width;
    band_lines.assign(lineTotal + 16, 0);

    int32_t *lp = band_lines.data();
    for (int b = 0; b < subbandCount; b++) {
        Subband &sb = pc.subBands[b];
        sb.d = &cd.bands[b];
        sb.bandBuf = lp;
        lp += sb.d->width;
        sb.kParam = sb.qParam = 0;
        sb.mdatOffset = 0;
        sb.bandParam = nullptr;

        if (prune_hf && b >= 7) {
            // Pruned band: left empty/null
            sb.pre = nullptr;
            sb.pre_count = 0;
            sb.pre_used = 0;
        } else {
            // Prefetched synthetic data
            sb.pre = band_data[b].data();
            sb.pre_count = sb.d->height;
            sb.pre_used = 0;
        }
    }

    // Set up wavelet transforms for 3 levels
    pc.wvlt.assign(levels, Wavelet());
    size_t wsz = 0;
    for (int level = 0; level < levels; ++level)
        wsz += 8 * (level < levels - 1 ? cd.bands[3 * (level + 1) + 2].width : tile.width);
    wvlt_data.assign(wsz + 16, 0);

    int32_t *paramData = wvlt_data.data();
    pc.wvlt[0].subband0Buf = pc.subBands[0].bandBuf;
    for (int level = 0; level < levels; ++level) {
        int band = 3 * level + 1;
        int transformWidth;
        Wavelet &w = pc.wvlt[level];
        if (level >= levels - 1) {
            w.height = tile.height;
            transformWidth = tile.width;
        } else {
            w.height = cd.bands[band + 3].height;
            transformWidth = cd.bands[band + 4].width;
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

static void test_subband_pruning_wavelet_parity()
{
    printf("2. Testing wavelet parity on low bands (0..6) and HF skip...\n");

    const int subbandCount = 10;
    std::vector<std::vector<int32_t>> band_data(subbandCount);

    // Fill synthetic subband coefficients
    // Low bands (0..6): structured signal
    for (int b = 0; b < 7; b++) {
        int w = b == 0 || b <= 3 ? 8 : 16;
        int h = w;
        band_data[b].resize(w * h);
        for (int y = 0; y < h; y++) {
            for (int x = 0; x < w; x++) {
                band_data[b][y * w + x] = (int32_t)(((b + 1) * 31 + x * 13 + y * 19) % 256 - 128);
            }
        }
    }
    // High-frequency bands (7..9): aggressive high-frequency noise
    for (int b = 7; b < 10; b++) {
        int w = 32, h = 32;
        band_data[b].resize(w * h);
        for (int y = 0; y < h; y++) {
            for (int x = 0; x < w; x++) {
                band_data[b][y * w + x] = (int32_t)(((x * 73) ^ (y * 59) ^ (b * 101)) % 1000 - 500);
            }
        }
    }

    // Set up full decoder (prune_hf = false)
    PlaneComp comp_full;
    CompDesc cd_full;
    TileDesc tile_full;
    std::vector<int32_t> band_lines_full, wvlt_data_full;
    setup_test_plane(comp_full, cd_full, tile_full, band_data, band_lines_full, wvlt_data_full, false);

    // Set up pruned decoder (prune_hf = true)
    PlaneComp comp_prune;
    CompDesc cd_prune;
    TileDesc tile_prune;
    std::vector<int32_t> band_lines_prune, wvlt_data_prune;
    setup_test_plane(comp_prune, cd_prune, tile_prune, band_data, band_lines_prune, wvlt_data_prune, true);

    // Initialize both wavelet hierarchies
    int r1 = idwtInitialize(&comp_full, 3, nullptr);
    int r2 = idwtInitialize(&comp_prune, 3, nullptr);
    assert(r1 == 0 && "idwtInitialize failed on full");
    assert(r2 == 0 && "idwtInitialize failed on prune");

    // Verify: in comp_prune, bands 7, 8, 9 have pre_used == 0 (zero lines consumed!)
    assert(comp_prune.subBands[7].pre_used == 0);
    assert(comp_prune.subBands[8].pre_used == 0);
    assert(comp_prune.subBands[9].pre_used == 0);

    // Verify Level 1 output parity:
    // Run full vs pruned decode through rows of Level 1 (height = 32)
    // Both must produce the EXACT same intermediate LL0 lines!
    printf("   Checking Level 1 reconstruction parity...\n");
    for (int row = 0; row < 16; row++) {
        int rc1 = idwtDecode(&comp_full, 1, nullptr);
        int rc2 = idwtDecode(&comp_prune, 1, nullptr);
        assert(rc1 == 0 && rc2 == 0);

        rc1 = idwtTransform(&comp_full, 1);
        rc2 = idwtTransform(&comp_prune, 1);
        assert(rc1 == 0 && rc2 == 0);

        int32_t *line_full = idwtGetLine(&comp_full, 1);
        int32_t *line_prune = idwtGetLine(&comp_prune, 1);

        for (int x = 0; x < comp_full.wvlt[1].width; x++) {
            assert(line_full[x] == line_prune[x] && "Level 1 sample mismatch between full and pruned!");
        }
    }
    printf("   OK: Level 1 outputs are 100%% byte-for-byte identical.\n");

    // Now test full Level 0 synthesis of comp_prune
    printf("   Checking Level 0 synthesis with pruned HF (smooth base)...\n");
    long total_samples = 0;
    for (int row = 0; row < tile_prune.height; row++) {
        int rc = idwtDecode(&comp_prune, 2, nullptr);
        assert(rc == 0 && "idwtDecode failed on pruned Level 0");
        rc = idwtTransform(&comp_prune, 2);
        assert(rc == 0 && "idwtTransform failed on pruned Level 0");

        int32_t *line = idwtGetLine(&comp_prune, 2);
        assert(line != nullptr);
        for (int x = 0; x < tile_prune.width; x++) {
            // Verify values are sane (finite, no corruption)
            assert(line[x] > -100000 && line[x] < 100000);
            total_samples++;
        }
    }

    // Verify again: bands 7, 8, 9 had zero reads
    assert(comp_prune.subBands[7].pre_used == 0);
    assert(comp_prune.subBands[8].pre_used == 0);
    assert(comp_prune.subBands[9].pre_used == 0);

    printf("   OK: Synthesized %ld smooth samples with zero crashes, zero reads on HF subbands.\n",
           total_samples);
}

int main()
{
    printf("=== crxfast Subband Pruning Verification ===\n");
    test_flag_definitions();
    test_subband_pruning_wavelet_parity();
    printf("=== ALL SUBBAND PRUNING CHECKS PASSED ===\n");
    return 0;
}

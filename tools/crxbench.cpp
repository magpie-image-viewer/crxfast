// SPDX-License-Identifier: LGPL-2.1-only
// crxbench - verify and benchmark crxfast against LibRaw.
//
//   crxbench dump  LIST OUTDIR [threads_outer] [threads_inner] [margin]
//       writes OUTDIR/<base>.crop in crop_dump format (int32 hdr[11], uint16 crop, uint16 ob)
//   crxbench bench LIST [threads_outer] [threads_inner] [plane_mask] [reps] [margin]
//       times crxfast_decode_window (open timed separately); prints per-frame min over reps
//   crxbench full  PATH [threads_inner] [plane_mask]
//       decodes the full frame with crxfast and compares against LibRaw::unpack() in-process
//   crxbench window PATH x0 y0 x1 y1 [threads_inner] [plane_mask]
//       decodes a sensor window with crxfast and compares it with LibRaw
//
// LIST lines are "path x0 y0 x1 y1 iso", the box in visible-image (JPEG) coordinates.
//
// With a stock LibRaw, `full` and `window` compare against a full LibRaw::unpack() (for
// `window`, the same window cut out of it) and plane masks other than 15 are compared on the
// selected planes only. Built with -DCRXBENCH_PATCHED_LIBRAW against a LibRaw whose
// src/decoders/crx.cpp exposes the thread_local crx_plane_mask / crx_row_start / crx_row_end
// row-window hooks, LibRaw decodes the same planes and row window, which also makes its timing
// comparable.
#include "crxfast/crxfast.h"
#include "libraw/libraw.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#ifdef CRXBENCH_PATCHED_LIBRAW
extern thread_local int crx_plane_mask, crx_row_start, crx_row_end;
#endif

struct Item {
    std::string path;
    int b[4];
    int iso;
};
static double now()
{ return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

static std::vector<Item> readList(const char *p)
{
    std::vector<Item> items;
    std::ifstream in(p);
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream ss(line);
        Item it;
        if (ss >> it.path >> it.b[0] >> it.b[1] >> it.b[2] >> it.b[3] >> it.iso) items.push_back(it);
    }
    return items;
}

// ABI 2 call forms: an IC_U16 IC_CFA_RGGB image over a buffer of w x h elements, and the window call on it.
static ic_image bayerImage(uint16_t *data, int w, int h)
{
    ic_image im{};
    im.data = data;
    im.width = w;
    im.height = h;
    im.stride = w;
    im.pixel = IC_U16;
    im.layout = IC_CFA_RGGB;
    return im;
}

static ic_status decodeWin(crxfast_handle *h, int x0, int y0, int x1, int y1, int mask, int threads,
                           std::vector<uint16_t> &buf)
{
    ic_box win{x0, y0, x1, y1};
    ic_image im = bayerImage(buf.data(), x1 - x0, y1 - y0);
    return crxfast_decode_window(h, &win, mask, threads, 32, &im);
}

static crxfast_handle *openFile(const char *path)
{
    crxfast_handle *h = nullptr;
    return crxfast_open(path, &h) ? nullptr : h;
}

static void boxToWindow(const crxfast_info &I, const Item &it, int M, int &x0, int &y0, int &x1, int &y1)
{
    int lm = I.cleft, tm = I.ctop;
    x0 = std::max(0, (it.b[0] - M + lm) & ~1);
    y0 = std::max(0, (it.b[1] - M + tm) & ~1);
    x1 = std::min(I.raw_width, (it.b[2] + M + lm + 1) & ~1);
    y1 = std::min(I.raw_height, (it.b[3] + M + tm + 1) & ~1);
}

static int cmdDump(int argc, char **argv)
{
    auto items = readList(argv[2]);
    std::string outdir = argv[3];
    int nthr = argc > 4 ? atoi(argv[4]) : 1, inner = argc > 5 ? atoi(argv[5]) : 1, M = argc > 6 ? atoi(argv[6]) : 32;
    const int OBW = 240;
    std::atomic<int> next{0};
    std::atomic<long> fails{0};
    double t0 = now();
    std::vector<std::thread> th;
    for (int t = 0; t < nthr; t++)
        th.emplace_back([&]() {
            std::vector<uint16_t> buf;
            for (;;) {
                int i = next++;
                if (i >= (int)items.size()) break;
                auto &it = items[i];
                std::string base = it.path.substr(it.path.find_last_of("/\\") + 1);
                std::string outp = outdir + "/" + base.substr(0, base.find_last_of('.')) + ".crop";
                crxfast_handle *h = openFile(it.path.c_str());
                if (!h) {
                    fails++;
                    fprintf(stderr, "open fail %s: %s\n", it.path.c_str(), crxfast_last_error());
                    continue;
                }
                crxfast_info I;
                crxfast_get_info(h, &I);
                int x0, y0, x1, y1;
                boxToWindow(I, it, M, x0, y0, x1, y1);
                int wx0 = std::min(x0, 8), wx1 = std::max(x1, 8 + OBW);
                int W = x1 - x0, H = y1 - y0, WW = wx1 - wx0;
                buf.assign((size_t)WW * H, 0);
                if (decodeWin(h, wx0, y0, wx1, y1, 15, inner, buf)) {
                    fails++;
                    fprintf(stderr, "decode fail %s: %s\n", it.path.c_str(), crxfast_last_error());
                    crxfast_close(h);
                    continue;
                }
                FILE *f = fopen(outp.c_str(), "wb");
                if (!f) {
                    fails++;
                    fprintf(stderr, "cannot write %s\n", outp.c_str());
                    crxfast_close(h);
                    continue;
                }
                int hdr[11] = {x0,
                               y0,
                               W,
                               H,
                               OBW,
                               I.cleft,
                               I.ctop,
                               I.cblack[0] + I.black,
                               I.cblack[1] + I.black,
                               I.cblack[2] + I.black,
                               I.cblack[3] + I.black};
                fwrite(hdr, 4, 11, f);
                for (int y = 0; y < H; y++) fwrite(buf.data() + (size_t)y * WW + (x0 - wx0), 2, W, f);
                for (int y = 0; y < H; y++) fwrite(buf.data() + (size_t)y * WW + (8 - wx0), 2, OBW, f);
                fclose(f);
                crxfast_close(h);
            }
        });
    for (auto &t : th) t.join();
    double wall = now() - t0;
    printf("dump files %zu threads %d inner %d: wall %.2f s, %.1f ms/frame throughput, fails %ld\n", items.size(), nthr,
           inner, wall, 1000 * wall / items.size(), (long)fails);
    return fails ? 1 : 0;
}

static int cmdBench(int argc, char **argv)
{
    auto items = readList(argv[2]);
    int nthr = argc > 3 ? atoi(argv[3]) : 1, inner = argc > 4 ? atoi(argv[4]) : 1;
    int mask = argc > 5 ? (int)strtol(argv[5], nullptr, 0) : 15, reps = argc > 6 ? atoi(argv[6]) : 1, M = argc > 7 ? atoi(argv[7]) : 32;
    std::vector<double> best(items.size(), 1e9), openMs(items.size(), 1e9);
    std::atomic<long> fails{0};
    double bestWall = 1e9;
    for (int r = 0; r < reps; r++) {
        std::atomic<int> next{0};
        double t0 = now();
        std::vector<std::thread> th;
        for (int t = 0; t < nthr; t++)
            th.emplace_back([&]() {
                std::vector<uint16_t> buf;
                for (;;) {
                    int i = next++;
                    if (i >= (int)items.size()) break;
                    auto &it = items[i];
                    double ta = now();
                    crxfast_handle *h = openFile(it.path.c_str());
                    double tb = now();
                    if (!h) {
                        fails++;
                        continue;
                    }
                    crxfast_info I;
                    crxfast_get_info(h, &I);
                    int x0, y0, x1, y1;
                    boxToWindow(I, it, M, x0, y0, x1, y1);
                    int W = x1 - x0, H = y1 - y0;
                    buf.assign((size_t)W * H, 0);
                    double tc = now();
                    if (decodeWin(h, x0, y0, x1, y1, mask, inner, buf)) fails++;
                    double td = now();
                    crxfast_close(h);
                    best[i] = std::min(best[i], 1000 * (td - tc));
                    openMs[i] = std::min(openMs[i], 1000 * (tb - ta));
                }
            });
        for (auto &t : th) t.join();
        bestWall = std::min(bestWall, now() - t0);
    }
    double sum = 0, osum = 0;
    std::map<int, std::pair<double, int>> perIso;
    for (size_t i = 0; i < items.size(); i++) {
        sum += best[i];
        osum += openMs[i];
        perIso[items[i].iso].first += best[i];
        perIso[items[i].iso].second++;
    }
    printf("bench %s files %zu outer %d inner %d mask %d reps %d: wall(min) %.2f s = %.2f ms/frame throughput; decode "
           "mean-of-min %.2f ms/frame; open mean-of-min %.2f ms; fails %ld\n",
           crxfast_isa(), items.size(), nthr, inner, mask, reps, bestWall, 1000 * bestWall / items.size(),
           sum / items.size(), osum / items.size(), (long)fails);
    for (auto &kv : perIso)
        printf("  iso %6d n %4d decode %.2f ms/frame\n", kv.first, kv.second.second,
               kv.second.first / kv.second.second);
    return fails ? 1 : 0;
}

/* Compares two W x H pixel buffers. planeMask selects the CRX planes (R, G1, G2, B = (y & 1) * 2 + (x & 1) of the
 * sensor position, assumes cfa_layout 0) that take part; (ox, oy) is the sensor position of pixel (0, 0). The
 * pixel count in the report is the number of compared pixels. */
static int compareBufs(const uint16_t *a, const uint16_t *b, int W, int H, int strideA, int strideB, const char *what,
                       int planeMask = 15, int ox = 0, int oy = 0)
{
    long bad = 0, total = 0;
    int fx = -1, fy = -1;
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            if (!((planeMask >> (((oy + y) & 1) * 2 + ((ox + x) & 1))) & 1)) continue;
            total++;
            if (a[(size_t)y * strideA + x] != b[(size_t)y * strideB + x]) {
                if (!bad) {
                    fx = x;
                    fy = y;
                }
                bad++;
            }
        }
    if (bad)
        printf("%s: MISMATCH %ld pixels of %ld, first at x %d y %d (%u vs %u)\n", what, bad, total, fx, fy,
               a[(size_t)fy * strideA + fx], b[(size_t)fy * strideB + fx]);
    else printf("%s: identical (%ld pixels of %d x %d)\n", what, total, W, H);
    return bad ? 1 : 0;
}

static int cmdFull(int argc, char **argv)
{
    const char *path = argv[2];
    int inner = argc > 3 ? atoi(argv[3]) : 1, mask = argc > 4 ? (int)strtol(argv[4], nullptr, 0) : 15;
    crxfast_handle *h = openFile(path);
    if (!h) {
        fprintf(stderr, "open fail: %s\n", crxfast_last_error());
        return 2;
    }
    crxfast_info I;
    crxfast_get_info(h, &I);
    std::vector<uint16_t> buf((size_t)I.raw_width * I.raw_height, 0);
    double t0 = now();
    ic_image full = bayerImage(buf.data(), I.raw_width, I.raw_height);
    int r = crxfast_decode_full(h, mask, inner, &full);
    double t1 = now();
    if (r) {
        fprintf(stderr, "decode fail: %s\n", crxfast_last_error());
        return 2;
    }
    printf("crxfast full %dx%d mask %d inner %d: %.1f ms\n", I.raw_width, I.raw_height, mask, inner, 1000 * (t1 - t0));
    LibRaw rp;
    if (rp.open_file(path)) return 2;
#ifdef CRXBENCH_PATCHED_LIBRAW
    crx_plane_mask = mask & 0x0F;
    crx_row_start = 0;
    crx_row_end = 1 << 30;
#endif
    t0 = now();
    if (rp.unpack()) return 2;
    t1 = now();
    printf("libraw full unpack mask %d: %.1f ms\n", mask & 0x0F, 1000 * (t1 - t0));
    const uint16_t *raw = rp.imgdata.rawdata.raw_image;
    int pitch = rp.imgdata.sizes.raw_pitch / 2;
    int bad = 0;
    if (mask & CRXFAST_PRUNE_HF) {
        printf("full frame with CRXFAST_PRUNE_HF: skipped pixel equality comparison against LibRaw\n");
    } else if (mask == 15) {
        bad = compareBufs(buf.data(), raw, I.raw_width, I.raw_height, I.raw_width, pitch, "full frame");
    } else {
    // compare only the selected planes' pixels
        long nbad = 0;
        for (int y = 0; y < I.raw_height; y++)
            for (int x = 0; x < I.raw_width; x++) {
                int plane = (y & 1) * 2 + (x & 1); // CRX plane order R, G1, G2, B; assumes cfa_layout 0
                if (!((mask >> plane) & 1)) continue;
                if (buf[(size_t)y * I.raw_width + x] != raw[(size_t)y * pitch + x]) nbad++;
            }
        printf("full frame planes mask %d: %s (%ld bad)\n", mask, nbad ? "MISMATCH" : "identical", nbad);
        bad = nbad != 0;
    }
  // informational: header values vs LibRaw after unpack
    printf("info: cblack %d %d %d %d black %d | libraw after unpack cblack %u %u %u %u black %u | canon_black %d %d %d "
            "%d\n",
            I.cblack[0], I.cblack[1], I.cblack[2], I.cblack[3], I.black, rp.imgdata.color.cblack[0],
            rp.imgdata.color.cblack[1], rp.imgdata.color.cblack[2], rp.imgdata.color.cblack[3], rp.imgdata.color.black,
            I.canon_black[0], I.canon_black[1], I.canon_black[2], I.canon_black[3]);
    crxfast_close(h);
    return bad;
}

static int cmdWindow(int argc, char **argv)
{
    const char *path = argv[2];
    int x0 = atoi(argv[3]), y0 = atoi(argv[4]), x1 = atoi(argv[5]), y1 = atoi(argv[6]);
    int inner = argc > 7 ? atoi(argv[7]) : 1;
    int mask = argc > 8 ? (int)strtol(argv[8], nullptr, 0) : 15;
    crxfast_handle *h = openFile(path);
    if (!h) {
        fprintf(stderr, "open fail: %s\n", crxfast_last_error());
        return 2;
    }
    int W = x1 - x0, H = y1 - y0;
    std::vector<uint16_t> buf((size_t)W * H, 0);
    double t0 = now();
    if (decodeWin(h, x0, y0, x1, y1, mask, inner, buf)) {
        fprintf(stderr, "decode fail: %s\n", crxfast_last_error());
        return 2;
    }
    double t1 = now();
    int rs, re;
    crxfast_last_rows(h, &rs, &re);
    printf("crxfast window rows [%d,%d) mask %d: %.2f ms\n", rs, re, mask, 1000 * (t1 - t0));
    LibRaw rp;
    if (rp.open_file(path)) return 2;
#ifdef CRXBENCH_PATCHED_LIBRAW
    crx_plane_mask = mask & 0x0F;
    crx_row_start = std::max(0, (y0 - 32) / 2);
    crx_row_end = (y1 + 32) / 2;
#endif
    t0 = now();
    if (rp.unpack()) return 2;
    t1 = now();
#ifdef CRXBENCH_PATCHED_LIBRAW
    printf("libraw window: %.2f ms\n", 1000 * (t1 - t0));
#else
    printf("libraw unpack (full frame): %.2f ms\n", 1000 * (t1 - t0));
#endif
    const uint16_t *raw = rp.imgdata.rawdata.raw_image;
    int pitch = rp.imgdata.sizes.raw_pitch / 2;
    int bad = 0;
    if (mask & CRXFAST_PRUNE_HF) {
        printf("window with CRXFAST_PRUNE_HF: skipped pixel equality comparison against LibRaw\n");
    } else {
        bad = compareBufs(buf.data(), raw + (size_t)y0 * pitch + x0, W, H, W, pitch, "window", mask & 15, x0, y0);
    }
    crxfast_close(h);
    return bad;
}

int main(int argc, char **argv)
{
    if (argc < 3) {
        fprintf(stderr,
                "usage: crxbench dump|bench|full|window ... (see the comment at the top of tools/crxbench.cpp)\n");
        return 2;
    }
    std::string cmd = argv[1];
    if (cmd == "dump") return cmdDump(argc, argv);
    if (cmd == "bench") return cmdBench(argc, argv);
    if (cmd == "full") return cmdFull(argc, argv);
    if (cmd == "window") return cmdWindow(argc, argv);
    fprintf(stderr, "unknown command\n");
    return 2;
}

// SPDX-License-Identifier: LGPL-2.1-only
// Synthetic CameraInfo and CR3 containers exercise the production ring decoder and path API.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "crxfast/afring.h"
#include "internal.h"

#include <cassert>
#include <cstdio>
#include <fstream>
#include <set>
#include <string>
#include <vector>

using Bytes = std::vector<uint8_t>;
using namespace crx;

static void le16(Bytes &b, size_t p, uint16_t x)
{
    b.at(p) = x & 255;
    b.at(p + 1) = x >> 8;
}
static void le32(Bytes &b, size_t p, uint32_t x)
{
    le16(b, p, x & 65535);
    le16(b, p + 2, x >> 16);
}
static void be32(Bytes &b, size_t p, uint32_t x)
{
    b.at(p) = x >> 24;
    b.at(p + 1) = x >> 16;
    b.at(p + 2) = x >> 8;
    b.at(p + 3) = x;
}
static void append(Bytes &b, const Bytes &v) { b.insert(b.end(), v.begin(), v.end()); }
static Bytes box(const char *type, const Bytes &data)
{
    Bytes b(8);
    be32(b, 0, (uint32_t)(8 + data.size()));
    for (int i = 0; i < 4; ++i) b[4 + i] = type[i];
    append(b, data);
    return b;
}
static Bytes ring(int layout, int x = -123)
{
    Bytes b(AF_CAMINFO_SIZE);
    b[0] = 0xbb;
    b[1] = layout == AF_LAYOUT_168 ? 0xbb : 0xcc;
    size_t r = layout == AF_LAYOUT_168 ? 2 : 0x24;
    b[r] = layout == AF_LAYOUT_168 ? 0x15 : layout == AF_LAYOUT_128_R3 ? 0x0d : 0x07;
    le32(b, r + (layout == AF_LAYOUT_128_R56 ? 12 : 8), 10000);
    if (layout != AF_LAYOUT_64) {
        size_t a = r + (layout == AF_LAYOUT_168 ? 0x94 : layout == AF_LAYOUT_128_R3 ? 0x4e : 0x46);
        le16(b, a, 3000);
        le16(b, a + 2, 2000);
        le16(b, a + 4, 400);
        le16(b, a + 6, 200);
    }
    if (layout != AF_LAYOUT_128_R56) {
        size_t raw = r + (layout == AF_LAYOUT_64 ? 0x30 : 0x70);
        le16(b, raw, (uint16_t)x);
        le16(b, raw + 2, 234);
    }
    if (layout == AF_LAYOUT_168) {
        b[r + 0x8f] = 0xa5;
        le16(b, r + 0x58, 1380);
    }
    if (layout == AF_LAYOUT_128_R3) b[r + 0x42] = 16;
    return b;
}
static std::vector<AfRecord> decode(int layout, const Bytes &b, int expected = 0, uint8_t marker = 0x0d)
{
    const char *why = "";
    std::vector<AfRecord> r;
    int rc = af_ring_decode(layout, marker, b.data(), b.size(), r, &why, nullptr, true);
    if (rc != expected) fprintf(stderr, "layout %d: status %d expected %d (%s)\n", layout, rc, expected, why);
    assert(rc == expected);
    return r;
}
static void test_layouts()
{
    for (int layout = AF_LAYOUT_168; layout <= AF_LAYOUT_64; ++layout) {
        Bytes b = ring(layout);
        auto r = decode(layout, b);
        assert(r[0].age_us == 0);
        assert(r[0].has_area == (layout != AF_LAYOUT_64));
        assert(r[0].has_raw == (layout != AF_LAYOUT_128_R56));
        if (r[0].has_area) assert(r[0].area[0] == 3000 && r[0].area[1] == 2000);
        if (r[0].has_raw) assert(r[0].raw[0] == -123 && r[0].raw[1] == 234);
        if (layout == AF_LAYOUT_168) assert(r[0].target_code == 5 && std::string(r[0].target) == "Eye");
        assert(r[0].focus == (layout == AF_LAYOUT_168 ? 1380 : 0));
        if (layout == AF_LAYOUT_128_R3) assert(r[0].target_code == 16 && !r[0].target);
        if (layout >= AF_LAYOUT_128_R56) assert(r[0].target_code == -1 && !r[0].target);
        std::string j = af_history_json(6000, 4000, "ctmd", layout, AfCrop{}, r);
        assert(j.find("\"af_width\":6000,\"af_height\":4000") != std::string::npos);
        const char *names[] = {"", "168", "128r3", "128r56", "64"};
        assert(j.find(std::string("\"layout\":\"") + names[layout] + "\"") != std::string::npos);
        assert(j.find("\"crop\":{\"margins\":null,\"aspect_code\":null,\"cropped_width\":null,"
                      "\"cropped_height\":null,\"cropped_left\":null,\"cropped_top\":null}") != std::string::npos);
        assert(j.find("\"target_code\":") != std::string::npos);
        assert(j.find(layout == AF_LAYOUT_168 ? "\"focus_mm\":1380}" : "\"focus_mm\":null}") != std::string::npos);
    }
    Bytes b = ring(AF_LAYOUT_168);
    le16(b, 2 + 0x94 + 4, 0);
    auto r = decode(AF_LAYOUT_168, b);
    assert(!r[0].has_area && r[0].has_raw && r[0].raw[0] == -123);
    le16(b, 2 + 0x70, 0x8000);
    le16(b, 2 + 0x72, 0x7fff);
    le16(b, 2 + 0x94, 8192);
    r = decode(AF_LAYOUT_168, b);
    assert(!r[0].has_area && r[0].raw[0] == -32768 && r[0].raw[1] == 32767);
    b[2 + 0x8f] = 0;
    r = decode(AF_LAYOUT_168, b);
    assert(!r[0].target && r[0].target_code == 0);
    for (uint32_t v : {65526u, 65500u, 65535u}) {
        le16(b, 2 + 0x58, (uint16_t)v);
        r = decode(AF_LAYOUT_168, b);
        assert(r[0].focus == AF_FOCUS_INF);
        assert(af_history_json(6000, 4000, "ctmd", AF_LAYOUT_168, AfCrop{}, r).find("\"focus_mm\":\"inf\"}") !=
               std::string::npos);
    }
    le16(b, 2 + 0x58, 65499);
    assert(decode(AF_LAYOUT_168, b)[0].focus == 65499);
    le16(b, 2 + 0x58, 0);
    assert(decode(AF_LAYOUT_168, b)[0].focus == 0);
    b[2 + 0x57] = 1;
    decode(AF_LAYOUT_168, b, CRXFAST_META_NA);
    b[2 + 0x57] = 0;
    b[2 + 0x78] = 1;
    decode(AF_LAYOUT_168, b, CRXFAST_META_NA);
    b[2 + 0x78] = 0;
    b[3] = 2;
    decode(AF_LAYOUT_168, b, CRXFAST_META_NA);

    b = ring(AF_LAYOUT_128_R3);
    le16(b, 0x24 + 0x4e + 4, 0);
    r = decode(AF_LAYOUT_128_R3, b);
    assert(!r[0].has_area && r[0].has_raw && r[0].target_code == 16);
    b[0x24 + 0x42] = 9;
    r = decode(AF_LAYOUT_128_R3, b);
    assert(!r[0].target && r[0].target_code == 9);
    le16(b, 0x24 + 0x4e, 8192);
    decode(AF_LAYOUT_128_R3, b, CRXFAST_META_NA);
    b = ring(AF_LAYOUT_128_R3);
    b[0x24] = 0x05;
    assert(decode(AF_LAYOUT_128_R3, b, 0, 0x05)[0].has_area);
    decode(AF_LAYOUT_128_R3, b, CRXFAST_META_NA, 0x0d);
    b = ring(AF_LAYOUT_128_R3);
    b[0x24] = 0x06;
    decode(AF_LAYOUT_128_R3, b, CRXFAST_META_NA);

    b = ring(AF_LAYOUT_128_R56);
    le16(b, 0x24 + 0x46 + 6, 0);
    decode(AF_LAYOUT_128_R56, b, CRXFAST_META_NA);
    b = ring(AF_LAYOUT_64, -4001);
    for (int i = 1; i < 32; ++i) le16(b, 0x24 + i * 64 + 0x30, (uint16_t)-4001);
    decode(AF_LAYOUT_64, b, CRXFAST_META_NA);
    b[0x24] = 0;
    decode(AF_LAYOUT_64, b, CRXFAST_META_NA);

    b = ring(AF_LAYOUT_168);
    b.pop_back();
    decode(AF_LAYOUT_168, b, CRXFAST_META_MALFORMED);
    b = ring(AF_LAYOUT_168);
    b[1] = 0xcc;
    decode(AF_LAYOUT_168, b, CRXFAST_META_MALFORMED);
    const char *why = "";
    std::vector<AfRecord> out;
    assert(af_ring_decode(AF_LAYOUT_168, 0, nullptr, AF_CAMINFO_SIZE, out, &why) == CRXFAST_META_MALFORMED);
    assert(af_ring_decode(AF_LAYOUT_NONE, 0, b.data(), b.size(), out, &why) == CRXFAST_META_NA);
}
static void test_time()
{
    Bytes b = ring(AF_LAYOUT_168);
    for (int i = 1; i < 4; ++i) std::copy(b.begin() + 2, b.begin() + 2 + 168, b.begin() + 2 + i * 168);
    le32(b, 2 + 8, 20);
    le32(b, 2 + 168 + 8, 20);
    le32(b, 2 + 2 * 168 + 8, 0xfffffff0u);
    le32(b, 2 + 3 * 168 + 8, 0xfffffff1u);
    auto r = decode(AF_LAYOUT_168, b);
    assert(r.size() == 3 && r[0].age_us == 0 && r[1].age_us == 0 && r[2].age_us == 36);
    b[2 + 168 + 0x57] = 1;
    r = decode(AF_LAYOUT_168, b);
    assert(r.size() == 2 && r[1].age_us == 36);

    b = ring(AF_LAYOUT_168);
    for (int i = 1; i < 4; ++i) std::copy(b.begin() + 2, b.begin() + 2 + 168, b.begin() + 2 + i * 168);
    le32(b, 2 + 8, 3500000);
    le32(b, 2 + 168 + 8, 3500000);
    le32(b, 2 + 2 * 168 + 8, 2000000);
    le32(b, 2 + 3 * 168 + 8, 2000001);
    r = decode(AF_LAYOUT_168, b);
    assert(r.size() == 3 && r[1].age_us == 0 && r[2].age_us == 1500000);
    assert(af_history_json(6000, 4000, "ctmd", AF_LAYOUT_168, AfCrop{}, r).find("\"age_ms\":1500.000") !=
           std::string::npos);

    le32(b, 2 + 8, 0xfffffff0u);
    le32(b, 2 + 168 + 8, 0x9ffffff0u);
    le32(b, 2 + 2 * 168 + 8, 0x3ffffff0u);
    le32(b, 2 + 3 * 168 + 8, 0xdffffff0u);
    r = decode(AF_LAYOUT_168, b);
    assert(r.size() == 4 && r[3].age_us == 0x120000000ull);
    assert(af_history_json(6000, 4000, "ctmd", AF_LAYOUT_168, AfCrop{}, r).find("\"age_ms\":4831838.208") !=
           std::string::npos);
    le32(b, 2 + 168 + 8, 0x7ffffff0u);
    assert(decode(AF_LAYOUT_168, b).size() == 1);

    b = ring(AF_LAYOUT_64);
    for (int i = 1; i < 3; ++i) std::copy(b.begin() + 0x24, b.begin() + 0x24 + 64, b.begin() + 0x24 + i * 64);
    le32(b, 0x24 + 2 * 64 + 8, 10001);
    r = decode(AF_LAYOUT_64, b);
    assert(r.size() == 2 && r[0].age_us == 0 && r[1].age_us == 0);
    le32(b, 0x24 + 64 + 8, 10000 - 1000001u);
    r = decode(AF_LAYOUT_64, b);
    assert(r.size() == 1);

    for (int layout : {AF_LAYOUT_128_R3, AF_LAYOUT_128_R56}) {
        b = ring(layout);
        std::copy(b.begin() + 0x24, b.begin() + 0x24 + 128, b.begin() + 0x24 + 128);
        std::copy(b.begin() + 0x24, b.begin() + 0x24 + 128, b.begin() + 0x24 + 256);
        size_t off = layout == AF_LAYOUT_128_R56 ? 12 : 8;
        le32(b, 0x24 + off, 20);
        le32(b, 0x24 + 128 + off, 20);
        le32(b, 0x24 + 256 + off, 0xfffffff0u);
        size_t area = layout == AF_LAYOUT_128_R56 ? 0x46 : 0x4e;
        le16(b, 0x24 + 128 + area + 6, 901);
        r = decode(layout, b);
        assert(r.size() == 3 && r[1].age_us == 0 && r[2].age_us == 36);
        assert(r[0].area[3] == 200 && r[1].area[3] == 901 && r[2].area[3] == 200);
        le32(b, 0x24 + off, 2000000);
        le32(b, 0x24 + 128 + off, 1000000);
        le32(b, 0x24 + 256 + off, 0xffffffffu);
        r = decode(layout, b);
        assert(r.size() == 2 && r[1].age_us == 1000000);
    }
}

/* A 112-byte R5 Mark II ring: header bb bb, n records of 112 bytes from 0x02 with marker 0x15, type 0, the stamp
 * falling by 33367 us per record, rate 30 at +0x18 and +0x1a, 0x20 at +0x57; record k has the area (4977 + k, 3016, 1678, 1679) at
 * +0x62 when `area` is set; the 32-byte head of a 19th record at 0x7e2 and aa bb at 0x802 as on the files. */
static Bytes ring112(size_t n = 18, bool area = true)
{
    Bytes b(AF_CAMINFO_SIZE);
    b[0] = b[1] = 0xbb;
    for (size_t k = 0; k < n || (n == 18 && k == 18); ++k) {
        size_t r = 2 + 112 * k;
        b[r] = 0x15;
        le32(b, r + 8, 9000000 - (uint32_t)k * 33367);
        if (k == 18) break;
        b[r + 0x18] = b[r + 0x1a] = 30;
        b[r + 0x57] = 0x20; /* 0x20 or 0x23 on every record of the sample files: never a 168-byte record */
        b[r + 0x6c] = 0x60;
        b[r + 0x6d] = 0xc1;
        if (area) {
            le16(b, r + 0x62, (uint16_t)(4977 + k));
            le16(b, r + 0x64, 3016);
            le16(b, r + 0x66, 1678);
            le16(b, r + 0x68, 1679);
        }
    }
    b[0x802] = 0xaa;
    b[0x803] = 0xbb;
    return b;
}
static void test_112()
{
    const char *why = "";
    std::vector<AfRecord> r;
    int used = 0;
    Bytes b = ring112();
    assert(af_ring_is_112(b.data(), b.size()));
    assert(af_ring_decode(AF_LAYOUT_168, 0, b.data(), b.size(), r, &why, &used, true) == 0 && used == AF_LAYOUT_112);
    assert(r.size() == 18 && r[17].age_us == 17 * 33367ull);
    for (size_t k = 0; k < r.size(); ++k)
        assert(r[k].has_area && !r[k].has_raw && r[k].area[0] == 4977 + k && r[k].area[3] == 1679 && !r[k].target &&
               r[k].target_code == -1 && r[k].focus == 0);
    std::string j = af_history_json(8192, 5464, "ctmd", used, AfCrop{}, r);
    assert(j.find("\"layout\":\"112\"") != std::string::npos);
    assert(j.find("{\"age_ms\":33.367,\"area\":{\"cx\":4978,\"cy\":3016,\"w\":1678,\"h\":1679},\"raw\":null,"
                  "\"target\":null,\"target_code\":null,\"focus_mm\":null}") != std::string::npos);
    /* a 168-layout body that never writes it (R1, R6 Mark III, R8 Mark II) does not read it */
    assert(af_ring_decode(AF_LAYOUT_168, 0, b.data(), b.size(), r, &why, &used) == CRXFAST_META_NA &&
           used == AF_LAYOUT_168 && r.empty());
    /* only the bodies of the 168-byte layout read it */
    decode(AF_LAYOUT_128_R3, b, CRXFAST_META_MALFORMED);
    /* records without an area are not listed; the next one takes its age from the last listed one */
    le16(b, 2 + 112 + 0x66, 0);
    le16(b, 2 + 224 + 0x62, 8192);
    r = decode(AF_LAYOUT_168, b);
    assert(r.size() == 16 && r[1].age_us == 3 * 33367ull && r[1].area[0] == 4980);
    /* no area anywhere: no usable record */
    b = ring112(18, false);
    assert(af_ring_is_112(b.data(), b.size()));
    assert(af_ring_decode(AF_LAYOUT_168, 0, b.data(), b.size(), r, &why, &used, true) == CRXFAST_META_NA &&
           used == AF_LAYOUT_112 && r.empty());
    /* a partly filled ring ends at the first slot without the marker; one record is too few */
    assert(decode(AF_LAYOUT_168, ring112(10)).size() == 10);
    b = ring112(1);
    assert(!af_ring_is_112(b.data(), b.size()));
    decode(AF_LAYOUT_168, b, CRXFAST_META_NA);
    /* the type byte of every record must be the first one's; a type above 1 is no ring */
    b = ring112();
    b[3 + 112 * 5] = 1;
    assert(decode(AF_LAYOUT_168, b).size() == 5);
    b = ring112();
    for (size_t k = 0; k < 18; ++k) b[3 + 112 * k] = 2;
    decode(AF_LAYOUT_168, b, CRXFAST_META_NA);
    /* any record that passes the 168-byte test decides for the 168-byte layout */
    b = ring112();
    b[2 + 168 * 3] = 0x15;
    b[3 + 168 * 3] = 0;
    b[2 + 168 * 3 + 0x57] = b[2 + 168 * 3 + 0x78] = 0;
    assert(!af_ring_is_112(b.data(), b.size()));
    assert(af_ring_decode(AF_LAYOUT_168, 0, b.data(), b.size(), r, &why, &used, true) == 0 && used == AF_LAYOUT_168);
    assert(r.size() == 1 && r[0].has_raw);
    /* a 168-byte ring is never read as 112 */
    b = ring(AF_LAYOUT_168);
    assert(!af_ring_is_112(b.data(), b.size()));
    assert(af_ring_decode(AF_LAYOUT_168, 0, b.data(), b.size(), r, &why, &used, true) == 0 && used == AF_LAYOUT_168);
}
/* An R7 CameraInfo block: header bb cc, bb bb at 0x22, aa bb at 0x824; n records of `stride` bytes from 0x24 with
 * marker 0x07, type byte `type`, counter +2 and the microsecond stamp +8 falling by `step` per record. Record k of a
 * 128-byte ring has the area (3000 + k, 2000, 400, 200) at +0x4e, the raw point (-100 + k, 50) at +0x70 and the
 * focus distance 2500 mm at +0x3e; record k of a 64-byte ring has the raw point (-100 + k, 50) at +0x30. */
static Bytes r7ring(size_t stride, uint8_t type, size_t n = 0, uint32_t t0 = 5000000, uint32_t step = 16683)
{
    Bytes b(AF_CAMINFO_SIZE);
    b[0] = 0xbb;
    b[1] = 0xcc;
    b[0x22] = b[0x23] = 0xbb;
    b[0x824] = 0xaa;
    b[0x825] = 0xbb;
    if (!n) n = 2048 / stride;
    for (size_t k = 0; k < n; ++k) {
        size_t r = 0x24 + k * stride;
        b[r] = 0x07;
        b[r + 1] = type;
        le16(b, r + 2, (uint16_t)(600 - k));
        le32(b, r + 8, t0 - (uint32_t)k * step);
        b[r + 0x11] = 60;
        size_t raw = r + (stride == 128 ? 0x70 : 0x30);
        le16(b, raw, (uint16_t)(-100 + (int)k));
        le16(b, raw + 2, 50);
        if (stride == 128) {
            le16(b, r + 0x3e, 2500);
            le16(b, r + 0x4e, (uint16_t)(3000 + k));
            le16(b, r + 0x50, 2000);
            le16(b, r + 0x52, 400);
            le16(b, r + 0x54, 200);
        }
    }
    return b;
}
static void test_r7()
{
    for (size_t stride : {128, 64}) {
        Bytes b = r7ring(stride, stride == 64 ? 2 : 0);
        auto r = decode(AF_LAYOUT_R7, b, 0, 0x07);
        assert(r.size() == 2048 / stride);
        for (size_t k = 0; k < r.size(); ++k) {
            assert(r[k].age_us == 16683 * k);
            assert(r[k].has_raw && r[k].raw[0] == -100 + (int)k && r[k].raw[1] == 50);
            assert(r[k].has_area == (stride == 128) && !r[k].target && r[k].target_code == -1);
            if (stride == 128)
                assert(r[k].area[0] == 3000 + k && r[k].area[1] == 2000 && r[k].area[2] == 400 && r[k].area[3] == 200);
        }
        std::string j = af_history_json(6000, 4000, "ctmd", AF_LAYOUT_R7, AfCrop{}, r);
        assert(j.find("\"layout\":\"r7\"") != std::string::npos);
        assert(j.find(stride == 128
                          ? "{\"age_ms\":16.683,\"area\":{\"cx\":3001,\"cy\":2000,\"w\":400,\"h\":200},"
                            "\"raw\":{\"x\":-99,\"y\":50},\"target\":null,\"target_code\":null,\"focus_mm\":2500}"
                          : "{\"age_ms\":16.683,\"area\":null,\"raw\":{\"x\":-99,\"y\":50},\"target\":null,"
                            "\"target_code\":null,\"focus_mm\":null}") != std::string::npos);
        for (size_t k = 0; k < r.size(); ++k) assert(r[k].focus == (stride == 128 ? 2500 : 0));
    }
    {
        /* the R7 focus distance: 0 is none, 0x3ff6 is infinity, every other value is mm */
        Bytes f = r7ring(128, 0);
        le16(f, 0x24 + 0x3e, 0x3ff6);
        le16(f, 0x24 + 128 + 0x3e, 0);
        le16(f, 0x24 + 256 + 0x3e, 0x3ff7);
        auto q = decode(AF_LAYOUT_R7, f, 0, 0x07);
        assert(q[0].focus == AF_FOCUS_INF && q[1].focus == 0 && q[2].focus == 0x3ff7);
        std::string j = af_history_json(6000, 4000, "ctmd", AF_LAYOUT_R7, AfCrop{}, q);
        assert(j.find("\"focus_mm\":\"inf\"}") != std::string::npos &&
               j.find("\"focus_mm\":null}") != std::string::npos);
    }
    /* 128-byte records: w or h 0 is no box but keeps the raw point; a value >= 8192 skips the record, raw included,
     * and the next listed record takes the age from the last listed one */
    Bytes b = r7ring(128, 0);
    le16(b, 0x24 + 128 * 2 + 0x52, 0);
    le16(b, 0x24 + 128 * 4 + 0x50, 8192);
    auto r = decode(AF_LAYOUT_R7, b, 0, 0x07);
    assert(r.size() == 15 && !r[2].has_area && r[2].has_raw && r[2].raw[0] == -98);
    assert(r[3].age_us == 3 * 16683 && r[4].age_us == 5 * 16683 && r[4].area[0] == 3005);
    /* every 128-byte record ambiguous: no usable record */
    b = r7ring(128, 0, 3);
    for (size_t k = 0; k < 3; ++k) le16(b, 0x24 + 128 * k + 0x4e, 9000);
    decode(AF_LAYOUT_R7, b, CRXFAST_META_NA, 0x07);
    /* 64-byte records: |x| or |y| over 4000 is junk and skipped; 4000 itself is kept */
    b = r7ring(64, 2);
    le16(b, 0x24 + 64 * 0 + 0x30, (uint16_t)-4001);
    le16(b, 0x24 + 64 * 3 + 0x32, 4001);
    le16(b, 0x24 + 64 * 5 + 0x30, 4000);
    r = decode(AF_LAYOUT_R7, b, 0, 0x07);
    assert(r.size() == 30 && r[0].age_us == 0 && r[0].raw[0] == -99 && r[2].age_us == 3 * 16683);
    assert(r[3].raw[0] == 4000 && !r[3].has_area);
    b = r7ring(64, 2);
    for (size_t k = 0; k < 32; ++k) le16(b, 0x24 + 64 * k + 0x30, 5000);
    decode(AF_LAYOUT_R7, b, CRXFAST_META_NA, 0x07);
    /* a 128-byte ring whose half slots start with the marker but another type byte is still 128 */
    b = r7ring(128, 2);
    for (size_t k = 0; k < 16; ++k) b[0x24 + 64 + 128 * k] = 0x07, b[0x24 + 64 + 128 * k + 1] = 0xc6;
    assert(decode(AF_LAYOUT_R7, b, 0, 0x07).size() == 16);
    /* one half slot that looks like a record makes the stride ambiguous */
    b = r7ring(128, 2);
    b[0x24 + 64 + 128 * 5] = 0x07, b[0x24 + 64 + 128 * 5 + 1] = 2;
    decode(AF_LAYOUT_R7, b, CRXFAST_META_NA, 0x07);
    /* a partly filled 64-byte ring is refused as ambiguous */
    decode(AF_LAYOUT_R7, r7ring(64, 2, 28), CRXFAST_META_NA, 0x07);
    /* a partly filled 128-byte ring ends at the first slot without the marker */
    assert(decode(AF_LAYOUT_R7, r7ring(128, 0, 9), 0, 0x07).size() == 9);
    /* a type change or a step over 1 s ends the ring; a counter wrap does not */
    b = r7ring(128, 0);
    b[0x24 + 128 * 6 + 1] = 2;
    assert(decode(AF_LAYOUT_R7, b, 0, 0x07).size() == 6);
    b = r7ring(128, 0);
    le32(b, 0x24 + 128 * 3 + 8, 5000000 - 2 * 16683 - 1000001);
    assert(decode(AF_LAYOUT_R7, b, 0, 0x07).size() == 3);
    r = decode(AF_LAYOUT_R7, r7ring(128, 0, 0, 20000), 0, 0x07);
    assert(r.size() == 16 && r[15].age_us == 15 * 16683);
    /* block checks: the first marker, the two header pairs and the trailer */
    b = r7ring(128, 0);
    b[0x24] = 0;
    decode(AF_LAYOUT_R7, b, CRXFAST_META_NA, 0x07);
    for (size_t at : {0x01, 0x22, 0x23, 0x824, 0x825}) {
        b = r7ring(128, 0);
        b[at] = 0;
        decode(AF_LAYOUT_R7, b, CRXFAST_META_MALFORMED, 0x07);
    }
    b = r7ring(128, 0);
    b.pop_back();
    decode(AF_LAYOUT_R7, b, CRXFAST_META_MALFORMED, 0x07);
}

static Bytes tiff_header(size_t n, unsigned count)
{
    Bytes t(n);
    t[0] = t[1] = 'I';
    le16(t, 2, 42);
    le32(t, 4, 8);
    le16(t, 8, (uint16_t)count);
    return t;
}
static void entry(Bytes &t, size_t p, unsigned tag, unsigned type, unsigned count, unsigned off)
{
    le16(t, p, (uint16_t)tag);
    le16(t, p + 2, (uint16_t)type);
    le32(t, p + 4, count);
    le32(t, p + 8, off);
}
static Bytes model_tiff(const std::string &model)
{
    size_t off = 26;
    Bytes t = tiff_header(off + model.size() + 1, 1);
    entry(t, 10, 0x110, 2, (unsigned)model.size() + 1, (unsigned)off);
    std::copy(model.begin(), model.end(), t.begin() + off);
    return t;
}
enum AfTags {
    AF2_ONLY,
    AF_BOTH_EQUAL,
    AF_BOTH_DIFFER,
    AF3_ONLY,
    AF_BOTH_INVALID3,
    AF_BOTH_ZERO3,
    AF_NONE,
    AF2_EMPTY,
    AF2_ZERO_WIDTH,
    AF2_ZERO_HEIGHT,
    AF2_MALFORMED
};
enum CropTags {
    CROP_ABSENT,
    CROP_ZERO,
    CROP_VALUES,
    CROP_ONLY,
    ASPECT_ONLY,
    ASPECT_PARTIAL,
    ASPECT_ONE,
    ASPECT_EMPTY,
    CROP_SHORT,
    ASPECT_SHORT,
    CROP_BAD_TYPE,
    ASPECT_BAD_TYPE
};
static Bytes maker_tiff(const Bytes *ci, AfTags tags, CropTags crop_tags)
{
    bool has_af2 = tags != AF3_ONLY && tags != AF_NONE;
    bool has_af3 = tags == AF3_ONLY || tags == AF_BOTH_EQUAL || tags == AF_BOTH_DIFFER || tags == AF_BOTH_INVALID3 ||
                   tags == AF_BOTH_ZERO3;
    bool has_crop = crop_tags != CROP_ABSENT && crop_tags != ASPECT_ONLY && crop_tags != ASPECT_PARTIAL &&
                    crop_tags != ASPECT_ONE && crop_tags != ASPECT_EMPTY && crop_tags != ASPECT_SHORT &&
                    crop_tags != ASPECT_BAD_TYPE;
    bool has_aspect =
        crop_tags != CROP_ABSENT && crop_tags != CROP_ONLY && crop_tags != CROP_SHORT && crop_tags != CROP_BAD_TYPE;
    size_t off = 128, af = off + (ci ? ci->size() : 0);
    Bytes t = tiff_header(af + 16 * (has_af2 + has_af3) + 8 * has_crop + 20 * has_aspect,
                          (ci ? 1 : 0) + has_af2 + has_af3 + has_crop + has_aspect);
    size_t e = 10;
    if (ci) {
        entry(t, e, 0x000d, 7, (unsigned)ci->size(), (unsigned)off);
        std::copy(ci->begin(), ci->end(), t.begin() + off);
        e += 12;
    }
    if (has_af2) {
        entry(t, e, 0x0026, 7, 16, (unsigned)af);
        le16(t, af, tags == AF2_EMPTY ? 0 : tags == AF2_MALFORMED ? 12 : 16);
        le16(t, af + 12, tags == AF2_ZERO_WIDTH ? 0 : 6000);
        le16(t, af + 14, tags == AF2_ZERO_HEIGHT ? 0 : 4000);
        e += 12;
        af += 16;
    }
    if (has_af3) {
        entry(t, e, 0x003c, 7, 16, (unsigned)af);
        le16(t, af, tags == AF_BOTH_INVALID3 ? 12 : 16);
        le16(t, af + 12, tags == AF_BOTH_ZERO3 ? 0 : tags == AF_BOTH_DIFFER ? 7000 : 6000);
        le16(t, af + 14, tags == AF_BOTH_ZERO3 ? 0 : 4000);
        e += 12;
        af += 16;
    }
    if (has_crop) {
        unsigned count = crop_tags == CROP_BAD_TYPE ? 2 : crop_tags == CROP_SHORT ? 3 : 4;
        entry(t, e, 0x0098, crop_tags == CROP_BAD_TYPE ? 4 : 3, count, (unsigned)af);
        for (int i = 0; i < 4; i++) le16(t, af + 2 * i, crop_tags == CROP_VALUES ? (uint16_t)(10 * (i + 1)) : 0);
        e += 12;
        af += 8;
    }
    if (has_aspect) {
        unsigned count = crop_tags == ASPECT_BAD_TYPE  ? 10
                         : crop_tags == ASPECT_PARTIAL ? 3
                         : crop_tags == ASPECT_ONE     ? 1
                         : crop_tags == ASPECT_EMPTY   ? 0
                                                       : 5;
        entry(t, e, 0x009a, crop_tags == ASPECT_BAD_TYPE ? 3 : 4, count,
              (unsigned)(crop_tags == ASPECT_SHORT ? t.size() - 4 : af));
        if (crop_tags == ASPECT_ONE) le32(t, e + 8, 3);
        if (crop_tags != CROP_ZERO) {
            const uint32_t v[5] = {3, 6500, 4200, 99, 88};
            for (int i = 0; i < 5; i++) le32(t, af + 4 * i, v[i]);
        }
    }
    return t;
}
enum Track {
    NO_TRACK,
    NO_TAG,
    NO_RECORD,
    GOOD_TRACK,
    LATE_RECORD,
    BAD_RECORD,
    SHORT_BLOCK,
    BAD_TABLE,
    SHORT_SAMPLE,
    BAD_HEADER
};
static Bytes sample(const Bytes &ci, Track kind)
{
    Bytes t = tiff_header(kind == NO_TAG ? 14 : 26 + ci.size(), kind == NO_TAG ? 0 : 1);
    if (kind != NO_TAG) {
        entry(t, 10, 0x000d, 7, (unsigned)ci.size(), 26);
        std::copy(ci.begin(), ci.end(), t.begin() + 26);
        if (kind == SHORT_BLOCK) le32(t, 14, 4000);
        if (kind == BAD_HEADER) t[0] = 0;
    }
    Bytes s(20);
    append(s, t);
    le32(s, 0, kind == BAD_RECORD ? 999999 : (uint32_t)s.size());
    le16(s, 4, 8);
    if (kind == NO_RECORD) le16(s, 4, 9);
    if (kind == LATE_RECORD) {
        Bytes prefix(13000);
        le32(prefix, 0, (uint32_t)prefix.size());
        le16(prefix, 4, 9);
        append(prefix, s);
        return prefix;
    }
    return s;
}
static Bytes container(const std::string &model, const Bytes *cmt, const Bytes &ctmd, Track kind,
                       AfTags tags = AF2_ONLY, CropTags crop_tags = CROP_ABSENT)
{
    Bytes ftyp(8);
    std::copy_n("crx ", 4, ftyp.begin());
    Bytes file = box("ftyp", ftyp);
    append(file, box("CMT1", model_tiff(model)));
    append(file, box("CMT3", maker_tiff(cmt, tags, crop_tags)));
    Bytes s = sample(ctmd, kind);
    Bytes stbl;
    if (kind != NO_TRACK) {
        Bytes stsd(16);
        be32(stsd, 4, 1);
        be32(stsd, 8, 8);
        std::copy_n("CTMD", 4, stsd.begin() + 12);
        append(stbl, box("stsd", stsd));
        if (kind != BAD_TABLE) {
            Bytes stsz(12);
            be32(stsz, 4, (uint32_t)s.size() + (kind == SHORT_SAMPLE ? 32 : 0));
            be32(stsz, 8, 1);
            append(stbl, box("stsz", stsz));
        }
        Bytes stco(12);
        be32(stco, 4, 1);
        append(stbl, box("stco", stco));
    }
    Bytes moov = box("moov", box("trak", box("mdia", box("minf", box("stbl", stbl)))));
    if (kind != NO_TRACK) {
        for (size_t i = 4; i + 12 <= moov.size(); ++i)
            if (!memcmp(moov.data() + i, "stco", 4)) be32(moov, i + 12, (uint32_t)(file.size() + moov.size() + 8));
    }
    append(file, moov);
    append(file, box("mdat", s));
    return file;
}
static void write_fixture(const Bytes &file)
{
    std::ofstream f("test_afring_fixture.cr3", std::ios::binary | std::ios::trunc);
    assert(f);
    f.write((const char *)file.data(), (std::streamsize)file.size());
    assert(f.good());
}
static std::string api(int expected)
{
    int32_t n = -1;
    char buf[12000] = {};
    int rc = crxfast_af_history_path("test_afring_fixture.cr3", buf, sizeof buf, &n);
    if (rc != expected) fprintf(stderr, "status %d expected %d: %s\n", rc, expected, crxfast_last_error());
    assert(rc == expected);
    if (rc == 0) {
        assert(n == (int32_t)strlen(buf));
        int32_t need = 0;
        assert(crxfast_af_history_path("test_afring_fixture.cr3", nullptr, 0, &need) == IC_E_SMALL && need == n);
        return buf;
    }
    assert(n == 0);
    return "";
}
static void test_sources()
{
    struct Model {
        const char *name;
        int layout;
    };
    const Model models[] = {
        {"Canon EOS R1", AF_LAYOUT_168},         {"Canon EOS R5m2", AF_LAYOUT_168},
        {"Canon EOS R5 Mark II", AF_LAYOUT_168}, {"Canon EOS R6 Mark III", AF_LAYOUT_168},
        {"Canon EOS R8 Mark II", AF_LAYOUT_168}, {"Canon EOS R3", AF_LAYOUT_128_R3},
        {"Canon EOS R6m2", AF_LAYOUT_128_R3},    {"Canon EOS R6 Mark II", AF_LAYOUT_128_R3},
        {"Canon EOS R8", AF_LAYOUT_128_R3},      {"Canon EOS R50", AF_LAYOUT_128_R3},
        {"Canon EOS R5", AF_LAYOUT_128_R56},     {"Canon EOS R6", AF_LAYOUT_128_R56},
        {"Canon EOS R10", AF_LAYOUT_64},
    };
    for (const auto &m : models) {
        Bytes ct = ring(m.layout, -123), cm = ring(m.layout, 321);
        if (std::string(m.name) == "Canon EOS R3") ct[0x24] = cm[0x24] = 0x05;
        size_t area = m.layout == AF_LAYOUT_168 ? 2 + 0x94 : 0x24 + 0x46;
        if (m.layout == AF_LAYOUT_128_R3) area = 0x24 + 0x4e;
        if (m.layout != AF_LAYOUT_64) le16(cm, area, 3100);
        write_fixture(container(m.name, &cm, ct, GOOD_TRACK));
        std::string j = api(0);
        assert(j.find("\"source\":\"ctmd\"") != std::string::npos);
        const char *names[] = {"", "168", "128r3", "128r56", "64"};
        assert(j.find(std::string("\"layout\":\"") + names[m.layout] + "\"") != std::string::npos);
        assert(j.find(m.layout == AF_LAYOUT_128_R56 ? "\"cx\":3000" : "\"x\":-123") != std::string::npos);
        for (Track absent : {NO_TRACK, NO_TAG, NO_RECORD}) {
            write_fixture(container(m.name, &cm, ct, absent));
            j = api(0);
            assert(j.find("\"source\":\"cmt3\"") != std::string::npos);
            assert(j.find(m.layout == AF_LAYOUT_128_R56 ? "\"cx\":3100" : "\"x\":321") != std::string::npos);
        }
        write_fixture(container(m.name, &cm, ct, LATE_RECORD));
        j = api(0);
        assert(j.find("\"source\":\"ctmd\"") != std::string::npos);
        for (Track malformed : {BAD_RECORD, SHORT_BLOCK, BAD_TABLE, SHORT_SAMPLE, BAD_HEADER}) {
            write_fixture(container(m.name, &cm, ct, malformed));
            api(CRXFAST_META_MALFORMED);
        }
        Bytes bad = ct;
        bad[1] = 0;
        write_fixture(container(m.name, &cm, bad, GOOD_TRACK));
        api(CRXFAST_META_MALFORMED);
        write_fixture(container(m.name, nullptr, ct, NO_TRACK));
        api(CRXFAST_META_NA);
        Bytes short_cm = cm;
        short_cm.pop_back();
        write_fixture(container(m.name, &short_cm, ct, NO_TRACK));
        api(CRXFAST_META_MALFORMED);
        Bytes empty = ct;
        if (m.layout == AF_LAYOUT_168) empty[2] = 0;
        else if (m.layout == AF_LAYOUT_128_R3 || m.layout == AF_LAYOUT_64) empty[0x24] = 0;
        else le16(empty, 0x24 + 0x46 + 4, 0);
        write_fixture(container(m.name, &cm, empty, GOOD_TRACK));
        api(CRXFAST_META_NA);
    }
    Bytes ct = ring(AF_LAYOUT_168);
    write_fixture(container("Canon EOS R1", &ct, ct, GOOD_TRACK, AF_BOTH_EQUAL));
    assert(api(0).find("\"af_width\":6000,\"af_height\":4000") != std::string::npos);
    write_fixture(container("Canon EOS R1", &ct, ct, GOOD_TRACK, AF_BOTH_DIFFER));
    api(CRXFAST_AF_GEOMETRY_UNAVAILABLE);
    assert(std::string(crxfast_last_error()) == "AFInfo2 and AFInfo3 image sizes differ; ring geometry is ambiguous");
    for (AfTags tags : {AF3_ONLY, AF_NONE, AF2_EMPTY, AF2_ZERO_WIDTH, AF2_ZERO_HEIGHT}) {
        write_fixture(container("Canon EOS R1", &ct, ct, GOOD_TRACK, tags));
        api(CRXFAST_AF_GEOMETRY_UNAVAILABLE);
        assert(std::string(crxfast_last_error()) == "AFInfo2 image dimensions unavailable");
    }
    write_fixture(container("Canon EOS R1", &ct, ct, GOOD_TRACK, AF2_MALFORMED));
    api(CRXFAST_META_MALFORMED);
    Bytes empty = ct;
    empty[2] = 0;
    write_fixture(container("Canon EOS R1", &ct, empty, GOOD_TRACK, AF_NONE));
    api(CRXFAST_META_NA);
    for (AfTags tags : {AF_BOTH_INVALID3, AF_BOTH_ZERO3}) {
        write_fixture(container("Canon EOS R1", &ct, ct, GOOD_TRACK, tags));
        api(0);
    }
    write_fixture(container("Canon EOS R1", &ct, ct, GOOD_TRACK, AF2_ONLY, CROP_ZERO));
    std::string j = api(0);
    assert(j.find("\"crop\":{\"margins\":[0,0,0,0],\"aspect_code\":0,\"cropped_width\":0,"
                  "\"cropped_height\":0,\"cropped_left\":0,\"cropped_top\":0}") != std::string::npos);
    write_fixture(container("Canon EOS R1", &ct, ct, GOOD_TRACK, AF2_ONLY, CROP_VALUES));
    j = api(0);
    assert(j.find("\"crop\":{\"margins\":[10,20,30,40],\"aspect_code\":3,\"cropped_width\":6500,"
                  "\"cropped_height\":4200,\"cropped_left\":99,\"cropped_top\":88}") != std::string::npos);
    write_fixture(container("Canon EOS R1", &ct, ct, GOOD_TRACK, AF2_ONLY, CROP_ONLY));
    j = api(0);
    assert(j.find("\"margins\":[0,0,0,0],\"aspect_code\":null") != std::string::npos);
    write_fixture(container("Canon EOS R1", &ct, ct, GOOD_TRACK, AF2_ONLY, ASPECT_ONLY));
    j = api(0);
    assert(j.find("\"margins\":null,\"aspect_code\":3,\"cropped_width\":6500") != std::string::npos);
    write_fixture(container("Canon EOS R1", &ct, ct, GOOD_TRACK, AF2_ONLY, ASPECT_PARTIAL));
    j = api(0);
    assert(j.find("\"cropped_height\":4200,\"cropped_left\":null,\"cropped_top\":null") != std::string::npos);
    write_fixture(container("Canon EOS R1", &ct, ct, GOOD_TRACK, AF2_ONLY, ASPECT_ONE));
    j = api(0);
    assert(j.find("\"aspect_code\":3,\"cropped_width\":null,\"cropped_height\":null,"
                  "\"cropped_left\":null,\"cropped_top\":null") != std::string::npos);
    for (CropTags tags : {CROP_SHORT, ASPECT_SHORT, ASPECT_EMPTY, CROP_BAD_TYPE, ASPECT_BAD_TYPE}) {
        write_fixture(container("Canon EOS R1", &ct, ct, GOOD_TRACK, AF2_ONLY, tags));
        api(CRXFAST_META_MALFORMED);
    }
    Bytes r7 = r7ring(128, 0), r7cm = r7ring(64, 2);
    write_fixture(container("Canon EOS R7", &r7cm, r7, GOOD_TRACK));
    j = api(0);
    assert(j.find("\"source\":\"ctmd\",\"layout\":\"r7\"") != std::string::npos);
    assert(j.find("{\"age_ms\":250.245,\"area\":{\"cx\":3015,\"cy\":2000,\"w\":400,\"h\":200},\"raw\":{\"x\":-85,"
                  "\"y\":50},\"target\":null,\"target_code\":null,\"focus_mm\":2500}]}") != std::string::npos);
    write_fixture(container("Canon EOS R7", &r7cm, r7, NO_TRACK));
    assert(api(0).find("\"source\":\"cmt3\",\"layout\":\"r7\"") != std::string::npos);
    write_fixture(container("Canon EOS R7", &ct, ct, GOOD_TRACK));
    api(CRXFAST_META_MALFORMED);
    for (const char *name : {"Canon EOS R7 Mark II", "Canon EOS R5 Mark III", "Canon EOS R6 Mark IV",
                             "Canon XEOS R5 Mark II", "Canon EOS R6 Mark II Extra"}) {
        write_fixture(container(name, &ct, ct, GOOD_TRACK));
        api(CRXFAST_META_NA);
    }
    write_fixture(Bytes(32));
    api(IC_E_FORMAT);
    int32_t n = 123;
    assert(crxfast_af_history_path(nullptr, nullptr, 0, &n) == IC_E_ARG && n == 0);
    assert(crxfast_af_history_path("test_afring_fixture.cr3", nullptr, 1, &n) == IC_E_ARG && n == 0);
    assert(crxfast_af_history_path("test_afring_fixture.cr3", nullptr, -1, &n) == IC_E_ARG && n == 0);
    assert(std::remove("test_afring_fixture.cr3") == 0);
}
static void test_real_zero_area(const char *path)
{
    char buf[12000] = {};
    int32_t n = 0;
    assert(crxfast_af_history_path(path, buf, sizeof buf, &n) == 0);
    std::string json(buf);
    assert(json.find("\"af_width\":8192,\"af_height\":5464") != std::string::npos);
    assert(json.find("\"age_ms\":0.000,\"area\":null,\"raw\":{\"x\":288,\"y\":576}") != std::string::npos);
    const char *ages[] = {"0.000",   "18.062",  "34.740",  "50.079",  "66.786",  "83.476",
                          "101.432", "117.184", "133.508", "150.504", "166.913", "183.911"};
    size_t count = 0, pos = 0;
    std::set<std::string> points;
    while ((pos = json.find("\"age_ms\":", pos)) != std::string::npos) {
        assert(count < 12);
        size_t end = json.find(",\"target\":", pos);
        assert(end != std::string::npos);
        std::string record = json.substr(pos, end - pos);
        assert(record.find(std::string("\"age_ms\":") + ages[count] + ",\"area\":null,\"raw\":{") == 0);
        points.insert(record.substr(record.find("\"raw\":")));
        ++count;
        pos = end;
    }
    assert(count == 12 && points.size() == 4);
    puts("Real zero-area raw points and times PASS (12 records, four points)");
}
static void test_real_unknown_targets(const char *path)
{
    char buf[12000] = {};
    int32_t n = 0;
    assert(crxfast_af_history_path(path, buf, sizeof buf, &n) == 0);
    std::string json(buf);
    assert(json.find("\"target\":null,\"target_code\":6") != std::string::npos);
    assert(json.find("\"w\":975,\"h\":3812") != std::string::npos);
    assert(json.find("\"w\":975,\"h\":2441") != std::string::npos);
    puts("Real unknown target code 6 and changing box heights PASS");
}
int main(int argc, char **argv)
{
    if (argc == 3 && std::string(argv[1]) == "--real-zero-area") {
        test_real_zero_area(argv[2]);
        return 0;
    }
    if (argc == 3 && std::string(argv[1]) == "--real-unknown-targets") {
        test_real_unknown_targets(argv[2]);
        return 0;
    }
    assert(argc == 1);
    std::ifstream existing("test_afring_fixture.cr3", std::ios::binary);
    assert(!existing.good());
    test_layouts();
    test_time();
    test_r7();
    test_112();
    test_sources();
    puts("AF ring synthetic tests PASS");
}

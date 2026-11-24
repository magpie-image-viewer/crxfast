/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast afring.cpp - the ring of AF tracking records of the Canon CameraInfo block (crxfast/afring.h).
 *
 * The decoder works on the 4608-byte CameraInfo block alone and knows five ring layouts; which one applies is decided
 * by the body (the Model of the CMT1 block), never by guessing from the bytes, and the block header must then agree
 * with it (the R7 record size, 64 or 128 bytes, is then read from the bytes; see af_ring_decode_r7). The layouts were
 * worked out by the ExifTool fork research of the Magpie project (offsets and validity rules as facts); the code here
 * is written from those facts alone. The R7 layout is unvalidated reverse engineering of the Magpie project (44 sample
 * files; see af_ring_decode_r7).
 *
 * Distributed under the GNU Lesser General Public License version 2.1 only (see LICENSE and NOTICE.md).
 */
#include "internal.h"

namespace crx {

namespace {

CRX_INLINE uint32_t le16(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8; }
CRX_INLINE uint32_t le32(const uint8_t *p)
{ return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
CRX_INLINE int16_t les16(const uint8_t *p)
{
    uint32_t v = le16(p);
    return (int16_t)(v < 0x8000 ? (int)v : (int)v - 0x10000);
}

const uint32_t AREA_LIMIT = 8192;       /* an area value at or above this is not a pixel size or position */
const uint32_t TIME_STEP_MAX = 1000000; /* maximum adjacent step for the 128- and 64-byte layouts, microseconds */
const int RAW_LIMIT_64 = 4000;          /* the 64-byte layout has no other validity test: |x| or |y| above is junk */

const char *const TARGET_NAME[6] = {nullptr, "None", "Head", "Body", "Face", "Eye"};
/* A target code 1 to 5 as its name; 0 (n/a) and anything else is NULL. */
const char *target_of(unsigned code) { return code >= 1 && code <= 5 ? TARGET_NAME[code] : nullptr; }

/* A u16 AF focus distance step (mm) as AfRecord::focus: 0 stays 0 (no distance yet), a value from `inf_lo` to
 * `inf_hi` (the infinity codes of the layout) is AF_FOCUS_INF. */
int focus_of(uint32_t v, uint32_t inf_lo, uint32_t inf_hi)
{ return v >= inf_lo && v <= inf_hi ? AF_FOCUS_INF : (int)v; }

/* The model ends in `tail` as a whole word. */
bool ends_word(const std::string &m, const char *tail)
{
    size_t n = strlen(tail);
    if (m.size() < n || m.compare(m.size() - n, n, tail) != 0) return false;
    return m.size() == n || !isalnum((unsigned char)m[m.size() - n - 1]);
}

struct BodyRow {
    const char *tail;
    int layout;
    uint8_t marker;
    bool ring112; /* the 112-byte ring was seen on this body's files (R5 Mark II only) */
};
/* Every body of which the ring layout was verified on sample files. A body that is not here is unsupported, however
 * much its block looks like one of the layouts. */
const BodyRow BODIES[] = {
    {"EOS R1", AF_LAYOUT_168, 0, false},         {"EOS R5m2", AF_LAYOUT_168, 0, true},
    {"EOS R5 Mark II", AF_LAYOUT_168, 0, true},  {"EOS R6 Mark III", AF_LAYOUT_168, 0, false},
    {"EOS R8 Mark II", AF_LAYOUT_168, 0, false}, {"EOS R3", AF_LAYOUT_128_R3, 0x05, false},
    {"EOS R6m2", AF_LAYOUT_128_R3, 0x0d, false}, {"EOS R6 Mark II", AF_LAYOUT_128_R3, 0x0d, false},
    {"EOS R8", AF_LAYOUT_128_R3, 0x0d, false},   {"EOS R50", AF_LAYOUT_128_R3, 0x0d, false},
    {"EOS R5", AF_LAYOUT_128_R56, 0, false},     {"EOS R6", AF_LAYOUT_128_R56, 0, false},
    {"EOS R10", AF_LAYOUT_64, 0, false},         {"EOS R7", AF_LAYOUT_R7, 0x07, false},
};

/* The R7 ring (layout "r7"; unvalidated reverse engineering on 44 sample files). Header bb cc at 0x00 and bb bb at
 * 0x22; records from 0x24 to 0x824, where aa bb follows (2048 bytes). A record has the marker 0x07 at +0, a type byte
 * at +1 (0 or 2 seen), two u16 frame counters at +2 and +4, the u32 microsecond stamp at +8 and a candidate
 * sampling-rate byte at +0x11; newest first. The stride is 128 bytes (16 records) in most files and 64 bytes (32
 * records) in some Manual Focus and One-Shot files. It is chosen per file, deterministically, from the odd half slots
 * 0x24 + 64 + 128 k (k = 0 to 15): 64 when every one of them starts with the marker and the type byte of the first
 * record, 128 when none does; a mix is ambiguous and the ring is refused (CRXFAST_META_NA). The walk ends at the first
 * record whose marker or type differs from the first record's, or at an adjacent step over 1 s between listed records.
 * Positions, as in the R3 family and the R10: a 128-byte record has the area at +0x4e (u16 cx, cy, w, h, AF image px;
 * w or h 0 = no box; a value >= 8192 makes the record ambiguous and it is skipped, raw point included) and the raw
 * point at +0x70/+0x72 (s16, relative to the AF image centre, meaning unverified); a 64-byte record has the raw point
 * at +0x30/+0x32 with the R10 rule (|x| or |y| over 4000 is junk and the record is skipped). The focus distance step
 * of a 128-byte record is at +0x3e (u16 mm, 0x3ff6 infinity, 0 none). No target field has been identified. Not read:
 * the counters, the rate byte, and the undecoded candidates (+0x10 = 9 on an extra
 * record at capture in AI Servo, which repeats the stamp of the next record and is listed like any other; +0x5c and
 * +0x12 as a detection flag). */
int af_ring_decode_r7(uint8_t marker, const uint8_t *ci, std::vector<AfRecord> &out, const char **why)
{
    const size_t start = 0x24, end = 0x824;
    if (ci[0x22] != 0xbb || ci[0x23] != 0xbb || ci[end] != 0xaa || ci[end + 1] != 0xbb) {
        *why = "CameraInfo header does not match the AF ring layout of the body";
        return CRXFAST_META_MALFORMED;
    }
    if (ci[start] != marker) {
        *why = "no AF ring record";
        return CRXFAST_META_NA;
    }
    const uint8_t type = ci[start + 1];
    int odd = 0;
    for (size_t k = 0; k < 16; k++) {
        const uint8_t *h = ci + start + 64 + 128 * k;
        odd += h[0] == marker && h[1] == type;
    }
    if (odd != 0 && odd != 16) {
        *why = "R7 AF ring stride is ambiguous (64 or 128 bytes)";
        return CRXFAST_META_NA;
    }
    const size_t rsz = odd ? 64 : 128, count = (end - start) / rsz;
    bool have = false;
    uint32_t t_prev = 0;
    uint64_t age_us = 0;
    for (size_t i = 0; i < count; i++) {
        const uint8_t *r = ci + start + i * rsz;
        if (r[0] != marker || r[1] != type) break;
        uint32_t t = le32(r + 8);
        uint32_t step = have ? (uint32_t)(t_prev - t) : 0;
        if (step > TIME_STEP_MAX) break;
        AfRecord rec;
        memset(&rec, 0, sizeof rec);
        rec.target_code = -1;
        if (rsz == 128) {
            uint32_t a[4];
            for (int k = 0; k < 4; k++) a[k] = le16(r + 0x4e + 2 * k);
            if (a[0] >= AREA_LIMIT || a[1] >= AREA_LIMIT || a[2] >= AREA_LIMIT || a[3] >= AREA_LIMIT) continue;
            rec.has_area = a[2] && a[3];
            if (rec.has_area)
                for (int k = 0; k < 4; k++) rec.area[k] = (uint16_t)a[k];
            rec.has_raw = true;
            rec.raw[0] = les16(r + 0x70);
            rec.raw[1] = les16(r + 0x72);
            rec.focus = focus_of(le16(r + 0x3e), 0x3ff6, 0x3ff6);
        } else {
            int x = les16(r + 0x30), y = les16(r + 0x32);
            if (x > RAW_LIMIT_64 || x < -RAW_LIMIT_64 || y > RAW_LIMIT_64 || y < -RAW_LIMIT_64) continue;
            rec.has_raw = true;
            rec.raw[0] = (int16_t)x;
            rec.raw[1] = (int16_t)y;
        }
        have = true;
        t_prev = t;
        age_us += step;
        rec.age_us = age_us;
        out.push_back(rec);
    }
    if (out.empty()) {
        *why = "no valid AF ring record";
        return CRXFAST_META_NA;
    }
    return 0;
}

/* The 168-byte record test: marker 0x15, type 0 or 1, zero bytes at 0x57 and 0x78 (records of another layout fail). */
bool valid_168(const uint8_t *r) { return r[0] == 0x15 && r[1] <= 1 && r[0x57] == 0 && r[0x78] == 0; }

const size_t RING112_COUNT = 18; /* records of 112 bytes from 0x02 (to 0x7e2, the end of the 168-byte ring too) */

/* The number of consecutive 112-byte records from 0x02: marker 0x15 and the type byte (0 or 1) of the first. */
size_t count_112(const uint8_t *ci)
{
    if (ci[2] != 0x15 || ci[3] > 1) return 0;
    size_t k = 0;
    while (k < RING112_COUNT && ci[2 + 112 * k] == 0x15 && ci[3 + 112 * k] == ci[3]) k++;
    return k;
}

/* The second R5 Mark II ring (layout "112"; unvalidated reverse engineering of the Magpie project on 3442 R5 Mark II
 * files, among them every file with MeasuredEV < 0 and every Manual Focus file of the sample; the ExifTool fork notes
 * it as the 112-byte records of firmware 1.0.0 and of frames where the AF area did not move). Same block header
 * (bb bb) and start (0x02) as the 168-byte ring, 18 records of 112 bytes up to 0x7e2, newest first, at least two
 * needed; a record has the marker 0x15 at +0, the type byte at +1 (0 seen), the u32 microsecond stamp at +8 and the
 * sampling-rate bytes at +0x18 and +0x1a. The walk ends at the first record whose marker or type differs, and the
 * stamps follow the 168-byte rule (modular steps, no 1 s cap, half a counter cycle ends the list). The tail of the
 * record is the tail of the 168-byte record 0x32 bytes earlier: the tracked area at +0x62 (u16 cx, cy, w, h, AF image
 * px; 168: +0x94); w or h 0, or a value >= 8192, is no area, and a record without an area is not listed (no other
 * geometry is output). On the sample the area agreed with the AFInfo2 box within 71 AF image px in centre and size
 * in all 250 files that have one, but those 250 files hold one box of one scene, so the agreement is one data point.
 * Not output: a raw point (two candidates, +0x30/+0x32 and +0x34/+0x36, s16 relative to the AF image centre, cannot
 * be told apart against AFInfo2, and the latter equals the AFInfo2 point, unlike the 168-byte raw point), the target
 * (candidate +0x5d low nibble, 168: +0x8f; not verified), and a focus distance (no field matched the lens data). */
int af_ring_decode_112(const uint8_t *ci, std::vector<AfRecord> &out, const char **why)
{
    const size_t count = count_112(ci);
    if (count < 2) {
        *why = "no AF ring record";
        return CRXFAST_META_NA;
    }
    bool have = false;
    uint32_t t_prev = 0;
    uint64_t age_us = 0;
    for (size_t i = 0; i < count; i++) {
        const uint8_t *r = ci + 2 + 112 * i;
        uint32_t t = le32(r + 8);
        uint32_t step = have ? (uint32_t)(t_prev - t) : 0;
        if (have && step >= 0x80000000u) break;
        uint32_t a[4];
        for (int k = 0; k < 4; k++) a[k] = le16(r + 0x62 + 2 * k);
        if (!a[2] || !a[3] || a[0] >= AREA_LIMIT || a[1] >= AREA_LIMIT || a[2] >= AREA_LIMIT || a[3] >= AREA_LIMIT)
            continue;
        AfRecord rec;
        memset(&rec, 0, sizeof rec);
        rec.target_code = -1;
        rec.has_area = true;
        for (int k = 0; k < 4; k++) rec.area[k] = (uint16_t)a[k];
        have = true;
        t_prev = t;
        age_us += step;
        rec.age_us = age_us;
        out.push_back(rec);
    }
    if (out.empty()) {
        *why = "no AF ring record with a tracked area";
        return CRXFAST_META_NA;
    }
    return 0;
}

} // namespace

bool af_ring_is_112(const uint8_t *ci, size_t n)
{
    if (!ci || n < 2 + 12 * 168) return false;
    for (size_t i = 0; i < 12; i++)
        if (valid_168(ci + 2 + 168 * i)) return false;
    return count_112(ci) >= 2;
}

bool af_body_of_model(const std::string &model, AfBody *b)
{
    for (const BodyRow &r : BODIES)
        if (ends_word(model, r.tail)) {
            b->layout = r.layout;
            b->marker = r.marker;
            b->ring112 = r.ring112;
            return true;
        }
    return false;
}

int af_ring_decode(int layout, uint8_t marker, const uint8_t *ci, size_t n, std::vector<AfRecord> &out,
                   const char **why, int *decoded, bool ring112)
{
    out.clear();
    if (decoded) *decoded = layout;
    size_t start = 0, rsz = 0, count = 0;
    uint8_t h1 = 0;
    switch (layout) {
    case AF_LAYOUT_168: start = 2, rsz = 168, count = 12, h1 = 0xbb; break;
    case AF_LAYOUT_128_R3:
    case AF_LAYOUT_128_R56: start = 0x24, rsz = 128, count = 16, h1 = 0xcc; break;
    case AF_LAYOUT_64: start = 0x24, rsz = 64, count = 32, h1 = 0xcc; break;
    case AF_LAYOUT_R7: h1 = 0xcc; break;
    default: *why = "no AF ring layout"; return CRXFAST_META_NA;
    }
    if (!ci || n != AF_CAMINFO_SIZE) {
        *why = "CameraInfo block is not 4608 bytes";
        return CRXFAST_META_MALFORMED;
    }
    if (ci[0] != 0xbb || ci[1] != h1) {
        *why = "CameraInfo header does not match the AF ring layout of the body";
        return CRXFAST_META_MALFORMED;
    }
    if (layout == AF_LAYOUT_R7) return af_ring_decode_r7(marker, ci, out, why);
    if (layout == AF_LAYOUT_64 && ci[start] != 0x07) { /* the marker of the first record stands for the ring */
        *why = "no AF ring record";
        return CRXFAST_META_NA;
    }
    bool have = false;
    uint32_t t_prev = 0;
    uint64_t age_us = 0;
    for (size_t i = 0; i < count; i++) {
        const uint8_t *r = ci + start + i * rsz;
        AfRecord rec;
        memset(&rec, 0, sizeof rec);
        rec.target_code = -1;
        uint32_t t = 0;
        bool ring_end = false;
        switch (layout) {
        case AF_LAYOUT_168:
            /* a record of another layout (older firmware, some frames without AF movement) is skipped */
            if (!valid_168(r)) continue;
            t = le32(r + 8);
            break;
        case AF_LAYOUT_128_R3:
            if (r[0] != marker) { /* the ring ends at the first record without the body's verified marker */
                ring_end = true;
                break;
            }
            t = le32(r + 8);
            break;
        case AF_LAYOUT_128_R56: t = le32(r + 0x0c); break;
        default: t = le32(r + 8); break;
        }
        if (ring_end) break;
        /* A modular backward step of half a counter cycle or more is indistinguishable from a forward time. */
        uint32_t step = have ? (uint32_t)(t_prev - t) : 0;
        if (have && (layout == AF_LAYOUT_168 ? step >= 0x80000000u : step > TIME_STEP_MAX)) break;
        switch (layout) {
        case AF_LAYOUT_168: {
            uint32_t a[4];
            for (int k = 0; k < 4; k++) a[k] = le16(r + 0x94 + 2 * k);
            rec.has_area =
                a[2] && a[3] && a[0] < AREA_LIMIT && a[1] < AREA_LIMIT && a[2] < AREA_LIMIT && a[3] < AREA_LIMIT;
            if (rec.has_area)
                for (int k = 0; k < 4; k++) rec.area[k] = (uint16_t)a[k];
            rec.has_raw = true;
            rec.raw[0] = les16(r + 0x70);
            rec.raw[1] = les16(r + 0x72);
            rec.target_code = r[0x8f] & 0x0f;
            rec.target = target_of(rec.target_code);
            rec.focus = focus_of(le16(r + 0x58), 65500, 0xffff);
            break;
        }
        case AF_LAYOUT_128_R3: {
            uint32_t a[4];
            for (int k = 0; k < 4; k++) a[k] = le16(r + 0x4e + 2 * k);
            /* a value that cannot be an area marks a record of another layout, whose raw centre is not trusted */
            if (a[0] >= AREA_LIMIT || a[1] >= AREA_LIMIT || a[2] >= AREA_LIMIT || a[3] >= AREA_LIMIT) continue;
            rec.has_area = a[2] && a[3];
            if (rec.has_area)
                for (int k = 0; k < 4; k++) rec.area[k] = (uint16_t)a[k];
            rec.has_raw = true;
            rec.raw[0] = les16(r + 0x70);
            rec.raw[1] = les16(r + 0x72);
            rec.target_code = r[0x42];
            rec.target = target_of(rec.target_code);
            break;
        }
        case AF_LAYOUT_128_R56: {
            uint32_t a[4];
            for (int k = 0; k < 4; k++) a[k] = le16(r + 0x46 + 2 * k);
            if (a[0] >= AREA_LIMIT || a[1] >= AREA_LIMIT || a[2] >= AREA_LIMIT || a[3] >= AREA_LIMIT) continue;
            if (!a[2] || !a[3]) continue;
            rec.has_area = true;
            for (int k = 0; k < 4; k++) rec.area[k] = (uint16_t)a[k];
            break;
        }
        default: {
            int x = les16(r + 0x30), y = les16(r + 0x32);
            if (x > RAW_LIMIT_64 || x < -RAW_LIMIT_64 || y > RAW_LIMIT_64 || y < -RAW_LIMIT_64) continue;
            rec.has_raw = true;
            rec.raw[0] = (int16_t)x;
            rec.raw[1] = (int16_t)y;
            break;
        }
        }
        if (!rec.has_area && !rec.has_raw) continue;
        have = true;
        t_prev = t;
        age_us += step;
        rec.age_us = age_us;
        out.push_back(rec);
    }
    /* a 168-layout body that may write the 112-byte ring and whose block has no 168-byte record: that ring, if the
     * block holds one */
    if (out.empty() && layout == AF_LAYOUT_168 && ring112 && count_112(ci) >= 2) {
        if (decoded) *decoded = AF_LAYOUT_112;
        return af_ring_decode_112(ci, out, why);
    }
    if (out.empty()) {
        *why = "no valid AF ring record";
        return CRXFAST_META_NA;
    }
    return 0;
}

std::string af_history_json(int width, int height, const char *source, int layout, const AfCrop &crop,
                            const std::vector<AfRecord> &recs)
{
    const char *layout_name = layout == AF_LAYOUT_168       ? "168"
                              : layout == AF_LAYOUT_128_R3  ? "128r3"
                              : layout == AF_LAYOUT_128_R56 ? "128r56"
                              : layout == AF_LAYOUT_R7      ? "r7"
                              : layout == AF_LAYOUT_112     ? "112"
                                                            : "64";
    std::string s = "{\"af_width\":" + std::to_string(width) + ",\"af_height\":" + std::to_string(height) +
                    ",\"source\":\"" + source + "\",\"layout\":\"" + layout_name + "\",\"crop\":{\"margins\":";
    if (crop.has_margins) {
        s += "[";
        for (int i = 0; i < 4; i++) s += (i ? "," : "") + std::to_string(crop.margins[i]);
        s += "]";
    } else s += "null";
    const char *keys[] = {"aspect_code", "cropped_width", "cropped_height", "cropped_left", "cropped_top"};
    for (int i = 0; i < 5; i++) {
        s += ",\"";
        s += keys[i];
        s += "\":";
        s += crop.has_aspect[i] ? std::to_string(crop.aspect[i]) : "null";
    }
    s += "},\"records\":[";
    char b[160];
    for (size_t i = 0; i < recs.size(); i++) {
        const AfRecord &r = recs[i];
        snprintf(b, sizeof b, "%s{\"age_ms\":%llu.%03u,\"area\":", i ? "," : "", (unsigned long long)(r.age_us / 1000),
                 (unsigned)(r.age_us % 1000));
        s += b;
        if (r.has_area) {
            snprintf(b, sizeof b, "{\"cx\":%u,\"cy\":%u,\"w\":%u,\"h\":%u}", (unsigned)r.area[0], (unsigned)r.area[1],
                     (unsigned)r.area[2], (unsigned)r.area[3]);
            s += b;
        } else s += "null";
        if (r.has_raw) {
            snprintf(b, sizeof b, ",\"raw\":{\"x\":%d,\"y\":%d}", (int)r.raw[0], (int)r.raw[1]);
            s += b;
        } else s += ",\"raw\":null";
        s += ",\"target\":";
        s += r.target ? std::string("\"") + r.target + "\"" : "null";
        s += ",\"target_code\":";
        s += r.target_code >= 0 ? std::to_string(r.target_code) : "null";
        s += ",\"focus_mm\":";
        s += r.focus > 0 ? std::to_string(r.focus) : r.focus == AF_FOCUS_INF ? "\"inf\"" : "null";
        s += "}";
    }
    return s + "]}";
}

} // namespace crx

/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast ctmd.cpp - CTMD CameraInfo (R5 Mark II).
 *
 * Distributed under the GNU Lesser General Public License version 2.1 only (see LICENSE and NOTICE.md).
 */
#include "internal.h"

namespace crx {

/* ------------------------------------------------------------------ CTMD CameraInfo (R5 Mark II) */

/* Byte-order independent loads: they never assume the host's endianness or alignment. */
static CRX_INLINE uint32_t rd16(const uint8_t *p, bool be)
{ return be ? ((uint32_t)p[0] << 8 | p[1]) : ((uint32_t)p[1] << 8 | p[0]); }
static CRX_INLINE uint32_t rd32(const uint8_t *p, bool be)
{
    return be ? ((uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3])
              : ((uint32_t)p[3] << 24 | (uint32_t)p[2] << 16 | (uint32_t)p[1] << 8 | p[0]);
}

const int64_t CTMD_MOOV_MAX = 16 << 20; /* a moov box above this is not a CR3 header */
const int CTMD_FIRST_READ = 12288; /* bytes of the CTMD sample read first (the record list up to the IFD) */
const int CTMD_IFD_MAX = 4096; /* IFD entries read at most */
const uint32_t CAMINFO_MIN = 0x1123; /* smallest block that holds every field used (exiftool CameraInfoR5m2) */
const uint32_t CAMINFO_MAX = 65536;

/* One box inside a buffer: where its data starts and ends, and its 4-character type. */
struct Box {
    size_t data, end;
    uint32_t type;
};

const uint32_t FOURCC_moov = 0x6d6f6f76, FOURCC_trak = 0x7472616b, FOURCC_mdia = 0x6d646961, FOURCC_minf = 0x6d696e66,
               FOURCC_stbl = 0x7374626c, FOURCC_stsd = 0x73747364, FOURCC_stsz = 0x7374737a, FOURCC_co64 = 0x636f3634,
               FOURCC_stco = 0x7374636f, FOURCC_CTMD = 0x43544d44;

/* Reads the box header at buf[pos] (32-bit or 64-bit size; size 0 means up to limit). False when the box does not fit
 * in buf[pos, limit). */
static bool box_at(const uint8_t *buf, size_t pos, size_t limit, Box *b)
{
    if (pos > limit || limit - pos < 8) return false;
    uint64_t size = rd32(buf + pos, true);
    size_t hdr = 8;
    if (size == 1) {
        if (limit - pos < 16) return false;
        size = ((uint64_t)rd32(buf + pos + 8, true) << 32) | rd32(buf + pos + 12, true);
        hdr = 16;
    } else if (size == 0) size = limit - pos;
    if (size < hdr || size > limit - pos) return false;
    b->type = rd32(buf + pos + 4, true);
    b->data = pos + hdr;
    b->end = pos + (size_t)size;
    return true;
}

/* First child of type `type` in the container buf[from, to), or false. */
static bool find_child(const uint8_t *buf, size_t from, size_t to, uint32_t type, Box *out, bool *bad)
{
    for (size_t pos = from; pos < to;) {
        Box b;
        if (!box_at(buf, pos, to, &b)) {
            *bad = true;
            return false;
        }
        if (b.type == type) {
            *out = b;
            return true;
        }
        pos = b.end;
    }
    return false;
}

/* File offset and size of the first sample of the CTMD track, from the data of the moov box buf[0, n). The track is
 * the first trak whose stsd has a CTMD entry; its sample table gives the chunk offset (co64 or stco) and the size
 * (stsz). */
static int ctmd_sample(const uint8_t *buf, size_t n, int64_t *off, int64_t *size)
{
    bool bad = false;
    for (size_t pos = 0; pos < n;) {
        Box trak;
        if (!find_child(buf, pos, n, FOURCC_trak, &trak, &bad)) return bad ? CRXFAST_META_MALFORMED : CRXFAST_META_NA;
        pos = trak.end;
        Box mdia, minf, stbl, stsd, stsz, co;
        if (!find_child(buf, trak.data, trak.end, FOURCC_mdia, &mdia, &bad) ||
            !find_child(buf, mdia.data, mdia.end, FOURCC_minf, &minf, &bad) ||
            !find_child(buf, minf.data, minf.end, FOURCC_stbl, &stbl, &bad) ||
            !find_child(buf, stbl.data, stbl.end, FOURCC_stsd, &stsd, &bad)) {
            if (bad) return CRXFAST_META_MALFORMED;
            continue;
        }
        /* stsd: version/flags 4, entry count 4, then the first entry: size 4, type 4 */
        if (stsd.end - stsd.data < 16 || rd32(buf + stsd.data + 12, true) != FOURCC_CTMD) continue;
        uint32_t entry_size = rd32(buf + stsd.data + 8, true);
        if (!rd32(buf + stsd.data + 4, true) || entry_size < 8 || entry_size > stsd.end - stsd.data - 8)
            return CRXFAST_META_MALFORMED;
        if (!find_child(buf, stbl.data, stbl.end, FOURCC_stsz, &stsz, &bad) || stsz.end - stsz.data < 12)
            return CRXFAST_META_MALFORMED;
        if (!rd32(buf + stsz.data + 8, true)) return CRXFAST_META_MALFORMED;
        /* stsz: version/flags 4, uniform size 4, count 4, then one size per sample */
        uint32_t sz = rd32(buf + stsz.data + 4, true);
        if (!sz && stsz.end - stsz.data >= 16) sz = rd32(buf + stsz.data + 12, true);
        if (!sz) return CRXFAST_META_MALFORMED;
        /* co64 / stco: version/flags 4, count 4, then the first offset */
        if (find_child(buf, stbl.data, stbl.end, FOURCC_co64, &co, &bad)) {
            if (co.end - co.data < 16 || !rd32(buf + co.data + 4, true)) return CRXFAST_META_MALFORMED;
            uint64_t o = ((uint64_t)rd32(buf + co.data + 8, true) << 32) | rd32(buf + co.data + 12, true);
            if (o >= (1ull << 62)) return CRXFAST_META_MALFORMED;
            *off = (int64_t)o;
        } else if (!bad && find_child(buf, stbl.data, stbl.end, FOURCC_stco, &co, &bad)) {
            if (co.end - co.data < 12 || !rd32(buf + co.data + 4, true)) return CRXFAST_META_MALFORMED;
            *off = rd32(buf + co.data + 8, true);
        } else return CRXFAST_META_MALFORMED;
        *size = sz;
        return 0;
    }
    return CRXFAST_META_NA;
}

/* The data of the moov box, read whole: 0, NA when absent, MALFORMED when inconsistent or too large, -2 on I/O. */
static int read_moov(crx_fd fd, std::vector<uint8_t> &moov)
{
    int64_t pos = 0;
    for (int i = 0; i < 32; i++) /* ftyp, moov, ... the moov box is one of the first top-level boxes */
    {
        uint8_t hd[16];
        int64_t got = crx_pread(fd, hd, 16, pos);
        if (got < 0) return -2;
        if (got < 8) return got == 0 ? CRXFAST_META_NA : CRXFAST_META_MALFORMED;
        uint64_t size = rd32(hd, true);
        uint32_t type = rd32(hd + 4, true);
        uint64_t hdr = 8;
        if (size == 1) {
            if (got < 16) return CRXFAST_META_MALFORMED;
            size = ((uint64_t)rd32(hd + 8, true) << 32) | rd32(hd + 12, true);
            hdr = 16;
        }
        if (size == 0) return CRXFAST_META_NA;
        if (size < hdr || size >= (1ull << 62)) return CRXFAST_META_MALFORMED;
        if (type == FOURCC_moov) {
            if (size - hdr > (uint64_t)CTMD_MOOV_MAX) return CRXFAST_META_MALFORMED;
            moov.assign((size_t)(size - hdr), 0);
            if (moov.empty()) return CRXFAST_META_NA;
            got = crx_pread(fd, moov.data(), moov.size(), pos + (int64_t)hdr);
            if (got < 0) return -2;
            return (size_t)got == moov.size() ? 0 : CRXFAST_META_MALFORMED;
        }
        pos += (int64_t)size;
    }
    return CRXFAST_META_NA;
}

/* Reads sample bytes [a, a + n), relative to the sample at file offset off, into out: from the first read d when they
 * lie inside it, else from the file. 0, CRXFAST_META_NA when short or out of range, -2 on a read error. */
static int ctmd_get(crx_fd fd, int64_t off, const std::vector<uint8_t> &d, int64_t a, int64_t n,
                    std::vector<uint8_t> &out)
{
    if (a < 0 || n < 0 || a > ((int64_t)1 << 40) || n > (int64_t)CAMINFO_MAX) return CRXFAST_META_NA;
    out.assign((size_t)n, 0);
    if (a + n <= (int64_t)d.size()) {
        if (n) memcpy(out.data(), d.data() + a, (size_t)n);
        return 0;
    }
    int64_t got = crx_pread(fd, out.data(), (size_t)n, off + a);
    if (got < 0) return -2;
    return got == n ? 0 : CRXFAST_META_NA;
}

/* The CameraInfo block of the file behind fd, and its TIFF byte order, with the two kinds of "no block" kept apart:
 * 0 (ci and *be set), CRXFAST_META_NA when the file has no such data (no CTMD track, no type-8 record, no tag 0x000d),
 * CRXFAST_META_MALFORMED when the CTMD data is there but inconsistent (a record list that does not add up, a bad TIFF
 * header, an IFD or tag value out of range, a tag 0x000d that is not an undefined block of the expected size), or -2 on
 * a read error. *why (may be NULL) gets a static text for the two non-zero, non-error statuses. */
int camera_info_ex(crx_fd fd, std::vector<uint8_t> &ci, bool *be, const char **why)
{
    const char *w = "";
    if (!why) why = &w;
    std::vector<uint8_t> moov;
    *why = "no CTMD track";
    int rc = read_moov(fd, moov);
    if (rc == CRXFAST_META_MALFORMED) *why = "CTMD container is malformed";
    if (rc) return rc;
    int64_t off, size;
    *why = "CTMD sample table is malformed";
    rc = ctmd_sample(moov.data(), moov.size(), &off, &size);
    if (rc) return rc;
    if (size < 32) {
        *why = "CTMD sample too short";
        return CRXFAST_META_MALFORMED;
    }
    std::vector<uint8_t> d((size_t)_min(size, (int64_t)CTMD_FIRST_READ));
    int64_t got = crx_pread(fd, d.data(), d.size(), off);
    if (got < 0) return -2;
    if ((size_t)got != d.size()) {
        *why = "CTMD sample is cut short";
        return CRXFAST_META_MALFORMED;
    }
    d.resize((size_t)got);
    /* the record list: a 12-byte little-endian header (u32 size, u16 type, 6 bytes); find the type-8 record */
    int64_t pos = 0, rs = 0;
    bool found = false;
    while (pos < size) {
        std::vector<uint8_t> header;
        if (size - pos < 12 || (rc = ctmd_get(fd, off, d, pos, 12, header))) {
            *why = "CTMD record header is cut short";
            return rc < 0 ? rc : CRXFAST_META_MALFORMED;
        }
        rs = rd32(header.data(), false);
        uint32_t rt = rd16(header.data() + 4, false);
        if (rs < 12 || pos + rs > size) {
            *why = "CTMD record list is inconsistent";
            return CRXFAST_META_MALFORMED;
        }
        if (rt == 8) {
            found = true;
            break;
        }
        pos += rs;
    }
    if (!found) {
        *why = "no CTMD type-8 record";
        return CRXFAST_META_NA;
    }
    int64_t t = pos + 20; /* the TIFF header follows 8 bytes after the record header */
    std::vector<uint8_t> hd, cnt, ent;
    *why = "CTMD maker-note TIFF data is out of range";
    if (t + 8 > pos + rs) return CRXFAST_META_MALFORMED;
    if ((rc = ctmd_get(fd, off, d, t, 8, hd))) return rc == CRXFAST_META_NA ? CRXFAST_META_MALFORMED : rc;
    if (hd[0] == 'I' && hd[1] == 'I') *be = false;
    else if (hd[0] == 'M' && hd[1] == 'M') *be = true;
    else {
        *why = "CTMD maker note is not TIFF";
        return CRXFAST_META_MALFORMED;
    }
    if (rd16(hd.data() + 2, *be) != 42) return CRXFAST_META_MALFORMED;
    int64_t ifd = t + rd32(hd.data() + 4, *be);
    if (ifd < t + 8 || ifd + 2 > pos + rs) return CRXFAST_META_MALFORMED;
    if ((rc = ctmd_get(fd, off, d, ifd, 2, cnt))) return rc == CRXFAST_META_NA ? CRXFAST_META_MALFORMED : rc;
    int64_t n = rd16(cnt.data(), *be);
    if (n > CTMD_IFD_MAX || ifd + 2 + 12 * n > pos + rs) return CRXFAST_META_MALFORMED;
    if ((rc = ctmd_get(fd, off, d, ifd + 2, 12 * n, ent))) return rc == CRXFAST_META_NA ? CRXFAST_META_MALFORMED : rc;
    for (int64_t k = 0; k < n; k++) {
        const uint8_t *e = ent.data() + 12 * k;
        if (rd16(e, *be) != 0x000D) continue;
        uint32_t typ = rd16(e + 2, *be), count = rd32(e + 4, *be);
        int64_t val = rd32(e + 8, *be);
        if (typ != 7 || count < CAMINFO_MIN || count > CAMINFO_MAX || val < 8 || t + val + (int64_t)count > pos + rs) {
            *why = "CTMD tag 0x000d is not a CameraInfo block of a valid size";
            return CRXFAST_META_MALFORMED;
        }
        rc = ctmd_get(fd, off, d, t + val, count, ci);
        if (rc == CRXFAST_META_NA) {
            *why = "CTMD CameraInfo block is cut short";
            return CRXFAST_META_MALFORMED;
        }
        return rc;
    }
    *why = "no tag 0x000d in the CTMD maker note";
    return CRXFAST_META_NA;
}

/* The same without the distinction (the metadata calls of ctmd.h): a malformed CTMD counts as no data. 0,
 * CRXFAST_META_NA or -2. */
static int read_camera_info(crx_fd fd, std::vector<uint8_t> &ci, bool *be)
{
    int rc = camera_info_ex(fd, ci, be, nullptr);
    return rc == CRXFAST_META_MALFORMED ? CRXFAST_META_NA : rc;
}

/* Decodes a CameraInfo block ci[0, n) (at least CAMINFO_MIN bytes, which covers every offset below) of byte order be. */
static void parse_meta(const uint8_t *ci, size_t n, bool be, crxfast_r5m2_meta *m)
{
    memset(m, 0, sizeof(*m));
    uint32_t v;
    if ((v = rd32(ci + 0x084B, be))) {
        m->power_on_time = v;
        m->valid |= CRXFAST_R5M2_POWER_ON_TIME;
    }
    if ((v = rd32(ci + 0x084F, be))) {
        m->capture_time = v;
        m->valid |= CRXFAST_R5M2_CAPTURE_TIME;
    }
    if ((v = rd16(ci + 0x0861, be))) {
        m->format_file_number = (uint16_t)v;
        m->valid |= CRXFAST_R5M2_FORMAT_FILE_NUMBER;
    }
    if ((v = rd16(ci + 0x0865, be))) {
        m->power_on_file_number = (uint16_t)v;
        m->valid |= CRXFAST_R5M2_POWER_ON_FILE_NUMBER;
    }
    if ((v = rd16(ci + 0x0869, be))) {
        m->wake_file_number = (uint16_t)v;
        m->valid |= CRXFAST_R5M2_WAKE_FILE_NUMBER;
    }
    m->power_on_directory_number = (uint16_t)rd16(ci + 0x0867, be);
    m->burst_shot_number = rd32(ci + 0x0F70, true);
    m->image_stabilization_mode = (int32_t)ci[0x1122] - (ci[0x1122] > 127 ? 256 : 0);
    m->valid |=
        CRXFAST_R5M2_POWER_ON_DIRECTORY_NUMBER | CRXFAST_R5M2_BURST_SHOT_NUMBER | CRXFAST_R5M2_IMAGE_STABILIZATION_MODE;
    const uint8_t *r = ci + 2; /* the newest AF tracking record, 168 bytes */
    if (r[0] == 0x15 && r[1] == 0 && r[0x57] == 0 && r[0x78] == 0) {
        m->af_sampling_rate = r[0x1A];
        m->af_detected_subject = r[0x8B];
        m->af_tracking_target = r[0x8F] & 0x0F;
        m->af_detected_parts = (uint8_t)((rd16(r + 0x92, be) & 0x7C) >> 2);
        for (int i = 0; i < 4; i++) m->af_tracking_area[i] = (uint16_t)rd16(r + 0x94 + 2 * i, be);
        m->af_eye_used = r[0x9D] & 0x03;
        m->valid |= CRXFAST_R5M2_AF_TRACKING | CRXFAST_R5M2_AF_SAMPLING_RATE;
    } else if (af_ring_is_112(ci, n)) {
        /* the 112-byte ring (afring.cpp): its records carry the rate at the same offset; no other af_* field is
         * read from it */
        m->af_sampling_rate = r[0x1A];
        m->valid |= CRXFAST_R5M2_AF_SAMPLING_RATE;
    }
}

/* The model ends in "EOS R5m2" (the maker-note name) or "EOS R5 Mark II" (the normalised name), as a whole word. */
static bool model_ends_with(const std::string &model, const char *tail)
{
    size_t n = strlen(tail);
    if (model.size() < n || model.compare(model.size() - n, n, tail) != 0) return false;
    return model.size() == n || !isalnum((unsigned char)model[model.size() - n - 1]);
}
bool is_r5m2_model(const std::string &model)
{ return model_ends_with(model, "EOS R5m2") || model_ends_with(model, "EOS R5 Mark II"); }

int block_of_fd(crx_fd fd, uint8_t *buf, int cap, int *big_endian)
{
    std::vector<uint8_t> ci;
    bool be = false;
    int rc = read_camera_info(fd, ci, &be);
    if (rc) return rc;
    if (big_endian) *big_endian = be ? 1 : 0;
    if (buf && cap > 0) memcpy(buf, ci.data(), _min(ci.size(), (size_t)cap));
    return (int)ci.size();
}

int meta_of_fd(crx_fd fd, crxfast_r5m2_meta *meta)
{
    std::vector<uint8_t> ci;
    bool be = false;
    int rc = read_camera_info(fd, ci, &be);
    if (rc) return rc;
    parse_meta(ci.data(), ci.size(), be, meta);
    return 0;
}

} // namespace crx

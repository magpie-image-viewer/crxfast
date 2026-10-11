/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast jpeg.cpp - threaded, segmented baseline JPEG encode of an RGB8 image with libjpeg(-turbo).
 *
 * One baseline JPEG (4:2:0, JFIF, Huffman tables of the standard defaults, no optimize, no progressive) is built from
 * restart segments that are encoded independently on worker threads. A restart segment is a run of MCUs (16 x 16
 * pixels) whose entropy-coded bytes start with the DC predictors at 0 and end padded with 1 bits: exactly what the
 * encoder of a small JPEG of that run produces. Each tile (u whole MCU rows of the input, read in place) is encoded
 * by libjpeg as a JPEG of its own; its entropy-coded bytes are cut out, the restart markers libjpeg wrote inside the
 * tile are renumbered, and RST0..RST7 (cyclic) are put between the tiles. The decoder sees one image with a DRI.
 *
 * The decoded pixels equal those of a single-pass libjpeg encode: restarts change only the DC differences, not the
 * quantised coefficients. A tile starts on a 16 pixel boundary, so the 2 x 2 chroma average, the DCT and the edge
 * padding see the same samples as in the full image (a tile that touches the right or bottom border of the image
 * ends exactly there, like the full image does).
 *
 * Raster order of one baseline scan: a segment is a run of MCUs in raster order, so the restart interval is either
 * u * MCUs per row (a tile of u MCU rows is one segment) or a divisor of the MCUs per row (libjpeg then writes the
 * restarts inside the tile of one MCU row). Tiles of 2D blocks across MCU rows are impossible in one baseline scan.
 * Sub-image tiles of k MCUs (one libjpeg run per segment) were measured and are not faster than one run per MCU row
 * with the restarts written by libjpeg (notes/2026-10-12-jpeg-segment-sweep.md).
 *
 * Distributed under the GNU Lesser General Public License version 2.1 only (see LICENSE and NOTICE.md).
 */
#include "internal.h"

#include <csetjmp>
#include <cstdio>
#include <jpeglib.h>

namespace crx {

namespace {

const int MCU = 16; /* 4:2:0: one MCU is 16 x 16 pixels */

/* Growable byte buffer (malloc/realloc, so libjpeg callbacks can use it without exceptions). */
struct ByteBuf {
    uint8_t *p = nullptr;
    size_t n = 0, cap = 0;
    ByteBuf() = default;
    ByteBuf(const ByteBuf &) = delete;
    ByteBuf &operator=(const ByteBuf &) = delete;
    ~ByteBuf() { free(p); }
    bool reserve(size_t want)
    {
        if (want <= cap) return true;
        size_t c = cap ? cap : 4096;
        while (c < want) c *= 2;
        uint8_t *q = (uint8_t *)realloc(p, c);
        if (!q) return false;
        p = q;
        cap = c;
        return true;
    }
    void append(const uint8_t *s, size_t k)
    {
        if (!reserve(n + k)) throw std::bad_alloc();
        memcpy(p + n, s, k);
        n += k;
    }
};

struct Enc;
struct Dest {
    jpeg_destination_mgr pub;
    Enc *enc;
};

/* One compressor, reused for every tile of one worker. */
struct Enc {
    jpeg_compress_struct cinfo;
    jpeg_error_mgr err;
    jmp_buf jb;
    Dest dest;
    ByteBuf *out = nullptr;
    char msg[JMSG_LENGTH_MAX];
    bool created = false;
    bool tables_sent = false; /* the DQT and DHT markers were written once: later tiles skip them */
};

/* libjpeg callbacks (C linkage not needed: they are called through function pointers). */
void error_exit(j_common_ptr c)
{
    Enc *e = (Enc *)c->client_data;
    (*c->err->format_message)(c, e->msg);
    longjmp(e->jb, 1);
}
void output_message(j_common_ptr) {}

void dest_init(j_compress_ptr c)
{
    Enc *e = ((Dest *)c->dest)->enc;
    if (!e->out->reserve(e->out->n + 4096)) {
        snprintf(e->msg, sizeof e->msg, "out of memory");
        longjmp(e->jb, 2);
    }
    c->dest->next_output_byte = e->out->p + e->out->n;
    c->dest->free_in_buffer = e->out->cap - e->out->n;
}
boolean dest_empty(j_compress_ptr c)
{
    Enc *e = ((Dest *)c->dest)->enc;
    e->out->n = e->out->cap; /* the whole buffer was filled */
    if (!e->out->reserve(e->out->cap + 1)) {
        snprintf(e->msg, sizeof e->msg, "out of memory");
        longjmp(e->jb, 2);
    }
    c->dest->next_output_byte = e->out->p + e->out->n;
    c->dest->free_in_buffer = e->out->cap - e->out->n;
    return TRUE;
}
void dest_term(j_compress_ptr c)
{
    Enc *e = ((Dest *)c->dest)->enc;
    e->out->n = e->out->cap - c->dest->free_in_buffer;
}

/* Creates the compressor of one worker with the fixed settings of the output. false: msg holds the reason. */
bool enc_create(Enc *e, int quality)
{
    memset(&e->cinfo, 0, sizeof e->cinfo);
    e->cinfo.err = jpeg_std_error(&e->err);
    e->cinfo.client_data = e;
    e->err.error_exit = error_exit;
    e->err.output_message = output_message;
    if (setjmp(e->jb)) {
        if (e->created) jpeg_destroy_compress(&e->cinfo);
        e->created = false;
        return false;
    }
    jpeg_create_compress(&e->cinfo);
    e->created = true;
    e->dest.pub.init_destination = dest_init;
    e->dest.pub.empty_output_buffer = dest_empty;
    e->dest.pub.term_destination = dest_term;
    e->dest.enc = e;
    e->cinfo.dest = &e->dest.pub;
    e->cinfo.image_width = MCU; /* placeholders: every tile sets its own size */
    e->cinfo.image_height = MCU;
    e->cinfo.input_components = 3;
    e->cinfo.in_color_space = JCS_RGB;
    jpeg_set_defaults(&e->cinfo); /* YCbCr, 4:2:0 (component 0 is h2v2), JFIF APP0, standard Huffman tables */
    jpeg_set_quality(&e->cinfo, quality, TRUE);
    e->cinfo.dct_method = JDCT_ISLOW;
    e->cinfo.optimize_coding = FALSE;
    e->cinfo.smoothing_factor = 0;
    return true;
}

void enc_destroy(Enc *e)
{
    if (e->created) jpeg_destroy_compress(&e->cinfo);
    e->created = false;
}

/* Encodes the sub-image of w x h pixels whose first row is at row0 (rows stride bytes apart, read in place) as one
 * complete JPEG appended to *out, with a restart interval of ri MCUs (the DRI marker is always written). This is the
 * per-segment entry point: a caller that renders into a band buffer can call it per band. false: e->msg holds the
 * reason. No C++ objects with destructors live here (longjmp). */
bool encode_tile(Enc *e, const uint8_t *row0, ptrdiff_t stride, int w, int h, int ri, ByteBuf *out)
{
    e->out = out;
    if (setjmp(e->jb)) {
        jpeg_abort_compress(&e->cinfo);
        return false;
    }
    jpeg_compress_struct *c = &e->cinfo;
    c->image_width = (JDIMENSION)w;
    c->image_height = (JDIMENSION)h;
    c->restart_interval = (unsigned)ri;
    jpeg_start_compress(c, e->tables_sent ? FALSE : TRUE);
    e->tables_sent = true;
    JSAMPROW rows[MCU];
    while (c->next_scanline < c->image_height) {
        const int y = (int)c->next_scanline, n = std::min(MCU, h - y);
        for (int i = 0; i < n; i++) rows[i] = (JSAMPROW)(row0 + (ptrdiff_t)(y + i) * stride);
        jpeg_write_scanlines(c, rows, (JDIMENSION)n);
    }
    jpeg_finish_compress(c);
    return true;
}

/* Walks the markers of the JPEG in [s, s + n) up to and including SOS. Sets *sof to the SOF0 payload (the sample
 * precision byte), *entropy to the first entropy-coded byte. false: not the baseline structure expected. */
bool parse_header(const uint8_t *s, size_t n, size_t *sof, size_t *entropy)
{
    size_t i = 2;
    if (n < 4 || s[0] != 0xFF || s[1] != 0xD8) return false;
    *sof = 0;
    while (i + 4 <= n) {
        if (s[i] != 0xFF) return false;
        const int m = s[i + 1];
        const size_t len = ((size_t)s[i + 2] << 8) | s[i + 3];
        if (m == 0xC0) *sof = i + 4;
        else if (m >= 0xC1 && m <= 0xCF && m != 0xC4 && m != 0xC8 && m != 0xCC) return false; /* not baseline */
        if (i + 2 + len > n) return false;
        i += 2 + len;
        if (m == 0xDA) {
            *entropy = i;
            return *sof != 0;
        }
    }
    return false;
}

/* Header of the output with the markers of a given kind removed or kept: the same header minus DQT (0xDB) and DHT
 * (0xC4), for the comparison with the header of a later tile (which skips the tables). */
void strip_tables(const uint8_t *s, size_t hdr, ByteBuf *out)
{
    size_t i = 2;
    out->append(s, 2);
    while (i + 4 <= hdr) {
        const int m = s[i + 1];
        const size_t len = ((size_t)s[i + 2] << 8) | s[i + 3];
        if (m != 0xDB && m != 0xC4) out->append(s + i, 2 + len);
        i += 2 + len;
    }
}

/* Per-worker state of one encode call. */
struct Worker {
    Enc enc;
    Worker() { enc.created = false; }
    ~Worker() { enc_destroy(&enc); }
    ByteBuf tile; /* the JPEG of the tile being encoded */
};

struct Job {
    const uint8_t *data;
    ptrdiff_t stride;
    int W, H;
    int mpr, mrows;         /* MCUs per row, MCU rows */
    int ri;                 /* global restart interval in MCUs */
    int urows;              /* MCU rows per task: 1, or ri / mpr */
    int quality;
    const uint8_t *hdr_full, *hdr_light; /* reference headers (dimensions masked at sof, 4 bytes) */
    size_t hdr_full_n, hdr_light_n, ref_sof;
};

/* equal except the 4 bytes of height and width of the SOF0 */
bool same_header(const uint8_t *a, const uint8_t *b, size_t n, size_t sof)
{ return memcmp(a, b, sof + 1) == 0 && memcmp(a + sof + 5, b + sof + 5, n - sof - 5) == 0; }

/* Segment geometry of an image: the restart interval ri (MCUs) and the MCU rows per task. ri_req > 0 asks for a
 * restart interval (a divisor of the MCUs per row, or a multiple of it). */
struct JpegPlan {
    int ri, urows;
};

JpegPlan jpeg_plan(int W, int ri_req)
{
    const int mpr = (W + MCU - 1) / MCU;
    JpegPlan p;
    p.ri = ri_req;
    if (p.ri <= 0) p.ri = mpr; /* auto: one segment per MCU row (see the sweep in the notes) */
    if (p.ri >= mpr) {
        const int u = std::max(1, p.ri / mpr);
        p.ri = u * mpr;
        p.urows = u;
    } else {
        while (mpr % p.ri) p.ri--; /* the largest divisor of mpr not above the request */
        p.urows = 1;
    }
    return p;
}

} // namespace

} // namespace crx

extern "C" {

CRXFAST_API ic_status crxfast_encode_jpeg(const ic_image *img, int32_t quality, int32_t threads, int32_t restart_mcus,
                                          uint8_t **out, size_t *out_size)
{
    return ic::api_guard([&]() -> ic_status {
        using namespace crx;
        ic::require(img && img->data && out && out_size, "invalid argument");
        *out = nullptr;
        *out_size = 0;
        ic::require(img->pixel == IC_U8 && img->layout == IC_RGB8, "encode_jpeg needs an IC_U8 IC_RGB8 image");
        ic::require(img->width > 0 && img->height > 0 && img->width <= 65535 && img->height <= 65535,
                    "image size must be 1..65535");
        ic::require(quality >= 1 && quality <= 100, "quality must be 1..100");
        const int W = img->width, H = img->height;
        const int nthreads = ic::resolve_threads(threads, 0);
        const JpegPlan plan = jpeg_plan(W, restart_mcus);
        const int mpr = (W + MCU - 1) / MCU, mrows = (H + MCU - 1) / MCU;
        const int ntasks = (mrows + plan.urows - 1) / plan.urows;

        /* reference headers: a 16 x 16 tile with the same settings */
        ByteBuf ref;
        std::string failure;
        {
            Enc e;
            e.created = false;
            if (!enc_create(&e, quality)) throw std::runtime_error(std::string("jpeg: ") + e.msg);
            uint8_t px[MCU * MCU * 3];
            memset(px, 0x80, sizeof px);
            const bool ok = encode_tile(&e, px, MCU * 3, MCU, MCU, plan.ri, &ref);
            if (!ok) failure = e.msg;
            enc_destroy(&e);
            if (!ok) throw std::runtime_error("jpeg: " + failure);
        }
        size_t sof = 0, ent = 0;
        ic::require(parse_header(ref.p, ref.n, &sof, &ent), "jpeg: unexpected header from libjpeg");
        ByteBuf light;
        strip_tables(ref.p, ent, &light);
        /* output header: ref with the SOF0 dimensions of the whole image */
        ByteBuf head;
        head.append(ref.p, ent);
        head.p[sof + 1] = (uint8_t)(H >> 8);
        head.p[sof + 2] = (uint8_t)(H & 255);
        head.p[sof + 3] = (uint8_t)(W >> 8);
        head.p[sof + 4] = (uint8_t)(W & 255);

        Job J;
        J.data = (const uint8_t *)img->data;
        J.stride = img->stride;
        J.W = W;
        J.H = H;
        J.mpr = mpr;
        J.mrows = mrows;
        J.ri = plan.ri;
        J.urows = plan.urows;
        J.quality = quality;
        J.hdr_full = ref.p;
        J.hdr_full_n = ent;
        J.hdr_light = light.p;
        J.hdr_light_n = light.n;
        J.ref_sof = sof;

        std::vector<std::unique_ptr<Worker>> workers((size_t)nthreads);
        std::vector<ByteBuf> parts((size_t)ntasks);
        std::atomic<int> bad(0);
        std::mutex em;
        std::string emsg;

        ic::parallel_for(nthreads, ntasks, [&](int t, int wi) {
            if (bad.load(std::memory_order_relaxed)) return;
            auto fail = [&](const char *m) {
                std::lock_guard<std::mutex> lk(em);
                if (!bad.exchange(1)) emsg = m;
            };
            if (!workers[(size_t)wi]) {
                workers[(size_t)wi].reset(new Worker());
                if (!enc_create(&workers[(size_t)wi]->enc, J.quality)) {
                    fail(workers[(size_t)wi]->enc.msg);
                    return;
                }
            }
            Worker &w = *workers[(size_t)wi];
            ByteBuf &dst = parts[(size_t)t];
            const int r0 = t * J.urows, r1 = std::min(J.mrows, r0 + J.urows);
            const int y0 = r0 * MCU, y1 = std::min(J.H, r1 * MCU);
            { /* one tile per task: u whole MCU rows (sub-row sub-images measured no faster, see the notes) */
                w.tile.n = 0;
                const uint8_t *row0 = J.data + (ptrdiff_t)y0 * J.stride;
                const bool first_tile_of_enc = !w.enc.tables_sent;
                if (!encode_tile(&w.enc, row0, J.stride, J.W, y1 - y0, J.ri, &w.tile)) {
                    fail(w.enc.msg);
                    return;
                }
                size_t tsof = 0, tent = 0;
                if (!parse_header(w.tile.p, w.tile.n, &tsof, &tent) || w.tile.n < tent + 2) {
                    fail("jpeg: unexpected tile header");
                    return;
                }
                const bool match = first_tile_of_enc
                                       ? (tent == J.hdr_full_n && same_header(w.tile.p, J.hdr_full, tent, tsof))
                                       : (tent == J.hdr_light_n && same_header(w.tile.p, J.hdr_light, tent, tsof));
                if (!match) {
                    fail("jpeg: tile header differs from the reference");
                    return;
                }
                /* entropy-coded bytes: up to the EOI of the tile */
                const uint8_t *e0 = w.tile.p + tent;
                const size_t en = w.tile.n - tent - 2;
                const long long first_mcu = (long long)r0 * J.mpr;
                const long long g0 = first_mcu / J.ri; /* index of the first restart segment of the tile */
                if (g0 > 0) {
                    const uint8_t mk[2] = {0xFF, (uint8_t)(0xD0 + (int)((g0 - 1) & 7))};
                    dst.append(mk, 2);
                }
                const size_t from = dst.n;
                dst.append(e0, en);
                if (g0 &
                    7) { /* the RST markers inside the tile were numbered from 0: shift them to the global number */
                    uint8_t *q = dst.p + from, *end = q + en;
                    const int sh = (int)(g0 & 7);
                    while (q + 1 < end) {
                        q = (uint8_t *)memchr(q, 0xFF, (size_t)(end - q));
                        if (!q || q + 1 >= end) break;
                        if (q[1] >= 0xD0 && q[1] <= 0xD7) q[1] = (uint8_t)(0xD0 + (((q[1] - 0xD0) + sh) & 7));
                        q += 2; /* FF 00 stuffing and markers are two bytes */
                    }
                }
            }
        });
        if (bad.load()) throw std::runtime_error(emsg);

        size_t total = head.n;
        std::vector<size_t> off((size_t)ntasks);
        for (int t = 0; t < ntasks; t++) {
            off[(size_t)t] = total;
            total += parts[(size_t)t].n;
        }
        total += 2; /* EOI */
        uint8_t *buf = (uint8_t *)malloc(total);
        if (!buf) throw std::bad_alloc();
        memcpy(buf, head.p, head.n);
        /* serial on purpose: 16 threads faulting the fresh output pages cost 5 x more (page-table lock) than one */
        for (int t = 0; t < ntasks; t++) memcpy(buf + off[(size_t)t], parts[(size_t)t].p, parts[(size_t)t].n);
        buf[total - 2] = 0xFF;
        buf[total - 1] = 0xD9;
        *out = buf;
        *out_size = total;
        return IC_OK;
    });
}

CRXFAST_API void crxfast_free(void *p) { free(p); }

} // extern "C"

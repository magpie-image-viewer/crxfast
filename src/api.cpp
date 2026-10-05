/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast api.cpp - public API (the extern "C" exports) and the decode driver.
 *
 * Distributed under the GNU Lesser General Public License version 2.1 only (see LICENSE and NOTICE.md).
 */
#include "internal.h"

namespace crx {

static thread_local std::string g_err;
void set_err(const std::string &s) { g_err = s; }

struct LibRawOpen : public LibRaw {
    int grab(crxfast_handle *h)
    {
        auto &u = libraw_internal_data.unpacker_data;
        if (u.crx_track_selected < 0 || u.crx_track_selected >= LIBRAW_CRXTRACKS_MAXCOUNT) return -1;
        crx_data_header_t hdr = u.crx_header[u.crx_track_selected];
        if (u.data_size < (INT64)hdr.mdatHdrSize) return -1;
        if (hdr.nPlanes == 4) {
            hdr.f_width >>= 1;
            hdr.f_height >>= 1;
            hdr.tileWidth >>= 1;
            hdr.tileHeight >>= 1;
        }
        ImageDesc &img = h->img;
        img.version = hdr.version;
        img.planeWidth = hdr.f_width;
        img.planeHeight = hdr.f_height;
        if (hdr.tileWidth < 0x16 || hdr.tileHeight < 0x16 || img.planeWidth > 0x7FFF || img.planeHeight > 0x7FFF)
            return -1;
        img.hdrTileWidth = hdr.tileWidth;
        img.hdrTileHeight = hdr.tileHeight;
        img.tileCols = (img.planeWidth + hdr.tileWidth - 1) / hdr.tileWidth;
        img.tileRows = (img.planeHeight + hdr.tileHeight - 1) / hdr.tileHeight;
        img.levels = hdr.imageLevels;
        img.subbandCount = 3 * img.levels + 1;
        img.nPlanes = hdr.nPlanes;
        img.nBits = hdr.nBits;
        img.encType = hdr.encType;
        img.medianBits = hdr.medianBits;
        img.cfaLayout = hdr.cfaLayout;
        img.mdatOffset = u.data_offset + hdr.mdatHdrSize;
        h->data_offset = u.data_offset;
        h->data_size = u.data_size;
        h->mdatHdrSize = hdr.mdatHdrSize;

        crxfast_info &I = h->info;
        memset(&I, 0, sizeof(I));
        auto &S = imgdata.sizes;
        I.raw_width = S.raw_width;
        I.raw_height = S.raw_height;
        I.plane_width = img.planeWidth;
        I.plane_height = img.planeHeight;
        I.cleft = S.raw_inset_crops[0].cleft;
        I.ctop = S.raw_inset_crops[0].ctop;
        I.cwidth = S.raw_inset_crops[0].cwidth;
        I.cheight = S.raw_inset_crops[0].cheight;
        I.left_margin = S.left_margin;
        I.top_margin = S.top_margin;
        I.width = S.width;
        I.height = S.height;
        I.nbits = hdr.nBits;
        I.maximum = (1 << hdr.nBits) - 1;
        I.cfa_layout = hdr.cfaLayout;
        I.filters = imgdata.idata.filters;
        I.black = imgdata.color.black;
        for (int i = 0; i < 4; i++) {
            I.cblack[i] = imgdata.color.cblack[i];
            I.canon_black[i] = imgdata.makernotes.canon.ChannelBlackLevel[i];
            I.cam_mul[i] = imgdata.color.cam_mul[i];
            I.pre_mul[i] = imgdata.color.pre_mul[i];
        }
        I.canon_white = imgdata.makernotes.canon.NormalWhiteLevel;
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 4; c++) I.rgb_cam[r][c] = imgdata.color.rgb_cam[r][c];
        for (int r = 0; r < 4; r++)
            for (int c = 0; c < 3; c++) I.cam_xyz[r][c] = imgdata.color.cam_xyz[r][c];
        I.levels = img.levels;
        I.nplanes = img.nPlanes;
        I.iso = (int)imgdata.other.iso_speed;
        I.shutter = imgdata.other.shutter;
        I.aperture = imgdata.other.aperture;
        I.focal_len = imgdata.other.focal_len;
        I.cr3_version = hdr.version;
        I.enc_type = hdr.encType;
        I.tiles_x = img.tileCols;
        I.tiles_y = img.tileRows;
        return 0;
    }
};


} // namespace crx

/* ------------------------------------------------------------------ public API */
extern "C" {

CRXFAST_API const char *crxfast_version(void) { return "crxfast 0.2.0"; }

CRXFAST_API int crxfast_abi_version(void) { return CRXFAST_ABI_VERSION; }

CRXFAST_API int crxfast_info_size(void) { return (int)sizeof(crxfast_info); }

CRXFAST_API const char *crxfast_isa(void)
{
#if defined(CRXFAST_ISA)
    return CRXFAST_ISA;
#elif defined(__znver5__)
    return "znver5";
#elif defined(__znver4__)
    return "znver4";
#elif defined(__AVX512F__) && defined(__AVX512BW__)
    return "x86-64-v4";
#elif defined(__AVX2__) && (defined(__BMI2__) || defined(_MSC_VER))
    return "x86-64-v3";
#elif defined(__AVX2__)
    return "avx2";
#elif defined(__aarch64__) || defined(_M_ARM64)
    return "arm64";
#else
    return "generic";
#endif
}

CRXFAST_API int crxfast_get_camera_info(const crxfast_handle *h, uint8_t *buf, int cap, int *big_endian)
{
    if (!h || (cap > 0 && !buf)) {
        set_err("invalid argument");
        return -1;
    }
    if (!is_r5m2_model(h->model)) return CRXFAST_META_NA;
    int rc = block_of_fd(h->fd, buf, cap, big_endian);
    if (rc < 0) set_err("read error in the CTMD track");
    return rc;
}

CRXFAST_API int crxfast_get_r5m2_meta(const crxfast_handle *h, crxfast_r5m2_meta *meta)
{
    if (!h || !meta) {
        set_err("invalid argument");
        return -1;
    }
    if (!is_r5m2_model(h->model)) return CRXFAST_META_NA;
    int rc = meta_of_fd(h->fd, meta);
    if (rc < 0) set_err("read error in the CTMD track");
    return rc;
}

CRXFAST_API int crxfast_r5m2_meta_size(void) { return (int)sizeof(crxfast_r5m2_meta); }

CRXFAST_API int crxfast_camera_info_path(const char *path, uint8_t *buf, int cap, int *big_endian)
{
    if (cap > 0 && !buf) {
        set_err("invalid argument");
        return -1;
    }
    return with_path(path, [&](crx_fd fd) { return block_of_fd(fd, buf, cap, big_endian); });
}

CRXFAST_API int crxfast_r5m2_meta_path(const char *path, crxfast_r5m2_meta *meta)
{
    if (!meta) {
        set_err("invalid argument");
        return -1;
    }
    return with_path(path, [&](crx_fd fd) { return meta_of_fd(fd, meta); });
}

CRXFAST_API const char *crxfast_last_error(void) { return g_err.c_str(); }

CRXFAST_API crxfast_handle *crxfast_open(const char *path)
{
    crxfast_handle *h = new crxfast_handle();
    h->fd = CRX_BADFD;
    h->path = path;
    h->last_rs = h->last_re = 0;
    {
        LibRawOpen lr;
        int r = lr.open_file(path);
        if (r) {
            set_err(std::string("LibRaw open_file failed: ") + libraw_strerror(r));
            delete h;
            return 0;
        }
        if (lr.grab(h)) {
            set_err("not a CRX (CR3) raw or unsupported CRX header");
            delete h;
            return 0;
        }
        h->model = lr.imgdata.idata.model;
    }
    h->fd = crx_fopen(path);
    if (h->fd == CRX_BADFD) {
        set_err("cannot open file for reading");
        delete h;
        return 0;
    }
    std::vector<uint8_t> hdrBuf(h->mdatHdrSize);
    if (crx_pread(h->fd, hdrBuf.data(), h->mdatHdrSize, h->data_offset) != h->mdatHdrSize) {
        set_err("short read of the CRX mdat header");
        crxfast_close(h);
        return 0;
    }
    {
        int tileW = h->img.hdrTileWidth, tileH = h->img.hdrTileHeight;
        if (readImageHeaders(&h->img, hdrBuf.data(), h->mdatHdrSize, tileW, tileH, h->fd)) {
            set_err("CRX mdat header parse failed");
            crxfast_close(h);
            return 0;
        }
    }
    return h;
}

CRXFAST_API void crxfast_close(crxfast_handle *h)
{
    if (!h) return;
    if (h->fd != CRX_BADFD) crx_fclose(h->fd);
    delete h;
}

CRXFAST_API int crxfast_get_info(const crxfast_handle *h, crxfast_info *info)
{
    if (!h || !info) return -1;
    *info = h->info;
    return 0;
}

CRXFAST_API void crxfast_last_rows(const crxfast_handle *h, int *rs, int *re)
{
    if (rs) *rs = h ? h->last_rs : 0;
    if (re) *re = h ? h->last_re : 0;
}

static int decode_rows(crxfast_handle *h, int rs, int re, int x0, int y0, int x1, int y1, int plane_mask, int threads,
                       uint16_t *out, int out_stride)
{
    ImageDesc &img = h->img;
    if (img.tileCols * img.tileRows != 1) {
        set_err("multi-tile CRX images are not supported by crxfast (untested)");
        return -2;
    }
    if (img.encType == 3 || img.nPlanes != 4) {
        set_err("only 4-plane encType 0/1 CRX images are supported");
        return -2;
    }
    TileDesc *tile = &img.tiles[0];
    /* window rules of the patched LibRaw reference */
    if (re > tile->height) re = tile->height;
    rs &= ~7;
    if (rs < 0 || re > tile->height - 16) rs = 0;
    if (re < rs) re = rs;
    h->last_rs = rs;
    h->last_re = re;

    std::vector<PlaneJob> jobs;
    jobs.reserve(4);
    for (int p = 0; p < img.nPlanes; p++) {
        if (!((plane_mask >> p) & 1)) continue;
        jobs.emplace_back();
        PlaneJob &J = jobs.back();
        J.h = h;
        J.plane = p;
        J.tile = tile;
        J.comp = &tile->comps[p];
        J.rs = rs;
        J.re = re;
        J.err = 0;
        if (setupPlane(&J)) {
            for (auto &j : jobs) freePlane(&j);
            set_err("plane setup failed");
            return -3;
        }
    }

    int rc = 0;
    bool parallel = threads > 1 && jobs.size() > 0 && img.levels > 0;
    if (!parallel && threads > 1 && jobs.size() > 1) {
        /* no wavelet: every plane is one bitstream, so the planes run on their own threads */
        std::atomic<int> nextp{0};
        std::atomic<int> fail{0};
        auto pw = [&]() {
            for (;;) {
                int i = nextp.fetch_add(1);
                if (i >= (int)jobs.size()) break;
                if (runPlane(&jobs[i], false, x0, y0, x1, y1, out, out_stride)) fail.store(1);
            }
        };
        std::vector<std::thread> th;
        int np = _min((int)jobs.size(), threads);
        for (int t = 1; t < np; t++) th.emplace_back(pw);
        pw();
        for (auto &t : th) t.join();
        if (fail.load()) rc = -4;
    } else if (!parallel) {
        for (auto &J : jobs)
            if (runPlane(&J, false, x0, y0, x1, y1, out, out_stride)) {
                rc = -4;
                break;
            }
    } else {
        /* phase 1: every (plane, band) bitstream in parallel, biggest first */
        std::vector<Task> tasks;
        for (size_t j = 0; j < jobs.size(); j++) {
            jobs[j].pre.assign(img.subbandCount, std::vector<int32_t>());
            for (int b = 0; b < img.subbandCount; b++) {
                const SubbandDesc &d = jobs[j].comp->bands[b];
                int lvl = b == 0 ? 0 : (b - 1) / 3;
                int skip = rs > 0 ? (rs >> (img.levels - lvl)) : 0;
                int rows = bandRowsNeeded(img, b, re, d.height);
                Task t;
                t.job = (int)j;
                t.band = b;
                t.rows = rows;
                t.skip = skip;
                t.weight = (size_t)d.dataSize * (rows + 1) / (d.height ? d.height : 1);
                tasks.push_back(t);
            }
        }
        std::sort(tasks.begin(), tasks.end(), [](const Task &a, const Task &b) { return a.weight > b.weight; });
        std::atomic<int> next{0};
        std::atomic<int> fail{0};
        int nthr = threads;
        if (nthr > (int)tasks.size()) nthr = (int)tasks.size();
        auto worker = [&]() {
            for (;;) {
                int i = next.fetch_add(1);
                if (i >= (int)tasks.size()) break;
                const Task &t = tasks[i];
                if (prefetchBand(&jobs[t.job], t.band, t.rows, t.skip)) fail.store(1);
            }
        };
        std::vector<std::thread> th;
        for (int t = 1; t < nthr; t++) th.emplace_back(worker);
        worker();
        for (auto &t : th) t.join();
        if (fail.load()) rc = -4;
        else {
            /* phase 2: wavelet per plane */
            std::atomic<int> nextp{0};
            auto pw = [&]() {
                for (;;) {
                    int i = nextp.fetch_add(1);
                    if (i >= (int)jobs.size()) break;
                    if (runPlane(&jobs[i], true, x0, y0, x1, y1, out, out_stride)) fail.store(1);
                }
            };
            std::vector<std::thread> th2;
            int np = _min((int)jobs.size(), threads);
            for (int t = 1; t < np; t++) th2.emplace_back(pw);
            pw();
            for (auto &t : th2) t.join();
            if (fail.load()) rc = -4;
        }
    }
    for (auto &j : jobs) freePlane(&j);
    if (rc) set_err("CRX decode failed (corrupt or truncated stream?)");
    return rc;
}

CRXFAST_API int crxfast_decode_window(crxfast_handle *h, int x0, int y0, int x1, int y1, int plane_mask, int threads,
                                      int guard, uint16_t *out, int out_stride)
{
    if (!h || !out) return -1;
    if (guard <= 0) guard = 32;
    const crxfast_info &I = h->info;
    if ((x0 | y0 | x1 | y1) & 1 || x0 < 0 || y0 < 0 || x1 > I.raw_width || y1 > I.raw_height || x1 <= x0 || y1 <= y0) {
        set_err("window must be even-aligned and inside the sensor");
        return -1;
    }
    if (out_stride < x1 - x0) return -1;
    int rs = (y0 - guard) / 2;
    if (rs < 0) rs = 0;
    int re = (y1 + guard) / 2;
    return decode_rows(h, rs, re, x0, y0, x1, y1, plane_mask, threads, out, out_stride);
}

CRXFAST_API int crxfast_decode_full(crxfast_handle *h, int plane_mask, int threads, uint16_t *out, int out_stride)
{
    if (!h || !out) return -1;
    const crxfast_info &I = h->info;
    if (out_stride < I.raw_width) return -1;
    return decode_rows(h, 0, I.plane_height, 0, 0, I.raw_width, I.raw_height, plane_mask, threads, out, out_stride);
}

} // extern "C"

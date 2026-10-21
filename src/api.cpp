/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast api.cpp - public API (the extern "C" exports) and the decode driver.
 *
 * Distributed under the GNU Lesser General Public License version 2.1 only (see LICENSE and NOTICE.md).
 */
#include "internal.h"

namespace crx {

struct LibRawOpen : public LibRaw {
    /* Fills h from LibRaw's CRX header; returns 0, or -1 when the file is not a usable CRX raw. */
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

/* Frees the plane buffers of every job when the decode leaves its scope, also by an exception. */
struct JobsGuard {
    std::vector<PlaneJob> &jobs;
    ~JobsGuard()
    {
        for (auto &j : jobs) freePlane(&j);
    }
};

/* Decodes plane rows [rs, re) of the window (x0, y0)-(x1, y1) into out (row stride out_stride elements, may be
 * negative); throws ic::error on a failure. threads is already resolved (>= 1). */
static void decode_rows(crxfast_handle *h, int rs, int re, int x0, int y0, int x1, int y1, int plane_mask, int threads,
                        uint16_t *out, int out_stride)
{
    bool prune_hf = (plane_mask & CRXFAST_PRUNE_HF) != 0;
    plane_mask &= 0x0F;

    ImageDesc &img = h->img;
    if (img.tileCols * img.tileRows != 1)
        throw ic::error(IC_E_FORMAT, "multi-tile CRX images are not supported by crxfast (untested)");
    if (img.encType == 3 || img.nPlanes != 4)
        throw ic::error(IC_E_FORMAT, "only 4-plane encType 0/1 CRX images are supported");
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
    JobsGuard guard{jobs};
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
        J.prune_hf = prune_hf;
        J.err = 0;
        if (setupPlane(&J)) throw ic::error(IC_E_DECODE, "plane setup failed");
    }

    int rc = 0;
    const bool multi = threads > 1;
    bool parallel = multi && jobs.size() > 0 && img.levels > 0;
    if (!parallel && multi && jobs.size() > 1) {
        /* no wavelet: every plane is one bitstream, so the planes run on their own threads */
        std::atomic<int> fail{0};
        ic::parallel_for(threads, (int)jobs.size(), [&](int i, int) {
            if (runPlane(&jobs[i], false, x0, y0, x1, y1, out, out_stride)) fail.store(1);
        });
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
        tasks.reserve(jobs.size() * (size_t)img.subbandCount);
        for (size_t j = 0; j < jobs.size(); j++) {
            jobs[j].pre.assign(img.subbandCount, std::vector<int32_t>());
            for (int b = 0; b < img.subbandCount; b++) {
                if (jobs[j].prune_hf && img.levels >= 3 && b >= 7) continue;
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
        std::atomic<int> fail{0};
        ic::parallel_for(threads, (int)tasks.size(), [&](int i, int) {
            const Task &t = tasks[i];
            if (prefetchBand(&jobs[t.job], t.band, t.rows, t.skip)) fail.store(1);
        });
        if (fail.load()) rc = -4;
        else {
            /* phase 2: wavelet per plane */
            ic::parallel_for(threads, (int)jobs.size(), [&](int i, int) {
                if (runPlane(&jobs[i], true, x0, y0, x1, y1, out, out_stride)) fail.store(1);
            });
            if (fail.load()) rc = -4;
        }
    }
    if (rc) throw ic::error(IC_E_DECODE, "CRX decode failed (corrupt or truncated stream?)");
}

/* Checks out against a width x height Bayer destination and returns the origin pointer and row stride. */
static uint16_t *dest_of(ic_image *out, int width, int height, int *stride)
{
    ic::ImageView<uint16_t> v = ic::ImageView<uint16_t>::from(out, IC_CFA_RGGB);
    ic::require(v.width >= width && v.height >= height, "output image is smaller than the window");
    ic::require(v.stride >= INT32_MIN && v.stride <= INT32_MAX, "output stride out of range");
    *stride = (int)v.stride;
    return v.data;
}

/* Maps a CTMD status of block_of_fd / meta_of_fd (length or 0 or 1 or negative) to the ABI 2 status. */
static ic_status ctmd_status(int rc)
{
    if (rc < 0) throw ic::error(IC_E_IO, "read error in the CTMD track");
    return rc == CRXFAST_META_NA ? (ic_status)CRXFAST_META_NA : IC_OK;
}

/* Body of the two camera info forms; fd is open. */
static ic_status camera_info_of(crx_fd fd, uint8_t *buf, int32_t cap, int32_t *length, int32_t *big_endian)
{
    int be = 0;
    int rc = block_of_fd(fd, buf, cap, &be);
    if (rc <= CRXFAST_META_NA) return ctmd_status(rc); /* NA or an error: *length stays 0, *big_endian untouched */
    if (length) *length = rc;
    if (big_endian) *big_endian = be;
    return IC_OK;
}

} // namespace crx

/* ------------------------------------------------------------------ public API */
extern "C" {

CRXFAST_API const char *crxfast_version(void) { return "crxfast 0.3.0"; }

CRXFAST_API int32_t crxfast_abi_version(void) { return CRXFAST_ABI_VERSION; }

CRXFAST_API size_t crxfast_struct_size(int32_t id)
{
    switch (id) {
    case CRXFAST_STRUCT_INFO: return sizeof(crxfast_info);
    case CRXFAST_STRUCT_R5M2_META: return sizeof(crxfast_r5m2_meta);
    case CRXFAST_STRUCT_RENDER_PARAMS: return sizeof(crxfast_render_params);
    case CRXFAST_STRUCT_SHRINK_PARAMS: return sizeof(crxfast_shrink_params);
    case CRXFAST_STRUCT_VIEWPASS_PARAMS: return sizeof(crxfast_viewpass_params);
    default: return 0;
    }
}

CRXFAST_API const char *crxfast_last_error(void) { return ic::last_error(); }

CRXFAST_API ic_status crxfast_check_cpu(void)
{
    return crx_api([&]() -> ic_status { return IC_OK; });
}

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

CRXFAST_API ic_status crxfast_get_camera_info(const crxfast_handle *h, uint8_t *buf, int32_t cap, int32_t *length,
                                              int32_t *big_endian)
{
    return crx_api([&]() -> ic_status {
        if (length) *length = 0;
        ic::require(h && !(cap > 0 && !buf), "invalid argument");
        if (!is_r5m2_model(h->model)) return (ic_status)CRXFAST_META_NA;
        return camera_info_of(h->fd, buf, cap, length, big_endian);
    });
}

CRXFAST_API ic_status crxfast_get_r5m2_meta(const crxfast_handle *h, crxfast_r5m2_meta *meta)
{
    return crx_api([&]() -> ic_status {
        ic::require(h && meta, "invalid argument");
        if (!is_r5m2_model(h->model)) return (ic_status)CRXFAST_META_NA;
        return ctmd_status(meta_of_fd(h->fd, meta));
    });
}

CRXFAST_API ic_status crxfast_camera_info_path(const char *path, uint8_t *buf, int32_t cap, int32_t *length,
                                               int32_t *big_endian)
{
    return crx_api([&]() -> ic_status {
        if (length) *length = 0;
        ic::require(!(cap > 0 && !buf), "invalid argument");
        return with_path(path, [&](crx_fd fd) { return camera_info_of(fd, buf, cap, length, big_endian); });
    });
}

CRXFAST_API ic_status crxfast_r5m2_meta_path(const char *path, crxfast_r5m2_meta *meta)
{
    return crx_api([&]() -> ic_status {
        ic::require(meta != nullptr, "invalid argument");
        return with_path(path, [&](crx_fd fd) { return ctmd_status(meta_of_fd(fd, meta)); });
    });
}

CRXFAST_API ic_status crxfast_open(const char *path, crxfast_handle **out)
{
    if (out) *out = nullptr;
    return crx_api([&]() -> ic_status {
        ic::require(path && out, "invalid argument");
        std::unique_ptr<crxfast_handle, void (*)(crxfast_handle *)> h(new crxfast_handle(), crxfast_close);
        h->fd = CRX_BADFD;
        h->path = path;
        h->last_rs = h->last_re = 0;
        /* open the file first: LibRaw's own error for a missing file varies ("Image too big"), a missing or
         * unreadable file is always IC_E_IO here */
        h->fd = crx_fopen(path);
        if (h->fd == CRX_BADFD) throw ic::error(IC_E_IO, "cannot open file for reading");
        {
            LibRawOpen lr;
            int r = lr.open_file(path);
            if (r) {
                ic_status st = r == LIBRAW_IO_ERROR              ? IC_E_IO
                               : r == LIBRAW_UNSUFFICIENT_MEMORY ? IC_E_NOMEM
                                                                 : IC_E_FORMAT;
                throw ic::error(st, std::string("LibRaw open_file failed: ") + libraw_strerror(r));
            }
            if (lr.grab(h.get())) throw ic::error(IC_E_FORMAT, "not a CRX (CR3) raw or unsupported CRX header");
            h->model = lr.imgdata.idata.model;
        }
        std::vector<uint8_t> hdrBuf(h->mdatHdrSize);
        if (crx_pread(h->fd, hdrBuf.data(), h->mdatHdrSize, h->data_offset) != h->mdatHdrSize)
            throw ic::error(IC_E_IO, "short read of the CRX mdat header");
        int tileW = h->img.hdrTileWidth, tileH = h->img.hdrTileHeight;
        if (readImageHeaders(&h->img, hdrBuf.data(), h->mdatHdrSize, tileW, tileH, h->fd))
            throw ic::error(IC_E_FORMAT, "CRX mdat header parse failed");
        *out = h.release();
        return IC_OK;
    });
}

CRXFAST_API void crxfast_close(crxfast_handle *h)
{
    if (!h) return;
    if (h->fd != CRX_BADFD) crx_fclose(h->fd);
    delete h;
}

CRXFAST_API ic_status crxfast_get_info(const crxfast_handle *h, crxfast_info *info)
{
    return crx_api([&]() -> ic_status {
        ic::require(h && info, "invalid argument");
        *info = h->info;
        return IC_OK;
    });
}

CRXFAST_API ic_status crxfast_last_rows(const crxfast_handle *h, int32_t *rs, int32_t *re)
{
    return crx_api([&]() -> ic_status {
        ic::require(h != nullptr, "invalid argument");
        if (rs) *rs = h->last_rs;
        if (re) *re = h->last_re;
        return IC_OK;
    });
}

CRXFAST_API ic_status crxfast_decode_window(crxfast_handle *h, const ic_box *win, int32_t plane_mask, int32_t threads,
                                            int32_t guard, ic_image *out)
{
    return crx_api([&]() -> ic_status {
        ic::require(h && win && out, "invalid argument");
        if (guard <= 0) guard = 32;
        const crxfast_info &I = h->info;
        int x0 = win->x0, y0 = win->y0, x1 = win->x1, y1 = win->y1;
        ic::require(!((x0 | y0 | x1 | y1) & 1) && x0 >= 0 && y0 >= 0 && x1 <= I.raw_width && y1 <= I.raw_height &&
                        x1 > x0 && y1 > y0,
                    "window must be even-aligned and inside the sensor");
        int stride = 0;
        uint16_t *dst = dest_of(out, x1 - x0, y1 - y0, &stride);
        int rs = (y0 - guard) / 2;
        if (rs < 0) rs = 0;
        int re = (y1 + guard) / 2;
        decode_rows(h, rs, re, x0, y0, x1, y1, plane_mask, ic::resolve_threads(threads, 0), dst, stride);
        return IC_OK;
    });
}

CRXFAST_API ic_status crxfast_decode_full(crxfast_handle *h, int32_t plane_mask, int32_t threads, ic_image *out)
{
    return crx_api([&]() -> ic_status {
        ic::require(h && out, "invalid argument");
        const crxfast_info &I = h->info;
        int stride = 0;
        uint16_t *dst = dest_of(out, I.raw_width, I.raw_height, &stride);
        decode_rows(h, 0, I.plane_height, 0, 0, I.raw_width, I.raw_height, plane_mask, ic::resolve_threads(threads, 0),
                    dst, stride);
        return IC_OK;
    });
}

CRXFAST_API ic_status crxfast_render(crxfast_handle *h, const ic_box *crop, const crxfast_render_params *p,
                                     ic_image *out)
{
    return crx_api([&]() -> ic_status {
        ic::require(h && crop && p && out && p->lut, "invalid argument");
        const crxfast_info &I = h->info;
        const int x0 = crop->x0, y0 = crop->y0, x1 = crop->x1, y1 = crop->y1;
        ic::require(x0 >= 0 && y0 >= 0 && x1 <= I.raw_width && y1 <= I.raw_height && x1 > x0 && y1 > y0,
                    "crop must be inside the sensor");
        ic::require((p->plane_mask & 0x0F) == 0x0F, "crxfast_render needs all four planes");
        bool levels_ok = p->white > 0.f;
        for (int i = 0; i < 4; i++) levels_ok = levels_ok && p->black[i] >= 0.f && p->black[i] < p->white;
        ic::require(levels_ok, "black levels must be below the white level");
        ic::require(p->wb[0] > 0.f && p->wb[1] > 0.f && p->wb[2] > 0.f, "white balance multipliers must be positive");
        ic::ImageView<uint8_t> v = ic::ImageView<uint8_t>::from(out, IC_RGB8);
        ic::require(v.width >= x1 - x0 && v.height >= y1 - y0, "output image is smaller than the crop");
        /* the box plus the demosaic pad, even-aligned and inside the sensor (the rest is mirrored by the render) */
        const int wx0 = std::max(0, x0 - 2) & ~1, wy0 = std::max(0, y0 - 2) & ~1;
        const int wx1 = std::min(I.raw_width & ~1, (x1 + 3) & ~1), wy1 = std::min(I.raw_height & ~1, (y1 + 3) & ~1);
        ic::require(wx1 - wx0 >= 4 && wy1 - wy0 >= 4, "sensor window too small");
        const int ww = wx1 - wx0, wh = wy1 - wy0, threads = ic::resolve_threads(p->threads, 0);
        std::unique_ptr<uint16_t[]> win(new uint16_t[(size_t)ww * wh]); /* every sample is written by the decode */
        int rs = (wy0 - 32) / 2;
        if (rs < 0) rs = 0;
        decode_rows(h, rs, (wy1 + 32) / 2, wx0, wy0, wx1, wy1, p->plane_mask, threads, win.get(), ww);
        render_window(win.get(), ww, wx0, wy0, wx1, wy1, I.cfa_layout, x0, y0, x1 - x0, y1 - y0, *p, v.data, v.stride,
                      threads);
        return IC_OK;
    });
}

CRXFAST_API ic_status crxfast_shrink_hf(const ic_image *in, const crxfast_shrink_params *p, ic_image *out)
{
    return crx_api([&]() -> ic_status {
        ic::require(in && p && out, "invalid argument");
        shrink_mosaic(in, *p, out);
        return IC_OK;
    });
}

} // extern "C"

/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast cr3open.cpp - native open of a Canon CR3 file: the ISO base media container, the CRX track header, the
 * Canon maker notes (colour data, white balance, black and white levels, frame geometry, exposure) and the colour
 * matrices of the camera.
 *
 * Derived from LibRaw (https://www.libraw.org), the CR3 container parser (src/metadata/cr3_parser.cpp), the Canon
 * maker note reader (src/metadata/canon.cpp, makernotes.cpp), the TIFF/EXIF reader and the Canon part of
 * identify.cpp, adobe_coeff() and cam_xyz_coeff():
 *   Copyright 2008-2025 LibRaw LLC (info@libraw.org)
 *   Copyright (C) 2018-2019 Alexey Danilchenko (CR3 container and CRX header)
 * LibRaw offers these files under the GNU Lesser General Public License version 2.1 or the Common Development and
 * Distribution License 1.0, at the user's choice. crxfast takes them under the LGPL version 2.1, and this file is
 * distributed under the GNU Lesser General Public License version 2.1 only (see LICENSE and NOTICE.md).
 *
 * What it does: the same walk over the file as LibRaw's open (container atoms, the Canon uuid box with the CMT1 to CMT3
 * TIFF blocks, the CRX track header, the timed-metadata track CTMD), reduced to the data crxfast reports in
 * crxfast_info. Every value is computed with the same arithmetic and in the same order as LibRaw, so the reported values
 * are identical to the ones of the LibRaw build this replaces. Not ported, because nothing here reports them: thumbnails,
 * GPS, lens data, white balance presets, XMP, other makers, and the Canon colour data layouts of cameras that do not
 * write CR3.
 */
#include "internal.h"

#include <cmath>
#include <cstdint>
#include <strings.h>

#include "cr3open_data.h"

namespace {

using ic::error;

/* ---------------------------------------------------------------------------------------- file stream (LibRaw ifp) */
struct Stream {
    crx_fd fd = CRX_BADFD;
    int64_t size = 0, pos = 0;
    uint16_t order = 0x4d4d;
    static const size_t kBlk = 65536;
    std::vector<uint8_t> blk;
    int64_t blkOff = -1;
    size_t blkLen = 0;

    void init(crx_fd f)
    {
        fd = f;
        size = crx_fsize(fd);
        if (size < 0) throw error(IC_E_IO, "cannot read the file size");
        blk.resize(kBlk);
    }
    void fill(int64_t off)
    {
        int64_t r = crx_pread(fd, blk.data(), kBlk, off);
        if (r < 0) throw error(IC_E_IO, "read error");
        blkOff = off;
        blkLen = (size_t)r;
    }
    /* fread semantics: returns the bytes read, the position advances by that number */
    size_t read(void *dst, size_t n)
    {
        uint8_t *d = (uint8_t *)dst;
        size_t done = 0;
        while (done < n && pos < size) {
            int64_t bo = pos & ~(int64_t)(kBlk - 1);
            if (bo != blkOff) fill(bo);
            size_t i = (size_t)(pos - blkOff);
            if (i >= blkLen) break;
            size_t c = std::min(n - done, blkLen - i);
            memcpy(d + done, blk.data() + i, c);
            done += c;
            pos += (int64_t)c;
        }
        return done;
    }
    int getc1()
    {
        uint8_t c;
        return read(&c, 1) == 1 ? c : -1;
    }
    void seek(int64_t off, int whence = SEEK_SET)
    {
        int64_t np = whence == SEEK_CUR ? pos + off : off;
        if (np < 0) return; /* negative seeks are ignored */
        pos = np;
    }
    int64_t tell() const { return pos; }
    unsigned sget2(const uint8_t *s) const
    { return order == 0x4949 ? (unsigned)(s[0] | s[1] << 8) : (unsigned)(s[0] << 8 | s[1]); }
    unsigned sget4(const uint8_t *s) const
    {
        return order == 0x4949 ? (unsigned)(s[0] | s[1] << 8 | s[2] << 16 | (unsigned)s[3] << 24)
                               : (unsigned)(s[0] << 24 | s[1] << 16 | s[2] << 8 | s[3]);
    }
    unsigned short get2()
    {
        uint8_t s[2] = {0xff, 0xff};
        read(s, 2);
        return (unsigned short)sget2(s);
    }
    unsigned get4()
    {
        uint8_t s[4] = {0xff, 0xff, 0xff, 0xff};
        read(s, 4);
        return sget4(s);
    }
    /* fgets(buf, n) */
    void fgets_(char *buf, int n)
    {
        int i = 0;
        while (i < n - 1) {
            int c = getc1();
            if (c < 0) break;
            buf[i++] = (char)c;
            if (c == '\n') break;
        }
        buf[i] = 0;
    }
    double getreal(int type)
    {
        union {
            char c[8];
            double d;
            float f;
            int i;
        } u;
        union {
            double d;
        } v;
        switch (type) {
        case 3: return (unsigned short)get2();
        case 4: return (unsigned int)get4();
        case 5:
            u.d = (unsigned int)get4();
            v.d = (unsigned int)get4();
            return u.d / (v.d ? v.d : 1);
        case 8: return (signed short)get2();
        case 9: return (signed int)get4();
        case 10:
            u.d = (signed int)get4();
            v.d = (signed int)get4();
            return u.d / (v.d ? v.d : 1);
        case 11: {
            u.i = (int)get4();
            return u.f;
        }
        case 12: {
            const uint16_t one = 1;
            bool hostLE = *(const uint8_t *)&one == 1;
            /* ntohs(0x1234) == 0x1234 is true on a big-endian host */
            int rev = 7 * ((order == 0x4949) == (!hostLE));
            for (int i = 0; i < 8; i++) u.c[i ^ rev] = (char)getc1();
            return u.d;
        }
        default: return getc1();
        }
    }
    float getrealf(int type) { return (float)getreal(type); }
};

/* ---------------------------------------------------------------------------------------- LibRaw state */
struct Track { /* crx_data_header_t */
    int32_t version = 0, f_width = 0, f_height = 0, tileWidth = 0, tileHeight = 0, nBits = 0, nPlanes = 0,
            cfaLayout = 0, encType = 0, imageLevels = 0, hasTileCols = 0, hasTileRows = 0, mdatHdrSize = 0,
            medianBits = 0;
    uint32_t MediaSize = 0;
    int64_t MediaOffset = 0;
    uint32_t MediaType = 0, sample_count = 0;
};

static const int kMaxTracks = 16;

static float powf64l(float a, float b) { return (b > 64.f || b < -64.f) ? 0.f : powf(a, b); }
static int rggb2rgbg(int q) { return q ^ (q >> 1); }
static float canonConvertAperture(unsigned short in)
{
    if (in == 0xffe0 || in == 0x7fff) return 0.f;
    return powf64l(2.f, float(in) / 64.f);
}

struct Cr3 {
    Stream f;
    /* image data (idata, sizes, color, other, Canon makernote) */
    float iso_speed = 0, shutter = 0, aperture = 0, focal_len = 0;
    float cam_mul[4] = {0, 1, 0, 0}, pre_mul[4] = {1, 1, 1, 0};
    float rgb_cam[3][4] = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}};
    float cam_xyz[4][3] = {};
    int black = 0, cblack[4] = {};
    char make[64] = "Canon", model[64] = "";
    unsigned long long unique_id = 0;
    int ChannelBlackLevel[4] = {}, AverageBlackLevel = 0, NormalWhiteLevel = 0, SpecularWhiteLevel = 0;
    short SensorWidth = 0, SensorHeight = 0;
    short DefCrop[4] = {-1, -1, 0, 0}; /* l, t, r, b */
    short ISOgain[2] = {0, 0};
    unsigned wbi = 0;
    float CurAp = 0;
    unsigned multishot[4] = {};
    unsigned short insetW = 0, insetH = 0, insetL = 0, insetT = 0;
    bool rawAspect = false; /* tag 0x009a (AspectInfo) was parsed */
    unsigned short raw_width = 0, raw_height = 0, width = 0, height = 0, left_margin = 0, top_margin = 0;
    unsigned filters = 0;
    int tiff_bps = 0;
    int metadata_blocks = 0;
    bool CTMDtag = false;
    /* container */
    Track tr[kMaxTracks];
    short nTrack = -1, TrackType = 0, trackCount = -1, trackSelected = -1;
    int64_t data_offset = 0, data_size = 0;

    /* ------------------------------------------------------------------ TIFF helpers */
    static unsigned unitBytes(unsigned type)
    {
        static const int t[20] = {1, 1, 1, 2, 4, 8, 1, 1, 2, 4, 8, 4, 8, 4, 2, 8, 8, 8, 8, 8};
        return (unsigned)t[type <= 18 ? type : 0];
    }
    void tiffGet(int64_t base, unsigned &tag, unsigned &type, unsigned &len, int64_t &save)
    {
        int64_t pos = f.tell(), fsz = f.size;
        if (fsz < 12 || (fsz - pos) < 12) throw error(IC_E_IO, "unexpected end of file in a TIFF block");
        tag = f.get2();
        type = f.get2();
        len = f.get4();
        save = f.tell() + 4;
        if (len * unitBytes(type) > 4) f.seek((int64_t)f.get4() + base);
    }
    bool badHdr() { return ((f.order != 0x4d4d && f.order != 0x4949) || f.get2() != 0x002a || f.get4() != 8); }

    /* ------------------------------------------------------------------ Canon maker note */
    void canonColorData(unsigned len, int64_t save1)
    {
        int64_t offBL = 0, offBL2 = 0, offWL = 0;
        int bls = 0;
        auto asShot = [&](int offset) {
            f.get2(); /* ColorDataSubVer */
            f.seek(save1 + (offset << 1));
            for (int c = 0; c < 4; c++) cam_mul[rggb2rgbg(c)] = (float)f.get2();
        };
        auto cr3Color = [&](int offset) {
            offBL2 = save1 + ((offset + 0x0102) << 1);
            offBL = save1 + ((offset + 0x02d1) << 1);
            offWL = save1 + ((offset + 0x02d5) << 1);
        };
        switch (len) {
        case 1820:
        case 1824:
        case 1816:
            asShot(0x0047);
            cr3Color(0x0047);
            break;
        case 1770:
        case 2024:
        case 3656:
            asShot(0x0055);
            cr3Color(0x0055);
            break;
        case 3973:
        case 3778:
            asShot(0x0069);
            offBL2 = save1 + ((0x0069 + 0x0102) << 1);
            offBL = save1 + ((0x0069 + 0x0213) << 1);
            offWL = save1 + ((0x0069 + 0x0217) << 1);
            break;
        case 4528:
            asShot(0x0069);
            offBL2 = save1 + ((0x0069 + 0x0116) << 1);
            offBL = save1 + ((0x0069 + 0x0227) << 1);
            offWL = save1 + ((0x0069 + 0x022b) << 1);
            break;
        default: f.get2(); break; /* colour data layouts of older, non-CR3 cameras are not read */
        }
        if (offBL) {
            f.seek(offBL);
            for (int c = 0; c < 4; c++) bls += (ChannelBlackLevel[rggb2rgbg(c)] = f.get2());
            AverageBlackLevel = bls / 4;
        }
        if (offWL) {
            if ((offWL - offBL) != 8) f.seek(offWL);
            NormalWhiteLevel = f.get2();
            SpecularWhiteLevel = f.get2();
        }
        if (!AverageBlackLevel && offBL2) {
            f.seek(offBL2);
            for (int c = 0; c < 4; c++) bls += (ChannelBlackLevel[rggb2rgbg(c)] = f.get2());
            AverageBlackLevel = bls / 4;
        }
        f.seek(save1);
    }
    void canonArea(short *a)
    {
        a[0] = (short)f.get2();
        a[1] = (short)f.get2();
        a[2] = (short)f.get2();
        a[3] = (short)f.get2();
    }
    void canonTag(unsigned tag, unsigned len)
    {
        if (tag == 0x0004) {
            f.get2();
            ISOgain[0] = (short)f.get2();
            ISOgain[1] = (short)f.get2();
            if (ISOgain[1] != 0x7fff) {
                float real_ISO = floorf(100.f * powf64l(2.f, float(ISOgain[0] + ISOgain[1]) / 32.f - 5.f));
                if (!iso_speed || iso_speed == 65535) iso_speed = real_ISO;
            }
            f.get4();
            int i = f.get2();
            if ((i != 0xffff) && !shutter) shutter = powf64l(2.f, float((short)i) / -32.0f);
            f.get2();
            wbi = f.get2();
            f.get2();
            f.get2(); /* shot_order */
            f.seek(4, SEEK_CUR);
            short tempAp;
            tempAp = (short)f.get2();
            tempAp = (short)f.get2();
            f.get2();
            f.get2();
            f.seek(8 - 32, SEEK_CUR);
            if ((tempAp = (short)f.get2()) != 0x7fff) CurAp = canonConvertAperture((unsigned short)tempAp);
            if (CurAp < 0.7f) {
                f.seek(32, SEEK_CUR);
                CurAp = canonConvertAperture(f.get2());
            }
            if (!aperture) aperture = CurAp;
        } else if (tag == 0x009a) {
            rawAspect = true;
            f.get4();
            insetW = (unsigned short)f.get4();
            insetH = (unsigned short)f.get4();
            insetL = (unsigned short)f.get4();
            insetT = (unsigned short)f.get4();
        } else if (tag == 0x00a4) {
            f.seek((int64_t)wbi * 48, SEEK_CUR);
            for (int c = 0; c < 3; c++) cam_mul[c] = f.get2();
        } else if (tag == 0x00e0) {
            f.get2();
            SensorWidth = (short)f.get2();
            SensorHeight = (short)f.get2();
            f.seek(4, SEEK_CUR);
            canonArea(DefCrop);
            short lob[4];
            canonArea(lob);
        } else if (tag == 0x4001 && len > 500) {
            canonColorData(len, f.tell());
        } else if (tag == 0x4021) {
            if ((multishot[0] = f.get4()) && (multishot[1] = f.get4())) {
                if (len >= 4) {
                    multishot[2] = f.get4();
                    multishot[3] = f.get4();
                }
                for (int c = 0; c < 4; c++) cam_mul[c] = 1024;
            }
        }
    }
    void makernote(int64_t base, unsigned uptag)
    {
        if (metadata_blocks++ > 1024) throw error(IC_E_FORMAT, "too many maker note blocks");
        uint16_t sorder = f.order;
        f.seek(-12, SEEK_CUR);
        uint8_t b12[12];
        f.read(b12, 12);
        uint8_t buf[10];
        memset(buf, 0, sizeof buf);
        f.read(buf, 10);
        if (!strncmp((char *)buf, "KDK", 3) || !strncmp((char *)buf, "VER", 3) || !strncmp((char *)buf, "IIII", 4) ||
            !strncmp((char *)buf, "MMMM", 4))
            return;
        wbi = 0;
        if (!strncmp((char *)buf, "CMT3", 4)) {
            f.order = (uint16_t)f.sget2(buf + 4);
            f.seek(2, SEEK_CUR);
        } else if (CTMDtag) {
            f.order = (uint16_t)f.sget2(buf);
            f.seek(-2, SEEK_CUR);
        } else f.seek(-10, SEEK_CUR);
        unsigned entries = f.get2();
        if (entries > 1000) return;
        uint16_t morder = f.order;
        const bool canon = !strncmp(make, "Canon", 5);
        while (entries--) {
            f.order = morder;
            unsigned tag, type, len;
            int64_t save;
            tiffGet(base, tag, type, len, save);
            tag |= uptag << 16;
            int64_t pos = f.tell();
            if (len > 100u * 1024 * 1024) goto next;
            if (len > 8 && pos + (int64_t)len > 2 * f.size) {
                f.seek(save);
                continue;
            }
            if (canon) {
                if (tag == 0x000d && len < 256000) {
                    /* CameraInfo: only moves the position */
                    f.seek(len, SEEK_CUR);
                } else if (tag == 0x0010) {
                    unique_id = f.get4();
                } else canonTag(tag, len);
            }
            if (tag == 0x00a1 && type == 7) {
                f.order = 0x4949;
                f.seek(140, SEEK_CUR);
                for (int c = 0; c < 3; c++) cam_mul[c] = float(f.get4());
            } else if (tag == 0xb001 && type == 3) {
                unique_id = f.get2();
            } else if ((tag == 0x0f00 && type == 7) || (tag == 0x2011 && len == 2)) {
                if (tag == 0x0f00) {
                    if (len == 614) f.seek(176, SEEK_CUR);
                    else if (len == 734 || len == 1502) f.seek(148, SEEK_CUR);
                    else goto next;
                }
                f.order = 0x4d4d;
                cam_mul[0] = float(f.get2()) / 256.f;
                cam_mul[2] = float(f.get2()) / 256.f;
            }
        next:
            f.seek(save);
        }
        f.order = sorder;
    }

    /* ------------------------------------------------------------------ TIFF IFD0 (CMT1) and EXIF (CMT2) */
    void parseExif(int64_t base)
    {
        unsigned entries = f.get2();
        while (entries--) {
            unsigned tag, type, len;
            int64_t save;
            tiffGet(base, tag, type, len, save);
            int64_t sp = f.tell();
            if (len > 8 && sp + (int64_t)len > f.size * 2) {
                f.seek(save);
                continue;
            }
            switch (tag) {
            case 0x829a: shutter = f.getrealf(type); break;
            case 0x829d: aperture = f.getrealf(type); break;
            case 0x8827: iso_speed = f.get2(); break;
            case 0x8832:
                if (iso_speed == 0xffff && (!strncasecmp(make, "SONY", 4) || !strncasecmp(make, "CANON", 5)))
                    iso_speed = f.getrealf(type);
                break;
            case 0x9201: {
                double expo;
                if ((expo = -f.getreal(type)) < 128 && shutter == 0.) shutter = powf64l(2.0f, float(expo));
                break;
            }
            case 0x9202: {
                double ape;
                if (fabs(ape = f.getreal(type)) < 256.0 && !aperture) aperture = powf64l(2.0f, float(ape / 2.0));
                break;
            }
            case 0x920a: focal_len = f.getrealf(type); break;
            case 0x927c:
                if (!strncmp(make, "Canon", 5)) makernote(base, 0);
                break;
            }
            f.seek(save);
        }
    }
    void parseIfd0(int64_t base)
    {
        unsigned entries = f.get2();
        if (entries > 512) return;
        while (entries--) {
            unsigned tag, type, len;
            int64_t save;
            tiffGet(base, tag, type, len, save);
            int64_t sp = f.tell();
            if (len > 8 && sp + (int64_t)len > f.size * 2) {
                f.seek(save);
                continue;
            }
            switch (tag) {
            case 0x010f: f.fgets_(make, 64); break;
            case 0x0110: f.fgets_(model, 64); break;
            case 0x829a: shutter = f.getrealf(type); break;
            case 0x829d: aperture = f.getrealf(type); break;
            case 0x920a: focal_len = f.getrealf(type); break;
            case 0x8769:
                f.seek((int64_t)f.get4() + base);
                parseExif(base);
                break;
            }
            f.seek(save);
        }
    }

    /* ------------------------------------------------------------------ CRX track header */
    int parseCrxHeader(const uint8_t *d, int nT, int64_t size)
    {
        if (nT < 0 || nT >= kMaxTracks || size < 32) return -1;
        Track &t = tr[nT];
        t.version = (int32_t)sgetn(2, d + 4);
        t.f_width = (int32_t)sgetn(4, d + 8);
        t.f_height = (int32_t)sgetn(4, d + 12);
        t.tileWidth = (int32_t)sgetn(4, d + 16);
        t.tileHeight = (int32_t)sgetn(4, d + 20);
        t.nBits = d[24];
        t.nPlanes = d[25] >> 4;
        t.cfaLayout = d[25] & 0xf;
        t.encType = d[26] >> 4;
        t.imageLevels = d[26] & 0xf;
        t.hasTileCols = d[27] >> 7;
        t.hasTileRows = (d[27] >> 6) & 1;
        t.mdatHdrSize = (int32_t)sgetn(4, d + 28);
        int extHeader = d[32] >> 7;
        int useMedianBits = 0;
        t.medianBits = t.nBits;
        if (extHeader && size >= 56 && t.nPlanes == 4) useMedianBits = d[56] >> 6 & 1;
        if (useMedianBits && size >= 84) t.medianBits = d[84];
        if ((t.version != 0x100 && t.version != 0x200) || !t.mdatHdrSize) return -1;
        if (t.encType == 1) {
            if (t.nBits > 15) return -1;
        } else {
            if (t.encType != 0 && t.encType != 3) return -1;
            if (t.nBits > 14) return -1;
        }
        if (t.nPlanes == 1) {
            if (t.cfaLayout || t.encType || t.nBits != 8) return -1;
        } else if (t.nPlanes != 4 || t.f_width & 1 || t.f_height & 1 || t.tileWidth & 1 || t.tileHeight & 1 ||
                   t.cfaLayout > 3 || t.nBits == 8)
            return -1;
        if (t.tileWidth > t.f_width || t.tileHeight > t.f_height) return -1;
        if (t.imageLevels > 3 || t.hasTileCols > 1 || t.hasTileRows > 1) return -1;
        return 0;
    }

    /* ------------------------------------------------------------------ CTMD track */
    int parseCtmd(int trackIdx)
    {
        Track &t = tr[trackIdx];
        uint16_t sorder = f.order;
        f.order = 0x4949;
        int err = 0;
        if (t.MediaType != 3) {
            f.order = sorder;
            return -10;
        }
        uint32_t relInDir = 0, relInBox;
        int64_t fsz = f.size;
        while (relInDir + 6 < t.MediaSize) {
            if (t.MediaOffset + relInDir > fsz - 6) {
                err = -11;
                goto fin;
            }
            f.seek(t.MediaOffset + relInDir);
            {
                unsigned szItem = f.get4();
                unsigned tItem = f.get2();
                if (szItem < 1 || relInDir + szItem > t.MediaSize) {
                    err = -11;
                    goto fin;
                }
                if (tItem == 7 || tItem == 8 || tItem == 9) {
                    relInBox = relInDir + 12;
                    while (relInBox + 8 < relInDir + szItem) {
                        if (t.MediaOffset + relInBox > fsz - 8) {
                            err = -11;
                            goto fin;
                        }
                        f.seek(t.MediaOffset + relInBox);
                        unsigned lTag = f.get4();
                        unsigned Tag = f.get4();
                        if (lTag < 8) {
                            err = -12;
                            goto fin;
                        }
                        if (relInBox + lTag > relInDir + szItem) {
                            err = -11;
                            goto fin;
                        }
                        if (Tag == 0x927c) {
                            f.seek(t.MediaOffset + relInBox + 8);
                            uint16_t qOrder = f.order;
                            f.order = f.get2();
                            if (badHdr()) {
                                err = -13;
                                goto fin;
                            }
                            if (tItem == 7 || tItem == 8) {
                                f.seek(-8, SEEK_CUR);
                                int64_t B = f.tell();
                                CTMDtag = true;
                                makernote(B, 0);
                                CTMDtag = false;
                            }
                            f.order = qOrder;
                        }
                        relInBox += lTag;
                    }
                }
                relInDir += szItem;
            }
        }
    fin:
        f.order = sorder;
        return err;
    }

    /* ------------------------------------------------------------------ track selection */
    void selectTrack()
    {
        int maxTrack = trackCount;
        if (maxTrack < 0) return;
        int64_t bitcounts[kMaxTracks] = {}, maxbit = 0;
        uint32_t framecounts[kMaxTracks] = {};
        for (int i = 0; i <= maxTrack && i < kMaxTracks; i++) {
            Track &t = tr[i];
            if (t.MediaType == 1) {
                bitcounts[i] = (int64_t)t.nBits * t.f_width * t.f_height;
                if (bitcounts[i] > maxbit) maxbit = bitcounts[i];
                if (t.sample_count > 1) framecounts[i] = t.sample_count;
            }
        }
        if (maxbit < 8) return;
        int mediaTracks = 0;
        uint32_t framecnt = 0;
        for (int i = 0; i <= maxTrack && i < kMaxTracks; i++)
            if (bitcounts[i] == maxbit) {
                mediaTracks++;
                if (framecounts[i] > 1 && framecounts[i] > framecnt) framecnt = framecounts[i];
            }
        if (framecnt && mediaTracks > 1) return;
        int tracki = -1;
        for (int i = 0; i <= maxTrack && i < kMaxTracks; i++)
            if (bitcounts[i] == maxbit) {
                tracki = i;
                break;
            }
        if (tracki < 0) return;
        int ctmdcount = 0;
        for (int i = 0; i <= maxTrack && i < kMaxTracks; i++) {
            if (tr[i].MediaType == 3) {
                parseCtmd(i);
                ctmdcount++;
            }
        }
        Track &t = tr[tracki];
        data_offset = t.MediaOffset;
        data_size = t.MediaSize;
        raw_width = (unsigned short)t.f_width;
        raw_height = (unsigned short)t.f_height;
        tiff_bps = t.encType == 3 ? t.medianBits : t.nBits;
        switch (t.cfaLayout) {
        case 0: filters = 0x94949494; break;
        case 1: filters = 0x61616161; break;
        case 2: filters = 0x49494949; break;
        case 3: filters = 0x16161616; break;
        }
        trackSelected = (short)tracki;
        if (ctmdcount == 1 && multishot[0] && multishot[1])
            for (int c = 0; c < 4; c++) cam_mul[c] = 1024;
    }

    /* ------------------------------------------------------------------ container */
    int parseCR3(int64_t oAtomList, int64_t szAtomList, short &nesting, char *stack, int64_t filesz)
    {
        struct A {
            const char *n;
            int t;
        };
        static const A atoms[] = {
            {"dinf", 1}, {"edts", 1}, {"fiin", 1}, {"ipro", 1}, {"iprp", 1}, {"mdia", 1}, {"meco", 1}, {"mere", 1},
            {"mfra", 1}, {"minf", 1}, {"moof", 1}, {"moov", 1}, {"mvex", 1}, {"paen", 1}, {"schi", 1}, {"sinf", 1},
            {"skip", 1}, {"stbl", 1}, {"stsd", 1}, {"strk", 1}, {"tapt", 1}, {"traf", 1}, {"trak", 1}, {"CCTP", 1},
            {"CRAW", 1}, {"cdsc", 2}, {"colr", 2}, {"dimg", 2}, {"free", 2}, {"frma", 2}, {"ftyp", 2}, {"hdlr", 2},
            {"hvcC", 2}, {"iinf", 2}, {"iloc", 2}, {"infe", 2}, {"ipco", 2}, {"ipma", 2}, {"iref", 2}, {"irot", 2},
            {"ispe", 2}, {"meta", 2}, {"mvhd", 2}, {"pitm", 2}, {"pixi", 2}, {"schm", 2}, {"thmb", 2}, {"tkhd", 2},
            {"url ", 2}, {"urn ", 2}, {"JPEG", 2}, {"CDI1", 2}, {"CMP1", 2}, {"CNCV", 2}, {"CCDT", 2}, {"CTBO", 2},
            {"CMT1", 2}, {"CMT2", 2}, {"CMT3", 2}, {"CMT4", 2}, {"CNOP", 2}, {"THMB", 2}, {"co64", 2}, {"mdat", 2},
            {"mdhd", 2}, {"nmhd", 2}, {"stsc", 2}, {"stsz", 2}, {"stts", 2}, {"vmhd", 2}, {"dref", 3}, {"uuid", 3},
        };
        static const char kHandler[5][5] = {"unk.", "soun", "vide", "hint", "meta"};
        static const char kCanonUuid[16] = {'\x85', '\xc0', '\xb6', '\x87', '\x82', '\x0f', '\x11', '\xe0',
                                            '\x81', '\x11', '\xf4', '\xce', '\x46', '\x2b', '\x6a', '\x48'};
        int err = 0;
        char nm[5] = {0, 0, 0, 0, 0}, mediaFmt[5] = {0, 0, 0, 0, 0}, handler[5];
        strcpy(handler, kHandler[0]);
        int64_t oAtom = oAtomList;
        nesting++;
        if (nesting > 31) return -14;
        uint16_t sOrder = f.order;
        while ((oAtom + 8) <= (oAtomList + szAtomList) && (oAtom + 8) < filesz) {
            uint64_t lHdr = 0;
            err = 0;
            f.order = 0x4d4d;
            f.seek(oAtom);
            uint8_t thdr[4] = {0, 0, 0, 0};
            if (nesting == 0) {
                f.read(thdr, 4);
                f.seek(oAtom);
            }
            uint32_t sz = f.get4();
            uint64_t szAtom = sz, oContent, szContent;
            for (int c = 0; c < 4; c++) nm[c] = stack[nesting * 4 + c] = (char)f.getc1();
            stack[(nesting + 1) * 4] = 0;
            unsigned tL = 4;
            int atomType = 0;
            for (const A &a : atoms)
                if (!strcmp(nm, a.n)) {
                    atomType = a.t;
                    break;
                }
            if (!atomType) {
                if (nesting == 0) {
                    if (!memcmp(thdr, "II*\0", 4) || !memcmp(thdr, "MM*\0", 4) ||
                        (!memcmp(handler, "unk.", 4) && nTrack >= 0)) {
                        err = 0;
                        goto fin;
                    }
                }
                err = 1;
            }
            if (szAtom == 0) {
                if (nesting != 0) {
                    err = -2;
                    goto fin;
                }
                szAtom = (uint64_t)(szAtomList - oAtom);
                oContent = oAtom + 8;
                szContent = szAtom - 8;
            } else if (szAtom == 1) {
                if ((oAtom + 16) > (oAtomList + szAtomList)) {
                    err = -3;
                    goto fin;
                }
                tL = 8;
                uint64_t upper = f.get4();
                uint64_t lower = f.get4();
                szAtom = ((upper & 0x7fffffff) << 32) | lower;
                if (szAtom < 16) {
                    err = -3;
                    goto fin;
                }
                oContent = oAtom + 16;
                szContent = szAtom - 16;
            } else {
                oContent = oAtom + 8;
                szContent = szAtom - 8;
            }
            if (szAtom < 8) {
                err = -3;
                goto fin;
            }
            if (!strcmp(stack, "uuid")) { /* top-level uuid: XMP and preview thumbnails only, nothing reported */ }
            if (!strcmp(nm, "trak")) {
                nTrack++;
                TrackType = 0;
                if (nTrack >= kMaxTracks) break;
            }
            {
                Track *cur = (nTrack >= 0 && nTrack < kMaxTracks) ? &tr[nTrack] : nullptr;
                if (!strcmp(stack, "moovuuid")) {
                    lHdr = 16;
                    char uuid[16];
                    memset(uuid, 0, 16);
                    f.read(uuid, 16);
                    if (!strncmp(uuid, kCanonUuid, 16)) atomType = 1;
                    else f.seek(-16, SEEK_CUR);
                } else if (!strcmp(stack, "moovuuidCCTP")) {
                    lHdr = 12;
                } else if (!strcmp(stack, "moovuuidCMT1")) {
                    uint16_t q = f.order;
                    f.order = f.get2();
                    if (tL != 4 || badHdr()) {
                        err = -4;
                        goto fin;
                    }
                    parseIfd0((int64_t)oContent);
                    f.order = q;
                } else if (!strcmp(stack, "moovuuidCMT2")) {
                    uint16_t q = f.order;
                    f.order = f.get2();
                    if (tL != 4 || badHdr()) {
                        err = -5;
                        goto fin;
                    }
                    parseExif((int64_t)oContent);
                    f.order = q;
                } else if (!strcmp(stack, "moovuuidCMT3")) {
                    uint16_t q = f.order;
                    f.order = f.get2();
                    if (tL != 4 || badHdr()) {
                        err = -6;
                        goto fin;
                    }
                    f.seek(-12, SEEK_CUR);
                    makernote((int64_t)oContent, 0);
                    f.order = q;
                } else if (!strcmp(stack, "moovuuidCMT4")) {
                    uint16_t q = f.order;
                    f.order = f.get2();
                    if (tL != 4 || badHdr()) {
                        err = -6;
                        goto fin;
                    }
                    f.order = q;
                } else if (!strcmp(stack, "moovtrakmdiahdlr")) {
                    f.seek(8, SEEK_CUR);
                    for (int c = 0; c < 4; c++) handler[c] = (char)f.getc1();
                    for (int c = 1; c < 5; c++)
                        if (!strcmp(handler, kHandler[c])) {
                            TrackType = (short)c;
                            break;
                        }
                } else if (!strcmp(stack, "moovtrakmdiaminfstblstsd")) {
                    if (szContent >= 16) {
                        f.seek(12, SEEK_CUR);
                        lHdr = 8;
                    } else {
                        err = -7;
                        goto fin;
                    }
                    for (int c = 0; c < 4; c++) mediaFmt[c] = (char)f.getc1();
                    if (TrackType == 2 && !strcmp(mediaFmt, "CRAW")) {
                        if (szContent >= 44) f.seek(24, SEEK_CUR);
                        else {
                            err = -8;
                            goto fin;
                        }
                    } else {
                        atomType = 2;
                        lHdr = 0;
                    }
                    f.get2();
                    f.get2();
                } else if (!strcmp(stack, "moovtrakmdiaminfstblstsdCRAW")) {
                    lHdr = 82;
                } else if (!strcmp(stack, "moovtrakmdiaminfstblstsdCRAWCMP1")) {
                    int64_t readSize = szContent > 85 ? 85 : (int64_t)szContent;
                    uint8_t cmp1[85];
                    if (szContent >= 40) {
                        memset(cmp1, 0, (size_t)readSize);
                        f.read(cmp1, (size_t)readSize);
                    } else {
                        err = -7;
                        goto fin;
                    }
                    if (!parseCrxHeader(cmp1, nTrack, readSize)) cur->MediaType = 1;
                } else if (!strcmp(stack, "moovtrakmdiaminfstblstsdCRAWJPEG")) {
                    if (cur) cur->MediaType = 2;
                } else if (!strcmp(stack, "moovtrakmdiaminfstblstsz")) {
                    if (szContent >= 12 && cur) {
                        f.seek(4, SEEK_CUR);
                        int sampleSize = (int)f.get4();
                        int entries = (int)f.get4();
                        cur->sample_count = (uint32_t)entries;
                        if (sampleSize) cur->MediaSize = (uint32_t)sampleSize;
                        else {
                            if (entries < 1 || entries > 1000000) {
                                err = -10;
                                goto fin;
                            }
                            cur->MediaSize = f.get4();
                        }
                    }
                } else if (!strcmp(stack, "moovtrakmdiaminfstblco64")) {
                    if (szContent >= 16 && cur) {
                        f.seek(4, SEEK_CUR);
                        uint32_t entries = f.get4();
                        if (entries < 1 || entries > 1000000) {
                            err = -11;
                            goto fin;
                        }
                        uint32_t hi = f.get4();
                        uint32_t lo = f.get4();
                        cur->MediaOffset = (int64_t)(((uint64_t)hi << 32) | lo);
                    }
                } else if (!strcmp(stack, "moovtrakmdiaminfstblstsc")) {
                    if (szContent >= 12) {
                        f.seek(4, SEEK_CUR);
                        int entries = (int)f.get4();
                        if (entries < 1 || entries > 1000000) {
                            err = -9;
                            goto fin;
                        }
                    }
                }
                if (cur && cur->MediaSize && cur->MediaOffset &&
                    ((uint64_t)oAtom + szAtom) >= (uint64_t)(oAtomList + szAtomList) &&
                    !strncmp(stack, "moovtrakmdiaminfstbl", 20)) {
                    if (TrackType == 4 && !strcmp(mediaFmt, "CTMD")) cur->MediaType = 3;
                }
            }
            if (atomType == 1) {
                err = parseCR3((int64_t)(oContent + lHdr), (int64_t)(szContent - lHdr), nesting, stack, filesz);
                if (err) goto fin;
            }
            oAtom += (int64_t)szAtom;
        }
    fin:
        nesting--;
        if (nesting >= 0) stack[nesting * 4] = 0;
        f.order = sOrder;
        return err;
    }

    /* ------------------------------------------------------------------ colour matrix (adobe_coeff, cam_xyz_coeff) */
    static void pseudoinverse(double (*in)[3], double (*out)[3], int size)
    {
        double work[3][6], num;
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 6; j++) work[i][j] = j == i + 3;
            for (int j = 0; j < 3; j++)
                for (int k = 0; k < size && k < 4; k++) work[i][j] += in[k][i] * in[k][j];
        }
        for (int i = 0; i < 3; i++) {
            num = work[i][i];
            for (int j = 0; j < 6; j++)
                if (fabs(num) > 0.00001f) work[i][j] /= num;
            for (int k = 0; k < 3; k++) {
                if (k == i) continue;
                num = work[k][i];
                for (int j = 0; j < 6; j++) work[k][j] -= work[i][j] * num;
            }
        }
        for (int i = 0; i < size && i < 4; i++)
            for (int j = 0; j < 3; j++) {
                out[i][j] = 0;
                for (int k = 0; k < 3; k++) out[i][j] += work[j][k + 3] * in[i][k];
            }
    }
    void camXyzCoeff(double camxyz[4][3])
    {
        static const double xyz_rgb[3][3] = {
            {0.4124564, 0.3575761, 0.1804375}, {0.2126729, 0.7151522, 0.0721750}, {0.0193339, 0.1191920, 0.9503041}};
        const int colors = 3;
        double cam_rgb[4][3] = {}, inverse[4][3] = {}, num;
        for (int i = 0; i < colors && i < 4; i++)
            for (int j = 0; j < 3; j++) {
                cam_rgb[i][j] = 0;
                for (int k = 0; k < 3; k++) cam_rgb[i][j] += camxyz[i][k] * xyz_rgb[k][j];
            }
        for (int i = 0; i < colors && i < 4; i++) {
            num = 0;
            for (int j = 0; j < 3; j++) num += cam_rgb[i][j];
            if (num > 0.00001) {
                for (int j = 0; j < 3; j++) cam_rgb[i][j] /= num;
                pre_mul[i] = float(1.0 / num);
            } else {
                for (int j = 0; j < 3; j++) cam_rgb[i][j] = 0.0;
                pre_mul[i] = 1.0;
            }
        }
        pseudoinverse(cam_rgb, inverse, colors);
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < colors && j < 4; j++) rgb_cam[i][j] = float(inverse[j][i]);
    }
    /* normalized_model is the model name in the Canon table; matches LibRaw adobe_coeff for a Canon body */
    void adobeCoeff(const char *nmodel)
    {
        int bl4 = (cblack[0] + cblack[1] + cblack[2] + cblack[3]) / 4;
        int rblack = black + bl4;
        for (const auto &e : kCanonColor) {
            if (strncasecmp(nmodel, e.prefix, strlen(e.prefix))) continue;
            if (e.black > 0) {
                black = (unsigned short)e.black;
                memset(cblack, 0, sizeof cblack);
            } else if (e.black < 0 && rblack == 0) {
                black = (unsigned short)(-e.black);
                memset(cblack, 0, sizeof cblack);
            }
            if (e.trans[0]) {
                double camxyz[4][3];
                for (int j = 0; j < 12; j++) camxyz[j / 3][j % 3] = cam_xyz[j / 3][j % 3] = e.trans[j] / 10000.f;
                camXyzCoeff(camxyz);
            }
            return;
        }
    }

    /* ------------------------------------------------------------------ identify (the Canon part) */
    static void removeTrailingSpaces(char *s)
    {
        int n = (int)strlen(s);
        while (n > 0 && isspace((unsigned char)s[n - 1])) s[--n] = 0;
    }
    void identify()
    {
        char head[64];
        f.seek(0);
        if (f.read(head, 64) < 64) throw error(IC_E_FORMAT, "file too short");
        if (f.size > 2147483647LL) throw error(IC_E_FORMAT, "file too big");
        if (memcmp(head + 4, "ftypcrx ", 8)) throw error(IC_E_FORMAT, "not a CR3 file");
        strcpy(make, "Canon");
        char stack[136];
        memset(stack, 0, sizeof stack);
        short nesting = -1;
        int64_t szList = f.size;
        short nT = -1;
        int err = parseCR3(0, szList, nesting, stack, szList);
        (void)nT;
        trackCount = nTrack;
        if ((err == 0 || err == -14) && nTrack >= 0) selectTrack();
        if (trackSelected < 0) throw error(IC_E_FORMAT, "no usable CRX track");

        make[63] = 0;
        model[63] = 0;
        bool canon = !strncasecmp(make, "Canon", 5);
        if (canon) strcpy(make, "Canon");
        removeTrailingSpaces(make);
        removeTrailingSpaces(model);
        size_t i = strlen(make);
        if (!strncasecmp(model, make, i) && model[i++] == ' ') memmove(model, model + i, 64 - i);
        if (canon && tiff_bps != 15) {
            bool fromTable = false;
            for (const auto &r : kCanonSizes)
                if (raw_width == r.rw && raw_height == r.rh) {
                    width = (unsigned short)(raw_width - (left_margin = r.lm));
                    height = (unsigned short)(raw_height - (top_margin = r.tm));
                    width = (unsigned short)(width - r.wd);
                    height = (unsigned short)(height - r.hd);
                    if (r.filt) filters = r.filt;
                    fromTable = true;
                }
            if (!fromTable && AverageBlackLevel) {
                for (int c = 0; c < 4; c++) cblack[c] = ChannelBlackLevel[c];
                black = 0;
                if (SensorWidth == raw_width && SensorHeight == raw_height) {
                    left_margin = (unsigned short)((DefCrop[0] + 1) & 0xfffe);
                    width = (unsigned short)(DefCrop[2] - left_margin);
                    top_margin = (unsigned short)((DefCrop[1] + 1) & 0xfffe);
                    height = (unsigned short)(DefCrop[3] - top_margin);
                }
            }
        }
        char nmodel[64];
        strcpy(nmodel, model);
        if (canon && unique_id && unique_id != 0x80000001ULL && unique_id != 0x80000168ULL) {
            /* CanonID_EOS_D2000C / CanonID_EOS_D6000C are film-era IDs absent from the table below */
            for (const auto &e : kCanonIds)
                if (unique_id == e.id) {
                    if (!strcmp(model, "EOS Ra")) {
                        strcpy(nmodel, model);
                    } else {
                        strcpy(model, e.name);
                        strcpy(nmodel, e.name);
                    }
                    break;
                }
        }
        if (height < 22 || width < 22 || (int)width + left_margin > 65535 || (int)height + top_margin > 65535)
            throw error(IC_E_FORMAT, "unsupported frame geometry");
        if (!model[0]) {
            snprintf(model, sizeof model, "%dx%d", width, height);
            strcpy(nmodel, model);
        }
        if (raw_height < height) raw_height = height;
        if (raw_width < width) raw_width = width;
        if (raw_width < 22 || raw_width > 64000 || raw_height < 22 || raw_height > 64000 || raw_width <= left_margin ||
            raw_height <= top_margin)
            throw error(IC_E_FORMAT, "unsupported frame geometry");
        if (filters > 999) filters |= ((filters >> 2 & 0x22222222) | (filters << 2 & 0x88888888)) & filters << 1;
        bool cmulOk = true;
        for (int c = 0; c < 3; c++)
            if (cam_mul[c] <= 0.001f) cmulOk = false;
        if (cmulOk) {
            double cmin = cam_mul[0], cnorm[3];
            for (int c = 0; c < 3; c++) cmin = std::min(cmin, (double)cam_mul[c]);
            for (int c = 0; c < 3; c++) cnorm[c] = cam_mul[c] / cmin;
            double mn = cnorm[0], mx = cnorm[0];
            for (int c = 0; c < 3; c++) {
                mn = std::min(mn, cnorm[c]);
                mx = std::max(mx, cnorm[c]);
            }
            if (mn <= 0.01f || mx > 100.f) cmulOk = false;
        }
        if (!cmulOk) {
            if (cam_mul[0] > 0) cam_mul[0] = 0;
            cam_mul[3] = 0;
        }
        if (canon) adobeCoeff(nmodel);
        if (canon) insetCrop();
    }

    /* The in-camera crop, as LibRaw's open_datastream leaves it after identify:
     * an implausible Canon crop is wiped, then SensorInfo's DefaultCropAbsolute
     * is added (AspectInfo present) or replaces it. All ushort arithmetic. */
    void insetCrop()
    {
        if (insetL == 0 && insetT == 0 && (int)insetW < raw_width * 4 / 5) {
            insetL = insetT = 0xffff;
            insetW = insetH = 0;
        }
        if (DefCrop[0] != -1) {
            if (rawAspect) {
                insetL = (unsigned short)(insetL + DefCrop[0]);
                insetT = (unsigned short)(insetT + DefCrop[1]);
            } else {
                insetL = (unsigned short)DefCrop[0];
                insetT = (unsigned short)DefCrop[1];
                insetW = (unsigned short)(DefCrop[2] - DefCrop[0] + 1);
                insetH = (unsigned short)(DefCrop[3] - DefCrop[1] + 1);
            }
        }
    }
};

} // namespace

void crx_cr3_open(crxfast_handle *h)
{
    std::unique_ptr<Cr3> p(new Cr3());
    Cr3 &L = *p;
    L.f.init(h->fd);
    L.identify();

    /* from here on: the CRX track header into the handle (formerly LibRawOpen::grab) */
    if (L.trackSelected < 0 || L.trackSelected >= kMaxTracks) throw error(IC_E_FORMAT, "no usable CRX track");
    Track hdr = L.tr[L.trackSelected];
    if (L.data_size < (int64_t)hdr.mdatHdrSize)
        throw error(IC_E_FORMAT, "not a CRX (CR3) raw or unsupported CRX header");
    if (hdr.nPlanes == 4) {
        hdr.f_width >>= 1;
        hdr.f_height >>= 1;
        hdr.tileWidth >>= 1;
        hdr.tileHeight >>= 1;
    }
    ImageDesc &img = h->img;
    img.version = hdr.version;
    img.planeWidth = (uint16_t)hdr.f_width;
    img.planeHeight = (uint16_t)hdr.f_height;
    if (hdr.tileWidth < 0x16 || hdr.tileHeight < 0x16 || img.planeWidth > 0x7FFF || img.planeHeight > 0x7FFF)
        throw error(IC_E_FORMAT, "not a CRX (CR3) raw or unsupported CRX header");
    img.hdrTileWidth = hdr.tileWidth;
    img.hdrTileHeight = hdr.tileHeight;
    img.tileCols = (uint8_t)((img.planeWidth + hdr.tileWidth - 1) / hdr.tileWidth);
    img.tileRows = (uint8_t)((img.planeHeight + hdr.tileHeight - 1) / hdr.tileHeight);
    img.levels = (uint8_t)hdr.imageLevels;
    img.subbandCount = (uint8_t)(3 * img.levels + 1);
    img.nPlanes = (uint8_t)hdr.nPlanes;
    img.nBits = (uint8_t)hdr.nBits;
    img.encType = (uint8_t)hdr.encType;
    img.medianBits = (uint8_t)hdr.medianBits;
    img.cfaLayout = (uint8_t)hdr.cfaLayout;
    img.mdatOffset = L.data_offset + hdr.mdatHdrSize;
    h->data_offset = L.data_offset;
    h->data_size = L.data_size;
    h->mdatHdrSize = hdr.mdatHdrSize;

    crxfast_info &I = h->info;
    memset(&I, 0, sizeof(I));
    I.raw_width = L.raw_width;
    I.raw_height = L.raw_height;
    I.plane_width = img.planeWidth;
    I.plane_height = img.planeHeight;
    I.cleft = L.insetL;
    I.ctop = L.insetT;
    I.cwidth = L.insetW;
    I.cheight = L.insetH;
    I.left_margin = L.left_margin;
    I.top_margin = L.top_margin;
    I.width = L.width;
    I.height = L.height;
    I.nbits = hdr.nBits;
    I.maximum = (1 << hdr.nBits) - 1;
    I.cfa_layout = hdr.cfaLayout;
    I.filters = L.filters;
    I.black = L.black;
    for (int i = 0; i < 4; i++) {
        I.cblack[i] = L.cblack[i];
        I.canon_black[i] = L.ChannelBlackLevel[i];
        I.cam_mul[i] = L.cam_mul[i];
        I.pre_mul[i] = L.pre_mul[i];
    }
    I.canon_white = L.NormalWhiteLevel;
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 4; c++) I.rgb_cam[r][c] = L.rgb_cam[r][c];
    for (int r = 0; r < 4; r++)
        for (int c = 0; c < 3; c++) I.cam_xyz[r][c] = L.cam_xyz[r][c];
    I.levels = img.levels;
    I.nplanes = img.nPlanes;
    I.iso = (int)L.iso_speed;
    I.shutter = L.shutter;
    I.aperture = L.aperture;
    I.focal_len = L.focal_len;
    I.cr3_version = hdr.version;
    I.enc_type = hdr.encType;
    I.tiles_x = img.tileCols;
    I.tiles_y = img.tileRows;
    h->model = L.model;
}

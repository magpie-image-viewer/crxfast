/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast plane.cpp - per-decode plane state.
 *
 * Derived from LibRaw src/decoders/crx.cpp:
 *   Copyright (C) 2018-2019 Alexey Danilchenko
 *   Copyright (C) 2019 Alex Tutubalin, LibRaw LLC
 * LibRaw offers that file under the GNU Lesser General Public License version 2.1 or the
 * Common Development and Distribution License 1.0, at the user's choice. crxfast takes it
 * under the LGPL version 2.1, and this file is distributed under the GNU Lesser General
 * Public License version 2.1 only (see LICENSE and NOTICE.md). See the change list in internal.h.
 */
#include "internal.h"

namespace crx {

/* ------------------------------------------------------------------ per-decode plane state */
static int paramInit(BandParam *param, crx_fd fd, int64_t off, int64_t size, uint32_t subbandWidth,
                     uint32_t subbandHeight, bool supportsPartial, uint32_t roundedBitsMask, size_t firstChunk,
                     int32_t *paramData, int32_t *nonProgrData)
{
    param->paramData = paramData;
    param->nonProgrData = nonProgrData;
    param->subbandWidth = subbandWidth;
    param->subbandHeight = subbandHeight;
    param->roundedBits = 0;
    param->curLine = 0;
    param->roundedBitsMask = roundedBitsMask;
    param->supportsPartial = supportsPartial;
    param->sParam = param->kParam = 0;
    param->lineBuf0 = param->lineBuf1 = param->lineBuf2 = 0;
    if (br_init(&param->br, fd, off, size, firstChunk, lineMarginBytes(subbandWidth))) return -1;
    return 0;
}

/* rows of subband b needed to produce plane rows [0, re) (conservative) */
int bandRowsNeeded(const ImageDesc &img, int b, int re, int height)
{
    int lvl = b == 0 ? 0 : (b - 1) / 3;
    int sh = img.levels - lvl;
    int n = (re >> sh) + 4;
    return n > height ? height : n;
}

int setupPlane(PlaneJob *J)
{
    crxfast_handle *h = J->h;
    ImageDesc &img = h->img;
    TileDesc *tile = J->tile;
    CompDesc *comp = J->comp;
    PlaneComp &pc = J->pc;
    int nb = img.subbandCount;
    pc.d = comp;
    pc.tileFlag = comp->tileFlag;
    pc.prune_hf = J->prune_hf;
    pc.subBands.assign(nb, Subband());

    /* line buffers for the bands */
    size_t lineTotal = 0;
    for (int b = 0; b < nb; b++) lineTotal += comp->bands[b].width;
    J->bandLines.assign(lineTotal + 8, 0);
    size_t paramBytes = 0;
    for (int b = 0; b < nb; b++) {
        uint32_t w = comp->bands[b].width;
        paramBytes += sizeof(BandParam) + sizeof(int32_t) * (2 * w + 4) + sizeof(int32_t) * w + 128;
    }
    J->paramStore.assign(paramBytes, 0);
    uint8_t *ps = J->paramStore.data();
    int32_t *lp = J->bandLines.data();
    int64_t tileMdatOffset =
        img.mdatOffset + tile->dataOffset + tile->mdatQPDataSize + tile->mdatExtraSize + comp->dataOffset;

    for (int b = 0; b < nb; b++) {
        Subband &sb = pc.subBands[b];
        const SubbandDesc &d = comp->bands[b];
        sb.d = &d;
        sb.bandBuf = lp;
        lp += d.width;
        sb.kParam = 0;
        sb.qParam = d.qParam;
        sb.mdatOffset = tileMdatOffset + d.dataOffset;
        sb.pre = 0;
        sb.pre_count = sb.pre_used = 0;
        sb.bandParam = 0;
        if (d.dataSize) {
            if (J->prune_hf && img.levels >= 3 && b >= 7) continue;
            bool supportsPartial = false;
            uint32_t roundedBitsMask = 0;
            if (comp->supportsPartial && b == 0) {
                roundedBitsMask = comp->roundedBitsMask;
                supportsPartial = true;
            }
            ps = (uint8_t *)(((uintptr_t)ps + 63) & ~(uintptr_t)63); /* BandParam needs 8-byte alignment */
            BandParam *param = (BandParam *)ps;
            ps += sizeof(BandParam);
            ps = (uint8_t *)(((uintptr_t)ps + 63) & ~(uintptr_t)63);
            int32_t *paramData = (int32_t *)ps;
            ps += sizeof(int32_t) * (2 * d.width + 4);
            int32_t *nonProgr = supportsPartial ? 0 : (int32_t *)ps;
            ps += sizeof(int32_t) * d.width;
            /* first read: the share of the stream we expect to need for the row window (the coded size
       * of a row varies by a few percent around the mean), plus the line margin; a short estimate
       * only costs another refill */
            int need = bandRowsNeeded(img, b, J->re, d.height);
            size_t first = (size_t)((double)d.dataSize * (need + 1) / (d.height ? d.height : 1) * 1.04) +
                           lineMarginBytes(d.width) + 16 * 1024;
            if (paramInit(param, h->fd, sb.mdatOffset, d.dataSize, d.width, d.height, supportsPartial, roundedBitsMask,
                          first, paramData, nonProgr))
                return -1;
            sb.bandParam = param;
            /* start the read of every band now: the planes and bands are decoded one after the other,
       * so the reads of the later ones overlap the decoding of the earlier ones */
            crx_willneed(h->fd, sb.mdatOffset, (int64_t)param->br.first);
        }
    }

    /* wavelet transforms */
    if (img.levels) {
        pc.wvlt.assign(img.levels, Wavelet());
        size_t wsz = 0;
        for (int level = 0; level < img.levels; ++level)
            wsz += 8 * (level < img.levels - 1 ? comp->bands[3 * (level + 1) + 2].width : tile->width);
        pc.wvltData.assign(wsz + 8, 0);
        int32_t *paramData = pc.wvltData.data();
        pc.wvlt[0].subband0Buf = pc.subBands[0].bandBuf;
        for (int level = 0; level < img.levels; ++level) {
            int band = 3 * level + 1;
            int transformWidth;
            Wavelet &w = pc.wvlt[level];
            if (level >= img.levels - 1) {
                w.height = tile->height;
                transformWidth = tile->width;
            } else {
                w.height = comp->bands[band + 3].height;
                transformWidth = comp->bands[band + 4].width;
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
    return 0;
}

void freePlane(PlaneJob *J)
{
    for (auto &sb : J->pc.subBands)
        if (sb.bandParam) br_free(&sb.bandParam->br);
}

/* entropy-decode (and dequantise) rows [0, n) of one subband into its prefetch buffer;
 * rows below skipRows are decoded without dequantisation (they are never used) */
int prefetchBand(PlaneJob *J, int b, int n, int skipRows)
{
    if (J->prune_hf && J->h->img.levels >= 3 && b >= 7) {
        Subband &sb = J->pc.subBands[b];
        sb.pre = 0;
        sb.pre_count = 0;
        sb.pre_used = 0;
        return 0;
    }
    Subband &sb = J->pc.subBands[b];
    const SubbandDesc &d = *sb.d;
    const QStep *qs = 0;
    if (!J->tile->qStep.empty()) {
        int lvl = b == 0 ? 0 : (b - 1) / 3;
        qs = J->tile->qStep.data() + lvl;
    }
    if (n > d.height) n = d.height;
    J->pre[b].resize((size_t)n * d.width + 8);
    sb.pre = J->pre[b].data();
    for (int l = 0; l < n; l++) {
        int32_t *dst = sb.pre + (size_t)l * d.width;
        if (l < skipRows) {
            if (!d.dataSize) continue;
            if (decodeLine(sb.bandParam, dst)) return -1;
        } else if (decodeLineIQ(&sb, qs, dst)) return -1;
    }
    sb.pre_count = n;
    sb.pre_used = skipRows < n ? skipRows : n;
    return 0;
}

static CRX_INLINE void writeLine(crxfast_handle *h, int plane, int planeRow, int imageCol, const int32_t *lineData,
                                 int lineLength, int x0, int y0, int x1, int y1, uint16_t *out, int out_stride)
{
    ImageDesc &img = h->img;
    static const int dyx[4][4][2] = {
        /* cfa 0: R G / G B */ {{0, 0}, {0, 1}, {1, 0}, {1, 1}},
        /* cfa 1: G R / B G */ {{0, 1}, {0, 0}, {1, 1}, {1, 0}},
        /* cfa 2: G B / R G */ {{1, 0}, {1, 1}, {0, 0}, {0, 1}},
        /* cfa 3: B G / G R */ {{1, 1}, {1, 0}, {0, 1}, {0, 0}},
    };
    int dy = dyx[img.cfaLayout & 3][plane][0], dx = dyx[img.cfaLayout & 3][plane][1];
    int sy = 2 * planeRow + dy;
    if (sy < y0 || sy >= y1) return;
    /* columns: sensor col = 2*(imageCol+i) + dx in [x0, x1) */
    int i0 = (x0 - dx + 1) / 2 - imageCol;
    if (i0 < 0) i0 = 0;
    int i1 = (x1 - dx + 1) / 2 - imageCol;
    if (i1 > lineLength) i1 = lineLength;
    if (i1 <= i0) return;
    uint16_t *row = out + (ptrdiff_t)(sy - y0) * out_stride;
    if (img.encType == 1) {
        int32_t maxVal = 1 << (img.nBits - 1);
        int32_t minVal = -maxVal;
        --maxVal;
        for (int i = i0; i < i1; i++)
            row[2 * (imageCol + i) + dx - x0] = (uint16_t)_constrain(lineData[i], minVal, maxVal);
    } else {
        int32_t median = 1 << (img.nBits - 1);
        int32_t maxVal = (1 << img.nBits) - 1;
        for (int i = i0; i < i1; i++) {
            int32_t v = median + lineData[i];
            row[2 * (imageCol + i) + dx - x0] = (uint16_t)_constrain(v, 0, maxVal);
        }
    }
}

/* inverse wavelet + output for plane rows [rs, re); if prefetch is false the band lines are decoded on demand */
int runPlane(PlaneJob *J, bool prefetch, int x0, int y0, int x1, int y1, uint16_t *out, int out_stride)
{
    crxfast_handle *h = J->h;
    ImageDesc &img = h->img;
    TileDesc *tile = J->tile;
    PlaneComp &pc = J->pc;
    const QStep *qStep = tile->qStep.empty() ? 0 : tile->qStep.data();
    int rs = J->rs, re = J->re;
    int imageRow = 0, imageCol = 0; /* single tile */

    if (img.levels) {
        if (rs > 0 && !prefetch) {
            for (int b = 0; b < img.subbandCount; b++) {
                if (J->prune_hf && img.levels >= 3 && b >= 7) continue;
                Subband &sb = pc.subBands[b];
                if (!sb.d->dataSize) continue;
                int lvl = b == 0 ? 0 : (b - 1) / 3;
                int n = rs >> (img.levels - lvl);
                for (int k = 0; k < n; k++)
                    if (decodeLine(sb.bandParam, sb.bandBuf)) return -1;
            }
        }
        if (idwtInitialize(&pc, img.levels, qStep)) return -1;
        for (int i = rs; i < re; ++i) {
            if (idwtDecode(&pc, img.levels - 1, qStep) || idwtTransform(&pc, img.levels - 1)) return -1;
            int32_t *lineData = idwtGetLine(&pc, img.levels - 1);
            writeLine(h, J->plane, imageRow + i, imageCol, lineData, tile->width, x0, y0, x1, y1, out, out_stride);
        }
    } else {
        Subband &sb = pc.subBands[0];
        if (!sb.d->dataSize) {
            memset(sb.bandBuf, 0, sb.d->width * sizeof(int32_t));
            return 0;
        }
        /* rows from re on are never written into the window: stop there (the bitstream is sequential, so the
     * rows above it still have to be decoded) */
        for (int i = 0; i < re; ++i) {
            if (decodeLine(sb.bandParam, sb.bandBuf)) return -1;
            writeLine(h, J->plane, imageRow + i, imageCol, sb.bandBuf, tile->width, x0, y0, x1, y1, out, out_stride);
        }
    }
    return 0;
}

} // namespace crx

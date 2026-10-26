/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast header.cpp - image description (header parsing).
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

/* ------------------------------------------------------------------ image description (header parsing) */

static void setupSubbandIdx(int version, SubbandDesc *band, int level, short colStartIdx, short bandWidthExCoef,
                            short rowStartIdx, short bandHeightExCoef)
{
    if (version == 0x200) {
        band->rowStartAddOn = rowStartIdx;
        band->rowEndAddOn = bandHeightExCoef;
        band->colStartAddOn = colStartIdx;
        band->colEndAddOn = bandWidthExCoef;
        band->levelShift = 3 - level;
    } else {
        band->rowStartAddOn = band->rowEndAddOn = band->colStartAddOn = band->colEndAddOn = 0;
        band->levelShift = 0;
    }
}

static int processSubbands(ImageDesc *img, TileDesc *tile, CompDesc *comp)
{
    SubbandDesc *band = comp->bands.data() + img->subbandCount - 1;
    uint32_t bandHeight = tile->height;
    uint32_t bandWidth = tile->width;
    int32_t bandWidthExCoef = 0;
    int32_t bandHeightExCoef = 0;
    if (img->levels) {
        const int32_t *rowExCoef = exCoefNumTbl + 0x30 * (img->levels - 1) + 6 * (tile->width & 7);
        const int32_t *colExCoef = exCoefNumTbl + 0x30 * (img->levels - 1) + 6 * (tile->height & 7);
        for (int level = 0; level < img->levels; ++level) {
            int32_t widthOddPixel = bandWidth & 1;
            int32_t heightOddPixel = bandHeight & 1;
            bandWidth = (widthOddPixel + bandWidth) >> 1;
            bandHeight = (heightOddPixel + bandHeight) >> 1;

            int32_t bandWidthExCoef0 = 0, bandWidthExCoef1 = 0, bandHeightExCoef0 = 0, bandHeightExCoef1 = 0;
            int32_t colStartIdx = 0, rowStartIdx = 0;
            if (tile->tileFlag & E_HAS_TILES_ON_THE_RIGHT) {
                bandWidthExCoef0 = rowExCoef[2 * level];
                bandWidthExCoef1 = rowExCoef[2 * level + 1];
            }
            if (tile->tileFlag & E_HAS_TILES_ON_THE_LEFT) {
                ++bandWidthExCoef0;
                colStartIdx = 1;
            }
            if (tile->tileFlag & E_HAS_TILES_ON_THE_BOTTOM) {
                bandHeightExCoef0 = colExCoef[2 * level];
                bandHeightExCoef1 = colExCoef[2 * level + 1];
            }
            if (tile->tileFlag & E_HAS_TILES_ON_THE_TOP) {
                ++bandHeightExCoef0;
                rowStartIdx = 1;
            }

            band[0].width = bandWidth + bandWidthExCoef0 - widthOddPixel;
            band[0].height = bandHeight + bandHeightExCoef0 - heightOddPixel;
            setupSubbandIdx(img->version, band, level + 1, colStartIdx, bandWidthExCoef0 - colStartIdx, rowStartIdx,
                            bandHeightExCoef0 - rowStartIdx);

            band[-1].width = bandWidth + bandWidthExCoef1;
            band[-1].height = bandHeight + bandHeightExCoef0 - heightOddPixel;
            setupSubbandIdx(img->version, band - 1, level + 1, 0, bandWidthExCoef1, rowStartIdx,
                            bandHeightExCoef0 - rowStartIdx);

            band[-2].width = bandWidth + bandWidthExCoef0 - widthOddPixel;
            band[-2].height = bandHeight + bandHeightExCoef1;
            setupSubbandIdx(img->version, band - 2, level + 1, colStartIdx, bandWidthExCoef0 - colStartIdx, 0,
                            bandHeightExCoef1);

            band -= 3;
        }
        bandWidthExCoef = bandHeightExCoef = 0;
        if (tile->tileFlag & E_HAS_TILES_ON_THE_RIGHT) bandWidthExCoef = rowExCoef[2 * img->levels - 1];
        if (tile->tileFlag & E_HAS_TILES_ON_THE_BOTTOM) bandHeightExCoef = colExCoef[2 * img->levels - 1];
    }
    band->width = bandWidthExCoef + bandWidth;
    band->height = bandHeightExCoef + bandHeight;
    if (img->levels) setupSubbandIdx(img->version, band, img->levels, 0, bandWidthExCoef, 0, bandHeightExCoef);
    return 0;
}

static int readSubbandHeaders(ImageDesc *img, CompDesc *comp, const uint8_t **subbandMdatPtr, int32_t *mdatSize)
{
    if (!img->subbandCount) return 0;
    int32_t subbandOffset = 0;
    SubbandDesc *band = comp->bands.data();
    for (int curSubband = 0; curSubband < img->subbandCount; curSubband++, band++) {
        if (*mdatSize < 4) return -1;
        int hdrSign = sgetn(2, *subbandMdatPtr);
        int hdrSize = sgetn(2, *subbandMdatPtr + 2);
        if (*mdatSize < hdrSize + 4) return -1;
        if ((hdrSign != 0xFF03 || hdrSize != 8) && (hdrSign != 0xFF13 || hdrSize != 16)) return -1;
        int32_t subbandSize = sgetn(4, *subbandMdatPtr + 4);
        if (curSubband != ((*subbandMdatPtr)[8] & 0xF0) >> 4) return -1;

        band->dataOffset = subbandOffset;
        if (hdrSign == 0xFF03) {
            uint32_t bitData = sgetn(4, *subbandMdatPtr + 8);
            band->dataSize = subbandSize - (bitData & 0x7FFFF);
            band->supportsPartial = (bitData & 0x8000000) != 0;
            band->qParam = (bitData >> 19) & 0xFF;
            band->qStepBase = 0;
            band->qStepMult = 0;
        } else {
            if (sgetn(2, *subbandMdatPtr + 8) & 0xFFF) return -1;
            if (sgetn(2, *subbandMdatPtr + 18)) return -1;
            band->supportsPartial = false;
            band->qParam = 0;
            band->dataSize = subbandSize - sgetn(2, *subbandMdatPtr + 16);
            band->qStepBase = sgetn(4, *subbandMdatPtr + 12);
            band->qStepMult = sgetn(2, *subbandMdatPtr + 10);
        }
        subbandOffset += subbandSize;
        *subbandMdatPtr += hdrSize + 4;
        *mdatSize -= hdrSize + 4;
    }
    return 0;
}

int readImageHeaders(ImageDesc *img, const uint8_t *mdatPtr, int32_t mdatHdrSize, int tileWidth, int tileHeight,
                     crx_fd fd)
{
    int nTiles = img->tileRows * img->tileCols;
    if (!nTiles) return -1;
    img->tiles.assign(nTiles, TileDesc());

    for (int curTile = 0; curTile < nTiles; curTile++) {
        TileDesc *tile = &img->tiles[curTile];
        tile->tileFlag = 0;
        tile->tileNumber = curTile;
        tile->tileSize = 0;
        tile->comps.assign(img->nPlanes, CompDesc());
        if ((curTile + 1) % img->tileCols) {
            tile->width = tileWidth;
            if (img->tileCols > 1) {
                tile->tileFlag = E_HAS_TILES_ON_THE_RIGHT;
                if (curTile % img->tileCols) tile->tileFlag |= E_HAS_TILES_ON_THE_LEFT;
            }
        } else {
            tile->width = img->planeWidth - tileWidth * (img->tileCols - 1);
            if (img->tileCols > 1) tile->tileFlag = E_HAS_TILES_ON_THE_LEFT;
        }
        if (curTile < nTiles - img->tileCols) {
            tile->height = tileHeight;
            if (img->tileRows > 1) {
                tile->tileFlag |= E_HAS_TILES_ON_THE_BOTTOM;
                if (curTile >= img->tileCols) tile->tileFlag |= E_HAS_TILES_ON_THE_TOP;
            }
        } else {
            tile->height = img->planeHeight - tileHeight * (img->tileRows - 1);
            if (img->tileRows > 1) tile->tileFlag |= E_HAS_TILES_ON_THE_TOP;
        }
        for (int c = 0; c < img->nPlanes; c++) {
            CompDesc *comp = &tile->comps[c];
            comp->compNumber = c;
            comp->supportsPartial = true;
            comp->tileFlag = tile->tileFlag;
            comp->bands.assign(img->subbandCount, SubbandDesc());
            for (int b = 0; b < img->subbandCount; b++) {
                comp->bands[b].supportsPartial = false;
                comp->bands[b].qParam = 4;
                comp->bands[b].dataSize = 0;
            }
        }
    }

    uint32_t tileOffset = 0;
    int32_t dataSize = mdatHdrSize;
    const uint8_t *dataPtr = mdatPtr;

    for (int curTile = 0; curTile < nTiles; ++curTile) {
        TileDesc *tile = &img->tiles[curTile];
        if (dataSize < 4) return -1;
        int hdrSign = sgetn(2, dataPtr);
        int hdrSize = sgetn(2, dataPtr + 2);
        if ((hdrSign != 0xFF01 || hdrSize != 8) && (hdrSign != 0xFF11 || (hdrSize != 8 && hdrSize != 16))) return -1;
        if (dataSize < hdrSize + 4) return -1;
        int tailSign = sgetn(2, dataPtr + 10);
        if ((hdrSize == 8 && tailSign) || (hdrSize == 16 && tailSign != 0x4000)) return -1;
        if (sgetn(2, dataPtr + 8) != (unsigned)curTile) return -1;
        dataSize -= hdrSize + 4;

        tile->tileSize = sgetn(4, dataPtr + 4);
        tile->dataOffset = tileOffset;
        if (hdrSize == 16) {
            if (sgetn(2, dataPtr + 18) != 0) return -1;
            tile->hasQPData = true;
            tile->mdatQPDataSize = sgetn(4, dataPtr + 12);
            tile->mdatExtraSize = sgetn(2, dataPtr + 16);
        } else {
            tile->hasQPData = false;
            tile->mdatQPDataSize = 0;
            tile->mdatExtraSize = 0;
        }
        dataPtr += hdrSize + 4;
        tileOffset += tile->tileSize;

        uint32_t compOffset = 0;
        for (int compNum = 0; compNum < img->nPlanes; ++compNum) {
            CompDesc *comp = &tile->comps[compNum];
            if (dataSize < 0xC) return -1;
            hdrSign = sgetn(2, dataPtr);
            hdrSize = sgetn(2, dataPtr + 2);
            if ((hdrSign != 0xFF02 && hdrSign != 0xFF12) || hdrSize != 8) return -1;
            if (compNum != dataPtr[8] >> 4) return -1;
            if (sgetn(3, dataPtr + 9) != 0) return -1;

            comp->compSize = sgetn(4, dataPtr + 4);
            int32_t compHdrRoundedBits = (dataPtr[8] >> 1) & 3;
            comp->supportsPartial = (dataPtr[8] & 8) != 0;
            comp->dataOffset = compOffset;
            comp->tileFlag = tile->tileFlag;
            compOffset += comp->compSize;
            dataSize -= 0xC;
            dataPtr += 0xC;
            comp->roundedBitsMask = 0;
            if (compHdrRoundedBits) {
                if (img->levels || !comp->supportsPartial) return -1;
                comp->roundedBitsMask = 1 << (compHdrRoundedBits - 1);
            }
            if (readSubbandHeaders(img, comp, &dataPtr, &dataSize) || processSubbands(img, tile, comp)) return -1;
        }
    }

    if (img->version != 0x200) return 0;

    /* QP tables */
    for (int curTile = 0; curTile < nTiles; ++curTile) {
        TileDesc *tile = &img->tiles[curTile];
        if (!tile->hasQPData) continue;
        std::vector<uint8_t> qpbuf(tile->mdatQPDataSize + PAD_BYTES, 0);
        int64_t got = crx_pread(fd, qpbuf.data(), tile->mdatQPDataSize, img->mdatOffset + tile->dataOffset);
        if (got != (int64_t)tile->mdatQPDataSize) return -1;
        const uint8_t *buf = qpbuf.data();
        uint64_t bp = 0;
        size_t lim = tile->mdatQPDataSize + SLOW_LIMIT_BYTES; /* an 8-byte peek at lim - 1 stays inside the zeroed pad */

        unsigned qpWidth = (tile->width >> 3) + ((tile->width & 7) != 0);
        unsigned qpHeight = (tile->height >> 1) + (tile->height & 1);
        unsigned long totalQP = qpHeight * qpWidth;
        std::vector<int32_t> qpTable(totalQP + 2 * (qpWidth + 2));
        int32_t *qpCurElem = qpTable.data();
        int32_t *qpLineBuf = qpTable.data() + totalQP;
        int32_t kParam = 0;
        int err = 0;
        for (unsigned qpRow = 0; qpRow < qpHeight; ++qpRow) {
            int32_t *qpLine0 = qpRow & 1 ? qpLineBuf + qpWidth + 2 : qpLineBuf;
            int32_t *qpLine1 = qpRow & 1 ? qpLineBuf : qpLineBuf + qpWidth + 2;
            if (qpRow) golombNormal(buf, bp, lim, qpWidth, qpLine0, qpLine1, &kParam, &err);
            else golombTop(buf, bp, lim, qpWidth, qpLine1, &kParam, &err);
            for (unsigned qpCol = 0; qpCol < qpWidth; ++qpCol) *qpCurElem++ = qpLine1[qpCol + 1] + 4;
        }
        if (err) return -1;
        if (makeQStep(img->levels, tile, qpTable.data())) return -1;
    }
    return 0;
}

} // namespace crx

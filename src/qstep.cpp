/* SPDX-License-Identifier: LGPL-2.1-only */
/* crxfast qstep.cpp - QP data and quantisation steps.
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

/* ------------------------------------------------------------------ QP data (LibRaw crxDecodeGolomb*, crxMakeQStep) */
static CRX_INLINE int32_t crxPrediction(int32_t left, int32_t top, int32_t deltaH, int32_t deltaV)
{
    /* selects among {left + deltaH, left + deltaH, left, top} without the stack array (whose store and
   * reload sat on the loop-carried chain through lineBuf1[0]) */
    int32_t t = ((left < top) ^ (deltaH < 0)) ? top : left;
    return ((deltaV < 0) ^ (deltaH < 0)) ? t : left + deltaH;
}

static uint32_t readQP(const uint8_t *buf, uint64_t &bp, size_t lim, int32_t kParam, int *err)
{
    uint32_t z = 0;
    for (;;) {
        if ((bp >> 3) >= lim) {
            *err = 1;
            return 0;
        }
        uint64_t w = br_peek(buf, bp);
        if (w) {
            int c = clz64(w);
            /* the peek holds at least 57 valid bits: when the unary part and the suffix both fit, take the
       * suffix from the same word instead of peeking again */
            if (z == 0 && c < 23 && c + 1 + kParam <= 57) {
                bp += (uint64_t)(c + 1 + kParam);
                if (!kParam) return (uint32_t)c;
                return (uint32_t)((w << (c + 1)) >> (64 - kParam)) | ((uint32_t)c << kParam);
            }
            z += c;
            bp += c + 1;
            break;
        }
        int valid = 64 - (int)(bp & 7);
        z += valid;
        bp += valid;
    }
    if (z >= 23) return rd_bits(buf, bp, 8);
    if (kParam) return rd_bits(buf, bp, kParam) | (z << kParam);
    return z;
}

void golombTop(const uint8_t *buf, uint64_t &bp, size_t lim, int32_t width, int32_t *lineBuf, int32_t *kParam, int *err)
{
    lineBuf[0] = 0;
    while (width-- > 0) {
        lineBuf[1] = lineBuf[0];
        uint32_t qp = readQP(buf, bp, lim, *kParam, err);
        lineBuf[1] = wadd32(lineBuf[1], -(int32_t)(qp & 1) ^ (int32_t)(qp >> 1));
        *kParam = predictK(*kParam, qp, 7);
        ++lineBuf;
    }
    lineBuf[1] = lineBuf[0] + 1;
}

void golombNormal(const uint8_t *buf, uint64_t &bp, size_t lim, int32_t width, int32_t *lineBuf0, int32_t *lineBuf1,
                  int32_t *kParam, int *err)
{
    lineBuf1[0] = lineBuf0[1];
    int32_t deltaH = lineBuf0[1] - lineBuf0[0];
    while (width-- > 0) {
        lineBuf1[1] = crxPrediction(lineBuf1[0], lineBuf0[1], deltaH, lineBuf0[0] - lineBuf1[0]);
        uint32_t qp = readQP(buf, bp, lim, *kParam, err);
        lineBuf1[1] = wadd32(lineBuf1[1], -(int32_t)(qp & 1) ^ (int32_t)(qp >> 1));
        if (width) {
            deltaH = lineBuf0[2] - lineBuf0[1];
            *kParam = predictK(*kParam, (qp + 2 * _abs(deltaH)) >> 1, 7);
            ++lineBuf0;
        } else *kParam = predictK(*kParam, qp, 7);
        ++lineBuf1;
    }
    lineBuf1[1] = lineBuf1[0] + 1;
}

#define MAXV(a, b) ((a) > (b) ? (a) : (b))

/* quantiser step for a quantisation value (LibRaw crxMakeQStep) */
static CRX_INLINE uint32_t qStepOf(int32_t quantVal)
{
    if (quantVal / 6 >= 6) return (uint32_t)q_step_tbl[quantVal % 6] << ((quantVal / 6 - 6) & 0x1f);
    return q_step_tbl[MAXV(0, quantVal % 6)] >> (6 - quantVal / 6);
}

/* qStepOf over a small range of values as a table: the two divisions per entry dominate the
 * table build otherwise (about a third of crxfast_open on a level-3 file) */
struct QStepLut {
    static const int32_t LO = -64, HI = 1024;
    uint32_t v[HI - LO];
    QStepLut()
    {
        for (int32_t q = LO; q < HI; ++q) v[q - LO] = qStepOf(q);
    }
    CRX_INLINE uint32_t operator()(int32_t q) const
    { return (uint32_t)(q - LO) < (uint32_t)(HI - LO) ? v[q - LO] : qStepOf(q); }
};

int makeQStep(int levels, TileDesc *tile, const int32_t *qpTable)
{
    if (levels > 3 || levels < 1) return -1;
    const QStepLut lut;
    int qpWidth = (tile->width >> 3) + ((tile->width & 7) != 0);
    int qpHeight = (tile->height >> 1) + (tile->height & 1);
    int qpHeight4 = (tile->height >> 2) + ((tile->height & 3) != 0);
    int qpHeight8 = (tile->height >> 3) + ((tile->height & 7) != 0);
    uint32_t totalHeight = qpHeight;
    if (levels > 1) totalHeight += qpHeight4;
    if (levels > 2) totalHeight += qpHeight8;

    tile->qStepData.assign((size_t)totalHeight * qpWidth, 0);
    tile->qStep.assign(levels, QStep());
    uint32_t *qStepTbl = tile->qStepData.data();
    QStep *qStep = tile->qStep.data();
    switch (levels) {
    case 3:
        qStep->qStepTbl = qStepTbl;
        qStep->width = qpWidth;
        qStep->height = qpHeight8;
        for (int qpRow = 0; qpRow < qpHeight8; ++qpRow) {
            int row0Idx = qpWidth * _min(4 * qpRow, qpHeight - 1);
            int row1Idx = qpWidth * _min(4 * qpRow + 1, qpHeight - 1);
            int row2Idx = qpWidth * _min(4 * qpRow + 2, qpHeight - 1);
            int row3Idx = qpWidth * _min(4 * qpRow + 3, qpHeight - 1);
            for (int qpCol = 0; qpCol < qpWidth; ++qpCol, ++qStepTbl) {
                int32_t quantVal = qpTable[row0Idx++] + qpTable[row1Idx++] + qpTable[row2Idx++] + qpTable[row3Idx++];
                quantVal = ((quantVal < 0) * 3 + quantVal) >> 2;
                *qStepTbl = lut(quantVal);
            }
        }
        ++qStep;
        /* fall through */
    case 2:
        qStep->qStepTbl = qStepTbl;
        qStep->width = qpWidth;
        qStep->height = qpHeight4;
        for (int qpRow = 0; qpRow < qpHeight4; ++qpRow) {
            int row0Idx = qpWidth * _min(2 * qpRow, qpHeight - 1);
            int row1Idx = qpWidth * _min(2 * qpRow + 1, qpHeight - 1);
            for (int qpCol = 0; qpCol < qpWidth; ++qpCol, ++qStepTbl) {
                int32_t quantVal = (qpTable[row0Idx++] + qpTable[row1Idx++]) / 2;
                *qStepTbl = lut(quantVal);
            }
        }
        ++qStep;
        /* fall through */
    case 1:
        qStep->qStepTbl = qStepTbl;
        qStep->width = qpWidth;
        qStep->height = qpHeight;
        for (int qpRow = 0; qpRow < qpHeight; ++qpRow)
            for (int qpCol = 0; qpCol < qpWidth; ++qpCol, ++qStepTbl, ++qpTable) *qStepTbl = lut(*qpTable);
        break;
    }
    return 0;
}

} // namespace crx

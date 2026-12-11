/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * Pure-C17 DXVA -> Annex-B Bitstream Header Synthesizer for SM8750 Iris VPU35.
 *
 * Windows DXVA2 / D3D11VA (Edge, Media Foundation, Chromium) submits raw H.264
 * and HEVC slice NALUs without SPS/PPS/VPS headers in the bitstream buffer,
 * supplying the sequence/picture parameters via DXVA_PicParams_{H264,HEVC} and
 * DXVA_Qmatrix_{H264,HEVC} inside VED_CMD_PROCESS_FRAME (0x1003).
 *
 * Qualcomm vpu35_4v.mbn (HFI Gen2) requires a self-contained Annex-B bitstream
 * containing SPS+PPS (H.264) or VPS+SPS+PPS (HEVC) with inline RPS when
 * short_term_ref_pic_sets are referenced from the SPS.
 *
 * Compiled identically into qcdxkm8750.sys and tools/qcdx_iris_vpu_test.c.
 */
#ifndef QCDX_IRIS_BS_SYNTH_H
#define QCDX_IRIS_BS_SYNTH_H

#include <stdint.h>
#include <stddef.h>

/* =========================================================================
 * Packed DXVA2 Picture Parameter / Quantization Matrix Views
 * (Exact byte-for-byte match to Windows SDK <dxva.h> #pragma pack(push, 1))
 * ========================================================================= */

#pragma pack(push, 1)
typedef struct qcdx_dxva_picparams_h264 {
    uint16_t wFrameWidthInMbsMinus1;             /* +0x00 */
    uint16_t wFrameHeightInMbsMinus1;            /* +0x02 */
    uint8_t  CurrPic;                            /* +0x04 */
    uint8_t  num_ref_frames;                     /* +0x05 */
    uint16_t wBitFields;                         /* +0x06 */
    uint8_t  bit_depth_luma_minus8;              /* +0x08 */
    uint8_t  bit_depth_chroma_minus8;            /* +0x09 */
    uint16_t Reserved16Bits;                     /* +0x0A */
    uint32_t StatusReportFeedbackNumber;         /* +0x0C */
    uint8_t  RefFrameList[16];                   /* +0x10 */
    int32_t  CurrFieldOrderCnt[2];               /* +0x20 */
    int32_t  FieldOrderCntList[16][2];           /* +0x28 */
    int8_t   pic_init_qs_minus26;                /* +0xA8 */
    int8_t   chroma_qp_index_offset;             /* +0xA9 */
    int8_t   second_chroma_qp_index_offset;      /* +0xAA */
    uint8_t  ContinuationFlag;                   /* +0xAB */
    int8_t   pic_init_qp_minus26;                /* +0xAC */
    uint8_t  num_ref_idx_l0_active_minus1;       /* +0xAD */
    uint8_t  num_ref_idx_l1_active_minus1;       /* +0xAE */
    uint8_t  Reserved8BitsA;                     /* +0xAF */
    uint16_t FrameNumList[16];                   /* +0xB0 */
    uint32_t UsedForReferenceFlags;              /* +0xD0 */
    uint16_t NonExistingFrameFlags;              /* +0xD4 */
    uint16_t frame_num;                          /* +0xD6 */
    uint8_t  log2_max_frame_num_minus4;          /* +0xD8 */
    uint8_t  pic_order_cnt_type;                 /* +0xD9 */
    uint8_t  log2_max_pic_order_cnt_lsb_minus4;  /* +0xDA */
    uint8_t  delta_pic_order_always_zero_flag;   /* +0xDB */
    uint8_t  direct_8x8_inference_flag;          /* +0xDC */
    uint8_t  entropy_coding_mode_flag;           /* +0xDD */
    uint8_t  pic_order_present_flag;             /* +0xDE */
    uint8_t  num_slice_groups_minus1;            /* +0xDF */
    uint8_t  slice_group_map_type;               /* +0xE0 */
    uint8_t  deblocking_filter_control_present_flag; /* +0xE1 */
    uint8_t  redundant_pic_cnt_present_flag;     /* +0xE2 */
    uint8_t  Reserved8BitsB;                     /* +0xE3 */
    uint16_t slice_group_change_rate_minus1;     /* +0xE4 */
} qcdx_dxva_picparams_h264_t;

typedef struct qcdx_dxva_qmatrix_h264 {
    uint8_t bScalingLists4x4[6][16];             /* +0x00 (96 B) */
    uint8_t bScalingLists8x8[2][64];             /* +0x60 (128 B) */
} qcdx_dxva_qmatrix_h264_t;

typedef struct qcdx_dxva_picparams_hevc {
    uint16_t PicWidthInMinCbsY;                  /* +0x00 */
    uint16_t PicHeightInMinCbsY;                 /* +0x02 */
    uint16_t wFormatAndSequenceInfoFlags;        /* +0x04 */
    uint8_t  CurrPic;                            /* +0x06 */
    uint8_t  sps_max_dec_pic_buffering_minus1;   /* +0x07 */
    uint8_t  log2_min_luma_coding_block_size_minus3;   /* +0x08 */
    uint8_t  log2_diff_max_min_luma_coding_block_size; /* +0x09 */
    uint8_t  log2_min_transform_block_size_minus2;     /* +0x0A */
    uint8_t  log2_diff_max_min_transform_block_size;   /* +0x0B */
    uint8_t  max_transform_hierarchy_depth_inter;/* +0x0C */
    uint8_t  max_transform_hierarchy_depth_intra;/* +0x0D */
    uint8_t  num_short_term_ref_pic_sets;        /* +0x0E */
    uint8_t  num_long_term_ref_pics_sps;         /* +0x0F */
    uint8_t  num_ref_idx_l0_default_active_minus1;/* +0x10 */
    uint8_t  num_ref_idx_l1_default_active_minus1;/* +0x11 */
    int8_t   init_qp_minus26;                    /* +0x12 */
    uint8_t  ucNumDeltaPocsOfRefRpsIdx;          /* +0x13 */
    uint16_t wNumBitsForShortTermRPSInSlice;     /* +0x14 */
    uint16_t ReservedBits2;                      /* +0x16 */
    uint32_t dwCodingParamToolFlags;             /* +0x18 */
    uint32_t dwCodingSettingPicturePropertyFlags;/* +0x1C */
    int8_t   pps_cb_qp_offset;                   /* +0x20 */
    int8_t   pps_cr_qp_offset;                   /* +0x21 */
    uint8_t  num_tile_columns_minus1;            /* +0x22 */
    uint8_t  num_tile_rows_minus1;               /* +0x23 */
    uint16_t column_width_minus1[19];            /* +0x24 */
    uint16_t row_height_minus1[21];              /* +0x4A */
    uint8_t  diff_cu_qp_delta_depth;             /* +0x74 */
    int8_t   pps_beta_offset_div2;               /* +0x75 */
    int8_t   pps_tc_offset_div2;                 /* +0x76 */
    uint8_t  log2_parallel_merge_level_minus2;   /* +0x77 */
    int32_t  CurrPicOrderCntVal;                 /* +0x78 */
    uint8_t  RefPicList[15];                     /* +0x7C */
    uint8_t  ReservedBits5;                      /* +0x8B */
    int32_t  PicOrderCntValList[15];             /* +0x8C */
    uint8_t  RefPicSetStCurrBefore[8];           /* +0xC8 */
    uint8_t  RefPicSetStCurrAfter[8];            /* +0xD0 */
    uint8_t  RefPicSetLtCurr[8];                 /* +0xD8 */
    uint16_t ReservedBits6;                      /* +0xE0 */
    uint16_t ReservedBits7;                      /* +0xE2 */
    uint32_t StatusReportFeedbackNumber;         /* +0xE4 */
} qcdx_dxva_picparams_hevc_t;

typedef struct qcdx_dxva_qmatrix_hevc {
    uint8_t ucScalingLists0[6][16];              /* +0x000 (96 B) */
    uint8_t ucScalingLists1[6][64];              /* +0x060 (384 B) */
    uint8_t ucScalingLists2[6][64];              /* +0x1E0 (384 B) */
    uint8_t ucScalingLists3[2][64];              /* +0x360 (128 B) */
    uint8_t ucScalingListDCCoefSizeID2[6];       /* +0x3E0 (6 B) */
    uint8_t ucScalingListDCCoefSizeID3[2];       /* +0x3E6 (2 B) */
} qcdx_dxva_qmatrix_hevc_t;
#pragma pack(pop)

/* =========================================================================
 * Bitstream Reader (RBSP with 00 00 03 emulation prevention removal)
 * ========================================================================= */

typedef struct qcdx_bs_reader {
    const uint8_t *data;
    uint32_t       size;
    uint32_t       bytePos;
    uint32_t       bitsRead;
    uint8_t        curByte;
    uint8_t        bitsLeft;
    uint8_t        zeroCount;
    uint8_t        error;
} qcdx_bs_reader_t;

static __inline void QcdxBsReaderInit(qcdx_bs_reader_t *r, const uint8_t *data, uint32_t size) {
    r->data = data;
    r->size = size;
    r->bytePos = 0u;
    r->bitsRead = 0u;
    r->curByte = 0u;
    r->bitsLeft = 0u;
    r->zeroCount = 0u;
    r->error = 0u;
}

static __inline uint8_t QcdxBsReaderNextByte(qcdx_bs_reader_t *r) {
    while (r->bytePos < r->size) {
        uint8_t b = r->data[r->bytePos++];
        if (r->zeroCount >= 2u && b == 0x03u) {
            r->zeroCount = 0u;
            continue;
        }
        r->zeroCount = (b == 0x00u) ? (uint8_t)(r->zeroCount + 1u) : 0u;
        return b;
    }
    r->error = 1u;
    return 0u;
}

static __inline uint32_t QcdxBsReadBits(qcdx_bs_reader_t *r, uint32_t n) {
    uint32_t val = 0u;
    for (uint32_t i = 0u; i < n; i++) {
        if (r->bitsLeft == 0u) {
            r->curByte = QcdxBsReaderNextByte(r);
            if (r->error) return 0u;
            r->bitsLeft = 8u;
        }
        r->bitsLeft--;
        val = (val << 1) | ((uint32_t)(r->curByte >> r->bitsLeft) & 1u);
        r->bitsRead++;
    }
    return val;
}

static __inline uint32_t QcdxBsReadUe(qcdx_bs_reader_t *r) {
    uint32_t zeros = 0u;
    while (!r->error && QcdxBsReadBits(r, 1u) == 0u) {
        zeros++;
        if (zeros > 31u) {
            r->error = 1u;
            return 0u;
        }
    }
    if (r->error || zeros == 0u) return 0u;
    uint32_t suf = QcdxBsReadBits(r, zeros);
    if (r->error) return 0u;
    return ((1u << zeros) - 1u) + suf;
}

static __inline int32_t QcdxBsReadSe(qcdx_bs_reader_t *r) {
    uint32_t code = QcdxBsReadUe(r);
    if (code == 0u) return 0;
    return (code & 1u) ? (int32_t)((code + 1u) >> 1) : -(int32_t)(code >> 1);
}

/* =========================================================================
 * Bitstream Writer (RBSP + Annex-B NAL wrapper with 00 00 03 EPB)
 * ========================================================================= */

typedef struct qcdx_bs_writer {
    uint8_t *buf;
    uint32_t cap;
    uint32_t bytePos;
    uint8_t  curByte;
    uint8_t  bitCount;
    uint8_t  overflow;
    uint8_t  reserved[5];
} qcdx_bs_writer_t;

static __inline void QcdxBsWriterInit(qcdx_bs_writer_t *w, uint8_t *buf, uint32_t cap) {
    w->buf = buf;
    w->cap = cap;
    w->bytePos = 0u;
    w->curByte = 0u;
    w->bitCount = 0u;
    w->overflow = 0u;
}

static __inline void QcdxBsWriteBit(qcdx_bs_writer_t *w, uint32_t bit) {
    if (w->overflow) return;
    w->curByte = (uint8_t)((w->curByte << 1) | (bit & 1u));
    w->bitCount++;
    if (w->bitCount == 8u) {
        if (w->bytePos >= w->cap) {
            w->overflow = 1u;
            return;
        }
        w->buf[w->bytePos++] = w->curByte;
        w->curByte = 0u;
        w->bitCount = 0u;
    }
}

static __inline void QcdxBsWriteBits(qcdx_bs_writer_t *w, uint32_t val, uint32_t n) {
    for (uint32_t i = 0u; i < n; i++) {
        QcdxBsWriteBit(w, (val >> (n - 1u - i)) & 1u);
    }
}

static __inline void QcdxBsWriteUe(qcdx_bs_writer_t *w, uint32_t val) {
    uint32_t v = val + 1u;
    uint32_t bits = 0u;
    uint32_t tmp = v;
    while (tmp > 1u) {
        tmp >>= 1;
        bits++;
    }
    for (uint32_t i = 0u; i < bits; i++) QcdxBsWriteBit(w, 0u);
    QcdxBsWriteBits(w, v, bits + 1u);
}

static __inline void QcdxBsWriteSe(qcdx_bs_writer_t *w, int32_t val) {
    uint32_t code = (val <= 0) ? (uint32_t)(-val) * 2u : (uint32_t)val * 2u - 1u;
    QcdxBsWriteUe(w, code);
}

static __inline void QcdxBsWriteRbspTrailing(qcdx_bs_writer_t *w) {
    QcdxBsWriteBit(w, 1u);
    while (w->bitCount != 0u && !w->overflow) {
        QcdxBsWriteBit(w, 0u);
    }
}

static __inline uint32_t QcdxBsWriterFinishBytes(qcdx_bs_writer_t *w) {
    if (w->overflow) return 0u;
    if (w->bitCount != 0u) {
        if (w->bytePos >= w->cap) {
            w->overflow = 1u;
            return 0u;
        }
        w->buf[w->bytePos++] = (uint8_t)(w->curByte << (8u - w->bitCount));
        w->curByte = 0u;
        w->bitCount = 0u;
    }
    return w->bytePos;
}

/* Emit Annex-B 4-byte start code (00 00 00 01) + NAL header + RBSP with 00 00 03 EPB */
static __inline uint32_t QcdxBsWrapAnnexBNal(uint8_t *dst, uint32_t dstCap,
                                             const uint8_t *nalHdr, uint32_t nalHdrLen,
                                             const uint8_t *rbsp, uint32_t rbspLen) {
    if (!dst || !nalHdr || !rbsp || dstCap < 4u + nalHdrLen) return 0u;
    uint32_t pos = 0u;
    dst[pos++] = 0x00u;
    dst[pos++] = 0x00u;
    dst[pos++] = 0x00u;
    dst[pos++] = 0x01u;
    for (uint32_t i = 0u; i < nalHdrLen; i++) {
        dst[pos++] = nalHdr[i];
    }
    uint32_t zeros = 0u;
    for (uint32_t i = 0u; i < rbspLen; i++) {
        uint8_t b = rbsp[i];
        if (zeros >= 2u && b <= 0x03u) {
            if (pos >= dstCap) return 0u;
            dst[pos++] = 0x03u;
            zeros = 0u;
        }
        if (pos >= dstCap) return 0u;
        dst[pos++] = b;
        zeros = (b == 0x00u) ? (zeros + 1u) : 0u;
    }
    return pos;
}

static __inline uint32_t QcdxBsCeilLog2(uint32_t v) {
    if (v <= 1u) return 0u;
    uint32_t n = 0u;
    uint32_t x = v - 1u;
    while (x > 0u) {
        x >>= 1;
        n++;
    }
    return n;
}

/* Iterate Annex-B NALUs (returns 1 if a NAL unit was found, advancing *cursor) */
static __inline int QcdxBsNextAnnexBNal(const uint8_t *bs, uint32_t bsLen,
                                        uint32_t *cursor,
                                        uint32_t *outNalStart, uint32_t *outNalEnd) {
    uint32_t i = *cursor;
    while (i + 3u <= bsLen) {
        if (bs[i] == 0x00u && bs[i + 1u] == 0x00u && bs[i + 2u] == 0x01u) {
            uint32_t start = i + 3u;
            uint32_t j = start;
            while (j + 3u <= bsLen) {
                if (bs[j] == 0x00u && bs[j + 1u] == 0x00u &&
                    (bs[j + 2u] == 0x01u || (j + 3u < bsLen && bs[j + 2u] == 0x00u && bs[j + 3u] == 0x01u))) {
                    break;
                }
                j++;
            }
            if (j + 3u > bsLen) j = bsLen;
            *outNalStart = start;
            *outNalEnd = j;
            *cursor = j;
            return 1;
        }
        i++;
    }
    *cursor = bsLen;
    return 0;
}

/* =========================================================================
 * H.264 Annex-B Scanner & SPS/PPS Synthesizer
 * ========================================================================= */

static __inline void QcdxIrisH264ScanHeadersPure(const uint8_t *bs, uint32_t bsLen,
                                                 int *outHasSps, int *outHasPps) {
    int hasSps = 0, hasPps = 0;
    uint32_t cur = 0u, ns = 0u, ne = 0u;
    while (QcdxBsNextAnnexBNal(bs, bsLen, &cur, &ns, &ne)) {
        if (ns < ne) {
            uint8_t nalType = (uint8_t)(bs[ns] & 0x1Fu);
            if (nalType == 7u) hasSps = 1;
            else if (nalType == 8u) hasPps = 1;
        }
    }
    if (outHasSps) *outHasSps = hasSps;
    if (outHasPps) *outHasPps = hasPps;
}

static __inline int QcdxIrisH264ParseSlicePpsIdPure(const uint8_t *bs, uint32_t bsLen,
                                                    uint32_t *outPpsId) {
    uint32_t cur = 0u, ns = 0u, ne = 0u;
    while (QcdxBsNextAnnexBNal(bs, bsLen, &cur, &ns, &ne)) {
        if (ns + 1u < ne) {
            uint8_t nalType = (uint8_t)(bs[ns] & 0x1Fu);
            if (nalType == 1u || nalType == 5u) {
                qcdx_bs_reader_t r;
                QcdxBsReaderInit(&r, bs + ns + 1u, ne - (ns + 1u));
                (void)QcdxBsReadUe(&r); /* first_mb_in_slice */
                (void)QcdxBsReadUe(&r); /* slice_type */
                uint32_t ppsId = QcdxBsReadUe(&r);
                if (!r.error && ppsId < 256u) {
                    if (outPpsId) *outPpsId = ppsId;
                    return 1;
                }
            }
        }
    }
    if (outPpsId) *outPpsId = 0u;
    return 0;
}

static __inline void QcdxIrisH264WriteScalingList(qcdx_bs_writer_t *w,
                                                  const uint8_t *list, uint32_t len) {
    static const uint8_t kZigZag4[16] = {
         0,  1,  4,  8,  5,  2,  3,  6,  9, 12, 13, 10,  7, 11, 14, 15
    };
    static const uint8_t kZigZag8[64] = {
         0,  1,  8, 16,  9,  2,  3, 10, 17, 24, 32, 25, 18, 11,  4,  5,
        12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13,  6,  7, 14, 21, 28,
        35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
        58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63
    };
    const uint8_t *scan = (len == 16u) ? kZigZag4 : kZigZag8;
    int32_t lastScale = 8;
    for (uint32_t i = 0u; i < len; i++) {
        int32_t nextScale = (int32_t)list[scan[i]];
        int32_t delta = nextScale - lastScale;
        if (delta > 127) delta -= 256;
        else if (delta < -128) delta += 256;
        QcdxBsWriteSe(w, delta);
        lastScale = nextScale;
    }
}

static __inline uint32_t QcdxIrisH264SynthHeadersPure(const uint8_t *picParamsBytes,
                                                      uint32_t picParamsLen,
                                                      const uint8_t *qmatrixBytes,
                                                      uint32_t qmatrixLen,
                                                      uint32_t ppsId,
                                                      uint8_t *outBuf, uint32_t outCap) {
    if (!picParamsBytes || picParamsLen < sizeof(qcdx_dxva_picparams_h264_t) || !outBuf || outCap < 64u) {
        return 0u;
    }
    const qcdx_dxva_picparams_h264_t *pp = (const qcdx_dxva_picparams_h264_t *)picParamsBytes;
    const qcdx_dxva_qmatrix_h264_t *qm = (qmatrixBytes && qmatrixLen >= sizeof(qcdx_dxva_qmatrix_h264_t))
                                         ? (const qcdx_dxva_qmatrix_h264_t *)qmatrixBytes : NULL;

    uint16_t bf = pp->wBitFields;
    uint32_t chromaFmt       = (bf >> 4) & 3u;
    uint32_t qpprimeBypass   = (bf >> 2) & 1u;
    uint32_t constrainedIntra= (bf >> 7) & 1u;
    uint32_t weightedPred    = (bf >> 8) & 1u;
    uint32_t weightedBipred  = (bf >> 9) & 3u;
    uint32_t frameMbsOnly    = (bf >> 12) & 1u;
    uint32_t transform8x8    = (bf >> 13) & 1u;

    /* --- Synthesize H.264 SPS (NAL 7, 0x67) --- */
    uint8_t rbsp[512];
    qcdx_bs_writer_t w;
    QcdxBsWriterInit(&w, rbsp, sizeof(rbsp));

    QcdxBsWriteBits(&w, 100u, 8u); /* profile_idc = 100 (High) */
    QcdxBsWriteBits(&w, 0u, 8u);   /* constraint_set_flags */
    QcdxBsWriteBits(&w, 51u, 8u);  /* level_idc = 51 (Level 5.1) */
    QcdxBsWriteUe(&w, 0u);         /* seq_parameter_set_id = 0 */
    QcdxBsWriteUe(&w, chromaFmt ? chromaFmt : 1u);
    if (chromaFmt == 3u) {
        QcdxBsWriteBit(&w, 0u);    /* separate_colour_plane_flag */
    }
    QcdxBsWriteUe(&w, pp->bit_depth_luma_minus8);
    QcdxBsWriteUe(&w, pp->bit_depth_chroma_minus8);
    QcdxBsWriteBit(&w, qpprimeBypass);
    QcdxBsWriteBit(&w, 0u);        /* seq_scaling_matrix_present_flag = 0 */
    QcdxBsWriteUe(&w, pp->log2_max_frame_num_minus4);
    QcdxBsWriteUe(&w, pp->pic_order_cnt_type);
    if (pp->pic_order_cnt_type == 0u) {
        QcdxBsWriteUe(&w, pp->log2_max_pic_order_cnt_lsb_minus4);
    } else if (pp->pic_order_cnt_type == 1u) {
        QcdxBsWriteBit(&w, pp->delta_pic_order_always_zero_flag ? 1u : 0u);
        QcdxBsWriteSe(&w, 0);
        QcdxBsWriteSe(&w, 0);
        QcdxBsWriteUe(&w, 0u);
    }
    QcdxBsWriteUe(&w, pp->num_ref_frames);
    QcdxBsWriteBit(&w, 1u);        /* gaps_in_frame_num_value_allowed_flag = 1 */
    QcdxBsWriteUe(&w, pp->wFrameWidthInMbsMinus1);
    uint32_t mapUnitsHMinus1 = frameMbsOnly
                               ? (uint32_t)pp->wFrameHeightInMbsMinus1
                               : ((((uint32_t)pp->wFrameHeightInMbsMinus1 + 1u) >> 1) > 0u
                                  ? ((((uint32_t)pp->wFrameHeightInMbsMinus1 + 1u) >> 1) - 1u) : 0u);
    QcdxBsWriteUe(&w, mapUnitsHMinus1);
    QcdxBsWriteBit(&w, frameMbsOnly);
    if (!frameMbsOnly) {
        QcdxBsWriteBit(&w, 1u);    /* mb_adaptive_frame_field_flag */
    }
    QcdxBsWriteBit(&w, pp->direct_8x8_inference_flag ? 1u : 0u);
    QcdxBsWriteBit(&w, 0u);        /* frame_cropping_flag = 0 */
    QcdxBsWriteBit(&w, 0u);        /* vui_parameters_present_flag = 0 */
    QcdxBsWriteRbspTrailing(&w);
    uint32_t spsRbspLen = QcdxBsWriterFinishBytes(&w);
    if (spsRbspLen == 0u) return 0u;

    const uint8_t spsNalHdr = 0x67u;
    uint32_t spsBytes = QcdxBsWrapAnnexBNal(outBuf, outCap, &spsNalHdr, 1u, rbsp, spsRbspLen);
    if (spsBytes == 0u) return 0u;

    /* --- Synthesize H.264 PPS (NAL 8, 0x68) --- */
    int hasCustomQmat = 0;
    uint32_t num8x8 = transform8x8 ? 2u : 0u;
    if (qm) {
        for (uint32_t i = 0u; i < 6u && !hasCustomQmat; i++) {
            for (uint32_t j = 0u; j < 16u; j++) {
                if (qm->bScalingLists4x4[i][j] != 16u && qm->bScalingLists4x4[i][j] != 0u) {
                    hasCustomQmat = 1;
                    break;
                }
            }
        }
        for (uint32_t i = 0u; i < num8x8 && !hasCustomQmat; i++) {
            for (uint32_t j = 0u; j < 64u; j++) {
                if (qm->bScalingLists8x8[i][j] != 16u && qm->bScalingLists8x8[i][j] != 0u) {
                    hasCustomQmat = 1;
                    break;
                }
            }
        }
    }

    QcdxBsWriterInit(&w, rbsp, sizeof(rbsp));
    QcdxBsWriteUe(&w, ppsId);
    QcdxBsWriteUe(&w, 0u);         /* seq_parameter_set_id = 0 */
    QcdxBsWriteBit(&w, pp->entropy_coding_mode_flag ? 1u : 0u);
    QcdxBsWriteBit(&w, pp->pic_order_present_flag ? 1u : 0u);
    QcdxBsWriteUe(&w, 0u);         /* num_slice_groups_minus1 = 0 */
    QcdxBsWriteUe(&w, pp->num_ref_idx_l0_active_minus1);
    QcdxBsWriteUe(&w, pp->num_ref_idx_l1_active_minus1);
    QcdxBsWriteBit(&w, weightedPred);
    QcdxBsWriteBits(&w, weightedBipred, 2u);
    QcdxBsWriteSe(&w, pp->pic_init_qp_minus26);
    QcdxBsWriteSe(&w, pp->pic_init_qs_minus26);
    QcdxBsWriteSe(&w, pp->chroma_qp_index_offset);
    QcdxBsWriteBit(&w, pp->deblocking_filter_control_present_flag ? 1u : 0u);
    QcdxBsWriteBit(&w, constrainedIntra);
    QcdxBsWriteBit(&w, pp->redundant_pic_cnt_present_flag ? 1u : 0u);

    if (transform8x8 || hasCustomQmat || pp->second_chroma_qp_index_offset != pp->chroma_qp_index_offset) {
        QcdxBsWriteBit(&w, transform8x8);
        QcdxBsWriteBit(&w, hasCustomQmat ? 1u : 0u);
        if (hasCustomQmat && qm) {
            for (uint32_t i = 0u; i < 6u; i++) {
                QcdxBsWriteBit(&w, 1u);
                QcdxIrisH264WriteScalingList(&w, qm->bScalingLists4x4[i], 16u);
            }
            for (uint32_t i = 0u; i < num8x8; i++) {
                QcdxBsWriteBit(&w, 1u);
                QcdxIrisH264WriteScalingList(&w, qm->bScalingLists8x8[i], 64u);
            }
        }
        QcdxBsWriteSe(&w, pp->second_chroma_qp_index_offset);
    }

    QcdxBsWriteRbspTrailing(&w);
    uint32_t ppsRbspLen = QcdxBsWriterFinishBytes(&w);
    if (ppsRbspLen == 0u) return 0u;

    const uint8_t ppsNalHdr = 0x68u;
    uint32_t ppsBytes = QcdxBsWrapAnnexBNal(outBuf + spsBytes, outCap - spsBytes,
                                            &ppsNalHdr, 1u, rbsp, ppsRbspLen);
    if (ppsBytes == 0u) return 0u;
    return spsBytes + ppsBytes;
}

/* =========================================================================
 * HEVC Annex-B Scanner, VPS/SPS/PPS Synthesizer & Slice RPS Rewriter
 * ========================================================================= */

static __inline void QcdxIrisHevcScanHeadersPure(const uint8_t *bs, uint32_t bsLen,
                                                 int *outHasVps, int *outHasSps, int *outHasPps) {
    int hasVps = 0, hasSps = 0, hasPps = 0;
    uint32_t cur = 0u, ns = 0u, ne = 0u;
    while (QcdxBsNextAnnexBNal(bs, bsLen, &cur, &ns, &ne)) {
        if (ns + 1u < ne) {
            uint8_t nalType = (uint8_t)((bs[ns] >> 1) & 0x3Fu);
            if (nalType == 32u) hasVps = 1;
            else if (nalType == 33u) hasSps = 1;
            else if (nalType == 34u) hasPps = 1;
        }
    }
    if (outHasVps) *outHasVps = hasVps;
    if (outHasSps) *outHasSps = hasSps;
    if (outHasPps) *outHasPps = hasPps;
}

static __inline int QcdxIrisHevcParseSlicePpsIdPure(const uint8_t *bs, uint32_t bsLen,
                                                    uint32_t *outPpsId) {
    uint32_t cur = 0u, ns = 0u, ne = 0u;
    while (QcdxBsNextAnnexBNal(bs, bsLen, &cur, &ns, &ne)) {
        if (ns + 2u < ne) {
            uint8_t nalType = (uint8_t)((bs[ns] >> 1) & 0x3Fu);
            if (nalType < 32u) {
                qcdx_bs_reader_t r;
                QcdxBsReaderInit(&r, bs + ns + 2u, ne - (ns + 2u));
                (void)QcdxBsReadBits(&r, 1u); /* first_slice_segment_in_pic_flag */
                if (nalType >= 16u && nalType <= 23u) {
                    (void)QcdxBsReadBits(&r, 1u); /* no_output_of_prior_pics_flag */
                }
                uint32_t ppsId = QcdxBsReadUe(&r);
                if (!r.error && ppsId < 64u) {
                    if (outPpsId) *outPpsId = ppsId;
                    return 1;
                }
            }
        }
    }
    if (outPpsId) *outPpsId = 0u;
    return 0;
}

static __inline void QcdxIrisHevcWritePtl(qcdx_bs_writer_t *w, uint16_t fmtFlags) {
    int isMain10 = (((fmtFlags >> 3) & 7u) != 0u);
    QcdxBsWriteBits(w, 0u, 2u);                          /* general_profile_space */
    QcdxBsWriteBit(w, 0u);                               /* general_tier_flag */
    QcdxBsWriteBits(w, isMain10 ? 2u : 1u, 5u);          /* general_profile_idc (1=Main, 2=Main10) */
    QcdxBsWriteBits(w, isMain10 ? 0x20000000u : 0x60000000u, 32u); /* profile_compatibility */
    QcdxBsWriteBit(w, 1u);                               /* general_progressive_source_flag */
    QcdxBsWriteBit(w, 0u);                               /* general_interlaced_source_flag */
    QcdxBsWriteBit(w, 0u);                               /* general_non_packed_constraint_flag */
    QcdxBsWriteBit(w, 1u);                               /* general_frame_only_constraint_flag */
    QcdxBsWriteBits(w, 0u, 22u);                         /* reserved_zero_44bits[43:22] */
    QcdxBsWriteBits(w, 0u, 22u);                         /* reserved_zero_44bits[21:0] */
    QcdxBsWriteBits(w, 186u, 8u);                        /* general_level_idc = 6.2 (186) */
}

static __inline void QcdxIrisHevcWriteScalingList(qcdx_bs_writer_t *w,
                                                  const uint8_t *list, uint32_t len,
                                                  int32_t dcCoef) {
    QcdxBsWriteBit(w, 1u); /* scaling_list_pred_mode_flag = 1 (explicit) */
    int32_t nextCoef = 8;
    if (dcCoef >= 0) {
        QcdxBsWriteSe(w, dcCoef - 8);
        nextCoef = dcCoef;
    }
    for (uint32_t i = 0u; i < len; i++) {
        int32_t cur = (int32_t)list[i];
        int32_t delta = cur - nextCoef;
        if (delta > 127) delta -= 256;
        else if (delta < -128) delta += 256;
        QcdxBsWriteSe(w, delta);
        nextCoef = cur;
    }
}

static __inline uint32_t QcdxIrisHevcSynthHeadersPure(const uint8_t *picParamsBytes,
                                                      uint32_t picParamsLen,
                                                      const uint8_t *qmatrixBytes,
                                                      uint32_t qmatrixLen,
                                                      uint32_t ppsId,
                                                      uint8_t *outBuf, uint32_t outCap) {
    if (!picParamsBytes || picParamsLen < sizeof(qcdx_dxva_picparams_hevc_t) || !outBuf || outCap < 128u) {
        return 0u;
    }
    const qcdx_dxva_picparams_hevc_t *pp = (const qcdx_dxva_picparams_hevc_t *)picParamsBytes;
    const qcdx_dxva_qmatrix_hevc_t *qm = (qmatrixBytes && qmatrixLen >= sizeof(qcdx_dxva_qmatrix_hevc_t))
                                         ? (const qcdx_dxva_qmatrix_hevc_t *)qmatrixBytes : NULL;

    uint16_t fmt  = pp->wFormatAndSequenceInfoFlags;
    uint32_t tool = pp->dwCodingParamToolFlags;
    uint32_t prop = pp->dwCodingSettingPicturePropertyFlags;

    uint32_t chromaFmt = fmt & 3u;
    uint32_t sepPlane  = (fmt >> 2) & 1u;
    uint32_t bdLuma    = (fmt >> 3) & 7u;
    uint32_t bdChroma  = (fmt >> 6) & 7u;
    uint32_t pocLsbM4  = (fmt >> 9) & 0xFu;
    uint32_t noReorder = (fmt >> 13) & 1u;

    uint32_t minCbShift = (uint32_t)pp->log2_min_luma_coding_block_size_minus3 + 3u;
    uint32_t picW = (uint32_t)pp->PicWidthInMinCbsY << minCbShift;
    uint32_t picH = (uint32_t)pp->PicHeightInMinCbsY << minCbShift;
    uint32_t maxDecBuf = pp->sps_max_dec_pic_buffering_minus1;
    uint32_t maxReorder = noReorder ? 0u : maxDecBuf;

    uint8_t rbsp[1024];
    qcdx_bs_writer_t w;
    uint32_t totalOut = 0u;

    /* --- 1. HEVC VPS (NAL 32, header 0x40 0x01) --- */
    QcdxBsWriterInit(&w, rbsp, sizeof(rbsp));
    QcdxBsWriteBits(&w, 0u, 4u);      /* vps_video_parameter_set_id */
    QcdxBsWriteBit(&w, 1u);           /* vps_base_layer_internal_flag */
    QcdxBsWriteBit(&w, 1u);           /* vps_base_layer_available_flag */
    QcdxBsWriteBits(&w, 0u, 6u);      /* vps_max_layers_minus1 */
    QcdxBsWriteBits(&w, 0u, 3u);      /* vps_max_sub_layers_minus1 */
    QcdxBsWriteBit(&w, 1u);           /* vps_temporal_id_nesting_flag */
    QcdxBsWriteBits(&w, 0xFFFFu, 16u);/* vps_reserved_0xffff_16bits */
    QcdxIrisHevcWritePtl(&w, fmt);
    QcdxBsWriteBit(&w, 1u);           /* vps_sub_layer_ordering_info_present_flag */
    QcdxBsWriteUe(&w, maxDecBuf);
    QcdxBsWriteUe(&w, maxReorder);
    QcdxBsWriteUe(&w, 0u);            /* vps_max_latency_increase_plus1 */
    QcdxBsWriteBits(&w, 0u, 6u);      /* vps_max_layer_id */
    QcdxBsWriteUe(&w, 0u);            /* vps_num_layer_sets_minus1 */
    QcdxBsWriteBit(&w, 0u);           /* vps_timing_info_present_flag */
    QcdxBsWriteBit(&w, 0u);           /* vps_extension_flag */
    QcdxBsWriteRbspTrailing(&w);
    uint32_t rbspLen = QcdxBsWriterFinishBytes(&w);
    if (rbspLen == 0u) return 0u;
    const uint8_t vpsHdr[2] = { 0x40u, 0x01u };
    uint32_t n = QcdxBsWrapAnnexBNal(outBuf + totalOut, outCap - totalOut, vpsHdr, 2u, rbsp, rbspLen);
    if (n == 0u) return 0u;
    totalOut += n;

    /* --- 2. HEVC SPS (NAL 33, header 0x42 0x01) --- */
    QcdxBsWriterInit(&w, rbsp, sizeof(rbsp));
    QcdxBsWriteBits(&w, 0u, 4u);      /* sps_video_parameter_set_id */
    QcdxBsWriteBits(&w, 0u, 3u);      /* sps_max_sub_layers_minus1 */
    QcdxBsWriteBit(&w, 1u);           /* sps_temporal_id_nesting_flag */
    QcdxIrisHevcWritePtl(&w, fmt);
    QcdxBsWriteUe(&w, 0u);            /* sps_seq_parameter_set_id */
    QcdxBsWriteUe(&w, chromaFmt ? chromaFmt : 1u);
    if (chromaFmt == 3u) QcdxBsWriteBit(&w, sepPlane);
    QcdxBsWriteUe(&w, picW);
    QcdxBsWriteUe(&w, picH);
    QcdxBsWriteBit(&w, 0u);           /* conformance_window_flag */
    QcdxBsWriteUe(&w, bdLuma);
    QcdxBsWriteUe(&w, bdChroma);
    QcdxBsWriteUe(&w, pocLsbM4);
    QcdxBsWriteBit(&w, 1u);           /* sps_sub_layer_ordering_info_present_flag */
    QcdxBsWriteUe(&w, maxDecBuf);
    QcdxBsWriteUe(&w, maxReorder);
    QcdxBsWriteUe(&w, 0u);
    QcdxBsWriteUe(&w, pp->log2_min_luma_coding_block_size_minus3);
    QcdxBsWriteUe(&w, pp->log2_diff_max_min_luma_coding_block_size);
    QcdxBsWriteUe(&w, pp->log2_min_transform_block_size_minus2);
    QcdxBsWriteUe(&w, pp->log2_diff_max_min_transform_block_size);
    QcdxBsWriteUe(&w, pp->max_transform_hierarchy_depth_inter);
    QcdxBsWriteUe(&w, pp->max_transform_hierarchy_depth_intra);
    QcdxBsWriteBit(&w, (tool >> 0) & 1u); /* scaling_list_enabled_flag */
    if ((tool >> 0) & 1u) {
        QcdxBsWriteBit(&w, 0u);       /* sps_scaling_list_data_present_flag = 0 (put in PPS if custom) */
    }
    QcdxBsWriteBit(&w, (tool >> 1) & 1u); /* amp_enabled_flag */
    QcdxBsWriteBit(&w, (tool >> 2) & 1u); /* sample_adaptive_offset_enabled_flag */
    QcdxBsWriteBit(&w, (tool >> 3) & 1u); /* pcm_enabled_flag */
    if ((tool >> 3) & 1u) {
        QcdxBsWriteBits(&w, (tool >> 4) & 0xFu, 4u);
        QcdxBsWriteBits(&w, (tool >> 8) & 0xFu, 4u);
        QcdxBsWriteUe(&w, (tool >> 12) & 3u);
        QcdxBsWriteUe(&w, (tool >> 14) & 3u);
        QcdxBsWriteBit(&w, (tool >> 16) & 1u);
    }
    QcdxBsWriteUe(&w, 0u);            /* num_short_term_ref_pic_sets = 0 (slices carry inline RPS) */
    QcdxBsWriteBit(&w, (tool >> 17) & 1u); /* long_term_ref_pics_present_flag */
    if ((tool >> 17) & 1u) {
        QcdxBsWriteUe(&w, 0u);        /* num_long_term_ref_pics_sps = 0 */
    }
    QcdxBsWriteBit(&w, (tool >> 18) & 1u); /* sps_temporal_mvp_enabled_flag */
    QcdxBsWriteBit(&w, (tool >> 19) & 1u); /* strong_intra_smoothing_enabled_flag */
    QcdxBsWriteBit(&w, 0u);           /* vui_parameters_present_flag */
    QcdxBsWriteBit(&w, 0u);           /* sps_extension_present_flag */
    QcdxBsWriteRbspTrailing(&w);
    rbspLen = QcdxBsWriterFinishBytes(&w);
    if (rbspLen == 0u) return 0u;
    const uint8_t spsHdr[2] = { 0x42u, 0x01u };
    n = QcdxBsWrapAnnexBNal(outBuf + totalOut, outCap - totalOut, spsHdr, 2u, rbsp, rbspLen);
    if (n == 0u) return 0u;
    totalOut += n;

    /* --- 3. HEVC PPS (NAL 34, header 0x44 0x01) --- */
    QcdxBsWriterInit(&w, rbsp, sizeof(rbsp));
    QcdxBsWriteUe(&w, ppsId);
    QcdxBsWriteUe(&w, 0u);                               /* pps_seq_parameter_set_id */
    QcdxBsWriteBit(&w, (tool >> 20) & 1u);               /* dependent_slice_segments_enabled_flag */
    QcdxBsWriteBit(&w, (tool >> 21) & 1u);               /* output_flag_present_flag */
    QcdxBsWriteBits(&w, (tool >> 22) & 7u, 3u);          /* num_extra_slice_header_bits */
    QcdxBsWriteBit(&w, (tool >> 25) & 1u);               /* sign_data_hiding_enabled_flag */
    QcdxBsWriteBit(&w, (tool >> 26) & 1u);               /* cabac_init_present_flag */
    QcdxBsWriteUe(&w, pp->num_ref_idx_l0_default_active_minus1);
    QcdxBsWriteUe(&w, pp->num_ref_idx_l1_default_active_minus1);
    QcdxBsWriteSe(&w, pp->init_qp_minus26);
    QcdxBsWriteBit(&w, (prop >> 0) & 1u);                /* constrained_intra_pred_flag */
    QcdxBsWriteBit(&w, (prop >> 1) & 1u);                /* transform_skip_enabled_flag */
    QcdxBsWriteBit(&w, (prop >> 2) & 1u);                /* cu_qp_delta_enabled_flag */
    if ((prop >> 2) & 1u) {
        QcdxBsWriteUe(&w, pp->diff_cu_qp_delta_depth);
    }
    QcdxBsWriteSe(&w, pp->pps_cb_qp_offset);
    QcdxBsWriteSe(&w, pp->pps_cr_qp_offset);
    QcdxBsWriteBit(&w, (prop >> 3) & 1u);                /* pps_slice_chroma_qp_offsets_present_flag */
    QcdxBsWriteBit(&w, (prop >> 4) & 1u);                /* weighted_pred_flag */
    QcdxBsWriteBit(&w, (prop >> 5) & 1u);                /* weighted_bipred_flag */
    QcdxBsWriteBit(&w, (prop >> 6) & 1u);                /* transquant_bypass_enabled_flag */
    QcdxBsWriteBit(&w, (prop >> 7) & 1u);                /* tiles_enabled_flag */
    QcdxBsWriteBit(&w, (prop >> 8) & 1u);                /* entropy_coding_sync_enabled_flag */
    if ((prop >> 7) & 1u) {
        QcdxBsWriteUe(&w, pp->num_tile_columns_minus1);
        QcdxBsWriteUe(&w, pp->num_tile_rows_minus1);
        uint32_t unif = (prop >> 9) & 1u;
        QcdxBsWriteBit(&w, unif);
        if (!unif) {
            for (uint32_t i = 0u; i < pp->num_tile_columns_minus1 && i < 19u; i++) {
                QcdxBsWriteUe(&w, pp->column_width_minus1[i]);
            }
            for (uint32_t i = 0u; i < pp->num_tile_rows_minus1 && i < 21u; i++) {
                QcdxBsWriteUe(&w, pp->row_height_minus1[i]);
            }
        }
        QcdxBsWriteBit(&w, (prop >> 10) & 1u);           /* loop_filter_across_tiles_enabled_flag */
    }
    QcdxBsWriteBit(&w, (prop >> 11) & 1u);               /* pps_loop_filter_across_slices_enabled_flag */
    QcdxBsWriteBit(&w, 1u);                              /* deblocking_filter_control_present_flag */
    QcdxBsWriteBit(&w, (prop >> 12) & 1u);               /* deblocking_filter_override_enabled_flag */
    uint32_t dbfDis = (prop >> 13) & 1u;
    QcdxBsWriteBit(&w, dbfDis);                          /* pps_deblocking_filter_disabled_flag */
    if (!dbfDis) {
        QcdxBsWriteSe(&w, pp->pps_beta_offset_div2);
        QcdxBsWriteSe(&w, pp->pps_tc_offset_div2);
    }
    int emitPpsQmat = (((tool >> 0) & 1u) != 0u) && (qm != NULL) && (qm->ucScalingLists0[0][0] != 0u);
    QcdxBsWriteBit(&w, emitPpsQmat ? 1u : 0u);           /* pps_scaling_list_data_present_flag */
    if (emitPpsQmat) {
        for (uint32_t i = 0u; i < 6u; i++) QcdxIrisHevcWriteScalingList(&w, qm->ucScalingLists0[i], 16u, -1);
        for (uint32_t i = 0u; i < 6u; i++) QcdxIrisHevcWriteScalingList(&w, qm->ucScalingLists1[i], 64u, -1);
        for (uint32_t i = 0u; i < 6u; i++) QcdxIrisHevcWriteScalingList(&w, qm->ucScalingLists2[i], 64u, (int32_t)qm->ucScalingListDCCoefSizeID2[i]);
        for (uint32_t i = 0u; i < 2u; i++) QcdxIrisHevcWriteScalingList(&w, qm->ucScalingLists3[i], 64u, (int32_t)qm->ucScalingListDCCoefSizeID3[i]);
    }
    QcdxBsWriteBit(&w, (prop >> 14) & 1u);               /* lists_modification_present_flag */
    QcdxBsWriteUe(&w, pp->log2_parallel_merge_level_minus2);
    QcdxBsWriteBit(&w, (prop >> 15) & 1u);               /* slice_segment_header_extension_present_flag */
    QcdxBsWriteBit(&w, 0u);                              /* pps_extension_present_flag */
    QcdxBsWriteRbspTrailing(&w);
    rbspLen = QcdxBsWriterFinishBytes(&w);
    if (rbspLen == 0u) return 0u;
    const uint8_t ppsHdr[2] = { 0x44u, 0x01u };
    n = QcdxBsWrapAnnexBNal(outBuf + totalOut, outCap - totalOut, ppsHdr, 2u, rbsp, rbspLen);
    if (n == 0u) return 0u;
    totalOut += n;
    return totalOut;
}

/* Built from DXVA_PicParams_HEVC for rewriting HEVC slice headers to inline RPS */
typedef struct qcdx_hevc_rps_entry {
    int32_t poc;
    uint8_t used;
    uint8_t isLongTerm;
    uint8_t reserved[2];
} qcdx_hevc_rps_entry_t;

typedef struct qcdx_hevc_rps {
    qcdx_hevc_rps_entry_t neg[15];
    uint32_t              numNeg;
    qcdx_hevc_rps_entry_t pos[15];
    uint32_t              numPos;
    qcdx_hevc_rps_entry_t lt[15];
    uint32_t              numLt;
    uint32_t              numCurrUsed;
} qcdx_hevc_rps_t;

static __inline void QcdxIrisHevcBuildRps(const qcdx_dxva_picparams_hevc_t *pp, qcdx_hevc_rps_t *rps) {
    for (size_t z = 0; z < sizeof(*rps); z++) ((uint8_t *)rps)[z] = 0u;
    for (uint32_t i = 0u; i < 15u; i++) {
        uint8_t entry = pp->RefPicList[i];
        if (entry == 0xFFu) continue;
        int32_t poc = pp->PicOrderCntValList[i];
        uint8_t isLt = (uint8_t)((entry >> 7) & 1u);
        uint8_t used = 0u;
        if (isLt) {
            for (uint32_t k = 0u; k < 8u; k++) {
                if (pp->RefPicSetLtCurr[k] == i) { used = 1u; break; }
            }
        } else {
            for (uint32_t k = 0u; k < 8u; k++) {
                if (pp->RefPicSetStCurrBefore[k] == i || pp->RefPicSetStCurrAfter[k] == i) {
                    used = 1u;
                    break;
                }
            }
        }
        if (used) rps->numCurrUsed++;
        qcdx_hevc_rps_entry_t e = { poc, used, isLt, {0u, 0u} };
        if (isLt) {
            rps->lt[rps->numLt++] = e;
        } else if (poc < pp->CurrPicOrderCntVal) {
            /* Insert descending (closest to CurrPicOrderCntVal first) */
            uint32_t pos = rps->numNeg;
            while (pos > 0u && rps->neg[pos - 1u].poc < poc) {
                rps->neg[pos] = rps->neg[pos - 1u];
                pos--;
            }
            rps->neg[pos] = e;
            rps->numNeg++;
        } else if (poc > pp->CurrPicOrderCntVal) {
            /* Insert ascending (closest to CurrPicOrderCntVal first) */
            uint32_t pos = rps->numPos;
            while (pos > 0u && rps->pos[pos - 1u].poc > poc) {
                rps->pos[pos] = rps->pos[pos - 1u];
                pos--;
            }
            rps->pos[pos] = e;
            rps->numPos++;
        }
    }
}

static __inline void QcdxIrisHevcWriteInlineStRps(qcdx_bs_writer_t *w,
                                                  const qcdx_dxva_picparams_hevc_t *pp,
                                                  const qcdx_hevc_rps_t *rps) {
    QcdxBsWriteUe(w, rps->numNeg);
    QcdxBsWriteUe(w, rps->numPos);
    int32_t prev = pp->CurrPicOrderCntVal;
    for (uint32_t i = 0u; i < rps->numNeg; i++) {
        uint32_t deltaM1 = (uint32_t)(prev - rps->neg[i].poc - 1);
        QcdxBsWriteUe(w, deltaM1);
        QcdxBsWriteBit(w, rps->neg[i].used);
        prev = rps->neg[i].poc;
    }
    prev = pp->CurrPicOrderCntVal;
    for (uint32_t i = 0u; i < rps->numPos; i++) {
        uint32_t deltaM1 = (uint32_t)(rps->pos[i].poc - prev - 1);
        QcdxBsWriteUe(w, deltaM1);
        QcdxBsWriteBit(w, rps->pos[i].used);
        prev = rps->pos[i].poc;
    }
}

static __inline void QcdxIrisHevcWriteInlineLtRps(qcdx_bs_writer_t *w,
                                                  const qcdx_dxva_picparams_hevc_t *pp,
                                                  const qcdx_hevc_rps_t *rps) {
    uint32_t pocBits = ((pp->wFormatAndSequenceInfoFlags >> 9) & 0xFu) + 4u;
    int32_t maxPocLsb = 1 << pocBits;
    int32_t lsbMask = maxPocLsb - 1;
    int32_t currMsb = pp->CurrPicOrderCntVal - (pp->CurrPicOrderCntVal & lsbMask);

    /* num_long_term_sps is absent because our synthesized SPS has num_long_term_ref_pics_sps == 0 */
    QcdxBsWriteUe(w, rps->numLt);
    int32_t prevDeltaMsb = 0;
    for (uint32_t i = 0u; i < rps->numLt; i++) {
        int32_t poc = rps->lt[i].poc;
        uint32_t lsb = (uint32_t)(poc & lsbMask);
        int32_t deltaMsb = (currMsb - (poc - (int32_t)lsb)) / maxPocLsb;
        QcdxBsWriteBits(w, lsb, pocBits);
        QcdxBsWriteBit(w, rps->lt[i].used);
        QcdxBsWriteBit(w, 1u); /* delta_poc_msb_present_flag */
        QcdxBsWriteUe(w, (uint32_t)(deltaMsb - prevDeltaMsb));
        prevDeltaMsb = deltaMsb;
    }
}

static __inline void QcdxIrisHevcCopyPredWeightTable(qcdx_bs_reader_t *r, qcdx_bs_writer_t *w,
                                                     uint32_t chromaFmt, uint32_t sliceType,
                                                     uint32_t numRefL0, uint32_t numRefL1) {
    uint32_t lumaLog2 = QcdxBsReadUe(r);
    QcdxBsWriteUe(w, lumaLog2);
    if (chromaFmt != 0u) {
        int32_t deltaChroma = QcdxBsReadSe(r);
        QcdxBsWriteSe(w, deltaChroma);
    }
    uint32_t lists[2] = { numRefL0, (sliceType == 0u) ? numRefL1 : 0u };
    for (uint32_t l = 0u; l < 2u; l++) {
        uint32_t n = lists[l];
        if (n == 0u) continue;
        if (n > 16u) n = 16u;
        uint8_t lumaFlag[16] = {0}, chromaFlag[16] = {0};
        for (uint32_t i = 0u; i < n; i++) {
            lumaFlag[i] = (uint8_t)QcdxBsReadBits(r, 1u);
            QcdxBsWriteBit(w, lumaFlag[i]);
        }
        if (chromaFmt != 0u) {
            for (uint32_t i = 0u; i < n; i++) {
                chromaFlag[i] = (uint8_t)QcdxBsReadBits(r, 1u);
                QcdxBsWriteBit(w, chromaFlag[i]);
            }
        }
        for (uint32_t i = 0u; i < n; i++) {
            if (lumaFlag[i]) {
                QcdxBsWriteSe(w, QcdxBsReadSe(r));
                QcdxBsWriteSe(w, QcdxBsReadSe(r));
            }
            if (chromaFlag[i]) {
                for (uint32_t j = 0u; j < 2u; j++) {
                    QcdxBsWriteSe(w, QcdxBsReadSe(r));
                    QcdxBsWriteSe(w, QcdxBsReadSe(r));
                }
            }
        }
    }
}

/* Rewrite HEVC slice NALs to replace SPS-referenced RPS with inline RPS so our
 * synthesized SPS (with num_short_term_ref_pic_sets=0, num_long_term_ref_pics_sps=0)
 * matches every non-IDR slice. Parses through byte_alignment() and copies the
 * CABAC payload verbatim. Returns rewritten byte count, or 0 on overflow/error. */
static __inline uint32_t QcdxIrisHevcRewriteSlicesPure(const uint8_t *picParamsBytes,
                                                       uint32_t picParamsLen,
                                                       const uint8_t *inBs, uint32_t inLen,
                                                       uint8_t *outBuf, uint32_t outCap) {
    if (!picParamsBytes || picParamsLen < sizeof(qcdx_dxva_picparams_hevc_t) || !inBs || !outBuf) {
        return 0u;
    }
    const qcdx_dxva_picparams_hevc_t *pp = (const qcdx_dxva_picparams_hevc_t *)picParamsBytes;
    if (pp->num_short_term_ref_pic_sets == 0u && pp->num_long_term_ref_pics_sps == 0u) {
        if (inLen > outCap) return 0u;
        if (inLen > 0u) __builtin_memcpy(outBuf, inBs, inLen);
        return inLen;
    }

    qcdx_hevc_rps_t rps;
    QcdxIrisHevcBuildRps(pp, &rps);

    uint16_t fmt  = pp->wFormatAndSequenceInfoFlags;
    uint32_t tool = pp->dwCodingParamToolFlags;
    uint32_t prop = pp->dwCodingSettingPicturePropertyFlags;

    uint32_t chromaFmt    = fmt & 3u;
    uint32_t sepPlane     = (fmt >> 2) & 1u;
    uint32_t pocBits      = ((fmt >> 9) & 0xFu) + 4u;
    uint32_t saoEn        = (tool >> 2) & 1u;
    uint32_t ltPres       = (tool >> 17) & 1u;
    uint32_t tmVpEn       = (tool >> 18) & 1u;
    uint32_t depSliceEn   = (tool >> 20) & 1u;
    uint32_t outFlagPres  = (tool >> 21) & 1u;
    uint32_t extraHdrBits = (tool >> 22) & 7u;
    uint32_t cabacInitPr  = (tool >> 26) & 1u;

    uint32_t sliceChromaQp= (prop >> 3) & 1u;
    uint32_t wPredFlag    = (prop >> 4) & 1u;
    uint32_t wBipredFlag  = (prop >> 5) & 1u;
    uint32_t tilesOrWpp   = (prop >> 7) & 3u;
    uint32_t loopSliceEn  = (prop >> 11) & 1u;
    uint32_t dbfOvrEn     = (prop >> 12) & 1u;
    uint32_t ppsDbfDis    = (prop >> 13) & 1u;
    uint32_t listsModPr   = (prop >> 14) & 1u;
    uint32_t hdrExtPr     = (prop >> 15) & 1u;

    uint32_t minCbShift = (uint32_t)pp->log2_min_luma_coding_block_size_minus3 + 3u;
    uint32_t ctbShift   = minCbShift + (uint32_t)pp->log2_diff_max_min_luma_coding_block_size;
    uint32_t picW       = (uint32_t)pp->PicWidthInMinCbsY << minCbShift;
    uint32_t picH       = (uint32_t)pp->PicHeightInMinCbsY << minCbShift;
    uint32_t ctbSize    = 1u << ctbShift;
    uint32_t picCtbs    = ((picW + ctbSize - 1u) >> ctbShift) * ((picH + ctbSize - 1u) >> ctbShift);
    uint32_t addrBits   = QcdxBsCeilLog2(picCtbs);

    uint32_t cur = 0u, ns = 0u, ne = 0u;
    uint32_t outPos = 0u;

    while (QcdxBsNextAnnexBNal(inBs, inLen, &cur, &ns, &ne)) {
        if (ns + 2u > ne) continue;
        uint8_t nalType = (uint8_t)((inBs[ns] >> 1) & 0x3Fu);
        int isIdr = (nalType == 19u || nalType == 20u);
        if (nalType >= 32u || isIdr) {
            uint32_t nalLen = ne - ns;
            if (outPos + 4u + nalLen > outCap) return 0u;
            outBuf[outPos++] = 0x00u;
            outBuf[outPos++] = 0x00u;
            outBuf[outPos++] = 0x00u;
            outBuf[outPos++] = 0x01u;
            for (uint32_t i = 0u; i < nalLen; i++) outBuf[outPos++] = inBs[ns + i];
            continue;
        }

        uint32_t payloadLen = ne - (ns + 2u);
        qcdx_bs_reader_t r;
        QcdxBsReaderInit(&r, inBs + ns + 2u, payloadLen);

        uint8_t hdrRbsp[512];
        qcdx_bs_writer_t hw;
        QcdxBsWriterInit(&hw, hdrRbsp, sizeof(hdrRbsp));

        uint32_t firstSlice = QcdxBsReadBits(&r, 1u);
        QcdxBsWriteBit(&hw, firstSlice);
        if (nalType >= 16u && nalType <= 23u) {
            QcdxBsWriteBit(&hw, QcdxBsReadBits(&r, 1u));
        }
        QcdxBsWriteUe(&hw, QcdxBsReadUe(&r)); /* slice_pic_parameter_set_id */
        uint32_t depSlice = 0u;
        if (!firstSlice) {
            if (depSliceEn) {
                depSlice = QcdxBsReadBits(&r, 1u);
                QcdxBsWriteBit(&hw, depSlice);
            }
            if (addrBits > 0u) {
                QcdxBsWriteBits(&hw, QcdxBsReadBits(&r, addrBits), addrBits);
            }
        }

        if (!depSlice) {
            if (extraHdrBits > 0u) {
                QcdxBsWriteBits(&hw, QcdxBsReadBits(&r, extraHdrBits), extraHdrBits);
            }
            uint32_t sliceType = QcdxBsReadUe(&r); /* 0=B, 1=P, 2=I */
            QcdxBsWriteUe(&hw, sliceType);
            if (outFlagPres) {
                QcdxBsWriteBit(&hw, QcdxBsReadBits(&r, 1u));
            }
            if (sepPlane) {
                QcdxBsWriteBits(&hw, QcdxBsReadBits(&r, 2u), 2u);
            }
            QcdxBsWriteBits(&hw, QcdxBsReadBits(&r, pocBits), pocBits);

            /* Short-term RPS */
            uint32_t stRpsSpsFlag = QcdxBsReadBits(&r, 1u);
            if (!stRpsSpsFlag) {
                uint32_t skipBits = pp->wNumBitsForShortTermRPSInSlice;
                while (skipBits > 0u && !r.error) {
                    uint32_t chunk = (skipBits > 16u) ? 16u : skipBits;
                    (void)QcdxBsReadBits(&r, chunk);
                    skipBits -= chunk;
                }
            } else if (pp->num_short_term_ref_pic_sets > 1u) {
                uint32_t idxBits = QcdxBsCeilLog2(pp->num_short_term_ref_pic_sets);
                if (idxBits > 0u) (void)QcdxBsReadBits(&r, idxBits);
            }
            QcdxBsWriteBit(&hw, 0u);
            QcdxIrisHevcWriteInlineStRps(&hw, pp, &rps);

            /* Long-term RPS */
            if (ltPres) {
                uint32_t origLtSps = (pp->num_long_term_ref_pics_sps > 0u) ? QcdxBsReadUe(&r) : 0u;
                uint32_t origLtPics = QcdxBsReadUe(&r);
                uint32_t totalOrigLt = origLtSps + origLtPics;
                uint32_t ltSpsIdxBits = QcdxBsCeilLog2(pp->num_long_term_ref_pics_sps);
                for (uint32_t k = 0u; k < totalOrigLt && !r.error; k++) {
                    if (k < origLtSps) {
                        if (ltSpsIdxBits > 0u) (void)QcdxBsReadBits(&r, ltSpsIdxBits);
                    } else {
                        (void)QcdxBsReadBits(&r, pocBits);
                        (void)QcdxBsReadBits(&r, 1u);
                    }
                    if (QcdxBsReadBits(&r, 1u)) (void)QcdxBsReadUe(&r);
                }
                QcdxIrisHevcWriteInlineLtRps(&hw, pp, &rps);
            }

            uint32_t sliceTmVp = 0u;
            if (tmVpEn) {
                sliceTmVp = QcdxBsReadBits(&r, 1u);
                QcdxBsWriteBit(&hw, sliceTmVp);
            }

            uint32_t saoLuma = 0u, saoChroma = 0u;
            if (saoEn) {
                saoLuma = QcdxBsReadBits(&r, 1u);
                QcdxBsWriteBit(&hw, saoLuma);
                if (chromaFmt != 0u) {
                    saoChroma = QcdxBsReadBits(&r, 1u);
                    QcdxBsWriteBit(&hw, saoChroma);
                }
            }

            if (sliceType == 0u || sliceType == 1u) {
                uint32_t numRefL0 = (uint32_t)pp->num_ref_idx_l0_default_active_minus1 + 1u;
                uint32_t numRefL1 = (uint32_t)pp->num_ref_idx_l1_default_active_minus1 + 1u;
                uint32_t ovr = QcdxBsReadBits(&r, 1u);
                QcdxBsWriteBit(&hw, ovr);
                if (ovr) {
                    uint32_t l0m1 = QcdxBsReadUe(&r);
                    QcdxBsWriteUe(&hw, l0m1);
                    numRefL0 = l0m1 + 1u;
                    if (sliceType == 0u) {
                        uint32_t l1m1 = QcdxBsReadUe(&r);
                        QcdxBsWriteUe(&hw, l1m1);
                        numRefL1 = l1m1 + 1u;
                    }
                }
                if (listsModPr && rps.numCurrUsed > 1u) {
                    uint32_t entryBits = QcdxBsCeilLog2(rps.numCurrUsed);
                    uint32_t modL0 = QcdxBsReadBits(&r, 1u);
                    QcdxBsWriteBit(&hw, modL0);
                    if (modL0 && entryBits > 0u) {
                        for (uint32_t i = 0u; i < numRefL0; i++) {
                            QcdxBsWriteBits(&hw, QcdxBsReadBits(&r, entryBits), entryBits);
                        }
                    }
                    if (sliceType == 0u) {
                        uint32_t modL1 = QcdxBsReadBits(&r, 1u);
                        QcdxBsWriteBit(&hw, modL1);
                        if (modL1 && entryBits > 0u) {
                            for (uint32_t i = 0u; i < numRefL1; i++) {
                                QcdxBsWriteBits(&hw, QcdxBsReadBits(&r, entryBits), entryBits);
                            }
                        }
                    }
                }
                uint32_t mvdL1Zero = 0u;
                if (sliceType == 0u) {
                    mvdL1Zero = QcdxBsReadBits(&r, 1u);
                    QcdxBsWriteBit(&hw, mvdL1Zero);
                }
                if (cabacInitPr) {
                    QcdxBsWriteBit(&hw, QcdxBsReadBits(&r, 1u));
                }
                if (sliceTmVp) {
                    uint32_t collL0 = 1u;
                    if (sliceType == 0u) {
                        collL0 = QcdxBsReadBits(&r, 1u);
                        QcdxBsWriteBit(&hw, collL0);
                    }
                    if ((collL0 && numRefL0 > 1u) || (!collL0 && numRefL1 > 1u)) {
                        QcdxBsWriteUe(&hw, QcdxBsReadUe(&r)); /* collocated_ref_idx */
                    }
                }
                if ((wPredFlag && sliceType == 1u) || (wBipredFlag && sliceType == 0u)) {
                    QcdxIrisHevcCopyPredWeightTable(&r, &hw, chromaFmt, sliceType, numRefL0, numRefL1);
                }
                QcdxBsWriteUe(&hw, QcdxBsReadUe(&r)); /* five_minus_max_num_merge_cand */
            }

            QcdxBsWriteSe(&hw, QcdxBsReadSe(&r)); /* slice_qp_delta */
            if (sliceChromaQp) {
                QcdxBsWriteSe(&hw, QcdxBsReadSe(&r));
                QcdxBsWriteSe(&hw, QcdxBsReadSe(&r));
            }

            uint32_t sliceDbfDis = ppsDbfDis;
            if (dbfOvrEn) {
                uint32_t dbfOvr = QcdxBsReadBits(&r, 1u);
                QcdxBsWriteBit(&hw, dbfOvr);
                if (dbfOvr) {
                    sliceDbfDis = QcdxBsReadBits(&r, 1u);
                    QcdxBsWriteBit(&hw, sliceDbfDis);
                    if (!sliceDbfDis) {
                        QcdxBsWriteSe(&hw, QcdxBsReadSe(&r));
                        QcdxBsWriteSe(&hw, QcdxBsReadSe(&r));
                    }
                }
            }
            if (loopSliceEn && (saoLuma || saoChroma || !sliceDbfDis)) {
                QcdxBsWriteBit(&hw, QcdxBsReadBits(&r, 1u));
            }
        }

        if (tilesOrWpp != 0u) {
            uint32_t numEntry = QcdxBsReadUe(&r);
            QcdxBsWriteUe(&hw, numEntry);
            if (numEntry > 0u) {
                uint32_t offLenM1 = QcdxBsReadUe(&r);
                QcdxBsWriteUe(&hw, offLenM1);
                uint32_t offBits = offLenM1 + 1u;
                for (uint32_t i = 0u; i < numEntry && !r.error; i++) {
                    if (offBits <= 32u) {
                        QcdxBsWriteBits(&hw, QcdxBsReadBits(&r, offBits), offBits);
                    }
                }
            }
        }
        if (hdrExtPr) {
            uint32_t extBytes = QcdxBsReadUe(&r);
            QcdxBsWriteUe(&hw, extBytes);
            for (uint32_t i = 0u; i < extBytes && !r.error; i++) {
                QcdxBsWriteBits(&hw, QcdxBsReadBits(&r, 8u), 8u);
            }
        }

        /* Verify byte_alignment() in original slice header */
        uint32_t alignOne = QcdxBsReadBits(&r, 1u);
        if (r.error || hw.overflow || alignOne != 1u) {
            return 0u;
        }
        while (r.bitsLeft > 0u) {
            (void)QcdxBsReadBits(&r, 1u);
        }

        /* Emit rewritten slice header + byte_alignment() with EPB, then copy raw CABAC bytes */
        QcdxBsWriteRbspTrailing(&hw);
        uint32_t hdrLen = QcdxBsWriterFinishBytes(&hw);
        if (hdrLen == 0u) return 0u;

        uint32_t wrappedHdr = QcdxBsWrapAnnexBNal(outBuf + outPos, outCap - outPos,
                                                  inBs + ns, 2u, hdrRbsp, hdrLen);
        if (wrappedHdr == 0u) return 0u;
        outPos += wrappedHdr;

        uint32_t cabacBytes = (r.bytePos <= r.size) ? (r.size - r.bytePos) : 0u;
        if (outPos + cabacBytes > outCap) return 0u;
        if (cabacBytes > 0u) {
            __builtin_memcpy(outBuf + outPos, r.data + r.bytePos, cabacBytes);
            outPos += cabacBytes;
        }
    }

    return outPos;
}

#endif /* QCDX_IRIS_BS_SYNTH_H */

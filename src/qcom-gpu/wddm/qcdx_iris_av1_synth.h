/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * Pure-C17 DXVA_PicParams_AV1 + DXVA_Tile_AV1 -> AV1 OBU Stream Synthesizer
 * for SM8750 Iris VPU35 (vpu35_4v.mbn / HFI Gen2).
 *
 * Implements AOMedia AV1 Bitstream Specification + Microsoft DXVA AV1 spec,
 * incorporating SM8750 Iris 3.5 verified hardware requirements:
 *   - Patch 22: >4K seq_level_idx = 17 (Level 6.1) only for sb128; sb64 stays
 *               at 13 (Level 5.1) so Iris 3.5 CCE accepts 8K sb64 streams.
 *   - Patch 24: 8 MiB input staging cap for high-bitrate 8K AV1 keyframes.
 *   - Patch 25d: hidden show_frame==0 && showable_frame==1 appends a 1-byte
 *                show_existing_frame OBU_FRAME_HEADER and signals dual-FBD.
 *
 * Compiled identically into qcdxkm8750.sys and tools/qcdx_iris_vpu_test.c.
 */
#ifndef QCDX_IRIS_AV1_SYNTH_H
#define QCDX_IRIS_AV1_SYNTH_H

#include <stdint.h>
#include <stddef.h>

/* =========================================================================
 * Packed Windows SDK <dxva.h> DXVA_PicParams_AV1 (0x390 = 912 B) & Tile_AV1
 * ========================================================================= */

#pragma pack(push, 1)
typedef struct qcdx_dxva_av1_pic_entry {
    uint32_t width;        /* +0x00 */
    uint32_t height;       /* +0x04 */
    int32_t  wmmat[6];     /* +0x08 */
    uint8_t  wmFlags;      /* +0x20: bit0=wminvalid, bits[2:1]=wmtype */
    uint8_t  Index;        /* +0x21: index into RefFrameMapTextureIndex[8] */
    uint16_t Reserved16Bits;/* +0x22 */
} qcdx_dxva_av1_pic_entry_t; /* 36 bytes */

typedef struct qcdx_dxva_picparams_av1 {
    uint32_t width;                        /* +0x000 */
    uint32_t height;                       /* +0x004 */
    uint32_t max_width;                    /* +0x008 */
    uint32_t max_height;                   /* +0x00C */
    uint8_t  CurrPicTextureIndex;          /* +0x010 */
    uint8_t  superres_denom;               /* +0x011 */
    uint8_t  bitdepth;                     /* +0x012 (8 or 10) */
    uint8_t  seq_profile;                  /* +0x013 (0=Main) */

    /* tiles (+0x014..+0x117) */
    uint8_t  tile_cols;                    /* +0x014 */
    uint8_t  tile_rows;                    /* +0x015 */
    uint16_t tile_context_update_id;       /* +0x016 */
    uint16_t tile_widths[64];              /* +0x018 */
    uint16_t tile_heights[64];             /* +0x098 */

    uint32_t coding;                       /* +0x118 */
    uint8_t  format;                       /* +0x11C */
    uint8_t  primary_ref_frame;            /* +0x11D */
    uint8_t  order_hint;                   /* +0x11E */
    uint8_t  order_hint_bits;              /* +0x11F */

    qcdx_dxva_av1_pic_entry_t frame_refs[7]; /* +0x120..+0x21B (252 B) */
    uint8_t  RefFrameMapTextureIndex[8];   /* +0x21C..+0x223 */

    /* loop_filter (+0x224..+0x23F) */
    uint8_t  lf_filter_level[2];           /* +0x224 */
    uint8_t  lf_filter_level_u;            /* +0x226 */
    uint8_t  lf_filter_level_v;            /* +0x227 */
    uint8_t  lf_sharpness_level;           /* +0x228 */
    uint8_t  lf_flags;                     /* +0x229: bit0=mode_ref_delta_en,1=upd,2=delta_lf_multi,3=delta_lf_present */
    int8_t   lf_ref_deltas[8];             /* +0x22A */
    int8_t   lf_mode_deltas[2];            /* +0x232 */
    uint8_t  lf_delta_lf_res;              /* +0x234 */
    uint8_t  lf_frame_restoration_type[3]; /* +0x235 */
    uint16_t lf_log2_restoration_unit_size[2]; /* +0x238, +0x23A */
    uint32_t lf_reserved;                  /* +0x23C */

    /* quantization (+0x240..+0x24B) */
    uint8_t  q_flags;                      /* +0x240: bit0=delta_q_present, bits[2:1]=delta_q_res */
    uint8_t  q_base_qindex;                /* +0x241 */
    int8_t   q_y_dc_delta_q;               /* +0x242 */
    int8_t   q_u_dc_delta_q;               /* +0x243 */
    int8_t   q_v_dc_delta_q;               /* +0x244 */
    int8_t   q_u_ac_delta_q;               /* +0x245 */
    int8_t   q_v_ac_delta_q;               /* +0x246 */
    uint8_t  q_qm_y;                       /* +0x247 (0xFF = using_qmatrix=0) */
    uint8_t  q_qm_u;                       /* +0x248 */
    uint8_t  q_qm_v;                       /* +0x249 */
    uint16_t q_reserved;                   /* +0x24A */

    /* cdef (+0x24C..+0x25C) */
    uint8_t  cdef_flags;                   /* +0x24C: bits[1:0]=damping, bits[3:2]=bits */
    uint8_t  cdef_y_strengths[8];          /* +0x24D: bits[5:0]=primary, bits[7:6]=secondary */
    uint8_t  cdef_uv_strengths[8];         /* +0x255 */

    uint8_t  interp_filter;                /* +0x25D */

    /* segmentation (+0x25E..+0x2E9) */
    uint32_t seg_flags;                    /* +0x25E: bit0=enabled, 1=update_map, 2=update_data, 3=temporal_update */
    uint8_t  seg_feature_mask[8];          /* +0x262 */
    int16_t  seg_feature_data[8][8];       /* +0x26A */

    /* film_grain (+0x2EA..+0x387) */
    uint16_t fg_flags;                     /* +0x2EA */
    uint16_t fg_grain_seed;                /* +0x2EC */
    uint8_t  fg_scaling_points_y[14][2];   /* +0x2EE */
    uint8_t  fg_num_y_points;              /* +0x30A */
    uint8_t  fg_scaling_points_cb[10][2];  /* +0x30B */
    uint8_t  fg_num_cb_points;             /* +0x31F */
    uint8_t  fg_scaling_points_cr[10][2];  /* +0x320 */
    uint8_t  fg_num_cr_points;             /* +0x334 */
    uint8_t  fg_ar_coeffs_y[24];           /* +0x335 */
    uint8_t  fg_ar_coeffs_cb[25];          /* +0x34D */
    uint8_t  fg_ar_coeffs_cr[25];          /* +0x366 */
    uint8_t  fg_cb_mult;                   /* +0x37F */
    uint8_t  fg_cb_luma_mult;              /* +0x380 */
    uint8_t  fg_cr_mult;                   /* +0x381 */
    uint8_t  fg_cr_luma_mult;              /* +0x382 */
    uint8_t  fg_reserved;                  /* +0x383 */
    int16_t  fg_cb_offset;                 /* +0x384 */
    int16_t  fg_cr_offset;                 /* +0x386 */

    uint32_t Reserved32Bits;               /* +0x388 */
    uint32_t StatusReportFeedbackNumber;   /* +0x38C */
} qcdx_dxva_picparams_av1_t;

typedef struct qcdx_dxva_tile_av1 {
    uint32_t DataOffset;                   /* +0x00 */
    uint32_t DataSize;                     /* +0x04 */
    uint16_t row;                          /* +0x08 */
    uint16_t column;                       /* +0x0A */
    uint16_t Reserved16Bits;               /* +0x0C */
    uint8_t  anchor_frame;                 /* +0x0E */
    uint8_t  Reserved8Bits;                /* +0x0F */
} qcdx_dxva_tile_av1_t;
#pragma pack(pop)

#ifdef __cplusplus
static_assert(sizeof(qcdx_dxva_av1_pic_entry_t) == 36u, "AV1 pic entry size mismatch");
static_assert(sizeof(qcdx_dxva_picparams_av1_t) == 0x390u, "DXVA_PicParams_AV1 size mismatch");
static_assert(sizeof(qcdx_dxva_tile_av1_t) == 16u, "DXVA_Tile_AV1 size mismatch");
#else
_Static_assert(sizeof(qcdx_dxva_av1_pic_entry_t) == 36u, "AV1 pic entry size mismatch");
_Static_assert(sizeof(qcdx_dxva_picparams_av1_t) == 0x390u, "DXVA_PicParams_AV1 size mismatch");
_Static_assert(sizeof(qcdx_dxva_tile_av1_t) == 16u, "DXVA_Tile_AV1 size mismatch");
#endif

/* =========================================================================
 * Per-Session AV1 Synthesizer State
 * ========================================================================= */

typedef struct qcdx_iris_av1_state {
    uint8_t  slotTexIdx[8];
    uint8_t  slotOrderHint[8];
    int32_t  slotGmParams[8][7][6];
    uint8_t  lastSeqHdr[64];
    uint32_t lastSeqHdrLen;
    uint8_t  hasSeqHdr;
    uint8_t  reserved[3];
    qcdx_dxva_picparams_av1_t scratchPic; /* Avoids 912 B kernel stack frame for mode=1/2 override */
} qcdx_iris_av1_state_t;

typedef struct qcdx_av1_bw {
    uint8_t *buf;
    uint32_t cap;
    uint32_t bitPos;
    uint8_t  overflow;
} qcdx_av1_bw_t;

typedef struct qcdx_av1_frame_meta {
    const qcdx_dxva_picparams_av1_t *pic;
    uint32_t frameType;
    uint8_t  frameIsIntra;
    uint8_t  errorResilient;
    uint8_t  frameSizeOverride;
    uint8_t  forceIntegerMv;
    uint8_t  allowHighPrecisionMv;
    uint8_t  codedLossless;
    uint8_t  allLossless;
    uint32_t orderHintBits;
    uint32_t upscaledWidth;
    uint32_t frameWidth;
    uint32_t frameHeight;
    uint32_t miCols;
    uint32_t miRows;
    uint32_t numPlanes;
    uint32_t primaryRefFrame;
    uint8_t  refreshFrameFlags;
    uint8_t  refFrameIdx[7];
    uint32_t tileColsLog2;
    uint32_t tileRowsLog2;
} qcdx_av1_frame_meta_t;

static __inline void QcdxAv1SetDefaultGm(int32_t gm[6]) {
    gm[0] = 0; gm[1] = 0;
    gm[2] = 0x10000; gm[3] = 0;
    gm[4] = 0; gm[5] = 0x10000;
}

static __inline void QcdxIrisAv1StateInitPure(qcdx_iris_av1_state_t *st) {
    if (!st) return;
    __builtin_memset(st, 0, sizeof(*st));
    for (uint32_t s = 0u; s < 8u; s++) {
        st->slotTexIdx[s] = 0xFFu;
        st->slotOrderHint[s] = 0u;
        for (uint32_t r = 0u; r < 7u; r++) {
            QcdxAv1SetDefaultGm(st->slotGmParams[s][r]);
        }
    }
}

static __inline void QcdxAv1BwInit(qcdx_av1_bw_t *bw, uint8_t *buf, uint32_t cap) {
    bw->buf = buf;
    bw->cap = cap;
    bw->bitPos = 0u;
    bw->overflow = 0u;
    if (buf && cap) __builtin_memset(buf, 0, cap);
}

static __inline void QcdxAv1BwBit(qcdx_av1_bw_t *bw, uint32_t bit) {
    if (bw->overflow) return;
    uint32_t byteIdx = bw->bitPos >> 3;
    if (byteIdx >= bw->cap) {
        bw->overflow = 1u;
        return;
    }
    if (bit & 1u) {
        bw->buf[byteIdx] |= (uint8_t)(0x80u >> (bw->bitPos & 7u));
    }
    bw->bitPos++;
}

static __inline void QcdxAv1BwBits(qcdx_av1_bw_t *bw, uint32_t val, uint32_t n) {
    for (uint32_t i = 0u; i < n; i++) {
        QcdxAv1BwBit(bw, (val >> (n - 1u - i)) & 1u);
    }
}

static __inline void QcdxAv1BwTrailingBits(qcdx_av1_bw_t *bw) {
    QcdxAv1BwBit(bw, 1u);
    while (bw->bitPos & 7u) {
        QcdxAv1BwBit(bw, 0u);
    }
}

static __inline void QcdxAv1BwByteAlignZero(qcdx_av1_bw_t *bw) {
    while (bw->bitPos & 7u) {
        QcdxAv1BwBit(bw, 0u);
    }
}

static __inline uint32_t QcdxAv1BwBytes(const qcdx_av1_bw_t *bw) {
    return bw->overflow ? 0u : ((bw->bitPos + 7u) >> 3);
}

static __inline uint32_t QcdxAv1FloorLog2(uint32_t v) {
    uint32_t r = 0u;
    while (v > 1u) {
        v >>= 1;
        r++;
    }
    return r;
}

static __inline uint32_t QcdxAv1CeilLog2(uint32_t v) {
    uint32_t r = 0u;
    while ((1u << r) < v && r < 31u) {
        r++;
    }
    return r;
}

/* AV1 non-symmetric unsigned integer ns(n) (Sec 4.10.7) */
static __inline void QcdxAv1BwNs(qcdx_av1_bw_t *bw, uint32_t v, uint32_t n) {
    if (n <= 1u) return;
    uint32_t w = QcdxAv1FloorLog2(n) + 1u;
    uint32_t m = (1u << w) - n;
    if (v < m) {
        QcdxAv1BwBits(bw, v, w - 1u);
    } else {
        uint32_t extra = v + m;
        QcdxAv1BwBits(bw, extra >> 1, w - 1u);
        QcdxAv1BwBit(bw, extra & 1u);
    }
}

/* AV1 encode_unsigned_subexp_with_ref / subexp (Sec 5.9.27) */
static __inline uint32_t QcdxAv1RecenterNonneg(uint32_t r, uint32_t v) {
    if (v > (r << 1)) return v;
    if (v >= r) return (v - r) << 1;
    return ((r - v) << 1) - 1u;
}

static __inline void QcdxAv1BwSubexp(qcdx_av1_bw_t *bw, uint32_t numSyms, uint32_t v) {
    uint32_t i = 0u;
    uint32_t mk = 0u;
    uint32_t k = 3u;
    for (;;) {
        uint32_t b2 = i ? (k + i - 1u) : k;
        uint32_t a = 1u << b2;
        if (numSyms <= mk + 3u * a) {
            QcdxAv1BwNs(bw, v - mk, numSyms - mk);
            return;
        }
        if (v < mk + a) {
            QcdxAv1BwBit(bw, 0u);
            QcdxAv1BwBits(bw, v - mk, b2);
            return;
        }
        QcdxAv1BwBit(bw, 1u);
        i++;
        mk += a;
    }
}

static __inline void QcdxAv1BwSignedSubexpWithRef(qcdx_av1_bw_t *bw,
                                                  uint32_t gmType, uint32_t idx,
                                                  int32_t val, int32_t refVal,
                                                  uint8_t allowHighPrecMv) {
    uint32_t precBits, absBits;
    if (idx >= 2u) {
        precBits = 15u;
        absBits = 12u;
    } else if (gmType == 1u) {
        precBits = allowHighPrecMv ? 3u : 2u;
        absBits  = allowHighPrecMv ? 9u : 8u;
    } else {
        precBits = 6u;
        absBits  = 12u;
    }
    uint32_t shift = 16u - precBits;
    int32_t mx = 1 << absBits;
    uint32_t numSyms = (uint32_t)(mx << 1) + 1u;
    int32_t biasRef = ((idx % 3u) == 2u) ? (1 << precBits) : 0;
    int32_t biasVal = ((idx % 3u) == 2u) ? 0x10000 : 0;
    uint32_t r = (uint32_t)((refVal >> shift) - biasRef + mx);
    uint32_t v = (uint32_t)(((val - biasVal) >> shift) + mx);
    if ((r << 1) > numSyms) {
        r = numSyms - 1u - r;
        v = numSyms - 1u - v;
    }
    uint32_t sym = QcdxAv1RecenterNonneg(r, v);
    QcdxAv1BwSubexp(bw, numSyms, sym);
}

static __inline uint32_t QcdxAv1WriteObuHeader(uint8_t *dst, uint32_t cap,
                                               uint32_t obuType, uint32_t payloadLen) {
    uint32_t lebBytes = 1u;
    uint32_t tmp = payloadLen;
    while (tmp >= 0x80u) {
        tmp >>= 7;
        lebBytes++;
    }
    if (cap < 1u + lebBytes) return 0u;
    dst[0] = (uint8_t)((obuType << 3) | 0x02u); /* obu_has_size_field = 1 */
    tmp = payloadLen;
    for (uint32_t i = 0u; i < lebBytes; i++) {
        uint8_t b = (uint8_t)(tmp & 0x7Fu);
        if (i + 1u < lebBytes) b |= 0x80u;
        dst[1u + i] = b;
        tmp >>= 7;
    }
    return 1u + lebBytes;
}

static __inline uint32_t QcdxAv1AppendObu(uint8_t *dst, uint32_t cap, uint32_t pos,
                                          uint32_t obuType,
                                          const uint8_t *payload, uint32_t payloadLen) {
    if (pos >= cap) return 0u;
    uint32_t hdrLen = QcdxAv1WriteObuHeader(dst + pos, cap - pos, obuType, payloadLen);
    if (!hdrLen || pos + hdrLen + payloadLen > cap) return 0u;
    if (payloadLen && payload) {
        __builtin_memcpy(dst + pos + hdrLen, payload, payloadLen);
    }
    return pos + hdrLen + payloadLen;
}

static __inline int32_t QcdxAv1RelativeDist(uint32_t orderHintBits, uint32_t a, uint32_t b) {
    if (orderHintBits == 0u) return 0;
    int32_t diff = (int32_t)(a - b);
    int32_t m = 1 << (orderHintBits - 1u);
    return (diff & (m - 1)) - (diff & m);
}

static __inline int QcdxAv1ValidatePicParams(const qcdx_dxva_picparams_av1_t *pic) {
    if (!pic) return 0;
    if (pic->seq_profile != 0u) return 0;
    if (pic->bitdepth != 8u && pic->bitdepth != 10u) return 0;
    if ((pic->format >> 6) & 1u) return 0; /* mono_chrome unsupported */
    if (pic->tile_cols == 0u || pic->tile_cols > 64u) return 0;
    if (pic->tile_rows == 0u || pic->tile_rows > 64u) return 0;
    if (pic->width == 0u || pic->height == 0u || pic->max_width == 0u || pic->max_height == 0u) return 0;
    return 1;
}

static __inline uint32_t QcdxAv1WriteSeqHeader(const qcdx_dxva_picparams_av1_t *pic,
                                               uint8_t *outBuf, uint32_t outCap) {
    qcdx_av1_bw_t bw;
    QcdxAv1BwInit(&bw, outBuf, outCap);

    uint32_t maxW = (pic->max_width > 2u) ? pic->max_width : 2u;
    uint32_t maxH = (pic->max_height > 2u) ? pic->max_height : 2u;
    uint32_t wBitsMinus1 = QcdxAv1FloorLog2(maxW - 1u);
    uint32_t hBitsMinus1 = QcdxAv1FloorLog2(maxH - 1u);

    /* vpufix16 Patch 22: >4K sb128 -> Level 6.1 (17); >4K sb64 -> Level 5.1 (13) */
    uint64_t pixels = (uint64_t)pic->max_width * (uint64_t)pic->max_height;
    uint32_t seqLevelIdx;
    if (pixels <= 0x220000ULL) {
        seqLevelIdx = 9u;  /* Level 4.1 */
    } else if (pixels <= 0x880000ULL) {
        seqLevelIdx = 13u; /* Level 5.1 */
    } else {
        seqLevelIdx = (pic->coding & 1u) ? 17u : 13u; /* sb128 -> 6.1, sb64 -> 5.1 */
    }

    uint32_t coding = pic->coding;
    uint32_t ohBits = pic->order_hint_bits;

    QcdxAv1BwBits(&bw, pic->seq_profile, 3u); /* seq_profile */
    QcdxAv1BwBit(&bw, 0u);                    /* still_picture */
    QcdxAv1BwBit(&bw, 0u);                    /* reduced_still_picture_header */
    QcdxAv1BwBit(&bw, 0u);                    /* timing_info_present_flag */
    QcdxAv1BwBit(&bw, 0u);                    /* initial_display_delay_present_flag */
    QcdxAv1BwBits(&bw, 0u, 5u);               /* operating_points_cnt_minus_1 */
    QcdxAv1BwBits(&bw, 0u, 12u);              /* operating_point_idc[0] */
    QcdxAv1BwBits(&bw, seqLevelIdx, 5u);      /* seq_level_idx[0] */
    if (seqLevelIdx > 7u) {
        QcdxAv1BwBit(&bw, 0u);                /* seq_tier[0] */
    }
    QcdxAv1BwBits(&bw, wBitsMinus1, 4u);      /* frame_width_bits_minus_1 */
    QcdxAv1BwBits(&bw, hBitsMinus1, 4u);      /* frame_height_bits_minus_1 */
    QcdxAv1BwBits(&bw, pic->max_width - 1u, wBitsMinus1 + 1u);
    QcdxAv1BwBits(&bw, pic->max_height - 1u, hBitsMinus1 + 1u);
    QcdxAv1BwBit(&bw, 0u);                    /* frame_id_numbers_present_flag */
    QcdxAv1BwBit(&bw, (coding >> 0) & 1u);    /* use_128x128_superblock */
    QcdxAv1BwBit(&bw, (coding >> 15) & 1u);   /* enable_filter_intra */
    QcdxAv1BwBit(&bw, (coding >> 1) & 1u);    /* enable_intra_edge_filter */
    QcdxAv1BwBit(&bw, (coding >> 2) & 1u);    /* enable_interintra_compound */
    QcdxAv1BwBit(&bw, (coding >> 3) & 1u);    /* enable_masked_compound */
    QcdxAv1BwBit(&bw, 1u);                    /* enable_warped_motion */
    QcdxAv1BwBit(&bw, (coding >> 5) & 1u);    /* enable_dual_filter */
    QcdxAv1BwBit(&bw, ohBits ? 1u : 0u);      /* enable_order_hint */
    if (ohBits) {
        QcdxAv1BwBit(&bw, (coding >> 6) & 1u);  /* enable_jnt_comp */
        QcdxAv1BwBit(&bw, (coding >> 25) & 1u); /* enable_ref_frame_mvs */
    }
    QcdxAv1BwBit(&bw, 1u);                    /* seq_choose_screen_content_tools */
    QcdxAv1BwBit(&bw, 1u);                    /* seq_choose_integer_mv */
    if (ohBits) {
        QcdxAv1BwBits(&bw, ohBits - 1u, 3u);  /* order_hint_bits_minus_1 */
    }
    QcdxAv1BwBit(&bw, 1u);                    /* enable_superres */
    QcdxAv1BwBit(&bw, (coding >> 9) & 1u);    /* enable_cdef */
    QcdxAv1BwBit(&bw, (coding >> 10) & 1u);   /* enable_restoration */
    /* color_config (seq_profile == 0) */
    QcdxAv1BwBit(&bw, (pic->bitdepth > 8u) ? 1u : 0u); /* high_bitdepth */
    QcdxAv1BwBit(&bw, (pic->format >> 6) & 1u);        /* mono_chrome */
    QcdxAv1BwBit(&bw, 0u);                             /* color_description_present_flag */
    QcdxAv1BwBit(&bw, 0u);                             /* color_range */
    QcdxAv1BwBits(&bw, 0u, 2u);                        /* chroma_sample_position */
    QcdxAv1BwBit(&bw, 1u);                             /* separate_uv_delta_q */
    QcdxAv1BwBit(&bw, (coding >> 11) & 1u);            /* film_grain_params_present */
    QcdxAv1BwTrailingBits(&bw);
    return QcdxAv1BwBytes(&bw);
}

static __inline int QcdxAv1FindSlot(const qcdx_iris_av1_state_t *st, uint8_t texIdx) {
    if (texIdx == 0xFFu) return -1;
    for (int s = 0; s < 8; s++) {
        if (st->slotTexIdx[s] == texIdx) return s;
    }
    return -1;
}

/* Matches vpufix16 FN_22b000 (0x22B000) bit-for-bit:
 * - When nextRefMap == NULL (current frame):
 *     * Keyframe (ftype==0 && show) or Switch (ftype==3) -> *outRefreshFlags = 0xFF, returns 1.
 *     * Otherwise marks all slots currently referenced in pic->RefFrameMapTextureIndex[0..7].
 *       If any free slot s exists -> *outRefreshFlags = (1 << s), returns 1.
 *       If ALL 8 slots are referenced (usedMask == 0xFF) -> returns 0 (caller decodes
 *       immediately with refreshFlags=0, mode=1 and defers DPB update until next frame!).
 * - When nextRefMap != NULL (resolving deferred previous frame when next frame arrives):
 *     * Checks if pic->CurrPicTextureIndex appears in nextRefMap[0..7].
 *     * If NO -> non-reference leaf frame: *outRefreshFlags = 0, returns 1.
 *     * If YES -> finds first slot s whose st->slotTexIdx[s] is absent from nextRefMap[0..7],
 *       sets *outRefreshFlags = (1 << s), returns 1. */
static __inline int QcdxAv1ComputeRefreshFlagsEx(const qcdx_iris_av1_state_t *st,
                                                 const qcdx_dxva_picparams_av1_t *pic,
                                                 const uint8_t *nextRefMap,
                                                 uint8_t *outRefreshFlags) {
    uint32_t ftype = pic->format & 3u;
    uint32_t show  = (pic->format >> 2) & 1u;
    if ((ftype == 0u && show) || ftype == 3u) {
        *outRefreshFlags = 0xFFu;
        return 1;
    }
    uint8_t usedMask = 0u;
    for (uint32_t i = 0u; i < 8u; i++) {
        int slot = QcdxAv1FindSlot(st, pic->RefFrameMapTextureIndex[i]);
        if (slot >= 0) usedMask |= (uint8_t)(1u << slot);
    }
    for (uint32_t s = 0u; s < 8u; s++) {
        if (!(usedMask & (1u << s))) {
            *outRefreshFlags = (uint8_t)(1u << s);
            return 1;
        }
    }
    if (!nextRefMap) {
        *outRefreshFlags = 0u;
        return 0; /* Defer until next frame reveals which slot was evicted */
    }
    *outRefreshFlags = 0u;
    int curInNext = 0;
    for (uint32_t i = 0u; i < 8u; i++) {
        if (nextRefMap[i] == pic->CurrPicTextureIndex) {
            curInNext = 1;
            break;
        }
    }
    if (!curInNext) {
        return 1; /* Deferred frame was not kept as a reference */
    }
    for (uint32_t s = 0u; s < 8u; s++) {
        int stillRef = 0;
        for (uint32_t i = 0u; i < 8u; i++) {
            if (nextRefMap[i] == st->slotTexIdx[s]) {
                stillRef = 1;
                break;
            }
        }
        if (!stillRef) {
            *outRefreshFlags = (uint8_t)(1u << s);
            return 1;
        }
    }
    return 1;
}

static __inline int QcdxAv1ComputeRefreshFlags(const qcdx_iris_av1_state_t *st,
                                               const qcdx_dxva_picparams_av1_t *pic,
                                               uint8_t *outRefreshFlags) {
    if (QcdxAv1ComputeRefreshFlagsEx(st, pic, NULL, outRefreshFlags)) return 1;
    int cur = QcdxAv1FindSlot(st, pic->CurrPicTextureIndex);
    *outRefreshFlags = (cur >= 0) ? (uint8_t)(1u << cur) : 0x01u;
    return 1;
}

static __inline int QcdxAv1PrepareFrameMeta(const qcdx_iris_av1_state_t *st,
                                            const qcdx_dxva_picparams_av1_t *pic,
                                            uint8_t refreshFlags,
                                            qcdx_av1_frame_meta_t *m) {
    __builtin_memset(m, 0, sizeof(*m));
    m->pic = pic;
    uint32_t denom = ((pic->coding >> 21) & 1u) ? pic->superres_denom : 8u;
    if (denom == 0u) denom = 8u;

    m->frameType = pic->format & 3u;
    m->frameIsIntra = (m->frameType == 0u || m->frameType == 2u) ? 1u : 0u;
    m->errorResilient = (m->frameType == 3u || (m->frameType == 0u && ((pic->format >> 2) & 1u))) ? 1u : 0u;
    m->frameSizeOverride = (m->frameType == 3u ||
                            pic->width != pic->max_width ||
                            pic->height != pic->max_height) ? 1u : 0u;

    if (m->frameIsIntra) {
        m->forceIntegerMv = 1u;
        m->allowHighPrecisionMv = 0u;
    } else {
        m->forceIntegerMv = ((pic->coding & 0x180u) == 0x180u) ? 1u : 0u;
        m->allowHighPrecisionMv = (!m->forceIntegerMv && ((pic->coding >> 13) & 1u)) ? 1u : 0u;
    }

    m->orderHintBits = pic->order_hint_bits;
    m->upscaledWidth = pic->width;
    m->frameWidth    = ((pic->width << 3) + (denom >> 1)) / denom;
    m->frameHeight   = pic->height;
    m->miCols        = ((m->frameWidth + 7u) >> 3) << 1;
    m->miRows        = ((m->frameHeight + 7u) >> 3) << 1;
    m->numPlanes     = ((pic->format >> 6) & 1u) ? 1u : 3u;
    m->primaryRefFrame = (m->frameIsIntra || m->errorResilient) ? 7u : pic->primary_ref_frame;
    m->refreshFrameFlags = refreshFlags;

    if (!m->frameIsIntra) {
        for (uint32_t i = 0u; i < 7u; i++) {
            uint8_t mapIdx = pic->frame_refs[i].Index;
            if (mapIdx >= 8u) return 0;
            uint8_t texIdx = pic->RefFrameMapTextureIndex[mapIdx];
            int slot = QcdxAv1FindSlot(st, texIdx);
            if (slot < 0) return 0;
            m->refFrameIdx[i] = (uint8_t)slot;
        }
    }
    if (m->primaryRefFrame >= 8u) return 0;

    int deltaZero = (pic->q_y_dc_delta_q == 0 && pic->q_u_dc_delta_q == 0 &&
                     pic->q_v_dc_delta_q == 0 && pic->q_u_ac_delta_q == 0 &&
                     pic->q_v_ac_delta_q == 0);
    m->codedLossless = 1u;
    for (uint32_t seg = 0u; seg < 8u; seg++) {
        int32_t qidx = (int32_t)pic->q_base_qindex;
        if ((pic->seg_flags & 1u) && (pic->seg_feature_mask[seg] & 1u)) {
            qidx += (int32_t)pic->seg_feature_data[seg][0];
            if (qidx < 0) qidx = 0;
            if (qidx > 255) qidx = 255;
        }
        if (qidx != 0 || !deltaZero) {
            m->codedLossless = 0u;
        }
    }
    m->allLossless = (m->codedLossless && m->frameWidth == m->upscaledWidth) ? 1u : 0u;
    return 1;
}

static __inline void QcdxAv1WriteFrameSize(qcdx_av1_bw_t *bw, const qcdx_av1_frame_meta_t *m) {
    const qcdx_dxva_picparams_av1_t *pic = m->pic;
    if (m->frameSizeOverride) {
        uint32_t maxW = (pic->max_width > 2u) ? pic->max_width : 2u;
        uint32_t maxH = (pic->max_height > 2u) ? pic->max_height : 2u;
        uint32_t wBits = QcdxAv1FloorLog2(maxW - 1u) + 1u;
        uint32_t hBits = QcdxAv1FloorLog2(maxH - 1u) + 1u;
        QcdxAv1BwBits(bw, pic->width - 1u, wBits);
        QcdxAv1BwBits(bw, pic->height - 1u, hBits);
    }
    uint32_t useSuperres = (pic->coding >> 21) & 1u;
    QcdxAv1BwBit(bw, useSuperres);
    if (useSuperres) {
        QcdxAv1BwBits(bw, (uint32_t)(pic->superres_denom - 9u), 3u);
    }
    QcdxAv1BwBit(bw, 0u); /* render_and_frame_size_different = 0 */
}

static __inline int QcdxAv1WriteTileInfo(qcdx_av1_bw_t *bw, qcdx_av1_frame_meta_t *m) {
    const qcdx_dxva_picparams_av1_t *pic = m->pic;
    uint32_t sb128 = pic->coding & 1u;
    uint32_t sbMiShift = sb128 ? 5u : 4u;
    uint32_t sbPxShift = sb128 ? 7u : 6u;
    uint32_t sbCols = (m->miCols + (1u << sbMiShift) - 1u) >> sbMiShift;
    uint32_t sbRows = (m->miRows + (1u << sbMiShift) - 1u) >> sbMiShift;
    uint32_t maxTileWidthSb = 4096u >> sbPxShift;
    uint32_t maxTileAreaSb = 0x900000u >> (sbPxShift * 2u);
    uint32_t minLog2TileCols = QcdxAv1CeilLog2((sbCols + maxTileWidthSb - 1u) / maxTileWidthSb);
    uint32_t maxLog2TileCols = QcdxAv1CeilLog2((sbCols < 64u) ? sbCols : 64u);
    uint32_t maxLog2TileRows = QcdxAv1CeilLog2((sbRows < 64u) ? sbRows : 64u);
    uint32_t minLog2Tiles = QcdxAv1CeilLog2((sbCols * sbRows + maxTileAreaSb - 1u) / maxTileAreaSb);
    if (minLog2Tiles < minLog2TileCols) minLog2Tiles = minLog2TileCols;

    uint32_t tCols = pic->tile_cols;
    uint32_t tRows = pic->tile_rows;
    uint32_t uniform = 0u;
    uint32_t log2Cols = minLog2TileCols;
    uint32_t log2Rows = 0u;

    for (uint32_t lc = minLog2TileCols; lc <= maxLog2TileCols && !uniform; lc++) {
        uint32_t tileW = (sbCols + (1u << lc) - 1u) >> lc;
        uint32_t nCols = (sbCols + tileW - 1u) / tileW;
        if (nCols != tCols) continue;
        int ok = 1;
        for (uint32_t i = 0u; i < tCols; i++) {
            uint32_t expect = (i + 1u < tCols) ? tileW : (sbCols - (tCols - 1u) * tileW);
            if (pic->tile_widths[i] != expect) { ok = 0; break; }
        }
        if (!ok) continue;
        uint32_t minLr = (minLog2Tiles > lc) ? (minLog2Tiles - lc) : 0u;
        for (uint32_t lr = minLr; lr <= maxLog2TileRows; lr++) {
            uint32_t tileH = (sbRows + (1u << lr) - 1u) >> lr;
            uint32_t nRows = (sbRows + tileH - 1u) / tileH;
            if (nRows != tRows) continue;
            int rok = 1;
            for (uint32_t i = 0u; i < tRows; i++) {
                uint32_t expect = (i + 1u < tRows) ? tileH : (sbRows - (tRows - 1u) * tileH);
                if (pic->tile_heights[i] != expect) { rok = 0; break; }
            }
            if (rok) {
                uniform = 1u;
                log2Cols = lc;
                log2Rows = lr;
                break;
            }
        }
    }

    QcdxAv1BwBit(bw, uniform);
    if (uniform) {
        for (uint32_t lc = minLog2TileCols; lc < maxLog2TileCols; lc++) {
            QcdxAv1BwBit(bw, (lc < log2Cols) ? 1u : 0u);
            if (lc >= log2Cols) break;
        }
        uint32_t minLr = (minLog2Tiles > log2Cols) ? (minLog2Tiles - log2Cols) : 0u;
        for (uint32_t lr = minLr; lr < maxLog2TileRows; lr++) {
            QcdxAv1BwBit(bw, (lr < log2Rows) ? 1u : 0u);
            if (lr >= log2Rows) break;
        }
    } else {
        uint32_t widestSb = 0u;
        uint32_t acc = 0u;
        for (uint32_t i = 0u; i < tCols; i++) {
            uint32_t w = pic->tile_widths[i];
            if (w == 0u || acc + w > sbCols) return 0;
            uint32_t maxW = ((sbCols - acc) < maxTileWidthSb) ? (sbCols - acc) : maxTileWidthSb;
            QcdxAv1BwNs(bw, w - 1u, maxW);
            if (w > widestSb) widestSb = w;
            acc += w;
        }
        if (acc != sbCols || widestSb == 0u) return 0;
        uint32_t maxArea = (minLog2Tiles > 0u) ? ((sbCols * sbRows) >> (minLog2Tiles + 1u)) : (sbCols * sbRows);
        uint32_t maxTileHeightSb = maxArea / widestSb;
        if (maxTileHeightSb < 1u) maxTileHeightSb = 1u;
        acc = 0u;
        for (uint32_t i = 0u; i < tRows; i++) {
            uint32_t h = pic->tile_heights[i];
            if (h == 0u || acc + h > sbRows) return 0;
            uint32_t maxH = ((sbRows - acc) < maxTileHeightSb) ? (sbRows - acc) : maxTileHeightSb;
            QcdxAv1BwNs(bw, h - 1u, maxH);
            acc += h;
        }
        if (acc != sbRows) return 0;
        log2Cols = QcdxAv1CeilLog2(tCols);
        log2Rows = QcdxAv1CeilLog2(tRows);
    }

    m->tileColsLog2 = log2Cols;
    m->tileRowsLog2 = log2Rows;
    if (log2Cols > 0u || log2Rows > 0u) {
        QcdxAv1BwBits(bw, pic->tile_context_update_id, log2Cols + log2Rows);
        QcdxAv1BwBits(bw, 3u, 2u); /* tile_size_bytes_minus_1 = 3 (4-byte tile sizes) */
    }
    return 1;
}

static __inline void QcdxAv1WriteGlobalMotion(qcdx_av1_bw_t *bw,
                                              const qcdx_iris_av1_state_t *st,
                                              const qcdx_av1_frame_meta_t *m) {
    if (m->frameIsIntra) return;
    const qcdx_dxva_picparams_av1_t *pic = m->pic;
    int32_t defGm[6];
    QcdxAv1SetDefaultGm(defGm);

    for (uint32_t ref = 0u; ref < 7u; ref++) {
        const int32_t *prevGm = (m->primaryRefFrame == 7u)
                                ? defGm
                                : st->slotGmParams[m->refFrameIdx[m->primaryRefFrame]][ref];
        uint32_t gmType = (pic->frame_refs[ref].wmFlags >> 1) & 3u;
        QcdxAv1BwBit(bw, (gmType != 0u) ? 1u : 0u);
        if (gmType == 0u) continue;
        QcdxAv1BwBit(bw, (gmType == 2u) ? 1u : 0u); /* is_rot_zoom */
        if (gmType != 2u) {
            QcdxAv1BwBit(bw, (gmType == 1u) ? 1u : 0u); /* is_translation */
        }
        if (gmType >= 2u) {
            QcdxAv1BwSignedSubexpWithRef(bw, gmType, 2u, pic->frame_refs[ref].wmmat[2], prevGm[2], m->allowHighPrecisionMv);
            QcdxAv1BwSignedSubexpWithRef(bw, gmType, 3u, pic->frame_refs[ref].wmmat[3], prevGm[3], m->allowHighPrecisionMv);
            if (gmType == 3u) {
                QcdxAv1BwSignedSubexpWithRef(bw, gmType, 4u, pic->frame_refs[ref].wmmat[4], prevGm[4], m->allowHighPrecisionMv);
                QcdxAv1BwSignedSubexpWithRef(bw, gmType, 5u, pic->frame_refs[ref].wmmat[5], prevGm[5], m->allowHighPrecisionMv);
            }
        }
        QcdxAv1BwSignedSubexpWithRef(bw, gmType, 0u, pic->frame_refs[ref].wmmat[0], prevGm[0], m->allowHighPrecisionMv);
        QcdxAv1BwSignedSubexpWithRef(bw, gmType, 1u, pic->frame_refs[ref].wmmat[1], prevGm[1], m->allowHighPrecisionMv);
    }
}

static __inline void QcdxAv1WriteFilmGrain(qcdx_av1_bw_t *bw, const qcdx_av1_frame_meta_t *m) {
    const qcdx_dxva_picparams_av1_t *pic = m->pic;
    if (!((pic->coding >> 11) & 1u)) return;
    if (!(((pic->format >> 2) & 1u) || ((pic->format >> 3) & 1u))) return;

    uint32_t apply = pic->fg_flags & 1u;
    QcdxAv1BwBit(bw, apply);
    if (!apply) return;

    QcdxAv1BwBits(bw, pic->fg_grain_seed, 16u);
    if (m->frameType == 1u) {
        QcdxAv1BwBit(bw, 1u); /* update_grain = 1 */
    }
    QcdxAv1BwBits(bw, pic->fg_num_y_points, 4u);
    for (uint32_t i = 0u; i < pic->fg_num_y_points && i < 14u; i++) {
        QcdxAv1BwBits(bw, pic->fg_scaling_points_y[i][0], 8u);
        QcdxAv1BwBits(bw, pic->fg_scaling_points_y[i][1], 8u);
    }
    uint32_t chromaFromLuma = (pic->fg_flags >> 3) & 1u;
    QcdxAv1BwBit(bw, chromaFromLuma);
    if (!chromaFromLuma) {
        uint32_t subX = (pic->format >> 4) & 1u;
        uint32_t subY = (pic->format >> 5) & 1u;
        if (!(subX && subY && pic->fg_num_y_points == 0u)) {
            QcdxAv1BwBits(bw, pic->fg_num_cb_points, 4u);
            for (uint32_t i = 0u; i < pic->fg_num_cb_points && i < 10u; i++) {
                QcdxAv1BwBits(bw, pic->fg_scaling_points_cb[i][0], 8u);
                QcdxAv1BwBits(bw, pic->fg_scaling_points_cb[i][1], 8u);
            }
            QcdxAv1BwBits(bw, pic->fg_num_cr_points, 4u);
            for (uint32_t i = 0u; i < pic->fg_num_cr_points && i < 10u; i++) {
                QcdxAv1BwBits(bw, pic->fg_scaling_points_cr[i][0], 8u);
                QcdxAv1BwBits(bw, pic->fg_scaling_points_cr[i][1], 8u);
            }
        }
    }
    QcdxAv1BwBits(bw, (pic->fg_flags >> 1) & 3u, 2u); /* grain_scaling_minus_8 */
    uint32_t arLag = (pic->fg_flags >> 4) & 3u;
    QcdxAv1BwBits(bw, arLag, 2u);
    uint32_t numPosLuma = 2u * arLag * (arLag + 1u);
    uint32_t numPosChroma = pic->fg_num_y_points ? (numPosLuma + 1u) : numPosLuma;
    if (pic->fg_num_y_points) {
        for (uint32_t i = 0u; i < numPosLuma && i < 24u; i++) {
            QcdxAv1BwBits(bw, pic->fg_ar_coeffs_y[i], 8u);
        }
    }
    if (chromaFromLuma || pic->fg_num_cb_points) {
        for (uint32_t i = 0u; i < numPosChroma && i < 25u; i++) {
            QcdxAv1BwBits(bw, pic->fg_ar_coeffs_cb[i], 8u);
        }
    }
    if (chromaFromLuma || pic->fg_num_cr_points) {
        for (uint32_t i = 0u; i < numPosChroma && i < 25u; i++) {
            QcdxAv1BwBits(bw, pic->fg_ar_coeffs_cr[i], 8u);
        }
    }
    QcdxAv1BwBits(bw, (pic->fg_flags >> 6) & 3u, 2u); /* ar_coeff_shift_minus_6 */
    QcdxAv1BwBits(bw, (pic->fg_flags >> 8) & 3u, 2u); /* grain_scale_shift */
    if (pic->fg_num_cb_points) {
        QcdxAv1BwBits(bw, pic->fg_cb_mult, 8u);
        QcdxAv1BwBits(bw, pic->fg_cb_luma_mult, 8u);
        QcdxAv1BwBits(bw, (uint32_t)pic->fg_cb_offset & 0x1FFu, 9u);
    }
    if (pic->fg_num_cr_points) {
        QcdxAv1BwBits(bw, pic->fg_cr_mult, 8u);
        QcdxAv1BwBits(bw, pic->fg_cr_luma_mult, 8u);
        QcdxAv1BwBits(bw, (uint32_t)pic->fg_cr_offset & 0x1FFu, 9u);
    }
    QcdxAv1BwBit(bw, (pic->fg_flags >> 10) & 1u); /* overlap_flag */
    QcdxAv1BwBit(bw, (pic->fg_flags >> 11) & 1u); /* clip_to_restricted_range */
}

static __inline uint32_t QcdxAv1WriteUncompressedHeader(const qcdx_iris_av1_state_t *st,
                                                        qcdx_av1_frame_meta_t *m,
                                                        uint8_t *outBuf, uint32_t outCap) {
    static const uint8_t kSegBits[8] = { 8u, 6u, 6u, 6u, 6u, 3u, 0u, 0u };
    static const uint8_t kSegSign[8] = { 1u, 1u, 1u, 1u, 1u, 0u, 0u, 0u };
    static const uint8_t kLrRemap[4] = { 0u, 2u, 3u, 1u };

    const qcdx_dxva_picparams_av1_t *pic = m->pic;
    qcdx_av1_bw_t bw;
    QcdxAv1BwInit(&bw, outBuf, outCap);

    QcdxAv1BwBit(&bw, 0u);                            /* show_existing_frame = 0 */
    QcdxAv1BwBits(&bw, m->frameType, 2u);
    uint32_t showFrame = (pic->format >> 2) & 1u;
    QcdxAv1BwBit(&bw, showFrame);
    if (!showFrame) {
        QcdxAv1BwBit(&bw, (pic->format >> 3) & 1u);   /* showable_frame */
    }
    if (!m->errorResilient) {
        QcdxAv1BwBit(&bw, 0u);                        /* error_resilient_mode = 0 */
    }
    QcdxAv1BwBit(&bw, (pic->coding >> 17) & 1u);      /* disable_cdf_update */
    uint32_t sct = (pic->coding >> 7) & 1u;
    QcdxAv1BwBit(&bw, sct);                           /* allow_screen_content_tools */
    if (sct) {
        QcdxAv1BwBit(&bw, m->forceIntegerMv);         /* force_integer_mv */
    }
    if (m->frameType != 3u) {
        QcdxAv1BwBit(&bw, m->frameSizeOverride);      /* frame_size_override_flag */
    }
    if (m->orderHintBits) {
        QcdxAv1BwBits(&bw, pic->order_hint, m->orderHintBits);
    }
    if (!m->frameIsIntra && !m->errorResilient) {
        QcdxAv1BwBits(&bw, m->primaryRefFrame, 3u);
    }
    if (!(m->frameType == 3u || (m->frameType == 0u && showFrame))) {
        QcdxAv1BwBits(&bw, m->refreshFrameFlags, 8u);
    }
    if ((!m->frameIsIntra || m->refreshFrameFlags != 0xFFu) && m->errorResilient && m->orderHintBits) {
        for (uint32_t i = 0u; i < 8u; i++) {
            QcdxAv1BwBits(&bw, st->slotOrderHint[i], m->orderHintBits);
        }
    }
    if (m->frameIsIntra) {
        QcdxAv1WriteFrameSize(&bw, m);
        if (sct && m->upscaledWidth == m->frameWidth) {
            QcdxAv1BwBit(&bw, (pic->coding >> 12) & 1u); /* allow_intrabc */
        }
    } else {
        if (m->orderHintBits) {
            QcdxAv1BwBit(&bw, 0u);                    /* frame_refs_short_signaling = 0 */
        }
        for (uint32_t i = 0u; i < 7u; i++) {
            QcdxAv1BwBits(&bw, m->refFrameIdx[i], 3u);
        }
        if (m->frameSizeOverride && !m->errorResilient) {
            for (uint32_t i = 0u; i < 7u; i++) {
                QcdxAv1BwBit(&bw, 0u);                /* found_ref = 0 */
            }
        }
        QcdxAv1WriteFrameSize(&bw, m);
        if (!m->forceIntegerMv) {
            QcdxAv1BwBit(&bw, (pic->coding >> 13) & 1u); /* allow_high_precision_mv */
        }
        QcdxAv1BwBit(&bw, (pic->interp_filter == 4u) ? 1u : 0u);
        if (pic->interp_filter != 4u) {
            QcdxAv1BwBits(&bw, pic->interp_filter, 2u);
        }
        QcdxAv1BwBit(&bw, (pic->coding >> 14) & 1u);  /* is_motion_mode_switchable */
        if (!m->errorResilient && ((pic->coding >> 25) & 1u)) {
            QcdxAv1BwBit(&bw, (pic->coding >> 24) & 1u); /* use_ref_frame_mvs */
        }
    }
    if (!((pic->coding >> 17) & 1u)) {
        QcdxAv1BwBit(&bw, (pic->coding >> 16) & 1u);  /* disable_frame_end_update_cdf */
    }

    if (!QcdxAv1WriteTileInfo(&bw, m)) return 0u;

    /* quantization_params */
    uint32_t diffUvDelta = (pic->q_u_dc_delta_q != pic->q_v_dc_delta_q ||
                            pic->q_u_ac_delta_q != pic->q_v_ac_delta_q) ? 1u : 0u;
    QcdxAv1BwBits(&bw, pic->q_base_qindex, 8u);
    QcdxAv1BwBit(&bw, pic->q_y_dc_delta_q ? 1u : 0u);
    if (pic->q_y_dc_delta_q) QcdxAv1BwBits(&bw, (uint32_t)pic->q_y_dc_delta_q & 0x7Fu, 7u);
    if (m->numPlanes > 1u) {
        QcdxAv1BwBit(&bw, diffUvDelta);
        QcdxAv1BwBit(&bw, pic->q_u_dc_delta_q ? 1u : 0u);
        if (pic->q_u_dc_delta_q) QcdxAv1BwBits(&bw, (uint32_t)pic->q_u_dc_delta_q & 0x7Fu, 7u);
        QcdxAv1BwBit(&bw, pic->q_u_ac_delta_q ? 1u : 0u);
        if (pic->q_u_ac_delta_q) QcdxAv1BwBits(&bw, (uint32_t)pic->q_u_ac_delta_q & 0x7Fu, 7u);
        if (diffUvDelta) {
            QcdxAv1BwBit(&bw, pic->q_v_dc_delta_q ? 1u : 0u);
            if (pic->q_v_dc_delta_q) QcdxAv1BwBits(&bw, (uint32_t)pic->q_v_dc_delta_q & 0x7Fu, 7u);
            QcdxAv1BwBit(&bw, pic->q_v_ac_delta_q ? 1u : 0u);
            if (pic->q_v_ac_delta_q) QcdxAv1BwBits(&bw, (uint32_t)pic->q_v_ac_delta_q & 0x7Fu, 7u);
        }
    }
    uint32_t usingQmatrix = (pic->q_qm_y != 0xFFu) ? 1u : 0u;
    QcdxAv1BwBit(&bw, usingQmatrix);
    if (usingQmatrix) {
        QcdxAv1BwBits(&bw, pic->q_qm_y, 4u);
        QcdxAv1BwBits(&bw, pic->q_qm_u, 4u);
        QcdxAv1BwBits(&bw, pic->q_qm_v, 4u);
    }

    /* segmentation_params */
    uint32_t segEn = pic->seg_flags & 1u;
    QcdxAv1BwBit(&bw, segEn);
    if (segEn) {
        if (m->primaryRefFrame != 7u) {
            uint32_t updMap = (pic->seg_flags >> 1) & 1u;
            QcdxAv1BwBit(&bw, updMap);
            if (updMap) {
                QcdxAv1BwBit(&bw, (pic->seg_flags >> 3) & 1u); /* temporal_update */
            }
            QcdxAv1BwBit(&bw, 1u); /* segmentation_update_data = 1 */
        }
        for (uint32_t i = 0u; i < 8u; i++) {
            for (uint32_t j = 0u; j < 8u; j++) {
                uint32_t en = (pic->seg_feature_mask[i] >> j) & 1u;
                QcdxAv1BwBit(&bw, en);
                if (en && kSegBits[j]) {
                    uint32_t bits = kSegBits[j] + (kSegSign[j] ? 1u : 0u);
                    uint32_t mask = (1u << bits) - 1u;
                    QcdxAv1BwBits(&bw, (uint32_t)(int32_t)pic->seg_feature_data[i][j] & mask, bits);
                }
            }
        }
    }

    /* delta_q_params + delta_lf_params */
    if (pic->q_base_qindex > 0u) {
        QcdxAv1BwBit(&bw, pic->q_flags & 1u);
    }
    if (pic->q_flags & 1u) {
        QcdxAv1BwBits(&bw, (pic->q_flags >> 1) & 3u, 2u);
        if (!((pic->coding >> 12) & 1u)) {
            QcdxAv1BwBit(&bw, (pic->lf_flags >> 3) & 1u); /* delta_lf_present */
        }
        if ((pic->lf_flags >> 3) & 1u) {
            QcdxAv1BwBits(&bw, pic->lf_delta_lf_res, 2u);
            QcdxAv1BwBit(&bw, (pic->lf_flags >> 2) & 1u); /* delta_lf_multi */
        }
    }

    /* loop_filter_params */
    if (!m->codedLossless && !((pic->coding >> 12) & 1u)) {
        QcdxAv1BwBits(&bw, pic->lf_filter_level[0], 6u);
        QcdxAv1BwBits(&bw, pic->lf_filter_level[1], 6u);
        if (m->numPlanes > 1u && (pic->lf_filter_level[0] || pic->lf_filter_level[1])) {
            QcdxAv1BwBits(&bw, pic->lf_filter_level_u, 6u);
            QcdxAv1BwBits(&bw, pic->lf_filter_level_v, 6u);
        }
        QcdxAv1BwBits(&bw, pic->lf_sharpness_level, 3u);
        uint32_t lfDeltaEn = pic->lf_flags & 1u;
        QcdxAv1BwBit(&bw, lfDeltaEn);
        if (lfDeltaEn) {
            QcdxAv1BwBit(&bw, 1u); /* loop_filter_delta_update = 1 */
            for (uint32_t i = 0u; i < 8u; i++) {
                QcdxAv1BwBit(&bw, 1u);
                QcdxAv1BwBits(&bw, (uint32_t)(int32_t)pic->lf_ref_deltas[i] & 0x7Fu, 7u);
            }
            for (uint32_t i = 0u; i < 2u; i++) {
                QcdxAv1BwBit(&bw, 1u);
                QcdxAv1BwBits(&bw, (uint32_t)(int32_t)pic->lf_mode_deltas[i] & 0x7Fu, 7u);
            }
        }
    }

    /* cdef_params */
    if (!m->codedLossless && !((pic->coding >> 12) & 1u) && ((pic->coding >> 9) & 1u)) {
        QcdxAv1BwBits(&bw, pic->cdef_flags & 3u, 2u);
        uint32_t cdefBits = (pic->cdef_flags >> 2) & 3u;
        QcdxAv1BwBits(&bw, cdefBits, 2u);
        uint32_t nCdef = 1u << cdefBits;
        for (uint32_t i = 0u; i < nCdef; i++) {
            QcdxAv1BwBits(&bw, pic->cdef_y_strengths[i] & 0x3Fu, 4u);
            QcdxAv1BwBits(&bw, pic->cdef_y_strengths[i] >> 6, 2u);
            if (m->numPlanes > 1u) {
                QcdxAv1BwBits(&bw, pic->cdef_uv_strengths[i] & 0x3Fu, 4u);
                QcdxAv1BwBits(&bw, pic->cdef_uv_strengths[i] >> 6, 2u);
            }
        }
    }

    /* lr_params */
    if (!m->allLossless && !((pic->coding >> 12) & 1u) && ((pic->coding >> 10) & 1u)) {
        uint32_t usesLr = 0u;
        uint32_t usesChromaLr = 0u;
        for (uint32_t p = 0u; p < m->numPlanes; p++) {
            uint32_t t = pic->lf_frame_restoration_type[p] & 3u;
            QcdxAv1BwBits(&bw, kLrRemap[t], 2u);
            if (t != 0u) {
                usesLr = 1u;
                if (p > 0u) usesChromaLr = 1u;
            }
        }
        if (usesLr) {
            uint32_t unitShift = (uint32_t)(pic->lf_log2_restoration_unit_size[0] - 6u);
            if (pic->coding & 1u) {
                QcdxAv1BwBit(&bw, (unitShift > 1u) ? 1u : 0u);
            } else {
                QcdxAv1BwBit(&bw, (unitShift > 0u) ? 1u : 0u);
                if (unitShift > 0u) {
                    QcdxAv1BwBit(&bw, (unitShift > 1u) ? 1u : 0u);
                }
            }
            uint32_t subX = (pic->format >> 4) & 1u;
            uint32_t subY = (pic->format >> 5) & 1u;
            if (subX && subY && usesChromaLr) {
                QcdxAv1BwBit(&bw, (pic->lf_log2_restoration_unit_size[0] !=
                                   pic->lf_log2_restoration_unit_size[1]) ? 1u : 0u);
            }
        }
    }

    /* tx_mode */
    if (!m->codedLossless) {
        QcdxAv1BwBit(&bw, (((pic->coding >> 22) & 3u) == 2u) ? 1u : 0u);
    }

    /* frame_reference_mode */
    if (!m->frameIsIntra) {
        QcdxAv1BwBit(&bw, (pic->coding >> 18) & 1u);
    }

    /* skip_mode_params */
    if (!m->frameIsIntra && ((pic->coding >> 18) & 1u) && m->orderHintBits) {
        int fwdIdx = -1, bwdIdx = -1;
        uint32_t fwdHint = 0u, bwdHint = 0u;
        for (uint32_t i = 0u; i < 7u; i++) {
            uint32_t rh = st->slotOrderHint[m->refFrameIdx[i]];
            int32_t d = QcdxAv1RelativeDist(m->orderHintBits, rh, pic->order_hint);
            if (d < 0) {
                if (fwdIdx < 0 || QcdxAv1RelativeDist(m->orderHintBits, rh, fwdHint) > 0) {
                    fwdIdx = (int)i;
                    fwdHint = rh;
                }
            } else if (d > 0) {
                if (bwdIdx < 0 || QcdxAv1RelativeDist(m->orderHintBits, rh, bwdHint) < 0) {
                    bwdIdx = (int)i;
                    bwdHint = rh;
                }
            }
        }
        int skipAllowed = 0;
        if (fwdIdx >= 0 && bwdIdx >= 0) {
            skipAllowed = 1;
        } else if (fwdIdx >= 0) {
            int secondIdx = -1;
            uint32_t secondHint = 0u;
            for (uint32_t i = 0u; i < 7u; i++) {
                uint32_t rh = st->slotOrderHint[m->refFrameIdx[i]];
                if (QcdxAv1RelativeDist(m->orderHintBits, rh, fwdHint) < 0) {
                    if (secondIdx < 0 || QcdxAv1RelativeDist(m->orderHintBits, rh, secondHint) > 0) {
                        secondIdx = (int)i;
                        secondHint = rh;
                    }
                }
            }
            if (secondIdx >= 0) skipAllowed = 1;
        }
        if (skipAllowed) {
            QcdxAv1BwBit(&bw, (pic->coding >> 19) & 1u); /* skip_mode_present */
        }
    }

    /* allow_warped_motion */
    if (!m->frameIsIntra && !m->errorResilient) {
        QcdxAv1BwBit(&bw, (pic->coding >> 4) & 1u);
    }

    /* reduced_tx_set */
    QcdxAv1BwBit(&bw, (pic->coding >> 20) & 1u);

    QcdxAv1WriteGlobalMotion(&bw, st, m);
    QcdxAv1WriteFilmGrain(&bw, m);
    QcdxAv1BwByteAlignZero(&bw);
    return QcdxAv1BwBytes(&bw);
}

static __inline void QcdxAv1UpdateRefSlots(qcdx_iris_av1_state_t *st, const qcdx_av1_frame_meta_t *m) {
    const qcdx_dxva_picparams_av1_t *pic = m->pic;
    int32_t curGm[7][6];
    for (uint32_t r = 0u; r < 7u; r++) {
        uint32_t gmType = (!m->frameIsIntra) ? ((pic->frame_refs[r].wmFlags >> 1) & 3u) : 0u;
        if (gmType == 0u) {
            QcdxAv1SetDefaultGm(curGm[r]);
        } else {
            __builtin_memcpy(curGm[r], pic->frame_refs[r].wmmat, sizeof(curGm[r]));
            if (gmType == 2u) {
                curGm[r][4] = -curGm[r][3];
                curGm[r][5] =  curGm[r][2];
            }
        }
    }
    for (uint32_t s = 0u; s < 8u; s++) {
        if (m->refreshFrameFlags & (1u << s)) {
            st->slotTexIdx[s] = pic->CurrPicTextureIndex;
            st->slotOrderHint[s] = pic->order_hint;
            __builtin_memcpy(st->slotGmParams[s], curGm, sizeof(curGm));
        }
    }
}

/* Top-level Pure-C17 DXVA AV1 -> OBU bitstream synthesizer matching vpufix16 FN_229e90.
 * mode:
 *   0 = preserve pic->format show_frame & showable_frame
 *   1 = force show_frame=1, showable_frame=0 (non-keyframe visible decode / deferred pass 1)
 *   2 = force show_frame=0, showable_frame=0 (deferred pass 2 DPB-only refresh)
 * Returns total synthesized bytes written into outBuf, or 0 on error.
 * Sets *outNeedsDualFbd = 1 if a show_existing_frame OBU was appended for a
 * hidden show_frame==0 && showable_frame==1 frame (vpufix16 Patch 25d). */
static __inline uint32_t QcdxIrisAv1SynthFrameModePure(qcdx_iris_av1_state_t *st,
                                                       const qcdx_dxva_picparams_av1_t *pic,
                                                       uint8_t refreshFlags,
                                                       uint32_t mode,
                                                       const qcdx_dxva_tile_av1_t *tiles,
                                                       uint32_t numTiles,
                                                       const uint8_t *rawBs,
                                                       uint32_t rawBsSize,
                                                       uint8_t *outBuf,
                                                       uint32_t outCap,
                                                       uint8_t *outShowFrame,
                                                       uint8_t *outNeedsDualFbd) {
    if (outShowFrame) *outShowFrame = 0u;
    if (outNeedsDualFbd) *outNeedsDualFbd = 0u;
    if (!st || !pic || !tiles || !rawBs || !outBuf || outCap < 32u) return 0u;
    if (!QcdxAv1ValidatePicParams(pic)) return 0u;
    if (numTiles == 0u || numTiles != (uint32_t)pic->tile_cols * (uint32_t)pic->tile_rows) return 0u;

    /* vpufix16 FN_229e90 @ 0x229F1C..0x229F64: mode=1/2 overrides show_frame & showable_frame */
    if (mode != 0u && (pic->format & 3u) != 0u) {
        __builtin_memcpy(&st->scratchPic, pic, sizeof(st->scratchPic));
        uint8_t fmt = (uint8_t)(st->scratchPic.format & 0xF3u); /* clear bit2 (show) & bit3 (showable) */
        if (mode == 1u) fmt |= 0x04u;
        st->scratchPic.format = fmt;
        pic = &st->scratchPic;
    }

    /* Reset order_hint slots on visible keyframe */
    if ((pic->format & 3u) == 0u && ((pic->format >> 2) & 1u)) {
        __builtin_memset(st->slotOrderHint, 0, sizeof(st->slotOrderHint));
    }

    qcdx_av1_frame_meta_t meta;
    if (!QcdxAv1PrepareFrameMeta(st, pic, refreshFlags, &meta)) return 0u;

    uint64_t tilePayloadBytes = 0ULL;
    for (uint32_t i = 0u; i < numTiles; i++) {
        uint32_t off = tiles[i].DataOffset;
        uint32_t sz  = tiles[i].DataSize;
        if (off > rawBsSize || sz == 0u || sz > rawBsSize - off) return 0u;
        tilePayloadBytes += (uint64_t)sz + ((i + 1u < numTiles) ? 4ULL : 0ULL);
    }

    /* 1. OBU_TEMPORAL_DELIMITER (0x12, 0x00) */
    outBuf[0] = 0x12u;
    outBuf[1] = 0x00u;
    uint32_t pos = 2u;

    /* 2. OBU_SEQUENCE_HEADER (on keyframe or whenever sequence header changed) */
    uint8_t seqHdr[64];
    uint32_t seqLen = QcdxAv1WriteSeqHeader(pic, seqHdr, sizeof(seqHdr));
    if (!seqLen) return 0u;

    int emitSeq = ((pic->format & 3u) == 0u) || !st->hasSeqHdr || (seqLen != st->lastSeqHdrLen);
    if (!emitSeq) {
        for (uint32_t i = 0u; i < seqLen; i++) {
            if (seqHdr[i] != st->lastSeqHdr[i]) { emitSeq = 1; break; }
        }
    }
    if (emitSeq) {
        pos = QcdxAv1AppendObu(outBuf, outCap, pos, 1u, seqHdr, seqLen);
        if (!pos) return 0u;
        __builtin_memcpy(st->lastSeqHdr, seqHdr, seqLen);
        st->lastSeqHdrLen = seqLen;
        st->hasSeqHdr = 1u;
    }

    /* 3. OBU_FRAME (type=6): uncompressed header + tile_group_obu payload */
    uint8_t frameHdr[1024];
    uint32_t fhLen = QcdxAv1WriteUncompressedHeader(st, &meta, frameHdr, sizeof(frameHdr) - 1u);
    if (!fhLen) return 0u;
    if (numTiles > 1u) {
        frameHdr[fhLen++] = 0x00u; /* tile_start_and_end_present_flag = 0 (byte-aligned) */
    }

    uint64_t obuFramePayload = (uint64_t)fhLen + tilePayloadBytes;
    if (obuFramePayload > (uint64_t)outCap) return 0u;

    uint32_t fhObuHdrLen = QcdxAv1WriteObuHeader(outBuf + pos, outCap - pos, 6u, (uint32_t)obuFramePayload);
    if (!fhObuHdrLen || (uint64_t)pos + fhObuHdrLen + obuFramePayload > (uint64_t)outCap) return 0u;
    pos += fhObuHdrLen;

    __builtin_memcpy(outBuf + pos, frameHdr, fhLen);
    pos += fhLen;

    for (uint32_t i = 0u; i < numTiles; i++) {
        uint32_t sz = tiles[i].DataSize;
        if (i + 1u < numTiles) {
            uint32_t szMinus1 = sz - 1u;
            outBuf[pos + 0u] = (uint8_t)(szMinus1 & 0xFFu);
            outBuf[pos + 1u] = (uint8_t)((szMinus1 >> 8) & 0xFFu);
            outBuf[pos + 2u] = (uint8_t)((szMinus1 >> 16) & 0xFFu);
            outBuf[pos + 3u] = (uint8_t)((szMinus1 >> 24) & 0xFFu);
            pos += 4u;
        }
        __builtin_memcpy(outBuf + pos, rawBs + tiles[i].DataOffset, sz);
        pos += sz;
    }

    /* 4. Update AV1 reference slots */
    QcdxAv1UpdateRefSlots(st, &meta);

    /* 5. Hidden show_frame==0 && showable_frame==1 on inter/intra-only/switch frames (vpufix16 Patch 25d):
     *    append 1-byte OBU_FRAME_HEADER with show_existing_frame=1 to trigger output */
    uint8_t showFrame = (uint8_t)((pic->format >> 2) & 1u);
    uint8_t showable  = (uint8_t)((pic->format >> 3) & 1u);
    uint8_t dualFbd = 0u;
    if (!showFrame && showable && meta.frameType != 0u && meta.refreshFrameFlags != 0u) {
        uint32_t showSlot = 0u;
        while (showSlot < 7u && !(meta.refreshFrameFlags & (1u << showSlot))) {
            showSlot++;
        }
        uint8_t showExistingByte = (uint8_t)(0x88u | ((showSlot & 7u) << 4));
        pos = QcdxAv1AppendObu(outBuf, outCap, pos, 3u, &showExistingByte, 1u);
        if (!pos) return 0u;
        dualFbd = 1u;
    }

    if (outShowFrame) *outShowFrame = (uint8_t)((showFrame || dualFbd) ? 1u : 0u);
    if (outNeedsDualFbd) *outNeedsDualFbd = dualFbd;
    return pos;
}

/* Convenience wrapper for legacy single-pass callers & unit tests */
static __inline uint32_t QcdxIrisAv1SynthFramePure(qcdx_iris_av1_state_t *st,
                                                   const qcdx_dxva_picparams_av1_t *pic,
                                                   const qcdx_dxva_tile_av1_t *tiles,
                                                   uint32_t numTiles,
                                                   const uint8_t *rawBs,
                                                   uint32_t rawBsSize,
                                                   uint8_t *outBuf,
                                                   uint32_t outCap,
                                                   uint8_t *outShowFrame,
                                                   uint8_t *outNeedsDualFbd) {
    if (!st || !pic) return 0u;
    uint8_t refreshFlags = 0xFFu;
    if (!QcdxAv1ComputeRefreshFlags(st, pic, &refreshFlags)) return 0u;
    return QcdxIrisAv1SynthFrameModePure(st, pic, refreshFlags, 0u, tiles, numTiles,
                                         rawBs, rawBsSize, outBuf, outCap,
                                         outShowFrame, outNeedsDualFbd);
}

#endif /* QCDX_IRIS_AV1_SYNTH_H */

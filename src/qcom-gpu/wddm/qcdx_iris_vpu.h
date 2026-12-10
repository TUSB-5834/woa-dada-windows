/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * SM8750 Iris VPU35 (Gen3.5, 4-pipe) Hardware Video Decode/Encode & HFI Gen2 Core.
 */
#ifndef QCDX_IRIS_VPU_H
#define QCDX_IRIS_VPU_H

#include "qcdx_abi.h"

/* =========================================================================
 * Shared Pure-C17 KMD Helpers (compiled identically into qcdxkm8750.sys
 * and host C17 regression suite tools/qcdx_iris_vpu_test.c)
 * ========================================================================= */

#define QCDX_IRIS_MAX_NODES         8u
#define QCDX_IRIS_MAX_SESSIONS      16u
#define QCDX_IRIS_MAX_EVENTS        32u
#define QCDX_IRIS_MAX_BATCH_CMDS    64u

/* Portable DXGK_ENGINE_TYPE values (matching wddm d3dkmddi.h) */
#define QCDX_ENGINE_TYPE_OTHER              0u
#define QCDX_ENGINE_TYPE_3D                 1u
#define QCDX_ENGINE_TYPE_VIDEO_DECODE       2u
#define QCDX_ENGINE_TYPE_VIDEO_ENCODE       3u
#define QCDX_ENGINE_TYPE_VIDEO_PROCESSING   4u
#define QCDX_ENGINE_TYPE_COPY               6u

/* HFI Gen2 buffer type constants (matching iris_hfi_gen2_defines.h) */
#define IRIS_HFI_BUF_BIN                    1u  /* HFI_BUFFER_BITSTREAM (input) */
#define IRIS_HFI_BUF_RAW                    2u  /* HFI_BUFFER_RAW (output) */
#define IRIS_HFI_BUF_RAW_OPB                3u  /* HFI_BUFFER_METADATA */
#define IRIS_HFI_BUF_DPB                    6u  /* HFI_BUFFER_DPB */
#define IRIS_HFI_BUF_SCRATCH                7u  /* HFI_BUFFER_BIN (internal bitstream scratch) */
#define IRIS_HFI_BUF_LINE                   8u  /* HFI_BUFFER_LINE */
#define IRIS_HFI_BUF_ARP                    9u  /* HFI_BUFFER_ARP */
#define IRIS_HFI_BUF_SCRATCH_1              10u /* HFI_BUFFER_COMV (0xA) */
#define IRIS_HFI_BUF_PERSIST_1              11u /* HFI_BUFFER_NON_COMV (0xB) */
#define IRIS_HFI_BUF_PERSIST                12u /* HFI_BUFFER_PERSIST (0xC) */
#define IRIS_HFI_BUF_SCRATCH_2              13u /* HFI_BUFFER_VPSS (0xD) */

static __inline void QcdxIrisPureZero(void *dst, size_t bytes) {
    uint8_t *p = (uint8_t *)dst;
    for (size_t i = 0; i < bytes; i++) p[i] = 0u;
}

static __inline void QcdxIrisPureCopy(void *dst, const void *src, size_t bytes) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    for (size_t i = 0; i < bytes; i++) d[i] = s[i];
}

static __inline uint32_t QcdxIrisReadU32(const uint8_t *p) {
    uint32_t v = 0u;
    QcdxIrisPureCopy(&v, p, sizeof(v));
    return v;
}

static __inline uint16_t QcdxIrisReadU16(const uint8_t *p) {
    uint16_t v = 0u;
    QcdxIrisPureCopy(&v, p, sizeof(v));
    return v;
}

static __inline uint32_t QcdxIrisClampDim(uint32_t val, uint32_t defVal, uint32_t minVal, uint32_t maxVal) {
    if (val == 0u) return defVal;
    if (val < minVal) return minVal;
    if (val > maxVal) return maxVal;
    return val;
}

static __inline int QcdxIrisValidDimensionsPure(uint32_t width, uint32_t height) {
    if (width > DX_VED_MAX_WIDTH || height > DX_VED_MAX_HEIGHT) return 0;
    return 1;
}

static __inline int QcdxIrisDmaWindowValidPure(uint64_t phys, uint64_t bytes) {
    if (bytes == 0ULL || bytes > (IRIS_DMA_WINDOW_END - IRIS_DMA_WINDOW_BASE)) return 0;
    if (phys < IRIS_DMA_WINDOW_BASE || phys >= IRIS_DMA_WINDOW_END) return 0;
    if (bytes > (IRIS_DMA_WINDOW_END - phys)) return 0;
    return 1;
}

static __inline uint32_t QcdxIrisGetActiveNodesPure(uint32_t enableIrisVpu, uint32_t enableMultiNode) {
    if (enableIrisVpu >= 2u) return 8u;
    if (enableMultiNode != 0u) return 5u;
    return 2u;
}

static __inline uint32_t QcdxIrisGetPagingNodePure(uint32_t enableIrisVpu) {
    /*
     * Keep WDDM System Paging on Node 1 (ContextSchedulingSupported = 0,
     * activeEngineMask bit 1 = 0) even when EnableIrisVpu >= 2. Node 0 has
     * WDDM 3.2 HwSched (ContextSchedulingSupported = 1), so sharing Paging on
     * Node 0 routes paging buffers into SubmitCommandToHwQueue instead of the
     * proven SubmitCommandVirtual paging path.
     */
    (void)enableIrisVpu;
    return 1u;
}

static __inline int QcdxIrisGetNodeMetaPure(uint32_t enableIrisVpu, uint32_t enableMultiNode,
                                            uint32_t node, uint32_t *outEngineType,
                                            uint32_t *outSupportsCtxSched, const char **outName) {
    uint32_t active = QcdxIrisGetActiveNodesPure(enableIrisVpu, enableMultiNode);
    if (node >= active) return 0;

    if (enableIrisVpu >= 2u) {
        static const uint32_t kTypes[8] = {
            QCDX_ENGINE_TYPE_3D,
            QCDX_ENGINE_TYPE_OTHER,
            QCDX_ENGINE_TYPE_OTHER,
            QCDX_ENGINE_TYPE_VIDEO_DECODE,
            QCDX_ENGINE_TYPE_OTHER,
            QCDX_ENGINE_TYPE_OTHER,
            QCDX_ENGINE_TYPE_VIDEO_ENCODE,
            QCDX_ENGINE_TYPE_OTHER
        };
        static const uint32_t kCtxSched[8] = { 1u, 0u, 0u, 0u, 1u, 0u, 0u, 0u };
        static const char *const kNames[8] = {
            "3D Core", "Paging", "HW Rotator", "Video Engine 1",
            "Compute", "Decryption", "Video Engine 2", "Video Engine 3"
        };
        if (outEngineType) *outEngineType = kTypes[node];
        if (outSupportsCtxSched) *outSupportsCtxSched = kCtxSched[node];
        if (outName) *outName = kNames[node];
        return 1;
    }

    if (enableMultiNode != 0u) {
        static const uint32_t kTypes[5] = {
            QCDX_ENGINE_TYPE_3D,
            QCDX_ENGINE_TYPE_OTHER,
            QCDX_ENGINE_TYPE_COPY,
            QCDX_ENGINE_TYPE_VIDEO_PROCESSING,
            QCDX_ENGINE_TYPE_OTHER
        };
        static const uint32_t kCtxSched[5] = { 1u, 0u, 0u, 1u, 1u };
        static const char *const kNames[5] = {
            "Adreno 830 3D", "Paging", "Copy", "Video Processing", "Compute"
        };
        if (outEngineType) *outEngineType = kTypes[node];
        if (outSupportsCtxSched) *outSupportsCtxSched = kCtxSched[node];
        if (outName) *outName = kNames[node];
        return 1;
    }

    if (outEngineType) *outEngineType = (node == 0u) ? QCDX_ENGINE_TYPE_3D : QCDX_ENGINE_TYPE_OTHER;
    if (outSupportsCtxSched) *outSupportsCtxSched = (node == 0u) ? 1u : 0u;
    if (outName) *outName = (node == 0u) ? "Qualcomm Adreno 830" : "Qualcomm Adreno 830 Paging";
    return 1;
}

static __inline void QcdxIrisPopulateVideoInfoPure(qct_video_info2_t *out) {
    if (!out) return;
    QcdxIrisPureZero(out, sizeof(*out));

    out->version = 1u;
    out->hwVersion = QCT_VID_HW_VERSION_IRIS_VPU35; /* 0x80100000 */
    out->decCodecMask = QCT_VID_DEC_H264 |
                        QCT_VID_DEC_HEVC_MAIN |
                        QCT_VID_DEC_HEVC_MAIN10 |
                        QCT_VID_DEC_VP8 |
                        QCT_VID_DEC_VP9_8BIT |
                        QCT_VID_DEC_VP9_10BIT |
                        QCT_VID_DEC_AV1_PROFILE0;
    out->decColorMask = QCT_VID_COLOR_NV12 |
                        QCT_VID_COLOR_NV12_UBWC |
                        QCT_VID_COLOR_P010 |
                        QCT_VID_COLOR_TP10_UBWC;
    /* vpu35_4v.mbn supports H.264 and HEVC encode only (no AV1 encode) */
    out->encCodecMask = QCT_VID_ENC_H264 | QCT_VID_ENC_HEVC;
    out->encColorMask = QCT_VID_COLOR_NV12 | QCT_VID_COLOR_P010;

    static const qct_video_common_caps_t kDecCaps8K = {
        0x200u, 0x200u, 4u, 4u, 240u, 1036800u, 0x100u, 4u, 0u
    };
    static const qct_video_common_caps_t kEncCaps8K = {
        0x200u, 0x200u, 6u, 6u, 240u, 979200u, 0x100u, 6u, 0u
    };
    static const qct_video_common_caps_t kVp8DecCaps = {
        0x100u, 0x100u, 4u, 4u, 120u, 489600u, 0x100u, 4u, 0u
    };

    out->h264_decCaps = kDecCaps8K;
    out->h264_encCaps = kEncCaps8K;
    out->hevc_decCaps = kDecCaps8K;
    out->hevc_encCaps = kEncCaps8K;
    out->vp8_decCaps  = kVp8DecCaps;
    out->vp9_decCaps  = kDecCaps8K;
    out->av1_decCaps  = kDecCaps8K;

    {
        const uint32_t ext0 = 0x00020202u;
        const uint32_t ext1 = 0x00180005u;
        const uint32_t ext2 = 0x00000168u;
        QcdxIrisPureCopy(out->h264_encExtCaps + 0, &ext0, 4u);
        QcdxIrisPureCopy(out->h264_encExtCaps + 4, &ext1, 4u);
        QcdxIrisPureCopy(out->h264_encExtCaps + 8, &ext2, 4u);

        const uint32_t hevcDec0 = 0x0000000Bu;
        const uint32_t hevcDec1 = 0x00000003u;
        const uint32_t hevcDec2 = 0x00002000u;
        const uint32_t hevcDec3 = 0x00140000u;
        QcdxIrisPureCopy(out->hevc_decExtCaps + 0, &hevcDec0, 4u);
        QcdxIrisPureCopy(out->hevc_decExtCaps + 4, &hevcDec1, 4u);
        QcdxIrisPureCopy(out->hevc_decExtCaps + 8, &hevcDec2, 4u);
        QcdxIrisPureCopy(out->hevc_decExtCaps + 12, &hevcDec3, 4u);
        QcdxIrisPureCopy(out->hevc_decExtCaps + 16, &hevcDec2, 4u);
        QcdxIrisPureCopy(out->hevc_decExtCaps + 20, &hevcDec3, 4u);

        const uint32_t hevcEnc0 = 0x03050207u;
        const uint32_t hevcEnc1 = 0x00230009u;
        QcdxIrisPureCopy(out->hevc_encExtCaps + 0, &hevcEnc0, 4u);
        QcdxIrisPureCopy(out->hevc_encExtCaps + 4, &hevcEnc1, 4u);
    }
    out->trailingZero = 0u;
}

static __inline void QcdxIrisPopulateAdapterEnginesAndCapsPure(uint32_t enableIrisVpu,
                                                               uint32_t enableMultiNode,
                                                               uint32_t chipId,
                                                               uint32_t chipRevId,
                                                               uint32_t engineFlags,
                                                               qct_umdriverprivate_t *p) {
    if (!p) return;
    QcdxIrisPureZero(p->engines, sizeof(p->engines));
    if (enableIrisVpu >= 2u) {
        p->engines[0].chipFamily = QCT_CHIP_FAMILY_A8X;
        p->engines[0].chipId = chipId;
        p->engines[0].chipRevId = chipRevId;
        p->engines[0].engineFlags = engineFlags;

        p->engines[4].chipFamily = QCT_CHIP_FAMILY_A8X;
        p->engines[4].chipId = chipId;
        p->engines[4].chipRevId = chipRevId;
        p->engines[4].engineFlags = engineFlags;

        p->engines[QCT_VED_NODE_DECODE].chipFamily = QCT_CHIP_FAMILY_LEGACY;
        p->engines[QCT_VED_NODE_DECODE].chipId = 2u;
        p->engines[QCT_VED_NODE_DECODE].chipRevId = 0x20050000u;
        p->engines[QCT_VED_NODE_DECODE].engineFlags = 0u;

        p->engines[QCT_VED_NODE_ENCODE].chipFamily = QCT_CHIP_FAMILY_LEGACY;
        p->engines[QCT_VED_NODE_ENCODE].chipId = 2u;
        p->engines[QCT_VED_NODE_ENCODE].chipRevId = 0x20050000u;
        p->engines[QCT_VED_NODE_ENCODE].engineFlags = 0u;

        p->activeEngineMask = QCT_ACTIVE_ENGINE_MASK_IRIS_VPU; /* 0x59 */

        qct_video_info2_t vidInfo;
        QcdxIrisPopulateVideoInfoPure(&vidInfo);
        QcdxIrisPureCopy(p->videoAdapterInfo, &vidInfo, sizeof(p->videoAdapterInfo));
        p->videoTrailingZero = vidInfo.trailingZero;

        p->gmemBaseAddr = QCT_VID_CHIP_REV_SM8750; /* 0x154 */
        p->cuSimdInfo = QCT_VID_CHIP_ID_SM8750;    /* 0x57 */
        p->memCfgCaps = 0u;
        p->featureFlags &= ~(QCT_ADAPTER_FEATURE_BIT19 |
                             QCT_ADAPTER_FEATURE_BIT20);
    } else if (enableMultiNode != 0u) {
        for (uint32_t i = 0u; i < 5u; i++) {
            p->engines[i].chipFamily = QCT_CHIP_FAMILY_A8X;
            p->engines[i].chipId = chipId;
            p->engines[i].chipRevId = chipRevId;
            p->engines[i].engineFlags = engineFlags;
        }
        p->activeEngineMask = QCT_ACTIVE_ENGINE_MASK_MULTINODE; /* 0x11 */
        p->gmemBaseAddr = 0u;
        p->cuSimdInfo = 0x00001803u;
    } else {
        p->engines[0].chipFamily = QCT_CHIP_FAMILY_A8X;
        p->engines[0].chipId = chipId;
        p->engines[0].chipRevId = chipRevId;
        p->engines[0].engineFlags = engineFlags;
        p->activeEngineMask = 1u;
        p->gmemBaseAddr = 0u;
        p->cuSimdInfo = 0x00001803u;
    }
}

static __inline int QcdxIrisIsVedEscapeSupportedPure(uint32_t enableIrisVpu, uint32_t escapeCode) {
    if (escapeCode == QCT_ESCAPE_DADA_IRIS_INFO) {
        return 1;
    }
    if (enableIrisVpu < 2u || QCT_ESCAPE_TARGET(escapeCode) != QCT_ESCAPE_TARGET_ENGINE) {
        return 0;
    }
    uint32_t eng = QCT_ESCAPE_ENGINE_INDEX(escapeCode);
    if (eng != QCT_VED_NODE_DECODE && eng != QCT_VED_NODE_ENCODE) {
        return 0;
    }
    uint32_t norm = QCT_ESCAPE_VED_BASE | (escapeCode & QCT_ESCAPE_VED_SUBCODE_MASK);
    switch (norm) {
    case QCT_ESCAPE_VED_SET_DBG_INFO:
    case QCT_ESCAPE_VED_SET_TIMESTAMP_STORE:
    case QCT_ESCAPE_VED_ENC_GET_EXT_CAPS:
    case QCT_ESCAPE_VED_SESSION_CREATE:
    case QCT_ESCAPE_VED_SESSION_DESTROY:
    case QCT_ESCAPE_VED_SESSION_SET_PROPERTY:
    case QCT_ESCAPE_VED_SESSION_GET_PROPERTY:
    case QCT_ESCAPE_VED_SESSION_SET_DBG_INFO:
    case QCT_ESCAPE_VED_GET_NEXT_EVT:
    case QCT_ESCAPE_VED_SESSION_POWER_IND:
        return 1;
    default:
        return 0;
    }
}

#define QCDX_IRIS_MAX_DMA_ALLOC_BYTES (256u * 1024u * 1024u)

static __inline int QcdxIrisCalcDecIntBufSizesPure(uint32_t width, uint32_t height,
                                                  uint32_t codec, uint32_t numDpbs,
                                                  uint32_t outTypes[4], uint32_t outSizes[4],
                                                  uint32_t *outCount) {
    if (!QcdxIrisValidDimensionsPure(width, height)) return 0;
    uint64_t w = QcdxIrisClampDim(width, 1280u, 64u, DX_VED_MAX_WIDTH);
    uint64_t h = QcdxIrisClampDim(height, 720u, 64u, DX_VED_MAX_HEIGHT);
    uint64_t mbW = (w + 15ULL) / 16ULL;
    uint64_t mbH = (h + 15ULL) / 16ULL;
    uint64_t dpbCnt = (numDpbs >= 4u && numDpbs <= 32u)
                      ? (uint64_t)numDpbs
                      : ((codec == DX_VED_CODEC_AV1) ? 11ULL : 8ULL);

    /* Exact SM8750 Linux iris_vpu_buffer.c hfi_buffer_comv_* formulas */
    uint64_t szComv = 0ULL;
    if (codec == DX_VED_CODEC_H264) {
        uint64_t colZeroW = ((mbW << 2) + 15ULL) & ~15ULL;
        uint64_t colMvW   = ((mbW << 7) + 15ULL) & ~15ULL;
        uint64_t halfMbH  = (mbH + 1ULL) >> 1;
        uint64_t colZeroSz = ((((colZeroW * halfMbH + 63ULL) & ~63ULL) << 1) + 511ULL) & ~511ULL;
        uint64_t colocSz   = ((((colMvW   * halfMbH + 63ULL) & ~63ULL) << 1) + 511ULL) & ~511ULL;
        colocSz += colZeroSz + 512ULL; /* SIZE_H264D_BUFTAB_T * 2 */
        szComv = ((colocSz * dpbCnt + 512ULL) + 0xFFFULL) & ~0xFFFULL;
    } else if (codec == DX_VED_CODEC_HEVC_8BIT || codec == DX_VED_CODEC_HEVC_10BIT) {
        uint64_t colocSz = (((mbW * mbH) << 8) + 511ULL) & ~511ULL;
        szComv = ((colocSz * dpbCnt + 512ULL) + 0xFFFULL) & ~0xFFFULL;
    } else {
        uint64_t sb64 = ((w + 63ULL) / 64ULL) * ((h + 63ULL) / 64ULL);
        uint64_t sb128 = ((w + 127ULL) / 128ULL) * ((h + 127ULL) / 128ULL);
        uint64_t a64 = sb64 * 0x400ULL;
        uint64_t a128 = sb128 * 0x1600ULL;
        uint64_t unit = (((a64 > a128) ? a64 : a128) + 255ULL) & ~255ULL;
        szComv = ((unit * 2ULL * dpbCnt + 0x200ULL) + 0xFFFULL) & ~0xFFFULL;
    }
    if (szComv > QCDX_IRIS_MAX_DMA_ALLOC_BYTES) szComv = QCDX_IRIS_MAX_DMA_ALLOC_BYTES;
    uint64_t szPersist = ((mbW * 256ULL * 4ULL + 0x100000ULL + 0x44000ULL) + 0xFFFULL) & ~0xFFFULL;
    /* Match SM8750 Linux iris_vpu_buffer.c size_h264d_hw_bin_buffer:
     * BIN_BUFFER_THRESHOLD = 1280 * 736, size_yuv = max(threshold, aw*ah) * 3/2,
     * H264 hdr(1x) + res(3x) = 4 * size_yuv (min 0x564000 = 5.5 MiB for <=720p). */
    uint64_t alignedW = (w + 15ULL) & ~15ULL;
    uint64_t alignedH = (h + 15ULL) & ~15ULL;
    uint64_t pxArea = alignedW * alignedH;
    const uint64_t binThresh = 1280ULL * 736ULL;
    uint64_t yuvBin = ((pxArea <= binThresh ? binThresh : pxArea) * 3ULL) >> 1;
    uint64_t binHdr = (((yuvBin / 4ULL) + 255ULL) & ~255ULL) * 4ULL;
    uint64_t binRes = ((((yuvBin * 3ULL) / 4ULL) + 255ULL) & ~255ULL) * 4ULL;
    uint64_t szBin = (binHdr + binRes + 0xFFFULL) & ~0xFFFULL;
    if (szBin < 0x564000ULL) szBin = 0x564000ULL;
    if (szBin > QCDX_IRIS_MAX_DMA_ALLOC_BYTES) szBin = QCDX_IRIS_MAX_DMA_ALLOC_BYTES;

    if (szComv > QCDX_IRIS_MAX_DMA_ALLOC_BYTES ||
        szPersist > QCDX_IRIS_MAX_DMA_ALLOC_BYTES ||
        szBin > QCDX_IRIS_MAX_DMA_ALLOC_BYTES) {
        return 0;
    }

    outTypes[0] = IRIS_HFI_BUF_SCRATCH_1;
    outSizes[0] = (uint32_t)szComv;
    outTypes[1] = IRIS_HFI_BUF_PERSIST;
    outSizes[1] = (uint32_t)szPersist;
    outTypes[2] = IRIS_HFI_BUF_SCRATCH;
    outSizes[2] = (uint32_t)szBin;
    *outCount = 3u;

    if (codec == DX_VED_CODEC_VP9_8BIT || codec == DX_VED_CODEC_VP9_10BIT ||
        codec == DX_VED_CODEC_AV1) {
        outTypes[3] = IRIS_HFI_BUF_PERSIST_1;
        outSizes[3] = 0x100000u;
        *outCount = 4u;
    } else {
        outTypes[3] = 0u;
        outSizes[3] = 0u;
    }
    return 1;
}

static __inline int QcdxIrisCalcEncIntBufSizesPure(uint32_t width, uint32_t height,
                                                  uint32_t outTypes[4], uint32_t outSizes[4],
                                                  uint32_t *outCount) {
    if (!QcdxIrisValidDimensionsPure(width, height)) return 0;
    uint64_t w = QcdxIrisClampDim(width, 1280u, 96u, DX_VED_MAX_WIDTH);
    uint64_t h = QcdxIrisClampDim(height, 720u, 96u, DX_VED_MAX_HEIGHT);
    uint64_t yuvBytes = ((w * h * 3ULL) / 2ULL + 0xFFFULL) & ~0xFFFULL;
    uint64_t scratchSz = (yuvBytes > 0x180000ULL) ? yuvBytes : 0x180000ULL;
    if (scratchSz > QCDX_IRIS_MAX_DMA_ALLOC_BYTES) return 0;

    outTypes[0] = IRIS_HFI_BUF_SCRATCH;
    outSizes[0] = (uint32_t)scratchSz;
    outTypes[1] = IRIS_HFI_BUF_SCRATCH_1;
    outSizes[1] = 0x100000u;
    outTypes[2] = IRIS_HFI_BUF_PERSIST;
    outSizes[2] = 0x100000u;
    outTypes[3] = 0u;
    outSizes[3] = 0u;
    *outCount = 3u;
    return 1;
}

/* Parse real 0xCCCC0001 (qct_a8x_ib1_chaining_block_t) entries */
static __inline int QcdxIrisParseIb1ChainingBlockPure(const uint8_t *blockPtr, uint32_t availBytes,
                                                       uint32_t maxOut, uint64_t *outVAs,
                                                       uint32_t *outWords, uint32_t *outCount) {
    if (!blockPtr || !outVAs || !outWords || !outCount) return 0;
    *outCount = 0u;
    const uint32_t hdrSz = (uint32_t)offsetof(qct_a8x_ib1_chaining_block_t, entries);
    if (availBytes < hdrSz) return 0;

    const qct_a8x_ib1_chaining_block_t *chain = (const qct_a8x_ib1_chaining_block_t *)blockPtr;
    if (chain->hdr.blockId != QCT_A8X_BLOCK_IB1_CHAINING ||
        chain->hdr.blockSize < hdrSz || chain->hdr.blockSize > availBytes) {
        return 0;
    }

    uint32_t maxEntries = (chain->hdr.blockSize - hdrSz) / (uint32_t)sizeof(qct_ib1_cmdbuf_entry_t);
    if (chain->numCmdBuffers > maxEntries || chain->numCmdBuffers > maxOut) {
        return 0;
    }

    int packed = ((chain->flags & QCT_IB1_CHAIN_FLAG_PACKED_OFFSET) != 0u) ? 1 : 0;
    uint32_t emitted = 0u;
    for (uint32_t i = 0u; i < chain->numCmdBuffers; i++) {
        const qct_ib1_cmdbuf_entry_t *ent = &chain->entries[i];
        uint64_t baseVa = ((uint64_t)ent->gpuVaHi << 32) | (uint64_t)ent->gpuVaLo;
        uint32_t words;
        uint64_t ibVa;
        if (packed) {
            uint32_t offsetDwords = (ent->numDwordsOrPacked >> 20) & 0xFFFu;
            words = ent->numDwordsOrPacked & 0xFFFFFu;
            ibVa = baseVa + ((uint64_t)offsetDwords * 4ULL);
        } else {
            words = ent->numDwordsOrPacked & 0xFFFFFu;
            if (words == 0u) words = ent->numDwordsOrPacked;
            ibVa = baseVa;
        }
        if (ibVa == 0ULL) continue;
        outVAs[emitted] = ibVa;
        outWords[emitted] = words;
        emitted++;
    }
    *outCount = emitted;
    return 1;
}

/* Parse VED_CMD_BATCH (0x1008) with verified +0x44 first subcommand offset */
static __inline int QcdxIrisParseBatchHeaderPure(const uint8_t *cmdBytes, uint32_t cmdAvail,
                                                  uint32_t *outNumCmds, uint32_t *outFirstOff,
                                                  uint32_t *outEndOff) {
    if (!cmdBytes || cmdAvail < sizeof(ved_cmd_hdr_t)) return 0;
    const ved_cmd_hdr_t *ch = (const ved_cmd_hdr_t *)cmdBytes;
    if (ch->major != QCT_VED_API_MAJOR || ch->minor != QCT_VED_API_MINOR ||
        ch->cmdId != VED_CMD_BATCH ||
        ch->cmdSize < DX_VED_BATCH_FIRST_CMD_OFF || ch->cmdSize > cmdAvail) {
        return 0;
    }
    uint32_t numCmds = QcdxIrisReadU32(cmdBytes + 0x40u);
    if (numCmds > QCDX_IRIS_MAX_BATCH_CMDS) return 0;
    if (outNumCmds) *outNumCmds = numCmds;
    if (outFirstOff) *outFirstOff = DX_VED_BATCH_FIRST_CMD_OFF;
    if (outEndOff) *outEndOff = ch->cmdSize;
    return 1;
}

/* Parse real Decode VED_CMD_PROCESS_FRAME (0x1003):
 *   - Input bitstream @ +0x2D8 (gpuVa/+0x2D8, baseOff/+0x2E0, allocSz/+0x2F8, dataSz/+0x2FC, dataOff/+0x300)
 *   - Output YUV: OPB @ +0x1360 when OPB enabled; otherwise current DPB/target slot
 *     @ +0x360 + (currPicIdx & 0x3F) * 0x40 (lumaGpuVa/+0x00, lumaOff/+0x08, chromaOff/+0x28),
 *     with fallback to +0x1448 when present.
 */
static __inline int QcdxIrisExtractDecode0x1003Pure(const uint8_t *cmdBytes, uint32_t cmdAvail,
                                                    dx_ved_buf_desc_t *outInBs,
                                                    dx_ved_buf_desc_t *outOpbYuv,
                                                    uint32_t *outWidthPx,
                                                    uint32_t *outHeightPx,
                                                    uint8_t *outCurrPicIdx,
                                                    uint32_t *outPicParamsValid) {
    if (!cmdBytes || !outInBs || !outOpbYuv) return 0;
    if (cmdAvail < sizeof(ved_cmd_hdr_t)) return 0;
    const ved_cmd_hdr_t *ch = (const ved_cmd_hdr_t *)cmdBytes;
    if (ch->major != QCT_VED_API_MAJOR || ch->minor != QCT_VED_API_MINOR ||
        ch->cmdId != VED_CMD_PROCESS_FRAME ||
        ch->cmdSize < DX_VED_PROCESS_FRAME_DEC_MIN_SIZE || ch->cmdSize > cmdAvail) {
        return 0;
    }

    QcdxIrisPureCopy(outInBs, cmdBytes + DX_VED_DEC_BS_DESC_OFF, sizeof(*outInBs));
    uint32_t allocSz = QcdxIrisReadU32(cmdBytes + DX_VED_DEC_BS_FILLED_OFF);
    uint32_t dataSz  = (ch->cmdSize >= DX_VED_DEC_BS_FILLED_OFF + 8u)
                       ? QcdxIrisReadU32(cmdBytes + DX_VED_DEC_BS_FILLED_OFF + 4u) : 0u;
    uint32_t dataOff = (ch->cmdSize >= DX_VED_DEC_BS_FILLED_OFF + 12u)
                       ? QcdxIrisReadU32(cmdBytes + DX_VED_DEC_BS_FILLED_OFF + 8u) : 0u;
    if (dataSz != 0u) {
        outInBs->offset += dataOff;
        outInBs->size = dataSz;
    } else if (allocSz != 0u) {
        outInBs->size = allocSz;
    }

    uint8_t currPic = (uint8_t)(cmdBytes[DX_VED_DEC_CURR_PIC_IDX_OFF] & 0x7Fu);

    QcdxIrisPureCopy(outOpbYuv, cmdBytes + DX_VED_DEC_OPB_DESC_OFF, sizeof(*outOpbYuv));
    if (outOpbYuv->gpuVa == 0ULL) {
        /* Standard D3D11 DXVA single-output path: decode target sits in DPB slot [currPic] @ +0x360 */
        uint32_t slotIdx = (uint32_t)(currPic & 0x3Fu);
        uint32_t slotOff = DX_VED_DEC_PIC_PARAMS_OFF + slotIdx * 0x40u;
        if (slotOff + 0x30u <= ch->cmdSize) {
            uint64_t lumaVa = 0ULL;
            QcdxIrisPureCopy(&lumaVa, cmdBytes + slotOff, sizeof(lumaVa));
            if (lumaVa != 0ULL) {
                uint32_t lumaOff = QcdxIrisReadU32(cmdBytes + slotOff + 0x08u);
                uint32_t chromaOff = QcdxIrisReadU32(cmdBytes + slotOff + 0x28u);
                outOpbYuv->gpuVa = lumaVa;
                outOpbYuv->offset = lumaOff;
                outOpbYuv->size = (chromaOff > lumaOff)
                                  ? ((chromaOff - lumaOff) + (chromaOff - lumaOff) / 2u)
                                  : 0u;
                outOpbYuv->allocIdx = 0u;
                outOpbYuv->reserved = 0u;
            }
        }
    }
    if (outOpbYuv->gpuVa == 0ULL && ch->cmdSize >= 0x1454u) {
        uint64_t dstVa = 0ULL;
        QcdxIrisPureCopy(&dstVa, cmdBytes + 0x1448u, sizeof(dstVa));
        if (dstVa != 0ULL) {
            outOpbYuv->gpuVa = dstVa;
            outOpbYuv->offset = 0u;
            outOpbYuv->size = 0u;
            outOpbYuv->allocIdx = 0u;
            outOpbYuv->reserved = 0u;
        }
    }

    /* Strict rejection of missing input/output GPU VA: NEVER overwrite input bitstream! */
    if (outInBs->gpuVa == 0ULL || outOpbYuv->gpuVa == 0ULL || outOpbYuv->gpuVa == outInBs->gpuVa) {
        return 0;
    }

    uint16_t mbsWMinus1 = QcdxIrisReadU16(cmdBytes + DX_VED_DEC_MBS_W_MINUS1_OFF);
    uint16_t mbsHMinus1 = QcdxIrisReadU16(cmdBytes + DX_VED_DEC_MBS_H_MINUS1_OFF);
    if (outWidthPx) *outWidthPx = ((uint32_t)mbsWMinus1 + 1u) * 16u;
    if (outHeightPx) *outHeightPx = ((uint32_t)mbsHMinus1 + 1u) * 16u;
    if (outCurrPicIdx) *outCurrPicIdx = cmdBytes[DX_VED_DEC_CURR_PIC_IDX_OFF];
    if (outPicParamsValid) *outPicParamsValid = (QcdxIrisReadU32(cmdBytes + DX_VED_DEC_PIC_PARAMS_VALID_OFF) & 1u);
    return 1;
}

#ifndef QCDX_HOST_TEST
typedef struct QCDX_ADAPTER QCDX_ADAPTER;
typedef struct QCDX_DMA QCDX_DMA;

VOID QcdxIrisPopulateAdapterVideoInfo(qct_video_info2_t *out);
NTSTATUS QcdxIrisHandleInfoEscape(QCDX_ADAPTER *a, qct_escape_dada_iris_info_t *info);
NTSTATUS QcdxIrisHandleVedEscape(QCDX_ADAPTER *a, PVOID buf, ULONG size, qct_escape_header_t *hdr);
NTSTATUS QcdxIrisSubmitVideo(QCDX_ADAPTER *a, const QCDX_DMA *dma);
VOID QcdxIrisShutdown(QCDX_ADAPTER *a);
#endif

#endif /* QCDX_IRIS_VPU_H */
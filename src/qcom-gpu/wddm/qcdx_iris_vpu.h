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
#define IRIS_HFI_BUF_PARTIAL_DATA           5u  /* HFI_BUFFER_PARTIAL_DATA (AV1 IBC) */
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
    if (outName) *outName = (node == 0u) ? "Qualcomm® Adreno™ 830" : "Qualcomm® Adreno™ 830 Paging";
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
        0x200u, 0x200u, 6u, 6u, 240u, 3888000u, 0x110u, 6u, 0u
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

#define QCDX_IRIS_MAX_DMA_ALLOC_BYTES (384u * 1024u * 1024u)
#define QCDX_IRIS_VCM_IOVA_BASE       0x25800000u /* Strict lower bound: <0x25800000 triggers FW SYSERR */
#define QCDX_IRIS_VCM_IOVA_END        0xFFE00000u /* 3,494 MiB (0xDA600000 B), matches vpufix16 Patch 17 */
#define QCDX_IRIS_VCM_GUARD_BYTES     0x00001000u /* 4 KiB unmapped guard page between allocations */
#define QCDX_IRIS_VCM_MAX_FREE        512u

typedef struct qcdx_iris_vcm_range {
    uint32_t base;
    uint32_t size;
} qcdx_iris_vcm_range_t;

typedef struct qcdx_iris_vcm_alloc {
    uint32_t              freeCount;
    uint32_t              usedBytes;
    uint32_t              peakBytes;
    uint32_t              reserved;
    qcdx_iris_vcm_range_t freeList[QCDX_IRIS_VCM_MAX_FREE];
} qcdx_iris_vcm_alloc_t;

static __inline void QcdxIrisVcmInitPure(qcdx_iris_vcm_alloc_t *vcm) {
    if (!vcm) return;
    QcdxIrisPureZero(vcm, sizeof(*vcm));
    vcm->freeCount = 1u;
    vcm->freeList[0].base = QCDX_IRIS_VCM_IOVA_BASE;
    vcm->freeList[0].size = QCDX_IRIS_VCM_IOVA_END - QCDX_IRIS_VCM_IOVA_BASE;
}

static __inline uint32_t QcdxIrisVcmAllocPure(qcdx_iris_vcm_alloc_t *vcm, uint32_t bytes) {
    if (!vcm || bytes == 0u || bytes > QCDX_IRIS_MAX_DMA_ALLOC_BYTES) return 0u;
    uint64_t aligned = ((uint64_t)bytes + 0xFFFULL) & ~0xFFFULL;
    uint64_t need = aligned + (uint64_t)QCDX_IRIS_VCM_GUARD_BYTES;
    if (need > (uint64_t)(QCDX_IRIS_VCM_IOVA_END - QCDX_IRIS_VCM_IOVA_BASE)) return 0u;
    uint32_t need32 = (uint32_t)need;

    for (uint32_t i = 0u; i < vcm->freeCount; i++) {
        if (vcm->freeList[i].size >= need32) {
            uint32_t base = vcm->freeList[i].base;
            if (vcm->freeList[i].size == need32) {
                for (uint32_t j = i; j + 1u < vcm->freeCount; j++) {
                    vcm->freeList[j] = vcm->freeList[j + 1u];
                }
                vcm->freeCount--;
            } else {
                vcm->freeList[i].base += need32;
                vcm->freeList[i].size -= need32;
            }
            vcm->usedBytes += need32;
            if (vcm->usedBytes > vcm->peakBytes) vcm->peakBytes = vcm->usedBytes;
            return base;
        }
    }
    return 0u;
}

static __inline int QcdxIrisVcmFreePure(qcdx_iris_vcm_alloc_t *vcm, uint32_t base, uint32_t bytes) {
    if (!vcm || base < QCDX_IRIS_VCM_IOVA_BASE || bytes == 0u || (base & 0xFFFu)) return 0;
    uint64_t aligned = ((uint64_t)bytes + 0xFFFULL) & ~0xFFFULL;
    uint64_t span64 = aligned + (uint64_t)QCDX_IRIS_VCM_GUARD_BYTES;
    if (span64 > (uint64_t)(QCDX_IRIS_VCM_IOVA_END - base)) return 0;
    uint32_t span = (uint32_t)span64;

    uint32_t pos = 0u;
    while (pos < vcm->freeCount && vcm->freeList[pos].base < base) pos++;
    if (pos > 0u && vcm->freeList[pos - 1u].base + vcm->freeList[pos - 1u].size > base) return 0;
    if (pos < vcm->freeCount && base + span > vcm->freeList[pos].base) return 0;

    int mergePrev = (pos > 0u && vcm->freeList[pos - 1u].base + vcm->freeList[pos - 1u].size == base);
    int mergeNext = (pos < vcm->freeCount && base + span == vcm->freeList[pos].base);

    if (mergePrev && mergeNext) {
        vcm->freeList[pos - 1u].size += span + vcm->freeList[pos].size;
        for (uint32_t j = pos; j + 1u < vcm->freeCount; j++) {
            vcm->freeList[j] = vcm->freeList[j + 1u];
        }
        vcm->freeCount--;
    } else if (mergePrev) {
        vcm->freeList[pos - 1u].size += span;
    } else if (mergeNext) {
        vcm->freeList[pos].base = base;
        vcm->freeList[pos].size += span;
    } else {
        if (vcm->freeCount >= QCDX_IRIS_VCM_MAX_FREE) return 0;
        for (uint32_t j = vcm->freeCount; j > pos; j--) {
            vcm->freeList[j] = vcm->freeList[j - 1u];
        }
        vcm->freeList[pos].base = base;
        vcm->freeList[pos].size = span;
        vcm->freeCount++;
    }
    if (vcm->usedBytes >= span) vcm->usedBytes -= span;
    else vcm->usedBytes = 0u;
    return 1;
}

static __inline int QcdxIrisCalcDecIntBufSizesPure(uint32_t width, uint32_t height,
                                                  uint32_t codec, uint32_t numDpbs,
                                                  uint32_t outTypes[4], uint32_t outSizes[4],
                                                  uint32_t *outCount) {
    if (!QcdxIrisValidDimensionsPure(width, height)) return 0;
    uint64_t w = QcdxIrisClampDim(width, 1280u, 64u, DX_VED_MAX_WIDTH);
    uint64_t h = QcdxIrisClampDim(height, 720u, 64u, DX_VED_MAX_HEIGHT);
    uint64_t codecAlign = (codec == DX_VED_CODEC_HEVC_8BIT || codec == DX_VED_CODEC_HEVC_10BIT) ? 31ULL : 15ULL;
    uint64_t alignedW = (w + codecAlign) & ~codecAlign;
    uint64_t alignedH = (h + codecAlign) & ~codecAlign;
    uint64_t mbW = (alignedW + 15ULL) / 16ULL;
    uint64_t mbH = (alignedH + 15ULL) / 16ULL;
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
        /* Exact SM8750 iris_vpu_buffer.c hfi_buffer_comv_av1d:
         * AV1D_SIZE_BSE_COL_MV_64x64 = 512, AV1D_SIZE_BSE_COL_MV_128x128 = 2816. */
        uint64_t sb64 = ((alignedW + 63ULL) / 64ULL) * ((alignedH + 63ULL) / 64ULL);
        uint64_t sb128 = ((alignedW + 127ULL) / 128ULL) * ((alignedH + 127ULL) / 128ULL);
        uint64_t a64 = sb64 * 512ULL;
        uint64_t a128 = sb128 * 2816ULL;
        uint64_t unit = (((a64 > a128) ? a64 : a128) + 255ULL) & ~255ULL;
        szComv = ((unit * 2ULL * dpbCnt + 0x200ULL) + 0xFFFULL) & ~0xFFFULL;
    }
    if (szComv > QCDX_IRIS_MAX_DMA_ALLOC_BYTES) szComv = QCDX_IRIS_MAX_DMA_ALLOC_BYTES;
    uint64_t szPersist = ((mbW * 256ULL * 4ULL + 0x100000ULL + 0x44000ULL) + 0xFFFULL) & ~0xFFFULL;
    if (codec == DX_VED_CODEC_AV1 && szPersist < 0x1D0000ULL) {
        szPersist = 0x1D0000ULL;
    }
    /* Match SM8750 Linux iris_vpu_buffer.c size_h264d/h265d/av1d_hw_bin_buffer:
     * BIN_BUFFER_THRESHOLD = 1280 * 736, size_yuv = max(threshold, aw*ah) * 3/2,
     * H264 hdr(1x)+res(3x) = 4*size_yuv; H265/AV1 hdr(2x)+res(2x) = 4*size_yuv. */
    uint64_t pxArea = alignedW * alignedH;
    const uint64_t binThresh = 1280ULL * 736ULL;
    uint64_t yuvBin = ((pxArea <= binThresh ? binThresh : pxArea) * 3ULL) >> 1;
    uint64_t binHdr = (((yuvBin / 4ULL) + 255ULL) & ~255ULL) * 4ULL;
    uint64_t binRes = ((((yuvBin * 3ULL) / 4ULL) + 255ULL) & ~255ULL) * 4ULL;
    if (codec == DX_VED_CODEC_HEVC_8BIT || codec == DX_VED_CODEC_HEVC_10BIT ||
        codec == DX_VED_CODEC_AV1) {
        binHdr = ((((yuvBin * 2ULL) / 4ULL) + 255ULL) & ~255ULL) * 4ULL;
        binRes = ((((yuvBin * 2ULL) / 4ULL) + 255ULL) & ~255ULL) * 4ULL;
    }
    uint64_t szBin = (binHdr + binRes + 0xFFFULL) & ~0xFFFULL;
    if (szBin < 0x564000ULL) szBin = 0x564000ULL;
    if (szBin > QCDX_IRIS_MAX_DMA_ALLOC_BYTES) szBin = QCDX_IRIS_MAX_DMA_ALLOC_BYTES;

    if (szComv > QCDX_IRIS_MAX_DMA_ALLOC_BYTES ||
        szPersist > QCDX_IRIS_MAX_DMA_ALLOC_BYTES ||
        szBin > QCDX_IRIS_MAX_DMA_ALLOC_BYTES) {
        return 0;
    }

    if (codec == DX_VED_CODEC_VP9_8BIT || codec == DX_VED_CODEC_VP9_10BIT) {
        /* Per vpufix16 (0x234ED4) & SM8750 iris_vpu_buffer.c: VP9 uses ONLY PERSIST (0x8D6F00) +
         * BIN (SCRATCH) + LINE — NEVER COMV (SCRATCH_1) and NEVER NON_COMV (PERSIST_1)! */
        uint64_t szVp9Persist = 0x8E0000ULL;
        outTypes[0] = IRIS_HFI_BUF_PERSIST;
        outSizes[0] = (uint32_t)szVp9Persist;
        outTypes[1] = IRIS_HFI_BUF_SCRATCH;
        outSizes[1] = (uint32_t)szBin;
        outTypes[2] = 0u;
        outSizes[2] = 0u;
        outTypes[3] = 0u;
        outSizes[3] = 0u;
        *outCount = 2u;
        return 1;
    }

    /* H.264 / HEVC / AV1: COMV + PERSIST + BIN (AV1 does NOT use NON_COMV/PERSIST_1 on Iris 3.5) */
    outTypes[0] = IRIS_HFI_BUF_SCRATCH_1;
    outSizes[0] = (uint32_t)szComv;
    outTypes[1] = IRIS_HFI_BUF_PERSIST;
    outSizes[1] = (uint32_t)szPersist;
    outTypes[2] = IRIS_HFI_BUF_SCRATCH;
    outSizes[2] = (uint32_t)szBin;
    outTypes[3] = 0u;
    outSizes[3] = 0u;
    *outCount = 3u;
    return 1;
}

/* Exact SM8750 Linux iris_vpu_buffer.c hfi_buffer_non_comv_h265d / h264d.
 * VP9 and AV1 do NOT use NON_COMV (returns 0).
 * For 4K HEVC (3840x2176) this yields ~0x220000 (2.13 MiB, > 0x200000!),
 * preventing firmware HFI_ERROR_INSUFFICIENT_RESOURCES (0x04000005). */
static __inline uint32_t QcdxIrisCalcDecNonComvBytesPure(uint32_t width, uint32_t height,
                                                        uint32_t codec) {
    if (codec != DX_VED_CODEC_H264 &&
        codec != DX_VED_CODEC_HEVC_8BIT &&
        codec != DX_VED_CODEC_HEVC_10BIT) {
        return 0u;
    }
    uint64_t w = QcdxIrisClampDim(width, 1280u, 64u, DX_VED_MAX_WIDTH);
    uint64_t h = QcdxIrisClampDim(height, 720u, 64u, DX_VED_MAX_HEIGHT);
    uint64_t aw64 = (w + 63ULL) & ~63ULL;
    uint64_t ah64 = (h + 63ULL) & ~63ULL;
    uint64_t lcuUnits = (aw64 / 16ULL) * (ah64 / 16ULL);
    uint64_t bseSlices = ((lcuUnits * 32ULL) + 255ULL) & ~255ULL;
    if (bseSlices > 3601ULL) bseSlices = 3601ULL;
    uint64_t szBse = 2ULL * bseSlices * 64ULL;
    uint64_t vppSlices = (bseSlices + 3ULL) & ~3ULL;
    uint64_t szVpp = 2ULL * vppSlices * 256ULL;
    if (szVpp > (1ULL << 20)) szVpp = (1ULL << 20);
    uint64_t sz = ((szBse + 255ULL) & ~255ULL) +
                  ((szVpp + 255ULL) & ~255ULL) +
                  (((32ULL * 20ULL * 22ULL * 4ULL) + 255ULL) & ~255ULL) +
                  (((4ULL * lcuUnits) + 255ULL) & ~255ULL) +
                  (((32ULL * 16384ULL) + 255ULL) & ~255ULL) +
                  4096ULL;
    sz = (sz + 0xFFFFULL) & ~0xFFFFULL;
    if (sz < 0x200000ULL) sz = 0x200000ULL;
    if (sz > 0x1000000ULL) sz = 0x1000000ULL;
    return (uint32_t)sz;
}

/* Exact SM8750 UBWC plane size (NV12_UBWC for 8-bit, TP10_UBWC for 10-bit)
 * matching Linux iris_vpu_buffer.c size_av1d_ibc_nv12_ubwc / size_av1d_ibc_tp10_ubwc. */
static __inline uint32_t QcdxIrisCalcUbwcPlaneBytesPure(uint32_t width, uint32_t height, int is10Bit) {
    uint64_t w = QcdxIrisClampDim(width, 1280u, 64u, DX_VED_MAX_WIDTH);
    uint64_t h = QcdxIrisClampDim(height, 720u, 64u, DX_VED_MAX_HEIGHT);
    uint64_t hw = (w + 1ULL) >> 1;
    uint64_t hh = (h + 1ULL) >> 1;
    uint64_t yData, uvData, yMeta, uvMeta;
    if (is10Bit) {
        uint64_t w192 = ((w + 191ULL) / 192ULL) * 192ULL;
        uint64_t stride = (((w192 * 4ULL) / 3ULL) + 255ULL) & ~255ULL;
        uint64_t yH = (h + 15ULL) & ~15ULL;
        uint64_t uvH = (hh + 15ULL) & ~15ULL;
        yData = (stride * yH + 4095ULL) & ~4095ULL;
        uvData = (stride * uvH + 4095ULL) & ~4095ULL;
        uint64_t ymW = (((w + 47ULL) / 48ULL) + 63ULL) & ~63ULL;
        uint64_t ymH = (((h + 3ULL) / 4ULL) + 15ULL) & ~15ULL;
        yMeta = (ymW * ymH + 4095ULL) & ~4095ULL;
        uint64_t uvmW = (((hw + 23ULL) / 24ULL) + 63ULL) & ~63ULL;
        uint64_t uvmH = (((hh + 3ULL) / 4ULL) + 15ULL) & ~15ULL;
        uvMeta = (uvmW * uvmH + 4095ULL) & ~4095ULL;
    } else {
        uint64_t stride = (w + 127ULL) & ~127ULL;
        uint64_t yH = (h + 31ULL) & ~31ULL;
        uint64_t uvH = (hh + 31ULL) & ~31ULL;
        yData = (stride * yH + 4095ULL) & ~4095ULL;
        uvData = (stride * uvH + 4095ULL) & ~4095ULL;
        uint64_t ymW = (((w + 31ULL) / 32ULL) + 63ULL) & ~63ULL;
        uint64_t ymH = (((h + 7ULL) / 8ULL) + 15ULL) & ~15ULL;
        yMeta = (ymW * ymH + 4095ULL) & ~4095ULL;
        uint64_t uvmW = (((hw + 15ULL) / 16ULL) + 63ULL) & ~63ULL;
        uint64_t uvmH = (((hh + 7ULL) / 8ULL) + 15ULL) & ~15ULL;
        uvMeta = (uvmW * uvmH + 4095ULL) & ~4095ULL;
    }
    uint64_t total = yData + uvData + yMeta + uvMeta;
    if (total > QCDX_IRIS_MAX_DMA_ALLOC_BYTES) total = QCDX_IRIS_MAX_DMA_ALLOC_BYTES;
    return (uint32_t)total;
}

/* Exact SM8750 hfi_buffer_ibc_av1d (HFI_BUFFER_PARTIAL_DATA = 0x5, required on PORT_BITSTREAM
 * before HFI_CMD_START(PORT_BITSTREAM) for AV1 sessions on vpu35_4v.mbn). */
static __inline uint32_t QcdxIrisCalcAv1PartialBytesPure(uint32_t width, uint32_t height) {
    uint32_t ibc8 = QcdxIrisCalcUbwcPlaneBytesPure(width, height, 0);
    uint32_t ibc10 = QcdxIrisCalcUbwcPlaneBytesPure(width, height, 1);
    uint32_t sz = (ibc10 > ibc8) ? ibc10 : ibc8;
    return (sz + 4095u) & ~4095u;
}

/* Exact SM8750 VPU35 HFI Gen2 encoder internal buffer sizing (Linux iris_vpu_buffer.c):
 *   IntBufs[0] = HFI_BUFFER_ARP (9)       on HFI_PORT_NONE      (256 KiB)
 *   IntBufs[1] = HFI_BUFFER_BIN (7)       on HFI_PORT_BITSTREAM (hfi_buffer_bin_enc)
 *   IntBufs[2] = HFI_BUFFER_COMV (10)     on HFI_PORT_BITSTREAM (hfi_buffer_comv_enc)
 *   IntBufs[3] = HFI_BUFFER_NON_COMV (11) on HFI_PORT_BITSTREAM (hfi_buffer_non_comv_enc)
 * Plus LineBuf (HFI_BUFFER_LINE=8) and DpbBufs[0] (HFI_BUFFER_DPB=6, BUF_SCRATCH_2)
 * on HFI_PORT_BITSTREAM. */
static __inline int QcdxIrisCalcEncIntBufSizesExPure(uint32_t width, uint32_t height,
                                                     uint32_t codec, uint32_t numRecon,
                                                     uint32_t outTypes[4], uint32_t outSizes[4],
                                                     uint32_t *outCount) {
    if (!QcdxIrisValidDimensionsPure(width, height)) return 0;
    uint64_t w = QcdxIrisClampDim(width, 1280u, 96u, DX_VED_MAX_WIDTH);
    uint64_t h = QcdxIrisClampDim(height, 720u, 96u, DX_VED_MAX_HEIGHT);
    uint32_t isHevc = (codec == DX_VED_CODEC_HEVC_8BIT || codec == DX_VED_CODEC_HEVC_10BIT) ? 1u : 0u;
    uint64_t lcu = isHevc ? 32ULL : 16ULL;
    uint64_t aw = (w + lcu - 1ULL) & ~(lcu - 1ULL);
    uint64_t ah = (h + lcu - 1ULL) & ~(lcu - 1ULL);
    uint64_t lcuW = aw / lcu;
    uint64_t lcuH = ah / lcu;
    uint64_t numLcu = lcuW * lcuH;
    uint64_t mbW = (w + 15ULL) >> 4;
    uint64_t mbH = (h + 15ULL) >> 4;
    uint64_t recon = (numRecon >= 2u && numRecon <= 8u) ? (uint64_t)numRecon : 3ULL;

    /* 0: ARP (HFI_BUFFER_ARP_ENC = 204800 B -> round up to 256 KiB) */
    uint64_t szArp = 0x40000ULL;

    /* 1: BIN (exact Linux mainline iris_vpu_buffer.c size_bin_bitstream_enc + hfi_buffer_bin_enc
     *    for SM8750 VPU35: num_vpp_pipes=4, total_bitbin_buffers=3 for STAGE_2, 10-bit 1.25x margin).
     *    1080p STAGE_2 VBR => ~20.45 MiB (CQP/RC_OFF => ~39.41 MiB); 4K STAGE_2 VBR => ~81.74 MiB. */
    uint64_t a32w = (w + 31ULL) & ~31ULL;
    uint64_t a32h = (h + 31ULL) & ~31ULL;
    uint64_t mbsPerFrame = (a32w * a32h) >> 8;
    uint64_t bsEst = w * h * 3ULL;
    if (mbsPerFrame < 3600ULL) {
        bsEst <<= 1;
    } else if (mbsPerFrame <= 36864ULL) {
        bsEst >>= 2;
    } else {
        bsEst >>= 3;
    }
    /* Include 1.25x 10-bit margin + 2x RC_OFF margin for <=1080p (kept within 160 MiB cap for 4K) */
    bsEst = (bsEst * 5ULL) >> 2;
    if (mbsPerFrame <= 8160ULL) {
        bsEst <<= 1;
    }
    bsEst = (bsEst + 255ULL) & ~255ULL;
    if (bsEst < 0x180000ULL) bsEst = 0x180000ULL;
    uint64_t bitbin = ((bsEst * 17ULL) / 10ULL + 255ULL) & ~255ULL;
    uint64_t singlePipe = ((bitbin / 2ULL) + 255ULL) & ~255ULL;
    uint64_t saoBin = (64ULL * (((w + 32ULL) * (h + 32ULL)) >> 10)) + 384ULL;
    uint64_t pipeBin = ((singlePipe + saoBin + 255ULL) & ~255ULL);
    uint64_t allPipesBin = ((pipeBin * 4ULL) + 255ULL) & ~255ULL;
    uint64_t szBin = ((allPipesBin * 3ULL + 512ULL) + 0xFFFULL) & ~0xFFFULL;
    if (szBin < 0x1000000ULL) szBin = 0x1000000ULL;
    if (szBin > 0xA000000ULL) szBin = 0xA000000ULL;

    /* 2: COMV (hfi_buffer_comv_enc) */
    uint64_t mvPerRef = isHevc ? (16ULL * ((numLcu << 2) + 32ULL))
                               : (48ULL * (numLcu + 32ULL));
    mvPerRef = (mvPerRef + 255ULL) & ~255ULL;
    uint64_t rcPerCol = ((((mbW + 7ULL) >> 3) * 32ULL * mbH) + 255ULL) & ~255ULL;
    uint64_t szComv = ((mvPerRef * (recon + 1ULL) + rcPerCol * 6ULL + 0x10000ULL) + 0xFFFULL) & ~0xFFFULL;
    if (szComv < 0x100000ULL) szComv = 0x100000ULL;
    if (szComv > 0x2000000ULL) szComv = 0x2000000ULL;

    /* 3: NON_COMV (hfi_buffer_non_comv_enc + SIZE_ONE_SLICE_BUF for HEVC) */
    uint64_t szNonComv = ((numLcu * 128ULL + 0x300000ULL + (isHevc ? 0x200000ULL : 0ULL)) + 0xFFFULL) & ~0xFFFULL;
    if (szNonComv < 0x400000ULL) szNonComv = 0x400000ULL;
    if (szNonComv > 0x2000000ULL) szNonComv = 0x2000000ULL;

    if (szBin > QCDX_IRIS_MAX_DMA_ALLOC_BYTES ||
        szComv > QCDX_IRIS_MAX_DMA_ALLOC_BYTES ||
        szNonComv > QCDX_IRIS_MAX_DMA_ALLOC_BYTES) {
        return 0;
    }

    outTypes[0] = IRIS_HFI_BUF_ARP;
    outSizes[0] = (uint32_t)szArp;
    outTypes[1] = IRIS_HFI_BUF_SCRATCH;
    outSizes[1] = (uint32_t)szBin;
    outTypes[2] = IRIS_HFI_BUF_SCRATCH_1;
    outSizes[2] = (uint32_t)szComv;
    outTypes[3] = IRIS_HFI_BUF_PERSIST_1;
    outSizes[3] = (uint32_t)szNonComv;
    *outCount = 4u;
    return 1;
}

static __inline int QcdxIrisCalcEncIntBufSizesPure(uint32_t width, uint32_t height,
                                                  uint32_t outTypes[4], uint32_t outSizes[4],
                                                  uint32_t *outCount) {
    return QcdxIrisCalcEncIntBufSizesExPure(width, height, DX_VED_CODEC_H264, 3u,
                                            outTypes, outSizes, outCount);
}

/* SM8750 VPU35 encoder LINE buffer (hfi_buffer_line_enc_vpu33, PORT_BITSTREAM) */
static __inline uint32_t QcdxIrisCalcEncLineBytesPure(uint32_t width, uint32_t height,
                                                      uint32_t codec, int is10Bit) {
    uint64_t w = QcdxIrisClampDim(width, 1280u, 96u, DX_VED_MAX_WIDTH);
    uint64_t h = QcdxIrisClampDim(height, 720u, 96u, DX_VED_MAX_HEIGHT);
    uint64_t lcu = (codec == DX_VED_CODEC_HEVC_8BIT || codec == DX_VED_CODEC_HEVC_10BIT) ? 32ULL : 16ULL;
    uint64_t aw = (w + lcu - 1ULL) & ~(lcu - 1ULL);
    uint64_t ah = (h + lcu - 1ULL) & ~(lcu - 1ULL);
    uint64_t lumaMult = is10Bit ? 2ULL : 1ULL;
    /* Generous bound covering line_enc_base + size_vpss_line_buf_vpu33 (4 pipes) */
    uint64_t sz = (aw * 640ULL * lumaMult) + (ah * 512ULL * lumaMult) + 0x200000ULL;
    sz = (sz + 0xFFFULL) & ~0xFFFULL;
    if (sz < 0x300000ULL) sz = 0x300000ULL;
    if (sz > 0x2000000ULL) sz = 0x2000000ULL;
    return (uint32_t)sz;
}

/* SM8750 VPU35 encoder recon DPB buffer (HFI_BUFFER_DPB / BUF_SCRATCH_2 on PORT_BITSTREAM).
 * Per Linux mainline iris_vpu_buffer.c hfi_buffer_scratch2_enc():
 *   size = (oneRef * (num_ref + 3)) + 4096. */
static __inline uint32_t QcdxIrisCalcEncDpbBytesPure(uint32_t width, uint32_t height,
                                                     int is10Bit, uint32_t numRecon) {
    uint32_t oneRef = QcdxIrisCalcUbwcPlaneBytesPure(width, height, is10Bit);
    uint32_t n = (numRecon >= 1u && numRecon <= 4u) ? numRecon : 2u;
    uint64_t total = (uint64_t)oneRef * (uint64_t)(n + 3u) + 4096ULL;
    total = (total + 0xFFFULL) & ~0xFFFULL;
    if (total > QCDX_IRIS_MAX_DMA_ALLOC_BYTES) total = QCDX_IRIS_MAX_DMA_ALLOC_BYTES;
    return (uint32_t)total;
}

/* Map qcvidencarm64xum 0x4002 profile/level/rcMode enums to SM8750 HFI Gen2 (V4L2/LX) enums */
static __inline uint32_t QcdxIrisMapVedEncProfilePure(uint32_t codec, uint32_t vedProfile, int is10Bit) {
    if (codec == DX_VED_CODEC_HEVC_8BIT || codec == DX_VED_CODEC_HEVC_10BIT) {
        if (is10Bit || codec == DX_VED_CODEC_HEVC_10BIT || vedProfile == 2u) return 2u; /* HEVC_MAIN_10 */
        return 0u; /* HEVC_MAIN */
    }
    switch (vedProfile) {
    case 1u: return 0u;  /* H264_BASELINE */
    case 2u: return 2u;  /* H264_MAIN */
    case 3u: return 4u;  /* H264_HIGH */
    case 4u: return 4u;  /* H264_HIGH (qcvidencarm64xum maps eAVEncH264VProfile_High -> 4) */
    case 5u: return 17u; /* H264_CONSTRAINED_HIGH */
    default: return 4u;  /* H264_HIGH */
    }
}

static __inline uint32_t QcdxIrisMapVedEncLevelPure(uint32_t codec, uint32_t vedLevel,
                                                    uint32_t width, uint32_t height) {
    uint64_t px = (uint64_t)width * (uint64_t)height;
    if (codec == DX_VED_CODEC_HEVC_8BIT || codec == DX_VED_CODEC_HEVC_10BIT) {
        /* V4L2_MPEG_VIDEO_HEVC_LEVEL_1=0 .. LEVEL_6_2=12; min level 5.0 (7) or 5.1 (8) for 4K+ */
        uint32_t minLvl = (px > 1920ULL * 1088ULL) ? 8u : 7u;
        if (px > 4096ULL * 2160ULL) minLvl = 11u;
        uint32_t lvl = (vedLevel >= 1u && vedLevel <= 13u) ? (vedLevel - 1u) : minLvl;
        return (lvl < minLvl) ? minLvl : lvl;
    }
    /* V4L2_MPEG_VIDEO_H264_LEVEL_1_0=0 .. LEVEL_6_0=17; min level 4.1 (12) for 1080p, 5.1 (15) for 4K */
    uint32_t minLvl = (px > 1920ULL * 1088ULL) ? 15u : 12u;
    if (px > 4096ULL * 2160ULL) minLvl = 17u;
    uint32_t lvl = (vedLevel >= 1u && vedLevel <= 18u) ? (vedLevel - 1u) : minLvl;
    if (lvl > 17u) lvl = 17u;
    return (lvl < minLvl) ? minLvl : lvl;
}

static __inline uint32_t QcdxIrisDecodeVedBFramesPure(uint32_t rawWord) {
    /* Verified in qcvidencarm64xum.DLL (0x18001f860..0x18001f874):
     * ENC_FULL_CONFIG +0x144 packs bit 0 = enable/flag, bits [31:1] = numBFrames. */
    return rawWord >> 1;
}

static __inline uint32_t QcdxIrisClampEncBFramesPure(uint32_t reqBFrames, uint32_t stage,
                                                     int isHevc, uint32_t hfiProfile,
                                                     uint32_t width, uint32_t height) {
    /* SM8750 vpu35_4v.mbn / Linux iris_ctrls.c:
     * B-frames require STAGE_2 (VBR/CQP), non-Baseline H.264 (or HEVC), and <= 4K. */
    if (stage != 2u || (!isHevc && hfiProfile == 0u)) return 0u;
    if ((uint64_t)width * (uint64_t)height > 4096ULL * 2160ULL) return 0u;
    return (reqBFrames > 2u) ? 2u : reqBFrames;
}

static __inline uint32_t QcdxIrisPackCqpPure(uint32_t rawQp) {
    /* HFI_PROP_QP_PACKED: bits [26:24] = 0x7 (I/P/B enable), [23:16]=B, [15:8]=P, [7:0]=I.
     * Accepts either a single scalar QP (1..51) or pre-packed (qpB<<16)|(qpP<<8)|qpI. */
    uint32_t qpI = rawQp & 0xFFu;
    uint32_t qpP = (rawQp >> 8) & 0xFFu;
    uint32_t qpB = (rawQp >> 16) & 0xFFu;
    if (qpI == 0u) qpI = 20u;
    if (qpI > 51u) qpI = 51u;
    if (qpP == 0u) qpP = qpI;
    if (qpP > 51u) qpP = 51u;
    if (qpB == 0u) qpB = qpP;
    if (qpB > 51u) qpB = 51u;
    return (0x7u << 24) | (qpB << 16) | (qpP << 8) | qpI;
}

static __inline uint32_t QcdxIrisPackMinMaxQpPure(uint32_t qp) {
    /* HFI_PROP_MIN_QP_PACKED / HFI_PROP_MAX_QP_PACKED: [23:16]=B, [15:8]=P, [7:0]=I (1..51). */
    if (qp == 0u) return 0u;
    if (qp > 51u) qp = 51u;
    return (qp << 16) | (qp << 8) | qp;
}

static __inline uint32_t QcdxIrisMapVedEncRcModePure(uint32_t vedRcMode) {
    /* Verified live against qcvidencarm64xmfth2648480.DLL + qcvidencarm64xum.DLL (0x18001f9cc):
     * MFT CODECAPI_AVEncCommonRateControlMode (0=CBR, 1=PeakVBR, 2=VBR, 3=Quality/CQP) maps to
     * VED rawEsc+0x138 = 1, 2, 3, 4 respectively.
     * HFI Gen2: 0=VBR_CFR, 1=CBR_CFR, 2=CQ, 3=OFF (CQP), 4=CBR_VFR. */
    switch (vedRcMode) {
    case 0u: return 3u; /* OFF / CQP */
    case 1u: return 1u; /* MFT 0 (CBR) -> CBR_CFR (STAGE_1) */
    case 2u: return 0u; /* MFT 1 (PeakConstrainedVBR) -> VBR_CFR (STAGE_2) */
    case 3u: return 0u; /* MFT 2 (UnconstrainedVBR) -> VBR_CFR (STAGE_2) */
    case 4u: return 3u; /* MFT 3 (Quality / CQP) -> OFF / CQP (STAGE_2) */
    default: return 0u; /* VBR_CFR */
    }
}

/* Pack HFI_PROP_SIGNAL_COLOR_INFO (PAYLOAD_U32_PACK) matching Linux mainline
 * iris_hfi_gen2_packet.c:iris_hfi_gen2_get_color_info().
 * Standard values: BT.709 limited = (1, 1, 1, 0) -> 0x35010101;
 *                  BT.601 limited = (6, 6, 6, 0) -> 0x35060606;
 *                  BT.2020 PQ     = (9, 16, 9, 0) -> 0x35091009. */
static __inline uint32_t QcdxIrisPackColorInfoPure(uint32_t primaries, uint32_t transfer,
                                                   uint32_t matrix, int fullRange) {
    uint32_t videoFormat = 5u; /* Unspecified video format */
    uint32_t signalPresent = 1u;
    uint32_t descPresent = 1u;
    uint32_t rangeBit = fullRange ? 1u : 0u;
    return (matrix & 0xFFu) |
           ((transfer & 0xFFu) << 8) |
           ((primaries & 0xFFu) << 16) |
           ((descPresent & 1u) << 24) |
           ((rangeBit & 1u) << 25) |
           ((videoFormat & 7u) << 26) |
           ((signalPresent & 1u) << 29);
}

typedef struct qcdx_iris_enc_0x1003_info {
    uint64_t          timestamp;
    uint64_t          inputCookie;
    dx_ved_buf_desc_t inYuv;
    dx_ved_buf_desc_t inUv;
    dx_ved_buf_desc_t outBs;
    uint32_t          width;
    uint32_t          height;
    uint32_t          chromaDelta;
    uint32_t          encFlags;
    uint32_t          dynBitrate;
    uint32_t          dynQp;
    uint32_t          dynFlags;
    uint32_t          dynField2; /* +0x388 (v86 = v6[21]) */
    uint32_t          dynField3; /* +0x394 (v88 = v6[23]) */
    uint32_t          dynField4; /* +0x398 (v89 = v6[24]) */
    uint8_t           frameType;
    uint8_t           pad[3];
    uint32_t          reserved;
} qcdx_iris_enc_0x1003_info_t;

/* Exact qcvidencarm64xum.DLL / qcdxkm8480.sys VedCmdProcessFrame_Encode (0x1003, 0x408 B) parser:
 *   +0x40: uint64 timestamp (pts)
 *   +0x48: inYuvPlane0 (gpuVa at +0x48, lumaOffset at +0x50)
 *   +0x68: inYuvPlane1 (gpuVa at +0x68, chromaOffset at +0x70)
 *   +0x88: width, +0x8C: height
 *   +0x98: outBitstream (gpuVa at +0x98, offset at +0xA0, size at +0xB8)
 *   +0x118: uint64 inputCookie (echoed back in dx_ved_evt_encode_done_t +0x150 / esc+0x1D8)
 *   +0x368: frameType / forceIdr, +0x390: encFlags */
static __inline int QcdxIrisExtractEnc0x1003Pure(const uint8_t *cmdBytes, uint32_t cmdAvail,
                                                qcdx_iris_enc_0x1003_info_t *outInfo) {
    if (!cmdBytes || !outInfo || cmdAvail < DX_VED_PROCESS_FRAME_ENC_MIN_SIZE) return 0;
    QcdxIrisPureZero(outInfo, sizeof(*outInfo));
    QcdxIrisPureCopy(&outInfo->timestamp, cmdBytes + 0x40u, sizeof(uint64_t));
    if (cmdAvail >= 0x120u) {
        QcdxIrisPureCopy(&outInfo->inputCookie, cmdBytes + 0x118u, sizeof(uint64_t));
    }
    QcdxIrisPureCopy(&outInfo->inYuv.gpuVa, cmdBytes + 0x48u, sizeof(uint64_t));
    outInfo->inYuv.offset = QcdxIrisReadU32(cmdBytes + 0x50u);
    QcdxIrisPureCopy(&outInfo->inUv.gpuVa, cmdBytes + 0x68u, sizeof(uint64_t));
    outInfo->inUv.offset = QcdxIrisReadU32(cmdBytes + 0x70u);
    outInfo->width = QcdxIrisReadU32(cmdBytes + 0x88u);
    outInfo->height = QcdxIrisReadU32(cmdBytes + 0x8Cu);
    QcdxIrisPureCopy(&outInfo->outBs.gpuVa, cmdBytes + 0x98u, sizeof(uint64_t));
    outInfo->outBs.offset = QcdxIrisReadU32(cmdBytes + 0xA0u);
    outInfo->outBs.size = QcdxIrisReadU32(cmdBytes + 0xB8u);
    if (cmdAvail >= 0x36Cu) {
        outInfo->frameType = cmdBytes[0x368u];
    }
    if (cmdAvail >= 0x374u) {
        outInfo->dynBitrate = QcdxIrisReadU32(cmdBytes + 0x36Cu);
        outInfo->dynQp = QcdxIrisReadU32(cmdBytes + 0x370u);
    }
    if (cmdAvail >= 0x38Cu) {
        outInfo->dynFlags = QcdxIrisReadU32(cmdBytes + 0x384u);
        outInfo->dynField2 = QcdxIrisReadU32(cmdBytes + 0x388u);
    } else if (cmdAvail >= 0x388u) {
        outInfo->dynFlags = QcdxIrisReadU32(cmdBytes + 0x384u);
    }
    if (cmdAvail >= 0x394u) {
        outInfo->encFlags = QcdxIrisReadU32(cmdBytes + 0x390u);
    }
    if (cmdAvail >= 0x39Cu) {
        outInfo->dynField3 = QcdxIrisReadU32(cmdBytes + 0x394u);
        outInfo->dynField4 = QcdxIrisReadU32(cmdBytes + 0x398u);
    }
    if (!outInfo->inYuv.gpuVa || !outInfo->outBs.gpuVa) {
        return 0;
    }
    uint64_t yVa = outInfo->inYuv.gpuVa + (uint64_t)outInfo->inYuv.offset;
    uint64_t uvVa = outInfo->inUv.gpuVa + (uint64_t)outInfo->inUv.offset;
    if (outInfo->inUv.gpuVa && uvVa > yVa && (uvVa - yVa) < (uint64_t)QCDX_IRIS_MAX_DMA_ALLOC_BYTES) {
        outInfo->chromaDelta = (uint32_t)(uvVa - yVa);
    }
    return 1;
}

/* Extract leading Annex-B parameter-set NAL units (H.264: SPS=7/PPS=8; HEVC: VPS=32/SPS=33/PPS=34)
 * from a firmware-encoded IDR frame for DX_VED_EVT_SEQ_HDR_DONE (<= 0x200 B). */
static __inline uint32_t QcdxIrisExtractAnnexBSeqHdrPure(const uint8_t *bs, uint32_t bsLen,
                                                         int isHevc, uint8_t *outHdr,
                                                         uint32_t maxOut) {
    if (!bs || bsLen < 5u || !outHdr || maxOut == 0u) return 0u;
    uint32_t pos = 0u;
    uint32_t endParamPos = 0u;
    while (pos + 4u <= bsLen) {
        uint32_t scLen = 0u;
        if (bs[pos] == 0u && bs[pos + 1u] == 0u && bs[pos + 2u] == 0u && bs[pos + 3u] == 1u) {
            scLen = 4u;
        } else if (bs[pos] == 0u && bs[pos + 1u] == 0u && bs[pos + 2u] == 1u) {
            scLen = 3u;
        } else {
            pos++;
            continue;
        }
        uint32_t nalStart = pos + scLen;
        if (nalStart >= bsLen) break;
        uint32_t nextSc = bsLen;
        for (uint32_t j = nalStart + 1u; j + 3u <= bsLen; j++) {
            if (bs[j] == 0u && bs[j + 1u] == 0u &&
                (bs[j + 2u] == 1u || (j + 3u < bsLen && bs[j + 2u] == 0u && bs[j + 3u] == 1u))) {
                nextSc = j;
                break;
            }
        }
        int isParam = 0;
        if (isHevc) {
            uint8_t nalType = (uint8_t)((bs[nalStart] >> 1) & 0x3Fu);
            if (nalType == 32u || nalType == 33u || nalType == 34u) isParam = 1;
        } else {
            uint8_t nalType = (uint8_t)(bs[nalStart] & 0x1Fu);
            if (nalType == 7u || nalType == 8u) isParam = 1;
        }
        if (!isParam) {
            break;
        }
        endParamPos = nextSc;
        pos = nextSc;
    }
    if (endParamPos == 0u || endParamPos > maxOut) {
        return 0u;
    }
    QcdxIrisPureCopy(outHdr, bs, endParamPos);
    return endParamPos;
}

/* Fill a 0x108-byte QCT_VED_BUF_REQMT slot (offsets +0x8C..+0xAC read by qcvidencarm64xum.DLL) */
static __inline void QcdxIrisWriteU32Pure(uint8_t *dst, uint32_t v) {
    QcdxIrisPureCopy(dst, &v, sizeof(v));
}

static __inline void QcdxIrisFillQctBufReqmt108Pure(uint8_t slot[0x108],
                                                    uint32_t nSize,
                                                    uint32_t nAlign,
                                                    uint32_t nMinCount,
                                                    uint32_t nMaxCount,
                                                    uint32_t nActualCount,
                                                    uint32_t nPortType) {
    QcdxIrisPureZero(slot, 0x108u);
    QcdxIrisWriteU32Pure(slot + 0x8Cu, nSize);
    QcdxIrisWriteU32Pure(slot + 0x90u, nSize);
    QcdxIrisWriteU32Pure(slot + 0x94u, nAlign);
    QcdxIrisWriteU32Pure(slot + 0x98u, nSize);
    QcdxIrisWriteU32Pure(slot + 0x9Cu, nMinCount);
    QcdxIrisWriteU32Pure(slot + 0xA0u, nMaxCount);
    QcdxIrisWriteU32Pure(slot + 0xA4u, nActualCount);
    QcdxIrisWriteU32Pure(slot + 0xA8u, 0u);
    QcdxIrisWriteU32Pure(slot + 0xACu, nPortType);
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

typedef struct qcdx_iris_dec_0x1003_info {
    dx_ved_buf_desc_t inBs;
    dx_ved_buf_desc_t outYuv;
    uint32_t          codec;           /* DX_VED_CODEC_* */
    uint32_t          widthPx;
    uint32_t          heightPx;
    uint32_t          dpbTableValid;   /* bit 0 of dpbValid field */
    uint32_t          opbEnabled;      /* OPB output active */
    uint32_t          chromaDelta;     /* chromaOff - lumaOff when DPB slot provides both */
    uint32_t          picParamsOff;    /* +0x40 */
    uint32_t          picParamsLen;
    uint32_t          qmatrixOff;      /* +0x178 (H.264) / +0x128 (HEVC) / 0 (VP9/AV1) */
    uint32_t          qmatrixLen;
    uint32_t          av1TilesOff;     /* +0x15D8 (DXVA_Tile_AV1[]) for AV1, else 0 */
    uint32_t          av1NumTiles;     /* *(u32*)(cmdBytes + 0x15D4) for AV1, else 0 */
    uint8_t           currPicIdx;
    uint8_t           reserved[7];
} qcdx_iris_dec_0x1003_info_t;

/* Multi-codec VED_CMD_PROCESS_FRAME (0x1003) decoder command extractor.
 * Supports H.264 (0x14E0), HEVC (0x1728), VP9 (0x1368), and AV1 (>= 0x15E8),
 * plus session DPB[64] VA/chromaDelta caching for Frame 1+ when dpbValid == 0. */
static __inline int QcdxIrisExtractDecode0x1003ExPure(const uint8_t *cmdBytes, uint32_t cmdAvail,
                                                      uint32_t sessionCodec,
                                                      uint64_t cachedDpbVa[64],
                                                      uint32_t cachedDpbChromaDelta[64],
                                                      qcdx_iris_dec_0x1003_info_t *outInfo) {
    if (!cmdBytes || !outInfo || cmdAvail < sizeof(ved_cmd_hdr_t)) return 0;
    QcdxIrisPureZero(outInfo, sizeof(*outInfo));

    const ved_cmd_hdr_t *ch = (const ved_cmd_hdr_t *)cmdBytes;
    if (ch->major != QCT_VED_API_MAJOR || ch->minor != QCT_VED_API_MINOR ||
        ch->cmdId != VED_CMD_PROCESS_FRAME ||
        ch->cmdSize < DX_VED_PROCESS_FRAME_DEC_MIN_SIZE || ch->cmdSize > cmdAvail) {
        return 0;
    }

    uint32_t codec = sessionCodec;
    if (ch->cmdSize == DX_VED_PROCESS_FRAME_DEC_VP9_SIZE) {
        if (codec != DX_VED_CODEC_VP9_8BIT && codec != DX_VED_CODEC_VP9_10BIT) {
            codec = DX_VED_CODEC_VP9_8BIT;
        }
    } else if (ch->cmdSize == DX_VED_PROCESS_FRAME_DEC_HEVC_SIZE) {
        if (codec != DX_VED_CODEC_HEVC_8BIT && codec != DX_VED_CODEC_HEVC_10BIT) {
            codec = DX_VED_CODEC_HEVC_8BIT;
        }
    } else if (ch->cmdSize == DX_VED_PROCESS_FRAME_DEC_H264_SIZE) {
        codec = DX_VED_CODEC_H264;
    } else if (ch->cmdSize >= DX_VED_PROCESS_FRAME_DEC_AV1_MIN && codec == DX_VED_CODEC_AV1) {
        codec = DX_VED_CODEC_AV1;
    }

    uint32_t currPicOff = 0x44u;
    uint32_t bsOff = 0x2D8u;
    uint32_t dpbValidOff = 0x358u;
    uint32_t dpbOff = 0x360u;
    uint32_t opbOff = 0x1360u;
    uint32_t opbEn0 = 0x1440u;
    uint32_t opbEn1 = 0x13D0u;
    uint32_t picLen = 0x138u;
    uint32_t qmatOff = 0x178u;
    uint32_t qmatLen = 0x100u;

    if (codec == DX_VED_CODEC_HEVC_8BIT || codec == DX_VED_CODEC_HEVC_10BIT) {
        if (ch->cmdSize < 0x1690u) return 0;
        currPicOff  = 0x46u;
        bsOff       = 0x520u;
        dpbValidOff = 0x5A0u;
        dpbOff      = 0x5A8u;
        opbOff      = 0x15A8u;
        opbEn0      = 0x1688u;
        opbEn1      = 0x1618u;
        picLen      = 0xE8u;
        qmatOff     = 0x128u;
        qmatLen     = 0x3E8u;
    } else if (codec == DX_VED_CODEC_VP9_8BIT || codec == DX_VED_CODEC_VP9_10BIT) {
        if (ch->cmdSize < DX_VED_PROCESS_FRAME_DEC_VP9_SIZE) return 0;
        currPicOff  = 0x40u;
        bsOff       = 0x160u;
        dpbValidOff = 0x1E0u;
        dpbOff      = 0x1E8u;
        opbOff      = 0x11E8u;
        opbEn0      = 0x12C8u;
        opbEn1      = 0x1258u;
        picLen      = 0x110u;
        qmatOff     = 0u;
        qmatLen     = 0u;
    } else if (codec == DX_VED_CODEC_AV1) {
        if (ch->cmdSize < DX_VED_PROCESS_FRAME_DEC_AV1_MIN) return 0;
        currPicOff  = 0x50u;
        bsOff       = 0x3D0u;
        dpbValidOff = 0x450u;
        dpbOff      = 0x458u;
        opbOff      = 0x1458u;
        opbEn0      = 0x1538u;
        opbEn1      = 0x14C8u;
        picLen      = 0x390u;
        qmatOff     = 0u;
        qmatLen     = 0u;
    } else {
        /* H.264 default (allow >= 0x1378 for minimal unit-test synthetic packets) */
        if (ch->cmdSize < 0x1378u) return 0;
    }

    /* Input bitstream descriptor: +0x00 gpuVa, +0x08 baseOff, +0x20 allocSz, +0x24 dataSz, +0x28 dataOff */
    QcdxIrisPureCopy(&outInfo->inBs, cmdBytes + bsOff, sizeof(outInfo->inBs));
    uint32_t allocSz = QcdxIrisReadU32(cmdBytes + bsOff + 0x20u);
    uint32_t dataSz  = (bsOff + 0x28u <= ch->cmdSize) ? QcdxIrisReadU32(cmdBytes + bsOff + 0x24u) : 0u;
    uint32_t dataOff = (bsOff + 0x2Cu <= ch->cmdSize) ? QcdxIrisReadU32(cmdBytes + bsOff + 0x28u) : 0u;
    if (dataSz != 0u) {
        outInfo->inBs.offset += dataOff;
        outInfo->inBs.size = dataSz;
    } else if (allocSz != 0u) {
        outInfo->inBs.size = allocSz;
    }

    uint8_t currPicRaw = cmdBytes[currPicOff];
    uint8_t currPic = (uint8_t)(currPicRaw & 0x7Fu);
    uint32_t dpbValid = QcdxIrisReadU32(cmdBytes + dpbValidOff) & 1u;

    /* Update session DPB[64] cache whenever dpbValid == 1 (Frame 0 or DPB rebind) */
    if (cachedDpbVa && dpbValid && (dpbOff + 64u * 0x40u <= ch->cmdSize)) {
        for (uint32_t i = 0u; i < 64u; i++) {
            uint32_t sOff = dpbOff + i * 0x40u;
            uint64_t lVa = 0ULL;
            QcdxIrisPureCopy(&lVa, cmdBytes + sOff, sizeof(lVa));
            uint32_t lOff = QcdxIrisReadU32(cmdBytes + sOff + 0x08u);
            uint32_t cOff = QcdxIrisReadU32(cmdBytes + sOff + 0x28u);
            cachedDpbVa[i] = lVa ? (lVa + (uint64_t)lOff) : 0ULL;
            if (cachedDpbChromaDelta) {
                cachedDpbChromaDelta[i] = (lVa && cOff > lOff) ? (cOff - lOff) : 0u;
            }
        }
    }

    uint32_t opbEn = 0u;
    if (opbEn0 + 4u <= ch->cmdSize && (QcdxIrisReadU32(cmdBytes + opbEn0) & 1u)) opbEn = 1u;
    if (opbEn1 + 4u <= ch->cmdSize && (QcdxIrisReadU32(cmdBytes + opbEn1) & 1u)) opbEn = 1u;

    /* Resolve output YUV: OPB descriptor when populated, else DPB[currPic], else cached DPB[currPic] */
    QcdxIrisPureCopy(&outInfo->outYuv, cmdBytes + opbOff, sizeof(outInfo->outYuv));
    if (outInfo->outYuv.gpuVa != 0ULL) {
        opbEn = 1u;
    } else {
        uint32_t slotIdx = (uint32_t)(currPic & 0x3Fu);
        uint32_t slotOff = dpbOff + slotIdx * 0x40u;
        uint64_t lumaVa = 0ULL;
        uint32_t lumaOff = 0u, chromaOff = 0u;
        if (slotOff + 0x30u <= ch->cmdSize) {
            QcdxIrisPureCopy(&lumaVa, cmdBytes + slotOff, sizeof(lumaVa));
            lumaOff = QcdxIrisReadU32(cmdBytes + slotOff + 0x08u);
            chromaOff = QcdxIrisReadU32(cmdBytes + slotOff + 0x28u);
        }
        if (lumaVa != 0ULL) {
            uint32_t cDelta = (chromaOff > lumaOff) ? (chromaOff - lumaOff) : 0u;
            outInfo->outYuv.gpuVa = lumaVa;
            outInfo->outYuv.offset = lumaOff;
            outInfo->outYuv.size = cDelta ? (cDelta + cDelta / 2u) : 0u;
            outInfo->chromaDelta = cDelta;
            if (cachedDpbVa && cachedDpbVa[slotIdx] == 0ULL) {
                cachedDpbVa[slotIdx] = lumaVa + (uint64_t)lumaOff;
                if (cachedDpbChromaDelta) cachedDpbChromaDelta[slotIdx] = cDelta;
            }
        } else if (cachedDpbVa && cachedDpbVa[slotIdx] != 0ULL) {
            uint32_t cDelta = cachedDpbChromaDelta ? cachedDpbChromaDelta[slotIdx] : 0u;
            outInfo->outYuv.gpuVa = cachedDpbVa[slotIdx];
            outInfo->outYuv.offset = 0u;
            outInfo->outYuv.size = cDelta ? (cDelta + cDelta / 2u) : 0u;
            outInfo->chromaDelta = cDelta;
        }
    }
    if (outInfo->outYuv.gpuVa == 0ULL && codec == DX_VED_CODEC_H264 && ch->cmdSize >= 0x1454u) {
        uint64_t dstVa = 0ULL;
        QcdxIrisPureCopy(&dstVa, cmdBytes + 0x1448u, sizeof(dstVa));
        if (dstVa != 0ULL) {
            outInfo->outYuv.gpuVa = dstVa;
            outInfo->outYuv.offset = 0u;
            outInfo->outYuv.size = 0u;
        }
    }

    /* Strict rejection of missing input/output GPU VA: NEVER overwrite input bitstream! */
    if (outInfo->inBs.gpuVa == 0ULL || outInfo->outYuv.gpuVa == 0ULL ||
        (outInfo->outYuv.gpuVa + outInfo->outYuv.offset) == (outInfo->inBs.gpuVa + outInfo->inBs.offset)) {
        return 0;
    }

    uint32_t wPx = 0u, hPx = 0u;
    if (codec == DX_VED_CODEC_H264) {
        uint16_t mbsW = QcdxIrisReadU16(cmdBytes + 0x40u);
        uint16_t mbsH = QcdxIrisReadU16(cmdBytes + 0x42u);
        wPx = ((uint32_t)mbsW + 1u) * 16u;
        hPx = ((uint32_t)mbsH + 1u) * 16u;
    } else if (codec == DX_VED_CODEC_HEVC_8BIT || codec == DX_VED_CODEC_HEVC_10BIT) {
        uint16_t wCb = QcdxIrisReadU16(cmdBytes + 0x40u);
        uint16_t hCb = QcdxIrisReadU16(cmdBytes + 0x42u);
        uint32_t shift = (uint32_t)(cmdBytes[0x48u] & 7u) + 3u;
        wPx = (uint32_t)wCb << shift;
        hPx = (uint32_t)hCb << shift;
    } else if (codec == DX_VED_CODEC_VP9_8BIT || codec == DX_VED_CODEC_VP9_10BIT) {
        wPx = QcdxIrisReadU32(cmdBytes + 0x44u);
        hPx = QcdxIrisReadU32(cmdBytes + 0x48u);
    } else if (codec == DX_VED_CODEC_AV1) {
        wPx = QcdxIrisReadU32(cmdBytes + 0x40u);
        hPx = QcdxIrisReadU32(cmdBytes + 0x44u);
        if (ch->cmdSize >= 0x15D8u) {
            uint32_t nTiles = QcdxIrisReadU32(cmdBytes + 0x15D4u);
            if (nTiles > 0u && nTiles <= ((ch->cmdSize - 0x15D8u) >> 4)) {
                outInfo->av1TilesOff = 0x15D8u;
                outInfo->av1NumTiles = nTiles;
            }
        }
    }

    outInfo->codec = codec;
    outInfo->widthPx = wPx;
    outInfo->heightPx = hPx;
    outInfo->dpbTableValid = dpbValid;
    outInfo->opbEnabled = opbEn;
    outInfo->picParamsOff = 0x40u;
    outInfo->picParamsLen = picLen;
    outInfo->qmatrixOff = qmatOff;
    outInfo->qmatrixLen = qmatLen;
    outInfo->currPicIdx = currPicRaw;
    return 1;
}

/* Compatibility wrapper for H.264 single-frame callers & existing unit tests */
static __inline int QcdxIrisExtractDecode0x1003Pure(const uint8_t *cmdBytes, uint32_t cmdAvail,
                                                    dx_ved_buf_desc_t *outInBs,
                                                    dx_ved_buf_desc_t *outOpbYuv,
                                                    uint32_t *outWidthPx,
                                                    uint32_t *outHeightPx,
                                                    uint8_t *outCurrPicIdx,
                                                    uint32_t *outPicParamsValid) {
    if (!cmdBytes || !outInBs || !outOpbYuv) return 0;
    qcdx_iris_dec_0x1003_info_t info;
    if (!QcdxIrisExtractDecode0x1003ExPure(cmdBytes, cmdAvail, DX_VED_CODEC_H264, NULL, NULL, &info)) {
        return 0;
    }
    *outInBs = info.inBs;
    *outOpbYuv = info.outYuv;
    if (outWidthPx) *outWidthPx = info.widthPx;
    if (outHeightPx) *outHeightPx = info.heightPx;
    if (outCurrPicIdx) *outCurrPicIdx = info.currPicIdx;
    if (outPicParamsValid) *outPicParamsValid = info.dpbTableValid;
    return 1;
}

/* ---- Dynamic DVFS & Adaptive Polling Pure C17 Helpers (SM8750 Iris VPU35) ---- */

/* Select the lowest SM8750 Taycan Elu PLL0 OPP (720/1014/1260/1332/1600/1710/1890 MHz)
 * sufficient for the aggregate weighted pixel throughput across active video sessions.
 *   <= 136 Mpx/s (1080p60 8-bit)        ->  720 MHz (no RPMh boost needed)
 *   <= 290 Mpx/s (4K30 / 1080p120)      -> 1014 MHz
 *   <= 540 Mpx/s (4K60 SDR)             -> 1332 MHz
 *   <= 830 Mpx/s (4K60 10-bit/AV1/enc)  -> 1600 MHz
 *   <= 1160 Mpx/s (4K120 / 8K30)        -> 1710 MHz
 *   >  1160 Mpx/s (8K60 / 4K+ encode)   -> 1890 MHz
 * Clamped to maxPllMhz (from IrisVpuPllMhz registry parameter). */
static __inline uint32_t QcdxIrisComputeTargetPllMhzPure(uint64_t weightedPxPerSec,
                                                         uint32_t maxPllMhz) {
    if (maxPllMhz <= 720u) return 720u;
    uint32_t target = 720u;
    if (weightedPxPerSec > 1160000000ULL)      target = 1890u;
    else if (weightedPxPerSec > 830000000ULL)  target = 1710u;
    else if (weightedPxPerSec > 540000000ULL)  target = 1600u;
    else if (weightedPxPerSec > 290000000ULL)  target = 1332u;
    else if (weightedPxPerSec > 136000000ULL)  target = 1014u;
    else                                       target = 720u;
    if (target > maxPllMhz) {
        if (maxPllMhz >= 1890u)      target = 1890u;
        else if (maxPllMhz >= 1710u) target = 1710u;
        else if (maxPllMhz >= 1600u) target = 1600u;
        else if (maxPllMhz >= 1332u) target = 1332u;
        else if (maxPllMhz >= 1260u) target = 1260u;
        else if (maxPllMhz >= 1014u) target = 1014u;
        else                         target = 720u;
    }
    return target;
}

static __inline uint64_t QcdxIrisComputeTargetBwBytesPure(uint32_t pllMhz) {
    if (pllMhz >= 1890u) return 8000000000ULL;
    if (pllMhz >= 1710u) return 7000000000ULL;
    if (pllMhz >= 1600u) return 6000000000ULL;
    if (pllMhz >= 1332u) return 4000000000ULL;
    if (pllMhz >= 1014u) return 2500000000ULL;
    return 0ULL;
}

/* Compute adaptive completion wait (us) and micro-spin budget (us).
 * Eliminates the 500 us KeStallExecutionProcessor busy-spin on all normal workloads
 * (<= 4K60 / <= 1600 MHz) and scales wakeup intervals with VPU load + empty poll backoff. */
static __inline uint32_t QcdxIrisComputePollDelayUsPure(uint32_t currentPllMhz,
                                                        uint32_t emptyPolls,
                                                        uint32_t *spinUsOut) {
    uint32_t spinUs = 0u;
    uint32_t waitUs = 500u;
    if (currentPllMhz >= 1710u) {
        /* 8K / 4K120 high-throughput burst: tiny 60 us spin on first poll, 120..500 us backoff */
        spinUs = (emptyPolls == 0u) ? 60u : 0u;
        if (emptyPolls == 0u)      waitUs = 120u;
        else if (emptyPolls <= 2u) waitUs = 250u;
        else                       waitUs = 500u;
    } else if (currentPllMhz >= 1260u) {
        /* 4K60 / 4K HDR / encode: zero busy-spin, 250..800 us backoff */
        spinUs = 0u;
        if (emptyPolls == 0u)      waitUs = 250u;
        else if (emptyPolls <= 2u) waitUs = 500u;
        else                       waitUs = 800u;
    } else {
        /* <= 1080p60 / 4K30 (720/1014 MHz): zero busy-spin, 500..1500 us backoff (~1-2 wakeups/frame) */
        spinUs = 0u;
        if (emptyPolls == 0u)      waitUs = 500u;
        else if (emptyPolls <= 2u) waitUs = 1000u;
        else                       waitUs = 1500u;
    }
    if (spinUsOut) *spinUsOut = spinUs;
    return waitUs;
}

#ifndef QCDX_HOST_TEST
typedef struct QCDX_ADAPTER QCDX_ADAPTER;
typedef struct QCDX_DMA QCDX_DMA;
typedef struct QCDX_JOB QCDX_JOB;

VOID QcdxIrisPopulateAdapterVideoInfo(qct_video_info2_t *out);
NTSTATUS QcdxIrisHandleInfoEscape(QCDX_ADAPTER *a, qct_escape_dada_iris_info_t *info);
NTSTATUS QcdxIrisHandleVedEscape(QCDX_ADAPTER *a, PVOID ownerDevice, PVOID buf, ULONG size, qct_escape_header_t *hdr);
NTSTATUS QcdxIrisSubmitVideo(QCDX_ADAPTER *a, const QCDX_DMA *dma);
NTSTATUS QcdxIrisSubmitVideoAsync(QCDX_ADAPTER *a, QCDX_JOB *job, BOOLEAN *deferredOut);
ULONG QcdxIrisPollVideoCompletions(QCDX_ADAPTER *a, BOOLEAN waitShort, ULONG *inFlightOut);
VOID QcdxIrisCheckIdleCollapse(QCDX_ADAPTER *a, ULONG *nextTimeoutMsOut);
VOID QcdxIrisDrainAllVideo(QCDX_ADAPTER *a);
VOID QcdxIrisCleanupOwner(QCDX_ADAPTER *a, PVOID ownerDevice, PVOID ownerProcess);
VOID QcdxIrisShutdown(QCDX_ADAPTER *a);
#endif

#endif /* QCDX_IRIS_VPU_H */
/*
 * Qualcomm Adreno WDDM KMD <-> UMD ABI Definitions (qcdxkm8480.sys v32.x / A8x / A7x)
 *
 * Derived directly from reverse engineering of:
 *   - qcdxkm8480.sys (ImageBase 0x140000000)
 *   - libgsluser.dll, qcvkarm64xum.dll, qcdx12arm64xum.dll, qcdx11arm64xum.dll (ImageBase 0x180000000)
 *
 * Must match docs/QCOM_ADRENO_KMD_UMD_ABI.md byte-for-byte.
 * Dual-compatible with host C17 and ARM64 Windows _KERNEL_MODE C17, with zero implicit padding (-Wpadded).
 */

#ifndef QCDX_ABI_H
#define QCDX_ABI_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__cplusplus)
#define QCT_STATIC_ASSERT(cond, msg) static_assert((cond), msg)
#else
#define QCT_STATIC_ASSERT(cond, msg) _Static_assert((cond), msg)
#endif

/* =========================================================================
 * 1. Core ABI Versions, PnP IDs, Chip IDs, and Top-Level Constants
 * ========================================================================= */

#define QCT_ABI_MAJOR                       4u
#define QCT_ABI_MINOR                       0x3Fu /* 63 */
#define QCT_ABI_MINOR_AQE_MIN               0x39u /* 57 */

#define QCT_PNP_VENDOR_ID_QCOM              0x4D4F4351u /* "QCOM" little-endian (KMTQAITYPE_PHYSICALADAPTERDEVICEIDS) */

#define QCT_UMDRIVERPRIVATE_SIZE            0x730u /* 1840 bytes */
#define QCT_UMDRIVERPRIVATE_ENGINE_COUNT    8u
#define QCT_UMDRIVERPRIVATE_ENGINE_SIZE     48u
#define QCT_UMDRIVERPRIVATE_MPO_SIZE        0x190u /* 400 bytes */
#define QCT_UMDRIVERPRIVATE_MPO_VERSION     1u
#define QCT_UMDRIVERPRIVATE_MPO_PAYLOAD_SIZE 0x160u /* 352 bytes (copied by qcdx11arm64xum from +0x30) */
#define QCT_UMDRIVERPRIVATE_MPO_CAPS        QCT_UMDRIVERPRIVATE_MPO_PAYLOAD_SIZE

/* qct_mpo_group_caps_t.overlayCaps bits (mapped by qcdx11arm64xum GetMultiPlaneOverlayGroupCaps) */
#define QCT_MPO_CAP_VERTICAL_FLIP           (1u << 1) /* 0x002 */
#define QCT_MPO_CAP_HORIZONTAL_FLIP         (1u << 2) /* 0x004 */
#define QCT_MPO_CAP_DEINTERLACE             (1u << 3) /* 0x008 */
#define QCT_MPO_CAP_RGB                     (1u << 5) /* 0x020 */
#define QCT_MPO_CAP_YUV                     (1u << 6) /* 0x040 */
#define QCT_MPO_CAP_BILINEAR_FILTER         (1u << 7) /* 0x080 */
#define QCT_MPO_CAP_HIGH_FILTER             (1u << 8) /* 0x100 */

#define QCT_ADAPTER_STRUCT_VERSION          1u

/* Chip Families (engines[i].chipFamily) */
enum qct_chip_family {
    QCT_CHIP_FAMILY_UNKNOWN = 0,
    QCT_CHIP_FAMILY_LEGACY  = 1,
    QCT_CHIP_FAMILY_A5X     = 5,
    QCT_CHIP_FAMILY_A6X     = 6,
    QCT_CHIP_FAMILY_A8X     = 7  /* Shared Family 7 / A7x-A8x tier (Adreno 830 / 8440 / 8480) */
};

/* Chip IDs (engines[i].chipId) & Memory */
#define QCT_CHIP_ID_ADRENO_830              0x0070D500u /* SM8750 / Adreno 830 */
#define QCT_CHIP_ID_ADRENO_8440             0x0070D600u
#define QCT_CHIP_ID_ADRENO_8480             0x0070D700u /* Glymur / X2 */

#define QCT_GMEM_SIZE_ADRENO_830            0x00C00000u /* 12 MiB */

/*
 * Qualcomm internal rev_id (UMDRIVERPRIVATE.engines[0].chipRevId at +0x014) vs
 * GSL chip_id (gsl_devinfo_ext_t.chip_id translated by libgsluser conv_revid_to_chipid):
 *   - engines[0].chipRevId takes a rev_id code, NOT GSL chip_id (0x44050001).
 *   - qcvkarm64xum.dll (0x180110270) maps GSL 0x44050001 -> (family=7, chipId=0x70D500, rev_id=0xD5000014).
 *   - qcdx8480 libgsluser.dll (0x1802B0838) includes A7x/A8x rev_ids 0xD3..0xD7 (omits 0xD5..).
 */
#define QCT_REVID_ADRENO_810_R1             0xD310010Au
#define QCT_REVID_ADRENO_810_R2             0xD310020Au
#define QCT_REVID_ADRENO_830_R0             0xD500000Au /* qcvkarm64xum 0x180110270 */
#define QCT_REVID_ADRENO_830_R1             0xD5000014u /* qcvkarm64xum 0x180110270 */
#define QCT_REVID_ADRENO_8440_R1            0xD600010Au
#define QCT_REVID_ADRENO_8480_R1            0xD700010Au
#define QCT_REVID_ADRENO_8480_R1_1          0xD7000114u

#define QCT_GSL_CHIP_ID_ADRENO_810          0x44030A10u
#define QCT_GSL_CHIP_ID_ADRENO_830          0x44050001u
#define QCT_GSL_CHIP_ID_ADRENO_8440         0x44060010u
#define QCT_GSL_CHIP_ID_ADRENO_8480         0x44070011u

/* GPU VA Mode values (qct_umdriverprivate_t.gpuVaMode at +0x3C0) */
#define QCT_GPUVA_MODE_39BIT_DEFAULT        0u  /* libgsluser reserves [0x140000000, +512M), vaMax=lpMaxAppAddr */
#define QCT_GPUVA_MODE_SKIP_RESERVE         2u  /* libgsluser skips VirtualAlloc, vaMin=0x160000000, vaMax=lpMaxAppAddr */
#define QCT_GPUVA_MODE_47BIT                47u /* libgsluser forces VirtualAlloc(0x7FFF00000000) & vaMax=0x7FFEFFFFFFFF */
#define QCT_GPUVA_MODE_48BIT                48u /* libgsluser uses [0x800000000000, 0xFFFEFFFFFFFF] */
#define QCT_GPUVA_MODE_NON_SVM_39BIT        49u /* >48 disables DX12 SVM VirtualAlloc2 (0x18002b3d0) & leaves [vaMin,vaMax]=0 for 39-bit SMMUv2 */

/* Engine Flags (qct_umdriverprivate_engine_t.engineFlags) */
#define QCT_ENGINE_FLAG_HW_SCHEDULING       (1u << 0)
#define QCT_ENGINE_FLAG_NATIVE_FENCE        (1u << 1)
#define QCT_ENGINE_FLAG_BIT1                QCT_ENGINE_FLAG_NATIVE_FENCE
#define QCT_ENGINE_FLAG_BIT2                (1u << 2)

/* Adapter featureFlags (+0x5AC) & hwFeatureBits (+0x3C4) */
#define QCT_ADAPTER_FEATURE_BASE_MASK       0x0000645Fu
#define QCT_ADAPTER_FEATURE_BIT5            (1u << 5)
#define QCT_ADAPTER_FEATURE_BIT7            (1u << 7)
#define QCT_ADAPTER_FEATURE_BIT8            (1u << 8)
#define QCT_ADAPTER_FEATURE_BIT9            (1u << 9)
#define QCT_ADAPTER_FEATURE_BIT11           (1u << 11)
#define QCT_ADAPTER_FEATURE_BIT12           (1u << 12)
#define QCT_ADAPTER_FEATURE_BIT15           (1u << 15)
#define QCT_ADAPTER_FEATURE_BIT17           (1u << 17)
#define QCT_ADAPTER_FEATURE_BIT18           (1u << 18)
#define QCT_ADAPTER_FEATURE_BIT19           (1u << 19) /* VideoSandboxingSupport */
#define QCT_ADAPTER_FEATURE_BIT20           (1u << 20) /* EnableVideoIntBufferOptSupport */

#define QCT_HW_FEATURE_BIT2                 (1u << 2)

/* Secure Mem Flags (+0x438) */
#define QCT_SECUREMEM_FLAG_SUPPORTED        (1u << 0)
#define QCT_SECUREMEM_FLAG_ENABLED          (1u << 1)
#define QCT_SECUREMEM_FLAG_BIT2             (1u << 2)

/* =========================================================================
 * 2. DXGKQAITYPE_UMDRIVERPRIVATE Structures (1840 B & 400 B MPO)
 * ========================================================================= */

typedef struct qct_umdriverprivate_engine {
    uint32_t chipFamily;        /* +0x00 */
    uint32_t chipId;            /* +0x04 */
    uint32_t chipRevId;         /* +0x08: Qualcomm rev_id (NOT GSL chip_id) */
    uint32_t engineFlags;       /* +0x0C */
    uint8_t  reservedEngine[32];/* +0x10..+0x2F */
} qct_umdriverprivate_engine_t;

QCT_STATIC_ASSERT(sizeof(qct_umdriverprivate_engine_t) == QCT_UMDRIVERPRIVATE_ENGINE_SIZE,
                  "qct_umdriverprivate_engine_t must be 48 bytes");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_engine_t, chipFamily) == 0x00, "engine.chipFamily");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_engine_t, chipId) == 0x04, "engine.chipId");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_engine_t, chipRevId) == 0x08, "engine.chipRevId");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_engine_t, engineFlags) == 0x0C, "engine.engineFlags");

typedef struct qct_umdriverprivate {
    uint32_t size;                      /* +0x000: 1840 (0x730) */
    uint32_t abiMajor;                  /* +0x004: 4 */
    uint32_t abiMinor;                  /* +0x008: 0x3F (63) */
    qct_umdriverprivate_engine_t engines[QCT_UMDRIVERPRIVATE_ENGINE_COUNT]; /* +0x00C..+0x18B */
    uint32_t adapterStructVersion;      /* +0x18C: 1 */
    uint32_t gmemSizeBytes;             /* +0x190: e.g. 0xC00000 (12 MiB) */
    uint32_t systemMemSizeMb;           /* +0x194 */
    uint32_t activeEngineMask;          /* +0x198 */
    uint16_t sqeUcodeVer;               /* +0x19C: SQE/PFP ucode ver -> gsl_devinfo_ext+0x38 */
    uint16_t meUcodeVer;                /* +0x19E: ME ucode ver -> gsl_devinfo_ext+0x34 */
    uint8_t  videoAdapterInfo[372];     /* +0x1A0..+0x313 */
    uint32_t videoTrailingZero;         /* +0x314 */
    uint32_t displayCaps;               /* +0x318 */
    uint8_t  reserved_31c[60];          /* +0x31C..+0x357 */
    uint32_t gmemBaseAddr;              /* +0x358 */
    uint32_t cuSimdInfo;                /* +0x35C: Qualcomm ChipInfoFamily (qcdx11 DxgiCheckMPOColorSpaceSupport) */
    uint32_t memCfgCaps;                /* +0x360 */
    uint32_t gmemFlags;                 /* +0x364 */
    uint8_t  hwProductInfo[20];         /* +0x368..+0x37B */
    uint32_t simdConfig;                /* +0x37C */
    uint32_t shaderCoreMask;            /* +0x380 */
    uint32_t gpuRegBase;                /* +0x384 */
    uint32_t highestBankBit;            /* +0x388 */
    uint32_t gpuMaxFreqKhz;             /* +0x38C */
    uint32_t numShaderPipes;            /* +0x390 */
    uint32_t timerCaps;                 /* +0x394 */
    uint32_t qpcFreqKhz;                /* +0x398 */
    uint32_t alwaysOnTimerKhz;          /* +0x39C */
    uint32_t ucodeVersionCaps;          /* +0x3A0 */
    uint32_t reserved_3a4;              /* +0x3A4 */
    uint64_t gpuVaBase;                 /* +0x3A8 */
    uint32_t gpuVaApertureInfoLo;       /* +0x3B0: copied to gsl_devinfo_ext+80 */
    uint32_t gpuVaApertureInfoHi;       /* +0x3B4: copied to gsl_devinfo_ext+84 */
    uint64_t gpuVaRangeSize;            /* +0x3B8 */
    uint32_t gpuVaMode;                 /* +0x3C0: VA bit width - 1 (47, 48, 2, or 0) */
    uint32_t hwFeatureBits;             /* +0x3C4 */
    uint32_t smmuCaps;                  /* +0x3C8 */
    uint32_t preemptionCaps;            /* +0x3CC */
    uint8_t  reserved_3d0[92];          /* +0x3D0..+0x42B */
    uint32_t secureMemSize;             /* +0x42C */
    uint32_t secureMemParam0;           /* +0x430 */
    uint32_t secureMemParam1;           /* +0x434 */
    uint32_t secureMemFlags;            /* +0x438 */
    uint32_t secureMemAddrLo;           /* +0x43C (unaligned 64-bit split) */
    uint32_t secureMemAddrHi;           /* +0x440 */
    uint8_t  reserved_444[32];          /* +0x444..+0x463 */
    uint32_t wddmCaps0;                 /* +0x464 */
    uint32_t wddmCaps1;                 /* +0x468 */
    uint8_t  reserved_46c[320];         /* +0x46C..+0x5AB */
    uint32_t featureFlags;              /* +0x5AC */
    uint32_t wddmVersion;               /* +0x5B0 */
    uint8_t  reserved_5b4[100];         /* +0x5B4..+0x617 */
    uint32_t extraFlags;                /* +0x618 */
    uint8_t  reserved_61c[16];          /* +0x61C..+0x62B */
    char     registryPathAnsi[260];     /* +0x62C..+0x72F */
} qct_umdriverprivate_t;

QCT_STATIC_ASSERT(sizeof(qct_umdriverprivate_t) == QCT_UMDRIVERPRIVATE_SIZE,
                  "qct_umdriverprivate_t must be 1840 bytes (0x730)");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, size) == 0x000, "umdpriv.size");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, abiMajor) == 0x004, "umdpriv.abiMajor");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, abiMinor) == 0x008, "umdpriv.abiMinor");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, engines) == 0x00C, "umdpriv.engines");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, adapterStructVersion) == 0x18C, "umdpriv.adapterStructVersion");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, gmemSizeBytes) == 0x190, "umdpriv.gmemSizeBytes");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, systemMemSizeMb) == 0x194, "umdpriv.systemMemSizeMb");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, activeEngineMask) == 0x198, "umdpriv.activeEngineMask");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, sqeUcodeVer) == 0x19C, "umdpriv.sqeUcodeVer");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, meUcodeVer) == 0x19E, "umdpriv.meUcodeVer");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, videoAdapterInfo) == 0x1A0, "umdpriv.videoAdapterInfo");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, videoTrailingZero) == 0x314, "umdpriv.videoTrailingZero");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, displayCaps) == 0x318, "umdpriv.displayCaps");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, gmemBaseAddr) == 0x358, "umdpriv.gmemBaseAddr");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, cuSimdInfo) == 0x35C, "umdpriv.cuSimdInfo");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, memCfgCaps) == 0x360, "umdpriv.memCfgCaps");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, gmemFlags) == 0x364, "umdpriv.gmemFlags");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, hwProductInfo) == 0x368, "umdpriv.hwProductInfo");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, simdConfig) == 0x37C, "umdpriv.simdConfig");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, shaderCoreMask) == 0x380, "umdpriv.shaderCoreMask");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, gpuRegBase) == 0x384, "umdpriv.gpuRegBase");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, highestBankBit) == 0x388, "umdpriv.highestBankBit");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, gpuMaxFreqKhz) == 0x38C, "umdpriv.gpuMaxFreqKhz");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, numShaderPipes) == 0x390, "umdpriv.numShaderPipes");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, timerCaps) == 0x394, "umdpriv.timerCaps");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, qpcFreqKhz) == 0x398, "umdpriv.qpcFreqKhz");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, alwaysOnTimerKhz) == 0x39C, "umdpriv.alwaysOnTimerKhz");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, ucodeVersionCaps) == 0x3A0, "umdpriv.ucodeVersionCaps");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, gpuVaBase) == 0x3A8, "umdpriv.gpuVaBase");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, gpuVaApertureInfoLo) == 0x3B0, "umdpriv.gpuVaApertureInfoLo");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, gpuVaApertureInfoHi) == 0x3B4, "umdpriv.gpuVaApertureInfoHi");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, gpuVaRangeSize) == 0x3B8, "umdpriv.gpuVaRangeSize");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, gpuVaMode) == 0x3C0, "umdpriv.gpuVaMode");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, hwFeatureBits) == 0x3C4, "umdpriv.hwFeatureBits");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, smmuCaps) == 0x3C8, "umdpriv.smmuCaps");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, preemptionCaps) == 0x3CC, "umdpriv.preemptionCaps");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, secureMemSize) == 0x42C, "umdpriv.secureMemSize");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, secureMemParam0) == 0x430, "umdpriv.secureMemParam0");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, secureMemParam1) == 0x434, "umdpriv.secureMemParam1");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, secureMemFlags) == 0x438, "umdpriv.secureMemFlags");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, secureMemAddrLo) == 0x43C, "umdpriv.secureMemAddrLo");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, secureMemAddrHi) == 0x440, "umdpriv.secureMemAddrHi");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, wddmCaps0) == 0x464, "umdpriv.wddmCaps0");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, wddmCaps1) == 0x468, "umdpriv.wddmCaps1");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, featureFlags) == 0x5AC, "umdpriv.featureFlags");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, wddmVersion) == 0x5B0, "umdpriv.wddmVersion");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, extraFlags) == 0x618, "umdpriv.extraFlags");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_t, registryPathAnsi) == 0x62C, "umdpriv.registryPathAnsi");

typedef struct qct_mpo_group_caps {
    uint32_t maxPlanes;                 /* +0x00 */
    uint32_t maxStretchFactorBits;      /* +0x04: IEEE-754 float bits */
    uint32_t maxShrinkFactorBits;       /* +0x08: IEEE-754 float bits */
    uint32_t overlayCaps;               /* +0x0C: QCT_MPO_CAP_* bitmask */
    uint32_t stereoCaps;                /* +0x10 */
    uint8_t  reserved[68];              /* +0x14..+0x57 */
} qct_mpo_group_caps_t;

typedef struct qct_mpo_source_caps {
    uint32_t vidPnSourceId;             /* +0x00 */
    uint32_t maxPlanes;                 /* +0x04 */
    uint8_t  reserved[16];              /* +0x08..+0x17 */
} qct_mpo_source_caps_t;

typedef struct qct_umdriverprivate_mpo {
    uint32_t version;                   /* +0x00: 1 */
    uint32_t payloadSize;               /* +0x04: 0x160 (352 bytes) */
    uint32_t abiMajor;                  /* +0x08: 4 */
    uint32_t abiMinor;                  /* +0x0C: 0x3F */
    uint8_t  headerReserved[32];        /* +0x10..+0x2F */
    qct_mpo_group_caps_t  groups[2];    /* +0x30..+0xDF (UMD adapter +0x7C0..+0x86F) */
    qct_mpo_source_caps_t sources[4];   /* +0xE0..+0x13F (UMD adapter +0x870..+0x8CF) */
    uint8_t  tailReserved[80];          /* +0x140..+0x18F (UMD adapter +0x8D0..+0x91F) */
} qct_umdriverprivate_mpo_t;

QCT_STATIC_ASSERT(sizeof(qct_mpo_group_caps_t) == 0x58u, "qct_mpo_group_caps_t must be 88 bytes");
QCT_STATIC_ASSERT(sizeof(qct_mpo_source_caps_t) == 0x18u, "qct_mpo_source_caps_t must be 24 bytes");
QCT_STATIC_ASSERT(sizeof(qct_umdriverprivate_mpo_t) == QCT_UMDRIVERPRIVATE_MPO_SIZE,
                  "qct_umdriverprivate_mpo_t must be 400 bytes");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_mpo_t, version) == 0x00, "mpo.version");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_mpo_t, payloadSize) == 0x04, "mpo.payloadSize");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_mpo_t, abiMajor) == 0x08, "mpo.abiMajor");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_mpo_t, abiMinor) == 0x0C, "mpo.abiMinor");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_mpo_t, groups) == 0x30, "mpo.groups");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_mpo_t, sources) == 0xE0, "mpo.sources");
QCT_STATIC_ASSERT(offsetof(qct_umdriverprivate_mpo_t, tailReserved) == 0x140, "mpo.tailReserved");

/* =========================================================================
 * 3. CreateAllocation / OpenAllocation (QCTALLOCATIONINFO)
 * ========================================================================= */

#define QCT_ALLOC_HEADER_SIZE       228u /* 0xE4 */
#define QCT_ALLOC_SUBRESOURCE_SIZE  76u  /* 0x4C */
#define QCT_ALLOC_MIN_SIZE          304u /* 0x130 (228 + 76); req.size is ALWAYS 304 */

#define QCT_ALLOC_CRC_SEED          1u
#define QCT_ALLOC_CRC_POLY          0x04C11DB7u

enum qct_resource_type {
    QCT_RESOURCE_TYPE_BUFFER = 0,
    QCT_RESOURCE_TYPE_TEX2D  = 2,
    QCT_RESOURCE_TYPE_CUBE   = 3
};

/* qct_allocation_info_t.allocFlags (+0x3C) */
#define QCT_ALLOC_FLAG_TILED_OR_STAGING     (1u << 0)
#define QCT_ALLOC_FLAG_MACROTILE            (1u << 25) /* qcdxkm8750 0x140653948: 128B pitch / 4-line height Macrotile */

/* qct_allocation_info_t.cpuMemFlags (+0xD0) */
#define QCT_CPUMEM_FLAG_GPUVA_RESIDENT      (1u << 0)
#define QCT_CPUMEM_FLAG_CPU_VISIBLE         (1u << 1)
#define QCT_CPUMEM_FLAG_CPU_CACHED          (1u << 2)
#define QCT_CPUMEM_FLAG_SHAREABLE           (1u << 3)
#define QCT_CPUMEM_FLAG_SHARED_HANDLE       (1u << 4)

typedef struct qct_subresource_info {
    uint32_t width;             /* +0x00 (abs +0x0E4) */
    uint32_t height;            /* +0x04 (abs +0x0E8) */
    uint32_t depth;             /* +0x08 (abs +0x0EC) */
    uint32_t alignedWidth;      /* +0x0C (abs +0x0F0) */
    uint32_t alignedHeight;     /* +0x10 (abs +0x0F4) */
    uint32_t sliceOrPlaneCount; /* +0x14 (abs +0x0F8) */
    uint32_t pitchBytes;        /* +0x18 (abs +0x0FC) */
    uint32_t offsetBytes;       /* +0x1C (abs +0x100) */
    uint32_t slicePitchBytes;   /* +0x20 (abs +0x104) */
    uint32_t ubwcFlagPitch;     /* +0x24 (abs +0x108) */
    uint32_t ubwcFlagOffset;    /* +0x28 (abs +0x10C) */
    uint32_t planarOffset1;     /* +0x2C (abs +0x110): Plane 0 UBWC flag buffer size (= pixel payload offset on SM8750) */
    uint32_t planarPitch1;      /* +0x30 (abs +0x114): Plane 0 UBWC flag buffer stride (e.g. 128B on 1200x2670) */
    uint32_t planarFlagOffset1; /* +0x34 (abs +0x118) */
    uint32_t planarFlagPitch1;  /* +0x38 (abs +0x11C) */
    uint32_t reserved[4];       /* +0x3C..+0x4B */
} qct_subresource_info_t;

QCT_STATIC_ASSERT(sizeof(qct_subresource_info_t) == QCT_ALLOC_SUBRESOURCE_SIZE,
                  "qct_subresource_info_t must be 76 bytes");
QCT_STATIC_ASSERT(offsetof(qct_subresource_info_t, width) == 0x00, "subres.width");
QCT_STATIC_ASSERT(offsetof(qct_subresource_info_t, height) == 0x04, "subres.height");
QCT_STATIC_ASSERT(offsetof(qct_subresource_info_t, depth) == 0x08, "subres.depth");
QCT_STATIC_ASSERT(offsetof(qct_subresource_info_t, alignedWidth) == 0x0C, "subres.alignedWidth");
QCT_STATIC_ASSERT(offsetof(qct_subresource_info_t, alignedHeight) == 0x10, "subres.alignedHeight");
QCT_STATIC_ASSERT(offsetof(qct_subresource_info_t, sliceOrPlaneCount) == 0x14, "subres.sliceOrPlaneCount");
QCT_STATIC_ASSERT(offsetof(qct_subresource_info_t, pitchBytes) == 0x18, "subres.pitchBytes");
QCT_STATIC_ASSERT(offsetof(qct_subresource_info_t, offsetBytes) == 0x1C, "subres.offsetBytes");
QCT_STATIC_ASSERT(offsetof(qct_subresource_info_t, slicePitchBytes) == 0x20, "subres.slicePitchBytes");
QCT_STATIC_ASSERT(offsetof(qct_subresource_info_t, ubwcFlagPitch) == 0x24, "subres.ubwcFlagPitch");
QCT_STATIC_ASSERT(offsetof(qct_subresource_info_t, ubwcFlagOffset) == 0x28, "subres.ubwcFlagOffset");
QCT_STATIC_ASSERT(offsetof(qct_subresource_info_t, planarOffset1) == 0x2C, "subres.planarOffset1");
QCT_STATIC_ASSERT(offsetof(qct_subresource_info_t, planarPitch1) == 0x30, "subres.planarPitch1");
QCT_STATIC_ASSERT(offsetof(qct_subresource_info_t, planarFlagOffset1) == 0x34, "subres.planarFlagOffset1");
QCT_STATIC_ASSERT(offsetof(qct_subresource_info_t, planarFlagPitch1) == 0x38, "subres.planarFlagPitch1");

typedef struct qct_allocation_info {
    uint32_t size;                  /* +0x000: ALWAYS 304 (even if numSubresources > 1) */
    uint32_t crc32;                 /* +0x004: 0 disables KMD CRC check; zeroed for CRC */
    uint32_t flags0;                /* +0x008 */
    uint32_t reserved_00c;          /* +0x00C */
    uint64_t allocationSize;        /* +0x010 */
    uint32_t alignment;             /* +0x018 */
    uint32_t reserved_01c;          /* +0x01C */
    uint64_t reserved_020;          /* +0x020: zeroed for CRC */
    uint64_t sharedPrivateHandle;   /* +0x028: zeroed for CRC */
    uint64_t totalMultiChunkSize;   /* +0x030: zeroed for CRC */
    uint32_t numSubresources;       /* +0x038 */
    uint32_t allocFlags;            /* +0x03C */
    uint32_t resourceType;          /* +0x040 */
    uint32_t format;                /* +0x044 */
    uint32_t bpp;                   /* +0x048 */
    uint32_t primaryWidth;          /* +0x04C */
    uint32_t primaryHeight;         /* +0x050 */
    uint32_t vidPnSourceOrDepth;    /* +0x054 */
    uint8_t  reserved_058[52];      /* +0x058..+0x08B */
    uint32_t tileUbwcFlags;         /* +0x08C */
    uint32_t mipLevels;             /* +0x090 */
    uint32_t arraySize;             /* +0x094 */
    uint32_t sampleCount;           /* +0x098 */
    uint32_t reserved_09c;          /* +0x09C */
    uint32_t apiCacheMode;          /* +0x0A0 */
    uint8_t  reserved_0a4[16];      /* +0x0A4..+0x0B3 */
    uint32_t extraTailSize;         /* +0x0B4 */
    uint8_t  reserved_0b8[16];      /* +0x0B8..+0x0C7: zeroed for CRC */
    uint64_t allocMetadata;         /* +0x0C8..+0x0CF: preserved across CRC (libgsluser/qcdx12/KMD) */
    uint32_t cpuMemFlags;           /* +0x0D0 */
    uint32_t reserved_0d4;          /* +0x0D4 */
    uint64_t crcTransient_0d8;      /* +0x0D8..+0x0DF: zeroed for CRC */
    uint32_t reserved_0e0;          /* +0x0E0 */
    qct_subresource_info_t subresources[1]; /* +0x0E4..+0x12F */
} qct_allocation_info_t;

QCT_STATIC_ASSERT(sizeof(qct_allocation_info_t) == QCT_ALLOC_MIN_SIZE,
                  "qct_allocation_info_t must be 304 bytes (1 subresource)");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, size) == 0x000, "alloc.size");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, crc32) == 0x004, "alloc.crc32");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, flags0) == 0x008, "alloc.flags0");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, allocationSize) == 0x010, "alloc.allocationSize");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, alignment) == 0x018, "alloc.alignment");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, sharedPrivateHandle) == 0x028, "alloc.sharedPrivateHandle");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, totalMultiChunkSize) == 0x030, "alloc.totalMultiChunkSize");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, numSubresources) == 0x038, "alloc.numSubresources");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, allocFlags) == 0x03C, "alloc.allocFlags");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, resourceType) == 0x040, "alloc.resourceType");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, format) == 0x044, "alloc.format");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, bpp) == 0x048, "alloc.bpp");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, primaryWidth) == 0x04C, "alloc.primaryWidth");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, primaryHeight) == 0x050, "alloc.primaryHeight");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, vidPnSourceOrDepth) == 0x054, "alloc.vidPnSourceOrDepth");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, tileUbwcFlags) == 0x08C, "alloc.tileUbwcFlags");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, mipLevels) == 0x090, "alloc.mipLevels");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, arraySize) == 0x094, "alloc.arraySize");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, sampleCount) == 0x098, "alloc.sampleCount");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, apiCacheMode) == 0x0A0, "alloc.apiCacheMode");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, extraTailSize) == 0x0B4, "alloc.extraTailSize");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, allocMetadata) == 0x0C8, "alloc.allocMetadata");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, cpuMemFlags) == 0x0D0, "alloc.cpuMemFlags");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, crcTransient_0d8) == 0x0D8, "alloc.crcTransient_0d8");
QCT_STATIC_ASSERT(offsetof(qct_allocation_info_t, subresources) == 0x0E4, "alloc.subresources");

/* Offset-verified transient field ranges zeroed during QCTALLOCATIONINFO CRC32 (0x1406F3BCC..E0) */
#define QCT_ALLOC_CRC_ZERO_OFF_0    offsetof(qct_allocation_info_t, crc32)
#define QCT_ALLOC_CRC_ZERO_SIZE_0   sizeof(uint32_t)
#define QCT_ALLOC_CRC_ZERO_OFF_1    offsetof(qct_allocation_info_t, reserved_020)
#define QCT_ALLOC_CRC_ZERO_SIZE_1   (sizeof(uint64_t) * 3u)
#define QCT_ALLOC_CRC_ZERO_OFF_2    offsetof(qct_allocation_info_t, reserved_0b8)
#define QCT_ALLOC_CRC_ZERO_SIZE_2   16u
#define QCT_ALLOC_CRC_ZERO_OFF_3    offsetof(qct_allocation_info_t, crcTransient_0d8)
#define QCT_ALLOC_CRC_ZERO_SIZE_3   sizeof(uint64_t)

QCT_STATIC_ASSERT(QCT_ALLOC_CRC_ZERO_OFF_0 == 0x004 && QCT_ALLOC_CRC_ZERO_SIZE_0 == 4u, "crc_zero_0");
QCT_STATIC_ASSERT(QCT_ALLOC_CRC_ZERO_OFF_1 == 0x020 && QCT_ALLOC_CRC_ZERO_SIZE_1 == 24u, "crc_zero_1");
QCT_STATIC_ASSERT(QCT_ALLOC_CRC_ZERO_OFF_2 == 0x0B8 && QCT_ALLOC_CRC_ZERO_SIZE_2 == 16u, "crc_zero_2");
QCT_STATIC_ASSERT(QCT_ALLOC_CRC_ZERO_OFF_3 == 0x0D8 && QCT_ALLOC_CRC_ZERO_SIZE_3 == 8u, "crc_zero_3");

/* =========================================================================
 * 4. DxgkDdiEscape Envelope & Control Codes
 * ========================================================================= */

#define QCT_ESCAPE_HEADER_SIZE              0x40u /* 64 bytes */
#define QCT_ESCAPE_VERSION                  3u
#define QCT_ESCAPE_CLIENT_ID_UMD            0x0Au
#define QCT_ESCAPE_SUBCMD_READ_TIMESTAMPS   8u

#define QCT_ESCAPE_TARGET_MINIPORT          0x0u
#define QCT_ESCAPE_TARGET_ENGINE            0x1u
#define QCT_ESCAPE_TARGET_DISPLIB           0x2u

enum qct_escape_code {
    /* Target 0x0: Miniport */
    QCT_ESCAPE_MINIPORT_RESERVED_3          = 0x00000003u,
    QCT_ESCAPE_GET_SUPPORTED_ESC            = 0x00000008u,
    QCT_ESCAPE_OPM_CREATE                   = 0x00000009u,
    QCT_ESCAPE_OPM_CONFIGURE                = 0x0000000Au,
    QCT_ESCAPE_OPM_GET_INFO                 = 0x0000000Bu,
    QCT_ESCAPE_PRESENTINFO2                 = 0x0000000Cu,
    QCT_ESCAPE_GET_ENGINE_VA_RESERVATION    = 0x0000000Du,
    QCT_ESCAPE_GET_SECUREMEM_IN_USE         = 0x0000000Eu,

    /* Target 0x1: Engine 0 (GfxLib__Escape) */
    QCT_ESCAPE_GFX_NULL_0                   = 0x10000000u,
    QCT_ESCAPE_GFX_NULL_1                   = 0x10000001u,
    QCT_ESCAPE_PERFCOUNTER_SELECT           = 0x10000002u,
    QCT_ESCAPE_PERFCOUNTER_DESELECT         = 0x10000003u,
    QCT_ESCAPE_PERFCOUNTER_READ             = 0x10000004u,
    QCT_ESCAPE_PERFCOUNTER_QUERY            = 0x10000005u,
    QCT_ESCAPE_PERFCOUNTER_CONFIG           = 0x10000006u,
    QCT_ESCAPE_POWER_STATE_0                = 0x10000007u,
    QCT_ESCAPE_POWER_STATE_1                = 0x10000008u,
    QCT_ESCAPE_POWER_STATE_2                = 0x10000009u,
    QCT_ESCAPE_POWER_STATE_3                = 0x1000000Au,
    QCT_ESCAPE_READ_CALIBRATED_TIMESTAMPS   = 0x1000000Bu,
    QCT_ESCAPE_GET_GPU_STATIC_INFO          = 0x1000000Cu,
    QCT_ESCAPE_GET_GPU_FREQUENCY            = 0x1000000Du,
    QCT_ESCAPE_GET_GPU_FREQUENCY_INFO       = 0x1000000Eu,
    QCT_ESCAPE_GET_GPU_POWER_INFO           = 0x1000000Fu,
    QCT_ESCAPE_GET_GPU_STATIC_INFO_V2       = 0x10000010u,

    /* Target 0x2: DispLib */
    QCT_ESCAPE_DISPLIB_2                    = 0x20000002u,
    QCT_ESCAPE_DISPLIB_100                  = 0x20000100u,
    QCT_ESCAPE_DISPLIB_101                  = 0x20000101u,
    QCT_ESCAPE_DISPLIB_102                  = 0x20000102u
};

/* Compatibility aliases matching generic GPU_INFO numbering */
#define QCT_ESCAPE_PERFCOUNTER_MULTISELECT      QCT_ESCAPE_PERFCOUNTER_QUERY
#define QCT_ESCAPE_PERFCOUNTER_MULTIDESELECT    QCT_ESCAPE_PERFCOUNTER_CONFIG
#define QCT_ESCAPE_POWERSTATE_GET_NUM_STATES    QCT_ESCAPE_POWER_STATE_0
#define QCT_ESCAPE_POWERSTATE_GET_STATE_DESC    QCT_ESCAPE_POWER_STATE_1
#define QCT_ESCAPE_POWERSTATE_BEGINREGION       QCT_ESCAPE_POWER_STATE_2
#define QCT_ESCAPE_POWERSTATE_ENDREGION         QCT_ESCAPE_POWER_STATE_3
#define QCT_ESCAPE_GET_CALIBRATED_TIMESTAMPS    QCT_ESCAPE_READ_CALIBRATED_TIMESTAMPS
#define QCT_ESCAPE_GPU_INFO_0                   QCT_ESCAPE_GET_GPU_STATIC_INFO
#define QCT_ESCAPE_GPU_INFO_1                   QCT_ESCAPE_GET_GPU_FREQUENCY
#define QCT_ESCAPE_GPU_INFO_2                   QCT_ESCAPE_GET_GPU_FREQUENCY_INFO
#define QCT_ESCAPE_GPU_INFO_3                   QCT_ESCAPE_GET_GPU_POWER_INFO
#define QCT_ESCAPE_GPU_INFO_4                   QCT_ESCAPE_GET_GPU_STATIC_INFO_V2

#define QCT_ESCAPE_ENGINE_INDEX(code) (((uint32_t)(code) >> 24) & 0x0Fu)
#define QCT_ESCAPE_TARGET(code)       (((uint32_t)(code) >> 28) & 0x0Fu)

typedef struct qct_escape_header {
    uint32_t headerSize;    /* +0x00: 0x40 (64) */
    uint32_t version;       /* +0x04: 3 */
    uint32_t clientId;      /* +0x08: 0x0A */
    uint32_t escapeCode;    /* +0x0C */
    uint32_t subCommand;    /* +0x10 */
    uint32_t status;        /* +0x14 */
    uint8_t  reserved[40];  /* +0x18..+0x3F */
} qct_escape_header_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_header_t) == QCT_ESCAPE_HEADER_SIZE,
                  "qct_escape_header_t must be 64 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_header_t, headerSize) == 0x00, "esc.headerSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_header_t, version) == 0x04, "esc.version");
QCT_STATIC_ASSERT(offsetof(qct_escape_header_t, clientId) == 0x08, "esc.clientId");
QCT_STATIC_ASSERT(offsetof(qct_escape_header_t, escapeCode) == 0x0C, "esc.escapeCode");
QCT_STATIC_ASSERT(offsetof(qct_escape_header_t, subCommand) == 0x10, "esc.subCommand");
QCT_STATIC_ASSERT(offsetof(qct_escape_header_t, status) == 0x14, "esc.status");

/* Escape buffer sizes */
#define QCT_ESCAPE_GET_SUPPORTED_ESC_SIZE               272u
#define QCT_ESCAPE_OPM_CREATE_SIZE                      208u
#define QCT_ESCAPE_OPM_CONFIGURE_SIZE                   136u
#define QCT_ESCAPE_OPM_GET_INFO_SIZE                    1224u
#define QCT_ESCAPE_PRESENTINFO2_SIZE                    1252u
#define QCT_ESCAPE_PRESENTINFO2_IN_SIZE                 0x4A0u
#define QCT_ESCAPE_PRESENTINFO2_MAX_LAYERS              10u
#define QCT_ESCAPE_DISPLIB_CHECKPRESENTDURATION_SIZE    0xA0u
#define QCT_ESCAPE_GET_ENGINE_VA_RESERVATION_SIZE       528u
#define QCT_ESCAPE_GET_SECUREMEM_IN_USE_SIZE            96u
#define QCT_ESCAPE_READ_CALIBRATED_TIMESTAMPS_SIZE      224u
#define QCT_ESCAPE_GET_CALIBRATED_TIMESTAMPS_SIZE       QCT_ESCAPE_READ_CALIBRATED_TIMESTAMPS_SIZE
#define QCT_ESCAPE_PERFCOUNTER_SELECT_SIZE              120u
#define QCT_ESCAPE_PERFCOUNTER_DESELECT_SIZE            112u
#define QCT_ESCAPE_PERFCOUNTER_READ_SIZE                120u
#define QCT_ESCAPE_PERFCOUNTER_MULTISELECT_ENTRY_SIZE   36u
#define QCT_ESCAPE_PERFCOUNTER_MULTISELECT_MIN_SIZE     104u
#define QCT_ESCAPE_PERFCOUNTER_MULTIDESELECT_ENTRY_SIZE 24u
#define QCT_ESCAPE_PERFCOUNTER_MULTIDESELECT_MIN_SIZE   92u
#define QCT_ESCAPE_POWERSTATE_GET_NUM_STATES_SIZE       80u
#define QCT_ESCAPE_POWERSTATE_GET_STATE_DESC_SIZE       1120u
#define QCT_ESCAPE_POWERSTATE_BEGINREGION_SIZE          1104u
#define QCT_ESCAPE_POWERSTATE_ENDREGION_SIZE            1108u
#define QCT_ESCAPE_POWERSTATE_NAME_LEN                  20u
#define QCT_ESCAPE_POWERSTATE_MSG_LEN                   1024u

#define QCT_ESCAPE_SUBCMD_PERFCOUNTER_SELECT            2u
#define QCT_ESCAPE_SUBCMD_PERFCOUNTER_MULTISELECT       0x10000005u
#define QCT_ESCAPE_SUBCMD_PERFCOUNTER_MULTIDESELECT     0x10000006u
#define QCT_ESCAPE_GET_GPU_STATIC_INFO_MIN_SIZE         104u
#define QCT_ESCAPE_GET_GPU_FREQUENCY_SIZE               112u
#define QCT_ESCAPE_GET_GPU_FREQUENCY_INFO_MIN_SIZE      104u
#define QCT_ESCAPE_GET_GPU_POWER_INFO_SIZE              160u
#define QCT_ESCAPE_GET_GPU_STATIC_INFO_V2_MIN_SIZE      200u

#define QCT_ESCAPE_GPU_POWER_STATE_COUNT                4u
#define QCT_ESCAPE_GPU_STATIC_INFO_V2_MAX_VER           2u

typedef struct qct_escape_get_supported_esc {
    qct_escape_header_t header;     /* +0x000 */
    uint32_t inStructSize;          /* +0x040 (>= 0x94) */
    uint32_t numEscapes;            /* +0x044 (<= 32) */
    uint32_t escapeCodes[32];       /* +0x048..+0x0C7 */
    uint8_t  inReserved[16];        /* +0x0C8..+0x0D7 */
    uint32_t outStructSize;         /* +0x0D8 (>= 0x34) */
    uint32_t outStatus;             /* +0x0DC */
    uint8_t  supported[32];         /* +0x0E0..+0x0FF */
    uint8_t  outReserved[16];       /* +0x100..+0x10F */
} qct_escape_get_supported_esc_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_get_supported_esc_t) == QCT_ESCAPE_GET_SUPPORTED_ESC_SIZE,
                  "qct_escape_get_supported_esc_t must be 272 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_supported_esc_t, header) == 0x00, "sup_esc.header");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_supported_esc_t, inStructSize) == 0x40, "sup_esc.inStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_supported_esc_t, numEscapes) == 0x44, "sup_esc.numEscapes");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_supported_esc_t, escapeCodes) == 0x48, "sup_esc.escapeCodes");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_supported_esc_t, outStructSize) == 0xD8, "sup_esc.outStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_supported_esc_t, outStatus) == 0xDC, "sup_esc.outStatus");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_supported_esc_t, supported) == 0xE0, "sup_esc.supported");

typedef struct qct_escape_get_engine_va_reservation {
    qct_escape_header_t header;         /* +0x000 */
    uint32_t inStructSize;              /* +0x040: 384 */
    uint32_t reserved_44;               /* +0x044 */
    uint64_t sharedAllocHandle;         /* +0x048 */
    uint32_t allocHint;                 /* +0x050: 2 */
    uint32_t reserved_54;               /* +0x054 */
    qct_allocation_info_t allocInfo;    /* +0x058..+0x187 (304 B) */
    uint8_t  inReserved_188[64];        /* +0x188..+0x1C7 */
    uint32_t outStructSize;             /* +0x1C8: 64 */
    uint32_t reserved_1cc;              /* +0x1CC */
    uint32_t outStatus;                 /* +0x1D0: 2 = success */
    uint8_t  reserved_1d4[12];          /* +0x1D4..+0x1DF */
    uint64_t gpuVa;                     /* +0x1E0 */
    uint8_t  outReserved[40];           /* +0x1E8..+0x20F */
} qct_escape_get_engine_va_reservation_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_get_engine_va_reservation_t) == QCT_ESCAPE_GET_ENGINE_VA_RESERVATION_SIZE,
                  "qct_escape_get_engine_va_reservation_t must be 528 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_engine_va_reservation_t, header) == 0x000, "vares.header");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_engine_va_reservation_t, inStructSize) == 0x040, "vares.inStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_engine_va_reservation_t, sharedAllocHandle) == 0x048, "vares.sharedAllocHandle");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_engine_va_reservation_t, allocHint) == 0x050, "vares.allocHint");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_engine_va_reservation_t, allocInfo) == 0x058, "vares.allocInfo");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_engine_va_reservation_t, outStructSize) == 0x1C8, "vares.outStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_engine_va_reservation_t, outStatus) == 0x1D0, "vares.outStatus");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_engine_va_reservation_t, gpuVa) == 0x1E0, "vares.gpuVa");

typedef struct qct_escape_get_securemem_in_use {
    qct_escape_header_t header; /* +0x00 */
    uint32_t inStructSize;      /* +0x40 (>= 8) */
    uint32_t reserved_44[2];    /* +0x44..+0x4B */
    uint32_t outStructSize;     /* +0x4C (>= 0x10) */
    uint32_t outStatus;         /* +0x50 */
    uint32_t reserved_54;       /* +0x54 */
    uint64_t secureMemInUse;    /* +0x58 */
} qct_escape_get_securemem_in_use_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_get_securemem_in_use_t) == QCT_ESCAPE_GET_SECUREMEM_IN_USE_SIZE,
                  "qct_escape_get_securemem_in_use_t must be 96 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_securemem_in_use_t, header) == 0x00, "sec.header");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_securemem_in_use_t, inStructSize) == 0x40, "sec.inStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_securemem_in_use_t, outStructSize) == 0x4C, "sec.outStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_securemem_in_use_t, outStatus) == 0x50, "sec.outStatus");
QCT_STATIC_ASSERT(offsetof(qct_escape_get_securemem_in_use_t, secureMemInUse) == 0x58, "sec.secureMemInUse");

typedef struct qct_escape_present_info2 {
    qct_escape_header_t header;     /* +0x000: escapeCode = 0x0000000C */
    uint32_t inStructSize;          /* +0x040: must be 0x4A0 (1184) */
    uint32_t vidPnSourceId;         /* +0x044 */
    uint32_t numLayers;             /* +0x048: <= 10 */
    uint8_t  layerPayload[1176];    /* +0x04C..+0x4E3 */
} qct_escape_present_info2_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_present_info2_t) == QCT_ESCAPE_PRESENTINFO2_SIZE,
                  "qct_escape_present_info2_t must be 1252 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_present_info2_t, inStructSize) == 0x40, "pi2.inStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_present_info2_t, vidPnSourceId) == 0x44, "pi2.vidPnSourceId");
QCT_STATIC_ASSERT(offsetof(qct_escape_present_info2_t, numLayers) == 0x48, "pi2.numLayers");

typedef struct qct_escape_display_check_present_duration {
    qct_escape_header_t header;     /* +0x000: escapeCode = 0x20000002 */
    uint8_t  dispSubHeader[72];     /* +0x040..+0x087 */
    uint32_t inStructSize;          /* +0x088: must be 8 */
    uint32_t vidPnSourceId;         /* +0x08C */
    uint32_t desiredDuration100ns;  /* +0x090 */
    uint32_t outStructSize;         /* +0x094: must be 8 */
    uint32_t closestSmaller100ns;   /* +0x098 */
    uint32_t closestLarger100ns;    /* +0x09C */
} qct_escape_display_check_present_duration_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_display_check_present_duration_t) == QCT_ESCAPE_DISPLIB_CHECKPRESENTDURATION_SIZE,
                  "qct_escape_display_check_present_duration_t must be 160 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_display_check_present_duration_t, inStructSize) == 0x88, "cpd.inStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_display_check_present_duration_t, vidPnSourceId) == 0x8C, "cpd.vidPnSourceId");
QCT_STATIC_ASSERT(offsetof(qct_escape_display_check_present_duration_t, desiredDuration100ns) == 0x90, "cpd.desired");
QCT_STATIC_ASSERT(offsetof(qct_escape_display_check_present_duration_t, outStructSize) == 0x94, "cpd.outStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_display_check_present_duration_t, closestSmaller100ns) == 0x98, "cpd.smaller");
QCT_STATIC_ASSERT(offsetof(qct_escape_display_check_present_duration_t, closestLarger100ns) == 0x9C, "cpd.larger");

/* Pure helper matching qcdxkm8480.sys 0x14073ab40..0x14073abe8:
 * Given a list of supported refresh rates in Hz (any order, non-zero entries),
 * compute closestSmaller (largest supported duration <= desired, 0 if none) and
 * closestLarger (smallest supported duration >= desired, 0 if none), in 100ns units. */
static __inline void QcdxComputePresentDurationPure(
    const uint32_t *hzList,
    uint32_t hzCount,
    uint32_t desired100ns,
    uint32_t *smallerOut,
    uint32_t *largerOut
) {
    uint32_t smaller = 0u;
    uint32_t larger = 0u;
    if (hzList && hzCount > 0u) {
        for (uint32_t i = 0u; i < hzCount; i++) {
            uint32_t hz = hzList[i];
            if (hz == 0u) continue;
            uint32_t dur = 10000000u / hz;
            if (dur == desired100ns) {
                smaller = dur;
                larger = dur;
                break;
            }
            if (dur < desired100ns) {
                if (smaller == 0u || dur > smaller) smaller = dur;
            } else {
                if (larger == 0u || dur < larger) larger = dur;
            }
        }
    }
    if (smallerOut) *smallerOut = smaller;
    if (largerOut) *largerOut = larger;
}

/* Pure helper for WDDM DXGK_OPERATION_COPY_PAGE_TABLE_ENTRIES (CPU_VIRTUAL):
 * - Validates slot bounds [0..512)
 * - Detects whether any overwritten destination slot is currently valid
 * - Detects whether destination [dstStart, dstStart+count) partially splits an active
 *   ARMv8 64KB PTE_CONT (bit 52) 16-slot group
 * - If commit!=0, copies safely via temporary buffer (handles srcTable==dstTable overlap),
 *   clears bit 52 on all copied PTEs and on sibling slots of any broken PTE_CONT group. */
static __inline int QcdxCopyPteRangePure(
    const uint64_t *srcTable,
    uint32_t srcStart,
    uint64_t *dstTable,
    uint32_t dstStart,
    uint32_t count,
    int commit,
    int *replacedValidOut,
    int *brokeContigOut
) {
    const uint64_t kContigBit = 0x0010000000000000ULL;
    if (!srcTable || !dstTable || count == 0u ||
        srcStart >= 512u || dstStart >= 512u ||
        count > 512u - srcStart || count > 512u - dstStart) {
        return 0;
    }

    int replaced = 0;
    for (uint32_t i = 0u; i < count; i++) {
        if ((dstTable[dstStart + i] & 3ULL) == 3ULL) {
            replaced = 1;
            break;
        }
    }

    int brokeContig = 0;
    uint32_t firstGroup = dstStart & ~15u;
    uint32_t lastGroup = (dstStart + count - 1u) & ~15u;
    for (uint32_t grp = firstGroup; grp <= lastGroup; grp += 16u) {
        if (grp < dstStart || grp + 16u > dstStart + count) {
            for (uint32_t g = grp; g < grp + 16u; g++) {
                if (g < dstStart || g >= dstStart + count) {
                    if (dstTable[g] & kContigBit) {
                        brokeContig = 1;
                        break;
                    }
                }
            }
            if (brokeContig) break;
        }
    }

    if (replacedValidOut) *replacedValidOut = replaced;
    if (brokeContigOut) *brokeContigOut = brokeContig;
    if (!commit) return 1;

    uint64_t tmp[512];
    for (uint32_t i = 0u; i < count; i++) {
        tmp[i] = srcTable[srcStart + i] & ~kContigBit;
    }
    if (brokeContig) {
        for (uint32_t grp = firstGroup; grp <= lastGroup; grp += 16u) {
            if (grp < dstStart || grp + 16u > dstStart + count) {
                for (uint32_t g = grp; g < grp + 16u; g++) {
                    if (g < dstStart || g >= dstStart + count) {
                        dstTable[g] &= ~kContigBit;
                    }
                }
            }
        }
    }
    for (uint32_t i = 0u; i < count; i++) {
        dstTable[dstStart + i] = tmp[i];
    }
    return 1;
}

typedef struct qct_escape_read_calibrated_timestamps {
    qct_escape_header_t header;     /* +0x00: subCommand = 8 */
    uint32_t inStructSize;          /* +0x40: 64 */
    uint8_t  inReserved[64];        /* +0x44..+0x83 */
    uint32_t outStructSize;         /* +0x84: 88 */
    uint64_t gpuAlwaysOnTimestamp;  /* +0x88 */
    uint64_t cpuQpc;                /* +0x90 */
    uint64_t qpcDelta;              /* +0x98 */
    uint8_t  outReserved[64];       /* +0xA0..+0xDF */
} qct_escape_read_calibrated_timestamps_t;

typedef qct_escape_read_calibrated_timestamps_t qct_escape_get_calibrated_timestamps_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_read_calibrated_timestamps_t) == QCT_ESCAPE_READ_CALIBRATED_TIMESTAMPS_SIZE,
                  "qct_escape_read_calibrated_timestamps_t must be 224 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_read_calibrated_timestamps_t, header) == 0x00, "calts.header");
QCT_STATIC_ASSERT(offsetof(qct_escape_read_calibrated_timestamps_t, inStructSize) == 0x40, "calts.inStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_read_calibrated_timestamps_t, outStructSize) == 0x84, "calts.outStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_read_calibrated_timestamps_t, gpuAlwaysOnTimestamp) == 0x88, "calts.gpuAlwaysOnTimestamp");
QCT_STATIC_ASSERT(offsetof(qct_escape_read_calibrated_timestamps_t, cpuQpc) == 0x90, "calts.cpuQpc");
QCT_STATIC_ASSERT(offsetof(qct_escape_read_calibrated_timestamps_t, qpcDelta) == 0x98, "calts.qpcDelta");

typedef struct qct_escape_perfcounter_select {
    qct_escape_header_t header;     /* +0x00: escapeCode=0x10000002, subCommand=2 */
    uint32_t inStructSize;          /* +0x40: 24 */
    uint32_t group;                 /* +0x44: KGSL_PERFCOUNTER_GROUP_* */
    uint32_t countable;             /* +0x48: hardware countable id */
    uint32_t inReserved[4];         /* +0x4C..+0x5B */
    uint32_t outStructSize;         /* +0x5C: 24 */
    uint32_t outRegLo;              /* +0x60: Adreno counter lo dword offset */
    uint32_t outRegHi;              /* +0x64: Adreno counter hi dword offset */
    uint32_t outReserved[4];        /* +0x68..+0x77 */
} qct_escape_perfcounter_select_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_perfcounter_select_t) == QCT_ESCAPE_PERFCOUNTER_SELECT_SIZE,
                  "qct_escape_perfcounter_select_t must be 120 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_select_t, inStructSize) == 0x40, "pcsel.inStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_select_t, group) == 0x44, "pcsel.group");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_select_t, countable) == 0x48, "pcsel.countable");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_select_t, outStructSize) == 0x5C, "pcsel.outStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_select_t, outRegLo) == 0x60, "pcsel.outRegLo");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_select_t, outRegHi) == 0x64, "pcsel.outRegHi");

typedef struct qct_escape_perfcounter_deselect {
    qct_escape_header_t header;     /* +0x00: escapeCode=0x10000003, subCommand=2 */
    uint32_t inStructSize;          /* +0x40: 24 */
    uint32_t group;                 /* +0x44: KGSL_PERFCOUNTER_GROUP_* */
    uint32_t countable;             /* +0x48: hardware countable id */
    uint32_t inReserved[4];         /* +0x4C..+0x5B */
    uint32_t outStructSize;         /* +0x5C: 16 */
    uint32_t outReserved[4];        /* +0x60..+0x6F */
} qct_escape_perfcounter_deselect_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_perfcounter_deselect_t) == QCT_ESCAPE_PERFCOUNTER_DESELECT_SIZE,
                  "qct_escape_perfcounter_deselect_t must be 112 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_deselect_t, inStructSize) == 0x40, "pcdesel.inStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_deselect_t, group) == 0x44, "pcdesel.group");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_deselect_t, countable) == 0x48, "pcdesel.countable");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_deselect_t, outStructSize) == 0x5C, "pcdesel.outStructSize");

typedef struct qct_escape_perfcounter_read {
    qct_escape_header_t header;     /* +0x00: escapeCode=0x10000004, subCommand=2 */
    uint32_t inStructSize;          /* +0x40: 24 */
    uint32_t group;                 /* +0x44: KGSL_PERFCOUNTER_GROUP_* */
    uint32_t countable;             /* +0x48: hardware countable id */
    uint32_t flags;                 /* +0x4C: bit0=1 skips redundant 0x44C/0x5EB flush */
    uint32_t inReserved[3];         /* +0x50..+0x5B */
    uint32_t outStructSize;         /* +0x5C: 24 */
    uint32_t outValueLo;            /* +0x60: counter value low 32 bits */
    uint32_t outValueHi;            /* +0x64: counter value high 32 bits */
    uint32_t outReserved[4];        /* +0x68..+0x77 */
} qct_escape_perfcounter_read_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_perfcounter_read_t) == QCT_ESCAPE_PERFCOUNTER_READ_SIZE,
                  "qct_escape_perfcounter_read_t must be 120 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_read_t, inStructSize) == 0x40, "pcread.inStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_read_t, group) == 0x44, "pcread.group");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_read_t, countable) == 0x48, "pcread.countable");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_read_t, flags) == 0x4C, "pcread.flags");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_read_t, outStructSize) == 0x5C, "pcread.outStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_read_t, outValueLo) == 0x60, "pcread.outValueLo");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_read_t, outValueHi) == 0x64, "pcread.outValueHi");

typedef struct qct_escape_perfcounter_multiselect_entry {
    uint32_t group;                 /* +0x00: KGSL_PERFCOUNTER_GROUP_* */
    uint32_t countable;             /* +0x04: hardware countable id */
    uint32_t status;                /* +0x08: 1 = selected/valid, 0 = failed */
    uint32_t outRegLo;              /* +0x0C: lower 32-bit counter MMIO register dword offset */
    uint32_t outRegHi;              /* +0x10: upper 32-bit counter MMIO register dword offset */
    uint32_t reserved[4];           /* +0x14..+0x23 */
} qct_escape_perfcounter_multiselect_entry_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_perfcounter_multiselect_entry_t) == QCT_ESCAPE_PERFCOUNTER_MULTISELECT_ENTRY_SIZE,
                  "qct_escape_perfcounter_multiselect_entry_t must be 36 bytes");

typedef struct qct_escape_perfcounter_multiselect {
    qct_escape_header_t header;     /* +0x00: escapeCode=0x10000005, subCommand=0x10000005 */
    uint32_t count;                 /* +0x40: number of entries */
    qct_escape_perfcounter_multiselect_entry_t entries[1]; /* +0x44: count entries */
} qct_escape_perfcounter_multiselect_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_perfcounter_multiselect_t) == QCT_ESCAPE_PERFCOUNTER_MULTISELECT_MIN_SIZE,
                  "qct_escape_perfcounter_multiselect_t must be 104 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_multiselect_t, count) == 0x40, "pcmultisel.count");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_multiselect_t, entries) == 0x44, "pcmultisel.entries");

typedef struct qct_escape_perfcounter_multideselect_entry {
    uint32_t group;                 /* +0x00: KGSL_PERFCOUNTER_GROUP_* */
    uint32_t countable;             /* +0x04: hardware countable id */
    uint32_t reserved[4];           /* +0x08..+0x17 */
} qct_escape_perfcounter_multideselect_entry_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_perfcounter_multideselect_entry_t) == QCT_ESCAPE_PERFCOUNTER_MULTIDESELECT_ENTRY_SIZE,
                  "qct_escape_perfcounter_multideselect_entry_t must be 24 bytes");

typedef struct qct_escape_perfcounter_multideselect {
    qct_escape_header_t header;     /* +0x00: escapeCode=0x10000006, subCommand=0x10000006 */
    uint32_t count;                 /* +0x40: number of entries */
    qct_escape_perfcounter_multideselect_entry_t entries[1]; /* +0x44: count entries */
} qct_escape_perfcounter_multideselect_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_perfcounter_multideselect_t) == QCT_ESCAPE_PERFCOUNTER_MULTIDESELECT_MIN_SIZE,
                  "qct_escape_perfcounter_multideselect_t must be 92 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_multideselect_t, count) == 0x40, "pcmultidesel.count");
QCT_STATIC_ASSERT(offsetof(qct_escape_perfcounter_multideselect_t, entries) == 0x44, "pcmultidesel.entries");

typedef struct qct_escape_powerstate_get_num_states {
    qct_escape_header_t header;     /* +0x00: escapeCode=0x10000007 */
    uint32_t inStructSize;          /* +0x40 */
    uint32_t inReserved;            /* +0x44 */
    uint32_t outStructSize;         /* +0x48 */
    uint32_t numPowerStates;        /* +0x4C: number of power states */
} qct_escape_powerstate_get_num_states_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_powerstate_get_num_states_t) == QCT_ESCAPE_POWERSTATE_GET_NUM_STATES_SIZE,
                  "qct_escape_powerstate_get_num_states_t must be 80 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_powerstate_get_num_states_t, numPowerStates) == 0x4C, "psnum.numPowerStates");

typedef struct qct_escape_powerstate_get_state_desc {
    qct_escape_header_t header;     /* +0x00: escapeCode=0x10000008 */
    uint32_t inStructSize;          /* +0x40 */
    uint32_t stateIndex;            /* +0x44: requested power state index */
    uint32_t outStructSize;         /* +0x48 */
    char     stateName[QCT_ESCAPE_POWERSTATE_NAME_LEN]; /* +0x4C..+0x5F: state name (non-empty when valid) */
    char     stateDesc[QCT_ESCAPE_POWERSTATE_MSG_LEN];  /* +0x60..+0x45F: description or error text */
} qct_escape_powerstate_get_state_desc_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_powerstate_get_state_desc_t) == QCT_ESCAPE_POWERSTATE_GET_STATE_DESC_SIZE,
                  "qct_escape_powerstate_get_state_desc_t must be 1120 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_powerstate_get_state_desc_t, stateIndex) == 0x44, "psdesc.stateIndex");
QCT_STATIC_ASSERT(offsetof(qct_escape_powerstate_get_state_desc_t, stateName) == 0x4C, "psdesc.stateName");
QCT_STATIC_ASSERT(offsetof(qct_escape_powerstate_get_state_desc_t, stateDesc) == 0x60, "psdesc.stateDesc");

typedef struct qct_escape_powerstate_beginregion {
    qct_escape_header_t header;     /* +0x00: escapeCode=0x10000009 */
    uint32_t inStructSize;          /* +0x40 */
    uint32_t perfLevel;             /* +0x44: requested performance level */
    uint32_t outStructSize;         /* +0x48 */
    uint32_t overridden;            /* +0x4C: 1 if lock/override succeeded */
    char     errMsg[QCT_ESCAPE_POWERSTATE_MSG_LEN]; /* +0x50..+0x44F */
} qct_escape_powerstate_beginregion_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_powerstate_beginregion_t) == QCT_ESCAPE_POWERSTATE_BEGINREGION_SIZE,
                  "qct_escape_powerstate_beginregion_t must be 1104 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_powerstate_beginregion_t, perfLevel) == 0x44, "psbegin.perfLevel");
QCT_STATIC_ASSERT(offsetof(qct_escape_powerstate_beginregion_t, overridden) == 0x4C, "psbegin.overridden");
QCT_STATIC_ASSERT(offsetof(qct_escape_powerstate_beginregion_t, errMsg) == 0x50, "psbegin.errMsg");

typedef struct qct_escape_powerstate_endregion {
    qct_escape_header_t header;     /* +0x00: escapeCode=0x1000000A */
    uint32_t inStructSize;          /* +0x40 */
    uint32_t inReserved;            /* +0x44 */
    uint32_t outStructSize;         /* +0x48 */
    uint32_t result;                /* +0x4C: 1 if region ended */
    uint32_t powerStateSustained;   /* +0x50: 1 if power level sustained (not overridden), 0 if overridden */
    char     errMsg[QCT_ESCAPE_POWERSTATE_MSG_LEN]; /* +0x54..+0x453 */
} qct_escape_powerstate_endregion_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_powerstate_endregion_t) == QCT_ESCAPE_POWERSTATE_ENDREGION_SIZE,
                  "qct_escape_powerstate_endregion_t must be 1108 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_powerstate_endregion_t, result) == 0x4C, "psend.result");
QCT_STATIC_ASSERT(offsetof(qct_escape_powerstate_endregion_t, powerStateSustained) == 0x50, "psend.powerStateSustained");
QCT_STATIC_ASSERT(offsetof(qct_escape_powerstate_endregion_t, errMsg) == 0x54, "psend.errMsg");

typedef struct qct_escape_gpu_static_info {
    qct_escape_header_t header; /* +0x00 */
    uint32_t inStructSize;      /* +0x40 */
    uint32_t numLevels;         /* +0x44: 0 to query count */
    uint32_t reserved_48[2];    /* +0x48..+0x4F */
    uint32_t maxFreqKhz;        /* +0x50 */
    uint32_t minFreqKhz;        /* +0x54 */
    uint32_t numDomains;        /* +0x58 */
    uint32_t outNumLevels;      /* +0x5C */
    uint64_t freqKhz[1];        /* +0x60: count when numLevels == 0, else freqKhz[numLevels] */
} qct_escape_gpu_static_info_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_gpu_static_info_t) == QCT_ESCAPE_GET_GPU_STATIC_INFO_MIN_SIZE,
                  "qct_escape_gpu_static_info_t must be 104 bytes base");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_t, header) == 0x00, "ginfo0.header");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_t, inStructSize) == 0x40, "ginfo0.inStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_t, numLevels) == 0x44, "ginfo0.numLevels");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_t, maxFreqKhz) == 0x50, "ginfo0.maxFreqKhz");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_t, minFreqKhz) == 0x54, "ginfo0.minFreqKhz");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_t, numDomains) == 0x58, "ginfo0.numDomains");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_t, outNumLevels) == 0x5C, "ginfo0.outNumLevels");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_t, freqKhz) == 0x60, "ginfo0.freqKhz");

typedef struct qct_escape_gpu_frequency {
    qct_escape_header_t header; /* +0x00 */
    uint32_t inStructSize;      /* +0x40 */
    uint32_t reserved_44;       /* +0x44 */
    uint64_t reserved_48;       /* +0x48..+0x4F */
    uint32_t outStructSize;     /* +0x50 */
    uint32_t reserved_54;       /* +0x54 */
    uint64_t maxOrLastFreqKhz;  /* +0x58 */
    uint64_t curFreqKhz;        /* +0x60 */
    uint32_t throttleFlags;     /* +0x68: 0, 1, 2, 4 */
    uint32_t reserved_6c;       /* +0x6C..+0x6F */
} qct_escape_gpu_frequency_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_gpu_frequency_t) == QCT_ESCAPE_GET_GPU_FREQUENCY_SIZE,
                  "qct_escape_gpu_frequency_t must be 112 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_frequency_t, header) == 0x00, "ginfo1.header");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_frequency_t, inStructSize) == 0x40, "ginfo1.inStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_frequency_t, outStructSize) == 0x50, "ginfo1.outStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_frequency_t, maxOrLastFreqKhz) == 0x58, "ginfo1.maxOrLastFreqKhz");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_frequency_t, curFreqKhz) == 0x60, "ginfo1.curFreqKhz");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_frequency_t, throttleFlags) == 0x68, "ginfo1.throttleFlags");

typedef struct qct_escape_gpu_frequency_info {
    qct_escape_header_t header; /* +0x00 */
    uint32_t inStructSize;      /* +0x40 */
    uint32_t numLevels;         /* +0x44: 0 to query count */
    uint32_t reserved_48[2];    /* +0x48..+0x4F */
    uint64_t totalTimestamp;    /* +0x50 */
    uint32_t outNumLevels;      /* +0x58 */
    uint32_t reserved_5c;       /* +0x5C */
    uint64_t timeInState[1];    /* +0x60: count when numLevels == 0, else timeInState[numLevels] */
} qct_escape_gpu_frequency_info_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_gpu_frequency_info_t) == QCT_ESCAPE_GET_GPU_FREQUENCY_INFO_MIN_SIZE,
                  "qct_escape_gpu_frequency_info_t must be 104 bytes base");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_frequency_info_t, header) == 0x00, "ginfo2.header");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_frequency_info_t, inStructSize) == 0x40, "ginfo2.inStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_frequency_info_t, numLevels) == 0x44, "ginfo2.numLevels");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_frequency_info_t, totalTimestamp) == 0x50, "ginfo2.totalTimestamp");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_frequency_info_t, outNumLevels) == 0x58, "ginfo2.outNumLevels");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_frequency_info_t, timeInState) == 0x60, "ginfo2.timeInState");

typedef struct qct_gpu_power_state_entry {
    uint64_t activeTime;        /* +0x00 */
    uint64_t residency;         /* +0x08 */
} qct_gpu_power_state_entry_t;

QCT_STATIC_ASSERT(sizeof(qct_gpu_power_state_entry_t) == 16u, "qct_gpu_power_state_entry_t must be 16 bytes");
QCT_STATIC_ASSERT(offsetof(qct_gpu_power_state_entry_t, activeTime) == 0x00, "pstate.activeTime");
QCT_STATIC_ASSERT(offsetof(qct_gpu_power_state_entry_t, residency) == 0x08, "pstate.residency");

typedef struct qct_escape_gpu_power_info {
    qct_escape_header_t header;                                 /* +0x00 */
    uint32_t inStructSize;                                      /* +0x40 */
    uint32_t powerStateCount;                                   /* +0x44: must be 4 */
    uint32_t reserved_48[2];                                    /* +0x48..+0x4F */
    uint64_t totalTimestamp;                                    /* +0x50 */
    uint32_t outPowerStateCount;                                /* +0x58: 4 */
    uint32_t reserved_5c;                                       /* +0x5C */
    qct_gpu_power_state_entry_t states[QCT_ESCAPE_GPU_POWER_STATE_COUNT]; /* +0x60..+0x9F */
} qct_escape_gpu_power_info_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_gpu_power_info_t) == QCT_ESCAPE_GET_GPU_POWER_INFO_SIZE,
                  "qct_escape_gpu_power_info_t must be 160 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_power_info_t, header) == 0x00, "ginfo3.header");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_power_info_t, inStructSize) == 0x40, "ginfo3.inStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_power_info_t, powerStateCount) == 0x44, "ginfo3.powerStateCount");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_power_info_t, totalTimestamp) == 0x50, "ginfo3.totalTimestamp");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_power_info_t, outPowerStateCount) == 0x58, "ginfo3.outPowerStateCount");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_power_info_t, states) == 0x60, "ginfo3.states");

typedef struct qct_escape_gpu_static_info_v2 {
    qct_escape_header_t header; /* +0x00 */
    uint32_t inStructSize;      /* +0x40 */
    uint32_t numFreqLevels;     /* +0x44 */
    uint32_t numBwLevels;       /* +0x48 */
    uint32_t version;           /* +0x4C: <= 2 */
    uint8_t  reserved_50[48];   /* +0x50..+0x7F */
    uint32_t maxFreqKhz;        /* +0x80 */
    uint32_t minFreqKhz;        /* +0x84 */
    uint32_t numDomains;        /* +0x88 */
    uint32_t outNumFreqLevels;  /* +0x8C */
    uint32_t outNumBwLevels;    /* +0x90 */
    uint32_t maxBwOrFlags;      /* +0x94 */
    uint8_t  reserved_98[40];   /* +0x98..+0xBF */
    uint64_t levels[1];         /* +0xC0: freqKhz[numFreqLevels] followed by bwMb[numBwLevels] */
} qct_escape_gpu_static_info_v2_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_gpu_static_info_v2_t) == QCT_ESCAPE_GET_GPU_STATIC_INFO_V2_MIN_SIZE,
                  "qct_escape_gpu_static_info_v2_t must be 200 bytes base");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_v2_t, header) == 0x00, "ginfo4.header");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_v2_t, inStructSize) == 0x40, "ginfo4.inStructSize");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_v2_t, numFreqLevels) == 0x44, "ginfo4.numFreqLevels");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_v2_t, numBwLevels) == 0x48, "ginfo4.numBwLevels");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_v2_t, version) == 0x4C, "ginfo4.version");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_v2_t, maxFreqKhz) == 0x80, "ginfo4.maxFreqKhz");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_v2_t, minFreqKhz) == 0x84, "ginfo4.minFreqKhz");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_v2_t, numDomains) == 0x88, "ginfo4.numDomains");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_v2_t, outNumFreqLevels) == 0x8C, "ginfo4.outNumFreqLevels");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_v2_t, outNumBwLevels) == 0x90, "ginfo4.outNumBwLevels");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_v2_t, maxBwOrFlags) == 0x94, "ginfo4.maxBwOrFlags");
QCT_STATIC_ASSERT(offsetof(qct_escape_gpu_static_info_v2_t, levels) == 0xC0, "ginfo4.levels");

/* =========================================================================
 * 5. CreateContext / CreateContextVirtual PrivateDriverData (64 Bytes)
 * ========================================================================= */

#define QCT_CREATE_CONTEXT_PRIVDATA_SIZE    64u

#define QCT_CTX_FLAG_VIRTUAL_CONTEXT        (1u << 0)
#define QCT_CTX_FLAG_PREEMPT_OR_SECURE      (1u << 1)

enum qct_umd_api_type {
    QCT_UMD_API_INTERNAL = 0,
    QCT_UMD_API_DX11     = 2,
    QCT_UMD_API_DX12     = 3,
    QCT_UMD_API_VULKAN   = 5
};

typedef struct qct_create_context_privdata {
    uint32_t enginePrivate;             /* +0x00 */
    uint32_t flags;                     /* +0x04 */
    uint32_t umdApiType;                /* +0x08 */
    uint32_t dmaBufferSize;             /* +0x0C */
    uint32_t allocationListSize;        /* +0x10 */
    uint32_t patchLocationListSize;     /* +0x14 */
    uint32_t priority;                  /* +0x18 */
    uint32_t dmaBufferPrivateDataSize;  /* +0x1C */
    uint8_t  reserved[32];              /* +0x20..+0x3F */
} qct_create_context_privdata_t;

QCT_STATIC_ASSERT(sizeof(qct_create_context_privdata_t) == QCT_CREATE_CONTEXT_PRIVDATA_SIZE,
                  "qct_create_context_privdata_t must be 64 bytes");
QCT_STATIC_ASSERT(offsetof(qct_create_context_privdata_t, enginePrivate) == 0x00, "ctx.enginePrivate");
QCT_STATIC_ASSERT(offsetof(qct_create_context_privdata_t, flags) == 0x04, "ctx.flags");
QCT_STATIC_ASSERT(offsetof(qct_create_context_privdata_t, umdApiType) == 0x08, "ctx.umdApiType");
QCT_STATIC_ASSERT(offsetof(qct_create_context_privdata_t, dmaBufferSize) == 0x0C, "ctx.dmaBufferSize");
QCT_STATIC_ASSERT(offsetof(qct_create_context_privdata_t, allocationListSize) == 0x10, "ctx.allocationListSize");
QCT_STATIC_ASSERT(offsetof(qct_create_context_privdata_t, patchLocationListSize) == 0x14, "ctx.patchLocationListSize");
QCT_STATIC_ASSERT(offsetof(qct_create_context_privdata_t, priority) == 0x18, "ctx.priority");
QCT_STATIC_ASSERT(offsetof(qct_create_context_privdata_t, dmaBufferPrivateDataSize) == 0x1C, "ctx.dmaBufferPrivateDataSize");

/* =========================================================================
 * 6. SubmitCommandVirtual / HwQueue / Render / Patch Structures
 * ========================================================================= */

#define QCT_PRIVDATA_MAGIC                  0xCCAABBEEu /* -861226002 */
#define QCT_PRIVDATA_HEADER_SIZE            52u         /* 0x34 */
#define QCT_PRIVDATA_FLAG_CRC32             (1u << 0)
#define QCT_PRIVDATA_CRC_POLY               0x04C11DB7u

#define QCT_PRIVDATA_BLOCK_END              0xFADCAB00u /* -86201600 */
#define QCT_PRIVDATA_BLOCK_METADATA         0xFADCAB01u /* -86201599 */
#define QCT_PRIVDATA_BLOCK_HWL              0xFADCAB02u /* -86201598 */

#define QCT_A8X_BLOCK_IB1_CHAINING          0xCCCC0001u
#define QCT_A8X_BLOCK_TIMESTAMP             0xCCCC0002u
#define QCT_A8X_BLOCK_TLB_FLUSH             0xEEEE0002u

/* qct_a8x_ib1_chaining_block_t.flags (packed-offset checked via flags bit 2 at 0x140044524) */
#define QCT_IB1_CHAIN_FLAG_PERF_HINT        (1u << 1)
#define QCT_IB1_CHAIN_FLAG_PACKED_OFFSET    (1u << 2)
#define QCT_IB1_CHAIN_FLAG_SECURE           (1u << 3)
#define QCT_IB1_CHAIN_FLAG_AQE              (1u << 4)
#define QCT_IB1_CHAIN_FLAG_PREEMPTION       (1u << 5)
#define QCT_IB1_CHAIN_FREQ_HINT_SHIFT       6u
#define QCT_IB1_CHAIN_FREQ_HINT_MASK        0x7Fu

#define QCT_IB1_ENTRY_FLAG_BIT1             (1u << 1)
#define QCT_IB1_PACK_OFFSET_DWORDS(offDw, cntDw) \
    ((((uint32_t)(offDw) & 0xFFFu) << 20) | ((uint32_t)(cntDw) & 0xFFFFFu))

#define QCT_A8X_TIMESTAMP_DATA_SIZE         40u
#define QCT_A8X_TLB_FLUSH_BLOCK_SIZE        32u
#define QCT_A8X_TLB_FLUSH_ALLOWED_API       QCT_UMD_API_INTERNAL /* 0xEEEE0002 rejects non-zero umdApiType */

typedef struct qct_privdata_header {
    uint32_t magic;         /* +0x00: QCT_PRIVDATA_MAGIC (0xCCAABBEE) */
    uint32_t flags;         /* +0x04: bit 0 enables CRC32 */
    uint32_t totalSize;     /* +0x08 */
    uint32_t crc32;         /* +0x0C */
    uint32_t blockCount;    /* +0x10 */
    uint32_t reserved[8];   /* +0x14..+0x33 */
} qct_privdata_header_t;

QCT_STATIC_ASSERT(sizeof(qct_privdata_header_t) == QCT_PRIVDATA_HEADER_SIZE,
                  "qct_privdata_header_t must be 52 bytes");
QCT_STATIC_ASSERT(offsetof(qct_privdata_header_t, magic) == 0x00, "pdhdr.magic");
QCT_STATIC_ASSERT(offsetof(qct_privdata_header_t, flags) == 0x04, "pdhdr.flags");
QCT_STATIC_ASSERT(offsetof(qct_privdata_header_t, totalSize) == 0x08, "pdhdr.totalSize");
QCT_STATIC_ASSERT(offsetof(qct_privdata_header_t, crc32) == 0x0C, "pdhdr.crc32");
QCT_STATIC_ASSERT(offsetof(qct_privdata_header_t, blockCount) == 0x10, "pdhdr.blockCount");

typedef struct qct_privdata_block_header {
    uint32_t blockId;       /* +0x00 */
    uint32_t blockSize;     /* +0x04 (inclusive of 8-byte header) */
} qct_privdata_block_header_t;

QCT_STATIC_ASSERT(sizeof(qct_privdata_block_header_t) == 8u,
                  "qct_privdata_block_header_t must be 8 bytes");
QCT_STATIC_ASSERT(offsetof(qct_privdata_block_header_t, blockId) == 0x00, "blkhdr.blockId");
QCT_STATIC_ASSERT(offsetof(qct_privdata_block_header_t, blockSize) == 0x04, "blkhdr.blockSize");

typedef struct qct_privdata_metadata_block {
    qct_privdata_block_header_t hdr; /* +0x00: blockId=0xFADCAB01, blockSize=52 */
    uint32_t clientHint;             /* +0x08 (<= 6) */
    uint32_t reserved0;              /* +0x0C */
    uint32_t metadataValue;          /* +0x10 */
    uint32_t reserved[8];            /* +0x14..+0x33 */
} qct_privdata_metadata_block_t;

QCT_STATIC_ASSERT(sizeof(qct_privdata_metadata_block_t) == 52u,
                  "qct_privdata_metadata_block_t must be 52 bytes");
QCT_STATIC_ASSERT(offsetof(qct_privdata_metadata_block_t, hdr) == 0x00, "meta.hdr");
QCT_STATIC_ASSERT(offsetof(qct_privdata_metadata_block_t, clientHint) == 0x08, "meta.clientHint");
QCT_STATIC_ASSERT(offsetof(qct_privdata_metadata_block_t, metadataValue) == 0x10, "meta.metadataValue");

typedef struct qct_ib1_cmdbuf_entry {
    uint32_t entryFlags;        /* +0x00 */
    uint32_t numDwordsOrPacked; /* +0x04: packed (offDw<<20)|(cntDw) when chain->flags & 4 */
    uint32_t gpuVaLo;           /* +0x08 (unaligned 64-bit split) */
    uint32_t gpuVaHi;           /* +0x0C */
    uint32_t reserved[2];       /* +0x10..+0x17 */
} qct_ib1_cmdbuf_entry_t;

QCT_STATIC_ASSERT(sizeof(qct_ib1_cmdbuf_entry_t) == 24u,
                  "qct_ib1_cmdbuf_entry_t must be 24 bytes");
QCT_STATIC_ASSERT(offsetof(qct_ib1_cmdbuf_entry_t, entryFlags) == 0x00, "ib1e.entryFlags");
QCT_STATIC_ASSERT(offsetof(qct_ib1_cmdbuf_entry_t, numDwordsOrPacked) == 0x04, "ib1e.numDwordsOrPacked");
QCT_STATIC_ASSERT(offsetof(qct_ib1_cmdbuf_entry_t, gpuVaLo) == 0x08, "ib1e.gpuVaLo");
QCT_STATIC_ASSERT(offsetof(qct_ib1_cmdbuf_entry_t, gpuVaHi) == 0x0C, "ib1e.gpuVaHi");

typedef struct qct_a8x_ib1_chaining_block {
    qct_privdata_block_header_t hdr;    /* +0x00: blockId=0xCCCC0001, blockSize=80+24*N */
    uint32_t flags;                     /* +0x08 */
    uint32_t reserved0[7];              /* +0x0C..+0x27 */
    uint32_t numCmdBuffers;             /* +0x28 */
    uint32_t reserved1[9];              /* +0x2C..+0x4F */
    qct_ib1_cmdbuf_entry_t entries[1];  /* +0x50..+0x67 */
} qct_a8x_ib1_chaining_block_t;

QCT_STATIC_ASSERT(sizeof(qct_a8x_ib1_chaining_block_t) == 104u,
                  "qct_a8x_ib1_chaining_block_t must be 104 bytes (1 entry)");
QCT_STATIC_ASSERT(offsetof(qct_a8x_ib1_chaining_block_t, hdr) == 0x00, "ib1.hdr");
QCT_STATIC_ASSERT(offsetof(qct_a8x_ib1_chaining_block_t, flags) == 0x08, "ib1.flags");
QCT_STATIC_ASSERT(offsetof(qct_a8x_ib1_chaining_block_t, numCmdBuffers) == 0x28, "ib1.numCmdBuffers");
QCT_STATIC_ASSERT(offsetof(qct_a8x_ib1_chaining_block_t, entries) == 0x50, "ib1.entries");

typedef struct qct_a8x_timestamp_block {
    qct_privdata_block_header_t hdr; /* +0x00: blockId=0xCCCC0002, blockSize=24 */
    uint32_t timestampGpuVaLo;       /* +0x08 */
    uint32_t timestampGpuVaHi;       /* +0x0C */
    uint32_t timestampDataSize;      /* +0x10: must be 40 */
    uint32_t reserved;               /* +0x14 */
} qct_a8x_timestamp_block_t;

QCT_STATIC_ASSERT(sizeof(qct_a8x_timestamp_block_t) == 24u,
                  "qct_a8x_timestamp_block_t must be 24 bytes");
QCT_STATIC_ASSERT(offsetof(qct_a8x_timestamp_block_t, hdr) == 0x00, "ts.hdr");
QCT_STATIC_ASSERT(offsetof(qct_a8x_timestamp_block_t, timestampGpuVaLo) == 0x08, "ts.timestampGpuVaLo");
QCT_STATIC_ASSERT(offsetof(qct_a8x_timestamp_block_t, timestampGpuVaHi) == 0x0C, "ts.timestampGpuVaHi");
QCT_STATIC_ASSERT(offsetof(qct_a8x_timestamp_block_t, timestampDataSize) == 0x10, "ts.timestampDataSize");

typedef struct qct_a8x_tlb_flush_block {
    qct_privdata_block_header_t hdr; /* +0x00: blockId=0xEEEE0002, blockSize=32 */
    uint32_t payload[6];             /* +0x08..+0x1F */
} qct_a8x_tlb_flush_block_t;

QCT_STATIC_ASSERT(sizeof(qct_a8x_tlb_flush_block_t) == QCT_A8X_TLB_FLUSH_BLOCK_SIZE,
                  "qct_a8x_tlb_flush_block_t must be 32 bytes");
QCT_STATIC_ASSERT(offsetof(qct_a8x_tlb_flush_block_t, hdr) == 0x00, "tlb.hdr");
QCT_STATIC_ASSERT(offsetof(qct_a8x_tlb_flush_block_t, payload) == 0x08, "tlb.payload");

/* HwQueue kernel-ring submission descriptor (14 DWORDs = 56 bytes, sub_140044AF0) */
#define QCT_HWQUEUE_DESC_MAGIC              0x000000015CA1AB1EULL
#define QCT_HWQUEUE_DESC_DWORDS             14u

typedef struct qct_hwqueue_submit_desc {
    uint64_t magic;                     /* +0x00: QCT_HWQUEUE_DESC_MAGIC */
    uint32_t totalDwords;               /* +0x08: 14 + ceil(cmdBytes / 4) */
    uint32_t versionOrType;             /* +0x0C: 1 */
    uint32_t reserved_10;               /* +0x10 */
    uint32_t cmdGpuVaLo;                /* +0x14 (unaligned 64-bit split) */
    uint32_t cmdGpuVaHi;                /* +0x18 */
    uint32_t privDataVaOrHandleLo;      /* +0x1C (unaligned 64-bit split) */
    uint32_t privDataVaOrHandleHi;      /* +0x20 */
    uint32_t flagsOrContext;            /* +0x24 */
    uint64_t commandBufferVaOrTag;      /* +0x28 */
    uint32_t prependedDwords;           /* +0x30 */
    uint32_t commandDwords;             /* +0x34 */
} qct_hwqueue_submit_desc_t;

QCT_STATIC_ASSERT(sizeof(qct_hwqueue_submit_desc_t) == (QCT_HWQUEUE_DESC_DWORDS * 4u),
                  "qct_hwqueue_submit_desc_t must be 56 bytes (14 DWORDs)");
QCT_STATIC_ASSERT(offsetof(qct_hwqueue_submit_desc_t, magic) == 0x00, "hwq.magic");
QCT_STATIC_ASSERT(offsetof(qct_hwqueue_submit_desc_t, totalDwords) == 0x08, "hwq.totalDwords");
QCT_STATIC_ASSERT(offsetof(qct_hwqueue_submit_desc_t, versionOrType) == 0x0C, "hwq.versionOrType");
QCT_STATIC_ASSERT(offsetof(qct_hwqueue_submit_desc_t, cmdGpuVaLo) == 0x14, "hwq.cmdGpuVaLo");
QCT_STATIC_ASSERT(offsetof(qct_hwqueue_submit_desc_t, cmdGpuVaHi) == 0x18, "hwq.cmdGpuVaHi");
QCT_STATIC_ASSERT(offsetof(qct_hwqueue_submit_desc_t, privDataVaOrHandleLo) == 0x1C, "hwq.privDataVaOrHandleLo");
QCT_STATIC_ASSERT(offsetof(qct_hwqueue_submit_desc_t, privDataVaOrHandleHi) == 0x20, "hwq.privDataVaOrHandleHi");
QCT_STATIC_ASSERT(offsetof(qct_hwqueue_submit_desc_t, flagsOrContext) == 0x24, "hwq.flagsOrContext");
QCT_STATIC_ASSERT(offsetof(qct_hwqueue_submit_desc_t, commandBufferVaOrTag) == 0x28, "hwq.commandBufferVaOrTag");
QCT_STATIC_ASSERT(offsetof(qct_hwqueue_submit_desc_t, prependedDwords) == 0x30, "hwq.prependedDwords");
QCT_STATIC_ASSERT(offsetof(qct_hwqueue_submit_desc_t, commandDwords) == 0x34, "hwq.commandDwords");

/* Legacy DxKmDdiRender / DxKmDdiPatch constants & embedded render header */
#define QCT_RENDER_PRIV_MAGIC               0x13579024u
#define QCT_RENDER_PRIV_FOOTER_MAGIC        0x86420135u
#define QCT_RENDER_PRIV_FLAG_CRC            (1u << 3)
#define QCT_PATCH_OFFSET_SET_TILEMODE_LINEAR 0xEEEEEEEEu

typedef struct qct_render_priv_header {
    uint32_t magic;         /* +0x00: 0x13579024 */
    uint32_t payloadSize;   /* +0x04 */
    uint32_t flags;         /* +0x08 */
    uint32_t data[20];      /* +0x0C..+0x5B */
    uint32_t footerMagic;   /* +0x5C: 0x86420135 */
} qct_render_priv_header_t;

QCT_STATIC_ASSERT(sizeof(qct_render_priv_header_t) == 96u,
                  "qct_render_priv_header_t must be 96 bytes");
QCT_STATIC_ASSERT(offsetof(qct_render_priv_header_t, magic) == 0x00, "rnd.magic");
QCT_STATIC_ASSERT(offsetof(qct_render_priv_header_t, payloadSize) == 0x04, "rnd.payloadSize");
QCT_STATIC_ASSERT(offsetof(qct_render_priv_header_t, flags) == 0x08, "rnd.flags");
QCT_STATIC_ASSERT(offsetof(qct_render_priv_header_t, data) == 0x0C, "rnd.data");
QCT_STATIC_ASSERT(offsetof(qct_render_priv_header_t, footerMagic) == 0x5C, "rnd.footerMagic");

/* =========================================================================
 * 9. Xiaomi 15 Open-Source Diagnostic Trace Escape (0x0000DD87)
 * ========================================================================= */

#define QCT_ESCAPE_DADA_DUMP_TRACE          0x0000DD87u
#define QCT_DADA_TRACE_CAPACITY             64u

enum qct_dada_trace_event {
    QCT_TRACE_NONE          = 0u,
    QCT_TRACE_START_DEVICE  = 1u,
    QCT_TRACE_QUERY_ADAPTER = 2u,
    QCT_TRACE_ESCAPE        = 3u,
    QCT_TRACE_CREATE_ALLOC  = 4u,
    QCT_TRACE_CREATE_CTX    = 5u,
    QCT_TRACE_SUBMIT_VIRT   = 6u,
    QCT_TRACE_SUBMIT_LEGACY = 7u,
    QCT_TRACE_GPU_FAULT     = 8u,
    QCT_TRACE_SET_ROOT_PT   = 9u
};

typedef struct qct_dada_trace_entry {
    uint32_t seq;       /* +0x00: 1-based monotonic sequence */
    uint32_t event;     /* +0x04: enum qct_dada_trace_event */
    uint32_t arg0;      /* +0x08: opcode / type / flags */
    uint32_t arg1;      /* +0x0C: size / node / subresource count */
    uint32_t arg2;      /* +0x10: extra detail / ibCount / hdrStatus */
    int32_t  status;    /* +0x14: NTSTATUS */
    uint64_t qpc;       /* +0x18: KeQueryPerformanceCounter timestamp */
} qct_dada_trace_entry_t;

QCT_STATIC_ASSERT(sizeof(qct_dada_trace_entry_t) == 32u,
                  "qct_dada_trace_entry_t must be 32 bytes");
QCT_STATIC_ASSERT(offsetof(qct_dada_trace_entry_t, qpc) == 0x18, "trace.qpc");

typedef struct qct_escape_dada_dump_trace {
    qct_escape_header_t    hdr;              /* +0x000: 64 bytes */
    uint32_t               totalEvents;      /* +0x040 */
    uint32_t               returnedCount;    /* +0x044 */
    uint32_t               queryCount;       /* +0x048 */
    uint32_t               escapeCount;      /* +0x04C */
    uint32_t               allocCount;       /* +0x050 */
    uint32_t               ctxCount;         /* +0x054 */
    uint32_t               submitCount;      /* +0x058 */
    uint32_t               faultCount;       /* +0x05C */
    uint32_t               activeChipRevId;  /* +0x060 */
    uint32_t               gpuOnline;        /* +0x064 */
    int32_t                lastFailedStatus; /* +0x068 */
    uint32_t               gpuFaultStatus;   /* +0x06C */
    qct_dada_trace_entry_t entries[QCT_DADA_TRACE_CAPACITY]; /* +0x070: 2048 bytes */
} qct_escape_dada_dump_trace_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_dada_dump_trace_t) == 2160u,
                  "qct_escape_dada_dump_trace_t must be 2160 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_dada_dump_trace_t, totalEvents) == 0x040, "dump.totalEvents");
QCT_STATIC_ASSERT(offsetof(qct_escape_dada_dump_trace_t, entries) == 0x070, "dump.entries");

#define QCT_ESCAPE_DADA_DPU_INFO            0x0000DD88u
#define QCT_DADA_DPU_MAX_PIPES              4u

typedef struct qct_dada_dpu_pipe_info {
    uint32_t base;              /* +0x00: offset from MDP_BASE (0xAE01000) */
    uint32_t offset;            /* +0x04: byte offset from firmware GOP base */
    uint32_t origSrcSize;       /* +0x08: +0x00 SSPP_SRC_SIZE */
    uint32_t origImgSize;       /* +0x0C: +0x04 SSPP_SRC_IMG_SIZE */
    uint32_t origSrcXy;         /* +0x10: +0x08 SSPP_SRC_XY */
    uint32_t origOutSize;       /* +0x14: +0x0C SSPP_OUT_SIZE */
    uint32_t origOutXy;         /* +0x18: +0x10 SSPP_OUT_XY */
    uint32_t origAddr0;         /* +0x1C: +0x14 SSPP_SRC0_ADDR */
    uint32_t origAddr2;         /* +0x20: +0x1C SSPP_SRC2_ADDR */
    uint32_t origStride0;       /* +0x24: +0x24 SSPP_SRC_YSTRIDE0 */
    uint32_t origStride1;       /* +0x28: +0x28 SSPP_SRC_YSTRIDE1 */
    uint32_t origFormat;        /* +0x2C: +0x30 SSPP_SRC_FORMAT */
    uint32_t origUnpack;        /* +0x30: +0x34 SSPP_SRC_UNPACK_PATTERN */
    uint32_t origOpMode;        /* +0x34: +0x38 SSPP_SRC_OP_MODE */
    uint32_t origUbwcStatic44;  /* +0x38: +0x44 SSPP_UBWC_STATIC_CTRL */
    uint32_t origFetchConfig48; /* +0x3C: +0x48 SSPP_FETCH_CONFIG */
} qct_dada_dpu_pipe_info_t;

QCT_STATIC_ASSERT(sizeof(qct_dada_dpu_pipe_info_t) == 64u,
                  "qct_dada_dpu_pipe_info_t must be 64 bytes");

typedef struct qct_escape_dada_dpu_info {
    qct_escape_header_t       hdr;              /* +0x000: 64 bytes */
    uint32_t                  dpuEnabled;       /* +0x040 */
    uint32_t                  dpuUbwcEnabled;   /* +0x044 */
    int32_t                   dpuInitStatus;    /* +0x048 */
    uint32_t                  dpuProofMask;     /* +0x04C */
    uint64_t                  segmentPhys;      /* +0x050 */
    uint64_t                  segmentSize;      /* +0x058 */
    uint32_t                  hwVersion;        /* +0x060: 0xAE00000 */
    uint32_t                  mdssUbwcStatic;   /* +0x064: 0xAE00144 */
    uint32_t                  mdssUbwcCtrl2;    /* +0x068: 0xAE00150 */
    uint32_t                  mdssBwc;          /* +0x06C: 0xAE00180 */
    uint32_t                  pipeCount;        /* +0x070 */
    uint32_t                  ctlCount;         /* +0x074 */
    uint32_t                  intfBase;         /* +0x078 */
    uint32_t                  tePeriod100ns;    /* +0x07C */
    uint64_t                  queuedFlips;      /* +0x080 */
    uint64_t                  appliedFlips;     /* +0x088 */
    uint64_t                  ubwcFlips;        /* +0x090 */
    uint64_t                  gopFallbacks;     /* +0x098 */
    uint64_t                  teEdges;          /* +0x0A0 */
    uint32_t                  lastFlipMode;     /* +0x0A8: 0=GOP, 1=LINEAR, 2=UBWC, 3=MACROTILE */
    uint32_t                  ubwcErrStatus;    /* +0x0AC: latched UBWC error status */
    uint32_t                  smmuSmr[2];       /* +0x0B0 */
    uint32_t                  smmuS2cr[2];      /* +0x0B8 */
    uint32_t                  lastTileFlags;    /* +0x0C0 */
    uint32_t                  lastFormat;       /* +0x0C4 */
    uint32_t                  lastPitch;        /* +0x0C8 */
    uint32_t                  lastMetaPitch;    /* +0x0CC */
    qct_dada_dpu_pipe_info_t  pipes[QCT_DADA_DPU_MAX_PIPES]; /* +0x0D0: 256 bytes */
    uint64_t                  directFlips;      /* +0x1D0: Phase 2 DirectFlip commits */
    uint64_t                  mpoFlips;         /* +0x1D8: Phase 2 multi-plane MPO commits */
} qct_escape_dada_dpu_info_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_dada_dpu_info_t) == 480u,
                  "qct_escape_dada_dpu_info_t must be 480 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_dada_dpu_info_t, pipes) == 0x0D0, "dpuinfo.pipes");

#define QCT_ESCAPE_DADA_THERMAL_INFO        0x0000DD89u

typedef struct qct_escape_dada_thermal_info {
    qct_escape_header_t hdr;               /* +0x00: 64 bytes */
    int32_t             gpuTempDeciC;      /* +0x40: max(tsens2 1..8) in 0.1 C, MINLONG if N/A */
    int32_t             cpuTempDeciC;      /* +0x44: max(tsens0 1..14, tsens1 1..6) in 0.1 C */
    int32_t             cpuPerfTempDeciC;  /* +0x48: max(tsens0 1..14) 6 perf cores */
    int32_t             cpuPrimeTempDeciC; /* +0x4C: max(tsens1 1..6) 2 prime cores */
    uint32_t            gpuUtilPct;        /* +0x50: GMU hardware busy % (0..100) */
    uint32_t            coolingBand;       /* +0x54: current step_wise band (0..13) */
    uint32_t            llccStatus;        /* +0x58: bit0=GPU, bit1=GPUHTW, bit2=GBIF */
    uint32_t            llccHwInfo;        /* +0x5C: LLCC_COMMON_HW_INFO */
    uint32_t            clxStatus;         /* +0x60: bit0=CLX feat21, bit1=CLX tbl8, bit2=ACD setval */
    uint32_t            perfIndex;         /* +0x64: current OPP index (1..14) */
    uint32_t            perfCount;         /* +0x68: total OPP entries + 1 */
    uint32_t            reserved;          /* +0x6C */
} qct_escape_dada_thermal_info_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_dada_thermal_info_t) == 112u,
                  "qct_escape_dada_thermal_info_t must be 112 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_dada_thermal_info_t, gpuTempDeciC) == 0x40, "therm.gpuTempDeciC");
QCT_STATIC_ASSERT(offsetof(qct_escape_dada_thermal_info_t, cpuTempDeciC) == 0x44, "therm.cpuTempDeciC");

#define QCT_ESCAPE_DADA_SCHED_STATS         0x0000DD8Au

typedef struct qct_escape_dada_sched_stats {
    qct_escape_header_t hdr;                 /* +0x00: 64 bytes */
    uint32_t            subSameCtx;          /* +0x40 */
    uint32_t            subSwitchedSameProc; /* +0x44 */
    uint32_t            subChangedProc;      /* +0x48 */
    uint32_t            unmapDrainCnt;       /* +0x4C */
    uint32_t            tlbFlushCnt;         /* +0x50 */
    uint32_t            cpuBarrierStallCnt;  /* +0x54 */
    uint32_t            updatePtCnt;         /* +0x58 */
    uint32_t            updatePtReplaceCnt;  /* +0x5C */
} qct_escape_dada_sched_stats_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_dada_sched_stats_t) == 96u,
                  "qct_escape_dada_sched_stats_t must be 96 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_dada_sched_stats_t, subSameCtx) == 0x40, "sched.subSameCtx");

#define QCT_ESCAPE_DADA_PREEMPT_STATS       0x0000DD8Cu

typedef struct qct_escape_dada_preempt_stats {
    qct_escape_header_t hdr;                       /* +0x00: 64 bytes */
    uint32_t            enableMultiRing;           /* +0x40 */
    uint32_t            nrRings;                   /* +0x44 */
    uint32_t            preemptLevel;              /* +0x48 */
    uint32_t            curRing;                   /* +0x4C */
    uint32_t            preemptState;              /* +0x50 */
    uint32_t            gfxPreemptGranularity;     /* +0x54 */
    uint32_t            computePreemptGranularity; /* +0x58 */
    uint32_t            preemptTimeoutMs;          /* +0x5C */
    uint64_t            ringSubmitCount[4];        /* +0x60..+0x7F */
    uint64_t            ringCompletedFence[4];     /* +0x80..+0x9F */
    uint64_t            preemptTriggerCount;       /* +0xA0 */
    uint64_t            preemptCompleteCount;      /* +0xA8 */
    uint64_t            preemptFaultCount;         /* +0xB0 */
    uint64_t            preemptTimeoutCount;       /* +0xB8 */
    uint64_t            preemptTotalUs;            /* +0xC0 */
    uint64_t            preemptMaxUs;              /* +0xC8 */
    uint64_t            lastPreemptUs;             /* +0xD0 */
    uint64_t            reserved;                  /* +0xD8 */
} qct_escape_dada_preempt_stats_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_dada_preempt_stats_t) == 224u,
                  "qct_escape_dada_preempt_stats_t must be 224 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_dada_preempt_stats_t, ringSubmitCount) == 0x60, "preempt.ringSubmitCount");
QCT_STATIC_ASSERT(offsetof(qct_escape_dada_preempt_stats_t, preemptTriggerCount) == 0xA0, "preempt.triggerCount");

#define QCT_ESCAPE_DADA_IRIS_INFO           0x0000DD8Bu

typedef struct qct_escape_dada_iris_info {
    qct_escape_header_t hdr;           /* +0x000: 64 bytes */
    uint32_t            action;        /* +0x040: IN: 0=query, 1=boot/init, 2=shutdown */
    uint32_t            enabled;       /* +0x044: EnableIrisVpu reg value */
    uint32_t            state;         /* +0x048: 0=off, 1=booting, 2=hfi_ready, 3=error */
    uint32_t            lastStep;      /* +0x04C: bring-up step (0..99) */
    int32_t             initStatus;    /* +0x050: NTSTATUS */
    int32_t             scmStatus;     /* +0x054: last SMC x0 */
    uint64_t            scmResult;     /* +0x058: last SMC x1 */
    uint32_t            ctrlStatus;    /* +0x060: 0x0AA00000 + 0xA004C */
    uint32_t            intrStatus;    /* +0x064: 0x0AA00000 + 0xB000C */
    uint32_t            corePowerSt;   /* +0x068: 0x0AA00000 + 0xB0080 */
    uint32_t            pllMode;       /* +0x06C: 0x0AAF0000 + 0x00000 */
    uint32_t            mvs0cGdscr;    /* +0x070: 0x0AAF8034 */
    uint32_t            mvs0Gdscr;     /* +0x074: 0x0AAF8068 */
    uint32_t            smmuSlots[2];  /* +0x078: SID 0x1940, 0x1947 slots */
    uint32_t            smmuReason;    /* +0x080: DSB_* */
    uint32_t            hfiInitOk;     /* +0x084: 1 if HFI_CMD_INIT returned SUCCESS */
    uint32_t            hfiMsgCount;   /* +0x088: MSGQ packets received */
    uint32_t            hfiDbgCount;   /* +0x08C: DBGQ packets received */
    uint32_t            lastMsgType;   /* +0x090: last MSGQ packet type */
    uint32_t            lastMsgFlags;  /* +0x094: last MSGQ packet flags */
    uint64_t            queuePhys;     /* +0x098: physical addr of HFI queue region */
    uint32_t            fwBytes;       /* +0x0A0: loaded vpu35_4v.mbn bytes */
    uint32_t            fwPhNum;       /* +0x0A4: ELF phdr count */
    char                fwVersion[96]; /* +0x0A8: live HFI_PROP_IMAGE_VERSION string */
    char                sfrText[64];   /* +0x108: SFR failure text if any */
} qct_escape_dada_iris_info_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_dada_iris_info_t) == 328u,
                  "qct_escape_dada_iris_info_t must be 328 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_dada_iris_info_t, action) == 0x40, "iris.action");
QCT_STATIC_ASSERT(offsetof(qct_escape_dada_iris_info_t, scmResult) == 0x58, "iris.scmResult");
QCT_STATIC_ASSERT(offsetof(qct_escape_dada_iris_info_t, queuePhys) == 0x98, "iris.queuePhys");
QCT_STATIC_ASSERT(offsetof(qct_escape_dada_iris_info_t, fwVersion) == 0xA8, "iris.fwVersion");
QCT_STATIC_ASSERT(offsetof(qct_escape_dada_iris_info_t, sfrText) == 0x108, "iris.sfrText");

#define QCT_ESCAPE_DADA_VDISP_CTL           0x0000DD8Du

typedef struct qct_escape_dada_vdisp_ctl {
    qct_escape_header_t hdr;           /* +0x000: 64 bytes */
    uint32_t            action;        /* +0x040: IN: 0=query, 1=connect, 2=disconnect */
    uint32_t            reqWidth;      /* +0x044: IN: optional custom width (0=default list) */
    uint32_t            reqHeight;     /* +0x048: IN: optional custom height */
    uint32_t            reqHz;         /* +0x04C: IN: optional custom refresh Hz (60..144) */
    uint32_t            enabled;       /* +0x050: OUT: EnableVirtualDisplay active */
    uint32_t            connected;     /* +0x054: OUT: hotplug connected state */
    uint32_t            active;        /* +0x058: OUT: VidPn path 1->1 active */
    uint32_t            visible;       /* +0x05C: OUT: Source 1 visible */
    uint32_t            hdrActive;     /* +0x060: OUT: Target 1 HDR10 wire active */
    uint32_t            vsyncEnabled;  /* +0x064: OUT: Source 1 VSync enabled */
    uint32_t            width;         /* +0x068: OUT: committed width */
    uint32_t            height;        /* +0x06C: OUT: committed height */
    uint32_t            refreshHz;     /* +0x070: OUT: committed refresh Hz */
    uint32_t            reserved0;     /* +0x074 */
    uint64_t            flipCount;     /* +0x078: OUT: Target 1 flips */
    uint64_t            vsyncCount;    /* +0x080: OUT: Target 1 VSync notifications */
    uint64_t            lastPresentId; /* +0x088: OUT: Target 1 latest PresentId */
} qct_escape_dada_vdisp_ctl_t;

QCT_STATIC_ASSERT(sizeof(qct_escape_dada_vdisp_ctl_t) == 144u,
                  "qct_escape_dada_vdisp_ctl_t must be 144 bytes");
QCT_STATIC_ASSERT(offsetof(qct_escape_dada_vdisp_ctl_t, action) == 0x40, "vdisp.action");
QCT_STATIC_ASSERT(offsetof(qct_escape_dada_vdisp_ctl_t, flipCount) == 0x78, "vdisp.flipCount");

/* =========================================================================
 * 10. Iris VPU35 Video Adapter Info, VedEscape (0x1N001001..2007), & VedCmd
 * ========================================================================= */

#define QCT_VED_NODE_DECODE                 3u
#define QCT_VED_NODE_ENCODE                 6u
#define QCT_VED_NODE_AV1E_RESERVED          7u

#define QCT_ACTIVE_ENGINE_MASK_MULTINODE    0x11u /* bits 0 (3D), 4 (Compute) */
#define QCT_ACTIVE_ENGINE_MASK_IRIS_VPU     0x59u /* bits 0 (3D), 3 (Video Dec), 4 (Compute), 6 (Video Enc) */

#define QCT_VID_HW_VERSION_IRIS_VPU35       0x80100000u
#define QCT_VID_CHIP_ID_SM8750              0x57u
#define QCT_VID_CHIP_REV_SM8750             0x154u

/* UMDRIVERPRIVATE +0x1A8 decCodecMask */
#define QCT_VID_DEC_H264                    (1u << 0)  /* 0x001 */
#define QCT_VID_DEC_VC1                     (1u << 2)  /* 0x004 */
#define QCT_VID_DEC_MPEG2                   (1u << 3)  /* 0x008 */
#define QCT_VID_DEC_HEVC_MAIN               (1u << 5)  /* 0x020 */
#define QCT_VID_DEC_HEVC_MAIN10             (1u << 6)  /* 0x040 */
#define QCT_VID_DEC_VP8                     (1u << 7)  /* 0x080 */
#define QCT_VID_DEC_VP9_8BIT                (1u << 8)  /* 0x100 */
#define QCT_VID_DEC_VP9_10BIT               (1u << 9)  /* 0x200 */
#define QCT_VID_DEC_AV1_PROFILE0            (1u << 10) /* 0x400 */

/* UMDRIVERPRIVATE +0x1AC / +0x1B4 color format masks */
#define QCT_VID_COLOR_NV12                  (1u << 2)  /* 0x04 */
#define QCT_VID_COLOR_NV12_UBWC             (1u << 3)  /* 0x08 */
#define QCT_VID_COLOR_P010                  (1u << 4)  /* 0x10 */
#define QCT_VID_COLOR_TP10_UBWC             (1u << 5)  /* 0x20 */

/* UMDRIVERPRIVATE +0x1B0 encCodecMask (vpu35_4v.mbn has H.264/HEVC only; no AV1 encode) */
#define QCT_VID_ENC_H264                    (1u << 0)  /* 0x01 */
#define QCT_VID_ENC_HEVC                    (1u << 5)  /* 0x20 */

typedef struct qct_video_common_caps {
    uint16_t maxWidthMb;              /* +0x00 */
    uint16_t maxHeightMb;             /* +0x02 */
    uint8_t  minWidthMb;              /* +0x04 */
    uint8_t  minHeightMb;             /* +0x05 */
    uint16_t maxBitrateMbps;          /* +0x06 */
    uint32_t maxMbPerSec;             /* +0x08 */
    uint16_t maxHeightMbForFrameArea; /* +0x0C */
    uint8_t  maxBFramesOrDepth;       /* +0x0E */
    uint8_t  reserved;                /* +0x0F */
} qct_video_common_caps_t;

QCT_STATIC_ASSERT(sizeof(qct_video_common_caps_t) == 16u, "qct_video_common_caps_t must be 16 bytes");

typedef struct qct_video_info2 {
    uint32_t version;                          /* +0x000 (UMD +0x1A0) */
    uint32_t hwVersion;                        /* +0x004 (UMD +0x1A4) */
    uint32_t decCodecMask;                     /* +0x008 (UMD +0x1A8) */
    uint32_t decColorMask;                     /* +0x00C (UMD +0x1AC) */
    uint32_t encCodecMask;                     /* +0x010 (UMD +0x1B0) */
    uint32_t encColorMask;                     /* +0x014 (UMD +0x1B4) */
    qct_video_common_caps_t vc1_mpeg2_decCaps; /* +0x018 (UMD +0x1B8) */
    qct_video_common_caps_t mpeg2_h263_encCaps;/* +0x028 (UMD +0x1C8) */
    qct_video_common_caps_t h264_decCaps;      /* +0x038 (UMD +0x1D8) */
    qct_video_common_caps_t h264_encCaps;      /* +0x048 (UMD +0x1E8) */
    uint8_t  h264_encExtCaps[36];              /* +0x058 (UMD +0x1F8) */
    qct_video_common_caps_t vc1_decCaps;       /* +0x07C (UMD +0x21C) */
    qct_video_common_caps_t hevc_decCaps;      /* +0x08C (UMD +0x22C) */
    uint8_t  hevc_decExtCaps[24];              /* +0x09C (UMD +0x23C) */
    qct_video_common_caps_t hevc_encCaps;      /* +0x0B4 (UMD +0x254) */
    uint8_t  hevc_encExtCaps[32];              /* +0x0C4 (UMD +0x264) */
    qct_video_common_caps_t vp8_decCaps;       /* +0x0E4 (UMD +0x284) */
    qct_video_common_caps_t vp9_decCaps;       /* +0x0F4 (UMD +0x294) */
    uint8_t  vp9_ext[48];                      /* +0x104 (UMD +0x2A4) */
    qct_video_common_caps_t av1_encCaps;       /* +0x134 (UMD +0x2D4) */
    qct_video_common_caps_t av1_decCaps;       /* +0x144 (UMD +0x2E4) */
    uint8_t  av1_decExtCaps[32];               /* +0x154 (UMD +0x2F4) */
    uint32_t trailingZero;                     /* +0x174 (UMD +0x314) */
} qct_video_info2_t;

QCT_STATIC_ASSERT(sizeof(qct_video_info2_t) == 376u, "qct_video_info2_t must be 376 bytes");
QCT_STATIC_ASSERT(offsetof(qct_video_info2_t, h264_decCaps) == 0x38u, "vid.h264_decCaps");
QCT_STATIC_ASSERT(offsetof(qct_video_info2_t, h264_encCaps) == 0x48u, "vid.h264_encCaps");
QCT_STATIC_ASSERT(offsetof(qct_video_info2_t, hevc_decCaps) == 0x8Cu, "vid.hevc_decCaps");
QCT_STATIC_ASSERT(offsetof(qct_video_info2_t, hevc_encCaps) == 0xB4u, "vid.hevc_encCaps");
QCT_STATIC_ASSERT(offsetof(qct_video_info2_t, vp8_decCaps) == 0xE4u, "vid.vp8_decCaps");
QCT_STATIC_ASSERT(offsetof(qct_video_info2_t, vp9_decCaps) == 0xF4u, "vid.vp9_decCaps");
QCT_STATIC_ASSERT(offsetof(qct_video_info2_t, av1_encCaps) == 0x134u, "vid.av1_encCaps");
QCT_STATIC_ASSERT(offsetof(qct_video_info2_t, av1_decCaps) == 0x144u, "vid.av1_decCaps");
QCT_STATIC_ASSERT(offsetof(qct_video_info2_t, trailingZero) == 0x174u, "vid.trailingZero");

/* Normalized VedEscape codes (node nibble normalized to 0x13000000) */
#define QCT_ESCAPE_VED_BASE                 0x13000000u
#define QCT_ESCAPE_VED_SUBCODE_MASK         0x00FFFFFFu

#define QCT_ESCAPE_VED_SET_DBG_INFO         0x13001001u
#define QCT_ESCAPE_VED_SET_TIMESTAMP_STORE  0x13001002u
#define QCT_ESCAPE_VED_ENC_GET_EXT_CAPS     0x13001003u
#define QCT_ESCAPE_VED_SESSION_CREATE       0x13002001u
#define QCT_ESCAPE_VED_SESSION_DESTROY      0x13002002u
#define QCT_ESCAPE_VED_SESSION_SET_PROPERTY 0x13002003u
#define QCT_ESCAPE_VED_SESSION_GET_PROPERTY 0x13002004u
#define QCT_ESCAPE_VED_SESSION_SET_DBG_INFO 0x13002005u
#define QCT_ESCAPE_VED_GET_NEXT_EVT         0x13002006u
#define QCT_ESCAPE_VED_SESSION_POWER_IND    0x13002007u

#define QCT_VED_API_MAJOR                   9u
#define QCT_VED_API_MINOR                   0x0Du

/* VedEscape buffer sizes */
#define QCT_VED_ESC_SET_DBG_INFO_SIZE       0x100u
#define QCT_VED_ESC_SET_TS_STORE_SIZE       0x100u
#define QCT_VED_ESC_ENC_GET_EXT_CAPS_SIZE   0x228u
#define QCT_VED_ESC_SESSION_CREATE_SIZE     0xC0u
#define QCT_VED_ESC_SESSION_DESTROY_SIZE    0xC0u
#define QCT_VED_ESC_PROP_BUF_REQMT_SIZE     0x108u
#define QCT_VED_ESC_DEC_SESSION_DESC_SIZE   0x108u
#define QCT_VED_ESC_DEC_DPB_INFO_SIZE       0x520u
#define QCT_VED_ESC_DEC_YUV_CONFIG_SIZE     0xF0u
#define QCT_VED_ESC_ENC_SESSION_DESC_SIZE   0x158u
#define QCT_VED_ESC_ENC_FULL_CONFIG_SIZE    0x890u
#define QCT_VED_ESC_SESSION_SET_DBG_SIZE    0x280u
#define QCT_VED_ESC_GET_NEXT_EVT_SIZE       0x308u
#define QCT_VED_ESC_POWER_IND_SIZE          0xC0u

/* VedEscape property IDs (+0x80) */
#define DX_VED_PROP_BUFFER_REQMT            0x1001u
#define DX_VED_PROP_DEC_SESSION_DESC        0x2001u
#define DX_VED_PROP_DEC_DPB_INFO            0x2002u
#define DX_VED_PROP_DEC_YUV_CONFIG          0x2003u
#define DX_VED_PROP_ENC_SESSION_DESC        0x4001u
#define DX_VED_PROP_ENC_FULL_CONFIG         0x4002u

/* VedEscape codec IDs */
enum dx_ved_codec {
    DX_VED_CODEC_H264       = 0u,
    DX_VED_CODEC_MPEG4      = 3u,
    DX_VED_CODEC_HEVC_8BIT  = 6u,
    DX_VED_CODEC_HEVC_10BIT = 7u,
    DX_VED_CODEC_VP8        = 8u,
    DX_VED_CODEC_VP9_8BIT   = 9u,
    DX_VED_CODEC_VP9_10BIT  = 10u,
    DX_VED_CODEC_AV1        = 12u
};

/* VedEscape pixel formats */
#define DX_VED_FMT_NV12                     1u
#define DX_VED_FMT_NV21                     2u
#define DX_VED_FMT_P010                     3u
#define DX_VED_FMT_BITSTREAM                0x3Eu

/* DX_VED_EVT_TYPE (+0x80 in VedEscGetNextEvt) */
#define DX_VED_EVT_NONE                     0u
#define DX_VED_EVT_SEQ_HDR_DONE             1u
#define DX_VED_EVT_ENCODE_DONE              2u
#define DX_VED_EVT_FLUSH_DONE               4u
#define DX_VED_EVT_EOS_COMPLETE             6u
#define DX_VED_EVT_FENCE_SIGNALED           9u
#define DX_VED_EVT_FATAL_ERROR              0x80000000u

typedef struct dx_ved_escape_preamble {
    uint64_t sessionHandle;       /* +0x40 */
    uint32_t reserved48;          /* +0x48 */
    uint32_t majorVersion;        /* +0x4C: 9 */
    uint32_t minorVersion;        /* +0x50: 0x0D */
    uint32_t reserved54;          /* +0x54 */
    uint32_t recommendedEngineId; /* +0x58 */
    uint32_t flags;               /* +0x5C */
    uint8_t  reserved60[32];      /* +0x60..+0x7F */
} dx_ved_escape_preamble_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_escape_preamble_t) == 64u, "dx_ved_escape_preamble_t must be 64 bytes");

typedef struct dx_ved_buffer_reqmt {
    uint32_t pixelFormat;  /* +0x00 */
    uint32_t alignment[2]; /* +0x04..+0x0B */
    uint32_t size[2];      /* +0x0C..+0x13 */
    uint32_t height[2];    /* +0x14..+0x1B */
    uint32_t stride[2];    /* +0x1C..+0x23 */
    uint32_t bufferCount;  /* +0x24 */
    uint32_t flags;        /* +0x28 */
    uint8_t  ext[0x54];    /* +0x2C..+0x7F */
} dx_ved_buffer_reqmt_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_buffer_reqmt_t) == 0x80u, "dx_ved_buffer_reqmt_t must be 128 bytes");

typedef struct dx_ved_esc_set_dbg_info {
    qct_escape_header_t      header;   /* +0x00 */
    dx_ved_escape_preamble_t preamble; /* +0x40 */
    uint32_t                 dbgLevel; /* +0x80 */
    uint32_t                 dbgFlags; /* +0x84 */
    uint8_t                  reserved[0x78];
} dx_ved_esc_set_dbg_info_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_esc_set_dbg_info_t) == QCT_VED_ESC_SET_DBG_INFO_SIZE,
                  "dx_ved_esc_set_dbg_info_t must be 0x100 bytes");

typedef struct dx_ved_esc_set_timestamp_store {
    qct_escape_header_t      header;        /* +0x00 */
    dx_ved_escape_preamble_t preamble;      /* +0x40 */
    uint64_t                 reserved80;    /* +0x80 */
    uint64_t                 timestampVa;   /* +0x88 */
    uint32_t                 timestampSize; /* +0x90 */
    uint32_t                 reserved94;    /* +0x94 */
    uint8_t                  reserved98[0x68];
} dx_ved_esc_set_timestamp_store_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_esc_set_timestamp_store_t) == QCT_VED_ESC_SET_TS_STORE_SIZE,
                  "dx_ved_esc_set_timestamp_store_t must be 0x100 bytes");
QCT_STATIC_ASSERT(offsetof(dx_ved_esc_set_timestamp_store_t, timestampVa) == 0x88u, "vedts.timestampVa");
QCT_STATIC_ASSERT(offsetof(dx_ved_esc_set_timestamp_store_t, timestampSize) == 0x90u, "vedts.timestampSize");

typedef struct dx_ved_esc_enc_get_ext_caps {
    qct_escape_header_t      header;            /* +0x00 */
    dx_ved_escape_preamble_t preamble;          /* +0x40 */
    uint32_t                 width;             /* +0x80 */
    uint32_t                 height;            /* +0x84 */
    uint32_t                 codec;             /* +0x88 */
    uint32_t                 flags;             /* +0x8C */
    uint32_t                 tierOrRate;        /* +0x90 */
    uint32_t                 fps;               /* +0x94 */
    uint32_t                 customBlkSize;     /* +0x98 */
    uint8_t                  reserved9c[0x68];  /* +0x9C..+0x103 */
    uint32_t                 maxMbCount;        /* +0x104 */
    uint32_t                 minQp;             /* +0x108 */
    uint32_t                 maxQp;             /* +0x10C */
    uint32_t                 maxBitrateOrTiles; /* +0x110 */
    uint32_t                 bframeSupport;     /* +0x114 */
    uint32_t                 sliceFlags;        /* +0x118 */
    uint32_t                 extCaps0;          /* +0x11C */
    uint32_t                 extCaps1;          /* +0x120 */
    uint32_t                 outStatus;         /* +0x124 */
    uint8_t                  reserved128[0x100];/* +0x128..+0x227 */
} dx_ved_esc_enc_get_ext_caps_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_esc_enc_get_ext_caps_t) == QCT_VED_ESC_ENC_GET_EXT_CAPS_SIZE,
                  "dx_ved_esc_enc_get_ext_caps_t must be 0x228 bytes");
QCT_STATIC_ASSERT(offsetof(dx_ved_esc_enc_get_ext_caps_t, maxMbCount) == 0x104u, "encext.maxMbCount");
QCT_STATIC_ASSERT(offsetof(dx_ved_esc_enc_get_ext_caps_t, outStatus) == 0x124u, "encext.outStatus");

typedef struct dx_ved_esc_session_create {
    qct_escape_header_t      header;        /* +0x00 */
    dx_ved_escape_preamble_t preamble;      /* +0x40 */
    uint32_t                 domainOrFlags; /* +0x80 */
    uint32_t                 codecHint;     /* +0x84 */
    uint8_t                  reserved88[0x38];
} dx_ved_esc_session_create_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_esc_session_create_t) == QCT_VED_ESC_SESSION_CREATE_SIZE,
                  "dx_ved_esc_session_create_t must be 0xC0 bytes");

typedef struct dx_ved_esc_session_destroy {
    qct_escape_header_t      header;   /* +0x00 */
    dx_ved_escape_preamble_t preamble; /* +0x40 */
    uint8_t                  reserved80[0x40];
} dx_ved_esc_session_destroy_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_esc_session_destroy_t) == QCT_VED_ESC_SESSION_DESTROY_SIZE,
                  "dx_ved_esc_session_destroy_t must be 0xC0 bytes");

typedef struct dx_ved_esc_session_power_ind {
    qct_escape_header_t      header;     /* +0x00 */
    dx_ved_escape_preamble_t preamble;   /* +0x40 */
    uint32_t                 fpsNum;     /* +0x80 */
    uint32_t                 fpsDen;     /* +0x84 */
    uint32_t                 powerFlags; /* +0x88 */
    uint8_t                  reserved8c[0x34];
} dx_ved_esc_session_power_ind_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_esc_session_power_ind_t) == QCT_VED_ESC_POWER_IND_SIZE,
                  "dx_ved_esc_session_power_ind_t must be 0xC0 bytes");

typedef struct dx_ved_esc_session_set_dbg_info {
    qct_escape_header_t      header;       /* +0x00 */
    dx_ved_escape_preamble_t preamble;     /* +0x40 */
    char                     debugTag[128];/* +0x80 */
    uint32_t                 debugFlag;    /* +0x100 */
    uint8_t                  reserved104[0x17C];
} dx_ved_esc_session_set_dbg_info_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_esc_session_set_dbg_info_t) == QCT_VED_ESC_SESSION_SET_DBG_SIZE,
                  "dx_ved_esc_session_set_dbg_info_t must be 0x280 bytes");

typedef struct dx_ved_esc_prop_hdr {
    qct_escape_header_t      header;    /* +0x00 */
    dx_ved_escape_preamble_t preamble;  /* +0x40 */
    uint32_t                 propId;    /* +0x80 */
    uint32_t                 propFlags; /* +0x84 */
} dx_ved_esc_prop_hdr_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_esc_prop_hdr_t) == 0x88u, "dx_ved_esc_prop_hdr_t must be 0x88 bytes");

typedef struct dx_ved_esc_prop_buf_reqmt {
    qct_escape_header_t      header;    /* +0x00 */
    dx_ved_escape_preamble_t preamble;  /* +0x40 */
    uint32_t                 propId;    /* +0x80: 0x1001 */
    uint32_t                 propFlags; /* +0x84 */
    dx_ved_buffer_reqmt_t    reqmt;     /* +0x88..+0x107 */
} dx_ved_esc_prop_buf_reqmt_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_esc_prop_buf_reqmt_t) == QCT_VED_ESC_PROP_BUF_REQMT_SIZE,
                  "dx_ved_esc_prop_buf_reqmt_t must be 0x108 bytes");

typedef struct dx_ved_esc_dec_session_desc {
    qct_escape_header_t      header;           /* +0x00 */
    dx_ved_escape_preamble_t preamble;         /* +0x40 */
    uint32_t                 propId;           /* +0x80: 0x2001 */
    uint32_t                 propFlags;        /* +0x84 */
    uint32_t                 codecType;        /* +0x88 */
    uint32_t                 width;            /* +0x8C */
    uint32_t                 height;           /* +0x90 */
    uint32_t                 pixelFormat;      /* +0x94 */
    uint32_t                 profileOrBitrate; /* +0x98 */
    uint32_t                 sessionFlags;     /* +0x9C */
    uint8_t                  ext[0x68];        /* +0xA0..+0x107 */
} dx_ved_esc_dec_session_desc_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_esc_dec_session_desc_t) == QCT_VED_ESC_DEC_SESSION_DESC_SIZE,
                  "dx_ved_esc_dec_session_desc_t must be 0x108 bytes");

typedef struct dx_ved_esc_dec_dpb_info {
    qct_escape_header_t      header;           /* +0x00 */
    dx_ved_escape_preamble_t preamble;         /* +0x40 */
    uint32_t                 propId;           /* +0x80: 0x2002 */
    uint32_t                 propFlags;        /* +0x84 */
    uint32_t                 numDpbs;          /* +0x88 */
    uint32_t                 dynamicBufModeOn; /* +0x8C */
    uint8_t                  dpbData[0x490];   /* +0x90..+0x51F */
} dx_ved_esc_dec_dpb_info_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_esc_dec_dpb_info_t) == QCT_VED_ESC_DEC_DPB_INFO_SIZE,
                  "dx_ved_esc_dec_dpb_info_t must be 0x520 bytes");

typedef struct dx_ved_esc_dec_yuv_config {
    qct_escape_header_t      header;             /* +0x00 */
    dx_ved_escape_preamble_t preamble;           /* +0x40 */
    uint32_t                 propId;             /* +0x80: 0x2003 */
    uint32_t                 propFlags;          /* +0x84 */
    uint32_t                 pixelFormat;        /* +0x88 */
    uint32_t                 compressedOrUbwc;   /* +0x8C */
    uint32_t                 width;              /* +0x90 */
    uint32_t                 height;             /* +0x94 */
    uint8_t                  reserved98[0x58];   /* +0x98..+0xEF */
} dx_ved_esc_dec_yuv_config_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_esc_dec_yuv_config_t) == QCT_VED_ESC_DEC_YUV_CONFIG_SIZE,
                  "dx_ved_esc_dec_yuv_config_t must be 0xF0 bytes");

typedef struct dx_ved_esc_enc_session_desc {
    qct_escape_header_t      header;           /* +0x00 */
    dx_ved_escape_preamble_t preamble;         /* +0x40 */
    uint32_t                 propId;           /* +0x80: 0x4001 */
    uint32_t                 propFlags;        /* +0x84 */
    uint32_t                 codecType;        /* +0x88 */
    uint32_t                 width;            /* +0x8C */
    uint32_t                 height;           /* +0x90 */
    uint32_t                 pixelFormat;      /* +0x94 */
    uint8_t                  encParams[0xC0];  /* +0x98..+0x157 */
} dx_ved_esc_enc_session_desc_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_esc_enc_session_desc_t) == QCT_VED_ESC_ENC_SESSION_DESC_SIZE,
                  "dx_ved_esc_enc_session_desc_t must be 0x158 bytes");

typedef struct dx_ved_port_reqmt_slot {
    uint32_t              slotPropId;   /* +0x00 */
    uint32_t              slotFlags;    /* +0x04 */
    dx_ved_buffer_reqmt_t reqmt;        /* +0x08..+0x87 */
    uint8_t               slotExt[0x80];/* +0x88..+0x107 */
} dx_ved_port_reqmt_slot_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_port_reqmt_slot_t) == 0x108u,
                  "dx_ved_port_reqmt_slot_t must be 0x108 bytes");

typedef struct dx_ved_esc_enc_full_config {
    qct_escape_header_t      header;          /* +0x00 */
    dx_ved_escape_preamble_t preamble;        /* +0x40 */
    uint32_t                 propId;          /* +0x80: 0x4002 */
    uint32_t                 propFlags;       /* +0x84 */
    uint8_t                  encConfig[0x3E8];/* +0x88..+0x46F */
    dx_ved_port_reqmt_slot_t portReqmts[4];   /* +0x470..+0x88F */
} dx_ved_esc_enc_full_config_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_esc_enc_full_config_t) == QCT_VED_ESC_ENC_FULL_CONFIG_SIZE,
                  "dx_ved_esc_enc_full_config_t must be 0x890 bytes");

typedef struct dx_ved_evt_encode_done {
    uint32_t flags;            /* +0x00 (esc+0x88) */
    uint32_t reserved04;       /* +0x04 (esc+0x8C) */
    uint64_t outputBfr;        /* +0x08 (esc+0x90) */
    uint8_t  reserved10[0x18]; /* +0x10..+0x27 */
    uint32_t filledOffset;     /* +0x28 (esc+0xB0) */
    uint32_t filledLen;        /* +0x2C (esc+0xB4) */
    uint32_t reserved30;       /* +0x30 (esc+0xB8) */
    uint32_t frameType;        /* +0x34 (esc+0xBC) */
    uint64_t pts;              /* +0x38 (esc+0xC0) */
    uint64_t dts;              /* +0x40 (esc+0xC8) */
    uint8_t  reserved48[0x40]; /* +0x48..+0x87 */
    uint64_t metaCookie;       /* +0x88 (esc+0x110) */
    uint8_t  reserved90[0x78]; /* +0x90..+0x107 */
    uint64_t inputBfr;         /* +0x108 (esc+0x190) */
    uint8_t  reserved110[0x38];/* +0x110..+0x147 */
    uint16_t ltrIdx;           /* +0x148 (esc+0x1D0) */
    uint16_t refLtrMask;       /* +0x14A (esc+0x1D2) */
    uint32_t reserved14c;      /* +0x14C (esc+0x1D4) */
    uint64_t reconStatsCookie; /* +0x150 (esc+0x1D8) */
    uint8_t  reserved158[0x38];/* +0x158..+0x18F */
} dx_ved_evt_encode_done_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_evt_encode_done_t) == 0x190u, "dx_ved_evt_encode_done_t must be 0x190 bytes");
QCT_STATIC_ASSERT(offsetof(dx_ved_evt_encode_done_t, outputBfr) == 0x08u, "evenc.outputBfr");
QCT_STATIC_ASSERT(offsetof(dx_ved_evt_encode_done_t, filledLen) == 0x2Cu, "evenc.filledLen");
QCT_STATIC_ASSERT(offsetof(dx_ved_evt_encode_done_t, inputBfr) == 0x108u, "evenc.inputBfr");

typedef struct dx_ved_esc_get_next_evt {
    qct_escape_header_t      header;           /* +0x00 */
    dx_ved_escape_preamble_t preamble;         /* +0x40 */
    uint32_t                 evtType;          /* +0x80 */
    uint32_t                 evtFlags;         /* +0x84 */
    uint8_t                  evtPayload[0x280];/* +0x88..+0x307 */
} dx_ved_esc_get_next_evt_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_esc_get_next_evt_t) == QCT_VED_ESC_GET_NEXT_EVT_SIZE,
                  "dx_ved_esc_get_next_evt_t must be 0x308 bytes");

/* Video Engine Command Submission Structures */
#define VED_CMD_START_SESSION               0x1001u
#define VED_CMD_STOP_SESSION                0x1002u
#define VED_CMD_PROCESS_FRAME               0x1003u
#define VED_CMD_EOS_COMPLETE                0x1004u
#define VED_CMD_FLUSH                       0x1005u
#define VED_CMD_BATCH                       0x1008u
#define VED_CMD_SET_INTERNAL_BUFFERS        0x1009u
#define VED_CMD_QUERY_DECODE_STATS          0x100Au
#define VED_CMD_QUERY_TIMESTAMP             0x100Cu
#define VED_CMD_SET_PREDICATION             0x100Du
#define VED_CMD_COPY_DATA                   0x100Eu
#define VED_CMD_FRAME_META                  0x100Fu
#define VED_CMD_SET_META_DATA               0x1010u

typedef struct dx_ved_buf_desc {
    uint64_t gpuVa;    /* +0x00 */
    uint32_t offset;   /* +0x08 */
    uint32_t size;     /* +0x0C */
    uint32_t allocIdx; /* +0x10 */
    uint32_t reserved; /* +0x14 */
} dx_ved_buf_desc_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_buf_desc_t) == 24u, "dx_ved_buf_desc_t must be 24 bytes");

typedef struct ved_cmd_hdr {
    uint32_t major;         /* +0x00: 9 */
    uint32_t minor;         /* +0x04: 0x0D */
    uint32_t cmdId;         /* +0x08: 0x1001..0x1010 */
    uint32_t cmdSize;       /* +0x0C */
    uint64_t sessionHandle; /* +0x10 */
    uint64_t reserved18;    /* +0x18 */
} ved_cmd_hdr_t;

QCT_STATIC_ASSERT(sizeof(ved_cmd_hdr_t) == 32u, "ved_cmd_hdr_t must be 32 bytes");

typedef struct dx_ved_surface_list_hdr {
    uint32_t flags;           /* +0x00 */
    uint32_t cmdTypeOrCodec;  /* +0x04 */
    uint64_t sessionHandle;   /* +0x08 */
    uint32_t width;           /* +0x10 */
    uint32_t height;          /* +0x14 */
    uint32_t bitstreamBytes;  /* +0x18 */
    uint32_t bitstreamOffset; /* +0x1C */
    uint32_t surfaceCount;    /* +0x20 */
    uint32_t reserved24[9];   /* +0x24..+0x47 */
} dx_ved_surface_list_hdr_t;

QCT_STATIC_ASSERT(sizeof(dx_ved_surface_list_hdr_t) == 0x48u,
                  "dx_ved_surface_list_hdr_t must be 0x48 bytes");

#define IRIS_DMA_WINDOW_BASE                0x80000000ULL
#define IRIS_DMA_WINDOW_END                 0xE0000000ULL /* [0x80000000, 0xDFFFFFFF] */

/* Verified VedCmd (qcdxkm8480.sys / qcdxkm8750 / qcdx11arm64xum.dll) command layouts */
#define DX_VED_MAX_WIDTH                    8192u
#define DX_VED_MAX_HEIGHT                   8192u
#define DX_VED_BATCH_FIRST_CMD_OFF          0x44u  /* qcdx12 0x18013d478, qcdxkm8480 0x1400bc63c */
#define DX_VED_DEC_MBS_W_MINUS1_OFF         0x40u
#define DX_VED_DEC_MBS_H_MINUS1_OFF         0x42u
#define DX_VED_DEC_CURR_PIC_IDX_OFF         0x44u
#define DX_VED_DEC_BS_DESC_OFF              0x2D8u /* H.264 dx_ved_buf_desc_t */
#define DX_VED_DEC_BS_FILLED_OFF            0x2F8u /* H.264 uint32_t */
#define DX_VED_DEC_PIC_PARAMS_VALID_OFF     0x358u /* H.264 uint32_t bit 0 */
#define DX_VED_DEC_PIC_PARAMS_OFF           0x360u /* H.264 DPB[64] */
#define DX_VED_DEC_OPB_DESC_OFF             0x1360u/* H.264 OPB dx_ved_buf_desc_t */
#define DX_VED_PROCESS_FRAME_DEC_MIN_SIZE   0x1368u/* covers VP9 (0x1368), H264 (0x14E0), AV1 (>=0x15E8), HEVC (0x1728) */
#define DX_VED_PROCESS_FRAME_DEC_H264_SIZE  0x14E0u
#define DX_VED_PROCESS_FRAME_DEC_HEVC_SIZE  0x1728u
#define DX_VED_PROCESS_FRAME_DEC_VP9_SIZE   0x1368u
#define DX_VED_PROCESS_FRAME_DEC_AV1_MIN    0x15E8u
#define DX_VED_PROCESS_FRAME_DEC_SIZE       0x14E0u/* legacy alias for H.264 0x1003 decode command */
#define DX_VED_PROCESS_FRAME_ENC_MIN_SIZE   0x98u
#define DX_VED_QUERY_TIMESTAMP_SIZE         0x68u  /* qcdxkm8480 0x1400d2f38 */
#define DX_VED_FRAME_META_SIZE              0x70u  /* qcdxkm8480 0x1400d6d10 */

#ifdef __cplusplus
}
#endif

#endif /* QCDX_ABI_H */

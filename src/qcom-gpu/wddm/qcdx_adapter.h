#pragma once
#define DXGKDDI_INTERFACE_VERSION 0x11007
#include "../gpu.h"
#include <dispmprt.h>
#include <ntstrsafe.h>
#include "qcdx_abi.h"
#include "memory-layout.h"
#include "fence-order.h"
#include "color-config.h"
#include "qcdx_edid.h"

#define QCDX_TAG 'XDCQ'
#define QCDX_BASE_NODE_COUNT 2u
#define QCDX_MAX_NODES 8u
#define QCDX_QUEUE_DEPTH 128u
#define QCDX_MAX_IBS 64u
#define QCDX_DMA_BYTES 0x4000u

/*
 * 256 MiB Segment 1 (>= Windows dxgmms2 DirectFlipMemoryRequirement = 200 MiB)
 * so dxgmms2!VIDMM_GLOBAL::Init sets DirectFlipSupported = 1 and unlocks full
 * multi-plane MPO + 4K P010/NV12 + HDR10/FP16 scanout allocations.
 */
#define QCDX_SEGMENT_BYTES   (256u * 1024u * 1024u)
#define QCDX_SEGMENT_ADDRESS 0x70000000ULL
#define QCDX_COMMAND_ADDRESS (QCDX_SEGMENT_ADDRESS + QCDX_SEGMENT_BYTES)
#define QCDX_SHARED_ADDRESS  A830_SHARED_ADDRESS
#define QCDX_USER_VA_BASE    0x100000000ULL
#define QCDX_USER_VA_END     0x8000000000ULL    /* 39-bit SMMUv2 VA */
#define QCDX_USER_VA_END_48  0x1000000000000ULL /* 48-bit 4-level SMMUv2 VA (256 TiB) */
#define QCDX_GMEM_VA_BASE    0x04000000ULL   /* Matches gpu.c REG_A8XX_UCHE_CCHE_GC_GMEM_RANGE_MIN */
#define QCDX_UCHE_TRAP_BASE  0x1FFFFFFFFF000ULL /* Matches gpu.c REG_A8XX_UCHE_TRAP_BASE */

#define QCDX_MINIPORT_RESERVED_ADDR_BASE 0x40000000ULL
#define QCDX_MINIPORT_RESERVED_ADDR_SIZE 0xC0000000ULL

typedef struct QCDX_ADAPTER QCDX_ADAPTER;
typedef struct QCDX_CONTEXT QCDX_CONTEXT;
typedef struct QCDX_HWQUEUE QCDX_HWQUEUE;
typedef struct QCDX_ALLOCATION QCDX_ALLOCATION;
typedef struct QCDX_SHARED_BLOCK QCDX_SHARED_BLOCK;

#define QCDX_KERNEL_DMA_MAGIC 0x51434B4Du /* "QCKM" */

static __inline LONG QcdxFloatBitsToQ15(ULONG bits) {
    ULONG sign = bits >> 31;
    LONG exp = (LONG)((bits >> 23) & 0xFFu) - 127;
    ULONG mant = bits & 0x7FFFFFu;
    if (exp == 128) return sign ? -131072 : 131071;
    if (exp == -127) return 0;
    mant |= 0x800000u;
    LONG shift = exp - 8;
    LONGLONG mag;
    if (shift >= 0) {
        if (shift > 10) mag = 131072LL;
        else mag = ((LONGLONG)mant) << shift;
    } else {
        LONG rshift = -shift;
        if (rshift >= 32) mag = 0;
        else mag = ((LONGLONG)mant + (1LL << (rshift - 1))) >> rshift;
    }
    LONGLONG v = sign ? -mag : mag;
    if (v > 131071LL) v = 131071LL;
    if (v < -131072LL) v = -131072LL;
    return (LONG)v;
}

static __inline ULONG QcdxFloatBitsToQ24(ULONG bits) {
    if (bits & 0x80000000u) return 0u;
    LONG exp = (LONG)((bits >> 23) & 0xFFu) - 127;
    ULONG mant = bits & 0x7FFFFFu;
    if (exp == 128) return 16777216u;
    if (exp == -127) return 0u;
    mant |= 0x800000u; /* 1.mant in Q23 */
    LONG shift = exp + 1; /* Q23 -> Q24 */
    if (shift >= 0) {
        if (shift >= 8) return 16777216u;
        ULONGLONG v = ((ULONGLONG)mant) << shift;
        return (v >= 16777216ULL) ? 16777216u : (ULONG)v;
    }
    LONG rshift = -shift;
    if (rshift >= 32) return 0u;
    ULONG v = (ULONG)(((ULONGLONG)mant + (1ULL << (rshift - 1))) >> rshift);
    return (v >= 16777216u) ? 16777216u : v;
}

typedef struct {
    BOOLEAN Active;
    ULONG Type;
    ULONG Generation;
    BOOLEAN HasDegammaLut1D;
    ULONG DegammaQ24[3][257]; /* 257-entry Q24 [0..16777216] Degamma 1D LUT per channel (R=0, G=1, B=2) */
    BOOLEAN HasMatrix;
    BOOLEAN HasOffset;
    LONG MatrixQ15[3][4];     /* [row][0..2] = 3x3 Q15, [row][3] = offset Q15 (pre-scaled by ScalarMultiplier) */
    BOOLEAN HasLut1D;
    USHORT Lut1D[3][4096];    /* Full 4096-entry 12-bit [0..4095] Regamma / 1D LUT per channel */
} QCDX_OS_GAMMA;

typedef struct {
    PEPROCESS Owner;
    ULONGLONG Root;
    ULONGLONG UserLowL1Phys; /* 48-bit mode: physical addr of WDDM-owned L1 table attached at L0[0], or 0 */
    volatile ULONGLONG KernelMappedRoot;
    volatile LONG KernelMappedGen;
    KMUTEX Lock;
    BOOLEAN Reserved;
    BOOLEAN System;
} QCDX_PROCESS;

typedef struct {
    KMUTEX Lock;
    ULONGLONG Bytes;
    SIZE_T PageCount;
    SIZE_T BlockCount;
    QCDX_SHARED_BLOCK **Blocks;
} QCDX_SHARED_MEMORY;

typedef struct {
    GPU_BO Segment;
    GPU_BO Commands;
    GPU_BO ZeroPage;
    GPU_BO ZeroL0Table;
    GPU_BO ZeroL1Table;
    GPU_BO ZeroL2Table;
    ULONGLONG ZeroPagePhys;
    ULONGLONG ZeroL0Phys;
    ULONGLONG ZeroL1Phys;
    ULONGLONG ZeroL2Phys;
    QCDX_SHARED_MEMORY Shared;
} QCDX_MEMORY;

#define QCDX_VIDEO_VA_BASE    0x0000FE0000100000ULL /* 256 GiB high synthetic VA window at 254 TiB (safe for 39-bit & 48-bit GPU VA) */
#define QCDX_VIDEO_VA_END     0x0000FE4000000000ULL
#define QCDX_MAX_MDL_BYTES    (15u * 1024u * 1024u) /* Keep IoAllocateMdl Mdl->Size <= 30768 < 32767 */

#define QCDX_PAGING_SEG1      1u
#define QCDX_PAGING_SEG2      2u
#define QCDX_PAGING_VIRTUAL   3u
#define QCDX_PAGING_MDL       4u

struct QCDX_ALLOCATION {
    qct_allocation_info_t Info;
    ULONGLONG AlignedSize;
    ULONGLONG TotalAlignedSize;
    ULONGLONG UniqueHandle;
    ULONGLONG VideoVa;
    ULONGLONG MappedGpuVa;
    ULONGLONG MappedRoot;
    SIZE_T VideoPageCount;
    PPFN_NUMBER VideoPfns;
    LIST_ENTRY VideoAllocEntry;
    BOOLEAN VideoTracked;
    ULONG SegmentId;
    ULONG OutCpuMemFlags;
    D3DGPU_PHYSICAL_ADDRESS Resident;
    DXGK_ALLOCATIONUSAGEHINT UsageHint;
};

static __inline D3DDDIFORMAT QcdxTranslatePixelFormat(uint32_t fmt) {
    /*
     * Match official qcdxkm8480.sys sub_14001C3B0 (DXGI_FORMAT / QCT -> D3DDDIFORMAT),
     * plus passthrough for standard D3DDDIFMT values from QcdxStandardAllocation.
     */
    switch (fmt) {
        case 87u: /* DXGI_FORMAT_B8G8R8A8_UNORM */
        case 91u: /* DXGI_FORMAT_B8G8R8A8_UNORM_SRGB */
        case D3DDDIFMT_A8R8G8B8:
            return D3DDDIFMT_A8R8G8B8;
        case 88u: /* DXGI_FORMAT_B8G8R8X8_UNORM */
        case D3DDDIFMT_X8R8G8B8:
            return D3DDDIFMT_X8R8G8B8;
        case 28u: /* DXGI_FORMAT_R8G8B8A8_UNORM */
        case 29u: /* DXGI_FORMAT_R8G8B8A8_UNORM_SRGB */
            return D3DDDIFMT_A8B8G8R8;
        case 24u: /* DXGI_FORMAT_R10G10B10A2_UNORM */
            return D3DDDIFMT_A2B10G10R10;
        case 10u: /* DXGI_FORMAT_R16G16B16A16_FLOAT */
            return D3DDDIFMT_A16B16G16R16F;
        case 85u: /* DXGI_FORMAT_B5G6R5_UNORM */
            return D3DDDIFMT_R5G6B5;
        case 86u: /* DXGI_FORMAT_B5G5R5A1_UNORM */
            return D3DDDIFMT_A1R5G5B5;
        case 45u: /* DXGI_FORMAT_D24_UNORM_S8_UINT */
            return D3DDDIFMT_D24S8;
        case 55u: /* DXGI_FORMAT_D16_UNORM */
            return D3DDDIFMT_D16;
        case 41u: /* DXGI_FORMAT_R32_FLOAT */
            return D3DDDIFMT_R32F;
        case 54u: /* DXGI_FORMAT_R16_FLOAT */
            return D3DDDIFMT_R16F;
        case 65u: /* DXGI_FORMAT_A8_UNORM */
            return D3DDDIFMT_A8;
        default:
            return D3DDDIFMT_UNKNOWN;
    }
}

struct QCDX_CONTEXT {
    QCDX_ADAPTER *Adapter;
    PEPROCESS Process;
    QCDX_PROCESS *AddressSpace;
    HANDLE DxgkHandle;          /* IN pCreateContext->hContext (runtime handle for HAGS callbacks) */
    EX_RUNDOWN_REF Jobs;
    LIST_ENTRY Entry;
    ULONG Node;
    ULONG UmdApiType;
    ULONG EnginePrivate;
    ULONG Priority;
    ULONG PriorityBand;
    INT InProcessPriority;
    BOOLEAN Virtual;
    BOOLEAN System;
    BOOLEAN HwQueueSupported;
    BOOLEAN Suspended;
    BOOLEAN Closing;
    volatile LONG ActiveJobs;
    volatile LONG SuspendPending;
    ULONGLONG PendingSuspendFence;
    volatile LONG Faulted;
};

struct QCDX_HWQUEUE {
    QCDX_ADAPTER *Adapter;
    QCDX_CONTEXT *Context;
    HANDLE DxgkHandle;          /* IN pCreateHwQueue->hHwQueue (runtime handle) */
    D3DKMT_HANDLE ProgressFenceHandle;
    PVOID ProgressFenceCpuVa;
    D3DGPU_VIRTUAL_ADDRESS ProgressFenceGpuVa;
    EX_RUNDOWN_REF Jobs;
    volatile ULONGLONG LastSubmittedFence;
    volatile ULONGLONG LastCompletedFence;
    volatile ULONG LastRing;
    volatile ULONGLONG LastRingFence;
    volatile ULONG LastRingIrqTicket;
    volatile LONG LastRingGen;
    BOOLEAN LastRingHasTicket;
    BOOLEAN Closing;
};

typedef enum {
    QcdxDmaNop = 0,
    QcdxDmaFill = 2,
    QcdxDmaTransfer = 3,
    QcdxDmaPresent = 6,
    QcdxDmaVirtualIbs = 7,
    QcdxDmaSignalFence = 8,
    QcdxDmaFlushTlb = 9,
    QcdxDmaVideoSubmit = 10,
    QcdxDmaChunkedFill = 11,
    QcdxDmaChunkedTransfer = 12,
} QCDX_DMA_OP;

typedef struct QCDX_DMA {
    ULONG Operation;
    ULONG Bytes;
    ULONG KernelMagic;
    ULONG ReservedHdr;
    QCDX_CONTEXT *Context;
    PVOID Source;
    PVOID Destination;
    PMDL SourceMdl;
    PMDL DestinationMdl;
    PVOID VideoHeapPayload;
    union {
        struct {
            ULONGLONG RootPhysical;
            ULONGLONG TimestampGpuVa;
            ULONG IbCount;
            BOOLEAN FlushTlb;
            BOOLEAN HasTimestampVa;
            UCHAR ReservedVirt[2];
            GPU_IB Ibs[QCDX_MAX_IBS];
        };
        struct {
            ULONGLONG MonitoredFenceValue;
            ULONG Value;
            ULONG ReservedCpu;
        };
        struct {
            ULONGLONG SrcShared;
            ULONGLONG DstShared;
            SIZE_T SrcBytes;
            SIZE_T DstBytes;
            ULONG SrcPitch;
            ULONG DstPitch;
            ULONG SrcOffset;
            ULONG DstOffset;
            ULONG PresentCount;
            ULONG PresentWidth;
            ULONG PresentHeight;
            BOOLEAN SrcSharedMap;
            BOOLEAN DstSharedMap;
            UCHAR ReservedPresent[2];
            RECT PresentRects[32];
        };
        struct {
            ULONGLONG ChunkSrcAddr;
            ULONGLONG ChunkDstAddr;
            PMDL      ChunkSrcMdl;
            PMDL      ChunkDstMdl;
            SIZE_T    ChunkSrcMdlOff;
            SIZE_T    ChunkDstMdlOff;
            ULONG     ChunkFillValue;
            UCHAR     ChunkSrcKind;
            UCHAR     ChunkDstKind;
            UCHAR     ChunkReserved[2];
        };
        struct {
            ULONGLONG VideoRootPhysical;
            ULONGLONG VideoIbVa;
            ULONG VideoNode;
            ULONG VideoPayloadBytes;
            ULONG VideoIbWords;
            ULONG VideoReserved;
            UCHAR VideoInline[2048];
        };
    };
} QCDX_DMA;
C_ASSERT(sizeof(QCDX_DMA) <= QCDX_DMA_BYTES);
C_ASSERT(FIELD_OFFSET(QCDX_DMA, VideoHeapPayload) < FIELD_OFFSET(QCDX_DMA, Ibs));

typedef struct QCDX_JOB {
    LIST_ENTRY Entry;
    ULONGLONG HardwareFence;
    ULONG Fence;
    ULONG Node;
    ULONG RingId;
    ULONG IrqTicket;
    BOOLEAN HasIrqTicket;
    BOOLEAN Dynamic;
    BOOLEAN IsHwQueue;
    BOOLEAN OnVideoQueue;
    BOOLEAN SchedLogTracked;
    QCDX_HWQUEUE *HwQueue;
    volatile LONG64 *ProgressFenceCpuVa;
    ULONGLONG ProgressFenceId;
    QCDX_DMA Dma;
} QCDX_JOB;

typedef struct {
    BOOLEAN Enabled;
    BOOLEAN FullScreenRgb;
    BOOLEAN IsYuv;
    BOOLEAN IsTiled;
    BOOLEAN IsUbwc;
    BOOLEAN AlphaBlend;
    ULONG Format;
    ULONG ColorSpace;
    ULONG Rotation;
    ULONG TileUbwcFlags;
    ULONGLONG WddmAddress;
    ULONGLONG SegOffset;
    SIZE_T Bytes;
    ULONGLONG Physical;
    ULONGLONG Plane1Physical;
    ULONGLONG MetaPhysical;
    ULONGLONG Meta1Physical;
    ULONG Pitch;
    ULONG Plane1Pitch;
    ULONG MetaPitch;
    ULONG Meta1Pitch;
    ULONG SrcX;
    ULONG SrcY;
    ULONG SrcWidth;
    ULONG SrcHeight;
    ULONG SurfaceWidth;
    ULONG SurfaceHeight;
    ULONG DstX;
    ULONG DstY;
    ULONG DstWidth;
    ULONG DstHeight;
    BOOLEAN HasPresentId;
    ULONGLONG PresentId;
} QCDX_MPO_LAYER_STATE;

typedef struct {
    ULONGLONG Physical;
    ULONGLONG MetaPhysical;
    ULONG Pitch;
    ULONG MetaPitch;
    ULONG Format;
    ULONG Width;
    ULONG Height;
    ULONG SurfaceWidth;
    ULONG SurfaceHeight;
    BOOLEAN IsTiled;
    BOOLEAN IsUbwc;
} QCDX_DPU_DP_FLIP;

typedef struct {
    BOOLEAN Active;
    BOOLEAN PipeAttached;
    ULONG FrameCount;
    ULONG LineCount;
    ULONG IntfStatus;
    ULONG UnderrunCount;
    ULONGLONG FlipCount;
} QCDX_DPU_DP_STATUS;

struct QCDX_ADAPTER {
    GPU Hardware;
    PHYSICAL_ADDRESS GpuRegisters;
    ULONG GpuRegisterSize;
    DXGKRNL_INTERFACE Dxgk;
    QCDX_MEMORY Memory;
    ULONGLONG PagingRoot;
    QCDX_PROCESS *PagingProcess;
    ULONGLONG AlwaysOnKhz;
    ULONGLONG QpcFreqKhz;
    ULONG SystemMemSizeMb;
    ULONG ChipRevIdOverride;
    ULONG ChipIdOverride;
    BOOLEAN EnableUnifiedDisplay;
    ULONG EnableDpuDirectScanout;
    BOOLEAN EnableDpuUbwc;
    BOOLEAN EnableDirectSubmit;
    BOOLEAN EnableWddm32HwSched;
    BOOLEAN HwSchedActive;
    NTSTATUS DpuInitStatus;
    ULONG EnableDirectFlipMpo;
    ULONG EnableLtpoVrr;
    ULONG EnableHdr10;
    ULONG EnableHdrFp16;
    ULONG EnableHwCursor;
    ULONG EnableVirtualDisplay;
    ULONG NumVidPnSources;
    ULONG NumChildren;
    ULONG HdrPeakNits;
    ULONG HdrToneMapMode;
    ULONG EnableMultiNode;
    ULONG EnableNativeGpuFence;
    ULONG EnableGgpmCounters;
    ULONG EnableIrisVpu;
    PVOID IrisVpu;
    EX_RUNDOWN_REF IrisVpuRundown;
    KSPIN_LOCK VideoAllocLock;
    LIST_ENTRY VideoAllocList;
    ULONGLONG NextVideoVa;
    ULONG ActiveNodeCount;
    BOOLEAN NativeGpuFenceActive;
    BOOLEAN GgpmPowerRegionActive;
    BOOLEAN GgpmPowerRegionOverridden;
    ULONG GgpmPowerOverrideLevel;
    ULONG GgpmPowerState;
    ULONG GgpmPrevFixedKhz;
    ULONG GgpmPowerRegionTargetKhz;
    volatile LONG64 DirectFlipCount;
    volatile LONG64 MpoFlipCount;
    volatile LONG64 CursorFlipCount;
    volatile LONG OverlayCapsCalls;
    volatile LONG OverlaySupport3Calls;
    volatile LONG OverlaySupport3Ok;
    ULONG LastMpoRejectInfo;
    ULONG OrigVig0Fp16;
    ULONG OrigVig0Ucsc;
    ULONG VidPnRotation;
    ULONG LastRotCallInfo;
    ULONG RotCallCount;
    volatile LONG RotSyncPending;
    volatile LONG RotRescanPending;
    ULONGLONG LastRotWakeTime;
    HANDLE RotRegKey;
    PVOID Dpu;
    ULONG GopResourceLength;
    volatile LONG Seg1AllocCount;
    volatile LONG64 Seg1CurBytes;
    volatile LONG64 Seg1PeakBytes;
    volatile LONG64 GopFallbackCount;
    volatile LONG UmdRegistrySynced;
    volatile LONG UbwcGuardArmed;      /* boot attempt with native 830 UBWC pending stability proof */
    ULONGLONG UbwcGuardStart;          /* KeQueryInterruptTime() when worker first saw GPU online */
    volatile LONG64 NextAllocHandle;
    CHAR RegistryPathAnsi[260];

    /* Unified UEFI GOP linear-framebuffer display state */
    DXGK_DISPLAY_INFORMATION DisplayInfo;
    PUCHAR Framebuffer;
    SIZE_T FramebufferSize;
    BOOLEAN DisplayActive;
    BOOLEAN Visible;
    BOOLEAN PanelReady;
    BOOLEAN PanelOn;
    BOOLEAN PanelSleeping;
    BOOLEAN AdapterOn;
    BOOLEAN MonitorOn;
    BOOLEAN Target0VidPnOff;
    BOOLEAN AddedPanelGccAhb;
    BOOLEAN AddedPanelDispAhb;
    UCHAR Brightness;
    ULONG BrightnessMillinits;
    BOOLEAN Brightness3Active;
    ULONG BacklightOptimization;
    ULONG PanelDbv;
    BOOLEAN HbmActive;
    BOOLEAN DcDimmingActive;
    ULONG EffectivePeakNits;
    ULONG OutputWireColorSpace;
    ULONG SelectedWireFormat;
    BOOLEAN HdrActive;
    ULONG LastPlane0ColorSpace;
    ULONG SdrWhiteLevelNits;
    BOOLEAN HdrMetadataValid;
    ULONG HdrMaxMasteringNits;
    ULONG HdrMinMastering10k;
    ULONG HdrMaxCllNits;
    ULONG HdrMaxFallNits;

    /* Target 1 / Source 1: Native KMD external DisplayPort (physical USB-C DP + virtual fallback) */
    struct {
        BOOLEAN Connected;
        BOOLEAN Active;
        BOOLEAN Visible;
        BOOLEAN HdrActive;
        BOOLEAN PhysDpMode;
        BOOLEAN PhysDpActive;
        BOOLEAN PhysDpAutoProbed;
        BOOLEAN PhysEdidValid;
        ULONG PhysEdidLen;
        UCHAR PhysEdid[256];
        QCDX_DPU_DP_TIMING PhysTiming;
        QCDX_DPU_DP_TIMING PhysModes[QCDX_MAX_PHYS_DP_MODES];
        ULONG PhysModeCount;
        ULONGLONG LastDpPollTime;
        ULONG LastSeenCcOrient;
        ULONGLONG CableAttachTime;
        BOOLEAN CableProbePending;
        ULONG PhysLinkRateMbps;
        ULONG PhysActiveLanes;
        ULONG PhysCcOrient;
        ULONG PhysMlReady;
        ULONG PhysIntr2;
        ULONG Width;
        ULONG Height;
        ULONG Stride;
        ULONG RefreshRate;
        ULONG CustomWidth;
        ULONG CustomHeight;
        ULONG CustomHz;
        ULONG OutputWireColorSpace;
        ULONG SelectedWireFormat;
        ULONG SdrWhiteLevelNits;
        volatile LONG VsyncEnabled;
        volatile LONG VsyncTypeMask;
        volatile LONG VsyncInterruptType;
        volatile LONG Plane0Active;
        volatile LONG64 PresentId;
        volatile LONG64 FlipCount;
        volatile LONG64 VsyncCount;
        ULONGLONG ScanoutAddress;
        ULONG ScanoutSegment;
        ULONGLONG ScanoutOffset;
    } VirtDisplay;
    DXGK_COLORIMETRY AdjustedColorimetry;
    volatile LONG HdrSyncPending;
    ULONG LastHdrLutPeakNits;
    ULONG LastHdrLutColorGen;
    ULONG LastHdrLutOsGammaGen;
    BOOLEAN LastHdrLutActive;
    ULONG DpuDscBpc;
    QCDX_OS_GAMMA *OsGamma;
    DADA_COLOR_CONFIG *ColorConfig;
    ULONG ColorAppliedGeneration;
    ULONGLONG LastColorPollTime;
    BOOLEAN LastColorStatusValid;
    DADA_COLOR_STATUS LastColorStatus;
    volatile LONG PanelSyncPending;
    PUCHAR PanelGcc;
    PUCHAR PanelClocks;
    PUCHAR DispCcPll0;
    PUCHAR DispCcMisc;
    PUCHAR PanelDsi0;
    PUCHAR PanelDsi0Phy;
    volatile LONG MdssClocksGated;
    ULONG MdssGatedMask;
    ULONG MdssGatedGccMask;
    ULONG MdssSavedMdpCfgRcgr;
    ULONG MdssSavedDsiClkCtrl;
    ULONG MdssSavedDsiPhyClkCfg1;
    ULONG MdssSavedDsiPhyCtrl3;
    ULONG MdssSavedDsiPllSysMux;
    BOOLEAN MdssPll0Parked;
    BOOLEAN MdssDsiClkGated;
    BOOLEAN MdssDsiPllParked;
    BOOLEAN MdssGdscCollapsed;
    BOOLEAN MdssMmcxUnvoted;
    ULONG MdssSavedMmcxIdx;
    BOOLEAN MdssMiscCmdEnabled;
    PVOID MdssDsiSnap;
    ULONG MdssGateCount;
    ULONG MdssUngateCount;
    ULONG MdssLastGateLevel;
    ULONG CachedEnableGmuSlumber;
    volatile LONG GmuSlumbered;
    volatile LONG GmuSlumberEnters;
    volatile LONG GmuSlumberExits;
    volatile LONG GmuSlumberFaultTripped;
    ULONGLONG DisplayGatedSince;
    KMUTEX DisplayPowerLock;
    volatile LONG FlipPending;
    volatile LONG VsyncEnabled;
    volatile LONG VsyncInterruptType;
    volatile LONG VsyncTypeMask;
    volatile LONG VsyncNotifyCount;
    BOOLEAN MpoReportedCaps;
    volatile LONG OverlayAddr3Calls;
    volatile LONG SetAddrCalls;
    volatile LONG MpoTraceBudget;
    volatile LONG64 MpoSubmittedId[4];
    volatile LONG64 MpoPresentId[4];
    volatile LONG MpoPlaneActive[4];
    QCDX_MPO_LAYER_STATE MpoLayers[4];
    ULONGLONG ScanoutOffset;
    ULONGLONG ScanoutAddress;
    ULONGLONG PresentedAddress;
    ULONG ScanoutPitch;
    ULONG ScanoutSegment;
    SIZE_T ScanoutBytes;
    ULONG RefreshRate;
    ULONG PhysicalRefreshRate;
    BOOLEAN RefreshSynced;
    BOOLEAN LtpoEnabled;
    BOOLEAN LtpoActive;
    ULONG LtpoIdleHz;
    ULONG LtpoIdleDelayMs;
    volatile LONG LtpoWakePending;
    volatile LONG LtpoTransitions;
    volatile LONG64 LastFlipTime;
    ULONGLONG DisplayStartTime;
    ULONG GopScanoutHz;
    PUCHAR ScanoutCpu;
    EX_RUNDOWN_REF ScanoutAccess;

    volatile LONG TraceSeq;
    volatile LONG TraceQueryCount;
    volatile LONG TraceEscapeCount;
    volatile LONG TraceAllocCount;
    volatile LONG TraceCtxCount;
    volatile LONG TraceSubmitCount;
    volatile LONG TraceFaultCount;
    ULONG LastFaultFsr;
    ULONG LastFaultRbbm;
    ULONGLONG LastFaultFar;
    ULONGLONG LastIbVa;
    ULONGLONG LastIbRoot;
    ULONG LastIbWords;
    ULONG LastIbCount;
    ULONG LastIbDwords[256];
    ULONGLONG LastIb2Va;
    ULONG LastIb2Words;
    ULONG LastIb2Copied;
    ULONG LastIb2Dwords[320];
    qct_dada_trace_entry_t TraceRing[QCT_DADA_TRACE_CAPACITY];

    HANDLE Thread;
    HANDLE DisplayThread;
    HANDLE VsyncThread;
    HANDLE VideoThread;
    KEVENT Wake;
    KEVENT DisplayWake;
    KEVENT VsyncWake;
    KEVENT VideoWake;
    LIST_ENTRY VideoPending;
    volatile LONG VideoPendingCount;
    KDPC WakeDpc;
    KDPC DisplayWakeDpc;
    KDPC VsyncWakeDpc;
    PEX_TIMER FenceWatchdogTimer;
    volatile LONG FenceWatchdogArmed;
    volatile LONG FenceWatchdogHits;
    KSPIN_LOCK QueueLock;
    KSPIN_LOCK ContextLock;
    KSPIN_LOCK SchedLogLock;
    struct {
        DXGK_SCHEDULING_LOG_BUFFER *Buffer;
        ULONG NumberOfEntries;
        ULONG InterruptEntry;
        ULONG NextIndex;
        ULONG WraparoundCount;
        ULONG ActiveCount;
        HANDLE RunningContext;
        HANDLE PrevRunningContext;
        ULONGLONG LastGpuTs;
    } SchedLog[QCDX_MAX_NODES];
    LIST_ENTRY Pending;
    LIST_ENTRY Free;
    LIST_ENTRY Inflight;
    LIST_ENTRY Contexts;

    volatile LONG64 FaultFence;
    volatile LONG64 FaultHwFence;
    HANDLE FaultHwQueue;
    ULONG FaultHwNode;
    volatile LONG SuspendPendingCount;
    volatile LONG TraceHwQueueCount;
    volatile LONG TraceHwQueueSubmitCount;
    struct {
        struct {
            ULONGLONG HardwareFence;
            ULONG Fence;
            ULONG Node;
            QCDX_CONTEXT *Context;
            QCDX_HWQUEUE *HwQueue;
            BOOLEAN IsHwQueue;
            volatile LONG64 *FenceCpuVa;
            ULONGLONG FenceValue;
            volatile LONG64 *ExtraFenceCpuVa;
            ULONGLONG ExtraFenceValue;
        } Records[256];
        volatile ULONG Read;
        volatile ULONG Write;
    } RingIrq[GPU_MAX_RINGS];
    volatile LONG WorkerBusy;
    QCDX_JOB Jobs[QCDX_QUEUE_DEPTH];
    volatile LONG Stopping;
    volatile LONG Failed;
    volatile LONG LastUserFaultStatus;
    volatile LONG PreemptPending;
    volatile LONG SchedulerDpcPending;
    volatile LONG PendingTlbFlush;
    volatile LONG KernelMapGen;
    volatile LONG Generation;
    volatile LONG CpuBarriers;
    volatile LONG LastTemperature;
    ULONG Completed[QCDX_MAX_NODES];
    ULONG Preemption[QCDX_MAX_NODES];
    ULONG LastSubmitted[QCDX_MAX_NODES];
    volatile LONG64 NodeSubmitCount[QCDX_MAX_NODES];
    volatile LONG64 NodeCompleteCount[QCDX_MAX_NODES];
    LIST_ENTRY NativeFences;
    HANDLE NativeFenceNotifyArray[32];
    volatile LONG64 NativeFenceSignaledCount;
    volatile LONG NativeFenceDpcPending;
    ULONGLONG LastThermalCfgPoll;
    ULONG EnableGpuLlccPte;
    ULONG EnableContig64kPte;
    ULONG EnableZeroPte;
    ULONG SkipPtCacheFlush;   /* Hot-reloadable: 1 = skip dc cvac when CoherentHtwActive != 0 (uses dsb ishst) */
    ULONG PtCacheLineBytes;   /* Detected ARM64 CTR_EL0 DminLine cache line size in bytes (64 on SM8750 Oryon) */
    ULONG EnableFastDpuFlip;  /* Hot-reloadable: 1 = on-demand CTL_START command-mode kickoff (full 120 FPS) */
    ULONG CursorRotMode;      /* Hot-reloadable: 0=rot pos+bmp, 1=rot pos only, 2=rot neither, 3=rot bmp only */
    ULONG EnableGpuSvm;       /* Hot-reloadable: 0=non-SVM (gpuVaMode=49), 1=47-bit 1:1 SVM (47), 2=48-bit (48) */
    KMUTEX PerfCtrLock;
    struct {
        ULONG Group;
        ULONG Countable;
        ULONG RegIndex;
        ULONG RefCount;
    } PerfCtrSlots[64];
    volatile LONG SchedUpdatePtCnt;
    volatile LONG SchedUpdatePtReplaceCnt;
    volatile LONG SchedUnmapDrainCnt;
    volatile LONG SchedTlbFlushCnt;
    volatile LONG SchedCpuBarrierStallCnt;
    volatile LONG SchedFenceRegressCnt;
    volatile LONG SchedResetCnt;
    volatile LONG SchedCopyPtCnt;
    volatile LONG SchedCopyPtEntries;
    volatile LONG SchedZeroPteCnt;
    volatile LONG SchedValAllocPropCnt;
    volatile LONG EscapePresentDurCnt;
    volatile LONG EscapePresentInfo2Cnt;
    volatile LONG SchedPtFlushSkipCnt;
    volatile LONG SchedPtFlushLinesCnt;
    ULONG LastResetKindNode;
    ULONG LastResetRingMask;
    ULONG LastResetQueues;
    ULONG LastResetFlags;
    volatile LONG TlbInFlight;
    volatile LONG TlbDirtyNonFlushed;
    DXGKARGCB_NOTIFY_INTERRUPT_DATA Notify;
};

typedef struct {
    QCDX_ADAPTER *Adapter;
    QCDX_PROCESS *Process;
} QCDX_DEVICE;

#define QCDX_NATIVE_FENCE_MAGIC       0x4E464E43u /* 'NFNC' */
#define QCDX_LOCAL_NATIVE_FENCE_MAGIC 0x4C464E43u /* 'LFNC' */

typedef struct {
    LIST_ENTRY Entry;
    ULONG Magic;
    D3DDDI_NATIVEFENCE_TYPE Type;
    QCDX_ADAPTER *Adapter;
    HANDLE OsGlobalHandle;
    D3DGPU_VIRTUAL_ADDRESS CurrentValueSystemProcessGpuVa;
    D3DGPU_VIRTUAL_ADDRESS MonitoredValueSystemProcessGpuVa;
    volatile LONG64 *CurrentCpuVa;
    volatile LONG64 *MonitoredCpuVa;
    volatile LONG64 LastKnownCurrent;
    volatile LONG64 MonitoredValue;
    volatile LONG64 LastNotifiedMonitored;
    volatile LONG RefCount;
    BOOLEAN Active;
} QCDX_NATIVE_FENCE;

typedef struct {
    ULONG Magic;
    ULONG Reserved;
    QCDX_NATIVE_FENCE *Global;
    HANDLE OsLocalHandle;
    HANDLE DeviceHandle;
    D3DGPU_VIRTUAL_ADDRESS CurrentValueGpuVa;
    D3DGPU_VIRTUAL_ADDRESS MonitoredValueGpuVa;
} QCDX_LOCAL_NATIVE_FENCE;

static __forceinline ULONG QcdxActiveNodes(const QCDX_ADAPTER *a) {
    if (!a || a->ActiveNodeCount < QCDX_BASE_NODE_COUNT) return QCDX_BASE_NODE_COUNT;
    return (a->ActiveNodeCount <= QCDX_MAX_NODES) ? a->ActiveNodeCount : QCDX_MAX_NODES;
}

static __forceinline ULONG QcdxPublishFence(volatile ULONG *field, ULONG fence) {
    LONG previous = InterlockedCompareExchange((volatile LONG *)field, 0, 0);
    while (A830FenceAfter(fence, (ULONG)previous)) {
        LONG seen = InterlockedCompareExchange((volatile LONG *)field, (LONG)fence, previous);
        if (seen == previous) return fence;
        previous = seen;
    }
    return (ULONG)previous;
}

static __forceinline VOID QcdxWakeWorker(QCDX_ADAPTER *a) {
    if (KeGetCurrentIrql() <= DISPATCH_LEVEL) KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
    else KeInsertQueueDpc(&a->WakeDpc, NULL, NULL);
}

static __forceinline VOID QcdxWakeDisplay(QCDX_ADAPTER *a) {
    if (KeGetCurrentIrql() <= DISPATCH_LEVEL) KeSetEvent(&a->DisplayWake, IO_NO_INCREMENT, FALSE);
    else KeInsertQueueDpc(&a->DisplayWakeDpc, NULL, NULL);
}

static __forceinline VOID QcdxWakeVsync(QCDX_ADAPTER *a) {
    if (KeGetCurrentIrql() <= DISPATCH_LEVEL) KeSetEvent(&a->VsyncWake, IO_NO_INCREMENT, FALSE);
    else KeInsertQueueDpc(&a->VsyncWakeDpc, NULL, NULL);
}

static __forceinline BOOLEAN QcdxVa48Active(const QCDX_ADAPTER *a) {
    return (a && a->Hardware.Va48Active != 0u) ? TRUE : FALSE;
}

static __forceinline ULONG QcdxVaBits(const QCDX_ADAPTER *a) {
    return QcdxVa48Active(a) ? 48u : 39u;
}

static __forceinline ULONG QcdxPtLevels(const QCDX_ADAPTER *a) {
    return QcdxVa48Active(a) ? 4u : 3u;
}

static __forceinline ULONG QcdxRootPtLevel(const QCDX_ADAPTER *a) {
    return QcdxVa48Active(a) ? 3u : 2u;
}

static __forceinline ULONGLONG QcdxUserVaEnd(const QCDX_ADAPTER *a) {
    return QcdxVa48Active(a) ? QCDX_USER_VA_END_48 : QCDX_USER_VA_END;
}

static __forceinline BOOLEAN QcdxValidUserGpuVaRangeEx(const QCDX_ADAPTER *a, ULONGLONG address, ULONGLONG bytes) {
    ULONGLONG vaEnd = QcdxUserVaEnd(a);
    if (!bytes || address < 0x10000ULL || address >= vaEnd) return FALSE;
    if (bytes > (vaEnd - address)) return FALSE;
    ULONGLONG end = address + bytes;
    const ULONGLONG gmemEnd = QCDX_GMEM_VA_BASE + (ULONGLONG)QCT_GMEM_SIZE_ADRENO_830;
    if (address < gmemEnd && end > QCDX_GMEM_VA_BASE) return FALSE;
    const ULONGLONG rsvEnd = QCDX_MINIPORT_RESERVED_ADDR_BASE + QCDX_MINIPORT_RESERVED_ADDR_SIZE;
    if (address < rsvEnd && end > QCDX_MINIPORT_RESERVED_ADDR_BASE) return FALSE;
    return TRUE;
}

static __forceinline BOOLEAN QcdxValidUserGpuVaRange(ULONGLONG address, ULONGLONG bytes) {
    return QcdxValidUserGpuVaRangeEx(NULL, address, bytes);
}

static __forceinline uint32_t QcdxCrc32Dwords(const void *data, size_t dwordCount, uint32_t seed) {
    const uint32_t *words = (const uint32_t *)data;
    uint32_t crc = seed;
    for (size_t i = 0; i < dwordCount; i++) {
        crc = (QCT_PRIVDATA_CRC_POLY * (crc >> 31)) ^ (crc << 1) ^ words[i];
    }
    return crc;
}

static __forceinline VOID QcdxTraceRecord(QCDX_ADAPTER *a, uint32_t event, uint32_t arg0,
                                          uint32_t arg1, uint32_t arg2, NTSTATUS status) {
    if (!a) return;
    ULONG seq = (ULONG)InterlockedIncrement(&a->TraceSeq);
    ULONG slot = (seq - 1u) % QCT_DADA_TRACE_CAPACITY;
    qct_dada_trace_entry_t *e = &a->TraceRing[slot];
    e->seq = seq;
    e->event = event;
    e->arg0 = arg0;
    e->arg1 = arg1;
    e->arg2 = arg2;
    e->status = (int32_t)status;
    e->qpc = (uint64_t)KeQueryPerformanceCounter(NULL).QuadPart;
}

/* qcdx_miniport.c */
VOID QcdxUbwcGuardTick(QCDX_ADAPTER *a);
VOID QcdxReloadLtpoConfig(QCDX_ADAPTER *a);
VOID QcdxReloadGpuThermalConfig(QCDX_ADAPTER *a);

/* qcdx_adapter_info.c */
NTSTATUS APIENTRY QcdxQueryAdapterInfo(HANDLE adapter, const DXGKARG_QUERYADAPTERINFO *args);
NTSTATUS APIENTRY QcdxStandardAllocation(HANDLE adapter, DXGKARG_GETSTANDARDALLOCATIONDRIVERDATA *args);

/* qcdx_memory.c */
NTSTATUS QcdxMemoryStart(QCDX_ADAPTER *adapter);
VOID QcdxMemoryStop(QCDX_ADAPTER *adapter);
NTSTATUS QcdxSharedStart(QCDX_ADAPTER *adapter);
VOID QcdxSharedStop(QCDX_ADAPTER *adapter);
NTSTATUS QcdxSharedMap(QCDX_ADAPTER *adapter, SIZE_T page, SIZE_T count, PMDL source, ULONG offset);
NTSTATUS QcdxSharedUnmap(QCDX_ADAPTER *adapter, SIZE_T page, SIZE_T count);
NTSTATUS QcdxPhysicalAddress(QCDX_ADAPTER *adapter, ULONG segment, ULONGLONG offset, PULONGLONG physical);
NTSTATUS QcdxCopyKernelMappings(QCDX_ADAPTER *adapter, ULONGLONG root);
NTSTATUS QcdxResolveGpuAddress(QCDX_ADAPTER *adapter, ULONGLONG root, ULONGLONG address, PULONGLONG physical);
NTSTATUS QcdxMapSharedCpuEx(QCDX_ADAPTER *adapter, ULONGLONG address, SIZE_T bytes,
                            MEMORY_CACHING_TYPE cache, PVOID *map, PMDL *mapping);
NTSTATUS QcdxMapSharedCpu(QCDX_ADAPTER *adapter, ULONGLONG address, SIZE_T bytes, PVOID *map, PMDL *mapping);
NTSTATUS QcdxExecuteChunkedFill(QCDX_ADAPTER *adapter, const QCDX_DMA *dma);
NTSTATUS QcdxExecuteChunkedTransfer(QCDX_ADAPTER *adapter, const QCDX_DMA *dma);
NTSTATUS QcdxMapVideoVaCpu(QCDX_ADAPTER *adapter, ULONGLONG root, ULONGLONG videoVa, SIZE_T bytes, PVOID *map, PMDL *mapping);
BOOLEAN QcdxQueryVideoAllocLayout(QCDX_ADAPTER *adapter, ULONGLONG videoVa,
                                  BOOLEAN *outIsUbwc, ULONG *outPitch,
                                  ULONG *outYScanlines, ULONG *outAllocBytes,
                                  ULONG *outDbg0, ULONG *outDbg1);
NTSTATUS QcdxMapUserGpuVaForVideo(QCDX_ADAPTER *adapter, ULONGLONG root, ULONGLONG address,
                                  SIZE_T bytes, PVOID *map, PMDL *mapping,
                                  PULONGLONG contigPhys32);
NTSTATUS QcdxCopyVideoVaChunked(QCDX_ADAPTER *adapter, ULONGLONG root, ULONGLONG videoVa,
                                PVOID hostBuf, SIZE_T totalBytes, BOOLEAN writeToVideo);
NTSTATUS QcdxFetchVideoVaPfns(QCDX_ADAPTER *adapter, ULONGLONG root, ULONGLONG videoVa,
                              SIZE_T bytes, PPFN_NUMBER pfnsOut, SIZE_T maxPages);
VOID QcdxReleaseMappings(QCDX_DMA *dma);
NTSTATUS APIENTRY QcdxCreateAllocation(HANDLE adapter, DXGKARG_CREATEALLOCATION *args);
NTSTATUS APIENTRY QcdxDestroyAllocation(HANDLE adapter, const DXGKARG_DESTROYALLOCATION *args);
NTSTATUS APIENTRY QcdxBuildPagingBuffer(HANDLE adapter, DXGKARG_BUILDPAGINGBUFFER *args);
NTSTATUS APIENTRY QcdxValidateUpdateAllocationProperty(HANDLE adapter,
                                                       const DXGKARG_VALIDATEUPDATEALLOCPROPERTY *args);

/* qcdx_miniport.c */
BOOLEAN QcdxReadServiceDwordParam(PCWSTR valueName, PULONG outValue);
VOID QcdxWriteServiceDwordParam(PCWSTR valueName, ULONG value);

/* qcdx_escape.c */
BOOLEAN QcdxIsEscapeSupported(const QCDX_ADAPTER *adapter, uint32_t escapeCode);
NTSTATUS APIENTRY QcdxEscape(HANDLE adapter, const DXGKARG_ESCAPE *args);

/* qcdx_dpu.c */
#define QCDX_MAX_MPO_PLANES 4u

typedef struct {
    ULONGLONG Physical;       /* Pixel / Y plane physical address (< 4 GiB) */
    ULONGLONG Plane1Physical; /* UV plane physical address for NV12/P010 (< 4 GiB) */
    ULONGLONG MetaPhysical;   /* UBWC Y/RGB flag buffer physical address (< 4 GiB) */
    ULONGLONG Meta1Physical;  /* UBWC UV flag buffer physical address (NV12 UBWC) */
    ULONG Pitch;              /* Y / RGB stride in bytes (YSTRIDE0) */
    ULONG Plane1Pitch;        /* UV stride in bytes (YSTRIDE0[31:16]) */
    ULONG MetaPitch;          /* UBWC Y/RGB flag stride in bytes (YSTRIDE1) */
    ULONG Meta1Pitch;         /* UBWC UV flag stride in bytes (YSTRIDE1[31:16]) */
    ULONG Format;             /* QCT / DXGI / D3DDDIFORMAT / FOURCC code */
    ULONG ColorSpace;         /* D3DDDI_COLOR_SPACE_TYPE */
    ULONG Rotation;           /* D3DDDI_ROTATION (1=0, 2=90, 3=180, 4=270) */
    ULONG TileUbwcFlags;      /* QCTALLOCATIONINFO.allocFlags */
    ULONG SrcX;               /* Source crop X */
    ULONG SrcY;               /* Source crop Y */
    ULONG SrcWidth;           /* Source crop width */
    ULONG SrcHeight;          /* Source crop height */
    ULONG SurfaceWidth;       /* Allocation full width */
    ULONG SurfaceHeight;      /* Allocation full height */
    ULONG DstX;               /* Destination X in [0..dispW) */
    ULONG DstY;               /* Destination Y in [0..dispH) */
    ULONG DstWidth;           /* Destination width */
    ULONG DstHeight;          /* Destination height */
    UCHAR PipePair;           /* Hardware SSPP pair: 0=VIG0/1, 1=VIG2/3, 2=DMA0/1, 3=DMA2/3 */
    BOOLEAN FullScreenRgb;    /* TRUE = 1:1 full-panel Identity RGB */
    BOOLEAN AlphaBlend;       /* TRUE = premultiplied alpha blend (Stage > 0) */
    BOOLEAN IsTiled;          /* TRUE = Adreno 4KB Macrotile (compressed or uncompressed) */
    BOOLEAN IsUbwc;           /* TRUE = hardware UBWC Macrotile scanout */
} QCDX_DPU_STAGE_FLIP;

typedef struct {
    ULONGLONG WddmAddress;    /* PrimaryAddress reported in CrtcVsync (Stage 0) */
    ULONG StageCount;         /* 1..QCDX_MAX_MPO_PLANES active bottom-to-top LM stages */
    BOOLEAN IsDirectFlip;     /* TRUE = DirectFlip / MPO flip request */
    BOOLEAN FastSinglePlane;  /* TRUE = 1-plane full-screen Identity RGB fast path on inherited VIG0/1 */
    QCDX_DPU_STAGE_FLIP Stages[QCDX_MAX_MPO_PLANES];
    ULONGLONG PresentId[QCDX_MAX_MPO_PLANES];   /* MPO3 PresentId per LayerIndex 0..3 */
    BOOLEAN HasPresentId[QCDX_MAX_MPO_PLANES];
} QCDX_DPU_FLIP;

NTSTATUS QcdxDpuInitialize(QCDX_ADAPTER *adapter);
NTSTATUS QcdxDpuStop(QCDX_ADAPTER *adapter);
VOID QcdxDpuRestoreRegisters(QCDX_ADAPTER *adapter);
BOOLEAN QcdxDpuEnabled(QCDX_ADAPTER *adapter);
BOOLEAN QcdxDpuUbwcActive(QCDX_ADAPTER *adapter);
BOOLEAN QcdxDpuOverlayActive(QCDX_ADAPTER *adapter);
ULONG QcdxDpuMaxMpoPlanes(QCDX_ADAPTER *adapter);
NTSTATUS QcdxDpuQueue(QCDX_ADAPTER *adapter, const QCDX_DPU_FLIP *flip);
NTSTATUS QcdxDpuSetCursorShape(QCDX_ADAPTER *adapter, ULONG width, ULONG height, ULONG pitch, const UCHAR *bgraPixels);
NTSTATUS QcdxDpuSetCursorPosition(QCDX_ADAPTER *adapter, LONG x, LONG y, BOOLEAN visible);
VOID QcdxDpuRefreshCursorColor(QCDX_ADAPTER *adapter);
BOOLEAN QcdxDpuIsCursorVisible(const QCDX_ADAPTER *adapter);
VOID QcdxDpuEnableVsync(QCDX_ADAPTER *adapter, BOOLEAN enabled);
VOID QcdxDpuWork(QCDX_ADAPTER *adapter);
VOID QcdxDpuPreparePanelOff(QCDX_ADAPTER *adapter);
VOID QcdxDpuSuspendForClockGate(QCDX_ADAPTER *adapter);
BOOLEAN QcdxDpuSaveSnapshot(QCDX_ADAPTER *adapter);
VOID QcdxDpuRestoreSnapshot(QCDX_ADAPTER *adapter);
VOID QcdxDpuNotifyPanelOn(QCDX_ADAPTER *adapter);
VOID QcdxDpuSetPhysicalRate(QCDX_ADAPTER *adapter, ULONG hz);
VOID QcdxDpuApplyColor(QCDX_ADAPTER *adapter, const DADA_COLOR_CONFIG *cfg);
VOID QcdxDpuApplyHdr10Color(QCDX_ADAPTER *adapter, ULONG peakNits, BOOLEAN enableDither, const DADA_COLOR_CONFIG *cfg);
VOID QcdxDpuDisableColor(QCDX_ADAPTER *adapter, BOOLEAN enableDither);
ULONG QcdxDpuGetDscBpc(QCDX_ADAPTER *adapter);
BOOLEAN QcdxDpuColorActive(QCDX_ADAPTER *adapter);
VOID QcdxDpuFillInfo(QCDX_ADAPTER *adapter, qct_escape_dada_dpu_info_t *out);
NTSTATUS QcdxDpuDpStart(QCDX_ADAPTER *adapter, const QCDX_DPU_DP_TIMING *timing);
NTSTATUS QcdxDpuDpFlip(QCDX_ADAPTER *adapter, const QCDX_DPU_DP_FLIP *flip);
VOID QcdxDpuDpStop(QCDX_ADAPTER *adapter);
BOOLEAN QcdxDpuDpActive(QCDX_ADAPTER *adapter);
VOID QcdxDpuDpQueryStatus(QCDX_ADAPTER *adapter, QCDX_DPU_DP_STATUS *out);

/* dada-display/command.c & te.c */
NTSTATUS DadaPanelPower(BOOLEAN on);
NTSTATUS DadaPanelPowerEx(BOOLEAN on, BOOLEAN sleepMode);
NTSTATUS DadaPanelRead(UCHAR command, PULONG response, PULONG irq);
NTSTATUS DadaPanelBrightness(ULONG dbv, PULONG response, PULONG irq, PULONG previous);
NTSTATUS DadaPanelBrightnessEx(ULONG dbv, BOOLEAN allowHbm, PULONG response, PULONG irq, PULONG previous);
NTSTATUS DadaPanelSetDcDimming(BOOLEAN enable, PULONG irq);
NTSTATUS DadaPanelSetDcDimmingForRate(BOOLEAN enable, ULONG hz, PULONG irq);
NTSTATUS DadaPanelSetRateFast(ULONG hz, PULONG completed, PULONG irq);
NTSTATUS DadaPanelSetRateSkip(ULONG hz, PULONG completed, PULONG irq);
NTSTATUS DadaPanelSetRateSkipEx(ULONG hz, BOOLEAN dcDimming, PULONG completed, PULONG irq);
NTSTATUS DadaPanelSetAutoLtpo(ULONG minHz, PULONG completed, PULONG irq);
NTSTATUS DadaMeasureTe(PULONG out);

/* qcdx_display.c */
D3DKMDT_VIDEO_SIGNAL_INFO QcdxDisplaySignalForRate(const QCDX_ADAPTER *adapter, ULONG hz);
NTSTATUS QcdxDisplayStart(QCDX_ADAPTER *adapter, PHYSICAL_ADDRESS fallbackFb, ULONG fallbackFbLen);
VOID QcdxDisplayStop(QCDX_ADAPTER *adapter);
NTSTATUS QcdxDisplaySetPower(QCDX_ADAPTER *adapter, ULONG uid, BOOLEAN on);
NTSTATUS QcdxBrightnessInterface(PVOID context, PQUERY_INTERFACE query);
VOID QcdxDisplayRegisterDdi(DRIVER_INITIALIZATION_DATA *d);
NTSTATUS QcdxDisplayChildRelations(QCDX_ADAPTER *adapter, PDXGK_CHILD_DESCRIPTOR descriptors, ULONG bytes);
NTSTATUS QcdxDisplayChildStatus(QCDX_ADAPTER *adapter, PDXGK_CHILD_STATUS status);
NTSTATUS QcdxDisplayDeviceDescriptor(QCDX_ADAPTER *adapter, ULONG child, PDXGK_DEVICE_DESCRIPTOR descriptor);
NTSTATUS QcdxDisplayHandleVirtCtlEscape(QCDX_ADAPTER *adapter, qct_escape_dada_vdisp_ctl_t *ctl);
NTSTATUS APIENTRY QcdxUpdateMonitorLinkInfo(HANDLE adapter, DXGKARG_UPDATEMONITORLINKINFO *args);
NTSTATUS APIENTRY QcdxControlInterrupt(HANDLE adapter, const DXGK_INTERRUPT_TYPE type, BOOLEAN enable);
NTSTATUS APIENTRY QcdxPresent(HANDLE context, DXGKARG_PRESENT *args);
NTSTATUS APIENTRY QcdxPresentToHwQueue(HANDLE hHwQueue, DXGKARG_PRESENT *args);
NTSTATUS QcdxExecutePresent(QCDX_ADAPTER *adapter, QCDX_DMA *dma);
VOID QcdxDisplayPumpScanout(QCDX_ADAPTER *adapter, BOOLEAN tick);
VOID QcdxDisplayWorker(PVOID context);
VOID QcdxVsyncWorker(PVOID context);
BOOLEAN QcdxNotifyVsync(PVOID context);
NTSTATUS QcdxStopDeviceInternal(QCDX_ADAPTER *adapter);
VOID QcdxEnsureUmdRegistryDefaults(QCDX_ADAPTER *adapter, BOOLEAN ubwcActive);

/* qcdx_scheduler.c */
VOID QcdxFinishJob(QCDX_JOB *job, BOOLEAN signal);
VOID QcdxRecycleJob(QCDX_ADAPTER *adapter, QCDX_JOB *job);
VOID QcdxRetire(QCDX_ADAPTER *adapter);
BOOLEAN QcdxRetireFastDpc(QCDX_ADAPTER *adapter);
BOOLEAN QcdxHasReadyRingIrq(const QCDX_ADAPTER *adapter);
VOID QcdxFenceWatchdogCallback(PEX_TIMER timer, PVOID context);
VOID QcdxArmFenceWatchdog(QCDX_ADAPTER *adapter);
BOOLEAN QcdxInterruptComplete(PVOID context);
VOID QcdxFreezeFences(QCDX_ADAPTER *adapter, ULONG boundaries[QCDX_MAX_NODES]);
QCDX_JOB *QcdxTakePending(QCDX_ADAPTER *adapter);
VOID QcdxWorker(PVOID context);
VOID QcdxVideoWorker(PVOID context);
VOID QcdxCompleteVideoJob(QCDX_ADAPTER *adapter, QCDX_JOB *job);
VOID QcdxWaitGpuIdleForUnmap(QCDX_ADAPTER *adapter);
NTSTATUS APIENTRY QcdxRender(HANDLE context, DXGKARG_RENDER *args);
NTSTATUS APIENTRY QcdxPatch(HANDLE adapter, const DXGKARG_PATCH *args);
NTSTATUS APIENTRY QcdxSubmitCommand(HANDLE adapter, const DXGKARG_SUBMITCOMMAND *args);
NTSTATUS APIENTRY QcdxSubmitCommandVirtual(HANDLE adapter, const DXGKARG_SUBMITCOMMANDVIRTUAL *args);
NTSTATUS APIENTRY QcdxCreateHwQueue(HANDLE hHwContext, DXGKARG_CREATEHWQUEUE *args);
NTSTATUS APIENTRY QcdxDestroyHwQueue(HANDLE hHwQueue);
NTSTATUS APIENTRY QcdxSubmitCommandToHwQueue(HANDLE adapter, const DXGKARG_SUBMITCOMMANDTOHWQUEUE *args);
NTSTATUS APIENTRY QcdxSignalMonitoredFence(HANDLE context, DXGKARG_SIGNALMONITOREDFENCE *args);
NTSTATUS APIENTRY QcdxSetupPriorityBands(HANDLE adapter, const DXGKARG_SETUPPRIORITYBANDS *args);
NTSTATUS APIENTRY QcdxSetContextSchedulingProperties(HANDLE adapter, const DXGKARG_SETCONTEXTSCHEDULINGPROPERTIES *args);
NTSTATUS APIENTRY QcdxNotifyContextPriorityChange(HANDLE adapter,
                                                  const DXGKARG_NOTIFYCONTEXTPRIORITYCHANGE *args);
NTSTATUS APIENTRY QcdxSuspendContext(HANDLE adapter, const DXGKARG_SUSPENDCONTEXT *args);
NTSTATUS APIENTRY QcdxResumeContext(HANDLE adapter, const DXGKARG_RESUMECONTEXT *args);
NTSTATUS APIENTRY QcdxSetSchedulingLogBuffer(HANDLE adapter, const DXGKARG_SETSCHEDULINGLOGBUFFER *args);
VOID QcdxSchedLogContextDestroyed(QCDX_ADAPTER *adapter, ULONG node, HANDLE hKmdContext);
VOID QcdxSchedLogResetAll(QCDX_ADAPTER *adapter);
VOID QcdxSchedLogOnReset(QCDX_ADAPTER *adapter);
NTSTATUS APIENTRY QcdxNotifyFocusPresent(HANDLE adapter);
NTSTATUS APIENTRY QcdxCreateNativeFence(HANDLE adapter, DXGKARG_CREATENATIVEFENCE *args);
NTSTATUS APIENTRY QcdxDestroyNativeFence(DXGKARG_DESTROYNATIVEFENCE *args);
NTSTATUS APIENTRY QcdxOpenNativeFence(HANDLE adapter, DXGKARG_OPENNATIVEFENCE *args);
NTSTATUS APIENTRY QcdxCloseNativeFence(HANDLE adapter, DXGKARG_CLOSENATIVEFENCE *args);
NTSTATUS APIENTRY QcdxUpdateMonitoredValues(const DXGKARG_UPDATEMONITOREDVALUES *args);
NTSTATUS APIENTRY QcdxUpdateCurrentValuesFromCpu(const DXGKARG_UPDATECURRENTVALUESFROMCPU *args);
NTSTATUS APIENTRY QcdxSetNativeFenceLogBuffer(const DXGKARG_SETNATIVEFENCELOGBUFFER *args);
NTSTATUS APIENTRY QcdxUpdateNativeFenceLogs(const DXGKARG_UPDATENATIVEFENCELOGS *args);
NTSTATUS QcdxNotifyNativeFenceResidency(QCDX_ADAPTER *adapter,
                                        const DXGK_BUILDPAGINGBUFFER_NOTIFY_FENCE_RESIDENCY *info);
VOID QcdxNativeFenceDpcNotify(QCDX_ADAPTER *adapter);

/* qcdx_iris_vpu.c: MDSS GDSC <-> mmcx.lvl RPMh rail coordination */
BOOLEAN QcdxIrisTryUnvoteMmcxForMdss(QCDX_ADAPTER *adapter, PULONG savedIdxOut);
BOOLEAN QcdxIrisRestoreMmcxForMdss(QCDX_ADAPTER *adapter, ULONG savedIdx);

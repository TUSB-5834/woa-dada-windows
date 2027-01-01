/*
 * Native SM8750 MDSS / DPU 12.0 Direct Scanout Backend for qcdxkm8750.sys.
 *
 * Adapted for QCDX_ADAPTER from Xiaomi 15's verified SM8750 DPU12 topology
 * (MDSS 0xAE00000 v12.0 0xC0000000, MDP 0xAE01000, dual 600x2670 split SSPP
 * pipes on CTL0 / PP0 / INTF1 command-mode autorefresh TE at 120 Hz) combined
 * with Qualcomm Gen8 DPU12 SSPP UBWC Macrotile scanout programming.
 *
 * Preserves inherited clocks, DSI/DSC link state, and SMMU 0x800/0x802 bypass;
 * restores all inherited SSPP registers cleanly to UEFI GOP (0xFC800000) on
 * driver stop, bugcheck display takeover, or graceful GOP fallback.
 */

#include "qcdx_adapter.h"
#include "dpu-completion.h"
#include "../../platform/lock.h"

#define QCDX_DPU_REGISTER_BYTES 0x90000u

static ULONGLONG PreciseTime(VOID) {
    ULONGLONG qpc;
    return KeQueryInterruptTimePrecise(&qpc);
}

typedef struct {
    ULONG ProofMask;
    ULONG Cn1Address;
    ULONG Cn1Vote;
    ULONG DispPower;
    ULONG DispBranches[3];
    ULONG HwVersion;
    ULONG MdssUbwcStatic;
    ULONG MdssUbwcCtrl2;
    ULONG MdssBwc;
    ULONG SmmuId0;
    ULONG SmmuId1;
    ULONG Slots[2];
    ULONG Smr[2];
    ULONG S2cr[2];
    ULONG Sctlr[2];
    ULONG Cbar[2];
    ULONG CbTtbr0Lo[2];
    ULONG CbTtbr0Hi[2];
    ULONG CbTcr[2];
    ULONG CbFsr[2];
    ULONG IntfTeCtrl284;
    ULONG IntfTeSync288;
    ULONG IntfAuto2B4;
    ULONG ProbeFrameDelta;
    ULONG AddedAhb;
} QCDX_DPU_PLATFORM;

typedef struct {
    ULONG Base;
    ULONG Flush;
    ULONG Active;
} QCDX_DPU_PIPE_DESC;

static const QCDX_DPU_PIPE_DESC PipeDescriptions[] = {
    {0x04000u, 1u << 0,  1u << 16},
    {0x06000u, 1u << 1,  1u << 17},
    {0x08000u, 1u << 2,  1u << 18},
    {0x0A000u, 1u << 18, 1u << 19},
    {0x24000u, 1u << 11, 1u << 0},
    {0x26000u, 1u << 12, 1u << 1},
    {0x28000u, 1u << 24, 1u << 2},
    {0x2A000u, 1u << 25, 1u << 3},
    {0x2C000u, 1u << 13, 1u << 4},
    {0x2E000u, 1u << 14, 1u << 5}
};

typedef struct {
    ULONG Base;
    ULONG Offset;
    ULONG PixelX;
    ULONG PixelY;
    ULONG OrigSrcSize;
    ULONG OrigImgSize;
    ULONG OrigSrcXy;
    ULONG OrigOutSize;
    ULONG OrigOutXy;
    ULONG OrigAddr0;
    ULONG OrigAddr2;
    ULONG OrigStride0;
    ULONG OrigStride1;
    ULONG OrigFormat;
    ULONG OrigUnpack;
    ULONG OrigOpMode;
    ULONG OrigUbwcStatic44;
    ULONG OrigFetchConfig48;
    ULONG OrigSwPixExt[9];
    ULONG OrigScalerOp;
} QCDX_DPU_PIPE;

typedef struct {
    ULONG Base;
    ULONG Mask;
} QCDX_DPU_CTL;

#define QCDX_DPU_GC_WORDS 512u /* 1024 x 10-bit entries packed 2 per DWORD */
#define QCDX_DPU_REGDMA_PHYS  0x0AF80000ULL
#define QCDX_DPU_REGDMA_BYTES 0x7000u
#define QCDX_DPU_LUTDMA_BYTES 0x8000u /* 32 KiB physically contiguous non-cached DMA buffer */
#define QCDX_DPU_CURSOR_MAX_DIM    128u
#define QCDX_DPU_CURSOR_PITCH      (QCDX_DPU_CURSOR_MAX_DIM * 4u)
#define QCDX_DPU_CURSOR_SLOT_BYTES (QCDX_DPU_CURSOR_MAX_DIM * QCDX_DPU_CURSOR_PITCH)
#define QCDX_DPU_CURSOR_DMA_BYTES  (QCDX_DPU_CURSOR_SLOT_BYTES * 2u) /* 128 KiB double-buffered */

typedef struct {
    ULONGLONG DmaPa;
    LONG X;
    LONG Y;
    ULONG Width;
    ULONG Height;
    ULONG Pitch;
    BOOLEAN Visible;
    BOOLEAN Premult;
} QCDX_DPU_CURSOR;

typedef struct {
    BOOLEAN GamutEnable;
    BOOLEAN PccEnable;
    BOOLEAN GcEnable;
    BOOLEAN DitherEnable;
    ULONG PccM[9];                       /* Row-major 3x3 S3.15 18-bit two's complement */
    ULONG GamutLower[DADA_LUT3D_ENTRIES]; /* 17x17x17 12-bit C0 (Red), idx = b*289 + g*17 + r */
    ULONG GamutUpper[DADA_LUT3D_ENTRIES]; /* 17x17x17 12-bit (C2<<16)|C1 = (Green<<16)|Blue */
    ULONG GcC0[QCDX_DPU_GC_WORDS];       /* Green 10-bit LUT */
    ULONG GcC1[QCDX_DPU_GC_WORDS];       /* Blue  10-bit LUT */
    ULONG GcC2[QCDX_DPU_GC_WORDS];       /* Red   10-bit LUT */
    ULONG Generation;
} QCDX_DPU_COLOR;

typedef struct {
    QCDX_ADAPTER *Adapter;
    QCDX_DPU_PLATFORM Platform;
    PUCHAR Mdss;
    PUCHAR Registers;
    PUCHAR RegDma;
    PUCHAR Smmu;
    PUCHAR Gcc;
    PUCHAR Dispcc;
    PVOID LutDmaVa;
    ULONGLONG LutDmaPa;
    ULONG RegDmaClkOrig;
    BOOLEAN RegDmaClkForced;
    BOOLEAN RegDmaInited;
    ULONG LastLutDmaTrace;
    ULONG LastGamutOpRead;
    ULONG LastPccOpRead;
    ULONG LastDsppFlushRead;
    ULONG ClockAdded;
    PEX_TIMER Timer;
    QCDX_DPU_PIPE Pipes[10];
    ULONG PipeCount;
    QCDX_DPU_CTL Ctls[6];
    ULONG CtlCount;
    ULONG ActiveMixers;
    ULONG OrigLmOpMode[2];
    ULONG OrigLmBgSel[2];
    ULONG OrigLmBorder0[2];
    ULONG OrigLmBorder1[2];
    ULONG OrigLmStage0Op[2];
    ULONG OrigLmStage0Sel[2];
    ULONG OrigLmStage0Const[2];
    ULONG OrigLmStage1Op[2];
    ULONG OrigLmStage1Sel[2];
    ULONG OrigLmStage1Const[2];
    ULONG OrigLmStage2Op[2];
    ULONG OrigLmStage2Sel[2];
    ULONG OrigLmStage2Const[2];
    ULONG OrigLmAllOp[2][11];
    ULONG OrigLmAllSel[2][11];
    ULONG OrigLmAllConst[2][11];
    ULONG OrigLmFoundStage;
    ULONG OrigLmFoundSel0;
    ULONG OrigLmFoundSel1;
    ULONG LastMpoS0Rect;
    ULONG LastMpoS0Meta;
    ULONG LastMpoS1Rect;
    ULONG LastMpoS1Meta;
    ULONG OrigCtlActive[6];
    ULONG OrigCtlFetchActive[6];
    ULONG OrigPipeDangerLut;
    ULONG OrigPipeSafeLut;
    ULONG OrigPipeQosCtrl;
    ULONG OrigPipeCreq0;
    ULONG OrigPipeCreq1;
    ULONG OrigPipeCdp;
    ULONG OrigVigClkCtrl[4];
    ULONG OrigDmaClkCtrl[4];
    ULONG OrigDma4ClkCtrl;
    ULONG LastOverlayTimeoutFlush;
    ULONG LastOverlayTimeoutInfo;
    BOOLEAN SourceSplit;
    ULONG ActiveMpoBits;
    ULONG ActiveCursorBits;
    ULONG LastFlushMask[6];
    BOOLEAN OverlayPipesValid;
    BOOLEAN DmaMpoPipesValid;
    BOOLEAN CursorPipesValid;
    BOOLEAN ActiveStage0Custom;
    BOOLEAN ActiveLmBgCleared;
    BOOLEAN MpoNeedsLmFlush;
    BOOLEAN ActivePairFp16[4];
    ULONG ActiveMpoStages;
    BOOLEAN ActiveHasCursor;
    BOOLEAN CursorNeedsFlush;
    PVOID CursorDmaVa;
    ULONGLONG CursorDmaPa;
    PUCHAR CursorRawBgra;
    ULONG CursorRawWidth;
    ULONG CursorRawHeight;
    LONG CursorLogX;
    LONG CursorLogY;
    ULONG CursorBackSlot;
    ULONG CursorEncodedRot;
    BOOLEAN CursorRawPremult;
    BOOLEAN CursorRawValid;
    QCDX_DPU_CURSOR PendingCursor;
    QCDX_DPU_CURSOR TxCursor;
    volatile LONG64 CursorQueued;
    volatile LONG64 CursorApplied;
    volatile LONG64 CursorFlipCount;
    LONG64 TxCursorSeq;
    BOOLEAN TxHasFlip;
    BOOLEAN TxHasCursor;
    ULONG Intf;
    ULONG Frame;
    ULONG AutoRefresh;
    ULONG OrigAutoRefresh;
    ULONG PpMask;
    ULONG DscBpc;
    ULONG OrigMdssUbwcStatic;
    ULONG OrigMdssUbwcCtrl2;
    ULONG OrigMdssUbwcPred;
    BOOLEAN MdssUbwcUpdated;
    BOOLEAN ColorProgrammed;
    BOOLEAN ColorActive;
    volatile LONG ColorDirty;
    QCDX_DPU_COLOR *PendingColor;
    QCDX_DPU_COLOR *RetiredColor;
    PVOID RegSnap;
    BOOLEAN Restored;
    BOOLEAN ActiveIsGop;
    BOOLEAN ActiveIsTiled;
    BOOLEAN ActiveIsUbwc;
    volatile LONG Stopping;
    volatile LONG Enabled;
    volatile LONG Vsync;
    volatile LONG Kick;
    volatile LONG TimerActive;
    volatile LONG64 Queued;
    volatile LONG64 Applied;
    volatile LONG64 TiledFlipCount;
    volatile LONG64 UbwcFlipCount;
    volatile LONG64 DirectFlipCount;
    volatile LONG64 MpoFlipCount;
    volatile LONG64 TeEdgeCount;
    volatile LONG LastFlipMode;
    volatile LONG LatchedUbwcErr;
    QCDX_DPU_FLIP PendingFlip;
    QCDX_DPU_FLIP TxFlip;
    QCDX_DPU_FLIP LastCommittedFlip;
    LONG64 TxSequence;
    ULONGLONG TxDeadline;
    ULONGLONG TxCommitTime;
    ULONGLONG TxLatchTime;
    ULONGLONG LastTeEdgeTime;
    ULONG TxFrameStart;
    ULONG TxTeStart;
    ULONG TxDiagBudget;
    ULONG LastFastMode;
    BOOLEAN TxDiagLogged;
    BOOLEAN TxSeenActive;
    ULONG TxState;
    ULONG TxSync;
    ULONG TxAuto;
    BOOLEAN TxGated;
    ULONG TeCounter;
    ULONG CurTxFrame;
    ULONGLONG LastEdge;
    ULONGLONG Period;
    ULONGLONG PollBegin;
    ULONGLONG PrevSlowPeriod;
    ULONGLONG SlowPeriodHoldUntil;
    struct {
        volatile LONG Active;
        volatile LONG Busy;
        BOOLEAN PipeAttached;
        BOOLEAN SavedDpPhyIntfSel;
        ULONG OrigDpPhyIntfSel;
        ULONG Width;
        ULONG Height;
        ULONG UnderrunCount;
        volatile LONG64 FlipCount;
        volatile LONG64 PendingSeq;
        volatile LONG64 AppliedSeq;
        QCDX_DPU_DP_FLIP PendingFlip;
    } Dp;
} QCDX_DPU;

static ULONG DpuRead(QCDX_DPU *d, ULONG offset) {
    return READ_REGISTER_ULONG((PULONG)(d->Registers + offset));
}

static VOID DpuWrite(QCDX_DPU *d, ULONG offset, ULONG value) {
    WRITE_REGISTER_ULONG((PULONG)(d->Registers + offset), value);
}

static ULONG ReadTxFrame(QCDX_DPU *d) {
    return DpuRead(d, d->Intf + 0xACu);
}

static VOID DpuSetTimerExact(PEX_TIMER timer, LONGLONG dueTime) {
    EXT_SET_PARAMETERS params;
    ExInitializeSetTimerParameters(&params);
    params.NoWakeTolerance = 0;
    ExSetTimer(timer, dueTime, 0, &params);
}

static NTSTATUS WaitBranch(PUCHAR mapping, ULONG offset, PULONG observed) {
    ULONGLONG end = KeQueryInterruptTime() + 20000ULL;
    do {
        ULONG value = READ_REGISTER_ULONG((PULONG)(mapping + offset));
        *observed = value;
        if (value == MAXULONG) return STATUS_IO_DEVICE_ERROR;
        if ((value & 1u) && (!(value & 0x80000000u) || ((value >> 28) & 7u) == 2u)) {
            return STATUS_SUCCESS;
        }
        KeStallExecutionProcessor(10);
    } while (KeQueryInterruptTime() < end);
    return STATUS_IO_TIMEOUT;
}

static NTSTATUS RestoreAhb(QCDX_DPU_PLATFORM *plat) {
    if (!plat->AddedAhb) return STATUS_SUCCESS;
    PHYSICAL_ADDRESS p;
    p.QuadPart = 0xAF08000;
    PUCHAR mapping = MmMapIoSpaceEx(p, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    if (!mapping) return STATUS_INSUFFICIENT_RESOURCES;
    ULONG value = READ_REGISTER_ULONG((PULONG)(mapping + 0xB0u));
    if (value == MAXULONG) {
        MmUnmapIoSpace(mapping, PAGE_SIZE);
        return STATUS_IO_DEVICE_ERROR;
    }
    if (plat->AddedAhb & 1u) {
        WRITE_REGISTER_ULONG((PULONG)(mapping + 0xB0u), value & ~1u);
        KeMemoryBarrier();
        value = READ_REGISTER_ULONG((PULONG)(mapping + 0xB0u));
        if (value == MAXULONG || (value & 1u)) {
            MmUnmapIoSpace(mapping, PAGE_SIZE);
            return STATUS_IO_DEVICE_ERROR;
        }
        plat->DispBranches[0] = value;
        plat->ProofMask &= ~4u;
        plat->AddedAhb &= ~1u;
    }
    MmUnmapIoSpace(mapping, PAGE_SIZE);
    return STATUS_SUCCESS;
}

static NTSTATUS EnableAhb(QCDX_DPU_PLATFORM *plat) {
    if ((plat->ProofMask & 3u) != 3u) return STATUS_DEVICE_NOT_READY;
    KeMemoryBarrier();
    PHYSICAL_ADDRESS p;
    p.QuadPart = 0xAF08000;
    PUCHAR mapping = MmMapIoSpaceEx(p, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    if (!mapping) return STATUS_INSUFFICIENT_RESOURCES;
    ULONG value = READ_REGISTER_ULONG((PULONG)(mapping + 0xB0u));
    if (value == MAXULONG) {
        MmUnmapIoSpace(mapping, PAGE_SIZE);
        return STATUS_IO_DEVICE_ERROR;
    }
    if (!(value & 1u)) {
        plat->AddedAhb |= 1u;
        KeMemoryBarrier();
        WRITE_REGISTER_ULONG((PULONG)(mapping + 0xB0u), value | 1u);
        KeMemoryBarrier();
    }
    NTSTATUS status = WaitBranch(mapping, 0xB0u, &plat->DispBranches[0]);
    MmUnmapIoSpace(mapping, PAGE_SIZE);
    if (NT_SUCCESS(status)) {
        plat->ProofMask |= 4u;
    } else {
        plat->ProofMask &= ~4u;
        NTSTATUS restored = RestoreAhb(plat);
        if (!NT_SUCCESS(restored)) return restored;
    }
    return status;
}

static BOOLEAN TranslationProved(const QCDX_DPU_PLATFORM *plat) {
    if ((plat->ProofMask & 0x1FFu) != 0x1FFu) return FALSE;
    if (!(plat->DispPower & (1u << 16)) || !plat->HwVersion) return FALSE;
    for (ULONG i = 0; i < 3u; i++) {
        if (!(plat->DispBranches[i] & 1u)) return FALSE;
    }
    for (ULONG i = 0; i < 2u; i++) {
        ULONG smr = plat->Smr[i], mask = (smr >> 16) & 0x7FFFu;
        if (!(smr & 0x80000000u) || (mask != 0u && mask != 2u) ||
            (((smr & 0xFFFFu) & ~mask) != 0x800u && ((smr & 0xFFFFu) & ~mask) != 0x802u)) {
            return FALSE;
        }
        ULONG type = (plat->S2cr[i] >> 16) & 3u;
        if (type == 1u) continue;
        if (type || !(plat->ProofMask & (0x200u << i)) || !(plat->ProofMask & (0x800u << i)) ||
            (plat->Sctlr[i] & 1u) || ((plat->Cbar[i] >> 16) & 3u) != 1u) {
            return FALSE;
        }
    }
    return TRUE;
}

static NTSTATUS ReadPlatform(ULONGLONG physical, PULONG value) {
    KeMemoryBarrier();
    PHYSICAL_ADDRESS p;
    p.QuadPart = (LONGLONG)(physical & ~(ULONGLONG)(PAGE_SIZE - 1));
    PUCHAR mapping = MmMapIoSpaceEx(p, PAGE_SIZE, PAGE_READONLY | PAGE_NOCACHE);
    if (!mapping) return STATUS_INSUFFICIENT_RESOURCES;
    *value = READ_REGISTER_ULONG((PULONG)(mapping + (ULONG)(physical & (PAGE_SIZE - 1))));
    MmUnmapIoSpace(mapping, PAGE_SIZE);
    return (*value == MAXULONG) ? STATUS_IO_DEVICE_ERROR : STATUS_SUCCESS;
}

static NTSTATUS PreparePlatform(QCDX_ADAPTER *a, QCDX_DPU_PLATFORM *plat) {
    RtlZeroMemory(plat, sizeof(*plat));
    GPU *g = &a->Hardware;
    ULONG aux = 0, length = 0;
    NTSTATUS status = GpuDb(g, "CN1", &plat->Cn1Address, &aux, &length);
    if (!NT_SUCCESS(status)) return status;
    if (length < 8u || (aux & 3u) || aux > 0x20000u - 8u) return STATUS_DEVICE_CONFIGURATION_ERROR;
    ULONG unit = GpuRead(g->Db, aux);
    ULONG width = GpuRead(g->Db, aux + 4u) & 0xFFFFu;
    if (!unit || !width) return STATUS_DEVICE_CONFIGURATION_ERROR;
    ULONGLONG scaled = ((ULONGLONG)57000u * width / 4u) * 1000ULL;
    ULONGLONG vote = scaled / unit;
    if (scaled && !vote) vote = 1ULL;
    if (vote > 0x3FFFu) return STATUS_INTEGER_OVERFLOW;
    plat->Cn1Vote = 0x60000000u | (ULONG)vote;
    status = GpuRscWrite(g, plat->Cn1Address, plat->Cn1Vote);
    if (!NT_SUCCESS(status)) return status;
    plat->ProofMask = 1u;

    ULONG ahb = GpuRead(g->Gcc, 0x27004u);
    ULONG axi = GpuRead(g->Gcc, 0x27008u);
    if (ahb == MAXULONG || axi == MAXULONG || !(ahb & 1u) || !(axi & 1u)) {
        return STATUS_DEVICE_NOT_READY;
    }
    status = ReadPlatform(0xAF09004ULL, &plat->DispPower);
    if (!NT_SUCCESS(status)) return status;
    if (!(plat->DispPower & (1u << 16))) return STATUS_DEVICE_NOT_READY;
    plat->ProofMask |= 2u;

    static const ULONG branches[] = {0x80B0u, 0x8010u, 0x8030u};
    for (ULONG i = 0; i < RTL_NUMBER_OF(branches); i++) {
        status = ReadPlatform(0xAF00000ULL + branches[i], plat->DispBranches + i);
        if (!NT_SUCCESS(status)) return status;
        if (plat->DispBranches[i] & 1u) plat->ProofMask |= 4u << i;
    }
    if (!(plat->DispBranches[0] & 1u)) {
        status = EnableAhb(plat);
        if (!NT_SUCCESS(status)) return status;
    }
    if ((plat->ProofMask & 0x1Fu) != 0x1Fu) return STATUS_DEVICE_NOT_READY;

    PHYSICAL_ADDRESS mdssPa;
    mdssPa.QuadPart = 0xAE00000;
    PUCHAR mdssMap = MmMapIoSpaceEx(mdssPa, PAGE_SIZE, PAGE_READONLY | PAGE_NOCACHE);
    if (!mdssMap) return STATUS_INSUFFICIENT_RESOURCES;
    plat->HwVersion = READ_REGISTER_ULONG((PULONG)(mdssMap + 0x000u));
    if (plat->HwVersion && plat->HwVersion != MAXULONG) {
        plat->MdssUbwcStatic = READ_REGISTER_ULONG((PULONG)(mdssMap + 0x144u));
        plat->MdssUbwcCtrl2 = READ_REGISTER_ULONG((PULONG)(mdssMap + 0x150u));
        plat->MdssBwc = READ_REGISTER_ULONG((PULONG)(mdssMap + 0x180u));
    }
    MmUnmapIoSpace(mdssMap, PAGE_SIZE);
    if (!plat->HwVersion || plat->HwVersion == MAXULONG) return STATUS_DEVICE_NOT_READY;
    plat->ProofMask |= 0x20u;

    PLATFORM_LOCK_GUARD smmuGuard = {0};
    (VOID)PlatformLockAcquire(&smmuGuard, TRUE);

    status = ReadPlatform(0x15000020ULL, &plat->SmmuId0);
    if (NT_SUCCESS(status)) status = ReadPlatform(0x15000024ULL, &plat->SmmuId1);
    if (!NT_SUCCESS(status)) {
        PlatformLockRelease(&smmuGuard);
        return status;
    }
    if (!(plat->SmmuId0 & (1u << 27)) || !(plat->SmmuId0 & 255u)) {
        PlatformLockRelease(&smmuGuard);
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }
    plat->ProofMask |= 0xC0u;
    plat->Slots[0] = plat->Slots[1] = MAXULONG;
    for (ULONG slot = 0; slot < min(plat->SmmuId0 & 255u, 128u); slot++) {
        ULONG smr = 0;
        status = ReadPlatform(0x15000800ULL + slot * 4u, &smr);
        if (!NT_SUCCESS(status)) {
            PlatformLockRelease(&smmuGuard);
            return status;
        }
        if (!(smr & 0x80000000u)) continue;
        ULONG mask = (smr >> 16) & 0x7FFFu;
        for (ULONG i = 0; i < 2u; i++) {
            if (((smr ^ (0x800u + i * 2u)) & 0xFFFFu & ~mask) != 0u) continue;
            if (plat->Slots[i] != MAXULONG) {
                PlatformLockRelease(&smmuGuard);
                return STATUS_DEVICE_CONFIGURATION_ERROR;
            }
            plat->Slots[i] = slot;
            plat->Smr[i] = smr;
            status = ReadPlatform(0x15000C00ULL + slot * 4u, plat->S2cr + i);
            if (!NT_SUCCESS(status)) {
                PlatformLockRelease(&smmuGuard);
                return status;
            }
        }
    }
    if (plat->Slots[0] == MAXULONG || plat->Slots[1] == MAXULONG) {
        PlatformLockRelease(&smmuGuard);
        return STATUS_NOT_FOUND;
    }
    plat->ProofMask |= 0x100u;
    for (ULONG i = 0; i < 2u; i++) {
        ULONG type = (plat->S2cr[i] >> 16) & 3u;
        if (type == 1u) {
            plat->ProofMask |= (0x200u << i) | (0x800u << i);
            continue;
        }
        ULONG bank = plat->S2cr[i] & 255u;
        ULONG shift = (plat->SmmuId1 & 0x80000000u) ? 16u : 12u;
        ULONG pages = 1u << (((plat->SmmuId1 >> 28) & 7u) + 1u);
        ULONGLONG offset = (ULONGLONG)(pages + bank) << shift;
        if (bank >= (plat->SmmuId1 & 255u) || offset >= 0x100000ULL) {
            PlatformLockRelease(&smmuGuard);
            return STATUS_DEVICE_CONFIGURATION_ERROR;
        }
        status = ReadPlatform(0x15000000ULL + offset, plat->Sctlr + i);
        if (NT_SUCCESS(status)) status = ReadPlatform(0x15000000ULL + (1ULL << shift) + bank * 4u, plat->Cbar + i);
        if (NT_SUCCESS(status)) {
            (VOID)ReadPlatform(0x15000000ULL + offset + 0x20u, plat->CbTtbr0Lo + i);
            (VOID)ReadPlatform(0x15000000ULL + offset + 0x24u, plat->CbTtbr0Hi + i);
            (VOID)ReadPlatform(0x15000000ULL + offset + 0x30u, plat->CbTcr + i);
            (VOID)ReadPlatform(0x15000000ULL + offset + 0x58u, plat->CbFsr + i);
        }
        if (!NT_SUCCESS(status)) {
            PlatformLockRelease(&smmuGuard);
            return status;
        }
        plat->ProofMask |= (0x200u << i) | (0x800u << i);
    }

    PlatformLockRelease(&smmuGuard);
    return TranslationProved(plat) ? STATUS_SUCCESS : STATUS_NOT_SUPPORTED;
}

static NTSTATUS AcquireClocks(QCDX_DPU *d) {
    PHYSICAL_ADDRESS p;
    p.QuadPart = 0x100000;
    d->Gcc = MmMapIoSpaceEx(p, 0x30000, PAGE_READWRITE | PAGE_NOCACHE);
    if (!d->Gcc) return STATUS_INSUFFICIENT_RESOURCES;
    ULONG axi = READ_REGISTER_ULONG((PULONG)(d->Gcc + 0x27008u));
    if (axi == MAXULONG || !(axi & 1u)) return STATUS_NOT_SUPPORTED;
    ULONG ahb = READ_REGISTER_ULONG((PULONG)(d->Gcc + 0x27004u));
    if (ahb == MAXULONG) return STATUS_NOT_SUPPORTED;
    if (!(ahb & 1u)) {
        WRITE_REGISTER_ULONG((PULONG)(d->Gcc + 0x27004u), ahb | 1u);
        d->ClockAdded |= 1u;
    }
    NTSTATUS status = (ahb & 2u) ? STATUS_SUCCESS : GpuPoll(d->Gcc, 0x27004u, 0x80000000u, 0u, 2000u);
    if (!NT_SUCCESS(status)) return status;

    p.QuadPart = 0xAF00000;
    d->Dispcc = MmMapIoSpaceEx(p, 0x20000, PAGE_READWRITE | PAGE_NOCACHE);
    if (!d->Dispcc) return STATUS_INSUFFICIENT_RESOURCES;
    ULONG domain = READ_REGISTER_ULONG((PULONG)(d->Dispcc + 0x9004u));
    if (domain == MAXULONG || !(domain & (1u << 16))) return STATUS_NOT_SUPPORTED;
    static const ULONG branches[] = {0x80B0u, 0x8010u, 0x8030u};
    for (ULONG i = 0; i < RTL_NUMBER_OF(branches); i++) {
        ULONG value = READ_REGISTER_ULONG((PULONG)(d->Dispcc + branches[i]));
        if (value == MAXULONG) return STATUS_NOT_SUPPORTED;
        if (!(value & 1u)) {
            WRITE_REGISTER_ULONG((PULONG)(d->Dispcc + branches[i]), value | 1u);
            d->ClockAdded |= 2u << i;
        }
        status = GpuPoll(d->Dispcc, branches[i], 0x80000000u, 0u, 2000u);
        if (!NT_SUCCESS(status)) return status;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS ReleaseClocks(QCDX_DPU *d) {
    static const ULONG branches[] = {0x80B0u, 0x8010u, 0x8030u};
    if (d->Dispcc) {
        for (LONG i = RTL_NUMBER_OF(branches) - 1; i >= 0; i--) {
            if (d->ClockAdded & (2u << i)) {
                PULONG reg = (PULONG)(d->Dispcc + branches[i]);
                ULONG value = READ_REGISTER_ULONG(reg);
                if (value == MAXULONG) return STATUS_IO_DEVICE_ERROR;
                WRITE_REGISTER_ULONG(reg, value & ~1u);
                KeMemoryBarrier();
                value = READ_REGISTER_ULONG(reg);
                if (value == MAXULONG || (value & 1u)) return STATUS_IO_DEVICE_ERROR;
                d->ClockAdded &= ~(2u << i);
            }
        }
        MmUnmapIoSpace(d->Dispcc, 0x20000);
        d->Dispcc = NULL;
    }
    if (d->Gcc) {
        if (d->ClockAdded & 1u) {
            PULONG reg = (PULONG)(d->Gcc + 0x27004u);
            ULONG value = READ_REGISTER_ULONG(reg);
            if (value == MAXULONG) return STATUS_IO_DEVICE_ERROR;
            WRITE_REGISTER_ULONG(reg, value & ~1u);
            KeMemoryBarrier();
            value = READ_REGISTER_ULONG(reg);
            if (value == MAXULONG || (value & 1u)) return STATUS_IO_DEVICE_ERROR;
            d->ClockAdded &= ~1u;
        }
        MmUnmapIoSpace(d->Gcc, 0x30000);
        d->Gcc = NULL;
    }
    return STATUS_SUCCESS;
}

#define DPU_CTL_STAGE0_LM_FLUSH_MASK ((1u << 0) | (1u << 1) | (1u << 6) | (1u << 7) | (1u << 17))
#define DPU_CTL_OVERLAY_FLUSH_MASK   ((1u << 2) | (1u << 18) | (1u << 6) | (1u << 7) | (1u << 17))
#define DPU_CTL_OVERLAY_ACTIVE_MASK  ((1u << 18) | (1u << 19))
#define DPU_CTL_DMA_MPO_ACTIVE_MASK  ((1u << 0) | (1u << 1) | (1u << 2) | (1u << 3))
#define DPU_CTL_CURSOR_FLUSH_MASK    ((1u << 13) | (1u << 14) | (1u << 6) | (1u << 7) | (1u << 17))
#define DPU_CTL_CURSOR_ACTIVE_MASK   ((1u << 4) | (1u << 5))
#define DPU_LM_CURSOR_STAGE          6u
#define DPU_LM_CURSOR_OFF            (0x40u + DPU_LM_CURSOR_STAGE * 0x30u) /* 0x160: above MPO0..3 & UEFI Stage 5 */

static BOOLEAN IsNv12OverlayFormat(ULONG fmt) {
    return (fmt == 103u || fmt == 0x3231564Eu);
}

static BOOLEAN IsP010OverlayFormat(ULONG fmt) {
    return (fmt == 104u || fmt == 0x30313050u);
}

static BOOLEAN IsSemiPlanarYuvFormat(ULONG fmt) {
    return IsNv12OverlayFormat(fmt) || IsP010OverlayFormat(fmt);
}

static BOOLEAN IsYuy2OverlayFormat(ULONG fmt) {
    return (fmt == 107u || fmt == D3DDDIFMT_YUY2);
}

static BOOLEAN IsFp16Format(ULONG fmt) {
    return (fmt == 10u || fmt == D3DDDIFMT_A16B16G16R16F);
}

static VOID SyncCtlActivePipes(QCDX_DPU *d) {
    if (!d) return;
    const ULONG dynMask = ((1u << 16) | (1u << 17) | DPU_CTL_OVERLAY_ACTIVE_MASK |
                           DPU_CTL_DMA_MPO_ACTIVE_MASK | DPU_CTL_CURSOR_ACTIVE_MASK);
    ULONG activeBits = d->ActiveMpoBits | d->ActiveCursorBits;
    for (ULONG i = 0; i < d->CtlCount; i++) {
        DpuWrite(d, d->Ctls[i].Base + 0x12Cu, (d->OrigCtlActive[i] & ~dynMask) | activeBits);
        if (d->OrigCtlFetchActive[i] != 0u) {
            DpuWrite(d, d->Ctls[i].Base + 0x0FCu, (d->OrigCtlFetchActive[i] & ~dynMask) | activeBits);
        }
    }
}

static VOID ProgramPipeFp16ToPq(QCDX_DPU *d, ULONG base, BOOLEAN enable, ULONG colorSpace, BOOLEAN unmult) {
    if (!d || d->Platform.HwVersion != 0xC0000000u) return;
    /*
     * SM8750 DPU 12.0 dedicated SSPP_FP16 block (base + 0x200..+0x228, v1.0 0x00010000;
     * verified against CodeLinaro pakala sun-sde-common.dtsi, sde_hw_color_proc_v4.c,
     * drm_plane.cpp kFP16CscSrgb2Bt2020 / kFP16CscTypeUnity, and hw_device_drm.cpp):
     *   - Always keep SSPP_UCSC (+0x700) disabled (0) on FP16 pipes.
     *   - HDR active (BT.2020 PQ DSPP): Rec.709 linear scRGB (1.0=80 nits, 125.0=10000 nits)
     *     -> Rec.2020 CSC matrix + post-clamp [0.0, 125.0] (0x57D0) + FP16_GC_MODE_PQ (0x34).
     *   - SDR active (ACM/WCG FP16 desktop): Unity CSC + post-clamp [0.0, 1.0] (0x3C00)
     *     + FP16_GC_MODE_SRGB (0x14).
     *   - Overlay premultiplied alpha: set BIT(0) FP16_UNMULT and pair with LM Coverage blend.
     */
    DpuWrite(d, base + 0x700u, 0u);
    if (enable && (colorSpace == 0u || colorSpace == (ULONG)D3DDDI_COLOR_SPACE_RGB_FULL_G10_NONE_P709)) {
        BOOLEAN hdrMode = (d->Adapter && d->Adapter->HdrActive) ? TRUE : FALSE;
        if (hdrMode) {
            DpuWrite(d, base + 0x204u, 0x35453905u); /* R: 0.6274, 0.3293 */
            DpuWrite(d, base + 0x208u, 0x00002988u); /* R: 0.0433, 0.0    */
            DpuWrite(d, base + 0x20Cu, 0x3B582C6Du); /* G: 0.0691, 0.9195 */
            DpuWrite(d, base + 0x210u, 0x000021D8u); /* G: 0.0114, 0.0    */
            DpuWrite(d, base + 0x214u, 0x2DA32434u); /* B: 0.0164, 0.0880 */
            DpuWrite(d, base + 0x218u, 0x00003B2Au); /* B: 0.8956, 0.0    */
            DpuWrite(d, base + 0x21Cu, 0x5A7DD527u); /* Pre-clamp R       */
            DpuWrite(d, base + 0x220u, 0x586DCC26u); /* Pre-clamp G       */
            DpuWrite(d, base + 0x224u, 0x585DCB6Cu); /* Pre-clamp B       */
            DpuWrite(d, base + 0x228u, 0x57D00000u); /* Post-clamp [0, 125.0] */
            DpuWrite(d, base + 0x200u, (1u << 2) | (1u << 4) | (1u << 5) | (unmult ? 1u : 0u));
        } else {
            DpuWrite(d, base + 0x204u, 0x00003C00u); /* Unity R: 1.0, 0.0 */
            DpuWrite(d, base + 0x208u, 0x00000000u);
            DpuWrite(d, base + 0x20Cu, 0x3C000000u); /* Unity G: 0.0, 1.0 */
            DpuWrite(d, base + 0x210u, 0x00000000u);
            DpuWrite(d, base + 0x214u, 0x00000000u);
            DpuWrite(d, base + 0x218u, 0x00003C00u); /* Unity B: 1.0      */
            DpuWrite(d, base + 0x21Cu, 0x7FFFFFFFu);
            DpuWrite(d, base + 0x220u, 0x7FFFFFFFu);
            DpuWrite(d, base + 0x224u, 0x7FFFFFFFu);
            DpuWrite(d, base + 0x228u, 0x3C000000u); /* Post-clamp [0, 1.0] */
            DpuWrite(d, base + 0x200u, (1u << 2) | (1u << 4) | (unmult ? 1u : 0u));
        }
        return;
    }
    DpuWrite(d, base + 0x200u, 0u);
}

static VOID UnstageAllMpoHardware(QCDX_DPU *d, BOOLEAN restoreOrig) {
    if (!d) return;
    static const ULONG lmBases[2] = {0x44000u, 0x45000u};
    for (ULONG m = 0; m < 2u; m++) {
        if (!(d->ActiveMixers & (1u << m))) continue;
        for (ULONG s = 1u; s < QCDX_MAX_MPO_PLANES; s++) {
            ULONG off = 0x40u + s * 0x30u;
            DpuWrite(d, lmBases[m] + off + 0x00u, d->OrigLmAllOp[m][s]);
            DpuWrite(d, lmBases[m] + off + 0x04u, restoreOrig ? d->OrigLmAllSel[m][s] : 0x0000C0C0u);
            DpuWrite(d, lmBases[m] + off + 0x08u, d->OrigLmAllConst[m][s]);
        }
    }
    d->ActiveMpoBits &= ((1u << 16) | (1u << 17));
    SyncCtlActivePipes(d);
    if (d->OverlayPipesValid && (restoreOrig || d->ActivePairFp16[1])) {
        for (ULONG m = 0; m < 2u; m++) {
            ULONG base = PipeDescriptions[2u + m].Base;
            if (restoreOrig) {
                DpuWrite(d, base + 0x50u, 0u);
                DpuWrite(d, base + 0xA04u, 0u);
                DpuWrite(d, base + 0x1A00u, 0u);
            }
            if (d->ActivePairFp16[1]) {
                ProgramPipeFp16ToPq(d, base, FALSE, 0u, FALSE);
            }
        }
        d->ActivePairFp16[1] = FALSE;
    }
    if (d->DmaMpoPipesValid) {
        for (ULONG pair = 2u; pair < 4u; pair++) {
            if (d->ActivePairFp16[pair]) {
                for (ULONG m = 0; m < 2u; m++) {
                    ProgramPipeFp16ToPq(d, PipeDescriptions[pair * 2u + m].Base, FALSE, 0u, FALSE);
                }
                d->ActivePairFp16[pair] = FALSE;
            }
        }
    }
    d->ActiveMpoStages = 1u;
}

static VOID UnstageCursorHardware(QCDX_DPU *d, BOOLEAN restoreOrig) {
    if (!d || !d->CursorPipesValid) return;
    static const ULONG lmBases[2] = {0x44000u, 0x45000u};
    for (ULONG m = 0; m < 2u; m++) {
        if (!(d->ActiveMixers & (1u << m))) continue;
        DpuWrite(d, lmBases[m] + DPU_LM_CURSOR_OFF + 0x00u, d->OrigLmAllOp[m][DPU_LM_CURSOR_STAGE]);
        DpuWrite(d, lmBases[m] + DPU_LM_CURSOR_OFF + 0x04u,
                 restoreOrig ? d->OrigLmAllSel[m][DPU_LM_CURSOR_STAGE] : 0x0000C0C0u);
        DpuWrite(d, lmBases[m] + DPU_LM_CURSOR_OFF + 0x08u, d->OrigLmAllConst[m][DPU_LM_CURSOR_STAGE]);
    }
    d->ActiveCursorBits = 0u;
    SyncCtlActivePipes(d);
}

static VOID ClearAllLmBlendStages(QCDX_DPU *d) {
    static const ULONG lmBases[2] = {0x44000u, 0x45000u};
    for (ULONG m = 0; m < 2u; m++) {
        if (!(d->ActiveMixers & (1u << m))) continue;
        DpuWrite(d, lmBases[m] + 0x14u, 0x0000C0C0u); /* LM_BG_SRC_SEL_V12 = border */
        DpuWrite(d, lmBases[m] + 0x1Cu, 0u);
        DpuWrite(d, lmBases[m] + 0x20u, 0u);
        for (ULONG s = 0; s < 11u; s++) {
            if (s == DPU_LM_CURSOR_STAGE && d->ActiveHasCursor) continue;
            ULONG off = 0x40u + s * 0x30u;
            DpuWrite(d, lmBases[m] + off + 0x04u, 0x0000C0C0u);
            DpuWrite(d, lmBases[m] + off + 0x00u, 0x00000100u);
            DpuWrite(d, lmBases[m] + off + 0x08u, 0u);
        }
    }
    d->ActiveLmBgCleared = TRUE;
    d->MpoNeedsLmFlush = TRUE;
}

static VOID RestoreStage0LmAndPipes(QCDX_DPU *d) {
    static const ULONG lmBases[2] = {0x44000u, 0x45000u};
    static const ULONG swPixExtOffs[9] = {
        0x100u, 0x104u, 0x108u, 0x110u, 0x114u, 0x118u, 0x120u, 0x124u, 0x128u
    };
    for (ULONG i = 0; i < d->PipeCount; i++) {
        const QCDX_DPU_PIPE *p = &d->Pipes[i];
        DpuWrite(d, p->Base + 0x00u, p->OrigSrcSize);
        DpuWrite(d, p->Base + 0x0Cu, p->OrigOutSize);
        DpuWrite(d, p->Base + 0x10u, p->OrigOutXy);
        DpuWrite(d, p->Base + 0x18u, 0u);
        for (ULONG k = 0; k < 9u; k++) {
            DpuWrite(d, p->Base + swPixExtOffs[k], p->OrigSwPixExt[k]);
        }
        if (d->OrigPipeCdp && d->OrigPipeCdp != MAXULONG) {
            DpuWrite(d, p->Base + 0x134u, d->OrigPipeCdp);
        }
        DpuWrite(d, p->Base + 0x50u, 0u); /* Clear SSPP_PRE_DOWN_SCALE */
        DpuWrite(d, p->Base + 0xA04u, p->OrigScalerOp);
        DpuWrite(d, p->Base + 0x1A00u, 0u);
    }
    for (ULONG m = 0; m < 2u; m++) {
        if (!(d->ActiveMixers & (1u << m))) continue;
        DpuWrite(d, lmBases[m] + 0x14u, d->OrigLmBgSel[m]);
        DpuWrite(d, lmBases[m] + 0x1Cu, d->OrigLmBorder0[m]);
        DpuWrite(d, lmBases[m] + 0x20u, d->OrigLmBorder1[m]);
        for (ULONG s = 0; s < 11u; s++) {
            if (s == DPU_LM_CURSOR_STAGE && d->ActiveHasCursor) continue;
            ULONG off = 0x40u + s * 0x30u;
            DpuWrite(d, lmBases[m] + off + 0x00u, d->OrigLmAllOp[m][s]);
            DpuWrite(d, lmBases[m] + off + 0x04u, d->OrigLmAllSel[m][s]);
            DpuWrite(d, lmBases[m] + off + 0x08u, d->OrigLmAllConst[m][s]);
        }
    }
    d->ActiveMpoBits = d->CtlCount ? (d->OrigCtlActive[0] & ((1u << 16) | (1u << 17))) : ((1u << 16) | (1u << 17));
    SyncCtlActivePipes(d);
    d->ActiveStage0Custom = FALSE;
    d->ActiveLmBgCleared = FALSE;
    d->ActiveMpoStages = 1u;
    d->MpoNeedsLmFlush = TRUE;
}

static ULONG ActivePipeBitsToFlushMask(ULONG activeBits) {
    ULONG f = 0u;
    if (activeBits & (1u << 16)) f |= (1u << 0);  /* VIG0 */
    if (activeBits & (1u << 17)) f |= (1u << 1);  /* VIG1 */
    if (activeBits & (1u << 18)) f |= (1u << 2);  /* VIG2 */
    if (activeBits & (1u << 19)) f |= (1u << 18); /* VIG3 */
    if (activeBits & (1u << 0))  f |= (1u << 11); /* DMA0 */
    if (activeBits & (1u << 1))  f |= (1u << 12); /* DMA1 */
    if (activeBits & (1u << 2))  f |= (1u << 24); /* DMA2 */
    if (activeBits & (1u << 3))  f |= (1u << 25); /* DMA3 */
    if (activeBits & (1u << 4))  f |= (1u << 13); /* DMA4 */
    if (activeBits & (1u << 5))  f |= (1u << 14); /* DMA5 */
    return f;
}

static ULONG LmCtlFlushMask(const QCDX_DPU *d) {
    ULONG f = (1u << 17); /* CTL_FLUSH_MASK_CTL */
    if (d->ActiveMixers & 1u) f |= (1u << 6); /* LM0 */
    if (d->ActiveMixers & 2u) f |= (1u << 7); /* LM1 */
    return f;
}

static VOID FlushCtls(QCDX_DPU *d) {
    KeMemoryBarrier();
    ULONG activePipeFlush = ActivePipeBitsToFlushMask(d->ActiveMpoBits | d->ActiveCursorBits);
    ULONG lmFlush = (d->MpoNeedsLmFlush || d->CursorNeedsFlush) ? LmCtlFlushMask(d) : 0u;
    for (ULONG i = 0; i < d->CtlCount; i++) {
        ULONG mask = (activePipeFlush ? activePipeFlush : d->Ctls[i].Mask) | lmFlush;
        d->LastFlushMask[i] = mask;
        DpuWrite(d, d->Ctls[i].Base + 0x18u, mask);
    }
    if (!d->AutoRefresh) {
        for (ULONG i = 0; i < d->CtlCount; i++) {
            DpuWrite(d, d->Ctls[i].Base + 0x1Cu, 1u);
        }
    }
}

static BOOLEAN FlushComplete(QCDX_DPU *d) {
    for (ULONG i = 0; i < d->CtlCount; i++) {
        ULONG waitMask = d->LastFlushMask[i] ? d->LastFlushMask[i] : d->Ctls[i].Mask;
        if (DpuRead(d, d->Ctls[i].Base + 0x18u) & waitMask) return FALSE;
    }
    return TRUE;
}

static VOID RestoreTxGate(QCDX_DPU *d) {
    if (!d->TxGated) return;
    DpuWrite(d, d->Intf + 0x2B4u, d->TxAuto);
    DpuWrite(d, d->Intf + 0x288u, d->TxSync);
    KeMemoryBarrier();
    d->TxGated = FALSE;
}

static VOID ProgramInheritedGopPipes(QCDX_DPU *d) {
    if (d->ActiveMpoStages > 1u || d->MpoNeedsLmFlush) {
        UnstageAllMpoHardware(d, TRUE);
        d->MpoNeedsLmFlush = TRUE;
    }
    if (d->ActiveStage0Custom || d->ActiveLmBgCleared) {
        RestoreStage0LmAndPipes(d);
    }
    for (ULONG i = 0; i < d->PipeCount; i++) {
        const QCDX_DPU_PIPE *p = &d->Pipes[i];
        DpuWrite(d, p->Base + 0x00u, p->OrigSrcSize);
        DpuWrite(d, p->Base + 0x04u, p->OrigImgSize);
        DpuWrite(d, p->Base + 0x08u, p->OrigSrcXy);
        DpuWrite(d, p->Base + 0x0Cu, p->OrigOutSize);
        DpuWrite(d, p->Base + 0x10u, p->OrigOutXy);
        DpuWrite(d, p->Base + 0x14u, p->OrigAddr0);
        DpuWrite(d, p->Base + 0x18u, 0u);
        DpuWrite(d, p->Base + 0x1Cu, p->OrigAddr2);
        DpuWrite(d, p->Base + 0x24u, p->OrigStride0);
        DpuWrite(d, p->Base + 0x28u, p->OrigStride1);
        DpuWrite(d, p->Base + 0x30u, p->OrigFormat);
        DpuWrite(d, p->Base + 0x34u, p->OrigUnpack);
        DpuWrite(d, p->Base + 0x38u, p->OrigOpMode);
        DpuWrite(d, p->Base + 0x44u, p->OrigUbwcStatic44);
        DpuWrite(d, p->Base + 0x48u, p->OrigFetchConfig48);
        if (d->ActivePairFp16[0]) {
            ProgramPipeFp16ToPq(d, p->Base, FALSE, 0u, FALSE);
        }
    }
    d->ActivePairFp16[0] = FALSE;
    if (d->ActiveHasCursor || d->CursorNeedsFlush) {
        UnstageCursorHardware(d, TRUE);
        d->CursorNeedsFlush = TRUE;
    }
    d->ActiveMpoStages = 1u;
    d->ActiveHasCursor = FALSE;
    d->ActiveIsGop = TRUE;
    d->ActiveIsTiled = FALSE;
    d->ActiveIsUbwc = FALSE;
}

static ULONG ComputeUbwcUnpack(ULONG qctFormat, ULONG inheritedUnpack) {
    /*
     * Verified against SM8750 qcdxkm8750.sys (0x1401670c0..0x140167104 + 0x1400f7530):
     * On DPU 12.0 (UBWC_VER == 2 / UBWC 5.0), the UBWC unpack converter swaps byte 0 and
     * byte 2 for B8G8R8A8/B8G8R8X8 (0x03020001 -> 0x03010002), while R8G8B8A8 / R10G10B10A2
     * / R16G16B16A16_FLOAT also use 0x03010002.
     */
    UNREFERENCED_PARAMETER(qctFormat);
    UNREFERENCED_PARAMETER(inheritedUnpack);
    return 0x03010002u;
}

static ULONG ComputeLinearUnpack(ULONG qctFormat, ULONG inheritedUnpack) {
    switch (qctFormat) {
    case 28u:
    case 29u:
    case 24u:
    case 10u:
    case D3DDDIFMT_A8B8G8R8:
    case D3DDDIFMT_X8B8G8R8:
    case D3DDDIFMT_A2B10G10R10:
    case D3DDDIFMT_A16B16G16R16F:
        /* Verified against qcdxkm8480.sys 0x140584010 idx 9..11 & sde_formats.c ABGR16161616F: 0x03010002 */
        return (inheritedUnpack & 0xFC000000u) | 0x03010002u;
    default:
        return inheritedUnpack;
    }
}

static ULONG ComputeSrcFormat(ULONG qctFormat, ULONG inheritedFormat, BOOLEAN isTiled) {
    /*
     * Verified against qcdxkm8480.sys 0x1401840b8 + 0x140485d80 & sde_hw_sspp.c:
     *   - 8888 formats: 0x000237FF
     *   - 10-10-10-2 formats: 0x000277FF
     *   - FP16 R16G16B16A16_FLOAT: 0x000337FF (COLOR_16BIT=3, BIT(16)|BIT(10)|BIT(9))
     *   - Adreno Macrotile (both compressed UBWC and uncompressed Macrotile):
     *     FRAME_FORMAT [31:30] = 2 (0x80000000) + UNPACK_TIGHT (bit 17 = 0x20000)
     */
    if (IsFp16Format(qctFormat)) {
        return isTiled ? 0x800337FFu : 0x000337FFu;
    }
    ULONG fmt = inheritedFormat & ~0xC0008000u;
    if (qctFormat == 24u || qctFormat == D3DDDIFMT_A2B10G10R10 || qctFormat == D3DDDIFMT_A2R10G10B10) {
        fmt = (fmt & ~0x00007FFFu) | 0x000077FFu;
    }
    if (isTiled) {
        fmt |= 0x80020000u;
    }
    return fmt;
}

static ULONG ComputeDpu12UbwcStatic(ULONG qctFormat, ULONG origUbwcStatic44) {
    /*
     * SM8750 (Snapdragon 8 Elite / Adreno 830 / DPU 12.0, UBWC 5.0, highest_bank_bit = 16):
     * Verified against Xiaomi 15 UEFI inherited SSPP_UBWC_STATIC_CTRL (+0x44 = 0xC0000101)
     * and upstream Linux dpu_hw_sspp.c (UBWC_5_0):
     *   - Preserve hardware-configured low [28:0] HBB/swizzle bits (0x00000101).
     *   - YUV (NV12 UBWC): [31:29] = 0 (do NOT set BIT(30)/BIT(31)).
     *   - 10-bit RGB / FP16: [31:29] = 2 (BIT(30) = 0x40000000).
     *   - 8-bit RGB: [31:29] = 6 (BIT(31)|BIT(30) = 0xC0000000).
     */
    ULONG lowBits = (origUbwcStatic44 && origUbwcStatic44 != MAXULONG)
                    ? (origUbwcStatic44 & 0x1FFFFFFFu)
                    : 0x00000101u;
    if (IsNv12OverlayFormat(qctFormat) || IsP010OverlayFormat(qctFormat) || IsYuy2OverlayFormat(qctFormat)) {
        return lowBits;
    }
    if (qctFormat == 24u || qctFormat == D3DDDIFMT_A2B10G10R10 || qctFormat == D3DDDIFMT_A2R10G10B10 ||
        IsFp16Format(qctFormat)) {
        return lowBits | 0x40000000u;
    }
    return lowBits | 0xC0000000u;
}

static BOOLEAN ProgramGamutLutDma(QCDX_DPU *d, const QCDX_DPU_COLOR *c, PULONG outTrace) {
    if (outTrace) *outTrace = 0u;
    if (!d || !d->RegDma || !d->LutDmaVa || !d->LutDmaPa || d->LutDmaPa > MAXULONG ||
        !d->CtlCount || !c) {
        return FALSE;
    }

    /*
     * Verified against Xiaomi 15 SM8750 DT (qcom,sde-reg-dma-version=0x30000,
     * regdma_phys=0x0AF80000 size 0x7000, clk-ctrl=0x2bc bit 20), Xiaomi 15 Android
     * msm_drm.ko (init_v3, kick_off_v1, write_decode_sel, write_block_lut_reg,
     * reg_dmav2_setup_dspp_3d_gamutv43), and SM8750 qcdxkm8750.sys (0x1400f8180..0x1400f87dc):
     *   - GAMUT v4.3 (0x00040003) loads its 17x17x17 12-bit 3D LUT via REG_DMA v3.0
     *     BLOCK_LUT_WRITE (op=6, header 0x60000001 / 0x000604CD, 4916 x 3 x uint16 << 4).
     *   - DECODE_SEL (0x18180114) broadcasts simultaneously to DSPP0 (BIT17) and DSPP1 (BIT18).
     *   - Unsecure MDSS/REG_DMA shares SMMU SID 0x800/0x802 (identity/bypass on UEFI).
     */
    if (!d->RegDmaClkForced) {
        ULONG clk = DpuRead(d, 0x2BCu);
        if (clk != MAXULONG && !(clk & (1u << 20))) {
            d->RegDmaClkOrig = clk;
            DpuWrite(d, 0x2BCu, clk | (1u << 20));
            KeMemoryBarrier();
            d->RegDmaClkForced = TRUE;
        }
    }
    if (!d->RegDmaInited) {
        WRITE_REGISTER_ULONG((PULONG)(d->RegDma + 0x0004u), 1u);
        WRITE_REGISTER_ULONG((PULONG)(d->RegDma + 0x0804u), 1u);
        WRITE_REGISTER_ULONG((PULONG)(d->RegDma + 0x0118u), 0x07070909u);
        WRITE_REGISTER_ULONG((PULONG)(d->RegDma + 0x0918u), 0x0F0F0000u);
        KeMemoryBarrier();
        d->RegDmaInited = TRUE;
    }

    ULONG dsppMask = 0u;
    if (d->ActiveMixers & 1u) dsppMask |= (1u << 17); /* DSPP_0 = 0x00020000 */
    if (d->ActiveMixers & 2u) dsppMask |= (1u << 18); /* DSPP_1 = 0x00040000 */
    if (!dsppMask) return FALSE;

    ULONG *cmd = (ULONG *)d->LutDmaVa;
    cmd[0] = 0x18180114u; /* REG_DMA v3.0 DECODE_SEL */
    cmd[1] = dsppMask;
    cmd[2] = 0x60000001u; /* BLOCK_LUT_WRITE opcode=6, write=1 */
    cmd[3] = 0x000604CDu; /* tbl_id=6 (3D GAMUT), 1229 entries x 4 banks = 4916 entries */

    USHORT *lut16 = (USHORT *)&cmd[4];
    for (ULONG i = 0; i < DADA_LUT3D_ENTRIES; i++) {
        lut16[i * 3u + 0u] = (USHORT)((c->GamutLower[i] & 0xFFFu) << 4);        /* out.R << 4 */
        lut16[i * 3u + 1u] = (USHORT)(((c->GamutUpper[i] >> 16) & 0xFFFu) << 4); /* out.G << 4 */
        lut16[i * 3u + 2u] = (USHORT)((c->GamutUpper[i] & 0xFFFu) << 4);         /* out.B << 4 */
    }
    for (ULONG i = DADA_LUT3D_ENTRIES; i < 4916u; i++) {
        lut16[i * 3u + 0u] = 0u;
        lut16[i * 3u + 1u] = 0u;
        lut16[i * 3u + 2u] = 0u;
    }

    ULONG off = 4u + (4916u * 3u) / 2u; /* 7378 DWORDs */
    /* Match write_block_lut_reg (msm_drm.ko 0x11f48c): 3 zero NOP DWORDs after LUT payload */
    cmd[off++] = 0u;
    cmd[off++] = 0u;
    cmd[off++] = 0u;
    /* SINGLE_REG_WRITE to DSPP + 0x1000 (GAMUT_OP_MODE = 1) */
    cmd[off++] = 0x10001000u;
    cmd[off++] = 1u;
    /* Total = 7383 DWORDs = 29,532 bytes (< 32 KiB) */

    ULONG ctlBase = d->Ctls[0].Base;
    ULONG ctlIdx = (ctlBase >= 0x15000u) ? ((ctlBase - 0x15000u) / 0x1000u) : 0u;
    if (ctlIdx >= 6u) ctlIdx = 0u;
    ULONG qBase = 0x1000u + ctlIdx * 0x1000u;
    ULONG intrStatusOff = qBase + 0x44u;
    ULONG intrClearOff = qBase + 0x48u;
    ULONG resetOff = qBase + 0x54u;

    KeMemoryBarrier();
    WRITE_REGISTER_ULONG((PULONG)(d->RegDma + qBase + 0x00u), (ULONG)d->LutDmaPa);
    WRITE_REGISTER_ULONG((PULONG)(d->RegDma + qBase + 0x04u), 0x01400000u | (off & 0x3FFFu));
    KeMemoryBarrier();
    WRITE_REGISTER_ULONG((PULONG)(d->RegDma + intrClearOff), 0x8u);
    KeMemoryBarrier();
    DpuWrite(d, ctlBase + 0xD4u, 1u);
    KeMemoryBarrier();

    ULONG st = 0u;
    BOOLEAN done = FALSE;
    for (ULONG iter = 0; iter < 200u; iter++) {
        st = READ_REGISTER_ULONG((PULONG)(d->RegDma + intrStatusOff));
        if (st != MAXULONG && (st & 0x8u)) {
            done = TRUE;
            break;
        }
        KeStallExecutionProcessor(10);
    }

    if (done) {
        WRITE_REGISTER_ULONG((PULONG)(d->RegDma + intrClearOff), 0x8u);
        KeMemoryBarrier();
        if (outTrace) *outTrace = 0x00010000u | (st & 0xFFFFu);
        return TRUE;
    }

    /* Reset queue cleanly before falling back to AHB */
    ULONG errSt = READ_REGISTER_ULONG((PULONG)(d->RegDma + 0x001Cu));
    WRITE_REGISTER_ULONG((PULONG)(d->RegDma + resetOff), 1u);
    KeMemoryBarrier();
    KeStallExecutionProcessor(10);
    WRITE_REGISTER_ULONG((PULONG)(d->RegDma + resetOff), 0u);
    KeMemoryBarrier();
    if (outTrace) *outTrace = 0x80000000u | ((errSt & 0x7FFFu) << 16) | (st & 0xFFFFu);
    return FALSE;
}

static VOID ProgramDsppColorHardware(QCDX_DPU *d, const QCDX_DPU_COLOR *c, BOOLEAN disableAll) {
    if (!d || !d->Registers || d->Platform.HwVersion != 0xC0000000u || !d->ActiveMixers) {
        return;
    }
    /*
     * SM8750 DPU 12.0 DSPP / PingPong hardware offsets (verified against Xiaomi 15
     * Android DT, msm_drm.ko, libsdm-color.so, and SM8750 qcdxkm8750.sys):
     *   DSPP_0 = 0x54000, DSPP_1 = 0x56000 (step 0x2000)
     *     GAMUT = dspp + 0x1000 (v4.3 0x00040003: LUTDMA op=6 primary, AHB fallback;
     *             OP_MODE=+0x00, TABLE_SEL=+0x04, LOWER_COLOR=+0x08 C0/R,
     *             UPPER_COLOR=+0x0C (C2/G<<16)|C1/B; 4 banks: 1229,1228,1228,1228 = 4913)
     *     PCC   = dspp + 0x1700 (v6.0: EN=+0x00, C=+0x04/+0x08/+0x0C,
     *             R_in col=+0x10(R_r)/+0x14(G_r)/+0x18(B_r),
     *             G_in col=+0x1C(R_g)/+0x20(G_g)/+0x24(B_g),
     *             B_in col=+0x28(R_b)/+0x2C(G_b)/+0x30(B_b),
     *             quadratic/cubic=+0x34..+0x84)
     *     GC    = dspp + 0x17C0 (v2.0: EN=+0x00, C0/G=+0x04/idx+0x08, C1/B=+0x0C/idx+0x10,
     *             C2/R=+0x14/idx+0x18, SWAP=+0x1C; 512 DWORDs = 1024x10-bit packed 2/DWORD)
     *   PP_0    = 0x69000, PP_1 = 0x6A000 (step 0x1000)
     *     DITHER = pp + 0xE0 (EN=+0x00, BITDEPTH=+0x04, MATRIX=+0x08..+0x14)
     *   CTL_DSPP_n_FLUSH(n) = ctl + 0x13C + n*4 (dspp_sub_blk_flush_tbl in Xiaomi 15 msm_drm.ko:
     *     BIT(2)=IGC, BIT(3)=GAMUT, BIT(4)=PCC, BIT(5)=GC)
     *   CTL_FLUSH DSPP_IDX  = BIT(29)
     */
    static const ULONG kBayerRows[4] = { 0x5D7Fu, 0x91B3u, 0x6E4Cu, 0xA280u };
    static const ULONG kGamutBankCounts[4] = { 1229u, 1228u, 1228u, 1228u };
    BOOLEAN gamutEn = (!disableAll && c && c->GamutEnable);
    BOOLEAN pccEn = (!disableAll && c && c->PccEnable);
    BOOLEAN gcEn = (!disableAll && c && c->GcEnable);
    BOOLEAN ditherEn = (!disableAll && c && c->DitherEnable);

    BOOLEAN gamutLoadedViaDma = FALSE;
    ULONG lutDmaTrace = 0u;
    if (gamutEn) {
        gamutLoadedViaDma = ProgramGamutLutDma(d, c, &lutDmaTrace);
    }

    for (ULONG m = 0; m < 2u; m++) {
        if (!(d->ActiveMixers & (1u << m))) continue;
        ULONG dspp = 0x54000u + m * 0x2000u;
        ULONG gamut = dspp + 0x1000u;
        ULONG pcc = dspp + 0x1700u;
        ULONG gc = dspp + 0x17C0u;
        ULONG dither = 0x69000u + m * 0x1000u + 0xE0u;

        if (gamutEn) {
            if (!gamutLoadedViaDma) {
                for (ULONG bank = 0; bank < 4u; bank++) {
                    DpuWrite(d, gamut + 0x04u, 0x1000u << bank);
                    ULONG cnt = kGamutBankCounts[bank];
                    for (ULONG j = 0; j < cnt; j++) {
                        ULONG flatIdx = bank + (j << 2);
                        DpuWrite(d, gamut + 0x0Cu, c->GamutUpper[flatIdx]);
                        DpuWrite(d, gamut + 0x08u, c->GamutLower[flatIdx]);
                    }
                }
                DpuWrite(d, gamut + 0x00u, 1u); /* enable=1, map_en=0, mode=0 (17x17x17) */
            }
        } else {
            DpuWrite(d, gamut + 0x00u, 0u);
        }

        if (pccEn) {
            DpuWrite(d, pcc + 0x04u, 0u);
            DpuWrite(d, pcc + 0x08u, 0u);
            DpuWrite(d, pcc + 0x0Cu, 0u);
            /* Column-major: R_in column (+0x10..+0x18), G_in (+0x1C..+0x24), B_in (+0x28..+0x30) */
            DpuWrite(d, pcc + 0x10u, c->PccM[0]); /* R_out <- R_in */
            DpuWrite(d, pcc + 0x14u, c->PccM[3]); /* G_out <- R_in */
            DpuWrite(d, pcc + 0x18u, c->PccM[6]); /* B_out <- R_in */
            DpuWrite(d, pcc + 0x1Cu, c->PccM[1]); /* R_out <- G_in */
            DpuWrite(d, pcc + 0x20u, c->PccM[4]); /* G_out <- G_in */
            DpuWrite(d, pcc + 0x24u, c->PccM[7]); /* B_out <- G_in */
            DpuWrite(d, pcc + 0x28u, c->PccM[2]); /* R_out <- B_in */
            DpuWrite(d, pcc + 0x2Cu, c->PccM[5]); /* G_out <- B_in */
            DpuWrite(d, pcc + 0x30u, c->PccM[8]); /* B_out <- B_in */
            for (ULONG off = 0x34u; off <= 0x84u; off += 4u) {
                DpuWrite(d, pcc + off, 0u);
            }
            DpuWrite(d, pcc + 0x00u, 1u);
        } else {
            DpuWrite(d, pcc + 0x00u, 0u);
        }

        if (gcEn) {
            DpuWrite(d, gc + 0x08u, 0u);
            DpuWrite(d, gc + 0x10u, 0u);
            DpuWrite(d, gc + 0x18u, 0u);
            for (ULONG i = 0; i < QCDX_DPU_GC_WORDS; i++) {
                DpuWrite(d, gc + 0x04u, c->GcC0[i]);
                DpuWrite(d, gc + 0x0Cu, c->GcC1[i]);
                DpuWrite(d, gc + 0x14u, c->GcC2[i]);
            }
            DpuWrite(d, gc + 0x1Cu, 1u);
            DpuWrite(d, gc + 0x00u, 1u);
        } else {
            DpuWrite(d, gc + 0x00u, 0u);
        }

        if (ditherEn) {
            DpuWrite(d, dither + 0x04u, 0xAAu); /* 8-bit c0/c1/c2/c3 */
            for (ULONG i = 0; i < 4u; i++) {
                DpuWrite(d, dither + 0x08u + i * 4u, kBayerRows[i]);
            }
            DpuWrite(d, dither + 0x00u, 1u);
        } else {
            DpuWrite(d, dither + 0x00u, 0u);
        }
    }

    /* Verified against Xiaomi 15 msm_drm.ko dspp_sub_blk_flush_tbl: BIT(3)=GAMUT, BIT(4)=PCC, BIT(5)=GC */
    ULONG subFlush = (1u << 3) | (1u << 4) | (1u << 5);
    for (ULONG i = 0; i < d->CtlCount; i++) {
        for (ULONG m = 0; m < 2u; m++) {
            if (d->ActiveMixers & (1u << m)) {
                DpuWrite(d, d->Ctls[i].Base + 0x13Cu + m * 4u, subFlush);
            }
        }
    }
    d->LastLutDmaTrace = lutDmaTrace;
    d->LastGamutOpRead = DpuRead(d, 0x55000u);
    d->LastPccOpRead = DpuRead(d, 0x55700u);
    d->LastDsppFlushRead = d->CtlCount ? DpuRead(d, d->Ctls[0].Base + 0x13Cu) : 0u;
    if (d->Adapter) {
        QcdxTraceRecord(d->Adapter, 0xFCu, d->LastLutDmaTrace, d->LastGamutOpRead,
                        d->LastPccOpRead, (NTSTATUS)d->LastDsppFlushRead);
    }
    d->ColorProgrammed = !disableAll;
    d->ColorActive = (gamutEn || pccEn || gcEn || ditherEn);
}

static VOID ComputeOverlayFormatRegs(ULONG fmt, BOOLEAN isTiled, BOOLEAN isUbwc,
                                     PULONG outFmt, PULONG outUnpack,
                                     PBOOLEAN outYuv, PBOOLEAN outAlpha,
                                     PULONG outHsub, PULONG outVsub) {
    ULONG srcFmt = 0x000237FFu;
    ULONG unpack = 0x03020001u;
    BOOLEAN isYuv = FALSE;
    BOOLEAN hasAlpha = TRUE;
    ULONG hsub = 1u, vsub = 1u;

    if (IsNv12OverlayFormat(fmt)) {
        srcFmt = 0x0192923Fu;
        unpack = 0x00000201u;
        isYuv = TRUE;
        hasAlpha = FALSE;
        hsub = 2u;
        vsub = 2u;
    } else if (IsP010OverlayFormat(fmt)) {
        /* P010 10-bit 4:2:0 semi-planar MSB-aligned (sde_formats.c PSEUDO_YUV_FMT_LOOSE + DX) */
        srcFmt = 0x0194D23Fu;
        unpack = 0x00000201u;
        isYuv = TRUE;
        hasAlpha = FALSE;
        hsub = 2u;
        vsub = 2u;
    } else if (IsYuy2OverlayFormat(fmt)) {
        srcFmt = 0x0082B23Fu;
        unpack = 0x02000100u;
        isYuv = TRUE;
        hasAlpha = FALSE;
        hsub = 2u;
        vsub = 1u;
    } else if (IsFp16Format(fmt)) {
        srcFmt = 0x000337FFu;
        unpack = 0x03010002u;
    } else if (fmt == 24u || fmt == D3DDDIFMT_A2B10G10R10 || fmt == D3DDDIFMT_A2R10G10B10) {
        srcFmt = 0x000277FFu;
        unpack = (fmt == D3DDDIFMT_A2R10G10B10) ? 0x03020001u : 0x03010002u;
    } else if (fmt == 28u || fmt == 29u || fmt == D3DDDIFMT_A8B8G8R8) {
        srcFmt = 0x000237FFu;
        unpack = 0x03010002u;
    } else if (fmt == 33u || fmt == D3DDDIFMT_X8B8G8R8) {
        srcFmt = 0x000236FFu;
        unpack = 0x03010002u;
        hasAlpha = FALSE;
    } else if (fmt == 88u || fmt == D3DDDIFMT_X8R8G8B8) {
        srcFmt = 0x000236FFu;
        unpack = 0x03020001u;
        hasAlpha = FALSE;
    }

    if (isTiled) {
        if (!isYuv) {
            srcFmt |= 0x80020000u;
            if (isUbwc) {
                unpack = 0x03010002u;
            }
        } else if (IsNv12OverlayFormat(fmt)) {
            srcFmt |= 0x80020000u; /* UBWC 5.0 NV12: FRAME_FORMAT=2 | UNPACK_TIGHT */
        }
    }

    *outFmt = srcFmt;
    *outUnpack = unpack;
    *outYuv = isYuv;
    *outAlpha = hasAlpha;
    *outHsub = hsub;
    *outVsub = vsub;
}

static VOID ProgramVigCsc10(QCDX_DPU *d, ULONG base, BOOLEAN enable, ULONG colorSpace) {
    if (!enable) {
        DpuWrite(d, base + 0x1A00u, 0u);
        return;
    }
    /*
     * SM8750 DPU 12.0 VIG 10-bit CSC (S4.9 signed 13-bit, 1.0 = 0x200),
     * matching upstream Linux dpu_hw_util.c dpu_csc10_YUV2RGB_* tables:
     *   0 = BT.601L, 1 = BT.601F, 2 = BT.709L, 3 = BT.709F, 4 = BT.2020L, 5 = BT.2020F
     */
    typedef struct {
        ULONG mv01, mv23, mv45, mv67, mv8;
        BOOLEAN fullRange;
    } QCDX_CSC10_TABLE;
    static const QCDX_CSC10_TABLE kCsc[6] = {
        /* 0: BT.601 Limited */
        { 0x00000254u, 0x02540331u, 0x1E601F37u, 0x04090254u, 0x00000000u, FALSE },
        /* 1: BT.601 Full */
        { 0x00000200u, 0x020002CEu, 0x1E921F50u, 0x038B0200u, 0x00000000u, TRUE  },
        /* 2: BT.709 Limited */
        { 0x00000254u, 0x02540396u, 0x1EEF1F93u, 0x043A0254u, 0x00000000u, FALSE },
        /* 3: BT.709 Full */
        { 0x00000200u, 0x02000326u, 0x1F101FA0u, 0x03B60200u, 0x00000000u, TRUE  },
        /* 4: BT.2020 Limited (HDR10 / SDR BT.2020) */
        { 0x00000254u, 0x0254035Bu, 0x1EB31FA0u, 0x04490254u, 0x00000000u, FALSE },
        /* 5: BT.2020 Full */
        { 0x00000200u, 0x020002F3u, 0x1EDB1FADu, 0x03C40200u, 0x00000000u, TRUE  },
    };
    ULONG idx = 2u; /* Default to BT.709 Limited for modern HD/4K video */
    switch (colorSpace) {
    case D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G22_LEFT_P601:
        idx = 0u;
        break;
    case D3DDDI_COLOR_SPACE_YCBCR_FULL_G22_LEFT_P601:
    case D3DDDI_COLOR_SPACE_YCBCR_FULL_G22_NONE_P709_X601:
        idx = 1u;
        break;
    case D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G22_LEFT_P709:
    case D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G24_LEFT_P709:
        idx = 2u;
        break;
    case D3DDDI_COLOR_SPACE_YCBCR_FULL_G22_LEFT_P709:
        idx = 3u;
        break;
    case D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G22_LEFT_P2020:
    case D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G22_TOPLEFT_P2020:
    case D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G2084_LEFT_P2020:
    case D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G2084_TOPLEFT_P2020:
    case D3DDDI_COLOR_SPACE_YCBCR_STUDIO_GHLG_TOPLEFT_P2020:
    case D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G24_LEFT_P2020:
    case D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G24_TOPLEFT_P2020:
        idx = 4u;
        break;
    case D3DDDI_COLOR_SPACE_YCBCR_FULL_G22_LEFT_P2020:
    case D3DDDI_COLOR_SPACE_YCBCR_FULL_GHLG_TOPLEFT_P2020:
        idx = 5u;
        break;
    default:
        idx = 2u;
        break;
    }

    const QCDX_CSC10_TABLE *t = &kCsc[idx];
    DpuWrite(d, base + 0x1A04u, t->mv01);
    DpuWrite(d, base + 0x1A08u, t->mv23);
    DpuWrite(d, base + 0x1A0Cu, t->mv45);
    DpuWrite(d, base + 0x1A10u, t->mv67);
    DpuWrite(d, base + 0x1A14u, t->mv8);
    if (t->fullRange) {
        DpuWrite(d, base + 0x1A18u, 0x000003FFu);
        DpuWrite(d, base + 0x1A1Cu, 0x000003FFu);
        DpuWrite(d, base + 0x1A20u, 0x000003FFu);
        DpuWrite(d, base + 0x1A30u, 0u);          /* pre_bv[0]: 0 */
    } else {
        DpuWrite(d, base + 0x1A18u, 0x004003ACu); /* pre_lv[0..1]: (0x40 << 16) | 0x3ac */
        DpuWrite(d, base + 0x1A1Cu, 0x004003C0u); /* pre_lv[2..3]: (0x40 << 16) | 0x3c0 */
        DpuWrite(d, base + 0x1A20u, 0x004003C0u); /* pre_lv[4..5]: (0x40 << 16) | 0x3c0 */
        DpuWrite(d, base + 0x1A30u, 0x0000FFC0u); /* pre_bv[0]: -64 */
    }
    DpuWrite(d, base + 0x1A24u, 0x000003FFu); /* post_lv[0..1] */
    DpuWrite(d, base + 0x1A28u, 0x000003FFu); /* post_lv[2..3] */
    DpuWrite(d, base + 0x1A2Cu, 0x000003FFu); /* post_lv[4..5] */
    DpuWrite(d, base + 0x1A34u, 0x0000FE00u); /* pre_bv[1]: -512 */
    DpuWrite(d, base + 0x1A38u, 0x0000FE00u); /* pre_bv[2]: -512 */
    DpuWrite(d, base + 0x1A3Cu, 0u);          /* post_bv[0] */
    DpuWrite(d, base + 0x1A40u, 0u);          /* post_bv[1] */
    DpuWrite(d, base + 0x1A44u, 0u);          /* post_bv[2] */
    DpuWrite(d, base + 0x1A00u, 0x00000003u); /* VIG_CSC_10_EN | VIG_CSC_10_SRC_DATAFMT */
}

static VOID ProgramOverlayScaler3(QCDX_DPU *d, ULONG base,
                                  ULONG srcW, ULONG srcH, ULONG dstW, ULONG dstH,
                                  ULONG hsub, ULONG vsub,
                                  BOOLEAN isYuv, BOOLEAN hasAlpha, BOOLEAN isDx,
                                  BOOLEAN rot90, BOOLEAN enable) {
    /*
     * Per SM8750 sde_plane.c (_sde_plane_setup_scaler3):
     *   - SW_PIX_EXT (+0x100..+0x128) ALWAYS uses pre-rotation dimensions (srcW, srcH).
     *   - QSEED3 scaler (+0xA10..+0xA48) uses post-rotation dimensions (swapped when rot90).
     */
    ULONG peSrcSz = (srcH << 16) | srcW;
    ULONG peUvSz = ((srcH / vsub) << 16) | (srcW / hsub);
    DpuWrite(d, base + 0x100u, 0u);
    DpuWrite(d, base + 0x104u, 0u);
    DpuWrite(d, base + 0x108u, peSrcSz);
    DpuWrite(d, base + 0x110u, 0u);
    DpuWrite(d, base + 0x114u, 0u);
    DpuWrite(d, base + 0x118u, peUvSz);
    DpuWrite(d, base + 0x120u, 0u);
    DpuWrite(d, base + 0x124u, 0u);
    DpuWrite(d, base + 0x128u, peSrcSz);

    ULONG baseOp = 0u;
    if (!isDx) {
        baseOp |= (1u << 14); /* Non-DX 8-bit format (dpu_hw_setup_scaler3) */
    }
    if (hasAlpha) {
        baseOp |= (1u << 10) | (1u << 29);
    }
    if (!enable) {
        DpuWrite(d, base + 0xA04u, baseOp);
        return;
    }

    ULONG qSrcW = rot90 ? srcH : srcW;
    ULONG qSrcH = rot90 ? srcW : srcH;
    ULONG qSrcSz = (qSrcH << 16) | qSrcW;
    ULONG qUvSz = ((qSrcH / vsub) << 16) | (qSrcW / hsub);
    ULONG stepYH = (ULONG)(((ULONGLONG)qSrcW << 21) / dstW);
    ULONG stepYV = (ULONG)(((ULONGLONG)qSrcH << 21) / dstH);
    ULONG stepUvH = stepYH / hsub;
    ULONG stepUvV = stepYV / vsub;

    DpuWrite(d, base + 0xA10u, stepYH);
    DpuWrite(d, base + 0xA14u, stepYV);
    DpuWrite(d, base + 0xA18u, stepUvH);
    DpuWrite(d, base + 0xA1Cu, stepUvV);
    DpuWrite(d, base + 0xA20u, 0x02040204u);
    DpuWrite(d, base + 0xA40u, qSrcSz);
    DpuWrite(d, base + 0xA44u, qUvSz);
    DpuWrite(d, base + 0xA48u, (dstH << 16) | dstW);
    DpuWrite(d, base + 0xA90u, 0u);
    DpuWrite(d, base + 0xA94u, 0u);
    DpuWrite(d, base + 0xA98u, 0u);
    DpuWrite(d, base + 0xA9Cu, 0u);

    ULONG scalerOp = baseOp | (1u << 0) | (3u << 16) | (1u << 31);
    if (isYuv) {
        scalerOp |= (1u << 12) | (3u << 24);
    }
    DpuWrite(d, base + 0xA04u, scalerOp);
}

static VOID InitColdSsppPipe(QCDX_DPU *d, ULONG base, BOOLEAN isTiled, BOOLEAN isDma) {
    if (!d) return;
    ULONG danger = (d->OrigPipeDangerLut && d->OrigPipeDangerLut != MAXULONG) ? d->OrigPipeDangerLut : 0x0003FFFFu;
    ULONG safe   = (d->OrigPipeSafeLut   && d->OrigPipeSafeLut   != MAXULONG) ? d->OrigPipeSafeLut   : 0x0000FE00u;
    ULONG qos    = (d->OrigPipeQosCtrl   && d->OrigPipeQosCtrl   != MAXULONG) ? d->OrigPipeQosCtrl   : 0x00000001u;
    ULONG creq0  = (d->OrigPipeCreq0     != MAXULONG) ? d->OrigPipeCreq0 : 0u;
    ULONG creq1  = (d->OrigPipeCreq1     != MAXULONG) ? d->OrigPipeCreq1 : 0u;
    ULONG cdp    = isTiled ? 0x0000000Fu : 0x00000009u; /* PRELOAD_AHEAD_64 | ENABLE (+ UBWC/TILE if tiled) */
    if (!isTiled && d->OrigPipeCdp && d->OrigPipeCdp != MAXULONG) {
        cdp = d->OrigPipeCdp & ~0x6u;
    }
    DpuWrite(d, base + 0x40u, 0u);       /* SSPP_EXCL_REC_CTL */
    DpuWrite(d, base + 0x60u, danger);   /* SSPP_DANGER_LUT */
    DpuWrite(d, base + 0x64u, safe);     /* SSPP_SAFE_LUT */
    DpuWrite(d, base + 0x74u, creq0);    /* SSPP_CREQ_LUT_0 */
    DpuWrite(d, base + 0x78u, creq1);    /* SSPP_CREQ_LUT_1 */
    DpuWrite(d, base + 0x6Cu, qos);      /* SSPP_QOS_CTRL */
    if (!isDma) {
        DpuWrite(d, base + 0xB4u, 0u);   /* SSPP_DECIMATION_CONFIG (VIG only) */
    }
    DpuWrite(d, base + 0x130u, 0u);      /* SSPP_TRAFFIC_SHAPER */
    DpuWrite(d, base + 0x134u, cdp);     /* SSPP_CDP_CNTL */
    DpuWrite(d, base + 0x138u, 0x80000000u); /* Clear SSPP_UBWC_ERROR_STATUS */
    if ((d->OrigVigClkCtrl[0] & 1u) != 0u) {
        DpuWrite(d, base + 0x330u, d->OrigVigClkCtrl[0]); /* SSPP_CLK_CTRL */
    }
}

static ULONG ProgramMpoStagePipes(QCDX_DPU *d, ULONG stageIdx, const QCDX_DPU_STAGE_FLIP *sp) {
    static const ULONG lmBases[2] = {0x44000u, 0x45000u};
    ULONG lmStageOff = 0x40u + stageIdx * 0x30u;
    ULONG pair = (sp->PipePair < 4u) ? (ULONG)sp->PipePair : 0u;
    BOOLEAN isDma = (pair >= 2u);
    ULONG pipeStart = pair * 2u; /* 0=VIG0/1, 2=VIG2/3, 4=DMA0/1, 6=DMA2/3 */
    ULONG fgSelBase = isDma ? ((pair - 2u) * 2u) : (0x40u + pair * 2u); /* DMA0..3=0x00..0x03, VIG0..3=0x40..0x43 */

    ULONG leftW = (d->PipeCount >= 2u && d->Pipes[0].OrigOutSize)
                  ? (d->Pipes[0].OrigOutSize & 0xFFFFu)
                  : (d->Adapter->DisplayInfo.Width / 2u);
    if (!leftW || leftW >= d->Adapter->DisplayInfo.Width) {
        leftW = d->Adapter->DisplayInfo.Width / 2u;
    }

    ULONG dstX0 = sp->DstX;
    ULONG dstX1 = dstX0 + sp->DstWidth;
    BOOLEAN useHalf[2];
    useHalf[0] = (dstX0 < leftW) && ((d->ActiveMixers & 1u) != 0u);
    useHalf[1] = (dstX1 > leftW) && ((d->ActiveMixers & 2u) != 0u);

    ULONG srcFmt = 0u, unpack = 0u, hsub = 1u, vsub = 1u;
    BOOLEAN isYuv = FALSE, hasAlpha = FALSE;
    ComputeOverlayFormatRegs(sp->Format, sp->IsTiled, sp->IsUbwc,
                             &srcFmt, &unpack, &isYuv, &hasAlpha, &hsub, &vsub);
    BOOLEAN isSemiPlanar = !isDma && IsSemiPlanarYuvFormat(sp->Format);
    BOOLEAN isFp16 = IsFp16Format(sp->Format);
    BOOLEAN isDx = isFp16 || IsP010OverlayFormat(sp->Format) ||
                   (sp->Format == 24u || sp->Format == D3DDDIFMT_A2B10G10R10 || sp->Format == D3DDDIFMT_A2R10G10B10);

    ULONG ubwcStatic = ComputeDpu12UbwcStatic(sp->Format,
                                              d->PipeCount ? d->Pipes[0].OrigUbwcStatic44 : 0u);
    ULONG fetchCfg = (d->PipeCount && d->Pipes[0].OrigFetchConfig48 &&
                      d->Pipes[0].OrigFetchConfig48 != MAXULONG)
                     ? d->Pipes[0].OrigFetchConfig48 : 0x00000087u;

    ULONG activeBits = 0u;
    for (ULONG m = 0; m < 2u; m++) {
        if (!(d->ActiveMixers & (1u << m))) continue;
        if (stageIdx == 0u) {
            DpuWrite(d, lmBases[m] + 0x14u, 0x0000C0C0u); /* Clear UEFI BG_SRC_SEL_V12 so VIG0+VIG1 are never double-staged */
            DpuWrite(d, lmBases[m] + 0x1Cu, 0u); /* Black border behind underlay */
            DpuWrite(d, lmBases[m] + 0x20u, 0u);
        }
        if (!useHalf[m]) {
            if (!d->SourceSplit) {
                DpuWrite(d, lmBases[m] + lmStageOff + 0x04u, 0x0000C0C0u);
                DpuWrite(d, lmBases[m] + lmStageOff + 0x00u, d->OrigLmAllOp[m][stageIdx]);
                DpuWrite(d, lmBases[m] + lmStageOff + 0x08u, d->OrigLmAllConst[m][stageIdx]);
            }
            continue;
        }

        ULONG base = PipeDescriptions[pipeStart + m].Base;
        activeBits |= PipeDescriptions[pipeStart + m].Active;

        ULONG hDstX0 = (m == 0u) ? dstX0 : (dstX0 > leftW ? dstX0 : leftW);
        ULONG hDstX1 = (m == 0u) ? (dstX1 < leftW ? dstX1 : leftW) : dstX1;
        ULONG hDstW = hDstX1 - hDstX0;
        ULONG hDstH = sp->DstHeight;
        ULONG outX = d->SourceSplit ? hDstX0 : ((m == 0u) ? hDstX0 : (hDstX0 - leftW));
        ULONG hDstY = sp->DstY;

        ULONG rot = sp->Rotation ? sp->Rotation : (ULONG)D3DDDI_ROTATION_IDENTITY;
        BOOLEAN rot90 = !isDma && (rot == (ULONG)D3DDDI_ROTATION_90);
        BOOLEAN rot180 = (rot == (ULONG)D3DDDI_ROTATION_180);
        BOOLEAN rot270 = !isDma && (rot == (ULONG)D3DDDI_ROTATION_270);
        BOOLEAN rot90or270 = (rot90 || rot270);
        BOOLEAN flipLrUd = (rot180 || rot270);

        ULONG hSrcX = sp->SrcX;
        ULONG hSrcY = sp->SrcY;
        ULONG hSrcW = sp->SrcWidth;
        ULONG hSrcH = sp->SrcHeight;
        if (useHalf[0] && useHalf[1]) {
            if (rot90or270) {
                /* Destination +X maps to Source +Y (270 CW) or Source -Y (90 CW) */
                ULONG splitSrcH = (ULONG)(((ULONGLONG)(leftW - dstX0) * sp->SrcHeight) / sp->DstWidth);
                if (vsub > 1u) splitSrcH &= ~(vsub - 1u);
                if (splitSrcH < vsub) splitSrcH = vsub;
                if (splitSrcH + vsub > sp->SrcHeight && sp->SrcHeight >= vsub * 2u) {
                    splitSrcH = sp->SrcHeight - vsub;
                }
                if (rot270) {
                    if (m == 0u) {
                        hSrcH = (splitSrcH <= sp->SrcHeight) ? splitSrcH : sp->SrcHeight;
                    } else {
                        if (splitSrcH >= sp->SrcHeight) {
                            splitSrcH = (sp->SrcHeight > vsub) ? (sp->SrcHeight - vsub) : 0u;
                        }
                        hSrcY = sp->SrcY + splitSrcH;
                        hSrcH = sp->SrcHeight - splitSrcH;
                    }
                } else {
                    /* 90 CW: m=0 (left dst) reads bottom of src Y; m=1 (right dst) reads top of src Y */
                    if (m == 0u) {
                        hSrcY = sp->SrcY + (sp->SrcHeight - splitSrcH);
                        hSrcH = splitSrcH;
                    } else {
                        hSrcY = sp->SrcY;
                        hSrcH = sp->SrcHeight - splitSrcH;
                    }
                }
            } else {
                ULONG splitSrcOff = (ULONG)(((ULONGLONG)(leftW - dstX0) * sp->SrcWidth) / sp->DstWidth);
                if (hsub > 1u) splitSrcOff &= ~(hsub - 1u);
                if (splitSrcOff < hsub) splitSrcOff = hsub;
                if (splitSrcOff + hsub > sp->SrcWidth && sp->SrcWidth >= hsub * 2u) {
                    splitSrcOff = sp->SrcWidth - hsub;
                }
                if (rot180) {
                    /* 180: m=0 (left dst) reads right of src X; m=1 (right dst) reads left of src X */
                    if (m == 0u) {
                        hSrcX = sp->SrcX + (sp->SrcWidth - splitSrcOff);
                        hSrcW = splitSrcOff;
                    } else {
                        hSrcX = sp->SrcX;
                        hSrcW = sp->SrcWidth - splitSrcOff;
                    }
                } else {
                    if (m == 0u) {
                        hSrcW = (splitSrcOff <= sp->SrcWidth) ? splitSrcOff : sp->SrcWidth;
                    } else {
                        if (splitSrcOff >= sp->SrcWidth) {
                            splitSrcOff = (sp->SrcWidth > hsub) ? (sp->SrcWidth - hsub) : 0u;
                        }
                        hSrcX = sp->SrcX + splitSrcOff;
                        hSrcW = sp->SrcWidth - splitSrcOff;
                    }
                }
            }
        }
        ULONG postSrcW = rot90or270 ? hSrcH : hSrcW;
        ULONG postSrcH = rot90or270 ? hSrcW : hSrcH;
        /* Per SM8750 sde_plane.c (_sde_plane_setup_scaler3): QSEED3 MUST be enabled whenever inline_rotation is set */
        BOOLEAN needScaler = !isDma && (isYuv || rot90or270 || (postSrcW != hDstW) || (postSrcH != hDstH));

        ULONG pipeFmt = srcFmt | (rot90or270 ? (1u << 11) : 0u); /* BIT(11) = ROT90 (VIG only) */
        ULONG opMode = (sp->IsUbwc ? 0x80000001u : 0x80000000u) |
                       (flipLrUd ? ((1u << 13) | (1u << 14)) : 0u); /* FLIP_LR | FLIP_UD */

        if (pair > 0u) {
            InitColdSsppPipe(d, base, sp->IsTiled, isDma);
        } else if (sp->IsTiled) {
            /* Ensure UBWC meta + tile amortize CDP bits are enabled for inline rotation on VIG0/VIG1 */
            DpuWrite(d, base + 0x134u, 0x0000000Fu);
        }

        ULONG srcSz = (hSrcH << 16) | hSrcW;
        ULONG imgSz = sp->IsTiled ? ((sp->SurfaceHeight << 16) | sp->SurfaceWidth) : srcSz;
        ULONG srcXy = sp->IsTiled ? ((hSrcY << 16) | hSrcX) : 0u;
        ULONGLONG addr0 = sp->Physical;
        ULONGLONG addr1 = isSemiPlanar ? sp->Plane1Physical : 0ULL;
        if (!sp->IsTiled) {
            ULONG plane0Bpp = IsNv12OverlayFormat(sp->Format) ? 1u
                            : (IsP010OverlayFormat(sp->Format) || IsYuy2OverlayFormat(sp->Format)) ? 2u
                            : (isFp16 ? 8u : 4u);
            addr0 += (ULONGLONG)hSrcY * sp->Pitch + (ULONGLONG)hSrcX * plane0Bpp;
            if (isSemiPlanar && addr1) {
                ULONG uvBpp = IsP010OverlayFormat(sp->Format) ? 4u : 2u;
                addr1 += (ULONGLONG)(hSrcY / vsub) * sp->Plane1Pitch + (ULONGLONG)(hSrcX / hsub) * uvBpp;
            }
        }

        DpuWrite(d, base + 0x00u, srcSz);
        DpuWrite(d, base + 0x04u, imgSz);
        DpuWrite(d, base + 0x08u, srcXy);
        DpuWrite(d, base + 0x0Cu, (hDstH << 16) | hDstW);
        DpuWrite(d, base + 0x10u, (hDstY << 16) | outX);
        DpuWrite(d, base + 0x14u, (ULONG)addr0);
        DpuWrite(d, base + 0x18u, (ULONG)addr1);
        DpuWrite(d, base + 0x1Cu, sp->IsUbwc ? (ULONG)sp->MetaPhysical : 0u);
        DpuWrite(d, base + 0x20u, (sp->IsUbwc && isSemiPlanar) ? (ULONG)sp->Meta1Physical : 0u);
        DpuWrite(d, base + 0x24u,
                 (sp->Pitch & 0xFFFFu) |
                 (isSemiPlanar ? ((sp->Plane1Pitch & 0xFFFFu) << 16) : 0u));
        DpuWrite(d, base + 0x28u,
                 sp->IsUbwc ? ((sp->MetaPitch & 0xFFFFu) |
                               (isSemiPlanar ? ((sp->Meta1Pitch & 0xFFFFu) << 16) : 0u))
                            : 0u);
        DpuWrite(d, base + 0x48u, fetchCfg);
        DpuWrite(d, base + 0x44u, ubwcStatic);
        DpuWrite(d, base + 0x170u, 0u);
        DpuWrite(d, base + 0x30u, pipeFmt);
        DpuWrite(d, base + 0x34u, unpack);
        DpuWrite(d, base + 0x38u, opMode);
        if (sp->IsUbwc) {
            ULONG prevErr = DpuRead(d, base + 0x138u);
            if (prevErr && prevErr != MAXULONG) {
                InterlockedOr(&d->LatchedUbwcErr, (LONG)prevErr);
            }
            DpuWrite(d, base + 0x138u, 0x80000000u);
        }

        if (!isDma) {
            DpuWrite(d, base + 0x50u, 0u); /* SSPP_PRE_DOWN_SCALE = 0 (VIG only) */
            ProgramVigCsc10(d, base, isYuv, sp->ColorSpace);
            ProgramOverlayScaler3(d, base, hSrcW, hSrcH, hDstW, hDstH, hsub, vsub, isYuv, hasAlpha, isDx, rot90or270, needScaler);
        } else {
            /* DMA pipes have no QSEED3/CSC10; configure 1:1 SW_PIX_EXT directly */
            DpuWrite(d, base + 0x100u, 0u);
            DpuWrite(d, base + 0x104u, 0u);
            DpuWrite(d, base + 0x108u, srcSz);
            DpuWrite(d, base + 0x110u, 0u);
            DpuWrite(d, base + 0x114u, 0u);
            DpuWrite(d, base + 0x118u, srcSz);
            DpuWrite(d, base + 0x120u, 0u);
            DpuWrite(d, base + 0x124u, 0u);
            DpuWrite(d, base + 0x128u, srcSz);
        }
        BOOLEAN fp16Unmult = (isFp16 && stageIdx > 0u && sp->AlphaBlend && hasAlpha) ? TRUE : FALSE;
        if (isFp16 || d->ActivePairFp16[pair]) {
            ProgramPipeFp16ToPq(d, base, isFp16, sp->ColorSpace, fp16Unmult);
        }

        if (!d->SourceSplit) {
            ULONG blendOp = ((stageIdx > 0u && sp->AlphaBlend && hasAlpha)
                             ? (fp16Unmult ? 0x00000602u : 0x00000600u)
                             : 0x00000100u) | 0x40000000u;
            DpuWrite(d, lmBases[m] + lmStageOff + 0x00u, blendOp);
            DpuWrite(d, lmBases[m] + lmStageOff + 0x04u, 0x0000C000u | (fgSelBase + m));
            DpuWrite(d, lmBases[m] + lmStageOff + 0x08u, 0x03FF0000u);
        }
    }

    if (d->SourceSplit) {
        ULONG fgSel = 0x0000C0C0u;
        if (useHalf[0] && useHalf[1]) {
            fgSel = ((fgSelBase + 1u) << 8) | fgSelBase;
        } else if (useHalf[0]) {
            fgSel = 0x0000C000u | fgSelBase;
        } else if (useHalf[1]) {
            fgSel = 0x0000C000u | (fgSelBase + 1u);
        }
        BOOLEAN anyHalf = (useHalf[0] || useHalf[1]);
        BOOLEAN fp16Unmult = (isFp16 && stageIdx > 0u && sp->AlphaBlend && hasAlpha) ? TRUE : FALSE;
        ULONG baseBlendOp = (stageIdx > 0u && sp->AlphaBlend && hasAlpha)
                            ? (fp16Unmult ? 0x00000602u : 0x00000600u)
                            : 0x00000100u;
        for (ULONG m = 0; m < 2u; m++) {
            if (!(d->ActiveMixers & (1u << m))) continue;
            if (anyHalf) {
                ULONG blendOp = baseBlendOp | 0x40000000u;
                DpuWrite(d, lmBases[m] + lmStageOff + 0x00u, blendOp);
                DpuWrite(d, lmBases[m] + lmStageOff + 0x04u, fgSel);
                DpuWrite(d, lmBases[m] + lmStageOff + 0x08u, 0x03FF0000u);
            } else {
                DpuWrite(d, lmBases[m] + lmStageOff + 0x04u, 0x0000C0C0u);
                DpuWrite(d, lmBases[m] + lmStageOff + 0x00u, d->OrigLmAllOp[m][stageIdx]);
                DpuWrite(d, lmBases[m] + lmStageOff + 0x08u, d->OrigLmAllConst[m][stageIdx]);
            }
        }
    }

    d->ActivePairFp16[pair] = isFp16;
    return activeBits;
}

static VOID ProgramCursorPipes(QCDX_DPU *d, const QCDX_DPU_CURSOR *cur) {
    if (!d || !d->CursorPipesValid) return;
    if (!cur || !cur->Visible || !cur->DmaPa || !cur->Width || !cur->Height || !cur->Pitch) {
        if (d->ActiveHasCursor) {
            UnstageCursorHardware(d, FALSE);
            d->ActiveHasCursor = FALSE;
            d->CursorNeedsFlush = TRUE;
        } else {
            d->CursorNeedsFlush = FALSE;
        }
        return;
    }

    LONG dispW = (LONG)d->Adapter->DisplayInfo.Width;
    LONG dispH = (LONG)d->Adapter->DisplayInfo.Height;
    LONG visLeft = (cur->X > 0) ? cur->X : 0;
    LONG visTop = (cur->Y > 0) ? cur->Y : 0;
    LONG visRight = cur->X + (LONG)cur->Width;
    LONG visBottom = cur->Y + (LONG)cur->Height;
    if (visRight > dispW) visRight = dispW;
    if (visBottom > dispH) visBottom = dispH;

    if (visLeft >= visRight || visTop >= visBottom) {
        if (d->ActiveHasCursor) {
            UnstageCursorHardware(d, FALSE);
            d->ActiveHasCursor = FALSE;
            d->CursorNeedsFlush = TRUE;
        } else {
            d->CursorNeedsFlush = FALSE;
        }
        return;
    }

    static const ULONG lmBases[2] = {0x44000u, 0x45000u};
    ULONG leftW = (d->PipeCount >= 2u && d->Pipes[0].OrigOutSize)
                  ? (d->Pipes[0].OrigOutSize & 0xFFFFu)
                  : (d->Adapter->DisplayInfo.Width / 2u);
    if (!leftW || leftW >= d->Adapter->DisplayInfo.Width) {
        leftW = d->Adapter->DisplayInfo.Width / 2u;
    }

    ULONG srcX0 = (ULONG)(visLeft - cur->X);
    ULONG srcY0 = (ULONG)(visTop - cur->Y);
    ULONG visH = (ULONG)(visBottom - visTop);
    ULONG fetchCfg = (d->PipeCount && d->Pipes[0].OrigFetchConfig48 &&
                      d->Pipes[0].OrigFetchConfig48 != MAXULONG)
                     ? d->Pipes[0].OrigFetchConfig48 : 0x00000087u;

    BOOLEAN useHalf[2];
    useHalf[0] = (visLeft < (LONG)leftW) && ((d->ActiveMixers & 1u) != 0u);
    useHalf[1] = (visRight > (LONG)leftW) && ((d->ActiveMixers & 2u) != 0u);

    ULONG activeCursorBits = 0u;
    for (ULONG m = 0; m < 2u; m++) {
        if (!(d->ActiveMixers & (1u << m))) continue;
        if (!useHalf[m]) {
            if (!d->SourceSplit) {
                DpuWrite(d, lmBases[m] + DPU_LM_CURSOR_OFF + 0x04u, 0x0000C0C0u);
                DpuWrite(d, lmBases[m] + DPU_LM_CURSOR_OFF + 0x00u, d->OrigLmAllOp[m][DPU_LM_CURSOR_STAGE]);
                DpuWrite(d, lmBases[m] + DPU_LM_CURSOR_OFF + 0x08u, d->OrigLmAllConst[m][DPU_LM_CURSOR_STAGE]);
            }
            continue;
        }

        ULONG base = PipeDescriptions[8u + m].Base; /* DMA4 = 0x2C000, DMA5 = 0x2E000 */
        activeCursorBits |= PipeDescriptions[8u + m].Active;

        ULONG hDstX0 = (m == 0u) ? (ULONG)visLeft : ((visLeft > (LONG)leftW) ? (ULONG)visLeft : leftW);
        ULONG hDstX1 = (m == 0u) ? ((visRight < (LONG)leftW) ? (ULONG)visRight : leftW) : (ULONG)visRight;
        ULONG hW = hDstX1 - hDstX0;
        ULONG outX = d->SourceSplit ? hDstX0 : ((m == 0u) ? hDstX0 : (hDstX0 - leftW));
        ULONG hSrcX = srcX0 + (hDstX0 - (ULONG)visLeft);
        ULONG srcSz = (visH << 16) | hW;
        /*
         * Fold linear (srcY0, hSrcX) directly into SSPP_SRC0_ADDR with SSPP_SRC_XY = 0
         * and SSPP_SRC_IMG_SIZE = srcSz (matching UEFI linear VIG0/VIG1 split).
         */
        ULONGLONG pipePa = cur->DmaPa + (ULONGLONG)srcY0 * cur->Pitch + (ULONGLONG)hSrcX * 4ULL;

        InitColdSsppPipe(d, base, FALSE, TRUE);
        DpuWrite(d, base + 0x00u, srcSz);
        DpuWrite(d, base + 0x04u, srcSz);
        DpuWrite(d, base + 0x08u, 0u);
        DpuWrite(d, base + 0x0Cu, srcSz);
        DpuWrite(d, base + 0x10u, ((ULONG)visTop << 16) | outX);
        DpuWrite(d, base + 0x14u, (ULONG)pipePa);
        DpuWrite(d, base + 0x18u, 0u);
        DpuWrite(d, base + 0x1Cu, 0u);
        DpuWrite(d, base + 0x20u, 0u);
        DpuWrite(d, base + 0x24u, cur->Pitch & 0xFFFFu);
        DpuWrite(d, base + 0x28u, 0u);
        DpuWrite(d, base + 0x48u, fetchCfg);
        DpuWrite(d, base + 0x44u, 0u);
        DpuWrite(d, base + 0x170u, 0u);
        DpuWrite(d, base + 0x100u, 0u);
        DpuWrite(d, base + 0x104u, 0u);
        DpuWrite(d, base + 0x108u, srcSz);
        DpuWrite(d, base + 0x110u, 0u);
        DpuWrite(d, base + 0x114u, 0u);
        DpuWrite(d, base + 0x118u, srcSz);
        DpuWrite(d, base + 0x120u, 0u);
        DpuWrite(d, base + 0x124u, 0u);
        DpuWrite(d, base + 0x128u, srcSz);
        DpuWrite(d, base + 0x30u, 0x000237FFu); /* 32-bit ARGB linear tight */
        DpuWrite(d, base + 0x34u, 0x03020001u); /* BGRA little-endian */
        DpuWrite(d, base + 0x38u, 0x80000000u); /* SW_PIX_EXT_OVERRIDE */

        if (!d->SourceSplit) {
            ULONG blendOp = (cur->Premult ? 0x00000600u : 0x00000602u) | 0x40000000u;
            DpuWrite(d, lmBases[m] + DPU_LM_CURSOR_OFF + 0x00u, blendOp);
            DpuWrite(d, lmBases[m] + DPU_LM_CURSOR_OFF + 0x04u, 0x0000C000u | (0x04u + m)); /* DMA4 = 0x04, DMA5 = 0x05 */
            DpuWrite(d, lmBases[m] + DPU_LM_CURSOR_OFF + 0x08u, 0x03FF0000u);
        }
    }

    if (d->SourceSplit) {
        ULONG fgSel = 0x0000C0C0u;
        if (useHalf[0] && useHalf[1]) {
            fgSel = 0x00000504u; /* rec0 = DMA4 (0x04), rec1 = DMA5 (0x05) */
        } else if (useHalf[0]) {
            fgSel = 0x0000C004u;
        } else if (useHalf[1]) {
            fgSel = 0x0000C005u;
        }
        BOOLEAN anyHalf = (useHalf[0] || useHalf[1]);
        ULONG baseBlendOp = cur->Premult ? 0x00000600u : 0x00000602u;
        for (ULONG m = 0; m < 2u; m++) {
            if (!(d->ActiveMixers & (1u << m))) continue;
            if (anyHalf) {
                ULONG blendOp = baseBlendOp | 0x40000000u;
                DpuWrite(d, lmBases[m] + DPU_LM_CURSOR_OFF + 0x00u, blendOp);
                DpuWrite(d, lmBases[m] + DPU_LM_CURSOR_OFF + 0x04u, fgSel);
                DpuWrite(d, lmBases[m] + DPU_LM_CURSOR_OFF + 0x08u, 0x03FF0000u);
            } else {
                DpuWrite(d, lmBases[m] + DPU_LM_CURSOR_OFF + 0x04u, 0x0000C0C0u);
                DpuWrite(d, lmBases[m] + DPU_LM_CURSOR_OFF + 0x00u, d->OrigLmAllOp[m][DPU_LM_CURSOR_STAGE]);
                DpuWrite(d, lmBases[m] + DPU_LM_CURSOR_OFF + 0x08u, d->OrigLmAllConst[m][DPU_LM_CURSOR_STAGE]);
            }
        }
    }

    d->ActiveCursorBits = activeCursorBits;
    SyncCtlActivePipes(d);
    d->ActiveHasCursor = (activeCursorBits != 0u);
    d->CursorNeedsFlush = TRUE;
}

static VOID ProgramFlipPipes(QCDX_DPU *d, const QCDX_DPU_FLIP *flip) {
    d->MpoNeedsLmFlush = FALSE;
    ULONG stageCount = flip->StageCount;
    if (stageCount < 1u) stageCount = 1u;
    if (stageCount > QCDX_MAX_MPO_PLANES) stageCount = QCDX_MAX_MPO_PLANES;

    if (flip->FastSinglePlane && stageCount == 1u) {
        const QCDX_DPU_STAGE_FLIP *s0 = &flip->Stages[0];
        if (d->ActiveMpoStages > 1u) {
            UnstageAllMpoHardware(d, TRUE);
            d->MpoNeedsLmFlush = TRUE;
        }
        if (d->ActiveStage0Custom || d->ActiveLmBgCleared) {
            RestoreStage0LmAndPipes(d);
        }
        BOOLEAN isFp16 = IsFp16Format(s0->Format);
        ULONG bpp = isFp16 ? 8u : 4u;
        for (ULONG i = 0; i < d->PipeCount; i++) {
            const QCDX_DPU_PIPE *p = &d->Pipes[i];
            if (s0->IsTiled) {
                ULONG srcXy = (p->PixelY << 16) | p->PixelX;
                ULONG fmt = ComputeSrcFormat(s0->Format, p->OrigFormat, TRUE);
                ULONG unpack = ComputeUbwcUnpack(s0->Format, p->OrigUnpack);
                ULONG opMode = (p->OrigOpMode & ~0x6001u) | (s0->IsUbwc ? 0x80000001u : 0x80000000u);
                ULONG ubwcStatic = ComputeDpu12UbwcStatic(s0->Format, p->OrigUbwcStatic44);
                ULONG fetchCfg = (p->OrigFetchConfig48 && p->OrigFetchConfig48 != MAXULONG)
                                 ? p->OrigFetchConfig48 : 0x00000087u;

                ULONG imgSize = (d->Adapter->DisplayInfo.Height << 16) | d->Adapter->DisplayInfo.Width;
                DpuWrite(d, p->Base + 0x04u, imgSize);
                DpuWrite(d, p->Base + 0x08u, srcXy);
                DpuWrite(d, p->Base + 0x14u, (ULONG)s0->Physical);
                if (s0->IsUbwc) {
                    DpuWrite(d, p->Base + 0x1Cu, (ULONG)s0->MetaPhysical);
                    DpuWrite(d, p->Base + 0x28u, (p->OrigStride1 & 0xFFFF0000u) | (s0->MetaPitch & 0xFFFFu));
                } else if (d->ActiveIsUbwc) {
                    DpuWrite(d, p->Base + 0x1Cu, p->OrigAddr2);
                    DpuWrite(d, p->Base + 0x28u, p->OrigStride1);
                }
                DpuWrite(d, p->Base + 0x24u, (p->OrigStride0 & 0xFFFF0000u) | (s0->Pitch & 0xFFFFu));
                DpuWrite(d, p->Base + 0x48u, fetchCfg);
                DpuWrite(d, p->Base + 0x44u, ubwcStatic);
                DpuWrite(d, p->Base + 0x30u, fmt);
                DpuWrite(d, p->Base + 0x34u, unpack);
                DpuWrite(d, p->Base + 0x38u, opMode);
                if (s0->IsUbwc) {
                    if (d->ActiveIsUbwc) {
                        ULONG prevErr = DpuRead(d, p->Base + 0x138u);
                        if (prevErr && prevErr != MAXULONG) {
                            InterlockedOr(&d->LatchedUbwcErr, (LONG)prevErr);
                        }
                    }
                    DpuWrite(d, p->Base + 0x138u, 0x80000000u); /* Clear SSPP_UBWC_ERROR_STATUS */
                }
            } else {
                ULONG fmt = ComputeSrcFormat(s0->Format, p->OrigFormat, FALSE);
                ULONG unpack = ComputeLinearUnpack(s0->Format, p->OrigUnpack);
                ULONG opMode = p->OrigOpMode & ~1u; /* Clear BWC_EN */
                ULONG pipeOff = p->PixelY * s0->Pitch + p->PixelX * bpp;

                if (d->ActiveIsTiled) {
                    DpuWrite(d, p->Base + 0x1Cu, p->OrigAddr2);
                    DpuWrite(d, p->Base + 0x28u, p->OrigStride1);
                    DpuWrite(d, p->Base + 0x44u, p->OrigUbwcStatic44);
                    DpuWrite(d, p->Base + 0x48u, p->OrigFetchConfig48);
                }
                /*
                 * Fold (PixelX, PixelY) solely into SSPP_SRC0_ADDR and clear SSPP_SRC_XY.
                 * AuxiliaryOS handoff sets VIG1 SRC0_ADDR=fb, SRC_XY=600 (while XBL UEFI
                 * sets SRC0_ADDR=fb+2400, SRC_XY=0); keeping OrigSrcXy double-applies the
                 * X offset and makes VIG1 wrap into row y+1 left half (mirroring L -> R).
                 */
                DpuWrite(d, p->Base + 0x04u, p->OrigSrcSize);
                DpuWrite(d, p->Base + 0x08u, 0u);
                DpuWrite(d, p->Base + 0x14u, (ULONG)s0->Physical + pipeOff);
                DpuWrite(d, p->Base + 0x24u, (p->OrigStride0 & 0xFFFF0000u) | (s0->Pitch & 0xFFFFu));
                DpuWrite(d, p->Base + 0x30u, fmt);
                DpuWrite(d, p->Base + 0x34u, unpack);
                DpuWrite(d, p->Base + 0x38u, opMode);
            }
            if (isFp16 || d->ActivePairFp16[0]) {
                ProgramPipeFp16ToPq(d, p->Base, isFp16, s0->ColorSpace, FALSE);
            }
        }
        d->ActivePairFp16[0] = isFp16;
        d->ActiveMpoStages = 1u;
        d->ActiveIsGop = FALSE;
        d->ActiveIsTiled = s0->IsTiled;
        d->ActiveIsUbwc = s0->IsUbwc;
        return;
    }

    /*
     * Multi-plane (2..4 planes across VIG0..3 + DMA0..3) or custom-rect Stage 0:
     * Clear ALL 11 LM blend stages + LM_BG_SRC_SEL_V12 on entry so UEFI's STAGE_5
     * never sits above MPO STAGE_0..3 or double-stages VIG0+VIG1.
     */
    ULONG prevActiveMpoBits = d->ActiveMpoBits;
    ULONG prevStages = d->ActiveMpoStages;
    if (!d->ActiveLmBgCleared) {
        ClearAllLmBlendStages(d);
    }

    ULONG newActiveBits = 0u;
    BOOLEAN pairActive[4] = {FALSE, FALSE, FALSE, FALSE};
    BOOLEAN anyTiled = FALSE;
    BOOLEAN anyUbwc = FALSE;
    ULONG pairMaskTelemetry = 0u;
    for (ULONG s = 0; s < stageCount; s++) {
        const QCDX_DPU_STAGE_FLIP *sp = &flip->Stages[s];
        newActiveBits |= ProgramMpoStagePipes(d, s, sp);
        if (sp->PipePair < 4u) {
            pairActive[sp->PipePair] = TRUE;
            pairMaskTelemetry |= (1u << sp->PipePair);
        }
        if (sp->IsTiled) anyTiled = TRUE;
        if (sp->IsUbwc) anyUbwc = TRUE;
    }

    /* Clear any previously-staged higher LM blend stages (e.g. 4 -> 2 planes) */
    static const ULONG lmBases[2] = {0x44000u, 0x45000u};
    for (ULONG s = stageCount; s < prevStages && s < QCDX_MAX_MPO_PLANES; s++) {
        ULONG off = 0x40u + s * 0x30u;
        for (ULONG m = 0; m < 2u; m++) {
            if (!(d->ActiveMixers & (1u << m))) continue;
            DpuWrite(d, lmBases[m] + off + 0x04u, 0x0000C0C0u);
            DpuWrite(d, lmBases[m] + off + 0x00u, d->OrigLmAllOp[m][s]);
            DpuWrite(d, lmBases[m] + off + 0x08u, d->OrigLmAllConst[m][s]);
        }
    }

    /* Clean up VIG scaler/CSC/FP16 on any pipe pair that just went inactive */
    for (ULONG pair = 0; pair < 4u; pair++) {
        if (pairActive[pair]) continue;
        ULONG pMask = PipeDescriptions[pair * 2u].Active | PipeDescriptions[pair * 2u + 1u].Active;
        if ((prevActiveMpoBits & pMask) != 0u || d->ActivePairFp16[pair]) {
            for (ULONG m = 0; m < 2u; m++) {
                ULONG base = PipeDescriptions[pair * 2u + m].Base;
                if (pair < 2u) {
                    DpuWrite(d, base + 0x50u, 0u);
                    DpuWrite(d, base + 0xA04u, 0u);
                    DpuWrite(d, base + 0x1A00u, 0u);
                }
                if (d->ActivePairFp16[pair]) {
                    ProgramPipeFp16ToPq(d, base, FALSE, 0u, FALSE);
                }
            }
            d->ActivePairFp16[pair] = FALSE;
        }
    }

    d->ActiveMpoBits = newActiveBits;
    SyncCtlActivePipes(d);
    d->ActiveMpoStages = stageCount;
    d->ActiveStage0Custom = TRUE;
    d->ActiveLmBgCleared = TRUE;
    d->MpoNeedsLmFlush = TRUE;

    const QCDX_DPU_STAGE_FLIP *s0 = &flip->Stages[0];
    const QCDX_DPU_STAGE_FLIP *sTop = &flip->Stages[stageCount - 1u];
    d->LastMpoS0Rect = ((s0->DstY & 0xFFF) << 20) | ((s0->DstHeight & 0xFFF) << 8) | ((s0->DstWidth >> 4) & 0xFFu);
    d->LastMpoS0Meta = ((s0->Format & 0xFFu) << 24) |
                       ((stageCount & 0x7u) << 21) |
                       ((s0->IsTiled ? 1u : 0u) << 19) |
                       ((s0->IsUbwc ? 1u : 0u) << 18) |
                       ((s0->Rotation & 0x7u) << 15) |
                       (s0->DstX & 0xFFF);
    d->LastMpoS1Rect = ((sTop->DstY & 0xFFF) << 20) | ((sTop->DstHeight & 0xFFF) << 8) | ((sTop->DstWidth >> 4) & 0xFFu);
    d->LastMpoS1Meta = ((sTop->Format & 0xFFu) << 24) |
                       ((pairMaskTelemetry & 0xFu) << 20) |
                       ((sTop->IsTiled ? 1u : 0u) << 19) |
                       ((sTop->IsUbwc ? 1u : 0u) << 18) |
                       ((sTop->Rotation & 0x7u) << 15) |
                       (sTop->DstX & 0xFFF);

    d->ActiveIsGop = FALSE;
    d->ActiveIsTiled = anyTiled;
    d->ActiveIsUbwc = anyUbwc;
}

static VOID PublishExactPresentId(QCDX_ADAPTER *a, ULONG layer, ULONGLONG presentId) {
    if (!a || layer >= QCDX_MAX_MPO_PLANES || presentId == 0ULL) return;
    /*
     * dxgmms2!VidSchiDoesVSyncMatchFlip checks exact equality (flip.PresentId == vsync.PresentId).
     * Never clamp with max(), otherwise PresentId resets after mode switch or TDR stall VSync.
     */
    InterlockedExchange64(&a->MpoPresentId[layer], (LONG64)presentId);
    InterlockedExchange(&a->MpoPlaneActive[layer], 1);
}

static VOID PublishFlipPresentIds(QCDX_ADAPTER *a, const QCDX_DPU_FLIP *flip) {
    if (!a || !flip) return;
    for (ULONG li = 0; li < QCDX_MAX_MPO_PLANES; li++) {
        if (flip->HasPresentId[li] && flip->PresentId[li] != 0ULL) {
            PublishExactPresentId(a, li, flip->PresentId[li]);
        }
    }
}

static VOID CompleteTx(QCDX_DPU *d) {
    if (d->TxHasFlip) {
        d->LastCommittedFlip = d->TxFlip;
        InterlockedExchange64((volatile LONG64 *)&d->Adapter->ScanoutAddress, (LONG64)d->TxFlip.WddmAddress);
        InterlockedExchange64((volatile LONG64 *)&d->Adapter->PresentedAddress, (LONG64)d->TxFlip.WddmAddress);
        PublishFlipPresentIds(d->Adapter, &d->TxFlip);
        InterlockedExchange64(&d->Applied, d->TxSequence);
        if (d->TxFlip.IsDirectFlip) {
            InterlockedIncrement64(&d->DirectFlipCount);
        }
        if (d->TxFlip.StageCount > 1u || !d->TxFlip.FastSinglePlane) {
            InterlockedIncrement64(&d->MpoFlipCount);
        }
        if (d->TxFlip.Stages[0].IsUbwc) {
            InterlockedIncrement64(&d->UbwcFlipCount);
            InterlockedIncrement64(&d->TiledFlipCount);
            InterlockedExchange(&d->LastFlipMode, 2);
        } else if (d->TxFlip.Stages[0].IsTiled) {
            InterlockedIncrement64(&d->TiledFlipCount);
            InterlockedExchange(&d->LastFlipMode, 3);
        } else {
            InterlockedExchange(&d->LastFlipMode, 1);
        }
    }
    if (d->TxHasCursor) {
        InterlockedExchange64(&d->CursorApplied, d->TxCursorSeq);
        InterlockedIncrement64(&d->CursorFlipCount);
        InterlockedIncrement64(&d->Adapter->CursorFlipCount);
    }
    d->TxHasFlip = FALSE;
    d->TxHasCursor = FALSE;
    d->TxState = 0u;
}

static VOID RecoverCursorTimeout(QCDX_DPU *d, ULONG failedState) {
    /*
     * Never disable DPU / UBWC scanout on a hardware cursor timeout: cleanly unstage
     * DMA4/DMA5, disable HW cursor (so Windows falls back to software cursor), flush
     * active MPO pipes, keep d->Enabled = 1, and log full hardware diagnostics in 0xF4u.
     */
    ULONG ctlFlush = d->CtlCount ? DpuRead(d, d->Ctls[0].Base + 0x18u) : 0u;
    ULONG ctlActive = d->CtlCount ? DpuRead(d, d->Ctls[0].Base + 0x12Cu) : 0u;
    ULONG curFrame = ReadTxFrame(d);
    ULONG intfEvent = DpuRead(d, d->Intf + 0x804u);
    ULONG ppDone = DpuRead(d, 0x14u) & d->PpMask;
    ULONG curBits = d->ActiveCursorBits;

    QcdxTraceRecord(d->Adapter, 0xF4u,
                    ((failedState & 0xFu) << 28) |
                    ((d->TxHasFlip ? 1u : 0u) << 24) |
                    ((d->TxHasCursor ? 1u : 0u) << 20) |
                    (curBits & 0xFFFFu),
                    ctlFlush, ctlActive, STATUS_IO_TIMEOUT);
    QcdxTraceRecord(d->Adapter, 0xF4u,
                    (((ULONG)(d->TxCursor.X & 0xFFFF)) << 16) | ((ULONG)(d->TxCursor.Y & 0xFFFF)),
                    ((d->TxCursor.Width & 0xFFu) << 24) |
                    ((d->TxCursor.Height & 0xFFu) << 16) |
                    (d->TxCursor.Visible ? 0x8000u : 0u) |
                    ((curFrame - d->TxFrameStart) & 0x7FFFu),
                    ((intfEvent & 0xFFFFu) << 16) | (ppDone & 0xFFFFu),
                    (NTSTATUS)0xC00000B6u);

    RestoreTxGate(d);
    UnstageCursorHardware(d, TRUE);
    d->ActiveHasCursor = FALSE;
    d->CursorNeedsFlush = FALSE;
    d->CursorPipesValid = FALSE;
    if (d->TxHasCursor) {
        InterlockedExchange64(&d->CursorApplied, d->TxCursorSeq);
    }
    KeMemoryBarrier();
    ULONG cleanFlush = ActivePipeBitsToFlushMask(d->ActiveMpoBits) | LmCtlFlushMask(d);
    for (ULONG i = 0; i < d->CtlCount; i++) {
        d->LastFlushMask[i] = cleanFlush;
        DpuWrite(d, d->Ctls[i].Base + 0x18u, cleanFlush);
    }
    if (d->Adapter->EnableFastDpuFlip != 0u) {
        KeMemoryBarrier();
        for (ULONG i = 0; i < d->CtlCount; i++) {
            DpuWrite(d, d->Ctls[i].Base + 0x1Cu, 1u);
        }
    }
    d->TxHasFlip = FALSE;
    d->TxHasCursor = FALSE;
    d->TxState = 0u;
}

static VOID RecoverOverlayTimeout(QCDX_DPU *d, ULONG failedState) {
    /*
     * Never disable DPU / UBWC scanout or stall VidSchFlipQueue on an MPO overlay timeout:
     * log full CTL/LM diagnostics in 0xF4u, cleanly unstage VIG2/VIG3 & DMA0..3 and restore
     * UEFI Stage 5, disable multi-plane overlay, advance MpoPresentId[0..3] so Windows
     * never hits a 0x116 TDR BSOD, and keep single-plane DPU scanout alive.
     */
    ULONG ctlFlush = d->CtlCount ? DpuRead(d, d->Ctls[0].Base + 0x18u) : 0u;
    ULONG ctlActive = d->CtlCount ? DpuRead(d, d->Ctls[0].Base + 0x12Cu) : 0u;
    ULONG curFrame = ReadTxFrame(d);
    ULONG lm0Sel1 = DpuRead(d, 0x44000u + 0x74u);
    ULONG lm1Sel1 = DpuRead(d, 0x45000u + 0x74u);
    d->LastOverlayTimeoutFlush = ctlFlush;
    d->LastOverlayTimeoutInfo = ((failedState & 0xFu) << 28) |
                                ((ctlActive & 0xFFFF0000u) >> 4) |
                                ((curFrame - d->TxFrameStart) & 0xFFFu);

    QcdxTraceRecord(d->Adapter, 0xF4u,
                    0x00800000u |
                    ((failedState & 0xFu) << 28) |
                    ((d->TxFlip.StageCount & 0x7u) << 20) |
                    ((d->TxFlip.FastSinglePlane ? 0u : 1u) << 19) |
                    (d->ActiveMpoBits & 0x7FFFFu),
                    ctlFlush, ctlActive, STATUS_IO_TIMEOUT);
    ULONG topIdx = (d->TxFlip.StageCount > 1u && d->TxFlip.StageCount <= QCDX_MAX_MPO_PLANES)
                   ? (d->TxFlip.StageCount - 1u) : 0u;
    QcdxTraceRecord(d->Adapter, 0xF4u,
                    ((lm0Sel1 & 0xFFFFu) << 16) | (lm1Sel1 & 0xFFFFu),
                    ((d->TxFlip.Stages[0].Format & 0xFFFFu) << 16) | (d->TxFlip.Stages[topIdx].Format & 0xFFFFu),
                    (curFrame - d->TxFrameStart) & 0xFFFFu,
                    (NTSTATUS)0xC00000B7u);

    RestoreTxGate(d);
    if (d->ActiveMpoStages > 1u || (d->TxHasFlip && d->TxFlip.StageCount > 1u)) {
        UnstageAllMpoHardware(d, TRUE);
    }
    if (d->ActiveStage0Custom || d->ActiveLmBgCleared || (d->TxHasFlip && !d->TxFlip.FastSinglePlane)) {
        RestoreStage0LmAndPipes(d);
    }
    d->MpoNeedsLmFlush = FALSE;
    d->OverlayPipesValid = FALSE;
    d->DmaMpoPipesValid = FALSE;
    if (d->TxHasFlip) {
        PublishFlipPresentIds(d->Adapter, &d->TxFlip);
        InterlockedExchange64(&d->Applied, d->TxSequence);
    }
    KeMemoryBarrier();
    ULONG cleanFlush = ActivePipeBitsToFlushMask(d->ActiveMpoBits) | LmCtlFlushMask(d);
    for (ULONG i = 0; i < d->CtlCount; i++) {
        d->LastFlushMask[i] = cleanFlush;
        DpuWrite(d, d->Ctls[i].Base + 0x18u, cleanFlush);
    }
    if (d->Adapter->EnableFastDpuFlip != 0u) {
        KeMemoryBarrier();
        for (ULONG i = 0; i < d->CtlCount; i++) {
            DpuWrite(d, d->Ctls[i].Base + 0x1Cu, 1u);
        }
    }
    d->TxHasFlip = FALSE;
    d->TxHasCursor = FALSE;
    d->TxState = 0u;
}

static VOID FallbackToGopOnError(QCDX_DPU *d, NTSTATUS status) {
    ULONG origState = d->TxState;
    ULONG ctlFlush = d->CtlCount ? DpuRead(d, d->Ctls[0].Base + 0x18u) : 0u;
    RestoreTxGate(d);
    if (d->Intf && d->OrigAutoRefresh) {
        DpuWrite(d, d->Intf + 0x2B4u, d->OrigAutoRefresh);
        KeMemoryBarrier();
    }
    if (d->ActiveMpoStages > 1u) {
        UnstageAllMpoHardware(d, TRUE);
    }
    ProgramInheritedGopPipes(d);
    FlushCtls(d);
    if (d->TxHasFlip) {
        PublishFlipPresentIds(d->Adapter, &d->TxFlip);
    }
    if (!(ReadAcquire64(&d->Queued) & 1) && ReadAcquire64(&d->Queued) > ReadAcquire64(&d->Applied)) {
        PublishFlipPresentIds(d->Adapter, &d->PendingFlip);
    }
    d->TxState = 4u;
    InterlockedExchange(&d->Enabled, 0);
    InterlockedIncrement64(&d->Adapter->GopFallbackCount);
    InterlockedExchange(&d->LastFlipMode, 0);
    QcdxTraceRecord(d->Adapter, 0xF4u,
                    ((origState & 0xFu) << 28) | (ctlFlush & 0x0FFFFFFFu),
                    (uint32_t)d->Applied, (uint32_t)d->Queued, status);
    InterlockedExchange(&d->Adapter->FlipPending, 1);
    QcdxWakeDisplay(d->Adapter);
}

static BOOLEAN AdvanceTransaction(PVOID context) {
    QCDX_DPU *d = context;
    if (d->Stopping || !d->Enabled || d->TxState == 4u) return TRUE;
    ULONGLONG now = PreciseTime();
    if (d->TxState == 1u && now >= d->TxDeadline) {
        if (d->TxHasCursor || d->ActiveHasCursor) {
            RecoverCursorTimeout(d, 1u);
        } else if ((d->TxHasFlip && (d->TxFlip.StageCount > 1u || !d->TxFlip.FastSinglePlane)) ||
                   d->ActiveMpoStages > 1u || d->ActiveStage0Custom || d->ActiveLmBgCleared) {
            RecoverOverlayTimeout(d, 1u);
        } else {
            FallbackToGopOnError(d, STATUS_IO_TIMEOUT);
        }
        return TRUE;
    }
    if (d->TxState == 3u) {
        ULONG guardLine = DpuRead(d, d->Intf + 0x2B0u) & 0xFFFFu;
        BOOLEAN guardActive = (guardLine > 0u) && (guardLine < d->Adapter->DisplayInfo.Height);
        if (guardActive) {
            d->TxSeenActive = TRUE;
        }
        if ((d->TxSeenActive && !guardActive) ||
            (now >= d->TxLatchTime + 62000ULL) ||
            (now >= d->TxDeadline)) {
            if (d->ActiveIsUbwc) {
                for (ULONG i = 0; i < 8u; i++) {
                    if (!(d->ActiveMpoBits & PipeDescriptions[i].Active)) continue;
                    ULONG err = DpuRead(d, PipeDescriptions[i].Base + 0x138u);
                    if (err && err != MAXULONG) {
                        InterlockedOr(&d->LatchedUbwcErr, (LONG)err);
                    }
                }
            }
            d->TxState = 0u;
        } else {
            return TRUE;
        }
    }
    if (!d->TxState) {
        if (!d->Adapter->PanelOn) return TRUE;
        LONG64 seq = ReadAcquire64(&d->Queued);
        BOOLEAN hasFlip = (!(seq & 1) && seq > ReadAcquire64(&d->Applied));
        LONG64 cseq = ReadAcquire64(&d->CursorQueued);
        BOOLEAN hasCursor = (d->CursorPipesValid && !(cseq & 1) && cseq > ReadAcquire64(&d->CursorApplied));
        if (!hasFlip && !hasCursor) return TRUE;

        if (hasFlip) {
            d->TxSequence = seq;
            d->TxFlip = d->PendingFlip;
            KeMemoryBarrier();
            if (ReadAcquire64(&d->Queued) != seq) {
                /* New flip arrived concurrently; retry on next poll */
                return TRUE;
            }
        }
        if (hasCursor) {
            d->TxCursorSeq = cseq;
            d->TxCursor = d->PendingCursor;
            KeMemoryBarrier();
            if (ReadAcquire64(&d->CursorQueued) != cseq) {
                if (!hasFlip) return TRUE;
                hasCursor = FALSE;
            }
        }
        d->TxHasFlip = hasFlip;
        d->TxHasCursor = hasCursor;

        ULONG fastMode = d->Adapter->EnableFastDpuFlip;
        if (fastMode != d->LastFastMode || (d->Applied == 0 && d->TxDiagBudget == 0)) {
            d->LastFastMode = fastMode;
            d->TxDiagBudget = 4u;
            if (d->Intf && d->OrigAutoRefresh) {
                if (fastMode != 0u) {
                    /*
                     * Standard command-mode on-demand kickoff (Linux dpu_encoder_phys_cmd):
                     * UEFI leaves INTF_TEAR_AUTOREFRESH_CONFIG = 0x80000001 (frame_count=1),
                     * which skips every 2nd TE on SM8750 DPU 12 (capping flips to 60.8 Hz
                     * on a 121.6 Hz TE panel). Clearing AUTOREFRESH_EN while keeping
                     * TEAR_CHECK_EN (+0x284) and SYNC_CONFIG_VSYNC (+0x288) enabled lets
                     * every CTL_FLUSH + CTL_START kick off 1:1 on the very next TE (121.6 FPS),
                     * while the panel DDIC GRAM holds static frames with zero idle DSI traffic.
                     */
                    DpuWrite(d, d->Intf + 0x2B4u, d->OrigAutoRefresh & ~(1u << 31));
                } else {
                    DpuWrite(d, d->Intf + 0x2B4u, d->OrigAutoRefresh);
                }
                KeMemoryBarrier();
            }
        }
        d->TxSync = DpuRead(d, d->Intf + 0x288u);
        d->TxAuto = DpuRead(d, d->Intf + 0x2B4u);
        {
            ULONG physHz = d->Adapter->PhysicalRefreshRate ? d->Adapter->PhysicalRefreshRate : 24u;
            ULONGLONG physPeriod = (10000000ULL + physHz / 2u) / physHz;
            ULONGLONG refPeriod = (d->Period > physPeriod) ? d->Period : physPeriod;
            if (now < d->SlowPeriodHoldUntil && d->PrevSlowPeriod > refPeriod) {
                refPeriod = d->PrevSlowPeriod;
            }
            ULONGLONG budget = refPeriod * 3ULL + 2000000ULL;
            if (budget < 600000ULL) budget = 600000ULL;
            if (budget > 35000000ULL) budget = 35000000ULL;
            d->TxDeadline = now + budget;
        }
        if (fastMode == 0u) {
            d->TxGated = TRUE;
            /* Legacy gated commit: disable TE counter + autorefresh until blanking flush */
            DpuWrite(d, d->Intf + 0x288u, d->TxSync & ~(1u << 20));
            DpuWrite(d, d->Intf + 0x2B4u, d->TxAuto & ~(1u << 31));
            KeMemoryBarrier();
            if ((DpuRead(d, d->Intf + 0x288u) & (1u << 20)) ||
                (DpuRead(d, d->Intf + 0x2B4u) & (1u << 31))) {
                FallbackToGopOnError(d, STATUS_IO_DEVICE_ERROR);
                return TRUE;
            }
        } else {
            d->TxGated = FALSE;
        }
        d->TxState = 1u;
    }

    ULONG line = DpuRead(d, d->Intf + 0x2B0u) & 0xFFFFu;
    BOOLEAN active = (line > 0u) && (line < d->Adapter->DisplayInfo.Height);
    if (d->TxState == 1u) {
        if (active) return TRUE;
        DpuWrite(d, d->Intf + 0x808u, 1u);
        DpuWrite(d, 0x18u, d->PpMask);
        KeMemoryBarrier();
        if ((DpuRead(d, d->Intf + 0x804u) & 1u) || (DpuRead(d, 0x14u) & d->PpMask)) {
            if (!d->TxGated) {
                /* TE arrived right as we checked blanking; retry cleanly on next poll */
                return TRUE;
            }
            FallbackToGopOnError(d, STATUS_IO_DEVICE_ERROR);
            return TRUE;
        }
        if (d->TxHasFlip) {
            ProgramFlipPipes(d, &d->TxFlip);
        } else {
            d->MpoNeedsLmFlush = FALSE;
        }
        if (d->TxHasCursor) {
            ProgramCursorPipes(d, &d->TxCursor);
        } else {
            d->CursorNeedsFlush = FALSE;
        }
        BOOLEAN flushDspp = FALSE;
        if (InterlockedExchange(&d->ColorDirty, 0) != 0 &&
            d->PendingColor &&
            d->Platform.HwVersion == 0xC0000000u && d->ActiveMixers) {
            QCDX_DPU_COLOR *c = d->PendingColor;
            d->PendingColor = NULL;
            ProgramDsppColorHardware(d, c, FALSE);
            if (!d->RetiredColor) {
                d->RetiredColor = c;
            }
            flushDspp = TRUE;
        }
        KeMemoryBarrier();
        ULONG lmCtlFlush = (d->MpoNeedsLmFlush || d->CursorNeedsFlush) ? LmCtlFlushMask(d) : 0u;
        ULONG dynPipeFlush = 0u;
        if (d->TxHasFlip) {
            dynPipeFlush |= ActivePipeBitsToFlushMask(d->ActiveMpoBits);
        }
        if (d->CursorNeedsFlush) {
            dynPipeFlush |= ActivePipeBitsToFlushMask(d->ActiveCursorBits);
        }
        for (ULONG i = 0; i < d->CtlCount; i++) {
            ULONG mask = dynPipeFlush | lmCtlFlush | (flushDspp ? (1u << 29) : 0u);
            if (!mask) mask = LmCtlFlushMask(d);
            d->LastFlushMask[i] = mask;
            DpuWrite(d, d->Ctls[i].Base + 0x18u, mask);
        }
        if (d->Adapter->EnableFastDpuFlip != 0u) {
            KeMemoryBarrier();
            for (ULONG i = 0; i < d->CtlCount; i++) {
                DpuWrite(d, d->Ctls[i].Base + 0x1Cu, 1u); /* CTL_START on-demand kickoff */
            }
        }
        d->TxFrameStart = ReadTxFrame(d);
        d->TxTeStart = d->TeCounter;
        d->TxCommitTime = now;
        d->TxDiagLogged = FALSE;
        RestoreTxGate(d);
        d->TxState = 2u;
        return TRUE;
    }

    ULONG event = DpuRead(d, d->Intf + 0x804u);
    ULONG done = DpuRead(d, 0x14u) & d->PpMask;
    ULONG curTxFrame = ReadTxFrame(d);
    BOOLEAN flushed = FlushComplete(d);
    ULONG fastMode = d->Adapter->EnableFastDpuFlip;
    ULONG teDelta = (d->TeCounter - d->TxTeStart) & 0xFFFFu;
    ULONG frameDelta = (curTxFrame - d->TxFrameStart) & 0xFFFFu;
    BOOLEAN latched = FALSE;
    if (fastMode == 1u || fastMode == 2u) {
        /*
         * Confirm MpoPresentId as soon as CTL_FLUSH is consumed by hardware on the TE
         * edge (releasing the PREVIOUS buffer N-1 to double-buffered apps like Edge DComp
         * on TE #1 for true 1:1 120 FPS). In fastMode==1, transition to TxState=3u so
         * SSPP/LM writes remain gated until current scanout finishes (!active, ~5.8 ms),
         * preserving zero UBWC overlap errors across fullscreen/MPO transitions.
         */
        latched = flushed && (teDelta > 0u || frameDelta > 0u);
    }
    if (d->TxState == 2u && !d->TxDiagLogged && latched && d->TxDiagBudget > 0u) {
        d->TxDiagLogged = TRUE;
        d->TxDiagBudget--;
        ULONG waitUs = (now >= d->TxCommitTime) ? (ULONG)((now - d->TxCommitTime) / 10ULL) : 0u;
        QcdxTraceRecord(d->Adapter, 0xF6u,
                        ((fastMode & 0xFu) << 28) |
                        ((teDelta & 0xFu) << 24) |
                        ((frameDelta & 0xFu) << 20) |
                        ((flushed ? 1u : 0u) << 19) |
                        ((active ? 1u : 0u) << 18) |
                        (line & 0xFFFFu),
                        DpuRead(d, d->Intf + 0x2B4u),
                        ((event & 0xFFFFu) << 16) | (done & 0xFFFFu),
                        (NTSTATUS)waitUs);
    }
    if (d->TxState == 2u &&
        (latched || A830DpuCommitComplete(d->TxFrameStart, curTxFrame,
                                          active, event, done, flushed))) {
        BOOLEAN enterScanoutGuard = (latched && fastMode == 1u);
        if (!enterScanoutGuard && d->TxHasFlip && d->ActiveIsUbwc) {
            for (ULONG i = 0; i < 8u; i++) {
                if (!(d->ActiveMpoBits & PipeDescriptions[i].Active)) continue;
                ULONG err = DpuRead(d, PipeDescriptions[i].Base + 0x138u);
                if (err && err != MAXULONG) {
                    InterlockedOr(&d->LatchedUbwcErr, (LONG)err);
                }
            }
        }
        CompleteTx(d);
        if (enterScanoutGuard) {
            d->TxLatchTime = now;
            d->TxSeenActive = active;
            d->TxState = 3u;
        }
    } else if (d->TxState == 2u && now >= d->TxDeadline) {
        if (d->TxHasCursor || d->ActiveHasCursor) {
            RecoverCursorTimeout(d, 2u);
        } else if ((d->TxHasFlip && (d->TxFlip.StageCount > 1u || !d->TxFlip.FastSinglePlane)) ||
                   d->ActiveMpoStages > 1u || d->ActiveStage0Custom || d->ActiveLmBgCleared) {
            RecoverOverlayTimeout(d, 2u);
        } else {
            FallbackToGopOnError(d, STATUS_IO_TIMEOUT);
        }
    }
    return TRUE;
}

static BOOLEAN NotifyVsyncAtIrql(PVOID context) {
    QCDX_DPU *d = context;
    return QcdxNotifyVsync(d->Adapter);
}

static VOID DpuTimerPoll(PEX_TIMER timer, PVOID context) {
    UNREFERENCED_PARAMETER(timer);
    QCDX_DPU *d = context;
    if (d->Stopping || !d->Enabled ||
        InterlockedCompareExchange(&d->Adapter->MdssClocksGated, 0, 0) != 0) {
        InterlockedExchange(&d->TimerActive, 0);
        return;
    }

    /* Latch hardware TE edge BEFORE AdvanceTransaction so TxState==2 sees the new TE
     * and completes MpoPresentId=N in time for this TE's VSync notification (1:1 = 120 FPS). */
    if (DpuRead(d, d->Intf + 0x804u) & 8u) {
        DpuWrite(d, d->Intf + 0x808u, 8u);
        d->TeCounter++;
        d->LastTeEdgeTime = PreciseTime();
        InterlockedIncrement64(&d->TeEdgeCount);
    }

    LONG64 prevApplied = ReadAcquire64(&d->Applied);
    BOOLEAN advanced = FALSE;
    (VOID)d->Adapter->Dxgk.DxgkCbSynchronizeExecution(
        d->Adapter->Dxgk.DeviceHandle, AdvanceTransaction, d, 0, &advanced);
    if (!d->Enabled || d->Stopping) return;
    BOOLEAN txCompleted = (ReadAcquire64(&d->Applied) > prevApplied);

    ULONGLONG now = PreciseTime();
    d->CurTxFrame = ReadTxFrame(d);
    ULONG frame = d->TeCounter;
    /*
     * On SM8750 DPU12, CTL_FLUSH clears ~50-250 us after the TE edge latches.
     * Defer this TE's VSync notification by up to 1.5 ms while TxState==2 so
     * AdvanceTransaction latches MpoPresentId=N BEFORE NotifyVsyncAtIrql fires,
     * giving double-buffered apps (Edge DirectComposition) exact 1-TE confirmation.
     */
    BOOLEAN deferVsyncForLatch = (frame != d->Frame) &&
                                 (d->TxState == 2u) &&
                                 (d->Adapter->EnableFastDpuFlip != 0u) &&
                                 (d->LastTeEdgeTime != 0ULL) &&
                                 (now >= d->LastTeEdgeTime) &&
                                 ((now - d->LastTeEdgeTime) < 15000ULL);
    if (frame != d->Frame && !deferVsyncForLatch) {
        ULONG delta = (frame - d->Frame) & 0xFFFFu;
        ULONG edgeDelta = (delta < 0x8000u) ? delta : 0u;
        if (d->LastEdge && delta && delta < 8u) {
            ULONGLONG period = (now - d->LastEdge) / delta;
            if (period >= 60000ULL && period <= 12000000ULL) {
                ULONGLONG diff = (period > d->Period) ? (period - d->Period) : (d->Period - period);
                if (diff * 4ULL > d->Period) {
                    d->Period = period;
                } else {
                    d->Period = (d->Period * 3ULL + period) / 4ULL;
                }
                if (d->SlowPeriodHoldUntil && period <= d->Period * 2ULL && period < d->PrevSlowPeriod / 2ULL) {
                    d->PrevSlowPeriod = 0ULL;
                    d->SlowPeriodHoldUntil = 0ULL;
                }
            }
        }
        d->LastEdge = now;
        d->Frame = frame;
        if (d->Vsync && edgeDelta &&
            (d->Adapter->ScanoutPitch ||
             InterlockedCompareExchange(&d->Adapter->VsyncInterruptType, 0, 0) ==
                 (LONG)DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2)) {
            BOOLEAN result = FALSE;
            (VOID)d->Adapter->Dxgk.DxgkCbSynchronizeExecution(
                d->Adapter->Dxgk.DeviceHandle, NotifyVsyncAtIrql, d, 0, &result);
        }
    } else if (txCompleted && d->Adapter->EnableFastDpuFlip == 0u && d->Vsync &&
               (d->Adapter->ScanoutPitch ||
                InterlockedCompareExchange(&d->Adapter->VsyncInterruptType, 0, 0) ==
                    (LONG)DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2)) {
        BOOLEAN result = FALSE;
        (VOID)d->Adapter->Dxgk.DxgkCbSynchronizeExecution(
            d->Adapter->Dxgk.DeviceHandle, NotifyVsyncAtIrql, d, 0, &result);
    }

    now = PreciseTime();
    ULONGLONG wait = 1500ULL;
    if (d->LastEdge && now < d->LastEdge + d->Period && d->LastEdge + d->Period - now > 8000ULL) {
        wait = d->LastEdge + d->Period - now - 8000ULL;
        if (wait > 500000ULL) wait = 500000ULL;
    }
    if ((!d->Vsync && d->Applied == ReadAcquire64(&d->Queued) &&
         d->CursorApplied == ReadAcquire64(&d->CursorQueued)) ||
        (d->LastEdge && now - d->LastEdge > d->Period * 2ULL) ||
        (!d->LastEdge && now - d->PollBegin > d->Period * 2ULL)) {
        wait = 83333ULL;
    }
    if (d->TxState ||
        (d->Adapter->PanelOn &&
         (ReadAcquire64(&d->Queued) > ReadAcquire64(&d->Applied) ||
          (d->CursorPipesValid && ReadAcquire64(&d->CursorQueued) > ReadAcquire64(&d->CursorApplied))))) {
        wait = 1500ULL;
    }
    if (!d->Vsync && !d->TxState &&
        (!d->Adapter->PanelOn ||
         (ReadAcquire64(&d->Queued) <= ReadAcquire64(&d->Applied) &&
          (!d->CursorPipesValid || ReadAcquire64(&d->CursorQueued) <= ReadAcquire64(&d->CursorApplied))))) {
        InterlockedExchange(&d->TimerActive, 0);
        if (!InterlockedCompareExchange(&d->Vsync, 0, 0) &&
            !InterlockedCompareExchange(&d->Kick, 0, 0) &&
            !d->TxState &&
            (!d->Adapter->PanelOn ||
             (ReadAcquire64(&d->Queued) <= ReadAcquire64(&d->Applied) &&
              (!d->CursorPipesValid || ReadAcquire64(&d->CursorQueued) <= ReadAcquire64(&d->CursorApplied))))) {
            return;
        }
        wait = 1500ULL;
    }
    if (!d->Stopping && d->Enabled) {
        InterlockedExchange(&d->TimerActive, 1);
        DpuSetTimerExact(d->Timer, -(LONGLONG)wait);
    } else {
        InterlockedExchange(&d->TimerActive, 0);
    }
}

static NTSTATUS VerifySmmuTranslation(QCDX_DPU *d) {
    const QCDX_DPU_PLATFORM *plat = &d->Platform;
    if (!TranslationProved(plat)) return STATUS_NOT_SUPPORTED;
    for (ULONG i = 0; i < 2u; i++) {
        ULONG slot = plat->Slots[i];
        if (slot >= 128u) return STATUS_NOT_SUPPORTED;
        ULONG smr = READ_REGISTER_ULONG((PULONG)(d->Smmu + 0x800u + slot * 4u));
        ULONG value = READ_REGISTER_ULONG((PULONG)(d->Smmu + 0xC00u + slot * 4u));
        if (smr != plat->Smr[i] || value != plat->S2cr[i]) return STATUS_DEVICE_CONFIGURATION_ERROR;
    }
    return STATUS_SUCCESS;
}

VOID QcdxDpuWork(QCDX_ADAPTER *a) {
    if (!a) return;
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    QCDX_DPU *d = a->Dpu;
    if (d && d->Enabled && !d->Stopping && d->Timer &&
        InterlockedCompareExchange(&a->MdssClocksGated, 0, 0) == 0 &&
        (InterlockedExchange(&d->Kick, 0) ||
         (InterlockedCompareExchange(&d->Vsync, 0, 0) && !InterlockedCompareExchange(&d->TimerActive, 0, 0)) ||
         ReadAcquire64(&d->Queued) > ReadAcquire64(&d->Applied) ||
         (d->CursorPipesValid && ReadAcquire64(&d->CursorQueued) > ReadAcquire64(&d->CursorApplied)))) {
        InterlockedExchange(&d->TimerActive, 1);
        DpuSetTimerExact(d->Timer, -1000LL);
    }
    KeReleaseSpinLock(&a->QueueLock, old);
    if (a->Dpu) {
        QCDX_DPU *dpD = a->Dpu;
        if (InterlockedCompareExchange(&dpD->Dp.Active, 0, 0) != 0 &&
            !(ReadAcquire64(&dpD->Dp.PendingSeq) & 1) &&
            ReadAcquire64(&dpD->Dp.PendingSeq) > ReadAcquire64(&dpD->Dp.AppliedSeq)) {
            QCDX_DPU_DP_FLIP pending = dpD->Dp.PendingFlip;
            (VOID)QcdxDpuDpFlip(a, &pending);
        }
    }
}

BOOLEAN QcdxDpuEnabled(QCDX_ADAPTER *a) {
    if (!a) return FALSE;
    if (KeGetCurrentIrql() > DISPATCH_LEVEL) {
        QCDX_DPU *d = a->Dpu;
        return d && d->Enabled && !d->Stopping;
    }
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    QCDX_DPU *d = a->Dpu;
    BOOLEAN enabled = d && d->Enabled && !d->Stopping;
    KeReleaseSpinLock(&a->QueueLock, old);
    return enabled;
}

BOOLEAN QcdxDpuUbwcActive(QCDX_ADAPTER *a) {
    return a && a->EnableDpuUbwc && (a->ChipIdOverride == QCT_CHIP_ID_ADRENO_830) && QcdxDpuEnabled(a);
}

BOOLEAN QcdxDpuOverlayActive(QCDX_ADAPTER *a) {
    if (!a || !QcdxDpuEnabled(a)) return FALSE;
    QCDX_DPU *d = a->Dpu;
    return d && d->OverlayPipesValid;
}

ULONG QcdxDpuMaxMpoPlanes(QCDX_ADAPTER *a) {
    if (!a || a->EnableDirectFlipMpo < 2u || !QcdxDpuEnabled(a)) return 1u;
    QCDX_DPU *d = a->Dpu;
    if (!d || !d->OverlayPipesValid) return 1u;
    ULONG maxPlanes = d->DmaMpoPipesValid ? QCDX_MAX_MPO_PLANES : 2u;
    if ((a->VirtDisplay.PhysDpMode || InterlockedCompareExchange(&d->Dp.Active, 0, 0) != 0) &&
        maxPlanes > 3u) {
        maxPlanes = 3u; /* Reserve DMA2/DMA3 exclusively for CTL_1 / LM_2 / INTF_0 external DP */
    }
    return maxPlanes;
}

static NTSTATUS ValidateDpuStageFlip(QCDX_ADAPTER *a, const QCDX_DPU *d,
                                     const QCDX_DPU_STAGE_FLIP *st, BOOLEAN fastSingle) {
    if (!st->Physical || st->Physical > MAXULONG || !st->Pitch || st->Pitch > 0xFFFFu) {
        return STATUS_INVALID_PARAMETER;
    }
    if (st->PipePair >= 4u) return STATUS_INVALID_PARAMETER;
    if (st->PipePair == 3u && (a->VirtDisplay.PhysDpMode || d->Dp.Active != 0)) {
        return STATUS_NOT_SUPPORTED;
    }
    if (st->PipePair == 1u && !d->OverlayPipesValid) return STATUS_NOT_SUPPORTED;
    if (st->PipePair >= 2u && !d->DmaMpoPipesValid) return STATUS_NOT_SUPPORTED;
    if (fastSingle) {
        ULONG p0Bpp = IsFp16Format(st->Format) ? 8u : 4u;
        if (st->Pitch < a->DisplayInfo.Width * p0Bpp) {
            return STATUS_INVALID_PARAMETER;
        }
        if (st->IsUbwc) {
            if (!a->EnableDpuUbwc || !st->MetaPhysical || st->MetaPhysical > MAXULONG ||
                !st->MetaPitch || st->MetaPitch > 0xFFFFu) {
                return STATUS_NOT_SUPPORTED;
            }
        } else if (!st->IsTiled) {
            if ((ULONGLONG)st->Pitch * a->DisplayInfo.Height > MAXULONG - st->Physical) {
                return STATUS_INVALID_PARAMETER;
            }
        }
        return STATUS_SUCCESS;
    }

    if (!st->SrcWidth || !st->SrcHeight || !st->DstWidth || !st->DstHeight ||
        !st->SurfaceWidth || !st->SurfaceHeight ||
        st->SrcX + st->SrcWidth > st->SurfaceWidth ||
        st->SrcY + st->SrcHeight > st->SurfaceHeight ||
        st->DstX + st->DstWidth > a->DisplayInfo.Width ||
        st->DstY + st->DstHeight > a->DisplayInfo.Height) {
        return STATUS_INVALID_PARAMETER;
    }

    BOOLEAN isDma = (st->PipePair >= 2u);
    if (isDma) {
        ULONG rot = st->Rotation ? st->Rotation : (ULONG)D3DDDI_ROTATION_IDENTITY;
        if (IsSemiPlanarYuvFormat(st->Format) || IsYuy2OverlayFormat(st->Format) ||
            st->SrcWidth != st->DstWidth || st->SrcHeight != st->DstHeight ||
            rot == (ULONG)D3DDDI_ROTATION_90 || rot == (ULONG)D3DDDI_ROTATION_270) {
            return STATUS_INVALID_PARAMETER;
        }
    }

    if (IsSemiPlanarYuvFormat(st->Format)) {
        if (!st->Plane1Physical || st->Plane1Physical > MAXULONG ||
            !st->Plane1Pitch || st->Plane1Pitch > 0xFFFFu) {
            return STATUS_INVALID_PARAMETER;
        }
        if (st->IsTiled) {
            if (!IsNv12OverlayFormat(st->Format) || !st->IsUbwc || !a->EnableDpuUbwc ||
                !st->MetaPhysical || st->MetaPhysical > MAXULONG ||
                !st->MetaPitch || st->MetaPitch > 0xFFFFu ||
                !st->Meta1Physical || st->Meta1Physical > MAXULONG ||
                !st->Meta1Pitch || st->Meta1Pitch > 0xFFFFu) {
                return STATUS_INVALID_PARAMETER;
            }
        }
    } else if (IsYuy2OverlayFormat(st->Format)) {
        if (st->IsTiled) {
            return STATUS_INVALID_PARAMETER;
        }
    } else if (st->IsUbwc) {
        if (!a->EnableDpuUbwc || !st->MetaPhysical || st->MetaPhysical > MAXULONG ||
            !st->MetaPitch || st->MetaPitch > 0xFFFFu) {
            return STATUS_NOT_SUPPORTED;
        }
    }
    return STATUS_SUCCESS;
}

NTSTATUS QcdxDpuQueue(QCDX_ADAPTER *a, const QCDX_DPU_FLIP *flip) {
    if (!a || !flip) return STATUS_INVALID_PARAMETER;
    QCDX_DPU *d = a->Dpu;
    if (!d || !d->Enabled || d->Stopping || d->TxState == 4u) return STATUS_DEVICE_NOT_READY;
    ULONG maxPlanes = QcdxDpuMaxMpoPlanes(a);
    if (flip->StageCount < 1u || flip->StageCount > maxPlanes) {
        return STATUS_INVALID_PARAMETER;
    }
    if (flip->StageCount > 1u && !d->OverlayPipesValid) {
        return STATUS_NOT_SUPPORTED;
    }
    for (ULONG s = 0; s < flip->StageCount; s++) {
        BOOLEAN fastSingle = (flip->FastSinglePlane && flip->StageCount == 1u && s == 0u);
        NTSTATUS st = ValidateDpuStageFlip(a, d, &flip->Stages[s], fastSingle);
        if (!NT_SUCCESS(st)) return st;
    }

    QCDX_DPU_FLIP merged = *flip;
    LONG64 prevQueued = ReadAcquire64(&d->Queued);
    if (!(prevQueued & 1) && prevQueued > ReadAcquire64(&d->Applied)) {
        /* Keep newer flip's PresentId when present; only inherit if newer flip omitted that layer. */
        for (ULONG li = 0; li < QCDX_MAX_MPO_PLANES; li++) {
            if (d->PendingFlip.HasPresentId[li] && (!merged.HasPresentId[li] || merged.PresentId[li] == 0ULL)) {
                merged.HasPresentId[li] = TRUE;
                merged.PresentId[li] = d->PendingFlip.PresentId[li];
            }
        }
    }

    InterlockedIncrement64(&d->Queued); /* Odd: write in progress */
    d->PendingFlip = merged;
    KeMemoryBarrier();
    InterlockedIncrement64(&d->Queued); /* Even: published */
    InterlockedExchange(&d->Kick, 1);
    QcdxWakeDisplay(a);
    return STATUS_SUCCESS;
}

static ULONG CentiNitsToPq8(ULONG cn) {
    static const ULONG kPqEotf33CentiNits[33] = {
              0u,       2u,      10u,      27u,      59u,     113u,     198u,     326u,
            515u,     788u,    1174u,    1713u,    2457u,    3474u,    4856u,    6720u,
           9225u,   12575u,   17045u,   22994u,   30899u,   41392u,   55317u,   73797u,
          98338u,  130963u,  174404u,  232364u,  309890u,  413896u,  553907u,  743129u,
        1000000u,
    };
    if (cn == 0u) return 0u;
    if (cn >= 1000000u) return 255u;
    ULONG lo = 0u, hi = 32u;
    while (lo + 1u < hi) {
        ULONG mid = (lo + hi) >> 1;
        if (kPqEotf33CentiNits[mid] <= cn) lo = mid;
        else hi = mid;
    }
    ULONG y0 = kPqEotf33CentiNits[lo];
    ULONG y1 = kPqEotf33CentiNits[lo + 1u];
    ULONG span = (y1 > y0) ? (y1 - y0) : 1u;
    ULONG frac8 = (ULONG)((((ULONGLONG)(cn - y0) * 8ULL) + (span >> 1)) / span);
    ULONG code = lo * 8u + frac8;
    return (code > 255u) ? 255u : code;
}

static VOID TransformCursorLogicalPos(const QCDX_ADAPTER *a, LONG logX, LONG logY,
                                      ULONG rawW, ULONG rawH,
                                      LONG *outPhysX, LONG *outPhysY) {
    LONG dispW = (a && a->DisplayInfo.Width) ? (LONG)a->DisplayInfo.Width : 1200;
    LONG dispH = (a && a->DisplayInfo.Height) ? (LONG)a->DisplayInfo.Height : 2670;
    ULONG rot = a ? a->VidPnRotation : (ULONG)D3DKMDT_VPPR_IDENTITY;
    ULONG rotMode = a ? a->CursorRotMode : 0u;
    if (rotMode == 2u || rotMode == 3u) {
        rot = (ULONG)D3DKMDT_VPPR_IDENTITY;
    }
    switch (rot) {
    case D3DKMDT_VPPR_ROTATE90:
        /* Windows DMDO_90 (Landscape, camera on RIGHT): 270 CW image -> physX = logY, physY = dispH - (logX + rawW) */
        *outPhysX = logY;
        *outPhysY = dispH - (logX + (LONG)rawW);
        break;
    case D3DKMDT_VPPR_ROTATE180:
        *outPhysX = dispW - (logX + (LONG)rawW);
        *outPhysY = dispH - (logY + (LONG)rawH);
        break;
    case D3DKMDT_VPPR_ROTATE270:
        /* Windows DMDO_270 (Landscape Flipped, camera on LEFT): 90 CW image -> physX = dispW - (logY + rawH), physY = logX */
        *outPhysX = dispW - (logY + (LONG)rawH);
        *outPhysY = logX;
        break;
    default:
        *outPhysX = logX;
        *outPhysY = logY;
        break;
    }
}

static VOID EncodeCursorBufferLocked(QCDX_ADAPTER *a, QCDX_DPU *d, ULONG *outSlot, PBOOLEAN outPremult,
                                     PULONG outPhysW, PULONG outPhysH) {
    static const USHORT kSrgb8ToLin16[256] = {
            0u,    20u,    40u,    60u,    80u,    99u,   119u,   139u,   159u,   179u,   199u,   219u,   241u,   264u,   288u,   313u,
          340u,   367u,   396u,   427u,   458u,   491u,   526u,   562u,   599u,   637u,   677u,   718u,   761u,   805u,   851u,   898u,
          947u,   997u,  1048u,  1101u,  1156u,  1212u,  1270u,  1330u,  1391u,  1453u,  1517u,  1583u,  1651u,  1720u,  1790u,  1863u,
         1937u,  2013u,  2090u,  2170u,  2250u,  2333u,  2418u,  2504u,  2592u,  2681u,  2773u,  2866u,  2961u,  3058u,  3157u,  3258u,
         3360u,  3464u,  3570u,  3678u,  3788u,  3900u,  4014u,  4129u,  4247u,  4366u,  4488u,  4611u,  4736u,  4864u,  4993u,  5124u,
         5257u,  5392u,  5530u,  5669u,  5810u,  5953u,  6099u,  6246u,  6395u,  6547u,  6700u,  6856u,  7014u,  7174u,  7335u,  7500u,
         7666u,  7834u,  8004u,  8177u,  8352u,  8528u,  8708u,  8889u,  9072u,  9258u,  9445u,  9635u,  9828u, 10022u, 10219u, 10417u,
        10619u, 10822u, 11028u, 11235u, 11446u, 11658u, 11873u, 12090u, 12309u, 12530u, 12754u, 12980u, 13209u, 13440u, 13673u, 13909u,
        14146u, 14387u, 14629u, 14874u, 15122u, 15371u, 15623u, 15878u, 16135u, 16394u, 16656u, 16920u, 17187u, 17456u, 17727u, 18001u,
        18277u, 18556u, 18837u, 19121u, 19407u, 19696u, 19987u, 20281u, 20577u, 20876u, 21177u, 21481u, 21787u, 22096u, 22407u, 22721u,
        23038u, 23357u, 23678u, 24002u, 24329u, 24658u, 24990u, 25325u, 25662u, 26001u, 26344u, 26688u, 27036u, 27386u, 27739u, 28094u,
        28452u, 28813u, 29176u, 29542u, 29911u, 30282u, 30656u, 31033u, 31412u, 31794u, 32179u, 32567u, 32957u, 33350u, 33745u, 34143u,
        34544u, 34948u, 35355u, 35764u, 36176u, 36591u, 37008u, 37429u, 37852u, 38278u, 38706u, 39138u, 39572u, 40009u, 40449u, 40891u,
        41337u, 41785u, 42236u, 42690u, 43147u, 43606u, 44069u, 44534u, 45002u, 45473u, 45947u, 46423u, 46903u, 47385u, 47871u, 48359u,
        48850u, 49344u, 49841u, 50341u, 50844u, 51349u, 51858u, 52369u, 52884u, 53401u, 53921u, 54445u, 54971u, 55500u, 56032u, 56567u,
        57105u, 57646u, 58190u, 58737u, 59287u, 59840u, 60396u, 60955u, 61517u, 62082u, 62650u, 63221u, 63795u, 64372u, 64952u, 65535u,
    };

    ULONG nextSlot = d->CursorBackSlot ^ 1u;
    PUCHAR dstBase = (PUCHAR)d->CursorDmaVa + (SIZE_T)nextSlot * QCDX_DPU_CURSOR_SLOT_BYTES;
    ULONG w = d->CursorRawWidth;
    ULONG h = d->CursorRawHeight;
    ULONG rot = a ? a->VidPnRotation : (ULONG)D3DKMDT_VPPR_IDENTITY;
    ULONG rotMode = a ? a->CursorRotMode : 0u;
    if (rotMode == 1u || rotMode == 2u) {
        rot = (ULONG)D3DKMDT_VPPR_IDENTITY;
    }
    BOOLEAN rot90 = (rot == (ULONG)D3DKMDT_VPPR_ROTATE90);
    BOOLEAN rot180 = (rot == (ULONG)D3DKMDT_VPPR_ROTATE180);
    BOOLEAN rot270 = (rot == (ULONG)D3DKMDT_VPPR_ROTATE270);
    ULONG physW = (rot90 || rot270) ? h : w;
    ULONG physH = (rot90 || rot270) ? w : h;
    BOOLEAN hdrOn = (a->EnableHdr10 != 0u && a->HdrActive) ? TRUE : FALSE;

    if (!hdrOn) {
        if (!rot90 && !rot180 && !rot270) {
            for (ULONG y = 0; y < h; y++) {
                RtlCopyMemory(dstBase + (SIZE_T)y * QCDX_DPU_CURSOR_PITCH,
                              d->CursorRawBgra + (SIZE_T)y * QCDX_DPU_CURSOR_PITCH,
                              (SIZE_T)w * 4u);
            }
        } else {
            for (ULONG ly = 0; ly < h; ly++) {
                const ULONG *srcRow = (const ULONG *)(d->CursorRawBgra + (SIZE_T)ly * QCDX_DPU_CURSOR_PITCH);
                for (ULONG lx = 0; lx < w; lx++) {
                    ULONG px, py;
                    if (rot90) {
                        /* Windows DMDO_90 (camera on RIGHT): 270 CW bitmap */
                        px = ly;
                        py = (w - 1u) - lx;
                    } else if (rot180) {
                        px = (w - 1u) - lx;
                        py = (h - 1u) - ly;
                    } else {
                        /* Windows DMDO_270 (camera on LEFT): 90 CW bitmap */
                        px = (h - 1u) - ly;
                        py = lx;
                    }
                    ULONG *dstRow = (ULONG *)(dstBase + (SIZE_T)py * QCDX_DPU_CURSOR_PITCH);
                    dstRow[px] = srcRow[lx];
                }
            }
        }
        *outPremult = d->CursorRawPremult;
    } else {
        ULONG whiteNits = (a->SdrWhiteLevelNits >= 80u && a->SdrWhiteLevelNits <= 600u)
                          ? a->SdrWhiteLevelNits : 200u;
        for (ULONG ly = 0; ly < h; ly++) {
            const UCHAR *srcRow = d->CursorRawBgra + (SIZE_T)ly * QCDX_DPU_CURSOR_PITCH;
            for (ULONG lx = 0; lx < w; lx++) {
                ULONG px, py;
                if (rot90) {
                    px = ly;
                    py = (w - 1u) - lx;
                } else if (rot180) {
                    px = (w - 1u) - lx;
                    py = (h - 1u) - ly;
                } else if (rot270) {
                    px = (h - 1u) - ly;
                    py = lx;
                } else {
                    px = lx;
                    py = ly;
                }
                UCHAR *dstPx = dstBase + (SIZE_T)py * QCDX_DPU_CURSOR_PITCH + (SIZE_T)px * 4u;
                ULONG b8 = srcRow[lx * 4u + 0u];
                ULONG g8 = srcRow[lx * 4u + 1u];
                ULONG r8 = srcRow[lx * 4u + 2u];
                ULONG a8 = srcRow[lx * 4u + 3u];
                if (a8 == 0u) {
                    dstPx[0] = 0u;
                    dstPx[1] = 0u;
                    dstPx[2] = 0u;
                    dstPx[3] = 0u;
                    continue;
                }
                if (d->CursorRawPremult && a8 < 255u) {
                    b8 = (b8 * 255u + (a8 >> 1)) / a8;
                    g8 = (g8 * 255u + (a8 >> 1)) / a8;
                    r8 = (r8 * 255u + (a8 >> 1)) / a8;
                    if (b8 > 255u) b8 = 255u;
                    if (g8 > 255u) g8 = 255u;
                    if (r8 > 255u) r8 = 255u;
                }
                ULONG rLin = kSrgb8ToLin16[r8];
                ULONG gLin = kSrgb8ToLin16[g8];
                ULONG bLin = kSrgb8ToLin16[b8];
                /* ITU-R BT.709 -> BT.2020 linear matrix (Q15, exact D65 white) */
                ULONG r20 = (20559u * rLin + 10790u * gLin +  1419u * bLin + 16384u) >> 15;
                ULONG g20 = ( 2264u * rLin + 30133u * gLin +   371u * bLin + 16384u) >> 15;
                ULONG b20 = (  537u * rLin +  2886u * gLin + 29345u * bLin + 16384u) >> 15;
                if (r20 > 65535u) r20 = 65535u;
                if (g20 > 65535u) g20 = 65535u;
                if (b20 > 65535u) b20 = 65535u;
                ULONG rCn = (ULONG)(((ULONGLONG)r20 * whiteNits * 100ULL + 32767ULL) / 65535ULL);
                ULONG gCn = (ULONG)(((ULONGLONG)g20 * whiteNits * 100ULL + 32767ULL) / 65535ULL);
                ULONG bCn = (ULONG)(((ULONGLONG)b20 * whiteNits * 100ULL + 32767ULL) / 65535ULL);
                dstPx[0] = (UCHAR)CentiNitsToPq8(bCn);
                dstPx[1] = (UCHAR)CentiNitsToPq8(gCn);
                dstPx[2] = (UCHAR)CentiNitsToPq8(rCn);
                dstPx[3] = (UCHAR)a8;
            }
        }
        /* Straight alpha in HDR10 preserves full 8-bit PQ precision on anti-aliased edges */
        *outPremult = FALSE;
    }

    KeMemoryBarrier();
    d->CursorBackSlot = nextSlot;
    d->CursorEncodedRot = rot;
    *outSlot = nextSlot;
    if (outPhysW) *outPhysW = physW;
    if (outPhysH) *outPhysH = physH;
}

NTSTATUS QcdxDpuSetCursorShape(QCDX_ADAPTER *a, ULONG width, ULONG height, ULONG pitch, const UCHAR *bgraPixels) {
    if (!a || !bgraPixels || !width || !height ||
        width > QCDX_DPU_CURSOR_MAX_DIM || height > QCDX_DPU_CURSOR_MAX_DIM ||
        pitch < width * 4u) {
        return STATUS_INVALID_PARAMETER;
    }
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    QCDX_DPU *d = a->Dpu;
    if (!d || !d->Enabled || d->Stopping || !d->CursorPipesValid || !d->CursorDmaVa || !d->CursorRawBgra) {
        KeReleaseSpinLock(&a->QueueLock, old);
        return STATUS_NOT_SUPPORTED;
    }

    BOOLEAN premult = TRUE;
    for (ULONG y = 0; y < height; y++) {
        const UCHAR *src = bgraPixels + (SIZE_T)y * pitch;
        UCHAR *rawDst = d->CursorRawBgra + (SIZE_T)y * QCDX_DPU_CURSOR_PITCH;
        RtlCopyMemory(rawDst, src, (SIZE_T)width * 4u);
        if (premult) {
            for (ULONG x = 0; x < width; x++) {
                UCHAR a8 = src[x * 4u + 3u];
                if (src[x * 4u + 0u] > a8 || src[x * 4u + 1u] > a8 || src[x * 4u + 2u] > a8) {
                    premult = FALSE;
                    break;
                }
            }
        }
    }
    d->CursorRawWidth = width;
    d->CursorRawHeight = height;
    d->CursorRawPremult = premult;
    d->CursorRawValid = TRUE;

    ULONG slot = 0u, physW = width, physH = height;
    BOOLEAN hwPremult = premult;
    EncodeCursorBufferLocked(a, d, &slot, &hwPremult, &physW, &physH);
    LONG physX = d->PendingCursor.X;
    LONG physY = d->PendingCursor.Y;
    TransformCursorLogicalPos(a, d->CursorLogX, d->CursorLogY, width, height, &physX, &physY);

    InterlockedIncrement64(&d->CursorQueued); /* Odd: write in progress */
    d->PendingCursor.DmaPa = d->CursorDmaPa + (ULONGLONG)slot * QCDX_DPU_CURSOR_SLOT_BYTES;
    d->PendingCursor.Width = physW;
    d->PendingCursor.Height = physH;
    d->PendingCursor.Pitch = QCDX_DPU_CURSOR_PITCH;
    d->PendingCursor.X = physX;
    d->PendingCursor.Y = physY;
    d->PendingCursor.Premult = hwPremult;
    KeMemoryBarrier();
    InterlockedIncrement64(&d->CursorQueued); /* Even: published */
    InterlockedExchange(&d->Kick, 1);
    if (d->Timer) {
        DpuSetTimerExact(d->Timer, -1000LL);
    }
    ULONG curFlips = (ULONG)ReadAcquire64(&d->CursorFlipCount);
    ULONG rotDbg = a->VidPnRotation & 0xFu;
    ULONG modeDbg = a->CursorRotMode & 0xFu;
    KeReleaseSpinLock(&a->QueueLock, old);
    QcdxTraceRecord(a, 0xFEu, (physW << 16) | (physH & 0xFFFFu),
                    (hwPremult ? 1u : 0u) | (a->HdrActive ? 2u : 0u) | (premult ? 4u : 0u) |
                    (rotDbg << 8) | (modeDbg << 12),
                    curFlips, STATUS_SUCCESS);
    return STATUS_SUCCESS;
}

NTSTATUS QcdxDpuSetCursorPosition(QCDX_ADAPTER *a, LONG x, LONG y, BOOLEAN visible) {
    if (!a) return STATUS_INVALID_PARAMETER;
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    QCDX_DPU *d = a->Dpu;
    if (!d || !d->Enabled || d->Stopping || !d->CursorPipesValid) {
        KeReleaseSpinLock(&a->QueueLock, old);
        return visible ? STATUS_NOT_SUPPORTED : STATUS_SUCCESS;
    }

    d->CursorLogX = x;
    d->CursorLogY = y;
    BOOLEAN needReencode = (d->CursorRawValid && d->CursorDmaVa && d->CursorRawBgra &&
                            d->CursorEncodedRot != ((a->CursorRotMode == 1u || a->CursorRotMode == 2u)
                                                    ? (ULONG)D3DKMDT_VPPR_IDENTITY : a->VidPnRotation)) ? TRUE : FALSE;
    ULONG slot = 0u, physW = d->PendingCursor.Width, physH = d->PendingCursor.Height;
    BOOLEAN hwPremult = d->PendingCursor.Premult;
    if (needReencode) {
        EncodeCursorBufferLocked(a, d, &slot, &hwPremult, &physW, &physH);
    }
    LONG physX = x, physY = y;
    TransformCursorLogicalPos(a, x, y, d->CursorRawWidth, d->CursorRawHeight, &physX, &physY);

    InterlockedIncrement64(&d->CursorQueued); /* Odd: write in progress */
    if (needReencode) {
        d->PendingCursor.DmaPa = d->CursorDmaPa + (ULONGLONG)slot * QCDX_DPU_CURSOR_SLOT_BYTES;
        d->PendingCursor.Width = physW;
        d->PendingCursor.Height = physH;
        d->PendingCursor.Premult = hwPremult;
    }
    d->PendingCursor.X = physX;
    d->PendingCursor.Y = physY;
    d->PendingCursor.Visible = (visible && d->CursorRawValid) ? TRUE : FALSE;
    KeMemoryBarrier();
    InterlockedIncrement64(&d->CursorQueued); /* Even: published */
    InterlockedExchange(&d->Kick, 1);
    if (d->Timer && d->TxState == 0u &&
        InterlockedCompareExchange(&a->MdssClocksGated, 0, 0) == 0) {
        DpuSetTimerExact(d->Timer, -1000LL);
    }
    KeReleaseSpinLock(&a->QueueLock, old);
    return STATUS_SUCCESS;
}

BOOLEAN QcdxDpuIsCursorVisible(const QCDX_ADAPTER *a) {
    if (!a) return FALSE;
    const QCDX_DPU *d = a->Dpu;
    if (!d || !d->Enabled || d->Stopping || !d->CursorPipesValid) return FALSE;
    return (d->ActiveHasCursor || d->PendingCursor.Visible) ? TRUE : FALSE;
}

VOID QcdxDpuRefreshCursorColor(QCDX_ADAPTER *a) {
    if (!a) return;
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    QCDX_DPU *d = a->Dpu;
    if (d && d->Enabled && !d->Stopping && d->CursorPipesValid &&
        d->CursorDmaVa && d->CursorRawBgra && d->CursorRawValid) {
        ULONG slot = 0u, physW = d->CursorRawWidth, physH = d->CursorRawHeight;
        BOOLEAN hwPremult = d->CursorRawPremult;
        EncodeCursorBufferLocked(a, d, &slot, &hwPremult, &physW, &physH);
        LONG physX = d->PendingCursor.X;
        LONG physY = d->PendingCursor.Y;
        TransformCursorLogicalPos(a, d->CursorLogX, d->CursorLogY,
                                  d->CursorRawWidth, d->CursorRawHeight, &physX, &physY);
        InterlockedIncrement64(&d->CursorQueued);
        d->PendingCursor.DmaPa = d->CursorDmaPa + (ULONGLONG)slot * QCDX_DPU_CURSOR_SLOT_BYTES;
        d->PendingCursor.Width = physW;
        d->PendingCursor.Height = physH;
        d->PendingCursor.X = physX;
        d->PendingCursor.Y = physY;
        d->PendingCursor.Premult = hwPremult;
        KeMemoryBarrier();
        InterlockedIncrement64(&d->CursorQueued);
        InterlockedExchange(&d->Kick, 1);
        if (d->Timer && InterlockedCompareExchange(&a->MdssClocksGated, 0, 0) == 0) {
            DpuSetTimerExact(d->Timer, -1000LL);
        }
    }
    KeReleaseSpinLock(&a->QueueLock, old);
}

VOID QcdxDpuEnableVsync(QCDX_ADAPTER *a, BOOLEAN enabled) {
    if (!a) return;
    if (KeGetCurrentIrql() > DISPATCH_LEVEL) {
        QCDX_DPU *d = a->Dpu;
        if (d && !d->Stopping) {
            InterlockedExchange(&d->Vsync, enabled ? 1 : 0);
            if (enabled) InterlockedExchange(&d->Kick, 1);
        }
        if (enabled) QcdxWakeDisplay(a);
        return;
    }
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    QCDX_DPU *d = a->Dpu;
    if (d && !d->Stopping) {
        InterlockedExchange(&d->Vsync, enabled ? 1 : 0);
        if (enabled && d->Enabled && d->Timer &&
            InterlockedCompareExchange(&a->MdssClocksGated, 0, 0) == 0) {
            InterlockedExchange(&d->TimerActive, 1);
            DpuSetTimerExact(d->Timer, -2000LL);
        }
    }
    KeReleaseSpinLock(&a->QueueLock, old);
}

VOID QcdxDpuRestoreRegisters(QCDX_ADAPTER *a) {
    if (!a) return;
    QCDX_DPU *d = a->Dpu;
    if (!d || !d->Registers || d->Restored) return;
    if (InterlockedCompareExchange(&d->Dp.Active, 0, 0) != 0) {
        QcdxDpuDpStop(a);
    }
    RestoreTxGate(d);
    if (d->Intf && d->OrigAutoRefresh) {
        DpuWrite(d, d->Intf + 0x2B4u, d->OrigAutoRefresh);
        KeMemoryBarrier();
    }
    if (d->Mdss && d->MdssUbwcUpdated) {
        WRITE_REGISTER_ULONG((PULONG)(d->Mdss + 0x144u), d->OrigMdssUbwcStatic);
        WRITE_REGISTER_ULONG((PULONG)(d->Mdss + 0x150u), d->OrigMdssUbwcCtrl2);
        WRITE_REGISTER_ULONG((PULONG)(d->Mdss + 0x154u), d->OrigMdssUbwcPred);
        KeMemoryBarrier();
        d->MdssUbwcUpdated = FALSE;
    }
    if (d->ColorProgrammed && d->ActiveMixers) {
        ProgramDsppColorHardware(d, NULL, TRUE);
        KeMemoryBarrier();
        for (ULONG i = 0; i < d->CtlCount; i++) {
            DpuWrite(d, d->Ctls[i].Base + 0x18u, d->Ctls[i].Mask | (1u << 29));
        }
    }
    if (d->RegDmaClkForced && d->Registers) {
        DpuWrite(d, 0x2BCu, d->RegDmaClkOrig);
        KeMemoryBarrier();
        d->RegDmaClkForced = FALSE;
    }
    ProgramInheritedGopPipes(d);
    FlushCtls(d);
}

static NTSTATUS QcdxDpuProbeReadOnly(QCDX_ADAPTER *a) {
    QCDX_DPU *d = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*d), QCDX_TAG);
    if (!d) {
        a->DpuInitStatus = STATUS_INSUFFICIENT_RESOURCES;
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    d->Adapter = a;
    d->Period = 83333ULL;
    d->ActiveIsGop = TRUE;
    d->Restored = TRUE; /* Never write any DPU register on stop */
    InterlockedExchange(&d->Enabled, 0);

    NTSTATUS platStatus = PreparePlatform(a, &d->Platform);
    PHYSICAL_ADDRESS p;
    p.QuadPart = 0xAE01000;
    /* Hardware-enforced read-only MMIO mapping: zero possibility of altering live display state */
    d->Registers = MmMapIoSpaceEx(p, QCDX_DPU_REGISTER_BYTES, PAGE_READONLY | PAGE_NOCACHE);
    ULONGLONG firmware = (ULONGLONG)a->DisplayInfo.PhysicAddress.QuadPart;
    if (d->Registers && firmware && firmware <= MAXULONG) {
        ULONG active = 0u, flush = 0u;
        for (ULONG i = 0; i < RTL_NUMBER_OF(PipeDescriptions); i++) {
            ULONG base = PipeDescriptions[i].Base;
            ULONG address = DpuRead(d, base + 0x14u);
            ULONG stride = DpuRead(d, base + 0x24u);
            if ((ULONGLONG)address < firmware || (ULONGLONG)address >= firmware + a->FramebufferSize ||
                (stride & 0xFFFFu) != a->DisplayInfo.Pitch) {
                continue;
            }
            if (d->PipeCount >= RTL_NUMBER_OF(d->Pipes)) break;
            QCDX_DPU_PIPE *pipe = &d->Pipes[d->PipeCount++];
            pipe->Base = base;
            pipe->Offset = (ULONG)((ULONGLONG)address - firmware);
            pipe->OrigSrcSize = DpuRead(d, base + 0x00u);
            pipe->OrigImgSize = DpuRead(d, base + 0x04u);
            pipe->OrigSrcXy = DpuRead(d, base + 0x08u);
            pipe->OrigOutSize = DpuRead(d, base + 0x0Cu);
            pipe->OrigOutXy = DpuRead(d, base + 0x10u);
            pipe->OrigAddr0 = address;
            pipe->OrigAddr2 = DpuRead(d, base + 0x1Cu);
            pipe->OrigStride0 = stride;
            pipe->OrigStride1 = DpuRead(d, base + 0x28u);
            pipe->OrigFormat = DpuRead(d, base + 0x30u);
            pipe->OrigUnpack = DpuRead(d, base + 0x34u);
            pipe->OrigOpMode = DpuRead(d, base + 0x38u);
            pipe->OrigUbwcStatic44 = DpuRead(d, base + 0x44u);
            pipe->OrigFetchConfig48 = DpuRead(d, base + 0x48u);
            active |= PipeDescriptions[i].Active;
            flush |= PipeDescriptions[i].Flush;
        }
        ULONG intfs = 0u;
        for (ULONG i = 0; i < 6u && active; i++) {
            ULONG base = 0x15000u + i * 0x1000u;
            ULONG pipes = DpuRead(d, base + 0x12Cu);
            if (!(pipes & active)) continue;
            if (d->CtlCount < RTL_NUMBER_OF(d->Ctls)) {
                d->Ctls[d->CtlCount].Base = base;
                d->Ctls[d->CtlCount++].Mask = flush;
            }
            intfs |= DpuRead(d, base + 0xF4u);
        }
        for (ULONG i = 0; i < 4u; i++) {
            if (intfs & (1u << i)) {
                ULONG base = 0x34000u + i * 0x1000u;
                if (!d->Intf) d->Intf = base;
            }
        }
        if (d->Intf) {
            d->Platform.IntfTeCtrl284 = DpuRead(d, d->Intf + 0x284u);
            d->Platform.IntfTeSync288 = DpuRead(d, d->Intf + 0x288u);
            d->Platform.IntfAuto2B4 = DpuRead(d, d->Intf + 0x2B4u);
            /* Pure read-only frame rate measurement via INTF TX_FRAME counter over ~150 ms */
            ULONG f0 = ReadTxFrame(d);
            ULONGLONG t0 = PreciseTime();
            LARGE_INTEGER delay;
            delay.QuadPart = -1500000LL; /* 150 ms */
            KeDelayExecutionThread(KernelMode, FALSE, &delay);
            ULONG f1 = ReadTxFrame(d);
            ULONGLONG t1 = PreciseTime();
            ULONG df = (f1 >= f0) ? (f1 - f0) : 0u;
            d->Platform.ProbeFrameDelta = df;
            d->TeEdgeCount = df;
            if (df > 0u && t1 > t0) {
                d->Period = (t1 - t0) / df;
            }
        }
        MmUnmapIoSpace(d->Registers, QCDX_DPU_REGISTER_BYTES);
        d->Registers = NULL;
    }
    (VOID)RestoreAhb(&d->Platform);

    a->Dpu = d;
    a->DpuInitStatus = platStatus;
    QcdxTraceRecord(a, 0xF5u, d->Platform.Sctlr[0], d->Platform.Cbar[0],
                    d->Platform.Sctlr[1], (NTSTATUS)d->Platform.Cbar[1]);
    QcdxTraceRecord(a, 0xF6u, d->Platform.CbTtbr0Lo[0], d->Platform.CbTtbr0Hi[0],
                    d->Platform.CbTcr[0], (NTSTATUS)d->Platform.CbFsr[0]);
    QcdxTraceRecord(a, 0xF8u, d->Platform.IntfTeCtrl284, d->Platform.IntfTeSync288,
                    d->Platform.IntfAuto2B4, (NTSTATUS)d->Platform.ProbeFrameDelta);
    return STATUS_SUCCESS;
}

NTSTATUS QcdxDpuInitialize(QCDX_ADAPTER *a) {
    if (!a || !a->DisplayActive || !a->EnableDpuDirectScanout) {
        if (a) a->DpuInitStatus = STATUS_NOT_SUPPORTED;
        return STATUS_NOT_SUPPORTED;
    }
    if (a->Dpu) return STATUS_ALREADY_INITIALIZED;
    if (a->EnableDpuDirectScanout == 2u) {
        return QcdxDpuProbeReadOnly(a);
    }
    if (!a->Memory.Segment.Physical ||
        a->Memory.Segment.Physical > MAXULONG ||
        a->Memory.Segment.Size > (ULONGLONG)MAXULONG - a->Memory.Segment.Physical) {
        a->DpuInitStatus = STATUS_INVALID_ADDRESS;
        return STATUS_INVALID_ADDRESS;
    }

    QCDX_DPU *d = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*d), QCDX_TAG);
    if (!d) {
        a->DpuInitStatus = STATUS_INSUFFICIENT_RESOURCES;
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    d->Adapter = a;
    d->Period = 83333ULL; /* 120 Hz default (8.333 ms) */
    d->ActiveIsGop = TRUE;

    NTSTATUS status = PreparePlatform(a, &d->Platform);
    if (!NT_SUCCESS(status)) {
        a->DpuInitStatus = status;
        (VOID)RestoreAhb(&d->Platform);
        ExFreePoolWithTag(d, QCDX_TAG);
        return status;
    }

    a->Dpu = d;
    status = AcquireClocks(d);
    if (!NT_SUCCESS(status)) goto failed;

    PHYSICAL_ADDRESS p;
    p.QuadPart = 0xAE00000;
    d->Mdss = MmMapIoSpaceEx(p, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    p.QuadPart = 0xAE01000;
    d->Registers = MmMapIoSpaceEx(p, QCDX_DPU_REGISTER_BYTES, PAGE_READWRITE | PAGE_NOCACHE);
    p.QuadPart = (LONGLONG)QCDX_DPU_REGDMA_PHYS;
    d->RegDma = MmMapIoSpaceEx(p, QCDX_DPU_REGDMA_BYTES, PAGE_READWRITE | PAGE_NOCACHE);
    p.QuadPart = 0x15000000;
    d->Smmu = MmMapIoSpaceEx(p, 0x1000, PAGE_READONLY | PAGE_NOCACHE);
    if (!d->Mdss || !d->Registers || !d->Smmu) {
        status = STATUS_INSUFFICIENT_RESOURCES;
        goto failed;
    }
    if (d->RegDma) {
        PHYSICAL_ADDRESS low = {0}, high = {0}, boundary = {0};
        high.QuadPart = 0xFFFFFFFFLL;
        d->LutDmaVa = MmAllocateContiguousMemorySpecifyCache(
            QCDX_DPU_LUTDMA_BYTES, low, high, boundary, MmNonCached);
        if (d->LutDmaVa) {
            RtlZeroMemory(d->LutDmaVa, QCDX_DPU_LUTDMA_BYTES);
            d->LutDmaPa = (ULONGLONG)MmGetPhysicalAddress(d->LutDmaVa).QuadPart;
        }
    }
    d->OrigMdssUbwcStatic = READ_REGISTER_ULONG((PULONG)(d->Mdss + 0x144u));
    d->OrigMdssUbwcCtrl2 = READ_REGISTER_ULONG((PULONG)(d->Mdss + 0x150u));
    d->OrigMdssUbwcPred = READ_REGISTER_ULONG((PULONG)(d->Mdss + 0x154u));
    if (a->EnableDpuUbwc && a->ChipIdOverride == QCT_CHIP_ID_ADRENO_830 &&
        d->Platform.HwVersion == 0xC0000000u) {
        /*
         * SM8750 DPU 12.0 (UBWC 5.0, upstream Linux msm_mdss_setup_ubwc_dec_50):
         * Program UBWC_STATIC (+0x144 = 0x0000103E), CTRL_2 (+0x150 = 4, UBWC 5.0),
         * and PREDICTION_MODE (+0x154 = 1). Android keep-display handoff leaves
         * +0x144 at 0x0000000E and UEFI leaves +0x150 at 3, either of which causes
         * DPU12 UBWC tile decode errors (ubwcErr=0x00FF0001) on Adreno 830 buffers.
         */
        WRITE_REGISTER_ULONG((PULONG)(d->Mdss + 0x144u), 0x0000103Eu);
        WRITE_REGISTER_ULONG((PULONG)(d->Mdss + 0x150u), 4u);
        WRITE_REGISTER_ULONG((PULONG)(d->Mdss + 0x154u), 1u);
        KeMemoryBarrier();
        d->MdssUbwcUpdated = TRUE;
    }

    PLATFORM_LOCK_GUARD smmuGuard = {0};
    (VOID)PlatformLockAcquire(&smmuGuard, TRUE);
    status = VerifySmmuTranslation(d);
    PlatformLockRelease(&smmuGuard);
    if (!NT_SUCCESS(status)) goto failed;

    ULONGLONG firmware = (ULONGLONG)a->DisplayInfo.PhysicAddress.QuadPart;
    if (!firmware || firmware > MAXULONG) {
        status = STATUS_NOT_SUPPORTED;
        goto failed;
    }

    ULONG active = 0u, flush = 0u;
    for (ULONG i = 0; i < RTL_NUMBER_OF(PipeDescriptions); i++) {
        ULONG base = PipeDescriptions[i].Base;
        ULONG address = DpuRead(d, base + 0x14u);
        ULONG stride = DpuRead(d, base + 0x24u);
        if ((ULONGLONG)address < firmware || (ULONGLONG)address >= firmware + a->FramebufferSize ||
            (stride & 0xFFFFu) != a->DisplayInfo.Pitch) {
            continue;
        }
        if ((DpuRead(d, base + 0x30u) & 0xC0000000u) || DpuRead(d, base + 0x170u)) {
            status = STATUS_NOT_SUPPORTED;
            goto failed;
        }
        QCDX_DPU_PIPE *pipe = &d->Pipes[d->PipeCount++];
        pipe->Base = base;
        pipe->Offset = (ULONG)((ULONGLONG)address - firmware);
        pipe->OrigSrcSize = DpuRead(d, base + 0x00u);
        pipe->OrigImgSize = DpuRead(d, base + 0x04u);
        pipe->OrigSrcXy = DpuRead(d, base + 0x08u);
        pipe->PixelX = (pipe->OrigSrcXy & 0xFFFFu) + (pipe->Offset % a->DisplayInfo.Pitch) / 4u;
        pipe->PixelY = (pipe->OrigSrcXy >> 16) + (pipe->Offset / a->DisplayInfo.Pitch);
        pipe->OrigOutSize = DpuRead(d, base + 0x0Cu);
        pipe->OrigOutXy = DpuRead(d, base + 0x10u);
        pipe->OrigAddr0 = address;
        pipe->OrigAddr2 = DpuRead(d, base + 0x1Cu);
        pipe->OrigStride0 = stride;
        pipe->OrigStride1 = DpuRead(d, base + 0x28u);
        pipe->OrigFormat = DpuRead(d, base + 0x30u);
        pipe->OrigUnpack = DpuRead(d, base + 0x34u);
        pipe->OrigOpMode = DpuRead(d, base + 0x38u);
        pipe->OrigUbwcStatic44 = DpuRead(d, base + 0x44u);
        pipe->OrigFetchConfig48 = DpuRead(d, base + 0x48u);
        {
            static const ULONG swPixExtOffs[9] = {
                0x100u, 0x104u, 0x108u, 0x110u, 0x114u, 0x118u, 0x120u, 0x124u, 0x128u
            };
            for (ULONG k = 0; k < 9u; k++) {
                pipe->OrigSwPixExt[k] = DpuRead(d, base + swPixExtOffs[k]);
            }
            pipe->OrigScalerOp = DpuRead(d, base + 0xA04u);
        }
        active |= PipeDescriptions[i].Active;
        flush |= PipeDescriptions[i].Flush;
    }
    if (!d->PipeCount) {
        status = STATUS_NOT_SUPPORTED;
        goto failed;
    }

    ULONG intfs = 0u;
    for (ULONG i = 0; i < 6u; i++) {
        ULONG base = 0x15000u + i * 0x1000u;
        ULONG pipes = DpuRead(d, base + 0x12Cu);
        if (!(pipes & active)) continue;
        if (pipes & ~active) {
            status = STATUS_NOT_SUPPORTED;
            goto failed;
        }
        d->Ctls[d->CtlCount].Base = base;
        d->Ctls[d->CtlCount++].Mask = flush;
        intfs |= DpuRead(d, base + 0xF4u);
    }
    if (!d->CtlCount || !intfs) {
        status = STATUS_NOT_SUPPORTED;
        goto failed;
    }

    ULONG mixers = 0u;
    for (ULONG i = 0; i < d->CtlCount; i++) {
        d->OrigCtlActive[i] = DpuRead(d, d->Ctls[i].Base + 0x12Cu);
        d->OrigCtlFetchActive[i] = DpuRead(d, d->Ctls[i].Base + 0x0FCu);
        mixers |= DpuRead(d, d->Ctls[i].Base + 0x130u);
    }
    if (!(mixers & 1u) || (mixers & ~3u)) {
        status = STATUS_NOT_SUPPORTED;
        goto failed;
    }
    d->ActiveMixers = mixers;
    d->ActiveMpoBits = d->CtlCount ? (d->OrigCtlActive[0] & ((1u << 16) | (1u << 17))) : ((1u << 16) | (1u << 17));
    d->ActiveMpoStages = 1u;
    d->PpMask = 1u << 8;
    d->DscBpc = 8u;
    if (d->Platform.HwVersion == 0xC0000000u) {
        ULONG dscCommon = DpuRead(d, 0x80004u);
        ULONG dscEnc0   = DpuRead(d, 0x80100u);
        ULONG dscEnc4   = DpuRead(d, 0x80104u);
        ULONG bpcLo = (dscEnc0 != MAXULONG) ? (dscEnc0 & 0xFu) : 0u;
        ULONG bpcHi = (dscEnc4 != MAXULONG) ? ((dscEnc4 >> 8) & 0xFu) : 0u;
        if (bpcLo == 10u || bpcHi == 10u) {
            d->DscBpc = 10u;
        }
        a->DpuDscBpc = d->DscBpc;
        QcdxTraceRecord(a, 0xF7u, dscCommon, dscEnc0, dscEnc4, (NTSTATUS)d->DscBpc);
    }
    if (d->Platform.HwVersion == 0xC0000000u && d->PipeCount >= 1u) {
        static const ULONG lmBases[2] = {0x44000u, 0x45000u};
        ULONG p0Base = d->Pipes[0].Base;
        d->OrigPipeDangerLut = DpuRead(d, p0Base + 0x60u);
        d->OrigPipeSafeLut   = DpuRead(d, p0Base + 0x64u);
        d->OrigPipeQosCtrl   = DpuRead(d, p0Base + 0x6Cu);
        d->OrigPipeCreq0     = DpuRead(d, p0Base + 0x74u);
        d->OrigPipeCreq1     = DpuRead(d, p0Base + 0x78u);
        d->OrigPipeCdp       = DpuRead(d, p0Base + 0x134u);
        BOOLEAN vigOk = TRUE;
        BOOLEAN dmaMpoOk = TRUE;
        BOOLEAN cursorOk = (a->EnableHwCursor != 0u);
        d->OrigLmFoundStage = 0xFFu;
        for (ULONG m = 0; m < 2u; m++) {
            d->OrigLmOpMode[m] = DpuRead(d, lmBases[m] + 0x00u);
            d->OrigLmBgSel[m] = DpuRead(d, lmBases[m] + 0x14u);
            d->OrigLmBorder0[m] = DpuRead(d, lmBases[m] + 0x1Cu);
            d->OrigLmBorder1[m] = DpuRead(d, lmBases[m] + 0x20u);
            for (ULONG s = 0; s < 11u; s++) {
                ULONG off = 0x40u + s * 0x30u;
                d->OrigLmAllOp[m][s] = DpuRead(d, lmBases[m] + off + 0x00u);
                d->OrigLmAllSel[m][s] = DpuRead(d, lmBases[m] + off + 0x04u);
                d->OrigLmAllConst[m][s] = DpuRead(d, lmBases[m] + off + 0x08u);
            }
            d->OrigLmStage0Op[m] = d->OrigLmAllOp[m][0];
            d->OrigLmStage0Sel[m] = d->OrigLmAllSel[m][0];
            d->OrigLmStage0Const[m] = d->OrigLmAllConst[m][0];
            d->OrigLmStage1Op[m] = d->OrigLmAllOp[m][1];
            d->OrigLmStage1Sel[m] = d->OrigLmAllSel[m][1];
            d->OrigLmStage1Const[m] = d->OrigLmAllConst[m][1];
            d->OrigLmStage2Op[m] = d->OrigLmAllOp[m][2];
            d->OrigLmStage2Sel[m] = d->OrigLmAllSel[m][2];
            d->OrigLmStage2Const[m] = d->OrigLmAllConst[m][2];
            if (DpuRead(d, PipeDescriptions[2u + m].Base + 0x30u) == MAXULONG) {
                vigOk = FALSE;
            }
            if (DpuRead(d, PipeDescriptions[4u + m].Base + 0x30u) == MAXULONG ||
                DpuRead(d, PipeDescriptions[6u + m].Base + 0x30u) == MAXULONG) {
                dmaMpoOk = FALSE;
            }
            if (DpuRead(d, PipeDescriptions[8u + m].Base + 0x30u) == MAXULONG) {
                cursorOk = FALSE;
            }
        }
        for (ULONG s = 0; s < 11u; s++) {
            ULONG s0 = d->OrigLmAllSel[0][s] & 0xFFFFu;
            ULONG s1 = d->OrigLmAllSel[1][s] & 0xFFFFu;
            if (s0 != 0xC0C0u || s1 != 0xC0C0u) {
                d->OrigLmFoundStage = s;
                d->OrigLmFoundSel0 = s0;
                d->OrigLmFoundSel1 = s1;
                break;
            }
        }
        for (ULONG v = 0; v < 4u; v++) {
            d->OrigVigClkCtrl[v] = DpuRead(d, PipeDescriptions[v].Base + 0x330u);
            d->OrigDmaClkCtrl[v] = DpuRead(d, PipeDescriptions[4u + v].Base + 0x330u);
        }
        d->OrigDma4ClkCtrl = DpuRead(d, PipeDescriptions[8].Base + 0x330u);
        {
            ULONG leftW = (d->PipeCount >= 2u && d->Pipes[0].OrigOutSize)
                          ? (d->Pipes[0].OrigOutSize & 0xFFFFu)
                          : (a->DisplayInfo.Width / 2u);
            BOOLEAN lm1Split = (d->OrigLmOpMode[1] & 0x80000000u) != 0u;
            BOOLEAN sameDualSel = ((d->OrigLmStage0Sel[0] & 0xFFFFu) == (d->OrigLmStage0Sel[1] & 0xFFFFu)) &&
                                  ((d->OrigLmStage0Sel[0] & 0xFF00u) != 0xC000u);
            BOOLEAN globalOutX = (d->PipeCount >= 2u && (d->Pipes[1].OrigOutXy & 0xFFFFu) >= leftW);
            d->SourceSplit = lm1Split || sameDualSel || globalOutX;
        }
        d->OverlayPipesValid = vigOk;
        d->DmaMpoPipesValid = vigOk && dmaMpoOk;
        if (cursorOk) {
            PHYSICAL_ADDRESS low = {0}, high = {0}, boundary = {0};
            high.QuadPart = 0xFFFFFFFFLL;
            d->CursorDmaVa = MmAllocateContiguousMemorySpecifyCache(
                QCDX_DPU_CURSOR_DMA_BYTES, low, high, boundary, MmNonCached);
            d->CursorRawBgra = ExAllocatePool2(POOL_FLAG_NON_PAGED, QCDX_DPU_CURSOR_SLOT_BYTES, QCDX_TAG);
            if (d->CursorDmaVa && d->CursorRawBgra) {
                RtlZeroMemory(d->CursorDmaVa, QCDX_DPU_CURSOR_DMA_BYTES);
                RtlZeroMemory(d->CursorRawBgra, QCDX_DPU_CURSOR_SLOT_BYTES);
                d->CursorDmaPa = (ULONGLONG)MmGetPhysicalAddress(d->CursorDmaVa).QuadPart;
                if (d->CursorDmaPa && d->CursorDmaPa <= (ULONGLONG)MAXULONG - QCDX_DPU_CURSOR_DMA_BYTES) {
                    d->CursorPipesValid = TRUE;
                }
            }
        }
        /* Probe SM8750 SSPP FP16 (+0x200) / UCSC (+0x700) / LM0..1 Stage0 Sel (+0x44) / LM0 Stage2 (+0xA0) */
        ULONG vig0Fp16 = DpuRead(d, PipeDescriptions[0].Base + 0x200u);
        ULONG vig0Ucsc = DpuRead(d, PipeDescriptions[0].Base + 0x700u);
        a->OrigVig0Fp16 = vig0Fp16;
        a->OrigVig0Ucsc = vig0Ucsc;
        QcdxTraceRecord(a, 0xFDu, vig0Fp16, vig0Ucsc,
                        ((d->OrigLmStage0Sel[0] & 0xFFFFu) << 16) | (d->OrigLmStage0Sel[1] & 0xFFFFu),
                        (NTSTATUS)((d->OrigLmStage2Op[0] & 0xFFFF0000u) |
                                   (d->CursorPipesValid ? 1u : 0u) |
                                   (d->OverlayPipesValid ? 2u : 0u) |
                                   (d->DmaMpoPipesValid ? 4u : 0u)));
    }

    for (ULONG i = 0; i < 4u; i++) {
        if (intfs & (1u << i)) {
            ULONG base = 0x34000u + i * 0x1000u;
            if (!(DpuRead(d, base + 0x284u) & 1u) ||
                (DpuRead(d, base + 0x288u) & 0x180000u) != 0x180000u) {
                status = STATUS_NOT_SUPPORTED;
                goto failed;
            }
            if (!d->Intf) d->Intf = base;
            d->AutoRefresh |= DpuRead(d, base + 0x2B4u) & 0x80000000u;
        }
    }
    if (!d->Intf || DpuRead(d, d->Intf + 0x2B4u) != 0x80000001u ||
        !(DpuRead(d, d->Intf + 0x284u) & 1u) ||
        (DpuRead(d, d->Intf + 0x288u) & 0x180000u) != 0x180000u) {
        status = STATUS_DEVICE_NOT_READY;
        goto failed;
    }
    d->OrigAutoRefresh = DpuRead(d, d->Intf + 0x2B4u);

    /* Prove live hardware frame & TE edge counters before enabling DPU backend */
    ULONG initial = ReadTxFrame(d);
    ULONGLONG deadline = PreciseTime() + 1500000ULL;
    LARGE_INTEGER pause;
    pause.QuadPart = -10000LL;
    do {
        KeDelayExecutionThread(KernelMode, FALSE, &pause);
        d->Frame = ReadTxFrame(d);
    } while (d->Frame == initial && PreciseTime() < deadline);
    if (d->Frame == initial) {
        status = STATUS_IO_TIMEOUT;
        goto failed;
    }

    DpuWrite(d, d->Intf + 0x808u, 8u);
    ULONG edges = 0u;
    ULONGLONG firstEdge = 0ULL, secondEdge = 0ULL;
    deadline = PreciseTime() + 1500000ULL;
    do {
        KeDelayExecutionThread(KernelMode, FALSE, &pause);
        if (DpuRead(d, d->Intf + 0x804u) & 8u) {
            DpuWrite(d, d->Intf + 0x808u, 8u);
            ULONGLONG t = PreciseTime();
            if (!edges) firstEdge = t;
            else secondEdge = t;
            edges++;
        }
    } while (edges < 2u && PreciseTime() < deadline);
    if (edges < 2u) {
        status = STATUS_IO_TIMEOUT;
        goto failed;
    }
    if (secondEdge > firstEdge && (secondEdge - firstEdge) >= 60000ULL && (secondEdge - firstEdge) <= 500000ULL) {
        d->Period = secondEdge - firstEdge;
    }

    d->Frame = 0u;
    d->TeCounter = 0u;
    d->CurTxFrame = ReadTxFrame(d);
    d->Timer = ExAllocateTimer(DpuTimerPoll, d, EX_TIMER_HIGH_RESOLUTION);
    if (!d->Timer) {
        status = STATUS_INSUFFICIENT_RESOURCES;
        goto failed;
    }

    d->Vsync = InterlockedCompareExchange(&a->VsyncEnabled, 0, 0);
    d->PollBegin = PreciseTime();
    d->ClockAdded |= d->Platform.AddedAhb << 1;
    d->Platform.AddedAhb = 0u;
    InterlockedExchange(&d->Enabled, 1);
    InterlockedExchange(&d->TimerActive, 1);
    DpuSetTimerExact(d->Timer, -10000LL);

    a->DpuInitStatus = STATUS_SUCCESS;
    QcdxTraceRecord(a, 0xF3u, d->PipeCount, d->Intf, (uint32_t)d->Period, STATUS_SUCCESS);
    return STATUS_SUCCESS;

failed:
    a->DpuInitStatus = status;
    QcdxTraceRecord(a, 0xF3u, d->Platform.ProofMask, d->PipeCount, d->Intf, status);
    (VOID)QcdxDpuStop(a);
    return status;
}

typedef struct {
    QCDX_ADAPTER *Adapter;
    QCDX_DPU *Dpu;
    BOOLEAN Retire;
} QCDX_DPU_STOP_ACCESS;

static BOOLEAN StopAccessCallback(PVOID context) {
    QCDX_DPU_STOP_ACCESS *access = context;
    if (access->Adapter->Dpu != access->Dpu) return FALSE;
    if (access->Retire) access->Adapter->Dpu = NULL;
    else InterlockedExchange(&access->Dpu->Stopping, 1);
    return TRUE;
}

static NTSTATUS SynchronizeStop(QCDX_ADAPTER *a, QCDX_DPU *d, BOOLEAN retire) {
    QCDX_DPU_STOP_ACCESS access = {a, d, retire};
    BOOLEAN result = FALSE;
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    NTSTATUS status = a->Dxgk.DxgkCbSynchronizeExecution(
        a->Dxgk.DeviceHandle, StopAccessCallback, &access, 0, &result);
    KeReleaseSpinLock(&a->QueueLock, old);
    if (!NT_SUCCESS(status)) {
        StopAccessCallback(&access);
        return STATUS_SUCCESS;
    }
    return result ? STATUS_SUCCESS : STATUS_DEVICE_BUSY;
}

NTSTATUS QcdxDpuStop(QCDX_ADAPTER *a) {
    if (!a) return STATUS_SUCCESS;
    QCDX_DPU *d = a->Dpu;
    if (!d) return STATUS_SUCCESS;

    (VOID)SynchronizeStop(a, d, FALSE);
    if (d->Timer) {
        ExDeleteTimer(d->Timer, TRUE, TRUE, NULL);
        d->Timer = NULL;
    }
    RestoreTxGate(d);
    if (d->Registers && d->Intf && d->OrigAutoRefresh) {
        DpuWrite(d, d->Intf + 0x2B4u, d->OrigAutoRefresh);
        KeMemoryBarrier();
    }
    if (d->Registers && d->PipeCount && !d->Restored) {
        /* Copy last linear scanout image to GOP framebuffer before restoring GOP address */
        if (!d->ActiveIsGop && !d->ActiveIsTiled && a->Framebuffer && a->ScanoutCpu &&
            a->ScanoutSegment == 1u && a->ScanoutPitch >= a->DisplayInfo.Width * 4u) {
            SIZE_T rowBytes = (SIZE_T)a->DisplayInfo.Width * 4u;
            for (ULONG y = 0; y < a->DisplayInfo.Height; y++) {
                RtlCopyMemory(a->Framebuffer + (SIZE_T)y * a->DisplayInfo.Pitch,
                              a->ScanoutCpu + (SIZE_T)y * a->ScanoutPitch,
                              rowBytes);
            }
            KeMemoryBarrier();
        }
        QcdxDpuRestoreRegisters(a);
        ULONG frame = ReadTxFrame(d);
        ULONGLONG end = KeQueryInterruptTime() + 1000000ULL;
        LARGE_INTEGER delay;
        delay.QuadPart = -10000LL;
        while (KeQueryInterruptTime() < end && (ReadTxFrame(d) == frame || !FlushComplete(d))) {
            KeDelayExecutionThread(KernelMode, FALSE, &delay);
        }
        d->Restored = TRUE;
    }
    (VOID)ReleaseClocks(d);
    (VOID)RestoreAhb(&d->Platform);
    (VOID)SynchronizeStop(a, d, TRUE);
    if (d->PendingColor) {
        ExFreePoolWithTag(d->PendingColor, QCDX_TAG);
        d->PendingColor = NULL;
    }
    if (d->RetiredColor) {
        ExFreePoolWithTag(d->RetiredColor, QCDX_TAG);
        d->RetiredColor = NULL;
    }
    if (d->RegSnap) {
        ExFreePoolWithTag(d->RegSnap, QCDX_TAG);
        d->RegSnap = NULL;
    }
    if (d->CursorRawBgra) {
        ExFreePoolWithTag(d->CursorRawBgra, QCDX_TAG);
        d->CursorRawBgra = NULL;
    }
    if (d->CursorDmaVa) {
        MmFreeContiguousMemorySpecifyCache(d->CursorDmaVa, QCDX_DPU_CURSOR_DMA_BYTES, MmNonCached);
        d->CursorDmaVa = NULL;
        d->CursorDmaPa = 0ULL;
    }
    if (d->LutDmaVa) {
        MmFreeContiguousMemorySpecifyCache(d->LutDmaVa, QCDX_DPU_LUTDMA_BYTES, MmNonCached);
        d->LutDmaVa = NULL;
        d->LutDmaPa = 0ULL;
    }
    if (d->RegDma) MmUnmapIoSpace(d->RegDma, QCDX_DPU_REGDMA_BYTES);
    if (d->Mdss) MmUnmapIoSpace(d->Mdss, PAGE_SIZE);
    if (d->Registers) MmUnmapIoSpace(d->Registers, QCDX_DPU_REGISTER_BYTES);
    if (d->Smmu) MmUnmapIoSpace(d->Smmu, 0x1000);
    ExFreePoolWithTag(d, QCDX_TAG);
    return STATUS_SUCCESS;
}

VOID QcdxDpuPreparePanelOff(QCDX_ADAPTER *a) {
    if (!a || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    QCDX_DPU *d = a->Dpu;
    if (!d || !d->Enabled || d->Stopping) return;
    /*
     * Wait for any in-flight DPU command-mode commit to finish before DSI 0x28 Display Off.
     * At LTPO 10 Hz (100 ms TE) or 1 Hz (1000 ms TE), 35 ms is shorter than one frame period
     * and causes DadaPanelPower(FALSE) to collide with an active DSI DMA transfer.
     */
    ULONGLONG waitSpan = 2000000ULL; /* 200 ms floor */
    ULONGLONG period = d->Period;
    if (period > 0ULL) {
        ULONGLONG twoFrames = period * 2ULL + 200000ULL;
        if (twoFrames > waitSpan) waitSpan = twoFrames;
    }
    if (waitSpan > 15000000ULL) waitSpan = 15000000ULL; /* cap at 1.5 s */
    ULONGLONG deadline = KeQueryInterruptTime() + waitSpan;
    LARGE_INTEGER delay;
    delay.QuadPart = -10000LL; /* 1 ms */
    while (d->TxState != 0u && d->TxState != 4u && d->Enabled && !d->Stopping &&
           KeQueryInterruptTime() < deadline) {
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
    }
}

static BOOLEAN DpuSyncBarrier(PVOID context) {
    UNREFERENCED_PARAMETER(context);
    return TRUE;
}

VOID QcdxDpuSuspendForClockGate(QCDX_ADAPTER *a) {
    if (!a || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    InterlockedExchange(&a->MdssClocksGated, 1);
    KeMemoryBarrier();
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    QCDX_DPU *d = a->Dpu;
    if (d && d->Timer) {
        (VOID)ExCancelTimer(d->Timer, NULL);
    }
    KeReleaseSpinLock(&a->QueueLock, old);
    if (a->Dxgk.DeviceHandle && a->Dxgk.DxgkCbSynchronizeExecution) {
        BOOLEAN synced = FALSE;
        (VOID)a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, DpuSyncBarrier, a, 0, &synced);
    }
    /* Wait 2 ms so any in-flight DpuTimerPoll callback has exited past all DPU MMIO reads. */
    LARGE_INTEGER delay;
    delay.QuadPart = -20000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &delay);
}

/*
 * Exact whitelist of proven-safe SM8750 MDSS_TOP + DPU 12.0 registers for
 * MDSS_CORE_GDSC collapse & cold restore (EnableMdssGating = 4/5).
 * Avoids all continuous range scans across MDP_TOP / SSPP to guarantee zero
 * hits on unmapped or XPU/TZ-protected sub-registers.
 */
static const ULONG kMdssTopSnapOffs[] = {
    0x144u, 0x150u, 0x154u
};

static const ULONG kDpuExactOffs[] = {
    /* MDP_TOP (exact Android msm_drm.ko offsets: INTF_SEL, INTR_EN, CLK_CTRL, VSYNC_SEL 0x410..0x42C) */
    0x00004u, 0x00010u, 0x002BCu,
    0x002F4u, 0x002F8u, 0x00330u, 0x00334u, 0x00338u, 0x0033Cu,
    0x00348u, 0x0034Cu, 0x00370u, 0x00374u, 0x0037Cu, 0x003F0u,
    0x00408u, 0x00410u, 0x00414u, 0x00418u, 0x00428u, 0x0042Cu,
    /* INTF_1 (0x35000, command-mode + VSYNC/TE 0x200..0x2EC, len 0x4BC) */
    0x35000u, 0x35004u, 0x35008u, 0x3500Cu, 0x35014u, 0x3501Cu, 0x35024u,
    0x3502Cu, 0x35034u, 0x3503Cu, 0x35040u, 0x35044u, 0x35048u, 0x3504Cu,
    0x35050u, 0x35060u, 0x35064u, 0x35068u, 0x35090u, 0x350A8u,
    0x35200u, 0x35204u, 0x35208u, 0x3520Cu, 0x35210u, 0x35214u, 0x35218u, 0x3521Cu,
    0x35220u, 0x35224u, 0x35228u, 0x3522Cu, 0x35230u, 0x35234u, 0x35238u, 0x3523Cu,
    0x35240u, 0x35244u, 0x35248u, 0x3524Cu, 0x35250u, 0x35254u, 0x35258u, 0x3525Cu,
    0x35260u, 0x35264u, 0x35268u, 0x3526Cu, 0x35270u, 0x35274u, 0x35278u, 0x3527Cu,
    0x35280u, 0x35284u, 0x35288u, 0x3528Cu, 0x35290u, 0x35294u, 0x35298u,
    0x3529Cu, 0x352A0u, 0x352A4u, 0x352A8u, 0x352ACu, 0x352B0u, 0x352B4u,
    0x352B8u, 0x352BCu, 0x352C0u, 0x352C4u, 0x352C8u, 0x352CCu, 0x352D0u,
    0x352D4u, 0x352D8u, 0x352DCu, 0x352E0u, 0x352E4u, 0x352E8u, 0x352ECu,
    /* MERGE_3D_0 (0x4E000) */
    0x4E000u, 0x4E004u,
    /* PP_0 / PP_1 active width (+0x1C) + DSC enable (+0xA0) + DSC setup (+0xC8) + dither (+0xE0..+0xF8) */
    0x6901Cu, 0x690A0u, 0x690C8u, 0x690E0u, 0x690E4u, 0x690E8u, 0x690ECu, 0x690F0u, 0x690F4u, 0x690F8u,
    0x6A01Cu, 0x6A0A0u, 0x6A0C8u, 0x6A0E0u, 0x6A0E4u, 0x6A0E8u, 0x6A0ECu, 0x6A0F0u, 0x6A0F4u, 0x6A0F8u,
    /* DCE_0 common (0x80000 = DSC_CMN_MAIN_CNF = 0x83: split + multiplex!) + ctl0/ctl1 */
    0x80000u, 0x80004u,
    0x80F00u, 0x80F04u, 0x80F08u, 0x80F0Cu,
    0x80F80u, 0x80F84u, 0x80F88u, 0x80F8Cu,
};

static const ULONG kDpuSsppExactOffs[] = {
    0x000u, 0x004u, 0x008u, 0x00Cu, 0x010u, 0x014u, 0x018u, 0x01Cu, 0x020u,
    0x024u, 0x028u, 0x02Cu, 0x030u, 0x034u, 0x038u, 0x03Cu,
    0x044u, 0x048u, 0x050u, 0x054u,
    0x100u, 0x104u, 0x108u, 0x110u, 0x114u, 0x118u, 0x120u, 0x124u, 0x128u,
    0x130u, 0x134u, 0x140u, 0x144u, 0x148u, 0x14Cu, 0x150u, 0x154u,
    0x200u, 0x204u, 0x208u, 0x20Cu, 0x210u, 0x214u, 0x218u, 0x21Cu, 0x220u, 0x224u, 0x228u,
};

#define QCDX_DPU_SNAP_MAX_PIPES  10u
#define QCDX_DPU_DSC_ENC_WORDS   (0x9Cu / 4u) /* 0x000..0x098 (incl. RC_MAX_QP_2 & RC_RANGE_BPG_OFFSETS_0..2) */
#define QCDX_DPU_SPR_WORDS       (0x200u / 4u) /* SPR_0 0x69400..0x695FC, SPR_1 0x6A400..0x6A5FC (sun-sde-common.dtsi) */
#define QCDX_DPU_CTL0_WORDS      (0x144u / 4u) /* CTL_0 0x15000..0x15140 (includes LAYER_0/1 + EXT + ACTIVE) */

typedef struct {
    BOOLEAN Valid;
    ULONG MdssTop[RTL_NUMBER_OF(kMdssTopSnapOffs)];
    ULONG Ctl0[QCDX_DPU_CTL0_WORDS];
    ULONG ExactVals[RTL_NUMBER_OF(kDpuExactOffs)];
    ULONG DscEnc0[QCDX_DPU_DSC_ENC_WORDS];
    ULONG DscEnc1[QCDX_DPU_DSC_ENC_WORDS];
    ULONG Spr0[QCDX_DPU_SPR_WORDS];
    ULONG Spr1[QCDX_DPU_SPR_WORDS];
    ULONG LmHdr[2][7];        /* LM_0/1: 0x00, 0x04, 0x08, 0x10, 0x14, 0x1C, 0x20 */
    ULONG LmStages[2][11][3]; /* LM_0/1 stages 0..10: +0x00, +0x04, +0x08 */
    ULONG PipeCount;
    ULONG PipeBases[QCDX_DPU_SNAP_MAX_PIPES];
    ULONG PipeRegs[QCDX_DPU_SNAP_MAX_PIPES][RTL_NUMBER_OF(kDpuSsppExactOffs)];
} QCDX_DPU_REG_SNAP;

BOOLEAN QcdxDpuSaveSnapshot(QCDX_ADAPTER *a) {
    if (!a) return FALSE;
    QCDX_DPU *d = a->Dpu;
    if (!d || !d->Enabled || !d->Mdss || !d->Registers) return FALSE;

    QCDX_DPU_REG_SNAP *snap = (QCDX_DPU_REG_SNAP *)d->RegSnap;
    if (!snap) {
        snap = (QCDX_DPU_REG_SNAP *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*snap), QCDX_TAG);
        if (!snap) return FALSE;
        d->RegSnap = snap;
    }
    RtlZeroMemory(snap, sizeof(*snap));

    for (ULONG i = 0; i < RTL_NUMBER_OF(kMdssTopSnapOffs); i++) {
        snap->MdssTop[i] = READ_REGISTER_ULONG((PULONG)(d->Mdss + kMdssTopSnapOffs[i]));
    }
    for (ULONG w = 0; w < QCDX_DPU_CTL0_WORDS; w++) {
        snap->Ctl0[w] = DpuRead(d, 0x15000u + w * 4u);
    }
    for (ULONG i = 0; i < RTL_NUMBER_OF(kDpuExactOffs); i++) {
        snap->ExactVals[i] = DpuRead(d, kDpuExactOffs[i]);
    }
    for (ULONG w = 0; w < QCDX_DPU_DSC_ENC_WORDS; w++) {
        snap->DscEnc0[w] = DpuRead(d, 0x80100u + w * 4u);
        snap->DscEnc1[w] = DpuRead(d, 0x80200u + w * 4u);
    }
    for (ULONG w = 0; w < QCDX_DPU_SPR_WORDS; w++) {
        snap->Spr0[w] = DpuRead(d, 0x69400u + w * 4u);
        snap->Spr1[w] = DpuRead(d, 0x6A400u + w * 4u);
    }

    static const ULONG lmBases[2] = { 0x44000u, 0x45000u };
    static const ULONG lmHdrOffs[7] = { 0x00u, 0x04u, 0x08u, 0x10u, 0x14u, 0x1Cu, 0x20u };
    for (ULONG m = 0; m < 2u; m++) {
        for (ULONG k = 0; k < 7u; k++) {
            snap->LmHdr[m][k] = DpuRead(d, lmBases[m] + lmHdrOffs[k]);
        }
        for (ULONG s = 0; s < 11u; s++) {
            ULONG off = 0x40u + s * 0x30u;
            snap->LmStages[m][s][0] = DpuRead(d, lmBases[m] + off + 0x00u);
            snap->LmStages[m][s][1] = DpuRead(d, lmBases[m] + off + 0x04u);
            snap->LmStages[m][s][2] = DpuRead(d, lmBases[m] + off + 0x08u);
        }
    }

    ULONG pipeCount = min(d->PipeCount, QCDX_DPU_SNAP_MAX_PIPES);
    snap->PipeCount = pipeCount;
    for (ULONG p = 0; p < pipeCount; p++) {
        ULONG base = d->Pipes[p].Base;
        snap->PipeBases[p] = base;
        for (ULONG k = 0; k < RTL_NUMBER_OF(kDpuSsppExactOffs); k++) {
            snap->PipeRegs[p][k] = DpuRead(d, base + kDpuSsppExactOffs[k]);
        }
    }
    snap->Valid = TRUE;
    return TRUE;
}

VOID QcdxDpuRestoreSnapshot(QCDX_ADAPTER *a) {
    if (!a) return;
    QCDX_DPU *d = a->Dpu;
    if (!d || !d->Enabled || !d->Mdss || !d->Registers) return;
    QCDX_DPU_REG_SNAP *snap = (QCDX_DPU_REG_SNAP *)d->RegSnap;
    if (!snap || !snap->Valid) return;

    /* 1. Restore MDSS_TOP (UBWC static/ctrl/prediction) & VBIF_RT memtype/ashared BEFORE any DPU fetch */
    for (ULONG i = 0; i < RTL_NUMBER_OF(kMdssTopSnapOffs); i++) {
        if (snap->MdssTop[i] != MAXULONG) {
            WRITE_REGISTER_ULONG((PULONG)(d->Mdss + kMdssTopSnapOffs[i]), snap->MdssTop[i]);
        }
    }
    if (d->MdssUbwcUpdated) {
        WRITE_REGISTER_ULONG((PULONG)(d->Mdss + 0x144u), 0x0000103Eu);
        WRITE_REGISTER_ULONG((PULONG)(d->Mdss + 0x150u), 4u);
        WRITE_REGISTER_ULONG((PULONG)(d->Mdss + 0x154u), 1u);
    }
    {
        PHYSICAL_ADDRESS vbifPa;
        vbifPa.QuadPart = 0x0AEB0000ULL;
        PUCHAR vbif = (PUCHAR)MmMapIoSpaceEx(vbifPa, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
        if (vbif) {
            WRITE_REGISTER_ULONG((PULONG)(vbif + 0x160u), 0x33333333u); /* VBIF_OUT_AXI_AMEMTYPE_CONF0 */
            WRITE_REGISTER_ULONG((PULONG)(vbif + 0x164u), 0x33333333u); /* VBIF_OUT_AXI_AMEMTYPE_CONF1 */
            WRITE_REGISTER_ULONG((PULONG)(vbif + 0x170u), 0x00000000u); /* VBIF_OUT_AXI_ASHARED */
            WRITE_REGISTER_ULONG((PULONG)(vbif + 0x174u), 0x00000000u); /* VBIF_OUT_AXI_AINNER */
            WRITE_REGISTER_ULONG((PULONG)(vbif + 0x19Cu), 0xFFFFFFFFu); /* VBIF_ERR_CLR */
            KeMemoryBarrier();
            MmUnmapIoSpace(vbif, PAGE_SIZE);
        }
    }
    KeMemoryBarrier();

    /* 2. Restore full CTL_0 (0x15000..0x15140: LAYER_0/1, EXT, TOP, ACTIVE; skip triggers/reset/flush) */
    for (ULONG w = 0; w < QCDX_DPU_CTL0_WORDS; w++) {
        ULONG off = w * 4u;
        if (off == 0x018u || off == 0x01Cu || off == 0x020u || off == 0x030u ||
            off == 0x100u || off == 0x104u || off == 0x108u || off == 0x10Cu ||
            off == 0x110u || off == 0x114u || off == 0x128u) {
            continue;
        }
        if (snap->Ctl0[w] != MAXULONG) {
            DpuWrite(d, 0x15000u + off, snap->Ctl0[w]);
        }
    }

    /* 3. Restore exact DPU regs (deferring INTF_1 enable/TE-enable 0x210/0x280/0x284/0x288/0x290 until last) */
    ULONG intf0Val = 0u, intfTe210Val = 0u, intfTeEnVal = 0u, intfTe284Val = 0u, intfTe288Val = 0u, intfTe290Val = 0u;
    BOOLEAN hasIntf0 = FALSE, hasIntfTe210 = FALSE, hasIntfTeEn = FALSE, hasIntfTe284 = FALSE, hasIntfTe288 = FALSE, hasIntfTe290 = FALSE;
    for (ULONG i = 0; i < RTL_NUMBER_OF(kDpuExactOffs); i++) {
        ULONG addr = kDpuExactOffs[i];
        ULONG val = snap->ExactVals[i];
        if (addr == 0x35000u) { intf0Val = val; hasIntf0 = TRUE; continue; }
        if (addr == 0x35210u) { intfTe210Val = val; hasIntfTe210 = TRUE; continue; }
        if (addr == 0x35280u) { intfTeEnVal = val; hasIntfTeEn = TRUE; continue; }
        if (addr == 0x35284u) { intfTe284Val = val; hasIntfTe284 = TRUE; continue; }
        if (addr == 0x35288u) { intfTe288Val = val; hasIntfTe288 = TRUE; continue; }
        if (addr == 0x35290u) { intfTe290Val = val; hasIntfTe290 = TRUE; continue; }
        if (addr == 0x35298u || addr == 0x352ACu || addr == 0x352B0u) continue;
        if (addr == 0x352B4u && val != MAXULONG) val &= ~0x80000000u; /* keep autorefresh disabled on wake */
        if (val != MAXULONG) {
            DpuWrite(d, addr, val);
        }
    }

    /* 4. Restore DCE_0 enc0 & enc1 and DSPP_0/1 SPR (Pentile 4:2:2 packing for DSC Native 4:2:2) */
    for (ULONG w = 0; w < QCDX_DPU_DSC_ENC_WORDS; w++) {
        if (snap->DscEnc0[w] != MAXULONG) DpuWrite(d, 0x80100u + w * 4u, snap->DscEnc0[w]);
        if (snap->DscEnc1[w] != MAXULONG) DpuWrite(d, 0x80200u + w * 4u, snap->DscEnc1[w]);
    }
    for (ULONG w = 1u; w < QCDX_DPU_SPR_WORDS; w++) {
        if (snap->Spr0[w] != MAXULONG) DpuWrite(d, 0x69400u + w * 4u, snap->Spr0[w]);
        if (snap->Spr1[w] != MAXULONG) DpuWrite(d, 0x6A400u + w * 4u, snap->Spr1[w]);
    }

    /* 5. Restore LM_0 & LM_1 */
    static const ULONG lmBases[2] = { 0x44000u, 0x45000u };
    static const ULONG lmHdrOffs[7] = { 0x00u, 0x04u, 0x08u, 0x10u, 0x14u, 0x1Cu, 0x20u };
    for (ULONG m = 0; m < 2u; m++) {
        for (ULONG k = 0; k < 7u; k++) {
            if (snap->LmHdr[m][k] != MAXULONG) DpuWrite(d, lmBases[m] + lmHdrOffs[k], snap->LmHdr[m][k]);
        }
        for (ULONG s = 0; s < 11u; s++) {
            ULONG off = 0x40u + s * 0x30u;
            if (snap->LmStages[m][s][0] != MAXULONG) DpuWrite(d, lmBases[m] + off + 0x00u, snap->LmStages[m][s][0]);
            if (snap->LmStages[m][s][1] != MAXULONG) DpuWrite(d, lmBases[m] + off + 0x04u, snap->LmStages[m][s][1]);
            if (snap->LmStages[m][s][2] != MAXULONG) DpuWrite(d, lmBases[m] + off + 0x08u, snap->LmStages[m][s][2]);
        }
    }

    /* 6. Restore active SSPP pipes & clear any latched UBWC error status */
    for (ULONG p = 0; p < snap->PipeCount && p < QCDX_DPU_SNAP_MAX_PIPES; p++) {
        ULONG base = snap->PipeBases[p];
        for (ULONG k = 0; k < RTL_NUMBER_OF(kDpuSsppExactOffs); k++) {
            ULONG val = snap->PipeRegs[p][k];
            if (val != MAXULONG) {
                DpuWrite(d, base + kDpuSsppExactOffs[k], val);
            }
        }
        DpuWrite(d, base + 0x138u, 0x80000000u);
    }
    KeMemoryBarrier();

    /* 7. Re-enable INTF_1 TE in exact Android sde_hw_intf_setup_te_config + enable_te order */
    if (hasIntfTeEn && intfTeEnVal != MAXULONG) DpuWrite(d, 0x35280u, intfTeEnVal);
    if (hasIntfTe288 && intfTe288Val != MAXULONG) DpuWrite(d, 0x35288u, intfTe288Val);
    if (hasIntfTe290 && intfTe290Val != MAXULONG) DpuWrite(d, 0x35290u, intfTe290Val);
    if (hasIntfTe284 && intfTe284Val != MAXULONG) DpuWrite(d, 0x35284u, intfTe284Val);
    if (hasIntfTe210 && intfTe210Val != MAXULONG) DpuWrite(d, 0x35210u, intfTe210Val);
    if (hasIntf0 && intf0Val != MAXULONG && intf0Val != 0u) DpuWrite(d, 0x35000u, intf0Val);
    KeMemoryBarrier();

    /* 8. Arm double-buffered CTL_0 / INTF_1 / PERIPH / MERGE_3D_0 / DSC_0,1 / LM_0,1 / SSPP flush.
     *    Exact Xiaomi 15 dada-v-oss sde_hw_ctl.c offsets:
     *      0x100 = CTL_MERGE_3D_FLUSH (bit 23)
     *      0x104 = CTL_DSC_FLUSH      (bit 22)
     *      0x110 = CTL_INTF_FLUSH     (bit 31)
     *      0x128 = CTL_PERIPH_FLUSH   (bit 30) */
    ULONG intfAct = DpuRead(d, 0x150F4u);
    ULONG m3dAct  = DpuRead(d, 0x150E4u);
    ULONG dscAct  = DpuRead(d, 0x150E8u);
    if (m3dAct  != MAXULONG && m3dAct  != 0u) DpuWrite(d, 0x15100u, m3dAct);
    if (dscAct  != MAXULONG && dscAct  != 0u) DpuWrite(d, 0x15104u, dscAct);
    if (intfAct != MAXULONG && intfAct != 0u) {
        DpuWrite(d, 0x15110u, intfAct);
        DpuWrite(d, 0x15128u, intfAct);
    }
    /* Flush DSPP_0/1 SPR (sde_hw_ctl.c:221 [SDE_DSPP_SPR] = BIT(8), CTL_FLUSH DSPP_IDX = BIT(29)) */
    DpuWrite(d, 0x1513Cu, (1u << 8));
    DpuWrite(d, 0x15140u, (1u << 8));
    ULONG flushMask = (1u << 0) | (1u << 1) | (1u << 6) | (1u << 7) |
                      (1u << 8) | (1u << 9) | (1u << 17) | (1u << 22) |
                      (1u << 23) | (1u << 29) | (1u << 30) | (1u << 31);
    for (ULONG i = 0; i < d->CtlCount; i++) {
        flushMask |= d->Ctls[i].Mask;
    }
    DpuWrite(d, 0x15018u, flushMask);
    KeMemoryBarrier();

    /* REG_DMA lives inside MDSS_CORE_GDSC: force re-init before next LUT DMA upload. */
    d->RegDmaInited = FALSE;
    if (d->ColorActive) {
        InterlockedExchange(&d->ColorDirty, 1);
    }
}

VOID QcdxDpuNotifyPanelOn(QCDX_ADAPTER *a) {
    if (!a) return;
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    QCDX_DPU *d = a->Dpu;
    if (d && d->Enabled && !d->Stopping && d->Timer) {
        DpuSetTimerExact(d->Timer, -1500LL);
    }
    KeReleaseSpinLock(&a->QueueLock, old);
}

VOID QcdxDpuSetPhysicalRate(QCDX_ADAPTER *a, ULONG hz) {
    if (!a || !hz) return;
    ULONGLONG newPeriod = (10000000ULL + hz / 2u) / hz;
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    QCDX_DPU *d = a->Dpu;
    if (d && !d->Stopping) {
        ULONGLONG now = PreciseTime();
        ULONGLONG slowRef = d->Period;
        if (now < d->SlowPeriodHoldUntil && d->PrevSlowPeriod > slowRef) {
            slowRef = d->PrevSlowPeriod;
        }
        if (newPeriod > slowRef) {
            slowRef = newPeriod;
        }
        /*
         * MIPI command-mode 0x71 skip updates latch on the NEXT panel TE edge, which
         * can still be up to one full slowRef period away (e.g. 100 ms at 10 Hz or
         * 1000 ms at 1 Hz). Hold a safe deadline floor across the transition and
         * extend any already in-flight transaction so DPU never hits STATUS_IO_TIMEOUT.
         */
        d->PrevSlowPeriod = slowRef;
        d->SlowPeriodHoldUntil = now + slowRef * 2ULL + 2000000ULL;
        d->Period = newPeriod;
        d->LastEdge = 0ULL;
        d->PollBegin = now;
        if (d->TxState == 1u || d->TxState == 2u) {
            ULONGLONG ext = now + slowRef * 3ULL + 2000000ULL;
            if (ext > d->TxDeadline) d->TxDeadline = ext;
        }
        if (d->Enabled && d->Timer &&
            InterlockedCompareExchange(&a->MdssClocksGated, 0, 0) == 0 &&
            (d->Vsync || d->TxState || ReadAcquire64(&d->Queued) > ReadAcquire64(&d->Applied) ||
             (d->CursorPipesValid && ReadAcquire64(&d->CursorQueued) > ReadAcquire64(&d->CursorApplied)))) {
            DpuSetTimerExact(d->Timer, -1500LL);
        }
    }
    KeReleaseSpinLock(&a->QueueLock, old);
}

static LONG FloatBitsToQ15(ULONG bits) {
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

static __inline ULONG ClampQ15ToS3_15(LONGLONG v) {
    if (v > 131071LL) v = 131071LL;
    if (v < -131072LL) v = -131072LL;
    return ((ULONG)(LONG)v) & 0x3FFFFu;
}

static __inline VOID UnpackLut3D(ULONG packed, ULONG *r, ULONG *g, ULONG *b) {
    *r = (packed >> 20) & 1023u;
    *g = (packed >> 10) & 1023u;
    *b = packed & 1023u;
}

static ULONG EvalIgc10(const ULONG igc[DADA_IGC_ENTRIES], ULONG x10) {
    /* x10 in 0..1023 -> map onto 0..256 grid (x10 * 256 / 1023) */
    ULONG pos256 = (x10 * 256u * 256u + 511u) / 1023u; /* 8.8 fixed point in 0..256*256 */
    ULONG idx = pos256 >> 8;
    ULONG frac = pos256 & 0xFFu;
    if (idx >= 256u) {
        ULONG v = igc[256u];
        return (v * 1023u + 32767u) / 65535u;
    }
    ULONG y0 = igc[idx];
    ULONG y1 = igc[idx + 1u];
    ULONG y = y0 + (((LONG)(y1 - y0) * (LONG)frac) / 256);
    if ((LONG)y < 0) y = 0u;
    if (y > 65535u) y = 65535u;
    return (y * 1023u + 32767u) / 65535u;
}

static VOID SampleLut3DTrilinear12(const ULONG lut[DADA_LUT3D_ENTRIES],
                                     ULONG posR, ULONG posG, ULONG posB,
                                     ULONG *outR12, ULONG *outG12, ULONG *outB12) {
    /* posR/G/B in 8.8 fixed point over [0, 16*256] */
    ULONG r0 = posR >> 8, fr = posR & 0xFFu;
    ULONG g0 = posG >> 8, fg = posG & 0xFFu;
    ULONG b0 = posB >> 8, fb = posB & 0xFFu;
    if (r0 >= 16u) { r0 = 15u; fr = 256u; }
    if (g0 >= 16u) { g0 = 15u; fg = 256u; }
    if (b0 >= 16u) { b0 = 15u; fb = 256u; }

    ULONG base = r0 * 289u + g0 * 17u + b0;
    ULONG c[8][3];
    static const ULONG kOff[8] = { 0u, 1u, 17u, 18u, 289u, 290u, 306u, 307u };
    for (ULONG i = 0; i < 8u; i++) {
        UnpackLut3D(lut[base + kOff[i]], &c[i][0], &c[i][1], &c[i][2]);
    }
    ULONG res[3];
    for (ULONG ch = 0; ch < 3u; ch++) {
        ULONG c00 = (c[0][ch] * (256u - fb) + c[1][ch] * fb + 128u) >> 8;
        ULONG c01 = (c[2][ch] * (256u - fb) + c[3][ch] * fb + 128u) >> 8;
        ULONG c10 = (c[4][ch] * (256u - fb) + c[5][ch] * fb + 128u) >> 8;
        ULONG c11 = (c[6][ch] * (256u - fb) + c[7][ch] * fb + 128u) >> 8;
        ULONG c0  = (c00 * (256u - fg) + c01 * fg + 128u) >> 8;
        ULONG c1  = (c10 * (256u - fg) + c11 * fg + 128u) >> 8;
        ULONG v10 = (c0 * (256u - fr) + c1 * fr + 128u) >> 8;
        if (v10 > 1023u) v10 = 1023u;
        res[ch] = (v10 * 4095u + 511u) / 1023u;
    }
    *outR12 = res[0];
    *outG12 = res[1];
    *outB12 = res[2];
}

static ULONG SampleOsLut1D12(const USHORT lut[4096], ULONG x12) {
    if (x12 > 4095u) x12 = 4095u;
    ULONG v = (ULONG)lut[x12];
    return (v > 4095u) ? 4095u : v;
}

static ULONG SampleOsLut1DFromQ24(const USHORT lut[4096], ULONG q24) {
    if (q24 >= 16777216u) return (lut[4095] > 4095u) ? 4095u : (ULONG)lut[4095];
    ULONGLONG pos = (ULONGLONG)q24 * 4095ULL;
    ULONG idx = (ULONG)(pos >> 24);
    ULONG frac = (ULONG)((pos >> 12) & 0xFFFu);
    if (idx >= 4095u) return (lut[4095] > 4095u) ? 4095u : (ULONG)lut[4095];
    ULONG v = (ULONG)(((ULONGLONG)lut[idx] * (4096ULL - frac) +
                       (ULONGLONG)lut[idx + 1u] * frac + 2048ULL) >> 12);
    return (v > 4095u) ? 4095u : v;
}

static ULONG SampleDegammaQ24From12(const ULONG degamma[257], ULONG x12) {
    if (x12 >= 4095u) return degamma[256];
    ULONG pos = (x12 * 256u * 256u + 2047u) / 4095u;
    ULONG idx = pos >> 8;
    ULONG frac = pos & 0xFFu;
    if (idx >= 256u) return degamma[256];
    ULONGLONG v = ((ULONGLONG)degamma[idx] * (256ULL - frac) +
                   (ULONGLONG)degamma[idx + 1u] * frac + 128ULL) >> 8;
    return (v > 16777216ULL) ? 16777216u : (ULONG)v;
}

static VOID ApplyOsGamma3x4_12(const QCDX_OS_GAMMA *osGamma, ULONG *r12, ULONG *g12, ULONG *b12) {
    LONGLONG r = (LONGLONG)(*r12);
    LONGLONG g = (LONGLONG)(*g12);
    LONGLONG b = (LONGLONG)(*b12);
    LONGLONG nr = ((LONGLONG)osGamma->MatrixQ15[0][0] * r +
                   (LONGLONG)osGamma->MatrixQ15[0][1] * g +
                   (LONGLONG)osGamma->MatrixQ15[0][2] * b +
                   (LONGLONG)osGamma->MatrixQ15[0][3] * 4095LL + 16384LL) >> 15;
    LONGLONG ng = ((LONGLONG)osGamma->MatrixQ15[1][0] * r +
                   (LONGLONG)osGamma->MatrixQ15[1][1] * g +
                   (LONGLONG)osGamma->MatrixQ15[1][2] * b +
                   (LONGLONG)osGamma->MatrixQ15[1][3] * 4095LL + 16384LL) >> 15;
    LONGLONG nb = ((LONGLONG)osGamma->MatrixQ15[2][0] * r +
                   (LONGLONG)osGamma->MatrixQ15[2][1] * g +
                   (LONGLONG)osGamma->MatrixQ15[2][2] * b +
                   (LONGLONG)osGamma->MatrixQ15[2][3] * 4095LL + 16384LL) >> 15;
    *r12 = (nr < 0LL) ? 0u : ((nr > 4095LL) ? 4095u : (ULONG)nr);
    *g12 = (ng < 0LL) ? 0u : ((ng > 4095LL) ? 4095u : (ULONG)ng);
    *b12 = (nb < 0LL) ? 0u : ((nb > 4095LL) ? 4095u : (ULONG)nb);
}

static VOID BuildDpuColorFromConfig(const DADA_COLOR_CONFIG *cfg, const QCDX_OS_GAMMA *osGamma,
                                    QCDX_DPU_COLOR *out) {
    RtlZeroMemory(out, sizeof(*out));
    BOOLEAN hasOs = (osGamma && osGamma->Active) ? TRUE : FALSE;
    if (!cfg && !hasOs) {
        out->DitherEnable = TRUE;
        return;
    }
    out->Generation = (cfg ? cfg->Generation : 0u) ^ (hasOs ? (osGamma->Generation << 16) : 0u);
    out->DitherEnable = cfg ? ((cfg->Flags & DADA_COLOR_FLAG_DITHER) ? TRUE : FALSE) : TRUE;

    BOOLEAN useLut3d = (cfg && (cfg->Flags & DADA_COLOR_FLAG_LUT3D)) ? TRUE : FALSE;
    BOOLEAN useIgc = (cfg && (cfg->Flags & DADA_COLOR_FLAG_IGC)) ? TRUE : FALSE;
    BOOLEAN useMat = (cfg && (cfg->Flags & DADA_COLOR_FLAG_MATRIX)) ? TRUE : FALSE;

    /* Decode SdrMatrix in Q15 (1.0 = 32768) */
    LONG sm[9] = {
        32768, 0, 0,
        0, 32768, 0,
        0, 0, 32768
    };
    BOOLEAN nonIdentMat = FALSE;
    if (useMat) {
        sm[0] = FloatBitsToQ15(cfg->SdrMatrix[0]);
        sm[1] = FloatBitsToQ15(cfg->SdrMatrix[1]);
        sm[2] = FloatBitsToQ15(cfg->SdrMatrix[2]);
        sm[3] = FloatBitsToQ15(cfg->SdrMatrix[4]);
        sm[4] = FloatBitsToQ15(cfg->SdrMatrix[5]);
        sm[5] = FloatBitsToQ15(cfg->SdrMatrix[6]);
        sm[6] = FloatBitsToQ15(cfg->SdrMatrix[8]);
        sm[7] = FloatBitsToQ15(cfg->SdrMatrix[9]);
        sm[8] = FloatBitsToQ15(cfg->SdrMatrix[10]);
        for (ULONG i = 0; i < 9u; i++) {
            LONG target = (i == 0u || i == 4u || i == 8u) ? 32768 : 0;
            LONG diff = sm[i] - target;
            if (diff < -4 || diff > 4) {
                nonIdentMat = TRUE;
            }
        }
    }

    if (useLut3d || hasOs) {
        /*
         * Exact match to dada_scanout.comp + Windows SetTargetGamma (Night Light,
         * Accessibility Color Filters, ICC 1D LUT):
         *   [IGC -> Lut3D -> SdrMatrix] -> [OS 3x4 Matrix -> OS 1D LUT]
         * baked into SM8750 DPU 12.0 native 17x17x17 12-bit hardware 3D GAMUT LUT.
         */
        ULONG igcPos16[17];
        for (ULONG k = 0; k < 17u; k++) {
            if (useIgc) {
                ULONG y16 = cfg->IgcLut[k * 16u];
                if (y16 > 65535u) y16 = 65535u;
                igcPos16[k] = (y16 * (16u * 256u) + 32767u) / 65535u;
            } else {
                igcPos16[k] = k * 256u;
            }
        }

        BOOLEAN nonIdentGamut = FALSE;
        for (ULONG r = 0; r < 17u; r++) {
            ULONG refR12 = (r * 4095u + 8u) / 16u;
            for (ULONG g = 0; g < 17u; g++) {
                ULONG refG12 = (g * 4095u + 8u) / 16u;
                for (ULONG b = 0; b < 17u; b++) {
                    ULONG refB12 = (b * 4095u + 8u) / 16u;
                    ULONG r12, g12, b12;
                    if (useLut3d) {
                        if (useIgc) {
                            SampleLut3DTrilinear12(cfg->Lut3D, igcPos16[r], igcPos16[g], igcPos16[b],
                                                   &r12, &g12, &b12);
                        } else {
                            ULONG r10, g10, b10;
                            UnpackLut3D(cfg->Lut3D[r * 289u + g * 17u + b], &r10, &g10, &b10);
                            r12 = (r10 * 4095u + 511u) / 1023u;
                            g12 = (g10 * 4095u + 511u) / 1023u;
                            b12 = (b10 * 4095u + 511u) / 1023u;
                        }
                    } else if (useIgc) {
                        r12 = (igcPos16[r] * 4095u + 2048u) / 4096u;
                        g12 = (igcPos16[g] * 4095u + 2048u) / 4096u;
                        b12 = (igcPos16[b] * 4095u + 2048u) / 4096u;
                    } else {
                        r12 = refR12;
                        g12 = refG12;
                        b12 = refB12;
                    }
                    if (nonIdentMat) {
                        LONGLONG nr = ((LONGLONG)sm[0] * (LONGLONG)r12 + (LONGLONG)sm[1] * (LONGLONG)g12 + (LONGLONG)sm[2] * (LONGLONG)b12 + 16384LL) >> 15;
                        LONGLONG ng = ((LONGLONG)sm[3] * (LONGLONG)r12 + (LONGLONG)sm[4] * (LONGLONG)g12 + (LONGLONG)sm[5] * (LONGLONG)b12 + 16384LL) >> 15;
                        LONGLONG nb = ((LONGLONG)sm[6] * (LONGLONG)r12 + (LONGLONG)sm[7] * (LONGLONG)g12 + (LONGLONG)sm[8] * (LONGLONG)b12 + 16384LL) >> 15;
                        r12 = (nr < 0LL) ? 0u : ((nr > 4095LL) ? 4095u : (ULONG)nr);
                        g12 = (ng < 0LL) ? 0u : ((ng > 4095LL) ? 4095u : (ULONG)ng);
                        b12 = (nb < 0LL) ? 0u : ((nb > 4095LL) ? 4095u : (ULONG)nb);
                    }
                    if (hasOs && osGamma->HasDegammaLut1D) {
                        LONGLONG rQ = (LONGLONG)SampleDegammaQ24From12(osGamma->DegammaQ24[0], r12);
                        LONGLONG gQ = (LONGLONG)SampleDegammaQ24From12(osGamma->DegammaQ24[1], g12);
                        LONGLONG bQ = (LONGLONG)SampleDegammaQ24From12(osGamma->DegammaQ24[2], b12);
                        if (osGamma->HasMatrix) {
                            LONGLONG nr = ((LONGLONG)osGamma->MatrixQ15[0][0] * rQ +
                                           (LONGLONG)osGamma->MatrixQ15[0][1] * gQ +
                                           (LONGLONG)osGamma->MatrixQ15[0][2] * bQ +
                                           (LONGLONG)osGamma->MatrixQ15[0][3] * 16777216LL + 16384LL) >> 15;
                            LONGLONG ng = ((LONGLONG)osGamma->MatrixQ15[1][0] * rQ +
                                           (LONGLONG)osGamma->MatrixQ15[1][1] * gQ +
                                           (LONGLONG)osGamma->MatrixQ15[1][2] * bQ +
                                           (LONGLONG)osGamma->MatrixQ15[1][3] * 16777216LL + 16384LL) >> 15;
                            LONGLONG nb = ((LONGLONG)osGamma->MatrixQ15[2][0] * rQ +
                                           (LONGLONG)osGamma->MatrixQ15[2][1] * gQ +
                                           (LONGLONG)osGamma->MatrixQ15[2][2] * bQ +
                                           (LONGLONG)osGamma->MatrixQ15[2][3] * 16777216LL + 16384LL) >> 15;
                            rQ = (nr < 0LL) ? 0LL : ((nr > 16777216LL) ? 16777216LL : nr);
                            gQ = (ng < 0LL) ? 0LL : ((ng > 16777216LL) ? 16777216LL : ng);
                            bQ = (nb < 0LL) ? 0LL : ((nb > 16777216LL) ? 16777216LL : nb);
                        }
                        if (osGamma->HasLut1D) {
                            r12 = SampleOsLut1DFromQ24(osGamma->Lut1D[0], (ULONG)rQ);
                            g12 = SampleOsLut1DFromQ24(osGamma->Lut1D[1], (ULONG)gQ);
                            b12 = SampleOsLut1DFromQ24(osGamma->Lut1D[2], (ULONG)bQ);
                        } else {
                            r12 = (ULONG)(((ULONGLONG)rQ * 4095ULL + 8388608ULL) >> 24);
                            g12 = (ULONG)(((ULONGLONG)gQ * 4095ULL + 8388608ULL) >> 24);
                            b12 = (ULONG)(((ULONGLONG)bQ * 4095ULL + 8388608ULL) >> 24);
                        }
                    } else {
                        if (hasOs && osGamma->HasMatrix) {
                            ApplyOsGamma3x4_12(osGamma, &r12, &g12, &b12);
                        }
                        if (hasOs && osGamma->HasLut1D) {
                            r12 = SampleOsLut1D12(osGamma->Lut1D[0], r12);
                            g12 = SampleOsLut1D12(osGamma->Lut1D[1], g12);
                            b12 = SampleOsLut1D12(osGamma->Lut1D[2], b12);
                        }
                    }
                    if ((r12 > refR12 + 8u) || (refR12 > r12 + 8u) ||
                        (g12 > refG12 + 8u) || (refG12 > g12 + 8u) ||
                        (b12 > refB12 + 8u) || (refB12 > b12 + 8u)) {
                        nonIdentGamut = TRUE;
                    }
                    ULONG flatIdx = b * 289u + g * 17u + r;
                    out->GamutLower[flatIdx] = r12 & 0xFFFu;
                    out->GamutUpper[flatIdx] = ((g12 & 0xFFFu) << 16) | (b12 & 0xFFFu);
                }
            }
        }
        out->GamutEnable = nonIdentGamut;
        out->PccEnable = FALSE;
        out->GcEnable = FALSE;
        return;
    }

    /* Preset 0 (no 3D LUT): exact hardware PCC 3x3 matrix + exact 1024-entry 10-bit GC LUT */
    if (nonIdentMat) {
        for (ULONG i = 0; i < 9u; i++) {
            out->PccM[i] = ClampQ15ToS3_15(sm[i]);
        }
        out->PccEnable = TRUE;
    }

    if (useIgc) {
        BOOLEAN nonIdentGc = FALSE;
        for (ULONG pair = 0; pair < QCDX_DPU_GC_WORDS; pair++) {
            ULONG y0 = EvalIgc10(cfg->IgcLut, pair * 2u);
            ULONG y1 = EvalIgc10(cfg->IgcLut, pair * 2u + 1u);
            if ((y0 > pair * 2u + 2u) || (pair * 2u > y0 + 2u) ||
                (y1 > pair * 2u + 3u) || (pair * 2u + 1u > y1 + 2u)) {
                nonIdentGc = TRUE;
            }
            ULONG packed = (y0 & 0x3FFu) | ((y1 & 0x3FFu) << 16);
            out->GcC0[pair] = packed; /* C0 = Green */
            out->GcC1[pair] = packed; /* C1 = Blue */
            out->GcC2[pair] = packed; /* C2 = Red */
        }
        out->GcEnable = nonIdentGc;
    }
}

typedef struct {
    QCDX_DPU *Dpu;
    QCDX_DPU_COLOR *Color;
    QCDX_DPU_COLOR *OldPending;
    QCDX_DPU_COLOR *OldRetired;
} QCDX_STAGE_COLOR_CTX;

static BOOLEAN StageDpuColorAtIrql(PVOID context) {
    QCDX_STAGE_COLOR_CTX *ctx = context;
    QCDX_DPU *d = ctx->Dpu;
    if (!d || d->Stopping || !d->Enabled) return FALSE;
    ctx->OldPending = d->PendingColor;
    ctx->OldRetired = d->RetiredColor;
    d->PendingColor = ctx->Color;
    d->RetiredColor = NULL;
    InterlockedExchange(&d->ColorDirty, 1);
    return TRUE;
}

VOID QcdxDpuApplyColor(QCDX_ADAPTER *a, const DADA_COLOR_CONFIG *cfg) {
    if (!a || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    if (InterlockedCompareExchange(&a->MdssClocksGated, 0, 0) != 0) return;
    QCDX_DPU *d = a->Dpu;
    if (!d || !d->Enabled || d->Stopping || d->Platform.HwVersion != 0xC0000000u || !d->ActiveMixers) {
        return;
    }
    QCDX_DPU_COLOR *tmp = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*tmp), QCDX_TAG);
    if (!tmp) return;
    BuildDpuColorFromConfig(cfg, a->OsGamma, tmp);

    ULONG traceFlags = ((tmp->GamutEnable ? 8u : 0u) | (tmp->PccEnable ? 4u : 0u) |
                        (tmp->GcEnable ? 2u : 0u) | (tmp->DitherEnable ? 1u : 0u)) |
                       ((d->ActiveMixers & 0xFFu) << 8) | ((tmp->Generation & 0xFFFFu) << 16);
    ULONG traceP0 = tmp->GamutEnable ? tmp->GamutLower[16u] : tmp->PccM[0];          /* pure R corner */
    ULONG traceP4 = tmp->GamutEnable ? tmp->GamutUpper[16u * 17u] : tmp->PccM[4];    /* pure G corner */
    ULONG traceP8 = tmp->GamutEnable ? tmp->GamutUpper[16u * 289u] : tmp->PccM[8];   /* pure B corner */

    QCDX_STAGE_COLOR_CTX ctx = { d, tmp, NULL, NULL };
    BOOLEAN staged = FALSE;
    (VOID)a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, StageDpuColorAtIrql, &ctx, 0, &staged);

    if (ctx.OldPending) {
        ExFreePoolWithTag(ctx.OldPending, QCDX_TAG);
    }
    if (ctx.OldRetired) {
        ExFreePoolWithTag(ctx.OldRetired, QCDX_TAG);
    }
    if (!staged) {
        ExFreePoolWithTag(tmp, QCDX_TAG);
        return;
    }

    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    if (d->Enabled && !d->Stopping) {
        /* If desktop is static, re-queue the current committed flip so DSPP flushes immediately */
        LONG64 q = ReadAcquire64(&d->Queued);
        LONG64 ap = ReadAcquire64(&d->Applied);
        if (!(q & 1) && q <= ap && d->LastCommittedFlip.Stages[0].Physical != 0ULL) {
            InterlockedIncrement64(&d->Queued);
            d->PendingFlip = d->LastCommittedFlip;
            KeMemoryBarrier();
            InterlockedIncrement64(&d->Queued);
        }
        if (d->Timer) {
            DpuSetTimerExact(d->Timer, -1500LL);
        }
    }
    KeReleaseSpinLock(&a->QueueLock, old);

    QcdxTraceRecord(a, 0xFBu, traceFlags, traceP0, traceP4, (NTSTATUS)traceP8);
}

static ULONG LinearQ16ToGamma22_12(ULONG valQ16) {
    static const USHORT kFineG22[65] = {
           0u,   93u,  128u,  154u,  175u,  194u,  211u,  226u,  240u,  254u,  266u,  278u,  289u,  300u,  310u,  320u,
         329u,  339u,  347u,  356u,  364u,  373u,  381u,  388u,  396u,  403u,  411u,  418u,  425u,  432u,  438u,  445u,
         451u,  458u,  464u,  470u,  476u,  482u,  488u,  494u,  499u,  505u,  511u,  516u,  522u,  527u,  532u,  537u,
         543u,  548u,  553u,  558u,  563u,  568u,  572u,  577u,  582u,  587u,  591u,  596u,  601u,  605u,  610u,  614u,
         618u,
    };
    static const USHORT kCoarseG22[257] = {
           0u,  329u,  451u,  543u,  618u,  684u,  744u,  798u,  847u,  894u,  938u,  979u, 1019u, 1057u, 1093u, 1128u,
        1161u, 1194u, 1225u, 1256u, 1285u, 1314u, 1342u, 1370u, 1396u, 1422u, 1448u, 1473u, 1498u, 1522u, 1545u, 1569u,
        1591u, 1614u, 1636u, 1657u, 1679u, 1700u, 1721u, 1741u, 1761u, 1781u, 1801u, 1820u, 1839u, 1858u, 1877u, 1895u,
        1913u, 1931u, 1949u, 1967u, 1984u, 2002u, 2019u, 2036u, 2052u, 2069u, 2085u, 2102u, 2118u, 2134u, 2149u, 2165u,
        2181u, 2196u, 2211u, 2227u, 2242u, 2257u, 2271u, 2286u, 2301u, 2315u, 2329u, 2344u, 2358u, 2372u, 2386u, 2400u,
        2413u, 2427u, 2441u, 2454u, 2468u, 2481u, 2494u, 2507u, 2520u, 2533u, 2546u, 2559u, 2572u, 2584u, 2597u, 2610u,
        2622u, 2634u, 2647u, 2659u, 2671u, 2683u, 2695u, 2707u, 2719u, 2731u, 2743u, 2755u, 2766u, 2778u, 2789u, 2801u,
        2812u, 2824u, 2835u, 2846u, 2858u, 2869u, 2880u, 2891u, 2902u, 2913u, 2924u, 2935u, 2945u, 2956u, 2967u, 2978u,
        2988u, 2999u, 3009u, 3020u, 3030u, 3041u, 3051u, 3061u, 3072u, 3082u, 3092u, 3102u, 3113u, 3123u, 3133u, 3143u,
        3153u, 3163u, 3172u, 3182u, 3192u, 3202u, 3212u, 3221u, 3231u, 3241u, 3250u, 3260u, 3269u, 3279u, 3288u, 3298u,
        3307u, 3317u, 3326u, 3335u, 3345u, 3354u, 3363u, 3372u, 3381u, 3391u, 3400u, 3409u, 3418u, 3427u, 3436u, 3445u,
        3454u, 3463u, 3472u, 3480u, 3489u, 3498u, 3507u, 3515u, 3524u, 3533u, 3542u, 3550u, 3559u, 3567u, 3576u, 3585u,
        3593u, 3602u, 3610u, 3618u, 3627u, 3635u, 3644u, 3652u, 3660u, 3669u, 3677u, 3685u, 3693u, 3702u, 3710u, 3718u,
        3726u, 3734u, 3742u, 3751u, 3759u, 3767u, 3775u, 3783u, 3791u, 3799u, 3807u, 3814u, 3822u, 3830u, 3838u, 3846u,
        3854u, 3862u, 3869u, 3877u, 3885u, 3893u, 3900u, 3908u, 3916u, 3923u, 3931u, 3939u, 3946u, 3954u, 3962u, 3969u,
        3977u, 3984u, 3992u, 3999u, 4007u, 4014u, 4021u, 4029u, 4036u, 4044u, 4051u, 4058u, 4066u, 4073u, 4080u, 4088u,
        4095u,
    };
    if (valQ16 == 0u) return 0u;
    if (valQ16 >= 65536u) return 4095u;
    if (valQ16 < 1024u) {
        ULONG idx = valQ16 >> 4;
        ULONG frac = valQ16 & 0xFu;
        return ((ULONG)kFineG22[idx] * (16u - frac) + (ULONG)kFineG22[idx + 1u] * frac + 8u) >> 4;
    }
    ULONG idx = valQ16 >> 8;
    ULONG frac = valQ16 & 0xFFu;
    if (idx >= 256u) return 4095u;
    return ((ULONG)kCoarseG22[idx] * (256u - frac) + (ULONG)kCoarseG22[idx + 1u] * frac + 128u) >> 8;
}

static VOID QcdxDpuStageAndKickColor(QCDX_ADAPTER *a, QCDX_DPU *d, QCDX_DPU_COLOR *tmp,
                                     ULONG traceTag, ULONG p0, ULONG p4, ULONG p8) {
    QCDX_STAGE_COLOR_CTX ctx = { d, tmp, NULL, NULL };
    BOOLEAN staged = FALSE;
    (VOID)a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, StageDpuColorAtIrql, &ctx, 0, &staged);

    if (ctx.OldPending) {
        ExFreePoolWithTag(ctx.OldPending, QCDX_TAG);
    }
    if (ctx.OldRetired) {
        ExFreePoolWithTag(ctx.OldRetired, QCDX_TAG);
    }
    if (!staged) {
        ExFreePoolWithTag(tmp, QCDX_TAG);
        return;
    }

    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    if (d->Enabled && !d->Stopping) {
        LONG64 q = ReadAcquire64(&d->Queued);
        LONG64 ap = ReadAcquire64(&d->Applied);
        if (!(q & 1) && q <= ap && d->LastCommittedFlip.Stages[0].Physical != 0ULL) {
            InterlockedIncrement64(&d->Queued);
            d->PendingFlip = d->LastCommittedFlip;
            KeMemoryBarrier();
            InterlockedIncrement64(&d->Queued);
        }
        if (d->Timer) {
            DpuSetTimerExact(d->Timer, -1500LL);
        }
    }
    KeReleaseSpinLock(&a->QueueLock, old);

    QcdxTraceRecord(a, traceTag, p0, p4, p8, STATUS_SUCCESS);
}

static LONGLONG EvalPqEotfCentiNits12(const ULONG pqTable[17], ULONG x12) {
    if (x12 >= 4095u) return (LONGLONG)pqTable[16];
    ULONG pos = (x12 * 16u * 256u + 2047u) / 4095u; /* 4.8 fixed point in 0..16*256 */
    ULONG idx = pos >> 8;
    ULONG frac = pos & 0xFFu;
    if (idx >= 16u) return (LONGLONG)pqTable[16];
    return ((LONGLONG)pqTable[idx] * (LONGLONG)(256u - frac) +
            (LONGLONG)pqTable[idx + 1u] * (LONGLONG)frac + 128LL) >> 8;
}

VOID QcdxDpuApplyHdr10Color(QCDX_ADAPTER *a, ULONG peakNits, BOOLEAN enableDither, const DADA_COLOR_CONFIG *cfg) {
    if (!a || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    if (InterlockedCompareExchange(&a->MdssClocksGated, 0, 0) != 0) return;
    QCDX_DPU *d = a->Dpu;
    if (!d || !d->Enabled || d->Stopping || d->Platform.HwVersion != 0xC0000000u || !d->ActiveMixers) {
        return;
    }
    if (peakNits < 200u) peakNits = 200u;
    if (peakNits > 1600u) peakNits = 1600u;

    QCDX_DPU_COLOR *tmp = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*tmp), QCDX_TAG);
    if (!tmp) return;
    RtlZeroMemory(tmp, sizeof(*tmp));

    const QCDX_OS_GAMMA *osGamma = (a->OsGamma && a->OsGamma->Active) ? a->OsGamma : NULL;
    BOOLEAN osDegamma = (osGamma && osGamma->HasDegammaLut1D) ? TRUE : FALSE;
    BOOLEAN osLut1D = (osGamma && osGamma->HasLut1D) ? TRUE : FALSE;
    BOOLEAN osLinMat = (osGamma && osGamma->HasMatrix && !osGamma->HasOffset) ? TRUE : FALSE;
    BOOLEAN osPostMat = (osGamma && osGamma->HasMatrix && osGamma->HasOffset) ? TRUE : FALSE;

    /*
     * In WDDM MATRIX_V2 HDR10 mode, Windows may wrap ColorMatrix3x3 with a matched
     * Degamma (PQ EOTF) + Regamma (PQ OETF) pair. Detect when Degamma+Regamma cancel
     * out at 50% PQ (mid < 0.1 linear & Regamma(Degamma(0.5)) ~= 0.5) so we can keep
     * full analytical kPqEotfCentiNits precision without 4096-entry uniform linear crush.
     */
    BOOLEAN osV2MatchedPqWrapper = FALSE;
    if (osDegamma && osLut1D) {
        ULONG midR = osGamma->DegammaQ24[0][128];
        ULONG midG = osGamma->DegammaQ24[1][128];
        ULONG midB = osGamma->DegammaQ24[2][128];
        if (midR < 1677721u && midG < 1677721u && midB < 1677721u) {
            ULONG rtR = SampleOsLut1DFromQ24(osGamma->Lut1D[0], midR);
            ULONG rtG = SampleOsLut1DFromQ24(osGamma->Lut1D[1], midG);
            ULONG rtB = SampleOsLut1DFromQ24(osGamma->Lut1D[2], midB);
            if (rtR >= 1980u && rtR <= 2116u &&
                rtG >= 1980u && rtG <= 2116u &&
                rtB >= 1980u && rtB <= 2116u) {
                osV2MatchedPqWrapper = TRUE;
            }
        }
    }
    BOOLEAN osV2Full3Stage = (osDegamma && !osV2MatchedPqWrapper) ? TRUE : FALSE;

    /* Optional user color tuning from Xiaomi15Display / QcdxPanelCtl (CCT, saturation, preset LUT) */
    BOOLEAN useUserLut3d = (cfg && (cfg->Flags & DADA_COLOR_FLAG_LUT3D)) ? TRUE : FALSE;
    BOOLEAN useUserMat = FALSE;
    LONG sm[9] = {
        32768, 0, 0,
        0, 32768, 0,
        0, 0, 32768
    };
    if (cfg && (cfg->Flags & DADA_COLOR_FLAG_MATRIX)) {
        sm[0] = FloatBitsToQ15(cfg->SdrMatrix[0]);
        sm[1] = FloatBitsToQ15(cfg->SdrMatrix[1]);
        sm[2] = FloatBitsToQ15(cfg->SdrMatrix[2]);
        sm[3] = FloatBitsToQ15(cfg->SdrMatrix[4]);
        sm[4] = FloatBitsToQ15(cfg->SdrMatrix[5]);
        sm[5] = FloatBitsToQ15(cfg->SdrMatrix[6]);
        sm[6] = FloatBitsToQ15(cfg->SdrMatrix[8]);
        sm[7] = FloatBitsToQ15(cfg->SdrMatrix[9]);
        sm[8] = FloatBitsToQ15(cfg->SdrMatrix[10]);
        for (ULONG i = 0; i < 9u; i++) {
            LONG target = (i == 0u || i == 4u || i == 8u) ? 32768 : 0;
            LONG diff = sm[i] - target;
            if (diff < -4 || diff > 4) {
                useUserMat = TRUE;
            }
        }
    }

    /*
     * Pure integer fixed-point ST.2084 PQ + BT.2020 -> Panel Native Display-P3 + Gamma 2.2
     * 17x17x17 12-bit hardware 3D GAMUT LUT (loaded via REG_DMA v3.0 into DSPP0 & DSPP1).
     * Composes Windows SetTargetGamma (Night Light, Accessibility Color Filters, Windows HDR
     * Calibration saturation + 1D LUT) and optional Xiaomi15Display / QcdxPanelCtl tuning.
     */
    static const ULONG kPqEotfCentiNits[17] = {
        0u, 10u, 59u, 198u, 515u, 1174u, 2457u, 4856u, 9225u,
        17045u, 30899u, 55317u, 98338u, 174404u, 309890u, 553907u, 1000000u
    };
    static const LONG kBt2020ToP3[9] = {
         44026, -9246, -2012,
         -2140, 35252,  -344,
            92,  -642, 33318
    };
    static const LONG kBt2020ToXyz[9] = {
         20872,  4739,  5534,
          8608, 22217,  1943,
             0,   920, 34766
    };
    static const LONG kXyzToP3[9] = {
         81707, -30520, -13196,
        -27181,  57759,    774,
          1175,  -2496,  31355
    };

    /*
     * Per Microsoft WDDM 2.3+ / MHC2 specification, ColorMatrix3x4 in HDR10 (G2084_P2020)
     * operates in linear CIE XYZ space (e.g. Windows HDR Calibration MHC2 saturation matrix,
     * Night Light Bradford adaptation, and XYZ color filters). Pre-compose:
     *   mComb = kXyzToP3 * M_os_XYZ * kBt2020ToXyz
     * once before the 17^3 loop (preserving exact D65 white point & full red/green/blue
     * saturation accuracy). Equal-row RGB grayscale matrices stay in RGB space.
     */
    LONG mComb[9];
    for (ULONG i = 0; i < 9u; i++) mComb[i] = kBt2020ToP3[i];
    if (!osV2Full3Stage && osLinMat) {
        BOOLEAN isEqualRowRgbGray = TRUE;
        for (ULONG c = 0; c < 3u; c++) {
            LONG d01 = osGamma->MatrixQ15[0][c] - osGamma->MatrixQ15[1][c];
            LONG d12 = osGamma->MatrixQ15[1][c] - osGamma->MatrixQ15[2][c];
            if (d01 < -64 || d01 > 64 || d12 < -64 || d12 > 64) {
                isEqualRowRgbGray = FALSE;
                break;
            }
        }
        if (isEqualRowRgbGray) {
            for (ULONG r = 0; r < 3u; r++) {
                for (ULONG c = 0; c < 3u; c++) {
                    LONGLONG acc = 0;
                    for (ULONG k = 0; k < 3u; k++) {
                        acc += (LONGLONG)kBt2020ToP3[r * 3u + k] * (LONGLONG)osGamma->MatrixQ15[k][c];
                    }
                    mComb[r * 3u + c] = (LONG)((acc + 16384LL) >> 15);
                }
            }
        } else {
            LONG tmpXyz[9];
            for (ULONG r = 0; r < 3u; r++) {
                for (ULONG c = 0; c < 3u; c++) {
                    LONGLONG acc = 0;
                    for (ULONG k = 0; k < 3u; k++) {
                        acc += (LONGLONG)osGamma->MatrixQ15[r][k] * (LONGLONG)kBt2020ToXyz[k * 3u + c];
                    }
                    tmpXyz[r * 3u + c] = (LONG)((acc + 16384LL) >> 15);
                }
            }
            for (ULONG r = 0; r < 3u; r++) {
                for (ULONG c = 0; c < 3u; c++) {
                    LONGLONG acc = 0;
                    for (ULONG k = 0; k < 3u; k++) {
                        acc += (LONGLONG)kXyzToP3[r * 3u + k] * (LONGLONG)tmpXyz[k * 3u + c];
                    }
                    mComb[r * 3u + c] = (LONG)((acc + 16384LL) >> 15);
                }
            }
        }
    }

    LONGLONG peakCn = (LONGLONG)peakNits * 100LL;
    LONGLONG kneeCn = (peakCn * 3LL) / 4LL;
    LONGLONG clipCn = (peakCn * 4LL) / 3LL; /* Smooth C1 landing to 4095 at 1.33x peak (e.g. 1600 nits) */
    LONGLONG headCn = peakCn - kneeCn;
    LONGLONG spanCn = clipCn - kneeCn;

    LONGLONG pqR[17], pqG[17], pqB[17];
    for (ULONG k = 0; k < 17u; k++) {
        if (!osV2Full3Stage && !osV2MatchedPqWrapper && osLut1D) {
            ULONG ref12 = (k * 4095u + 8u) / 16u;
            pqR[k] = EvalPqEotfCentiNits12(kPqEotfCentiNits, SampleOsLut1D12(osGamma->Lut1D[0], ref12));
            pqG[k] = EvalPqEotfCentiNits12(kPqEotfCentiNits, SampleOsLut1D12(osGamma->Lut1D[1], ref12));
            pqB[k] = EvalPqEotfCentiNits12(kPqEotfCentiNits, SampleOsLut1D12(osGamma->Lut1D[2], ref12));
        } else {
            pqR[k] = (LONGLONG)kPqEotfCentiNits[k];
            pqG[k] = (LONGLONG)kPqEotfCentiNits[k];
            pqB[k] = (LONGLONG)kPqEotfCentiNits[k];
        }
    }

    for (ULONG r = 0; r < 17u; r++) {
        for (ULONG g = 0; g < 17u; g++) {
            for (ULONG b = 0; b < 17u; b++) {
                LONGLONG r20, g20, b20;
                if (osV2Full3Stage) {
                    LONGLONG rQ = (LONGLONG)osGamma->DegammaQ24[0][r * 16u];
                    LONGLONG gQ = (LONGLONG)osGamma->DegammaQ24[1][g * 16u];
                    LONGLONG bQ = (LONGLONG)osGamma->DegammaQ24[2][b * 16u];
                    if (osLinMat) {
                        LONGLONG orQ = ((LONGLONG)osGamma->MatrixQ15[0][0] * rQ +
                                        (LONGLONG)osGamma->MatrixQ15[0][1] * gQ +
                                        (LONGLONG)osGamma->MatrixQ15[0][2] * bQ + 16384LL) >> 15;
                        LONGLONG ogQ = ((LONGLONG)osGamma->MatrixQ15[1][0] * rQ +
                                        (LONGLONG)osGamma->MatrixQ15[1][1] * gQ +
                                        (LONGLONG)osGamma->MatrixQ15[1][2] * bQ + 16384LL) >> 15;
                        LONGLONG obQ = ((LONGLONG)osGamma->MatrixQ15[2][0] * rQ +
                                        (LONGLONG)osGamma->MatrixQ15[2][1] * gQ +
                                        (LONGLONG)osGamma->MatrixQ15[2][2] * bQ + 16384LL) >> 15;
                        rQ = (orQ < 0LL) ? 0LL : ((orQ > 16777216LL) ? 16777216LL : orQ);
                        gQ = (ogQ < 0LL) ? 0LL : ((ogQ > 16777216LL) ? 16777216LL : ogQ);
                        bQ = (obQ < 0LL) ? 0LL : ((obQ > 16777216LL) ? 16777216LL : obQ);
                    }
                    if (osLut1D) {
                        r20 = EvalPqEotfCentiNits12(kPqEotfCentiNits, SampleOsLut1DFromQ24(osGamma->Lut1D[0], (ULONG)rQ));
                        g20 = EvalPqEotfCentiNits12(kPqEotfCentiNits, SampleOsLut1DFromQ24(osGamma->Lut1D[1], (ULONG)gQ));
                        b20 = EvalPqEotfCentiNits12(kPqEotfCentiNits, SampleOsLut1DFromQ24(osGamma->Lut1D[2], (ULONG)bQ));
                    } else if (osGamma->DegammaQ24[0][128] < 1677721u) {
                        r20 = (rQ * 1000000LL + 8388608LL) >> 24;
                        g20 = (gQ * 1000000LL + 8388608LL) >> 24;
                        b20 = (bQ * 1000000LL + 8388608LL) >> 24;
                    } else {
                        r20 = EvalPqEotfCentiNits12(kPqEotfCentiNits, (ULONG)(((ULONGLONG)rQ * 4095ULL + 8388608ULL) >> 24));
                        g20 = EvalPqEotfCentiNits12(kPqEotfCentiNits, (ULONG)(((ULONGLONG)gQ * 4095ULL + 8388608ULL) >> 24));
                        b20 = EvalPqEotfCentiNits12(kPqEotfCentiNits, (ULONG)(((ULONGLONG)bQ * 4095ULL + 8388608ULL) >> 24));
                    }
                } else {
                    r20 = pqR[r];
                    g20 = pqG[g];
                    b20 = pqB[b];
                }

                LONGLONG rp = ((LONGLONG)mComb[0] * r20 + (LONGLONG)mComb[1] * g20 + (LONGLONG)mComb[2] * b20 + 16384LL) >> 15;
                LONGLONG gp = ((LONGLONG)mComb[3] * r20 + (LONGLONG)mComb[4] * g20 + (LONGLONG)mComb[5] * b20 + 16384LL) >> 15;
                LONGLONG bp = ((LONGLONG)mComb[6] * r20 + (LONGLONG)mComb[7] * g20 + (LONGLONG)mComb[8] * b20 + 16384LL) >> 15;
                if (rp < 0LL) rp = 0LL;
                if (gp < 0LL) gp = 0LL;
                if (bp < 0LL) bp = 0LL;

                LONGLONG mx = rp;
                if (gp > mx) mx = gp;
                if (bp > mx) mx = bp;
                if (mx > kneeCn && headCn > 0LL && spanCn > 0LL) {
                    LONGLONG mappedMx;
                    if (mx >= clipCn) {
                        mappedMx = peakCn;
                    } else {
                        /* Smooth quadratic shoulder u in [0..1024]: knee + head * (2u - u^2) */
                        LONGLONG u = ((mx - kneeCn) * 1024LL) / spanCn;
                        mappedMx = kneeCn + (headCn * (2048LL * u - u * u)) / 1048576LL;
                    }
                    rp = (rp * mappedMx) / mx;
                    gp = (gp * mappedMx) / mx;
                    bp = (bp * mappedMx) / mx;
                }

                ULONG rq = (ULONG)(((rp * 65536LL) + (peakCn >> 1)) / peakCn);
                ULONG gq = (ULONG)(((gp * 65536LL) + (peakCn >> 1)) / peakCn);
                ULONG bq = (ULONG)(((bp * 65536LL) + (peakCn >> 1)) / peakCn);
                ULONG r12 = LinearQ16ToGamma22_12(rq);
                ULONG g12 = LinearQ16ToGamma22_12(gq);
                ULONG b12 = LinearQ16ToGamma22_12(bq);

                /* Windows Accessibility Invert / Inverted-Grayscale (offset != 0) in panel space */
                if (osPostMat) {
                    ApplyOsGamma3x4_12(osGamma, &r12, &g12, &b12);
                }

                if (useUserLut3d) {
                    ULONG posR = (r12 * 4096u + 2047u) / 4095u;
                    ULONG posG = (g12 * 4096u + 2047u) / 4095u;
                    ULONG posB = (b12 * 4096u + 2047u) / 4095u;
                    SampleLut3DTrilinear12(cfg->Lut3D, posR, posG, posB, &r12, &g12, &b12);
                }

                if (useUserMat) {
                    LONGLONG nr = ((LONGLONG)sm[0] * (LONGLONG)r12 + (LONGLONG)sm[1] * (LONGLONG)g12 + (LONGLONG)sm[2] * (LONGLONG)b12 + 16384LL) >> 15;
                    LONGLONG ng = ((LONGLONG)sm[3] * (LONGLONG)r12 + (LONGLONG)sm[4] * (LONGLONG)g12 + (LONGLONG)sm[5] * (LONGLONG)b12 + 16384LL) >> 15;
                    LONGLONG nb = ((LONGLONG)sm[6] * (LONGLONG)r12 + (LONGLONG)sm[7] * (LONGLONG)g12 + (LONGLONG)sm[8] * (LONGLONG)b12 + 16384LL) >> 15;
                    r12 = (nr < 0LL) ? 0u : ((nr > 4095LL) ? 4095u : (ULONG)nr);
                    g12 = (ng < 0LL) ? 0u : ((ng > 4095LL) ? 4095u : (ULONG)ng);
                    b12 = (nb < 0LL) ? 0u : ((nb > 4095LL) ? 4095u : (ULONG)nb);
                }

                ULONG flatIdx = b * 289u + g * 17u + r;
                tmp->GamutLower[flatIdx] = r12 & 0xFFFu;
                tmp->GamutUpper[flatIdx] = ((g12 & 0xFFFu) << 16) | (b12 & 0xFFFu);
            }
        }
    }

    tmp->GamutEnable = TRUE;
    tmp->PccEnable = FALSE;
    tmp->GcEnable = FALSE;
    tmp->DitherEnable = enableDither;
    tmp->Generation = 0x80000000u |
                      ((cfg ? (cfg->Generation & 0xFFu) : 0u) << 8) |
                      (osGamma ? (osGamma->Generation & 0xFFu) : 0u);

    QcdxDpuStageAndKickColor(a, d, tmp, 0xFBu,
                             0x80000000u | ((osGamma ? 8u : 0u) << 16) | ((useUserMat ? 4u : 0u) << 16) |
                             ((useUserLut3d ? 2u : 0u) << 16) | ((enableDither ? 1u : 0u) << 16) | (peakNits & 0xFFFFu),
                             tmp->GamutLower[8u * 289u + 8u * 17u + 8u],
                             tmp->GamutLower[12u * 289u + 12u * 17u + 12u]);
}

VOID QcdxDpuDisableColor(QCDX_ADAPTER *a, BOOLEAN enableDither) {
    if (!a || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    if (InterlockedCompareExchange(&a->MdssClocksGated, 0, 0) != 0) return;
    QCDX_DPU *d = a->Dpu;
    if (!d || !d->Enabled || d->Stopping || d->Platform.HwVersion != 0xC0000000u || !d->ActiveMixers) {
        return;
    }
    QCDX_DPU_COLOR *tmp = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*tmp), QCDX_TAG);
    if (!tmp) return;
    RtlZeroMemory(tmp, sizeof(*tmp));
    tmp->DitherEnable = enableDither;
    tmp->Generation = 0x40000000u;
    QcdxDpuStageAndKickColor(a, d, tmp, 0xFBu, 0x40000000u | (enableDither ? 1u : 0u), 0u, 0u);
}

ULONG QcdxDpuGetDscBpc(QCDX_ADAPTER *a) {
    if (!a || !a->Dpu) return 8u;
    QCDX_DPU *d = a->Dpu;
    return d->DscBpc ? d->DscBpc : 8u;
}

BOOLEAN QcdxDpuColorActive(QCDX_ADAPTER *a) {
    if (!a) return FALSE;
    QCDX_DPU *d = a->Dpu;
    if (!d || !d->Enabled || d->Stopping) return FALSE;
    return d->ColorActive ? TRUE : FALSE;
}

VOID QcdxDpuFillInfo(QCDX_ADAPTER *a, qct_escape_dada_dpu_info_t *out) {
    if (!a || !out) return;
    out->segmentPhys = a->Memory.Segment.Physical;
    out->segmentSize = a->Memory.Segment.Size;
    out->dpuInitStatus = (int32_t)a->DpuInitStatus;
    out->gopFallbacks = (uint64_t)ReadAcquire64(&a->GopFallbackCount);
    out->directFlips = (uint64_t)ReadAcquire64(&a->DirectFlipCount);
    out->mpoFlips = (uint64_t)ReadAcquire64(&a->MpoFlipCount);

    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    QCDX_DPU *d = a->Dpu;
    if (d) {
        out->dpuEnabled = (d->Enabled && !d->Stopping) ? 1u : 0u;
        out->dpuUbwcEnabled = (out->dpuEnabled && a->EnableDpuUbwc &&
                               a->ChipIdOverride == QCT_CHIP_ID_ADRENO_830) ? 1u : 0u;
        out->dpuProofMask = d->Platform.ProofMask;
        out->hwVersion = d->Platform.HwVersion;
        BOOLEAN mdssGated = (InterlockedCompareExchange(&a->MdssClocksGated, 0, 0) != 0) ? TRUE : FALSE;
        out->mdssUbwcStatic = (d->Mdss && !mdssGated) ? READ_REGISTER_ULONG((PULONG)(d->Mdss + 0x144u)) : d->Platform.MdssUbwcStatic;
        out->mdssUbwcCtrl2 = (d->Mdss && !mdssGated) ? READ_REGISTER_ULONG((PULONG)(d->Mdss + 0x150u)) : d->Platform.MdssUbwcCtrl2;
        out->mdssBwc = (d->Mdss && !mdssGated) ? READ_REGISTER_ULONG((PULONG)(d->Mdss + 0x154u)) : d->Platform.MdssBwc;
        out->pipeCount = d->PipeCount;
        out->ctlCount = d->CtlCount;
        out->intfBase = d->Intf;
        out->tePeriod100ns = (uint32_t)d->Period;
        out->queuedFlips = (uint64_t)(ReadAcquire64(&d->Queued) >> 1);
        out->appliedFlips = (uint64_t)(ReadAcquire64(&d->Applied) >> 1);
        out->ubwcFlips = (uint64_t)ReadAcquire64(&d->UbwcFlipCount);
        {
            uint64_t dpuDirect = (uint64_t)ReadAcquire64(&d->DirectFlipCount);
            uint64_t dpuMpo = (uint64_t)ReadAcquire64(&d->MpoFlipCount);
            if (dpuDirect > out->directFlips) out->directFlips = dpuDirect;
            if (dpuMpo > out->mpoFlips) out->mpoFlips = dpuMpo;
        }
        out->teEdges = (uint64_t)ReadAcquire64(&d->TeEdgeCount);
        out->lastFlipMode = (uint32_t)InterlockedCompareExchange(&d->LastFlipMode, 0, 0);
        {
            uint32_t err = (uint32_t)InterlockedCompareExchange(&d->LatchedUbwcErr, 0, 0);
            if (d->Registers && d->ActiveIsUbwc && !mdssGated) {
                for (ULONG ei = 0; ei < 8u; ei++) {
                    if (!(d->ActiveMpoBits & PipeDescriptions[ei].Active)) continue;
                    ULONG liveErr = DpuRead(d, PipeDescriptions[ei].Base + 0x138u);
                    if (liveErr && liveErr != MAXULONG) err |= liveErr;
                }
            }
            out->ubwcErrStatus = err;
        }
        out->smmuSmr[0] = d->Platform.Smr[0];
        out->smmuSmr[1] = d->Platform.Smr[1];
        out->smmuS2cr[0] = d->Platform.S2cr[0];
        out->smmuS2cr[1] = d->Platform.S2cr[1];
        out->lastTileFlags = d->LastCommittedFlip.Stages[0].TileUbwcFlags;
        out->lastFormat = d->LastCommittedFlip.Stages[0].Format;
        out->lastPitch = d->LastCommittedFlip.Stages[0].Pitch;
        out->lastMetaPitch = d->LastCommittedFlip.Stages[0].MetaPitch;
        if (a->EnableDpuDirectScanout == 1u) {
            ULONG capsCalls = (ULONG)InterlockedCompareExchange(&a->OverlayCapsCalls, 0, 0);
            ULONG supOk = (ULONG)InterlockedCompareExchange(&a->OverlaySupport3Ok, 0, 0);
            ULONG supAll = (ULONG)InterlockedCompareExchange(&a->OverlaySupport3Calls, 0, 0);
            QcdxTraceRecord(a, 0xFDu,
                            ((a->OrigVig0Fp16 & 0xFFFFu) << 16) | (a->OrigVig0Ucsc & 0xFFFFu),
                            (ULONG)ReadAcquire64(&d->CursorFlipCount),
                            ((capsCalls & 0xFFu) << 24) | ((supAll & 0xFFFu) << 12) | (supOk & 0xFFFu),
                            (NTSTATUS)a->LastMpoRejectInfo);
            ULONG vMask = (ULONG)InterlockedCompareExchange(&a->VsyncTypeMask, 0, 0);
            ULONG vType = (ULONG)InterlockedCompareExchange(&a->VsyncInterruptType, 0, 0);
            ULONG vCnt = (ULONG)InterlockedCompareExchange(&a->VsyncNotifyCount, 0, 0);
            ULONG pMask = 0u;
            for (ULONG li = 0; li < QCDX_MAX_MPO_PLANES; li++) {
                if (InterlockedCompareExchange(&a->MpoPlaneActive[li], 0, 0) != 0) {
                    pMask |= (1u << li);
                }
            }
            ULONG p0Rep = (ULONG)ReadAcquire64(&a->MpoPresentId[0]);
            ULONG p0Sub = (ULONG)ReadAcquire64(&a->MpoSubmittedId[0]);
            ULONG p1Rep = (ULONG)ReadAcquire64(&a->MpoPresentId[1]);
            ULONG p1Sub = (ULONG)ReadAcquire64(&a->MpoSubmittedId[1]);
            QcdxTraceRecord(a, 0xFEu,
                            ((vMask & 0xFu) << 28) | ((vType & 0xFu) << 24) |
                            ((d->Vsync ? 1u : 0u) << 23) | ((pMask & 0xFu) << 19) |
                            (vCnt & 0x7FFFFu),
                            p0Rep, p0Sub,
                            (NTSTATUS)(((p1Rep & 0xFFFFu) << 16) | (p1Sub & 0xFFFFu)));
            ULONG p0OutXy = (d->PipeCount >= 1u) ? d->Pipes[0].OrigOutXy : 0u;
            ULONG p1OutXy = (d->PipeCount >= 2u) ? d->Pipes[1].OrigOutXy : 0u;
            QcdxTraceRecord(a, 0xF9u,
                            (d->OrigLmOpMode[0] & 0xFFFF0000u) | ((d->OrigLmOpMode[1] >> 16) & 0xFFFEu) |
                            (d->SourceSplit ? 1u : 0u),
                            ((d->OrigLmStage0Sel[0] & 0xFFFFu) << 16) | (d->OrigLmStage0Sel[1] & 0xFFFFu),
                            ((p0OutXy & 0xFFFFu) << 16) | (p1OutXy & 0xFFFFu),
                            (NTSTATUS)(d->CtlCount ? d->OrigCtlActive[0] : 0u));
            QcdxTraceRecord(a, 0xFAu,
                            ((d->ActiveMixers & 0xFu) << 28) |
                            ((d->OrigLmFoundStage & 0xFFu) << 20) |
                            ((d->CtlCount ? d->OrigCtlFetchActive[0] : 0u) & 0xFFFFFu),
                            ((d->OrigLmFoundSel0 & 0xFFFFu) << 16) | (d->OrigLmFoundSel1 & 0xFFFFu),
                            d->LastOverlayTimeoutFlush,
                            (NTSTATUS)d->LastOverlayTimeoutInfo);
            if (d->LastMpoS1Meta != 0u) {
                QcdxTraceRecord(a, 0xF8u,
                                d->LastMpoS0Rect, d->LastMpoS0Meta,
                                d->LastMpoS1Rect, (NTSTATUS)d->LastMpoS1Meta);
            }
        }
        if (a->EnableDpuDirectScanout == 2u) {
            out->lastTileFlags = d->Platform.Sctlr[0];
            out->lastFormat = d->Platform.Cbar[0];
            out->lastPitch = d->Platform.CbTtbr0Lo[0];
            out->lastMetaPitch = d->Platform.CbTcr[0];
            out->ubwcErrStatus = d->Platform.CbFsr[0];
            QcdxTraceRecord(a, 0xF5u, d->Platform.Sctlr[0], d->Platform.Cbar[0],
                            d->Platform.Sctlr[1], (NTSTATUS)d->Platform.Cbar[1]);
            QcdxTraceRecord(a, 0xF6u, d->Platform.CbTtbr0Lo[0], d->Platform.CbTtbr0Hi[0],
                            d->Platform.CbTcr[0], (NTSTATUS)d->Platform.CbFsr[0]);
            QcdxTraceRecord(a, 0xF7u, (uint32_t)InterlockedCompareExchange(&a->Seg1AllocCount, 0, 0),
                            (uint32_t)ReadAcquire64(&a->Seg1CurBytes),
                            (uint32_t)ReadAcquire64(&a->Seg1PeakBytes),
                            (NTSTATUS)a->GopResourceLength);
            QcdxTraceRecord(a, 0xF8u, d->Platform.IntfTeCtrl284, d->Platform.IntfTeSync288,
                            d->Platform.IntfAuto2B4, (NTSTATUS)d->Platform.ProbeFrameDelta);
        }
        ULONG n = min(d->PipeCount, (ULONG)QCT_DADA_DPU_MAX_PIPES);
        for (ULONG i = 0; i < n; i++) {
            const QCDX_DPU_PIPE *p = &d->Pipes[i];
            qct_dada_dpu_pipe_info_t *dst = &out->pipes[i];
            dst->base = p->Base;
            dst->offset = p->Offset;
            dst->origSrcSize = p->OrigSrcSize;
            dst->origImgSize = p->OrigImgSize;
            dst->origSrcXy = p->OrigSrcXy;
            dst->origOutSize = p->OrigOutSize;
            dst->origOutXy = p->OrigOutXy;
            dst->origAddr0 = p->OrigAddr0;
            dst->origAddr2 = p->OrigAddr2;
            dst->origStride0 = p->OrigStride0;
            dst->origStride1 = p->OrigStride1;
            dst->origFormat = p->OrigFormat;
            dst->origUnpack = p->OrigUnpack;
            dst->origOpMode = p->OrigOpMode;
            dst->origUbwcStatic44 = p->OrigUbwcStatic44;
            dst->origFetchConfig48 = p->OrigFetchConfig48;
        }
    }
    KeReleaseSpinLock(&a->QueueLock, old);
}

/* =========================================================================
 * External Physical DisplayPort Video-Mode Pipeline (SM8750 DPU 12.0)
 *
 * Dedicated hardware blocks (zero overlap with internal DSI0 CTL_0/LM_0-1/INTF_1):
 *   SSPP_DMA2 (0x28000, flush=BIT24, active=BIT2, max_linewidth=8192)
 *   -> LM_2   (0x46000, flush=BIT8,  active=BIT2)
 *   -> PP_2   (0x6B000, INTF_MUX=2)
 *   -> INTF_0 (0x34000, INTF_DP, CTL_INTF_ACTIVE=BIT0, CTL_INTF_FLUSH=BIT0)
 *   -> MDP_DP_PHY_INTF_SEL (0x460 = 0x41: INTF0 <-> DP_PHY_0)
 *   Controlled by CTL_1 (0x16000, video mode CTL_TOP=0xF0000000).
 * ========================================================================= */
#define DPU_DP_CTL_BASE         0x16000u
#define DPU_DP_DMA_BASE         0x28000u
#define DPU_DP_INTF_BASE        0x34000u
#define DPU_DP_LM_BASE          0x46000u
#define DPU_DP_PP_INDEX         2u
#define DPU_DP_MDP_PHY_SEL      0x460u
#define DPU_DP_DMA_FLUSH_BIT    (1u << 24)
#define DPU_DP_DMA_ACTIVE_BIT   (1u << 2)
#define DPU_DP_LM_FLUSH_BIT     (1u << 8)
#define DPU_DP_LM_ACTIVE_BIT    (1u << 2)
#define DPU_DP_INTF_FLUSH_BIT   (1u << 31)
#define DPU_DP_CTL_FLUSH_BIT    (1u << 17)
#define DPU_DP_INTF0_BIT        (1u << 0)

static VOID DpCommitPipeRegisters(QCDX_DPU *d, const QCDX_DPU_DP_FLIP *flip) {
    ULONG w = (flip->Width > 0u && flip->Width <= d->Dp.Width) ? flip->Width : d->Dp.Width;
    ULONG h = (flip->Height > 0u && flip->Height <= d->Dp.Height) ? flip->Height : d->Dp.Height;
    ULONG surfW = (flip->SurfaceWidth >= w) ? flip->SurfaceWidth : w;
    ULONG surfH = (flip->SurfaceHeight >= h) ? flip->SurfaceHeight : h;

    ULONG srcFmt = 0u, unpack = 0u, hsub = 1u, vsub = 1u;
    BOOLEAN isYuv = FALSE, hasAlpha = FALSE;
    ComputeOverlayFormatRegs(flip->Format, flip->IsTiled, flip->IsUbwc,
                             &srcFmt, &unpack, &isYuv, &hasAlpha, &hsub, &vsub);
    if (isYuv) {
        /* DMA2 only scans out RGB; fall back to X8R8G8B8 linear if unexpected */
        srcFmt = 0x000236FFu;
        unpack = 0x03020001u;
    }

    ULONG ubwcStatic = ComputeDpu12UbwcStatic(flip->Format,
                                              d->PipeCount ? d->Pipes[0].OrigUbwcStatic44 : 0u);
    ULONG fetchCfg = (d->PipeCount && d->Pipes[0].OrigFetchConfig48 &&
                      d->Pipes[0].OrigFetchConfig48 != MAXULONG)
                     ? d->Pipes[0].OrigFetchConfig48 : 0x00000087u;

    ULONG base = DPU_DP_DMA_BASE;
    ULONG srcSz = (h << 16) | w;
    ULONG imgSz = flip->IsTiled ? ((surfH << 16) | surfW) : srcSz;
    ULONG opMode = flip->IsUbwc ? 0x80000001u : 0x80000000u;

    if (!d->Dp.PipeAttached) {
        InitColdSsppPipe(d, base, flip->IsTiled, TRUE);
    } else {
        DpuWrite(d, base + 0x134u, flip->IsTiled ? 0x0000000Fu : 0x00000009u);
    }

    DpuWrite(d, base + 0x00u, srcSz);
    DpuWrite(d, base + 0x04u, imgSz);
    DpuWrite(d, base + 0x08u, 0u);
    DpuWrite(d, base + 0x0Cu, srcSz);
    DpuWrite(d, base + 0x10u, 0u);
    DpuWrite(d, base + 0x14u, (ULONG)flip->Physical);
    DpuWrite(d, base + 0x18u, 0u);
    DpuWrite(d, base + 0x1Cu, flip->IsUbwc ? (ULONG)flip->MetaPhysical : 0u);
    DpuWrite(d, base + 0x20u, 0u);
    DpuWrite(d, base + 0x24u, flip->Pitch & 0xFFFFu);
    DpuWrite(d, base + 0x28u, flip->IsUbwc ? (flip->MetaPitch & 0xFFFFu) : 0u);
    DpuWrite(d, base + 0x48u, fetchCfg);
    DpuWrite(d, base + 0x44u, ubwcStatic);
    DpuWrite(d, base + 0x170u, 0u);
    DpuWrite(d, base + 0x100u, 0u);
    DpuWrite(d, base + 0x104u, 0u);
    DpuWrite(d, base + 0x108u, srcSz);
    DpuWrite(d, base + 0x110u, 0u);
    DpuWrite(d, base + 0x114u, 0u);
    DpuWrite(d, base + 0x118u, srcSz);
    DpuWrite(d, base + 0x120u, 0u);
    DpuWrite(d, base + 0x124u, 0u);
    DpuWrite(d, base + 0x128u, srcSz);
    DpuWrite(d, base + 0x30u, srcFmt);
    DpuWrite(d, base + 0x34u, unpack);
    DpuWrite(d, base + 0x38u, opMode);
    if (flip->IsUbwc) {
        DpuWrite(d, base + 0x138u, 0x80000000u);
    }
    if (IsFp16Format(flip->Format)) {
        ProgramPipeFp16ToPq(d, base, TRUE, (ULONG)D3DDDI_COLOR_SPACE_RGB_FULL_G10_NONE_P709, FALSE);
    } else if (!d->Dp.PipeAttached) {
        ProgramPipeFp16ToPq(d, base, FALSE, 0u, FALSE);
    }

    ULONG flushMask = DPU_DP_DMA_FLUSH_BIT | DPU_DP_CTL_FLUSH_BIT;
    if (!d->Dp.PipeAttached) {
        /* Stage SSPP_DMA2 (pipe_type=0, pipe_id=2 -> 0x02) on LM_2 Stage 0 opaque */
        DpuWrite(d, DPU_DP_LM_BASE + 0x40u, 0x40000100u);
        DpuWrite(d, DPU_DP_LM_BASE + 0x44u, 0x0000C002u);
        DpuWrite(d, DPU_DP_LM_BASE + 0x48u, 0x03FF0000u);
        DpuWrite(d, DPU_DP_CTL_BASE + 0x12Cu, DPU_DP_DMA_ACTIVE_BIT);
        DpuWrite(d, DPU_DP_CTL_BASE + 0x0FCu, DPU_DP_DMA_ACTIVE_BIT);
        flushMask |= DPU_DP_LM_FLUSH_BIT;
        d->Dp.PipeAttached = TRUE;
    }

    KeMemoryBarrier();
    DpuWrite(d, DPU_DP_CTL_BASE + 0x18u, flushMask);
    InterlockedIncrement64(&d->Dp.FlipCount);
}

NTSTATUS QcdxDpuDpStart(QCDX_ADAPTER *a, const QCDX_DPU_DP_TIMING *timing) {
    if (!a || !timing) return STATUS_INVALID_PARAMETER;
    QCDX_DPU *d = a->Dpu;
    if (!d || !d->Enabled || d->Stopping || !d->Registers || d->Platform.HwVersion != 0xC0000000u) {
        return STATUS_DEVICE_NOT_READY;
    }
    if (timing->HActive < 640u || timing->HActive > 8192u ||
        timing->VActive < 480u || timing->VActive > 4320u ||
        timing->HBlank <= (timing->HSyncOffset + timing->HSyncWidth) ||
        timing->VBlank <= (timing->VSyncOffset + timing->VSyncWidth) ||
        timing->HSyncWidth == 0u || timing->VSyncWidth == 0u) {
        return STATUS_INVALID_PARAMETER;
    }

    if (InterlockedCompareExchange(&d->Dp.Active, 0, 0) != 0) {
        QcdxDpuDpStop(a);
    }

    /* Acquire exclusive access to DP pipeline registers */
    for (ULONG spin = 0u; spin < 10000u; spin++) {
        if (InterlockedCompareExchange(&d->Dp.Busy, 1, 0) == 0) break;
        KeStallExecutionProcessor(10u);
        if (spin == 9999u) return STATUS_DEVICE_BUSY;
    }

    ULONG w = timing->HActive;
    ULONG h = timing->VActive;
    ULONG hfp = timing->HSyncOffset;
    ULONG hsw = timing->HSyncWidth;
    ULONG hbp = timing->HBlank - hfp - hsw;
    ULONG vfp = timing->VSyncOffset;
    ULONG vsw = timing->VSyncWidth;
    ULONG vbp = timing->VBlank - vfp - vsw;
    ULONG hsyncPeriod = w + timing->HBlank;
    ULONG vsyncPeriod = h + timing->VBlank;

    /* 1. Ensure INTF_0 timing engine is stopped before reconfiguring */
    DpuWrite(d, DPU_DP_INTF_BASE + 0x000u, 0u);
    KeMemoryBarrier();

    /* 2. Route INTF_0 <-> DP_PHY_0 in MDP_DP_PHY_INTF_SEL (0x460) */
    ULONG curSel = DpuRead(d, DPU_DP_MDP_PHY_SEL);
    if (!d->Dp.SavedDpPhyIntfSel && curSel != MAXULONG) {
        d->Dp.OrigDpPhyIntfSel = curSel;
        d->Dp.SavedDpPhyIntfSel = TRUE;
    }
    DpuWrite(d, DPU_DP_MDP_PHY_SEL, ((curSel != MAXULONG ? curSel : 0u) & ~0x1C7u) | 0x41u);

    /* 3. Configure LM_2 (0x46000) single-mixer border-fill initially */
    DpuWrite(d, DPU_DP_LM_BASE + 0x00u, 0u);
    DpuWrite(d, DPU_DP_LM_BASE + 0x04u, (h << 16) | w);
    DpuWrite(d, DPU_DP_LM_BASE + 0x14u, 0x0000C0C0u);
    DpuWrite(d, DPU_DP_LM_BASE + 0x1Cu, 0u);
    DpuWrite(d, DPU_DP_LM_BASE + 0x20u, 0u);
    for (ULONG s = 0u; s < 11u; s++) {
        ULONG off = 0x40u + s * 0x30u;
        DpuWrite(d, DPU_DP_LM_BASE + off + 0x00u, 0u);
        DpuWrite(d, DPU_DP_LM_BASE + off + 0x04u, 0x0000C0C0u);
        DpuWrite(d, DPU_DP_LM_BASE + off + 0x08u, 0u);
    }

    /* 4. Configure INTF_0 (0x34000) DP video timing engine (non-widebus RGB888) */
    ULONG displayVStart = ((vsw + vbp) * hsyncPeriod) + (hsw + hbp);
    ULONG displayVEnd   = ((vsyncPeriod - vfp) * hsyncPeriod) - 1u - hfp;
    ULONG hsyncStartX   = hbp + hsw;
    ULONG hsyncEndX     = hsyncStartX + w - 1u;
    ULONG activeHCtl    = (hsyncEndX << 16) | hsyncStartX;
    ULONG activeVStart  = displayVStart;
    ULONG activeVEnd    = activeVStart + (h * hsyncPeriod) - 1u;
    ULONG polCtl        = ((timing->VSyncPositive ? 0u : 1u) << 1) |
                          (timing->HSyncPositive ? 0u : 1u);
    ULONG intfCfg       = (1u << 29) | (1u << 30); /* INTF_CFG_ACTIVE_H_EN | ACTIVE_V_EN */
    ULONG intfCfg2      = (1u << 4);               /* INTF_CFG2_DATA_HCTL_EN (non-widebus) */

    if ((vsw + vbp) < 24u && vfp > 1u) {
        ULONG needLines = 24u - (vsw + vbp);
        ULONG fetchLines = (needLines < (vfp - 1u)) ? needLines : (vfp - 1u);
        if (fetchLines > 0u) {
            ULONG fetchStart = (vsyncPeriod - fetchLines) * hsyncPeriod + 1u;
            DpuWrite(d, DPU_DP_INTF_BASE + 0x170u, fetchStart);
            intfCfg |= (1u << 31);
        }
    }

    DpuWrite(d, DPU_DP_INTF_BASE + 0x008u, (hsyncPeriod << 16) | hsw);
    DpuWrite(d, DPU_DP_INTF_BASE + 0x00Cu, vsyncPeriod * hsyncPeriod);
    DpuWrite(d, DPU_DP_INTF_BASE + 0x014u, vsw * hsyncPeriod);
    DpuWrite(d, DPU_DP_INTF_BASE + 0x03Cu, activeHCtl);
    DpuWrite(d, DPU_DP_INTF_BASE + 0x01Cu, displayVStart);
    DpuWrite(d, DPU_DP_INTF_BASE + 0x024u, displayVEnd);
    DpuWrite(d, DPU_DP_INTF_BASE + 0x040u, activeHCtl);
    DpuWrite(d, DPU_DP_INTF_BASE + 0x02Cu, activeVStart);
    DpuWrite(d, DPU_DP_INTF_BASE + 0x034u, activeVEnd);
    DpuWrite(d, DPU_DP_INTF_BASE + 0x044u, 0u);
    DpuWrite(d, DPU_DP_INTF_BASE + 0x048u, 0u);
    DpuWrite(d, DPU_DP_INTF_BASE + 0x04Cu, 0u);
    DpuWrite(d, DPU_DP_INTF_BASE + 0x050u, polCtl);
    DpuWrite(d, DPU_DP_INTF_BASE + 0x0A8u, 0x3u);        /* INTF_FRAME_LINE_COUNT_EN */
    DpuWrite(d, DPU_DP_INTF_BASE + 0x004u, intfCfg);
    DpuWrite(d, DPU_DP_INTF_BASE + 0x090u, 0x0000213Fu); /* 8bpc RGB888 */
    DpuWrite(d, DPU_DP_INTF_BASE + 0x060u, intfCfg2);
    DpuWrite(d, DPU_DP_INTF_BASE + 0x064u, activeHCtl);  /* INTF_DISPLAY_DATA_HCTL */
    DpuWrite(d, DPU_DP_INTF_BASE + 0x068u, 0u);          /* INTF_ACTIVE_DATA_HCTL */

    /* 5. Bind PINGPONG_2 -> INTF_0 */
    ULONG mux = DpuRead(d, DPU_DP_INTF_BASE + 0x25Cu);
    DpuWrite(d, DPU_DP_INTF_BASE + 0x25Cu, ((mux != MAXULONG ? mux : 0u) & ~0xFu) | DPU_DP_PP_INDEX);

    /* 6. Configure CTL_1 (0x16000) for video mode, flush, start, then enable INTF_0 timing engine */
    DpuWrite(d, DPU_DP_CTL_BASE + 0x014u, 0xF0000000u); /* CTL_TOP: group_id=0xF, video mode */
    DpuWrite(d, DPU_DP_CTL_BASE + 0x0E4u, 0u);          /* MERGE_3D_ACTIVE */
    DpuWrite(d, DPU_DP_CTL_BASE + 0x0E8u, 0u);          /* DSC_ACTIVE */
    DpuWrite(d, DPU_DP_CTL_BASE + 0x0ECu, 0u);          /* WB_ACTIVE */
    DpuWrite(d, DPU_DP_CTL_BASE + 0x0F0u, 0u);          /* CWB_ACTIVE */
    DpuWrite(d, DPU_DP_CTL_BASE + 0x0F4u, DPU_DP_INTF0_BIT);
    DpuWrite(d, DPU_DP_CTL_BASE + 0x0F8u, 0u);          /* CDM_ACTIVE */
    DpuWrite(d, DPU_DP_CTL_BASE + 0x130u, DPU_DP_LM_ACTIVE_BIT);
    DpuWrite(d, DPU_DP_CTL_BASE + 0x12Cu, 0u);
    DpuWrite(d, DPU_DP_CTL_BASE + 0x0FCu, 0u);
    DpuWrite(d, DPU_DP_CTL_BASE + 0x110u, DPU_DP_INTF0_BIT); /* CTL_INTF_FLUSH */
    KeMemoryBarrier();
    DpuWrite(d, DPU_DP_CTL_BASE + 0x018u, DPU_DP_LM_FLUSH_BIT | DPU_DP_INTF_FLUSH_BIT | DPU_DP_CTL_FLUSH_BIT);
    KeMemoryBarrier();
    DpuWrite(d, DPU_DP_CTL_BASE + 0x01Cu, 1u);          /* CTL_START */
    KeMemoryBarrier();
    DpuWrite(d, 0x018u, (1u << 24));                    /* Clear stale INTF_0 underrun bit */
    DpuWrite(d, DPU_DP_INTF_BASE + 0x000u, 1u);         /* INTF_TIMING_ENGINE_EN */
    KeMemoryBarrier();

    d->Dp.Width = w;
    d->Dp.Height = h;
    d->Dp.PipeAttached = FALSE;
    d->Dp.UnderrunCount = 0u;
    InterlockedExchange(&d->Dp.Active, 1);
    InterlockedExchange(&d->Dp.Busy, 0);

    QcdxTraceRecord(a, 0xDFu, (w << 16) | (h & 0xFFFFu),
                    DpuRead(d, DPU_DP_INTF_BASE + 0x26Cu),
                    DpuRead(d, DPU_DP_INTF_BASE + 0x0ACu),
                    STATUS_SUCCESS);
    return STATUS_SUCCESS;
}

NTSTATUS QcdxDpuDpFlip(QCDX_ADAPTER *a, const QCDX_DPU_DP_FLIP *flip) {
    if (!a || !flip) return STATUS_INVALID_PARAMETER;
    QCDX_DPU *d = a->Dpu;
    if (!d || !d->Enabled || d->Stopping || !d->Registers ||
        InterlockedCompareExchange(&d->Dp.Active, 0, 0) == 0) {
        return STATUS_DEVICE_NOT_READY;
    }
    if (!flip->Physical || flip->Physical > MAXULONG || !flip->Pitch || flip->Pitch > 0xFFFFu) {
        return STATUS_INVALID_PARAMETER;
    }
    if (flip->IsUbwc && (!a->EnableDpuUbwc || !flip->MetaPhysical || flip->MetaPhysical > MAXULONG ||
                         !flip->MetaPitch || flip->MetaPitch > 0xFFFFu)) {
        return STATUS_NOT_SUPPORTED;
    }

    if (InterlockedCompareExchange(&d->Dp.Busy, 1, 0) == 0) {
        if (InterlockedCompareExchange(&d->Dp.Active, 0, 0) != 0) {
            DpCommitPipeRegisters(d, flip);
            InterlockedExchange64(&d->Dp.AppliedSeq, ReadAcquire64(&d->Dp.PendingSeq));
        }
        InterlockedExchange(&d->Dp.Busy, 0);
        return STATUS_SUCCESS;
    }

    /* Rare contention: publish lock-free for QcdxDpuWork to drain */
    InterlockedIncrement64(&d->Dp.PendingSeq);
    d->Dp.PendingFlip = *flip;
    KeMemoryBarrier();
    InterlockedIncrement64(&d->Dp.PendingSeq);
    QcdxWakeDisplay(a);
    return STATUS_SUCCESS;
}

VOID QcdxDpuDpStop(QCDX_ADAPTER *a) {
    if (!a) return;
    QCDX_DPU *d = a->Dpu;
    if (!d || !d->Registers) return;

    LONG wasActive = InterlockedExchange(&d->Dp.Active, 0);
    if (!wasActive && !d->Dp.PipeAttached && !d->Dp.SavedDpPhyIntfSel) {
        return;
    }

    for (ULONG spin = 0u; spin < 10000u; spin++) {
        if (InterlockedCompareExchange(&d->Dp.Busy, 1, 0) == 0) break;
        KeStallExecutionProcessor(10u);
    }

    DpuWrite(d, DPU_DP_INTF_BASE + 0x000u, 0u); /* Disable INTF_0 timing engine */
    KeMemoryBarrier();
    if (wasActive && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        LARGE_INTEGER waitFrame;
        waitFrame.QuadPart = -200000LL; /* 20 ms (~1.2 frames @ 60Hz) for clean timing disable latch */
        KeDelayExecutionThread(KernelMode, FALSE, &waitFrame);
    }

    DpuWrite(d, DPU_DP_LM_BASE + 0x40u, 0u);
    DpuWrite(d, DPU_DP_LM_BASE + 0x44u, 0x0000C0C0u);
    DpuWrite(d, DPU_DP_LM_BASE + 0x48u, 0u);
    DpuWrite(d, DPU_DP_CTL_BASE + 0x12Cu, 0u);
    DpuWrite(d, DPU_DP_CTL_BASE + 0x0FCu, 0u);
    DpuWrite(d, DPU_DP_CTL_BASE + 0x130u, 0u);
    DpuWrite(d, DPU_DP_CTL_BASE + 0x0F4u, 0u);
    DpuWrite(d, DPU_DP_CTL_BASE + 0x110u, DPU_DP_INTF0_BIT);
    DpuWrite(d, DPU_DP_CTL_BASE + 0x018u,
             DPU_DP_DMA_FLUSH_BIT | DPU_DP_LM_FLUSH_BIT | DPU_DP_INTF_FLUSH_BIT | DPU_DP_CTL_FLUSH_BIT);
    ULONG mux = DpuRead(d, DPU_DP_INTF_BASE + 0x25Cu);
    if (mux != MAXULONG) {
        DpuWrite(d, DPU_DP_INTF_BASE + 0x25Cu, (mux & ~0xFu) | 0xFu);
    }
    if (d->Dp.SavedDpPhyIntfSel) {
        DpuWrite(d, DPU_DP_MDP_PHY_SEL, d->Dp.OrigDpPhyIntfSel);
        d->Dp.SavedDpPhyIntfSel = FALSE;
    }
    KeMemoryBarrier();

    d->Dp.PipeAttached = FALSE;
    d->Dp.Width = 0u;
    d->Dp.Height = 0u;
    InterlockedExchange(&d->Dp.Busy, 0);
}

BOOLEAN QcdxDpuDpActive(QCDX_ADAPTER *a) {
    if (!a || !a->Dpu) return FALSE;
    QCDX_DPU *d = a->Dpu;
    return (d->Enabled && !d->Stopping && InterlockedCompareExchange(&d->Dp.Active, 0, 0) != 0) ? TRUE : FALSE;
}

VOID QcdxDpuDpQueryStatus(QCDX_ADAPTER *a, QCDX_DPU_DP_STATUS *out) {
    if (!out) return;
    RtlZeroMemory(out, sizeof(*out));
    if (!a || !a->Dpu) return;
    QCDX_DPU *d = a->Dpu;
    if (!d->Enabled || d->Stopping || !d->Registers) return;
    out->Active = (InterlockedCompareExchange(&d->Dp.Active, 0, 0) != 0) ? TRUE : FALSE;
    out->PipeAttached = d->Dp.PipeAttached;
    out->FlipCount = (ULONGLONG)InterlockedCompareExchange64(&d->Dp.FlipCount, 0, 0);
    if (out->Active) {
        out->FrameCount = DpuRead(d, DPU_DP_INTF_BASE + 0x0ACu);
        out->LineCount  = DpuRead(d, DPU_DP_INTF_BASE + 0x0B0u);
        out->IntfStatus = DpuRead(d, DPU_DP_INTF_BASE + 0x26Cu);
        if (DpuRead(d, 0x014u) & (1u << 24)) {
            d->Dp.UnderrunCount++;
            DpuWrite(d, 0x018u, (1u << 24));
        }
        out->UnderrunCount = d->Dp.UnderrunCount;
    }
}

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
} QCDX_DPU_PIPE;

typedef struct {
    ULONG Base;
    ULONG Mask;
} QCDX_DPU_CTL;

#define QCDX_DPU_GC_WORDS 512u /* 1024 x 10-bit entries packed 2 per DWORD */
#define QCDX_DPU_REGDMA_PHYS  0x0AF80000ULL
#define QCDX_DPU_REGDMA_BYTES 0x7000u
#define QCDX_DPU_LUTDMA_BYTES 0x8000u /* 32 KiB physically contiguous non-cached DMA buffer */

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
    ULONG OrigLmStage1Op[2];
    ULONG OrigLmStage1Sel[2];
    ULONG OrigLmStage1Const[2];
    ULONG OrigCtlActive[6];
    ULONG OrigCtlFetchActive[6];
    ULONG LastFlushMask[6];
    BOOLEAN OverlayPipesValid;
    BOOLEAN ActiveHasOverlay;
    BOOLEAN OverlayNeedsFlush;
    ULONG Intf;
    ULONG Frame;
    ULONG AutoRefresh;
    ULONG PpMask;
    ULONG DscBpc;
    ULONG OrigMdssUbwcCtrl2;
    ULONG OrigMdssUbwcPred;
    BOOLEAN MdssUbwcUpdated;
    BOOLEAN ColorProgrammed;
    BOOLEAN ColorActive;
    volatile LONG ColorDirty;
    QCDX_DPU_COLOR *PendingColor;
    QCDX_DPU_COLOR *RetiredColor;
    BOOLEAN Restored;
    BOOLEAN ActiveIsGop;
    BOOLEAN ActiveIsTiled;
    BOOLEAN ActiveIsUbwc;
    volatile LONG Stopping;
    volatile LONG Enabled;
    volatile LONG Vsync;
    volatile LONG Kick;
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
    ULONG TxFrameStart;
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

#define DPU_CTL_OVERLAY_FLUSH_MASK ((1u << 2) | (1u << 18) | (1u << 6) | (1u << 7) | (1u << 17))
#define DPU_CTL_OVERLAY_ACTIVE_MASK ((1u << 18) | (1u << 19))

static BOOLEAN IsNv12OverlayFormat(ULONG fmt) {
    return (fmt == 103u || fmt == 0x3231564Eu);
}

static BOOLEAN IsYuy2OverlayFormat(ULONG fmt) {
    return (fmt == 107u || fmt == D3DDDIFMT_YUY2);
}

static VOID UnstageOverlayHardware(QCDX_DPU *d, BOOLEAN restoreOrig) {
    if (!d || !d->OverlayPipesValid) return;
    static const ULONG lmBases[2] = {0x44000u, 0x45000u};
    for (ULONG m = 0; m < 2u; m++) {
        if (!(d->ActiveMixers & (1u << m))) continue;
        DpuWrite(d, lmBases[m] + 0x70u, d->OrigLmStage1Op[m]);
        DpuWrite(d, lmBases[m] + 0x74u, restoreOrig ? d->OrigLmStage1Sel[m] : 0x0000C0C0u);
        DpuWrite(d, lmBases[m] + 0x78u, d->OrigLmStage1Const[m]);
    }
    for (ULONG i = 0; i < d->CtlCount; i++) {
        DpuWrite(d, d->Ctls[i].Base + 0x12Cu, d->OrigCtlActive[i]);
        DpuWrite(d, d->Ctls[i].Base + 0x0FCu, d->OrigCtlFetchActive[i]);
    }
    if (restoreOrig) {
        for (ULONG m = 0; m < 2u; m++) {
            ULONG base = PipeDescriptions[2u + m].Base;
            DpuWrite(d, base + 0xA04u, 0u);
            DpuWrite(d, base + 0x1A00u, 0u);
        }
    }
}

static VOID FlushCtls(QCDX_DPU *d) {
    KeMemoryBarrier();
    for (ULONG i = 0; i < d->CtlCount; i++) {
        ULONG mask = d->Ctls[i].Mask | (d->OverlayNeedsFlush ? DPU_CTL_OVERLAY_FLUSH_MASK : 0u);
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
    for (ULONG i = 0; i < d->PipeCount; i++) {
        const QCDX_DPU_PIPE *p = &d->Pipes[i];
        DpuWrite(d, p->Base + 0x00u, p->OrigSrcSize);
        DpuWrite(d, p->Base + 0x04u, p->OrigImgSize);
        DpuWrite(d, p->Base + 0x08u, p->OrigSrcXy);
        DpuWrite(d, p->Base + 0x0Cu, p->OrigOutSize);
        DpuWrite(d, p->Base + 0x10u, p->OrigOutXy);
        DpuWrite(d, p->Base + 0x14u, p->OrigAddr0);
        DpuWrite(d, p->Base + 0x1Cu, p->OrigAddr2);
        DpuWrite(d, p->Base + 0x24u, p->OrigStride0);
        DpuWrite(d, p->Base + 0x28u, p->OrigStride1);
        DpuWrite(d, p->Base + 0x30u, p->OrigFormat);
        DpuWrite(d, p->Base + 0x34u, p->OrigUnpack);
        DpuWrite(d, p->Base + 0x38u, p->OrigOpMode);
        DpuWrite(d, p->Base + 0x44u, p->OrigUbwcStatic44);
        DpuWrite(d, p->Base + 0x48u, p->OrigFetchConfig48);
    }
    if (d->ActiveHasOverlay || d->OverlayNeedsFlush) {
        UnstageOverlayHardware(d, TRUE);
        d->OverlayNeedsFlush = TRUE;
    }
    d->ActiveHasOverlay = FALSE;
    d->ActiveIsGop = TRUE;
    d->ActiveIsTiled = FALSE;
    d->ActiveIsUbwc = FALSE;
}

static ULONG ComputeUbwcUnpack(ULONG qctFormat, ULONG inheritedUnpack) {
    /*
     * Verified against SM8750 qcdxkm8750.sys (0x1401670c0..0x140167104 + 0x1400f7530):
     * On DPU 12.0 (UBWC_VER == 2 / UBWC 5.0), the UBWC unpack converter swaps byte 0 and
     * byte 2 for B8G8R8A8/B8G8R8X8 (0x03020001 -> 0x03010002), while R8G8B8A8 / R10G10B10A2
     * also use 0x03010002.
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
    case D3DDDIFMT_A8B8G8R8:
    case D3DDDIFMT_X8B8G8R8:
    case D3DDDIFMT_A2B10G10R10:
        /* Verified against qcdxkm8480.sys 0x140584010 idx 9..11: 0x03010002 */
        return (inheritedUnpack & 0xFC000000u) | 0x03010002u;
    default:
        return inheritedUnpack;
    }
}

static ULONG ComputeSrcFormat(ULONG qctFormat, ULONG inheritedFormat, BOOLEAN isTiled) {
    /*
     * Verified against qcdxkm8480.sys 0x1401840b8 + 0x140485d80:
     *   - 8888 formats: 0x000237FF
     *   - 10-10-10-2 formats: 0x000277FF
     *   - Adreno Macrotile (both compressed UBWC and uncompressed Macrotile):
     *     FRAME_FORMAT [31:30] = 2 (0x80000000) + UNPACK_TIGHT (bit 17 = 0x20000)
     */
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
     * and qcdxkm8480.sys 0x140178728 + 0x140177c40:
     *   - Preserve hardware-configured low [28:0] HBB/swizzle bits (0x00000101).
     *   - Set [31:29] = 6 (0xC0000000) for 8-bit RGB, or [31:29] = 2 (0x40000000) for 10-bit RGB1010102.
     */
    ULONG lowBits = (origUbwcStatic44 && origUbwcStatic44 != MAXULONG)
                    ? (origUbwcStatic44 & 0x1FFFFFFFu)
                    : 0x00000101u;
    if (qctFormat == 24u || qctFormat == D3DDDIFMT_A2B10G10R10 || qctFormat == D3DDDIFMT_A2R10G10B10) {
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
    } else if (IsYuy2OverlayFormat(fmt)) {
        srcFmt = 0x0082B23Fu;
        unpack = 0x02000100u;
        isYuv = TRUE;
        hasAlpha = FALSE;
        hsub = 2u;
        vsub = 1u;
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

    if (!isYuv && isTiled) {
        srcFmt |= 0x80020000u;
        if (isUbwc) {
            unpack = 0x03010002u;
        }
    }

    *outFmt = srcFmt;
    *outUnpack = unpack;
    *outYuv = isYuv;
    *outAlpha = hasAlpha;
    *outHsub = hsub;
    *outVsub = vsub;
}

static VOID ProgramOverlayCsc10(QCDX_DPU *d, ULONG base, BOOLEAN enable) {
    if (!enable) {
        DpuWrite(d, base + 0x1A00u, 0u);
        return;
    }
    /* dpu_csc10_YUV2RGB_601L packed 10-bit coefficients (dpu_hw_csc_setup) */
    DpuWrite(d, base + 0x1A04u, 0x00000254u); /* mv[0..1] */
    DpuWrite(d, base + 0x1A08u, 0x02540331u); /* mv[2..3] */
    DpuWrite(d, base + 0x1A0Cu, 0x1E601F37u); /* mv[4..5] */
    DpuWrite(d, base + 0x1A10u, 0x04090254u); /* mv[6..7] */
    DpuWrite(d, base + 0x1A14u, 0x00000000u); /* mv[8] */
    DpuWrite(d, base + 0x1A18u, 0x004003ACu); /* pre_lv[0..1]: (0x40 << 16) | 0x3ac */
    DpuWrite(d, base + 0x1A1Cu, 0x004003C0u); /* pre_lv[2..3]: (0x40 << 16) | 0x3c0 */
    DpuWrite(d, base + 0x1A20u, 0x004003C0u); /* pre_lv[4..5]: (0x40 << 16) | 0x3c0 */
    DpuWrite(d, base + 0x1A24u, 0x000003FFu); /* post_lv[0..1]: (0 << 16) | 0x3ff */
    DpuWrite(d, base + 0x1A28u, 0x000003FFu); /* post_lv[2..3]: (0 << 16) | 0x3ff */
    DpuWrite(d, base + 0x1A2Cu, 0x000003FFu); /* post_lv[4..5]: (0 << 16) | 0x3ff */
    DpuWrite(d, base + 0x1A30u, 0x0000FFC0u); /* pre_bv[0]: -64 */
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
                                  BOOLEAN isYuv, BOOLEAN hasAlpha, BOOLEAN enable) {
    /* Clear/program SW_PIX_EXT */
    ULONG srcSz = (srcH << 16) | srcW;
    ULONG uvSz = ((srcH / vsub) << 16) | (srcW / hsub);
    DpuWrite(d, base + 0x100u, 0u);
    DpuWrite(d, base + 0x104u, 0u);
    DpuWrite(d, base + 0x108u, srcSz);
    DpuWrite(d, base + 0x110u, 0u);
    DpuWrite(d, base + 0x114u, 0u);
    DpuWrite(d, base + 0x118u, uvSz);
    DpuWrite(d, base + 0x120u, 0u);
    DpuWrite(d, base + 0x124u, 0u);
    DpuWrite(d, base + 0x128u, srcSz);

    if (!enable) {
        DpuWrite(d, base + 0xA04u, 0u);
        return;
    }

    ULONG stepYH = (ULONG)(((ULONGLONG)srcW << 21) / dstW);
    ULONG stepYV = (ULONG)(((ULONGLONG)srcH << 21) / dstH);
    ULONG stepUvH = stepYH / hsub;
    ULONG stepUvV = stepYV / vsub;

    DpuWrite(d, base + 0xA10u, stepYH);
    DpuWrite(d, base + 0xA14u, stepYV);
    DpuWrite(d, base + 0xA18u, stepUvH);
    DpuWrite(d, base + 0xA1Cu, stepUvV);
    DpuWrite(d, base + 0xA20u, 0x02040204u);
    DpuWrite(d, base + 0xA40u, srcSz);
    DpuWrite(d, base + 0xA44u, uvSz);
    DpuWrite(d, base + 0xA48u, (dstH << 16) | dstW);
    DpuWrite(d, base + 0xA90u, 0u);
    DpuWrite(d, base + 0xA94u, 0u);
    DpuWrite(d, base + 0xA98u, 0u);
    DpuWrite(d, base + 0xA9Cu, 0u);

    ULONG scalerOp = (1u << 0) | (3u << 16) | (1u << 31);
    if (isYuv) {
        scalerOp |= (1u << 12) | (3u << 24);
    }
    if (hasAlpha) {
        scalerOp |= (1u << 10) | (1u << 29);
    }
    DpuWrite(d, base + 0xA04u, scalerOp);
}

static VOID ProgramOverlayPipes(QCDX_DPU *d, const QCDX_DPU_FLIP *flip) {
    static const ULONG lmBases[2] = {0x44000u, 0x45000u};
    ULONG leftW = (d->PipeCount >= 2u && d->Pipes[0].OrigOutSize)
                  ? (d->Pipes[0].OrigOutSize & 0xFFFFu)
                  : (d->Adapter->DisplayInfo.Width / 2u);
    if (!leftW || leftW >= d->Adapter->DisplayInfo.Width) {
        leftW = d->Adapter->DisplayInfo.Width / 2u;
    }

    ULONG dstX0 = flip->OverlayDstX;
    ULONG dstX1 = dstX0 + flip->OverlayDstWidth;
    BOOLEAN useHalf[2];
    useHalf[0] = (dstX0 < leftW) && ((d->ActiveMixers & 1u) != 0u);
    useHalf[1] = (dstX1 > leftW) && ((d->ActiveMixers & 2u) != 0u);

    ULONG srcFmt = 0u, unpack = 0u, hsub = 1u, vsub = 1u;
    BOOLEAN isYuv = FALSE, hasAlpha = FALSE;
    ComputeOverlayFormatRegs(flip->OverlayFormat, flip->OverlayIsTiled, flip->OverlayIsUbwc,
                             &srcFmt, &unpack, &isYuv, &hasAlpha, &hsub, &vsub);
    BOOLEAN isNv12 = IsNv12OverlayFormat(flip->OverlayFormat);

    ULONG ubwcStatic = ComputeDpu12UbwcStatic(flip->OverlayFormat,
                                              d->PipeCount ? d->Pipes[0].OrigUbwcStatic44 : 0u);
    ULONG fetchCfg = (d->PipeCount && d->Pipes[0].OrigFetchConfig48 &&
                      d->Pipes[0].OrigFetchConfig48 != MAXULONG)
                     ? d->Pipes[0].OrigFetchConfig48 : 0x00000087u;

    ULONG activeOverlayBits = 0u;
    for (ULONG m = 0; m < 2u; m++) {
        if (!(d->ActiveMixers & (1u << m))) continue;
        if (!useHalf[m]) {
            DpuWrite(d, lmBases[m] + 0x74u, 0x0000C0C0u);
            DpuWrite(d, lmBases[m] + 0x70u, d->OrigLmStage1Op[m]);
            DpuWrite(d, lmBases[m] + 0x78u, d->OrigLmStage1Const[m]);
            continue;
        }

        ULONG base = PipeDescriptions[2u + m].Base;
        activeOverlayBits |= PipeDescriptions[2u + m].Active;

        ULONG hDstX0 = (m == 0u) ? dstX0 : (dstX0 > leftW ? dstX0 : leftW);
        ULONG hDstX1 = (m == 0u) ? (dstX1 < leftW ? dstX1 : leftW) : dstX1;
        ULONG hDstW = hDstX1 - hDstX0;
        ULONG hDstH = flip->OverlayDstHeight;
        ULONG lmLocalX = (m == 0u) ? hDstX0 : (hDstX0 - leftW);
        ULONG hDstY = flip->OverlayDstY;

        ULONG hSrcX = flip->OverlaySrcX;
        ULONG hSrcW = flip->OverlaySrcWidth;
        if (useHalf[0] && useHalf[1]) {
            ULONG splitSrcOff = (ULONG)(((ULONGLONG)(leftW - dstX0) * flip->OverlaySrcWidth) / flip->OverlayDstWidth);
            if (hsub > 1u) splitSrcOff &= ~(hsub - 1u);
            if (splitSrcOff < hsub) {
                splitSrcOff = hsub;
            }
            if (splitSrcOff + hsub > flip->OverlaySrcWidth && flip->OverlaySrcWidth >= hsub * 2u) {
                splitSrcOff = flip->OverlaySrcWidth - hsub;
            }
            if (m == 0u) {
                hSrcW = (splitSrcOff <= flip->OverlaySrcWidth) ? splitSrcOff : flip->OverlaySrcWidth;
            } else {
                if (splitSrcOff >= flip->OverlaySrcWidth) {
                    splitSrcOff = (flip->OverlaySrcWidth > hsub) ? (flip->OverlaySrcWidth - hsub) : 0u;
                }
                hSrcX = flip->OverlaySrcX + splitSrcOff;
                hSrcW = flip->OverlaySrcWidth - splitSrcOff;
            }
        }
        ULONG hSrcY = flip->OverlaySrcY;
        ULONG hSrcH = flip->OverlaySrcHeight;
        BOOLEAN needScaler = isYuv || (hSrcW != hDstW) || (hSrcH != hDstH);

        ULONG opMode = flip->OverlayIsUbwc ? 0x80000001u : (flip->OverlayIsTiled ? 0x80000000u : 0u);
        if (needScaler) {
            opMode |= 0x80000000u; /* SW_PIX_EXT_OVERRIDE */
        }

        DpuWrite(d, base + 0x00u, (hSrcH << 16) | hSrcW);
        DpuWrite(d, base + 0x04u, (flip->OverlaySurfaceHeight << 16) | flip->OverlaySurfaceWidth);
        DpuWrite(d, base + 0x08u, (hSrcY << 16) | hSrcX);
        DpuWrite(d, base + 0x0Cu, (hDstH << 16) | hDstW);
        DpuWrite(d, base + 0x10u, (hDstY << 16) | lmLocalX);
        DpuWrite(d, base + 0x14u, (ULONG)flip->OverlayPhysical);
        DpuWrite(d, base + 0x18u, isNv12 ? (ULONG)flip->OverlayPlane1Physical : 0u);
        DpuWrite(d, base + 0x1Cu, flip->OverlayIsUbwc ? (ULONG)flip->OverlayMetaPhysical : 0u);
        DpuWrite(d, base + 0x24u,
                 (flip->OverlayPitch & 0xFFFFu) |
                 (isNv12 ? ((flip->OverlayPlane1Pitch & 0xFFFFu) << 16) : 0u));
        DpuWrite(d, base + 0x28u, flip->OverlayIsUbwc ? (flip->OverlayMetaPitch & 0xFFFFu) : 0u);
        DpuWrite(d, base + 0x48u, fetchCfg);
        DpuWrite(d, base + 0x44u, ubwcStatic);
        DpuWrite(d, base + 0x170u, 0u);
        DpuWrite(d, base + 0x30u, srcFmt);
        DpuWrite(d, base + 0x34u, unpack);
        DpuWrite(d, base + 0x38u, opMode);
        if (flip->OverlayIsUbwc) {
            DpuWrite(d, base + 0x138u, 0x80000000u);
        }

        ProgramOverlayCsc10(d, base, isYuv);
        ProgramOverlayScaler3(d, base, hSrcW, hSrcH, hDstW, hDstH, hsub, vsub, isYuv, hasAlpha, needScaler);

        ULONG blendOp = (flip->OverlayAlphaBlend && hasAlpha) ? 0x00000600u : 0x00000100u;
        blendOp |= (d->OrigLmStage1Op[m] & 0x40000000u);
        DpuWrite(d, lmBases[m] + 0x70u, blendOp);
        DpuWrite(d, lmBases[m] + 0x74u, 0x0000C000u | (0x42u + m));
        DpuWrite(d, lmBases[m] + 0x78u, 0x03FF0000u);
    }

    for (ULONG i = 0; i < d->CtlCount; i++) {
        DpuWrite(d, d->Ctls[i].Base + 0x12Cu, d->OrigCtlActive[i] | activeOverlayBits);
        DpuWrite(d, d->Ctls[i].Base + 0x0FCu, d->OrigCtlFetchActive[i] | activeOverlayBits);
    }
}

static VOID ProgramFlipPipes(QCDX_DPU *d, const QCDX_DPU_FLIP *flip) {
    for (ULONG i = 0; i < d->PipeCount; i++) {
        const QCDX_DPU_PIPE *p = &d->Pipes[i];
        if (flip->IsTiled) {
            /*
             * Split-pipe Macrotile / UBWC rule (qcdxkm8480.sys 0x140177ad8 + 0x140178580):
             * Both left (x=0) and right (x=600) SSPP pipes receive the EXACT SAME surface
             * base address in SRC0_ADDR (+0x14), while SRC_XY (+0x08) selects (0, 0) on
             * VIG0 and (600, 0) on VIG1. BWC_EN (OP_MODE bit 0) is set ONLY when flip->IsUbwc
             * is TRUE (ubwcFlagPitch > 0); uncompressed Adreno Macrotile sets BWC_EN = 0
             * while keeping FRAME_FORMAT = 2 (0x80000000) and UBWC_STATIC_CTRL (+0x44).
             */
            ULONG srcXy = (p->PixelY << 16) | p->PixelX;
            ULONG fmt = ComputeSrcFormat(flip->Format, p->OrigFormat, TRUE);
            ULONG unpack = ComputeUbwcUnpack(flip->Format, p->OrigUnpack);
            ULONG opMode = (p->OrigOpMode & ~0x6001u) | (flip->IsUbwc ? 0x80000001u : 0x80000000u);
            ULONG ubwcStatic = ComputeDpu12UbwcStatic(flip->Format, p->OrigUbwcStatic44);
            ULONG fetchCfg = (p->OrigFetchConfig48 && p->OrigFetchConfig48 != MAXULONG)
                             ? p->OrigFetchConfig48 : 0x00000087u;

            ULONG imgSize = (d->Adapter->DisplayInfo.Height << 16) | d->Adapter->DisplayInfo.Width;
            DpuWrite(d, p->Base + 0x04u, imgSize);
            DpuWrite(d, p->Base + 0x08u, srcXy);
            DpuWrite(d, p->Base + 0x14u, (ULONG)flip->Physical);
            if (flip->IsUbwc) {
                DpuWrite(d, p->Base + 0x1Cu, (ULONG)flip->MetaPhysical);
                DpuWrite(d, p->Base + 0x28u, (p->OrigStride1 & 0xFFFF0000u) | (flip->MetaPitch & 0xFFFFu));
            } else if (d->ActiveIsUbwc) {
                DpuWrite(d, p->Base + 0x1Cu, p->OrigAddr2);
                DpuWrite(d, p->Base + 0x28u, p->OrigStride1);
            }
            DpuWrite(d, p->Base + 0x24u, (p->OrigStride0 & 0xFFFF0000u) | (flip->Pitch & 0xFFFFu));
            DpuWrite(d, p->Base + 0x48u, fetchCfg);
            DpuWrite(d, p->Base + 0x44u, ubwcStatic);
            DpuWrite(d, p->Base + 0x30u, fmt);
            DpuWrite(d, p->Base + 0x34u, unpack);
            DpuWrite(d, p->Base + 0x38u, opMode);
            if (flip->IsUbwc) {
                if (d->ActiveIsUbwc) {
                    ULONG prevErr = DpuRead(d, p->Base + 0x138u);
                    if (prevErr && prevErr != MAXULONG) {
                        InterlockedOr(&d->LatchedUbwcErr, (LONG)prevErr);
                    }
                }
                DpuWrite(d, p->Base + 0x138u, 0x80000000u); /* Clear SSPP_UBWC_ERROR_STATUS */
            }
        } else {
            ULONG fmt = ComputeSrcFormat(flip->Format, p->OrigFormat, FALSE);
            ULONG unpack = ComputeLinearUnpack(flip->Format, p->OrigUnpack);
            ULONG opMode = p->OrigOpMode & ~1u; /* Clear BWC_EN */

            if (d->ActiveIsTiled) {
                DpuWrite(d, p->Base + 0x04u, p->OrigImgSize);
                DpuWrite(d, p->Base + 0x08u, p->OrigSrcXy);
                DpuWrite(d, p->Base + 0x1Cu, p->OrigAddr2);
                DpuWrite(d, p->Base + 0x28u, p->OrigStride1);
                DpuWrite(d, p->Base + 0x44u, p->OrigUbwcStatic44);
                DpuWrite(d, p->Base + 0x48u, p->OrigFetchConfig48);
            }
            DpuWrite(d, p->Base + 0x14u, (ULONG)flip->Physical + p->Offset);
            DpuWrite(d, p->Base + 0x24u, (p->OrigStride0 & 0xFFFF0000u) | (flip->Pitch & 0xFFFFu));
            DpuWrite(d, p->Base + 0x30u, fmt);
            DpuWrite(d, p->Base + 0x34u, unpack);
            DpuWrite(d, p->Base + 0x38u, opMode);
        }
    }
    if (flip->HasOverlay && d->OverlayPipesValid) {
        ProgramOverlayPipes(d, flip);
        d->ActiveHasOverlay = TRUE;
        d->OverlayNeedsFlush = TRUE;
    } else if (d->ActiveHasOverlay) {
        UnstageOverlayHardware(d, FALSE);
        d->ActiveHasOverlay = FALSE;
        d->OverlayNeedsFlush = TRUE;
    } else {
        d->OverlayNeedsFlush = FALSE;
    }
    d->ActiveIsGop = FALSE;
    d->ActiveIsTiled = flip->IsTiled;
    d->ActiveIsUbwc = flip->IsUbwc;
}

static VOID CompleteTx(QCDX_DPU *d) {
    d->LastCommittedFlip = d->TxFlip;
    InterlockedExchange64((volatile LONG64 *)&d->Adapter->ScanoutAddress, (LONG64)d->TxFlip.WddmAddress);
    InterlockedExchange64((volatile LONG64 *)&d->Adapter->PresentedAddress, (LONG64)d->TxFlip.WddmAddress);
    if (d->TxFlip.HasPresentId0) {
        InterlockedExchange64(&d->Adapter->MpoPresentId[0], (LONG64)d->TxFlip.PresentId0);
        InterlockedExchange(&d->Adapter->MpoPlaneActive[0], 1);
    }
    if (d->TxFlip.HasOverlay && d->TxFlip.HasPresentId1) {
        InterlockedExchange64(&d->Adapter->MpoPresentId[1], (LONG64)d->TxFlip.PresentId1);
        InterlockedExchange(&d->Adapter->MpoPlaneActive[1], 1);
    } else if (d->TxFlip.HasPresentId0) {
        InterlockedExchange(&d->Adapter->MpoPlaneActive[1], 0);
    }
    InterlockedExchange64(&d->Applied, d->TxSequence);
    if (d->TxFlip.IsDirectFlip) {
        InterlockedIncrement64(&d->DirectFlipCount);
    }
    if (d->TxFlip.HasOverlay) {
        InterlockedIncrement64(&d->MpoFlipCount);
    }
    if (d->TxFlip.IsUbwc) {
        InterlockedIncrement64(&d->UbwcFlipCount);
        InterlockedIncrement64(&d->TiledFlipCount);
        InterlockedExchange(&d->LastFlipMode, 2);
    } else if (d->TxFlip.IsTiled) {
        InterlockedIncrement64(&d->TiledFlipCount);
        InterlockedExchange(&d->LastFlipMode, 3);
    } else {
        InterlockedExchange(&d->LastFlipMode, 1);
    }
    d->TxState = 0u;
}

static VOID FallbackToGopOnError(QCDX_DPU *d, NTSTATUS status) {
    RestoreTxGate(d);
    ProgramInheritedGopPipes(d);
    FlushCtls(d);
    d->TxState = 4u;
    InterlockedExchange(&d->Enabled, 0);
    InterlockedIncrement64(&d->Adapter->GopFallbackCount);
    InterlockedExchange(&d->LastFlipMode, 0);
    QcdxTraceRecord(d->Adapter, 0xF4u, d->TxState, (uint32_t)d->Applied, (uint32_t)d->Queued, status);
    InterlockedExchange(&d->Adapter->FlipPending, 1);
    QcdxWakeDisplay(d->Adapter);
}

static BOOLEAN AdvanceTransaction(PVOID context) {
    QCDX_DPU *d = context;
    if (d->Stopping || !d->Enabled || d->TxState == 4u) return TRUE;
    ULONGLONG now = PreciseTime();
    if (d->TxState == 1u && now >= d->TxDeadline) {
        FallbackToGopOnError(d, STATUS_IO_TIMEOUT);
        return TRUE;
    }
    if (!d->TxState) {
        if (!d->Adapter->PanelOn) return TRUE;
        LONG64 seq = ReadAcquire64(&d->Queued);
        if ((seq & 1) || seq <= ReadAcquire64(&d->Applied)) return TRUE;
        d->TxSequence = seq;
        d->TxFlip = d->PendingFlip;
        KeMemoryBarrier();
        if (ReadAcquire64(&d->Queued) != seq) {
            /* New flip arrived concurrently; retry on next poll */
            return TRUE;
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
        d->TxGated = TRUE;
        /* Prepare commit: gate automatic kickoff until atomic SSPP + CTL_FLUSH completes */
        DpuWrite(d, d->Intf + 0x288u, d->TxSync & ~(1u << 20));
        DpuWrite(d, d->Intf + 0x2B4u, d->TxAuto & ~(1u << 31));
        KeMemoryBarrier();
        if ((DpuRead(d, d->Intf + 0x288u) & (1u << 20)) ||
            (DpuRead(d, d->Intf + 0x2B4u) & (1u << 31))) {
            FallbackToGopOnError(d, STATUS_IO_DEVICE_ERROR);
            return TRUE;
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
            FallbackToGopOnError(d, STATUS_IO_DEVICE_ERROR);
            return TRUE;
        }
        ProgramFlipPipes(d, &d->TxFlip);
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
        for (ULONG i = 0; i < d->CtlCount; i++) {
            ULONG mask = d->Ctls[i].Mask |
                         (flushDspp ? (1u << 29) : 0u) |
                         (d->OverlayNeedsFlush ? DPU_CTL_OVERLAY_FLUSH_MASK : 0u);
            d->LastFlushMask[i] = mask;
            DpuWrite(d, d->Ctls[i].Base + 0x18u, mask);
        }
        d->TxFrameStart = ReadTxFrame(d);
        RestoreTxGate(d);
        d->TxState = 2u;
        return TRUE;
    }

    ULONG event = DpuRead(d, d->Intf + 0x804u);
    ULONG done = DpuRead(d, 0x14u) & d->PpMask;
    if (d->TxState == 2u && A830DpuCommitComplete(d->TxFrameStart, ReadTxFrame(d),
                                                   active, event, done, FlushComplete(d))) {
        if (d->ActiveIsUbwc) {
            for (ULONG i = 0; i < d->PipeCount; i++) {
                ULONG err = DpuRead(d, d->Pipes[i].Base + 0x138u);
                if (err && err != MAXULONG) {
                    InterlockedOr(&d->LatchedUbwcErr, (LONG)err);
                }
            }
        }
        CompleteTx(d);
    } else if (d->TxState == 2u && now >= d->TxDeadline) {
        FallbackToGopOnError(d, STATUS_IO_TIMEOUT);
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
    if (d->Stopping || !d->Enabled) return;

    LONG64 prevApplied = ReadAcquire64(&d->Applied);
    BOOLEAN advanced = FALSE;
    (VOID)d->Adapter->Dxgk.DxgkCbSynchronizeExecution(
        d->Adapter->Dxgk.DeviceHandle, AdvanceTransaction, d, 0, &advanced);
    if (!d->Enabled || d->Stopping) return;
    BOOLEAN txCompleted = (ReadAcquire64(&d->Applied) > prevApplied);

    ULONGLONG now = PreciseTime();
    d->CurTxFrame = ReadTxFrame(d);
    if (DpuRead(d, d->Intf + 0x804u) & 8u) {
        DpuWrite(d, d->Intf + 0x808u, 8u);
        d->TeCounter++;
        InterlockedIncrement64(&d->TeEdgeCount);
    }
    ULONG frame = d->TeCounter;
    if (frame != d->Frame) {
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
    } else if (txCompleted && d->Vsync && d->Adapter->ScanoutPitch) {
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
    if ((!d->Vsync && d->Applied == ReadAcquire64(&d->Queued)) ||
        (d->LastEdge && now - d->LastEdge > d->Period * 2ULL) ||
        (!d->LastEdge && now - d->PollBegin > d->Period * 2ULL)) {
        wait = 83333ULL;
    }
    if (d->TxState || (d->Adapter->PanelOn && ReadAcquire64(&d->Queued) > ReadAcquire64(&d->Applied))) {
        wait = 1500ULL;
    }
    if (!d->Vsync && !d->TxState && (!d->Adapter->PanelOn || ReadAcquire64(&d->Queued) <= ReadAcquire64(&d->Applied))) {
        return;
    }
    if (!d->Stopping && d->Enabled) {
        ExSetTimer(d->Timer, -(LONGLONG)wait, 0, NULL);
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
        (InterlockedExchange(&d->Kick, 0) || ReadAcquire64(&d->Queued) > ReadAcquire64(&d->Applied))) {
        ExSetTimer(d->Timer, -1000LL, 0, NULL);
    }
    KeReleaseSpinLock(&a->QueueLock, old);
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

NTSTATUS QcdxDpuQueue(QCDX_ADAPTER *a, const QCDX_DPU_FLIP *flip) {
    if (!a || !flip) return STATUS_INVALID_PARAMETER;
    QCDX_DPU *d = a->Dpu;
    if (!d || !d->Enabled || d->Stopping || d->TxState == 4u) return STATUS_DEVICE_NOT_READY;
    if (!flip->Physical || flip->Physical > MAXULONG ||
        flip->Pitch < a->DisplayInfo.Width * 4u || flip->Pitch > 0xFFFFu) {
        return STATUS_INVALID_PARAMETER;
    }
    if (flip->IsUbwc) {
        if (!a->EnableDpuUbwc || !flip->MetaPhysical || flip->MetaPhysical > MAXULONG ||
            !flip->MetaPitch || flip->MetaPitch > 0xFFFFu) {
            return STATUS_NOT_SUPPORTED;
        }
    } else if (!flip->IsTiled) {
        if ((ULONGLONG)flip->Pitch * a->DisplayInfo.Height > MAXULONG - flip->Physical) {
            return STATUS_INVALID_PARAMETER;
        }
    }
    if (flip->HasOverlay) {
        if (!d->OverlayPipesValid || !flip->OverlayPhysical || flip->OverlayPhysical > MAXULONG ||
            !flip->OverlayPitch || flip->OverlayPitch > 0xFFFFu ||
            !flip->OverlaySrcWidth || !flip->OverlaySrcHeight ||
            !flip->OverlayDstWidth || !flip->OverlayDstHeight ||
            !flip->OverlaySurfaceWidth || !flip->OverlaySurfaceHeight ||
            flip->OverlaySrcX + flip->OverlaySrcWidth > flip->OverlaySurfaceWidth ||
            flip->OverlaySrcY + flip->OverlaySrcHeight > flip->OverlaySurfaceHeight ||
            flip->OverlayDstX + flip->OverlayDstWidth > a->DisplayInfo.Width ||
            flip->OverlayDstY + flip->OverlayDstHeight > a->DisplayInfo.Height) {
            return STATUS_INVALID_PARAMETER;
        }
        if (IsNv12OverlayFormat(flip->OverlayFormat)) {
            if (!flip->OverlayPlane1Physical || flip->OverlayPlane1Physical > MAXULONG ||
                !flip->OverlayPlane1Pitch || flip->OverlayPlane1Pitch > 0xFFFFu ||
                flip->OverlayIsTiled) {
                return STATUS_INVALID_PARAMETER;
            }
        } else if (IsYuy2OverlayFormat(flip->OverlayFormat)) {
            if (flip->OverlayIsTiled) {
                return STATUS_INVALID_PARAMETER;
            }
        } else if (flip->OverlayIsUbwc) {
            if (!a->EnableDpuUbwc || !flip->OverlayMetaPhysical || flip->OverlayMetaPhysical > MAXULONG ||
                !flip->OverlayMetaPitch || flip->OverlayMetaPitch > 0xFFFFu) {
                return STATUS_NOT_SUPPORTED;
            }
        }
    }

    InterlockedIncrement64(&d->Queued); /* Odd: write in progress */
    d->PendingFlip = *flip;
    KeMemoryBarrier();
    InterlockedIncrement64(&d->Queued); /* Even: published */
    InterlockedExchange(&d->Kick, 1);
    QcdxWakeDisplay(a);
    return STATUS_SUCCESS;
}

VOID QcdxDpuEnableVsync(QCDX_ADAPTER *a, BOOLEAN enabled) {
    if (!a) return;
    if (KeGetCurrentIrql() > DISPATCH_LEVEL) {
        QCDX_DPU *d = a->Dpu;
        if (d && !d->Stopping) InterlockedExchange(&d->Vsync, enabled ? 1 : 0);
        if (enabled) QcdxWakeDisplay(a);
        return;
    }
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    QCDX_DPU *d = a->Dpu;
    if (d && !d->Stopping) {
        InterlockedExchange(&d->Vsync, enabled ? 1 : 0);
        if (enabled && d->Enabled && d->Timer) ExSetTimer(d->Timer, -2000LL, 0, NULL);
    }
    KeReleaseSpinLock(&a->QueueLock, old);
}

VOID QcdxDpuRestoreRegisters(QCDX_ADAPTER *a) {
    if (!a) return;
    QCDX_DPU *d = a->Dpu;
    if (!d || !d->Registers || d->Restored) return;
    RestoreTxGate(d);
    if (d->Mdss && d->MdssUbwcUpdated) {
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
    d->OrigMdssUbwcCtrl2 = READ_REGISTER_ULONG((PULONG)(d->Mdss + 0x150u));
    d->OrigMdssUbwcPred = READ_REGISTER_ULONG((PULONG)(d->Mdss + 0x154u));
    if (a->EnableDpuUbwc && a->ChipIdOverride == QCT_CHIP_ID_ADRENO_830 &&
        d->Platform.HwVersion == 0xC0000000u) {
        /*
         * SM8750 DPU 12.0 (UBWC 5.0, upstream Linux msm_mdss_setup_ubwc_dec_50):
         * Xiaomi 15 UEFI leaves REG_MDSS_UBWC_CTRL_2 (+0x150) at 3 (UBWC 4.3), which
         * causes DPU12 to decode constant-color tiles cleanly while rejecting Adreno 830
         * UBWC 5.0 compressed blocks. Program CTRL_2 = 4 (UBWC 5.0) and PREDICTION_MODE = 1
         * while preserving UEFI's verified UBWC_STATIC (+0x144 = 0x0000103E).
         */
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
        BOOLEAN vigOk = TRUE;
        for (ULONG m = 0; m < 2u; m++) {
            d->OrigLmStage1Op[m] = DpuRead(d, lmBases[m] + 0x70u);
            d->OrigLmStage1Sel[m] = DpuRead(d, lmBases[m] + 0x74u);
            d->OrigLmStage1Const[m] = DpuRead(d, lmBases[m] + 0x78u);
            if (DpuRead(d, PipeDescriptions[2u + m].Base + 0x30u) == MAXULONG) {
                vigOk = FALSE;
            }
        }
        d->OverlayPipesValid = vigOk;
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
    ExSetTimer(d->Timer, -10000LL, 0, NULL);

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
    /* Wait up to 35 ms for any in-flight DPU flip commit to finish before DSI 0x28 Display Off. */
    ULONGLONG deadline = KeQueryInterruptTime() + 350000ULL;
    LARGE_INTEGER delay;
    delay.QuadPart = -10000LL; /* 1 ms */
    while (d->TxState != 0u && d->TxState != 4u && d->Enabled && !d->Stopping &&
           KeQueryInterruptTime() < deadline) {
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
    }
}

VOID QcdxDpuNotifyPanelOn(QCDX_ADAPTER *a) {
    if (!a) return;
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    QCDX_DPU *d = a->Dpu;
    if (d && d->Enabled && !d->Stopping && d->Timer) {
        ExSetTimer(d->Timer, -1500LL, 0, NULL);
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
            (d->Vsync || d->TxState || ReadAcquire64(&d->Queued) > ReadAcquire64(&d->Applied))) {
            ExSetTimer(d->Timer, -1500LL, 0, NULL);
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
        if (!(q & 1) && q <= ap && d->LastCommittedFlip.Physical != 0ULL) {
            InterlockedIncrement64(&d->Queued);
            d->PendingFlip = d->LastCommittedFlip;
            KeMemoryBarrier();
            InterlockedIncrement64(&d->Queued);
        }
        if (d->Timer) {
            ExSetTimer(d->Timer, -1500LL, 0, NULL);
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
        if (!(q & 1) && q <= ap && d->LastCommittedFlip.Physical != 0ULL) {
            InterlockedIncrement64(&d->Queued);
            d->PendingFlip = d->LastCommittedFlip;
            KeMemoryBarrier();
            InterlockedIncrement64(&d->Queued);
        }
        if (d->Timer) {
            ExSetTimer(d->Timer, -1500LL, 0, NULL);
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
        out->mdssUbwcStatic = d->Mdss ? READ_REGISTER_ULONG((PULONG)(d->Mdss + 0x144u)) : d->Platform.MdssUbwcStatic;
        out->mdssUbwcCtrl2 = d->Mdss ? READ_REGISTER_ULONG((PULONG)(d->Mdss + 0x150u)) : d->Platform.MdssUbwcCtrl2;
        out->mdssBwc = d->Mdss ? READ_REGISTER_ULONG((PULONG)(d->Mdss + 0x154u)) : d->Platform.MdssBwc;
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
            if (d->Registers && d->ActiveIsUbwc) {
                for (ULONG ei = 0; ei < d->PipeCount; ei++) {
                    ULONG liveErr = DpuRead(d, d->Pipes[ei].Base + 0x138u);
                    if (liveErr && liveErr != MAXULONG) err |= liveErr;
                }
            }
            out->ubwcErrStatus = err;
        }
        out->smmuSmr[0] = d->Platform.Smr[0];
        out->smmuSmr[1] = d->Platform.Smr[1];
        out->smmuS2cr[0] = d->Platform.S2cr[0];
        out->smmuS2cr[1] = d->Platform.S2cr[1];
        out->lastTileFlags = d->LastCommittedFlip.TileUbwcFlags;
        out->lastFormat = d->LastCommittedFlip.Format;
        out->lastPitch = d->LastCommittedFlip.Pitch;
        out->lastMetaPitch = d->LastCommittedFlip.MetaPitch;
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

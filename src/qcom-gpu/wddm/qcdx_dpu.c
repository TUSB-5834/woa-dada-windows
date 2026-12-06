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

typedef struct {
    QCDX_ADAPTER *Adapter;
    QCDX_DPU_PLATFORM Platform;
    PUCHAR Mdss;
    PUCHAR Registers;
    PUCHAR Smmu;
    PUCHAR Gcc;
    PUCHAR Dispcc;
    ULONG ClockAdded;
    PEX_TIMER Timer;
    QCDX_DPU_PIPE Pipes[10];
    ULONG PipeCount;
    QCDX_DPU_CTL Ctls[6];
    ULONG CtlCount;
    ULONG Intf;
    ULONG Frame;
    ULONG AutoRefresh;
    ULONG PpMask;
    ULONG OrigMdssUbwcCtrl2;
    ULONG OrigMdssUbwcPred;
    BOOLEAN MdssUbwcUpdated;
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

static VOID FlushCtls(QCDX_DPU *d) {
    KeMemoryBarrier();
    for (ULONG i = 0; i < d->CtlCount; i++) {
        DpuWrite(d, d->Ctls[i].Base + 0x18u, d->Ctls[i].Mask);
    }
    if (!d->AutoRefresh) {
        for (ULONG i = 0; i < d->CtlCount; i++) {
            DpuWrite(d, d->Ctls[i].Base + 0x1Cu, 1u);
        }
    }
}

static BOOLEAN FlushComplete(QCDX_DPU *d) {
    for (ULONG i = 0; i < d->CtlCount; i++) {
        if (DpuRead(d, d->Ctls[i].Base + 0x18u) & d->Ctls[i].Mask) return FALSE;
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
    d->ActiveIsGop = FALSE;
    d->ActiveIsTiled = flip->IsTiled;
    d->ActiveIsUbwc = flip->IsUbwc;
}

static VOID CompleteTx(QCDX_DPU *d) {
    d->LastCommittedFlip = d->TxFlip;
    InterlockedExchange64((volatile LONG64 *)&d->Adapter->ScanoutAddress, (LONG64)d->TxFlip.WddmAddress);
    InterlockedExchange64((volatile LONG64 *)&d->Adapter->PresentedAddress, (LONG64)d->TxFlip.WddmAddress);
    InterlockedExchange64(&d->Applied, d->TxSequence);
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
        KeMemoryBarrier();
        for (ULONG i = 0; i < d->CtlCount; i++) {
            DpuWrite(d, d->Ctls[i].Base + 0x18u, d->Ctls[i].Mask);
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
    QCDX_ADAPTER *a = d->Adapter;
    DXGKARGCB_NOTIFY_INTERRUPT_DATA n;
    RtlZeroMemory(&n, sizeof(n));
    n.InterruptType = DXGK_INTERRUPT_CRTC_VSYNC;
    n.Flags.ValidPhysicalAdapterMask = 1;
    n.CrtcVsync.PhysicalAdapterMask = 1;
    n.CrtcVsync.PhysicalAddress.QuadPart = (LONGLONG)a->ScanoutAddress;
    a->Dxgk.DxgkCbNotifyInterrupt(a->Dxgk.DeviceHandle, &n);
    InterlockedExchange(&a->SchedulerDpcPending, 1);
    return a->Dxgk.DxgkCbQueueDpc(a->Dxgk.DeviceHandle);
}

static VOID DpuTimerPoll(PEX_TIMER timer, PVOID context) {
    UNREFERENCED_PARAMETER(timer);
    QCDX_DPU *d = context;
    if (d->Stopping || !d->Enabled) return;

    BOOLEAN advanced = FALSE;
    (VOID)d->Adapter->Dxgk.DxgkCbSynchronizeExecution(
        d->Adapter->Dxgk.DeviceHandle, AdvanceTransaction, d, 0, &advanced);
    if (!d->Enabled || d->Stopping) return;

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
        if (d->Vsync && edgeDelta && d->Adapter->ScanoutPitch) {
            BOOLEAN result = FALSE;
            (VOID)d->Adapter->Dxgk.DxgkCbSynchronizeExecution(
                d->Adapter->Dxgk.DeviceHandle, NotifyVsyncAtIrql, d, 0, &result);
        }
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
    p.QuadPart = 0x15000000;
    d->Smmu = MmMapIoSpaceEx(p, 0x1000, PAGE_READONLY | PAGE_NOCACHE);
    if (!d->Mdss || !d->Registers || !d->Smmu) {
        status = STATUS_INSUFFICIENT_RESOURCES;
        goto failed;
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
        mixers |= DpuRead(d, d->Ctls[i].Base + 0x130u);
    }
    if (!(mixers & 1u) || (mixers & ~3u)) {
        status = STATUS_NOT_SUPPORTED;
        goto failed;
    }
    d->PpMask = 1u << 8;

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

VOID QcdxDpuFillInfo(QCDX_ADAPTER *a, qct_escape_dada_dpu_info_t *out) {
    if (!a || !out) return;
    out->segmentPhys = a->Memory.Segment.Physical;
    out->segmentSize = a->Memory.Segment.Size;
    out->dpuInitStatus = (int32_t)a->DpuInitStatus;
    out->gopFallbacks = (uint64_t)ReadAcquire64(&a->GopFallbackCount);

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

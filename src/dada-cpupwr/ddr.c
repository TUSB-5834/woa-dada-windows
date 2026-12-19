/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Dynamic LPDDR5X (MC0) + LLCC/System-Hub (SH0) RPMh BCM bandwidth scaling
 * for Xiaomi 15 (SM8750 / dada).
 *
 * Uses Cmd-DB (0x81C60000) aux metadata (unit/width) and APPS RSC (0x16520000)
 * serialized under the shared Xiaomi 15 lock hierarchy:
 *   outer: \Device\DadaWoa.GpuMpssBoot.Serialization.v1 (non-blocking try-lock)
 *   inner: \Device\AnyLaySys.AppsRsc.Drv2.Serialization.v1 (10 ms bounded wait)
 *
 * Because both locks are non-blocking / bounded, DDR scaling can never stall
 * the 20 ms CPU frequency/thermal control loop or collide with MPSS/GPU boot.
 */
#include "cpupower.h"

#define DDR_CMD_DB_PHYS         0x81C60000ULL
#define DDR_CMD_DB_SIZE         0x00020000u
#define DDR_CMD_DB_MAGIC        0x0C0330DBu

#define DDR_RSC_PHYS            0x16520000ULL
#define DDR_RSC_SIZE            0x00003000u
#define DDR_RSC_TCS_OFF         0x0D00u
#define DDR_RSC_TCS_STRIDE      0x02A0u
#define DDR_RSC_ACTIVE_TCS      3u
#define DDR_RSC_IRQ_ENABLE      0x00u
#define DDR_RSC_IRQ_STATUS      0x04u
#define DDR_RSC_IRQ_CLEAR       0x08u
#define DDR_RSC_AMC_ENABLE      (1u << 16)
#define DDR_RSC_AMC_TRIGGER     (1u << 24)
#define DDR_RSC_MSGID_WRITE_ACK (8u | (1u << 8) | (1u << 16))
#define DDR_RSC_MSGID_WRITE_NOACK (8u | (1u << 16))
#define DDR_RSC_MSGID_READ_ACK  (8u | (1u << 8))
#define DDR_RSC_CMD_DONE        ((1u << 8) | (1u << 16))
#define DDR_BCM_TCS_UNVOTE      (1u << 30) /* commit=1, valid=0 */
#define DDR_SLEEP_TCS0          3u
#define DDR_SLEEP_TCS1          4u
#define DDR_WAKE_TCS0           5u
#define DDR_WAKE_TCS1           6u

#define DDR_BCM_TCS_CMD(x, y)   ((1u << 30) | (1u << 29) | (((x) & 0x3FFFu) << 14) | ((y) & 0x3FFFu))
#define DDR_FLOOR_VOTE          0x80u
#define DDR_BOOT_SETTLE_100NS   150000000ULL  /* 15 s after boot */
#define DDR_DOWN_HOLD_100NS     3000000ULL    /* 300 ms hysteresis before stepping down */
#define DDR_ACV_HOLD_100NS      20000000ULL   /* 2 s at Tier 0 before releasing idle ACV */
#define DDR_REFRESH_100NS       30000000ULL   /* 3 s periodic refresh while boosted */

typedef struct {
    ULONG Wait, Control, Status, Enable, MsgId, CmdStride;
} DDR_RSC_LAYOUT;

static const DDR_RSC_LAYOUT kDdrRscV2 = { 0x10u, 0x14u, 0x18u, 0x1Cu, 0x30u, 20u };
static const DDR_RSC_LAYOUT kDdrRscV3 = { 0x20u, 0x24u, 0x28u, 0x2Cu, 0x34u, 24u };

/* Peak bandwidth per DDR tier (kB/s), matching sm8750.dtsi cpu_bwmon_opp_table:
 *  Tier 0: floor 0x80 (idle / screen-off / emergency thermal)
 *  Tier 1: opp-5  8,371,200 kB/s -> 2092.8 MHz (4185 MT/s) / LLCC 533 MHz
 *  Tier 2: opp-7 12,748,800 kB/s -> 3187.2 MHz (6374 MT/s) / LLCC 806 MHz
 *  Tier 3: opp-9 16,896,000 kB/s -> 4224.0 MHz (8533 MT/s) / LLCC 1066 MHz
 *  Tier 4: opp-10 19,046,400 kB/s -> max enabled DDR OPP (8533 MT/s on dada) / LLCC 1211 MHz
 */
static const ULONG kDdrTierPeakKbps[5] = {
    0u,
    8371200u,
    12748800u,
    16896000u,
    19046400u
};

typedef struct {
    HANDLE Handle;
    PKEVENT Event;
    BOOLEAN Owned;
} DDR_LOCK_GUARD;

static __inline ULONG DdrRd32(PUCHAR base, ULONG off) {
    return READ_REGISTER_ULONG((PULONG)(base + off));
}

static __inline USHORT DdrRd16(PUCHAR base, ULONG off) {
    ULONG v = READ_REGISTER_ULONG((PULONG)(base + (off & ~3u)));
    return (USHORT)(v >> (8u * (off & 3u)));
}

static __inline VOID DdrWr32(PUCHAR base, ULONG off, ULONG val) {
    WRITE_REGISTER_ULONG((PULONG)(base + off), val);
}

static BOOLEAN DdrLockTryAcquire(DDR_LOCK_GUARD *g, PCWSTR event_name, LONGLONG timeout_100ns) {
    if (!g || KeGetCurrentIrql() != PASSIVE_LEVEL)
        return FALSE;
    g->Handle = NULL;
    g->Event = NULL;
    g->Owned = FALSE;

    UNICODE_STRING name;
    RtlInitUnicodeString(&name, event_name);
    KeEnterCriticalRegion();
    g->Event = IoCreateSynchronizationEvent(&name, &g->Handle);
    if (!g->Event) {
        g->Handle = NULL;
        KeLeaveCriticalRegion();
        return FALSE;
    }
    LARGE_INTEGER timeout;
    timeout.QuadPart = timeout_100ns;
    NTSTATUS st = KeWaitForSingleObject(g->Event, Executive, KernelMode, FALSE, &timeout);
    if (st != STATUS_SUCCESS) {
        ZwClose(g->Handle);
        g->Handle = NULL;
        g->Event = NULL;
        KeLeaveCriticalRegion();
        return FALSE;
    }
    g->Owned = TRUE;
    return TRUE;
}

static VOID DdrLockRelease(DDR_LOCK_GUARD *g) {
    if (!g || !g->Owned)
        return;
    KeSetEvent(g->Event, IO_NO_INCREMENT, FALSE);
    ZwClose(g->Handle);
    g->Handle = NULL;
    g->Event = NULL;
    g->Owned = FALSE;
    KeLeaveCriticalRegion();
}

static BOOLEAN DdrCmdDbFindBcm(PUCHAR db, const CHAR *name, ULONG *addr_out, ULONG *unit_out, ULONG *width_out) {
    if (DdrRd32(db, 4u) != DDR_CMD_DB_MAGIC)
        return FALSE;
    ULONG id[2] = { 0u, 0u };
    for (ULONG i = 0; i < 8u && name[i]; i++)
        id[i / 4u] |= (ULONG)(UCHAR)name[i] << (8u * (i % 4u));
    for (ULONG s = 0; s < 8u; s++) {
        ULONG sh = 8u + s * 16u;
        ULONG slv = DdrRd16(db, sh);
        if (!slv)
            break;
        ULONG entry = 144u + DdrRd16(db, sh + 2u);
        ULONG data = 144u + DdrRd16(db, sh + 4u);
        ULONG count = DdrRd16(db, sh + 6u);
        if (count > 2048u || entry + count * 24u > DDR_CMD_DB_SIZE)
            continue;
        for (ULONG i = 0; i < count; i++) {
            ULONG e = entry + i * 24u;
            if (DdrRd32(db, e) != id[0] || DdrRd32(db, e + 4u) != id[1])
                continue;
            ULONG addr = DdrRd32(db, e + 16u);
            ULONG len = DdrRd16(db, e + 20u);
            ULONG aux = data + DdrRd16(db, e + 22u);
            if (!addr || len < 8u || (aux & 3u) || aux + len > DDR_CMD_DB_SIZE)
                return FALSE;
            *addr_out = addr;
            if (unit_out)
                *unit_out = DdrRd32(db, aux);
            if (width_out)
                *width_out = DdrRd16(db, aux + 4u);
            return TRUE;
        }
    }
    return FALSE;
}

static BOOLEAN DdrCmdDbFindArc(PUCHAR db, const CHAR *name, ULONG *addr_out) {
    if (!db || DdrRd32(db, 4u) != DDR_CMD_DB_MAGIC)
        return FALSE;
    ULONG id[2] = {0, 0};
    for (ULONG i = 0; i < 8u && name[i]; i++)
        id[i / 4u] |= (ULONG)(UCHAR)name[i] << (8u * (i % 4u));
    for (ULONG s = 0; s < 8u; s++) {
        ULONG hdr = 8u + s * 16u;
        ULONG slv = DdrRd16(db, hdr);
        if (slv == 0u)
            break;
        if (slv != 3u)
            continue; /* 3 = ARC */
        ULONG base = 144u + DdrRd16(db, hdr + 2u);
        ULONG count = DdrRd16(db, hdr + 6u);
        for (ULONG i = 0; i < count; i++) {
            ULONG e = base + i * 24u;
            if (e + 24u > DDR_CMD_DB_SIZE)
                return FALSE;
            if (DdrRd32(db, e) != id[0] || DdrRd32(db, e + 4u) != id[1])
                continue;
            ULONG addr = DdrRd32(db, e + 16u);
            if (!addr)
                return FALSE;
            *addr_out = addr;
            return TRUE;
        }
    }
    return FALSE;
}

static BOOLEAN DdrRscWriteSync(PUCHAR rsc, ULONG off, ULONG val) {
    DdrWr32(rsc, off, val);
    for (ULONG i = 0; i < 1000u; i++) {
        if (DdrRd32(rsc, off) == val)
            return TRUE;
        KeStallExecutionProcessor(1);
    }
    return FALSE;
}

static NTSTATUS DdrRpmhXferSingleLocked(PUCHAR rsc, ULONG rsc_major, ULONG address, ULONG *value, BOOLEAN write) {
    const DDR_RSC_LAYOUT *layout = (rsc_major >= 3u) ? &kDdrRscV3 : &kDdrRscV2;
    ULONG commands = (DdrRd32(rsc, 0x0Cu) >> 27) & 31u;
    if (commands > 16u)
        commands = 16u;

    /* Refuse to touch a resource if another active TCS already has it in flight. */
    for (ULONG tcs = 0; tcs < DDR_RSC_ACTIVE_TCS; tcs++) {
        ULONG b = DDR_RSC_TCS_OFF + tcs * DDR_RSC_TCS_STRIDE;
        ULONG en = DdrRd32(rsc, b + layout->Enable);
        for (ULONG j = 0; j < commands; j++) {
            if (en & (1u << j)) {
                ULONG pending = DdrRd32(rsc, b + layout->MsgId + 4u + j * layout->CmdStride);
                if ((pending & ~0xFFu) == (address & ~0xFFu))
                    return STATUS_DEVICE_BUSY;
            }
        }
    }

    ULONG chosen = DDR_RSC_ACTIVE_TCS;
    ULONG base = 0u;
    for (ULONG tcs = 0; tcs < DDR_RSC_ACTIVE_TCS; tcs++) {
        ULONG b = DDR_RSC_TCS_OFF + tcs * DDR_RSC_TCS_STRIDE;
        ULONG st = DdrRd32(rsc, b + layout->Status);
        if (st != 0u && st != MAXULONG &&
            DdrRd32(rsc, b + layout->Control) == 0u &&
            DdrRd32(rsc, b + layout->Enable) == 0u &&
            DdrRd32(rsc, b + layout->Wait) == 0u &&
            (DdrRd32(rsc, DDR_RSC_TCS_OFF + DDR_RSC_IRQ_STATUS) & (1u << tcs)) == 0u) {
            chosen = tcs;
            base = b;
            break;
        }
    }
    if (chosen == DDR_RSC_ACTIVE_TCS)
        return STATUS_DEVICE_BUSY;

    ULONG irq_en = DdrRd32(rsc, DDR_RSC_TCS_OFF + DDR_RSC_IRQ_ENABLE);
    BOOLEAN ok = DdrRscWriteSync(rsc, DDR_RSC_TCS_OFF + DDR_RSC_IRQ_ENABLE, irq_en & ~(1u << chosen));
    DdrWr32(rsc, DDR_RSC_TCS_OFF + DDR_RSC_IRQ_CLEAR, 1u << chosen);
    DdrWr32(rsc, base + layout->Control, DdrRd32(rsc, base + layout->Control) & ~DDR_RSC_AMC_TRIGGER);
    ok = ok && DdrRscWriteSync(rsc, base + layout->Control, 0u);
    ok = ok && DdrRscWriteSync(rsc, base + layout->Enable, 0u);
    ok = ok && DdrRscWriteSync(rsc, base + layout->MsgId, write ? DDR_RSC_MSGID_WRITE_ACK : DDR_RSC_MSGID_READ_ACK);
    ok = ok && DdrRscWriteSync(rsc, base + layout->MsgId + 4u, address);
    ok = ok && DdrRscWriteSync(rsc, base + layout->MsgId + 8u, write ? *value : 0u);
    ok = ok && DdrRscWriteSync(rsc, base + layout->Wait, 1u);
    ok = ok && DdrRscWriteSync(rsc, base + layout->Enable, 1u);
    ok = ok && DdrRscWriteSync(rsc, base + layout->Control, DDR_RSC_AMC_ENABLE);

    BOOLEAN done = FALSE;
    if (ok) {
        DdrWr32(rsc, base + layout->Control, DDR_RSC_AMC_ENABLE | DDR_RSC_AMC_TRIGGER);
        for (ULONG retry = 0; retry < 200u && !done; retry++) {
            KeStallExecutionProcessor(100);
            done = (DdrRd32(rsc, base + layout->Status) != 0u) &&
                   ((DdrRd32(rsc, base + layout->MsgId + 12u) & DDR_RSC_CMD_DONE) == DDR_RSC_CMD_DONE);
        }
        if (done && !write && value)
            *value = DdrRd32(rsc, base + layout->MsgId + 16u);
    }

    DdrRscWriteSync(rsc, base + layout->Control, DDR_RSC_AMC_ENABLE);
    DdrRscWriteSync(rsc, base + layout->Control, 0u);
    DdrRscWriteSync(rsc, base + layout->Enable, 0u);
    DdrRscWriteSync(rsc, base + layout->Wait, 0u);
    DdrWr32(rsc, DDR_RSC_TCS_OFF + DDR_RSC_IRQ_CLEAR, 1u << chosen);
    DdrRscWriteSync(rsc, DDR_RSC_TCS_OFF + DDR_RSC_IRQ_ENABLE, irq_en);
    return (ok && done) ? STATUS_SUCCESS : STATUS_IO_TIMEOUT;
}

static NTSTATUS DdrRpmhWriteSingleLocked(PUCHAR rsc, ULONG rsc_major, ULONG address, ULONG value) {
    return DdrRpmhXferSingleLocked(rsc, rsc_major, address, &value, TRUE);
}

static NTSTATUS DdrRpmhReadSingleLocked(PUCHAR rsc, ULONG rsc_major, ULONG address, ULONG *value_out) {
    ULONG v = 0u;
    NTSTATUS st = DdrRpmhXferSingleLocked(rsc, rsc_major, address, &v, FALSE);
    if (NT_SUCCESS(st) && value_out)
        *value_out = v;
    return st;
}

static VOID DdrInitSleepBaselineLocked(VOID) {
    if (Sm.Ddr.SleepBaselineReady)
        return;
    static const CHAR *const kArcNames[5] = {"xo.lvl", "cx.lvl", "mx.lvl", "mxc.lvl", "mmcx.lvl"};
    static const CHAR *const kBcmNames[9] = {"SH1", "SN0", "SN2", "SN4", "MM0", "CN0", "CN1", "IP0", "QUP1"};
    for (ULONG i = 0; i < 5u; i++) {
        ULONG addr = 0u;
        if (DdrCmdDbFindArc(Sm.Ddr.CmdDb, kArcNames[i], &addr)) {
            ULONG v = 0u;
            if (NT_SUCCESS(DdrRpmhReadSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, addr, &v))) {
                Sm.Ddr.ArcAddr[i] = addr;
                Sm.Ddr.ArcOrig[i] = v;
            }
        }
    }
    for (ULONG i = 0; i < 9u; i++) {
        ULONG addr = 0u;
        if (DdrCmdDbFindBcm(Sm.Ddr.CmdDb, kBcmNames[i], &addr, NULL, NULL)) {
            ULONG v = 0u;
            if (NT_SUCCESS(DdrRpmhReadSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, addr, &v))) {
                Sm.Ddr.BcmAddr[i] = addr;
                Sm.Ddr.BcmOrig[i] = v;
            }
        }
    }
    if (Sm.Ddr.ArcAddr[0] && Sm.Ddr.ArcAddr[1] && Sm.Ddr.ArcAddr[2])
        Sm.Ddr.SleepBaselineReady = TRUE;
}

static VOID DdrApplyActiveCleanupLocked(BOOLEAN to_sleep) {
    /* Match Stock Xiaomi 15 Android HyperOS ftrace:
     * Android clears UEFI-stuck cx.lvl(5)->0, mx.lvl(5)->1, xo.lvl(3)->0 and unused
     * UEFI BCMs (SN2, SN4, IP0, QUP1) in Active set so BCMs drive CX/MX/XO automatically.
     * Keeps mmcx.lvl(1), mxc.lvl(2), MM0, CN1, and the 5 core BCMs intact. */
    static const ULONG kUnusedBcms[4] = {2u, 3u, 7u, 8u}; /* SN2, SN4, IP0, QUP1 */
    if (to_sleep) {
        for (ULONG i = 0; i < 4u; i++) {
            ULONG idx = kUnusedBcms[i];
            if (Sm.Ddr.BcmAddr[idx] && (Sm.Ddr.BcmOrig[idx] & (1u << 29)))
                (VOID)DdrRpmhWriteSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, Sm.Ddr.BcmAddr[idx], DDR_BCM_TCS_UNVOTE);
        }
        if (Sm.Ddr.ArcAddr[1] && Sm.Ddr.ArcOrig[1] > 0u)
            (VOID)DdrRpmhWriteSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, Sm.Ddr.ArcAddr[1], 0u); /* cx.lvl -> 0 */
        if (Sm.Ddr.ArcAddr[2] && Sm.Ddr.ArcOrig[2] > 1u)
            (VOID)DdrRpmhWriteSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, Sm.Ddr.ArcAddr[2], 1u); /* mx.lvl -> 1 */
        if (Sm.Ddr.ArcAddr[0] && Sm.Ddr.ArcOrig[0] > 0u)
            (VOID)DdrRpmhWriteSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, Sm.Ddr.ArcAddr[0], 0u); /* xo.lvl -> 0 */
    } else {
        if (Sm.Ddr.ArcAddr[0] && Sm.Ddr.ArcOrig[0] > 0u)
            (VOID)DdrRpmhWriteSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, Sm.Ddr.ArcAddr[0], Sm.Ddr.ArcOrig[0]);
        if (Sm.Ddr.ArcAddr[2] && Sm.Ddr.ArcOrig[2] > 1u)
            (VOID)DdrRpmhWriteSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, Sm.Ddr.ArcAddr[2], Sm.Ddr.ArcOrig[2]);
        if (Sm.Ddr.ArcAddr[1] && Sm.Ddr.ArcOrig[1] > 0u)
            (VOID)DdrRpmhWriteSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, Sm.Ddr.ArcAddr[1], Sm.Ddr.ArcOrig[1]);
        for (ULONG i = 0; i < 4u; i++) {
            ULONG idx = kUnusedBcms[i];
            if (Sm.Ddr.BcmAddr[idx] && (Sm.Ddr.BcmOrig[idx] & (1u << 29)))
                (VOID)DdrRpmhWriteSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, Sm.Ddr.BcmAddr[idx],
                                               Sm.Ddr.BcmOrig[idx] | DDR_BCM_TCS_UNVOTE);
        }
    }
}

static VOID DdrBuildSleepPlanLocked(ULONG target_level) {
    if (target_level == Sm.Ddr.SleepPlanMode)
        return;
    if (target_level > 0u) {
        DdrInitSleepBaselineLocked();
        if (!Sm.Ddr.SleepBaselineReady)
            return;
    }

    /* Apply/restore Android-style Active cleanup on transitions between 0 and >=1. */
    if (target_level > 0u && Sm.Ddr.SleepPlanMode == 0u) {
        DdrApplyActiveCleanupLocked(TRUE);
    } else if (target_level == 0u && Sm.Ddr.SleepPlanMode > 0u) {
        DdrApplyActiveCleanupLocked(FALSE);
    }

    /* Build TCS 3..6 plan strictly in RAM using odd/even seqlock.
     * NEVER write TCS 3..6 MMIO from PASSIVE_LEVEL Worker(); hardware TCS 3..6
     * invalidation and programming happen atomically in SmDdrPrepareAppsPcAtomic()
     * on the last CPU entering apps-pc (matching upstream Linux rpmh-rsc.c). */
    InterlockedIncrement(&Sm.Ddr.SleepPlanGen); /* odd = updating */
    __dmb(_ARM64_BARRIER_ISH);

    RtlZeroMemory(Sm.Ddr.Plan, sizeof(Sm.Ddr.Plan));

    if (target_level >= 2u) {
        /* Exact Stock Xiaomi 15 Android HyperOS ftrace TCS 3 (SLEEP0) + TCS 5 (WAKE0):
         *   cmd 0: MC0 (0x50000) sleep=0x40000000 (commit=1) | wake=FLOOR (commit=1, ACK)
         *   cmd 1: SH0 (0x50004) sleep=0x00000000 (commit=0) | wake=FLOOR (commit=0, NOACK!)
         *   cmd 2: SH1 (0x50008) sleep=0x40000000            | wake=0x60000001 (ACK)
         *   cmd 3: SN0 (0x50010) sleep=0x40000000            | wake=0x60004001 (ACK)
         *   cmd 4: CN0 (0x50030) sleep=0x40000000            | wake=0x60000001 (ACK)
         * Mode 3 additionally unvotes/restores MM0 (0x50028) as cmd 5. */
        ULONG n = 0u;
        ULONG wresp = 0u;
        if (Sm.Ddr.Mc0Addr) {
            Sm.Ddr.Plan[0].Addr[n] = Sm.Ddr.Mc0Addr;
            Sm.Ddr.Plan[0].Data[n] = DDR_BCM_TCS_UNVOTE;
            Sm.Ddr.Plan[2].Addr[n] = Sm.Ddr.Mc0Addr;
            Sm.Ddr.Plan[2].Data[n] = DDR_BCM_TCS_CMD(DDR_FLOOR_VOTE, DDR_FLOOR_VOTE);
            wresp |= (1u << n);
            n++;
        }
        if (Sm.Ddr.Sh0Addr) {
            Sm.Ddr.Plan[0].Addr[n] = Sm.Ddr.Sh0Addr;
            Sm.Ddr.Plan[0].Data[n] = 0u; /* commit=0, valid=0 (exact Android SH0!) */
            Sm.Ddr.Plan[2].Addr[n] = Sm.Ddr.Sh0Addr;
            Sm.Ddr.Plan[2].Data[n] = DDR_BCM_TCS_CMD(DDR_FLOOR_VOTE, DDR_FLOOR_VOTE) & ~DDR_BCM_TCS_UNVOTE; /* commit=0, NOACK! */
            n++;
        }
        /* SH1(0), SN0(1), CN0(5) in Sm.Ddr.BcmAddr[] */
        static const ULONG kCoreIdx[3] = {0u, 1u, 5u};
        static const ULONG kCoreWake[3] = {0x60000001u, 0x60004001u, 0x60000001u};
        for (ULONG i = 0; i < 3u; i++) {
            ULONG idx = kCoreIdx[i];
            if (Sm.Ddr.BcmAddr[idx]) {
                Sm.Ddr.Plan[0].Addr[n] = Sm.Ddr.BcmAddr[idx];
                Sm.Ddr.Plan[0].Data[n] = DDR_BCM_TCS_UNVOTE;
                Sm.Ddr.Plan[2].Addr[n] = Sm.Ddr.BcmAddr[idx];
                Sm.Ddr.Plan[2].Data[n] = kCoreWake[i];
                wresp |= (1u << n);
                n++;
            }
        }
        if (target_level >= 3u && Sm.Ddr.BcmAddr[4] && (Sm.Ddr.BcmOrig[4] & (1u << 29))) {
            Sm.Ddr.Plan[0].Addr[n] = Sm.Ddr.BcmAddr[4];
            Sm.Ddr.Plan[0].Data[n] = DDR_BCM_TCS_UNVOTE;
            Sm.Ddr.Plan[2].Addr[n] = Sm.Ddr.BcmAddr[4];
            Sm.Ddr.Plan[2].Data[n] = Sm.Ddr.BcmOrig[4] | DDR_BCM_TCS_UNVOTE;
            wresp |= (1u << n);
            n++;
        }
        Sm.Ddr.Plan[0].Count = n;
        Sm.Ddr.Plan[0].RespMask = 0u;
        Sm.Ddr.Plan[2].Count = n;
        Sm.Ddr.Plan[2].RespMask = wresp;
    }

    Sm.Ddr.SleepPlanMode = target_level;
    __dmb(_ARM64_BARRIER_ISH);
    InterlockedIncrement(&Sm.Ddr.SleepPlanGen); /* even = published */
}

BOOLEAN SmDdrPrepareAppsPcAtomic(VOID) {
    PUCHAR rsc = Sm.Ddr.Rsc;
    if (!Sm.Ddr.Available || !rsc)
        return TRUE;

    /* Trylock RscBusy: never overlap with Worker() AMC transfers (matches spin_trylock in rpmh-rsc.c). */
    if (InterlockedCompareExchange(&Sm.Ddr.RscBusy, 1, 0) != 0)
        return FALSE;

    BOOLEAN allow = FALSE;
    const DDR_RSC_LAYOUT *layout = (Sm.Ddr.RscMajor >= 3u) ? &kDdrRscV3 : &kDdrRscV2;

    /* Match upstream rpmh_rsc_ctrlr_is_busy(): all ACTIVE_TCS (0..2) must be idle. */
    for (ULONG tcs = 0; tcs < DDR_RSC_ACTIVE_TCS; tcs++) {
        ULONG b = DDR_RSC_TCS_OFF + tcs * DDR_RSC_TCS_STRIDE;
        ULONG st = DdrRd32(rsc, b + layout->Status);
        if (st == 0u || st == MAXULONG ||
            DdrRd32(rsc, b + layout->Enable) != 0u ||
            DdrRd32(rsc, b + layout->Control) != 0u)
            goto done;
    }

    LONG gen = InterlockedCompareExchange(&Sm.Ddr.SleepPlanGen, 0, 0);
    if ((gen & 1L) != 0)
        goto done; /* Worker() is updating Plan[] right now */
    __dmb(_ARM64_BARRIER_ISH);

    if ((ULONG)gen == Sm.Ddr.SleepFlushedGen) {
        allow = TRUE; /* Fast path: hardware TCS 3..6 already matches current plan */
        goto done;
    }

    /* Verify SLEEP/WAKE TCS 3..6 are idle before invalidating/reprogramming. */
    for (ULONG k = 0; k < 4u; k++) {
        ULONG b = DDR_RSC_TCS_OFF + (DDR_SLEEP_TCS0 + k) * DDR_RSC_TCS_STRIDE;
        ULONG st = DdrRd32(rsc, b + layout->Status);
        if (st == 0u || st == MAXULONG)
            goto done;
    }

    /* Upstream rpmh-rsc.c tcs_invalidate(): ONLY write CMD_ENABLE = 0 (never Control/Wait). */
    for (ULONG k = 0; k < 4u; k++) {
        ULONG b = DDR_RSC_TCS_OFF + (DDR_SLEEP_TCS0 + k) * DDR_RSC_TCS_STRIDE;
        if (!DdrRscWriteSync(rsc, b + layout->Enable, 0u)) {
            Sm.Ddr.SleepFails++;
            goto done;
        }
    }

    ULONG mode = Sm.Ddr.SleepPlanMode;
    if (mode == 0u) {
        __dmb(_ARM64_BARRIER_ISH);
        if (InterlockedCompareExchange(&Sm.Ddr.SleepPlanGen, 0, 0) != gen)
            goto done;
        Sm.Ddr.SleepTcsMask = 0u;
        Sm.Ddr.SleepApplied = 0u;
        Sm.Ddr.SleepFlushedGen = (ULONG)gen;
        Sm.Ddr.SleepExits++;
        allow = TRUE;
        goto done;
    }

    /* Upstream rpmh-rsc.c __tcs_buffer_write(): ONLY MsgId, Addr, Data, Enable (never Control/Wait). */
    BOOLEAN ok = TRUE;
    ULONG mask_armed = 0u;
    for (ULONG k = 0; k < 4u && ok; k++) {
        const SM_TCS_PLAN *p = &Sm.Ddr.Plan[k];
        ULONG cnt = p->Count;
        if (cnt == 0u)
            continue;
        if (cnt > 16u) {
            ok = FALSE;
            break;
        }
        ULONG b = DDR_RSC_TCS_OFF + (DDR_SLEEP_TCS0 + k) * DDR_RSC_TCS_STRIDE;
        ULONG mask = 0u;
        for (ULONG i = 0; i < cnt; i++) {
            ULONG c = b + layout->MsgId + i * layout->CmdStride;
            ULONG msgid = (p->RespMask & (1u << i)) ? DDR_RSC_MSGID_WRITE_ACK : DDR_RSC_MSGID_WRITE_NOACK;
            DdrWr32(rsc, c, msgid);
            DdrWr32(rsc, c + 4u, p->Addr[i]);
            DdrWr32(rsc, c + 8u, p->Data[i]);
            mask |= (1u << i);
        }
        __dsb(_ARM64_BARRIER_SY);
        ok = DdrRscWriteSync(rsc, b + layout->Enable, mask);
        if (ok)
            mask_armed |= (1u << k);
    }

    __dmb(_ARM64_BARRIER_ISH);
    if (!ok || InterlockedCompareExchange(&Sm.Ddr.SleepPlanGen, 0, 0) != gen) {
        for (ULONG k = 0; k < 4u; k++) {
            ULONG b = DDR_RSC_TCS_OFF + (DDR_SLEEP_TCS0 + k) * DDR_RSC_TCS_STRIDE;
            (VOID)DdrRscWriteSync(rsc, b + layout->Enable, 0u);
        }
        Sm.Ddr.SleepTcsMask = 0u;
        Sm.Ddr.SleepApplied = 0u;
        Sm.Ddr.SleepFails++;
        goto done;
    }

    Sm.Ddr.SleepTcsMask = mask_armed;
    Sm.Ddr.SleepApplied = mode;
    Sm.Ddr.SleepFlushedGen = (ULONG)gen;
    Sm.Ddr.SleepEnters++;
    allow = TRUE;

done:
    InterlockedExchange(&Sm.Ddr.RscBusy, 0);
    return allow;
}

static ULONG DdrComputeVote(ULONG peak_kbps, ULONG buswidth, ULONG width, ULONG unit) {
    if (!peak_kbps || !unit || !width || !buswidth)
        return DDR_FLOOR_VOTE;
    ULONGLONG num = (ULONGLONG)peak_kbps * (ULONGLONG)width * 1000ULL;
    ULONGLONG den = (ULONGLONG)buswidth * (ULONGLONG)unit;
    ULONGLONG v = (num + den - 1ULL) / den;
    if (v < DDR_FLOOR_VOTE)
        v = DDR_FLOOR_VOTE;
    if (v > 0x3FFFu)
        v = 0x3FFFu;
    return (ULONG)v;
}

static VOID DdrEnsureMapped(VOID) {
    if (Sm.Ddr.InitTried)
        return;
    if (KeQueryInterruptTime() < DDR_BOOT_SETTLE_100NS)
        return;
    Sm.Ddr.InitTried = 1u;

    PHYSICAL_ADDRESS pa;
    pa.QuadPart = DDR_CMD_DB_PHYS;
    Sm.Ddr.CmdDb = (PUCHAR)MmMapIoSpaceEx(pa, DDR_CMD_DB_SIZE, PAGE_READONLY | PAGE_NOCACHE);
    pa.QuadPart = DDR_RSC_PHYS;
    Sm.Ddr.Rsc = (PUCHAR)MmMapIoSpaceEx(pa, DDR_RSC_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    if (!Sm.Ddr.CmdDb || !Sm.Ddr.Rsc) {
        Sm.Ddr.LastStatus = STATUS_INSUFFICIENT_RESOURCES;
        return;
    }

    ULONG major = (DdrRd32(Sm.Ddr.Rsc, 0u) >> 16) & 0xFFu;
    Sm.Ddr.RscMajor = major;
    if (major != 2u && major != 3u) {
        Sm.Ddr.LastStatus = STATUS_REVISION_MISMATCH;
        return;
    }

    BOOLEAN ok_sh0 = DdrCmdDbFindBcm(Sm.Ddr.CmdDb, "SH0", &Sm.Ddr.Sh0Addr, &Sm.Ddr.Sh0Unit, &Sm.Ddr.Sh0Width);
    BOOLEAN ok_mc0 = DdrCmdDbFindBcm(Sm.Ddr.CmdDb, "MC0", &Sm.Ddr.Mc0Addr, &Sm.Ddr.Mc0Unit, &Sm.Ddr.Mc0Width);
    (VOID)DdrCmdDbFindBcm(Sm.Ddr.CmdDb, "ACV", &Sm.Ddr.AcvAddr, NULL, NULL);

    if (!ok_sh0 || !ok_mc0 || !Sm.Ddr.Sh0Unit || !Sm.Ddr.Sh0Width || !Sm.Ddr.Mc0Unit || !Sm.Ddr.Mc0Width) {
        Sm.Ddr.LastStatus = STATUS_NOT_FOUND;
        return;
    }

    Sm.Ddr.Available = 1u;
    if (Sm.Ddr.AcvAddr)
        Sm.Ddr.AcvVote = 1u; /* Boot-time MPSS/UEFI leaves APPS DRV2 ACV asserted */
    Sm.Ddr.LastStatus = STATUS_SUCCESS;
    InterlockedExchange(&Sm.Ddr.ForceRefresh, 1);
}

static ULONG DdrSelectTargetTier(VOID) {
    LONG mode = InterlockedCompareExchange(&Sm.Ddr.Mode, 0, 0);
    if (mode <= 0)
        return 0u;
    if (Sm.Fault ||
        (ULONG)Sm.CoolingBand[0] >= SM_COOLING_BAND_EMERGENCY ||
        (ULONG)Sm.CoolingBand[1] >= SM_COOLING_BAND_EMERGENCY)
        return 0u;
    if (InterlockedCompareExchange(&Sm.DisplayOn, 0, 0) == 0)
        return 0u;
    if (mode >= 2)
        return 4u;

    ULONG b0 = Sm.Busy[0], b1 = Sm.Busy[1];
    ULONG a0 = Sm.Applied[0] > 0 ? (ULONG)Sm.Applied[0] : 0u;
    ULONG a1 = Sm.Applied[1] > 0 ? (ULONG)Sm.Applied[1] : 0u;

    return SmDdrSelectTargetTier(a0, a1, b0, b1);
}

VOID SmDdrInitialize(VOID) {
    ULONG mode = SmReadUlongParam(L"EnableDdrScaling", 1u);
    if (mode > 2u)
        mode = 1u;
    InterlockedExchange(&Sm.Ddr.Mode, (LONG)mode);
    Sm.Ddr.AcvRelease = SmReadUlongParam(L"EnableIdleAcvRelease", 1u) ? 1u : 0u;
    ULONG smode = SmReadUlongParam(L"EnableRpmhSleep", 0u);
    if (smode > 4u)
        smode = 0u;
    InterlockedExchange(&Sm.Ddr.SleepMode, (LONG)smode);
    Sm.Ddr.CurrentTier = 0u;
    Sm.Ddr.TargetTier = 0u;
    Sm.Ddr.UpStreak = 0u;
    Sm.Ddr.ZeroSince = 0ULL;
    Sm.Ddr.Sh0Vote = DDR_FLOOR_VOTE;
    Sm.Ddr.Mc0Vote = DDR_FLOOR_VOTE;
}

VOID SmDdrSetMode(ULONG mode) {
    if (mode > 2u)
        mode = 1u;
    InterlockedExchange(&Sm.Ddr.Mode, (LONG)mode);
    InterlockedExchange(&Sm.Ddr.ForceRefresh, 1);
    SmWake();
}

VOID SmDdrSetSleepMode(ULONG mode) {
    if (mode > 4u)
        mode = 0u;
    InterlockedExchange(&Sm.Ddr.SleepMode, (LONG)mode);
    InterlockedExchange(&Sm.Ddr.ForceRefresh, 1);
    SmWake();
}

VOID SmDdrUpdate(VOID) {
    DdrEnsureMapped();
    if (!Sm.Ddr.Available)
        return;

    ULONGLONG now = KeQueryInterruptTime();
    ULONG raw_target = DdrSelectTargetTier();
    Sm.Ddr.TargetTier = raw_target;

    ULONG desired_tier = Sm.Ddr.CurrentTier;
    BOOLEAN force = (InterlockedExchange(&Sm.Ddr.ForceRefresh, 0) != 0);
    BOOLEAN display_on = (InterlockedCompareExchange(&Sm.DisplayOn, 0, 0) != 0);
    ULONG a0 = Sm.Applied[0] > 0 ? (ULONG)Sm.Applied[0] : 0u;
    ULONG a1 = Sm.Applied[1] > 0 ? (ULONG)Sm.Applied[1] : 0u;

    if (raw_target > Sm.Ddr.CurrentTier) {
        /* Ramp up immediately whenever CPU OPP is boosted or explicit mode>=2;
         * if CPU is still at floor (a0<5 && a1<2), require 2 consecutive ticks
         * so a single noisy 20 ms desktop spike cannot pull DDR off idle floor. */
        Sm.Ddr.DownSince = 0ULL;
        if (force || a0 >= 5u || a1 >= 2u || raw_target >= 2u || ++Sm.Ddr.UpStreak >= 2u) {
            desired_tier = raw_target;
            Sm.Ddr.UpStreak = 0u;
        }
    } else if (raw_target < Sm.Ddr.CurrentTier) {
        Sm.Ddr.UpStreak = 0u;
        if (force || !display_on || InterlockedCompareExchange(&Sm.Ddr.Mode, 0, 0) == 0) {
            desired_tier = raw_target;
            Sm.Ddr.DownSince = 0ULL;
        } else {
            if (!Sm.Ddr.DownSince)
                Sm.Ddr.DownSince = now;
            if (now - Sm.Ddr.DownSince >= DDR_DOWN_HOLD_100NS) {
                desired_tier = raw_target;
                Sm.Ddr.DownSince = 0ULL;
            }
        }
    } else {
        Sm.Ddr.UpStreak = 0u;
        Sm.Ddr.DownSince = 0ULL;
    }

    if (desired_tier > 0u) {
        Sm.Ddr.ZeroSince = 0ULL;
    } else if (!Sm.Ddr.ZeroSince) {
        Sm.Ddr.ZeroSince = now;
    }

    BOOLEAN want_acv_release = (desired_tier == 0u) &&
                               (Sm.Ddr.AcvRelease != 0u) &&
                               (Sm.Ddr.AcvAddr != 0u) &&
                               (Sm.Ddr.AcvVote != 0u) &&
                               (!display_on || (now - Sm.Ddr.ZeroSince) >= DDR_ACV_HOLD_100NS);

    ULONG desired_sleep = (!display_on) ? (ULONG)InterlockedCompareExchange(&Sm.Ddr.SleepMode, 0, 0) : 0u;
    BOOLEAN want_sleep_change = (desired_sleep != Sm.Ddr.SleepPlanMode);

    BOOLEAN periodic_refresh = (desired_tier > 0u) &&
                               (Sm.Ddr.LastVoteTime == 0ULL || (now - Sm.Ddr.LastVoteTime) >= DDR_REFRESH_100NS);
    if (!force && desired_tier == Sm.Ddr.CurrentTier && !periodic_refresh && !want_acv_release && !want_sleep_change)
        return;

    ULONG peak_kbps = kDdrTierPeakKbps[desired_tier < 5u ? desired_tier : 4u];
    ULONG sh0_vote = DdrComputeVote(peak_kbps, 16u, Sm.Ddr.Sh0Width, Sm.Ddr.Sh0Unit);
    ULONG mc0_vote = DdrComputeVote(peak_kbps, 4u, Sm.Ddr.Mc0Width, Sm.Ddr.Mc0Unit);

    /* Outer lock: non-blocking check so we never interfere with MPSS/GPU cold boot. */
    DDR_LOCK_GUARD boot_guard;
    if (!DdrLockTryAcquire(&boot_guard, L"\\Device\\DadaWoa.GpuMpssBoot.Serialization.v1", 0LL)) {
        Sm.Ddr.SkipsBusy++;
        if (force)
            InterlockedExchange(&Sm.Ddr.ForceRefresh, 1);
        return;
    }

    /* Inner lock: bounded 10 ms wait on APPS RSC serialization event. */
    DDR_LOCK_GUARD rsc_guard;
    if (!DdrLockTryAcquire(&rsc_guard, L"\\Device\\AnyLaySys.AppsRsc.Drv2.Serialization.v1", -100000LL)) {
        DdrLockRelease(&boot_guard);
        Sm.Ddr.SkipsBusy++;
        if (force)
            InterlockedExchange(&Sm.Ddr.ForceRefresh, 1);
        return;
    }

    if (InterlockedCompareExchange(&Sm.Ddr.RscBusy, 1, 0) != 0) {
        DdrLockRelease(&rsc_guard);
        DdrLockRelease(&boot_guard);
        Sm.Ddr.SkipsBusy++;
        if (force)
            InterlockedExchange(&Sm.Ddr.ForceRefresh, 1);
        return;
    }

    /* If waking up (desired_sleep == 0), clear RAM plan before DDR votes. */
    if (want_sleep_change && desired_sleep == 0u) {
        DdrBuildSleepPlanLocked(0u);
    }

    NTSTATUS st = STATUS_SUCCESS;
    if (force || desired_tier != Sm.Ddr.CurrentTier || periodic_refresh) {
        st = DdrRpmhWriteSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, Sm.Ddr.Sh0Addr,
                                      DDR_BCM_TCS_CMD(sh0_vote, sh0_vote));
        if (NT_SUCCESS(st)) {
            st = DdrRpmhWriteSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, Sm.Ddr.Mc0Addr,
                                          DDR_BCM_TCS_CMD(mc0_vote, mc0_vote));
        }
    }
    if (NT_SUCCESS(st) && desired_tier >= 2u && Sm.Ddr.AcvAddr && !Sm.Ddr.AcvVote) {
        if (NT_SUCCESS(DdrRpmhWriteSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, Sm.Ddr.AcvAddr,
                                                DDR_BCM_TCS_CMD(0u, 1u)))) {
            Sm.Ddr.AcvVote = 1u;
        }
    } else if (NT_SUCCESS(st) && want_acv_release) {
        if (NT_SUCCESS(DdrRpmhWriteSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, Sm.Ddr.AcvAddr,
                                                DDR_BCM_TCS_CMD(0u, 0u)))) {
            Sm.Ddr.AcvVote = 0u;
        }
    }

    /* If entering screen-off sleep (desired_sleep > 0), build RAM plan for last-CPU apps-pc flush. */
    if (want_sleep_change && desired_sleep > 0u) {
        DdrBuildSleepPlanLocked(desired_sleep);
    }

    InterlockedExchange(&Sm.Ddr.RscBusy, 0);
    DdrLockRelease(&rsc_guard);
    DdrLockRelease(&boot_guard);

    Sm.Ddr.LastStatus = st;
    if (NT_SUCCESS(st)) {
        Sm.Ddr.CurrentTier = desired_tier;
        Sm.Ddr.Sh0Vote = sh0_vote;
        Sm.Ddr.Mc0Vote = mc0_vote;
        Sm.Ddr.VotesOk++;
        Sm.Ddr.LastVoteTime = now;
    } else if (st == STATUS_DEVICE_BUSY) {
        Sm.Ddr.SkipsBusy++;
        if (force)
            InterlockedExchange(&Sm.Ddr.ForceRefresh, 1);
    } else {
        Sm.Ddr.VotesFail++;
    }
}

VOID SmDdrClose(VOID) {
    if (Sm.Ddr.Rsc) {
        MmUnmapIoSpace(Sm.Ddr.Rsc, DDR_RSC_SIZE);
        Sm.Ddr.Rsc = NULL;
    }
    if (Sm.Ddr.CmdDb) {
        MmUnmapIoSpace(Sm.Ddr.CmdDb, DDR_CMD_DB_SIZE);
        Sm.Ddr.CmdDb = NULL;
    }
    Sm.Ddr.Available = 0u;
}

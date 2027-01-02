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
#define DDR_PDC_PHYS            0x0B220000ULL /* SM8750 APPS PDC (sm8750.dtsi) */
#define DDR_PDC_SIZE            0x00010000u
#define DDR_RPMH_STATS_PHYS     0x0C3F0000ULL /* qcom,rpmh-stats (aosd/cxsd/ddr) */
#define DDR_RPMH_STATS_SIZE     0x00000400u
#define DDR_PDC_VERSION_REG     0x1000u
#define DDR_PDC_IRQ_EN_BANK0    0x0010u
#define DDR_PDC_IRQ_CFG_BASE    0x0110u
#define DDR_RSC_CTL_TCS_DATA_HI 0x0038u
#define DDR_RSC_CTL_TCS_DATA_LO 0x0040u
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

static BOOLEAN DdrCmdDbFindVrm(PUCHAR db, const CHAR *name, ULONG *addr_out) {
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
        if (slv != 4u)
            continue; /* 4 = VRM */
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
    (VOID)DdrCmdDbFindBcm(Sm.Ddr.CmdDb, "MC4", &Sm.Ddr.Mc4Addr, NULL, NULL);
    (VOID)DdrCmdDbFindBcm(Sm.Ddr.CmdDb, "SH5", &Sm.Ddr.Sh5Addr, NULL, NULL);
    /* Android SLEEP TCS 3 PHY LDOs + UFS refclk (clka8) -- NEVER AMC-read VRM (slv 4)! */
    static const CHAR *const kVrmNames[3] = {"ldof1", "ldog3", "clka8"};
    for (ULONG i = 0; i < 3u; i++) {
        ULONG addr = 0u;
        if (DdrCmdDbFindVrm(Sm.Ddr.CmdDb, kVrmNames[i], &addr))
            Sm.Ddr.VrmAddr[i] = addr;
    }
    if (Sm.Ddr.ArcAddr[0] && Sm.Ddr.ArcAddr[1] && Sm.Ddr.ArcAddr[2])
        Sm.Ddr.SleepBaselineReady = TRUE;
}

static VOID DdrArmPdcPin1(VOID) {
    /* Arm PDC pin 1 (SPMI0 PMIC Arbiter EE0 -> GIC SPI 746 -> GSIV 778, dada_keys power button)
     * as LEVEL_HIGH (0x4) wake-capable interrupt per upstream drivers/irqchip/qcom-pdc.c. */
    PUCHAR pdc = Sm.Ddr.Pdc;
    if (!pdc || Sm.Ddr.PdcPin1Armed)
        return;
    ULONG ver = Sm.Ddr.PdcVersion;
    ULONG cfg_off = DDR_PDC_IRQ_CFG_BASE + 1u * 4u;
    if (ver >= 0x00030200u) {
        /* PDC v3.2+: IRQ_CFG[pin] bits [2:0]=type (4=LEVEL_HIGH), bit 3=IRQ_ENABLE */
        ULONG cfg = DdrRd32(pdc, cfg_off);
        ULONG next = (cfg & ~0x7u) | 0x4u | (1u << 3);
        DdrWr32(pdc, cfg_off, next);
        Sm.Ddr.PdcPin1Cfg = DdrRd32(pdc, cfg_off);
        Sm.Ddr.PdcPin1Armed = 1u;
    } else if (ver >= 0x00020000u) {
        /* PDC v2.7/v3.0: IRQ_CFG[pin] bits [2:0]=type (4=LEVEL_HIGH), IRQ_ENABLE_BANK[0] bit 1 */
        ULONG cfg = DdrRd32(pdc, cfg_off);
        DdrWr32(pdc, cfg_off, (cfg & ~0x7u) | 0x4u);
        ULONG en0 = DdrRd32(pdc, DDR_PDC_IRQ_EN_BANK0);
        DdrWr32(pdc, DDR_PDC_IRQ_EN_BANK0, en0 | (1u << 1));
        Sm.Ddr.PdcPin1Cfg = DdrRd32(pdc, cfg_off);
        Sm.Ddr.PdcPin1Armed = 1u;
    }
}

static VOID DdrBuildSleepPlanLocked(ULONG target_level) {
    if (target_level == Sm.Ddr.SleepPlanMode)
        return;
    if (target_level > 0u) {
        DdrInitSleepBaselineLocked();
        if (!Sm.Ddr.SleepBaselineReady)
            return;
        DdrArmPdcPin1();
    }

    /* Build TCS 3..6 plan strictly in RAM using odd/even seqlock.
     * NEVER write Active set (preserves UFS/PCIe/Wi-Fi/SPMI/MDSS while any CPU is awake)
     * and NEVER write TCS 3..6 MMIO from PASSIVE_LEVEL Worker().
     *   Mode 1: MC0 + SH0(commit=0,NOACK) + cx/mx->1 (no xo->0)
     *   Mode 2: Mode 1 + xo.lvl->0 (AOSD with CONTROL_TCS wakeup timer + PDC pin 1)
     *   Mode 3: Mode 2 + SH1/SN0/CN0 (full Android 5-BCM + cx/mx->1 + xo->0)
     *   Mode 4: Mode 3 + cx/mx->0 (full CXSD + AOSD + DDR with CONTROL_TCS + PDC pin 1) */
    InterlockedIncrement(&Sm.Ddr.SleepPlanGen); /* odd = updating */
    __dmb(_ARM64_BARRIER_ISH);

    RtlZeroMemory(Sm.Ddr.Plan, sizeof(Sm.Ddr.Plan));

    if (target_level >= 1u) {
        /* Exact hardware ordering across TCS 3/4 (SLEEP) and TCS 5/6 (WAKE):
         *   TCS 3 (SLEEP0): ALL BCMs unvote (MC0, SH0(commit=0), SH1, SN0, CN0 + incremental UEFI BCMs)
         *   TCS 4 (SLEEP1): ARC cx->0, mx->0, xo->0 (STRICTLY LAST!)
         *   TCS 5 (WAKE0):  ARC xo->3, mx->5, cx->5 (STRICTLY FIRST, ACK!)
         *   TCS 6 (WAKE1):  ALL BCMs restore (MC0 ACK, SH0 commit=0 NOACK, SH1/SN0/CN0 + UEFI BCMs)
         * Incremental UEFI BCM ladder (0=SH1,1=SN0,2=SN2,3=SN4,4=MM0,5=CN0,6=CN1,7=IP0,8=QUP1):
         *   Mode 1: + MM0 (UNVOTE)                                      [PROVEN SAFE]
         *   Mode 2: + MM0, IP0, QUP1 (UNVOTE)                           [PROVEN SAFE]
         *   Mode 3: + MM0, IP0, QUP1, SN4 (UNVOTE)                      [PROVEN SAFE]
         *   Mode 4: Mode 3 + CN1 (UNVOTE) + SN2 (FLOOR 0x60000001)
         *   Mode 5: Mode 3 + CN1 (FLOOR 0x60000001) + SN2 (FLOOR 0x60000001) */
        /* Stage 22 (26.12.24.7): add live-switchable diagnostic modes 7..14 to bisect
         * Global VCD3==0 vs actual DDR (MC0/SH0) sleep vs CN0/CN1 vs WAKE TCS restore:
         *   Mode 1:  8 non-VCD3 BCMs + SN0=0 ONLY (NO SN2, NO SN4)
         *   Mode 2:  ALL 10 BCMs except SN4 (PROVEN SAFE: SN2=0 + SN0=0, HLOS SN4 kept)
         *   Mode 3:  Mode 2 + SN4=0 (Global VCD3=0 + MC0/SH0=0 -> DDR sleep)
         *   Mode 4:  Mode 3 + cx=1 (RET)
         *   Mode 5:  Mode 3 + cx=0, mxc=1, mx=1                                       -> cxsd > 0
         *   Mode 6:  Mode 5 + xo=0                                                    -> aosd > 0
         *   Mode 7:  VCD3=0 ONLY (SN2=0, SN4=0, SN0=0), MC0/SH0/SH1 KEPT ON (NO DDR sleep!)
         *   Mode 8:  Mode 3 EXCEPT SN0=FLOOR (0x60004001) (SN4=0, SN2=0, VCD3 kept alive!)
         *   Mode 9:  Mode 2 (HLOS SN4 kept) + cx=1 (RET)
         *   Mode 10: Mode 2 (HLOS SN4 kept) + cx=0, mxc=1, mx=1
         *   Mode 11: Mode 2 (HLOS SN4 kept) + cx=0, mxc=1, mx=1, xo=0
         *   Mode 12: Mode 3 with CN0/CN1 KEPT ON (do_cn=FALSE)
         *   Mode 13: Mode 3 with ACV=1 restored in WAKE TCS (do_acv_wake=TRUE)
         *   Mode 14: Mode 3 with higher MC0/SH0 wake (0x200) + BcmOrig SN0/2/4 + ACV=1 wake */
        BOOLEAN do_mc0      = (target_level != 7u);
        BOOLEAN do_sh0      = (target_level != 7u);
        BOOLEAN do_acv_wake = (target_level == 13u || target_level == 14u);
        BOOLEAN do_mm0      = TRUE;
        BOOLEAN do_qup1     = TRUE;
        BOOLEAN do_ip0      = TRUE;
        BOOLEAN do_cn       = (target_level != 12u);
        BOOLEAN do_sn       = TRUE;
        BOOLEAN do_sn2      = (target_level >= 2u);
        BOOLEAN sn0_floor   = (target_level == 8u || target_level == 15u || target_level == 16u);
        BOOLEAN do_sn4      = (target_level >= 3u && target_level <= 8u) || (target_level >= 12u);
        BOOLEAN wake_orig   = (target_level == 14u);
        BOOLEAN do_mc4      = FALSE; /* cmd-db verified MC4=0, SH5=0 at boot */
        BOOLEAN do_cx       = (target_level >= 4u && target_level <= 6u) ||
                              (target_level >= 9u && target_level <= 11u) ||
                              (target_level == 15u || target_level == 16u);
        ULONG cx_sleep      = (target_level == 5u || target_level == 6u ||
                               target_level == 10u || target_level == 11u ||
                               target_level == 15u || target_level == 16u) ? 0u : 1u;
        BOOLEAN do_mxc      = (target_level == 5u || target_level == 6u ||
                               target_level == 10u || target_level == 11u ||
                               target_level == 15u || target_level == 16u);
        BOOLEAN do_mx       = (target_level == 5u || target_level == 6u ||
                               target_level == 10u || target_level == 11u ||
                               target_level == 15u || target_level == 16u);
        BOOLEAN do_mmcx     = FALSE; /* Owned exclusively by qcdxkm8750 */
        BOOLEAN do_xo       = (target_level == 6u || target_level == 11u || target_level == 16u);
        ULONG mx_sleep      = 1u;
        ULONG mxc_sleep     = 1u;

        ULONG ns0 = 0u, ns1 = 0u, nw0 = 0u, nw1 = 0u;
        ULONG wresp0 = 0u, wwait0 = 0u, wresp1 = 0u, wwait1 = 0u;

        /* === TCS 3 (SLEEP0): BCMs ONLY (exact Android VCD grouping) === */
        if (do_mc0 && Sm.Ddr.Mc0Addr) { /* VCD 0 */
            Sm.Ddr.Plan[0].Addr[ns0] = Sm.Ddr.Mc0Addr;
            Sm.Ddr.Plan[0].Data[ns0] = DDR_BCM_TCS_UNVOTE;
            ns0++;
        }
        if (do_sh0 && Sm.Ddr.Sh0Addr) { /* VCD 1 commit=0 */
            Sm.Ddr.Plan[0].Addr[ns0] = Sm.Ddr.Sh0Addr;
            Sm.Ddr.Plan[0].Data[ns0] = 0u;
            ns0++;
        }
        if (do_sh0 && Sm.Ddr.BcmAddr[0]) { /* SH1 VCD 1 commit=1 */
            Sm.Ddr.Plan[0].Addr[ns0] = Sm.Ddr.BcmAddr[0];
            Sm.Ddr.Plan[0].Data[ns0] = DDR_BCM_TCS_UNVOTE;
            ns0++;
        }
        if (do_sn && do_sn2 && Sm.Ddr.BcmAddr[2] && (Sm.Ddr.BcmOrig[2] & (1u << 29))) { /* SN2 VCD 3 commit=0 (UFS GDSC OFF!) */
            Sm.Ddr.Plan[0].Addr[ns0] = Sm.Ddr.BcmAddr[2];
            Sm.Ddr.Plan[0].Data[ns0] = 0u;
            ns0++;
        }
        if (do_sn && do_sn4 && Sm.Ddr.BcmAddr[3]) { /* SN4 VCD 3 commit=0 (always clear HLOS SN4 when do_sn4=TRUE!) */
            Sm.Ddr.Plan[0].Addr[ns0] = Sm.Ddr.BcmAddr[3];
            Sm.Ddr.Plan[0].Data[ns0] = 0u;
            ns0++;
        }
        if (do_sn && Sm.Ddr.BcmAddr[1]) { /* SN0 VCD 3 commit=1 (last in VCD 3!) */
            Sm.Ddr.Plan[0].Addr[ns0] = Sm.Ddr.BcmAddr[1];
            Sm.Ddr.Plan[0].Data[ns0] = sn0_floor ? 0x60004001u : DDR_BCM_TCS_UNVOTE;
            ns0++;
        }
        if (do_mm0 && Sm.Ddr.BcmAddr[4] && (Sm.Ddr.BcmOrig[4] & (1u << 29))) { /* MM0 VCD 4 */
            Sm.Ddr.Plan[0].Addr[ns0] = Sm.Ddr.BcmAddr[4];
            Sm.Ddr.Plan[0].Data[ns0] = DDR_BCM_TCS_UNVOTE;
            ns0++;
        }
        if (do_cn && Sm.Ddr.BcmAddr[6] && (Sm.Ddr.BcmOrig[6] & (1u << 29))) { /* CN1 VCD 5 commit=0 */
            Sm.Ddr.Plan[0].Addr[ns0] = Sm.Ddr.BcmAddr[6];
            Sm.Ddr.Plan[0].Data[ns0] = 0u;
            ns0++;
        }
        if (do_cn && Sm.Ddr.BcmAddr[5]) { /* CN0 VCD 5 commit=1 */
            Sm.Ddr.Plan[0].Addr[ns0] = Sm.Ddr.BcmAddr[5];
            Sm.Ddr.Plan[0].Data[ns0] = DDR_BCM_TCS_UNVOTE;
            ns0++;
        }
        if (do_ip0 && Sm.Ddr.BcmAddr[7] && (Sm.Ddr.BcmOrig[7] & (1u << 29))) { /* IP0 VCD 7 */
            Sm.Ddr.Plan[0].Addr[ns0] = Sm.Ddr.BcmAddr[7];
            Sm.Ddr.Plan[0].Data[ns0] = DDR_BCM_TCS_UNVOTE;
            ns0++;
        }
        if (do_qup1 && Sm.Ddr.BcmAddr[8] && (Sm.Ddr.BcmOrig[8] & (1u << 29))) { /* QUP1 VCD 8 */
            Sm.Ddr.Plan[0].Addr[ns0] = Sm.Ddr.BcmAddr[8];
            Sm.Ddr.Plan[0].Data[ns0] = DDR_BCM_TCS_UNVOTE;
            ns0++;
        }
        if (Sm.Ddr.AcvAddr && ns0 < 16u) { /* ACV VCD 13: always ensure HLOS ACV=0 in sleep */
            Sm.Ddr.Plan[0].Addr[ns0] = Sm.Ddr.AcvAddr;
            Sm.Ddr.Plan[0].Data[ns0] = DDR_BCM_TCS_UNVOTE;
            ns0++;
        }
        if (do_mc4 && Sm.Ddr.Mc4Addr && ns0 < 16u) {
            Sm.Ddr.Plan[0].Addr[ns0] = Sm.Ddr.Mc4Addr;
            Sm.Ddr.Plan[0].Data[ns0] = 0x60000000u;
            ns0++;
        }
        if (do_mc4 && Sm.Ddr.Sh5Addr && ns0 < 16u) {
            Sm.Ddr.Plan[0].Addr[ns0] = Sm.Ddr.Sh5Addr;
            Sm.Ddr.Plan[0].Data[ns0] = 0x60000000u;
            ns0++;
        }
        Sm.Ddr.Plan[0].Count = ns0;
        Sm.Ddr.Plan[0].RespMask = 0u;
        Sm.Ddr.Plan[0].WaitMask = 0u;

        /* === TCS 4 (SLEEP1): ARCs STRICTLY SEPARATED AFTER ALL BCMs (cx -> mxc -> mx -> xo) === */
        if (do_mmcx && Sm.Ddr.ArcAddr[4] && Sm.Ddr.ArcOrig[4] > 0u) {
            Sm.Ddr.Plan[1].Addr[ns1] = Sm.Ddr.ArcAddr[4];
            Sm.Ddr.Plan[1].Data[ns1] = 0u;
            ns1++;
        }
        if (do_cx && Sm.Ddr.ArcAddr[1] && Sm.Ddr.ArcOrig[1] > 0u) { /* cx FIRST (1=RET or 0=OFF) */
            Sm.Ddr.Plan[1].Addr[ns1] = Sm.Ddr.ArcAddr[1];
            Sm.Ddr.Plan[1].Data[ns1] = cx_sleep;
            ns1++;
        }
        if (do_mxc && Sm.Ddr.ArcAddr[3] && Sm.Ddr.ArcOrig[3] > 0u) { /* mxc=1 RETENTION */
            Sm.Ddr.Plan[1].Addr[ns1] = Sm.Ddr.ArcAddr[3];
            Sm.Ddr.Plan[1].Data[ns1] = mxc_sleep;
            ns1++;
        }
        if (do_mx && Sm.Ddr.ArcAddr[2] && Sm.Ddr.ArcOrig[2] > 0u) { /* mx=1 RETENTION */
            Sm.Ddr.Plan[1].Addr[ns1] = Sm.Ddr.ArcAddr[2];
            Sm.Ddr.Plan[1].Data[ns1] = mx_sleep;
            ns1++;
        }
        if (do_xo && Sm.Ddr.ArcAddr[0] && Sm.Ddr.ArcOrig[0] > 0u) { /* xo=0 STRICTLY LAST */
            Sm.Ddr.Plan[1].Addr[ns1] = Sm.Ddr.ArcAddr[0];
            Sm.Ddr.Plan[1].Data[ns1] = 0u;
            ns1++;
        }
        Sm.Ddr.Plan[1].Count = ns1;
        Sm.Ddr.Plan[1].RespMask = 0u;
        Sm.Ddr.Plan[1].WaitMask = 0u;

        /* === TCS 5 (WAKE0): ARCs FIRST (xo -> mx -> mxc -> cx, ALL ACK+WAIT!) === */
        if (do_xo && Sm.Ddr.ArcAddr[0] && Sm.Ddr.ArcOrig[0] > 0u) {
            Sm.Ddr.Plan[2].Addr[nw0] = Sm.Ddr.ArcAddr[0];
            Sm.Ddr.Plan[2].Data[nw0] = Sm.Ddr.ArcOrig[0];
            wresp0 |= (1u << nw0);
            wwait0 |= (1u << nw0);
            nw0++;
        }
        if (do_mx && Sm.Ddr.ArcAddr[2] && Sm.Ddr.ArcOrig[2] > 0u) {
            Sm.Ddr.Plan[2].Addr[nw0] = Sm.Ddr.ArcAddr[2];
            Sm.Ddr.Plan[2].Data[nw0] = Sm.Ddr.ArcOrig[2];
            wresp0 |= (1u << nw0);
            wwait0 |= (1u << nw0);
            nw0++;
        }
        if (do_mxc && Sm.Ddr.ArcAddr[3] && Sm.Ddr.ArcOrig[3] > 0u) {
            Sm.Ddr.Plan[2].Addr[nw0] = Sm.Ddr.ArcAddr[3];
            Sm.Ddr.Plan[2].Data[nw0] = Sm.Ddr.ArcOrig[3];
            wresp0 |= (1u << nw0);
            wwait0 |= (1u << nw0);
            nw0++;
        }
        if (do_cx && Sm.Ddr.ArcAddr[1] && Sm.Ddr.ArcOrig[1] > 0u) {
            Sm.Ddr.Plan[2].Addr[nw0] = Sm.Ddr.ArcAddr[1];
            Sm.Ddr.Plan[2].Data[nw0] = Sm.Ddr.ArcOrig[1];
            wresp0 |= (1u << nw0);
            wwait0 |= (1u << nw0);
            nw0++;
        }
        if (do_mmcx && Sm.Ddr.ArcAddr[4] && Sm.Ddr.ArcOrig[4] > 0u) {
            Sm.Ddr.Plan[2].Addr[nw0] = Sm.Ddr.ArcAddr[4];
            Sm.Ddr.Plan[2].Data[nw0] = Sm.Ddr.ArcOrig[4];
            wresp0 |= (1u << nw0);
            wwait0 |= (1u << nw0);
            nw0++;
        }

        /* === Wake BCMs: when ARCs are present (Mode >= 2), put BCMs strictly in TCS 6 (Plan[3])
         * AFTER TCS 5 ARCs complete! In Mode 1 (0 ARCs), keep BCMs in TCS 5 (Plan[2]). === */
        SM_TCS_PLAN *wb = (nw0 > 0u) ? &Sm.Ddr.Plan[3] : &Sm.Ddr.Plan[2];
        ULONG *wn = (nw0 > 0u) ? &nw1 : &nw0;
        ULONG *wr = (nw0 > 0u) ? &wresp1 : &wresp0;
        ULONG *ww = (nw0 > 0u) ? &wwait1 : &wwait0;

        /* Exact official Android bcm-voter.c cmp_vcd ascending VCD wake order:
         * VCD 0 (MC0) FIRST -> VCD 1 (SH0+SH1) -> VCD 3 (SN2+SN4+SN0) -> VCD 4..8! */
        ULONG mc_wake = wake_orig ? 0x200u : DDR_FLOOR_VOTE;
        if (do_mc0 && Sm.Ddr.Mc0Addr) { /* VCD 0 FIRST (matches Android ftrace!) */
            wb->Addr[*wn] = Sm.Ddr.Mc0Addr;
            wb->Data[*wn] = DDR_BCM_TCS_CMD(mc_wake, mc_wake);
            *wr |= (1u << *wn);
            *ww |= (1u << *wn);
            (*wn)++;
        }
        if (do_sh0 && Sm.Ddr.Sh0Addr) { /* VCD 1 commit=0 */
            wb->Addr[*wn] = Sm.Ddr.Sh0Addr;
            wb->Data[*wn] = DDR_BCM_TCS_CMD(mc_wake, mc_wake) & ~DDR_BCM_TCS_UNVOTE;
            (*wn)++;
        }
        if (do_sh0 && Sm.Ddr.BcmAddr[0]) { /* SH1 VCD 1 commit=1 */
            wb->Addr[*wn] = Sm.Ddr.BcmAddr[0];
            wb->Data[*wn] = (Sm.Ddr.BcmOrig[0] & (1u << 29)) ? (Sm.Ddr.BcmOrig[0] | DDR_BCM_TCS_UNVOTE) : 0x60004001u;
            *wr |= (1u << *wn);
            *ww |= (1u << *wn);
            (*wn)++;
        }
        if (do_sn && do_sn2 && Sm.Ddr.BcmAddr[2] && (Sm.Ddr.BcmOrig[2] & (1u << 29))) { /* SN2 VCD 3 commit=0 */
            wb->Addr[*wn] = Sm.Ddr.BcmAddr[2];
            wb->Data[*wn] = wake_orig ? (Sm.Ddr.BcmOrig[2] & ~DDR_BCM_TCS_UNVOTE) : 0x20004001u;
            (*wn)++;
        }
        if (do_sn && do_sn4 && Sm.Ddr.BcmAddr[3] && (Sm.Ddr.BcmOrig[3] & (1u << 29))) { /* SN4 VCD 3 commit=0 */
            wb->Addr[*wn] = Sm.Ddr.BcmAddr[3];
            wb->Data[*wn] = wake_orig ? (Sm.Ddr.BcmOrig[3] & ~DDR_BCM_TCS_UNVOTE) : 0x20004001u;
            (*wn)++;
        }
        if (do_sn && Sm.Ddr.BcmAddr[1]) { /* SN0 VCD 3 commit=1 */
            wb->Addr[*wn] = Sm.Ddr.BcmAddr[1];
            wb->Data[*wn] = (wake_orig && (Sm.Ddr.BcmOrig[1] & (1u << 29))) ? (Sm.Ddr.BcmOrig[1] | DDR_BCM_TCS_UNVOTE) : 0x60004001u;
            *wr |= (1u << *wn);
            *ww |= (1u << *wn);
            (*wn)++;
        }
        if (do_mm0 && Sm.Ddr.BcmAddr[4] && (Sm.Ddr.BcmOrig[4] & (1u << 29))) { /* MM0 */
            wb->Addr[*wn] = Sm.Ddr.BcmAddr[4];
            wb->Data[*wn] = Sm.Ddr.BcmOrig[4] | DDR_BCM_TCS_UNVOTE;
            *wr |= (1u << *wn);
            *ww |= (1u << *wn);
            (*wn)++;
        }
        if (do_cn && Sm.Ddr.BcmAddr[6] && (Sm.Ddr.BcmOrig[6] & (1u << 29))) { /* CN1 commit=0 */
            wb->Addr[*wn] = Sm.Ddr.BcmAddr[6];
            wb->Data[*wn] = Sm.Ddr.BcmOrig[6] & ~DDR_BCM_TCS_UNVOTE;
            (*wn)++;
        }
        if (do_cn && Sm.Ddr.BcmAddr[5]) { /* CN0 commit=1 */
            wb->Addr[*wn] = Sm.Ddr.BcmAddr[5];
            wb->Data[*wn] = 0x60000001u;
            *wr |= (1u << *wn);
            *ww |= (1u << *wn);
            (*wn)++;
        }
        if (do_ip0 && Sm.Ddr.BcmAddr[7] && (Sm.Ddr.BcmOrig[7] & (1u << 29))) { /* IP0 */
            wb->Addr[*wn] = Sm.Ddr.BcmAddr[7];
            wb->Data[*wn] = Sm.Ddr.BcmOrig[7] | DDR_BCM_TCS_UNVOTE;
            *wr |= (1u << *wn);
            *ww |= (1u << *wn);
            (*wn)++;
        }
        if (do_qup1 && Sm.Ddr.BcmAddr[8] && (Sm.Ddr.BcmOrig[8] & (1u << 29))) { /* QUP1 */
            wb->Addr[*wn] = Sm.Ddr.BcmAddr[8];
            wb->Data[*wn] = Sm.Ddr.BcmOrig[8] | DDR_BCM_TCS_UNVOTE;
            *wr |= (1u << *wn);
            *ww |= (1u << *wn);
            (*wn)++;
        }
        if (do_acv_wake && Sm.Ddr.AcvAddr && *wn < 16u) {
            wb->Addr[*wn] = Sm.Ddr.AcvAddr;
            wb->Data[*wn] = 0x60000001u;
            *wr |= (1u << *wn);
            *ww |= (1u << *wn);
            (*wn)++;
        }
        if (do_mc4 && Sm.Ddr.Mc4Addr && *wn < 16u) {
            wb->Addr[*wn] = Sm.Ddr.Mc4Addr;
            wb->Data[*wn] = 0x60000001u;
            *wr |= (1u << *wn);
            (*wn)++;
        }
        if (do_mc4 && Sm.Ddr.Sh5Addr && *wn < 16u) {
            wb->Addr[*wn] = Sm.Ddr.Sh5Addr;
            wb->Data[*wn] = 0x60000001u;
            *wr |= (1u << *wn);
            (*wn)++;
        }
        Sm.Ddr.Plan[2].Count = nw0;
        Sm.Ddr.Plan[2].RespMask = wresp0;
        Sm.Ddr.Plan[2].WaitMask = wwait0;

        /* TCS 6 (WAKE1): overflow wake commands (strictly ordered after TCS 5!) */
        Sm.Ddr.Plan[3].Count = nw1;
        Sm.Ddr.Plan[3].RespMask = wresp1;
        Sm.Ddr.Plan[3].WaitMask = wwait1;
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

    /* Gate all modes >= 1 (which unvote SN2+SN0) strictly on UFS_PHY_GDSC == OFF (UFS Mode 2)! */
    if (Sm.Ddr.SleepPlanMode >= 1u && Sm.Ddr.UfsGdsc) {
        if ((READ_REGISTER_ULONG((PULONG)(Sm.Ddr.UfsGdsc + 0x004u)) & 0x80000000u) != 0u)
            goto done;
    }

    /* Gate modes that drop VCD 3 == 0 (SN4=0 + SN0=0: Modes 3..7, 12..14) strictly on
     * PCIE_0_GDSC (0x0016B004) == OFF (guarantees CESTA PERF_OL=1 L1SS + all 11 PCIe0 GCC clocks OFF)! */
    if ((Sm.Ddr.SleepPlanMode >= 3u && Sm.Ddr.SleepPlanMode <= 7u) ||
        (Sm.Ddr.SleepPlanMode >= 12u && Sm.Ddr.SleepPlanMode <= 14u)) {
        if (!Sm.Ddr.Pcie0Gdsc ||
            (READ_REGISTER_ULONG((PULONG)(Sm.Ddr.Pcie0Gdsc + 0x004u)) & 0x80000000u) != 0u ||
            Sm.Ddr.QupGated == 0 || Sm.Ddr.ScreenOffBcmsUnvoted == 0u)
            goto done;
    }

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

    /* Upstream rpmh-rsc.c rpmh_rsc_invalidate(): clear BOTH CMD_ENABLE and CMD_WAIT_FOR_CMPL! */
    for (ULONG k = 0; k < 4u; k++) {
        ULONG b = DDR_RSC_TCS_OFF + (DDR_SLEEP_TCS0 + k) * DDR_RSC_TCS_STRIDE;
        if (!DdrRscWriteSync(rsc, b + layout->Enable, 0u) ||
            !DdrRscWriteSync(rsc, b + layout->Wait, 0u)) {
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

    /* Upstream rpmh-rsc.c __tcs_buffer_write(): write MsgId, Addr, Data, WAIT_FOR_CMPL, then Enable!
     * CRITICAL: WAKE TCS MUST set RSC_DRV_CMD_WAIT_FOR_CMPL = p->RespMask so hardware waits for
     * xo/mx/mxc/cx rails and MC0/SH1/SN0 BCMs to complete in sequence before waking APPS! */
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
        ok = DdrRscWriteSync(rsc, b + layout->Wait, p->WaitMask) &&
             DdrRscWriteSync(rsc, b + layout->Enable, mask);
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
    if (allow && Sm.Ddr.SleepApplied > 0u) {
        /* Write earliest per-core timer wakeup into RSC_DRV_CTL_TCS_DATA_LO/HI (exact upstream
         * rpmh_rsc_write_next_wakeup() in rpmh-rsc.c) so AOSS 32 kHz timer wakes APPS from AOSD. */
        ULONGLONG earliest = MAXULONGLONG;
        for (ULONG c = 0; c < 8u; c++) {
            ULONGLONG w = Sm.CoreWakeupCycles[c];
            if (w < earliest)
                earliest = w;
        }
        ULONGLONG pct = _ReadStatusReg(ARM64_SYSREG(3, 3, 14, 0, 1)); /* CNTPCT_EL0 */
        if (earliest != MAXULONGLONG && earliest < pct + 1920ULL)
            earliest = pct + 1920ULL; /* at least 100 us ahead */
        ULONG lo = (ULONG)(earliest & 0xFFFFFFFFULL);
        ULONG hi = (ULONG)((earliest >> 32) & 0x00FFFFFFULL) | 0x80000000u;
        DdrWr32(rsc, DDR_RSC_CTL_TCS_DATA_LO, lo);
        DdrWr32(rsc, DDR_RSC_CTL_TCS_DATA_HI, hi);
        __dsb(_ARM64_BARRIER_SY);
    }
    InterlockedExchange(&Sm.Ddr.RscBusy, 0);
    return allow;
}

VOID SmDdrRestoreQupAtomic(VOID) {
    /* Removed: official Android gcc-sun.c proves QUP1/2 M_AHB already have HWCG=1, and
     * forcibly clearing 0x52008/0x52010 across SS3 hung both 26.12.23.7 and 26.12.24.5. */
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
    pa.QuadPart = DDR_PDC_PHYS;
    Sm.Ddr.Pdc = (PUCHAR)MmMapIoSpaceEx(pa, DDR_PDC_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    if (Sm.Ddr.Pdc) {
        Sm.Ddr.PdcVersion = DdrRd32(Sm.Ddr.Pdc, DDR_PDC_VERSION_REG);
        Sm.Ddr.PdcPin1Cfg = DdrRd32(Sm.Ddr.Pdc, DDR_PDC_IRQ_CFG_BASE + 1u * 4u);
    }
    /* Enable JEDEC UFSHCI 4.0 hardware Auto-Hibernate Idle Timer (15 ms = TS=3, AH8ITV=15)
     * when supported (CAP.AUTOH8 bit 23) and left disabled by storufs.sys (AHIT == 0). */
    if (Sm.Ddr.UfsAutoHibern8) {
        PHYSICAL_ADDRESS upa;
        upa.QuadPart = 0x01D84000ULL;
        PUCHAR ufs = (PUCHAR)MmMapIoSpaceEx(upa, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
        if (ufs) {
            ULONG cap = READ_REGISTER_ULONG((PULONG)(ufs + 0x00u));
            ULONG hce = READ_REGISTER_ULONG((PULONG)(ufs + 0x34u));
            ULONG hcs = READ_REGISTER_ULONG((PULONG)(ufs + 0x30u));
            ULONG ahit = READ_REGISTER_ULONG((PULONG)(ufs + 0x18u));
            if ((cap & (1u << 23)) && (hce & 1u) && (hcs & 1u) && ahit == 0u) {
                WRITE_REGISTER_ULONG((PULONG)(ufs + 0x18u), 0x00000C0Fu);
                KeMemoryBarrier();
                Sm.Ddr.UfsAhitApplied = READ_REGISTER_ULONG((PULONG)(ufs + 0x18u));
            } else {
                Sm.Ddr.UfsAhitApplied = ahit;
            }
            MmUnmapIoSpace(ufs, PAGE_SIZE);
        }
    }
    pa.QuadPart = DDR_RPMH_STATS_PHYS;
    Sm.Ddr.RpmhStats = (PUCHAR)MmMapIoSpaceEx(pa, DDR_RPMH_STATS_SIZE, PAGE_READONLY | PAGE_NOCACHE);
    pa.QuadPart = 0x00177000ULL;
    Sm.Ddr.UfsGdsc = (PUCHAR)MmMapIoSpaceEx(pa, PAGE_SIZE, PAGE_READONLY | PAGE_NOCACHE);
    pa.QuadPart = 0x0016B000ULL;
    Sm.Ddr.Pcie0Gdsc = (PUCHAR)MmMapIoSpaceEx(pa, PAGE_SIZE, PAGE_READONLY | PAGE_NOCACHE);
    pa.QuadPart = 0x00152000ULL;
    Sm.Ddr.Gcc52 = (PUCHAR)MmMapIoSpaceEx(pa, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = 0x00123000ULL;
    Sm.Ddr.GccQup = (PUCHAR)MmMapIoSpaceEx(pa, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = 0x0F206000ULL;
    Sm.Ddr.TcsrUsb = (PUCHAR)MmMapIoSpaceEx(pa, 0x2000u, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = 0x00139000ULL;
    Sm.Ddr.UsbPrimGdsc = (PUCHAR)MmMapIoSpaceEx(pa, PAGE_SIZE, PAGE_READONLY | PAGE_NOCACHE);
    pa.QuadPart = 0x00150000ULL;
    Sm.Ddr.UsbPhyGdsc = (PUCHAR)MmMapIoSpaceEx(pa, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = 0x16080000ULL;
    Sm.Gicr = (PUCHAR)MmMapIoSpaceEx(pa, 0x200000u, PAGE_READWRITE | PAGE_NOCACHE);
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
    if (smode > 16u)
        smode = 0u;
    InterlockedExchange(&Sm.Ddr.SleepMode, (LONG)smode);
    Sm.Ddr.UfsAutoHibern8 = SmReadUlongParam(L"EnableUfsAutoHibern8", 1u) ? 1u : 0u;
    Sm.Ddr.CurrentTier = 0u;
    Sm.Ddr.TargetTier = 0u;
    Sm.Ddr.UpStreak = 0u;
    Sm.Ddr.ZeroSince = 0ULL;
    Sm.Ddr.Sh0Vote = DDR_FLOOR_VOTE;
    Sm.Ddr.Mc0Vote = DDR_FLOOR_VOTE;
    for (ULONG c = 0; c < 8u; c++)
        Sm.CoreWakeupCycles[c] = MAXULONGLONG;
}

VOID SmDdrSetMode(ULONG mode) {
    if (mode > 2u)
        mode = 1u;
    InterlockedExchange(&Sm.Ddr.Mode, (LONG)mode);
    InterlockedExchange(&Sm.Ddr.ForceRefresh, 1);
    SmWake();
}

VOID SmDdrSetSleepMode(ULONG mode) {
    if (mode > 16u)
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

    if (!display_on) {
        if (!Sm.Ddr.DisplayOffSince)
            Sm.Ddr.DisplayOffSince = now;
    } else {
        Sm.Ddr.DisplayOffSince = 0ULL;
    }

    /* Gate idle USB3_PHY_GDSC (0x150018) + tcsr_usb2/usb3_clkref_en (0x0F206008/0x0F207008)
     * whenever screen is OFF and USB30_PRIM_GDSC (0x139004) is already OFF (USB unplugged),
     * restoring cleanly on screen-on so XO/AOSD is never blocked by unused USB PHY buffers. */
    if (!display_on && !Sm.Ddr.UsbPhyGated &&
        Sm.Ddr.UsbPrimGdsc && Sm.Ddr.UsbPhyGdsc && Sm.Ddr.TcsrUsb) {
        if ((DdrRd32(Sm.Ddr.UsbPrimGdsc, 0x004u) & 0x80000000u) == 0u) {
            ULONG u2 = DdrRd32(Sm.Ddr.TcsrUsb, 0x0008u);
            ULONG u3 = DdrRd32(Sm.Ddr.TcsrUsb, 0x1008u);
            ULONG pg = DdrRd32(Sm.Ddr.UsbPhyGdsc, 0x0018u);
            Sm.Ddr.SavedTcsrUsb2 = u2;
            Sm.Ddr.SavedTcsrUsb3 = u3;
            Sm.Ddr.SavedUsbPhyGdsc = pg;
            if (u2 & 1u) DdrWr32(Sm.Ddr.TcsrUsb, 0x0008u, u2 & ~1u);
            if (u3 & 1u) DdrWr32(Sm.Ddr.TcsrUsb, 0x1008u, u3 & ~1u);
            if (pg & 0x80000000u) {
                DdrWr32(Sm.Ddr.UsbPhyGdsc, 0x0018u, pg | 1u);
                (VOID)DdrRd32(Sm.Ddr.UsbPhyGdsc, 0x0018u);
                for (ULONG i = 0; i < 200u; i++) {
                    if ((DdrRd32(Sm.Ddr.UsbPhyGdsc, 0x0018u) & 0x80000000u) == 0u)
                        break;
                    KeStallExecutionProcessor(10);
                }
            }
            Sm.Ddr.UsbPhyGated = 1u;
        }
    } else if (display_on && Sm.Ddr.UsbPhyGated) {
        if (Sm.Ddr.UsbPhyGdsc && !(Sm.Ddr.SavedUsbPhyGdsc & 1u)) {
            ULONG pg = DdrRd32(Sm.Ddr.UsbPhyGdsc, 0x0018u);
            DdrWr32(Sm.Ddr.UsbPhyGdsc, 0x0018u, pg & ~1u);
            (VOID)DdrRd32(Sm.Ddr.UsbPhyGdsc, 0x0018u);
            for (ULONG i = 0; i < 200u; i++) {
                if ((DdrRd32(Sm.Ddr.UsbPhyGdsc, 0x0018u) & 0x80000000u) != 0u)
                    break;
                KeStallExecutionProcessor(10);
            }
        }
        if (Sm.Ddr.TcsrUsb) {
            if (Sm.Ddr.SavedTcsrUsb2 & 1u)
                DdrWr32(Sm.Ddr.TcsrUsb, 0x0008u, DdrRd32(Sm.Ddr.TcsrUsb, 0x0008u) | 1u);
            if (Sm.Ddr.SavedTcsrUsb3 & 1u)
                DdrWr32(Sm.Ddr.TcsrUsb, 0x1008u, DdrRd32(Sm.Ddr.TcsrUsb, 0x1008u) | 1u);
        }
        Sm.Ddr.UsbPhyGated = 0u;
    }

    /* Gate QUP1 (aggre1_noc -> VCD 3) & CE1/PRNG (aggre2_noc -> VCD 3) clocks ONLY when
     * RPMh sleep is explicitly enabled (desired_sleep > 0). When EnableRpmhSleep == 0,
     * never touch QUP1 clocks/HWCG so dada_touch SPI resumes cleanly on lock-screen wake. */
    if (!display_on && desired_sleep > 0u && !Sm.Ddr.QupGated && Sm.Ddr.Gcc52 && Sm.Ddr.GccQup &&
        Sm.Ddr.DisplayOffSince != 0ULL && (now - Sm.Ddr.DisplayOffSince) >= 5000000ULL) {
        ULONG g0 = DdrRd32(Sm.Ddr.Gcc52, 0x00u);
        ULONG g8 = DdrRd32(Sm.Ddr.Gcc52, 0x08u);
        ULONG g10 = DdrRd32(Sm.Ddr.Gcc52, 0x10u);
        Sm.Ddr.SavedGcc52000 = g0;
        Sm.Ddr.SavedGcc52008 = g8;
        Sm.Ddr.SavedGcc52010 = g10;
        /* Set HWCG BIT(1) on QUP1 M/S AHB (0x23140/0x23144) matching gcc-sun.c */
        DdrWr32(Sm.Ddr.GccQup, 0x140u, DdrRd32(Sm.Ddr.GccQup, 0x140u) | 2u);
        DdrWr32(Sm.Ddr.GccQup, 0x144u, DdrRd32(Sm.Ddr.GccQup, 0x144u) | 2u);
        /* Clear CE1/PRNG (0x52000 bits 3,4,5,13) + QUP1 (0x52008 bits 18,19,20,21,24,25,27 + 0x52010 bits 16,29) */
        DdrWr32(Sm.Ddr.Gcc52, 0x00u, g0 & ~((1u << 3) | (1u << 4) | (1u << 5) | (1u << 13)));
        DdrWr32(Sm.Ddr.Gcc52, 0x08u, g8 & ~0x0BBC0000u);
        DdrWr32(Sm.Ddr.Gcc52, 0x10u, g10 & ~0x20010000u);
        __dsb(_ARM64_BARRIER_SY);
        InterlockedExchange(&Sm.Ddr.QupGated, 1);
    } else if ((display_on || desired_sleep == 0u) && Sm.Ddr.QupGated && Sm.Ddr.Gcc52) {
        if (Sm.Ddr.GccQup) {
            DdrWr32(Sm.Ddr.GccQup, 0x140u, DdrRd32(Sm.Ddr.GccQup, 0x140u) & ~2u);
            DdrWr32(Sm.Ddr.GccQup, 0x144u, DdrRd32(Sm.Ddr.GccQup, 0x144u) & ~2u);
        }
        ULONG mask0 = (1u << 3) | (1u << 4) | (1u << 5) | (1u << 13);
        DdrWr32(Sm.Ddr.Gcc52, 0x00u, (DdrRd32(Sm.Ddr.Gcc52, 0x00u) & ~mask0) | (Sm.Ddr.SavedGcc52000 & mask0));
        DdrWr32(Sm.Ddr.Gcc52, 0x08u, (DdrRd32(Sm.Ddr.Gcc52, 0x08u) & ~0x0BBC0000u) | (Sm.Ddr.SavedGcc52008 & 0x0BBC0000u));
        DdrWr32(Sm.Ddr.Gcc52, 0x10u, (DdrRd32(Sm.Ddr.Gcc52, 0x10u) & ~0x20010000u) | (Sm.Ddr.SavedGcc52010 & 0x20010000u));
        __dsb(_ARM64_BARRIER_SY);
        InterlockedExchange(&Sm.Ddr.QupGated, 0);
    }

    BOOLEAN want_active_bcm_unvote = (!display_on && !Sm.Ddr.ScreenOffBcmsUnvoted &&
                                      desired_sleep > 0u && Sm.Ddr.QupGated != 0);
    BOOLEAN want_active_bcm_restore = (display_on && Sm.Ddr.ScreenOffBcmsUnvoted != 0u);

    BOOLEAN periodic_refresh = (desired_tier > 0u) &&
                               (Sm.Ddr.LastVoteTime == 0ULL || (now - Sm.Ddr.LastVoteTime) >= DDR_REFRESH_100NS);
    if (!force && desired_tier == Sm.Ddr.CurrentTier && !periodic_refresh && !want_acv_release &&
        !want_sleep_change && !want_active_bcm_unvote && !want_active_bcm_restore)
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

    /* If waking up (desired_sleep == 0), clear RAM plan and restore Active-set MM0/CN1/QUP1 first. */
    if (want_sleep_change && desired_sleep == 0u) {
        DdrBuildSleepPlanLocked(0u);
    }
    if (want_active_bcm_restore && Sm.Ddr.SleepBaselineReady) {
        if (Sm.Ddr.BcmAddr[4] && (Sm.Ddr.BcmOrig[4] & (1u << 29)))
            (VOID)DdrRpmhWriteSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, Sm.Ddr.BcmAddr[4], Sm.Ddr.BcmOrig[4] | DDR_BCM_TCS_UNVOTE);
        if (Sm.Ddr.BcmAddr[6] && (Sm.Ddr.BcmOrig[6] & (1u << 29)))
            (VOID)DdrRpmhWriteSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, Sm.Ddr.BcmAddr[6], Sm.Ddr.BcmOrig[6] | DDR_BCM_TCS_UNVOTE);
        if (Sm.Ddr.BcmAddr[8] && (Sm.Ddr.BcmOrig[8] & (1u << 29)))
            (VOID)DdrRpmhWriteSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, Sm.Ddr.BcmAddr[8], Sm.Ddr.BcmOrig[8] | DDR_BCM_TCS_UNVOTE);
        Sm.Ddr.ScreenOffBcmsUnvoted = 0u;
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
        /* MUST use DDR_BCM_TCS_UNVOTE (0x40000000: commit=1, valid=0)!
         * Previously DDR_BCM_TCS_CMD(0,0) = 0x60000000 had valid=1, which kept ACV asserted and blocked ddr/cxsd/aosd! */
        if (NT_SUCCESS(DdrRpmhWriteSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, Sm.Ddr.AcvAddr,
                                                DDR_BCM_TCS_UNVOTE))) {
            Sm.Ddr.AcvVote = 0u;
        }
    }

    /* If entering screen-off sleep (desired_sleep > 0), build RAM plan for last-CPU apps-pc flush. */
    if (want_sleep_change && desired_sleep > 0u) {
        DdrBuildSleepPlanLocked(desired_sleep);
    }
    /* Match Stock Android (229.341344..229.341460): unvote non-keepalive MM0/CN1/QUP1 in Active set
     * once screen is OFF and QUP1 clocks are gated! */
    if (want_active_bcm_unvote && Sm.Ddr.SleepBaselineReady) {
        if (Sm.Ddr.BcmAddr[4])
            (VOID)DdrRpmhWriteSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, Sm.Ddr.BcmAddr[4], DDR_BCM_TCS_UNVOTE);
        if (Sm.Ddr.BcmAddr[6])
            (VOID)DdrRpmhWriteSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, Sm.Ddr.BcmAddr[6], DDR_BCM_TCS_UNVOTE);
        if (Sm.Ddr.BcmAddr[8])
            (VOID)DdrRpmhWriteSingleLocked(Sm.Ddr.Rsc, Sm.Ddr.RscMajor, Sm.Ddr.BcmAddr[8], DDR_BCM_TCS_UNVOTE);
        Sm.Ddr.ScreenOffBcmsUnvoted = 1u;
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

VOID SmDdrShutdownRestore(VOID) {
    if (Sm.Ddr.UsbPhyGated) {
        if (Sm.Ddr.UsbPhyGdsc && !(Sm.Ddr.SavedUsbPhyGdsc & 1u)) {
            ULONG pg = DdrRd32(Sm.Ddr.UsbPhyGdsc, 0x0018u);
            DdrWr32(Sm.Ddr.UsbPhyGdsc, 0x0018u, pg & ~1u);
            (VOID)DdrRd32(Sm.Ddr.UsbPhyGdsc, 0x0018u);
            for (ULONG i = 0; i < 200u; i++) {
                if ((DdrRd32(Sm.Ddr.UsbPhyGdsc, 0x0018u) & 0x80000000u) != 0u)
                    break;
                KeStallExecutionProcessor(10);
            }
        }
        if (Sm.Ddr.TcsrUsb) {
            if (Sm.Ddr.SavedTcsrUsb2 & 1u)
                DdrWr32(Sm.Ddr.TcsrUsb, 0x0008u, DdrRd32(Sm.Ddr.TcsrUsb, 0x0008u) | 1u);
            if (Sm.Ddr.SavedTcsrUsb3 & 1u)
                DdrWr32(Sm.Ddr.TcsrUsb, 0x1008u, DdrRd32(Sm.Ddr.TcsrUsb, 0x1008u) | 1u);
        }
        Sm.Ddr.UsbPhyGated = 0u;
    }
    if (InterlockedCompareExchange(&Sm.Ddr.QupGated, 0, 0) != 0 && Sm.Ddr.Gcc52) {
        if (Sm.Ddr.GccQup) {
            DdrWr32(Sm.Ddr.GccQup, 0x140u, DdrRd32(Sm.Ddr.GccQup, 0x140u) & ~2u);
            DdrWr32(Sm.Ddr.GccQup, 0x144u, DdrRd32(Sm.Ddr.GccQup, 0x144u) & ~2u);
        }
        ULONG mask0 = (1u << 3) | (1u << 4) | (1u << 5) | (1u << 13);
        DdrWr32(Sm.Ddr.Gcc52, 0x00u, (DdrRd32(Sm.Ddr.Gcc52, 0x00u) & ~mask0) | (Sm.Ddr.SavedGcc52000 & mask0));
        DdrWr32(Sm.Ddr.Gcc52, 0x08u, (DdrRd32(Sm.Ddr.Gcc52, 0x08u) & ~0x0BBC0000u) | (Sm.Ddr.SavedGcc52008 & 0x0BBC0000u));
        DdrWr32(Sm.Ddr.Gcc52, 0x10u, (DdrRd32(Sm.Ddr.Gcc52, 0x10u) & ~0x20010000u) | (Sm.Ddr.SavedGcc52010 & 0x20010000u));
        __dsb(_ARM64_BARRIER_SY);
        InterlockedExchange(&Sm.Ddr.QupGated, 0);
    }
}

VOID SmDdrClose(VOID) {
    if (Sm.Gicr) {
        MmUnmapIoSpace(Sm.Gicr, 0x200000u);
        Sm.Gicr = NULL;
    }
    if (Sm.Ddr.UsbPhyGdsc) {
        MmUnmapIoSpace(Sm.Ddr.UsbPhyGdsc, PAGE_SIZE);
        Sm.Ddr.UsbPhyGdsc = NULL;
    }
    if (Sm.Ddr.UsbPrimGdsc) {
        MmUnmapIoSpace(Sm.Ddr.UsbPrimGdsc, PAGE_SIZE);
        Sm.Ddr.UsbPrimGdsc = NULL;
    }
    if (Sm.Ddr.TcsrUsb) {
        MmUnmapIoSpace(Sm.Ddr.TcsrUsb, 0x2000u);
        Sm.Ddr.TcsrUsb = NULL;
    }
    if (Sm.Ddr.GccQup) {
        MmUnmapIoSpace(Sm.Ddr.GccQup, PAGE_SIZE);
        Sm.Ddr.GccQup = NULL;
    }
    if (Sm.Ddr.Gcc52) {
        MmUnmapIoSpace(Sm.Ddr.Gcc52, PAGE_SIZE);
        Sm.Ddr.Gcc52 = NULL;
    }
    if (Sm.Ddr.Pcie0Gdsc) {
        MmUnmapIoSpace(Sm.Ddr.Pcie0Gdsc, PAGE_SIZE);
        Sm.Ddr.Pcie0Gdsc = NULL;
    }
    if (Sm.Ddr.UfsGdsc) {
        MmUnmapIoSpace(Sm.Ddr.UfsGdsc, PAGE_SIZE);
        Sm.Ddr.UfsGdsc = NULL;
    }
    if (Sm.Ddr.RpmhStats) {
        MmUnmapIoSpace(Sm.Ddr.RpmhStats, DDR_RPMH_STATS_SIZE);
        Sm.Ddr.RpmhStats = NULL;
    }
    if (Sm.Ddr.Pdc) {
        MmUnmapIoSpace(Sm.Ddr.Pdc, DDR_PDC_SIZE);
        Sm.Ddr.Pdc = NULL;
    }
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

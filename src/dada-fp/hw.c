/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Hardware control plane for Xiaomi 15 (dada, SM8750-AB) fingerprint sensor (qfs4008):
 *  - Apps RSC (0x16520000, 0x10000) + CmdDB (0x81C60000, 0x20000) for ldob9 (3300 mV)
 *  - 3 individual 0x1000-byte TLMM pin pages ONLY:
 *      0x0F14C000 (GPIO 76: 1.8V VDD output)
 *      0x0F155000 (GPIO 85: qbt_ipc input, pull-down)
 *      0x0F16F000 (GPIO 111: intr2/reset output, idle LOW)
 *  - Never touches QUPv3 SE1/SE4, Wrap 1 RCG (0x00118014), or PDC (0x0B220000).
 */
#include "dada_fp.h"
#include "../platform/lock.h"

#define FP_RSC_PHYS             0x16520000ULL
#define FP_RSC_SIZE             0x00010000u
#define FP_CMD_DB_PHYS          0x81C60000ULL
#define FP_CMD_DB_SIZE          0x00020000u

#define FP_GPIO76_PHYS          0x0F14C000ULL
#define FP_GPIO85_PHYS          0x0F155000ULL
#define FP_GPIO111_PHYS         0x0F16F000ULL
#define FP_GPIO_PAGE_SIZE       0x00001000u

#define FP_TLMM_CTL_OFF         0x00u
#define FP_TLMM_IO_OFF          0x04u
#define FP_TLMM_INTR_CFG_OFF    0x08u
#define FP_TLMM_INTR_ST_OFF     0x0Cu

#define FP_TLMM_PULL_NONE       0u
#define FP_TLMM_PULL_DOWN       1u
#define FP_TLMM_FUNC_GPIO       (0u << 2)
#define FP_TLMM_DRV_2MA         (0u << 6)
#define FP_TLMM_OE_BIT          (1u << 9)
#define FP_TLMM_EGPIO_PRES      (1u << 11)
#define FP_TLMM_EGPIO_APPS      (1u << 12)
#define FP_TLMM_IN_BIT          (1u << 0)
#define FP_TLMM_OUT_BIT         (1u << 1)

#define FP_HR_TCS_OFF           0xD00u
#define FP_HR_TCS_STRIDE        0x2A0u
#define FP_HR_ACTIVE_N          3u
#define FP_HR_DRV               2u
#define FP_HR_WRITE_ACK         (8u | (1u << 8) | (1u << 16))
#define FP_HR_DB_MAGIC          0x0C0330DBu
#define FP_HR_DB_ENTRY          24u

typedef struct {
    ULONG Wait;
    ULONG Control;
    ULONG Status;
    ULONG Enable;
    ULONG MsgId;
    ULONG Addr;
    ULONG Data;
    ULONG CmdStatus;
    ULONG CmdStride;
} FP_HR_LAYOUT;

static const FP_HR_LAYOUT gHrV2 = { 0x10u, 0x14u, 0x18u, 0x1Cu, 0x30u, 0x34u, 0x38u, 0x3Cu, 20u };
static const FP_HR_LAYOUT gHrV3 = { 0x20u, 0x24u, 0x28u, 0x2Cu, 0x34u, 0x38u, 0x3Cu, 0x40u, 24u };
static const UCHAR  gHrSBase[2] = { 8u, 16u };
static const USHORT gHrHBase[2] = { 136u, 144u };

static __forceinline ULONG RegRd(PUCHAR Base, ULONG Off) {
    return READ_REGISTER_ULONG((volatile ULONG *)(Base + Off));
}

static __forceinline VOID RegWr(PUCHAR Base, ULONG Off, ULONG Val) {
    WRITE_REGISTER_ULONG((volatile ULONG *)(Base + Off), Val);
    KeMemoryBarrier();
}

static PUCHAR MapIo(ULONGLONG Phys, SIZE_T Bytes) {
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)Phys;
    return (PUCHAR)MmMapIoSpaceEx(pa, Bytes, PAGE_READWRITE | PAGE_NOCACHE);
}

static VOID SleepMs(ULONG Ms) {
    if (Ms == 0u) return;
    if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
        LARGE_INTEGER delay;
        delay.QuadPart = -(LONGLONG)Ms * 10000LL;
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
    } else {
        KeStallExecutionProcessor(Ms * 1000u);
    }
}

static ULONG ClaimAppsEgpio(ULONG OrigCtl, ULONG NewLow10) {
    ULONG keep = OrigCtl & ~0x3FFu;
    if (OrigCtl & FP_TLMM_EGPIO_PRES) {
        keep |= FP_TLMM_EGPIO_APPS;
    }
    return keep | (NewLow10 & 0x3FFu);
}

static NTSTATUS HrSync(DADA_FP_HW_CTX *Hw, ULONG Off, ULONG Value) {
    RegWr(Hw->Rsc, Off, Value);
    for (ULONG i = 0; i < 20u; i++) {
        if (RegRd(Hw->Rsc, Off) == Value) {
            return STATUS_SUCCESS;
        }
        KeStallExecutionProcessor(1000u);
    }
    return STATUS_IO_DEVICE_ERROR;
}

static USHORT HrDb16(const DADA_FP_HW_CTX *Hw, ULONG Off) {
    return (USHORT)(RegRd(Hw->CmdDb, Off & ~3u) >> (8u * (Off & 3u)));
}

static BOOLEAN HrWalk(
    const DADA_FP_HW_CTX *Hw,
    const ULONG Key[2],
    ULONG SBase,
    ULONG HBase,
    ULONG *AddressOut)
{
    ULONG matches = 0u;
    BOOLEAN have_addr = FALSE;

    for (ULONG i = 0; i < 8u; i++) {
        ULONG sh = SBase + 16u * i;
        if (HrDb16(Hw, sh) == 0u) {
            break;
        }
        ULONG entries = HBase + HrDb16(Hw, sh + 2u);
        ULONG count = HrDb16(Hw, sh + 6u);
        if ((entries & 3u) != 0u || entries + count * FP_HR_DB_ENTRY > FP_CMD_DB_SIZE) {
            continue;
        }
        for (ULONG j = 0; j < count; j++) {
            ULONG e = entries + FP_HR_DB_ENTRY * j;
            if (RegRd(Hw->CmdDb, e) != Key[0] || RegRd(Hw->CmdDb, e + 4u) != Key[1]) {
                continue;
            }
            ULONG addr = RegRd(Hw->CmdDb, e + 16u);
            matches++;
            if ((addr & 0xFu) == 0u && !have_addr) {
                *AddressOut = addr;
                have_addr = TRUE;
            }
            if (!have_addr) {
                *AddressOut = addr;
            }
        }
    }
    return matches != 0u;
}

static NTSTATUS HrFind(DADA_FP_HW_CTX *Hw, const CHAR *Res, ULONG *AddressOut) {
    ULONG key[2] = { 0u, 0u };
    for (ULONG i = 0; i < 8u && Res[i] != '\0'; i++) {
        key[i / 4u] |= (ULONG)(UCHAR)Res[i] << (8u * (i % 4u));
    }

    if (Hw->SBase != 0u) {
        if (HrWalk(Hw, key, Hw->SBase, Hw->HBase, AddressOut)) {
            return STATUS_SUCCESS;
        }
    }

    for (ULONG s = 0; s < 2u; s++) {
        for (ULONG b = 0; b < 2u; b++) {
            if (HrWalk(Hw, key, gHrSBase[s], gHrHBase[b], AddressOut)) {
                Hw->SBase = gHrSBase[s];
                Hw->HBase = gHrHBase[b];
                return STATUS_SUCCESS;
            }
        }
    }
    return STATUS_NOT_FOUND;
}

static NTSTATUS HrInit(DADA_FP_HW_CTX *Hw) {
    if (Hw->RpmhInit) return STATUS_SUCCESS;
    if (!Hw->Rsc || !Hw->CmdDb) return STATUS_DEVICE_NOT_READY;

    ULONG id = RegRd(Hw->Rsc, 0x00u);
    ULONG cfg = RegRd(Hw->Rsc, 0x0Cu);
    Hw->RpmhMajor = (id >> 16) & 0xFFu;

    ULONG n_tcs = (cfg >> (6u * FP_HR_DRV)) & 0x3Fu;
    ULONG n_cpt = (cfg >> 27) & 0x1Fu;
    if (!(Hw->RpmhMajor == 3u || Hw->RpmhMajor == 2u) ||
        n_tcs < FP_HR_ACTIVE_N || n_tcs > 16u ||
        n_cpt < 3u || n_cpt > 16u) {
        return STATUS_REVISION_MISMATCH;
    }

    if (RegRd(Hw->CmdDb, 4u) != FP_HR_DB_MAGIC) {
        return STATUS_NOT_FOUND;
    }

    Hw->RpmhInit = TRUE;
    return STATUS_SUCCESS;
}

static NTSTATUS HrVoteLdoLocked(
    DADA_FP_HW_CTX *Hw,
    const CHAR *ResourceName,
    ULONG MilliVolts,
    BOOLEAN Enable)
{
    const FP_HR_LAYOUT *L = (Hw->RpmhMajor >= 3u) ? &gHrV3 : &gHrV2;
    ULONG address = 0u;
    NTSTATUS st = HrFind(Hw, ResourceName, &address);
    if (!NT_SUCCESS(st)) {
        return st;
    }

    ULONG irq_en = RegRd(Hw->Rsc, FP_HR_TCS_OFF + 0u);
    ULONG irq_st = RegRd(Hw->Rsc, FP_HR_TCS_OFF + 4u);
    if (irq_en == MAXULONG || irq_st == MAXULONG) {
        return STATUS_IO_DEVICE_ERROR;
    }

    ULONG chosen = 0xFFFFFFFFu;
    for (ULONG pass = 0; pass < 2u && chosen == 0xFFFFFFFFu; pass++) {
        for (ULONG t = 0; t < FP_HR_ACTIVE_N; t++) {
            ULONG b = FP_HR_TCS_OFF + t * FP_HR_TCS_STRIDE;
            ULONG t_st = RegRd(Hw->Rsc, b + L->Status);
            ULONG t_ctl = RegRd(Hw->Rsc, b + L->Control);
            ULONG t_en = RegRd(Hw->Rsc, b + L->Enable);
            ULONG t_wt = RegRd(Hw->Rsc, b + L->Wait);
            if (t_st == MAXULONG) continue;
            if (t_ctl != 0u || t_en != 0u || t_wt != 0u || (irq_st & (1u << t)) != 0u) continue;
            if (pass == 0u && (t_st == 0u || t_st == 0xFFFFFFFFu)) continue;
            chosen = t;
            break;
        }
    }
    if (chosen == 0xFFFFFFFFu) {
        return STATUS_DEVICE_BUSY;
    }

    ULONG base = FP_HR_TCS_OFF + chosen * FP_HR_TCS_STRIDE;
    ULONG bit = 1u << chosen;
    BOOLEAN done = FALSE;
    BOOLEAN triggered = FALSE;
    BOOLEAN cleanup_ok = TRUE;

    if (!NT_SUCCESS(HrSync(Hw, FP_HR_TCS_OFF + 0u, irq_en & ~bit))) {
        st = STATUS_IO_DEVICE_ERROR;
        goto cleanup;
    }

    ULONG offsets[3] = { 0u, 8u, 4u };
    ULONG values[3] = {
        Enable ? MilliVolts : 0u,
        7u, /* HPM */
        Enable ? 1u : 0u
    };

    for (ULONG c = 0; c < 3u; c++) {
        ULONG cmd = base + c * L->CmdStride;
        if (!NT_SUCCESS(HrSync(Hw, cmd + L->MsgId, FP_HR_WRITE_ACK)) ||
            !NT_SUCCESS(HrSync(Hw, cmd + L->Addr, address + offsets[c])) ||
            !NT_SUCCESS(HrSync(Hw, cmd + L->Data, values[c]))) {
            st = STATUS_IO_DEVICE_ERROR;
            goto cleanup;
        }
    }

    if (!NT_SUCCESS(HrSync(Hw, base + L->Wait, 7u)) ||
        !NT_SUCCESS(HrSync(Hw, base + L->Enable, 7u)) ||
        !NT_SUCCESS(HrSync(Hw, base + L->Control, 0u)) ||
        !NT_SUCCESS(HrSync(Hw, base + L->Control, 1u << 16))) {
        st = STATUS_IO_DEVICE_ERROR;
        goto cleanup;
    }

    for (ULONG c = 0; c < 3u; c++) {
        ULONG cs = RegRd(Hw->Rsc, base + L->CmdStatus + c * L->CmdStride);
        if (cs == MAXULONG || (cs & 0x10100u) != 0u) {
            st = STATUS_IO_DEVICE_ERROR;
            goto cleanup;
        }
    }

    triggered = TRUE;
    ULONGLONG deadline = KeQueryInterruptTime() + 1000000ULL;
    RegWr(Hw->Rsc, base + L->Control, (1u << 16) | (1u << 24));

    for (ULONG t = 0; t < 40u && !done; t++) {
        BOOLEAN all_ok = TRUE;
        KeStallExecutionProcessor(1000u);
        for (ULONG c = 0; c < 3u; c++) {
            ULONG cs = RegRd(Hw->Rsc, base + L->CmdStatus + c * L->CmdStride);
            if (cs == 0xFFFFFFFFu || (cs & 0x10100u) != 0x10100u) {
                all_ok = FALSE;
            }
        }
        ULONG rsc_st = RegRd(Hw->Rsc, base + L->Status);
        done = all_ok && rsc_st != 0u && rsc_st != MAXULONG;
        if (KeQueryInterruptTime() >= deadline) break;
    }
    st = done ? STATUS_SUCCESS : STATUS_IO_TIMEOUT;

cleanup:
    cleanup_ok = NT_SUCCESS(HrSync(Hw, base + L->Control, 1u << 16)) && cleanup_ok;
    cleanup_ok = NT_SUCCESS(HrSync(Hw, base + L->Control, 0u)) && cleanup_ok;
    if (!triggered || done) {
        cleanup_ok = NT_SUCCESS(HrSync(Hw, base + L->Enable, 0u)) && cleanup_ok;
        cleanup_ok = NT_SUCCESS(HrSync(Hw, base + L->Wait, 0u)) && cleanup_ok;
        if (done) {
            RegWr(Hw->Rsc, FP_HR_TCS_OFF + 8u, bit);
            ULONG wait_i;
            for (wait_i = 0; wait_i < 20u; wait_i++) {
                ULONG irq_after = RegRd(Hw->Rsc, FP_HR_TCS_OFF + 4u);
                if (irq_after != MAXULONG && (irq_after & bit) == 0u) break;
                KeStallExecutionProcessor(1000u);
            }
            cleanup_ok = (wait_i < 20u) && cleanup_ok;
        }
        if (cleanup_ok) {
            cleanup_ok = NT_SUCCESS(HrSync(Hw, FP_HR_TCS_OFF + 0u, irq_en)) && cleanup_ok;
        }
    }
    if (!NT_SUCCESS(st) || !cleanup_ok) {
        Hw->RpmhFaulted = TRUE;
    }
    if (NT_SUCCESS(st) && cleanup_ok) return STATUS_SUCCESS;
    return NT_SUCCESS(st) ? STATUS_IO_DEVICE_ERROR : st;
}

NTSTATUS FpRpmhVoteLdo(
    DADA_FP_HW_CTX *Hw,
    const CHAR *ResourceName,
    ULONG MilliVolts,
    BOOLEAN Enable)
{
    if (!Hw || !ResourceName || ResourceName[0] == '\0') {
        return STATUS_INVALID_PARAMETER;
    }
    if (!Hw->Mapped) return STATUS_DEVICE_NOT_READY;
    if (Hw->RpmhFaulted) return STATUS_INVALID_DEVICE_STATE;

    PLATFORM_LOCK_GUARD guard;
    RtlZeroMemory(&guard, sizeof(guard));
    NTSTATUS st = PlatformLockAcquire(&guard, FALSE);
    if (!NT_SUCCESS(st)) {
        return st;
    }

    __try {
        st = HrInit(Hw);
        if (NT_SUCCESS(st)) {
            st = HrVoteLdoLocked(Hw, ResourceName, MilliVolts, Enable);
        }
    } __finally {
        NTSTATUS rel = PlatformLockRelease(&guard);
        if (NT_SUCCESS(st) && !NT_SUCCESS(rel)) {
            st = rel;
        }
    }
    return st;
}

static VOID EnsurePinsSaved(DADA_FP_HW_CTX *Hw) {
    if (Hw->PinsSaved || !Hw->Mapped) return;
    Hw->SavedCtl76 = RegRd(Hw->Pin76, FP_TLMM_CTL_OFF);
    Hw->SavedIo76 = RegRd(Hw->Pin76, FP_TLMM_IO_OFF);
    Hw->SavedCtl85 = RegRd(Hw->Pin85, FP_TLMM_CTL_OFF);
    Hw->SavedIo85 = RegRd(Hw->Pin85, FP_TLMM_IO_OFF);
    Hw->SavedCtl111 = RegRd(Hw->Pin111, FP_TLMM_CTL_OFF);
    Hw->SavedIo111 = RegRd(Hw->Pin111, FP_TLMM_IO_OFF);
    Hw->PinsSaved = TRUE;
}

static VOID DrivePinOut(PUCHAR PinPage, ULONG SavedCtl, BOOLEAN High, ULONG PullBits) {
    ULONG io = RegRd(PinPage, FP_TLMM_IO_OFF);
    if (io != MAXULONG) {
        RegWr(PinPage, FP_TLMM_IO_OFF, High ? (io | FP_TLMM_OUT_BIT) : (io & ~FP_TLMM_OUT_BIT));
    }
    RegWr(PinPage, FP_TLMM_CTL_OFF,
          ClaimAppsEgpio(SavedCtl, FP_TLMM_FUNC_GPIO | FP_TLMM_DRV_2MA | FP_TLMM_OE_BIT | PullBits));
}

NTSTATUS FpHwMap(DADA_FP_HW_CTX *Hw) {
    if (!Hw) return STATUS_INVALID_PARAMETER;
    if (Hw->Mapped) return STATUS_SUCCESS;

    Hw->Rsc = MapIo(FP_RSC_PHYS, FP_RSC_SIZE);
    Hw->CmdDb = MapIo(FP_CMD_DB_PHYS, FP_CMD_DB_SIZE);
    Hw->Pin76 = MapIo(FP_GPIO76_PHYS, FP_GPIO_PAGE_SIZE);
    Hw->Pin85 = MapIo(FP_GPIO85_PHYS, FP_GPIO_PAGE_SIZE);
    Hw->Pin111 = MapIo(FP_GPIO111_PHYS, FP_GPIO_PAGE_SIZE);
    if (!Hw->Rsc || !Hw->CmdDb || !Hw->Pin76 || !Hw->Pin85 || !Hw->Pin111) {
        FpHwUnmap(Hw);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    Hw->Mapped = TRUE;
    return STATUS_SUCCESS;
}

VOID FpHwUnmap(DADA_FP_HW_CTX *Hw) {
    if (!Hw) return;
    if (Hw->PinsSaved && Hw->PoweredOn) {
        LONG dummy = 0;
        (VOID)FpHwPowerOff(Hw, &dummy);
    }
    if (Hw->Pin111) { MmUnmapIoSpace(Hw->Pin111, FP_GPIO_PAGE_SIZE); Hw->Pin111 = NULL; }
    if (Hw->Pin85)  { MmUnmapIoSpace(Hw->Pin85, FP_GPIO_PAGE_SIZE);  Hw->Pin85 = NULL; }
    if (Hw->Pin76)  { MmUnmapIoSpace(Hw->Pin76, FP_GPIO_PAGE_SIZE);  Hw->Pin76 = NULL; }
    if (Hw->CmdDb)  { MmUnmapIoSpace(Hw->CmdDb, FP_CMD_DB_SIZE);     Hw->CmdDb = NULL; }
    if (Hw->Rsc)    { MmUnmapIoSpace(Hw->Rsc, FP_RSC_SIZE);          Hw->Rsc = NULL; }
    Hw->Mapped = FALSE;
    Hw->RpmhInit = FALSE;
}

NTSTATUS FpHwPowerOn(DADA_FP_HW_CTX *Hw, LONG *Ldob9StatusOut) {
    if (!Hw || !Hw->Mapped) return STATUS_DEVICE_NOT_READY;
    EnsurePinsSaved(Hw);

    /* 1. Enable PM8550 ldob9 @ 3300 mV -> delay >= 10 ms */
    NTSTATUS ldo_st = FpRpmhVoteLdo(Hw, "ldob9", 3300u, TRUE);
    if (Ldob9StatusOut) *Ldob9StatusOut = (LONG)ldo_st;
    if (!NT_SUCCESS(ldo_st)) {
        return ldo_st;
    }
    SleepMs(10u);

    /* 2. Configure GPIO 76 as output LOW -> delay 10 ms */
    DrivePinOut(Hw->Pin76, Hw->SavedCtl76, FALSE, FP_TLMM_PULL_NONE);
    SleepMs(10u);

    /* 3. Drive GPIO 76 HIGH (1.8 V rail on) */
    DrivePinOut(Hw->Pin76, Hw->SavedCtl76, TRUE, FP_TLMM_PULL_NONE);

    /* 4. Configure GPIO 111 as output LOW (idle intr2 state) */
    DrivePinOut(Hw->Pin111, Hw->SavedCtl111, FALSE, FP_TLMM_PULL_NONE);

    /* 5. Configure GPIO 85 as input, pull-down, 2 mA */
    RegWr(Hw->Pin85, FP_TLMM_CTL_OFF,
          ClaimAppsEgpio(Hw->SavedCtl85, FP_TLMM_FUNC_GPIO | FP_TLMM_DRV_2MA | FP_TLMM_PULL_DOWN));

    Hw->PoweredOn = TRUE;
    return STATUS_SUCCESS;
}

NTSTATUS FpHwPowerOff(DADA_FP_HW_CTX *Hw, LONG *Ldob9StatusOut) {
    if (!Hw || !Hw->Mapped) return STATUS_DEVICE_NOT_READY;
    if (!Hw->PinsSaved) {
        if (Ldob9StatusOut) *Ldob9StatusOut = (LONG)STATUS_SUCCESS;
        Hw->PoweredOn = FALSE;
        return STATUS_SUCCESS;
    }

    /* 1. Drive GPIO 111 LOW and GPIO 76 LOW */
    DrivePinOut(Hw->Pin111, Hw->SavedCtl111, FALSE, FP_TLMM_PULL_NONE);
    DrivePinOut(Hw->Pin76, Hw->SavedCtl76, FALSE, FP_TLMM_PULL_NONE);

    /* 2. Disable ldob9 */
    NTSTATUS ldo_st = FpRpmhVoteLdo(Hw, "ldob9", 0u, FALSE);
    if (Ldob9StatusOut) *Ldob9StatusOut = (LONG)ldo_st;
    Hw->PoweredOn = FALSE;
    return ldo_st;
}

NTSTATUS FpHwPowerCycle(DADA_FP_HW_CTX *Hw, LONG *Ldob9StatusOut) {
    NTSTATUS st = FpHwPowerOff(Hw, Ldob9StatusOut);
    if (!NT_SUCCESS(st)) return st;
    SleepMs(10u);
    return FpHwPowerOn(Hw, Ldob9StatusOut);
}

NTSTATUS FpHwResetPulse(DADA_FP_HW_CTX *Hw) {
    if (!Hw || !Hw->Mapped) return STATUS_DEVICE_NOT_READY;
    EnsurePinsSaved(Hw);

    /* Pulse GPIO 111 HIGH >= 10 ms -> LOW (idle) >= 10 ms */
    DrivePinOut(Hw->Pin111, Hw->SavedCtl111, TRUE, FP_TLMM_PULL_NONE);
    SleepMs(10u);
    DrivePinOut(Hw->Pin111, Hw->SavedCtl111, FALSE, FP_TLMM_PULL_NONE);
    SleepMs(10u);
    return STATUS_SUCCESS;
}

NTSTATUS FpHwSetIntr2(DADA_FP_HW_CTX *Hw, BOOLEAN High) {
    if (!Hw || !Hw->Mapped) return STATUS_DEVICE_NOT_READY;
    EnsurePinsSaved(Hw);
    DrivePinOut(Hw->Pin111, Hw->SavedCtl111, High, FP_TLMM_PULL_NONE);
    return STATUS_SUCCESS;
}

VOID FpHwReadPins(
    const DADA_FP_HW_CTX *Hw,
    ULONG *Gpio76Out,
    ULONG *Gpio111Out,
    ULONG *Gpio85In,
    ULONG *Gpio85IntrStatus)
{
    if (Gpio76Out) *Gpio76Out = 0u;
    if (Gpio111Out) *Gpio111Out = 0u;
    if (Gpio85In) *Gpio85In = 0u;
    if (Gpio85IntrStatus) *Gpio85IntrStatus = 0u;
    if (!Hw || !Hw->Mapped) return;

    if (Gpio76Out) {
        ULONG v = RegRd(Hw->Pin76, FP_TLMM_IO_OFF);
        *Gpio76Out = (v != MAXULONG && (v & FP_TLMM_OUT_BIT) != 0u) ? 1u : 0u;
    }
    if (Gpio111Out) {
        ULONG v = RegRd(Hw->Pin111, FP_TLMM_IO_OFF);
        *Gpio111Out = (v != MAXULONG && (v & FP_TLMM_OUT_BIT) != 0u) ? 1u : 0u;
    }
    if (Gpio85In) {
        ULONG v = RegRd(Hw->Pin85, FP_TLMM_IO_OFF);
        *Gpio85In = (v != MAXULONG && (v & FP_TLMM_IN_BIT) != 0u) ? 1u : 0u;
    }
    if (Gpio85IntrStatus) {
        ULONG v = RegRd(Hw->Pin85, FP_TLMM_INTR_ST_OFF);
        *Gpio85IntrStatus = (v != MAXULONG) ? v : 0u;
    }
}

/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Xiaomi 15 (dada) Full Type-C, Wired Buck, Fast Charging (PD/PPS+SC8585),
 * and Wireless Charging (NU1652) KMDF Controller Driver (ROOT\DADAPOWER). */
#include <ntddk.h>
#include <wdf.h>
#include "abi.h"
#include "i2c_gpio.h"
#include "spmi_v7.h"
#include "pmic_client.h"
#include "buck_policy.h"
#include "usb_typec.h"
#include "sc8585.h"
#include "fastchg.h"
#include "nu1652.h"
#include "dp_wcd939x.h"
#include "dp_phy_ctrl.h"

#define TLMM_BASE_PHYS       0x0F100000ULL
#define TLMM_PIN_PHYS(n)     (TLMM_BASE_PHYS + ((ULONGLONG)(n) * 0x1000ULL))
#define QUP1_SE3_PHYS        0x00A8C000ULL
#define QUP1_SE5_PHYS        0x00A94000ULL
#define QUP2_SE3_PHYS        0x0088C000ULL
#define DWC3_BASE_PHYS       0x0A600000ULL
#define DWC3_MAP_SIZE        0x00010000u

#define TLMM_OE              (1u << 9)
#define TLMM_FUNC_MASK       (15u << 2)
#define TLMM_OUT             2u

typedef struct {
    WDFWAITLOCK Lock;
    WDFWAITLOCK McaIoLock;
    KSPIN_LOCK StatusLock;
    KEVENT WakeEvent;
    KEVENT StopEvent;
    KEVENT McaDoneEvent;
    volatile LONG McaPending;
    volatile LONG McaSeq;
    volatile LONG McaDoneSeq;
    DADA_POWER_MCA_REQ McaReq;
    DADA_POWER_MCA_REP McaRep;
    volatile LONG Stopping;
    PETHREAD WorkerThread;

    DP_SPMI_CTX Spmi;
    BOOLEAN SpmiOk;
    DP_I2C_BUS I2c3;
    DP_I2C_BUS I2c5;
    DP_I2C_BUS I2c11;
    PUCHAR Gpio57, Gpio68, Gpio69, Gpio94, Gpio110, Gpio152, Gpio196;
    PUCHAR Dwc3;
    DP_HW_CTX DpHw;

    DP_PMIC_CLIENT Pmic;
    DP_TYPEC_HW Typec;
    DP_BUCK_STATE BuckState;
    DP_BUCK_TARGET LastApplied;
    BOOLEAN HasApplied;
    ULONG ApplyRefreshCounter;

    DP_FASTCHG_CTX FastChg;
    DP_SC8585_TELEM CpTelem;
    ULONG CpReadFailCount;
    BOOLEAN CpPrepared;
    BOOLEAN CpNeedsStop;       /* Local preparation/enable may have reached hardware. */
    BOOLEAN CpStopPending;     /* Retained until local I2C shutdown succeeds. */

    DP_NU1652_TELEM WlsTelem;
    BOOLEAN WlsFodApplied;
    BOOLEAN WlsWpcGateEn;
    dp_i32 WlsAppliedIclMa;

    volatile LONG AutoBuckEnabled;
    volatile LONG ManualSuspend;
    volatile LONG ForceResync;
    volatile LONG ForcedOrient;     /* 0=auto, 1=CC1, 2=CC2 */
    volatile LONG ManualOtgCmd;     /* 0=none, 1=off, 2=on */
    volatile LONG FastChgEnabled;   /* 1=enabled (PD 9V + guarded 2:1 PPS SC8585 CP) */
    volatile LONG WlsEnabled;       /* 1=enabled (NU1652 Qi wireless) */

    BOOLEAN Sc8585Present;
    BOOLEAN Sc8585OvpGateEn;
    BOOLEAN LastUsbOnline;
    BOOLEAN SyncDone;
    BOOLEAN PanEnSent;
    BOOLEAN UcsiInitDone;
    BOOLEAN PdPropsDetected;
    BOOLEAN PdPropsUnshifted;
    ULONG SyncErrors;
    ULONG AsyncRxCount;
    ULONG LastNotifyType;
    LONG LastNotifyVal;
    ULONG BoostNotifyCount;
    ULONG BuckApplyCount;
    ULONG BuckWriteErrors;
    ULONG DirtyFromNotify;
    ULONG UcsiDirty;

    ULONG PanNotifyCount;
    ULONG PanNeedAck;
    ULONG PanAckPort;
    dp_u32 PanOrient;
    dp_u32 PanMuxCtrl;
    dp_u32 PanSvid;
    dp_u32 PanPin;
    dp_u32 PanHpdState;
    dp_u32 PanHpdIrq;
    BOOLEAN PanHpdKnown;
    BOOLEAN UcsiValid;
    DP_UCSI_CONN_STATUS UcsiSt;

    DADA_POWER_STATUS_REP Snapshot;
} DP_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DP_CONTEXT, DpContext)

DRIVER_INITIALIZE DriverEntry;
DRIVER_INITIALIZE DadaPowerEntry;
DRIVER_INITIALIZE FxDriverEntry;
void __security_init_cookie(void);

__declspec(safebuffers) NTSTATUS DadaPowerEntry(PDRIVER_OBJECT driver, PUNICODE_STRING path) {
    __security_init_cookie();
    return FxDriverEntry(driver, path);
}

static const DP_PD_PROP_MAP kPdMapShifted = {
    DP_PROP_PD_DATA_ROLE,
    DP_PROP_PD_CURRENT_STATE,
    DP_PROP_PD_PDOS,
    DP_PROP_PD_PPS_MAX_CUR,
    DP_PROP_PD_TYPEC_MODE,
    DP_PROP_PD_TYPEC_CC_ORIENT,
    DP_PROP_PD_SELECT_PPS_PDO,
    DP_PROP_PD_FIXED_PD_VOLT,
    DP_PROP_PD_PPS_STATUS,
    DP_PROP_PD_PPS_MAX_POWER,
    DP_PROP_PD_OTG_PLUGIN,
    DP_PROP_PD_SNK_SRC_MODE,
    DP_PROP_PD_CC_STATUS
};

static const DP_PD_PROP_MAP kPdMapUnshifted = {
    DP_PROP_PD_DATA_ROLE_U,
    DP_PROP_PD_CURRENT_STATE_U,
    DP_PROP_PD_PDOS_U,
    DP_PROP_PD_PPS_MAX_CUR_U,
    DP_PROP_PD_TYPEC_MODE_U,
    DP_PROP_PD_TYPEC_CC_ORIENT_U,
    DP_PROP_PD_SELECT_PPS_PDO_U,
    DP_PROP_PD_FIXED_PD_VOLT_U,
    DP_PROP_PD_PPS_STATUS_U,
    DP_PROP_PD_PPS_MAX_POWER_U,
    DP_PROP_PD_OTG_PLUGIN_U,
    DP_PROP_PD_SNK_SRC_MODE_U,
    DP_PROP_PD_CC_STATUS_U
};

static const DP_PD_PROP_MAP *get_pd_map(const DP_CONTEXT *c) {
    return c->PdPropsUnshifted ? &kPdMapUnshifted : &kPdMapShifted;
}

static BOOLEAN parse_pdo_buf(const dp_u8 pdo_raw[DADA_PD_MAX_PDOS * 12u], DADA_PD_PDO out[DADA_PD_MAX_PDOS]) {
    DADA_PD_PDO tmp[DADA_PD_MAX_PDOS];
    BOOLEAN any_valid = FALSE;
    RtlZeroMemory(tmp, sizeof(tmp));
    for (unsigned i = 0; i < DADA_PD_MAX_PDOS; i++) {
        const dp_u8 *p = pdo_raw + i * 12u;
        dp_i32 mn = (dp_i32)((dp_u32)p[0] | ((dp_u32)p[1] << 8) | ((dp_u32)p[2] << 16) | ((dp_u32)p[3] << 24));
        dp_i32 mx = (dp_i32)((dp_u32)p[4] | ((dp_u32)p[5] << 8) | ((dp_u32)p[6] << 16) | ((dp_u32)p[7] << 24));
        dp_i32 ma = (dp_i32)((dp_u32)p[8] | ((dp_u32)p[9] << 8) | ((dp_u32)p[10] << 16) | ((dp_u32)p[11] << 24));
        tmp[i].MinVoltMv = mn;
        tmp[i].MaxVoltMv = mx;
        tmp[i].MaxCurrMa = ma;
        if (mx >= 5000 && mx <= 28000 && ma >= 500 && ma <= 10000 && mn >= 0 && mn <= mx) {
            any_valid = TRUE;
        }
    }
    if (any_valid) {
        RtlCopyMemory(out, tmp, sizeof(tmp));
    }
    return any_valid;
}

static PUCHAR map_io(ULONGLONG phys, SIZE_T bytes, BOOLEAN ro) {
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)phys;
    return (PUCHAR)MmMapIoSpaceEx(pa, bytes, (ro ? PAGE_READONLY : PAGE_READWRITE) | PAGE_NOCACHE);
}

static void unmap_io(PUCHAR *p, SIZE_T bytes) {
    if (*p) { MmUnmapIoSpace(*p, bytes); *p = NULL; }
}

static void read_gpio_pair(PUCHAR base, dp_u32 *ctl, dp_u32 *io) {
    if (!base) { *ctl = 0xffffffffu; *io = 0xffffffffu; return; }
    *ctl = READ_REGISTER_ULONG((volatile ULONG *)(base + 0u));
    *io  = READ_REGISTER_ULONG((volatile ULONG *)(base + 4u));
}

static BOOLEAN read_gpio_in(PUCHAR base) {
    if (!base) return FALSE;
    return (READ_REGISTER_ULONG((volatile ULONG *)(base + 4u)) & 1u) != 0u;
}

static void set_gpio_out(PUCHAR base, BOOLEAN high) {
    if (!base) return;
    dp_u32 ctl = READ_REGISTER_ULONG((volatile ULONG *)(base + 0u));
    dp_u32 io  = READ_REGISTER_ULONG((volatile ULONG *)(base + 4u));
    ctl = (ctl & ~TLMM_FUNC_MASK) | TLMM_OE;
    if (high) io |= TLMM_OUT;
    else io &= ~TLMM_OUT;
    WRITE_REGISTER_ULONG((volatile ULONG *)(base + 4u), io);
    WRITE_REGISTER_ULONG((volatile ULONG *)(base + 0u), ctl);
    KeMemoryBarrier();
}

static void sleep_ms(ULONG ms) {
    LARGE_INTEGER d;
    d.QuadPart = -(LONGLONG)ms * 10000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &d);
}

static void wake_sc8585_nlpm(DP_CONTEXT *c) {
    if (!c->Gpio110) return;
    set_gpio_out(c->Gpio110, TRUE);
    sleep_ms(400u);
}

static BOOLEAN sc8585_probe_locked(DP_CONTEXT *c) {
    dp_u8 id = 0u;
    for (unsigned attempt = 0; attempt < 3u; attempt++) {
        if (DpSc8585Detect(&c->I2c5, &id)) {
            dp_u8 reg0f = 0u;
            if (DpI2cReadReg8(&c->I2c5, SC8585_I2C_ADDR, 0x0fu, &reg0f, 1u) == DP_I2C_OK) {
                c->Sc8585OvpGateEn = (reg0f & 0x80u) != 0u;
                c->WlsWpcGateEn    = (reg0f & 0x40u) != 0u;
            }
            c->Sc8585Present = TRUE;
            return TRUE;
        }
        sleep_ms(10u);
    }
    return FALSE;
}

static BOOLEAN sc8585_set_ovpgate(DP_CONTEXT *c, BOOLEAN enable) {
    WdfWaitLockAcquire(c->Lock, NULL);
    if (!c->Sc8585Present) (void)sc8585_probe_locked(c);
    BOOLEAN ok = FALSE;
    if (c->Sc8585Present) {
        ok = DpSc8585SetOvpGate(&c->I2c5, enable);
        if (ok) c->Sc8585OvpGateEn = enable;
    }
    WdfWaitLockRelease(c->Lock);
    return ok;
}

static BOOLEAN sc8585_set_wpcgate(DP_CONTEXT *c, BOOLEAN enable) {
    WdfWaitLockAcquire(c->Lock, NULL);
    if (!c->Sc8585Present) (void)sc8585_probe_locked(c);
    BOOLEAN ok = FALSE;
    if (c->Sc8585Present) {
        ok = DpSc8585SetWpcGate(&c->I2c5, enable);
        if (ok) c->WlsWpcGateEn = enable;
    }
    WdfWaitLockRelease(c->Lock);
    return ok;
}

static BOOLEAN sc8585_stop_cp(DP_CONTEXT *c) {
    if (!c->CpStopPending) return TRUE;
    c->CpPrepared = FALSE;
    if (!c->Sc8585Present || !c->I2c5.SdaBase || !c->I2c5.SclBase) return FALSE;

    WdfWaitLockAcquire(c->Lock, NULL);
    BOOLEAN ok = DpSc8585EnableCharge(&c->I2c5, FALSE);
    WdfWaitLockRelease(c->Lock);
    if (ok) {
        c->CpStopPending = FALSE;
        c->CpNeedsStop = FALSE;
        c->CpTelem.Switching = 0u;
    }
    return ok;
}

static VOID sc8585_shutdown_cp(DP_CONTEXT *c) {
    if (!c->Sc8585Present && !c->CpNeedsStop && !c->CpStopPending) return;
    c->CpStopPending = TRUE;
    /* Bounded local-only retries while I2C5 is still mapped. If all fail, leave
     * the latch and hardware watchdog intact; a later D0 entry retries first. */
    for (unsigned attempt = 0; attempt < 3u; attempt++) {
        if (sc8585_stop_cp(c)) break;
        if (attempt < 2u) sleep_ms(10u);
    }
}

static VOID on_pmic_notify(void *ctx, dp_u32 owner, dp_u32 notify_type, const dp_u8 *data, dp_u32 len) {
    DP_CONTEXT *c = (DP_CONTEXT *)ctx;
    c->AsyncRxCount++;

    if (owner == DP_OWNER_USBC_PAN && (notify_type & 0xFFu) == DP_USBC_NOTIFY_IND && data && len >= 8u) {
        dp_u32 svid = (notify_type >> 16) & 0xFFFFu;
        if (svid == 0u) svid = (dp_u32)data[6] | ((dp_u32)data[7] << 8);
        KIRQL irql;
        KeAcquireSpinLock(&c->StatusLock, &irql);
        c->PanNotifyCount++;
        c->PanAckPort = data[0];
        c->PanOrient  = data[1]; /* 0=CC1(NORMAL), 1=CC2(REVERSE), 2=NONE */
        c->PanMuxCtrl = data[2]; /* 0=NONE, 1=USB3, 2=DP4LN, 3=USB3_DP */
        c->PanSvid    = svid;
        if (svid == 0xFF01u && (data[2] & 0x02u) != 0u && len >= 9u) {
            c->PanPin      = data[8] & 0x3Fu;
            c->PanHpdState = (data[8] >> 6) & 1u;
            c->PanHpdIrq   = (data[8] >> 7) & 1u;
            c->PanHpdKnown = TRUE;
        } else {
            /* Detached (orient=2/mux=0), USB-only (mux=1), or non-DP SVID: HPD is definitely LOW! */
            c->PanPin      = 0u;
            c->PanHpdState = 0u;
            c->PanHpdIrq   = 0u;
            c->PanHpdKnown = TRUE;
        }
        KeReleaseSpinLock(&c->StatusLock, irql);
        c->PanNeedAck = 1u;
        c->DirtyFromNotify = 1u;
        c->UcsiDirty = 1u;
        return;
    }

    if (owner == DP_OWNER_USBC) {
        c->UcsiDirty = 1u;
        c->DirtyFromNotify = 1u;
        return;
    }

    if (owner != DADA_MCA_OWNER) return;

    dp_i32 val = 0;
    if (data && len >= 4u) {
        val = (dp_i32)((dp_u32)data[0] | ((dp_u32)data[1] << 8) |
                       ((dp_u32)data[2] << 16) | ((dp_u32)data[3] << 24));
    }
    c->LastNotifyType = notify_type;
    c->LastNotifyVal = val;

    if (notify_type == DP_NOTIFY_ENABLE_BOOST) {
        c->BoostNotifyCount++;
        (void)sc8585_set_ovpgate(c, val == 0);
        c->DirtyFromNotify = 1u;
        c->UcsiDirty = 1u;
    } else if (notify_type == DP_NOTIFY_USB_TYPE || notify_type == DP_NOTIFY_CHARGE_TYPE) {
        c->DirtyFromNotify = 1u;
        c->UcsiDirty = 1u;
    }
}

static VOID run_adsp_init_sync(DP_CONTEXT *c) {
    ULONG errs = 0u;
    WdfWaitLockAcquire(c->Lock, NULL);
    if (!sc8585_probe_locked(c)) {
        wake_sc8585_nlpm(c);
        (void)sc8585_probe_locked(c);
    }
    WdfWaitLockRelease(c->Lock);

    if (!DpPmicMcaWriteU8(&c->Pmic, DP_PROP_CP_STATE, c->Sc8585Present ? 1u : 0u, on_pmic_notify, c)) errs++;

    dp_u8 otg_cfg[16];
    dada_mca_pack_otg_config(otg_cfg, 2u, 1u, 0x709u, 0x70au);
    if (!DpPmicMcaWriteBuf(&c->Pmic, DP_PROP_OTG_CFG, otg_cfg, sizeof(otg_cfg), NULL, on_pmic_notify, c)) errs++;
    if (!DpPmicMcaWriteI32(&c->Pmic, DP_PROP_CID_CFG, 0x708, on_pmic_notify, c)) errs++;
    if (!DpPmicMcaWriteU8(&c->Pmic, DP_PROP_EU_MODEL, 0u, on_pmic_notify, c)) errs++;

    /* Unblock ADSP's lockstep PAN state machine if a prior driver instance unloaded with an un-ACKed PAN */
    (void)DpPmicPanSendCmd(&c->Pmic, DP_ALTMODE_PAN_ACK, 0u);
    DpPmicDrainAsync(&c->Pmic, 30u, on_pmic_notify, c);
    if (DpPmicPanSendCmd(&c->Pmic, DP_ALTMODE_PAN_EN, 0u)) {
        c->PanEnSent = TRUE;
        DpPmicDrainAsync(&c->Pmic, 100u, on_pmic_notify, c);
        if (c->PanNeedAck) {
            c->PanNeedAck = 0u;
            (void)DpPmicPanSendCmd(&c->Pmic, DP_ALTMODE_PAN_ACK, c->PanAckPort);
            DpPmicDrainAsync(&c->Pmic, 50u, on_pmic_notify, c);
        }
    }

    if (DpPmicUcsiInit(&c->Pmic, on_pmic_notify, c)) {
        c->UcsiInitDone = TRUE;
    }

    c->UcsiDirty = 1u;
    c->SyncErrors = errs;
    c->SyncDone = (errs == 0u);
    c->HasApplied = FALSE;
}

static VOID apply_buck_target(DP_CONTEXT *c, const DP_BUCK_TARGET *t, BOOLEAN force) {
    BOOLEAN changed = force || !c->HasApplied ||
        t->InputSuspend   != c->LastApplied.InputSuspend ||
        t->EnableCharging != c->LastApplied.EnableCharging ||
        t->IclMa          != c->LastApplied.IclMa ||
        t->IchgMa         != c->LastApplied.IchgMa ||
        t->VtermMv        != c->LastApplied.VtermMv ||
        t->ItermMa        != c->LastApplied.ItermMa ||
        t->VindpmMv       != c->LastApplied.VindpmMv;

    if (!changed) return;

    ULONG errs = 0u;
    if (!DpPmicMcaWriteU8(&c->Pmic, DP_PROP_INPUT_SUSPEND, (dp_u8)t->InputSuspend, on_pmic_notify, c)) errs++;
    if (!t->InputSuspend) {
        if (!DpPmicMcaWriteI32(&c->Pmic, DP_PROP_INPUT_VOLT_LIMIT, t->VindpmMv, on_pmic_notify, c)) errs++;
        (void)DpPmicMcaWriteI32(&c->Pmic, DP_PROP_USB_AICL_CONT_THD, (t->VindpmMv <= 5000) ? 4400 : 4500, on_pmic_notify, c);
        if (!DpPmicMcaWriteI32(&c->Pmic, DP_PROP_TERM_VOLT, t->VtermMv, on_pmic_notify, c)) errs++;
        if (!DpPmicMcaWriteI32(&c->Pmic, DP_PROP_TERM_CURRENT, t->ItermMa, on_pmic_notify, c)) errs++;
        if (!DpPmicMcaWriteI32(&c->Pmic, DP_PROP_INPUT_CURR_LIMIT, t->IclMa, on_pmic_notify, c)) errs++;
        if (!DpPmicMcaWriteI32(&c->Pmic, DP_PROP_CHARGE_CURRENT, t->IchgMa, on_pmic_notify, c)) errs++;
    }
    if (!DpPmicMcaWriteU8(&c->Pmic, DP_PROP_ENABLE_CHARGING, (dp_u8)t->EnableCharging, on_pmic_notify, c)) errs++;

    c->BuckApplyCount++;
    c->BuckWriteErrors += errs;
    if (errs == 0u) {
        c->LastApplied = *t;
        c->HasApplied = TRUE;
    }
}

static dp_u32 compute_desired_orient(const DP_CONTEXT *c, const DADA_POWER_STATUS_REP *s) {
    LONG forced = InterlockedCompareExchange((volatile LONG *)&c->ForcedOrient, 0, 0);
    if (forced == 1 || forced == 2) return (dp_u32)forced;
    if (c->PanOrient == 0u) return 1u;
    if (c->PanOrient == 1u) return 2u;
    if (s->TypecCcOrient == 1 || s->TypecCcOrient == 2) return (dp_u32)s->TypecCcOrient;
    return 0u;
}

static VOID run_wireless_step(DP_CONTEXT *c, BOOLEAN ready, BOOLEAN usb_online, const DADA_POWER_STATUS_REP *s) {
    BOOLEAN wls_en = (InterlockedCompareExchange(&c->WlsEnabled, 0, 0) != 0);
    BOOLEAN pg = read_gpio_in(c->Gpio57);

    /* Wired USB takes priority over wireless; if detached or disabled, cleanly stop wireless path */
    if (!wls_en || usb_online || !pg) {
        RtlZeroMemory(&c->WlsTelem, sizeof(c->WlsTelem));
        c->WlsTelem.PowerGood = pg ? 1u : 0u;
        c->WlsFodApplied = FALSE;
        if (c->WlsWpcGateEn) {
            (void)sc8585_set_wpcgate(c, FALSE);
        }
        if (ready && c->WlsAppliedIclMa > 0) {
            (void)DpPmicMcaWriteU8(&c->Pmic, DP_PROP_WLS_SUSPEND, 1u, on_pmic_notify, c);
            c->WlsAppliedIclMa = 0;
        }
        return;
    }

    /* Wireless attached & no USB: wake NU1652 (sleep-rx GPIO94 active LOW = awake) */
    set_gpio_out(c->Gpio94, FALSE);

    WdfWaitLockAcquire(c->Lock, NULL);
    (void)DpNu1652ReadTelemetry(&c->I2c11, TRUE, &c->WlsTelem);
    if (c->WlsTelem.CommOk && !c->WlsFodApplied) {
        if (DpNu1652ApplyDefaultFod(&c->I2c11)) {
            c->WlsFodApplied = TRUE;
        }
    }
    WdfWaitLockRelease(c->Lock);

    /* Ensure SC8585 WPCGATE=1 (and OVPGATE=0 since USB is absent) */
    if (c->Sc8585OvpGateEn) (void)sc8585_set_ovpgate(c, FALSE);
    if (!c->WlsWpcGateEn)   (void)sc8585_set_wpcgate(c, TRUE);

    /* JEITA-guarded Qi buck wireless input current limit (5W..15W safe range) */
    if (ready && c->SyncDone && s->GaugeValid) {
        BOOLEAN temp_ok = (s->TbatDeciC >= 0 && s->TbatDeciC < 480 && c->WlsTelem.RxTempC < 65u);
        dp_i32 wls_icl = 0;
        if (temp_ok && !s->ManualSuspend) {
            /* BPP (5W) -> 900mA, EPP/Xiaomi (10-15W) -> 1350mA (thermal-derated >=40C) */
            wls_icl = (c->WlsTelem.PowerMode >= 1u || c->WlsTelem.VoutMv >= 7500u) ? 1350 : 900;
            if (s->TbatDeciC >= 400) wls_icl = 700;
        }
        if (wls_icl != c->WlsAppliedIclMa) {
            if (wls_icl > 0) {
                (void)DpPmicMcaWriteU8(&c->Pmic, DP_PROP_WLS_SUSPEND, 0u, on_pmic_notify, c);
                (void)DpPmicMcaWriteI32(&c->Pmic, DP_PROP_WLS_ICL, wls_icl, on_pmic_notify, c);
                (void)DpPmicMcaWriteI32(&c->Pmic, DP_PROP_TERM_VOLT, 4480, on_pmic_notify, c);
                (void)DpPmicMcaWriteI32(&c->Pmic, DP_PROP_CHARGE_CURRENT, 2000, on_pmic_notify, c);
                (void)DpPmicMcaWriteU8(&c->Pmic, DP_PROP_ENABLE_CHARGING, 1u, on_pmic_notify, c);
            } else {
                (void)DpPmicMcaWriteU8(&c->Pmic, DP_PROP_WLS_SUSPEND, 1u, on_pmic_notify, c);
                (void)DpPmicMcaWriteU8(&c->Pmic, DP_PROP_ENABLE_CHARGING, 0u, on_pmic_notify, c);
            }
            c->WlsAppliedIclMa = wls_icl;
        }
    }
}

static VOID worker_tick(DP_CONTEXT *c, ULONG tick_no) {
    DADA_POWER_STATUS_REP s;
    RtlZeroMemory(&s, sizeof(s));
    s.Size = sizeof(s);
    s.Version = DADA_POWER_ABI_VERSION;
    s.TickCount = tick_no;
    s.WorkerRunning = 1u;
    s.AutoBuckEnabled = (dp_u32)InterlockedCompareExchange(&c->AutoBuckEnabled, 0, 0);
    s.ManualSuspend   = (dp_u32)InterlockedCompareExchange(&c->ManualSuspend, 0, 0);
    s.FastChgEnabled  = (dp_u32)InterlockedCompareExchange(&c->FastChgEnabled, 0, 0);
    s.WlsEnabled      = (dp_u32)InterlockedCompareExchange(&c->WlsEnabled, 0, 0);

    DADA_AUDIO_GPR_STATUS_REP gst;
    BOOLEAN ready = DpPmicQueryReady(&c->Pmic, &gst);
    if (InterlockedCompareExchange(&c->Stopping, 0, 0) != 0) return;
    s.PmicOpen = DpPmicIsSensorsOpen(&c->Pmic) ? 1u : 0u;
    s.PmicAcked = gst.ChannelAcked;
    s.PmicRcid = gst.Rcid;
    s.PmicRemoteFree = gst.RemoteFreeIntents;

    if (InterlockedExchange(&c->ForceResync, 0) != 0) {
        c->SyncDone = FALSE;
        c->UcsiInitDone = FALSE;
        c->HasApplied = FALSE;
    }

    /* A remote link failure must never gate a local CP shutdown. Retrying this
     * latch also covers an earlier disable failure after the policy became IDLE. */
    if ((!ready || !c->SyncDone) && c->CpNeedsStop) c->CpStopPending = TRUE;
    (void)sc8585_stop_cp(c);

    if (ready) {
        DpPmicDrainAsync(&c->Pmic, 0u, on_pmic_notify, c);

        if (!c->SyncDone) {
            run_adsp_init_sync(c);
        }

        if (c->PanNeedAck) {
            c->PanNeedAck = 0u;
            (void)DpPmicPanSendCmd(&c->Pmic, DP_ALTMODE_PAN_ACK, c->PanAckPort);
        }

        LONG mca_seq = InterlockedExchange(&c->McaPending, 0);
        if (mca_seq != 0) {
            DADA_POWER_MCA_REQ mca_req = c->McaReq;
            DADA_POWER_MCA_REP rep;
            RtlZeroMemory(&rep, sizeof(rep));
            rep.PropId = mca_req.PropId;
            dp_u32 len = mca_req.DataLen;
            if (len == 0u || len > sizeof(rep.Data)) len = sizeof(rep.Data);
            if (mca_req.IsWrite) {
                rep.Ok = DpPmicMcaWriteBuf(&c->Pmic, mca_req.PropId, mca_req.Data, len,
                                           &rep.RemoteRc, on_pmic_notify, c) ? 1u : 0u;
            } else {
                rep.Ok = DpPmicMcaReadBuf(&c->Pmic, mca_req.PropId, rep.Data, len,
                                          &rep.RemoteRc, on_pmic_notify, c) ? 1u : 0u;
            }
            c->McaRep = rep;
            KeMemoryBarrier();
            InterlockedExchange(&c->McaDoneSeq, mca_seq);
            KeSetEvent(&c->McaDoneEvent, IO_NO_INCREMENT, FALSE);
        }

        LONG otg_cmd = InterlockedExchange(&c->ManualOtgCmd, 0);
        if (otg_cmd == 1 || otg_cmd == 2) {
            BOOLEAN en = (otg_cmd == 2);
            if (en) (void)sc8585_set_ovpgate(c, FALSE);
            (void)DpPmicMcaWriteI32(&c->Pmic, DP_PROP_BOOST_ENABLE, en ? 1 : 0, on_pmic_notify, c);
            if (!en) (void)sc8585_set_ovpgate(c, TRUE);
            c->UcsiDirty = 1u;
        }

        if (!c->UcsiInitDone && (tick_no % 5u) == 2u) {
            if (DpPmicUcsiInit(&c->Pmic, on_pmic_notify, c)) {
                c->UcsiInitDone = TRUE;
                c->UcsiDirty = 1u;
            }
        }
        if (c->UcsiInitDone && (c->UcsiDirty || (tick_no % 5u) == 1u)) {
            c->UcsiDirty = 0u;
            DP_UCSI_CONN_STATUS ust;
            if (DpPmicUcsiGetConnectorStatus(&c->Pmic, 1u, &ust, on_pmic_notify, c)) {
                c->UcsiSt = ust;
                c->UcsiValid = TRUE;
            }
        }

        if (InterlockedCompareExchange(&c->Stopping, 0, 0) != 0) return;
        dp_i32 raw_uv = 0, raw_ua = 0;
        (void)DpPmicMcaReadI32(&c->Pmic, DP_PROP_USB_ONLINE, &s.UsbOnline, on_pmic_notify, c);
        (void)DpPmicMcaReadI32(&c->Pmic, DP_PROP_USB_REAL_TYPE, &s.UsbRealType, on_pmic_notify, c);
        if (DpPmicMcaReadI32(&c->Pmic, DP_PROP_BUS_VOLT, &raw_uv, on_pmic_notify, c)) s.BusVoltMv = raw_uv / 1000;
        (void)DpPmicMcaReadI32(&c->Pmic, DP_PROP_VSYS_VOLT, &s.VsysVoltMv, on_pmic_notify, c);

        /* During active PPS CP regulation, skip re-polling 18 slow/static GLINK properties on 3/4 ticks
         * so loop latency drops from ~1.2s -> ~0.6s (2x faster CV response, 5x margin on 10s PPS keepalive). */
        BOOLEAN fast_cp_tick = (c->FastChg.State == DP_FC_PPS_CP_ACTIVE) &&
                               (s.UsbOnline != 0) &&
                               (c->LastUsbOnline) &&
                               (c->DirtyFromNotify == 0u) &&
                               ((tick_no % 4u) != 1u) &&
                               (c->Snapshot.PdoValid != 0u);

        if (fast_cp_tick) {
            s.BusCurrMa      = c->Snapshot.BusCurrMa;
            s.ChgStatus      = c->Snapshot.ChgStatus;
            s.ChgType        = c->Snapshot.ChgType;
            s.AdspIclMa      = c->Snapshot.AdspIclMa;
            s.AdspTermVoltMv = c->Snapshot.AdspTermVoltMv;
            s.AdspTermCurrMa = c->Snapshot.AdspTermCurrMa;
            s.OtgBoostEnStat = c->Snapshot.OtgBoostEnStat;
            s.OtgGateEnStat  = c->Snapshot.OtgGateEnStat;
            s.WlsCurrMa      = c->Snapshot.WlsCurrMa;
            s.PdDataRole     = c->Snapshot.PdDataRole;
            s.PdCurrentState = c->Snapshot.PdCurrentState;
            s.TypecMode      = c->Snapshot.TypecMode;
            s.TypecCcOrient  = c->Snapshot.TypecCcOrient;
            s.OtgPlugin      = c->Snapshot.OtgPlugin;
            s.SnkSrcMode     = c->Snapshot.SnkSrcMode;
            s.CcStatus       = c->Snapshot.CcStatus;
            s.PpsMaxPowerW   = c->Snapshot.PpsMaxPowerW;
            s.PdoValid       = c->Snapshot.PdoValid;
            RtlCopyMemory(s.Pdos, c->Snapshot.Pdos, sizeof(s.Pdos));
        } else {
            if (DpPmicMcaReadI32(&c->Pmic, DP_PROP_BUS_CURR, &raw_ua, on_pmic_notify, c)) s.BusCurrMa = raw_ua / 1000;
            (void)DpPmicMcaReadI32(&c->Pmic, DP_PROP_CHG_STATUS, &s.ChgStatus, on_pmic_notify, c);
            (void)DpPmicMcaReadI32(&c->Pmic, DP_PROP_CHG_TYPE, &s.ChgType, on_pmic_notify, c);
            (void)DpPmicMcaReadI32(&c->Pmic, DP_PROP_INPUT_CURR_LIMIT, &s.AdspIclMa, on_pmic_notify, c);
            (void)DpPmicMcaReadI32(&c->Pmic, DP_PROP_TERM_VOLT, &s.AdspTermVoltMv, on_pmic_notify, c);
            (void)DpPmicMcaReadI32(&c->Pmic, DP_PROP_TERM_CURRENT, &s.AdspTermCurrMa, on_pmic_notify, c);
            (void)DpPmicMcaReadI32(&c->Pmic, DP_PROP_OTG_BOOST_EN_STAT, &s.OtgBoostEnStat, on_pmic_notify, c);
            (void)DpPmicMcaReadI32(&c->Pmic, DP_PROP_OTG_GATE_EN_STAT, &s.OtgGateEnStat, on_pmic_notify, c);
            (void)DpPmicMcaReadI32(&c->Pmic, DP_PROP_WLS_CURR, &s.WlsCurrMa, on_pmic_notify, c);

            dp_u8 pdo_raw[DADA_PD_MAX_PDOS * 12u];
            BOOLEAN any_pdo = FALSE;
            const DP_PD_PROP_MAP *pd_map = get_pd_map(c);
            if (DpPmicMcaReadBuf(&c->Pmic, pd_map->Pdos, pdo_raw, sizeof(pdo_raw), NULL, on_pmic_notify, c) &&
                parse_pdo_buf(pdo_raw, s.Pdos)) {
                any_pdo = TRUE;
                c->PdPropsDetected = TRUE;
                s.PdoValid = 1u;
            } else if (!c->PdPropsDetected) {
                const DP_PD_PROP_MAP *alt_map = c->PdPropsUnshifted ? &kPdMapShifted : &kPdMapUnshifted;
                if (DpPmicMcaReadBuf(&c->Pmic, alt_map->Pdos, pdo_raw, sizeof(pdo_raw), NULL, on_pmic_notify, c) &&
                    parse_pdo_buf(pdo_raw, s.Pdos)) {
                    c->PdPropsUnshifted = !c->PdPropsUnshifted;
                    c->PdPropsDetected = TRUE;
                    pd_map = alt_map;
                    any_pdo = TRUE;
                    s.PdoValid = 1u;
                }
            }
            if (!any_pdo && s.UsbOnline && c->UcsiInitDone && c->UcsiValid && c->UcsiSt.Rdo != 0u) {
                if (DpPmicUcsiGetSourcePdos(&c->Pmic, 1u, s.Pdos, on_pmic_notify, c)) {
                    s.PdoValid = 1u;
                }
            }

            (void)DpPmicMcaReadI32(&c->Pmic, pd_map->DataRole, &s.PdDataRole, on_pmic_notify, c);
            (void)DpPmicMcaReadI32(&c->Pmic, pd_map->CurrentState, &s.PdCurrentState, on_pmic_notify, c);
            (void)DpPmicMcaReadI32(&c->Pmic, pd_map->TypecMode, &s.TypecMode, on_pmic_notify, c);
            (void)DpPmicMcaReadI32(&c->Pmic, pd_map->TypecCcOrient, &s.TypecCcOrient, on_pmic_notify, c);
            (void)DpPmicMcaReadI32(&c->Pmic, pd_map->OtgPlugin, &s.OtgPlugin, on_pmic_notify, c);
            (void)DpPmicMcaReadI32(&c->Pmic, pd_map->SnkSrcMode, &s.SnkSrcMode, on_pmic_notify, c);
            (void)DpPmicMcaReadI32(&c->Pmic, pd_map->CcStatus, &s.CcStatus, on_pmic_notify, c);
            (void)DpPmicMcaReadI32(&c->Pmic, pd_map->PpsMaxPower, &s.PpsMaxPowerW, on_pmic_notify, c);
            if (!c->PdPropsDetected && !c->PdPropsUnshifted && s.TypecMode == 0 && s.SnkSrcMode == 0) {
                dp_i32 u_tc = 0, u_orient = 0, u_snk = 0;
                (void)DpPmicMcaReadI32(&c->Pmic, kPdMapUnshifted.TypecMode, &u_tc, on_pmic_notify, c);
                (void)DpPmicMcaReadI32(&c->Pmic, kPdMapUnshifted.TypecCcOrient, &u_orient, on_pmic_notify, c);
                (void)DpPmicMcaReadI32(&c->Pmic, kPdMapUnshifted.SnkSrcMode, &u_snk, on_pmic_notify, c);
                if (u_tc > 0 || u_orient > 0 || u_snk > 0) {
                    c->PdPropsUnshifted = TRUE;
                    s.TypecMode = u_tc;
                    s.TypecCcOrient = u_orient;
                    s.SnkSrcMode = u_snk;
                }
            }
        }

        BOOLEAN cur_usb = (s.UsbOnline != 0);
        if (cur_usb != c->LastUsbOnline) {
            c->LastUsbOnline = cur_usb;
            c->UcsiDirty = 1u;
            c->DirtyFromNotify = 1u;
            if (cur_usb) {
                /* Ensure SC8585 wakes from LPM on USB attach */
                WdfWaitLockAcquire(c->Lock, NULL);
                if (!sc8585_probe_locked(c)) {
                    wake_sc8585_nlpm(c);
                    (void)sc8585_probe_locked(c);
                }
                WdfWaitLockRelease(c->Lock);
            }
        }
    }

    s.PanEnSent      = c->PanEnSent ? 1u : 0u;
    s.PanNotifyCount = c->PanNotifyCount;
    s.PanOrient      = c->PanOrient;
    s.PanMuxCtrl     = c->PanMuxCtrl;
    s.PanSvid        = (c->PanSvid & 0xFFFFu) |
                       ((c->PanPin & 0x3Fu) << 16) |
                       ((c->PanHpdState & 1u) << 24) |
                       ((c->PanHpdIrq & 1u) << 25) |
                       ((c->PanHpdKnown ? 1u : 0u) << 26);
    s.UcsiInitDone   = c->UcsiInitDone ? 1u : 0u;
    s.UcsiValid      = c->UcsiValid ? 1u : 0u;
    if (c->UcsiValid) {
        s.UcsiCci         = c->UcsiSt.Cci;
        s.UcsiConnStatus  = c->UcsiSt.ConnStatusFlags;
        s.UcsiConnected   = c->UcsiSt.Connected;
        s.UcsiPowerDir    = c->UcsiSt.PowerDir;
        s.UcsiPartnerType = c->UcsiSt.PartnerType;
        s.UcsiRdo         = c->UcsiSt.Rdo;
    }

    BOOLEAN otg_mode = (!s.UsbOnline &&
                        (s.OtgBoostEnStat != 0 || s.OtgGateEnStat != 0 ||
                         (c->UcsiValid && c->UcsiSt.Connected && c->UcsiSt.PowerDir == 1u)));
    if (otg_mode && c->Sc8585OvpGateEn) {
        (void)sc8585_set_ovpgate(c, FALSE);
    } else if (!otg_mode && s.UsbOnline && !c->Sc8585OvpGateEn) {
        (void)sc8585_set_ovpgate(c, TRUE);
    }

    /* Keep eUSB2 Host repeater ALWAYS enabled (en46=0x80) once initialized!
     * Clearing EN_CTL1=0x00 breaks the SNPS eUSB2 PHY <-> PMIC eUSB2 repeater RAP link
     * and kills USB 2.0 OTG enumeration until the SoC eUSB2 PHY is reset; meanwhile
     * PD/PPS and Type-C 3A negotiate over CC1/CC2 and work cleanly with eUSB2 enabled. */
    BOOLEAN host_dev_active = otg_mode ||
                              (c->UcsiValid && c->UcsiSt.Connected && c->UcsiSt.PartnerType == 2u) ||
                              (s.PdDataRole == 2);
    BOOLEAN enable_eusb2_host = TRUE;

    dp_u32 desired_orient = compute_desired_orient(c, &s);
    BOOLEAN cable_attached = (desired_orient == 1u || desired_orient == 2u ||
                              host_dev_active || s.UsbOnline != 0 ||
                              (c->UcsiValid && c->UcsiSt.Connected != 0));
    BOOLEAN dp_hpd_attached = cable_attached && (!c->PanHpdKnown || c->PanHpdState != 0u);
    WdfWaitLockAcquire(c->Lock, NULL);
    /* Do not let usb_typec.c overwrite QMP_COM_TYPEC_CTRL (0x00 required by SM8750 DP PHY) while DP is active */
    DpTypecSyncAndSample(&c->Typec, c->Dwc3, c->DpHw.DpActive ? 0u : desired_orient, enable_eusb2_host, host_dev_active, &s);
    DpHwPollHotplug(&c->DpHw, &c->I2c3, dp_hpd_attached);
    WdfWaitLockRelease(c->Lock);

    if (InterlockedCompareExchange(&c->Stopping, 0, 0) != 0) return;
    /* Battery gauge */
    DB_SAMPLE bs;
    if (DpReadBatterySnapshot(&c->Pmic, &bs)) {
        s.GaugeSource = 1u;
        s.GaugeValid = 1u;
        s.VbatMv = bs.voltage_mv;
        s.IbatMa = bs.current_ma;
        s.Soc = bs.soc;
        s.TbatDeciC = (dp_i32)bs.temp_dk - 2731;
    } else if (ready) {
        dp_i32 pv = 0, pi = 0, pt = 0;
        if (DpPmicMcaReadI32(&c->Pmic, DP_PROP_PACK_VBAT, &pv, on_pmic_notify, c) &&
            DpPmicMcaReadI32(&c->Pmic, DP_PROP_PACK_TBAT, &pt, on_pmic_notify, c) &&
            pv > 2500 && pv < 5000) {
            (void)DpPmicMcaReadI32(&c->Pmic, DP_PROP_PACK_IBAT, &pi, on_pmic_notify, c);
            s.GaugeSource = 2u;
            s.GaugeValid = 1u;
            s.VbatMv = (dp_u32)pv;
            s.IbatMa = pi;
            s.Soc = c->Snapshot.Soc; /* Preserve last known SOC instead of falsely reporting 0% */
            s.TbatDeciC = pt * 10;
        }
    }

    /* Phase 4: Wired Fast Charging (PD 9V / QC 9V / PPS 4:1 & 2:1 SC8585 CP with 5s HW WDT) */
    if (c->CpPrepared && !c->CpStopPending && ready && c->SyncDone && c->Sc8585Present &&
        (c->FastChg.State == DP_FC_PPS_PREPARE || c->FastChg.State == DP_FC_PPS_CP_ACTIVE)) {
        WdfWaitLockAcquire(c->Lock, NULL);
        (void)DpSc8585PetWatchdog(&c->I2c5);
        BOOLEAN rd_ok = DpSc8585ReadTelemetry(&c->I2c5, &c->CpTelem);
        WdfWaitLockRelease(c->Lock);
        if (rd_ok) {
            c->CpReadFailCount = 0u;
        } else {
            c->CpReadFailCount++;
            if (c->CpReadFailCount >= 3u) {
                RtlZeroMemory(&c->CpTelem, sizeof(c->CpTelem));
            }
        }
    } else {
        c->CpReadFailCount = 0u;
        RtlZeroMemory(&c->CpTelem, sizeof(c->CpTelem));
    }

    DP_FASTCHG_INPUT fcin;
    RtlZeroMemory(&fcin, sizeof(fcin));
    fcin.Enabled       = (s.FastChgEnabled && ready && c->SyncDone && !c->CpStopPending &&
                         ((c->FastChg.State != DP_FC_PPS_PREPARE && c->FastChg.State != DP_FC_PPS_CP_ACTIVE) || c->CpPrepared)) ? 1u : 0u;
    fcin.UsbOnline     = (s.UsbOnline != 0) ? 1u : 0u;
    fcin.UsbRealType   = s.UsbRealType;
    fcin.OtgActive     = otg_mode ? 1u : 0u;
    fcin.ManualSuspend = s.ManualSuspend;
    fcin.GaugeValid    = s.GaugeValid;
    fcin.VbatMv        = s.VbatMv;
    fcin.VsysMv        = (s.VsysVoltMv > 0) ? (dp_u32)s.VsysVoltMv : 0u;
    fcin.IbatMa        = s.IbatMa;
    fcin.Soc           = s.Soc;
    fcin.TbatDeciC     = s.TbatDeciC;
    fcin.BusVoltMv     = s.BusVoltMv;
    fcin.BusCurrMa     = s.BusCurrMa;
    fcin.PdoValid      = s.PdoValid;
    RtlCopyMemory(fcin.Pdos, s.Pdos, sizeof(fcin.Pdos));
    fcin.Sc8585Present = c->Sc8585Present ? 1u : 0u;
    fcin.CpSwitching   = c->CpTelem.Switching;
    fcin.CpVbusMv      = c->CpTelem.VbusMv;
    fcin.CpIbusMa      = c->CpTelem.IbusMa;
    fcin.CpVbatMv      = c->CpTelem.VbatMv;
    fcin.CpTdieC       = c->CpTelem.TdieC;
    fcin.CpFaultReg13  = c->CpTelem.Reg13;

    DP_FASTCHG_ACTION fcact;
    DpFastChgStep(&c->FastChg, &fcin, &fcact);

    if (fcact.DisableCp) {
        c->CpPrepared = FALSE;
        if (c->CpNeedsStop) c->CpStopPending = TRUE;
    }
    (void)sc8585_stop_cp(c);
    /* Until hardware is confirmed off, keep buck current at its CP-safe limit. */
    if (c->CpStopPending) {
        fcact.BuckFastChgActive = 1u;
        fcact.PrepareCpRatio = 0u;
        fcact.PrepareCp2to1 = 0u;
    }

    /* Phase 2: Safe JEITA Buck Policy (yields ICL to 100mA BEFORE PPS ramp & while CP is active) */
    DP_BUCK_INPUT bin;
    RtlZeroMemory(&bin, sizeof(bin));
    bin.UsbOnline       = (s.UsbOnline != 0) ? 1u : 0u;
    bin.UsbRealType     = s.UsbRealType;
    bin.TypecMode       = s.TypecMode;
    bin.UcsiPowerOpMode = c->UcsiValid ? (c->UcsiSt.ConnStatusFlags & 0x7u) : 0u;
    bin.BusVoltMv       = s.BusVoltMv;
    bin.GaugeValid      = s.GaugeValid;
    bin.VbatMv          = s.VbatMv;
    bin.TbatDeciC       = s.TbatDeciC;
    bin.OtgActive       = otg_mode ? 1u : 0u;
    bin.ManualSuspend   = s.ManualSuspend;
    bin.FastChgActive   = fcact.BuckFastChgActive;

    DP_BUCK_TARGET tgt;
    DpBuckComputePolicy(&c->BuckState, &bin, &tgt);

    s.JeitaZone       = tgt.JeitaZone;
    s.PolicyEnableChg = tgt.EnableCharging;
    s.PolicySuspend   = tgt.InputSuspend;
    s.PolicyIclMa     = tgt.IclMa;
    s.PolicyIchgMa    = tgt.IchgMa;
    s.PolicyVtermMv   = tgt.VtermMv;
    s.PolicyItermMa   = tgt.ItermMa;
    s.PolicyVindpmMv  = tgt.VindpmMv;

    if (ready && c->SyncDone && s.AutoBuckEnabled) {
        c->ApplyRefreshCounter++;
        ULONG refresh_period = fcact.BuckFastChgActive ? 30u : 10u;
        BOOLEAN force = (c->ApplyRefreshCounter >= refresh_period) || (c->DirtyFromNotify != 0u);
        if (force) {
            c->ApplyRefreshCounter = 0u;
            c->DirtyFromNotify = 0u;
        }
        if (bin.UsbOnline && !tgt.InputSuspend && s.AdspIclMa != tgt.IclMa) {
            force = TRUE;
        }
        apply_buck_target(c, &tgt, force);

        if (fcact.PrepareCpRatio != 0u && c->Sc8585Present) {
            WdfWaitLockAcquire(c->Lock, NULL);
            if (!sc8585_probe_locked(c)) {
                wake_sc8585_nlpm(c);
                (void)sc8585_probe_locked(c);
            }
            c->CpNeedsStop = TRUE;
            c->CpPrepared = DpSc8585Prepare(&c->I2c5, fcact.PrepareCpRatio, 5000u);
            if (!c->CpPrepared) c->CpStopPending = TRUE;
            WdfWaitLockRelease(c->Lock);
            (void)sc8585_stop_cp(c);
        }
        if (fcact.RequestFixedPdMv > 0u && c->PdPropsDetected) {
            (void)DpPmicMcaWriteI32(&c->Pmic, get_pd_map(c)->FixedPdVolt, (dp_i32)fcact.RequestFixedPdMv, on_pmic_notify, c);
        }
        if (fcact.RequestQcMv > 0u) {
            (void)DpPmicMcaWriteI32(&c->Pmic, DP_PROP_QC_VOLT, (dp_i32)fcact.RequestQcMv, on_pmic_notify, c);
        }
        if (fcact.RequestPpsMv > 0u && fcact.RequestPpsMa > 0u && c->PdPropsDetected && c->CpPrepared && !c->CpStopPending) {
            dp_u32 packed = (fcact.RequestPpsMa / 50u) | ((fcact.RequestPpsMv / 20u) << 16);
            (void)DpPmicMcaWriteI32(&c->Pmic, get_pd_map(c)->SelectPpsPdo, (dp_i32)packed, on_pmic_notify, c);
        }

        /* Enable SC8585 CP ONLY AFTER buck ICL has been lowered to 100mA */
        if (fcact.EnableCp && c->Sc8585Present && c->CpPrepared && !c->CpStopPending) {
            WdfWaitLockAcquire(c->Lock, NULL);
            if (!c->CpTelem.Switching) {
                c->CpNeedsStop = TRUE;
                if (!DpSc8585EnableCharge(&c->I2c5, TRUE)) c->CpStopPending = TRUE;
            }
            WdfWaitLockRelease(c->Lock);
            (void)sc8585_stop_cp(c);
        }

        if (force && bin.UsbOnline) {
            dp_i32 raw_ua = 0;
            (void)DpPmicMcaReadI32(&c->Pmic, DP_PROP_INPUT_CURR_LIMIT, &s.AdspIclMa, on_pmic_notify, c);
            (void)DpPmicMcaReadI32(&c->Pmic, DP_PROP_TERM_VOLT, &s.AdspTermVoltMv, on_pmic_notify, c);
            if (DpPmicMcaReadI32(&c->Pmic, DP_PROP_BUS_CURR, &raw_ua, on_pmic_notify, c)) s.BusCurrMa = raw_ua / 1000;
        }
    }

    /* Phase 5: Wireless Charging (NU1652@41) */
    run_wireless_step(c, ready, s.UsbOnline != 0, &s);

    s.FastChgState       = c->FastChg.State;
    s.FastChgRatio       = c->FastChg.ActiveRatio;
    s.FastChgFaultReason = c->FastChg.FaultReason;
    s.FastChgReqPpsMv    = c->FastChg.CurPpsMv;
    s.FastChgReqPpsMa    = c->FastChg.CurPpsMa;
    s.CpSwitching        = c->CpTelem.Switching;
    s.CpVbusMv           = c->CpTelem.VbusMv;
    s.CpIbusMa           = c->CpTelem.IbusMa;
    s.CpVbatMv           = c->CpTelem.VbatMv;
    s.CpTdieC            = c->CpTelem.TdieC;
    s.CpFaultReg13       = c->CpTelem.Reg13;

    s.WlsPowerGood       = c->WlsTelem.PowerGood;
    s.WlsCommOk          = c->WlsTelem.CommOk;
    s.WlsFodApplied      = c->WlsFodApplied ? 1u : 0u;
    s.WlsWpcGateEn       = c->WlsWpcGateEn ? 1u : 0u;
    s.WlsVoutMv          = c->WlsTelem.VoutMv;
    s.WlsVrectMv         = c->WlsTelem.VrectMv;
    s.WlsIoutMa          = c->WlsTelem.IoutMa;
    s.WlsTempC           = c->WlsTelem.RxTempC;
    s.WlsPowerMode       = c->WlsTelem.PowerMode;
    s.WlsTxMaxPowerW     = c->WlsTelem.TxMaxPowerW;
    s.WlsAdapterType     = c->WlsTelem.AdapterType;
    s.WlsAppliedIclMa    = c->WlsAppliedIclMa;

    s.SyncDone           = c->SyncDone ? 1u : 0u;
    s.SyncErrors         = c->SyncErrors;
    s.AsyncRxCount       = c->AsyncRxCount;
    s.LastNotifyType     = c->LastNotifyType;
    s.LastNotifyVal      = c->LastNotifyVal;
    s.BoostNotifyCount   = c->BoostNotifyCount;
    s.Sc8585Present      = c->Sc8585Present ? 1u : 0u;
    s.Sc8585OvpGateEn    = c->Sc8585OvpGateEn ? 1u : 0u;
    s.BuckApplyCount     = c->BuckApplyCount;
    s.BuckWriteErrors    = c->BuckWriteErrors;

    KIRQL irql;
    KeAcquireSpinLock(&c->StatusLock, &irql);
    c->Snapshot = s;
    KeReleaseSpinLock(&c->StatusLock, irql);
}

static VOID DpWorkerThread(PVOID ctx) {
    DP_CONTEXT *c = (DP_CONTEXT *)ctx;
    ULONG tick = 0u;
    while (InterlockedCompareExchange(&c->Stopping, 0, 0) == 0) {
        worker_tick(c, ++tick);
        if (InterlockedCompareExchange(&c->Stopping, 0, 0) != 0) break;

        /* Faster 500ms loop while SC8585 CP is active (keeps 5s HW watchdog well fed) */
        ULONG period_ms = (c->FastChg.State == DP_FC_PPS_CP_ACTIVE || c->FastChg.State == DP_FC_PPS_PREPARE) ? 500u : 1000u;
        LARGE_INTEGER timeout;
        timeout.QuadPart = -(LONGLONG)period_ms * 10000LL;
        if (DpPmicIsSensorsOpen(&c->Pmic)) {
            if (InterlockedCompareExchange(&c->McaPending, 0, 0) != 0) continue;
            DpPmicDrainAsync(&c->Pmic, 50u, on_pmic_notify, c);
            if (InterlockedCompareExchange(&c->Stopping, 0, 0) != 0) break;
            if (c->DirtyFromNotify || InterlockedCompareExchange(&c->McaPending, 0, 0) != 0) continue;
            timeout.QuadPart = -(LONGLONG)(period_ms > 50u ? period_ms - 50u : 50u) * 10000LL;
        }
        (void)KeWaitForSingleObject(&c->WakeEvent, Executive, KernelMode, FALSE, &timeout);
        KeClearEvent(&c->WakeEvent);
    }
    LONG exit_mca_seq = InterlockedExchange(&c->McaPending, 0);
    if (exit_mca_seq != 0) {
        RtlZeroMemory(&c->McaRep, sizeof(c->McaRep));
        c->McaRep.PropId = c->McaReq.PropId;
        c->McaRep.RemoteRc = 0xDEAD0002u;
        KeMemoryBarrier();
        InterlockedExchange(&c->McaDoneSeq, exit_mca_seq);
        KeSetEvent(&c->McaDoneEvent, IO_NO_INCREMENT, FALSE);
    }
    /* Mandatory safe shutdown: disable SC8585 CP switching over local I2C5 before exit.
     * Never issue blocking GLINK IOCTLs to DadaSensorsRpc here, as DadaSensors may already
     * be in D3 during system sleep/shutdown (causing BugCheck 0x9F). */
    sc8585_shutdown_cp(c);
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static void run_probe(DP_CONTEXT *c, dp_u32 flags, DADA_POWER_PROBE_REP *rep) {
    RtlZeroMemory(rep, sizeof(*rep));
    rep->Size = sizeof(*rep);
    rep->Version = DADA_POWER_ABI_VERSION;

    if (flags & DADA_PROBE_FLAG_WAKE_SC8585) {
        wake_sc8585_nlpm(c);
    }

    read_gpio_pair(c->Gpio57,  &rep->Gpio57Ctl,  &rep->Gpio57Io);
    read_gpio_pair(c->Gpio68,  &rep->Gpio68Ctl,  &rep->Gpio68Io);
    read_gpio_pair(c->Gpio69,  &rep->Gpio69Ctl,  &rep->Gpio69Io);
    read_gpio_pair(c->Gpio94,  &rep->Gpio94Ctl,  &rep->Gpio94Io);
    read_gpio_pair(c->Gpio110, &rep->Gpio110Ctl, &rep->Gpio110Io);
    read_gpio_pair(c->Gpio196, &rep->Gpio196Ctl, &rep->Gpio196Io);

    {
        dp_u8 buf[2];
        dp_u32 e1 = DpI2cReadReg8(&c->I2c5, 0x55u, 0x08u, buf, 2u);
        if (e1 == DP_I2C_OK) {
            rep->Bq27VoltageMv = (dp_u32)buf[0] | ((dp_u32)buf[1] << 8);
            if (DpI2cReadReg8(&c->I2c5, 0x55u, 0x0cu, buf, 2u) == DP_I2C_OK)
                rep->Bq27CurrentMa = (dp_i32)(SHORT)((USHORT)buf[0] | ((USHORT)buf[1] << 8));
            if (DpI2cReadReg8(&c->I2c5, 0x55u, 0x2cu, buf, 2u) == DP_I2C_OK)
                rep->Bq27Soc = (dp_u32)buf[0] | ((dp_u32)buf[1] << 8);
            if (DpI2cReadReg8(&c->I2c5, 0x55u, 0x06u, buf, 2u) == DP_I2C_OK)
                rep->Bq27TempDk = (dp_u32)buf[0] | ((dp_u32)buf[1] << 8);
            rep->Bq27Ok = 1u;
        }
        rep->I2c5SeStatus = c->I2c5.LastSeStatus;
    }

    {
        dp_u8 dev_id = 0;
        dp_u32 err = DpI2cReadReg8(&c->I2c5, 0x6eu, 0x6eu, &dev_id, 1u);
        rep->Sc8585Err = err;
        if (err == DP_I2C_OK) {
            rep->Sc8585Ok = 1u;
            rep->Sc8585DeviceId = dev_id;
            for (dp_u8 r = 0; r < 24u; r++) {
                (void)DpI2cReadReg8(&c->I2c5, 0x6eu, r, &rep->Sc8585Regs00_17[r], 1u);
            }
        }
    }

    {
        dp_u32 err = DpI2cReadReg8(&c->I2c5, 0x77u, 0x00u, rep->Hl7603Regs00_07, 8u);
        rep->Hl7603Err = err;
        if (err == DP_I2C_OK) rep->Hl7603Ok = 1u;
    }

    {
        dp_u8 b = 0;
        dp_u32 err = DpI2cReadReg16BE(&c->I2c11, 0x41u, 0x0000u, &b, 1u);
        rep->I2c11SeStatus = c->I2c11.LastSeStatus;
        rep->Nu1652Err = err;
        if (err == DP_I2C_OK) {
            rep->Nu1652Ok = 1u;
            for (dp_u16 r = 0; r < 16u; r++)
                (void)DpI2cReadReg16BE(&c->I2c11, 0x41u, r, &rep->Nu1652Regs00_0F[r], 1u);
            for (dp_u16 r = 0; r < 16u; r++)
                (void)DpI2cReadReg16BE(&c->I2c11, 0x41u, (dp_u16)(0x0020u + r), &rep->Nu1652Regs20_2F[r], 1u);
            for (dp_u16 r = 0; r < 4u; r++)
                (void)DpI2cReadReg16BE(&c->I2c11, 0x41u, (dp_u16)(0x0060u + r), &rep->Nu1652Regs60_63[r], 1u);
        }
    }

    if (c->SpmiOk) {
        rep->SpmiVersion = c->Spmi.Version;
        if (DpSpmiFindPpid(&c->Spmi, 0x7fdu, &rep->Eusb2Apid, &rep->Eusb2Owner)) {
            if (NT_SUCCESS(DpSpmiReadReg(rep->Eusb2Apid, 0x08u, &rep->Eusb2Status08)) &&
                NT_SUCCESS(DpSpmiReadReg(rep->Eusb2Apid, 0x46u, &rep->Eusb2EnCtl46))) {
                rep->Eusb2Ok = 1u;
                for (dp_u8 i = 0; i < 12u; i++) {
                    (void)DpSpmiReadReg(rep->Eusb2Apid, (dp_u8)(0x50u + i), &rep->Eusb2Tune50_5B[i]);
                }
            }
        }
        static const dp_u32 kGpioPpids[3] = { 0x78fu, 0x790u, 0x791u };
        for (unsigned g = 0; g < 3u; g++) {
            rep->PmihGpioApid[g] = MAXULONG;
            rep->PmihGpioOwner[g] = MAXULONG;
            if (DpSpmiFindPpid(&c->Spmi, kGpioPpids[g], &rep->PmihGpioApid[g], &rep->PmihGpioOwner[g])) {
                (void)DpSpmiReadReg(rep->PmihGpioApid[g], 0x08u, &rep->PmihGpioStatus[g]);
                (void)DpSpmiReadReg(rep->PmihGpioApid[g], 0x40u, &rep->PmihGpioMode[g]);
                (void)DpSpmiReadReg(rep->PmihGpioApid[g], 0x44u, &rep->PmihGpioOut[g]);
                (void)DpSpmiReadReg(rep->PmihGpioApid[g], 0x46u, &rep->PmihGpioEn[g]);
            }
        }
    }

    if (c->Dwc3 && c->Typec.Gcc) {
        dp_u32 gdscr  = READ_REGISTER_ULONG((volatile ULONG *)(c->Typec.Gcc + 0x39004u));
        dp_u32 m_cbcr = READ_REGISTER_ULONG((volatile ULONG *)(c->Typec.Gcc + 0x39018u));
        dp_u32 a_cbcr = READ_REGISTER_ULONG((volatile ULONG *)(c->Typec.Gcc + 0x3908Cu));
        BOOLEAN usb30_on = ((gdscr & 0x80000000u) != 0u) &&
                           ((m_cbcr & 0x80000000u) == 0u) &&
                           ((a_cbcr & 0x80000000u) == 0u);
        if (usb30_on) {
            rep->Dwc3Mapped = 1u;
            rep->XhciUsbCmd       = READ_REGISTER_ULONG((volatile ULONG *)(c->Dwc3 + 0x0020u));
            rep->XhciUsbSts       = READ_REGISTER_ULONG((volatile ULONG *)(c->Dwc3 + 0x0024u));
            rep->XhciPortSc1      = READ_REGISTER_ULONG((volatile ULONG *)(c->Dwc3 + 0x0420u));
            rep->XhciPortSc2      = READ_REGISTER_ULONG((volatile ULONG *)(c->Dwc3 + 0x0430u));
            rep->Dwc3Gctl         = READ_REGISTER_ULONG((volatile ULONG *)(c->Dwc3 + 0xC110u));
            rep->Dwc3Gsts         = READ_REGISTER_ULONG((volatile ULONG *)(c->Dwc3 + 0xC118u));
            rep->Dwc3Gsnpsid      = READ_REGISTER_ULONG((volatile ULONG *)(c->Dwc3 + 0xC120u));
            rep->Dwc3Gusb2PhyCfg  = READ_REGISTER_ULONG((volatile ULONG *)(c->Dwc3 + 0xC200u));
            rep->Dwc3Gusb3PipeCtl = READ_REGISTER_ULONG((volatile ULONG *)(c->Dwc3 + 0xC2C0u));
            rep->Dwc3Dctl         = READ_REGISTER_ULONG((volatile ULONG *)(c->Dwc3 + 0xC704u));
            rep->Dwc3Dsts         = READ_REGISTER_ULONG((volatile ULONG *)(c->Dwc3 + 0xC70Cu));
        }
    }
}

static VOID EvtIoDeviceControl(WDFQUEUE queue, WDFREQUEST request, size_t out_len, size_t in_len, ULONG code) {
    DP_CONTEXT *c = DpContext(WdfIoQueueGetDevice(queue));

    if (code == DADA_POWER_STATUS_IOCTL) {
        if (out_len < sizeof(DADA_POWER_STATUS_REP)) {
            WdfRequestComplete(request, STATUS_BUFFER_TOO_SMALL);
            return;
        }
        DADA_POWER_STATUS_REP *rep = NULL;
        NTSTATUS st = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
        if (!NT_SUCCESS(st)) { WdfRequestComplete(request, st); return; }
        KIRQL irql;
        KeAcquireSpinLock(&c->StatusLock, &irql);
        *rep = c->Snapshot;
        KeReleaseSpinLock(&c->StatusLock, irql);
        WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, sizeof(*rep));
        return;
    }

    if (code == DADA_POWER_CTRL_IOCTL) {
        if (in_len < sizeof(DADA_POWER_CTRL_REQ)) {
            WdfRequestComplete(request, STATUS_BUFFER_TOO_SMALL);
            return;
        }
        DADA_POWER_CTRL_REQ *req = NULL;
        NTSTATUS st = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
        if (!NT_SUCCESS(st)) { WdfRequestComplete(request, st); return; }
        if (req->Cmd == DADA_CTRL_CMD_SET_AUTO_BUCK) {
            InterlockedExchange(&c->AutoBuckEnabled, req->Value ? 1 : 0);
        } else if (req->Cmd == DADA_CTRL_CMD_SET_SUSPEND) {
            InterlockedExchange(&c->ManualSuspend, req->Value ? 1 : 0);
        } else if (req->Cmd == DADA_CTRL_CMD_FORCE_RESYNC) {
            InterlockedExchange(&c->ForceResync, 1);
        } else if (req->Cmd == DADA_CTRL_CMD_FORCE_ORIENT) {
            InterlockedExchange(&c->ForcedOrient, (LONG)(req->Value <= 2u ? req->Value : 0u));
        } else if (req->Cmd == DADA_CTRL_CMD_SET_OTG_BOOST) {
            InterlockedExchange(&c->ManualOtgCmd, req->Value ? 2 : 1);
        } else if (req->Cmd == DADA_CTRL_CMD_SET_FAST_CHG) {
            InterlockedExchange(&c->FastChgEnabled, req->Value ? 1 : 0);
        } else if (req->Cmd == DADA_CTRL_CMD_SET_WLS_CHG) {
            InterlockedExchange(&c->WlsEnabled, req->Value ? 1 : 0);
        }
        KeSetEvent(&c->WakeEvent, IO_NO_INCREMENT, FALSE);
        WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, 0u);
        return;
    }

    if (code == DADA_POWER_PROBE_IOCTL) {
        DADA_POWER_PROBE_REQ *req = NULL;
        DADA_POWER_PROBE_REP *rep = NULL;
        dp_u32 flags = 0;
        if (in_len >= sizeof(*req)) {
            if (NT_SUCCESS(WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL))) {
                flags = req->Flags;
            }
        }
        if (out_len < sizeof(*rep)) {
            WdfRequestComplete(request, STATUS_BUFFER_TOO_SMALL);
            return;
        }
        NTSTATUS st = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
        if (!NT_SUCCESS(st)) { WdfRequestComplete(request, st); return; }
        WdfWaitLockAcquire(c->Lock, NULL);
        run_probe(c, flags, rep);
        WdfWaitLockRelease(c->Lock);
        WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, sizeof(*rep));
        return;
    }

    if (code == DADA_POWER_MCA_IOCTL) {
        if (in_len < sizeof(DADA_POWER_MCA_REQ) || out_len < sizeof(DADA_POWER_MCA_REP)) {
            WdfRequestComplete(request, STATUS_BUFFER_TOO_SMALL);
            return;
        }
        DADA_POWER_MCA_REQ *req = NULL;
        DADA_POWER_MCA_REP *rep = NULL;
        NTSTATUS st = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
        if (!NT_SUCCESS(st)) { WdfRequestComplete(request, st); return; }
        st = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
        if (!NT_SUCCESS(st)) { WdfRequestComplete(request, st); return; }

        WdfWaitLockAcquire(c->McaIoLock, NULL);
        LONG seq = InterlockedIncrement(&c->McaSeq);
        if (seq == 0) seq = InterlockedIncrement(&c->McaSeq);
        KeClearEvent(&c->McaDoneEvent);
        c->McaReq = *req;
        KeMemoryBarrier();
        InterlockedExchange(&c->McaPending, seq);
        KeSetEvent(&c->WakeEvent, IO_NO_INCREMENT, FALSE);
        ULONGLONG deadline = KeQueryInterruptTime() + 3000ULL * 10000ULL;
        BOOLEAN matched = FALSE;
        for (;;) {
            ULONGLONG now = KeQueryInterruptTime();
            if (now >= deadline) break;
            LARGE_INTEGER tmo;
            tmo.QuadPart = -(LONGLONG)(deadline - now);
            NTSTATUS wst = KeWaitForSingleObject(&c->McaDoneEvent, Executive, KernelMode, FALSE, &tmo);
            if (wst != STATUS_SUCCESS) break;
            if (InterlockedCompareExchange(&c->McaDoneSeq, 0, 0) == seq) {
                KeMemoryBarrier();
                *rep = c->McaRep;
                matched = TRUE;
                break;
            }
            /* Stale completion from an earlier timed-out request; keep waiting for our seq. */
            KeClearEvent(&c->McaDoneEvent);
            if (InterlockedCompareExchange(&c->McaDoneSeq, 0, 0) == seq) {
                KeMemoryBarrier();
                *rep = c->McaRep;
                matched = TRUE;
                break;
            }
        }
        if (!matched) {
            (VOID)InterlockedCompareExchange(&c->McaPending, 0, seq);
            RtlZeroMemory(rep, sizeof(*rep));
            rep->PropId = req->PropId;
            rep->RemoteRc = 0xDEAD0001u;
        }
        WdfWaitLockRelease(c->McaIoLock);
        WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, sizeof(*rep));
        return;
    }

    if (code == DADA_POWER_DP_IOCTL) {
        if (in_len < sizeof(DADA_POWER_DP_REQ) || out_len < sizeof(DADA_POWER_DP_REP)) {
            WdfRequestComplete(request, STATUS_BUFFER_TOO_SMALL);
            return;
        }
        DADA_POWER_DP_REQ *req = NULL;
        DADA_POWER_DP_REP *rep = NULL;
        NTSTATUS st = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
        if (!NT_SUCCESS(st)) { WdfRequestComplete(request, st); return; }
        st = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
        if (!NT_SUCCESS(st)) { WdfRequestComplete(request, st); return; }

        dp_i32 snap_cc_orient = 0;
        {
            KIRQL irql;
            KeAcquireSpinLock(&c->StatusLock, &irql);
            snap_cc_orient = c->Snapshot.TypecCcOrient;
            KeReleaseSpinLock(&c->StatusLock, irql);
        }

        WdfWaitLockAcquire(c->Lock, NULL);
        if (req->Op == DADA_DP_OP_PROBE) {
            DpHwProbe(&c->DpHw, &c->I2c3, c->Gpio152, rep);
        } else if (req->Op == DADA_DP_OP_SELFTEST_PLL) {
            DpHwSelfTestPll(&c->DpHw, &c->I2c3, c->Gpio152, rep);
        } else if (req->Op == DADA_DP_OP_SELFTEST_SBU) {
            DpHwSelfTestSbu(&c->DpHw, &c->I2c3, c->Gpio152, rep);
        } else if (req->Op == DADA_DP_OP_ENABLE_TPG) {
            BOOLEAN rev = (req->ReverseCc2 == 2u) ||
                          (req->ReverseCc2 == 0u && snap_cc_orient == 2);
            DpHwEnableTpg(&c->DpHw, &c->I2c3, rev, req->Lanes ? req->Lanes : 2u, rep);
        } else if (req->Op == DADA_DP_OP_DISABLE) {
            DpHwDisable(&c->DpHw, &c->I2c3);
            DpHwProbe(&c->DpHw, &c->I2c3, c->Gpio152, rep);
            rep->Op = DADA_DP_OP_DISABLE;
            rep->Ok = 1u;
        } else if (req->Op == DADA_DP_OP_DUMP_DPCD) {
            BOOLEAN rev = (req->ReverseCc2 == 2u) ||
                          (req->ReverseCc2 == 0u && snap_cc_orient == 2);
            DpHwDumpDpcd(&c->DpHw, &c->I2c3, rev, rep);
        } else {
            RtlZeroMemory(rep, sizeof(*rep));
        }
        WdfWaitLockRelease(c->Lock);
        WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, sizeof(*rep));
        return;
    }

    if (code == DADA_POWER_DP_VIDEO_IOCTL) {
        if (in_len < sizeof(DADA_POWER_DP_VIDEO_REQ) || out_len < sizeof(DADA_POWER_DP_VIDEO_REP)) {
            WdfRequestComplete(request, STATUS_BUFFER_TOO_SMALL);
            return;
        }
        DADA_POWER_DP_VIDEO_REQ *req = NULL;
        DADA_POWER_DP_VIDEO_REP *rep = NULL;
        NTSTATUS st = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
        if (!NT_SUCCESS(st)) { WdfRequestComplete(request, st); return; }
        st = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
        if (!NT_SUCCESS(st)) { WdfRequestComplete(request, st); return; }

        DADA_POWER_DP_VIDEO_REQ req_copy = *req;
        DADA_POWER_STATUS_REP snap_copy;
        BOOLEAN pan_hpd_known = FALSE;
        dp_u32 pan_hpd_state = 0u, pan_orient = 0xffu;
        {
            KIRQL irql;
            KeAcquireSpinLock(&c->StatusLock, &irql);
            snap_copy     = c->Snapshot;
            pan_hpd_known = c->PanHpdKnown;
            pan_hpd_state = c->PanHpdState;
            pan_orient    = c->PanOrient;
            KeReleaseSpinLock(&c->StatusLock, irql);
        }
        BOOLEAN snap_attached = (snap_copy.TypecCcOrient == 1 || snap_copy.TypecCcOrient == 2 ||
                                 snap_copy.UsbOnline != 0 || snap_copy.UcsiConnected != 0 ||
                                 snap_copy.PdDataRole == 2 || snap_copy.OtgBoostEnStat != 0);
        dp_u32 det_orient = 0u;
        if (pan_hpd_known) {
            if (pan_hpd_state != 0u && snap_attached) {
                if (pan_orient == 0u || pan_orient == 1u) {
                    det_orient = (pan_orient == 1u) ? 2u : 1u;
                } else if (snap_copy.TypecCcOrient == 1 || snap_copy.TypecCcOrient == 2) {
                    det_orient = (dp_u32)snap_copy.TypecCcOrient;
                }
            }
        } else if (snap_copy.TypecCcOrient == 1 || snap_copy.TypecCcOrient == 2) {
            det_orient = (dp_u32)snap_copy.TypecCcOrient;
        }
        if (req_copy.Op == DADA_DP_VID_OP_PROBE_EDID && req_copy.ReverseCc2 == 0u &&
            pan_hpd_known && pan_hpd_state == 0u) {
            RtlZeroMemory(rep, sizeof(*rep));
            rep->Size    = sizeof(*rep);
            rep->Version = DADA_POWER_ABI_VERSION;
            rep->Op      = DADA_DP_VID_OP_PROBE_EDID;
            rep->Ok      = 0u;
            WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, sizeof(*rep));
            return;
        }
        WdfWaitLockAcquire(c->Lock, NULL);
        if (det_orient == 0u && snap_attached && (!pan_hpd_known || pan_hpd_state != 0u) &&
            (c->Typec.ActiveOrient == 1u || c->Typec.ActiveOrient == 2u)) {
            det_orient = c->Typec.ActiveOrient;
        }
        DpHwVideoControl(&c->DpHw, &c->I2c3, det_orient, &req_copy, rep);
        WdfWaitLockRelease(c->Lock);
        WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, sizeof(*rep));
        return;
    }

    WdfRequestComplete(request, STATUS_INVALID_DEVICE_REQUEST);
}

static NTSTATUS EvtD0Entry(WDFDEVICE device, WDF_POWER_DEVICE_STATE prev) {
    UNREFERENCED_PARAMETER(prev);
    DP_CONTEXT *c = DpContext(device);
    c->I2c3.SdaBase  = map_io(TLMM_PIN_PHYS(44), 0x1000u, FALSE);
    c->I2c3.SclBase  = map_io(TLMM_PIN_PHYS(45), 0x1000u, FALSE);
    c->I2c3.SeBase   = map_io(QUP1_SE3_PHYS, 0x1000u, TRUE);
    c->I2c5.SdaBase  = map_io(TLMM_PIN_PHYS(52), 0x1000u, FALSE);
    c->I2c5.SclBase  = map_io(TLMM_PIN_PHYS(53), 0x1000u, FALSE);
    c->I2c5.SeBase   = map_io(QUP1_SE5_PHYS, 0x1000u, TRUE);
    c->I2c11.SdaBase = map_io(TLMM_PIN_PHYS(12), 0x1000u, FALSE);
    c->I2c11.SclBase = map_io(TLMM_PIN_PHYS(13), 0x1000u, FALSE);
    c->I2c11.SeBase  = map_io(QUP2_SE3_PHYS, 0x1000u, TRUE);
    c->Gpio57  = map_io(TLMM_PIN_PHYS(57),  0x1000u, TRUE);
    c->Gpio68  = map_io(TLMM_PIN_PHYS(68),  0x1000u, TRUE);
    c->Gpio69  = map_io(TLMM_PIN_PHYS(69),  0x1000u, TRUE);
    c->Gpio94  = map_io(TLMM_PIN_PHYS(94),  0x1000u, FALSE);
    c->Gpio110 = map_io(TLMM_PIN_PHYS(110), 0x1000u, FALSE);
    c->Gpio152 = map_io(TLMM_PIN_PHYS(152), 0x1000u, TRUE);
    c->Gpio196 = map_io(TLMM_PIN_PHYS(196), 0x1000u, TRUE);
    c->Dwc3    = map_io(DWC3_BASE_PHYS, DWC3_MAP_SIZE, TRUE);
    c->SpmiOk  = NT_SUCCESS(DpSpmiInit(&c->Spmi));

    DpPmicReset(&c->Pmic);
    (void)DpTypecInit(&c->Typec, &c->Spmi, c->SpmiOk);
    (void)DpHwInit(&c->DpHw);
    DpBuckInitState(&c->BuckState);
    DpFastChgInit(&c->FastChg);
    c->PanOrient = 0xffu;
    c->HasApplied = FALSE;
    c->SyncDone = FALSE;
    c->PanEnSent = FALSE;
    c->UcsiInitDone = FALSE;
    c->CpPrepared = FALSE;
    c->WlsFodApplied = FALSE;
    c->WlsAppliedIclMa = 0;
    InterlockedExchange(&c->Stopping, 0);
    KeClearEvent(&c->StopEvent);
    KeClearEvent(&c->WakeEvent);

    HANDLE th = NULL;
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, NULL, OBJ_KERNEL_HANDLE, NULL, NULL);
    NTSTATUS st = PsCreateSystemThread(&th, THREAD_ALL_ACCESS, &oa, NULL, NULL, DpWorkerThread, c);
    if (NT_SUCCESS(st)) {
        (void)ObReferenceObjectByHandle(th, THREAD_ALL_ACCESS, *PsThreadType, KernelMode, (PVOID *)&c->WorkerThread, NULL);
        ZwClose(th);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS EvtD0Exit(WDFDEVICE device, WDF_POWER_DEVICE_STATE target) {
    UNREFERENCED_PARAMETER(target);
    DP_CONTEXT *c = DpContext(device);

    InterlockedExchange(&c->Stopping, 1);
    KeSetEvent(&c->StopEvent, IO_NO_INCREMENT, FALSE);
    KeSetEvent(&c->WakeEvent, IO_NO_INCREMENT, FALSE);
    DpPmicCancelAll(&c->Pmic);
    if (c->WorkerThread) {
        (void)KeWaitForSingleObject(c->WorkerThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(c->WorkerThread);
        c->WorkerThread = NULL;
    }
    if (c->CpStopPending || c->CpNeedsStop) sc8585_shutdown_cp(c);
    DpPmicClose(&c->Pmic);

    DpHwDisable(&c->DpHw, &c->I2c3);
    DpHwUninit(&c->DpHw);
    DpTypecUninit(&c->Typec);
    if (c->SpmiOk) { DpSpmiUninit(&c->Spmi); c->SpmiOk = FALSE; }
    unmap_io(&c->Dwc3, DWC3_MAP_SIZE);
    unmap_io(&c->Gpio196, 0x1000u);
    unmap_io(&c->Gpio152, 0x1000u);
    unmap_io(&c->Gpio110, 0x1000u);
    unmap_io(&c->Gpio94,  0x1000u);
    unmap_io(&c->Gpio69,  0x1000u);
    unmap_io(&c->Gpio68,  0x1000u);
    unmap_io(&c->Gpio57,  0x1000u);
    unmap_io(&c->I2c11.SeBase,  0x1000u);
    unmap_io(&c->I2c11.SclBase, 0x1000u);
    unmap_io(&c->I2c11.SdaBase, 0x1000u);
    unmap_io(&c->I2c5.SeBase,   0x1000u);
    unmap_io(&c->I2c5.SclBase,  0x1000u);
    unmap_io(&c->I2c5.SdaBase,  0x1000u);
    unmap_io(&c->I2c3.SeBase,   0x1000u);
    unmap_io(&c->I2c3.SclBase,  0x1000u);
    unmap_io(&c->I2c3.SdaBase,  0x1000u);
    return STATUS_SUCCESS;
}

static NTSTATUS EvtDeviceAdd(WDFDRIVER driver, PWDFDEVICE_INIT init) {
    UNREFERENCED_PARAMETER(driver);
    DECLARE_CONST_UNICODE_STRING(nt_name, L"\\Device\\DadaPower");
    DECLARE_CONST_UNICODE_STRING(dos_name, L"\\DosDevices\\DadaPower");
    DECLARE_CONST_UNICODE_STRING(sddl, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)");

    WdfDeviceInitSetDeviceType(init, FILE_DEVICE_UNKNOWN);
    WdfDeviceInitSetIoType(init, WdfDeviceIoBuffered);
    NTSTATUS st = WdfDeviceInitAssignName(init, &nt_name);
    if (!NT_SUCCESS(st)) return st;
    st = WdfDeviceInitAssignSDDLString(init, &sddl);
    if (!NT_SUCCESS(st)) return st;

    WDF_PNPPOWER_EVENT_CALLBACKS pnp;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnp);
    pnp.EvtDeviceD0Entry = EvtD0Entry;
    pnp.EvtDeviceD0Exit  = EvtD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(init, &pnp);

    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, DP_CONTEXT);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    WDFDEVICE device = NULL;
    st = WdfDeviceCreate(&init, &attrs, &device);
    if (!NT_SUCCESS(st)) return st;

    DP_CONTEXT *c = DpContext(device);
    KeInitializeSpinLock(&c->StatusLock);
    KeInitializeEvent(&c->WakeEvent, NotificationEvent, FALSE);
    KeInitializeEvent(&c->StopEvent, NotificationEvent, FALSE);
    KeInitializeEvent(&c->McaDoneEvent, NotificationEvent, FALSE);
    c->AutoBuckEnabled = 1;
    c->ManualSuspend   = 0;
    c->FastChgEnabled  = 1;
    c->WlsEnabled      = 1;

    st = DpPmicCreate(&c->Pmic, device, &c->Stopping, &c->StopEvent);
    if (!NT_SUCCESS(st)) return st;

    WDF_OBJECT_ATTRIBUTES lock_attrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&lock_attrs);
    lock_attrs.ParentObject = device;
    st = WdfWaitLockCreate(&lock_attrs, &c->Lock);
    if (!NT_SUCCESS(st)) return st;
    st = WdfWaitLockCreate(&lock_attrs, &c->McaIoLock);
    if (!NT_SUCCESS(st)) return st;

    st = WdfDeviceCreateSymbolicLink(device, &dos_name);
    if (!NT_SUCCESS(st)) return st;

    WDF_IO_QUEUE_CONFIG qcfg;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qcfg, WdfIoQueueDispatchSequential);
    qcfg.EvtIoDeviceControl = EvtIoDeviceControl;
    return WdfIoQueueCreate(device, &qcfg, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
}

NTSTATUS DriverEntry(PDRIVER_OBJECT driver, PUNICODE_STRING path) {
    WDF_DRIVER_CONFIG cfg;
    WDF_DRIVER_CONFIG_INIT(&cfg, EvtDeviceAdd);
    cfg.DriverPoolTag = 'PdaD';
    return WdfDriverCreate(driver, path, WDF_NO_OBJECT_ATTRIBUTES, &cfg, WDF_NO_HANDLE);
}

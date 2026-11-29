/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Safe JEITA-guarded wired buck charging policy for Xiaomi 15 (dada).
 * Thresholds strictly match stock sm8750-xiaomi-dada-charging.dtsi (global JEITA). */
#include "buck_policy.h"

void DpBuckInitState(DP_BUCK_STATE *st) {
    if (!st) return;
    st->ColdLatched = 0u;
    st->HotLatched = 0u;
}

static dp_i32 icl_for_charger(dp_i32 real_type, dp_i32 typec_mode, dp_u32 ucsi_pwr_mode, dp_i32 bus_volt_mv) {
    switch (real_type) {
    case DP_CHG_SDP:
        return 500;
    case DP_CHG_CDP:
        return 1200;
    case DP_CHG_FLOAT:
        return 1000;
    case DP_CHG_DCP:
        return 2000;
    case DP_CHG_HVDCP2:
        return (bus_volt_mv > 7500) ? 1600 : 2000;
    case DP_CHG_HVDCP3:
    case DP_CHG_HVDCP3_B:
    case DP_CHG_HVDCP3P5:
        return 2000;
    case DP_CHG_TYPEC:
        if (typec_mode == DP_TYPEC_SINK_HIGH || ucsi_pwr_mode == 5u) return 2500;
        if (typec_mode == DP_TYPEC_SINK_MEDIUM || ucsi_pwr_mode == 4u) return 1500;
        return 2000;
    case DP_CHG_PD:
    case DP_CHG_PD_VERIFY:
    case DP_CHG_PPS:
        return (bus_volt_mv > 7500) ? 2000 : 2500;
    case DP_CHG_ACA:
    case DP_CHG_OCP:
    case DP_CHG_UNKNOWN:
    default:
        return 500;
    }
}

void DpBuckComputePolicy(DP_BUCK_STATE *st, const DP_BUCK_INPUT *in, DP_BUCK_TARGET *out) {
    if (!out) return;
    out->JeitaZone = DADA_JEITA_UNKNOWN;
    out->EnableCharging = 0u;
    out->InputSuspend = 0u;
    out->IclMa = 500;
    out->IchgMa = 0;
    out->VtermMv = 4480;
    out->ItermMa = 289;     /* stock dada: 259 + 30 mA */
    out->VindpmMv = 4400;   /* stock dada STATEGY_CHARGE_AICL_TH_4P4V */

    if (!in || !st) return;

    if (in->BusVoltMv > 7500) {
        out->VindpmMv = 8200;
    }

    if (in->ManualSuspend) {
        out->InputSuspend = 1u;
        out->EnableCharging = 0u;
        out->IclMa = 100;
        out->IchgMa = 0;
        return;
    }

    if (in->OtgActive || !in->UsbOnline) {
        out->InputSuspend = 0u;
        out->EnableCharging = 0u;
        out->IclMa = 500;
        out->IchgMa = 0;
        return;
    }

    /* When Phase 4 charge pump is actively supplying battery, keep buck ICL minimal. */
    if (in->FastChgActive) {
        out->InputSuspend = 0u;
        out->EnableCharging = 0u;
        out->IclMa = 100;
        out->IchgMa = 0;
        out->JeitaZone = DADA_JEITA_NORMAL;
        return;
    }

    out->IclMa = icl_for_charger(in->UsbRealType, in->TypecMode, in->UcsiPowerOpMode, in->BusVoltMv);

    /* Never blind-charge at high current if gauge temperature is unavailable. */
    if (!in->GaugeValid) {
        out->JeitaZone = DADA_JEITA_UNKNOWN;
        out->EnableCharging = 1u;
        out->IclMa = (out->IclMa > 500) ? 500 : out->IclMa;
        out->IchgMa = 500;
        out->VtermMv = 4200;
        return;
    }

    dp_i32 t = in->TbatDeciC;

    /* Hysteresis latch for cold (<0.0 C, recover >=2.0 C) and hot (>=55.0 C, recover <=52.0 C). */
    if (t < 0) st->ColdLatched = 1u;
    else if (t >= 20) st->ColdLatched = 0u;

    if (t >= 550) st->HotLatched = 1u;
    else if (t <= 520) st->HotLatched = 0u;

    if (st->ColdLatched) {
        out->JeitaZone = DADA_JEITA_COLD_STOP;
        out->EnableCharging = 0u;
        out->IchgMa = 0;
        out->IclMa = (out->IclMa > 500) ? 500 : out->IclMa;
        return;
    }
    if (st->HotLatched) {
        out->JeitaZone = DADA_JEITA_HOT_STOP;
        out->EnableCharging = 0u;
        out->IchgMa = 0;
        out->IclMa = (out->IclMa > 500) ? 500 : out->IclMa;
        return;
    }

    if (t < 50) {
        out->JeitaZone = DADA_JEITA_COOL_LOW;
        out->EnableCharging = 1u;
        out->IchgMa = (in->VbatMv >= 4200u) ? 750 : 1000;
        out->VtermMv = 4480;
    } else if (t < 100) {
        out->JeitaZone = DADA_JEITA_COOL_MID;
        out->EnableCharging = 1u;
        out->IchgMa = (in->VbatMv >= 4200u) ? 1000 : 1500;
        out->VtermMv = 4480;
    } else if (t < 150) {
        out->JeitaZone = DADA_JEITA_COOL_HIGH;
        out->EnableCharging = 1u;
        out->IchgMa = 2200;
        out->VtermMv = 4480;
    } else if (t < 450) {
        out->JeitaZone = DADA_JEITA_NORMAL;
        out->EnableCharging = 1u;
        out->IchgMa = 3500;
        out->VtermMv = 4480;
    } else if (t < 480) {
        out->JeitaZone = DADA_JEITA_WARM_LOW;
        out->EnableCharging = 1u;
        out->IchgMa = 2500;
        out->VtermMv = 4480;
    } else {
        /* 48.0 .. 55.0 C: reduced termination voltage 4060 mV */
        out->JeitaZone = DADA_JEITA_WARM_HIGH;
        out->VtermMv = 4060;
        if (in->VbatMv >= 4080u) {
            out->EnableCharging = 0u;
            out->IchgMa = 0;
        } else {
            out->EnableCharging = 1u;
            out->IchgMa = 2000;
        }
    }
}

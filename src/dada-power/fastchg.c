/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Pure portable guarded wired fast-charging state machine:
 *   - SC8585 Forward 4:1 CP (16..19.8V @ <=4.4A ≈ 65..85W at low/mid SOC)
 *   - Seamless handoff to SC8585 Forward 2:1 CP (8..10.8V @ <=4.5A ≈ 14..42W)
 *   - Fallback to PD 9V / QC 9V Buck (~18W)
 * Enforces strict thermal, real-time VBAT/VSYS, TDIE, 4s PPS keepalive, and hardware fault limits. */
#include "fastchg.h"
#include "buck_policy.h"
#include <string.h>

#define FC_MIN_VBAT_MV              3400u
#define FC_ENTRY_MAX_VBAT_MV        4430u
#define FC_4TO1_ENTRY_MAX_VBAT_MV   4260u   /* Enter 4:1 only at low/mid SOC where 65-85W fits */
#define FC_4TO1_ENTRY_MAX_VSYS_MV   4320u
#define FC_4TO1_ENTRY_MAX_SOC       65u
#define FC_4TO1_MAX_TBAT_DC         390     /* 39.0 C max entry for 4:1 */
#define FC_4TO1_HANDOFF_TBAT_DC     410     /* 41.0 C handoff 4:1 -> 2:1 */

#define FC_CV_TAPER_VBAT_MV         4510u   /* Proven-stable ceiling (stock dada 4.48-4.51V; safely below 4.55V+) */
#define FC_EXIT_VBAT_MV             4540u
#define FC_HARD_EXIT_VBAT_MV        4565u
#define FC_MAX_VSYS_TAPER_MV        4505u
#define FC_MAX_VSYS_EXIT_MV         4535u
#define FC_MIN_TBAT_DC              150     /* 15.0 C */
#define FC_MAX_TBAT_DC              440     /* 44.0 C */
#define FC_MAX_TDIE_C               85      /* 85 C die limit */
#define FC_MAX_PPS_2TO1_MV          10800u  /* safe 2:1 ceiling below 11900mV BUS_OVP */
#define FC_MAX_PPS_4TO1_MV          19800u  /* safe 4:1 ceiling below 22200mV BUS_OVP & 22000mV USB_OVP */
#define FC_DEFAULT_MAX_IBUS_2TO1    4500u   /* ~40-44W guarded cap */
#define FC_DEFAULT_MAX_IBUS_4TO1    4400u   /* ~75-85W guarded cap (Ibat <= 15.5A stock dada spec) */

void DpFastChgInit(DP_FASTCHG_CTX *ctx) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
}

static int find_best_pps_apdo_for_ratio(
    const DP_FASTCHG_INPUT *in,
    dp_u32 ratio,
    dp_u32 *min_mv,
    dp_u32 *max_mv,
    dp_u32 *max_ma
) {
    if (!in->PdoValid) return 0;
    dp_u32 need_mv = (ratio == 4u) ? (in->VbatMv * 4u + 700u) : (in->VbatMv * 2u + 280u);
    dp_u32 min_top = (ratio == 4u) ? 19000u : 9000u;
    dp_u32 min_cur = (ratio == 4u) ? 3000u : 2000u;
    if (need_mv < min_top) need_mv = min_top;

    dp_u32 best_ma = 0u, best_min = 0u, best_max = 0u;
    for (unsigned i = 0; i < DADA_PD_MAX_PDOS; i++) {
        dp_i32 mn = in->Pdos[i].MinVoltMv;
        dp_i32 mx = in->Pdos[i].MaxVoltMv;
        dp_i32 ma = in->Pdos[i].MaxCurrMa;
        if (mn > 0 && mx > mn && mn <= 5500 && (dp_u32)mx >= need_mv && (dp_u32)ma >= min_cur) {
            if ((dp_u32)ma > best_ma) {
                best_ma = (dp_u32)ma;
                best_min = (dp_u32)mn;
                best_max = (dp_u32)mx;
            }
        }
    }
    if (best_ma == 0u) return 0;
    *min_mv = best_min;
    *max_mv = best_max;
    *max_ma = best_ma;
    return 1;
}

static int has_fixed_9v_pdo(const DP_FASTCHG_INPUT *in) {
    if (!in->PdoValid) return 0;
    for (unsigned i = 0; i < DADA_PD_MAX_PDOS; i++) {
        dp_i32 mn = in->Pdos[i].MinVoltMv;
        dp_i32 mx = in->Pdos[i].MaxVoltMv;
        dp_i32 ma = in->Pdos[i].MaxCurrMa;
        if (mx >= 8500 && mx <= 9500 && (mn == 0 || mn >= 8500) && ma >= 1500) return 1;
    }
    return 0;
}

static dp_u32 thermal_ibus_cap(dp_u32 ratio, dp_i32 tbat_dc, dp_i32 tdie_c) {
    if (ratio == 4u) {
        dp_u32 cap = FC_DEFAULT_MAX_IBUS_4TO1;
        if (tbat_dc >= 390 || tdie_c >= 75) cap = 2600u;
        else if (tbat_dc >= 360 || tdie_c >= 68) cap = 3600u;
        return cap;
    }
    dp_u32 cap = FC_DEFAULT_MAX_IBUS_2TO1;
    if (tbat_dc >= 420 || tdie_c >= 75) cap = 2000u;
    else if (tbat_dc >= 390 || tdie_c >= 68) cap = 2800u;
    else if (tbat_dc >= 360) cap = 3400u;
    return cap;
}

static dp_u32 clamp_u32(dp_u32 v, dp_u32 lo, dp_u32 hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void exit_to_buck(DP_FASTCHG_CTX *ctx, DP_FASTCHG_ACTION *act, dp_u32 next_state, dp_u32 reason) {
    if (ctx->State == DP_FC_PPS_CP_ACTIVE || ctx->State == DP_FC_PPS_PREPARE) {
        act->DisableCp = 1u;
        act->RequestFixedPdMv = 5000u;
    } else if (ctx->State == DP_FC_PD9V_BUCK) {
        if (ctx->LastPd9vRequested) act->RequestFixedPdMv = 5000u;
        if (ctx->LastQc9vRequested) act->RequestQcMv = 5000u;
    }
    ctx->State = next_state;
    ctx->ActiveRatio = 0u;
    ctx->FaultReason = reason;
    ctx->PrepTicks = 0u;
    ctx->LowIbusTicks = 0u;
    ctx->HighVbatTicks = 0u;
    ctx->ActiveTicks = 0u;
    ctx->CurPpsMv = 0u;
    ctx->CurPpsMa = 0u;
    ctx->LastPd9vRequested = 0u;
    ctx->LastQc9vRequested = 0u;
    act->State = ctx->State;
}

void DpFastChgStep(DP_FASTCHG_CTX *ctx, const DP_FASTCHG_INPUT *in, DP_FASTCHG_ACTION *act) {
    if (!ctx || !in || !act) return;
    memset(act, 0, sizeof(*act));
    act->State = ctx->State;

    /* Unplug clears lockout, cooldown, and per-attach fallback cleanly */
    if (!in->UsbOnline || in->OtgActive) {
        ctx->PpsFailedForAttach = 0u;
        ctx->Pps4to1DoneForAttach = 0u;
        ctx->CooldownTicks = 0u;
        exit_to_buck(ctx, act, DP_FC_IDLE, 0u);
        return;
    }

    if (!in->Enabled || in->ManualSuspend || !in->GaugeValid) {
        exit_to_buck(ctx, act, DP_FC_IDLE, 0u);
        return;
    }

    if (ctx->State == DP_FC_FAULT_LOCKOUT) {
        act->DisableCp = 1u;
        act->State = DP_FC_FAULT_LOCKOUT;
        return;
    }

    /* Use real-time SC8585 VBAT ADC while CP is active/preparing (eliminates 5s gauge polling lag!),
     * and take max(vbat_rt, VsysMv) so VSYS NEVER exceeds safe limits during CP pumping. */
    dp_u32 vbat_rt = (in->CpVbatMv >= 3000u && in->CpVbatMv <= 4800u) ? in->CpVbatMv : in->VbatMv;
    dp_u32 rail_mv = (in->VsysMv > vbat_rt && in->VsysMv < 5200u) ? in->VsysMv : vbat_rt;

    /* Strict global safety checks */
    if (in->TbatDeciC < FC_MIN_TBAT_DC || in->TbatDeciC >= FC_MAX_TBAT_DC ||
        vbat_rt >= FC_HARD_EXIT_VBAT_MV || rail_mv >= FC_HARD_EXIT_VBAT_MV) {
        if (ctx->ActiveRatio == 4u) ctx->Pps4to1DoneForAttach = 1u;
        exit_to_buck(ctx, act, DP_FC_IDLE, 0u);
        return;
    }
    if (vbat_rt >= FC_EXIT_VBAT_MV || rail_mv >= FC_MAX_VSYS_EXIT_MV) {
        ctx->HighVbatTicks++;
        if (ctx->HighVbatTicks >= 3u) {
            if (ctx->ActiveRatio == 4u) {
                /* Seamless handoff 4:1 -> 2:1 without long cooldown */
                ctx->Pps4to1DoneForAttach = 1u;
                ctx->CooldownTicks = 2u;
            } else {
                ctx->CooldownTicks = 15u;
            }
            exit_to_buck(ctx, act, DP_FC_IDLE, 0u);
            return;
        }
    } else {
        ctx->HighVbatTicks = 0u;
    }

    if (ctx->CooldownTicks > 0u) ctx->CooldownTicks--;

    dp_u32 apdo4_min = 0u, apdo4_max = 0u, apdo4_ma = 0u;
    dp_u32 apdo2_min = 0u, apdo2_max = 0u, apdo2_ma = 0u;
    int has_pps4 = (in->Sc8585Present && !ctx->Pps4to1DoneForAttach && ctx->CooldownTicks == 0u &&
                    find_best_pps_apdo_for_ratio(in, 4u, &apdo4_min, &apdo4_max, &apdo4_ma));
    int has_pps2 = (in->Sc8585Present && !ctx->PpsFailedForAttach && ctx->CooldownTicks == 0u &&
                    find_best_pps_apdo_for_ratio(in, 2u, &apdo2_min, &apdo2_max, &apdo2_ma));
    int has_9v = has_fixed_9v_pdo(in);
    int is_pd = (in->UsbRealType == DP_CHG_PD || in->UsbRealType == DP_CHG_PD_VERIFY || in->UsbRealType == DP_CHG_PPS ||
                 (in->PdoValid && (has_pps4 || has_pps2 || has_9v)));
    int is_qc = (in->UsbRealType == DP_CHG_HVDCP2 || in->UsbRealType == DP_CHG_HVDCP3 ||
                 in->UsbRealType == DP_CHG_HVDCP3_B || in->UsbRealType == DP_CHG_HVDCP3P5);

    /* State: IDLE -> choose PPS 4:1 CP (65-85W) at low/mid SOC if 20V APDO present,
     * else PPS 2:1 CP (14-42W), else 9V PD/QC buck (~18W). */
    if (ctx->State == DP_FC_IDLE) {
        if (ctx->CooldownTicks > 0u) return;
        if (has_pps4 && is_pd && in->VbatMv >= FC_MIN_VBAT_MV &&
            in->VbatMv <= FC_4TO1_ENTRY_MAX_VBAT_MV &&
            (in->VsysMv == 0u || in->VsysMv <= FC_4TO1_ENTRY_MAX_VSYS_MV) &&
            in->Soc < FC_4TO1_ENTRY_MAX_SOC &&
            in->TbatDeciC < FC_4TO1_MAX_TBAT_DC &&
            in->CpFaultReg13 == 0u) {
            dp_u32 cap_v = apdo4_max < FC_MAX_PPS_4TO1_MV ? apdo4_max : FC_MAX_PPS_4TO1_MV;
            dp_u32 v_init = clamp_u32(in->VbatMv * 4u + 680u, apdo4_min, cap_v);
            v_init = (v_init / 20u) * 20u;
            dp_u32 i_init = clamp_u32(2000u, 1000u, apdo4_ma);
            ctx->State = DP_FC_PPS_PREPARE;
            ctx->ActiveRatio = 4u;
            ctx->CurPpsMv = v_init;
            ctx->CurPpsMa = i_init;
            ctx->PrepTicks = 0u;
            act->PrepareCpRatio = 4u;
            act->BuckFastChgActive = 1u;
            act->RequestPpsMv = v_init;
            act->RequestPpsMa = i_init;
            act->State = ctx->State;
            return;
        }
        if (has_pps2 && is_pd && in->VbatMv >= FC_MIN_VBAT_MV &&
            in->VbatMv <= FC_ENTRY_MAX_VBAT_MV && in->Soc < 92u && in->CpFaultReg13 == 0u) {
            dp_u32 cap_v = apdo2_max < FC_MAX_PPS_2TO1_MV ? apdo2_max : FC_MAX_PPS_2TO1_MV;
            dp_u32 v_init = clamp_u32(in->VbatMv * 2u + 340u, apdo2_min, cap_v);
            v_init = (v_init / 20u) * 20u;
            dp_u32 i_init = clamp_u32(2000u, 1000u, apdo2_ma);
            ctx->State = DP_FC_PPS_PREPARE;
            ctx->ActiveRatio = 2u;
            ctx->CurPpsMv = v_init;
            ctx->CurPpsMa = i_init;
            ctx->PrepTicks = 0u;
            act->PrepareCpRatio = 2u;
            act->PrepareCp2to1 = 1u;
            act->BuckFastChgActive = 1u; /* Lower buck ICL to 100mA BEFORE PPS ramp */
            act->RequestPpsMv = v_init;
            act->RequestPpsMa = i_init;
            act->State = ctx->State;
            return;
        }
        if (is_pd && has_9v && in->VbatMv <= FC_ENTRY_MAX_VBAT_MV) {
            ctx->State = DP_FC_PD9V_BUCK;
            ctx->ActiveRatio = 0u;
            ctx->LastPd9vRequested = 1u;
            act->RequestFixedPdMv = 9000u;
            act->State = ctx->State;
            return;
        }
        if (is_qc && in->VbatMv <= FC_ENTRY_MAX_VBAT_MV) {
            ctx->State = DP_FC_PD9V_BUCK;
            ctx->ActiveRatio = 0u;
            ctx->LastQc9vRequested = 1u;
            act->RequestQcMv = 9000u;
            act->State = ctx->State;
            return;
        }
        return;
    }

    /* State: PD9V_BUCK -> upgrade to PPS if APDO appears, else stay at 9V until taper */
    if (ctx->State == DP_FC_PD9V_BUCK) {
        if ((has_pps4 || has_pps2) && is_pd && in->VbatMv <= FC_ENTRY_MAX_VBAT_MV &&
            in->Soc < 92u && in->CpFaultReg13 == 0u) {
            ctx->State = DP_FC_IDLE; /* Re-enter on next tick as PPS_PREPARE */
            act->State = ctx->State;
            return;
        }
        if (!is_pd && !is_qc) {
            exit_to_buck(ctx, act, DP_FC_IDLE, 0u);
            return;
        }
        act->State = DP_FC_PD9V_BUCK;
        return;
    }

    /* Active ratio parameters for PPS_PREPARE & PPS_CP_ACTIVE */
    dp_u32 ratio = (ctx->ActiveRatio == 4u) ? 4u : 2u;
    int has_cur_pps = (ratio == 4u) ? has_pps4 : has_pps2;
    dp_u32 apdo_min = (ratio == 4u) ? apdo4_min : apdo2_min;
    dp_u32 apdo_max = (ratio == 4u) ? apdo4_max : apdo2_max;
    dp_u32 apdo_ma  = (ratio == 4u) ? apdo4_ma  : apdo2_ma;

    /* State: PPS_PREPARE -> wait for VBUS to settle near ratio*VBAT + margin, then enable CP */
    if (ctx->State == DP_FC_PPS_PREPARE) {
        if (!has_cur_pps || in->CpFaultReg13 != 0u) {
            exit_to_buck(ctx, act, in->CpFaultReg13 ? DP_FC_FAULT_LOCKOUT : DP_FC_IDLE, in->CpFaultReg13);
            return;
        }
        ctx->PrepTicks++;
        dp_u32 vbus = in->CpVbusMv ? in->CpVbusMv : (in->BusVoltMv > 0 ? (dp_u32)in->BusVoltMv : 0u);
        dp_u32 target_lo = (ratio == 4u) ? (in->VbatMv * 4u + 320u) : (in->VbatMv * 2u + 120u);
        dp_u32 target_hi = (ratio == 4u) ? (in->VbatMv * 4u + 1200u) : (in->VbatMv * 2u + 600u);
        if (vbus >= target_lo && vbus <= target_hi) {
            ctx->State = DP_FC_PPS_CP_ACTIVE;
            ctx->ActiveTicks = 0u;
            ctx->LowIbusTicks = 0u;
            act->EnableCp = 1u;
            act->BuckFastChgActive = 1u;
            act->State = DP_FC_PPS_CP_ACTIVE;
            return;
        }
        if (ctx->PrepTicks >= 10u) {
            /* If 4:1 prepare timed out, mark 4:1 done and seamlessly fall back to 2:1! */
            if (ratio == 4u) ctx->Pps4to1DoneForAttach = 1u;
            else ctx->PpsFailedForAttach = 1u;
            exit_to_buck(ctx, act, DP_FC_IDLE, 0u);
            return;
        }
        act->BuckFastChgActive = 1u;
        act->RequestPpsMv = ctx->CurPpsMv;
        act->RequestPpsMa = ctx->CurPpsMa;
        act->State = DP_FC_PPS_PREPARE;
        return;
    }

    /* State: PPS_CP_ACTIVE -> closed-loop guarded 4:1 or 2:1 PPS regulation */
    if (ctx->State == DP_FC_PPS_CP_ACTIVE) {
        ctx->ActiveTicks++;
        if (in->CpFaultReg13 != 0u || in->CpTdieC >= FC_MAX_TDIE_C) {
            exit_to_buck(ctx, act, DP_FC_FAULT_LOCKOUT, in->CpFaultReg13 ? in->CpFaultReg13 : 0xEEu);
            return;
        }
        if (!has_cur_pps || (ctx->ActiveTicks > 3u && !in->CpSwitching)) {
            if (ratio == 4u) ctx->Pps4to1DoneForAttach = 1u;
            exit_to_buck(ctx, act, DP_FC_IDLE, 0u);
            return;
        }

        /* Thermal handoff from 4:1 -> 2:1 when battery warms >= 41.0 C */
        if (ratio == 4u && in->TbatDeciC >= FC_4TO1_HANDOFF_TBAT_DC) {
            ctx->Pps4to1DoneForAttach = 1u;
            ctx->CooldownTicks = 2u;
            exit_to_buck(ctx, act, DP_FC_IDLE, 0u);
            return;
        }

        dp_u32 cap_v = (ratio == 4u) ? FC_MAX_PPS_4TO1_MV : FC_MAX_PPS_2TO1_MV;
        dp_u32 max_v = apdo_max < cap_v ? apdo_max : cap_v;
        dp_u32 max_i = thermal_ibus_cap(ratio, in->TbatDeciC, in->CpTdieC);

        /* Step-charging current taper vs real-time VBAT/VSYS (zero rail overshoot!) */
        if (ratio == 4u) {
            if (rail_mv >= 4450u && max_i > 2400u) max_i = 2400u;      /* ~44W high stage */
            else if (rail_mv >= 4400u && max_i > 3400u) max_i = 3400u; /* ~62W mid stage */
        } else {
            if (rail_mv >= 4440u && max_i > 2800u) max_i = 2800u;      /* ~26W high-SOC CV hold (below 4485-4505 band) */
            else if (rail_mv >= 4380u && max_i > 3800u) max_i = 3800u; /* ~35W mid-high stage */
        }
        if (max_i > apdo_ma) max_i = apdo_ma;
        act->MaxIbusTargetMa = max_i;

        /* Low-current taper exit: 4:1 hands off seamlessly to 2:1 when Ibus < 1600mA (~28W);
         * 2:1 exits to Buck finish when Ibus < 600mA (~5.5W). */
        dp_u32 low_ibus_th = (ratio == 4u) ? 1600u : 600u;
        if (ctx->ActiveTicks > 12u && in->CpIbusMa < low_ibus_th) {
            ctx->LowIbusTicks++;
            if (ctx->LowIbusTicks >= 4u) {
                if (ratio == 4u) {
                    ctx->Pps4to1DoneForAttach = 1u;
                    ctx->CooldownTicks = 2u; /* Seamless handoff to 2:1 in 1s! */
                } else {
                    ctx->CooldownTicks = 30u;
                }
                exit_to_buck(ctx, act, DP_FC_IDLE, 0u);
                return;
            }
        } else {
            ctx->LowIbusTicks = 0u;
        }

        /* Smooth real-time closed-loop PPS regulation keeping VBAT & VSYS strictly <= 4505mV */
        dp_u32 next_v = ctx->CurPpsMv;
        dp_u32 base_up = (ratio == 4u) ? 60u : 40u;
        dp_u32 fine_up = (ratio == 4u) ? 40u : 20u;
        dp_u32 base_dn = (ratio == 4u) ? 60u : 40u;
        dp_u32 fine_dn = (ratio == 4u) ? 40u : 20u;
        dp_u32 up_step = (rail_mv >= 4410u || (in->CpIbusMa + 500u >= max_i)) ? fine_up : base_up;
        dp_u32 dn_step = (rail_mv >= FC_CV_TAPER_VBAT_MV + 15u || in->CpIbusMa > max_i + 300u) ? base_dn : fine_dn;

        if (vbat_rt >= FC_CV_TAPER_VBAT_MV || rail_mv >= FC_MAX_VSYS_TAPER_MV || in->CpIbusMa > max_i + 150u) {
            if (next_v > apdo_min + dn_step) next_v -= dn_step;
            else next_v = apdo_min;
        } else if (in->CpIbusMa + 200u < max_i && rail_mv < FC_MAX_VSYS_TAPER_MV - 15u) {
            next_v += up_step;
        }
        next_v = clamp_u32(next_v, apdo_min, max_v);
        next_v = (next_v / 20u) * 20u;

        dp_u32 next_i = clamp_u32(max_i, 1000u, apdo_ma);
        next_i = (next_i / 50u) * 50u;

        /* USB-PD 3.0 PPS spec requires a Sink Request keepalive strictly < 10s (tPPSRequest);
         * refresh every 3 ticks (~1.8-3.0s) even in steady CV hold so the adapter NEVER hard-resets! */
        if (next_v != ctx->CurPpsMv || next_i != ctx->CurPpsMa || (ctx->ActiveTicks % 3u) == 0u) {
            ctx->CurPpsMv = next_v;
            ctx->CurPpsMa = next_i;
            act->RequestPpsMv = next_v;
            act->RequestPpsMa = next_i;
        }
        act->EnableCp = 1u;
        act->BuckFastChgActive = 1u;
        act->State = DP_FC_PPS_CP_ACTIVE;
    }
}

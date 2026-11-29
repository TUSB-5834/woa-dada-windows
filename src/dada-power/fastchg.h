/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_POWER_FASTCHG_H
#define DADA_POWER_FASTCHG_H

#include "abi.h"

/* Wired fast charging states */
enum {
    DP_FC_IDLE          = 0,
    DP_FC_PD9V_BUCK     = 1,    /* 9V fixed PD or QC buck fast charge (~18W) */
    DP_FC_PPS_PREPARE   = 2,    /* Matching PPS voltage to 2*VBAT+260mV before CP on */
    DP_FC_PPS_CP_ACTIVE = 3,    /* SC8585 2:1 charge pump running (up to ~40W guarded) */
    DP_FC_FAULT_LOCKOUT = 4     /* Latched fault until USB unplug/replug */
};

typedef struct {
    dp_u32 Enabled;
    dp_u32 UsbOnline;
    dp_i32 UsbRealType;
    dp_u32 OtgActive;
    dp_u32 ManualSuspend;
    dp_u32 GaugeValid;
    dp_u32 VbatMv;
    dp_u32 VsysMv;              /* Live PMIC VSYS rail (must stay <= 4460mV to protect UFS/PMIC!) */
    dp_i32 IbatMa;
    dp_u32 Soc;
    dp_i32 TbatDeciC;           /* tenths of deg C */
    dp_i32 BusVoltMv;
    dp_i32 BusCurrMa;

    dp_u32 PdoValid;
    DADA_PD_PDO Pdos[DADA_PD_MAX_PDOS];

    dp_u32 Sc8585Present;
    dp_u32 CpSwitching;
    dp_u32 CpVbusMv;
    dp_u32 CpIbusMa;
    dp_u32 CpVbatMv;            /* Real-time SC8585 12-bit VBAT ADC (no 5s gauge lag!) */
    dp_i32 CpTdieC;
    dp_u8  CpFaultReg13;
} DP_FASTCHG_INPUT;

typedef struct {
    dp_u32 State;
    dp_u32 RequestFixedPdMv;    /* >0: write PD_PROP_FIXED_PD_VOLT */
    dp_u32 RequestQcMv;         /* >0: write SUBPMIC_PROP_QC_VOLT */
    dp_u32 RequestPpsMv;        /* >0: write PD_PROP_SELECT_PPS_PDO */
    dp_u32 RequestPpsMa;
    dp_u32 PrepareCpRatio;      /* 2: prepare SC8585 2:1; 4: prepare SC8585 4:1 */
    dp_u32 PrepareCp2to1;       /* legacy alias: 1 when PrepareCpRatio == 2 */
    dp_u32 EnableCp;            /* 1: CP should be switching */
    dp_u32 DisableCp;           /* 1: force CP off */
    dp_u32 BuckFastChgActive;   /* 1: tell buck_policy CP owns current */
    dp_u32 MaxIbusTargetMa;
} DP_FASTCHG_ACTION;

typedef struct {
    dp_u32 State;
    dp_u32 ActiveRatio;         /* 0=none, 2=2:1 CP, 4=4:1 CP (65-85W) */
    dp_u32 CurPpsMv;
    dp_u32 CurPpsMa;
    dp_u32 PrepTicks;
    dp_u32 LowIbusTicks;
    dp_u32 HighVbatTicks;
    dp_u32 CooldownTicks;
    dp_u32 ActiveTicks;
    dp_u32 FaultReason;
    dp_u32 LastPd9vRequested;
    dp_u32 LastQc9vRequested;
    dp_u32 PpsFailedForAttach;  /* Set if 2:1 PPS prepare timed out; fall back to PD 9V until replug */
    dp_u32 Pps4to1DoneForAttach;/* Set when 4:1 hands off to 2:1 (or fails prepare); cleared on unplug */
} DP_FASTCHG_CTX;

void DpFastChgInit(DP_FASTCHG_CTX *ctx);
void DpFastChgStep(DP_FASTCHG_CTX *ctx, const DP_FASTCHG_INPUT *in, DP_FASTCHG_ACTION *act);

#endif

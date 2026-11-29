/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_POWER_BUCK_POLICY_H
#define DADA_POWER_BUCK_POLICY_H

#include "abi.h"

/* Xiaomi MCA charger types (enum xm_charger_type) */
enum {
    DP_CHG_UNKNOWN   = 0,
    DP_CHG_SDP       = 1,
    DP_CHG_CDP       = 2,
    DP_CHG_DCP       = 3,
    DP_CHG_FLOAT     = 4,
    DP_CHG_HVDCP2    = 5,
    DP_CHG_HVDCP3    = 6,
    DP_CHG_HVDCP3_B  = 7,
    DP_CHG_HVDCP3P5  = 8,
    DP_CHG_TYPEC     = 9,
    DP_CHG_PD        = 10,
    DP_CHG_PD_VERIFY = 11,
    DP_CHG_PPS       = 12,
    DP_CHG_ACA       = 14,
    DP_CHG_OCP       = 15
};

/* Type-C CC sink modes from ADSP PD_PROP_TYPEC_MODE (0x21015) */
enum {
    DP_TYPEC_NONE            = 0,
    DP_TYPEC_SINK_DEFAULT    = 1,
    DP_TYPEC_SINK_MEDIUM     = 2, /* 1.5A */
    DP_TYPEC_SINK_HIGH       = 3  /* 3.0A */
};

typedef struct {
    dp_u32 UsbOnline;
    dp_i32 UsbRealType;
    dp_i32 TypecMode;
    dp_u32 UcsiPowerOpMode; /* UCSI PowerOpMode bits 0..2: 3=PD, 4=1.5A, 5=3.0A */
    dp_i32 BusVoltMv;
    dp_u32 GaugeValid;
    dp_u32 VbatMv;
    dp_i32 TbatDeciC;       /* tenths of deg C */
    dp_u32 OtgActive;
    dp_u32 ManualSuspend;
    dp_u32 FastChgActive;   /* Phase 4: CP taking charge current */
} DP_BUCK_INPUT;

typedef struct {
    dp_u32 JeitaZone;
    dp_u32 EnableCharging;
    dp_u32 InputSuspend;
    dp_i32 IclMa;
    dp_i32 IchgMa;
    dp_i32 VtermMv;
    dp_i32 ItermMa;
    dp_i32 VindpmMv;
} DP_BUCK_TARGET;

typedef struct {
    dp_u32 ColdLatched;
    dp_u32 HotLatched;
} DP_BUCK_STATE;

void DpBuckInitState(DP_BUCK_STATE *st);
void DpBuckComputePolicy(DP_BUCK_STATE *st, const DP_BUCK_INPUT *in, DP_BUCK_TARGET *out);

#endif

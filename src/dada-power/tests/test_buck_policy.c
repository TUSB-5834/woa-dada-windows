/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Host ASan+UBSan unit test for Xiaomi 15 JEITA + buck charging policy. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "buck_policy.h"

static DP_BUCK_INPUT base_input(void) {
    DP_BUCK_INPUT in;
    memset(&in, 0, sizeof(in));
    in.UsbOnline = 1;
    in.UsbRealType = DP_CHG_TYPEC;
    in.TypecMode = DP_TYPEC_SINK_MEDIUM;
    in.BusVoltMv = 5000;
    in.GaugeValid = 1;
    in.VbatMv = 3900;
    in.TbatDeciC = 300; /* 30.0 C */
    return in;
}

int main(void) {
    DP_BUCK_STATE st;
    DP_BUCK_TARGET tgt;
    DP_BUCK_INPUT in;

    /* 1. Normal room temp TYPEC 1.5A */
    DpBuckInitState(&st);
    in = base_input();
    DpBuckComputePolicy(&st, &in, &tgt);
    assert(tgt.JeitaZone == DADA_JEITA_NORMAL);
    assert(tgt.EnableCharging == 1 && tgt.InputSuspend == 0);
    assert(tgt.IclMa == 1500 && tgt.IchgMa == 3500 && tgt.VtermMv == 4480 && tgt.ItermMa == 289);
    assert(tgt.VindpmMv == 4400);

    /* 2. Charger type ICL table */
    in.UsbRealType = DP_CHG_SDP;
    DpBuckComputePolicy(&st, &in, &tgt);
    assert(tgt.IclMa == 500);
    in.UsbRealType = DP_CHG_CDP;
    DpBuckComputePolicy(&st, &in, &tgt);
    assert(tgt.IclMa == 1200);
    in.UsbRealType = DP_CHG_FLOAT;
    DpBuckComputePolicy(&st, &in, &tgt);
    assert(tgt.IclMa == 1000);
    in.UsbRealType = DP_CHG_PD;
    in.BusVoltMv = 9000;
    DpBuckComputePolicy(&st, &in, &tgt);
    assert(tgt.IclMa == 2000 && tgt.VindpmMv == 8200);
    in.UsbRealType = DP_CHG_TYPEC;
    in.TypecMode = DP_TYPEC_SINK_HIGH;
    in.BusVoltMv = 5000;
    DpBuckComputePolicy(&st, &in, &tgt);
    assert(tgt.IclMa == 2500 && tgt.VindpmMv == 4400);

    /* 3. Cold stop & hysteresis (<0 C latches, stays stopped at 1.0 C, recovers at 2.0 C) */
    DpBuckInitState(&st);
    in = base_input();
    in.TbatDeciC = -5;
    DpBuckComputePolicy(&st, &in, &tgt);
    assert(tgt.JeitaZone == DADA_JEITA_COLD_STOP && tgt.EnableCharging == 0 && tgt.IchgMa == 0);
    in.TbatDeciC = 10;
    DpBuckComputePolicy(&st, &in, &tgt);
    assert(tgt.JeitaZone == DADA_JEITA_COLD_STOP && tgt.EnableCharging == 0);
    in.TbatDeciC = 20;
    DpBuckComputePolicy(&st, &in, &tgt);
    assert(tgt.JeitaZone == DADA_JEITA_COOL_LOW && tgt.EnableCharging == 1 && tgt.IchgMa == 1000);
    in.VbatMv = 4250;
    DpBuckComputePolicy(&st, &in, &tgt);
    assert(tgt.IchgMa == 750);

    /* 4. Warm high (48-55 C) reduces vterm to 4060 mV and stops if vbat >= 4080 mV */
    DpBuckInitState(&st);
    in = base_input();
    in.TbatDeciC = 500;
    in.VbatMv = 3950;
    DpBuckComputePolicy(&st, &in, &tgt);
    assert(tgt.JeitaZone == DADA_JEITA_WARM_HIGH && tgt.EnableCharging == 1 && tgt.VtermMv == 4060);
    in.VbatMv = 4100;
    DpBuckComputePolicy(&st, &in, &tgt);
    assert(tgt.JeitaZone == DADA_JEITA_WARM_HIGH && tgt.EnableCharging == 0 && tgt.IchgMa == 0);

    /* 5. Hot stop & hysteresis (>=55 C latches, stays stopped at 53 C, recovers at 52 C) */
    in.VbatMv = 3900;
    in.TbatDeciC = 550;
    DpBuckComputePolicy(&st, &in, &tgt);
    assert(tgt.JeitaZone == DADA_JEITA_HOT_STOP && tgt.EnableCharging == 0);
    in.TbatDeciC = 530;
    DpBuckComputePolicy(&st, &in, &tgt);
    assert(tgt.JeitaZone == DADA_JEITA_HOT_STOP && tgt.EnableCharging == 0);
    in.TbatDeciC = 520;
    DpBuckComputePolicy(&st, &in, &tgt);
    assert(tgt.JeitaZone == DADA_JEITA_WARM_HIGH && tgt.EnableCharging == 1);

    /* 6. Gauge invalid fallback caps safely to 500mA / 4200mV */
    DpBuckInitState(&st);
    in = base_input();
    in.GaugeValid = 0;
    DpBuckComputePolicy(&st, &in, &tgt);
    assert(tgt.JeitaZone == DADA_JEITA_UNKNOWN && tgt.EnableCharging == 1 && tgt.IclMa == 500 && tgt.IchgMa == 500 && tgt.VtermMv == 4200);

    /* 7. OTG active, manual suspend, fastchg handoff */
    in = base_input();
    in.OtgActive = 1;
    DpBuckComputePolicy(&st, &in, &tgt);
    assert(tgt.EnableCharging == 0 && tgt.InputSuspend == 0);
    in.OtgActive = 0;
    in.ManualSuspend = 1;
    DpBuckComputePolicy(&st, &in, &tgt);
    assert(tgt.EnableCharging == 0 && tgt.InputSuspend == 1);
    in.ManualSuspend = 0;
    in.FastChgActive = 1;
    DpBuckComputePolicy(&st, &in, &tgt);
    assert(tgt.EnableCharging == 0 && tgt.IclMa == 100);

    printf("ALL BUCK POLICY TESTS PASSED\n");
    return 0;
}

/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Host ASan+UBSan unit test for Xiaomi 15 guarded fast-charging state machine. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "fastchg.h"
#include "buck_policy.h"

static DP_FASTCHG_INPUT pps_input(void) {
    DP_FASTCHG_INPUT in;
    memset(&in, 0, sizeof(in));
    in.Enabled = 1;
    in.UsbOnline = 1;
    in.UsbRealType = DP_CHG_PPS;
    in.GaugeValid = 1;
    in.VbatMv = 3900;
    in.Soc = 50;
    in.TbatDeciC = 300;
    in.Sc8585Present = 1;
    in.PdoValid = 1;
    in.Pdos[0].MinVoltMv = 5000; in.Pdos[0].MaxVoltMv = 5000; in.Pdos[0].MaxCurrMa = 3000;
    in.Pdos[1].MinVoltMv = 9000; in.Pdos[1].MaxVoltMv = 9000; in.Pdos[1].MaxCurrMa = 3000;
    in.Pdos[2].MinVoltMv = 3300; in.Pdos[2].MaxVoltMv = 11000; in.Pdos[2].MaxCurrMa = 5000;
    return in;
}

int main(void) {
    DP_FASTCHG_CTX ctx;
    DP_FASTCHG_ACTION act;
    DP_FASTCHG_INPUT in;

    /* 1. Full PPS 2:1 prepare -> settle -> ramp -> CV taper -> clean exit */
    DpFastChgInit(&ctx);
    in = pps_input();
    DpFastChgStep(&ctx, &in, &act);
    assert(ctx.State == DP_FC_PPS_PREPARE);
    assert(act.PrepareCp2to1 == 1);
    assert(act.RequestPpsMv == 8140 && act.RequestPpsMa == 2000);

    /* VBUS reaches 8060 mV -> CP enables */
    in.CpVbusMv = 8060;
    DpFastChgStep(&ctx, &in, &act);
    assert(ctx.State == DP_FC_PPS_CP_ACTIVE);
    assert(act.EnableCp == 1 && act.BuckFastChgActive == 1);

    /* Ramp smoothly while IBUS < 4500mA */
    in.CpSwitching = 1;
    in.CpIbusMa = 1800;
    in.CpVbatMv = 3950;
    DpFastChgStep(&ctx, &in, &act);
    assert(ctx.State == DP_FC_PPS_CP_ACTIVE);
    assert(act.RequestPpsMv == 8180);
    assert(act.MaxIbusTargetMa == 4500);

    /* Thermal derating at 42.5 C caps target IBUS to 2000 mA and tapers immediately */
    in.TbatDeciC = 425;
    in.CpIbusMa = 2500;
    DpFastChgStep(&ctx, &in, &act);
    assert(act.MaxIbusTargetMa == 2000);
    assert(act.RequestPpsMv == 8140);

    /* Hardware fault REG_13 immediately disables CP and latches FAULT_LOCKOUT */
    in.CpFaultReg13 = 0x20;
    DpFastChgStep(&ctx, &in, &act);
    assert(ctx.State == DP_FC_FAULT_LOCKOUT);
    assert(act.DisableCp == 1 && act.RequestFixedPdMv == 5000);

    /* Unplug clears FAULT_LOCKOUT */
    in.UsbOnline = 0;
    in.CpFaultReg13 = 0;
    DpFastChgStep(&ctx, &in, &act);
    assert(ctx.State == DP_FC_IDLE);

    /* 2. Fixed 9V PD without PPS enters PD9V_BUCK */
    in = pps_input();
    in.UsbRealType = DP_CHG_PD;
    in.Pdos[2].MinVoltMv = 0; in.Pdos[2].MaxVoltMv = 0; in.Pdos[2].MaxCurrMa = 0;
    DpFastChgStep(&ctx, &in, &act);
    assert(ctx.State == DP_FC_PD9V_BUCK && act.RequestFixedPdMv == 9000);

    /* 3. Over-temp (>=44C) exits PD9V_BUCK back to 5V */
    in.TbatDeciC = 445;
    DpFastChgStep(&ctx, &in, &act);
    assert(ctx.State == DP_FC_IDLE && act.RequestFixedPdMv == 5000);

    /* 4. High TDIE (>=85C) latches FAULT_LOCKOUT */
    DpFastChgInit(&ctx);
    in = pps_input();
    DpFastChgStep(&ctx, &in, &act);
    in.CpVbusMv = 8060;
    DpFastChgStep(&ctx, &in, &act);
    assert(ctx.State == DP_FC_PPS_CP_ACTIVE);
    in.CpSwitching = 1;
    in.CpTdieC = 86;
    DpFastChgStep(&ctx, &in, &act);
    assert(ctx.State == DP_FC_FAULT_LOCKOUT && act.DisableCp == 1);

    /* 5. SC8585 4:1 mode (5-20V@5A APDO at low/mid SOC) + seamless 4:1 -> 2:1 handoff */
    DpFastChgInit(&ctx);
    in = pps_input();
    in.Soc = 35;
    in.VbatMv = 3950;
    in.VsysMv = 3960;
    in.Pdos[3].MinVoltMv = 5000;
    in.Pdos[3].MaxVoltMv = 20000;
    in.Pdos[3].MaxCurrMa = 5000;
    DpFastChgStep(&ctx, &in, &act);
    assert(ctx.State == DP_FC_PPS_PREPARE);
    assert(ctx.ActiveRatio == 4 && act.PrepareCpRatio == 4);
    assert(act.RequestPpsMv == 16480 && act.RequestPpsMa == 2000);

    in.CpVbusMv = 16480;
    DpFastChgStep(&ctx, &in, &act);
    assert(ctx.State == DP_FC_PPS_CP_ACTIVE && ctx.ActiveRatio == 4 && act.EnableCp == 1);

    in.CpSwitching = 1;
    in.CpIbusMa = 3000;
    in.CpVbatMv = 4200;
    in.VsysMv = 4210;
    DpFastChgStep(&ctx, &in, &act);
    assert(act.MaxIbusTargetMa == 4400 && act.RequestPpsMv == 16540);

    /* Thermal >= 41C seamlessly hands off 4:1 -> 2:1 */
    in.TbatDeciC = 412;
    DpFastChgStep(&ctx, &in, &act);
    assert(ctx.State == DP_FC_IDLE && act.DisableCp == 1 && ctx.Pps4to1DoneForAttach == 1);
    in.TbatDeciC = 380;
    in.CpVbusMv = 5000;
    in.CpVbatMv = 0;
    in.CpSwitching = 0;
    DpFastChgStep(&ctx, &in, &act); /* cooldown 1 */
    DpFastChgStep(&ctx, &in, &act); /* cooldown 0 -> enters 2:1! */
    assert(ctx.State == DP_FC_PPS_PREPARE && ctx.ActiveRatio == 2 && act.PrepareCpRatio == 2);

    printf("ALL FASTCHG TESTS PASSED\n");
    return 0;
}

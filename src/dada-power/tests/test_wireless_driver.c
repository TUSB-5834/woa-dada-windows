/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "buck_policy.h"
typedef int BOOLEAN;
typedef void VOID;
typedef dp_u32 ULONG;
typedef dp_i32 LONG;
#define TRUE 1
#define FALSE 0
#define RtlZeroMemory(p, n) memset(p, 0, n)
enum { DP_PROP_WLS_SUSPEND, DP_PROP_WLS_ICL, DP_PROP_INPUT_SUSPEND,
       DP_PROP_INPUT_VOLT_LIMIT, DP_PROP_USB_AICL_CONT_THD, DP_PROP_TERM_VOLT,
       DP_PROP_TERM_CURRENT, DP_PROP_INPUT_CURR_LIMIT, DP_PROP_CHARGE_CURRENT,
       DP_PROP_ENABLE_CHARGING };
typedef struct { dp_u32 PowerGood, CommOk, RxTempC, PowerMode, VoutMv; } TELEMETRY;
typedef struct {
    int Pmic, Lock, I2c11;
    BOOLEAN HasApplied, WlsFodApplied, WlsWpcGateEn, Sc8585OvpGateEn, WlsNeedsCleanup;
    BOOLEAN Gpio57, Gpio94;
    LONG WlsEnabled;
    TELEMETRY WlsTelem;
    dp_i32 WlsAppliedIclMa;
    DP_BUCK_TARGET LastApplied;
    ULONG BuckApplyCount, BuckWriteErrors;
} DP_CONTEXT;
static TELEMETRY receiver = {1, 1, 30, 1, 9000};
static struct { int prop; dp_i32 value; } writes[256];
static unsigned write_count;
static int fail_prop = -1;
static LONG InterlockedCompareExchange(LONG *p, LONG desired, LONG expected) {
    LONG old = *p; if (old == expected) *p = desired; return old;
}
static BOOLEAN read_gpio_in(BOOLEAN pin) { return pin; }
static void set_gpio_out(BOOLEAN pin, BOOLEAN high) { (void)pin; (void)high; }
static void WdfWaitLockAcquire(int lock, void *timeout) { (void)lock; (void)timeout; }
static void WdfWaitLockRelease(int lock) { (void)lock; }
static void on_pmic_notify(void) {}
static BOOLEAN write_prop(int *pmic, int prop, dp_i32 value, void (*notify)(void), DP_CONTEXT *c) {
    (void)pmic; (void)notify; (void)c;
    assert(write_count < sizeof(writes) / sizeof(writes[0]));
    writes[write_count].prop = prop; writes[write_count++].value = value;
    if (prop == fail_prop) { fail_prop = -1; return FALSE; }
    return TRUE;
}
#define DpPmicMcaWriteU8 write_prop
#define DpPmicMcaWriteI32 write_prop
static BOOLEAN sc8585_set_wpcgate(DP_CONTEXT *c, BOOLEAN on) { c->WlsWpcGateEn = on; return TRUE; }
static BOOLEAN sc8585_set_ovpgate(DP_CONTEXT *c, BOOLEAN on) { c->Sc8585OvpGateEn = on; return TRUE; }
static BOOLEAN DpNu1652ReadTelemetry(int *bus, BOOLEAN pg, TELEMETRY *out) {
    (void)bus; (void)pg; *out = receiver; return receiver.CommOk;
}
static BOOLEAN DpNu1652ApplyDefaultFod(int *bus) { (void)bus; return TRUE; }
#include "wireless_driver.inc"

static DP_BUCK_TARGET owned_target(DP_CONTEXT *c, DADA_POWER_STATUS_REP *s, int usb, int cp_owned, dp_i32 *icl) {
    DP_BUCK_STATE state;
    DP_BUCK_INPUT in = {0};
    DP_BUCK_TARGET t;
    in.UsbOnline = usb; in.UsbRealType = DP_CHG_DCP;
    in.GaugeValid = s->GaugeValid; in.TbatDeciC = s->TbatDeciC;
    in.ManualSuspend = s->ManualSuspend;
    in.FastChgActive = cp_owned;
    DpBuckInitState(&state);
    DpBuckComputePolicy(&state, &in, &t);
    *icl = run_wireless_step(c, usb || cp_owned, s);
    select_charging_target(&t, *icl);
    return t;
}
static DP_BUCK_TARGET target(DP_CONTEXT *c, DADA_POWER_STATUS_REP *s, int usb, dp_i32 *icl) {
    return owned_target(c, s, usb, FALSE, icl);
}
static void assert_write(int prop, int expected) {
    unsigned found = 0;
    for (unsigned i = 0; i < write_count; ++i) if (writes[i].prop == prop) {
        assert(writes[i].value == expected); ++found;
    }
    assert(found == 1);
}
int main(void) {
    DP_CONTEXT c = {0};
    DADA_POWER_STATUS_REP s = {0};
    dp_i32 icl;
    c.WlsEnabled = TRUE; c.Gpio57 = TRUE;
    s.GaugeValid = TRUE; s.TbatDeciC = 300;
    DP_BUCK_TARGET t = target(&c, &s, 0, &icl);
    assert(write_count == 0 && icl == 1350 && t.EnableCharging && t.IchgMa == 2000);
    /* Stable Qi across three refresh periods never receives a disable/zero-current write. */
    for (unsigned tick = 0; tick < 35; ++tick) {
        write_count = 0;
        t = target(&c, &s, 0, &icl);
        apply_buck_target(&c, &t, icl, tick % 10 == 0);
        if (write_count) {
            assert_write(DP_PROP_ENABLE_CHARGING, 1);
            assert_write(DP_PROP_CHARGE_CURRENT, 2000);
            assert_write(DP_PROP_TERM_VOLT, 4480);
            assert_write(DP_PROP_WLS_SUSPEND, 0);
        }
    }
    /* Thermal stop/recovery and manual pause/resume use the same authoritative write. */
    for (unsigned scenario = 0; scenario < 6; ++scenario) {
        s.TbatDeciC = scenario == 0 ? 480 : scenario == 2 ? -1 : 300;
        s.ManualSuspend = scenario == 4;
        write_count = 0; t = target(&c, &s, 0, &icl);
        apply_buck_target(&c, &t, icl, FALSE);
        assert_write(DP_PROP_ENABLE_CHARGING, scenario % 2);
        assert_write(DP_PROP_WLS_SUSPEND, scenario % 2 ? 0 : 1);
    }
    /* USB takeover suspends wireless before writing shared properties. */
    write_count = 0; t = target(&c, &s, 1, &icl);
    apply_buck_target(&c, &t, icl, FALSE);
    assert(icl == -1 && !c.WlsWpcGateEn && t.IchgMa == 3500);
    assert(writes[0].prop == DP_PROP_WLS_SUSPEND && writes[0].value == 1);
    assert_write(DP_PROP_ENABLE_CHARGING, 1);
    write_count = 0; t = target(&c, &s, 0, &icl);
    apply_buck_target(&c, &t, icl, FALSE);
    assert_write(DP_PROP_CHARGE_CURRENT, 2000);
    /* Every failed property keeps the entire cache invalid until a successful retry. */
    for (int prop = 0; prop <= DP_PROP_ENABLE_CHARGING; ++prop) {
        fail_prop = prop; write_count = 0;
        apply_buck_target(&c, &t, icl, TRUE);
        assert(!c.HasApplied && fail_prop == -1);
        write_count = 0; apply_buck_target(&c, &t, icl, FALSE);
        assert(c.HasApplied && write_count > 0);
    }
    /* A failed changed target that reverts to the previous target still gets repaired. */
    DP_BUCK_TARGET old = t; t.IchgMa = 1000;
    fail_prop = DP_PROP_ENABLE_CHARGING; write_count = 0;
    apply_buck_target(&c, &t, icl, FALSE);
    write_count = 0; apply_buck_target(&c, &old, icl, FALSE);
    assert_write(DP_PROP_CHARGE_CURRENT, 2000);
    /* Missing gauge/receiver telemetry, pad removal, disable, and OTG cannot select Qi charging. */
    s.GaugeValid = 0; t = target(&c, &s, 0, &icl); assert(icl == 0 && !t.EnableCharging);
    s.GaugeValid = 1; receiver.CommOk = 0;
    t = target(&c, &s, 0, &icl); assert(icl == 0 && !t.EnableCharging);
    receiver.CommOk = 1; c.Gpio57 = 0;
    t = target(&c, &s, 0, &icl); assert(icl == -1 && !t.EnableCharging);
    c.Gpio57 = 1; c.WlsEnabled = 0;
    t = target(&c, &s, 0, &icl); assert(icl == -1 && !t.EnableCharging);
    c.WlsEnabled = 1; assert(run_wireless_step(&c, TRUE, &s) == -1);
    /* A failed first Qi apply retains cleanup ownership even with no successful cache. */
    memset(&c, 0, sizeof(c)); c.WlsEnabled = 1; c.Gpio57 = 1;
    t = target(&c, &s, 0, &icl);
    fail_prop = DP_PROP_WLS_ICL; write_count = 0;
    apply_buck_target(&c, &t, icl, FALSE);
    assert(!c.HasApplied && c.WlsNeedsCleanup && c.WlsAppliedIclMa == 0);
    c.Gpio57 = 0; t = target(&c, &s, 0, &icl);
    assert(icl == -1 && c.WlsNeedsCleanup);
    write_count = 0; apply_buck_target(&c, &t, icl, FALSE);
    assert_write(DP_PROP_ENABLE_CHARGING, 0);
    assert_write(DP_PROP_WLS_SUSPEND, 1);
    assert(c.HasApplied && !c.WlsNeedsCleanup);
    /* While a local CP stop is pending, Qi must yield even after USB goes
     * offline and the link returns. Only confirmed stop releases ownership. */
    memset(&c, 0, sizeof(c)); c.WlsEnabled = 1; c.Gpio57 = 1;
    t = target(&c, &s, 0, &icl);
    write_count = 0; apply_buck_target(&c, &t, icl, FALSE);
    assert(c.WlsWpcGateEn && c.WlsNeedsCleanup);
    for (unsigned tick = 0; tick < 4; ++tick) {
        write_count = 0;
        t = owned_target(&c, &s, 0, TRUE, &icl);
        assert(icl == -1 && !t.EnableCharging && t.IchgMa == 0);
        assert(!c.WlsWpcGateEn);
        apply_buck_target(&c, &t, icl, TRUE);
        assert_write(DP_PROP_WLS_SUSPEND, 1);
        assert_write(DP_PROP_ENABLE_CHARGING, 0);
        assert_write(DP_PROP_CHARGE_CURRENT, 0);
    }
    write_count = 0;
    t = owned_target(&c, &s, 0, FALSE, &icl);
    assert(icl == 1350 && t.EnableCharging && t.IchgMa == 2000);
    apply_buck_target(&c, &t, icl, FALSE);
    assert_write(DP_PROP_WLS_SUSPEND, 0);
    assert_write(DP_PROP_ENABLE_CHARGING, 1);
    assert_write(DP_PROP_CHARGE_CURRENT, 2000);
    puts("wireless driver regression tests passed");
    return 0;
}

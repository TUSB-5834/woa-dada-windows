/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "../core.h"
#include "../compat.h"

typedef struct {
    uint8_t regs[2][256];
    int fail_read_mod;
    int fail_read_reg;
    int fail_write_mod;
    int fail_write_reg;
    unsigned hpwr_busy_reads;
    unsigned stall_calls;
} MOCK_PMIC;

static void mock_init_stock_dada(MOCK_PMIC *m) {
    memset(m, 0, sizeof(*m));
    m->fail_read_mod = -1;
    m->fail_read_reg = -1;
    m->fail_write_mod = -1;
    m->fail_write_reg = -1;

    /* Live Xiaomi 15 (dada) Android regmap baseline (SID 7: 0xf000 / 0xf100) */
    m->regs[DH_MOD_CFG][HAP_REVISION_REG] = 0x01u;
    m->regs[DH_MOD_CFG][HAP_REVISION2_REG] = 0x05u;
    m->regs[DH_MOD_CFG][HAP_PERIPH_TYPE_REG] = 0x15u;
    m->regs[DH_MOD_CFG][HAP_PERIPH_SUBTYPE_REG] = 0x0au;
    m->regs[DH_MOD_CFG][HAP_CFG_HW_CONFIG_REG] = 0x03u;
    m->regs[DH_MOD_CFG][HAP_CFG_AUTO_SHUTDOWN_REG] = 0x84u; /* WFHOLD_FIFO initially set to verify clear */
    /* Factory calibrated 5930 us = 1186 * 5 us = 0x04a2 (168.6 Hz) */
    m->regs[DH_MOD_CFG][HAP_CFG_TLRA_OL_HI_REG] = 0x04u;
    m->regs[DH_MOD_CFG][HAP_CFG_TLRA_OL_LO_REG] = 0xa2u;
    m->regs[DH_MOD_CFG][HAP_CFG_ZX_SYNC_REG] = 0x01u;

    m->regs[DH_MOD_PTN][HAP_REVISION_REG] = 0x01u;
    m->regs[DH_MOD_PTN][HAP_REVISION2_REG] = 0x05u;
    m->regs[DH_MOD_PTN][HAP_PERIPH_TYPE_REG] = 0x15u;
    m->regs[DH_MOD_PTN][HAP_PERIPH_SUBTYPE_REG] = 0x0bu;
    m->regs[DH_MOD_PTN][HAP_PTN_CL_VDRIVE_REG] = 0x85u;
}

static int mock_read(void *cookie, unsigned mod, uint8_t reg, uint8_t *val) {
    MOCK_PMIC *m = (MOCK_PMIC *)cookie;
    if (mod >= 2u)
        return -1;
    if ((int)mod == m->fail_read_mod && (int)reg == m->fail_read_reg)
        return -1;
    if (mod == DH_MOD_CFG && reg == HAP_CFG_HPWR_INTF_REG && m->hpwr_busy_reads > 0u) {
        m->hpwr_busy_reads--;
        *val = 0x01u; /* busy / ramping */
        return 0;
    }
    *val = m->regs[mod][reg];
    return 0;
}

static int mock_write(void *cookie, unsigned mod, uint8_t reg, uint8_t val) {
    MOCK_PMIC *m = (MOCK_PMIC *)cookie;
    if (mod >= 2u)
        return -1;
    if ((int)mod == m->fail_write_mod && (int)reg == m->fail_write_reg)
        return -1;
    m->regs[mod][reg] = val;
    if (mod == DH_MOD_CFG && reg == HAP_CFG_SPMI_PLAY_REG) {
        if (val & HAP_PLAY_EN_BIT)
            m->regs[DH_MOD_CFG][HAP_CFG_HPWR_INTF_REG] = HAP_HPWR_READY;
        else
            m->regs[DH_MOD_CFG][HAP_CFG_HPWR_INTF_REG] = HAP_HPWR_DISABLED;
    }
    return 0;
}

static void mock_stall(void *cookie, unsigned us) {
    (void)us;
    MOCK_PMIC *m = (MOCK_PMIC *)cookie;
    m->stall_calls++;
}

static DH_IO make_io(MOCK_PMIC *m) {
    DH_IO io = { m, mock_read, mock_write, mock_stall };
    return io;
}

static void test_probe_and_stock_registers(void) {
    MOCK_PMIC m;
    mock_init_stock_dada(&m);
    DH_CORE c;
    dh_core_defaults(&c);
    DH_IO io = make_io(&m);

    assert(dh_probe_and_init(&c, &io) == DH_OK);
    assert(c.initialized == 1 && c.online == 1);
    /* Preserved factory-calibrated 5930 us (168.6 Hz) within [5555..6250 us] */
    assert(c.initial_tlra_us == 5930u);
    assert(c.lra_period_us == 5930u);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_VMAX_REG] == 41u); /* 2050 mV */
    assert(m.regs[DH_MOD_CFG][HAP_CFG_VMAX_HDRM_REG] == 10u); /* 500 mV */
    assert((m.regs[DH_MOD_CFG][HAP_CFG_AUTO_SHUTDOWN_REG] & HAP_WFHOLD_FIFO_BIT) == 0u);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_DRV_WF_SEL_REG] == HAP_WF_SINE);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_BRAKE_MODE_REG] == 0x41u);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_CAL_EN_REG] == 0x04u);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_AUTORES_REG] == 0xb9u);
    /* Closed-loop drive restored after VMAX update */
    assert((m.regs[DH_MOD_CFG][HAP_CFG_ZX_SYNC_REG] & HAP_PDN_ZX_TO_FAULT_BIT) == 0u);
    assert((m.regs[DH_MOD_PTN][HAP_PTN_CL_VDRIVE_REG] & HAP_CL_VDRIVE_EN_BIT) != 0u);
    /* Stock brake pattern {0xff, 0x3f, 0x1f, 0..0} */
    assert(m.regs[DH_MOD_PTN][0x70] == 0xffu);
    assert(m.regs[DH_MOD_PTN][0x71] == 0x3fu);
    assert(m.regs[DH_MOD_PTN][0x72] == 0x1fu);
    assert(m.regs[DH_MOD_PTN][0x73] == 0x00u);

    /* Uncalibrated TLRA falls back to Xiaomi 15 DT nominal 5880 us (0x0498 = 170 Hz) */
    mock_init_stock_dada(&m);
    m.regs[DH_MOD_CFG][HAP_CFG_TLRA_OL_HI_REG] = 0x00u;
    m.regs[DH_MOD_CFG][HAP_CFG_TLRA_OL_LO_REG] = 0x00u;
    dh_core_defaults(&c);
    assert(dh_probe_and_init(&c, &io) == DH_OK);
    assert(c.lra_period_us == 5880u);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_TLRA_OL_HI_REG] == 0x04u);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_TLRA_OL_LO_REG] == 0x98u);

    /* Reject wrong peripheral identity without writing VMAX */
    mock_init_stock_dada(&m);
    m.regs[DH_MOD_CFG][HAP_PERIPH_SUBTYPE_REG] = 0x99u;
    dh_core_defaults(&c);
    assert(dh_probe_and_init(&c, &io) == DH_ERR_UNSUP);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_VMAX_REG] == 0u);

    /* Fault during VMAX write still restores ZX_SYNC and CL_VDRIVE */
    mock_init_stock_dada(&m);
    m.fail_write_mod = DH_MOD_CFG;
    m.fail_write_reg = HAP_CFG_VMAX_REG;
    dh_core_defaults(&c);
    assert(dh_probe_and_init(&c, &io) == DH_ERR_IO);
    assert((m.regs[DH_MOD_CFG][HAP_CFG_ZX_SYNC_REG] & HAP_PDN_ZX_TO_FAULT_BIT) == 0u);
    assert((m.regs[DH_MOD_PTN][HAP_PTN_CL_VDRIVE_REG] & HAP_CL_VDRIVE_EN_BIT) != 0u);
}

static void test_pulse_brake_repeat_and_display_guard(void) {
    MOCK_PMIC m;
    mock_init_stock_dada(&m);
    DH_CORE c;
    dh_core_defaults(&c);
    DH_IO io = make_io(&m);
    assert(dh_probe_and_init(&c, &io) == DH_OK);

    /* Double 1200 mV volume-limit pulse with 2 busy brake polls */
    uint32_t delay = 0u;
    assert(dh_pulse_mv(&c, 1200u, 2u, DADA_HAPTICS_PLAY_SRC_VOLUME_LIMIT, 1000u, &delay) == DH_OK);
    assert(delay == 1u && c.phase == DH_PHASE_START);

    /* Ambient touch tap while busy is dropped cleanly */
    uint32_t drop_delay = 99u;
    assert(dh_pulse_mv(&c, 800u, 1u, DADA_HAPTICS_PLAY_SRC_TOUCH_TAP, 1000u, &drop_delay) == DH_ERR_BUSY);
    assert(c.busy_drops == 1u);

    /* Start pulse 1 */
    assert(dh_tick(&c, 1001u, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_PLAYING && c.running == 1u && delay == 18u);
    assert(m.regs[DH_MOD_PTN][HAP_PTN_DIRECT_PLAY_REG] == dh_voltage_to_amplitude(1200u));
    assert((m.regs[DH_MOD_CFG][HAP_CFG_EN_CTL_REG] & HAP_EN_BIT) != 0u);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_SPMI_PLAY_REG] == 0x81u);

    /* End of 18 ms -> enter active brake */
    m.hpwr_busy_reads = 2u;
    assert(dh_tick(&c, 1019u, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_BRAKING && delay == DH_BRAKE_POLL_MS);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_SPMI_PLAY_REG] == 0x01u);

    /* Two busy polls, third poll sees DISABLED -> transitions to GAP before pulse 2 */
    assert(dh_tick(&c, 1021u, &delay) == DH_OK && c.phase == DH_PHASE_BRAKING);
    assert(dh_tick(&c, 1023u, &delay) == DH_OK && c.phase == DH_PHASE_BRAKING);
    assert(dh_tick(&c, 1025u, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_GAP && c.running == 0u && delay == 27u);
    assert(m.regs[DH_MOD_PTN][HAP_PTN_DIRECT_PLAY_REG] == 0u);
    assert((m.regs[DH_MOD_CFG][HAP_CFG_EN_CTL_REG] & HAP_EN_BIT) == 0u);

    /* Gap elapsed -> starts pulse 2 */
    assert(dh_tick(&c, 1052u, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_PLAYING && c.play_count == 2u);

    /* Turning display off mid-pulse immediately transitions to braking & suppresses ambient pulses */
    assert(dh_set_display(&c, 0, 1058u, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_BRAKING);
    assert(dh_tick(&c, 1060u, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_IDLE && c.running == 0u);
    assert(dh_pulse_mv(&c, 800u, 1u, DADA_HAPTICS_PLAY_SRC_KEYS, 2000u, &delay) == DH_ERR_OFF);
    assert(c.suppressed_off == 1u);

    /* Explicit diagnostic flag allows testing even if display is off */
    DADA_HAPTICS_PLAY_REQ diag = { sizeof(diag), 128u, 25u, 0u, 0u, DADA_HAPTICS_PLAY_ALLOW_DISPLAY_OFF };
    assert(dh_play(&c, &diag, 2100u, &delay) == DH_OK);
    assert(dh_stop_sync(&c) == DH_OK);
}

static void test_hid_simple_haptics_controller(void) {
    MOCK_PMIC m;
    mock_init_stock_dada(&m);
    DH_CORE c;
    dh_core_defaults(&c);
    DH_IO io = make_io(&m);
    assert(dh_probe_and_init(&c, &io) == DH_OK);

    /* Capabilities Feature Report 1 (21 bytes) */
    uint8_t cap[32];
    size_t n = 0u;
    assert(dh_hid_get_feature(&c, DH_HID_REPORT_CAPABILITIES, cap, sizeof(cap), &n) == DH_OK);
    assert(n == 21u && cap[0] == DH_HID_REPORT_CAPABILITIES);
    /* Ordinal 3 = 0x1003 (CLICK), Ordinal 5 = 0x1005 (RUMBLE) */
    assert((cap[1] | (cap[2] << 8)) == 0x1003);
    assert((cap[5] | (cap[6] << 8)) == 0x1005);
    /* Duration 3 = 18 ms, Duration 5 = 120 ms */
    assert((cap[11] | (cap[12] << 8)) == 18);
    assert((cap[15] | (cap[16] << 8)) == 120);

    /* AutoTrigger Feature Report 2 round-trip */
    uint8_t auto_set[6] = { DH_HID_REPORT_AUTOTRIGGER, DH_HID_ORDINAL_CLICK, 0x04, 0x00, 0x0d, 0x00 };
    uint32_t delay = 0u;
    assert(dh_hid_set_feature(&c, DH_HID_REPORT_AUTOTRIGGER, auto_set, sizeof(auto_set), 3000u, &delay) == DH_OK);
    uint8_t auto_get[6] = {0};
    assert(dh_hid_get_feature(&c, DH_HID_REPORT_AUTOTRIGGER, auto_get, sizeof(auto_get), &n) == DH_OK);
    assert(n == 6u && memcmp(auto_set, auto_get, 6u) == 0);

    /* Output Report 3: Manual Trigger CLICK at 50% intensity */
    uint8_t manual_click[6] = { DH_HID_REPORT_MANUAL, DH_HID_ORDINAL_CLICK, 50u, 0u, 0u, 0u };
    assert(dh_hid_write_report(&c, DH_HID_REPORT_MANUAL, manual_click, sizeof(manual_click), 3100u, &delay) == DH_OK);
    assert(c.hid_triggers == 1u && c.phase == DH_PHASE_START);
    assert(dh_tick(&c, 3101u, &delay) == DH_OK);
    assert(c.running == 1u && c.last_duration_ms == 18u);
    assert(c.last_amplitude == (uint8_t)((155u * 50u + 50u) / 100u));

    /* Output Report 3: Manual Trigger STOP stops immediately */
    uint8_t manual_stop[6] = { DH_HID_REPORT_MANUAL, DH_HID_ORDINAL_STOP, 100u, 0u, 0u, 0u };
    assert(dh_hid_write_report(&c, DH_HID_REPORT_MANUAL, manual_stop, sizeof(manual_stop), 3105u, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_BRAKING);
    assert(dh_tick(&c, 3107u, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_IDLE && c.running == 0u);

    /* Teardown stop guarantees zero amplitude and HAP_EN=0 even if SPMI_PLAY write fails */
    assert(dh_hid_write_report(&c, DH_HID_REPORT_MANUAL, manual_click, sizeof(manual_click), 3200u, &delay) == DH_OK);
    assert(dh_tick(&c, 3201u, &delay) == DH_OK && c.running == 1u);
    m.fail_write_mod = DH_MOD_CFG;
    m.fail_write_reg = HAP_CFG_SPMI_PLAY_REG;
    assert(dh_stop_sync(&c) == DH_ERR_IO);
    assert(m.regs[DH_MOD_PTN][HAP_PTN_DIRECT_PLAY_REG] == 0u);
    assert((m.regs[DH_MOD_CFG][HAP_CFG_EN_CTL_REG] & HAP_EN_BIT) == 0u);
}

static void test_compat_atomics(void) {
    volatile int32_t v = 10;
    assert(DadaInterlockedExchange(&v, 25) == 10 && v == 25);
    assert(DadaInterlockedCompareExchange(&v, 40, 10) == 25 && v == 25);
    assert(DadaInterlockedCompareExchange(&v, 40, 25) == 25 && v == 40);
    assert(DadaInterlockedDecrement(&v) == 39 && v == 39);
}

int main(void) {
    test_probe_and_stock_registers();
    test_pulse_brake_repeat_and_display_guard();
    test_hid_simple_haptics_controller();
    test_compat_atomics();
    printf("dada_haptics host tests passed\n");
    return 0;
}

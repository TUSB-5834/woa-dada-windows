/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "../core.h"
#include "../compat.h"

typedef struct {
    uint8_t regs[DH_MOD_COUNT][256];
    int mod_present[DH_MOD_COUNT];
    int fail_read_mod;
    int fail_read_reg;
    int fail_write_mod;
    int fail_write_reg;
    unsigned hpwr_busy_reads;
    unsigned fifo_drain_polls;
    unsigned stall_calls;
    unsigned sleep_calls;
    unsigned sleep_ms_total;

    /* Captured FIFO stream written via HAP_PTN_FIFO_DIN_1B_REG */
    uint8_t fifo_buf[256];
    unsigned fifo_len;
    unsigned fifo_flush_count;

    /* Mocked MOD_STATUS_SEL / XT status registers */
    uint16_t cal_tlra_cl_sts;
    uint16_t last_good_tlra_cl_sts;
    int autores_cal_done;
} MOCK_PMIC;

static void mock_init_stock_dada(MOCK_PMIC *m) {
    memset(m, 0, sizeof(*m));
    m->mod_present[DH_MOD_CFG] = 1;
    m->mod_present[DH_MOD_PTN] = 1;
    m->mod_present[DH_MOD_HBOOST] = 1;
    m->mod_present[DH_MOD_SDAM] = 1;
    m->fail_read_mod = -1;
    m->fail_read_reg = -1;
    m->fail_write_mod = -1;
    m->fail_write_reg = -1;

    /* Live Xiaomi 15 (dada) Android regmap baseline (SID 7: 0xf000 / 0xf100 / 0xf200; SID 0: 0x9d00) */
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
    m->regs[DH_MOD_CFG][HAP_CFG_DRV_DUTY_CFG_REG] = 0xd0u;

    m->regs[DH_MOD_PTN][HAP_REVISION_REG] = 0x01u;
    m->regs[DH_MOD_PTN][HAP_REVISION2_REG] = 0x05u;
    m->regs[DH_MOD_PTN][HAP_PERIPH_TYPE_REG] = 0x15u;
    m->regs[DH_MOD_PTN][HAP_PERIPH_SUBTYPE_REG] = 0x0bu;
    m->regs[DH_MOD_PTN][HAP_PTN_CL_VDRIVE_REG] = 0x85u;

    /* HBOOST unclamped by default */
    m->regs[DH_MOD_HBOOST][HAP_BOOST_CLAMP_REG] = 0x00u;

    /* PMK8550 SDAM: 8 ohm LRA (32 * 250 mOhm = 8000 mOhm), TLRA = 5900 us (1180 = 0x049c) */
    m->regs[DH_MOD_SDAM][HAP_SDAM_NOMINAL_OHM_REG] = 32u;
    m->regs[DH_MOD_SDAM][HAP_SDAM_TLRA_LSB_REG] = 0x9cu;
    m->regs[DH_MOD_SDAM][HAP_SDAM_TLRA_MSB_REG] = 0x04u;
}

static int mock_read(void *cookie, unsigned mod, uint8_t reg, uint8_t *val) {
    MOCK_PMIC *m = (MOCK_PMIC *)cookie;
    if (mod >= DH_MOD_COUNT || !m->mod_present[mod])
        return -1;
    if ((int)mod == m->fail_read_mod && (int)reg == m->fail_read_reg)
        return -1;
    if (mod == DH_MOD_CFG && reg == HAP_CFG_HPWR_INTF_REG && m->hpwr_busy_reads > 0u) {
        m->hpwr_busy_reads--;
        *val = 0x01u; /* busy / ramping */
        return 0;
    }
    if (mod == DH_MOD_PTN && reg == HAP_PTN_FIFO_READY_STS_REG) {
        *val = (m->regs[DH_MOD_CFG][HAP_CFG_EN_CTL_REG] & HAP_EN_BIT) ? HAP_FIFO_READY_BIT : 0u;
        return 0;
    }
    if (mod == DH_MOD_CFG && (reg == HAP_CFG_STATUS_DATA_MSB_REG || reg == HAP_CFG_STATUS_DATA_LSB_REG)) {
        uint16_t sel = ((uint16_t)m->regs[DH_MOD_CFG][HAP_CFG_MOD_STATUS_XT_REG] << 8) |
                       m->regs[DH_MOD_CFG][HAP_CFG_MOD_STATUS_SEL_REG];
        uint8_t msb = 0u, lsb = 0u;
        if (sel == HAP_STS_CAL_TLRA_CL) {
            msb = (uint8_t)((m->autores_cal_done ? HAP_AUTORES_CAL_DONE_BIT : 0u) |
                            ((m->cal_tlra_cl_sts >> 8) & HAP_TLRA_CL_MSB_MASK));
            lsb = (uint8_t)(m->cal_tlra_cl_sts & 0xffu);
        } else if (sel == HAP_STS_LAST_GOOD_TLRA_CL) {
            msb = (uint8_t)((m->last_good_tlra_cl_sts >> 8) & HAP_TLRA_CL_MSB_MASK);
            lsb = (uint8_t)(m->last_good_tlra_cl_sts & 0xffu);
        } else if (sel == HAP_STS_FIFO_REAL_TIME) {
            if (!(m->regs[DH_MOD_CFG][HAP_CFG_SPMI_PLAY_REG] & HAP_PLAY_EN_BIT)) {
                /* Pre-play fill readback reflects loaded bytes */
                msb = (uint8_t)(((m->fifo_len == 0u) ? HAP_FIFO_EMPTY_FLAG_BIT : 0u) |
                                ((m->fifo_len >> 8) & HAP_FIFO_FILL_MSB_MASK_V5));
                lsb = (uint8_t)(m->fifo_len & 0xffu);
            } else if (m->fifo_drain_polls > 0u) {
                if (reg == HAP_CFG_STATUS_DATA_LSB_REG)
                    m->fifo_drain_polls--;
                msb = 0x00u;
                lsb = 0x04u; /* 4 samples still queued */
            } else {
                msb = HAP_FIFO_EMPTY_FLAG_BIT;
                lsb = 0x00u;
            }
        }
        *val = (reg == HAP_CFG_STATUS_DATA_MSB_REG) ? msb : lsb;
        return 0;
    }
    *val = m->regs[mod][reg];
    return 0;
}

static int mock_write(void *cookie, unsigned mod, uint8_t reg, uint8_t val) {
    MOCK_PMIC *m = (MOCK_PMIC *)cookie;
    if (mod >= 2u || !m->mod_present[mod])
        return -1;
    if ((int)mod == m->fail_write_mod && (int)reg == m->fail_write_reg)
        return -1;
    m->regs[mod][reg] = val;
    if (mod == DH_MOD_PTN && reg == HAP_PTN_MEM_OP_ACCESS_REG && (val & HAP_MEM_FLUSH_RELOAD_BIT)) {
        m->fifo_len = 0u;
        m->fifo_flush_count++;
    }
    if (mod == DH_MOD_PTN && reg == HAP_PTN_FIFO_DIN_1B_REG) {
        /* Real HAP530 silicon requires HAP_EN_BIT=1 and MMAP_FIFO_EXIST=1 for FIFO SRAM writes */
        if ((m->regs[DH_MOD_CFG][HAP_CFG_EN_CTL_REG] & HAP_EN_BIT) &&
            (m->regs[DH_MOD_PTN][HAP_PTN_MMAP_FIFO_REG] & 0x80u) &&
            m->fifo_len < sizeof(m->fifo_buf))
            m->fifo_buf[m->fifo_len++] = val;
    }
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

static void mock_sleep(void *cookie, unsigned ms) {
    MOCK_PMIC *m = (MOCK_PMIC *)cookie;
    m->sleep_calls++;
    m->sleep_ms_total += ms;
}

static DH_IO make_io(MOCK_PMIC *m) {
    DH_IO io = { m, mock_read, mock_write, mock_stall, mock_sleep };
    return io;
}

static void test_probe_sdam_hboost_and_tlra_priority(void) {
    MOCK_PMIC m;
    mock_init_stock_dada(&m);
    DH_CORE c;
    dh_core_defaults(&c);
    DH_IO io = make_io(&m);

    assert(dh_probe_and_init(&c, &io) == DH_OK);
    assert(c.initialized == 1u && c.online == 1u);
    assert(c.hboost_present == 1u && c.hboost_clamp_5v == 0u);
    assert(c.sdam_present == 1u && c.sdam_nominal_ohm == 8u && c.sdam_tlra_us == 5900u);
    /* Preserved factory-calibrated PMIC TLRA_OL 5930 us (168.6 Hz) */
    assert(c.initial_tlra_us == 5930u);
    assert(c.lra_period_us == 5930u);
    assert(c.tlra_source == DADA_HAPTICS_TLRA_SRC_PMIC_OL);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_VMAX_REG] == 41u); /* 2050 mV */
    assert(m.regs[DH_MOD_CFG][HAP_CFG_VMAX_HDRM_REG] == 10u); /* 500 mV */
    assert((m.regs[DH_MOD_CFG][HAP_CFG_AUTO_SHUTDOWN_REG] & HAP_WFHOLD_FIFO_BIT) == 0u);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_DRV_WF_SEL_REG] == HAP_WF_SINE);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_BRAKE_MODE_REG] == 0x41u);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_CAL_EN_REG] == 0x04u);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_AUTORES_REG] == 0xb9u);
    assert((m.regs[DH_MOD_CFG][HAP_CFG_ZX_SYNC_REG] & HAP_PDN_ZX_TO_FAULT_BIT) == 0u);
    assert((m.regs[DH_MOD_PTN][HAP_PTN_CL_VDRIVE_REG] & HAP_CL_VDRIVE_EN_BIT) != 0u);
    assert(m.regs[DH_MOD_PTN][0x70] == 0xffu && m.regs[DH_MOD_PTN][0x71] == 0x3fu &&
           m.regs[DH_MOD_PTN][0x72] == 0x1fu && m.regs[DH_MOD_PTN][0x73] == 0x00u);

    /* Cold boot with raw 7690 us TLRA_OL uses SDAM 5900 us when SDAM is present */
    mock_init_stock_dada(&m);
    m.regs[DH_MOD_CFG][HAP_CFG_TLRA_OL_HI_REG] = 0x06u;
    m.regs[DH_MOD_CFG][HAP_CFG_TLRA_OL_LO_REG] = 0x02u; /* 7690 us out of range */
    dh_core_defaults(&c);
    assert(dh_probe_and_init(&c, &io) == DH_OK);
    assert(c.lra_period_us == 5900u);
    assert(c.tlra_source == DADA_HAPTICS_TLRA_SRC_SDAM);

    /* When SDAM & HBOOST are absent and TLRA_OL is 0, falls back cleanly to nominal 5880 us with 0 errors */
    mock_init_stock_dada(&m);
    m.mod_present[DH_MOD_HBOOST] = 0;
    m.mod_present[DH_MOD_SDAM] = 0;
    m.regs[DH_MOD_CFG][HAP_CFG_TLRA_OL_HI_REG] = 0x00u;
    m.regs[DH_MOD_CFG][HAP_CFG_TLRA_OL_LO_REG] = 0x00u;
    dh_core_defaults(&c);
    assert(dh_probe_and_init(&c, &io) == DH_OK);
    assert(c.hboost_present == 0u && c.sdam_present == 0u && c.error_count == 0u);
    assert(c.lra_period_us == 5880u && c.tlra_source == DADA_HAPTICS_TLRA_SRC_NOMINAL);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_TLRA_OL_HI_REG] == 0x04u);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_TLRA_OL_LO_REG] == 0x98u);

    /* Registry-seeded calibration takes top priority */
    mock_init_stock_dada(&m);
    dh_core_defaults(&c);
    dh_seed_calibration(&c, 5915u, 0x240u);
    assert(dh_probe_and_init(&c, &io) == DH_OK);
    assert(c.lra_period_us == 5915u && c.rc_clk_cal_count == 0x240u);
    assert(c.tlra_source == DADA_HAPTICS_TLRA_SRC_REGISTRY);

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

static void test_direct_play_legacy_and_display_guard(void) {
    MOCK_PMIC m;
    mock_init_stock_dada(&m);
    DH_CORE c;
    dh_core_defaults(&c);
    DH_IO io = make_io(&m);
    assert(dh_probe_and_init(&c, &io) == DH_OK);

    /* Explicit FORCE_DIRECT volume-limit double pulse retains legacy DIRECT_PLAY behavior */
    uint32_t delay = 0u;
    assert(dh_pulse_mv(&c, 1200u, 2u, DADA_HAPTICS_PLAY_SRC_VOLUME_LIMIT | DADA_HAPTICS_PLAY_FORCE_DIRECT,
                       1000u, &delay) == DH_OK);
    assert(delay == 1u && c.phase == DH_PHASE_START && c.active.mode == DH_MODE_DIRECT);

    /* Ambient touch tap while busy is suppressed by default (TOUCH_TAP off) or dropped when enabled */
    uint32_t drop_delay = 99u;
    assert(dh_pulse_mv(&c, 800u, 1u, DADA_HAPTICS_PLAY_SRC_TOUCH_TAP, 1000u, &drop_delay) == DH_ERR_OFF);
    assert(c.suppressed_off == 1u);
    assert(dh_pulse_mv(&c, 800u, 1u, DADA_HAPTICS_PLAY_SRC_KEYS, 1000u, &drop_delay) == DH_ERR_BUSY);
    assert(c.busy_drops == 1u);

    /* Start DIRECT pulse 1 */
    assert(dh_tick(&c, 1001u, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_PLAYING && c.running == 1u && delay == 18u);
    assert(m.regs[DH_MOD_PTN][HAP_PTN_DIRECT_PLAY_REG] == dh_voltage_to_amplitude(1200u));
    assert((m.regs[DH_MOD_CFG][HAP_CFG_EN_CTL_REG] & HAP_EN_BIT) != 0u);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_SPMI_PLAY_REG] == 0x81u);
    assert((m.regs[DH_MOD_CFG][HAP_CFG_TRIG_PRIORITY_REG] & HAP_SWR_IGNORE_BIT) != 0u);
    assert(c.direct_play_count == 1u && c.fifo_play_count == 0u);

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
    assert((m.regs[DH_MOD_CFG][HAP_CFG_TRIG_PRIORITY_REG] & HAP_SWR_IGNORE_BIT) == 0u);

    /* Gap elapsed -> starts pulse 2 */
    assert(dh_tick(&c, 1052u, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_PLAYING && c.play_count == 2u);

    /* Turning display off mid-pulse immediately transitions to braking & suppresses ambient pulses */
    assert(dh_set_display(&c, 0, 1058u, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_BRAKING);
    assert(dh_tick(&c, 1060u, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_IDLE && c.running == 0u);
    assert(dh_pulse_mv(&c, 800u, 1u, DADA_HAPTICS_PLAY_SRC_KEYS, 2000u, &delay) == DH_ERR_OFF);
    assert(c.suppressed_off == 2u);

    /* Explicit diagnostic flag allows testing even if display is off */
    DADA_HAPTICS_PLAY_REQ diag = { sizeof(diag), 128u, 25u, 0u, 0u, DADA_HAPTICS_PLAY_ALLOW_DISPLAY_OFF };
    assert(dh_play(&c, &diag, 2100u, &delay) == DH_OK);
    assert(dh_stop_sync(&c) == DH_OK);
}

static void test_fifo_presets_ambient_upgrade_and_custom_waveforms(void) {
    MOCK_PMIC m;
    mock_init_stock_dada(&m);
    DH_CORE c;
    dh_core_defaults(&c);
    DH_IO io = make_io(&m);
    assert(dh_probe_and_init(&c, &io) == DH_OK);

    /* 1. TOUCH_TAP is off by default; when enabled, upgrades to crisp 8 kHz deadbeat LIGHT_CLICK (6.0 ms @ 6200 mV) */
    uint32_t delay = 0u;
    assert(dh_pulse_mv(&c, 800u, 1u, DADA_HAPTICS_PLAY_SRC_TOUCH_TAP, 1000u, &delay) == DH_ERR_OFF);
    assert(dh_set_config(&c, DADA_HAPTICS_FB_ALL, 100u) == DH_OK);
    assert(dh_pulse_mv(&c, 800u, 1u, DADA_HAPTICS_PLAY_SRC_TOUCH_TAP, 1000u, &delay) == DH_OK);
    assert(c.active.mode == DH_MODE_FIFO && c.active.effect_id == DADA_HAPTICS_EFFECT_LIGHT_CLICK);
    assert(c.touch_pulses == 1u);

    assert(dh_tick(&c, 1001u, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_PLAYING && c.running == 1u && c.fifo_play_count == 1u);
    assert(m.fifo_flush_count == 1u && m.fifo_len == 48u && c.last_fifo_loaded_fill == 48u);
    assert((int8_t)m.fifo_buf[0] == 0 && (int8_t)m.fifo_buf[12] == 127 && (int8_t)m.fifo_buf[47] == 0);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_VMAX_REG] == (6200u / 50u));
    assert(m.regs[DH_MOD_CFG][HAP_CFG_VMAX_HDRM_REG] == (1000u / 50u));
    assert((m.regs[DH_MOD_CFG][HAP_CFG_DRV_WF_SEL_REG] & HAP_DRV_WF_SEL_MASK) == HAP_WF_NO_MODULATION);
    assert((m.regs[DH_MOD_CFG][HAP_CFG_AUTORES_REG] & HAP_AUTORES_EN_BIT) == 0u);
    assert((m.regs[DH_MOD_PTN][HAP_PTN_FIFO_PLAY_RATE_REG] & HAP_FIFO_PLAY_RATE_MASK) == DADA_HAPTICS_PERIOD_8KHZ);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_SPMI_PLAY_REG] == 0x80u); /* FIFO | PLAY_EN */

    /* Simulate 1 FIFO drain poll before FIFO empties */
    m.fifo_drain_polls = 1u;
    uint64_t end_ms = 1001u + delay;
    assert(dh_tick(&c, end_ms, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_PLAYING && delay == DH_BRAKE_POLL_MS);

    /* Next poll sees FIFO_EMPTY -> de-asserts PLAY_EN and enters BRAKING */
    assert(dh_tick(&c, end_ms + 2u, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_BRAKING && m.regs[DH_MOD_CFG][HAP_CFG_SPMI_PLAY_REG] == 0x00u);
    assert(dh_tick(&c, end_ms + 4u, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_IDLE && c.running == 0u);
    assert((m.regs[DH_MOD_PTN][HAP_PTN_FIFO_PLAY_RATE_REG] & HAP_FIFO_PLAY_RATE_MASK) == DADA_HAPTICS_PERIOD_TLRA);
    assert((m.regs[DH_MOD_CFG][HAP_CFG_DRV_WF_SEL_REG] & HAP_DRV_WF_SEL_MASK) == HAP_WF_SINE);

    /* 2. TOUCH_HOLD upgrades to weighty deadbeat 8 kHz HEAVY_CLICK @ 7600 mV (120 samples, 1500 mV headroom) */
    assert(dh_pulse_mv(&c, 1200u, 1u, DADA_HAPTICS_PLAY_SRC_TOUCH_HOLD, 2000u, &delay) == DH_OK);
    assert(dh_tick(&c, 2001u, &delay) == DH_OK);
    assert(c.active.effect_id == DADA_HAPTICS_EFFECT_HEAVY_CLICK && m.fifo_len == 120u);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_VMAX_REG] == (7600u / 50u));
    assert(m.regs[DH_MOD_CFG][HAP_CFG_VMAX_HDRM_REG] == (1500u / 50u));
    assert(dh_stop_sync(&c) == DH_OK);

    /* 2b. STOCK_DT (<4 bytes) still zero-pads to 4 bytes for HAP530 FIFO word packer */
    DADA_HAPTICS_FIFO_REQ stock_req;
    memset(&stock_req, 0, sizeof(stock_req));
    stock_req.size = sizeof(stock_req);
    stock_req.effect_id = DADA_HAPTICS_EFFECT_STOCK_DT;
    assert(dh_play_fifo(&c, &stock_req, 2500u, &delay) == DH_OK);
    assert(dh_tick(&c, 2501u, &delay) == DH_OK);
    assert(m.fifo_len == 4u && (int8_t)m.fifo_buf[0] == 127 && (int8_t)m.fifo_buf[1] == 127 &&
           (int8_t)m.fifo_buf[2] == 0 && (int8_t)m.fifo_buf[3] == 0);
    assert(dh_stop_sync(&c) == DH_OK);

    /* 3. VOLUME_LIMIT maps to repeated crisp 9 ms deadbeat CLICKs (pulses=2 -> repeat_count=1) */
    assert(dh_pulse_mv(&c, 1200u, 2u, DADA_HAPTICS_PLAY_SRC_VOLUME_LIMIT, 3000u, &delay) == DH_OK);
    assert(c.active.effect_id == DADA_HAPTICS_EFFECT_CLICK && c.active.repeats_remaining == 1u);
    assert(dh_stop_sync(&c) == DH_OK);

    /* 4. Custom 8 kHz signed FIFO waveform selects WF_NO_MODULATION + manual RC clk cal and restores WF_SINE + AUTO on stop */
    DADA_HAPTICS_FIFO_REQ custom;
    memset(&custom, 0, sizeof(custom));
    custom.size = sizeof(custom);
    custom.effect_id = DADA_HAPTICS_EFFECT_CUSTOM;
    custom.vmax_mv = 6400u;
    custom.period_code = DADA_HAPTICS_PERIOD_8KHZ;
    custom.sample_count = 32u;
    for (unsigned i = 0; i < 32u; i++)
        custom.samples[i] = (i < 24u) ? (int8_t)(20 + i * 4) : (int8_t)(-80);

    assert(dh_set_config(&c, DADA_HAPTICS_FB_ALL, 50u) == DH_OK);
    assert(dh_play_fifo(&c, &custom, 4000u, &delay) == DH_OK);
    assert(dh_tick(&c, 4001u, &delay) == DH_OK);
    assert(m.fifo_len == 32u);
    assert((int8_t)m.fifo_buf[0] == 10 && (int8_t)m.fifo_buf[24] == -40); /* 50% intensity preserving sign */
    assert(m.regs[DH_MOD_CFG][HAP_CFG_VMAX_REG] == (6400u / 50u));
    assert(m.regs[DH_MOD_CFG][HAP_CFG_VMAX_HDRM_REG] == (1000u / 50u));
    assert((m.regs[DH_MOD_CFG][HAP_CFG_DRV_WF_SEL_REG] & HAP_DRV_WF_SEL_MASK) == HAP_WF_NO_MODULATION);
    assert((m.regs[DH_MOD_CFG][HAP_CFG_CAL_EN_REG] & HAP_RC_CLK_CAL_MASK) == HAP_RC_CLK_CAL_MANUAL);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_RC_CLK_CAL_HI_REG] == 0x02u);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_RC_CLK_CAL_LO_REG] == 0x3au);
    assert(dh_tick(&c, 4001u + delay, &delay) == DH_OK && c.phase == DH_PHASE_BRAKING);
    assert(dh_tick(&c, 4020u, &delay) == DH_OK && c.phase == DH_PHASE_IDLE);
    assert((m.regs[DH_MOD_CFG][HAP_CFG_DRV_WF_SEL_REG] & HAP_DRV_WF_SEL_MASK) == HAP_WF_SINE);
    assert((m.regs[DH_MOD_CFG][HAP_CFG_CAL_EN_REG] & HAP_RC_CLK_CAL_MASK) == HAP_RC_CLK_CAL_AUTO);

    /* 5. Reject out-of-range FIFO VMAX (>8200 mV) or invalid period/count; clamp long FIFO (>45 ms) to 3600 mV */
    custom.vmax_mv = 8500u;
    assert(dh_play_fifo(&c, &custom, 5000u, &delay) == DH_ERR_INVALID);
    custom.vmax_mv = 7000u;
    custom.period_code = DADA_HAPTICS_PERIOD_TLRA; /* 32 * 5.93 ms = 190 ms > 45 ms -> clamped to 3600 mV */
    assert(dh_play_fifo(&c, &custom, 5000u, &delay) == DH_OK);
    assert(c.active.vmax_mv == DH_FIFO_LONG_MAX_VMAX_MV);
    assert(dh_stop_sync(&c) == DH_OK);
    custom.period_code = 7u; /* reserved */
    assert(dh_play_fifo(&c, &custom, 5100u, &delay) == DH_ERR_INVALID);
}

static void test_f0_calibration_and_ext_snapshot(void) {
    MOCK_PMIC m;
    mock_init_stock_dada(&m);
    DH_CORE c;
    dh_core_defaults(&c);
    DH_IO io = make_io(&m);
    assert(dh_probe_and_init(&c, &io) == DH_OK);

    /* Simulate realistic 169 Hz auto-resonance lock (raw ~5850 us + 70 us rev_t_lra_us = 5920 us) */
    m.autores_cal_done = 1;
    m.cal_tlra_cl_sts = 1755u;
    m.last_good_tlra_cl_sts = 3510u; /* (3510^2 * 833333 / 1755) / 1e6 = 5850 us -> +70 = 5920 us */

    DADA_HAPTICS_CAL_RESULT res;
    assert(dh_calibrate_f0(&c, 0u, &res) == DH_OK);
    assert(m.sleep_calls == 1u && m.sleep_ms_total == 150u);
    assert(res.status == 0u);
    assert(res.lra_period_us == 5920u);
    assert(res.tlra_source == DADA_HAPTICS_TLRA_SRC_AUTORES);
    assert(res.sdam_nominal_ohm == 8u);
    assert(c.lra_period_us == 5920u && c.cal_count == 1u);
    /* Restored saved DRV_DUTY and stock 2050 mV VMAX after calibration */
    assert(m.regs[DH_MOD_CFG][HAP_CFG_DRV_DUTY_CFG_REG] == 0xd0u);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_VMAX_REG] == (DH_STOCK_VMAX_MV / 50u));
    /* TLRA_OL updated to 5920 / 5 = 1184 = 0x04a0 */
    assert(m.regs[DH_MOD_CFG][HAP_CFG_TLRA_OL_HI_REG] == 0x04u);
    assert(m.regs[DH_MOD_CFG][HAP_CFG_TLRA_OL_LO_REG] == 0xa0u);

    DADA_HAPTICS_EXT_SNAPSHOT ext;
    dh_fill_ext_snapshot(&c, &ext);
    assert(ext.size == sizeof(ext) && ext.version == DADA_HAPTICS_EXT_SNAPSHOT_VERSION);
    assert(ext.hboost_present == 1u && ext.sdam_present == 1u && ext.sdam_nominal_ohm == 8u);
    assert(ext.cl_tlra_us == 5920u && ext.cal_count == 1u && ext.tlra_source == DADA_HAPTICS_TLRA_SRC_AUTORES);
}

static void test_hid_simple_haptics_controller(void) {
    MOCK_PMIC m;
    mock_init_stock_dada(&m);
    DH_CORE c;
    dh_core_defaults(&c);
    DH_IO io = make_io(&m);
    assert(dh_probe_and_init(&c, &io) == DH_OK);

    /* Capabilities Feature Report 1 (33 bytes: 8 HUTRR63b waveforms 0x1003..0x100A) */
    uint8_t cap[40];
    size_t n = 0u;
    assert(dh_hid_get_feature(&c, DH_HID_REPORT_CAPABILITIES, cap, sizeof(cap), &n) == DH_OK);
    assert(n == 33u && cap[0] == DH_HID_REPORT_CAPABILITIES);
    assert((cap[1] | (cap[2] << 8)) == 0x1003);   /* CLICK */
    assert((cap[5] | (cap[6] << 8)) == 0x1005);   /* RUMBLE */
    assert((cap[15] | (cap[16] << 8)) == 0x100a); /* ERROR */
    assert((cap[17] | (cap[18] << 8)) == 12);     /* CLICK duration 12 ms */
    assert((cap[21] | (cap[22] << 8)) == 120);    /* RUMBLE duration 120 ms */
    assert((cap[31] | (cap[32] << 8)) == 12);     /* ERROR duration 12 ms */

    /* AutoTrigger Feature Report 2 round-trip (up to Ordinal 10) */
    uint8_t auto_set[6] = { DH_HID_REPORT_AUTOTRIGGER, DH_HID_ORDINAL_SUCCESS, 0x04, 0x00, 0x0d, 0x00 };
    uint32_t delay = 0u;
    assert(dh_hid_set_feature(&c, DH_HID_REPORT_AUTOTRIGGER, auto_set, sizeof(auto_set), 3000u, &delay) == DH_OK);
    uint8_t auto_get[6] = {0};
    assert(dh_hid_get_feature(&c, DH_HID_REPORT_AUTOTRIGGER, auto_get, sizeof(auto_get), &n) == DH_OK);
    assert(n == 6u && memcmp(auto_set, auto_get, 6u) == 0);

    /* Output Report 3: Manual Trigger CLICK at 50% intensity -> 8 kHz deadbeat FIFO CLICK mode */
    uint8_t manual_click[6] = { DH_HID_REPORT_MANUAL, DH_HID_ORDINAL_CLICK, 50u, 0u, 0u, 0u };
    assert(dh_hid_write_report(&c, DH_HID_REPORT_MANUAL, manual_click, sizeof(manual_click), 3100u, &delay) == DH_OK);
    assert(c.hid_triggers == 1u && c.phase == DH_PHASE_START && c.active.mode == DH_MODE_FIFO);
    assert(dh_tick(&c, 3101u, &delay) == DH_OK);
    assert(c.running == 1u && c.last_effect_id == DADA_HAPTICS_EFFECT_CLICK && m.fifo_len == 96u);
    assert((int8_t)m.fifo_buf[0] == 0 && (int8_t)m.fifo_buf[12] == 64 && (int8_t)m.fifo_buf[35] == -64);

    /* Preempt FIFO CLICK with DIRECT BUZZ -> cleanly brakes FIFO then starts DIRECT */
    uint8_t manual_buzz[6] = { DH_HID_REPORT_MANUAL, DH_HID_ORDINAL_BUZZ, 80u, 0u, 0u, 0u };
    assert(dh_hid_write_report(&c, DH_HID_REPORT_MANUAL, manual_buzz, sizeof(manual_buzz), 3103u, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_BRAKING && c.preempt_rearm == 1u);
    assert(dh_tick(&c, 3105u, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_START && c.active.mode == DH_MODE_DIRECT);
    assert(dh_tick(&c, 3106u, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_PLAYING && c.running == 1u && m.regs[DH_MOD_CFG][HAP_CFG_SPMI_PLAY_REG] == 0x81u);

    /* Output Report 3: Manual Trigger STOP stops immediately */
    uint8_t manual_stop[6] = { DH_HID_REPORT_MANUAL, DH_HID_ORDINAL_STOP, 100u, 0u, 0u, 0u };
    assert(dh_hid_write_report(&c, DH_HID_REPORT_MANUAL, manual_stop, sizeof(manual_stop), 3110u, &delay) == DH_OK);
    assert(c.phase == DH_PHASE_BRAKING);
    assert(dh_tick(&c, 3112u, &delay) == DH_OK);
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
    test_probe_sdam_hboost_and_tlra_priority();
    test_direct_play_legacy_and_display_guard();
    test_fifo_presets_ambient_upgrade_and_custom_waveforms();
    test_f0_calibration_and_ext_snapshot();
    test_hid_simple_haptics_controller();
    test_compat_atomics();
    printf("dada_haptics host tests passed\n");
    return 0;
}

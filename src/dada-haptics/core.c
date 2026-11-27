/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Xiaomi 15 (dada) PMIH0108 HAP530 DIRECT_PLAY core & HID SimpleHapticsController.
 * Hardware sequence derived from dada_linux drivers/input/misc/qcom-pmih0108-haptics.c
 * and verified against live Xiaomi 15 SPMI SID 7 (0xf000 / 0xf100) register state.
 */
#include "core.h"
#include <string.h>

static const uint8_t kStockBrakePattern[HAP_BRAKE_SAMPLES] = {
    0xff, 0x3f, 0x1f, 0x00, 0x00, 0x00, 0x00, 0x00
};

typedef struct {
    uint16_t usage;
    uint16_t duration_ms;
    uint8_t base_amplitude;
} DH_WAVEFORM_SPEC;

/* Ordinals 3..7 (Ordinal 1 = implicit NONE 0x1001, Ordinal 2 = implicit STOP 0x1002) */
static const DH_WAVEFORM_SPEC kWaveforms[DH_HID_WAVEFORM_COUNT] = {
    { 0x1003u,  18u, 155u }, /* WAVEFORM_CLICK   (~1250 mV crisp click) */
    { 0x1004u,  65u, 180u }, /* WAVEFORM_BUZZ    (~1450 mV buzz) */
    { 0x1005u, 120u, 220u }, /* WAVEFORM_RUMBLE  (~1770 mV rumble) */
    { 0x1006u,  18u, 125u }, /* WAVEFORM_PRESS   (~1000 mV press) */
    { 0x1007u,  12u,  90u }, /* WAVEFORM_RELEASE (~720 mV light release) */
};

/*
 * Standard USB HID Usage Tables Section 19 (HUTRR63b) SimpleHapticsController
 * Report Descriptor for Windows 10/11 Windows.Devices.Haptics:
 *   - Report ID 1 (Feature, 21 bytes): Waveform List (Ordinals 3..7) + Duration List (ms)
 *   - Report ID 2 (Feature,  6 bytes): Auto Trigger (uint8) + Auto Associated Control (uint32)
 *   - Report ID 3 (Output,   6 bytes): Manual Trigger (uint8) + Intensity (uint8 0..100)
 *                                      + Repeat Count (uint8) + Retrigger Period (uint16 ms)
 */
const uint8_t g_dh_hid_report_descriptor[] = {
    0x05, 0x0e,                   /* Usage Page (Haptics 0x0E) */
    0x09, 0x01,                   /* Usage (Simple Haptics Controller 0x01) */
    0xa1, 0x01,                   /* Collection (Application) */

    /* Feature Report 1: Waveform List + Duration List */
    0x85, DH_HID_REPORT_CAPABILITIES,
    0x05, 0x0e,                   /*   Usage Page (Haptics) */
    0x09, 0x10,                   /*   Usage (Waveform List) */
    0xa1, 0x02,                   /*   Collection (Logical) */
    0x05, 0x0a,                   /*     Usage Page (Ordinal) */
    0x19, 0x03,                   /*     Usage Minimum (Ordinal 3) */
    0x29, 0x07,                   /*     Usage Maximum (Ordinal 7) */
    0x15, 0x00,                   /*     Logical Minimum (0) */
    0x26, 0xff, 0x2f,             /*     Logical Maximum (0x2FFF) */
    0x75, 0x10,                   /*     Report Size (16) */
    0x95, 0x05,                   /*     Report Count (5) */
    0xb1, 0x03,                   /*     Feature (Const, Var, Abs) */
    0xc0,                         /*   End Collection */
    0x05, 0x0e,                   /*   Usage Page (Haptics) */
    0x09, 0x11,                   /*   Usage (Duration List) */
    0xa1, 0x02,                   /*   Collection (Logical) */
    0x05, 0x0a,                   /*     Usage Page (Ordinal) */
    0x19, 0x03,                   /*     Usage Minimum (Ordinal 3) */
    0x29, 0x07,                   /*     Usage Maximum (Ordinal 7) */
    0x15, 0x00,                   /*     Logical Minimum (0) */
    0x26, 0xd0, 0x07,             /*     Logical Maximum (2000) */
    0x55, 0x0d,                   /*     Unit Exponent (-3 -> milliseconds) */
    0x66, 0x01, 0x10,             /*     Unit (SI Linear: Seconds) */
    0x75, 0x10,                   /*     Report Size (16) */
    0x95, 0x05,                   /*     Report Count (5) */
    0xb1, 0x03,                   /*     Feature (Const, Var, Abs) */
    0xc0,                         /*   End Collection */
    0x55, 0x00,                   /*   Unit Exponent (0) */
    0x65, 0x00,                   /*   Unit (None) */

    /* Feature Report 2: Auto Trigger + Auto Trigger Associated Control */
    0x85, DH_HID_REPORT_AUTOTRIGGER,
    0x05, 0x0e,                   /*   Usage Page (Haptics) */
    0x09, 0x20,                   /*   Usage (Auto Trigger) */
    0x15, 0x01,                   /*   Logical Minimum (1) */
    0x25, 0x07,                   /*   Logical Maximum (7) */
    0x75, 0x08,                   /*   Report Size (8) */
    0x95, 0x01,                   /*   Report Count (1) */
    0xb1, 0x02,                   /*   Feature (Data, Var, Abs) */
    0x09, 0x22,                   /*   Usage (Auto Trigger Associated Control) */
    0x15, 0x00,                   /*   Logical Minimum (0) */
    0x27, 0xff, 0xff, 0xff, 0x7f, /*   Logical Maximum (0x7FFFFFFF) */
    0x75, 0x20,                   /*   Report Size (32) */
    0x95, 0x01,                   /*   Report Count (1) */
    0xb1, 0x02,                   /*   Feature (Data, Var, Abs) */

    /* Output Report 3: Manual Trigger + Intensity + Repeat Count + Retrigger Period */
    0x85, DH_HID_REPORT_MANUAL,
    0x05, 0x0e,                   /*   Usage Page (Haptics) */
    0x09, 0x21,                   /*   Usage (Manual Trigger) */
    0x15, 0x01,                   /*   Logical Minimum (1) */
    0x25, 0x07,                   /*   Logical Maximum (7) */
    0x75, 0x08,                   /*   Report Size (8) */
    0x95, 0x01,                   /*   Report Count (1) */
    0x91, 0x02,                   /*   Output (Data, Var, Abs) */
    0x09, 0x23,                   /*   Usage (Intensity) */
    0x15, 0x00,                   /*   Logical Minimum (0) */
    0x25, 0x64,                   /*   Logical Maximum (100) */
    0x75, 0x08,                   /*   Report Size (8) */
    0x95, 0x01,                   /*   Report Count (1) */
    0x91, 0x02,                   /*   Output (Data, Var, Abs) */
    0x09, 0x24,                   /*   Usage (Repeat Count) */
    0x15, 0x00,                   /*   Logical Minimum (0) */
    0x26, 0xff, 0x00,             /*   Logical Maximum (255) */
    0x75, 0x08,                   /*   Report Size (8) */
    0x95, 0x01,                   /*   Report Count (1) */
    0x91, 0x02,                   /*   Output (Data, Var, Abs) */
    0x09, 0x25,                   /*   Usage (Retrigger Period) */
    0x55, 0x0d,                   /*   Unit Exponent (-3 -> milliseconds) */
    0x66, 0x01, 0x10,             /*   Unit (SI Linear: Seconds) */
    0x15, 0x00,                   /*   Logical Minimum (0) */
    0x26, 0xd0, 0x07,             /*   Logical Maximum (2000) */
    0x75, 0x10,                   /*   Report Size (16) */
    0x95, 0x01,                   /*   Report Count (1) */
    0x91, 0x02,                   /*   Output (Data, Var, Abs) */
    0x55, 0x00,                   /*   Unit Exponent (0) */
    0x65, 0x00,                   /*   Unit (None) */

    0xc0                          /* End Collection */
};
const size_t g_dh_hid_report_descriptor_size = sizeof(g_dh_hid_report_descriptor);

static int reg_read(DH_CORE *c, unsigned mod, uint8_t reg, uint8_t *val) {
    if (!c->io.read_reg)
        return DH_ERR_INVALID;
    int rc = c->io.read_reg(c->io.cookie, mod, reg, val);
    if (rc != 0) {
        c->error_count++;
        c->last_error = DH_ERR_IO;
        return DH_ERR_IO;
    }
    return DH_OK;
}

static int reg_write(DH_CORE *c, unsigned mod, uint8_t reg, uint8_t val) {
    if (!c->io.write_reg)
        return DH_ERR_INVALID;
    int rc = c->io.write_reg(c->io.cookie, mod, reg, val);
    if (rc != 0) {
        c->error_count++;
        c->last_error = DH_ERR_IO;
        return DH_ERR_IO;
    }
    return DH_OK;
}

static int reg_update(DH_CORE *c, unsigned mod, uint8_t reg, uint8_t mask, uint8_t val) {
    uint8_t cur = 0;
    int rc = reg_read(c, mod, reg, &cur);
    if (rc != DH_OK)
        return rc;
    uint8_t next = (uint8_t)((cur & (uint8_t)~mask) | (val & mask));
    return reg_write(c, mod, reg, next);
}

static void stall_us(DH_CORE *c, unsigned us) {
    if (c->io.stall_us)
        c->io.stall_us(c->io.cookie, us);
}

void dh_core_defaults(DH_CORE *c) {
    memset(c, 0, sizeof(*c));
    c->display_on = 1;
    c->vmax_mv = DH_STOCK_VMAX_MV;
    c->lra_period_us = DH_NOMINAL_TLRA_US;
    c->feedback_mask = DADA_HAPTICS_FB_ALL;
    c->intensity_percent = 100u;
    c->hid_auto_trigger = DH_HID_ORDINAL_NONE;
}

uint8_t dh_voltage_to_amplitude(uint32_t voltage_mv) {
    if (voltage_mv == 0u)
        return 0u;
    if (voltage_mv >= DH_STOCK_VMAX_MV)
        return 255u;
    uint32_t amp = (voltage_mv * 255u + (DH_STOCK_VMAX_MV / 2u)) / DH_STOCK_VMAX_MV;
    return (uint8_t)(amp == 0u ? 1u : (amp > 255u ? 255u : amp));
}

static uint8_t scale_amplitude(const DH_CORE *c, uint32_t raw_amp) {
    if (raw_amp == 0u)
        return 0u;
    if (raw_amp > 255u)
        raw_amp = 255u;
    uint32_t pct = c->intensity_percent;
    if (pct < 10u)
        pct = 10u;
    if (pct > 100u)
        pct = 100u;
    uint32_t scaled = (raw_amp * pct + 50u) / 100u;
    return (uint8_t)(scaled == 0u ? 1u : (scaled > 255u ? 255u : scaled));
}

int dh_stop_sync(DH_CORE *c) {
    if (!c)
        return DH_ERR_INVALID;
    int err = reg_write(c, DH_MOD_CFG, HAP_CFG_SPMI_PLAY_REG, HAP_DIRECT_PLAY);
    if (err == DH_OK) {
        uint8_t hpwr = 0;
        int disabled = 0;
        for (unsigned i = 0; i < 60u; i++) {
            err = reg_read(c, DH_MOD_CFG, HAP_CFG_HPWR_INTF_REG, &hpwr);
            if (err != DH_OK)
                break;
            c->last_hpwr_status = hpwr;
            if ((hpwr & HAP_HPWR_STATUS_MASK) == HAP_HPWR_DISABLED) {
                disabled = 1;
                break;
            }
            stall_us(c, 500u);
        }
        if (err == DH_OK && !disabled) {
            c->error_count++;
            err = DH_ERR_TIMEOUT;
        }
        stall_us(c, 500u);
    }

    /* Always execute final amplitude zeroing and HAP_EN clear even after error */
    int next_err = reg_write(c, DH_MOD_PTN, HAP_PTN_DIRECT_PLAY_REG, 0u);
    if (err == DH_OK && next_err != DH_OK)
        err = next_err;

    next_err = reg_update(c, DH_MOD_CFG, HAP_CFG_EN_CTL_REG, HAP_EN_BIT, 0u);
    if (err == DH_OK && next_err != DH_OK)
        err = next_err;

    if (c->running)
        c->stop_count++;
    c->running = 0;
    c->phase = DH_PHASE_IDLE;
    c->repeats_remaining = 0;
    c->preempt_rearm = 0;
    if (err != DH_OK)
        c->last_error = err;
    return err;
}

static int hw_set_vmax(DH_CORE *c, uint32_t vmax_mv) {
    if (vmax_mv < HAP_VMAX_STEP_MV || vmax_mv > DH_STOCK_VMAX_MV)
        return DH_ERR_INVALID;

    /* HAP530 requires closed-loop drive to be paused while updating VMAX */
    int err = reg_update(c, DH_MOD_CFG, HAP_CFG_ZX_SYNC_REG,
                         HAP_PDN_ZX_TO_FAULT_BIT, HAP_PDN_ZX_TO_FAULT_BIT);
    if (err != DH_OK)
        goto restore;

    err = reg_update(c, DH_MOD_PTN, HAP_PTN_CL_VDRIVE_REG, HAP_CL_VDRIVE_EN_BIT, 0u);
    if (err != DH_OK)
        goto restore;

    err = reg_write(c, DH_MOD_CFG, HAP_CFG_FAULT_CLR_REG, HAP_FAULT_CLR_MASK);
    if (err != DH_OK)
        goto restore;

    err = reg_write(c, DH_MOD_CFG, HAP_CFG_VMAX_HDRM_REG,
                    (uint8_t)(DH_STOCK_HDRM_MV / HAP_VMAX_STEP_MV));
    if (err != DH_OK)
        goto restore;

    err = reg_write(c, DH_MOD_CFG, HAP_CFG_VMAX_REG,
                    (uint8_t)(vmax_mv / HAP_VMAX_STEP_MV));
    if (err != DH_OK)
        goto restore;

    {
        uint8_t hpwr = 0;
        int settled = 0;
        for (unsigned i = 0; i < 20u; i++) {
            err = reg_read(c, DH_MOD_CFG, HAP_CFG_HPWR_INTF_REG, &hpwr);
            if (err != DH_OK)
                break;
            c->last_hpwr_status = hpwr;
            uint8_t st = hpwr & HAP_HPWR_STATUS_MASK;
            if (st == HAP_HPWR_DISABLED || st == HAP_HPWR_READY) {
                settled = 1;
                break;
            }
            stall_us(c, 500u);
        }
        if (err == DH_OK && !settled) {
            c->error_count++;
            err = DH_ERR_TIMEOUT;
        }
    }

restore:
    {
        int r1 = reg_update(c, DH_MOD_CFG, HAP_CFG_ZX_SYNC_REG, HAP_PDN_ZX_TO_FAULT_BIT, 0u);
        if (err == DH_OK && r1 != DH_OK)
            err = r1;
        int r2 = reg_update(c, DH_MOD_PTN, HAP_PTN_CL_VDRIVE_REG,
                            HAP_CL_VDRIVE_EN_BIT, HAP_CL_VDRIVE_EN_BIT);
        if (err == DH_OK && r2 != DH_OK)
            err = r2;
    }
    if (err != DH_OK)
        c->last_error = err;
    return err;
}

int dh_probe_and_init(DH_CORE *c, const DH_IO *io) {
    if (!c || !io || !io->read_reg || !io->write_reg)
        return DH_ERR_INVALID;
    c->io = *io;
    c->initialized = 0;
    c->online = 0;

    /* 1. Verify HAP530 CFG (0xf000) and PTN (0xf100) peripheral identities before any write */
    if (reg_read(c, DH_MOD_CFG, HAP_REVISION_REG, &c->cfg_rev_minor) != DH_OK ||
        reg_read(c, DH_MOD_CFG, HAP_REVISION2_REG, &c->cfg_rev_major) != DH_OK ||
        reg_read(c, DH_MOD_CFG, HAP_PERIPH_TYPE_REG, &c->cfg_type) != DH_OK ||
        reg_read(c, DH_MOD_CFG, HAP_PERIPH_SUBTYPE_REG, &c->cfg_subtype) != DH_OK ||
        reg_read(c, DH_MOD_CFG, HAP_CFG_HW_CONFIG_REG, &c->cfg_hw_config) != DH_OK)
        return DH_ERR_IO;

    if (reg_read(c, DH_MOD_PTN, HAP_REVISION_REG, &c->ptn_rev_minor) != DH_OK ||
        reg_read(c, DH_MOD_PTN, HAP_REVISION2_REG, &c->ptn_rev_major) != DH_OK ||
        reg_read(c, DH_MOD_PTN, HAP_PERIPH_TYPE_REG, &c->ptn_type) != DH_OK ||
        reg_read(c, DH_MOD_PTN, HAP_PERIPH_SUBTYPE_REG, &c->ptn_subtype) != DH_OK)
        return DH_ERR_IO;

    if (c->cfg_rev_major != HAP530_MAJOR_REV || c->cfg_type != HAP_PERIPH_TYPE ||
        c->cfg_subtype != HAP_CFG_SUBTYPE || !(c->cfg_hw_config & HAP_HV_DRIVER_BIT) ||
        c->ptn_rev_major != HAP530_MAJOR_REV || c->ptn_type != HAP_PERIPH_TYPE ||
        c->ptn_subtype != HAP_PTN_SUBTYPE) {
        c->last_error = DH_ERR_UNSUP;
        return DH_ERR_UNSUP;
    }

    /* Read any existing factory-calibrated TLRA_OL seeded by PMIC/SDAM */
    uint8_t tlra_hi = 0, tlra_lo = 0;
    if (reg_read(c, DH_MOD_CFG, HAP_CFG_TLRA_OL_HI_REG, &tlra_hi) != DH_OK ||
        reg_read(c, DH_MOD_CFG, HAP_CFG_TLRA_OL_LO_REG, &tlra_lo) != DH_OK)
        return DH_ERR_IO;
    uint32_t raw_tlra = (((uint32_t)(tlra_hi & 0x0fu) << 8) | tlra_lo) * HAP_TLRA_STEP_US;
    c->initial_tlra_us = raw_tlra;
    if (raw_tlra >= DH_MIN_FACTORY_TLRA_US && raw_tlra <= DH_MAX_FACTORY_TLRA_US)
        c->lra_period_us = raw_tlra;
    else
        c->lra_period_us = DH_NOMINAL_TLRA_US;

    /* 2. Quiesce hardware and configure DIRECT_PLAY mode */
    int err = dh_stop_sync(c);
    if (err != DH_OK)
        return err;

    err = reg_write(c, DH_MOD_CFG, HAP_CFG_INT_EN_CLR_REG, HAP_FIFO_EMPTY_BIT);
    if (err != DH_OK)
        return err;

    err = reg_update(c, DH_MOD_CFG, HAP_CFG_AUTO_SHUTDOWN_REG, HAP_WFHOLD_FIFO_BIT, 0u);
    if (err != DH_OK)
        return err;

    err = hw_set_vmax(c, DH_STOCK_VMAX_MV);
    if (err != DH_OK)
        return err;

    err = reg_update(c, DH_MOD_CFG, HAP_CFG_DRV_WF_SEL_REG,
                     HAP_DRV_WF_SEL_MASK | HAP_DRV_WF_FMT_BIT, HAP_WF_SINE);
    if (err != DH_OK)
        return err;

    err = reg_update(c, DH_MOD_CFG, HAP_CFG_BRAKE_MODE_REG,
                     HAP_BRAKE_MODE_MASK | HAP_BRAKE_SINE_GAIN_MASK | HAP_BRAKE_WF_MASK,
                     (uint8_t)((HAP_BRAKE_CL << HAP_BRAKE_CL_SHIFT) | HAP_WF_SINE));
    if (err != DH_OK)
        return err;

    for (unsigned i = 0; i < HAP_BRAKE_SAMPLES; i++) {
        err = reg_write(c, DH_MOD_PTN, (uint8_t)(HAP_PTN_BRAKE_AMP_REG + i), kStockBrakePattern[i]);
        if (err != DH_OK)
            return err;
    }

    err = reg_update(c, DH_MOD_CFG, HAP_CFG_CAL_EN_REG, HAP_RC_CLK_CAL_MASK, HAP_RC_CLK_CAL_AUTO);
    if (err != DH_OK)
        return err;

    uint32_t period_steps = c->lra_period_us / HAP_TLRA_STEP_US;
    err = reg_write(c, DH_MOD_CFG, HAP_CFG_TLRA_OL_HI_REG, (uint8_t)((period_steps >> 8) & 0x0fu));
    if (err != DH_OK)
        return err;
    err = reg_write(c, DH_MOD_CFG, HAP_CFG_TLRA_OL_LO_REG, (uint8_t)(period_steps & 0xffu));
    if (err != DH_OK)
        return err;

    err = reg_update(c, DH_MOD_CFG, HAP_CFG_AUTORES_REG,
                     HAP_AUTORES_EN_BIT | HAP_AUTORES_DELAY_MASK | HAP_AUTORES_ERR_MASK,
                     (uint8_t)(HAP_AUTORES_EN_BIT |
                               (HAP_AUTORES_DELAY_7_CYC << HAP_AUTORES_DELAY_SHIFT) |
                               HAP_AUTORES_ERR_25_PCT));
    if (err != DH_OK)
        return err;

    c->vmax_mv = DH_STOCK_VMAX_MV;
    c->initialized = 1;
    c->online = 1;
    c->last_error = DH_OK;
    return DH_OK;
}

int dh_set_config(DH_CORE *c, uint32_t feedback_mask, uint32_t intensity_percent) {
    if (!c || (feedback_mask & ~DADA_HAPTICS_FB_ALL) ||
        intensity_percent < 10u || intensity_percent > 100u)
        return DH_ERR_INVALID;
    c->feedback_mask = feedback_mask;
    c->intensity_percent = intensity_percent;
    return DH_OK;
}

int dh_request_stop(DH_CORE *c, uint64_t now_ms, uint32_t *next_delay_ms) {
    if (!c || !next_delay_ms)
        return DH_ERR_INVALID;
    *next_delay_ms = 0u;
    c->repeats_remaining = 0;
    c->preempt_rearm = 0;
    if (c->phase == DH_PHASE_IDLE)
        return DH_OK;
    if (c->phase == DH_PHASE_START || c->phase == DH_PHASE_GAP) {
        c->phase = DH_PHASE_IDLE;
        return DH_OK;
    }
    if (c->phase == DH_PHASE_PLAYING) {
        c->phase_deadline_ms = now_ms;
        return dh_tick(c, now_ms, next_delay_ms);
    }
    /* Already in DH_PHASE_BRAKING */
    *next_delay_ms = DH_BRAKE_POLL_MS;
    return DH_OK;
}

int dh_set_display(DH_CORE *c, int display_on, uint64_t now_ms, uint32_t *next_delay_ms) {
    if (!c || !next_delay_ms)
        return DH_ERR_INVALID;
    *next_delay_ms = 0u;
    c->display_on = display_on ? 1u : 0u;
    if (!c->display_on && c->online && c->phase != DH_PHASE_IDLE)
        return dh_request_stop(c, now_ms, next_delay_ms);
    return DH_OK;
}

static uint32_t source_to_fb_flag(uint32_t src) {
    switch (src) {
    case DADA_HAPTICS_PLAY_SRC_TOUCH_TAP:    return DADA_HAPTICS_FB_TOUCH_TAP;
    case DADA_HAPTICS_PLAY_SRC_TOUCH_HOLD:   return DADA_HAPTICS_FB_TOUCH_HOLD;
    case DADA_HAPTICS_PLAY_SRC_KEYS:         return DADA_HAPTICS_FB_KEYS;
    case DADA_HAPTICS_PLAY_SRC_VOLUME_LIMIT: return DADA_HAPTICS_FB_VOLUME_LIMIT;
    case DADA_HAPTICS_PLAY_SRC_HID:          return DADA_HAPTICS_FB_HID_OS;
    default:                                 return 0u;
    }
}

int dh_play(DH_CORE *c, const DADA_HAPTICS_PLAY_REQ *req, uint64_t now_ms, uint32_t *next_delay_ms) {
    if (!c || !req || !next_delay_ms || req->size != sizeof(*req))
        return DH_ERR_INVALID;
    *next_delay_ms = 0u;
    if (!c->online || !c->initialized)
        return DH_ERR_OFF;

    /* Zero amplitude or zero duration means stop immediately */
    if (req->amplitude == 0u || req->duration_ms == 0u)
        return dh_request_stop(c, now_ms, next_delay_ms);

    if (req->amplitude > 255u || req->duration_ms > DH_MAX_DURATION_MS ||
        req->repeat_count > DH_MAX_REPEATS || (req->gap_ms != 0u && (req->gap_ms < 10u || req->gap_ms > 1000u)))
        return DH_ERR_INVALID;

    uint32_t src = req->flags & DADA_HAPTICS_PLAY_SRC_MASK;
    uint32_t fb_flag = source_to_fb_flag(src);
    int is_ambient = (src == DADA_HAPTICS_PLAY_SRC_TOUCH_TAP ||
                      src == DADA_HAPTICS_PLAY_SRC_TOUCH_HOLD ||
                      src == DADA_HAPTICS_PLAY_SRC_KEYS ||
                      src == DADA_HAPTICS_PLAY_SRC_VOLUME_LIMIT);

    c->pulse_requests++;
    if (fb_flag && !(c->feedback_mask & fb_flag)) {
        c->suppressed_off++;
        return DH_ERR_OFF;
    }
    if (!c->display_on && !(req->flags & DADA_HAPTICS_PLAY_ALLOW_DISPLAY_OFF)) {
        c->suppressed_off++;
        return DH_ERR_OFF;
    }

    if (is_ambient) {
        if (c->phase != DH_PHASE_IDLE || now_ms < c->cooldown_until_ms) {
            c->busy_drops++;
            return DH_ERR_BUSY;
        }
    }

    if (src == DADA_HAPTICS_PLAY_SRC_TOUCH_TAP || src == DADA_HAPTICS_PLAY_SRC_TOUCH_HOLD)
        c->touch_pulses++;
    else if (src == DADA_HAPTICS_PLAY_SRC_KEYS || src == DADA_HAPTICS_PLAY_SRC_VOLUME_LIMIT)
        c->key_pulses++;
    else if (src == DADA_HAPTICS_PLAY_SRC_HID)
        c->hid_triggers++;

    uint8_t amp = scale_amplitude(c, req->amplitude);
    uint32_t gap = req->gap_ms ? req->gap_ms : DH_DEFAULT_GAP_MS;

    /* If already playing and preempted by an explicit OS/HID/user waveform, update live or rearm after brake */
    if (c->phase == DH_PHASE_PLAYING) {
        int err = reg_write(c, DH_MOD_PTN, HAP_PTN_DIRECT_PLAY_REG, amp);
        if (err != DH_OK)
            return err;
        c->active_amplitude = amp;
        c->active_duration_ms = req->duration_ms;
        c->active_gap_ms = gap;
        c->repeats_remaining = (uint8_t)req->repeat_count;
        c->last_amplitude = amp;
        c->last_duration_ms = req->duration_ms;
        c->phase_deadline_ms = now_ms + req->duration_ms;
        *next_delay_ms = req->duration_ms;
        return DH_OK;
    }

    c->active_amplitude = amp;
    c->active_duration_ms = req->duration_ms;
    c->active_gap_ms = gap;
    c->repeats_remaining = (uint8_t)req->repeat_count;

    if (c->phase == DH_PHASE_BRAKING) {
        c->preempt_rearm = 1u;
        *next_delay_ms = DH_BRAKE_POLL_MS;
        return DH_OK;
    }

    c->preempt_rearm = 0u;
    c->phase = DH_PHASE_START;
    c->phase_deadline_ms = now_ms;
    *next_delay_ms = 1u;
    return DH_OK;
}

int dh_pulse_mv(DH_CORE *c, uint32_t voltage_mv, uint32_t pulses, uint32_t src_flag,
                uint64_t now_ms, uint32_t *next_delay_ms) {
    if (voltage_mv < 200u || voltage_mv > DH_STOCK_VMAX_MV || pulses < 1u || pulses > (DH_MAX_REPEATS + 1u))
        return DH_ERR_INVALID;
    DADA_HAPTICS_PLAY_REQ req;
    memset(&req, 0, sizeof(req));
    req.size = sizeof(req);
    req.amplitude = dh_voltage_to_amplitude(voltage_mv);
    req.duration_ms = DH_DEFAULT_PULSE_MS;
    req.repeat_count = pulses - 1u;
    req.gap_ms = DH_DEFAULT_GAP_MS;
    req.flags = src_flag;
    return dh_play(c, &req, now_ms, next_delay_ms);
}

int dh_tick(DH_CORE *c, uint64_t now_ms, uint32_t *next_delay_ms) {
    if (!c || !next_delay_ms)
        return DH_ERR_INVALID;
    *next_delay_ms = 0u;
    if (!c->online || !c->initialized || c->phase == DH_PHASE_IDLE)
        return DH_OK;

    if (c->phase == DH_PHASE_GAP) {
        if (now_ms < c->phase_deadline_ms) {
            *next_delay_ms = (uint32_t)(c->phase_deadline_ms - now_ms);
            if (*next_delay_ms == 0u)
                *next_delay_ms = 1u;
            return DH_OK;
        }
        c->phase = DH_PHASE_START;
    }

    if (c->phase == DH_PHASE_START) {
        int err = reg_write(c, DH_MOD_CFG, HAP_CFG_FAULT_CLR_REG, HAP_FAULT_CLR_MASK);
        if (err == DH_OK)
            err = reg_write(c, DH_MOD_PTN, HAP_PTN_DIRECT_PLAY_REG, c->active_amplitude);
        stall_us(c, 100u);
        if (err == DH_OK)
            err = reg_update(c, DH_MOD_CFG, HAP_CFG_EN_CTL_REG, HAP_EN_BIT, HAP_EN_BIT);
        if (err == DH_OK)
            err = reg_write(c, DH_MOD_CFG, HAP_CFG_SPMI_PLAY_REG,
                            (uint8_t)(HAP_DIRECT_PLAY | HAP_PLAY_EN_BIT));
        if (err != DH_OK) {
            (void)dh_stop_sync(c);
            return err;
        }
        c->running = 1u;
        c->play_count++;
        c->last_amplitude = c->active_amplitude;
        c->last_duration_ms = c->active_duration_ms;
        c->phase = DH_PHASE_PLAYING;
        c->phase_deadline_ms = now_ms + c->active_duration_ms;
        *next_delay_ms = c->active_duration_ms;
        return DH_OK;
    }

    if (c->phase == DH_PHASE_PLAYING) {
        if (now_ms < c->phase_deadline_ms) {
            *next_delay_ms = (uint32_t)(c->phase_deadline_ms - now_ms);
            if (*next_delay_ms == 0u)
                *next_delay_ms = 1u;
            return DH_OK;
        }
        uint8_t fault = 0;
        int err = reg_read(c, DH_MOD_CFG, HAP_CFG_FAULT_STATUS_REG, &fault);
        if (err == DH_OK) {
            c->last_fault_status = fault;
            if (fault & 0x07u) {
                c->error_count++;
                c->last_error = DH_ERR_IO;
            }
        }
        err = reg_write(c, DH_MOD_CFG, HAP_CFG_SPMI_PLAY_REG, HAP_DIRECT_PLAY);
        if (err != DH_OK) {
            (void)dh_stop_sync(c);
            return err;
        }
        c->phase = DH_PHASE_BRAKING;
        c->phase_deadline_ms = now_ms + DH_BRAKE_TIMEOUT_MS;
        *next_delay_ms = DH_BRAKE_POLL_MS;
        return DH_OK;
    }

    if (c->phase == DH_PHASE_BRAKING) {
        uint8_t hpwr = 0;
        int err = reg_read(c, DH_MOD_CFG, HAP_CFG_HPWR_INTF_REG, &hpwr);
        if (err == DH_OK) {
            c->last_hpwr_status = hpwr;
            if ((hpwr & HAP_HPWR_STATUS_MASK) != HAP_HPWR_DISABLED && now_ms < c->phase_deadline_ms) {
                *next_delay_ms = DH_BRAKE_POLL_MS;
                return DH_OK;
            }
            if ((hpwr & HAP_HPWR_STATUS_MASK) != HAP_HPWR_DISABLED) {
                c->error_count++;
                err = DH_ERR_TIMEOUT;
            }
        }
        stall_us(c, 500u);
        int e1 = reg_write(c, DH_MOD_PTN, HAP_PTN_DIRECT_PLAY_REG, 0u);
        if (err == DH_OK && e1 != DH_OK)
            err = e1;
        int e2 = reg_update(c, DH_MOD_CFG, HAP_CFG_EN_CTL_REG, HAP_EN_BIT, 0u);
        if (err == DH_OK && e2 != DH_OK)
            err = e2;

        if (c->running)
            c->stop_count++;
        c->running = 0u;
        c->cooldown_until_ms = now_ms + c->active_gap_ms;

        if (err != DH_OK) {
            c->last_error = err;
            c->repeats_remaining = 0u;
            c->preempt_rearm = 0u;
            c->phase = DH_PHASE_IDLE;
            return err;
        }

        if (c->preempt_rearm) {
            c->preempt_rearm = 0u;
            c->phase = DH_PHASE_START;
            c->phase_deadline_ms = now_ms;
            *next_delay_ms = 1u;
            return DH_OK;
        }

        if (c->repeats_remaining > 0u) {
            c->repeats_remaining--;
            c->phase = DH_PHASE_GAP;
            c->phase_deadline_ms = now_ms + c->active_gap_ms;
            *next_delay_ms = c->active_gap_ms;
            return DH_OK;
        }

        c->phase = DH_PHASE_IDLE;
        return DH_OK;
    }

    return DH_OK;
}

void dh_fill_snapshot(const DH_CORE *c, DADA_HAPTICS_SNAPSHOT *out) {
    memset(out, 0, sizeof(*out));
    out->size = sizeof(*out);
    out->version = DADA_HAPTICS_SNAPSHOT_VERSION;
    if (!c)
        return;
    out->status = (uint32_t)c->last_error;
    out->online = c->online;
    out->display_on = c->display_on;
    out->running = c->running;
    out->phase = c->phase;
    out->cfg_rev_minor = c->cfg_rev_minor;
    out->cfg_rev_major = c->cfg_rev_major;
    out->cfg_type = c->cfg_type;
    out->cfg_subtype = c->cfg_subtype;
    out->cfg_hw_config = c->cfg_hw_config;
    out->ptn_rev_minor = c->ptn_rev_minor;
    out->ptn_rev_major = c->ptn_rev_major;
    out->ptn_type = c->ptn_type;
    out->ptn_subtype = c->ptn_subtype;
    out->vmax_mv = c->vmax_mv;
    out->lra_period_us = c->lra_period_us;
    out->initial_tlra_us = c->initial_tlra_us;
    out->feedback_mask = c->feedback_mask;
    out->intensity_percent = c->intensity_percent;
    out->last_amplitude = c->last_amplitude;
    out->last_duration_ms = c->last_duration_ms;
    out->last_hpwr_status = c->last_hpwr_status;
    out->last_fault_status = c->last_fault_status;
    out->play_count = c->play_count;
    out->stop_count = c->stop_count;
    out->pulse_requests = c->pulse_requests;
    out->touch_pulses = c->touch_pulses;
    out->key_pulses = c->key_pulses;
    out->hid_triggers = c->hid_triggers;
    out->busy_drops = c->busy_drops;
    out->suppressed_off = c->suppressed_off;
    out->error_count = c->error_count;
}

int dh_hid_get_feature(const DH_CORE *c, uint8_t report_id, uint8_t *buf, size_t buf_len, size_t *bytes_out) {
    if (!c || !buf || !bytes_out)
        return DH_ERR_INVALID;
    *bytes_out = 0u;
    if (report_id == DH_HID_REPORT_CAPABILITIES) {
        const size_t needed = 1u + DH_HID_WAVEFORM_COUNT * 2u + DH_HID_WAVEFORM_COUNT * 2u; /* 21 bytes */
        if (buf_len < needed)
            return DH_ERR_INVALID;
        buf[0] = DH_HID_REPORT_CAPABILITIES;
        size_t off = 1u;
        for (unsigned i = 0; i < DH_HID_WAVEFORM_COUNT; i++, off += 2u) {
            buf[off] = (uint8_t)(kWaveforms[i].usage & 0xffu);
            buf[off + 1u] = (uint8_t)(kWaveforms[i].usage >> 8);
        }
        for (unsigned i = 0; i < DH_HID_WAVEFORM_COUNT; i++, off += 2u) {
            buf[off] = (uint8_t)(kWaveforms[i].duration_ms & 0xffu);
            buf[off + 1u] = (uint8_t)(kWaveforms[i].duration_ms >> 8);
        }
        *bytes_out = needed;
        return DH_OK;
    }
    if (report_id == DH_HID_REPORT_AUTOTRIGGER) {
        if (buf_len < 6u)
            return DH_ERR_INVALID;
        buf[0] = DH_HID_REPORT_AUTOTRIGGER;
        buf[1] = c->hid_auto_trigger;
        uint32_t ctrl = c->hid_auto_associated_control;
        buf[2] = (uint8_t)(ctrl & 0xffu);
        buf[3] = (uint8_t)((ctrl >> 8) & 0xffu);
        buf[4] = (uint8_t)((ctrl >> 16) & 0xffu);
        buf[5] = (uint8_t)((ctrl >> 24) & 0xffu);
        *bytes_out = 6u;
        return DH_OK;
    }
    return DH_ERR_UNSUP;
}

int dh_hid_set_feature(DH_CORE *c, uint8_t report_id, const uint8_t *buf, size_t buf_len,
                       uint64_t now_ms, uint32_t *next_delay_ms) {
    if (!c || !buf || !next_delay_ms)
        return DH_ERR_INVALID;
    *next_delay_ms = 0u;
    if (report_id == DH_HID_REPORT_AUTOTRIGGER) {
        if (buf_len < 6u || buf[0] != DH_HID_REPORT_AUTOTRIGGER)
            return DH_ERR_INVALID;
        uint8_t trig = buf[1];
        if (trig < DH_HID_ORDINAL_NONE || trig > DH_HID_ORDINAL_MAX)
            return DH_ERR_INVALID;
        c->hid_auto_trigger = trig;
        c->hid_auto_associated_control = (uint32_t)buf[2] |
                                         ((uint32_t)buf[3] << 8) |
                                         ((uint32_t)buf[4] << 16) |
                                         ((uint32_t)buf[5] << 24);
        if (trig == DH_HID_ORDINAL_STOP)
            return dh_request_stop(c, now_ms, next_delay_ms);
        return DH_OK;
    }
    if (report_id == DH_HID_REPORT_MANUAL)
        return dh_hid_write_report(c, report_id, buf, buf_len, now_ms, next_delay_ms);
    return DH_ERR_UNSUP;
}

int dh_hid_write_report(DH_CORE *c, uint8_t report_id, const uint8_t *buf, size_t buf_len,
                        uint64_t now_ms, uint32_t *next_delay_ms) {
    if (!c || !buf || !next_delay_ms)
        return DH_ERR_INVALID;
    *next_delay_ms = 0u;
    if (report_id != DH_HID_REPORT_MANUAL || buf_len < 6u || buf[0] != DH_HID_REPORT_MANUAL)
        return DH_ERR_INVALID;

    uint8_t ordinal = buf[1];
    uint8_t intensity = buf[2];
    uint8_t repeat_count = buf[3];
    uint16_t retrigger_ms = (uint16_t)((uint16_t)buf[4] | ((uint16_t)buf[5] << 8));

    if (ordinal < DH_HID_ORDINAL_NONE || ordinal > DH_HID_ORDINAL_MAX)
        return DH_ERR_INVALID;
    if (ordinal == DH_HID_ORDINAL_NONE)
        return DH_OK;
    if (ordinal == DH_HID_ORDINAL_STOP || intensity == 0u)
        return dh_request_stop(c, now_ms, next_delay_ms);
    if (intensity > 100u)
        intensity = 100u;

    const DH_WAVEFORM_SPEC *wf = &kWaveforms[ordinal - DH_HID_ORDINAL_CLICK];
    uint32_t amp = ((uint32_t)wf->base_amplitude * intensity + 50u) / 100u;
    if (amp == 0u)
        amp = 1u;
    if (amp > 255u)
        amp = 255u;

    uint32_t repeats = repeat_count > DH_MAX_REPEATS ? DH_MAX_REPEATS : repeat_count;
    uint32_t gap = DH_DEFAULT_GAP_MS;
    if (retrigger_ms > wf->duration_ms) {
        gap = retrigger_ms - wf->duration_ms;
        if (gap < 10u)
            gap = 10u;
        if (gap > 1000u)
            gap = 1000u;
    }

    DADA_HAPTICS_PLAY_REQ req;
    memset(&req, 0, sizeof(req));
    req.size = sizeof(req);
    req.amplitude = amp;
    req.duration_ms = wf->duration_ms;
    req.repeat_count = repeats;
    req.gap_ms = gap;
    req.flags = DADA_HAPTICS_PLAY_SRC_HID;
    int rc = dh_play(c, &req, now_ms, next_delay_ms);
    /* Suppressing HID trigger when display is off or HID mask is disabled is not a bus error */
    return (rc == DH_ERR_OFF || rc == DH_ERR_BUSY) ? DH_OK : rc;
}

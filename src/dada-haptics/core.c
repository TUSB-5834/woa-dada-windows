/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Xiaomi 15 (dada) PMIH0108 HAP530 Hardware FIFO + DIRECT_PLAY core
 * and Windows 11 HID SimpleHapticsController (Page 0x0E, HUTRR63b).
 *
 * Register protocol verified against Xiaomi SM8750 qcom-hv-haptics.c (HAP530_HV rev 5.1)
 * and stock Xiaomi 15 live.dtb (qcom,hv-haptics@f000 + pmk8550 sdam@9d00).
 */
#include "core.h"
#include <string.h>

static const uint8_t kStockBrakePattern[HAP_BRAKE_SAMPLES] = {
    0xffu, 0x3fu, 0x1fu, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u
};

/*
 * Built-in crisp X-axis LRA FIFO waveform presets tuned for Xiaomi 15 (170.65 Hz, T_LRA = 5860 us).
 *
 * Crisp click/hold effects use 8 kHz direct signed 2's-complement PCM (HAP_WF_NO_MODULATION,
 * 0.125 ms resolution, Fault = 0x00 verified on live PMIH0108 HAP530 silicon) with smooth
 * zero-crossing-aligned deadbeat active braking (<3% residual ringing, 6..12 ms total duration)
 * to eliminate both the 60 ms unbraked "buzz" tail and harmonic hoarseness.
 * Long smooth ramps and exact stock-DT fallback use positive-only HAP_WF_SINE (Fault = 0x00).
 */
static const int8_t kPcmShort[48] = {
    /* 6.00 ms (0.5-cyc drive + 0.5-cyc active brake @ 170.65 Hz, 4.9% ringing) */
    0, 17, 34, 50, 65, 79, 91, 102, 112, 119, 124, 126, 127, 125, 121, 115,
    107, 97, 85, 71, 56, 41, 24, 7, 9, 24, 38, 52, 65, 77, 88, 97,
    104, 109, 113, 114, 113, 111, 106, 99, 91, 81, 69, 57, 43, 28, 13, 0
};

static const int8_t kPcmClick[72] = {
    /* 9.00 ms (1.0-cyc smooth drive + 0.5-cyc full-torque active brake @ 170.65 Hz, 2.9% ringing) */
    0, 10, 20, 29, 38, 46, 53, 60, 65, 69, 72, 74, 74, 73, 71, 67,
    62, 56, 49, 41, 33, 24, 14, 4, -6, -15, -25, -34, -42, -50, -57, -63,
    -67, -71, -73, -74, -74, -72, -69, -64, -59, -52, -45, -37, -28, -18, -9, -2,
    -19, -36, -52, -67, -80, -93, -104, -113, -119, -124, -127, -127, -125, -120, -114, -106,
    -95, -83, -69, -55, -39, -22, -5, 0
};

static const int8_t kPcmHeavy[96] = {
    /* 11.88 ms (1.0-cyc full drive + 1.0-cyc exact deadbeat brake @ 170.65 Hz, 1.4% ringing, 0 DC) */
    0, 17, 34, 50, 65, 79, 91, 102, 112, 119, 124, 126, 127, 125, 121, 115,
    107, 97, 85, 71, 56, 41, 24, 7, -10, -26, -43, -58, -73, -86, -98, -108,
    -116, -122, -125, -127, -126, -123, -118, -111, -101, -90, -77, -63, -48, -32, -15, -2,
    -16, -30, -44, -57, -68, -79, -88, -96, -102, -106, -108, -108, -106, -102, -97, -90,
    -81, -71, -59, -46, -33, -19, -5, 10, 24, 38, 51, 63, 75, 84, 93, 99,
    104, 107, 108, 107, 104, 100, 93, 85, 75, 64, 52, 39, 25, 11, 0, 0
};

static const int8_t kPcmHeavyStrong[120] = {
    /* 14.88 ms (1.5-cyc smooth drive + 1.0-cyc full-torque active brake @ 170.65 Hz, 0.57% ringing) */
    0, 14, 27, 40, 53, 64, 74, 83, 90, 96, 100, 103, 103, 101, 98, 93,
    87, 78, 69, 58, 46, 33, 20, 6, -8, -21, -35, -47, -59, -70, -79, -87,
    -94, -99, -102, -103, -102, -100, -96, -90, -82, -73, -63, -51, -39, -26, -12, 2,
    15, 29, 42, 54, 65, 75, 84, 91, 97, 101, 103, 103, 101, 98, 92, 86,
    77, 67, 56, 44, 32, 18, 4, 12, 28, 45, 60, 75, 88, 99, 109, 117,
    122, 126, 127, 126, 123, 117, 110, 100, 89, 76, 61, 46, 30, 13, -4, -21,
    -38, -53, -68, -82, -94, -105, -113, -120, -125, -127, -127, -124, -120, -113, -104, -94,
    -82, -68, -53, -37, -20, -3, 0, 0
};

static const int8_t kPcmDoubleClick[128] = {
    /* 16.00 ms atomic double-tap (6 ms deadbeat click + 4 ms gap + 6 ms deadbeat click) */
    0, 17, 34, 50, 65, 79, 91, 102, 112, 119, 124, 126, 127, 125, 121, 115,
    107, 97, 85, 71, 56, 41, 24, 7, 9, 24, 38, 52, 65, 77, 88, 97,
    104, 109, 113, 114, 113, 111, 106, 99, 91, 81, 69, 57, 43, 28, 13, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 17, 34, 50, 65, 79, 91, 102, 112, 119, 124, 126, 127, 125, 121, 115,
    107, 97, 85, 71, 56, 41, 24, 7, 9, 24, 38, 52, 65, 77, 88, 97,
    104, 109, 113, 114, 113, 111, 106, 99, 91, 81, 69, 57, 43, 28, 13, 0
};

static const int8_t kPresetRampUp[11]   = { 24, 38, 52, 68, 84, 100, 114, 127, 127, 96, 48 };
static const int8_t kPresetRampDown[10] = { 127, 116, 100, 84, 68, 52, 38, 26, 16, 8 };
static const int8_t kPresetStockDt[2]   = { 127, 127 };

typedef struct {
    uint16_t vmax_mv;
    uint8_t period_code;
    uint8_t count;
    const int8_t *samples;
} DH_FIFO_PRESET;

static const DH_FIFO_PRESET kFifoPresets[DADA_HAPTICS_EFFECT_MAX] = {
    /* 1: TICK (6.0 ms ultra-dry detent tick @ 8 kHz, Hover) */
    { 4800u, DADA_HAPTICS_PERIOD_8KHZ,      48u,  kPcmShort },
    /* 2: LIGHT_CLICK (6.0 ms crisp light tap @ 8 kHz if touch-tap enabled) */
    { 6200u, DADA_HAPTICS_PERIOD_8KHZ,      48u,  kPcmShort },
    /* 3: CLICK (11.9 ms punchy, razor-crisp mechanical key snap @ 8 kHz, 1.4% ringing, 0 DC) */
    { 6800u, DADA_HAPTICS_PERIOD_8KHZ,      96u,  kPcmHeavy },
    /* 4: HEAVY_CLICK (14.9 ms weighty, crisp deadbeat hold click @ 8 kHz, 0.57% ringing) */
    { 7600u, DADA_HAPTICS_PERIOD_8KHZ,      120u, kPcmHeavyStrong },
    /* 5: DOUBLE_CLICK (16.0 ms atomic crisp double-tap @ 8 kHz, HID Success) */
    { 6600u, DADA_HAPTICS_PERIOD_8KHZ,      128u, kPcmDoubleClick },
    /* 6: PRESS (6.0 ms tight switch press @ 8 kHz) */
    { 6800u, DADA_HAPTICS_PERIOD_8KHZ,      48u,  kPcmShort },
    /* 7: RELEASE (6.0 ms light crisp rebound @ 8 kHz) */
    { 5400u, DADA_HAPTICS_PERIOD_8KHZ,      48u,  kPcmShort },
    /* 8: POP (9.0 ms crisp elastic pop @ 8 kHz) */
    { 6600u, DADA_HAPTICS_PERIOD_8KHZ,      72u,  kPcmClick },
    /* 9: THUD (11.9 ms firm deadbeat error click @ 8 kHz) */
    { 5600u, DADA_HAPTICS_PERIOD_8KHZ,      96u,  kPcmHeavy },
    /* 10: RAMP_UP (32.2 ms linear ramp-up, positive-only WF_SINE) */
    { 4400u, DADA_HAPTICS_PERIOD_TLRA_DIV2, 11u,  kPresetRampUp },
    /* 11: RAMP_DOWN (29.3 ms smooth linear fade-out, positive-only WF_SINE) */
    { 4400u, DADA_HAPTICS_PERIOD_TLRA_DIV2, 10u,  kPresetRampDown },
    /* 12: STOCK_DT (11.72 ms exact Xiaomi 15 live.dtb effect_2 [7f, 7f] @ 3600 mV) */
    { 3600u, DADA_HAPTICS_PERIOD_TLRA,      2u,   kPresetStockDt },
};

typedef struct {
    uint16_t usage;
    uint16_t duration_ms;
    uint8_t mode;
    uint8_t effect_id;      /* for DH_MODE_FIFO */
    uint8_t base_amplitude; /* for DH_MODE_DIRECT */
} DH_WAVEFORM_SPEC;

/* Ordinals 3..10 (Ordinal 1 = implicit NONE 0x1001, Ordinal 2 = implicit STOP 0x1002) */
static const DH_WAVEFORM_SPEC kWaveforms[DH_HID_WAVEFORM_COUNT] = {
    { 0x1003u,  12u, DH_MODE_FIFO,   DADA_HAPTICS_EFFECT_CLICK,        0u   }, /* WAVEFORM_CLICK   */
    { 0x1004u,  65u, DH_MODE_DIRECT, 0u,                               180u }, /* WAVEFORM_BUZZ    */
    { 0x1005u, 120u, DH_MODE_DIRECT, 0u,                               220u }, /* WAVEFORM_RUMBLE  */
    { 0x1006u,   6u, DH_MODE_FIFO,   DADA_HAPTICS_EFFECT_PRESS,        0u   }, /* WAVEFORM_PRESS   */
    { 0x1007u,   6u, DH_MODE_FIFO,   DADA_HAPTICS_EFFECT_RELEASE,      0u   }, /* WAVEFORM_RELEASE */
    { 0x1008u,   6u, DH_MODE_FIFO,   DADA_HAPTICS_EFFECT_TICK,         0u   }, /* WAVEFORM_HOVER   */
    { 0x1009u,  16u, DH_MODE_FIFO,   DADA_HAPTICS_EFFECT_DOUBLE_CLICK, 0u   }, /* WAVEFORM_SUCCESS */
    { 0x100au,  12u, DH_MODE_FIFO,   DADA_HAPTICS_EFFECT_THUD,         0u   }, /* WAVEFORM_ERROR   */
};

/*
 * Standard USB HID Usage Tables Section 19 (HUTRR63b) SimpleHapticsController
 * Report Descriptor for Windows 10/11 Windows.Devices.Haptics:
 *   - Report ID 1 (Feature, 33 bytes): Waveform List (Ordinals 3..10) + Duration List (ms)
 *   - Report ID 2 (Feature,  6 bytes): Auto Trigger (uint8) + Auto Associated Control (uint32)
 *   - Report ID 3 (Output,   6 bytes): Manual Trigger (uint8) + Intensity (uint8 0..100)
 *                                      + Repeat Count (uint8) + Retrigger Period (uint16 ms)
 */
const uint8_t g_dh_hid_report_descriptor[] = {
    0x05, 0x0e,                   /* Usage Page (Haptics 0x0E) */
    0x09, 0x01,                   /* Usage (Simple Haptics Controller 0x01) */
    0xa1, 0x01,                   /* Collection (Application) */

    /* Feature Report 1: Waveform List + Duration List (8 waveforms: Ordinals 3..10) */
    0x85, DH_HID_REPORT_CAPABILITIES,
    0x05, 0x0e,                   /*   Usage Page (Haptics) */
    0x09, 0x10,                   /*   Usage (Waveform List) */
    0xa1, 0x02,                   /*   Collection (Logical) */
    0x05, 0x0a,                   /*     Usage Page (Ordinal) */
    0x19, 0x03,                   /*     Usage Minimum (Ordinal 3) */
    0x29, 0x0a,                   /*     Usage Maximum (Ordinal 10) */
    0x15, 0x00,                   /*     Logical Minimum (0) */
    0x26, 0xff, 0x2f,             /*     Logical Maximum (0x2FFF) */
    0x75, 0x10,                   /*     Report Size (16) */
    0x95, 0x08,                   /*     Report Count (8) */
    0xb1, 0x03,                   /*     Feature (Const, Var, Abs) */
    0xc0,                         /*   End Collection */
    0x05, 0x0e,                   /*   Usage Page (Haptics) */
    0x09, 0x11,                   /*   Usage (Duration List) */
    0xa1, 0x02,                   /*   Collection (Logical) */
    0x05, 0x0a,                   /*     Usage Page (Ordinal) */
    0x19, 0x03,                   /*     Usage Minimum (Ordinal 3) */
    0x29, 0x0a,                   /*     Usage Maximum (Ordinal 10) */
    0x15, 0x00,                   /*     Logical Minimum (0) */
    0x26, 0xd0, 0x07,             /*     Logical Maximum (2000) */
    0x55, 0x0d,                   /*     Unit Exponent (-3 -> milliseconds) */
    0x66, 0x01, 0x10,             /*     Unit (SI Linear: Seconds) */
    0x75, 0x10,                   /*     Report Size (16) */
    0x95, 0x08,                   /*     Report Count (8) */
    0xb1, 0x03,                   /*     Feature (Const, Var, Abs) */
    0xc0,                         /*   End Collection */
    0x55, 0x00,                   /*   Unit Exponent (0) */
    0x65, 0x00,                   /*   Unit (None) */

    /* Feature Report 2: Auto Trigger + Auto Trigger Associated Control */
    0x85, DH_HID_REPORT_AUTOTRIGGER,
    0x05, 0x0e,                   /*   Usage Page (Haptics) */
    0x09, 0x20,                   /*   Usage (Auto Trigger) */
    0x15, 0x01,                   /*   Logical Minimum (1) */
    0x25, 0x0a,                   /*   Logical Maximum (10) */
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
    0x25, 0x0a,                   /*   Logical Maximum (10) */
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

static int reg_read_optional(const DH_CORE *c, unsigned mod, uint8_t reg, uint8_t *val) {
    if (!c->io.read_reg)
        return DH_ERR_UNSUP;
    return (c->io.read_reg(c->io.cookie, mod, reg, val) == 0) ? DH_OK : DH_ERR_UNSUP;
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

static void sleep_ms(DH_CORE *c, unsigned ms) {
    if (c->io.sleep_ms)
        c->io.sleep_ms(c->io.cookie, ms);
    else if (c->io.stall_us)
        c->io.stall_us(c->io.cookie, ms * 1000u);
}

static int read_status_data(DH_CORE *c, uint16_t sel, uint8_t *msb, uint8_t *lsb) {
    int err = reg_write(c, DH_MOD_CFG, HAP_CFG_MOD_STATUS_XT_REG, (uint8_t)(sel >> 8));
    if (err != DH_OK)
        return err;
    err = reg_write(c, DH_MOD_CFG, HAP_CFG_MOD_STATUS_SEL_REG, (uint8_t)(sel & 0xffu));
    if (err != DH_OK)
        return err;
    err = reg_read(c, DH_MOD_CFG, HAP_CFG_STATUS_DATA_MSB_REG, msb);
    if (err != DH_OK)
        return err;
    return reg_read(c, DH_MOD_CFG, HAP_CFG_STATUS_DATA_LSB_REG, lsb);
}

static int is_valid_tlra_us(uint32_t tlra_us) {
    return (tlra_us >= DH_MIN_FACTORY_TLRA_US && tlra_us <= DH_MAX_FACTORY_TLRA_US);
}

static int is_valid_period_code(uint32_t p) {
    return (p <= DADA_HAPTICS_PERIOD_TLRA_X8 || p == DADA_HAPTICS_PERIOD_8KHZ);
}

void dh_core_defaults(DH_CORE *c) {
    memset(c, 0, sizeof(*c));
    c->display_on = 1u;
    c->vmax_mv = DH_STOCK_VMAX_MV;
    c->lra_period_us = DH_NOMINAL_TLRA_US;
    c->rc_clk_cal_count = DH_STOCK_RC_CLK_CAL_COUNT;
    c->tlra_source = DADA_HAPTICS_TLRA_SRC_NOMINAL;
    c->feedback_mask = DADA_HAPTICS_FB_DEFAULT;
    c->intensity_percent = 100u;
    c->hid_auto_trigger = DH_HID_ORDINAL_NONE;
}

void dh_seed_calibration(DH_CORE *c, uint32_t tlra_us, uint32_t rc_clk_cal_count) {
    if (!c)
        return;
    if (is_valid_tlra_us(tlra_us))
        c->reg_tlra_us = tlra_us;
    if (rc_clk_cal_count > 0u && rc_clk_cal_count <= 0x3ffu)
        c->rc_clk_cal_count = rc_clk_cal_count;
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

static int8_t scale_fifo_sample(int8_t sample, uint32_t pct) {
    if (sample == 0)
        return 0;
    if (pct < 10u)
        pct = 10u;
    if (pct > 100u)
        pct = 100u;
    int32_t mag = (sample < 0) ? -(int32_t)sample : (int32_t)sample;
    if (mag > 127)
        mag = 127;
    int32_t scaled = (mag * (int32_t)pct + 50) / 100;
    if (scaled < 1)
        scaled = 1;
    if (scaled > 127)
        scaled = 127;
    return (int8_t)(sample < 0 ? -scaled : scaled);
}

uint32_t dh_fifo_duration_us(uint32_t lra_period_us, uint32_t period_code,
                             const int8_t *samples, uint32_t count) {
    if (!samples || count == 0u)
        return 0u;
    uint32_t active_len = count;
    while (active_len > 1u && samples[active_len - 1u] == 0)
        active_len--;
    if (lra_period_us == 0u)
        lra_period_us = DH_NOMINAL_TLRA_US;

    switch (period_code) {
    case DADA_HAPTICS_PERIOD_TLRA:      return active_len * lra_period_us;
    case DADA_HAPTICS_PERIOD_TLRA_DIV2: return (active_len * lra_period_us) / 2u;
    case DADA_HAPTICS_PERIOD_TLRA_DIV4: return (active_len * lra_period_us) / 4u;
    case DADA_HAPTICS_PERIOD_TLRA_DIV8: return (active_len * lra_period_us) / 8u;
    case DADA_HAPTICS_PERIOD_TLRA_X2:   return active_len * lra_period_us * 2u;
    case DADA_HAPTICS_PERIOD_TLRA_X4:   return active_len * lra_period_us * 4u;
    case DADA_HAPTICS_PERIOD_TLRA_X8:   return active_len * lra_period_us * 8u;
    case DADA_HAPTICS_PERIOD_8KHZ:      return (count * 1000u) / 8u;
    default:                            return active_len * lra_period_us;
    }
}

static uint32_t compute_headroom_mv(const DH_CORE *c, uint32_t vmax_mv) {
    /* Exact HAP530 headroom table from qcom-hv-haptics.c haptics_set_vmax_mv() */
    if (c->sdam_nominal_ohm >= 15u)
        return (vmax_mv > 4500u) ? DH_FIFO_HV_HDRM_MV : DH_STOCK_HDRM_MV;
    if (vmax_mv > 7000u)
        return DH_FIFO_UHV_HDRM_MV;
    if (vmax_mv > 3500u)
        return DH_FIFO_HV_HDRM_MV;
    return DH_STOCK_HDRM_MV;
}

static int hw_set_vmax(DH_CORE *c, uint32_t vmax_mv, uint32_t hdrm_mv) {
    if (vmax_mv < HAP_VMAX_STEP_MV || vmax_mv > DH_FIFO_MAX_VMAX_MV)
        return DH_ERR_INVALID;
    if (c->hboost_clamp_5v && vmax_mv > 5000u)
        vmax_mv = 5000u;
    if ((vmax_mv + hdrm_mv) > 10000u)
        vmax_mv = 10000u - hdrm_mv;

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
                    (uint8_t)(hdrm_mv / HAP_VMAX_STEP_MV));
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
    if (err == DH_OK) {
        c->hw_vmax_mv = vmax_mv;
        c->hw_hdrm_mv = hdrm_mv;
    } else {
        c->last_error = err;
    }
    return err;
}

static int hw_ensure_vmax(DH_CORE *c, uint32_t vmax_mv) {
    uint32_t hdrm_mv = compute_headroom_mv(c, vmax_mv);
    if (c->hw_vmax_mv == vmax_mv && c->hw_hdrm_mv == hdrm_mv)
        return DH_OK;
    return hw_set_vmax(c, vmax_mv, hdrm_mv);
}

static int hw_write_tlra_ol(DH_CORE *c, uint32_t tlra_us) {
    uint32_t steps = tlra_us / HAP_TLRA_STEP_US;
    int err = reg_write(c, DH_MOD_CFG, HAP_CFG_TLRA_OL_HI_REG, (uint8_t)((steps >> 8) & 0x0fu));
    if (err != DH_OK)
        return err;
    return reg_write(c, DH_MOD_CFG, HAP_CFG_TLRA_OL_LO_REG, (uint8_t)(steps & 0xffu));
}

static int hw_read_autores_tlra(DH_CORE *c, uint32_t *out_tlra_us, uint32_t *out_rc_cal) {
    uint8_t msb = 0, lsb = 0;
    int err = read_status_data(c, HAP_STS_CAL_TLRA_CL, &msb, &lsb);
    if (err != DH_OK)
        return err;

    int auto_res_done = (msb & HAP_AUTORES_CAL_DONE_BIT) != 0u;
    uint32_t cal_sts = (((uint32_t)(msb & HAP_TLRA_CL_MSB_MASK)) << 8) | lsb;
    if (!auto_res_done || cal_sts == 0u)
        return DH_ERR_UNSUP;

    uint8_t lg_msb = 0, lg_lsb = 0;
    err = read_status_data(c, HAP_STS_LAST_GOOD_TLRA_CL, &lg_msb, &lg_lsb);
    if (err != DH_OK)
        return err;

    uint32_t last_good = (((uint32_t)(lg_msb & HAP_TLRA_CL_MSB_MASK)) << 8) | lg_lsb;
    if (last_good == 0u)
        return DH_ERR_UNSUP;

    /* Exact HAP530 AUTO_CAL formula from qcom-hv-haptics.c (SLEEP_CLK_CAL_DIVIDER = 586) */
    uint64_t tmp = (uint64_t)last_good * (uint64_t)last_good * 833333ULL;
    tmp /= (uint64_t)cal_sts;
    uint32_t raw_us = (uint32_t)((tmp + 500000ULL) / 1000000ULL);
    uint32_t cl_us = raw_us + DH_STOCK_REV_TLRA_US;

    uint32_t rc_cal = DH_STOCK_RC_CLK_CAL_COUNT;
    if (raw_us > 0u) {
        uint64_t rtmp = 586ULL * 586ULL * (uint64_t)cal_sts * (uint64_t)raw_us;
        rtmp /= (uint64_t)last_good;
        rtmp /= 293ULL;
        rtmp /= (uint64_t)DH_NOMINAL_TLRA_US;
        if (rtmp > 0u && rtmp <= 0x3ffu)
            rc_cal = (uint32_t)rtmp;
    }

    *out_tlra_us = cl_us;
    if (out_rc_cal)
        *out_rc_cal = rc_cal;
    return DH_OK;
}

int dh_stop_sync(DH_CORE *c) {
    if (!c)
        return DH_ERR_INVALID;
    uint8_t stop_src = (c->active.mode == DH_MODE_FIFO) ? HAP_FIFO_PLAY : HAP_DIRECT_PLAY;
    int err = reg_write(c, DH_MOD_CFG, HAP_CFG_SPMI_PLAY_REG, stop_src);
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

    /* Always execute final amplitude zeroing, HAP_EN clear, and FIFO/SWR cleanup even after error */
    int next_err = reg_write(c, DH_MOD_PTN, HAP_PTN_DIRECT_PLAY_REG, 0u);
    if (err == DH_OK && next_err != DH_OK)
        err = next_err;

    next_err = reg_update(c, DH_MOD_CFG, HAP_CFG_EN_CTL_REG, HAP_EN_BIT, 0u);
    if (err == DH_OK && next_err != DH_OK)
        err = next_err;

    if (c->active.mode == DH_MODE_FIFO) {
        (void)reg_update(c, DH_MOD_PTN, HAP_PTN_FIFO_PLAY_RATE_REG,
                         HAP_FIFO_PLAY_RATE_MASK, DADA_HAPTICS_PERIOD_TLRA);
        if (c->active.fifo_period >= DADA_HAPTICS_PERIOD_8KHZ) {
            (void)reg_update(c, DH_MOD_CFG, HAP_CFG_DRV_WF_SEL_REG,
                             HAP_DRV_WF_SEL_MASK | HAP_DRV_WF_FMT_BIT, HAP_WF_SINE);
            (void)reg_update(c, DH_MOD_CFG, HAP_CFG_CAL_EN_REG,
                             HAP_RC_CLK_CAL_MASK, HAP_RC_CLK_CAL_AUTO);
        }
    }
    (void)reg_update(c, DH_MOD_CFG, HAP_CFG_TRIG_PRIORITY_REG, HAP_SWR_IGNORE_BIT, 0u);

    if (c->running)
        c->stop_count++;
    c->running = 0u;
    c->phase = DH_PHASE_IDLE;
    c->active.repeats_remaining = 0u;
    c->preempt_rearm = 0u;
    if (err != DH_OK)
        c->last_error = err;
    return err;
}

int dh_probe_and_init(DH_CORE *c, const DH_IO *io) {
    if (!c || !io || !io->read_reg || !io->write_reg)
        return DH_ERR_INVALID;
    c->io = *io;
    c->initialized = 0u;
    c->online = 0u;
    c->hw_vmax_mv = 0u;
    c->hw_hdrm_mv = 0u;
    c->hboost_present = 0u;
    c->hboost_clamp_5v = 0u;
    c->sdam_present = 0u;
    c->sdam_nominal_ohm = 0u;
    c->sdam_tlra_us = 0u;
    c->cl_tlra_us = 0u;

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

    /* 2. Probe optional read-only HBOOST (0xf200) and PMK8550 SDAM (0x9d00) */
    uint8_t hb_clamp = 0u;
    if (reg_read_optional(c, DH_MOD_HBOOST, HAP_BOOST_CLAMP_REG, &hb_clamp) == DH_OK) {
        c->hboost_present = 1u;
        c->hboost_clamp_5v = (hb_clamp & HAP_BOOST_CLAMP_5V_BIT) ? 1u : 0u;
    }

    uint8_t sdam_ohm = 0u, sdam_lo = 0u, sdam_hi = 0u;
    if (reg_read_optional(c, DH_MOD_SDAM, HAP_SDAM_NOMINAL_OHM_REG, &sdam_ohm) == DH_OK) {
        c->sdam_present = 1u;
        if (sdam_ohm >= 16u && sdam_ohm <= 160u)
            c->sdam_nominal_ohm = ((uint32_t)sdam_ohm * HAP_SDAM_OHM_LSB_MOHM) / 1000u;
        if (reg_read_optional(c, DH_MOD_SDAM, HAP_SDAM_TLRA_LSB_REG, &sdam_lo) == DH_OK &&
            reg_read_optional(c, DH_MOD_SDAM, HAP_SDAM_TLRA_MSB_REG, &sdam_hi) == DH_OK) {
            c->sdam_tlra_us = ((((uint32_t)(sdam_hi & 0x0fu)) << 8) | sdam_lo) * HAP_TLRA_STEP_US;
        }
    }

    /* 3. Resolve best F0 / TLRA period (registry > HW auto-res > PMIC TLRA_OL > SDAM > nominal 5880 us) */
    uint8_t tlra_hi = 0, tlra_lo = 0;
    if (reg_read(c, DH_MOD_CFG, HAP_CFG_TLRA_OL_HI_REG, &tlra_hi) != DH_OK ||
        reg_read(c, DH_MOD_CFG, HAP_CFG_TLRA_OL_LO_REG, &tlra_lo) != DH_OK)
        return DH_ERR_IO;
    uint32_t raw_tlra = (((uint32_t)(tlra_hi & 0x0fu) << 8) | tlra_lo) * HAP_TLRA_STEP_US;
    c->initial_tlra_us = raw_tlra;

    uint32_t hw_cl_tlra = 0u, hw_rc_cal = c->rc_clk_cal_count;
    if (hw_read_autores_tlra(c, &hw_cl_tlra, &hw_rc_cal) == DH_OK && is_valid_tlra_us(hw_cl_tlra)) {
        c->cl_tlra_us = hw_cl_tlra;
        c->rc_clk_cal_count = hw_rc_cal;
    }

    if (is_valid_tlra_us(c->reg_tlra_us)) {
        c->lra_period_us = c->reg_tlra_us;
        c->tlra_source = DADA_HAPTICS_TLRA_SRC_REGISTRY;
    } else if (is_valid_tlra_us(c->cl_tlra_us)) {
        c->lra_period_us = c->cl_tlra_us;
        c->tlra_source = DADA_HAPTICS_TLRA_SRC_AUTORES;
    } else if (is_valid_tlra_us(raw_tlra)) {
        c->lra_period_us = raw_tlra;
        c->tlra_source = DADA_HAPTICS_TLRA_SRC_PMIC_OL;
    } else if (is_valid_tlra_us(c->sdam_tlra_us)) {
        c->lra_period_us = c->sdam_tlra_us;
        c->tlra_source = DADA_HAPTICS_TLRA_SRC_SDAM;
    } else {
        c->lra_period_us = DH_NOMINAL_TLRA_US;
        c->tlra_source = DADA_HAPTICS_TLRA_SRC_NOMINAL;
    }

    /* 4. Quiesce hardware and configure HAP530 baseline (FIFO + DIRECT_PLAY ready) */
    int err = dh_stop_sync(c);
    if (err != DH_OK)
        return err;

    err = reg_write(c, DH_MOD_CFG, HAP_CFG_INT_EN_CLR_REG, HAP_FIFO_EMPTY_BIT);
    if (err != DH_OK)
        return err;

    /* Disable WF_HOLD_FIFO so FIFO playback terminates cleanly on last sample */
    err = reg_update(c, DH_MOD_CFG, HAP_CFG_AUTO_SHUTDOWN_REG, HAP_WFHOLD_FIFO_BIT, 0u);
    if (err != DH_OK)
        return err;

    err = hw_set_vmax(c, DH_STOCK_VMAX_MV, DH_STOCK_HDRM_MV);
    if (err != DH_OK)
        return err;

    /* Sine carrier + 2's complement signed FIFO data format (DRV_WF_FMT_BIT = 0) */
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

    err = hw_write_tlra_ol(c, c->lra_period_us);
    if (err != DH_OK)
        return err;

    err = reg_update(c, DH_MOD_CFG, HAP_CFG_AUTORES_REG,
                     HAP_AUTORES_EN_BIT | HAP_AUTORES_DELAY_MASK | HAP_AUTORES_ERR_MASK,
                     (uint8_t)(HAP_AUTORES_EN_BIT |
                               (HAP_AUTORES_DELAY_7_CYC << HAP_AUTORES_DELAY_SHIFT) |
                               HAP_AUTORES_ERR_25_PCT));
    if (err != DH_OK)
        return err;

    err = reg_update(c, DH_MOD_PTN, HAP_PTN_FIFO_PLAY_RATE_REG,
                     HAP_FIFO_PLAY_RATE_MASK, DADA_HAPTICS_PERIOD_TLRA);
    if (err != DH_OK)
        return err;

    err = reg_write(c, DH_MOD_PTN, HAP_PTN_FIFO_EMPTY_CFG_REG, 0u);
    if (err != DH_OK)
        return err;

    err = reg_write(c, DH_MOD_PTN, HAP_PTN_MMAP_FIFO_REG, HAP_MMAP_FIFO_FULL_8K);
    if (err != DH_OK)
        return err;

    c->vmax_mv = DH_STOCK_VMAX_MV;
    c->initialized = 1u;
    c->online = 1u;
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
    c->active.repeats_remaining = 0u;
    c->preempt_rearm = 0u;
    if (c->phase == DH_PHASE_IDLE)
        return DH_OK;
    if (c->phase == DH_PHASE_START || c->phase == DH_PHASE_GAP) {
        c->phase = DH_PHASE_IDLE;
        return DH_OK;
    }
    if (c->phase == DH_PHASE_PLAYING) {
        c->phase_deadline_ms = now_ms;
        c->fifo_drain_deadline_ms = now_ms;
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

static int is_ambient_source(uint32_t src) {
    return (src == DADA_HAPTICS_PLAY_SRC_TOUCH_TAP ||
            src == DADA_HAPTICS_PLAY_SRC_TOUCH_HOLD ||
            src == DADA_HAPTICS_PLAY_SRC_KEYS ||
            src == DADA_HAPTICS_PLAY_SRC_VOLUME_LIMIT);
}

static int check_policy_and_account(DH_CORE *c, uint32_t flags, uint64_t now_ms) {
    uint32_t src = flags & DADA_HAPTICS_PLAY_SRC_MASK;
    uint32_t fb_flag = source_to_fb_flag(src);

    c->pulse_requests++;
    if (fb_flag && !(c->feedback_mask & fb_flag)) {
        c->suppressed_off++;
        return DH_ERR_OFF;
    }
    if (!c->display_on && !(flags & DADA_HAPTICS_PLAY_ALLOW_DISPLAY_OFF)) {
        c->suppressed_off++;
        return DH_ERR_OFF;
    }

    if (is_ambient_source(src)) {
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

    return DH_OK;
}

static int schedule_play_state(DH_CORE *c, const DH_PLAY_STATE *next,
                               uint64_t now_ms, uint32_t *next_delay_ms) {
    /* Live DIRECT_PLAY update when already playing DIRECT_PLAY */
    if (c->phase == DH_PHASE_PLAYING && c->active.mode == DH_MODE_DIRECT && next->mode == DH_MODE_DIRECT) {
        int err = reg_write(c, DH_MOD_PTN, HAP_PTN_DIRECT_PLAY_REG, next->direct_amplitude);
        if (err != DH_OK)
            return err;
        c->active = *next;
        c->last_amplitude = next->direct_amplitude;
        c->last_duration_ms = next->duration_ms;
        c->phase_deadline_ms = now_ms + next->duration_ms;
        *next_delay_ms = next->duration_ms;
        return DH_OK;
    }

    /* Preempt active FIFO or mode switch cleanly via hardware brake */
    if (c->phase == DH_PHASE_PLAYING) {
        c->pending = *next;
        c->preempt_rearm = 1u;
        c->active.repeats_remaining = 0u;
        c->phase_deadline_ms = now_ms;
        c->fifo_drain_deadline_ms = now_ms;
        return dh_tick(c, now_ms, next_delay_ms);
    }

    if (c->phase == DH_PHASE_BRAKING) {
        c->pending = *next;
        c->preempt_rearm = 1u;
        *next_delay_ms = DH_BRAKE_POLL_MS;
        return DH_OK;
    }

    c->active = *next;
    c->preempt_rearm = 0u;
    c->phase = DH_PHASE_START;
    c->phase_deadline_ms = now_ms;
    *next_delay_ms = 1u;
    return DH_OK;
}

static int build_fifo_state(const DH_CORE *c, const DADA_HAPTICS_FIFO_REQ *req,
                            uint32_t extra_intensity_pct, DH_PLAY_STATE *out) {
    memset(out, 0, sizeof(*out));
    out->mode = DH_MODE_FIFO;

    const int8_t *src_samples = NULL;
    uint32_t count = 0u;
    uint32_t period = 0u;
    uint32_t vmax = req->vmax_mv;

    if (req->effect_id != DADA_HAPTICS_EFFECT_CUSTOM) {
        if (req->effect_id > DADA_HAPTICS_EFFECT_MAX)
            return DH_ERR_INVALID;
        const DH_FIFO_PRESET *p = &kFifoPresets[req->effect_id - 1u];
        src_samples = p->samples;
        count = p->count;
        period = p->period_code;
        if (vmax == 0u)
            vmax = p->vmax_mv;
    } else {
        if (req->sample_count == 0u || req->sample_count > DADA_HAPTICS_MAX_FIFO_SAMPLES)
            return DH_ERR_INVALID;
        if (!is_valid_period_code(req->period_code))
            return DH_ERR_INVALID;
        src_samples = req->samples;
        count = req->sample_count;
        period = req->period_code;
        if (vmax == 0u)
            vmax = DH_FIFO_DEFAULT_VMAX_MV;
    }

    if (vmax < DH_FIFO_MIN_VMAX_MV || vmax > DH_FIFO_MAX_VMAX_MV)
        return DH_ERR_INVALID;
    if (req->repeat_count > DH_MAX_REPEATS ||
        (req->gap_ms != 0u && (req->gap_ms < 10u || req->gap_ms > 1000u)))
        return DH_ERR_INVALID;

    uint32_t combined_pct = (c->intensity_percent * extra_intensity_pct + 50u) / 100u;
    if (combined_pct < 10u)
        combined_pct = 10u;
    if (combined_pct > 100u)
        combined_pct = 100u;

    for (uint32_t i = 0; i < count; i++)
        out->fifo_samples[i] = scale_fifo_sample(src_samples[i], combined_pct);

    uint32_t dur_us = dh_fifo_duration_us(c->lra_period_us, period, out->fifo_samples, count);
    uint32_t dur_ms = (dur_us + 999u) / 1000u;
    if (dur_ms < 2u)
        dur_ms = 2u;
    if (dur_ms > DH_MAX_DURATION_MS)
        return DH_ERR_INVALID;

    /* Protect coil: only allow HV overdrive (>3600 mV) on short transient bursts (<=45 ms) */
    if (dur_ms > DH_FIFO_HV_MAX_MS && vmax > DH_FIFO_LONG_MAX_VMAX_MV)
        vmax = DH_FIFO_LONG_MAX_VMAX_MV;

    out->vmax_mv = vmax;
    out->fifo_period = (uint8_t)period;
    out->fifo_count = (uint8_t)count;
    out->duration_ms = dur_ms;
    out->repeats_remaining = (uint8_t)req->repeat_count;
    out->gap_ms = req->gap_ms ? req->gap_ms : DH_FIFO_DEFAULT_GAP_MS;
    out->effect_id = req->effect_id;
    return DH_OK;
}

int dh_play_fifo(DH_CORE *c, const DADA_HAPTICS_FIFO_REQ *req, uint64_t now_ms, uint32_t *next_delay_ms) {
    if (!c || !req || !next_delay_ms || req->size != sizeof(*req))
        return DH_ERR_INVALID;
    *next_delay_ms = 0u;
    if (!c->online || !c->initialized)
        return DH_ERR_OFF;

    DH_PLAY_STATE next;
    int rc = build_fifo_state(c, req, 100u, &next);
    if (rc != DH_OK)
        return rc;

    rc = check_policy_and_account(c, req->flags, now_ms);
    if (rc != DH_OK)
        return rc;

    return schedule_play_state(c, &next, now_ms, next_delay_ms);
}

static uint32_t ambient_src_to_fifo_preset(uint32_t src) {
    switch (src) {
    case DADA_HAPTICS_PLAY_SRC_TOUCH_TAP:    return DADA_HAPTICS_EFFECT_LIGHT_CLICK;
    case DADA_HAPTICS_PLAY_SRC_TOUCH_HOLD:   return DADA_HAPTICS_EFFECT_HEAVY_CLICK;
    case DADA_HAPTICS_PLAY_SRC_KEYS:         return DADA_HAPTICS_EFFECT_CLICK;
    case DADA_HAPTICS_PLAY_SRC_VOLUME_LIMIT: return DADA_HAPTICS_EFFECT_CLICK;
    default:                                 return DADA_HAPTICS_EFFECT_CUSTOM;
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
        req->repeat_count > DH_MAX_REPEATS ||
        (req->gap_ms != 0u && (req->gap_ms < 10u || req->gap_ms > 1000u)))
        return DH_ERR_INVALID;

    uint32_t src = req->flags & DADA_HAPTICS_PLAY_SRC_MASK;

    /* Automatically upgrade ambient touch/key/volume-limit feedback to crisp hardware FIFO waveforms */
    if (!(req->flags & DADA_HAPTICS_PLAY_FORCE_DIRECT)) {
        uint32_t preset = ambient_src_to_fifo_preset(src);
        if (preset != DADA_HAPTICS_EFFECT_CUSTOM) {
            DADA_HAPTICS_FIFO_REQ freq;
            memset(&freq, 0, sizeof(freq));
            freq.size = sizeof(freq);
            freq.effect_id = preset;
            /* VOLUME_LIMIT plays crisp repeated 9 ms deadbeat CLICKs separated by gap_ms */
            freq.repeat_count = req->repeat_count;
            freq.gap_ms = req->gap_ms ? req->gap_ms : 35u;
            freq.flags = req->flags;
            return dh_play_fifo(c, &freq, now_ms, next_delay_ms);
        }
    }

    int rc = check_policy_and_account(c, req->flags, now_ms);
    if (rc != DH_OK)
        return rc;

    DH_PLAY_STATE next;
    memset(&next, 0, sizeof(next));
    next.mode = DH_MODE_DIRECT;
    next.direct_amplitude = scale_amplitude(c, req->amplitude);
    next.vmax_mv = DH_STOCK_VMAX_MV;
    next.duration_ms = req->duration_ms;
    next.repeats_remaining = (uint8_t)req->repeat_count;
    next.gap_ms = req->gap_ms ? req->gap_ms : DH_DEFAULT_GAP_MS;
    return schedule_play_state(c, &next, now_ms, next_delay_ms);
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

int dh_calibrate_f0(DH_CORE *c, uint32_t flags, DADA_HAPTICS_CAL_RESULT *out) {
    if (!c || !out)
        return DH_ERR_INVALID;
    memset(out, 0, sizeof(*out));
    if (!c->online || !c->initialized) {
        out->status = (uint32_t)DH_ERR_OFF;
        return DH_ERR_OFF;
    }
    if (!c->display_on && !(flags & DADA_HAPTICS_PLAY_ALLOW_DISPLAY_OFF)) {
        out->status = (uint32_t)DH_ERR_OFF;
        return DH_ERR_OFF;
    }

    int err = dh_stop_sync(c);
    if (err != DH_OK) {
        c->last_cal_status = err;
        out->status = (uint32_t)err;
        return err;
    }

    uint8_t saved_autores = 0u, saved_duty = 0u;
    err = reg_read(c, DH_MOD_CFG, HAP_CFG_AUTORES_REG, &saved_autores);
    if (err == DH_OK)
        err = reg_read(c, DH_MOD_CFG, HAP_CFG_DRV_DUTY_CFG_REG, &saved_duty);
    if (err != DH_OK) {
        c->last_cal_status = err;
        out->status = (uint32_t)err;
        return err;
    }

    int cal_rc = DH_OK;
    uint32_t measured_tlra = 0u;
    uint32_t measured_rc_cal = c->rc_clk_cal_count;

    err = reg_update(c, DH_MOD_CFG, HAP_CFG_AUTORES_REG,
                     HAP_AUTORES_EN_BIT | HAP_AUTORES_DELAY_MASK | HAP_AUTORES_ERR_MASK,
                     (uint8_t)(HAP_AUTORES_EN_BIT |
                               (HAP_AUTORES_DELAY_7_CYC << HAP_AUTORES_DELAY_SHIFT) |
                               HAP_AUTORES_ERR_25_PCT));
    if (err == DH_OK)
        err = reg_write(c, DH_MOD_CFG, HAP_CFG_DRV_DUTY_CFG_REG, HAP_DRV_DUTY_CAL_VAL);
    if (err == DH_OK)
        err = hw_write_tlra_ol(c, DH_NOMINAL_TLRA_US);
    if (err == DH_OK)
        err = hw_set_vmax(c, DH_STOCK_F0_CAL_VMAX_MV, DH_STOCK_HDRM_MV);
    if (err == DH_OK)
        err = reg_update(c, DH_MOD_CFG, HAP_CFG_TRIG_PRIORITY_REG, HAP_SWR_IGNORE_BIT, HAP_SWR_IGNORE_BIT);
    if (err == DH_OK)
        err = reg_write(c, DH_MOD_CFG, HAP_CFG_FAULT_CLR_REG, HAP_FAULT_CLR_MASK);
    if (err == DH_OK)
        err = reg_write(c, DH_MOD_PTN, HAP_PTN_DIRECT_PLAY_REG, 0xffu);
    stall_us(c, 100u);
    if (err == DH_OK)
        err = reg_update(c, DH_MOD_CFG, HAP_CFG_EN_CTL_REG, HAP_EN_BIT, HAP_EN_BIT);
    if (err == DH_OK) {
        c->active.mode = DH_MODE_DIRECT;
        c->running = 1u;
        err = reg_write(c, DH_MOD_CFG, HAP_CFG_SPMI_PLAY_REG,
                        (uint8_t)(HAP_DIRECT_PLAY | HAP_PLAY_EN_BIT));
    }

    if (err == DH_OK) {
        /* 150 ms steady auto-resonance drive matching Xiaomi qcom-hv-haptics.c */
        sleep_ms(c, 150u);
        cal_rc = hw_read_autores_tlra(c, &measured_tlra, &measured_rc_cal);
    }

    int stop_err = dh_stop_sync(c);
    if (err == DH_OK && stop_err != DH_OK)
        err = stop_err;

    (void)reg_write(c, DH_MOD_CFG, HAP_CFG_AUTORES_REG, saved_autores);
    (void)reg_write(c, DH_MOD_CFG, HAP_CFG_DRV_DUTY_CFG_REG, saved_duty);
    (void)hw_set_vmax(c, DH_STOCK_VMAX_MV, DH_STOCK_HDRM_MV);

    c->cal_count++;
    if (err != DH_OK) {
        c->last_cal_status = err;
        out->status = (uint32_t)err;
        return err;
    }

    if (cal_rc == DH_OK && is_valid_tlra_us(measured_tlra)) {
        c->cl_tlra_us = measured_tlra;
        c->lra_period_us = measured_tlra;
        c->rc_clk_cal_count = measured_rc_cal;
        c->tlra_source = DADA_HAPTICS_TLRA_SRC_AUTORES;
        c->last_cal_status = DH_OK;
    } else {
        c->lra_period_us = DH_NOMINAL_TLRA_US;
        c->rc_clk_cal_count = DH_STOCK_RC_CLK_CAL_COUNT;
        c->tlra_source = DADA_HAPTICS_TLRA_SRC_NOMINAL;
        c->last_cal_status = DH_ERR_UNSUP;
    }

    err = hw_write_tlra_ol(c, c->lra_period_us);
    if (err != DH_OK) {
        c->last_cal_status = err;
        out->status = (uint32_t)err;
        return err;
    }

    out->status = (uint32_t)c->last_cal_status;
    out->lra_period_us = c->lra_period_us;
    out->lra_freq_mhz = (c->lra_period_us > 0u) ? (uint32_t)(1000000000ULL / c->lra_period_us) : 0u;
    out->rc_clk_cal_count = c->rc_clk_cal_count;
    out->tlra_source = c->tlra_source;
    out->sdam_nominal_ohm = c->sdam_nominal_ohm;
    return c->last_cal_status;
}

static int start_direct_play(DH_CORE *c, uint64_t now_ms, uint32_t *next_delay_ms) {
    int err = reg_update(c, DH_MOD_CFG, HAP_CFG_TRIG_PRIORITY_REG, HAP_SWR_IGNORE_BIT, HAP_SWR_IGNORE_BIT);
    if (err == DH_OK)
        err = hw_ensure_vmax(c, DH_STOCK_VMAX_MV);
    if (err == DH_OK)
        err = reg_update(c, DH_MOD_CFG, HAP_CFG_AUTORES_REG, HAP_AUTORES_EN_BIT, HAP_AUTORES_EN_BIT);
    if (err == DH_OK)
        err = reg_write(c, DH_MOD_CFG, HAP_CFG_FAULT_CLR_REG, HAP_FAULT_CLR_MASK);
    if (err == DH_OK)
        err = reg_write(c, DH_MOD_PTN, HAP_PTN_DIRECT_PLAY_REG, c->active.direct_amplitude);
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
    c->direct_play_count++;
    c->last_amplitude = c->active.direct_amplitude;
    c->last_duration_ms = c->active.duration_ms;
    c->last_effect_id = 0u;
    c->phase = DH_PHASE_PLAYING;
    c->phase_deadline_ms = now_ms + c->active.duration_ms;
    *next_delay_ms = c->active.duration_ms;
    return DH_OK;
}

static int start_fifo_play(DH_CORE *c, uint64_t now_ms, uint32_t *next_delay_ms) {
    int err = reg_update(c, DH_MOD_CFG, HAP_CFG_TRIG_PRIORITY_REG, HAP_SWR_IGNORE_BIT, HAP_SWR_IGNORE_BIT);
    /*
     * HAP530_HV powers down the FIFO SRAM when HAP_EN_BIT == 0.
     * Enable HAP_EN_BIT first (with 500 us HAP530 settle matching haptics_module_enable())
     * before flushing or loading FIFO samples!
     */
    stall_us(c, 500u);
    if (err == DH_OK)
        err = reg_update(c, DH_MOD_CFG, HAP_CFG_EN_CTL_REG, HAP_EN_BIT, HAP_EN_BIT);
    if (err == DH_OK) {
        uint8_t rdy = 0u;
        for (unsigned i = 0; i < 20u; i++) {
            if (reg_read(c, DH_MOD_PTN, HAP_PTN_FIFO_READY_STS_REG, &rdy) != DH_OK)
                break;
            if (rdy & HAP_FIFO_READY_BIT)
                break;
            stall_us(c, 100u);
        }
    }
    if (err == DH_OK)
        err = hw_ensure_vmax(c, c->active.vmax_mv);
    /* Disable auto-resonance during short FIFO bursts per stock Xiaomi 15 DT (wf-auto-res-disable) */
    if (err == DH_OK)
        err = reg_update(c, DH_MOD_CFG, HAP_CFG_AUTORES_REG, HAP_AUTORES_EN_BIT, 0u);
    if (err == DH_OK)
        err = reg_write(c, DH_MOD_PTN, HAP_PTN_MMAP_FIFO_REG, HAP_MMAP_FIFO_FULL_8K);
    if (err == DH_OK)
        err = reg_update(c, DH_MOD_PTN, HAP_PTN_FIFO_PLAY_RATE_REG,
                         HAP_FIFO_PLAY_RATE_MASK, c->active.fifo_period);
    if (err == DH_OK && c->active.fifo_period >= DADA_HAPTICS_PERIOD_8KHZ) {
        /* 8 kHz direct PCM samples must bypass sine carrier modulation (WF_NO_MODULATION) */
        uint32_t cal = c->rc_clk_cal_count ? c->rc_clk_cal_count : DH_STOCK_RC_CLK_CAL_COUNT;
        err = reg_update(c, DH_MOD_CFG, HAP_CFG_DRV_WF_SEL_REG,
                         HAP_DRV_WF_SEL_MASK | HAP_DRV_WF_FMT_BIT, HAP_WF_NO_MODULATION);
        if (err == DH_OK)
            err = reg_write(c, DH_MOD_CFG, HAP_CFG_RC_CLK_CAL_HI_REG, (uint8_t)((cal >> 8) & HAP_RC_CLK_CAL_HI_MASK));
        if (err == DH_OK)
            err = reg_write(c, DH_MOD_CFG, HAP_CFG_RC_CLK_CAL_LO_REG, (uint8_t)(cal & 0xffu));
        if (err == DH_OK)
            err = reg_update(c, DH_MOD_CFG, HAP_CFG_CAL_EN_REG, HAP_RC_CLK_CAL_MASK, HAP_RC_CLK_CAL_MANUAL);
    }
    /* Flush FIFO pointer (HAP525/HAP530 MEM_FLUSH_RELOAD pulse) before preloading samples */
    if (err == DH_OK)
        err = reg_write(c, DH_MOD_PTN, HAP_PTN_MEM_OP_ACCESS_REG, HAP_MEM_FLUSH_RELOAD_BIT);
    if (err == DH_OK)
        err = reg_write(c, DH_MOD_PTN, HAP_PTN_MEM_OP_ACCESS_REG, 0u);
    /*
     * HAP530 FIFO word-assembly requires at least a 4-byte aligned write
     * (writes < 4 bytes stall in the input packer and never drain). Pad with
     * trailing zero-amplitude samples; dh_fifo_duration_us ignores trailing 0s.
     */
    unsigned hw_bytes = c->active.fifo_count;
    if (hw_bytes < 4u)
        hw_bytes = 4u;
    for (unsigned i = 0; err == DH_OK && i < hw_bytes; i++) {
        uint8_t s = (i < c->active.fifo_count) ? (uint8_t)c->active.fifo_samples[i] : 0u;
        err = reg_write(c, DH_MOD_PTN, HAP_PTN_FIFO_DIN_1B_REG, s);
    }
    if (err == DH_OK) {
        uint8_t msb = 0u, lsb = 0u;
        if (read_status_data(c, HAP_STS_FIFO_REAL_TIME, &msb, &lsb) == DH_OK)
            c->last_fifo_loaded_fill = (((uint32_t)(msb & HAP_FIFO_FILL_MSB_MASK_V5)) << 8) | lsb;
    }
    if (err == DH_OK)
        err = reg_write(c, DH_MOD_PTN, HAP_PTN_FIFO_EMPTY_CFG_REG, 0u);
    if (err == DH_OK)
        err = reg_write(c, DH_MOD_CFG, HAP_CFG_FAULT_CLR_REG, HAP_FAULT_CLR_MASK);
    if (err == DH_OK)
        err = reg_write(c, DH_MOD_CFG, HAP_CFG_SPMI_PLAY_REG,
                        (uint8_t)(HAP_FIFO_PLAY | HAP_PLAY_EN_BIT));
    if (err != DH_OK) {
        (void)dh_stop_sync(c);
        return err;
    }

    uint8_t peak = 0u;
    for (unsigned i = 0; i < c->active.fifo_count; i++) {
        int32_t s = c->active.fifo_samples[i];
        uint32_t m = (uint32_t)(s < 0 ? -s : s);
        if (m > peak)
            peak = (uint8_t)m;
    }

    c->running = 1u;
    c->play_count++;
    c->fifo_play_count++;
    c->last_amplitude = (uint8_t)(peak * 2u);
    c->last_duration_ms = c->active.duration_ms;
    c->last_effect_id = c->active.effect_id;
    c->last_fifo_samples = c->active.fifo_count;
    c->last_fifo_period = c->active.fifo_period;
    c->phase = DH_PHASE_PLAYING;
    c->phase_deadline_ms = now_ms + c->active.duration_ms;
    c->fifo_drain_deadline_ms = now_ms + c->active.duration_ms + DH_FIFO_DRAIN_MARGIN_MS;
    *next_delay_ms = c->active.duration_ms;
    return DH_OK;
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
        if (c->active.mode == DH_MODE_FIFO)
            return start_fifo_play(c, now_ms, next_delay_ms);
        return start_direct_play(c, now_ms, next_delay_ms);
    }

    if (c->phase == DH_PHASE_PLAYING) {
        if (now_ms < c->phase_deadline_ms) {
            *next_delay_ms = (uint32_t)(c->phase_deadline_ms - now_ms);
            if (*next_delay_ms == 0u)
                *next_delay_ms = 1u;
            return DH_OK;
        }

        /* For FIFO playback, ensure hardware FIFO has fully drained before de-asserting PLAY_EN */
        if (c->active.mode == DH_MODE_FIFO && now_ms < c->fifo_drain_deadline_ms) {
            uint8_t msb = 0u, lsb = 0u;
            int ferr = read_status_data(c, HAP_STS_FIFO_REAL_TIME, &msb, &lsb);
            if (ferr == DH_OK) {
                uint32_t filled = (((uint32_t)(msb & HAP_FIFO_FILL_MSB_MASK_V5)) << 8) | lsb;
                if (!(msb & HAP_FIFO_EMPTY_FLAG_BIT) && filled > 0u) {
                    *next_delay_ms = DH_BRAKE_POLL_MS;
                    return DH_OK;
                }
            }
        } else if (c->active.mode == DH_MODE_FIFO && now_ms >= c->fifo_drain_deadline_ms &&
                   c->fifo_drain_deadline_ms > c->phase_deadline_ms) {
            /* Track non-preempted drain timeouts for diagnostics */
            uint8_t msb = 0u, lsb = 0u;
            if (read_status_data(c, HAP_STS_FIFO_REAL_TIME, &msb, &lsb) == DH_OK) {
                uint32_t filled = (((uint32_t)(msb & HAP_FIFO_FILL_MSB_MASK_V5)) << 8) | lsb;
                if (!(msb & HAP_FIFO_EMPTY_FLAG_BIT) && filled > 0u)
                    c->fifo_drain_timeouts++;
            }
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
        uint8_t stop_src = (c->active.mode == DH_MODE_FIFO) ? HAP_FIFO_PLAY : HAP_DIRECT_PLAY;
        err = reg_write(c, DH_MOD_CFG, HAP_CFG_SPMI_PLAY_REG, stop_src);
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

        if (c->active.mode == DH_MODE_FIFO) {
            int e3 = reg_update(c, DH_MOD_PTN, HAP_PTN_FIFO_PLAY_RATE_REG,
                                HAP_FIFO_PLAY_RATE_MASK, DADA_HAPTICS_PERIOD_TLRA);
            if (err == DH_OK && e3 != DH_OK)
                err = e3;
            if (c->active.fifo_period >= DADA_HAPTICS_PERIOD_8KHZ) {
                int e4a = reg_update(c, DH_MOD_CFG, HAP_CFG_DRV_WF_SEL_REG,
                                     HAP_DRV_WF_SEL_MASK | HAP_DRV_WF_FMT_BIT, HAP_WF_SINE);
                if (err == DH_OK && e4a != DH_OK)
                    err = e4a;
                int e4 = reg_update(c, DH_MOD_CFG, HAP_CFG_CAL_EN_REG,
                                    HAP_RC_CLK_CAL_MASK, HAP_RC_CLK_CAL_AUTO);
                if (err == DH_OK && e4 != DH_OK)
                    err = e4;
            }
        }
        int e5 = reg_update(c, DH_MOD_CFG, HAP_CFG_TRIG_PRIORITY_REG, HAP_SWR_IGNORE_BIT, 0u);
        if (err == DH_OK && e5 != DH_OK)
            err = e5;

        if (c->running)
            c->stop_count++;
        c->running = 0u;
        c->cooldown_until_ms = now_ms + c->active.gap_ms;

        if (err != DH_OK) {
            c->last_error = err;
            c->active.repeats_remaining = 0u;
            c->preempt_rearm = 0u;
            c->phase = DH_PHASE_IDLE;
            return err;
        }

        if (c->preempt_rearm) {
            c->preempt_rearm = 0u;
            c->active = c->pending;
            c->phase = DH_PHASE_START;
            c->phase_deadline_ms = now_ms;
            *next_delay_ms = 1u;
            return DH_OK;
        }

        if (c->active.repeats_remaining > 0u) {
            c->active.repeats_remaining--;
            c->phase = DH_PHASE_GAP;
            c->phase_deadline_ms = now_ms + c->active.gap_ms;
            *next_delay_ms = c->active.gap_ms;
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
    out->vmax_mv = c->hw_vmax_mv ? c->hw_vmax_mv : c->vmax_mv;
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
    out->fifo_play_count = c->fifo_play_count;
}

void dh_fill_ext_snapshot(const DH_CORE *c, DADA_HAPTICS_EXT_SNAPSHOT *out) {
    memset(out, 0, sizeof(*out));
    out->size = sizeof(*out);
    out->version = DADA_HAPTICS_EXT_SNAPSHOT_VERSION;
    if (!c)
        return;
    out->active_mode = c->active.mode;
    out->hboost_present = c->hboost_present;
    out->hboost_clamp_5v = c->hboost_clamp_5v;
    out->sdam_present = c->sdam_present;
    out->sdam_nominal_ohm = c->sdam_nominal_ohm;
    out->sdam_tlra_us = c->sdam_tlra_us;
    out->tlra_source = c->tlra_source;
    out->cl_tlra_us = c->cl_tlra_us;
    out->rc_clk_cal_count = c->rc_clk_cal_count;
    out->cal_count = c->cal_count;
    out->last_cal_status = (uint32_t)c->last_cal_status;
    out->hw_vmax_mv = c->hw_vmax_mv;
    out->hw_hdrm_mv = c->hw_hdrm_mv;
    out->last_effect_id = c->last_effect_id;
    out->last_fifo_samples = c->last_fifo_samples;
    out->last_fifo_period = c->last_fifo_period;
    out->fifo_play_count = c->fifo_play_count;
    out->direct_play_count = c->direct_play_count;
    out->fifo_drain_timeouts = c->fifo_drain_timeouts;
    out->last_fifo_loaded_fill = c->last_fifo_loaded_fill;
}

int dh_hid_get_feature(const DH_CORE *c, uint8_t report_id, uint8_t *buf, size_t buf_len, size_t *bytes_out) {
    if (!c || !buf || !bytes_out)
        return DH_ERR_INVALID;
    *bytes_out = 0u;
    if (report_id == DH_HID_REPORT_CAPABILITIES) {
        const size_t needed = 1u + DH_HID_WAVEFORM_COUNT * 2u + DH_HID_WAVEFORM_COUNT * 2u; /* 33 bytes */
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
    uint32_t repeats = repeat_count > DH_MAX_REPEATS ? DH_MAX_REPEATS : repeat_count;
    uint32_t gap = (wf->mode == DH_MODE_FIFO) ? DH_FIFO_DEFAULT_GAP_MS : DH_DEFAULT_GAP_MS;
    if (retrigger_ms > wf->duration_ms) {
        gap = retrigger_ms - wf->duration_ms;
        if (gap < 10u)
            gap = 10u;
        if (gap > 1000u)
            gap = 1000u;
    }

    int rc;
    if (wf->mode == DH_MODE_FIFO) {
        if (!c->online || !c->initialized)
            return DH_OK;
        DADA_HAPTICS_FIFO_REQ freq;
        memset(&freq, 0, sizeof(freq));
        freq.size = sizeof(freq);
        freq.effect_id = wf->effect_id;
        freq.repeat_count = repeats;
        freq.gap_ms = gap;
        freq.flags = DADA_HAPTICS_PLAY_SRC_HID;

        DH_PLAY_STATE next;
        rc = build_fifo_state(c, &freq, intensity, &next);
        if (rc == DH_OK) {
            rc = check_policy_and_account(c, freq.flags, now_ms);
            if (rc == DH_OK)
                rc = schedule_play_state(c, &next, now_ms, next_delay_ms);
        }
    } else {
        uint32_t amp = ((uint32_t)wf->base_amplitude * intensity + 50u) / 100u;
        if (amp == 0u)
            amp = 1u;
        if (amp > 255u)
            amp = 255u;

        DADA_HAPTICS_PLAY_REQ req;
        memset(&req, 0, sizeof(req));
        req.size = sizeof(req);
        req.amplitude = amp;
        req.duration_ms = wf->duration_ms;
        req.repeat_count = repeats;
        req.gap_ms = gap;
        req.flags = DADA_HAPTICS_PLAY_SRC_HID;
        rc = dh_play(c, &req, now_ms, next_delay_ms);
    }

    /* Suppressing HID trigger when display is off or HID mask is disabled is not a bus error */
    return (rc == DH_ERR_OFF || rc == DH_ERR_BUSY) ? DH_OK : rc;
}

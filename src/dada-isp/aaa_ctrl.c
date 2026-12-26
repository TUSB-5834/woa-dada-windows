/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Portable C11 3A (AE / AWB / AF) Control Loops for Xiaomi 15 (dada).
 *
 * Implements:
 *  - AE: center-weighted luma metering with highlight guard -> damped exposure lines
 *    + analog gain update with Schmitt-trigger hysteresis, anti-hunting overshoot
 *    damping, and per-lens / per-FPS hardware frame-time bounds (<= 16.6ms @ 60fps).
 *  - AWB: gray-world RGB balance (open-loop raw or closed-loop post-WB NV12) +
 *    optional EEPROM R/G, B/G unit-to-golden calibration -> damped RGB gains +
 *    CCT-interpolated 3x3 CCM (unity row sums = 1024 in Q10) with saturation guard.
 *  - AF: Tenengrad gradient sharpness metric over center ROI + coarse-to-fine
 *    hill-climb VCM DAC controller for AK7316 (Wide) & GT9764V (Tele 3x),
 *    CAF re-trigger on MeanLumaQ8 / sharpness scene change, fixed-focus no-op for
 *    Ultrawide (S5KJN1) & Front (OV32B40), plus manual overrides.
 */
#include "aaa_ctrl.h"

#ifdef _KERNEL_MODE
#include <ntddk.h>
#define AAA_MEMSET(p, v, n) RtlFillMemory((p), (n), (UCHAR)(v))
#define AAA_MEMCPY(d, s, n) RtlCopyMemory((d), (s), (n))
#else
#include <string.h>
#define AAA_MEMSET(p, v, n) memset((p), (v), (n))
#define AAA_MEMCPY(d, s, n) memcpy((d), (s), (n))
#endif

#define AAA_AWB_GAIN_MIN_Q8           128u  /* 0.5x */
#define AAA_AWB_GAIN_MAX_Q8           1024u /* 4.0x */
#define AAA_AE_RATIO_MIN_Q8           64u   /* 0.25x per frame */
#define AAA_AE_RATIO_MAX_Q8           1024u /* 4.0x per frame */
#define AAA_SAT_GUARD_PCT_Q8          (85u << 8)
#define AAA_AF_EARLY_DROP_NUM         85u
#define AAA_AF_EARLY_DROP_DEN         100u
#define AAA_AF_SCENE_DROP_NUM         58u
#define AAA_AF_SCENE_DROP_DEN         100u
#define AAA_AF_SCENE_RISE_NUM         170u
#define AAA_AF_SCENE_RISE_DEN         100u

static uint32_t ClampU32(uint32_t v, uint32_t lo, uint32_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static uint64_t ClampU64(uint64_t v, uint64_t lo, uint64_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static int32_t ClampI32(int32_t v, int32_t lo, int32_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static uint32_t AbsDiffU32(uint32_t a, uint32_t b) {
    return (a >= b) ? (a - b) : (b - a);
}

/*
 * Per-lens exposure line ceilings verified from Xiaomi 15 (dada) stock sensormodules:
 *   - Wide  OVX9100: 30fps M24 FLL=2774 (max 2758 <= 33.3ms), 60fps M25/M31 FLL=1386 (max 1370 <= 16.6ms), 50MP M0 FLL=3248 (max 3232)
 *   - Tele  S5KJN5 : 30fps M8  FLL=3044 (max 3028 <= 33.3ms), 60fps M10     FLL=2658 (max 2642 <= 16.6ms), 50MP M0 FLL=6346 (max 6330)
 *   - Ultra S5KJN1 : 30fps M7  FLL=2160 (max 2144 <= 33.3ms), 60fps M4      FLL=2274 (max 2258 <= 16.6ms), 50MP M0 FLL=6400 (max 6384)
 *   - Front OV32B40: 30fps M2  FLL=2662 (max 2646 <= 33.3ms), 60fps M5      FLL=2662 (max 2646 <= 16.6ms), 32MP M0 FLL=5332 (max 5316)
 */
static uint32_t ComputeMaxExpLinesForFps(uint32_t lens_id, uint32_t fps) {
    const uint32_t eff_fps = (fps == 0u) ? 30u : fps;
    uint32_t cap_still = 3212u;
    uint32_t cap_30 = 2736u;
    uint32_t cap_60 = 1350u;

    switch (lens_id) {
    case DADA_LENS_WIDE:
        /* OVX9100 hardware cliff proven live at 2758 (VTS=2774); keep >=36 lines margin */
        cap_still = 3212u;
        cap_30 = 2736u;
        cap_60 = 1350u;
        break;
    case DADA_LENS_TELE3X:
        cap_still = 6310u;
        cap_30 = 3008u;
        cap_60 = 2624u;
        break;
    case DADA_LENS_ULTRA:
        /* S5KJN1 deployed s5kjn1_ultra.bin is M1 4080x3072@30fps (VTS=4092), M4 60fps (VTS=2274), M0 50MP (VTS=6400) */
        cap_still = 6360u;
        cap_30 = 4056u;
        cap_60 = 2240u;
        break;
    case DADA_LENS_FRONT:
        /* OV32B40 stock mode VTS=2640; keep >=32 lines margin */
        cap_still = 5296u;
        cap_30 = 2608u;
        cap_60 = 2608u;
        break;
    default:
        return 2736u;
    }

    if (eff_fps <= 15u) {
        return cap_still;
    }
    if (eff_fps <= 30u) {
        uint64_t scaled = ((uint64_t)cap_30 * 30ULL) / (uint64_t)eff_fps;
        if (scaled > (uint64_t)cap_still) scaled = (uint64_t)cap_still;
        if (scaled < 4ULL) scaled = 4ULL;
        return (uint32_t)scaled;
    }
    if (eff_fps >= 55u) {
        if (eff_fps <= 60u) {
            return cap_60;
        }
        uint64_t scaled = ((uint64_t)cap_60 * 60ULL) / (uint64_t)eff_fps;
        if (scaled < 4ULL) scaled = 4ULL;
        return (uint32_t)scaled;
    }
    /* Intermediate 31..54 fps */
    {
        uint64_t scaled = ((uint64_t)cap_30 * 30ULL) / (uint64_t)eff_fps;
        if (scaled < 4ULL) scaled = 4ULL;
        return (uint32_t)scaled;
    }
}

uint32_t Dada3aClampExpLinesForFps(uint32_t lens_id, uint32_t fps, uint32_t exp_lines) {
    const uint32_t max_lines = ComputeMaxExpLinesForFps(lens_id, fps);
    return ClampU32(exp_lines, 4u, max_lines);
}

int Dada3aGetLensCapsForFps(uint32_t lens_id, uint32_t fps, DADA_3A_LENS_CAPS *out_caps) {
    if (!out_caps) return -1;
    int rc = Dada3aGetDefaultLensCaps(lens_id, out_caps);
    if (rc != 0) return rc;

    const uint32_t max_lines = ComputeMaxExpLinesForFps(lens_id, fps);
    out_caps->exp_lines_max = ClampU32(max_lines, out_caps->exp_lines_min, 1048576u);
    out_caps->exp_lines_default = ClampU32(out_caps->exp_lines_default,
                                           out_caps->exp_lines_min, out_caps->exp_lines_max);
    return 0;
}

int Dada3aGetDefaultLensCaps(uint32_t lens_id, DADA_3A_LENS_CAPS *out_caps) {
    if (!out_caps) return -1;
    AAA_MEMSET(out_caps, 0, sizeof(*out_caps));

    out_caps->lens_id = lens_id;
    out_caps->ae_target_luma = 98u;
    out_caps->ae_deadband = 8u;
    out_caps->ae_damp_q8 = 96u;    /* 0.375 */
    out_caps->awb_damp_q8 = 64u;   /* 0.250 */
    out_caps->awb_sat_thresh = 196u;

    switch (lens_id) {
    case DADA_LENS_WIDE:
        /* OVX9100 + AK7316 bidirectional Hall VCM (silent infinity ~1152, neutral 2016, macro ~3392) */
        out_caps->has_af = 1u;
        out_caps->vcm_dac_min = 0u;
        out_caps->vcm_dac_max = 4095u;
        out_caps->vcm_dac_inf = 1152u;
        out_caps->vcm_dac_macro = 3392u;
        out_caps->vcm_dac_step_coarse = 320u;
        out_caps->vcm_dac_step_fine = 64u;
        out_caps->exp_lines_min = 4u;
        out_caps->exp_lines_max = 2736u;
        out_caps->exp_lines_default = 1600u;
        out_caps->gain_q8_min = 256u;
        out_caps->gain_q8_max = 6144u;
        out_caps->gain_q8_default = 512u;
        return 0;

    case DADA_LENS_TELE3X:
        /* S5KJN5 + GT9764V (bi-directional 10-bit VCM 0..1023, neutral 512): stay clear of endstops [160..864] */
        out_caps->has_af = 1u;
        out_caps->vcm_dac_min = 0u;
        out_caps->vcm_dac_max = 1023u;
        out_caps->vcm_dac_inf = 160u;
        out_caps->vcm_dac_macro = 864u;
        out_caps->vcm_dac_step_coarse = 88u;
        out_caps->vcm_dac_step_fine = 22u;
        out_caps->exp_lines_min = 4u;
        out_caps->exp_lines_max = 3008u;
        out_caps->exp_lines_default = 1600u;
        out_caps->gain_q8_min = 256u;
        out_caps->gain_q8_max = 6144u;
        out_caps->gain_q8_default = 512u;
        return 0;

    case DADA_LENS_ULTRA:
        /* S5KJN1 fixed focus, 4080x3072@30fps VTS=4092 (full 33ms exposure + 32x max gain for f/2.2 lens) */
        out_caps->has_af = 0u;
        out_caps->exp_lines_min = 4u;
        out_caps->exp_lines_max = 4056u;
        out_caps->exp_lines_default = 2400u;
        out_caps->gain_q8_min = 256u;
        out_caps->gain_q8_max = 8192u;
        out_caps->gain_q8_default = 768u;
        return 0;

    case DADA_LENS_FRONT:
        /* OV32B40 fixed focus, 30fps default VTS=2640 */
        out_caps->has_af = 0u;
        out_caps->exp_lines_min = 4u;
        out_caps->exp_lines_max = 2608u;
        out_caps->exp_lines_default = 1600u;
        out_caps->gain_q8_min = 256u;
        out_caps->gain_q8_max = 6144u;
        out_caps->gain_q8_default = 512u;
        return 0;

    default:
        return -2;
    }
}

int Dada3aGetDefaultD65Gains(uint32_t lens_id,
                             uint32_t *out_gain_r_q8,
                             uint32_t *out_gain_g_q8,
                             uint32_t *out_gain_b_q8) {
    /*
     * Per-lens calibrated D65 starting WB gains in Q8 (256 = 1.0x) for 12-bit linear OFE
     * with black-pedestal out_offset compensation.
     */
    uint32_t gr = DADA_3A_Q8_ONE;
    uint32_t gg = DADA_3A_Q8_ONE;
    uint32_t gb = DADA_3A_Q8_ONE;

    switch (lens_id) {
    case DADA_LENS_WIDE:
        /* Main OVX9100 (RGGB) */
        gr = 408u; /* ~1.59x */
        gb = 420u; /* ~1.64x */
        break;
    case DADA_LENS_TELE3X:
        /* Tele 3x S5KJN5 (GRBG) */
        gr = 416u; /* ~1.63x */
        gb = 400u; /* ~1.56x */
        break;
    case DADA_LENS_ULTRA:
        /* Ultrawide S5KJN1 (GRBG) */
        gr = 416u; /* ~1.63x */
        gb = 396u; /* ~1.55x */
        break;
    case DADA_LENS_FRONT:
        /* Front OV32B40 (BGGR, calibrated against live r43 12-bit OFE telemetry) */
        gr = 396u; /* ~1.55x */
        gb = 416u; /* ~1.63x */
        break;
    default:
        return -2;
    }

    if (out_gain_r_q8) *out_gain_r_q8 = gr;
    if (out_gain_g_q8) *out_gain_g_q8 = gg;
    if (out_gain_b_q8) *out_gain_b_q8 = gb;
    return 0;
}

uint32_t Dada3aEstimateColorTempK(uint32_t gain_r_q8, uint32_t gain_b_q8) {
    const uint32_t gr = (gain_r_q8 > 0u) ? gain_r_q8 : DADA_3A_Q8_ONE;
    const uint32_t gb = (gain_b_q8 > 0u) ? gain_b_q8 : DADA_3A_Q8_ONE;
    /*
     * Warm tungsten illuminant (~2800K) has strong red / weak blue -> gain_r < gain_b.
     * Cool daylight/shade (~7500K) has strong blue / weak red -> gain_r > gain_b.
     */
    const uint32_t rb_q8 = ClampU32((uint32_t)(((uint64_t)gr << 8) / (uint64_t)gb), 110u, 402u);
    const uint32_t cct = 2800u + (((rb_q8 - 110u) * (7500u - 2800u)) / (402u - 110u));
    return ClampU32(cct, 2800u, 7500u);
}

static void BuildCalibratedCcm(uint32_t gain_r_q8, uint32_t gain_b_q8, int32_t ccm_q10[9]) {
    /*
     * Pure sensor-to-sRGB 3x3 CCM in Q10 (1024 = 1.0) interpolated by CCT.
     * WB channel gains are applied independently by the ISP WB block so we never
     * double-count WB inside the CCM; every row sums strictly to 1024 (unity gray).
     */
    static const int32_t kWarmCcm[9] = {
        1360, -240,  -96,
        -144, 1296, -128,
         -48, -320, 1392,
    };
    static const int32_t kCoolCcm[9] = {
        1408, -288,  -96,
        -160, 1312, -128,
         -64, -256, 1344,
    };
    const uint32_t cct = Dada3aEstimateColorTempK(gain_r_q8, gain_b_q8);
    const int32_t t_q8 = (int32_t)(((cct - 2800u) * 256u) / (7500u - 2800u));

    for (uint32_t r = 0u; r < 3u; r++) {
        const uint32_t base = r * 3u;
        int32_t row_sum = 0;
        for (uint32_t c = 0u; c < 3u; c++) {
            const int32_t wv = kWarmCcm[base + c];
            const int32_t cv = kCoolCcm[base + c];
            const int32_t v = wv + (((cv - wv) * t_q8) >> 8);
            ccm_q10[base + c] = v;
            row_sum += v;
        }
        /* Absorb rounding residue on the diagonal element so row sum == 1024 exactly */
        ccm_q10[base + r] += (DADA_3A_Q10_ONE - row_sum);
    }
}

static void SanitizeCaps(DADA_3A_LENS_CAPS *c) {
    /*
     * Cap exposure lines (<= 1M lines) and gain (<= 1024x Q8) so
     * (exp_lines * gain_q8 * AAA_AE_RATIO_MAX_Q8) fits well within uint64_t.
     */
    c->exp_lines_min = ClampU32(c->exp_lines_min, 1u, 1048576u);
    c->exp_lines_max = ClampU32(c->exp_lines_max, c->exp_lines_min, 1048576u);
    c->exp_lines_default = ClampU32(c->exp_lines_default, c->exp_lines_min, c->exp_lines_max);

    c->gain_q8_min = ClampU32(c->gain_q8_min, 64u, 262144u);
    c->gain_q8_max = ClampU32(c->gain_q8_max, c->gain_q8_min, 262144u);
    c->gain_q8_default = ClampU32(c->gain_q8_default, c->gain_q8_min, c->gain_q8_max);

    c->ae_target_luma = ClampU32(c->ae_target_luma, 16u, 235u);
    c->ae_deadband = ClampU32(c->ae_deadband, 1u, 64u);
    c->ae_damp_q8 = ClampU32(c->ae_damp_q8, 16u, 256u);
    c->awb_damp_q8 = ClampU32(c->awb_damp_q8, 16u, 256u);
    c->awb_sat_thresh = ClampU32(c->awb_sat_thresh, 180u, 255u);

    if (c->has_af) {
        if (c->vcm_dac_max < c->vcm_dac_min) c->vcm_dac_max = c->vcm_dac_min;
        c->vcm_dac_inf = ClampU32(c->vcm_dac_inf, c->vcm_dac_min, c->vcm_dac_max);
        c->vcm_dac_macro = ClampU32(c->vcm_dac_macro, c->vcm_dac_inf, c->vcm_dac_max);
        if (c->vcm_dac_step_coarse == 0u) c->vcm_dac_step_coarse = 16u;
        if (c->vcm_dac_step_fine == 0u) c->vcm_dac_step_fine = 4u;
    } else {
        c->vcm_dac_min = 0u;
        c->vcm_dac_max = 0u;
        c->vcm_dac_inf = 0u;
        c->vcm_dac_macro = 0u;
        c->vcm_dac_step_coarse = 0u;
        c->vcm_dac_step_fine = 0u;
    }
}

int Dada3aInit(DADA_3A_CONTEXT *ctx, uint32_t lens_id,
               const DADA_3A_LENS_CAPS *opt_caps,
               const DADA_3A_EEPROM_CAL *opt_cal) {
    if (!ctx) return -1;
    AAA_MEMSET(ctx, 0, sizeof(*ctx));

    if (opt_caps) {
        ctx->caps = *opt_caps;
        ctx->caps.lens_id = lens_id;
    } else {
        int rc = Dada3aGetDefaultLensCaps(lens_id, &ctx->caps);
        if (rc != 0) return rc;
    }
    SanitizeCaps(&ctx->caps);
    ctx->lens_id = lens_id;
    ctx->fps = 30u;

    if (opt_cal && opt_cal->valid) {
        ctx->cal = *opt_cal;
        if (ctx->caps.has_af && ctx->cal.vcm_inf_dac != 0u && ctx->cal.vcm_macro_dac > ctx->cal.vcm_inf_dac) {
            ctx->caps.vcm_dac_inf = ClampU32(ctx->cal.vcm_inf_dac, ctx->caps.vcm_dac_min, ctx->caps.vcm_dac_max);
            ctx->caps.vcm_dac_macro = ClampU32(ctx->cal.vcm_macro_dac, ctx->caps.vcm_dac_inf, ctx->caps.vcm_dac_max);
        }
    }

    ctx->manual.ae_mode = DADA_3A_MODE_AUTO;
    ctx->manual.awb_mode = DADA_3A_MODE_AUTO;
    ctx->manual.af_mode = ctx->caps.has_af ? DADA_3A_MODE_AUTO : DADA_3A_MODE_OFF;
    ctx->manual.manual_exp_lines = ctx->caps.exp_lines_default;
    ctx->manual.manual_gain_q8 = ctx->caps.gain_q8_default;
    ctx->manual.manual_gain_r_q8 = DADA_3A_Q8_ONE;
    ctx->manual.manual_gain_g_q8 = DADA_3A_Q8_ONE;
    ctx->manual.manual_gain_b_q8 = DADA_3A_Q8_ONE;
    ctx->manual.manual_vcm_dac = ctx->caps.vcm_dac_inf;

    ctx->out.exp_lines = ctx->caps.exp_lines_default;
    ctx->out.gain_q8 = ctx->caps.gain_q8_default;
    ctx->ae_ev_q8 = (uint64_t)ctx->out.exp_lines * (uint64_t)ctx->out.gain_q8;

    ctx->out.gain_r_q8 = DADA_3A_Q8_ONE;
    ctx->out.gain_g_q8 = DADA_3A_Q8_ONE;
    ctx->out.gain_b_q8 = DADA_3A_Q8_ONE;
    if (ctx->cal.valid && ctx->cal.rg_ratio_q8 > 0u && ctx->cal.golden_rg_q8 > 0u) {
        const uint64_t r_gain = ((uint64_t)ctx->cal.golden_rg_q8 * (uint64_t)DADA_3A_Q8_ONE) /
                                (uint64_t)ctx->cal.rg_ratio_q8;
        ctx->out.gain_r_q8 = (uint32_t)ClampU64(r_gain, AAA_AWB_GAIN_MIN_Q8, AAA_AWB_GAIN_MAX_Q8);
    }
    if (ctx->cal.valid && ctx->cal.bg_ratio_q8 > 0u && ctx->cal.golden_bg_q8 > 0u) {
        const uint64_t b_gain = ((uint64_t)ctx->cal.golden_bg_q8 * (uint64_t)DADA_3A_Q8_ONE) /
                                (uint64_t)ctx->cal.bg_ratio_q8;
        ctx->out.gain_b_q8 = (uint32_t)ClampU64(b_gain, AAA_AWB_GAIN_MIN_Q8, AAA_AWB_GAIN_MAX_Q8);
    }
    ctx->out.color_temp_k = Dada3aEstimateColorTempK(ctx->out.gain_r_q8, ctx->out.gain_b_q8);
    BuildCalibratedCcm(ctx->out.gain_r_q8, ctx->out.gain_b_q8, ctx->out.ccm_q10);

    if (ctx->caps.has_af) {
        ctx->out.vcm_dac = ctx->caps.vcm_dac_inf;
        ctx->out.af_state = DADA_AF_STATE_COARSE_SCAN;
        ctx->af_scan_dac = ctx->caps.vcm_dac_inf;
        ctx->af_best_dac = ctx->caps.vcm_dac_inf;
        ctx->out.af_best_dac = ctx->caps.vcm_dac_inf;
    } else {
        ctx->out.vcm_dac = 0u;
        ctx->out.af_state = DADA_AF_STATE_FIXED_FOCUS;
        ctx->out.af_converged = 1u;
    }

    ctx->initialized = 1u;
    return 0;
}

int Dada3aConfigureFps(DADA_3A_CONTEXT *ctx, uint32_t fps) {
    if (!ctx || !ctx->initialized) return -1;
    const uint32_t eff_fps = (fps == 0u) ? 30u : fps;
    const uint32_t max_lines = ComputeMaxExpLinesForFps(ctx->lens_id, eff_fps);

    ctx->fps = eff_fps;
    ctx->caps.exp_lines_max = ClampU32(max_lines, ctx->caps.exp_lines_min, 1048576u);
    ctx->caps.exp_lines_default = ClampU32(ctx->caps.exp_lines_default,
                                           ctx->caps.exp_lines_min, ctx->caps.exp_lines_max);
    ctx->manual.manual_exp_lines = ClampU32(ctx->manual.manual_exp_lines,
                                            ctx->caps.exp_lines_min, ctx->caps.exp_lines_max);

    if (ctx->out.exp_lines > ctx->caps.exp_lines_max) {
        const uint64_t target_ev = (uint64_t)ctx->out.exp_lines * (uint64_t)ctx->out.gain_q8;
        ctx->out.exp_lines = ctx->caps.exp_lines_max;
        ctx->out.gain_q8 = (uint32_t)ClampU64(target_ev / (uint64_t)ctx->out.exp_lines,
                                              ctx->caps.gain_q8_min, ctx->caps.gain_q8_max);
        ctx->out.exposure_changed = 1u;
        ctx->ae_ev_q8 = (uint64_t)ctx->out.exp_lines * (uint64_t)ctx->out.gain_q8;
    }
    return 0;
}

int Dada3aSetClosedLoopAwb(DADA_3A_CONTEXT *ctx, uint32_t enable) {
    if (!ctx || !ctx->initialized) return -1;
    ctx->awb_closed_loop = enable ? 1u : 0u;
    return 0;
}

int Dada3aSeedState(DADA_3A_CONTEXT *ctx,
                    uint32_t exp_lines, uint32_t gain_q8,
                    uint32_t gain_r_q8, uint32_t gain_g_q8, uint32_t gain_b_q8,
                    uint32_t vcm_dac) {
    if (!ctx || !ctx->initialized) return -1;

    if (exp_lines != 0u) {
        ctx->out.exp_lines = ClampU32(exp_lines, ctx->caps.exp_lines_min, ctx->caps.exp_lines_max);
    }
    if (gain_q8 != 0u) {
        ctx->out.gain_q8 = ClampU32(gain_q8, ctx->caps.gain_q8_min, ctx->caps.gain_q8_max);
    }
    ctx->ae_ev_q8 = (uint64_t)ctx->out.exp_lines * (uint64_t)ctx->out.gain_q8;

    if (gain_r_q8 != 0u) {
        ctx->out.gain_r_q8 = ClampU32(gain_r_q8, AAA_AWB_GAIN_MIN_Q8, AAA_AWB_GAIN_MAX_Q8);
    }
    if (gain_g_q8 != 0u) {
        ctx->out.gain_g_q8 = ClampU32(gain_g_q8, AAA_AWB_GAIN_MIN_Q8, AAA_AWB_GAIN_MAX_Q8);
    }
    if (gain_b_q8 != 0u) {
        ctx->out.gain_b_q8 = ClampU32(gain_b_q8, AAA_AWB_GAIN_MIN_Q8, AAA_AWB_GAIN_MAX_Q8);
    }
    ctx->out.color_temp_k = Dada3aEstimateColorTempK(ctx->out.gain_r_q8, ctx->out.gain_b_q8);
    BuildCalibratedCcm(ctx->out.gain_r_q8, ctx->out.gain_b_q8, ctx->out.ccm_q10);

    if (ctx->caps.has_af && vcm_dac != 0u) {
        const uint32_t clamped_dac = ClampU32(vcm_dac, ctx->caps.vcm_dac_min, ctx->caps.vcm_dac_max);
        ctx->out.vcm_dac = clamped_dac;
        ctx->af_best_dac = clamped_dac;
        ctx->out.af_best_dac = clamped_dac;
    }
    return 0;
}

int Dada3aTriggerAf(DADA_3A_CONTEXT *ctx) {
    if (!ctx || !ctx->initialized) return -1;
    if (!ctx->caps.has_af) {
        ctx->out.af_state = DADA_AF_STATE_FIXED_FOCUS;
        ctx->out.af_converged = 1u;
        return 0;
    }
    if (ctx->manual.af_mode == DADA_3A_MODE_MANUAL || ctx->manual.af_mode == DADA_3A_MODE_OFF) {
        return 0;
    }

    ctx->manual.af_mode = DADA_3A_MODE_AUTO;
    ctx->out.af_state = DADA_AF_STATE_COARSE_SCAN;
    ctx->out.af_converged = 0u;
    ctx->af_scan_dac = ctx->caps.vcm_dac_inf;
    ctx->af_best_dac = ctx->caps.vcm_dac_inf;
    ctx->af_best_sharpness = 0ULL;
    ctx->af_lock_sharpness = 0ULL;
    ctx->af_lock_luma_q8 = 0u;
    ctx->af_drop_count = 0u;
    ctx->af_scene_change_count = 0u;
    ctx->af_settle_skip = 1u;
    ctx->out.vcm_dac = ctx->caps.vcm_dac_inf;
    ctx->out.vcm_changed = 1u;
    return 0;
}

int Dada3aSetManual(DADA_3A_CONTEXT *ctx, const DADA_3A_MANUAL_CTRL *manual) {
    if (!ctx || !ctx->initialized || !manual) return -1;

    const uint32_t prev_af_mode = ctx->manual.af_mode;
    ctx->manual = *manual;
    if (ctx->manual.ae_mode > DADA_3A_MODE_LOCKED) ctx->manual.ae_mode = DADA_3A_MODE_AUTO;
    if (ctx->manual.awb_mode > DADA_3A_MODE_LOCKED) ctx->manual.awb_mode = DADA_3A_MODE_AUTO;
    ctx->manual.manual_exp_lines = ClampU32(manual->manual_exp_lines ? manual->manual_exp_lines : ctx->out.exp_lines,
                                            ctx->caps.exp_lines_min, ctx->caps.exp_lines_max);
    ctx->manual.manual_gain_q8 = ClampU32(manual->manual_gain_q8 ? manual->manual_gain_q8 : ctx->out.gain_q8,
                                          ctx->caps.gain_q8_min, ctx->caps.gain_q8_max);
    ctx->manual.manual_gain_r_q8 = ClampU32(manual->manual_gain_r_q8 ? manual->manual_gain_r_q8 : ctx->out.gain_r_q8,
                                            AAA_AWB_GAIN_MIN_Q8, AAA_AWB_GAIN_MAX_Q8);
    ctx->manual.manual_gain_g_q8 = ClampU32(manual->manual_gain_g_q8 ? manual->manual_gain_g_q8 : ctx->out.gain_g_q8,
                                            AAA_AWB_GAIN_MIN_Q8, AAA_AWB_GAIN_MAX_Q8);
    ctx->manual.manual_gain_b_q8 = ClampU32(manual->manual_gain_b_q8 ? manual->manual_gain_b_q8 : ctx->out.gain_b_q8,
                                            AAA_AWB_GAIN_MIN_Q8, AAA_AWB_GAIN_MAX_Q8);

    if (ctx->caps.has_af) {
        if (ctx->manual.af_mode > DADA_3A_MODE_LOCKED) ctx->manual.af_mode = DADA_3A_MODE_AUTO;
        ctx->manual.manual_vcm_dac = ClampU32(manual->manual_vcm_dac, ctx->caps.vcm_dac_min, ctx->caps.vcm_dac_max);
        if (ctx->manual.af_trigger) {
            ctx->manual.af_trigger = 0u;
            (void)Dada3aTriggerAf(ctx);
        } else if (ctx->manual.af_mode == DADA_3A_MODE_AUTO &&
                   (prev_af_mode == DADA_3A_MODE_MANUAL || prev_af_mode == DADA_3A_MODE_OFF)) {
            (void)Dada3aTriggerAf(ctx);
        }
    } else {
        ctx->manual.af_mode = DADA_3A_MODE_OFF;
        ctx->manual.manual_vcm_dac = 0u;
    }
    return 0;
}

int Dada3aAnalyzeNv12(const uint8_t *y_plane, uint32_t y_stride,
                      const uint8_t *uv_plane, uint32_t uv_stride,
                      uint32_t width, uint32_t height,
                      uint8_t sat_thresh, DADA_3A_STATS *out_stats) {
    if (!y_plane || !out_stats || width < 4u || height < 4u) return -1;
    if ((width & 1u) != 0u || (height & 1u) != 0u) return -1;
    if (y_stride < width) return -2;
    if (uv_plane && uv_stride < width) return -3;

    AAA_MEMSET(out_stats, 0, sizeof(*out_stats));
    const uint8_t sat_lim = (sat_thresh >= 180u) ? sat_thresh : 240u;

    /* Subsample large frames (>= 512px) so 4K60/50MP 3A analysis runs well under 1ms,
     * while keeping <= 256px buffers pixel-exact for host unit tests. */
    uint32_t step = 1u;
    if (width >= 3840u || height >= 2160u) step = 8u;
    else if (width > 1280u || height > 960u) step = 4u;
    else if (width > 256u || height > 256u) step = 2u;

    /* Center 50% x 50% ROI bounds (1-pixel border for 3x3 Sobel kernel) */
    uint32_t roi_x0 = width / 4u;
    uint32_t roi_x1 = (uint32_t)(((uint64_t)width * 3ULL) / 4ULL);
    uint32_t roi_y0 = height / 4u;
    uint32_t roi_y1 = (uint32_t)(((uint64_t)height * 3ULL) / 4ULL);
    if (roi_x0 < 1u) roi_x0 = 1u;
    if (roi_y0 < 1u) roi_y0 = 1u;
    if (roi_x1 > width - 1u) roi_x1 = width - 1u;
    if (roi_y1 > height - 1u) roi_y1 = height - 1u;

    uint64_t sum_y = 0ULL;
    uint64_t total_cnt = 0ULL;
    uint64_t sum_roi_y = 0ULL;
    uint64_t roi_cnt = 0ULL;
    uint64_t sat_cnt = 0ULL;

    uint64_t sum_r = 0ULL;
    uint64_t sum_g = 0ULL;
    uint64_t sum_b = 0ULL;
    uint64_t awb_cnt = 0ULL;

    uint64_t grad_energy = 0ULL;
    uint64_t grad_cnt = 0ULL;

    for (uint32_t y = 0u; y < height; y += step) {
        const uint8_t *row = y_plane + (size_t)y * y_stride;
        const uint8_t *uv_row = uv_plane ? (uv_plane + (size_t)(y >> 1) * uv_stride) : NULL;
        const uint32_t in_roi_y = (y >= roi_y0 && y < roi_y1) ? 1u : 0u;

        for (uint32_t x = 0u; x < width; x += step) {
            const uint8_t py = row[x];
            sum_y += (uint64_t)py;
            total_cnt++;

            if (in_roi_y && x >= roi_x0 && x < roi_x1) {
                sum_roi_y += (uint64_t)py;
                roi_cnt++;

                /* Tenengrad Sobel gradient energy on center ROI */
                const uint8_t *r_prev = row - y_stride;
                const uint8_t *r_next = row + y_stride;
                const int32_t gx =
                    -(int32_t)r_prev[x - 1u] + (int32_t)r_prev[x + 1u]
                    - 2 * (int32_t)row[x - 1u] + 2 * (int32_t)row[x + 1u]
                    - (int32_t)r_next[x - 1u] + (int32_t)r_next[x + 1u];
                const int32_t gy =
                    -(int32_t)r_prev[x - 1u] - 2 * (int32_t)r_prev[x] - (int32_t)r_prev[x + 1u]
                    + (int32_t)r_next[x - 1u] + 2 * (int32_t)r_next[x] + (int32_t)r_next[x + 1u];
                /* On real camera frames (step >= 2, >256px), suppress low-amplitude ISO grain
                 * (|gx|+|gy| <= 12 = ~1.5 DN/px) so out-of-focus noise floor drops sharply while
                 * preserving dim/low-contrast optical edges for both Wide & Tele AF. */
                const int32_t agx = (gx >= 0) ? gx : -gx;
                const int32_t agy = (gy >= 0) ? gy : -gy;
                if (step < 2u || (agx + agy) > 12) {
                    grad_energy += (uint64_t)((int64_t)gx * (int64_t)gx + (int64_t)gy * (int64_t)gy);
                }
                grad_cnt++;
            }

            if (py >= sat_lim) {
                sat_cnt++;
            } else if (py >= 28u) {
                if (uv_row) {
                    const uint32_t uv_idx = x & ~1u;
                    const int32_t d = (int32_t)uv_row[uv_idx] - 128;
                    const int32_t e = (int32_t)uv_row[uv_idx + 1u] - 128;
                    const int32_t yy = (int32_t)py;
                    const int32_t rr = ClampI32(yy + ((359 * e) >> 8), 0, 255);
                    const int32_t gg = ClampI32(yy - ((88 * d + 183 * e) >> 8), 0, 255);
                    const int32_t bb = ClampI32(yy + ((454 * d) >> 8), 0, 255);
                    sum_r += (uint64_t)rr;
                    sum_g += (uint64_t)gg;
                    sum_b += (uint64_t)bb;
                } else {
                    sum_r += (uint64_t)py;
                    sum_g += (uint64_t)py;
                    sum_b += (uint64_t)py;
                }
                awb_cnt++;
            }
        }
    }

    if (total_cnt == 0ULL) total_cnt = 1ULL;
    out_stats->mean_luma_q8 = (uint32_t)((sum_y << 8) / total_cnt);
    out_stats->roi_luma_q8 = roi_cnt ? (uint32_t)((sum_roi_y << 8) / roi_cnt) : out_stats->mean_luma_q8;
    out_stats->center_sharpness = grad_cnt ? ((grad_energy << 8) / grad_cnt) : 0ULL;
    out_stats->saturated_pct_q8 = (uint32_t)(((sat_cnt * 100ULL) << 8) / total_cnt);
    out_stats->valid_pixels = (awb_cnt > 0xFFFFFFFFULL) ? 0xFFFFFFFFu : (uint32_t)awb_cnt;

    if (awb_cnt > 0ULL) {
        out_stats->avg_r_q8 = (uint32_t)((sum_r << 8) / awb_cnt);
        out_stats->avg_g_q8 = (uint32_t)((sum_g << 8) / awb_cnt);
        out_stats->avg_b_q8 = (uint32_t)((sum_b << 8) / awb_cnt);
    }
    return 0;
}

int Dada3aAnalyzeLuma(const uint8_t *y_plane, uint32_t y_stride,
                      uint32_t width, uint32_t height,
                      uint8_t sat_thresh, DADA_3A_STATS *out_stats) {
    return Dada3aAnalyzeNv12(y_plane, y_stride, NULL, 0u, width, height, sat_thresh, out_stats);
}

static void StepAe(DADA_3A_CONTEXT *ctx, const DADA_3A_STATS *stats) {
    const uint32_t prev_lines = ctx->out.exp_lines;
    const uint32_t prev_gain = ctx->out.gain_q8;
    ctx->out.exposure_changed = 0u;

    if (ctx->manual.ae_mode == DADA_3A_MODE_OFF || ctx->manual.ae_mode == DADA_3A_MODE_LOCKED) {
        ctx->out.ae_converged = 1u;
        return;
    }

    if (ctx->manual.ae_mode == DADA_3A_MODE_MANUAL) {
        ctx->out.exp_lines = ClampU32(ctx->manual.manual_exp_lines, ctx->caps.exp_lines_min, ctx->caps.exp_lines_max);
        ctx->out.gain_q8 = ClampU32(ctx->manual.manual_gain_q8, ctx->caps.gain_q8_min, ctx->caps.gain_q8_max);
        ctx->ae_ev_q8 = (uint64_t)ctx->out.exp_lines * (uint64_t)ctx->out.gain_q8;
        ctx->out.ae_converged = 1u;
        ctx->out.exposure_changed = (ctx->out.exp_lines != prev_lines || ctx->out.gain_q8 != prev_gain) ? 1u : 0u;
        return;
    }

    /* Center-weighted luma blend (70% ROI + 30% mean), shifting to 50/50 under highlights,
     * plus strong screen/highlight protection whenever pixels exceed awb_sat_thresh (208). */
    const uint32_t roi_y_q8 = stats->roi_luma_q8 ? stats->roi_luma_q8 : stats->mean_luma_q8;
    const uint32_t roi_wt = (stats->saturated_pct_q8 > (6u << 8)) ? 50u : 70u;
    const uint32_t meas_q8 = (uint32_t)(((uint64_t)roi_y_q8 * roi_wt +
                                         (uint64_t)stats->mean_luma_q8 * (100u - roi_wt)) / 100ULL);
    uint32_t target_q8 = ctx->caps.ae_target_luma << 8;
    if (stats->saturated_pct_q8 > (1u << 8)) {
        uint32_t pullback_q8 = (stats->saturated_pct_q8 - (1u << 8)) * 4u;
        if (pullback_q8 > (64u << 8)) pullback_q8 = (64u << 8);
        if (target_q8 > pullback_q8 + (36u << 8)) {
            target_q8 -= pullback_q8;
        } else if (target_q8 > (36u << 8)) {
            target_q8 = (36u << 8);
        }
    }
    const uint32_t deadband_q8 = ctx->caps.ae_deadband << 8;
    const uint32_t exit_deadband_q8 = deadband_q8 + (deadband_q8 >> 1);
    const uint32_t err_q8 = AbsDiffU32(meas_q8, target_q8);
    const uint32_t hard_clip_active = (stats->saturated_pct_q8 >= (10u << 8)) ? 1u : 0u;

    if (!hard_clip_active && err_q8 <= deadband_q8) {
        ctx->ae_stable_frames++;
        ctx->ae_out_of_band_frames = 0u;
        ctx->ae_prev_err_sign = 0;
        ctx->out.ae_converged = 1u;
        return;
    }

    /* Schmitt-trigger hysteresis: hold converged if error stays inside 1.5x deadband briefly */
    if (!hard_clip_active && ctx->out.ae_converged && err_q8 <= exit_deadband_q8 && ctx->ae_out_of_band_frames < 2u) {
        ctx->ae_out_of_band_frames++;
        return;
    }

    ctx->ae_stable_frames = 0u;
    ctx->ae_out_of_band_frames = 0u;
    ctx->out.ae_converged = 0u;

    const int32_t err_sign = (!hard_clip_active && meas_q8 < target_q8) ? 1 : -1;
    uint32_t eff_damp_q8 = ctx->caps.ae_damp_q8;
    if (ctx->ae_prev_err_sign != 0 && ctx->ae_prev_err_sign != err_sign && err_q8 <= (deadband_q8 * 2u)) {
        /* Anti-hunting: halve step damping when crossing target near deadband */
        eff_damp_q8 = (eff_damp_q8 > 32u) ? (eff_damp_q8 >> 1) : 16u;
    }
    ctx->ae_prev_err_sign = err_sign;

    const uint32_t safe_meas_q8 = (meas_q8 >= DADA_3A_Q8_ONE) ? meas_q8 : DADA_3A_Q8_ONE;
    uint32_t raw_ratio_q8 = ClampU32((uint32_t)(((uint64_t)target_q8 << 8) / safe_meas_q8),
                                     AAA_AE_RATIO_MIN_Q8, AAA_AE_RATIO_MAX_Q8);
    if (hard_clip_active && raw_ratio_q8 > 212u) {
        /* Bright screen/window (>=10% pixels >=208) in dark room: actively dial EV down */
        raw_ratio_q8 = 212u;
    } else if (stats->saturated_pct_q8 >= (5u << 8) && raw_ratio_q8 > DADA_3A_Q8_ONE) {
        /* >=5% highlights already near ceiling: never raise exposure further */
        raw_ratio_q8 = DADA_3A_Q8_ONE;
    }
    const int64_t delta_q8 = (int64_t)raw_ratio_q8 - (int64_t)DADA_3A_Q8_ONE;
    const int64_t damped_delta = (delta_q8 * (int64_t)eff_damp_q8) / 256;
    const uint32_t eff_ratio_q8 = ClampU32((uint32_t)((int64_t)DADA_3A_Q8_ONE + damped_delta),
                                           AAA_AE_RATIO_MIN_Q8, AAA_AE_RATIO_MAX_Q8);

    const uint64_t min_ev = (uint64_t)ctx->caps.exp_lines_min * (uint64_t)ctx->caps.gain_q8_min;
    const uint64_t max_ev = (uint64_t)ctx->caps.exp_lines_max * (uint64_t)ctx->caps.gain_q8_max;
    uint64_t new_ev;
    if (ctx->ae_ev_q8 > ((~0ULL) / (uint64_t)eff_ratio_q8)) {
        const uint64_t ev_div256 = ctx->ae_ev_q8 >> 8;
        new_ev = (ev_div256 <= ((~0ULL) / (uint64_t)eff_ratio_q8))
                     ? (ev_div256 * (uint64_t)eff_ratio_q8)
                     : max_ev;
    } else {
        new_ev = (ctx->ae_ev_q8 * (uint64_t)eff_ratio_q8) >> 8;
    }
    if (new_ev == ctx->ae_ev_q8) {
        if (raw_ratio_q8 > DADA_3A_Q8_ONE) {
            new_ev = (max_ev >= (uint64_t)ctx->caps.gain_q8_min &&
                      ctx->ae_ev_q8 <= max_ev - (uint64_t)ctx->caps.gain_q8_min)
                         ? (ctx->ae_ev_q8 + (uint64_t)ctx->caps.gain_q8_min)
                         : max_ev;
        } else {
            new_ev = (ctx->ae_ev_q8 > min_ev + (uint64_t)ctx->caps.gain_q8_min)
                         ? (ctx->ae_ev_q8 - (uint64_t)ctx->caps.gain_q8_min)
                         : min_ev;
        }
    }
    new_ev = ClampU64(new_ev, min_ev, max_ev);
    ctx->ae_ev_q8 = new_ev;

    /* Split EV into (exp_lines, gain_q8): maximize exposure lines before raising gain */
    const uint64_t lines_at_min_gain = new_ev / (uint64_t)ctx->caps.gain_q8_min;
    uint32_t next_lines;
    uint32_t next_gain;
    if (lines_at_min_gain <= (uint64_t)ctx->caps.exp_lines_max) {
        next_lines = ClampU32((uint32_t)lines_at_min_gain, ctx->caps.exp_lines_min, ctx->caps.exp_lines_max);
        next_gain = ctx->caps.gain_q8_min;
    } else {
        next_lines = ctx->caps.exp_lines_max;
        next_gain = (uint32_t)ClampU64(new_ev / (uint64_t)next_lines,
                                       ctx->caps.gain_q8_min, ctx->caps.gain_q8_max);
    }

    ctx->out.exp_lines = next_lines;
    ctx->out.gain_q8 = next_gain;
    ctx->out.exposure_changed = (next_lines != prev_lines || next_gain != prev_gain) ? 1u : 0u;
}

static void StepAwb(DADA_3A_CONTEXT *ctx, const DADA_3A_STATS *stats) {
    const uint32_t prev_r = ctx->out.gain_r_q8;
    const uint32_t prev_g = ctx->out.gain_g_q8;
    const uint32_t prev_b = ctx->out.gain_b_q8;
    ctx->out.wb_changed = 0u;

    if (ctx->manual.awb_mode == DADA_3A_MODE_OFF || ctx->manual.awb_mode == DADA_3A_MODE_LOCKED) {
        ctx->out.awb_converged = 1u;
        return;
    }

    if (ctx->manual.awb_mode == DADA_3A_MODE_MANUAL) {
        ctx->out.gain_r_q8 = ClampU32(ctx->manual.manual_gain_r_q8, AAA_AWB_GAIN_MIN_Q8, AAA_AWB_GAIN_MAX_Q8);
        ctx->out.gain_g_q8 = ClampU32(ctx->manual.manual_gain_g_q8, AAA_AWB_GAIN_MIN_Q8, AAA_AWB_GAIN_MAX_Q8);
        ctx->out.gain_b_q8 = ClampU32(ctx->manual.manual_gain_b_q8, AAA_AWB_GAIN_MIN_Q8, AAA_AWB_GAIN_MAX_Q8);
        ctx->out.color_temp_k = Dada3aEstimateColorTempK(ctx->out.gain_r_q8, ctx->out.gain_b_q8);
        BuildCalibratedCcm(ctx->out.gain_r_q8, ctx->out.gain_b_q8, ctx->out.ccm_q10);
        ctx->out.awb_converged = 1u;
        ctx->out.wb_changed = (ctx->out.gain_r_q8 != prev_r || ctx->out.gain_g_q8 != prev_g || ctx->out.gain_b_q8 != prev_b) ? 1u : 0u;
        return;
    }

    /* Saturation / clipped-frame guard: hold previous WB gains safely */
    if (stats->valid_pixels == 0u || stats->saturated_pct_q8 > AAA_SAT_GUARD_PCT_Q8 ||
        stats->avg_r_q8 == 0u || stats->avg_g_q8 == 0u || stats->avg_b_q8 == 0u) {
        ctx->out.awb_converged = 1u;
        return;
    }

    const uint32_t safe_r = (stats->avg_r_q8 >= DADA_3A_Q8_ONE) ? stats->avg_r_q8 : DADA_3A_Q8_ONE;
    const uint32_t safe_b = (stats->avg_b_q8 >= DADA_3A_Q8_ONE) ? stats->avg_b_q8 : DADA_3A_Q8_ONE;

    uint64_t tgt_r;
    uint64_t tgt_b;

    if (ctx->awb_closed_loop) {
        /* Closed-loop feedback on already-balanced NV12 output: adjust relative to prev_r/prev_b */
        const uint32_t dead_r = (safe_r >> 5) + 1u;
        const uint32_t dead_b = (safe_b >> 5) + 1u;
        tgt_r = (AbsDiffU32(stats->avg_g_q8, safe_r) <= dead_r)
                    ? (uint64_t)prev_r
                    : (((uint64_t)prev_r * (uint64_t)stats->avg_g_q8) / (uint64_t)safe_r);
        tgt_b = (AbsDiffU32(stats->avg_g_q8, safe_b) <= dead_b)
                    ? (uint64_t)prev_b
                    : (((uint64_t)prev_b * (uint64_t)stats->avg_g_q8) / (uint64_t)safe_b);
    } else {
        /* Open-loop gray-world WB on raw / uncalibrated sensor stats + optional EEPROM ratio */
        tgt_r = ((uint64_t)stats->avg_g_q8 << 8) / safe_r;
        tgt_b = ((uint64_t)stats->avg_g_q8 << 8) / safe_b;

        if (ctx->cal.valid) {
            if (ctx->cal.rg_ratio_q8 > 0u && ctx->cal.golden_rg_q8 > 0u) {
                tgt_r = (tgt_r * (uint64_t)ctx->cal.golden_rg_q8) / (uint64_t)ctx->cal.rg_ratio_q8;
            }
            if (ctx->cal.bg_ratio_q8 > 0u && ctx->cal.golden_bg_q8 > 0u) {
                tgt_b = (tgt_b * (uint64_t)ctx->cal.golden_bg_q8) / (uint64_t)ctx->cal.bg_ratio_q8;
            }
        }
    }

    const uint32_t clamped_r = (uint32_t)ClampU64(tgt_r, AAA_AWB_GAIN_MIN_Q8, AAA_AWB_GAIN_MAX_Q8);
    const uint32_t clamped_b = (uint32_t)ClampU64(tgt_b, AAA_AWB_GAIN_MIN_Q8, AAA_AWB_GAIN_MAX_Q8);
    uint32_t damp = ctx->caps.awb_damp_q8;
    if (ctx->awb_closed_loop && ctx->out.frame_count < 3u && damp < 144u) {
        /* Fast initial lock during first 3 closed-loop frames so brief preview/still bursts settle rapidly */
        damp = 144u;
    }
    const uint32_t inv_damp = DADA_3A_Q8_ONE - damp;

    const uint32_t next_r = (uint32_t)(((uint64_t)prev_r * inv_damp + (uint64_t)clamped_r * damp + 128ULL) >> 8);
    const uint32_t next_b = (uint32_t)(((uint64_t)prev_b * inv_damp + (uint64_t)clamped_b * damp + 128ULL) >> 8);

    ctx->out.gain_r_q8 = ClampU32(next_r, AAA_AWB_GAIN_MIN_Q8, AAA_AWB_GAIN_MAX_Q8);
    ctx->out.gain_g_q8 = DADA_3A_Q8_ONE;
    ctx->out.gain_b_q8 = ClampU32(next_b, AAA_AWB_GAIN_MIN_Q8, AAA_AWB_GAIN_MAX_Q8);

    ctx->out.color_temp_k = Dada3aEstimateColorTempK(ctx->out.gain_r_q8, ctx->out.gain_b_q8);
    BuildCalibratedCcm(ctx->out.gain_r_q8, ctx->out.gain_b_q8, ctx->out.ccm_q10);

    ctx->out.awb_converged = (AbsDiffU32(ctx->out.gain_r_q8, clamped_r) <= 6u &&
                              AbsDiffU32(ctx->out.gain_b_q8, clamped_b) <= 6u) ? 1u : 0u;
    ctx->out.wb_changed = (ctx->out.gain_r_q8 != prev_r || ctx->out.gain_g_q8 != prev_g || ctx->out.gain_b_q8 != prev_b) ? 1u : 0u;
}

static uint64_t ScaledThreshold(uint64_t val, uint64_t num, uint64_t den) {
    return (val / den) * num + ((val % den) * num) / den;
}

static void EnterFineScan(DADA_3A_CONTEXT *ctx) {
    const uint64_t bracket = (uint64_t)ctx->caps.vcm_dac_step_coarse;
    const uint64_t inf64 = (uint64_t)ctx->caps.vcm_dac_inf;
    const uint64_t mac64 = (uint64_t)ctx->caps.vcm_dac_macro;
    const uint64_t best64 = (uint64_t)ctx->af_best_dac;
    const uint32_t fine_start = (best64 > inf64 + bracket)
                                    ? (uint32_t)(best64 - bracket)
                                    : ctx->caps.vcm_dac_inf;
    const uint32_t fine_end = (best64 + bracket < mac64)
                                  ? (uint32_t)(best64 + bracket)
                                  : ctx->caps.vcm_dac_macro;

    ctx->out.af_state = DADA_AF_STATE_FINE_SCAN;
    ctx->af_scan_dac = fine_start;
    ctx->af_fine_end = fine_end;
    ctx->af_best_sharpness = 0ULL;
    ctx->af_drop_count = 0u;
    ctx->af_settle_skip = 1u;
    ctx->out.vcm_dac = fine_start;
    ctx->out.af_converged = 0u;
}

static void StepAf(DADA_3A_CONTEXT *ctx, const DADA_3A_STATS *stats) {
    const uint32_t prev_dac = ctx->out.vcm_dac;
    ctx->out.vcm_changed = 0u;

    if (!ctx->caps.has_af) {
        ctx->out.af_state = DADA_AF_STATE_FIXED_FOCUS;
        ctx->out.vcm_dac = 0u;
        ctx->out.af_converged = 1u;
        return;
    }

    if (ctx->manual.af_mode == DADA_3A_MODE_OFF) {
        ctx->out.af_state = DADA_AF_STATE_IDLE;
        ctx->out.af_converged = 1u;
        return;
    }

    if (ctx->manual.af_mode == DADA_3A_MODE_MANUAL) {
        ctx->out.vcm_dac = ClampU32(ctx->manual.manual_vcm_dac, ctx->caps.vcm_dac_min, ctx->caps.vcm_dac_max);
        ctx->out.af_state = DADA_AF_STATE_MANUAL;
        ctx->out.af_converged = 1u;
        ctx->out.vcm_changed = (ctx->out.vcm_dac != prev_dac) ? 1u : 0u;
        return;
    }

    if (ctx->manual.af_mode == DADA_3A_MODE_LOCKED) {
        ctx->out.af_state = DADA_AF_STATE_LOCKED;
        ctx->out.af_converged = 1u;
        return;
    }

    /* Normalize sharpness by mean luma so AE exposure ramps do not bias AF toward brighter frames */
    const uint32_t luma_norm_den = (stats->mean_luma_q8 > (32u << 8)) ? stats->mean_luma_q8 : (32u << 8);
    const uint64_t sharp = (stats->center_sharpness <= ((~0ULL) >> 8))
                               ? ((stats->center_sharpness << 8) / (uint64_t)luma_norm_den)
                               : (stats->center_sharpness / (uint64_t)(luma_norm_den >> 8));

    /* Wait settle frame(s) after every VCM move during COARSE/FINE scan AND immediately after
     * jumping back to af_best_dac on FINE_SCAN -> LOCKED so sharpness is always measured AFTER
     * the lens mechanically settles & exposes at ctx->out.vcm_dac. */
    if ((ctx->out.af_state == DADA_AF_STATE_COARSE_SCAN ||
         ctx->out.af_state == DADA_AF_STATE_FINE_SCAN ||
         ctx->out.af_state == DADA_AF_STATE_LOCKED) &&
        ctx->af_settle_skip > 0u) {
        ctx->af_settle_skip--;
        ctx->out.vcm_changed = 0u;
        if (ctx->out.af_state == DADA_AF_STATE_LOCKED) {
            ctx->out.af_converged = 1u;
        }
        return;
    }

    switch (ctx->out.af_state) {
    case DADA_AF_STATE_IDLE:
    case DADA_AF_STATE_MANUAL:
        ctx->out.af_state = DADA_AF_STATE_COARSE_SCAN;
        ctx->af_scan_dac = ctx->caps.vcm_dac_inf;
        ctx->af_best_dac = ctx->caps.vcm_dac_inf;
        ctx->af_best_sharpness = 0ULL;
        ctx->af_drop_count = 0u;
        ctx->af_settle_skip = 1u;
        ctx->out.vcm_dac = ctx->caps.vcm_dac_inf;
        ctx->out.af_converged = 0u;
        break;

    case DADA_AF_STATE_COARSE_SCAN:
        if (sharp > ctx->af_best_sharpness || (sharp > 0ULL && sharp == ctx->af_best_sharpness)) {
            ctx->af_best_sharpness = sharp;
            ctx->af_best_dac = ctx->out.vcm_dac;
            ctx->af_drop_count = 0u;
        } else if (ctx->af_best_sharpness > 0ULL &&
                   sharp < ScaledThreshold(ctx->af_best_sharpness, 80u, 100u)) {
            /* Require 2 consecutive coarse steps below 80% of best so a single noisy/AE-dip frame
             * can never abort the sweep before reaching the true optical peak. */
            ctx->af_drop_count++;
        } else {
            ctx->af_drop_count = 0u;
        }

        if (ctx->af_drop_count >= 2u || ctx->out.vcm_dac >= ctx->caps.vcm_dac_macro) {
            EnterFineScan(ctx);
        } else {
            uint64_t next64 = (uint64_t)ctx->out.vcm_dac + (uint64_t)ctx->caps.vcm_dac_step_coarse;
            if (next64 > (uint64_t)ctx->caps.vcm_dac_macro) next64 = (uint64_t)ctx->caps.vcm_dac_macro;
            ctx->af_scan_dac = (uint32_t)next64;
            ctx->out.vcm_dac = (uint32_t)next64;
            ctx->af_settle_skip = 1u;
        }
        break;

    case DADA_AF_STATE_FINE_SCAN:
        if (sharp > ctx->af_best_sharpness || (sharp > 0ULL && sharp == ctx->af_best_sharpness)) {
            ctx->af_best_sharpness = sharp;
            ctx->af_best_dac = ctx->out.vcm_dac;
            ctx->af_drop_count = 0u;
        } else if (ctx->af_best_sharpness > 0ULL &&
                   sharp < ScaledThreshold(ctx->af_best_sharpness, 85u, 100u)) {
            /* Require 2 consecutive drops past the fine peak before locking so 1 frame of jitter
             * never locks blurry on the edge of the fine bracket. */
            ctx->af_drop_count++;
        } else {
            ctx->af_drop_count = 0u;
        }

        if (ctx->af_drop_count >= 2u || ctx->out.vcm_dac >= ctx->af_fine_end) {
            ctx->out.vcm_dac = ctx->af_best_dac;
            ctx->out.af_best_dac = ctx->af_best_dac;
            ctx->out.af_best_sharpness = ctx->af_best_sharpness;
            /* Re-baseline lock sharpness on the first settled LOCKED frame so scan-time AE/noise
             * differences never cause an immediate false re-trigger 3 frames after locking! */
            ctx->af_lock_sharpness = 0ULL;
            ctx->af_lock_luma_q8 = stats->mean_luma_q8;
            ctx->af_scene_change_count = 0u;
            /* Allow 2 settle frames for VCM to return from af_fine_end -> af_best_dac before
             * LOCKED monitors for scene changes (eliminates focus-then-blurry re-trigger!). */
            ctx->af_settle_skip = 2u;
            ctx->out.af_state = DADA_AF_STATE_LOCKED;
            ctx->out.af_converged = 1u;
        } else {
            uint64_t next64 = (uint64_t)ctx->out.vcm_dac + (uint64_t)ctx->caps.vcm_dac_step_fine;
            if (next64 > (uint64_t)ctx->af_fine_end) next64 = (uint64_t)ctx->af_fine_end;
            ctx->af_scan_dac = (uint32_t)next64;
            ctx->out.vcm_dac = (uint32_t)next64;
            ctx->af_settle_skip = 1u;
        }
        break;

    case DADA_AF_STATE_LOCKED: {
        ctx->out.af_converged = 1u;
        if (ctx->af_lock_sharpness == 0ULL) {
            ctx->af_lock_sharpness = (sharp > 0ULL) ? sharp : 1ULL;
            ctx->af_lock_luma_q8 = stats->mean_luma_q8;
            ctx->af_scene_change_count = 0u;
            break;
        }
        uint32_t sharp_changed = 0u;
        {
            const uint64_t low_th = ScaledThreshold(ctx->af_lock_sharpness, AAA_AF_SCENE_DROP_NUM, AAA_AF_SCENE_DROP_DEN);
            const uint64_t high_th = ScaledThreshold(ctx->af_lock_sharpness, AAA_AF_SCENE_RISE_NUM, AAA_AF_SCENE_RISE_DEN);
            if (sharp < low_th || sharp > high_th) {
                sharp_changed = 1u;
            }
        }
        const uint32_t luma_delta = AbsDiffU32(stats->mean_luma_q8, ctx->af_lock_luma_q8);
        const uint32_t luma_pct_th = (uint32_t)(((uint64_t)ctx->af_lock_luma_q8 * 38ULL) / 100ULL);
        const uint32_t luma_thresh = (luma_pct_th > (40u << 8)) ? luma_pct_th : (40u << 8);
        const uint32_t luma_changed = (ctx->af_lock_luma_q8 > 0u && luma_delta > luma_thresh) ? 1u : 0u;

        if (sharp_changed || luma_changed) {
            /* Do not hunt continuously in pitch-dark featureless scenes (Y < 24 and tiny sharpness) */
            if (stats->mean_luma_q8 < (24u << 8) && stats->center_sharpness < 400ULL && !luma_changed) {
                ctx->af_scene_change_count = 0u;
            } else {
                const uint32_t need_frames = (ctx->lens_id == DADA_LENS_TELE3X) ? 18u : 6u;
                ctx->af_scene_change_count++;
                if (ctx->af_scene_change_count >= need_frames) {
                    (void)Dada3aTriggerAf(ctx);
                }
            }
        } else {
            ctx->af_scene_change_count = 0u;
        }
        break;
    }

    default:
        ctx->out.af_state = DADA_AF_STATE_COARSE_SCAN;
        ctx->af_scan_dac = ctx->caps.vcm_dac_inf;
        ctx->af_best_dac = ctx->caps.vcm_dac_inf;
        ctx->af_best_sharpness = 0ULL;
        ctx->af_drop_count = 0u;
        ctx->out.vcm_dac = ctx->caps.vcm_dac_inf;
        ctx->out.af_converged = 0u;
        break;
    }

    ctx->out.vcm_changed = (ctx->out.vcm_dac != prev_dac) ? 1u : 0u;
}

int Dada3aStepEx(DADA_3A_CONTEXT *ctx, const DADA_3A_STATS *stats,
                 uint32_t step_flags, DADA_3A_OUTPUT *out) {
    if (!ctx || !ctx->initialized || !stats) return -1;

    if ((step_flags & DADA_3A_STEP_HOLDOFF_AE_AWB) == 0u) {
        StepAe(ctx, stats);
        StepAwb(ctx, stats);
    } else {
        ctx->out.exposure_changed = 0u;
        ctx->out.wb_changed = 0u;
    }

    if ((step_flags & DADA_3A_STEP_HOLDOFF_AF) == 0u) {
        StepAf(ctx, stats);
    } else {
        ctx->out.vcm_changed = 0u;
    }

    ctx->out.mean_luma_q8 = stats->mean_luma_q8;
    ctx->out.sharpness = stats->center_sharpness;
    if ((step_flags & DADA_3A_STEP_HOLDOFF_AE_AWB) == 0u) {
        ctx->out.frame_count++;
    }
    if (out) {
        *out = ctx->out;
    }
    return 0;
}

int Dada3aStep(DADA_3A_CONTEXT *ctx, const DADA_3A_STATS *stats, DADA_3A_OUTPUT *out) {
    return Dada3aStepEx(ctx, stats, 0u, out);
}

void Dada3aGetLastTelemetry(const DADA_3A_CONTEXT *ctx,
                            uint32_t *out_mean_luma_q8,
                            uint64_t *out_sharpness) {
    if (out_mean_luma_q8) *out_mean_luma_q8 = (ctx && ctx->initialized) ? ctx->out.mean_luma_q8 : 0u;
    if (out_sharpness) *out_sharpness = (ctx && ctx->initialized) ? ctx->out.sharpness : 0ULL;
}

int Dada3aBuildHwIqParams(const DADA_3A_CONTEXT *ctx, DADA_3A_HW_IQ_PARAMS *out_iq) {
    if (!ctx || !ctx->initialized || !out_iq) return -1;
    AAA_MEMSET(out_iq, 0, sizeof(*out_iq));

    out_iq->gain_r_q8 = ctx->out.gain_r_q8 ? ctx->out.gain_r_q8 : DADA_3A_Q8_ONE;
    out_iq->gain_g_q8 = ctx->out.gain_g_q8 ? ctx->out.gain_g_q8 : DADA_3A_Q8_ONE;
    out_iq->gain_b_q8 = ctx->out.gain_b_q8 ? ctx->out.gain_b_q8 : DADA_3A_Q8_ONE;
    /* Apply gentle low-light digital gain ONLY above 16x analog (4096..6144 Q8 -> 1.0x..1.5x in OFE;
     * up to 1.85x for f/2.2 Ultrawide S5KJN1) so 13-bit signed OFE matrix never saturates 4090. */
    {
        uint32_t dg_q8 = DADA_3A_Q8_ONE;
        const uint32_t dg_cap = (ctx->lens_id == DADA_LENS_ULTRA) ? 474u : 384u;
        if (ctx->out.gain_q8 > 4096u) {
            dg_q8 = (uint32_t)(((uint64_t)ctx->out.gain_q8 * 256ULL) / 4096ULL);
            if (dg_q8 > dg_cap) dg_q8 = dg_cap;
        }
        out_iq->digital_gain_q8 = dg_q8;
    }
    AAA_MEMCPY(out_iq->ccm_q10, ctx->out.ccm_q10, sizeof(out_iq->ccm_q10));
    out_iq->color_temp_k = ctx->out.color_temp_k ? ctx->out.color_temp_k : 5000u;
    out_iq->mean_luma_q8 = ctx->out.mean_luma_q8;
    out_iq->sharpness = ctx->out.sharpness;
    return 0;
}

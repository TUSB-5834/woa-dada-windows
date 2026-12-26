/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Portable C11 3A (AE / AWB / AF) Control Loops for Xiaomi 15 (dada).
 *
 * Zero heap allocations, zero floating-point math, zero OS dependencies:
 * runs identically in host ASan/UBSan tests and inside Windows kernel dada_isp.sys.
 */
#pragma once

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Lens IDs matching SPEC.md Section 3 & 4.1.1 (compatible with sensor_desc.h in either include order) */
#if defined(__has_include)
#  if __has_include("sensor_desc.h")
#    include "sensor_desc.h"
#    define DADA_3A_HAVE_LENS_ENUM 1
#  endif
#endif
#ifndef DADA_3A_HAVE_LENS_ENUM
#  ifndef DADA_LENS_WIDE
#    define DADA_LENS_WIDE            0u /* OVX9100 + AK7316 VCM + AK7323 (SSC APOIS) */
#    define DADA_LENS_TELE3X          1u /* S5KJN5  + GT9764V VCM + BU24619 (Apps OIS) */
#    define DADA_LENS_ULTRA           2u /* S5KJN1  + fixed focus */
#    define DADA_LENS_FRONT           3u /* OV32B40 + fixed focus */
#    define DADA_LENS_COUNT           4u
#  endif
#endif

/* 3A loop operating modes */
#define DADA_3A_MODE_OFF              0u
#define DADA_3A_MODE_AUTO             1u
#define DADA_3A_MODE_MANUAL           2u
#define DADA_3A_MODE_LOCKED           3u

/* AF state machine states */
#define DADA_AF_STATE_IDLE            0u
#define DADA_AF_STATE_COARSE_SCAN     1u
#define DADA_AF_STATE_FINE_SCAN       2u
#define DADA_AF_STATE_LOCKED          3u
#define DADA_AF_STATE_FIXED_FOCUS     4u
#define DADA_AF_STATE_MANUAL          5u

/* Fixed-point scale constants */
#define DADA_3A_Q8_ONE                256u  /* 1.0x in Q8.8 */
#define DADA_3A_Q10_ONE               1024  /* 1.0 in Q10 */

typedef struct _DADA_3A_LENS_CAPS {
    uint32_t lens_id;
    uint32_t has_af;

    /* VCM DAC bounds (0..4095 for AK7316 12-bit, 0..1023 for GT9764V 10-bit) */
    uint32_t vcm_dac_min;
    uint32_t vcm_dac_max;
    uint32_t vcm_dac_inf;
    uint32_t vcm_dac_macro;
    uint32_t vcm_dac_step_coarse;
    uint32_t vcm_dac_step_fine;

    /* Sensor exposure & analog gain bounds (gain in Q8.8: 256 = 1.0x) */
    uint32_t exp_lines_min;
    uint32_t exp_lines_max;
    uint32_t exp_lines_default;
    uint32_t gain_q8_min;
    uint32_t gain_q8_max;
    uint32_t gain_q8_default;

    /* AE / AWB tuning parameters */
    uint32_t ae_target_luma;   /* 0..255 target luma (default ~118) */
    uint32_t ae_deadband;      /* +/- deadband around target luma (default ~8) */
    uint32_t ae_damp_q8;       /* Damping factor in Q8 (e.g. 96 = 0.375) */
    uint32_t awb_damp_q8;      /* Temporal EMA factor in Q8 (e.g. 64 = 0.25) */
    uint32_t awb_sat_thresh;   /* Luma threshold above which pixels are clipped (default 240) */
} DADA_3A_LENS_CAPS;

typedef struct _DADA_3A_EEPROM_CAL {
    uint32_t valid;            /* Non-zero if EEPROM WB/AF calibration is populated */
    uint32_t rg_ratio_q8;      /* Unit R/G in Q8.8 */
    uint32_t bg_ratio_q8;      /* Unit B/G in Q8.8 */
    uint32_t golden_rg_q8;     /* Golden reference R/G in Q8.8 */
    uint32_t golden_bg_q8;     /* Golden reference B/G in Q8.8 */
    uint32_t vcm_inf_dac;      /* Optional calibrated infinity DAC (0 = use default) */
    uint32_t vcm_macro_dac;    /* Optional calibrated macro DAC (0 = use default) */
} DADA_3A_EEPROM_CAL;

typedef struct _DADA_3A_STATS {
    uint32_t mean_luma_q8;     /* Global mean Y in Q8 (0..65280) */
    uint32_t roi_luma_q8;      /* Center ROI mean Y in Q8 (0..65280) */
    uint64_t center_sharpness; /* Tenengrad gradient energy over center ROI (Q8 per pixel) */
    uint32_t avg_r_q8;         /* Mean R channel over valid non-saturated pixels (Q8) */
    uint32_t avg_g_q8;         /* Mean G channel over valid non-saturated pixels (Q8) */
    uint32_t avg_b_q8;         /* Mean B channel over valid non-saturated pixels (Q8) */
    uint32_t valid_pixels;     /* Non-saturated, non-black pixel count used for AWB */
    uint32_t saturated_pct_q8; /* Percentage of saturated pixels in Q8 (0..25600 = 0..100%) */
} DADA_3A_STATS;

typedef struct _DADA_3A_MANUAL_CTRL {
    uint32_t ae_mode;
    uint32_t awb_mode;
    uint32_t af_mode;
    uint32_t manual_exp_lines;
    uint32_t manual_gain_q8;
    uint32_t manual_gain_r_q8;
    uint32_t manual_gain_g_q8;
    uint32_t manual_gain_b_q8;
    uint32_t manual_vcm_dac;
    uint32_t af_trigger;
} DADA_3A_MANUAL_CTRL;

typedef struct _DADA_3A_OUTPUT {
    uint32_t exp_lines;
    uint32_t gain_q8;
    uint32_t exposure_changed;

    uint32_t gain_r_q8;
    uint32_t gain_g_q8;
    uint32_t gain_b_q8;
    int32_t  ccm_q10[9];
    uint32_t wb_changed;

    uint32_t vcm_dac;
    uint32_t vcm_changed;
    uint32_t af_state;
    uint32_t af_best_dac;
    uint64_t af_best_sharpness;

    uint32_t ae_converged;
    uint32_t awb_converged;
    uint32_t af_converged;
    uint32_t frame_count;

    /* Latest frame telemetry & estimated CCT (consumed by icp_pas.c / 3A IOCTL) */
    uint32_t mean_luma_q8;
    uint32_t color_temp_k;
    uint64_t sharpness;
} DADA_3A_OUTPUT;

typedef struct _DADA_3A_HW_IQ_PARAMS {
    uint32_t gain_r_q8;
    uint32_t gain_g_q8;
    uint32_t gain_b_q8;
    uint32_t digital_gain_q8;
    int32_t  ccm_q10[9];
    uint32_t color_temp_k;
    uint32_t mean_luma_q8;
    uint64_t sharpness;
} DADA_3A_HW_IQ_PARAMS;

typedef struct _DADA_3A_CONTEXT {
    uint32_t initialized;
    uint32_t lens_id;
    DADA_3A_LENS_CAPS caps;
    DADA_3A_EEPROM_CAL cal;
    DADA_3A_MANUAL_CTRL manual;
    DADA_3A_OUTPUT out;

    /* Internal AE state */
    uint64_t ae_ev_q8;
    uint32_t ae_stable_frames;

    /* Internal AF hill-climb state */
    uint32_t af_scan_dac;
    uint32_t af_fine_end;
    uint32_t af_best_dac;
    uint64_t af_best_sharpness;
    uint64_t af_lock_sharpness;
    uint32_t af_drop_count;
    uint32_t af_scene_change_count;
    uint32_t af_settle_skip;

    /* Extended FPS, hysteresis, closed-loop AWB, and CAF scene-change state */
    uint32_t fps;
    uint32_t awb_closed_loop;
    int32_t  ae_prev_err_sign;
    uint32_t ae_out_of_band_frames;
    uint32_t af_lock_luma_q8;
} DADA_3A_CONTEXT;

/* Query default hardware capabilities for a lens (30 fps baseline; 0 = OK, <0 = invalid lens_id). */
int Dada3aGetDefaultLensCaps(uint32_t lens_id, DADA_3A_LENS_CAPS *out_caps);

/* Query per-lens calibrated D65 starting WB gains in Q8 (256 = 1.0x) to eliminate frame-0 Bayer green cast. */
int Dada3aGetDefaultD65Gains(uint32_t lens_id,
                             uint32_t *out_gain_r_q8,
                             uint32_t *out_gain_g_q8,
                             uint32_t *out_gain_b_q8);

/* Seed initial 3A state (e.g. cold D65 defaults or preview->still carry-over) and rebuild CCM/CCT.
 * Passing 0 for any parameter keeps the current value for that field. */
int Dada3aSeedState(DADA_3A_CONTEXT *ctx,
                    uint32_t exp_lines, uint32_t gain_q8,
                    uint32_t gain_r_q8, uint32_t gain_g_q8, uint32_t gain_b_q8,
                    uint32_t vcm_dac);

/* Query hardware capabilities clamped to a specific frame rate (e.g. 60 fps <= 16.6ms vs 30 fps <= 33.3ms). */
int Dada3aGetLensCapsForFps(uint32_t lens_id, uint32_t fps, DADA_3A_LENS_CAPS *out_caps);

/* Clamp an exposure line count to the per-lens frame-time ceiling for the requested FPS (0 -> 30 fps). */
uint32_t Dada3aClampExpLinesForFps(uint32_t lens_id, uint32_t fps, uint32_t exp_lines);

/* Initialize 3A context with zero heap allocations (opt_caps/opt_cal may be NULL). */
int Dada3aInit(DADA_3A_CONTEXT *ctx, uint32_t lens_id,
               const DADA_3A_LENS_CAPS *opt_caps,
               const DADA_3A_EEPROM_CAL *opt_cal);

/* Reconfigure active AE exposure ceiling for a stream FPS (e.g. 60 fps <= 16.6ms, 30 fps <= 33.3ms). */
int Dada3aConfigureFps(DADA_3A_CONTEXT *ctx, uint32_t fps);

/* Enable/disable closed-loop AWB mode (for post-WB NV12 stats from HW ISP / SW demosaic). */
int Dada3aSetClosedLoopAwb(DADA_3A_CONTEXT *ctx, uint32_t enable);

/* Update manual / mode controls (clamps values safely to lens bounds). */
int Dada3aSetManual(DADA_3A_CONTEXT *ctx, const DADA_3A_MANUAL_CTRL *manual);

/* Trigger a fresh coarse-to-fine AF scan (no-op for fixed-focus or manual AF). */
int Dada3aTriggerAf(DADA_3A_CONTEXT *ctx);

/* Compute AE/AWB/AF statistics directly from an NV12 frame (Y + interleaved UV). */
int Dada3aAnalyzeNv12(const uint8_t *y_plane, uint32_t y_stride,
                      const uint8_t *uv_plane, uint32_t uv_stride,
                      uint32_t width, uint32_t height,
                      uint8_t sat_thresh, DADA_3A_STATS *out_stats);

/* Compute AE/AF (and neutral-chroma) statistics from a Y-only luma buffer. */
int Dada3aAnalyzeLuma(const uint8_t *y_plane, uint32_t y_stride,
                      uint32_t width, uint32_t height,
                      uint8_t sat_thresh, DADA_3A_STATS *out_stats);

/* Flags for Dada3aStepEx(): selectively hold off AE/AWB or AF while the other runs at full rate. */
#define DADA_3A_STEP_HOLDOFF_AE_AWB   0x01u
#define DADA_3A_STEP_HOLDOFF_AF       0x02u

/* Advance AE, AWB, and AF control loops by one frame. */
int Dada3aStep(DADA_3A_CONTEXT *ctx, const DADA_3A_STATS *stats, DADA_3A_OUTPUT *out);

/* Advance selected 3A control loops by one frame (0 flags == Dada3aStep). */
int Dada3aStepEx(DADA_3A_CONTEXT *ctx, const DADA_3A_STATS *stats,
                 uint32_t step_flags, DADA_3A_OUTPUT *out);

/* Estimate correlated color temperature (Kelvin, 2800..7500K) from Q8 R/B WB gains. */
uint32_t Dada3aEstimateColorTempK(uint32_t gain_r_q8, uint32_t gain_b_q8);

/* Read latest MeanLumaQ8 & Sharpness telemetry for DADA_ISP_3A_CTRL_IOCTL. */
void Dada3aGetLastTelemetry(const DADA_3A_CONTEXT *ctx,
                            uint32_t *out_mean_luma_q8,
                            uint64_t *out_sharpness);

/* Export Q8 WB gains, digital gain, and unity-sum Q10 CCM for IPE0/OFE HW IQ settings. */
int Dada3aBuildHwIqParams(const DADA_3A_CONTEXT *ctx, DADA_3A_HW_IQ_PARAMS *out_iq);

#ifdef __cplusplus
}
#endif

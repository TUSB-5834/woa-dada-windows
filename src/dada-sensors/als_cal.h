/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_SENSORS_ALS_CAL_H
#define DADA_SENSORS_ALS_CAL_H

#include "abi.h"

/* Xiaomi 15 (dada) Behind-OLED (BOLED) TCS3720 screen self-emission compensation.
 * Pure integer / 64-bit fixed-point implementation safe for freestanding ARM64 Windows kernel,
 * Win32 service, and Linux ASan/UBSan unit tests. */

#define DADA_ALS_DEFAULT_CENTER_X 601u
#define DADA_ALS_DEFAULT_CENTER_Y 280u
#define DADA_ALS_PANEL_WIDTH      1200u
#define DADA_ALS_PANEL_HEIGHT     2670u
#define DADA_ALS_PANEL_PITCH      4800u

typedef struct {
    ds_u32 Initialized;
    ds_u32 PrevLeakMilliLux;
    ds_u32 HoldSamples;
    ds_u32 PwmSkipCount;
    ds_u32 Ring[3];
    ds_u32 RingCount;
    ds_u32 RingIndex;
    ds_u32 FilteredMilliLux;
} DADA_ALS_FILTER_STATE;

void DadaAlsInitDefaultCal(DADA_ALS_CAL_DATA *cal);
int DadaAlsValidateCal(const DADA_ALS_CAL_DATA *cal);
int DadaAlsParseCaliJson(const char *json, ds_u32 len, DADA_ALS_CAL_DATA *cal);
int DadaAlsParseCoefJson(const char *json, ds_u32 len, DADA_ALS_CAL_DATA *cal);

ds_u32 DadaAlsBrightnessToDbv(ds_u32 brightness_percent, ds_u32 display_on);

void DadaAlsSampleFramebufferLinearRgb(
    const ds_u8 *fb_top,
    ds_u32 fb_rows,
    ds_u32 pitch,
    ds_u32 width,
    ds_u32 center_x,
    ds_u32 center_y,
    ds_u32 out_rgb_q16[3],
    ds_u32 *out_preview_rgb12);

void DadaAlsInterpolateLeakage(
    const DADA_ALS_CAL_DATA *cal,
    ds_u32 dbv,
    const ds_u32 rgb_q16[3],
    ds_u32 out_leak_milli[4]);

void DadaAlsComputeRawAndCompLux(
    const DADA_ALS_CAL_DATA *cal,
    const ds_u32 meas_ch_milli[4],
    const ds_u32 leak_ch_milli[4],
    ds_u32 *out_raw_mlux,
    ds_u32 *out_leak_mlux,
    ds_u32 *out_comp_mlux);

ds_u32 DadaAlsCompensateScalarLux(
    const DADA_ALS_CAL_DATA *cal,
    ds_u32 raw_mlux,
    const ds_u32 leak_ch_milli[4],
    ds_u32 *out_leak_mlux);

ds_u32 DadaAlsFilterUpdate(
    DADA_ALS_FILTER_STATE *st,
    ds_u32 leak_mlux,
    ds_u32 comp_mlux,
    ds_u32 *out_hold_remaining);

#endif

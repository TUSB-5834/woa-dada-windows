/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <stddef.h>
#include "als_cal.h"

/* Precomputed (v / 255.0)^2.2 * 65536 (Q16) matching Xiaomi cwbInfo PowPara = 2.2. */
static const ds_u32 kGamma22Q16[256] = {
        0u,     0u,     2u,     4u,     7u,    11u,    17u,    24u,
       32u,    42u,    53u,    65u,    79u,    94u,   111u,   129u,
      148u,   169u,   192u,   216u,   242u,   270u,   299u,   330u,
      362u,   396u,   432u,   469u,   508u,   549u,   591u,   635u,
      681u,   729u,   779u,   830u,   883u,   938u,   995u,  1053u,
     1113u,  1175u,  1239u,  1305u,  1373u,  1443u,  1514u,  1587u,
     1663u,  1740u,  1819u,  1900u,  1983u,  2068u,  2155u,  2243u,
     2334u,  2427u,  2521u,  2618u,  2717u,  2817u,  2920u,  3024u,
     3131u,  3240u,  3350u,  3463u,  3578u,  3695u,  3813u,  3934u,
     4057u,  4182u,  4309u,  4438u,  4570u,  4703u,  4838u,  4976u,
     5116u,  5257u,  5401u,  5547u,  5695u,  5845u,  5998u,  6152u,
     6309u,  6468u,  6629u,  6792u,  6957u,  7124u,  7294u,  7466u,
     7640u,  7816u,  7994u,  8175u,  8358u,  8543u,  8730u,  8919u,
     9111u,  9305u,  9501u,  9699u,  9900u, 10103u, 10308u, 10515u,
    10724u, 10936u, 11150u, 11367u, 11585u, 11806u, 12029u, 12254u,
    12482u, 12712u, 12944u, 13179u, 13416u, 13655u, 13897u, 14140u,
    14386u, 14635u, 14886u, 15139u, 15394u, 15652u, 15912u, 16174u,
    16439u, 16706u, 16976u, 17247u, 17522u, 17798u, 18077u, 18358u,
    18642u, 18928u, 19216u, 19507u, 19800u, 20096u, 20394u, 20694u,
    20997u, 21302u, 21609u, 21919u, 22231u, 22546u, 22863u, 23183u,
    23505u, 23829u, 24156u, 24485u, 24817u, 25151u, 25488u, 25827u,
    26168u, 26512u, 26858u, 27207u, 27558u, 27912u, 28268u, 28627u,
    28988u, 29352u, 29718u, 30086u, 30457u, 30831u, 31207u, 31585u,
    31966u, 32350u, 32736u, 33124u, 33515u, 33908u, 34304u, 34703u,
    35104u, 35507u, 35913u, 36322u, 36733u, 37146u, 37563u, 37981u,
    38402u, 38826u, 39252u, 39681u, 40112u, 40546u, 40983u, 41422u,
    41863u, 42307u, 42754u, 43203u, 43655u, 44109u, 44566u, 45025u,
    45487u, 45952u, 46419u, 46889u, 47361u, 47836u, 48313u, 48794u,
    49276u, 49761u, 50249u, 50740u, 51233u, 51728u, 52227u, 52728u,
    53231u, 53737u, 54246u, 54757u, 55271u, 55788u, 56307u, 56829u,
    57353u, 57880u, 58410u, 58942u, 59477u, 60015u, 60555u, 61098u,
    61643u, 62191u, 62742u, 63296u, 63852u, 64411u, 64972u, 65536u
};

static void als_zero(void *p, size_t n) {
    ds_u8 *b = (ds_u8 *)p;
    for (size_t i = 0; i < n; i++) b[i] = 0;
}

static size_t als_strlen(const char *s) {
    size_t n = 0;
    while (s[n]) n++;
    return n;
}

static const char *als_find(const char *hay, const char *end, const char *needle) {
    size_t nl = als_strlen(needle);
    if (!nl || end < hay || (size_t)(end - hay) < nl) return 0;
    const char *limit = end - nl;
    for (const char *p = hay; p <= limit; p++) {
        size_t i = 0;
        while (i < nl && p[i] == needle[i]) i++;
        if (i == nl) return p;
    }
    return 0;
}

static int is_ws_or_sep(char c) {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == ',';
}

/* Parse signed decimal number to round(val * scale). Advances *p past parsed characters. */
static int parse_scaled_i64(const char **p, const char *end, ds_u64 scale, ds_i64 *out) {
    const char *s = *p;
    while (s < end && is_ws_or_sep(*s)) s++;
    if (s >= end) return 0;
    int neg = 0;
    if (*s == '-') { neg = 1; s++; }
    else if (*s == '+') { s++; }
    if (s >= end || *s < '0' || *s > '9') return 0;

    ds_u64 whole = 0;
    while (s < end && *s >= '0' && *s <= '9') {
        if (whole > 10000000ULL) return 0;
        whole = whole * 10u + (ds_u64)(*s - '0');
        s++;
    }
    ds_u64 frac_num = 0, frac_den = 1;
    if (s < end && *s == '.') {
        s++;
        while (s < end && *s >= '0' && *s <= '9') {
            if (frac_den <= 100000000ULL) {
                frac_num = frac_num * 10u + (ds_u64)(*s - '0');
                frac_den *= 10u;
            }
            s++;
        }
    }
    ds_u64 scaled = whole * scale + (frac_num * scale + frac_den / 2u) / frac_den;
    if (scaled > 0x7fffffffffffffffULL) return 0;
    *p = s;
    *out = neg ? -(ds_i64)scaled : (ds_i64)scaled;
    return 1;
}

static const char *find_quoted_after_key(const char *start, const char *end, const char *key, const char **qend) {
    const char *k = als_find(start, end, key);
    if (!k) return 0;
    const char *p = k + als_strlen(key);
    while (p < end && *p != ':') p++;
    if (p >= end) return 0;
    p++;
    /* Skip to "data" : "..." if this is a structured {"data": "..."} object, or direct "..." */
    const char *brace_check = p;
    while (brace_check < end && (*brace_check == ' ' || *brace_check == '\t' || *brace_check == '\r' || *brace_check == '\n')) {
        brace_check++;
    }
    if (brace_check < end && *brace_check == '{') {
        const char *close_b = als_find(brace_check, end, "}");
        if (!close_b) return 0;
        const char *d = als_find(brace_check, close_b, "\"data\"");
        if (!d) return 0;
        p = d + 6;
        while (p < close_b && *p != ':') p++;
        if (p >= close_b) return 0;
        p++;
    }
    while (p < end && *p != '"') p++;
    if (p >= end) return 0;
    p++;
    const char *q = p;
    while (q < end && *q != '"') q++;
    if (q >= end) return 0;
    *qend = q;
    return p;
}

static int parse_curve_array(
    const char *scope,
    const char *end,
    const char *name,
    ds_u16 *dbv_io,
    ds_u32 *count_io,
    ds_u32 out_rows[DADA_ALS_MAX_DBV_KNOTS][4])
{
    const char *k = als_find(scope, end, name);
    if (!k) return 0;
    const char *p = k + als_strlen(name);
    while (p < end && *p != '[') p++;
    if (p >= end) return 0;
    p++;
    const char *arr_end = als_find(p, end, "]");
    if (!arr_end) return 0;

    ds_u32 idx = 0;
    while (p < arr_end) {
        while (p < arr_end && *p != '"') p++;
        if (p >= arr_end) break;
        p++;
        const char *qe = p;
        while (qe < arr_end && *qe != '"') qe++;
        if (qe >= arr_end || idx >= DADA_ALS_MAX_DBV_KNOTS) return 0;

        const char * cur = p;
        ds_i64 vals[5] = { 0 };
        for (int c = 0; c < 5; c++) {
            if (!parse_scaled_i64(&cur, qe, c == 0 ? 1u : 1000u, &vals[c])) return 0;
            if (vals[c] < 0) return 0;
        }
        if (vals[0] > 4095 || (idx > 0 && (ds_u16)vals[0] <= dbv_io[idx - 1])) return 0;
        if (*count_io == 0) {
            dbv_io[idx] = (ds_u16)vals[0];
        } else if (idx >= *count_io || dbv_io[idx] != (ds_u16)vals[0]) {
            return 0;
        }
        for (int c = 0; c < 4; c++) {
            out_rows[idx][c] = vals[c + 1] > 2000000000LL ? 2000000000u : (ds_u32)vals[c + 1];
        }
        idx++;
        p = qe + 1;
    }
    if (idx < 2) return 0;
    if (*count_io == 0) *count_io = idx;
    return idx == *count_io;
}

void DadaAlsInitDefaultCal(DADA_ALS_CAL_DATA *cal) {
    if (!cal) return;
    als_zero(cal, sizeof(*cal));
    cal->Version = DADA_ALS_CAL_VERSION;
    cal->CenterX = DADA_ALS_DEFAULT_CENTER_X;
    cal->CenterY = DADA_ALS_DEFAULT_CENTER_Y;
    for (int i = 0; i < 4; i++) cal->ScaleChQ20[i] = 1048576u;
    /* Xiaomi 15 (dada) sm8750_tcs3720_fb.json ODM default lux matrix:
     * [0.03893668, -0.03239526, 0.050423668, -0.068035743] in Q24. */
    cal->LuxCoefQ24[0] = 653249;
    cal->LuxCoefQ24[1] = -543502;
    cal->LuxCoefQ24[2] = 845969;
    cal->LuxCoefQ24[3] = -1141450;
}

int DadaAlsValidateCal(const DADA_ALS_CAL_DATA *cal) {
    if (!cal || cal->Version != DADA_ALS_CAL_VERSION) return 0;
    if (cal->CenterX >= DADA_ALS_PANEL_WIDTH || cal->CenterY >= DADA_ALS_PANEL_HEIGHT) return 0;
    if (cal->KnotCount < 2u || cal->KnotCount > DADA_ALS_MAX_DBV_KNOTS) return 0;
    for (ds_u32 i = 0; i < 4u; i++) {
        if (cal->ScaleChQ20[i] < (1u << 18) || cal->ScaleChQ20[i] > (1u << 22)) return 0;
        if (cal->LuxCoefQ24[i] < -(1 << 24) || cal->LuxCoefQ24[i] > (1 << 24)) return 0;
    }
    for (ds_u32 k = 0; k < cal->KnotCount; k++) {
        if (cal->Dbv[k] > 4095u || (k > 0 && cal->Dbv[k] <= cal->Dbv[k - 1])) return 0;
    }
    return 1;
}

int DadaAlsParseCaliJson(const char *json, ds_u32 len, DADA_ALS_CAL_DATA *cal) {
    if (!json || !len || !cal) return 0;
    const char *end = json + len;
    ds_i32 saved_coef[4];
    int keep_coef = (cal->Version == DADA_ALS_CAL_VERSION);
    for (int i = 0; i < 4; i++) saved_coef[i] = cal->LuxCoefQ24[i];

    DadaAlsInitDefaultCal(cal);
    if (keep_coef) {
        for (int i = 0; i < 4; i++) cal->LuxCoefQ24[i] = saved_coef[i];
    }
    cal->KnotCount = 0;

    const char *qe = 0;
    const char *center = find_quoted_after_key(json, end, "\"Center\"", &qe);
    if (center) {
        ds_i64 cx = 0, cy = 0;
        if (parse_scaled_i64(&center, qe, 1u, &cx) && parse_scaled_i64(&center, qe, 1u, &cy) &&
            cx >= 0 && cx < (ds_i64)DADA_ALS_PANEL_WIDTH && cy >= 0 && cy < (ds_i64)DADA_ALS_PANEL_HEIGHT) {
            cal->CenterX = (ds_u16)cx;
            cal->CenterY = (ds_u16)cy;
        }
    }

    const char *scale_s = find_quoted_after_key(json, end, "\"scale_data\"", &qe);
    if (scale_s) {
        ds_i64 sc[4] = { 0 };
        int ok = 1;
        for (int i = 0; i < 4; i++) {
            if (!parse_scaled_i64(&scale_s, qe, 1048576ULL, &sc[i]) || sc[i] < (1 << 18) || sc[i] > (1 << 22)) {
                ok = 0;
                break;
            }
        }
        if (ok) {
            for (int i = 0; i < 4; i++) cal->ScaleChQ20[i] = (ds_u32)sc[i];
        }
    }

    const char *panel = als_find(json, end, "\"panel_Info_cali\"");
    if (!panel) panel = als_find(json, end, "\"panel_Info_cali_ori\"");
    if (!panel ||
        !parse_curve_array(panel, end, "\"data_r\"", cal->Dbv, &cal->KnotCount, cal->LeakR) ||
        !parse_curve_array(panel, end, "\"data_g\"", cal->Dbv, &cal->KnotCount, cal->LeakG) ||
        !parse_curve_array(panel, end, "\"data_b\"", cal->Dbv, &cal->KnotCount, cal->LeakB) ||
        !parse_curve_array(panel, end, "\"data_w\"", cal->Dbv, &cal->KnotCount, cal->LeakW) ||
        !DadaAlsValidateCal(cal)) {
        DadaAlsInitDefaultCal(cal);
        if (keep_coef) {
            for (int i = 0; i < 4; i++) cal->LuxCoefQ24[i] = saved_coef[i];
        }
        return 0;
    }
    return 1;
}

int DadaAlsParseCoefJson(const char *json, ds_u32 len, DADA_ALS_CAL_DATA *cal) {
    if (!json || !len || !cal) return 0;
    const char *end = json + len;
    static const char *const kKeys[4] = { "\"lo_ir_cch\"", "\"lo_ir_rch\"", "\"lo_ir_gch\"", "\"lo_ir_bch\"" };
    ds_i32 parsed[4] = { 0 };
    for (int i = 0; i < 4; i++) {
        const char *qe = 0;
        const char *s = find_quoted_after_key(json, end, kKeys[i], &qe);
        ds_i64 v = 0;
        if (!s || !parse_scaled_i64(&s, qe, 16777216ULL, &v) || v < -(1LL << 24) || v > (1LL << 24)) return 0;
        parsed[i] = (ds_i32)v;
    }
    for (int i = 0; i < 4; i++) cal->LuxCoefQ24[i] = parsed[i];
    return 1;
}

ds_u32 DadaAlsBrightnessToDbv(ds_u32 brightness_percent, ds_u32 display_on) {
    if (!display_on) return 0u;
    if (brightness_percent > 100u) brightness_percent = 100u;
    /* Exact inverse/match of dada_display/dod/miniport.c Set(): dbv = 25 + (2706 * brightness + 50) / 100. */
    return 25u + (2706u * brightness_percent + 50u) / 100u;
}

static void sample_region_ring(
    const ds_u8 *fb_top,
    ds_u32 fb_rows,
    ds_u32 pitch,
    ds_u32 width,
    ds_i32 cx,
    ds_i32 cy,
    ds_i32 r_inner,
    ds_i32 r_outer,
    ds_i32 step,
    ds_u32 out_lin_q16[3],
    ds_u32 out_srgb8[3])
{
    ds_u64 sum_lin[3] = { 0, 0, 0 };
    ds_u64 sum_raw[3] = { 0, 0, 0 };
    ds_u32 count = 0;
    for (ds_i32 dy = -r_outer; dy <= r_outer; dy += step) {
        ds_i32 y = cy + dy;
        if (y < 0 || (ds_u32)y >= fb_rows) continue;
        ds_i32 ady = dy < 0 ? -dy : dy;
        const ds_u8 *row = fb_top + (size_t)y * pitch;
        for (ds_i32 dx = -r_outer; dx <= r_outer; dx += step) {
            ds_i32 adx = dx < 0 ? -dx : dx;
            ds_i32 cheb = adx > ady ? adx : ady;
            if (cheb <= r_inner) continue;
            ds_i32 x = cx + dx;
            if (x < 0 || (ds_u32)x >= width) continue;
            /* B8G8R8X8 / A8R8G8B8 little-endian scanout format: [0]=B, [1]=G, [2]=R. */
            const ds_u8 *px = row + (size_t)x * 4u;
            ds_u8 b = px[0], g = px[1], r = px[2];
            sum_lin[0] += kGamma22Q16[r];
            sum_lin[1] += kGamma22Q16[g];
            sum_lin[2] += kGamma22Q16[b];
            sum_raw[0] += r;
            sum_raw[1] += g;
            sum_raw[2] += b;
            count++;
        }
    }
    if (!count) {
        out_lin_q16[0] = out_lin_q16[1] = out_lin_q16[2] = 0;
        out_srgb8[0] = out_srgb8[1] = out_srgb8[2] = 0;
        return;
    }
    for (int c = 0; c < 3; c++) {
        out_lin_q16[c] = (ds_u32)((sum_lin[c] + count / 2u) / count);
        out_srgb8[c] = (ds_u32)((sum_raw[c] + count / 2u) / count);
    }
}

void DadaAlsSampleFramebufferLinearRgb(
    const ds_u8 *fb_top,
    ds_u32 fb_rows,
    ds_u32 pitch,
    ds_u32 width,
    ds_u32 center_x,
    ds_u32 center_y,
    ds_u32 out_rgb_q16[3],
    ds_u32 *out_preview_rgb12)
{
    out_rgb_q16[0] = out_rgb_q16[1] = out_rgb_q16[2] = 0;
    if (out_preview_rgb12) *out_preview_rgb12 = 0;
    if (!fb_top || !fb_rows || pitch < width * 4u || center_x >= width || center_y >= fb_rows) return;

    /* Three concentric optical coupling zones matching Xiaomi cwbInfo radii (30, 60, 120 px):
     * Core (<=30 px, direct aperture): 737/1024 (~72%),
     * Mid  (31..64 px, glass scatter): 205/1024 (~20%),
     * Halo (65..120 px, camera area):   82/1024 (~8%). */
    ds_u32 core_lin[3], mid_lin[3], halo_lin[3];
    ds_u32 core_raw[3], mid_raw[3], halo_raw[3];
    sample_region_ring(fb_top, fb_rows, pitch, width, (ds_i32)center_x, (ds_i32)center_y, -1, 30, 3, core_lin, core_raw);
    sample_region_ring(fb_top, fb_rows, pitch, width, (ds_i32)center_x, (ds_i32)center_y, 30, 65, 5, mid_lin, mid_raw);
    sample_region_ring(fb_top, fb_rows, pitch, width, (ds_i32)center_x, (ds_i32)center_y, 65, 119, 7, halo_lin, halo_raw);

    for (int c = 0; c < 3; c++) {
        ds_u32 w = (core_lin[c] * 737u + mid_lin[c] * 205u + halo_lin[c] * 82u + 512u) >> 10;
        out_rgb_q16[c] = w > 65536u ? 65536u : w;
    }
    if (out_preview_rgb12) {
        ds_u32 r4 = ((core_raw[0] * 737u + mid_raw[0] * 205u + halo_raw[0] * 82u) >> 14) & 0xfu;
        ds_u32 g4 = ((core_raw[1] * 737u + mid_raw[1] * 205u + halo_raw[1] * 82u) >> 14) & 0xfu;
        ds_u32 b4 = ((core_raw[2] * 737u + mid_raw[2] * 205u + halo_raw[2] * 82u) >> 14) & 0xfu;
        *out_preview_rgb12 = (r4 << 8) | (g4 << 4) | b4;
    }
}

static ds_u32 interp_u32(ds_u32 a, ds_u32 b, ds_u32 num, ds_u32 den) {
    if (!den || num == 0) return a;
    if (num >= den) return b;
    if (b >= a) return a + (ds_u32)(((ds_u64)(b - a) * num + den / 2u) / den);
    return a - (ds_u32)(((ds_u64)(a - b) * num + den / 2u) / den);
}

void DadaAlsInterpolateLeakage(
    const DADA_ALS_CAL_DATA *cal,
    ds_u32 dbv,
    const ds_u32 rgb_q16[3],
    ds_u32 out_leak_milli[4])
{
    for (int c = 0; c < 4; c++) out_leak_milli[c] = 0;
    if (!cal || cal->KnotCount < 2u || dbv == 0u) return;

    ds_u32 hi = 1u;
    while (hi + 1u < cal->KnotCount && dbv > cal->Dbv[hi]) hi++;
    ds_u32 lo = hi - 1u;
    ds_u32 d0 = cal->Dbv[lo], d1 = cal->Dbv[hi];
    ds_u32 num = dbv <= d0 ? 0u : (dbv >= d1 ? (d1 - d0) : (dbv - d0));
    ds_u32 den = d1 > d0 ? (d1 - d0) : 1u;

    ds_u32 wr = rgb_q16[0] > 65536u ? 65536u : rgb_q16[0];
    ds_u32 wg = rgb_q16[1] > 65536u ? 65536u : rgb_q16[1];
    ds_u32 wb = rgb_q16[2] > 65536u ? 65536u : rgb_q16[2];
    ds_u32 wmin = wr < wg ? wr : wg;
    if (wb < wmin) wmin = wb;

    for (int c = 0; c < 4; c++) {
        ds_u32 lr = interp_u32(cal->LeakR[lo][c], cal->LeakR[hi][c], num, den);
        ds_u32 lg = interp_u32(cal->LeakG[lo][c], cal->LeakG[hi][c], num, den);
        ds_u32 lb = interp_u32(cal->LeakB[lo][c], cal->LeakB[hi][c], num, den);
        ds_u32 lw = interp_u32(cal->LeakW[lo][c], cal->LeakW[hi][c], num, den);
        /* White-preserving tetrahedral decomposition: exact at Black, White, Gray, Red, Green, Blue.
         * Convert from factory 60 Hz scaled panel_Info_cali space back to unscaled 120 Hz active-duty
         * sensor counts (factor 870/1024 = 0.8496 verified on dada hardware at DBV 296 and 1838). */
        ds_u64 acc = (ds_u64)wmin * lw
                   + (ds_u64)(wr - wmin) * lr
                   + (ds_u64)(wg - wmin) * lg
                   + (ds_u64)(wb - wmin) * lb;
        ds_u64 duty_q16 = (acc * 870ULL + 512ULL) >> 10;
        ds_u32 sc_q20 = cal->ScaleChQ20[c] ? cal->ScaleChQ20[c] : 1048576u;
        out_leak_milli[c] = (ds_u32)(((duty_q16 << 4) + sc_q20 / 2u) / sc_q20);
    }
}

static ds_i64 eval_lux_functional_mlux(const DADA_ALS_CAL_DATA *cal, const ds_u32 ch_milli[4]) {
    /* ch_milli is counts * 1000.
     * scaled_milli = (ch_milli * ScaleChQ20) >> 20.
     * mlux = sum(scaled_milli * LuxCoefQ24) >> 24. */
    ds_i64 sum_q24 = 0;
    for (int c = 0; c < 4; c++) {
        ds_u64 scaled = ((ds_u64)ch_milli[c] * cal->ScaleChQ20[c] + 524288ULL) >> 20;
        sum_q24 += (ds_i64)scaled * (ds_i64)cal->LuxCoefQ24[c];
    }
    return sum_q24 >= 0 ? (ds_i64)((sum_q24 + 8388608LL) >> 24)
                        : -(ds_i64)(((-sum_q24) + 8388608LL) >> 24);
}

static ds_u32 apply_soft_leak_deadzone(ds_i64 excess_mlux, ds_u32 leak_mlux) {
    if (excess_mlux <= 0) return 0u;
    /* Absorb up to 8% OLED thermal/PWM tolerance smoothly when screen self-emission dominates,
     * keeping dark-room readings stable without introducing a discontinuity at bright ambient lux. */
    ds_i64 dz = ((ds_i64)leak_mlux * 8LL + 50LL) / 100LL;
    ds_i64 comp = (dz <= 0) ? excess_mlux
                : (excess_mlux <= dz) ? (excess_mlux / 8LL)
                : (excess_mlux - (dz * 7LL) / 8LL);
    if (comp < 0) return 0u;
    if (comp > 1000000000LL) return 1000000000u;
    return (ds_u32)comp;
}

void DadaAlsComputeRawAndCompLux(
    const DADA_ALS_CAL_DATA *cal,
    const ds_u32 meas_ch_milli[4],
    const ds_u32 leak_ch_milli[4],
    ds_u32 *out_raw_mlux,
    ds_u32 *out_leak_mlux,
    ds_u32 *out_comp_mlux)
{
    ds_i64 raw = eval_lux_functional_mlux(cal, meas_ch_milli);
    ds_i64 leak = eval_lux_functional_mlux(cal, leak_ch_milli);
    ds_u32 raw_pos = raw > 0 ? (raw > 1000000000LL ? 1000000000u : (ds_u32)raw) : 0u;
    ds_u32 leak_pos = leak > 0 ? (leak > 1000000000LL ? 1000000000u : (ds_u32)leak) : 0u;
    if (out_raw_mlux) *out_raw_mlux = raw_pos;
    if (out_leak_mlux) *out_leak_mlux = leak_pos;
    if (out_comp_mlux) *out_comp_mlux = apply_soft_leak_deadzone(raw - (ds_i64)leak_pos, leak_pos);
}

ds_u32 DadaAlsCompensateScalarLux(
    const DADA_ALS_CAL_DATA *cal,
    ds_u32 raw_mlux,
    const ds_u32 leak_ch_milli[4],
    ds_u32 *out_leak_mlux)
{
    ds_i64 leak = eval_lux_functional_mlux(cal, leak_ch_milli);
    ds_u32 leak_pos = leak > 0 ? (leak > 1000000000LL ? 1000000000u : (ds_u32)leak) : 0u;
    if (out_leak_mlux) *out_leak_mlux = leak_pos;
    return apply_soft_leak_deadzone((ds_i64)raw_mlux - (ds_i64)leak_pos, leak_pos);
}

static ds_u32 median3_u32(ds_u32 a, ds_u32 b, ds_u32 c) {
    if (a > b) { ds_u32 t = a; a = b; b = t; }
    if (b > c) { b = c; }
    return a > b ? a : b;
}

ds_u32 DadaAlsFilterUpdate(
    DADA_ALS_FILTER_STATE *st,
    ds_u32 leak_mlux,
    ds_u32 comp_mlux,
    ds_u32 *out_hold_remaining)
{
    if (!st->Initialized) {
        als_zero(st, sizeof(*st));
        st->Initialized = 1u;
        st->PrevLeakMilliLux = leak_mlux;
        st->Ring[0] = st->Ring[1] = st->Ring[2] = comp_mlux;
        st->RingCount = 1u;
        st->FilteredMilliLux = comp_mlux;
        if (out_hold_remaining) *out_hold_remaining = 0u;
        return comp_mlux;
    }

    /* Detect abrupt screen-leak step (> max(8 lux, 20% of larger leak)) so in-flight ADSP
     * samples captured across a black<->white frame boundary cannot cause a 1-frame lux spike. */
    ds_u32 hi_leak = leak_mlux > st->PrevLeakMilliLux ? leak_mlux : st->PrevLeakMilliLux;
    ds_u32 lo_leak = leak_mlux < st->PrevLeakMilliLux ? leak_mlux : st->PrevLeakMilliLux;
    ds_u32 step_thr = (hi_leak / 5u) > 8000u ? (hi_leak / 5u) : 8000u;
    st->PrevLeakMilliLux = leak_mlux;
    if (hi_leak - lo_leak > step_thr) {
        st->HoldSamples = 2u;
    }

    if (st->HoldSamples > 0u) {
        st->HoldSamples--;
        if (out_hold_remaining) *out_hold_remaining = st->HoldSamples;
        return st->FilteredMilliLux;
    }

    st->Ring[st->RingIndex] = comp_mlux;
    st->RingIndex = (st->RingIndex + 1u) % 3u;
    if (st->RingCount < 3u) st->RingCount++;

    ds_u32 med = (st->RingCount < 3u) ? comp_mlux : median3_u32(st->Ring[0], st->Ring[1], st->Ring[2]);
    /* Asymmetric responsive EMA: 50% weight on large genuine ambient changes, 33% when steady. */
    ds_u32 prev = st->FilteredMilliLux;
    ds_u32 diff = med > prev ? (med - prev) : (prev - med);
    if (diff > (prev / 2u) + 10000u) {
        st->FilteredMilliLux = (prev + med + 1u) / 2u;
    } else {
        st->FilteredMilliLux = (prev * 2u + med + 1u) / 3u;
    }
    if (out_hold_remaining) *out_hold_remaining = 0u;
    return st->FilteredMilliLux;
}

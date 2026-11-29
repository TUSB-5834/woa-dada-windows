/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_BATTERY_GAUGE_H
#define DADA_BATTERY_GAUGE_H
#include <stdint.h>
#include <stddef.h>

/* Live dada DTB: /soc/.../i2c@a94000/bq27z561_standlone@55,
 * pinctrl phandles 0x2ac/0x2ad are GPIO52/53. */
#define DB_GPIO_BASE 0x0f134000ull
#define DB_GPIO_SIZE 0x2000u
#define DB_SE_BASE 0x00a94000ull
#define DB_SE_SIZE 0x4000u
#define DB_ADDRESS 0x55u
#define DB_IOCTL 0x00226040u
#define DB_NOMINAL_MV 3870u
#define DB_POLL_MS 2000u
#define DB_UNKNOWN_TIME 0xffffffffu

static inline uint32_t DbMahToMwh(uint32_t mah)
{
    return (uint32_t)(((uint64_t)mah * DB_NOMINAL_MV + 500u) / 1000u);
}

static inline int32_t DbSignedRateMw(int32_t current_ma, uint32_t voltage_mv)
{
    int64_t uv_ma = (int64_t)current_ma * (int64_t)voltage_mv;
    return (int32_t)(uv_ma >= 0 ? (uv_ma + 500) / 1000 : (uv_ma - 500) / 1000);
}

static inline uint32_t DbEstimatedSeconds(uint32_t remaining_mwh, int32_t rate_mw, int32_t at_rate_mw)
{
    int32_t drain = at_rate_mw < 0 ? -at_rate_mw : (at_rate_mw == 0 && rate_mw < -50 ? -rate_mw : 0);
    if (drain <= 0) return DB_UNKNOWN_TIME;
    uint64_t secs = (uint64_t)remaining_mwh * 3600ull / (uint32_t)drain;
    return secs >= DB_UNKNOWN_TIME ? DB_UNKNOWN_TIME : (uint32_t)secs;
}

typedef struct {
    void *cookie;
    uint32_t (*read)(void *, unsigned, uint32_t);
    void (*write)(void *, unsigned, uint32_t, uint32_t);
    void (*delay)(void *, unsigned);
} DB_IO;
enum { DB_OK, DB_BUSY, DB_LINES_LOW, DB_CLOCK_TIMEOUT, DB_NACK,
       DB_BAD_SAMPLE, DB_RESTORE_FAILED };
typedef struct {
    uint32_t size, version, result, samples, valid;
    uint32_t temp_dk, voltage_mv, soc, remaining_mah, full_mah, design_mah, cycles, flags;
    int32_t current_ma;
    uint32_t original_ctl[2], original_io[2], se_status;
} DB_SAMPLE;
int DbReadGauge(const DB_IO *, DB_SAMPLE *);
int DbValidateSample(const DB_SAMPLE *);
#endif

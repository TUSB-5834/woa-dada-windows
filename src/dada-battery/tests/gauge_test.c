/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "../gauge.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>
typedef struct { uint32_t ctl[2], out[2], status; unsigned writes, scl_reads; int sda_low, clock_timeout; } MOCK;
static uint32_t read_reg(void *cookie, unsigned region, uint32_t offset)
{
    MOCK *m = cookie;
    if (region) { assert(region == 1 && offset == 0x40); return m->status; }
    assert(offset == 0 || offset == 4 || offset == 0x1000 || offset == 0x1004);
    unsigned pin = offset / 0x1000;
    if (!(offset & 4)) return m->ctl[pin];
    unsigned input = pin ? !(m->clock_timeout && ++m->scl_reads > 2) : !m->sda_low;
    return (m->out[pin] & ~1u) | input;
}
static void write_reg(void *cookie, unsigned region, uint32_t offset, uint32_t value)
{
    MOCK *m = cookie;
    assert(region == 0 && (offset == 0 || offset == 4 || offset == 0x1000 || offset == 0x1004));
    if (offset & 4) m->out[offset / 0x1000] = value & 2; else m->ctl[offset / 0x1000] = value;
    m->writes++;
}
static void delay(void *cookie, unsigned us) { (void)cookie; assert(us <= 100); }
static void failure(int low, int timeout, uint32_t status, int expected)
{
    MOCK m = {{0x1828, 0x1428}, {2, 0}, status, 0, 0, low, timeout};
    DB_SAMPLE s = {0}; DB_IO io = {&m, read_reg, write_reg, delay};
    assert(DbReadGauge(&io, &s) == expected); assert(!s.valid);
    assert(m.ctl[0] == 0x1828 && m.ctl[1] == 0x1428 && m.out[0] == 2 && m.out[1] == 0);
    if (status) assert(m.writes == 0);
    assert(m.scl_reads < 300);
}
int main(void)
{
    DB_SAMPLE s = {0}; s.temp_dk = 2980; s.voltage_mv = 4000; s.soc = 60;
    s.remaining_mah = 3000; s.full_mah = 5000; s.design_mah = 5300; s.current_ma = -500;
    assert(DbValidateSample(&s));
    DB_SAMPLE bad = s; bad.soc = 101; assert(!DbValidateSample(&bad));
    bad = s; bad.voltage_mv = 65535; assert(!DbValidateSample(&bad));
    bad = s; bad.full_mah = 0; assert(!DbValidateSample(&bad));
    bad = s; bad.remaining_mah = 0; assert(!DbValidateSample(&bad));
    bad = s; bad.current_ma = -32768; assert(!DbValidateSample(&bad));
    bad = s; bad.temp_dk = 0; assert(!DbValidateSample(&bad));
    s.soc = 0; s.remaining_mah = 0; assert(DbValidateSample(&s));
    failure(0, 0, 1, DB_BUSY); failure(0, 0, 0xffffffffu, DB_BUSY);
    failure(1, 0, 0, DB_LINES_LOW); failure(0, 0, 0, DB_NACK);
    failure(0, 1, 0, DB_CLOCK_TIMEOUT);
    assert(DbMahToMwh(5400) == 20898);
    assert(DbMahToMwh(4680) == 18112);
    assert(DbSignedRateMw(-3619, 3892) == -14085);
    assert(DbSignedRateMw(-503, 4143) == -2084);
    assert(DbSignedRateMw(2500, 4200) == 10500);
    assert(DbEstimatedSeconds(12600, -2084, 0) == 21765);
    assert(DbEstimatedSeconds(12600, -2084, -3600) == 12600);
    assert(DbEstimatedSeconds(12600, -20, 0) == DB_UNKNOWN_TIME);
    assert(DbEstimatedSeconds(12600, 1500, 0) == DB_UNKNOWN_TIME);
    puts("Battery sample validation, mW/mWh math, and failure-path GPIO restoration passed");
}

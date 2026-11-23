/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Open-drain transfer algorithm adapted from Ace ti-batt. The GPIO binding,
 * single-cell register interpretation and restore checks are dada-specific.
 * Only standard read commands are issued; no unseal, dataflash or charger writes. */
#include "gauge.h"
#define OE (1u << 9)
#define FUNC (15u << 2)
#define OUT 2u
typedef struct { const DB_IO *io; uint32_t ctl[2]; int error; } BUS;
static uint32_t rd(BUS *b, unsigned pin, unsigned offset)
{ return b->io->read(b->io->cookie, 0, pin * 0x1000u + offset); }
static void wr(BUS *b, unsigned pin, unsigned offset, uint32_t value)
{ b->io->write(b->io->cookie, 0, pin * 0x1000u + offset, value); }
static void wait_bit(BUS *b) { b->io->delay(b->io->cookie, 10); }
static void release(BUS *b, unsigned pin) { wr(b, pin, 0, b->ctl[pin]); }
static void low(BUS *b, unsigned pin)
{ wr(b, pin, 4, rd(b, pin, 4) & ~OUT); wr(b, pin, 0, b->ctl[pin] | OE); }
static unsigned high(BUS *b, unsigned pin) { return rd(b, pin, 4) & 1u; }
static int clock_high(BUS *b)
{
    release(b, 1);
    for (unsigned i = 0; i < 100; ++i) {
        if (high(b, 1)) return 1;
        b->io->delay(b->io->cookie, 10);
    }
    b->error = DB_CLOCK_TIMEOUT;
    return 0;
}
static int start(BUS *b)
{
    release(b, 0);
    if (!clock_high(b)) return 0;
    wait_bit(b); low(b, 0); wait_bit(b); low(b, 1); wait_bit(b);
    return 1;
}
static void stop(BUS *b)
{
    low(b, 1); low(b, 0); wait_bit(b);
    if (clock_high(b)) { wait_bit(b); release(b, 0); wait_bit(b); }
}
static int send(BUS *b, uint8_t byte)
{
    for (unsigned i = 0; i < 8; ++i) {
        if (byte & (0x80u >> i)) release(b, 0); else low(b, 0);
        wait_bit(b);
        if (!clock_high(b)) return 0;
        wait_bit(b); low(b, 1);
    }
    release(b, 0); wait_bit(b);
    if (!clock_high(b)) return 0;
    wait_bit(b); unsigned nack = high(b, 0); low(b, 1);
    if (nack) { b->error = DB_NACK; return 0; }
    return 1;
}
static int receive(BUS *b, int ack, uint8_t *byte)
{
    uint8_t value = 0;
    release(b, 0);
    for (unsigned i = 0; i < 8; ++i) {
        wait_bit(b);
        if (!clock_high(b)) return 0;
        wait_bit(b); value = (uint8_t)((value << 1) | high(b, 0)); low(b, 1);
    }
    if (ack) low(b, 0); else release(b, 0);
    wait_bit(b);
    if (!clock_high(b)) return 0;
    wait_bit(b); low(b, 1); release(b, 0); *byte = value;
    return 1;
}
static int word(BUS *b, uint8_t reg, uint32_t *out)
{
    uint8_t lo = 0, hi = 0;
    int ok = start(b) && send(b, DB_ADDRESS << 1) && send(b, reg) &&
             start(b) && send(b, (DB_ADDRESS << 1) | 1) &&
             receive(b, 1, &lo) && receive(b, 0, &hi);
    stop(b);
    if (!ok || b->error) return 0;
    *out = lo | ((uint32_t)hi << 8);
    return 1;
}
int DbValidateSample(const DB_SAMPLE *s)
{
    if (!s->full_mah) return 0;
    uint32_t fraction = s->remaining_mah >= s->full_mah ? 100u :
                        (uint32_t)((uint64_t)s->remaining_mah * 100 / s->full_mah);
    uint32_t difference = fraction > s->soc ? fraction - s->soc : s->soc - fraction;
    return s->temp_dk >= 2330 && s->temp_dk <= 3530 &&
           s->voltage_mv >= 2500 && s->voltage_mv <= 5000 && s->soc <= 100 &&
           s->full_mah >= 1000 && s->full_mah <= 9000 &&
           s->design_mah >= 1000 && s->design_mah <= 9000 &&
           s->remaining_mah <= s->full_mah + 500 &&
           s->current_ma >= -10000 && s->current_ma <= 10000 && difference <= 10;
}
int DbReadGauge(const DB_IO *io, DB_SAMPLE *s)
{
    BUS b = {io, {0, 0}, 0};
    uint32_t current = 0;
    s->size = sizeof(*s); s->version = 1; s->valid = 0;
    s->se_status = io->read(io->cookie, 1, 0x40);
    if (s->se_status == 0xffffffffu || (s->se_status & ((1u << 12) | 1u)))
        return s->result = DB_BUSY;
    for (unsigned p = 0; p < 2; ++p) {
        s->original_ctl[p] = rd(&b, p, 0); s->original_io[p] = rd(&b, p, 4);
        if (s->original_ctl[p] == 0xffffffffu) return s->result = DB_BUSY;
        /* Retain drive strength and reserved/eGPIO bits; GPIO/input/pull-up. */
        b.ctl[p] = (s->original_ctl[p] & ~(OE | FUNC | 3u)) | 3u;
    }
    release(&b, 0); release(&b, 1); io->delay(io->cookie, 100);
    if (!high(&b, 0) || !high(&b, 1)) b.error = DB_LINES_LOW;
    if (!b.error) {
        int ok = word(&b, 0x06, &s->temp_dk) && word(&b, 0x08, &s->voltage_mv) &&
                 word(&b, 0x2c, &s->soc) && word(&b, 0x10, &s->remaining_mah) &&
                 word(&b, 0x12, &s->full_mah) && word(&b, 0x3c, &s->design_mah) &&
                 word(&b, 0x2a, &s->cycles) && word(&b, 0x0a, &s->flags) &&
                 word(&b, 0x0c, &current);
        s->current_ma = (int16_t)current;
        if (ok && DbValidateSample(s)) s->valid = 1;
        else if (!b.error) b.error = DB_BAD_SAMPLE;
    }
    /* Restore outputs before mux/enable, including all failure paths. */
    for (unsigned p = 0; p < 2; ++p) {
        wr(&b, p, 4, (rd(&b, p, 4) & ~OUT) | (s->original_io[p] & OUT));
        wr(&b, p, 0, s->original_ctl[p]);
        if (rd(&b, p, 0) != s->original_ctl[p] ||
            (rd(&b, p, 4) & OUT) != (s->original_io[p] & OUT)) b.error = DB_RESTORE_FAILED;
    }
    if (b.error) s->valid = 0;
    return s->result = (uint32_t)b.error;
}

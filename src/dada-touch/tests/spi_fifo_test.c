/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../drv/spi_fifo.h"

typedef struct {
    uint32_t regs[0x1000], tx[256], rx[256];
    unsigned tx_read, tx_write, rx_read, rx_write, sent, bytes, active;
    unsigned error, stall, cancel_fail, cancels, writes, fifo_locked, commands;
} FAKE;
static FAKE fake;
static void step(FAKE *f)
{
    if (!f->active || f->stall || f->error || (f->regs[0x2008/4] & 1u) ||
        f->tx_read == f->tx_write || f->rx_write - f->rx_read >= 16) return;
    uint32_t data = f->tx[f->tx_read++ % 256];
    f->rx[f->rx_write++ % 256] = data ^ 0xa5a5a5a5u;
    unsigned left = f->bytes - f->sent; f->sent += left < 4 ? left : 4;
    if (f->sent == f->bytes) { f->active = 0; f->regs[0x610/4] |= 1; }
}
static uint32_t read_reg(void *cookie, uint32_t off)
{
    FAKE *f = cookie; assert(off < 0x4000 && off % 4 == 0);
    if (off == 0x40) return f->active;
    if (off == 0x64) return f->regs[0x2008/4]; /* Read-only alias of FIFO configuration. */
    if (off == 0x610) { step(f); return f->error && f->active ? 4 : f->regs[off/4]; }
    if (off == 0x800) return f->tx_write - f->tx_read;
    if (off == 0x804) {
        uint32_t count = f->rx_write - f->rx_read;
        return count | ((!f->active && f->sent && count) ? 0x80000000u | (f->bytes % 4u << 28) : 0);
    }
    if (off == 0x780) { assert(f->rx_read < f->rx_write); return f->rx[f->rx_read++ % 256]; }
    return f->regs[off/4];
}
static void write_reg(void *cookie, uint32_t off, uint32_t value)
{
    FAKE *f = cookie; assert(off < 0x4000 && off % 4 == 0); f->writes++;
    if (off == 0x618) { f->regs[0x610/4] &= ~value; return; }
    if (off == 0x604) {
        assert(value == 4 || value == 2); f->cancels++;
        if (!f->cancel_fail) { f->active = 0; f->tx_read = f->tx_write; f->rx_read = f->rx_write; }
        return;
    }
    if (off == 0x600) {
        assert(value == (3u << 27)); f->commands++; f->regs[off/4] = value;
        f->active = 1; f->bytes = f->regs[0x26c/4]; f->sent = 0; return;
    }
    if (off == 0x2008 && f->fifo_locked) return;
    if (off == 0x700) { assert(f->tx_write - f->tx_read < 16); f->tx[f->tx_write++ % 256] = value; return; }
    f->regs[off/4] = value;
}
static void delay(void *cookie, unsigned us) { (void)cookie; assert(us == 1); }
static void setup(DSF_CONTEXT *context)
{
    memset(&fake, 0, sizeof(fake)); fake.regs[0x68/4] = 0x100;
    fake.regs[0xe24/4] = fake.regs[0xe28/4] = (32u << 24) | (16u << 16);
    fake.regs[0x2008/4] = 0xa5; /* Preserve unrelated bits while enabling FIFO. */
    fake.regs[0xe18/4] = 15;
    DSF_IO io = {&fake, read_reg, write_reg, delay};
    assert(DsfStart(context, &io, 2) == DSF_OK);
    assert(fake.regs[0x258/4] == 0 && fake.regs[0xe18/4] == 0 && fake.regs[0xe1c/4] == 15);
    assert(fake.regs[0x2008/4] == 0xa4 && context->initial_interface_disabled == 0xa5 && context->interface_disabled == 0xa4);
    assert(fake.regs[0x614/4] == 0 && fake.regs[0x644/4] == 0 && fake.regs[0xc48/4] == 0 && fake.regs[0xd48/4] == 0);
    assert(fake.regs[0x260/4] == 0x7f8fe && fake.regs[0x264/4] == 0xffefe);
}
int main(void)
{
    DSF_CONTEXT context; uint8_t tx[1024], rx[1024];
    for (unsigned i = 0; i < sizeof(tx); i++) tx[i] = (uint8_t)(i * 37 + 1);
    for (unsigned bytes = 1; bytes <= 259; bytes++) {
        setup(&context); memset(rx, 0, sizeof(rx));
        assert(DsfTransfer(&context, tx, rx, bytes) == DSF_OK);
        for (unsigned i = 0; i < bytes; i++) assert(rx[i] == (uint8_t)(tx[i] ^ 0xa5));
        assert(context.tx_bytes == bytes && context.rx_bytes == bytes);
        assert(DsfStop(&context) == DSF_OK && fake.regs[0xe18/4] == 15 && fake.regs[0x2008/4] == 0xa5);
    }
    setup(&context); assert(DsfTransfer(&context, tx, rx, 1024) == DSF_OK);
    for (unsigned i = 0; i < 1024; i++) assert(rx[i] == (uint8_t)(tx[i] ^ 0xa5));
    assert(DsfTransfer(&context, tx, rx, 0) == DSF_BAD_CONFIG);
    assert(DsfTransfer(&context, tx, rx, 1025) == DSF_BAD_CONFIG);
    setup(&context); fake.error = 1;
    assert(DsfTransfer(&context, tx, rx, 4) == DSF_IO_ERROR && fake.cancels == 1 && !fake.active);
    setup(&context); fake.stall = 1;
    assert(DsfTransfer(&context, tx, rx, 4) == DSF_TIMEOUT && fake.cancels == 1);
    assert(context.status == 1 && context.tx_status == 1 && context.command == (3u << 27));
    assert(DsfStop(&context) == DSF_OK && fake.regs[0x2008/4] == 0xa5);
    setup(&context); assert(DsfStop(&context) == DSF_OK); fake.fifo_locked = 1;
    DSF_IO io = {&fake, read_reg, write_reg, delay};
    assert(DsfStart(&context, &io, 2) == DSF_IO_ERROR && context.reason == 8);
    assert(context.interface_disabled == 0xa5 && fake.commands == 0);
    assert(DsfStop(&context) == DSF_OK && fake.regs[0xe18/4] == 15);
    setup(&context); fake.stall = fake.cancel_fail = 1;
    assert(DsfTransfer(&context, tx, rx, 4) == DSF_BUSY && context.uncertain && fake.cancels == 2);
    setup(&context); fake.regs[0x68/4] = 0x200;
    unsigned writes = fake.writes;
    assert(DsfStart(&context, &io, 2) == DSF_BAD_CONFIG && fake.writes == writes);
    puts("FIFO tests passed: packing, partial tails, boundaries, cancel/abort, disable-bit readback, blocked configuration, masked IRQ sources and pre-cancel diagnostics");
}

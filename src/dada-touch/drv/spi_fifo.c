/* SPDX-License-Identifier: GPL-3.0-or-later */
/* GENI SPI FIFO programming follows Linux spi-geni-qcom/qcom-geni-se.
 * Mode 0, CS0, 8-bit MSB-first words. No DMA or SMMU access. */
#include "spi_fifo.h"
#include <string.h>

#define STATUS 0x40u
#define CMD 0x600u
#define CMD_CTRL 0x604u
#define IRQ 0x610u
#define IRQ_CLEAR 0x618u
#define TX 0x700u
#define RX 0x780u
#define TX_STATUS 0x800u
#define RX_STATUS 0x804u
#define ERROR_MASK ((3u << 24) | (3u << 28) | 0xeu)
static const uint32_t registers[] = {0x20,0x24,0x28,0x48,0x7c,0x224,0x22c,0x230,
    0x24c,0x250,0x254,0x258,0x25c,0x260,0x264,0x268,0x284,0x288,0x614,
    0x80c,0x810,0x814,0xe18,0xe1c,0xe30,0x644,0xc48,0xd48,0x2008};
_Static_assert(sizeof(registers) == sizeof(((DSF_CONTEXT *)0)->saved), "Register save array mismatch");

static uint32_t rd(DSF_CONTEXT *c, uint32_t off) { return c->io.read(c->io.cookie, off); }
static void wr(DSF_CONTEXT *c, uint32_t off, uint32_t val) { c->io.write(c->io.cookie, off, val); }
static void snapshot(DSF_CONTEXT *c)
{
    /* Capture before cancel/restore; never consume RX FIFO data here. */
    c->interface_disabled = rd(c, 0x64); c->fifo_control = rd(c, 0x2008);
    c->status = rd(c, STATUS); c->tx_status = rd(c, TX_STATUS); c->command = rd(c, CMD);
    c->command_error = rd(c, 0x624); c->firmware_error = rd(c, 0x628);
    c->clock_control = rd(c, 0x60); c->master_clock = rd(c, 0x48);
    c->dma_mode = rd(c, 0x258); c->ios = rd(c, 0x908);
    c->firmware_revision = rd(c, 0x68); c->clock_gate = rd(c, 0x28); c->output_control = rd(c, 0x24);
}
static int cancel(DSF_CONTEXT *c)
{
    if (!(rd(c, STATUS) & 1u)) return DSF_OK;
    for (unsigned phase = 0; phase < 2; phase++) {
        wr(c, CMD_CTRL, phase ? 2u : 4u); /* Abort after a failed cancel. */
        for (unsigned retry = 0; retry < 2000; retry++) {
            if (!(rd(c, STATUS) & 1u)) { wr(c, IRQ_CLEAR, 0xffffffffu); return DSF_OK; }
            c->io.delay_us(c->io.cookie, 1);
        }
    }
    c->uncertain = 1; c->ready = 0; c->reason = 7;
    return DSF_BUSY;
}

int DsfStart(DSF_CONTEXT *c, const DSF_IO *io, unsigned divider)
{
    if (!c || !io || !io->read || !io->write || !io->delay_us || !divider || divider > 4095) return DSF_BAD_CONFIG;
    memset(c, 0, sizeof(*c)); c->io = *io;
    uint32_t version = rd(c, 0x68), tx = rd(c, 0xe24), rx = rd(c, 0xe28);
    c->interface_disabled = rd(c, 0x64);
    c->initial_interface_disabled = c->interface_disabled;
    c->tx_depth = (tx >> 16) & 255u; c->rx_depth = (rx >> 16) & 255u;
    if (version == UINT32_MAX || ((version >> 8) & 255u) != 1 ||
        ((tx >> 24) & 63u) != 32 || ((rx >> 24) & 63u) != 32 ||
        c->tx_depth < 4 || c->rx_depth < 4) { c->reason = 1; return DSF_BAD_CONFIG; }
    if ((rd(c, STATUS) & 1u) || (rd(c, TX_STATUS) & 0xfffffffu)) { c->reason = 2; return DSF_BUSY; }
    for (unsigned i = 0; i < sizeof(registers) / sizeof(registers[0]); i++) {
        c->saved[i] = rd(c, registers[i]);
        if (c->saved[i] == UINT32_MAX) { c->reason = 1; return DSF_BAD_CONFIG; }
    }
    c->saved_valid = 1;
    wr(c, 0xe18, 0); /* No GSI events; the CPU services the FIFO. */
    /* Match Linux FIFO routing, but mask each source: raw status is polled
     * and this ACPI device has no GIC interrupt resource. */
    wr(c, 0x614, 0); wr(c, 0x644, 0); wr(c, 0xc48, 0); wr(c, 0xd48, 0);
    wr(c, 0xe1c, 15);
    wr(c, 0xe30, c->saved[24] | 15u);
    wr(c, IRQ_CLEAR, 0xffffffffu);
    wr(c, 0x648, 0xffffffffu); wr(c, 0xc44, 0xffffffffu); wr(c, 0xd44, 0xffffffffu);
    wr(c, 0x28, c->saved[2] | 0x7fu); wr(c, 0x24, 0x7f); wr(c, 0x20, 1);
    wr(c, 0x224, 0); wr(c, 0x22c, 0); wr(c, 0x230, 0); wr(c, 0x24c, 0); wr(c, 0x250, 0);
    wr(c, 0x258, c->saved[11] & ~1u); wr(c, 0x25c, c->saved[12] & ~2u);
    /* Four 8-bit words per 32-bit FIFO entry, MSB first on the wire. */
    wr(c, 0x260, 0x7f8fe); wr(c, 0x264, 0xffefe);
    wr(c, 0x284, 0x7f8fe); wr(c, 0x288, 0xffefe); wr(c, 0x254, 0); wr(c, 0x268, 4);
    wr(c, 0x7c, 0); wr(c, 0x48, (divider << 4) | 1u);
    wr(c, 0x80c, 1); wr(c, 0x810, 1); wr(c, 0x814, c->rx_depth - 2);
    /* Linux's firmware configuration clears the writable FIFO-disable bit.
     * Changing DMA_MODE alone can leave the FIFO interface disabled. */
    wr(c, 0x2008, c->saved[28] & ~1u);
    snapshot(c);
    if (c->interface_disabled == UINT32_MAX || c->fifo_control == UINT32_MAX ||
        (c->interface_disabled & 1u) || (c->fifo_control & 1u)) { c->reason = 8; return DSF_IO_ERROR; }
    if (c->dma_mode & 1u) { c->reason = 3; return DSF_IO_ERROR; }
    c->ready = 1; return DSF_OK;
}

int DsfTransfer(DSF_CONTEXT *c, const uint8_t *tx, uint8_t *rx, size_t bytes)
{
    if (!c || !c->ready || !tx || !rx || !bytes || bytes > 1024) return DSF_BAD_CONFIG;
    if (rd(c, STATUS) & 1u) return DSF_BUSY;
    c->tx_bytes = c->rx_bytes = 0;
    uint32_t stale = rd(c, RX_STATUS) & 0x1ffffffu;
    if (stale > c->rx_depth) { c->reason = 5; return DSF_IO_ERROR; }
    while (stale--) (void)rd(c, RX);
    wr(c, IRQ_CLEAR, 0xffffffffu); wr(c, 0x26c, (uint32_t)bytes); wr(c, 0x270, (uint32_t)bytes);
    wr(c, CMD, 3u << 27); /* TX_ONLY | RX_ONLY, automatic CS deassertion. */
    int result = DSF_TIMEOUT;
    for (unsigned retry = 0; retry < 20000; retry++) {
        c->last_irq = rd(c, IRQ);
        if (c->last_irq == UINT32_MAX || (c->last_irq & ERROR_MASK)) { c->reason = 4; result = DSF_IO_ERROR; break; }
        c->last_rx = rd(c, RX_STATUS);
        uint32_t words = c->last_rx & 0x1ffffffu;
        if (words > c->rx_depth) { c->reason = 5; result = DSF_IO_ERROR; break; }
        for (uint32_t word = 0; word < words; word++) {
            uint32_t data = rd(c, RX), valid = 4;
            if (word + 1 == words && (c->last_rx & 0x80000000u)) {
                uint32_t last = (c->last_rx >> 28) & 7u;
                if (last) valid = last;
            }
            if (valid > 4 || valid > bytes - c->rx_bytes) { c->reason = 5; result = DSF_IO_ERROR; goto done; }
            for (uint32_t i = 0; i < valid; i++) rx[c->rx_bytes++] = (uint8_t)(data >> (i * 8));
        }
        if (c->last_irq & 1u) {
            result = c->tx_bytes == bytes && c->rx_bytes == bytes ? DSF_OK : DSF_IO_ERROR;
            if (result) c->reason = 5;
            goto done;
        }
        uint32_t used = rd(c, TX_STATUS) & 0xfffffffu;
        if (used > c->tx_depth) { c->reason = 5; result = DSF_IO_ERROR; break; }
        uint32_t available = c->tx_depth - used;
        while (available-- && c->tx_bytes < bytes) {
            uint32_t data = 0;
            for (unsigned i = 0; i < 4 && c->tx_bytes < bytes; i++) data |= (uint32_t)tx[c->tx_bytes++] << (i * 8);
            wr(c, TX, data);
        }
        wr(c, IRQ_CLEAR, c->last_irq & 0x4c000000u);
        c->io.delay_us(c->io.cookie, 1);
    }
    if (result == DSF_TIMEOUT) c->reason = 6;
done:
    snapshot(c);
    if (result != DSF_OK && cancel(c) != DSF_OK) return DSF_BUSY;
    wr(c, IRQ_CLEAR, 0xffffffffu);
    return result;
}

int DsfStop(DSF_CONTEXT *c)
{
    if (!c || !c->saved_valid) return DSF_OK;
    c->ready = 0;
    if (cancel(c) != DSF_OK) return DSF_BUSY;
    for (unsigned i = 0; i < sizeof(registers) / sizeof(registers[0]); i++) wr(c, registers[i], c->saved[i]);
    c->saved_valid = 0;
    return DSF_OK;
}

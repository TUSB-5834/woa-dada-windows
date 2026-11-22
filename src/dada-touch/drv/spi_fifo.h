/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_SPI_FIFO_H
#define DADA_SPI_FIFO_H
#include <stddef.h>
#include <stdint.h>
typedef struct {
    void *cookie;
    uint32_t (*read)(void *, uint32_t);
    void (*write)(void *, uint32_t, uint32_t);
    void (*delay_us)(void *, unsigned);
} DSF_IO;
typedef struct {
    DSF_IO io;
    uint32_t saved[29];
    uint32_t tx_depth, rx_depth, interface_disabled, reason, last_irq, last_rx;
    uint32_t tx_bytes, rx_bytes;
    uint32_t initial_interface_disabled, fifo_control, status, tx_status, command;
    uint32_t command_error, firmware_error, clock_control, master_clock;
    uint32_t dma_mode, ios, firmware_revision, clock_gate, output_control;
    int saved_valid, ready, uncertain;
} DSF_CONTEXT;
enum { DSF_OK = 0, DSF_BAD_CONFIG = -1, DSF_BUSY = -2, DSF_IO_ERROR = -3, DSF_TIMEOUT = -4 };
int DsfStart(DSF_CONTEXT *ctx, const DSF_IO *io, unsigned divider);
int DsfTransfer(DSF_CONTEXT *ctx, const uint8_t *tx, uint8_t *rx, size_t bytes);
int DsfStop(DSF_CONTEXT *ctx);
#endif

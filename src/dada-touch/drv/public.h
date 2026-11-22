/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_TOUCH_PUBLIC_H
#define DADA_TOUCH_PUBLIC_H
#include <stdint.h>
#define DADA_TOUCH_SNAPSHOT_IOCTL 0x00222000u
#define DADA_TOUCH_SNAPSHOT_VERSION 2u
typedef struct {
    uint32_t size, version, stage, last_status, ready;
    uint32_t gpi_instance, source_clock_hz, spi_divider;
    uint32_t messages, frames, invalid_frames, reports_delivered;
    uint32_t max_x, max_y, max_contacts, firmware_build;
    uint32_t last_command, last_response, last_length;
    char part_number[20];
    uint32_t transport, fifo_disabled, tx_depth, rx_depth, fifo_reason;
    uint32_t fifo_irq, fifo_rx_status, fifo_tx_bytes, fifo_rx_bytes;
} DADA_TOUCH_SNAPSHOT;
#endif

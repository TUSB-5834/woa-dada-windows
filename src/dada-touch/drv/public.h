/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_TOUCH_PUBLIC_H
#define DADA_TOUCH_PUBLIC_H
#include <stdint.h>
#include "smmu_snapshot.h"
#define DADA_TOUCH_SNAPSHOT_IOCTL 0x00222000u
#define DADA_TOUCH_SNAPSHOT_VERSION 5u
typedef struct {
    uint32_t size, version, stage, last_status, ready;
    uint32_t gpi_instance, source_clock_hz, spi_divider;
    uint32_t messages, frames, invalid_frames, reports_delivered;
    uint32_t max_x, max_y, max_contacts, firmware_build;
    uint32_t last_command, last_response, last_length;
    char part_number[20];
    uint32_t transport, fifo_disabled, tx_depth, rx_depth, fifo_reason;
    uint32_t fifo_irq, fifo_rx_status, fifo_tx_bytes, fifo_rx_bytes;
    uint32_t fifo_initial_disabled, fifo_control, geni_status, fifo_tx_status, geni_command;
    uint32_t geni_command_error, geni_firmware_error, geni_clock_control, geni_master_clock;
    uint32_t geni_dma_mode, geni_ios, geni_firmware_revision, geni_clock_gate, geni_output_control;
    DSS_SNAPSHOT smmu;
    uint32_t initialization_stage, touch_reports, raw_reports, other_reports;
    uint32_t last_command_response, last_command_length, raw_prefix_bytes;
    uint8_t raw_prefix[64];
} DADA_TOUCH_SNAPSHOT;
_Static_assert(sizeof(DADA_TOUCH_SNAPSHOT) == 416, "Status ABI changed");

#define DADA_TOUCH_CONTACTS_IOCTL 0x00222004u
#define DADA_TOUCH_CONTACTS_VERSION 1u
typedef struct {
    uint32_t size, version, active_mask, max_contacts;
    uint16_t x[10], y[10]; /* 0..32767 normalized native portrait coordinates */
} DADA_TOUCH_CONTACTS;
_Static_assert(sizeof(DADA_TOUCH_CONTACTS) == 56, "Contacts ABI changed");
#endif

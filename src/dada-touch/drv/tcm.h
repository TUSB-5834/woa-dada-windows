/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_TOUCH_TCM_H
#define DADA_TOUCH_TCM_H
#include <stddef.h>
#include <stdint.h>
#include "report_format.h"

#define DTC_CONTACTS 10u
#define DTC_MESSAGE_BYTES 16384u
#define DTC_CONFIG_BYTES 4096u
#define DTC_REPORT_ID 0x54u
#define DTC_OK 0
#define DTC_EMPTY 1
#define DTC_IO_ERROR -1
#define DTC_PROTOCOL_ERROR -2
#define DTC_UNSUPPORTED -3
#define DTC_TIMEOUT -4

typedef struct {
    void *cookie;
    int (*transfer)(void *, const uint8_t *, uint8_t *, size_t);
    void (*delay_ms)(void *, unsigned);
    int (*attention_low)(void *);
} DTC_IO;

/* Byte fields intentionally match the fixed HID descriptor: no ABI padding. */
typedef struct {
    uint8_t id, points[DTC_CONTACTS][6], count;
} DTC_HID_REPORT;

typedef struct {
    DTC_IO io;
    uint8_t payload[DTC_MESSAGE_BYTES + 1];
    uint8_t report_config[DTC_CONFIG_BYTES];
    DTR_LAYOUT layout;
    uint16_t report_config_bytes;
    uint16_t read_payload_bytes, continuation_header;
    uint32_t last_header;
    uint8_t read_complete, last_padding;
    uint16_t length, max_x, max_y, max_write, config_size, active, app_status;
    uint16_t previous_x[DTC_CONTACTS], previous_y[DTC_CONTACTS];
    uint8_t code, last_command, max_contacts, ready, init_stage;
    uint32_t messages, frames, invalid_frames, build_id;
    char part_number[17];
} DTC_CONTEXT;

int DtcRead(DTC_CONTEXT *ctx);
int DtcCommand(DTC_CONTEXT *ctx, uint8_t command, const uint8_t *payload, size_t bytes);
int DtcInitialize(DTC_CONTEXT *ctx, const DTC_IO *io);
int DtcDecode(DTC_CONTEXT *ctx, const uint8_t *payload, size_t bytes, DTC_HID_REPORT *report);
void DtcRelease(DTC_CONTEXT *ctx, DTC_HID_REPORT *report);
#endif

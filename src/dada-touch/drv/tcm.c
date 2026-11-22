/* SPDX-License-Identifier: GPL-3.0-or-later */
/* TouchComm v1 only. No flash, bootloader, calibration or firmware-update commands. */
#include "tcm.h"
#include <string.h>

static uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static int transfer(DTC_CONTEXT *ctx, const uint8_t *tx, uint8_t *rx, size_t bytes)
{
    uint8_t dummy[1024];
    if (!bytes || bytes > sizeof(dummy)) return DTC_PROTOCOL_ERROR;
    if (!tx) { memset(dummy, 0xff, bytes); tx = dummy; }
    return ctx->io.transfer(ctx->io.cookie, tx, rx, bytes) == 0 ? DTC_OK : DTC_IO_ERROR;
}

int DtcRead(DTC_CONTEXT *ctx)
{
    uint8_t header[4], chunk[256];
    size_t remaining, offset = 0;
    ctx->read_payload_bytes = ctx->continuation_header = 0;
    ctx->read_complete = ctx->last_padding = 0; ctx->last_header = 0;
    int result = transfer(ctx, NULL, header, sizeof(header));
    if (result != DTC_OK) return result;
    memcpy(&ctx->last_header, header, sizeof(header));
    if (header[0] == 0xff) return DTC_EMPTY;
    if (header[0] != 0xa5) return DTC_PROTOCOL_ERROR;
    ctx->code = header[1];
    if (ctx->code == 0xff || ctx->code == 0x00) return DTC_EMPTY;
    if (ctx->code == 0x03) return DTC_PROTOCOL_ERROR;
    ctx->length = le16(header + 2);
    if (ctx->length > DTC_MESSAGE_BYTES) return DTC_PROTOCOL_ERROR;
    remaining = ctx->length ? ctx->length + 1u : 0;
    while (remaining) {
        size_t bytes = remaining < sizeof(chunk) - 2 ? remaining : sizeof(chunk) - 2;
        /* TouchComm v1 treats a final standalone padding byte as implicit. */
        if (bytes == 1 && remaining == 1) {
            ctx->payload[offset++] = 0x5a;
            ctx->read_payload_bytes = (uint16_t)offset;
            remaining--;
            continue;
        }
        ctx->io.delay_ms(ctx->io.cookie, 1);
        result = transfer(ctx, NULL, chunk, bytes + 2);
        if (result != DTC_OK) return result;
        ctx->continuation_header = le16(chunk);
        if (chunk[0] != 0xa5 || chunk[1] != 0x03) return DTC_PROTOCOL_ERROR;
        memcpy(ctx->payload + offset, chunk + 2, bytes);
        offset += bytes;
        ctx->read_payload_bytes = (uint16_t)offset;
        remaining -= bytes;
    }
    if (ctx->length) ctx->last_padding = ctx->payload[ctx->length];
    if (ctx->length && ctx->last_padding != 0x5a) return DTC_PROTOCOL_ERROR;
    ctx->read_complete = 1;
    ctx->messages++;
    if (ctx->code == 0x11) ctx->touch_reports++;
    else if (ctx->code == 0xc0) {
        ctx->raw_reports++;
        memset(ctx->raw_prefix, 0, sizeof(ctx->raw_prefix));
        ctx->raw_prefix_bytes = (uint8_t)(ctx->length < sizeof(ctx->raw_prefix) ? ctx->length : sizeof(ctx->raw_prefix));
        memcpy(ctx->raw_prefix, ctx->payload, ctx->raw_prefix_bytes);
    } else if (ctx->code >= 0x10) ctx->other_reports++;
    return DTC_OK;
}

static int command_impl(DTC_CONTEXT *ctx, uint8_t command, const uint8_t *payload, size_t bytes)
{
    uint8_t tx[1024], rx[1024];
    /* Only volatile report configuration and identification are allowed. */
    if (command != 0x02 && command != 0x05 && command != 0x06 &&
        command != 0x20 && command != 0x25 && command != 0x26) return DTC_UNSUPPORTED;
    if (bytes > DTC_CONFIG_BYTES || (bytes && !payload)) return DTC_UNSUPPORTED;
    size_t limit = ctx->max_write && ctx->max_write < sizeof(tx) ? ctx->max_write : sizeof(tx);
    if (limit < 3) return DTC_UNSUPPORTED;
    tx[0] = command; tx[1] = (uint8_t)bytes; tx[2] = (uint8_t)(bytes >> 8);
    size_t sent = bytes < limit - 3 ? bytes : limit - 3;
    if (sent) memcpy(tx + 3, payload, sent);
    ctx->last_command = command;
    ctx->code = 0xff; ctx->length = 0; ctx->read_complete = 0;
    int result = transfer(ctx, tx, rx, sent + 3);
    if (result != DTC_OK) return result;
    while (sent < bytes) {
        size_t chunk = bytes - sent < limit - 1 ? bytes - sent : limit - 1;
        /* Continuation is internal to an already allowlisted command. The
         * first header declares the total payload; continuation has no length. */
        tx[0] = 0x01;
        memcpy(tx + 1, payload + sent, chunk);
        ctx->io.delay_ms(ctx->io.cookie, 1);
        result = transfer(ctx, tx, rx, chunk + 1);
        if (result != DTC_OK) return result;
        sent += chunk;
    }
    for (unsigned retry = 0; retry < 100; retry++) {
        ctx->io.delay_ms(ctx->io.cookie, 5);
        if (!ctx->io.attention_low(ctx->io.cookie)) continue;
        result = DtcRead(ctx);
        if (result == DTC_EMPTY) continue;
        if (result != DTC_OK) return result;
        if (command == 0x02 && ctx->code == 0x10) return DTC_OK;
        if (ctx->code >= 0x10) continue; /* Drain asynchronous frames before the reply. */
        return ctx->code == 0x01 ? DTC_OK : DTC_PROTOCOL_ERROR;
    }
    return DTC_TIMEOUT;
}

int DtcCommand(DTC_CONTEXT *ctx, uint8_t command, const uint8_t *payload, size_t bytes)
{
    /* Capture request data before a response overwrites shared payload storage.
     * The fixed history and raw prefix never allocate or write during polling. */
    uint32_t request = command | ((uint32_t)(payload && bytes && bytes <= DTC_CONFIG_BYTES ? payload[0] : 0) << 8) |
                       ((uint32_t)(bytes <= DTC_CONFIG_BYTES ? bytes : 0xffffu) << 16);
    int result = command_impl(ctx, command, payload, bytes);
    ctx->last_command_response = ctx->code;
    ctx->last_command_length = ctx->length;
    if (ctx->command_log_count < DTC_COMMAND_LOG_ENTRIES) {
        DTC_COMMAND_RECORD *record = &ctx->command_log[ctx->command_log_count++];
        record->request = request;
        record->response = ctx->code | ((uint32_t)ctx->length << 8) | ((uint32_t)ctx->read_complete << 24);
        record->result = result; record->messages = ctx->messages;
    }
    return result;
}

int DtcInitialize(DTC_CONTEXT *ctx, const DTC_IO *io)
{
    static const uint8_t format[] = {0x18,8,0x01,0x06,8,0x07,8,0x08,16,0x09,16,0x03,0x00};
    uint8_t touch = 0x11, thp = 0xc0;
    if (!ctx || !io || !io->transfer || !io->delay_ms || !io->attention_low) return DTC_PROTOCOL_ERROR;
    memset(ctx, 0, sizeof(*ctx)); ctx->io = *io;
    ctx->init_stage = 1;
    int result = DtcCommand(ctx, 0x02, NULL, 0);
    if (result != DTC_OK) return result;
    ctx->init_stage = 2;
    if (ctx->length < 24 || ctx->payload[0] != 1 || ctx->payload[1] != 1 ||
        memcmp(ctx->payload + 2, "S3910", 5)) return DTC_UNSUPPORTED;
    memcpy(ctx->part_number, ctx->payload + 2, 16);
    ctx->build_id = (uint32_t)le16(ctx->payload + 18) | ((uint32_t)le16(ctx->payload + 20) << 16);
    ctx->max_write = le16(ctx->payload + 22);
    ctx->init_stage = 3;
    result = DtcCommand(ctx, 0x06, &thp, 1);
    if (result != DTC_OK) return result;
    ctx->init_stage = 4;
    result = DtcCommand(ctx, 0x06, &touch, 1);
    if (result != DTC_OK) return result;
    ctx->init_stage = 5;
    for (unsigned retry = 0; retry < 10; retry++) {
        result = DtcCommand(ctx, 0x20, NULL, 0);
        if (result != DTC_OK) return result;
        /* Older S3910 firmware (also handled by Ace) omits optional tail
         * fields. Only bytes through max_objects at offset 36 are consumed. */
        if (ctx->length < 38) return DTC_UNSUPPORTED;
        ctx->app_status = le16(ctx->payload + 2);
        if (ctx->app_status == 0) break;
        if (ctx->app_status != 1 && ctx->app_status != 2) return DTC_UNSUPPORTED;
        if (retry == 9) return DTC_TIMEOUT;
        ctx->io.delay_ms(ctx->io.cookie, 20);
    }
    ctx->init_stage = 6;
    ctx->config_size = le16(ctx->payload + 12);
    ctx->max_x = le16(ctx->payload + 32); ctx->max_y = le16(ctx->payload + 34);
    unsigned contacts = le16(ctx->payload + 36);
    if (ctx->max_x != 1200 || ctx->max_y != 2670 || !contacts || contacts > DTC_CONTACTS ||
        ctx->config_size < sizeof(format) || ctx->config_size > DTC_CONFIG_BYTES) return DTC_UNSUPPORTED;
    ctx->max_contacts = (uint8_t)contacts;
    /* Reuse owned message storage instead of growing the kernel stack.
     * DtcCommand consumes the entire payload before reading its response. */
    memset(ctx->payload, 0, ctx->config_size); memcpy(ctx->payload, format, sizeof(format));
    ctx->init_stage = 7;
    result = DtcCommand(ctx, 0x26, ctx->payload, ctx->config_size);
    if (result != DTC_OK) return result;
    ctx->init_stage = 8;
    result = DtcCommand(ctx, 0x25, NULL, 0);
    if (result != DTC_OK) return result;
    if (!ctx->length || ctx->length > ctx->config_size || ctx->length > sizeof(ctx->report_config)) return DTC_PROTOCOL_ERROR;
    memcpy(ctx->report_config, ctx->payload, ctx->length); ctx->report_config_bytes = ctx->length;
    /* Firmware may normalize fields or preserve its native format. Decode
     * the validated program returned by the controller rather than byte equality. */
    if (DtrCompile(ctx->report_config, ctx->report_config_bytes, &ctx->layout)) return DTC_UNSUPPORTED;
    ctx->init_stage = 9;
    /* Match stock syna_tcm_enable_touch_raw(0): disable THP immediately before
     * enabling touch, after report configuration has finished. An early
     * disable is insufficient if configuring reports restores the raw stream. */
    result = DtcCommand(ctx, 0x06, &thp, 1);
    if (result != DTC_OK) return result;
    result = DtcCommand(ctx, 0x05, &touch, 1);
    if (result == DTC_OK) { ctx->ready = 1; ctx->init_stage = 10; }
    return result;
}

static void build_report(DTC_CONTEXT *ctx, uint16_t active, DTC_HID_REPORT *report)
{
    uint16_t present = ctx->active | active;
    memset(report, 0, sizeof(*report)); report->id = DTC_REPORT_ID;
    for (unsigned id = 0; id < DTC_CONTACTS; id++) {
        if (!(present & (1u << id))) continue;
        uint8_t *point = report->points[report->count++];
        point[0] = active & (1u << id) ? 7 : 4; point[1] = (uint8_t)id;
        point[2] = (uint8_t)ctx->previous_x[id]; point[3] = (uint8_t)(ctx->previous_x[id] >> 8);
        point[4] = (uint8_t)ctx->previous_y[id]; point[5] = (uint8_t)(ctx->previous_y[id] >> 8);
    }
    ctx->active = active;
}

int DtcDecode(DTC_CONTEXT *ctx, const uint8_t *payload, size_t bytes, DTC_HID_REPORT *report)
{
    if (!ctx || !report || !ctx->report_config_bytes || !ctx->max_x || !ctx->max_y) return DTC_PROTOCOL_ERROR;
    DTR_FRAME frame;
    if (DtrDecode(ctx->report_config, &ctx->layout, payload, bytes, ctx->max_contacts, ctx->max_x, ctx->max_y, &frame))
        return DTC_PROTOCOL_ERROR;
    for (unsigned id = 0; id < DTC_CONTACTS; id++) {
        if (!(frame.active & (1u << id))) continue;
        ctx->previous_x[id] = (uint16_t)((uint32_t)frame.x[id] * 32767u / ctx->max_x);
        ctx->previous_y[id] = (uint16_t)((uint32_t)frame.y[id] * 32767u / ctx->max_y);
    }
    build_report(ctx, frame.active, report); ctx->frames++;
    return DTC_OK;
}

void DtcRelease(DTC_CONTEXT *ctx, DTC_HID_REPORT *report) { build_report(ctx, 0, report); }

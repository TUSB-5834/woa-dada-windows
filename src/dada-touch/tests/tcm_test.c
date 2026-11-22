/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../drv/tcm.h"

typedef struct {
    uint8_t payload[DTC_MESSAGE_BYTES + 1], config[DTC_CONFIG_BYTES], code;
    size_t bytes, position;
    unsigned writes, chunks, continuations, config_bytes, max_write, app_booting, app_info_length;
    size_t write_size, write_position;
    int continuation_fail;
    int native_reply;
    int thp_enabled, touch_enabled, format_read, fail_final_thp;
    int header_pending, fail, attention, wrong_continue;
} FAKE;
static FAKE fake;
static DTC_CONTEXT ctx;
static const uint8_t format[] = {0x18,8,1,6,8,7,8,8,16,9,16,3,0};
static void put16(uint8_t *p, unsigned n) { p[0] = (uint8_t)n; p[1] = (uint8_t)(n >> 8); }
static unsigned get16(const uint8_t *p) { return p[0] | ((unsigned)p[1] << 8); }
static void message(uint8_t code, size_t bytes)
{
    memset(fake.payload, 0, sizeof(fake.payload)); fake.payload[bytes] = 0x5a;
    fake.code = code; fake.bytes = bytes; fake.position = 0; fake.header_pending = 1;
}
static int xfer(void *cookie, const uint8_t *tx, uint8_t *rx, size_t bytes)
{
    FAKE *f = cookie; assert(bytes <= 1024);
    if (f->fail) return -1;
    memset(rx, 0xff, bytes);
    if (tx[0] != 0xff) {
        f->writes++;
        assert(!f->max_write || bytes <= f->max_write);
        if (tx[0] == 1) {
            f->continuations++;
            assert(bytes >= 2 && f->write_position < f->write_size);
            assert(bytes - 1 <= f->write_size - f->write_position);
            if (f->continuation_fail) return -1;
            memcpy(f->config + f->write_position, tx + 1, bytes - 1);
            f->write_position += bytes - 1;
            if (f->write_position == f->write_size) message(1, 0);
            return 0;
        }
        assert(bytes >= 3);
        if (tx[0] != 0x26) assert(get16(tx + 1) + 3 == bytes);
        switch (tx[0]) {
        case 2:
            message(0x10, 24); f->payload[0] = 1; f->payload[1] = 1;
            memcpy(f->payload + 2, "S3910VA0A0-15.20", 15); put16(f->payload + 22, f->max_write); break;
        case 5:
            assert(bytes == 4 && tx[3] == 0x11);
            assert(!f->thp_enabled && f->format_read);
            f->touch_enabled = 1; message(1, 0); break;
        case 6:
            assert(bytes == 4 && (tx[3] == 0xc0 || tx[3] == 0x11));
            if (tx[3] == 0xc0) {
                if (f->format_read && f->fail_final_thp) { message(0x0f, 0); break; }
                f->thp_enabled = 0;
            } else f->touch_enabled = 0;
            message(1, 0); break;
        case 0x20:
            message(1, f->app_info_length ? f->app_info_length : 48); put16(f->payload + 12, f->config_bytes);
            if (f->app_booting) { put16(f->payload + 2, 1); f->app_booting--; }
            put16(f->payload + 32, 1200); put16(f->payload + 34, 2670); put16(f->payload + 36, 10);
            f->payload[f->bytes] = 0x5a; break;
        case 0x26:
            /* Model firmware returning to THP while updating report format. */
            f->thp_enabled = 1;
            f->write_size = get16(tx + 1); f->write_position = bytes - 3;
            assert(f->write_size == f->config_bytes && f->write_size <= sizeof(f->config));
            assert(f->write_position <= f->write_size);
            memcpy(f->config, tx + 3, f->write_position);
            f->header_pending = 0;
            if (f->write_position == f->write_size) message(1, 0);
            break;
        case 0x25:
            f->format_read = 1;
            assert(!memcmp(f->config, format, sizeof(format)));
            message(1, f->config_bytes);
            if (f->native_reply == 2) {
                static const uint8_t invalid[] = {0x18,8,1,6,8,7,8,8,16,3,0};
                memcpy(f->payload, invalid, sizeof(invalid));
            } else if (f->native_reply) {
                static const uint8_t native[] = {5,32,0x18,8,1,6,4,7,4,8,12,9,12,0x0a,8,3,0};
                memcpy(f->payload, native, sizeof(native));
            } else memcpy(f->payload, f->config, f->config_bytes);
            break;
        default: assert(!"unexpected command");
        }
        return 0;
    }
    for (size_t i = 0; i < bytes; i++) assert(tx[i] == 0xff);
    if (f->header_pending) {
        assert(bytes == 4); rx[0] = 0xa5; rx[1] = f->code; put16(rx + 2, (unsigned)f->bytes);
        f->header_pending = 0;
    } else {
        assert(bytes >= 3 && bytes <= 256 && f->position + bytes - 2 <= f->bytes + 1);
        rx[0] = 0xa5; rx[1] = f->wrong_continue ? 0x11 : 3;
        memcpy(rx + 2, f->payload + f->position, bytes - 2); f->position += bytes - 2; f->chunks++;
    }
    return 0;
}
static void delay_ms(void *cookie, unsigned ms) { (void)cookie; assert(ms <= 5 || ms == 20); }
static int attention(void *cookie) { return ((FAKE *)cookie)->attention; }
static void setup(void)
{
    memset(&fake, 0, sizeof(fake)); fake.attention = 1; fake.config_bytes = 256; fake.max_write = 512;
    DTC_IO io = {&fake, xfer, delay_ms, attention};
    assert(DtcInitialize(&ctx, &io) == DTC_OK && ctx.ready);
    assert(ctx.max_x == 1200 && ctx.max_y == 2670 && ctx.max_contacts == 10);
    assert(fake.writes == 8 && !fake.thp_enabled && fake.touch_enabled);
    assert(ctx.command_log_count == 8);
    assert(ctx.command_log[6].request == 0x0001c006 && ctx.command_log[6].result == DTC_OK);
    assert(ctx.command_log[7].request == 0x00011105 && ctx.last_command_response == 1 && !ctx.last_command_length);
}
static void decode_tests(void)
{
    uint8_t frame[61] = {10}; DTC_HID_REPORT report;
    for (unsigned i = 0; i < 10; i++) {
        uint8_t *p = frame + 1 + 6 * i; p[0] = (uint8_t)i; p[1] = 1;
        put16(p + 2, i * 120); put16(p + 4, i * 267);
    }
    assert(DtcDecode(&ctx, frame, sizeof(frame), &report) == DTC_OK);
    assert(report.id == DTC_REPORT_ID && report.count == 10 && ctx.active == 0x3ff);
    for (unsigned i = 0; i < 10; i++) assert(report.points[i][0] == 7 && report.points[i][1] == i);
    uint8_t empty = 0;
    assert(DtcDecode(&ctx, &empty, 1, &report) == DTC_OK && report.count == 10 && !ctx.active);
    for (unsigned i = 0; i < 10; i++) assert(report.points[i][0] == 4 && report.points[i][1] == i);
    uint8_t edge[] = {1,9,2,0,0,0,0}; put16(edge + 3, 1200); put16(edge + 5, 2670);
    assert(DtcDecode(&ctx, edge, sizeof(edge), &report) == DTC_OK && report.count == 1);
    assert(get16(report.points[0] + 2) == 32767 && get16(report.points[0] + 4) == 32767);
    for (size_t length = 0; length < sizeof(edge); length++) assert(DtcDecode(&ctx, edge, length, &report) == DTC_PROTOCOL_ERROR);
    unsigned active = ctx.active, frames = ctx.frames;
    edge[1] = 255; assert(DtcDecode(&ctx, edge, sizeof(edge), &report) == DTC_PROTOCOL_ERROR);
    edge[1] = 9; put16(edge + 3, 1201); assert(DtcDecode(&ctx, edge, sizeof(edge), &report) == DTC_PROTOCOL_ERROR);
    assert(ctx.active == active && ctx.frames == frames);
    frame[1 + 6] = frame[1]; assert(DtcDecode(&ctx, frame, sizeof(frame), &report) == DTC_PROTOCOL_ERROR);
    DtcRelease(&ctx, &report); assert(report.count == 1 && report.points[0][1] == 9 && report.points[0][0] == 4);
    frame[0] = 11; assert(DtcDecode(&ctx, frame, sizeof(frame), &report) == DTC_PROTOCOL_ERROR);
}
int main(void)
{
    setup(); decode_tests();
    const unsigned sizes[] = {512, 1024, DTC_CONFIG_BYTES};
    const unsigned limits[] = {7, 512, 1024, 0};
    DTC_IO io = {&fake, xfer, delay_ms, attention};
    for (unsigned i = 0; i < sizeof(sizes)/sizeof(sizes[0]); i++) {
        for (unsigned j = 0; j < sizeof(limits)/sizeof(limits[0]); j++) {
            memset(&fake, 0, sizeof(fake)); fake.attention = 1;
            fake.config_bytes = sizes[i]; fake.max_write = limits[j];
            assert(DtcInitialize(&ctx, &io) == DTC_OK && ctx.ready && ctx.init_stage == 10);
            assert(!memcmp(fake.config, format, sizeof(format)) && fake.write_position == sizes[i]);
            for (unsigned k = sizeof(format); k < sizes[i]; k++) assert(fake.config[k] == 0);
            assert(fake.writes == 8 + fake.continuations && !fake.thp_enabled && fake.touch_enabled);
        }
    }
    memset(&fake, 0, sizeof(fake)); fake.attention = 1; fake.config_bytes = 512; fake.max_write = 512;
    fake.continuation_fail = 1;
    assert(DtcInitialize(&ctx, &io) == DTC_IO_ERROR && ctx.init_stage == 7 && !ctx.ready && fake.continuations == 1);
    memset(&fake, 0, sizeof(fake)); fake.attention = 1; fake.config_bytes = 256; fake.max_write = 512; fake.app_booting = 2;
    assert(DtcInitialize(&ctx, &io) == DTC_OK && ctx.ready && fake.writes == 10);
    memset(&fake, 0, sizeof(fake)); fake.attention = 1; fake.config_bytes = 256; fake.max_write = 512; fake.app_booting = 10;
    assert(DtcInitialize(&ctx, &io) == DTC_TIMEOUT && ctx.init_stage == 5 && !ctx.ready && fake.writes == 13);
    const unsigned app_lengths[] = {38, 46, 48};
    for (unsigned i = 0; i < sizeof(app_lengths)/sizeof(app_lengths[0]); i++) {
        memset(&fake, 0, sizeof(fake)); fake.attention = 1; fake.config_bytes = 256; fake.max_write = 512;
        fake.app_info_length = app_lengths[i];
        assert(DtcInitialize(&ctx, &io) == DTC_OK && ctx.ready && ctx.max_contacts == 10);
    }
    memset(&fake, 0, sizeof(fake)); fake.attention = 1; fake.config_bytes = 256; fake.max_write = 512;
    fake.app_info_length = 37;
    assert(DtcInitialize(&ctx, &io) == DTC_UNSUPPORTED && ctx.init_stage == 5 && !ctx.ready);
    memset(&fake, 0, sizeof(fake)); fake.attention = 1; fake.config_bytes = 128; fake.max_write = 1024;
    fake.fail_final_thp = 1;
    assert(DtcInitialize(&ctx, &io) == DTC_PROTOCOL_ERROR && ctx.init_stage == 9 && !ctx.ready);
    assert(fake.thp_enabled && !fake.touch_enabled && fake.writes == 7);
    assert(ctx.last_command == 6 && ctx.last_command_response == 0x0f && !ctx.last_command_length);
    memset(&fake, 0, sizeof(fake)); fake.attention = 1; fake.config_bytes = 128; fake.max_write = 1024; fake.native_reply = 1;
    assert(DtcInitialize(&ctx, &io) == DTC_OK && ctx.ready && ctx.report_config_bytes == 128);
    uint8_t native_frame[] = {0,0,0,0,1,0x12,120,0xb0,16,80};
    DTC_HID_REPORT native_report;
    assert(DtcDecode(&ctx, native_frame, sizeof(native_frame), &native_report) == DTC_OK);
    assert(native_report.count == 1 && native_report.points[0][1] == 2 && get16(native_report.points[0]+2) == 3276);
    uint8_t lifted[] = {0,0,0,0,0};
    assert(DtcDecode(&ctx, lifted, sizeof(lifted), &native_report) == DTC_OK && native_report.points[0][0] == 4);
    memset(&fake, 0, sizeof(fake)); fake.attention = 1; fake.config_bytes = 128; fake.max_write = 1024; fake.native_reply = 2;
    assert(DtcInitialize(&ctx, &io) == DTC_UNSUPPORTED && !ctx.ready && ctx.init_stage == 8 && fake.writes == 6);
    setup(); unsigned before = fake.writes;
    ctx.max_write = 2;
    assert(DtcCommand(&ctx, 0x26, format, sizeof(format)) == DTC_UNSUPPORTED && fake.writes == before);
    ctx.max_write = 512;
    assert(DtcCommand(&ctx, 0x26, format, DTC_CONFIG_BYTES+1) == DTC_UNSUPPORTED && fake.writes == before);
    assert(DtcCommand(&ctx, 1, format, sizeof(format)) == DTC_UNSUPPORTED && fake.writes == before);
    setup();
    unsigned writes = fake.writes;
    for (unsigned command = 0x10; command <= 0x1f; command++) assert(DtcCommand(&ctx, (uint8_t)command, NULL, 0) == DTC_UNSUPPORTED);
    assert(fake.writes == writes);
    message(0xc0, DTC_MESSAGE_BYTES); memset(fake.payload, 0x55, DTC_MESSAGE_BYTES); fake.payload[DTC_MESSAGE_BYTES] = 0x5a;
    assert(DtcRead(&ctx) == DTC_OK && ctx.length == DTC_MESSAGE_BYTES && fake.chunks > 60);
    assert(ctx.raw_reports == 1 && !ctx.touch_reports && ctx.raw_prefix_bytes == DTC_RAW_PREFIX_BYTES);
    for (unsigned i = 0; i < DTC_RAW_PREFIX_BYTES; i++) assert(ctx.raw_prefix[i] == 0x55);
    message(0xc0, 2); fake.payload[0] = 0x12; fake.payload[1] = 0x34;
    assert(DtcRead(&ctx) == DTC_OK && ctx.raw_reports == 2 && ctx.raw_prefix_bytes == 2);
    assert(ctx.raw_prefix[0] == 0x12 && ctx.raw_prefix[1] == 0x34);
    for (unsigned i = 2; i < DTC_RAW_PREFIX_BYTES; i++) assert(!ctx.raw_prefix[i]);
    message(0x11, 0); assert(DtcRead(&ctx) == DTC_OK && ctx.touch_reports == 1 && !ctx.frames);
    unsigned other = ctx.other_reports;
    message(0x10, 0); assert(DtcRead(&ctx) == DTC_OK && ctx.other_reports == other + 1);
    message(0x11, 4); fake.wrong_continue = 1; assert(DtcRead(&ctx) == DTC_PROTOCOL_ERROR); fake.wrong_continue = 0;
    message(0x11, 3); fake.payload[3] = 0; assert(DtcRead(&ctx) == DTC_PROTOCOL_ERROR);
    assert(!ctx.read_complete && ctx.read_payload_bytes == 4 && ctx.last_padding == 0 && ctx.last_header == 0x000311a5);
    assert(ctx.touch_reports == 1); /* Failed packets are not valid touch reports. */
    fake.fail = 1; assert(DtcRead(&ctx) == DTC_IO_ERROR); fake.fail = 0;
    fake.attention = 0; assert(DtcCommand(&ctx, 0x20, NULL, 0) == DTC_TIMEOUT);
    assert(ctx.command_log_count == DTC_COMMAND_LOG_ENTRIES);
    puts("TCM tests passed: v1 initialization, standard format, ten fingers and explicit lifts, bounds, continued reads, bad padding, I/O/timeouts, flash-command rejection, bounded large configuration writes, continuation failure and app boot readiness");
    return 0;
}

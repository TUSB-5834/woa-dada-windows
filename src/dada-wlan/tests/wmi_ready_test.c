/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <string.h>
#include "../wmi_ready.h"

static void put32(uint8_t *p, uint32_t v)
{
    for (unsigned i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i));
}
static void fixed(uint8_t *p, size_t length)
{
    memset(p, 0, length + 4);
    put32(p, (35u << 16) | (uint32_t)length);
    p[4 + 24] = 0x02; p[4 + 29] = 0x55;
}
int main(void)
{
    uint8_t data[200]; DWR_READY r;
    fixed(data, 52);
    assert(DwrParseReady(data, 56, &r) == DWR_OK && r.mac[0] == 2 && r.mac[5] == 0x55);
    fixed(data + 1, 36);
    assert(DwrParseReady(data + 1, 40, &r) == DWR_OK); /* Unaligned compact payload. */
    put32(data, (19u << 16) | 4); memset(data + 4, 0, 4); fixed(data + 8, 36);
    assert(DwrParseReady(data, 48, &r) == DWR_OK); /* Fixed TLV is not first. */
    for (size_t length = 0; length < 40; length++)
        assert(DwrParseReady(data + 8, length, &r) != DWR_OK);
    fixed(data, 36); put32(data + 36, 7);
    assert(DwrParseReady(data, 40, &r) == DWR_FIRMWARE_REJECTED && r.firmware_status == 7);
    fixed(data, 36); data[28] = 1;
    assert(DwrParseReady(data, 40, &r) == DWR_INVALID_MAC);
    memset(data + 28, 0, 6);
    assert(DwrParseReady(data, 40, &r) == DWR_INVALID_MAC);
    fixed(data, 36); put32(data, (35u << 16) | 35);
    assert(DwrParseReady(data, 39, &r) == DWR_SHORT_FIXED);
    fixed(data, 36); fixed(data + 40, 36);
    assert(DwrParseReady(data, 80, &r) == DWR_DUPLICATE_FIXED);
    fixed(data, 36); put32(data + 40, (99u << 16) | 10);
    assert(DwrParseReady(data, 44, &r) == DWR_TRUNCATED);
    put32(data, 99u << 16);
    assert(DwrParseReady(data, 4, &r) == DWR_MISSING_FIXED);
    assert(DwrParseReady(NULL, 4, &r) == DWR_INVALID_INPUT);
    assert(DwrParseReady(data, 4, NULL) == DWR_INVALID_INPUT);
    return 0;
}

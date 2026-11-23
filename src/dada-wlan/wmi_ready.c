/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "wmi_ready.h"

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

int DwrParseReady(const uint8_t *data, size_t bytes, DWR_READY *ready)
{
    size_t offset = 0;
    int found = 0;
    uint8_t any = 0;
    if (!ready) return DWR_INVALID_INPUT;
    *ready = (DWR_READY){0};
    if (!data || bytes < 4) return DWR_INVALID_INPUT;
    ready->first_header = le32(data);
    while (offset < bytes) {
        if (bytes - offset < 4) return DWR_TRUNCATED;
        uint32_t header = le32(data + offset);
        size_t length = header & 0xffffu;
        if (length > bytes - offset - 4) return DWR_TRUNCATED;
        if ((header >> 16) == 35) {
            if (found) return DWR_DUPLICATE_FIXED;
            ready->fixed_bytes = (uint32_t)length;
            /* Six ABI words, an eight-byte MAC slot and a status word.
             * Peer/count fields after these are not required to accept READY. */
            if (length < 36) return DWR_SHORT_FIXED;
            const uint8_t *value = data + offset + 4;
            ready->firmware_status = le32(value + 32);
            for (unsigned i = 0; i < sizeof(ready->mac); i++) ready->mac[i] = value[24 + i];
            found = 1;
        }
        offset += 4 + length;
    }
    if (!found) return DWR_MISSING_FIXED;
    if (ready->firmware_status) return DWR_FIRMWARE_REJECTED;
    for (unsigned i = 0; i < sizeof(ready->mac); i++) any |= ready->mac[i];
    if (!any || (ready->mac[0] & 1)) return DWR_INVALID_MAC;
    return DWR_OK;
}

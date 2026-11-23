/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_WMI_READY_H
#define DADA_WMI_READY_H
#include <stddef.h>
#include <stdint.h>

enum {
    DWR_OK, DWR_INVALID_INPUT, DWR_TRUNCATED, DWR_SHORT_FIXED,
    DWR_FIRMWARE_REJECTED, DWR_INVALID_MAC, DWR_MISSING_FIXED, DWR_DUPLICATE_FIXED
};
typedef struct {
    uint32_t first_header, fixed_bytes, firmware_status;
    uint8_t mac[6];
} DWR_READY;
int DwrParseReady(const uint8_t *data, size_t bytes, DWR_READY *ready);
int DwrMacValid(const uint8_t *mac, size_t bytes);
int DwrApplyFactoryMac(DWR_READY *ready, int result, const uint8_t *mac, size_t bytes);
#endif

#pragma once
#include <stdint.h>
/* 512-byte SCMI slot: 24-byte transport prefix and at most 488 message bytes. */
static inline int SmReplyValid(uint32_t status, uint32_t actual, uint32_t expected, uint32_t bytes) {
    return (status & 3u) == 1u && actual == expected && bytes >= 8u && bytes <= 488u && !(bytes & 3u);
}

/* SCMI_BUSY is the only firmware error retried inside an individual RPC.
 * Other errors enter the worker's bounded, minimum-level recovery path. */
static inline int SmFirmwareBusy(int32_t firmware) {
    return firmware == -6;
}

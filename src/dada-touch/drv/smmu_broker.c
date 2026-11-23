/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "smmu_broker.h"
#include <string.h>

int DsbConfigureWlan(DSB_REPLY *reply, void *cookie,
                     uint32_t (*read)(void *, uint32_t),
                     void (*write)(void *, uint32_t, uint32_t), uint32_t bytes)
{
    const uint32_t id = 0x1400, mask = 1, wanted = 0x80011400u;
    uint32_t existing = UINT32_MAX, free_slot = UINT32_MAX;
    if (!reply) return DSB_BAD_CONFIG;
    memset(reply, 0, sizeof(*reply));
    reply->size = sizeof(*reply); reply->version = DADA_SMMU_BROKER_VERSION;
    reply->slot = UINT32_MAX;
    if (!read || !write || bytes != 0x100000) return reply->route_reason = DSB_BAD_CONFIG;
    DssRead(&reply->snapshot, cookie, read, bytes);
    if (reply->snapshot.dma_guard_reason) return reply->route_reason = DSB_BAD_CONFIG;
    uint32_t count = reply->snapshot.scanned_groups;
    if (count > 127) count = 127;
    for (uint32_t slot = 0; slot < count; slot++) {
        uint32_t smr = read(cookie, 0x800 + slot * 4);
        if (smr == UINT32_MAX) return reply->route_reason = DSB_IO_ERROR;
        if (!(smr & 0x80000000u)) { free_slot = slot; continue; }
        if (((smr ^ id) & ~((smr >> 16) | mask) & 0x7fffu) == 0) {
            if (existing != UINT32_MAX || smr != wanted) return reply->route_reason = DSB_CONFLICT;
            existing = slot;
        }
    }
    uint32_t control = reply->snapshot.stream[0].s2cr;
    if (existing != UINT32_MAX) {
        if (read(cookie, 0xc00 + existing * 4) != control) return reply->route_reason = DSB_CONFLICT;
        reply->slot = existing; reply->smr = wanted; reply->s2cr = control; return DSB_OK;
    }
    if (free_slot == UINT32_MAX) return reply->route_reason = DSB_NO_SLOT;
    if (read(cookie, 0x800 + free_slot * 4) & 0x80000000u) return reply->route_reason = DSB_CONFLICT;
    write(cookie, 0xc00 + free_slot * 4, control);
    write(cookie, 0x800 + free_slot * 4, wanted);
    if (read(cookie, 0xc00 + free_slot * 4) != control || read(cookie, 0x800 + free_slot * 4) != wanted) {
        write(cookie, 0x800 + free_slot * 4, 0); /* Stop matching the failed route. */
        return reply->route_reason = DSB_IO_ERROR;
    }
    reply->slot = free_slot; reply->smr = wanted; reply->s2cr = control; return DSB_OK;
}

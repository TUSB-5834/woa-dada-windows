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

static int DsbConfigureStreamPair(DSB_FASTRPC_REPLY *reply,
                                  const uint32_t ids[2],
                                  const uint32_t masks[2],
                                  const uint32_t wanted[2],
                                  void *cookie,
                                  uint32_t (*read)(void *, uint32_t),
                                  void (*write)(void *, uint32_t, uint32_t),
                                  uint32_t bytes)
{
    uint32_t existing[2] = { UINT32_MAX, UINT32_MAX };
    uint32_t free_slots[2] = { UINT32_MAX, UINT32_MAX };
    uint32_t free_count = 0;
    uint32_t written[2] = { UINT32_MAX, UINT32_MAX };
    if (!reply) return DSB_BAD_CONFIG;
    memset(reply, 0, sizeof(*reply));
    reply->size = sizeof(*reply); reply->version = DADA_SMMU_BROKER_VERSION;
    reply->slot[0] = reply->slot[1] = UINT32_MAX;
    if (!read || !write || bytes != 0x100000) return reply->route_reason = DSB_BAD_CONFIG;
    DssRead(&reply->snapshot, cookie, read, bytes);
    if (reply->snapshot.dma_guard_reason) return reply->route_reason = DSB_BAD_CONFIG;
    uint32_t count = reply->snapshot.scanned_groups;
    if (count > 127) count = 127;
    uint32_t control = reply->snapshot.stream[0].s2cr;
    for (uint32_t slot = 0; slot < count; slot++) {
        uint32_t smr = read(cookie, 0x800 + slot * 4);
        if (smr == UINT32_MAX) return reply->route_reason = DSB_IO_ERROR;
        if (!(smr & 0x80000000u)) {
            if (free_count < 2) free_slots[free_count++] = slot;
            else { free_slots[0] = free_slots[1]; free_slots[1] = slot; }
            continue;
        }
        for (uint32_t k = 0; k < 2; k++) {
            if (((smr ^ ids[k]) & ~((smr >> 16) | masks[k]) & 0x7fffu) == 0) {
                if (existing[k] != UINT32_MAX || smr != wanted[k]) return reply->route_reason = DSB_CONFLICT;
                if (read(cookie, 0xc00 + slot * 4) != control) return reply->route_reason = DSB_CONFLICT;
                existing[k] = slot;
            }
        }
    }
    uint32_t needed = (existing[0] == UINT32_MAX) + (existing[1] == UINT32_MAX);
    if (free_count < needed) return reply->route_reason = DSB_NO_SLOT;
    uint32_t take = free_count - needed;
    for (uint32_t k = 0; k < 2; k++) {
        if (existing[k] != UINT32_MAX) {
            reply->slot[k] = existing[k]; reply->smr[k] = wanted[k];
            continue;
        }
        uint32_t slot = free_slots[take++];
        if (read(cookie, 0x800 + slot * 4) & 0x80000000u) {
            for (uint32_t r = 0; r < 2; r++) if (written[r] != UINT32_MAX) write(cookie, 0x800 + written[r] * 4, 0);
            return reply->route_reason = DSB_CONFLICT;
        }
        write(cookie, 0xc00 + slot * 4, control);
        write(cookie, 0x800 + slot * 4, wanted[k]);
        written[k] = slot;
        if (read(cookie, 0xc00 + slot * 4) != control || read(cookie, 0x800 + slot * 4) != wanted[k]) {
            for (uint32_t r = 0; r < 2; r++) if (written[r] != UINT32_MAX) write(cookie, 0x800 + written[r] * 4, 0);
            return reply->route_reason = DSB_IO_ERROR;
        }
        reply->slot[k] = slot; reply->smr[k] = wanted[k];
    }
    reply->s2cr = control;
    return DSB_OK;
}

int DsbConfigureFastrpc(DSB_FASTRPC_REPLY *reply, void *cookie,
                        uint32_t (*read)(void *, uint32_t),
                        void (*write)(void *, uint32_t, uint32_t), uint32_t bytes)
{
    /* Fixed Xiaomi 15 (dada) ADSP FastRPC compute-cb@1 (reg = <3>):
     * iommus = <&apps_smmu 0x1003 0x80>, <&apps_smmu 0x1043 0x20>. */
    static const uint32_t ids[2] = { 0x1003u, 0x1043u };
    static const uint32_t masks[2] = { 0x80u, 0x20u };
    static const uint32_t wanted[2] = { 0x80801003u, 0x80201043u };
    return DsbConfigureStreamPair(reply, ids, masks, wanted, cookie, read, write, bytes);
}

int DsbConfigureAudio(DSB_AUDIO_REPLY *reply, void *cookie,
                      uint32_t (*read)(void *, uint32_t),
                      void (*write)(void *, uint32_t, uint32_t), uint32_t bytes)
{
    /* Fixed Xiaomi 15 (dada) ADSP AudioReach q6apmdai (SID=1):
     * iommus = <&apps_smmu 0x1001 0x80>, <&apps_smmu 0x1041 0x20>. */
    static const uint32_t ids[2] = { 0x1001u, 0x1041u };
    static const uint32_t masks[2] = { 0x80u, 0x20u };
    static const uint32_t wanted[2] = { 0x80801001u, 0x80201041u };
    return DsbConfigureStreamPair(reply, ids, masks, wanted, cookie, read, write, bytes);
}

int DsbConfigureCamera(DSB_CAMERA_REPLY *reply, void *cookie,
                       uint32_t (*read)(void *, uint32_t),
                       void (*write)(void *, uint32_t, uint32_t), uint32_t bytes)
{
    /* Fixed Xiaomi 15 (dada) Camera ISP/ICP Apps SMMU SIDs (verified from live.dtb):
     * cam_smmu_icp:  0x1820/0x00, 0x1800/0xC0, 0x1980/0x00
     * cam_smmu_ife:  0x1C00/0x00
     * cam_smmu_cdm:  0x1860/0x00
     * cam_smmu_jpeg: 0x18A0/0x00 */
    static const uint32_t ids[DADA_SMMU_CAMERA_STREAM_COUNT] = {
        0x1820u, 0x1800u, 0x1980u, 0x1C00u, 0x1860u, 0x18A0u
    };
    static const uint32_t masks[DADA_SMMU_CAMERA_STREAM_COUNT] = {
        0x0000u, 0x00C0u, 0x0000u, 0x0000u, 0x0000u, 0x0000u
    };
    static const uint32_t wanted[DADA_SMMU_CAMERA_STREAM_COUNT] = {
        0x80001820u, 0x80C01800u, 0x80001980u, 0x80001C00u, 0x80001860u, 0x800018A0u
    };
    uint32_t existing[DADA_SMMU_CAMERA_STREAM_COUNT];
    uint32_t free_slots[DADA_SMMU_CAMERA_STREAM_COUNT];
    uint32_t written[DADA_SMMU_CAMERA_STREAM_COUNT];
    uint32_t free_count = 0;

    if (!reply) return DSB_BAD_CONFIG;
    memset(reply, 0, sizeof(*reply));
    reply->size = sizeof(*reply);
    reply->version = DADA_SMMU_BROKER_VERSION;
    for (uint32_t k = 0; k < DADA_SMMU_CAMERA_STREAM_COUNT; k++) {
        reply->slot[k] = existing[k] = free_slots[k] = written[k] = UINT32_MAX;
    }
    if (!read || !write || bytes != 0x100000) return reply->route_reason = DSB_BAD_CONFIG;
    DssRead(&reply->snapshot, cookie, read, bytes);
    if (reply->snapshot.dma_guard_reason) return reply->route_reason = DSB_BAD_CONFIG;

    uint32_t count = reply->snapshot.scanned_groups;
    if (count > 127) count = 127;
    uint32_t control = reply->snapshot.stream[0].s2cr;

    for (uint32_t slot = 0; slot < count; slot++) {
        uint32_t smr = read(cookie, 0x800 + slot * 4);
        if (smr == UINT32_MAX) return reply->route_reason = DSB_IO_ERROR;
        if (!(smr & 0x80000000u)) {
            if (free_count < DADA_SMMU_CAMERA_STREAM_COUNT) {
                free_slots[free_count++] = slot;
            } else {
                for (uint32_t j = 0; j + 1u < DADA_SMMU_CAMERA_STREAM_COUNT; j++) {
                    free_slots[j] = free_slots[j + 1u];
                }
                free_slots[DADA_SMMU_CAMERA_STREAM_COUNT - 1u] = slot;
            }
            continue;
        }
        for (uint32_t k = 0; k < DADA_SMMU_CAMERA_STREAM_COUNT; k++) {
            if (((smr ^ ids[k]) & ~((smr >> 16) | masks[k]) & 0x7fffu) == 0) {
                if (existing[k] != UINT32_MAX || smr != wanted[k]) return reply->route_reason = DSB_CONFLICT;
                if (read(cookie, 0xc00 + slot * 4) != control) return reply->route_reason = DSB_CONFLICT;
                existing[k] = slot;
            }
        }
    }

    uint32_t needed = 0;
    for (uint32_t k = 0; k < DADA_SMMU_CAMERA_STREAM_COUNT; k++) {
        if (existing[k] == UINT32_MAX) needed++;
    }
    if (free_count < needed) return reply->route_reason = DSB_NO_SLOT;

    uint32_t take = free_count - needed;
    for (uint32_t k = 0; k < DADA_SMMU_CAMERA_STREAM_COUNT; k++) {
        if (existing[k] != UINT32_MAX) {
            reply->slot[k] = existing[k];
            reply->smr[k] = wanted[k];
            continue;
        }
        uint32_t slot = free_slots[take++];
        if (read(cookie, 0x800 + slot * 4) & 0x80000000u) {
            for (uint32_t r = 0; r < DADA_SMMU_CAMERA_STREAM_COUNT; r++) {
                if (written[r] != UINT32_MAX) write(cookie, 0x800 + written[r] * 4, 0);
            }
            return reply->route_reason = DSB_CONFLICT;
        }
        write(cookie, 0xc00 + slot * 4, control);
        write(cookie, 0x800 + slot * 4, wanted[k]);
        written[k] = slot;
        if (read(cookie, 0xc00 + slot * 4) != control || read(cookie, 0x800 + slot * 4) != wanted[k]) {
            for (uint32_t r = 0; r < DADA_SMMU_CAMERA_STREAM_COUNT; r++) {
                if (written[r] != UINT32_MAX) write(cookie, 0x800 + written[r] * 4, 0);
            }
            return reply->route_reason = DSB_IO_ERROR;
        }
        reply->slot[k] = slot;
        reply->smr[k] = wanted[k];
    }
    reply->s2cr = control;
    return DSB_OK;
}

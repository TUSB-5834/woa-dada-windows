/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "core.h"
#include <string.h>

static int StreamsOverlap(uint32_t id_a, uint32_t mask_a, uint32_t id_b, uint32_t mask_b) {
    return (((id_a ^ id_b) & ~(mask_a | mask_b) & 0x7FFFu) == 0u);
}

int DadaSmmuMapStreams(
    DADA_SMMU_MAP_REPLY *reply,
    uint32_t count,
    const uint32_t *ids,
    const uint32_t *masks,
    void *cookie,
    DADA_SMMU_READ_FN read,
    DADA_SMMU_WRITE_FN write,
    uint32_t aperture_bytes,
    uint32_t *writes_performed_out
) {
    static const uint32_t reserved_sids[3] = { 0x0060u, 0x00B6u, 0x00A3u }; /* UFS, Touch GPI, Touch QUP */
    uint32_t clean_ids[DADA_SMMU_MAX_REQ_STREAMS] = { 0 };
    uint32_t clean_masks[DADA_SMMU_MAX_REQ_STREAMS] = { 0 };
    uint32_t wanted[DADA_SMMU_MAX_REQ_STREAMS] = { 0 };
    uint32_t existing[DADA_SMMU_MAX_REQ_STREAMS];
    uint32_t free_slots[DADA_SMMU_MAX_REQ_STREAMS];
    uint32_t written[DADA_SMMU_MAX_REQ_STREAMS];
    uint32_t free_ring_count = 0u;
    uint32_t total_free = 0u;
    uint32_t writes_done = 0u;

    if (writes_performed_out) *writes_performed_out = 0u;
    if (!reply) return DSB_BAD_CONFIG;

    memset(reply, 0, sizeof(*reply));
    reply->size = sizeof(*reply);
    reply->version = DADA_SMMU_BROKER_VERSION;
    for (uint32_t k = 0u; k < DADA_SMMU_MAX_REQ_STREAMS; k++) {
        reply->slots[k] = UINT32_MAX;
        existing[k] = UINT32_MAX;
        free_slots[k] = UINT32_MAX;
        written[k] = UINT32_MAX;
    }

    if (!read || !write || !ids || !masks ||
        aperture_bytes != DADA_SMMU_APERTURE_BYTES ||
        count == 0u || count > DADA_SMMU_MAX_REQ_STREAMS) {
        return (int)(reply->route_reason = DSB_BAD_CONFIG);
    }

    for (uint32_t k = 0u; k < count; k++) {
        if (ids[k] > 0x7FFFu || masks[k] > 0x7FFFu) {
            return (int)(reply->route_reason = DSB_BAD_CONFIG);
        }
        clean_masks[k] = masks[k];
        clean_ids[k] = ids[k] & ~masks[k];
        wanted[k] = 0x80000000u | (clean_masks[k] << 16) | clean_ids[k];

        /* Never allow clients to alias UFS or Touch reserved SIDs. */
        for (uint32_t r = 0u; r < 3u; r++) {
            if (StreamsOverlap(clean_ids[k], clean_masks[k], reserved_sids[r], 0u)) {
                return (int)(reply->route_reason = DSB_CONFLICT);
            }
        }
        /* Reject internal overlaps within the same request. */
        for (uint32_t j = 0u; j < k; j++) {
            if (StreamsOverlap(clean_ids[k], clean_masks[k], clean_ids[j], clean_masks[j])) {
                return (int)(reply->route_reason = DSB_CONFLICT);
            }
        }
    }

    DssRead(&reply->snapshot, cookie, read, aperture_bytes);
    if (reply->snapshot.dma_guard_reason) {
        return (int)(reply->route_reason = DSB_BAD_CONFIG);
    }

    uint32_t group_count = reply->snapshot.scanned_groups;
    if (group_count > 127u) group_count = 127u; /* Leave group 127 untouched. */
    uint32_t control = reply->snapshot.stream[0].s2cr;

    for (uint32_t slot = 0u; slot < group_count; slot++) {
        uint32_t smr = read(cookie, 0x800u + slot * 4u);
        if (smr == UINT32_MAX) {
            return (int)(reply->route_reason = DSB_IO_ERROR);
        }
        if (!(smr & 0x80000000u)) {
            total_free++;
            if (free_ring_count < DADA_SMMU_MAX_REQ_STREAMS) {
                free_slots[free_ring_count++] = slot;
            } else {
                for (uint32_t s = 0u; s + 1u < DADA_SMMU_MAX_REQ_STREAMS; s++) {
                    free_slots[s] = free_slots[s + 1u];
                }
                free_slots[DADA_SMMU_MAX_REQ_STREAMS - 1u] = slot;
            }
            continue;
        }
        uint32_t existing_id = smr & 0x7FFFu;
        uint32_t existing_mask = (smr >> 16) & 0x7FFFu;
        for (uint32_t k = 0u; k < count; k++) {
            if (StreamsOverlap(existing_id, existing_mask, clean_ids[k], clean_masks[k])) {
                if (existing[k] != UINT32_MAX || smr != wanted[k]) {
                    return (int)(reply->route_reason = DSB_CONFLICT);
                }
                if (read(cookie, 0xC00u + slot * 4u) != control) {
                    return (int)(reply->route_reason = DSB_CONFLICT);
                }
                existing[k] = slot;
            }
        }
    }

    uint32_t needed = 0u;
    for (uint32_t k = 0u; k < count; k++) {
        if (existing[k] == UINT32_MAX) needed++;
    }

    /* Always preserve free slots needed by Touch (0xB6/0xA3) if Touch has not started yet. */
    uint32_t touch_reserve = 0u;
    if (reply->snapshot.stream[1].matches == 0u) touch_reserve++;
    if (reply->snapshot.stream[2].matches == 0u) touch_reserve++;

    if (needed > free_ring_count || (needed + touch_reserve) > total_free) {
        return (int)(reply->route_reason = DSB_NO_SLOT);
    }

    uint32_t take = free_ring_count - needed;
    for (uint32_t k = 0u; k < count; k++) {
        if (existing[k] != UINT32_MAX) {
            reply->slots[k] = existing[k];
            reply->smrs[k] = wanted[k];
            continue;
        }
        uint32_t slot = free_slots[take++];
        if (read(cookie, 0x800u + slot * 4u) & 0x80000000u) {
            for (uint32_t r = 0u; r < count; r++) {
                if (written[r] != UINT32_MAX) write(cookie, 0x800u + written[r] * 4u, 0u);
            }
            return (int)(reply->route_reason = DSB_CONFLICT);
        }
        write(cookie, 0xC00u + slot * 4u, control);
        write(cookie, 0x800u + slot * 4u, wanted[k]);
        written[k] = slot;
        writes_done += 2u;
        if (read(cookie, 0xC00u + slot * 4u) != control ||
            read(cookie, 0x800u + slot * 4u) != wanted[k]) {
            for (uint32_t r = 0u; r < count; r++) {
                if (written[r] != UINT32_MAX) write(cookie, 0x800u + written[r] * 4u, 0u);
            }
            return (int)(reply->route_reason = DSB_IO_ERROR);
        }
        reply->slots[k] = slot;
        reply->smrs[k] = wanted[k];
    }

    reply->count = count;
    reply->s2cr = control;
    reply->route_reason = DSB_OK;
    if (writes_performed_out) *writes_performed_out = writes_done;
    return DSB_OK;
}

int DadaSmmuConfigureWlan(DSB_REPLY *reply, void *cookie,
                          DADA_SMMU_READ_FN read, DADA_SMMU_WRITE_FN write,
                          uint32_t aperture_bytes, uint32_t *writes_performed_out) {
    static const uint32_t ids[1] = { 0x1400u };
    static const uint32_t masks[1] = { 0x0001u };
    DADA_SMMU_MAP_REPLY map;
    if (!reply) return DSB_BAD_CONFIG;
    int rc = DadaSmmuMapStreams(&map, 1u, ids, masks, cookie, read, write,
                                aperture_bytes, writes_performed_out);
    memset(reply, 0, sizeof(*reply));
    reply->size = sizeof(*reply);
    reply->version = DADA_SMMU_BROKER_VERSION;
    reply->snapshot = map.snapshot;
    reply->slot = map.slots[0];
    reply->smr = map.smrs[0];
    reply->s2cr = map.s2cr;
    reply->route_reason = map.route_reason;
    return rc;
}

static int ConfigurePair(DSB_FASTRPC_REPLY *reply,
                         const uint32_t ids[2], const uint32_t masks[2],
                         void *cookie, DADA_SMMU_READ_FN read, DADA_SMMU_WRITE_FN write,
                         uint32_t aperture_bytes, uint32_t *writes_performed_out) {
    DADA_SMMU_MAP_REPLY map;
    if (!reply) return DSB_BAD_CONFIG;
    int rc = DadaSmmuMapStreams(&map, 2u, ids, masks, cookie, read, write,
                                aperture_bytes, writes_performed_out);
    memset(reply, 0, sizeof(*reply));
    reply->size = sizeof(*reply);
    reply->version = DADA_SMMU_BROKER_VERSION;
    reply->snapshot = map.snapshot;
    reply->slot[0] = map.slots[0];
    reply->slot[1] = map.slots[1];
    reply->smr[0] = map.smrs[0];
    reply->smr[1] = map.smrs[1];
    reply->s2cr = map.s2cr;
    reply->route_reason = map.route_reason;
    return rc;
}

int DadaSmmuConfigureFastrpc(DSB_FASTRPC_REPLY *reply, void *cookie,
                             DADA_SMMU_READ_FN read, DADA_SMMU_WRITE_FN write,
                             uint32_t aperture_bytes, uint32_t *writes_performed_out) {
    static const uint32_t ids[2] = { 0x1003u, 0x1043u };
    static const uint32_t masks[2] = { 0x0080u, 0x0020u };
    return ConfigurePair(reply, ids, masks, cookie, read, write, aperture_bytes, writes_performed_out);
}

int DadaSmmuConfigureAudio(DSB_AUDIO_REPLY *reply, void *cookie,
                           DADA_SMMU_READ_FN read, DADA_SMMU_WRITE_FN write,
                           uint32_t aperture_bytes, uint32_t *writes_performed_out) {
    static const uint32_t ids[2] = { 0x1001u, 0x1041u };
    static const uint32_t masks[2] = { 0x0080u, 0x0020u };
    return ConfigurePair(reply, ids, masks, cookie, read, write, aperture_bytes, writes_performed_out);
}

int DadaSmmuConfigureIr(DSB_IR_REPLY *reply, void *cookie,
                        DADA_SMMU_READ_FN read, DADA_SMMU_WRITE_FN write,
                        uint32_t aperture_bytes, uint32_t *writes_performed_out) {
    static const uint32_t ids[2] = { 0x0436u, 0x0423u };
    static const uint32_t masks[2] = { 0x0000u, 0x0000u };
    return ConfigurePair(reply, ids, masks, cookie, read, write, aperture_bytes, writes_performed_out);
}

void DadaSmmuRecordAudit(
    DADA_SMMU_AUDIT_ENTRY clients[DADA_SMMU_MAX_AUDIT_CLIENTS],
    uint32_t *active_clients,
    uint32_t client_tag,
    uint32_t count,
    const uint32_t slots[DADA_SMMU_MAX_REQ_STREAMS],
    const uint32_t smrs[DADA_SMMU_MAX_REQ_STREAMS]
) {
    if (!clients || !active_clients || count == 0u || count > DADA_SMMU_MAX_REQ_STREAMS) return;
    uint32_t n = *active_clients;
    if (n > DADA_SMMU_MAX_AUDIT_CLIENTS) n = DADA_SMMU_MAX_AUDIT_CLIENTS;

    for (uint32_t i = 0u; i < n; i++) {
        if (clients[i].client_tag == client_tag && clients[i].count == count &&
            clients[i].smrs[0] == smrs[0]) {
            clients[i].hits++;
            for (uint32_t k = 0u; k < count; k++) {
                clients[i].slots[k] = slots[k];
                clients[i].smrs[k] = smrs[k];
            }
            return;
        }
    }

    if (n < DADA_SMMU_MAX_AUDIT_CLIENTS) {
        DADA_SMMU_AUDIT_ENTRY *e = &clients[n];
        memset(e, 0, sizeof(*e));
        e->client_tag = client_tag;
        e->count = count;
        e->hits = 1u;
        for (uint32_t k = 0u; k < count; k++) {
            e->slots[k] = slots[k];
            e->smrs[k] = smrs[k];
        }
        *active_clients = n + 1u;
    }
}

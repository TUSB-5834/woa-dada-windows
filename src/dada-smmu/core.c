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
    /* Reserved SIDs: UFS (0x60), Touch GPI (0xB6), Touch QUP (0xA3), Display MDP (0x800). */
    static const uint32_t reserved_sids[4] = { 0x0060u, 0x00B6u, 0x00A3u, 0x0800u };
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

        /* Never allow clients to alias UFS, Touch, or Display reserved SIDs. */
        for (uint32_t r = 0u; r < 4u; r++) {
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

static int IsAllowedIsolatedActlr(uint32_t actlr) {
    return (actlr == 0x00000001u || actlr == 0x00000003u || actlr == 0x00000103u);
}

static int IsAllowedIsolatedSctlr(uint32_t sctlr) {
    return (sctlr == 0x00000100u || sctlr == 0x009F0100u);
}

static int IsCameraStream(uint32_t id, uint32_t mask) {
    return ((id & 0x7800u) == 0x1800u && (mask & 0x7800u) == 0u);
}

static void RollbackIsolatedSlots(
    uint32_t count,
    const uint32_t existing[DADA_SMMU_MAX_REQ_STREAMS],
    const uint32_t existing_s2cr[DADA_SMMU_MAX_REQ_STREAMS],
    const uint8_t rerouted[DADA_SMMU_MAX_REQ_STREAMS],
    const uint32_t written[DADA_SMMU_MAX_REQ_STREAMS],
    void *cookie,
    DADA_SMMU_WRITE_FN write
) {
    for (uint32_t r = 0u; r < count; r++) {
        if (written[r] != UINT32_MAX) {
            write(cookie, 0x800u + written[r] * 4u, 0u);
        }
        if (rerouted[r] && existing[r] != UINT32_MAX) {
            write(cookie, 0xC00u + existing[r] * 4u, existing_s2cr[r]);
        }
    }
}

int DadaSmmuMapIsolatedStreams(
    DADA_SMMU_MAP_REPLY *reply,
    uint32_t count,
    const uint32_t *ids,
    const uint32_t *masks,
    uint32_t actlr,
    uint32_t sctlr,
    void *cookie,
    DADA_SMMU_READ_FN read,
    DADA_SMMU_WRITE_FN write,
    uint32_t aperture_bytes,
    uint32_t *writes_performed_out
) {
    /* Reserved SIDs: UFS (0x60), Touch GPI (0xB6), Touch QUP (0xA3), Display MDP (0x800). */
    static const uint32_t reserved_sids[4] = { 0x0060u, 0x00B6u, 0x00A3u, 0x0800u };
    static const uint32_t kIsolatedCbar = 0x0001F000u;      /* Stage-1 with Stage-2 bypass, WB-WA */
    static const uint32_t kSctlrCompareMask = 0x0FFF01FFu;  /* M=0, CFCFG=0, CFIE=0, HUPCF=1, MTCFG/MemAttr/SHCFG */

    uint32_t clean_ids[DADA_SMMU_MAX_REQ_STREAMS] = { 0 };
    uint32_t clean_masks[DADA_SMMU_MAX_REQ_STREAMS] = { 0 };
    uint32_t wanted[DADA_SMMU_MAX_REQ_STREAMS] = { 0 };
    uint32_t existing[DADA_SMMU_MAX_REQ_STREAMS];
    uint32_t existing_s2cr[DADA_SMMU_MAX_REQ_STREAMS];
    uint8_t  rerouted[DADA_SMMU_MAX_REQ_STREAMS] = { 0 };
    uint32_t free_slots[DADA_SMMU_MAX_REQ_STREAMS];
    uint32_t written[DADA_SMMU_MAX_REQ_STREAMS];
    uint32_t bank_ref_all[128] = { 0 };
    uint32_t bank_ref_req[128] = { 0 };
    uint32_t bank_ref_non_cam[128] = { 0 };
    uint8_t  bank_ref_reserved[128] = { 0 };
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
        existing_s2cr[k] = UINT32_MAX;
        free_slots[k] = UINT32_MAX;
        written[k] = UINT32_MAX;
    }

    if (!read || !write || !ids || !masks ||
        aperture_bytes != DADA_SMMU_APERTURE_BYTES ||
        count == 0u || count > DADA_SMMU_MAX_REQ_STREAMS ||
        !IsAllowedIsolatedActlr(actlr) || !IsAllowedIsolatedSctlr(sctlr)) {
        return (int)(reply->route_reason = DSB_BAD_CONFIG);
    }

    for (uint32_t k = 0u; k < count; k++) {
        if (ids[k] > 0x7FFFu || masks[k] > 0x7FFFu) {
            return (int)(reply->route_reason = DSB_BAD_CONFIG);
        }
        clean_masks[k] = masks[k];
        clean_ids[k] = ids[k] & ~masks[k];
        wanted[k] = 0x80000000u | (clean_masks[k] << 16) | clean_ids[k];

        for (uint32_t r = 0u; r < 4u; r++) {
            if (StreamsOverlap(clean_ids[k], clean_masks[k], reserved_sids[r], 0u)) {
                return (int)(reply->route_reason = DSB_CONFLICT);
            }
        }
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

    uint32_t id1 = reply->snapshot.idr1;
    if (id1 == UINT32_MAX) {
        return (int)(reply->route_reason = DSB_IO_ERROR);
    }
    uint32_t banks = id1 & 0xFFu;
    if (banks <= 8u) {
        return (int)(reply->route_reason = DSB_NO_SLOT);
    }
    uint32_t shift = (id1 & 0x80000000u) ? 16u : 12u;
    uint32_t pages = 1u << (((id1 >> 28) & 7u) + 1u);
    uint64_t gr1_base64 = 1ULL << shift;
    uint64_t cb_base64 = (uint64_t)pages << shift;
    uint64_t cb_stride64 = 1ULL << shift;
    if (gr1_base64 + 0x1000ULL > aperture_bytes || cb_base64 >= aperture_bytes) {
        return (int)(reply->route_reason = DSB_BAD_CONFIG);
    }
    uint32_t gr1_base = (uint32_t)gr1_base64;
    uint32_t cb_base = (uint32_t)cb_base64;

    uint32_t group_count = reply->snapshot.scanned_groups;
    if (group_count > 127u) group_count = 127u; /* Leave group 127 untouched. */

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

        uint32_t s2cr = read(cookie, 0xC00u + slot * 4u);
        if (s2cr == UINT32_MAX) {
            return (int)(reply->route_reason = DSB_IO_ERROR);
        }

        uint32_t existing_id = smr & 0x7FFFu;
        uint32_t existing_mask = (smr >> 16) & 0x7FFFu;
        int matched_req = 0;

        for (uint32_t k = 0u; k < count; k++) {
            if (StreamsOverlap(existing_id, existing_mask, clean_ids[k], clean_masks[k])) {
                if (existing[k] != UINT32_MAX || smr != wanted[k]) {
                    return (int)(reply->route_reason = DSB_CONFLICT);
                }
                /* Refuse to silently hijack an SMR currently attached to an active Stage-1 translating CB. */
                if ((s2cr & 0x30000u) == 0u) {
                    uint32_t cur_b = s2cr & 0xFFu;
                    uint64_t cur_cb64 = cb_base64 + ((uint64_t)cur_b << shift);
                    if (cur_b < banks && cur_cb64 + 4ULL <= aperture_bytes) {
                        uint32_t cur_sctlr = read(cookie, (uint32_t)cur_cb64);
                        if (cur_sctlr == UINT32_MAX) {
                            return (int)(reply->route_reason = DSB_IO_ERROR);
                        }
                        if ((cur_sctlr & 1u) != 0u) {
                            return (int)(reply->route_reason = DSB_CONFLICT);
                        }
                    }
                }
                existing[k] = slot;
                existing_s2cr[k] = s2cr;
                matched_req = 1;
            }
        }

        if ((s2cr & 0x30000u) == 0u && (s2cr & 0xFFu) < 128u) {
            uint32_t b = s2cr & 0xFFu;
            bank_ref_all[b]++;
            if (matched_req) {
                bank_ref_req[b]++;
            }
            if (!IsCameraStream(existing_id, existing_mask)) {
                bank_ref_non_cam[b]++;
            }
            for (uint32_t r = 0u; r < 4u; r++) {
                if (StreamsOverlap(existing_id, existing_mask, reserved_sids[r], 0u)) {
                    bank_ref_reserved[b] = 1u;
                }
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

    /* Strictly cap isolated banks to CB8..CB63 (never touch CB0..CB7). */
    uint32_t b_max = (banks > 64u) ? 64u : banks;
    uint32_t b_min = 8u;
    uint32_t chosen_bank = UINT32_MAX;
    int reused_bank = 0;

    /* Pass 1: Reuse an already-configured isolated bank in [b_max-1 .. 8] that matches
     * (CBAR == 0x0001F000, ACTLR == actlr, (SCTLR & 0x0FFF01FF) == sctlr, TTBR0 == 0)
     * and is either already referenced by one of the requested SMRs or referenced only
     * by isolated camera SMRs (and never by any reserved SID). */
    for (uint32_t step = 0u; b_max > b_min && step < (b_max - b_min); step++) {
        uint32_t b = b_max - 1u - step;
        if (bank_ref_reserved[b]) continue;
        if (bank_ref_req[b] == 0u && !(bank_ref_all[b] > 0u && bank_ref_non_cam[b] == 0u)) {
            continue;
        }
        uint64_t cb_off64 = cb_base64 + ((uint64_t)b << shift);
        if (cb_off64 + cb_stride64 > aperture_bytes) continue;
        if (gr1_base64 + 0x800ULL + ((uint64_t)b + 1ULL) * 4ULL > aperture_bytes) continue;

        uint32_t cb_off = (uint32_t)cb_off64;
        uint32_t cbar_cur = read(cookie, gr1_base + b * 4u);
        uint32_t sctlr_cur = read(cookie, cb_off + 0x00u);
        uint32_t actlr_cur = read(cookie, cb_off + 0x04u);
        uint32_t ttbr0_lo = read(cookie, cb_off + 0x20u);
        uint32_t ttbr0_hi = read(cookie, cb_off + 0x24u);
        if (cbar_cur == UINT32_MAX || sctlr_cur == UINT32_MAX ||
            actlr_cur == UINT32_MAX || ttbr0_lo == UINT32_MAX || ttbr0_hi == UINT32_MAX) {
            return (int)(reply->route_reason = DSB_IO_ERROR);
        }
        if (cbar_cur == kIsolatedCbar &&
            actlr_cur == actlr &&
            (sctlr_cur & kSctlrCompareMask) == sctlr &&
            ttbr0_lo == 0u && ttbr0_hi == 0u) {
            chosen_bank = b;
            reused_bank = 1;
            break;
        }
    }

    /* Pass 2: Allocate the highest completely unused bank in [b_max-1 .. 8]
     * (not referenced by any valid S2CR, SCTLR.M == 0, TTBR0 == 0). */
    if (chosen_bank == UINT32_MAX) {
        for (uint32_t step = 0u; b_max > b_min && step < (b_max - b_min); step++) {
            uint32_t b = b_max - 1u - step;
            if (bank_ref_all[b] != 0u) continue;
            uint64_t cb_off64 = cb_base64 + ((uint64_t)b << shift);
            if (cb_off64 + cb_stride64 > aperture_bytes) continue;
            if (gr1_base64 + 0x800ULL + ((uint64_t)b + 1ULL) * 4ULL > aperture_bytes) continue;

            uint32_t cb_off = (uint32_t)cb_off64;
            uint32_t sctlr_cur = read(cookie, cb_off + 0x00u);
            uint32_t ttbr0_lo = read(cookie, cb_off + 0x20u);
            uint32_t ttbr0_hi = read(cookie, cb_off + 0x24u);
            if (sctlr_cur == UINT32_MAX || ttbr0_lo == UINT32_MAX || ttbr0_hi == UINT32_MAX) {
                return (int)(reply->route_reason = DSB_IO_ERROR);
            }
            if ((sctlr_cur & 1u) != 0u) continue;
            if (ttbr0_lo != 0u || ttbr0_hi != 0u) continue;

            chosen_bank = b;
            reused_bank = 0;
            break;
        }
    }

    if (chosen_bank == UINT32_MAX) {
        return (int)(reply->route_reason = DSB_NO_SLOT);
    }

    /* Program the isolated Context Bank before routing any SMRs to it. */
    if (!reused_bank) {
        uint32_t cb_off = cb_base + (chosen_bank << shift);
        uint32_t cb0_cba2r = read(cookie, gr1_base + 0x800u);
        uint32_t vmid_hi = (cb0_cba2r != UINT32_MAX) ? (cb0_cba2r & 0xFFFF0000u) : 0u;
        uint32_t cba2r_val = vmid_hi | 1u; /* VA64 = 1 */

        write(cookie, cb_off + 0x00u, 0u);
        write(cookie, cb_off + 0x58u, 0xFFFFFFFFu);
        write(cookie, gr1_base + 0x800u + chosen_bank * 4u, cba2r_val);
        write(cookie, gr1_base + chosen_bank * 4u, kIsolatedCbar);
        write(cookie, cb_off + 0x04u, actlr);
        write(cookie, cb_off + 0x00u, sctlr);
        write(cookie, cb_off + 0x58u, 0xFFFFFFFFu);
        writes_done += 7u;

        uint32_t cbar_rb = read(cookie, gr1_base + chosen_bank * 4u);
        uint32_t cba2r_rb = read(cookie, gr1_base + 0x800u + chosen_bank * 4u);
        uint32_t actlr_rb = read(cookie, cb_off + 0x04u);
        uint32_t sctlr_rb = read(cookie, cb_off + 0x00u);
        if (cbar_rb != kIsolatedCbar ||
            (cba2r_rb & 1u) != 1u ||
            actlr_rb != actlr ||
            (sctlr_rb & kSctlrCompareMask) != sctlr) {
            return (int)(reply->route_reason = DSB_IO_ERROR);
        }
    }

    uint32_t s2cr_val = chosen_bank; /* TYPE=0 (translation context), CBNDX=chosen_bank */
    uint32_t take = free_ring_count - needed;

    for (uint32_t k = 0u; k < count; k++) {
        if (existing[k] != UINT32_MAX) {
            uint32_t slot = existing[k];
            if (existing_s2cr[k] != s2cr_val) {
                write(cookie, 0xC00u + slot * 4u, s2cr_val);
                rerouted[k] = 1u;
                writes_done += 1u;
                if (read(cookie, 0xC00u + slot * 4u) != s2cr_val) {
                    RollbackIsolatedSlots(count, existing, existing_s2cr, rerouted, written, cookie, write);
                    return (int)(reply->route_reason = DSB_IO_ERROR);
                }
            }
            reply->slots[k] = slot;
            reply->smrs[k] = wanted[k];
            continue;
        }

        uint32_t slot = free_slots[take++];
        if (read(cookie, 0x800u + slot * 4u) & 0x80000000u) {
            RollbackIsolatedSlots(count, existing, existing_s2cr, rerouted, written, cookie, write);
            return (int)(reply->route_reason = DSB_CONFLICT);
        }
        write(cookie, 0xC00u + slot * 4u, s2cr_val);
        write(cookie, 0x800u + slot * 4u, wanted[k]);
        written[k] = slot;
        writes_done += 2u;
        if (read(cookie, 0xC00u + slot * 4u) != s2cr_val ||
            read(cookie, 0x800u + slot * 4u) != wanted[k]) {
            RollbackIsolatedSlots(count, existing, existing_s2cr, rerouted, written, cookie, write);
            return (int)(reply->route_reason = DSB_IO_ERROR);
        }
        reply->slots[k] = slot;
        reply->smrs[k] = wanted[k];
    }

    reply->count = count;
    reply->s2cr = s2cr_val;
    reply->route_reason = DSB_OK;
    if (writes_performed_out) *writes_performed_out = writes_done;
    return DSB_OK;
}

static uint64_t MakeStage1Block2M(uint64_t pa, uint32_t attr_idx) {
    /* ARMv8 AArch64 Stage-1 L2 2 MiB block descriptor:
     *   [1:0] = 0b01 (Block), [4:2] = AttrIdx (0=WBWA, 1=NC),
     *   [7:6] = AP[2:1] = 0b01 (RW for both privileged & unprivileged DMA masters),
     *   [9:8] = SH (3=Inner-Shareable for WBWA, 2=Outer-Shareable for NC),
     *   [10]  = AF = 1, [11] = nG = 1 (ASID-tagged). */
    const uint64_t aligned_pa = pa & 0x0000FFFFFFE00000ULL;
    if (attr_idx == DADA_SMMU_STAGE1_ATTR_NC) {
        return aligned_pa | (1ULL << 11) | (1ULL << 10) | (2ULL << 8) | (1ULL << 6) | (1ULL << 2) | 0x1ULL;
    }
    return aligned_pa | (1ULL << 11) | (1ULL << 10) | (3ULL << 8) | (1ULL << 6) | (0ULL << 2) | 0x1ULL;
}

static int ValidateStage1Sinkhole(const DADA_SMMU_STAGE1_REQ *req) {
    static const uint64_t kWinEnd  = 0x0000000100000000ULL;
    static const uint64_t kBlkSize = 0x0000000000200000ULL;
    static const uint64_t kBlkMask = kBlkSize - 1ULL;

    if ((req->Flags & DADA_SMMU_STAGE1_FLAG_ENABLE) == 0u ||
        (req->Flags & DADA_SMMU_STAGE1_FLAG_FULL_DDR_2G) == 0u ||
        req->RangeCount != 2u) {
        return 0;
    }
    for (uint32_t i = 0u; i < 2u; i++) {
        uint64_t pa = req->Ranges[i].PhysAddr;
        uint64_t sz = req->Ranges[i].SizeBytes;
        if (pa == 0ULL || pa >= kWinEnd || (pa & kBlkMask) != 0ULL ||
            sz < kBlkSize || req->Ranges[i].AttrIdx > DADA_SMMU_STAGE1_ATTR_NC) {
            return 0;
        }
    }
    return 1;
}

int DadaSmmuBuildStage1Tables(
    uint64_t *pt_va,
    uint64_t pt_pa,
    const DADA_SMMU_STAGE1_REQ *req,
    uint32_t *mapped_blocks_out
) {
    static const uint64_t kWinBase = 0x0000000080000000ULL; /* 2 GiB */
    static const uint64_t kWinEnd  = 0x0000000100000000ULL; /* 4 GiB (exclusive) */
    static const uint64_t kBlkSize = 0x0000000000200000ULL; /* 2 MiB */
    static const uint64_t kBlkMask = kBlkSize - 1ULL;

    if (mapped_blocks_out) *mapped_blocks_out = 0u;
    if (!pt_va || pt_pa == 0ULL || (pt_pa & 0xFFFULL) != 0ULL || (pt_pa >> 48) != 0ULL ||
        !req || req->Version != DADA_SMMU_BROKER_VERSION ||
        req->RangeCount > DADA_SMMU_STAGE1_MAX_RANGES ||
        req->DefaultAttrIdx > DADA_SMMU_STAGE1_ATTR_NC) {
        return DSB_BAD_CONFIG;
    }
    for (uint32_t i = 0u; i < req->RangeCount; i++) {
        if (req->Ranges[i].AttrIdx > DADA_SMMU_STAGE1_ATTR_NC) {
            return DSB_BAD_CONFIG;
        }
    }
    int sinkhole = ((req->Flags & DADA_SMMU_STAGE1_FLAG_SINKHOLE) != 0u);
    if (sinkhole && !ValidateStage1Sinkhole(req)) {
        return DSB_BAD_CONFIG;
    }

    memset(pt_va, 0, DADA_SMMU_STAGE1_PT_BYTES);
    uint64_t *l1         = pt_va;
    uint64_t *l2_a       = pt_va + 512u;  /* +0x1000: 0x8000_0000 .. 0xBFFF_FFFF */
    uint64_t *l2_b       = pt_va + 1024u; /* +0x2000: 0xC000_0000 .. 0xFFFF_FFFF */
    uint64_t *l2_sink_lo = pt_va + 1536u; /* +0x3000: 0x0000_0000 .. 0x7FFF_FFFF */
    uint64_t *l2_sink_hi = pt_va + 2048u; /* +0x4000: 0x1_0000_0000 .. 0xF_FFFF_FFFF */

    l1[2] = ((pt_pa + 0x1000ULL) & 0x0000FFFFFFFFF000ULL) | 0x3ULL;
    l1[3] = ((pt_pa + 0x2000ULL) & 0x0000FFFFFFFFF000ULL) | 0x3ULL;

    uint32_t mapped = 0u;
    if (sinkhole) {
        uint64_t sink_lo_desc = MakeStage1Block2M(req->Ranges[0].PhysAddr, req->Ranges[0].AttrIdx);
        uint64_t sink_hi_desc = MakeStage1Block2M(req->Ranges[1].PhysAddr, req->Ranges[1].AttrIdx);
        for (uint32_t idx = 0u; idx < 512u; idx++) {
            uint64_t pa_a = kWinBase + ((uint64_t)idx << 21);
            uint64_t pa_b = kWinBase + ((uint64_t)(idx + 512u) << 21);
            l2_a[idx] = MakeStage1Block2M(pa_a, req->DefaultAttrIdx);
            l2_b[idx] = MakeStage1Block2M(pa_b, req->DefaultAttrIdx);
            l2_sink_lo[idx] = sink_lo_desc;
            l2_sink_hi[idx] = sink_hi_desc;
        }
        uint64_t l1_sink_lo = ((pt_pa + 0x3000ULL) & 0x0000FFFFFFFFF000ULL) | 0x3ULL;
        uint64_t l1_sink_hi = ((pt_pa + 0x4000ULL) & 0x0000FFFFFFFFF000ULL) | 0x3ULL;
        l1[0] = l1_sink_lo;
        l1[1] = l1_sink_lo;
        for (uint32_t g = 4u; g < 64u; g++) {
            l1[g] = l1_sink_hi;
        }
        mapped = 32768u; /* Full 64 GiB (64 * 512 x 2 MiB blocks) mapped */
    } else if (req->RangeCount > 0u) {
        /* L1[0..1] (0..2G) and L1[4..63] (4..64G) remain 0 (INVALID). */
        for (uint32_t i = 0u; i < req->RangeCount; i++) {
            uint64_t sz = req->Ranges[i].SizeBytes;
            if (sz == 0ULL) continue;
            uint64_t start = req->Ranges[i].PhysAddr;
            uint64_t end = (start > UINT64_MAX - sz) ? UINT64_MAX : (start + sz);
            if (end <= kWinBase || start >= kWinEnd) continue;
            if (start < kWinBase) start = kWinBase;
            if (end > kWinEnd) end = kWinEnd;

            uint64_t blk_start = start & ~kBlkMask;
            uint64_t blk_end = (end + kBlkMask) & ~kBlkMask;
            for (uint64_t pa = blk_start; pa < blk_end; pa += kBlkSize) {
                uint32_t idx = (uint32_t)((pa - kWinBase) >> 21);
                uint64_t *slot = (idx < 512u) ? &l2_a[idx] : &l2_b[idx - 512u];
                *slot = MakeStage1Block2M(pa, req->Ranges[i].AttrIdx);
            }
        }
        for (uint32_t idx = 0u; idx < 512u; idx++) {
            if (l2_a[idx] != 0ULL) mapped++;
            if (l2_b[idx] != 0ULL) mapped++;
        }
    } else if ((req->Flags & DADA_SMMU_STAGE1_FLAG_FULL_DDR_2G) != 0u) {
        for (uint32_t idx = 0u; idx < 512u; idx++) {
            uint64_t pa_a = kWinBase + ((uint64_t)idx << 21);
            uint64_t pa_b = kWinBase + ((uint64_t)(idx + 512u) << 21);
            l2_a[idx] = MakeStage1Block2M(pa_a, req->DefaultAttrIdx);
            l2_b[idx] = MakeStage1Block2M(pa_b, req->DefaultAttrIdx);
        }
        mapped = 1024u;
    }

    if (mapped_blocks_out) *mapped_blocks_out = mapped;
    return DSB_OK;
}

static void WaitTlbSync(void *cookie, DADA_SMMU_READ_FN read, uint32_t cb_off) {
    for (uint32_t p = 0u; p < 1000u; p++) {
        if ((read(cookie, cb_off + 0x7F4u) & 1u) == 0u) break;
    }
}

static int ResolveStage1BlockAttr(
    const DADA_SMMU_STAGE1_REQ *req,
    uint64_t blk_pa,
    uint32_t *attr_out
) {
    static const uint64_t kWinBase = 0x0000000080000000ULL;
    static const uint64_t kWinEnd  = 0x0000000100000000ULL;
    static const uint64_t kBlkMask = 0x00000000001FFFFFULL;

    if (req->RangeCount > 0u) {
        int found = 0;
        uint32_t attr = 0u;
        for (uint32_t i = 0u; i < req->RangeCount; i++) {
            uint64_t sz = req->Ranges[i].SizeBytes;
            if (sz == 0ULL) continue;
            uint64_t start = req->Ranges[i].PhysAddr;
            uint64_t end = (start > UINT64_MAX - sz) ? UINT64_MAX : (start + sz);
            if (end <= kWinBase || start >= kWinEnd) continue;
            if (start < kWinBase) start = kWinBase;
            if (end > kWinEnd) end = kWinEnd;

            uint64_t blk_start = start & ~kBlkMask;
            uint64_t blk_end = (end + kBlkMask) & ~kBlkMask;
            if (blk_pa >= blk_start && blk_pa < blk_end) {
                found = 1;
                attr = req->Ranges[i].AttrIdx;
            }
        }
        if (found) {
            *attr_out = attr;
            return 1;
        }
        return 0;
    }
    if ((req->Flags & DADA_SMMU_STAGE1_FLAG_FULL_DDR_2G) != 0u) {
        *attr_out = req->DefaultAttrIdx;
        return 1;
    }
    return 0;
}

static int UpdateStage1TablesInPlace(
    uint64_t *pt_va,
    uint64_t pt_pa,
    const DADA_SMMU_STAGE1_REQ *req,
    uint32_t *mapped_blocks_out
) {
    static const uint64_t kWinBase = 0x0000000080000000ULL;

    if (mapped_blocks_out) *mapped_blocks_out = 0u;
    if (!pt_va || pt_pa == 0ULL || (pt_pa & 0xFFFULL) != 0ULL || (pt_pa >> 48) != 0ULL ||
        !req || req->Version != DADA_SMMU_BROKER_VERSION ||
        req->RangeCount > DADA_SMMU_STAGE1_MAX_RANGES ||
        req->DefaultAttrIdx > DADA_SMMU_STAGE1_ATTR_NC) {
        return DSB_BAD_CONFIG;
    }
    for (uint32_t i = 0u; i < req->RangeCount; i++) {
        if (req->Ranges[i].AttrIdx > DADA_SMMU_STAGE1_ATTR_NC) {
            return DSB_BAD_CONFIG;
        }
    }

    int sinkhole = ((req->Flags & DADA_SMMU_STAGE1_FLAG_SINKHOLE) != 0u);
    if (sinkhole && !ValidateStage1Sinkhole(req)) {
        return DSB_BAD_CONFIG;
    }

    volatile uint64_t *l1         = (volatile uint64_t *)pt_va;
    volatile uint64_t *l2_a       = (volatile uint64_t *)(pt_va + 512u);
    volatile uint64_t *l2_b       = (volatile uint64_t *)(pt_va + 1024u);
    volatile uint64_t *l2_sink_lo = (volatile uint64_t *)(pt_va + 1536u);
    volatile uint64_t *l2_sink_hi = (volatile uint64_t *)(pt_va + 2048u);

    uint64_t want_l1_2 = ((pt_pa + 0x1000ULL) & 0x0000FFFFFFFFF000ULL) | 0x3ULL;
    uint64_t want_l1_3 = ((pt_pa + 0x2000ULL) & 0x0000FFFFFFFFF000ULL) | 0x3ULL;
    if (l1[2] != want_l1_2) l1[2] = want_l1_2;
    if (l1[3] != want_l1_3) l1[3] = want_l1_3;

    if (sinkhole) {
        /* Pass 1: Populate identity L2_A/L2_B and sinkhole L2_SINK_LO/L2_SINK_HI before exposing L1 links. */
        uint64_t sink_lo_desc = MakeStage1Block2M(req->Ranges[0].PhysAddr, req->Ranges[0].AttrIdx);
        uint64_t sink_hi_desc = MakeStage1Block2M(req->Ranges[1].PhysAddr, req->Ranges[1].AttrIdx);
        for (uint32_t idx = 0u; idx < 512u; idx++) {
            uint64_t desc_a = MakeStage1Block2M(kWinBase + ((uint64_t)idx << 21), req->DefaultAttrIdx);
            uint64_t desc_b = MakeStage1Block2M(kWinBase + ((uint64_t)(idx + 512u) << 21), req->DefaultAttrIdx);
            if (l2_a[idx] != desc_a) l2_a[idx] = desc_a;
            if (l2_b[idx] != desc_b) l2_b[idx] = desc_b;
            if (l2_sink_lo[idx] != sink_lo_desc) l2_sink_lo[idx] = sink_lo_desc;
            if (l2_sink_hi[idx] != sink_hi_desc) l2_sink_hi[idx] = sink_hi_desc;
        }
#if defined(__aarch64__) || defined(_M_ARM64)
        __asm__ volatile("dsb sy" ::: "memory");
#endif
        /* Pass 2: Point L1[0..1] -> L2_SINK_LO and L1[4..63] -> L2_SINK_HI. */
        uint64_t l1_sink_lo = ((pt_pa + 0x3000ULL) & 0x0000FFFFFFFFF000ULL) | 0x3ULL;
        uint64_t l1_sink_hi = ((pt_pa + 0x4000ULL) & 0x0000FFFFFFFFF000ULL) | 0x3ULL;
        if (l1[0] != l1_sink_lo) l1[0] = l1_sink_lo;
        if (l1[1] != l1_sink_lo) l1[1] = l1_sink_lo;
        for (uint32_t g = 4u; g < 64u; g++) {
            if (l1[g] != l1_sink_hi) l1[g] = l1_sink_hi;
        }
#if defined(__aarch64__) || defined(_M_ARM64)
        __asm__ volatile("dsb sy" ::: "memory");
#endif
        if (mapped_blocks_out) *mapped_blocks_out = 32768u;
        return DSB_OK;
    }

    /* Pass 1: Write all slots that SHOULD be mapped so live buffers stay mapped continuously. */
    uint32_t mapped = 0u;
    for (uint32_t idx = 0u; idx < 1024u; idx++) {
        uint64_t pa = kWinBase + ((uint64_t)idx << 21);
        uint32_t attr = 0u;
        if (ResolveStage1BlockAttr(req, pa, &attr)) {
            uint64_t desc = MakeStage1Block2M(pa, attr);
            volatile uint64_t *slot = (idx < 512u) ? &l2_a[idx] : &l2_b[idx - 512u];
            if (*slot != desc) *slot = desc;
            mapped++;
        }
    }
#if defined(__aarch64__) || defined(_M_ARM64)
    __asm__ volatile("dsb sy" ::: "memory");
#endif

    /* Pass 2: Clear sinkhole L1[0..1]/L1[4..63] and unmapped L2_A/L2_B slots. */
    if (l1[0] != 0ULL) l1[0] = 0ULL;
    if (l1[1] != 0ULL) l1[1] = 0ULL;
    for (uint32_t g = 4u; g < 64u; g++) {
        if (l1[g] != 0ULL) l1[g] = 0ULL;
    }
    for (uint32_t idx = 0u; idx < 1024u; idx++) {
        uint64_t pa = kWinBase + ((uint64_t)idx << 21);
        uint32_t attr = 0u;
        if (!ResolveStage1BlockAttr(req, pa, &attr)) {
            volatile uint64_t *slot = (idx < 512u) ? &l2_a[idx] : &l2_b[idx - 512u];
            if (*slot != 0ULL) *slot = 0ULL;
        }
    }
#if defined(__aarch64__) || defined(_M_ARM64)
    __asm__ volatile("dsb sy" ::: "memory");
#endif

    if (mapped_blocks_out) *mapped_blocks_out = mapped;
    return DSB_OK;
}

int DadaSmmuConfigureStage1(
    DADA_SMMU_STAGE1_REPLY *reply,
    const DADA_SMMU_STAGE1_REQ *req,
    uint64_t *pt_va,
    uint64_t pt_pa,
    void *cookie,
    DADA_SMMU_READ_FN read,
    DADA_SMMU_WRITE_FN write,
    DADA_SMMU_WRITE64_FN write64,
    uint32_t aperture_bytes,
    uint32_t *writes_performed_out
) {
    static const uint32_t kIsolatedCbar  = 0x0001F000u; /* Stage-1 with Stage-2 bypass, WB-WA */
    static const uint32_t kBypassCbar    = 0x0001F000u; /* Isolated bypass CBAR restored on Stage-1 disable */
    static const uint32_t kBypassSctlr   = 0x00000100u; /* M=0, CFCFG=0, CFIE=0, HUPCF=1 */
    static const uint32_t kStage1Sctlr   = 0x00000101u; /* M=1, CFRE=0 (RAZ/WI, no AXI SLVERR), CFIE=0, CFCFG=0, HUPCF=1 */
    static const uint32_t kStage1Tcr     = 0x0080201Cu; /* EPD1=1, TG0=4K, SH0=OS, ORGN0=NC, IRGN0=NC, T0SZ=28 (36-bit / 64 GiB) */
    static const uint32_t kStage1Mair0   = 0x000044FFu; /* MAIR[0]=0xFF (WB-WA), MAIR[1]=0x44 (Normal-NC) */

    if (writes_performed_out) *writes_performed_out = 0u;
    if (!reply) return DSB_BAD_CONFIG;
    memset(reply, 0, sizeof(*reply));
    reply->Version = DADA_SMMU_BROKER_VERSION;

    if (!req || !read || !write || !write64 ||
        aperture_bytes != DADA_SMMU_APERTURE_BYTES ||
        req->Version != DADA_SMMU_BROKER_VERSION ||
        (req->Flags & ~(DADA_SMMU_STAGE1_FLAG_ENABLE |
                        DADA_SMMU_STAGE1_FLAG_FULL_DDR_2G |
                        DADA_SMMU_STAGE1_FLAG_SINKHOLE)) != 0u ||
        req->DefaultAttrIdx > DADA_SMMU_STAGE1_ATTR_NC ||
        req->RangeCount > DADA_SMMU_STAGE1_MAX_RANGES) {
        return DSB_BAD_CONFIG;
    }
    if (req->Actlr != 0u && !IsAllowedIsolatedActlr(req->Actlr)) {
        return DSB_BAD_CONFIG;
    }

    uint32_t id1 = read(cookie, 0x24u);
    if (id1 == UINT32_MAX) return DSB_IO_ERROR;
    uint32_t banks = id1 & 0xFFu;
    if (req->CbIndex < 8u || req->CbIndex >= banks) {
        return DSB_BAD_CONFIG;
    }

    uint32_t shift = (id1 & 0x80000000u) ? 16u : 12u;
    uint32_t pages = 1u << (((id1 >> 28) & 7u) + 1u);
    uint64_t gr1_base64 = 1ULL << shift;
    uint64_t cb_base64 = (uint64_t)pages << shift;
    uint64_t cb_stride64 = 1ULL << shift;
    uint64_t cb_off64 = cb_base64 + ((uint64_t)req->CbIndex << shift);
    if (gr1_base64 + 0x800ULL + ((uint64_t)req->CbIndex + 1ULL) * 4ULL > aperture_bytes ||
        cb_off64 + cb_stride64 > aperture_bytes) {
        return DSB_BAD_CONFIG;
    }

    uint32_t gr1_base = (uint32_t)gr1_base64;
    uint32_t cb_off = (uint32_t)cb_off64;
    uint32_t asid = 0x0180u + req->CbIndex;
    uint32_t writes_done = 0u;
    reply->CbIndex = req->CbIndex;

    /* Determine ACTLR: use explicit allowlisted value, or preserve existing allowlisted CB_ACTLR. */
    uint32_t actlr = req->Actlr;
    if (actlr == 0u) {
        uint32_t cur_actlr = read(cookie, cb_off + 0x04u);
        actlr = IsAllowedIsolatedActlr(cur_actlr) ? cur_actlr : 0x00000001u;
    }

    if ((req->Flags & DADA_SMMU_STAGE1_FLAG_ENABLE) == 0u) {
        write(cookie, cb_off + 0x00u, kBypassSctlr);
        write(cookie, cb_off + 0x58u, 0xFFFFFFFFu);
        write(cookie, gr1_base + req->CbIndex * 4u, kBypassCbar);
        if (req->Actlr != 0u) {
            write(cookie, cb_off + 0x04u, actlr);
            writes_done++;
        }
        write64(cookie, cb_off + 0x20u, 0ULL);
        write64(cookie, cb_off + 0x28u, 0ULL);
        write(cookie, cb_off + 0x618u, 0u);
        write(cookie, cb_off + 0x610u, asid);
        write(cookie, cb_off + 0x7F0u, 0u);
        writes_done += 8u;
        WaitTlbSync(cookie, read, cb_off);

        reply->Ttbr0Phys = 0ULL;
        reply->SctlrReadback = read(cookie, cb_off + 0x00u);
        reply->ActlrReadback = read(cookie, cb_off + 0x04u);
        reply->TcrReadback = read(cookie, cb_off + 0x30u);
        reply->Tcr2Readback = read(cookie, cb_off + 0x10u);
        reply->MappedBlockCount = 0u;
        if (writes_performed_out) *writes_performed_out = writes_done;
        if ((reply->SctlrReadback & 1u) != 0u) return DSB_IO_ERROR;
        return DSB_OK;
    }

    /* Glitch-free live update path: when target CB is already Stage-1 enabled (M=1) on the
     * exact same pt_pa, update L2_A/L2_B in two passes (write mapped first, clear unmapped
     * second) and TLB-invalidate WITHOUT writing CB_SCTLR=0 or reprogramming CBA2R/CBAR/TTBR0. */
    uint32_t cur_sctlr = read(cookie, cb_off + 0x00u);
    uint32_t cur_tcr = read(cookie, cb_off + 0x30u);
    uint32_t cur_cbar = read(cookie, gr1_base + req->CbIndex * 4u);
    uint32_t cur_ttbr0_lo = read(cookie, cb_off + 0x20u);
    uint32_t cur_ttbr0_hi = read(cookie, cb_off + 0x24u);
    if (pt_va != NULL && pt_pa != 0ULL && (pt_pa & 0xFFFULL) == 0ULL && (pt_pa >> 48) == 0ULL &&
        cur_sctlr != UINT32_MAX && cur_ttbr0_lo != UINT32_MAX && cur_ttbr0_hi != UINT32_MAX &&
        (cur_sctlr & 1u) != 0u &&
        cur_tcr == kStage1Tcr && cur_cbar == kIsolatedCbar &&
        (cur_ttbr0_lo & ~0xFFFu) == ((uint32_t)pt_pa & ~0xFFFu) &&
        (cur_ttbr0_hi & 0xFFFFu) == (uint32_t)((pt_pa >> 32) & 0xFFFFu)) {
        uint32_t mapped_blocks = 0u;
        int pt_rc = UpdateStage1TablesInPlace(pt_va, pt_pa, req, &mapped_blocks);
        if (pt_rc != DSB_OK) return pt_rc;

        if ((cur_sctlr & 0x0FFF01FFu) != kStage1Sctlr) {
            write(cookie, cb_off + 0x00u, kStage1Sctlr);
            writes_done++;
        }
        write(cookie, cb_off + 0x610u, asid);
        write(cookie, cb_off + 0x7F0u, 0u);
        writes_done += 2u;
        WaitTlbSync(cookie, read, cb_off);

        reply->Ttbr0Phys = pt_pa;
        reply->SctlrReadback = read(cookie, cb_off + 0x00u);
        reply->ActlrReadback = read(cookie, cb_off + 0x04u);
        reply->TcrReadback = read(cookie, cb_off + 0x30u);
        reply->Tcr2Readback = read(cookie, cb_off + 0x10u);
        reply->MappedBlockCount = mapped_blocks;
        if (writes_performed_out) *writes_performed_out = writes_done;
        if ((reply->SctlrReadback & 1u) != 1u || (reply->SctlrReadback & 0xE0u) != 0u) {
            return DSB_IO_ERROR;
        }
        return DSB_OK;
    }

    uint32_t mapped_blocks = 0u;
    int pt_rc = DadaSmmuBuildStage1Tables(pt_va, pt_pa, req, &mapped_blocks);
    if (pt_rc != DSB_OK) return pt_rc;

#if defined(__aarch64__) || defined(_M_ARM64)
    __asm__ volatile("dsb sy" ::: "memory");
#endif

    /* Derive PASIZE from active CB4 if available, matching smmu_broker.c (default 0x00038071: SEP=7, AS=1, PASIZE=1). */
    uint32_t pasize = 1u;
    if (banks > 4u && cb_base64 + (5ULL << shift) <= aperture_bytes) {
        uint32_t cb4_off = (uint32_t)(cb_base64 + (4ULL << shift));
        uint32_t cb4_sctlr = read(cookie, cb4_off + 0x00u);
        uint32_t cb4_tcr2 = read(cookie, cb4_off + 0x10u);
        if (cb4_sctlr != UINT32_MAX && (cb4_sctlr & 1u) != 0u &&
            cb4_tcr2 != UINT32_MAX && (cb4_tcr2 & 7u) != 0u) {
            pasize = cb4_tcr2 & 7u;
        }
    }
    uint32_t tcr2 = 0x00038070u | pasize;
    uint32_t cb0_cba2r = read(cookie, gr1_base + 0x800u);
    uint32_t vmid_hi = (cb0_cba2r != UINT32_MAX) ? (cb0_cba2r & 0xFFFF0000u) : 0u;
    uint32_t cba2r_val = vmid_hi | 1u; /* VA64 = 1 */
    uint64_t ttbr0 = ((uint64_t)asid << 48) | (pt_pa & 0x0000FFFFFFFFF000ULL);

    write(cookie, cb_off + 0x00u, 0u);
    write(cookie, cb_off + 0x58u, 0xFFFFFFFFu);
    write(cookie, gr1_base + 0x800u + req->CbIndex * 4u, cba2r_val);
    write(cookie, gr1_base + req->CbIndex * 4u, kIsolatedCbar);
    write(cookie, cb_off + 0x04u, actlr);
    write(cookie, cb_off + 0x10u, tcr2);
    write(cookie, cb_off + 0x30u, kStage1Tcr);
    write64(cookie, cb_off + 0x20u, ttbr0);
    write64(cookie, cb_off + 0x28u, 0ULL);
    write(cookie, cb_off + 0x38u, kStage1Mair0);
    write(cookie, cb_off + 0x3Cu, 0u);
    write(cookie, cb_off + 0x618u, 0u);
    write(cookie, cb_off + 0x610u, asid);
    write(cookie, cb_off + 0x7F0u, 0u);
    WaitTlbSync(cookie, read, cb_off);
    write(cookie, cb_off + 0x00u, kStage1Sctlr);
    write(cookie, cb_off + 0x610u, asid);
    write(cookie, cb_off + 0x7F0u, 0u);
    WaitTlbSync(cookie, read, cb_off);
    writes_done += 17u;

    reply->Ttbr0Phys = pt_pa;
    reply->SctlrReadback = read(cookie, cb_off + 0x00u);
    reply->ActlrReadback = read(cookie, cb_off + 0x04u);
    reply->TcrReadback = read(cookie, cb_off + 0x30u);
    reply->Tcr2Readback = read(cookie, cb_off + 0x10u);
    reply->MappedBlockCount = mapped_blocks;
    if (writes_performed_out) *writes_performed_out = writes_done;

    if ((reply->SctlrReadback & 1u) != 1u || (reply->SctlrReadback & 0xE0u) != 0u) {
        /* Fail safe back to non-stalling bypass if Stage-1 enable readback failed. */
        write(cookie, cb_off + 0x00u, kBypassSctlr);
        return DSB_IO_ERROR;
    }
    return DSB_OK;
}

int DadaSmmuQueryCbFault(
    DADA_SMMU_CB_FAULT_REPLY *reply,
    const DADA_SMMU_CB_FAULT_REQ *req,
    void *cookie,
    DADA_SMMU_READ_FN read,
    DADA_SMMU_WRITE_FN write,
    uint32_t aperture_bytes,
    uint32_t *writes_performed_out
) {
    static const uint32_t cam_sids[10] = {
        0x1800u, 0x1820u, 0x1840u, 0x1860u, 0x1880u,
        0x18A0u, 0x18C0u, 0x18E0u, 0x1980u, 0x1C00u
    };

    if (writes_performed_out) *writes_performed_out = 0u;
    if (!reply) return DSB_BAD_CONFIG;
    memset(reply, 0, sizeof(*reply));
    reply->Version = DADA_SMMU_BROKER_VERSION;

    if (!req || !read || aperture_bytes != DADA_SMMU_APERTURE_BYTES ||
        req->Version != DADA_SMMU_BROKER_VERSION ||
        (req->Flags & ~DADA_SMMU_CB_FAULT_FLAG_CLEAR_FSR) != 0u) {
        return DSB_BAD_CONFIG;
    }
    if ((req->Flags & DADA_SMMU_CB_FAULT_FLAG_CLEAR_FSR) != 0u && !write) {
        return DSB_BAD_CONFIG;
    }

    uint32_t id0 = read(cookie, 0x20u);
    uint32_t id1 = read(cookie, 0x24u);
    if (id0 == UINT32_MAX || id1 == UINT32_MAX) return DSB_IO_ERROR;

    uint32_t num_smrg = id0 & 0xFFu;
    if (num_smrg > 128u) num_smrg = 128u;
    uint32_t banks = id1 & 0xFFu;
    if (req->CbIndex < 8u || req->CbIndex >= banks) {
        return DSB_BAD_CONFIG;
    }

    uint32_t shift = (id1 & 0x80000000u) ? 16u : 12u;
    uint32_t pages = 1u << (((id1 >> 28) & 7u) + 1u);
    uint64_t cb_base64 = (uint64_t)pages << shift;
    uint64_t cb_off64 = cb_base64 + ((uint64_t)req->CbIndex << shift);
    if (cb_off64 + 0x6Cu > aperture_bytes) {
        return DSB_BAD_CONFIG;
    }
    uint32_t cb_off = (uint32_t)cb_off64;

    reply->CbIndex = req->CbIndex;
    reply->Sctlr   = read(cookie, cb_off + 0x00u);
    reply->Actlr   = read(cookie, cb_off + 0x04u);
    reply->Fsr     = read(cookie, cb_off + 0x58u);
    reply->Fsynr0  = read(cookie, cb_off + 0x68u);
    uint32_t far_lo = read(cookie, cb_off + 0x60u);
    uint32_t far_hi = read(cookie, cb_off + 0x64u);
    reply->Far = ((uint64_t)far_hi << 32) | (uint64_t)far_lo;

    /* Safe read-only GR0 fault registers ONLY (0x40, 0x44, 0x48, 0x50; NEVER 0x74!). */
    uint32_t gfar_lo = read(cookie, 0x40u);
    uint32_t gfar_hi = read(cookie, 0x44u);
    reply->Gfar    = ((uint64_t)gfar_hi << 32) | (uint64_t)gfar_lo;
    reply->Gfsr    = read(cookie, 0x48u);
    reply->Gfsynr0 = read(cookie, 0x50u);

    /* Count active SMRs matching any camera SID that still route to CB < 8. */
    uint32_t overlap_count = 0u;
    for (uint32_t slot = 0u; slot < num_smrg; slot++) {
        uint32_t smr = read(cookie, 0x800u + slot * 4u);
        if (smr == UINT32_MAX) return DSB_IO_ERROR;
        if (!(smr & 0x80000000u)) continue;

        uint32_t s2cr = read(cookie, 0xC00u + slot * 4u);
        if (s2cr == UINT32_MAX) return DSB_IO_ERROR;
        if ((s2cr & 0x30000u) != 0u || (s2cr & 0xFFu) >= 8u) continue;

        uint32_t smr_id = smr & 0x7FFFu;
        uint32_t smr_mask = (smr >> 16) & 0x7FFFu;
        for (uint32_t c = 0u; c < 10u; c++) {
            if (((cam_sids[c] & ~smr_mask) == (smr_id & ~smr_mask))) {
                overlap_count++;
                break;
            }
        }
    }
    reply->OverlappingSmrCount = overlap_count;

    if ((req->Flags & DADA_SMMU_CB_FAULT_FLAG_CLEAR_FSR) != 0u) {
        write(cookie, cb_off + 0x58u, 0xFFFFFFFFu);
        if (writes_performed_out) *writes_performed_out = 1u;
    }
    return DSB_OK;
}

int DadaSmmuIoctlAllowsUserMode(uint32_t ioctl_code) {
    return (ioctl_code == DADA_SMMU_SNAPSHOT_IOCTL) ? 1 : 0;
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

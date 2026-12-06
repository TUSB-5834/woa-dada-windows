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

static int dsb_streams_overlap(uint32_t id_a, uint32_t mask_a, uint32_t id_b, uint32_t mask_b)
{
    return ((id_a ^ id_b) & ~(mask_a | mask_b) & 0x7fffu) == 0u;
}

int DsbSetRoute(DADA_SMMU_ROUTE_REPLY *reply, uint32_t sid, uint32_t target_s2cr,
                void *cookie, uint32_t (*read)(void *, uint32_t),
                void (*write)(void *, uint32_t, uint32_t), uint32_t bytes)
{
    static const uint32_t reserved_sids[4] = { 0x0060u, 0x00B6u, 0x00A3u, 0x0800u };
    if (!reply) return DSB_BAD_CONFIG;
    memset(reply, 0, sizeof(*reply));
    reply->size = sizeof(*reply);
    reply->version = DADA_SMMU_BROKER_VERSION;
    reply->slot = UINT32_MAX;
    if (!read || !write || bytes != DADA_SMMU_APERTURE_BYTES || sid > 0x7fffu) {
        return (int)(reply->route_reason = DSB_BAD_CONFIG);
    }
    for (uint32_t r = 0u; r < 4u; r++) {
        if (sid == reserved_sids[r]) return (int)(reply->route_reason = DSB_CONFLICT);
    }
    uint32_t id0 = read(cookie, 0x20u);
    uint32_t id1 = read(cookie, 0x24u);
    if (id0 == UINT32_MAX || id1 == UINT32_MAX) return (int)(reply->route_reason = DSB_IO_ERROR);
    uint32_t slots = id0 & 0xffu;
    uint32_t banks = id1 & 0xffu;
    if (slots > 127u) slots = 127u;
    uint32_t shift = (id1 & 0x80000000u) ? 16u : 12u;
    uint32_t pages = 1u << (((id1 >> 28) & 7u) + 1u);
    uint32_t cb_base = pages << shift;

    if (target_s2cr != 0x00010000u) {
        if ((target_s2cr & 0xffff0000u) != 0u) return (int)(reply->route_reason = DSB_BAD_CONFIG);
        uint32_t bank = target_s2cr & 0xffu;
        uint32_t cb_off = cb_base + (bank << shift);
        if (bank >= banks || cb_off + 0x10u > bytes) return (int)(reply->route_reason = DSB_BAD_CONFIG);
        uint32_t cbar = read(cookie, 0x1000u + bank * 4u);
        uint32_t sctlr = read(cookie, cb_off);
        if (((cbar >> 16) & 3u) != 1u || (sctlr & 1u) != 0u) return (int)(reply->route_reason = DSB_BAD_CONFIG);
    }

    uint32_t wanted_smr = 0x80000000u | sid;
    uint32_t found = UINT32_MAX;
    for (uint32_t i = 0u; i < slots; i++) {
        uint32_t smr = read(cookie, 0x800u + i * 4u);
        if (!(smr & 0x80000000u)) continue;
        uint32_t eid = smr & 0x7fffu;
        uint32_t emask = (smr >> 16) & 0x7fffu;
        if (dsb_streams_overlap(eid, emask, sid, 0u)) {
            if (smr != wanted_smr || found != UINT32_MAX) return (int)(reply->route_reason = DSB_CONFLICT);
            found = i;
        }
    }
    if (found == UINT32_MAX) return (int)(reply->route_reason = DSB_NO_SLOT);

    uint32_t old_s2cr = read(cookie, 0xc00u + found * 4u);
    reply->slot = found;
    reply->old_s2cr = old_s2cr;
    reply->new_s2cr = target_s2cr;
    if (old_s2cr == target_s2cr) return (int)(reply->route_reason = DSB_OK);

    write(cookie, 0xc00u + found * 4u, target_s2cr);
    if (read(cookie, 0xc00u + found * 4u) != target_s2cr) {
        write(cookie, 0xc00u + found * 4u, old_s2cr);
        return (int)(reply->route_reason = DSB_IO_ERROR);
    }
    return (int)(reply->route_reason = DSB_OK);
}

static void dsb_teardown_stage1(
    DADA_SMMU_STAGE1_REPLY *reply,
    DADA_SMMU_STAGE1_STATE *state,
    void *cookie,
    uint32_t (*read)(void *, uint32_t),
    void (*write)(void *, uint32_t, uint32_t),
    void (*write64)(void *, uint32_t, uint64_t)
) {
    if (!state->active) return;
    const uint32_t cb = state->cb_offset;
    reply->slot = state->slot;
    reply->bank = state->bank;
    reply->cb_offset = cb;
    reply->old_smr = state->orig_smr;
    reply->old_s2cr = state->orig_s2cr;
    reply->cb_fsr = read(cookie, cb + 0x58u);
    reply->cb_far_lo = read(cookie, cb + 0x60u);
    reply->cb_far_hi = read(cookie, cb + 0x64u);
    reply->cb_fsynr0 = read(cookie, cb + 0x68u);
    reply->cb4_regs[0] = read(cookie, 0x48u);
    reply->cb4_regs[1] = read(cookie, 0x40u);
    reply->cb4_regs[2] = read(cookie, 0x50u);
    reply->cb4_regs[3] = read(cookie, 0x54u);

    write(cookie, 0xc00u + state->slot * 4u, state->orig_s2cr);
    if (read(cookie, 0x800u + state->slot * 4u) != state->orig_smr) {
        write(cookie, 0x800u + state->slot * 4u, 0u);
        write(cookie, 0x800u + state->slot * 4u, state->orig_smr);
    }

    write(cookie, cb + 0x00u, 0u);
    write(cookie, cb + 0x58u, 0xffffffffu);
    write64(cookie, cb + 0x20u, 0ULL);
    write64(cookie, cb + 0x28u, 0ULL);
    write(cookie, cb + 0x618u, 0u);
    write(cookie, cb + 0x610u, state->asid);
    write(cookie, cb + 0x7f0u, 0u);
    for (uint32_t p = 0u; p < 1000u; p++) {
        if ((read(cookie, cb + 0x7f4u) & 1u) == 0u) break;
    }
    memset(state, 0, sizeof(*state));
}

int DsbConfigureStage1(
    DADA_SMMU_STAGE1_REPLY *reply,
    DADA_SMMU_STAGE1_STATE *state,
    const DADA_SMMU_STAGE1_REQ *req,
    void *cookie,
    uint32_t (*read)(void *, uint32_t),
    void (*write)(void *, uint32_t, uint32_t),
    void (*write64)(void *, uint32_t, uint64_t),
    uint32_t bytes
) {
    static const uint32_t reserved_sids[5] = { 0x0060u, 0x00B6u, 0x00A3u, 0x0800u, 0x1C08u };
    if (!reply) return DSB_BAD_CONFIG;
    memset(reply, 0, sizeof(*reply));
    reply->size = sizeof(*reply);
    reply->version = DADA_SMMU_BROKER_VERSION;
    reply->slot = UINT32_MAX;
    reply->bank = UINT32_MAX;

    if (!state || !req || !read || !write || !write64 || bytes != DADA_SMMU_APERTURE_BYTES) {
        return (int)(reply->route_reason = DSB_BAD_CONFIG);
    }

    uint32_t id0 = read(cookie, 0x20u);
    uint32_t id1 = read(cookie, 0x24u);
    if (id0 == UINT32_MAX || id1 == UINT32_MAX) return (int)(reply->route_reason = DSB_IO_ERROR);
    uint32_t slots = id0 & 0xffu;
    uint32_t banks = id1 & 0xffu;
    if (slots > 127u) slots = 127u;
    uint32_t shift = (id1 & 0x80000000u) ? 16u : 12u;
    uint32_t pages = 1u << (((id1 >> 28) & 7u) + 1u);
    uint32_t gr1_base = 1u << shift;
    uint32_t cb_base = pages << shift;

    if (banks > 4u && gr1_base + 0x814u <= bytes && cb_base + (5u << shift) <= bytes) {
        reply->cb4_regs[0] = read(cookie, gr1_base + 4u * 4u);
        reply->cb4_regs[1] = read(cookie, gr1_base + 0x800u + 4u * 4u);
        reply->cb4_regs[2] = read(cookie, cb_base + (4u << shift) + 0x10u);
        reply->cb4_regs[3] = read(cookie, cb_base + (4u << shift) + 0x30u);
    }

    if (!req->enable) {
        dsb_teardown_stage1(reply, state, cookie, read, write, write64);
        return (int)(reply->route_reason = DSB_OK);
    }

    uint32_t s2cr_shcfg = (req->smr_mask >> 8) & 0x3u;
    uint32_t smr_mask = req->smr_mask & 0xffu;
    if (req->sid > 0x7fffu || smr_mask > 0x0007u || (req->smr_mask & ~0x03ffu) != 0u ||
        req->ttbr0_pa == 0ULL || (req->ttbr0_pa & 0xfffULL) != 0ULL ||
        (req->ttbr0_pa >> 48) != 0ULL || gr1_base + 0x1000u > bytes) {
        return (int)(reply->route_reason = DSB_BAD_CONFIG);
    }

    uint32_t clean_id = req->sid & ~smr_mask;
    for (uint32_t r = 0u; r < 5u; r++) {
        if (dsb_streams_overlap(clean_id, smr_mask, reserved_sids[r], 0u)) {
            return (int)(reply->route_reason = DSB_CONFLICT);
        }
    }

    if (state->active) {
        dsb_teardown_stage1(reply, state, cookie, read, write, write64);
    }

    uint8_t bank_used[128] = { 0 };
    uint32_t exact_smr = 0x80000000u | req->sid;
    uint32_t found_slot = UINT32_MAX;
    for (uint32_t i = 0u; i < slots; i++) {
        uint32_t smr = read(cookie, 0x800u + i * 4u);
        if (!(smr & 0x80000000u)) continue;
        uint32_t s2cr = read(cookie, 0xc00u + i * 4u);
        if ((s2cr & 0x30000u) == 0u && (s2cr & 0xffu) < 128u) {
            bank_used[s2cr & 0xffu] = 1u;
        }
        uint32_t eid = smr & 0x7fffu;
        uint32_t emask = (smr >> 16) & 0x7fffu;
        if (dsb_streams_overlap(eid, emask, clean_id, smr_mask)) {
            if (smr != exact_smr || found_slot != UINT32_MAX) {
                return (int)(reply->route_reason = DSB_CONFLICT);
            }
            found_slot = i;
        }
    }
    if (found_slot == UINT32_MAX) return (int)(reply->route_reason = DSB_NO_SLOT);

    uint32_t b_max = (banks > 64u) ? 64u : banks;
    uint32_t b_min = (banks > 8u) ? 8u : 1u;
    uint32_t chosen_bank = UINT32_MAX;
    for (uint32_t step = 0u; b_max > b_min && step < (b_max - b_min); step++) {
        uint32_t b = b_max - 1u - step;
        if (b >= 128u || bank_used[b]) continue;
        uint32_t cb_off = cb_base + (b << shift);
        if (cb_off + (1u << shift) > bytes) continue;
        if (gr1_base + 0x800u + (b + 1u) * 4u > bytes) continue;
        if ((read(cookie, cb_off + 0x00u) & 1u) != 0u) continue;
        if (read(cookie, cb_off + 0x20u) != 0u || read(cookie, cb_off + 0x24u) != 0u) continue;
        chosen_bank = b;
        break;
    }
    if (chosen_bank == UINT32_MAX) return (int)(reply->route_reason = DSB_NO_SLOT);

    uint32_t orig_s2cr = read(cookie, 0xc00u + found_slot * 4u);
    uint32_t cb_off = cb_base + (chosen_bank << shift);
    uint32_t asid = 0x0180u + chosen_bank;

    state->active = 1u;
    state->slot = found_slot;
    state->bank = chosen_bank;
    state->cb_offset = cb_off;
    state->cb_size = 1u << shift;
    state->asid = asid;
    state->orig_smr = exact_smr;
    state->orig_s2cr = orig_s2cr;

    uint32_t cb4_on = (banks > 4u && (read(cookie, cb_base + (4u << shift)) & 1u) != 0u);
    uint32_t vmid_hi = (banks > 4u) ? (reply->cb4_regs[1] & 0xffff0000u) : 0u;
    uint32_t pasize = cb4_on ? (reply->cb4_regs[2] & 7u) : 1u;
    uint32_t tcr2 = (cb4_on && reply->cb4_regs[2]) ? reply->cb4_regs[2] : (0x00038070u | (pasize ? pasize : 1u));
    uint32_t tcr = req->tcr ? req->tcr : 0x0080351cu;
    uint32_t actlr = req->actlr ? req->actlr : 0x00000001u;
    uint32_t sctlr = (req->sctlr ? req->sctlr : 0x0a5f0027u) & ~0x000000c0u;
    uint64_t ttbr0 = ((uint64_t)asid << 48) | (req->ttbr0_pa & 0x0000fffffffff000ULL);
    uint32_t new_smr = 0x80000000u | (smr_mask << 16) | clean_id;
    uint32_t s2cr_val = (s2cr_shcfg << 8) | chosen_bank;

    uint32_t sacr = read(cookie, 0x10u);
    if (sacr != UINT32_MAX && (sacr & (1u << 26)) != 0u) {
        write(cookie, 0x10u, sacr & ~(1u << 26));
    }
    write(cookie, 0x48u, 0xffffffffu);

    write(cookie, cb_off + 0x00u, 0u);
    write(cookie, cb_off + 0x58u, 0xffffffffu);
    write(cookie, gr1_base + 0x800u + chosen_bank * 4u, vmid_hi | 1u);
    write(cookie, gr1_base + chosen_bank * 4u, 0x0001f300u);
    write(cookie, cb_off + 0x04u, actlr);
    write(cookie, cb_off + 0x10u, tcr2);
    write(cookie, cb_off + 0x30u, tcr);
    write64(cookie, cb_off + 0x20u, ttbr0);
    write64(cookie, cb_off + 0x28u, 0ULL);
    write(cookie, cb_off + 0x38u, 0xf404ff44u);
    write(cookie, cb_off + 0x3cu, 0xffffffffu);
    write(cookie, cb_off + 0x618u, 0u);
    write(cookie, cb_off + 0x610u, asid);
    write(cookie, cb_off + 0x7f0u, 0u);
    for (uint32_t p = 0u; p < 1000u; p++) {
        if ((read(cookie, cb_off + 0x7f4u) & 1u) == 0u) break;
    }
    write(cookie, cb_off + 0x00u, sctlr);

    if ((read(cookie, cb_off + 0x00u) & 1u) != 1u) {
        dsb_teardown_stage1(reply, state, cookie, read, write, write64);
        return (int)(reply->route_reason = DSB_IO_ERROR);
    }

    if (new_smr != exact_smr) {
        write(cookie, 0x800u + found_slot * 4u, 0u);
        write(cookie, 0x800u + found_slot * 4u, new_smr);
    }
    write(cookie, 0xc00u + found_slot * 4u, s2cr_val);
    write(cookie, gr1_base + chosen_bank * 4u, 0x0001f300u);
    write(cookie, cb_off + 0x610u, asid);
    write(cookie, cb_off + 0x7f0u, 0u);
    for (uint32_t p = 0u; p < 1000u; p++) {
        if ((read(cookie, cb_off + 0x7f4u) & 1u) == 0u) break;
    }

    if (read(cookie, 0xc00u + found_slot * 4u) != s2cr_val ||
        read(cookie, 0x800u + found_slot * 4u) != new_smr) {
        dsb_teardown_stage1(reply, state, cookie, read, write, write64);
        return (int)(reply->route_reason = DSB_IO_ERROR);
    }

    reply->slot = found_slot;
    reply->bank = chosen_bank;
    reply->cb_offset = cb_off;
    reply->old_smr = exact_smr;
    reply->old_s2cr = orig_s2cr;
    reply->cb_fsr = read(cookie, cb_off + 0x58u);
    return (int)(reply->route_reason = DSB_OK);
}

/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../core.h"

static uint32_t memory[0x100000 / 4], reads, writes, drop;

static uint32_t read_reg(void *cookie, uint32_t offset) {
    (void)cookie;
    assert(!(offset & 3u) && offset < sizeof(memory));
    assert(offset != 0x74u); /* R5: NEVER touch GR0 0x15000074! */
    reads++;
    return memory[offset / 4u];
}

static void write_reg(void *cookie, uint32_t offset, uint32_t value) {
    (void)cookie;
    assert(!(offset & 3u) && offset >= 0x800u && offset < 0x1000u);
    writes++;
    if (offset != drop) memory[offset / 4u] = value;
}

static void write_reg_isolated(void *cookie, uint32_t offset, uint32_t value) {
    (void)cookie;
    assert(!(offset & 3u) && offset < sizeof(memory));
    if ((offset >= 0x800u && offset < 0xA00u) || (offset >= 0xC00u && offset < 0xE00u)) {
        writes++;
        if (offset != drop) memory[offset / 4u] = value;
        return;
    }
    /* Mirror driver.c MmioWrite hardware guard: strictly forbid any write to CB0..CB7 or CBAR/CBA2R[0..7]. */
    uint32_t id1 = memory[0x24u / 4u];
    uint32_t banks = id1 & 0xFFu;
    assert(banks > 8u);
    uint32_t max_bank = (banks > 128u) ? 128u : banks;
    uint32_t shift = (id1 & 0x80000000u) ? 16u : 12u;
    uint32_t pages = 1u << (((id1 >> 28) & 7u) + 1u);
    uint32_t gr1_base = 1u << shift;
    uint32_t cb_base = pages << shift;

    int in_cbar  = (offset >= gr1_base + 8u * 4u && offset < gr1_base + max_bank * 4u);
    int in_cba2r = (offset >= gr1_base + 0x800u + 8u * 4u && offset < gr1_base + 0x800u + max_bank * 4u);
    int in_cb    = (offset >= cb_base + (8u << shift) && offset < cb_base + (max_bank << shift));
    assert(in_cbar || in_cba2r || in_cb);

    writes++;
    if (offset != drop) {
        if (in_cb && ((offset - cb_base) & ((1u << shift) - 1u)) == 0x58u) {
            /* CB_FSR is W1C on ARM SMMUv2 */
            memory[offset / 4u] &= ~value;
        } else {
            memory[offset / 4u] = value;
        }
    }
}

static void write_reg64_isolated(void *cookie, uint32_t offset, uint64_t value) {
    (void)cookie;
    assert(!(offset & 7u) && offset + 8u <= sizeof(memory));
    uint32_t id1 = memory[0x24u / 4u];
    uint32_t banks = id1 & 0xFFu;
    assert(banks > 8u);
    uint32_t max_bank = (banks > 128u) ? 128u : banks;
    uint32_t shift = (id1 & 0x80000000u) ? 16u : 12u;
    uint32_t pages = 1u << (((id1 >> 28) & 7u) + 1u);
    uint32_t cb_base = pages << shift;
    assert(offset >= cb_base + (8u << shift) && offset + 8u <= cb_base + (max_bank << shift));
    writes++;
    if (offset != drop) {
        memory[offset / 4u] = (uint32_t)(value & 0xFFFFFFFFULL);
        memory[offset / 4u + 1u] = (uint32_t)(value >> 32);
    }
}

/* Strict write hook for glitch-free live L2 update: ONLY CB_TLBIASID (0x610) & CB_TLBSYNC (0x7F0)
 * are allowed; ANY write to CB_SCTLR, CBA2R, CBAR, TCR, TCR2, TTBR0, or MAIR aborts the test. */
static void write_reg_live_tlb_only(void *cookie, uint32_t offset, uint32_t value) {
    uint32_t reg_in_cb = offset & 0xFFFu;
    assert(offset >= 0x80000u + 8u * 0x1000u);
    assert(reg_in_cb == 0x610u || reg_in_cb == 0x7F0u);
    write_reg_isolated(cookie, offset, value);
}

static void write_reg64_forbidden(void *cookie, uint32_t offset, uint64_t value) {
    (void)cookie; (void)offset; (void)value;
    assert(0 && "Live Stage-1 update must NEVER rewrite 64-bit TTBR0/TTBR1!");
}

static void reset_smmu_full(uint32_t groups, uint32_t idr1) {
    memset(memory, 0, sizeof(memory));
    reads = writes = 0u;
    drop = UINT32_MAX;
    memory[0x20u / 4u] = groups;
    memory[0x24u / 4u] = idr1;
    memory[0x800u / 4u] = 0x80000060u; /* UFS, cb 0 */
    memory[0xC00u / 4u] = 0x00000000u; /* S2CR -> CB0 */
    uint32_t shift = (idr1 & 0x80000000u) ? 16u : 12u;
    uint32_t pages = 1u << (((idr1 >> 28) & 7u) + 1u);
    uint32_t gr1_base = 1u << shift;
    uint32_t cb_base = pages << shift;
    memory[gr1_base / 4u] = 0x0001F000u;       /* CB0: Stage 1 with Stage 2 bypass */
    memory[cb_base / 4u] = 0x0A9F00E0u;        /* CB0: live Windows UFS SCTLR (M=0, CFCFG=1 stall!) */
    memory[(cb_base + 0x04u) / 4u] = 0x00000003u; /* CB0: UFS ACTLR */
}

static void reset_smmu(uint32_t groups) {
    memset(memory, 0, sizeof(memory));
    reads = writes = 0u;
    drop = UINT32_MAX;
    memory[0x20u / 4u] = groups;
    memory[0x24u / 4u] = 1u;
    memory[0x800u / 4u] = 0x80000060u; /* UFS, cb 0 */
    memory[0x1000u / 4u] = 0x10000u;   /* Stage 1 with stage 2 bypass */
    memory[0x2000u / 4u] = 0u;         /* Translation disabled */
}

int main(void) {
    uint32_t w = 0u;

    /* 1. Legacy profiles: WLAN, FastRPC, Audio, IR all coexist while preserving Touch's 2 slots. */
    reset_smmu(16u);
    DSB_REPLY wlan;
    DSB_FASTRPC_REPLY rpc;
    DSB_AUDIO_REPLY aud;
    DSB_IR_REPLY ir;
    assert(DadaSmmuConfigureWlan(&wlan, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_OK && w == 2u);
    assert(wlan.slot == 15u && wlan.smr == 0x80011400u);
    assert(DadaSmmuConfigureWlan(&wlan, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_OK && w == 0u);

    assert(DadaSmmuConfigureFastrpc(&rpc, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_OK && w == 4u);
    assert(rpc.slot[0] == 13u && rpc.slot[1] == 14u);
    assert(rpc.smr[0] == 0x80801003u && rpc.smr[1] == 0x80201043u);

    assert(DadaSmmuConfigureAudio(&aud, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_OK && w == 4u);
    assert(aud.slot[0] == 11u && aud.slot[1] == 12u);
    assert(aud.smr[0] == 0x80801001u && aud.smr[1] == 0x80201041u);

    assert(DadaSmmuConfigureIr(&ir, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_OK && w == 4u);
    assert(ir.slot[0] == 9u && ir.slot[1] == 10u);
    assert(ir.smr[0] == 0x80000436u && ir.smr[1] == 0x80000423u);

    /* 2. Generic 3-stream future peripheral works without touching driver code. */
    const uint32_t future_ids[3] = { 0x0500u, 0x0504u, 0x0510u };
    const uint32_t future_masks[3] = { 0x0001u, 0x0000u, 0x0003u };
    DADA_SMMU_MAP_REPLY rep;
    assert(DadaSmmuMapStreams(&rep, 3u, future_ids, future_masks, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_OK);
    assert(w == 6u && rep.count == 3u && rep.slots[0] == 6u && rep.slots[1] == 7u && rep.slots[2] == 8u);
    assert(rep.smrs[0] == 0x80010500u && rep.smrs[1] == 0x80000504u && rep.smrs[2] == 0x80030510u);
    /* Idempotent second call performs 0 hardware writes. */
    assert(DadaSmmuMapStreams(&rep, 3u, future_ids, future_masks, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_OK && w == 0u);

    /* 3. Reserved UFS (0x60), Touch (0xB6/0xA3), & Display (0x800) SIDs must ALWAYS be rejected. */
    reset_smmu(16u);
    const uint32_t bad_ufs[1] = { 0x0060u }, zero_m[1] = { 0u };
    const uint32_t bad_touch[1] = { 0x00B6u }, bad_mask[1] = { 0x00FFu };
    const uint32_t bad_disp_bypass[1] = { 0x0800u };
    assert(DadaSmmuMapStreams(&rep, 1u, bad_ufs, zero_m, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_CONFLICT && writes == 0u);
    assert(DadaSmmuMapStreams(&rep, 1u, bad_touch, zero_m, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_CONFLICT && writes == 0u);
    assert(DadaSmmuMapStreams(&rep, 1u, bad_ufs, bad_mask, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_CONFLICT && writes == 0u);
    assert(DadaSmmuMapStreams(&rep, 1u, bad_disp_bypass, zero_m, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_CONFLICT && writes == 0u);

    /* 4. Internal overlap within one request is rejected before touching MMIO. */
    const uint32_t dup_ids[2] = { 0x0400u, 0x0401u };
    const uint32_t dup_masks[2] = { 0x0001u, 0x0000u };
    assert(DadaSmmuMapStreams(&rep, 2u, dup_ids, dup_masks, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_CONFLICT && writes == 0u);

    /* 5. Touch's 2 free slots are preserved when Touch has not initialized yet. */
    reset_smmu(4u); /* slot 0=UFS, 3 free slots: Touch needs 2, so 2-stream client gets DSB_NO_SLOT, 1-stream client succeeds. */
    assert(DadaSmmuConfigureIr(&ir, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_NO_SLOT && writes == 0u);
    assert(DadaSmmuConfigureWlan(&wlan, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_OK && wlan.slot == 3u);
    assert(DadaSmmuConfigureIr(&ir, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_NO_SLOT);

    /* 6. Partial write failure rolls back all newly written SMR slots. */
    reset_smmu(8u);
    drop = 0x81Cu; /* Drop write to slot 7 SMR (2nd slot of IR pair). */
    assert(DadaSmmuConfigureIr(&ir, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_IO_ERROR);
    assert(!(memory[0x818u / 4u] & 0x80000000u) && !(memory[0x81Cu / 4u] & 0x80000000u));

    /* 7. Audit table records distinct clients and increments hits idempotently. */
    DADA_SMMU_AUDIT_ENTRY audit[DADA_SMMU_MAX_AUDIT_CLIENTS];
    uint32_t active = 0u;
    uint32_t sl[4] = { 10u, 11u, 0u, 0u }, sm[4] = { 0x80000436u, 0x80000423u, 0u, 0u };
    DadaSmmuRecordAudit(audit, &active, DADA_SMMU_TAG_IR, 2u, sl, sm);
    DadaSmmuRecordAudit(audit, &active, DADA_SMMU_TAG_IR, 2u, sl, sm);
    assert(active == 1u && audit[0].client_tag == DADA_SMMU_TAG_IR && audit[0].hits == 2u);

    /* 8. Isolated non-stalling CB63/CB62 allocation (SM8750 112-bank cb_base=0x10000 layout). */
    assert(DADA_SMMU_MAP_ISOLATED_IOCTL == 0x00222610u);
    assert(sizeof(DADA_SMMU_ISOLATED_REQ) == 56u);

    static const uint32_t cam_g0_ids[4]   = { 0x1820u, 0x1800u, 0x1980u, 0x1C00u };
    static const uint32_t cam_g0_masks[4] = { 0x0000u, 0x00C0u, 0x0000u, 0x0000u };
    static const uint32_t cam_g1_ids[3]   = { 0x1860u, 0x18A0u, 0x18E0u };
    static const uint32_t cam_g1_masks[3] = { 0x0000u, 0x0000u, 0x0000u };

    reset_smmu_full(128u, (3u << 28) | 112u); /* cb_base = 0x10000, CB63 = 0x4F000, CB62 = 0x4E000 */
    memory[(0x4F000u + 0x58u) / 4u] = 0x40000002u; /* Seed stale CB63 FSR fault bits */
    memory[(0x4E000u + 0x58u) / 4u] = 0x40000004u; /* Seed stale CB62 FSR fault bits */

    assert(DadaSmmuMapIsolatedStreams(&rep, 4u, cam_g0_ids, cam_g0_masks, 0x00000001u, 0x00000100u,
                                      NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_OK);
    assert(rep.s2cr == 63u && rep.count == 4u && w == 15u); /* 7 CB writes + 4*2 SMR/S2CR writes */
    assert(memory[(0x1000u + 63u * 4u) / 4u] == 0x0001F000u);
    assert(memory[(0x1800u + 63u * 4u) / 4u] == 0x00000001u);
    assert(memory[(0x4F000u + 0x00u) / 4u] == 0x00000100u);
    assert(memory[(0x4F000u + 0x04u) / 4u] == 0x00000001u);
    assert(memory[(0x4F000u + 0x58u) / 4u] == 0u); /* FSR cleared */
    for (uint32_t k = 0u; k < 4u; k++) {
        assert(memory[(0xC00u + rep.slots[k] * 4u) / 4u] == 63u);
    }

    assert(DadaSmmuMapIsolatedStreams(&rep, 3u, cam_g1_ids, cam_g1_masks, 0x00000103u, 0x00000100u,
                                      NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_OK);
    assert(rep.s2cr == 62u && rep.count == 3u && w == 13u); /* 7 CB writes + 3*2 SMR/S2CR writes */
    assert(memory[(0x1000u + 62u * 4u) / 4u] == 0x0001F000u);
    assert(memory[(0x1800u + 62u * 4u) / 4u] == 0x00000001u);
    assert(memory[(0x4E000u + 0x00u) / 4u] == 0x00000100u);
    assert(memory[(0x4E000u + 0x04u) / 4u] == 0x00000103u);
    assert(memory[(0x4E000u + 0x58u) / 4u] == 0u);
    for (uint32_t k = 0u; k < 3u; k++) {
        assert(memory[(0xC00u + rep.slots[k] * 4u) / 4u] == 62u);
    }

    /* Idempotent repeat calls for Group 0 and Group 1 perform 0 hardware writes. */
    writes = 0u;
    assert(DadaSmmuMapIsolatedStreams(&rep, 4u, cam_g0_ids, cam_g0_masks, 0x00000001u, 0x00000100u,
                                      NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_OK);
    assert(rep.s2cr == 63u && w == 0u && writes == 0u);
    assert(DadaSmmuMapIsolatedStreams(&rep, 3u, cam_g1_ids, cam_g1_masks, 0x00000103u, 0x00000100u,
                                      NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_OK);
    assert(rep.s2cr == 62u && w == 0u && writes == 0u);

    /* WB-WA SCTLR (0x009F0100) + ACTLR=0x03 lands cleanly on CB61 and is idempotent. */
    const uint32_t wbwa_id[1] = { 0x1900u }, wbwa_mask[1] = { 0u };
    assert(DadaSmmuMapIsolatedStreams(&rep, 1u, wbwa_id, wbwa_mask, 0x00000003u, 0x009F0100u,
                                      NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_OK);
    assert(rep.s2cr == 61u && memory[(0x4D000u + 0x00u) / 4u] == 0x009F0100u && memory[(0x4D000u + 0x04u) / 4u] == 0x00000003u);
    assert(DadaSmmuMapIsolatedStreams(&rep, 1u, wbwa_id, wbwa_mask, 0x00000003u, 0x009F0100u,
                                      NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_OK && w == 0u);

    /* Verify CB0 (UFS) was never modified. */
    assert(memory[0xC00u / 4u] == 0u && memory[0x10000u / 4u] == 0x0A9F00E0u && memory[(0x10000u + 4u) / 4u] == 0x00000003u);

    /* 9. Re-routing existing CB0 camera SMRs off CB0 onto CB63/CB62 (cb_base=0x80000 64-bank layout). */
    reset_smmu_full(128u, (6u << 28) | 64u); /* cb_base = 0x80000, CB63 = 0xBF000, CB62 = 0xBE000 */
    DADA_SMMU_MAP_REPLY leg0, leg1;
    assert(DadaSmmuMapStreams(&leg0, 4u, cam_g0_ids, cam_g0_masks, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_OK);
    assert(DadaSmmuMapStreams(&leg1, 3u, cam_g1_ids, cam_g1_masks, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_OK);
    for (uint32_t k = 0u; k < 4u; k++) assert(memory[(0xC00u + leg0.slots[k] * 4u) / 4u] == 0u);
    for (uint32_t k = 0u; k < 3u; k++) assert(memory[(0xC00u + leg1.slots[k] * 4u) / 4u] == 0u);

    assert(DadaSmmuMapIsolatedStreams(&rep, 4u, cam_g0_ids, cam_g0_masks, 0x00000001u, 0x00000100u,
                                      NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_OK);
    assert(rep.s2cr == 63u && w == 11u); /* 7 CB63 writes + 4 S2CR updates (0 new SMRs) */
    for (uint32_t k = 0u; k < 4u; k++) {
        assert(rep.slots[k] == leg0.slots[k]);
        assert(memory[(0xC00u + rep.slots[k] * 4u) / 4u] == 63u);
    }
    assert(memory[(0xBF000u + 0x00u) / 4u] == 0x00000100u && memory[(0xBF000u + 0x04u) / 4u] == 0x00000001u);

    assert(DadaSmmuMapIsolatedStreams(&rep, 3u, cam_g1_ids, cam_g1_masks, 0x00000103u, 0x00000100u,
                                      NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_OK);
    assert(rep.s2cr == 62u && w == 10u); /* 7 CB62 writes + 3 S2CR updates (0 new SMRs) */
    for (uint32_t k = 0u; k < 3u; k++) {
        assert(rep.slots[k] == leg1.slots[k]);
        assert(memory[(0xC00u + rep.slots[k] * 4u) / 4u] == 62u);
    }
    assert(memory[(0xBE000u + 0x00u) / 4u] == 0x00000100u && memory[(0xBE000u + 0x04u) / 4u] == 0x00000103u);
    assert(memory[0xC00u / 4u] == 0u && memory[0x80000u / 4u] == 0x0A9F00E0u); /* UFS CB0 intact */

    /* 10. Reject reserved SIDs (UFS 0x60, Touch 0xB6/0xA3, Display 0x800) with 0 writes. */
    reset_smmu_full(32u, (3u << 28) | 64u);
    const uint32_t bad_disp[1] = { 0x0800u };
    const uint32_t bad_disp_ov[1] = { 0x0804u }, bad_disp_mask[1] = { 0x000Fu };
    const uint32_t bad_qup[1] = { 0x00A3u };
    assert(DadaSmmuMapIsolatedStreams(&rep, 1u, bad_ufs, zero_m, 1u, 0x100u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_CONFLICT && writes == 0u);
    assert(DadaSmmuMapIsolatedStreams(&rep, 1u, bad_touch, zero_m, 1u, 0x100u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_CONFLICT && writes == 0u);
    assert(DadaSmmuMapIsolatedStreams(&rep, 1u, bad_qup, zero_m, 1u, 0x100u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_CONFLICT && writes == 0u);
    assert(DadaSmmuMapIsolatedStreams(&rep, 1u, bad_disp, zero_m, 1u, 0x100u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_CONFLICT && writes == 0u);
    assert(DadaSmmuMapIsolatedStreams(&rep, 1u, bad_disp_ov, bad_disp_mask, 1u, 0x100u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_CONFLICT && writes == 0u);

    /* 11. Reject invalid ACTLR and SCTLR values (including M=1, CFCFG=1, CFIE=1) with 0 writes. */
    assert(DadaSmmuMapIsolatedStreams(&rep, 3u, cam_g1_ids, cam_g1_masks, 0x00000000u, 0x00000100u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_BAD_CONFIG && writes == 0u);
    assert(DadaSmmuMapIsolatedStreams(&rep, 3u, cam_g1_ids, cam_g1_masks, 0x00000002u, 0x00000100u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_BAD_CONFIG && writes == 0u);
    assert(DadaSmmuMapIsolatedStreams(&rep, 3u, cam_g1_ids, cam_g1_masks, 0x00000101u, 0x00000100u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_BAD_CONFIG && writes == 0u);
    assert(DadaSmmuMapIsolatedStreams(&rep, 3u, cam_g1_ids, cam_g1_masks, 0x00000001u, 0x00000000u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_BAD_CONFIG && writes == 0u);
    assert(DadaSmmuMapIsolatedStreams(&rep, 3u, cam_g1_ids, cam_g1_masks, 0x00000001u, 0x00000101u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_BAD_CONFIG && writes == 0u);
    assert(DadaSmmuMapIsolatedStreams(&rep, 3u, cam_g1_ids, cam_g1_masks, 0x00000001u, 0x00000180u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_BAD_CONFIG && writes == 0u);
    assert(DadaSmmuMapIsolatedStreams(&rep, 3u, cam_g1_ids, cam_g1_masks, 0x00000001u, 0x00000140u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_BAD_CONFIG && writes == 0u);
    assert(DadaSmmuMapIsolatedStreams(&rep, 3u, cam_g1_ids, cam_g1_masks, 0x00000001u, 0x0A9F00E0u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_BAD_CONFIG && writes == 0u);

    /* 12. Never touch CB0..CB7 when no isolated banks >= 8 are available. */
    reset_smmu_full(32u, (3u << 28) | 8u); /* Only CB0..CB7 exist */
    assert(DadaSmmuMapIsolatedStreams(&rep, 3u, cam_g1_ids, cam_g1_masks, 0x00000103u, 0x00000100u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_NO_SLOT && writes == 0u);

    reset_smmu_full(32u, (3u << 28) | 10u); /* CB8 & CB9 exist, both occupied (CB9 M=1, CB8 TTBR0!=0) */
    memory[(0x10000u + 9u * 0x1000u + 0x00u) / 4u] = 1u;          /* CB9 SCTLR.M=1 */
    memory[(0x10000u + 8u * 0x1000u + 0x20u) / 4u] = 0x88001000u; /* CB8 TTBR0!=0 */
    assert(DadaSmmuMapIsolatedStreams(&rep, 3u, cam_g1_ids, cam_g1_masks, 0x00000103u, 0x00000100u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_NO_SLOT && writes == 0u);

    /* 13. Partial re-route write failure restores previously updated S2CR back to CB0. */
    reset_smmu_full(32u, (3u << 28) | 64u);
    assert(DadaSmmuMapStreams(&leg1, 3u, cam_g1_ids, cam_g1_masks, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_OK);
    drop = 0xC00u + leg1.slots[1] * 4u;
    assert(DadaSmmuMapIsolatedStreams(&rep, 3u, cam_g1_ids, cam_g1_masks, 0x00000103u, 0x00000100u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_IO_ERROR);
    assert(memory[(0xC00u + leg1.slots[0] * 4u) / 4u] == 0u);
    assert(memory[(0xC00u + leg1.slots[1] * 4u) / 4u] == 0u);
    assert(memory[(0xC00u + leg1.slots[2] * 4u) / 4u] == 0u);

    /* 14. Partial new-slot write failure rolls back newly written SMRs. */
    reset_smmu_full(16u, (3u << 28) | 64u);
    drop = 0x800u + 15u * 4u; /* Drop SMR write for last slot */
    assert(DadaSmmuMapIsolatedStreams(&rep, 3u, cam_g1_ids, cam_g1_masks, 0x00000103u, 0x00000100u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_IO_ERROR);
    assert(!(memory[(0x800u + 13u * 4u) / 4u] & 0x80000000u));
    assert(!(memory[(0x800u + 14u * 4u) / 4u] & 0x80000000u));
    assert(!(memory[(0x800u + 15u * 4u) / 4u] & 0x80000000u));

    /* 15. Reuse matching camera isolated bank for additional camera stream, isolate from non-camera bank,
     *     and reject hijacking an SMR currently attached to an active Stage-1 translating CB (SCTLR.M=1). */
    reset_smmu_full(32u, (3u << 28) | 64u);
    const uint32_t non_cam_id[1] = { 0x0500u };
    assert(DadaSmmuMapIsolatedStreams(&rep, 1u, non_cam_id, zero_m, 0x00000001u, 0x00000100u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_OK);
    assert(rep.s2cr == 63u);
    /* Repeat non-camera call is idempotent on CB63 (bank_ref_req[63] > 0). */
    assert(DadaSmmuMapIsolatedStreams(&rep, 1u, non_cam_id, zero_m, 0x00000001u, 0x00000100u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_OK && rep.s2cr == 63u && w == 0u);
    /* Camera Group 0 does NOT share non-camera CB63 -> allocates CB62 instead. */
    assert(DadaSmmuMapIsolatedStreams(&rep, 4u, cam_g0_ids, cam_g0_masks, 0x00000001u, 0x00000100u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_OK);
    assert(rep.s2cr == 62u);
    /* Additional camera stream with same ACTLR/SCTLR reuses camera-only CB62 with 0 CB writes (only 2 SMR/S2CR writes). */
    const uint32_t extra_cam_id[1] = { 0x1940u };
    assert(DadaSmmuMapIsolatedStreams(&rep, 1u, extra_cam_id, zero_m, 0x00000001u, 0x00000100u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_OK);
    assert(rep.s2cr == 62u && w == 2u);
    /* Active Stage-1 translating SMR (SCTLR.M=1 on CB50) is rejected with DSB_CONFLICT and 0 writes. */
    memory[(0x10000u + 50u * 0x1000u + 0x00u) / 4u] = 1u; /* CB50 SCTLR.M=1 */
    memory[(0x800u + 5u * 4u) / 4u] = 0x800019C0u;
    memory[(0xC00u + 5u * 4u) / 4u] = 50u;
    const uint32_t s1_cam_id[1] = { 0x19C0u };
    writes = 0u;
    assert(DadaSmmuMapIsolatedStreams(&rep, 1u, s1_cam_id, zero_m, 0x00000001u, 0x00000100u, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_CONFLICT && writes == 0u);

    /* 16. Stage-1 & Fault Query ABI exact sizes and IOCTL constants. */
    assert(DADA_SMMU_SET_STAGE1_IOCTL == 0x00222614u);
    assert(DADA_SMMU_QUERY_CB_FAULT_IOCTL == 0x00222618u);
    assert(sizeof(DADA_SMMU_STAGE1_RANGE) == 24u);
    assert(sizeof(DADA_SMMU_STAGE1_REQ) == 792u);
    assert(sizeof(DADA_SMMU_STAGE1_REPLY) == 40u);
    assert(sizeof(DADA_SMMU_CB_FAULT_REQ) == 16u);
    assert(sizeof(DADA_SMMU_CB_FAULT_REPLY) == 56u);

    /* 17. Stage-1 L1/L2 page-table builder: L1[0]=L1[1]=0, 2 MiB rounding, WBWA vs NC, clamping, FULL_DDR_2G. */
    static uint64_t pt_buf[DADA_SMMU_STAGE1_PT_BYTES / 8u];
    const uint64_t pt_pa = 0x91000000ULL;
    DADA_SMMU_STAGE1_REQ s1_req;
    memset(&s1_req, 0, sizeof(s1_req));
    s1_req.Version = DADA_SMMU_BROKER_VERSION;
    s1_req.CbIndex = 63u;
    s1_req.Actlr = 0x00000001u;
    s1_req.Flags = DADA_SMMU_STAGE1_FLAG_ENABLE;
    s1_req.DefaultAttrIdx = DADA_SMMU_STAGE1_ATTR_WBWA;
    s1_req.RangeCount = 4u;
    /* Range 0: unaligned WB-WA buffer inside 0xF3000000..0xF31FFFFF -> 1 block in L2_B */
    s1_req.Ranges[0].PhysAddr = 0xF30A5000ULL;
    s1_req.Ranges[0].SizeBytes = 0x20000ULL;
    s1_req.Ranges[0].AttrIdx = DADA_SMMU_STAGE1_ATTR_WBWA;
    /* Range 1: crosses 3 GiB boundary (0xBFE00000..0xC01FFFFF) -> l2_a[511] & l2_b[0] NC */
    s1_req.Ranges[1].PhysAddr = 0xBFE00000ULL;
    s1_req.Ranges[1].SizeBytes = 0x400000ULL;
    s1_req.Ranges[1].AttrIdx = DADA_SMMU_STAGE1_ATTR_NC;
    /* Range 2: straddles 0x80000000 lower guard -> clamps strictly to 0x80000000 (l2_a[0] only!) */
    s1_req.Ranges[2].PhysAddr = 0x7F000000ULL;
    s1_req.Ranges[2].SizeBytes = 0x01100000ULL;
    s1_req.Ranges[2].AttrIdx = DADA_SMMU_STAGE1_ATTR_WBWA;
    /* Range 3: entirely >= 4 GiB -> ignored (0 blocks mapped) */
    s1_req.Ranges[3].PhysAddr = 0x100000000ULL;
    s1_req.Ranges[3].SizeBytes = 0x00400000ULL;
    s1_req.Ranges[3].AttrIdx = DADA_SMMU_STAGE1_ATTR_WBWA;

    uint32_t mapped_blocks = 0u;
    assert(DadaSmmuBuildStage1Tables(pt_buf, pt_pa, &s1_req, &mapped_blocks) == DSB_OK);
    assert(mapped_blocks == 4u);
    assert(pt_buf[0] == 0ULL && pt_buf[1] == 0ULL); /* < 0x80000000 ALWAYS invalid! */
    assert(pt_buf[2] == ((pt_pa + 0x1000ULL) | 0x3ULL));
    assert(pt_buf[3] == ((pt_pa + 0x2000ULL) | 0x3ULL));
    assert(pt_buf[512u + 0u] == (0x80000000ULL | 0xF41ULL));      /* Clamped 0x80000000 WB-WA */
    assert(pt_buf[512u + 1u] == 0ULL);                            /* Unmapped */
    assert(pt_buf[512u + 511u] == (0xBFE00000ULL | 0xE45ULL));    /* NC SH=2 AttrIdx=1 */
    assert(pt_buf[1024u + 0u] == (0xC0000000ULL | 0xE45ULL));     /* NC SH=2 AttrIdx=1 */
    uint32_t f3_idx = (uint32_t)((0xF3000000ULL - 0xC0000000ULL) >> 21);
    assert(pt_buf[1024u + f3_idx] == (0xF3000000ULL | 0xF41ULL)); /* WB-WA SH=3 AttrIdx=0 */

    /* FULL_DDR_2G maps all 1024 x 2 MiB blocks with DefaultAttrIdx while keeping L1[0]=L1[1]=0. */
    memset(&s1_req, 0, sizeof(s1_req));
    s1_req.Version = DADA_SMMU_BROKER_VERSION;
    s1_req.CbIndex = 62u;
    s1_req.Actlr = 0x00000103u;
    s1_req.Flags = DADA_SMMU_STAGE1_FLAG_ENABLE | DADA_SMMU_STAGE1_FLAG_FULL_DDR_2G;
    s1_req.DefaultAttrIdx = DADA_SMMU_STAGE1_ATTR_NC;
    s1_req.RangeCount = 0u;
    assert(DadaSmmuBuildStage1Tables(pt_buf, pt_pa, &s1_req, &mapped_blocks) == DSB_OK);
    assert(mapped_blocks == 1024u);
    assert(pt_buf[0] == 0ULL && pt_buf[1] == 0ULL);
    assert(pt_buf[512u + 0u] == (0x80000000ULL | 0xE45ULL));
    assert(pt_buf[1024u + 511u] == (0xFFE00000ULL | 0xE45ULL));

    /* 18. Stage-1 enable & disable on CB63/CB62 (cb_base=0x80000 64-bank layout). */
    reset_smmu_full(128u, (6u << 28) | 64u); /* cb_base = 0x80000, CB63 = 0xBF000, CB62 = 0xBE000 */
    memory[(0xBF000u + 0x58u) / 4u] = 0x40000002u; /* Stale CB63 FSR */

    memset(&s1_req, 0, sizeof(s1_req));
    s1_req.Version = DADA_SMMU_BROKER_VERSION;
    s1_req.CbIndex = 63u;
    s1_req.Actlr = 0x00000001u;
    s1_req.Flags = DADA_SMMU_STAGE1_FLAG_ENABLE;
    s1_req.RangeCount = 2u;
    s1_req.Ranges[0].PhysAddr = 0xF30A5000ULL;
    s1_req.Ranges[0].SizeBytes = 0x20000ULL;
    s1_req.Ranges[0].AttrIdx = DADA_SMMU_STAGE1_ATTR_WBWA;
    s1_req.Ranges[1].PhysAddr = 0x9B300000ULL;
    s1_req.Ranges[1].SizeBytes = 0x800000ULL; /* 0x9B200000..0x9BC00000 = 5 blocks */
    s1_req.Ranges[1].AttrIdx = DADA_SMMU_STAGE1_ATTR_NC;

    DADA_SMMU_STAGE1_REPLY s1_rep;
    assert(DadaSmmuConfigureStage1(&s1_rep, &s1_req, pt_buf, pt_pa,
                                   NULL, read_reg, write_reg_isolated, write_reg64_isolated,
                                   sizeof(memory), &w) == DSB_OK);
    assert(s1_rep.Version == 1u && s1_rep.CbIndex == 63u && s1_rep.Ttbr0Phys == pt_pa);
    assert(s1_rep.SctlrReadback == 0x00000101u); /* M=1, CFRE=0 (RAZ/WI), CFIE=0, CFCFG=0, HUPCF=1 */
    assert(s1_rep.ActlrReadback == 0x00000001u);
    assert(s1_rep.TcrReadback == 0x0080201Cu);   /* T0SZ=28 (36-bit / 64 GiB) */
    assert(s1_rep.Tcr2Readback == 0x00038071u);
    assert(s1_rep.MappedBlockCount == 6u);
    assert(memory[(0xBF000u + 0x38u) / 4u] == 0x000044FFu);
    assert(memory[(0xBF000u + 0x3Cu) / 4u] == 0u);
    assert(memory[(0xBF000u + 0x58u) / 4u] == 0u); /* Stale FSR cleared */
    assert(memory[(0xBF000u + 0x20u) / 4u] == (uint32_t)pt_pa);
    assert(memory[(0xBF000u + 0x24u) / 4u] == ((0x0180u + 63u) << 16));
    assert(memory[(0x1000u + 63u * 4u) / 4u] == 0x0001F000u);
    assert(memory[(0x1800u + 63u * 4u) / 4u] == 0x00000001u);
    for (uint32_t g = 4u; g < 64u; g++) assert(pt_buf[g] == 0ULL);

    /* 18b. Glitch-free in-place L2 update on already-active Stage-1 CB63 (same pt_pa):
     *      NEVER writes CB_SCTLR=0, CBA2R, CBAR, TCR, TCR2, TTBR0, or MAIR0! */
    /* Expand live CB63 to FULL_DDR_2G (1024 blocks) via strict TLB-only write hook. */
    memset(&s1_req, 0, sizeof(s1_req));
    s1_req.Version = DADA_SMMU_BROKER_VERSION;
    s1_req.CbIndex = 63u;
    s1_req.Actlr = 0x00000001u;
    s1_req.Flags = DADA_SMMU_STAGE1_FLAG_ENABLE | DADA_SMMU_STAGE1_FLAG_FULL_DDR_2G;
    s1_req.DefaultAttrIdx = DADA_SMMU_STAGE1_ATTR_WBWA;
    writes = 0u;
    assert(DadaSmmuConfigureStage1(&s1_rep, &s1_req, pt_buf, pt_pa,
                                   NULL, read_reg, write_reg_live_tlb_only, write_reg64_forbidden,
                                   sizeof(memory), &w) == DSB_OK);
    assert(w == 2u && writes == 2u); /* ONLY CB_TLBIASID + CB_TLBSYNC */
    assert(s1_rep.SctlrReadback == 0x00000101u && s1_rep.MappedBlockCount == 1024u);
    assert(pt_buf[0] == 0ULL && pt_buf[1] == 0ULL);
    assert(pt_buf[512u + 0u] == (0x80000000ULL | 0xF41ULL));

    /* Narrow live CB63 back to specific whitelist (carveout + NV12 buffer) without glitching live slots. */
    memset(&s1_req, 0, sizeof(s1_req));
    s1_req.Version = DADA_SMMU_BROKER_VERSION;
    s1_req.CbIndex = 63u;
    s1_req.Actlr = 0x00000001u;
    s1_req.Flags = DADA_SMMU_STAGE1_FLAG_ENABLE;
    s1_req.RangeCount = 2u;
    s1_req.Ranges[0].PhysAddr = 0xF30A5000ULL;
    s1_req.Ranges[0].SizeBytes = 0x20000ULL;
    s1_req.Ranges[0].AttrIdx = DADA_SMMU_STAGE1_ATTR_WBWA;
    s1_req.Ranges[1].PhysAddr = 0x9B300000ULL;
    s1_req.Ranges[1].SizeBytes = 0x800000ULL;
    s1_req.Ranges[1].AttrIdx = DADA_SMMU_STAGE1_ATTR_NC;
    writes = 0u;
    assert(DadaSmmuConfigureStage1(&s1_rep, &s1_req, pt_buf, pt_pa,
                                   NULL, read_reg, write_reg_live_tlb_only, write_reg64_forbidden,
                                   sizeof(memory), &w) == DSB_OK);
    assert(w == 2u && writes == 2u); /* ONLY CB_TLBIASID + CB_TLBSYNC */
    assert(s1_rep.SctlrReadback == 0x00000101u && s1_rep.MappedBlockCount == 6u);
    assert(pt_buf[0] == 0ULL && pt_buf[1] == 0ULL);
    assert(pt_buf[512u + 0u] == 0ULL);                            /* Non-whitelisted slot cleared */
    assert(pt_buf[1024u + 0u] == 0ULL);                           /* Non-whitelisted slot cleared */
    assert(pt_buf[1024u + f3_idx] == (0xF3000000ULL | 0xF41ULL)); /* Whitelisted WB-WA retained */
    uint32_t carve_idx = (uint32_t)((0x9B200000ULL - 0x80000000ULL) >> 21);
    assert(pt_buf[512u + carve_idx] == (0x9B200000ULL | 0xE45ULL)); /* Whitelisted NC retained */

    /* Enable FULL_DDR_2G on CB62 with ACTLR=0x103. */
    memset(&s1_req, 0, sizeof(s1_req));
    s1_req.Version = DADA_SMMU_BROKER_VERSION;
    s1_req.CbIndex = 62u;
    s1_req.Actlr = 0x00000103u;
    s1_req.Flags = DADA_SMMU_STAGE1_FLAG_ENABLE | DADA_SMMU_STAGE1_FLAG_FULL_DDR_2G;
    s1_req.DefaultAttrIdx = DADA_SMMU_STAGE1_ATTR_WBWA;
    assert(DadaSmmuConfigureStage1(&s1_rep, &s1_req, pt_buf, pt_pa,
                                   NULL, read_reg, write_reg_isolated, write_reg64_isolated,
                                   sizeof(memory), &w) == DSB_OK);
    assert(s1_rep.CbIndex == 62u && s1_rep.MappedBlockCount == 1024u && s1_rep.ActlrReadback == 0x103u);

    /* Disable Stage-1 on CB63 -> restores non-stalling bypass (SCTLR=0x100, M=0, TTBR0=0). */
    memset(&s1_req, 0, sizeof(s1_req));
    s1_req.Version = DADA_SMMU_BROKER_VERSION;
    s1_req.CbIndex = 63u;
    s1_req.Flags = 0u;
    assert(DadaSmmuConfigureStage1(&s1_rep, &s1_req, NULL, 0ULL,
                                   NULL, read_reg, write_reg_isolated, write_reg64_isolated,
                                   sizeof(memory), &w) == DSB_OK);
    assert(s1_rep.SctlrReadback == 0x00000100u && s1_rep.Ttbr0Phys == 0ULL && s1_rep.MappedBlockCount == 0u);
    assert(memory[(0xBF000u + 0x20u) / 4u] == 0u && memory[(0xBF000u + 0x24u) / 4u] == 0u);

    /* 19. Strictly reject CbIndex < 8, CbIndex >= NumCb, and invalid parameters with 0 writes. */
    writes = 0u;
    s1_req.Flags = DADA_SMMU_STAGE1_FLAG_ENABLE | DADA_SMMU_STAGE1_FLAG_FULL_DDR_2G;
    s1_req.CbIndex = 0u;
    assert(DadaSmmuConfigureStage1(&s1_rep, &s1_req, pt_buf, pt_pa, NULL, read_reg, write_reg_isolated, write_reg64_isolated, sizeof(memory), &w) == DSB_BAD_CONFIG && writes == 0u);
    s1_req.CbIndex = 7u;
    assert(DadaSmmuConfigureStage1(&s1_rep, &s1_req, pt_buf, pt_pa, NULL, read_reg, write_reg_isolated, write_reg64_isolated, sizeof(memory), &w) == DSB_BAD_CONFIG && writes == 0u);
    s1_req.CbIndex = 64u; /* == NumCb (out of bounds) */
    assert(DadaSmmuConfigureStage1(&s1_rep, &s1_req, pt_buf, pt_pa, NULL, read_reg, write_reg_isolated, write_reg64_isolated, sizeof(memory), &w) == DSB_BAD_CONFIG && writes == 0u);
    s1_req.CbIndex = 63u;
    s1_req.Actlr = 0x00000002u; /* not in allowlist */
    assert(DadaSmmuConfigureStage1(&s1_rep, &s1_req, pt_buf, pt_pa, NULL, read_reg, write_reg_isolated, write_reg64_isolated, sizeof(memory), &w) == DSB_BAD_CONFIG && writes == 0u);

    DADA_SMMU_CB_FAULT_REQ f_req;
    DADA_SMMU_CB_FAULT_REPLY f_rep;
    memset(&f_req, 0, sizeof(f_req));
    f_req.Version = DADA_SMMU_BROKER_VERSION;
    f_req.CbIndex = 0u;
    assert(DadaSmmuQueryCbFault(&f_rep, &f_req, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_BAD_CONFIG && writes == 0u);
    f_req.CbIndex = 7u;
    assert(DadaSmmuQueryCbFault(&f_rep, &f_req, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_BAD_CONFIG && writes == 0u);
    f_req.CbIndex = 64u;
    assert(DadaSmmuQueryCbFault(&f_rep, &f_req, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_BAD_CONFIG && writes == 0u);

    /* 20. Fault Query: reads CB63 fault regs + safe GR0 regs (never 0x74), counts OverlappingSmrCount, clears FSR. */
    reset_smmu_full(128u, (6u << 28) | 64u);
    memory[(0xBF000u + 0x00u) / 4u] = 0x00000101u;
    memory[(0xBF000u + 0x04u) / 4u] = 0x00000001u;
    memory[(0xBF000u + 0x58u) / 4u] = 0x40000002u; /* FSR: TF + MULTI */
    memory[(0xBF000u + 0x60u) / 4u] = 0x12345678u; /* FAR_LO */
    memory[(0xBF000u + 0x64u) / 4u] = 0x00000001u; /* FAR_HI */
    memory[(0xBF000u + 0x68u) / 4u] = 0x00010011u; /* FSYNR0 */
    memory[0x40u / 4u] = 0xDEAD0000u;              /* GFAR_LO */
    memory[0x44u / 4u] = 0x00000002u;              /* GFAR_HI */
    memory[0x48u / 4u] = 0x80000001u;              /* GFSR */
    memory[0x50u / 4u] = 0x00000003u;              /* GFSYNR0 */
    /* SMRs: slot 0=UFS(CB0), slot 1=0x1820(CB63), slot 2=0x1800/0xC0(CB0 -> overlap #1),
     * slot 3=0x18E0(CB2 -> overlap #2), slot 4=0x1980(BYPASS 0x10000 -> not CB<8). */
    memory[(0x800u + 1u * 4u) / 4u] = 0x80001820u; memory[(0xC00u + 1u * 4u) / 4u] = 63u;
    memory[(0x800u + 2u * 4u) / 4u] = 0x80C01800u; memory[(0xC00u + 2u * 4u) / 4u] = 0u;
    memory[(0x800u + 3u * 4u) / 4u] = 0x800018E0u; memory[(0xC00u + 3u * 4u) / 4u] = 2u;
    memory[(0x800u + 4u * 4u) / 4u] = 0x80001980u; memory[(0xC00u + 4u * 4u) / 4u] = 0x00010000u;

    writes = 0u;
    f_req.CbIndex = 63u;
    f_req.Flags = 0u;
    assert(DadaSmmuQueryCbFault(&f_rep, &f_req, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_OK);
    assert(w == 0u && writes == 0u);
    assert(f_rep.Version == 1u && f_rep.CbIndex == 63u);
    assert(f_rep.Sctlr == 0x00000101u && f_rep.Actlr == 0x00000001u);
    assert(f_rep.Fsr == 0x40000002u && f_rep.Fsynr0 == 0x00010011u);
    assert(f_rep.Far == 0x0000000112345678ULL);
    assert(f_rep.Gfsr == 0x80000001u && f_rep.Gfsynr0 == 0x00000003u && f_rep.Gfar == 0x00000002DEAD0000ULL);
    assert(f_rep.OverlappingSmrCount == 2u);
    assert(memory[(0xBF000u + 0x58u) / 4u] == 0x40000002u);

    /* Query with ClearFsr flag clears CB63 FSR (W1C) after reading, leaving GR0 GFSR untouched. */
    f_req.Flags = DADA_SMMU_CB_FAULT_FLAG_CLEAR_FSR;
    assert(DadaSmmuQueryCbFault(&f_rep, &f_req, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_OK);
    assert(w == 1u && f_rep.Fsr == 0x40000002u && memory[(0xBF000u + 0x58u) / 4u] == 0u);
    assert(memory[0x48u / 4u] == 0x80000001u); /* GR0 GFSR read-only, untouched */

    /* Re-routing overlapping slots off CB0/CB2 drops OverlappingSmrCount to 0. */
    memory[(0xC00u + 2u * 4u) / 4u] = 63u;
    memory[(0xC00u + 3u * 4u) / 4u] = 62u;
    f_req.Flags = 0u;
    assert(DadaSmmuQueryCbFault(&f_rep, &f_req, NULL, read_reg, write_reg_isolated, sizeof(memory), &w) == DSB_OK);
    assert(f_rep.OverlappingSmrCount == 0u && f_rep.Fsr == 0u);

    /* 21. UserMode access policy: only SNAPSHOT allowed; SET_STAGE1, QUERY_CB_FAULT, MAP_* strictly KernelMode. */
    assert(DadaSmmuIoctlAllowsUserMode(DADA_SMMU_SNAPSHOT_IOCTL) == 1);
    assert(DadaSmmuIoctlAllowsUserMode(DADA_SMMU_MAP_STREAMS_IOCTL) == 0);
    assert(DadaSmmuIoctlAllowsUserMode(DADA_SMMU_MAP_ISOLATED_IOCTL) == 0);
    assert(DadaSmmuIoctlAllowsUserMode(DADA_SMMU_SET_STAGE1_IOCTL) == 0);
    assert(DadaSmmuIoctlAllowsUserMode(DADA_SMMU_QUERY_CB_FAULT_IOCTL) == 0);
    assert(DadaSmmuIoctlAllowsUserMode(DADA_SMMU_WLAN_IOCTL) == 0);

    /* 22. 36-bit T0SZ=28 FLAG_SINKHOLE: maps L1[0..1] -> L2_SINK_LO, L1[2..3] -> L2_A/L2_B, L1[4..63] -> L2_SINK_HI. */
    assert(DADA_SMMU_STAGE1_FLAG_SINKHOLE == 0x00000004u);
    assert(DADA_SMMU_STAGE1_PT_BYTES == 5u * 4096u);
    reset_smmu_full(128u, (6u << 28) | 64u);
    memset(&s1_req, 0, sizeof(s1_req));
    s1_req.Version = DADA_SMMU_BROKER_VERSION;
    s1_req.CbIndex = 63u;
    s1_req.Actlr = 0x00000001u;
    s1_req.Flags = DADA_SMMU_STAGE1_FLAG_ENABLE | DADA_SMMU_STAGE1_FLAG_FULL_DDR_2G | DADA_SMMU_STAGE1_FLAG_SINKHOLE;
    s1_req.DefaultAttrIdx = DADA_SMMU_STAGE1_ATTR_WBWA;
    s1_req.RangeCount = 2u;
    s1_req.Ranges[0].PhysAddr = 0x92000000ULL; /* sink_lo (2 MiB aligned) */
    s1_req.Ranges[0].SizeBytes = 0x00200000ULL;
    s1_req.Ranges[0].AttrIdx = DADA_SMMU_STAGE1_ATTR_WBWA;
    s1_req.Ranges[1].PhysAddr = 0x92200000ULL; /* sink_hi (2 MiB aligned) */
    s1_req.Ranges[1].SizeBytes = 0x00200000ULL;
    s1_req.Ranges[1].AttrIdx = DADA_SMMU_STAGE1_ATTR_NC;

    assert(DadaSmmuConfigureStage1(&s1_rep, &s1_req, pt_buf, pt_pa,
                                   NULL, read_reg, write_reg_isolated, write_reg64_isolated,
                                   sizeof(memory), &w) == DSB_OK);
    assert(s1_rep.SctlrReadback == 0x00000101u && s1_rep.TcrReadback == 0x0080201Cu);
    assert(memory[(0x1000u + 63u * 4u) / 4u] == 0x0001F000u);
    assert(s1_rep.MappedBlockCount == 32768u);
    assert(pt_buf[0] == ((pt_pa + 0x3000ULL) | 0x3ULL));
    assert(pt_buf[1] == ((pt_pa + 0x3000ULL) | 0x3ULL));
    assert(pt_buf[2] == ((pt_pa + 0x1000ULL) | 0x3ULL));
    assert(pt_buf[3] == ((pt_pa + 0x2000ULL) | 0x3ULL));
    for (uint32_t g = 4u; g < 64u; g++) {
        assert(pt_buf[g] == ((pt_pa + 0x4000ULL) | 0x3ULL));
    }
    assert(pt_buf[512u + 0u] == (0x80000000ULL | 0xF41ULL));
    assert(pt_buf[1024u + 511u] == (0xFFE00000ULL | 0xF41ULL));
    for (uint32_t i = 0u; i < 512u; i++) {
        assert(pt_buf[1536u + i] == (0x92000000ULL | 0xF41ULL));
        assert(pt_buf[2048u + i] == (0x92200000ULL | 0xE45ULL));
    }

    /* Live glitch-free switch from SINKHOLE -> non-sinkhole FULL_DDR_2G clears L1[0..1] & L1[4..63] with 2 TLB writes. */
    memset(&s1_req, 0, sizeof(s1_req));
    s1_req.Version = DADA_SMMU_BROKER_VERSION;
    s1_req.CbIndex = 63u;
    s1_req.Actlr = 0x00000001u;
    s1_req.Flags = DADA_SMMU_STAGE1_FLAG_ENABLE | DADA_SMMU_STAGE1_FLAG_FULL_DDR_2G;
    s1_req.DefaultAttrIdx = DADA_SMMU_STAGE1_ATTR_WBWA;
    writes = 0u;
    assert(DadaSmmuConfigureStage1(&s1_rep, &s1_req, pt_buf, pt_pa,
                                   NULL, read_reg, write_reg_live_tlb_only, write_reg64_forbidden,
                                   sizeof(memory), &w) == DSB_OK);
    assert(w == 2u && writes == 2u && s1_rep.MappedBlockCount == 1024u);
    assert(pt_buf[0] == 0ULL && pt_buf[1] == 0ULL);
    for (uint32_t g = 4u; g < 64u; g++) assert(pt_buf[g] == 0ULL);

    /* Reject malformed SINKHOLE requests (missing FULL_DDR_2G, wrong RangeCount, unaligned PA, size < 2 MiB, PA >= 4G). */
    writes = 0u;
    memset(&s1_req, 0, sizeof(s1_req));
    s1_req.Version = DADA_SMMU_BROKER_VERSION;
    s1_req.CbIndex = 63u;
    s1_req.Flags = DADA_SMMU_STAGE1_FLAG_ENABLE | DADA_SMMU_STAGE1_FLAG_SINKHOLE; /* missing FULL_DDR_2G */
    s1_req.RangeCount = 2u;
    s1_req.Ranges[0].PhysAddr = 0x92000000ULL; s1_req.Ranges[0].SizeBytes = 0x200000ULL;
    s1_req.Ranges[1].PhysAddr = 0x92200000ULL; s1_req.Ranges[1].SizeBytes = 0x200000ULL;
    assert(DadaSmmuBuildStage1Tables(pt_buf, pt_pa, &s1_req, &mapped_blocks) == DSB_BAD_CONFIG);

    s1_req.Flags |= DADA_SMMU_STAGE1_FLAG_FULL_DDR_2G;
    s1_req.RangeCount = 1u; /* must be 2 */
    assert(DadaSmmuBuildStage1Tables(pt_buf, pt_pa, &s1_req, &mapped_blocks) == DSB_BAD_CONFIG);

    s1_req.RangeCount = 2u;
    s1_req.Ranges[0].PhysAddr = 0x92100000ULL; /* not 2 MiB aligned */
    assert(DadaSmmuBuildStage1Tables(pt_buf, pt_pa, &s1_req, &mapped_blocks) == DSB_BAD_CONFIG);

    s1_req.Ranges[0].PhysAddr = 0x92000000ULL;
    s1_req.Ranges[1].SizeBytes = 0x00100000ULL; /* < 2 MiB */
    assert(DadaSmmuBuildStage1Tables(pt_buf, pt_pa, &s1_req, &mapped_blocks) == DSB_BAD_CONFIG);

    s1_req.Ranges[1].SizeBytes = 0x00200000ULL;
    s1_req.Ranges[1].PhysAddr = 0x100000000ULL; /* >= 4 GiB */
    assert(DadaSmmuBuildStage1Tables(pt_buf, pt_pa, &s1_req, &mapped_blocks) == DSB_BAD_CONFIG);
    assert(writes == 0u);

    puts("dada_smmu tests passed: legacy 1..4 streams, isolated CB63/CB62 non-stalling banks, 36-bit T0SZ=28 Stage-1 M=1 whitelist + FULL_DDR_2G + FLAG_SINKHOLE, glitch-free live L2 update, CB fault query/clear + OverlappingSmrCount, UserMode policy, CB0..CB7 & 0x74 guards, rollback, and audit");
    return 0;
}

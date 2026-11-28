/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../core.h"

static uint32_t memory[0x100000 / 4], reads, writes, drop;

static uint32_t read_reg(void *cookie, uint32_t offset) {
    (void)cookie;
    assert(!(offset & 3u) && offset < sizeof(memory));
    reads++;
    return memory[offset / 4u];
}

static void write_reg(void *cookie, uint32_t offset, uint32_t value) {
    (void)cookie;
    assert(!(offset & 3u) && offset >= 0x800u && offset < 0x1000u);
    writes++;
    if (offset != drop) memory[offset / 4u] = value;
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

    /* 3. Reserved UFS (0x60) & Touch (0xB6/0xA3) SIDs must ALWAYS be rejected. */
    reset_smmu(16u);
    const uint32_t bad_ufs[1] = { 0x0060u }, zero_m[1] = { 0u };
    const uint32_t bad_touch[1] = { 0x00B6u }, bad_mask[1] = { 0x00FFu };
    assert(DadaSmmuMapStreams(&rep, 1u, bad_ufs, zero_m, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_CONFLICT && writes == 0u);
    assert(DadaSmmuMapStreams(&rep, 1u, bad_touch, zero_m, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_CONFLICT && writes == 0u);
    assert(DadaSmmuMapStreams(&rep, 1u, bad_ufs, bad_mask, NULL, read_reg, write_reg, sizeof(memory), &w) == DSB_CONFLICT && writes == 0u);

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

    puts("dada_smmu tests passed: generic 1..4 stream mapping, reserved UFS/Touch guards, Touch free-slot reservation, rollback, and audit");
    return 0;
}

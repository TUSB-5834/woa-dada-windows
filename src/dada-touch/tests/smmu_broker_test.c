/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <string.h>
#include <stdio.h>
#include "../drv/smmu_broker.h"
static uint32_t memory[0x100000 / 4], reads, writes, drop;
static uint32_t read_register(void *cookie, uint32_t offset)
{
    (void)cookie; assert(!(offset & 3) && offset < sizeof(memory));
    reads++; return memory[offset / 4];
}
static void write_register(void *cookie, uint32_t offset, uint32_t value)
{
    (void)cookie; assert(!(offset & 3));
    assert(offset >= 0x800 && offset < 0x1000); /* Context banks stay read-only. */
    writes++; if (offset != drop) memory[offset / 4] = value;
}
static void reset(void)
{
    memset(memory, 0, sizeof(memory)); reads = writes = 0; drop = UINT32_MAX;
    memory[0x20 / 4] = 8; memory[0x24 / 4] = 1;
    memory[0x800 / 4] = 0x80000060u; /* UFS, context bank 0. */
    memory[0x1000 / 4] = 0x10000; /* Stage 1 with stage 2 bypass. */
    memory[0x2000 / 4] = 0; /* Translation disabled. */
}
int main(void)
{
    DSB_REPLY reply;
    reset();
    assert(DsbConfigureWlan(&reply, NULL, read_register, write_register, sizeof(memory)) == DSB_OK);
    assert(reply.size == sizeof(reply) && reply.version == DADA_SMMU_BROKER_VERSION);
    assert(reply.snapshot.stream[0].dma_path == 2 && reply.slot == 7);
    assert(reply.smr == 0x80011400u && memory[0x800 / 4] == 0x80000060u && writes == 2);
    writes = 0;
    assert(DsbConfigureWlan(&reply, NULL, read_register, write_register, sizeof(memory)) == DSB_OK && writes == 0);
    reset(); memory[0x2000 / 4] = 1;
    assert(DsbConfigureWlan(&reply, NULL, read_register, write_register, sizeof(memory)) == DSB_BAD_CONFIG && writes == 0);
    reset(); memory[0x804 / 4] = 0x80001400u; /* Existing exact SID conflicts with the pair. */
    assert(DsbConfigureWlan(&reply, NULL, read_register, write_register, sizeof(memory)) == DSB_CONFLICT && writes == 0);
    reset(); memory[0x804 / 4] = memory[0x808 / 4] = 0x80011400u;
    assert(DsbConfigureWlan(&reply, NULL, read_register, write_register, sizeof(memory)) == DSB_CONFLICT && writes == 0);
    reset(); memory[0x804 / 4] = 0x80011400u; memory[0xc04 / 4] = 1;
    assert(DsbConfigureWlan(&reply, NULL, read_register, write_register, sizeof(memory)) == DSB_CONFLICT && writes == 0);
    reset(); reads = 0;
    assert(DsbConfigureWlan(&reply, NULL, read_register, write_register, 0x1000) == DSB_BAD_CONFIG && reads == 0 && writes == 0);
    reset(); drop = 0x81c;
    assert(DsbConfigureWlan(&reply, NULL, read_register, write_register, sizeof(memory)) == DSB_IO_ERROR);
    assert(!(memory[0x81c / 4] & 0x80000000u) && memory[0x800 / 4] == 0x80000060u);

    DSB_FASTRPC_REPLY rpc;
    reset();
    assert(DsbConfigureFastrpc(&rpc, NULL, read_register, write_register, sizeof(memory)) == DSB_OK);
    assert(rpc.size == sizeof(rpc) && rpc.version == DADA_SMMU_BROKER_VERSION);
    assert(rpc.slot[0] == 6 && rpc.slot[1] == 7);
    assert(rpc.smr[0] == 0x80801003u && rpc.smr[1] == 0x80201043u && writes == 4);
    writes = 0;
    assert(DsbConfigureFastrpc(&rpc, NULL, read_register, write_register, sizeof(memory)) == DSB_OK && writes == 0);
    /* Coexistence with PCIe0 WLAN SMR in the same SMMU global space. */
    assert(DsbConfigureWlan(&reply, NULL, read_register, write_register, sizeof(memory)) == DSB_OK);
    assert(reply.slot == 5 && reply.smr == 0x80011400u);
    /* Overlap detection for 0x1083 (covered by 0x1003 mask 0x80). */
    reset(); memory[0x804 / 4] = 0x80001083u;
    assert(DsbConfigureFastrpc(&rpc, NULL, read_register, write_register, sizeof(memory)) == DSB_CONFLICT && writes == 0);
    /* Partial write failure rolls back the first SMR slot too. */
    reset(); drop = 0x81c;
    assert(DsbConfigureFastrpc(&rpc, NULL, read_register, write_register, sizeof(memory)) == DSB_IO_ERROR);
    assert(!(memory[0x818 / 4] & 0x80000000u) && !(memory[0x81c / 4] & 0x80000000u));

    DSB_AUDIO_REPLY aud;
    reset();
    assert(DsbConfigureAudio(&aud, NULL, read_register, write_register, sizeof(memory)) == DSB_OK);
    assert(aud.size == sizeof(aud) && aud.version == DADA_SMMU_BROKER_VERSION);
    assert(aud.slot[0] == 6 && aud.slot[1] == 7);
    assert(aud.smr[0] == 0x80801001u && aud.smr[1] == 0x80201041u && writes == 4);
    writes = 0;
    assert(DsbConfigureAudio(&aud, NULL, read_register, write_register, sizeof(memory)) == DSB_OK && writes == 0);
    /* Coexistence of Audio cb@1 + FastRPC cb@3 + PCIe0 WLAN in the same SMMU global space. */
    assert(DsbConfigureFastrpc(&rpc, NULL, read_register, write_register, sizeof(memory)) == DSB_OK);
    assert(rpc.slot[0] == 4 && rpc.slot[1] == 5);
    assert(DsbConfigureWlan(&reply, NULL, read_register, write_register, sizeof(memory)) == DSB_OK);
    assert(reply.slot == 3 && reply.smr == 0x80011400u);
    /* Overlap detection for 0x1081 (covered by 0x1001 mask 0x80). */
    reset(); memory[0x804 / 4] = 0x80001081u;
    assert(DsbConfigureAudio(&aud, NULL, read_register, write_register, sizeof(memory)) == DSB_CONFLICT && writes == 0);

    /* QUPv3_2 IR GPI DMA (0x436) + QUPv3_2 SE (0x423) stream pair. */
    DSB_IR_REPLY ir;
    reset();
    assert(DsbConfigureIr(&ir, NULL, read_register, write_register, sizeof(memory)) == DSB_OK);
    assert(ir.size == sizeof(ir) && ir.version == DADA_SMMU_BROKER_VERSION);
    assert(ir.slot[0] == 6 && ir.slot[1] == 7);
    assert(ir.smr[0] == 0x80000436u && ir.smr[1] == 0x80000423u && writes == 4);
    writes = 0;
    assert(DsbConfigureIr(&ir, NULL, read_register, write_register, sizeof(memory)) == DSB_OK && writes == 0);
    /* In an 8-group table, IR(2)+Audio(2)+FastRPC(2)+UFS(1) leaves only 1 slot, so Touch's 2-slot guard blocks WLAN. */
    assert(DsbConfigureAudio(&aud, NULL, read_register, write_register, sizeof(memory)) == DSB_OK);
    assert(DsbConfigureFastrpc(&rpc, NULL, read_register, write_register, sizeof(memory)) == DSB_OK);
    assert(DsbConfigureWlan(&reply, NULL, read_register, write_register, sizeof(memory)) == DSB_BAD_CONFIG);
    reset(); memory[0x20 / 4] = 12;
    assert(DsbConfigureIr(&ir, NULL, read_register, write_register, sizeof(memory)) == DSB_OK);
    assert(DsbConfigureAudio(&aud, NULL, read_register, write_register, sizeof(memory)) == DSB_OK);
    assert(DsbConfigureFastrpc(&rpc, NULL, read_register, write_register, sizeof(memory)) == DSB_OK);
    assert(DsbConfigureWlan(&reply, NULL, read_register, write_register, sizeof(memory)) == DSB_OK);
    /* Conflict when 0x436 is already mapped to a different S2CR. */
    reset(); memory[0x804 / 4] = 0x80000436u; memory[0xc04 / 4] = 1;
    assert(DsbConfigureIr(&ir, NULL, read_register, write_register, sizeof(memory)) == DSB_CONFLICT && writes == 0);
    puts("SMMU broker tests passed: WLAN + FastRPC cb@3 + Audio cb@1 + QUPv3_2 IR physical bypass, overlap rejection, bounds, idempotence and rollback");
}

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
    (void)cookie; assert(!(offset & 3) && offset < sizeof(memory));
    writes++;
    if (offset != drop) {
        if ((offset & 0xfffu) == 0x58u && offset >= 0x2000u) memory[offset / 4] &= ~value;
        else memory[offset / 4] = value;
    }
}
static void write_register64(void *cookie, uint32_t offset, uint64_t value)
{
    (void)cookie; assert(!(offset & 7u) && offset + 8u <= sizeof(memory));
    writes++;
    if (offset != drop) {
        memory[offset / 4u] = (uint32_t)(value & 0xffffffffu);
        memory[offset / 4u + 1u] = (uint32_t)(value >> 32);
    }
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

    /* Camera ISP/ICP 6-stream physical bypass route + idempotence + overlap + rollback. */
    DSB_CAMERA_REPLY cam;
    reset(); memory[0x20 / 4] = 16;
    assert(DsbConfigureCamera(&cam, NULL, read_register, write_register, sizeof(memory)) == DSB_OK);
    assert(cam.size == sizeof(cam) && cam.version == DADA_SMMU_BROKER_VERSION && writes == 12);
    assert(cam.smr[0] == 0x80001820u && cam.smr[1] == 0x80C01800u && cam.smr[2] == 0x80001980u);
    assert(cam.smr[3] == 0x80001C00u && cam.smr[4] == 0x80001860u && cam.smr[5] == 0x800018A0u);
    writes = 0;
    assert(DsbConfigureCamera(&cam, NULL, read_register, write_register, sizeof(memory)) == DSB_OK && writes == 0);
    assert(DsbConfigureFastrpc(&rpc, NULL, read_register, write_register, sizeof(memory)) == DSB_OK);
    assert(DsbConfigureAudio(&aud, NULL, read_register, write_register, sizeof(memory)) == DSB_OK);
    assert(DsbConfigureWlan(&reply, NULL, read_register, write_register, sizeof(memory)) == DSB_OK);
    /* Overlap detection for 0x1840 (covered by 0x1800 mask 0xC0). */
    reset(); memory[0x20 / 4] = 16; memory[0x804 / 4] = 0x80001840u;
    assert(DsbConfigureCamera(&cam, NULL, read_register, write_register, sizeof(memory)) == DSB_CONFLICT && writes == 0);
    /* Partial write failure rolls back all newly written camera SMR slots. */
    reset(); memory[0x20 / 4] = 16; drop = 0x83c;
    assert(DsbConfigureCamera(&cam, NULL, read_register, write_register, sizeof(memory)) == DSB_IO_ERROR);
    for (uint32_t s = 10; s < 16; s++) assert(!(memory[(0x800 + s * 4) / 4] & 0x80000000u));

    /* Stage-1 LPAE CB attach/detach picks unused HLOS bank >= 8, sets TCR2=0x00038071, rejects 0x1C08, and restores cleanly. */
    reset();
    memory[0x20 / 4] = 32;
    memory[0x24 / 4] = (3u << 28) | 112u; /* cb_base = 0x10000, 112 HLOS banks */
    assert(DsbConfigureCamera(&cam, NULL, read_register, write_register, sizeof(memory)) == DSB_OK);
    DADA_SMMU_STAGE1_STATE s1 = { 0 };
    DADA_SMMU_STAGE1_REQ s1req = { sizeof(s1req), DADA_SMMU_BROKER_VERSION, 1u, 0x1C00u, 0x0008u, 1u, 0x0A5F0027u, 0x0080351Cu, 0x88001000ULL };
    DADA_SMMU_STAGE1_REPLY s1rep;
    assert(DsbConfigureStage1(&s1rep, &s1, &s1req, NULL, read_register, write_register, write_register64, sizeof(memory)) == DSB_BAD_CONFIG);
    s1req.sid = 0x1C08u;
    s1req.smr_mask = 0u;
    assert(DsbConfigureStage1(&s1rep, &s1, &s1req, NULL, read_register, write_register, write_register64, sizeof(memory)) == DSB_CONFLICT);
    s1req.sid = 0x1C00u;
    s1req.smr_mask = 0x0300u;
    assert(DsbConfigureStage1(&s1rep, &s1, &s1req, NULL, read_register, write_register, write_register64, sizeof(memory)) == DSB_OK);
    assert(s1.active == 1u && s1rep.bank == 63u && s1rep.cb_offset == 0x4F000u);
    assert(memory[(0x1000u + 63u * 4u) / 4u] == 0x0001F300u);
    assert(memory[(0x1800u + 63u * 4u) / 4u] == 0x00000001u);
    assert(memory[(0x4F000u + 0x10u) / 4u] == 0x00038071u);
    assert(memory[(0x4F000u + 0x20u) / 4u] == 0x88001000u);
    assert(memory[(0x800u + s1rep.slot * 4u) / 4u] == 0x80001C00u);
    assert(memory[(0xC00u + s1rep.slot * 4u) / 4u] == 0x0000033Fu);
    memory[(0x4F000u + 0x58u) / 4u] = 0x00000002u;
    s1req.enable = 0u;
    assert(DsbConfigureStage1(&s1rep, &s1, &s1req, NULL, read_register, write_register, write_register64, sizeof(memory)) == DSB_OK);
    assert(s1.active == 0u && s1rep.cb_fsr == 0x00000002u);
    assert(memory[(0x4F000u + 0x00u) / 4u] == 0u);
    assert(memory[(0x800u + s1rep.slot * 4u) / 4u] == 0x80001C00u);
    assert(memory[(0xC00u + s1rep.slot * 4u) / 4u] == 0u);

    puts("SMMU broker tests passed: WLAN + FastRPC cb@3 + Audio cb@1 + Camera ISP/ICP bypass & Stage-1 LPAE CB, overlap rejection, bounds, idempotence and rollback");
}

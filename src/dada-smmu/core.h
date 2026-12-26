/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_SMMU_CORE_H
#define DADA_SMMU_CORE_H

#include "abi.h"

#define DADA_SMMU_PHYS_BASE             0x15000000ULL
#define DADA_SMMU_GLOBAL_SIZE           0x00001000u
#define DADA_SMMU_CONTEXT_SIZE          0x000FF000u
#define DADA_SMMU_APERTURE_BYTES        0x00100000u
#define DADA_SMMU_STAGE1_PT_BYTES       (5u * 4096u) /* L1 + L2_A + L2_B + L2_SINK_LO + L2_SINK_HI */

typedef uint32_t (*DADA_SMMU_READ_FN)(void *cookie, uint32_t offset);
typedef void (*DADA_SMMU_WRITE_FN)(void *cookie, uint32_t offset, uint32_t value);
typedef void (*DADA_SMMU_WRITE64_FN)(void *cookie, uint32_t offset, uint64_t value);

/* Generic safe physical-bypass stream mapper for 1..4 (id, mask) entries.
 * Never alters UFS (0x60) or Touch (0xB6/0xA3) slots, preserves free slots for
 * uninitialized Touch streams, rejects overlaps/conflicts, and rolls back on I/O error. */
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
);

/* Dedicated non-stalling isolated context bank (CB8..CB63) stream mapper for 1..4
 * (id, mask) entries. Never writes CB0..CB7, rejects reserved SIDs (UFS/Touch/Display),
 * enforces strict ACTLR/SCTLR allowlists (M=0, CFCFG=0, CFIE=0, HUPCF=1), supports
 * idempotent reuse of matching isolated banks and clean re-routing of existing SMRs
 * off shared CB0 onto the selected isolated bank. reply->s2cr returns the selected bank. */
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
);

/* Named legacy profiles built directly on top of DadaSmmuMapStreams. */
int DadaSmmuConfigureWlan(DSB_REPLY *reply, void *cookie,
                          DADA_SMMU_READ_FN read, DADA_SMMU_WRITE_FN write,
                          uint32_t aperture_bytes, uint32_t *writes_performed_out);
int DadaSmmuConfigureFastrpc(DSB_FASTRPC_REPLY *reply, void *cookie,
                             DADA_SMMU_READ_FN read, DADA_SMMU_WRITE_FN write,
                             uint32_t aperture_bytes, uint32_t *writes_performed_out);
int DadaSmmuConfigureAudio(DSB_AUDIO_REPLY *reply, void *cookie,
                           DADA_SMMU_READ_FN read, DADA_SMMU_WRITE_FN write,
                           uint32_t aperture_bytes, uint32_t *writes_performed_out);
int DadaSmmuConfigureIr(DSB_IR_REPLY *reply, void *cookie,
                        DADA_SMMU_READ_FN read, DADA_SMMU_WRITE_FN write,
                        uint32_t aperture_bytes, uint32_t *writes_performed_out);

/* Stage-1 4 KiB granule T0SZ=28 (36-bit IOVA 0..64 GiB, L1[0..63] -> 2 MiB L2 blocks) builder.
 * Without FLAG_SINKHOLE: L1[0..1] (0..2G) and L1[4..63] (4..64G) are ALWAYS 0 (invalid),
 * L1[2] -> L2_A (0x80000000..0xBFFFFFFF), L1[3] -> L2_B (0xC0000000..0xFFFFFFFF).
 * With FLAG_SINKHOLE (requires ENABLE | FULL_DDR_2G and RangeCount == 2):
 * L1[0..1] -> L2_SINK_LO (Ranges[0]), L1[2..3] -> identity L2_A/L2_B, L1[4..63] -> L2_SINK_HI (Ranges[1]). */
int DadaSmmuBuildStage1Tables(
    uint64_t *pt_va,
    uint64_t pt_pa,
    const DADA_SMMU_STAGE1_REQ *req,
    uint32_t *mapped_blocks_out
);

/* Enable or disable Stage-1 M=1 (non-stalling CFCFG=0, CFIE=0, CFRE=1, HUPCF=1) on an
 * isolated Context Bank (CbIndex >= 8 and < NumCb; NEVER CB0..CB7). */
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
);

/* Query fault registers on an isolated Context Bank (CbIndex >= 8 and < NumCb) plus
 * read-only safe GR0 fault registers (0x40/0x44/0x48/0x50; NEVER 0x74) and count active
 * SMRs overlapping camera SIDs routed to CB < 8. Optionally clears CB_FSR (W1C). */
int DadaSmmuQueryCbFault(
    DADA_SMMU_CB_FAULT_REPLY *reply,
    const DADA_SMMU_CB_FAULT_REQ *req,
    void *cookie,
    DADA_SMMU_READ_FN read,
    DADA_SMMU_WRITE_FN write,
    uint32_t aperture_bytes,
    uint32_t *writes_performed_out
);

/* Access control policy: only DADA_SMMU_SNAPSHOT_IOCTL may be called from UserMode;
 * all mutating and fault-query IOCTLs strictly require KernelMode. */
int DadaSmmuIoctlAllowsUserMode(uint32_t ioctl_code);

/* Update client audit table inside snapshot (idempotent on client_tag + count). */
void DadaSmmuRecordAudit(
    DADA_SMMU_AUDIT_ENTRY clients[DADA_SMMU_MAX_AUDIT_CLIENTS],
    uint32_t *active_clients,
    uint32_t client_tag,
    uint32_t count,
    const uint32_t slots[DADA_SMMU_MAX_REQ_STREAMS],
    const uint32_t smrs[DADA_SMMU_MAX_REQ_STREAMS]
);

#endif

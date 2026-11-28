/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_SMMU_CORE_H
#define DADA_SMMU_CORE_H

#include "abi.h"

#define DADA_SMMU_PHYS_BASE             0x15000000ULL
#define DADA_SMMU_GLOBAL_SIZE           0x00001000u
#define DADA_SMMU_CONTEXT_SIZE          0x000FF000u
#define DADA_SMMU_APERTURE_BYTES        0x00100000u

typedef uint32_t (*DADA_SMMU_READ_FN)(void *cookie, uint32_t offset);
typedef void (*DADA_SMMU_WRITE_FN)(void *cookie, uint32_t offset, uint32_t value);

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

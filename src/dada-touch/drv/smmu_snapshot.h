/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_SMMU_SNAPSHOT_H
#define DADA_SMMU_SNAPSHOT_H
#include <stdint.h>
typedef struct { uint32_t slot, smr, s2cr, matches; } DSS_STREAM;
typedef struct {
    uint32_t status, idr0, idr1, idr2, dma_guard_reason, free_slots;
    DSS_STREAM stream[3]; /* UFS 0x60, GPI 0xb6, QUP 0xa3. */
} DSS_SNAPSHOT;
/* Read-only assessment of the existing physical-DMA guard, not permission
 * to copy a translating context. Context-bank SCTLR is outside this aperture. */
void DssRead(DSS_SNAPSHOT *, void *, uint32_t (*read)(void *, uint32_t));
#endif

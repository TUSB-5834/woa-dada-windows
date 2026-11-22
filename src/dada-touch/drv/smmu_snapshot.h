/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_SMMU_SNAPSHOT_H
#define DADA_SMMU_SNAPSHOT_H
#include <stdint.h>
typedef struct {
    uint32_t slot, smr, s2cr, matches;
    uint32_t cbar, sctlr, cb_offset, dma_path; /* 1: BYPASS, 2: verified emulated bypass. */
} DSS_STREAM;
typedef struct {
    uint32_t status, idr0, idr1, idr2, dma_guard_reason, free_slots;
    uint32_t global_control, scanned_groups, first_free[2];
    DSS_STREAM stream[3]; /* UFS 0x60, GPI 0xb6, QUP 0xa3. */
} DSS_SNAPSHOT;
/* SCTLR.M=0 with CBAR S1_TRANS_S2_BYPASS is a non-translating physical path.
 * Register offsets are derived from IDR1 and bounded by the ACPI aperture. */
void DssRead(DSS_SNAPSHOT *, void *, uint32_t (*read)(void *, uint32_t), uint32_t aperture_bytes);
#endif

/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_SMMU_BROKER_H
#define DADA_SMMU_BROKER_H
#include "smmu_snapshot.h"
#define DADA_SMMU_WLAN_IOCTL 0x00222008u
#define DADA_SMMU_FASTRPC_IOCTL 0x0022200Cu
#define DADA_SMMU_AUDIO_IOCTL 0x00222010u
#define DADA_SMMU_CAMERA_IOCTL 0x00222014u
#define DADA_SMMU_SET_ROUTE_IOCTL 0x00222608u
#define DADA_SMMU_STAGE1_IOCTL 0x0022260Cu
#define DADA_SMMU_BROKER_VERSION 1u
#define DADA_SMMU_CAMERA_STREAM_COUNT 6u
#define DADA_SMMU_APERTURE_BYTES 0x00100000u
typedef struct { uint32_t size, version; } DSB_REQUEST;
typedef struct {
    uint32_t size, version;
    DSS_SNAPSHOT snapshot;
    uint32_t slot, smr, s2cr, route_reason;
} DSB_REPLY;
typedef struct {
    uint32_t size, version;
    DSS_SNAPSHOT snapshot;
    uint32_t slot[2], smr[2], s2cr, route_reason;
} DSB_FASTRPC_REPLY;
typedef DSB_FASTRPC_REPLY DSB_AUDIO_REPLY;
typedef struct {
    uint32_t size, version;
    DSS_SNAPSHOT snapshot;
    uint32_t slot[DADA_SMMU_CAMERA_STREAM_COUNT], smr[DADA_SMMU_CAMERA_STREAM_COUNT], s2cr, route_reason;
} DSB_CAMERA_REPLY;
typedef struct {
    uint32_t size, version, sid, s2cr;
} DADA_SMMU_ROUTE_REQ;
typedef struct {
    uint32_t size, version, slot, old_s2cr, new_s2cr, route_reason;
} DADA_SMMU_ROUTE_REPLY;
typedef struct {
    uint32_t size, version, enable, sid, smr_mask, actlr, sctlr, tcr;
    uint64_t ttbr0_pa;
} DADA_SMMU_STAGE1_REQ;
typedef struct {
    uint32_t size, version, route_reason, slot, bank, cb_offset, old_smr, old_s2cr;
    uint32_t cb_fsr, cb_far_lo, cb_far_hi, cb_fsynr0, cb4_regs[4];
} DADA_SMMU_STAGE1_REPLY;
typedef struct {
    uint32_t active, slot, bank, cb_offset, cb_size, asid, orig_smr, orig_s2cr;
} DADA_SMMU_STAGE1_STATE;
enum { DSB_OK = 0, DSB_BAD_CONFIG = 11, DSB_CONFLICT = 12,
       DSB_NO_SLOT = 13, DSB_IO_ERROR = 14 };
/* Called only by the MMIO owner while holding the shared platform SMMU lock.
 * The PCIe0, ADSP FastRPC cb@3, ADSP AudioReach cb@1, and Camera ISP/ICP SIDs
 * are fixed; callers cannot request arbitrary stream writes. */
int DsbConfigureWlan(DSB_REPLY *, void *, uint32_t (*)(void *, uint32_t),
                     void (*)(void *, uint32_t, uint32_t), uint32_t);
int DsbConfigureFastrpc(DSB_FASTRPC_REPLY *, void *, uint32_t (*)(void *, uint32_t),
                        void (*)(void *, uint32_t, uint32_t), uint32_t);
int DsbConfigureAudio(DSB_AUDIO_REPLY *, void *, uint32_t (*)(void *, uint32_t),
                      void (*)(void *, uint32_t, uint32_t), uint32_t);
int DsbConfigureCamera(DSB_CAMERA_REPLY *, void *, uint32_t (*)(void *, uint32_t),
                       void (*)(void *, uint32_t, uint32_t), uint32_t);
int DsbSetRoute(DADA_SMMU_ROUTE_REPLY *, uint32_t, uint32_t, void *,
                uint32_t (*)(void *, uint32_t), void (*)(void *, uint32_t, uint32_t), uint32_t);
int DsbConfigureStage1(DADA_SMMU_STAGE1_REPLY *, DADA_SMMU_STAGE1_STATE *, const DADA_SMMU_STAGE1_REQ *,
                       void *, uint32_t (*)(void *, uint32_t), void (*)(void *, uint32_t, uint32_t),
                       void (*)(void *, uint32_t, uint64_t), uint32_t);
#ifdef __cplusplus
static_assert(sizeof(DSB_REQUEST) == 8 && sizeof(DSB_REPLY) == 160 && sizeof(DSB_FASTRPC_REPLY) == 168 && sizeof(DSB_CAMERA_REPLY) == 200 && sizeof(DADA_SMMU_ROUTE_REQ) == 16 && sizeof(DADA_SMMU_ROUTE_REPLY) == 24 && sizeof(DADA_SMMU_STAGE1_REQ) == 40 && sizeof(DADA_SMMU_STAGE1_REPLY) == 64, "SMMU broker ABI changed");
#else
_Static_assert(sizeof(DSB_REQUEST) == 8 && sizeof(DSB_REPLY) == 160 && sizeof(DSB_FASTRPC_REPLY) == 168 && sizeof(DSB_CAMERA_REPLY) == 200 && sizeof(DADA_SMMU_ROUTE_REQ) == 16 && sizeof(DADA_SMMU_ROUTE_REPLY) == 24 && sizeof(DADA_SMMU_STAGE1_REQ) == 40 && sizeof(DADA_SMMU_STAGE1_REPLY) == 64, "SMMU broker ABI changed");
#endif
#endif

/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_SMMU_BROKER_H
#define DADA_SMMU_BROKER_H
#include "smmu_snapshot.h"
#define DADA_SMMU_WLAN_IOCTL 0x00222008u
#define DADA_SMMU_FASTRPC_IOCTL 0x0022200Cu
#define DADA_SMMU_AUDIO_IOCTL 0x00222010u
#define DADA_SMMU_CAMERA_IOCTL 0x00222014u
#define DADA_SMMU_BROKER_VERSION 1u
#define DADA_SMMU_CAMERA_STREAM_COUNT 6u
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
#ifdef __cplusplus
static_assert(sizeof(DSB_REQUEST) == 8 && sizeof(DSB_REPLY) == 160 && sizeof(DSB_FASTRPC_REPLY) == 168 && sizeof(DSB_CAMERA_REPLY) == 200, "SMMU broker ABI changed");
#else
_Static_assert(sizeof(DSB_REQUEST) == 8 && sizeof(DSB_REPLY) == 160 && sizeof(DSB_FASTRPC_REPLY) == 168 && sizeof(DSB_CAMERA_REPLY) == 200, "SMMU broker ABI changed");
#endif
#endif

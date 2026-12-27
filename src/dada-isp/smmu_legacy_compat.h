/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Legacy \Device\DadaTouchDiag SMMU fallback ABI definitions used by dada-isp
 * when standalone \Device\DadaSmmu is not present. */
#ifndef DADA_ISP_SMMU_LEGACY_COMPAT_H
#define DADA_ISP_SMMU_LEGACY_COMPAT_H

#include "../dada-touch/drv/smmu_snapshot.h"

#define DADA_SMMU_CAMERA_IOCTL          0x00222014u
#define DADA_SMMU_SET_ROUTE_IOCTL       0x00222608u
#define DADA_SMMU_BROKER_VERSION        1u
#define DADA_SMMU_CAMERA_STREAM_COUNT   6u
#define DADA_SMMU_APERTURE_BYTES        0x00100000u

typedef struct {
    uint32_t size, version;
} DSB_REQUEST;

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

enum {
    DSB_OK = 0,
    DSB_BAD_CONFIG = 11,
    DSB_CONFLICT = 12,
    DSB_NO_SLOT = 13,
    DSB_IO_ERROR = 14
};

#endif

/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_SMMU_ABI_H
#define DADA_SMMU_ABI_H

#include <stdint.h>
#include "../dada-touch/drv/smmu_snapshot.h"

/* Standalone Apps SMMU routing broker device paths:
 *   Kernel: \Device\DadaSmmu
 *   User:   \\.\DadaSmmu (read-only snapshot)
 */
#define DADA_SMMU_DEVICE_NT_PATH        L"\\Device\\DadaSmmu"
#define DADA_SMMU_DEVICE_DOS_PATH       L"\\DosDevices\\DadaSmmu"
#define DADA_SMMU_BROKER_VERSION        1u

/* Legacy named stream-profile IOCTLs (KernelMode only, METHOD_BUFFERED). */
#define DADA_SMMU_WLAN_IOCTL            0x00222008u
#define DADA_SMMU_FASTRPC_IOCTL         0x0022200Cu
#define DADA_SMMU_AUDIO_IOCTL           0x00222010u
#define DADA_SMMU_IR_IOCTL              0x00222014u

/* Generic SMMU broker & diagnostic IOCTLs (METHOD_BUFFERED). */
#define DADA_SMMU_SNAPSHOT_IOCTL        0x00222600u /* Read-only snapshot (Admin/System/Kernel) */
#define DADA_SMMU_MAP_STREAMS_IOCTL     0x00222604u /* Generic 1..4 stream bypass map (KernelMode only) */

#define DADA_SMMU_MAX_REQ_STREAMS       4u
#define DADA_SMMU_MAX_AUDIT_CLIENTS     16u

/* Standard 4-byte ASCII tags for audit display. */
#define DADA_SMMU_TAG_WLAN              0x4E414C57u /* "WLAN" */
#define DADA_SMMU_TAG_FASTRPC           0x43505246u /* "FRPC" */
#define DADA_SMMU_TAG_AUDIO             0x4F445541u /* "AUDO" */
#define DADA_SMMU_TAG_IR                0x52494444u /* "DDIR" */

typedef struct {
    uint32_t size;
    uint32_t version;
} DSB_REQUEST;

typedef struct {
    uint32_t size;
    uint32_t version;
    DSS_SNAPSHOT snapshot;
    uint32_t slot;
    uint32_t smr;
    uint32_t s2cr;
    uint32_t route_reason;
} DSB_REPLY;

typedef struct {
    uint32_t size;
    uint32_t version;
    DSS_SNAPSHOT snapshot;
    uint32_t slot[2];
    uint32_t smr[2];
    uint32_t s2cr;
    uint32_t route_reason;
} DSB_FASTRPC_REPLY;

typedef DSB_FASTRPC_REPLY DSB_AUDIO_REPLY;
typedef DSB_FASTRPC_REPLY DSB_IR_REPLY;

typedef struct {
    uint32_t size;
    uint32_t version;
    uint32_t client_tag;
    uint32_t count;                             /* 1..DADA_SMMU_MAX_REQ_STREAMS */
    uint32_t ids[DADA_SMMU_MAX_REQ_STREAMS];    /* 15-bit SIDs (0..0x7FFF) */
    uint32_t masks[DADA_SMMU_MAX_REQ_STREAMS];  /* 15-bit SMR masks (0..0x7FFF) */
} DADA_SMMU_MAP_REQ;

typedef struct {
    uint32_t size;
    uint32_t version;
    DSS_SNAPSHOT snapshot;
    uint32_t count;
    uint32_t s2cr;
    uint32_t route_reason;
    uint32_t slots[DADA_SMMU_MAX_REQ_STREAMS];
    uint32_t smrs[DADA_SMMU_MAX_REQ_STREAMS];
} DADA_SMMU_MAP_REPLY;

typedef struct {
    uint32_t client_tag;
    uint32_t count;
    uint32_t hits;
    uint32_t slots[DADA_SMMU_MAX_REQ_STREAMS];
    uint32_t smrs[DADA_SMMU_MAX_REQ_STREAMS];
} DADA_SMMU_AUDIT_ENTRY;

typedef struct {
    uint32_t size;
    uint32_t version;
    uint32_t ready;
    uint32_t mapped_aperture_bytes;
    int32_t hardware_status;
    int32_t last_error;
    uint32_t total_requests;
    uint32_t total_writes;
    uint32_t error_count;
    uint32_t active_clients;
    DSS_SNAPSHOT smmu;
    DADA_SMMU_AUDIT_ENTRY clients[DADA_SMMU_MAX_AUDIT_CLIENTS];
} DADA_SMMU_SNAPSHOT;

enum {
    DSB_OK = 0,
    DSB_BAD_CONFIG = 11,
    DSB_CONFLICT = 12,
    DSB_NO_SLOT = 13,
    DSB_IO_ERROR = 14
};

#ifdef __cplusplus
static_assert(sizeof(DSB_REQUEST) == 8, "DSB_REQUEST ABI changed");
static_assert(sizeof(DSB_REPLY) == 160, "DSB_REPLY ABI changed");
static_assert(sizeof(DSB_FASTRPC_REPLY) == 168, "DSB_FASTRPC_REPLY ABI changed");
static_assert(sizeof(DADA_SMMU_MAP_REQ) == 48, "DADA_SMMU_MAP_REQ ABI changed");
static_assert(sizeof(DADA_SMMU_MAP_REPLY) == 188, "DADA_SMMU_MAP_REPLY ABI changed");
static_assert(sizeof(DADA_SMMU_AUDIT_ENTRY) == 44, "DADA_SMMU_AUDIT_ENTRY ABI changed");
static_assert(sizeof(DADA_SMMU_SNAPSHOT) == 880, "DADA_SMMU_SNAPSHOT ABI changed");
#else
_Static_assert(sizeof(DSB_REQUEST) == 8, "DSB_REQUEST ABI changed");
_Static_assert(sizeof(DSB_REPLY) == 160, "DSB_REPLY ABI changed");
_Static_assert(sizeof(DSB_FASTRPC_REPLY) == 168, "DSB_FASTRPC_REPLY ABI changed");
_Static_assert(sizeof(DADA_SMMU_MAP_REQ) == 48, "DADA_SMMU_MAP_REQ ABI changed");
_Static_assert(sizeof(DADA_SMMU_MAP_REPLY) == 188, "DADA_SMMU_MAP_REPLY ABI changed");
_Static_assert(sizeof(DADA_SMMU_AUDIT_ENTRY) == 44, "DADA_SMMU_AUDIT_ENTRY ABI changed");
_Static_assert(sizeof(DADA_SMMU_SNAPSHOT) == 880, "DADA_SMMU_SNAPSHOT ABI changed");
#endif

#endif

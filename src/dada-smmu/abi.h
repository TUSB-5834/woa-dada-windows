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
#define DADA_SMMU_MAP_ISOLATED_IOCTL    0x00222610u /* Dedicated isolated CB (CB8..CB63) map (KernelMode only) */
#define DADA_SMMU_SET_STAGE1_IOCTL      0x00222614u /* Stage-1 M=1 2 MiB whitelist on isolated CB >= 8 (KernelMode only) */
#define DADA_SMMU_QUERY_CB_FAULT_IOCTL  0x00222618u /* Read/clear isolated CB >= 8 fault state + GR0 read-only (KernelMode only) */

#define DADA_SMMU_STAGE1_MAX_RANGES         32u
#define DADA_SMMU_STAGE1_ATTR_WBWA          0u /* MAIR[0] = 0xFF (Normal WB-WA, SH=3 Inner-Shareable) */
#define DADA_SMMU_STAGE1_ATTR_NC            1u /* MAIR[1] = 0x44 (Normal Non-Cacheable, SH=2 Outer-Shareable) */
#define DADA_SMMU_STAGE1_FLAG_ENABLE        0x00000001u
#define DADA_SMMU_STAGE1_FLAG_FULL_DDR_2G   0x00000002u
#define DADA_SMMU_STAGE1_FLAG_SINKHOLE      0x00000004u

#define DADA_SMMU_CB_FAULT_FLAG_CLEAR_FSR   0x00000001u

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
    uint32_t size;                              /* sizeof(DADA_SMMU_ISOLATED_REQ) == 56 */
    uint32_t version;                           /* DADA_SMMU_BROKER_VERSION (1u) */
    uint32_t client_tag;
    uint32_t count;                             /* 1..DADA_SMMU_MAX_REQ_STREAMS (4) */
    uint32_t ids[DADA_SMMU_MAX_REQ_STREAMS];
    uint32_t masks[DADA_SMMU_MAX_REQ_STREAMS];
    uint32_t actlr;                             /* allowlist: 0x00000001u, 0x00000003u, 0x00000103u */
    uint32_t sctlr;                             /* allowlist: 0x00000100u (MTCFG=0) or 0x009F0100u (WB-WA) -- always M=0, CFCFG=0, CFIE=0, HUPCF=1 */
} DADA_SMMU_ISOLATED_REQ;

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

typedef struct _DADA_SMMU_STAGE1_RANGE {
    uint64_t PhysAddr;
    uint64_t SizeBytes;
    uint32_t AttrIdx;     /* 0 = WB-WA, 1 = Normal-NC */
    uint32_t Reserved;
} DADA_SMMU_STAGE1_RANGE; /* 24 bytes */

typedef struct _DADA_SMMU_STAGE1_REQ {
    uint32_t Version;         /* 1 */
    uint32_t CbIndex;         /* Must be >= 8 and < NumCb (NEVER CB0..CB7!) */
    uint32_t Actlr;           /* e.g. 0x001 for CB63, 0x103 for CB62 */
    uint32_t Flags;           /* ENABLE (0x1), FULL_DDR_2G (0x2) */
    uint32_t DefaultAttrIdx;  /* 0 = WB-WA, 1 = Normal-NC */
    uint32_t RangeCount;      /* 0..32 */
    DADA_SMMU_STAGE1_RANGE Ranges[DADA_SMMU_STAGE1_MAX_RANGES];
} DADA_SMMU_STAGE1_REQ;       /* 792 bytes */

typedef struct _DADA_SMMU_STAGE1_REPLY {
    uint32_t Version;         /* 1 */
    uint32_t CbIndex;
    uint64_t Ttbr0Phys;
    uint32_t SctlrReadback;
    uint32_t ActlrReadback;
    uint32_t TcrReadback;
    uint32_t Tcr2Readback;
    uint32_t MappedBlockCount;
    uint32_t Reserved;
} DADA_SMMU_STAGE1_REPLY;     /* 40 bytes */

typedef struct _DADA_SMMU_CB_FAULT_REQ {
    uint32_t Version;         /* 1 */
    uint32_t CbIndex;         /* >= 8 and < NumCb */
    uint32_t Flags;           /* bit 0 (0x1): ClearFsr after reading */
    uint32_t Reserved;
} DADA_SMMU_CB_FAULT_REQ;     /* 16 bytes */

typedef struct _DADA_SMMU_CB_FAULT_REPLY {
    uint32_t Version;
    uint32_t CbIndex;
    uint32_t Sctlr;
    uint32_t Actlr;
    uint32_t Fsr;
    uint32_t Fsynr0;
    uint64_t Far;
    uint32_t Gfsr;            /* GR0 0x48 read-only; NEVER touch 0x74! */
    uint32_t Gfsynr0;         /* GR0 0x50 read-only */
    uint64_t Gfar;            /* GR0 0x40 read-only */
    uint32_t OverlappingSmrCount;
    uint32_t Reserved;
} DADA_SMMU_CB_FAULT_REPLY;   /* 56 bytes */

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
static_assert(sizeof(DADA_SMMU_ISOLATED_REQ) == 56, "DADA_SMMU_ISOLATED_REQ ABI changed");
static_assert(sizeof(DADA_SMMU_MAP_REPLY) == 188, "DADA_SMMU_MAP_REPLY ABI changed");
static_assert(sizeof(DADA_SMMU_AUDIT_ENTRY) == 44, "DADA_SMMU_AUDIT_ENTRY ABI changed");
static_assert(sizeof(DADA_SMMU_SNAPSHOT) == 880, "DADA_SMMU_SNAPSHOT ABI changed");
static_assert(sizeof(DADA_SMMU_STAGE1_RANGE) == 24, "DADA_SMMU_STAGE1_RANGE ABI changed");
static_assert(sizeof(DADA_SMMU_STAGE1_REQ) == 792, "DADA_SMMU_STAGE1_REQ ABI changed");
static_assert(sizeof(DADA_SMMU_STAGE1_REPLY) == 40, "DADA_SMMU_STAGE1_REPLY ABI changed");
static_assert(sizeof(DADA_SMMU_CB_FAULT_REQ) == 16, "DADA_SMMU_CB_FAULT_REQ ABI changed");
static_assert(sizeof(DADA_SMMU_CB_FAULT_REPLY) == 56, "DADA_SMMU_CB_FAULT_REPLY ABI changed");
#else
_Static_assert(sizeof(DSB_REQUEST) == 8, "DSB_REQUEST ABI changed");
_Static_assert(sizeof(DSB_REPLY) == 160, "DSB_REPLY ABI changed");
_Static_assert(sizeof(DSB_FASTRPC_REPLY) == 168, "DSB_FASTRPC_REPLY ABI changed");
_Static_assert(sizeof(DADA_SMMU_MAP_REQ) == 48, "DADA_SMMU_MAP_REQ ABI changed");
_Static_assert(sizeof(DADA_SMMU_ISOLATED_REQ) == 56, "DADA_SMMU_ISOLATED_REQ ABI changed");
_Static_assert(sizeof(DADA_SMMU_MAP_REPLY) == 188, "DADA_SMMU_MAP_REPLY ABI changed");
_Static_assert(sizeof(DADA_SMMU_AUDIT_ENTRY) == 44, "DADA_SMMU_AUDIT_ENTRY ABI changed");
_Static_assert(sizeof(DADA_SMMU_SNAPSHOT) == 880, "DADA_SMMU_SNAPSHOT ABI changed");
_Static_assert(sizeof(DADA_SMMU_STAGE1_RANGE) == 24, "DADA_SMMU_STAGE1_RANGE ABI changed");
_Static_assert(sizeof(DADA_SMMU_STAGE1_REQ) == 792, "DADA_SMMU_STAGE1_REQ ABI changed");
_Static_assert(sizeof(DADA_SMMU_STAGE1_REPLY) == 40, "DADA_SMMU_STAGE1_REPLY ABI changed");
_Static_assert(sizeof(DADA_SMMU_CB_FAULT_REQ) == 16, "DADA_SMMU_CB_FAULT_REQ ABI changed");
_Static_assert(sizeof(DADA_SMMU_CB_FAULT_REPLY) == 56, "DADA_SMMU_CB_FAULT_REPLY ABI changed");
#endif

#endif

/* SPDX-License-Identifier: LGPL-3.0-or-later */
/*
 * Shared UFS wrapped-key handoff layout ("UFKH" v2).
 * Must remain byte-for-byte identical to AuxiliaryOS:
 *   include/kernel/storage/ufs-key-handoff.h
 */

#ifndef DADA_WINUFS_UKE_UFS_HANDOFF_H
#define DADA_WINUFS_UKE_UFS_HANDOFF_H

#include <stdint.h>

#define UFS_KEY_HANDOFF_MAGIC        0x484B4655U /* "UFKH" */
#define UFS_KEY_HANDOFF_VERSION      2U
#define UFS_KEY_HANDOFF_PAGE         4096U
#define UFS_KEY_HANDOFF_SIZE         65536U
#define UFS_KEY_HANDOFF_WRITE_OFFSET UFS_KEY_HANDOFF_PAGE
#define UFS_KEY_HANDOFF_WRITE_MAX    ((UFS_KEY_HANDOFF_SIZE - UFS_KEY_HANDOFF_WRITE_OFFSET) / 8U)
#define UFS_KEY_HANDOFF_ENTRIES      8U
#define UFS_KEY_HANDOFF_WRAPPED_MAX  112U

typedef enum _UFS_KEY_HANDOFF_ROLE {
    UFS_KEY_ROLE_METADATA  = 1,
    UFS_KEY_ROLE_DE_SYSTEM = 2,
    UFS_KEY_ROLE_DE_USER0  = 3,
    UFS_KEY_ROLE_CE_USER0  = 4,
} UFS_KEY_HANDOFF_ROLE;

#pragma pack(push, 1)

typedef struct _UFS_KEY_HANDOFF_ENTRY {
    uint32_t Role;
    uint32_t Size;
    uint8_t  KeyId[16];
    uint8_t  Wrapped[UFS_KEY_HANDOFF_WRAPPED_MAX];
} UFS_KEY_HANDOFF_ENTRY;

typedef struct _UFS_KEY_HANDOFF {
    uint32_t              Magic;
    uint16_t              Version;
    uint16_t              HeaderSize;
    uint32_t              Count;
    uint32_t              Lun;
    uint64_t              StartSector;
    uint64_t              Sectors;
    uint32_t              DataUnit;
    uint8_t               PartitionGuid[16];
    uint32_t              WriteOffset;
    uint32_t              WriteCount;
    uint32_t              Reserved;
    UFS_KEY_HANDOFF_ENTRY Entries[UFS_KEY_HANDOFF_ENTRIES];
} UFS_KEY_HANDOFF;

typedef struct _UFS_KEY_HANDOFF_RANGE {
    uint32_t Start;
    uint32_t Count;
} UFS_KEY_HANDOFF_RANGE;

#pragma pack(pop)

_Static_assert(sizeof(UFS_KEY_HANDOFF_ENTRY) == 136, "handoff entry layout");
_Static_assert(sizeof(UFS_KEY_HANDOFF) <= UFS_KEY_HANDOFF_WRITE_OFFSET, "handoff header fits page 0");
_Static_assert(sizeof(UFS_KEY_HANDOFF_RANGE) == 8, "handoff range layout");

#endif /* DADA_WINUFS_UKE_UFS_HANDOFF_H */

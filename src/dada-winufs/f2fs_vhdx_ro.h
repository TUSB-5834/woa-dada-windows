/* SPDX-License-Identifier: GPL-2.0-only */
/* Freestanding read-only F2FS + fscrypt v2 + VHDX v1.00 extent mapper. */

#ifndef DADA_WINUFS_F2FS_VHDX_RO_H
#define DADA_WINUFS_F2FS_VHDX_RO_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "fscrypt_lite.h"

#define F2FS_RO_BLOCK_SIZE         4096U
#define F2FS_RO_MAX_VDISKS         4U
#define F2FS_RO_PATH_MAX           128U
#define F2FS_RO_MAX_EXTENTS        8192U
#define F2FS_RO_INVALID_SLOT       0xFFU

#define F2FS_EXT_FLAG_SPARSE       0x01U

typedef struct _F2FS_CRYPTO_KEY {
    uint8_t KeySlot;
    uint8_t Role;
    bool    HasSwSecret;
    uint8_t KeyId[FSCRYPT_KEY_ID_SIZE];
    uint8_t SwSecret[FSCRYPT_SW_SECRET_SIZE];
} F2FS_CRYPTO_KEY;

typedef struct _F2FS_VHDX_EXTENT {
    uint32_t VirtBlock4K;
    uint32_t BlockCount4K;
    uint32_t PhysBlock4K;
    uint32_t FileBlock4K;
    uint32_t Flags;
} F2FS_VHDX_EXTENT;

typedef struct _F2FS_VDISK {
    bool              Present;
    bool              Encrypted;
    bool              Pinned;
    bool              Writable;
    uint8_t           KeySlot;
    uint32_t          Ino;
    uint32_t          LogicalSectorSize;
    uint32_t          BlockSize;
    uint64_t          VirtualSizeBytes;
    uint64_t          FileSizeBytes;
    uint8_t           VirtualDiskId[16];
    char              Path[F2FS_RO_PATH_MAX];
    F2FS_VHDX_EXTENT *Extents;
    uint32_t          ExtentCount;
    uint32_t          ExtentCap;
} F2FS_VDISK;

typedef struct _F2FS_SCAN_DIAG {
    uint32_t SuperOk;
    uint32_t CpOk;
    uint32_t RootOk;
    uint32_t DirsScanned;
    uint32_t FilesChecked;
    uint32_t VhdxFound;
    uint32_t VdiskCount;
    int32_t  LastError;
    uint64_t CpVersion;
    uint32_t CpFlags;
    uint32_t RootIno;
    uint32_t Feature;
    uint32_t NatJournalCount;
} F2FS_SCAN_DIAG;

typedef bool (*F2FS_READ_BLOCK_FN)(
    void *Ctx,
    uint64_t PhysBlock4K,
    uint8_t KeySlot,
    uint64_t Dun,
    uint8_t Out[F2FS_RO_BLOCK_SIZE]);

typedef void *(*F2FS_ALLOC_FN)(void *Ctx, size_t Bytes);
typedef void  (*F2FS_FREE_FN)(void *Ctx, void *Ptr);

typedef struct _F2FS_SCAN_CONFIG {
    void                 *IoCtx;
    F2FS_READ_BLOCK_FN    ReadBlock;
    F2FS_ALLOC_FN         Alloc;
    F2FS_FREE_FN          Free;
    uint64_t              UserdataBlocks4K;
    uint8_t               MetadataKeySlot;
    const F2FS_CRYPTO_KEY *Keys;
    uint32_t              KeyCount;
} F2FS_SCAN_CONFIG;

/*
 * Scan F2FS on userdata (root, depth-1 directories, /media/0, /local/tmp) for
 * valid VHDX v1.00 images and populate OutDisks[0..OutCount-1].
 */
bool F2fsScanVhdxDisks(
    const F2FS_SCAN_CONFIG *Cfg,
    F2FS_VDISK OutDisks[F2FS_RO_MAX_VDISKS],
    uint32_t *OutCount,
    F2FS_SCAN_DIAG *Diag);

void F2fsFreeVhdxDisks(
    const F2FS_SCAN_CONFIG *Cfg,
    F2FS_VDISK Disks[F2FS_RO_MAX_VDISKS]);

/* Binary search for the extent covering VirtBlock4K; returns NULL if out of range. */
const F2FS_VHDX_EXTENT *F2fsFindExtent(
    const F2FS_VDISK *Disk,
    uint32_t VirtBlock4K);

#endif /* DADA_WINUFS_F2FS_VHDX_RO_H */

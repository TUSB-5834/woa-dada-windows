/* SPDX-License-Identifier: GPL-2.0-only */
/* Xiaomi 15 (SM8750 / dada) Boot-Start UFS+ICE Storport Miniport declarations. */

#ifndef DADA_WINUFS_WINUFS_H
#define DADA_WINUFS_WINUFS_H

#include <ntddk.h>
#include <storport.h>
#include <srbhelper.h>
#include <ntddscsi.h>
#include <stddef.h>
#include <stdint.h>

#include "ufshci.h"
#include "uke_ufs_handoff.h"
#include "qcom_scm_ice.h"
#include "f2fs_vhdx_ro.h"

#define WINUFS_MAX_SLOTS          32U
#define WINUFS_DUMP_SLOTS         2U
#define WINUFS_MAX_LUNS           8U
#define WINUFS_MAX_PRDT           128U
#define WINUFS_CMD_UPIU_SIZE      512U
#define WINUFS_RSP_UPIU_SIZE      512U
#define WINUFS_BOUNCE_SIZE        4096U
#define WINUFS_MAX_XFER_BYTES     (256U * 1024U)
#define WINUFS_MAX_SG_BREAKS      65U
#define WINUFS_VDISK_POOL_SIZE    (1024U * 1024U)

#define WINUFS_UCD_CMD_OFFSET     0U
#define WINUFS_UCD_RSP_OFFSET     WINUFS_CMD_UPIU_SIZE
#define WINUFS_UCD_PRDT_OFFSET    (WINUFS_CMD_UPIU_SIZE + WINUFS_RSP_UPIU_SIZE)

/* Diagnostic miniport IOCTL (IOCTL_SCSI_MINIPORT) */
#define DADA_IOCTL_SIGNATURE          "DADAICE1"
#define DADA_IOCTL_GET_STATUS         0x80000001U
#define DADA_IOCTL_READ_CRYPTO_BLOCK  0x80000002U
#define DADA_IOCTL_LIST_VDISKS        0x80000003U
#define DADA_IOCTL_TEST_WRITE_GUARD   0x80000004U

#define VDISK_CHUNK_NONE              0U
#define VDISK_CHUNK_READ              1U
#define VDISK_CHUNK_WRITE_FULL        2U
#define VDISK_CHUNK_WRITE_RMW_READ    3U

#define WINUFS_INVALID_SLOT           0xFFU

/* 128-byte aligned per-slot UCD + aligned control bounce buffer. */
typedef struct _WINUFS_UCD {
    uint8_t CmdUpiu[WINUFS_CMD_UPIU_SIZE];
    uint8_t RspUpiu[WINUFS_RSP_UPIU_SIZE];
    UFS_PRD Prdt[WINUFS_MAX_PRDT];
    uint8_t Bounce[WINUFS_BOUNCE_SIZE];
} WINUFS_UCD;

_Static_assert((sizeof(WINUFS_UCD) % 128U) == 0U, "WINUFS_UCD must be 128-byte aligned");

/* 4096-byte aligned DMA header + two 4 KiB SHM-bridgeable SCM pages. */
typedef struct _WINUFS_DMA_HEADER {
    UFS_UTRD  Utrd[WINUFS_MAX_SLOTS];  /* 0x0000..0x03FF (1024 bytes) */
    UFS_UTMRD Utmrd[8];                /* 0x0400..0x067F (640 bytes) */
    uint8_t   Pad[2432];               /* 0x0680..0x0FFF */
    uint8_t   ScmExtPage[4096];        /* 0x1000..0x1FFF (4 KiB aligned) */
    uint8_t   ScmBufPage[4096];        /* 0x2000..0x2FFF (4 KiB aligned) */
} WINUFS_DMA_HEADER;

_Static_assert(sizeof(WINUFS_DMA_HEADER) == 12288U, "WINUFS_DMA_HEADER must be 12288 bytes");

#pragma pack(push, 1)

typedef struct _DADA_WINUFS_STATUS {
    uint64_t HandoffPhys;
    uint32_t HandoffLength;
    uint32_t HandoffValid;
    uint32_t HandoffZeroed;
    uint32_t HandoffMagic;
    uint32_t HandoffVersion;
    uint32_t UserdataLun;
    uint32_t DataUnit;
    uint64_t UserdataStartSector;
    uint64_t UserdataSectors;
    uint32_t KeyCount;
    uint32_t WriteRangeCount;
    uint32_t Cap;
    uint32_t HciVersion;
    uint32_t HwVersion;
    uint32_t Hce;
    uint32_t CryptoCap;
    uint32_t IceSlots;
    uint32_t IceProgrammedMask;
    uint32_t SwSecretOkMask;
    uint32_t WriteBlockedCount;
    uint32_t Reserved;
    uint8_t  RoleToSlot[8];
    int64_t  KeySmcStatus[8];
    int64_t  KeyShmStatus[8];
} DADA_WINUFS_STATUS;

typedef struct _DADA_READ_CRYPTO_REQ {
    uint32_t Role;            /* 1=METADATA, 2=DE_SYSTEM, 3=DE_USER0, 4=CE_USER0, 0=raw plaintext */
    uint32_t Reserved;
    uint64_t DataUnitIndex;   /* 4 KiB unit offset from userdata start */
    uint64_t Dun;             /* 64-bit DUN to program into UTRD DW1/DW3 */
    uint8_t  Data[4096];      /* Output decrypted 4 KiB block */
} DADA_READ_CRYPTO_REQ;

typedef struct _DADA_VDISK_INFO {
    uint32_t Present;
    uint32_t Encrypted;
    uint32_t Pinned;
    uint32_t Writable;
    uint32_t Ino;
    uint32_t KeySlot;
    uint32_t LogicalSectorSize;
    uint32_t BlockSize;
    uint64_t VirtualSizeBytes;
    uint64_t FileSizeBytes;
    uint32_t ExtentCount;
    uint32_t Reserved;
    uint8_t  VirtualDiskId[16];
    char     Path[F2FS_RO_PATH_MAX];
} DADA_VDISK_INFO;

typedef struct _DADA_LIST_VDISKS_RESP {
    F2FS_SCAN_DIAG  Diag;
    DADA_VDISK_INFO Disks[F2FS_RO_MAX_VDISKS];
} DADA_LIST_VDISKS_RESP;

typedef struct _DADA_WRITE_GUARD_TEST {
    uint32_t StartBlock4K;
    uint32_t BlockCount4K;
    uint32_t Allowed;
    uint32_t WriteRangeCount;
    uint32_t FirstRangeStart;
    uint32_t FirstRangeCount;
} DADA_WRITE_GUARD_TEST;

#pragma pack(pop)

typedef struct _WINUFS_SRB_EXT {
    PSTOR_SCATTER_GATHER_LIST SgList;
} WINUFS_SRB_EXT, *PWINUFS_SRB_EXT;

typedef struct _WINUFS_SLOT {
    PSTORAGE_REQUEST_BLOCK Srb;
    PVOID                  UserBuffer;
    ULONG                  ExpectedLength;
    BOOLEAN                InUse;
    BOOLEAN                UsingBounce;
    BOOLEAN                IsDataIn;
    BOOLEAN                IsIoctlCryptoRead;
    BOOLEAN                IsVdiskChunked;
    UCHAR                  VdiskChunkMode;
    UCHAR                  VdiskIndex;
    uint64_t               VdiskByteOff;
    ULONG                  VdiskTotalBytes;
    ULONG                  VdiskDoneBytes;
    uint8_t               *VdiskSysBuf;
    ULONG                  VdiskCopyOff;
    ULONG                  VdiskCopyLen;
    uint32_t               VdiskRmwPhysBlk;
    uint64_t               VdiskRmwDun;
} WINUFS_SLOT;

typedef struct _WINUFS_EXT {
    PUCHAR           MmioBase;
    ULONG            MmioLength;

    PHYSICAL_ADDRESS HandoffPhys;
    ULONG            HandoffLength;
    BOOLEAN          HandoffValid;
    BOOLEAN          HandoffZeroed;
    ULONG            HandoffRawMagic;
    UFS_KEY_HANDOFF  Handoff;
    UFS_KEY_HANDOFF_RANGE *WriteRanges;
    ULONG            WriteRangeCount;
    uint64_t         UserdataStartLba; /* In 4 KiB UFS logical blocks */
    uint64_t         UserdataNumLbas;  /* In 4 KiB UFS logical blocks */

    ULONG            Cap;
    ULONG            HciVersion;
    ULONG            HwVersion;
    ULONG            Hce;
    ULONG            CryptoCap;
    ULONG            IceSlots;
    ULONG            NumSlots;
    ULONG            NumTmSlots;
    ULONG            IntMask;

    ULONG            IceProgrammedMask;
    ULONG            SwSecretOkMask;
    ULONG            WriteBlockedCount;
    uint8_t          RoleToSlot[8];
    int64_t          KeySmcStatus[8];
    int64_t          KeyShmStatus[8];
    uint8_t          SwSecrets[8][QCOM_SCM_SW_SECRET_SIZE];

    BOOLEAN          DumpMode;
    BOOLEAN          LinkWarm;
    BOOLEAN          HwInitialized;
    BOOLEAN          Stopped;

    ULONG            AllocatedMask;
    ULONG            ActiveMask;
    ULONG            TotalSubmitted;
    ULONG            TotalCompleted;
    PVOID            RawUncached;
    WINUFS_DMA_HEADER *DmaHeader;
    WINUFS_UCD        *Ucds;
    uint64_t         DmaPhysBase;

    uint8_t         *ScmExtPage;
    uint64_t         ScmExtPhys;
    uint8_t         *ScmBufPage;
    uint64_t         ScmBufPhys;

    WINUFS_SLOT      Slots[WINUFS_MAX_SLOTS];

    /* M7.3: Read-only F2FS + fscrypt v2 + VHDX virtual SCSI LUNs (Bus 1) */
    uint8_t         *VdiskPool;
    ULONG            VdiskPoolSize;
    BOOLEAN          VdiskScanned;
    uint32_t         VdiskCount;
    F2FS_VDISK       Vdisks[F2FS_RO_MAX_VDISKS];
    F2FS_SCAN_DIAG   VdiskDiag;
} WINUFS_EXT, *PWINUFS_EXT;

/* ARM64 memory barriers for DMA descriptor ordering */
static inline void WinUfsDmaWmb(void)
{
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline void WinUfsDmaRmb(void)
{
    __asm__ volatile("dsb ld" ::: "memory");
}

/* Hardware helper entry points (ufs_hw.c) */
ULONG WinUfsReadReg(PWINUFS_EXT Ext, ULONG Offset);
VOID  WinUfsWriteReg(PWINUFS_EXT Ext, ULONG Offset, ULONG Value);
BOOLEAN WinUfsHwInit(PWINUFS_EXT Ext);
VOID    WinUfsHwStop(PWINUFS_EXT Ext);
BOOLEAN WinUfsSubmitScsiSrb(PWINUFS_EXT Ext, PSTORAGE_REQUEST_BLOCK Srb, PWINUFS_SRB_EXT SrbExt);
BOOLEAN WinUfsHandleIoctl(PWINUFS_EXT Ext, PSTORAGE_REQUEST_BLOCK Srb);
BOOLEAN WinUfsProcessInterrupt(PWINUFS_EXT Ext);
BOOLEAN WinUfsResetController(PWINUFS_EXT Ext);
BOOLEAN WinUfsReadBlockPolled(
    PWINUFS_EXT Ext,
    uint64_t PhysBlock4K,
    uint8_t KeySlot,
    uint64_t Dun,
    uint8_t Out[4096]);
BOOLEAN WinUfsAllocSlotLocked(PWINUFS_EXT Ext, PULONG OutSlot);
VOID    WinUfsProgramCryptoReadUtrd(
    PWINUFS_EXT Ext,
    ULONG Slot,
    uint64_t PhysBlock4K,
    uint32_t BlockCount4K,
    uint8_t KeySlot,
    uint64_t Dun,
    ULONG PrdtCount);
VOID    WinUfsProgramCryptoWriteUtrd(
    PWINUFS_EXT Ext,
    ULONG Slot,
    uint64_t PhysBlock4K,
    uint32_t BlockCount4K,
    uint8_t KeySlot,
    uint64_t Dun,
    ULONG PrdtCount);
BOOLEAN WinUfsIsRangeWritable(
    PWINUFS_EXT Ext,
    uint32_t StartBlock4K,
    uint32_t Count4K);
uint64_t WinUfsBouncePhys(PWINUFS_EXT Ext, ULONG Slot);
ULONG   WinUfsBuildDirectSgPrdt(
    PWINUFS_EXT Ext,
    ULONG Slot,
    PSTOR_SCATTER_GATHER_LIST Sg,
    ULONG DataLen);
BOOLEAN WinUfsPollSingleSlot(PWINUFS_EXT Ext, ULONG Slot, ULONG TimeoutMs);
VOID    WinUfsCompleteSlot(PWINUFS_EXT Ext, ULONG Slot);

/* Virtual VHDX SCSI LUN entry points (vdisk_scsi.c) */
VOID    WinUfsVdiskInit(PWINUFS_EXT Ext);
BOOLEAN WinUfsSubmitVdiskSrb(
    PWINUFS_EXT Ext,
    PSTORAGE_REQUEST_BLOCK Srb,
    PWINUFS_SRB_EXT SrbExt,
    UCHAR TargetId,
    UCHAR Lun);
VOID    WinUfsVdiskOnChunkDoneLocked(PWINUFS_EXT Ext, ULONG Slot, BOOLEAN Ok);

#endif /* DADA_WINUFS_WINUFS_H */

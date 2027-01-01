/* SPDX-License-Identifier: GPL-2.0-only */
/* Virtual SCSI LUN emulation (Bus 1) backed by F2FS + fscrypt v2 + VHDX on UFS ICE. */

#include "winufs.h"

/* ============================ F2FS Scanner Glue ============================ */

static bool VdiskReadBlockCb(
    void *Ctx,
    uint64_t PhysBlock4K,
    uint8_t KeySlot,
    uint64_t Dun,
    uint8_t Out[F2FS_RO_BLOCK_SIZE])
{
    return WinUfsReadBlockPolled((PWINUFS_EXT)Ctx, PhysBlock4K, KeySlot, Dun, Out) ? true : false;
}

/* ============================ Pre-Allocated DIRQL-Safe Pool ============================ */

#define VDISK_POOL_MAGIC  0x5650424BU /* "VPBK" */

typedef struct _VDISK_POOL_HDR {
    uint32_t Size;     /* Payload size in bytes (multiple of 16) */
    uint32_t Free;     /* 1 = free, 0 = in use */
    uint32_t NextOff;  /* Byte offset of next header, or 0 if last */
    uint32_t Magic;
} VDISK_POOL_HDR;

_Static_assert(sizeof(VDISK_POOL_HDR) == 16U, "VDISK_POOL_HDR must be 16 bytes");

static VOID VdiskPoolInit(PWINUFS_EXT Ext)
{
    if (!Ext->VdiskPool || Ext->VdiskPoolSize < 64U) {
        return;
    }
    VDISK_POOL_HDR *h = (VDISK_POOL_HDR *)Ext->VdiskPool;
    h->Size = (Ext->VdiskPoolSize - sizeof(VDISK_POOL_HDR)) & ~15U;
    h->Free = 1U;
    h->NextOff = 0U;
    h->Magic = VDISK_POOL_MAGIC;
}

static void *VdiskAllocCb(void *Ctx, size_t Bytes)
{
    PWINUFS_EXT ext = (PWINUFS_EXT)Ctx;
    if (!ext || !ext->VdiskPool || Bytes == 0U || Bytes > ext->VdiskPoolSize) {
        return NULL;
    }
    uint32_t need = (uint32_t)((Bytes + 15U) & ~(size_t)15U);
    uint32_t off = 0;

    for (ULONG guard = 0; guard < 4096U; guard++) {
        VDISK_POOL_HDR *h = (VDISK_POOL_HDR *)(ext->VdiskPool + off);
        if (h->Magic != VDISK_POOL_MAGIC) {
            return NULL;
        }
        if (h->Free && h->Size >= need) {
            if (h->Size >= need + sizeof(VDISK_POOL_HDR) + 16U) {
                uint32_t splitOff = off + sizeof(VDISK_POOL_HDR) + need;
                VDISK_POOL_HDR *n = (VDISK_POOL_HDR *)(ext->VdiskPool + splitOff);
                n->Size = h->Size - need - sizeof(VDISK_POOL_HDR);
                n->Free = 1U;
                n->NextOff = h->NextOff;
                n->Magic = VDISK_POOL_MAGIC;
                h->Size = need;
                h->NextOff = splitOff;
            }
            h->Free = 0U;
            return (void *)(h + 1);
        }
        if (h->NextOff == 0U) {
            break;
        }
        off = h->NextOff;
    }
    return NULL;
}

static void VdiskFreeCb(void *Ctx, void *Ptr)
{
    PWINUFS_EXT ext = (PWINUFS_EXT)Ctx;
    if (!ext || !ext->VdiskPool || !Ptr) {
        return;
    }
    uint8_t *p = (uint8_t *)Ptr;
    if (p < ext->VdiskPool + sizeof(VDISK_POOL_HDR) ||
        p >= ext->VdiskPool + ext->VdiskPoolSize) {
        return;
    }
    VDISK_POOL_HDR *target = (VDISK_POOL_HDR *)(p - sizeof(VDISK_POOL_HDR));
    if (target->Magic != VDISK_POOL_MAGIC) {
        return;
    }
    target->Free = 1U;

    /* Coalesce adjacent free blocks from head of pool. */
    uint32_t off = 0;
    for (ULONG guard = 0; guard < 4096U; guard++) {
        VDISK_POOL_HDR *h = (VDISK_POOL_HDR *)(ext->VdiskPool + off);
        if (h->Magic != VDISK_POOL_MAGIC || h->NextOff == 0U) {
            break;
        }
        VDISK_POOL_HDR *n = (VDISK_POOL_HDR *)(ext->VdiskPool + h->NextOff);
        if (h->Free && n->Magic == VDISK_POOL_MAGIC && n->Free) {
            h->Size += sizeof(VDISK_POOL_HDR) + n->Size;
            h->NextOff = n->NextOff;
            n->Magic = 0U;
            continue;
        }
        off = h->NextOff;
    }
}

static BOOLEAN IsAllZero16(const uint8_t Buf[16])
{
    uint8_t acc = 0;
    for (ULONG i = 0; i < 16U; i++) {
        acc |= Buf[i];
    }
    return acc == 0U;
}

VOID WinUfsVdiskInit(PWINUFS_EXT Ext)
{
    F2FS_CRYPTO_KEY keys[UFS_KEY_HANDOFF_ENTRIES];
    F2FS_SCAN_CONFIG cfg;
    ULONG keyCount = 0;
    ULONG i;

    if (Ext->VdiskScanned || Ext->DumpMode || !Ext->HandoffValid) {
        return;
    }
    Ext->VdiskScanned = TRUE;

    if (!Ext->VdiskPool || Ext->VdiskPoolSize < 64U) {
        Ext->VdiskDiag.LastError = -101;
        return;
    }
    VdiskPoolInit(Ext);

    if (Ext->RoleToSlot[UFS_KEY_ROLE_METADATA] == WINUFS_INVALID_SLOT) {
        Ext->VdiskDiag.LastError = -200;
        return;
    }

    RtlZeroMemory(keys, sizeof(keys));
    for (i = 0; i < Ext->Handoff.Count && i < UFS_KEY_HANDOFF_ENTRIES; i++) {
        const UFS_KEY_HANDOFF_ENTRY *e = &Ext->Handoff.Entries[i];
        if (!(Ext->IceProgrammedMask & (1U << i))) {
            continue;
        }
        if (e->Role < UFS_KEY_ROLE_DE_SYSTEM || e->Role > UFS_KEY_ROLE_CE_USER0) {
            continue;
        }
        F2FS_CRYPTO_KEY *k = &keys[keyCount];
        k->KeySlot = (uint8_t)i;
        k->Role = (uint8_t)e->Role;
        k->HasSwSecret = ((Ext->SwSecretOkMask & (1U << i)) != 0U);
        if (k->HasSwSecret) {
            RtlCopyMemory(k->SwSecret, Ext->SwSecrets[i], FSCRYPT_SW_SECRET_SIZE);
        }
        if (!IsAllZero16(e->KeyId)) {
            RtlCopyMemory(k->KeyId, e->KeyId, FSCRYPT_KEY_ID_SIZE);
        } else if (k->HasSwSecret) {
            FscryptDeriveKeyId(k->SwSecret, k->KeyId);
        } else {
            continue;
        }
        keyCount++;
    }

    RtlZeroMemory(&cfg, sizeof(cfg));
    cfg.IoCtx = Ext;
    cfg.ReadBlock = VdiskReadBlockCb;
    cfg.Alloc = VdiskAllocCb;
    cfg.Free = VdiskFreeCb;
    cfg.UserdataBlocks4K = Ext->UserdataNumLbas;
    cfg.MetadataKeySlot = Ext->RoleToSlot[UFS_KEY_ROLE_METADATA];
    cfg.Keys = keys;
    cfg.KeyCount = keyCount;

    (void)F2fsScanVhdxDisks(&cfg, Ext->Vdisks, &Ext->VdiskCount, &Ext->VdiskDiag);
    RtlSecureZeroMemory(keys, sizeof(keys));

    /*
     * M7.4 Whitelist Gate: mark a virtual disk writable ONLY if:
     *   1. UFKH v2 provided non-empty validated WriteRanges,
     *   2. The backing F2FS file has F2FS_PIN_FILE set,
     *   3. Every extent is non-sparse (fixed VHDX) and 100% covered by WriteRanges.
     */
    for (i = 0; i < Ext->VdiskCount && i < F2FS_RO_MAX_VDISKS; i++) {
        F2FS_VDISK *d = &Ext->Vdisks[i];
        d->Writable = false;
        if (!d->Present || !d->Pinned || d->ExtentCount == 0U ||
            !Ext->WriteRanges || Ext->WriteRangeCount == 0U) {
            continue;
        }
        BOOLEAN allCovered = TRUE;
        for (uint32_t j = 0; j < d->ExtentCount; j++) {
            const F2FS_VHDX_EXTENT *e = &d->Extents[j];
            if ((e->Flags & F2FS_EXT_FLAG_SPARSE) ||
                !WinUfsIsRangeWritable(Ext, e->PhysBlock4K, e->BlockCount4K)) {
                allCovered = FALSE;
                break;
            }
        }
        if (allCovered) {
            d->Writable = true;
        }
    }
}

/*
 * Unbypassable binary-search whitelist check against UFKH v2 WriteRanges.
 * Returns TRUE iff every 4 KiB block in [StartBlock4K, StartBlock4K + Count4K)
 * is covered by the sorted, non-overlapping Ext->WriteRanges table.
 */
BOOLEAN WinUfsIsRangeWritable(
    PWINUFS_EXT Ext,
    uint32_t StartBlock4K,
    uint32_t Count4K)
{
    uint64_t cur;
    uint64_t end;

    if (!Ext || !Ext->HandoffValid || !Ext->WriteRanges || Ext->WriteRangeCount == 0U || Count4K == 0U) {
        return FALSE;
    }
    cur = (uint64_t)StartBlock4K;
    end = cur + (uint64_t)Count4K;
    if (end > Ext->UserdataNumLbas) {
        return FALSE;
    }

    while (cur < end) {
        ULONG lo = 0;
        ULONG hi = Ext->WriteRangeCount;
        BOOLEAN matched = FALSE;
        while (lo < hi) {
            ULONG mid = lo + ((hi - lo) >> 1);
            uint64_t rStart = (uint64_t)Ext->WriteRanges[mid].Start;
            uint64_t rEnd = rStart + (uint64_t)Ext->WriteRanges[mid].Count;
            if (cur < rStart) {
                hi = mid;
            } else if (cur >= rEnd) {
                lo = mid + 1U;
            } else {
                cur = rEnd;
                matched = TRUE;
                break;
            }
        }
        if (!matched) {
            return FALSE;
        }
    }
    return TRUE;
}

/* ============================ SCSI Response Helpers ============================ */

static VOID VdiskSetSense(
    PWINUFS_EXT Ext,
    PSTORAGE_REQUEST_BLOCK Srb,
    uint8_t SenseKey,
    uint8_t Asc,
    uint8_t Ascq)
{
    PVOID senseBuf = SrbGetSenseInfoBuffer(Srb);
    UCHAR senseLen = SrbGetSenseInfoBufferLength(Srb);
    UCHAR status = SRB_STATUS_ERROR;

    SrbSetScsiStatus(Srb, SCSISTAT_CHECK_CONDITION);
    if (senseBuf && senseLen >= 18U) {
        uint8_t *s = (uint8_t *)senseBuf;
        RtlZeroMemory(s, 18U);
        s[0] = 0x70;
        s[2] = SenseKey;
        s[7] = 10;
        s[12] = Asc;
        s[13] = Ascq;
        SrbSetSenseInfoBufferLength(Srb, 18U);
        status |= SRB_STATUS_AUTOSENSE_VALID;
    }
    SrbSetSrbStatus(Srb, status);
    StorPortNotification(RequestComplete, Ext, Srb);
}

static VOID VdiskCompleteData(
    PWINUFS_EXT Ext,
    PSTORAGE_REQUEST_BLOCK Srb,
    const uint8_t *Src,
    ULONG SrcLen)
{
    PVOID dst = SrbGetDataBuffer(Srb);
    ULONG xferLen = SrbGetDataTransferLength(Srb);
    ULONG copyLen = (SrcLen < xferLen) ? SrcLen : xferLen;

    if (dst && copyLen > 0U) {
        RtlCopyMemory(dst, Src, copyLen);
    }
    if (dst && xferLen > copyLen) {
        RtlZeroMemory((uint8_t *)dst + copyLen, xferLen - copyLen);
    }
    SrbSetDataTransferLength(Srb, copyLen);
    SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
    SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
    StorPortNotification(RequestComplete, Ext, Srb);
}

static VOID VdiskFormatHex(const uint8_t *In, ULONG Len, char *Out)
{
    static const char hex[] = "0123456789ABCDEF";
    for (ULONG i = 0; i < Len; i++) {
        Out[i * 2U] = hex[In[i] >> 4];
        Out[i * 2U + 1U] = hex[In[i] & 0x0FU];
    }
}

static VOID VdiskBuildSerial(const F2FS_VDISK *Disk, char Out[32])
{
    if (!IsAllZero16(Disk->VirtualDiskId)) {
        VdiskFormatHex(Disk->VirtualDiskId, 16U, Out);
    } else {
        uint8_t tmp[16];
        RtlZeroMemory(tmp, sizeof(tmp));
        tmp[0] = 'D'; tmp[1] = 'A'; tmp[2] = 'D'; tmp[3] = 'A';
        tmp[4] = (uint8_t)(Disk->Ino >> 24);
        tmp[5] = (uint8_t)(Disk->Ino >> 16);
        tmp[6] = (uint8_t)(Disk->Ino >> 8);
        tmp[7] = (uint8_t)(Disk->Ino);
        VdiskFormatHex(tmp, 16U, Out);
    }
}

static VOID VdiskHandleReportLuns(PWINUFS_EXT Ext, PSTORAGE_REQUEST_BLOCK Srb)
{
    uint8_t resp[8 + F2FS_RO_MAX_VDISKS * 8];
    ULONG listLen = Ext->VdiskCount * 8U;

    if (Ext->VdiskCount == 0U) {
        SrbSetSrbStatus(Srb, SRB_STATUS_SELECTION_TIMEOUT);
        StorPortNotification(RequestComplete, Ext, Srb);
        return;
    }

    RtlZeroMemory(resp, sizeof(resp));
    UfsWriteBe32(resp, listLen);
    for (ULONG i = 0; i < Ext->VdiskCount; i++) {
        resp[8U + i * 8U + 1U] = (uint8_t)i;
    }
    VdiskCompleteData(Ext, Srb, resp, 8U + listLen);
}

static VOID VdiskHandleInquiry(PWINUFS_EXT Ext, PSTORAGE_REQUEST_BLOCK Srb, const F2FS_VDISK *Disk, PCDB Cdb)
{
    BOOLEAN evpd = ((Cdb->AsByte[1] & 0x01U) != 0U);
    uint8_t page = Cdb->AsByte[2];

    if (!evpd) {
        uint8_t std[36];
        if (page != 0U) {
            VdiskSetSense(Ext, Srb, 0x05, 0x24, 0x00); /* ILLEGAL REQUEST / INVALID FIELD IN CDB */
            return;
        }
        RtlZeroMemory(std, sizeof(std));
        std[0] = 0x00; /* Direct-access block device */
        std[1] = 0x00; /* Non-removable */
        std[2] = 0x05; /* SPC-3 */
        std[3] = 0x02; /* Response data format 2 */
        std[4] = 31;   /* Additional length */
        std[7] = 0x02; /* CmdQue */
        RtlCopyMemory(&std[8],  "DADA    ", 8U);
        RtlCopyMemory(&std[16], "WINUFS VHDX     ", 16U);
        RtlCopyMemory(&std[32], "0100", 4U);
        VdiskCompleteData(Ext, Srb, std, sizeof(std));
        return;
    }

    if (page == 0x00U) {
        static const uint8_t vpd00[8] = { 0x00, 0x00, 0x00, 0x04, 0x00, 0x80, 0x83, 0xB0 };
        VdiskCompleteData(Ext, Srb, vpd00, sizeof(vpd00));
        return;
    }

    if (page == 0x80U) {
        uint8_t vpd80[4 + 32];
        vpd80[0] = 0x00;
        vpd80[1] = 0x80;
        vpd80[2] = 0x00;
        vpd80[3] = 32;
        VdiskBuildSerial(Disk, (char *)&vpd80[4]);
        VdiskCompleteData(Ext, Srb, vpd80, sizeof(vpd80));
        return;
    }

    if (page == 0x83U) {
        /* T10 Vendor ID Based Device Identification: "DADA    WINUFS-" + 32 hex chars = 47 bytes */
        uint8_t vpd83[4 + 4 + 47];
        RtlZeroMemory(vpd83, sizeof(vpd83));
        vpd83[0] = 0x00;
        vpd83[1] = 0x83;
        vpd83[2] = 0x00;
        vpd83[3] = 4 + 47;
        vpd83[4] = 0x02; /* ASCII */
        vpd83[5] = 0x01; /* T10 Vendor ID based, LUN association */
        vpd83[6] = 0x00;
        vpd83[7] = 47;
        RtlCopyMemory(&vpd83[8], "DADA    WINUFS-", 15U);
        VdiskBuildSerial(Disk, (char *)&vpd83[23]);
        VdiskCompleteData(Ext, Srb, vpd83, sizeof(vpd83));
        return;
    }

    if (page == 0xB0U) {
        uint8_t vpdB0[64];
        uint32_t secSize = Disk->LogicalSectorSize ? Disk->LogicalSectorSize : 512U;
        uint16_t gran = (uint16_t)(4096U / secSize);
        uint32_t maxBlocks = WINUFS_MAX_XFER_BYTES / secSize;
        RtlZeroMemory(vpdB0, sizeof(vpdB0));
        vpdB0[0] = 0x00;
        vpdB0[1] = 0xB0;
        vpdB0[2] = 0x00;
        vpdB0[3] = 0x3C;
        vpdB0[6] = (uint8_t)(gran >> 8);
        vpdB0[7] = (uint8_t)(gran);
        UfsWriteBe32(&vpdB0[8], maxBlocks);
        UfsWriteBe32(&vpdB0[12], maxBlocks);
        VdiskCompleteData(Ext, Srb, vpdB0, sizeof(vpdB0));
        return;
    }

    VdiskSetSense(Ext, Srb, 0x05, 0x24, 0x00);
}

static VOID VdiskHandleReadCapacity10(PWINUFS_EXT Ext, PSTORAGE_REQUEST_BLOCK Srb, const F2FS_VDISK *Disk)
{
    uint8_t resp[8];
    uint64_t totalSectors = Disk->VirtualSizeBytes / Disk->LogicalSectorSize;
    uint32_t lastLba = (totalSectors == 0ULL) ? 0U
                     : (totalSectors - 1ULL > 0xFFFFFFFFULL) ? 0xFFFFFFFFU
                     : (uint32_t)(totalSectors - 1ULL);
    UfsWriteBe32(&resp[0], lastLba);
    UfsWriteBe32(&resp[4], Disk->LogicalSectorSize);
    VdiskCompleteData(Ext, Srb, resp, sizeof(resp));
}

static VOID VdiskHandleReadCapacity16(PWINUFS_EXT Ext, PSTORAGE_REQUEST_BLOCK Srb, const F2FS_VDISK *Disk)
{
    uint8_t resp[32];
    uint64_t totalSectors = Disk->VirtualSizeBytes / Disk->LogicalSectorSize;
    uint64_t lastLba = (totalSectors > 0ULL) ? (totalSectors - 1ULL) : 0ULL;
    RtlZeroMemory(resp, sizeof(resp));
    UfsWriteBe32(&resp[0], (uint32_t)(lastLba >> 32));
    UfsWriteBe32(&resp[4], (uint32_t)(lastLba & 0xFFFFFFFFULL));
    UfsWriteBe32(&resp[8], Disk->LogicalSectorSize);
    /* Logical blocks per physical block exponent: 3 => 8 * 512 = 4096 bytes */
    resp[13] = (Disk->LogicalSectorSize == 512U) ? 3U : 0U;
    VdiskCompleteData(Ext, Srb, resp, sizeof(resp));
}

static VOID VdiskHandleModeSense(PWINUFS_EXT Ext, PSTORAGE_REQUEST_BLOCK Srb, const F2FS_VDISK *Disk, PCDB Cdb, BOOLEAN Is10)
{
    uint8_t buf[32];
    uint8_t pageCode = Cdb->AsByte[2] & 0x3FU;
    uint8_t devSpec = Disk->Writable ? 0x00U : 0x80U; /* bit 7 = WP */
    ULONG pos = Is10 ? 8U : 4U;

    RtlZeroMemory(buf, sizeof(buf));
    if (pageCode == 0x08U || pageCode == 0x3FU) {
        /* Caching Mode Page (0x08), 20 bytes total */
        buf[pos + 0] = 0x08;
        buf[pos + 1] = 18;
        buf[pos + 2] = 0x00; /* WCE=0, RCD=0 */
        pos += 20U;
    }

    if (Is10) {
        uint16_t modeLen = (uint16_t)(pos - 2U);
        buf[0] = (uint8_t)(modeLen >> 8);
        buf[1] = (uint8_t)(modeLen);
        buf[3] = devSpec;
    } else {
        buf[0] = (uint8_t)(pos - 1U);
        buf[2] = devSpec;
    }

    VdiskCompleteData(Ext, Srb, buf, pos);
}

/* ============================ Chunked Async Read/Write Engine ============================ */

static VOID VdiskFinishChunkLocked(PWINUFS_EXT Ext, ULONG Slot, UCHAR SrbStatus, BOOLEAN SetWriteProtect)
{
    WINUFS_SLOT *st = &Ext->Slots[Slot];
    PSTORAGE_REQUEST_BLOCK srb = st->Srb;

    Ext->ActiveMask &= ~(1U << Slot);
    Ext->AllocatedMask &= ~(1U << Slot);
    st->InUse = FALSE;
    st->IsVdiskChunked = FALSE;
    st->VdiskChunkMode = VDISK_CHUNK_NONE;
    st->Srb = NULL;

    if (!srb) {
        return;
    }
    if (SetWriteProtect) {
        Ext->WriteBlockedCount++;
        VdiskSetSense(Ext, srb, 0x07, 0x27, 0x00);
        return;
    }
    if (SrbStatus == SRB_STATUS_SUCCESS) {
        SrbSetDataTransferLength(srb, st->VdiskDoneBytes);
        SrbSetScsiStatus(srb, SCSISTAT_GOOD);
        Ext->TotalCompleted++;
    }
    SrbSetSrbStatus(srb, SrbStatus);
    StorPortNotification(RequestComplete, Ext, srb);
}

/* Caller MUST hold InterruptLock (or be in DumpMode). */
static VOID VdiskAdvanceChunkLocked(PWINUFS_EXT Ext, ULONG Slot)
{
    WINUFS_SLOT *st = &Ext->Slots[Slot];
    const F2FS_VDISK *disk = &Ext->Vdisks[st->VdiskIndex];
    BOOLEAN isWrite = !st->IsDataIn;

    while (st->VdiskDoneBytes < st->VdiskTotalBytes) {
        uint32_t vblk = (uint32_t)(st->VdiskByteOff / 4096ULL);
        ULONG inBlk = (ULONG)(st->VdiskByteOff & 4095ULL);
        ULONG rem = st->VdiskTotalBytes - st->VdiskDoneBytes;
        ULONG take = 4096U - inBlk;
        if (take > rem) take = rem;

        const F2FS_VHDX_EXTENT *e = F2fsFindExtent(disk, vblk);
        if (!e) {
            VdiskFinishChunkLocked(Ext, Slot, SRB_STATUS_ERROR, FALSE);
            return;
        }

        if (e->Flags & F2FS_EXT_FLAG_SPARSE) {
            if (isWrite) {
                VdiskFinishChunkLocked(Ext, Slot, SRB_STATUS_ERROR, TRUE);
                return;
            }
            RtlZeroMemory(st->VdiskSysBuf + st->VdiskDoneBytes, take);
            st->VdiskByteOff += take;
            st->VdiskDoneBytes += take;
            continue;
        }

        uint32_t rel = vblk - e->VirtBlock4K;
        uint32_t physBlk = e->PhysBlock4K + rel;
        uint64_t dun = disk->Encrypted
                           ? (((uint64_t)disk->Ino << 32) | (uint64_t)(e->FileBlock4K + rel))
                           : (uint64_t)physBlk;
        WINUFS_UCD *ucd = &Ext->Ucds[Slot];

        ucd->Prdt[0].Address = WinUfsBouncePhys(Ext, Slot);
        ucd->Prdt[0].Reserved = 0;
        ucd->Prdt[0].Size = 4096U - 1U;
        st->VdiskCopyOff = inBlk;
        st->VdiskCopyLen = take;

        if (!isWrite) {
            st->VdiskChunkMode = VDISK_CHUNK_READ;
            WinUfsProgramCryptoReadUtrd(Ext, Slot, (uint64_t)physBlk, 1U, disk->KeySlot, dun, 1U);
        } else {
            /* Final unbypassable whitelist check before ANY write I/O. */
            if (!disk->Writable || !WinUfsIsRangeWritable(Ext, physBlk, 1U)) {
                VdiskFinishChunkLocked(Ext, Slot, SRB_STATUS_ERROR, TRUE);
                return;
            }
            if (inBlk == 0U && take == 4096U) {
                RtlCopyMemory(ucd->Bounce, st->VdiskSysBuf + st->VdiskDoneBytes, 4096U);
                st->VdiskChunkMode = VDISK_CHUNK_WRITE_FULL;
                WinUfsProgramCryptoWriteUtrd(Ext, Slot, (uint64_t)physBlk, 1U, disk->KeySlot, dun, 1U);
            } else {
                /* Sub-4KiB RMW: read existing 4 KiB block first, modify in completion, then write. */
                st->VdiskChunkMode = VDISK_CHUNK_WRITE_RMW_READ;
                st->VdiskRmwPhysBlk = physBlk;
                st->VdiskRmwDun = dun;
                WinUfsProgramCryptoReadUtrd(Ext, Slot, (uint64_t)physBlk, 1U, disk->KeySlot, dun, 1U);
            }
        }

        Ext->ActiveMask |= (1U << Slot);
        Ext->TotalSubmitted++;

        WinUfsDmaWmb();
        WinUfsWriteReg(Ext, UFS_REG_UTRL_DOORBELL, (1U << Slot));
        return;
    }

    VdiskFinishChunkLocked(Ext, Slot, SRB_STATUS_SUCCESS, FALSE);
}

VOID WinUfsVdiskOnChunkDoneLocked(PWINUFS_EXT Ext, ULONG Slot, BOOLEAN Ok)
{
    WINUFS_SLOT *st = &Ext->Slots[Slot];
    WINUFS_UCD *ucd = &Ext->Ucds[Slot];
    const F2FS_VDISK *disk = &Ext->Vdisks[st->VdiskIndex];

    Ext->ActiveMask &= ~(1U << Slot);

    if (!st->Srb || !Ok) {
        VdiskFinishChunkLocked(Ext, Slot, SRB_STATUS_ERROR, FALSE);
        return;
    }

    if (st->VdiskChunkMode == VDISK_CHUNK_READ) {
        RtlCopyMemory(st->VdiskSysBuf + st->VdiskDoneBytes, ucd->Bounce + st->VdiskCopyOff, st->VdiskCopyLen);
        st->VdiskByteOff += st->VdiskCopyLen;
        st->VdiskDoneBytes += st->VdiskCopyLen;
        VdiskAdvanceChunkLocked(Ext, Slot);
        return;
    }

    if (st->VdiskChunkMode == VDISK_CHUNK_WRITE_RMW_READ) {
        /* Re-verify whitelist before submitting the RMW write-back UTRD. */
        if (!disk->Writable || !WinUfsIsRangeWritable(Ext, st->VdiskRmwPhysBlk, 1U)) {
            VdiskFinishChunkLocked(Ext, Slot, SRB_STATUS_ERROR, TRUE);
            return;
        }
        RtlCopyMemory(ucd->Bounce + st->VdiskCopyOff, st->VdiskSysBuf + st->VdiskDoneBytes, st->VdiskCopyLen);
        ucd->Prdt[0].Address = WinUfsBouncePhys(Ext, Slot);
        ucd->Prdt[0].Reserved = 0;
        ucd->Prdt[0].Size = 4096U - 1U;
        st->VdiskChunkMode = VDISK_CHUNK_WRITE_FULL;
        WinUfsProgramCryptoWriteUtrd(Ext, Slot, (uint64_t)st->VdiskRmwPhysBlk, 1U, disk->KeySlot, st->VdiskRmwDun, 1U);
        Ext->ActiveMask |= (1U << Slot);
        Ext->TotalSubmitted++;
        WinUfsDmaWmb();
        WinUfsWriteReg(Ext, UFS_REG_UTRL_DOORBELL, (1U << Slot));
        return;
    }

    /* VDISK_CHUNK_WRITE_FULL completed */
    st->VdiskByteOff += st->VdiskCopyLen;
    st->VdiskDoneBytes += st->VdiskCopyLen;
    VdiskAdvanceChunkLocked(Ext, Slot);
}

/* ============================ Virtual SCSI READ/WRITE Dispatch ============================ */

static BOOLEAN VdiskDecodeRwCdb(PCDB Cdb, UCHAR CdbLen, uint64_t *OutLba, uint32_t *OutSectors)
{
    switch (Cdb->AsByte[0]) {
    case SCSIOP_READ6:  /* 0x08 */
    case SCSIOP_WRITE6: /* 0x0A */
        if (CdbLen < 6) return FALSE;
        *OutLba = ((uint64_t)(Cdb->AsByte[1] & 0x1FU) << 16) |
                  ((uint64_t)Cdb->AsByte[2] << 8) |
                  (uint64_t)Cdb->AsByte[3];
        *OutSectors = Cdb->AsByte[4] ? (uint32_t)Cdb->AsByte[4] : 256U;
        return TRUE;
    case SCSIOP_READ:         /* 0x28 */
    case SCSIOP_WRITE:        /* 0x2A */
    case SCSIOP_WRITE_VERIFY: /* 0x2E */
        if (CdbLen < 10) return FALSE;
        *OutLba = UfsReadBe32(&Cdb->AsByte[2]);
        *OutSectors = UfsReadBe16(&Cdb->AsByte[7]);
        return TRUE;
    case SCSIOP_READ12:  /* 0xA8 */
    case SCSIOP_WRITE12: /* 0xAA */
        if (CdbLen < 12) return FALSE;
        *OutLba = UfsReadBe32(&Cdb->AsByte[2]);
        *OutSectors = UfsReadBe32(&Cdb->AsByte[6]);
        return TRUE;
    case SCSIOP_READ16:         /* 0x88 */
    case SCSIOP_WRITE16:        /* 0x8A */
    case SCSIOP_WRITE_VERIFY16: /* 0x8E */
        if (CdbLen < 16) return FALSE;
        *OutLba = ((uint64_t)UfsReadBe32(&Cdb->AsByte[2]) << 32) | UfsReadBe32(&Cdb->AsByte[6]);
        *OutSectors = UfsReadBe32(&Cdb->AsByte[10]);
        return TRUE;
    default:
        return FALSE;
    }
}

static BOOLEAN VdiskHandleRw(
    PWINUFS_EXT Ext,
    PSTORAGE_REQUEST_BLOCK Srb,
    PWINUFS_SRB_EXT SrbExt,
    UCHAR Lun,
    PCDB Cdb,
    UCHAR CdbLen,
    BOOLEAN IsWrite)
{
    const F2FS_VDISK *disk = &Ext->Vdisks[Lun];
    uint64_t lba = 0;
    uint32_t sectors = 0;
    uint64_t byteOff;
    uint64_t byteLen64;
    ULONG xferLen;
    ULONG totalBytes;
    STOR_LOCK_HANDLE lockHandle;
    BOOLEAN locked = FALSE;
    ULONG slot;

    if (IsWrite && !disk->Writable) {
        Ext->WriteBlockedCount++;
        VdiskSetSense(Ext, Srb, 0x07, 0x27, 0x00);
        return TRUE;
    }

    if (!VdiskDecodeRwCdb(Cdb, CdbLen, &lba, &sectors)) {
        VdiskSetSense(Ext, Srb, 0x05, 0x24, 0x00);
        return TRUE;
    }

    if (sectors == 0U) {
        SrbSetDataTransferLength(Srb, 0);
        SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, Ext, Srb);
        return TRUE;
    }

    byteOff = lba * (uint64_t)disk->LogicalSectorSize;
    byteLen64 = (uint64_t)sectors * (uint64_t)disk->LogicalSectorSize;
    xferLen = SrbGetDataTransferLength(Srb);

    if (byteOff >= disk->VirtualSizeBytes || byteLen64 > disk->VirtualSizeBytes - byteOff) {
        VdiskSetSense(Ext, Srb, 0x05, 0x21, 0x00); /* ILLEGAL REQUEST / LBA OUT OF RANGE */
        return TRUE;
    }
    if (byteLen64 > xferLen) {
        byteLen64 = xferLen;
    }
    totalBytes = (ULONG)byteLen64;
    if (totalBytes == 0U) {
        SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, Ext, Srb);
        return TRUE;
    }

    /* Fast path: 4 KiB aligned, single contiguous non-sparse extent -> zero-copy async ICE DMA! */
    if ((byteOff & 4095ULL) == 0ULL && (totalBytes & 4095U) == 0U) {
        uint32_t vblk = (uint32_t)(byteOff / 4096ULL);
        uint32_t vcnt = totalBytes / 4096U;
        const F2FS_VHDX_EXTENT *e = F2fsFindExtent(disk, vblk);

        if (e && !(e->Flags & F2FS_EXT_FLAG_SPARSE) &&
            (vblk - e->VirtBlock4K) + vcnt <= e->BlockCount4K) {
            uint32_t rel = vblk - e->VirtBlock4K;
            uint32_t physBlk = e->PhysBlock4K + rel;

            /* Unbypassable final whitelist check on the exact physical 4 KiB range. */
            if (IsWrite && !WinUfsIsRangeWritable(Ext, physBlk, vcnt)) {
                Ext->WriteBlockedCount++;
                VdiskSetSense(Ext, Srb, 0x07, 0x27, 0x00);
                return TRUE;
            }

            PSTOR_SCATTER_GATHER_LIST sg = SrbExt ? SrbExt->SgList : NULL;
            if (!sg) {
                sg = StorPortGetScatterGatherList(Ext, (PSCSI_REQUEST_BLOCK)Srb);
                if (SrbExt) SrbExt->SgList = sg;
            }
            if (sg && sg->NumberOfElements > 0U) {
                BOOLEAN sgAligned = TRUE;
                for (ULONG i = 0; i < sg->NumberOfElements; i++) {
                    if (((uint64_t)sg->List[i].PhysicalAddress.QuadPart & 3ULL) != 0ULL ||
                        (sg->List[i].Length & 3U) != 0U) {
                        sgAligned = FALSE;
                        break;
                    }
                }
                if (sgAligned) {
                    if (!Ext->DumpMode) {
                        StorPortAcquireSpinLock(Ext, InterruptLock, NULL, &lockHandle);
                        locked = TRUE;
                    }
                    if (Ext->Stopped || !Ext->HwInitialized || !WinUfsAllocSlotLocked(Ext, &slot)) {
                        if (locked) StorPortReleaseSpinLock(Ext, &lockHandle);
                        SrbSetSrbStatus(Srb, SRB_STATUS_BUSY);
                        StorPortNotification(RequestComplete, Ext, Srb);
                        return TRUE;
                    }
                    Ext->AllocatedMask |= (1U << slot);
                    Ext->Slots[slot].InUse = TRUE;
                    Ext->Slots[slot].Srb = NULL;
                    if (locked) {
                        StorPortReleaseSpinLock(Ext, &lockHandle);
                        locked = FALSE;
                    }

                    ULONG prdtCount = WinUfsBuildDirectSgPrdt(Ext, slot, sg, totalBytes);
                    if (prdtCount != (ULONG)-1 && prdtCount > 0U) {
                        uint64_t dun = disk->Encrypted
                                           ? (((uint64_t)disk->Ino << 32) | (uint64_t)(e->FileBlock4K + rel))
                                           : (uint64_t)physBlk;
                        if (IsWrite) {
                            WinUfsProgramCryptoWriteUtrd(Ext, slot, (uint64_t)physBlk, vcnt, disk->KeySlot, dun, prdtCount);
                        } else {
                            WinUfsProgramCryptoReadUtrd(Ext, slot, (uint64_t)physBlk, vcnt, disk->KeySlot, dun, prdtCount);
                        }

                        if (!Ext->DumpMode) {
                            StorPortAcquireSpinLock(Ext, InterruptLock, NULL, &lockHandle);
                            locked = TRUE;
                        }
                        Ext->Slots[slot].Srb = Srb;
                        Ext->Slots[slot].UserBuffer = NULL;
                        Ext->Slots[slot].ExpectedLength = totalBytes;
                        Ext->Slots[slot].UsingBounce = FALSE;
                        Ext->Slots[slot].IsDataIn = !IsWrite;
                        Ext->Slots[slot].IsIoctlCryptoRead = FALSE;
                        Ext->Slots[slot].IsVdiskChunked = FALSE;
                        Ext->Slots[slot].VdiskChunkMode = VDISK_CHUNK_NONE;
                        Ext->ActiveMask |= (1U << slot);
                        Ext->TotalSubmitted++;

                        WinUfsDmaWmb();
                        WinUfsWriteReg(Ext, UFS_REG_UTRL_DOORBELL, (1U << slot));
                        if (locked) StorPortReleaseSpinLock(Ext, &lockHandle);

                        if (Ext->DumpMode) {
                            if (WinUfsPollSingleSlot(Ext, slot, 5000)) {
                                WinUfsCompleteSlot(Ext, slot);
                            } else {
                                WinUfsWriteReg(Ext, UFS_REG_UTRL_CLEAR, ~(1U << slot));
                                Ext->ActiveMask &= ~(1U << slot);
                                Ext->AllocatedMask &= ~(1U << slot);
                                Ext->Slots[slot].InUse = FALSE;
                                Ext->Slots[slot].Srb = NULL;
                                SrbSetSrbStatus(Srb, SRB_STATUS_TIMEOUT);
                                StorPortNotification(RequestComplete, Ext, Srb);
                            }
                        }
                        return TRUE;
                    }

                    /* PRDT overflow fallback: release slot and fall through to chunked path */
                    if (!Ext->DumpMode) {
                        StorPortAcquireSpinLock(Ext, InterruptLock, NULL, &lockHandle);
                        locked = TRUE;
                    }
                    Ext->AllocatedMask &= ~(1U << slot);
                    Ext->Slots[slot].InUse = FALSE;
                    if (locked) {
                        StorPortReleaseSpinLock(Ext, &lockHandle);
                        locked = FALSE;
                    }
                }
            }
        }
    }

    /* Fallback chunked async path: handles 512B unaligned RMW, multi-extent, and sparse holes. */
    PVOID sysBuf = NULL;
    if (StorPortGetSystemAddress(Ext, (PSCSI_REQUEST_BLOCK)Srb, &sysBuf) != STOR_STATUS_SUCCESS || !sysBuf) {
        SrbSetSrbStatus(Srb, SRB_STATUS_ERROR);
        StorPortNotification(RequestComplete, Ext, Srb);
        return TRUE;
    }

    if (!Ext->DumpMode) {
        StorPortAcquireSpinLock(Ext, InterruptLock, NULL, &lockHandle);
        locked = TRUE;
    }
    if (Ext->Stopped || !Ext->HwInitialized || !WinUfsAllocSlotLocked(Ext, &slot)) {
        if (locked) StorPortReleaseSpinLock(Ext, &lockHandle);
        SrbSetSrbStatus(Srb, SRB_STATUS_BUSY);
        StorPortNotification(RequestComplete, Ext, Srb);
        return TRUE;
    }

    Ext->AllocatedMask |= (1U << slot);
    RtlZeroMemory(&Ext->Slots[slot], sizeof(Ext->Slots[slot]));
    Ext->Slots[slot].InUse = TRUE;
    Ext->Slots[slot].Srb = Srb;
    Ext->Slots[slot].IsDataIn = !IsWrite;
    Ext->Slots[slot].IsVdiskChunked = TRUE;
    Ext->Slots[slot].VdiskIndex = Lun;
    Ext->Slots[slot].VdiskByteOff = byteOff;
    Ext->Slots[slot].VdiskTotalBytes = totalBytes;
    Ext->Slots[slot].VdiskDoneBytes = 0;
    Ext->Slots[slot].VdiskSysBuf = (uint8_t *)sysBuf;

    VdiskAdvanceChunkLocked(Ext, slot);
    if (locked) {
        StorPortReleaseSpinLock(Ext, &lockHandle);
    }

    if (Ext->DumpMode) {
        while (Ext->Slots[slot].InUse) {
            if (WinUfsPollSingleSlot(Ext, slot, 5000)) {
                WinUfsCompleteSlot(Ext, slot);
            } else {
                WinUfsWriteReg(Ext, UFS_REG_UTRL_CLEAR, ~(1U << slot));
                WinUfsVdiskOnChunkDoneLocked(Ext, slot, FALSE);
                break;
            }
        }
    }
    return TRUE;
}

/* ============================ Bus 1 Entry Point ============================ */

BOOLEAN WinUfsSubmitVdiskSrb(
    PWINUFS_EXT Ext,
    PSTORAGE_REQUEST_BLOCK Srb,
    PWINUFS_SRB_EXT SrbExt,
    UCHAR TargetId,
    UCHAR Lun)
{
    UCHAR cdbLen = SrbGetCdbLength(Srb);
    PCDB cdb = SrbGetCdb(Srb);
    uint8_t op;

    if (TargetId != 0 || !cdb || cdbLen == 0 || cdbLen > 16) {
        SrbSetSrbStatus(Srb, SRB_STATUS_SELECTION_TIMEOUT);
        StorPortNotification(RequestComplete, Ext, Srb);
        return TRUE;
    }

    op = cdb->AsByte[0];

    if (Lun == 0 && op == SCSIOP_REPORT_LUNS) {
        VdiskHandleReportLuns(Ext, Srb);
        return TRUE;
    }

    if (Lun >= Ext->VdiskCount || !Ext->Vdisks[Lun].Present) {
        SrbSetSrbStatus(Srb, SRB_STATUS_SELECTION_TIMEOUT);
        StorPortNotification(RequestComplete, Ext, Srb);
        return TRUE;
    }

    const F2FS_VDISK *disk = &Ext->Vdisks[Lun];

    switch (op) {
    case SCSIOP_TEST_UNIT_READY:
    case SCSIOP_SYNCHRONIZE_CACHE:
    case SCSIOP_SYNCHRONIZE_CACHE16:
    case SCSIOP_START_STOP_UNIT:
    case SCSIOP_MEDIUM_REMOVAL:
    case SCSIOP_VERIFY:
    case SCSIOP_VERIFY16:
        SrbSetScsiStatus(Srb, SCSISTAT_GOOD);
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, Ext, Srb);
        return TRUE;

    case SCSIOP_INQUIRY:
        VdiskHandleInquiry(Ext, Srb, disk, cdb);
        return TRUE;

    case SCSIOP_READ_CAPACITY:
        VdiskHandleReadCapacity10(Ext, Srb, disk);
        return TRUE;

    case SCSIOP_READ_CAPACITY16: /* 0x9E SERVICE ACTION IN(16) */
        if ((cdb->AsByte[1] & 0x1FU) == 0x10U) {
            VdiskHandleReadCapacity16(Ext, Srb, disk);
        } else {
            VdiskSetSense(Ext, Srb, 0x05, 0x24, 0x00);
        }
        return TRUE;

    case SCSIOP_MODE_SENSE:
        VdiskHandleModeSense(Ext, Srb, disk, cdb, FALSE);
        return TRUE;

    case SCSIOP_MODE_SENSE10:
        VdiskHandleModeSense(Ext, Srb, disk, cdb, TRUE);
        return TRUE;

    case SCSIOP_READ6:
    case SCSIOP_READ:
    case SCSIOP_READ12:
    case SCSIOP_READ16:
        return VdiskHandleRw(Ext, Srb, SrbExt, Lun, cdb, cdbLen, FALSE);

    case SCSIOP_WRITE6:
    case SCSIOP_WRITE:
    case SCSIOP_WRITE12:
    case SCSIOP_WRITE16:
    case SCSIOP_WRITE_VERIFY:
    case SCSIOP_WRITE_VERIFY16:
        return VdiskHandleRw(Ext, Srb, SrbExt, Lun, cdb, cdbLen, TRUE);

    case SCSIOP_WRITE_SAME:
    case SCSIOP_WRITE_SAME16:
    case SCSIOP_UNMAP:
        /* Never allow UNMAP/WRITE_SAME on F2FS-backed VHDX blocks. */
        Ext->WriteBlockedCount++;
        VdiskSetSense(Ext, Srb, 0x07, 0x27, 0x00);
        return TRUE;

    default:
        VdiskSetSense(Ext, Srb, 0x05, 0x20, 0x00); /* ILLEGAL REQUEST / INVALID COMMAND */
        return TRUE;
    }
}

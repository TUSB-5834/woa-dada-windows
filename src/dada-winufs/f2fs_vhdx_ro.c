/* SPDX-License-Identifier: GPL-2.0-only */
/* Freestanding read-only F2FS + fscrypt v2 + VHDX v1.00 extent mapper. */

#include "f2fs_vhdx_ro.h"

/* ============================ F2FS constants ============================ */

#define F2FS_MAGIC                        0xF2F52010U
#define F2FS_BLOCKS_PER_SEG               512U
#define F2FS_SUPER_OFFSET                 1024U
#define F2FS_SUPER_SIZE                   3072U
#define F2FS_SUPER_CRC_OFFSET             3068U

#define F2FS_NAT_ENTRY_SIZE               9U
#define F2FS_NAT_ENTRY_PER_BLOCK          (F2FS_RO_BLOCK_SIZE / F2FS_NAT_ENTRY_SIZE)
#define F2FS_SUMMARY_SIZE                 7U
#define F2FS_SUM_FOOTER_SIZE              5U
#define F2FS_ENTRIES_IN_SUM               512U
#define F2FS_SUM_JOURNAL_SIZE             (F2FS_RO_BLOCK_SIZE - F2FS_SUM_FOOTER_SIZE - F2FS_ENTRIES_IN_SUM * F2FS_SUMMARY_SIZE)
#define F2FS_NAT_JOURNAL_ENTRY_SIZE       13U

#define F2FS_CP_MIN_CHECKSUM              192U
#define F2FS_CP_CHECKSUM                  (F2FS_RO_BLOCK_SIZE - 4U)
#define F2FS_CP_UMOUNT                    0x00000001U
#define F2FS_CP_COMPACT_SUM               0x00000004U
#define F2FS_CP_FASTBOOT                  0x00000020U
#define F2FS_CP_LARGE_NAT_BITMAP          0x00000400U

#define F2FS_FEATURE_ENCRYPT              0x00000001U
#define F2FS_FEATURE_EXTRA_ATTR           0x00000008U
#define F2FS_FEATURE_FLEXIBLE_INLINE_XATTR 0x00000040U
#define F2FS_FEATURE_SB_CHKSUM            0x00000800U

#define F2FS_INLINE_XATTR                 0x01U
#define F2FS_INLINE_DATA                  0x02U
#define F2FS_INLINE_DENTRY                0x04U
#define F2FS_EXTRA_ATTR                   0x20U
#define F2FS_PIN_FILE                     0x40U
#define F2FS_COMPR_FL                     0x00000004U

#define F2FS_XATTR_MAGIC                  0xF2F52011U
#define F2FS_XATTR_INDEX_ENCRYPTION       9U

#define F2FS_NULL_ADDR                    0x00000000U
#define F2FS_NEW_ADDR                     0xFFFFFFFFU
#define F2FS_COMPRESS_ADDR                0xFFFFFFFEU

#define F2FS_INODE_ADDR_OFFSET            360U
#define F2FS_INODE_NID_OFFSET             4052U
#define F2FS_NODE_FOOTER_OFFSET           4072U
#define F2FS_DEF_ADDRS_PER_INODE          923U
#define F2FS_ADDRS_PER_BLOCK              1018U
#define F2FS_DEFAULT_INLINE_XATTR_ADDRS   50U

#define F2FS_DENTRY_BITMAP_SIZE           27U
#define F2FS_DENTRY_RESERVED_SIZE         3U
#define F2FS_DENTRY_SIZE                  11U
#define F2FS_DENTRY_PER_BLOCK             214U
#define F2FS_SLOT_SIZE                    8U
#define F2FS_NAME_MAX                     255U

#define F2FS_S_IFMT                       0xF000U
#define F2FS_S_IFDIR                      0x4000U
#define F2FS_S_IFREG                      0x8000U

/* ============================ VHDX constants ============================ */

#define VHDX_HEADER_SIZE                  4096U
#define VHDX_HEADER1_OFF                  0x10000ULL
#define VHDX_HEADER2_OFF                  0x20000ULL
#define VHDX_REGION_SIZE                  65536U
#define VHDX_REGION1_OFF                  0x30000ULL
#define VHDX_REGION2_OFF                  0x40000ULL
#define VHDX_META_TABLE_SIZE              65536U
#define VHDX_MIN_DATA_OFF                 (1ULL << 20)
#define VHDX_MAX_DISK_SIZE                (64ULL << 40)
#define VHDX_MIN_BLOCK_SIZE               (1U << 20)
#define VHDX_MAX_BLOCK_SIZE               (256U << 20)
#define VHDX_MAX_REGIONS                  2047U
#define VHDX_MAX_META_ITEMS               2047U

#define VHDX_BAT_STATE_MASK               7ULL
#define VHDX_BAT_RESERVED_MASK            (0x1FFFFULL << 3)
#define VHDX_BAT_NOT_PRESENT              0U
#define VHDX_BAT_UNDEFINED                1U
#define VHDX_BAT_ZERO                     2U
#define VHDX_BAT_UNMAPPED                 3U
#define VHDX_BAT_FULLY_PRESENT            6U

static const uint8_t GuidBat[16] = {
    0x66,0x77,0xc2,0x2d,0x23,0xf6,0x00,0x42,0x9d,0x64,0x11,0x5e,0x9b,0xfd,0x4a,0x08
};
static const uint8_t GuidMetadata[16] = {
    0x06,0xa2,0x7c,0x8b,0x90,0x47,0x9a,0x4b,0xb8,0xfe,0x57,0x5f,0x05,0x0f,0x88,0x6e
};
static const uint8_t GuidFileParams[16] = {
    0x37,0x67,0xa1,0xca,0x36,0xfa,0x43,0x4d,0xb3,0xb6,0x33,0xf0,0xaa,0x44,0xe7,0x6b
};
static const uint8_t GuidDiskSize[16] = {
    0x24,0x42,0xa5,0x2f,0x1b,0xcd,0x76,0x48,0xb2,0x11,0x5d,0xbe,0xd8,0x3b,0xf4,0xb8
};
static const uint8_t GuidLogicalSector[16] = {
    0x1d,0xbf,0x41,0x81,0x6f,0xa9,0x09,0x47,0xba,0x47,0xf2,0x33,0xa8,0xfa,0xab,0x5f
};
static const uint8_t GuidParentLocator[16] = {
    0x2d,0x5f,0xd3,0xa8,0x0b,0xb3,0x4d,0x45,0xab,0xf7,0xd3,0xd8,0x48,0x34,0xab,0x0c
};
static const uint8_t GuidVirtualDiskId[16] = {
    0xab,0x12,0xca,0xbe,0xe6,0xb2,0x23,0x45,0x93,0xef,0xc3,0x09,0xe0,0x00,0xc7,0x46
};
static const uint8_t GuidPhysicalSector[16] = {
    0xc7,0x48,0xa3,0xcd,0x5d,0x44,0x71,0x44,0x9c,0xc9,0xe9,0x88,0x52,0x51,0xc5,0x56
};

/* ============================ Freestanding utils ============================ */

static void RoZero(void *Ptr, size_t Len)
{
    uint8_t *p = (uint8_t *)Ptr;
    while (Len--) *p++ = 0;
}

static void RoCopy(void *Dst, const void *Src, size_t Len)
{
    uint8_t *d = (uint8_t *)Dst;
    const uint8_t *s = (const uint8_t *)Src;
    while (Len--) *d++ = *s++;
}

static bool RoEq(const void *A, const void *B, size_t Len)
{
    const uint8_t *a = (const uint8_t *)A;
    const uint8_t *b = (const uint8_t *)B;
    for (size_t i = 0; i < Len; i++) {
        if (a[i] != b[i]) return false;
    }
    return true;
}

static uint16_t Le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t Le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint64_t Le64(const uint8_t *p)
{
    return (uint64_t)Le32(p) | ((uint64_t)Le32(p + 4) << 32);
}

static char AsciiLower(char c)
{
    return (c >= 'A' && c <= 'Z') ? (char)(c + ('a' - 'A')) : c;
}

static bool StrEqIgnoreCase(const char *A, const char *B)
{
    while (*A && *B) {
        if (AsciiLower(*A) != AsciiLower(*B)) return false;
        A++;
        B++;
    }
    return *A == '\0' && *B == '\0';
}

static bool EndsWithVhdx(const char *Name, size_t Len)
{
    if (Len < 6U) return false; /* at least "a.vhdx" */
    return Name[Len - 5U] == '.' &&
           AsciiLower(Name[Len - 4U]) == 'v' &&
           AsciiLower(Name[Len - 3U]) == 'h' &&
           AsciiLower(Name[Len - 2U]) == 'd' &&
           AsciiLower(Name[Len - 1U]) == 'x';
}

static uint32_t F2fsCrc32(uint32_t Seed, const uint8_t *Data, size_t Len)
{
    uint32_t crc = Seed;
    for (size_t i = 0; i < Len; i++) {
        crc ^= Data[i];
        for (unsigned b = 0; b < 8U; b++) {
            crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
        }
    }
    return crc;
}

static uint32_t Crc32cUpdate(uint32_t Crc, const uint8_t *Data, size_t Len)
{
    for (size_t i = 0; i < Len; i++) {
        Crc ^= Data[i];
        for (unsigned b = 0; b < 8U; b++) {
            Crc = (Crc >> 1) ^ ((Crc & 1U) ? 0x82F63B78U : 0U);
        }
    }
    return Crc;
}

static bool F2fsTestBitMsb(uint32_t Bit, const uint8_t *Bitmap)
{
    return (Bitmap[Bit >> 3] & (uint8_t)(0x80U >> (Bit & 7U))) != 0U;
}

/* ============================ Internal state ============================ */

typedef struct _F2FS_NAT_JOURNAL_ITEM {
    uint32_t Nid;
    uint32_t Ino;
    uint32_t Block;
} F2FS_NAT_JOURNAL_ITEM;

typedef struct _F2FS_VOL {
    const F2FS_SCAN_CONFIG *Cfg;
    F2FS_SCAN_DIAG         *Diag;

    uint32_t Feature;
    uint32_t RootIno;
    uint32_t SegmentCountSit;
    uint32_t SegmentCountNat;
    uint32_t SegmentCountMain;
    uint32_t CpBlkaddr;
    uint32_t SitBlkaddr;
    uint32_t NatBlkaddr;
    uint32_t MainBlkaddr;
    uint32_t CpPayload;
    uint32_t NatBlocks;
    uint32_t MaxNid;
    uint64_t BlockCount;
    uint8_t  Uuid[16];

    uint8_t *CpBuf;
    size_t   CpSize;
    uint32_t CpStart;
    uint32_t CpFlags;
    uint32_t CpPackTotal;
    uint32_t CpPackStart;
    const uint8_t *NatBitmap;
    uint32_t NatBitmapSize;

    F2FS_NAT_JOURNAL_ITEM *NatJournal;
    uint32_t NatJournalCount;

    /* 1-block NAT cache */
    uint64_t NatCacheAddr;
    uint8_t *NatCacheBuf;

    /* Scratch block buffers (avoid kernel stack bloat) */
    uint8_t *ScratchA;
    uint8_t *ScratchB;
    uint8_t *ScratchC;

    /* 3-level indirect node cache for active file */
    uint32_t NodeCacheNid[3];
    uint8_t *NodeCacheBuf[3];
} F2FS_VOL;

typedef struct _F2FS_INODE_INFO {
    uint32_t Ino;
    uint16_t Mode;
    uint8_t  Advise;
    uint8_t  InlineFlags;
    uint32_t Flags;
    uint64_t Size;
    uint32_t XattrNid;
    uint32_t ExtraBytes;
    uint32_t InlineXattrWords;
    uint32_t DirectAddrs;
    bool     Pinned;
    bool     Compressed;
    bool     Encrypted;
    bool     HasCryptCtx;
    FSCRYPT_CONTEXT_V2 CryptCtx;
    uint8_t  KeySlot;
    int32_t  KeyIndex;
    uint8_t *Raw; /* 4096 bytes */
} F2FS_INODE_INFO;

static void *VolAlloc(F2FS_VOL *Vol, size_t Bytes)
{
    void *p = Vol->Cfg->Alloc(Vol->Cfg->IoCtx, Bytes);
    if (p) RoZero(p, Bytes);
    return p;
}

static void VolFree(F2FS_VOL *Vol, void *Ptr)
{
    if (Ptr) Vol->Cfg->Free(Vol->Cfg->IoCtx, Ptr);
}

static bool VolReadMetaBlock(F2FS_VOL *Vol, uint64_t Block4K, uint8_t Out[F2FS_RO_BLOCK_SIZE])
{
    if (Block4K >= Vol->Cfg->UserdataBlocks4K) {
        return false;
    }
    return Vol->Cfg->ReadBlock(Vol->Cfg->IoCtx, Block4K, Vol->Cfg->MetadataKeySlot, Block4K, Out);
}

static void VolResetNodeCache(F2FS_VOL *Vol)
{
    Vol->NodeCacheNid[0] = 0;
    Vol->NodeCacheNid[1] = 0;
    Vol->NodeCacheNid[2] = 0;
}

/* ============================ Superblock & Checkpoint ============================ */

static bool F2fsParseSuper(F2FS_VOL *Vol)
{
    uint32_t sbBlock;
    for (sbBlock = 0; sbBlock <= 1U; sbBlock++) {
        if (!VolReadMetaBlock(Vol, sbBlock, Vol->ScratchA)) {
            continue;
        }
        const uint8_t *raw = Vol->ScratchA + F2FS_SUPER_OFFSET;
        if (Le32(raw) != F2FS_MAGIC) continue;
        if (Le32(raw + 16) != 12U || Le32(raw + 20) != 9U) continue;

        uint32_t feature = Le32(raw + 2180);
        if (feature & F2FS_FEATURE_SB_CHKSUM) {
            uint32_t crcOff = Le32(raw + 32);
            if (crcOff != F2FS_SUPER_CRC_OFFSET) continue;
            if (Le32(raw + crcOff) != F2fsCrc32(F2FS_MAGIC, raw, crcOff)) continue;
        }

        Vol->Feature = feature;
        Vol->BlockCount = Le64(raw + 36);
        Vol->SegmentCountSit = Le32(raw + 56);
        Vol->SegmentCountNat = Le32(raw + 60);
        Vol->SegmentCountMain = Le32(raw + 68);
        Vol->CpBlkaddr = Le32(raw + 76);
        Vol->SitBlkaddr = Le32(raw + 80);
        Vol->NatBlkaddr = Le32(raw + 84);
        Vol->MainBlkaddr = Le32(raw + 92);
        Vol->RootIno = Le32(raw + 96);
        Vol->CpPayload = Le32(raw + 1664);
        RoCopy(Vol->Uuid, raw + 108, 16U);

        if (!Vol->RootIno || !Vol->SegmentCountNat || (Vol->SegmentCountNat & 1U) ||
            !Vol->SegmentCountMain || Vol->BlockCount > Vol->Cfg->UserdataBlocks4K) {
            continue;
        }
        Vol->NatBlocks = (Vol->SegmentCountNat / 2U) * F2FS_BLOCKS_PER_SEG;
        uint64_t maxNid = (uint64_t)Vol->NatBlocks * F2FS_NAT_ENTRY_PER_BLOCK;
        Vol->MaxNid = (maxNid > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : (uint32_t)maxNid;
        if (Vol->RootIno >= Vol->MaxNid) continue;

        Vol->Diag->SuperOk = 1U;
        Vol->Diag->RootIno = Vol->RootIno;
        Vol->Diag->Feature = Vol->Feature;
        return true;
    }
    Vol->Diag->LastError = -1;
    return false;
}

static bool F2fsVerifyCpCrc(const uint8_t Block[F2FS_RO_BLOCK_SIZE])
{
    uint32_t off = Le32(Block + 164);
    uint32_t crc;
    if (off < F2FS_CP_MIN_CHECKSUM || off > F2FS_CP_CHECKSUM) return false;
    crc = F2fsCrc32(F2FS_MAGIC, Block, off);
    if (off < F2FS_CP_CHECKSUM) {
        uint32_t next = off + 4U;
        crc = F2fsCrc32(crc, Block + next, F2FS_RO_BLOCK_SIZE - next);
    }
    return Le32(Block + off) == crc;
}

static bool F2fsCheckCpCopy(F2FS_VOL *Vol, uint32_t StartBlk, uint64_t *OutVer)
{
    if (!VolReadMetaBlock(Vol, StartBlk, Vol->ScratchA)) return false;
    if (!F2fsVerifyCpCrc(Vol->ScratchA)) return false;

    uint32_t total = Le32(Vol->ScratchA + 136);
    uint32_t startSum = Le32(Vol->ScratchA + 140);
    if (total <= 2U || total > F2FS_BLOCKS_PER_SEG ||
        Vol->CpPayload >= total - 2U ||
        startSum < Vol->CpPayload + 1U || startSum >= total - 1U) {
        return false;
    }
    uint64_t lastBlk = (uint64_t)StartBlk + total - 1U;
    if (lastBlk >= Vol->BlockCount) return false;
    if (!VolReadMetaBlock(Vol, lastBlk, Vol->ScratchB)) return false;
    if (!F2fsVerifyCpCrc(Vol->ScratchB)) return false;
    if (Le64(Vol->ScratchA) != Le64(Vol->ScratchB)) return false;

    *OutVer = Le64(Vol->ScratchA);
    return true;
}

static bool F2fsParseNatJournal(F2FS_VOL *Vol, const uint8_t *Data, size_t Size)
{
    if (Size < 2U) return false;
    uint16_t count = Le16(Data);
    size_t maxItems = (Size - 2U) / F2FS_NAT_JOURNAL_ENTRY_SIZE;
    if (count > maxItems) return false;
    if (count == 0U) {
        Vol->NatJournalCount = 0;
        return true;
    }
    Vol->NatJournal = (F2FS_NAT_JOURNAL_ITEM *)VolAlloc(Vol, (size_t)count * sizeof(F2FS_NAT_JOURNAL_ITEM));
    if (!Vol->NatJournal) return false;
    for (uint16_t i = 0; i < count; i++) {
        const uint8_t *e = Data + 2U + (size_t)i * F2FS_NAT_JOURNAL_ENTRY_SIZE;
        Vol->NatJournal[i].Nid = Le32(e);
        Vol->NatJournal[i].Ino = Le32(e + 5);
        Vol->NatJournal[i].Block = Le32(e + 9);
    }
    Vol->NatJournalCount = count;
    Vol->Diag->NatJournalCount = count;
    return true;
}

static bool F2fsLoadCheckpoint(F2FS_VOL *Vol)
{
    uint64_t v1 = 0, v2 = 0;
    bool ok1 = F2fsCheckCpCopy(Vol, Vol->CpBlkaddr, &v1);
    bool ok2 = F2fsCheckCpCopy(Vol, Vol->CpBlkaddr + F2FS_BLOCKS_PER_SEG, &v2);
    uint32_t chosenStart;

    if (!ok1 && !ok2) {
        Vol->Diag->LastError = -2;
        return false;
    }
    if (ok1 && ok2) {
        chosenStart = ((int64_t)(v2 - v1) > 0) ? (Vol->CpBlkaddr + F2FS_BLOCKS_PER_SEG) : Vol->CpBlkaddr;
    } else {
        chosenStart = ok1 ? Vol->CpBlkaddr : (Vol->CpBlkaddr + F2FS_BLOCKS_PER_SEG);
    }

    if (Vol->CpPayload > 64U) {
        Vol->Diag->LastError = -3;
        return false;
    }
    Vol->CpSize = (size_t)(Vol->CpPayload + 1U) * F2FS_RO_BLOCK_SIZE;
    Vol->CpBuf = (uint8_t *)VolAlloc(Vol, Vol->CpSize);
    if (!Vol->CpBuf) {
        Vol->Diag->LastError = -4;
        return false;
    }
    for (uint32_t i = 0; i <= Vol->CpPayload; i++) {
        if (!VolReadMetaBlock(Vol, (uint64_t)chosenStart + i, Vol->CpBuf + (size_t)i * F2FS_RO_BLOCK_SIZE)) {
            Vol->Diag->LastError = -5;
            return false;
        }
    }

    Vol->CpStart = chosenStart;
    Vol->CpFlags = Le32(Vol->CpBuf + 132);
    Vol->CpPackTotal = Le32(Vol->CpBuf + 136);
    Vol->CpPackStart = Le32(Vol->CpBuf + 140);

    uint32_t sitSize = Le32(Vol->CpBuf + 156);
    uint32_t natSize = Le32(Vol->CpBuf + 160);
    uint32_t neededNat = Vol->NatBlocks / 8U;
    if (natSize == 0U || natSize != neededNat) {
        Vol->Diag->LastError = -6;
        return false;
    }

    const uint8_t *tmp = Vol->CpBuf + F2FS_CP_MIN_CHECKSUM;
    size_t remain = Vol->CpSize - F2FS_CP_MIN_CHECKSUM;
    if (Vol->CpFlags & F2FS_CP_LARGE_NAT_BITMAP) {
        if (Le32(Vol->CpBuf + 164) != F2FS_CP_MIN_CHECKSUM || remain < 4ULL + sitSize + natSize) {
            Vol->Diag->LastError = -7;
            return false;
        }
        Vol->NatBitmap = tmp + 4U;
    } else if (Vol->CpPayload != 0U) {
        if (F2FS_CP_CHECKSUM - F2FS_CP_MIN_CHECKSUM < natSize) {
            Vol->Diag->LastError = -8;
            return false;
        }
        Vol->NatBitmap = tmp;
    } else {
        if (F2FS_CP_CHECKSUM - F2FS_CP_MIN_CHECKSUM < (uint64_t)sitSize + natSize) {
            Vol->Diag->LastError = -9;
            return false;
        }
        Vol->NatBitmap = tmp + sitSize;
    }
    Vol->NatBitmapSize = natSize;

    /* Load NAT journal from compact summary or hot-data summary block. */
    if (Vol->CpFlags & F2FS_CP_COMPACT_SUM) {
        uint64_t sumBlk = (uint64_t)Vol->CpStart + Vol->CpPackStart;
        if (!VolReadMetaBlock(Vol, sumBlk, Vol->ScratchA) ||
            !F2fsParseNatJournal(Vol, Vol->ScratchA, F2FS_SUM_JOURNAL_SIZE)) {
            Vol->Diag->LastError = -10;
            return false;
        }
    } else {
        uint32_t base = (Vol->CpFlags & (F2FS_CP_UMOUNT | F2FS_CP_FASTBOOT)) ? 6U : 3U;
        if (Vol->CpPackTotal < base + 1U) {
            Vol->Diag->LastError = -11;
            return false;
        }
        uint32_t hot = Vol->CpStart + Vol->CpPackTotal - base - 1U;
        if (!VolReadMetaBlock(Vol, hot, Vol->ScratchA) ||
            !F2fsParseNatJournal(Vol, Vol->ScratchA + F2FS_ENTRIES_IN_SUM * F2FS_SUMMARY_SIZE, F2FS_SUM_JOURNAL_SIZE)) {
            Vol->Diag->LastError = -12;
            return false;
        }
    }

    Vol->Diag->CpOk = 1U;
    Vol->Diag->CpVersion = Le64(Vol->CpBuf);
    Vol->Diag->CpFlags = Vol->CpFlags;
    return true;
}

/* ============================ NAT & Node I/O ============================ */

static bool F2fsNatLookup(F2FS_VOL *Vol, uint32_t Nid, uint32_t *OutIno, uint32_t *OutBlk)
{
    if (Nid == 0U || Nid >= Vol->MaxNid) return false;

    for (uint32_t i = 0; i < Vol->NatJournalCount; i++) {
        if (Vol->NatJournal[i].Nid == Nid) {
            *OutIno = Vol->NatJournal[i].Ino;
            *OutBlk = Vol->NatJournal[i].Block;
            return true;
        }
    }

    uint32_t blkOff = Nid / F2FS_NAT_ENTRY_PER_BLOCK;
    if (blkOff >= Vol->NatBlocks) return false;

    uint64_t addr = (uint64_t)Vol->NatBlkaddr + ((uint64_t)blkOff << 1) - (blkOff & (F2FS_BLOCKS_PER_SEG - 1U));
    if (F2fsTestBitMsb(blkOff, Vol->NatBitmap)) {
        addr += F2FS_BLOCKS_PER_SEG;
    }

    if (Vol->NatCacheAddr != addr) {
        if (!VolReadMetaBlock(Vol, addr, Vol->NatCacheBuf)) {
            return false;
        }
        Vol->NatCacheAddr = addr;
    }

    size_t off = (size_t)(Nid % F2FS_NAT_ENTRY_PER_BLOCK) * F2FS_NAT_ENTRY_SIZE;
    *OutIno = Le32(Vol->NatCacheBuf + off + 1U);
    *OutBlk = Le32(Vol->NatCacheBuf + off + 5U);
    return true;
}

static bool F2fsReadNodeBlock(F2FS_VOL *Vol, uint32_t Nid, uint8_t Out[F2FS_RO_BLOCK_SIZE])
{
    uint32_t ino = 0, blk = 0;
    if (!F2fsNatLookup(Vol, Nid, &ino, &blk)) return false;
    if (blk == F2FS_NULL_ADDR || blk == F2FS_NEW_ADDR || blk == F2FS_COMPRESS_ADDR) return false;
    if (blk < Vol->MainBlkaddr || blk >= Vol->BlockCount) return false;
    if (!VolReadMetaBlock(Vol, blk, Out)) return false;
    if (Le32(Out + F2FS_NODE_FOOTER_OFFSET) != Nid) return false;
    if (Le32(Out + F2FS_NODE_FOOTER_OFFSET + 4U) != ino) return false;
    return true;
}

static bool F2fsExtractFscryptCtx(F2FS_VOL *Vol, const F2FS_INODE_INFO *Inode, FSCRYPT_CONTEXT_V2 *OutCtx)
{
    size_t inlineBytes = (size_t)Inode->InlineXattrWords * 4U;
    size_t totalBytes = inlineBytes + (Inode->XattrNid ? F2FS_NODE_FOOTER_OFFSET : 0U);
    if (totalBytes < 28U) return false;

    uint8_t *buf = (uint8_t *)VolAlloc(Vol, totalBytes);
    if (!buf) return false;

    if (inlineBytes > 0U) {
        RoCopy(buf, Inode->Raw + F2FS_INODE_NID_OFFSET - inlineBytes, inlineBytes);
    }
    if (Inode->XattrNid != 0U) {
        if (!F2fsReadNodeBlock(Vol, Inode->XattrNid, Vol->ScratchC) ||
            Le32(Vol->ScratchC + F2FS_NODE_FOOTER_OFFSET + 4U) != Inode->Ino) {
            VolFree(Vol, buf);
            return false;
        }
        RoCopy(buf + inlineBytes, Vol->ScratchC, F2FS_NODE_FOOTER_OFFSET);
    }

    bool found = false;
    if (Le32(buf) == F2FS_XATTR_MAGIC) {
        size_t off = 24U;
        while (off + 4U <= totalBytes) {
            if (Le32(buf + off) == 0U) break;
            uint8_t nameIdx = buf[off];
            uint8_t nameLen = buf[off + 1U];
            uint16_t valLen = Le16(buf + off + 2U);
            size_t recLen = 4U + nameLen + valLen;
            size_t padded = (recLen + 3U) & ~(size_t)3U;
            if (padded > totalBytes - off) break;
            if (nameIdx == F2FS_XATTR_INDEX_ENCRYPTION && nameLen == 1U && buf[off + 4U] == 'c') {
                found = FscryptDecodeContextV2(buf + off + 5U, valLen, OutCtx);
                break;
            }
            off += padded;
        }
    }

    VolFree(Vol, buf);
    return found;
}

static int32_t F2fsFindKeyByMasterId(F2FS_VOL *Vol, const uint8_t MasterKeyId[FSCRYPT_KEY_ID_SIZE])
{
    for (uint32_t i = 0; i < Vol->Cfg->KeyCount; i++) {
        if (RoEq(Vol->Cfg->Keys[i].KeyId, MasterKeyId, FSCRYPT_KEY_ID_SIZE)) {
            return (int32_t)i;
        }
    }
    return -1;
}

static bool F2fsLoadInode(F2FS_VOL *Vol, uint32_t Ino, uint8_t RawBuf[F2FS_RO_BLOCK_SIZE], F2FS_INODE_INFO *Out)
{
    RoZero(Out, sizeof(*Out));
    if (!F2fsReadNodeBlock(Vol, Ino, RawBuf)) return false;
    if (Le32(RawBuf + F2FS_NODE_FOOTER_OFFSET + 4U) != Ino) return false;

    Out->Ino = Ino;
    Out->Raw = RawBuf;
    Out->Mode = Le16(RawBuf);
    Out->Advise = RawBuf[2];
    Out->InlineFlags = RawBuf[3];
    Out->Size = Le64(RawBuf + 16);
    Out->XattrNid = Le32(RawBuf + 76);
    Out->Flags = Le32(RawBuf + 80);
    Out->Pinned = (Out->InlineFlags & F2FS_PIN_FILE) != 0U;
    Out->Compressed = (Out->Flags & F2FS_COMPR_FL) != 0U;
    Out->KeySlot = Vol->Cfg->MetadataKeySlot;
    Out->KeyIndex = -1;

    uint32_t extraWords = 0;
    if (Out->InlineFlags & F2FS_EXTRA_ATTR) {
        if (!(Vol->Feature & F2FS_FEATURE_EXTRA_ATTR)) return false;
        uint16_t eb = Le16(RawBuf + F2FS_INODE_ADDR_OFFSET);
        if (eb < 4U || eb > 36U || (eb & 3U)) return false;
        Out->ExtraBytes = eb;
        extraWords = eb / 4U;
    }

    uint32_t xattrWords = 0;
    if (Vol->Feature & F2FS_FEATURE_FLEXIBLE_INLINE_XATTR) {
        if (extraWords != 0U) {
            xattrWords = Le16(RawBuf + 362);
        }
    } else if (Out->InlineFlags & (F2FS_INLINE_XATTR | F2FS_INLINE_DENTRY)) {
        xattrWords = F2FS_DEFAULT_INLINE_XATTR_ADDRS;
    }
    if (extraWords + xattrWords >= F2FS_DEF_ADDRS_PER_INODE) return false;

    Out->InlineXattrWords = xattrWords;
    Out->DirectAddrs = F2FS_DEF_ADDRS_PER_INODE - extraWords - xattrWords;

    Out->HasCryptCtx = F2fsExtractFscryptCtx(Vol, Out, &Out->CryptCtx);
    Out->Encrypted = ((Out->Advise & 0x04U) != 0U) || Out->HasCryptCtx;
    if (Out->HasCryptCtx) {
        int32_t ki = F2fsFindKeyByMasterId(Vol, Out->CryptCtx.MasterKeyId);
        if (ki >= 0) {
            Out->KeyIndex = ki;
            Out->KeySlot = Vol->Cfg->Keys[ki].KeySlot;
        } else {
            Out->KeySlot = F2FS_RO_INVALID_SLOT;
        }
    }
    return true;
}

/* ============================ F2FS Block Mapping ============================ */

static bool F2fsReadCachedNode(F2FS_VOL *Vol, uint32_t Ino, uint32_t Nid, unsigned Level, const uint8_t **OutBuf)
{
    if (Nid == 0U) {
        *OutBuf = NULL;
        return true;
    }
    if (Vol->NodeCacheNid[Level] != Nid) {
        if (!F2fsReadNodeBlock(Vol, Nid, Vol->NodeCacheBuf[Level])) {
            Vol->NodeCacheNid[Level] = 0;
            return false;
        }
        if (Le32(Vol->NodeCacheBuf[Level] + F2FS_NODE_FOOTER_OFFSET + 4U) != Ino) {
            Vol->NodeCacheNid[Level] = 0;
            return false;
        }
        Vol->NodeCacheNid[Level] = Nid;
    }
    *OutBuf = Vol->NodeCacheBuf[Level];
    return true;
}

static bool F2fsMapBlock(F2FS_VOL *Vol, const F2FS_INODE_INFO *Inode, uint32_t Logical, uint32_t *OutBlk)
{
    uint64_t pos = Logical;
    const uint32_t apb = F2FS_ADDRS_PER_BLOCK;
    const uint8_t *nb = NULL;

    if (pos < Inode->DirectAddrs) {
        *OutBlk = Le32(Inode->Raw + F2FS_INODE_ADDR_OFFSET + Inode->ExtraBytes + (size_t)pos * 4U);
        return true;
    }
    pos -= Inode->DirectAddrs;

    /* i_nid[0], i_nid[1]: direct nodes */
    for (unsigned idx = 0; idx < 2U; idx++) {
        if (pos < apb) {
            uint32_t nid = Le32(Inode->Raw + F2FS_INODE_NID_OFFSET + idx * 4U);
            if (!F2fsReadCachedNode(Vol, Inode->Ino, nid, 0, &nb)) return false;
            *OutBlk = nb ? Le32(nb + (size_t)pos * 4U) : 0U;
            return true;
        }
        pos -= apb;
    }

    /* i_nid[2], i_nid[3]: indirect nodes */
    uint64_t indSpan = (uint64_t)apb * apb;
    for (unsigned idx = 2; idx < 4U; idx++) {
        if (pos < indSpan) {
            uint32_t nid = Le32(Inode->Raw + F2FS_INODE_NID_OFFSET + idx * 4U);
            if (!F2fsReadCachedNode(Vol, Inode->Ino, nid, 1, &nb)) return false;
            if (!nb) { *OutBlk = 0U; return true; }
            uint32_t dn = Le32(nb + (size_t)(pos / apb) * 4U);
            if (!F2fsReadCachedNode(Vol, Inode->Ino, dn, 0, &nb)) return false;
            *OutBlk = nb ? Le32(nb + (size_t)(pos % apb) * 4U) : 0U;
            return true;
        }
        pos -= indSpan;
    }

    /* i_nid[4]: double indirect node */
    uint64_t dindSpan = indSpan * apb;
    if (pos < dindSpan) {
        uint32_t nid = Le32(Inode->Raw + F2FS_INODE_NID_OFFSET + 4U * 4U);
        if (!F2fsReadCachedNode(Vol, Inode->Ino, nid, 2, &nb)) return false;
        if (!nb) { *OutBlk = 0U; return true; }
        uint32_t in = Le32(nb + (size_t)(pos / indSpan) * 4U);
        if (!F2fsReadCachedNode(Vol, Inode->Ino, in, 1, &nb)) return false;
        if (!nb) { *OutBlk = 0U; return true; }
        uint32_t dn = Le32(nb + (size_t)((pos / apb) % apb) * 4U);
        if (!F2fsReadCachedNode(Vol, Inode->Ino, dn, 0, &nb)) return false;
        *OutBlk = nb ? Le32(nb + (size_t)(pos % apb) * 4U) : 0U;
        return true;
    }

    return false;
}

static bool F2fsReadFileBytes(
    F2FS_VOL *Vol,
    const F2FS_INODE_INFO *Inode,
    uint64_t Offset,
    uint8_t *Out,
    size_t Len)
{
    if (Offset > Inode->Size || Len > Inode->Size - Offset) return false;
    while (Len > 0U) {
        uint64_t logical = Offset / F2FS_RO_BLOCK_SIZE;
        size_t inside = (size_t)(Offset % F2FS_RO_BLOCK_SIZE);
        size_t part = F2FS_RO_BLOCK_SIZE - inside;
        if (part > Len) part = Len;
        if (logical > 0xFFFFFFFFULL) return false;

        uint32_t phys = 0;
        if (!F2fsMapBlock(Vol, Inode, (uint32_t)logical, &phys)) return false;
        if (phys == F2FS_NULL_ADDR || phys == F2FS_NEW_ADDR) {
            RoZero(Out, part);
        } else {
            if (phys == F2FS_COMPRESS_ADDR || phys < Vol->MainBlkaddr || phys >= Vol->BlockCount) {
                return false;
            }
            uint64_t dun = Inode->Encrypted
                               ? (((uint64_t)Inode->Ino << 32) | logical)
                               : (uint64_t)phys;
            if (!Vol->Cfg->ReadBlock(Vol->Cfg->IoCtx, phys, Inode->KeySlot, dun, Vol->ScratchA)) {
                return false;
            }
            RoCopy(Out, Vol->ScratchA + inside, part);
        }
        Out += part;
        Offset += part;
        Len -= part;
    }
    return true;
}

/* ============================ VHDX v1.00 Parser ============================ */

static bool VhdxGuidIsZero(const uint8_t G[16])
{
    uint8_t acc = 0;
    for (unsigned i = 0; i < 16U; i++) acc |= G[i];
    return acc == 0U;
}

static bool VhdxCheckHeader(const uint8_t Raw[VHDX_HEADER_SIZE], uint64_t *SeqOut)
{
    static const uint8_t zeros[4] = { 0, 0, 0, 0 };
    if (!RoEq(Raw, "head", 4U)) return false;
    uint32_t stored = Le32(Raw + 4U);
    uint32_t crc = 0xFFFFFFFFU;
    crc = Crc32cUpdate(crc, Raw, 4U);
    crc = Crc32cUpdate(crc, zeros, 4U);
    crc = Crc32cUpdate(crc, Raw + 8U, VHDX_HEADER_SIZE - 8U);
    if (~crc != stored) return false;
    if (Le16(Raw + 64U) != 0U || Le16(Raw + 66U) != 1U) return false;
    *SeqOut = Le64(Raw + 8U);
    return true;
}

static bool VhdxParseRegionTable(
    F2FS_VOL *Vol,
    const F2FS_INODE_INFO *Inode,
    uint64_t TableOff,
    uint64_t *BatOff,
    uint32_t *BatLen,
    uint64_t *MetaOff,
    uint32_t *MetaLen)
{
    uint8_t *buf = (uint8_t *)VolAlloc(Vol, VHDX_REGION_SIZE);
    if (!buf) return false;

    bool ok = false;
    if (!F2fsReadFileBytes(Vol, Inode, TableOff, buf, VHDX_REGION_SIZE)) goto out;
    if (!RoEq(buf, "regi", 4U)) goto out;
    uint32_t stored = Le32(buf + 4U);
    RoZero(buf + 4U, 4U);
    if (~Crc32cUpdate(0xFFFFFFFFU, buf, VHDX_REGION_SIZE) != stored) goto out;

    uint32_t count = Le32(buf + 8U);
    if (count == 0U || count > VHDX_MAX_REGIONS) goto out;

    bool hasBat = false, hasMeta = false;
    for (uint32_t i = 0; i < count; i++) {
        const uint8_t *e = buf + 16U + (size_t)i * 32U;
        uint64_t roff = Le64(e + 16U);
        uint32_t rlen = Le32(e + 24U);
        uint32_t req = Le32(e + 28U);
        if (rlen == 0U || roff < VHDX_MIN_DATA_OFF ||
            (roff & ((1ULL << 20) - 1U)) != 0U || (rlen & ((1U << 20) - 1U)) != 0U ||
            roff > Inode->Size || rlen > Inode->Size - roff) {
            goto out;
        }
        if (RoEq(e, GuidBat, 16U)) {
            if (hasBat) goto out;
            *BatOff = roff;
            *BatLen = rlen;
            hasBat = true;
        } else if (RoEq(e, GuidMetadata, 16U)) {
            if (hasMeta) goto out;
            *MetaOff = roff;
            *MetaLen = rlen;
            hasMeta = true;
        } else if (req & 1U) {
            goto out;
        }
    }
    ok = hasBat && hasMeta;
out:
    VolFree(Vol, buf);
    return ok;
}

static bool VhdxPushExtent(
    F2FS_VOL *Vol,
    F2FS_VDISK *Disk,
    uint32_t VirtBlk,
    uint32_t Count,
    uint32_t PhysBlk,
    uint32_t FileBlk,
    uint32_t Flags)
{
    if (Count == 0U) return true;

    if (Disk->ExtentCount > 0U) {
        F2FS_VHDX_EXTENT *prev = &Disk->Extents[Disk->ExtentCount - 1U];
        if (prev->Flags == Flags &&
            prev->VirtBlock4K + prev->BlockCount4K == VirtBlk) {
            if (Flags & F2FS_EXT_FLAG_SPARSE) {
                prev->BlockCount4K += Count;
                return true;
            }
            if (prev->PhysBlock4K + prev->BlockCount4K == PhysBlk &&
                prev->FileBlock4K + prev->BlockCount4K == FileBlk) {
                prev->BlockCount4K += Count;
                return true;
            }
        }
    }

    if (Disk->ExtentCount >= F2FS_RO_MAX_EXTENTS) {
        return false;
    }
    if (Disk->ExtentCount == Disk->ExtentCap) {
        uint32_t newCap = Disk->ExtentCap ? (Disk->ExtentCap * 2U) : 64U;
        if (newCap > F2FS_RO_MAX_EXTENTS) newCap = F2FS_RO_MAX_EXTENTS;
        F2FS_VHDX_EXTENT *n = (F2FS_VHDX_EXTENT *)VolAlloc(Vol, (size_t)newCap * sizeof(F2FS_VHDX_EXTENT));
        if (!n) return false;
        if (Disk->Extents) {
            RoCopy(n, Disk->Extents, (size_t)Disk->ExtentCount * sizeof(F2FS_VHDX_EXTENT));
            VolFree(Vol, Disk->Extents);
        }
        Disk->Extents = n;
        Disk->ExtentCap = newCap;
    }

    F2FS_VHDX_EXTENT *e = &Disk->Extents[Disk->ExtentCount++];
    e->VirtBlock4K = VirtBlk;
    e->BlockCount4K = Count;
    e->PhysBlock4K = PhysBlk;
    e->FileBlock4K = FileBlk;
    e->Flags = Flags;
    return true;
}

static bool F2fsTryParseVhdx(
    F2FS_VOL *Vol,
    const F2FS_INODE_INFO *Inode,
    const char *FullPath,
    F2FS_VDISK *OutDisk)
{
    if (Inode->Size < VHDX_MIN_DATA_OFF || Inode->Compressed ||
        (Inode->InlineFlags & F2FS_INLINE_DATA)) {
        return false;
    }
    if (Inode->Encrypted) {
        if (!Inode->HasCryptCtx || Inode->KeySlot == F2FS_RO_INVALID_SLOT) return false;
        if (Inode->CryptCtx.ContentsMode != FSCRYPT_MODE_AES_256_XTS) return false;
        if (!(Inode->CryptCtx.Flags & FSCRYPT_POLICY_FLAG_IV_INO_LBLK_64)) return false;
    }

    VolResetNodeCache(Vol);

    uint8_t sig[8];
    if (!F2fsReadFileBytes(Vol, Inode, 0ULL, sig, 8U) || !RoEq(sig, "vhdxfile", 8U)) {
        return false;
    }

    uint8_t *h1 = (uint8_t *)VolAlloc(Vol, VHDX_HEADER_SIZE);
    uint8_t *h2 = (uint8_t *)VolAlloc(Vol, VHDX_HEADER_SIZE);
    if (!h1 || !h2) {
        VolFree(Vol, h1);
        VolFree(Vol, h2);
        return false;
    }
    bool r1 = F2fsReadFileBytes(Vol, Inode, VHDX_HEADER1_OFF, h1, VHDX_HEADER_SIZE);
    bool r2 = F2fsReadFileBytes(Vol, Inode, VHDX_HEADER2_OFF, h2, VHDX_HEADER_SIZE);
    uint64_t s1 = 0, s2 = 0;
    bool v1 = r1 && VhdxCheckHeader(h1, &s1);
    bool v2 = r2 && VhdxCheckHeader(h2, &s2);
    bool logActive = true;
    if (v1 || v2) {
        const uint8_t *hdr = (v1 && (!v2 || s1 >= s2)) ? h1 : h2;
        logActive = !VhdxGuidIsZero(hdr + 48U);
    }
    VolFree(Vol, h1);
    VolFree(Vol, h2);
    if ((!v1 && !v2) || logActive) {
        return false;
    }

    uint64_t batOff = 0, metaOff = 0;
    uint32_t batLen = 0, metaLen = 0;
    if (!VhdxParseRegionTable(Vol, Inode, VHDX_REGION1_OFF, &batOff, &batLen, &metaOff, &metaLen) &&
        !VhdxParseRegionTable(Vol, Inode, VHDX_REGION2_OFF, &batOff, &batLen, &metaOff, &metaLen)) {
        return false;
    }

    if (metaLen < VHDX_META_TABLE_SIZE) return false;
    uint8_t *metaHdr = (uint8_t *)VolAlloc(Vol, VHDX_META_TABLE_SIZE);
    if (!metaHdr) return false;

    uint32_t blockSize = 0, logicalSector = 0;
    uint64_t diskSize = 0;
    uint8_t vdiskId[16];
    RoZero(vdiskId, sizeof(vdiskId));
    bool haveParams = false, haveSize = false, haveSector = false;
    bool metaOk = false;

    if (!F2fsReadFileBytes(Vol, Inode, metaOff, metaHdr, VHDX_META_TABLE_SIZE)) goto meta_done;
    if (!RoEq(metaHdr, "metadata", 8U)) goto meta_done;
    uint16_t metaCount = Le16(metaHdr + 10U);
    if (metaCount == 0U || metaCount > VHDX_MAX_META_ITEMS) goto meta_done;

    for (uint16_t i = 0; i < metaCount; i++) {
        const uint8_t *e = metaHdr + 32U + (size_t)i * 32U;
        uint32_t ioff = Le32(e + 16U);
        uint32_t ilen = Le32(e + 20U);
        uint32_t flags = Le32(e + 24U);
        if (ilen > 0U && (ioff < VHDX_META_TABLE_SIZE || ioff > metaLen || ilen > metaLen - ioff)) {
            goto meta_done;
        }
        if (RoEq(e, GuidFileParams, 16U)) {
            uint8_t v[8];
            if (haveParams || ilen < 8U || !F2fsReadFileBytes(Vol, Inode, metaOff + ioff, v, 8U)) goto meta_done;
            uint32_t bs = Le32(v);
            uint32_t pf = Le32(v + 4U);
            if (bs < VHDX_MIN_BLOCK_SIZE || bs > VHDX_MAX_BLOCK_SIZE || (bs & (bs - 1U))) goto meta_done;
            if (pf & 2U) goto meta_done; /* reject differencing disks */
            blockSize = bs;
            haveParams = true;
        } else if (RoEq(e, GuidDiskSize, 16U)) {
            uint8_t v[8];
            if (haveSize || ilen < 8U || !F2fsReadFileBytes(Vol, Inode, metaOff + ioff, v, 8U)) goto meta_done;
            diskSize = Le64(v);
            haveSize = true;
        } else if (RoEq(e, GuidLogicalSector, 16U)) {
            uint8_t v[4];
            if (haveSector || ilen < 4U || !F2fsReadFileBytes(Vol, Inode, metaOff + ioff, v, 4U)) goto meta_done;
            uint32_t ss = Le32(v);
            if (ss != 512U && ss != 4096U) goto meta_done;
            logicalSector = ss;
            haveSector = true;
        } else if (RoEq(e, GuidVirtualDiskId, 16U)) {
            if (ilen >= 16U) {
                (void)F2fsReadFileBytes(Vol, Inode, metaOff + ioff, vdiskId, 16U);
            }
        } else if (RoEq(e, GuidPhysicalSector, 16U)) {
            /* accepted */
        } else if (RoEq(e, GuidParentLocator, 16U)) {
            goto meta_done;
        } else if (flags & 4U) {
            goto meta_done;
        }
    }
    metaOk = haveParams && haveSize && haveSector &&
             diskSize > 0ULL && diskSize <= VHDX_MAX_DISK_SIZE &&
             (diskSize % logicalSector) == 0ULL && (diskSize % F2FS_RO_BLOCK_SIZE) == 0ULL;
meta_done:
    VolFree(Vol, metaHdr);
    if (!metaOk) return false;

    uint64_t chunkRatio = ((1ULL << 23) * logicalSector) / blockSize;
    uint64_t numBlocks = (diskSize - 1ULL) / blockSize + 1ULL;
    if (chunkRatio == 0ULL || numBlocks == 0ULL) return false;
    uint64_t sbEntries = (numBlocks - 1ULL) / chunkRatio;
    if (numBlocks + sbEntries > (uint64_t)batLen / 8ULL) return false;

    RoZero(OutDisk, sizeof(*OutDisk));
    OutDisk->Present = true;
    OutDisk->Encrypted = Inode->Encrypted;
    OutDisk->Pinned = Inode->Pinned;
    OutDisk->Writable = false; /* M7.3 read-only */
    OutDisk->KeySlot = Inode->KeySlot;
    OutDisk->Ino = Inode->Ino;
    OutDisk->LogicalSectorSize = logicalSector;
    OutDisk->BlockSize = blockSize;
    OutDisk->VirtualSizeBytes = diskSize;
    OutDisk->FileSizeBytes = Inode->Size;
    RoCopy(OutDisk->VirtualDiskId, vdiskId, 16U);
    size_t plen = 0;
    while (FullPath[plen] && plen + 1U < F2FS_RO_PATH_MAX) {
        OutDisk->Path[plen] = FullPath[plen];
        plen++;
    }
    OutDisk->Path[plen] = '\0';

    /* Stream BAT in 4 KiB pages to avoid large pool allocations. */
    uint8_t *batPage = (uint8_t *)VolAlloc(Vol, F2FS_RO_BLOCK_SIZE);
    if (!batPage) return false;
    uint64_t cachedBatPage = 0xFFFFFFFFFFFFFFFFULL;
    bool ok = true;

    for (uint64_t bi = 0; bi < numBlocks && ok; bi++) {
        uint64_t batIdx = bi + (bi / chunkRatio);
        uint64_t byteOff = batOff + batIdx * 8ULL;
        uint64_t pageOff = byteOff & ~(uint64_t)(F2FS_RO_BLOCK_SIZE - 1U);
        size_t inPage = (size_t)(byteOff - pageOff);

        if (cachedBatPage != pageOff) {
            if (!F2fsReadFileBytes(Vol, Inode, pageOff, batPage, F2FS_RO_BLOCK_SIZE)) {
                ok = false;
                break;
            }
            cachedBatPage = pageOff;
        }

        uint64_t entry = Le64(batPage + inPage);
        if (entry & VHDX_BAT_RESERVED_MASK) {
            ok = false;
            break;
        }
        uint32_t state = (uint32_t)(entry & VHDX_BAT_STATE_MASK);
        uint64_t virtOff = bi * blockSize;
        uint64_t rem = diskSize - virtOff;
        uint64_t len = (rem < blockSize) ? rem : blockSize;
        uint32_t virtBlkStart = (uint32_t)(virtOff / F2FS_RO_BLOCK_SIZE);
        uint32_t blkCnt = (uint32_t)(len / F2FS_RO_BLOCK_SIZE);

        if (state == VHDX_BAT_FULLY_PRESENT) {
            uint64_t foff = (entry >> 20) << 20;
            if (foff < VHDX_MIN_DATA_OFF || foff > Inode->Size || blockSize > Inode->Size - foff) {
                ok = false;
                break;
            }
            uint32_t fileBlkStart = (uint32_t)(foff / F2FS_RO_BLOCK_SIZE);
            for (uint32_t k = 0; k < blkCnt; k++) {
                uint32_t phys = 0;
                if (!F2fsMapBlock(Vol, Inode, fileBlkStart + k, &phys)) {
                    ok = false;
                    break;
                }
                if (phys == F2FS_NULL_ADDR || phys == F2FS_NEW_ADDR) {
                    if (!VhdxPushExtent(Vol, OutDisk, virtBlkStart + k, 1U, 0U, 0U, F2FS_EXT_FLAG_SPARSE)) {
                        ok = false;
                        break;
                    }
                } else {
                    if (phys == F2FS_COMPRESS_ADDR || phys < Vol->MainBlkaddr || phys >= Vol->BlockCount) {
                        ok = false;
                        break;
                    }
                    if (!VhdxPushExtent(Vol, OutDisk, virtBlkStart + k, 1U, phys, fileBlkStart + k, 0U)) {
                        ok = false;
                        break;
                    }
                }
            }
        } else if (state == VHDX_BAT_NOT_PRESENT || state == VHDX_BAT_UNDEFINED ||
                   state == VHDX_BAT_ZERO || state == VHDX_BAT_UNMAPPED) {
            if (!VhdxPushExtent(Vol, OutDisk, virtBlkStart, blkCnt, 0U, 0U, F2FS_EXT_FLAG_SPARSE)) {
                ok = false;
                break;
            }
        } else {
            ok = false;
        }
    }

    VolFree(Vol, batPage);
    if (!ok) {
        VolFree(Vol, OutDisk->Extents);
        RoZero(OutDisk, sizeof(*OutDisk));
        return false;
    }
    return true;
}

/* ============================ Directory Scanner ============================ */

typedef struct _DIR_SUBITEM {
    uint32_t Ino;
    char     Name[64];
} DIR_SUBITEM;

static void JoinPath(const char *Prefix, const char *Name, char Out[F2FS_RO_PATH_MAX])
{
    size_t pos = 0;
    if (Prefix[0] == '/' && Prefix[1] == '\0') {
        Out[pos++] = '/';
    } else {
        for (size_t i = 0; Prefix[i] && pos + 2U < F2FS_RO_PATH_MAX; i++) {
            Out[pos++] = Prefix[i];
        }
        if (pos + 2U < F2FS_RO_PATH_MAX) Out[pos++] = '/';
    }
    for (size_t i = 0; Name[i] && pos + 1U < F2FS_RO_PATH_MAX; i++) {
        Out[pos++] = Name[i];
    }
    Out[pos] = '\0';
}

static bool ShouldRecurseSubdir(uint32_t Depth, const char *ParentPath, const char *Name)
{
    if (Depth == 0U) {
        /* Scan immediate subdirectories of /data except huge app/system trees */
        if (StrEqIgnoreCase(Name, "data") || StrEqIgnoreCase(Name, "app") ||
            StrEqIgnoreCase(Name, "user") || StrEqIgnoreCase(Name, "user_de") ||
            StrEqIgnoreCase(Name, "dalvik-cache") || StrEqIgnoreCase(Name, "system") ||
            StrEqIgnoreCase(Name, "system_ce") || StrEqIgnoreCase(Name, "system_de") ||
            StrEqIgnoreCase(Name, "misc") || StrEqIgnoreCase(Name, "misc_ce") ||
            StrEqIgnoreCase(Name, "misc_de") || StrEqIgnoreCase(Name, "vendor") ||
            StrEqIgnoreCase(Name, "vendor_ce") || StrEqIgnoreCase(Name, "vendor_de") ||
            StrEqIgnoreCase(Name, "anr") || StrEqIgnoreCase(Name, "tombstones") ||
            StrEqIgnoreCase(Name, "apex") || StrEqIgnoreCase(Name, "rollback")) {
            return false;
        }
        return true;
    }
    if (Depth == 1U) {
        if (StrEqIgnoreCase(ParentPath, "/media") && StrEqIgnoreCase(Name, "0")) return true;
        if (StrEqIgnoreCase(ParentPath, "/local") && StrEqIgnoreCase(Name, "tmp")) return true;
    }
    if (Depth == 2U) {
        if (StrEqIgnoreCase(ParentPath, "/media/0") &&
            (StrEqIgnoreCase(Name, "Download") || StrEqIgnoreCase(Name, "Windows"))) {
            return true;
        }
    }
    return false;
}

static void F2fsScanDir(
    F2FS_VOL *Vol,
    uint32_t DirIno,
    const char *DirPath,
    uint32_t Depth,
    F2FS_VDISK OutDisks[F2FS_RO_MAX_VDISKS],
    uint32_t *OutCount);

static void F2fsProcessDentryRegion(
    F2FS_VOL *Vol,
    const F2FS_INODE_INFO *DirInode,
    const char *DirPath,
    uint32_t Depth,
    const uint8_t *Block,
    size_t BitmapSize,
    size_t Reserved,
    size_t SlotCount,
    F2FS_VDISK OutDisks[F2FS_RO_MAX_VDISKS],
    uint32_t *OutCount,
    DIR_SUBITEM *Subdirs,
    uint32_t *SubdirCount,
    uint32_t MaxSubdirs)
{
    const uint8_t *dentries = Block + BitmapSize + Reserved;
    const uint8_t *names = dentries + SlotCount * F2FS_DENTRY_SIZE;
    char plainName[260];

    for (size_t i = 0; i < SlotCount; ) {
        if ((Block[i >> 3] & (uint8_t)(1U << (i & 7U))) == 0U) {
            i++;
            continue;
        }
        const uint8_t *e = dentries + i * F2FS_DENTRY_SIZE;
        uint32_t childIno = Le32(e + 4U);
        uint16_t nameLen = Le16(e + 8U);
        uint8_t ftype = e[10U];
        if (nameLen == 0U) {
            i++;
            continue;
        }
        if (nameLen > F2FS_NAME_MAX) break;
        size_t slots = (nameLen + F2FS_SLOT_SIZE - 1U) / F2FS_SLOT_SIZE;
        if (i + slots > SlotCount) break;

        const uint8_t *rawName = names + i * F2FS_SLOT_SIZE;
        size_t outLen = 0;
        bool nameOk = false;

        if (DirInode->Encrypted) {
            if (DirInode->HasCryptCtx && DirInode->KeyIndex >= 0 &&
                Vol->Cfg->Keys[DirInode->KeyIndex].HasSwSecret) {
                nameOk = FscryptDecryptFilename(
                    Vol->Cfg->Keys[DirInode->KeyIndex].SwSecret,
                    Vol->Uuid,
                    DirInode->Ino,
                    &DirInode->CryptCtx,
                    rawName,
                    nameLen,
                    plainName,
                    sizeof(plainName),
                    &outLen);
            }
        } else {
            RoCopy(plainName, rawName, nameLen);
            plainName[nameLen] = '\0';
            outLen = nameLen;
            nameOk = true;
        }

        i += slots;

        if (!nameOk || childIno == 0U) continue;
        if ((outLen == 1U && plainName[0] == '.') ||
            (outLen == 2U && plainName[0] == '.' && plainName[1] == '.')) {
            continue;
        }

        /* F2FS dentry file_type: 1 = regular file, 2 = directory */
        if (ftype == 2U) {
            if (Depth < 3U && *SubdirCount < MaxSubdirs &&
                ShouldRecurseSubdir(Depth, DirPath, plainName) && outLen < 64U) {
                Subdirs[*SubdirCount].Ino = childIno;
                RoCopy(Subdirs[*SubdirCount].Name, plainName, outLen + 1U);
                (*SubdirCount)++;
            }
        } else if (ftype == 1U && EndsWithVhdx(plainName, outLen)) {
            Vol->Diag->FilesChecked++;
            if (*OutCount < F2FS_RO_MAX_VDISKS) {
                uint8_t *fileRaw = (uint8_t *)VolAlloc(Vol, F2FS_RO_BLOCK_SIZE);
                if (fileRaw) {
                    F2FS_INODE_INFO fileInode;
                    if (F2fsLoadInode(Vol, childIno, fileRaw, &fileInode) &&
                        (fileInode.Mode & F2FS_S_IFMT) == F2FS_S_IFREG) {
                        char fullPath[F2FS_RO_PATH_MAX];
                        JoinPath(DirPath, plainName, fullPath);
                        if (F2fsTryParseVhdx(Vol, &fileInode, fullPath, &OutDisks[*OutCount])) {
                            (*OutCount)++;
                            Vol->Diag->VhdxFound++;
                        }
                    }
                    VolFree(Vol, fileRaw);
                }
            }
        }
    }
}

static void F2fsScanDir(
    F2FS_VOL *Vol,
    uint32_t DirIno,
    const char *DirPath,
    uint32_t Depth,
    F2FS_VDISK OutDisks[F2FS_RO_MAX_VDISKS],
    uint32_t *OutCount)
{
    if (*OutCount >= F2FS_RO_MAX_VDISKS || Depth > 3U) return;

    uint8_t *dirRaw = (uint8_t *)VolAlloc(Vol, F2FS_RO_BLOCK_SIZE);
    if (!dirRaw) return;

    F2FS_INODE_INFO dirInode;
    if (!F2fsLoadInode(Vol, DirIno, dirRaw, &dirInode) ||
        (dirInode.Mode & F2FS_S_IFMT) != F2FS_S_IFDIR) {
        VolFree(Vol, dirRaw);
        return;
    }

    if (Depth == 0U) {
        Vol->Diag->RootOk = 1U;
    }
    Vol->Diag->DirsScanned++;

    /* Skip encrypted directories whose filename key is unavailable. */
    if (dirInode.Encrypted &&
        (!dirInode.HasCryptCtx || dirInode.KeyIndex < 0 || !Vol->Cfg->Keys[dirInode.KeyIndex].HasSwSecret)) {
        VolFree(Vol, dirRaw);
        return;
    }

    const uint32_t maxSubdirs = 64U;
    DIR_SUBITEM *subdirs = (DIR_SUBITEM *)VolAlloc(Vol, (size_t)maxSubdirs * sizeof(DIR_SUBITEM));
    uint32_t subdirCount = 0;
    if (!subdirs) {
        VolFree(Vol, dirRaw);
        return;
    }

    if (dirInode.InlineFlags & F2FS_INLINE_DENTRY) {
        uint32_t addrs = F2FS_DEF_ADDRS_PER_INODE - (dirInode.ExtraBytes / 4U) - dirInode.InlineXattrWords;
        if (addrs > 1U) {
            size_t region = (size_t)(addrs - 1U) * 4U;
            size_t cnt = (region * 8U) / ((F2FS_DENTRY_SIZE + F2FS_SLOT_SIZE) * 8U + 1U);
            size_t bmsz = (cnt + 7U) / 8U;
            size_t used = (F2FS_DENTRY_SIZE + F2FS_SLOT_SIZE) * cnt + bmsz;
            size_t off = F2FS_INODE_ADDR_OFFSET + dirInode.ExtraBytes + 4U;
            if (used <= region && off + region <= F2FS_INODE_NID_OFFSET) {
                F2fsProcessDentryRegion(
                    Vol, &dirInode, DirPath, Depth,
                    dirRaw + off, bmsz, region - used, cnt,
                    OutDisks, OutCount, subdirs, &subdirCount, maxSubdirs);
            }
        }
    } else {
        uint8_t *dblock = (uint8_t *)VolAlloc(Vol, F2FS_RO_BLOCK_SIZE);
        if (dblock) {
            uint64_t blocks = (dirInode.Size + F2FS_RO_BLOCK_SIZE - 1U) / F2FS_RO_BLOCK_SIZE;
            if (blocks > 256ULL) blocks = 256ULL;
            for (uint64_t bi = 0; bi < blocks && *OutCount < F2FS_RO_MAX_VDISKS; bi++) {
                VolResetNodeCache(Vol);
                uint32_t phys = 0;
                if (!F2fsMapBlock(Vol, &dirInode, (uint32_t)bi, &phys)) break;
                if (phys == F2FS_NULL_ADDR || phys == F2FS_NEW_ADDR) continue;
                if (phys == F2FS_COMPRESS_ADDR || phys < Vol->MainBlkaddr || phys >= Vol->BlockCount) break;
                if (!VolReadMetaBlock(Vol, phys, dblock)) break;
                F2fsProcessDentryRegion(
                    Vol, &dirInode, DirPath, Depth,
                    dblock, F2FS_DENTRY_BITMAP_SIZE, F2FS_DENTRY_RESERVED_SIZE, F2FS_DENTRY_PER_BLOCK,
                    OutDisks, OutCount, subdirs, &subdirCount, maxSubdirs);
            }
            VolFree(Vol, dblock);
        }
    }

    /* Release dirRaw before recursing so recursion memory stays minimal. */
    VolFree(Vol, dirRaw);

    for (uint32_t s = 0; s < subdirCount && *OutCount < F2FS_RO_MAX_VDISKS; s++) {
        char childPath[F2FS_RO_PATH_MAX];
        JoinPath(DirPath, subdirs[s].Name, childPath);
        F2fsScanDir(Vol, subdirs[s].Ino, childPath, Depth + 1U, OutDisks, OutCount);
    }

    VolFree(Vol, subdirs);
}

/* ============================ Public API ============================ */

bool F2fsScanVhdxDisks(
    const F2FS_SCAN_CONFIG *Cfg,
    F2FS_VDISK OutDisks[F2FS_RO_MAX_VDISKS],
    uint32_t *OutCount,
    F2FS_SCAN_DIAG *Diag)
{
    F2FS_VOL vol;
    F2FS_SCAN_DIAG localDiag;

    if (!Cfg || !Cfg->ReadBlock || !Cfg->Alloc || !Cfg->Free || !OutDisks || !OutCount) {
        return false;
    }

    RoZero(&vol, sizeof(vol));
    RoZero(&localDiag, sizeof(localDiag));
    RoZero(OutDisks, sizeof(F2FS_VDISK) * F2FS_RO_MAX_VDISKS);
    *OutCount = 0;

    vol.Cfg = Cfg;
    vol.Diag = Diag ? Diag : &localDiag;
    RoZero(vol.Diag, sizeof(*vol.Diag));
    vol.NatCacheAddr = 0xFFFFFFFFFFFFFFFFULL;

    vol.NatCacheBuf = (uint8_t *)VolAlloc(&vol, F2FS_RO_BLOCK_SIZE);
    vol.ScratchA = (uint8_t *)VolAlloc(&vol, F2FS_RO_BLOCK_SIZE);
    vol.ScratchB = (uint8_t *)VolAlloc(&vol, F2FS_RO_BLOCK_SIZE);
    vol.ScratchC = (uint8_t *)VolAlloc(&vol, F2FS_RO_BLOCK_SIZE);
    vol.NodeCacheBuf[0] = (uint8_t *)VolAlloc(&vol, F2FS_RO_BLOCK_SIZE);
    vol.NodeCacheBuf[1] = (uint8_t *)VolAlloc(&vol, F2FS_RO_BLOCK_SIZE);
    vol.NodeCacheBuf[2] = (uint8_t *)VolAlloc(&vol, F2FS_RO_BLOCK_SIZE);

    bool ok = false;
    if (vol.NatCacheBuf && vol.ScratchA && vol.ScratchB && vol.ScratchC &&
        vol.NodeCacheBuf[0] && vol.NodeCacheBuf[1] && vol.NodeCacheBuf[2]) {
        if (F2fsParseSuper(&vol) && F2fsLoadCheckpoint(&vol)) {
            F2fsScanDir(&vol, vol.RootIno, "/", 0U, OutDisks, OutCount);
            vol.Diag->VdiskCount = *OutCount;
            ok = true;
        }
    } else {
        vol.Diag->LastError = -100;
    }

    VolFree(&vol, vol.NatJournal);
    VolFree(&vol, vol.CpBuf);
    VolFree(&vol, vol.NatCacheBuf);
    VolFree(&vol, vol.ScratchA);
    VolFree(&vol, vol.ScratchB);
    VolFree(&vol, vol.ScratchC);
    VolFree(&vol, vol.NodeCacheBuf[0]);
    VolFree(&vol, vol.NodeCacheBuf[1]);
    VolFree(&vol, vol.NodeCacheBuf[2]);

    return ok;
}

void F2fsFreeVhdxDisks(
    const F2FS_SCAN_CONFIG *Cfg,
    F2FS_VDISK Disks[F2FS_RO_MAX_VDISKS])
{
    if (!Cfg || !Cfg->Free || !Disks) return;
    for (uint32_t i = 0; i < F2FS_RO_MAX_VDISKS; i++) {
        if (Disks[i].Extents) {
            Cfg->Free(Cfg->IoCtx, Disks[i].Extents);
            Disks[i].Extents = NULL;
        }
        Disks[i].Present = false;
        Disks[i].ExtentCount = 0;
        Disks[i].ExtentCap = 0;
    }
}

const F2FS_VHDX_EXTENT *F2fsFindExtent(
    const F2FS_VDISK *Disk,
    uint32_t VirtBlock4K)
{
    if (!Disk || !Disk->Extents || Disk->ExtentCount == 0U) return NULL;
    uint32_t lo = 0, hi = Disk->ExtentCount;
    while (lo < hi) {
        uint32_t mid = lo + ((hi - lo) >> 1);
        const F2FS_VHDX_EXTENT *e = &Disk->Extents[mid];
        if (VirtBlock4K < e->VirtBlock4K) {
            hi = mid;
        } else if (VirtBlock4K >= e->VirtBlock4K + e->BlockCount4K) {
            lo = mid + 1U;
        } else {
            return e;
        }
    }
    return NULL;
}

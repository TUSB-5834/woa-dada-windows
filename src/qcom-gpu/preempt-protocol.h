#pragma once
#include "uapi.h"

#define GPU_MAX_RINGS                  4u
#define GPU_RING_WORDS                 8192u
#define GPU_RING_MASK                  (GPU_RING_WORDS - 1u)
#define GPU_RING_BYTES                 (GPU_RING_WORDS * 4u) /* 32 KiB */

/* Adreno 830 (gen8_0_0, 12 MiB GMEM):
 *   +0x000000..+0xD37FFF (13536 KiB): NON_SECURE_SAVE_ADDR (1) — exact A830 preempt_record_size
 *   +0xD38000..+0xD38FFF (    4 KiB): SMMU_INFO (0) CP save scratch (separate from kernel restore SmmuInfo)
 *   +0xD39000..+0xD78FFF (  256 KiB): NON_PRIV_SAVE_ADDR (3)
 *   +0xD79000..+0xD7FFFF (   28 KiB): COUNTER (4)
 * Total 13824 KiB (13.5 MiB < 15 MiB Windows MDL limit). */
#define GPU_PREEMPT_RECORD_SIZE        (13536u * 1024u)
#define GPU_PREEMPT_SMMU_SCRATCH_OFF   0x00D38000ULL
#define GPU_PREEMPT_NONPRIV_OFF        0x00D39000ULL
#define GPU_PREEMPT_COUNTER_OFF        0x00D79000ULL
#define GPU_PREEMPT_RECORD_ALLOC_SIZE  (13824u * 1024u)
#define GPU_SMMU_INFO_SIZE             4096u
#define GPU_PREEMPT_POSTAMBLE_SIZE     4096u
#define GPU_PWRUP_REGLIST_SIZE         4096u

/* Privileged kernel GPU VA layout (< 0x44000000 -> AP[1]=0 in mmu.c, copied to all processes via global[1..3]) */
#define GPU_RING_VA_BASE               0x40040000ULL
#define GPU_RING_VA_STRIDE             0x00008000ULL /* 32 KiB per ring -> 0x40040000..0x4005FFFF */
#define GPU_SMMU_INFO_VA_BASE          0x40060000ULL
#define GPU_SMMU_INFO_VA_STRIDE        0x00001000ULL /* 4 KiB per ring -> 0x40060000..0x40063FFF */
#define GPU_PREEMPT_POSTAMBLE_VA       0x40070000ULL /* 4 KiB */
#define GPU_PWRUP_REGLIST_VA           0x40071000ULL /* 4 KiB: A8xx CP_ME_INIT IFPC+preemption restore list */
#define GPU_PREEMPT_RECORD_VA_BASE     0x40100000ULL
#define GPU_PREEMPT_RECORD_VA_STRIDE   0x00E00000ULL /* 14 MiB per ring -> 0x40100000..0x438FFFFF (< 0x44000000) */

#define GPU_PREEMPT_RECORD_MAGIC       0xAE399D6Eu
#define GPU_SMMU_INFO_MAGIC            0x241350D5u
#define GPU_SMMU_INFO_ASID             0xDECAFBADu
#define GPU_RB_CNTL_DEFAULT            0x0000020Cu

/* REG_A8XX_CP_CONTEXT_SWITCH_CNTL (0x08C0) bitfield layout (a6xx.xml) */
#define GPU_CTX_SW_CNTL_STOP               (1u << 0)
#define GPU_CTX_SW_CNTL_LEVEL(lvl)         (((GPU_U32)(lvl) & 3u) << 6)
#define GPU_CTX_SW_CNTL_USES_GMEM          (1u << 8)
#define GPU_CTX_SW_CNTL_SKIP_SAVE_RESTORE  (1u << 9)

/* A8xx CP_SET_MARKER (0x65) values (adreno_pm4.xml & qcdxkm8480.sys 0x1400444e0..0x1400448d4) */
#define GPU_MARKER_IB1LIST_START           0x00Du
#define GPU_MARKER_IB1LIST_END             0x00Eu
#define GPU_MARKER_RM8_PGMEM_OFF           0x024u
#define GPU_MARKER_IFPC_ENABLE             0x100u
#define GPU_MARKER_IFPC_DISABLE            0x101u

/* PreemptLevel modes:
 *   0 = Drain-to-Idle multi-ring (L0, waits for cur ring idle before switch)
 *   1 = Gen8 Level-1 mid-flight preemption across all rings (Draw/Bin/Dispatch, 0x141)
 *   2 = Gen8 Level-2 mid-flight preemption across all rings (Primitive/Fine, 0x181)
 *   3 = Hybrid active preemption (L1 on RB3 Compute, L0 non-drain IB1-boundary on RB0..RB2) */
static inline GPU_U32 GpuSelectPreemptLevelPure(GPU_U32 preemptLevel, GPU_U32 curRing) {
    if (preemptLevel == 1u) return 1u;
    if (preemptLevel == 2u) return 2u;
    if (preemptLevel == 3u) return (curRing == 3u) ? 1u : 0u;
    return 0u;
}

static inline int GpuUseIb1ListMarkerPure(GPU_U32 enableIb1ListMarker, GPU_U32 preemptLevel, GPU_U32 ring) {
    if (enableIb1ListMarker == 0u || preemptLevel == 0u) return 0;
    if (preemptLevel == 3u || enableIb1ListMarker >= 2u) return (ring == 3u) ? 1 : 0;
    return 1;
}

/* CP_SET_AMBLE (0x55) KMD postamble type */
#define GPU_AMBLE_TYPE_KMD                 3u

#define GPU_PREEMPT_POSTAMBLE_DWORDS       11u

typedef enum {
    GPU_PREEMPT_NONE = 0,
    GPU_PREEMPT_TRIGGERED = 1,
    GPU_PREEMPT_FAULTED = 2,
} GPU_PREEMPT_STATE;

/* A7xx/A8xx CP_ME_INIT power-up / preemption register restore list header (16 bytes, followed by u32 stream):
 *   1. IfpcListLen pairs:       (regOffset, regValue)
 *   2. PreemptionListLen pairs: (regOffset, regValue)
 *   3. DynamicListLen triplets: (pipeAperture << 12, regOffset, regValue) */
typedef struct {
    GPU_U32 GpuReq;
    GPU_U32 CpuReq;
    GPU_U32 Turn;
    unsigned char  IfpcListLen;
    unsigned char  PreemptionListLen;
    unsigned short DynamicListLen;
} GPU_PWRUP_REGLIST_HDR;

/* Exact layout of Linux struct a6xx_preempt_record (64 bytes) */
typedef struct {
    GPU_U32 Magic;
    GPU_U32 Info;
    GPU_U32 Errno;
    GPU_U32 Data;
    GPU_U32 Cntl;
    GPU_U32 Rptr;
    GPU_U32 Wptr;
    GPU_U32 Pad;
    GPU_U64 RptrAddr;
    GPU_U64 Rbase;
    GPU_U64 Counter;
    GPU_U64 BvRptrAddr;
} GPU_PREEMPT_RECORD;

/* Exact layout of Linux struct a7xx_cp_smmu_info (28 bytes inside 4 KiB page) */
typedef struct {
    GPU_U32 Magic;
    GPU_U32 Pad4;
    GPU_U64 Ttbr0;
    GPU_U32 Asid;
    GPU_U32 ContextIdr;
    GPU_U32 ContextBank;
} GPU_SMMU_INFO;

/* Per-ring memstore offsets inside the 4 KiB g->Memory page (0x40000000).
 * Ring 0 preserves legacy offsets (+0/+8/+64/+68) for 100% compatibility;
 * Rings 1..3 and all per-ring live TTBR0/CtxIdr slots reside in dedicated
 * 64-byte cache lines at 0x800..0x8FF. */
static inline GPU_U32 GpuRingFenceOff(GPU_U32 ring) {
    return (ring == 0u) ? 0u : (0x800u + ring * 64u + 0u);
}
static inline GPU_U32 GpuRingBvFenceOff(GPU_U32 ring) {
    return (ring == 0u) ? 8u : (0x800u + ring * 64u + 8u);
}
static inline GPU_U32 GpuRingRptrOff(GPU_U32 ring) {
    return (ring == 0u) ? 64u : (0x800u + ring * 64u + 16u);
}
static inline GPU_U32 GpuRingBvRptrOff(GPU_U32 ring) {
    return (ring == 0u) ? 68u : (0x800u + ring * 64u + 20u);
}
static inline GPU_U32 GpuRingTtbr0Off(GPU_U32 ring) {
    return 0x800u + ring * 64u + 32u;
}
static inline GPU_U32 GpuRingCtxIdrOff(GPU_U32 ring) {
    return 0x800u + ring * 64u + 40u;
}

static inline GPU_U32 GpuPreemptPkt7(GPU_U32 op, GPU_U32 count) {
    GPU_U32 a = op, b = count;
    a ^= a >> 4; a ^= a >> 2; a ^= a >> 1;
    b ^= b >> 8; b ^= b >> 4; b ^= b >> 2; b ^= b >> 1;
    return 0x70000000u | (op << 16) | count | ((~a & 1u) << 23) | ((~b & 1u) << 15);
}

static inline GPU_U32 GpuBuildPreemptCntl(GPU_U32 level, int usesGmem, int skipSaveRestore) {
    if (level > 2u) level = 2u;
    GPU_U32 cntl = GPU_CTX_SW_CNTL_STOP | GPU_CTX_SW_CNTL_LEVEL(level);
    if (usesGmem && level >= 1u) cntl |= GPU_CTX_SW_CNTL_USES_GMEM;
    if (skipSaveRestore) cntl |= GPU_CTX_SW_CNTL_SKIP_SAVE_RESTORE;
    return cntl;
}

static inline void GpuPreemptInitRecord(GPU_PREEMPT_RECORD *rec, GPU_U64 rbase,
                                        GPU_U64 rptrAddr, GPU_U64 bvRptrAddr) {
    rec->Magic = GPU_PREEMPT_RECORD_MAGIC;
    rec->Info = 0u;
    rec->Errno = 0u;
    rec->Data = 0u;
    rec->Cntl = GPU_RB_CNTL_DEFAULT;
    rec->Rptr = 0u;
    rec->Wptr = 0u;
    rec->Pad = 0u;
    rec->RptrAddr = rptrAddr;
    rec->Rbase = rbase;
    rec->Counter = 0ULL;
    rec->BvRptrAddr = bvRptrAddr;
}

static inline void GpuPreemptInitSmmuInfo(GPU_SMMU_INFO *smmu, GPU_U64 defaultTtbr0) {
    smmu->Magic = GPU_SMMU_INFO_MAGIC;
    smmu->Pad4 = 0u;
    smmu->Ttbr0 = defaultTtbr0;
    smmu->Asid = GPU_SMMU_INFO_ASID;
    smmu->ContextIdr = 0u;
    smmu->ContextBank = 0u;
}

/* Matches Linux a8xx_preempt.c preempt_prepare_postamble / preempt_disable_postamble.
 * Resets RBBM perfcounter SRAM across context switches unless perf counters are active. */
static inline GPU_U32 GpuBuildPreemptPostamble(GPU_U32 *out, GPU_U32 capacity, int enabled) {
    if (!out || capacity < GPU_PREEMPT_POSTAMBLE_DWORDS) return 0u;
    GPU_U32 n = 0u;
    out[n++] = GpuPreemptPkt7(0x21u, 3u); /* CP_REG_RMW */
    out[n++] = 0x0449u;                   /* REG_A8XX_RBBM_PERFCTR_SRAM_INIT_CMD */
    out[n++] = 0u;
    out[n++] = 1u;

    out[n++] = GpuPreemptPkt7(0x3Cu, 6u); /* CP_WAIT_REG_MEM */
    out[n++] = 3u;                        /* WRITE_EQ */
    out[n++] = 0x019Fu;                   /* REG_A8XX_RBBM_PERFCTR_SRAM_INIT_STATUS */
    out[n++] = 0u;
    out[n++] = 1u;
    out[n++] = 1u;
    out[n++] = 0u;

    if (!enabled) {
        out[0] = GpuPreemptPkt7(0x10u, GPU_PREEMPT_POSTAMBLE_DWORDS - 1u); /* CP_NOP over whole buffer */
    }
    return n;
}

/* Returns highest-priority ring (0..nrRings-1) with pending/in-flight work, or nrRings if all idle.
 * A ring has unfinished work whenever memFence < submitted (covers both queued and mid-IB1 preempted rings).
 * For non-current rings, wptr != rptr also triggers if a non-fenced ring packet is pending. */
static inline GPU_U32 GpuSelectNextRingPure(GPU_U32 nrRings, GPU_U32 curRing,
                                            const GPU_U64 *memFence, const GPU_U64 *submitted,
                                            const GPU_U32 *rptr, const GPU_U32 *wptr) {
    if (nrRings == 0u || nrRings > GPU_MAX_RINGS) return 0u;
    for (GPU_U32 r = 0u; r < nrRings; r++) {
        int hasFenceWork = (memFence[r] < submitted[r]);
        int hasRingWork = (r != curRing) && ((wptr[r] & GPU_RING_MASK) != (rptr[r] & GPU_RING_MASK));
        if (hasFenceWork || hasRingWork) {
            return r;
        }
    }
    return nrRings;
}

/* Pure WDDM scheduling priority -> Adreno 830 hardware ring (RB0=highest .. RB3=lowest) mapper.
 *   RB0: Realtime (band=3), Focus+High (band=2 && inProc>0), or legacy non-HwQueue (FIFO guarantee)
 *   RB1: Focus (band=2), or Normal+High in-process priority (D3D12_COMMAND_QUEUE_PRIORITY_HIGH)
 *   RB2: Normal 3D / VideoProc / Copy (band=1, inProc==0, non-compute)
 *   RB3: Idle (band=0), Normal+Low (inProc<0), or Normal/Low Async Compute (node==4) */
static inline GPU_U32 QcdxSelectHardwareRingPure(GPU_U32 nrRings, int isHwQueue,
                                                 GPU_U32 priorityBand, int inProcessPriority,
                                                 GPU_U32 node) {
    if (nrRings <= 1u || !isHwQueue) return 0u;
    GPU_U32 ring = 2u;
    if (priorityBand >= 3u) {
        ring = 0u;
    } else if (priorityBand == 2u) {
        if (inProcessPriority > 0) {
            ring = 0u;
        } else if (node == 4u) {
            ring = 3u;
        } else if (inProcessPriority < 0) {
            ring = 2u;
        } else {
            ring = 1u;
        }
    } else if (priorityBand == 1u) {
        if (inProcessPriority > 0) {
            ring = 1u;
        } else if (inProcessPriority < 0 || node == 4u) {
            ring = 3u;
        } else {
            ring = 2u;
        }
    } else {
        ring = 3u;
    }
    return (ring < nrRings) ? ring : (nrRings - 1u);
}

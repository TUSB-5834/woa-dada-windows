#pragma once
#include <ntifs.h>
#include "uapi.h"
#include "preempt-protocol.h"

#define GPU_TAG '083G'
#define GPU_WINDOW 0xE0000
#define GPU_BUFFER_LIMIT 0x20000000
#define GPU_MAX_COMMANDS 256
#define GPU_PERF_LEVELS 16
typedef struct { PMDL Mdl; PUCHAR Cpu; ULONGLONG Physical,Address; ULONG Size; BOOLEAN Contiguous,Cached; } GPU_BO;
typedef struct { GPU_BO Tables; ULONG Used,Bank; } GPU_VM;
typedef struct { GPU_BO *Buffer; ULONG Offset,Words; } GPU_COMMAND;
typedef struct { ULONGLONG Address; ULONG Words; } GPU_IB;
typedef VOID (*GPU_SYNCHRONIZE)(PVOID context);
typedef BOOLEAN (*GPU_DIRQL_ROUTINE)(PVOID context);
typedef BOOLEAN (*GPU_SYNC_EXEC)(PVOID host,GPU_DIRQL_ROUTINE routine,PVOID context);
#ifdef QCDX_KM_8750
typedef struct {
    GPU_BO Ring;
    GPU_BO PreemptRecord;
    GPU_BO SmmuInfo;
    volatile LONG WriteIndex;
    ULONG HwWptr;
    volatile LONG64 Submitted;
    volatile LONG64 HeadPacked; /* ((wptr & MASK) << 32) | (Submitted & 0xFFFFFFFF) */
    ULONGLONG HwSubmitted;      /* Submitted fence corresponding to HwWptr */
    BOOLEAN LastContextValid;
    ULONGLONG LastContextCookie;
    ULONGLONG LastRoot;
    ULONGLONG WaitStartTime;
    volatile LONG64 SubmitCount;
} GPU_RING;
#endif
typedef struct {
    PUCHAR Registers,Gcc,Rsc,Db,Thermal;
    GPU_VM Vm[2];
    GPU_BO Cache,Dummy,Debug,Log,Hfi,Sqe,Aqe,Ring,Memory,Prr;
#ifdef QCDX_KM_8750
    GPU_BO CtxSave;
    GPU_BO PreemptPostamble;
    GPU_BO PwrupReglist;
    GPU_RING Rings[GPU_MAX_RINGS];
    GPU_SYNC_EXEC SyncExec;
    ULONG EnableMultiRing;
    ULONG PreemptLevel;
    ULONG PreemptSkipSaveRestore;
    ULONG EnableIb1ListMarker;
    ULONG PreemptTimeoutMs;
    ULONG NrRings;
    volatile ULONG CurRing;
    volatile ULONG NextRing;
    volatile LONG PreemptState;
    volatile LONG RingSwitchPending;
    ULONGLONG RingSwitchWaitStart;
    BOOLEAN PostambleEnabled;
    ULONGLONG PreemptTriggerTime;
    volatile LONG64 PreemptTriggerCount;
    volatile LONG64 PreemptCompleteCount;
    volatile LONG64 PreemptFaultCount;
    volatile LONG64 PreemptTimeoutCount;
    volatile LONG64 PreemptRecoveredCount;
    ULONG PreemptLastTimeoutCntl;
    ULONG PreemptLastTimeoutRbbm;
    ULONG PreemptLastTimeoutLevelSt;
    volatile LONG64 PreemptTotal100ns;
    volatile LONG64 PreemptMax100ns;
    volatile LONG64 LastPreempt100ns;
#endif
    KEVENT Event;
    GPU_SYNCHRONIZE Synchronize;
    PVOID Host;
    ULONG Stage,Fault,Sequence,WriteIndex,ClockMask,Gdscr;
    ULONG StartFailSubStage,StartFailReg0,StartFailReg1,StartFailReg2;
    ULONG StartFailRscc,StartFailDbg0,StartFailDbg1;
    ULONG ResetRetryAttempt;
    BOOLEAN GmuStartNotified;
    ULONGLONG Submitted;
    KSPIN_LOCK RingLock;
    KMUTEX MappingLock,PowerLock;
    BOOLEAN Online,Powered,GmuResetReleased;
    ULONG CbBase;
    ULONG SpeedBin,PerfCount,PerfIndex,FixedKhz,MaxKhz;
    ULONG PerfKhz[GPU_PERF_LEVELS],PerfBw[GPU_PERF_LEVELS];
    ULONGLONG PerfLast,BusyLast;
    ULONG CoolingBand,DownSamples;
    BOOLEAN LastContextValid;
    ULONGLONG LastContextCookie;
    ULONGLONG LastRoot;
    ULONGLONG LastSubmitTime,PendingSince,PendingCompleted,RaisedAt;
#ifdef QCDX_KM_8750
    ULONG KgslRegFix;
    ULONG RefRegInit; /* 1 = reference SM8750 0x8E06 RMW + TPL1 bicubic table (EnableRefRegInit) */
    ULONGLONG CoolingLast;
    PUCHAR CpuThermal[2]; /* TSENS0 (0x0C228000) + TSENS1 (0x0C229000) read-only */
    ULONG GpuUtilPct;
    ULONG LlccStatus;     /* bit0=GPU slice9, bit1=GPUHTW slice11, bit2=GBIF SCACHE, bit3=HTW TCR, bit4=LLCC PTE, bit5=Contig64K */
    ULONG LlccHwInfo;
    ULONG EnableHtwLlcc;  /* 1 = SMMU CB_TCR ORGN0=01 (Outer WB-RWA -> 512 KiB LLCC_GPUHTW) */
    ULONG HtwLlccActive;  /* 1 = active in SMMU hardware */
    ULONG ClxStatus;      /* bit0=CLX feat21, bit1=CLX tbl8, bit2=ACD setval 0x70 */
    ULONG ThermalFloorKhz;    /* Floor below emergency temp (default 832000 kHz = 832 MHz) */
    ULONG ThermalTargetDeciC; /* Passive step-down start (default 1100 = 110.0 C) */
    ULONG ThermalEmergDeciC;  /* Emergency override below 120 C hot / 125 C crit (default 1180) */
    ULONG SmmuActlrOrMask;    /* Opt-in CB0 ACTLR OR mask (default 0 = hardware reset) */
    ULONG SmmuActlrOrig;      /* Observed CB0 ACTLR reset value */
    ULONG SmmuActlrCur;       /* Active CB0 ACTLR value */
    ULONG SmmuIdr0;           /* Observed SMMU_IDR0 (bit14=CTTW coherent table walk) */
    ULONG SmmuIdr1;           /* Observed SMMU_IDR1 (numcb/pagesize) */
    ULONG SmmuIdr2;           /* Observed SMMU_IDR2 (IAS[3:0], OAS[7:4], UBS[11:8], PTFS4K[12]) */
    ULONG SmmuTcr;            /* Active CB0_TCR value */
    ULONG EnableCoherentHtw;  /* 0=off (IRGN0=0), 1=ISH+IWB/OWB (0x00803519), 2=OSH+IWB/OWB (0x00802519) */
    ULONG CoherentHtwActive;  /* 0=off, 1=ISH coherent HTW active, 2=OSH coherent HTW active (gated by IDR0.CTTW) */
    ULONG Enable48BitVa;      /* 1 = enable 48-bit 4-level SMMU page tables (T0SZ=16) when IDR2.UBS >= 5 */
    ULONG Va48Active;         /* 1 = 48-bit 4-level SMMU page tables active in hardware */
    ULONGLONG PrevKernelL0Entry; /* Pre-TDR kernel L0[0] descriptor for safe refresh across GPU resets */
    volatile LONG64 FreqResidency[GPU_PERF_LEVELS]; /* 19.2 MHz ticks per OPP */
    volatile LONG64 PowerActiveTicks; /* 19.2 MHz busy ticks */
    volatile LONG64 PowerIdleTicks;   /* 19.2 MHz idle ticks */
    volatile LONG   PerfCtrActiveCount; /* Active selected perf counters (skips TTBR0 SRAM clear) */
    volatile LONG   SubSameCtx;         /* Submits reusing same context & TTBR0 */
    volatile LONG   SubSwitchedSameProc;/* Submits switching context within same TTBR0 */
    volatile LONG   SubChangedProc;     /* Submits switching TTBR0 (cross-process) */
    ULONG           EnableFastCtxSwitch;/* 1 = skip CP_WAIT_TIMESTAMP on same-TTBR0 ctx switch & SYNC_THREADS on same-ctx */
    ULONG           EnableIfpc;         /* 0=off, 1=active (HFI feat 9 + OOB_BOOT_SLUMBER cleared), 2=armed-safe (OOB held) */
    ULONG           IfpcHyst;           /* IFPC hysteresis in 19.2 MHz XO ticks (default 0x1680 = 300 us) */
    ULONG           IfpcArmed;          /* 1 = GMU HFI_FEATURE_IFPC (9) ACKed at boot */
    ULONG           IfpcActive;         /* 1 = OOB_BOOT_SLUMBER cleared (GX free to IFPC-collapse when idle) */
    ULONG           IfpcBootOobHeld;    /* 1 = OOB_BOOT_SLUMBER currently held by KMD */
    ULONG           IfpcGpuOobRef;      /* Refcount for OOB_GPU_SET (protected by PowerLock) */
    volatile LONG   IfpcCount;          /* Hardware XOCLK_4 IFPC collapse counter snapshot */
    volatile LONG   IfpcFencedRetries;  /* Count of AHB fence dropped writes retried on IFPC wake */
    volatile LONG   IfpcFencedTimeouts; /* Count of AHB fence write timeouts (must remain 0) */
    volatile LONG   IfpcFenceErrCount;  /* Count of non-fatal GMU AO FENCE_ERR (bit 3) IRQs */
    volatile LONG   IfpcAhbBusErrCount; /* Count of non-fatal GMU AO HOST_AHB_BUS_ERROR (bit 5) IRQs */
    ULONG           LastRbbmInt;        /* Last RBBM_INT_0_STATUS captured safely under keepalive in ISR */
    ULONG           RbbmIntMask;        /* Active REG_A8XX_RBBM_INT_0_MASK shadow (for storm-guard auto-masking) */
    volatile LONG   RbbmErrMaskCount;   /* Count of non-normal RBBM error bits auto-masked in DIRQL */
    volatile LONG   RbbmIrqCount;       /* Count of RBBM interrupts serviced in GpuInterrupt(0) */
    volatile LONG   IsrEntryCount;      /* Count of InterruptRoutine entries from dxgkrnl */
    ULONG           LastPreFsr;         /* CB0 FSR captured in GpuInterrupt(4) on fault */
    ULONG           LastPreFarLo;       /* CB0 FAR low captured in GpuInterrupt(4) on fault */
    ULONG           LastPreFarHi;       /* CB0 FAR high captured in GpuInterrupt(4) on fault */
    ULONG           LastFenceStatus;    /* Last GMU_AHB_FENCE_STATUS (0x23B13) seen on FENCE_ERR */
    ULONG           EnableSmartDvfs;    /* 1 = EWMA target-util DVFS + CPU/GPU shared thermal budget, 0 = legacy */
    ULONG           SmartDvfsTargetPct; /* Target GPU busy % for proportional scaling (default 68, range 45..85) */
    ULONG           CpuThermalTargetDeciC; /* CPU TSENS threshold to assist CPU thermal budget (default 900 = 90.0 C, 0 = off) */
    ULONG           CpuAssistFloorKhz;  /* Soft GPU floor under CPU thermal assist (default 660000 kHz = 660 MHz / SVS_L0) */
    ULONG           SmoothUtilPct;      /* EWMA smoothed GPU utilization (0..100%) */
    ULONG           CpuAssistBand;      /* Current CPU-assist cooling band (0 = no cap) */
    ULONGLONG       CpuAssistLast;      /* Timestamp (100ns) of last CPU-assist step */
    volatile LONG   StandbyBwZero;      /* 1 = GMU DDR/CNOC BW voted to UNVOTE (bw_index=1) during display-off */
    volatile LONG   DisplayGated;       /* 1 = display/MDSS is gated off (screen off standby) */
    ULONG           PerfBwIndex[GPU_PERF_LEVELS]; /* Deduplicated GMU bw_table index (2..BwCount-1) per OPP */
    ULONG           BwCount;            /* Total GMU bw_table entries (0=sleep UNVOTE, 1=standby UNVOTE, 2..=OPP) */
#endif
} GPU;
VOID GpuInitialize(GPU *gpu,GPU_SYNCHRONIZE synchronize,PVOID host);
NTSTATUS GpuBind(GPU *gpu,PHYSICAL_ADDRESS registers,ULONG length);
VOID GpuUnbind(GPU *gpu);
BOOLEAN GpuInterrupt(GPU *gpu,ULONG index);
VOID GpuDpc(GPU *gpu);
NTSTATUS GpuTimestamp(GPU *gpu,PULONGLONG counter);
ULONG GpuRead(PUCHAR base,ULONG offset);
VOID GpuWrite(PUCHAR base,ULONG offset,ULONG value);
VOID GpuWrite64(PUCHAR base,ULONG offset,ULONGLONG value);
NTSTATUS GpuPoll(PUCHAR base,ULONG offset,ULONG mask,ULONG value,ULONG timeout);
NTSTATUS GpuAllocate(GPU_BO *bo,ULONG size);
NTSTATUS GpuAllocateCached(GPU_BO *bo,ULONG size);
VOID GpuFree(GPU_BO *bo);
NTSTATUS GpuMap(GPU *gpu,ULONG vm,GPU_BO *bo,ULONGLONG address);
VOID GpuUnmap(GPU *gpu,ULONG vm,GPU_BO *bo);
NTSTATUS GpuMapRange(GPU *gpu,ULONG vm,ULONGLONG address,ULONGLONG size,GPU_BO *bo,ULONGLONG offset,BOOLEAN zero,BOOLEAN flush);
NTSTATUS GpuFlushMappings(GPU *gpu,ULONG vm);
NTSTATUS GpuFlushVaRange(GPU *gpu,ULONG vm,ULONGLONG startVa,ULONGLONG bytes);
NTSTATUS GpuMmuStart(GPU *gpu);
VOID GpuMmuStop(GPU *gpu);
NTSTATUS GpuPower(GPU *gpu,BOOLEAN enable);
NTSTATUS GpuDb(GPU *gpu,PCSTR name,PULONG address,PULONG auxiliary,PULONG length);
NTSTATUS GpuArc(GPU *gpu,PCSTR primary,PCSTR secondary,ULONG level,PULONG vote);
NTSTATUS GpuRscWrite(GPU *gpu,ULONG address,ULONG value);
#if defined(DADA_RENDER_ONLY) || defined(DADA_UNIFIED_GPU) || defined(QCDX_KM_8750)
extern PDRIVER_OBJECT DadaGpuDriverObject;
#define GPU_FIRMWARE_PATH(leaf) leaf
#else
#define GPU_FIRMWARE_PATH(leaf) L"\\SystemRoot\\System32\\drivers\\qcom-gpu\\" leaf
#endif
NTSTATUS GpuFirmware(PCWSTR name,PUCHAR *data,PULONG size);
VOID GpuFirmwareFreeCache(VOID);
VOID GpuSetUmdFirmwareDir(PCWSTR rawDir);
BOOLEAN GpuBuildUmdFirmwarePath(PCWSTR name, WCHAR *outBuf, SIZE_T outChars);
NTSTATUS GpuStart(GPU *gpu);
VOID GpuStop(GPU *gpu);
NTSTATUS GpuSubmit(GPU *gpu,GPU_BO *bo,ULONG offset,ULONG words);
NTSTATUS GpuSubmitBatch(GPU *gpu,const GPU_COMMAND *entries,ULONG count);
NTSTATUS GpuSubmitContextBatch(GPU *gpu,const GPU_COMMAND *entries,ULONG count,ULONGLONG cookie);
NTSTATUS GpuSubmitRootBatch(GPU *gpu,const GPU_IB *entries,ULONG count,ULONGLONG root,ULONGLONG cookie);
#ifdef QCDX_KM_8750
NTSTATUS GpuSubmitRootBatchRing(GPU *gpu,ULONG ring,const GPU_IB *entries,ULONG count,ULONGLONG root,ULONGLONG cookie,PULONGLONG outFence);
NTSTATUS GpuRestoreDefaultRoot(GPU *gpu,ULONGLONG targetRoot);
VOID GpuPreemptHandleRbbmIntDirql(GPU *gpu,ULONG rbbmIntStatus);
VOID GpuUpdateIfpcPwrupReg(GPU *gpu,ULONG reg,ULONG value);
VOID GpuPreemptRequestSync(GPU *gpu);
VOID GpuPreemptCheckTimeout(GPU *gpu);
static __forceinline ULONGLONG GpuRingCompletedFence(const GPU *g,ULONG ring) {
    if(!g || !g->Memory.Cpu || ring>=GPU_MAX_RINGS)return 0ULL;
    return *(volatile ULONGLONG *)(g->Memory.Cpu+GpuRingFenceOff(ring));
}
static __forceinline ULONGLONG GpuRingSubmittedFence(const GPU *g,ULONG ring) {
    if(!g || ring>=GPU_MAX_RINGS)return 0ULL;
    if(g->NrRings<=1u)return (ring==0u)?g->Submitted:0ULL;
    return (ULONGLONG)InterlockedCompareExchange64((volatile LONG64 *)&g->Rings[ring].Submitted,0,0);
}
static __forceinline ULONGLONG GpuTotalCompletedFences(const GPU *g) {
    if(!g || !g->Memory.Cpu)return 0ULL;
    ULONG n=(g->NrRings>1u && g->NrRings<=GPU_MAX_RINGS)?g->NrRings:1u;
    ULONGLONG total=0ULL;
    for(ULONG r=0u;r<n;r++)total+=GpuRingCompletedFence(g,r);
    return total;
}
static __forceinline BOOLEAN GpuAllRingsIdle(const GPU *g) {
    if(!g || !g->Memory.Cpu)return TRUE;
    ULONG n=(g->NrRings>1u && g->NrRings<=GPU_MAX_RINGS)?g->NrRings:1u;
    for(ULONG r=0u;r<n;r++) {
        if(GpuRingCompletedFence(g,r)<GpuRingSubmittedFence(g,r))return FALSE;
    }
    if(n>1u && InterlockedCompareExchange((volatile LONG *)&g->PreemptState,0,0)!=GPU_PREEMPT_NONE)return FALSE;
    return TRUE;
}
#endif
NTSTATUS GpuWait(GPU *gpu,ULONGLONG fence,ULONGLONG timeout);
VOID GpuSmc(ULONGLONG *registers);
NTSTATUS GpuGmuStart(GPU *gpu);
VOID GpuGmuStop(GPU *gpu);
#ifdef QCDX_KM_8750
NTSTATUS GpuGmuNotifyGpuStart(GPU *gpu);
BOOLEAN GpuGxIsOn(GPU *gpu);
NTSTATUS GpuOobSet(GPU *gpu,ULONG oobType);
VOID GpuOobClear(GPU *gpu,ULONG oobType);
NTSTATUS GpuFencedWrite(GPU *gpu,ULONG regWord,ULONG value,ULONG fenceMask);
NTSTATUS GpuWaitActiveTransitionEx(GPU *gpu,ULONG maxUs);
NTSTATUS GpuWaitActiveTransition(GPU *gpu);
NTSTATUS GpuIfpcSetActive(GPU *gpu,BOOLEAN active);
#endif
NTSTATUS GpuSetFrequency(GPU *gpu,ULONG index);
#ifdef QCDX_KM_8750
NTSTATUS GpuSetStandbyBw(GPU *gpu,BOOLEAN standby);
#endif
VOID GpuGovern(GPU *gpu);
LONG GpuTemperature(GPU *gpu);
#ifdef QCDX_KM_8750
LONG GpuCpuTemperature(GPU *gpu,LONG *perfMaxOut,LONG *primeMaxOut);
NTSTATUS GpuPerfCounterWriteSelect(GPU *gpu,ULONG pipe,ULONG selReg,ULONG countable);
NTSTATUS GpuPerfCounterRead(GPU *gpu,ULONG regLo,BOOLEAN doFlush,PULONG outLo,PULONG outHi);
#endif
static __forceinline ULONG Gr(GPU *g,ULONG word) { return GpuRead(g->Registers,word*4); }
static __forceinline VOID Gw(GPU *g,ULONG word,ULONG value) { GpuWrite(g->Registers,word*4,value); }
static __forceinline VOID Gw64(GPU *g,ULONG word,ULONGLONG value) { Gw(g,word,(ULONG)value);Gw(g,word+1,(ULONG)(value>>32)); }

#if defined(DADA_RENDER_ONLY) || defined(DADA_UNIFIED_GPU) || defined(QCDX_KM_8750)
#include "../dada-accelerators/gpu-render.h"
#define START_STAGE(stage) DadaRenderRecord(stage, STATUS_PENDING)
#else
#define START_STAGE(stage) ((void)0)
#endif
#include "gpu.h"
#include "regs.h"
#include "tables.h"
#include "context-protocol.h"

static ULONG Packet(ULONG op,ULONG count) {
    ULONG a=op,b=count;
    a^=a>>4;a^=a>>2;a^=a>>1;
    b^=b>>8;b^=b>>4;b^=b>>2;b^=b>>1;
    return 0x70000000|(op<<16)|count|((~a&1)<<23)|((~b&1)<<15);
}
static VOID Emit(GPU *g,ULONG value) {
    ((PULONG)g->Ring.Cpu)[g->WriteIndex++&8191]=value;
}
static VOID Flush(GPU *g) {
    KeMemoryBarrier();
#ifdef QCDX_KM_8750
    (VOID)GpuFencedWrite(g,REG_A6XX_CP_RB_WPTR,g->WriteIndex&8191,1u);
#else
    Gw(g,REG_A6XX_CP_RB_WPTR,g->WriteIndex&8191);
#endif
}
static NTSTATUS Idle(GPU *g) {
    Flush(g);
    return GpuPoll(g->Registers,REG_A6XX_CP_RB_RPTR*4,8191,g->WriteIndex&8191,1000000);
}
#ifdef QCDX_KM_8750
static __forceinline GPU_BO *RingBo(GPU *g,ULONG ring) {
    return (ring==0u)?&g->Ring:&g->Rings[ring].Ring;
}
static __forceinline VOID EmitRingWord(GPU *g,ULONG ring,PULONG w,ULONG value) {
    ((PULONG)RingBo(g,ring)->Cpu)[(*w)++ & GPU_RING_MASK]=value;
}
static VOID EmitPseudoRegAndAmble(GPU *g,ULONG ring,PULONG w,ULONGLONG root,BOOLEAN updateScratch) {
    ULONGLONG recVa=g->Rings[ring].PreemptRecord.Address;
    ULONGLONG smmuScratchVa=recVa+GPU_PREEMPT_SMMU_SCRATCH_OFF;
    ULONGLONG nonPrivVa=recVa+GPU_PREEMPT_NONPRIV_OFF;
    ULONGLONG counterVa=recVa+GPU_PREEMPT_COUNTER_OFF;
    ULONGLONG postVa=g->PreemptPostamble.Address;
    if(updateScratch && g->Rings[ring].PreemptRecord.Cpu) {
        PUCHAR sc=g->Rings[ring].PreemptRecord.Cpu+GPU_PREEMPT_SMMU_SCRATCH_OFF;
        ((PULONG)sc)[0]=GPU_SMMU_INFO_MAGIC;
        ((PULONG)sc)[1]=0u;
        ((PULONGLONG)(sc+8))[0]=root?root:g->Vm[0].Tables.Physical;
        KeMemoryBarrier();
    }
    if(postVa) {
        EmitRingWord(g,ring,w,Packet(CP_THREAD_CONTROL,1u));EmitRingWord(g,ring,w,1u);
        EmitRingWord(g,ring,w,Packet(CP_SET_AMBLE,3u));
        EmitRingWord(g,ring,w,(ULONG)postVa);
        EmitRingWord(g,ring,w,(ULONG)(postVa>>32));
        EmitRingWord(g,ring,w,(GPU_PREEMPT_POSTAMBLE_DWORDS & 0xFFFFFu)|(GPU_AMBLE_TYPE_KMD<<20));
    }
    /* Emit CP_SET_PSEUDO_REG on BOTH (BR+BV) with valid non-zero addresses for all 4 slots,
     * matching .151 single-ring compatibility with Qualcomm Windows D3D11/D3D12 DIRECT UMDs. */
    EmitRingWord(g,ring,w,Packet(CP_THREAD_CONTROL,1u));EmitRingWord(g,ring,w,3u);
    EmitRingWord(g,ring,w,Packet(CP_SET_PSEUDO_REG,12u));
    EmitRingWord(g,ring,w,0u);EmitRingWord(g,ring,w,(ULONG)smmuScratchVa);EmitRingWord(g,ring,w,(ULONG)(smmuScratchVa>>32)&0x1FFFFu);
    EmitRingWord(g,ring,w,1u);EmitRingWord(g,ring,w,(ULONG)recVa);EmitRingWord(g,ring,w,(ULONG)(recVa>>32)&0x1FFFFu);
    EmitRingWord(g,ring,w,3u);EmitRingWord(g,ring,w,(ULONG)nonPrivVa);EmitRingWord(g,ring,w,(ULONG)(nonPrivVa>>32)&0x1FFFFu);
    EmitRingWord(g,ring,w,4u);EmitRingWord(g,ring,w,(ULONG)counterVa);EmitRingWord(g,ring,w,(ULONG)(counterVa>>32)&0x1FFFFu);
}
static VOID EmitYield(GPU *g,ULONG ring,PULONG w) {
    /* Linux a6xx/a8xx yield payload (0, 0, 1, 0) — verified with 22,480 IFPC collapses in .243. */
    EmitRingWord(g,ring,w,Packet(CP_CONTEXT_SWITCH_YIELD,4u));
    EmitRingWord(g,ring,w,0u);
    EmitRingWord(g,ring,w,0u);
    EmitRingWord(g,ring,w,1u);
    EmitRingWord(g,ring,w,0u);
}
static __forceinline ULONG PreemptEnterAperture0(GPU *g) {
    ULONG prev = Gr(g, REG_A8XX_CP_APERTURE_CNTL_HOST);
    if (prev != 0u) {
        Gw(g, REG_A8XX_CP_APERTURE_CNTL_HOST, 0u);
        (VOID)Gr(g, REG_A8XX_CP_APERTURE_CNTL_HOST);
    }
    return prev;
}
static __forceinline VOID PreemptLeaveAperture0(GPU *g, ULONG prev) {
    if (prev != 0u) {
        Gw(g, REG_A8XX_CP_APERTURE_CNTL_HOST, prev);
        (VOID)Gr(g, REG_A8XX_CP_APERTURE_CNTL_HOST);
    }
}
static VOID PreemptIrqDirql(GPU *g);
static BOOLEAN PreemptTriggerDirql(PVOID context) {
    GPU *g=(GPU *)context;
    if(!g || !g->Online || g->Fault || g->NrRings<=1u || !g->Memory.Cpu)return TRUE;
    LONG curState=InterlockedCompareExchange(&g->PreemptState,0,0);
    if(curState==GPU_PREEMPT_TRIGGERED) {
        /* If hardware already cleared STOP (missed/coalesced CP_SW IRQ), complete immediately.
         * Never complete while STOP is still 1 (a delayed CP_SW from a prior inline switch may still be latched). */
        if(!GpuGxIsOn(g) || (Gr(g,REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u)!=0u)return TRUE;
        ULONG prevAp0=PreemptEnterAperture0(g);
        ULONG sw0=Gr(g,REG_A8XX_CP_CONTEXT_SWITCH_CNTL);
        if(!(sw0 & GPU_CTX_SW_CNTL_STOP)) {
            ULONG int0=Gr(g,REG_A8XX_RBBM_INT_0_STATUS);
            if(int0 & A8XX_RBBM_INT_0_CP_SW) {
                Gw(g,REG_A8XX_RBBM_INT_CLEAR_CMD,A8XX_RBBM_INT_0_CP_SW);
            }
            PreemptLeaveAperture0(g,prevAp0);
            InterlockedIncrement64(&g->PreemptRecoveredCount);
            PreemptIrqDirql(g);
            return TRUE;
        }
        PreemptLeaveAperture0(g,prevAp0);
        return TRUE;
    }
    if(curState!=GPU_PREEMPT_NONE)return TRUE;
    KeMemoryBarrier();
    ULONGLONG memFence[GPU_MAX_RINGS]={0};
    ULONGLONG submitted[GPU_MAX_RINGS]={0};
    ULONG rptr[GPU_MAX_RINGS]={0};
    ULONG wptr[GPU_MAX_RINGS]={0};
    ULONG n=g->NrRings;
    if(n>GPU_MAX_RINGS)n=GPU_MAX_RINGS;
    for(ULONG r=0u;r<n;r++) {
        memFence[r]=*(volatile ULONGLONG *)(g->Memory.Cpu+GpuRingFenceOff(r));
        ULONGLONG hp=(ULONGLONG)InterlockedCompareExchange64(&g->Rings[r].HeadPacked,0,0);
        wptr[r]=(ULONG)((hp>>32) & GPU_RING_MASK);
        submitted[r]=(hp & 0xFFFFFFFFULL);
        rptr[r]=(*(volatile ULONG *)(g->Memory.Cpu+GpuRingRptrOff(r))) & GPU_RING_MASK;
    }
    ULONG cur=g->CurRing;
    if(cur>=n)cur=0u;
    ULONG best=GpuSelectNextRingPure(n,cur,memFence,submitted,rptr,wptr);
    /* Anti-starvation aging (50 ms): if a lower-priority ring has pending work waiting
     * >= 50 ms without running while higher-priority rings keep busy (e.g. 144Hz DWM + WGC
     * starving RB2 normal apps), promote the oldest starved ring for one turn so no ring
     * can ever hit the 2-second WDDM ResetHwEngine timeout. */
    ULONGLONG nowAge=KeQueryInterruptTime();
    ULONG starved=n;
    ULONGLONG oldestWait=0ULL;
    for(ULONG r=0u;r<n;r++) {
        BOOLEAN hasWork=(memFence[r]<submitted[r]) || (r!=cur && (wptr[r]!=rptr[r]));
        if(!hasWork || r==cur) {
            g->Rings[r].WaitStartTime=0ULL;
        } else {
            if(!g->Rings[r].WaitStartTime) g->Rings[r].WaitStartTime=nowAge;
            if(best<n && r>best && nowAge>=g->Rings[r].WaitStartTime) {
                ULONGLONG waited=nowAge-g->Rings[r].WaitStartTime;
                if(waited>=500000ULL && waited>oldestWait) {
                    oldestWait=waited;
                    starved=r;
                }
            }
        }
    }
    if(starved<n) best=starved;
    if(best>=n || best==cur) {
        InterlockedExchange(&g->RingSwitchPending,0);
        g->RingSwitchWaitStart=0ULL;
        if(wptr[cur]!=g->Rings[cur].HwWptr) {
            KeMemoryBarrier();
            /* Fenced CP_RB_WPTR write wakes GX cleanly from IFPC without touching CP_APERTURE_CNTL_HOST */
            (VOID)GpuFencedWrite(g,REG_A6XX_CP_RB_WPTR,wptr[cur],1u);
            g->Rings[cur].HwWptr=wptr[cur];
            g->Rings[cur].HwSubmitted=submitted[cur];
        }
        return TRUE;
    }
    /* Guard against hardware still clearing STOP from a prior transition.
     * Assert PREEMPT_KEEPALIVE (0x1F7E5) BEFORE touching any GX register so GX cannot collapse
     * mid-check; if GX is already collapsed or fenced, STOP cannot be asserted. */
    BOOLEAN heldPreemptKeepalive=FALSE;
    if(GpuGxIsOn(g)) {
        Gw(g,REG_A8XX_GMU_PWR_COL_PREEMPT_KEEPALIVE,1u);
        (VOID)Gr(g,REG_A8XX_GMU_PWR_COL_PREEMPT_KEEPALIVE);
        heldPreemptKeepalive=TRUE;
        if((Gr(g,REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u)==0u && GpuGxIsOn(g)) {
            ULONG prevApChk=PreemptEnterAperture0(g);
            BOOLEAN stopBusy=(Gr(g,REG_A8XX_CP_CONTEXT_SWITCH_CNTL) & GPU_CTX_SW_CNTL_STOP) != 0u;
            PreemptLeaveAperture0(g,prevApChk);
            if(stopBusy) {
                Gw(g,REG_A8XX_GMU_PWR_COL_PREEMPT_KEEPALIVE,0u);
                InterlockedExchange(&g->RingSwitchPending,1);
                return TRUE;
            }
        }
    }
    /* Drain-to-Idle Multi-Ring (PreemptLevel == 0): never arm STOP=1 while cur ring is still
     * mid-IB1 (avoids Adreno 830 SQE 0x0211 BR/BV deadlock with Qualcomm D3D11/WGC UMDs).
     * Instead freeze CP_RB_WPTR on cur so it drains its already-pushed batch (~0.3..3 ms), then
     * switch cur->best at 100% hardware idle (rptr==HwWptr && memFence>=HwSubmitted) in ~4 us! */
    BOOLEAN curFenceDone=(memFence[cur]>=g->Rings[cur].HwSubmitted);
    if(curFenceDone && rptr[cur]!=g->Rings[cur].HwWptr) {
        for(ULONG sp=0u; sp<15u && rptr[cur]!=g->Rings[cur].HwWptr; sp++) {
            KeStallExecutionProcessor(2);
            rptr[cur]=(*(volatile ULONG *)(g->Memory.Cpu+GpuRingRptrOff(cur))) & GPU_RING_MASK;
        }
    }
    BOOLEAN curDrained=curFenceDone && (rptr[cur]==g->Rings[cur].HwWptr);
    if(g->PreemptLevel==0u && !curDrained) {
        if(!g->RingSwitchWaitStart) g->RingSwitchWaitStart=nowAge;
        if(nowAge>=g->RingSwitchWaitStart && (nowAge-g->RingSwitchWaitStart)<1000000ULL) {
            if(heldPreemptKeepalive)Gw(g,REG_A8XX_GMU_PWR_COL_PREEMPT_KEEPALIVE,0u);
            InterlockedExchange(&g->RingSwitchPending,1);
            return TRUE;
        }
    }
    InterlockedExchange(&g->RingSwitchPending,0);
    g->RingSwitchWaitStart=0ULL;
    /* Prepare target ring's SMMU_INFO (live TTBR0 from memstore) and PreemptRecord wptr */
    ULONGLONG ttbr0=*(volatile ULONGLONG *)(g->Memory.Cpu+GpuRingTtbr0Off(best));
    if(!ttbr0)ttbr0=g->Vm[0].Tables.Physical;
    ULONG ctxIdr=*(volatile ULONG *)(g->Memory.Cpu+GpuRingCtxIdrOff(best));
    GPU_SMMU_INFO *smmu=(GPU_SMMU_INFO *)g->Rings[best].SmmuInfo.Cpu;
    GPU_PREEMPT_RECORD *rec=(GPU_PREEMPT_RECORD *)g->Rings[best].PreemptRecord.Cpu;
    if(!smmu || !rec) {
        if(heldPreemptKeepalive)Gw(g,REG_A8XX_GMU_PWR_COL_PREEMPT_KEEPALIVE,0u);
        return TRUE;
    }
    smmu->Ttbr0=ttbr0;
    smmu->ContextIdr=ctxIdr;
    rec->Wptr=wptr[best];
    g->Rings[best].HwWptr=wptr[best];
    g->Rings[best].HwSubmitted=submitted[best];

    BOOLEAN wantPostamble=(InterlockedCompareExchange(&g->PerfCtrActiveCount,0,0)==0);
    if(g->PreemptPostamble.Cpu && wantPostamble!=g->PostambleEnabled) {
        (VOID)GpuBuildPreemptPostamble((GPU_U32 *)g->PreemptPostamble.Cpu,
                                       GPU_PREEMPT_POSTAMBLE_SIZE/4u,wantPostamble?1:0);
        g->PostambleEnabled=wantPostamble;
    }
    KeMemoryBarrier();

    /* Keep GX powered during preemption (posted-write readback), then wake GX via fenced write to
     * 0x8C3 + active transition wait (exact match to Xiaomi 15 kgsl gen8_preemption_trigger 0x66400). */
    if(!heldPreemptKeepalive) {
        Gw(g,REG_A8XX_GMU_PWR_COL_PREEMPT_KEEPALIVE,1u);
        (VOID)Gr(g,REG_A8XX_GMU_PWR_COL_PREEMPT_KEEPALIVE);
    }
    ULONGLONG privAddr=g->Rings[best].PreemptRecord.Address;
    ULONGLONG nonPrivAddr=privAddr+GPU_PREEMPT_NONPRIV_OFF;
    ULONGLONG smmuAddr=g->Rings[best].SmmuInfo.Address;
    (VOID)GpuFencedWrite(g,REG_A8XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE,(ULONG)privAddr,2u);
    /* Bound DIRQL active-transition wait to 2 ms and verify AHB fence [1:0] == 0 before touching
     * CP_APERTURE_CNTL_HOST (0x81C, outside FENCE_RANGE_0); defer to worker if GX is still waking. */
    NTSTATUS wakeSt=GpuWaitActiveTransitionEx(g,2000u);
    for(ULONG fw=0u;fw<100u && (Gr(g,REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u)!=0u;fw++)KeStallExecutionProcessor(5);
    if(!NT_SUCCESS(wakeSt) || (Gr(g,REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u)!=0u || !GpuGxIsOn(g)) {
        Gw(g,REG_A8XX_GMU_PWR_COL_PREEMPT_KEEPALIVE,0u);
        InterlockedExchange(&g->RingSwitchPending,1);
        return TRUE;
    }
    ULONG prevAp=PreemptEnterAperture0(g);
    if(prevAp!=0u) {
        (VOID)GpuFencedWrite(g,REG_A8XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE,(ULONG)privAddr,2u);
    }
    (VOID)GpuFencedWrite(g,REG_A8XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE+1u,(ULONG)(privAddr>>32),2u);
    (VOID)GpuFencedWrite(g,REG_A8XX_CP_CONTEXT_SWITCH_SMMU_INFO,(ULONG)smmuAddr,2u);
    (VOID)GpuFencedWrite(g,REG_A8XX_CP_CONTEXT_SWITCH_SMMU_INFO+1u,(ULONG)(smmuAddr>>32),2u);
    (VOID)GpuFencedWrite(g,REG_A8XX_CP_CONTEXT_SWITCH_NON_PRIV_RESTORE,(ULONG)nonPrivAddr,2u);
    (VOID)GpuFencedWrite(g,REG_A8XX_CP_CONTEXT_SWITCH_NON_PRIV_RESTORE+1u,(ULONG)(nonPrivAddr>>32),2u);
    g->NextRing=best;
    g->PreemptTriggerTime=KeQueryInterruptTime();
    InterlockedExchange(&g->PreemptState,GPU_PREEMPT_TRIGGERED);
    InterlockedIncrement64(&g->PreemptTriggerCount);

    BOOLEAN curIdle=curDrained || ((memFence[cur]>=submitted[cur]) && (rptr[cur]==wptr[cur])) ||
                    (rptr[cur]==g->Rings[cur].HwWptr);
    ULONG effLevel = GpuSelectPreemptLevelPure(g->PreemptLevel, cur);
    int skipSr = g->PreemptSkipSaveRestore ? 1 : 0;
    ULONG cntl = GpuBuildPreemptCntl(effLevel, (effLevel >= 1u) ? 1 : 0, skipSr);
    /* Clear any stale CP_SW bit left over from a prior inline-completed switch before arming STOP */
    Gw(g,REG_A8XX_RBBM_INT_CLEAR_CMD,A8XX_RBBM_INT_0_CP_SW);
    KeMemoryBarrier();
    (VOID)GpuFencedWrite(g,REG_A8XX_CP_CONTEXT_SWITCH_CNTL,cntl,2u);
    ULONG swAfter=Gr(g,REG_A8XX_CP_CONTEXT_SWITCH_CNTL);
    if(curIdle) {
        /* Switching away from an already-idle ring completes in a few microseconds on A830
         * (often without raising CP_SW under Level-0). Poll briefly up to 60 us in DIRQL so
         * RB0<->RB1 switches complete immediately instead of waiting for worker fallback. */
        for(ULONG spin=0u; spin<30u && (swAfter & GPU_CTX_SW_CNTL_STOP); spin++) {
            KeStallExecutionProcessor(2);
            swAfter=Gr(g,REG_A8XX_CP_CONTEXT_SWITCH_CNTL);
        }
        if(!(swAfter & GPU_CTX_SW_CNTL_STOP)) {
            ULONG intAfter=Gr(g,REG_A8XX_RBBM_INT_0_STATUS);
            if(intAfter & A8XX_RBBM_INT_0_CP_SW) {
                Gw(g,REG_A8XX_RBBM_INT_CLEAR_CMD,A8XX_RBBM_INT_0_CP_SW);
            }
            PreemptLeaveAperture0(g,prevAp);
            PreemptIrqDirql(g);
            return TRUE;
        }
    }
    PreemptLeaveAperture0(g,prevAp);
    return TRUE;
}
static VOID PreemptIrqDirql(GPU *g) {
    if(InterlockedCompareExchange(&g->PreemptState,GPU_PREEMPT_TRIGGERED,GPU_PREEMPT_TRIGGERED)!=GPU_PREEMPT_TRIGGERED) {
        return;
    }
    ULONG prevAp=PreemptEnterAperture0(g);
    ULONG status=Gr(g,REG_A8XX_CP_CONTEXT_SWITCH_CNTL);
    if(status & GPU_CTX_SW_CNTL_STOP) {
        /* Spurious/delayed CP_SW from a prior inline-completed switch while the next switch
         * is still in progress: ignore and wait for STOP to clear (real hangs hit 2000 ms timeout). */
        PreemptLeaveAperture0(g,prevAp);
        return;
    }
    ULONGLONG now=KeQueryInterruptTime();
    ULONGLONG dt=(now>=g->PreemptTriggerTime)?(now-g->PreemptTriggerTime):0ULL;
    InterlockedIncrement64(&g->PreemptCompleteCount);
    InterlockedExchangeAdd64(&g->PreemptTotal100ns,(LONG64)dt);
    InterlockedExchange64(&g->LastPreempt100ns,(LONG64)dt);
    LONG64 prevMax=InterlockedCompareExchange64(&g->PreemptMax100ns,0,0);
    while((LONG64)dt>prevMax) {
        LONG64 seen=InterlockedCompareExchange64(&g->PreemptMax100ns,(LONG64)dt,prevMax);
        if(seen==prevMax)break;
        prevMax=seen;
    }
    ULONG next=g->NextRing;
    if(next<g->NrRings)g->CurRing=next;
    g->NextRing=GPU_MAX_RINGS;

    ULONG cur=g->CurRing;
    g->Rings[cur].WaitStartTime=0ULL;
    ULONGLONG hp=(ULONGLONG)InterlockedCompareExchange64(&g->Rings[cur].HeadPacked,0,0);
    ULONG curW=(ULONG)((hp>>32) & GPU_RING_MASK);
    ULONGLONG curSub=(hp & 0xFFFFFFFFULL);
    /* Unconditionally kick CP_RB_WPTR after context switch completes (matches Linux mainline
     * a6xx_preempt_irq -> a6xx_flush). Never skip based on HwWptr: if SQE restores a ring
     * before WC rec->Wptr is visible to CP fetch, skipping CP_RB_WPTR leaves the ring stalled
     * until WDDM ResetHwEngine fires 2 s later. */
    KeMemoryBarrier();
    (VOID)GpuFencedWrite(g,REG_A6XX_CP_RB_WPTR,curW,1u);
    (VOID)Gr(g,REG_A6XX_CP_RB_WPTR);
    g->Rings[cur].HwWptr=curW;
    g->Rings[cur].HwSubmitted=curSub;
    InterlockedExchange(&g->PreemptState,GPU_PREEMPT_NONE);
    PreemptLeaveAperture0(g,prevAp);
    Gw(g,REG_A8XX_GMU_PWR_COL_PREEMPT_KEEPALIVE,0u);

    /* Re-evaluate immediately in case higher-priority work arrived or curRing drained */
    (VOID)PreemptTriggerDirql(g);
}
VOID GpuPreemptHandleRbbmIntDirql(GPU *g,ULONG rbbmIntStatus) {
    if(!g || !g->Online || g->NrRings<=1u)return;
    if(rbbmIntStatus & A8XX_RBBM_INT_0_CP_SW) {
        PreemptIrqDirql(g);
    }
    if(rbbmIntStatus & A8XX_RBBM_INT_0_CP_CACHE_FLUSH_TS) {
        (VOID)PreemptTriggerDirql(g);
    }
}
VOID GpuPreemptRequestSync(GPU *g) {
    if(!g || !g->Online || g->Fault || g->NrRings<=1u)return;
    if(g->SyncExec) {
        (VOID)g->SyncExec(g->Host,PreemptTriggerDirql,g);
    } else {
        (VOID)PreemptTriggerDirql(g);
    }
}
static BOOLEAN PreemptTimeoutDirql(PVOID context) {
    GPU *g=(GPU *)context;
    if(!g || !g->Online || g->Fault || g->NrRings<=1u)return TRUE;
    if(InterlockedCompareExchange(&g->PreemptState,0,0)!=GPU_PREEMPT_TRIGGERED)return TRUE;
    if(!GpuGxIsOn(g) || (Gr(g,REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u)!=0u)return TRUE;
    ULONG prevAp=PreemptEnterAperture0(g);
    ULONG rbbmInt=Gr(g,REG_A8XX_RBBM_INT_0_STATUS);
    ULONG swCntl=Gr(g,REG_A8XX_CP_CONTEXT_SWITCH_CNTL);
    /* Self-heal missed/coalesced CP_SW interrupt only after hardware has cleared STOP */
    if(!(swCntl & GPU_CTX_SW_CNTL_STOP)) {
        if(rbbmInt & A8XX_RBBM_INT_0_CP_SW) {
            Gw(g,REG_A8XX_RBBM_INT_CLEAR_CMD,A8XX_RBBM_INT_0_CP_SW);
        }
        PreemptLeaveAperture0(g,prevAp);
        InterlockedIncrement64(&g->PreemptRecoveredCount);
        PreemptIrqDirql(g);
        return TRUE;
    }
    ULONGLONG limit100ns=(ULONGLONG)(g->PreemptTimeoutMs?g->PreemptTimeoutMs:2000u)*10000ULL;
    ULONGLONG now=KeQueryInterruptTime();
    if(now>=g->PreemptTriggerTime && (now-g->PreemptTriggerTime)>=limit100ns) {
        g->PreemptLastTimeoutCntl=swCntl;
        g->PreemptLastTimeoutRbbm=rbbmInt;
        g->PreemptLastTimeoutLevelSt=Gr(g,REG_A8XX_CP_CONTEXT_SWITCH_LEVEL_STATUS);
        InterlockedIncrement64(&g->PreemptTimeoutCount);
        InterlockedExchange(&g->PreemptState,GPU_PREEMPT_FAULTED);
        Gw(g,REG_A8XX_GMU_PWR_COL_PREEMPT_KEEPALIVE,0u);
        g->Fault=(ULONG)STATUS_IO_TIMEOUT;
    }
    PreemptLeaveAperture0(g,prevAp);
    return TRUE;
}
VOID GpuPreemptCheckTimeout(GPU *g) {
    if(!g || !g->Online || g->Fault || g->NrRings<=1u)return;
    LONG st=InterlockedCompareExchange(&g->PreemptState,0,0);
    if(st==GPU_PREEMPT_NONE) {
        BOOLEAN needSwitch=(InterlockedCompareExchange(&g->RingSwitchPending,0,0)!=0);
        if(!needSwitch && g->Memory.Cpu) {
            ULONG n=g->NrRings;
            if(n>GPU_MAX_RINGS)n=GPU_MAX_RINGS;
            ULONG cur=g->CurRing;
            for(ULONG r=0u;r<n;r++) {
                if(r==cur)continue;
                ULONGLONG mf=*(volatile ULONGLONG *)(g->Memory.Cpu+GpuRingFenceOff(r));
                ULONGLONG sub=(ULONGLONG)InterlockedCompareExchange64(&g->Rings[r].Submitted,0,0);
                if(mf<sub) { needSwitch=TRUE; break; }
            }
        }
        if(needSwitch) {
            GpuPreemptRequestSync(g);
        }
        return;
    }
    if(st!=GPU_PREEMPT_TRIGGERED)return;
    /* Probe hardware after 500 us to recover any missed CP_SW IRQ immediately instead of
     * stalling 3D/DWM/streaming pipelines for 20..30 ms (real TDR timeout remains 2000 ms). */
    ULONGLONG now=KeQueryInterruptTime();
    if(now<g->PreemptTriggerTime || (now-g->PreemptTriggerTime)<5000ULL)return;
    if(g->SyncExec) {
        (VOID)g->SyncExec(g->Host,PreemptTimeoutDirql,g);
    } else {
        (VOID)PreemptTimeoutDirql(g);
    }
}
#endif
NTSTATUS GpuWait(GPU *g,ULONGLONG fence,ULONGLONG timeout) {
    if(fence>g->Submitted || timeout>100000000)return STATUS_INVALID_PARAMETER;
    if(!fence)return STATUS_SUCCESS;
    if(!g->Memory.Cpu)return STATUS_DEVICE_NOT_READY;
    ULONGLONG end=KeQueryInterruptTime()+timeout;
    do {
        KeMemoryBarrier();
        if(*(volatile ULONGLONG *)g->Memory.Cpu>=fence)return STATUS_SUCCESS;
        if(g->Fault)return (NTSTATUS)g->Fault;
        LARGE_INTEGER delay;delay.QuadPart=-1000;
        KeWaitForSingleObject(&g->Event,Executive,KernelMode,FALSE,&delay);
    } while(KeQueryInterruptTime()<end);
    return STATUS_IO_TIMEOUT;
}
static VOID Fence(GPU *g) {
    /* Linux a7xx_submit (also used by A8xx): retire BV before BR's
       CACHE_CLEAN timestamp. Neither pipe requires CP_WAIT_FOR_IDLE. */
    ULONG sequence=(ULONG)++g->Submitted;
    Emit(g,Packet(CP_THREAD_CONTROL,1));Emit(g,1);
    Emit(g,Packet(CP_EVENT_WRITE,1));Emit(g,0x18);
    Emit(g,Packet(CP_EVENT_WRITE,1));Emit(g,0x19);
    Emit(g,Packet(CP_THREAD_CONTROL,1));Emit(g,2);
    Emit(g,Packet(CP_EVENT_WRITE,4));Emit(g,0x31|(1u<<27));
    Emit(g,(ULONG)(g->Memory.Address+8));Emit(g,(ULONG)((g->Memory.Address+8)>>32));Emit(g,sequence);
    Emit(g,Packet(CP_THREAD_CONTROL,1));Emit(g,1);
    Emit(g,Packet(0x14,4));Emit(g,0);
    Emit(g,(ULONG)(g->Memory.Address+8));Emit(g,(ULONG)((g->Memory.Address+8)>>32));Emit(g,sequence);
    Emit(g,Packet(CP_EVENT_WRITE,4));Emit(g,0x31|(1u<<27)|(1u<<31));
    Emit(g,(ULONG)g->Memory.Address);Emit(g,(ULONG)(g->Memory.Address>>32));Emit(g,sequence);
    Emit(g,Packet(CP_THREAD_CONTROL,1));Emit(g,3);
    Flush(g);
}
NTSTATUS GpuSubmit(GPU *g,GPU_BO *bo,ULONG offset,ULONG words) {
    GPU_COMMAND entry={bo,offset,words};
    return GpuSubmitBatch(g,&entry,1);
}
NTSTATUS GpuSubmitBatch(GPU *g,const GPU_COMMAND *entries,ULONG count) {
    return GpuSubmitContextBatch(g,entries,count,0);
}
NTSTATUS GpuSubmitContextBatch(GPU *g,const GPU_COMMAND *entries,ULONG count,ULONGLONG cookie) {
    if(g->Fault)return (NTSTATUS)g->Fault;
    if(!g->Online || !entries || !count || count>GPU_MAX_COMMANDS)return STATUS_INVALID_PARAMETER;
    GPU_IB ibs[GPU_MAX_COMMANDS];
    for(ULONG i=0;i<count;i++) {
        const GPU_COMMAND *s=entries+i;
        if(!s->Buffer || !s->Words || s->Words>0xFFFFF || (s->Offset&3))return STATUS_INVALID_PARAMETER;
        GPU_BO *bo=s->Buffer;
        if(!bo->Mdl || !bo->Address || s->Offset>bo->Size || s->Words>(bo->Size-s->Offset)/4)return STATUS_INVALID_PARAMETER;
        ibs[i].Address=bo->Address+s->Offset;ibs[i].Words=s->Words;
    }
    return GpuSubmitRootBatch(g,ibs,count,0,cookie);
}
#ifdef QCDX_KM_8750
static NTSTATUS SubmitRootBatchMultiRing(GPU *g,ULONG ring,const GPU_IB *entries,ULONG count,
                                         ULONGLONG root,ULONGLONG cookie,PULONGLONG outFence) {
    if(ring>=g->NrRings || ring>=GPU_MAX_RINGS)return STATUS_INVALID_PARAMETER;
    KIRQL old;KeAcquireSpinLock(&g->RingLock,&old);
    GPU_RING *rb=&g->Rings[ring];
    GPU_BO *rbo=RingBo(g,ring);
    if(!g->Online || !rbo->Mdl || !rbo->Cpu || !g->Memory.Mdl || !g->Memory.Cpu ||
       !rb->PreemptRecord.Cpu || !rb->SmmuInfo.Cpu) {
        KeReleaseSpinLock(&g->RingLock,old);return STATUS_DEVICE_NOT_READY;
    }
    ULONG curW=(ULONG)rb->WriteIndex;
    ULONG read=(*(volatile ULONG *)(g->Memory.Cpu+GpuRingRptrOff(ring))) & GPU_RING_MASK;
    ULONG space=(read-curW-1u) & GPU_RING_MASK;
    ULONGLONG defaultRoot=g->Vm[0].Tables.Physical;if(!root)root=defaultRoot;
    if(!root || (root&4095) || (root>>44)){KeReleaseSpinLock(&g->RingLock,old);return STATUS_INVALID_PARAMETER;}
    BOOLEAN changed=root!=(rb->LastRoot?rb->LastRoot:defaultRoot);
    BOOLEAN switched=(!rb->LastContextValid || cookie!=rb->LastContextCookie);
    ULONGLONG fenceAddr=g->Memory.Address+GpuRingFenceOff(ring);
    ULONGLONG bvFenceAddr=g->Memory.Address+GpuRingBvFenceOff(ring);
    ULONGLONG ttbrStoreAddr=g->Memory.Address+GpuRingTtbr0Off(ring);
    ULONGLONG prevSub=(ULONGLONG)rb->Submitted;
    GPU_U32 contextWords[GPU_PAGETABLE_PREAMBLE_MAX_WORDS];
    if(changed)InterlockedIncrement(&g->SubChangedProc);
    else if(switched)InterlockedIncrement(&g->SubSwitchedSameProc);
    else InterlockedIncrement(&g->SubSameCtx);
    ULONG n=changed?GpuBuildPageTablePreambleFull(contextWords,RTL_NUMBER_OF(contextWords),
                                                  fenceAddr,(ULONG)prevSub,root,
                                                  g->PerfCtrActiveCount==0,ttbrStoreAddr,(ULONG)cookie):
        switched?GpuBuildContextPreamble(contextWords,RTL_NUMBER_OF(contextWords),
                                         g->EnableFastCtxSwitch?0ULL:fenceAddr,
                                         g->EnableFastCtxSwitch?0u:(ULONG)prevSub):0u;
    if((changed || switched) && !n){KeReleaseSpinLock(&g->RingLock,old);return STATUS_INVALID_PARAMETER;}
    if(space<4u*count+440u+n || prevSub>=MAXULONG-1u){KeReleaseSpinLock(&g->RingLock,old);return STATUS_DEVICE_BUSY;}

    ULONG w=curW;
    EmitRingWord(g,ring,&w,Packet(CP_THREAD_CONTROL,1u));
    EmitRingWord(g,ring,&w,g->EnableFastCtxSwitch?3u:0x80000003u);
    EmitRingWord(g,ring,&w,Packet(CP_SET_MARKER,1u));EmitRingWord(g,ring,&w,GPU_MARKER_IFPC_DISABLE);
    for(ULONG i=0;i<n;i++)EmitRingWord(g,ring,&w,contextWords[i]);
    if(switched || changed) {
        static const ULONG kBothZeroRegs[]={
            0x8100u,
            0x9805u,0x9806u,0x9807u,0x9808u,0x9809u,0x980Au,
            0xA000u,
            0xAB0Au,0xAB0Bu,0xAB0Cu,0xAB0Du,0xAB0Eu,0xAB0Fu,0xAB10u,0xAB11u,
            0xAB12u,0xAB13u,0xAB14u,0xAB15u,0xAB16u,0xAB17u,0xAB18u,0xAB19u,
            0xA800u,0xA81Cu,0xA81Du,0xA81Eu,0xA81Fu,0xA820u,0xA824u,0xA825u,
            0xA834u,0xA835u,0xA836u,0xA837u,0xA838u,0xA83Du,
            0xA85Cu,0xA85Du,0xA85Eu,0xA85Fu,0xA860u,0xA865u,
            0xA88Du,0xA88Eu,0xA88Fu,0xA890u,0xA891u,0xA896u,
        };
        static const struct { ULONG Reg, Val; } kBothRestorePairs[]={
            {0xB309u,0x000000ECu},
            {0xAB00u,0x00000001u},
            {0xB302u,0u},{0xB303u,0u},
            {0x980Bu,0u},
            {0x810Bu,0x00000002u},
            {0x8204u,0u},
            {0x820Au,0x00100010u},{0x820Bu,0x00000010u},
            {0x8231u,0x30000000u},
            {0x8824u,0u},{0x8825u,0u},{0x8826u,0u},
            {0x88D8u,0u},{0x88D9u,0u},{0x88DCu,0u},{0x88DDu,0u},
            {0x8903u,0u},{0x8904u,0u},
            {0x930Fu,0x00000005u},{0x9B01u,0x00000005u},
            {0x9B0Cu,0u},{0x9B15u,0xFFFFFFFFu},
            {0xA009u,0u},{0xA090u,0u},
            {0xA821u,0u},{0xA839u,0u},{0xA861u,0u},{0xA892u,0u},
        };
        static const ULONG kBrZeroRegs[]={
            0xA980u,0xA983u,0xA984u,0xA985u,0xA986u,0xA987u,
            0xA9A9u,0xA9AEu,0xA9B7u,0xA9B8u,
        };
        static const struct { ULONG Reg, Val; } kBrRestorePairs[]={
            {0xB180u,0u},{0xB181u,0u},
            {0xA988u,0u},{0xA99Eu,0u},
            {0x8800u,0x30000000u},{0x8811u,0x00000040u},{0x8816u,0u},{0x88F1u,0u},
            {0x90C1u,0u},{0x9B0Du,0u},
        };
        rb->LastContextCookie=cookie;rb->LastContextValid=TRUE;
        EmitRingWord(g,ring,&w,Packet(CP_THREAD_CONTROL,1u));EmitRingWord(g,ring,&w,3u);
        EmitRingWord(g,ring,&w,Packet(0x43u,3u));EmitRingWord(g,ring,&w,0x00040000u);EmitRingWord(g,ring,&w,0u);EmitRingWord(g,ring,&w,0u);
        EmitRingWord(g,ring,&w,Packet(0x5Cu,2u*(RTL_NUMBER_OF(kBothZeroRegs)+RTL_NUMBER_OF(kBothRestorePairs))));
        for(ULONG i=0;i<RTL_NUMBER_OF(kBothZeroRegs);i++){EmitRingWord(g,ring,&w,kBothZeroRegs[i]);EmitRingWord(g,ring,&w,0u);}
        for(ULONG i=0;i<RTL_NUMBER_OF(kBothRestorePairs);i++){EmitRingWord(g,ring,&w,kBothRestorePairs[i].Reg);EmitRingWord(g,ring,&w,kBothRestorePairs[i].Val);}
        EmitRingWord(g,ring,&w,Packet(CP_THREAD_CONTROL,1u));EmitRingWord(g,ring,&w,1u);
        EmitRingWord(g,ring,&w,Packet(0x5Cu,2u*(RTL_NUMBER_OF(kBrZeroRegs)+RTL_NUMBER_OF(kBrRestorePairs))));
        for(ULONG i=0;i<RTL_NUMBER_OF(kBrZeroRegs);i++){EmitRingWord(g,ring,&w,kBrZeroRegs[i]);EmitRingWord(g,ring,&w,0u);}
        for(ULONG i=0;i<RTL_NUMBER_OF(kBrRestorePairs);i++){EmitRingWord(g,ring,&w,kBrRestorePairs[i].Reg);EmitRingWord(g,ring,&w,kBrRestorePairs[i].Val);}
        EmitRingWord(g,ring,&w,Packet(CP_EVENT_WRITE,1u));EmitRingWord(g,ring,&w,0x1Fu);
    }
    rb->LastRoot=root;
    /* Program KMD postamble (BR) and per-ring pseudo-regs (BOTH BR+BV).
     * Never overwrite SMMU_SCRATCH from CPU while ring may be executing; Core() initializes it once.
     * Optional RM6_IB1LIST_START/END markers (0x00D/0x00E) are gated by EnableIb1ListMarker. */
    EmitPseudoRegAndAmble(g,ring,&w,root,FALSE);
    ULONG curPreemptLvl=g->PreemptLevel;
    BOOLEAN useIb1Marker=(GpuUseIb1ListMarkerPure(g->EnableIb1ListMarker,curPreemptLvl,ring)!=0);
    if(useIb1Marker) {
        EmitRingWord(g,ring,&w,Packet(CP_THREAD_CONTROL,1u));EmitRingWord(g,ring,&w,3u);
        EmitRingWord(g,ring,&w,Packet(CP_SET_MARKER,1u));EmitRingWord(g,ring,&w,GPU_MARKER_IB1LIST_START);
    }
    for(ULONG i=0;i<count;i++) {
        const GPU_IB *s=entries+i;
        EmitRingWord(g,ring,&w,Packet(CP_INDIRECT_BUFFER,3u));
        EmitRingWord(g,ring,&w,(ULONG)s->Address);
        EmitRingWord(g,ring,&w,(ULONG)(s->Address>>32));
        EmitRingWord(g,ring,&w,s->Words);
    }
    if(useIb1Marker) {
        EmitRingWord(g,ring,&w,Packet(CP_THREAD_CONTROL,1u));EmitRingWord(g,ring,&w,3u);
        EmitRingWord(g,ring,&w,Packet(CP_SET_MARKER,1u));EmitRingWord(g,ring,&w,GPU_MARKER_IB1LIST_END);
    }
    if(curPreemptLvl>=1u) {
        /* Match qcdxkm8480.sys (0x1400445dc -> 0x1400461c0): clear Gen8 PGMEM state on BR after IB1 list */
        EmitRingWord(g,ring,&w,Packet(CP_THREAD_CONTROL,1u));EmitRingWord(g,ring,&w,1u);
        EmitRingWord(g,ring,&w,Packet(CP_SET_MARKER,1u));EmitRingWord(g,ring,&w,GPU_MARKER_RM8_PGMEM_OFF);
        EmitRingWord(g,ring,&w,Packet(CP_THREAD_CONTROL,1u));EmitRingWord(g,ring,&w,3u);
    }
    ULONGLONG newFence=prevSub+1ULL;
    ULONG seq=(ULONG)newFence;
    EmitRingWord(g,ring,&w,Packet(CP_THREAD_CONTROL,1u));EmitRingWord(g,ring,&w,1u);
    EmitRingWord(g,ring,&w,Packet(CP_EVENT_WRITE,1u));EmitRingWord(g,ring,&w,0x18u);
    EmitRingWord(g,ring,&w,Packet(CP_EVENT_WRITE,1u));EmitRingWord(g,ring,&w,0x19u);
    EmitRingWord(g,ring,&w,Packet(CP_THREAD_CONTROL,1u));EmitRingWord(g,ring,&w,2u);
    EmitRingWord(g,ring,&w,Packet(CP_EVENT_WRITE,4u));EmitRingWord(g,ring,&w,0x31u|(1u<<27));
    EmitRingWord(g,ring,&w,(ULONG)bvFenceAddr);EmitRingWord(g,ring,&w,(ULONG)(bvFenceAddr>>32));EmitRingWord(g,ring,&w,seq);
    EmitRingWord(g,ring,&w,Packet(CP_THREAD_CONTROL,1u));EmitRingWord(g,ring,&w,1u);
    EmitRingWord(g,ring,&w,Packet(0x14u,4u));EmitRingWord(g,ring,&w,0u);
    EmitRingWord(g,ring,&w,(ULONG)bvFenceAddr);EmitRingWord(g,ring,&w,(ULONG)(bvFenceAddr>>32));EmitRingWord(g,ring,&w,seq);
    EmitRingWord(g,ring,&w,Packet(CP_EVENT_WRITE,4u));EmitRingWord(g,ring,&w,0x31u|(1u<<27)|(1u<<31));
    EmitRingWord(g,ring,&w,(ULONG)fenceAddr);EmitRingWord(g,ring,&w,(ULONG)(fenceAddr>>32));EmitRingWord(g,ring,&w,seq);
    /* Sync BR & BV before IFPC_ENABLE (0x100) + CP_CONTEXT_SWITCH_YIELD (matches qcdxkm8480.sys 0x1400448c4) */
    EmitRingWord(g,ring,&w,Packet(CP_THREAD_CONTROL,1u));EmitRingWord(g,ring,&w,0x80000003u);
    EmitRingWord(g,ring,&w,Packet(CP_SET_MARKER,1u));EmitRingWord(g,ring,&w,GPU_MARKER_IFPC_ENABLE);
    EmitYield(g,ring,&w);

    KeMemoryBarrier();
    LONG64 packed=(LONG64)((((ULONGLONG)(w & GPU_RING_MASK))<<32) | (newFence & 0xFFFFFFFFULL));
    InterlockedExchange(&rb->WriteIndex,(LONG)w);
    InterlockedExchange64(&rb->Submitted,(LONG64)newFence);
    InterlockedExchange64(&rb->HeadPacked,packed);
    InterlockedIncrement64(&rb->SubmitCount);
    if(ring==0u){g->WriteIndex=w;g->Submitted=newFence;}
    g->LastSubmitTime=KeQueryInterruptTime();
    if(outFence)*outFence=newFence;
    KeReleaseSpinLock(&g->RingLock,old);

    GpuPreemptRequestSync(g);
    return STATUS_SUCCESS;
}
NTSTATUS GpuSubmitRootBatchRing(GPU *g,ULONG ring,const GPU_IB *entries,ULONG count,ULONGLONG root,ULONGLONG cookie,PULONGLONG outFence) {
    if(g->Fault)return (NTSTATUS)g->Fault;
    if(!g->Online || !entries || !count || count>GPU_MAX_COMMANDS)return STATUS_INVALID_PARAMETER;
    ULONGLONG vaLimit=g->Va48Active?0x1000000000000ULL:0x8000000000ULL;
    for(ULONG i=0;i<count;i++)if(!entries[i].Words || entries[i].Words>0xfffff ||
        (entries[i].Address&3) || !entries[i].Address || entries[i].Address>=vaLimit ||
        (ULONGLONG)entries[i].Words*4>vaLimit-entries[i].Address)return STATUS_INVALID_PARAMETER;
    if(g->NrRings>1u) {
        return SubmitRootBatchMultiRing(g,ring<g->NrRings?ring:0u,entries,count,root,cookie,outFence);
    }
    NTSTATUS st=GpuSubmitRootBatch(g,entries,count,root,cookie);
    if(NT_SUCCESS(st) && outFence)*outFence=g->Submitted;
    return st;
}
#endif
NTSTATUS GpuSubmitRootBatch(GPU *g,const GPU_IB *entries,ULONG count,ULONGLONG root,ULONGLONG cookie) {
    if(g->Fault)return (NTSTATUS)g->Fault;
    if(!g->Online || !entries || !count || count>GPU_MAX_COMMANDS)return STATUS_INVALID_PARAMETER;
    ULONGLONG vaLimit=0x8000000000ULL;
#ifdef QCDX_KM_8750
    if(g->Va48Active)vaLimit=0x1000000000000ULL;
#endif
    for(ULONG i=0;i<count;i++)if(!entries[i].Words || entries[i].Words>0xfffff ||
        (entries[i].Address&3) || !entries[i].Address || entries[i].Address>=vaLimit ||
        (ULONGLONG)entries[i].Words*4>vaLimit-entries[i].Address)return STATUS_INVALID_PARAMETER;
#ifdef QCDX_KM_8750
    if(g->NrRings>1u) {
        return SubmitRootBatchMultiRing(g,0u,entries,count,root,cookie,NULL);
    }
#endif
    KIRQL old;KeAcquireSpinLock(&g->RingLock,&old);
    if(!g->Online || !g->Ring.Mdl || !g->Ring.Cpu || !g->Memory.Mdl || !g->Memory.Cpu){KeReleaseSpinLock(&g->RingLock,old);return STATUS_DEVICE_NOT_READY;}
#ifdef QCDX_KM_8750
    ULONG read=(*(volatile ULONG *)(g->Memory.Cpu+64))&8191;
#else
    ULONG read=Gr(g,REG_A6XX_CP_RB_RPTR)&8191;
#endif
    ULONG space=(read-g->WriteIndex-1)&8191;
    ULONGLONG defaultRoot=g->Vm[0].Tables.Physical;if(!root)root=defaultRoot;
    if(!root || (root&4095) || (root>>44)){KeReleaseSpinLock(&g->RingLock,old);return STATUS_INVALID_PARAMETER;}
    BOOLEAN changed=root!=(g->LastRoot?g->LastRoot:defaultRoot);
    BOOLEAN switched=(!g->LastContextValid || cookie!=g->LastContextCookie);
    GPU_U32 contextWords[GPU_PAGETABLE_PREAMBLE_MAX_WORDS];
#ifdef QCDX_KM_8750
    if(changed)InterlockedIncrement(&g->SubChangedProc);
    else if(switched)InterlockedIncrement(&g->SubSwitchedSameProc);
    else InterlockedIncrement(&g->SubSameCtx);
    ULONG n=changed?GpuBuildPageTablePreambleEx(contextWords,RTL_NUMBER_OF(contextWords),g->Memory.Address,(ULONG)g->Submitted,root,g->PerfCtrActiveCount==0):
        switched?GpuBuildContextPreamble(contextWords,RTL_NUMBER_OF(contextWords),g->EnableFastCtxSwitch?0ULL:g->Memory.Address,g->EnableFastCtxSwitch?0u:(ULONG)g->Submitted):0;
#else
    ULONG n=changed?GpuBuildPageTablePreamble(contextWords,RTL_NUMBER_OF(contextWords),g->Memory.Address,(ULONG)g->Submitted,root):
        switched?GpuBuildContextPreamble(contextWords,RTL_NUMBER_OF(contextWords),g->Memory.Address,(ULONG)g->Submitted):0;
#endif
    if((changed || switched) && !n){KeReleaseSpinLock(&g->RingLock,old);return STATUS_INVALID_PARAMETER;}
#ifdef QCDX_KM_8750
    ULONG restore=0u;
    if(space<4*count+384+n || g->Submitted>=MAXULONG-1){KeReleaseSpinLock(&g->RingLock,old);return STATUS_DEVICE_BUSY;}
#else
    GPU_U32 restoreWords[GPU_PAGETABLE_PREAMBLE_MAX_WORDS];
    ULONG restore=root!=defaultRoot?GpuBuildPageTablePreamble(restoreWords,RTL_NUMBER_OF(restoreWords),g->Memory.Address,(ULONG)g->Submitted+1,defaultRoot):0;
    if(root!=defaultRoot && !restore){KeReleaseSpinLock(&g->RingLock,old);return STATUS_INVALID_PARAMETER;}
#endif
#ifdef QCDX_KM_8750
    Emit(g,Packet(CP_THREAD_CONTROL,1));Emit(g,g->EnableFastCtxSwitch?3u:0x80000003u);
    Emit(g,Packet(CP_SET_MARKER,1));Emit(g,0x101u);
    for(ULONG i=0;i<n;i++)Emit(g,contextWords[i]);
    if(switched || changed) {
        static const ULONG kBothZeroRegs[]={
            0x8100u,
            0x9805u,0x9806u,0x9807u,0x9808u,0x9809u,0x980Au,
            0xA000u,
            0xAB0Au,0xAB0Bu,0xAB0Cu,0xAB0Du,0xAB0Eu,0xAB0Fu,0xAB10u,0xAB11u,
            0xAB12u,0xAB13u,0xAB14u,0xAB15u,0xAB16u,0xAB17u,0xAB18u,0xAB19u,
            0xA800u,0xA81Cu,0xA81Du,0xA81Eu,0xA81Fu,0xA820u,0xA824u,0xA825u,
            0xA834u,0xA835u,0xA836u,0xA837u,0xA838u,0xA83Du,
            0xA85Cu,0xA85Du,0xA85Eu,0xA85Fu,0xA860u,0xA865u,
            0xA88Du,0xA88Eu,0xA88Fu,0xA890u,0xA891u,0xA896u,
        };
        static const struct { ULONG Reg, Val; } kBothRestorePairs[]={
            {0xB309u,0x000000ECu},
            {0xAB00u,0x00000001u},
            {0xB302u,0u},{0xB303u,0u},
            {0x980Bu,0u},
            {0x810Bu,0x00000002u},
            {0x8204u,0u},
            {0x820Au,0x00100010u},{0x820Bu,0x00000010u},
            {0x8231u,0x30000000u},
            {0x8824u,0u},{0x8825u,0u},{0x8826u,0u},
            {0x88D8u,0u},{0x88D9u,0u},{0x88DCu,0u},{0x88DDu,0u},
            {0x8903u,0u},{0x8904u,0u},
            {0x930Fu,0x00000005u},{0x9B01u,0x00000005u},
            {0x9B0Cu,0u},{0x9B15u,0xFFFFFFFFu},
            {0xA009u,0u},{0xA090u,0u},
            {0xA821u,0u},{0xA839u,0u},{0xA861u,0u},{0xA892u,0u},
        };
        static const ULONG kBrZeroRegs[]={
            0xA980u,0xA983u,0xA984u,0xA985u,0xA986u,0xA987u,
            0xA9A9u,0xA9AEu,0xA9B7u,0xA9B8u,
        };
        static const struct { ULONG Reg, Val; } kBrRestorePairs[]={
            {0xB180u,0u},{0xB181u,0u},
            {0xA988u,0u},{0xA99Eu,0u},
            {0x8800u,0x30000000u},{0x8811u,0x00000040u},{0x8816u,0u},{0x88F1u,0u},
            {0x90C1u,0u},{0x9B0Du,0u},
        };
        g->LastContextCookie=cookie;g->LastContextValid=TRUE;
        Emit(g,Packet(CP_THREAD_CONTROL,1));Emit(g,3u);
        Emit(g,Packet(0x43u,3u));Emit(g,0x00040000u);Emit(g,0u);Emit(g,0u);
        Emit(g,Packet(0x5Cu,2u*(RTL_NUMBER_OF(kBothZeroRegs)+RTL_NUMBER_OF(kBothRestorePairs))));
        for(ULONG i=0;i<RTL_NUMBER_OF(kBothZeroRegs);i++){Emit(g,kBothZeroRegs[i]);Emit(g,0u);}
        for(ULONG i=0;i<RTL_NUMBER_OF(kBothRestorePairs);i++){Emit(g,kBothRestorePairs[i].Reg);Emit(g,kBothRestorePairs[i].Val);}
        Emit(g,Packet(CP_THREAD_CONTROL,1));Emit(g,1u);
        Emit(g,Packet(0x5Cu,2u*(RTL_NUMBER_OF(kBrZeroRegs)+RTL_NUMBER_OF(kBrRestorePairs))));
        for(ULONG i=0;i<RTL_NUMBER_OF(kBrZeroRegs);i++){Emit(g,kBrZeroRegs[i]);Emit(g,0u);}
        for(ULONG i=0;i<RTL_NUMBER_OF(kBrRestorePairs);i++){Emit(g,kBrRestorePairs[i].Reg);Emit(g,kBrRestorePairs[i].Val);}
        Emit(g,Packet(CP_EVENT_WRITE,1));Emit(g,0x1Fu);
        Emit(g,Packet(CP_THREAD_CONTROL,1));Emit(g,3u);
    }
    BOOLEAN ctxSaveDirty=(changed || !g->LastRoot);
    g->LastRoot=root;
    Emit(g,Packet(CP_THREAD_CONTROL,1));Emit(g,3u);
    if(g->CtxSave.Mdl && g->CtxSave.Cpu && g->CtxSave.Address) {
        if(ctxSaveDirty) {
            ((PULONG)g->CtxSave.Cpu)[0]=0x241350D5u;
            ((PULONG)g->CtxSave.Cpu)[1]=0u;
            ((PULONGLONG)(g->CtxSave.Cpu+8))[0]=root;
            KeMemoryBarrier();
        }
        ULONGLONG smmuVa=g->CtxSave.Address;
        ULONGLONG privVa=g->CtxSave.Address+0x004000ULL;
        ULONGLONG nonPrivVa=g->CtxSave.Address+0x190000ULL;
        ULONGLONG perfVa=g->CtxSave.Address+0x1C0000ULL;
        Emit(g,Packet(0x56u,12u));
        Emit(g,0u);Emit(g,(ULONG)smmuVa);Emit(g,(ULONG)(smmuVa>>32)&0x1FFFFu);
        Emit(g,1u);Emit(g,(ULONG)privVa);Emit(g,(ULONG)(privVa>>32)&0x1FFFFu);
        Emit(g,3u);Emit(g,(ULONG)nonPrivVa);Emit(g,(ULONG)(nonPrivVa>>32)&0x1FFFFu);
        Emit(g,4u);Emit(g,(ULONG)perfVa);Emit(g,(ULONG)(perfVa>>32)&0x1FFFFu);
    }
    for(ULONG i=0;i<count;i++) {
        const GPU_IB *s=entries+i;
        Emit(g,Packet(CP_INDIRECT_BUFFER,3));Emit(g,(ULONG)s->Address);Emit(g,(ULONG)(s->Address>>32));Emit(g,s->Words);
    }
    Emit(g,Packet(CP_THREAD_CONTROL,1));Emit(g,0x80000003u);
    Emit(g,Packet(CP_SET_MARKER,1));Emit(g,GPU_MARKER_IFPC_ENABLE);
#else
    if(space<4*count+48*(restore?2:1)+n+restore || g->Submitted>=MAXULONG-(restore?2:1)){KeReleaseSpinLock(&g->RingLock,old);return STATUS_DEVICE_BUSY;}
    Emit(g,Packet(CP_THREAD_CONTROL,1));Emit(g,0x80000001);
    for(ULONG i=0;i<n;i++)Emit(g,contextWords[i]);
    if(switched || changed){g->LastContextCookie=cookie;g->LastContextValid=TRUE;}g->LastRoot=root;
    Emit(g,Packet(CP_THREAD_CONTROL,1));Emit(g,3);
    Emit(g,Packet(CP_SET_MARKER,1));Emit(g,0x101);
    for(ULONG i=0;i<count;i++) {
        const GPU_IB *s=entries+i;
        Emit(g,Packet(CP_INDIRECT_BUFFER,3));Emit(g,(ULONG)s->Address);Emit(g,(ULONG)(s->Address>>32));Emit(g,s->Words);
    }
#endif
#ifndef QCDX_KM_8750
    /* Retire private-root work before restoring the default page table;
       the published fence must also cover the restore. */
    if(restore) {
        Fence(g);
        for(ULONG i=0;i<restore;i++)Emit(g,restoreWords[i]);
        g->LastRoot=defaultRoot;g->LastContextValid=FALSE;
    }
#else
    (void)restore;
#endif
    g->LastSubmitTime=KeQueryInterruptTime();
    Fence(g);KeReleaseSpinLock(&g->RingLock,old);return STATUS_SUCCESS;
}
#ifdef QCDX_KM_8750
static NTSTATUS WaitRingFence(GPU *g,ULONG ring,ULONGLONG fence,ULONGLONG timeout) {
    if(!fence)return STATUS_SUCCESS;
    if(!g->Memory.Cpu || ring>=GPU_MAX_RINGS)return STATUS_DEVICE_NOT_READY;
    ULONGLONG end=KeQueryInterruptTime()+timeout;
    do {
        KeMemoryBarrier();
        if(GpuRingCompletedFence(g,ring)>=fence)return STATUS_SUCCESS;
        if(g->Fault)return (NTSTATUS)g->Fault;
        LARGE_INTEGER delay;delay.QuadPart=-1000;
        KeWaitForSingleObject(&g->Event,Executive,KernelMode,FALSE,&delay);
    } while(KeQueryInterruptTime()<end);
    return STATUS_IO_TIMEOUT;
}
NTSTATUS GpuRestoreDefaultRoot(GPU *g,ULONGLONG targetRoot) {
    if(!g || g->Fault)return g?(NTSTATUS)g->Fault:STATUS_INVALID_PARAMETER;
    if(g->NrRings>1u) {
        ULONGLONG waitFences[GPU_MAX_RINGS]={0};
        BOOLEAN needSync=FALSE;
        KIRQL old;KeAcquireSpinLock(&g->RingLock,&old);
        if(!g->Online || !g->Ring.Mdl || !g->Ring.Cpu || !g->Memory.Mdl || !g->Memory.Cpu) {
            KeReleaseSpinLock(&g->RingLock,old);return STATUS_SUCCESS;
        }
        ULONGLONG defaultRoot=g->Vm[0].Tables.Physical;
        if(!defaultRoot){KeReleaseSpinLock(&g->RingLock,old);return STATUS_SUCCESS;}
        ULONG cur=g->CurRing;
        ULONG n=g->NrRings;if(n>GPU_MAX_RINGS)n=GPU_MAX_RINGS;
        for(ULONG r=0u;r<n;r++) {
            GPU_RING *rb=&g->Rings[r];
            ULONGLONG liveTtbr=*(volatile ULONGLONG *)(g->Memory.Cpu+GpuRingTtbr0Off(r));
            BOOLEAN matches=(!targetRoot && (rb->LastRoot!=defaultRoot || (liveTtbr && liveTtbr!=defaultRoot))) ||
                            (targetRoot && (rb->LastRoot==targetRoot || liveTtbr==targetRoot));
            if(!matches)continue;
            /* Idle non-current rings are not active in SMMU; resetting memstore TTBR0 avoids unnecessary switches */
            if(r!=cur && GpuRingCompletedFence(g,r)>=(ULONGLONG)rb->Submitted) {
                rb->LastRoot=defaultRoot;rb->LastContextValid=FALSE;
                *(volatile ULONGLONG *)(g->Memory.Cpu+GpuRingTtbr0Off(r))=defaultRoot;
                *(volatile ULONG *)(g->Memory.Cpu+GpuRingCtxIdrOff(r))=0u;
                continue;
            }
            GPU_U32 restoreWords[GPU_PAGETABLE_PREAMBLE_MAX_WORDS];
            ULONGLONG fenceAddr=g->Memory.Address+GpuRingFenceOff(r);
            ULONGLONG bvFenceAddr=g->Memory.Address+GpuRingBvFenceOff(r);
            ULONGLONG ttbrStoreAddr=g->Memory.Address+GpuRingTtbr0Off(r);
            ULONGLONG prevSub=(ULONGLONG)rb->Submitted;
            ULONG nw=GpuBuildPageTablePreambleFull(restoreWords,RTL_NUMBER_OF(restoreWords),
                                                   fenceAddr,(ULONG)prevSub,defaultRoot,
                                                   g->PerfCtrActiveCount==0,ttbrStoreAddr,0u);
            ULONG curW=(ULONG)rb->WriteIndex;
            ULONG read=(*(volatile ULONG *)(g->Memory.Cpu+GpuRingRptrOff(r))) & GPU_RING_MASK;
            ULONG space=(read-curW-1u) & GPU_RING_MASK;
            if(!nw || space<nw+104u || prevSub>=MAXULONG-1u) {
                KeReleaseSpinLock(&g->RingLock,old);return STATUS_DEVICE_BUSY;
            }
            ULONG w=curW;
            EmitRingWord(g,r,&w,Packet(CP_THREAD_CONTROL,1u));EmitRingWord(g,r,&w,0x80000003u);
            EmitRingWord(g,r,&w,Packet(CP_SET_MARKER,1u));EmitRingWord(g,r,&w,GPU_MARKER_IFPC_DISABLE);
            for(ULONG i=0;i<nw;i++)EmitRingWord(g,r,&w,restoreWords[i]);
            rb->LastRoot=defaultRoot;rb->LastContextValid=FALSE;
            EmitPseudoRegAndAmble(g,r,&w,defaultRoot,FALSE);
            ULONGLONG newFence=prevSub+1ULL;
            ULONG seq=(ULONG)newFence;
            EmitRingWord(g,r,&w,Packet(CP_THREAD_CONTROL,1u));EmitRingWord(g,r,&w,1u);
            EmitRingWord(g,r,&w,Packet(CP_EVENT_WRITE,1u));EmitRingWord(g,r,&w,0x18u);
            EmitRingWord(g,r,&w,Packet(CP_EVENT_WRITE,1u));EmitRingWord(g,r,&w,0x19u);
            EmitRingWord(g,r,&w,Packet(CP_THREAD_CONTROL,1u));EmitRingWord(g,r,&w,2u);
            EmitRingWord(g,r,&w,Packet(CP_EVENT_WRITE,4u));EmitRingWord(g,r,&w,0x31u|(1u<<27));
            EmitRingWord(g,r,&w,(ULONG)bvFenceAddr);EmitRingWord(g,r,&w,(ULONG)(bvFenceAddr>>32));EmitRingWord(g,r,&w,seq);
            EmitRingWord(g,r,&w,Packet(CP_THREAD_CONTROL,1u));EmitRingWord(g,r,&w,1u);
            EmitRingWord(g,r,&w,Packet(0x14u,4u));EmitRingWord(g,r,&w,0u);
            EmitRingWord(g,r,&w,(ULONG)bvFenceAddr);EmitRingWord(g,r,&w,(ULONG)(bvFenceAddr>>32));EmitRingWord(g,r,&w,seq);
            EmitRingWord(g,r,&w,Packet(CP_EVENT_WRITE,4u));EmitRingWord(g,r,&w,0x31u|(1u<<27)|(1u<<31));
            EmitRingWord(g,r,&w,(ULONG)fenceAddr);EmitRingWord(g,r,&w,(ULONG)(fenceAddr>>32));EmitRingWord(g,r,&w,seq);
            EmitRingWord(g,r,&w,Packet(CP_THREAD_CONTROL,1u));EmitRingWord(g,r,&w,0x80000003u);
            EmitRingWord(g,r,&w,Packet(CP_SET_MARKER,1u));EmitRingWord(g,r,&w,GPU_MARKER_IFPC_ENABLE);
            EmitYield(g,r,&w);
            KeMemoryBarrier();
            LONG64 packed=(LONG64)((((ULONGLONG)(w & GPU_RING_MASK))<<32) | (newFence & 0xFFFFFFFFULL));
            InterlockedExchange(&rb->WriteIndex,(LONG)w);
            InterlockedExchange64(&rb->Submitted,(LONG64)newFence);
            InterlockedExchange64(&rb->HeadPacked,packed);
            if(r==0u){g->WriteIndex=w;g->Submitted=newFence;}
            g->LastSubmitTime=KeQueryInterruptTime();
            waitFences[r]=newFence;
            needSync=TRUE;
        }
        KeReleaseSpinLock(&g->RingLock,old);
        if(needSync)GpuPreemptRequestSync(g);
        if(KeGetCurrentIrql()==PASSIVE_LEVEL) {
            for(ULONG r=0u;r<n;r++) {
                if(waitFences[r]) {
                    NTSTATUS wst=WaitRingFence(g,r,waitFences[r],2500000ULL);
                    if(!NT_SUCCESS(wst))return wst;
                }
            }
        }
        return STATUS_SUCCESS;
    }
    KIRQL old;KeAcquireSpinLock(&g->RingLock,&old);
    if(!g->Online || !g->Ring.Mdl || !g->Ring.Cpu || !g->Memory.Mdl || !g->Memory.Cpu) {
        KeReleaseSpinLock(&g->RingLock,old);return STATUS_SUCCESS;
    }
    ULONGLONG defaultRoot=g->Vm[0].Tables.Physical;
    if(!defaultRoot || !g->LastRoot || g->LastRoot==defaultRoot || (targetRoot && g->LastRoot!=targetRoot)) {
        KeReleaseSpinLock(&g->RingLock,old);return STATUS_SUCCESS;
    }
    GPU_U32 restoreWords[GPU_PAGETABLE_PREAMBLE_MAX_WORDS];
    ULONG n=GpuBuildPageTablePreambleEx(restoreWords,RTL_NUMBER_OF(restoreWords),g->Memory.Address,(ULONG)g->Submitted,defaultRoot,g->PerfCtrActiveCount==0);
    ULONG read=(*(volatile ULONG *)(g->Memory.Cpu+64))&8191;
    ULONG space=(read-g->WriteIndex-1)&8191;
    if(!n || space<n+56u || g->Submitted>=MAXULONG-1) {
        KeReleaseSpinLock(&g->RingLock,old);return STATUS_DEVICE_BUSY;
    }
    Emit(g,Packet(CP_THREAD_CONTROL,1));Emit(g,0x80000003u);
    Emit(g,Packet(CP_SET_MARKER,1));Emit(g,GPU_MARKER_IFPC_DISABLE);
    for(ULONG i=0;i<n;i++)Emit(g,restoreWords[i]);
    g->LastRoot=defaultRoot;g->LastContextValid=FALSE;
    g->LastSubmitTime=KeQueryInterruptTime();
    Emit(g,Packet(CP_THREAD_CONTROL,1));Emit(g,0x80000003u);
    Emit(g,Packet(CP_SET_MARKER,1));Emit(g,GPU_MARKER_IFPC_ENABLE);
    Fence(g);
    ULONGLONG f=g->Submitted;
    KeReleaseSpinLock(&g->RingLock,old);
    return (KeGetCurrentIrql()==PASSIVE_LEVEL)?GpuWait(g,f,2500000ULL):STATUS_SUCCESS;
}
#endif
static NTSTATUS Microcode(GPU *g,GPU_BO *bo,PCWSTR name,ULONGLONG address) {
    PUCHAR data=NULL;ULONG size=0;
    NTSTATUS status=GpuFirmware(name,&data,&size);
    if(!NT_SUCCESS(status))return status;
    if(size<8 || (size&3))status=STATUS_INVALID_IMAGE_FORMAT;
    else {
        status=GpuAllocate(bo,size-4);
        if(NT_SUCCESS(status)) {
            RtlCopyMemory(bo->Cpu,data+4,size-4);status=GpuMap(g,0,bo,address);
        }
    }
    ExFreePoolWithTag(data,GPU_TAG);return status;
}
static VOID Pipe(GPU *g,ULONG pipe) {
    Gw(g,REG_A8XX_CP_APERTURE_CNTL_HOST,pipe<<12);
    Gr(g,REG_A8XX_CP_APERTURE_CNTL_HOST);
}
static NTSTATUS Buffers(GPU *g) {

    NTSTATUS status=Microcode(g,&g->Sqe,GPU_FIRMWARE_PATH(L"gen80000_sqe.fw"),0x40010000);
    if(NT_SUCCESS(status))status=Microcode(g,&g->Aqe,GPU_FIRMWARE_PATH(L"gen80000_aqe.fw"),0x40030000);
    if(NT_SUCCESS(status))status=GpuAllocate(&g->Memory,4096);
    if(NT_SUCCESS(status))status=GpuMap(g,0,&g->Memory,0x40000000);
    if(NT_SUCCESS(status))status=GpuAllocate(&g->Ring,32768);
    if(NT_SUCCESS(status))status=GpuMap(g,0,&g->Ring,0x40040000);
#ifdef QCDX_KM_8750
    g->NrRings=1u;
    if(NT_SUCCESS(status) && g->EnableMultiRing) {
        NTSTATUS mrStatus=GpuAllocate(&g->PreemptPostamble,GPU_PREEMPT_POSTAMBLE_SIZE);
        if(NT_SUCCESS(mrStatus))mrStatus=GpuMap(g,0,&g->PreemptPostamble,GPU_PREEMPT_POSTAMBLE_VA);
        if(NT_SUCCESS(mrStatus))mrStatus=GpuAllocate(&g->PwrupReglist,GPU_PWRUP_REGLIST_SIZE);
        if(NT_SUCCESS(mrStatus))mrStatus=GpuMap(g,0,&g->PwrupReglist,GPU_PWRUP_REGLIST_VA);
        for(ULONG r=0u;NT_SUCCESS(mrStatus) && r<GPU_MAX_RINGS;r++) {
            if(r>0u) {
                mrStatus=GpuAllocate(&g->Rings[r].Ring,GPU_RING_BYTES);
                if(NT_SUCCESS(mrStatus))mrStatus=GpuMap(g,0,&g->Rings[r].Ring,GPU_RING_VA_BASE+r*GPU_RING_VA_STRIDE);
            }
            if(NT_SUCCESS(mrStatus))mrStatus=GpuAllocate(&g->Rings[r].SmmuInfo,GPU_SMMU_INFO_SIZE);
            if(NT_SUCCESS(mrStatus))mrStatus=GpuMap(g,0,&g->Rings[r].SmmuInfo,GPU_SMMU_INFO_VA_BASE+r*GPU_SMMU_INFO_VA_STRIDE);
            if(NT_SUCCESS(mrStatus))mrStatus=GpuAllocate(&g->Rings[r].PreemptRecord,GPU_PREEMPT_RECORD_ALLOC_SIZE);
            if(NT_SUCCESS(mrStatus))mrStatus=GpuMap(g,0,&g->Rings[r].PreemptRecord,GPU_PREEMPT_RECORD_VA_BASE+r*GPU_PREEMPT_RECORD_VA_STRIDE);
        }
        if(NT_SUCCESS(mrStatus)) {
            g->NrRings=GPU_MAX_RINGS;
        } else {
            /* Graceful fallback to single-ring RB0 mode if multi-ring allocation failed */
            GpuUnmap(g,0,&g->PwrupReglist);GpuFree(&g->PwrupReglist);
            GpuUnmap(g,0,&g->PreemptPostamble);GpuFree(&g->PreemptPostamble);
            for(ULONG r=0u;r<GPU_MAX_RINGS;r++) {
                if(r>0u){GpuUnmap(g,0,&g->Rings[r].Ring);GpuFree(&g->Rings[r].Ring);}
                GpuUnmap(g,0,&g->Rings[r].SmmuInfo);GpuFree(&g->Rings[r].SmmuInfo);
                GpuUnmap(g,0,&g->Rings[r].PreemptRecord);GpuFree(&g->Rings[r].PreemptRecord);
            }
            g->NrRings=1u;
        }
    }
    if(NT_SUCCESS(status) && g->NrRings<=1u) {
        status=GpuAllocate(&g->CtxSave,0x200000u);
        if(NT_SUCCESS(status))status=GpuMap(g,0,&g->CtxSave,0x40100000ULL);
        if(NT_SUCCESS(status) && g->EnableIfpc && !g->PwrupReglist.Cpu) {
            NTSTATUS pSt=GpuAllocate(&g->PwrupReglist,GPU_PWRUP_REGLIST_SIZE);
            if(NT_SUCCESS(pSt))pSt=GpuMap(g,0,&g->PwrupReglist,GPU_PWRUP_REGLIST_VA);
            if(!NT_SUCCESS(pSt)){GpuUnmap(g,0,&g->PwrupReglist);GpuFree(&g->PwrupReglist);}
        }
    }
#endif
    return status;
}
#ifdef QCDX_KM_8750
static BOOLEAN LlccActivateSliceV6(PUCHAR bcast,PUCHAR bcastAnd,ULONG sid,ULONG maxCapKiB,ULONG numBanks,BOOLEAN wrScid) {
    ULONG a=0x41000u+64u*sid;
    GpuWrite(bcast,a+0x00u,0u);
    GpuWrite(bcast,a+0x08u,0xFFFFFFFFu);
    GpuWrite(bcast,a+0x10u,(1u<<8)|(1u<<12));
    GpuWrite(bcast,a+0x14u,((maxCapKiB*1024u)/numBanks)>>6);
    if(wrScid && sid<32u) {
        ULONG bit=1u<<sid;
        GpuWrite(bcast,0x42080u,GpuRead(bcast,0x42080u)|bit);
        GpuWrite(bcast,0x42088u,GpuRead(bcast,0x42088u)|bit);
    }
    ULONG base=sid*0x1000u;
    if((GpuRead(bcast,base+0x04u)&0x03u)==0x01u)return TRUE;
    /* ACT_CTRL_OPCODE_ACTIVATE (1) << 1 | ACT_CTRL_ACT_TRIG (1) = 3, then clear TRIG -> 2 */
    GpuWrite(bcast,base+0x00u,3u);
    GpuWrite(bcast,base+0x00u,2u);
    NTSTATUS s1=GpuPoll(bcastAnd,base+0x04u,0x10u,0x10u,2000);
    NTSTATUS s2=NT_SUCCESS(s1)?GpuPoll(bcast,base+0x04u,0x02u,0u,2000):s1;
    GpuWrite(bcast,base+0x08u,1u);
    return NT_SUCCESS(s2)?TRUE:FALSE;
}
static VOID ActivateGpuLlcc(GPU *g) {
    g->LlccStatus=0;g->LlccHwInfo=0;
    PHYSICAL_ADDRESS pb,pa;
    pb.QuadPart=0x26800000ULL;pa.QuadPart=0x26C00000ULL;
    PUCHAR bcast=MmMapIoSpaceEx(pb,0x70000u,PAGE_READWRITE|PAGE_NOCACHE);
    PUCHAR bcastAnd=MmMapIoSpaceEx(pa,0x20000u,PAGE_READONLY|PAGE_NOCACHE);
    if(bcast && bcastAnd) {
        ULONG hwInfo=GpuRead(bcast,0x64000u);
        g->LlccHwInfo=hwInfo;
        if(hwInfo!=MAXULONG && hwInfo>=0x06000000u && hwInfo<0x10000000u) {
            ULONG banks=(GpuRead(bcast,0x6400Cu)>>28)&0xFu;
            if(!banks)banks=4u;
            /* SM8750 sm8750_data: LLCC_GPU (sid=9, 5632 KiB) + LLCC_GPUHTW (sid=11, 512 KiB). */
            if(LlccActivateSliceV6(bcast,bcastAnd,9u,5632u,banks,TRUE)) {
                g->LlccStatus|=1u;
                /* Match Android msm_kgsl.ko gen8_start (0x52188..0x521c4): 6-bit scid=9 in GBIF_SCACHE_CNTL1/0. */
                Pipe(g,0);
                Gw(g,0x3C02u,0x09249249u);
                Gw(g,0x3C01u,0x02492500u);
                g->LlccStatus|=4u;
            }
            if(LlccActivateSliceV6(bcast,bcastAnd,11u,512u,banks,FALSE)) {
                g->LlccStatus|=2u;
            }
        }
    }
    if(bcastAnd)MmUnmapIoSpace(bcastAnd,0x20000u);
    if(bcast)MmUnmapIoSpace(bcast,0x70000u);
}
NTSTATUS GpuPerfCounterWriteSelect(GPU *g,ULONG pipe,ULONG selReg,ULONG countable) {
    if(!g || !selReg || pipe>1u || KeGetCurrentIrql()>PASSIVE_LEVEL)return STATUS_INVALID_PARAMETER;
    KeWaitForSingleObject(&g->PowerLock,Executive,KernelMode,FALSE,NULL);
    NTSTATUS status=STATUS_DEVICE_NOT_READY;
    if(g->Online && g->Registers && !g->Fault) {
        status=GpuOobSet(g,GPU_OOB_GPU_SET);
        if(NT_SUCCESS(status)) {
            (VOID)GpuWaitActiveTransitionEx(g,10000u);
            for(ULONG fw=0u;fw<100u && (Gr(g,REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u)!=0u;fw++)KeStallExecutionProcessor(5);
            if((Gr(g,REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u)==0u && GpuGxIsOn(g)) {
                Pipe(g,0);
                Gw(g,0x0460u,1u); /* RBBM_PERFCTR_CNTL */
                Gw(g,0x0500u,1u); /* RBBM_SLICE_PERFCTR_CNTL */
                if(pipe)Pipe(g,pipe);
                Gw(g,selReg,countable);
                if(selReg>=0x0441u && selReg<=0x0444u)Gw(g,0x05E0u+(selReg-0x0441u),countable);
                else if(selReg>=0x9E30u && selReg<=0x9E3Fu)Gw(g,0x9F00u+(selReg-0x9E30u),countable);
                if(pipe)Pipe(g,0);
            } else {
                status=STATUS_DEVICE_NOT_READY;
            }
            GpuOobClear(g,GPU_OOB_GPU_SET);
        }
    }
    KeReleaseMutex(&g->PowerLock,FALSE);
    return status;
}
NTSTATUS GpuPerfCounterRead(GPU *g,ULONG regLo,BOOLEAN doFlush,PULONG outLo,PULONG outHi) {
    if(!g || !regLo || !outLo || !outHi || KeGetCurrentIrql()>PASSIVE_LEVEL)return STATUS_INVALID_PARAMETER;
    KeWaitForSingleObject(&g->PowerLock,Executive,KernelMode,FALSE,NULL);
    NTSTATUS status=STATUS_DEVICE_NOT_READY;
    if(g->Online && g->Registers && !g->Fault) {
        if(regLo==0x08E7u) {
            /* Read GMU AO always-on counter (CX/AO domain, safe during IFPC without waking GX) */
            ULONG hi1=Gr(g,REG_A6XX_GMU_ALWAYS_ON_COUNTER_L+1u),lo=Gr(g,REG_A6XX_GMU_ALWAYS_ON_COUNTER_L),hi2=Gr(g,REG_A6XX_GMU_ALWAYS_ON_COUNTER_L+1u);
            if(hi1!=hi2){lo=Gr(g,REG_A6XX_GMU_ALWAYS_ON_COUNTER_L);hi1=hi2;}
            *outLo=lo;*outHi=hi1;
            status=STATUS_SUCCESS;
        } else {
            status=GpuOobSet(g,GPU_OOB_GPU_SET);
            if(NT_SUCCESS(status)) {
                (VOID)GpuWaitActiveTransitionEx(g,10000u);
                for(ULONG fw=0u;fw<100u && (Gr(g,REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u)!=0u;fw++)KeStallExecutionProcessor(5);
                if((Gr(g,REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u)==0u && GpuGxIsOn(g)) {
                    Pipe(g,0);
                    if(doFlush) {
                        Gw(g,0x044Cu,1u); /* RBBM_PERFCTR_FLUSH_HOST_CMD */
                        Gw(g,0x05EBu,1u); /* RBBM_SLICE_PERFCTR_FLUSH_HOST_CMD */
                        KeMemoryBarrier();
                        (VOID)GpuPoll(g->Registers,0x01A1u*4u,1u,1u,200u);
                    }
                    *outLo=Gr(g,regLo);
                    *outHi=Gr(g,regLo+1u);
                } else {
                    status=STATUS_DEVICE_NOT_READY;
                }
                GpuOobClear(g,GPU_OOB_GPU_SET);
            }
        }
    }
    KeReleaseMutex(&g->PowerLock,FALSE);
    return status;
}
static VOID PatchPwrupReglist(GPU *g) {
    if(!g || !g->PwrupReglist.Cpu)return;
    /* Populate A8xx CP_ME_INIT power-up / preemption register restore list BEFORE CP_ME_INIT,
     * matching official Qualcomm Gen8 Windows KMD (qcdxkm8480.sys 0x1407810ec..0x1407813dc):
     *   1. IfpcList (68 pipe-0 pairs from 0x140577620): RBBM_NC, SP global/chicken/perfctr,
     *      CP_INTERRUPT_STATUS_MASK_GLOBAL, CP_SQE_CNTL, CP_PROTECT_REG[0..49], CP_PROTECT_CNTL.
     *   2. PreemptionList (43 pipe-0 pairs from 0x14051ea80 + A830 UCHE/VSC extras):
     *      SP_HLSQ, UCHE/CCHE trap & write-thru bases, GMEM ranges, TPL1 eco/NC/bicubic weights.
     *   3. DynamicList (pipe-aperture triplets from 0x14051e900 + pipe-0 perfctr enables):
     *      active pipes {1,2,4,5,6,7} (skipping uninitialized Pipe 3 LPAC), BR/BV, BR-only,
     *      plus (0, 0x0460, 1) and (0, 0x0500, 1).
     * Any register reading the Qualcomm unimplemented-register poison sentinel (0xDEAFBEAD)
     * is skipped so Gen8 silicon differences can never inject garbage on IFPC wakeup. */
    static const ULONG kIfpcPipe0Regs[]={
        REG_A8XX_RBBM_INT_0_MASK,          /* 0x0062: must survive GX IFPC collapse so CP_CACHE_FLUSH_TS/CP_SW IRQs never go silent */
        REG_A8XX_RBBM_NC_MODE_CNTL,        /* 0x0440 */
        0x058Fu,                           /* RBBM_SLICE (qcdxkm8480 0x140577620[1]) */
        REG_A8XX_RBBM_SLICE_NC_MODE_CNTL,  /* 0x05EC */
        0xAE03u,                           /* SP global (qcdxkm8480 [3]) */
        REG_A7XX_SP_CHICKEN_BITS_1,        /* 0xAE08 */
        REG_A7XX_SP_CHICKEN_BITS_2,        /* 0xAE09 */
        REG_A7XX_SP_CHICKEN_BITS_3,        /* 0xAE0A */
        0xAE0Bu,                           /* SP_CHICKEN_BITS_4 */
        0xAE6Cu, 0xAE73u, 0xAE74u, 0xAE76u,/* SP HLSQ/global */
        REG_A6XX_SP_PERFCTR_SHADER_MASK,   /* 0xAE0F */
        REG_A6XX_SP_NC_MODE_CNTL,          /* 0xAE02 */
        0xAE05u,                           /* SP global */
        REG_A8XX_CP_INTERRUPT_STATUS_MASK_GLOBAL, /* 0x08B6 */
        REG_A8XX_CP_SQE_CNTL,              /* 0x0815 */
        /* CP_PROTECT_REG[0..49] (0x0850..0x0881) + CP_PROTECT_CNTL (0x088F) */
        0x0850u,0x0851u,0x0852u,0x0853u,0x0854u,0x0855u,0x0856u,0x0857u,
        0x0858u,0x0859u,0x085Au,0x085Bu,0x085Cu,0x085Du,0x085Eu,0x085Fu,
        0x0860u,0x0861u,0x0862u,0x0863u,0x0864u,0x0865u,0x0866u,0x0867u,
        0x0868u,0x0869u,0x086Au,0x086Bu,0x086Cu,0x086Du,0x086Eu,0x086Fu,
        0x0870u,0x0871u,0x0872u,0x0873u,0x0874u,0x0875u,0x0876u,0x0877u,
        0x0878u,0x0879u,0x087Au,0x087Bu,0x087Cu,0x087Du,0x087Eu,0x087Fu,
        0x0880u,0x0881u,
        0x088Fu,
    };
    static const ULONG kPreemptPipe0Regs[]={
        REG_A7XX_SP_HLSQ_TIMEOUT_THRESHOLD_DP, /* 0xAE6B */
        0xAE6Du,
        REG_A6XX_UCHE_MODE_CNTL,               /* 0x0E01 */
        REG_A8XX_UCHE_CCHE_MODE_CNTL,          /* 0x0F01 */
        REG_A8XX_UCHE_CCHE_CACHE_WAYS,         /* 0x0F02 */
        REG_A8XX_UCHE_GBIF_GX_CONFIG,          /* 0x0E12 */
        REG_A8XX_UCHE_VARB_IDLE_TIMEOUT,       /* 0x0E10 */
        0x0E11u,                               /* UCHE (qcdxkm8480 0x14051ea80[7]) */
        REG_A8XX_UCHE_TRAP_BASE,               REG_A8XX_UCHE_TRAP_BASE+1u,
        REG_A8XX_UCHE_WRITE_THRU_BASE,         REG_A8XX_UCHE_WRITE_THRU_BASE+1u,
        REG_A8XX_UCHE_CCHE_WRITE_THRU_BASE,    REG_A8XX_UCHE_CCHE_WRITE_THRU_BASE+1u,
        REG_A8XX_UCHE_CCHE_TRAP_BASE,          REG_A8XX_UCHE_CCHE_TRAP_BASE+1u,
        REG_A8XX_UCHE_CCHE_GC_GMEM_RANGE_MIN,  REG_A8XX_UCHE_CCHE_GC_GMEM_RANGE_MIN+1u,
        REG_A8XX_SP_HLSQ_GC_GMEM_RANGE_MIN,    REG_A8XX_SP_HLSQ_GC_GMEM_RANGE_MIN+1u,
        REG_A6XX_TPL1_DBG_ECO_CNTL,            /* 0xB600 */
        REG_A6XX_TPL1_DBG_ECO_CNTL1,           /* 0xB602 */
        REG_A6XX_TPL1_NC_MODE_CNTL,            /* 0xB604 */
        /* TPL1 bicubic filter weights 0xB606..0xB619 */
        0xB606u,0xB607u,0xB608u,0xB609u,0xB60Au,
        0xB60Bu,0xB60Cu,0xB60Du,0xB60Eu,0xB60Fu,
        0xB610u,0xB611u,0xB612u,0xB613u,0xB614u,
        0xB615u,0xB616u,0xB617u,0xB618u,0xB619u,
        /* A830 extra non-context pipe-0 registers programmed in Core() */
        0x0E04u,                               /* UCHE_CACHE_WAYS */
        REG_A8XX_UCHE_HW_DBG_CNTL,             /* 0x0E16 */
        0x0F0Au, 0x0F0Bu,                      /* UCHE_CCHE_GC_GMEM_RANGE_MAX */
        REG_A8XX_VSC_KMD_DBG_ECO_CNTL,         /* 0x0DF0 */
    };
    /* Active pipes matching Core() (skip Pipe 3 LPAC when LPAC is not initialized, matching qcdxkm8480 0x1407811cc) */
    static const ULONG kActivePipes[]={1u,2u,4u,5u,6u,7u};
    static const ULONG kAllPipeRegs[]={
        REG_A8XX_CP_APRIV_CNTL_PIPE,           /* 0x084D */
        0x08B2u,                               /* CP_CHICKEN_DBG_PIPE */
        REG_A8XX_CP_HW_FAULT_STATUS_MASK_PIPE, /* 0x08B4 */
        REG_A8XX_CP_INTERRUPT_STATUS_MASK_PIPE,/* 0x08B8 */
    };
    static const ULONG kBrBvPipes[]={1u,2u};
    static const ULONG kBrBvRegs[]={
        REG_A8XX_GRAS_DBG_ECO_CNTL,            /* 0x8702 */
        0x8600u,                               /* GRAS (qcdxkm8480 0x14051e900[1]) */
        REG_A6XX_PC_AUTO_VERTEX_STRIDE,        /* 0x9E0A */
        REG_A8XX_PC_VIS_STREAM_CNTL,           /* 0x9E0D */
        REG_A8XX_PC_CONTEXT_SWITCH_STABILIZE_CNTL_1, /* 0x9E64 */
        REG_A8XX_PC_CHICKEN_BITS_1,            /* 0x9E50 */
        REG_A8XX_PC_CHICKEN_BITS_2,            /* 0x9F20 */
        REG_A8XX_PC_CHICKEN_BITS_3,            /* 0x9E22 */
        REG_A8XX_PC_CHICKEN_BITS_4,            /* 0x9E23 */
        REG_A7XX_VFD_DBG_ECO_CNTL,             /* 0xA600 */
        REG_A8XX_VFD_CB_BV_THRESHOLD,          /* 0xA639 */
        REG_A8XX_VFD_CB_BR_THRESHOLD,          /* 0xA63A */
        REG_A8XX_VFD_CB_BUSY_REQ_CNT,          /* 0xA63B */
        REG_A8XX_VFD_CB_LP_REQ_CNT,            /* 0xA63C */
        REG_A8XX_VPC_FLATSHADE_MODE_CNTL,      /* 0x9741 */
        REG_A8XX_GRAS_NC_MODE_CNTL,            /* 0x8700 */
        0x084Eu,                               /* CP pipe reg (qcdxkm8480 0x14051e900[27]) */
    };
    static const ULONG kBrOnlyRegs[]={
        REG_A7XX_RB_CCU_CNTL,                  /* 0x8E07 */
        REG_A8XX_RB_RESOLVE_PREFETCH_CNTL,     /* 0x8F01 */
        REG_A8XX_RB_CMP_DBG_ECO_CNTL,          /* 0x8F02 */
        REG_A7XX_RB_CCU_DBG_ECO_CNTL,          /* 0x8E06 */
        REG_A8XX_RB_CCU_NC_MODE_CNTL,          /* 0x8E08 */
        REG_A8XX_RB_CMP_NC_MODE_CNTL,          /* 0x8F00 */
        REG_A6XX_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE, /* 0x8E50 */
        REG_A8XX_RB_GC_GMEM_PROTECT,           /* 0x8E09 (32-bit) */
        0x08AFu,                               /* CP BR reg (qcdxkm8480 0x14051e900[29]) */
        0x8E01u,                               /* RB reg (qcdxkm8480 0x14051e900[30]) */
    };
    RtlZeroMemory(g->PwrupReglist.Cpu,GPU_PWRUP_REGLIST_SIZE);
    GPU_PWRUP_REGLIST_HDR *hdr=(GPU_PWRUP_REGLIST_HDR *)g->PwrupReglist.Cpu;
    GPU_U32 *out=(GPU_U32 *)(g->PwrupReglist.Cpu+sizeof(GPU_PWRUP_REGLIST_HDR));
    ULONG maxWords=(GPU_PWRUP_REGLIST_SIZE-sizeof(GPU_PWRUP_REGLIST_HDR))/4u;
    ULONG w=0u;
    ULONG ifpcCnt=0u,preemptCnt=0u,dynCnt=0u;

    Pipe(g,0);
    for(ULONG i=0u;i<RTL_NUMBER_OF(kIfpcPipe0Regs) && w+2u<=maxWords && ifpcCnt<255u;i++) {
        ULONG reg=kIfpcPipe0Regs[i];
        ULONG val=(reg==REG_A8XX_CP_SQE_CNTL)?1u:
                  (reg==REG_A8XX_RBBM_INT_0_MASK && g->RbbmIntMask)?g->RbbmIntMask:Gr(g,reg);
        if(val==0xDEAFBEADu)continue;
        out[w++]=reg;
        out[w++]=val;
        ifpcCnt++;
    }
    for(ULONG i=0u;i<RTL_NUMBER_OF(kPreemptPipe0Regs) && w+2u<=maxWords && preemptCnt<255u;i++) {
        ULONG reg=kPreemptPipe0Regs[i];
        ULONG val=Gr(g,reg);
        if(val==0xDEAFBEADu)continue;
        out[w++]=reg;
        out[w++]=val;
        preemptCnt++;
    }
    for(ULONG pi=0u;pi<RTL_NUMBER_OF(kActivePipes);pi++) {
        ULONG p=kActivePipes[pi];
        Pipe(g,p);
        for(ULONG i=0u;i<RTL_NUMBER_OF(kAllPipeRegs) && w+3u<=maxWords;i++) {
            ULONG reg=kAllPipeRegs[i];
            ULONG val=Gr(g,reg);
            if(val==0xDEAFBEADu)continue;
            out[w++]=p<<12;
            out[w++]=reg;
            out[w++]=val;
            dynCnt++;
        }
    }
    for(ULONG pi=0u;pi<RTL_NUMBER_OF(kBrBvPipes);pi++) {
        ULONG p=kBrBvPipes[pi];
        Pipe(g,p);
        for(ULONG i=0u;i<RTL_NUMBER_OF(kBrBvRegs) && w+3u<=maxWords;i++) {
            ULONG reg=kBrBvRegs[i];
            ULONG val=Gr(g,reg);
            if(val==0xDEAFBEADu)continue;
            out[w++]=p<<12;
            out[w++]=reg;
            out[w++]=val;
            dynCnt++;
        }
    }
    Pipe(g,1);
    for(ULONG i=0u;i<RTL_NUMBER_OF(kBrOnlyRegs) && w+3u<=maxWords;i++) {
        ULONG reg=kBrOnlyRegs[i];
        ULONG val=(reg==REG_A8XX_RB_GC_GMEM_PROTECT)?0x0C000000u:Gr(g,reg);
        if(val==0xDEAFBEADu)continue;
        out[w++]=1u<<12;
        out[w++]=reg;
        out[w++]=val;
        dynCnt++;
    }
    Pipe(g,0);
    /* Match qcdxkm8480.sys (0x140781360..0x1407813cc): append pipe-0 perfctr enables to DynamicList */
    if(w+6u<=maxWords) {
        out[w++]=0u; out[w++]=0x0460u; out[w++]=1u; dynCnt++;
        out[w++]=0u; out[w++]=0x0500u; out[w++]=1u; dynCnt++;
    }
    hdr->GpuReq=0u;
    hdr->CpuReq=0u;
    hdr->Turn=0u;
    hdr->IfpcListLen=(unsigned char)ifpcCnt;
    hdr->PreemptionListLen=(unsigned char)preemptCnt;
    hdr->DynamicListLen=(unsigned short)dynCnt;
    KeMemoryBarrier();
}
VOID GpuUpdateIfpcPwrupReg(GPU *g,ULONG reg,ULONG value) {
    if(!g || !g->PwrupReglist.Cpu)return;
    GPU_PWRUP_REGLIST_HDR *hdr=(GPU_PWRUP_REGLIST_HDR *)g->PwrupReglist.Cpu;
    GPU_U32 *out=(GPU_U32 *)(g->PwrupReglist.Cpu+sizeof(GPU_PWRUP_REGLIST_HDR));
    ULONG ifpcCnt=(ULONG)hdr->IfpcListLen;
    ULONG maxWords=(GPU_PWRUP_REGLIST_SIZE-sizeof(GPU_PWRUP_REGLIST_HDR))/4u;
    for(ULONG i=0u;i<ifpcCnt && i*2u+2u<=maxWords;i++) {
        if(out[i*2u]==reg) {
            out[i*2u+1u]=value;
            KeMemoryBarrier();
            return;
        }
    }
}
static VOID UpdateDynamicPwrupReglist(GPU *g,ULONG aperture,ULONG reg,ULONG value) {
    if(!g || !g->PwrupReglist.Cpu)return;
    GPU_PWRUP_REGLIST_HDR *hdr=(GPU_PWRUP_REGLIST_HDR *)g->PwrupReglist.Cpu;
    GPU_U32 *out=(GPU_U32 *)(g->PwrupReglist.Cpu+sizeof(GPU_PWRUP_REGLIST_HDR));
    ULONG dynOff=((ULONG)hdr->IfpcListLen+(ULONG)hdr->PreemptionListLen)*2u;
    ULONG dynCnt=(ULONG)hdr->DynamicListLen;
    ULONG maxWords=(GPU_PWRUP_REGLIST_SIZE-sizeof(GPU_PWRUP_REGLIST_HDR))/4u;
    for(ULONG i=0u;i<dynCnt && dynOff+i*3u+3u<=maxWords;i++) {
        if(out[dynOff+i*3u]==aperture && out[dynOff+i*3u+1u]==reg) {
            out[dynOff+i*3u+2u]=value;
            KeMemoryBarrier();
            return;
        }
    }
    if(dynOff+dynCnt*3u+3u<=maxWords) {
        out[dynOff+dynCnt*3u]=aperture;
        out[dynOff+dynCnt*3u+1u]=reg;
        out[dynOff+dynCnt*3u+2u]=value;
        hdr->DynamicListLen=(unsigned short)(dynCnt+1u);
        KeMemoryBarrier();
    }
}
#endif
static NTSTATUS Core(GPU *g) {

    Gw(g,REG_A6XX_GMU_HOST2GMU_INTR_SET,1u<<30);
    NTSTATUS status=GpuPoll(g->Registers,REG_A6XX_GMU_GMU2HOST_INTR_INFO*4,0x80000000,0x80000000,100000);
    Gw(g,REG_A6XX_GMU_GMU2HOST_INTR_CLR,0x80000000);
    if(!NT_SUCCESS(status)) {
        g->StartFailSubStage=0x40u;
        g->StartFailReg0=Gr(g,REG_A6XX_GMU_GMU2HOST_INTR_INFO);
        g->StartFailReg1=Gr(g,REG_A8XX_GMU_GX_PWR_STATUS);
        return status;
    }
#ifdef QCDX_KM_8750
    g->IfpcBootOobHeld=1u;
    g->IfpcActive=0u;
    g->IfpcGpuOobRef=0u;
    /* Match Xiaomi 15 gen8_gpu_boot (0x5a868 -> 0x5a888): send HFI_MSG_START (10) and enable
     * GMU power counters (0x1FC40/0x1FC41/0x1FC10) right after OOB_BOOT_SLUMBER is held. */
    status=GpuGmuNotifyGpuStart(g);
    if(!NT_SUCCESS(status)){g->StartFailSubStage=0x41u;return status;}
#endif
    g->Stage=6;
    Pipe(g,0);Gw(g,REG_A6XX_GBIF_HALT,0);Gw(g,REG_A8XX_RBBM_GBIF_HALT,0);
    Gw(g,REG_A6XX_RBBM_SECVID_TSB_CNTL,0);Gw64(g,REG_A6XX_RBBM_SECVID_TSB_TRUSTED_BASE,0);Gw(g,REG_A6XX_RBBM_SECVID_TSB_TRUSTED_SIZE,0);
    Gw(g,REG_A8XX_RBBM_PERFCTR_GPU_BUSY_MASKED,MAXULONG);
#ifdef QCDX_KM_8750
    Gw(g,0x0460u,1u); /* RBBM_PERFCTR_CNTL (matches stock gen8_start) */
    Gw(g,0x0500u,1u); /* RBBM_SLICE_PERFCTR_CNTL */
#endif
    for(ULONG i=0;i<RTL_NUMBER_OF(GpuRegisters);i++)for(ULONG p=0;p<3;p++)if(GpuRegisters[i].Pipes&(1u<<p)) {
        if(GpuRegisters[i].Register==REG_A8XX_RB_GC_GMEM_PROTECT)continue;
#ifdef QCDX_KM_8750
        if(GpuRegisters[i].Register==REG_A7XX_RB_CCU_DBG_ECO_CNTL && ((g->KgslRegFix&1u) || g->RefRegInit))continue;
        ULONG regVal=GpuRegisters[i].Value;
        if((g->KgslRegFix&1u) && GpuRegisters[i].Register==REG_A6XX_TPL1_DBG_ECO_CNTL1)regVal=0x00000724u;
        Pipe(g,p);Gw(g,GpuRegisters[i].Register,regVal);
#else
        Pipe(g,p);Gw(g,GpuRegisters[i].Register,GpuRegisters[i].Value);
#endif
    }
#ifdef QCDX_KM_8750
    if(g->RefRegInit && !(g->KgslRegFix&1u)) {
        /*
         * RB_CCU_DBG_ECO_CNTL: preserve hardware reset bits and only set bits[13:12]=2 and bit 9,
         * matching the reference SM8750 KMD read-modify-write (0x140607f08 / 0x1406080e8)
         * instead of overwriting the whole register with 0x2200.
         */
        Pipe(g,1);
        ULONG eco=Gr(g,REG_A7XX_RB_CCU_DBG_ECO_CNTL);
        eco=(eco&~0x3000u)|0x2000u|0x200u;
        Gw(g,REG_A7XX_RB_CCU_DBG_ECO_CNTL,eco);
    }
    if(g->RefRegInit) {
        /* TPL1 bicubic filter weight table 0xB606..0xB619 (reference Adreno 830 R1 table 0x1402f14f0). */
        static const ULONG kTpl1BicubicWeights[20]={
            0x00000000u,0x3FE05FF4u,0x3FA0EBEEu,0x3F5193EDu,0x3F0243F0u,
            0x00000000u,0x3FD093E8u,0x3F4133DCu,0x3EA1DFDBu,0x3E0283E0u,
            0x0000AC2Bu,0x0000F01Du,0x00114412u,0x0021980Au,0x0051EC05u,
            0x0000380Eu,0x3FF09001u,0x3FC10BFAu,0x3F9193F7u,0x3F7227F7u,
        };
        Pipe(g,0);
        for(ULONG i=0;i<RTL_NUMBER_OF(kTpl1BicubicWeights);i++)Gw(g,0xB606u+i,kTpl1BicubicWeights[i]);
    }
    if(g->KgslRegFix&1u) {
        Pipe(g,0);Gw(g,0x0E04u,0x00080000u); /* UCHE_CACHE_WAYS from stock gen8_0_0_nonctxt_regs */
    }
#endif
    Pipe(g,0);
    Gw64(g,REG_A8XX_UCHE_CCHE_GC_GMEM_RANGE_MIN,0x4000000);Gw64(g,REG_A8XX_SP_HLSQ_GC_GMEM_RANGE_MIN,0x4000000);
    static const ULONG traps[]={REG_A8XX_UCHE_WRITE_THRU_BASE,REG_A8XX_UCHE_TRAP_BASE,REG_A8XX_UCHE_CCHE_WRITE_THRU_BASE,REG_A8XX_UCHE_CCHE_TRAP_BASE};
    for(ULONG i=0;i<RTL_NUMBER_OF(traps);i++)Gw64(g,traps[i],0x1FFFFFFFFF000ULL);
    Gw(g,REG_A6XX_SP_NC_MODE_CNTL,0x26);Gw(g,REG_A6XX_TPL1_NC_MODE_CNTL,6);
    for(ULONG p=1;p<=2;p++){Pipe(g,p);Gw(g,REG_A8XX_GRAS_NC_MODE_CNTL,0x60);}
    Pipe(g,1);Gw(g,REG_A8XX_RB_CCU_NC_MODE_CNTL,6);Gw(g,REG_A8XX_RB_CMP_NC_MODE_CNTL,0x20006);
#ifdef QCDX_KM_8750
    ActivateGpuLlcc(g);
#endif
#ifdef QCDX_KM_8750
    for(ULONG p=1;p<=7;p++) {
        if(p==3)continue;
        Pipe(g,p);Gw(g,REG_A8XX_CP_APRIV_CNTL_PIPE,p==1?0x6F:0xF);
        Gw(g,REG_A8XX_CP_HW_FAULT_STATUS_MASK_PIPE,0xFFFFFFFF);
        Gw(g,REG_A8XX_CP_INTERRUPT_STATUS_MASK_PIPE,0xFFFFFFFF);
    }
#else
    for(ULONG p=1;p<=5;p++) {
        if(p==3)continue;
        Pipe(g,p);Gw(g,REG_A8XX_CP_APRIV_CNTL_PIPE,p==1?0x6F:0xF);
        Gw(g,REG_A8XX_CP_HW_FAULT_STATUS_MASK_PIPE,0xFFFFFFFF);
        Gw(g,REG_A8XX_CP_INTERRUPT_STATUS_MASK_PIPE,0xFFFFFFFF);
    }
#endif
    Pipe(g,0);Gw(g,REG_A8XX_CP_INTERRUPT_STATUS_MASK_GLOBAL,0xFFFFFFFF);
#ifdef QCDX_KM_8750
    Gw(g,REG_A8XX_RBBM_INT_CLEAR_CMD,0xFFFFFFFFu);
    g->RbbmIntMask=A8XX_RBBM_INT_0_MASK_DEFAULT;
    Gw(g,REG_A8XX_RBBM_INT_0_MASK,g->RbbmIntMask);
#else
    Gw(g,REG_A8XX_RBBM_INT_0_MASK,0xFFFFFFFF);
#endif
    Gw64(g,REG_A8XX_CP_SQE_INSTR_BASE,g->Sqe.Address);
    Gw64(g,REG_A8XX_CP_AQE_INSTR_BASE_0,g->Aqe.Address);
#ifdef QCDX_KM_8750
    Gw64(g,0x81Au,g->Aqe.Address); /* REG_A8XX_CP_AQE_INSTR_BASE_1 (qcdxkm8480 0x140780bc4) */
#endif
    Gw64(g,REG_A6XX_CP_RB_BASE,g->Ring.Address);Gw(g,REG_A6XX_CP_RB_CNTL,0x20C);
    Gw64(g,REG_A6XX_CP_RB_RPTR_ADDR,g->Memory.Address+64);Gw64(g,REG_A8XX_CP_RB_RPTR_ADDR_BV,g->Memory.Address+68);
#ifdef QCDX_KM_8750
    if(g->NrRings>1u) {
        /* Linux a8xx_gpu.c:725 + a8xx_preempt_hw_init: enable GMEM save/restore on PIPE_BR & init all 4 ring records */
        Pipe(g,1);Gw(g,REG_A6XX_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE,1u);Pipe(g,0);
        ULONGLONG defaultRoot=g->Vm[0].Tables.Physical;
        for(ULONG r=0u;r<g->NrRings;r++) {
            *(volatile ULONGLONG *)(g->Memory.Cpu+GpuRingFenceOff(r))=0ULL;
            *(volatile ULONGLONG *)(g->Memory.Cpu+GpuRingBvFenceOff(r))=0ULL;
            *(volatile ULONG *)(g->Memory.Cpu+GpuRingRptrOff(r))=0u;
            *(volatile ULONG *)(g->Memory.Cpu+GpuRingBvRptrOff(r))=0u;
            *(volatile ULONGLONG *)(g->Memory.Cpu+GpuRingTtbr0Off(r))=defaultRoot;
            *(volatile ULONG *)(g->Memory.Cpu+GpuRingCtxIdrOff(r))=0u;
            GpuPreemptInitRecord((GPU_PREEMPT_RECORD *)g->Rings[r].PreemptRecord.Cpu,
                                 RingBo(g,r)->Address,
                                 g->Memory.Address+GpuRingRptrOff(r),
                                 g->Memory.Address+GpuRingBvRptrOff(r));
            GpuPreemptInitSmmuInfo((GPU_SMMU_INFO *)g->Rings[r].SmmuInfo.Cpu,defaultRoot);
            if(g->Rings[r].PreemptRecord.Cpu) {
                PUCHAR sc=g->Rings[r].PreemptRecord.Cpu+GPU_PREEMPT_SMMU_SCRATCH_OFF;
                ((PULONG)sc)[0]=GPU_SMMU_INFO_MAGIC;
                ((PULONG)sc)[1]=0u;
                ((PULONGLONG)(sc+8))[0]=defaultRoot;
            }
            g->Rings[r].WriteIndex=0;
            g->Rings[r].HwWptr=0u;
            g->Rings[r].Submitted=0;
            g->Rings[r].HeadPacked=0;
            g->Rings[r].HwSubmitted=0ULL;
            g->Rings[r].LastRoot=0ULL;
            g->Rings[r].LastContextValid=FALSE;
            g->Rings[r].LastContextCookie=0ULL;
        }
        (VOID)GpuBuildPreemptPostamble((GPU_U32 *)g->PreemptPostamble.Cpu,
                                       GPU_PREEMPT_POSTAMBLE_SIZE/4u,1);
        g->PostambleEnabled=TRUE;
        KeMemoryBarrier();
        Gw64(g,REG_A8XX_CP_CONTEXT_SWITCH_SMMU_INFO,0ULL);
        g->CurRing=0u;g->NextRing=GPU_MAX_RINGS;
        InterlockedExchange(&g->PreemptState,GPU_PREEMPT_NONE);
        InterlockedExchange(&g->RingSwitchPending,0);
        g->RingSwitchWaitStart=0ULL;
    }
#endif
    g->WriteIndex=0;Gw(g,REG_A8XX_CP_SQE_CNTL,1);
    Emit(g,Packet(CP_THREAD_CONTROL,1));Emit(g,1u<<27);
#ifdef QCDX_KM_8750
    /* Match qcdxkm8480.sys (0x1407810ec..0x1407813dc): populate PwrupReglist BEFORE CP_ME_INIT
     * so SQE sees the final IfpcListLen/PreemptionListLen/DynamicListLen on boot. */
    ULONGLONG pwrupVa=(g->PwrupReglist.Address)?g->PwrupReglist.Address:(g->Memory.Address+256ULL);
    PatchPwrupReglist(g);
    Emit(g,Packet(CP_ME_INIT,7));Emit(g,0x14B);Emit(g,3);Emit(g,0x20000000);Emit(g,2);
    Emit(g,(ULONG)pwrupVa);Emit(g,(ULONG)(pwrupVa>>32));Emit(g,0x80000000);
#else
    Emit(g,Packet(CP_ME_INIT,7));Emit(g,0x14B);Emit(g,3);Emit(g,0x20000000);Emit(g,2);
    Emit(g,(ULONG)g->Memory.Address+256);Emit(g,(ULONG)(g->Memory.Address>>32));Emit(g,0x80000000);
#endif

    status=Idle(g);if(!NT_SUCCESS(status)){g->StartFailSubStage=0x42u;g->StartFailReg0=Gr(g,REG_A6XX_CP_RB_RPTR);g->StartFailReg1=g->WriteIndex;return status;}
    Emit(g,Packet(CP_SET_SECURE_MODE,1));Emit(g,0);

    status=Idle(g);if(!NT_SUCCESS(status)){g->StartFailSubStage=0x43u;g->StartFailReg0=Gr(g,REG_A6XX_CP_RB_RPTR);g->StartFailReg1=g->WriteIndex;return status;}
    Pipe(g,1);Gw(g,REG_A8XX_RB_GC_GMEM_PROTECT,0x0C000000);Pipe(g,0);
#ifdef QCDX_KM_8750
    /* Re-snapshot PwrupReglist after CP_ME_INIT + CP_SET_SECURE_MODE 0 + RB_GC_GMEM_PROTECT
     * while GPU is 100% idle so any CP registers initialized by CP_ME_INIT (0x8B2/0x84E/0x8AF/
     * CP_PROTECT) are captured with their post-init values rather than pre-init reset values. */
    PatchPwrupReglist(g);
    UpdateDynamicPwrupReglist(g,1u<<12,REG_A8XX_RB_GC_GMEM_PROTECT,0x0C000000u);
#endif
    Gw(g,REG_A8XX_RBBM_CGC_0_PC,0x702);
#ifdef QCDX_KM_8750
    /* Match stock Xiaomi 15 Android gen8_ao_hwcg_regs (msm_kgsl.ko .rodata+0x13200). */
    Gw(g,0x23B09,0x20000);Gw(g,0x23B0A,0x10111);Gw(g,0x23B0B,0x5555);
#else
    Gw(g,0x23B09,0);Gw(g,0x23B0A,0x110111);Gw(g,0x23B0B,0x55555);
#endif
    Gw(g,REG_A8XX_RBBM_CLOCK_CNTL_GLOBAL,1);Gw(g,REG_A8XX_RBBM_CGC_GLOBAL_LOAD_CMD,1);Gw(g,REG_A8XX_RBBM_CGC_P2S_TRIG_CMD,1);
    status=GpuPoll(g->Registers,REG_A8XX_RBBM_CGC_P2S_STATUS*4,1,1,100);
    if(!NT_SUCCESS(status)){g->StartFailSubStage=0x44u;g->StartFailReg0=Gr(g,REG_A8XX_RBBM_CGC_P2S_STATUS);return status;}
    Gw(g,REG_A8XX_RBBM_CLOCK_CNTL_GLOBAL,0);
    Gw(g,0x23b0e,0xff000000);
    g->Stage=6;
    Emit(g,Packet(CP_MEM_WRITE,3));Emit(g,(ULONG)g->Memory.Address+128);Emit(g,0);Emit(g,0x08308750);
    Fence(g);status=GpuWait(g,g->Submitted,10000000);
    if(!NT_SUCCESS(status)){g->StartFailSubStage=0x45u;g->StartFailReg0=Gr(g,REG_A6XX_CP_RB_RPTR);g->StartFailReg1=*(volatile ULONG *)g->Memory.Cpu;}
    if(NT_SUCCESS(status) && *(volatile ULONG *)(g->Memory.Cpu+128)!=0x08308750){status=STATUS_DEVICE_DATA_ERROR;g->StartFailSubStage=0x46u;}
#ifdef QCDX_KM_8750
    if(NT_SUCCESS(status) && g->NrRings>1u) {
        /* Linux a8xx_preempt_start (a8xx_gpu.c:473-491): program RB0 pseudo-regs + postamble & yield,
         * followed by IFPC_ENABLE (0x100) so CP permits IFPC collapse on idle boot. */
        ULONG w=g->WriteIndex;
        EmitRingWord(g,0u,&w,Packet(CP_THREAD_CONTROL,1u));EmitRingWord(g,0u,&w,1u);
        EmitRingWord(g,0u,&w,Packet(CP_SET_PROTECTED_MODE,1u));EmitRingWord(g,0u,&w,0u);
        EmitPseudoRegAndAmble(g,0u,&w,g->Vm[0].Tables.Physical,TRUE);
        EmitRingWord(g,0u,&w,Packet(CP_THREAD_CONTROL,1u));EmitRingWord(g,0u,&w,0x80000003u);
        EmitRingWord(g,0u,&w,Packet(CP_SET_MARKER,1u));EmitRingWord(g,0u,&w,GPU_MARKER_IFPC_ENABLE);
        EmitYield(g,0u,&w);
        g->WriteIndex=w;
        status=Idle(g);
        if(NT_SUCCESS(status)) {
            g->Rings[0].WriteIndex=(LONG)g->WriteIndex;
            g->Rings[0].HwWptr=g->WriteIndex & GPU_RING_MASK;
            g->Rings[0].Submitted=(LONG64)g->Submitted;
            g->Rings[0].HwSubmitted=g->Submitted;
            g->Rings[0].HeadPacked=(LONG64)((((ULONGLONG)(g->WriteIndex & GPU_RING_MASK))<<32) | (g->Submitted & 0xFFFFFFFFULL));
        }
    } else if(NT_SUCCESS(status) && g->IfpcArmed) {
        Emit(g,Packet(CP_THREAD_CONTROL,1u));Emit(g,0x80000003u);
        Emit(g,Packet(CP_SET_MARKER,1u));Emit(g,GPU_MARKER_IFPC_ENABLE);
        status=Idle(g);
    }
    /* Release OOB_BOOT_SLUMBER when IFPC is active (EnableIfpc == 1), matching gen8_gpu_boot 0x5a9f8.
     * In EnableIfpc == 2 (boot-safe armed mode), keep OOB_BOOT_SLUMBER held until hot-flipped to 1. */
    if(NT_SUCCESS(status) && g->IfpcArmed && g->EnableIfpc==1u && g->IfpcBootOobHeld) {
        GpuOobClear(g,GPU_OOB_BOOT_SLUMBER);
        g->IfpcBootOobHeld=0u;
        g->IfpcActive=1u;
    }
#endif
    return status;
}
static NTSTATUS StartLocked(GPU *g) {
    KIRQL contextIrql;KeAcquireSpinLock(&g->RingLock,&contextIrql);
    g->LastContextValid=FALSE;g->LastContextCookie=g->LastRoot=0;
#ifdef QCDX_KM_8750
    for(ULONG r=0u;r<GPU_MAX_RINGS;r++) {
        g->Rings[r].LastContextValid=FALSE;g->Rings[r].LastContextCookie=0ULL;g->Rings[r].LastRoot=0ULL;
        g->Rings[r].WaitStartTime=0ULL;
        g->Rings[r].WriteIndex=0;g->Rings[r].HwWptr=0u;g->Rings[r].Submitted=0;
        g->Rings[r].HeadPacked=0;g->Rings[r].HwSubmitted=0ULL;
    }
    g->CurRing=0u;g->NextRing=GPU_MAX_RINGS;
    g->RbbmIntMask=0u;
    InterlockedExchange(&g->PreemptState,GPU_PREEMPT_NONE);
    InterlockedExchange(&g->RingSwitchPending,0);
    g->RingSwitchWaitStart=0ULL;
#endif
    KeReleaseSpinLock(&g->RingLock,contextIrql);
    g->Fault=0;g->Submitted=0;g->Sequence=0;g->GmuResetReleased=FALSE;g->GmuStartNotified=FALSE;
    g->StartFailSubStage=0;g->StartFailReg0=0;g->StartFailReg1=0;g->StartFailReg2=0;
    g->StartFailRscc=0;g->StartFailDbg0=0;g->StartFailDbg1=0;
    g->LastSubmitTime=g->PendingSince=g->RaisedAt=0;
    g->Stage=1;
    START_STAGE(DadaRenderPower);
    NTSTATUS status=GpuPower(g,TRUE);
    if(NT_SUCCESS(status)){
        g->Powered=TRUE;g->Stage=2;
        START_STAGE(DadaRenderMmu);
        status=GpuMmuStart(g);
        if(!NT_SUCCESS(status) && !g->StartFailSubStage)g->StartFailSubStage=0x20u;
    }
    if(NT_SUCCESS(status)){
        START_STAGE(DadaRenderBuffers);
        status=Buffers(g);
        if(!NT_SUCCESS(status) && !g->StartFailSubStage)g->StartFailSubStage=0x21u;
    }
    if(NT_SUCCESS(status)){
        g->Stage=3;
        START_STAGE(DadaRenderGmu);
        status=GpuGmuStart(g);
    }
    if(NT_SUCCESS(status)){
        START_STAGE(DadaRenderCore);
        status=Core(g);
    }
    if(NT_SUCCESS(status)){KIRQL old;KeAcquireSpinLock(&g->RingLock,&old);g->Stage=7;g->Online=TRUE;KeReleaseSpinLock(&g->RingLock,old);}
    else {g->Fault=(ULONG)status;GpuStop(g);}
    return status;
}
static VOID StopLocked(GPU *g) {
    /* Serialize the Online gate with the ring producer before any ring or
       completion storage can be freed. Submit rechecks it inside RingLock. */
    KIRQL old;KeAcquireSpinLock(&g->RingLock,&old);g->Online=FALSE;KeReleaseSpinLock(&g->RingLock,old);
    if(g->Powered && g->Stage>=6) {
#ifdef QCDX_KM_8750
        if(g->NrRings>1u) {
            Gw(g,REG_A8XX_GMU_PWR_COL_PREEMPT_KEEPALIVE,0u);
            InterlockedExchange(&g->PreemptState,GPU_PREEMPT_NONE);
            g->CurRing=0u;g->NextRing=GPU_MAX_RINGS;
        }
        if(g->Fault) {
            /* Match AuxiliaryOS a8xx-gmu.c adreno_gen8_gmu_stop(force): do not send OOB
             * requests to a potentially wedged GMU; only halt CP/RBBM if GX is already on
             * and unfenced, then halt GBIF unconditionally after RSCC sleep. */
            g->IfpcActive=0u;
            if(GpuGxIsOn(g) && (Gr(g,REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u)==0u) {
                g->RbbmIntMask=0u;
                Gw(g,REG_A8XX_RBBM_INT_0_MASK,0u);
                Gw(g,REG_A8XX_CP_SQE_CNTL,3u);
            }
        }
        if(g->IfpcBootOobHeld) {
            if(!g->Fault)GpuOobClear(g,GPU_OOB_BOOT_SLUMBER);
            g->IfpcBootOobHeld=0u;
        }
#else
        Gw(g,REG_A8XX_CP_SQE_CNTL,3);Gw(g,REG_A6XX_GMU_HOST2GMU_INTR_SET,0x80000000);
        for(ULONG bit=1;bit<=2;bit++) {
            Gw(g,REG_A6XX_GBIF_HALT,bit);GpuPoll(g->Registers,0x3C46*4,bit,bit,10000);
        }
        Gw(g,REG_A6XX_GBIF_HALT,0);
#endif
    }
    if(g->Powered && g->Stage>=3)GpuGmuStop(g);
#ifdef QCDX_KM_8750
    if(g->Powered && g->Stage>=3) {
        /* Match qualcomm-linux/kgsl & AuxiliaryOS adreno_gen8_gmu_stop():
         * halt GBIF unconditionally AFTER gen8_rscc_sleep_sequence() while CX GDSC is still on. */
        for(ULONG bit=1;bit<=2;bit++) {
            Gw(g,REG_A6XX_GBIF_HALT,bit);GpuPoll(g->Registers,0x3C46*4,bit,bit,10000);
        }
        Gw(g,REG_A6XX_GBIF_HALT,0);
    }
#endif
    BOOLEAN powered=g->Powered;g->Powered=FALSE;KeMemoryBarrier();
    if(g->Synchronize)g->Synchronize(g->Host);
    if(powered)GpuMmuStop(g);
#ifdef QCDX_KM_8750
    g->NrRings=1u;
    GPU_BO *internal[]={&g->Cache,&g->Dummy,&g->Debug,&g->Log,&g->Hfi,&g->Sqe,&g->Aqe,&g->Ring,&g->Memory,&g->CtxSave,&g->PreemptPostamble,&g->PwrupReglist};
    for(ULONG r=0u;r<GPU_MAX_RINGS;r++) {
        if(r>0u)GpuFree(&g->Rings[r].Ring);
        GpuFree(&g->Rings[r].SmmuInfo);
        GpuFree(&g->Rings[r].PreemptRecord);
    }
#else
    GPU_BO *internal[]={&g->Cache,&g->Dummy,&g->Debug,&g->Log,&g->Hfi,&g->Sqe,&g->Aqe,&g->Ring,&g->Memory};
#endif
    for(ULONG i=0;i<RTL_NUMBER_OF(internal);i++)GpuFree(internal[i]);
    if(g->ClockMask)GpuPower(g,FALSE);
}

NTSTATUS GpuStart(GPU *g) {
    KeWaitForSingleObject(&g->MappingLock,Executive,KernelMode,FALSE,NULL);
    KeWaitForSingleObject(&g->PowerLock,Executive,KernelMode,FALSE,NULL);
    NTSTATUS status=StartLocked(g);KeReleaseMutex(&g->PowerLock,FALSE);KeReleaseMutex(&g->MappingLock,FALSE);return status;
}
VOID GpuStop(GPU *g) {
    KeWaitForSingleObject(&g->MappingLock,Executive,KernelMode,FALSE,NULL);
    KeWaitForSingleObject(&g->PowerLock,Executive,KernelMode,FALSE,NULL);
    StopLocked(g);KeReleaseMutex(&g->PowerLock,FALSE);KeReleaseMutex(&g->MappingLock,FALSE);
}

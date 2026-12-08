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
    KeMemoryBarrier();Gw(g,REG_A6XX_CP_RB_WPTR,g->WriteIndex&8191);
}
static NTSTATUS Idle(GPU *g) {
    Flush(g);
    return GpuPoll(g->Registers,REG_A6XX_CP_RB_RPTR*4,8191,g->WriteIndex&8191,1000000);
}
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
NTSTATUS GpuSubmitRootBatch(GPU *g,const GPU_IB *entries,ULONG count,ULONGLONG root,ULONGLONG cookie) {
    if(g->Fault)return (NTSTATUS)g->Fault;
    if(!g->Online || !entries || !count || count>GPU_MAX_COMMANDS)return STATUS_INVALID_PARAMETER;
    for(ULONG i=0;i<count;i++)if(!entries[i].Words || entries[i].Words>0xfffff ||
        (entries[i].Address&3) || !entries[i].Address || entries[i].Address>=0x8000000000ULL ||
        (ULONGLONG)entries[i].Words*4>0x8000000000ULL-entries[i].Address)return STATUS_INVALID_PARAMETER;
    KIRQL old;KeAcquireSpinLock(&g->RingLock,&old);
    if(!g->Online || !g->Ring.Mdl || !g->Ring.Cpu || !g->Memory.Mdl || !g->Memory.Cpu){KeReleaseSpinLock(&g->RingLock,old);return STATUS_DEVICE_NOT_READY;}
    ULONG read=Gr(g,REG_A6XX_CP_RB_RPTR)&8191;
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
NTSTATUS GpuRestoreDefaultRoot(GPU *g,ULONGLONG targetRoot) {
    if(!g || g->Fault)return g?(NTSTATUS)g->Fault:STATUS_INVALID_PARAMETER;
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
    ULONG read=Gr(g,REG_A6XX_CP_RB_RPTR)&8191;
    ULONG space=(read-g->WriteIndex-1)&8191;
    if(!n || space<n+48u || g->Submitted>=MAXULONG-1) {
        KeReleaseSpinLock(&g->RingLock,old);return STATUS_DEVICE_BUSY;
    }
    Emit(g,Packet(CP_THREAD_CONTROL,1));Emit(g,0x80000003u);
    for(ULONG i=0;i<n;i++)Emit(g,restoreWords[i]);
    g->LastRoot=defaultRoot;g->LastContextValid=FALSE;
    g->LastSubmitTime=KeQueryInterruptTime();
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
    if(NT_SUCCESS(status))status=GpuAllocate(&g->CtxSave,0x200000u);
    if(NT_SUCCESS(status))status=GpuMap(g,0,&g->CtxSave,0x40100000ULL);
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
        Pipe(g,0);
        Gw(g,0x0460u,1u); /* RBBM_PERFCTR_CNTL */
        Gw(g,0x0500u,1u); /* RBBM_SLICE_PERFCTR_CNTL */
        if(pipe)Pipe(g,pipe);
        Gw(g,selReg,countable);
        if(selReg>=0x0441u && selReg<=0x0444u)Gw(g,0x05E0u+(selReg-0x0441u),countable);
        else if(selReg>=0x9E30u && selReg<=0x9E3Fu)Gw(g,0x9F00u+(selReg-0x9E30u),countable);
        if(pipe)Pipe(g,0);
        status=STATUS_SUCCESS;
    }
    KeReleaseMutex(&g->PowerLock,FALSE);
    return status;
}
NTSTATUS GpuPerfCounterRead(GPU *g,ULONG regLo,BOOLEAN doFlush,PULONG outLo,PULONG outHi) {
    if(!g || !regLo || !outLo || !outHi || KeGetCurrentIrql()>PASSIVE_LEVEL)return STATUS_INVALID_PARAMETER;
    KeWaitForSingleObject(&g->PowerLock,Executive,KernelMode,FALSE,NULL);
    NTSTATUS status=STATUS_DEVICE_NOT_READY;
    if(g->Online && g->Registers && !g->Fault) {
        Pipe(g,0);
        if(regLo==0x08E7u) {
            ULONG hi1=Gr(g,0x08E8u),lo=Gr(g,0x08E7u),hi2=Gr(g,0x08E8u);
            if(hi1!=hi2){lo=Gr(g,0x08E7u);hi1=hi2;}
            *outLo=lo;*outHi=hi1;
        } else {
            if(doFlush) {
                Gw(g,0x044Cu,1u); /* RBBM_PERFCTR_FLUSH_HOST_CMD */
                Gw(g,0x05EBu,1u); /* RBBM_SLICE_PERFCTR_FLUSH_HOST_CMD */
                KeMemoryBarrier();
                (VOID)GpuPoll(g->Registers,0x01A1u*4u,1u,1u,200u);
            }
            *outLo=Gr(g,regLo);
            *outHi=Gr(g,regLo+1u);
        }
        status=STATUS_SUCCESS;
    }
    KeReleaseMutex(&g->PowerLock,FALSE);
    return status;
}
#endif
static NTSTATUS Core(GPU *g) {

    Gw(g,REG_A6XX_GMU_HOST2GMU_INTR_SET,1u<<30);
    NTSTATUS status=GpuPoll(g->Registers,REG_A6XX_GMU_GMU2HOST_INTR_INFO*4,0x80000000,0x80000000,100000);
    Gw(g,REG_A6XX_GMU_GMU2HOST_INTR_CLR,0x80000000);
    if(!NT_SUCCESS(status))return status;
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
    Gw(g,REG_A8XX_RBBM_INT_0_MASK,0xFFFFFFFF);
    Gw64(g,REG_A8XX_CP_SQE_INSTR_BASE,g->Sqe.Address);
    Gw64(g,REG_A8XX_CP_AQE_INSTR_BASE_0,g->Aqe.Address);
#ifdef QCDX_KM_8750
    Gw64(g,0x81Au,g->Aqe.Address); /* REG_A8XX_CP_AQE_INSTR_BASE_1 (qcdxkm8480 0x140780bc4) */
#endif
    Gw64(g,REG_A6XX_CP_RB_BASE,g->Ring.Address);Gw(g,REG_A6XX_CP_RB_CNTL,0x20C);
    Gw64(g,REG_A6XX_CP_RB_RPTR_ADDR,g->Memory.Address+64);Gw64(g,REG_A8XX_CP_RB_RPTR_ADDR_BV,g->Memory.Address+68);
    g->WriteIndex=0;Gw(g,REG_A8XX_CP_SQE_CNTL,1);
    Emit(g,Packet(CP_THREAD_CONTROL,1));Emit(g,1u<<27);
    Emit(g,Packet(CP_ME_INIT,7));Emit(g,0x14B);Emit(g,3);Emit(g,0x20000000);Emit(g,2);
    Emit(g,(ULONG)g->Memory.Address+256);Emit(g,(ULONG)(g->Memory.Address>>32));Emit(g,0x80000000);

    status=Idle(g);if(!NT_SUCCESS(status))return status;
    Emit(g,Packet(CP_SET_SECURE_MODE,1));Emit(g,0);

    status=Idle(g);if(!NT_SUCCESS(status))return status;
    Pipe(g,1);Gw(g,REG_A8XX_RB_GC_GMEM_PROTECT,0x0C000000);Pipe(g,0);
    Gw(g,REG_A8XX_RBBM_CGC_0_PC,0x702);
#ifdef QCDX_KM_8750
    /* Match stock Xiaomi 15 Android gen8_ao_hwcg_regs (msm_kgsl.ko .rodata+0x13200). */
    Gw(g,0x23B09,0x20000);Gw(g,0x23B0A,0x10111);Gw(g,0x23B0B,0x5555);
#else
    Gw(g,0x23B09,0);Gw(g,0x23B0A,0x110111);Gw(g,0x23B0B,0x55555);
#endif
    Gw(g,REG_A8XX_RBBM_CLOCK_CNTL_GLOBAL,1);Gw(g,REG_A8XX_RBBM_CGC_GLOBAL_LOAD_CMD,1);Gw(g,REG_A8XX_RBBM_CGC_P2S_TRIG_CMD,1);
    status=GpuPoll(g->Registers,REG_A8XX_RBBM_CGC_P2S_STATUS*4,1,1,100);
    if(!NT_SUCCESS(status))return status;
    Gw(g,REG_A8XX_RBBM_CLOCK_CNTL_GLOBAL,0);
    Gw(g,0x23b0e,0xff000000);
    g->Stage=6;
    Emit(g,Packet(CP_MEM_WRITE,3));Emit(g,(ULONG)g->Memory.Address+128);Emit(g,0);Emit(g,0x08308750);
    Fence(g);status=GpuWait(g,g->Submitted,10000000);
    if(NT_SUCCESS(status) && *(volatile ULONG *)(g->Memory.Cpu+128)!=0x08308750)status=STATUS_DEVICE_DATA_ERROR;
    return status;
}
static NTSTATUS StartLocked(GPU *g) {
    KIRQL contextIrql;KeAcquireSpinLock(&g->RingLock,&contextIrql);g->LastContextValid=FALSE;g->LastContextCookie=g->LastRoot=0;KeReleaseSpinLock(&g->RingLock,contextIrql);
    g->Fault=0;g->Submitted=0;g->Sequence=0;g->GmuResetReleased=FALSE;
    g->LastSubmitTime=g->PendingSince=g->RaisedAt=0;
    g->Stage=1;
    START_STAGE(DadaRenderPower);
    NTSTATUS status=GpuPower(g,TRUE);
    if(NT_SUCCESS(status)){
        g->Powered=TRUE;g->Stage=2;
        START_STAGE(DadaRenderMmu);
        status=GpuMmuStart(g);
    }
    if(NT_SUCCESS(status)){
        START_STAGE(DadaRenderBuffers);
        status=Buffers(g);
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
        Gw(g,REG_A8XX_CP_SQE_CNTL,3);Gw(g,REG_A6XX_GMU_HOST2GMU_INTR_SET,0x80000000);
        for(ULONG bit=1;bit<=2;bit++) {
            Gw(g,REG_A6XX_GBIF_HALT,bit);GpuPoll(g->Registers,0x3C46*4,bit,bit,10000);
        }
        Gw(g,REG_A6XX_GBIF_HALT,0);
    }
    if(g->Powered && g->Stage>=3)GpuGmuStop(g);
    BOOLEAN powered=g->Powered;g->Powered=FALSE;KeMemoryBarrier();
    if(g->Synchronize)g->Synchronize(g->Host);
    if(powered)GpuMmuStop(g);
#ifdef QCDX_KM_8750
    GPU_BO *internal[]={&g->Cache,&g->Dummy,&g->Debug,&g->Log,&g->Hfi,&g->Sqe,&g->Aqe,&g->Ring,&g->Memory,&g->CtxSave};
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

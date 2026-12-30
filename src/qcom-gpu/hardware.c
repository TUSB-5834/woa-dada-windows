#include "gpu.h"
#include "regs.h"

VOID GpuInitialize(GPU *g,GPU_SYNCHRONIZE synchronize,PVOID host) {
    RtlZeroMemory(g,sizeof(*g));g->Synchronize=synchronize;g->Host=host;
#ifdef QCDX_KM_8750
    g->EnableFastCtxSwitch=1u;
    g->EnableMultiRing=1u;
    g->PreemptLevel=1u;
    g->PreemptTimeoutMs=2000u;
    g->NrRings=1u;
    g->NextRing=GPU_MAX_RINGS;
#endif
    KeInitializeEvent(&g->Event,SynchronizationEvent,FALSE);KeInitializeSpinLock(&g->RingLock);
    KeInitializeMutex(&g->MappingLock,0);
    KeInitializeMutex(&g->PowerLock,0);
}
ULONG GpuRead(PUCHAR base,ULONG offset) {
    return READ_REGISTER_ULONG((PULONG)(base+offset));
}
VOID GpuWrite(PUCHAR base,ULONG offset,ULONG value) {
    WRITE_REGISTER_ULONG((PULONG)(base+offset),value);
}
VOID GpuWrite64(PUCHAR base,ULONG offset,ULONGLONG value) {
    WRITE_REGISTER_ULONG64((PULONG64)(base+offset),value);
}
NTSTATUS GpuPoll(PUCHAR base,ULONG offset,ULONG mask,ULONG value,ULONG timeout) {
    ULONGLONG end=KeQueryInterruptTime()+(ULONGLONG)timeout*10;
    do {
        if((GpuRead(base,offset)&mask)==value)return STATUS_SUCCESS;
        KeStallExecutionProcessor(10);
    } while(KeQueryInterruptTime()<end);
    return STATUS_IO_TIMEOUT;
}
VOID GpuUnbind(GPU *g) {
    if(g->Registers)MmUnmapIoSpace(g->Registers,GPU_WINDOW);
    if(g->Gcc)MmUnmapIoSpace(g->Gcc,0x72000);
    if(g->Rsc)MmUnmapIoSpace(g->Rsc,0x10000);
    if(g->Db)MmUnmapIoSpace(g->Db,0x20000);
    if(g->Thermal)MmUnmapIoSpace(g->Thermal,4096);
#ifdef QCDX_KM_8750
    for(ULONG i=0;i<2;i++)if(g->CpuThermal[i]){MmUnmapIoSpace(g->CpuThermal[i],4096);g->CpuThermal[i]=NULL;}
#endif
    g->Registers=g->Gcc=g->Rsc=g->Db=g->Thermal=NULL;
}
NTSTATUS GpuBind(GPU *g,PHYSICAL_ADDRESS registers,ULONG length) {
    if(!g->Synchronize || g->Registers || g->Gcc || g->Rsc || g->Db || g->Thermal)return STATUS_INVALID_DEVICE_STATE;
    if(registers.QuadPart!=0x03D00000 || length!=GPU_WINDOW)return STATUS_DEVICE_CONFIGURATION_ERROR;
    PHYSICAL_ADDRESS p;
    g->Registers=MmMapIoSpaceEx(registers,length,PAGE_READWRITE|PAGE_NOCACHE);
    p.QuadPart=0x100000;g->Gcc=MmMapIoSpaceEx(p,0x72000,PAGE_READWRITE|PAGE_NOCACHE);
    p.QuadPart=0x16520000;g->Rsc=MmMapIoSpaceEx(p,0x10000,PAGE_READWRITE|PAGE_NOCACHE);
    p.QuadPart=0x81C60000;g->Db=MmMapIoSpaceEx(p,0x20000,PAGE_READONLY|PAGE_NOCACHE);
    p.QuadPart=0x0C22A000;g->Thermal=MmMapIoSpaceEx(p,4096,PAGE_READONLY|PAGE_NOCACHE);
#ifdef QCDX_KM_8750
    p.QuadPart=0x0C228000;g->CpuThermal[0]=MmMapIoSpaceEx(p,4096,PAGE_READONLY|PAGE_NOCACHE);
    p.QuadPart=0x0C229000;g->CpuThermal[1]=MmMapIoSpaceEx(p,4096,PAGE_READONLY|PAGE_NOCACHE);
#endif
    if(!g->Registers || !g->Gcc || !g->Rsc || !g->Db || !g->Thermal){GpuUnbind(g);return STATUS_INSUFFICIENT_RESOURCES;}
    g->Stage=1;return STATUS_SUCCESS;
}
BOOLEAN GpuInterrupt(GPU *g,ULONG index) {
    if(!g->Powered)return FALSE;
    ULONG value=0;
    if(index>=4+RTL_NUMBER_OF(g->Vm))return FALSE;
    if(index==0) {
        if(g->Stage<6)return FALSE;
#ifdef QCDX_KM_8750
        ULONG rbbmMask=g->RbbmIntMask;
        if(rbbmMask==0u)return FALSE;

        BOOLEAN heldKeepalive=FALSE;
        if(g->IfpcActive) {
            /* Match official A8xHwlDeviceHandleInterrupts (qcdxkm8480 0x140040ef4): check the
             * always-on shadow REG_A6XX_GMU_AO_RBBM_INT_UNMASKED_STATUS (0x23B15) BEFORE asserting
             * KEEPALIVE or touching GX so non-RBBM IRQs (GMU HFI/AO, SMMU) never stall or wake GX. */
            ULONG aoRbbm=Gr(g,REG_A6XX_GMU_AO_RBBM_INT_UNMASKED_STATUS);
            if(aoRbbm!=0xFFFFFFFFu && (aoRbbm & rbbmMask)==0u)return FALSE;
            /* GX already collapsed -> RBBM (inside GX) cannot have an active interrupt. */
            if(!GpuGxIsOn(g))return FALSE;
            /* Assert GMU_PWR_COL_KEEPALIVE (0x1F7E4, owned exclusively by DIRQL ISR)
             * and wait for GMU_AO_AHB_FENCE_CTRL (0x23B10) [1:0] == 0 before reading GX. */
            Gw(g,REG_A8XX_GMU_PWR_COL_KEEPALIVE,1u);
            (VOID)Gr(g,REG_A8XX_GMU_PWR_COL_KEEPALIVE);
            heldKeepalive=TRUE;
            ULONG fenceCtrl=Gr(g,REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u;
            if(fenceCtrl!=0u) {
                for(ULONG tries=0u;tries<40u && fenceCtrl!=0u;tries++) {
                    if(!GpuGxIsOn(g))break;
                    KeStallExecutionProcessor(5);
                    fenceCtrl=Gr(g,REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u;
                }
                if(fenceCtrl!=0u || !GpuGxIsOn(g)) {
                    Gw(g,REG_A8XX_GMU_PWR_COL_KEEPALIVE,0u);
                    return FALSE;
                }
            }
            /* Double-read stability check against transient 0x5C00BD00 fence-drop reads. */
            ULONG v1=Gr(g,REG_A8XX_RBBM_INT_0_STATUS);
            for(ULONG tries=0u;tries<40u;tries++) {
                ULONG v2=Gr(g,REG_A8XX_RBBM_INT_0_STATUS);
                if(v2!=0x5C00BD00u && v2!=0xFFFFFFFFu && v2==v1) {
                    value=v2;
                    break;
                }
                v1=v2;
            }
        } else {
            value=Gr(g,REG_A8XX_RBBM_INT_0_STATUS);
            if(value==0x5C00BD00u || value==0xFFFFFFFFu)value=0u;
        }
        value &= rbbmMask;
        if(value) {
            g->LastRbbmInt=value;
            InterlockedIncrement(&g->RbbmIrqCount);
            Gw(g,REG_A8XX_RBBM_INT_CLEAR_CMD,value);
            KeMemoryBarrier();
            /* Storm guard: level-wired sub-block error bits outside CP_CACHE_FLUSH_TS|CP_SW
             * cannot be cleared by RBBM_INT_CLEAR_CMD alone; mask them in RBBM_INT_0_MASK so
             * GSI 332 can never lock CPU0 in a 120 s DIRQL storm (0x133 1/0x1E00). */
            ULONG errBits=value & ~A8XX_RBBM_INT_0_NORMAL_BITS;
            if(errBits) {
                ULONG nextMask=rbbmMask & ~errBits;
                g->RbbmIntMask=nextMask;
                Gw(g,REG_A8XX_RBBM_INT_0_MASK,nextMask);
                (VOID)Gr(g,REG_A8XX_RBBM_INT_0_MASK);
                GpuUpdateIfpcPwrupReg(g,REG_A8XX_RBBM_INT_0_MASK,nextMask);
                InterlockedIncrement(&g->RbbmErrMaskCount);
            }
            if(g->NrRings>1u)GpuPreemptHandleRbbmIntDirql(g,value);
        }
        if(heldKeepalive) {
            Gw(g,REG_A8XX_GMU_PWR_COL_KEEPALIVE,0u);
        }
#else
        value=Gr(g,REG_A8XX_RBBM_INT_0_STATUS);
        if(value){
            Gw(g,REG_A8XX_RBBM_INT_CLEAR_CMD,value);
        }
#endif
    } else if(index==1) {
        if(g->Stage<4)return FALSE;
        value=Gr(g,REG_A6XX_GMU_GMU2HOST_INTR_INFO)&3;
        if(value)Gw(g,REG_A6XX_GMU_GMU2HOST_INTR_CLR,value);
    } else if(index==2) {
        if(g->Stage<4)return FALSE;
        value=Gr(g,REG_A6XX_GMU_AO_HOST_INTERRUPT_STATUS)&GMU_AO_INTERRUPT_STATUS_BITS;
        if(value) {
            Gw(g,REG_A6XX_GMU_AO_HOST_INTERRUPT_CLR,value);
#ifdef QCDX_KM_8750
            /* Match Xiaomi 15 gen8_gmu_irq_handler (0x59220): bit 3 (FENCE_ERR) and bit 5
             * (HOST_AHB_BUS_ERROR) are non-fatal diagnostics; ONLY bit 0 (WDOG_BITE) is fatal. */
            if(value & (1u<<3)) {
                g->LastFenceStatus=Gr(g,REG_A6XX_GMU_AHB_FENCE_STATUS);
                InterlockedIncrement(&g->IfpcFenceErrCount);
            }
            if(value & (1u<<5)) {
                InterlockedIncrement(&g->IfpcAhbBusErrCount);
            }
            if(value & GMU_AO_FATAL_BITS)g->Fault=(ULONG)STATUS_DEVICE_HARDWARE_ERROR;
#else
            if(value&GMU_AO_FAULT_BITS)g->Fault=(ULONG)STATUS_DEVICE_HARDWARE_ERROR;
#endif
        }
    } else {
        if(g->Stage<3)return FALSE;
        if(index>3 && !g->Vm[index-4].Tables.Mdl)return FALSE;
        PUCHAR m=g->Registers+0xA0000;
        ULONG offset=index==3?0x48:g->CbBase+0x58+(index-4)*4096;
        value=GpuRead(m,offset);
        if(index>3 && !(value&0xC00001FEu))return FALSE;
        if(value){
#ifdef QCDX_KM_8750
            if(index==4) {
                g->LastPreFsr=value;
                g->LastPreFarLo=GpuRead(m,offset+8u);
                g->LastPreFarHi=GpuRead(m,offset+12u);
            }
#endif
            if(index>3) {
                GpuWrite(m,offset-0x58,GpuRead(m,offset-0x58)&~0x40u);

            } else GpuWrite(m,0,GpuRead(m,0)&~0x24u);
            GpuWrite(m,offset,value);g->Fault=(ULONG)STATUS_DEVICE_HARDWARE_ERROR;
            if(index>3 && (value&0x40000000))GpuWrite(m,offset-0x50,1);
        }
    }
    if(!value)return FALSE;
    return TRUE;
}
VOID GpuDpc(GPU *g) {

    KeSetEvent(&g->Event,IO_NO_INCREMENT,FALSE);
}
NTSTATUS GpuTimestamp(GPU *g,PULONGLONG counter) {
    if(!g->Online || !g->Powered)return STATUS_DEVICE_NOT_READY;
#ifdef QCDX_KM_8750
    /* Match Xiaomi 15 Android gen8_read_alwayson (0x53e70): read GMU AO counter
     * (0x1F840/0x1F841, CX/AO domain) so timestamp reads never touch GX during IFPC. */
    ULONG regLo = REG_A6XX_GMU_ALWAYS_ON_COUNTER_L;
#else
    ULONG regLo = REG_A8XX_CP_ALWAYS_ON_COUNTER;
#endif
    for(ULONG i=0;i<8;i++) {
        ULONG high=Gr(g,regLo+1u);
        ULONG low=Gr(g,regLo);
        if(high==Gr(g,regLo+1u)) {
            *counter=((ULONGLONG)high<<32)|low;return STATUS_SUCCESS;
        }
    }
    return STATUS_RETRY;
}

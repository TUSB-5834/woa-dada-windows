#include "adapter.h"

#ifdef DADA_UNIFIED_GPU
#include "../../dada-accelerators/gpu-render.h"
static ULONG ReadDisp(PUCHAR base,ULONG offset) {return READ_REGISTER_ULONG((PULONG)(base+offset));}
NTSTATUS A830PanelStartClocks(A830_ADAPTER *a) {
    PHYSICAL_ADDRESS gccAddr;gccAddr.QuadPart=0x127000;
    if(!a->DisplayGcc)a->DisplayGcc=MmMapIoSpaceEx(gccAddr,PAGE_SIZE,PAGE_READWRITE|PAGE_NOCACHE);
    if(!a->DisplayGcc)return STATUS_INSUFFICIENT_RESOURCES;
    ULONG axi=ReadDisp(a->DisplayGcc,0x8),gccAhb=ReadDisp(a->DisplayGcc,0x4);
    if(axi==MAXULONG || gccAhb==MAXULONG || !(axi&1u))return STATUS_DEVICE_NOT_READY;
    if(!(gccAhb&1u)) {
        WRITE_REGISTER_ULONG((PULONG)(a->DisplayGcc+0x4),gccAhb|1u);
        KeMemoryBarrier();
        a->AddedGccDispAhb=TRUE;
    }
    for(ULONG i=0;i<1000;i++) {
        gccAhb=ReadDisp(a->DisplayGcc,0x4);
        if(gccAhb==MAXULONG)return STATUS_IO_DEVICE_ERROR;
        if((gccAhb&1u) && ((gccAhb&2u) || !(gccAhb&0x80000000u) || ((gccAhb>>28)&7u)==2u))break;
        if(i==999)return STATUS_IO_TIMEOUT;
        KeStallExecutionProcessor(10);
    }
    PHYSICAL_ADDRESS p;p.QuadPart=0xaf08000;
    if(!a->DisplayClocks)a->DisplayClocks=MmMapIoSpaceEx(p,0x2000,PAGE_READWRITE|PAGE_NOCACHE);
    if(!a->DisplayClocks)return STATUS_INSUFFICIENT_RESOURCES;
    ULONG power=ReadDisp(a->DisplayClocks,0x1004),clock=ReadDisp(a->DisplayClocks,0xb0);
    if(power==MAXULONG || clock==MAXULONG || !(power&(1u<<16)))return STATUS_DEVICE_NOT_READY;
    if(!(clock&1)) {
        WRITE_REGISTER_ULONG((PULONG)(a->DisplayClocks+0xb0),clock|1u);
        KeMemoryBarrier();
        a->AddedDisplayAhb=TRUE;
    }
    for(ULONG i=0;i<1000;i++) {
        clock=ReadDisp(a->DisplayClocks,0xb0);
        if(clock==MAXULONG)return STATUS_IO_DEVICE_ERROR;
        if((clock&1) && ((clock&2u) || !(clock&0x80000000u) || ((clock>>28)&7u)==2))return STATUS_SUCCESS;
        KeStallExecutionProcessor(10);
    }
    return STATUS_IO_TIMEOUT;
}
VOID A830PanelStop(A830_ADAPTER *a) {
    KeWaitForSingleObject(&a->DisplayPowerLock,Executive,KernelMode,FALSE,NULL);
    a->PanelReady=FALSE;a->RefreshSynced=FALSE;
    if(a->DisplayClocks) {
        ULONG clock=ReadDisp(a->DisplayClocks,0xb0);
        if(a->AddedDisplayAhb && clock!=MAXULONG) {
            WRITE_REGISTER_ULONG((PULONG)(a->DisplayClocks+0xb0),clock&~1u);
            KeMemoryBarrier();
        }
        MmUnmapIoSpace(a->DisplayClocks,0x2000);
    }
    a->DisplayClocks=NULL;a->AddedDisplayAhb=FALSE;
    if(a->DisplayGcc) {
        ULONG gccAhb=ReadDisp(a->DisplayGcc,0x4);
        if(a->AddedGccDispAhb && gccAhb!=MAXULONG) {
            WRITE_REGISTER_ULONG((PULONG)(a->DisplayGcc+0x4),gccAhb&~1u);
            KeMemoryBarrier();
        }
        MmUnmapIoSpace(a->DisplayGcc,PAGE_SIZE);
    }
    a->DisplayGcc=NULL;a->AddedGccDispAhb=FALSE;
    KeReleaseMutex(&a->DisplayPowerLock,FALSE);
}
static NTSTATUS DadaPanelEnsureReady(A830_ADAPTER *a) {
    if(a->PanelReady)return STATUS_SUCCESS;
    if(KeGetCurrentIrql()!=PASSIVE_LEVEL)return STATUS_DEVICE_NOT_READY;
    NTSTATUS status=A830PanelStartClocks(a);
    if(!NT_SUCCESS(status))return status;
    ULONG response[4]={0},irq=0;
    status=DadaPanelRead(0x52,response,&irq);
    if(NT_SUCCESS(status) && (response[0]>>24)!=0x22)status=STATUS_IO_DEVICE_ERROR;
    if(NT_SUCCESS(status)){a->Dbv=(response[0]>>8)&0xffffu;a->PanelReady=TRUE;}
    return status;
}
NTSTATUS A830SetRate(A830_ADAPTER *a,ULONG hz) {
    if(!DadaRateSupported(hz))return STATUS_INVALID_PARAMETER;
    if(KeGetCurrentIrql()!=PASSIVE_LEVEL)return STATUS_INVALID_DEVICE_STATE;
    BOOLEAN traceFirst=InterlockedCompareExchange(&a->LoggedSetRate,1,0)==0;
    if(traceFirst)DadaRenderRecord(DadaRenderSetRate,(NTSTATUS)(0x00010000u|(hz&0xffffu)));
    KeWaitForSingleObject(&a->DisplayPowerLock,Executive,KernelMode,FALSE,NULL);
    NTSTATUS status=STATUS_SUCCESS;
    if(!a->ControlsEnabled) {
        status=(hz==120u)?STATUS_SUCCESS:STATUS_NOT_SUPPORTED;
    } else if(!a->PanelOn) {
        status=STATUS_DEVICE_NOT_READY;
    } else {
        ULONG measured=0;
        if(!a->RefreshSynced) {
            ULONG te[16]={0};
            if(NT_SUCCESS(DadaMeasureTe(te)))measured=DadaRateFromPeriod(te[7]);
        }
        DADA_RATE_SYNC_ACTION action=DadaRateSyncAction(a->ControlsEnabled,a->RefreshSynced,
                                                        a->RefreshRate,measured,hz);
        if(action==DadaRateActionReject)status=STATUS_NOT_SUPPORTED;
        else if(action==DadaRateActionNoop || action==DadaRateActionSyncOnly) {
            a->RefreshRate=hz;a->RefreshSynced=TRUE;status=STATUS_SUCCESS;
        } else {
            status=DadaPanelEnsureReady(a);
            if(NT_SUCCESS(status)) {
                if(a->RefreshSynced) {
                    ULONG completed=0,irq=0;
                    status=DadaPanelSetRateFast(hz,&completed,&irq);
                } else {
                    ULONG result[48]={0};
                    status=DadaPanelRefresh(hz,result);
                }
                if(NT_SUCCESS(status)){a->RefreshRate=hz;a->RefreshSynced=TRUE;}
            }
        }
    }
    KeReleaseMutex(&a->DisplayPowerLock,FALSE);
    if(traceFirst)DadaRenderRecord(DadaRenderSetRate,status);
    if(NT_SUCCESS(status))A830WakeDisplay(a);
    return status;
}
static VOID Reference(PVOID context) {UNREFERENCED_PARAMETER(context);}
static NTSTATUS Levels(PVOID context,ULONG bytes,PUCHAR count,PUCHAR levels) {
    UNREFERENCED_PARAMETER(context);
    if(!count)return STATUS_INVALID_PARAMETER;
    *count=101;if(bytes<101 || !levels)return STATUS_BUFFER_TOO_SMALL;
    for(ULONG i=0;i<101;i++)levels[i]=(UCHAR)i;
    return STATUS_SUCCESS;
}
static NTSTATUS Get(PVOID context,PUCHAR brightness) {
    if(!brightness)return STATUS_INVALID_PARAMETER;
    *brightness=((A830_ADAPTER *)context)->Brightness;return STATUS_SUCCESS;
}
static ULONG A830ComputeTargetDbv(const A830_ADAPTER *a,UCHAR brightness,BOOLEAN *allowHbm,ULONG *peakNitsOut) {
    ULONG sdrDbv=DadaBacklightDbv(brightness);
    ULONG flags=a->ColorConfig?a->ColorConfig->Flags:(DADA_COLOR_FLAG_DITHER|DADA_COLOR_FLAG_HDR_HBM);
    *allowHbm=FALSE;
    if(a->HdrActive && (flags&DADA_COLOR_FLAG_HDR_HBM)) {
        ULONG maxNits=a->ColorConfig?a->ColorConfig->HdrMaxNits:1600u;
        if(maxNits<600u)maxNits=600u;
        if(maxNits>1600u)maxNits=1600u;
        ULONG ceilingDbv=2731u+((6143u-2731u)*(maxNits-600u)+500u)/1000u;
        ULONG dbv;
        if(brightness<25u) {
            dbv=(sdrDbv*ceilingDbv+1365u)/2731u;
            if(dbv<sdrDbv)dbv=sdrDbv;
        } else {
            dbv=2731u+((ceilingDbv-2731u)*(ULONG)brightness+50u)/100u;
        }
        if(dbv>6143u)dbv=6143u;
        if(dbv<25u)dbv=25u;
        *allowHbm=(dbv>2731u);
        if(peakNitsOut) {
            if(dbv<=2731u)*peakNitsOut=max(100u,(600u*dbv)/2731u);
            else *peakNitsOut=600u+((dbv-2731u)*1000u+(6143u-2731u)/2u)/(6143u-2731u);
        }
        return dbv;
    }
    if(!a->HdrActive && (flags&DADA_COLOR_FLAG_VIDEO_HBM) && a->ColorConfig && a->ColorConfig->VideoBoostPct) {
        ULONG pct=min(a->ColorConfig->VideoBoostPct,100u);
        ULONG extra=((5200u-2731u)*pct+50u)/100u;
        ULONG dbv=sdrDbv+extra;
        if(dbv>5200u)dbv=5200u;
        *allowHbm=(dbv>2731u);
        if(peakNitsOut)*peakNitsOut=600u+((dbv>2731u?(dbv-2731u):0u)*1000u)/(6143u-2731u);
        return dbv;
    }
    if(peakNitsOut)*peakNitsOut=max(100u,(600u*sdrDbv)/2731u);
    return sdrDbv;
}
static NTSTATUS ApplyPanelStateLocked(A830_ADAPTER *a,UCHAR brightness) {
    if(!a->ControlsEnabled || !a->PanelOn || a->Stopping)return STATUS_DEVICE_NOT_READY;
    NTSTATUS status=DadaPanelEnsureReady(a);
    if(!NT_SUCCESS(status))return status;
    BOOLEAN allowHbm=FALSE;ULONG peakNits=600u;
    ULONG dbv=A830ComputeTargetDbv(a,brightness,&allowHbm,&peakNits);
    ULONG response[4]={0},irq=0,previous=0;
    status=DadaPanelBrightnessEx(dbv,allowHbm,response,&irq,&previous);
    if(NT_SUCCESS(status)) {
        a->Dbv=dbv;a->Brightness=brightness;a->PanelBrightness=(USHORT)dbv;
        a->HbmActive=(dbv>2731u);a->EffectivePeakNits=peakNits;
    }
    BOOLEAN wantDc=(a->ColorConfig && (a->ColorConfig->Flags&DADA_COLOR_FLAG_DC_DIM))?TRUE:FALSE;
    if(wantDc!=a->DcDimmingActive) {
        ULONG dcIrq=0;
        if(NT_SUCCESS(DadaPanelSetDcDimming(wantDc,&dcIrq)))a->DcDimmingActive=wantDc;
    }
    return status;
}
VOID A830SyncPanelBrightness(A830_ADAPTER *a) {
    if(!a || !a->ControlsEnabled || KeGetCurrentIrql()!=PASSIVE_LEVEL)return;
    KeWaitForSingleObject(&a->DisplayPowerLock,Executive,KernelMode,FALSE,NULL);
    if(a->PanelOn && !a->Stopping)(void)ApplyPanelStateLocked(a,a->Brightness);
    KeReleaseMutex(&a->DisplayPowerLock,FALSE);
}
static NTSTATUS Set(PVOID context,UCHAR brightness) {
    A830_ADAPTER *a=context;
    if(brightness>100 || KeGetCurrentIrql()!=PASSIVE_LEVEL)return STATUS_INVALID_PARAMETER;
    if(!a->ControlsEnabled)return STATUS_NOT_SUPPORTED;
    BOOLEAN traceFirst=InterlockedCompareExchange(&a->LoggedBrightness,1,0)==0;
    if(traceFirst)DadaRenderRecord(DadaRenderBrightness,(NTSTATUS)(0x00010000u|brightness));
    KeWaitForSingleObject(&a->DisplayPowerLock,Executive,KernelMode,FALSE,NULL);
    NTSTATUS status=ApplyPanelStateLocked(a,brightness);
    KeReleaseMutex(&a->DisplayPowerLock,FALSE);
    if(traceFirst)DadaRenderRecord(DadaRenderBrightness,status);
    return status;
}
VOID A830BrightnessStop(A830_ADAPTER *a) {
    KeWaitForSingleObject(&a->DisplayPowerLock,Executive,KernelMode,FALSE,NULL);
    KeReleaseMutex(&a->DisplayPowerLock,FALSE);
}
NTSTATUS A830BrightnessInterface(PVOID context,PQUERY_INTERFACE query) {
    if(!((A830_ADAPTER *)context)->ControlsEnabled)return STATUS_NOT_SUPPORTED;
    static const GUID guid={0xfde5bba4,0xb3f9,0x46fb,{0xbd,0xaa,0x07,0x28,0xce,0x31,0x00,0xb4}};
    if(!query->InterfaceType || !RtlEqualMemory(query->InterfaceType,&guid,sizeof(guid)) || query->Version!=1)
        return STATUS_NOT_SUPPORTED;
    if(query->Size<sizeof(DXGK_BRIGHTNESS_INTERFACE) || !query->Interface)return STATUS_INVALID_PARAMETER;
    DXGK_BRIGHTNESS_INTERFACE value={sizeof(value),1,context,Reference,Reference,Levels,Set,Get};
    *(DXGK_BRIGHTNESS_INTERFACE *)query->Interface=value;return STATUS_SUCCESS;
}
NTSTATUS A830DisplayPower(A830_ADAPTER *a,ULONG uid,BOOLEAN on) {
    if(uid && uid!=DISPLAY_ADAPTER_HW_ID)return STATUS_SUCCESS;
    if(KeGetCurrentIrql()!=PASSIVE_LEVEL)return STATUS_INVALID_DEVICE_STATE;
    KeWaitForSingleObject(&a->DisplayPowerLock,Executive,KernelMode,FALSE,NULL);
    NTSTATUS status=STATUS_SUCCESS;
    if(uid)a->AdapterOn=on;else a->MonitorOn=on;
    on=a->AdapterOn && a->MonitorOn;
    if(!a->ControlsEnabled) {
        a->PanelOn=on;
    } else if(a->PanelReady && a->PanelOn!=on) {
        status=DadaPanelPower(on);
        if(NT_SUCCESS(status)) {
            a->PanelOn=on;
            if(!on)a->RefreshSynced=FALSE;
            if(on) {
                a->DcDimmingActive=FALSE;
                status=ApplyPanelStateLocked(a,a->Brightness);
            }
        }
    }
    KeReleaseMutex(&a->DisplayPowerLock,FALSE);return status;
}

static VOID WriteColorStatusFile(A830_ADAPTER *a) {
    DADA_COLOR_STATUS st;
    RtlZeroMemory(&st,sizeof(st));
    st.Magic=DADA_STATUS_MAGIC;
    st.Version=DADA_COLOR_VERSION;
    st.AppliedGeneration=a->ColorAppliedGeneration;
    st.HdrActive=a->HdrActive?1u:0u;
    st.ScanoutFormat=a->ScanoutFormat;
    st.SdrWhiteLevel=a->SdrWhiteLevel;
    st.BrightnessPct=a->Brightness;
    st.PanelDbv=a->Dbv;
    st.HbmActive=a->HbmActive?1u:0u;
    st.DcDimmingActive=a->DcDimmingActive?1u:0u;
    st.ActiveFlags=a->ColorConfig?a->ColorConfig->Flags:0u;
    st.EffectivePeakNits=a->EffectivePeakNits;
    st.ColorPreset=a->ColorConfig?a->ColorConfig->ColorPreset:0u;
    st.VideoStyle=a->ColorConfig?a->ColorConfig->VideoStyle:0u;
    st.ComputeActive=a->ComputeActive?1u:0u;
    st.ComputeFaults=a->ComputeFaults;
    if(a->LastColorStatusValid && RtlEqualMemory(&st,&a->LastColorStatus,sizeof(st)))return;

    UNICODE_STRING dirPath=RTL_CONSTANT_STRING(L"\\??\\C:\\ProgramData\\Xiaomi15Display");
    OBJECT_ATTRIBUTES dirAttr;HANDLE dirHandle=NULL;IO_STATUS_BLOCK iosb;
    InitializeObjectAttributes(&dirAttr,&dirPath,OBJ_KERNEL_HANDLE|OBJ_CASE_INSENSITIVE,NULL,NULL);
    if(NT_SUCCESS(ZwCreateFile(&dirHandle,FILE_LIST_DIRECTORY|SYNCHRONIZE,&dirAttr,&iosb,NULL,
                               FILE_ATTRIBUTE_NORMAL,FILE_SHARE_READ|FILE_SHARE_WRITE|FILE_SHARE_DELETE,
                               FILE_OPEN_IF,FILE_DIRECTORY_FILE|FILE_SYNCHRONOUS_IO_NONALERT,NULL,0))) {
        ZwClose(dirHandle);
    }

    UNICODE_STRING path=RTL_CONSTANT_STRING(L"\\??\\C:\\ProgramData\\Xiaomi15Display\\status.bin");
    OBJECT_ATTRIBUTES attr;HANDLE file=NULL;
    InitializeObjectAttributes(&attr,&path,OBJ_KERNEL_HANDLE|OBJ_CASE_INSENSITIVE,NULL,NULL);
    NTSTATUS status=ZwCreateFile(&file,FILE_WRITE_DATA|SYNCHRONIZE,&attr,&iosb,NULL,
                                 FILE_ATTRIBUTE_NORMAL,FILE_SHARE_READ|FILE_SHARE_WRITE|FILE_SHARE_DELETE,
                                 FILE_OVERWRITE_IF,FILE_SYNCHRONOUS_IO_NONALERT|FILE_NON_DIRECTORY_FILE,NULL,0);
    if(NT_SUCCESS(status)) {
        status=ZwWriteFile(file,NULL,NULL,NULL,&iosb,&st,sizeof(st),NULL,NULL);
        ZwClose(file);
        if(NT_SUCCESS(status)){a->LastColorStatus=st;a->LastColorStatusValid=TRUE;}
    }
}

VOID A830ColorInit(A830_ADAPTER *a) {
    if(!a || a->ColorConfig)return;
    DADA_COLOR_CONFIG *cfg=ExAllocatePool2(POOL_FLAG_NON_PAGED,sizeof(*cfg),GPU_TAG);
    if(!cfg)return;
    DadaColorInitDefault(cfg);
    a->ColorConfig=cfg;
    a->ColorAppliedGeneration=0u;
    a->EffectivePeakNits=600u;
    a->LastColorPollTime=0ULL;
    a->LastColorStatusValid=FALSE;
    A830ColorPoll(a,TRUE);
}

VOID A830ColorPoll(A830_ADAPTER *a,BOOLEAN force) {
    if(!a || !a->ColorConfig || a->Stopping || KeGetCurrentIrql()!=PASSIVE_LEVEL)return;
    BOOLEAN panelPending=InterlockedExchange(&a->PanelSyncPending,0)!=0;
    ULONGLONG now=KeQueryInterruptTime();
    if(!force && !panelPending && a->LastColorPollTime && now-a->LastColorPollTime<2500000ULL)return;
    a->LastColorPollTime=now;

    UNICODE_STRING path=RTL_CONSTANT_STRING(L"\\??\\C:\\ProgramData\\Xiaomi15Display\\config.bin");
    OBJECT_ATTRIBUTES attr;HANDLE file=NULL;IO_STATUS_BLOCK iosb;
    InitializeObjectAttributes(&attr,&path,OBJ_KERNEL_HANDLE|OBJ_CASE_INSENSITIVE,NULL,NULL);
    NTSTATUS status=ZwCreateFile(&file,FILE_READ_DATA|SYNCHRONIZE,&attr,&iosb,NULL,
                                 FILE_ATTRIBUTE_NORMAL,FILE_SHARE_READ|FILE_SHARE_WRITE|FILE_SHARE_DELETE,
                                 FILE_OPEN,FILE_SYNCHRONOUS_IO_NONALERT|FILE_NON_DIRECTORY_FILE,NULL,0);
    if(NT_SUCCESS(status)) {
        ULONG hdr[4]={0};
        LARGE_INTEGER off={0};
        status=ZwReadFile(file,NULL,NULL,NULL,&iosb,hdr,sizeof(hdr),&off,NULL);
        if(NT_SUCCESS(status) && iosb.Information==sizeof(hdr) &&
           hdr[0]==DADA_COLOR_MAGIC && hdr[1]==DADA_COLOR_VERSION && hdr[2]!=a->ColorAppliedGeneration) {
            DADA_COLOR_CONFIG *tmp=ExAllocatePool2(POOL_FLAG_NON_PAGED,sizeof(*tmp),GPU_TAG);
            if(tmp) {
                off.QuadPart=0;
                status=ZwReadFile(file,NULL,NULL,NULL,&iosb,tmp,sizeof(*tmp),&off,NULL);
                if(NT_SUCCESS(status) && iosb.Information==sizeof(*tmp) &&
                   tmp->Magic==DADA_COLOR_MAGIC && tmp->Version==DADA_COLOR_VERSION) {
                    if(tmp->HdrMaxNits<600u)tmp->HdrMaxNits=600u;
                    if(tmp->HdrMaxNits>1600u)tmp->HdrMaxNits=1600u;
                    if(tmp->VideoBoostPct>100u)tmp->VideoBoostPct=100u;
                    RtlCopyMemory(a->ColorConfig,tmp,sizeof(*tmp));
                    KeMemoryBarrier();
                    a->ColorAppliedGeneration=tmp->Generation;
                    QcomGpuScanoutNotifyColor(a);
                    panelPending=TRUE;
                }
                ExFreePoolWithTag(tmp,GPU_TAG);
            }
        }
        ZwClose(file);
    }
    if(panelPending)A830SyncPanelBrightness(a);
    WriteColorStatusFile(a);
}

VOID A830ColorStop(A830_ADAPTER *a) {
    if(!a)return;
    DADA_COLOR_CONFIG *cfg=a->ColorConfig;
    a->ColorConfig=NULL;
    if(cfg)ExFreePoolWithTag(cfg,GPU_TAG);
}
#else
#define A830_BRIGHTNESS_DURATION_MS 180u
#define A830_BRIGHTNESS_INTERVAL_MS 9u
#define A830_BRIGHTNESS_MAX_ADVANCE_MS 18u

static ULONG Read(PUCHAR base,ULONG offset) {return READ_REGISTER_ULONG((PULONG)(base+offset));}
static VOID Write(PUCHAR base,ULONG offset,ULONG value) {WRITE_REGISTER_ULONG((PULONG)(base+offset),value);}
static NTSTATUS Command(PUCHAR base,UCHAR command,USHORT brightness) {
    static const ULONG offsets[]={0x11c,4,0x3c,0x84,0x100,0x104,0x110,0x15c,0x390,0x4c};
    ULONG saved[RTL_NUMBER_OF(offsets)];
    for(ULONG i=0;i<RTL_NUMBER_OF(offsets);i++)saved[i]=Read(base,offsets[i]);
    if(!(saved[1]&1) || saved[7] || !Read(base,0) || Read(base,0)==MAXULONG)return STATUS_DEVICE_NOT_READY;
    if(Read(base,8)&2)return STATUS_DEVICE_BUSY;
    Write(base,0x11c,saved[0]|0x200b3f);
    Write(base,4,saved[1]|5);
    Write(base,0x84,(saved[3]&~0xf000fu)|0x1004);
    Write(base,0x100,0);Write(base,0x104,0);
    Write(base,0x110,(saved[6]&0xaaaaaaa8u)|1);
    Write(base,0x15c,0x30006);
    Write(base,0x17c,command==0x51?0xC0390003u:0x80050000u|command);
    Write(base,0x17c,command==0x51?0xFF000051u|((ULONG)(brightness>>8)<<8)|((ULONG)(brightness&0xFF)<<16):0);
    Write(base,0x3c,(saved[2]&0x00ffffffu)|0x10000000u);
    Write(base,0x390,saved[8]&~2u);Write(base,0x4c,command==0x51?8:4);
    Write(base,0x90,1);
    NTSTATUS status=STATUS_IO_TIMEOUT;
    LARGE_INTEGER pause;pause.QuadPart=-10000;
    for(ULONG i=0;i<200;i++) {
        if(Read(base,0x110)&1){status=STATUS_SUCCESS;break;}
        KeDelayExecutionThread(KernelMode,FALSE,&pause);
    }
    Write(base,0x15c,0);Write(base,0x1ec,1);KeStallExecutionProcessor(1);Write(base,0x1ec,0);
    Write(base,0x110,(saved[6]&0xaaaaaaaau)|1);
    for(ULONG i=RTL_NUMBER_OF(offsets);i--;)if(offsets[i]!=0x110)Write(base,offsets[i],saved[i]);
    return status;
}
static NTSTATUS Send(UCHAR command,USHORT brightness) {
    PHYSICAL_ADDRESS address;address.QuadPart=0x0ae94000;
    PUCHAR base=MmMapIoSpaceEx(address,0x400,PAGE_READWRITE|PAGE_NOCACHE);
    if(!base)return STATUS_INSUFFICIENT_RESOURCES;
    NTSTATUS status=Command(base,command,brightness);MmUnmapIoSpace(base,0x400);return status;
}
static VOID Reference(PVOID context) {UNREFERENCED_PARAMETER(context);}
static NTSTATUS Levels(PVOID context,ULONG bytes,PUCHAR count,PUCHAR levels) {
    UNREFERENCED_PARAMETER(context);*count=101;if(bytes<101)return STATUS_BUFFER_TOO_SMALL;
    for(ULONG i=0;i<101;i++)levels[i]=(UCHAR)i;return STATUS_SUCCESS;
}
static NTSTATUS Get(PVOID context,PUCHAR brightness) {*brightness=((A830_ADAPTER *)context)->Brightness;return STATUS_SUCCESS;}
static VOID Fade(PDEVICE_OBJECT device,PVOID context) {
    UNREFERENCED_PARAMETER(device);A830_ADAPTER *a=context;
    LONGLONG position=0,origin=0;ULONGLONG tick=0;ULONG elapsed=0,failures=0;USHORT previous=0;
    PEX_TIMER timer=ExAllocateTimer(NULL,NULL,EX_TIMER_HIGH_RESOLUTION);
    for(;;) {
        KeWaitForSingleObject(&a->DisplayPowerLock,Executive,KernelMode,FALSE,NULL);
        USHORT target=A830BacklightLevel(a->Brightness);
        if(!a->PanelOn || a->Stopping || a->PanelBrightness==target)break;
        ULONGLONG now=KeQueryInterruptTime();
        if(!tick)position=(LONGLONG)a->PanelBrightness*65536;
        if(previous!=target){origin=position;elapsed=0;previous=target;}
        ULONGLONG dt=tick?(now-tick)/10000:A830_BRIGHTNESS_INTERVAL_MS;tick=now;
        elapsed=(ULONG)min(elapsed+min(max(dt,1ULL),(ULONGLONG)A830_BRIGHTNESS_MAX_ADVANCE_MS),(ULONGLONG)A830_BRIGHTNESS_DURATION_MS);
        LONGLONG t=(LONGLONG)elapsed*65536/A830_BRIGHTNESS_DURATION_MS,s=t*t/65536*(196608-2*t)/65536;
        position=origin+((LONGLONG)target*65536-origin)*s/65536;
        USHORT next=(USHORT)((position+32768)/65536);
        if(next!=a->PanelBrightness) {
            NTSTATUS status=Send(0x51,next);
            if(NT_SUCCESS(status)){a->PanelBrightness=next;failures=0;}
            else {
                if(status!=STATUS_DEVICE_BUSY || ++failures>=3)break;
                position=(LONGLONG)a->PanelBrightness*65536;previous=0;
            }
        }
        KeReleaseMutex(&a->DisplayPowerLock,FALSE);
        if(timer){ExSetTimer(timer,-(LONGLONG)A830_BRIGHTNESS_INTERVAL_MS*10000,0,NULL);KeWaitForSingleObject(timer,Executive,KernelMode,FALSE,NULL);}
        else {LARGE_INTEGER pause;pause.QuadPart=-(LONGLONG)A830_BRIGHTNESS_INTERVAL_MS*10000;KeDelayExecutionThread(KernelMode,FALSE,&pause);}
    }
    if(timer)ExDeleteTimer(timer,TRUE,TRUE,NULL);
    a->BrightnessQueued=FALSE;KeSetEvent(&a->BrightnessIdle,IO_NO_INCREMENT,FALSE);
    KeReleaseMutex(&a->DisplayPowerLock,FALSE);
}
VOID A830BrightnessStop(A830_ADAPTER *a) {
    KeWaitForSingleObject(&a->BrightnessIdle,Executive,KernelMode,FALSE,NULL);
    KeWaitForSingleObject(&a->DisplayPowerLock,Executive,KernelMode,FALSE,NULL);
    KeReleaseMutex(&a->DisplayPowerLock,FALSE);
}
static NTSTATUS Set(PVOID context,UCHAR brightness) {
    A830_ADAPTER *a=context;if(brightness>100)return STATUS_INVALID_PARAMETER;
    KeWaitForSingleObject(&a->DisplayPowerLock,Executive,KernelMode,FALSE,NULL);
    a->Brightness=brightness;
    if(a->PanelOn && !a->Stopping && !a->BrightnessQueued && a->PanelBrightness!=A830BacklightLevel(brightness)) {
        a->BrightnessQueued=TRUE;KeClearEvent(&a->BrightnessIdle);IoQueueWorkItem(a->BrightnessWork,Fade,DelayedWorkQueue,a);
    }
    KeReleaseMutex(&a->DisplayPowerLock,FALSE);return STATUS_SUCCESS;
}
NTSTATUS A830BrightnessInterface(PVOID context,PQUERY_INTERFACE query) {
    static const GUID guid={0xfde5bba4,0xb3f9,0x46fb,{0xbd,0xaa,0x07,0x28,0xce,0x31,0x00,0xb4}};
    if(!RtlEqualMemory(query->InterfaceType,&guid,sizeof(guid)) || query->Version!=1)return STATUS_NOT_SUPPORTED;
    if(query->Size<sizeof(DXGK_BRIGHTNESS_INTERFACE) || !query->Interface)return STATUS_INVALID_PARAMETER;
    DXGK_BRIGHTNESS_INTERFACE value={sizeof(value),1,context,Reference,Reference,Levels,Set,Get};
    *(DXGK_BRIGHTNESS_INTERFACE *)query->Interface=value;return STATUS_SUCCESS;
}
NTSTATUS A830DisplayPower(A830_ADAPTER *a,ULONG uid,BOOLEAN on) {
    if(uid && uid!=DISPLAY_ADAPTER_HW_ID)return STATUS_SUCCESS;
    if(KeGetCurrentIrql()!=PASSIVE_LEVEL)return STATUS_INVALID_DEVICE_STATE;
    KeWaitForSingleObject(&a->DisplayPowerLock,Executive,KernelMode,FALSE,NULL);
    NTSTATUS status=STATUS_SUCCESS;
    if(uid)a->AdapterOn=on;else a->MonitorOn=on;
    on=a->AdapterOn && a->MonitorOn;
    if(a->PanelOn!=on) {
        status=Send(on?0x29:0x28,0);
        if(NT_SUCCESS(status)) {
            LARGE_INTEGER pause;pause.QuadPart=-200000;
            KeDelayExecutionThread(KernelMode,FALSE,&pause);a->PanelOn=on;
            if(on){USHORT brightness=A830BacklightLevel(a->Brightness);status=Send(0x51,brightness);if(NT_SUCCESS(status))a->PanelBrightness=brightness;}
        }
    }
    KeReleaseMutex(&a->DisplayPowerLock,FALSE);return status;
}
#endif

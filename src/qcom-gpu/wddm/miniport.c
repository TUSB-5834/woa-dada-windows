#include "adapter.h"
#include "../regs.h"
#include "../../platform/lock.h"
#if defined(DADA_RENDER_ONLY) || defined(DADA_UNIFIED_GPU)
#include "../../dada-accelerators/gpu-render.h"
#endif

static BOOLEAN Barrier(PVOID context){UNREFERENCED_PARAMETER(context);return TRUE;}
static VOID Synchronize(PVOID context) {
    A830_ADAPTER *a=context;BOOLEAN result;
    NTSTATUS status=a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle,Barrier,a,0,&result);
    if(!NT_SUCCESS(status))InterlockedExchange(&a->Failed,status);
}
static VOID DisplayWake(PKDPC dpc,PVOID context,PVOID first,PVOID second) {
    UNREFERENCED_PARAMETER(dpc);UNREFERENCED_PARAMETER(first);UNREFERENCED_PARAMETER(second);
    A830_ADAPTER *a=context;KeSetEvent(&a->Wake,IO_NO_INCREMENT,FALSE);
}
static VOID RegisterHardwareInfo(PDEVICE_OBJECT device) {
    HANDLE key;
    if(!NT_SUCCESS(IoOpenDeviceRegistryKey(device,PLUGPLAY_REGKEY_DRIVER,KEY_SET_VALUE,&key)))return;
    static const struct {PCWSTR Name,Value;} strings[]={
        {L"HardwareInformation.AdapterString",L"Qualcomm Adreno 830"},
        {L"HardwareInformation.ChipType",L"Qualcomm Adreno 830"},
        {L"HardwareInformation.DacType",L"Internal"},
        {L"HardwareInformation.BiosString",L"UEFI"}
    };
    UNICODE_STRING name,value;
    for(ULONG i=0;i<RTL_NUMBER_OF(strings);i++) {
        RtlInitUnicodeString(&name,strings[i].Name);RtlInitUnicodeString(&value,strings[i].Value);
        ZwSetValueKey(key,&name,0,REG_SZ,value.Buffer,value.Length+sizeof(WCHAR));
    }
    ULONG bytes=A830_SEGMENT_BYTES;ULONGLONG wideBytes=bytes;
    RtlInitUnicodeString(&name,L"HardwareInformation.MemorySize");
    ZwSetValueKey(key,&name,0,REG_DWORD,&bytes,sizeof(bytes));
    RtlInitUnicodeString(&name,L"HardwareInformation.qwMemorySize");
    ZwSetValueKey(key,&name,0,REG_QWORD,&wideBytes,sizeof(wideBytes));
    ZwClose(key);
}
static NTSTATUS Add(PDEVICE_OBJECT device,PVOID *context) {
#if defined(DADA_RENDER_ONLY) || defined(DADA_UNIFIED_GPU)
    DadaRenderRecord(DadaRenderAddDevice, STATUS_PENDING);
#endif
    A830_ADAPTER *a=ExAllocatePool2(POOL_FLAG_NON_PAGED,sizeof(*a),GPU_TAG);
    if(!a)return STATUS_INSUFFICIENT_RESOURCES;
#if !defined(DADA_RENDER_ONLY) && !defined(DADA_UNIFIED_GPU)
    a->BrightnessWork=IoAllocateWorkItem(device);
    if(!a->BrightnessWork){ExFreePoolWithTag(a,GPU_TAG);return STATUS_INSUFFICIENT_RESOURCES;}
    KeInitializeEvent(&a->BrightnessIdle,NotificationEvent,TRUE);
#endif
    RegisterHardwareInfo(device);

    GpuInitialize(&a->Hardware,Synchronize,a);KeInitializeSpinLock(&a->QueueLock);KeInitializeMutex(&a->DisplayPowerLock,0);
    KeInitializeEvent(&a->Wake,SynchronizationEvent,FALSE);
    KeInitializeEvent(&a->QuiesceLock,SynchronizationEvent,TRUE);
    KeInitializeEvent(&a->QuiescedEvent,NotificationEvent,FALSE);
    KeInitializeEvent(&a->ResumeEvent,NotificationEvent,TRUE);
    InitializeListHead(&a->Pending);InitializeListHead(&a->Free);InitializeListHead(&a->Inflight);InitializeListHead(&a->Contexts);KeInitializeSpinLock(&a->ContextLock);
    KeInitializeDpc(&a->DisplayWake,DisplayWake,a);
    ExInitializeRundownProtection(&a->ScanoutAccess);
    for(ULONG i=0;i<A830_QUEUE_DEPTH;i++)InsertTailList(&a->Free,&a->Jobs[i].Entry);
#ifdef DADA_UNIFIED_GPU
    a->Brightness=10;a->Dbv=307;a->PanelBrightness=307;
    a->ScanoutFormat=D3DDDIFMT_A8R8G8B8;
    *context=a;
#else
    a->Brightness=47;a->PanelBrightness=A830BacklightLevel(a->Brightness);*context=a;
#endif
#if defined(DADA_RENDER_ONLY) || defined(DADA_UNIFIED_GPU)
    DadaRenderRecord(DadaRenderAddComplete, STATUS_SUCCESS);
#endif
    return STATUS_SUCCESS;
}
static VOID StopWorker(A830_ADAPTER *a) {
    InterlockedIncrement(&a->Generation);InterlockedExchange(&a->Failed,STATUS_DEVICE_NOT_READY);
    InterlockedExchange(&a->Stopping,1);
#ifndef DADA_RENDER_ONLY
    A830BrightnessStop(a);
#endif
    KIRQL old;KeAcquireSpinLock(&a->ContextLock,&old);
    for(PLIST_ENTRY e=a->Contexts.Flink;e!=&a->Contexts;e=e->Flink) {
        A830_CONTEXT *c=CONTAINING_RECORD(e,A830_CONTEXT,Entry);A830_COMPLETION *page=(PVOID)c->CompletionBuffer.Cpu;
        InterlockedExchange((volatile LONG *)&page->Status,STATUS_DEVICE_REMOVED);InterlockedIncrement((volatile LONG *)&page->Generation);
        KeSetEvent(c->Completion,IO_NO_INCREMENT,FALSE);
    }
    KeReleaseSpinLock(&a->ContextLock,old);KeSetEvent(&a->Wake,IO_NO_INCREMENT,FALSE);
    if(a->Thread){ZwWaitForSingleObject(a->Thread,FALSE,NULL);ZwClose(a->Thread);a->Thread=NULL;}
    /* Hardware may still read pinned command BOs. Quiesce before dropping references. */
    {
       if(a->BridgeAttached)A830BridgeStopHardware(a);
        else if(a->Hardware.Online)GpuStop(&a->Hardware);
    }
    A830Retire(a);a->IrqRead=a->IrqWrite;
    PLIST_ENTRY entry;
    while((entry=ExInterlockedRemoveHeadList(&a->Pending,&a->QueueLock))) {
        A830FinishJob(CONTAINING_RECORD(entry,A830_JOB,Entry),TRUE);
        A830RecycleJob(a,CONTAINING_RECORD(entry,A830_JOB,Entry));
    }
}
static NTSTATUS StartWorker(A830_ADAPTER *a) {
    OBJECT_ATTRIBUTES attributes;InitializeObjectAttributes(&attributes,NULL,OBJ_KERNEL_HANDLE,NULL,NULL);
    InterlockedExchange(&a->Stopping,0);
    return PsCreateSystemThread(&a->Thread,SYNCHRONIZE,&attributes,NULL,NULL,A830Worker,a);
}
NTSTATUS A830AdapterMpssQuiesce(A830_ADAPTER *a,BOOLEAN quiesce,PULONG ackOut) {
    if(ackOut)*ackOut=0;
    if(!a){if(ackOut)*ackOut=0xE0u;return STATUS_DEVICE_NOT_READY;}
    if(KeGetCurrentIrql()!=PASSIVE_LEVEL){if(ackOut)*ackOut=0xE4u;return STATUS_INVALID_DEVICE_STATE;}
    if(quiesce) {
        KeWaitForSingleObject(&a->QuiesceLock,Executive,KernelMode,FALSE,NULL);
        if(a->QuiesceDisabled || a->Stopping || a->Failed || a->QuiesceActive || !a->Thread) {
            if(ackOut)*ackOut=0xE1u;
            KeSetEvent(&a->QuiesceLock,IO_NO_INCREMENT,FALSE);
            return STATUS_INVALID_DEVICE_STATE;
        }
        ULONG mode=a->QuiesceMode;
        if(mode==4u) {
            if(ackOut)*ackOut=0x14u;
            KeSetEvent(&a->QuiesceLock,IO_NO_INCREMENT,FALSE);
            return STATUS_SUCCESS;
        }
        if(ackOut)*ackOut=1u;
        if(mode==10u) {
            InterlockedExchange(&a->Quiescing,10);
            KeSetEvent(&a->Wake,IO_NO_INCREMENT,FALSE);
        } else if(mode!=5u && mode!=7u) {
            LONG workerMode=(mode==8u || mode==9u || mode==11u)?(LONG)mode:1;
            KeClearEvent(&a->QuiescedEvent);
            if(workerMode==1)KeClearEvent(&a->ResumeEvent);
            InterlockedExchange(&a->Quiescing,workerMode);
            { KIRQL old; KeAcquireSpinLock(&a->QueueLock,&old); KeReleaseSpinLock(&a->QueueLock,old); }
            KeSetEvent(&a->Wake,IO_NO_INCREMENT,FALSE);
            LARGE_INTEGER timeout;timeout.QuadPart=-50000000LL;
            if(KeWaitForSingleObject(&a->QuiescedEvent,Executive,KernelMode,FALSE,&timeout)!=STATUS_SUCCESS) {
                InterlockedExchange(&a->Quiescing,0);
                KeSetEvent(&a->ResumeEvent,IO_NO_INCREMENT,FALSE);
                KeSetEvent(&a->Wake,IO_NO_INCREMENT,FALSE);
                KeSetEvent(&a->QuiesceLock,IO_NO_INCREMENT,FALSE);
                if(ackOut)*ackOut=0xE2u;
                return STATUS_IO_TIMEOUT;
            }
        }
        if(ackOut)*ackOut=2u;
        if(a->BridgeAttached && (mode<=7u || mode==11u))A830BridgeQuiesceBegin(a,mode);
        else if(!a->BridgeAttached && mode==0u)GpuSuspend(&a->Hardware);
        else if(!a->BridgeAttached && mode==2u)GpuSuspendKeepPower(&a->Hardware);
        else if(!a->BridgeAttached && mode==3u)GpuSuspendSlumberOnly(&a->Hardware);
        a->QuiesceActive=TRUE;
        if(ackOut)*ackOut=mode?(0x10u|mode):3u;
        return STATUS_SUCCESS;
    }
    if(a->QuiesceMode==4u){if(ackOut)*ackOut=0x24u;return STATUS_SUCCESS;}
    if(!a->QuiesceActive){if(ackOut)*ackOut=0xE5u;return STATUS_SUCCESS;}
    ULONG mode=a->QuiesceMode;
    BOOLEAN hwStopped=(mode==0u || mode==2u || mode==3u);
    NTSTATUS st=(a->BridgeAttached && (mode<=7u || mode==11u))?A830BridgeQuiesceEnd(a,mode):(hwStopped?GpuResume(&a->Hardware):STATUS_SUCCESS);
#ifndef DADA_RENDER_ONLY
    if(!a->BridgeAttached && hwStopped && NT_SUCCESS(st))QcomGpuScanoutAfterQuiesce(a);
#endif
    if(!NT_SUCCESS(st))InterlockedExchange(&a->Failed,st);
    a->QuiesceActive=FALSE;
    if(mode!=5u && mode!=7u) {
        InterlockedExchange(&a->Quiescing,0);
        KeSetEvent(&a->ResumeEvent,IO_NO_INCREMENT,FALSE);
        KeSetEvent(&a->Wake,IO_NO_INCREMENT,FALSE);
    }
    KeSetEvent(&a->QuiesceLock,IO_NO_INCREMENT,FALSE);
    if(ackOut)*ackOut=NT_SUCCESS(st)?(mode?(0x20u|mode):4u):0xE3u;
    return st;
}
static VOID EnableMpssQuiesce(A830_ADAPTER *a) {
    a->QuiesceDisabled=FALSE;a->QuiesceActive=FALSE;
}
static VOID DisableMpssQuiesce(A830_ADAPTER *a) {
    KeWaitForSingleObject(&a->QuiesceLock,Executive,KernelMode,FALSE,NULL);
    a->QuiesceDisabled=TRUE;
    KeSetEvent(&a->QuiesceLock,IO_NO_INCREMENT,FALSE);
}
NTSTATUS A830AdapterStop(PVOID context) {
    A830_ADAPTER *a=context;

    DisableMpssQuiesce(a);
    StopWorker(a);
#ifndef DADA_RENDER_ONLY
    NTSTATUS display=A830DpuStop(a);
    if(!NT_SUCCESS(display))return display;
    NTSTATUS copied=QcomGpuScanoutStop(a);if(!NT_SUCCESS(copied))return copied;
#endif
    A830BridgeDetach(a);
    GpuStop(&a->Hardware);A830MemoryStop(a);GpuUnbind(&a->Hardware);
    a->GpuRegisters.QuadPart = 0;
#ifndef DADA_RENDER_ONLY
    A830DisplayStop(a);
#endif
    return STATUS_SUCCESS;
}
static NTSTATUS Start(PVOID context,PDXGK_START_INFO start,PDXGKRNL_INTERFACE dxgk,PULONG sources,PULONG children) {
    UNREFERENCED_PARAMETER(start);
    A830_ADAPTER *a=context;a->Dxgk=*dxgk;*sources=0;*children=0;
    InterlockedExchange(&a->Failed,0);

#if defined(DADA_RENDER_ONLY) || defined(DADA_UNIFIED_GPU)
    DadaRenderRecord(DadaRenderStartDevice, STATUS_PENDING);
#endif
#ifndef DADA_RENDER_ONLY
    NTSTATUS displayStatus=A830DisplayStart(a);
#ifdef DADA_UNIFIED_GPU
    DadaRenderRecord(DadaRenderDisplayStart, displayStatus);
#endif

    if(!NT_SUCCESS(displayStatus))return displayStatus;
    *sources=1;*children=1;
#endif
    DXGK_DEVICE_INFO info={0};NTSTATUS status=dxgk->DxgkCbGetDeviceInformation(dxgk->DeviceHandle,&info);
#if defined(DADA_RENDER_ONLY) || defined(DADA_UNIFIED_GPU)
    DadaRenderRecord(DadaRenderDeviceInfo, status);
#endif
    if (!NT_SUCCESS(status)) {
#ifndef DADA_RENDER_ONLY
        A830DisplayStop(a);
#endif
        return status;
    }
#if defined(DADA_RENDER_ONLY) || defined(DADA_UNIFIED_GPU)
    if (!info.TranslatedResourceList) {
        DadaRenderRecord(DadaRenderResources, STATUS_DEVICE_CONFIGURATION_ERROR);
#ifndef DADA_RENDER_ONLY
        A830DisplayStop(a);
#endif
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }
#endif
    PHYSICAL_ADDRESS registers={0};ULONG length=0;
#ifdef DADA_UNIFIED_GPU
    ULONGLONG framebufferResource=0,framebufferBytes=0;
#endif
    for(ULONG list=0;list<info.TranslatedResourceList->Count;list++) {
        PCM_PARTIAL_RESOURCE_LIST resources=&info.TranslatedResourceList->List[list].PartialResourceList;
        for(ULONG i=0;i<resources->Count;i++) {
            PCM_PARTIAL_RESOURCE_DESCRIPTOR r=resources->PartialDescriptors+i;
            if(r->Type==CmResourceTypeMemory && r->u.Memory.Start.QuadPart==0x03D00000){registers=r->u.Memory.Start;length=r->u.Memory.Length;}
#ifdef DADA_UNIFIED_GPU
            if(r->Type==CmResourceTypeMemory && r->u.Memory.Start.QuadPart==DADA_FRAMEBUFFER_BASE){
                framebufferResource=(ULONGLONG)r->u.Memory.Start.QuadPart;
                framebufferBytes=r->u.Memory.Length;
            }
#endif
        }
    }

#if defined(DADA_RENDER_ONLY) || defined(DADA_UNIFIED_GPU)
    status = registers.QuadPart == 0x03D00000 && length == GPU_WINDOW ?
        STATUS_SUCCESS : STATUS_DEVICE_CONFIGURATION_ERROR;
#ifdef DADA_UNIFIED_GPU
    if (NT_SUCCESS(status) &&
        !DadaFramebufferValid(a->DisplayInfo.Width, a->DisplayInfo.Height, a->DisplayInfo.Pitch,
                              (ULONGLONG)a->DisplayInfo.PhysicAddress.QuadPart,
                              framebufferResource, framebufferBytes)) {
        status = STATUS_DEVICE_CONFIGURATION_ERROR;
    }
#endif
    DadaRenderRecord(DadaRenderResources, status);
    if (!NT_SUCCESS(status)) {
#ifndef DADA_RENDER_ONLY
        A830DisplayStop(a);
#endif
        return status;
    }
    status = DadaRenderAuthenticate();
    if (!NT_SUCCESS(status)) {
#ifndef DADA_RENDER_ONLY
        A830DisplayStop(a);
#endif
        return status;
    }
    DadaRenderRecord(DadaRenderBind, STATUS_PENDING);
#endif
    a->GpuRegisters=registers;a->GpuRegisterSize=length;

    PLATFORM_LOCK_GUARD gpuBootGuard={0};
    (VOID)PlatformGpuMpssBootLockAcquire(&gpuBootGuard);

    status=GpuBind(&a->Hardware,registers,length);

    if(NT_SUCCESS(status))status=GpuStart(&a->Hardware);

#if defined(DADA_RENDER_ONLY) || defined(DADA_UNIFIED_GPU)
    if (NT_SUCCESS(status)) DadaRenderRecord(DadaRenderMemory, STATUS_PENDING);
#endif
    if(NT_SUCCESS(status))status=A830MemoryStart(a);
#ifndef DADA_RENDER_ONLY
    if(NT_SUCCESS(status)) {
        /* Map the two independent fallback frames before DPU can take over.
           Allocation/CreateResource retains an ordinary-BO escape path. */
        NTSTATUS scanoutStatus=QcomGpuScanoutStart(a);
#ifdef DADA_UNIFIED_GPU
        DadaRenderRecord(DadaRenderScanoutStart, scanoutStatus);
        if(a->EnableDpuDirectScanout)A830DpuInitialize(a);
#else
        UNREFERENCED_PARAMETER(scanoutStatus);
        A830DpuInitialize(a);
#endif
    }
#endif
#if defined(DADA_RENDER_ONLY) || defined(DADA_UNIFIED_GPU)
    if (NT_SUCCESS(status)) DadaRenderRecord(DadaRenderWorker, STATUS_PENDING);
#endif
    if(NT_SUCCESS(status))status=StartWorker(a);

    if(NT_SUCCESS(status))EnableMpssQuiesce(a);
    if(NT_SUCCESS(status))A830BridgeAttach(a);
    PlatformLockRelease(&gpuBootGuard);
#ifdef DADA_UNIFIED_GPU
    if(NT_SUCCESS(status))DadaRenderRecord(DadaRenderBridgeAttach, STATUS_SUCCESS);
#endif
#if defined(DADA_RENDER_ONLY) || defined(DADA_UNIFIED_GPU)
    DadaRenderRecord(DadaRenderReady, status);
#endif
    if(!NT_SUCCESS(status))A830AdapterStop(a);

    return status;
}
static NTSTATUS Remove(PVOID context){
    A830_ADAPTER *a=context;KeRemoveQueueDpc(&a->DisplayWake);KeFlushQueuedDpcs();
    A830BridgeRemove();
#if !defined(DADA_RENDER_ONLY) && !defined(DADA_UNIFIED_GPU)
    IoFreeWorkItem(a->BrightnessWork);
#endif
    ExFreePoolWithTag(a,GPU_TAG);return STATUS_SUCCESS;
}
static BOOLEAN Interrupt(PVOID context,ULONG message) {
    UNREFERENCED_PARAMETER(message);A830_ADAPTER *a=context;BOOLEAN handled=FALSE;

    for(ULONG i=0;i<4+RTL_NUMBER_OF(a->Hardware.Vm);i++)if(GpuInterrupt(&a->Hardware,i))handled=TRUE;
    if(handled && a->Hardware.Fault && !InterlockedCompareExchange(&a->Failed,(LONG)a->Hardware.Fault,0)) {
        KeMemoryBarrier();
        if(a->IrqRead!=a->IrqWrite) {
            ULONG slot=a->IrqRead%RTL_NUMBER_OF(a->IrqRecords);
            InterlockedExchange64(&a->FaultFence,((LONG64)a->IrqRecords[slot].Node<<32)|a->IrqRecords[slot].Fence);
        }
    }
    if(handled)A830InterruptComplete(a);
    if(handled)a->Dxgk.DxgkCbQueueDpc(a->Dxgk.DeviceHandle);return handled;
}
static VOID Dpc(PVOID context) {
    A830_ADAPTER *a=context;GpuDpc(&a->Hardware);
    KIRQL old;KeAcquireSpinLock(&a->ContextLock,&old);
    for(PLIST_ENTRY e=a->Contexts.Flink;e!=&a->Contexts;e=e->Flink) {
        A830_CONTEXT *c=CONTAINING_RECORD(e,A830_CONTEXT,Entry);
        A830_COMPLETION *page=(PVOID)c->CompletionBuffer.Cpu;
        LONG failed=InterlockedCompareExchange(&a->Failed,0,0);
        if(failed && !InterlockedCompareExchange((volatile LONG *)&page->Status,failed,0))
            InterlockedIncrement((volatile LONG *)&page->Generation);
        ULONGLONG completed=page->Completed;
        if(c->Completion && (completed!=c->NotifiedSequence || page->Status)) {
            c->NotifiedSequence=completed;KeSetEvent(c->Completion,IO_NO_INCREMENT,FALSE);
        }
    }
    KeReleaseSpinLock(&a->ContextLock,old);
    KeSetEvent(&a->Wake,IO_NO_INCREMENT,FALSE);
    if(InterlockedExchange(&a->SchedulerDpcPending,0))a->Dxgk.DxgkCbNotifyDpc(a->Dxgk.DeviceHandle);
}
static NTSTATUS Dispatch(PVOID context,ULONG source,PVIDEO_REQUEST_PACKET packet) {
    UNREFERENCED_PARAMETER(context);UNREFERENCED_PARAMETER(source);packet->StatusBlock->Status=1;return STATUS_NOT_SUPPORTED;
}
static NTSTATUS Children(PVOID context,PDXGK_CHILD_DESCRIPTOR descriptors,ULONG bytes) {
    UNREFERENCED_PARAMETER(context);
#ifdef DADA_RENDER_ONLY
    // The graphics kernel requires the query entry point at registration.
    // Start reports zero children. Keep even the trailing sentinel empty.
    if (bytes && !descriptors) return STATUS_INVALID_PARAMETER;
    if (bytes) RtlZeroMemory(descriptors, bytes);
    return STATUS_SUCCESS;
#else
    if(bytes<2*sizeof(*descriptors))return STATUS_BUFFER_TOO_SMALL;
    RtlZeroMemory(descriptors,bytes);descriptors[0].ChildDeviceType=TypeVideoOutput;
    descriptors[0].ChildCapabilities.HpdAwareness=HpdAwarenessAlwaysConnected;
    descriptors[0].ChildCapabilities.Type.VideoOutput.InterfaceTechnology=D3DKMDT_VOT_INTERNAL;
    return STATUS_SUCCESS;
#endif
}
static NTSTATUS ChildStatus(PVOID context,PDXGK_CHILD_STATUS status,BOOLEAN nonDestructive) {
    UNREFERENCED_PARAMETER(context);UNREFERENCED_PARAMETER(nonDestructive);
#ifdef DADA_RENDER_ONLY
    UNREFERENCED_PARAMETER(status);
    return STATUS_INVALID_PARAMETER;
#else
    if(status->ChildUid)return STATUS_INVALID_PARAMETER;
    if(status->Type!=StatusConnection)return STATUS_NOT_SUPPORTED;
    status->HotPlug.Connected=TRUE;return STATUS_SUCCESS;
#endif
}
static NTSTATUS APIENTRY MonitorLink(HANDLE adapter,DXGKARG_UPDATEMONITORLINKINFO *p) {
    UNREFERENCED_PARAMETER(adapter);if(p->VideoPresentTargetId)return STATUS_INVALID_PARAMETER;
    p->MonitorLinkInfo.Capabilities.Value=0;p->MonitorLinkInfo.DitheringSupport.Value=0;
#ifdef DADA_UNIFIED_GPU
    p->MonitorLinkInfo.Capabilities.WideColorSpace=1;
    p->MonitorLinkInfo.Capabilities.HighColorSpace=1;
    p->MonitorLinkInfo.Capabilities.DynamicColorSpace=1;
    p->MonitorLinkInfo.Capabilities.DynamicBitsPerColorChannel=1;
    p->MonitorLinkInfo.Capabilities.DynamicColorEncodingFormat=1;
    p->MonitorLinkInfo.Capabilities.VariableRefresh=1;
#endif
    return STATUS_SUCCESS;
}
static NTSTATUS Descriptor(PVOID context,ULONG child,PDXGK_DEVICE_DESCRIPTOR descriptor) {
    UNREFERENCED_PARAMETER(context);
#ifdef DADA_UNIFIED_GPU
    static const UCHAR edid[256]={
        0x00,0xff,0xff,0xff,0xff,0xff,0xff,0x00,0x61,0xa9,0x30,0x08,0x29,0x11,0x26,0x20,
        0x01,0x23,0x01,0x04,0xb5,0x07,0x0f,0x78,0x07,0x0f,0x91,0xae,0x52,0x43,0xb0,0x26,
        0x0f,0x50,0x54,0x00,0x00,0x00,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,
        0x01,0x01,0x01,0x01,0x01,0x01,0x88,0xa3,0xb0,0x40,0x40,0x6e,0x5a,0xa0,0x10,0x10,
        0x88,0x00,0x45,0x9a,0x00,0x00,0x00,0x1e,0xc4,0x51,0xb0,0x40,0x40,0x6e,0x5a,0xa0,
        0x10,0x10,0x88,0x00,0x45,0x9a,0x00,0x00,0x00,0x1e,0x00,0x00,0x00,0xfd,0x02,0x18,
        0x78,0x42,0x4d,0x2a,0x00,0x0a,0x20,0x20,0x20,0x20,0x20,0x20,0x00,0x00,0x00,0xfc,
        0x00,0x58,0x69,0x61,0x6f,0x6d,0x69,0x20,0x31,0x35,0x0a,0x20,0x20,0x20,0x01,0x35,
        0x02,0x03,0x12,0x80,0xe3,0x05,0xc0,0x80,0xe6,0x06,0x07,0x01,0xa0,0x8b,0x12,0xe2,
        0x00,0xc0,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x6e
    };
    if(child || !descriptor || !descriptor->DescriptorBuffer || !descriptor->DescriptorLength)
        return STATUS_INVALID_PARAMETER;
    if(descriptor->DescriptorOffset>=sizeof(edid))
        return STATUS_MONITOR_NO_MORE_DESCRIPTOR_DATA;
    ULONG copyBytes=min(descriptor->DescriptorLength,(ULONG)sizeof(edid)-descriptor->DescriptorOffset);
    RtlCopyMemory(descriptor->DescriptorBuffer,edid+descriptor->DescriptorOffset,copyBytes);
    return STATUS_SUCCESS;
#else
    UNREFERENCED_PARAMETER(child);UNREFERENCED_PARAMETER(descriptor);return STATUS_MONITOR_NO_DESCRIPTOR;
#endif
}
#ifdef DADA_RENDER_ONLY
static NTSTATUS ResetToFence(A830_ADAPTER *a, ULONG aborted[A830_NODE_COUNT]);
#endif
static NTSTATUS Power(PVOID context,ULONG uid,DEVICE_POWER_STATE state,POWER_ACTION action) {
#ifdef DADA_UNIFIED_GPU
    if(action==PowerActionShutdown || action==PowerActionShutdownReset || action==PowerActionShutdownOff)
        return STATUS_SUCCESS;
    DadaRenderRecord(DadaRenderPowerState, (NTSTATUS)(((uid & 0xFFFFu) << 16) | ((ULONG)state & 0xFFu) | (((ULONG)action & 0xFFu) << 8)));
#else
    UNREFERENCED_PARAMETER(action);
#endif
    if(state<PowerDeviceD0 || state>PowerDeviceD3)return STATUS_INVALID_PARAMETER;
#ifdef DADA_RENDER_ONLY
    A830_ADAPTER *a = context;
    if (uid != DISPLAY_ADAPTER_HW_ID) return STATUS_NOT_SUPPORTED;
    if (!a->GpuRegisters.QuadPart) return STATUS_SUCCESS;
    if (state != PowerDeviceD0) {
        if (a->Thread) StopWorker(a);
        return STATUS_SUCCESS;
    }
    if (a->Thread) return STATUS_SUCCESS;
    ULONG aborted[A830_NODE_COUNT];
    NTSTATUS status = ResetToFence(a, aborted);
    return NT_SUCCESS(status) ? StartWorker(a) : status;
#else
    return A830DisplayPower(context,uid,state==PowerDeviceD0);
#endif
}
static VOID Unload(VOID){
    A830BridgeDestroy();
#if defined(DADA_RENDER_ONLY) || defined(DADA_UNIFIED_GPU)
    DadaRenderCloseTrace();
#endif
}
static NTSTATUS APIENTRY Collect(HANDLE adapter,const DXGKARG_COLLECTDBGINFO *p) {
    UNREFERENCED_PARAMETER(adapter);UNREFERENCED_PARAMETER(p);return STATUS_NOT_SUPPORTED;
}
static NTSTATUS APIENTRY StopCapture(HANDLE adapter,const DXGKARG_STOPCAPTURE *p) {
    UNREFERENCED_PARAMETER(adapter);UNREFERENCED_PARAMETER(p);return STATUS_SUCCESS;
}
static VOID APIENTRY StablePower(HANDLE adapter,const DXGKARG_SETSTABLEPOWERSTATE *p) {
    UNREFERENCED_PARAMETER(adapter);
    UNREFERENCED_PARAMETER(p);
}
static NTSTATUS APIENTRY Calibrate(HANDLE adapter,UINT32 node,UINT32 engine,DXGKARG_CALIBRATEGPUCLOCK *p) {
    A830_ADAPTER *a=adapter;if(node>=A830_NODE_COUNT || engine)return STATUS_INVALID_PARAMETER;
    LARGE_INTEGER freq={0},before=KeQueryPerformanceCounter(&freq);
    ULONGLONG counter=0;
    NTSTATUS status=a->BridgeAttached?A830BridgeTimestamp(&counter):GpuTimestamp(&a->Hardware,&counter);
    LARGE_INTEGER after=KeQueryPerformanceCounter(NULL);
    ULONGLONG cpu=(ULONGLONG)before.QuadPart+((ULONGLONG)(after.QuadPart-before.QuadPart)/2);
    if(!NT_SUCCESS(status)) {
        ULONGLONG f=(ULONGLONG)freq.QuadPart;
        counter=(!f || f==19200000ULL)?cpu:(cpu/f)*19200000ULL+((cpu%f)*19200000ULL)/f;
    }
    RtlZeroMemory(p,sizeof(*p));
    p->GpuFrequency=19200000;p->GpuClockCounter=counter;
    p->CpuClockCounter=cpu;
    return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY Present(HANDLE context,DXGKARG_PRESENT *p) {
    return A830Present(context,p);
}
static NTSTATUS APIENTRY ControlInterrupt(HANDLE adapter,DXGK_INTERRUPT_TYPE type,BOOLEAN enabled) {
#ifdef DADA_RENDER_ONLY
    // The panel and its vblank interrupt belong to the separate display adapter.
    UNREFERENCED_PARAMETER(adapter);
    UNREFERENCED_PARAMETER(type);
    UNREFERENCED_PARAMETER(enabled);
    return STATUS_NOT_IMPLEMENTED;
#else
    A830_ADAPTER *a=adapter;
    if(type==DXGK_INTERRUPT_CRTC_VSYNC) {
        InterlockedExchange(&a->VsyncEnabled,enabled);A830DpuEnableVsync(a,enabled);A830WakeDisplay(a);
        return STATUS_SUCCESS;
    }
    return STATUS_SUCCESS;
#endif
}
static NTSTATUS APIENTRY Cancel(HANDLE adapter,const DXGKARG_CANCELCOMMAND *p) {
    UNREFERENCED_PARAMETER(adapter);
    if(p->DmaBufferPrivateDataSize>=sizeof(A830_DMA)) {
        A830_DMA *dma=p->pDmaBufferPrivateData;
        A830CancelRendered(adapter,dma);
    }
    return STATUS_SUCCESS;
}
static VOID ResetDevice(PVOID context) {
    A830_ADAPTER *a=context;InterlockedExchange(&a->Failed,STATUS_DEVICE_HARDWARE_ERROR);
    /* Bugcheck callbacks cannot wait or delete timers. Restore inherited
       framebuffer addresses using the dedicated MMIO-only DPU hook. */
#ifndef DADA_RENDER_ONLY
    A830DpuRestoreRegisters(a);
#endif
    if(a->Hardware.Powered && a->Hardware.Stage>=6){Gw(&a->Hardware,REG_A8XX_CP_SQE_CNTL,3);Gw(&a->Hardware,REG_A8XX_RBBM_INT_0_MASK,0);}
}
static NTSTATUS Interface(PVOID context,PQUERY_INTERFACE query) {
    return A830BrightnessInterface(context,query);
}
static NTSTATUS APIENTRY CreateDevice(HANDLE adapter,DXGKARG_CREATEDEVICE *p) {
    A830_DEVICE *d=ExAllocatePool2(POOL_FLAG_NON_PAGED,sizeof(*d),GPU_TAG);if(!d)return STATUS_INSUFFICIENT_RESOURCES;
    d->Adapter=adapter;d->Process=p->hKmdProcess;p->hDevice=d;return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY CreateProcess(HANDLE adapter,DXGKARG_CREATEPROCESS *p) {
    A830_ADAPTER *a=adapter;
    if(p->Flags.VirtualMachineProcess || p->Flags.VirtualMachineWorkerProcess)return STATUS_NOT_SUPPORTED;
    A830_PROCESS *process=ExAllocatePool2(POOL_FLAG_NON_PAGED,sizeof(*process),GPU_TAG);if(!process)return STATUS_INSUFFICIENT_RESOURCES;
    process->Owner=PsGetCurrentProcess();ObReferenceObject(process->Owner);KeInitializeMutex(&process->Lock,0);
    process->System=p->Flags.SystemProcess!=0;
    if(!process->System && a->Dxgk.DxgkCbReserveGpuVirtualAddressRange) {
        DXGKARGCB_RESERVEGPUVIRTUALADDRESSRANGE range={0};range.hDxgkProcess=p->hDxgkProcess;
        range.BaseAddress=0x40000000;range.SizeInBytes=0xC0000000;range.Alignment=0x200000;
        NTSTATUS status=a->Dxgk.DxgkCbReserveGpuVirtualAddressRange(a->Dxgk.DeviceHandle,&range);
        process->Reserved=NT_SUCCESS(status) && range.StartVirtualAddress==range.BaseAddress;
    }
    p->hKmdProcess=process;return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY DestroyProcess(HANDLE adapter,HANDLE handle) {
    UNREFERENCED_PARAMETER(adapter);A830_PROCESS *process=handle;
    ObDereferenceObject(process->Owner);ExFreePoolWithTag(process,GPU_TAG);return STATUS_SUCCESS;
}
static SIZE_T APIENTRY RootSize(HANDLE adapter,DXGKARG_GETROOTPAGETABLESIZE *p) {
    UNREFERENCED_PARAMETER(adapter);if(p->PhysicalAdapterIndex || p->NumberOfPte>512)return 0;
    p->NumberOfPte=512;return PAGE_SIZE;
}
static VOID APIENTRY SetRoot(HANDLE adapter,const DXGKARG_SETROOTPAGETABLE *p) {
    A830_ADAPTER *a=adapter;A830_CONTEXT *c=p->hContext;NTSTATUS status=STATUS_INVALID_PARAMETER;ULONGLONG physical;
    if(!c || c->Adapter!=a){status=STATUS_INVALID_HANDLE;goto fail;}
    if(p->NumEntries!=512){status=STATUS_INVALID_BUFFER_SIZE;goto fail;}
    status=A830PhysicalAddress(a,p->Address.SegmentId,p->Address.SegmentOffset,&physical);
    if(!NT_SUCCESS(status))goto fail;
    if(!physical || (physical&4095) || physical>>44){status=STATUS_INVALID_ADDRESS;goto fail;}
    if(c->System){InterlockedExchange64((volatile LONG64 *)&a->PagingRoot,physical);return;}
    if(!c->Virtual || !c->AddressSpace){status=STATUS_INVALID_DEVICE_STATE;goto fail;}
    A830_PROCESS *process=c->AddressSpace;
    KeWaitForSingleObject(&process->Lock,Executive,KernelMode,FALSE,NULL);
    status=A830CopyKernelMappings(a,physical);if(NT_SUCCESS(status))process->Root=physical;
    KeReleaseMutex(&process->Lock,FALSE);
    if(NT_SUCCESS(status))return;
fail:
    InterlockedExchange(&a->Failed,status);KeSetEvent(&a->Wake,0,FALSE);
}
static NTSTATUS APIENTRY DestroyDevice(HANDLE device){ExFreePoolWithTag(device,GPU_TAG);return STATUS_SUCCESS;}
static NTSTATUS APIENTRY CreateContext(HANDLE device,DXGKARG_CREATECONTEXT *p) {

    A830_DEVICE *d=device;if(p->NodeOrdinal>=A830_NODE_COUNT || p->EngineAffinity>1 ||
        (p->NodeOrdinal==1 && !p->Flags.VirtualAddressing) ||
        (p->Flags.VirtualAddressing && !p->Flags.SystemContext && (!d->Process || !d->Process->Reserved || p->PrivateDriverDataSize!=sizeof(A830_CONTEXT_DATA))))return STATUS_NOT_SUPPORTED;
    A830_CONTEXT *c=ExAllocatePool2(POOL_FLAG_NON_PAGED,sizeof(*c),GPU_TAG);if(!c)return STATUS_INSUFFICIENT_RESOURCES;
    c->Adapter=d->Adapter;c->Process=PsGetCurrentProcess();c->AddressSpace=d->Process;c->Virtual=p->Flags.VirtualAddressing!=0;c->System=p->Flags.SystemContext!=0;c->Node=p->NodeOrdinal;
    ObReferenceObject(c->Process);ExInitializeRundownProtection(&c->Jobs);KeInitializeSpinLock(&c->TokenLock);InitializeListHead(&c->Rendered);
    if(p->PrivateDriverDataSize) {
        if(p->PrivateDriverDataSize!=sizeof(A830_CONTEXT_DATA) || !p->pPrivateDriverData) {

            ObDereferenceObject(c->Process);ExFreePoolWithTag(c,GPU_TAG);return STATUS_INVALID_PARAMETER;
        }
        A830_CONTEXT_DATA data;
        __try {RtlCopyMemory(&data,p->pPrivateDriverData,sizeof(data));}
        __except(EXCEPTION_EXECUTE_HANDLER){ObDereferenceObject(c->Process);ExFreePoolWithTag(c,GPU_TAG);return GetExceptionCode();}
        if(data.Version!=A830_ABI_VERSION || data.Reserved || !data.CompletionEvent){ObDereferenceObject(c->Process);ExFreePoolWithTag(c,GPU_TAG);return STATUS_INVALID_PARAMETER;}
        NTSTATUS status=ObReferenceObjectByHandle((HANDLE)(ULONG_PTR)data.CompletionEvent,EVENT_MODIFY_STATE,*ExEventObjectType,
            UserMode,(PVOID *)&c->Completion,NULL);
        if(!NT_SUCCESS(status)){ObDereferenceObject(c->Process);ExFreePoolWithTag(c,GPU_TAG);return status;}
        status=A830ContextStart(c,&data);
        if(!NT_SUCCESS(status)){ObDereferenceObject(c->Completion);ObDereferenceObject(c->Process);ExFreePoolWithTag(c,GPU_TAG);return status;}
        __try {RtlCopyMemory(p->pPrivateDriverData,&data,sizeof(data));}
        __except(EXCEPTION_EXECUTE_HANDLER){A830ContextStop(c);ObDereferenceObject(c->Completion);ObDereferenceObject(c->Process);ExFreePoolWithTag(c,GPU_TAG);return GetExceptionCode();}

    }
    p->hContext=c;RtlZeroMemory(&p->ContextInfo,sizeof(p->ContextInfo));
    p->ContextInfo.DmaBufferSize=A830_DMA_BYTES;p->ContextInfo.DmaBufferPrivateDataSize=sizeof(A830_DMA);
    p->ContextInfo.Caps.NoPatchingRequired=c->Virtual || c->System;
    p->ContextInfo.AllocationListSize=128;p->ContextInfo.PatchLocationListSize=128;
    return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY DestroyContext(HANDLE context){A830_CONTEXT *c=context;A830ContextStop(c);if(c->Completion)ObDereferenceObject(c->Completion);ObDereferenceObject(c->Process);ExFreePoolWithTag(context,GPU_TAG);return STATUS_SUCCESS;}
static NTSTATUS APIENTRY Open(HANDLE device,const DXGKARG_OPENALLOCATION *p) {
    A830_DEVICE *d=device;

    for(ULONG i=0;i<p->NumAllocations;i++) {
        DXGKARGCB_GETHANDLEDATA data={0};data.hObject=p->pOpenAllocation[i].hAllocation;data.Type=DXGK_HANDLE_ALLOCATION;
        PVOID allocation=NULL;
        if(d->Adapter->Dxgk.DxgkCbAcquireHandleData && d->Adapter->Dxgk.DxgkCbReleaseHandleData) {
            DXGKARG_RELEASE_HANDLE release=NULL;
            allocation=d->Adapter->Dxgk.DxgkCbAcquireHandleData(&data,&release);
            if(release){DXGKARGCB_RELEASEHANDLEDATA args={release,DXGK_HANDLE_ALLOCATION};d->Adapter->Dxgk.DxgkCbReleaseHandleData(args);}
        } else allocation=d->Adapter->Dxgk.DxgkCbGetHandleData(&data);
        if(!allocation)return STATUS_INVALID_HANDLE;
        p->pOpenAllocation[i].hDeviceSpecificAllocation=allocation;
    }
    return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY Close(HANDLE device,const DXGKARG_CLOSEALLOCATION *p) {
    UNREFERENCED_PARAMETER(device);UNREFERENCED_PARAMETER(p);return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY Describe(HANDLE adapter,DXGKARG_DESCRIBEALLOCATION *p) {
    A830_ALLOCATION *a=p->hAllocation;
    p->Width=a->Resource.Width;p->Height=a->Resource.Height;p->Format=a->Resource.Format;
    p->MultisampleMethod.NumSamples=1;p->MultisampleMethod.NumQualityLevels=0;
    p->RefreshRate.Numerator=A830RefreshRate(adapter);p->RefreshRate.Denominator=1;
    p->Rotation=a->Resource.Rotation?(D3DDDI_ROTATION)a->Resource.Rotation:D3DDDI_ROTATION_IDENTITY;
    p->PrivateDriverFormatAttribute=0;p->Flags.Value=0;
    return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY Fence(HANDLE adapter,DXGKARG_QUERYCURRENTFENCE *p) {
    A830_ADAPTER *a=adapter;if(p->NodeOrdinal>=A830_NODE_COUNT || p->EngineOrdinal)return STATUS_INVALID_PARAMETER;
    p->CurrentFence=a->Completed[p->NodeOrdinal];return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY Preempt(HANDLE adapter,const DXGKARG_PREEMPTCOMMAND *p) {
    A830_ADAPTER *a=adapter;if(p->NodeOrdinal>=A830_NODE_COUNT || p->EngineOrdinal)return STATUS_INVALID_PARAMETER;
    a->Preemption[p->NodeOrdinal]=p->PreemptionFenceId;InterlockedOr(&a->PreemptPending,1L<<p->NodeOrdinal);KeSetEvent(&a->Wake,IO_NO_INCREMENT,FALSE);return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY Metadata(HANDLE adapter,UINT node,DXGKARG_GETNODEMETADATA *p) {
    UNREFERENCED_PARAMETER(adapter);if(node>=A830_NODE_COUNT)return STATUS_INVALID_PARAMETER;
    RtlZeroMemory(p,sizeof(*p));p->EngineType=DXGK_ENGINE_TYPE_3D;
    p->GpuMmuSupported=node==1;
    return RtlStringCchCopyW(p->FriendlyName,RTL_NUMBER_OF(p->FriendlyName),L"Qualcomm Adreno 830");
}
static NTSTATUS ResetToFence(A830_ADAPTER *a,ULONG aborted[A830_NODE_COUNT]) {
    ULONG boundary[A830_NODE_COUNT];A830FreezeFences(a,boundary);StopWorker(a);
    NTSTATUS status;
    if(a->BridgeAttached)status=A830BridgeReset();
    else {GpuStop(&a->Hardware);status=GpuStart(&a->Hardware);}
    if(NT_SUCCESS(status))status=A830Map(a,&a->Memory.Segment,A830_SEGMENT_ADDRESS);
    if(NT_SUCCESS(status))status=A830Map(a,&a->Memory.Commands,A830_COMMAND_ADDRESS);
    if(NT_SUCCESS(status))status=A830SharedRestore(a);
#ifndef DADA_RENDER_ONLY
    if(NT_SUCCESS(status))status=QcomGpuScanoutAfterReset(a);
#endif
    if(NT_SUCCESS(status)) {
        /* All WDDM work up to this snapshot has now been quiesced/aborted.
           Do not use Hardware.Submitted: scanout copies have private fences. */
        for(ULONG node=0;node<A830_NODE_COUNT;node++)a->Completed[node]=aborted[node]=boundary[node];
    }
    InterlockedExchange(&a->Failed,NT_SUCCESS(status)?0:status);InterlockedExchange(&a->PreemptPending,0);
    return status;
}
static NTSTATUS APIENTRY Reset(HANDLE adapter) {
    ULONG aborted[A830_NODE_COUNT]={0};return ResetToFence(adapter,aborted);
}
static NTSTATUS APIENTRY Restart(HANDLE adapter) {
    A830_ADAPTER *a=adapter;if(a->Failed)return (NTSTATUS)a->Failed;
    return StartWorker(a);
}
static NTSTATUS APIENTRY EngineGroup(HANDLE adapter,DXGKARG_QUERYDEPENDENTENGINEGROUP *p) {
    UNREFERENCED_PARAMETER(adapter);if(p->NodeOrdinal>=A830_NODE_COUNT || p->EngineOrdinal)return STATUS_INVALID_PARAMETER;
    p->DependentNodeOrdinalMask=(1u<<A830_NODE_COUNT)-1;return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY EngineStatus(HANDLE adapter,DXGKARG_QUERYENGINESTATUS *p) {
    A830_ADAPTER *a=adapter;if(p->NodeOrdinal>=A830_NODE_COUNT || p->EngineOrdinal)return STATUS_INVALID_PARAMETER;
    p->EngineStatus.Value=0;p->EngineStatus.Responsive=!a->Failed;return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY ResetEngine(HANDLE adapter,DXGKARG_RESETENGINE *p) {
    A830_ADAPTER *a=adapter;if(p->NodeOrdinal>=A830_NODE_COUNT || p->EngineOrdinal)return STATUS_INVALID_PARAMETER;
    ULONG aborted[A830_NODE_COUNT]={0};NTSTATUS status=ResetToFence(a,aborted);
    if(NT_SUCCESS(status))p->LastAbortedFenceId=aborted[p->NodeOrdinal];
    return NT_SUCCESS(status)?Restart(a):status;
}
DRIVER_INITIALIZE DriverEntry;
NTSTATUS DriverEntry(PDRIVER_OBJECT object,PUNICODE_STRING path) {

    /* ARM64 dxgkrnl 26100.9457 copies 0x4d0 bytes for WDDM 2.6 and up to 0x578
       bytes for WDDM 2.9 (0xe003). Pad well beyond the kernel copy window. */
    union {
        DRIVER_INITIALIZATION_DATA Fields;
        UCHAR Storage[0x680];
    } registration;
#ifdef DADA_UNIFIED_GPU
    C_ASSERT(DXGKDDI_INTERFACE_VERSION == 0xe003);
#else
    C_ASSERT(DXGKDDI_INTERFACE_VERSION == 0xb004);
#endif
    C_ASSERT(sizeof(registration) >= 0x680);
    RtlZeroMemory(&registration, sizeof(registration));
    PDRIVER_INITIALIZATION_DATA d = &registration.Fields;
    d->Version=DXGKDDI_INTERFACE_VERSION;
    d->DxgkDdiAddDevice=Add;d->DxgkDdiStartDevice=Start;d->DxgkDdiStopDevice=A830AdapterStop;d->DxgkDdiRemoveDevice=Remove;
    d->DxgkDdiInterruptRoutine=Interrupt;d->DxgkDdiDpcRoutine=Dpc;d->DxgkDdiDispatchIoRequest=Dispatch;
    d->DxgkDdiQueryChildRelations=Children;d->DxgkDdiQueryChildStatus=ChildStatus;d->DxgkDdiQueryDeviceDescriptor=Descriptor;
#ifndef DADA_RENDER_ONLY
    d->DxgkDdiUpdateMonitorLinkInfo=MonitorLink;
#endif
    d->DxgkDdiSetPowerState=Power;d->DxgkDdiResetDevice=ResetDevice;d->DxgkDdiUnload=Unload;
#ifndef DADA_RENDER_ONLY
    d->DxgkDdiQueryInterface=Interface;
#endif
    d->DxgkDdiCollectDbgInfo=Collect;
    d->DxgkDdiStopCapture=StopCapture;d->DxgkDdiSetStablePowerState=StablePower;
    d->DxgkDdiCalibrateGpuClock=Calibrate;
    d->DxgkDdiPresent=Present;d->DxgkDdiControlInterrupt=ControlInterrupt;
    d->DxgkDdiCancelCommand=Cancel;
    d->DxgkDdiQueryAdapterInfo=A830Query;d->DxgkDdiCreateDevice=CreateDevice;d->DxgkDdiDestroyDevice=DestroyDevice;
    d->DxgkDdiCreateAllocation=A830CreateAllocation;d->DxgkDdiDestroyAllocation=A830DestroyAllocation;
    d->DxgkDdiOpenAllocation=Open;d->DxgkDdiCloseAllocation=Close;d->DxgkDdiDescribeAllocation=Describe;
    d->DxgkDdiGetStandardAllocationDriverData=A830StandardAllocation;
    d->DxgkDdiCreateContext=CreateContext;d->DxgkDdiDestroyContext=DestroyContext;
    d->DxgkDdiCreateProcess=CreateProcess;d->DxgkDdiDestroyProcess=DestroyProcess;
    d->DxgkDdiGetRootPageTableSize=RootSize;d->DxgkDdiSetRootPageTable=SetRoot;
    d->DxgkDdiSubmitCommandVirtual=A830SubmitVirtual;
    d->DxgkDdiRender=A830Render;d->DxgkDdiRenderKm=A830Render;d->DxgkDdiPatch=A830Patch;d->DxgkDdiSubmitCommand=A830Submit;
    d->DxgkDdiEscape=A830Escape;
    d->DxgkDdiBuildPagingBuffer=A830Paging;d->DxgkDdiPreemptCommand=Preempt;d->DxgkDdiQueryCurrentFence=Fence;
    d->DxgkDdiGetNodeMetadata=Metadata;d->DxgkDdiResetFromTimeout=Reset;d->DxgkDdiRestartFromTimeout=Restart;
    d->DxgkDdiQueryDependentEngineGroup=EngineGroup;d->DxgkDdiQueryEngineStatus=EngineStatus;d->DxgkDdiResetEngine=ResetEngine;
#ifndef DADA_RENDER_ONLY
    A830DisplayDdi(d);
#endif

#if defined(DADA_RENDER_ONLY) || defined(DADA_UNIFIED_GPU)
    DadaGpuDriverObject = object;
    DadaRenderOpenTrace(object);
    DadaRenderRecord(DadaRenderEntry, STATUS_PENDING);
#endif
    NTSTATUS status=DxgkInitialize(object,path,d);
#if defined(DADA_RENDER_ONLY) || defined(DADA_UNIFIED_GPU)
    DadaRenderRecord(DadaRenderDxgkRegistration, status);
#endif
    if (NT_SUCCESS(status)) {
        status = A830BridgeInitialize(object);
#if defined(DADA_RENDER_ONLY) || defined(DADA_UNIFIED_GPU)
        DadaRenderRecord(DadaRenderBridgeRegistration, status);
#endif
    }
#if defined(DADA_RENDER_ONLY) || defined(DADA_UNIFIED_GPU)
    DadaRenderRecord(DadaRenderInitialize, status);
    if (!NT_SUCCESS(status)) DadaRenderCloseTrace();
#endif
    return status;
}

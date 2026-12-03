#include "qcdx_adapter.h"
#include "../regs.h"
#include "../../platform/lock.h"
#include "../../dada-accelerators/gpu-render.h"

static CHAR QcdxDriverRegPathAnsi[260];
static WCHAR QcdxDriverRegPathWide[260];

static VOID QcdxCaptureRegistryPath(PUNICODE_STRING path) {
    if (!path || !path->Buffer || !path->Length) return;
    ULONG wchars = min((ULONG)(path->Length / sizeof(WCHAR)), (ULONG)(RTL_NUMBER_OF(QcdxDriverRegPathWide) - 1));
    RtlCopyMemory(QcdxDriverRegPathWide, path->Buffer, wchars * sizeof(WCHAR));
    QcdxDriverRegPathWide[wchars] = L'\0';
    UNICODE_STRING prefix;
    RtlInitUnicodeString(&prefix, L"\\REGISTRY\\MACHINE\\");
    UNICODE_STRING stripped = *path;
    if (RtlPrefixUnicodeString(&prefix, path, TRUE)) {
        stripped.Buffer = (PWCH)((PUCHAR)path->Buffer + prefix.Length);
        stripped.Length = path->Length - prefix.Length;
        stripped.MaximumLength = path->MaximumLength - prefix.Length;
    }
    ANSI_STRING ansi = {0};
    ansi.Buffer = QcdxDriverRegPathAnsi;
    ansi.MaximumLength = sizeof(QcdxDriverRegPathAnsi);
    if (NT_SUCCESS(RtlUnicodeStringToAnsiString(&ansi, &stripped, FALSE))) {
        ULONG term = min((ULONG)ansi.Length, (ULONG)(sizeof(QcdxDriverRegPathAnsi) - 1));
        QcdxDriverRegPathAnsi[term] = '\0';
    }
}

static BOOLEAN QcdxReadServiceDwordParam(PCWSTR valueName, PULONG outValue) {
    if (!QcdxDriverRegPathWide[0] || !valueName || !outValue) return FALSE;
    WCHAR paramPath[300];
    if (!NT_SUCCESS(RtlStringCchCopyW(paramPath, RTL_NUMBER_OF(paramPath), QcdxDriverRegPathWide)) ||
        !NT_SUCCESS(RtlStringCchCatW(paramPath, RTL_NUMBER_OF(paramPath), L"\\Parameters"))) {
        return FALSE;
    }
    UNICODE_STRING keyPath;
    RtlInitUnicodeString(&keyPath, paramPath);
    OBJECT_ATTRIBUTES attr;
    InitializeObjectAttributes(&attr, &keyPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    HANDLE key = NULL;
    if (!NT_SUCCESS(ZwOpenKey(&key, KEY_READ, &attr))) return FALSE;

    UNICODE_STRING name;
    RtlInitUnicodeString(&name, valueName);
    union {
        KEY_VALUE_PARTIAL_INFORMATION info;
        UCHAR bytes[FIELD_OFFSET(KEY_VALUE_PARTIAL_INFORMATION, Data) + sizeof(ULONG)];
    } val;
    ULONG resultLength = 0;
    BOOLEAN ok = FALSE;
    if (NT_SUCCESS(ZwQueryValueKey(key, &name, KeyValuePartialInformation, &val, sizeof(val), &resultLength)) &&
        val.info.Type == REG_DWORD && val.info.DataLength == sizeof(ULONG)) {
        RtlCopyMemory(outValue, val.info.Data, sizeof(ULONG));
        ok = TRUE;
    }
    ZwClose(key);
    return ok;
}

static BOOLEAN Barrier(PVOID context) {
    UNREFERENCED_PARAMETER(context);
    return TRUE;
}

static VOID Synchronize(PVOID context) {
    QCDX_ADAPTER *a = context;
    BOOLEAN result = FALSE;
    NTSTATUS status = a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, Barrier, a, 0, &result);
    if (!NT_SUCCESS(status)) InterlockedExchange(&a->Failed, status);
}

static VOID WakeDpcRoutine(PKDPC dpc, PVOID context, PVOID first, PVOID second) {
    UNREFERENCED_PARAMETER(dpc);
    UNREFERENCED_PARAMETER(first);
    UNREFERENCED_PARAMETER(second);
    QCDX_ADAPTER *a = context;
    KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
}

static VOID RegisterHardwareInfo(PDEVICE_OBJECT device) {
    HANDLE key = NULL;
    if (!NT_SUCCESS(IoOpenDeviceRegistryKey(device, PLUGPLAY_REGKEY_DRIVER, KEY_SET_VALUE, &key))) return;
    static const struct {
        PCWSTR Name;
        PCWSTR Value;
    } strings[] = {
        {L"HardwareInformation.AdapterString", L"Qualcomm Adreno 830"},
        {L"HardwareInformation.ChipType", L"Qualcomm Adreno 830"},
        {L"HardwareInformation.DacType", L"Internal"},
        {L"HardwareInformation.BiosString", L"UEFI"}
    };
    UNICODE_STRING name, value;
    for (ULONG i = 0; i < RTL_NUMBER_OF(strings); i++) {
        RtlInitUnicodeString(&name, strings[i].Name);
        RtlInitUnicodeString(&value, strings[i].Value);
        ZwSetValueKey(key, &name, 0, REG_SZ, value.Buffer, value.Length + sizeof(WCHAR));
    }
    ULONG bytes = A830_SEGMENT_BYTES;
    ULONGLONG wideBytes = bytes;
    RtlInitUnicodeString(&name, L"HardwareInformation.MemorySize");
    ZwSetValueKey(key, &name, 0, REG_DWORD, &bytes, sizeof(bytes));
    RtlInitUnicodeString(&name, L"HardwareInformation.qwMemorySize");
    ZwSetValueKey(key, &name, 0, REG_QWORD, &wideBytes, sizeof(wideBytes));
    ZwClose(key);
}

static NTSTATUS AddDevice(PDEVICE_OBJECT device, PVOID *context) {
    DadaRenderRecord(DadaRenderAddDevice, STATUS_PENDING);
    QCDX_ADAPTER *a = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*a), QCDX_TAG);
    if (!a) return STATUS_INSUFFICIENT_RESOURCES;

    RegisterHardwareInfo(device);

    GpuInitialize(&a->Hardware, Synchronize, a);
    KeInitializeSpinLock(&a->QueueLock);
    KeInitializeSpinLock(&a->ContextLock);
    KeInitializeEvent(&a->Wake, SynchronizationEvent, FALSE);
    InitializeListHead(&a->Pending);
    InitializeListHead(&a->Free);
    InitializeListHead(&a->Inflight);
    InitializeListHead(&a->Contexts);
    KeInitializeDpc(&a->WakeDpc, WakeDpcRoutine, a);
    ExInitializeRundownProtection(&a->ScanoutAccess);
    for (ULONG i = 0; i < QCDX_QUEUE_DEPTH; i++) {
        InsertTailList(&a->Free, &a->Jobs[i].Entry);
    }

    LARGE_INTEGER freq = {0};
    (VOID)KeQueryPerformanceCounter(&freq);
    a->QpcFreqKhz = freq.QuadPart > 0 ? (ULONGLONG)freq.QuadPart / 1000ULL : 19200ULL;
    a->AlwaysOnKhz = 19200ULL;

    if (QcdxDriverRegPathAnsi[0]) {
        RtlStringCchCopyA(a->RegistryPathAnsi, RTL_NUMBER_OF(a->RegistryPathAnsi), QcdxDriverRegPathAnsi);
    }
    ULONG revOverride = 0;
    if (QcdxReadServiceDwordParam(L"ChipRevIdOverride", &revOverride) && revOverride) {
        a->ChipRevIdOverride = revOverride;
    }
    ULONG enableDisplay = 1;
    (VOID)QcdxReadServiceDwordParam(L"EnableUnifiedDisplay", &enableDisplay);
    a->EnableUnifiedDisplay = (enableDisplay != 0);

    *context = a;
    DadaRenderRecord(DadaRenderAddComplete, STATUS_SUCCESS);
    return STATUS_SUCCESS;
}

static VOID StopWorker(QCDX_ADAPTER *a) {
    InterlockedIncrement(&a->Generation);
    InterlockedExchange(&a->Failed, STATUS_DEVICE_NOT_READY);
    InterlockedExchange(&a->Stopping, 1);

    KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
    if (a->Thread) {
        ZwWaitForSingleObject(a->Thread, FALSE, NULL);
        ZwClose(a->Thread);
        a->Thread = NULL;
    }
    if (a->Hardware.Online) GpuStop(&a->Hardware);

    QcdxRetire(a);
    a->IrqRead = a->IrqWrite;
    PLIST_ENTRY entry;
    while ((entry = ExInterlockedRemoveHeadList(&a->Pending, &a->QueueLock))) {
        QCDX_JOB *job = CONTAINING_RECORD(entry, QCDX_JOB, Entry);
        QcdxFinishJob(job, TRUE);
        QcdxRecycleJob(a, job);
    }
}

static NTSTATUS StartWorker(QCDX_ADAPTER *a) {
    OBJECT_ATTRIBUTES attributes;
    InitializeObjectAttributes(&attributes, NULL, OBJ_KERNEL_HANDLE, NULL, NULL);
    InterlockedExchange(&a->Stopping, 0);
    return PsCreateSystemThread(&a->Thread, SYNCHRONIZE, &attributes, NULL, NULL, QcdxWorker, a);
}

NTSTATUS QcdxStopDeviceInternal(QCDX_ADAPTER *a) {
    if (!a) return STATUS_SUCCESS;
    StopWorker(a);
    GpuStop(&a->Hardware);
    QcdxDisplayStop(a);
    QcdxMemoryStop(a);
    GpuUnbind(&a->Hardware);
    a->GpuRegisters.QuadPart = 0;
    return STATUS_SUCCESS;
}

static NTSTATUS StopDevice(PVOID context) {
    return QcdxStopDeviceInternal((QCDX_ADAPTER *)context);
}

static NTSTATUS StartDevice(PVOID context, PDXGK_START_INFO start, PDXGKRNL_INTERFACE dxgk,
                            PULONG sources, PULONG children) {
    UNREFERENCED_PARAMETER(start);
    QCDX_ADAPTER *a = context;
    a->Dxgk = *dxgk;
    *sources = 0;
    *children = 0;
    InterlockedExchange(&a->Failed, 0);

    DadaRenderRecord(DadaRenderStartDevice, STATUS_PENDING);

    DXGK_DEVICE_INFO info = {0};
    NTSTATUS status = dxgk->DxgkCbGetDeviceInformation(dxgk->DeviceHandle, &info);
    DadaRenderRecord(DadaRenderDeviceInfo, status);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    if (!info.TranslatedResourceList) {
        DadaRenderRecord(DadaRenderResources, STATUS_DEVICE_CONFIGURATION_ERROR);
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    PHYSICAL_ADDRESS registers = {0};
    ULONG length = 0;
    PHYSICAL_ADDRESS gopBase = {0};
    ULONG gopLength = 0;
    for (ULONG list = 0; list < info.TranslatedResourceList->Count; list++) {
        PCM_PARTIAL_RESOURCE_LIST resources = &info.TranslatedResourceList->List[list].PartialResourceList;
        for (ULONG i = 0; i < resources->Count; i++) {
            PCM_PARTIAL_RESOURCE_DESCRIPTOR r = resources->PartialDescriptors + i;
            if (r->Type == CmResourceTypeMemory && r->u.Memory.Start.QuadPart == 0x03D00000) {
                registers = r->u.Memory.Start;
                length = r->u.Memory.Length;
            } else if (r->Type == CmResourceTypeMemory &&
                       r->u.Memory.Start.QuadPart == 0xFC800000 &&
                       r->u.Memory.Length >= 0x01000000) {
                gopBase = r->u.Memory.Start;
                gopLength = r->u.Memory.Length;
            }
        }
    }

    if (a->EnableUnifiedDisplay) {
        NTSTATUS dispStatus = QcdxDisplayStart(a, gopBase, gopLength);
        if (!NT_SUCCESS(dispStatus)) return dispStatus;
        if (a->DisplayActive) {
            *sources = 1;
            *children = 1;
        }
    }

    status = (registers.QuadPart == 0x03D00000 && length == GPU_WINDOW)
             ? STATUS_SUCCESS : STATUS_DEVICE_CONFIGURATION_ERROR;
    DadaRenderRecord(DadaRenderResources, status);
    if (!NT_SUCCESS(status)) {
        QcdxDisplayStop(a);
        return status;
    }

    status = DadaRenderAuthenticate();
    if (!NT_SUCCESS(status)) {
        QcdxDisplayStop(a);
        return status;
    }

    DadaRenderRecord(DadaRenderBind, STATUS_PENDING);
    a->GpuRegisters = registers;
    a->GpuRegisterSize = length;

    PLATFORM_LOCK_GUARD gpuBootGuard = {0};
    (VOID)PlatformGpuMpssBootLockAcquire(&gpuBootGuard);

    status = GpuBind(&a->Hardware, registers, length);
    if (NT_SUCCESS(status)) status = GpuStart(&a->Hardware);

    if (NT_SUCCESS(status)) DadaRenderRecord(DadaRenderMemory, STATUS_PENDING);
    if (NT_SUCCESS(status)) status = QcdxMemoryStart(a);

    if (NT_SUCCESS(status)) DadaRenderRecord(DadaRenderWorker, STATUS_PENDING);
    if (NT_SUCCESS(status)) status = StartWorker(a);

    PlatformLockRelease(&gpuBootGuard);

    DadaRenderRecord(DadaRenderReady, status);
    QcdxTraceRecord(a, QCT_TRACE_START_DEVICE,
                    a->ChipRevIdOverride ? a->ChipRevIdOverride : QCT_REVID_ADRENO_830_R1,
                    (uint32_t)a->Hardware.Online, a->Hardware.PerfCount, status);
    if (!NT_SUCCESS(status)) StopDevice(a);
    return status;
}

static NTSTATUS RemoveDevice(PVOID context) {
    QCDX_ADAPTER *a = context;
    KeRemoveQueueDpc(&a->WakeDpc);
    KeFlushQueuedDpcs();
    ExFreePoolWithTag(a, QCDX_TAG);
    return STATUS_SUCCESS;
}

static BOOLEAN InterruptRoutine(PVOID context, ULONG message) {
    UNREFERENCED_PARAMETER(message);
    QCDX_ADAPTER *a = context;
    BOOLEAN handled = FALSE;

    for (ULONG i = 0; i < 4 + RTL_NUMBER_OF(a->Hardware.Vm); i++) {
        if (GpuInterrupt(&a->Hardware, i)) handled = TRUE;
    }
    if (handled && a->Hardware.Fault && !InterlockedCompareExchange(&a->Failed, (LONG)a->Hardware.Fault, 0)) {
        InterlockedIncrement(&a->TraceFaultCount);
        QcdxTraceRecord(a, QCT_TRACE_GPU_FAULT, (uint32_t)a->Hardware.Fault, 0u, 0u, (NTSTATUS)a->Hardware.Fault);
        KeMemoryBarrier();
        if (a->IrqRead != a->IrqWrite) {
            ULONG slot = a->IrqRead % RTL_NUMBER_OF(a->IrqRecords);
            InterlockedExchange64(&a->FaultFence,
                                  ((LONG64)a->IrqRecords[slot].Node << 32) | a->IrqRecords[slot].Fence);
        }
    }
    if (handled) {
        QcdxInterruptComplete(a);
        a->Dxgk.DxgkCbQueueDpc(a->Dxgk.DeviceHandle);
    }
    return handled;
}

static VOID DpcRoutine(PVOID context) {
    QCDX_ADAPTER *a = context;
    GpuDpc(&a->Hardware);
    KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
    if (InterlockedExchange(&a->SchedulerDpcPending, 0)) {
        a->Dxgk.DxgkCbNotifyDpc(a->Dxgk.DeviceHandle);
    }
}

static NTSTATUS DispatchIoRequest(PVOID context, ULONG source, PVIDEO_REQUEST_PACKET packet) {
    UNREFERENCED_PARAMETER(context);
    UNREFERENCED_PARAMETER(source);
    if (packet && packet->StatusBlock) packet->StatusBlock->Status = 1;
    return STATUS_NOT_SUPPORTED;
}

static NTSTATUS QueryChildRelations(PVOID context, PDXGK_CHILD_DESCRIPTOR descriptors, ULONG bytes) {
    return QcdxDisplayChildRelations((QCDX_ADAPTER *)context, descriptors, bytes);
}

static NTSTATUS QueryChildStatus(PVOID context, PDXGK_CHILD_STATUS status, BOOLEAN nonDestructive) {
    UNREFERENCED_PARAMETER(nonDestructive);
    return QcdxDisplayChildStatus((QCDX_ADAPTER *)context, status);
}

static NTSTATUS QueryDeviceDescriptor(PVOID context, ULONG child, PDXGK_DEVICE_DESCRIPTOR descriptor) {
    return QcdxDisplayDeviceDescriptor((QCDX_ADAPTER *)context, child, descriptor);
}

static NTSTATUS ResetToFence(QCDX_ADAPTER *a, ULONG aborted[QCDX_NODE_COUNT]) {
    ULONG boundary[QCDX_NODE_COUNT];
    QcdxFreezeFences(a, boundary);
    StopWorker(a);

    GpuStop(&a->Hardware);
    NTSTATUS status = GpuStart(&a->Hardware);
    if (NT_SUCCESS(status)) status = GpuMap(&a->Hardware, 0, &a->Memory.Segment, QCDX_SEGMENT_ADDRESS);
    if (NT_SUCCESS(status)) status = GpuMap(&a->Hardware, 0, &a->Memory.Commands, QCDX_COMMAND_ADDRESS);
    if (NT_SUCCESS(status)) {
        for (ULONG node = 0; node < QCDX_NODE_COUNT; node++) {
            a->Completed[node] = aborted[node] = boundary[node];
        }
    }
    InterlockedExchange(&a->Failed, NT_SUCCESS(status) ? 0 : status);
    InterlockedExchange(&a->PreemptPending, 0);
    return status;
}

static NTSTATUS SetPowerState(PVOID context, ULONG uid, DEVICE_POWER_STATE state, POWER_ACTION action) {
    if (action == PowerActionShutdown || action == PowerActionShutdownReset || action == PowerActionShutdownOff) {
        return STATUS_SUCCESS;
    }
    if (state < PowerDeviceD0 || state > PowerDeviceD3) return STATUS_INVALID_PARAMETER;
    QCDX_ADAPTER *a = context;
    if (a && a->DisplayActive && uid == 0) {
        a->Visible = (state == PowerDeviceD0);
        return STATUS_SUCCESS;
    }
    if (uid != DISPLAY_ADAPTER_HW_ID) return STATUS_NOT_SUPPORTED;
    if (!a->GpuRegisters.QuadPart) return STATUS_SUCCESS;
    if (state != PowerDeviceD0) {
        if (a->Thread) StopWorker(a);
        return STATUS_SUCCESS;
    }
    if (a->Thread) return STATUS_SUCCESS;
    ULONG aborted[QCDX_NODE_COUNT];
    NTSTATUS status = ResetToFence(a, aborted);
    return NT_SUCCESS(status) ? StartWorker(a) : status;
}

static VOID ResetDevice(PVOID context) {
    QCDX_ADAPTER *a = context;
    InterlockedExchange(&a->Failed, STATUS_DEVICE_HARDWARE_ERROR);
    if (a->Hardware.Powered && a->Hardware.Stage >= 6) {
        Gw(&a->Hardware, REG_A8XX_CP_SQE_CNTL, 3);
        Gw(&a->Hardware, REG_A8XX_RBBM_INT_0_MASK, 0);
    }
}

static VOID UnloadDriver(VOID) {
    DadaRenderCloseTrace();
}

static NTSTATUS QueryInterface(PVOID context, PQUERY_INTERFACE query) {
    UNREFERENCED_PARAMETER(context);
    UNREFERENCED_PARAMETER(query);
    return STATUS_NOT_SUPPORTED;
}

static NTSTATUS APIENTRY CollectDbgInfo(HANDLE adapter, const DXGKARG_COLLECTDBGINFO *p) {
    UNREFERENCED_PARAMETER(adapter);
    UNREFERENCED_PARAMETER(p);
    return STATUS_NOT_SUPPORTED;
}

static NTSTATUS APIENTRY StopCapture(HANDLE adapter, const DXGKARG_STOPCAPTURE *p) {
    UNREFERENCED_PARAMETER(adapter);
    UNREFERENCED_PARAMETER(p);
    return STATUS_SUCCESS;
}

static VOID APIENTRY SetStablePowerState(HANDLE adapter, const DXGKARG_SETSTABLEPOWERSTATE *p) {
    UNREFERENCED_PARAMETER(adapter);
    UNREFERENCED_PARAMETER(p);
}

static NTSTATUS APIENTRY CalibrateGpuClock(HANDLE adapter, UINT32 node, UINT32 engine,
                                           DXGKARG_CALIBRATEGPUCLOCK *p) {
    QCDX_ADAPTER *a = adapter;
    if (node >= QCDX_NODE_COUNT || engine || !p) return STATUS_INVALID_PARAMETER;
    LARGE_INTEGER freq = {0};
    LARGE_INTEGER before = KeQueryPerformanceCounter(&freq);
    ULONGLONG counter = 0;
    NTSTATUS status = GpuTimestamp(&a->Hardware, &counter);
    LARGE_INTEGER after = KeQueryPerformanceCounter(NULL);
    ULONGLONG cpu = (ULONGLONG)before.QuadPart + ((ULONGLONG)(after.QuadPart - before.QuadPart) / 2ULL);
    if (!NT_SUCCESS(status)) {
        ULONGLONG f = (ULONGLONG)freq.QuadPart;
        counter = (!f || f == 19200000ULL) ? cpu : (cpu / f) * 19200000ULL + ((cpu % f) * 19200000ULL) / f;
    }
    RtlZeroMemory(p, sizeof(*p));
    p->GpuFrequency = 19200000ULL;
    p->GpuClockCounter = counter;
    p->CpuClockCounter = cpu;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY CancelCommand(HANDLE adapter, const DXGKARG_CANCELCOMMAND *p) {
    UNREFERENCED_PARAMETER(adapter);
    UNREFERENCED_PARAMETER(p);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY CreateDevice(HANDLE adapter, DXGKARG_CREATEDEVICE *p) {
    QCDX_DEVICE *d = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*d), QCDX_TAG);
    if (!d) return STATUS_INSUFFICIENT_RESOURCES;
    d->Adapter = adapter;
    d->Process = p->hKmdProcess;
    p->hDevice = d;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY DestroyDevice(HANDLE device) {
    ExFreePoolWithTag(device, QCDX_TAG);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY CreateProcess(HANDLE adapter, DXGKARG_CREATEPROCESS *p) {
    QCDX_ADAPTER *a = adapter;
    if (p->Flags.VirtualMachineProcess || p->Flags.VirtualMachineWorkerProcess) return STATUS_NOT_SUPPORTED;

    QCDX_PROCESS *process = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*process), QCDX_TAG);
    if (!process) return STATUS_INSUFFICIENT_RESOURCES;

    process->Owner = PsGetCurrentProcess();
    ObReferenceObject(process->Owner);
    KeInitializeMutex(&process->Lock, 0);
    process->System = (p->Flags.SystemProcess != 0);

    if (!process->System && a->Dxgk.DxgkCbReserveGpuVirtualAddressRange) {
        DXGKARGCB_RESERVEGPUVIRTUALADDRESSRANGE range = {0};
        range.hDxgkProcess = p->hDxgkProcess;
        range.BaseAddress = QCDX_MINIPORT_RESERVED_ADDR_BASE;
        range.SizeInBytes = QCDX_MINIPORT_RESERVED_ADDR_SIZE;
        range.Alignment = 0x200000ULL;
        NTSTATUS status = a->Dxgk.DxgkCbReserveGpuVirtualAddressRange(a->Dxgk.DeviceHandle, &range);
        process->Reserved = NT_SUCCESS(status) && range.StartVirtualAddress == range.BaseAddress;
    }

    p->hKmdProcess = process;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY DestroyProcess(HANDLE adapter, HANDLE handle) {
    UNREFERENCED_PARAMETER(adapter);
    QCDX_PROCESS *process = handle;
    if (process) {
        ObDereferenceObject(process->Owner);
        ExFreePoolWithTag(process, QCDX_TAG);
    }
    return STATUS_SUCCESS;
}

static SIZE_T APIENTRY GetRootPageTableSize(HANDLE adapter, DXGKARG_GETROOTPAGETABLESIZE *p) {
    UNREFERENCED_PARAMETER(adapter);
    if (!p || p->PhysicalAdapterIndex || p->NumberOfPte > 512) return 0;
    p->NumberOfPte = 512;
    return PAGE_SIZE;
}

static VOID APIENTRY SetRootPageTable(HANDLE adapter, const DXGKARG_SETROOTPAGETABLE *p) {
    QCDX_ADAPTER *a = adapter;
    QCDX_CONTEXT *c = p ? p->hContext : NULL;
    NTSTATUS status = STATUS_INVALID_PARAMETER;
    ULONGLONG physical = 0;

    if (!c || c->Adapter != a) {
        status = STATUS_INVALID_HANDLE;
        goto fail;
    }
    if (p->NumEntries != 512) {
        status = STATUS_INVALID_BUFFER_SIZE;
        goto fail;
    }
    status = QcdxPhysicalAddress(a, p->Address.SegmentId, p->Address.SegmentOffset, &physical);
    if (!NT_SUCCESS(status)) goto fail;
    if (!physical || (physical & 4095ULL) || (physical >> 44)) {
        status = STATUS_INVALID_ADDRESS;
        goto fail;
    }
    if (c->System) {
        InterlockedExchange64((volatile LONG64 *)&a->PagingRoot, (LONG64)physical);
        return;
    }
    if (!c->Virtual || !c->AddressSpace) {
        status = STATUS_INVALID_DEVICE_STATE;
        goto fail;
    }

    QCDX_PROCESS *process = c->AddressSpace;
    KeWaitForSingleObject(&process->Lock, Executive, KernelMode, FALSE, NULL);
    status = QcdxCopyKernelMappings(a, physical);
    if (NT_SUCCESS(status)) InterlockedExchange64((volatile LONG64 *)&process->Root, (LONG64)physical);
    KeReleaseMutex(&process->Lock, FALSE);
    QcdxTraceRecord(a, QCT_TRACE_SET_ROOT_PT, (uint32_t)physical, (uint32_t)(physical >> 32), c->Node, status);
    if (NT_SUCCESS(status)) return;

fail:
    InterlockedExchange(&a->Failed, status);
    KeSetEvent(&a->Wake, 0, FALSE);
}

static NTSTATUS APIENTRY CreateContext(HANDLE device, DXGKARG_CREATECONTEXT *p) {
    QCDX_DEVICE *d = device;
    if (!d || !p || p->NodeOrdinal >= QCDX_NODE_COUNT || p->EngineAffinity > 1) {
        return STATUS_INVALID_PARAMETER;
    }
    if (p->Flags.VirtualAddressing && !p->Flags.SystemContext &&
        (!d->Process || (!d->Process->Reserved && !d->Process->System))) {
        return STATUS_NOT_SUPPORTED;
    }

    qct_create_context_privdata_t priv = {0};
    if (p->PrivateDriverDataSize) {
        if (p->PrivateDriverDataSize < QCT_CREATE_CONTEXT_PRIVDATA_SIZE || !p->pPrivateDriverData) {
            return STATUS_INVALID_PARAMETER;
        }
        __try {
            RtlCopyMemory(&priv, p->pPrivateDriverData, sizeof(priv));
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            return GetExceptionCode();
        }
    }

    QCDX_CONTEXT *c = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*c), QCDX_TAG);
    if (!c) return STATUS_INSUFFICIENT_RESOURCES;

    c->Adapter = d->Adapter;
    c->Process = PsGetCurrentProcess();
    c->AddressSpace = d->Process;
    c->Node = p->NodeOrdinal;
    c->Virtual = (p->Flags.VirtualAddressing != 0);
    c->System = (p->Flags.SystemContext != 0);
    c->UmdApiType = priv.umdApiType;
    c->EnginePrivate = priv.enginePrivate;
    c->Priority = priv.priority;

    ObReferenceObject(c->Process);
    ExInitializeRundownProtection(&c->Jobs);

    KIRQL old;
    KeAcquireSpinLock(&c->Adapter->ContextLock, &old);
    InsertTailList(&c->Adapter->Contexts, &c->Entry);
    KeReleaseSpinLock(&c->Adapter->ContextLock, old);

    ULONG dmaBufSize = priv.dmaBufferSize;
    if (dmaBufSize < PAGE_SIZE || dmaBufSize > 0x100000u) dmaBufSize = QCDX_DMA_BYTES;
    ULONG privSize = priv.dmaBufferPrivateDataSize;
    if (privSize < sizeof(QCDX_DMA)) privSize = sizeof(QCDX_DMA);
    else if (privSize > 0x4000u) privSize = 0x4000u;

    p->hContext = c;
    RtlZeroMemory(&p->ContextInfo, sizeof(p->ContextInfo));
    p->ContextInfo.DmaBufferSize = dmaBufSize;
    p->ContextInfo.DmaBufferPrivateDataSize = privSize;
    /*
     * VidMm (dxgmms2!VIDMM_DMA_POOL::AddDmaBufferToPool) requires a valid
     * Aperture segment in DmaBufferSegmentSet whenever DXGCONTEXT::Initialize
     * calls CreateDmaPool on a GpuMmuSupported=1 node — including win32kbase
     * SystemDevice (DeviceType==2) / SystemContext (ContextType==2) contexts
     * which still invoke CreateDmaPool even when VirtualAddressing=1.
     * Normal user-mode VirtualAddressing contexts skip CreateDmaPool entirely.
     * Segment 2 is our CacheCoherent Aperture segment.
     */
    p->ContextInfo.DmaBufferSegmentSet = 2u;
    p->ContextInfo.AllocationListSize = priv.allocationListSize ? min(priv.allocationListSize, 1024u) : 256u;
    p->ContextInfo.PatchLocationListSize = priv.patchLocationListSize ? min(priv.patchLocationListSize, 1024u) : 128u;
    p->ContextInfo.Caps.NoPatchingRequired = (c->Virtual || c->System) ? 1 : 0;
    InterlockedIncrement(&c->Adapter->TraceCtxCount);
    QcdxTraceRecord(c->Adapter, QCT_TRACE_CREATE_CTX, c->Node, c->UmdApiType,
                    (c->Virtual ? 1u : 0u) | (c->System ? 2u : 0u), STATUS_SUCCESS);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY DestroyContext(HANDLE context) {
    QCDX_CONTEXT *c = context;
    if (!c) return STATUS_INVALID_HANDLE;

    KIRQL old;
    KeAcquireSpinLock(&c->Adapter->ContextLock, &old);
    c->Closing = TRUE;
    RemoveEntryList(&c->Entry);
    KeReleaseSpinLock(&c->Adapter->ContextLock, old);

    ExWaitForRundownProtectionRelease(&c->Jobs);
    ObDereferenceObject(c->Process);
    ExFreePoolWithTag(c, QCDX_TAG);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY OpenAllocation(HANDLE device, const DXGKARG_OPENALLOCATION *p) {
    QCDX_DEVICE *d = device;
    if (!d || !p) return STATUS_INVALID_PARAMETER;
    for (ULONG i = 0; i < p->NumAllocations; i++) {
        DXGKARGCB_GETHANDLEDATA data = {0};
        data.hObject = p->pOpenAllocation[i].hAllocation;
        data.Type = DXGK_HANDLE_ALLOCATION;
        PVOID allocation = NULL;
        if (d->Adapter->Dxgk.DxgkCbAcquireHandleData && d->Adapter->Dxgk.DxgkCbReleaseHandleData) {
            DXGKARG_RELEASE_HANDLE release = NULL;
            allocation = d->Adapter->Dxgk.DxgkCbAcquireHandleData(&data, &release);
            if (release) {
                DXGKARGCB_RELEASEHANDLEDATA args = {release, DXGK_HANDLE_ALLOCATION};
                d->Adapter->Dxgk.DxgkCbReleaseHandleData(args);
            }
        } else if (d->Adapter->Dxgk.DxgkCbGetHandleData) {
            allocation = d->Adapter->Dxgk.DxgkCbGetHandleData(&data);
        }
        if (!allocation) return STATUS_INVALID_HANDLE;
        p->pOpenAllocation[i].hDeviceSpecificAllocation = allocation;

        /*
         * Match official qcdxkm8480.sys DxKmDdiOpenAllocation output writeback:
         * dxgkrnl copies pPrivateDriverData back to user-mode only on OpenAllocation
         * (Flags.Create == 1), where libgsluser reads +0x30 (AlignedSize) into
         * memdesc->size64 and +0xC8 (UniqueHandle) into memdesc->kmd_handle.
         */
        if (p->Flags.Create &&
            p->pOpenAllocation[i].pPrivateDriverData &&
            p->pOpenAllocation[i].PrivateDriverDataSize >= sizeof(qct_allocation_info_t)) {
            QCDX_ALLOCATION *alloc = (QCDX_ALLOCATION *)allocation;
            qct_allocation_info_t *out = (qct_allocation_info_t *)p->pOpenAllocation[i].pPrivateDriverData;
            out->reserved_020 = 0xFC000000ULL;
            RtlZeroMemory(out->reserved_0b8 + 8, sizeof(uint64_t));
            if ((out->cpuMemFlags & (QCT_CPUMEM_FLAG_SHAREABLE | QCT_CPUMEM_FLAG_SHARED_HANDLE)) == 0u) {
                out->sharedPrivateHandle = 0ULL;
                out->crcTransient_0d8 = 0ULL;
            }
            out->cpuMemFlags = alloc->OutCpuMemFlags;
            out->totalMultiChunkSize = alloc->AlignedSize;
            RtlCopyMemory(out->reserved_0b8, &alloc->TotalAlignedSize, sizeof(uint64_t));
            out->allocMetadata = alloc->UniqueHandle;
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY CloseAllocation(HANDLE device, const DXGKARG_CLOSEALLOCATION *p) {
    UNREFERENCED_PARAMETER(device);
    UNREFERENCED_PARAMETER(p);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY DescribeAllocation(HANDLE adapter, DXGKARG_DESCRIBEALLOCATION *p) {
    UNREFERENCED_PARAMETER(adapter);
    if (!p || !p->hAllocation) return STATUS_INVALID_PARAMETER;
    QCDX_ALLOCATION *alloc = p->hAllocation;
    p->Width = alloc->Info.primaryWidth ? alloc->Info.primaryWidth : 1u;
    p->Height = alloc->Info.primaryHeight ? alloc->Info.primaryHeight : 1u;
    p->Format = alloc->Info.format ? (D3DDDIFORMAT)alloc->Info.format : D3DDDIFMT_X8R8G8B8;
    p->MultisampleMethod.NumSamples = alloc->Info.sampleCount ? alloc->Info.sampleCount : 1u;
    p->MultisampleMethod.NumQualityLevels = 0;
    p->RefreshRate.Numerator = 60u;
    p->RefreshRate.Denominator = 1u;
    p->Rotation = D3DDDI_ROTATION_IDENTITY;
    p->PrivateDriverFormatAttribute = 0;
    p->Flags.Value = 0;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY QueryCurrentFence(HANDLE adapter, DXGKARG_QUERYCURRENTFENCE *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p || p->NodeOrdinal >= QCDX_NODE_COUNT || p->EngineOrdinal) return STATUS_INVALID_PARAMETER;
    p->CurrentFence = a->Completed[p->NodeOrdinal];
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY PreemptCommand(HANDLE adapter, const DXGKARG_PREEMPTCOMMAND *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p || p->NodeOrdinal >= QCDX_NODE_COUNT || p->EngineOrdinal) return STATUS_INVALID_PARAMETER;
    a->Preemption[p->NodeOrdinal] = p->PreemptionFenceId;
    InterlockedOr(&a->PreemptPending, 1L << p->NodeOrdinal);
    KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY GetNodeMetadata(HANDLE adapter, UINT node, DXGKARG_GETNODEMETADATA *p) {
    UNREFERENCED_PARAMETER(adapter);
    if (!p || node >= QCDX_NODE_COUNT) return STATUS_INVALID_PARAMETER;
    RtlZeroMemory(p, sizeof(*p));
    p->EngineType = (node == 0) ? DXGK_ENGINE_TYPE_3D : DXGK_ENGINE_TYPE_OTHER;
    p->GpuMmuSupported = 1;
    return RtlStringCchCopyW(p->FriendlyName, RTL_NUMBER_OF(p->FriendlyName),
                             (node == 0) ? L"Qualcomm Adreno 830" : L"Qualcomm Adreno 830 Paging");
}

static NTSTATUS APIENTRY ResetFromTimeout(HANDLE adapter) {
    ULONG aborted[QCDX_NODE_COUNT] = {0};
    return ResetToFence(adapter, aborted);
}

static NTSTATUS APIENTRY RestartFromTimeout(HANDLE adapter) {
    QCDX_ADAPTER *a = adapter;
    if (a->Failed) return (NTSTATUS)a->Failed;
    return StartWorker(a);
}

static NTSTATUS APIENTRY QueryDependentEngineGroup(HANDLE adapter, DXGKARG_QUERYDEPENDENTENGINEGROUP *p) {
    UNREFERENCED_PARAMETER(adapter);
    if (!p || p->NodeOrdinal >= QCDX_NODE_COUNT || p->EngineOrdinal) return STATUS_INVALID_PARAMETER;
    p->DependentNodeOrdinalMask = (1u << QCDX_NODE_COUNT) - 1u;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY QueryEngineStatus(HANDLE adapter, DXGKARG_QUERYENGINESTATUS *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p || p->NodeOrdinal >= QCDX_NODE_COUNT || p->EngineOrdinal) return STATUS_INVALID_PARAMETER;
    p->EngineStatus.Value = 0;
    p->EngineStatus.Responsive = !a->Failed;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY ResetEngine(HANDLE adapter, DXGKARG_RESETENGINE *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p || p->NodeOrdinal >= QCDX_NODE_COUNT || p->EngineOrdinal) return STATUS_INVALID_PARAMETER;
    ULONG aborted[QCDX_NODE_COUNT] = {0};
    NTSTATUS status = ResetToFence(a, aborted);
    if (NT_SUCCESS(status)) p->LastAbortedFenceId = aborted[p->NodeOrdinal];
    return NT_SUCCESS(status) ? RestartFromTimeout(a) : status;
}

DRIVER_INITIALIZE DriverEntry;
NTSTATUS DriverEntry(PDRIVER_OBJECT object, PUNICODE_STRING path) {
    union {
        DRIVER_INITIALIZATION_DATA Fields;
        UCHAR Storage[0x680];
    } registration;
    C_ASSERT(DXGKDDI_INTERFACE_VERSION == 0xE003);
    C_ASSERT(sizeof(registration) >= 0x680);

    RtlZeroMemory(&registration, sizeof(registration));
    PDRIVER_INITIALIZATION_DATA d = &registration.Fields;
    d->Version = DXGKDDI_INTERFACE_VERSION;
    d->DxgkDdiAddDevice = AddDevice;
    d->DxgkDdiStartDevice = StartDevice;
    d->DxgkDdiStopDevice = StopDevice;
    d->DxgkDdiRemoveDevice = RemoveDevice;
    d->DxgkDdiInterruptRoutine = InterruptRoutine;
    d->DxgkDdiDpcRoutine = DpcRoutine;
    d->DxgkDdiDispatchIoRequest = DispatchIoRequest;
    d->DxgkDdiQueryChildRelations = QueryChildRelations;
    d->DxgkDdiQueryChildStatus = QueryChildStatus;
    d->DxgkDdiQueryDeviceDescriptor = QueryDeviceDescriptor;
    d->DxgkDdiSetPowerState = SetPowerState;
    d->DxgkDdiResetDevice = ResetDevice;
    d->DxgkDdiUnload = UnloadDriver;
    d->DxgkDdiQueryInterface = QueryInterface;
    d->DxgkDdiCollectDbgInfo = CollectDbgInfo;
    d->DxgkDdiStopCapture = StopCapture;
    d->DxgkDdiSetStablePowerState = SetStablePowerState;
    d->DxgkDdiCalibrateGpuClock = CalibrateGpuClock;
    d->DxgkDdiPresent = QcdxPresent;
    d->DxgkDdiControlInterrupt = QcdxControlInterrupt;
    d->DxgkDdiCancelCommand = CancelCommand;
    d->DxgkDdiQueryAdapterInfo = QcdxQueryAdapterInfo;
    d->DxgkDdiCreateDevice = CreateDevice;
    d->DxgkDdiDestroyDevice = DestroyDevice;
    d->DxgkDdiCreateAllocation = QcdxCreateAllocation;
    d->DxgkDdiDestroyAllocation = QcdxDestroyAllocation;
    d->DxgkDdiOpenAllocation = OpenAllocation;
    d->DxgkDdiCloseAllocation = CloseAllocation;
    d->DxgkDdiDescribeAllocation = DescribeAllocation;
    d->DxgkDdiGetStandardAllocationDriverData = QcdxStandardAllocation;
    d->DxgkDdiCreateContext = CreateContext;
    d->DxgkDdiDestroyContext = DestroyContext;
    d->DxgkDdiCreateProcess = CreateProcess;
    d->DxgkDdiDestroyProcess = DestroyProcess;
    d->DxgkDdiGetRootPageTableSize = GetRootPageTableSize;
    d->DxgkDdiSetRootPageTable = SetRootPageTable;
    d->DxgkDdiSubmitCommandVirtual = QcdxSubmitCommandVirtual;
    d->DxgkDdiRender = QcdxRender;
    d->DxgkDdiRenderKm = QcdxRender;
    d->DxgkDdiPatch = QcdxPatch;
    d->DxgkDdiSubmitCommand = QcdxSubmitCommand;
    d->DxgkDdiEscape = QcdxEscape;
    d->DxgkDdiBuildPagingBuffer = QcdxBuildPagingBuffer;
    d->DxgkDdiPreemptCommand = PreemptCommand;
    d->DxgkDdiQueryCurrentFence = QueryCurrentFence;
    d->DxgkDdiGetNodeMetadata = GetNodeMetadata;
    d->DxgkDdiResetFromTimeout = ResetFromTimeout;
    d->DxgkDdiRestartFromTimeout = RestartFromTimeout;
    d->DxgkDdiQueryDependentEngineGroup = QueryDependentEngineGroup;
    d->DxgkDdiQueryEngineStatus = QueryEngineStatus;
    d->DxgkDdiResetEngine = ResetEngine;

    QcdxCaptureRegistryPath(path);
    ULONG enableDisplay = 1;
    (VOID)QcdxReadServiceDwordParam(L"EnableUnifiedDisplay", &enableDisplay);
    if (enableDisplay != 0) {
        QcdxDisplayRegisterDdi(d);
    }
    DadaGpuDriverObject = object;
    DadaRenderOpenTrace(object);
    DadaRenderRecord(DadaRenderEntry, STATUS_PENDING);

    NTSTATUS status = DxgkInitialize(object, path, d);
    DadaRenderRecord(DadaRenderDxgkRegistration, status);
    DadaRenderRecord(DadaRenderInitialize, status);
    if (!NT_SUCCESS(status)) DadaRenderCloseTrace();
    return status;
}

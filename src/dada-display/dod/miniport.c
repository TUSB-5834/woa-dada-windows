#include "adapter.h"
#include "../rates.h"
#include "contract.h"
#include "ltpo.h"

static ULONG Read(PUCHAR base, ULONG off) { return READ_REGISTER_ULONG((PULONG)(base + off)); }
static BOOLEAN ControlsEnabled;
static VOID DadaLtpoRecord(DADA_ADAPTER *a) {
    ULONGLONG snapshot[] = {a->LtpoEnabled, a->LtpoActive, a->TargetRefresh, a->Refresh,
        a->LtpoIdleHz, a->LtpoIdleDelayMs,
        (ULONG)InterlockedCompareExchange(&a->LtpoTransitions, 0, 0),
        (ULONG)InterlockedCompareExchange(&a->LtpoLastStatus, 0, 0)};
    DadaDisplayTraceData(L"LtpoSnapshot", snapshot, sizeof(snapshot));
}
static VOID LtpoWorker(PDEVICE_OBJECT device, PVOID context) {
    UNREFERENCED_PARAMETER(device);
    DADA_ADAPTER *a = context;
    KeWaitForSingleObject(&a->Lock, Executive, KernelMode, FALSE, NULL);
    if (a->Started && a->PanelOn && a->ControlsEnabled && a->LtpoEnabled &&
        !a->LtpoStopping && a->RefreshSynced) {
        ULONGLONG now = KeQueryInterruptTime();
        ULONGLONG last = (ULONGLONG)InterlockedCompareExchange64(&a->LastPresentTick, 0, 0);
        ULONG desired = DadaLtpoDesiredRate(a->TargetRefresh, a->LtpoIdleHz, now, last,
                                            a->LtpoIdleDelayMs, a->LtpoEnabled, a->PanelOn);
        if (desired && desired != a->Refresh) {
            NTSTATUS status = DadaPanelReady(a);
            ULONG completed = 0, irq = 0;
            if (NT_SUCCESS(status)) status = DadaPanelSetRateFast(desired, &completed, &irq);
            InterlockedExchange(&a->LtpoLastStatus, status);
            if (NT_SUCCESS(status)) {
                a->Refresh = desired;
                a->LtpoActive = desired != a->TargetRefresh;
                InterlockedIncrement(&a->LtpoTransitions);
            }
            DadaLtpoRecord(a);
        }
    }
    KeReleaseMutex(&a->Lock, FALSE);
    KIRQL oldIrql;
    KeAcquireSpinLock(&a->LtpoSpin, &oldIrql);
    a->LtpoWorkQueued = FALSE;
    KeSetEvent(&a->LtpoIdleEvent, IO_NO_INCREMENT, FALSE);
    KeReleaseSpinLock(&a->LtpoSpin, oldIrql);
}
static VOID DadaLtpoQueue(DADA_ADAPTER *a) {
    KIRQL oldIrql;
    KeAcquireSpinLock(&a->LtpoSpin, &oldIrql);
    BOOLEAN queue = !a->LtpoStopping && !a->LtpoWorkQueued && a->LtpoWork != NULL;
    if (queue) {
        a->LtpoWorkQueued = TRUE;
        KeClearEvent(&a->LtpoIdleEvent);
    }
    KeReleaseSpinLock(&a->LtpoSpin, oldIrql);
    if (queue) IoQueueWorkItem(a->LtpoWork, LtpoWorker, DelayedWorkQueue, a);
}
static VOID LtpoTick(PEX_TIMER timer, PVOID context) {
    UNREFERENCED_PARAMETER(timer);
    DADA_ADAPTER *a = context;
    if (!a->LtpoEnabled || a->LtpoStopping || !a->Started || !a->PanelOn || !a->RefreshSynced) return;
    ULONGLONG now = KeQueryInterruptTime();
    ULONGLONG last = (ULONGLONG)InterlockedCompareExchange64(&a->LastPresentTick, 0, 0);
    ULONG desired = DadaLtpoDesiredRate(a->TargetRefresh, a->LtpoIdleHz, now, last,
                                        a->LtpoIdleDelayMs, a->LtpoEnabled, a->PanelOn);
    if (desired && desired != a->Refresh) DadaLtpoQueue(a);
}
static VOID DadaLtpoArm(DADA_ADAPTER *a) {
    KIRQL oldIrql;
    KeAcquireSpinLock(&a->LtpoSpin, &oldIrql);
    if (a->LtpoEnabled && !a->LtpoStopping && a->LtpoTimer && !a->LtpoTimerStarted) {
        a->LtpoTimerStarted = TRUE;
        ExSetTimer(a->LtpoTimer, -2500000, 2500000, NULL);
    }
    KeReleaseSpinLock(&a->LtpoSpin, oldIrql);
}
static VOID DadaLtpoStop(DADA_ADAPTER *a) {
    KIRQL oldIrql;
    KeAcquireSpinLock(&a->LtpoSpin, &oldIrql);
    a->LtpoStopping = TRUE;
    a->LtpoTimerStarted = FALSE;
    KeReleaseSpinLock(&a->LtpoSpin, oldIrql);
    PEX_TIMER timer = (PEX_TIMER)InterlockedExchangePointer((PVOID *)&a->LtpoTimer, NULL);
    if (timer) ExDeleteTimer(timer, TRUE, TRUE, NULL);
    KeWaitForSingleObject(&a->LtpoIdleEvent, Executive, KernelMode, FALSE, NULL);
}
VOID DadaLtpoOnPresent(DADA_ADAPTER *a) {
    InterlockedExchange64(&a->LastPresentTick, (LONG64)KeQueryInterruptTime());
    if (a->LtpoEnabled && a->LtpoActive && !a->LtpoStopping) DadaLtpoQueue(a);
}
static NTSTATUS Add(PDEVICE_OBJECT pdo, PVOID *context) {
    DadaDisplayTrace(19, STATUS_SUCCESS, NULL);
    ULONG midr = (ULONG)_ReadStatusReg(ARM64_SYSREG(3, 0, 0, 0, 0));
    if ((midr != 0x513f0014 && midr != 0x514f0014) || KeQueryActiveProcessorCountEx(0) != 8) {
        DadaDisplayTrace(21, STATUS_NOT_SUPPORTED, NULL);
        return STATUS_NOT_SUPPORTED;
    }
    DADA_ADAPTER *a = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*a), DADA_TAG);
    if (!a) return STATUS_INSUFFICIENT_RESOURCES;
    a->LtpoWork = IoAllocateWorkItem(pdo);
    if (!a->LtpoWork) { ExFreePoolWithTag(a, DADA_TAG); return STATUS_INSUFFICIENT_RESOURCES; }
    KeInitializeMutex(&a->Lock, 0);
    KeInitializeSpinLock(&a->LtpoSpin);
    KeInitializeEvent(&a->LtpoIdleEvent, NotificationEvent, TRUE);
    a->ControlsEnabled = ControlsEnabled;
    DadaDisplayTrace(20, STATUS_SUCCESS, NULL);
    *context = a;
    return STATUS_SUCCESS;
}
static NTSTATUS ClockStart(DADA_ADAPTER *a) {
    PHYSICAL_ADDRESS p; p.QuadPart = 0xaf08000;
    if (!a->Clocks) a->Clocks = MmMapIoSpaceEx(p, 0x2000, PAGE_READWRITE | PAGE_NOCACHE);
    if (!a->Clocks) return STATUS_INSUFFICIENT_RESOURCES;
    ULONG power = Read(a->Clocks, 0x1004), clock = Read(a->Clocks, 0xb0);
    if (power == MAXULONG || clock == MAXULONG || !(power & (1u << 16))) return STATUS_DEVICE_NOT_READY;
    if (!(clock & 1)) {
        WRITE_REGISTER_ULONG((PULONG)(a->Clocks + 0xb0), clock | 1);
        a->AddedAhb = TRUE;
    }
    for (ULONG i = 0; i < 1000; i++) {
        clock = Read(a->Clocks, 0xb0);
        if (clock == MAXULONG) return STATUS_IO_DEVICE_ERROR;
        if ((clock & 1) && (!(clock & 0x80000000u) || ((clock >> 28) & 7u) == 2)) return STATUS_SUCCESS;
        KeStallExecutionProcessor(10);
    }
    return STATUS_IO_TIMEOUT;
}
NTSTATUS DadaAdapterStop(PVOID context) {
    DADA_ADAPTER *a = context;
    // Drain the LTPO timer and passive worker before taking a->Lock to avoid deadlock.
    DadaLtpoStop(a);
    KeWaitForSingleObject(&a->Lock, Executive, KernelMode, FALSE, NULL);
    a->Started = FALSE;
    a->LtpoActive = FALSE;
    a->RefreshSynced = FALSE;
    DadaVsyncStop(a);
    DadaDisplayTrace(90, STATUS_SUCCESS, &a->Display);
    // Stop/shutdown returns ownership without panel transactions or waits.
    if (a->Framebuffer) MmUnmapIoSpace(a->Framebuffer, a->Bytes);
    a->Framebuffer = NULL; a->Bytes = 0;
    if (a->Clocks) {
        ULONG clock = Read(a->Clocks, 0xb0);
        if (a->AddedAhb && clock != MAXULONG) {
            WRITE_REGISTER_ULONG((PULONG)(a->Clocks + 0xb0), clock & ~1u);
            KeMemoryBarrier();
        }
        MmUnmapIoSpace(a->Clocks, 0x2000);
    }
    a->Clocks = NULL; a->AddedAhb = FALSE;
    a->PanelReady = FALSE;
    KeReleaseMutex(&a->Lock, FALSE);
    return STATUS_SUCCESS;
}
static NTSTATUS Start(PVOID context, PDXGK_START_INFO start, PDXGKRNL_INTERFACE dxgk,
                       PULONG sources, PULONG children) {
    UNREFERENCED_PARAMETER(start);
    DADA_ADAPTER *a = context; a->Dxgk = *dxgk; *sources = *children = 0;
    a->ControlsEnabled = DadaDisplayControlsRequested();
    DadaDisplayTrace(30, STATUS_SUCCESS, NULL);
    DXGK_DEVICE_INFO info = {0};
    NTSTATUS status = dxgk->DxgkCbGetDeviceInformation(dxgk->DeviceHandle, &info);
    if (!NT_SUCCESS(status)) goto fail;
    ULONGLONG framebufferResource = 0, framebufferBytes = 0;
    if (info.TranslatedResourceList) {
        for (ULONG list = 0; list < info.TranslatedResourceList->Count; list++) {
            PCM_PARTIAL_RESOURCE_LIST resources = &info.TranslatedResourceList->List[list].PartialResourceList;
            for (ULONG i = 0; i < resources->Count; i++) {
                PCM_PARTIAL_RESOURCE_DESCRIPTOR r = resources->PartialDescriptors + i;
                if (r->Type == CmResourceTypeMemory && r->u.Memory.Start.QuadPart == DADA_FRAMEBUFFER_BASE) {
                    framebufferResource = (ULONGLONG)r->u.Memory.Start.QuadPart;
                    framebufferBytes = r->u.Memory.Length;
                }
            }
        }
    }
    DadaDisplayTrace(40, status, NULL);
    a->Display.TargetId = D3DDDI_ID_UNINITIALIZED;
    status = dxgk->DxgkCbAcquirePostDisplayOwnership(dxgk->DeviceHandle, &a->Display);
    DadaDisplayTrace(50, status, &a->Display);
    if (!NT_SUCCESS(status)) goto fail;
    DXGK_DISPLAY_INFORMATION *d = &a->Display;
    if (!DadaFramebufferValid(d->Width, d->Height, d->Pitch, (ULONGLONG)d->PhysicAddress.QuadPart,
                              framebufferResource, framebufferBytes) ||
        (d->ColorFormat != D3DDDIFMT_X8R8G8B8 && d->ColorFormat != D3DDDIFMT_A8R8G8B8)) {
        status = STATUS_DEVICE_CONFIGURATION_ERROR; goto fail;
    }
    a->Bytes = (SIZE_T)d->Pitch * d->Height;
    a->Framebuffer = MmMapIoSpaceEx(d->PhysicAddress, a->Bytes, PAGE_READWRITE | PAGE_WRITECOMBINE);
    if (!a->Framebuffer) { status = STATUS_INSUFFICIENT_RESOURCES; goto fail; }
    // The accepted firmware initializes 120 Hz/DBV307. Panel I/O is deferred
    // until a normal control request after the desktop has started.
    DADA_LTPO_CONFIG ltpo = DadaLtpoNormalizeConfig(
        a->ControlsEnabled,
        DadaDisplayQueryDword(L"EnableLtpoIdle", 0) == 1,
        DadaDisplayQueryDword(L"LtpoIdleHz", DADA_LTPO_DEFAULT_IDLE_HZ),
        DadaDisplayQueryDword(L"LtpoIdleDelayMs", DADA_LTPO_DEFAULT_DELAY_MS));
    a->LtpoEnabled = ltpo.Enabled != 0;
    a->LtpoIdleHz = ltpo.IdleHz;
    a->LtpoIdleDelayMs = ltpo.IdleDelayMs;
    a->LtpoActive = FALSE;
    a->LtpoStopping = FALSE;
    a->LtpoTimerStarted = FALSE;
    a->RefreshSynced = FALSE;
    a->Refresh = 120; a->TargetRefresh = 120; a->Dbv = 307; a->Brightness = 10;
    InterlockedExchange64(&a->LastPresentTick, (LONG64)KeQueryInterruptTime());
    InterlockedExchange(&a->LtpoTransitions, 0);
    InterlockedExchange(&a->LtpoLastStatus, STATUS_SUCCESS);
    status = ClockStart(a);
    if (NT_SUCCESS(status)) status = DadaVsyncInit(a);
    if (NT_SUCCESS(status) && a->LtpoEnabled) {
        a->LtpoTimer = ExAllocateTimer(LtpoTick, a, 0);
        if (!a->LtpoTimer) status = STATUS_INSUFFICIENT_RESOURCES;
    }
    DadaDisplayTrace(55, status, NULL);
    if (!NT_SUCCESS(status)) goto fail;
    a->FirstPresent = 0;
    a->Rotation = D3DKMDT_VPPR_IDENTITY;
    a->Started = a->Visible = a->PanelOn = a->MonitorOn = a->AdapterOn = TRUE;
    DadaLtpoRecord(a);
    *sources = *children = 1;
    DadaDisplayTrace(60, STATUS_SUCCESS, &a->Display);
    return STATUS_SUCCESS;
fail:
    DadaDisplayTrace(61, status, &a->Display);
    DadaAdapterStop(a);
    return status;
}
static NTSTATUS Remove(PVOID context) {
    DADA_ADAPTER *a = context;
    DadaDisplayTrace(91, STATUS_SUCCESS, &a->Display);
    DadaAdapterStop(a);
    if (a->LtpoWork) IoFreeWorkItem(a->LtpoWork);
    ExFreePoolWithTag(a, DADA_TAG);
    return STATUS_SUCCESS;
}
static NTSTATUS ChildrenInfo(PVOID context, PDXGK_CHILD_DESCRIPTOR descriptors, ULONG bytes) {
    UNREFERENCED_PARAMETER(context);
    if (bytes < 2 * sizeof(*descriptors)) return STATUS_BUFFER_TOO_SMALL;
    RtlZeroMemory(descriptors, bytes);
    descriptors[0].ChildDeviceType = TypeVideoOutput;
    descriptors[0].ChildCapabilities.HpdAwareness = HpdAwarenessAlwaysConnected;
    descriptors[0].ChildCapabilities.Type.VideoOutput.InterfaceTechnology = D3DKMDT_VOT_INTERNAL;
    return STATUS_SUCCESS;
}
static NTSTATUS Children(PVOID context, PDXGK_CHILD_DESCRIPTOR descriptors, ULONG bytes) {
    NTSTATUS status = ChildrenInfo(context, descriptors, bytes);
    DadaDisplayTrace(310, status, NULL); return status;
}
static NTSTATUS ChildStatusInfo(PVOID context, PDXGK_CHILD_STATUS status, BOOLEAN nondestructive) {
    UNREFERENCED_PARAMETER(context); UNREFERENCED_PARAMETER(nondestructive);
    if (status->ChildUid) return STATUS_INVALID_PARAMETER;
    if (status->Type != StatusConnection) return STATUS_NOT_SUPPORTED;
    status->HotPlug.Connected = TRUE;
    return STATUS_SUCCESS;
}
static NTSTATUS ChildStatus(PVOID context, PDXGK_CHILD_STATUS child, BOOLEAN nondestructive) {
    NTSTATUS status = ChildStatusInfo(context, child, nondestructive);
    DadaDisplayTrace(311, status, NULL); return status;
}
static NTSTATUS Descriptor(PVOID context, ULONG child, PDXGK_DEVICE_DESCRIPTOR descriptor) {
    UNREFERENCED_PARAMETER(context); UNREFERENCED_PARAMETER(descriptor);
    NTSTATUS status = child ? STATUS_INVALID_PARAMETER : STATUS_MONITOR_NO_DESCRIPTOR;
    DadaDisplayTrace(312, status, NULL); return status;
}
static NTSTATUS Dispatch(PVOID context, ULONG source, PVIDEO_REQUEST_PACKET packet) {
    UNREFERENCED_PARAMETER(context); UNREFERENCED_PARAMETER(source);
    packet->StatusBlock->Status = 1; return STATUS_NOT_SUPPORTED;
}
static NTSTATUS QueryInfo(HANDLE context, const DXGKARG_QUERYADAPTERINFO *q) {
    UNREFERENCED_PARAMETER(context);
    if (q->Type == DXGKQAITYPE_64BITONLYCAPS) {
        if (!q->pOutputData || q->OutputDataSize < sizeof(DXGK_64_BIT_ONLY_CAPS)) return STATUS_BUFFER_TOO_SMALL;
        DXGK_64_BIT_ONLY_CAPS *caps = q->pOutputData;
        RtlZeroMemory(caps, sizeof(*caps));
        caps->SupportsOnly64Bit = 1;
        return STATUS_SUCCESS;
    }
    if (q->Type == DXGKQAITYPE_DISPLAY_DRIVERCAPS_EXTENSION) {
        if (!q->pOutputData || q->OutputDataSize < sizeof(DXGK_DISPLAY_DRIVERCAPS_EXTENSION)) return STATUS_BUFFER_TOO_SMALL;
        // Native modes only. Do not claim unimplemented virtual scaling.
        RtlZeroMemory(q->pOutputData, q->OutputDataSize);
        return STATUS_SUCCESS;
    }
    if (q->Type != DXGKQAITYPE_DRIVERCAPS) return STATUS_NOT_SUPPORTED;
    if (!q->pOutputData || q->OutputDataSize < sizeof(DXGK_DRIVERCAPS)) return STATUS_BUFFER_TOO_SMALL;
    DXGK_DRIVERCAPS *c = q->pOutputData;
    RtlZeroMemory(c, sizeof(*c)); c->WDDMVersion = DXGKDDI_WDDMv1_2;
    c->HighestAcceptableAddress.QuadPart = -1;
    c->SupportNonVGA = TRUE;
    c->SupportSmoothRotation = TRUE;
    return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY Query(HANDLE context, const DXGKARG_QUERYADAPTERINFO *q) {
    NTSTATUS status = QueryInfo(context, q);
    DadaDisplayTrace(200 + (ULONG)q->Type, status, NULL);
    return status;
}
NTSTATUS DadaSetRate(DADA_ADAPTER *a, ULONG hz) {
    if (!a->Started || !a->PanelOn) return STATUS_DEVICE_NOT_READY;
    if (!DadaRateSupported(hz)) return STATUS_INVALID_PARAMETER;
    a->TargetRefresh = hz;
    InterlockedExchange64(&a->LastPresentTick, (LONG64)KeQueryInterruptTime());
    if (!a->ControlsEnabled) return hz == 120 ? STATUS_SUCCESS : STATUS_NOT_SUPPORTED;
    ULONG measured = 0;
    if (!a->RefreshSynced) {
        ULONG te[16] = {0};
        if (NT_SUCCESS(DadaMeasureTe(te))) measured = DadaRateFromPeriod(te[7]);
    }
    DADA_RATE_SYNC_ACTION action = DadaRateSyncAction(a->ControlsEnabled, a->RefreshSynced,
                                                      a->Refresh, measured, hz);
    if (action == DadaRateActionReject) return STATUS_NOT_SUPPORTED;
    if (action == DadaRateActionNoop || action == DadaRateActionSyncOnly) {
        a->Refresh = hz;
        a->RefreshSynced = TRUE;
        a->LtpoActive = FALSE;
        DadaLtpoArm(a);
        DadaLtpoRecord(a);
        return STATUS_SUCCESS;
    }
    NTSTATUS ready = DadaPanelReady(a);
    if (!NT_SUCCESS(ready)) return ready;
    ULONG result[48] = {0};
    NTSTATUS status = DadaPanelRefresh(hz, result);
    DadaDisplayTraceData(L"LastRefreshResult", result, sizeof(result));
    if (NT_SUCCESS(status)) {
        a->Refresh = hz;
        a->RefreshSynced = TRUE;
        a->LtpoActive = FALSE;
        DadaLtpoArm(a);
    }
    DadaLtpoRecord(a);
    return status;
}
NTSTATUS DadaPanelReady(DADA_ADAPTER *a) {
    if (a->PanelReady) return STATUS_SUCCESS;
    if (!a->Started || KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_DEVICE_NOT_READY;
    NTSTATUS status = ClockStart(a);
    if (!NT_SUCCESS(status)) return status;
    ULONG response[4] = {0}, irq = 0;
    status = DadaPanelRead(0x52, response, &irq);
    if (NT_SUCCESS(status) && response[0] >> 24 != 0x22) status = STATUS_IO_DEVICE_ERROR;
    if (NT_SUCCESS(status)) { a->Dbv = (response[0] >> 8) & 0xffff; a->PanelReady = TRUE; }
    DadaDisplayTrace(75, status, &a->Display);
    return status;
}
static NTSTATUS Power(PVOID context, ULONG uid, DEVICE_POWER_STATE state, POWER_ACTION action) {
    UNREFERENCED_PARAMETER(action);
    DADA_ADAPTER *a = context;
    if (!a->Started || action == PowerActionShutdown || action == PowerActionShutdownReset || action == PowerActionShutdownOff)
        return STATUS_SUCCESS;
    if ((uid && uid != DISPLAY_ADAPTER_HW_ID) || state < PowerDeviceD0 || state > PowerDeviceD3)
        return STATUS_INVALID_PARAMETER;
    KeWaitForSingleObject(&a->Lock, Executive, KernelMode, FALSE, NULL);
    if (uid) a->AdapterOn = state == PowerDeviceD0; else a->MonitorOn = state == PowerDeviceD0;
    BOOLEAN on = a->AdapterOn && a->MonitorOn;
    NTSTATUS status = STATUS_SUCCESS;
    if (a->PanelReady && on != a->PanelOn) {
        if (!on) a->LtpoActive = FALSE;
        status = DadaPanelPower(on);
        if (NT_SUCCESS(status)) {
            a->PanelOn = on;
            if (on) {
                InterlockedExchange64(&a->LastPresentTick, (LONG64)KeQueryInterruptTime());
                if (a->ControlsEnabled && a->RefreshSynced && a->Refresh != a->TargetRefresh) {
                    ULONG completed = 0, irq = 0;
                    if (NT_SUCCESS(DadaPanelSetRateFast(a->TargetRefresh, &completed, &irq))) {
                        a->Refresh = a->TargetRefresh;
                        a->LtpoActive = FALSE;
                        DadaLtpoRecord(a);
                    }
                }
            }
        }
    }
    KeReleaseMutex(&a->Lock, FALSE);
    return status;
}
static VOID Reference(PVOID context) { UNREFERENCED_PARAMETER(context); }
static NTSTATUS Levels(PVOID context, ULONG bytes, PUCHAR count, PUCHAR levels) {
    UNREFERENCED_PARAMETER(context);
    if (!count) return STATUS_INVALID_PARAMETER;
    *count = 101;
    if (bytes < 101 || !levels) return STATUS_BUFFER_TOO_SMALL;
    for (ULONG i = 0; i < 101; i++) levels[i] = (UCHAR)i;
    return STATUS_SUCCESS;
}
static NTSTATUS Get(PVOID context, PUCHAR brightness) {
    if (!brightness) return STATUS_INVALID_PARAMETER;
    *brightness = ((DADA_ADAPTER *)context)->Brightness;
    DadaVsyncRecord(context);
    return STATUS_SUCCESS;
}
static NTSTATUS Set(PVOID context, UCHAR brightness) {
    if (brightness > 100 || KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_PARAMETER;
    DADA_ADAPTER *a = context;
    KeWaitForSingleObject(&a->Lock, Executive, KernelMode, FALSE, NULL);
    NTSTATUS status = STATUS_DEVICE_NOT_READY;
    if (a->Started && a->PanelOn) {
        ULONG response[4] = {0}, irq = 0, previous = 0, dbv = 25 + (2706 * brightness + 50) / 100;
        status = DadaPanelReady(a);
        if (NT_SUCCESS(status)) status = DadaPanelBrightness(dbv, response, &irq, &previous);
        if (NT_SUCCESS(status)) { a->Dbv = dbv; a->Brightness = brightness; }
    }
    KeReleaseMutex(&a->Lock, FALSE);
    return status;
}
static NTSTATUS BrightnessInterface(PVOID context, PQUERY_INTERFACE query) {
    if (!((DADA_ADAPTER *)context)->ControlsEnabled) return STATUS_NOT_SUPPORTED;
    static const GUID guid = {0xfde5bba4, 0xb3f9, 0x46fb, {0xbd, 0xaa, 7, 0x28, 0xce, 0x31, 0, 0xb4}};
    if (!query->InterfaceType || !RtlEqualMemory(query->InterfaceType, &guid, sizeof(guid)) || query->Version != 1)
        return STATUS_NOT_SUPPORTED;
    if (query->Size < sizeof(DXGK_BRIGHTNESS_INTERFACE) || !query->Interface) return STATUS_INVALID_PARAMETER;
    DXGK_BRIGHTNESS_INTERFACE value = {sizeof(value), 1, context, Reference, Reference, Levels, Set, Get};
    *(DXGK_BRIGHTNESS_INTERFACE *)query->Interface = value;
    return STATUS_SUCCESS;
}
NTSTATUS DadaBrightnessInterface(PVOID context, PQUERY_INTERFACE query) {
    NTSTATUS status = BrightnessInterface(context, query);
    DadaDisplayTrace(313, status, NULL); return status;
}
VOID DadaDisplayTraceClose(VOID);
static VOID Unload(VOID) { DadaDisplayTrace(99, STATUS_SUCCESS, NULL); DadaDisplayTraceClose(); }
static VOID Dpc(PVOID context) {
    DADA_ADAPTER *a = context;
    if (a->Dxgk.DxgkCbNotifyDpc) a->Dxgk.DxgkCbNotifyDpc(a->Dxgk.DeviceHandle);
}
static VOID Reset(PVOID context) { UNREFERENCED_PARAMETER(context); }
DRIVER_INITIALIZE DriverEntry;
DRIVER_INITIALIZE DadaDisplayEntry;
void __security_init_cookie(void);
__declspec(safebuffers) NTSTATUS DadaDisplayEntry(PDRIVER_OBJECT object, PUNICODE_STRING path) {
    __security_init_cookie(); return DriverEntry(object, path);
}
NTSTATUS DriverEntry(PDRIVER_OBJECT object, PUNICODE_STRING path) {
    ControlsEnabled = DadaDisplayTraceInit(path);
    DadaDisplayTrace(10, STATUS_SUCCESS, NULL);
    KMDDOD_INITIALIZATION_DATA d = {0};
    // Match the WDK layouts used to compile every callback/caps structure.
    // The display-only capability remains WDDM1.2, as in Microsoft's sample.
    d.Version = DXGKDDI_INTERFACE_VERSION;
    d.DxgkDdiAddDevice = Add; d.DxgkDdiStartDevice = Start;
    d.DxgkDdiStopDevice = DadaAdapterStop; d.DxgkDdiRemoveDevice = Remove;
    d.DxgkDdiDispatchIoRequest = Dispatch; d.DxgkDdiQueryChildRelations = Children;
    d.DxgkDdiQueryChildStatus = ChildStatus; d.DxgkDdiQueryDeviceDescriptor = Descriptor;
    d.DxgkDdiSetPowerState = Power; d.DxgkDdiResetDevice = Reset;
    d.DxgkDdiUnload = Unload; d.DxgkDdiQueryInterface = DadaBrightnessInterface;
    d.DxgkDdiInterruptRoutine = DadaVsyncInterrupt; d.DxgkDdiDpcRoutine = Dpc;
    d.DxgkDdiControlInterrupt = DadaVsyncControl;
    d.DxgkDdiQueryAdapterInfo = Query; d.DxgkDdiPresentDisplayOnly = DadaPresent;
    DadaModesDdi(&d);
    NTSTATUS status = DxgkInitializeDisplayOnlyDriver(object, path, &d);
    DadaDisplayTrace(11, status, NULL);
    if (!NT_SUCCESS(status)) DadaDisplayTraceClose();
    return status;
}

#include "keys.h"

DRIVER_INITIALIZE DriverEntry;
DRIVER_INITIALIZE DadaKeysEntry;
DRIVER_INITIALIZE FxDriverEntry;
void __security_init_cookie(void);
static EVT_WDF_DRIVER_DEVICE_ADD Add;
static EVT_WDF_DEVICE_PREPARE_HARDWARE Prepare;
static EVT_WDF_DEVICE_RELEASE_HARDWARE Release;
static EVT_WDF_DEVICE_D0_ENTRY Start;
static EVT_WDF_DEVICE_D0_EXIT Stop;
static EVT_WDF_OBJECT_CONTEXT_CLEANUP Cleanup;
static EVT_WDF_TIMER Poll;
static EVT_WDF_WORKITEM Send;
static EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL Control;
static EVT_VHF_READY_FOR_NEXT_READ_REPORT Ready;

static VOID InitTrace(WDFDRIVER driver, ULONG stage, NTSTATUS status) {
    WDFKEY key;
    if (NT_SUCCESS(WdfDriverOpenParametersRegistryKey(driver, KEY_SET_VALUE, WDF_NO_OBJECT_ATTRIBUTES, &key))) {
        DECLARE_CONST_UNICODE_STRING(stage_name, L"InitStage");
        DECLARE_CONST_UNICODE_STRING(status_name, L"InitStatus");
        WdfRegistryAssignULong(key, &stage_name, stage);
        WdfRegistryAssignULong(key, &status_name, (ULONG)status);
        WdfRegistryClose(key);
    }
}

static UCHAR Descriptor[] = {
    /* System Control: System Power Down, report 1. */
    0x05, 0x01, 0x09, 0x80, 0xa1, 0x01, 0x85, 0x01, 0x09, 0x81, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95,
    0x01, 0x81, 0x02, 0x95, 0x07, 0x81, 0x03, 0xc0,
    /* Consumer Control: Volume Increment/Decrement, report 2. */
    0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01, 0x85, 0x02, 0x09, 0xe9, 0x09, 0xea, 0x15, 0x00, 0x25, 0x01, 0x75,
    0x01, 0x95, 0x02, 0x81, 0x02, 0x95, 0x06, 0x81, 0x03, 0xc0};

static VOID Ready(PVOID context) {
    DK_CONTEXT *c = context;
    KIRQL irql;
    KeAcquireSpinLock(&c->queue_lock, &irql);
    c->credit = TRUE;
    BOOLEAN schedule = c->online && c->count;
    KeReleaseSpinLock(&c->queue_lock, irql);
    if (schedule)
        WdfWorkItemEnqueue(c->work);
}
static VOID Send(WDFWORKITEM item) {
    DK_CONTEXT *c = DkContext(WdfWorkItemGetParentObject(item));
    for (;;) {
        KIRQL irql;
        KeAcquireSpinLock(&c->queue_lock, &irql);
        if (!c->vhf || !c->credit || !c->count || c->sending) {
            KeReleaseSpinLock(&c->queue_lock, irql);
            return;
        }
        c->credit = FALSE;
        c->sending = TRUE;
        c->current = c->queue[c->head];
        c->head = (c->head + 1) % DK_QUEUE;
        c->count--;
        KeReleaseSpinLock(&c->queue_lock, irql);
        HID_XFER_PACKET packet = {(PUCHAR)&c->current, sizeof(c->current), c->current.id};
        NTSTATUS status = VhfReadReportSubmit(c->vhf, &packet);
        KeAcquireSpinLock(&c->queue_lock, &irql);
        c->sending = FALSE;
        if (NT_SUCCESS(status))
            c->reports++;
        else
            c->fault = status;
        KeReleaseSpinLock(&c->queue_lock, irql);
        if (!NT_SUCCESS(status)) {
            DkRecordInit(c, status);
            WdfDeviceSetFailed(c->device, WdfDeviceFailedNoRestart);
            return;
        }
    }
}
static VOID Neutral(DK_CONTEXT *c) {
    KIRQL irql;
    KeAcquireSpinLock(&c->queue_lock, &irql);
    c->head = 0;
    c->count = 2;
    c->queue[0] = (DK_REPORT){1, 0};
    c->queue[1] = (DK_REPORT){2, 0};
    KeReleaseSpinLock(&c->queue_lock, irql);
    WdfWorkItemEnqueue(c->work);
}
static VOID QueueAction(DK_CONTEXT *c, DK_ACTION action) {
    ULONG needed = action.power_changed + (action.volume ? 2u : 0u);
    if (!needed)
        return;
    KIRQL irql;
    KeAcquireSpinLock(&c->queue_lock, &irql);
    if (needed > DK_QUEUE - c->count) {
        /* A slow HID reader must never leave an indefinite pressed key. */
        c->head = 0;
        c->count = 2;
        c->queue[0] = (DK_REPORT){1, 0};
        c->queue[1] = (DK_REPORT){2, 0};
        c->fault = STATUS_BUFFER_OVERFLOW;
        c->core.mask = 0;
        c->requested_mask = 0;
    } else {
        if (action.power_changed) {
            c->queue[(c->head + c->count) % DK_QUEUE] = (DK_REPORT){1, action.power};
            c->count++;
        }
        if (action.volume) {
            c->queue[(c->head + c->count) % DK_QUEUE] = (DK_REPORT){2, action.volume};
            c->count++;
            c->queue[(c->head + c->count) % DK_QUEUE] = (DK_REPORT){2, 0};
            c->count++;
        }
    }
    KeReleaseSpinLock(&c->queue_lock, irql);
    WdfWorkItemEnqueue(c->work);
}
static VOID Poll(WDFTIMER timer) {
    DK_CONTEXT *c = DkContext(WdfTimerGetParentObject(timer));
    if (!c->online)
        return;
    UCHAR sample;
    NTSTATUS status = DkHardwareRead(c, &sample);
    c->samples++;
    c->hardware.Status = (ULONG)status;
    DK_ACTION action = NT_SUCCESS(status) ? dk_sample(&c->core, sample, KeQueryInterruptTime() / 10000)
                                          : dk_failure(&c->core);
    QueueAction(c, action);
    if (c->online)
        WdfTimerStart(timer, WDF_REL_TIMEOUT_IN_MS(10));
}
static VOID Snapshot(DK_CONTEXT *c, DK_SNAPSHOT *out) {
    *out = c->hardware;
    out->Size = sizeof(*out);
    out->Version = 1;
    out->Online = c->online;
    out->InputMask = c->core.mask;
    out->Raw = c->core.raw;
    out->Stable = c->core.stable;
    out->Armed = c->core.armed;
    out->Samples = c->samples;
    out->Failures = c->core.failures;
    out->TotalFailures = c->core.total_failures;
    out->PressPower = c->core.press[0];
    out->PressUp = c->core.press[1];
    out->PressDown = c->core.press[2];
    out->ReleasePower = c->core.release[0];
    out->ReleaseUp = c->core.release[1];
    out->ReleaseDown = c->core.release[2];
    out->Repeats = c->core.repeats;
    KIRQL irql;
    KeAcquireSpinLock(&c->queue_lock, &irql);
    out->ReportsSent = c->reports;
    out->QueueDepth = c->count;
    if (c->fault)
        out->Status = (ULONG)c->fault;
    KeReleaseSpinLock(&c->queue_lock, irql);
}
static VOID Control(WDFQUEUE queue, WDFREQUEST request, size_t out_length, size_t in_length, ULONG code) {
    DK_CONTEXT *c = DkContext(WdfIoQueueGetDevice(queue));
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    if (code == DK_GET) {
        DK_SNAPSHOT *buffer;
        status = WdfRequestRetrieveOutputBuffer(request, sizeof(*buffer), (PVOID *)&buffer, NULL);
        if (NT_SUCCESS(status)) {
            Snapshot(c, buffer);
            WdfRequestCompleteWithInformation(request, status, sizeof(*buffer));
            return;
        }
    } else if (code == DK_SET) {
        ULONG *mask;
        status = WdfRequestRetrieveInputBuffer(request, sizeof(*mask), (PVOID *)&mask, NULL);
        if (NT_SUCCESS(status)) {
            if (in_length != sizeof(*mask) || out_length || (*mask & ~DK_ALL))
                status = STATUS_INVALID_PARAMETER;
            else if (!c->online)
                status = STATUS_DEVICE_NOT_READY;
            else {
                c->requested_mask = *mask;
                c->fault = 0;
                QueueAction(c, dk_enable(&c->core, (UCHAR)*mask));
                WDFKEY key;
                if (NT_SUCCESS(WdfDriverOpenParametersRegistryKey(WdfGetDriver(), KEY_SET_VALUE,
                                                                  WDF_NO_OBJECT_ATTRIBUTES, &key))) {
                    DECLARE_CONST_UNICODE_STRING(name, L"InputMask");
                    WdfRegistryAssignULong(key, &name, *mask);
                    WdfRegistryClose(key);
                }
            }
        }
    }
    WdfRequestComplete(request, status);
}
static NTSTATUS Prepare(WDFDEVICE device, WDFCMRESLIST raw, WDFCMRESLIST translated) {
    UNREFERENCED_PARAMETER(raw);
    DK_CONTEXT *c = DkContext(device);
    NTSTATUS status = DkHardwareMap(c, translated);
    DkRecordInit(c, status);
    if (!NT_SUCCESS(status))
        DkHardwareUnmap(c);
    return status;
}
static NTSTATUS Release(WDFDEVICE device, WDFCMRESLIST resources) {
    UNREFERENCED_PARAMETER(resources);
    DkHardwareUnmap(DkContext(device));
    return STATUS_SUCCESS;
}
static NTSTATUS Start(WDFDEVICE device, WDF_POWER_DEVICE_STATE previous) {
    UNREFERENCED_PARAMETER(previous);
    DK_CONTEXT *c = DkContext(device);
    UCHAR sample;
    NTSTATUS status = DkHardwareRead(c, &sample);
    if (!NT_SUCCESS(status))
        return status;
    RtlZeroMemory(&c->core, sizeof(c->core));
    c->core.mask = (UCHAR)c->requested_mask;
    dk_sample(&c->core, sample, KeQueryInterruptTime() / 10000);
    KIRQL irql;
    KeAcquireSpinLock(&c->queue_lock, &irql);
    c->online = TRUE;
    KeReleaseSpinLock(&c->queue_lock, irql);
    if (!c->hardware.Version) {
        status = VhfStart(c->vhf);
        if (!NT_SUCCESS(status)) {
            c->online = FALSE;
            DkRecordInit(c, status);
            return status;
        }
        c->hardware.Version = 1;
    }
    Neutral(c);
    WdfTimerStart(c->timer, WDF_REL_TIMEOUT_IN_MS(10));
    return STATUS_SUCCESS;
}
static NTSTATUS Stop(WDFDEVICE device, WDF_POWER_DEVICE_STATE target) {
    UNREFERENCED_PARAMETER(target);
    DK_CONTEXT *c = DkContext(device);
    KIRQL irql;
    KeAcquireSpinLock(&c->queue_lock, &irql);
    c->online = FALSE;
    KeReleaseSpinLock(&c->queue_lock, irql);
    WdfTimerStop(c->timer, TRUE);
    dk_enable(&c->core, 0);
    Neutral(c);
    WdfWorkItemFlush(c->work);
    return STATUS_SUCCESS;
}
static VOID Cleanup(WDFOBJECT object) {
    DK_CONTEXT *c = DkContext(object);
    if (c->vhf) {
        VhfDelete(c->vhf, TRUE);
        c->vhf = NULL;
    }
}
static NTSTATUS Add(WDFDRIVER driver, PWDFDEVICE_INIT init) {
    UNREFERENCED_PARAMETER(driver);
    WdfDeviceInitSetDeviceType(init, FILE_DEVICE_UNKNOWN);
    WdfDeviceInitSetCharacteristics(init, FILE_AUTOGENERATED_DEVICE_NAME, TRUE);
    DECLARE_CONST_UNICODE_STRING(sddl, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)");
    NTSTATUS status = WdfDeviceInitAssignSDDLString(init, &sddl);
    InitTrace(driver, 1, status);
    if (!NT_SUCCESS(status))
        return status;
    WDF_PNPPOWER_EVENT_CALLBACKS pnp;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnp);
    pnp.EvtDevicePrepareHardware = Prepare;
    pnp.EvtDeviceReleaseHardware = Release;
    pnp.EvtDeviceD0Entry = Start;
    pnp.EvtDeviceD0Exit = Stop;
    WdfDeviceInitSetPnpPowerEventCallbacks(init, &pnp);
    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, DK_CONTEXT);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    attrs.SynchronizationScope = WdfSynchronizationScopeDevice;
    attrs.EvtCleanupCallback = Cleanup;
    WDFDEVICE device;
    status = WdfDeviceCreate(&init, &attrs, &device);
    InitTrace(driver, 2, status);
    if (!NT_SUCCESS(status))
        return status;
    DK_CONTEXT *c = DkContext(device);
    c->device = device;
    KeInitializeSpinLock(&c->queue_lock);
    WDFKEY key;
    if (NT_SUCCESS(WdfDriverOpenParametersRegistryKey(WdfGetDriver(), KEY_QUERY_VALUE,
                                                      WDF_NO_OBJECT_ATTRIBUTES, &key))) {
        DECLARE_CONST_UNICODE_STRING(name, L"InputMask");
        WdfRegistryQueryULong(key, &name, &c->requested_mask);
        c->requested_mask &= DK_ALL;
        WdfRegistryClose(key);
    }
    DECLARE_CONST_UNICODE_STRING(link, L"\\DosDevices\\DadaKeys");
    status = WdfDeviceCreateSymbolicLink(device, &link);
    InitTrace(driver, 3, status);
    if (!NT_SUCCESS(status))
        return status;
    WDF_IO_QUEUE_CONFIG queue;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queue, WdfIoQueueDispatchParallel);
    queue.PowerManaged = WdfFalse;
    queue.EvtIoDeviceControl = Control;
    status = WdfIoQueueCreate(device, &queue, WDF_NO_OBJECT_ATTRIBUTES, NULL);
    InitTrace(driver, 4, status);
    if (!NT_SUCCESS(status))
        return status;
    WDF_TIMER_CONFIG timer;
    WDF_TIMER_CONFIG_INIT(&timer, Poll);
    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ParentObject = device;
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    status = WdfTimerCreate(&timer, &attrs, &c->timer);
    InitTrace(driver, 5, status);
    if (!NT_SUCCESS(status))
        return status;
    WDF_WORKITEM_CONFIG work;
    WDF_WORKITEM_CONFIG_INIT(&work, Send);
    work.AutomaticSerialization = FALSE;
    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ParentObject = device;
    status = WdfWorkItemCreate(&work, &attrs, &c->work);
    InitTrace(driver, 6, status);
    if (!NT_SUCCESS(status))
        return status;
    VHF_CONFIG config;
    VHF_CONFIG_INIT(&config, WdfDeviceWdmGetDeviceObject(device), sizeof(Descriptor), Descriptor);
    config.VhfClientContext = c;
    config.VendorID = 0x17cb;
    config.ProductID = 0x8752;
    config.VersionNumber = 0x0100;
    config.EvtVhfReadyForNextReadReport = Ready;
    status = VhfCreate(&config, &c->vhf);
    InitTrace(driver, 7, status);
    DkRecordInit(c, status);
    return status;
}
__declspec(safebuffers) NTSTATUS DadaKeysEntry(PDRIVER_OBJECT object, PUNICODE_STRING path) {
    __security_init_cookie();
    return FxDriverEntry(object, path);
}
NTSTATUS DriverEntry(PDRIVER_OBJECT object, PUNICODE_STRING path) {
    WDF_DRIVER_CONFIG config;
    WDF_DRIVER_CONFIG_INIT(&config, Add);
    return WdfDriverCreate(object, path, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}

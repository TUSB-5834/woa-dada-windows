/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "km_nfc.h"

DRIVER_INITIALIZE DriverEntry;
DRIVER_INITIALIZE DadaNfcHwEntry;
DRIVER_INITIALIZE FxDriverEntry;
void __security_init_cookie(void);

static EVT_WDF_DRIVER_DEVICE_ADD DnKmAdd;
static EVT_WDF_DEVICE_PREPARE_HARDWARE DnKmPrepare;
static EVT_WDF_DEVICE_RELEASE_HARDWARE DnKmRelease;
static EVT_WDF_DEVICE_D0_ENTRY DnKmStart;
static EVT_WDF_DEVICE_D0_EXIT DnKmStop;
static EVT_WDF_OBJECT_CONTEXT_CLEANUP DnKmCleanup;
static EVT_WDF_OBJECT_CONTEXT_CLEANUP DnControlCleanup;
static EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL DnControlIoctl;
static EVT_WDF_IO_QUEUE_IO_CANCELED_ON_QUEUE DnReadCanceledOnQueue;

static NTSTATUS MapCoreErr(int rc) {
    switch (rc) {
    case DN_OK:          return STATUS_SUCCESS;
    case DN_ERR_INVALID: return STATUS_INVALID_PARAMETER;
    case DN_ERR_NACK:    return STATUS_NO_SUCH_DEVICE;
    case DN_ERR_IO:      return STATUS_IO_DEVICE_ERROR;
    case DN_ERR_PROTO:   return STATUS_DEVICE_PROTOCOL_ERROR;
    case DN_ERR_TIMEOUT: return STATUS_IO_TIMEOUT;
    case DN_ERR_NODEV:   return STATUS_NO_SUCH_DEVICE;
    case DN_ERR_STATE:   return STATUS_DEVICE_NOT_READY;
    default:             return STATUS_UNSUCCESSFUL;
    }
}

static VOID DnReadCanceledOnQueue(WDFQUEUE queue, WDFREQUEST request) {
    DN_KM_CONTEXT *c = DnKmContext(DnControlContext(WdfIoQueueGetDevice(queue))->parent);
    InterlockedDecrement(&c->pending_read_count);
    WdfRequestComplete(request, STATUS_CANCELLED);
}

static VOID TryDeliverRxFrames(DN_KM_CONTEXT *c) {
    for (ULONG iter = 0; iter < 64u; iter++) {
        if (InterlockedCompareExchange(&c->stopping, 0, 0) != 0)
            return;

        uint8_t frame[DADA_NFC_MAX_FRAME_BYTES];
        size_t frame_len = 0u;
        int rc = DN_OK;
        WDFREQUEST req = NULL;

        WdfWaitLockAcquire(c->io_lock, NULL);
        if (InterlockedCompareExchange(&c->stopping, 0, 0) != 0 || !c->core.running ||
            (!dn_has_pending_rx(&c->core) && (!c->core.io.get_irq || c->core.io.get_irq(c) <= 0))) {
            WdfWaitLockRelease(c->io_lock);
            return;
        }
        /* Only read from ST54L when a reader request is actually queued to receive it */
        if (!NT_SUCCESS(WdfIoQueueRetrieveNextRequest(c->pending_reads, &req))) {
            WdfWaitLockRelease(c->io_lock);
            return;
        }
        InterlockedDecrement(&c->pending_read_count);
        rc = dn_receive_nci(&c->core, frame, &frame_len);
        if (rc == DN_ERR_SKIP) {
            /* A retrieved manual-queue request must be requeued, not forwarded to itself.
             * Publish the count before WDF can invoke the cancellation callback. Keep
             * io_lock until the request is queued so session stop cannot miss it. */
            InterlockedIncrement(&c->pending_read_count);
            NTSTATUS requeue = WdfRequestRequeue(req);
            if (!NT_SUCCESS(requeue))
                InterlockedDecrement(&c->pending_read_count);
            WdfWaitLockRelease(c->io_lock);
            if (!NT_SUCCESS(requeue))
                WdfRequestComplete(req, requeue);
            continue;
        }
        WdfWaitLockRelease(c->io_lock);

        if (rc != DN_OK) {
            WdfRequestComplete(req, MapCoreErr(rc));
            return;
        }

        PVOID out_buf = NULL;
        size_t out_cap = 0u;
        NTSTATUS st = WdfRequestRetrieveOutputBuffer(req, frame_len, &out_buf, &out_cap);
        if (NT_SUCCESS(st)) {
            RtlCopyMemory(out_buf, frame, frame_len);
            WdfRequestCompleteWithInformation(req, STATUS_SUCCESS, frame_len);
        } else {
            WdfRequestComplete(req, st);
        }
    }
}

static VOID PollWorkerThread(PVOID ctx) {
    DN_KM_CONTEXT *c = (DN_KM_CONTEXT *)ctx;
    while (InterlockedCompareExchange(&c->stopping, 0, 0) == 0) {
        if (c->core.running && InterlockedCompareExchange(&c->pending_read_count, 0, 0) > 0)
            TryDeliverRxFrames(c);

        LARGE_INTEGER wait;
        /* 2 ms poll while a read IRP is pending or during initial NCI handshake; 25 ms when idle */
        BOOLEAN fast = c->core.running &&
                       (InterlockedCompareExchange(&c->pending_read_count, 0, 0) > 0 || c->core.tx_frames < 8u);
        wait.QuadPart = fast ? -20000LL : -250000LL;
        KeWaitForSingleObject(&c->poll_wake, Executive, KernelMode, FALSE, &wait);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID PurgePendingReads(DN_KM_CONTEXT *c) {
    WDFREQUEST req = NULL;
    while (NT_SUCCESS(WdfIoQueueRetrieveNextRequest(c->pending_reads, &req))) {
        InterlockedDecrement(&c->pending_read_count);
        WdfRequestComplete(req, STATUS_CANCELLED);
    }
}

static VOID DnControlIoctl(WDFQUEUE queue, WDFREQUEST request, size_t out_len, size_t in_len, ULONG code) {
    WDFDEVICE ctrl_dev = WdfIoQueueGetDevice(queue);
    DN_KM_CONTEXT *c = DnKmContext(DnControlContext(ctrl_dev)->parent);
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    ULONG_PTR info = 0u;

    if (code == DADA_NFC_SNAPSHOT_IOCTL) {
        if (in_len != 0u || out_len < sizeof(DADA_NFC_SNAPSHOT)) {
            status = STATUS_BUFFER_TOO_SMALL;
        } else {
            DADA_NFC_SNAPSHOT *snap = NULL;
            status = WdfRequestRetrieveOutputBuffer(request, sizeof(*snap), (PVOID *)&snap, NULL);
            if (NT_SUCCESS(status)) {
                WdfWaitLockAcquire(c->io_lock, NULL);
                dn_fill_snapshot(&c->core, snap);
                DnReadLiveGpios(c, snap);
                WdfWaitLockRelease(c->io_lock);
                info = sizeof(*snap);
            }
        }
        WdfRequestCompleteWithInformation(request, status, info);
        return;
    }

    if (code == DADA_NFC_TRACE_IOCTL) {
        DADA_NFC_TRACE *trace = NULL;
        if (in_len != 0u || out_len < sizeof(DADA_NFC_TRACE)) {
            status = STATUS_BUFFER_TOO_SMALL;
        } else {
            status = WdfRequestRetrieveOutputBuffer(request, sizeof(*trace), (PVOID *)&trace, NULL);
            if (NT_SUCCESS(status)) {
                WdfWaitLockAcquire(c->io_lock, NULL);
                dn_get_trace(&c->core, trace);
                WdfWaitLockRelease(c->io_lock);
                info = sizeof(*trace);
            }
        }
        WdfRequestCompleteWithInformation(request, status, info);
        return;
    }

    if (code == DADA_NFC_READ_FRAME_IOCTL) {
        if (in_len != 0u || out_len < DADA_NFC_MAX_FRAME_BYTES) {
            WdfRequestComplete(request, STATUS_BUFFER_TOO_SMALL);
            return;
        }
        /* Serialize the running check and enqueue with session/D0 shutdown. */
        WdfWaitLockAcquire(c->io_lock, NULL);
        if (InterlockedCompareExchange(&c->stopping, 0, 0) != 0 || !c->core.running) {
            WdfWaitLockRelease(c->io_lock);
            WdfRequestComplete(request, STATUS_DEVICE_NOT_READY);
            return;
        }
        InterlockedIncrement(&c->pending_read_count);
        status = WdfRequestForwardToIoQueue(request, c->pending_reads);
        if (!NT_SUCCESS(status))
            InterlockedDecrement(&c->pending_read_count);
        WdfWaitLockRelease(c->io_lock);
        if (!NT_SUCCESS(status)) {
            WdfRequestComplete(request, status);
            return;
        }
        KeSetEvent(&c->poll_wake, IO_NO_INCREMENT, FALSE);
        return;
    }

    if (code == DADA_NFC_WRITE_FRAME_IOCTL) {
        if (in_len < DN_NCI_HDR_BYTES || in_len > DN_ST54L_RAW_MAX || out_len != 0u) {
            WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
            return;
        }
        const uint8_t *buf = NULL;
        status = WdfRequestRetrieveInputBuffer(request, in_len, (PVOID *)&buf, NULL);
        if (NT_SUCCESS(status)) {
            WdfWaitLockAcquire(c->io_lock, NULL);
            int rc = dn_send_nci(&c->core, buf, in_len);
            WdfWaitLockRelease(c->io_lock);
            status = MapCoreErr(rc);
            if (NT_SUCCESS(status)) {
                info = in_len;
                KeSetEvent(&c->poll_wake, IO_NO_INCREMENT, FALSE);
            }
        }
        WdfRequestCompleteWithInformation(request, status, info);
        return;
    }

    if (code == DADA_NFC_SESSION_START_IOCTL) {
        if (in_len != 0u || out_len != 0u) {
            WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
            return;
        }
        WdfWaitLockAcquire(c->io_lock, NULL);
        if (InterlockedCompareExchange(&c->stopping, 0, 0) != 0) {
            WdfWaitLockRelease(c->io_lock);
            WdfRequestComplete(request, STATUS_DEVICE_NOT_READY);
            return;
        }
        PurgePendingReads(c);
        status = DnHardwarePowerOn(c);
        if (NT_SUCCESS(status)) {
            int rc = dn_open(&c->core);
            if (rc == DN_OK)
                rc = dn_arm_rf_mode(&c->core);
            status = MapCoreErr(rc);
        }
        WdfWaitLockRelease(c->io_lock);
        DnRecordProbe(c, status);
        KeSetEvent(&c->poll_wake, IO_NO_INCREMENT, FALSE);
        WdfRequestComplete(request, status);
        return;
    }

    if (code == DADA_NFC_SESSION_STOP_IOCTL) {
        if (in_len != 0u || out_len != 0u) {
            WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
            return;
        }
        WdfWaitLockAcquire(c->io_lock, NULL);
        dn_close(&c->core);
        PurgePendingReads(c);
        WdfWaitLockRelease(c->io_lock);
        KeSetEvent(&c->poll_wake, IO_NO_INCREMENT, FALSE);
        WdfRequestComplete(request, STATUS_SUCCESS);
        return;
    }

    if (code == DADA_NFC_SELFTEST_IOCTL) {
        if (in_len != 0u || out_len < sizeof(DADA_NFC_SELFTEST_RESULT)) {
            WdfRequestComplete(request, STATUS_BUFFER_TOO_SMALL);
            return;
        }
        DADA_NFC_SELFTEST_RESULT *res = NULL;
        status = WdfRequestRetrieveOutputBuffer(request, sizeof(*res), (PVOID *)&res, NULL);
        if (NT_SUCCESS(status)) {
            WdfWaitLockAcquire(c->io_lock, NULL);
            if (InterlockedCompareExchange(&c->stopping, 0, 0) != 0 || c->core.running) {
                WdfWaitLockRelease(c->io_lock);
                WdfRequestComplete(request, STATUS_DEVICE_BUSY);
                return;
            }
            status = DnHardwarePowerOn(c);
            if (NT_SUCCESS(status)) {
                int rc = dn_selftest(&c->core, res);
                status = MapCoreErr(rc);
                res->status = (uint32_t)status;
            } else {
                RtlZeroMemory(res, sizeof(*res));
                res->size = sizeof(*res);
                res->status = (uint32_t)status;
            }
            WdfWaitLockRelease(c->io_lock);
            DnRecordProbe(c, status);
            info = sizeof(*res);
            status = STATUS_SUCCESS; /* Return structured status inside DADA_NFC_SELFTEST_RESULT */
        }
        WdfRequestCompleteWithInformation(request, status, info);
        return;
    }

    if (code == DADA_NFC_CE_CONFIG_IOCTL) {
        const DADA_NFC_CE_CONFIG *cfg = NULL;
        if (in_len != sizeof(DADA_NFC_CE_CONFIG) || out_len != 0u) {
            WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
            return;
        }
        status = WdfRequestRetrieveInputBuffer(request, sizeof(*cfg), (PVOID *)&cfg, NULL);
        if (NT_SUCCESS(status)) {
            WdfWaitLockAcquire(c->io_lock, NULL);
            int rc = dn_set_ce_config(&c->core, cfg);
            WdfWaitLockRelease(c->io_lock);
            status = MapCoreErr(rc);
            if (NT_SUCCESS(status)) {
                info = sizeof(*cfg);
                KeSetEvent(&c->poll_wake, IO_NO_INCREMENT, FALSE);
            }
        }
        WdfRequestCompleteWithInformation(request, status, info);
        return;
    }

    if (code == DADA_NFC_CE_STATUS_IOCTL) {
        DADA_NFC_CE_STATUS *st_out = NULL;
        if (in_len != 0u || out_len < sizeof(DADA_NFC_CE_STATUS)) {
            WdfRequestComplete(request, STATUS_BUFFER_TOO_SMALL);
            return;
        }
        status = WdfRequestRetrieveOutputBuffer(request, sizeof(*st_out), (PVOID *)&st_out, NULL);
        if (NT_SUCCESS(status)) {
            WdfWaitLockAcquire(c->io_lock, NULL);
            dn_get_ce_status(&c->core, st_out);
            WdfWaitLockRelease(c->io_lock);
            info = sizeof(*st_out);
        }
        WdfRequestCompleteWithInformation(request, status, info);
        return;
    }

    WdfRequestComplete(request, STATUS_INVALID_DEVICE_REQUEST);
}

static VOID DnControlCleanup(WDFOBJECT object) {
    WDFDEVICE parent = DnControlContext(object)->parent;
    if (parent)
        WdfObjectDereference(parent);
}

static VOID StopPollThread(DN_KM_CONTEXT *c) {
    InterlockedExchange(&c->stopping, 1);
    KeSetEvent(&c->poll_wake, IO_NO_INCREMENT, FALSE);
    if (c->poll_thread) {
        KeWaitForSingleObject(c->poll_thread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(c->poll_thread);
        c->poll_thread = NULL;
    }
}

static VOID DestroyControlDevice(DN_KM_CONTEXT *c) {
    /* Also covers partial Add/D0Entry failure paths before normal D0Exit. */
    StopPollThread(c);
    if (c->control_device) {
        WDFQUEUE q = WdfDeviceGetDefaultQueue(c->control_device);
        if (q)
            WdfIoQueuePurgeSynchronously(q);
        /* Drain forwarded reads and cancellation callbacks before deleting their owner. */
        if (c->pending_reads)
            WdfIoQueuePurgeSynchronously(c->pending_reads);
        WdfObjectDelete(c->control_device);
        c->pending_reads = NULL;
        c->control_device = NULL;
    }
}

static NTSTATUS CreateControlDevice(WDFDRIVER driver, WDFDEVICE parent, DN_KM_CONTEXT *c) {
    /* Allow SYSTEM (SY), Administrators (BA), and LocalService (LS = WUDFHost.exe UMDF NfcCx!) */
    DECLARE_CONST_UNICODE_STRING(sddl, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)(A;;GA;;;LS)(A;;GR;;;AU)");
    DECLARE_CONST_UNICODE_STRING(nt_name, L"\\Device\\DadaNfcHw");
    DECLARE_CONST_UNICODE_STRING(dos_link, L"\\DosDevices\\DadaNfcHw");

    PWDFDEVICE_INIT init = WdfControlDeviceInitAllocate(driver, &sddl);
    if (!init)
        return STATUS_INSUFFICIENT_RESOURCES;
    WdfDeviceInitSetIoType(init, WdfDeviceIoBuffered);
    WdfDeviceInitSetExclusive(init, FALSE);

    NTSTATUS status = WdfDeviceInitAssignName(init, &nt_name);
    if (!NT_SUCCESS(status)) {
        WdfDeviceInitFree(init);
        return status;
    }

    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, DN_CONTROL_CONTEXT);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    attrs.EvtCleanupCallback = DnControlCleanup;

    WDFDEVICE ctrl = NULL;
    status = WdfDeviceCreate(&init, &attrs, &ctrl);
    if (!NT_SUCCESS(status)) {
        if (init)
            WdfDeviceInitFree(init);
        return status;
    }
    WdfObjectReference(parent);
    DnControlContext(ctrl)->parent = parent;
    c->control_device = ctrl;

    status = WdfDeviceCreateSymbolicLink(ctrl, &dos_link);
    if (!NT_SUCCESS(status))
        return status;

    WDF_IO_QUEUE_CONFIG qcfg;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qcfg, WdfIoQueueDispatchParallel);
    qcfg.PowerManaged = WdfFalse;
    qcfg.EvtIoDeviceControl = DnControlIoctl;

    WDF_OBJECT_ATTRIBUTES qattrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&qattrs);
    qattrs.ExecutionLevel = WdfExecutionLevelPassive;
    status = WdfIoQueueCreate(ctrl, &qcfg, &qattrs, WDF_NO_HANDLE);
    if (!NT_SUCCESS(status))
        return status;

    WDF_IO_QUEUE_CONFIG rqcfg;
    WDF_IO_QUEUE_CONFIG_INIT(&rqcfg, WdfIoQueueDispatchManual);
    rqcfg.PowerManaged = WdfFalse;
    rqcfg.EvtIoCanceledOnQueue = DnReadCanceledOnQueue;
    /* Forwarded reads must stay on the same WDFDEVICE as the default queue. */
    status = WdfIoQueueCreate(ctrl, &rqcfg, WDF_NO_OBJECT_ATTRIBUTES, &c->pending_reads);
    if (!NT_SUCCESS(status))
        return status;

    WdfControlFinishInitializing(ctrl);
    return STATUS_SUCCESS;
}

static NTSTATUS DnKmPrepare(WDFDEVICE device, WDFCMRESLIST raw, WDFCMRESLIST translated) {
    UNREFERENCED_PARAMETER(raw);
    UNREFERENCED_PARAMETER(translated);
    DN_KM_CONTEXT *c = DnKmContext(device);
    NTSTATUS st = DnHardwareMap(c);
    if (!NT_SUCCESS(st))
        DnRecordProbe(c, st);
    return st;
}

static NTSTATUS DnKmRelease(WDFDEVICE device, WDFCMRESLIST resources) {
    UNREFERENCED_PARAMETER(resources);
    DN_KM_CONTEXT *c = DnKmContext(device);
    DnHardwareUnmap(c);
    return STATUS_SUCCESS;
}

static NTSTATUS DnKmStart(WDFDEVICE device, WDF_POWER_DEVICE_STATE previous) {
    UNREFERENCED_PARAMETER(previous);
    DN_KM_CONTEXT *c = DnKmContext(device);

    /* Never touch hardware MMIO automatically inside D0Entry; power on only on IOCTL demand */
    /* Do not admit sessions/reads until both creation and thread tracking succeed. */
    WdfWaitLockAcquire(c->io_lock, NULL);
    InterlockedExchange(&c->stopping, 0);
    if (!c->poll_thread) {
        HANDLE h = NULL;
        PKTHREAD thread = NULL;
        OBJECT_ATTRIBUTES thread_attrs;
        InitializeObjectAttributes(&thread_attrs, NULL, OBJ_KERNEL_HANDLE, NULL, NULL);
        NTSTATUS st = PsCreateSystemThread(&h, THREAD_ALL_ACCESS, &thread_attrs, NULL, NULL, PollWorkerThread, c);
        if (!NT_SUCCESS(st)) {
            InterlockedExchange(&c->stopping, 1);
            WdfWaitLockRelease(c->io_lock);
            DnRecordProbe(c, st);
            return st;
        }
        st = ObReferenceObjectByHandle(h, THREAD_ALL_ACCESS, *PsThreadType, KernelMode, (PVOID *)&thread, NULL);
        if (!NT_SUCCESS(st)) {
            InterlockedExchange(&c->stopping, 1);
            KeSetEvent(&c->poll_wake, IO_NO_INCREMENT, FALSE);
            WdfWaitLockRelease(c->io_lock);
            /* The handle still owns the thread even when object referencing fails. */
            (void)ZwWaitForSingleObject(h, FALSE, NULL);
            ZwClose(h);
            DnRecordProbe(c, st);
            return st;
        }
        c->poll_thread = thread;
        ZwClose(h);
    }
    WdfWaitLockRelease(c->io_lock);

    DnRecordProbe(c, STATUS_SUCCESS);
    return STATUS_SUCCESS;
}

static NTSTATUS DnKmStop(WDFDEVICE device, WDF_POWER_DEVICE_STATE target) {
    UNREFERENCED_PARAMETER(target);
    DN_KM_CONTEXT *c = DnKmContext(device);
    StopPollThread(c);
    WdfWaitLockAcquire(c->io_lock, NULL);
    dn_close(&c->core);
    DnHardwarePowerOff(c);
    PurgePendingReads(c);
    WdfWaitLockRelease(c->io_lock);
    return STATUS_SUCCESS;
}

static VOID DnKmCleanup(WDFOBJECT object) {
    DN_KM_CONTEXT *c = DnKmContext(object);
    DestroyControlDevice(c);
}

static NTSTATUS DnKmAdd(WDFDRIVER driver, PWDFDEVICE_INIT init) {
    WdfDeviceInitSetDeviceType(init, FILE_DEVICE_UNKNOWN);
    WdfDeviceInitSetCharacteristics(init, FILE_AUTOGENERATED_DEVICE_NAME, TRUE);

    WDF_PNPPOWER_EVENT_CALLBACKS pnp;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnp);
    pnp.EvtDevicePrepareHardware = DnKmPrepare;
    pnp.EvtDeviceReleaseHardware = DnKmRelease;
    pnp.EvtDeviceD0Entry = DnKmStart;
    pnp.EvtDeviceD0Exit = DnKmStop;
    WdfDeviceInitSetPnpPowerEventCallbacks(init, &pnp);

    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, DN_KM_CONTEXT);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    attrs.EvtCleanupCallback = DnKmCleanup;

    WDFDEVICE device = NULL;
    NTSTATUS st = WdfDeviceCreate(&init, &attrs, &device);
    if (!NT_SUCCESS(st))
        return st;

    DN_KM_CONTEXT *c = DnKmContext(device);
    c->device = device;
    c->stopping = 1;
    KeInitializeEvent(&c->poll_wake, SynchronizationEvent, FALSE);

    DN_IO io;
    DnBindIo(c, &io);
    dn_core_init(&c->core, &io);

    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ParentObject = device;
    st = WdfWaitLockCreate(&attrs, &c->io_lock);
    if (!NT_SUCCESS(st))
        return st;

    return CreateControlDevice(driver, device, c);
}

__declspec(safebuffers) NTSTATUS DadaNfcHwEntry(PDRIVER_OBJECT object, PUNICODE_STRING path) {
    __security_init_cookie();
    return FxDriverEntry(object, path);
}

NTSTATUS DriverEntry(PDRIVER_OBJECT object, PUNICODE_STRING path) {
    WDF_DRIVER_CONFIG config;
    WDF_DRIVER_CONFIG_INIT(&config, DnKmAdd);
    return WdfDriverCreate(object, path, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}

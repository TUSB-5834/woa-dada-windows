/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "haptics.h"

DRIVER_INITIALIZE DriverEntry;
DRIVER_INITIALIZE DadaHapticsEntry;
DRIVER_INITIALIZE FxDriverEntry;
void __security_init_cookie(void);

static EVT_WDF_DRIVER_DEVICE_ADD DhAdd;
static EVT_WDF_DEVICE_PREPARE_HARDWARE DhPrepare;
static EVT_WDF_DEVICE_RELEASE_HARDWARE DhRelease;
static EVT_WDF_DEVICE_D0_ENTRY DhStart;
static EVT_WDF_DEVICE_D0_EXIT DhStop;
static EVT_WDF_OBJECT_CONTEXT_CLEANUP DhCleanup;
static EVT_WDF_OBJECT_CONTEXT_CLEANUP DhControlCleanup;
static EVT_WDF_TIMER DhTimerTick;
static EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL DhControlIoctl;
static EVT_VHF_ASYNC_OPERATION DhVhfGetFeature;
static EVT_VHF_ASYNC_OPERATION DhVhfSetFeature;
static EVT_VHF_ASYNC_OPERATION DhVhfWriteReport;

/* GUID_CONSOLE_DISPLAY_STATE {6FE69556-704A-47A0-8F24-C28D936FDA47} */
static const GUID kDisplayStateGuid = {
    0x6fe69556, 0x704a, 0x47a0, { 0x8f, 0x24, 0xc2, 0x8d, 0x93, 0x6f, 0xda, 0x47 }
};

static ULONGLONG NowMs(void) {
    return KeQueryInterruptTime() / 10000ULL;
}

static NTSTATUS MapCoreErr(int rc) {
    switch (rc) {
    case DH_OK:          return STATUS_SUCCESS;
    case DH_ERR_INVALID: return STATUS_INVALID_PARAMETER;
    case DH_ERR_IO:      return STATUS_IO_DEVICE_ERROR;
    case DH_ERR_UNSUP:   return STATUS_NOT_SUPPORTED;
    case DH_ERR_BUSY:    return STATUS_DEVICE_BUSY;
    case DH_ERR_OFF:     return STATUS_DEVICE_NOT_READY;
    case DH_ERR_TIMEOUT: return STATUS_IO_TIMEOUT;
    default:             return STATUS_UNSUCCESSFUL;
    }
}

static VOID ArmTimerIfNeeded(DH_CONTEXT *c, uint32_t next_delay_ms) {
    if (next_delay_ms > 0u && c->core.online)
        WdfTimerStart(c->timer, WDF_REL_TIMEOUT_IN_MS(next_delay_ms));
}

static VOID LoadRegistryConfig(DH_CONTEXT *c) {
    WDFKEY key;
    if (NT_SUCCESS(WdfDriverOpenParametersRegistryKey(WdfGetDriver(), KEY_QUERY_VALUE,
                                                      WDF_NO_OBJECT_ATTRIBUTES, &key))) {
        DECLARE_CONST_UNICODE_STRING(mask_name, L"FeedbackMask");
        DECLARE_CONST_UNICODE_STRING(int_name, L"IntensityPercent");
        ULONG mask = c->core.feedback_mask;
        ULONG intensity = c->core.intensity_percent;
        if (NT_SUCCESS(WdfRegistryQueryULong(key, &mask_name, &mask)))
            mask &= DADA_HAPTICS_FB_ALL;
        if (NT_SUCCESS(WdfRegistryQueryULong(key, &int_name, &intensity))) {
            if (intensity < 10u)
                intensity = 10u;
            if (intensity > 100u)
                intensity = 100u;
        }
        (void)dh_set_config(&c->core, mask, intensity);
        WdfRegistryClose(key);
    }
}

static VOID SaveRegistryConfig(const DH_CONTEXT *c) {
    WDFKEY key;
    if (NT_SUCCESS(WdfDriverOpenParametersRegistryKey(WdfGetDriver(), KEY_SET_VALUE,
                                                      WDF_NO_OBJECT_ATTRIBUTES, &key))) {
        DECLARE_CONST_UNICODE_STRING(mask_name, L"FeedbackMask");
        DECLARE_CONST_UNICODE_STRING(int_name, L"IntensityPercent");
        WdfRegistryAssignULong(key, &mask_name, c->core.feedback_mask);
        WdfRegistryAssignULong(key, &int_name, c->core.intensity_percent);
        WdfRegistryClose(key);
    }
}

static NTSTATUS DhDisplayCallback(LPCGUID setting, PVOID value, ULONG bytes, PVOID context) {
    if (!setting || !value || bytes != sizeof(ULONG) || !context)
        return STATUS_INVALID_PARAMETER;
    WDFDEVICE device = (WDFDEVICE)context;
    DH_CONTEXT *c = DhContext(device);
    int on = (*(const ULONG UNALIGNED *)value) != 0u;
    uint32_t delay_ms = 0u;

    WdfWaitLockAcquire(c->lock, NULL);
    (void)dh_set_display(&c->core, on, NowMs(), &delay_ms);
    if (!on)
        WdfTimerStop(c->timer, FALSE);
    ArmTimerIfNeeded(c, delay_ms);
    WdfWaitLockRelease(c->lock);
    return STATUS_SUCCESS;
}

static VOID DhTimerTick(WDFTIMER timer) {
    DH_CONTEXT *c = DhContext(WdfTimerGetParentObject(timer));
    uint32_t delay_ms = 0u;
    WdfWaitLockAcquire(c->lock, NULL);
    if (c->core.online) {
        (void)dh_tick(&c->core, NowMs(), &delay_ms);
        ArmTimerIfNeeded(c, delay_ms);
    }
    WdfWaitLockRelease(c->lock);
}

static VOID FillFullSnapshot(DH_CONTEXT *c, DADA_HAPTICS_SNAPSHOT *out) {
    dh_fill_snapshot(&c->core, out);
    out->spmi_version = c->spmi_version;
    out->cfg_apid = c->apid[0];
    out->ptn_apid = c->apid[1];
    out->cfg_irq_owner = c->irq_owner[0];
    out->ptn_irq_owner = c->irq_owner[1];
}

static VOID DhControlIoctl(WDFQUEUE queue, WDFREQUEST request, size_t out_len, size_t in_len, ULONG code) {
    WDFDEVICE ctrl_dev = WdfIoQueueGetDevice(queue);
    DH_CONTEXT *c = DhContext(DhControlContext(ctrl_dev)->parent);
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    ULONG_PTR info = 0u;

    if (code == DADA_HAPTICS_SNAPSHOT_IOCTL) {
        if (in_len != 0u || out_len < sizeof(DADA_HAPTICS_SNAPSHOT)) {
            status = STATUS_BUFFER_TOO_SMALL;
        } else {
            DADA_HAPTICS_SNAPSHOT *snap = NULL;
            status = WdfRequestRetrieveOutputBuffer(request, sizeof(*snap), (PVOID *)&snap, NULL);
            if (NT_SUCCESS(status)) {
                WdfWaitLockAcquire(c->lock, NULL);
                FillFullSnapshot(c, snap);
                WdfWaitLockRelease(c->lock);
                info = sizeof(*snap);
            }
        }
    } else if (code == QH_PULSE) {
        if (in_len != sizeof(ULONG) || out_len != 0u) {
            status = STATUS_INVALID_PARAMETER;
        } else {
            ULONG *voltage_mv = NULL;
            status = WdfRequestRetrieveInputBuffer(request, sizeof(*voltage_mv), (PVOID *)&voltage_mv, NULL);
            if (NT_SUCCESS(status)) {
                uint32_t delay_ms = 0u;
                WdfWaitLockAcquire(c->lock, NULL);
                int rc = dh_pulse_mv(&c->core, *voltage_mv, 1u, DADA_HAPTICS_PLAY_SRC_USER, NowMs(), &delay_ms);
                ArmTimerIfNeeded(c, delay_ms);
                WdfWaitLockRelease(c->lock);
                status = MapCoreErr(rc);
            }
        }
    } else if (code == DADA_HAPTICS_PLAY_IOCTL) {
        if (in_len != sizeof(DADA_HAPTICS_PLAY_REQ) || out_len != 0u) {
            status = STATUS_INVALID_PARAMETER;
        } else {
            DADA_HAPTICS_PLAY_REQ *req = NULL;
            status = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
            if (NT_SUCCESS(status)) {
                uint32_t delay_ms = 0u;
                WdfWaitLockAcquire(c->lock, NULL);
                int rc = dh_play(&c->core, req, NowMs(), &delay_ms);
                ArmTimerIfNeeded(c, delay_ms);
                WdfWaitLockRelease(c->lock);
                status = MapCoreErr(rc);
            }
        }
    } else if (code == DADA_HAPTICS_STOP_IOCTL) {
        if (in_len != 0u || out_len != 0u) {
            status = STATUS_INVALID_PARAMETER;
        } else {
            uint32_t delay_ms = 0u;
            WdfWaitLockAcquire(c->lock, NULL);
            int rc = dh_request_stop(&c->core, NowMs(), &delay_ms);
            ArmTimerIfNeeded(c, delay_ms);
            WdfWaitLockRelease(c->lock);
            status = MapCoreErr(rc);
        }
    } else if (code == DADA_HAPTICS_CONFIG_IOCTL) {
        if (in_len != sizeof(DADA_HAPTICS_CONFIG_REQ) || out_len != 0u) {
            status = STATUS_INVALID_PARAMETER;
        } else {
            DADA_HAPTICS_CONFIG_REQ *cfg = NULL;
            status = WdfRequestRetrieveInputBuffer(request, sizeof(*cfg), (PVOID *)&cfg, NULL);
            if (NT_SUCCESS(status)) {
                if (cfg->size != sizeof(*cfg)) {
                    status = STATUS_INVALID_PARAMETER;
                } else {
                    WdfWaitLockAcquire(c->lock, NULL);
                    int rc = dh_set_config(&c->core, cfg->feedback_mask, cfg->intensity_percent);
                    if (rc == DH_OK)
                        SaveRegistryConfig(c);
                    WdfWaitLockRelease(c->lock);
                    status = MapCoreErr(rc);
                }
            }
        }
    }

    WdfRequestCompleteWithInformation(request, status, info);
}

static VOID DhVhfGetFeature(PVOID ctx, VHFOPERATIONHANDLE op, PVOID op_ctx, PHID_XFER_PACKET pkt) {
    UNREFERENCED_PARAMETER(op_ctx);
    DH_CONTEXT *c = (DH_CONTEXT *)ctx;
    NTSTATUS status = STATUS_INVALID_PARAMETER;
    if (pkt && pkt->reportBuffer && pkt->reportBufferLen > 0u) {
        size_t written = 0u;
        WdfWaitLockAcquire(c->lock, NULL);
        int rc = dh_hid_get_feature(&c->core, pkt->reportId, pkt->reportBuffer, pkt->reportBufferLen, &written);
        WdfWaitLockRelease(c->lock);
        if (rc == DH_OK)
            pkt->reportBufferLen = (ULONG)written;
        status = MapCoreErr(rc);
    }
    VhfAsyncOperationComplete(op, status);
}

static VOID DhVhfSetFeature(PVOID ctx, VHFOPERATIONHANDLE op, PVOID op_ctx, PHID_XFER_PACKET pkt) {
    UNREFERENCED_PARAMETER(op_ctx);
    DH_CONTEXT *c = (DH_CONTEXT *)ctx;
    NTSTATUS status = STATUS_INVALID_PARAMETER;
    if (pkt && pkt->reportBuffer && pkt->reportBufferLen > 0u) {
        uint32_t delay_ms = 0u;
        WdfWaitLockAcquire(c->lock, NULL);
        int rc = dh_hid_set_feature(&c->core, pkt->reportId, pkt->reportBuffer, pkt->reportBufferLen, NowMs(), &delay_ms);
        ArmTimerIfNeeded(c, delay_ms);
        WdfWaitLockRelease(c->lock);
        status = MapCoreErr(rc);
    }
    VhfAsyncOperationComplete(op, status);
}

static VOID DhVhfWriteReport(PVOID ctx, VHFOPERATIONHANDLE op, PVOID op_ctx, PHID_XFER_PACKET pkt) {
    UNREFERENCED_PARAMETER(op_ctx);
    DH_CONTEXT *c = (DH_CONTEXT *)ctx;
    NTSTATUS status = STATUS_INVALID_PARAMETER;
    if (pkt && pkt->reportBuffer && pkt->reportBufferLen > 0u) {
        uint32_t delay_ms = 0u;
        WdfWaitLockAcquire(c->lock, NULL);
        int rc = dh_hid_write_report(&c->core, pkt->reportId, pkt->reportBuffer, pkt->reportBufferLen, NowMs(), &delay_ms);
        ArmTimerIfNeeded(c, delay_ms);
        WdfWaitLockRelease(c->lock);
        status = MapCoreErr(rc);
    }
    VhfAsyncOperationComplete(op, status);
}

static VOID DhControlCleanup(WDFOBJECT object) {
    WDFDEVICE parent = DhControlContext(object)->parent;
    if (parent)
        WdfObjectDereference(parent);
}

static VOID DestroyControlDevice(DH_CONTEXT *c) {
    if (c->control_device) {
        DECLARE_CONST_UNICODE_STRING(dada_link, L"\\DosDevices\\DadaHaptics");
        (VOID)IoDeleteSymbolicLink((PUNICODE_STRING)&dada_link);
        WDFQUEUE q = WdfDeviceGetDefaultQueue(c->control_device);
        if (q)
            WdfIoQueuePurgeSynchronously(q);
        WdfObjectDelete(c->control_device);
        c->control_device = NULL;
    }
}

static NTSTATUS CreateControlDevice(WDFDRIVER driver, WDFDEVICE parent, DH_CONTEXT *c) {
    DECLARE_CONST_UNICODE_STRING(sddl, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)(A;;GR;;;AU)");
    DECLARE_CONST_UNICODE_STRING(nt_name, L"\\Device\\QcomHaptics");
    DECLARE_CONST_UNICODE_STRING(qcom_link, L"\\DosDevices\\QcomHaptics");
    DECLARE_CONST_UNICODE_STRING(dada_link, L"\\DosDevices\\DadaHaptics");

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
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, DH_CONTROL_CONTEXT);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    attrs.EvtCleanupCallback = DhControlCleanup;

    WDFDEVICE ctrl = NULL;
    status = WdfDeviceCreate(&init, &attrs, &ctrl);
    if (!NT_SUCCESS(status)) {
        if (init)
            WdfDeviceInitFree(init);
        return status;
    }
    WdfObjectReference(parent);
    DhControlContext(ctrl)->parent = parent;
    c->control_device = ctrl;

    status = WdfDeviceCreateSymbolicLink(ctrl, &qcom_link);
    if (!NT_SUCCESS(status))
        return status;

    status = IoCreateSymbolicLink((PUNICODE_STRING)&dada_link, (PUNICODE_STRING)&nt_name);
    if (!NT_SUCCESS(status) && status != STATUS_OBJECT_NAME_COLLISION)
        return status;

    WDF_IO_QUEUE_CONFIG qcfg;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qcfg, WdfIoQueueDispatchSequential);
    qcfg.PowerManaged = WdfFalse;
    qcfg.EvtIoDeviceControl = DhControlIoctl;
    status = WdfIoQueueCreate(ctrl, &qcfg, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
    if (!NT_SUCCESS(status))
        return status;

    WdfControlFinishInitializing(ctrl);
    return STATUS_SUCCESS;
}

static NTSTATUS DhPrepare(WDFDEVICE device, WDFCMRESLIST raw, WDFCMRESLIST translated) {
    UNREFERENCED_PARAMETER(raw);
    UNREFERENCED_PARAMETER(translated);
    DH_CONTEXT *c = DhContext(device);
    NTSTATUS status = DhHardwareMap(c);
    if (!NT_SUCCESS(status)) {
        DhRecordProbe(c, status);
        return status;
    }
    DhHardwareDisableIrqs(c);
    status = PoRegisterPowerSettingCallback(
        WdfDeviceWdmGetDeviceObject(device),
        &kDisplayStateGuid,
        DhDisplayCallback,
        device,
        &c->display_callback);
    if (!NT_SUCCESS(status)) {
        DhHardwareUnmap(c);
        DhRecordProbe(c, status);
        return status;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DhRelease(WDFDEVICE device, WDFCMRESLIST resources) {
    UNREFERENCED_PARAMETER(resources);
    DH_CONTEXT *c = DhContext(device);
    if (c->display_callback) {
        PoUnregisterPowerSettingCallback(c->display_callback);
        c->display_callback = NULL;
    }
    DhHardwareUnmap(c);
    return STATUS_SUCCESS;
}

static NTSTATUS DhStart(WDFDEVICE device, WDF_POWER_DEVICE_STATE previous) {
    UNREFERENCED_PARAMETER(previous);
    DH_CONTEXT *c = DhContext(device);
    DH_IO io;
    DhBindIo(c, &io);

    WdfWaitLockAcquire(c->lock, NULL);
    DhHardwareDisableIrqs(c);
    int rc = dh_probe_and_init(&c->core, &io);
    WdfWaitLockRelease(c->lock);

    NTSTATUS status = MapCoreErr(rc);
    if (!NT_SUCCESS(status)) {
        DhRecordProbe(c, status);
        return status;
    }

    if (!c->vhf_started) {
        status = VhfStart(c->vhf);
        if (!NT_SUCCESS(status)) {
            WdfWaitLockAcquire(c->lock, NULL);
            c->core.online = 0u;
            (void)dh_stop_sync(&c->core);
            WdfWaitLockRelease(c->lock);
            DhRecordProbe(c, status);
            return status;
        }
        c->vhf_started = TRUE;
    }

    DhRecordProbe(c, STATUS_SUCCESS);
    return STATUS_SUCCESS;
}

static NTSTATUS DhStop(WDFDEVICE device, WDF_POWER_DEVICE_STATE target) {
    UNREFERENCED_PARAMETER(target);
    DH_CONTEXT *c = DhContext(device);
    WdfTimerStop(c->timer, TRUE);
    WdfWaitLockAcquire(c->lock, NULL);
    c->core.online = 0u;
    (void)dh_stop_sync(&c->core);
    WdfWaitLockRelease(c->lock);
    return STATUS_SUCCESS;
}

static VOID DhCleanup(WDFOBJECT object) {
    DH_CONTEXT *c = DhContext(object);
    DestroyControlDevice(c);
    if (c->vhf) {
        VhfDelete(c->vhf, TRUE);
        c->vhf = NULL;
    }
}

static NTSTATUS DhAdd(WDFDRIVER driver, PWDFDEVICE_INIT init) {
    WdfDeviceInitSetDeviceType(init, FILE_DEVICE_UNKNOWN);
    WdfDeviceInitSetCharacteristics(init, FILE_AUTOGENERATED_DEVICE_NAME, TRUE);

    WDF_PNPPOWER_EVENT_CALLBACKS pnp;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnp);
    pnp.EvtDevicePrepareHardware = DhPrepare;
    pnp.EvtDeviceReleaseHardware = DhRelease;
    pnp.EvtDeviceD0Entry = DhStart;
    pnp.EvtDeviceD0Exit = DhStop;
    WdfDeviceInitSetPnpPowerEventCallbacks(init, &pnp);

    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, DH_CONTEXT);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    attrs.EvtCleanupCallback = DhCleanup;

    WDFDEVICE device = NULL;
    NTSTATUS status = WdfDeviceCreate(&init, &attrs, &device);
    if (!NT_SUCCESS(status))
        return status;

    DH_CONTEXT *c = DhContext(device);
    c->device = device;
    dh_core_defaults(&c->core);
    LoadRegistryConfig(c);

    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ParentObject = device;
    status = WdfWaitLockCreate(&attrs, &c->lock);
    if (!NT_SUCCESS(status))
        return status;

    WDF_TIMER_CONFIG tcfg;
    WDF_TIMER_CONFIG_INIT(&tcfg, DhTimerTick);
    tcfg.UseHighResolutionTimer = TRUE;
    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ParentObject = device;
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    status = WdfTimerCreate(&tcfg, &attrs, &c->timer);
    if (!NT_SUCCESS(status))
        return status;

    VHF_CONFIG vcfg;
    VHF_CONFIG_INIT(&vcfg, WdfDeviceWdmGetDeviceObject(device),
                    (USHORT)g_dh_hid_report_descriptor_size,
                    (PUCHAR)g_dh_hid_report_descriptor);
    vcfg.VhfClientContext = c;
    vcfg.VendorID = 0x17cbu;
    vcfg.ProductID = 0x8755u;
    vcfg.VersionNumber = 0x0100u;
    vcfg.EvtVhfAsyncOperationGetFeature = DhVhfGetFeature;
    vcfg.EvtVhfAsyncOperationSetFeature = DhVhfSetFeature;
    vcfg.EvtVhfAsyncOperationWriteReport = DhVhfWriteReport;
    status = VhfCreate(&vcfg, &c->vhf);
    if (!NT_SUCCESS(status))
        return status;

    return CreateControlDevice(driver, device, c);
}

__declspec(safebuffers) NTSTATUS DadaHapticsEntry(PDRIVER_OBJECT object, PUNICODE_STRING path) {
    __security_init_cookie();
    return FxDriverEntry(object, path);
}

NTSTATUS DriverEntry(PDRIVER_OBJECT object, PUNICODE_STRING path) {
    WDF_DRIVER_CONFIG config;
    WDF_DRIVER_CONFIG_INIT(&config, DhAdd);
    return WdfDriverCreate(object, path, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}

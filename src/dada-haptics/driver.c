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
static EVT_WDF_IO_QUEUE_IO_INTERNAL_DEVICE_CONTROL DhHidInternalIoctl;

/* GUID_CONSOLE_DISPLAY_STATE {6FE69556-704A-47A0-8F24-C28D936FDA47} */
static const GUID kDisplayStateGuid = {
    0x6fe69556, 0x704a, 0x47a0, { 0x8f, 0x24, 0xc2, 0x8d, 0x93, 0x6f, 0xda, 0x47 }
};

static const HID_DEVICE_ATTRIBUTES kHidAttributes = {
    sizeof(HID_DEVICE_ATTRIBUTES),
    0x17cbu,
    0x8755u,
    0x0200u,
    { 0 }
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

static NTSTATUS CopyOut(WDFREQUEST request, const VOID *data, size_t size) {
    WDFMEMORY memory;
    NTSTATUS status = WdfRequestRetrieveOutputMemory(request, &memory);
    if (NT_SUCCESS(status))
        status = WdfMemoryCopyFromBuffer(memory, 0u, (PVOID)data, size);
    if (NT_SUCCESS(status))
        WdfRequestSetInformation(request, size);
    return status;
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
        DECLARE_CONST_UNICODE_STRING(tlra_name, L"CalibratedTlraUs");
        DECLARE_CONST_UNICODE_STRING(rccal_name, L"RcClkCalCount");
        ULONG mask = c->core.feedback_mask;
        ULONG intensity = c->core.intensity_percent;
        ULONG cal_tlra = 0u;
        ULONG rc_cal = 0u;
        if (NT_SUCCESS(WdfRegistryQueryULong(key, &mask_name, &mask)))
            mask &= DADA_HAPTICS_FB_ALL;
        if (NT_SUCCESS(WdfRegistryQueryULong(key, &int_name, &intensity))) {
            if (intensity < 10u)
                intensity = 10u;
            if (intensity > 100u)
                intensity = 100u;
        }
        (void)dh_set_config(&c->core, mask, intensity);
        if (NT_SUCCESS(WdfRegistryQueryULong(key, &tlra_name, &cal_tlra)) ||
            NT_SUCCESS(WdfRegistryQueryULong(key, &rccal_name, &rc_cal))) {
            (void)WdfRegistryQueryULong(key, &rccal_name, &rc_cal);
            dh_seed_calibration(&c->core, cal_tlra, rc_cal);
        }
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

static VOID SaveRegistryCalibration(const DH_CONTEXT *c) {
    WDFKEY key;
    if (NT_SUCCESS(WdfDriverOpenParametersRegistryKey(WdfGetDriver(), KEY_SET_VALUE,
                                                      WDF_NO_OBJECT_ATTRIBUTES, &key))) {
        DECLARE_CONST_UNICODE_STRING(tlra_name, L"CalibratedTlraUs");
        DECLARE_CONST_UNICODE_STRING(rccal_name, L"RcClkCalCount");
        WdfRegistryAssignULong(key, &tlra_name, c->core.lra_period_us);
        WdfRegistryAssignULong(key, &rccal_name, c->core.rc_clk_cal_count);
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
    out->cfg_apid = c->apid[DH_MOD_CFG];
    out->ptn_apid = c->apid[DH_MOD_PTN];
    out->cfg_irq_owner = c->irq_owner[DH_MOD_CFG];
    out->ptn_irq_owner = c->irq_owner[DH_MOD_PTN];
}

static VOID FillFullExtSnapshot(DH_CONTEXT *c, DADA_HAPTICS_EXT_SNAPSHOT *out) {
    dh_fill_ext_snapshot(&c->core, out);
    out->hboost_apid = c->apid[DH_MOD_HBOOST];
    out->sdam_apid = c->apid[DH_MOD_SDAM];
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
    } else if (code == DADA_HAPTICS_EXT_SNAPSHOT_IOCTL) {
        if (in_len != 0u || out_len < sizeof(DADA_HAPTICS_EXT_SNAPSHOT)) {
            status = STATUS_BUFFER_TOO_SMALL;
        } else {
            DADA_HAPTICS_EXT_SNAPSHOT *ext = NULL;
            status = WdfRequestRetrieveOutputBuffer(request, sizeof(*ext), (PVOID *)&ext, NULL);
            if (NT_SUCCESS(status)) {
                WdfWaitLockAcquire(c->lock, NULL);
                FillFullExtSnapshot(c, ext);
                WdfWaitLockRelease(c->lock);
                info = sizeof(*ext);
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
    } else if (code == DADA_HAPTICS_FIFO_IOCTL) {
        if (in_len != sizeof(DADA_HAPTICS_FIFO_REQ) || out_len != 0u) {
            status = STATUS_INVALID_PARAMETER;
        } else {
            DADA_HAPTICS_FIFO_REQ *req = NULL;
            status = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
            if (NT_SUCCESS(status)) {
                uint32_t delay_ms = 0u;
                WdfWaitLockAcquire(c->lock, NULL);
                int rc = dh_play_fifo(&c->core, req, NowMs(), &delay_ms);
                ArmTimerIfNeeded(c, delay_ms);
                WdfWaitLockRelease(c->lock);
                status = MapCoreErr(rc);
            }
        }
    } else if (code == DADA_HAPTICS_CALIBRATE_IOCTL) {
        if ((in_len != 0u && in_len != sizeof(ULONG)) || out_len < sizeof(DADA_HAPTICS_CAL_RESULT)) {
            status = STATUS_INVALID_PARAMETER;
        } else {
            ULONG cal_flags = 0u;
            if (in_len == sizeof(ULONG)) {
                ULONG *in_flags = NULL;
                status = WdfRequestRetrieveInputBuffer(request, sizeof(*in_flags), (PVOID *)&in_flags, NULL);
                if (NT_SUCCESS(status))
                    cal_flags = *in_flags;
            } else {
                status = STATUS_SUCCESS;
            }
            if (NT_SUCCESS(status)) {
                DADA_HAPTICS_CAL_RESULT *res = NULL;
                status = WdfRequestRetrieveOutputBuffer(request, sizeof(*res), (PVOID *)&res, NULL);
                if (NT_SUCCESS(status)) {
                    WdfTimerStop(c->timer, TRUE);
                    WdfWaitLockAcquire(c->lock, NULL);
                    int rc = dh_calibrate_f0(&c->core, cal_flags, res);
                    if (rc == DH_OK) {
                        c->core.reg_tlra_us = c->core.lra_period_us;
                        SaveRegistryCalibration(c);
                    }
                    WdfWaitLockRelease(c->lock);
                    info = sizeof(*res);
                    status = (rc == DH_OK || rc == DH_ERR_UNSUP) ? STATUS_SUCCESS : MapCoreErr(rc);
                }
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

static VOID DhHidInternalIoctl(WDFQUEUE queue, WDFREQUEST request, size_t out_len, size_t in_len, ULONG code) {
    DH_CONTEXT *c = DhContext(WdfIoQueueGetDevice(queue));
    NTSTATUS status = STATUS_NOT_SUPPORTED;

    switch (code) {
    case IOCTL_HID_GET_DEVICE_DESCRIPTOR: {
        HID_DESCRIPTOR desc = {
            sizeof(HID_DESCRIPTOR),
            HID_HID_DESCRIPTOR_TYPE,
            0x0111u,
            0u,
            1u,
            { { HID_REPORT_DESCRIPTOR_TYPE, (USHORT)g_dh_hid_report_descriptor_size } }
        };
        status = CopyOut(request, &desc, sizeof(desc));
        break;
    }
    case IOCTL_HID_GET_DEVICE_ATTRIBUTES:
        status = CopyOut(request, &kHidAttributes, sizeof(kHidAttributes));
        break;
    case IOCTL_HID_GET_REPORT_DESCRIPTOR:
        status = CopyOut(request, g_dh_hid_report_descriptor, g_dh_hid_report_descriptor_size);
        break;
    case IOCTL_HID_READ_REPORT:
        status = WdfRequestForwardToIoQueue(request, c->reads);
        if (NT_SUCCESS(status))
            return;
        break;
    case IOCTL_HID_GET_FEATURE: {
        PHID_XFER_PACKET p = (PHID_XFER_PACKET)WdfRequestWdmGetIrp(request)->UserBuffer;
        if (out_len < sizeof(HID_XFER_PACKET) || !p || !p->reportBuffer || p->reportBufferLen == 0u) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        size_t written = 0u;
        WdfWaitLockAcquire(c->lock, NULL);
        int rc = dh_hid_get_feature(&c->core, p->reportId, p->reportBuffer, p->reportBufferLen, &written);
        WdfWaitLockRelease(c->lock);
        if (rc == DH_OK)
            WdfRequestSetInformation(request, written);
        status = MapCoreErr(rc);
        break;
    }
    case IOCTL_HID_SET_FEATURE: {
        PHID_XFER_PACKET p = (PHID_XFER_PACKET)WdfRequestWdmGetIrp(request)->UserBuffer;
        if (in_len < sizeof(HID_XFER_PACKET) || !p || !p->reportBuffer || p->reportBufferLen == 0u) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        uint32_t delay_ms = 0u;
        WdfWaitLockAcquire(c->lock, NULL);
        int rc = dh_hid_set_feature(&c->core, p->reportId, p->reportBuffer, p->reportBufferLen, NowMs(), &delay_ms);
        ArmTimerIfNeeded(c, delay_ms);
        WdfWaitLockRelease(c->lock);
        status = MapCoreErr(rc);
        break;
    }
    case IOCTL_HID_WRITE_REPORT:
    case IOCTL_HID_SET_OUTPUT_REPORT: {
        PHID_XFER_PACKET p = (PHID_XFER_PACKET)WdfRequestWdmGetIrp(request)->UserBuffer;
        if (in_len < sizeof(HID_XFER_PACKET) || !p || !p->reportBuffer || p->reportBufferLen == 0u) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        uint32_t delay_ms = 0u;
        WdfWaitLockAcquire(c->lock, NULL);
        int rc = dh_hid_write_report(&c->core, p->reportId, p->reportBuffer, p->reportBufferLen, NowMs(), &delay_ms);
        ArmTimerIfNeeded(c, delay_ms);
        WdfWaitLockRelease(c->lock);
        if (rc == DH_OK)
            WdfRequestSetInformation(request, p->reportBufferLen);
        status = MapCoreErr(rc);
        break;
    }
    case IOCTL_HID_GET_STRING: {
        WDF_REQUEST_PARAMETERS params;
        WDF_REQUEST_PARAMETERS_INIT(&params);
        WdfRequestGetParameters(request, &params);
        ULONG str_id = PtrToUlong(params.Parameters.DeviceIoControl.Type3InputBuffer) & 0xffffu;
        static const WCHAR kVendor[] = L"Xiaomi";
        static const WCHAR kProduct[] = L"Xiaomi 15 Simple Haptics Controller";
        static const WCHAR kSerial[] = L"DADAHAPTICS";
        status = (str_id == HID_STRING_ID_IMANUFACTURER) ? CopyOut(request, kVendor, sizeof(kVendor))
               : (str_id == HID_STRING_ID_IPRODUCT)      ? CopyOut(request, kProduct, sizeof(kProduct))
               : (str_id == HID_STRING_ID_ISERIALNUMBER) ? CopyOut(request, kSerial, sizeof(kSerial))
                                                         : STATUS_NOT_SUPPORTED;
        break;
    }
    default:
        status = STATUS_NOT_SUPPORTED;
        break;
    }

    WdfRequestComplete(request, status);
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
    if (c->control_device) {
        WDFQUEUE q = WdfDeviceGetDefaultQueue(c->control_device);
        if (q)
            WdfIoQueueStart(q);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DhRelease(WDFDEVICE device, WDFCMRESLIST resources) {
    UNREFERENCED_PARAMETER(resources);
    DH_CONTEXT *c = DhContext(device);
    if (c->control_device) {
        WDFQUEUE q = WdfDeviceGetDefaultQueue(c->control_device);
        if (q)
            WdfIoQueueStopSynchronously(q);
    }
    if (c->reads)
        WdfIoQueuePurgeSynchronously(c->reads);
    if (c->display_callback) {
        PoUnregisterPowerSettingCallback(c->display_callback);
        c->display_callback = NULL;
    }
    WdfWaitLockAcquire(c->lock, NULL);
    c->core.online = 0u;
    DhHardwareUnmap(c);
    WdfWaitLockRelease(c->lock);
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
    if (NT_SUCCESS(status) && c->reads)
        WdfIoQueueStart(c->reads);
    DhRecordProbe(c, status);
    return status;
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
}

static NTSTATUS DhAdd(WDFDRIVER driver, PWDFDEVICE_INIT init) {
    WdfFdoInitSetFilter(init);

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

    WDF_IO_QUEUE_CONFIG hqcfg;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&hqcfg, WdfIoQueueDispatchParallel);
    hqcfg.PowerManaged = WdfFalse;
    hqcfg.EvtIoInternalDeviceControl = DhHidInternalIoctl;
    status = WdfIoQueueCreate(device, &hqcfg, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
    if (!NT_SUCCESS(status))
        return status;

    WDF_IO_QUEUE_CONFIG_INIT(&hqcfg, WdfIoQueueDispatchManual);
    hqcfg.PowerManaged = WdfFalse;
    status = WdfIoQueueCreate(device, &hqcfg, WDF_NO_OBJECT_ATTRIBUTES, &c->reads);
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

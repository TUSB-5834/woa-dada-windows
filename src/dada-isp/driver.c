/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * KMDF 1.33 function driver for ROOT\DADAISP (Xiaomi 15 full Qualcomm hardware ISP).
 */
#include "isp.h"

DRIVER_INITIALIZE DriverEntry;
DRIVER_INITIALIZE DadaIspEntry;
DRIVER_INITIALIZE FxDriverEntry;
void __security_init_cookie(void);

typedef struct {
    ULONG Active;
} ISP_DEVICE_CONTEXT;
WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(ISP_DEVICE_CONTEXT, IspContext);

static VOID IspIoControl(WDFQUEUE queue, WDFREQUEST request, size_t out_len, size_t in_len, ULONG code) {
    UNREFERENCED_PARAMETER(queue);
    UNREFERENCED_PARAMETER(out_len);
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    size_t info = 0;

    switch (code) {
    case DADA_ISP_SNAPSHOT_IOCTL: {
        DADA_ISP_SNAPSHOT *out = NULL;
        status = WdfRequestRetrieveOutputBuffer(request, sizeof(*out), (PVOID *)&out, NULL);
        if (NT_SUCCESS(status)) {
            DadaIspFillSnapshot(out);
            info = sizeof(*out);
        }
        break;
    }
    case DADA_ISP_BOOT_ICP_IOCTL: {
        DADA_ISP_CORE_REQ *req = NULL;
        DADA_ISP_BOOT_REPLY *rep = NULL;
        ULONG mask = DADA_ISP_CORE_BOTH;
        if (in_len >= sizeof(*req) &&
            NT_SUCCESS(WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL))) {
            if (req->Size == sizeof(*req) && req->Abi == DADA_ISP_ABI_VERSION) mask = req->CoreMask;
        }
        status = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
        if (NT_SUCCESS(status)) {
            (VOID)DadaIspBootIcp(mask, rep);
            info = sizeof(*rep);
            status = STATUS_SUCCESS;
        }
        break;
    }
    case DADA_ISP_HFI_PING_IOCTL: {
        DADA_ISP_PING_REQ *req = NULL;
        DADA_ISP_PING_REPLY *rep = NULL;
        status = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
        if (NT_SUCCESS(status)) {
            if (in_len != sizeof(*req) || req->Size != sizeof(*req) || req->Abi != DADA_ISP_ABI_VERSION) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                status = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
                if (NT_SUCCESS(status)) {
                    (VOID)DadaIspHfiPing(req, rep);
                    info = sizeof(*rep);
                    status = STATUS_SUCCESS;
                }
            }
        }
        break;
    }
    case DADA_ISP_SHUTDOWN_ICP_IOCTL: {
        DADA_ISP_CORE_REQ *req = NULL;
        DADA_ISP_BOOT_REPLY *rep = NULL;
        ULONG mask = DADA_ISP_CORE_BOTH;
        if (in_len >= sizeof(*req) &&
            NT_SUCCESS(WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL))) {
            if (req->Size == sizeof(*req) && req->Abi == DADA_ISP_ABI_VERSION) mask = req->CoreMask;
        }
        status = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
        if (NT_SUCCESS(status)) {
            (VOID)DadaIspShutdownIcp(mask, rep);
            info = sizeof(*rep);
            status = STATUS_SUCCESS;
        }
        break;
    }
    case DADA_ISP_PROBE_SENSOR_IOCTL: {
        DADA_ISP_SENSOR_REQ *req = NULL;
        DADA_ISP_SENSOR_REPLY *rep = NULL;
        status = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
        if (NT_SUCCESS(status)) {
            if (in_len != sizeof(*req) || req->Size != sizeof(*req) || req->Abi != DADA_ISP_ABI_VERSION) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                status = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
                if (NT_SUCCESS(status)) {
                    (VOID)DadaIspProbeSensor(req, rep);
                    info = sizeof(*rep);
                    status = STATUS_SUCCESS;
                }
            }
        }
        break;
    }
    case DADA_ISP_CREATE_HANDLE_IOCTL: {
        DADA_ISP_HANDLE_REQ *req = NULL;
        DADA_ISP_HANDLE_REPLY *rep = NULL;
        status = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
        if (NT_SUCCESS(status)) {
            if (in_len != sizeof(*req) || req->Size != sizeof(*req) || req->Abi != DADA_ISP_ABI_VERSION) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                status = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
                if (NT_SUCCESS(status)) {
                    (VOID)DadaIspCreateHandle(req, rep);
                    info = sizeof(*rep);
                    status = STATUS_SUCCESS;
                }
            }
        }
        break;
    }
    case DADA_ISP_CAPTURE_RAW_IOCTL: {
        DADA_ISP_CAPTURE_REQ *req = NULL;
        DADA_ISP_CAPTURE_REPLY *rep = NULL;
        status = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
        if (NT_SUCCESS(status)) {
            if (in_len != sizeof(*req) || req->Size != sizeof(*req) || req->Abi != DADA_ISP_ABI_VERSION) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                status = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
                if (NT_SUCCESS(status)) {
                    (VOID)DadaIspCaptureRaw(req, rep);
                    info = sizeof(*rep);
                    status = STATUS_SUCCESS;
                }
            }
        }
        break;
    }
    default:
        status = STATUS_INVALID_DEVICE_REQUEST;
        break;
    }

    WdfRequestCompleteWithInformation(request, status, info);
}

static NTSTATUS IspD0Entry(WDFDEVICE device, WDF_POWER_DEVICE_STATE previous) {
    UNREFERENCED_PARAMETER(previous);
    IspContext(device)->Active = 1u;
    return STATUS_SUCCESS;
}

static NTSTATUS IspD0Exit(WDFDEVICE device, WDF_POWER_DEVICE_STATE target) {
    UNREFERENCED_PARAMETER(target);
    IspContext(device)->Active = 0u;
    DadaIspCleanupAll();
    return STATUS_SUCCESS;
}

static VOID IspCleanup(WDFOBJECT object) {
    UNREFERENCED_PARAMETER(object);
    DadaIspCleanupAll();
    DadaIspSetDevice(NULL);
}

static NTSTATUS IspDeviceAdd(WDFDRIVER driver, PWDFDEVICE_INIT init) {
    UNREFERENCED_PARAMETER(driver);
    DECLARE_CONST_UNICODE_STRING(dev_name, DADA_ISP_DEVICE_PATH_NT);
    DECLARE_CONST_UNICODE_STRING(sym_name, DADA_ISP_DOS_NAME_NT);
    DECLARE_CONST_UNICODE_STRING(sddl, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)");

    WdfDeviceInitSetIoType(init, WdfDeviceIoBuffered);
    NTSTATUS st = WdfDeviceInitAssignName(init, &dev_name);
    if (!NT_SUCCESS(st)) return st;
    st = WdfDeviceInitAssignSDDLString(init, &sddl);
    if (!NT_SUCCESS(st)) return st;

    WDF_PNPPOWER_EVENT_CALLBACKS pnp;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnp);
    pnp.EvtDeviceD0Entry = IspD0Entry;
    pnp.EvtDeviceD0Exit = IspD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(init, &pnp);

    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, ISP_DEVICE_CONTEXT);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    attrs.SynchronizationScope = WdfSynchronizationScopeNone;
    attrs.EvtCleanupCallback = IspCleanup;

    WDFDEVICE device = NULL;
    st = WdfDeviceCreate(&init, &attrs, &device);
    if (!NT_SUCCESS(st)) return st;
    DadaIspSetDevice(device);

    st = WdfDeviceCreateSymbolicLink(device, &sym_name);
    if (!NT_SUCCESS(st)) return st;

    WDF_IO_QUEUE_CONFIG qcfg;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qcfg, WdfIoQueueDispatchSequential);
    qcfg.PowerManaged = WdfFalse;
    qcfg.EvtIoDeviceControl = IspIoControl;
    return WdfIoQueueCreate(device, &qcfg, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
}

NTSTATUS DriverEntry(PDRIVER_OBJECT driver, PUNICODE_STRING path) {
    WDF_DRIVER_CONFIG config;
    WDF_DRIVER_CONFIG_INIT(&config, IspDeviceAdd);
    config.DriverPoolTag = 'IsdD';
    return WdfDriverCreate(driver, path, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}

__declspec(safebuffers) NTSTATUS DadaIspEntry(PDRIVER_OBJECT driver, PUNICODE_STRING path) {
    __security_init_cookie();
    return FxDriverEntry(driver, path);
}

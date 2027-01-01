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
    ULONG    Active;
    WDFQUEUE DefaultQueue;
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
        if (in_len > 0) {
            status = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
            if (!NT_SUCCESS(status)) break;
            if (in_len != sizeof(*req) || req->Size != sizeof(*req) || req->Abi != DADA_ISP_ABI_VERSION) {
                status = STATUS_INVALID_PARAMETER;
                break;
            }
            mask = req->CoreMask;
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
        if (in_len > 0) {
            status = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
            if (!NT_SUCCESS(status)) break;
            if (in_len != sizeof(*req) || req->Size != sizeof(*req) || req->Abi != DADA_ISP_ABI_VERSION) {
                status = STATUS_INVALID_PARAMETER;
                break;
            }
            mask = req->CoreMask;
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
    case DADA_ISP_OFE_CONFIG_IOCTL: {
        DADA_ISP_OFE_CONFIG_REQ *req = NULL;
        DADA_ISP_OFE_CONFIG_REPLY *rep = NULL;
        status = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
        if (NT_SUCCESS(status)) {
            if (in_len != sizeof(*req) || req->Size != sizeof(*req) || req->Abi != DADA_ISP_ABI_VERSION) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                status = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
                if (NT_SUCCESS(status)) {
                    (VOID)DadaIspOfeConfig(req, rep);
                    info = sizeof(*rep);
                    status = STATUS_SUCCESS;
                }
            }
        }
        break;
    }
    case DADA_ISP_OFE_FRAME_IOCTL: {
        DADA_ISP_OFE_FRAME_REQ *req = NULL;
        DADA_ISP_OFE_FRAME_REPLY *rep = NULL;
        status = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
        if (NT_SUCCESS(status)) {
            if (in_len != sizeof(*req) || req->Size != sizeof(*req) || req->Abi != DADA_ISP_ABI_VERSION) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                status = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
                if (NT_SUCCESS(status)) {
                    (VOID)DadaIspOfeFrame(req, rep);
                    info = sizeof(*rep);
                    status = STATUS_SUCCESS;
                }
            }
        }
        break;
    }
    case DADA_ISP_IPE_FRAME_IOCTL: {
        DADA_ISP_IPE_FRAME_REQ *req = NULL;
        DADA_ISP_IPE_FRAME_REPLY *rep = NULL;
        status = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
        if (NT_SUCCESS(status)) {
            if (in_len != sizeof(*req) || req->Size != sizeof(*req) || req->Abi != DADA_ISP_ABI_VERSION) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                status = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
                if (NT_SUCCESS(status)) {
                    (VOID)DadaIspIpeFrame(req, rep);
                    info = sizeof(*rep);
                    status = STATUS_SUCCESS;
                }
            }
        }
        break;
    }
    case DADA_ISP_ACTUATOR_IOCTL: {
        DADA_ISP_ACTUATOR_REQ *req = NULL;
        DADA_ISP_ACTUATOR_REPLY *rep = NULL;
        status = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
        if (NT_SUCCESS(status)) {
            if (in_len != sizeof(*req) || req->Size != sizeof(*req) || req->Abi != DADA_ISP_ABI_VERSION) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                status = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
                if (NT_SUCCESS(status)) {
                    (VOID)DadaIspActuator(req, rep);
                    info = sizeof(*rep);
                    status = STATUS_SUCCESS;
                }
            }
        }
        break;
    }
    case DADA_ISP_FLASH_IOCTL: {
        DADA_ISP_FLASH_REQ *req = NULL;
        DADA_ISP_FLASH_REPLY *rep = NULL;
        status = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
        if (NT_SUCCESS(status)) {
            if (in_len != sizeof(*req) || req->Size != sizeof(*req) || req->Abi != DADA_ISP_ABI_VERSION) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                status = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
                if (NT_SUCCESS(status)) {
                    (VOID)DadaIspFlash(req, rep);
                    info = sizeof(*rep);
                    status = STATUS_SUCCESS;
                }
            }
        }
        break;
    }
    case DADA_ISP_STREAM_OPEN_IOCTL: {
        DADA_ISP_STREAM_OPEN_REQ *req = NULL;
        DADA_ISP_STREAM_OPEN_REPLY *rep = NULL;
        status = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
        if (NT_SUCCESS(status)) {
            if (in_len != sizeof(*req) || req->Size != sizeof(*req) || req->Abi != DADA_ISP_ABI_VERSION) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                status = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
                if (NT_SUCCESS(status)) {
                    (VOID)DadaIspStreamOpen(WdfRequestGetFileObject(request), req, rep);
                    info = sizeof(*rep);
                    status = STATUS_SUCCESS;
                }
            }
        }
        break;
    }
    case DADA_ISP_STREAM_FRAME_IOCTL: {
        DADA_ISP_STREAM_FRAME_REQ *req = NULL;
        PVOID out_buf = NULL;
        size_t out_avail = 0;
        status = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
        if (NT_SUCCESS(status)) {
            if (in_len != sizeof(*req) || req->Size != sizeof(*req) || req->Abi != DADA_ISP_ABI_VERSION ||
                out_len < sizeof(DADA_ISP_STREAM_FRAME_REPLY) || out_len > 0x10000000u) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                status = WdfRequestRetrieveOutputBuffer(request, sizeof(DADA_ISP_STREAM_FRAME_REPLY), &out_buf, &out_avail);
                if (NT_SUCCESS(status)) {
                    ULONG written = 0u;
                    ULONG cap = (out_avail > 0x10000000u) ? 0x10000000u : (ULONG)out_avail;
                    (VOID)DadaIspStreamFrame(req, out_buf, cap, &written);
                    info = written ? written : sizeof(DADA_ISP_STREAM_FRAME_REPLY);
                    status = STATUS_SUCCESS;
                }
            }
        }
        break;
    }
    case DADA_ISP_STREAM_CLOSE_IOCTL: {
        DADA_ISP_STREAM_CLOSE_REQ *req = NULL;
        DADA_ISP_STREAM_CLOSE_REPLY *rep = NULL;
        status = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
        if (NT_SUCCESS(status)) {
            if (in_len != sizeof(*req) || req->Size != sizeof(*req) || req->Abi != DADA_ISP_ABI_VERSION) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                status = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
                if (NT_SUCCESS(status)) {
                    (VOID)DadaIspStreamClose(req, rep);
                    info = sizeof(*rep);
                    status = STATUS_SUCCESS;
                }
            }
        }
        break;
    }
    case DADA_ISP_3A_CTRL_IOCTL: {
        DADA_ISP_3A_REQ *req = NULL;
        DADA_ISP_3A_REPLY *rep = NULL;
        status = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
        if (NT_SUCCESS(status)) {
            if (in_len != sizeof(*req) || req->Size != sizeof(*req) || req->Abi != DADA_ISP_ABI_VERSION) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                status = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
                if (NT_SUCCESS(status)) {
                    (VOID)DadaIsp3aCtrl(req, rep);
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
    ISP_DEVICE_CONTEXT *ctx = IspContext(device);
    ctx->Active = 1u;
    if (ctx->DefaultQueue != NULL) {
        WdfIoQueueStart(ctx->DefaultQueue);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS IspD0Exit(WDFDEVICE device, WDF_POWER_DEVICE_STATE target) {
    UNREFERENCED_PARAMETER(target);
    ISP_DEVICE_CONTEXT *ctx = IspContext(device);
    ctx->Active = 0u;
    if (ctx->DefaultQueue != NULL) {
        WdfIoQueueStopSynchronously(ctx->DefaultQueue);
    }
    DadaIspPowerDown();
    return STATUS_SUCCESS;
}

static VOID IspFileClose(WDFFILEOBJECT file_obj) {
    DadaIspOnFileClose(file_obj);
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
    WdfDeviceInitSetCharacteristics(init, FILE_DEVICE_SECURE_OPEN, TRUE);
    WDF_FILEOBJECT_CONFIG fcfg;
    WDF_FILEOBJECT_CONFIG_INIT(&fcfg, WDF_NO_EVENT_CALLBACK, IspFileClose, WDF_NO_EVENT_CALLBACK);
    WdfDeviceInitSetFileObjectConfig(init, &fcfg, WDF_NO_OBJECT_ATTRIBUTES);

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
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qcfg, WdfIoQueueDispatchParallel);
    qcfg.PowerManaged = WdfFalse;
    qcfg.EvtIoDeviceControl = IspIoControl;
    WDFQUEUE queue = NULL;
    st = WdfIoQueueCreate(device, &qcfg, WDF_NO_OBJECT_ATTRIBUTES, &queue);
    if (NT_SUCCESS(st)) {
        IspContext(device)->DefaultQueue = queue;
    }
    return st;
}

#define DADA_PKG_DIR_DEFINE
#include "../platform/pkg_dir.h"

NTSTATUS DriverEntry(PDRIVER_OBJECT driver, PUNICODE_STRING path) {
    DadaPkgDirSave(path);
    WDF_DRIVER_CONFIG config;
    WDF_DRIVER_CONFIG_INIT(&config, IspDeviceAdd);
    config.DriverPoolTag = 'IsdD';
    return WdfDriverCreate(driver, path, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}

__declspec(safebuffers) NTSTATUS DadaIspEntry(PDRIVER_OBJECT driver, PUNICODE_STRING path) {
    __security_init_cookie();
    return FxDriverEntry(driver, path);
}

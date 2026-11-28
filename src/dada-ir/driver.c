/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "ir.h"

DRIVER_INITIALIZE DriverEntry;
DRIVER_INITIALIZE DadaIrEntry;
DRIVER_INITIALIZE FxDriverEntry;
void __security_init_cookie(void);

static EVT_WDF_DRIVER_DEVICE_ADD DadaIrAdd;
static EVT_WDF_DEVICE_PREPARE_HARDWARE DadaIrPrepare;
static EVT_WDF_DEVICE_RELEASE_HARDWARE DadaIrRelease;
static EVT_WDF_DEVICE_D0_ENTRY DadaIrEnterD0;
static EVT_WDF_DEVICE_D0_EXIT DadaIrExitD0;
static EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL DadaIrIoctl;
static EVT_WDF_IO_QUEUE_IO_WRITE DadaIrWrite;

static NTSTATUS DadaIrPrepare(WDFDEVICE device, WDFCMRESLIST raw, WDFCMRESLIST translated) {
    UNREFERENCED_PARAMETER(raw);
    UNREFERENCED_PARAMETER(translated);
    return DadaIrHwPrepare(DadaIrContext(device));
}

static NTSTATUS DadaIrRelease(WDFDEVICE device, WDFCMRESLIST translated) {
    UNREFERENCED_PARAMETER(translated);
    DadaIrHwRelease(DadaIrContext(device));
    return STATUS_SUCCESS;
}

static NTSTATUS DadaIrEnterD0(WDFDEVICE device, WDF_POWER_DEVICE_STATE previous) {
    UNREFERENCED_PARAMETER(previous);
    return DadaIrHwEnterD0(DadaIrContext(device));
}

static NTSTATUS DadaIrExitD0(WDFDEVICE device, WDF_POWER_DEVICE_STATE target) {
    UNREFERENCED_PARAMETER(target);
    DadaIrHwExitD0(DadaIrContext(device));
    return STATUS_SUCCESS;
}

static VOID DadaIrIoctl(
    WDFQUEUE queue,
    WDFREQUEST request,
    size_t out_len,
    size_t in_len,
    ULONG code
) {
    PDADA_IR_DEV dev = DadaIrContext(WdfIoQueueGetDevice(queue));
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    ULONG_PTR info = 0u;

    if (code == DADA_IR_SNAPSHOT_IOCTL) {
        if (out_len < sizeof(DADA_IR_SNAPSHOT)) {
            status = STATUS_BUFFER_TOO_SMALL;
        } else {
            DADA_IR_SNAPSHOT *snap = NULL;
            status = WdfRequestRetrieveOutputBuffer(request, sizeof(*snap), (PVOID *)&snap, NULL);
            if (NT_SUCCESS(status)) {
                DadaIrHwGetSnapshot(dev, snap);
                info = sizeof(*snap);
            }
        }
    } else if (code == DADA_IR_TRANSMIT_PATTERN_IOCTL) {
        const size_t hdr_size = FIELD_OFFSET(DADA_IR_PATTERN_REQ, PatternUs);
        if (in_len < hdr_size + sizeof(uint32_t) || in_len > sizeof(DADA_IR_PATTERN_REQ)) {
            status = STATUS_INVALID_BUFFER_SIZE;
        } else if (out_len != 0u && out_len < sizeof(DADA_IR_TX_REPLY)) {
            status = STATUS_BUFFER_TOO_SMALL;
        } else {
            DADA_IR_PATTERN_REQ *in_req = NULL;
            size_t actual_in = 0u;
            status = WdfRequestRetrieveInputBuffer(request, hdr_size + sizeof(uint32_t),
                                                   (PVOID *)&in_req, &actual_in);
            if (NT_SUCCESS(status)) {
                if (in_req->PatternCount == 0u ||
                    in_req->PatternCount > DADA_IR_MAX_PATTERN_COUNT ||
                    actual_in < hdr_size + (size_t)in_req->PatternCount * sizeof(uint32_t)) {
                    status = STATUS_INVALID_PARAMETER;
                } else {
                    DADA_IR_TX_REPLY rep;
                    RtlZeroMemory(&rep, sizeof(rep));
                    status = DadaIrHwTransmitPattern(dev, in_req, &rep);
                    if (NT_SUCCESS(status) && out_len >= sizeof(rep)) {
                        DADA_IR_TX_REPLY *out_rep = NULL;
                        NTSTATUS ost = WdfRequestRetrieveOutputBuffer(request, sizeof(*out_rep),
                                                                      (PVOID *)&out_rep, NULL);
                        if (NT_SUCCESS(ost)) {
                            *out_rep = rep;
                            info = sizeof(*out_rep);
                        } else {
                            status = ost;
                        }
                    }
                }
            }
        }
    } else if (code == DADA_IR_TRANSMIT_RAW_IOCTL) {
        const size_t hdr_size = FIELD_OFFSET(DADA_IR_RAW_REQ, Data);
        if (in_len < hdr_size + 1u || in_len > hdr_size + DADA_IR_MAX_RAW_BYTES) {
            status = STATUS_INVALID_BUFFER_SIZE;
        } else if (out_len != 0u && out_len < sizeof(DADA_IR_TX_REPLY)) {
            status = STATUS_BUFFER_TOO_SMALL;
        } else {
            DADA_IR_RAW_REQ *in_req = NULL;
            size_t actual_in = 0u;
            status = WdfRequestRetrieveInputBuffer(request, hdr_size + 1u,
                                                   (PVOID *)&in_req, &actual_in);
            if (NT_SUCCESS(status)) {
                if (in_req->Version != DADA_IR_ABI_VERSION ||
                    in_req->DataBytes == 0u ||
                    in_req->DataBytes > DADA_IR_MAX_RAW_BYTES ||
                    actual_in < hdr_size + (size_t)in_req->DataBytes) {
                    status = STATUS_INVALID_PARAMETER;
                } else {
                    DADA_IR_TX_REPLY rep;
                    RtlZeroMemory(&rep, sizeof(rep));
                    status = DadaIrHwTransmitRaw(dev, in_req->Data, in_req->DataBytes,
                                                 in_req->SpiHz, &rep);
                    if (NT_SUCCESS(status) && out_len >= sizeof(rep)) {
                        DADA_IR_TX_REPLY *out_rep = NULL;
                        NTSTATUS ost = WdfRequestRetrieveOutputBuffer(request, sizeof(*out_rep),
                                                                      (PVOID *)&out_rep, NULL);
                        if (NT_SUCCESS(ost)) {
                            *out_rep = rep;
                            info = sizeof(*out_rep);
                        } else {
                            status = ost;
                        }
                    }
                }
            }
        }
    }

    WdfRequestCompleteWithInformation(request, status, info);
}

static VOID DadaIrWrite(WDFQUEUE queue, WDFREQUEST request, size_t length) {
    PDADA_IR_DEV dev = DadaIrContext(WdfIoQueueGetDevice(queue));
    if (length == 0u || length > DADA_IR_MAX_RAW_BYTES) {
        WdfRequestCompleteWithInformation(request, STATUS_INVALID_BUFFER_SIZE, 0u);
        return;
    }

    const uint8_t *buf = NULL;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(request, length, (PVOID *)&buf, NULL);
    if (!NT_SUCCESS(status)) {
        WdfRequestCompleteWithInformation(request, status, 0u);
        return;
    }

    DADA_IR_TX_REPLY rep;
    RtlZeroMemory(&rep, sizeof(rep));
    status = DadaIrHwTransmitRaw(dev, buf, (uint32_t)length, DADA_IR_DEFAULT_SPI_HZ, &rep);
    WdfRequestCompleteWithInformation(request, status, NT_SUCCESS(status) ? length : 0u);
}

static NTSTATUS DadaIrAdd(WDFDRIVER driver, PWDFDEVICE_INIT init) {
    UNREFERENCED_PARAMETER(driver);

    DECLARE_CONST_UNICODE_STRING(dev_name, L"\\Device\\DadaIr");
    DECLARE_CONST_UNICODE_STRING(dos_link, L"\\DosDevices\\DadaIr");
    DECLARE_CONST_UNICODE_STRING(sddl, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)(A;;GRGW;;;IU)");

    NTSTATUS status = WdfDeviceInitAssignName(init, &dev_name);
    if (!NT_SUCCESS(status)) return status;

    status = WdfDeviceInitAssignSDDLString(init, &sddl);
    if (!NT_SUCCESS(status)) return status;

    WdfDeviceInitSetIoType(init, WdfDeviceIoBuffered);

    WDF_PNPPOWER_EVENT_CALLBACKS pnp;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnp);
    pnp.EvtDevicePrepareHardware = DadaIrPrepare;
    pnp.EvtDeviceReleaseHardware = DadaIrRelease;
    pnp.EvtDeviceD0Entry = DadaIrEnterD0;
    pnp.EvtDeviceD0Exit = DadaIrExitD0;
    WdfDeviceInitSetPnpPowerEventCallbacks(init, &pnp);

    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, DADA_IR_DEV);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    attrs.SynchronizationScope = WdfSynchronizationScopeNone;

    WDFDEVICE device = NULL;
    status = WdfDeviceCreate(&init, &attrs, &device);
    if (!NT_SUCCESS(status)) return status;

    PDADA_IR_DEV dev = DadaIrContext(device);
    RtlZeroMemory(dev, sizeof(*dev));
    dev->Device = device;

    WDF_OBJECT_ATTRIBUTES lock_attrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&lock_attrs);
    lock_attrs.ParentObject = device;
    status = WdfWaitLockCreate(&lock_attrs, &dev->Lock);
    if (!NT_SUCCESS(status)) return status;

    status = WdfDeviceCreateSymbolicLink(device, &dos_link);
    if (!NT_SUCCESS(status)) return status;

    WDF_IO_QUEUE_CONFIG qcfg;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qcfg, WdfIoQueueDispatchSequential);
    qcfg.EvtIoDeviceControl = DadaIrIoctl;
    qcfg.EvtIoWrite = DadaIrWrite;
    return WdfIoQueueCreate(device, &qcfg, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
}

__declspec(safebuffers) NTSTATUS DadaIrEntry(PDRIVER_OBJECT object, PUNICODE_STRING path) {
    __security_init_cookie();
    return FxDriverEntry(object, path);
}

NTSTATUS DriverEntry(PDRIVER_OBJECT object, PUNICODE_STRING path) {
    WDF_DRIVER_CONFIG config;
    WDF_DRIVER_CONFIG_INIT(&config, DadaIrAdd);
    return WdfDriverCreate(object, path, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}

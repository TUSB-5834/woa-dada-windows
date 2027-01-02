/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * UMDF 2.33 + NfcCx0102 Windows 11 ARM64 Proximity & SmartCard client driver
 * for Xiaomi 15 ST54L NFC (ROOT\DADANFC -> \\.\DadaNfcHw).
 */
#define NOMINMAX
#include <windows.h>
#include <wdf.h>
#include <nfccx.h>
#include "abi.h"

typedef struct {
    WDFDEVICE Device;
    WDFMEMORY RxMemory;
    WDFWORKITEM FaultWork;
    HANDLE TxHandle;
    HANDLE RxHandle;
    HANDLE StopEvent;
    HANDLE RxEvent;
    HANDLE RxReadyEvent;
    HANDLE RxThread;
    volatile LONG Online;
    volatile LONG ExitingD0;
    BOOLEAN NfcCxInitialized;
    UCHAR RxBuffer[DADA_NFC_MAX_FRAME_BYTES];
} DN_UM_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DN_UM_CONTEXT, DnUmContext)

DRIVER_INITIALIZE DriverEntry;
static EVT_WDF_DRIVER_DEVICE_ADD DnUmAdd;
static EVT_WDF_DEVICE_PREPARE_HARDWARE DnUmPrepareHardware;
static EVT_WDF_DEVICE_RELEASE_HARDWARE DnUmReleaseHardware;
static EVT_WDF_DEVICE_D0_ENTRY DnUmD0Entry;
static EVT_WDF_DEVICE_D0_ENTRY_POST_INTERRUPTS_ENABLED DnUmPostStart;
static EVT_WDF_DEVICE_D0_EXIT_PRE_INTERRUPTS_DISABLED DnUmPreStop;
static EVT_WDF_DEVICE_D0_EXIT DnUmD0Exit;
static EVT_WDF_OBJECT_CONTEXT_CLEANUP DnUmCleanup;
static EVT_WDF_WORKITEM DnUmFaultWork;
static EVT_NFC_CX_WRITE_NCI_PACKET DnUmWriteNciPacket;

static NTSTATUS DnUmInitNfcCx(WDFDEVICE device, DN_UM_CONTEXT *c) {
    if (c->NfcCxInitialized)
        return STATUS_SUCCESS;

    NTSTATUS st = NfcCxDeviceInitialize(device);
    if (!NT_SUCCESS(st))
        return st;
    c->NfcCxInitialized = TRUE;

    NFC_CX_LLCP_CONFIG llcp;
    NFC_CX_LLCP_CONFIG_INIT(&llcp);
    st = NfcCxSetLlcpConfig(device, &llcp);
    if (!NT_SUCCESS(st)) {
        c->NfcCxInitialized = FALSE;
        (VOID)NfcCxDeviceDeinitialize(device);
        return st;
    }

    NFC_CX_RF_DISCOVERY_CONFIG rf;
    NFC_CX_RF_DISCOVERY_CONFIG_INIT(&rf);
    rf.PollConfig = NFC_CX_POLL_NFC_A | NFC_CX_POLL_NFC_B |
                    NFC_CX_POLL_NFC_F_212 | NFC_CX_POLL_NFC_F_424 |
                    NFC_CX_POLL_NFC_15693;
    rf.NfcIPMode = NFC_CX_NFCIP_DEFAULT;
    rf.NfcIPTgtMode = NFC_CX_NFCIP_TGT_DEFAULT;
    rf.NfcCEMode = NFC_CX_CE_DEFAULT;
    st = NfcCxSetRfDiscoveryConfig(device, &rf);
    if (!NT_SUCCESS(st)) {
        c->NfcCxInitialized = FALSE;
        (VOID)NfcCxDeviceDeinitialize(device);
        return st;
    }
    return STATUS_SUCCESS;
}

static VOID SignalFault(DN_UM_CONTEXT *c) {
    if (InterlockedCompareExchange(&c->ExitingD0, 0, 0) != 0) {
        InterlockedExchange(&c->Online, 0);
        return;
    }
    if (InterlockedExchange(&c->Online, 0) != 0)
        WdfWorkItemEnqueue(c->FaultWork);
}

static VOID DnUmFaultWork(WDFWORKITEM work) {
    DN_UM_CONTEXT *c = DnUmContext(WdfWorkItemGetParentObject(work));
    WdfDeviceSetFailed(c->Device, WdfDeviceFailedAttemptRestart);
}

static DWORD WINAPI RxReaderThread(LPVOID param) {
    DN_UM_CONTEXT *c = (DN_UM_CONTEXT *)param;
    HANDLE waits[2] = { c->StopEvent, c->RxEvent };
    ULONG consecutive_errors = 0u;

    if (c->RxReadyEvent)
        SetEvent(c->RxReadyEvent);

    while (InterlockedCompareExchange(&c->Online, 0, 0) != 0) {
        OVERLAPPED ovl;
        RtlZeroMemory(&ovl, sizeof(ovl));
        ovl.hEvent = c->RxEvent;
        ResetEvent(c->RxEvent);

        DWORD got = 0u;
        BOOL ok = DeviceIoControl(
            c->RxHandle,
            DADA_NFC_READ_FRAME_IOCTL,
            NULL,
            0u,
            c->RxBuffer,
            sizeof(c->RxBuffer),
            &got,
            &ovl);

        if (!ok) {
            DWORD err = GetLastError();
            if (err == ERROR_IO_PENDING) {
                DWORD w = WaitForMultipleObjects(2u, waits, FALSE, INFINITE);
                if (w == WAIT_OBJECT_0) {
                    CancelIoEx(c->RxHandle, &ovl);
                    GetOverlappedResult(c->RxHandle, &ovl, &got, TRUE);
                    break;
                }
                if (!GetOverlappedResult(c->RxHandle, &ovl, &got, FALSE)) {
                    DWORD ov_err = GetLastError();
                    if (ov_err == ERROR_OPERATION_ABORTED ||
                        ov_err == ERROR_NOT_READY ||
                        InterlockedCompareExchange(&c->ExitingD0, 0, 0) != 0 ||
                        InterlockedCompareExchange(&c->Online, 0, 0) == 0) {
                        break;
                    }
                    if (++consecutive_errors < 4u) {
                        WaitForSingleObject(c->StopEvent, 50u);
                        continue;
                    }
                    SignalFault(c);
                    break;
                }
            } else if (err == ERROR_OPERATION_ABORTED ||
                       err == ERROR_NOT_READY ||
                       InterlockedCompareExchange(&c->ExitingD0, 0, 0) != 0 ||
                       InterlockedCompareExchange(&c->Online, 0, 0) == 0) {
                break;
            } else {
                if (++consecutive_errors < 4u) {
                    WaitForSingleObject(c->StopEvent, 50u);
                    continue;
                }
                SignalFault(c);
                break;
            }
        }
        consecutive_errors = 0u;

        if (InterlockedCompareExchange(&c->Online, 0, 0) == 0)
            break;

        if (got >= 3u && got <= sizeof(c->RxBuffer)) {
            WDF_OBJECT_ATTRIBUTES mattrs;
            WDF_OBJECT_ATTRIBUTES_INIT(&mattrs);
            mattrs.ParentObject = c->Device;
            WDFMEMORY mem = NULL;
            PVOID buf = NULL;
            NTSTATUS st = WdfMemoryCreate(&mattrs, NonPagedPoolNx, 0u, got, &mem, &buf);
            if (NT_SUCCESS(st)) {
                RtlCopyMemory(buf, c->RxBuffer, got);
                st = NfcCxNciReadNotification(c->Device, mem);
                WdfObjectDelete(mem);
            }
            if (!NT_SUCCESS(st)) {
                SignalFault(c);
                break;
            }
        }
    }
    return 0u;
}

static VOID CloseTransportHandles(DN_UM_CONTEXT *c) {
    InterlockedExchange(&c->Online, 0);
    if (c->StopEvent)
        SetEvent(c->StopEvent);
    if (c->RxHandle != INVALID_HANDLE_VALUE)
        CancelIoEx(c->RxHandle, NULL);
    if (c->RxThread) {
        WaitForSingleObject(c->RxThread, 5000u);
        CloseHandle(c->RxThread);
        c->RxThread = NULL;
    }
    if (c->TxHandle != INVALID_HANDLE_VALUE) {
        DWORD dummy = 0u;
        (VOID)DeviceIoControl(c->TxHandle, DADA_NFC_SESSION_STOP_IOCTL, NULL, 0u, NULL, 0u, &dummy, NULL);
        CloseHandle(c->TxHandle);
        c->TxHandle = INVALID_HANDLE_VALUE;
    }
    if (c->RxHandle != INVALID_HANDLE_VALUE) {
        CloseHandle(c->RxHandle);
        c->RxHandle = INVALID_HANDLE_VALUE;
    }
    if (c->RxEvent) {
        CloseHandle(c->RxEvent);
        c->RxEvent = NULL;
    }
    if (c->RxReadyEvent) {
        CloseHandle(c->RxReadyEvent);
        c->RxReadyEvent = NULL;
    }
    if (c->StopEvent) {
        CloseHandle(c->StopEvent);
        c->StopEvent = NULL;
    }
}

static VOID DnUmWriteNciPacket(WDFDEVICE device, WDFREQUEST request) {
    DN_UM_CONTEXT *c = DnUmContext(device);
    PUCHAR data = NULL;
    size_t bytes = 0u;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(request, 3u, (PVOID *)&data, &bytes);
    if (NT_SUCCESS(status)) {
        if (bytes > 258u || (size_t)data[2] + 3u != bytes) {
            status = STATUS_INVALID_PARAMETER;
        } else if (InterlockedCompareExchange(&c->Online, 0, 0) == 0 || c->TxHandle == INVALID_HANDLE_VALUE) {
            status = STATUS_DEVICE_NOT_READY;
        } else {
            DWORD written = 0u;
            if (!DeviceIoControl(c->TxHandle, DADA_NFC_WRITE_FRAME_IOCTL,
                                 data, (DWORD)bytes, NULL, 0u, &written, NULL)) {
                DWORD err = GetLastError();
                status = (err == ERROR_TIMEOUT) ? STATUS_IO_TIMEOUT : STATUS_IO_DEVICE_ERROR;
                SignalFault(c);
            }
        }
    }
    WdfRequestCompleteWithInformation(request, status, NT_SUCCESS(status) ? bytes : 0u);
}

static NTSTATUS DnUmD0Entry(WDFDEVICE device, WDF_POWER_DEVICE_STATE previous) {
    UNREFERENCED_PARAMETER(previous);
    DN_UM_CONTEXT *c = DnUmContext(device);
    InterlockedExchange(&c->ExitingD0, 0);
    CloseTransportHandles(c);

    c->StopEvent = CreateEventW(NULL, TRUE, FALSE, NULL);
    c->RxEvent = CreateEventW(NULL, TRUE, FALSE, NULL);
    c->RxReadyEvent = CreateEventW(NULL, TRUE, FALSE, NULL);
    if (!c->StopEvent || !c->RxEvent || !c->RxReadyEvent) {
        CloseTransportHandles(c);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    /* Wait up to 20 s for ROOT\DEVGEN\DADANFCHW (dada_nfc_hw.sys) to expose \\.\DadaNfcHw. */
    for (ULONG attempt = 0u; attempt < 200u; attempt++) {
        if (c->TxHandle == INVALID_HANDLE_VALUE) {
            c->TxHandle = CreateFileW(L"\\\\.\\DadaNfcHw", GENERIC_READ | GENERIC_WRITE,
                                      FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0u, NULL);
        }
        if (c->TxHandle != INVALID_HANDLE_VALUE && c->RxHandle == INVALID_HANDLE_VALUE) {
            c->RxHandle = CreateFileW(L"\\\\.\\DadaNfcHw", GENERIC_READ | GENERIC_WRITE,
                                      FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, FILE_FLAG_OVERLAPPED, NULL);
        }
        if (c->TxHandle != INVALID_HANDLE_VALUE && c->RxHandle != INVALID_HANDLE_VALUE)
            break;
        Sleep(100u);
    }
    if (c->TxHandle == INVALID_HANDLE_VALUE || c->RxHandle == INVALID_HANDLE_VALUE) {
        CloseTransportHandles(c);
        return STATUS_DEVICE_NOT_READY;
    }

    /* Retry session start up to 5 s in case dada_nfc_hw is still completing PnP PrepareHardware/D0Entry. */
    DWORD dummy = 0u;
    BOOL started = FALSE;
    for (ULONG attempt = 0u; attempt < 20u; attempt++) {
        if (DeviceIoControl(c->TxHandle, DADA_NFC_SESSION_START_IOCTL, NULL, 0u, NULL, 0u, &dummy, NULL)) {
            started = TRUE;
            break;
        }
        if (attempt + 1u < 20u)
            Sleep(250u);
    }
    if (!started) {
        CloseTransportHandles(c);
        return STATUS_IO_DEVICE_ERROR;
    }

    InterlockedExchange(&c->Online, 1);
    c->RxThread = CreateThread(NULL, 0u, RxReaderThread, c, 0u, NULL);
    if (!c->RxThread) {
        CloseTransportHandles(c);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    /* Wait until RxReaderThread is running and has posted its first READ_FRAME IOCTL
     * before DnUmPostStart triggers NfcCx's CORE_RESET / CORE_INIT sequence. */
    WaitForSingleObject(c->RxReadyEvent, 1000u);
    Sleep(15u);
    return STATUS_SUCCESS;
}

static NTSTATUS DnUmPrepareHardware(WDFDEVICE device, WDFCMRESLIST raw, WDFCMRESLIST translated) {
    UNREFERENCED_PARAMETER(raw);
    UNREFERENCED_PARAMETER(translated);
    DN_UM_CONTEXT *c = DnUmContext(device);
    return DnUmInitNfcCx(device, c);
}

static NTSTATUS DnUmReleaseHardware(WDFDEVICE device, WDFCMRESLIST resources) {
    UNREFERENCED_PARAMETER(resources);
    DN_UM_CONTEXT *c = DnUmContext(device);
    CloseTransportHandles(c);
    if (c->FaultWork)
        WdfWorkItemFlush(c->FaultWork);
    /* NfcCxDeviceDeinitialize calls WdfIoQueueStopAndPurgeSynchronously internally;
     * it MUST run here in ReleaseHardware (never inside WDFDEVICE EvtCleanupCallback). */
    if (c->NfcCxInitialized) {
        c->NfcCxInitialized = FALSE;
        (VOID)NfcCxDeviceDeinitialize(device);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DnUmPostStart(WDFDEVICE device, WDF_POWER_DEVICE_STATE previous) {
    NFC_CX_HARDWARE_EVENT ev = { STATUS_SUCCESS, HostActionStart };
    NTSTATUS st = NfcCxHardwareEvent(device, &ev);
    if (!NT_SUCCESS(st)) {
        NFC_CX_HARDWARE_EVENT ev_stop = { STATUS_SUCCESS, HostActionStop };
        (VOID)NfcCxHardwareEvent(device, &ev_stop);
        DN_UM_CONTEXT *c = DnUmContext(device);
        CloseTransportHandles(c);
        Sleep(400u);
        if (NT_SUCCESS(DnUmD0Entry(device, previous))) {
            NFC_CX_HARDWARE_EVENT ev2 = { STATUS_SUCCESS, HostActionStart };
            st = NfcCxHardwareEvent(device, &ev2);
        }
    }
    return st;
}

static NTSTATUS DnUmPreStop(WDFDEVICE device, WDF_POWER_DEVICE_STATE next) {
    UNREFERENCED_PARAMETER(next);
    DN_UM_CONTEXT *c = DnUmContext(device);
    InterlockedExchange(&c->ExitingD0, 1);
    NFC_CX_HARDWARE_EVENT ev = { STATUS_SUCCESS, HostActionStop };
    (VOID)NfcCxHardwareEvent(device, &ev);
    return STATUS_SUCCESS;
}

static NTSTATUS DnUmD0Exit(WDFDEVICE device, WDF_POWER_DEVICE_STATE next) {
    UNREFERENCED_PARAMETER(next);
    DN_UM_CONTEXT *c = DnUmContext(device);
    CloseTransportHandles(c);
    WdfWorkItemFlush(c->FaultWork);
    return STATUS_SUCCESS;
}

static VOID DnUmCleanup(WDFOBJECT object) {
    DN_UM_CONTEXT *c = DnUmContext(object);
    CloseTransportHandles(c);
}

static NTSTATUS DnUmAdd(WDFDRIVER driver, PWDFDEVICE_INIT init) {
    UNREFERENCED_PARAMETER(driver);
    NFC_CX_CLIENT_CONFIG cfg;
    NFC_CX_CLIENT_CONFIG_INIT(&cfg, NFC_CX_TRANSPORT_I2C);
    cfg.IsPowerPolicyOwner = WdfTrue;
    cfg.EvtNfcCxWriteNciPacket = DnUmWriteNciPacket;
    cfg.DriverFlags = NFC_CX_DRIVER_ENABLE_EEPROM_WRITE_PROTECTION |
                      NFC_CX_DRIVER_DISABLE_NFCEE_DISCOVERY |
                      NFC_CX_DRIVER_RF_ROUTING_POWER_SUB_STATES_SUPPORTED |
                      NFC_CX_DRIVER_SKIP_DEVICE_STOP_IDLE;

    NTSTATUS st = NfcCxDeviceInitConfig(init, &cfg);
    if (!NT_SUCCESS(st))
        return st;

    WDF_PNPPOWER_EVENT_CALLBACKS pnp;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnp);
    pnp.EvtDevicePrepareHardware = DnUmPrepareHardware;
    pnp.EvtDeviceReleaseHardware = DnUmReleaseHardware;
    pnp.EvtDeviceD0Entry = DnUmD0Entry;
    pnp.EvtDeviceD0EntryPostInterruptsEnabled = DnUmPostStart;
    pnp.EvtDeviceD0ExitPreInterruptsDisabled = DnUmPreStop;
    pnp.EvtDeviceD0Exit = DnUmD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(init, &pnp);

    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, DN_UM_CONTEXT);
    attrs.SynchronizationScope = WdfSynchronizationScopeNone;
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    attrs.EvtCleanupCallback = DnUmCleanup;

    WDFDEVICE device = NULL;
    st = WdfDeviceCreate(&init, &attrs, &device);
    if (!NT_SUCCESS(st))
        return st;

    DN_UM_CONTEXT *c = DnUmContext(device);
    c->Device = device;
    c->TxHandle = INVALID_HANDLE_VALUE;
    c->RxHandle = INVALID_HANDLE_VALUE;

    WDF_OBJECT_ATTRIBUTES child_attrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&child_attrs);
    child_attrs.ParentObject = device;

    WDF_WORKITEM_CONFIG wcfg;
    WDF_WORKITEM_CONFIG_INIT(&wcfg, DnUmFaultWork);
    wcfg.AutomaticSerialization = FALSE;
    st = WdfWorkItemCreate(&wcfg, &child_attrs, &c->FaultWork);
    if (!NT_SUCCESS(st))
        return st;

    st = WdfMemoryCreatePreallocated(&child_attrs, c->RxBuffer, sizeof(c->RxBuffer), &c->RxMemory);
    if (!NT_SUCCESS(st))
        return st;

    return DnUmInitNfcCx(device, c);
}

NTSTATUS DriverEntry(PDRIVER_OBJECT driver, PUNICODE_STRING path) {
    WDF_DRIVER_CONFIG config;
    WDF_DRIVER_CONFIG_INIT(&config, DnUmAdd);
    return WdfDriverCreate(driver, path, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}

BOOL WINAPI _DllMainCRTStartup(HINSTANCE inst, DWORD reason, LPVOID reserved) {
    UNREFERENCED_PARAMETER(inst);
    UNREFERENCED_PARAMETER(reason);
    UNREFERENCED_PARAMETER(reserved);
    return TRUE;
}

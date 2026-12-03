/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Bounded, read-only state reporting for the dada WLAN hardware worker. */
#include "../qcom-wlan/wcn7861.h"
#include "../dada-touch/drv/entry_trace.h"
#include "resource_contract.h"
#include "wmi_ready.h"

typedef struct { WDFDEVICE target; } DADA_WLAN_DIAG_CONTEXT;
WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DADA_WLAN_DIAG_CONTEXT, DadaWlanDiagContext);
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL DadaWlanSnapshot;
EVT_WDF_OBJECT_CONTEXT_CLEANUP DadaWlanDiagCleanup;

static VOID DadaWlanReadFactoryMac(WDFDRIVER driver, PWCN_DEVICE d)
{
    DECLARE_CONST_UNICODE_STRING(value, L"FactoryMacAddress");
    WDFKEY key;
    ULONG bytes = 0, type = 0;
    d->DadaFactoryMacValid = FALSE;
    RtlZeroMemory(d->DadaFactoryMac, sizeof(d->DadaFactoryMac));
    NTSTATUS status = WdfDriverOpenParametersRegistryKey(driver, KEY_READ,
                                                        WDF_NO_OBJECT_ATTRIBUTES, &key);
    if (NT_SUCCESS(status)) {
        status = WdfRegistryQueryValue(key, &value, sizeof(d->DadaFactoryMac),
                                      d->DadaFactoryMac, &bytes, &type);
        WdfRegistryClose(key);
        if (NT_SUCCESS(status)) {
            if (type == REG_BINARY && DwrMacValid(d->DadaFactoryMac, bytes))
                d->DadaFactoryMacValid = TRUE;
            else status = STATUS_INVALID_PARAMETER;
        }
    }
    if (!d->DadaFactoryMacValid) RtlZeroMemory(d->DadaFactoryMac, sizeof(d->DadaFactoryMac));
    DadaTrace(945, status);
}

VOID DadaWlanUnmap(PWCN_DEVICE d)
{
    PVOID pointers[] = {d->Bar, d->Config, d->Dbi, d->Parf};
    for (ULONG i = 0; i < DWL_MEMORY_RESOURCES; i++)
        if (pointers[i]) MmUnmapIoSpace(pointers[i], DwlMemoryResources[i].bytes);
    d->Bar = d->Config = d->Dbi = d->Parf = NULL;
}

NTSTATUS DadaWlanPrepare(PWCN_DEVICE d, WDFCMRESLIST resources)
{
    DWL_MEMORY_RESOURCE memory[DWL_MEMORY_RESOURCES];
    ULONG count = 0, interrupts = 0;
    for (ULONG i = 0; i < WdfCmResourceListGetCount(resources); i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR r = WdfCmResourceListGetDescriptor(resources, i);
        if (!r) return STATUS_DEVICE_CONFIGURATION_ERROR;
        if (r->Type == CmResourceTypeInterrupt) { interrupts++; continue; }
        if (r->Type != CmResourceTypeMemory || count >= DWL_MEMORY_RESOURCES)
            return STATUS_DEVICE_CONFIGURATION_ERROR;
        memory[count].base = r->u.Memory.Start.QuadPart; memory[count].bytes = r->u.Memory.Length;
        memory[count].read_only = !!(r->Flags & CM_RESOURCE_MEMORY_READ_ONLY); count++;
    }
    if (interrupts != 1 || !DwlMemoryContractValid(memory, count)) return STATUS_DEVICE_CONFIGURATION_ERROR;
    PUCHAR *pointers[] = {&d->Bar, &d->Config, &d->Dbi, &d->Parf};
    for (ULONG i = 0; i < count; i++) {
        PHYSICAL_ADDRESS address; address.QuadPart = memory[i].base;
        *pointers[i] = MmMapIoSpaceEx(address, memory[i].bytes,
            (memory[i].read_only ? PAGE_READONLY : PAGE_READWRITE) | PAGE_NOCACHE);
        if (!*pointers[i]) { DadaWlanUnmap(d); return STATUS_INSUFFICIENT_RESOURCES; }
    }
    d->BarLength = memory[0].bytes; d->ConfigLength = memory[1].bytes;
    d->DbiLength = memory[2].bytes; d->ParfLength = memory[3].bytes;
    DadaTrace(820, STATUS_SUCCESS);
    WcnDbiWrite(d, DBI_MSI_INTR0_MASK, MAXULONG);
    WcnDbiWrite(d, DBI_MSI_INTR0_ENABLE, 0);
    DadaTrace(821, STATUS_SUCCESS);
    DadaWlanStage(d, 1, STATUS_SUCCESS); return STATUS_SUCCESS;
}

VOID DadaWlanStage(PWCN_DEVICE d, ULONG stage, NTSTATUS status)
{
    InterlockedExchange((volatile LONG *)&d->DadaStatus, status);
    InterlockedExchange((volatile LONG *)&d->DadaStage, stage);
    DadaTrace(300 + stage, status);
}

VOID DadaWlanDeviceCleanup(WDFOBJECT object)
{
    PWCN_DEVICE d = WcnGetDevice(object);
    if (d->DadaDiag) { WdfObjectDelete(d->DadaDiag); d->DadaDiag = NULL; }
}

VOID DadaWlanDiagCleanup(WDFOBJECT object)
{
    WDFDEVICE target = DadaWlanDiagContext(object)->target;
    if (target) WdfObjectDereference(target);
}

NTSTATUS DadaWlanDiagCreate(WDFDRIVER driver, WDFDEVICE target)
{
    KeInitializeSpinLock(&WcnGetDevice(target)->DadaConnectLock);
    DadaWlanReadFactoryMac(driver, WcnGetDevice(target));
    DECLARE_CONST_UNICODE_STRING(security, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)");
    DECLARE_CONST_UNICODE_STRING(name, L"\\Device\\DadaWlanDiag");
    DECLARE_CONST_UNICODE_STRING(link, L"\\DosDevices\\DadaWlanDiag");
    PWDFDEVICE_INIT init = WdfControlDeviceInitAllocate(driver, &security);
    if (!init) return STATUS_INSUFFICIENT_RESOURCES;
    WdfDeviceInitSetIoType(init, WdfDeviceIoBuffered);
    WdfDeviceInitSetExclusive(init, FALSE);
    NTSTATUS status = WdfDeviceInitAssignName(init, &name);
    if (!NT_SUCCESS(status)) { WdfDeviceInitFree(init); return status; }
    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, DADA_WLAN_DIAG_CONTEXT);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    attrs.EvtCleanupCallback = DadaWlanDiagCleanup;
    WDFDEVICE device;
    status = WdfDeviceCreate(&init, &attrs, &device);
    if (!NT_SUCCESS(status)) { if (init) WdfDeviceInitFree(init); return status; }
    WdfObjectReference(target); DadaWlanDiagContext(device)->target = target;
    WcnGetDevice(target)->DadaDiag = device;
    status = WdfDeviceCreateSymbolicLink(device, &link);
    if (!NT_SUCCESS(status)) return status;
    WDF_IO_QUEUE_CONFIG queue;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queue, WdfIoQueueDispatchSequential);
    queue.PowerManaged = WdfFalse; queue.EvtIoDeviceControl = DadaWlanSnapshot;
    status = WdfIoQueueCreate(device, &queue, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
    if (NT_SUCCESS(status)) WdfControlFinishInitializing(device);
    return status;
}

VOID DadaWlanSnapshot(WDFQUEUE queue, WDFREQUEST request, size_t output, size_t input, ULONG code)
{
    if (code != DADA_WLAN_SNAPSHOT_IOCTL || input) {
        WdfRequestComplete(request, STATUS_INVALID_DEVICE_REQUEST); return;
    }
    DADA_WLAN_SNAPSHOT *s;
    size_t size = sizeof(*s);
    if (output >= sizeof(DADA_WLAN_GROUP_SNAPSHOT)) size = sizeof(DADA_WLAN_GROUP_SNAPSHOT);
    else if (output >= sizeof(DADA_WLAN_CONNECT_SNAPSHOT)) size = sizeof(DADA_WLAN_CONNECT_SNAPSHOT);
    else if (output >= sizeof(DADA_WLAN_EXTENDED_SNAPSHOT)) size = sizeof(DADA_WLAN_EXTENDED_SNAPSHOT);
    NTSTATUS status = WdfRequestRetrieveOutputBuffer(request, size, (PVOID *)&s, NULL);
    if (NT_SUCCESS(status)) {
        PWCN_DEVICE d = WcnGetDevice(DadaWlanDiagContext(WdfIoQueueGetDevice(queue))->target);
        RtlZeroMemory(s, sizeof(*s)); s->size = sizeof(*s); s->version = DADA_WLAN_SNAPSHOT_VERSION;
        s->stage = d->DadaStage; s->last_status = d->DadaStatus;
        s->interrupts = d->DadaInterrupts; s->worker_ticks = d->DadaWorkerTicks;
        s->mhi_ready = d->Mhi.Ready; s->mission_mode = d->Mhi.MissionMode;
        s->execution_environment = d->Mhi.Ee; s->system_error = d->Mhi.SysErr;
        s->qmi_step = d->Qmi.Step; s->qmi_failed = d->Qmi.Failed; s->board_id = d->Qmi.BoardId;
        s->wmi_ready = d->Ce.WmiReady; s->scan_state = d->Scan.State; s->ap_count = d->Scan.ApCount;
        s->runtime_ready = d->Runtime.Ready; s->runtime_errors = d->Runtime.RuntimeErrors;
        s->join_state = d->Join.State; s->join_failed = d->Join.Failed;
        s->dma_guard_reason = d->DadaDmaGuardReason; s->smmu = d->DadaSmmu;
        s->qmi_message = d->DadaQmiMsg; s->qmi_result = d->DadaQmiResult; s->qmi_error = d->DadaQmiError;
        if (size >= sizeof(DADA_WLAN_EXTENDED_SNAPSHOT)) {
            KIRQL irql;
            KeAcquireSpinLock(&d->DadaConnectLock, &irql);
            ((DADA_WLAN_EXTENDED_SNAPSHOT *)s)->scan = d->DadaWlanScan;
            if (size >= sizeof(DADA_WLAN_CONNECT_SNAPSHOT)) {
                DADA_WLAN_CONNECT_SNAPSHOT *full = (DADA_WLAN_CONNECT_SNAPSHOT *)s;
                full->last = d->DadaConnectLast;
                full->last_failed = d->DadaConnectFailed;
            }
            KeReleaseSpinLock(&d->DadaConnectLock, irql);
        }
        if (size == sizeof(DADA_WLAN_GROUP_SNAPSHOT)) {
            DADA_WLAN_GROUP_SNAPSHOT *group = (DADA_WLAN_GROUP_SNAPSHOT *)s;
            group->tkip_selected = d->DadaTkipSelected;
            group->tkip_keys_parsed = d->DadaTkipKeysParsed;
            group->tkip_keys_sent = d->DadaTkipKeysSent;
            group->tkip_keys_ready = d->DadaTkipKeysReady;
            group->tkip_rx = d->DadaTkipRx;
            group->tkip_mic_failures = d->DadaTkipMicFailures;
            group->station_group_tkip = d->Join.Ap.GroupTkip;
            group->station_authorized = d->Join.Authorized;
        }
        WdfRequestSetInformation(request, size);
    }
    WdfRequestComplete(request, status);
}

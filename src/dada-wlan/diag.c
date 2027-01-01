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
    DECLARE_CONST_UNICODE_STRING(psValue, L"EnableStaPowerSave");
    DECLARE_CONST_UNICODE_STRING(aspmValue, L"EnablePcieAspmL1");
    DECLARE_CONST_UNICODE_STRING(l1ssValue, L"EnablePcieL1ss");
    DECLARE_CONST_UNICODE_STRING(mhiLpmValue, L"EnableMhiLpm");
    DECLARE_CONST_UNICODE_STRING(mhiM3Value, L"EnableMhiM3");
    DECLARE_CONST_UNICODE_STRING(cestaValue, L"EnablePcieCesta");
    WDFKEY key;
    ULONG bytes = 0, type = 0, dword = 0;
    d->DadaFactoryMacValid = FALSE;
    d->StaPsDisabled = FALSE;
    d->EnablePcieAspmL1 = FALSE;
    d->EnablePcieL1ss = FALSE;
    d->EnableMhiLpm = FALSE;
    d->EnableMhiM3 = 0u;
    d->EnablePcieCesta = 0u;
    RtlZeroMemory(d->DadaFactoryMac, sizeof(d->DadaFactoryMac));
    NTSTATUS status = WdfDriverOpenParametersRegistryKey(driver, KEY_READ,
                                                        WDF_NO_OBJECT_ATTRIBUTES, &key);
    if (NT_SUCCESS(status)) {
        if (NT_SUCCESS(WdfRegistryQueryULong(key, &psValue, &dword)))
            d->StaPsDisabled = (dword == 0);
        if (NT_SUCCESS(WdfRegistryQueryULong(key, &aspmValue, &dword)))
            d->EnablePcieAspmL1 = (dword != 0);
        if (NT_SUCCESS(WdfRegistryQueryULong(key, &l1ssValue, &dword)))
            d->EnablePcieL1ss = (dword != 0);
        if (NT_SUCCESS(WdfRegistryQueryULong(key, &mhiLpmValue, &dword)))
            d->EnableMhiLpm = (dword != 0);
        if (NT_SUCCESS(WdfRegistryQueryULong(key, &mhiM3Value, &dword)))
            d->EnableMhiM3 = (dword <= 2u) ? dword : 2u;
        if (NT_SUCCESS(WdfRegistryQueryULong(key, &cestaValue, &dword)))
            d->EnablePcieCesta = (dword <= 2u) ? dword : 2u;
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
    DadaTrace(946, (d->StaPsDisabled ? 0u : 1u) | (d->EnablePcieAspmL1 ? 2u : 0u));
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
    PWCN_DEVICE d = WcnGetDevice(DadaWlanDiagContext(WdfIoQueueGetDevice(queue))->target);
    if (code == DADA_WLAN_SET_LPM_IOCTL) {
        ULONG *flags = NULL;
        NTSTATUS status = WdfRequestRetrieveInputBuffer(request, sizeof(*flags), (PVOID *)&flags, NULL);
        if (NT_SUCCESS(status)) {
            if (input != sizeof(*flags) || (*flags & ~0x3Fu)) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                BOOLEAN want_mhi = ((*flags & 1u) != 0);
                BOOLEAN want_l1ss = ((*flags & 2u) != 0);
                ULONG want_m3 = (*flags >> 2) & 3u;
                ULONG want_cesta = (*flags >> 4) & 3u;
                if (want_m3 > 2u) want_m3 = 2u;
                if (want_cesta > 2u) want_cesta = 2u;
                BOOLEAN reconfig = (want_l1ss != d->EnablePcieL1ss);
                d->EnableMhiLpm = want_mhi;
                d->EnablePcieL1ss = want_l1ss;
                d->EnableMhiM3 = want_m3;
                d->EnablePcieCesta = want_cesta;
                if (reconfig)
                    InterlockedExchange(&d->PendingLpmReconfig, 1);
                KeSetEvent(&d->WorkEvent, IO_NO_INCREMENT, FALSE);
            }
        }
        WdfRequestComplete(request, status);
        return;
    }
    if (input) {
        WdfRequestComplete(request, STATUS_INVALID_DEVICE_REQUEST); return;
    }
    if (code == DADA_WLAN_LPM_IOCTL) {
        DADA_WLAN_LPM_STATUS *l;
        NTSTATUS status = WdfRequestRetrieveOutputBuffer(request, sizeof(*l), (PVOID *)&l, NULL);
        if (NT_SUCCESS(status)) {
            RtlZeroMemory(l, sizeof(*l));
            l->size = sizeof(*l);
            l->version = DADA_WLAN_LPM_VERSION;
            l->enable_mhi_lpm = d->EnableMhiLpm ? 1u : 0u;
            l->enable_pcie_l1ss = d->EnablePcieL1ss ? 1u : 0u;
            l->mhi_lpm_active = d->Mhi.LpmActive ? 1u : 0u;
            l->pcie_l1ss_restored = d->PcieL1ssRestored ? 1u : 0u;
            l->mhi_state = d->Mhi.DeviceState;
            l->wake_asserted = d->Mhi.WakeAsserted ? 1u : 0u;
            l->m1_count = d->Mhi.M1Count;
            l->m2_count = d->Mhi.M2Count;
            l->m0_wake_count = d->Mhi.M0WakeCount;
            l->wake_deassert_count = d->Mhi.WakeDeassertCount;
            l->wake_timeouts = d->Mhi.WakeTimeouts;
            l->ep_devcap2 = d->PcieDevCap2;
            l->ep_devctl2_now = d->PcieDevCtl2Now;
            l->rp_devcap2 = d->PcieRpDevCap2;
            l->rp_devctl2_now = d->PcieRpDevCtl2Now;
            l->ep_l1ss_off = d->PcieL1ssCapOff;
            l->ep_l1ss_cap = d->PcieL1ssCap;
            l->ep_l1ss_ctl1_now = d->PcieL1ssCtl1Now;
            l->ep_l1ss_ctl2_now = d->PcieL1ssCtl2Now;
            l->rp_l1ss_off = d->PcieRpL1ssCapOff;
            l->rp_l1ss_cap = d->PcieRpL1ssCap;
            l->rp_l1ss_ctl1_now = d->PcieRpL1ssCtl1Now;
            l->rp_l1ss_ctl2_now = d->PcieRpL1ssCtl2Now;
            l->ep_lnkctl_now = d->PcieLnkCtlNow;
            l->rp_lnkctl_now = d->PcieRpLnkCtlNow;
            WdfRequestSetInformation(request, sizeof(*l));
        }
        WdfRequestComplete(request, status);
        return;
    }
    if (code == DADA_WLAN_POWER_IOCTL) {
        DADA_WLAN_POWER_STATUS *p;
        NTSTATUS status = WdfRequestRetrieveOutputBuffer(request, sizeof(*p), (PVOID *)&p, NULL);
        if (NT_SUCCESS(status)) {
            RtlZeroMemory(p, sizeof(*p));
            p->size = sizeof(*p);
            p->version = DADA_WLAN_POWER_VERSION;
            p->sta_ps_disabled = d->StaPsDisabled ? 1u : 0u;
            p->enable_aspm_l1 = d->EnablePcieAspmL1 ? 1u : 0u;
            p->twt_state = d->Join.TwtState;
            p->twt_enable0 = d->Ce.TwtEnable[0];
            p->twt_enable1 = d->Ce.TwtEnable[1];
            p->ap_he_twt = (d->Join.Ap.He && (d->Join.Ap.HeCap[0] & 4)) ? 1u : 0u;
            p->ps_entries = d->StaPsEntries;
            p->ps_exits = d->StaPsExits;
            p->tx_frames = d->Join.TxFrames;
            p->rx_frames = d->Join.RxFrames;
            p->ep_express_cap = d->PcieExpressCap;
            p->ep_lnkcap = d->PcieLnkCap;
            p->ep_lnkctl_saved = d->PcieLnkCtlSaved;
            p->ep_lnkctl_now = d->PcieLnkCtlNow;
            p->rp_express_cap = d->PcieRpExpressCap;
            p->rp_lnkcap = d->PcieRpLnkCap;
            p->rp_lnkctl_saved = d->PcieRpLnkCtlSaved;
            p->rp_lnkctl_now = d->PcieRpLnkCtlNow;
            p->aspm_restored = d->PcieAspmRestored ? 1u : 0u;
            p->wake_asserted = d->Mhi.WakeAsserted ? 1u : 0u;
            WdfRequestSetInformation(request, sizeof(*p));
        }
        WdfRequestComplete(request, status);
        return;
    }
    if (code != DADA_WLAN_SNAPSHOT_IOCTL) {
        WdfRequestComplete(request, STATUS_INVALID_DEVICE_REQUEST); return;
    }
    DADA_WLAN_SNAPSHOT *s;
    size_t size = sizeof(*s);
    if (output >= sizeof(DADA_WLAN_GROUP_SNAPSHOT)) size = sizeof(DADA_WLAN_GROUP_SNAPSHOT);
    else if (output >= sizeof(DADA_WLAN_CONNECT_SNAPSHOT)) size = sizeof(DADA_WLAN_CONNECT_SNAPSHOT);
    else if (output >= sizeof(DADA_WLAN_EXTENDED_SNAPSHOT)) size = sizeof(DADA_WLAN_EXTENDED_SNAPSHOT);
    NTSTATUS status = WdfRequestRetrieveOutputBuffer(request, size, (PVOID *)&s, NULL);
    if (NT_SUCCESS(status)) {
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

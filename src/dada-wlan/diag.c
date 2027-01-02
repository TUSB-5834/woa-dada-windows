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

#include "../platform/pkg_dir.h"

static int DadaHexNibble(UCHAR ch)
{
    if (ch >= '0' && ch <= '9') return (int)(ch - '0');
    if (ch >= 'a' && ch <= 'f') return (int)(ch - 'a' + 10);
    if (ch >= 'A' && ch <= 'F') return (int)(ch - 'A' + 10);
    return -1;
}

static BOOLEAN DadaParseWlanMacFile(const UCHAR *buf, ULONG len, UCHAR outMac[6])
{
    if (!buf || !len) return FALSE;
    /* Support raw 6-byte binary MAC */
    if (len == 6u && DwrMacValid(buf, 6u)) {
        RtlCopyMemory(outMac, buf, 6u);
        return TRUE;
    }
    /* Support Android /mnt/vendor/persist/wlan/wlan_mac.bin ("wlan0=7438229779e4" or "74:38:22:97:79:e4") */
    ULONG pos = 0u;
    for (ULONG i = 0; i < len; i++) {
        if (buf[i] == '=') {
            pos = i + 1u;
            break;
        }
    }
    UCHAR mac[6];
    ULONG count = 0u;
    int hi = -1;
    for (ULONG i = pos; i < len && count < 6u; i++) {
        UCHAR ch = buf[i];
        if (ch == '\r' || ch == '\n') break;
        if (ch == ':' || ch == '-' || ch == ' ' || ch == '\t') continue;
        int nib = DadaHexNibble(ch);
        if (nib < 0) return FALSE;
        if (hi < 0) {
            hi = nib;
        } else {
            mac[count++] = (UCHAR)((hi << 4) | nib);
            hi = -1;
        }
    }
    if (count == 6u && DwrMacValid(mac, 6u)) {
        RtlCopyMemory(outMac, mac, 6u);
        return TRUE;
    }
    return FALSE;
}

static BOOLEAN DadaReadWlanMacFromPath(PCWSTR filePath, UCHAR outMac[6])
{
    UNICODE_STRING name;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK io;
    HANDLE f = NULL;
    RtlInitUnicodeString(&name, filePath);
    InitializeObjectAttributes(&oa, &name, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    NTSTATUS st = ZwCreateFile(&f, FILE_READ_DATA | SYNCHRONIZE, &oa, &io, NULL, 0,
                               FILE_SHARE_READ, FILE_OPEN,
                               FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
    if (!NT_SUCCESS(st)) return FALSE;
    UCHAR buf[128];
    RtlZeroMemory(buf, sizeof(buf));
    st = ZwReadFile(f, NULL, NULL, NULL, &io, buf, sizeof(buf) - 1u, NULL, NULL);
    ZwClose(f);
    if (!NT_SUCCESS(st) || io.Information == 0) return FALSE;
    return DadaParseWlanMacFile(buf, (ULONG)io.Information, outMac);
}

static VOID DadaWlanReadFactoryMac(WDFDRIVER driver, PWCN_DEVICE d)
{
    DECLARE_CONST_UNICODE_STRING(value, L"FactoryMacAddress");
    DECLARE_CONST_UNICODE_STRING(psValue, L"EnableStaPowerSave");
    DECLARE_CONST_UNICODE_STRING(aspmValue, L"EnablePcieAspmL1");
    DECLARE_CONST_UNICODE_STRING(l1ssValue, L"EnablePcieL1ss");
    DECLARE_CONST_UNICODE_STRING(mhiLpmValue, L"EnableMhiLpm");
    DECLARE_CONST_UNICODE_STRING(mhiM3Value, L"EnableMhiM3");
    DECLARE_CONST_UNICODE_STRING(cestaValue, L"EnablePcieCesta");
    WDFKEY key = NULL;
    ULONG bytes = 0, type = 0, dword = 0;
    d->DadaFactoryMacValid = FALSE;
    d->StaPsDisabled = FALSE;
    d->EnablePcieAspmL1 = FALSE;
    d->EnablePcieL1ss = FALSE;
    d->EnableMhiLpm = FALSE;
    d->EnableMhiM3 = 0u;
    d->EnablePcieCesta = 0u;
    RtlZeroMemory(d->DadaFactoryMac, sizeof(d->DadaFactoryMac));

    /* 1. Prefer external extracted wlan_mac.bin (\SystemRoot\System32\drivers\dada-wlan\wlan_mac.bin),
     *    then DadaFirmware extension INF (%13%\dada-wlan\wlan_mac.bin). */
    BOOLEAN fromExternalFile = DadaReadWlanMacFromPath(L"\\SystemRoot\\System32\\drivers\\dada-wlan\\wlan_mac.bin",
                                                       d->DadaFactoryMac);
    if (!fromExternalFile) {
        WCHAR fwMacPath[DADA_PKG_DIR_MAX_CHARS];
        if (DadaFwDirBuildPath(L"dada-wlan\\wlan_mac.bin", fwMacPath, RTL_NUMBER_OF(fwMacPath)) &&
            DadaReadWlanMacFromPath(fwMacPath, d->DadaFactoryMac)) {
            fromExternalFile = TRUE;
        }
    }
    if (fromExternalFile) {
        d->DadaFactoryMacValid = TRUE;
    }

    NTSTATUS status = WdfDriverOpenParametersRegistryKey(driver, KEY_READ | KEY_SET_VALUE,
                                                        WDF_NO_OBJECT_ATTRIBUTES, &key);
    if (!NT_SUCCESS(status)) {
        status = WdfDriverOpenParametersRegistryKey(driver, KEY_READ,
                                                    WDF_NO_OBJECT_ATTRIBUTES, &key);
    }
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
        if (fromExternalFile) {
            /* Persist external wlan_mac.bin into Parameters\FactoryMacAddress for diagnostics/tools. */
            (VOID)WdfRegistryAssignValue(key, &value, REG_BINARY, sizeof(d->DadaFactoryMac), d->DadaFactoryMac);
        } else {
            status = WdfRegistryQueryValue(key, &value, sizeof(d->DadaFactoryMac),
                                          d->DadaFactoryMac, &bytes, &type);
            if (NT_SUCCESS(status)) {
                if (type == REG_BINARY && DwrMacValid(d->DadaFactoryMac, bytes))
                    d->DadaFactoryMacValid = TRUE;
                else status = STATUS_INVALID_PARAMETER;
            }
        }
        WdfRegistryClose(key);
    }
    /* 3. Fallback to wlan_mac.bin packaged inside DriverStore (%13%\dada-wlan\wlan_mac.bin). */
    if (!d->DadaFactoryMacValid) {
        WCHAR pkgMacPath[DADA_PKG_DIR_MAX_CHARS];
        if (DadaPkgDirBuildPath(L"dada-wlan\\wlan_mac.bin", pkgMacPath, RTL_NUMBER_OF(pkgMacPath)) &&
            DadaReadWlanMacFromPath(pkgMacPath, d->DadaFactoryMac)) {
            d->DadaFactoryMacValid = TRUE;
            status = STATUS_SUCCESS;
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

static volatile LONG gDadaFailCount = 0;

static VOID DadaWlanRegSetU32(WDFKEY key, PCWSTR name, ULONG value)
{
    UNICODE_STRING u;
    RtlInitUnicodeString(&u, name);
    (VOID)WdfRegistryAssignULong(key, &u, value);
}

VOID DadaWlanRecordFailure(PWCN_DEVICE d, ULONG stage, NTSTATUS status, ULONGLONG startMs)
{
    if (!d || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    WDFKEY key;
    if (!NT_SUCCESS(WdfDriverOpenParametersRegistryKey(WdfGetDriver(), KEY_SET_VALUE,
                                                       WDF_NO_OBJECT_ATTRIBUTES, &key)))
        return;
    ULONGLONG now = (ULONGLONG)WcnNowMs();
    BOOLEAN cestaSleep = (InterlockedCompareExchange(&d->CestaInDrv, 0, 0) != 0);
    ULONG wmiFlags = (d->Ce.Initialized ? 1u : 0u) |
                     (d->Ce.WmiInitSent ? 2u : 0u) |
                     (d->Dp.ReadyForWmi ? 4u : 0u) |
                     (d->Ce.WmiReady ? 8u : 0u) |
                     (d->Ce.WmiServiceReadyExt2 ? 16u : 0u) |
                     (d->Qrtr.WlfwFound ? 32u : 0u);
    ULONG pciId = 0xEEEEEEEEu, pcieCmd = 0xEEEEEEEEu;
    ULONG mhiHwStatus = 0xEEEEEEEEu, mhiHwEe = 0xEEEEEEEEu, bhiStatus = 0xEEEEEEEEu;
    ULONG mhiCtrl = 0xEEEEEEEEu, bhiTxDb = 0xEEEEEEEEu, bhiImgSize = 0xEEEEEEEEu;
    ULONG msiStatus = 0xEEEEEEEEu, msiEnable = 0xEEEEEEEEu;
    if (!cestaSleep) {
        if (d->Config && d->ConfigLength >= 0x08u) {
            pciId = READ_REGISTER_ULONG((volatile ULONG *)d->Config);
            pcieCmd = READ_REGISTER_ULONG((volatile ULONG *)(d->Config + 0x04u));
        }
        if (d->Bar && d->BarLength >= (MHI_STATUS + 4u)) {
            mhiCtrl = READ_REGISTER_ULONG((volatile ULONG *)(d->Bar + MHI_CTRL));
            mhiHwStatus = READ_REGISTER_ULONG((volatile ULONG *)(d->Bar + MHI_STATUS));
            if (d->Mhi.Bhi && d->Mhi.Bhi + BHI_EXECENV + 4u <= d->BarLength)
                mhiHwEe = READ_REGISTER_ULONG((volatile ULONG *)(d->Bar + d->Mhi.Bhi + BHI_EXECENV));
            if (d->Mhi.Bhi && d->Mhi.Bhi + BHI_STATUS + 4u <= d->BarLength)
                bhiStatus = READ_REGISTER_ULONG((volatile ULONG *)(d->Bar + d->Mhi.Bhi + BHI_STATUS));
            if (d->Mhi.Bhi && d->Mhi.Bhi + BHI_IMGTXDB + 4u <= d->BarLength)
                bhiTxDb = READ_REGISTER_ULONG((volatile ULONG *)(d->Bar + d->Mhi.Bhi + BHI_IMGTXDB));
            if (d->Mhi.Bhi && d->Mhi.Bhi + BHI_IMGSIZE + 4u <= d->BarLength)
                bhiImgSize = READ_REGISTER_ULONG((volatile ULONG *)(d->Bar + d->Mhi.Bhi + BHI_IMGSIZE));
        }
        if (d->Dbi && d->DbiLength >= (DBI_MSI_INTR0_STATUS + 4u)) {
            msiEnable = READ_REGISTER_ULONG((volatile ULONG *)(d->Dbi + DBI_MSI_INTR0_ENABLE));
            msiStatus = READ_REGISTER_ULONG((volatile ULONG *)(d->Dbi + DBI_MSI_INTR0_STATUS));
        }
    }
    DadaWlanRegSetU32(key, L"LastFailCount", (ULONG)InterlockedIncrement(&gDadaFailCount));
    DadaWlanRegSetU32(key, L"LastFailStage", stage);
    DadaWlanRegSetU32(key, L"LastFailStatus", (ULONG)status);
    DadaWlanRegSetU32(key, L"LastFailWorkerStage", d->DadaStage);
    DadaWlanRegSetU32(key, L"LastFailWorkerStatus", d->DadaStatus);
    DadaWlanRegSetU32(key, L"LastFailAttempt", (ULONG)d->DadaInitAttempt);
    DadaWlanRegSetU32(key, L"LastFailElapsedMs", (now >= startMs) ? (ULONG)(now - startMs) : 0u);
    DadaWlanRegSetU32(key, L"LastFailMhiBhi", d->Mhi.Bhi);
    DadaWlanRegSetU32(key, L"LastFailMhiReady", d->Mhi.Ready ? 1u : 0u);
    DadaWlanRegSetU32(key, L"LastFailMhiMission", d->Mhi.MissionMode ? 1u : 0u);
    DadaWlanRegSetU32(key, L"LastFailMhiEe", d->Mhi.Ee);
    DadaWlanRegSetU32(key, L"LastFailMhiState", d->Mhi.DeviceState);
    DadaWlanRegSetU32(key, L"LastFailMhiSysErr", d->Mhi.SysErr ? 1u : 0u);
    DadaWlanRegSetU32(key, L"LastFailQmiStep", d->Qmi.Step);
    DadaWlanRegSetU32(key, L"LastFailQmiMsg", d->DadaQmiMsg);
    DadaWlanRegSetU32(key, L"LastFailQmiFailed", d->Qmi.Failed ? 1u : 0u);
    DadaWlanRegSetU32(key, L"LastFailDmaGuard", d->DadaDmaGuardReason);
    DadaWlanRegSetU32(key, L"LastFailIrqs", d->DadaInterrupts);
    DadaWlanRegSetU32(key, L"LastFailWmiFlags", wmiFlags);
    DadaWlanRegSetU32(key, L"LastFailPciId", pciId);
    DadaWlanRegSetU32(key, L"LastFailPcieCmd", pcieCmd);
    DadaWlanRegSetU32(key, L"LastFailMhiCtrl", mhiCtrl);
    DadaWlanRegSetU32(key, L"LastFailMhiHwStatus", mhiHwStatus);
    DadaWlanRegSetU32(key, L"LastFailMhiHwEe", mhiHwEe);
    DadaWlanRegSetU32(key, L"LastFailBhiStatus", bhiStatus);
    DadaWlanRegSetU32(key, L"LastFailBhiImgTxDb", bhiTxDb);
    DadaWlanRegSetU32(key, L"LastFailBhiImgSize", bhiImgSize);
    DadaWlanRegSetU32(key, L"LastFailSwResetCount", d->DadaSwResetCount);
    DadaWlanRegSetU32(key, L"LastFailLtssmBefore", d->DadaLastLtssmBefore);
    DadaWlanRegSetU32(key, L"LastFailHotRstBefore", d->DadaLastHotRstBefore);
    DadaWlanRegSetU32(key, L"LastFailGlobalRstBefore", d->DadaLastGlobalRstBefore);
    DadaWlanRegSetU32(key, L"LastFailGlobalRstAfter", d->DadaLastGlobalRstAfter);
    DadaWlanRegSetU32(key, L"LastFailMhiCtrlPreRst", d->DadaLastMhiCtrlPreReset);
    DadaWlanRegSetU32(key, L"LastFailMhiStatPreRst", d->DadaLastMhiStatusPreReset);
    DadaWlanRegSetU32(key, L"LastFailMhiCtrlPostRst", d->DadaLastMhiCtrlPostReset);
    DadaWlanRegSetU32(key, L"LastFailMhiStatPostRst", d->DadaLastMhiStatusPostReset);
    DadaWlanRegSetU32(key, L"LastFailBhiSizeWritten", d->DadaLastBhiSizeWritten);
    DadaWlanRegSetU32(key, L"LastFailBhiSeqWritten", d->DadaLastBhiSeqWritten);
    DadaWlanRegSetU32(key, L"LastFailMhiRstClrMs", d->DadaMhiResetClearMs);
    DadaWlanRegSetU32(key, L"LastFailMsiEnable", msiEnable);
    DadaWlanRegSetU32(key, L"LastFailMsiStatus", msiStatus);
    WdfRegistryClose(key);
}

VOID DadaWlanRecordOk(PWCN_DEVICE d, ULONGLONG startMs)
{
    if (!d || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    WDFKEY key;
    if (!NT_SUCCESS(WdfDriverOpenParametersRegistryKey(WdfGetDriver(), KEY_SET_VALUE,
                                                       WDF_NO_OBJECT_ATTRIBUTES, &key)))
        return;
    ULONGLONG now = (ULONGLONG)WcnNowMs();
    BOOLEAN cestaSleep = (InterlockedCompareExchange(&d->CestaInDrv, 0, 0) != 0);
    ULONG pcieCmd = 0xEEEEEEEEu, mhiHwStatus = 0xEEEEEEEEu, mhiHwEe = 0xEEEEEEEEu, bhiStatus = 0xEEEEEEEEu;
    if (!cestaSleep) {
        if (d->Config && d->ConfigLength >= 0x08u)
            pcieCmd = READ_REGISTER_ULONG((volatile ULONG *)(d->Config + 0x04u));
        if (d->Bar && d->BarLength >= (MHI_STATUS + 4u)) {
            mhiHwStatus = READ_REGISTER_ULONG((volatile ULONG *)(d->Bar + MHI_STATUS));
            if (d->Mhi.Bhi && d->Mhi.Bhi + BHI_EXECENV + 4u <= d->BarLength)
                mhiHwEe = READ_REGISTER_ULONG((volatile ULONG *)(d->Bar + d->Mhi.Bhi + BHI_EXECENV));
            if (d->Mhi.Bhi && d->Mhi.Bhi + BHI_STATUS + 4u <= d->BarLength)
                bhiStatus = READ_REGISTER_ULONG((volatile ULONG *)(d->Bar + d->Mhi.Bhi + BHI_STATUS));
        }
    }
    DadaWlanRegSetU32(key, L"LastOkAttempt", (ULONG)d->DadaInitAttempt);
    DadaWlanRegSetU32(key, L"LastOkElapsedMs", (now >= startMs) ? (ULONG)(now - startMs) : 0u);
    DadaWlanRegSetU32(key, L"LastOkPcieCmd", pcieCmd);
    DadaWlanRegSetU32(key, L"LastOkMhiHwStatus", mhiHwStatus);
    DadaWlanRegSetU32(key, L"LastOkMhiHwEe", mhiHwEe);
    DadaWlanRegSetU32(key, L"LastOkBhiStatus", bhiStatus);
    DadaWlanRegSetU32(key, L"LastOkSwResetCount", d->DadaSwResetCount);
    DadaWlanRegSetU32(key, L"LastOkMhiCtrlPreRst", d->DadaLastMhiCtrlPreReset);
    DadaWlanRegSetU32(key, L"LastOkMhiStatPreRst", d->DadaLastMhiStatusPreReset);
    DadaWlanRegSetU32(key, L"LastOkMhiCtrlPostRst", d->DadaLastMhiCtrlPostReset);
    DadaWlanRegSetU32(key, L"LastOkMhiStatPostRst", d->DadaLastMhiStatusPostReset);
    DadaWlanRegSetU32(key, L"LastOkMhiRstClrMs", d->DadaMhiResetClearMs);
    WdfRegistryClose(key);
}

VOID DadaWlanTraceStep(PCWSTR Name, ULONG Value)
{
    if (!Name || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    WDFKEY key = NULL;
    if (!NT_SUCCESS(WdfDriverOpenParametersRegistryKey(WdfGetDriver(), KEY_SET_VALUE,
                                                       WDF_NO_OBJECT_ATTRIBUTES, &key)))
        return;
    DadaWlanRegSetU32(key, Name, Value);
    WdfRegistryClose(key);
}

VOID DadaWlanDeviceCleanup(WDFOBJECT object)
{
    PWCN_DEVICE d = WcnGetDevice(object);
    DadaWlanTraceStep(L"LastDeviceCleanup", 1u);
    if (d->DadaDiag) { WdfObjectDelete(d->DadaDiag); d->DadaDiag = NULL; }
    DadaWlanTraceStep(L"LastDeviceCleanup", 2u);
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

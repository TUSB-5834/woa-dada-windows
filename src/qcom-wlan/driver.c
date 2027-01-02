/* KMDF resource and power lifecycle; passive-level radio worker. */
#include <ntifs.h> /* documented ZwWaitForSingleObject for thread-create rollback */
#include "wcn7861.h"

#ifdef DADA_WLAN
#include "../dada-touch/drv/entry_trace.h"
#include "../platform/lock.h"
#define DADA_PKG_DIR_DEFINE
#include "../platform/pkg_dir.h"
#define WCN_FIRMWARE_PATH L"\\SystemRoot\\System32\\drivers\\dada-wlan\\amss.bin"
DRIVER_INITIALIZE DadaWlanImageEntry;
DRIVER_INITIALIZE FxDriverEntry;
void __security_init_cookie(void);
__declspec(safebuffers) NTSTATUS DadaWlanImageEntry(PDRIVER_OBJECT object, PUNICODE_STRING path)
{
    __security_init_cookie(); DadaTraceInit(path); DadaTrace(1, STATUS_SUCCESS);
    NTSTATUS status = FxDriverEntry(object, path); DadaTrace(3, status); return status;
}
#else
#define WCN_FIRMWARE_PATH L"\\SystemRoot\\System32\\drivers\\wcn7861\\amss.bin"
#endif

DRIVER_INITIALIZE DriverEntry;
EVT_WDF_DRIVER_DEVICE_ADD WcnEvtDeviceAdd;
EVT_WDF_DEVICE_PREPARE_HARDWARE WcnEvtPrepareHardware;
EVT_WDF_DEVICE_RELEASE_HARDWARE WcnEvtReleaseHardware;
EVT_WDF_DEVICE_D0_ENTRY_POST_INTERRUPTS_ENABLED WcnEvtD0EntryPostInterruptsEnabled;
EVT_WDF_DEVICE_D0_EXIT_PRE_INTERRUPTS_DISABLED WcnEvtD0ExitPreInterruptsDisabled;
EVT_WDF_INTERRUPT_ISR WcnEvtIsr;
EVT_WDF_INTERRUPT_DPC WcnEvtDpc;
KSTART_ROUTINE WcnThread;

LONGLONG
WcnNowMs (
    VOID
    )
{
    return (LONGLONG)(KeQueryInterruptTime () / 10000);
}

VOID
WcnSleep (
    _In_ ULONG Milliseconds
    )
{
    LARGE_INTEGER Interval;

    Interval.QuadPart = -10000LL * Milliseconds;
    KeDelayExecutionThread (KernelMode, FALSE, &Interval);
}

/* Waits for an interrupt (or a stop request); returns FALSE on timeout. */
BOOLEAN
WcnWait (
    _In_ PWCN_DEVICE Dev,
    _In_ ULONG Milliseconds
    )
{
    LARGE_INTEGER Timeout;

    Timeout.QuadPart = -10000LL * Milliseconds;
    return KeWaitForSingleObject (&Dev->WorkEvent, Executive, KernelMode, FALSE, &Timeout) == STATUS_SUCCESS;
}

NTSTATUS
WcnReadFile (
    _In_ PCWSTR Path,
    _Outptr_ PUCHAR *Data,
    _Out_ SIZE_T *Size
    )
{
    OBJECT_ATTRIBUTES Attributes;
    UNICODE_STRING Name;
    IO_STATUS_BLOCK Iosb;
    FILE_STANDARD_INFORMATION Info;
    HANDLE File = NULL;
    PUCHAR Buffer;
    NTSTATUS Status = STATUS_OBJECT_NAME_NOT_FOUND;

    *Data = NULL;
    *Size = 0;

    /* Prefer external extracted firmware (\SystemRoot\System32\drivers\dada-wlan\),
     * falling back to DriverStore (%13%\dada-wlan\). */
    RtlInitUnicodeString (&Name, Path);
    InitializeObjectAttributes (&Attributes, &Name, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    Status = ZwCreateFile (&File, GENERIC_READ | SYNCHRONIZE, &Attributes, &Iosb, NULL, FILE_ATTRIBUTE_NORMAL,
                           FILE_SHARE_READ, FILE_OPEN, FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
#ifdef DADA_WLAN
    if (!NT_SUCCESS(Status)) {
        const WCHAR *leaf = Path;
        for (const WCHAR *p = Path; *p; p++) {
            if (*p == L'\\' || *p == L'/') leaf = p + 1;
        }
        WCHAR rel[96];
        WCHAR pkgPath[DADA_PKG_DIR_MAX_CHARS];
        UNICODE_STRING relU;
        RtlInitEmptyUnicodeString(&relU, rel, sizeof(rel));
        if (*leaf &&
            NT_SUCCESS(RtlAppendUnicodeToString(&relU, L"dada-wlan\\")) &&
            NT_SUCCESS(RtlAppendUnicodeToString(&relU, leaf))) {
            /* 2. DadaFirmware extension INF DriverStore (%13%\dada-wlan\) */
            if (DadaFwDirBuildPath(rel, pkgPath, RTL_NUMBER_OF(pkgPath))) {
                RtlInitUnicodeString(&Name, pkgPath);
                InitializeObjectAttributes(&Attributes, &Name, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
                Status = ZwCreateFile(&File, GENERIC_READ | SYNCHRONIZE, &Attributes, &Iosb, NULL, FILE_ATTRIBUTE_NORMAL,
                                      FILE_SHARE_READ, FILE_OPEN, FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
            }
            /* 3. Own DriverStore (%13%\dada-wlan\) fallback */
            if (!NT_SUCCESS(Status) && DadaPkgDirBuildPath(rel, pkgPath, RTL_NUMBER_OF(pkgPath))) {
                RtlInitUnicodeString(&Name, pkgPath);
                InitializeObjectAttributes(&Attributes, &Name, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
                Status = ZwCreateFile(&File, GENERIC_READ | SYNCHRONIZE, &Attributes, &Iosb, NULL, FILE_ATTRIBUTE_NORMAL,
                                      FILE_SHARE_READ, FILE_OPEN, FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
            }
        }
    }
#endif
    if (!NT_SUCCESS (Status)) {
        return Status;
    }

    Status = ZwQueryInformationFile (File, &Iosb, &Info, sizeof (Info), FileStandardInformation);
    if (NT_SUCCESS (Status) && (Info.EndOfFile.QuadPart == 0 || Info.EndOfFile.QuadPart > 64 * 1024 * 1024)) {
        Status = STATUS_INVALID_IMAGE_FORMAT;
    }
    if (NT_SUCCESS (Status)) {
        Buffer = ExAllocatePool2 (POOL_FLAG_PAGED, (SIZE_T)Info.EndOfFile.QuadPart, WCN_TAG);
        if (Buffer == NULL) {
            Status = STATUS_INSUFFICIENT_RESOURCES;
        } else {
            Status = ZwReadFile (File, NULL, NULL, NULL, &Iosb, Buffer, Info.EndOfFile.LowPart, NULL, NULL);
            if (NT_SUCCESS (Status) && Iosb.Information != Info.EndOfFile.LowPart) {
                Status = STATUS_END_OF_FILE;
            }
            if (NT_SUCCESS (Status)) {
                *Data = Buffer;
                *Size = Info.EndOfFile.LowPart;
            } else {
                ExFreePoolWithTag (Buffer, WCN_TAG);
            }
        }
    }

    ZwClose (File);
    return Status;
}

NTSTATUS
WcnDmaAllocAligned (
    _In_ PWCN_DEVICE Dev,
    _In_ SIZE_T Length,
    _In_ ULONG AlignmentMask,
    _Out_ PWCN_DMA Dma
    )
{
    NTSTATUS Status;
    WDF_COMMON_BUFFER_CONFIG Config;

    RtlZeroMemory (Dma, sizeof (*Dma));
    WDF_COMMON_BUFFER_CONFIG_INIT (&Config, AlignmentMask);
    Status = WdfCommonBufferCreateWithConfig (Dev->DmaEnabler, Length, &Config,
                                             WDF_NO_OBJECT_ATTRIBUTES, &Dma->Buffer);
    if (!NT_SUCCESS (Status)) {
        return Status;
    }
    Dma->Va = WdfCommonBufferGetAlignedVirtualAddress (Dma->Buffer);
    Dma->La = (ULONG64)WdfCommonBufferGetAlignedLogicalAddress (Dma->Buffer).QuadPart;
    Dma->Length = Length;
    /* WDF_COMMON_BUFFER_CONFIG: for alignment above PAGE_SIZE only the
     * device logical address is guaranteed to meet that alignment. The CPU
     * virtual address may merely be page-aligned (e.g. QMI 8-MiB chunks).
     * Keep full logical alignment and 32-bit range checks, not a VA==LA rule.
     */
    if (!Length || Dma->La > MAXULONG || Length - 1 > MAXULONG - Dma->La ||
        (Dma->La & AlignmentMask) != 0 ||
        (AlignmentMask < PAGE_SIZE && ((ULONG_PTR)Dma->Va & AlignmentMask) != 0)) {

        WdfObjectDelete (Dma->Buffer);
        RtlZeroMemory (Dma, sizeof (*Dma));
        return STATUS_INSUFFICIENT_RESOURCES;
    }
#ifdef DADA_WLAN
    /* The selected SMMU path is physical bypass. Reject translated/nonlinear
     * logical buffers before handing any address to the endpoint. */
    for (SIZE_T off = 0; off < Length; off += PAGE_SIZE) {
        PHYSICAL_ADDRESS physical = MmGetPhysicalAddress((PUCHAR)Dma->Va + off);
        if ((ULONG64)physical.QuadPart != Dma->La + off) {
            Dev->DadaDmaGuardReason = 30;
            WdfObjectDelete(Dma->Buffer); RtlZeroMemory(Dma, sizeof(*Dma));
            return STATUS_DEVICE_CONFIGURATION_ERROR;
        }
    }
#endif
    RtlZeroMemory (Dma->Va, Length);
    return STATUS_SUCCESS;
}

NTSTATUS
WcnDmaAlloc (
    _In_ PWCN_DEVICE Dev,
    _In_ SIZE_T Length,
    _Out_ PWCN_DMA Dma
    )
{
    return WcnDmaAllocAligned (Dev, Length, FILE_OCTA_ALIGNMENT, Dma);
}

VOID
WcnThread (
    _In_ PVOID Context
    )
{
    PWCN_DEVICE Dev = Context;
    NTSTATUS Status;
#ifdef DADA_WLAN
    ULONGLONG StartMs = (ULONGLONG)WcnNowMs();
    ULONG FailStage = 2;
    DadaTrace(810, STATUS_SUCCESS);
#endif
    Status = WcnPcieSetup (Dev); WCN_RECORD(Dev, 2, Status);
    if (NT_SUCCESS (Status)) {
#ifdef DADA_WLAN
        FailStage = 3;
#endif
        Status = WcnPcieConfigSid (Dev); WCN_RECORD(Dev, 3, Status);
    }
    if (NT_SUCCESS (Status)) {
#ifdef DADA_WLAN
        FailStage = 4;
        Status = WcnSmmuSetup (Dev);
#else
        Status = WcnSmmuSetup ();
#endif
        WCN_RECORD(Dev, 4, Status);
    }
#ifdef DADA_WLAN_AUDIT_ONLY
    /* Probe the guarded PCIe/SMMU path without firmware or endpoint DMA. */
    DadaTrace(890, Status);
    PsTerminateSystemThread(Status);
    return;
#else
    if (NT_SUCCESS (Status)) {
#ifdef DADA_WLAN
        FailStage = 5;
#endif
        Status = WcnReadFile (WCN_FIRMWARE_PATH, &Dev->Firmware, &Dev->FirmwareSize); WCN_RECORD(Dev, 5, Status);
    }
    if (NT_SUCCESS (Status)) {
#ifdef DADA_WLAN
        PLATFORM_LOCK_GUARD wcnGuard = {0};
        (VOID)PlatformWcnRadioLockAcquire(&wcnGuard);
        FailStage = 6;
#endif
#ifdef DADA_WLAN
        for (ULONG bootTry = 0u; bootTry < 3u && !Dev->Stop; bootTry++) {
            if (bootTry > 0u) {
                DadaWlanRecordFailure(Dev, FailStage, Status, StartMs);
                WcnMhiPowerDown(Dev);
                WcnMhiReset(Dev);
                WcnSleep(50u * bootTry);
                WcnCfgWrite(Dev, 0x04, (WcnCfgRead(Dev, 0x04) & 0xffff & ~4u) | 0x0402);
            }
            FailStage = 6;
            WcnPcieSwReset(Dev, TRUE);
            WcnPcieMsiEnable(Dev, TRUE);
            Status = WcnMhiPrepare(Dev); WCN_RECORD(Dev, 6, Status);
            if (!NT_SUCCESS(Status)) {
                break;
            }
            FailStage = 7;
            for (ULONG ctrl = 1u; ctrl < 8u; ctrl++) {
                WcnDbiWrite(Dev, DBI_MSI_INTR0_MASK + ctrl * 0x0Cu, MAXULONG);
                WcnDbiWrite(Dev, DBI_MSI_INTR0_ENABLE + ctrl * 0x0Cu, 0);
                WcnDbiWrite(Dev, DBI_MSI_INTR0_STATUS + ctrl * 0x0Cu, MAXULONG);
            }
            InterlockedExchange(&Dev->DadaMsiActive, 1);
            WcnDbiWrite(Dev, DBI_MSI_INTR0_STATUS, MAXULONG);
            WcnDbiWrite(Dev, DBI_MSI_INTR0_MASK, 0);
            WcnDbiWrite(Dev, DBI_MSI_INTR0_ENABLE, MAXULONG);
            (VOID)WcnDbiRead(Dev, DBI_MSI_INTR0_STATUS);
            WcnCfgWrite(Dev, 0x04, (WcnCfgRead(Dev, 0x04) & 0xffff) | 4u);
            if (!(WcnCfgRead(Dev, 0x04) & 4u)) {
                Status = STATUS_DEVICE_HARDWARE_ERROR;
            } else {
                Status = WcnMhiPowerUp(Dev);
            }
            WCN_RECORD(Dev, 7, Status);
            if (NT_SUCCESS(Status)) {
                break;
            }
            BOOLEAN retryable = (Status == STATUS_DEVICE_NOT_READY) ||
                                (Status == STATUS_IO_TIMEOUT && Dev->Mhi.Bhi != 0 &&
                                 (WcnBarRead(Dev, Dev->Mhi.Bhi + BHI_STATUS) >> 30) == 0 &&
                                 WcnBarRead(Dev, Dev->Mhi.Bhi + BHI_EXECENV) == MHI_EE_PBL);
            if (!retryable) {
                break;
            }
        }
#else
        WcnPcieSwReset (Dev, TRUE);
        WcnPcieMsiEnable (Dev, TRUE);
        Status = WcnMhiPrepare (Dev); WCN_RECORD(Dev, 6, Status);
        if (NT_SUCCESS (Status)) {
            Status = WcnMhiPowerUp (Dev);
            WCN_RECORD(Dev, 7, Status);
        }
#endif
        if (NT_SUCCESS (Status)) {
#ifdef DADA_WLAN
            FailStage = 8;
#endif
            Status = WcnMhiStartChannels (Dev); WCN_RECORD(Dev, 8, Status);
        }
#ifdef DADA_WLAN
        PlatformLockRelease(&wcnGuard);
#endif
    }

    if (Dev->Firmware != NULL) {
        ExFreePoolWithTag (Dev->Firmware, WCN_TAG);
        Dev->Firmware = NULL;
    }

#ifdef DADA_WLAN
    if (!NT_SUCCESS (Status)) {
        if (!Dev->Stop) {
            DadaWlanRecordFailure(Dev, FailStage, Status, StartMs);
            InterlockedExchange(&Dev->DadaInitFailStatus, Status);
            InterlockedExchange(&Dev->DadaInitFailed, 1);
            WcnStage8SignalAbort(Dev);
        }
        PsTerminateSystemThread (Status);
        return;
    }
#endif

    while (!Dev->Stop) {
#ifdef DADA_WLAN
        InterlockedIncrement((volatile LONG *)&Dev->DadaWorkerTicks);
        if (Dev->Ce.WmiReady && Dev->DadaStage < 10) WCN_RECORD(Dev, 10, STATUS_SUCCESS);
#endif
        if (Dev->Ce.WmiReady && Dev->EnablePcieAspmL1 && !Dev->PcieAspmRestored) {
            WcnPcieAspmRestore (Dev);
        }
        if (Dev->Ce.WmiReady && InterlockedExchange (&Dev->PendingLpmReconfig, 0) != 0) {
            WcnPcieAspmReconfigure (Dev);
        }
        if (Dev->Ce.WmiReady && Dev->EnablePcieCesta && !Dev->CestaReady) {
            WcnPcieCestaEnsureInit (Dev);
        }
        if (!Dev->EnablePcieCesta && InterlockedCompareExchange (&Dev->CestaInDrv, 0, 0) != 0) {
            WcnPcieCestaSetDrv (Dev, FALSE);
        }
        ULONG WaitMs = 100u;
        if (Dev->Mhi.InM3 || (Dev->Mhi.DeviceState == MHI_STATE_M2 && !Dev->Mhi.WakeAsserted)) {
            WaitMs = 2000u;
        } else if (Dev->Runtime.Ready &&
                   (Dev->Runtime.TxInFlight != 0u || (WcnNowMs() - Dev->Runtime.LastActivityAt) < 25)) {
            WaitMs = 1u;
        }
        BOOLEAN Woke = WcnWait (Dev, WaitMs);
        if (Dev->Stop) {
            break;
        }
        if (Dev->Mhi.InM3) {
            WcnMhiLpmTick (Dev);
            continue;
        }
#ifdef DADA_WLAN
        if (!Woke && InterlockedCompareExchange(&Dev->DadaMsiActive, 0, 0) && Dev->Dbi) {
            if (WcnDbiRead(Dev, DBI_MSI_INTR0_MASK) != 0u) {
                WcnDbiWrite(Dev, DBI_MSI_INTR0_MASK, 0u);
            }
            if (WcnDbiRead(Dev, DBI_MSI_INTR0_ENABLE) != MAXULONG) {
                WcnDbiWrite(Dev, DBI_MSI_INTR0_ENABLE, MAXULONG);
            }
            ULONG Stuck = WcnDbiRead(Dev, DBI_MSI_INTR0_STATUS);
            if (Stuck != 0u && Stuck != MAXULONG) {
                WcnDbiWrite(Dev, DBI_MSI_INTR0_STATUS, Stuck);
                (VOID)WcnDbiRead(Dev, DBI_MSI_INTR0_STATUS);
            }
        }
#endif
        WcnMhiService (Dev);
        WcnCeService (Dev);

        WcnStage6Service (Dev);
        WcnStage7DpPoll (Dev); /* Reclaim completions before submitting the next batch. */
        WcnStage8Service (Dev);
        if (Dev->Runtime.Ready && Dev->Runtime.LastPollCount != 0u) {
            for (ULONG Burst = 0u; Burst < 3u && !Dev->Stop; Burst++) {
                WcnStage7DpPoll (Dev);
                WcnStage8Service (Dev);
                if (Dev->Runtime.LastPollCount == 0u) {
                    break;
                }
            }
        }
        WcnStage7Service (Dev);
        WcnTdlsService (Dev);
        WcnMhiLpmTick (Dev);
    }

    PsTerminateSystemThread (STATUS_SUCCESS);
#endif
}

BOOLEAN
WcnEvtIsr (
    _In_ WDFINTERRUPT Interrupt,
    _In_ ULONG MessageID
    )
{
    PWCN_DEVICE Dev = WcnGetDevice (WdfInterruptGetDevice (Interrupt));
    ULONG Pending;

    UNREFERENCED_PARAMETER (MessageID);

#ifdef DADA_WLAN
    if (!InterlockedCompareExchange(&Dev->DadaMsiActive, 0, 0) || !Dev->Dbi) return FALSE;
    if (Dev->CestaCrmCPage && ((READ_REGISTER_ULONG((volatile ULONG *)(Dev->CestaCrmCPage + 0x824u)) & 7u) < 2u)) return FALSE;
#endif
    ULONG Any = 0u;
    for (ULONG Pass = 0u; Pass < 8u; Pass++) {
        Pending = WcnDbiRead (Dev, DBI_MSI_INTR0_STATUS);
        if (Pending == 0 || Pending == MAXULONG) {
            break;
        }
        WcnDbiWrite (Dev, DBI_MSI_INTR0_STATUS, Pending);
        Any |= Pending;
    }
    if (Any == 0u) {
        return FALSE;
    }
    /* Readback barrier ensures level-triggered DWC iMSI line de-asserts before GIC EOI. */
    (VOID)WcnDbiRead (Dev, DBI_MSI_INTR0_STATUS);
#ifdef DADA_WLAN
    InterlockedIncrement((volatile LONG *)&Dev->DadaInterrupts);
#endif
    WdfInterruptQueueDpcForIsr (Interrupt);
    return TRUE;
}

VOID
WcnEvtDpc (
    _In_ WDFINTERRUPT Interrupt,
    _In_ WDFOBJECT AssociatedObject
    )
{
    PWCN_DEVICE Dev = WcnGetDevice (WdfInterruptGetDevice (Interrupt));

    UNREFERENCED_PARAMETER (AssociatedObject);
    KeSetEvent (&Dev->WorkEvent, IO_NO_INCREMENT, FALSE);
}

NTSTATUS
WcnEvtPrepareHardware (
    _In_ WDFDEVICE Device,
    _In_ WDFCMRESLIST ResourcesRaw,
    _In_ WDFCMRESLIST ResourcesTranslated
    )
{
#ifdef DADA_WLAN
    UNREFERENCED_PARAMETER(ResourcesRaw);
    return DadaWlanPrepare(WcnGetDevice(Device), ResourcesTranslated);
#else
    PWCN_DEVICE Dev = WcnGetDevice (Device);
    PCM_PARTIAL_RESOURCE_DESCRIPTOR Desc;
    ULONG Index;
    ULONG Count;
    PVOID Mapped;

    UNREFERENCED_PARAMETER (ResourcesRaw);

    Count = WdfCmResourceListGetCount (ResourcesTranslated);
    for (Index = 0; Index < Count; Index++) {
        Desc = WdfCmResourceListGetDescriptor (ResourcesTranslated, Index);
        if (Desc == NULL || Desc->Type != CmResourceTypeMemory) {
            continue;
        }
        ULONG protection = PAGE_READWRITE;
#ifdef DADA_WLAN
        if (Desc->u.Memory.Start.QuadPart == 0x15001000) protection = PAGE_READONLY;
#endif
        Mapped = MmMapIoSpaceEx (Desc->u.Memory.Start, Desc->u.Memory.Length, protection | PAGE_NOCACHE);
        if (Mapped == NULL) {
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        switch (Desc->u.Memory.Start.QuadPart) {
        case 0x40400000:
            Dev->Bar = Mapped;
            Dev->BarLength = Desc->u.Memory.Length;
            break;
        case 0x40100000:
            Dev->Config = Mapped;
            Dev->ConfigLength = Desc->u.Memory.Length;
            break;
        case 0x40000000:
            Dev->Dbi = Mapped;
            Dev->DbiLength = Desc->u.Memory.Length;
            break;
#ifdef DADA_WLAN
        case 0x15000000:
            if (Desc->u.Memory.Length != 0x1000 || Dev->DadaSmmuRegs) {
                MmUnmapIoSpace(Mapped, Desc->u.Memory.Length); return STATUS_DEVICE_CONFIGURATION_ERROR;
            }
            Dev->DadaSmmuRegs = Mapped; break;
        case 0x15001000:
            if (Desc->u.Memory.Length != 0xff000 || Dev->DadaSmmuContext) {
                MmUnmapIoSpace(Mapped, Desc->u.Memory.Length); return STATUS_DEVICE_CONFIGURATION_ERROR;
            }
            Dev->DadaSmmuContext = Mapped; break;
#endif
        case 0x01C00000:
            Dev->Parf = Mapped;
            Dev->ParfLength = Desc->u.Memory.Length;
            break;
        default:
            MmUnmapIoSpace (Mapped, Desc->u.Memory.Length);
            break;
        }
    }

    if (Dev->Bar == NULL || Dev->Config == NULL || Dev->Dbi == NULL) {
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }
#ifdef DADA_WLAN
    if (!Dev->DadaSmmuRegs || !Dev->DadaSmmuContext) return STATUS_DEVICE_CONFIGURATION_ERROR;
    WCN_RECORD(Dev, 1, STATUS_SUCCESS);
#endif
    return STATUS_SUCCESS;
#endif
}

NTSTATUS
WcnEvtReleaseHardware (
    _In_ WDFDEVICE Device,
    _In_ WDFCMRESLIST ResourcesTranslated
    )
{
    PWCN_DEVICE Dev = WcnGetDevice (Device);

    UNREFERENCED_PARAMETER (ResourcesTranslated);

#ifdef DADA_WLAN
    DadaWlanTraceStep(L"LastReleaseHw", 1u);
#endif
    WcnStage7Cleanup (Dev);
    WcnDpCleanup (Dev);
    WcnCeCleanup (Dev);
    WcnQmiCleanup (Dev);
    WcnMhiReset (Dev);
    WcnPcieCestaCleanup (Dev);
#ifdef DADA_WLAN
    DadaWlanUnmap(Dev);
#endif
    if (Dev->Bar != NULL) {
        MmUnmapIoSpace (Dev->Bar, Dev->BarLength);
        Dev->Bar = NULL;
    }
    if (Dev->Config != NULL) {
        MmUnmapIoSpace (Dev->Config, Dev->ConfigLength);
        Dev->Config = NULL;
    }
    if (Dev->Dbi != NULL) {
        MmUnmapIoSpace (Dev->Dbi, Dev->DbiLength);
        Dev->Dbi = NULL;
    }
    if (Dev->Parf != NULL) {
        MmUnmapIoSpace (Dev->Parf, Dev->ParfLength);
        Dev->Parf = NULL;
    }
#ifdef DADA_WLAN
    DadaWlanTraceStep(L"LastReleaseHw", 2u);
#endif
    return STATUS_SUCCESS;
}

static const GUID kWlanDisplayStateGuid = {
    0x6fe69556, 0x704a, 0x47a0, {0x8f, 0x24, 0xc2, 0x8d, 0x93, 0x6f, 0xda, 0x47}};

static NTSTATUS NTAPI WcnDisplayPowerCallback (
    _In_ LPCGUID SettingGuid,
    _In_reads_bytes_(ValueLength) PVOID Value,
    _In_ ULONG ValueLength,
    _Inout_opt_ PVOID Context
    )
{
    PWCN_DEVICE Dev = (PWCN_DEVICE)Context;
    if (Dev && SettingGuid && Value && ValueLength >= sizeof(ULONG) &&
        RtlCompareMemory(SettingGuid, &kWlanDisplayStateGuid, sizeof(GUID)) == sizeof(GUID)) {
        LONG On = (*(const ULONG *)Value != 0u) ? 1 : 0;
        if (InterlockedExchange(&Dev->DisplayOn, On) != On) {
            KeSetEvent(&Dev->WorkEvent, IO_NO_INCREMENT, FALSE);
        }
    }
    return STATUS_SUCCESS;
}

NTSTATUS
WcnEvtD0EntryPostInterruptsEnabled (
    _In_ WDFDEVICE Device,
    _In_ WDF_POWER_DEVICE_STATE PreviousState
    )
{
    PWCN_DEVICE Dev = WcnGetDevice (Device);
    HANDLE Thread;
    NTSTATUS Status;

    UNREFERENCED_PARAMETER (PreviousState);

#ifdef DADA_WLAN
    ULONGLONG StartMs = (ULONGLONG)WcnNowMs();
    InterlockedIncrement(&Dev->DadaInitAttempt);
    InterlockedExchange(&Dev->DadaInitFailed, 0);
    InterlockedExchange(&Dev->DadaInitFailStatus, STATUS_SUCCESS);
    DadaTrace(800, STATUS_SUCCESS);
#endif
    WcnStage8ResetStart (Dev);
    Dev->Stop = FALSE;
    InterlockedExchange (&Dev->DisplayOn, 1);
    if (!Dev->DisplayPowerHandle) {
        (VOID)PoRegisterPowerSettingCallback (NULL, &kWlanDisplayStateGuid, WcnDisplayPowerCallback,
                                              Dev, &Dev->DisplayPowerHandle);
    }
    Status = PsCreateSystemThread (&Thread, THREAD_ALL_ACCESS, NULL, NULL, NULL, WcnThread, Dev);
#ifdef DADA_WLAN
    DadaTrace(801, Status);
#endif
    if (!NT_SUCCESS (Status)) {
        return Status;
    }
    Status = ObReferenceObjectByHandle (Thread, THREAD_ALL_ACCESS, *PsThreadType, KernelMode, (PVOID *)&Dev->Thread, NULL);
#ifdef DADA_WLAN
    DadaTrace(802, Status);
#endif
    if (!NT_SUCCESS (Status)) {
        Dev->Stop = TRUE;
        KeSetEvent (&Dev->WorkEvent, IO_NO_INCREMENT, FALSE);
        ZwWaitForSingleObject (Thread, FALSE, NULL);
        ZwClose (Thread);
#ifndef DADA_WLAN_AUDIT_ONLY
        WcnMhiPowerDown (Dev);
    WcnTdlsPowerDown (Dev);
#endif
        return Status;
    }
    ZwClose (Thread);
#ifdef DADA_WLAN_AUDIT_ONLY
    KeWaitForSingleObject(Dev->Thread, Executive, KernelMode, FALSE, NULL);
    ObDereferenceObject(Dev->Thread); Dev->Thread = NULL;
    DadaTrace(891, STATUS_DEVICE_NOT_READY);
    return STATUS_DEVICE_NOT_READY;
#else
#ifdef DADA_WLAN
    DadaTrace(803, STATUS_SUCCESS);
#endif
    Status = WcnStage8Ready (Dev); WCN_RECORD(Dev, 20, Status);
#ifdef DADA_WLAN
    if (NT_SUCCESS (Status)) {
        DadaWlanRecordOk(Dev, StartMs);
    } else if (Status == STATUS_IO_TIMEOUT && !InterlockedCompareExchange(&Dev->DadaInitFailed, 0, 0)) {
        DadaWlanRecordFailure(Dev, 20, Status, StartMs);
    }
#endif
    if (!NT_SUCCESS (Status)) {
        Dev->Stop = TRUE;
        KeSetEvent (&Dev->WorkEvent, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject (Dev->Thread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject (Dev->Thread);
        Dev->Thread = NULL;
        WcnStage8Stop (Dev);
        WcnMhiPowerDown (Dev);
        WcnDpCleanup (Dev);
        WcnCeCleanup (Dev);
        WcnQmiCleanup (Dev);
        WcnMhiReset (Dev);
        RtlZeroMemory (&Dev->Qrtr, sizeof (Dev->Qrtr));
        RtlZeroMemory (&Dev->Scan, sizeof (Dev->Scan));
        WcnTdlsPowerDown (Dev);
    }
    return Status;
#endif
}

NTSTATUS
WcnEvtD0ExitPreInterruptsDisabled (
    _In_ WDFDEVICE Device,
    _In_ WDF_POWER_DEVICE_STATE TargetState
    )
{
    PWCN_DEVICE Dev = WcnGetDevice (Device);

    Dev->Stop = TRUE;
    KeSetEvent (&Dev->WorkEvent, IO_NO_INCREMENT, FALSE);
#ifdef DADA_WLAN
    DadaWlanTraceStep(L"LastD0ExitTarget", (ULONG)TargetState);
    DadaWlanTraceStep(L"LastD0ExitCmd", Dev->DadaLastWdiCmd);
    DadaWlanTraceStep(L"LastD0ExitStep", 1u);
#else
    UNREFERENCED_PARAMETER(TargetState);
#endif

    if (Dev->DisplayPowerHandle) {
        (VOID)PoUnregisterPowerSettingCallback (Dev->DisplayPowerHandle);
        Dev->DisplayPowerHandle = NULL;
    }
#ifdef DADA_WLAN
    DadaWlanTraceStep(L"LastD0ExitStep", 2u);
#endif
    if (Dev->Thread != NULL) {
        KeSetEvent (&Dev->WorkEvent, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject (Dev->Thread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject (Dev->Thread);
        Dev->Thread = NULL;
    }
#ifdef DADA_WLAN
    DadaWlanTraceStep(L"LastD0ExitStep", 3u);
#endif

    WcnStage8Stop (Dev);
#ifdef DADA_WLAN
    DadaWlanTraceStep(L"LastD0ExitStep", 4u);
#endif

#ifndef DADA_WLAN_AUDIT_ONLY
#ifdef DADA_WLAN
    InterlockedExchange (&Dev->DadaMsiActive, 0);
#endif
    WcnMhiEnsureAwake (Dev);
    WcnPcieAspmDisable (Dev);
    WcnPcieCestaCleanup (Dev);
#ifdef DADA_WLAN
    DadaWlanTraceStep(L"LastD0ExitStep", 5u);
#endif
    WcnMhiPowerDown (Dev);
    WcnTdlsPowerDown (Dev);
#ifdef DADA_WLAN
    DadaWlanTraceStep(L"LastD0ExitStep", 6u);
#endif
    WcnStage7Cleanup (Dev);
    WcnDpCleanup (Dev);
    WcnCeCleanup (Dev);
    WcnQmiCleanup (Dev);
    WcnMhiReset (Dev);
    RtlZeroMemory (&Dev->Qrtr, sizeof (Dev->Qrtr));
    RtlZeroMemory (&Dev->Scan, sizeof (Dev->Scan));
    Dev->Secondary.Vdev = 2;
    Dev->P2pJoin.Vdev = 1;
#endif
#ifdef DADA_WLAN
    DadaWlanTraceStep(L"LastD0ExitStep", 7u);
#endif

    return STATUS_SUCCESS;
}

NTSTATUS
WcnEvtDeviceAdd (
    _In_ WDFDRIVER Driver,
    _Inout_ PWDFDEVICE_INIT DeviceInit
    )
{
    WDF_PNPPOWER_EVENT_CALLBACKS PnpPower;
    WDF_OBJECT_ATTRIBUTES Attributes;
    WDF_INTERRUPT_CONFIG InterruptConfig;
    WDF_DMA_ENABLER_CONFIG DmaConfig;
    WDFDEVICE Device;
    PWCN_DEVICE Dev;
    NTSTATUS Status;

    UNREFERENCED_PARAMETER (Driver);

    Status = WcnStage8Init (DeviceInit);
#ifdef DADA_WLAN
    DadaTrace(700, Status);
#endif
    if (!NT_SUCCESS (Status)) return Status;

    WDF_PNPPOWER_EVENT_CALLBACKS_INIT (&PnpPower);
    PnpPower.EvtDevicePrepareHardware = WcnEvtPrepareHardware;
    PnpPower.EvtDeviceReleaseHardware = WcnEvtReleaseHardware;
    PnpPower.EvtDeviceD0EntryPostInterruptsEnabled = WcnEvtD0EntryPostInterruptsEnabled;
    PnpPower.EvtDeviceD0ExitPreInterruptsDisabled = WcnEvtD0ExitPreInterruptsDisabled;
    WdfDeviceInitSetPnpPowerEventCallbacks (DeviceInit, &PnpPower);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE (&Attributes, WCN_DEVICE);
#ifdef DADA_WLAN
    Attributes.EvtCleanupCallback = DadaWlanDeviceCleanup;
#endif
    Status = WdfDeviceCreate (&DeviceInit, &Attributes, &Device);
#ifdef DADA_WLAN
    DadaTrace(701, Status);
#endif
    if (!NT_SUCCESS (Status)) {
        return Status;
    }

    Dev = WcnGetDevice (Device);
    Dev->Device = Device;
#ifdef DADA_WLAN
    Status = DadaWlanDiagCreate(Driver, Device);
    DadaTrace(702, Status);
    if (!NT_SUCCESS(Status)) return Status;
#endif
    KeInitializeSpinLock (&Dev->WindowLock);
    KeInitializeSpinLock (&Dev->CestaLock);
    KeInitializeEvent (&Dev->WorkEvent, SynchronizationEvent, FALSE);
    Status = WcnStage8Create (Dev);
#ifdef DADA_WLAN
    DadaTrace(703, Status);
#endif
    if (!NT_SUCCESS (Status)) return Status;

    WDF_INTERRUPT_CONFIG_INIT (&InterruptConfig, WcnEvtIsr, WcnEvtDpc);
    Status = WdfInterruptCreate (Device, &InterruptConfig, WDF_NO_OBJECT_ATTRIBUTES, &Dev->Interrupt);
#ifdef DADA_WLAN
    DadaTrace(704, Status);
#endif
    if (!NT_SUCCESS (Status)) {
        return Status;
    }

    WdfDeviceSetAlignmentRequirement (Device, FILE_OCTA_ALIGNMENT);
    WDF_DMA_ENABLER_CONFIG_INIT (&DmaConfig, WdfDmaProfileScatterGather64, MHI_SEG_LEN);
    /* below 4 GB, like the s3910 GPI buffers and Linux iommu-dma's PCI SAC IOVAs */
    DmaConfig.AddressWidthOverride = 32;
    Status = WdfDmaEnablerCreate (Device, &DmaConfig, WDF_NO_OBJECT_ATTRIBUTES, &Dev->DmaEnabler);
#ifdef DADA_WLAN
    DadaTrace(705, Status);
#endif
    return Status;
}

NTSTATUS
DriverEntry (
    _In_ PDRIVER_OBJECT DriverObject,
    _In_ PUNICODE_STRING RegistryPath
    )
{
    WDF_DRIVER_CONFIG Config;
#ifdef DADA_WLAN
    DadaPkgDirSave(RegistryPath);
#endif

    WDF_DRIVER_CONFIG_INIT (&Config, WcnEvtDeviceAdd);
    return WdfDriverCreate (DriverObject, RegistryPath, WDF_NO_OBJECT_ATTRIBUTES, &Config, WDF_NO_HANDLE);
}

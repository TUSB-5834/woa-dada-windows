#include "cpupower.h"
SM_CONTEXT Sm;

static const GUID kConsoleDisplayStateGuid = {
    0x6fe69556, 0x704a, 0x47a0, {0x8f, 0x24, 0xc2, 0x8d, 0x93, 0x6f, 0xda, 0x47}};

__declspec(noinline) LONG SmPsci(ULONG function, ULONG state) {
    register ULONGLONG x0 __asm__("x0") = function;
    register ULONGLONG x1 __asm__("x1") = state;
    register ULONGLONG x2 __asm__("x2") = 0;
    register ULONGLONG x3 __asm__("x3") = 0;
    __asm__ volatile("dsb sy\n\tsmc #0"
                     : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
                     :
                     : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
                       "x12", "x13", "x14", "x15", "x16", "x17", "cc", "memory");
    return (LONG)x0;
}

static NTSTATUS NTAPI SmDisplayPowerCallback(LPCGUID guid, PVOID value, ULONG len, PVOID ctx) {
    UNREFERENCED_PARAMETER(ctx);
    if (guid && value && len >= sizeof(ULONG) &&
        RtlCompareMemory(guid, &kConsoleDisplayStateGuid, sizeof(GUID)) == sizeof(GUID)) {
        LONG on = (*(const ULONG *)value != 0u) ? 1 : 0;
        if (InterlockedExchange(&Sm.DisplayOn, on) != on) {
            if (InterlockedCompareExchange(&Sm.Ddr.SleepMode, 0, 0) != 0)
                InterlockedExchange(&Sm.Ddr.ForceRefresh, 1);
            SmWake();
        }
    }
    return STATUS_SUCCESS;
}

VOID SmWake(VOID) {
    if (!Sm.Stopping && (!Sm.Runtime || Sm.RegisteredMask == 255) &&
        KeGetCurrentIrql() <= DISPATCH_LEVEL)
        KeSetEvent(&Sm.Wake, 0, FALSE);
}
VOID SmRequestPerf(ULONG domain, ULONG desired, ULONG ceiling) {
    LONG clamped_ceiling = (LONG)SmClampLevel(ceiling);
    LONG clamped_desired = (LONG)SmClampLevel(desired);
    if (clamped_desired > clamped_ceiling)
        clamped_desired = clamped_ceiling;
    LONG old_ceiling = InterlockedExchange(&Sm.Ceiling[domain], clamped_ceiling);
    LONG old_desired = InterlockedExchange(&Sm.Desired[domain], clamped_desired);
    if (clamped_desired > old_desired) {
        InterlockedExchange(&Sm.BoostWake, 1);
        SmWake();
    } else if (old_ceiling != clamped_ceiling) {
        SmWake();
    }
}

ULONGLONG SmPollInterval100ns(VOID) {
    if (Sm.Fault)
        return 1000000ULL; /* 100 ms recovery */
    if (InterlockedCompareExchange(&Sm.BoostWake, 0, 0) != 0 ||
        Sm.Busy[0] > 5u || Sm.Busy[1] > 5u ||
        Sm.Applied[0] > 0 || Sm.Applied[1] > 0 ||
        Sm.CoolingBand[0] || Sm.CoolingBand[1] ||
        Sm.Ddr.CurrentTier > 0u ||
        InterlockedCompareExchange(&Sm.Ddr.ForceRefresh, 0, 0) != 0)
        return 200000ULL; /* 20 ms active/burst */
    return InterlockedCompareExchange(&Sm.DisplayOn, 0, 0) ? 1500000ULL : 10000000ULL; /* 150 ms idle / 1 s screen-off */
}

static NTSTATUS ReadLoad(VOID) {
    SM_CPU_TIME times[8];
    ULONG bytes = 0;
    NTSTATUS status = ZwQuerySystemInformation(8, times, sizeof(times), &bytes);
    if (!NT_SUCCESS(status))
        return status;
    if (bytes != sizeof(times))
        return STATUS_INFO_LENGTH_MISMATCH;
    Sm.Busy[0] = Sm.Busy[1] = 0;
    for (ULONG c = 0; c < 8; c++) {
        SM_CPU_TIME *old = &Sm.Previous[c], *now = &times[c];
        ULONGLONG total = now->Kernel + now->User - old->Kernel - old->User, idle = now->Idle - old->Idle;
        ULONG busy = total ? (ULONG)((total - min(idle, total)) * 100 / total) : 0, domain = SmDomain(c);
        Sm.Busy[domain] = max(Sm.Busy[domain], busy);
        *old = *now;
    }
    Sm.LastSample = KeQueryInterruptTime();
    return STATUS_SUCCESS;
}

/* All setters, observations and recovery attempts stay on this worker. */
static BOOLEAN SafeLevels(VOID) {
    BOOLEAN healthy = TRUE;
    for (ULONG d = 0; d < 2; d++)
        if (Sm.Applied[d] != 0 && !NT_SUCCESS(SmScmiSet(d, 0)))
            healthy = FALSE;
    return healthy;
}
static VOID Worker(PVOID context) {
    LARGE_INTEGER timeout;
    timeout.QuadPart = -1000000;
    ULONG down[2] = {0};
    UNREFERENCED_PARAMETER(context);
    for (;;) {
        KeWaitForSingleObject(&Sm.Wake, Executive, KernelMode, FALSE, &timeout);
        if (Sm.Stopping)
            break;
        if (!Sm.Runtime) {
            SmThermalUpdate();
            NTSTATUS probe = SmObserve();
            InterlockedExchange(&Sm.Fault, SmRecoverySample(&Sm.Recovery, NT_SUCCESS(probe)));
            timeout.QuadPart = -1000000;
            continue;
        }
        if (Sm.RegisteredMask != 255) {
            SmThermalUpdate();
            timeout.QuadPart = -1000000;
            continue;
        }
        if (!Sm.DisplayPowerTried) {
            Sm.DisplayPowerTried = TRUE;
            (VOID)PoRegisterPowerSettingCallback(NULL, &kConsoleDisplayStateGuid, SmDisplayPowerCallback,
                                                 NULL, &Sm.DisplayPowerHandle);
        }
        ULONGLONG interval = SmPollInterval100ns();
        ULONGLONG elapsed = KeQueryInterruptTime() - Sm.LastSample;
        if (elapsed < interval) {
            timeout.QuadPart = -(LONGLONG)(interval - elapsed);
            continue;
        }
        InterlockedExchange(&Sm.BoostWake, 0);
        /* Even a failed load query must not turn PEP wakeups into a hot loop. */
        Sm.LastSample = KeQueryInterruptTime();
        NTSTATUS status = ReadLoad();
        BOOLEAN healthy = NT_SUCCESS(status);
        if (!healthy) SmRecordError(MAXULONG, MAXULONG, 0, status, MINLONG);
        SmThermalUpdate();
        if (Sm.Fault || !healthy) {
            BOOLEAN safe = SafeLevels();
            NTSTATUS observed = SmObserve();
            healthy = healthy && safe && NT_SUCCESS(observed);
            down[0] = down[1] = 0;
        } else {
            BOOLEAN opp_changed = FALSE;
            for (ULONG d = 0; d < 2; d++) {
                ULONG current = Sm.Applied[d] < 0 ? SmClampLevel(Sm.ObservedLevel[d]) : (ULONG)Sm.Applied[d];
                ULONG ceiling = SmEffectiveCeiling(d);
                ULONG desired = (ULONG)InterlockedCompareExchange(&Sm.Desired[d], 0, 0);
                ULONG target = SmDemand(d, current, Sm.Busy[d], desired, ceiling);
                if (target < current && Sm.Busy[d] > 5 && current <= ceiling && ++down[d] < 2)
                    target = current;
                else
                    down[d] = 0;
                if ((LONG)target != Sm.Applied[d]) {
                    opp_changed = TRUE;
                    if (!NT_SUCCESS(SmScmiSet(d, target))) {
                        healthy = FALSE;
                        break;
                    }
                }
            }
            /* Avoid polling CPUCP mailbox on every idle tick when both domains stay at floor,
             * and never poke CPUCP while screen is off at floor (Prime CL5 returns BUSY). */
            BOOLEAN display_on = (InterlockedCompareExchange(&Sm.DisplayOn, 0, 0) != 0);
            BOOLEAN need_observe = opp_changed ||
                                   Sm.Applied[0] > 0 || Sm.Applied[1] > 0 ||
                                   !Sm.LastObservation ||
                                   (display_on && (KeQueryInterruptTime() - Sm.LastObservation) >= 5000000ULL);
            if (healthy && need_observe && !NT_SUCCESS(SmObserve())) healthy = FALSE;
            if (!healthy) {
                /* A failed observer must not leave the last high request in
                 * place forever. Keep cooling/polling while recovering. */
                SafeLevels();
                SmObserve();
                down[0] = down[1] = 0;
            }
        }
        /* Always update DDR/RPMh sleep plan regardless of SCMI/CPUCP health:
         * APPS_RSC is independent of CPUCP, and Prime CL5 must not block TCS 3/5 setup! */
        SmDdrUpdate();
        InterlockedExchange(&Sm.Fault, SmRecoverySample(&Sm.Recovery, healthy));
        timeout.QuadPart = -(LONGLONG)SmPollInterval100ns();
    }
    if (Sm.Runtime && Sm.RegisteredMask == 255) SafeLevels();
    PsTerminateSystemThread(STATUS_SUCCESS);
}
static NTSTATUS Finish(PIRP irp, NTSTATUS status) {
    irp->IoStatus.Status = status;
    irp->IoStatus.Information = 0;
    IoCompleteRequest(irp, 0);
    return status;
}
static NTSTATUS Reject(PDEVICE_OBJECT device, PIRP irp) {
    UNREFERENCED_PARAMETER(device);
    return Finish(irp, STATUS_INVALID_DEVICE_REQUEST);
}
static NTSTATUS Shutdown(PDEVICE_OBJECT device, PIRP irp) {
    UNREFERENCED_PARAMETER(device);
    /* Disable PSCI deep idle states first so remaining cores stay on simple WFI during final shutdown/reset. */
    InterlockedExchange(&Sm.AppsPcEnabled, 0);
    InterlockedExchange(&Sm.PlatformIdleEnabled, 0);
    InterlockedExchange(&Sm.ClusterIdleMask, 0);
    InterlockedExchange(&Sm.Retention, 0);
    if (Sm.DisplayPowerHandle) {
        (VOID)PoUnregisterPowerSettingCallback(Sm.DisplayPowerHandle);
        Sm.DisplayPowerHandle = NULL;
    }
    InterlockedExchange(&Sm.Stopping, 1);
    KeSetEvent(&Sm.Wake, 0, FALSE);
    if (Sm.Thread)
        KeWaitForSingleObject(Sm.Thread, Executive, KernelMode, FALSE, NULL);
    SmDdrShutdownRestore();
    return Finish(irp, STATUS_SUCCESS);
}
#define SM_FDO_MAGIC 0x57504344u /* 'DCPW' */
typedef struct {
    ULONG Magic;
    PDEVICE_OBJECT Lower;
} SM_FDO_EXT;

static BOOLEAN IsFdo(PDEVICE_OBJECT device) {
    return device && device->DeviceExtension &&
           ((const SM_FDO_EXT *)device->DeviceExtension)->Magic == SM_FDO_MAGIC;
}

static NTSTATUS NTAPI SmSyncComplete(PDEVICE_OBJECT device, PIRP irp, PVOID ctx) {
    UNREFERENCED_PARAMETER(device);
    if (irp->PendingReturned)
        KeSetEvent((PKEVENT)ctx, IO_NO_INCREMENT, FALSE);
    return STATUS_MORE_PROCESSING_REQUIRED;
}

static NTSTATUS NTAPI SmAddDevice(PDRIVER_OBJECT driver, PDEVICE_OBJECT pdo) {
    PDEVICE_OBJECT fdo = NULL;
    NTSTATUS status = IoCreateDevice(driver, sizeof(SM_FDO_EXT), NULL, FILE_DEVICE_UNKNOWN,
                                     FILE_DEVICE_SECURE_OPEN, FALSE, &fdo);
    if (!NT_SUCCESS(status))
        return status;
    SM_FDO_EXT *ext = (SM_FDO_EXT *)fdo->DeviceExtension;
    ext->Magic = SM_FDO_MAGIC;
    ext->Lower = IoAttachDeviceToDeviceStack(fdo, pdo);
    if (!ext->Lower) {
        IoDeleteDevice(fdo);
        return STATUS_NO_SUCH_DEVICE;
    }
    fdo->Flags |= DO_POWER_PAGABLE;
    fdo->Flags &= ~DO_DEVICE_INITIALIZING;
    return STATUS_SUCCESS;
}

static NTSTATUS NTAPI SmPnp(PDEVICE_OBJECT device, PIRP irp) {
    if (!IsFdo(device))
        return Finish(irp, STATUS_INVALID_DEVICE_REQUEST);
    SM_FDO_EXT *ext = (SM_FDO_EXT *)device->DeviceExtension;
    PIO_STACK_LOCATION sp = IoGetCurrentIrpStackLocation(irp);
    switch (sp->MinorFunction) {
    case IRP_MN_START_DEVICE: {
        KEVENT done;
        KeInitializeEvent(&done, NotificationEvent, FALSE);
        IoCopyCurrentIrpStackLocationToNext(irp);
        IoSetCompletionRoutine(irp, SmSyncComplete, &done, TRUE, TRUE, TRUE);
        NTSTATUS status = IoCallDriver(ext->Lower, irp);
        if (status == STATUS_PENDING) {
            KeWaitForSingleObject(&done, Executive, KernelMode, FALSE, NULL);
            status = irp->IoStatus.Status;
        }
        return Finish(irp, status);
    }
    case IRP_MN_QUERY_STOP_DEVICE:
    case IRP_MN_QUERY_REMOVE_DEVICE:
        if (Sm.PluginRegistered)
            return Finish(irp, STATUS_UNSUCCESSFUL);
        irp->IoStatus.Status = STATUS_SUCCESS;
        IoSkipCurrentIrpStackLocation(irp);
        return IoCallDriver(ext->Lower, irp);
    case IRP_MN_CANCEL_STOP_DEVICE:
    case IRP_MN_CANCEL_REMOVE_DEVICE:
    case IRP_MN_SURPRISE_REMOVAL:
        irp->IoStatus.Status = STATUS_SUCCESS;
        IoSkipCurrentIrpStackLocation(irp);
        return IoCallDriver(ext->Lower, irp);
    case IRP_MN_REMOVE_DEVICE: {
        PDEVICE_OBJECT lower = ext->Lower;
        irp->IoStatus.Status = STATUS_SUCCESS;
        IoSkipCurrentIrpStackLocation(irp);
        NTSTATUS status = IoCallDriver(lower, irp);
        IoDetachDevice(lower);
        IoDeleteDevice(device);
        return status;
    }
    default:
        IoSkipCurrentIrpStackLocation(irp);
        return IoCallDriver(ext->Lower, irp);
    }
}

static NTSTATUS NTAPI SmPower(PDEVICE_OBJECT device, PIRP irp) {
    PoStartNextPowerIrp(irp);
    if (IsFdo(device)) {
        SM_FDO_EXT *ext = (SM_FDO_EXT *)device->DeviceExtension;
        IoSkipCurrentIrpStackLocation(irp);
        return PoCallDriver(ext->Lower, irp);
    }
    return Finish(irp, STATUS_SUCCESS);
}

static NTSTATUS NTAPI SmSystemControl(PDEVICE_OBJECT device, PIRP irp) {
    if (IsFdo(device)) {
        SM_FDO_EXT *ext = (SM_FDO_EXT *)device->DeviceExtension;
        IoSkipCurrentIrpStackLocation(irp);
        return IoCallDriver(ext->Lower, irp);
    }
    return Finish(irp, irp->IoStatus.Status);
}

static VOID Unload(PDRIVER_OBJECT driver) {
    if (Sm.DisplayPowerHandle) {
        (VOID)PoUnregisterPowerSettingCallback(Sm.DisplayPowerHandle);
        Sm.DisplayPowerHandle = NULL;
    }
    InterlockedExchange(&Sm.Stopping, 1);
    KeSetEvent(&Sm.Wake, 0, FALSE);
    if (Sm.Thread) {
        KeWaitForSingleObject(Sm.Thread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(Sm.Thread);
    }
    if (Sm.ShutdownRegistered && Sm.ControlDevice) {
        IoUnregisterShutdownNotification(Sm.ControlDevice);
        Sm.ShutdownRegistered = FALSE;
    }
    SmDeleteControlDevice(driver);
    SmScmiClose();
    SmThermalClose();
    SmDdrClose();
}
DRIVER_INITIALIZE DriverEntry;
DRIVER_INITIALIZE DadaCpuPowerEntry;
void __security_init_cookie(void);
__declspec(safebuffers) NTSTATUS DadaCpuPowerEntry(PDRIVER_OBJECT driver, PUNICODE_STRING path) {
    __security_init_cookie();
    return DriverEntry(driver, path);
}
NTSTATUS DriverEntry(PDRIVER_OBJECT driver, PUNICODE_STRING path) {
    ULONG midr = (ULONG)_ReadStatusReg(ARM64_SYSREG(3, 0, 0, 0, 0));
    if ((midr != 0x513f0014 && midr != 0x514f0014) || KeQueryActiveProcessorCountEx(0) != 8)
        return STATUS_NOT_SUPPORTED;
    RtlZeroMemory(&Sm, sizeof(Sm));
    Sm.Runtime = SmReadRuntimeMode(path) == 1;
    KeInitializeEvent(&Sm.Wake, SynchronizationEvent, FALSE);
    for (ULONG c = 0; c < 8; c++)
        Sm.Core[c].Number = c;
    for (ULONG i = 0; i <= IRP_MJ_MAXIMUM_FUNCTION; i++)
        driver->MajorFunction[i] = Reject;
    driver->DriverExtension->AddDevice = SmAddDevice;
    driver->MajorFunction[IRP_MJ_PNP] = SmPnp;
    driver->MajorFunction[IRP_MJ_POWER] = SmPower;
    driver->MajorFunction[IRP_MJ_SYSTEM_CONTROL] = SmSystemControl;
    driver->MajorFunction[IRP_MJ_SHUTDOWN] = Shutdown;
    driver->MajorFunction[IRP_MJ_CREATE] = SmCreateClose;
    driver->MajorFunction[IRP_MJ_CLOSE] = SmCreateClose;
    driver->MajorFunction[IRP_MJ_DEVICE_CONTROL] = SmControl;
    SmThermalInitialize();
    SmDdrInitialize();
    Sm.DisplayOn = 1;
    Sm.PsciVersion = (ULONG)SmPsci(SM_PSCI_VERSION, 0u);
    Sm.PsciSuspendFeatures = SmPsci(SM_PSCI_FEATURES, SM_CPU_SUSPEND);
    Sm.PsciSetModeFeatures = SmPsci(SM_PSCI_FEATURES, SM_PSCI_SET_SUSPEND_MODE);
    if (Sm.PsciSetModeFeatures >= 0 && (Sm.PsciSuspendFeatures & 1)) {
        LONG osi_rc = SmPsci(SM_PSCI_SET_SUSPEND_MODE, 1u);
        InterlockedExchange(&Sm.ClusterIdleLastErr, osi_rc);
    }
    if (SmReadUlongParam(L"EnableRetention", 1) != 0)
        Sm.Retention = Sm.PsciSuspendFeatures >= 0 ? 1 : 0;
    else
        Sm.Retention = 0;
    {
        ULONG cl5_mask = SmReadUlongParam(L"EnableClusterIdle", 0u) & 3u;
        Sm.ClusterIdleMask = (Sm.Retention && cl5_mask) ? (LONG)cl5_mask : 0;
        Sm.ClusterIdleLatency = SmReadUlongParam(L"ClusterIdleLatency100ns", 12000u);
        if (Sm.ClusterIdleLatency < 4000u || Sm.ClusterIdleLatency > 100000u)
            Sm.ClusterIdleLatency = 12000u;
        /* Platform Idle State (DRIPS) and SM8750 APSS-PC (0x0200C354) are opt-in via registry
         * (EnablePlatformIdle=1, EnableAppsPc=1) so devices without hardware wake-IRQ dada_keys
         * (ACPI\DADK0001 GSIV 778) remain safe by default. Live IOCTL SET_PLATFORM_IDLE can
         * toggle both at runtime. */
        ULONG plat_en = SmReadUlongParam(L"EnablePlatformIdle", 0u);
        Sm.PlatformIdleSupported = (Sm.Retention && plat_en != 0u) ? 1u : 0u;
        Sm.PlatformIdleEnabled = Sm.PlatformIdleSupported ? 1 : 0;
        ULONG apps_pc_en = SmReadUlongParam(L"EnableAppsPc", 0u);
        Sm.AppsPcEnabled = (Sm.PlatformIdleSupported && apps_pc_en != 0u) ? 1 : 0;
    }
    NTSTATUS status = SmScmiInitialize();
    SmInitRecord(status);
    if (!NT_SUCCESS(status))
        goto fail;
    status = SmObserve();
    SmInitRecord(status);
    if (!NT_SUCCESS(status))
        goto fail;
    SmThermalUpdate();
    PDEVICE_OBJECT device;
    HANDLE thread;
    status = SmCreateControlDevice(driver);
    device = Sm.ControlDevice;
    if (!NT_SUCCESS(status))
        goto fail;
    status = IoRegisterShutdownNotification(device);
    if (!NT_SUCCESS(status))
        goto fail;
    Sm.ShutdownRegistered = TRUE;
    status = PsCreateSystemThread(&thread, THREAD_ALL_ACCESS, NULL, NULL, NULL, Worker, NULL);
    if (!NT_SUCCESS(status))
        goto fail;
    status =
        ObReferenceObjectByHandle(thread, SYNCHRONIZE, *PsThreadType, KernelMode, (PVOID *)&Sm.Thread, NULL);
    if (!NT_SUCCESS(status)) {
        InterlockedExchange(&Sm.Stopping, 1);
        KeSetEvent(&Sm.Wake, 0, FALSE);
        ZwWaitForSingleObject(thread, FALSE, NULL);
        ZwClose(thread);
        goto fail;
    }
    ZwClose(thread);
    if (!Sm.Runtime) {
        driver->DriverUnload = Unload;
        device->Flags &= ~DO_DEVICE_INITIALIZING;
        Sm.InitStatus = STATUS_SUCCESS;
        return STATUS_SUCCESS;
    }
    PEP_INFORMATION info = {0};
    PEP_KERNEL_INFORMATION kernel = {0};
    info.Version = PEP_INFORMATION_VERSION;
    info.Size = sizeof(info);
    info.AcceptDeviceNotification = SmDeviceNotification;
    info.AcceptProcessorNotification = SmProcessorNotification;
    kernel.Version = PEP_KERNEL_INFORMATION_VERSION;
    kernel.Size = sizeof(kernel);
    status = PoFxRegisterPlugin(&info, &kernel);
    SmInitRecord(status);
    if (!NT_SUCCESS(status))
        goto fail;
    Sm.PluginRegistered = TRUE;
    /* The OS retains PEP callbacks: a successfully registered PEP cannot unload. */
    device->Flags &= ~DO_DEVICE_INITIALIZING;
    return STATUS_SUCCESS;
fail:
    SmInitRecord(status);
    Unload(driver);
    return status;
}

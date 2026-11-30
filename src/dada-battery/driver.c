/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Battery-class callbacks adapted from Ace ti-batt. KMDF owns PnP/power,
 * MMIO belongs to the exact root-device resource contract, and only cached
 * validated single-cell samples are exposed to the battery class. */
#include <ntddk.h>
#include <wdf.h>
#include <batclass.h>
#include <wmilib.h>
#include <wmistr.h>
#include "gauge.h"

typedef struct {
    WDFDEVICE device; WDFTIMER timer;
    PUCHAR gpio, se; PVOID battery;
    BATTERY_MINIPORT_INFO_V1_1 info;
    WMILIB_CONTEXT wmi; BOOLEAN registered; volatile BOOLEAN active; BOOLEAN has_hw_func;
    KSPIN_LOCK lock; DB_SAMPLE sample; ULONGLONG sampled;
} CTX;
WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(CTX, Context)
static UNICODE_STRING RegistryPath;
DRIVER_INITIALIZE DriverEntry;
DRIVER_INITIALIZE DadaBatteryEntry;
DRIVER_INITIALIZE FxDriverEntry;
void __security_init_cookie(void);
EVT_WDF_DRIVER_DEVICE_ADD AddDevice;
EVT_WDF_DEVICE_PREPARE_HARDWARE Prepare;
EVT_WDF_DEVICE_RELEASE_HARDWARE Release;
EVT_WDF_DEVICE_D0_ENTRY Start;
EVT_WDF_DEVICE_D0_EXIT Stop;
EVT_WDF_TIMER Poll;
EVT_WDF_OBJECT_CONTEXT_CLEANUP CleanupDevice;
EVT_WDF_OBJECT_CONTEXT_CLEANUP CleanupDriver;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL Snapshot;
EVT_WDFDEVICE_WDM_IRP_PREPROCESS Preprocess;

__declspec(safebuffers) NTSTATUS DadaBatteryEntry(PDRIVER_OBJECT object, PUNICODE_STRING path)
{ __security_init_cookie(); return FxDriverEntry(object, path); }
static void cached(CTX *c, DB_SAMPLE *s)
{
    KIRQL irql; KeAcquireSpinLock(&c->lock, &irql); *s = c->sample;
    if (!c->active || KeQueryInterruptTime() / 10000 - c->sampled > 20000) s->valid = 0;
    KeReleaseSpinLock(&c->lock, irql);
}
static uint32_t read_reg(void *cookie, unsigned region, uint32_t offset)
{
    CTX *c = cookie; PUCHAR base = region ? c->se : c->gpio;
    ULONG size = region ? DB_SE_SIZE : DB_GPIO_SIZE;
    if (!base || offset > size - 4 || (offset & 3)) return 0xffffffffu;
    return READ_REGISTER_ULONG((volatile ULONG *)(base + offset));
}
static void write_reg(void *cookie, unsigned region, uint32_t offset, uint32_t value)
{
    CTX *c = cookie;
    /* Only GPIO52/53 control/output words; SE/charger writes are impossible. */
    if (region || !c->gpio || (offset != 0 && offset != 4 && offset != 0x1000 && offset != 0x1004)) return;
    WRITE_REGISTER_ULONG((volatile ULONG *)(c->gpio + offset), value); KeMemoryBarrier();
}
static void delay(void *cookie, unsigned us)
{ UNREFERENCED_PARAMETER(cookie); KeStallExecutionProcessor(us); }
static void sample(CTX *c)
{
    DB_SAMPLE s = {0}, old; DB_IO io = {c, read_reg, write_reg, delay};
    if (!c->active) return;
    for (unsigned attempt = 0; attempt < 4; ++attempt) {
        if (c->has_hw_func && c->gpio) {
            ULONG c0 = READ_REGISTER_ULONG((volatile ULONG *)(c->gpio + 0));
            ULONG c1 = READ_REGISTER_ULONG((volatile ULONG *)(c->gpio + 0x1000));
            if (c0 == 0xffffffffu || c1 == 0xffffffffu ||
                (c0 & (15u << 2)) == 0u || (c1 & (15u << 2)) == 0u) {
                RtlZeroMemory(&s, sizeof(s));
                s.size = sizeof(s); s.version = 1; s.result = DB_BUSY;
                if (attempt + 1 < 4) {
                    LARGE_INTEGER dt; dt.QuadPart = -250000LL; /* 25 ms yield for I2C5 peer */
                    (void)KeDelayExecutionThread(KernelMode, FALSE, &dt);
                }
                continue;
            }
        }
        RtlZeroMemory(&s, sizeof(s));
        DbReadGauge(&io, &s);
        if (s.valid) {
            if ((s.original_ctl[0] & (15u << 2)) && (s.original_ctl[1] & (15u << 2))) {
                c->has_hw_func = TRUE;
            }
            break;
        }
        if (attempt + 1 < 4) {
            LARGE_INTEGER dt; dt.QuadPart = -250000LL; /* 25 ms retry backoff */
            (void)KeDelayExecutionThread(KernelMode, FALSE, &dt);
        }
    }
    KIRQL irql;
    ULONGLONG now_ms = KeQueryInterruptTime() / 10000;
    BOOLEAN notify = FALSE;
    KeAcquireSpinLock(&c->lock, &irql);
    old = c->sample;
    if (s.valid) {
        s.samples = old.samples + 1;
        c->sample = s;
        c->sampled = now_ms;
        notify = (s.valid != old.valid || s.soc != old.soc || s.current_ma != old.current_ma ||
                  s.voltage_mv != old.voltage_mv || s.remaining_mah != old.remaining_mah ||
                  s.flags != old.flags);
    } else if (!old.valid || (now_ms - c->sampled > 20000)) {
        /* Keep last valid sample across brief I2C5 contention; expire only after 20s. */
        s.samples = old.samples + 1;
        c->sample = s;
        c->sampled = now_ms;
        notify = (old.valid != 0);
    }
    KeReleaseSpinLock(&c->lock, irql);
    if (c->battery && notify) BatteryClassStatusNotify(c->battery);
}
static NTSTATUS tag(PVOID context, PULONG value)
{ DB_SAMPLE s; cached(context, &s); *value = s.valid ? 1 : 0; return s.valid ? STATUS_SUCCESS : STATUS_NO_SUCH_DEVICE; }
static NTSTATUS query_status(PVOID context, ULONG value, PBATTERY_STATUS status)
{
    DB_SAMPLE s; cached(context, &s); RtlZeroMemory(status, sizeof(*status));
    if (value != 1 || !s.valid) return STATUS_NO_SUCH_DEVICE;
    if (s.current_ma > 10) status->PowerState |= BATTERY_CHARGING | BATTERY_POWER_ON_LINE;
    if (s.current_ma < -10 || (s.flags & (1u << 6))) status->PowerState |= BATTERY_DISCHARGING;
    if ((s.flags & (1u << 5)) && !(status->PowerState & BATTERY_DISCHARGING))
        status->PowerState |= BATTERY_POWER_ON_LINE;
    if (s.soc <= 5) status->PowerState |= BATTERY_CRITICAL;
    uint32_t cap_mah = s.remaining_mah > s.full_mah ? s.full_mah : s.remaining_mah;
    status->Capacity = DbMahToMwh(cap_mah);
    status->Voltage = s.voltage_mv;
    /* Report true mWh capacity and signed mW power rate per WDK BatteryClass contract. */
    status->Rate = DbSignedRateMw(s.current_ma, s.voltage_mv);
    return STATUS_SUCCESS;
}
static NTSTATUS query_info(PVOID context, ULONG value, BATTERY_QUERY_INFORMATION_LEVEL level,
                          LONG rate, PVOID buffer, ULONG size, PULONG returned)
{
    DB_SAMPLE s; cached(context, &s); *returned = 0;
    if (value != 1 || !s.valid) return STATUS_NO_SUCH_DEVICE;
    if (level == BatteryInformation) {
        if (size < sizeof(BATTERY_INFORMATION)) return STATUS_BUFFER_TOO_SMALL;
        PBATTERY_INFORMATION b = buffer; RtlZeroMemory(b, sizeof(*b));
        b->Capabilities = BATTERY_SYSTEM_BATTERY;
        b->Technology = 1; RtlCopyMemory(b->Chemistry, "LION", 4);
        b->DesignedCapacity = DbMahToMwh(s.design_mah);
        b->FullChargedCapacity = DbMahToMwh(s.full_mah);
        b->DefaultAlert1 = b->FullChargedCapacity / 10;
        b->DefaultAlert2 = b->FullChargedCapacity / 20;
        b->CycleCount = s.cycles; *returned = sizeof(*b); return STATUS_SUCCESS;
    }
    if (level == BatteryTemperature || level == BatteryEstimatedTime) {
        if (size < sizeof(ULONG)) return STATUS_BUFFER_TOO_SMALL;
        uint32_t cap_mah = s.remaining_mah > s.full_mah ? s.full_mah : s.remaining_mah;
        uint32_t est = DbEstimatedSeconds(DbMahToMwh(cap_mah), DbSignedRateMw(s.current_ma, s.voltage_mv), rate);
        *(PULONG)buffer = level == BatteryTemperature ? s.temp_dk : est;
        *returned = sizeof(ULONG); return STATUS_SUCCESS;
    }
    if (level == BatteryGranularityInformation) {
        if (size < sizeof(BATTERY_REPORTING_SCALE)) return STATUS_BUFFER_TOO_SMALL;
        PBATTERY_REPORTING_SCALE scale = buffer; scale->Granularity = 1; scale->Capacity = DbMahToMwh(s.full_mah);
        *returned = sizeof(*scale); return STATUS_SUCCESS;
    }
    PCWSTR text = level == BatteryDeviceName ? L"Xiaomi 15 Battery" :
                  level == BatteryManufactureName ? L"Xiaomi" :
                  level == BatteryUniqueID ? L"dada-i2c5-55" : level == BatterySerialNumber ? L"" : NULL;
    if (!text) return STATUS_NOT_SUPPORTED;
    ULONG bytes = (ULONG)((wcslen(text) + 1) * sizeof(WCHAR));
    if (size < bytes) return STATUS_BUFFER_TOO_SMALL;
    RtlCopyMemory(buffer, text, bytes); *returned = bytes; return STATUS_SUCCESS;
}
static NTSTATUS set_info(PVOID context, ULONG value, BATTERY_SET_INFORMATION_LEVEL level, PVOID buffer)
{ UNREFERENCED_PARAMETER(context); UNREFERENCED_PARAMETER(value); UNREFERENCED_PARAMETER(buffer);
  return level == BatteryCriticalBias ? STATUS_SUCCESS : STATUS_NOT_SUPPORTED; }
static NTSTATUS set_notify(PVOID c, ULONG t, PBATTERY_NOTIFY n)
{ UNREFERENCED_PARAMETER(c); UNREFERENCED_PARAMETER(t); UNREFERENCED_PARAMETER(n); return STATUS_SUCCESS; }
static NTSTATUS disable_notify(PVOID c) { UNREFERENCED_PARAMETER(c); return STATUS_SUCCESS; }
static NTSTATUS wmi_info(PDEVICE_OBJECT object, PULONG flags, PUNICODE_STRING instance,
                        PUNICODE_STRING *path, PUNICODE_STRING mof, PDEVICE_OBJECT *pdo)
{
    UNREFERENCED_PARAMETER(instance); UNREFERENCED_PARAMETER(mof);
    WDFDEVICE device = WdfWdmDeviceGetWdfDeviceHandle(object);
    *flags = WMIREG_FLAG_INSTANCE_PDO; *path = &RegistryPath; *pdo = WdfDeviceWdmGetPhysicalDevice(device);
    return STATUS_SUCCESS;
}
static NTSTATUS wmi_data(PDEVICE_OBJECT object, PIRP irp, ULONG guid, ULONG index, ULONG count,
                         PULONG lengths, ULONG size, PUCHAR buffer)
{
    CTX *c = Context(WdfWdmDeviceGetWdfDeviceHandle(object));
    if (index || count != 1) return WmiCompleteRequest(object, irp, STATUS_WMI_INSTANCE_NOT_FOUND, 0, 0);
    NTSTATUS status = BatteryClassQueryWmiDataBlock(c->battery, object, irp, guid, lengths, size, buffer);
    return status == STATUS_WMI_GUID_NOT_FOUND ? WmiCompleteRequest(object, irp, status, 0, 0) : status;
}
NTSTATUS Preprocess(WDFDEVICE device, PIRP irp)
{
    CTX *c = Context(device); PIO_STACK_LOCATION stack = IoGetCurrentIrpStackLocation(irp);
    if (c->battery && stack->MajorFunction == IRP_MJ_DEVICE_CONTROL &&
        (stack->Parameters.DeviceIoControl.IoControlCode >> 16) == FILE_DEVICE_BATTERY) {
        NTSTATUS status = BatteryClassIoctl(c->battery, irp);
        if (status != STATUS_NOT_SUPPORTED) return status;
    }
    if (c->battery && stack->MajorFunction == IRP_MJ_SYSTEM_CONTROL) {
        SYSCTL_IRP_DISPOSITION disposition = IrpForward;
        NTSTATUS status = BatteryClassSystemControl(c->battery, &c->wmi,
                                                    WdfDeviceWdmGetDeviceObject(device), irp, &disposition);
        if (disposition == IrpProcessed) return status;
        if (disposition == IrpNotCompleted) { IoCompleteRequest(irp, 0); return status; }
    }
    IoSkipCurrentIrpStackLocation(irp);
    return WdfDeviceWdmDispatchPreprocessedIrp(device, irp);
}
VOID Snapshot(WDFQUEUE queue, WDFREQUEST request, size_t out, size_t in, ULONG code)
{
    UNREFERENCED_PARAMETER(in);
    if (code != DB_IOCTL) { WdfRequestComplete(request, STATUS_INVALID_DEVICE_REQUEST); return; }
    DB_SAMPLE *s; NTSTATUS status = WdfRequestRetrieveOutputBuffer(request, sizeof(*s), (PVOID *)&s, NULL);
    if (!NT_SUCCESS(status) || out < sizeof(*s)) { WdfRequestComplete(request, STATUS_BUFFER_TOO_SMALL); return; }
    cached(Context(WdfIoQueueGetDevice(queue)), s); WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, sizeof(*s));
}
NTSTATUS AddDevice(WDFDRIVER driver, PWDFDEVICE_INIT init)
{
    UNREFERENCED_PARAMETER(driver);
    DECLARE_CONST_UNICODE_STRING(name, L"\\Device\\DadaBattery");
    DECLARE_CONST_UNICODE_STRING(link, L"\\DosDevices\\DadaBattery");
    DECLARE_CONST_UNICODE_STRING(security, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)(A;;GR;;;WD)");
    WdfDeviceInitSetDeviceType(init, FILE_DEVICE_BATTERY); WdfDeviceInitSetIoType(init, WdfDeviceIoBuffered);
    NTSTATUS status = WdfDeviceInitAssignName(init, &name); if (!NT_SUCCESS(status)) return status;
    status = WdfDeviceInitAssignSDDLString(init, &security); if (!NT_SUCCESS(status)) return status;
    status = WdfDeviceInitAssignWdmIrpPreprocessCallback(init, Preprocess, IRP_MJ_DEVICE_CONTROL, NULL, 0);
    if (!NT_SUCCESS(status)) return status;
    status = WdfDeviceInitAssignWdmIrpPreprocessCallback(init, Preprocess, IRP_MJ_SYSTEM_CONTROL, NULL, 0);
    if (!NT_SUCCESS(status)) return status;
    WDF_PNPPOWER_EVENT_CALLBACKS callbacks; WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&callbacks);
    callbacks.EvtDevicePrepareHardware = Prepare; callbacks.EvtDeviceReleaseHardware = Release;
    callbacks.EvtDeviceD0Entry = Start; callbacks.EvtDeviceD0Exit = Stop;
    WdfDeviceInitSetPnpPowerEventCallbacks(init, &callbacks);
    WDF_OBJECT_ATTRIBUTES attributes; WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attributes, CTX);
    attributes.ExecutionLevel = WdfExecutionLevelPassive; attributes.EvtCleanupCallback = CleanupDevice;
    attributes.SynchronizationScope = WdfSynchronizationScopeNone;
    WDFDEVICE device; status = WdfDeviceCreate(&init, &attributes, &device); if (!NT_SUCCESS(status)) return status;
    CTX *c = Context(device); c->device = device; KeInitializeSpinLock(&c->lock);
    c->sample.size = sizeof(DB_SAMPLE); c->sample.version = 1;
    status = WdfDeviceCreateSymbolicLink(device, &link); if (!NT_SUCCESS(status)) return status;
    c->info.MajorVersion = BATTERY_CLASS_MAJOR_VERSION; c->info.MinorVersion = BATTERY_CLASS_MINOR_VERSION_1;
    c->info.Context = c; c->info.QueryTag = tag; c->info.QueryInformation = query_info;
    c->info.QueryStatus = query_status; c->info.SetInformation = set_info;
    c->info.SetStatusNotify = set_notify; c->info.DisableStatusNotify = disable_notify;
    c->info.Pdo = WdfDeviceWdmGetPhysicalDevice(device); c->info.Fdo = WdfDeviceWdmGetDeviceObject(device);
    status = BatteryClassInitializeDevice((PBATTERY_MINIPORT_INFO)&c->info, &c->battery);
    if (!NT_SUCCESS(status)) return status;
    c->wmi.QueryWmiRegInfo = wmi_info; c->wmi.QueryWmiDataBlock = wmi_data;
    c->registered = NT_SUCCESS(IoWMIRegistrationControl(c->info.Fdo, WMIREG_ACTION_REGISTER));
    WDF_IO_QUEUE_CONFIG queue; WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queue, WdfIoQueueDispatchSequential);
    queue.EvtIoDeviceControl = Snapshot; status = WdfIoQueueCreate(device, &queue, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
    if (!NT_SUCCESS(status)) return status;
    WDF_TIMER_CONFIG timer; WDF_TIMER_CONFIG_INIT(&timer, Poll); timer.AutomaticSerialization = FALSE;
    WDF_OBJECT_ATTRIBUTES_INIT(&attributes); attributes.ParentObject = device;
    attributes.ExecutionLevel = WdfExecutionLevelPassive;
    return WdfTimerCreate(&timer, &attributes, &c->timer);
}
NTSTATUS Prepare(WDFDEVICE device, WDFCMRESLIST raw, WDFCMRESLIST translated)
{
    UNREFERENCED_PARAMETER(raw); CTX *c = Context(device); unsigned found = 0;
    for (ULONG i = 0; i < WdfCmResourceListGetCount(translated); ++i) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR r = WdfCmResourceListGetDescriptor(translated, i);
        if (!r || r->Type != CmResourceTypeMemory) return STATUS_DEVICE_CONFIGURATION_ERROR;
        if (r->u.Memory.Start.QuadPart == DB_GPIO_BASE && r->u.Memory.Length == DB_GPIO_SIZE && !(found & 1)) {
            found |= 1;
        } else if (r->u.Memory.Start.QuadPart == DB_SE_BASE && r->u.Memory.Length == DB_SE_SIZE && !(found & 2)) {
            found |= 2;
        } else return STATUS_DEVICE_CONFIGURATION_ERROR;
    }
    if (found != 3) return STATUS_DEVICE_CONFIGURATION_ERROR;
    PHYSICAL_ADDRESS address; address.QuadPart = DB_GPIO_BASE;
    c->gpio = MmMapIoSpaceEx(address, DB_GPIO_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    address.QuadPart = DB_SE_BASE;
    c->se = MmMapIoSpaceEx(address, DB_SE_SIZE, PAGE_READONLY | PAGE_NOCACHE);
    return c->gpio && c->se ? STATUS_SUCCESS : STATUS_INSUFFICIENT_RESOURCES;
}
NTSTATUS Release(WDFDEVICE device, WDFCMRESLIST list)
{
    UNREFERENCED_PARAMETER(list); CTX *c = Context(device);
    if (c->gpio) MmUnmapIoSpace(c->gpio, DB_GPIO_SIZE);
    if (c->se) MmUnmapIoSpace(c->se, DB_SE_SIZE);
    c->gpio = c->se = NULL; return STATUS_SUCCESS;
}
NTSTATUS Start(WDFDEVICE device, WDF_POWER_DEVICE_STATE previous)
{ UNREFERENCED_PARAMETER(previous); CTX *c = Context(device); c->active = TRUE; sample(c);
  WdfTimerStart(c->timer, WDF_REL_TIMEOUT_IN_MS(DB_POLL_MS)); return STATUS_SUCCESS; }
NTSTATUS Stop(WDFDEVICE device, WDF_POWER_DEVICE_STATE next)
{ UNREFERENCED_PARAMETER(next); CTX *c = Context(device); c->active = FALSE; WdfTimerStop(c->timer, TRUE); return STATUS_SUCCESS; }
VOID Poll(WDFTIMER timer)
{ CTX *c = Context(WdfTimerGetParentObject(timer)); sample(c); if (c->active) WdfTimerStart(timer, WDF_REL_TIMEOUT_IN_MS(DB_POLL_MS)); }
VOID CleanupDevice(WDFOBJECT object)
{
    CTX *c = Context(object);
    if (c->registered) IoWMIRegistrationControl(c->info.Fdo, WMIREG_ACTION_DEREGISTER);
    if (c->battery) BatteryClassUnload(c->battery);
}
VOID CleanupDriver(WDFOBJECT object)
{ UNREFERENCED_PARAMETER(object); if (RegistryPath.Buffer) { PWCHAR p = RegistryPath.Buffer; RegistryPath.Buffer = NULL; ExFreePoolWithTag(p, 'taBD'); } }
NTSTATUS DriverEntry(PDRIVER_OBJECT driver, PUNICODE_STRING path)
{
    RegistryPath.MaximumLength = path->Length + sizeof(WCHAR);
    RegistryPath.Buffer = ExAllocatePool2(POOL_FLAG_NON_PAGED, RegistryPath.MaximumLength, 'taBD');
    if (!RegistryPath.Buffer) return STATUS_INSUFFICIENT_RESOURCES;
    RtlCopyUnicodeString(&RegistryPath, path);
    WDF_DRIVER_CONFIG config; WDF_DRIVER_CONFIG_INIT(&config, AddDevice);
    WDF_OBJECT_ATTRIBUTES attributes; WDF_OBJECT_ATTRIBUTES_INIT(&attributes); attributes.EvtCleanupCallback = CleanupDriver;
    NTSTATUS status = WdfDriverCreate(driver, path, &attributes, &config, WDF_NO_HANDLE);
    if (!NT_SUCCESS(status)) CleanupDriver(NULL);
    return status;
}

#include <ntifs.h>
#include <wdmsec.h>
#include "rates.h"

#define SNAPSHOT_WORDS 192u
#define READ_STATE CTL_CODE(FILE_DEVICE_UNKNOWN, 0x841, METHOD_BUFFERED, FILE_READ_ACCESS)
#define READ_PANEL CTL_CODE(FILE_DEVICE_UNKNOWN, 0x842, METHOD_BUFFERED, FILE_READ_ACCESS)
#define SET_BRIGHTNESS CTL_CODE(FILE_DEVICE_UNKNOWN, 0x843, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)
#define MEASURE_TE CTL_CODE(FILE_DEVICE_UNKNOWN, 0x845, METHOD_BUFFERED, FILE_READ_ACCESS)
#define SET_REFRESH CTL_CODE(FILE_DEVICE_UNKNOWN, 0x844, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)
NTSTATUS DadaPanelRead(UCHAR command, PULONG response, PULONG irq);
NTSTATUS DadaPanelBrightness(ULONG dbv, PULONG response, PULONG irq, PULONG previous);
NTSTATUS DadaMeasureTe(PULONG out);
NTSTATUS DadaPanelRefresh(ULONG hz, PULONG out);
static const GUID ControlGuid = {
    0xe6b34fc9, 0x83d2, 0x4961, {0xb3, 0x31, 0x02, 0xad, 0x40, 0x25, 0x27, 0x01}};
static PUCHAR Clocks, Mdss, Mdp, Dsi;
static KMUTEX Lock;
static BOOLEAN LinkCreated;
static BOOLEAN DebugMode, AddedAhb;
static NTSTATUS ClockStatus;
static ULONG Samples;
static const ULONG DsiOffsets[] = {
    0, 4, 8, 0xc, 0x24, 0x28, 0x3c, 0x40, 0x44, 0x48, 0x4c,
    0x60, 0x64, 0x68, 0x6c, 0x70, 0x74, 0x78, 0x80, 0x84,
    0xa8, 0xb8, 0xc0, 0x100, 0x104, 0x108, 0x110, 0x118, 0x11c,
    0x15c, 0x190, 0x1b8, 0x1ec, 0x1f0, 0x390
};
static ULONG Read(PUCHAR base, ULONG offset) {
    return READ_REGISTER_ULONG((PULONG)(base + offset));
}
static BOOLEAN DebugRequested(PUNICODE_STRING path) {
    WCHAR text[512];
    UNICODE_STRING keyPath, name;
    RtlInitEmptyUnicodeString(&keyPath, text, sizeof(text));
    if (!NT_SUCCESS(RtlAppendUnicodeStringToString(&keyPath, path)) ||
        !NT_SUCCESS(RtlAppendUnicodeToString(&keyPath, L"\\Parameters"))) return FALSE;
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, &keyPath, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    HANDLE key;
    if (!NT_SUCCESS(ZwOpenKey(&key, KEY_QUERY_VALUE, &oa))) return FALSE;
    UCHAR storage[64];
    ULONG used;
    RtlInitUnicodeString(&name, L"EnableAhbDebug");
    NTSTATUS status = ZwQueryValueKey(key, &name, KeyValuePartialInformation, storage, sizeof(storage), &used);
    ZwClose(key);
    PKEY_VALUE_PARTIAL_INFORMATION value = (PVOID)storage;
    return NT_SUCCESS(status) && value->Type == REG_DWORD && value->DataLength == 4 && *(PULONG)value->Data == 1;
}
static NTSTATUS AcquireAhb(VOID) {
    ULONG power = Read(Clocks, 0x1004), value = Read(Clocks, 0xb0);
    if (power == MAXULONG || value == MAXULONG || !(power & (1u << 16))) return STATUS_DEVICE_NOT_READY;
    if (!(value & 1)) {
        WRITE_REGISTER_ULONG((PULONG)(Clocks + 0xb0), value | 1);
        KeMemoryBarrier();
        AddedAhb = TRUE;
    }
    for (ULONG i = 0; i < 1000; i++) {
        value = Read(Clocks, 0xb0);
        if (value == MAXULONG) return STATUS_IO_DEVICE_ERROR;
        if ((value & 1) && (!(value & 0x80000000u) || ((value >> 28) & 7u) == 2)) return STATUS_SUCCESS;
        KeStallExecutionProcessor(10);
    }
    return STATUS_IO_TIMEOUT;
}
static NTSTATUS Complete(PIRP irp, NTSTATUS status, ULONG bytes) {
    irp->IoStatus.Status = status;
    irp->IoStatus.Information = bytes;
    IoCompleteRequest(irp, IO_NO_INCREMENT);
    return status;
}
static NTSTATUS CreateClose(PDEVICE_OBJECT device, PIRP irp) {
    UNREFERENCED_PARAMETER(device);
    return Complete(irp, STATUS_SUCCESS, 0);
}
static NTSTATUS Reject(PDEVICE_OBJECT device, PIRP irp) {
    UNREFERENCED_PARAMETER(device);
    return Complete(irp, STATUS_INVALID_DEVICE_REQUEST, 0);
}
static NTSTATUS Control(PDEVICE_OBJECT device, PIRP irp) {
    UNREFERENCED_PARAMETER(device);
    PIO_STACK_LOCATION stack = IoGetCurrentIrpStackLocation(irp);
    ULONG code = stack->Parameters.DeviceIoControl.IoControlCode;
    if (code == SET_REFRESH) {
        if (stack->Parameters.DeviceIoControl.InputBufferLength != 4 || stack->Parameters.DeviceIoControl.OutputBufferLength < 192)
            return Complete(irp, STATUS_INVALID_PARAMETER, 0);
        if (!DebugMode || !NT_SUCCESS(ClockStatus) || KeGetCurrentIrql() != PASSIVE_LEVEL)
            return Complete(irp, STATUS_DEVICE_NOT_READY, 0);
        PULONG out = irp->AssociatedIrp.SystemBuffer;
        ULONG hz = out[0];
        if (!DadaRateSupported(hz)) return Complete(irp, STATUS_INVALID_PARAMETER, 0);
        RtlZeroMemory(out, 192); out[0] = 192; out[1] = 1; out[2] = hz;
        KeWaitForSingleObject(&Lock, Executive, KernelMode, FALSE, NULL);
        if (Read(Mdss, 0) != 0xc0000000 || Read(Mdp, 0x4000) != ((2670u << 16) | 600u) ||
            Read(Mdp, 0x4024) != 4800 || !(Read(Mdp, 0x35284) & 1))
            out[3] = (ULONG)STATUS_DEVICE_CONFIGURATION_ERROR;
        else out[3] = (ULONG)DadaPanelRefresh(hz, out);
        KeReleaseMutex(&Lock, FALSE);
        return Complete(irp, STATUS_SUCCESS, 192);
    }
    if (code == MEASURE_TE) {
        if (stack->Parameters.DeviceIoControl.InputBufferLength || stack->Parameters.DeviceIoControl.OutputBufferLength < 64)
            return Complete(irp, STATUS_INVALID_PARAMETER, 0);
        if (!DebugMode || !NT_SUCCESS(ClockStatus) || KeGetCurrentIrql() != PASSIVE_LEVEL)
            return Complete(irp, STATUS_DEVICE_NOT_READY, 0);
        PULONG out = irp->AssociatedIrp.SystemBuffer;
        RtlZeroMemory(out, 64); out[0] = 64; out[1] = 1;
        KeWaitForSingleObject(&Lock, Executive, KernelMode, FALSE, NULL);
        out[3] = (ULONG)DadaMeasureTe(out);
        KeReleaseMutex(&Lock, FALSE);
        return Complete(irp, STATUS_SUCCESS, 64);
    }
    if (code == READ_PANEL || code == SET_BRIGHTNESS) {
        if (stack->Parameters.DeviceIoControl.InputBufferLength != 4 ||
            stack->Parameters.DeviceIoControl.OutputBufferLength < 64)
            return Complete(irp, STATUS_INVALID_PARAMETER, 0);
        if (!DebugMode || !NT_SUCCESS(ClockStatus) || KeGetCurrentIrql() != PASSIVE_LEVEL)
            return Complete(irp, STATUS_DEVICE_NOT_READY, 0);
        ULONG *out = irp->AssociatedIrp.SystemBuffer;
        ULONG command = out[0];
        if ((code == READ_PANEL && command > 255) ||
            (code == SET_BRIGHTNESS && (command < 25 || command > 2731)))
            return Complete(irp, STATUS_INVALID_PARAMETER, 0);
        RtlZeroMemory(out, 64);
        out[0] = 64; out[1] = 1; out[2] = command;
        KeWaitForSingleObject(&Lock, Executive, KernelMode, FALSE, NULL);
        if (code == READ_PANEL) out[3] = (ULONG)DadaPanelRead((UCHAR)command, out + 4, out + 8);
        else out[3] = (ULONG)DadaPanelBrightness(command, out + 4, out + 8, out + 9);
        KeReleaseMutex(&Lock, FALSE);
        return Complete(irp, STATUS_SUCCESS, 64);
    }
    if (stack->Parameters.DeviceIoControl.IoControlCode != READ_STATE)
        return Complete(irp, STATUS_INVALID_DEVICE_REQUEST, 0);
    if (stack->Parameters.DeviceIoControl.OutputBufferLength < SNAPSHOT_WORDS * 4)
        return Complete(irp, STATUS_BUFFER_TOO_SMALL, 0);
    if (KeGetCurrentIrql() != PASSIVE_LEVEL)
        return Complete(irp, STATUS_INVALID_DEVICE_STATE, 0);
    ULONG *out = irp->AssociatedIrp.SystemBuffer;
    RtlZeroMemory(out, SNAPSHOT_WORDS * 4);
    KeWaitForSingleObject(&Lock, Executive, KernelMode, FALSE, NULL);
    out[0] = SNAPSHOT_WORDS * 4;
    out[1] = 2;
    out[2] = DebugMode; // Mode1 adds only a display AHB software clock lease.
    out[4] = ++Samples;
    ULONGLONG now = KeQueryInterruptTime();
    out[5] = (ULONG)now;
    out[6] = (ULONG)(now >> 32);
    out[7] = (ULONG)_ReadStatusReg(ARM64_SYSREG(3, 0, 0, 0, 0));
    out[8] = Read(Clocks, 0x1004); // MDSS GDSC at af09004.
    out[9] = Read(Clocks, 0xb0);   // Display AHB branch.
    out[10] = Read(Clocks, 0x10);
    out[11] = Read(Clocks, 0x30);
    out[13] = AddedAhb;
    out[14] = (ULONG)ClockStatus;
    NTSTATUS status = STATUS_DEVICE_NOT_READY;
    if (out[8] != MAXULONG && (out[8] & (1u << 16)) && out[9] != MAXULONG && (out[9] & 1) &&
        (!(out[9] & 0x80000000u) || ((out[9] >> 28) & 7u) == 2)) {
        out[12] = Read(Mdss, 0);
        if (out[12] && out[12] != MAXULONG) {
            for (ULONG i = 0; i < RTL_NUMBER_OF(DsiOffsets); i++) {
                out[16 + i * 2] = DsiOffsets[i];
                out[17 + i * 2] = Read(Dsi, DsiOffsets[i]);
            }
            static const ULONG intfOffsets[] = {0, 0xac, 0x284, 0x288, 0x28c, 0x290, 0x294, 0x298, 0x2b0, 0x2b4};
            for (ULONG i = 0; i < 4; i++)
                for (ULONG n = 0; n < RTL_NUMBER_OF(intfOffsets); n++)
                    out[88 + i * 10 + n] = Read(Mdp, 0x34000 + i * 0x1000 + intfOffsets[n]);
            static const ULONG ctlOffsets[] = {0, 4, 8, 0x14, 0x18, 0x30, 0x34, 0x3c, 0x40, 0x48};
            for (ULONG i = 0; i < 2; i++)
                for (ULONG n = 0; n < RTL_NUMBER_OF(ctlOffsets); n++)
                    out[128 + i * 10 + n] = Read(Mdp, 0x15000 + i * 0x1000 + ctlOffsets[n]);
            static const ULONG vigOffsets[] = {0, 4, 8, 0xc, 0x10, 0x14, 0x18, 0x1c, 0x24, 0x30};
            for (ULONG n = 0; n < RTL_NUMBER_OF(vigOffsets); n++)
                out[152 + n] = Read(Mdp, 0x4000 + vigOffsets[n]);
            status = STATUS_SUCCESS;
        }
    }
    out[3] = (ULONG)status;
    KeReleaseMutex(&Lock, FALSE);
    return Complete(irp, STATUS_SUCCESS, SNAPSHOT_WORDS * 4);
}
static VOID Unload(PDRIVER_OBJECT driver) {
    UNICODE_STRING link;
    RtlInitUnicodeString(&link, L"\\DosDevices\\DadaDisplayProbe");
    if (LinkCreated) IoDeleteSymbolicLink(&link);
    if (driver->DeviceObject) IoDeleteDevice(driver->DeviceObject);
    if (Clocks) {
        ULONG value = Read(Clocks, 0xb0);
        if (AddedAhb && value != MAXULONG) {
            WRITE_REGISTER_ULONG((PULONG)(Clocks + 0xb0), value & ~1u);
            KeMemoryBarrier();
        }
        MmUnmapIoSpace(Clocks, 0x2000);
    }
    if (Mdss) MmUnmapIoSpace(Mdss, 0x1000);
    if (Mdp) MmUnmapIoSpace(Mdp, 0x90000);
    if (Dsi) MmUnmapIoSpace(Dsi, 0x1000);
}
DRIVER_INITIALIZE DriverEntry;
DRIVER_INITIALIZE DadaDisplayProbeEntry;
void __security_init_cookie(void);
__declspec(safebuffers) NTSTATUS DadaDisplayProbeEntry(PDRIVER_OBJECT driver, PUNICODE_STRING path) {
    __security_init_cookie();
    return DriverEntry(driver, path);
}
NTSTATUS DriverEntry(PDRIVER_OBJECT driver, PUNICODE_STRING path) {
    DebugMode = DebugRequested(path);
    ClockStatus = STATUS_SUCCESS;
    ULONG midr = (ULONG)_ReadStatusReg(ARM64_SYSREG(3, 0, 0, 0, 0));
    if ((midr != 0x513f0014 && midr != 0x514f0014) || KeQueryActiveProcessorCountEx(0) != 8)
        return STATUS_NOT_SUPPORTED;
    KeInitializeMutex(&Lock, 0);
    PHYSICAL_ADDRESS p;
    p.QuadPart = 0xaf08000; Clocks = MmMapIoSpaceEx(p, 0x2000, (DebugMode ? PAGE_READWRITE : PAGE_READONLY) | PAGE_NOCACHE);
    p.QuadPart = 0xae00000; Mdss = MmMapIoSpaceEx(p, 0x1000, PAGE_READONLY | PAGE_NOCACHE);
    p.QuadPart = 0xae01000; Mdp = MmMapIoSpaceEx(p, 0x90000, PAGE_READONLY | PAGE_NOCACHE);
    p.QuadPart = 0xae94000; Dsi = MmMapIoSpaceEx(p, 0x1000, PAGE_READONLY | PAGE_NOCACHE);
    NTSTATUS status = STATUS_INSUFFICIENT_RESOURCES;
    if (!Clocks || !Mdss || !Mdp || !Dsi) goto fail;
    if (DebugMode) ClockStatus = AcquireAhb();
    for (ULONG i = 0; i <= IRP_MJ_MAXIMUM_FUNCTION; i++) driver->MajorFunction[i] = Reject;
    driver->MajorFunction[IRP_MJ_CREATE] = CreateClose;
    driver->MajorFunction[IRP_MJ_CLOSE] = CreateClose;
    driver->MajorFunction[IRP_MJ_DEVICE_CONTROL] = Control;
    UNICODE_STRING name, sddl, link;
    RtlInitUnicodeString(&name, L"\\Device\\DadaDisplayProbe");
    RtlInitUnicodeString(&sddl, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)");
    PDEVICE_OBJECT device;
    status = IoCreateDeviceSecure(driver, 0, &name, FILE_DEVICE_UNKNOWN, FILE_DEVICE_SECURE_OPEN, FALSE, &sddl, &ControlGuid, &device);
    if (!NT_SUCCESS(status)) goto fail;
    RtlInitUnicodeString(&link, L"\\DosDevices\\DadaDisplayProbe");
    status = IoCreateSymbolicLink(&link, &name);
    if (!NT_SUCCESS(status)) goto fail;
    LinkCreated = TRUE;
    device->Flags |= DO_BUFFERED_IO;
    device->Flags &= ~DO_DEVICE_INITIALIZING;
    driver->DriverUnload = Unload;
    return STATUS_SUCCESS;
fail:
    Unload(driver);
    return status;
}

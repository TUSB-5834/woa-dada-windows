#include "keys.h"

static ULONG Read(PUCHAR base, ULONG offset) {
    return READ_REGISTER_ULONG((PULONG)(base + offset));
}
static PUCHAR Map(ULONGLONG base, SIZE_T size, BOOLEAN readonly) {
    PHYSICAL_ADDRESS address;
    address.QuadPart = base;
    return MmMapIoSpaceEx(address, size, (readonly ? PAGE_READONLY : PAGE_READWRITE) | PAGE_NOCACHE);
}
static NTSTATUS ReadPmic(DK_CONTEXT *c, ULONG which, UCHAR reg, UCHAR *value) {
    PUCHAR base = c->observer[which];
    WRITE_REGISTER_ULONG((PULONG)base, 0x08000000u | ((ULONG)reg << 4));
    KeMemoryBarrier();
    for (ULONG i = 0; i < 1000; i++) {
        ULONG status = Read(base, 8);
        if (status & 1) {
            if (status & 0x0e)
                return STATUS_IO_DEVICE_ERROR;
            *value = (UCHAR)Read(base, 0x18);
            return STATUS_SUCCESS;
        }
        KeStallExecutionProcessor(1);
    }
    return STATUS_IO_TIMEOUT;
}
VOID DkRecordInit(DK_CONTEXT *c, NTSTATUS status) {
    c->hardware.Status = (ULONG)status;
    WDFKEY key;
    if (NT_SUCCESS(WdfDriverOpenParametersRegistryKey(WdfGetDriver(), KEY_SET_VALUE, WDF_NO_OBJECT_ATTRIBUTES,
                                                      &key))) {
        DECLARE_CONST_UNICODE_STRING(name, L"HardwareProbe");
        WdfRegistryAssignValue(key, &name, REG_BINARY, sizeof(c->hardware), &c->hardware);
        WdfRegistryClose(key);
    }
}
NTSTATUS DkHardwareMap(DK_CONTEXT *c, WDFCMRESLIST resources) {
    ULONG found = 0;
    for (ULONG i = 0; i < WdfCmResourceListGetCount(resources); i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR r = WdfCmResourceListGetDescriptor(resources, i);
        if (r->Type != CmResourceTypeMemory)
            return STATUS_DEVICE_CONFIGURATION_ERROR;
        ULONGLONG address = r->u.Memory.Start.QuadPart;
        ULONG length = r->u.Memory.Length;
        ULONG bit = address == 0xc400000 && length == 0x3000    ? 1
                    : address == 0xc42d000 && length == 0x4000  ? 2
                    : address == 0xc440000 && length == 0x80000 ? 4
                                                                : 0;
        if (!bit || (found & bit))
            return STATUS_DEVICE_CONFIGURATION_ERROR;
        found |= bit;
    }
    if (found != 7)
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    c->map = Map(0xc400000, 0x3000, TRUE);
    c->cfg = Map(0xc42d000, 0x4000, TRUE);
    if (!c->map || !c->cfg)
        return STATUS_INSUFFICIENT_RESOURCES;
    ULONG version = Read(c->map, 0), count = Read(c->map, 4) & 0x7ff;
    c->hardware.SpmiVersion = version;
    if (version < 0x70000000 || version >= 0x80000000 || !count || count > 1024)
        return STATUS_NOT_SUPPORTED;
    ULONG apid[2] = {MAXULONG, MAXULONG};
    for (ULONG i = 0; i < count; i++) {
        ULONG ppid = (Read(c->map, 0x2000 + i * 4) >> 8) & 0xfff;
        ULONG which = ppid == 0x013 ? 0 : ppid == 0x18d ? 1 : 2;
        if (which < 2 && (Read(c->cfg, i * 4) & 7) == 0)
            apid[which] = i;
    }
    if (apid[0] == MAXULONG || apid[1] == MAXULONG)
        return STATUS_ACCESS_DENIED;
    c->hardware.PonApid = apid[0];
    c->hardware.GpioApid = apid[1];
    for (ULONG i = 0; i < 2; i++) {
        c->observer[i] = Map(0xc440000 + apid[i] * 0x20, 0x20, FALSE);
        if (!c->observer[i])
            return STATUS_INSUFFICIENT_RESOURCES;
    }
    static const UCHAR gpio_regs[] = {4, 5, 0x40, 0x46, 0x42, 0x41};
    ULONG *fields[] = {&c->hardware.GpioType,   &c->hardware.GpioSubtype, &c->hardware.GpioMode,
                       &c->hardware.GpioEnable, &c->hardware.GpioPull,    &c->hardware.GpioVin};
    UCHAR value;
    NTSTATUS status = ReadPmic(c, 0, 5, &value);
    if (!NT_SUCCESS(status))
        return status;
    c->hardware.PonSubtype = value;
    for (ULONG i = 0; i < RTL_NUMBER_OF(gpio_regs); i++) {
        status = ReadPmic(c, 1, gpio_regs[i], &value);
        if (!NT_SUCCESS(status))
            return status;
        *fields[i] = value;
    }
    if (c->hardware.PonSubtype != 9 || c->hardware.GpioType != 0x10 || c->hardware.GpioSubtype < 0x10 ||
        c->hardware.GpioSubtype > 0x15 || c->hardware.GpioMode != 0 || !(c->hardware.GpioEnable & 0x80))
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    return STATUS_SUCCESS;
}
NTSTATUS DkHardwareRead(DK_CONTEXT *c, UCHAR *sample) {
    UCHAR pon, gpio;
    NTSTATUS status = ReadPmic(c, 0, 0x10, &pon);
    if (!NT_SUCCESS(status))
        return status;
    status = ReadPmic(c, 1, 0x10, &gpio);
    if (!NT_SUCCESS(status))
        return status;
    c->hardware.PonStatus = pon;
    c->hardware.GpioStatus = gpio;
    *sample = dk_decode(pon, gpio);
    return STATUS_SUCCESS;
}
VOID DkHardwareUnmap(DK_CONTEXT *c) {
    for (ULONG i = 0; i < 2; i++)
        if (c->observer[i]) {
            MmUnmapIoSpace(c->observer[i], 0x20);
            c->observer[i] = NULL;
        }
    if (c->cfg) {
        MmUnmapIoSpace(c->cfg, 0x4000);
        c->cfg = NULL;
    }
    if (c->map) {
        MmUnmapIoSpace(c->map, 0x3000);
        c->map = NULL;
    }
}

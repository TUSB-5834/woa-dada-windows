#include "keys.h"

static const UCHAR kKeyIrqMasks[2] = {0xc0u, 0x01u};

static ULONG Read(PUCHAR base, ULONG offset) {
    return READ_REGISTER_ULONG((PULONG)(base + offset));
}
static VOID Write(PUCHAR base, ULONG offset, ULONG value) {
    WRITE_REGISTER_ULONG((PULONG)(base + offset), value);
}
static PUCHAR Map(ULONGLONG base, SIZE_T size, BOOLEAN readonly) {
    PHYSICAL_ADDRESS address;
    address.QuadPart = base;
    return MmMapIoSpaceEx(address, size, (readonly ? PAGE_READONLY : PAGE_READWRITE) | PAGE_NOCACHE);
}
static NTSTATUS SpmiTransfer(PUCHAR base, UCHAR reg, UCHAR *value, BOOLEAN write) {
    if (!base)
        return STATUS_DEVICE_NOT_READY;
    if (write)
        Write(base, 0x10u, *value);
    Write(base, 0u, (write ? 0u : 0x08000000u) | ((ULONG)reg << 4));
    KeMemoryBarrier();
    for (ULONG i = 0; i < 1000u; i++) {
        ULONG status = Read(base, 8u);
        if (status & 1u) {
            if (status & 0x0eu)
                return STATUS_IO_DEVICE_ERROR;
            if (!write)
                *value = (UCHAR)Read(base, 0x18u);
            return STATUS_SUCCESS;
        }
        KeStallExecutionProcessor(1u);
    }
    return STATUS_IO_TIMEOUT;
}
static NTSTATUS ReadPmic(DK_CONTEXT *c, ULONG which, UCHAR reg, UCHAR *value) {
    return SpmiTransfer(c->observer[which], reg, value, FALSE);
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
VOID DkRecordIrqDiag(DK_CONTEXT *c) {
    c->irq_diag.Size = sizeof(c->irq_diag);
    c->irq_diag.Version = 1u;
    WDFKEY key;
    if (NT_SUCCESS(WdfDriverOpenParametersRegistryKey(WdfGetDriver(), KEY_SET_VALUE, WDF_NO_OBJECT_ATTRIBUTES,
                                                      &key))) {
        DECLARE_CONST_UNICODE_STRING(name, L"IrqProbe");
        WdfRegistryAssignValue(key, &name, REG_BINARY, sizeof(c->irq_diag), &c->irq_diag);
        WdfRegistryClose(key);
    }
}
VOID DkHardwareMaskUnexpectedApids(DK_CONTEXT *c, BOOLEAN during_boot) {
    if (!c->intr || !c->cfg || !c->map || !c->apid_count)
        return;
    ULONG words = (c->apid_count + 31u) / 32u;
    if (words > 32u)
        words = 32u;
    for (ULONG w = 0; w < words; w++) {
        ULONG bits = Read(c->intr, 4u * w);
        while (bits) {
            ULONG b = 0;
            while (b < 32u && !(bits & (1u << b)))
                b++;
            if (b >= 32u)
                break;
            bits &= ~(1u << b);
            ULONG apid = w * 32u + b;
            if (apid >= c->apid_count || apid == c->pon_irq_apid || apid == c->gpio_irq_apid)
                continue;
            if ((Read(c->cfg, 4u * apid) & 7u) != 0u)
                continue;
            if ((Read(c->map, 0x2000u + 4u * apid) & 0x1000000u) == 0u)
                continue;
            PUCHAR ch = Map(0x0c500000ULL + 0x1000ULL * apid, 0x1000u, FALSE);
            if (!ch)
                continue;
            Write(ch, 0x100u, 0u);
            Write(ch, 0x108u, 0xffu);
            KeMemoryBarrier();
            MmUnmapIoSpace(ch, 0x1000u);
            if (during_boot) {
                c->irq_diag.BootMasked++;
            } else {
                c->irq_diag.IrqSpurious++;
                c->irq_diag.LastSpuriousApid = apid;
            }
        }
    }
}
NTSTATUS DkHardwareSetInterrupts(DK_CONTEXT *c, BOOLEAN on) {
    if (!c->irq_mode)
        return STATUS_SUCCESS;
    NTSTATUS result = STATUS_SUCCESS;
    for (ULONG i = 0; i < 2u; i++) {
        if (!c->channel[i] || !c->irq_reg[i])
            continue;
        UCHAR value = 0xffu;
        Write(c->irq_reg[i], 0x100u, 0u);
        KeMemoryBarrier();
        NTSTATUS status = SpmiTransfer(c->channel[i], 0x16u, &value, TRUE);
        if (!on) {
            if (!NT_SUCCESS(status))
                result = status;
            continue;
        }
        if (!NT_SUCCESS(status))
            return status;
        for (UCHAR reg = 0x11u; reg <= 0x13u; reg++) {
            status = SpmiTransfer(c->observer[i], reg, &value, FALSE);
            if (!NT_SUCCESS(status))
                return status;
            value |= kKeyIrqMasks[i];
            status = SpmiTransfer(c->channel[i], reg, &value, TRUE);
            if (!NT_SUCCESS(status))
                return status;
        }
        value = kKeyIrqMasks[i];
        status = SpmiTransfer(c->channel[i], 0x14u, &value, TRUE);
        if (!NT_SUCCESS(status))
            return status;
        Write(c->irq_reg[i], 0x108u, value);
        Write(c->irq_reg[i], 0x100u, 1u);
        KeMemoryBarrier();
        status = SpmiTransfer(c->channel[i], 0x15u, &value, TRUE);
        if (!NT_SUCCESS(status))
            return status;
    }
    return result;
}
BOOLEAN DkHardwareHandleIrq(DK_CONTEXT *c, UCHAR *pon_pending_out) {
    if (pon_pending_out)
        *pon_pending_out = 0u;
    if (!c->irq_mode)
        return FALSE;
    BOOLEAN handled = FALSE;
    for (ULONG i = 0; i < 2u; i++) {
        if (!c->irq_reg[i] || !c->channel[i])
            continue;
        UCHAR raw_pending = (UCHAR)Read(c->irq_reg[i], 0x104u);
        UCHAR pending = raw_pending & kKeyIrqMasks[i];
        if (pending) {
            if (i == 0u && pon_pending_out)
                *pon_pending_out = pending;
            Write(c->irq_reg[i], 0x108u, pending);
            KeMemoryBarrier();
            if (!NT_SUCCESS(SpmiTransfer(c->channel[i], 0x14u, &pending, TRUE))) {
                Write(c->irq_reg[i], 0x100u, 0u);
                c->core.failures = 4u;
            }
            if (i == 0u)
                c->irq_diag.IrqPon++;
            else
                c->irq_diag.IrqGpio++;
            c->irq_diag.IrqTotal++;
            handled = TRUE;
        }
        UCHAR extra = raw_pending & (UCHAR)(~kKeyIrqMasks[i]);
        if (extra) {
            Write(c->irq_reg[i], 0x108u, extra);
            (VOID)SpmiTransfer(c->channel[i], 0x16u, &extra, TRUE);
            (VOID)SpmiTransfer(c->channel[i], 0x14u, &extra, TRUE);
            c->irq_diag.IrqSpurious++;
            c->irq_diag.LastSpuriousApid = (i == 0u) ? c->pon_irq_apid : c->gpio_irq_apid;
            handled = TRUE;
        }
    }
    if (!handled) {
        ULONG before = c->irq_diag.IrqSpurious;
        DkHardwareMaskUnexpectedApids(c, FALSE);
        if (c->irq_diag.IrqSpurious != before)
            handled = TRUE;
    }
    return handled;
}
NTSTATUS DkHardwareMap(DK_CONTEXT *c, WDFCMRESLIST raw, WDFCMRESLIST resources,
                       PFN_WDF_INTERRUPT_ISR isr, PFN_WDF_INTERRUPT_ENABLE irq_enable,
                       PFN_WDF_INTERRUPT_DISABLE irq_disable) {
    ULONG found = 0;
    PCM_PARTIAL_RESOURCE_DESCRIPTOR raw_irq = NULL, trans_irq = NULL;
    RtlZeroMemory(&c->irq_diag, sizeof(c->irq_diag));
    c->irq_diag.Size = sizeof(c->irq_diag);
    c->irq_diag.Version = 1u;
    c->irq_mode = FALSE;
    c->pon_irq_apid = MAXULONG;
    c->gpio_irq_apid = MAXULONG;

    for (ULONG i = 0; i < WdfCmResourceListGetCount(resources); i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR r = WdfCmResourceListGetDescriptor(resources, i);
        if (r->Type == CmResourceTypeInterrupt) {
            if (trans_irq)
                return STATUS_DEVICE_CONFIGURATION_ERROR;
            raw_irq = WdfCmResourceListGetDescriptor(raw, i);
            trans_irq = r;
            continue;
        }
        if (r->Type != CmResourceTypeMemory)
            return STATUS_DEVICE_CONFIGURATION_ERROR;
        ULONGLONG address = r->u.Memory.Start.QuadPart;
        ULONG length = r->u.Memory.Length;
        ULONG bit = address == 0x0c400000ULL && length == 0x3000u     ? 1u
                    : address == 0x0c42d000ULL && length == 0x4000u   ? 2u
                    : address == 0x0c440000ULL && length == 0x80000u  ? 4u
                    : address == 0x0c500000ULL && length == 0x400000u ? 8u
                    : address == 0x0c4c0000ULL && length == 0x10000u  ? 16u
                    : address == 0x0b220000ULL && length == 0x10000u  ? 32u
                                                                      : 0u;
        if (!bit || (found & bit))
            return STATUS_DEVICE_CONFIGURATION_ERROR;
        found |= bit;
    }
    if ((found & 7u) != 7u)
        return STATUS_DEVICE_CONFIGURATION_ERROR;

    c->map = Map(0x0c400000ULL, 0x3000u, TRUE);
    c->cfg = Map(0x0c42d000ULL, 0x4000u, TRUE);
    if (!c->map || !c->cfg)
        return STATUS_INSUFFICIENT_RESOURCES;
    ULONG version = Read(c->map, 0u), count = Read(c->map, 4u) & 0x7ffu;
    c->hardware.SpmiVersion = version;
    c->apid_count = count;
    if (version < 0x70000000u || version >= 0x80000000u || !count || count > 1024u)
        return STATUS_NOT_SUPPORTED;

    ULONG apid[2] = {MAXULONG, MAXULONG};
    ULONG irq_apid[2] = {MAXULONG, MAXULONG};
    for (ULONG i = 0; i < count; i++) {
        ULONG entry = Read(c->map, 0x2000u + i * 4u);
        ULONG ppid = (entry >> 8) & 0xfffu;
        ULONG which = ppid == 0x013u ? 0u : ppid == 0x18du ? 1u : 2u;
        if (which >= 2u)
            continue;
        ULONG owner = Read(c->cfg, i * 4u) & 7u;
        if (owner == 0u)
            apid[which] = i;
        if (entry & 0x1000000u)
            irq_apid[which] = (owner == 0u) ? i : MAXULONG;
    }
    if (apid[0] == MAXULONG || apid[1] == MAXULONG)
        return STATUS_ACCESS_DENIED;
    c->hardware.PonApid = apid[0];
    c->hardware.GpioApid = apid[1];
    c->pon_irq_apid = irq_apid[0];
    c->gpio_irq_apid = irq_apid[1];
    c->irq_diag.PonIrqApid = irq_apid[0];
    c->irq_diag.GpioIrqApid = irq_apid[1];

    for (ULONG i = 0; i < 2u; i++) {
        c->observer[i] = Map(0x0c440000ULL + (ULONGLONG)apid[i] * 0x20ULL, 0x20u, FALSE);
        if (!c->observer[i])
            return STATUS_INSUFFICIENT_RESOURCES;
    }

    static const UCHAR gpio_regs[] = {4, 5, 0x40, 0x46, 0x42, 0x41};
    ULONG *fields[] = {&c->hardware.GpioType,   &c->hardware.GpioSubtype, &c->hardware.GpioMode,
                       &c->hardware.GpioEnable, &c->hardware.GpioPull,    &c->hardware.GpioVin};
    UCHAR value;
    NTSTATUS status = ReadPmic(c, 0u, 5u, &value);
    if (!NT_SUCCESS(status))
        return status;
    c->hardware.PonSubtype = value;
    for (ULONG i = 0; i < RTL_NUMBER_OF(gpio_regs); i++) {
        status = ReadPmic(c, 1u, gpio_regs[i], &value);
        if (!NT_SUCCESS(status))
            return status;
        *fields[i] = value;
    }
    if (c->hardware.PonSubtype != 9u || c->hardware.GpioType != 0x10u || c->hardware.GpioSubtype < 0x10u ||
        c->hardware.GpioSubtype > 0x15u || c->hardware.GpioMode != 0u || !(c->hardware.GpioEnable & 0x80u))
        return STATUS_DEVICE_CONFIGURATION_ERROR;

    if (trans_irq && raw_irq && (found & 8u) && irq_apid[0] != MAXULONG && irq_apid[1] != MAXULONG) {
        for (ULONG i = 0; i < 2u; i++) {
            c->channel[i] = Map(0x0c500000ULL + (ULONGLONG)apid[i] * 0x1000ULL, 0x1000u, FALSE);
            if (!c->channel[i])
                return STATUS_INSUFFICIENT_RESOURCES;
            if (irq_apid[i] == apid[i]) {
                c->irq_reg[i] = c->channel[i];
            } else {
                c->irq_reg[i] = Map(0x0c500000ULL + (ULONGLONG)irq_apid[i] * 0x1000ULL, 0x1000u, FALSE);
                if (!c->irq_reg[i])
                    return STATUS_INSUFFICIENT_RESOURCES;
            }
        }
        if (found & 16u) {
            c->intr = Map(0x0c4c0000ULL, 0x10000u, TRUE);
            if (!c->intr)
                return STATUS_INSUFFICIENT_RESOURCES;
        }
        WDF_INTERRUPT_CONFIG irq_cfg;
        WDF_INTERRUPT_CONFIG_INIT(&irq_cfg, isr, NULL);
        irq_cfg.PassiveHandling = TRUE;
        irq_cfg.EvtInterruptEnable = irq_enable;
        irq_cfg.EvtInterruptDisable = irq_disable;
        irq_cfg.InterruptRaw = raw_irq;
        irq_cfg.InterruptTranslated = trans_irq;
        status = WdfInterruptCreate(c->device, &irq_cfg, WDF_NO_OBJECT_ATTRIBUTES, &c->interrupt);
        if (!NT_SUCCESS(status))
            return status;
        c->irq_mode = TRUE;
        c->irq_diag.IrqMode = 1u;
        c->irq_diag.IrqRawVector = raw_irq->u.Interrupt.Vector;
        c->irq_diag.IrqTranslatedVector = trans_irq->u.Interrupt.Vector;
        c->irq_diag.IrqWakeCapable =
            ((raw_irq->Flags & CM_RESOURCE_INTERRUPT_WAKE_HINT) ||
             (trans_irq->Flags & CM_RESOURCE_INTERRUPT_WAKE_HINT))
                ? 1u
                : 0u;
    }

    DkRecordIrqDiag(c);
    return STATUS_SUCCESS;
}
NTSTATUS DkHardwareRead(DK_CONTEXT *c, UCHAR *sample) {
    UCHAR pon, gpio;
    NTSTATUS status = ReadPmic(c, 0u, 0x10u, &pon);
    if (!NT_SUCCESS(status))
        return status;
    status = ReadPmic(c, 1u, 0x10u, &gpio);
    if (!NT_SUCCESS(status))
        return status;
    c->hardware.PonStatus = pon;
    c->hardware.GpioStatus = gpio;
    *sample = dk_decode(pon, gpio);
    return STATUS_SUCCESS;
}
VOID DkHardwareUnmap(DK_CONTEXT *c) {
    (VOID)DkHardwareSetInterrupts(c, FALSE);
    c->irq_mode = FALSE;
    c->interrupt = NULL;
    for (ULONG i = 0; i < 2u; i++) {
        if (c->irq_reg[i] && c->irq_reg[i] != c->channel[i]) {
            MmUnmapIoSpace(c->irq_reg[i], 0x1000u);
        }
        c->irq_reg[i] = NULL;
        if (c->channel[i]) {
            MmUnmapIoSpace(c->channel[i], 0x1000u);
            c->channel[i] = NULL;
        }
        if (c->observer[i]) {
            MmUnmapIoSpace(c->observer[i], 0x20u);
            c->observer[i] = NULL;
        }
    }
    if (c->intr) {
        MmUnmapIoSpace(c->intr, 0x10000u);
        c->intr = NULL;
    }
    if (c->cfg) {
        MmUnmapIoSpace(c->cfg, 0x4000u);
        c->cfg = NULL;
    }
    if (c->map) {
        MmUnmapIoSpace(c->map, 0x3000u);
        c->map = NULL;
    }
}

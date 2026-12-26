/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "haptics.h"

#define SPMI_CORE_PHYS   0x0c400000ULL
#define SPMI_CORE_BYTES  0x3000u
#define SPMI_CNFG_PHYS   0x0c42d000ULL
#define SPMI_CNFG_BYTES  0x4000u
#define SPMI_OBSRVR_PHYS 0x0c440000ULL
#define SPMI_CHNLS_PHYS  0x0c500000ULL

static ULONG Read32(PUCHAR base, ULONG offset) {
    return READ_REGISTER_ULONG((volatile ULONG *)(base + offset));
}

static VOID Write32(PUCHAR base, ULONG offset, ULONG value) {
    WRITE_REGISTER_ULONG((volatile ULONG *)(base + offset), value);
}

static PUCHAR MapIo(ULONGLONG phys, SIZE_T bytes, BOOLEAN readonly) {
    PHYSICAL_ADDRESS addr;
    addr.QuadPart = (LONGLONG)phys;
    return (PUCHAR)MmMapIoSpaceEx(addr, bytes, (readonly ? PAGE_READONLY : PAGE_READWRITE) | PAGE_NOCACHE);
}

static int SpmiTransfer(PUCHAR base, uint8_t reg, uint8_t *value, BOOLEAN write) {
    if (!base)
        return -1;
    for (ULONG attempt = 0; attempt < 3u; attempt++) {
        if (attempt > 0u)
            KeStallExecutionProcessor(30u);
        if (write)
            Write32(base, 0x10u, *value);
        Write32(base, 0x00u, (write ? 0u : 0x08000000u) | ((ULONG)reg << 4));
        KeMemoryBarrier();
        BOOLEAN completed = FALSE;
        for (ULONG i = 0; i < 1000u; i++) {
            ULONG status = Read32(base, 0x08u);
            if (status & 1u) {
                if (status & 0x0eu) {
                    completed = TRUE;
                    break;
                }
                if (!write)
                    *value = (uint8_t)Read32(base, 0x18u);
                return 0;
            }
            KeStallExecutionProcessor(1u);
        }
        if (!completed)
            return -1;
    }
    return -1;
}

static int IoReadReg(void *cookie, unsigned module, uint8_t reg, uint8_t *val) {
    DH_CONTEXT *c = (DH_CONTEXT *)cookie;
    if (module >= DH_MOD_COUNT || !c->observer[module])
        return -1;
    return SpmiTransfer(c->observer[module], reg, val, FALSE);
}

static int IoWriteReg(void *cookie, unsigned module, uint8_t reg, uint8_t val) {
    DH_CONTEXT *c = (DH_CONTEXT *)cookie;
    if (module >= 2u || !c->channel[module])
        return -1;
    return SpmiTransfer(c->channel[module], reg, &val, TRUE);
}

static void IoStallUs(void *cookie, unsigned us) {
    UNREFERENCED_PARAMETER(cookie);
    KeStallExecutionProcessor(us);
}

static void IoSleepMs(void *cookie, unsigned ms) {
    UNREFERENCED_PARAMETER(cookie);
    if (ms == 0u)
        return;
    LARGE_INTEGER interval;
    interval.QuadPart = -10000LL * (LONGLONG)ms;
    (VOID)KeDelayExecutionThread(KernelMode, FALSE, &interval);
}

void DhBindIo(DH_CONTEXT *c, DH_IO *io) {
    io->cookie = c;
    io->read_reg = IoReadReg;
    io->write_reg = IoWriteReg;
    io->stall_us = IoStallUs;
    io->sleep_ms = IoSleepMs;
}

VOID DhHardwareDisableIrqs(DH_CONTEXT *c) {
    for (ULONG i = 0; i < 2u; i++) {
        if (c->channel[i] && c->irq_owner[i])
            Write32(c->channel[i], 0x100u, 0u);
    }
}

VOID DhRecordProbe(DH_CONTEXT *c, NTSTATUS status) {
    DADA_HAPTICS_SNAPSHOT snap;
    dh_fill_snapshot(&c->core, &snap);
    snap.status = (uint32_t)status;
    snap.spmi_version = c->spmi_version;
    snap.cfg_apid = c->apid[0];
    snap.ptn_apid = c->apid[1];
    snap.cfg_irq_owner = c->irq_owner[0];
    snap.ptn_irq_owner = c->irq_owner[1];

    WDFKEY key;
    if (NT_SUCCESS(WdfDriverOpenParametersRegistryKey(WdfGetDriver(), KEY_SET_VALUE,
                                                      WDF_NO_OBJECT_ATTRIBUTES, &key))) {
        DECLARE_CONST_UNICODE_STRING(probe_name, L"HardwareProbe");
        DECLARE_CONST_UNICODE_STRING(status_name, L"InitStatus");
        WdfRegistryAssignULong(key, &status_name, (ULONG)status);
        WdfRegistryAssignValue(key, &probe_name, REG_BINARY, sizeof(snap), &snap);
        WdfRegistryClose(key);
    }
}

NTSTATUS DhHardwareMap(DH_CONTEXT *c) {
    for (ULONG i = 0; i < DH_MOD_COUNT; i++) {
        c->apid[i] = MAXULONG;
        c->irq_owner[i] = FALSE;
        c->observer[i] = NULL;
        c->channel[i] = NULL;
    }

    PUCHAR core = MapIo(SPMI_CORE_PHYS, SPMI_CORE_BYTES, TRUE);
    PUCHAR cnfg = MapIo(SPMI_CNFG_PHYS, SPMI_CNFG_BYTES, TRUE);
    if (!core || !cnfg) {
        if (cnfg)
            MmUnmapIoSpace(cnfg, SPMI_CNFG_BYTES);
        if (core)
            MmUnmapIoSpace(core, SPMI_CORE_BYTES);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    ULONG version = Read32(core, 0u);
    ULONG count = Read32(core, 4u) & 0x7ffu;
    c->spmi_version = version;

    NTSTATUS status = STATUS_SUCCESS;
    if (version < 0x70000000u || version >= 0x80000000u || count == 0u || count > 1024u)
        status = STATUS_NOT_SUPPORTED;

    for (ULONG i = 0; i < count && NT_SUCCESS(status); i++) {
        ULONG map = Read32(core, 0x2000u + 4u * i);
        if (!map)
            continue;
        ULONG ppid = (map >> 8) & 0xfffu;
        ULONG slot = (ppid == DH_PPID_CFG)    ? DH_MOD_CFG
                   : (ppid == DH_PPID_PTN)    ? DH_MOD_PTN
                   : (ppid == DH_PPID_HBOOST) ? DH_MOD_HBOOST
                   : (ppid == DH_PPID_SDAM)   ? DH_MOD_SDAM
                                              : DH_MOD_COUNT;
        if (slot >= DH_MOD_COUNT)
            continue;
        ULONG owner = Read32(cnfg, 4u * i) & 0x7u;
        if (slot < 2u) {
            if (owner == 0u) {
                c->apid[slot] = i;
                c->irq_owner[slot] = (map & 0x01000000u) != 0u;
            }
        } else {
            /* Optional read-only observers (HBOOST / SDAM): prefer EE0, else accept first APID */
            if (owner == 0u || c->apid[slot] == MAXULONG)
                c->apid[slot] = i;
        }
    }

    MmUnmapIoSpace(cnfg, SPMI_CNFG_BYTES);
    MmUnmapIoSpace(core, SPMI_CORE_BYTES);

    if (!NT_SUCCESS(status))
        return status;
    if (c->apid[DH_MOD_CFG] == MAXULONG || c->apid[DH_MOD_PTN] == MAXULONG)
        return STATUS_ACCESS_DENIED;

    for (ULONG i = 0; i < 2u; i++) {
        c->observer[i] = MapIo(SPMI_OBSRVR_PHYS + 0x20ULL * c->apid[i], 0x20u, FALSE);
        c->channel[i] = MapIo(SPMI_CHNLS_PHYS + 0x1000ULL * c->apid[i], 0x1000u, FALSE);
        if (!c->observer[i] || !c->channel[i]) {
            DhHardwareUnmap(c);
            return STATUS_INSUFFICIENT_RESOURCES;
        }
    }

    /* Map optional read-only observers for HBOOST (0x7f2) and PMK8550 SDAM (0x09d) */
    for (ULONG i = 2u; i < DH_MOD_COUNT; i++) {
        if (c->apid[i] != MAXULONG)
            c->observer[i] = MapIo(SPMI_OBSRVR_PHYS + 0x20ULL * c->apid[i], 0x20u, FALSE);
    }
    return STATUS_SUCCESS;
}

VOID DhHardwareUnmap(DH_CONTEXT *c) {
    for (ULONG i = 0; i < DH_MOD_COUNT; i++) {
        if (c->channel[i]) {
            MmUnmapIoSpace(c->channel[i], 0x1000u);
            c->channel[i] = NULL;
        }
        if (c->observer[i]) {
            MmUnmapIoSpace(c->observer[i], 0x20u);
            c->observer[i] = NULL;
        }
        c->irq_owner[i] = FALSE;
    }
}

/* SPDX-License-Identifier: GPL-3.0-or-later */
/* SM8750 SPMI PMIC Arbiter v7.2 helper adapted from dada-haptics/hardware.c. */
#include "spmi_v7.h"

#define SPMI_CORE_PHYS   0x0c400000ULL
#define SPMI_CORE_BYTES  0x3000u
#define SPMI_CNFG_PHYS   0x0c42d000ULL
#define SPMI_CNFG_BYTES  0x4000u
#define SPMI_OBSRVR_PHYS 0x0c440000ULL
#define SPMI_CHNLS_PHYS  0x0c500000ULL

static PUCHAR map_io(ULONGLONG phys, SIZE_T bytes, BOOLEAN ro) {
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)phys;
    return (PUCHAR)MmMapIoSpaceEx(pa, bytes, (ro ? PAGE_READONLY : PAGE_READWRITE) | PAGE_NOCACHE);
}

NTSTATUS DpSpmiInit(DP_SPMI_CTX *ctx) {
    RtlZeroMemory(ctx, sizeof(*ctx));
    ctx->Core = map_io(SPMI_CORE_PHYS, SPMI_CORE_BYTES, TRUE);
    ctx->Cnfg = map_io(SPMI_CNFG_PHYS, SPMI_CNFG_BYTES, TRUE);
    if (!ctx->Core || !ctx->Cnfg) {
        DpSpmiUninit(ctx);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    ctx->Version = READ_REGISTER_ULONG((volatile ULONG *)(ctx->Core + 0u));
    ctx->Count = READ_REGISTER_ULONG((volatile ULONG *)(ctx->Core + 4u)) & 0x7ffu;
    if (ctx->Version < 0x70000000u || ctx->Version >= 0x80000000u || ctx->Count == 0u || ctx->Count > 1024u) {
        DpSpmiUninit(ctx);
        return STATUS_NOT_SUPPORTED;
    }
    return STATUS_SUCCESS;
}

VOID DpSpmiUninit(DP_SPMI_CTX *ctx) {
    if (ctx->Cnfg) { MmUnmapIoSpace(ctx->Cnfg, SPMI_CNFG_BYTES); ctx->Cnfg = NULL; }
    if (ctx->Core) { MmUnmapIoSpace(ctx->Core, SPMI_CORE_BYTES); ctx->Core = NULL; }
}

BOOLEAN DpSpmiFindPpid(DP_SPMI_CTX *ctx, dp_u32 ppid, dp_u32 *apid_out, dp_u32 *owner_out) {
    if (apid_out) *apid_out = MAXULONG;
    if (owner_out) *owner_out = MAXULONG;
    if (!ctx->Core || !ctx->Cnfg) return FALSE;
    dp_u32 best_apid = MAXULONG, best_owner = MAXULONG;
    for (dp_u32 i = 0; i < ctx->Count; i++) {
        dp_u32 map = READ_REGISTER_ULONG((volatile ULONG *)(ctx->Core + 0x2000u + 4u * i));
        if (!map) continue;
        if (((map >> 8) & 0xfffu) != ppid) continue;
        dp_u32 owner = READ_REGISTER_ULONG((volatile ULONG *)(ctx->Cnfg + 4u * i)) & 0x7u;
        if (best_apid == MAXULONG || owner == 0u) {
            best_apid = i;
            best_owner = owner;
            if (owner == 0u) break;
        }
    }
    if (best_apid == MAXULONG) return FALSE;
    if (apid_out) *apid_out = best_apid;
    if (owner_out) *owner_out = best_owner;
    return TRUE;
}

static NTSTATUS spmi_xfer(ULONGLONG base_phys, SIZE_T map_len, dp_u8 reg, dp_u8 *val, BOOLEAN write) {
    PUCHAR base = map_io(base_phys, map_len, FALSE);
    if (!base) return STATUS_INSUFFICIENT_RESOURCES;
    NTSTATUS status = STATUS_IO_TIMEOUT;
    for (ULONG attempt = 0; attempt < 3u; attempt++) {
        if (attempt > 0u) KeStallExecutionProcessor(30u);
        if (write) WRITE_REGISTER_ULONG((volatile ULONG *)(base + 0x10u), *val);
        WRITE_REGISTER_ULONG((volatile ULONG *)(base + 0x00u), (write ? 0u : 0x08000000u) | ((ULONG)reg << 4));
        KeMemoryBarrier();
        BOOLEAN retry = FALSE;
        for (ULONG i = 0; i < 1000u; i++) {
            ULONG st = READ_REGISTER_ULONG((volatile ULONG *)(base + 0x08u));
            if (st & 1u) {
                if (st & 0x0eu) {
                    retry = TRUE;
                    status = STATUS_IO_DEVICE_ERROR;
                    break;
                }
                if (!write) *val = (dp_u8)READ_REGISTER_ULONG((volatile ULONG *)(base + 0x18u));
                status = STATUS_SUCCESS;
                goto done;
            }
            KeStallExecutionProcessor(1u);
        }
        if (!retry) break;
    }
done:
    MmUnmapIoSpace(base, map_len);
    return status;
}

NTSTATUS DpSpmiReadReg(dp_u32 apid, dp_u8 reg, dp_u8 *val_out) {
    if (apid >= 1024u || !val_out) return STATUS_INVALID_PARAMETER;
    return spmi_xfer(SPMI_OBSRVR_PHYS + 0x20ULL * apid, 0x20u, reg, val_out, FALSE);
}

NTSTATUS DpSpmiWriteReg(dp_u32 apid, dp_u8 reg, dp_u8 val) {
    if (apid >= 1024u) return STATUS_INVALID_PARAMETER;
    return spmi_xfer(SPMI_CHNLS_PHYS + 0x1000ULL * apid, 0x1000u, reg, &val, TRUE);
}

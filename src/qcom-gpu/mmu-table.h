#pragma once
#define GPU_TABLE_BYTES 0x2100000u

static __forceinline ULONG GpuSelectTcrPure(ULONG enableHtwLlcc, ULONG idr0, ULONG enableCoherentHtw,
                                            ULONG va48Active, ULONG *outCohActive) {
    ULONG t0sz = va48Active ? 16u : 25u; /* 48-bit (4-level) vs 39-bit (3-level) */
    ULONG tcr = (enableHtwLlcc ? 0x00803400u : 0x00803000u) | t0sz;
    ULONG coh = 0u;
    if ((idr0 & (1u << 14)) && enableCoherentHtw != 0u) {
        if (enableCoherentHtw >= 2u) {
            tcr = 0x00802500u | t0sz; /* SH0=OSH, ORGN0=WBWA, IRGN0=WBWA */
            coh = 2u;
        } else {
            tcr = 0x00803500u | t0sz; /* SH0=ISH, ORGN0=WBWA, IRGN0=WBWA */
            coh = 1u;
        }
    }
    if (outCohActive) *outCohActive = coh;
    return tcr;
}

static __forceinline PULONGLONG EntryEx(GPU_VM *vm, ULONGLONG address, BOOLEAN create, BOOLEAN use48Bit) {
    PULONGLONG table = (PULONGLONG)vm->Tables.Cpu;
    for (ULONG shift = use48Bit ? 39u : 30u; shift > 12u; shift -= 9u) {
        PULONGLONG p = table + ((address >> shift) & 511u);
        if (!*p) {
            if (!create || vm->Used >= vm->Tables.Size / 4096u) return NULL;
            *p = (vm->Tables.Physical + ((ULONGLONG)vm->Used++ << 12)) | 3ULL;
        }
        ULONGLONG offset = (*p & 0xFFFFFFFFF000ULL) - vm->Tables.Physical;
        if (offset >= vm->Tables.Size) return NULL;
        table = (PULONGLONG)(vm->Tables.Cpu + offset);
    }
    return table + ((address >> 12) & 511u);
}

static __forceinline PULONGLONG Entry(GPU_VM *vm, ULONGLONG address, BOOLEAN create) {
    return EntryEx(vm, address, create, FALSE);
}

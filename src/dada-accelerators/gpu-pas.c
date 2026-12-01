/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * PAS 13 for the signed Xiaomi 15 gen80000_zap.mbn. The generated header
 * contains only the verified OEM metadata and shader. No caller supplies
 * addresses, firmware bytes, or SCM functions.
 */
#include "gpu-pas.h"
#include "stock-zap.h"
#include "../platform/lock.h"

#define ZAP_BASE 0x9b09a000ULL
#define ZAP_LENGTH 0x2000u
#define PAS_INIT 0x42000201u
#define PAS_MEM  0x42000202u
#define PAS_AUTH 0x42000205u
#define WQ_GET   0xc2002403u
#define WQ_RESUME 0x42002402u
#define WQ_ACK    0x42002401u
VOID GpuSmc(ULONGLONG *registers);
static volatile LONG State; /* 0 idle, 1 running, 2 authenticated, 3 requires reset */

static void SleepMs(ULONG ms)
{
    LARGE_INTEGER delay;
    delay.QuadPart = -10000LL * ms;
    KeDelayExecutionThread(KernelMode, FALSE, &delay);
}

static NTSTATUS Invoke(const ULONGLONG request[8], ULONGLONG reg[8], DADA_ZAP_RESULT *r)
{
    ULONGLONG id = request[0], cookie = 0;
    const ULONGLONG end = KeQueryInterruptTime() + 30000000;
    for (;;) {
        RtlCopyMemory(reg, request, 8 * sizeof(*reg));
        reg[0] = id;
        reg[6] = cookie;
        KeMemoryBarrier();
        GpuSmc(reg);
        r->Calls++;
        r->LastFunction = (ULONG)request[0];
        r->Scm = (LONG)reg[0];
        r->ServiceResult = reg[1];
        if ((LONG)reg[0] != 1) return STATUS_SUCCESS;
        r->Interrupted++;
        if (KeQueryInterruptTime() >= end) return STATUS_IO_TIMEOUT;
        if ((r->Interrupted & 31) == 0) SleepMs(1);
        id = reg[0];
        cookie = reg[6];
    }
}

static NTSTATUS Pas(ULONG fn, ULONG types, ULONGLONG a, ULONGLONG b, DADA_ZAP_RESULT *r)
{
    PLATFORM_LOCK_GUARD pilGuard = {0};
    NTSTATUS lockStatus = PlatformPilLockAcquire(&pilGuard);
    if (!NT_SUCCESS(lockStatus)) return lockStatus;

    const ULONGLONG original[8] = { fn, types, 13, a, b };
    ULONGLONG req[8], reg[8];
    NTSTATUS result = STATUS_DEVICE_BUSY;
    RtlCopyMemory(req, original, sizeof(req));
    for (ULONG step = 0; step < 16; step++) {
        NTSTATUS status = Invoke(req, reg, r);
        if (!NT_SUCCESS(status)) { r->Incomplete = TRUE; result = status; goto out; }
        if ((LONG)reg[0] == -12 && req[0] == fn) { SleepMs(30); continue; }
        if (reg[0] != 2 && reg[0] != 3) {
            result = reg[0] == 0 && reg[1] == 0 ? STATUS_SUCCESS : STATUS_DEVICE_HARDWARE_ERROR;
            goto out;
        }
        const ULONGLONG queue = reg[1], context = reg[2];
        BOOLEAN wake = reg[0] == 3;
        if (!wake) {
            r->Sleeps++;
            const ULONGLONG get[8] = { WQ_GET };
            const ULONGLONG end = KeQueryInterruptTime() + 30000000;
            BOOLEAN ready = FALSE;
            do {
                status = Invoke(get, reg, r);
                if (!NT_SUCCESS(status)) break;
                if (reg[0] == 0 && reg[1] == queue && (reg[2] == 1 || reg[2] == 2)) { ready=TRUE; break; }
                SleepMs(1);
            } while (KeQueryInterruptTime() < end);
            if (!ready) { r->Incomplete=TRUE; result = STATUS_IO_TIMEOUT; goto out; }
        }
        RtlZeroMemory(req, sizeof(req));
        req[0] = wake ? WQ_ACK : WQ_RESUME;
        req[1] = 1;
        req[2] = context;
    }
    r->Incomplete = req[0] != fn;
out:
    PlatformLockRelease(&pilGuard);
    return result;
}

static BOOLEAN ReservedCarveout(void)
{
    PPHYSICAL_MEMORY_RANGE ranges = MmGetPhysicalMemoryRanges();
    if (!ranges) return FALSE;
    BOOLEAN reserved = TRUE;
    for (ULONG i = 0; ranges[i].NumberOfBytes.QuadPart; i++) {
        ULONGLONG base = ranges[i].BaseAddress.QuadPart;
        if (base < ZAP_BASE + ZAP_LENGTH && base + ranges[i].NumberOfBytes.QuadPart > ZAP_BASE) {
            reserved = FALSE;
            break;
        }
    }
    ExFreePool(ranges);
    return reserved;
}

NTSTATUS DadaAuthenticateGpu(DADA_ZAP_RESULT *r, DADA_ZAP_TRACE trace, HANDLE file)
{
    RtlZeroMemory(r, sizeof(*r));
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_DEVICE_STATE;
    LONG previous = InterlockedCompareExchange(&State, 1, 0);
    if (previous) return previous == 2 ? STATUS_SUCCESS : STATUS_DEVICE_NOT_READY;
    r->Step = 1;
    NTSTATUS status = STATUS_DEVICE_CONFIGURATION_ERROR;
    PUCHAR meta = NULL;
    if (!NT_SUCCESS(status = trace(file, r, STATUS_PENDING))) goto done;
    if (!ReservedCarveout()) { status = STATUS_DEVICE_CONFIGURATION_ERROR; goto done; }
    PHYSICAL_ADDRESS low={0}, high, boundary={0};
    high.QuadPart=MAXULONG;
    meta=MmAllocateContiguousMemorySpecifyCache(PAGE_SIZE,low,high,boundary,MmNonCached);
    if (!meta) { status=STATUS_INSUFFICIENT_RESOURCES; goto done; }
    C_ASSERT(sizeof(DadaZapMetadata) <= PAGE_SIZE);
    C_ASSERT(sizeof(DadaZapShader) <= PAGE_SIZE);
    RtlZeroMemory(meta,PAGE_SIZE);
    RtlCopyMemory(meta,DadaZapMetadata,sizeof(DadaZapMetadata));
    KeMemoryBarrier();
    r->Step=2;
    if (!NT_SUCCESS(status = trace(file, r, STATUS_PENDING))) goto done;
    status=Pas(PAS_INIT,0x82,MmGetPhysicalAddress(meta).QuadPart,0,r);
    if (!NT_SUCCESS(status)) goto done;
    r->Step=3;
    if (!NT_SUCCESS(status = trace(file, r, STATUS_PENDING))) goto done;
    status=Pas(PAS_MEM,3,ZAP_BASE,PAGE_SIZE,r);
    if (!NT_SUCCESS(status)) goto done;
    r->Step=4;
    if (!NT_SUCCESS(status = trace(file, r, STATUS_PENDING))) goto done;
    PHYSICAL_ADDRESS target = { .QuadPart=ZAP_BASE };
    // The target is reserved firmware RAM. Linux adreno_gpu uses
    // MEMREMAP_WC here, as does the working Windows ADSP segment loader.
    PUCHAR mapped = MmMapIoSpaceEx(target, PAGE_SIZE, PAGE_READWRITE | PAGE_WRITECOMBINE);
    if (!mapped) { status = STATUS_INSUFFICIENT_RESOURCES; goto done; }
    r->Step = 41;
    status = trace(file, r, STATUS_PENDING);
    if (NT_SUCCESS(status)) {
        RtlCopyMemory(mapped, DadaZapShader, sizeof(DadaZapShader));
        KeMemoryBarrier();
        r->Step = 42;
        status = trace(file, r, STATUS_PENDING);
    }
    MmUnmapIoSpace(mapped, PAGE_SIZE);
    if (!NT_SUCCESS(status)) goto done;
    r->Step=5;
    if (!NT_SUCCESS(status = trace(file, r, STATUS_PENDING))) goto done;
    status=Pas(PAS_AUTH,1,0,0,r);
    if (NT_SUCCESS(status)) r->Step=6;
done:
    trace(file, r, status);
    // A suspended SCM request can still reference its arguments. The memory
    // is intentionally retained for this boot if its completion is unknown.
    if (meta && !r->Incomplete) MmFreeContiguousMemorySpecifyCache(meta,PAGE_SIZE,MmNonCached);
    InterlockedExchange(&State, NT_SUCCESS(status) ? 2 : r->Step >= 2 ? 3 : 0);
    return status;
}

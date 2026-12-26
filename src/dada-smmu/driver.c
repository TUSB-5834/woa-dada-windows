/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <ntddk.h>
#include <wdf.h>
#include "core.h"
#include "../platform/lock.h"

DRIVER_INITIALIZE DriverEntry;
DRIVER_INITIALIZE DadaSmmuEntry;
DRIVER_INITIALIZE FxDriverEntry;
void __security_init_cookie(void);

#define DADA_SMMU_STAGE1_MAX_SLOTS 4u

typedef struct {
    BOOLEAN InUse;
    BOOLEAN Enabled;
    uint32_t CbIndex;
    PVOID PtVa;
    uint64_t PtPa;
} DADA_SMMU_STAGE1_SLOT;

typedef struct {
    WDFDEVICE Device;
    WDFWAITLOCK Lock;
    PUCHAR Global;
    PUCHAR Context;
    BOOLEAN Ready;
    DADA_SMMU_SNAPSHOT Snap;
    DADA_SMMU_STAGE1_SLOT Stage1Slots[DADA_SMMU_STAGE1_MAX_SLOTS];
} DADA_SMMU_DEV, *PDADA_SMMU_DEV;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DADA_SMMU_DEV, DadaSmmuContext);

static EVT_WDF_DRIVER_DEVICE_ADD DadaSmmuAdd;
static EVT_WDF_DEVICE_PREPARE_HARDWARE DadaSmmuPrepare;
static EVT_WDF_DEVICE_RELEASE_HARDWARE DadaSmmuRelease;
static EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL DadaSmmuIoctl;

static uint32_t MmioRead(void *cookie, uint32_t offset) {
    PDADA_SMMU_DEV dev = (PDADA_SMMU_DEV)cookie;
    if ((offset & 3u) != 0u || offset >= DADA_SMMU_APERTURE_BYTES) {
        return UINT32_MAX;
    }
    if (offset < DADA_SMMU_GLOBAL_SIZE) {
        return READ_REGISTER_ULONG((PULONG)(dev->Global + offset));
    }
    return READ_REGISTER_ULONG((PULONG)(dev->Context + (offset - DADA_SMMU_GLOBAL_SIZE)));
}

static void MmioWrite(void *cookie, uint32_t offset, uint32_t value) {
    PDADA_SMMU_DEV dev = (PDADA_SMMU_DEV)cookie;
    if ((offset & 3u) != 0u || offset >= DADA_SMMU_APERTURE_BYTES) {
        return;
    }

    /* GR0: SMR (0x800..0x9FC) and S2CR (0xC00..0xDFC) only. */
    if ((offset >= 0x800u && offset < 0xA00u) || (offset >= 0xC00u && offset < 0xE00u)) {
        WRITE_REGISTER_ULONG((PULONG)(dev->Global + offset), value);
        KeMemoryBarrier();
        return;
    }

    /* Derive GR1 & Context Bank aperture from IDR1 so CB0..CB7 (and CBAR/CBA2R[0..7])
     * are strictly write-protected across every ARM SMMUv2 page size / NUMPAGENDXB layout. */
    uint32_t id1 = READ_REGISTER_ULONG((PULONG)(dev->Global + 0x24u));
    if (id1 == UINT32_MAX) {
        return;
    }
    uint32_t banks = id1 & 0xFFu;
    if (banks <= 8u) {
        return;
    }
    uint32_t max_bank = (banks > 128u) ? 128u : banks;
    uint32_t shift = (id1 & 0x80000000u) ? 16u : 12u;
    uint32_t pages = 1u << (((id1 >> 28) & 7u) + 1u);
    uint64_t gr1_base = 1ULL << shift;
    uint64_t cb_base = (uint64_t)pages << shift;

    uint64_t cbar_min  = gr1_base + 8ULL * 4ULL;
    uint64_t cbar_max  = gr1_base + (uint64_t)max_bank * 4ULL;
    uint64_t cba2r_min = gr1_base + 0x800ULL + 8ULL * 4ULL;
    uint64_t cba2r_max = gr1_base + 0x800ULL + (uint64_t)max_bank * 4ULL;

    uint64_t cb_min = cb_base + (8ULL << shift);
    uint64_t cb_max = cb_base + ((uint64_t)max_bank << shift);
    if (cb_max > DADA_SMMU_APERTURE_BYTES) {
        cb_max = DADA_SMMU_APERTURE_BYTES;
    }

    uint64_t off64 = (uint64_t)offset;
    BOOLEAN allowed =
        (off64 >= cbar_min && off64 < cbar_max) ||
        (off64 >= cba2r_min && off64 < cba2r_max) ||
        (off64 >= cb_min && off64 < cb_max);

    if (allowed && offset >= DADA_SMMU_GLOBAL_SIZE) {
        WRITE_REGISTER_ULONG((PULONG)(dev->Context + (offset - DADA_SMMU_GLOBAL_SIZE)), value);
        KeMemoryBarrier();
    }
}

static void MmioWrite64(void *cookie, uint32_t offset, uint64_t value) {
    PDADA_SMMU_DEV dev = (PDADA_SMMU_DEV)cookie;
    if ((offset & 7u) != 0u || offset < DADA_SMMU_GLOBAL_SIZE ||
        (uint64_t)offset + 8ULL > DADA_SMMU_APERTURE_BYTES) {
        return;
    }

    uint32_t id1 = READ_REGISTER_ULONG((PULONG)(dev->Global + 0x24u));
    if (id1 == UINT32_MAX) {
        return;
    }
    uint32_t banks = id1 & 0xFFu;
    if (banks <= 8u) {
        return;
    }
    uint32_t max_bank = (banks > 128u) ? 128u : banks;
    uint32_t shift = (id1 & 0x80000000u) ? 16u : 12u;
    uint32_t pages = 1u << (((id1 >> 28) & 7u) + 1u);
    uint64_t cb_base = (uint64_t)pages << shift;
    uint64_t cb_min = cb_base + (8ULL << shift);
    uint64_t cb_max = cb_base + ((uint64_t)max_bank << shift);
    if (cb_max > DADA_SMMU_APERTURE_BYTES) {
        cb_max = DADA_SMMU_APERTURE_BYTES;
    }

    uint64_t off64 = (uint64_t)offset;
    if (off64 >= cb_min && off64 + 8ULL <= cb_max) {
        WRITE_REGISTER_ULONG64((volatile ULONG64 *)(dev->Context + (offset - DADA_SMMU_GLOBAL_SIZE)), value);
        KeMemoryBarrier();
    }
}

static NTSTATUS RefreshSnapshotLocked(PDADA_SMMU_DEV dev) {
    if (!dev->Global || !dev->Context) {
        dev->Snap.ready = 0u;
        return STATUS_DEVICE_NOT_READY;
    }
    PLATFORM_LOCK_GUARD guard = { 0 };
    NTSTATUS status = PlatformLockAcquire(&guard, TRUE);
    if (!NT_SUCCESS(status)) {
        dev->Snap.last_error = (int32_t)status;
        return status;
    }
    __try {
        DssRead(&dev->Snap.smmu, dev, MmioRead, DADA_SMMU_APERTURE_BYTES);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        dev->Snap.smmu.dma_guard_reason = 2u;
        status = STATUS_IO_DEVICE_ERROR;
    }
    NTSTATUS released = PlatformLockRelease(&guard);
    if (NT_SUCCESS(status)) status = released;
    return status;
}

static NTSTATUS DadaSmmuPrepare(WDFDEVICE device, WDFCMRESLIST raw, WDFCMRESLIST translated) {
    UNREFERENCED_PARAMETER(raw);
    UNREFERENCED_PARAMETER(translated);
    PDADA_SMMU_DEV dev = DadaSmmuContext(device);

    WdfWaitLockAcquire(dev->Lock, NULL);
    RtlZeroMemory(&dev->Snap, sizeof(dev->Snap));
    dev->Snap.size = sizeof(dev->Snap);
    dev->Snap.version = DADA_SMMU_BROKER_VERSION;

    PHYSICAL_ADDRESS addr;
    addr.QuadPart = (LONGLONG)DADA_SMMU_PHYS_BASE;
    dev->Global = MmMapIoSpaceEx(addr, DADA_SMMU_GLOBAL_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    addr.QuadPart = (LONGLONG)(DADA_SMMU_PHYS_BASE + DADA_SMMU_GLOBAL_SIZE);
    dev->Context = MmMapIoSpaceEx(addr, DADA_SMMU_CONTEXT_SIZE, PAGE_READWRITE | PAGE_NOCACHE);

    if (!dev->Global || !dev->Context) {
        if (dev->Context) { MmUnmapIoSpace(dev->Context, DADA_SMMU_CONTEXT_SIZE); dev->Context = NULL; }
        if (dev->Global) { MmUnmapIoSpace(dev->Global, DADA_SMMU_GLOBAL_SIZE); dev->Global = NULL; }
        dev->Ready = FALSE;
        dev->Snap.ready = 0u;
        dev->Snap.hardware_status = (int32_t)STATUS_INSUFFICIENT_RESOURCES;
        WdfWaitLockRelease(dev->Lock);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    dev->Snap.mapped_aperture_bytes = DADA_SMMU_APERTURE_BYTES;
    NTSTATUS status = RefreshSnapshotLocked(dev);
    dev->Ready = NT_SUCCESS(status);
    dev->Snap.ready = dev->Ready ? 1u : 0u;
    dev->Snap.hardware_status = (int32_t)status;
    WdfWaitLockRelease(dev->Lock);
    return STATUS_SUCCESS;
}

static NTSTATUS DadaSmmuRelease(WDFDEVICE device, WDFCMRESLIST translated) {
    UNREFERENCED_PARAMETER(translated);
    PDADA_SMMU_DEV dev = DadaSmmuContext(device);

    WdfWaitLockAcquire(dev->Lock, NULL);
    dev->Ready = FALSE;
    dev->Snap.ready = 0u;

    /* Before freeing contiguous Stage-1 page tables, switch any active isolated Stage-1 CB
     * cleanly back to non-stalling bypass (M=0, TTBR0=0, TLBI) so hardware never walks freed RAM. */
    for (uint32_t i = 0u; i < DADA_SMMU_STAGE1_MAX_SLOTS; i++) {
        DADA_SMMU_STAGE1_SLOT *slot = &dev->Stage1Slots[i];
        if (slot->InUse && slot->Enabled && dev->Global && dev->Context) {
            PLATFORM_LOCK_GUARD guard = { 0 };
            if (NT_SUCCESS(PlatformLockAcquire(&guard, TRUE))) {
                DADA_SMMU_STAGE1_REQ off_req;
                DADA_SMMU_STAGE1_REPLY off_rep;
                RtlZeroMemory(&off_req, sizeof(off_req));
                off_req.Version = DADA_SMMU_BROKER_VERSION;
                off_req.CbIndex = slot->CbIndex;
                __try {
                    (VOID)DadaSmmuConfigureStage1(&off_rep, &off_req, NULL, 0ULL,
                                                  dev, MmioRead, MmioWrite, MmioWrite64,
                                                  DADA_SMMU_APERTURE_BYTES, NULL);
                } __except (EXCEPTION_EXECUTE_HANDLER) {
                }
                (VOID)PlatformLockRelease(&guard);
            }
        }
        if (slot->PtVa != NULL) {
            MmFreeContiguousMemorySpecifyCache(slot->PtVa, DADA_SMMU_STAGE1_PT_BYTES, MmNonCached);
        }
        RtlZeroMemory(slot, sizeof(*slot));
    }

    /* Do not tear down active client SMRs on broker release; live DMA masters remain safe. */
    if (dev->Context) { MmUnmapIoSpace(dev->Context, DADA_SMMU_CONTEXT_SIZE); dev->Context = NULL; }
    if (dev->Global) { MmUnmapIoSpace(dev->Global, DADA_SMMU_GLOBAL_SIZE); dev->Global = NULL; }
    WdfWaitLockRelease(dev->Lock);
    return STATUS_SUCCESS;
}

static NTSTATUS ExecuteMapLocked(
    PDADA_SMMU_DEV dev,
    uint32_t client_tag,
    uint32_t count,
    const uint32_t *ids,
    const uint32_t *masks,
    DADA_SMMU_MAP_REPLY *reply
) {
    dev->Snap.total_requests++;
    if (!dev->Ready || !dev->Global || !dev->Context) {
        dev->Snap.error_count++;
        dev->Snap.last_error = (int32_t)STATUS_DEVICE_NOT_READY;
        return STATUS_DEVICE_NOT_READY;
    }

    PLATFORM_LOCK_GUARD guard = { 0 };
    NTSTATUS status = PlatformLockAcquire(&guard, TRUE);
    if (!NT_SUCCESS(status)) {
        dev->Snap.error_count++;
        dev->Snap.last_error = (int32_t)status;
        return status;
    }

    int rc = DSB_IO_ERROR;
    uint32_t writes = 0u;
    __try {
        rc = DadaSmmuMapStreams(reply, count, ids, masks, dev, MmioRead, MmioWrite,
                                DADA_SMMU_APERTURE_BYTES, &writes);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        reply->route_reason = DSB_IO_ERROR;
        rc = DSB_IO_ERROR;
    }

    NTSTATUS released = PlatformLockRelease(&guard);
    dev->Snap.total_writes += writes;
    if (reply->snapshot.scanned_groups != 0u) {
        dev->Snap.smmu = reply->snapshot;
    }

    if (rc == DSB_OK) {
        DadaSmmuRecordAudit(dev->Snap.clients, &dev->Snap.active_clients,
                            client_tag, reply->count, reply->slots, reply->smrs);
        status = released;
    } else {
        status = STATUS_DEVICE_CONFIGURATION_ERROR;
        dev->Snap.error_count++;
        dev->Snap.last_error = (int32_t)status;
    }
    return status;
}

static NTSTATUS ExecuteIsolatedMapLocked(
    PDADA_SMMU_DEV dev,
    uint32_t client_tag,
    uint32_t count,
    const uint32_t *ids,
    const uint32_t *masks,
    uint32_t actlr,
    uint32_t sctlr,
    DADA_SMMU_MAP_REPLY *reply
) {
    dev->Snap.total_requests++;
    if (!dev->Ready || !dev->Global || !dev->Context) {
        dev->Snap.error_count++;
        dev->Snap.last_error = (int32_t)STATUS_DEVICE_NOT_READY;
        return STATUS_DEVICE_NOT_READY;
    }

    PLATFORM_LOCK_GUARD guard = { 0 };
    NTSTATUS status = PlatformLockAcquire(&guard, TRUE);
    if (!NT_SUCCESS(status)) {
        dev->Snap.error_count++;
        dev->Snap.last_error = (int32_t)status;
        return status;
    }

    int rc = DSB_IO_ERROR;
    uint32_t writes = 0u;
    __try {
        rc = DadaSmmuMapIsolatedStreams(reply, count, ids, masks, actlr, sctlr,
                                        dev, MmioRead, MmioWrite,
                                        DADA_SMMU_APERTURE_BYTES, &writes);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        reply->route_reason = DSB_IO_ERROR;
        rc = DSB_IO_ERROR;
    }

    NTSTATUS released = PlatformLockRelease(&guard);
    dev->Snap.total_writes += writes;
    if (reply->snapshot.scanned_groups != 0u) {
        dev->Snap.smmu = reply->snapshot;
    }

    if (rc == DSB_OK) {
        DadaSmmuRecordAudit(dev->Snap.clients, &dev->Snap.active_clients,
                            client_tag, reply->count, reply->slots, reply->smrs);
        status = released;
    } else {
        status = STATUS_DEVICE_CONFIGURATION_ERROR;
        dev->Snap.error_count++;
        dev->Snap.last_error = (int32_t)status;
    }
    return status;
}

static VOID HandleIsolatedMap(PDADA_SMMU_DEV dev, WDFREQUEST request, size_t in_len, size_t out_len) {
    if (WdfRequestGetRequestorMode(request) != KernelMode) {
        WdfRequestComplete(request, STATUS_ACCESS_DENIED);
        return;
    }
    if (in_len != sizeof(DADA_SMMU_ISOLATED_REQ) || out_len < sizeof(DADA_SMMU_MAP_REPLY)) {
        WdfRequestComplete(request, STATUS_INVALID_BUFFER_SIZE);
        return;
    }

    DADA_SMMU_ISOLATED_REQ *in_req = NULL;
    DADA_SMMU_MAP_REPLY *out_rep = NULL;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(request, sizeof(*in_req), (PVOID *)&in_req, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }
    if (in_req->size != sizeof(*in_req) || in_req->version != DADA_SMMU_BROKER_VERSION ||
        in_req->count == 0u || in_req->count > DADA_SMMU_MAX_REQ_STREAMS) {
        WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
        return;
    }
    status = WdfRequestRetrieveOutputBuffer(request, sizeof(*out_rep), (PVOID *)&out_rep, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }

    DADA_SMMU_ISOLATED_REQ req = *in_req;
    DADA_SMMU_MAP_REPLY rep;
    RtlZeroMemory(&rep, sizeof(rep));

    WdfWaitLockAcquire(dev->Lock, NULL);
    status = ExecuteIsolatedMapLocked(dev, req.client_tag, req.count, req.ids, req.masks,
                                      req.actlr, req.sctlr, &rep);
    WdfWaitLockRelease(dev->Lock);

    *out_rep = rep;
    WdfRequestCompleteWithInformation(request, status, sizeof(*out_rep));
}

static VOID HandleGenericMap(PDADA_SMMU_DEV dev, WDFREQUEST request, size_t in_len, size_t out_len) {
    if (WdfRequestGetRequestorMode(request) != KernelMode) {
        WdfRequestComplete(request, STATUS_ACCESS_DENIED);
        return;
    }
    if (in_len != sizeof(DADA_SMMU_MAP_REQ) || out_len < sizeof(DADA_SMMU_MAP_REPLY)) {
        WdfRequestComplete(request, STATUS_INVALID_BUFFER_SIZE);
        return;
    }

    DADA_SMMU_MAP_REQ *in_req = NULL;
    DADA_SMMU_MAP_REPLY *out_rep = NULL;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(request, sizeof(*in_req), (PVOID *)&in_req, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }
    if (in_req->size != sizeof(*in_req) || in_req->version != DADA_SMMU_BROKER_VERSION ||
        in_req->count == 0u || in_req->count > DADA_SMMU_MAX_REQ_STREAMS) {
        WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
        return;
    }
    status = WdfRequestRetrieveOutputBuffer(request, sizeof(*out_rep), (PVOID *)&out_rep, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }

    DADA_SMMU_MAP_REQ req = *in_req;
    DADA_SMMU_MAP_REPLY rep;
    RtlZeroMemory(&rep, sizeof(rep));

    WdfWaitLockAcquire(dev->Lock, NULL);
    status = ExecuteMapLocked(dev, req.client_tag, req.count, req.ids, req.masks, &rep);
    WdfWaitLockRelease(dev->Lock);

    *out_rep = rep;
    WdfRequestCompleteWithInformation(request, status, sizeof(*out_rep));
}

static VOID HandleLegacyWlan(PDADA_SMMU_DEV dev, WDFREQUEST request, size_t in_len, size_t out_len) {
    if (WdfRequestGetRequestorMode(request) != KernelMode) {
        WdfRequestComplete(request, STATUS_ACCESS_DENIED);
        return;
    }
    if (in_len != sizeof(DSB_REQUEST) || out_len < sizeof(DSB_REPLY)) {
        WdfRequestComplete(request, STATUS_INVALID_BUFFER_SIZE);
        return;
    }
    DSB_REQUEST *in_req = NULL;
    DSB_REPLY *out_rep = NULL;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(request, sizeof(*in_req), (PVOID *)&in_req, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }
    if (in_req->size != sizeof(*in_req) || in_req->version != DADA_SMMU_BROKER_VERSION) {
        WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
        return;
    }
    status = WdfRequestRetrieveOutputBuffer(request, sizeof(*out_rep), (PVOID *)&out_rep, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }

    static const uint32_t ids[1] = { 0x1400u };
    static const uint32_t masks[1] = { 0x0001u };
    DADA_SMMU_MAP_REPLY map;
    RtlZeroMemory(&map, sizeof(map));

    WdfWaitLockAcquire(dev->Lock, NULL);
    status = ExecuteMapLocked(dev, DADA_SMMU_TAG_WLAN, 1u, ids, masks, &map);
    WdfWaitLockRelease(dev->Lock);

    RtlZeroMemory(out_rep, sizeof(*out_rep));
    out_rep->size = sizeof(*out_rep);
    out_rep->version = DADA_SMMU_BROKER_VERSION;
    out_rep->snapshot = map.snapshot;
    out_rep->slot = map.slots[0];
    out_rep->smr = map.smrs[0];
    out_rep->s2cr = map.s2cr;
    out_rep->route_reason = map.route_reason;
    WdfRequestCompleteWithInformation(request, status, sizeof(*out_rep));
}

static VOID HandleLegacyPair(PDADA_SMMU_DEV dev, WDFREQUEST request, size_t in_len, size_t out_len, ULONG kind) {
    if (WdfRequestGetRequestorMode(request) != KernelMode) {
        WdfRequestComplete(request, STATUS_ACCESS_DENIED);
        return;
    }
    if (in_len != sizeof(DSB_REQUEST) || out_len < sizeof(DSB_FASTRPC_REPLY)) {
        WdfRequestComplete(request, STATUS_INVALID_BUFFER_SIZE);
        return;
    }
    DSB_REQUEST *in_req = NULL;
    DSB_FASTRPC_REPLY *out_rep = NULL;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(request, sizeof(*in_req), (PVOID *)&in_req, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }
    if (in_req->size != sizeof(*in_req) || in_req->version != DADA_SMMU_BROKER_VERSION) {
        WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
        return;
    }
    status = WdfRequestRetrieveOutputBuffer(request, sizeof(*out_rep), (PVOID *)&out_rep, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }

    uint32_t ids[2], masks[2], tag;
    if (kind == 0u) {
        ids[0] = 0x1003u; ids[1] = 0x1043u; masks[0] = 0x0080u; masks[1] = 0x0020u; tag = DADA_SMMU_TAG_FASTRPC;
    } else if (kind == 1u) {
        ids[0] = 0x1001u; ids[1] = 0x1041u; masks[0] = 0x0080u; masks[1] = 0x0020u; tag = DADA_SMMU_TAG_AUDIO;
    } else {
        ids[0] = 0x0436u; ids[1] = 0x0423u; masks[0] = 0x0000u; masks[1] = 0x0000u; tag = DADA_SMMU_TAG_IR;
    }

    DADA_SMMU_MAP_REPLY map;
    RtlZeroMemory(&map, sizeof(map));

    WdfWaitLockAcquire(dev->Lock, NULL);
    status = ExecuteMapLocked(dev, tag, 2u, ids, masks, &map);
    WdfWaitLockRelease(dev->Lock);

    RtlZeroMemory(out_rep, sizeof(*out_rep));
    out_rep->size = sizeof(*out_rep);
    out_rep->version = DADA_SMMU_BROKER_VERSION;
    out_rep->snapshot = map.snapshot;
    out_rep->slot[0] = map.slots[0];
    out_rep->slot[1] = map.slots[1];
    out_rep->smr[0] = map.smrs[0];
    out_rep->smr[1] = map.smrs[1];
    out_rep->s2cr = map.s2cr;
    out_rep->route_reason = map.route_reason;
    WdfRequestCompleteWithInformation(request, status, sizeof(*out_rep));
}

static DADA_SMMU_STAGE1_SLOT *FindOrAllocStage1SlotLocked(
    PDADA_SMMU_DEV dev,
    uint32_t cb_index,
    BOOLEAN allocate_if_missing
) {
    for (uint32_t i = 0u; i < DADA_SMMU_STAGE1_MAX_SLOTS; i++) {
        if (dev->Stage1Slots[i].InUse && dev->Stage1Slots[i].CbIndex == cb_index) {
            return &dev->Stage1Slots[i];
        }
    }
    if (!allocate_if_missing) return NULL;

    DADA_SMMU_STAGE1_SLOT *chosen = NULL;
    for (uint32_t i = 0u; i < DADA_SMMU_STAGE1_MAX_SLOTS; i++) {
        if (!dev->Stage1Slots[i].InUse) {
            chosen = &dev->Stage1Slots[i];
            break;
        }
    }
    if (!chosen) {
        for (uint32_t i = 0u; i < DADA_SMMU_STAGE1_MAX_SLOTS; i++) {
            if (!dev->Stage1Slots[i].Enabled) {
                chosen = &dev->Stage1Slots[i];
                break;
            }
        }
    }
    if (!chosen) return NULL;

    if (chosen->PtVa == NULL) {
        PHYSICAL_ADDRESS low, high, boundary;
        low.QuadPart = 0LL;
        high.QuadPart = 0xFFFFFFFFLL;
        boundary.QuadPart = 0LL;
        PVOID va = MmAllocateContiguousMemorySpecifyCache(DADA_SMMU_STAGE1_PT_BYTES,
                                                          low, high, boundary, MmNonCached);
        if (!va) return NULL;
        PHYSICAL_ADDRESS pa = MmGetPhysicalAddress(va);
        if (pa.QuadPart == 0LL || ((uint64_t)pa.QuadPart & 0xFFFULL) != 0ULL ||
            ((uint64_t)pa.QuadPart >> 48) != 0ULL) {
            MmFreeContiguousMemorySpecifyCache(va, DADA_SMMU_STAGE1_PT_BYTES, MmNonCached);
            return NULL;
        }
        RtlZeroMemory(va, DADA_SMMU_STAGE1_PT_BYTES);
        chosen->PtVa = va;
        chosen->PtPa = (uint64_t)pa.QuadPart;
    }

    chosen->InUse = TRUE;
    chosen->Enabled = FALSE;
    chosen->CbIndex = cb_index;
    return chosen;
}

static VOID HandleSetStage1(PDADA_SMMU_DEV dev, WDFREQUEST request, size_t in_len, size_t out_len) {
    if (WdfRequestGetRequestorMode(request) != KernelMode) {
        WdfRequestComplete(request, STATUS_ACCESS_DENIED);
        return;
    }
    if (in_len != sizeof(DADA_SMMU_STAGE1_REQ) || out_len < sizeof(DADA_SMMU_STAGE1_REPLY)) {
        WdfRequestComplete(request, STATUS_INVALID_BUFFER_SIZE);
        return;
    }

    DADA_SMMU_STAGE1_REQ *in_req = NULL;
    DADA_SMMU_STAGE1_REPLY *out_rep = NULL;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(request, sizeof(*in_req), (PVOID *)&in_req, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }
    if (in_req->Version != DADA_SMMU_BROKER_VERSION ||
        in_req->CbIndex < 8u ||
        in_req->RangeCount > DADA_SMMU_STAGE1_MAX_RANGES ||
        in_req->DefaultAttrIdx > DADA_SMMU_STAGE1_ATTR_NC ||
        (in_req->Flags & ~(DADA_SMMU_STAGE1_FLAG_ENABLE |
                           DADA_SMMU_STAGE1_FLAG_FULL_DDR_2G |
                           DADA_SMMU_STAGE1_FLAG_SINKHOLE)) != 0u) {
        WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
        return;
    }
    status = WdfRequestRetrieveOutputBuffer(request, sizeof(*out_rep), (PVOID *)&out_rep, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }

    DADA_SMMU_STAGE1_REQ req = *in_req;
    DADA_SMMU_STAGE1_REPLY rep;
    RtlZeroMemory(&rep, sizeof(rep));

    WdfWaitLockAcquire(dev->Lock, NULL);
    dev->Snap.total_requests++;
    if (!dev->Ready || !dev->Global || !dev->Context) {
        dev->Snap.error_count++;
        dev->Snap.last_error = (int32_t)STATUS_DEVICE_NOT_READY;
        status = STATUS_DEVICE_NOT_READY;
    } else {
        BOOLEAN enable = ((req.Flags & DADA_SMMU_STAGE1_FLAG_ENABLE) != 0u);
        DADA_SMMU_STAGE1_SLOT *slot = FindOrAllocStage1SlotLocked(dev, req.CbIndex, enable);
        if (enable && !slot) {
            dev->Snap.error_count++;
            dev->Snap.last_error = (int32_t)STATUS_INSUFFICIENT_RESOURCES;
            status = STATUS_INSUFFICIENT_RESOURCES;
        } else {
            PLATFORM_LOCK_GUARD guard = { 0 };
            status = PlatformLockAcquire(&guard, TRUE);
            if (!NT_SUCCESS(status)) {
                dev->Snap.error_count++;
                dev->Snap.last_error = (int32_t)status;
            } else {
                int rc = DSB_IO_ERROR;
                uint32_t writes = 0u;
                __try {
                    rc = DadaSmmuConfigureStage1(&rep, &req,
                                                 slot ? (uint64_t *)slot->PtVa : NULL,
                                                 slot ? slot->PtPa : 0ULL,
                                                 dev, MmioRead, MmioWrite, MmioWrite64,
                                                 DADA_SMMU_APERTURE_BYTES, &writes);
                } __except (EXCEPTION_EXECUTE_HANDLER) {
                    rc = DSB_IO_ERROR;
                }
                NTSTATUS released = PlatformLockRelease(&guard);
                dev->Snap.total_writes += writes;
                if (rc == DSB_OK) {
                    if (slot) slot->Enabled = enable;
                    status = released;
                } else {
                    status = (rc == DSB_BAD_CONFIG) ? STATUS_INVALID_PARAMETER : STATUS_DEVICE_CONFIGURATION_ERROR;
                    dev->Snap.error_count++;
                    dev->Snap.last_error = (int32_t)status;
                }
            }
        }
    }
    WdfWaitLockRelease(dev->Lock);

    *out_rep = rep;
    WdfRequestCompleteWithInformation(request, status, sizeof(*out_rep));
}

static VOID HandleQueryCbFault(PDADA_SMMU_DEV dev, WDFREQUEST request, size_t in_len, size_t out_len) {
    if (WdfRequestGetRequestorMode(request) != KernelMode) {
        WdfRequestComplete(request, STATUS_ACCESS_DENIED);
        return;
    }
    if (in_len != sizeof(DADA_SMMU_CB_FAULT_REQ) || out_len < sizeof(DADA_SMMU_CB_FAULT_REPLY)) {
        WdfRequestComplete(request, STATUS_INVALID_BUFFER_SIZE);
        return;
    }

    DADA_SMMU_CB_FAULT_REQ *in_req = NULL;
    DADA_SMMU_CB_FAULT_REPLY *out_rep = NULL;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(request, sizeof(*in_req), (PVOID *)&in_req, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }
    if (in_req->Version != DADA_SMMU_BROKER_VERSION ||
        in_req->CbIndex < 8u ||
        (in_req->Flags & ~DADA_SMMU_CB_FAULT_FLAG_CLEAR_FSR) != 0u) {
        WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
        return;
    }
    status = WdfRequestRetrieveOutputBuffer(request, sizeof(*out_rep), (PVOID *)&out_rep, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }

    DADA_SMMU_CB_FAULT_REQ req = *in_req;
    DADA_SMMU_CB_FAULT_REPLY rep;
    RtlZeroMemory(&rep, sizeof(rep));

    WdfWaitLockAcquire(dev->Lock, NULL);
    dev->Snap.total_requests++;
    if (!dev->Ready || !dev->Global || !dev->Context) {
        dev->Snap.error_count++;
        dev->Snap.last_error = (int32_t)STATUS_DEVICE_NOT_READY;
        status = STATUS_DEVICE_NOT_READY;
    } else {
        PLATFORM_LOCK_GUARD guard = { 0 };
        status = PlatformLockAcquire(&guard, TRUE);
        if (!NT_SUCCESS(status)) {
            dev->Snap.error_count++;
            dev->Snap.last_error = (int32_t)status;
        } else {
            int rc = DSB_IO_ERROR;
            uint32_t writes = 0u;
            __try {
                rc = DadaSmmuQueryCbFault(&rep, &req, dev, MmioRead, MmioWrite,
                                          DADA_SMMU_APERTURE_BYTES, &writes);
            } __except (EXCEPTION_EXECUTE_HANDLER) {
                rc = DSB_IO_ERROR;
            }
            NTSTATUS released = PlatformLockRelease(&guard);
            dev->Snap.total_writes += writes;
            if (rc == DSB_OK) {
                status = released;
            } else {
                status = (rc == DSB_BAD_CONFIG) ? STATUS_INVALID_PARAMETER : STATUS_DEVICE_CONFIGURATION_ERROR;
                dev->Snap.error_count++;
                dev->Snap.last_error = (int32_t)status;
            }
        }
    }
    WdfWaitLockRelease(dev->Lock);

    *out_rep = rep;
    WdfRequestCompleteWithInformation(request, status, sizeof(*out_rep));
}

static VOID DadaSmmuIoctl(
    WDFQUEUE queue,
    WDFREQUEST request,
    size_t out_len,
    size_t in_len,
    ULONG code
) {
    PDADA_SMMU_DEV dev = DadaSmmuContext(WdfIoQueueGetDevice(queue));

    if (WdfRequestGetRequestorMode(request) != KernelMode && !DadaSmmuIoctlAllowsUserMode(code)) {
        WdfRequestComplete(request, STATUS_ACCESS_DENIED);
        return;
    }

    if (code == DADA_SMMU_MAP_STREAMS_IOCTL) { HandleGenericMap(dev, request, in_len, out_len); return; }
    if (code == DADA_SMMU_MAP_ISOLATED_IOCTL) { HandleIsolatedMap(dev, request, in_len, out_len); return; }
    if (code == DADA_SMMU_SET_STAGE1_IOCTL) { HandleSetStage1(dev, request, in_len, out_len); return; }
    if (code == DADA_SMMU_QUERY_CB_FAULT_IOCTL) { HandleQueryCbFault(dev, request, in_len, out_len); return; }
    if (code == DADA_SMMU_WLAN_IOCTL) { HandleLegacyWlan(dev, request, in_len, out_len); return; }
    if (code == DADA_SMMU_FASTRPC_IOCTL) { HandleLegacyPair(dev, request, in_len, out_len, 0u); return; }
    if (code == DADA_SMMU_AUDIO_IOCTL) { HandleLegacyPair(dev, request, in_len, out_len, 1u); return; }
    if (code == DADA_SMMU_IR_IOCTL) { HandleLegacyPair(dev, request, in_len, out_len, 2u); return; }

    if (code == DADA_SMMU_SNAPSHOT_IOCTL) {
        if (out_len < sizeof(DADA_SMMU_SNAPSHOT)) {
            WdfRequestComplete(request, STATUS_BUFFER_TOO_SMALL);
            return;
        }
        DADA_SMMU_SNAPSHOT *out = NULL;
        NTSTATUS status = WdfRequestRetrieveOutputBuffer(request, sizeof(*out), (PVOID *)&out, NULL);
        if (NT_SUCCESS(status)) {
            WdfWaitLockAcquire(dev->Lock, NULL);
            (VOID)RefreshSnapshotLocked(dev);
            *out = dev->Snap;
            WdfWaitLockRelease(dev->Lock);
            WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, sizeof(*out));
            return;
        }
        WdfRequestComplete(request, status);
        return;
    }

    WdfRequestComplete(request, STATUS_INVALID_DEVICE_REQUEST);
}

static NTSTATUS DadaSmmuAdd(WDFDRIVER driver, PWDFDEVICE_INIT init) {
    UNREFERENCED_PARAMETER(driver);

    DECLARE_CONST_UNICODE_STRING(dev_name, DADA_SMMU_DEVICE_NT_PATH);
    DECLARE_CONST_UNICODE_STRING(dos_link, DADA_SMMU_DEVICE_DOS_PATH);
    DECLARE_CONST_UNICODE_STRING(sddl, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)");

    WdfDeviceInitSetCharacteristics(init, FILE_DEVICE_SECURE_OPEN, TRUE);
    NTSTATUS status = WdfDeviceInitAssignName(init, &dev_name);
    if (!NT_SUCCESS(status)) return status;
    status = WdfDeviceInitAssignSDDLString(init, &sddl);
    if (!NT_SUCCESS(status)) return status;
    WdfDeviceInitSetIoType(init, WdfDeviceIoBuffered);
    WdfDeviceInitSetExclusive(init, FALSE);

    WDF_PNPPOWER_EVENT_CALLBACKS pnp;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnp);
    pnp.EvtDevicePrepareHardware = DadaSmmuPrepare;
    pnp.EvtDeviceReleaseHardware = DadaSmmuRelease;
    WdfDeviceInitSetPnpPowerEventCallbacks(init, &pnp);

    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, DADA_SMMU_DEV);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    attrs.SynchronizationScope = WdfSynchronizationScopeNone;

    WDFDEVICE device = NULL;
    status = WdfDeviceCreate(&init, &attrs, &device);
    if (!NT_SUCCESS(status)) return status;

    PDADA_SMMU_DEV dev = DadaSmmuContext(device);
    RtlZeroMemory(dev, sizeof(*dev));
    dev->Device = device;

    WDF_OBJECT_ATTRIBUTES lock_attrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&lock_attrs);
    lock_attrs.ParentObject = device;
    status = WdfWaitLockCreate(&lock_attrs, &dev->Lock);
    if (!NT_SUCCESS(status)) return status;

    status = WdfDeviceCreateSymbolicLink(device, &dos_link);
    if (!NT_SUCCESS(status)) return status;

    WDF_IO_QUEUE_CONFIG qcfg;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qcfg, WdfIoQueueDispatchParallel);
    qcfg.PowerManaged = WdfFalse;
    qcfg.EvtIoDeviceControl = DadaSmmuIoctl;
    return WdfIoQueueCreate(device, &qcfg, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
}

__declspec(safebuffers) NTSTATUS DadaSmmuEntry(PDRIVER_OBJECT object, PUNICODE_STRING path) {
    __security_init_cookie();
    return FxDriverEntry(object, path);
}

NTSTATUS DriverEntry(PDRIVER_OBJECT object, PUNICODE_STRING path) {
    WDF_DRIVER_CONFIG config;
    WDF_DRIVER_CONFIG_INIT(&config, DadaSmmuAdd);
    return WdfDriverCreate(object, path, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}

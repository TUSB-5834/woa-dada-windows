#include "qcdx_adapter.h"
#include "qcdx_iris_vpu.h"

#define SHARED_BLOCK_PAGES 256u
#define UNMAPPED_PFN ((PFN_NUMBER)-1)

struct QCDX_SHARED_BLOCK {
    PFN_NUMBER Pfns[SHARED_BLOCK_PAGES];
    ULONG Used;
};

static __inline VOID QcdxFlushPageTableRange(QCDX_ADAPTER *a, PVOID table,
                                             ULONG startSlot, ULONG slotCount,
                                             BOOLEAN forceFlush) {
    if (!table || !slotCount || startSlot >= 512u) return;
    if (startSlot + slotCount > 512u) slotCount = 512u - startSlot;
#if defined(__clang__) && (defined(_M_ARM64) || defined(__aarch64__))
    if (!forceFlush && a && a->Hardware.CoherentHtwActive && a->SkipPtCacheFlush) {
        /* Hardware SMMU_IDR0.CTTW=1 + CB0_TCR IRGN0=01 (Coherent HTW): ensure PTE stores
         * are visible to Inner/Outer Shareable observers without per-line dc cvac. */
        __asm__ __volatile__("dsb ishst" ::: "memory");
        InterlockedIncrement(&a->SchedPtFlushSkipCnt);
        return;
    }
    ULONG lineBytes = (a && a->PtCacheLineBytes >= 16u && a->PtCacheLineBytes <= 256u)
                      ? a->PtCacheLineBytes : 64u;
    ULONG startOff = (startSlot * 8u) & ~(lineBytes - 1u);
    ULONG endOff = (startSlot + slotCount) * 8u;
    if (endOff > PAGE_SIZE) endOff = PAGE_SIZE;
    const char *base = (const char *)table;
    ULONG lines = 0u;
    for (ULONG off = startOff; off < endOff; off += lineBytes) {
        const char *line = base + off;
        __asm__ __volatile__("dc cvac, %0" :: "r"(line) : "memory");
        lines++;
    }
    __asm__ __volatile__("dsb sy" ::: "memory");
    if (a && lines) InterlockedExchangeAdd(&a->SchedPtFlushLinesCnt, (LONG)lines);
#else
    UNREFERENCED_PARAMETER(a);
    UNREFERENCED_PARAMETER(startSlot);
    UNREFERENCED_PARAMETER(slotCount);
    UNREFERENCED_PARAMETER(forceFlush);
    struct {
        MDL Header;
        PFN_NUMBER Page;
    } mapping = {0};
    MmInitializeMdl(&mapping.Header, table, PAGE_SIZE);
    mapping.Header.MdlFlags = MDL_PAGES_LOCKED | MDL_MAPPED_TO_SYSTEM_VA;
    mapping.Header.MappedSystemVa = table;
    mapping.Page = (PFN_NUMBER)(MmGetPhysicalAddress(table).QuadPart >> 12);
    KeFlushIoBuffers(&mapping.Header, FALSE, TRUE);
#endif
}

/* WDDM level 0 is the leaf; SMMU stage-1 uses 4K, 512-entry tables (39-bit 3-level or 48-bit 4-level VA). */
static __inline BOOLEAN QcdxGpuPte(const DXGK_PTE *p, ULONG level, ULONGLONG physical,
                                   BOOLEAN useLlcc, BOOLEAN contig64k, PULONGLONG out) {
    if (level > 3 || p->LargePage || p->PhysicalAdapterIndex ||
        p->PageTablePageSize != DXGK_PTE_PAGE_TABLE_PAGE_4KB) {
        return FALSE;
    }
    if (!p->Valid) {
        *out = 0;
        return TRUE;
    }
    if (!physical || (physical & 4095ULL) || (physical >> 44)) return FALSE;
    if (p->Zero) {
        if (level) {
            *out = physical | 3ULL;
        } else {
            /*
             * Match official qcdxkm8480.sys (0x140712454): map D3D12 Zero/NULL PTEs
             * to the dedicated dummy page with CacheCoherent + RW (clearing AP[2]=0x80)
             * so unmapped/tiled writes are absorbed without SMMU permission faults.
             */
            *out = physical | 0xE47ULL | (p->NoExecute ? 0x60000000000000ULL : 0ULL);
        }
        return TRUE;
    }
    if (level) {
        *out = physical | 3ULL |
               (p->ReadOnly ? 0x4000000000000000ULL : 0ULL) |
               (p->NoExecute ? 0x1800000000000000ULL : 0ULL);
    } else {
        /*
         * MAIR0: Attr0=0x44 (NC/NC), Attr1=0xFF (IWB/OWB), Attr2=0xF4 (Outer WB-RWA / Inner NC).
         * Non-coherent Segment 2 buffers use Attr2 (0xE4B) to hit the 5.5 MiB LLCC_GPU slice
         * without CPU L1/L2 snoop overhead, while Segment 1 DPU scanout stays on Attr0 (0xE43).
         */
        ULONGLONG attr = p->CacheCoherent ? 4ULL : (useLlcc ? 8ULL : 0ULL);
        *out = physical | 0xE43ULL | attr |
               (p->ReadOnly ? 0x80ULL : 0ULL) |
               (contig64k ? 0x0010000000000000ULL : 0ULL) |
               (p->NoExecute ? 0x60000000000000ULL : 0ULL);
    }
    return TRUE;
}

NTSTATUS QcdxResolveGpuAddress(QCDX_ADAPTER *a, ULONGLONG root, ULONGLONG address, PULONGLONG physical) {
    if (address >= QcdxUserVaEnd(a)) return STATUS_INVALID_ADDRESS;
    for (ULONG level = QcdxRootPtLevel(a);; level--) {
        if (!root || (root & 4095ULL) || (root >> 44)) return STATUS_INVALID_ADDRESS;
        ULONG index = (ULONG)((address >> (12 + 9 * level)) & 511);
        ULONGLONG entry = 0;
        if (a->Memory.Segment.Cpu && root >= a->Memory.Segment.Physical &&
            root - a->Memory.Segment.Physical <= a->Memory.Segment.Size - PAGE_SIZE) {
            volatile ULONGLONG *table = (PVOID)(a->Memory.Segment.Cpu + (SIZE_T)(root - a->Memory.Segment.Physical));
            entry = table[index];
        } else {
            MM_COPY_ADDRESS source;
            source.PhysicalAddress.QuadPart = (LONGLONG)(root + (ULONGLONG)index * 8ULL);
            SIZE_T copied = 0;
            NTSTATUS status = MmCopyMemory(&entry, source, 8, MM_COPY_MEMORY_PHYSICAL, &copied);
            if (!NT_SUCCESS(status) || copied != 8) return STATUS_INVALID_ADDRESS;
        }
        KeMemoryBarrier();
        if ((entry & 3ULL) != 3ULL) return STATUS_INVALID_ADDRESS;
        root = entry & 0xFFFFFFFF000ULL;
        if (!level) {
            *physical = root + (address & 4095ULL);
            return STATUS_SUCCESS;
        }
    }
}

static BOOLEAN SharedRange(const QCDX_SHARED_MEMORY *s, SIZE_T page, SIZE_T count) {
    return s->Blocks && count && page < s->PageCount && count <= s->PageCount - page;
}

static PFN_NUMBER SharedPfn(const QCDX_SHARED_MEMORY *s, SIZE_T page) {
    QCDX_SHARED_BLOCK *b = s->Blocks[page / SHARED_BLOCK_PAGES];
    return b ? b->Pfns[page % SHARED_BLOCK_PAGES] : UNMAPPED_PFN;
}

static VOID DropEmptyBlocks(QCDX_SHARED_MEMORY *s, SIZE_T page, SIZE_T count) {
    SIZE_T first = page / SHARED_BLOCK_PAGES;
    SIZE_T last = (page + count - 1) / SHARED_BLOCK_PAGES;
    for (SIZE_T i = first; i <= last; i++) {
        if (s->Blocks[i] && !s->Blocks[i]->Used) {
            ExFreePoolWithTag(s->Blocks[i], QCDX_TAG);
            s->Blocks[i] = NULL;
        }
    }
}

NTSTATUS QcdxSharedStart(QCDX_ADAPTER *a) {
    QCDX_SHARED_MEMORY *s = &a->Memory.Shared;
    if (s->Blocks) return STATUS_DEVICE_BUSY;

    PPHYSICAL_MEMORY_RANGE ranges = MmGetPhysicalMemoryRangesEx2(NULL, 0);
    if (!ranges) return STATUS_INSUFFICIENT_RESOURCES;
    ULONGLONG total = 0;
    NTSTATUS status = STATUS_SUCCESS;
    for (PPHYSICAL_MEMORY_RANGE r = ranges; r->NumberOfBytes.QuadPart; r++) {
        if (r->NumberOfBytes.QuadPart < 0 || (ULONGLONG)r->NumberOfBytes.QuadPart > ~0ULL - total) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        total += (ULONGLONG)r->NumberOfBytes.QuadPart;
    }
    ExFreePool(ranges);
    if (!NT_SUCCESS(status)) return status;

    a->SystemMemSizeMb = (ULONG)(total / (1024ULL * 1024ULL));
    ULONGLONG bytes = A830SharedBudget(total, a->Memory.Segment.Size ? a->Memory.Segment.Size : QCDX_SEGMENT_BYTES);
    if (!bytes) return STATUS_INSUFFICIENT_RESOURCES;

    SIZE_T pages = (SIZE_T)(bytes / PAGE_SIZE);
    SIZE_T blocks = (pages + SHARED_BLOCK_PAGES - 1) / SHARED_BLOCK_PAGES;
    QCDX_SHARED_BLOCK **directory = ExAllocatePool2(POOL_FLAG_NON_PAGED, blocks * sizeof(*directory), QCDX_TAG);
    if (!directory) return STATUS_INSUFFICIENT_RESOURCES;

    KeInitializeMutex(&s->Lock, 0);
    s->Bytes = bytes;
    s->PageCount = pages;
    s->BlockCount = blocks;
    s->Blocks = directory;
    return STATUS_SUCCESS;
}

VOID QcdxSharedStop(QCDX_ADAPTER *a) {
    QCDX_SHARED_MEMORY *s = &a->Memory.Shared;
    if (!s->Blocks) return;
    KeWaitForSingleObject(&s->Lock, Executive, KernelMode, FALSE, NULL);
    if (s->Blocks) {
        for (SIZE_T i = 0; i < s->BlockCount; i++) {
            if (s->Blocks[i]) ExFreePoolWithTag(s->Blocks[i], QCDX_TAG);
        }
        ExFreePoolWithTag(s->Blocks, QCDX_TAG);
        s->Blocks = NULL;
        s->Bytes = 0;
        s->PageCount = 0;
        s->BlockCount = 0;
    }
    KeReleaseMutex(&s->Lock, FALSE);
}

NTSTATUS QcdxSharedMap(QCDX_ADAPTER *a, SIZE_T page, SIZE_T count, PMDL source, ULONG offset) {
    QCDX_SHARED_MEMORY *s = &a->Memory.Shared;
    if (!source || !SharedRange(s, page, count)) return STATUS_INVALID_PARAMETER;
    SIZE_T sourcePages = ADDRESS_AND_SIZE_TO_SPAN_PAGES(MmGetMdlVirtualAddress(source), MmGetMdlByteCount(source));
    if (offset > sourcePages || count > sourcePages - offset) return STATUS_INVALID_PARAMETER;

    KeWaitForSingleObject(&s->Lock, Executive, KernelMode, FALSE, NULL);
    if (!SharedRange(s, page, count)) {
        KeReleaseMutex(&s->Lock, FALSE);
        return STATUS_INVALID_PARAMETER;
    }
    NTSTATUS status = STATUS_SUCCESS;
    const PFN_NUMBER *pfns = MmGetMdlPfnArray(source) + offset;
    for (SIZE_T i = 0; i < count; i++) {
        if (SharedPfn(s, page + i) != UNMAPPED_PFN) {
            status = STATUS_CONFLICTING_ADDRESSES;
            break;
        }
        if (pfns[i] == UNMAPPED_PFN) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
    }
    SIZE_T first = page / SHARED_BLOCK_PAGES;
    SIZE_T last = (page + count - 1) / SHARED_BLOCK_PAGES;
    for (SIZE_T i = first; NT_SUCCESS(status) && i <= last; i++) {
        if (!s->Blocks[i]) {
            QCDX_SHARED_BLOCK *b = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*b), QCDX_TAG);
            if (!b) {
                status = STATUS_INSUFFICIENT_RESOURCES;
                break;
            }
            RtlFillMemory(b->Pfns, sizeof(b->Pfns), 0xFF);
            s->Blocks[i] = b;
        }
    }
    if (NT_SUCCESS(status)) {
        for (SIZE_T i = 0; i < count; i++) {
            QCDX_SHARED_BLOCK *b = s->Blocks[(page + i) / SHARED_BLOCK_PAGES];
            b->Pfns[(page + i) % SHARED_BLOCK_PAGES] = pfns[i];
            b->Used++;
        }
    } else {
        DropEmptyBlocks(s, page, count);
    }
    KeReleaseMutex(&s->Lock, FALSE);
    return status;
}

NTSTATUS QcdxSharedUnmap(QCDX_ADAPTER *a, SIZE_T page, SIZE_T count) {
    QCDX_SHARED_MEMORY *s = &a->Memory.Shared;
    if (!SharedRange(s, page, count)) return STATUS_INVALID_PARAMETER;
    KeWaitForSingleObject(&s->Lock, Executive, KernelMode, FALSE, NULL);
    if (!SharedRange(s, page, count)) {
        KeReleaseMutex(&s->Lock, FALSE);
        return STATUS_INVALID_PARAMETER;
    }
    for (SIZE_T i = 0; i < count; i++) {
        QCDX_SHARED_BLOCK *b = s->Blocks[(page + i) / SHARED_BLOCK_PAGES];
        if (b && b->Pfns[(page + i) % SHARED_BLOCK_PAGES] != UNMAPPED_PFN) {
            b->Pfns[(page + i) % SHARED_BLOCK_PAGES] = UNMAPPED_PFN;
            b->Used--;
        }
    }
    DropEmptyBlocks(s, page, count);
    KeReleaseMutex(&s->Lock, FALSE);
    return STATUS_SUCCESS;
}

NTSTATUS QcdxPhysicalAddress(QCDX_ADAPTER *a, ULONG segment, ULONGLONG offset, PULONGLONG physical) {
    if (offset & 4095ULL) return STATUS_INVALID_PARAMETER;
    if (!segment) {
        *physical = offset;
        return STATUS_SUCCESS;
    }
    if (segment == 1) {
        if (!a->Memory.Segment.Mdl || offset >= a->Memory.Segment.Size) return STATUS_INVALID_PARAMETER;
        *physical = a->Memory.Segment.Physical + offset;
        return STATUS_SUCCESS;
    }
    QCDX_SHARED_MEMORY *s = &a->Memory.Shared;
    if (segment != 2 || !s->Blocks || offset >= s->Bytes) return STATUS_INVALID_PARAMETER;
    KeWaitForSingleObject(&s->Lock, Executive, KernelMode, FALSE, NULL);
    PFN_NUMBER pfn = (s->Blocks && offset < s->Bytes) ? SharedPfn(s, (SIZE_T)(offset >> 12)) : UNMAPPED_PFN;
    KeReleaseMutex(&s->Lock, FALSE);
    if (pfn == UNMAPPED_PFN) return STATUS_INVALID_ADDRESS;
    *physical = (ULONGLONG)pfn << 12;
    return STATUS_SUCCESS;
}

NTSTATUS QcdxMapSharedCpuEx(QCDX_ADAPTER *a, ULONGLONG address, SIZE_T bytes,
                            MEMORY_CACHING_TYPE cache, PVOID *map, PMDL *mapping) {
    *map = NULL;
    *mapping = NULL;
    QCDX_SHARED_MEMORY *s = &a->Memory.Shared;
    if (address >= QCDX_SHARED_ADDRESS) address -= QCDX_SHARED_ADDRESS;
    if (!s->Blocks || !bytes || bytes > QCDX_MAX_MDL_BYTES || address >= s->Bytes || bytes > s->Bytes - address) {
        return (bytes > QCDX_MAX_MDL_BYTES) ? STATUS_BUFFER_OVERFLOW : STATUS_INVALID_PARAMETER;
    }
    SIZE_T first = (SIZE_T)(address / PAGE_SIZE);
    ULONG offset = (ULONG)(address & (PAGE_SIZE - 1));
    SIZE_T count = (offset + bytes + PAGE_SIZE - 1) / PAGE_SIZE;
    PMDL mdl = IoAllocateMdl((PVOID)(ULONG_PTR)offset, (ULONG)bytes, FALSE, FALSE, NULL);
    if (!mdl) return STATUS_INSUFFICIENT_RESOURCES;

    KeWaitForSingleObject(&s->Lock, Executive, KernelMode, FALSE, NULL);
    NTSTATUS status = STATUS_DEVICE_NOT_READY;
    PPFN_NUMBER pfns = MmGetMdlPfnArray(mdl);
    PVOID cpu = NULL;
    if (!s->Blocks || address >= s->Bytes || bytes > s->Bytes - address) goto done;
    for (SIZE_T i = 0; i < count; i++) {
        pfns[i] = SharedPfn(s, first + i);
        if (pfns[i] == UNMAPPED_PFN) goto done;
    }
    mdl->MdlFlags |= MDL_PAGES_LOCKED;
    status = STATUS_INSUFFICIENT_RESOURCES;
    __try {
        cpu = MmMapLockedPagesSpecifyCache(mdl, KernelMode, cache, NULL, FALSE,
                                          NormalPagePriority | MdlMappingNoExecute);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        status = GetExceptionCode();
    }
    if (cpu) {
        *map = cpu;
        *mapping = mdl;
        status = STATUS_SUCCESS;
    }
done:
    KeReleaseMutex(&s->Lock, FALSE);
    if (!cpu) IoFreeMdl(mdl);
    return status;
}

NTSTATUS QcdxMapSharedCpu(QCDX_ADAPTER *a, ULONGLONG address, SIZE_T bytes, PVOID *map, PMDL *mapping) {
    return QcdxMapSharedCpuEx(a, address, bytes, MmCached, map, mapping);
}

static VOID QcdxZeroTablesStop(QCDX_ADAPTER *a) {
    a->Memory.ZeroL2Phys = 0;
    a->Memory.ZeroL1Phys = 0;
    a->Memory.ZeroL0Phys = 0;
    a->Memory.ZeroPagePhys = 0;
    GpuFree(&a->Memory.ZeroL2Table);
    GpuFree(&a->Memory.ZeroL1Table);
    GpuFree(&a->Memory.ZeroL0Table);
    GpuFree(&a->Memory.ZeroPage);
}

static NTSTATUS QcdxZeroTablesStart(QCDX_ADAPTER *a) {
    NTSTATUS status = GpuAllocateCached(&a->Memory.ZeroPage, PAGE_SIZE);
    if (NT_SUCCESS(status)) status = GpuAllocateCached(&a->Memory.ZeroL0Table, PAGE_SIZE);
    if (NT_SUCCESS(status)) status = GpuAllocateCached(&a->Memory.ZeroL1Table, PAGE_SIZE);
    if (NT_SUCCESS(status)) status = GpuAllocateCached(&a->Memory.ZeroL2Table, PAGE_SIZE);
    if (!NT_SUCCESS(status)) {
        QcdxZeroTablesStop(a);
        return status;
    }

    ULONGLONG zeroPhys = a->Memory.ZeroPage.Physical;
    ULONGLONG l0Phys = a->Memory.ZeroL0Table.Physical;
    ULONGLONG l1Phys = a->Memory.ZeroL1Table.Physical;
    ULONGLONG l2Phys = a->Memory.ZeroL2Table.Physical;
    if (!zeroPhys || !l0Phys || !l1Phys || !l2Phys ||
        ((zeroPhys | l0Phys | l1Phys | l2Phys) & 4095ULL) || ((zeroPhys | l0Phys | l1Phys | l2Phys) >> 44)) {
        QcdxZeroTablesStop(a);
        return STATUS_INVALID_ADDRESS;
    }

    QcdxFlushPageTableRange(a, a->Memory.ZeroPage.Cpu, 0u, 512u, TRUE);

    PULONGLONG l0 = (PULONGLONG)a->Memory.ZeroL0Table.Cpu;
    ULONGLONG leafPte = zeroPhys | 0x60000000000E47ULL;
    for (ULONG i = 0; i < 512u; i++) l0[i] = leafPte;
    KeMemoryBarrier();
    QcdxFlushPageTableRange(a, a->Memory.ZeroL0Table.Cpu, 0u, 512u, TRUE);

    PULONGLONG l1 = (PULONGLONG)a->Memory.ZeroL1Table.Cpu;
    ULONGLONG l0Desc = l0Phys | 3ULL;
    for (ULONG i = 0; i < 512u; i++) l1[i] = l0Desc;
    KeMemoryBarrier();
    QcdxFlushPageTableRange(a, a->Memory.ZeroL1Table.Cpu, 0u, 512u, TRUE);

    PULONGLONG l2 = (PULONGLONG)a->Memory.ZeroL2Table.Cpu;
    ULONGLONG l1Desc = l1Phys | 3ULL;
    for (ULONG i = 0; i < 512u; i++) l2[i] = l1Desc;
    KeMemoryBarrier();
    QcdxFlushPageTableRange(a, a->Memory.ZeroL2Table.Cpu, 0u, 512u, TRUE);

    a->Memory.ZeroPagePhys = zeroPhys;
    a->Memory.ZeroL0Phys = l0Phys;
    a->Memory.ZeroL1Phys = l1Phys;
    a->Memory.ZeroL2Phys = l2Phys;
    return STATUS_SUCCESS;
}

NTSTATUS QcdxMemoryStart(QCDX_ADAPTER *a) {
    GPU_BO *b = &a->Memory.Segment;
    PHYSICAL_ADDRESS low = {0}, high, skip = {0};
    static const ULONG trySizes[] = {
        QCDX_SEGMENT_BYTES,
        224u * 1024u * 1024u,
        208u * 1024u * 1024u,
        128u * 1024u * 1024u,
        96u * 1024u * 1024u,
        64u * 1024u * 1024u
    };
    b->Cpu = NULL;
    /*
     * Prefer < 4 GiB 32-bit physical contiguous memory first so SM8750 DPU12 SSPP
     * (32-bit SRC0_ADDR / SRC2_ADDR physical bypass) can scan out Segment 1 primaries
     * directly with zero CPU copy. Fall back to > 4 GiB (GOP scanout) only if needed.
     */
    high.QuadPart = 0xFFFFFFFFULL;
    for (ULONG s = 0; s < RTL_NUMBER_OF(trySizes); s++) {
        b->Size = trySizes[s];
        b->Cpu = MmAllocateContiguousMemorySpecifyCache(b->Size, low, high, skip, MmWriteCombined);
        if (b->Cpu) break;
    }
    if (!b->Cpu) {
        high.QuadPart = 0xFFFFFFFFFFFULL;
        for (ULONG s = 0; s < RTL_NUMBER_OF(trySizes); s++) {
            b->Size = trySizes[s];
            b->Cpu = MmAllocateContiguousMemorySpecifyCache(b->Size, low, high, skip, MmWriteCombined);
            if (b->Cpu) break;
        }
    }
    if (!b->Cpu) return STATUS_INSUFFICIENT_RESOURCES;
    b->Mdl = IoAllocateMdl(b->Cpu, b->Size, FALSE, FALSE, NULL);
    if (!b->Mdl) {
        MmFreeContiguousMemory(b->Cpu);
        RtlZeroMemory(b, sizeof(*b));
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    MmBuildMdlForNonPagedPool(b->Mdl);
    b->Contiguous = TRUE;
    b->Physical = MmGetPhysicalAddress(b->Cpu).QuadPart;
    RtlZeroMemory(b->Cpu, b->Size);

    NTSTATUS status = QcdxZeroTablesStart(a);
    if (NT_SUCCESS(status)) status = QcdxSharedStart(a);
    if (NT_SUCCESS(status)) status = GpuMap(&a->Hardware, 0, b, QCDX_SEGMENT_ADDRESS);
    if (NT_SUCCESS(status)) status = GpuAllocate(&a->Memory.Commands, A830_COMMAND_BYTES);
    if (NT_SUCCESS(status)) status = GpuMap(&a->Hardware, 0, &a->Memory.Commands, QCDX_COMMAND_ADDRESS);
    if (!NT_SUCCESS(status)) QcdxMemoryStop(a);
    return status;
}

VOID QcdxMemoryStop(QCDX_ADAPTER *a) {
    a->PagingRoot = 0;
    a->PagingProcess = NULL;
    QcdxSharedStop(a);
    GpuFree(&a->Memory.Commands);
    GpuFree(&a->Memory.Segment);
    QcdxZeroTablesStop(a);
}

static NTSTATUS QcdxMapSinglePhysPage(QCDX_ADAPTER *a, ULONGLONG physical, PULONGLONG *outCpu, PMDL *outMdl) {
    *outCpu = NULL;
    *outMdl = NULL;
    if (!physical || (physical & 4095ULL) || (physical >> 44)) return STATUS_INVALID_ADDRESS;
    if (a->Memory.Segment.Cpu && physical >= a->Memory.Segment.Physical &&
        physical - a->Memory.Segment.Physical <= a->Memory.Segment.Size - PAGE_SIZE) {
        *outCpu = (PVOID)(a->Memory.Segment.Cpu + (SIZE_T)(physical - a->Memory.Segment.Physical));
        return STATUS_SUCCESS;
    }
    PMDL mdl = IoAllocateMdl(NULL, PAGE_SIZE, FALSE, FALSE, NULL);
    if (!mdl) return STATUS_INSUFFICIENT_RESOURCES;
    *MmGetMdlPfnArray(mdl) = (PFN_NUMBER)(physical >> 12);
    mdl->MdlFlags |= MDL_PAGES_LOCKED;
    PULONGLONG cpu = NULL;
    __try {
        cpu = MmMapLockedPagesSpecifyCache(mdl, KernelMode, MmCached, NULL, FALSE,
                                           NormalPagePriority | MdlMappingNoExecute);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        IoFreeMdl(mdl);
        return GetExceptionCode();
    }
    if (!cpu) {
        IoFreeMdl(mdl);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    *outCpu = cpu;
    *outMdl = mdl;
    return STATUS_SUCCESS;
}

static VOID QcdxUnmapSinglePhysPage(PULONGLONG cpu, PMDL mdl) {
    if (mdl) {
        if (cpu) MmUnmapLockedPages(cpu, mdl);
        IoFreeMdl(mdl);
    }
}

/* Must hold a->Hardware.MappingLock. Returns kernel L1 table (whose indices 1..3 map 0x40000000..0xFFFFFFFF),
 * and in 48-bit 4-level mode also returns kernel L0[0] descriptor pointing to that kernel L1 table. */
static NTSTATUS QcdxGetKernelTablesLocked(QCDX_ADAPTER *a, ULONGLONG *outL0Entry, PULONGLONG *outL1Table) {
    if (outL0Entry) *outL0Entry = 0ULL;
    if (outL1Table) *outL1Table = NULL;
    PULONGLONG base = (PULONGLONG)a->Hardware.Vm[0].Tables.Cpu;
    if (!base) return STATUS_DEVICE_NOT_READY;
    if (!QcdxVa48Active(a)) {
        if (base[0]) return STATUS_DEVICE_CONFIGURATION_ERROR;
        if (outL1Table) *outL1Table = base;
        return STATUS_SUCCESS;
    }
    ULONGLONG l0e = base[0];
    if ((l0e & 3ULL) != 3ULL) return STATUS_DEVICE_NOT_READY;
    ULONGLONG off = (l0e & 0xFFFFFFFFF000ULL) - a->Hardware.Vm[0].Tables.Physical;
    if (off >= a->Hardware.Vm[0].Tables.Size) return STATUS_DEVICE_CONFIGURATION_ERROR;
    PULONGLONG l1 = (PULONGLONG)(a->Hardware.Vm[0].Tables.Cpu + off);
    if (l1[0]) return STATUS_DEVICE_CONFIGURATION_ERROR;
    if (outL0Entry) *outL0Entry = l0e;
    if (outL1Table) *outL1Table = l1;
    return STATUS_SUCCESS;
}

static NTSTATUS QcdxInjectKernelL1Locked(QCDX_ADAPTER *a, ULONGLONG userL1Phys, const ULONGLONG *kernelL1) {
    PULONGLONG userL1 = NULL;
    PMDL mdl = NULL;
    NTSTATUS status = QcdxMapSinglePhysPage(a, userL1Phys, &userL1, &mdl);
    if (!NT_SUCCESS(status)) return status;
    for (ULONG i = 1u; i < 4u; i++) userL1[i] = kernelL1[i];
    KeMemoryBarrier();
    QcdxFlushPageTableRange(a, userL1, 1u, 3u, FALSE);
    QcdxUnmapSinglePhysPage(userL1, mdl);
    return STATUS_SUCCESS;
}

NTSTATUS QcdxCopyKernelMappings(QCDX_ADAPTER *a, ULONGLONG physical) {
    if (!physical) return STATUS_DEVICE_NOT_READY;
    PULONGLONG root = NULL;
    PMDL mdl = NULL;
    NTSTATUS status = QcdxMapSinglePhysPage(a, physical, &root, &mdl);
    if (!NT_SUCCESS(status)) return status;

    KeWaitForSingleObject(&a->Hardware.MappingLock, Executive, KernelMode, FALSE, NULL);
    ULONGLONG kernelL0Entry = 0ULL;
    PULONGLONG kernelL1 = NULL;
    status = QcdxGetKernelTablesLocked(a, &kernelL0Entry, &kernelL1);
    /*
     * Indices 1..3 of L1 (0x40000000..0xFFFFFFFF) are exclusively reserved for the miniport
     * via DxgkCbReserveGpuVirtualAddressRange. Always refresh them so existing processes
     * seamlessly pick up new kernel page tables after TDR reset (GpuStop + GpuStart).
     */
    if (NT_SUCCESS(status)) {
        if (!QcdxVa48Active(a)) {
            for (ULONG i = 1u; i < 4u; i++) root[i] = kernelL1[i];
            KeMemoryBarrier();
            QcdxFlushPageTableRange(a, root, 1u, 3u, FALSE);
        } else {
            ULONGLONG e0 = root[0];
            ULONGLONG e0Phys = e0 & 0xFFFFFFFFF000ULL;
            if ((e0 & 3ULL) != 3ULL ||
                e0 == kernelL0Entry ||
                (a->Hardware.PrevKernelL0Entry && e0 == a->Hardware.PrevKernelL0Entry) ||
                (a->Memory.ZeroL2Phys && e0Phys == a->Memory.ZeroL2Phys)) {
                root[0] = kernelL0Entry;
                KeMemoryBarrier();
                QcdxFlushPageTableRange(a, root, 0u, 1u, FALSE);
            } else {
                status = QcdxInjectKernelL1Locked(a, e0Phys, kernelL1);
            }
        }
        if (NT_SUCCESS(status)) InterlockedExchange(&a->TlbDirtyNonFlushed, 1);
    }
    KeReleaseMutex(&a->Hardware.MappingLock, FALSE);

    QcdxUnmapSinglePhysPage(root, mdl);
    return status;
}

static __inline BOOLEAN QcdxInRange(uint32_t byteOff, uint32_t rangeOff, uint32_t rangeSize) {
    return byteOff >= rangeOff && (byteOff - rangeOff) < rangeSize;
}

static BOOLEAN QcdxValidateAllocationCrc(const uint8_t *raw, uint32_t privateDriverDataSize, uint32_t expectedCrc) {
    if (!expectedCrc) return TRUE;
    if (privateDriverDataSize < sizeof(qct_allocation_info_t) || (privateDriverDataSize & 3u)) {
        return FALSE;
    }
    uint32_t crc = QCT_ALLOC_CRC_SEED;
    for (uint32_t off = 0; off < privateDriverDataSize; off += sizeof(uint32_t)) {
        uint32_t w = 0;
        RtlCopyMemory(&w, raw + off, sizeof(w));
        for (uint32_t b = 0; b < sizeof(uint32_t); b++) {
            uint32_t byteOff = off + b;
            if (QcdxInRange(byteOff, (uint32_t)QCT_ALLOC_CRC_ZERO_OFF_0, (uint32_t)QCT_ALLOC_CRC_ZERO_SIZE_0) ||
                QcdxInRange(byteOff, (uint32_t)QCT_ALLOC_CRC_ZERO_OFF_1, (uint32_t)QCT_ALLOC_CRC_ZERO_SIZE_1) ||
                QcdxInRange(byteOff, (uint32_t)QCT_ALLOC_CRC_ZERO_OFF_2, (uint32_t)QCT_ALLOC_CRC_ZERO_SIZE_2) ||
                QcdxInRange(byteOff, (uint32_t)QCT_ALLOC_CRC_ZERO_OFF_3, (uint32_t)QCT_ALLOC_CRC_ZERO_SIZE_3)) {
                w &= ~(0xFFu << (b * 8u));
            }
        }
        crc = (QCT_ALLOC_CRC_POLY * (crc >> 31)) ^ (crc << 1) ^ w;
    }
    return crc == expectedCrc;
}

static ULONGLONG QcdxTrackVideoAllocation(QCDX_ADAPTER *a, QCDX_ALLOCATION *allocation) {
    if (!a || !allocation || !allocation->TotalAlignedSize ||
        allocation->TotalAlignedSize > (QCDX_VIDEO_VA_END - QCDX_VIDEO_VA_BASE)) {
        return 0ULL;
    }
    ULONGLONG span = (allocation->TotalAlignedSize + 0xFFFFULL) & ~0xFFFFULL;
    if (!span || span > (QCDX_VIDEO_VA_END - QCDX_VIDEO_VA_BASE)) {
        return 0ULL;
    }

    SIZE_T pageCount = (SIZE_T)(allocation->TotalAlignedSize / PAGE_SIZE);
    PPFN_NUMBER pfns = NULL;
    if (pageCount > 0 && pageCount <= (768u * 1024u)) {
        pfns = ExAllocatePool2(POOL_FLAG_NON_PAGED, pageCount * sizeof(PFN_NUMBER), QCDX_TAG);
    }

    KIRQL oldIrql;
    KeAcquireSpinLock(&a->VideoAllocLock, &oldIrql);
    ULONGLONG startCand = a->NextVideoVa;
    if (startCand < QCDX_VIDEO_VA_BASE || startCand >= QCDX_VIDEO_VA_END) {
        startCand = QCDX_VIDEO_VA_BASE;
    }
    ULONGLONG cand = startCand;
    ULONGLONG chosen = 0ULL;
    for (ULONG attempt = 0; attempt < 512u; attempt++) {
        if (cand + span > QCDX_VIDEO_VA_END || cand + span < cand) {
            cand = QCDX_VIDEO_VA_BASE;
        }
        if ((cand & 0xFFFFFFFFULL) == 0ULL) {
            cand += 0x10000ULL;
        }
        BOOLEAN overlap = FALSE;
        for (PLIST_ENTRY e = a->VideoAllocList.Flink; e != &a->VideoAllocList; e = e->Flink) {
            QCDX_ALLOCATION *other = CONTAINING_RECORD(e, QCDX_ALLOCATION, VideoAllocEntry);
            ULONGLONG oSpan = (other->TotalAlignedSize + 0xFFFFULL) & ~0xFFFFULL;
            if (cand < other->VideoVa + oSpan && cand + span > other->VideoVa) {
                overlap = TRUE;
                cand = (other->VideoVa + oSpan + 0xFFFFULL) & ~0xFFFFULL;
                break;
            }
        }
        if (!overlap) {
            chosen = cand;
            a->NextVideoVa = (cand + span < QCDX_VIDEO_VA_END) ? (cand + span) : QCDX_VIDEO_VA_BASE;
            allocation->VideoVa = chosen;
            allocation->VideoPfns = pfns;
            allocation->VideoPageCount = pfns ? pageCount : 0;
            InsertTailList(&a->VideoAllocList, &allocation->VideoAllocEntry);
            allocation->VideoTracked = TRUE;
            pfns = NULL;
            break;
        }
    }
    KeReleaseSpinLock(&a->VideoAllocLock, oldIrql);
    if (pfns) ExFreePoolWithTag(pfns, QCDX_TAG);
    return chosen;
}

static VOID QcdxUntrackVideoAllocation(QCDX_ADAPTER *a, QCDX_ALLOCATION *allocation) {
    if (!a || !allocation || !allocation->VideoTracked) return;
    PPFN_NUMBER pfns = NULL;
    KIRQL oldIrql;
    KeAcquireSpinLock(&a->VideoAllocLock, &oldIrql);
    if (allocation->VideoTracked) {
        RemoveEntryList(&allocation->VideoAllocEntry);
        allocation->VideoTracked = FALSE;
        allocation->VideoVa = 0ULL;
        pfns = allocation->VideoPfns;
        allocation->VideoPfns = NULL;
        allocation->VideoPageCount = 0;
    }
    KeReleaseSpinLock(&a->VideoAllocLock, oldIrql);
    if (pfns) ExFreePoolWithTag(pfns, QCDX_TAG);
}

static BOOLEAN QcdxIsTrackedVideoAllocLocked(QCDX_ADAPTER *a, PVOID hAlloc) {
    if (!a || !hAlloc) return FALSE;
    for (PLIST_ENTRY e = a->VideoAllocList.Flink; e != &a->VideoAllocList; e = e->Flink) {
        QCDX_ALLOCATION *alloc = CONTAINING_RECORD(e, QCDX_ALLOCATION, VideoAllocEntry);
        if ((PVOID)alloc == hAlloc) return TRUE;
    }
    return FALSE;
}

static PVOID SegmentCpu(QCDX_ADAPTER *a, ULONGLONG offset, SIZE_T bytes);

NTSTATUS QcdxMapVideoVaCpu(QCDX_ADAPTER *a, ULONGLONG root, ULONGLONG videoVa, SIZE_T bytes, PVOID *map, PMDL *mapping) {
    *map = NULL;
    *mapping = NULL;
    if (!a || !bytes || videoVa < QCDX_VIDEO_VA_BASE || videoVa >= QCDX_VIDEO_VA_END) {
        return STATUS_INVALID_PARAMETER;
    }

    /* Windows ARM64 IoAllocateMdl truncates Mdl->Size to signed 16-bit above ~16 MiB
     * (and wraps completely above 31.97 MiB). Enforce <= 15 MiB per MDL here; callers
     * transferring larger surfaces (e.g. 48-95 MiB 8K frames) use QcdxCopyVideoVaChunked. */
    if (bytes > (15u * 1024u * 1024u)) {
        return STATUS_BUFFER_OVERFLOW;
    }

    D3DGPU_PHYSICAL_ADDRESS resident;
    RtlZeroMemory(&resident, sizeof(resident));
    ULONGLONG offInAlloc = 0ULL;
    ULONGLONG mappedGpuVa = 0ULL;
    ULONGLONG mappedRoot = 0ULL;
    BOOLEAN found = FALSE;
    ULONG pageOff = (ULONG)(videoVa & (PAGE_SIZE - 1));
    SIZE_T pageCount = (pageOff + bytes + PAGE_SIZE - 1) / PAGE_SIZE;
    PMDL pfnMdl = NULL;
    BOOLEAN pfnsReady = FALSE;

    if (pageCount > 0 && bytes <= GPU_MAX_BUFFER_SIZE) {
        pfnMdl = IoAllocateMdl((PVOID)(ULONG_PTR)pageOff, (ULONG)bytes, FALSE, FALSE, NULL);
    }

    KIRQL oldIrql;
    KeAcquireSpinLock(&a->VideoAllocLock, &oldIrql);
    for (PLIST_ENTRY e = a->VideoAllocList.Flink; e != &a->VideoAllocList; e = e->Flink) {
        QCDX_ALLOCATION *alloc = CONTAINING_RECORD(e, QCDX_ALLOCATION, VideoAllocEntry);
        if (videoVa >= alloc->VideoVa && videoVa < alloc->VideoVa + alloc->TotalAlignedSize) {
            offInAlloc = videoVa - alloc->VideoVa;
            if (bytes <= alloc->TotalAlignedSize - offInAlloc) {
                resident = alloc->Resident;
                mappedGpuVa = alloc->MappedGpuVa;
                mappedRoot = alloc->MappedRoot;
                found = TRUE;
                SIZE_T firstPg = (SIZE_T)(offInAlloc / PAGE_SIZE);
                if (pfnMdl && alloc->VideoPfns && firstPg + pageCount <= alloc->VideoPageCount) {
                    PPFN_NUMBER dstPfns = MmGetMdlPfnArray(pfnMdl);
                    BOOLEAN allValid = TRUE;
                    for (SIZE_T k = 0; k < pageCount; k++) {
                        PFN_NUMBER pfn = alloc->VideoPfns[firstPg + k];
                        if (!pfn) {
                            allValid = FALSE;
                            break;
                        }
                        dstPfns[k] = pfn;
                    }
                    pfnsReady = allValid;
                }
            }
            break;
        }
    }
    KeReleaseSpinLock(&a->VideoAllocLock, oldIrql);

    if (!found) {
        if (pfnMdl) IoFreeMdl(pfnMdl);
        QcdxTraceRecord(a, 0xF5u, (ULONG)videoVa, (ULONG)bytes, 0xDEAD0001u, STATUS_NOT_FOUND);
        return STATUS_NOT_FOUND;
    }

    if (resident.SegmentId == 2u) {
        NTSTATUS segSt = QcdxMapSharedCpuEx(a, resident.SegmentOffset + offInAlloc, bytes, MmWriteCombined, map, mapping);
        if (NT_SUCCESS(segSt)) {
            if (pfnMdl) IoFreeMdl(pfnMdl);
            return STATUS_SUCCESS;
        }
        /* Fall through to VideoPfns / mappedGpuVa if Aperture Segment 2 slot was unmapped */
    }
    if (resident.SegmentId == 1u) {
        if (pfnMdl) IoFreeMdl(pfnMdl);
        PVOID segCpu = SegmentCpu(a, resident.SegmentOffset + offInAlloc, bytes);
        if (!segCpu) return STATUS_INVALID_ADDRESS;
        *map = segCpu;
        *mapping = NULL;
        return STATUS_SUCCESS;
    }
    if (pfnsReady && pfnMdl) {
        pfnMdl->MdlFlags |= MDL_PAGES_LOCKED;
        PVOID cpu = NULL;
        NTSTATUS mapSt = STATUS_INSUFFICIENT_RESOURCES;
        /* NEVER map user D3D11 textures (VideoPfns) as MmCached: dxgmms2 maps them
         * MmWriteCombined; conflicting cache attributes on ARM64 cause BSOD/corruption. */
        __try {
            cpu = MmMapLockedPagesSpecifyCache(pfnMdl, KernelMode, MmWriteCombined, NULL, FALSE,
                                               NormalPagePriority | MdlMappingNoExecute);
            if (cpu) mapSt = STATUS_SUCCESS;
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            mapSt = GetExceptionCode();
        }
        if (NT_SUCCESS(mapSt) && cpu) {
            *map = cpu;
            *mapping = pfnMdl;
            return STATUS_SUCCESS;
        }
        IoFreeMdl(pfnMdl);
        return mapSt;
    }
    if (pfnMdl) IoFreeMdl(pfnMdl);

    if (mappedGpuVa != 0ULL) {
        ULONGLONG useRoot = mappedRoot ? mappedRoot : root;
        if (useRoot) {
            return QcdxMapUserGpuVaForVideo(a, useRoot, mappedGpuVa + offInAlloc, bytes, map, mapping, NULL);
        }
    }
    QcdxTraceRecord(a, 0xF5u, (ULONG)videoVa,
                    ((resident.SegmentId & 0xFFu) << 24) | ((pfnsReady ? 1u : 0u) << 16) | (mappedGpuVa ? 1u : 0u),
                    (ULONG)bytes, STATUS_DEVICE_NOT_READY);
    return STATUS_DEVICE_NOT_READY;
}

BOOLEAN QcdxQueryVideoAllocLayout(QCDX_ADAPTER *a, ULONGLONG videoVa,
                                  BOOLEAN *outIsUbwc, ULONG *outPitch,
                                  ULONG *outYScanlines, ULONG *outAllocBytes,
                                  ULONG *outDbg0, ULONG *outDbg1) {
    if (!a || videoVa < QCDX_VIDEO_VA_BASE || videoVa >= QCDX_VIDEO_VA_END) {
        return FALSE;
    }
    BOOLEAN found = FALSE;
    BOOLEAN isUbwc = FALSE;
    ULONG pitch = 0u, yScan = 0u, allocBytes = 0u, dbg0 = 0u, dbg1 = 0u;

    KIRQL oldIrql;
    KeAcquireSpinLock(&a->VideoAllocLock, &oldIrql);
    for (PLIST_ENTRY e = a->VideoAllocList.Flink; e != &a->VideoAllocList; e = e->Flink) {
        QCDX_ALLOCATION *alloc = CONTAINING_RECORD(e, QCDX_ALLOCATION, VideoAllocEntry);
        if (videoVa >= alloc->VideoVa && videoVa < alloc->VideoVa + alloc->TotalAlignedSize) {
            const qct_subresource_info_t *sr = &alloc->Info.subresources[0];
            ULONGLONG rem = alloc->TotalAlignedSize - (videoVa - alloc->VideoVa);
            ULONG w = alloc->Info.primaryWidth ? alloc->Info.primaryWidth : sr->width;
            ULONG h = alloc->Info.primaryHeight ? alloc->Info.primaryHeight : sr->height;

            /* Bound single-frame size for Texture2DArray (ArraySize > 1, e.g. 16..24 DPB slices)
             * so StagingOut allocates ONE slice (2-8 MiB) instead of the whole 60 MiB array! */
            ULONGLONG sliceLim = rem;
            if (alloc->Info.arraySize > 1u) {
                ULONGLONG oneSlice = 0ULL;
                if (sr->slicePitchBytes >= PAGE_SIZE && sr->slicePitchBytes <= alloc->TotalAlignedSize) {
                    oneSlice = ((ULONGLONG)sr->slicePitchBytes + PAGE_SIZE - 1ULL) & ~(ULONGLONG)(PAGE_SIZE - 1ULL);
                } else {
                    oneSlice = ((alloc->TotalAlignedSize / (ULONGLONG)alloc->Info.arraySize) + PAGE_SIZE - 1ULL) &
                               ~(ULONGLONG)(PAGE_SIZE - 1ULL);
                }
                if (oneSlice >= PAGE_SIZE && oneSlice < sliceLim) {
                    sliceLim = oneSlice;
                }
            }
            allocBytes = (sliceLim <= MAXULONG) ? (ULONG)sliceLim : MAXULONG;

            BOOLEAN isP010Fmt = (alloc->Info.format == 0x68u) ||
                                (alloc->Info.format == 0x30313050u);
            isUbwc = !isP010Fmt &&
                     ((sr->ubwcFlagPitch != 0u && sr->planarOffset1 != 0u) ||
                      (sr->planarFlagPitch1 != 0u) ||
                      ((alloc->Info.tileUbwcFlags & 2u) != 0u));
            if (isP010Fmt) {
                /* Per vpufix16 Patch 15 & 21b: Windows D3D11 DXGI_FORMAT_P010 decode
                 * targets are ALWAYS Linear P010 (2 bytes/pixel), never TP10 UBWC.
                 * Note: Adreno subresources[0].pitchBytes may carry the ENTIRE Y+UV
                 * slice byte size (e.g. 0x17E8000 = 7680 * 3264 for 4K P010) while
                 * ubwcFlagPitch carries actual row stride in bytes. Never treat a
                 * ~1.5x*h Y+UV total size as Y-plane scanlines (would push UV past
                 * the allocation end and leave chroma all-zero / green!). */
                if (w >= 64u && sr->pitchBytes > w * 8u &&
                    sr->ubwcFlagPitch >= w * 2u && sr->ubwcFlagPitch <= w * 8u) {
                    pitch = sr->ubwcFlagPitch;
                    if (sr->alignedHeight >= h && sr->alignedHeight <= h + 128u) {
                        yScan = sr->alignedHeight;
                    } else {
                        ULONG candScan = sr->pitchBytes / pitch;
                        yScan = (candScan >= h && candScan <= h + 128u) ? candScan : 0u;
                    }
                } else {
                    pitch = sr->pitchBytes;
                    yScan = (sr->alignedHeight >= h && sr->alignedHeight <= h + 128u) ? sr->alignedHeight : 0u;
                }
            } else if (isUbwc && sr->ubwcFlagPitch != 0u) {
                /* For Adreno UBWC NV12 subresources[0]:
                 *   ubwcFlagPitch (+0x108) = Y plane stride in bytes (e.g. 128, 1920)
                 *   pitchBytes    (+0x0FC) = Y plane data size in bytes when <= sliceLim
                 *   planarOffset1 (+0x110) = Y UBWC metadata buffer size (e.g. 0x1000) */
                pitch = sr->ubwcFlagPitch;
                ULONG candScan = (sr->pitchBytes >= pitch && sr->pitchBytes <= allocBytes)
                                 ? (sr->pitchBytes / pitch) : 0u;
                if (candScan >= h && candScan <= (h + 128u) * 2u) {
                    yScan = candScan;
                } else {
                    yScan = (sr->alignedHeight >= h && sr->alignedHeight <= (h + 128u) * 2u)
                            ? sr->alignedHeight : 0u;
                }
            } else {
                if (w >= 64u && sr->pitchBytes > w * 4u &&
                    sr->ubwcFlagPitch >= w && sr->ubwcFlagPitch <= w * 4u) {
                    pitch = sr->ubwcFlagPitch;
                    if (sr->alignedHeight >= h && sr->alignedHeight <= h + 128u) {
                        yScan = sr->alignedHeight;
                    } else {
                        ULONG candScan = sr->pitchBytes / pitch;
                        yScan = (candScan >= h && candScan <= h + 128u) ? candScan : 0u;
                    }
                } else {
                    pitch = sr->pitchBytes;
                    yScan = sr->alignedHeight;
                }
                /* Only infer UBWC from oversized slice when bpp==1 (8-bit NV12) and
                 * pitch is NOT already 2x width (which indicates 10-bit P010). */
                BOOLEAN looks10Bit = (alloc->Info.bpp >= 2u && alloc->Info.bpp != 8u) ||
                                     (w >= 64u && pitch >= w * 2u);
                if (!looks10Bit) {
                    ULONGLONG effPitch = pitch ? (ULONGLONG)pitch : (((ULONGLONG)w + 127ULL) & ~127ULL);
                    ULONGLONG effScan  = yScan ? (ULONGLONG)yScan : (((ULONGLONG)h + 31ULL) & ~31ULL);
                    ULONGLONG linSz    = (effPitch * effScan * 3ULL) / 2ULL;
                    if (linSz > 0ULL && sliceLim >= linSz + 0x2000ULL) {
                        isUbwc = TRUE;
                    }
                }
            }
            dbg0 = ((pitch & 0xFFFFu) << 16) | (yScan & 0xFFFFu);
            dbg1 = ((sr->planarOffset1 & 0xFFFFu) << 16) | (alloc->Info.arraySize & 0xFFFFu);
            found = TRUE;
            break;
        }
    }
    KeReleaseSpinLock(&a->VideoAllocLock, oldIrql);

    if (!found) return FALSE;
    if (outIsUbwc) *outIsUbwc = isUbwc;
    if (outPitch) *outPitch = pitch;
    if (outYScanlines) *outYScanlines = yScan;
    if (outAllocBytes) *outAllocBytes = allocBytes;
    if (outDbg0) *outDbg0 = dbg0;
    if (outDbg1) *outDbg1 = dbg1;
    return TRUE;
}

NTSTATUS APIENTRY QcdxCreateAllocation(HANDLE adapter, DXGKARG_CREATEALLOCATION *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p) return STATUS_INVALID_PARAMETER;

    PULONG resource = NULL;
    if (p->Flags.Resource && !p->hResource) {
        resource = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*resource), QCDX_TAG);
        if (!resource) return STATUS_INSUFFICIENT_RESOURCES;
        *resource = QCT_ABI_MAJOR;
        p->hResource = resource;
    }

    ULONG i = 0;
    NTSTATUS status = STATUS_INVALID_PARAMETER;
    for (; i < p->NumAllocations; i++) {
        DXGK_ALLOCATIONINFO *info = p->pAllocationInfo + i;
        if (!info->pPrivateDriverData || info->PrivateDriverDataSize < sizeof(qct_allocation_info_t) ||
            (info->PrivateDriverDataSize & 3u)) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }

        qct_allocation_info_t req;
        RtlCopyMemory(&req, info->pPrivateDriverData, sizeof(req));
        if (req.size != QCT_ALLOC_MIN_SIZE || req.numSubresources < 1u) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        if (req.numSubresources > (MAXULONG - QCT_ALLOC_HEADER_SIZE) / QCT_ALLOC_SUBRESOURCE_SIZE) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        ULONGLONG expectedPrivateSize = (ULONGLONG)QCT_ALLOC_HEADER_SIZE +
                                        (ULONGLONG)req.numSubresources * QCT_ALLOC_SUBRESOURCE_SIZE;
        if (expectedPrivateSize != (ULONGLONG)info->PrivateDriverDataSize &&
            info->PrivateDriverDataSize != QCT_ALLOC_MIN_SIZE) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        if (!QcdxValidateAllocationCrc(info->pPrivateDriverData, info->PrivateDriverDataSize, req.crc32)) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }

        ULONGLONG maxAllocCap = ((req.allocFlags & 0x0Cu) != 0u) ? 0xC0000000ULL : (ULONGLONG)GPU_BUFFER_LIMIT;
        ULONGLONG limit = min(a->Memory.Shared.Bytes, maxAllocCap);
        if (!req.allocationSize || req.allocationSize > limit || req.extraTailSize > limit) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }

        ULONGLONG alignedSize = (req.allocationSize + PAGE_SIZE - 1) & ~(ULONGLONG)(PAGE_SIZE - 1);
        ULONGLONG totalSize = req.allocationSize + (ULONGLONG)req.extraTailSize;
        ULONGLONG totalAlignedSize = (totalSize + PAGE_SIZE - 1) & ~(ULONGLONG)(PAGE_SIZE - 1);
        if (!alignedSize || alignedSize > limit || totalSize < req.allocationSize ||
            !totalAlignedSize || totalAlignedSize > limit) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }

        ULONG alignment = req.alignment;
        if (!alignment || (alignment & (alignment - 1)) != 0 || alignment < PAGE_SIZE) {
            alignment = PAGE_SIZE;
        } else if (alignment > 0x1000000u) {
            alignment = 0x1000000u;
        }

        /*
         * Official Qualcomm UMDs (qcdx11arm64xum / qcdx12arm64xum / qcvkarm64xum) mark
         * Primary scanout allocations with allocFlags bit 0 (0x1) and Overlay planes
         * with bit 1 (0x2). Place both in Segment 1 (DirectFlip=1) when MPO is enabled.
         * Bits 17/18/20/21 are NOT Primary — qcdx11arm64xum uses them for video encoder
         * internal buffers (allocFlags 0x020288 / 0x040288 / 0x100288 / 0x200288).
         */
        BOOLEAN isCrossAdapter = ((info->FlagsWddm2.Value & (1u << 25)) != 0u);
        if (isCrossAdapter && alignment < 65536u) {
            alignment = 65536u;
        }
        ULONG scanoutMask = (a->EnableDirectFlipMpo >= 2u) ? 3u : 1u;
        BOOLEAN isVideoFlags = ((req.allocFlags & (0x0Cu | (1u << 17) | (1u << 18) | (1u << 20) | (1u << 21))) != 0u);
        BOOLEAN isYuvFormat = (req.format == 103u || req.format == 104u || req.format == 107u ||
                               req.format == 0x3231564Eu || req.format == 0x30313050u || req.format == 0x32595559u);
        ULONG surfW = req.subresources[0].width;
        ULONG surfH = req.subresources[0].height;
        BOOLEAN matchesDisplay = (surfW == a->DisplayInfo.Width && surfH == a->DisplayInfo.Height);
        BOOLEAN isPrimary = !isCrossAdapter && a->DisplayActive && ((req.allocFlags & scanoutMask) != 0u);
        BOOLEAN isVirtPrimary = (isPrimary && a->NumVidPnSources >= 2u &&
                                 ((req.allocFlags & 1u) != 0u) &&
                                 ((req.vidPnSourceOrDepth == 1u) ||
                                  (a->VirtDisplay.Connected && !matchesDisplay &&
                                   surfW == a->VirtDisplay.Width && surfH == a->VirtDisplay.Height)));
        if (isPrimary && alignedSize > a->Memory.Segment.Size) {
            isPrimary = FALSE;
        }
        /* Keep >16 MiB video decode/encode pools (e.g. 8K NV12 ~49 MiB/frame) and any
         * oversized non-display-size surfaces (>32 MiB or >5120px wide, e.g. WMP's 14x 47.8 MiB
         * shared 0x0291 8K NV12 swapchain pool = 669 MiB) in Segment 2 so they never exhaust
         * 256 MiB Segment 1 or fail MakeResident (which stalls MF on a green Y=U=V=0 frame). */
        if (isPrimary && isVideoFlags && alignedSize > (16u * 1024u * 1024u)) {
            isPrimary = FALSE;
        }
        if (isPrimary && !matchesDisplay &&
            (alignedSize > (32u * 1024u * 1024u) ||
             (isYuvFormat && alignedSize > (28u * 1024u * 1024u)) ||
             surfW > 5120u || surfH > 4320u)) {
            isPrimary = FALSE;
        }

        BOOLEAN isGpuVaAlloc = (!isPrimary &&
                                (req.cpuMemFlags & QCT_CPUMEM_FLAG_GPUVA_RESIDENT) != 0u);

        QCDX_ALLOCATION *allocation = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*allocation), QCDX_TAG);
        if (!allocation) {
            status = STATUS_INSUFFICIENT_RESOURCES;
            break;
        }
        allocation->Info = req;
        allocation->AlignedSize = alignedSize;
        allocation->TotalAlignedSize = totalAlignedSize;
        allocation->UniqueHandle = (ULONGLONG)InterlockedIncrement64(&a->NextAllocHandle);
        allocation->SegmentId = isPrimary ? 1u : 2u;
        allocation->OutCpuMemFlags = isGpuVaAlloc ? QCT_CPUMEM_FLAG_GPUVA_RESIDENT : 0u;

        /*
         * Track Video Decode (allocFlags bit 2 = 0x4) and Video Encode (bit 3 = 0x8,
         * plus encoder internal bits 17/18/20/21) EVEN when Primary/Overlay (bit 0/1)
         * is also set (e.g. Windows 11 Media Player 0x000295 zero-copy MPO NV12 surfaces)
         * so QcdxCreateAllocation/OpenAllocation always return a valid VideoVa at +0x28.
         */
        BOOLEAN isVideoAlloc = (a->EnableIrisVpu >= 2u && isVideoFlags);
        if (isVideoAlloc) {
            (VOID)QcdxTrackVideoAllocation(a, allocation);
        }

        /*
         * Write CRC-exempt size metadata back into dxgkrnl's stored private driver data
         * buffer so cross-API D3DKMTOpenResourceFromNtHandle sees +0x30 == alignedSize.
         */
        {
            qct_allocation_info_t *out = (qct_allocation_info_t *)info->pPrivateDriverData;
            out->reserved_020 = 0xFC000000ULL;
            if (allocation->VideoVa != 0ULL && out->sharedPrivateHandle == 0ULL) {
                out->sharedPrivateHandle = allocation->VideoVa;
            }
            out->totalMultiChunkSize = alignedSize;
            RtlCopyMemory(out->reserved_0b8, &totalAlignedSize, sizeof(uint64_t));
        }

        RtlZeroMemory(&allocation->UsageHint, sizeof(allocation->UsageHint));
        allocation->UsageHint.Version = 1u;
        D3DDDIFORMAT d3dFmt = QcdxTranslatePixelFormat(req.format);
        if (d3dFmt != D3DDDIFMT_UNKNOWN) {
            allocation->UsageHint.v1.Flags.PrivateFormat = 0;
            allocation->UsageHint.v1.Format = d3dFmt;
        } else {
            allocation->UsageHint.v1.Flags.PrivateFormat = 1;
            allocation->UsageHint.v1.PrivateFormat = req.format;
        }

        info->hAllocation = allocation;
        info->Size = (SIZE_T)alignedSize;
        info->PitchAlignedSize = 0;
        info->HintedBank.Value = 0;
        info->PhysicalAdapterIndex = 0;
        info->pAllocationUsageHint = &allocation->UsageHint;
        info->AllocationPriority = D3DDDI_ALLOCATIONPRIORITY_NORMAL;
        info->Alignment = alignment;

        /*
         * Match official qcdxkm8480.sys DxKmDdiCreateAllocation FlagsWddm2 semantics:
         *   - Non-primary allocations (Segment 2 Aperture) have CpuVisible = 1 unless allocFlags bit 9 is set.
         *   - Cached = 1 when !(allocFlags & 1) and (allocFlags & 0x80) (libgsluser cache bit).
         *   - AccessedPhysically = 1 for non-GPUVA allocations and Segment 1 primaries.
         *   - HardwareProtected (allocFlags bit 14) clears CpuVisible & Cached.
         */
        info->FlagsWddm2.Value &= ~0x0007C3FFu;
        info->FlagsWddm2.CpuVisible = (!isPrimary && (req.allocFlags & (1u << 9)) == 0u) ? 1 : 0;
        if (req.allocFlags & (1u << 1)) info->FlagsWddm2.Overlay = 1;
        if (req.allocFlags & (1u << 5)) info->FlagsWddm2.Capture = 1;
        if (req.flags0 & (1u << 3)) info->FlagsWddm2.HistoryBuffer = 1;
        if (!isGpuVaAlloc && !isPrimary) {
            info->FlagsWddm2.AccessedPhysically = 1;
        }
        if (!isPrimary && (req.allocFlags & 1u) == 0u && (req.allocFlags & (1u << 7)) != 0u &&
            (a->Hardware.KgslRegFix & 2u) == 0u) {
            info->FlagsWddm2.Cached = 1;
        }
        if (allocation->VideoTracked) {
            if ((req.allocFlags & (0x08u | (1u << 17) | (1u << 18) | (1u << 20) | (1u << 21))) != 0u) {
                info->FlagsWddm2.AccessedPhysically = 1;
            }
            info->FlagsWddm2.ExplicitResidencyNotification = 1;
        }
        if (req.allocFlags & (1u << 14)) {
            info->FlagsWddm2.CpuVisible = 0;
            info->FlagsWddm2.Cached = 0;
            info->FlagsWddm2.HardwareProtected = 1;
        }

        BOOLEAN primaryCpuVisible = FALSE;
        if (isPrimary) {
            /*
             * WDDM 3.0+ dxgmms2!VIDMM_GLOBAL::CreateOneAllocation rejects CpuVisible == 1
             * unless SupportedWriteSegmentSet contains an Aperture or ReservedSysMem segment.
             * Keep non-shared, non-bit9 primaries CpuVisible = 1 while including Segment 2
             * (CpuVisible Aperture) in SupportedRead/WriteSegmentSet (3), and keep Shared
             * (allocFlags bit 4) / bit 9 primaries CpuVisible = 0.
             */
            primaryCpuVisible = ((req.allocFlags & ((1u << 9) | (1u << 4))) == 0u) ? TRUE : FALSE;
            info->FlagsWddm2.AccessedPhysically = 1;
            info->FlagsWddm2.ExplicitResidencyNotification = 1;
            info->FlagsWddm2.CpuVisible = primaryCpuVisible ? 1 : 0;
            info->FlagsWddm2.Cached = 0;
        }

        /*
         * Place Target 0 primary scanout allocations in 256 MiB Segment 1 (DirectFlip=1).
         * Place Target 1 virtual/external display primaries preferentially in Segment 2
         * (with Segment 1 fallback so DirectFlip/shared-primary contracts always succeed
         * without starving Target 0's Segment 1 budget), and keep CrossAdapter strictly in Segment 2.
         */
        if (isCrossAdapter) {
            allocation->SegmentId = 2u;
            info->PreferredSegment.Value = 0;
            info->PreferredSegment.SegmentId0 = 2;
            info->SupportedReadSegmentSet = 2;
            info->SupportedWriteSegmentSet = 2;
        } else if (isVirtPrimary && !a->VirtDisplay.PhysDpMode) {
            allocation->SegmentId = 2u;
            info->PreferredSegment.Value = 0;
            info->PreferredSegment.SegmentId0 = 2;
            info->PreferredSegment.SegmentId1 = 1;
            info->SupportedReadSegmentSet = 3;
            info->SupportedWriteSegmentSet = 3;
        } else {
            allocation->SegmentId = isPrimary ? 1u : 2u;
            info->PreferredSegment.Value = 0;
            info->PreferredSegment.SegmentId0 = isPrimary ? 1 : 2;
            if (isPrimary && (primaryCpuVisible || isVideoAlloc)) {
                info->PreferredSegment.SegmentId1 = 2;
                info->SupportedReadSegmentSet = 3;
                info->SupportedWriteSegmentSet = 3;
            } else {
                info->SupportedReadSegmentSet = isPrimary ? 1 : 2;
                info->SupportedWriteSegmentSet = isPrimary ? 1 : 2;
            }
        }
        info->EvictionSegmentSet = 0;
        if (allocation->SegmentId == 1u) {
            InterlockedIncrement(&a->Seg1AllocCount);
            LONG64 delta = (LONG64)allocation->AlignedSize;
            LONG64 cur = InterlockedExchangeAdd64(&a->Seg1CurBytes, delta) + delta;
            LONG64 peak;
            do {
                peak = ReadAcquire64(&a->Seg1PeakBytes);
                if (cur <= peak) break;
            } while (InterlockedCompareExchange64(&a->Seg1PeakBytes, cur, peak) != peak);
        }
    }

    if (i == p->NumAllocations) {
        InterlockedIncrement(&a->TraceAllocCount);
        uint32_t firstFlags = 0u;
        uint32_t firstTile = 0u;
        if (p->NumAllocations && p->pAllocationInfo[0].hAllocation) {
            QCDX_ALLOCATION *a0 = (QCDX_ALLOCATION *)p->pAllocationInfo[0].hAllocation;
            firstFlags = (a0->SegmentId << 24) | (a0->Info.allocFlags & 0x00FFFFFFu);
            firstTile = (a0->Info.flags0 << 16) | (a0->Info.tileUbwcFlags & 0xFFFFu);
        }
        QcdxTraceRecord(a, QCT_TRACE_CREATE_ALLOC, firstFlags, firstTile,
                        p->NumAllocations ? (uint32_t)p->pAllocationInfo[0].Size : 0u, STATUS_SUCCESS);
        return STATUS_SUCCESS;
    }

    InterlockedIncrement(&a->TraceAllocCount);
    QcdxTraceRecord(a, QCT_TRACE_CREATE_ALLOC, p->NumAllocations,
                    (i < p->NumAllocations) ? p->pAllocationInfo[i].PrivateDriverDataSize : 0u,
                    i, status);

    while (i) {
        i--;
        QCDX_ALLOCATION *allocation = p->pAllocationInfo[i].hAllocation;
        if (allocation) {
            QcdxUntrackVideoAllocation(a, allocation);
            if (allocation->SegmentId == 1u) {
                InterlockedDecrement(&a->Seg1AllocCount);
                InterlockedExchangeAdd64(&a->Seg1CurBytes, -(LONG64)allocation->AlignedSize);
            }
            ExFreePoolWithTag(allocation, QCDX_TAG);
        }
        p->pAllocationInfo[i].hAllocation = NULL;
    }
    if (resource) {
        ExFreePoolWithTag(resource, QCDX_TAG);
        p->hResource = NULL;
    }
    return status;
}

NTSTATUS APIENTRY QcdxDestroyAllocation(HANDLE adapter, const DXGKARG_DESTROYALLOCATION *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p) return STATUS_INVALID_PARAMETER;
    for (ULONG i = 0; i < p->NumAllocations; i++) {
        QCDX_ALLOCATION *allocation = p->pAllocationList[i];
        if (allocation) {
            QcdxUntrackVideoAllocation(a, allocation);
            if (a && allocation->SegmentId == 1u) {
                InterlockedDecrement(&a->Seg1AllocCount);
                InterlockedExchangeAdd64(&a->Seg1CurBytes, -(LONG64)allocation->AlignedSize);
            }
            ExFreePoolWithTag(allocation, QCDX_TAG);
        }
    }
    if (p->Flags.DestroyResource && p->hResource) ExFreePoolWithTag(p->hResource, QCDX_TAG);
    return STATUS_SUCCESS;
}

VOID QcdxReleaseMappings(QCDX_DMA *dma) {
    if (!dma) return;
    if (dma->VideoHeapPayload) {
        ExFreePoolWithTag(dma->VideoHeapPayload, QCDX_TAG);
        dma->VideoHeapPayload = NULL;
    }
    if (dma->SourceMdl) {
        if (dma->Source) MmUnmapLockedPages(dma->Source, dma->SourceMdl);
        IoFreeMdl(dma->SourceMdl);
        dma->Source = NULL;
        dma->SourceMdl = NULL;
    }
    if (dma->DestinationMdl) {
        if (dma->Destination) MmUnmapLockedPages(dma->Destination, dma->DestinationMdl);
        IoFreeMdl(dma->DestinationMdl);
        dma->Destination = NULL;
        dma->DestinationMdl = NULL;
    }
}

static PVOID SegmentCpu(QCDX_ADAPTER *a, ULONGLONG offset, SIZE_T bytes) {
    if (offset >= QCDX_SEGMENT_ADDRESS) offset -= QCDX_SEGMENT_ADDRESS;
    if (offset > a->Memory.Segment.Size || bytes > a->Memory.Segment.Size - offset) return NULL;
    return a->Memory.Segment.Cpu + (SIZE_T)offset;
}

static NTSTATUS MapVirtualCpu(QCDX_ADAPTER *a, ULONGLONG address, SIZE_T bytes, PVOID *map, PMDL *mapping) {
    *map = NULL;
    *mapping = NULL;
    ULONGLONG vaEnd = QcdxUserVaEnd(a);
    if (!bytes || bytes > QCDX_MAX_MDL_BYTES || address >= vaEnd || bytes > vaEnd - address) {
        return (bytes > QCDX_MAX_MDL_BYTES) ? STATUS_BUFFER_OVERFLOW : STATUS_INVALID_PARAMETER;
    }
    ULONG offset = (ULONG)(address & 4095ULL);
    SIZE_T pages = (offset + bytes + 4095) / PAGE_SIZE;
    PMDL mdl = IoAllocateMdl((PVOID)(ULONG_PTR)offset, (ULONG)bytes, FALSE, FALSE, NULL);
    if (!mdl) return STATUS_INSUFFICIENT_RESOURCES;

    PPFN_NUMBER pfns = MmGetMdlPfnArray(mdl);
    NTSTATUS status = STATUS_SUCCESS;
    MEMORY_CACHING_TYPE cache = MmCached;
    ULONGLONG root = (ULONGLONG)InterlockedCompareExchange64((volatile LONG64 *)&a->PagingRoot, 0, 0);
    ULONGLONG probePhys = 0;
    if (!root || !NT_SUCCESS(QcdxResolveGpuAddress(a, root, address & ~4095ULL, &probePhys))) {
        QCDX_PROCESS *pagingProc = (QCDX_PROCESS *)InterlockedCompareExchangePointer(
            (PVOID volatile *)&a->PagingProcess, NULL, NULL);
        if (pagingProc) {
            ULONGLONG altRoot = (ULONGLONG)InterlockedCompareExchange64((volatile LONG64 *)&pagingProc->Root, 0, 0);
            if (altRoot && altRoot != root &&
                NT_SUCCESS(QcdxResolveGpuAddress(a, altRoot, address & ~4095ULL, &probePhys))) {
                root = altRoot;
                InterlockedExchange64((volatile LONG64 *)&a->PagingRoot, (LONG64)altRoot);
            }
        }
    }

    for (SIZE_T i = 0; i < pages; i++) {
        ULONGLONG physical = 0;
        status = QcdxResolveGpuAddress(a, root, (address & ~4095ULL) + (ULONGLONG)i * PAGE_SIZE, &physical);
        if (!NT_SUCCESS(status)) {
            QcdxTraceRecord(a, 0xEAu, (uint32_t)address, (uint32_t)bytes, (uint32_t)i, status);
            break;
        }
        MEMORY_CACHING_TYPE type = (physical >= a->Memory.Segment.Physical &&
                                    physical - a->Memory.Segment.Physical < a->Memory.Segment.Size)
                                   ? MmWriteCombined : MmCached;
        if (!i) cache = type;
        else if (cache != type) {
            status = STATUS_NOT_SUPPORTED;
            break;
        }
        pfns[i] = (PFN_NUMBER)(physical >> 12);
    }

    if (NT_SUCCESS(status)) {
        mdl->MdlFlags |= MDL_PAGES_LOCKED;
        __try {
            *map = MmMapLockedPagesSpecifyCache(mdl, KernelMode, cache, NULL, FALSE,
                                                NormalPagePriority | MdlMappingNoExecute);
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            status = GetExceptionCode();
        }
        if (!*map && NT_SUCCESS(status)) status = STATUS_INSUFFICIENT_RESOURCES;
    }
    if (NT_SUCCESS(status)) *mapping = mdl;
    else IoFreeMdl(mdl);
    return status;
}

NTSTATUS QcdxMapUserGpuVaForVideo(QCDX_ADAPTER *a, ULONGLONG root, ULONGLONG address,
                                  SIZE_T bytes, PVOID *map, PMDL *mapping,
                                  PULONGLONG contigPhys32) {
    *map = NULL;
    *mapping = NULL;
    if (contigPhys32) *contigPhys32 = 0ULL;
    ULONGLONG vaEnd = QcdxUserVaEnd(a);
    if (!a || !root || !bytes || bytes > (15u * 1024u * 1024u) ||
        address >= vaEnd || bytes > vaEnd - address) {
        return STATUS_INVALID_PARAMETER;
    }
    ULONG offset = (ULONG)(address & 4095ULL);
    SIZE_T pages = (offset + bytes + 4095) / PAGE_SIZE;
    PMDL mdl = IoAllocateMdl((PVOID)(ULONG_PTR)offset, (ULONG)bytes, FALSE, FALSE, NULL);
    if (!mdl) return STATUS_INSUFFICIENT_RESOURCES;

    PPFN_NUMBER pfns = MmGetMdlPfnArray(mdl);
    NTSTATUS status = STATUS_SUCCESS;
    /* Use MmWriteCombined consistently for user D3D11/video GPU VA pages to avoid
     * ARM64 cache-attribute aliasing with dxgmms2 WriteCombined user mappings. */
    MEMORY_CACHING_TYPE cache = MmWriteCombined;
    ULONGLONG firstPagePhys = 0ULL;
    BOOLEAN isContig32 = TRUE;

    for (SIZE_T i = 0; i < pages; i++) {
        ULONGLONG physical = 0;
        status = QcdxResolveGpuAddress(a, root, (address & ~4095ULL) + (ULONGLONG)i * PAGE_SIZE, &physical);
        if (!NT_SUCCESS(status)) {
            isContig32 = FALSE;
            break;
        }
        if (i == 0) {
            firstPagePhys = physical;
            if (!QcdxIrisDmaWindowValidPure(physical + offset, bytes)) {
                isContig32 = FALSE;
            }
        } else if (isContig32 && physical != firstPagePhys + (ULONGLONG)i * PAGE_SIZE) {
            isContig32 = FALSE;
        }
        pfns[i] = (PFN_NUMBER)(physical >> 12);
    }

    if (NT_SUCCESS(status)) {
        mdl->MdlFlags |= MDL_PAGES_LOCKED;
        __try {
            *map = MmMapLockedPagesSpecifyCache(mdl, KernelMode, cache, NULL, FALSE,
                                                NormalPagePriority | MdlMappingNoExecute);
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            status = GetExceptionCode();
        }
        if (!*map && NT_SUCCESS(status)) status = STATUS_INSUFFICIENT_RESOURCES;
    }
    if (NT_SUCCESS(status)) {
        *mapping = mdl;
        if (contigPhys32) {
            *contigPhys32 = isContig32 ? (firstPagePhys + offset) : 0ULL;
        }
    } else {
        IoFreeMdl(mdl);
    }
    return status;
}

NTSTATUS QcdxCopyVideoVaChunked(QCDX_ADAPTER *a, ULONGLONG root, ULONGLONG videoVa,
                                PVOID hostBuf, SIZE_T totalBytes, BOOLEAN writeToVideo) {
    if (!a || !videoVa || !hostBuf || !totalBytes || totalBytes > (384u * 1024u * 1024u)) {
        return STATUS_INVALID_PARAMETER;
    }
    const SIZE_T maxChunk = 15u * 1024u * 1024u; /* 3840 pages: Mdl->Size <= 30768 < 32767 */
    UCHAR *hostPtr = (UCHAR *)hostBuf;
    SIZE_T done = 0;
    while (done < totalBytes) {
        SIZE_T chunk = totalBytes - done;
        if (chunk > maxChunk) chunk = maxChunk;
        ULONGLONG va = videoVa + (ULONGLONG)done;
        if (va < videoVa) return STATUS_INVALID_PARAMETER;

        PVOID mapCpu = NULL;
        PMDL mapMdl = NULL;
        NTSTATUS st = STATUS_SUCCESS;
        if (va >= QCDX_VIDEO_VA_BASE && va < QCDX_VIDEO_VA_END) {
            st = QcdxMapVideoVaCpu(a, root, va, chunk, &mapCpu, &mapMdl);
        } else if (va >= QCDX_SEGMENT_ADDRESS &&
                   va - QCDX_SEGMENT_ADDRESS < a->Memory.Segment.Size &&
                   chunk <= a->Memory.Segment.Size - (va - QCDX_SEGMENT_ADDRESS) &&
                   a->Memory.Segment.Cpu) {
            mapCpu = a->Memory.Segment.Cpu + (SIZE_T)(va - QCDX_SEGMENT_ADDRESS);
        } else if (va >= QCDX_SHARED_ADDRESS &&
                   va - QCDX_SHARED_ADDRESS < a->Memory.Shared.Bytes &&
                   chunk <= a->Memory.Shared.Bytes - (va - QCDX_SHARED_ADDRESS)) {
            st = QcdxMapSharedCpuEx(a, va, chunk, MmWriteCombined, &mapCpu, &mapMdl);
        } else {
            st = QcdxMapUserGpuVaForVideo(a, root, va, chunk, &mapCpu, &mapMdl, NULL);
        }
        if (!NT_SUCCESS(st) || !mapCpu) {
            if (mapMdl) {
                if (mapCpu) MmUnmapLockedPages(mapCpu, mapMdl);
                IoFreeMdl(mapMdl);
            }
            return NT_SUCCESS(st) ? STATUS_INSUFFICIENT_RESOURCES : st;
        }
        __try {
            if (writeToVideo) {
                RtlCopyMemory(mapCpu, hostPtr + done, chunk);
            } else {
                RtlCopyMemory(hostPtr + done, mapCpu, chunk);
            }
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            st = GetExceptionCode();
        }
        if (mapMdl) {
            MmUnmapLockedPages(mapCpu, mapMdl);
            IoFreeMdl(mapMdl);
        }
        if (!NT_SUCCESS(st)) return st;
        done += chunk;
    }
    if (writeToVideo) KeMemoryBarrier();
    return STATUS_SUCCESS;
}

NTSTATUS QcdxFetchVideoVaPfns(QCDX_ADAPTER *a, ULONGLONG root, ULONGLONG videoVa,
                              SIZE_T bytes, PPFN_NUMBER pfnsOut, SIZE_T maxPages) {
    if (!a || !pfnsOut || !bytes || (videoVa & (PAGE_SIZE - 1ULL)) != 0ULL ||
        (bytes & (PAGE_SIZE - 1)) != 0 || videoVa < QCDX_VIDEO_VA_BASE || videoVa >= QCDX_VIDEO_VA_END) {
        return STATUS_INVALID_PARAMETER;
    }
    SIZE_T pageCount = bytes / PAGE_SIZE;
    if (!pageCount || pageCount > maxPages) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    D3DGPU_PHYSICAL_ADDRESS resident;
    RtlZeroMemory(&resident, sizeof(resident));
    ULONGLONG offInAlloc = 0ULL;
    ULONGLONG mappedGpuVa = 0ULL;
    ULONGLONG mappedRoot = 0ULL;
    BOOLEAN found = FALSE;
    BOOLEAN pfnsReady = FALSE;

    KIRQL oldIrql;
    KeAcquireSpinLock(&a->VideoAllocLock, &oldIrql);
    for (PLIST_ENTRY e = a->VideoAllocList.Flink; e != &a->VideoAllocList; e = e->Flink) {
        QCDX_ALLOCATION *alloc = CONTAINING_RECORD(e, QCDX_ALLOCATION, VideoAllocEntry);
        if (videoVa >= alloc->VideoVa && videoVa < alloc->VideoVa + alloc->TotalAlignedSize) {
            offInAlloc = videoVa - alloc->VideoVa;
            if (bytes <= alloc->TotalAlignedSize - offInAlloc) {
                resident = alloc->Resident;
                mappedGpuVa = alloc->MappedGpuVa;
                mappedRoot = alloc->MappedRoot;
                found = TRUE;
                SIZE_T firstPg = (SIZE_T)(offInAlloc / PAGE_SIZE);
                if (alloc->VideoPfns && firstPg + pageCount <= alloc->VideoPageCount) {
                    BOOLEAN allValid = TRUE;
                    for (SIZE_T k = 0; k < pageCount; k++) {
                        PFN_NUMBER pfn = alloc->VideoPfns[firstPg + k];
                        if (!pfn || ((ULONGLONG)pfn << 12) >= 0x100000000000ULL) {
                            allValid = FALSE;
                            break;
                        }
                        pfnsOut[k] = pfn;
                    }
                    pfnsReady = allValid;
                }
            }
            break;
        }
    }
    KeReleaseSpinLock(&a->VideoAllocLock, oldIrql);

    if (!found) return STATUS_NOT_FOUND;

    if (resident.SegmentId == 1u) {
        ULONGLONG segOff = resident.SegmentOffset;
        if (segOff >= QCDX_SEGMENT_ADDRESS) segOff -= QCDX_SEGMENT_ADDRESS;
        segOff += offInAlloc;
        if (segOff > a->Memory.Segment.Size || bytes > a->Memory.Segment.Size - segOff) {
            return STATUS_INVALID_ADDRESS;
        }
        PFN_NUMBER basePfn = (PFN_NUMBER)((a->Memory.Segment.Physical + segOff) >> 12);
        for (SIZE_T k = 0; k < pageCount; k++) {
            pfnsOut[k] = basePfn + (PFN_NUMBER)k;
        }
        return STATUS_SUCCESS;
    }

    if (pfnsReady) return STATUS_SUCCESS;

    if (resident.SegmentId == 2u) {
        ULONGLONG shOff = resident.SegmentOffset;
        if (shOff >= QCDX_SHARED_ADDRESS) shOff -= QCDX_SHARED_ADDRESS;
        shOff += offInAlloc;
        QCDX_SHARED_MEMORY *sh = &a->Memory.Shared;
        SIZE_T firstPage = (SIZE_T)(shOff / PAGE_SIZE);
        NTSTATUS st = STATUS_SUCCESS;
        KeWaitForSingleObject(&sh->Lock, Executive, KernelMode, FALSE, NULL);
        if (!SharedRange(sh, firstPage, pageCount)) {
            st = STATUS_INVALID_ADDRESS;
        } else {
            for (SIZE_T k = 0; k < pageCount; k++) {
                PFN_NUMBER pfn = SharedPfn(sh, firstPage + k);
                if (pfn == UNMAPPED_PFN || !pfn || ((ULONGLONG)pfn << 12) >= 0x100000000000ULL) {
                    st = STATUS_DEVICE_NOT_READY;
                    break;
                }
                pfnsOut[k] = pfn;
            }
        }
        KeReleaseMutex(&sh->Lock, FALSE);
        return st;
    }

    if (mappedGpuVa != 0ULL) {
        ULONGLONG useRoot = mappedRoot ? mappedRoot : root;
        if (useRoot) {
            ULONGLONG gpuBase = mappedGpuVa + offInAlloc;
            ULONGLONG vaEnd = QcdxUserVaEnd(a);
            if (gpuBase >= vaEnd || bytes > vaEnd - gpuBase) {
                return STATUS_INVALID_ADDRESS;
            }
            for (SIZE_T k = 0; k < pageCount; k++) {
                ULONGLONG phys = 0ULL;
                NTSTATUS st = QcdxResolveGpuAddress(a, useRoot, gpuBase + (ULONGLONG)k * PAGE_SIZE, &phys);
                if (!NT_SUCCESS(st) || !phys || phys == a->Memory.ZeroPagePhys || phys >= 0x100000000000ULL) {
                    return NT_SUCCESS(st) ? STATUS_DEVICE_NOT_READY : st;
                }
                pfnsOut[k] = (PFN_NUMBER)(phys >> 12);
            }
            return STATUS_SUCCESS;
        }
    }
    return STATUS_DEVICE_NOT_READY;
}

static NTSTATUS MapPagingEndpointChunk(QCDX_ADAPTER *a, UCHAR kind, ULONGLONG baseAddr,
                                       PMDL extMdl, SIZE_T extMdlOff, SIZE_T byteOff,
                                       SIZE_T chunkBytes, PVOID *cpuOut, PMDL *tmpMdlOut) {
    *cpuOut = NULL;
    *tmpMdlOut = NULL;
    if (!a || !chunkBytes || chunkBytes > QCDX_MAX_MDL_BYTES) return STATUS_INVALID_PARAMETER;
    if (kind == QCDX_PAGING_SEG1) {
        PVOID p = SegmentCpu(a, baseAddr + (ULONGLONG)byteOff, chunkBytes);
        if (!p) return STATUS_INVALID_ADDRESS;
        *cpuOut = p;
        return STATUS_SUCCESS;
    }
    if (kind == QCDX_PAGING_SEG2) {
        return QcdxMapSharedCpu(a, baseAddr + (ULONGLONG)byteOff, chunkBytes, cpuOut, tmpMdlOut);
    }
    if (kind == QCDX_PAGING_VIRTUAL) {
        return MapVirtualCpu(a, baseAddr + (ULONGLONG)byteOff, chunkBytes, cpuOut, tmpMdlOut);
    }
    if (kind == QCDX_PAGING_MDL) {
        if (!extMdl) return STATUS_INVALID_PARAMETER;
        SIZE_T mdlLen = MmGetMdlByteCount(extMdl);
        if (extMdlOff > mdlLen || byteOff > mdlLen - extMdlOff || chunkBytes > mdlLen - extMdlOff - byteOff) {
            return STATUS_INVALID_PARAMETER;
        }
        PUCHAR map = MmGetSystemAddressForMdlSafe(extMdl, NormalPagePriority | MdlMappingNoExecute);
        if (!map) return STATUS_INSUFFICIENT_RESOURCES;
        *cpuOut = map + extMdlOff + byteOff;
        return STATUS_SUCCESS;
    }
    return STATUS_INVALID_PARAMETER;
}

NTSTATUS QcdxExecuteChunkedFill(QCDX_ADAPTER *a, const QCDX_DMA *dma) {
    if (!a || !dma || !dma->Bytes || (dma->Bytes & 3u)) return STATUS_INVALID_PARAMETER;
    SIZE_T done = 0;
    while (done < dma->Bytes) {
        SIZE_T chunk = dma->Bytes - done;
        if (chunk > QCDX_MAX_MDL_BYTES) chunk = QCDX_MAX_MDL_BYTES;
        PVOID dstCpu = NULL;
        PMDL dstMdl = NULL;
        NTSTATUS st = MapPagingEndpointChunk(a, dma->ChunkDstKind, dma->ChunkDstAddr,
                                             dma->ChunkDstMdl, dma->ChunkDstMdlOff,
                                             done, chunk, &dstCpu, &dstMdl);
        if (!NT_SUCCESS(st) || !dstCpu) {
            if (dstMdl) {
                if (dstCpu) MmUnmapLockedPages(dstCpu, dstMdl);
                IoFreeMdl(dstMdl);
            }
            return NT_SUCCESS(st) ? STATUS_INSUFFICIENT_RESOURCES : st;
        }
        __try {
            RtlFillMemoryUlong(dstCpu, chunk, dma->ChunkFillValue);
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            st = GetExceptionCode();
        }
        if (dstMdl) {
            MmUnmapLockedPages(dstCpu, dstMdl);
            IoFreeMdl(dstMdl);
        }
        if (!NT_SUCCESS(st)) return st;
        done += chunk;
    }
    KeMemoryBarrier();
    return STATUS_SUCCESS;
}

NTSTATUS QcdxExecuteChunkedTransfer(QCDX_ADAPTER *a, const QCDX_DMA *dma) {
    if (!a || !dma || !dma->Bytes) return STATUS_INVALID_PARAMETER;
    BOOLEAN reverse = (dma->ChunkSrcKind == dma->ChunkDstKind &&
                       dma->ChunkSrcKind != QCDX_PAGING_MDL &&
                       dma->ChunkDstAddr > dma->ChunkSrcAddr &&
                       dma->ChunkDstAddr < dma->ChunkSrcAddr + (ULONGLONG)dma->Bytes);
    SIZE_T rem = dma->Bytes;
    SIZE_T done = 0;
    while (rem > 0) {
        SIZE_T chunk = (rem > QCDX_MAX_MDL_BYTES) ? QCDX_MAX_MDL_BYTES : rem;
        SIZE_T off = reverse ? (rem - chunk) : done;
        PVOID srcCpu = NULL, dstCpu = NULL;
        PMDL srcMdl = NULL, dstMdl = NULL;
        NTSTATUS st = MapPagingEndpointChunk(a, dma->ChunkSrcKind, dma->ChunkSrcAddr,
                                             dma->ChunkSrcMdl, dma->ChunkSrcMdlOff,
                                             off, chunk, &srcCpu, &srcMdl);
        if (NT_SUCCESS(st)) {
            st = MapPagingEndpointChunk(a, dma->ChunkDstKind, dma->ChunkDstAddr,
                                        dma->ChunkDstMdl, dma->ChunkDstMdlOff,
                                        off, chunk, &dstCpu, &dstMdl);
        }
        if (NT_SUCCESS(st) && srcCpu && dstCpu) {
            __try {
                RtlMoveMemory(dstCpu, srcCpu, chunk);
            } __except (EXCEPTION_EXECUTE_HANDLER) {
                st = GetExceptionCode();
            }
        } else if (NT_SUCCESS(st)) {
            st = STATUS_INSUFFICIENT_RESOURCES;
        }
        if (dstMdl) {
            if (dstCpu) MmUnmapLockedPages(dstCpu, dstMdl);
            IoFreeMdl(dstMdl);
        }
        if (srcMdl) {
            if (srcCpu) MmUnmapLockedPages(srcCpu, srcMdl);
            IoFreeMdl(srcMdl);
        }
        if (!NT_SUCCESS(st)) return st;
        done += chunk;
        rem -= chunk;
    }
    KeMemoryBarrier();
    return STATUS_SUCCESS;
}

static NTSTATUS UpdatePageTableLocked(QCDX_ADAPTER *a, const DXGK_BUILDPAGINGBUFFER_UPDATEPAGETABLE *p) {
    const DXGK_PTE *pteBase = p->pPageTableEntries ? p->pPageTableEntries : p->pPageTableEntries64KB;
    ULONG stride = p->Flags.Use64KBPages ? 16u : 1u;
    BOOLEAN va48 = QcdxVa48Active(a);
    ULONG rootLevel = va48 ? 3u : 2u;
    if (p->UpdateMode != DXGK_PAGETABLEUPDATE_CPU_VIRTUAL || !p->PageTableAddress.CpuVirtual ||
        ((ULONG_PTR)p->PageTableAddress.CpuVirtual & 4095) || !pteBase || p->PageTableLevel > rootLevel ||
        (p->Flags.Use64KBPages && p->PageTableLevel != 0) ||
        !p->NumPageTableEntries || p->StartIndex >= (512u / stride) ||
        p->NumPageTableEntries > (512u / stride) - p->StartIndex) {
        return STATUS_NOT_SUPPORTED;
    }

    ULONGLONG entries[512];
    QCDX_PROCESS *process = p->hProcess;
    ULONGLONG ptPhys = (process && !process->System && p->PageTableLevel >= 2u)
                       ? (ULONGLONG)MmGetPhysicalAddress(p->PageTableAddress.CpuVirtual).QuadPart
                       : 0ULL;
    BOOLEAN isL0Root = va48 && process && !process->System && p->PageTableLevel == 3u &&
                       (p->Flags.InitialUpdate || !process->Root || ptPhys == process->Root);
    BOOLEAN isKernelL1 = (!va48 && process && !process->System && p->PageTableLevel == 2u &&
                          (p->Flags.InitialUpdate || (process->Root && ptPhys == process->Root))) ||
                         (va48 && process && !process->System && p->PageTableLevel == 2u &&
                          process->UserLowL1Phys && ptPhys == process->UserLowL1Phys);
    BOOLEAN needMappingLock = isL0Root || isKernelL1;
    BOOLEAN l0Slot0Touched = FALSE;
    ULONGLONG l0Slot0NewL1Phys = 0ULL;

    ULONG startSlot = p->StartIndex * stride;
    ULONG totalSlots = p->NumPageTableEntries * stride;
    BOOLEAN llccAllowed = (a->EnableGpuLlccPte != 0u) && (p->PageTableLevel == 0);
    for (ULONG i = 0; i < p->NumPageTableEntries; i++) {
        const DXGK_PTE *entry = pteBase + (p->Flags.Repeat ? 0 : i);
        BOOLEAN useLlcc = llccAllowed && (entry->Segment == 2u);
        if (stride == 16u) {
            ULONG baseSlotOffset = i * 16u;
            ULONG baseSlot = startSlot + baseSlotOffset;
            ULONGLONG phys[16];
            for (ULONG sub = 0; sub < 16u; sub++) {
                phys[sub] = 0;
                if (entry->Valid) {
                    if (entry->Zero) {
                        phys[sub] = a->Memory.ZeroPagePhys;
                        if (sub == 0u) InterlockedIncrement(&a->SchedZeroPteCnt);
                    } else {
                        ULONGLONG pfn = entry->PageAddress + sub;
                        if (pfn >> 32) return STATUS_NOT_SUPPORTED;
                        NTSTATUS status = QcdxPhysicalAddress(a, (ULONG)entry->Segment, pfn << 12, &phys[sub]);
                        if (!NT_SUCCESS(status)) return status;
                    }
                }
            }
            BOOLEAN contig64k = (a->EnableContig64kPte != 0u) &&
                                entry->Valid && !entry->Zero &&
                                ((baseSlot & 15u) == 0u) &&
                                ((phys[0] & 0xFFFFULL) == 0ULL);
            if (contig64k) {
                for (ULONG sub = 1u; sub < 16u; sub++) {
                    if (phys[sub] != phys[0] + (ULONGLONG)sub * PAGE_SIZE) {
                        contig64k = FALSE;
                        break;
                    }
                }
            }
            for (ULONG sub = 0; sub < 16u; sub++) {
                if (!QcdxGpuPte(entry, 0u, phys[sub], useLlcc, contig64k, entries + baseSlotOffset + sub)) {
                    return STATUS_NOT_SUPPORTED;
                }
            }
        } else {
            ULONG slotOffset = i;
            ULONG slot = startSlot + slotOffset;
            if (isKernelL1 && slot >= 1u && slot < 4u) {
                if (entry->Valid && !entry->Zero) return STATUS_CONFLICTING_ADDRESSES;
                entries[slotOffset] = 0;
                continue;
            }
            ULONGLONG physical = 0;
            if (entry->Valid) {
                if (entry->Zero) {
                    physical = (p->PageTableLevel == 0) ? a->Memory.ZeroPagePhys
                             : (p->PageTableLevel == 1) ? a->Memory.ZeroL0Phys
                             : (p->PageTableLevel == 2) ? a->Memory.ZeroL1Phys
                                                        : a->Memory.ZeroL2Phys;
                    InterlockedIncrement(&a->SchedZeroPteCnt);
                } else {
                    ULONGLONG pfn = entry->PageAddress;
                    if (pfn >> 32) return STATUS_NOT_SUPPORTED;
                    NTSTATUS status = QcdxPhysicalAddress(a, (ULONG)entry->Segment, pfn << 12, &physical);
                    if (!NT_SUCCESS(status)) return status;
                }
            }
            if (!QcdxGpuPte(entry, p->PageTableLevel, physical, useLlcc, FALSE, entries + slotOffset)) {
                return STATUS_NOT_SUPPORTED;
            }
            if (isL0Root && slot == 0u) {
                l0Slot0Touched = TRUE;
                l0Slot0NewL1Phys = (entry->Valid && !entry->Zero) ? physical : 0ULL;
            }
        }
    }

    ULONGLONG kernelL0Entry = 0ULL;
    PULONGLONG kernelL1 = NULL;
    BOOLEAN deferKernelInject = FALSE;
    if (needMappingLock) {
        KeWaitForSingleObject(&a->Hardware.MappingLock, Executive, KernelMode, FALSE, NULL);
        NTSTATUS kst = QcdxGetKernelTablesLocked(a, &kernelL0Entry, &kernelL1);
        if (!NT_SUCCESS(kst)) {
            if (kst == STATUS_DEVICE_NOT_READY &&
                (InterlockedCompareExchange(&a->GmuSlumbered, 0, 0) != 0 || !a->Hardware.Online)) {
                /* GPU is in display-off GMU Slumber (or mid-reset): kernel Vm[0].Tables are
                 * temporarily freed. Write user PTEs cleanly and defer kernel L0/L1 injection
                 * until QcdxWorker wakes GMU and runs QcdxCopyKernelMappings before submit. */
                deferKernelInject = TRUE;
                InterlockedExchange(&a->PendingTlbFlush, 1);
                if (process) InterlockedExchange(&process->KernelMappedGen, 0);
            } else {
                KeReleaseMutex(&a->Hardware.MappingLock, FALSE);
                return kst;
            }
        }
        if (!deferKernelInject && isL0Root && l0Slot0Touched && l0Slot0NewL1Phys) {
            NTSTATUS ist = QcdxInjectKernelL1Locked(a, l0Slot0NewL1Phys, kernelL1);
            if (!NT_SUCCESS(ist)) {
                KeReleaseMutex(&a->Hardware.MappingLock, FALSE);
                return ist;
            }
        }
    }
    KeMemoryBarrier();
    volatile ULONGLONG *table = (PULONGLONG)p->PageTableAddress.CpuVirtual;
    ULONG flushStart = startSlot;
    ULONG flushEnd = startSlot + totalSlots;
    if (!p->Flags.Use64KBPages && p->PageTableLevel == 0) {
        ULONG firstGroup = startSlot & ~15u;
        ULONG lastGroup = (startSlot + totalSlots - 1u) & ~15u;
        flushStart = firstGroup;
        flushEnd = lastGroup + 16u;
        if (flushEnd > 512u) flushEnd = 512u;
        for (ULONG grp = firstGroup; grp <= lastGroup; grp += 16u) {
            if (grp < startSlot || grp + 16u > startSlot + totalSlots) {
                for (ULONG g = grp; g < grp + 16u; g++) {
                    if (g < startSlot || g >= startSlot + totalSlots) {
                        table[g] &= ~0x0010000000000000ULL;
                    }
                }
            }
        }
    }
    for (ULONG s = 0; s < totalSlots; s++) {
        ULONG slot = startSlot + s;
        if (isKernelL1 && slot >= 1u && slot < 4u) {
            table[slot] = deferKernelInject ? 0ULL : kernelL1[slot];
        } else if (isL0Root && slot == 0u && !l0Slot0NewL1Phys) {
            table[slot] = deferKernelInject ? 0ULL : kernelL0Entry;
        } else {
            table[slot] = entries[s];
        }
    }
    if (isL0Root && l0Slot0Touched) {
        process->UserLowL1Phys = l0Slot0NewL1Phys;
    }
    KeMemoryBarrier();
    QcdxFlushPageTableRange(a, p->PageTableAddress.CpuVirtual, flushStart, flushEnd - flushStart, FALSE);
    if (needMappingLock) KeReleaseMutex(&a->Hardware.MappingLock, FALSE);

    if (p->PageTableLevel == 0 && p->hAllocation && a->EnableIrisVpu >= 2u) {
        KIRQL oldIrql;
        KeAcquireSpinLock(&a->VideoAllocLock, &oldIrql);
        if (QcdxIsTrackedVideoAllocLocked(a, p->hAllocation)) {
            QCDX_ALLOCATION *valloc = (QCDX_ALLOCATION *)p->hAllocation;
            if (p->FirstPteVirtualAddress && p->FirstPteVirtualAddress >= p->AllocationOffsetInBytes) {
                valloc->MappedGpuVa = p->FirstPteVirtualAddress - p->AllocationOffsetInBytes;
            }
            if (process && process->Root) {
                valloc->MappedRoot = process->Root;
            }
            if (valloc->VideoPfns) {
                SIZE_T basePg = (SIZE_T)(p->AllocationOffsetInBytes / PAGE_SIZE);
                for (ULONG s = 0; s < totalSlots; s++) {
                    if (basePg + s >= valloc->VideoPageCount) break;
                    ULONGLONG phys = ((entries[s] & 3ULL) == 3ULL) ? (entries[s] & 0xFFFFFFFF000ULL) : 0ULL;
                    if (phys == a->Memory.ZeroPagePhys) phys = 0ULL;
                    valloc->VideoPfns[basePg + s] = (PFN_NUMBER)(phys >> 12);
                }
            }
        }
        KeReleaseSpinLock(&a->VideoAllocLock, oldIrql);
    }
    return STATUS_SUCCESS;
}

static BOOLEAN PageTableHasExistingValidPte(const QCDX_ADAPTER *a, const DXGK_BUILDPAGINGBUFFER_UPDATEPAGETABLE *p) {
    ULONG stride = p->Flags.Use64KBPages ? 16u : 1u;
    ULONG rootLevel = QcdxRootPtLevel(a);
    if (p->UpdateMode != DXGK_PAGETABLEUPDATE_CPU_VIRTUAL || !p->PageTableAddress.CpuVirtual ||
        ((ULONG_PTR)p->PageTableAddress.CpuVirtual & 4095) || p->PageTableLevel > rootLevel ||
        !p->NumPageTableEntries || p->StartIndex >= (512u / stride) ||
        p->NumPageTableEntries > (512u / stride) - p->StartIndex) {
        return FALSE;
    }
    QCDX_PROCESS *process = p->hProcess;
    BOOLEAN isKernelL1 = process && !process->System && p->PageTableLevel == 2u &&
                         (!QcdxVa48Active(a) ||
                          (process->UserLowL1Phys &&
                           (ULONGLONG)MmGetPhysicalAddress(p->PageTableAddress.CpuVirtual).QuadPart == process->UserLowL1Phys));
    const volatile ULONGLONG *table = (const volatile ULONGLONG *)p->PageTableAddress.CpuVirtual;
    ULONG startSlot = p->StartIndex * stride;
    ULONG totalSlots = p->NumPageTableEntries * stride;
    for (ULONG s = 0; s < totalSlots; s++) {
        ULONG slot = startSlot + s;
        if (isKernelL1 && slot >= 1u && slot < 4u) continue;
        if ((table[slot] & 3ULL) == 3ULL) return TRUE;
    }
    return FALSE;
}

static BOOLEAN PageTableBreaksContig64k(const DXGK_BUILDPAGINGBUFFER_UPDATEPAGETABLE *p) {
    if (p->Flags.Use64KBPages || p->PageTableLevel != 0 ||
        p->UpdateMode != DXGK_PAGETABLEUPDATE_CPU_VIRTUAL || !p->PageTableAddress.CpuVirtual ||
        ((ULONG_PTR)p->PageTableAddress.CpuVirtual & 4095) ||
        !p->NumPageTableEntries || p->StartIndex >= 512u ||
        p->NumPageTableEntries > 512u - p->StartIndex) {
        return FALSE;
    }
    const volatile ULONGLONG *table = (const volatile ULONGLONG *)p->PageTableAddress.CpuVirtual;
    ULONG startSlot = p->StartIndex;
    ULONG totalSlots = p->NumPageTableEntries;
    ULONG firstGroup = startSlot & ~15u;
    ULONG lastGroup = (startSlot + totalSlots - 1u) & ~15u;
    for (ULONG grp = firstGroup; grp <= lastGroup; grp += 16u) {
        if (grp < startSlot || grp + 16u > startSlot + totalSlots) {
            for (ULONG g = grp; g < grp + 16u; g++) {
                if (g < startSlot || g >= startSlot + totalSlots) {
                    if (table[g] & 0x0010000000000000ULL) return TRUE;
                }
            }
        }
    }
    return FALSE;
}

static NTSTATUS UpdatePageTable(QCDX_ADAPTER *a, const DXGK_BUILDPAGINGBUFFER_UPDATEPAGETABLE *p) {
    InterlockedIncrement(&a->SchedUpdatePtCnt);
    BOOLEAN replacing = PageTableHasExistingValidPte(a, p);
    BOOLEAN breakingContig = PageTableBreaksContig64k(p);
    if (replacing) InterlockedIncrement(&a->SchedUpdatePtReplaceCnt);
    /*
     * Under WDDM 2.x DXGK_PAGETABLEUPDATE_CPU_VIRTUAL, dxgmms2 guarantees all GPU
     * references to any VA being unmapped/overwritten have retired before invoking
     * DxgkDdiBuildPagingBuffer(UPDATE_PAGE_TABLE). Only drain GPU if breaking an active
     * 64KB ARMv8 PTE_CONT group (Break-Before-Make for live sibling 4KB pages).
     */
    if (breakingContig) QcdxWaitGpuIdleForUnmap(a);
    BOOLEAN needFlush = replacing || breakingContig;
    if (needFlush) InterlockedIncrement(&a->TlbInFlight);
    QCDX_PROCESS *process = p->hProcess;
    if (process) KeWaitForSingleObject(&process->Lock, Executive, KernelMode, FALSE, NULL);
    NTSTATUS status = UpdatePageTableLocked(a, p);
    if (NT_SUCCESS(status) && process && p->PageTableLevel == QcdxRootPtLevel(a)) {
        ULONGLONG physical = MmGetPhysicalAddress(p->PageTableAddress.CpuVirtual).QuadPart;
        if (process->System) {
            InterlockedExchange64((volatile LONG64 *)&process->Root, (LONG64)physical);
            QCDX_PROCESS *pagingProc = (QCDX_PROCESS *)InterlockedCompareExchangePointer(
                (PVOID volatile *)&a->PagingProcess, NULL, NULL);
            if (pagingProc == process) {
                InterlockedExchange64((volatile LONG64 *)&a->PagingRoot, (LONG64)physical);
            } else if (!pagingProc) {
                /* Bootstrap PagingRoot once before Paging Context binds PagingProcess;
                   never allow secondary SystemProcess instances to clobber it. */
                InterlockedCompareExchange64((volatile LONG64 *)&a->PagingRoot, (LONG64)physical, 0);
            }
        } else if (p->Flags.InitialUpdate || !process->Root) {
            process->Root = physical;
        }
    }
    if (process) KeReleaseMutex(&process->Lock, FALSE);
    if (needFlush) {
        if (NT_SUCCESS(status)) {
            ULONGLONG flushVa = 0ULL;
            ULONGLONG flushBytes = 0ULL;
            if (!breakingContig && p->PageTableLevel == 0 && p->FirstPteVirtualAddress) {
                ULONGLONG pageSize = p->Flags.Use64KBPages ? 65536ULL : 4096ULL;
                flushVa = p->FirstPteVirtualAddress;
                flushBytes = (ULONGLONG)p->NumPageTableEntries * pageSize;
            }
            InterlockedIncrement(&a->SchedTlbFlushCnt);
            if (InterlockedCompareExchange(&a->GmuSlumbered, 0, 0) != 0 || !a->Hardware.Online) {
                InterlockedExchange(&a->PendingTlbFlush, 1);
            } else {
                (VOID)GpuFlushVaRange(&a->Hardware, 0, flushVa, flushBytes);
            }
        }
        InterlockedDecrement(&a->TlbInFlight);
    }
    return status;
}

static NTSTATUS CopyPageTableEntries(QCDX_ADAPTER *a, const DXGK_BUILDPAGINGBUFFER_COPYPAGETABLEENTRIES *p) {
    if (!a || !p) return STATUS_INVALID_PARAMETER;
    if (!p->NumRanges) return STATUS_SUCCESS;
    if (!p->pRanges) return STATUS_INVALID_PARAMETER;

    BOOLEAN anyReplaced = FALSE;
    BOOLEAN anyBrokeContig = FALSE;
    for (UINT r = 0u; r < p->NumRanges; r++) {
        const DXGK_BUILDPAGINGBUFFER_COPY_RANGE *rng = &p->pRanges[r];
        if (!rng->SrcPageTableAddress || !rng->DstPageTableAddress ||
            (rng->SrcPageTableAddress & 4095ULL) || (rng->DstPageTableAddress & 4095ULL)) {
            return STATUS_INVALID_PARAMETER;
        }
        int replaced = 0, brokeContig = 0;
        if (!QcdxCopyPteRangePure((const uint64_t *)(ULONG_PTR)rng->SrcPageTableAddress,
                                  rng->SrcStartPteIndex,
                                  (uint64_t *)(ULONG_PTR)rng->DstPageTableAddress,
                                  rng->DstStartPteIndex,
                                  rng->NumPageTableEntries,
                                  0, &replaced, &brokeContig)) {
            return STATUS_INVALID_PARAMETER;
        }
        if (replaced) anyReplaced = TRUE;
        if (brokeContig) anyBrokeContig = TRUE;
    }

    /* Break-Before-Make if any copy range partially splits an active ARMv8 64KB PTE_CONT group. */
    if (anyBrokeContig) QcdxWaitGpuIdleForUnmap(a);
    BOOLEAN needFlush = (anyReplaced || anyBrokeContig) ? TRUE : FALSE;
    if (needFlush) InterlockedIncrement(&a->TlbInFlight);

    KeMemoryBarrier();
    ULONG totalEntries = 0u;
    for (UINT r = 0u; r < p->NumRanges; r++) {
        const DXGK_BUILDPAGINGBUFFER_COPY_RANGE *rng = &p->pRanges[r];
        (VOID)QcdxCopyPteRangePure((const uint64_t *)(ULONG_PTR)rng->SrcPageTableAddress,
                                   rng->SrcStartPteIndex,
                                   (uint64_t *)(ULONG_PTR)rng->DstPageTableAddress,
                                   rng->DstStartPteIndex,
                                   rng->NumPageTableEntries,
                                   1, NULL, NULL);
        KeMemoryBarrier();
        if (rng->NumPageTableEntries > 0u) {
            ULONG cStart = rng->DstStartPteIndex & ~15u;
            ULONG cEnd = ((rng->DstStartPteIndex + rng->NumPageTableEntries - 1u) & ~15u) + 16u;
            if (cEnd > 512u) cEnd = 512u;
            QcdxFlushPageTableRange(a, (PVOID)(ULONG_PTR)rng->DstPageTableAddress, cStart, cEnd - cStart, FALSE);
        }
        totalEntries += rng->NumPageTableEntries;
    }

    if (needFlush) {
        InterlockedIncrement(&a->SchedTlbFlushCnt);
        if (InterlockedCompareExchange(&a->GmuSlumbered, 0, 0) != 0 || !a->Hardware.Online) {
            InterlockedExchange(&a->PendingTlbFlush, 1);
        } else {
            (VOID)GpuFlushVaRange(&a->Hardware, 0, 0ULL, 0ULL);
        }
        InterlockedDecrement(&a->TlbInFlight);
    }

    InterlockedIncrement(&a->SchedCopyPtCnt);
    if (totalEntries) {
        InterlockedExchangeAdd(&a->SchedCopyPtEntries, (LONG)totalEntries);
    }
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxValidateUpdateAllocationProperty(HANDLE adapter,
                                                       const DXGKARG_VALIDATEUPDATEALLOCPROPERTY *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p || !p->hAllocation) return STATUS_INVALID_PARAMETER;
    InterlockedIncrement(&a->SchedValAllocPropCnt);

    if (p->PropertyMaskValue & ~7u) {
        return STATUS_NOT_SUPPORTED;
    }

    QCDX_ALLOCATION *alloc = (QCDX_ALLOCATION *)p->hAllocation;
    BOOLEAN isSeg1Primary = (alloc->SegmentId == 1u && (alloc->Info.allocFlags & 3u) != 0u);

    if (p->SetAccessedPhysically) {
        if (!p->Flags.AccessedPhysically && isSeg1Primary) {
            return STATUS_NOT_SUPPORTED;
        }
    }
    if (p->SetSupportedSegmentSet) {
        if (!p->SupportedSegmentSet || (p->SupportedSegmentSet & ~3u) != 0u) {
            return STATUS_INVALID_PARAMETER;
        }
        if (isSeg1Primary && !(p->SupportedSegmentSet & 1u)) {
            return STATUS_NOT_SUPPORTED;
        }
    }
    if (p->SetPreferredSegment) {
        ULONG prefVal = p->PreferredSegment.Value;
        for (ULONG idx = 0u; idx < 5u; idx++) {
            ULONG segId = (prefVal >> (idx * 5u)) & 0x1Fu;
            if (segId > 2u) {
                return STATUS_INVALID_PARAMETER;
            }
        }
    }
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxBuildPagingBuffer(HANDLE adapter, DXGKARG_BUILDPAGINGBUFFER *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p) return STATUS_INVALID_PARAMETER;

    if (p->Operation == DXGK_OPERATION_UPDATE_PAGE_TABLE && !p->pDmaBuffer) {
        return UpdatePageTable(a, &p->UpdatePageTable);
    }
    if (p->Operation == DXGK_OPERATION_COPY_PAGE_TABLE_ENTRIES && !p->pDmaBuffer) {
        return CopyPageTableEntries(a, &p->CopyPageTableEntries);
    }
    if (p->Operation == DXGK_OPERATION_NOTIFY_FENCE_RESIDENCY && !p->pDmaBuffer) {
        return QcdxNotifyNativeFenceResidency(a, &p->NotifyFenceResidency);
    }
    if (p->DmaSize < sizeof(ULONG)) return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
    if (p->DmaBufferPrivateDataSize < sizeof(QCDX_DMA)) return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;

    QCDX_DMA *dma = p->pDmaBufferPrivateData;
    RtlZeroMemory(dma, sizeof(*dma));

    if (p->Operation == DXGK_OPERATION_UPDATE_PAGE_TABLE) {
        NTSTATUS status = UpdatePageTable(a, &p->UpdatePageTable);
        if (!NT_SUCCESS(status)) return status;
    } else if (p->Operation == DXGK_OPERATION_COPY_PAGE_TABLE_ENTRIES) {
        NTSTATUS status = CopyPageTableEntries(a, &p->CopyPageTableEntries);
        if (!NT_SUCCESS(status)) return status;
        dma->Operation = QcdxDmaNop;
    } else if (p->Operation == DXGK_OPERATION_FLUSH_TLB) {
        /*
         * UpdatePageTable synchronously executes GpuFlushVaRange (TLBIVA/TLBIASID + TLBSYNC)
         * whenever any previously-valid PTE is replaced or unmapped, and ARMv8 SMMUv2 never
         * caches invalid PTEs (InvalidTlbEntriesNotCached = 1). Skip redundant back-to-back
         * FLUSH_TLB unless another UpdatePageTable is in flight or non-flushed mappings changed.
         */
        if (InterlockedCompareExchange(&a->TlbInFlight, 0, 0) != 0 ||
            InterlockedExchange(&a->TlbDirtyNonFlushed, 0) != 0) {
            InterlockedIncrement(&a->SchedTlbFlushCnt);
            if (InterlockedCompareExchange(&a->GmuSlumbered, 0, 0) != 0 || !a->Hardware.Online) {
                InterlockedExchange(&a->PendingTlbFlush, 1);
            } else {
                ULONGLONG startVa = p->FlushTlb.StartVirtualAddress;
                ULONGLONG endVa = p->FlushTlb.EndVirtualAddress;
                ULONGLONG bytes = (endVa > startVa) ? (endVa - startVa) : 0ULL;
                NTSTATUS status = GpuFlushVaRange(&a->Hardware, 0, startVa, bytes);
                if (status == STATUS_DEVICE_NOT_READY &&
                    (InterlockedCompareExchange(&a->GmuSlumbered, 0, 0) != 0 || !a->Hardware.Online)) {
                    InterlockedExchange(&a->PendingTlbFlush, 1);
                } else if (!NT_SUCCESS(status)) {
                    return status;
                }
            }
        }
        dma->Operation = QcdxDmaNop;
    } else if (p->Operation == DXGK_OPERATION_MAP_APERTURE_SEGMENT) {
        if (p->MapApertureSegment.SegmentId != 2) return STATUS_INVALID_PARAMETER;
        NTSTATUS status = QcdxSharedMap(a, p->MapApertureSegment.OffsetInPages, p->MapApertureSegment.NumberOfPages,
                                        p->MapApertureSegment.pMdl, p->MapApertureSegment.MdlOffset);
        if (!NT_SUCCESS(status)) return status;
        if (p->MapApertureSegment.hAllocation && a->EnableIrisVpu >= 2u) {
            KIRQL oldIrql;
            KeAcquireSpinLock(&a->VideoAllocLock, &oldIrql);
            if (QcdxIsTrackedVideoAllocLocked(a, p->MapApertureSegment.hAllocation)) {
                QCDX_ALLOCATION *allocation = (QCDX_ALLOCATION *)p->MapApertureSegment.hAllocation;
                allocation->Resident.SegmentId = 2u;
                allocation->Resident.SegmentOffset = (ULONGLONG)p->MapApertureSegment.OffsetInPages * PAGE_SIZE;
                if (allocation->VideoPfns && p->MapApertureSegment.pMdl) {
                    PPFN_NUMBER srcPfns = MmGetMdlPfnArray(p->MapApertureSegment.pMdl);
                    SIZE_T cnt = p->MapApertureSegment.NumberOfPages;
                    if (cnt > allocation->VideoPageCount) cnt = allocation->VideoPageCount;
                    for (SIZE_T k = 0; k < cnt; k++) {
                        allocation->VideoPfns[k] = srcPfns[p->MapApertureSegment.MdlOffset + k];
                    }
                }
            }
            KeReleaseSpinLock(&a->VideoAllocLock, oldIrql);
        }
    } else if (p->Operation == DXGK_OPERATION_UNMAP_APERTURE_SEGMENT) {
        if (p->UnmapApertureSegment.SegmentId != 2) return STATUS_INVALID_PARAMETER;
        /*
         * Under WDDM 2.x/3.2 GpuMmu (GpuMmuSupported = 1), dxgmms2 unmaps and flushes all
         * GPU VA PTEs via UPDATE_PAGE_TABLE after retiring GPU references before invoking
         * UNMAP_APERTURE_SEGMENT. QcdxSharedUnmap only clears the CPU-side Segment 2 PFN
         * lookup table (never GPU hardware page tables), so draining all 4 GPU rings here
         * only blocks the WDDM Paging thread and causes severe Paging spikes during display
         * switches / capture setup / texture churn.
         */
        if (p->UnmapApertureSegment.hAllocation && a->EnableIrisVpu >= 2u) {
            KIRQL oldIrql;
            KeAcquireSpinLock(&a->VideoAllocLock, &oldIrql);
            if (QcdxIsTrackedVideoAllocLocked(a, p->UnmapApertureSegment.hAllocation)) {
                QCDX_ALLOCATION *allocation = (QCDX_ALLOCATION *)p->UnmapApertureSegment.hAllocation;
                RtlZeroMemory(&allocation->Resident, sizeof(allocation->Resident));
            }
            KeReleaseSpinLock(&a->VideoAllocLock, oldIrql);
        }
        NTSTATUS status = QcdxSharedUnmap(a, p->UnmapApertureSegment.OffsetInPages, p->UnmapApertureSegment.NumberOfPages);
        if (!NT_SUCCESS(status)) return status;
    } else if (p->Operation == DXGK_OPERATION_NOTIFY_RESIDENCY) {
        QCDX_ALLOCATION *allocation = p->NotifyResidency.hAllocation;
        if (!allocation) return STATUS_INVALID_PARAMETER;
        if (allocation->VideoTracked) {
            KIRQL oldIrql;
            KeAcquireSpinLock(&a->VideoAllocLock, &oldIrql);
            if (p->NotifyResidency.Resident) allocation->Resident = p->NotifyResidency.PhysicalAddress;
            else RtlZeroMemory(&allocation->Resident, sizeof(allocation->Resident));
            KeReleaseSpinLock(&a->VideoAllocLock, oldIrql);
        } else {
            if (p->NotifyResidency.Resident) allocation->Resident = p->NotifyResidency.PhysicalAddress;
            else RtlZeroMemory(&allocation->Resident, sizeof(allocation->Resident));
        }
    } else if (p->Operation == DXGK_OPERATION_VIRTUAL_FILL) {
        QCDX_ALLOCATION *allocation = p->FillVirtual.hAllocation;
        ULONGLONG offset = p->FillVirtual.AllocationOffsetInBytes;
        ULONGLONG bytes = p->FillVirtual.FillSizeInBytes;
        ULONGLONG allocBytes = allocation ? allocation->AlignedSize : 0;
        if (!bytes || bytes > MAXULONG || ((offset | bytes | p->FillVirtual.DestinationVirtualAddress) & 3) ||
            (allocation && (offset > allocBytes || bytes > allocBytes - offset))) {
            return STATUS_INVALID_PARAMETER;
        }
        if (bytes > QCDX_MAX_MDL_BYTES) {
            dma->Operation = QcdxDmaChunkedFill;
            dma->Bytes = (ULONG)bytes;
            dma->ChunkFillValue = p->FillVirtual.FillPattern;
            dma->ChunkDstKind = QCDX_PAGING_VIRTUAL;
            dma->ChunkDstAddr = p->FillVirtual.DestinationVirtualAddress;
        } else {
            dma->Operation = QcdxDmaFill;
            dma->Bytes = (ULONG)bytes;
            dma->Value = p->FillVirtual.FillPattern;
            NTSTATUS status = MapVirtualCpu(a, p->FillVirtual.DestinationVirtualAddress, (SIZE_T)bytes,
                                            &dma->Destination, &dma->DestinationMdl);
            if (!NT_SUCCESS(status)) return status;
        }
    } else if (p->Operation == DXGK_OPERATION_VIRTUAL_TRANSFER) {
        const DXGK_BUILDPAGINGBUFFER_TRANSFERVIRTUAL *v = &p->TransferVirtual;
        QCDX_ALLOCATION *allocation = v->hAllocation;
        ULONGLONG allocBytes = allocation ? allocation->AlignedSize : 0;
        if (!v->TransferSizeInBytes || v->TransferSizeInBytes > MAXULONG ||
            (allocation && (v->AllocationOffsetInBytes > allocBytes || v->TransferSizeInBytes > allocBytes - v->AllocationOffsetInBytes))) {
            return STATUS_INVALID_PARAMETER;
        }
        if (v->TransferSizeInBytes > QCDX_MAX_MDL_BYTES) {
            dma->Operation = QcdxDmaChunkedTransfer;
            dma->Bytes = (ULONG)v->TransferSizeInBytes;
            dma->ChunkSrcKind = QCDX_PAGING_VIRTUAL;
            dma->ChunkSrcAddr = v->SourceVirtualAddress;
            dma->ChunkDstKind = QCDX_PAGING_VIRTUAL;
            dma->ChunkDstAddr = v->DestinationVirtualAddress;
        } else {
            dma->Operation = QcdxDmaTransfer;
            dma->Bytes = (ULONG)v->TransferSizeInBytes;
            NTSTATUS status = MapVirtualCpu(a, v->SourceVirtualAddress, dma->Bytes, &dma->Source, &dma->SourceMdl);
            if (NT_SUCCESS(status)) {
                status = MapVirtualCpu(a, v->DestinationVirtualAddress, dma->Bytes, &dma->Destination, &dma->DestinationMdl);
            }
            if (!NT_SUCCESS(status)) {
                QcdxReleaseMappings(dma);
                return status;
            }
        }
    } else if (p->Operation == DXGK_OPERATION_SIGNAL_MONITORED_FENCE) {
        if (p->SignalMonitoredFence.MonitoredFenceGpuVa & 7ULL) return STATUS_INVALID_PARAMETER;
        dma->Operation = QcdxDmaSignalFence;
        dma->MonitoredFenceValue = p->SignalMonitoredFence.MonitoredFenceValue;
        NTSTATUS status = MapVirtualCpu(a, p->SignalMonitoredFence.MonitoredFenceGpuVa, 8,
                                        &dma->Destination, &dma->DestinationMdl);
        if (!NT_SUCCESS(status)) return status;
    } else if (p->Operation == DXGK_OPERATION_DISCARD_CONTENT) {
        dma->Operation = QcdxDmaNop;
    } else if (p->Operation == DXGK_OPERATION_FILL) {
        if (p->Fill.FillSize > MAXULONG || (p->Fill.FillSize & 3)) return STATUS_INVALID_PARAMETER;
        if (p->Fill.FillSize > QCDX_MAX_MDL_BYTES && p->Fill.Destination.SegmentId == 2) {
            dma->Operation = QcdxDmaChunkedFill;
            dma->Bytes = (ULONG)p->Fill.FillSize;
            dma->ChunkFillValue = p->Fill.FillPattern;
            dma->ChunkDstKind = QCDX_PAGING_SEG2;
            dma->ChunkDstAddr = p->Fill.Destination.SegmentAddress.QuadPart;
        } else {
            dma->Operation = QcdxDmaFill;
            dma->Bytes = (ULONG)p->Fill.FillSize;
            dma->Value = p->Fill.FillPattern;
            if (p->Fill.Destination.SegmentId == 1) {
                dma->Destination = SegmentCpu(a, p->Fill.Destination.SegmentAddress.QuadPart, dma->Bytes);
            } else if (p->Fill.Destination.SegmentId == 2) {
                NTSTATUS status = QcdxMapSharedCpu(a, p->Fill.Destination.SegmentAddress.QuadPart, dma->Bytes,
                                                   &dma->Destination, &dma->DestinationMdl);
                if (!NT_SUCCESS(status)) return status;
            }
            if (!dma->Destination) return STATUS_INVALID_PARAMETER;
        }
    } else if (p->Operation == DXGK_OPERATION_TRANSFER) {
        if (p->Transfer.TransferSize > MAXULONG) return STATUS_INVALID_PARAMETER;
        ULONGLONG allocationOffset = p->Transfer.TransferOffset;
        ULONGLONG source = p->Transfer.Source.SegmentAddress.QuadPart;
        ULONGLONG destination = p->Transfer.Destination.SegmentAddress.QuadPart;
        if ((p->Transfer.Source.SegmentId && source > ~(ULONGLONG)0 - allocationOffset) ||
            (p->Transfer.Destination.SegmentId && destination > ~(ULONGLONG)0 - allocationOffset)) {
            return STATUS_INVALID_PARAMETER;
        }
        if (p->Transfer.TransferSize > QCDX_MAX_MDL_BYTES) {
            dma->Operation = QcdxDmaChunkedTransfer;
            dma->Bytes = (ULONG)p->Transfer.TransferSize;
            if (p->Transfer.Source.SegmentId == 1) {
                dma->ChunkSrcKind = QCDX_PAGING_SEG1;
                dma->ChunkSrcAddr = source + allocationOffset;
            } else if (p->Transfer.Source.SegmentId == 2) {
                dma->ChunkSrcKind = QCDX_PAGING_SEG2;
                dma->ChunkSrcAddr = source + allocationOffset;
            } else if (p->Transfer.Source.SegmentId == 0) {
                PMDL mdl = p->Transfer.Source.pMdl;
                SIZE_T offset = (SIZE_T)p->Transfer.MdlOffset * PAGE_SIZE;
                if (!mdl || offset > MmGetMdlByteCount(mdl) || dma->Bytes > MmGetMdlByteCount(mdl) - offset) {
                    return STATUS_INVALID_PARAMETER;
                }
                dma->ChunkSrcKind = QCDX_PAGING_MDL;
                dma->ChunkSrcMdl = mdl;
                dma->ChunkSrcMdlOff = offset;
            } else {
                return STATUS_INVALID_PARAMETER;
            }
            if (p->Transfer.Destination.SegmentId == 1) {
                dma->ChunkDstKind = QCDX_PAGING_SEG1;
                dma->ChunkDstAddr = destination + allocationOffset;
            } else if (p->Transfer.Destination.SegmentId == 2) {
                dma->ChunkDstKind = QCDX_PAGING_SEG2;
                dma->ChunkDstAddr = destination + allocationOffset;
            } else if (p->Transfer.Destination.SegmentId == 0) {
                PMDL mdl = p->Transfer.Destination.pMdl;
                SIZE_T offset = (SIZE_T)p->Transfer.MdlOffset * PAGE_SIZE;
                if (!mdl || offset > MmGetMdlByteCount(mdl) || dma->Bytes > MmGetMdlByteCount(mdl) - offset) {
                    return STATUS_INVALID_PARAMETER;
                }
                dma->ChunkDstKind = QCDX_PAGING_MDL;
                dma->ChunkDstMdl = mdl;
                dma->ChunkDstMdlOff = offset;
            } else {
                return STATUS_INVALID_PARAMETER;
            }
        } else {
            dma->Operation = QcdxDmaTransfer;
            dma->Bytes = (ULONG)p->Transfer.TransferSize;
            if (p->Transfer.Source.SegmentId == 1) {
                dma->Source = SegmentCpu(a, source + allocationOffset, dma->Bytes);
            } else if (p->Transfer.Source.SegmentId == 2) {
                NTSTATUS status = QcdxMapSharedCpu(a, source + allocationOffset, dma->Bytes, &dma->Source, &dma->SourceMdl);
                if (!NT_SUCCESS(status)) return status;
            } else if (p->Transfer.Source.SegmentId == 0) {
                PMDL mdl = p->Transfer.Source.pMdl;
                SIZE_T offset = (SIZE_T)p->Transfer.MdlOffset * PAGE_SIZE;
                if (!mdl || offset > MmGetMdlByteCount(mdl) || dma->Bytes > MmGetMdlByteCount(mdl) - offset) {
                    return STATUS_INVALID_PARAMETER;
                }
                PUCHAR map = MmGetSystemAddressForMdlSafe(mdl, NormalPagePriority | MdlMappingNoExecute);
                if (map) dma->Source = map + offset;
            }

            if (p->Transfer.Destination.SegmentId == 1) {
                dma->Destination = SegmentCpu(a, destination + allocationOffset, dma->Bytes);
            } else if (p->Transfer.Destination.SegmentId == 2) {
                NTSTATUS status = QcdxMapSharedCpu(a, destination + allocationOffset, dma->Bytes,
                                                   &dma->Destination, &dma->DestinationMdl);
                if (!NT_SUCCESS(status)) {
                    QcdxReleaseMappings(dma);
                    return status;
                }
            } else if (p->Transfer.Destination.SegmentId == 0) {
                PMDL mdl = p->Transfer.Destination.pMdl;
                SIZE_T offset = (SIZE_T)p->Transfer.MdlOffset * PAGE_SIZE;
                if (!mdl || offset > MmGetMdlByteCount(mdl) || dma->Bytes > MmGetMdlByteCount(mdl) - offset) {
                    QcdxReleaseMappings(dma);
                    return STATUS_INVALID_PARAMETER;
                }
                PUCHAR map = MmGetSystemAddressForMdlSafe(mdl, NormalPagePriority | MdlMappingNoExecute);
                if (map) dma->Destination = map + offset;
            }

            if (!dma->Source || !dma->Destination) {
                QcdxReleaseMappings(dma);
                return STATUS_INVALID_PARAMETER;
            }
        }
    } else if (p->Operation == DXGK_OPERATION_NOTIFY_FENCE_RESIDENCY) {
        NTSTATUS status = QcdxNotifyNativeFenceResidency(a, &p->NotifyFenceResidency);
        if (!NT_SUCCESS(status)) {
            return status;
        }
        dma->Operation = QcdxDmaNop;
    } else {
        /*
         * Match official qcdxkm8480.sys (0x140711ccc -> 0x140712700): complete optional
         * advisory paging operations (e.g. INIT_CONTEXT_RESOURCE / UPDATE_CONTEXT_ALLOCATION)
         * as a DMA NOP instead of returning STATUS_NOT_SUPPORTED (which triggers VidMm 0x10E/0xB).
         */
        QcdxTraceRecord(a, 0xE9u, (uint32_t)p->Operation, 0u, 0u, STATUS_SUCCESS);
        dma->Operation = QcdxDmaNop;
    }

    *(PULONG)p->pDmaBuffer = 0;
    p->pDmaBuffer = (PUCHAR)p->pDmaBuffer + sizeof(ULONG);
    p->pDmaBufferPrivateData = (PUCHAR)p->pDmaBufferPrivateData + sizeof(*dma);
    return STATUS_SUCCESS;
}

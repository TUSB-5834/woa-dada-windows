#pragma once
#define DXGKDDI_INTERFACE_VERSION 0xE003
#include "../gpu.h"
#include <dispmprt.h>
#include <ntstrsafe.h>
#include "qcdx_abi.h"
#include "memory-layout.h"
#include "fence-order.h"

#define QCDX_TAG 'XDCQ'
#define QCDX_NODE_COUNT 2u
#define QCDX_QUEUE_DEPTH 64u
#define QCDX_MAX_IBS 64u
#define QCDX_DMA_BYTES 0x4000u

#define QCDX_SEGMENT_ADDRESS 0x70000000ULL
#define QCDX_COMMAND_ADDRESS (QCDX_SEGMENT_ADDRESS + A830_SEGMENT_BYTES)
#define QCDX_SHARED_ADDRESS  A830_SHARED_ADDRESS
#define QCDX_USER_VA_BASE    0x100000000ULL
#define QCDX_USER_VA_END     0x8000000000ULL /* 39-bit SMMUv2 VA */

#define QCDX_MINIPORT_RESERVED_ADDR_BASE 0x40000000ULL
#define QCDX_MINIPORT_RESERVED_ADDR_SIZE 0xC0000000ULL

typedef struct QCDX_ADAPTER QCDX_ADAPTER;
typedef struct QCDX_CONTEXT QCDX_CONTEXT;
typedef struct QCDX_ALLOCATION QCDX_ALLOCATION;
typedef struct QCDX_SHARED_BLOCK QCDX_SHARED_BLOCK;

typedef struct {
    PEPROCESS Owner;
    ULONGLONG Root;
    KMUTEX Lock;
    BOOLEAN Reserved;
    BOOLEAN System;
} QCDX_PROCESS;

typedef struct {
    KMUTEX Lock;
    ULONGLONG Bytes;
    SIZE_T PageCount;
    SIZE_T BlockCount;
    QCDX_SHARED_BLOCK **Blocks;
} QCDX_SHARED_MEMORY;

typedef struct {
    GPU_BO Segment;
    GPU_BO Commands;
    QCDX_SHARED_MEMORY Shared;
} QCDX_MEMORY;

struct QCDX_ALLOCATION {
    qct_allocation_info_t Info;
    ULONGLONG AlignedSize;
    ULONGLONG TotalAlignedSize;
    ULONGLONG UniqueHandle;
    ULONG SegmentId;
    ULONG OutCpuMemFlags;
    D3DGPU_PHYSICAL_ADDRESS Resident;
};

struct QCDX_CONTEXT {
    QCDX_ADAPTER *Adapter;
    PEPROCESS Process;
    QCDX_PROCESS *AddressSpace;
    EX_RUNDOWN_REF Jobs;
    LIST_ENTRY Entry;
    ULONG Node;
    ULONG UmdApiType;
    ULONG EnginePrivate;
    ULONG Priority;
    BOOLEAN Virtual;
    BOOLEAN System;
    BOOLEAN Closing;
    volatile LONG Faulted;
};

typedef enum {
    QcdxDmaNop = 0,
    QcdxDmaFill = 2,
    QcdxDmaTransfer = 3,
    QcdxDmaPresent = 6,
    QcdxDmaVirtualIbs = 7,
    QcdxDmaSignalFence = 8,
} QCDX_DMA_OP;

typedef struct {
    ULONG Operation;
    ULONG Bytes;
    ULONG Value;
    ULONG IbCount;
    BOOLEAN FlushTlb;
    BOOLEAN HasTimestampVa;
    BOOLEAN SrcSharedMap;
    BOOLEAN DstSharedMap;
    PVOID Source;
    PVOID Destination;
    PMDL SourceMdl;
    PMDL DestinationMdl;
    ULONGLONG SrcShared;
    ULONGLONG DstShared;
    SIZE_T SrcBytes;
    SIZE_T DstBytes;
    ULONG SrcPitch;
    ULONG DstPitch;
    ULONG SrcOffset;
    ULONG DstOffset;
    ULONG PresentCount;
    ULONG PresentWidth;
    ULONG PresentHeight;
    ULONGLONG MonitoredFenceValue;
    ULONGLONG RootPhysical;
    ULONGLONG TimestampGpuVa;
    QCDX_CONTEXT *Context;
    GPU_IB Ibs[QCDX_MAX_IBS];
    RECT PresentRects[32];
} QCDX_DMA;

typedef struct {
    LIST_ENTRY Entry;
    ULONGLONG HardwareFence;
    ULONG Fence;
    ULONG Node;
    BOOLEAN Dynamic;
    QCDX_DMA Dma;
} QCDX_JOB;

struct QCDX_ADAPTER {
    GPU Hardware;
    PHYSICAL_ADDRESS GpuRegisters;
    ULONG GpuRegisterSize;
    DXGKRNL_INTERFACE Dxgk;
    QCDX_MEMORY Memory;
    ULONGLONG PagingRoot;
    ULONGLONG AlwaysOnKhz;
    ULONGLONG QpcFreqKhz;
    ULONG SystemMemSizeMb;
    ULONG ChipRevIdOverride;
    BOOLEAN EnableUnifiedDisplay;
    volatile LONG64 NextAllocHandle;
    CHAR RegistryPathAnsi[260];

    /* Unified UEFI GOP linear-framebuffer display state */
    DXGK_DISPLAY_INFORMATION DisplayInfo;
    PUCHAR Framebuffer;
    SIZE_T FramebufferSize;
    BOOLEAN DisplayActive;
    BOOLEAN Visible;
    volatile LONG FlipPending;
    volatile LONG VsyncEnabled;
    ULONGLONG ScanoutOffset;
    ULONGLONG ScanoutAddress;
    ULONG ScanoutPitch;
    ULONG RefreshRate;
    PUCHAR ScanoutCpu;
    EX_RUNDOWN_REF ScanoutAccess;

    volatile LONG TraceSeq;
    volatile LONG TraceQueryCount;
    volatile LONG TraceEscapeCount;
    volatile LONG TraceAllocCount;
    volatile LONG TraceCtxCount;
    volatile LONG TraceSubmitCount;
    volatile LONG TraceFaultCount;
    qct_dada_trace_entry_t TraceRing[QCT_DADA_TRACE_CAPACITY];

    HANDLE Thread;
    KEVENT Wake;
    KDPC WakeDpc;
    KSPIN_LOCK QueueLock;
    KSPIN_LOCK ContextLock;
    LIST_ENTRY Pending;
    LIST_ENTRY Free;
    LIST_ENTRY Inflight;
    LIST_ENTRY Contexts;

    volatile LONG64 FaultFence;
    struct {
        ULONGLONG HardwareFence;
        ULONG Fence;
        ULONG Node;
        QCDX_CONTEXT *Context;
    } IrqRecords[128];
    volatile ULONG IrqRead;
    volatile ULONG IrqWrite;
    volatile LONG WorkerBusy;
    QCDX_JOB Jobs[QCDX_QUEUE_DEPTH];
    volatile LONG Stopping;
    volatile LONG Failed;
    volatile LONG LastUserFaultStatus;
    volatile LONG PreemptPending;
    volatile LONG SchedulerDpcPending;
    volatile LONG Generation;
    volatile LONG CpuBarriers;
    volatile LONG LastTemperature;
    ULONG Completed[QCDX_NODE_COUNT];
    ULONG Preemption[QCDX_NODE_COUNT];
    ULONG LastSubmitted[QCDX_NODE_COUNT];
    DXGKARGCB_NOTIFY_INTERRUPT_DATA Notify;
};

typedef struct {
    QCDX_ADAPTER *Adapter;
    QCDX_PROCESS *Process;
} QCDX_DEVICE;

static __forceinline ULONG QcdxPublishFence(volatile ULONG *field, ULONG fence) {
    LONG previous = InterlockedCompareExchange((volatile LONG *)field, 0, 0);
    while (A830FenceAfter(fence, (ULONG)previous)) {
        LONG seen = InterlockedCompareExchange((volatile LONG *)field, (LONG)fence, previous);
        if (seen == previous) return fence;
        previous = seen;
    }
    return (ULONG)previous;
}

static __forceinline VOID QcdxWakeWorker(QCDX_ADAPTER *a) {
    if (KeGetCurrentIrql() <= DISPATCH_LEVEL) KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
    else KeInsertQueueDpc(&a->WakeDpc, NULL, NULL);
}

static __forceinline BOOLEAN QcdxValidUserGpuVaRange(ULONGLONG address, ULONGLONG bytes) {
    if (!bytes || address < QCDX_USER_VA_BASE || address >= QCDX_USER_VA_END) return FALSE;
    return bytes <= (QCDX_USER_VA_END - address);
}

static __forceinline uint32_t QcdxCrc32Dwords(const void *data, size_t dwordCount, uint32_t seed) {
    const uint32_t *words = (const uint32_t *)data;
    uint32_t crc = seed;
    for (size_t i = 0; i < dwordCount; i++) {
        crc = (QCT_PRIVDATA_CRC_POLY * (crc >> 31)) ^ (crc << 1) ^ words[i];
    }
    return crc;
}

static __forceinline VOID QcdxTraceRecord(QCDX_ADAPTER *a, uint32_t event, uint32_t arg0,
                                          uint32_t arg1, uint32_t arg2, NTSTATUS status) {
    if (!a) return;
    ULONG seq = (ULONG)InterlockedIncrement(&a->TraceSeq);
    ULONG slot = (seq - 1u) % QCT_DADA_TRACE_CAPACITY;
    qct_dada_trace_entry_t *e = &a->TraceRing[slot];
    e->seq = seq;
    e->event = event;
    e->arg0 = arg0;
    e->arg1 = arg1;
    e->arg2 = arg2;
    e->status = (int32_t)status;
    e->qpc = (uint64_t)KeQueryPerformanceCounter(NULL).QuadPart;
}

/* qcdx_adapter_info.c */
NTSTATUS APIENTRY QcdxQueryAdapterInfo(HANDLE adapter, const DXGKARG_QUERYADAPTERINFO *args);
NTSTATUS APIENTRY QcdxStandardAllocation(HANDLE adapter, DXGKARG_GETSTANDARDALLOCATIONDRIVERDATA *args);

/* qcdx_memory.c */
NTSTATUS QcdxMemoryStart(QCDX_ADAPTER *adapter);
VOID QcdxMemoryStop(QCDX_ADAPTER *adapter);
NTSTATUS QcdxSharedStart(QCDX_ADAPTER *adapter);
VOID QcdxSharedStop(QCDX_ADAPTER *adapter);
NTSTATUS QcdxSharedMap(QCDX_ADAPTER *adapter, SIZE_T page, SIZE_T count, PMDL source, ULONG offset);
NTSTATUS QcdxSharedUnmap(QCDX_ADAPTER *adapter, SIZE_T page, SIZE_T count);
NTSTATUS QcdxPhysicalAddress(QCDX_ADAPTER *adapter, ULONG segment, ULONGLONG offset, PULONGLONG physical);
NTSTATUS QcdxCopyKernelMappings(QCDX_ADAPTER *adapter, ULONGLONG root);
NTSTATUS QcdxResolveGpuAddress(QCDX_ADAPTER *adapter, ULONGLONG root, ULONGLONG address, PULONGLONG physical);
NTSTATUS QcdxMapSharedCpu(QCDX_ADAPTER *adapter, ULONGLONG address, SIZE_T bytes, PVOID *map, PMDL *mapping);
VOID QcdxReleaseMappings(QCDX_DMA *dma);
NTSTATUS APIENTRY QcdxCreateAllocation(HANDLE adapter, DXGKARG_CREATEALLOCATION *args);
NTSTATUS APIENTRY QcdxDestroyAllocation(HANDLE adapter, const DXGKARG_DESTROYALLOCATION *args);
NTSTATUS APIENTRY QcdxBuildPagingBuffer(HANDLE adapter, DXGKARG_BUILDPAGINGBUFFER *args);

/* qcdx_escape.c */
NTSTATUS APIENTRY QcdxEscape(HANDLE adapter, const DXGKARG_ESCAPE *args);

/* qcdx_display.c */
NTSTATUS QcdxDisplayStart(QCDX_ADAPTER *adapter, PHYSICAL_ADDRESS fallbackFb, ULONG fallbackFbLen);
VOID QcdxDisplayStop(QCDX_ADAPTER *adapter);
VOID QcdxDisplayRegisterDdi(DRIVER_INITIALIZATION_DATA *d);
NTSTATUS QcdxDisplayChildRelations(QCDX_ADAPTER *adapter, PDXGK_CHILD_DESCRIPTOR descriptors, ULONG bytes);
NTSTATUS QcdxDisplayChildStatus(QCDX_ADAPTER *adapter, PDXGK_CHILD_STATUS status);
NTSTATUS QcdxDisplayDeviceDescriptor(QCDX_ADAPTER *adapter, ULONG child, PDXGK_DEVICE_DESCRIPTOR descriptor);
NTSTATUS APIENTRY QcdxUpdateMonitorLinkInfo(HANDLE adapter, DXGKARG_UPDATEMONITORLINKINFO *args);
NTSTATUS APIENTRY QcdxControlInterrupt(HANDLE adapter, const DXGK_INTERRUPT_TYPE type, BOOLEAN enable);
NTSTATUS APIENTRY QcdxPresent(HANDLE context, DXGKARG_PRESENT *args);
NTSTATUS QcdxExecutePresent(QCDX_ADAPTER *adapter, QCDX_DMA *dma);
VOID QcdxDisplayPumpScanout(QCDX_ADAPTER *adapter, BOOLEAN tick);
BOOLEAN QcdxNotifyVsync(PVOID context);
NTSTATUS QcdxStopDeviceInternal(QCDX_ADAPTER *adapter);

/* qcdx_scheduler.c */
VOID QcdxFinishJob(QCDX_JOB *job, BOOLEAN signal);
VOID QcdxRecycleJob(QCDX_ADAPTER *adapter, QCDX_JOB *job);
VOID QcdxRetire(QCDX_ADAPTER *adapter);
BOOLEAN QcdxInterruptComplete(PVOID context);
VOID QcdxFreezeFences(QCDX_ADAPTER *adapter, ULONG boundaries[QCDX_NODE_COUNT]);
QCDX_JOB *QcdxTakePending(QCDX_ADAPTER *adapter);
VOID QcdxWorker(PVOID context);
NTSTATUS APIENTRY QcdxRender(HANDLE context, DXGKARG_RENDER *args);
NTSTATUS APIENTRY QcdxPatch(HANDLE adapter, const DXGKARG_PATCH *args);
NTSTATUS APIENTRY QcdxSubmitCommand(HANDLE adapter, const DXGKARG_SUBMITCOMMAND *args);
NTSTATUS APIENTRY QcdxSubmitCommandVirtual(HANDLE adapter, const DXGKARG_SUBMITCOMMANDVIRTUAL *args);

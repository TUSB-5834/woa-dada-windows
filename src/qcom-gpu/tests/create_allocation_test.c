/* Host-only WDDM/pool stubs; the callback bodies come directly from memory.c. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint32_t ULONG;
typedef uint64_t ULONGLONG;
typedef ULONG *PULONG;
typedef int32_t NTSTATUS;
typedef int BOOLEAN;
typedef void *HANDLE;
#define APIENTRY
#define STATUS_SUCCESS ((NTSTATUS)0)
#define STATUS_INVALID_PARAMETER ((NTSTATUS)0xc000000d)
#define STATUS_INSUFFICIENT_RESOURCES ((NTSTATUS)0xc000009a)
#define STATUS_DEVICE_NOT_READY ((NTSTATUS)0xc00000a3)
#define NT_SUCCESS(status) ((status) >= 0)
#define UNREFERENCED_PARAMETER(value) ((void)(value))
#define POOL_FLAG_NON_PAGED 0
#define GPU_TAG 0
#define MAXULONG UINT32_MAX
#define A830_ABI_VERSION 4
#define A830_RESOURCE_OWNED 2u
#define A830_RESOURCE_PRIMARY 4u
#define A830_SEGMENT_BYTES 0x100000u
#define GPU_BUFFER_LIMIT 0x100000u
#define D3DDDI_ROTATION_270 4u
#define D3DDDI_ALLOCATIONPRIORITY_NORMAL 0u
#define min(a,b) ((a)<(b)?(a):(b))

typedef struct {
    unsigned Version,Size,Width,Height,Pitch,Format,Flags,Rotation;
} A830_RESOURCE;
typedef struct {
    A830_RESOURCE Resource;
    struct { void *Mdl; } Buffer;
} A830_ALLOCATION;
typedef struct { struct { struct { ULONGLONG Bytes; } Shared; } Memory; } A830_ADAPTER;
typedef struct { ULONG Value,SegmentId0; } TEST_SEGMENT;
typedef struct {
    ULONG PrivateDriverDataSize;
    void *pPrivateDriverData;
    HANDLE hAllocation;
    ULONGLONG Size;
    ULONG PitchAlignedSize;
    struct { ULONG Value; } HintedBank;
    ULONG PhysicalAdapterIndex;
    void *pAllocationUsageHint;
    ULONG AllocationPriority,Alignment;
    TEST_SEGMENT PreferredSegment;
    ULONG SupportedReadSegmentSet,SupportedWriteSegmentSet,EvictionSegmentSet;
    struct { ULONG Value,CpuVisible,AccessedPhysically,Cached; } FlagsWddm2;
} DXGK_ALLOCATIONINFO;
typedef struct {
    struct { BOOLEAN Resource; } Flags;
    HANDLE hResource;
    ULONG NumAllocations;
    DXGK_ALLOCATIONINFO *pAllocationInfo;
} DXGKARG_CREATEALLOCATION;
typedef struct {
    struct { BOOLEAN DestroyResource; } Flags;
    HANDLE hResource;
    ULONG NumAllocations;
    HANDLE *pAllocationList;
} DXGKARG_DESTROYALLOCATION;

static void *live[16];
static unsigned live_count,pool_calls,fail_pool_call,shared_calls,fail_shared_call,shared_live;
static NTSTATUS shared_error;
static void *ExAllocatePool2(unsigned flags,size_t size,unsigned tag) {
    if(++pool_calls==fail_pool_call)return NULL;
    assert(live_count<sizeof(live)/sizeof(live[0]));
    void *allocation=calloc(1,size);assert(allocation);
    live[live_count++]=allocation;return allocation;
}
static void ExFreePoolWithTag(void *allocation,unsigned tag) {
    unsigned i;for(i=0;i<live_count && live[i]!=allocation;i++);
    assert(i<live_count); /* Also catches double-free and freeing a caller-owned resource. */
    live[i]=live[--live_count];free(allocation);
}
static unsigned A830PixelBytes(unsigned format) {return format==1?4:0;}
static NTSTATUS A830SharedCreate(A830_ALLOCATION *allocation) {
    if(++shared_calls==fail_shared_call)return shared_error;
    allocation->Buffer.Mdl=allocation;shared_live++;return STATUS_SUCCESS;
}
static void A830SharedDestroy(A830_ALLOCATION *allocation) {
    assert(allocation->Buffer.Mdl && shared_live);shared_live--;
    ExFreePoolWithTag(allocation,GPU_TAG);
}

#include "allocation_callbacks.inc"

static A830_ADAPTER adapter={.Memory.Shared.Bytes=GPU_BUFFER_LIMIT};
static A830_RESOURCE resources[3];
static DXGK_ALLOCATIONINFO infos[3];
static DXGKARG_CREATEALLOCATION request;

static void reset(void) {
    assert(!live_count && !shared_live);
    pool_calls=fail_pool_call=shared_calls=fail_shared_call=0;shared_error=STATUS_DEVICE_NOT_READY;
    memset(infos,0,sizeof(infos));
    for(unsigned i=0;i<3;i++) {
        resources[i]=(A830_RESOURCE){A830_ABI_VERSION,4096,16,16,64,1,A830_RESOURCE_OWNED,1};
        infos[i].PrivateDriverDataSize=sizeof(A830_RESOURCE);infos[i].pPrivateDriverData=&resources[i];
    }
    request=(DXGKARG_CREATEALLOCATION){.Flags.Resource=1,.NumAllocations=2,.pAllocationInfo=infos};
}
static void expect_failure(NTSTATUS expected) {
    NTSTATUS status=A830CreateAllocation(&adapter,&request);
    assert(status==expected);assert(!NT_SUCCESS(status));
    assert(!live_count && !shared_live);assert(!request.hResource);
    for(unsigned i=0;i<request.NumAllocations;i++)assert(!infos[i].hAllocation);
}
static void invalid_later_items(void) {
    reset();resources[1].Version++;expect_failure(STATUS_INVALID_PARAMETER);
    reset();infos[1].PrivateDriverDataSize--;expect_failure(STATUS_INVALID_PARAMETER);
    reset();infos[1].pPrivateDriverData=NULL;expect_failure(STATUS_INVALID_PARAMETER);
    reset();resources[1].Size=0;expect_failure(STATUS_INVALID_PARAMETER);
    reset();resources[1].Size=GPU_BUFFER_LIMIT+1;expect_failure(STATUS_INVALID_PARAMETER);
    reset();resources[1].Flags|=8;expect_failure(STATUS_INVALID_PARAMETER);
    reset();resources[1].Rotation=D3DDDI_ROTATION_270+1;expect_failure(STATUS_INVALID_PARAMETER);
    reset();resources[1].Format=0;expect_failure(STATUS_INVALID_PARAMETER);
    reset();resources[1].Width=0;expect_failure(STATUS_INVALID_PARAMETER);
    reset();resources[1].Height=0;expect_failure(STATUS_INVALID_PARAMETER);
    reset();resources[1].Width=MAXULONG;expect_failure(STATUS_INVALID_PARAMETER);
    reset();resources[1].Pitch=0;expect_failure(STATUS_INVALID_PARAMETER);
    reset();resources[1].Pitch=4;expect_failure(STATUS_INVALID_PARAMETER);
    reset();resources[1].Height=MAXULONG;expect_failure(STATUS_INVALID_PARAMETER);
    /* The last failure must also roll back a mix of owned and segment allocations. */
    reset();request.NumAllocations=3;resources[1].Flags=0;resources[2].Version++;
    expect_failure(STATUS_INVALID_PARAMETER);
}
static void allocation_failures(void) {
    for(unsigned i=1;i<=3;i++) {
        reset();fail_pool_call=i;expect_failure(STATUS_INSUFFICIENT_RESOURCES);
    }
    for(unsigned i=1;i<=2;i++) {
        reset();fail_shared_call=i;expect_failure(STATUS_DEVICE_NOT_READY);
        reset();fail_shared_call=i;shared_error=STATUS_INSUFFICIENT_RESOURCES;
        expect_failure(STATUS_INSUFFICIENT_RESOURCES);
    }
    /* Reusing an existing resource must preserve that caller-owned handle on rollback. */
    reset();ULONG existing=A830_ABI_VERSION;request.hResource=&existing;resources[1].Version++;
    assert(A830CreateAllocation(&adapter,&request)==STATUS_INVALID_PARAMETER);
    assert(request.hResource==&existing && !live_count && !shared_live);
    assert(!infos[0].hAllocation && !infos[1].hAllocation);
}
static void successful_batches(void) {
    reset();request.NumAllocations=3;resources[1].Flags=0;resources[2].Flags|=A830_RESOURCE_PRIMARY;
    assert(A830CreateAllocation(&adapter,&request)==STATUS_SUCCESS);
    assert(request.hResource && live_count==4 && shared_live==2);
    HANDLE handles[3];
    for(unsigned i=0;i<3;i++){handles[i]=infos[i].hAllocation;assert(handles[i]);}
    DXGKARG_DESTROYALLOCATION destroy={.Flags.DestroyResource=1,.hResource=request.hResource,
        .NumAllocations=3,.pAllocationList=handles};
    assert(A830DestroyAllocation(&adapter,&destroy)==STATUS_SUCCESS);assert(!live_count && !shared_live);
    reset();request.NumAllocations=0;request.Flags.Resource=0;
    assert(A830CreateAllocation(&adapter,&request)==STATUS_SUCCESS);assert(!live_count);
}
int main(void) {
    invalid_later_items();allocation_failures();successful_batches();
    puts("A830 allocation callback regression tests: PASS");return 0;
}

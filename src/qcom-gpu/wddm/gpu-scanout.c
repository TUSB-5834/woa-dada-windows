#include "adapter.h"
#include "gpu-scanout.h"
#include "gpu-scanout-builder.h"

/* Scanout stays below the client BO range and the shared-memory range. */
#define FRAME_ADDRESS 0xb0000000ULL
#define FRAME_LIMIT (64u*1024*1024)
#define HDR_CONVERT_ADDRESS 0xb4000000ULL
#define COPY_ADDRESS 0xb8000000ULL
#define COPY_BYTES 0x20000u
#ifdef DADA_UNIFIED_GPU
#define COLOR_SHADER_ADDRESS 0xb9000000ULL
#define COLOR_SHADER_BYTES 0x1000u
#define COLOR_LUT_ADDRESS 0xb9010000ULL
#define COLOR_LUT_BYTES 0x6000u
#define COLOR_IGC_OFFSET 0x5000u
#endif
#define STAGING_ADDRESS 0xc0000000ULL
#define STAGING_STEP 0x04000000ULL
typedef struct {
    A830_ALLOCATION *Allocation;
    PUCHAR Cpu;
    ULONGLONG Source,Address;
    ULONG Size,Pitch,Format;
    BOOLEAN Valid;
} COPY_REQUEST;
typedef struct {
    GPU_BO Frame,HdrConvert,Commands,Staging[2];
#ifdef DADA_UNIFIED_GPU
    GPU_BO ColorShader,ColorLut;
    ULONG ColorLutGeneration;
#endif
    ULONG StagingIndex;BOOLEAN StagingMapped;
    ULONG ByteOffset;
    ULONGLONG Fence,Address;
    BOOLEAN Pending;
    volatile LONG Barrier;
    COPY_REQUEST Queued,Active;
} GPU_SCANOUT;

static VOID ConvertScanoutSurface(GPU_SCANOUT *s,const PUCHAR srcBase,ULONG srcPitch,
                                  ULONG format,ULONG width,ULONG height,ULONG dstPitch) {
    PUCHAR dstBase=s->HdrConvert.Cpu;
    for(ULONG y=0;y<height;y++) {
        const ULONG *src32=(const ULONG *)(srcBase+(SIZE_T)y*srcPitch);
        PULONG dst32=(PULONG)(dstBase+(SIZE_T)y*dstPitch);
        if(format==D3DDDIFMT_A2B10G10R10) {
            for(ULONG x=0;x<width;x++) {
                ULONG p=src32[x];
                dst32[x]=((p>>22)&0xFFu)|(((p>>12)&0xFFu)<<8)|(((p>>2)&0xFFu)<<16)|0xFF000000u;
            }
        } else if(format==D3DDDIFMT_A2R10G10B10) {
            for(ULONG x=0;x<width;x++) {
                ULONG p=src32[x];
                dst32[x]=((p>>2)&0xFFu)|(((p>>12)&0xFFu)<<8)|(((p>>22)&0xFFu)<<16)|0xFF000000u;
            }
        } else {
            for(ULONG x=0;x<width;x++) {
                ULONG p=src32[x];
                dst32[x]=((p>>16)&0xFFu)|(p&0xFF00u)|((p&0xFFu)<<16)|0xFF000000u;
            }
        }
    }
}
typedef struct { A830_ADAPTER *Adapter;COPY_REQUEST Request;BOOLEAN Take,Release; } REQUEST_ACCESS;
typedef struct { A830_ADAPTER *Adapter;GPU_BO *Frame;ULONGLONG Address;NTSTATUS Status; } DPU_COPY_ACCESS;
static BOOLEAN QueueCopiedFrame(PVOID context) {
    DPU_COPY_ACCESS *access=context;
    access->Status=A830DpuQueue(access->Adapter,access->Frame->Physical,
        (access->Adapter->DisplayInfo.Width*4+255)&~255u,access->Address);
    return TRUE;
}
static VOID DropRequest(COPY_REQUEST *r) {
    if(r->Valid && r->Allocation)InterlockedDecrement(&r->Allocation->ScanoutReferences);
    RtlZeroMemory(r,sizeof(*r));
}
/* Dxgkrnl calls MMIO flips under the display interrupt lock. All other
   producer and consumer access uses SynchronizeExecution on that same lock. */
static BOOLEAN AccessRequest(PVOID context) {
    REQUEST_ACCESS *access=context;A830_ADAPTER *a=access->Adapter;GPU_SCANOUT *s=a->GpuScanout;
    if(access->Take) {
        access->Request=s->Queued;RtlZeroMemory(&s->Queued,sizeof(s->Queued));
    } else if(access->Release) {
        if(!s->Queued.Valid && !s->Pending && !s->Active.Valid && InterlockedExchange(&s->Barrier,0))
            InterlockedDecrement(&a->CpuBarriers);
    } else {
        DropRequest(&s->Queued);s->Queued=access->Request;
        if(!InterlockedExchange(&s->Barrier,1))InterlockedIncrement(&a->CpuBarriers);
    }
    return TRUE;
}
static NTSTATUS SynchronizeRequest(REQUEST_ACCESS *access) {
    if(KeGetCurrentIrql()>DISPATCH_LEVEL){AccessRequest(access);return STATUS_SUCCESS;}
    BOOLEAN result=FALSE;A830_ADAPTER *a=access->Adapter;
    return a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle,AccessRequest,access,0,&result);
}
NTSTATUS QcomGpuScanoutQueue(PVOID context,PVOID allocation,ULONGLONG offset,ULONG pitch,ULONGLONG address) {
    A830_ADAPTER *a=context;A830_ALLOCATION *bo=allocation;
    if(!a->GpuScanout)return STATUS_DEVICE_NOT_READY;
    REQUEST_ACCESS access={0};access.Adapter=a;
    access.Request.Allocation=bo;access.Request.Pitch=pitch;access.Request.Address=address;access.Request.Valid=TRUE;
    if(bo && bo->Buffer.Mdl) {
        access.Request.Cpu=bo->Buffer.Cpu;
        access.Request.Format=bo->Resource.Format;
        access.Request.Source=bo->Buffer.Address;access.Request.Size=bo->Buffer.Size;
        InterlockedIncrement(&bo->ScanoutReferences);
    } else {
        access.Request.Allocation=NULL;
        access.Request.Cpu=a->Memory.Segment.Cpu?(a->Memory.Segment.Cpu+(SIZE_T)offset):NULL;
#ifdef DADA_UNIFIED_GPU
        access.Request.Format=a->ScanoutFormat?a->ScanoutFormat:D3DDDIFMT_A8R8G8B8;
#else
        access.Request.Format=D3DDDIFMT_A8R8G8B8;
#endif
        access.Request.Source=a->Memory.Segment.Address+offset;
        access.Request.Size=(ULONG)(A830_SEGMENT_BYTES-offset);
    }
    NTSTATUS status=SynchronizeRequest(&access);
    if(!NT_SUCCESS(status))DropRequest(&access.Request);
    else A830WakeDisplay(a);
    return status;
}
BOOLEAN QcomGpuScanoutStagingReady(PVOID context) {
    GPU_SCANOUT *s=((A830_ADAPTER *)context)->GpuScanout;
    return s && s->StagingMapped && s->Staging[0].Address && s->Staging[1].Address;
}
NTSTATUS QcomGpuScanoutReserveStaging(PVOID context) {
    A830_ADAPTER *a=context;GPU_SCANOUT *s=a->GpuScanout;
    if(KeGetCurrentIrql()!=PASSIVE_LEVEL)return STATUS_INVALID_DEVICE_STATE;
    if(s && s->StagingMapped)return STATUS_SUCCESS;
    if(s && s->Pending) {
        NTSTATUS status=QcomGpuScanoutRetire(a);if(status!=STATUS_SUCCESS)return status;
        DropRequest(&s->Active);
    }
    GPU_BO buffers[2]={0};NTSTATUS status=A830BridgeReserveDisplay(a,buffers);
    if(!NT_SUCCESS(status))return status;
    if(!s)return STATUS_DEVICE_NOT_READY;
    s->Staging[0]=buffers[0];s->Staging[1]=buffers[1];KeMemoryBarrier();s->StagingMapped=TRUE;
    return STATUS_SUCCESS;
}
BOOLEAN QcomGpuScanoutBusy(PVOID context) {
    GPU_SCANOUT *s=((A830_ADAPTER *)context)->GpuScanout;
    return s && InterlockedCompareExchange(&s->Barrier,0,0)!=0;
}
BOOLEAN QcomGpuScanoutRetirePending(PVOID context) {
    A830_ADAPTER *a=context;GPU_SCANOUT *s=a->GpuScanout;
    if(!s || !s->Pending)return FALSE;
    NTSTATUS retired=QcomGpuScanoutRetire(a);
    if(retired==STATUS_PENDING)return TRUE;
    if(!NT_SUCCESS(retired)){InterlockedExchange(&a->Failed,retired);return FALSE;}
    DropRequest(&s->Active);
    return FALSE;
}
VOID QcomGpuScanoutAfterQuiesce(PVOID context) {
    GPU_SCANOUT *s=((A830_ADAPTER *)context)->GpuScanout;
    if(!s)return;
    s->Pending=FALSE;s->Fence=0;
}
BOOLEAN QcomGpuScanoutEnabled(PVOID context) {return ((A830_ADAPTER *)context)->GpuScanout!=NULL;}
#ifdef DADA_UNIFIED_GPU
VOID QcomGpuScanoutNotifyColor(PVOID context) {
    A830_ADAPTER *a=context;
    if(!a)return;
    InterlockedExchange(&a->ColorDirty,1);
    A830WakeDisplay(a);
}
#endif
NTSTATUS QcomGpuScanoutRemap(PVOID context) {
    A830_ADAPTER *a=context;GPU_SCANOUT *s=a->GpuScanout;
    if(!s)return STATUS_DEVICE_NOT_READY;
    if(s->Pending && a->Hardware.Submitted)return STATUS_DEVICE_BUSY;
    /* Submitted==0 is established by a hardware reset, after old DMA has
       stopped. Never carry an old-generation completion into a new ring. */
    if(!a->Hardware.Submitted){s->Pending=FALSE;s->Fence=0;}
    NTSTATUS status=GpuMap(&a->Hardware,0,&s->Frame,FRAME_ADDRESS);
    if(NT_SUCCESS(status) && s->HdrConvert.Mdl)status=GpuMap(&a->Hardware,0,&s->HdrConvert,HDR_CONVERT_ADDRESS);
    if(NT_SUCCESS(status))status=GpuMap(&a->Hardware,0,&s->Commands,COPY_ADDRESS);
#ifdef DADA_UNIFIED_GPU
    if(NT_SUCCESS(status) && s->ColorShader.Mdl)status=GpuMap(&a->Hardware,0,&s->ColorShader,COLOR_SHADER_ADDRESS);
    if(NT_SUCCESS(status) && s->ColorLut.Mdl)status=GpuMap(&a->Hardware,0,&s->ColorLut,COLOR_LUT_ADDRESS);
#endif
    if(s->StagingMapped)for(ULONG i=0;NT_SUCCESS(status) && i<2;i++)status=GpuMap(&a->Hardware,0,s->Staging+i,STAGING_ADDRESS+STAGING_STEP*i);
    return status;
}
NTSTATUS QcomGpuScanoutAfterReset(PVOID context) {
    A830_ADAPTER *a=context;GPU_SCANOUT *s=a->GpuScanout;if(!s)return STATUS_SUCCESS;
    REQUEST_ACCESS access={0};access.Adapter=a;access.Take=TRUE;
    NTSTATUS status=SynchronizeRequest(&access);if(!NT_SUCCESS(status))return status;
    DropRequest(&access.Request);DropRequest(&s->Active);s->Pending=FALSE;s->Fence=0;
    access.Take=FALSE;access.Release=TRUE;
    status=SynchronizeRequest(&access);if(!NT_SUCCESS(status))return status;
    s->Frame.Address=0;s->HdrConvert.Address=0;s->Commands.Address=0;
#ifdef DADA_UNIFIED_GPU
    s->ColorShader.Address=0;s->ColorLut.Address=0;
#endif
    for(ULONG i=0;i<2;i++)s->Staging[i].Address=0;
    return QcomGpuScanoutRemap(a);
}
NTSTATUS QcomGpuScanoutStart(PVOID context) {
    A830_ADAPTER *a=context;
    if(a->GpuScanout || !a->Hardware.Online)return STATUS_NOT_SUPPORTED;
    if(KeGetCurrentIrql()!=PASSIVE_LEVEL)return STATUS_INVALID_DEVICE_STATE;
    ULONGLONG physical=(ULONGLONG)a->DisplayInfo.PhysicAddress.QuadPart;
    ULONG offset=(ULONG)(physical&(PAGE_SIZE-1));
    if(!physical || !a->Framebuffer || !a->FramebufferSize ||
       a->FramebufferSize>FRAME_LIMIT-offset-PAGE_SIZE)return STATUS_INVALID_PARAMETER;
    ULONG bytes=(ULONG)((a->FramebufferSize+offset+PAGE_SIZE-1)&~(SIZE_T)(PAGE_SIZE-1));
    ULONG hdrPitch=(a->DisplayInfo.Width*4+255)&~255u;
    ULONG hdrBytes=(ULONG)(((SIZE_T)hdrPitch*a->DisplayInfo.Height+PAGE_SIZE-1)&~(SIZE_T)(PAGE_SIZE-1));
    GPU_SCANOUT *s=ExAllocatePool2(POOL_FLAG_NON_PAGED,sizeof(*s),GPU_TAG);
    if(!s)return STATUS_INSUFFICIENT_RESOURCES;
    s->ByteOffset=offset;s->Frame.Size=bytes;s->Frame.Physical=physical-offset;
    /* Construct only a PFN descriptor. These firmware pages are borrowed:
       never map them a second time and never pass this BO to GpuFree. */
    s->Frame.Mdl=IoAllocateMdl(NULL,bytes,FALSE,FALSE,NULL);
    if(!s->Frame.Mdl){ExFreePoolWithTag(s,GPU_TAG);return STATUS_INSUFFICIENT_RESOURCES;}
    s->Frame.Mdl->MdlFlags|=MDL_PAGES_LOCKED;
    PPFN_NUMBER pages=MmGetMdlPfnArray(s->Frame.Mdl);
    for(ULONG i=0;i<bytes/PAGE_SIZE;i++)pages[i]=(PFN_NUMBER)((physical-offset)/PAGE_SIZE+i);
    if(A830ScanoutStagingReady(a)) {
        if(!NT_SUCCESS(A830ScanoutStaging(a,0,s->Staging)) || !NT_SUCCESS(A830ScanoutStaging(a,1,s->Staging+1))) {
            IoFreeMdl(s->Frame.Mdl);ExFreePoolWithTag(s,GPU_TAG);return STATUS_DEVICE_NOT_READY;
        }
        s->StagingMapped=TRUE;
    }
    a->GpuScanout=s;
    NTSTATUS status=GpuAllocate(&s->HdrConvert,hdrBytes);
    if(NT_SUCCESS(status))status=GpuAllocate(&s->Commands,COPY_BYTES);
#ifdef DADA_UNIFIED_GPU
    if(NT_SUCCESS(status)) {
        status=GpuAllocate(&s->ColorShader,COLOR_SHADER_BYTES);
        if(NT_SUCCESS(status) && s->ColorShader.Cpu) {
            RtlZeroMemory(s->ColorShader.Cpu,COLOR_SHADER_BYTES);
            RtlCopyMemory(s->ColorShader.Cpu,A830ColorShaderBin,sizeof(A830ColorShaderBin));
            KeMemoryBarrier();
        }
    }
    if(NT_SUCCESS(status)) {
        status=GpuAllocate(&s->ColorLut,COLOR_LUT_BYTES);
        if(NT_SUCCESS(status) && s->ColorLut.Cpu) {
            RtlZeroMemory(s->ColorLut.Cpu,COLOR_LUT_BYTES);
            if(a->ColorConfig) {
                RtlCopyMemory(s->ColorLut.Cpu,a->ColorConfig->Lut3D,sizeof(a->ColorConfig->Lut3D));
                RtlCopyMemory(s->ColorLut.Cpu+COLOR_IGC_OFFSET,a->ColorConfig->IgcLut,sizeof(a->ColorConfig->IgcLut));
                s->ColorLutGeneration=a->ColorAppliedGeneration;
            }
            KeMemoryBarrier();
        }
    }
#endif
    if(NT_SUCCESS(status))status=QcomGpuScanoutRemap(a);
    if(!NT_SUCCESS(status)){QcomGpuScanoutStop(a);return status;}
    return STATUS_SUCCESS;
}
NTSTATUS QcomGpuScanoutIssue(PVOID context,ULONGLONG source,ULONG sourceBytes,ULONG pitch,ULONGLONG address,PULONGLONG fence) {
    A830_ADAPTER *a=context;GPU_SCANOUT *s=a->GpuScanout;
    if(!s || !fence)return STATUS_INVALID_PARAMETER;
    if(!a->Hardware.Online || !a->Hardware.Memory.Cpu)return STATUS_DEVICE_NOT_READY;
    if(a->Hardware.Fault)return (NTSTATUS)a->Hardware.Fault;
    if(s->Pending)return STATUS_DEVICE_BUSY;
    if(KeGetCurrentIrql()!=PASSIVE_LEVEL)return STATUS_INVALID_DEVICE_STATE;
    ULONG activeFormat=(s->Active.Valid && s->Active.Source==source)?s->Active.Format:D3DDDIFMT_A8R8G8B8;
#ifdef DADA_UNIFIED_GPU
    if(!activeFormat)activeFormat=a->ScanoutFormat?a->ScanoutFormat:D3DDDIFMT_A8R8G8B8;
    DADA_COLOR_CONFIG *cfg=a->ColorConfig;
    ULONG userColorFlags=cfg?(cfg->Flags&(DADA_COLOR_FLAG_LUT3D|DADA_COLOR_FLAG_IGC|DADA_COLOR_FLAG_MATRIX)):0u;
    if(cfg && s->ColorLut.Cpu && (InterlockedExchange(&a->ColorDirty,0) || s->ColorLutGeneration!=a->ColorAppliedGeneration)) {
        RtlCopyMemory(s->ColorLut.Cpu,cfg->Lut3D,sizeof(cfg->Lut3D));
        RtlCopyMemory(s->ColorLut.Cpu+COLOR_IGC_OFFSET,cfg->IgcLut,sizeof(cfg->IgcLut));
        KeMemoryBarrier();
        s->ColorLutGeneration=a->ColorAppliedGeneration;
    }
#endif
    BOOLEAN needsConvert=activeFormat!=D3DDDIFMT_A8R8G8B8 && activeFormat!=D3DDDIFMT_X8R8G8B8 && activeFormat!=0;
    ULONGLONG destination=s->Frame.Address+s->ByteOffset;SIZE_T destinationBytes=a->FramebufferSize;ULONG destinationPitch=a->DisplayInfo.Pitch;
    if(A830DpuEnabled(a)) {
        if(!s->StagingMapped)return STATUS_DEVICE_NOT_READY;
        ULONG index=0;while(index<2 && A830DpuReferences(a,s->Staging[index].Physical))index++;
        if(index==2)return STATUS_DEVICE_BUSY; /* TE completion wakes the worker. */
        s->StagingIndex=index;destination=s->Staging[index].Address;
        destinationBytes=s->Staging[index].Size;destinationPitch=(a->DisplayInfo.Width*4+255)&~255u;
    }
#ifdef DADA_UNIFIED_GPU
    BOOLEAN useCompute=!a->DisableGpuColorCompute && s->ColorShader.Address && s->ColorLut.Address &&
        (needsConvert || userColorFlags!=0);
    if(useCompute) {
        ULONG bpp=A830PixelBytes(activeFormat);if(!bpp)bpp=4u;
        if(pitch<a->DisplayInfo.Width*bpp ||
           (SIZE_T)pitch*(a->DisplayInfo.Height-1)+(SIZE_T)a->DisplayInfo.Width*bpp>sourceBytes ||
           destinationPitch<a->DisplayInfo.Width*4u ||
           (SIZE_T)destinationPitch*(a->DisplayInfo.Height-1)+(SIZE_T)a->DisplayInfo.Width*4u>destinationBytes)
            return STATUS_INVALID_PARAMETER;
        A830_COLOR_PASS pass;
        RtlZeroMemory(&pass,sizeof(pass));
        pass.ShaderAddress=s->ColorShader.Address;
        pass.SrcAddress=source;
        pass.DstAddress=destination;
        pass.LutAddress=s->ColorLut.Address;
        pass.IgcAddress=s->ColorLut.Address+COLOR_IGC_OFFSET;
        pass.Width=a->DisplayInfo.Width;
        pass.Height=a->DisplayInfo.Height;
        pass.SrcPitchBytes=pitch;
        pass.DstPitchBytes=destinationPitch;
        if(activeFormat==D3DDDIFMT_A2B10G10R10)pass.Format=2u;
        else if(activeFormat==D3DDDIFMT_A2R10G10B10)pass.Format=3u;
        else if(activeFormat==D3DDDIFMT_A8B8G8R8)pass.Format=4u;
        else pass.Format=0u;
        /* SDR Display Color Style & Video Toolbox pipeline */
        pass.InvPeakBits=0x3f800000u;
        pass.KneeBits=0x3f800000u;
        pass.Flags=cfg?(cfg->Flags&(DADA_COLOR_FLAG_LUT3D|DADA_COLOR_FLAG_IGC|DADA_COLOR_FLAG_MATRIX|DADA_COLOR_FLAG_DITHER)):0u;
        if(cfg)RtlCopyMemory(pass.Matrix,cfg->SdrMatrix,sizeof(pass.Matrix));
        else { pass.Matrix[0]=0x3f800000u;pass.Matrix[5]=0x3f800000u;pass.Matrix[10]=0x3f800000u; }
        ULONG count=A830BuildGpuColorPass((unsigned *)s->Commands.Cpu,s->Commands.Size/4,&pass);
        if(!count)return STATUS_INVALID_PARAMETER;
        KeMemoryBarrier();
        NTSTATUS status=GpuSubmit(&a->Hardware,&s->Commands,0,count);
        if(!NT_SUCCESS(status)){a->ComputeFaults++;return status;}
        a->ComputeActive=TRUE;
        s->Fence=a->Hardware.Submitted;s->Address=address;s->Pending=TRUE;*fence=s->Fence;
        return STATUS_SUCCESS;
    }
    a->ComputeActive=FALSE;
#endif
    /* Only CPU-side HDR conversion requires earlier GPU renders to drain first;
       direct GPU-to-framebuffer copy executes in-order on the GPU ring after
       each batch's CACHE_CLEAN and A830BuildGpuCopy's GPU-side WFI (0x26). */
    if(needsConvert && a->Hardware.Submitted>(ULONGLONG)*(volatile ULONG *)a->Hardware.Memory.Cpu)return STATUS_DEVICE_BUSY;
    if(needsConvert) {
        ULONG bpp=A830PixelBytes(activeFormat);
        ULONG hdrPitch=(a->DisplayInfo.Width*4+255)&~255u;
        if(!bpp || !s->Active.Cpu || !s->HdrConvert.Cpu || !s->HdrConvert.Address ||
           pitch<a->DisplayInfo.Width*bpp ||
           (SIZE_T)pitch*(a->DisplayInfo.Height-1)+(SIZE_T)a->DisplayInfo.Width*bpp>sourceBytes)
            return STATUS_INVALID_PARAMETER;
        ConvertScanoutSurface(s,s->Active.Cpu,pitch,activeFormat,
                              a->DisplayInfo.Width,a->DisplayInfo.Height,hdrPitch);
        KeMemoryBarrier();
        source=s->HdrConvert.Address;
        sourceBytes=s->HdrConvert.Size;
        pitch=hdrPitch;
    }
    ULONG count=A830BuildGpuCopy((unsigned *)s->Commands.Cpu,s->Commands.Size/4,
        source,sourceBytes,pitch,destination,destinationBytes,destinationPitch,
        a->DisplayInfo.Width,a->DisplayInfo.Height);
    if(!count)return STATUS_INVALID_PARAMETER;
    KeMemoryBarrier();
    NTSTATUS status=GpuSubmit(&a->Hardware,&s->Commands,0,count);
    if(!NT_SUCCESS(status))return status;
    s->Fence=a->Hardware.Submitted;s->Address=address;s->Pending=TRUE;*fence=s->Fence;
    return STATUS_SUCCESS;
}
NTSTATUS QcomGpuScanoutRetire(PVOID context) {
    A830_ADAPTER *a=context;GPU_SCANOUT *s=a->GpuScanout;
    if(!s)return STATUS_DEVICE_NOT_READY;
    if(!s->Pending)return STATUS_SUCCESS;
    if(!a->Hardware.Online || !a->Hardware.Memory.Cpu)return STATUS_DEVICE_NOT_READY;
    if(a->Hardware.Fault)return (NTSTATUS)a->Hardware.Fault;
    KeMemoryBarrier();
    if((ULONGLONG)*(volatile ULONG *)a->Hardware.Memory.Cpu<s->Fence)return STATUS_PENDING;
    if(A830DpuEnabled(a)) {
        GPU_BO *frame=s->Staging+s->StagingIndex;
        DPU_COPY_ACCESS access={a,frame,s->Address,STATUS_UNSUCCESSFUL};BOOLEAN result=FALSE;
        NTSTATUS status=a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle,QueueCopiedFrame,&access,0,&result);
        if(!NT_SUCCESS(status))return status;
        if(!NT_SUCCESS(access.Status))return access.Status;
        /* WDDM scanout address is acknowledged only by DPU's TE callback. */
    } else {
        InterlockedExchange64((volatile LONG64 *)&a->ScanoutAddress,(LONG64)s->Address);

    }
    s->Pending=FALSE;
    return STATUS_SUCCESS;
}
BOOLEAN QcomGpuScanoutPump(PVOID context) {
    A830_ADAPTER *a=context;GPU_SCANOUT *s=a->GpuScanout;if(!s)return FALSE;
    if(s->Pending) {
        NTSTATUS retired=QcomGpuScanoutRetire(a);
        if(retired==STATUS_PENDING)return FALSE;
        if(!NT_SUCCESS(retired)){InterlockedExchange(&a->Failed,retired);return TRUE;}
        DropRequest(&s->Active);
    }
    if(!s->Active.Valid) {
        REQUEST_ACCESS access={0};access.Adapter=a;access.Take=TRUE;
        NTSTATUS status=SynchronizeRequest(&access);
        if(!NT_SUCCESS(status)){InterlockedExchange(&a->Failed,status);return TRUE;}
        s->Active=access.Request;
    }
    if(s->Active.Valid) {
        NTSTATUS status=QcomGpuScanoutIssue(a,s->Active.Source,s->Active.Size,s->Active.Pitch,s->Active.Address,&s->Fence);
        if(status==STATUS_DEVICE_BUSY)return TRUE;
        if(!NT_SUCCESS(status)){InterlockedExchange(&a->Failed,status);return TRUE;}
        return FALSE;
    }
    REQUEST_ACCESS access={0};access.Adapter=a;access.Release=TRUE;
    NTSTATUS status=SynchronizeRequest(&access);
    if(!NT_SUCCESS(status)){InterlockedExchange(&a->Failed,status);return TRUE;}
    return FALSE;
}
NTSTATUS QcomGpuScanoutStop(PVOID context) {
    A830_ADAPTER *a=context;GPU_SCANOUT *s=a->GpuScanout;if(!s)return STATUS_SUCCESS;
    if(KeGetCurrentIrql()!=PASSIVE_LEVEL)return STATUS_INVALID_DEVICE_STATE;
    if(a->Hardware.Online) {
        NTSTATUS status=GpuWait(&a->Hardware,a->Hardware.Submitted,10000000);
        if(!NT_SUCCESS(status))return status; /* keep borrowed mapping alive */
        if(s->Commands.Address)GpuUnmap(&a->Hardware,0,&s->Commands);
        if(s->HdrConvert.Address)GpuUnmap(&a->Hardware,0,&s->HdrConvert);
#ifdef DADA_UNIFIED_GPU
        if(s->ColorShader.Address)GpuUnmap(&a->Hardware,0,&s->ColorShader);
        if(s->ColorLut.Address)GpuUnmap(&a->Hardware,0,&s->ColorLut);
#endif
        if(s->Frame.Address)GpuUnmap(&a->Hardware,0,&s->Frame);
        for(ULONG i=0;i<2;i++)if(s->Staging[i].Address)GpuUnmap(&a->Hardware,0,s->Staging+i);
    }
    REQUEST_ACCESS access={0};access.Adapter=a;access.Take=TRUE;
    NTSTATUS synchronized=SynchronizeRequest(&access);
    if(!NT_SUCCESS(synchronized))return synchronized;
    DropRequest(&access.Request);DropRequest(&s->Active);s->Pending=FALSE;
    access.Take=FALSE;access.Release=TRUE;
    synchronized=SynchronizeRequest(&access);if(!NT_SUCCESS(synchronized))return synchronized;
    GpuFree(&s->Commands);
    GpuFree(&s->HdrConvert);
#ifdef DADA_UNIFIED_GPU
    GpuFree(&s->ColorShader);
    GpuFree(&s->ColorLut);
#endif
    if(s->Frame.Mdl)IoFreeMdl(s->Frame.Mdl);
    KIRQL old;KeAcquireSpinLock(&a->QueueLock,&old);a->GpuScanout=NULL;KeReleaseSpinLock(&a->QueueLock,old);
    ExFreePoolWithTag(s,GPU_TAG);return STATUS_SUCCESS;
}

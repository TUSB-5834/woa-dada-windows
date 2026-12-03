#include "qcdx_adapter.h"

static ULONG QcdxFormatBpp(D3DDDIFORMAT format) {
    switch (format) {
    case D3DDDIFMT_A8R8G8B8:
    case D3DDDIFMT_X8R8G8B8:
    case D3DDDIFMT_A8B8G8R8:
    case D3DDDIFMT_X8B8G8R8:
    case D3DDDIFMT_A2R10G10B10:
    case D3DDDIFMT_A2B10G10R10:
        return 4u;
    case D3DDDIFMT_R5G6B5:
    case D3DDDIFMT_X1R5G5B5:
    case D3DDDIFMT_A1R5G5B5:
        return 2u;
    case D3DDDIFMT_A8:
        return 1u;
    default:
        return 4u;
    }
}

static ULONG QcdxCurrentFreqKhz(const QCDX_ADAPTER *a, PULONG maxKhzOut) {
    ULONG count = a->Hardware.PerfCount;
    ULONG idx = a->Hardware.PerfIndex;
    ULONG curKhz = (count > 1 && idx && idx < count) ? a->Hardware.PerfKhz[idx]
                 : (count > 1 ? a->Hardware.PerfKhz[1] : 1100000u);
    ULONG maxKhz = count > 1 ? a->Hardware.PerfKhz[count - 1] : 1100000u;
    if (a->Hardware.MaxKhz && a->Hardware.MaxKhz < maxKhz) maxKhz = a->Hardware.MaxKhz;
    if (!maxKhz) maxKhz = 1100000u;
    if (!curKhz) curKhz = maxKhz;
    if (maxKhzOut) *maxKhzOut = maxKhz;
    return curKhz;
}

NTSTATUS APIENTRY QcdxQueryAdapterInfo(HANDLE adapter, const DXGKARG_QUERYADAPTERINFO *q) {
    QCDX_ADAPTER *a = adapter;
    if (!q || !q->pOutputData) return STATUS_INVALID_PARAMETER;

    if (q->Type == DXGKQAITYPE_64BITONLYCAPS) {
        if (q->OutputDataSize < sizeof(DXGK_64_BIT_ONLY_CAPS)) return STATUS_BUFFER_TOO_SMALL;
        DXGK_64_BIT_ONLY_CAPS *c = q->pOutputData;
        RtlZeroMemory(c, sizeof(*c));
        c->SupportsOnly64Bit = 1;
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_DISPLAY_DRIVERCAPS_EXTENSION && a->DisplayActive) {
        if (q->OutputDataSize < sizeof(DXGK_DISPLAY_DRIVERCAPS_EXTENSION)) return STATUS_BUFFER_TOO_SMALL;
        RtlZeroMemory(q->pOutputData, q->OutputDataSize);
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_DRIVERCAPS) {
        if (q->OutputDataSize < sizeof(DXGK_DRIVERCAPS)) return STATUS_BUFFER_TOO_SMALL;
        DXGK_DRIVERCAPS *c = q->pOutputData;
        RtlZeroMemory(c, sizeof(*c));

        c->HighestAcceptableAddress.QuadPart = 0xFFFFFFFFFFFULL;
        c->MemoryManagementCaps.VirtualAddressingSupported = 1;
        c->MemoryManagementCaps.GpuMmuSupported = 1;
        /* WDDM 2.0+ ADAPTER_RENDER::CreateRenderCore requires FlipOnVSyncMmIo even in Render-Only mode */
        c->MemoryManagementCaps.NonCpuVisiblePrimary = 1;
        c->FlipCaps.FlipOnVSyncMmIo = 1;
        if (a->DisplayActive) {
            c->FlipCaps.FlipInterval = 1;
            c->FlipCaps.FlipImmediateMmIo = 1;
            c->FlipCaps.FlipIndependent = 1;
            c->MaxQueuedFlipOnVSync = 1;
            c->SupportSmoothRotation = TRUE;
        }
        c->MaxAllocationListSlotId = 127;
        c->SchedulingCaps.MultiEngineAware = 1;
        c->SchedulingCaps.PreemptionAware = 1;
        c->SchedulingCaps.CancelCommandAware = 1;
        c->GpuEngineTopology.NbAsymetricProcessingNodes = QCDX_NODE_COUNT;
        c->WDDMVersion = DXGKDDI_WDDMv2_9;
        c->PreemptionCaps.GraphicsPreemptionGranularity = D3DKMDT_GRAPHICS_PREEMPTION_DMA_BUFFER_BOUNDARY;
        c->PreemptionCaps.ComputePreemptionGranularity = D3DKMDT_COMPUTE_PREEMPTION_DMA_BUFFER_BOUNDARY;
        c->SupportNonVGA = TRUE;
        c->SupportPerEngineTDR = TRUE;
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_GPUMMUCAPS) {
        if (q->InputDataSize != sizeof(DXGK_QUERYGPUMMUCAPSIN) || !q->pInputData ||
            ((const DXGK_QUERYGPUMMUCAPSIN *)q->pInputData)->PhysicalAdapterIndex ||
            q->OutputDataSize < sizeof(DXGK_GPUMMUCAPS)) {
            return STATUS_INVALID_PARAMETER;
        }
        DXGK_GPUMMUCAPS *c = q->pOutputData;
        RtlZeroMemory(c, sizeof(*c));
        c->ReadOnlyMemorySupported = 1;
        c->NoExecuteMemorySupported = 1;
        c->CacheCoherentMemorySupported = 1;
        c->PageTableUpdateRequireAddressSpaceIdle = 1;
        c->PageTableUpdateMode = DXGK_PAGETABLEUPDATE_CPU_VIRTUAL;
        c->VirtualAddressBitCount = 39;
        c->PageTableLevelCount = 3;
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_PAGETABLELEVELDESC) {
        if (q->InputDataSize != sizeof(DXGK_QUERYPAGETABLELEVELDESCIN) || !q->pInputData ||
            q->OutputDataSize < sizeof(DXGK_PAGE_TABLE_LEVEL_DESC)) {
            return STATUS_INVALID_PARAMETER;
        }
        const DXGK_QUERYPAGETABLELEVELDESCIN *in = q->pInputData;
        if (in->PhysicalAdapterIndex || in->LevelIndex > 2) return STATUS_INVALID_PARAMETER;
        DXGK_PAGE_TABLE_LEVEL_DESC *c = q->pOutputData;
        RtlZeroMemory(c, sizeof(*c));
        c->PageTableIndexBitCount = 9;
        c->PageTableSizeInBytes = PAGE_SIZE;
        c->PageTableAlignmentInBytes = PAGE_SIZE;
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_WDDMDEVICECAPS) {
        if (q->OutputDataSize < sizeof(DXGK_WDDMDEVICECAPS)) return STATUS_BUFFER_TOO_SMALL;
        DXGK_WDDMDEVICECAPS *c = q->pOutputData;
        RtlZeroMemory(c, sizeof(*c));
        c->WDDMVersion = DXGKDDI_WDDMv2_9;
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_NODEPERFDATA) {
        if (q->InputDataSize != sizeof(UINT) || !q->pInputData) return STATUS_INVALID_PARAMETER;
        UINT packed = *(const UINT *)q->pInputData;
        UINT node = packed & 0xFFFFu;
        UINT phys = packed >> 16;
        if (phys || node >= QCDX_NODE_COUNT) return STATUS_INVALID_PARAMETER;
        const ULONG baseSize = (ULONG)FIELD_OFFSET(DXGK_NODE_PERFDATA, MaxTransitionLatency);
        if (q->OutputDataSize < baseSize) return STATUS_BUFFER_TOO_SMALL;
        ULONG maxKhz = 0;
        ULONG curKhz = QcdxCurrentFreqKhz(a, &maxKhz);
        DXGK_NODE_PERFDATA perf = {0};
        perf.Frequency = (ULONGLONG)curKhz * 1000ULL;
        perf.MaxFrequency = (ULONGLONG)maxKhz * 1000ULL;
        perf.MaxFrequencyOC = perf.MaxFrequency;
        perf.MaxTransitionLatency = 1000;
        RtlZeroMemory(q->pOutputData, q->OutputDataSize);
        RtlCopyMemory(q->pOutputData, &perf, min(q->OutputDataSize, (UINT)sizeof(perf)));
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_ADAPTERPERFDATA_CAPS || q->Type == DXGKQAITYPE_ADAPTERPERFDATA) {
        if (q->InputDataSize != sizeof(UINT) || !q->pInputData || *(const UINT *)q->pInputData) {
            return STATUS_INVALID_PARAMETER;
        }
        if (q->Type == DXGKQAITYPE_ADAPTERPERFDATA_CAPS) {
            if (q->OutputDataSize < sizeof(DXGK_ADAPTER_PERFDATACAPS)) return STATUS_BUFFER_TOO_SMALL;
            DXGK_ADAPTER_PERFDATACAPS *c = q->pOutputData;
            RtlZeroMemory(c, sizeof(*c));
            c->TemperatureMax = 1250;
            c->TemperatureWarning = 940;
            return STATUS_SUCCESS;
        }
        if (q->OutputDataSize < sizeof(DXGK_ADAPTER_PERFDATA)) return STATUS_BUFFER_TOO_SMALL;
        LONG temperature = a->Hardware.Thermal ? GpuTemperature(&a->Hardware) : MINLONG;
        if (temperature != MINLONG) InterlockedExchange(&a->LastTemperature, temperature);
        else temperature = InterlockedCompareExchange(&a->LastTemperature, 0, 0);
        DXGK_ADAPTER_PERFDATA *d = q->pOutputData;
        RtlZeroMemory(d, q->OutputDataSize);
        d->Temperature = (ULONG)max(temperature, 0);
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_PHYSICALADAPTERCAPS) {
        if (q->OutputDataSize < sizeof(DXGK_PHYSICALADAPTERCAPS)) return STATUS_BUFFER_TOO_SMALL;
        if (q->InputDataSize != sizeof(DXGK_QUERYPHYSICALADAPTERCAPSIN) || !q->pInputData ||
            ((const DXGK_QUERYPHYSICALADAPTERCAPSIN *)q->pInputData)->PhysicalAdapterIndex) {
            return STATUS_INVALID_PARAMETER;
        }
        if (!a->Dxgk.DeviceHandle) return STATUS_DEVICE_NOT_READY;
        DXGK_PHYSICALADAPTERCAPS *c = q->pOutputData;
        RtlZeroMemory(c, sizeof(*c));
        c->NumExecutionNodes = QCDX_NODE_COUNT;
        c->DxgkPhysicalAdapterHandle = a->Dxgk.DeviceHandle;
        c->Flags.GpuMmuSupported = 1;
        c->PagingNodeIndex = 1;
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_QUERYSEGMENT4) {
        if (q->OutputDataSize < sizeof(DXGK_QUERYSEGMENTOUT4)) return STATUS_BUFFER_TOO_SMALL;
        DXGK_QUERYSEGMENTOUT4 *s = q->pOutputData;
        ULONG segments = 2;
        if (!s->pSegmentDescriptor) {
            s->NbSegment = segments;
            return STATUS_SUCCESS;
        }
        if (s->NbSegment < segments || s->SegmentDescriptorStride < sizeof(DXGK_SEGMENTDESCRIPTOR4)) {
            return STATUS_INVALID_PARAMETER;
        }
        DXGK_SEGMENTDESCRIPTOR4 *d = (PVOID)s->pSegmentDescriptor;
        RtlZeroMemory(d, sizeof(*d));
        d->Flags.CpuVisible = 1;
        d->Flags.PopulatedFromSystemMemory = 1;
        d->BaseAddress.QuadPart = QCDX_SEGMENT_ADDRESS;
        d->CpuTranslatedAddress.QuadPart = a->Memory.Segment.Physical;
        d->Size = A830_SEGMENT_BYTES;
        d->CommitLimit = A830_SEGMENT_BYTES;

        DXGK_SEGMENTDESCRIPTOR4 *aperture = (PVOID)((PUCHAR)s->pSegmentDescriptor + s->SegmentDescriptorStride);
        RtlZeroMemory(aperture, sizeof(*aperture));
        aperture->Flags.Aperture = 1;
        aperture->Flags.CacheCoherent = 1;
        aperture->BaseAddress.QuadPart = QCDX_SHARED_ADDRESS;
        aperture->Size = a->Memory.Shared.Bytes;
        aperture->CommitLimit = a->Memory.Shared.Bytes;

        s->NbSegment = segments;
        s->PagingBufferSegmentId = 0;
        s->PagingBufferSize = QCDX_DMA_BYTES;
        s->PagingBufferPrivateDataSize = sizeof(QCDX_DMA);
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_UMDRIVERPRIVATE) {
        if (q->OutputDataSize == QCT_UMDRIVERPRIVATE_MPO_SIZE) {
            qct_umdriverprivate_mpo_t *mpo = q->pOutputData;
            RtlZeroMemory(mpo, sizeof(*mpo));
            mpo->version = QCT_UMDRIVERPRIVATE_MPO_VERSION;
            mpo->caps = QCT_UMDRIVERPRIVATE_MPO_CAPS;
            mpo->abiMajor = QCT_ABI_MAJOR;
            mpo->abiMinor = QCT_ABI_MINOR;
            return STATUS_SUCCESS;
        }
        if (q->OutputDataSize < QCT_UMDRIVERPRIVATE_SIZE) return STATUS_BUFFER_TOO_SMALL;

        qct_umdriverprivate_t *p = q->pOutputData;
        RtlZeroMemory(p, sizeof(*p));

        ULONG maxKhz = 0;
        (VOID)QcdxCurrentFreqKhz(a, &maxKhz);

        p->size = QCT_UMDRIVERPRIVATE_SIZE;
        p->abiMajor = QCT_ABI_MAJOR;
        p->abiMinor = QCT_ABI_MINOR;

        p->engines[0].chipFamily = QCT_CHIP_FAMILY_A8X;
        p->engines[0].chipId = QCT_CHIP_ID_ADRENO_830;
        p->engines[0].chipRevId = a->ChipRevIdOverride ? a->ChipRevIdOverride : QCT_REVID_ADRENO_830_R1;
        p->engines[0].engineFlags = 0; /* SubmitCommandVirtual path (no HwQueue scheduling) */

        p->adapterStructVersion = QCT_ADAPTER_STRUCT_VERSION;
        p->gmemSizeBytes = QCT_GMEM_SIZE_ADRENO_830;
        p->systemMemSizeMb = a->SystemMemSizeMb ? a->SystemMemSizeMb : 12288u;
        p->activeEngineMask = 1u;
        p->chipRevLow = (uint16_t)(QCT_GSL_CHIP_ID_ADRENO_830 & 0xFFFFu);
        p->displayCaps = a->DisplayActive ? 1u : 0u;

        p->cuSimdInfo = 0x00001803u;
        p->gmemFlags = 0x11u;
        p->shaderCoreMask = 0x3Fu;
        p->highestBankBit = 16u;
        p->gpuMaxFreqKhz = maxKhz;
        p->numShaderPipes = 6u;
        p->timerCaps = 3u;
        p->qpcFreqKhz = (uint32_t)(a->QpcFreqKhz ? a->QpcFreqKhz : 19200u);
        p->alwaysOnTimerKhz = (uint32_t)(a->AlwaysOnKhz ? a->AlwaysOnKhz : 19200u);
        p->ucodeVersionCaps = 1u;

        p->gpuVaBase = QCDX_USER_VA_BASE;
        p->gpuVaApertureInfoLo = 0u;
        p->gpuVaApertureInfoHi = 0u;
        p->gpuVaRangeSize = QCDX_USER_VA_END - QCDX_USER_VA_BASE;

        p->gpuVaMode = QCT_GPUVA_MODE_39BIT_DEFAULT; /* 39-bit SMMUv2 mode matching GPUMMUCAPS */
        p->hwFeatureBits = QCT_HW_FEATURE_BIT2;
        p->smmuCaps = 1u;
        p->preemptionCaps = 1u;

        p->secureMemFlags = QCT_SECUREMEM_FLAG_SUPPORTED;
        p->wddmCaps0 = 1u;
        p->wddmCaps1 = 2u;

        p->featureFlags = QCT_ADAPTER_FEATURE_BASE_MASK |
                          QCT_ADAPTER_FEATURE_BIT7 |
                          QCT_ADAPTER_FEATURE_BIT8 |
                          QCT_ADAPTER_FEATURE_BIT9 |
                          QCT_ADAPTER_FEATURE_BIT11 |
                          QCT_ADAPTER_FEATURE_BIT12 |
                          QCT_ADAPTER_FEATURE_BIT15 |
                          QCT_ADAPTER_FEATURE_BIT17 |
                          QCT_ADAPTER_FEATURE_BIT18;
        p->wddmVersion = 290u;
        p->extraFlags = 0u;

        if (a->RegistryPathAnsi[0]) {
            RtlStringCchCopyA(p->registryPathAnsi, RTL_NUMBER_OF(p->registryPathAnsi), a->RegistryPathAnsi);
        } else {
            RtlStringCchCopyA(p->registryPathAnsi, RTL_NUMBER_OF(p->registryPathAnsi),
                              "SYSTEM\\CurrentControlSet\\Services\\qcdxkm8750");
        }
        InterlockedIncrement(&a->TraceQueryCount);
        QcdxTraceRecord(a, QCT_TRACE_QUERY_ADAPTER, (uint32_t)q->Type, q->OutputDataSize,
                        p->engines[0].chipRevId, STATUS_SUCCESS);
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_HISTORYBUFFERPRECISION) {
        if (q->InputDataSize && (!q->pInputData || q->InputDataSize != sizeof(UINT) ||
                                 *(const UINT *)q->pInputData >= QCDX_NODE_COUNT)) {
            return STATUS_INVALID_PARAMETER;
        }
        if (q->OutputDataSize < sizeof(DXGKARG_HISTORYBUFFERPRECISION)) return STATUS_BUFFER_TOO_SMALL;
        ULONG count = q->OutputDataSize / sizeof(DXGKARG_HISTORYBUFFERPRECISION);
        DXGKARG_HISTORYBUFFERPRECISION *hb = q->pOutputData;
        RtlZeroMemory(q->pOutputData, q->OutputDataSize);
        for (ULONG i = 0; i < count; i++) hb[i].PrecisionBits = 64u;
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_GPUVERSION) {
        if (q->OutputDataSize < sizeof(DXGK_GPUVERSION)) return STATUS_BUFFER_TOO_SMALL;
        if (q->InputDataSize && (q->InputDataSize != sizeof(UINT) || !q->pInputData || *(const UINT *)q->pInputData)) {
            return STATUS_INVALID_PARAMETER;
        }
        DXGK_GPUVERSION *v = q->pOutputData;
        RtlZeroMemory(v, sizeof(*v));
        return RtlStringCchCopyW(v->GpuArchitecture, RTL_NUMBER_OF(v->GpuArchitecture), L"Adreno 830");
    }

    InterlockedIncrement(&a->TraceQueryCount);
    QcdxTraceRecord(a, QCT_TRACE_QUERY_ADAPTER, (uint32_t)q->Type, q->OutputDataSize, 0u, STATUS_NOT_SUPPORTED);
    return STATUS_NOT_SUPPORTED;
}

NTSTATUS APIENTRY QcdxStandardAllocation(HANDLE adapter, DXGKARG_GETSTANDARDALLOCATIONDRIVERDATA *p) {
    if (!p) return STATUS_INVALID_PARAMETER;

    qct_allocation_info_t info;
    RtlZeroMemory(&info, sizeof(info));

    UINT width = 0, height = 0;
    D3DDDIFORMAT format = D3DDDIFMT_X8R8G8B8;
    UINT *pitchOut = NULL;
    uint32_t resType = QCT_RESOURCE_TYPE_TEX2D;

    if (p->StandardAllocationType == D3DKMDT_STANDARDALLOCATION_STAGINGSURFACE && p->pCreateStagingSurfaceData) {
        D3DKMDT_STAGINGSURFACEDATA *s = p->pCreateStagingSurfaceData;
        width = s->Width;
        height = s->Height;
        format = D3DDDIFMT_X8R8G8B8;
        pitchOut = &s->Pitch;
        info.allocFlags = QCT_ALLOC_FLAG_TILED_OR_STAGING;
        info.cpuMemFlags = QCT_CPUMEM_FLAG_CPU_VISIBLE | QCT_CPUMEM_FLAG_CPU_CACHED | QCT_CPUMEM_FLAG_GPUVA_RESIDENT;
    } else if (p->StandardAllocationType == D3DKMDT_STANDARDALLOCATION_SHADOWSURFACE && p->pCreateShadowSurfaceData) {
        D3DKMDT_SHADOWSURFACEDATA *s = p->pCreateShadowSurfaceData;
        width = s->Width;
        height = s->Height;
        format = s->Format;
        pitchOut = &s->Pitch;
        info.allocFlags = QCT_ALLOC_FLAG_TILED_OR_STAGING;
        info.cpuMemFlags = QCT_CPUMEM_FLAG_CPU_VISIBLE | QCT_CPUMEM_FLAG_CPU_CACHED | QCT_CPUMEM_FLAG_GPUVA_RESIDENT;
    } else if (p->StandardAllocationType == D3DKMDT_STANDARDALLOCATION_SHAREDPRIMARYSURFACE && p->pCreateSharedPrimarySurfaceData) {
        D3DKMDT_SHAREDPRIMARYSURFACEDATA *s = p->pCreateSharedPrimarySurfaceData;
        if (s->VidPnSourceId) return STATUS_INVALID_PARAMETER;
        width = s->Width;
        height = s->Height;
        format = s->Format;
        info.flags0 = 1u;
        info.allocFlags = (1u << 17); /* Primary scanout surface (Segment 1) */
        info.vidPnSourceOrDepth = s->VidPnSourceId;
        info.cpuMemFlags = QCT_CPUMEM_FLAG_GPUVA_RESIDENT | QCT_CPUMEM_FLAG_SHAREABLE;
    } else {
        return STATUS_NOT_SUPPORTED;
    }

    ULONG bpp = QcdxFormatBpp(format);
    ULONGLONG limit = GPU_BUFFER_LIMIT;
    if (adapter) {
        QCDX_ADAPTER *a = adapter;
        if (a->Memory.Shared.Bytes && a->Memory.Shared.Bytes < limit) limit = a->Memory.Shared.Bytes;
    }
    if (!width || !height || width > limit / bpp) return STATUS_INVALID_PARAMETER;

    ULONG pitch = (width * bpp + 255u) & ~255u;
    if (height > limit / pitch) return STATUS_INVALID_PARAMETER;

    ULONGLONG alignedSize = (((ULONGLONG)pitch * height) + PAGE_SIZE - 1) & ~(ULONGLONG)(PAGE_SIZE - 1);
    if (!alignedSize || alignedSize > limit) return STATUS_INVALID_PARAMETER;

    info.size = QCT_ALLOC_MIN_SIZE;
    info.crc32 = 0;
    info.allocationSize = alignedSize;
    info.alignment = PAGE_SIZE;
    info.numSubresources = 1;
    info.resourceType = resType;
    info.format = (uint32_t)format;
    info.bpp = bpp;
    info.primaryWidth = width;
    info.primaryHeight = height;
    info.mipLevels = 1;
    info.arraySize = 1;
    info.sampleCount = 1;
    info.subresources[0].width = width;
    info.subresources[0].height = height;
    info.subresources[0].depth = 1;
    info.subresources[0].alignedWidth = width;
    info.subresources[0].alignedHeight = height;
    info.subresources[0].sliceOrPlaneCount = 1;
    info.subresources[0].pitchBytes = pitch;
    info.subresources[0].slicePitchBytes = (uint32_t)alignedSize;

    if (p->pAllocationPrivateDriverData && p->AllocationPrivateDriverDataSize < sizeof(info)) {
        return STATUS_BUFFER_TOO_SMALL;
    }
    p->AllocationPrivateDriverDataSize = sizeof(info);
    p->ResourcePrivateDriverDataSize = 0;
    if (p->pAllocationPrivateDriverData) {
        RtlCopyMemory(p->pAllocationPrivateDriverData, &info, sizeof(info));
        if (pitchOut) *pitchOut = pitch;
    }
    return STATUS_SUCCESS;
}

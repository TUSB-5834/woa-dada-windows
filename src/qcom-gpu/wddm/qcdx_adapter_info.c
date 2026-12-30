#include "qcdx_adapter.h"
#include "qcdx_iris_vpu.h"

static ULONG QcdxFormatBpp(D3DDDIFORMAT format) {
    switch (format) {
    case D3DDDIFMT_A16B16G16R16F:
        return 8u;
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
        /* Support both 64-bit (ARM64X) and 32-bit (WoW64 x86/CHPE) user-mode drivers. */
        c->SupportsOnly64Bit = 0;
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_DISPLAY_DRIVERCAPS_EXTENSION && a->DisplayActive) {
        if (q->OutputDataSize < sizeof(DXGK_DISPLAY_DRIVERCAPS_EXTENSION)) return STATUS_BUFFER_TOO_SMALL;
        DXGK_DISPLAY_DRIVERCAPS_EXTENSION *ext = q->pOutputData;
        RtlZeroMemory(ext, q->OutputDataSize);
        if (a->EnableHdr10 != 0u && QcdxDpuEnabled(a)) {
            /*
             * Match official 32.0.181.0 qcdxkm8480.sys (0x14073830c): report HdrFP16ScanoutSupport
             * OR HdrARGB10ScanoutSupport mutually exclusively. When both bits are set, Windows 11
             * DWM prefers 32-bit ARGB10 (fmt=24), which 181.0 qcdx11arm64xum.dll rejects for MPO.
             */
            if (a->EnableHdrFp16 != 0u) {
                ext->HdrFP16ScanoutSupport = 1;
            } else {
                ext->HdrARGB10ScanoutSupport = 1;
            }
            ext->Hdr10MetadataSupport = 1;
        }
        if (a->EnableLtpoVrr != 0u) {
            /*
             * Windows 11 dxgkrnl ADAPTER_DISPLAY::Initialize (0x1401012fc: tbnz w8, #1)
             * strips VirtualRefreshRateSupport (bit 5) unless VirtualModeSupport (bit 1)
             * is also reported in DXGK_DISPLAY_DRIVERCAPS_EXTENSION.
             */
            ext->VirtualModeSupport = 1;
            ext->VirtualRefreshRateSupport = 1;
        }
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_INTEGRATED_DISPLAY_DESCRIPTOR2 &&
        a->DisplayActive && a->EnableHdr10 != 0u && QcdxDpuEnabled(a)) {
        if (q->InputDataSize < sizeof(DXGK_QUERYINTEGRATEDDISPLAYIN) || !q->pInputData) {
            return STATUS_INVALID_PARAMETER;
        }
        const DXGK_QUERYINTEGRATEDDISPLAYIN *in = q->pInputData;
        if (in->TargetId != 0u) return STATUS_INVALID_PARAMETER;
        if (q->OutputDataSize < sizeof(DXGK_QUERYINTEGRATEDDISPLAYOUT2)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        DXGK_QUERYINTEGRATEDDISPLAYOUT2 *out = q->pOutputData;
        RtlZeroMemory(out, sizeof(*out));
        out->Flags.Value = 0u;
        out->NativeTiming = QcdxDisplaySignalForRate(a, 120u);
        out->LinkCapabilities.Value = 0u;
        out->LinkCapabilities.WideColorSpace = 1;
        out->LinkCapabilities.HighColorSpace = 1;
        out->LinkCapabilities.DynamicColorSpace = 1;
        out->LinkCapabilities.DynamicBitsPerColorChannel = 1;
        if (a->EnableLtpoVrr != 0u) {
            out->LinkCapabilities.VariableRefresh = 1;
        }
        /* Match Xiaomi 15 OLED DCI-P3 10-bit CIE xy chromaticity in EDID */
        out->Colorimetry.RedPoint.cx   = 696u; /* 0.6797 * 1024 */
        out->Colorimetry.RedPoint.cy   = 328u; /* 0.3203 * 1024 */
        out->Colorimetry.GreenPoint.cx = 271u; /* 0.2646 * 1024 */
        out->Colorimetry.GreenPoint.cy = 707u; /* 0.6904 * 1024 */
        out->Colorimetry.BluePoint.cx  = 154u; /* 0.1504 * 1024 */
        out->Colorimetry.BluePoint.cy  = 61u;  /* 0.0596 * 1024 */
        out->Colorimetry.WhitePoint.cx = 320u; /* 0.3125 * 1024 */
        out->Colorimetry.WhitePoint.cy = 337u; /* 0.3291 * 1024 */
        /* Luminance in 1/10000 nits */
        ULONG peakNits = a->HdrPeakNits ? a->HdrPeakNits : 1600u;
        out->Colorimetry.MinLuminance = 50u;                 /* 0.005 nits OLED black */
        out->Colorimetry.MaxLuminance = peakNits * 10000u;   /* 1600 nits peak HBM */
        out->Colorimetry.MaxFullFrameLuminance = 10000000u;  /* 1000 nits full-frame */
        out->Colorimetry.FormatBitDepths.Value = 0u;
        out->Colorimetry.FormatBitDepths.Rgb = 0x06u;        /* 8bpc | 10bpc */
        out->Colorimetry.StandardColorimetryFlags.Value = 0u;
        out->Colorimetry.StandardColorimetryFlags.BT2020RGB = 1;
        out->Colorimetry.StandardColorimetryFlags.ST2084 = 1;
        out->DisplayTechnology = 3u; /* DXGK_DT_OLED */
        out->IntendedUsage = 1u;     /* DXGK_DU_GENERIC */
        out->Instance = 0u;
        out->DescriptorType = 1u;    /* DXGK_DDT_EDID */
        out->DitheringSupport.Value = 0u;
        out->DitheringSupport.Rgb = 0x06u; /* 8bpc | 10bpc */
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_QUERYTARGETGAMMACAPS &&
        a->DisplayActive && a->EnableHdr10 != 0u && QcdxDpuEnabled(a)) {
        if (q->InputDataSize < sizeof(DXGK_QUERYTARGETGAMMACAPSIN) || !q->pInputData) {
            return STATUS_INVALID_PARAMETER;
        }
        const DXGK_QUERYTARGETGAMMACAPSIN *in = q->pInputData;
        if (in->TargetId != 0u) return STATUS_INVALID_PARAMETER;
        if (q->OutputDataSize < sizeof(DXGK_TARGET_GAMMA_CAPS)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        DXGK_TARGET_GAMMA_CAPS *out = q->pOutputData;
        RtlZeroMemory(out, sizeof(*out));
        out->Version = DXGK_TARGET_GAMMA_CAPS_VERSION_1;

        ULONG fZero = 0x00000000u; /* 0.0f */
        ULONG fOne  = 0x3F800000u; /* 1.0f */
        ULONG fNeg4 = 0xC0800000u; /* -4.0f */
        ULONG fPos4 = 0x40800000u; /* +4.0f */

        out->LookupTable1DDegammaCap.NumberOfLUTEntries = 4096u;
        out->LookupTable1DDegammaCap.GammaDataCap.DataType = DXGK_GAMMA_DATA_TYPE_FIXED_POINT;
        out->LookupTable1DDegammaCap.GammaDataCap.BitCountOfInteger = 1u;
        out->LookupTable1DDegammaCap.GammaDataCap.BitCountOfFraction = 12u;
        RtlCopyMemory(&out->LookupTable1DDegammaCap.GammaDataCap.NumericRangeMin, &fZero, sizeof(fZero));
        RtlCopyMemory(&out->LookupTable1DDegammaCap.GammaDataCap.NumericRangeMax, &fOne, sizeof(fOne));

        out->ColorMatrix3x3Cap.MatrixSizeX = 3u;
        out->ColorMatrix3x3Cap.MatrixSizeY = 3u;
        out->ColorMatrix3x3Cap.GammaDataCap.DataType = DXGK_GAMMA_DATA_TYPE_FIXED_POINT;
        out->ColorMatrix3x3Cap.GammaDataCap.BitCountOfInteger = 3u;
        out->ColorMatrix3x3Cap.GammaDataCap.BitCountOfFraction = 15u;
        RtlCopyMemory(&out->ColorMatrix3x3Cap.GammaDataCap.NumericRangeMin, &fNeg4, sizeof(fNeg4));
        RtlCopyMemory(&out->ColorMatrix3x3Cap.GammaDataCap.NumericRangeMax, &fPos4, sizeof(fPos4));

        out->LookupTable1DRegammaCap.NumberOfLUTEntries = 4096u;
        out->LookupTable1DRegammaCap.GammaDataCap.DataType = DXGK_GAMMA_DATA_TYPE_FIXED_POINT;
        out->LookupTable1DRegammaCap.GammaDataCap.BitCountOfInteger = 1u;
        out->LookupTable1DRegammaCap.GammaDataCap.BitCountOfFraction = 12u;
        RtlCopyMemory(&out->LookupTable1DRegammaCap.GammaDataCap.NumericRangeMin, &fZero, sizeof(fZero));
        RtlCopyMemory(&out->LookupTable1DRegammaCap.GammaDataCap.NumericRangeMax, &fOne, sizeof(fOne));
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_DRIVERCAPS) {
        if (q->OutputDataSize < sizeof(DXGK_DRIVERCAPS)) return STATUS_BUFFER_TOO_SMALL;
        DXGK_DRIVERCAPS *c = q->pOutputData;
        RtlZeroMemory(c, sizeof(*c));

        c->HighestAcceptableAddress.QuadPart = 0xFFFFFFFFFFFULL;
        c->MemoryManagementCaps.VirtualAddressingSupported = 1;
        c->MemoryManagementCaps.GpuMmuSupported = 1;
        c->MemoryManagementCaps.CrossAdapterResource = 1;
        c->MemoryManagementCaps.CrossAdapterResourceTexture = 1;
        /* WDDM 2.0+ ADAPTER_RENDER::CreateRenderCore requires FlipOnVSyncMmIo even in Render-Only mode */
        c->MemoryManagementCaps.NonCpuVisiblePrimary = 0;
        c->MemoryManagementCaps.SectionBackedPrimary = 1;
        c->FlipCaps.FlipOnVSyncMmIo = 1;
        if (a->DisplayActive) {
            c->FlipCaps.FlipOnVSyncWithNoWait = 1;
            c->FlipCaps.FlipOnVSyncMmIo = 1;
            c->FlipCaps.FlipInterval = 1;
            c->FlipCaps.FlipImmediateMmIo = 1;
            c->FlipCaps.FlipIndependent = 1;
            c->MaxQueuedFlipOnVSync = 1;
            c->MaxHwQueuedFlips = 0;
            c->SupportSmoothRotation = TRUE;
            if (a->EnableHwCursor != 0u && QcdxDpuEnabled(a)) {
                c->MaxPointerWidth = 128u;
                c->MaxPointerHeight = 128u;
                c->PointerCaps.Color = 1;
            }
            if (a->EnableHdr10 != 0u && QcdxDpuEnabled(a)) {
                c->ColorTransformCaps.Gamma_Rgb256x3x16 = 1;
                c->ColorTransformCaps.Transform_3x4Matrix = 1;
                c->ColorTransformCaps.Transform_3x4Matrix_WideColor = 1;
                c->ColorTransformCaps.Transform_3x4Matrix_HighColor = 1;
                c->ColorTransformCaps.Transform_Matrix_V2 = 1;
            }
        }
        c->MaxAllocationListSlotId = 127;
        c->SchedulingCaps.MultiEngineAware = 1;
        c->SchedulingCaps.PreemptionAware = 1;
        c->SchedulingCaps.CancelCommandAware = 1;
        c->SchedulingCaps.VSyncPowerSaveAware = 0;
        c->SchedulingCaps.HwQueuePacketCap = a->HwSchedActive ? 4u : 0u;
        c->SchedulingCaps.NativeGpuFence = a->NativeGpuFenceActive ? 1u : 0u;
        c->GpuEngineTopology.NbAsymetricProcessingNodes = QcdxActiveNodes(a);
        c->WDDMVersion = DXGKDDI_WDDMv3_2;
        if (a->Hardware.EnableMultiRing && (a->Hardware.PreemptLevel == 1u || a->Hardware.PreemptLevel == 2u)) {
            c->PreemptionCaps.GraphicsPreemptionGranularity = D3DKMDT_GRAPHICS_PREEMPTION_PRIMITIVE_BOUNDARY;
            c->PreemptionCaps.ComputePreemptionGranularity = D3DKMDT_COMPUTE_PREEMPTION_DISPATCH_BOUNDARY;
        } else if (a->Hardware.EnableMultiRing && a->Hardware.PreemptLevel == 3u) {
            c->PreemptionCaps.GraphicsPreemptionGranularity = D3DKMDT_GRAPHICS_PREEMPTION_DMA_BUFFER_BOUNDARY;
            c->PreemptionCaps.ComputePreemptionGranularity = D3DKMDT_COMPUTE_PREEMPTION_DISPATCH_BOUNDARY;
        } else {
            c->PreemptionCaps.GraphicsPreemptionGranularity = D3DKMDT_GRAPHICS_PREEMPTION_DMA_BUFFER_BOUNDARY;
            c->PreemptionCaps.ComputePreemptionGranularity = D3DKMDT_COMPUTE_PREEMPTION_DMA_BUFFER_BOUNDARY;
        }
        c->SupportNonVGA = TRUE;
        c->SupportPerEngineTDR = TRUE;
        c->SupportDirectFlip = (a->DisplayActive && a->EnableDirectFlipMpo >= 1u) ? TRUE : FALSE;
        ULONG maxMpoPlanes = QcdxDpuMaxMpoPlanes(a);
        if (a->DisplayActive && a->EnableDirectFlipMpo >= 2u && maxMpoPlanes >= 2u) {
            c->MaxOverlayPlanes = maxMpoPlanes;
            c->SupportMultiPlaneOverlay = TRUE;
            c->SupportMultiPlaneOverlayImmediateFlip = TRUE;
            c->MaxQueuedMultiPlaneOverlayFlipVSync = 1u;
            if (c->MaxQueuedFlipOnVSync < 1u) {
                c->MaxQueuedFlipOnVSync = 1u;
            }
            c->FlipCaps.FlipOnVSyncMmIo = 1;
            c->MiscCaps.CursorDoesNotSupportXorBlendWithMultiPlaneOverlay = 1;
            a->MpoReportedCaps = TRUE;
        } else {
            a->MpoReportedCaps = FALSE;
        }
        c->MiscCaps.IndependentVidPnVSyncControl = a->DisplayActive ? 1 : 0;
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
        c->ZeroInPteSupported = a->EnableZeroPte ? 1u : 0u;
        c->CacheCoherentMemorySupported = 1;
        /* Match official qcdxkm8750.sys (0x1400a141c -> 0x407): ARMv8 SMMUv2 supports atomic
           64-bit PTE updates without draining the address space and never caches invalid PTEs. */
        c->PageTableUpdateRequireAddressSpaceIdle = 0;
        c->InvalidTlbEntriesNotCached = 1;
        c->PageTableUpdateMode = DXGK_PAGETABLEUPDATE_CPU_VIRTUAL;
        c->VirtualAddressBitCount = QcdxVaBits(a);
        c->PageTableLevelCount = QcdxPtLevels(a);
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_PAGETABLELEVELDESC) {
        if (q->InputDataSize != sizeof(DXGK_QUERYPAGETABLELEVELDESCIN) || !q->pInputData ||
            q->OutputDataSize < sizeof(DXGK_PAGE_TABLE_LEVEL_DESC)) {
            return STATUS_INVALID_PARAMETER;
        }
        const DXGK_QUERYPAGETABLELEVELDESCIN *in = q->pInputData;
        if (in->PhysicalAdapterIndex || in->LevelIndex >= QcdxPtLevels(a)) return STATUS_INVALID_PARAMETER;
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
        c->WDDMVersion = DXGKDDI_WDDMv3_2;
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_NATIVE_FENCE_CAPS) {
        if (q->OutputDataSize < sizeof(DXGK_NATIVE_FENCE_CAPS)) return STATUS_BUFFER_TOO_SMALL;
        DXGK_NATIVE_FENCE_CAPS *c = q->pOutputData;
        RtlZeroMemory(c, sizeof(*c));
        if (a->NativeGpuFenceActive) {
            c->MonitoredValueStride = 8u;
            c->MapToGpuSystemProcess = TRUE;
            c->MinimumAddress = QCDX_USER_VA_BASE;
            c->MaximumAddress = QcdxUserVaEnd(a) - 1ULL;
        }
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_DIRTYBITTRACKINGCAPS) {
        if (q->OutputDataSize < sizeof(DXGK_DIRTY_BIT_TRACKING_CAPS)) return STATUS_BUFFER_TOO_SMALL;
        DXGK_DIRTY_BIT_TRACKING_CAPS *c = q->pOutputData;
        RtlZeroMemory(c, sizeof(*c));
        return STATUS_SUCCESS;
    }

    if (q->Type == DXGKQAITYPE_NODEPERFDATA) {
        if (q->InputDataSize != sizeof(UINT) || !q->pInputData) return STATUS_INVALID_PARAMETER;
        UINT packed = *(const UINT *)q->pInputData;
        UINT node = packed & 0xFFFFu;
        UINT phys = packed >> 16;
        if (phys || node >= QcdxActiveNodes(a)) return STATUS_INVALID_PARAMETER;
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
            c->TemperatureWarning = a->Hardware.ThermalTargetDeciC ? a->Hardware.ThermalTargetDeciC : 1100;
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
        c->NumExecutionNodes = QcdxActiveNodes(a);
        c->DxgkPhysicalAdapterHandle = a->Dxgk.DeviceHandle;
        c->Flags.GpuMmuSupported = 1;
        c->PagingNodeIndex = QcdxIrisGetPagingNodePure(a->EnableIrisVpu);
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
        if (a->DisplayActive && a->EnableDirectFlipMpo >= 1u) {
            /*
             * Required by WDDM 2.0+ dxgmms2!VIDMM_GLOBAL::Init (+0x1ba0/+0x1ba9) and
             * dxgkrnl!DXGADAPTER::Initialize: without at least one DirectFlip segment,
             * dxgkrnl clears BOTH SupportDirectFlip (+0xc0b) and SupportMultiPlaneOverlay
             * (+0xc0c), preventing DxgkDdiGetMultiPlaneOverlayCaps / MPO3 from ever firing.
             */
            d->Flags.DirectFlip = 1;
        }
        d->BaseAddress.QuadPart = QCDX_SEGMENT_ADDRESS;
        d->CpuTranslatedAddress.QuadPart = a->Memory.Segment.Physical;
        d->Size = a->Memory.Segment.Size;
        d->CommitLimit = a->Memory.Segment.Size;

        DXGK_SEGMENTDESCRIPTOR4 *aperture = (PVOID)((PUCHAR)s->pSegmentDescriptor + s->SegmentDescriptorStride);
        RtlZeroMemory(aperture, sizeof(*aperture));
        aperture->Flags.Aperture = 1;
        aperture->Flags.CpuVisible = 1;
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
        if (!a->UmdRegistrySynced && KeGetCurrentIrql() == PASSIVE_LEVEL) {
            QcdxEnsureUmdRegistryDefaults(a, QcdxDpuUbwcActive(a));
        }
        if (q->OutputDataSize == QCT_UMDRIVERPRIVATE_MPO_SIZE) {
            qct_umdriverprivate_mpo_t *mpo = q->pOutputData;
            RtlZeroMemory(mpo, sizeof(*mpo));
            mpo->version = QCT_UMDRIVERPRIVATE_MPO_VERSION;
            mpo->payloadSize = QCT_UMDRIVERPRIVATE_MPO_PAYLOAD_SIZE;
            mpo->abiMajor = QCT_ABI_MAJOR;
            mpo->abiMinor = QCT_ABI_MINOR;
            ULONG maxMpoPlanes = (a->DisplayActive && a->EnableDirectFlipMpo >= 2u && QcdxDpuEnabled(a))
                                 ? QcdxDpuMaxMpoPlanes(a) : 1u;
            if (maxMpoPlanes >= 2u) {
                mpo->groups[0].maxPlanes = maxMpoPlanes;
                mpo->groups[0].maxStretchFactorBits = 0x41000000u; /* 8.0f */
                mpo->groups[0].maxShrinkFactorBits = 0x3E800000u;  /* 0.25f */
                mpo->groups[0].overlayCaps = QCT_MPO_CAP_RGB |
                                             QCT_MPO_CAP_YUV |
                                             QCT_MPO_CAP_BILINEAR_FILTER;
                mpo->sources[0].vidPnSourceId = 0u;
                mpo->sources[0].maxPlanes = maxMpoPlanes;
            } else {
                mpo->groups[0].maxPlanes = 1u;
                mpo->groups[0].maxStretchFactorBits = 0x3F800000u; /* 1.0f */
                mpo->groups[0].maxShrinkFactorBits = 0x3F800000u;  /* 1.0f */
                mpo->groups[0].overlayCaps = QCT_MPO_CAP_RGB;
                mpo->sources[0].vidPnSourceId = 0u;
                mpo->sources[0].maxPlanes = 1u;
            }
            for (UINT s = 1u; s < 4u; s++) {
                mpo->sources[s].vidPnSourceId = 0xFFFFFFFFu;
                mpo->sources[s].maxPlanes = 0u;
            }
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

        /*
         * Official public Qualcomm qcdx8480 UMDs (qcdx11arm64xum.dll / qcdx12arm64xum.dll)
         * omit 0x70D500 from their qcgpuarm64xcompilercore.DLL QCC_ASICID switch table,
         * causing DX11/DX12 shader compilation to fail if chipId == 0x70D500.
         * Pairing chipId = 0x70D600 (QCT_CHIP_ID_ADRENO_8440) with chipRevId = 0xD5000014
         * (Adreno 830 R1) enables native A8x shader compilation while keeping all Adreno 830
         * hardware UBWC / GMEM / A2D paths intact (verified live on DX11 2D/3D, DWM, Vulkan).
         */
        ULONG chipRevId = a->ChipRevIdOverride ? a->ChipRevIdOverride : QCT_REVID_ADRENO_830_R1;
        ULONG chipId = a->ChipIdOverride ? a->ChipIdOverride : QCT_CHIP_ID_ADRENO_8440;
        if (!a->ChipIdOverride) {
            if ((chipRevId >> 24) == 0xD7u) {
                chipId = QCT_CHIP_ID_ADRENO_8480;
            }
        } else if (chipId == QCT_CHIP_ID_ADRENO_830 && IoIs32bitProcess(NULL)) {
            /*
             * Qualcomm's 32-bit qcdx12chpeum.dll / qcdx12x86um.dll (32.0.141.366) omit 0x70D500
             * from A8xSettings::InitChipOverrides (+0xFD43C, returning E_NOTIMPL -> NULL deref
             * at +0x10200), whereas 64-bit qcdx12arm64xum.dll includes 0x70D500 natively.
             * Report 0x70D600 to 32-bit WoW64 callers (paired with WOW6432Node 0x8fc519b3=0)
             * while keeping native 0x70D500 + UBWC 5.0 for all 64-bit DX11/DX12/Vulkan callers.
             */
            chipId = QCT_CHIP_ID_ADRENO_8440;
        }
        uint32_t engineFlags = (a->HwSchedActive ? QCT_ENGINE_FLAG_HW_SCHEDULING : 0u) |
                               (a->NativeGpuFenceActive ? QCT_ENGINE_FLAG_NATIVE_FENCE : 0u);
        QcdxIrisPopulateAdapterEnginesAndCapsPure(a->EnableIrisVpu, a->EnableMultiNode,
                                                  chipId, chipRevId, engineFlags, p);

        p->adapterStructVersion = QCT_ADAPTER_STRUCT_VERSION;
        p->gmemSizeBytes = QCT_GMEM_SIZE_ADRENO_830;
        p->systemMemSizeMb = a->SystemMemSizeMb ? a->SystemMemSizeMb : 12288u;
        /*
         * libgsluser_qcom.dll (0x1802b69b8) loads UMDRIVERPRIVATE+0x19C via 16-bit `ldrh`,
         * which truncates 32-bit A8xx SQE ucode version 0x01500081 below qcvkarm64xum.dll's
         * 32-bit threshold 0x01500052 (0x180429240) if non-zero! Keep +0x19C/+0x19E = 0 in KMD
         * (which passes 0x18042923c `cbz w1` even without proxy), while gsl_proxy's
         * gsl_device_getinfo_ext populates the full 32-bit 0x01500081 in pfp_ucode_ver (+0x38).
         */
        p->sqeUcodeVer = 0u;
        p->meUcodeVer = 0u;
        /*
         * displayCaps bit 0 (+0x318) advertises DPU UBWC/Macrotile primary scanout support
         * to Qualcomm UMDs (qcdxkm8480.sys 0x140737334, qcdx11arm64xum.dll 0x1800fbfe8).
         * Advertise 1u only when native SM8750 DPU12 UBWC direct scanout is active.
         */
        p->displayCaps = QcdxDpuUbwcActive(a) ? 1u : 0u;
        /*
         * Qualcomm 32.0.181.0 qcdxkm8480.sys (0x140736de8) populates UMDRIVERPRIVATE+0x35C
         * with EFIChipInfoFamilyType, which qcdx11arm64xum.dll!DxgiCheckMPOColorSpaceSupport
         * (0x18006F3D0) checks against {113,136,161,167,168} for FP16 (10) and P010 (104) HDR MPO.
         * Report 136 (0x88, Glymur / SC8480XP) — native flagship family of 181.0 qcdx8480 UMDs.
         */
        p->cuSimdInfo = 136u;
        p->gmemFlags = 0x11u;
        /*
         * libgsluser_qcom.dll (0x1802b6988) reads highest_bank_bit from UMDRIVERPRIVATE+0x36C
         * (hwProductInfo[4..7] & 0x7F); populate both +0x36C and +0x388 for full ABI parity.
         */
        {
            uint32_t hbb36c = 16u;
            RtlCopyMemory(p->hwProductInfo + 4, &hbb36c, sizeof(hbb36c));
        }
        p->shaderCoreMask = 0x3Fu;
        p->highestBankBit = 16u;
        p->gpuMaxFreqKhz = maxKhz;
        p->numShaderPipes = 6u;
        p->timerCaps = 3u;
        p->qpcFreqKhz = (uint32_t)(a->QpcFreqKhz ? a->QpcFreqKhz : 19200u);
        p->alwaysOnTimerKhz = (uint32_t)(a->AlwaysOnKhz ? a->AlwaysOnKhz : 19200u);
        p->ucodeVersionCaps = 1u;

        /*
         * Official qcdxkm8480.sys (sub_140757E70 / sub_140758A00 / sub_140736BC0):
         *   +0x3B0..+0x3B7 (gpuVaApertureInfoLo/Hi) = UcheTrapBase (0x1FFFFFFFFF000ULL)
         *   +0x3B8..+0x3BF (gpuVaRangeSize)         = GmemVirtualAddress (0x04000000ULL)
         * Both MUST match gpu.c Core() hardware register programming so A830 3D GMEM
         * rendering (qcdx11 / qcdx12 / qcvk) hits on-chip GMEM instead of faulting.
         */
        p->gpuVaBase = QCDX_USER_VA_BASE;
        p->gpuVaApertureInfoLo = (uint32_t)(QCDX_UCHE_TRAP_BASE & 0xFFFFFFFFULL);
        p->gpuVaApertureInfoHi = (uint32_t)(QCDX_UCHE_TRAP_BASE >> 32);
        p->gpuVaRangeSize = QCDX_GMEM_VA_BASE;

        /*
         * When 48-bit 4-level SMMUv2 is active (VirtualAddressBitCount = 48) and
         * EnableGpuSvm is enabled, report QCT_GPUVA_MODE_47BIT (47 = 48 - 1, matching
         * official qcdxkm8480.sys 0x140736fb8) for 64-bit user processes so
         * qcdx12arm64xum.dll (0x18002b3d0 / 0x180113184), qcdx11arm64xum.dll (0x180036ad0),
         * and libgsluser.dll (0x180596cd8 / 0x18059c7c8) enable 1:1 47-bit SVM across
         * [4 GiB .. 0x7FFEFFFFFFFF].
         * Keep QCT_GPUVA_MODE_NON_SVM_39BIT (49, >48) for:
         *   - 39-bit SMMUv2 fallback (Va48Active == 0, avoids VirtualAlloc2 VAD leak loop)
         *   - EnableGpuSvm == 0 (safe fallback / hot-reloadable A/B switch)
         *   - 32-bit WOW64 processes (IoIs32bitProcess(NULL) == TRUE), whose user VA space
         *     lies entirely inside [0 .. 4 GiB), reserved by KMD for GMEM + kernel tables.
         */
        uint32_t gpuVaMode = QCT_GPUVA_MODE_NON_SVM_39BIT;
        if (QcdxVa48Active(a) && a->EnableGpuSvm != 0u && !IoIs32bitProcess(NULL)) {
            gpuVaMode = (a->EnableGpuSvm == 2u) ? QCT_GPUVA_MODE_48BIT : QCT_GPUVA_MODE_47BIT;
        }
        p->gpuVaMode = gpuVaMode;
        /*
         * When 48-bit 4-level SMMUv2 is active (VirtualAddressBitCount = 48 >= 40), set
         * QCT_HW_FEATURE_BIT2 (bit 2) so qcdx12arm64xum.dll (0x1800b7c6c) advertises full
         * DirectX 12 Ultimate: Feature Level 12_2 (0xC200) + RaytracingTier 1.1 alongside
         * MeshShaderTier 1, VRS Tier 2, SamplerFeedback Tier 1.0, and Shader Model 6.8.
         * On 39-bit 3-level fallback, keep hwFeatureBits = 0 (Feature Level 12_1).
         */
        p->hwFeatureBits = QcdxVa48Active(a) ? QCT_HW_FEATURE_BIT2 : 0u;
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
        p->wddmVersion = 320u;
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
                                 *(const UINT *)q->pInputData >= QcdxActiveNodes(a))) {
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

    if (adapter && ((QCDX_ADAPTER *)adapter)->NativeGpuFenceActive &&
        p->StandardAllocationType == D3DKMDT_STANDARDALLOCATION_FENCESTORAGE &&
        p->pCreateFenceStorageData) {
        D3DKMDT_FENCESTORAGESURFACEDATA *fs = p->pCreateFenceStorageData;
        RtlZeroMemory(&fs->AllocationInfo, sizeof(fs->AllocationInfo));
        fs->AllocationInfo.Size = PAGE_SIZE;
        fs->AllocationInfo.PitchAlignedSize = PAGE_SIZE;
        fs->AllocationInfo.Alignment = PAGE_SIZE;
        fs->AllocationInfo.SupportedReadSegmentSet = 2u;
        fs->AllocationInfo.SupportedWriteSegmentSet = 2u;
        fs->AllocationInfo.PreferredSegment.Value = 0u;
        fs->AllocationInfo.PreferredSegment.SegmentId0 = 2u;
        fs->AllocationInfo.Flags.CpuVisible = 1u;
        fs->AllocationInfo.Flags.Cached = 1u;

        info.size = QCT_ALLOC_MIN_SIZE;
        info.allocationSize = PAGE_SIZE;
        info.alignment = PAGE_SIZE;
        info.numSubresources = 1u;
        info.resourceType = QCT_RESOURCE_TYPE_BUFFER;
        info.format = (uint32_t)D3DDDIFMT_UNKNOWN;
        info.bpp = 1u;
        info.mipLevels = 1u;
        info.arraySize = 1u;
        info.sampleCount = 1u;
        info.cpuMemFlags = QCT_CPUMEM_FLAG_CPU_VISIBLE | QCT_CPUMEM_FLAG_CPU_CACHED | QCT_CPUMEM_FLAG_GPUVA_RESIDENT;
        if (p->pAllocationPrivateDriverData && p->AllocationPrivateDriverDataSize < sizeof(info)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        p->AllocationPrivateDriverDataSize = sizeof(info);
        p->ResourcePrivateDriverDataSize = 0;
        if (p->pAllocationPrivateDriverData) {
            RtlCopyMemory(p->pAllocationPrivateDriverData, &info, sizeof(info));
        }
        return STATUS_SUCCESS;
    }

    if (p->StandardAllocationType == D3DKMDT_STANDARDALLOCATION_STAGINGSURFACE && p->pCreateStagingSurfaceData) {
        D3DKMDT_STAGINGSURFACEDATA *s = p->pCreateStagingSurfaceData;
        width = s->Width;
        height = s->Height;
        format = D3DDDIFMT_X8R8G8B8;
        pitchOut = &s->Pitch;
        info.allocFlags = 0u;
        info.cpuMemFlags = QCT_CPUMEM_FLAG_CPU_VISIBLE | QCT_CPUMEM_FLAG_CPU_CACHED | QCT_CPUMEM_FLAG_GPUVA_RESIDENT;
    } else if (p->StandardAllocationType == D3DKMDT_STANDARDALLOCATION_SHADOWSURFACE && p->pCreateShadowSurfaceData) {
        D3DKMDT_SHADOWSURFACEDATA *s = p->pCreateShadowSurfaceData;
        width = s->Width;
        height = s->Height;
        format = s->Format;
        pitchOut = &s->Pitch;
        info.allocFlags = 0u;
        info.cpuMemFlags = QCT_CPUMEM_FLAG_CPU_VISIBLE | QCT_CPUMEM_FLAG_CPU_CACHED | QCT_CPUMEM_FLAG_GPUVA_RESIDENT;
    } else if (p->StandardAllocationType == D3DKMDT_STANDARDALLOCATION_SHAREDPRIMARYSURFACE && p->pCreateSharedPrimarySurfaceData) {
        D3DKMDT_SHAREDPRIMARYSURFACEDATA *s = p->pCreateSharedPrimarySurfaceData;
        ULONG maxSources = (adapter && ((QCDX_ADAPTER *)adapter)->NumVidPnSources > 1u)
                           ? ((QCDX_ADAPTER *)adapter)->NumVidPnSources : 1u;
        if (s->VidPnSourceId >= maxSources) return STATUS_INVALID_PARAMETER;
        width = s->Width;
        height = s->Height;
        format = s->Format;
        info.flags0 = 1u;
        info.allocFlags = 1u; /* Primary scanout surface */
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
    ULONG refreshHz = 60u;
    if (adapter) {
        QCDX_ADAPTER *a = adapter;
        if (a->RefreshRate) refreshHz = a->RefreshRate;
    }
    info.primaryWidth = refreshHz;  /* +0x4C: RefreshRate.Numerator */
    info.primaryHeight = 1u;        /* +0x50: RefreshRate.Denominator */
    info.mipLevels = 1;
    info.arraySize = 1;
    info.sampleCount = 1;
    info.subresources[0].width = width;
    info.subresources[0].height = height;
    info.subresources[0].depth = pitch; /* +0xEC: actual row pitch in bytes in qcdxkm8480 */
    info.subresources[0].alignedWidth = width;
    info.subresources[0].alignedHeight = height;
    info.subresources[0].sliceOrPlaneCount = (uint32_t)alignedSize;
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

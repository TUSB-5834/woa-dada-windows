/*
 * Unified UEFI GOP Linear-Framebuffer Display Layer for qcdxkm8750.sys.
 *
 * Acquires the inherited Xiaomi 15 UEFI GOP linear framebuffer (0xFC800000,
 * 1200x2670 X8R8G8B8) via DxgkCbAcquirePostDisplayOwnership, exposes a single
 * WDDM 2.9 VidPN source/target with Xiaomi 15 EDID, scans out DWM primaries
 * from Segment 1 to the GOP framebuffer on flip/vsync, and cleanly releases
 * POST display ownership on StopDeviceAndReleasePostDisplayOwnership.
 *
 * Zero modification to dada_adreno.sys files; graceful fallback to render-only
 * if no POST display ownership is available.
 */

#include "qcdx_adapter.h"
#include "../../dada-display/rates.h"
#include "../../dada-display/dod/target-mode.h"

static const ULONG QcdxSupportedRates[DADA_RATE_COUNT] = {24u, 30u, 40u, 60u, 90u, 120u};

static BOOLEAN QcdxRotationSupported(D3DKMDT_VIDPN_PRESENT_PATH_ROTATION r) {
    return r == D3DKMDT_VPPR_IDENTITY ||
           r == D3DKMDT_VPPR_ROTATE90 ||
           r == D3DKMDT_VPPR_ROTATE180 ||
           r == D3DKMDT_VPPR_ROTATE270;
}

static BOOLEAN QcdxDisplayFormatSupported(D3DDDIFORMAT fmt) {
    return fmt == D3DDDIFMT_X8R8G8B8 ||
           fmt == D3DDDIFMT_A8R8G8B8 ||
           fmt == D3DDDIFMT_A8B8G8R8 ||
           fmt == D3DDDIFMT_X8B8G8R8 ||
           fmt == D3DDDIFMT_A2B10G10R10;
}

static NTSTATUS QcdxDisplayLayout(const DXGK_DISPLAY_INFORMATION *d, SIZE_T *bytes) {
    if (!d || !d->Width || !d->Height || d->Width > 16384u || d->Height > 16384u ||
        d->Pitch < d->Width * 4u || !d->PhysicAddress.QuadPart ||
        !QcdxDisplayFormatSupported(d->ColorFormat) ||
        d->Pitch > QCDX_SEGMENT_BYTES / d->Height) {
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }
    *bytes = (SIZE_T)d->Pitch * d->Height;
    return STATUS_SUCCESS;
}

D3DKMDT_VIDEO_SIGNAL_INFO QcdxDisplaySignalForRate(const QCDX_ADAPTER *a, ULONG hz) {
    if (!DadaRateSupported(hz)) hz = 120u;
    D3DKMDT_VIDEO_SIGNAL_INFO s;
    RtlZeroMemory(&s, sizeof(s));
    s.VideoStandard = D3DKMDT_VSS_OTHER;
    s.ActiveSize.cx = a->DisplayInfo.Width;
    s.ActiveSize.cy = a->DisplayInfo.Height;
    if (a->DisplayInfo.Width == 1200u && a->DisplayInfo.Height == 2670u) {
        /* Match Xiaomi 15 EDID/DT active+blanking timings (1264x2760). */
        s.TotalSize.cx = 1264u;
        s.TotalSize.cy = 2760u;
    } else {
        s.TotalSize = s.ActiveSize;
    }
    s.VSyncFreq.Numerator = hz;
    s.VSyncFreq.Denominator = 1u;
    s.HSyncFreq.Numerator = s.TotalSize.cy * hz;
    s.HSyncFreq.Denominator = 1u;
    s.PixelRate = (SIZE_T)s.TotalSize.cx * s.TotalSize.cy * hz;
    s.ScanLineOrdering = D3DDDI_VSSLO_PROGRESSIVE;
    s.AdditionalSignalInfo.VSyncFreqDivider = 0u;
    return s;
}

static ULONG QcdxSignalRate(const QCDX_ADAPTER *a, const D3DKMDT_VIDEO_SIGNAL_INFO *s) {
    if (!a || !s ||
        s->ActiveSize.cx != a->DisplayInfo.Width ||
        s->ActiveSize.cy != a->DisplayInfo.Height ||
        s->ScanLineOrdering != D3DDDI_VSSLO_PROGRESSIVE ||
        !s->VSyncFreq.Denominator) {
        return 0u;
    }
    if (s->VSyncFreq.Numerator == D3DKMDT_FREQUENCY_NOTSPECIFIED &&
        s->VSyncFreq.Denominator == D3DKMDT_FREQUENCY_NOTSPECIFIED) {
        return 120u;
    }
    for (ULONG i = 0; i < DADA_RATE_COUNT; i++) {
        if ((UINT64)s->VSyncFreq.Denominator * QcdxSupportedRates[i] == (UINT64)s->VSyncFreq.Numerator) {
            return QcdxSupportedRates[i];
        }
    }
    /* Accept EDID-quantized refresh rates within +/- 1.5 Hz of a supported rate. */
    ULONGLONG num = s->VSyncFreq.Numerator;
    ULONGLONG den = s->VSyncFreq.Denominator;
    for (ULONG i = 0; i < DADA_RATE_COUNT; i++) {
        ULONGLONG lo = den * (QcdxSupportedRates[i] * 100ULL - 150ULL);
        ULONGLONG hi = den * (QcdxSupportedRates[i] * 100ULL + 150ULL);
        if (num * 100ULL >= lo && num * 100ULL <= hi) {
            return QcdxSupportedRates[i];
        }
    }
    return 0u;
}

static BOOLEAN QcdxPathSupport(D3DKMDT_VIDPN_PRESENT_PATH *path,
                               const DXGKARG_ENUMVIDPNCOFUNCMODALITY *args) {
    BOOLEAN changed = FALSE;
    BOOLEAN pivot = (args->EnumPivot.VidPnSourceId == path->VidPnSourceId &&
                     args->EnumPivot.VidPnTargetId == path->VidPnTargetId);
    if (!(pivot && args->EnumPivotType == D3DKMDT_EPT_SCALING) &&
        path->ContentTransformation.Scaling == D3DKMDT_VPPS_UNPINNED) {
        RtlZeroMemory(&path->ContentTransformation.ScalingSupport,
                      sizeof(path->ContentTransformation.ScalingSupport));
        path->ContentTransformation.ScalingSupport.Identity = 1;
        changed = TRUE;
    }
    if (!(pivot && args->EnumPivotType == D3DKMDT_EPT_ROTATION) &&
        path->ContentTransformation.Rotation == D3DKMDT_VPPR_UNPINNED) {
        RtlZeroMemory(&path->ContentTransformation.RotationSupport,
                      sizeof(path->ContentTransformation.RotationSupport));
        path->ContentTransformation.RotationSupport.Identity = 1;
        path->ContentTransformation.RotationSupport.Offset0 = 1;
        path->ContentTransformation.RotationSupport.Rotate90 = 1;
        path->ContentTransformation.RotationSupport.Rotate180 = 1;
        path->ContentTransformation.RotationSupport.Rotate270 = 1;
        changed = TRUE;
    }
    return changed;
}

NTSTATUS QcdxDisplayStart(QCDX_ADAPTER *a, PHYSICAL_ADDRESS fallbackFb, ULONG fallbackFbLen) {
    a->DisplayActive = FALSE;
    a->Visible = FALSE;
    a->PanelReady = FALSE;
    a->PanelOn = TRUE;
    a->AdapterOn = TRUE;
    a->MonitorOn = TRUE;
    a->AddedPanelGccAhb = FALSE;
    a->AddedPanelDispAhb = FALSE;
    a->Brightness = 50u;
    a->BrightnessMillinits = 300000u;
    a->Brightness3Active = FALSE;
    a->BacklightOptimization = 0u;
    a->PanelDbv = 1378u;
    a->HbmActive = FALSE;
    a->DcDimmingActive = TRUE;
    a->EffectivePeakNits = 600u;
    a->OutputWireColorSpace = D3DDDI_OUTPUT_WIRE_COLOR_SPACE_G22_P709;
    a->SelectedWireFormat = 0u;
    a->HdrActive = FALSE;
    a->LastPlane0ColorSpace = D3DDDI_COLOR_SPACE_RGB_FULL_G22_NONE_P709;
    a->SdrWhiteLevelNits = 200u;
    a->HdrMetadataValid = FALSE;
    a->HdrMaxMasteringNits = 0u;
    a->HdrMinMastering10k = 0u;
    a->HdrMaxCllNits = 0u;
    a->HdrMaxFallNits = 0u;
    RtlZeroMemory(&a->AdjustedColorimetry, sizeof(a->AdjustedColorimetry));
    InterlockedExchange(&a->HdrSyncPending, 0);
    a->LastHdrLutPeakNits = 0u;
    a->LastHdrLutColorGen = 0u;
    a->LastHdrLutOsGammaGen = 0u;
    a->LastHdrLutActive = FALSE;
    a->OsGamma = NULL;
    a->ColorConfig = NULL;
    a->ColorAppliedGeneration = 0u;
    a->LastColorPollTime = 0ULL;
    a->LastColorStatusValid = FALSE;
    RtlZeroMemory(&a->LastColorStatus, sizeof(a->LastColorStatus));
    InterlockedExchange(&a->PanelSyncPending, 0);
    a->PanelGcc = NULL;
    a->PanelClocks = NULL;
    KeInitializeMutex(&a->DisplayPowerLock, 0);
    a->Framebuffer = NULL;
    a->FramebufferSize = 0;
    a->RefreshRate = 120u;
    a->PhysicalRefreshRate = 120u;
    a->RefreshSynced = FALSE;
    a->LtpoActive = FALSE;
    InterlockedExchange(&a->LtpoWakePending, 0);
    InterlockedExchange(&a->LtpoTransitions, 0);
    a->DisplayStartTime = KeQueryInterruptTime();
    InterlockedExchange64(&a->LastFlipTime, (LONG64)a->DisplayStartTime);
    a->ScanoutOffset = 0;
    a->ScanoutPitch = 0;
    a->ScanoutSegment = 0;
    a->ScanoutBytes = 0;
    a->ScanoutAddress = 0;
    a->PresentedAddress = 0;
    a->ScanoutCpu = NULL;
    InterlockedExchange(&a->FlipPending, 0);
    InterlockedExchange(&a->VsyncEnabled, 0);
    ExInitializeRundownProtection(&a->ScanoutAccess);

    RtlZeroMemory(&a->DisplayInfo, sizeof(a->DisplayInfo));
    a->DisplayInfo.TargetId = D3DDDI_ID_UNINITIALIZED;
    SIZE_T fbSize = 0;
    BOOLEAN havePost = FALSE;
    if (a->Dxgk.DxgkCbAcquirePostDisplayOwnership) {
        NTSTATUS status = a->Dxgk.DxgkCbAcquirePostDisplayOwnership(a->Dxgk.DeviceHandle, &a->DisplayInfo);
        if (NT_SUCCESS(status) && NT_SUCCESS(QcdxDisplayLayout(&a->DisplayInfo, &fbSize))) {
            havePost = TRUE;
        }
    }
    if (!havePost) {
        /*
         * During a live hot-restart after BasicDisplay took POST ownership at boot,
         * DxgkCbAcquirePostDisplayOwnership returns Width=0. Fall back to the ACPI
         * _CRS UEFI GOP framebuffer resource (Xiaomi 15 1200x2670 X8R8G8B8) so the
         * POST device satisfies dxgkrnl's display requirement without a reboot.
         */
        const ULONG defaultWidth = 1200u;
        const ULONG defaultHeight = 2670u;
        const ULONG defaultPitch = defaultWidth * 4u;
        if (!fallbackFb.QuadPart || fallbackFbLen < defaultPitch * defaultHeight) {
            return STATUS_SUCCESS;
        }
        RtlZeroMemory(&a->DisplayInfo, sizeof(a->DisplayInfo));
        a->DisplayInfo.Width = defaultWidth;
        a->DisplayInfo.Height = defaultHeight;
        a->DisplayInfo.Pitch = defaultPitch;
        a->DisplayInfo.ColorFormat = D3DDDIFMT_X8R8G8B8;
        a->DisplayInfo.PhysicAddress = fallbackFb;
        a->DisplayInfo.TargetId = 0;
        a->DisplayInfo.AcpiId = 0;
        if (!NT_SUCCESS(QcdxDisplayLayout(&a->DisplayInfo, &fbSize))) {
            return STATUS_SUCCESS;
        }
    }
    PUCHAR map = MmMapIoSpaceEx(a->DisplayInfo.PhysicAddress, fbSize, PAGE_READWRITE | PAGE_WRITECOMBINE);
    if (!map) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    a->Framebuffer = map;
    a->FramebufferSize = fbSize;
    a->Visible = TRUE;
    a->DisplayActive = TRUE;
    {
        DADA_COLOR_CONFIG *cfg = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*cfg), QCDX_TAG);
        if (cfg) {
            DadaColorInitDefault(cfg);
            a->ColorConfig = cfg;
        }
        QCDX_OS_GAMMA *osg = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*osg), QCDX_TAG);
        if (osg) {
            RtlZeroMemory(osg, sizeof(*osg));
            a->OsGamma = osg;
        }
    }
    return STATUS_SUCCESS;
}

static ULONG QcdxReadDispReg(PUCHAR base, ULONG offset) {
    return READ_REGISTER_ULONG((PULONG)(base + offset));
}

static __inline ULONG QcdxBacklightDbv(UCHAR brightness) {
    return 25u + (2706u * (ULONG)brightness + 50u) / 100u;
}

static NTSTATUS QcdxPanelStartClocksLocked(QCDX_ADAPTER *a) {
    PHYSICAL_ADDRESS gccAddr;
    gccAddr.QuadPart = 0x127000;
    if (!a->PanelGcc) {
        a->PanelGcc = MmMapIoSpaceEx(gccAddr, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    }
    if (!a->PanelGcc) return STATUS_INSUFFICIENT_RESOURCES;
    ULONG axi = QcdxReadDispReg(a->PanelGcc, 0x8u);
    ULONG gccAhb = QcdxReadDispReg(a->PanelGcc, 0x4u);
    if (axi == MAXULONG || gccAhb == MAXULONG || !(axi & 1u)) return STATUS_DEVICE_NOT_READY;
    if (!(gccAhb & 1u)) {
        WRITE_REGISTER_ULONG((PULONG)(a->PanelGcc + 0x4u), gccAhb | 1u);
        KeMemoryBarrier();
        a->AddedPanelGccAhb = TRUE;
    }
    for (ULONG i = 0; i < 1000u; i++) {
        gccAhb = QcdxReadDispReg(a->PanelGcc, 0x4u);
        if (gccAhb == MAXULONG) return STATUS_IO_DEVICE_ERROR;
        if ((gccAhb & 1u) && ((gccAhb & 2u) || !(gccAhb & 0x80000000u) || ((gccAhb >> 28) & 7u) == 2u)) break;
        if (i == 999u) return STATUS_IO_TIMEOUT;
        KeStallExecutionProcessor(10);
    }

    PHYSICAL_ADDRESS dispAddr;
    dispAddr.QuadPart = 0xAF08000;
    if (!a->PanelClocks) {
        a->PanelClocks = MmMapIoSpaceEx(dispAddr, 0x2000, PAGE_READWRITE | PAGE_NOCACHE);
    }
    if (!a->PanelClocks) return STATUS_INSUFFICIENT_RESOURCES;
    ULONG power = QcdxReadDispReg(a->PanelClocks, 0x1004u);
    ULONG clock = QcdxReadDispReg(a->PanelClocks, 0xB0u);
    if (power == MAXULONG || clock == MAXULONG || !(power & (1u << 16))) return STATUS_DEVICE_NOT_READY;
    if (!(clock & 1u)) {
        WRITE_REGISTER_ULONG((PULONG)(a->PanelClocks + 0xB0u), clock | 1u);
        KeMemoryBarrier();
        a->AddedPanelDispAhb = TRUE;
    }
    for (ULONG i = 0; i < 1000u; i++) {
        clock = QcdxReadDispReg(a->PanelClocks, 0xB0u);
        if (clock == MAXULONG) return STATUS_IO_DEVICE_ERROR;
        if ((clock & 1u) && ((clock & 2u) || !(clock & 0x80000000u) || ((clock >> 28) & 7u) == 2u)) {
            return STATUS_SUCCESS;
        }
        KeStallExecutionProcessor(10);
    }
    return STATUS_IO_TIMEOUT;
}

static VOID QcdxPanelStop(QCDX_ADAPTER *a) {
    if (!a) return;
    KeWaitForSingleObject(&a->DisplayPowerLock, Executive, KernelMode, FALSE, NULL);
    a->PanelReady = FALSE;
    if (a->PanelClocks) {
        ULONG clock = QcdxReadDispReg(a->PanelClocks, 0xB0u);
        if (a->AddedPanelDispAhb && clock != MAXULONG) {
            WRITE_REGISTER_ULONG((PULONG)(a->PanelClocks + 0xB0u), clock & ~1u);
            KeMemoryBarrier();
        }
        MmUnmapIoSpace(a->PanelClocks, 0x2000);
        a->PanelClocks = NULL;
    }
    a->AddedPanelDispAhb = FALSE;
    if (a->PanelGcc) {
        ULONG gccAhb = QcdxReadDispReg(a->PanelGcc, 0x4u);
        if (a->AddedPanelGccAhb && gccAhb != MAXULONG) {
            WRITE_REGISTER_ULONG((PULONG)(a->PanelGcc + 0x4u), gccAhb & ~1u);
            KeMemoryBarrier();
        }
        MmUnmapIoSpace(a->PanelGcc, PAGE_SIZE);
        a->PanelGcc = NULL;
    }
    a->AddedPanelGccAhb = FALSE;
    KeReleaseMutex(&a->DisplayPowerLock, FALSE);
}

static NTSTATUS QcdxPanelEnsureReadyLocked(QCDX_ADAPTER *a) {
    if (a->PanelReady) return STATUS_SUCCESS;
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_DEVICE_NOT_READY;
    NTSTATUS status = QcdxPanelStartClocksLocked(a);
    if (!NT_SUCCESS(status)) return status;
    ULONG response[4] = {0}, irq = 0;
    LARGE_INTEGER retryDelay;
    retryDelay.QuadPart = -50000LL; /* 5 ms */
    for (ULONG attempt = 0; attempt < 6u; attempt++) {
        status = DadaPanelRead(0x52u, response, &irq);
        if (status != STATUS_DEVICE_BUSY) break;
        KeDelayExecutionThread(KernelMode, FALSE, &retryDelay);
    }
    if (NT_SUCCESS(status) && (response[0] >> 24) != 0x22u) {
        status = STATUS_IO_DEVICE_ERROR;
    }
    if (NT_SUCCESS(status)) {
        ULONG dbv = (response[0] >> 8) & 0xFFFFu;
        if (dbv < 25u) dbv = 25u;
        if (dbv > 6143u) dbv = 6143u;
        ULONG sdrDbv = (dbv > 2731u) ? 2731u : dbv;
        a->PanelDbv = dbv;
        a->HbmActive = (dbv > 2731u);
        a->Brightness = (UCHAR)min(100u, ((sdrDbv - 25u) * 100u + 1353u) / 2706u);
        a->EffectivePeakNits = a->HbmActive
            ? (600u + ((dbv - 2731u) * 1000u) / (6143u - 2731u))
            : max(100u, (600u * sdrDbv) / 2731u);
        if (!a->Brightness3Active) {
            ULONG initNits = a->HbmActive ? a->EffectivePeakNits : max(2u, (600u * sdrDbv) / 2731u);
            a->BrightnessMillinits = initNits * 1000u;
        }
        a->PanelReady = TRUE;
    }
    return status;
}

static ULONG QcdxMillinitsToDbv(const QCDX_ADAPTER *a, ULONG mNits,
                                BOOLEAN *allowHbm, ULONG *peakNitsOut) {
    ULONG peakMax = (a && a->HdrPeakNits >= 600u && a->HdrPeakNits <= 1600u) ? a->HdrPeakNits : 1600u;
    ULONG maxMnits = peakMax * 1000u;
    if (mNits < 2000u) mNits = 2000u;
    if (mNits > maxMnits) mNits = maxMnits;
    if (mNits <= 600000u) {
        ULONG dbv = 25u + (ULONG)(((ULONGLONG)(mNits - 2000u) * (2731u - 25u) + 299000ULL) / 598000ULL);
        if (dbv < 25u) dbv = 25u;
        if (dbv > 2731u) dbv = 2731u;
        *allowHbm = FALSE;
        if (peakNitsOut) *peakNitsOut = max(2u, (mNits + 500u) / 1000u);
        return dbv;
    }
    ULONG hbmSpan = (peakMax > 600u) ? ((peakMax - 600u) * 1000u) : 1000000u;
    ULONG dbv = 2731u + (ULONG)(((ULONGLONG)(mNits - 600000u) * (5200u - 2731u) + (hbmSpan / 2u)) / hbmSpan);
    if (dbv < 2732u) dbv = 2732u;
    if (dbv > 5200u) dbv = 5200u;
    *allowHbm = TRUE;
    if (peakNitsOut) *peakNitsOut = (mNits + 500u) / 1000u;
    return dbv;
}

static ULONG QcdxComputeTargetDbv(const QCDX_ADAPTER *a, UCHAR brightness,
                                  BOOLEAN *allowHbm, ULONG *peakNitsOut) {
    ULONG peakMax = (a && a->HdrPeakNits >= 600u && a->HdrPeakNits <= 1600u) ? a->HdrPeakNits : 1600u;
    if (a && a->HdrActive) {
        /*
         * Map Windows Brightness3 normal slider range (2..600 nits = 0..100%) smoothly
         * across the full OLED HDR physical envelope (40 nits at 0% up to HdrPeakNits
         * HBM at 100%, or direct millinits if OS explicitly requests >600 nits Boost).
         * Combined with the fixed-reference DSPP PQ->Gamma2.2 3D LUT, the system
         * brightness slider scales overall luminance smoothly without canceling itself out
         * and unlocks real 601..1600 nit HBM headroom in the upper slider range.
         */
        ULONG reqMnits = a->Brightness3Active ? a->BrightnessMillinits : (peakMax * 1000u);
        ULONG targetMnits;
        if (reqMnits <= 600000u) {
            ULONG clamped = (reqMnits < 2000u) ? 2000u : reqMnits;
            ULONG minHdr = 40000u; /* 40 nits peak at 0% slider (comfortable in dark room) */
            ULONG maxHdr = peakMax * 1000u;
            targetMnits = minHdr + (ULONG)(((ULONGLONG)(clamped - 2000u) * (maxHdr - minHdr) + 299000ULL) / 598000ULL);
        } else {
            targetMnits = reqMnits;
        }
        return QcdxMillinitsToDbv(a, targetMnits, allowHbm, peakNitsOut);
    }

    ULONG sdrDbv = 0u;
    ULONG baseNits = 0u;
    if (a && a->Brightness3Active) {
        sdrDbv = QcdxMillinitsToDbv(a, a->BrightnessMillinits, allowHbm, &baseNits);
    } else {
        sdrDbv = QcdxBacklightDbv(brightness);
        *allowHbm = FALSE;
        baseNits = max(100u, (600u * sdrDbv) / 2731u);
    }

    ULONG flags = (a && a->ColorConfig && a->ColorAppliedGeneration)
                  ? a->ColorConfig->Flags
                  : DADA_COLOR_FLAG_DITHER;
    if ((flags & DADA_COLOR_FLAG_VIDEO_HBM) && a && a->ColorConfig && a->ColorConfig->VideoBoostPct) {
        ULONG pct = min(a->ColorConfig->VideoBoostPct, 100u);
        ULONG extra = ((5200u - 2731u) * pct + 50u) / 100u;
        ULONG dbv = sdrDbv + extra;
        if (dbv > 5200u) dbv = 5200u;
        *allowHbm = (dbv > 2731u);
        if (peakNitsOut) {
            *peakNitsOut = 600u + ((dbv > 2731u ? (dbv - 2731u) : 0u) * 1000u) / (6143u - 2731u);
        }
        return dbv;
    }
    if (peakNitsOut) *peakNitsOut = baseNits;
    return sdrDbv;
}

static NTSTATUS QcdxPanelApplyStateLocked(QCDX_ADAPTER *a, UCHAR brightnessOverride,
                                          BOOLEAN useOverride, BOOLEAN forceDc) {
    if (!a || !a->PanelOn || a->Stopping) return STATUS_DEVICE_NOT_READY;
    NTSTATUS status = QcdxPanelEnsureReadyLocked(a);
    if (!NT_SUCCESS(status)) return status;

    UCHAR effBrightness = useOverride ? brightnessOverride : a->Brightness;
    BOOLEAN allowHbm = FALSE;
    ULONG peakNits = 600u;
    ULONG dbv = QcdxComputeTargetDbv(a, effBrightness, &allowHbm, &peakNits);

    ULONG response[4] = {0}, irq = 0, previous = 0;
    LARGE_INTEGER retryDelay;
    retryDelay.QuadPart = -50000LL; /* 5 ms */
    status = STATUS_DEVICE_NOT_READY;
    for (ULONG attempt = 0; attempt < 6u; attempt++) {
        status = DadaPanelBrightnessEx(dbv, allowHbm, response, &irq, &previous);
        if (status != STATUS_DEVICE_BUSY) break;
        KeDelayExecutionThread(KernelMode, FALSE, &retryDelay);
    }
    if (NT_SUCCESS(status)) {
        a->PanelDbv = dbv;
        a->Brightness = effBrightness;
        a->HbmActive = (dbv > 2731u);
        a->EffectivePeakNits = peakNits;
    }

    BOOLEAN wantDc = a->DcDimmingActive;
    if (a->ColorConfig && a->ColorAppliedGeneration) {
        wantDc = (a->ColorConfig->Flags & DADA_COLOR_FLAG_DC_DIM) ? TRUE : FALSE;
    }
    if (forceDc || wantDc != a->DcDimmingActive) {
        ULONG dcIrq = 0;
        ULONG physHz = a->PhysicalRefreshRate ? a->PhysicalRefreshRate : 120u;
        NTSTATUS dcSt = DadaPanelSetDcDimmingForRate(wantDc, physHz, &dcIrq);
        if (NT_SUCCESS(dcSt)) {
            a->DcDimmingActive = wantDc;
        }
    }

    QcdxTraceRecord(a, 0xFAu,
                    ((a->PanelDbv & 0xFFFFu) << 16) | ((ULONG)a->Brightness << 8) |
                    ((a->HbmActive ? 2u : 0u) | (a->DcDimmingActive ? 1u : 0u)),
                    a->EffectivePeakNits,
                    a->ColorAppliedGeneration,
                    status);
    return status;
}

static NTSTATUS QcdxPanelApplyRateLocked(QCDX_ADAPTER *a, ULONG hz, BOOLEAN isLtpo, BOOLEAN drainDpu) {
    if (!a || !a->PanelOn || a->Stopping) return STATUS_DEVICE_NOT_READY;
    if (!DadaRateSupported(hz) && hz != 10u && hz != 1u) return STATUS_INVALID_PARAMETER;
    NTSTATUS status = QcdxPanelEnsureReadyLocked(a);
    if (!NT_SUCCESS(status)) return status;
    if (drainDpu) {
        QcdxDpuPreparePanelOff(a);
    }
    ULONG completed = 0, irq = 0;
    status = DadaPanelSetRateSkipEx(hz, a->DcDimmingActive, &completed, &irq);
    if (NT_SUCCESS(status)) {
        QcdxDpuSetPhysicalRate(a, hz);
        a->PhysicalRefreshRate = hz;
        a->RefreshSynced = TRUE;
        a->LtpoActive = (hz != a->RefreshRate);
        if (isLtpo) {
            InterlockedIncrement(&a->LtpoTransitions);
        }
    }
    QcdxTraceRecord(a, 0xF9u,
                    (a->RefreshRate << 16) | (hz & 0xFFFFu),
                    ((a->LtpoActive ? 1u : 0u) << 24) |
                    ((ULONG)InterlockedCompareExchange(&a->LtpoTransitions, 0, 0) & 0xFFFFFFu),
                    completed, status);
    return status;
}

static NTSTATUS QcdxDisplaySetTargetRate(QCDX_ADAPTER *a, ULONG hz) {
    if (!a || !DadaRateSupported(hz)) return STATUS_INVALID_PARAMETER;
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_DEVICE_STATE;
    QcdxReloadLtpoConfig(a);
    InterlockedExchange64(&a->LastFlipTime, (LONG64)KeQueryInterruptTime());

    KeWaitForSingleObject(&a->DisplayPowerLock, Executive, KernelMode, FALSE, NULL);
    a->RefreshRate = hz;
    NTSTATUS status = STATUS_SUCCESS;
    if (!a->PanelOn) {
        a->RefreshSynced = FALSE;
        a->LtpoActive = FALSE;
        a->PhysicalRefreshRate = hz;
    } else if (!a->RefreshSynced && hz == 120u) {
        /*
         * UEFI already initializes the panel at 120 Hz. Match DadaRateActionSyncOnly:
         * defer all DSI panel I/O until an explicit non-120 Hz switch or post-boot LTPO.
         */
        QcdxDpuSetPhysicalRate(a, 120u);
        a->PhysicalRefreshRate = 120u;
        a->RefreshSynced = TRUE;
        a->LtpoActive = FALSE;
        status = STATUS_SUCCESS;
    } else if (a->RefreshSynced && a->PhysicalRefreshRate == hz) {
        QcdxDpuSetPhysicalRate(a, hz);
        a->LtpoActive = FALSE;
        status = STATUS_SUCCESS;
    } else {
        status = QcdxPanelApplyRateLocked(a, hz, FALSE, TRUE);
    }
    KeReleaseMutex(&a->DisplayPowerLock, FALSE);

    if (NT_SUCCESS(status)) {
        QcdxWakeVsync(a);
        QcdxWakeDisplay(a);
    }
    return status;
}

static VOID QcdxDisplayLtpoTick(QCDX_ADAPTER *a, ULONGLONG *nextWaitOut) {
    if (nextWaitOut) *nextWaitOut = 0ULL;
    if (!a || !a->DisplayActive || a->Stopping || !a->PanelOn || !a->RefreshSynced) {
        return;
    }

    BOOLEAN wakeReq = InterlockedExchange(&a->LtpoWakePending, 0) != 0;
    ULONG targetHz = DadaRateSupported(a->RefreshRate) ? a->RefreshRate : 120u;

    if (a->EnableLtpoVrr != 0u && a->PhysicalRefreshRate != targetHz &&
        (!a->LtpoEnabled || !a->LtpoIdleHz || wakeReq || !a->LtpoActive)) {
        KeWaitForSingleObject(&a->DisplayPowerLock, Executive, KernelMode, FALSE, NULL);
        if (a->PanelOn && !a->Stopping && a->RefreshSynced) {
            targetHz = DadaRateSupported(a->RefreshRate) ? a->RefreshRate : 120u;
            if (a->PhysicalRefreshRate != targetHz &&
                (!a->LtpoEnabled || !a->LtpoIdleHz || wakeReq || !a->LtpoActive)) {
                (VOID)QcdxPanelApplyRateLocked(a, targetHz, FALSE, TRUE);
            }
        }
        KeReleaseMutex(&a->DisplayPowerLock, FALSE);
    }

    if (!a->LtpoEnabled) {
        return;
    }

    ULONG idleHz = a->LtpoIdleHz;
    if (!idleHz || targetHz <= idleHz) {
        if (a->PhysicalRefreshRate != targetHz) {
            KeWaitForSingleObject(&a->DisplayPowerLock, Executive, KernelMode, FALSE, NULL);
            if (a->PanelOn && !a->Stopping && a->RefreshSynced) {
                (VOID)QcdxPanelApplyRateLocked(a, targetHz, TRUE, FALSE);
            }
            KeReleaseMutex(&a->DisplayPowerLock, FALSE);
        }
        return;
    }

    ULONGLONG now = KeQueryInterruptTime();
    if (a->DisplayStartTime && now >= a->DisplayStartTime &&
        (now - a->DisplayStartTime) < 200000000ULL) {
        /* 20 s boot grace period: never touch DSI refresh rates during OS boot/logon. */
        if (nextWaitOut) {
            ULONGLONG rem = 200000000ULL - (now - a->DisplayStartTime);
            if (rem < 500000ULL) rem = 500000ULL;
            *nextWaitOut = rem;
        }
        return;
    }
    ULONGLONG lastFlip = (ULONGLONG)InterlockedCompareExchange64(&a->LastFlipTime, 0, 0);
    ULONGLONG delay100ns = (ULONGLONG)a->LtpoIdleDelayMs * 10000ULL;
    ULONG desiredHz = targetHz;
    if (!wakeReq && lastFlip && now >= lastFlip && (now - lastFlip) >= delay100ns) {
        desiredHz = idleHz;
    } else if (nextWaitOut) {
        ULONGLONG elapsed = (lastFlip && now >= lastFlip) ? (now - lastFlip) : 0ULL;
        ULONGLONG rem = (elapsed < delay100ns) ? (delay100ns - elapsed) : 500000ULL;
        if (rem < 500000ULL) rem = 500000ULL; /* >= 50 ms */
        *nextWaitOut = rem;
    }

    if (desiredHz == a->PhysicalRefreshRate) return;

    KeWaitForSingleObject(&a->DisplayPowerLock, Executive, KernelMode, FALSE, NULL);
    if (a->PanelOn && !a->Stopping && a->LtpoEnabled && a->RefreshSynced) {
        targetHz = DadaRateSupported(a->RefreshRate) ? a->RefreshRate : 120u;
        now = KeQueryInterruptTime();
        lastFlip = (ULONGLONG)InterlockedCompareExchange64(&a->LastFlipTime, 0, 0);
        BOOLEAN wakeAgain = InterlockedExchange(&a->LtpoWakePending, 0) != 0;
        if (wakeReq || wakeAgain || targetHz <= idleHz || !lastFlip || now < lastFlip || (now - lastFlip) < delay100ns) {
            desiredHz = targetHz;
            if (nextWaitOut && targetHz > idleHz) {
                ULONGLONG elapsed = (lastFlip && now >= lastFlip) ? (now - lastFlip) : 0ULL;
                ULONGLONG rem = (elapsed < delay100ns) ? (delay100ns - elapsed) : 500000ULL;
                if (rem < 500000ULL) rem = 500000ULL;
                *nextWaitOut = rem;
            }
        } else {
            desiredHz = idleHz;
            if (nextWaitOut) *nextWaitOut = 0ULL;
        }
        if (desiredHz != a->PhysicalRefreshRate) {
            /* Drain DPU when stepping down to idle; wake immediately without waiting on slow TE. */
            BOOLEAN drain = (desiredHz < a->PhysicalRefreshRate);
            (VOID)QcdxPanelApplyRateLocked(a, desiredHz, TRUE, drain);
        }
    }
    KeReleaseMutex(&a->DisplayPowerLock, FALSE);
}

NTSTATUS QcdxDisplaySetPower(QCDX_ADAPTER *a, ULONG uid, BOOLEAN on) {
    if (!a || !a->DisplayActive) return STATUS_SUCCESS;
    if (uid && uid != DISPLAY_ADAPTER_HW_ID) return STATUS_SUCCESS;
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_DEVICE_STATE;

    KeWaitForSingleObject(&a->DisplayPowerLock, Executive, KernelMode, FALSE, NULL);
    if (uid == 0) a->MonitorOn = on;
    else a->AdapterOn = on;
    BOOLEAN wantOn = (a->AdapterOn && a->MonitorOn) ? TRUE : FALSE;

    if (a->PanelOn != wantOn) {
        NTSTATUS readySt = QcdxPanelEnsureReadyLocked(a);
        if (NT_SUCCESS(readySt)) {
            LARGE_INTEGER retryDelay;
            retryDelay.QuadPart = -50000LL; /* 5 ms */
            if (!wantOn) {
                /*
                 * Pause new DPU commits and drain any in-flight TE flip before sending
                 * MIPI DCS 0x28 (Display Off) so DPU never hits a TE timeout fallback.
                 */
                a->PanelOn = FALSE;
                a->Visible = FALSE;
                KeMemoryBarrier();
                QcdxDpuPreparePanelOff(a);
                NTSTATUS pwrSt = STATUS_DEVICE_BUSY;
                for (ULONG attempt = 0; attempt < 8u; attempt++) {
                    pwrSt = DadaPanelPower(FALSE);
                    if (pwrSt != STATUS_DEVICE_BUSY) break;
                    KeDelayExecutionThread(KernelMode, FALSE, &retryDelay);
                }
                if (!NT_SUCCESS(pwrSt)) {
                    a->PanelOn = TRUE;
                    a->Visible = TRUE;
                    KeMemoryBarrier();
                    QcdxDpuNotifyPanelOn(a);
                } else {
                    a->RefreshSynced = FALSE;
                    a->LtpoActive = FALSE;
                    a->PhysicalRefreshRate = a->RefreshRate ? a->RefreshRate : 120u;
                }
            } else {
                NTSTATUS pwrSt = STATUS_DEVICE_BUSY;
                for (ULONG attempt = 0; attempt < 8u; attempt++) {
                    pwrSt = DadaPanelPower(TRUE);
                    if (pwrSt != STATUS_DEVICE_BUSY) break;
                    KeDelayExecutionThread(KernelMode, FALSE, &retryDelay);
                }
                a->PanelOn = TRUE;
                a->Visible = TRUE;
                a->LtpoActive = FALSE;
                InterlockedExchange64(&a->LastFlipTime, (LONG64)KeQueryInterruptTime());
                if (NT_SUCCESS(pwrSt)) {
                    (VOID)QcdxPanelApplyStateLocked(a, a->Brightness, TRUE, TRUE);
                    ULONG targetHz = DadaRateSupported(a->RefreshRate) ? a->RefreshRate : 120u;
                    (VOID)QcdxPanelApplyRateLocked(a, targetHz, FALSE, FALSE);
                    a->LastHdrLutActive = FALSE;
                    a->LastHdrLutPeakNits = 0u;
                    a->LastHdrLutColorGen = 0u;
                    a->LastHdrLutOsGammaGen = 0u;
                    if (a->HdrActive) {
                        ULONG maxClip = (a->HdrPeakNits >= 400u && a->HdrPeakNits <= 1600u) ? a->HdrPeakNits : 1600u;
                        ULONG targetClip = maxClip;
                        if (a->AdjustedColorimetry.MaxLuminance >= 4000000u &&
                            a->AdjustedColorimetry.MaxLuminance <= 20000000u) {
                            ULONG adj = a->AdjustedColorimetry.MaxLuminance / 10000u;
                            if (adj < 400u) adj = 400u;
                            if (adj > maxClip) adj = maxClip;
                            targetClip = adj;
                        }
                        ULONG refPeak = (targetClip * 3u + 2u) / 4u;
                        if (refPeak < 300u) refPeak = 300u;
                        if (refPeak > 1200u) refPeak = 1200u;
                        const DADA_COLOR_CONFIG *hdrCfg = (a->ColorConfig && a->ColorAppliedGeneration) ? a->ColorConfig : NULL;
                        BOOLEAN dither = (QcdxDpuGetDscBpc(a) < 10u) ? TRUE : FALSE;
                        if (dither && hdrCfg) {
                            dither = (hdrCfg->Flags & DADA_COLOR_FLAG_DITHER) ? TRUE : FALSE;
                        }
                        if (a->HdrToneMapMode != 0u) {
                            QcdxDpuApplyHdr10Color(a, refPeak, dither, hdrCfg);
                        } else {
                            QcdxDpuDisableColor(a, dither);
                        }
                        a->LastHdrLutActive = TRUE;
                        a->LastHdrLutPeakNits = refPeak;
                        a->LastHdrLutColorGen = hdrCfg ? hdrCfg->Generation : 0u;
                        a->LastHdrLutOsGammaGen = a->OsGamma ? a->OsGamma->Generation : 0u;
                    } else if ((a->ColorConfig && a->ColorAppliedGeneration) ||
                               (a->OsGamma && a->OsGamma->Active)) {
                        QcdxDpuApplyColor(a, (a->ColorConfig && a->ColorAppliedGeneration) ? a->ColorConfig : NULL);
                        a->LastHdrLutOsGammaGen = a->OsGamma ? a->OsGamma->Generation : 0u;
                    }
                    InterlockedExchange(&a->PanelSyncPending, 1);
                }
                KeMemoryBarrier();
                QcdxDpuNotifyPanelOn(a);
                InterlockedExchange(&a->FlipPending, 1);
                QcdxWakeDisplay(a);
            }
        } else {
            a->Visible = wantOn;
        }
    } else {
        a->Visible = wantOn;
    }

    KeReleaseMutex(&a->DisplayPowerLock, FALSE);
    return STATUS_SUCCESS;
}

static VOID QcdxBrightnessRef(PVOID context) {
    UNREFERENCED_PARAMETER(context);
}

static NTSTATUS QcdxBrightnessLevels(PVOID context, ULONG bytes, PUCHAR count, PUCHAR levels) {
    UNREFERENCED_PARAMETER(context);
    if (!count) return STATUS_INVALID_PARAMETER;
    *count = 101u;
    if (bytes < 101u || !levels) return STATUS_BUFFER_TOO_SMALL;
    for (ULONG i = 0; i < 101u; i++) levels[i] = (UCHAR)i;
    return STATUS_SUCCESS;
}

static NTSTATUS QcdxBrightnessGet(PVOID context, PUCHAR brightness) {
    QCDX_ADAPTER *a = context;
    if (!a || !brightness) return STATUS_INVALID_PARAMETER;
    /*
     * Never initiate DSI / DISPCC clock I/O inside GetPossibleBrightness / GetBrightness
     * during early boot (matches dada_adreno & dada_display). Panel readiness and DBV
     * sync happen lazily on explicit brightness/rate/power commands.
     */
    *brightness = a->Brightness;
    return STATUS_SUCCESS;
}

static NTSTATUS QcdxBrightnessSet(PVOID context, UCHAR brightness) {
    QCDX_ADAPTER *a = context;
    if (!a || brightness > 100u || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!a->DisplayActive || a->Stopping) return STATUS_DEVICE_NOT_READY;
    KeWaitForSingleObject(&a->DisplayPowerLock, Executive, KernelMode, FALSE, NULL);
    NTSTATUS status = STATUS_SUCCESS;
    if (a->PanelOn) {
        status = QcdxPanelApplyStateLocked(a, brightness, TRUE, FALSE);
    } else {
        a->Brightness = brightness;
        BOOLEAN allowHbm = FALSE;
        ULONG peakNits = 600u;
        a->PanelDbv = QcdxComputeTargetDbv(a, brightness, &allowHbm, &peakNits);
        a->HbmActive = (a->PanelDbv > 2731u);
        a->EffectivePeakNits = peakNits;
    }
    KeReleaseMutex(&a->DisplayPowerLock, FALSE);
    InterlockedExchange(&a->PanelSyncPending, 1);
    QcdxWakeDisplay(a);
    return status;
}

static VOID QcdxWriteColorStatusFile(QCDX_ADAPTER *a) {
    DADA_COLOR_STATUS st;
    RtlZeroMemory(&st, sizeof(st));
    st.Magic = DADA_STATUS_MAGIC;
    st.Version = DADA_COLOR_VERSION;
    st.AppliedGeneration = a->ColorAppliedGeneration;
    st.Reserved0 = a->HdrActive ? 1u : 0u;
    st.ScanoutFormat = a->HdrActive ? 24u : (ULONG)a->DisplayInfo.ColorFormat;
    st.Reserved1 = a->SdrWhiteLevelNits ? a->SdrWhiteLevelNits : 80u;
    st.BrightnessPct = a->Brightness;
    st.PanelDbv = a->PanelDbv;
    st.HbmActive = a->HbmActive ? 1u : 0u;
    st.DcDimmingActive = a->DcDimmingActive ? 1u : 0u;
    st.ActiveFlags = a->ColorConfig ? a->ColorConfig->Flags : 0u;
    st.EffectivePeakNits = a->EffectivePeakNits;
    st.ColorPreset = a->ColorConfig ? a->ColorConfig->ColorPreset : 0u;
    st.VideoStyle = a->ColorConfig ? a->ColorConfig->VideoStyle : 0u;
    st.ComputeActive = QcdxDpuColorActive(a) ? 1u : 0u;
    st.ComputeFaults = 0u;
    if (a->LastColorStatusValid && RtlEqualMemory(&st, &a->LastColorStatus, sizeof(st))) {
        return;
    }

    UNICODE_STRING dirPath = RTL_CONSTANT_STRING(L"\\??\\C:\\ProgramData\\Xiaomi15Display");
    OBJECT_ATTRIBUTES dirAttr;
    HANDLE dirHandle = NULL;
    IO_STATUS_BLOCK iosb;
    InitializeObjectAttributes(&dirAttr, &dirPath, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    if (NT_SUCCESS(ZwCreateFile(&dirHandle, FILE_LIST_DIRECTORY | SYNCHRONIZE, &dirAttr, &iosb, NULL,
                                FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                                FILE_OPEN_IF, FILE_DIRECTORY_FILE | FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0))) {
        ZwClose(dirHandle);
    }

    UNICODE_STRING path = RTL_CONSTANT_STRING(L"\\??\\C:\\ProgramData\\Xiaomi15Display\\status.bin");
    OBJECT_ATTRIBUTES attr;
    HANDLE file = NULL;
    InitializeObjectAttributes(&attr, &path, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    NTSTATUS status = ZwCreateFile(&file, FILE_WRITE_DATA | SYNCHRONIZE, &attr, &iosb, NULL,
                                   FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                                   FILE_OVERWRITE_IF, FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
    if (NT_SUCCESS(status)) {
        status = ZwWriteFile(file, NULL, NULL, NULL, &iosb, &st, sizeof(st), NULL, NULL);
        ZwClose(file);
        if (NT_SUCCESS(status)) {
            a->LastColorStatus = st;
            a->LastColorStatusValid = TRUE;
        }
    }
}

static VOID QcdxColorPoll(QCDX_ADAPTER *a, ULONGLONG *nextWaitOut) {
    if (nextWaitOut) *nextWaitOut = 0ULL;
    if (!a || !a->DisplayActive || !a->ColorConfig || a->Stopping || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return;
    }

    ULONGLONG now = KeQueryInterruptTime();
    if (a->DisplayStartTime && now >= a->DisplayStartTime &&
        (now - a->DisplayStartTime) < 150000000ULL) {
        /* 15 s cold-boot guard: defer config.bin file/DSI I/O until desktop startup completes. */
        if (nextWaitOut) {
            ULONGLONG rem = 150000000ULL - (now - a->DisplayStartTime);
            if (rem < 1000000ULL) rem = 1000000ULL;
            *nextWaitOut = rem;
        }
        return;
    }

    BOOLEAN panelPending = InterlockedExchange(&a->PanelSyncPending, 0) != 0;
    ULONGLONG pollInterval = a->LtpoActive ? 5000000ULL : 2500000ULL; /* 500 ms idle / 250 ms active */
    if (!panelPending && a->LastColorPollTime && now >= a->LastColorPollTime &&
        (now - a->LastColorPollTime) < pollInterval) {
        if (nextWaitOut) {
            ULONGLONG rem = pollInterval - (now - a->LastColorPollTime);
            if (rem < 500000ULL) rem = 500000ULL;
            *nextWaitOut = rem;
        }
        return;
    }
    a->LastColorPollTime = now;
    if (nextWaitOut) *nextWaitOut = pollInterval;

    BOOLEAN configChanged = FALSE;
    UNICODE_STRING path = RTL_CONSTANT_STRING(L"\\??\\C:\\ProgramData\\Xiaomi15Display\\config.bin");
    OBJECT_ATTRIBUTES attr;
    HANDLE file = NULL;
    IO_STATUS_BLOCK iosb;
    InitializeObjectAttributes(&attr, &path, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    NTSTATUS status = ZwCreateFile(&file, FILE_READ_DATA | SYNCHRONIZE, &attr, &iosb, NULL,
                                   FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                                   FILE_OPEN, FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
    if (NT_SUCCESS(status)) {
        ULONG hdr[4] = {0};
        LARGE_INTEGER off;
        off.QuadPart = 0;
        status = ZwReadFile(file, NULL, NULL, NULL, &iosb, hdr, sizeof(hdr), &off, NULL);
        if (NT_SUCCESS(status) && iosb.Information == sizeof(hdr) &&
            hdr[0] == DADA_COLOR_MAGIC && hdr[1] == DADA_COLOR_VERSION &&
            hdr[2] != a->ColorAppliedGeneration) {
            DADA_COLOR_CONFIG *tmp = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*tmp), QCDX_TAG);
            if (tmp) {
                off.QuadPart = 0;
                status = ZwReadFile(file, NULL, NULL, NULL, &iosb, tmp, sizeof(*tmp), &off, NULL);
                if (NT_SUCCESS(status) && iosb.Information == sizeof(*tmp) &&
                    tmp->Magic == DADA_COLOR_MAGIC && tmp->Version == DADA_COLOR_VERSION) {
                    if (tmp->VideoBoostPct > 100u) tmp->VideoBoostPct = 100u;
                    RtlCopyMemory(a->ColorConfig, tmp, sizeof(*tmp));
                    KeMemoryBarrier();
                    a->ColorAppliedGeneration = tmp->Generation;
                    configChanged = TRUE;
                }
                ExFreePoolWithTag(tmp, QCDX_TAG);
            }
        }
        ZwClose(file);
    }

    if (configChanged) {
        KeWaitForSingleObject(&a->DisplayPowerLock, Executive, KernelMode, FALSE, NULL);
        if (a->PanelOn && !a->Stopping) {
            (VOID)QcdxPanelApplyStateLocked(a, 0u, FALSE, FALSE);
        }
        KeReleaseMutex(&a->DisplayPowerLock, FALSE);
        if (a->HdrActive) {
            InterlockedExchange(&a->HdrSyncPending, 1);
            QcdxWakeDisplay(a);
        } else {
            QcdxDpuApplyColor(a, a->ColorConfig);
        }
    }
    if (configChanged || panelPending || !a->LastColorStatusValid) {
        QcdxWriteColorStatusFile(a);
    }
}

static ULONG QcdxEffectiveHdrRefPeakNits(const QCDX_ADAPTER *a) {
    ULONG maxClip = (a && a->HdrPeakNits >= 400u && a->HdrPeakNits <= 1600u) ? a->HdrPeakNits : 1600u;
    ULONG targetClip = maxClip;
    if (a && a->AdjustedColorimetry.MaxLuminance >= 4000000u &&
        a->AdjustedColorimetry.MaxLuminance <= 20000000u) {
        ULONG adj = a->AdjustedColorimetry.MaxLuminance / 10000u;
        if (adj < 400u) adj = 400u;
        if (adj > maxClip) adj = maxClip;
        targetClip = adj;
    }
    ULONG refPeak = (targetClip * 3u + 2u) / 4u;
    if (refPeak < 300u) refPeak = 300u;
    if (refPeak > 1200u) refPeak = 1200u;
    return refPeak;
}

static VOID QcdxSyncDsppColor(QCDX_ADAPTER *a) {
    if (!a || !a->DisplayActive || a->Stopping || !QcdxDpuEnabled(a) || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return;
    }
    BOOLEAN hdrOn = (a->EnableHdr10 != 0u && a->HdrActive) ? TRUE : FALSE;
    const DADA_COLOR_CONFIG *cfg = (a->ColorConfig && a->ColorAppliedGeneration) ? a->ColorConfig : NULL;
    ULONG curColorGen = cfg ? cfg->Generation : 0u;
    ULONG curOsGen = a->OsGamma ? a->OsGamma->Generation : 0u;

    if (hdrOn) {
        ULONG refPeak = QcdxEffectiveHdrRefPeakNits(a);
        BOOLEAN dither = (QcdxDpuGetDscBpc(a) < 10u) ? TRUE : FALSE;
        if (dither && cfg) {
            dither = (cfg->Flags & DADA_COLOR_FLAG_DITHER) ? TRUE : FALSE;
        }
        if (!a->LastHdrLutActive || a->LastHdrLutPeakNits != refPeak ||
            a->LastHdrLutColorGen != curColorGen || a->LastHdrLutOsGammaGen != curOsGen) {
            if (a->HdrToneMapMode != 0u) {
                QcdxDpuApplyHdr10Color(a, refPeak, dither, cfg);
            } else {
                QcdxDpuDisableColor(a, dither);
            }
            a->LastHdrLutActive = TRUE;
            a->LastHdrLutPeakNits = refPeak;
            a->LastHdrLutColorGen = curColorGen;
            a->LastHdrLutOsGammaGen = curOsGen;
        }
    } else {
        BOOLEAN hadHdr = a->LastHdrLutActive;
        BOOLEAN osActive = (a->OsGamma && a->OsGamma->Active) ? TRUE : FALSE;
        if (cfg || osActive || hadHdr || a->LastHdrLutOsGammaGen != curOsGen) {
            if (cfg || osActive) {
                QcdxDpuApplyColor(a, cfg);
            } else {
                QcdxDpuDisableColor(a, TRUE);
            }
        }
        a->LastHdrLutActive = FALSE;
        a->LastHdrLutPeakNits = 0u;
        a->LastHdrLutColorGen = 0u;
        a->LastHdrLutOsGammaGen = curOsGen;
    }
}

static VOID QcdxApplyHdrColorState(QCDX_ADAPTER *a) {
    if (!a || !a->DisplayActive || a->Stopping || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return;
    }

    KeWaitForSingleObject(&a->DisplayPowerLock, Executive, KernelMode, FALSE, NULL);
    if (a->PanelOn && !a->Stopping) {
        (VOID)QcdxPanelApplyStateLocked(a, 0u, FALSE, FALSE);
    }
    KeReleaseMutex(&a->DisplayPowerLock, FALSE);

    QcdxSyncDsppColor(a);

    InterlockedExchange(&a->PanelSyncPending, 1);
    QcdxWriteColorStatusFile(a);
}

static NTSTATUS QcdxBrightness3GetCaps(PVOID context, ULONG childUid, DXGK_BRIGHTNESS_CAPS *caps) {
    QCDX_ADAPTER *a = context;
    if (!a || childUid != 0u || !caps) return STATUS_INVALID_PARAMETER;
    RtlZeroMemory(caps, sizeof(*caps));
    caps->SmoothBrightness = 1;
    caps->NitsBrightness = 1;
    return STATUS_SUCCESS;
}

static NTSTATUS QcdxBrightness3GetNitRanges(PVOID context, ULONG childUid,
                                            PDXGK_BRIGHTNESS_GET_NIT_RANGES_OUT out) {
    QCDX_ADAPTER *a = context;
    if (!a || childUid != 0u || !out) return STATUS_INVALID_PARAMETER;
    RtlZeroMemory(out, sizeof(*out));
    ULONG peakNits = (a->HdrPeakNits >= 600u && a->HdrPeakNits <= 1600u) ? a->HdrPeakNits : 1600u;
    /* Range 0: Normal SDR luminance range (2..600 nits, DBV 25..2731) */
    out->SupportedRanges[0].MinimumLevelMillinit = 2000u;
    out->SupportedRanges[0].MaximumLevelMillinit = 600000u;
    out->SupportedRanges[0].StepSizeMillinit = 1000u;
    out->NormalRangeCount = 1u;
    out->PreferredMaximumBrightness = 600000u;
    if (peakNits > 600u) {
        /* Range 1: Boost / HDR HBM range (601..peakNits, DBV 2732..5200) */
        out->SupportedRanges[1].MinimumLevelMillinit = 601000u;
        out->SupportedRanges[1].MaximumLevelMillinit = peakNits * 1000u;
        out->SupportedRanges[1].StepSizeMillinit = 1000u;
        out->RangeCount = 2u;
    } else {
        out->RangeCount = 1u;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS QcdxBrightness3Get(PVOID context, ULONG childUid, PDXGK_BRIGHTNESS_GET_OUT out) {
    QCDX_ADAPTER *a = context;
    if (!a || childUid != 0u || !out) return STATUS_INVALID_PARAMETER;
    ULONG cur = a->BrightnessMillinits ? a->BrightnessMillinits : 300000u;
    out->CurrentBrightnessMillinits = cur;
    out->TargetBrightnessMillinits = cur;
    return STATUS_SUCCESS;
}

static NTSTATUS QcdxBrightness3Set(PVOID context, ULONG childUid, PDXGK_BRIGHTNESS_SET_IN in) {
    QCDX_ADAPTER *a = context;
    if (!a || childUid != 0u || !in || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!a->DisplayActive || a->Stopping) return STATUS_DEVICE_NOT_READY;
    ULONG peakMax = (a->HdrPeakNits >= 600u && a->HdrPeakNits <= 1600u) ? a->HdrPeakNits : 1600u;
    ULONG reqMnits = in->BrightnessMillinits;
    if (reqMnits < 2000u) reqMnits = 2000u;
    if (reqMnits > peakMax * 1000u) reqMnits = peakMax * 1000u;

    KeWaitForSingleObject(&a->DisplayPowerLock, Executive, KernelMode, FALSE, NULL);
    a->Brightness3Active = TRUE;
    a->BrightnessMillinits = reqMnits;
    /* Keep legacy 0..100% slider mirror in sync with Normal SDR range (2..600 nits) */
    ULONG pct = (reqMnits >= 600000u) ? 100u : ((reqMnits > 2000u) ? ((reqMnits - 2000u) * 100u + 299000u) / 598000u : 0u);
    a->Brightness = (UCHAR)min(100u, pct);

    NTSTATUS status = STATUS_SUCCESS;
    if (a->PanelOn) {
        status = QcdxPanelApplyStateLocked(a, a->Brightness, FALSE, FALSE);
    } else {
        BOOLEAN allowHbm = FALSE;
        ULONG peakNits = 600u;
        a->PanelDbv = QcdxComputeTargetDbv(a, a->Brightness, &allowHbm, &peakNits);
        a->HbmActive = (a->PanelDbv > 2731u);
        a->EffectivePeakNits = peakNits;
    }
    ULONG effPeak = a->EffectivePeakNits;
    BOOLEAN hdrOn = a->HdrActive;
    KeReleaseMutex(&a->DisplayPowerLock, FALSE);

    QcdxTraceRecord(a, 0xF6u, reqMnits, a->PanelDbv, (effPeak & 0xFFFFu) | (hdrOn ? 0x80000000u : 0u), status);
    InterlockedExchange(&a->PanelSyncPending, 1);
    QcdxWakeDisplay(a);
    return status;
}

static NTSTATUS QcdxBrightness3SetOptimization(PVOID context, ULONG childUid,
                                               DXGK_BACKLIGHT_OPTIMIZATION_LEVEL level) {
    QCDX_ADAPTER *a = context;
    if (!a || childUid != 0u) return STATUS_INVALID_PARAMETER;
    a->BacklightOptimization = (ULONG)level;
    QcdxTraceRecord(a, 0xF5u, (ULONG)level, a->BrightnessMillinits, a->HdrActive ? 1u : 0u, STATUS_SUCCESS);
    return STATUS_SUCCESS;
}

NTSTATUS QcdxBrightnessInterface(PVOID context, PQUERY_INTERFACE query) {
    QCDX_ADAPTER *a = context;
    if (!a || !a->DisplayActive || !query || !query->InterfaceType) return STATUS_NOT_SUPPORTED;

    static const GUID guidV3 = {0x197a4a6e, 0x0391, 0x4322, {0x96, 0xea, 0xc2, 0x76, 0x0f, 0x88, 0x1d, 0x3a}};
    if (a->EnableHdr10 != 0u && QcdxDpuEnabled(a) &&
        RtlEqualMemory(query->InterfaceType, &guidV3, sizeof(guidV3)) &&
        query->Version == DXGK_BRIGHTNESS_INTERFACE_VERSION_3) {
        if (query->Size < sizeof(DXGK_BRIGHTNESS_INTERFACE_3) || !query->Interface) {
            return STATUS_INVALID_PARAMETER;
        }
        DXGK_BRIGHTNESS_INTERFACE_3 v3 = {
            sizeof(v3), DXGK_BRIGHTNESS_INTERFACE_VERSION_3, context,
            QcdxBrightnessRef, QcdxBrightnessRef,
            QcdxBrightness3Set, QcdxBrightness3Get,
            QcdxBrightness3GetCaps, QcdxBrightness3GetNitRanges,
            QcdxBrightness3SetOptimization
        };
        *(DXGK_BRIGHTNESS_INTERFACE_3 *)query->Interface = v3;
        return STATUS_SUCCESS;
    }

    static const GUID guid = {0xfde5bba4, 0xb3f9, 0x46fb, {0xbd, 0xaa, 0x07, 0x28, 0xce, 0x31, 0x00, 0xb4}};
    if (!RtlEqualMemory(query->InterfaceType, &guid, sizeof(guid)) || query->Version != 1) {
        return STATUS_NOT_SUPPORTED;
    }
    if (query->Size < sizeof(DXGK_BRIGHTNESS_INTERFACE) || !query->Interface) {
        return STATUS_INVALID_PARAMETER;
    }
    DXGK_BRIGHTNESS_INTERFACE value = {
        sizeof(value), 1, context, QcdxBrightnessRef, QcdxBrightnessRef,
        QcdxBrightnessLevels, QcdxBrightnessSet, QcdxBrightnessGet
    };
    *(DXGK_BRIGHTNESS_INTERFACE *)query->Interface = value;
    return STATUS_SUCCESS;
}

VOID QcdxDisplayStop(QCDX_ADAPTER *a) {
    if (!a) return;
    InterlockedExchange(&a->VsyncEnabled, 0);
    InterlockedExchange(&a->FlipPending, 0);
    /* Restore panel to 120 Hz before teardown so BasicDisplay / hot-reload never inherits 1..24 Hz. */
    if (a->PanelReady && a->PanelOn && a->PhysicalRefreshRate != 120u && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        KeWaitForSingleObject(&a->DisplayPowerLock, Executive, KernelMode, FALSE, NULL);
        if (a->PanelReady && a->PanelOn && a->PhysicalRefreshRate != 120u) {
            ULONG completed = 0, irq = 0;
            if (NT_SUCCESS(DadaPanelSetRateSkipEx(120u, a->DcDimmingActive, &completed, &irq))) {
                a->PhysicalRefreshRate = 120u;
                a->LtpoActive = FALSE;
            }
        }
        KeReleaseMutex(&a->DisplayPowerLock, FALSE);
    }
    QcdxPanelStop(a);
    if (a->ColorConfig) {
        DADA_COLOR_CONFIG *cfg = a->ColorConfig;
        a->ColorConfig = NULL;
        ExFreePoolWithTag(cfg, QCDX_TAG);
    }
    if (a->OsGamma) {
        QCDX_OS_GAMMA *osg = a->OsGamma;
        a->OsGamma = NULL;
        ExFreePoolWithTag(osg, QCDX_TAG);
    }
    (VOID)QcdxDpuStop(a);
    a->Visible = FALSE;
    a->DisplayActive = FALSE;
    ExWaitForRundownProtectionRelease(&a->ScanoutAccess);
    if (a->Framebuffer) {
        MmUnmapIoSpace(a->Framebuffer, a->FramebufferSize);
        a->Framebuffer = NULL;
        a->FramebufferSize = 0;
    }
    a->ScanoutCpu = NULL;
    a->ScanoutPitch = 0;
}

NTSTATUS QcdxDisplayChildRelations(QCDX_ADAPTER *a, PDXGK_CHILD_DESCRIPTOR descriptors, ULONG bytes) {
    if (!a || !a->DisplayActive) {
        if (bytes && !descriptors) return STATUS_INVALID_PARAMETER;
        if (bytes) RtlZeroMemory(descriptors, bytes);
        return STATUS_SUCCESS;
    }
    if (bytes < 2u * sizeof(*descriptors)) return STATUS_BUFFER_TOO_SMALL;
    RtlZeroMemory(descriptors, bytes);
    descriptors[0].ChildDeviceType = TypeVideoOutput;
    descriptors[0].ChildCapabilities.HpdAwareness = HpdAwarenessAlwaysConnected;
    descriptors[0].ChildCapabilities.Type.VideoOutput.InterfaceTechnology = D3DKMDT_VOT_INTERNAL;
    return STATUS_SUCCESS;
}

NTSTATUS QcdxDisplayChildStatus(QCDX_ADAPTER *a, PDXGK_CHILD_STATUS status) {
    if (!a || !a->DisplayActive || !status) return STATUS_INVALID_PARAMETER;
    if (status->ChildUid) return STATUS_INVALID_PARAMETER;
    if (status->Type != StatusConnection) return STATUS_NOT_SUPPORTED;
    status->HotPlug.Connected = TRUE;
    return STATUS_SUCCESS;
}

NTSTATUS QcdxDisplayDeviceDescriptor(QCDX_ADAPTER *a, ULONG child, PDXGK_DEVICE_DESCRIPTOR descriptor) {
    if (!a || !a->DisplayActive) return STATUS_MONITOR_NO_DESCRIPTOR;
    /* Xiaomi 15 1200x2670 internal panel EDID (same verified block as dada_adreno) */
    static const UCHAR edid[256] = {
        0x00,0xff,0xff,0xff,0xff,0xff,0xff,0x00,0x61,0xa9,0x30,0x08,0x29,0x11,0x26,0x20,
        0x01,0x23,0x01,0x04,0xb5,0x07,0x0f,0x78,0x07,0x0f,0x91,0xae,0x52,0x43,0xb0,0x26,
        0x0f,0x50,0x54,0x00,0x00,0x00,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,
        0x01,0x01,0x01,0x01,0x01,0x01,0x88,0xa3,0xb0,0x40,0x40,0x6e,0x5a,0xa0,0x10,0x10,
        0x88,0x00,0x45,0x9a,0x00,0x00,0x00,0x1e,0xc4,0x51,0xb0,0x40,0x40,0x6e,0x5a,0xa0,
        0x10,0x10,0x88,0x00,0x45,0x9a,0x00,0x00,0x00,0x1e,0x00,0x00,0x00,0xfd,0x02,0x18,
        0x78,0x42,0x4d,0x2a,0x00,0x0a,0x20,0x20,0x20,0x20,0x20,0x20,0x00,0x00,0x00,0xfc,
        0x00,0x58,0x69,0x61,0x6f,0x6d,0x69,0x20,0x31,0x35,0x0a,0x20,0x20,0x20,0x01,0x35,
        0x02,0x03,0x12,0x80,0xe3,0x05,0xc0,0x80,0xe6,0x06,0x07,0x01,0xa0,0x8b,0x12,0xe2,
        0x00,0xc0,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x6e
    };
    if (child || !descriptor || !descriptor->DescriptorBuffer || !descriptor->DescriptorLength) {
        return STATUS_INVALID_PARAMETER;
    }
    if (descriptor->DescriptorOffset >= sizeof(edid)) {
        return STATUS_MONITOR_NO_MORE_DESCRIPTOR_DATA;
    }
    ULONG copyBytes = min(descriptor->DescriptorLength, (ULONG)sizeof(edid) - descriptor->DescriptorOffset);
    RtlCopyMemory(descriptor->DescriptorBuffer, edid + descriptor->DescriptorOffset, copyBytes);
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxUpdateMonitorLinkInfo(HANDLE adapter, DXGKARG_UPDATEMONITORLINKINFO *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p || p->VideoPresentTargetId) return STATUS_INVALID_PARAMETER;
    p->MonitorLinkInfo.Capabilities.Value = 0;
    p->MonitorLinkInfo.DitheringSupport.Value = 0;
    if (a && a->EnableHdr10 != 0u && QcdxDpuEnabled(a)) {
        p->MonitorLinkInfo.Capabilities.WideColorSpace = 1;
        p->MonitorLinkInfo.Capabilities.HighColorSpace = 1;
        p->MonitorLinkInfo.Capabilities.DynamicColorSpace = 1;
        p->MonitorLinkInfo.Capabilities.DynamicBitsPerColorChannel = 1;
        p->MonitorLinkInfo.DitheringSupport.Rgb = 0x06u; /* 8bpc | 10bpc */
    }
    if (a && a->EnableLtpoVrr != 0u) {
        p->MonitorLinkInfo.Capabilities.VariableRefresh = 1;
    }
    return STATUS_SUCCESS;
}

static ULONG QcdxFloatPtrToBits(const float *fp) {
    ULONG bits = 0u;
    RtlCopyMemory(&bits, fp, sizeof(bits));
    return bits;
}

static USHORT QcdxFloatBitsToLut12(ULONG bits) {
    LONG q15 = QcdxFloatBitsToQ15(bits);
    if (q15 <= 0) return 0u;
    if (q15 >= 32768) return 4095u;
    return (USHORT)(((LONGLONG)q15 * 4095LL + 16384LL) >> 15);
}

static BOOLEAN QcdxParseLut1D4096(const D3DDDI_DXGI_RGB *src4096, USHORT dst4096[3][4096]) {
    BOOLEAN anyNonZero = FALSE;
    BOOLEAN nonIdent = FALSE;
    for (ULONG i = 0; i < 4096u; i++) {
        USHORT r12 = QcdxFloatBitsToLut12(QcdxFloatPtrToBits(&src4096[i].Red));
        USHORT g12 = QcdxFloatBitsToLut12(QcdxFloatPtrToBits(&src4096[i].Green));
        USHORT b12 = QcdxFloatBitsToLut12(QcdxFloatPtrToBits(&src4096[i].Blue));
        dst4096[0][i] = r12;
        dst4096[1][i] = g12;
        dst4096[2][i] = b12;
        if (r12 || g12 || b12) anyNonZero = TRUE;
        if ((r12 > i + 6u) || (i > r12 + 6u) ||
            (g12 > i + 6u) || (i > g12 + 6u) ||
            (b12 > i + 6u) || (i > b12 + 6u)) {
            nonIdent = TRUE;
        }
    }
    return (anyNonZero && nonIdent) ? TRUE : FALSE;
}

static BOOLEAN QcdxParseDegammaQ24(const D3DDDI_DXGI_RGB *src4096, ULONG dst257[3][257]) {
    BOOLEAN anyNonZero = FALSE;
    BOOLEAN nonIdent = FALSE;
    for (ULONG j = 0; j < 257u; j++) {
        ULONG idx = (j == 256u) ? 4095u : (j * 4095u + 128u) / 256u;
        ULONG rQ = QcdxFloatBitsToQ24(QcdxFloatPtrToBits(&src4096[idx].Red));
        ULONG gQ = QcdxFloatBitsToQ24(QcdxFloatPtrToBits(&src4096[idx].Green));
        ULONG bQ = QcdxFloatBitsToQ24(QcdxFloatPtrToBits(&src4096[idx].Blue));
        dst257[0][j] = rQ;
        dst257[1][j] = gQ;
        dst257[2][j] = bQ;
        if (rQ || gQ || bQ) anyNonZero = TRUE;
        ULONG refQ = (j == 256u) ? 16777216u : (j << 16);
        if ((rQ > refQ + 16384u) || (refQ > rQ + 16384u) ||
            (gQ > refQ + 16384u) || (refQ > gQ + 16384u) ||
            (bQ > refQ + 16384u) || (refQ > bQ + 16384u)) {
            nonIdent = TRUE;
        }
    }
    return (anyNonZero && nonIdent) ? TRUE : FALSE;
}

static NTSTATUS APIENTRY SetTargetAdjustedColorimetry2(HANDLE adapter, DXGKARG_SETTARGETADJUSTEDCOLORIMETRY2 *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p || p->TargetId != 0u) return STATUS_INVALID_PARAMETER;
    if (a) {
        a->AdjustedColorimetry = p->AdjustedColorimetry;
        a->SdrWhiteLevelNits = p->SdrWhiteLevel;
        QcdxTraceRecord(a, 0xFAu, p->SdrWhiteLevel, p->AdjustedColorimetry.MaxLuminance,
                        p->AdjustedColorimetry.StandardColorimetryFlags.Value, STATUS_SUCCESS);
        if (a->HdrActive && !a->Stopping) {
            if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                QcdxSyncDsppColor(a);
            } else {
                InterlockedExchange(&a->HdrSyncPending, 1);
                QcdxWakeDisplay(a);
            }
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY SetTargetGamma(HANDLE adapter, const DXGKARG_SETTARGETGAMMA *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p || p->TargetId != 0u) return STATUS_INVALID_PARAMETER;
    if (!a) return STATUS_SUCCESS;

    if (!a->OsGamma) {
        QCDX_OS_GAMMA *alloc = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*alloc), QCDX_TAG);
        if (!alloc) return STATUS_INSUFFICIENT_RESOURCES;
        RtlZeroMemory(alloc, sizeof(*alloc));
        a->OsGamma = alloc;
    }

    QCDX_OS_GAMMA *parsed = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*parsed), QCDX_TAG);
    if (!parsed) return STATUS_INSUFFICIENT_RESOURCES;
    RtlZeroMemory(parsed, sizeof(*parsed));
    parsed->Type = (ULONG)p->GammaRamp.Type;
    parsed->MatrixQ15[0][0] = 32768;
    parsed->MatrixQ15[1][1] = 32768;
    parsed->MatrixQ15[2][2] = 32768;

    NTSTATUS status = STATUS_SUCCESS;
    switch (p->GammaRamp.Type) {
        case D3DDDI_GAMMARAMP_UNINITIALIZED:
        case D3DDDI_GAMMARAMP_DEFAULT:
            parsed->Active = FALSE;
            break;

        case D3DDDI_GAMMARAMP_RGB256x3x16: {
            if (!p->GammaRamp.Data.pRgb256x3x16 ||
                p->GammaRamp.DataSize < sizeof(D3DDDI_GAMMA_RAMP_RGB256x3x16)) {
                status = STATUS_INVALID_PARAMETER;
                break;
            }
            const D3DDDI_GAMMA_RAMP_RGB256x3x16 *r256 = p->GammaRamp.Data.pRgb256x3x16;
            const USHORT *chSrc[3] = { r256->Red, r256->Green, r256->Blue };
            BOOLEAN anyNonZero = FALSE;
            BOOLEAN nonIdent = FALSE;
            for (ULONG i = 0; i < 4096u; i++) {
                /* Interpolate 256-entry [0..255] table evenly onto 4096-entry [0..4095] grid */
                ULONGLONG pos = ((ULONGLONG)i * 255ULL * 256ULL + 2047ULL) / 4095ULL;
                ULONG i0 = (ULONG)(pos >> 8);
                ULONG frac = (ULONG)(pos & 0xFFu);
                ULONG i1 = (i0 < 255u) ? (i0 + 1u) : 255u;
                for (ULONG ch = 0; ch < 3u; ch++) {
                    ULONG raw = ((ULONG)chSrc[ch][i0] * (256u - frac) +
                                 (ULONG)chSrc[ch][i1] * frac + 128u) >> 8;
                    /* GDI default linear ramp ends at 0xFF00 (65280); map >=65280 cleanly to 4095 */
                    ULONG v12 = (raw >= 65280u) ? 4095u : ((raw * 4095u + 32640u) / 65280u);
                    parsed->Lut1D[ch][i] = (USHORT)v12;
                    if (v12) anyNonZero = TRUE;
                    if ((v12 > i + 6u) || (i > v12 + 6u)) nonIdent = TRUE;
                }
            }
            parsed->HasLut1D = (anyNonZero && nonIdent) ? TRUE : FALSE;
            parsed->Active = parsed->HasLut1D;
            break;
        }

        case D3DDDI_GAMMARAMP_DXGI_1: {
            if (!p->GammaRamp.Data.pDxgi1 ||
                p->GammaRamp.DataSize < sizeof(D3DDDI_GAMMA_RAMP_DXGI_1)) {
                status = STATUS_INVALID_PARAMETER;
                break;
            }
            const D3DDDI_GAMMA_RAMP_DXGI_1 *dx = p->GammaRamp.Data.pDxgi1;
            ULONG scBits[3] = {
                QcdxFloatPtrToBits(&dx->Scale.Red),
                QcdxFloatPtrToBits(&dx->Scale.Green),
                QcdxFloatPtrToBits(&dx->Scale.Blue)
            };
            ULONG offBits[3] = {
                QcdxFloatPtrToBits(&dx->Offset.Red),
                QcdxFloatPtrToBits(&dx->Offset.Green),
                QcdxFloatPtrToBits(&dx->Offset.Blue)
            };
            LONG scQ15[3], offQ15[3];
            for (ULONG ch = 0; ch < 3u; ch++) {
                scQ15[ch] = (scBits[ch] == 0u) ? 32768 : QcdxFloatBitsToQ15(scBits[ch]);
                offQ15[ch] = QcdxFloatBitsToQ15(offBits[ch]);
            }
            BOOLEAN anyNonZero = FALSE;
            BOOLEAN nonIdent = FALSE;
            for (ULONG i = 0; i < 4096u; i++) {
                ULONGLONG pos = ((ULONGLONG)i * 1024ULL * 256ULL + 2047ULL) / 4095ULL;
                ULONG i0 = (ULONG)(pos >> 8);
                ULONG frac = (ULONG)(pos & 0xFFu);
                ULONG i1 = (i0 < 1024u) ? (i0 + 1u) : 1024u;
                const D3DDDI_DXGI_RGB *g0 = &dx->GammaCurve[i0];
                const D3DDDI_DXGI_RGB *g1 = &dx->GammaCurve[i1];
                LONG v0[3] = {
                    QcdxFloatBitsToQ15(QcdxFloatPtrToBits(&g0->Red)),
                    QcdxFloatBitsToQ15(QcdxFloatPtrToBits(&g0->Green)),
                    QcdxFloatBitsToQ15(QcdxFloatPtrToBits(&g0->Blue))
                };
                LONG v1[3] = {
                    QcdxFloatBitsToQ15(QcdxFloatPtrToBits(&g1->Red)),
                    QcdxFloatBitsToQ15(QcdxFloatPtrToBits(&g1->Green)),
                    QcdxFloatBitsToQ15(QcdxFloatPtrToBits(&g1->Blue))
                };
                for (ULONG ch = 0; ch < 3u; ch++) {
                    LONG val = (LONG)(((LONGLONG)v0[ch] * (256LL - (LONGLONG)frac) +
                                       (LONGLONG)v1[ch] * (LONGLONG)frac + 128LL) >> 8);
                    LONGLONG q = (((LONGLONG)val * (LONGLONG)scQ15[ch] + 16384LL) >> 15) + (LONGLONG)offQ15[ch];
                    ULONG v12 = (q <= 0LL) ? 0u : ((q >= 32768LL) ? 4095u : (ULONG)((q * 4095LL + 16384LL) >> 15));
                    parsed->Lut1D[ch][i] = (USHORT)v12;
                    if (v12) anyNonZero = TRUE;
                    if ((v12 > i + 6u) || (i > v12 + 6u)) nonIdent = TRUE;
                }
            }
            parsed->HasLut1D = (anyNonZero && nonIdent) ? TRUE : FALSE;
            parsed->Active = parsed->HasLut1D;
            break;
        }

        case D3DDDI_GAMMARAMP_MATRIX_3x4: {
            if (!p->GammaRamp.Data.p3x4 ||
                p->GammaRamp.DataSize < sizeof(D3DKMDT_3x4_COLORSPACE_TRANSFORM)) {
                status = STATUS_INVALID_PARAMETER;
                break;
            }
            const D3DKMDT_3x4_COLORSPACE_TRANSFORM *t = p->GammaRamp.Data.p3x4;
            ULONG scalarBits = QcdxFloatPtrToBits(&t->ScalarMultiplier);
            LONG scalarQ15 = (scalarBits == 0u) ? 32768 : QcdxFloatBitsToQ15(scalarBits);
            if (scalarQ15 <= 0) scalarQ15 = 32768;

            BOOLEAN anyNonZero = FALSE;
            BOOLEAN nonIdentMat = FALSE;
            BOOLEAN hasOffset = FALSE;
            for (ULONG r = 0; r < 3u; r++) {
                for (ULONG c = 0; c < 4u; c++) {
                    ULONG bits = QcdxFloatPtrToBits(&t->ColorMatrix3x4[r][c]);
                    LONG rawQ15 = QcdxFloatBitsToQ15(bits);
                    if (rawQ15 != 0) anyNonZero = TRUE;
                    LONGLONG scaled = ((LONGLONG)rawQ15 * (LONGLONG)scalarQ15 + 16384LL) >> 15;
                    if (scaled > 131071LL) scaled = 131071LL;
                    if (scaled < -131072LL) scaled = -131072LL;
                    parsed->MatrixQ15[r][c] = (LONG)scaled;
                    LONG target = (c == r) ? 32768 : 0;
                    LONG diff = parsed->MatrixQ15[r][c] - target;
                    if (diff < -4 || diff > 4) {
                        nonIdentMat = TRUE;
                    }
                    if (c == 3u && (parsed->MatrixQ15[r][3] < -4 || parsed->MatrixQ15[r][3] > 4)) {
                        hasOffset = TRUE;
                    }
                }
            }
            if (anyNonZero && nonIdentMat) {
                parsed->HasMatrix = TRUE;
                parsed->HasOffset = hasOffset;
            }
            if (QcdxParseLut1D4096(t->LookupTable1D, parsed->Lut1D)) {
                parsed->HasLut1D = TRUE;
            }
            parsed->Active = (parsed->HasMatrix || parsed->HasLut1D) ? TRUE : FALSE;
            break;
        }

        case D3DDDI_GAMMARAMP_MATRIX_V2: {
            if (!p->GammaRamp.Data.pMatrixV2 ||
                p->GammaRamp.DataSize < sizeof(D3DKMDT_COLORSPACE_TRANSFORM_MATRIX_V2)) {
                status = STATUS_INVALID_PARAMETER;
                break;
            }
            const D3DKMDT_COLORSPACE_TRANSFORM_MATRIX_V2 *v2 = p->GammaRamp.Data.pMatrixV2;
            /* Start from previous OsGamma so STAGE_CONTROL_NO_CHANGE preserves prior stages */
            RtlCopyMemory(parsed, a->OsGamma, sizeof(*parsed));
            parsed->Type = (ULONG)p->GammaRamp.Type;

            if (v2->StageControlLookupTable1DDegamma == D3DKMDT_COLORSPACE_TRANSFORM_STAGE_CONTROL_BYPASS) {
                parsed->HasDegammaLut1D = FALSE;
            } else if (v2->StageControlLookupTable1DDegamma == D3DKMDT_COLORSPACE_TRANSFORM_STAGE_CONTROL_ENABLE) {
                parsed->HasDegammaLut1D = QcdxParseDegammaQ24(v2->LookupTable1DDegamma, parsed->DegammaQ24);
            }

            if (v2->StageControlColorMatrix3x3 == D3DKMDT_COLORSPACE_TRANSFORM_STAGE_CONTROL_BYPASS) {
                parsed->HasMatrix = FALSE;
                parsed->HasOffset = FALSE;
                RtlZeroMemory(parsed->MatrixQ15, sizeof(parsed->MatrixQ15));
                parsed->MatrixQ15[0][0] = 32768;
                parsed->MatrixQ15[1][1] = 32768;
                parsed->MatrixQ15[2][2] = 32768;
            } else if (v2->StageControlColorMatrix3x3 == D3DKMDT_COLORSPACE_TRANSFORM_STAGE_CONTROL_ENABLE) {
                BOOLEAN anyNonZero = FALSE;
                BOOLEAN nonIdentMat = FALSE;
                for (ULONG r = 0; r < 3u; r++) {
                    for (ULONG c = 0; c < 3u; c++) {
                        LONG q = QcdxFloatBitsToQ15(QcdxFloatPtrToBits(&v2->ColorMatrix3x3[r][c]));
                        if (q != 0) anyNonZero = TRUE;
                        parsed->MatrixQ15[r][c] = q;
                        LONG diff = q - ((c == r) ? 32768 : 0);
                        if (diff < -4 || diff > 4) nonIdentMat = TRUE;
                    }
                    parsed->MatrixQ15[r][3] = 0;
                }
                parsed->HasMatrix = (anyNonZero && nonIdentMat) ? TRUE : FALSE;
                parsed->HasOffset = FALSE;
            }

            if (v2->StageControlLookupTable1DRegamma == D3DKMDT_COLORSPACE_TRANSFORM_STAGE_CONTROL_BYPASS) {
                parsed->HasLut1D = FALSE;
            } else if (v2->StageControlLookupTable1DRegamma == D3DKMDT_COLORSPACE_TRANSFORM_STAGE_CONTROL_ENABLE) {
                parsed->HasLut1D = QcdxParseLut1D4096(v2->LookupTable1DRegamma, parsed->Lut1D);
            }

            parsed->Active = (parsed->HasDegammaLut1D || parsed->HasMatrix || parsed->HasLut1D) ? TRUE : FALSE;
            break;
        }

        default:
            parsed->Active = FALSE;
            break;
    }

    if (!NT_SUCCESS(status)) {
        ExFreePoolWithTag(parsed, QCDX_TAG);
        return status;
    }

    ULONG nextGen = a->OsGamma->Generation + 1u;
    if (nextGen == 0u) nextGen = 1u;
    parsed->Generation = nextGen;
    RtlCopyMemory(a->OsGamma, parsed, sizeof(*parsed));
    KeMemoryBarrier();

    ULONG flags = (parsed->Active ? 1u : 0u) |
                  (parsed->HasMatrix ? 2u : 0u) |
                  (parsed->HasOffset ? 4u : 0u) |
                  (parsed->HasLut1D ? 8u : 0u) |
                  (a->HdrActive ? 0x10u : 0u) |
                  (parsed->HasDegammaLut1D ? 0x20u : 0u) |
                  ((nextGen & 0xFFFFu) << 16);
    QcdxTraceRecord(a, 0xF9u, ((ULONG)p->GammaRamp.Type << 24) | (flags & 0xFFFFFFu),
                    (ULONG)parsed->MatrixQ15[0][0],
                    (ULONG)parsed->MatrixQ15[2][2],
                    (NTSTATUS)parsed->MatrixQ15[0][3]);

    ExFreePoolWithTag(parsed, QCDX_TAG);

    if (a->DisplayActive && !a->Stopping && QcdxDpuEnabled(a)) {
        if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
            QcdxSyncDsppColor(a);
        } else {
            InterlockedExchange(&a->HdrSyncPending, 1);
            QcdxWakeDisplay(a);
        }
    }
    return STATUS_SUCCESS;
}

static BOOLEAN QcdxIsCrtcVsyncInterrupt(DXGK_INTERRUPT_TYPE type) {
    return type == DXGK_INTERRUPT_CRTC_VSYNC ||
           type == DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY ||
           type == DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2 ||
           type == DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY3;
}

NTSTATUS APIENTRY QcdxControlInterrupt(HANDLE adapter, const DXGK_INTERRUPT_TYPE type, BOOLEAN enable) {
    QCDX_ADAPTER *a = adapter;
    if (QcdxIsCrtcVsyncInterrupt(type)) {
        if (a && a->DisplayActive) {
            if (enable) {
                InterlockedExchange(&a->VsyncInterruptType, (LONG)type);
            }
            InterlockedExchange(&a->VsyncEnabled, enable ? 1 : 0);
            QcdxDpuEnableVsync(a, enable);
            QcdxWakeVsync(a);
            if (enable) QcdxWakeDisplay(a);
        }
        return STATUS_SUCCESS;
    }
    return STATUS_NOT_IMPLEMENTED;
}

static NTSTATUS APIENTRY ControlInterrupt2(HANDLE adapter, const DXGKARG_CONTROLINTERRUPT2 interruptControl) {
    return QcdxControlInterrupt(adapter,
                                interruptControl.InterruptType,
                                interruptControl.InterruptState == DXGK_INTERRUPT_ENABLE);
}

static NTSTATUS APIENTRY ControlInterrupt3(HANDLE adapter, const DXGKARG_CONTROLINTERRUPT3 *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p) return STATUS_INVALID_PARAMETER;
    if (p->VidPnSourceId) return STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_SOURCE;
    if (!QcdxIsCrtcVsyncInterrupt(p->InterruptType)) return STATUS_NOT_IMPLEMENTED;
    BOOLEAN enable = (p->InterruptState == DXGK_INTERRUPT_ENABLE) ? TRUE : FALSE;
    if (a->DisplayActive) {
        if (enable) {
            InterlockedExchange(&a->VsyncInterruptType, (LONG)p->InterruptType);
        }
        InterlockedExchange(&a->VsyncEnabled, enable ? 1 : 0);
        QcdxDpuEnableVsync(a, enable);
        QcdxWakeVsync(a);
        if (enable) QcdxWakeDisplay(a);
    }
    return STATUS_SUCCESS;
}

BOOLEAN QcdxNotifyVsync(PVOID context) {
    QCDX_ADAPTER *a = context;
    DXGKARGCB_NOTIFY_INTERRUPT_DATA notification;
    RtlZeroMemory(&notification, sizeof(notification));
    LONG vsyncType = InterlockedCompareExchange(&a->VsyncInterruptType, 0, 0);
    if (vsyncType == (LONG)DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2) {
        DXGK_MULTIPLANE_OVERLAY_VSYNC_INFO2 planes[2];
        RtlZeroMemory(planes, sizeof(planes));
        UINT planeCount = 0u;
        if (InterlockedCompareExchange(&a->MpoPlaneActive[0], 0, 0) != 0) {
            planes[planeCount].LayerIndex = 0u;
            planes[planeCount].PresentId = (ULONGLONG)ReadAcquire64(&a->MpoPresentId[0]);
            planes[planeCount].Flags.Value = 0u;
            planeCount++;
        }
        if (InterlockedCompareExchange(&a->MpoPlaneActive[1], 0, 0) != 0) {
            planes[planeCount].LayerIndex = 1u;
            planes[planeCount].PresentId = (ULONGLONG)ReadAcquire64(&a->MpoPresentId[1]);
            planes[planeCount].Flags.Value = 0u;
            planeCount++;
        }
        notification.InterruptType = DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2;
        notification.Flags.ValidPhysicalAdapterMask = 1;
        notification.CrtcVsyncWithMultiPlaneOverlay2.VidPnTargetId = 0u;
        notification.CrtcVsyncWithMultiPlaneOverlay2.PhysicalAdapterMask = 1u;
        notification.CrtcVsyncWithMultiPlaneOverlay2.MultiPlaneOverlayVsyncInfoCount = planeCount;
        notification.CrtcVsyncWithMultiPlaneOverlay2.pMultiPlaneOverlayVsyncInfo = planeCount ? planes : NULL;
        a->Dxgk.DxgkCbNotifyInterrupt(a->Dxgk.DeviceHandle, &notification);
        InterlockedExchange(&a->SchedulerDpcPending, 1);
        return a->Dxgk.DxgkCbQueueDpc(a->Dxgk.DeviceHandle);
    }
    notification.InterruptType = DXGK_INTERRUPT_CRTC_VSYNC;
    notification.Flags.ValidPhysicalAdapterMask = 1;
    notification.CrtcVsync.PhysicalAdapterMask = 1;
    /*
     * On UEFI GOP CPU-copy scanout, only report a primary address as presented to dxgkrnl
     * AFTER QcdxDisplayCopyScanout has completely finished copying it. Otherwise a 120 Hz
     * VSync can prematurely release the buffer back to DWM while QcdxDisplayWorker is still
     * mid-copy from MmWriteCombined Segment 1, causing DWM's black clear to flash as
     * horizontal black lines on the physical panel.
     */
    ULONGLONG activeAddr = (!QcdxDpuEnabled(a) && a->PresentedAddress)
                           ? a->PresentedAddress
                           : a->ScanoutAddress;
    notification.CrtcVsync.PhysicalAddress.QuadPart = (LONGLONG)activeAddr;
    a->Dxgk.DxgkCbNotifyInterrupt(a->Dxgk.DeviceHandle, &notification);
    InterlockedExchange(&a->SchedulerDpcPending, 1);
    return a->Dxgk.DxgkCbQueueDpc(a->Dxgk.DeviceHandle);
}

typedef struct {
    QCDX_ADAPTER *Adapter;
    ULONG Segment;
    ULONGLONG Offset;
    ULONGLONG Address;
    ULONG Pitch;
    SIZE_T Bytes;
    PUCHAR Cpu;
} QCDX_SCANOUT_SNAPSHOT;

static BOOLEAN SnapshotScanoutAtIrql(PVOID context) {
    QCDX_SCANOUT_SNAPSHOT *s = context;
    QCDX_ADAPTER *a = s->Adapter;
    s->Segment = a->ScanoutSegment;
    s->Offset = a->ScanoutOffset;
    s->Address = a->ScanoutAddress;
    s->Pitch = a->ScanoutPitch;
    s->Bytes = a->ScanoutBytes;
    s->Cpu = a->ScanoutCpu;
    return TRUE;
}

typedef struct {
    QCDX_ADAPTER *Adapter;
    ULONGLONG Address;
} QCDX_PRESENTED_COMMIT;

static BOOLEAN CommitPresentedAtIrql(PVOID context) {
    QCDX_PRESENTED_COMMIT *c = context;
    c->Adapter->PresentedAddress = c->Address;
    return TRUE;
}

static VOID QcdxDisplayCopyScanout(QCDX_ADAPTER *a) {
    if (!a || !a->DisplayActive || !a->Framebuffer || !a->PanelOn) return;
    if (!InterlockedExchange(&a->FlipPending, 0)) return;
    if (ExAcquireRundownProtection(&a->ScanoutAccess)) {
        QCDX_SCANOUT_SNAPSHOT snap = {0};
        snap.Adapter = a;
        BOOLEAN syncOk = FALSE;
        if (!NT_SUCCESS(a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, SnapshotScanoutAtIrql, &snap, 0, &syncOk))) {
            SnapshotScanoutAtIrql(&snap);
        }
        BOOLEAN copied = FALSE;
        if (snap.Segment == 1u) {
            PUCHAR source = snap.Cpu ? snap.Cpu : (a->Memory.Segment.Cpu + (SIZE_T)snap.Offset);
            if (source && snap.Pitch >= a->DisplayInfo.Width * 4u && snap.Offset <= a->Memory.Segment.Size &&
                (ULONGLONG)snap.Pitch * a->DisplayInfo.Height <= a->Memory.Segment.Size - snap.Offset) {
                SIZE_T rowBytes = (SIZE_T)a->DisplayInfo.Width * 4u;
                if (a->DisplayInfo.Pitch == rowBytes && snap.Pitch == rowBytes) {
                    RtlCopyMemory(a->Framebuffer, source, rowBytes * a->DisplayInfo.Height);
                } else {
                    for (ULONG y = 0; y < a->DisplayInfo.Height; y++) {
                        RtlCopyMemory(a->Framebuffer + (SIZE_T)y * a->DisplayInfo.Pitch,
                                      source + (SIZE_T)y * snap.Pitch,
                                      rowBytes);
                    }
                }
                KeMemoryBarrier();
                copied = TRUE;
            }
        } else if (snap.Segment == 2u && snap.Pitch >= a->DisplayInfo.Width * 4u && snap.Bytes) {
            PVOID map = NULL;
            PMDL mdl = NULL;
            if (NT_SUCCESS(QcdxMapSharedCpu(a, snap.Offset, snap.Bytes, &map, &mdl)) && map) {
                PUCHAR source = (PUCHAR)map;
                SIZE_T rowBytes = (SIZE_T)a->DisplayInfo.Width * 4u;
                if (a->DisplayInfo.Pitch == rowBytes && snap.Pitch == rowBytes) {
                    RtlCopyMemory(a->Framebuffer, source, rowBytes * a->DisplayInfo.Height);
                } else {
                    for (ULONG y = 0; y < a->DisplayInfo.Height; y++) {
                        RtlCopyMemory(a->Framebuffer + (SIZE_T)y * a->DisplayInfo.Pitch,
                                      source + (SIZE_T)y * snap.Pitch,
                                      rowBytes);
                    }
                }
                KeMemoryBarrier();
                copied = TRUE;
                MmUnmapLockedPages(map, mdl);
                IoFreeMdl(mdl);
            }
        }
        if (copied && snap.Address) {
            QCDX_PRESENTED_COMMIT commit = {a, snap.Address};
            BOOLEAN commitOk = FALSE;
            if (!NT_SUCCESS(a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, CommitPresentedAtIrql, &commit, 0, &commitOk))) {
                a->PresentedAddress = snap.Address;
            }
        }
        ExReleaseRundownProtection(&a->ScanoutAccess);
    }
}

VOID QcdxDisplayPumpScanout(QCDX_ADAPTER *a, BOOLEAN tick) {
    if (!a || !a->DisplayActive || !a->Framebuffer) return;
    if (tick || !a->VsyncEnabled) {
        QcdxDisplayCopyScanout(a);
    }
    if (tick && a->ScanoutPitch) {
        BOOLEAN result = FALSE;
        NTSTATUS status = a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, QcdxNotifyVsync, a, 0, &result);
        if (!NT_SUCCESS(status)) InterlockedExchange(&a->Failed, status);
    }
}

static VOID QcdxVsyncTimerCallback(PEX_TIMER timer, PVOID context) {
    UNREFERENCED_PARAMETER(timer);
    QCDX_ADAPTER *a = context;
    KeSetEvent(&a->VsyncWake, IO_NO_INCREMENT, FALSE);
}

static VOID QcdxScanoutTimerCallback(PEX_TIMER timer, PVOID context) {
    UNREFERENCED_PARAMETER(timer);
    QCDX_ADAPTER *a = context;
    KeSetEvent(&a->DisplayWake, IO_NO_INCREMENT, FALSE);
}

VOID QcdxVsyncWorker(PVOID context) {
    QCDX_ADAPTER *a = context;
    KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY);

    PEX_TIMER timer = ExAllocateTimer(QcdxVsyncTimerCallback, a, EX_TIMER_HIGH_RESOLUTION);
    EXT_SET_PARAMETERS params;
    ExInitializeSetTimerParameters(&params);
    params.NoWakeTolerance = 0;

    ULONGLONG nextVsync = 0;
    BOOLEAN timerArmed = FALSE;

    for (;;) {
        if (a->Stopping) break;
        BOOLEAN active = a->DisplayActive && !QcdxDpuEnabled(a) && a->VsyncEnabled && !a->Stopping;
        if (!active) {
            if (timer && timerArmed) {
                ExCancelTimer(timer, NULL);
                timerArmed = FALSE;
            }
            nextVsync = 0;
            KeWaitForSingleObject(&a->VsyncWake, Executive, KernelMode, FALSE, NULL);
            continue;
        }

        ULONG hz = a->RefreshRate ? a->RefreshRate : 60u;
        ULONGLONG period = (10000000ULL + hz / 2u) / hz;
        ULONGLONG now = KeQueryInterruptTime();
        if (!nextVsync || nextVsync > now + period) {
            nextVsync = now + period;
        }

        if (now < nextVsync) {
            ULONGLONG toVsync = nextVsync - now;
            if (timer) {
                ExSetTimer(timer, -(LONGLONG)toVsync, 0, &params);
                timerArmed = TRUE;
                KeWaitForSingleObject(&a->VsyncWake, Executive, KernelMode, FALSE, NULL);
            } else {
                LARGE_INTEGER timeout;
                timeout.QuadPart = -(LONGLONG)toVsync;
                KeWaitForSingleObject(&a->VsyncWake, Executive, KernelMode, FALSE, &timeout);
            }
            if (a->Stopping) break;
            now = KeQueryInterruptTime();
            if (now < nextVsync) {
                continue;
            }
        }

        timerArmed = FALSE;
        nextVsync += period;
        if (nextVsync <= now) {
            nextVsync = now + period;
        }

        if (a->DisplayActive && !QcdxDpuEnabled(a) && a->VsyncEnabled &&
            a->ScanoutPitch && !a->Stopping) {
            BOOLEAN result = FALSE;
            NTSTATUS status = a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, QcdxNotifyVsync, a, 0, &result);
            if (!NT_SUCCESS(status)) InterlockedExchange(&a->Failed, status);
        }
    }

    if (timer) {
        ExDeleteTimer(timer, TRUE, TRUE, NULL);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

VOID QcdxDisplayWorker(PVOID context) {
    QCDX_ADAPTER *a = context;
    KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY - 2);
    PEX_TIMER paceTimer = ExAllocateTimer(QcdxScanoutTimerCallback, a, EX_TIMER_HIGH_RESOLUTION);
    EXT_SET_PARAMETERS params;
    ExInitializeSetTimerParameters(&params);
    params.NoWakeTolerance = 0;

    ULONGLONG nextCopy = 0;
    BOOLEAN timerArmed = FALSE;

    for (;;) {
        if (a->Stopping) break;
        ULONGLONG ltpoWait = 0ULL;
        QcdxDisplayLtpoTick(a, &ltpoWait);
        if (a->Stopping) break;
        ULONGLONG colorWait = 0ULL;
        QcdxColorPoll(a, &colorWait);
        if (a->Stopping) break;
        if (InterlockedExchange(&a->HdrSyncPending, 0) != 0) {
            QcdxApplyHdrColorState(a);
            if (a->Stopping) break;
        }
        QcdxDpuWork(a);

        if (a->DisplayActive && !a->Stopping && a->FlipPending) {
            if (QcdxDpuEnabled(a)) {
                QcdxDisplayCopyScanout(a);
                continue;
            }
            ULONG scanoutHz = a->GopScanoutHz ? a->GopScanoutHz : 60u;
            ULONGLONG copyPeriod = (10000000ULL + scanoutHz / 2u) / scanoutHz;
            ULONGLONG now = KeQueryInterruptTime();
            if (now >= nextCopy) {
                if (paceTimer && timerArmed) {
                    ExCancelTimer(paceTimer, NULL);
                    timerArmed = FALSE;
                }
                nextCopy = now + copyPeriod;
                QcdxDisplayCopyScanout(a);
                continue;
            }
            ULONGLONG waitTime = nextCopy - now;
            if (paceTimer) {
                if (!timerArmed) {
                    ExSetTimer(paceTimer, -(LONGLONG)waitTime, 0, &params);
                    timerArmed = TRUE;
                }
                KeWaitForSingleObject(&a->DisplayWake, Executive, KernelMode, FALSE, NULL);
                if (KeQueryInterruptTime() >= nextCopy) timerArmed = FALSE;
            } else {
                LARGE_INTEGER timeout;
                timeout.QuadPart = -(LONGLONG)waitTime;
                KeWaitForSingleObject(&a->DisplayWake, Executive, KernelMode, FALSE, &timeout);
            }
            continue;
        }

        if (paceTimer && timerArmed) {
            ExCancelTimer(paceTimer, NULL);
            timerArmed = FALSE;
        }
        ULONGLONG idleWait = ltpoWait;
        if (colorWait > 0ULL && (!idleWait || colorWait < idleWait)) {
            idleWait = colorWait;
        }
        if (idleWait > 0ULL) {
            LARGE_INTEGER timeout;
            timeout.QuadPart = -(LONGLONG)idleWait;
            KeWaitForSingleObject(&a->DisplayWake, Executive, KernelMode, FALSE, &timeout);
        } else {
            KeWaitForSingleObject(&a->DisplayWake, Executive, KernelMode, FALSE, NULL);
        }
    }

    if (paceTimer) {
        ExDeleteTimer(paceTimer, TRUE, TRUE, NULL);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static NTSTATUS SourceModes(QCDX_ADAPTER *a, D3DKMDT_HVIDPN h, const DXGK_VIDPN_INTERFACE *v) {
    D3DKMDT_HVIDPNSOURCEMODESET set;
    const DXGK_VIDPNSOURCEMODESET_INTERFACE *i;
    NTSTATUS acquired = v->pfnAcquireSourceModeSet(h, 0, &set, &i);
    if (NT_SUCCESS(acquired)) {
        const D3DKMDT_VIDPN_SOURCE_MODE *pinned = NULL;
        NTSTATUS pinnedStatus = i->pfnAcquirePinnedModeInfo(set, &pinned);
        if (NT_SUCCESS(pinnedStatus) && pinned) {
            BOOLEAN valid = pinned->Type == D3DKMDT_RMT_GRAPHICS &&
                            pinned->Format.Graphics.PrimSurfSize.cx == a->DisplayInfo.Width &&
                            pinned->Format.Graphics.PrimSurfSize.cy == a->DisplayInfo.Height &&
                            QcdxDisplayFormatSupported(pinned->Format.Graphics.PixelFormat);
            i->pfnReleaseModeInfo(set, pinned);
            v->pfnReleaseSourceModeSet(h, set);
            return valid ? STATUS_SUCCESS : STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_SOURCE_MODE;
        }
        v->pfnReleaseSourceModeSet(h, set);
        if (!NT_SUCCESS(pinnedStatus) && pinnedStatus != STATUS_GRAPHICS_MODE_NOT_PINNED) return pinnedStatus;
    }

    NTSTATUS status = v->pfnCreateNewSourceModeSet(h, 0, &set, &i);
    if (!NT_SUCCESS(status)) return status;

    static const D3DDDIFORMAT formats[] = {
        D3DDDIFMT_A8R8G8B8,
        D3DDDIFMT_X8R8G8B8,
        D3DDDIFMT_A8B8G8R8,
        D3DDDIFMT_X8B8G8R8,
        D3DDDIFMT_A2B10G10R10,
    };
    for (ULONG k = 0; k < RTL_NUMBER_OF(formats); k++) {
        D3DKMDT_VIDPN_SOURCE_MODE *m = NULL;
        status = i->pfnCreateNewModeInfo(set, &m);
        if (!NT_SUCCESS(status)) break;
        m->Type = D3DKMDT_RMT_GRAPHICS;
        m->Format.Graphics.PrimSurfSize.cx = a->DisplayInfo.Width;
        m->Format.Graphics.PrimSurfSize.cy = a->DisplayInfo.Height;
        m->Format.Graphics.VisibleRegionSize = m->Format.Graphics.PrimSurfSize;
        m->Format.Graphics.Stride = (a->DisplayInfo.Width * 4u + 255u) & ~255u;
        m->Format.Graphics.PixelFormat = formats[k];
        m->Format.Graphics.ColorBasis = D3DKMDT_CB_SCRGB;
        m->Format.Graphics.PixelValueAccessMode = D3DKMDT_PVAM_DIRECT;
        status = i->pfnAddMode(set, m);
        if (status == STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
            i->pfnReleaseModeInfo(set, m);
            status = STATUS_SUCCESS;
            continue;
        }
        if (!NT_SUCCESS(status)) {
            i->pfnReleaseModeInfo(set, m);
            break;
        }
    }
    if (NT_SUCCESS(status)) status = v->pfnAssignSourceModeSet(h, 0, set);
    if (!NT_SUCCESS(status)) v->pfnReleaseSourceModeSet(h, set);
    return status;
}

static NTSTATUS QcdxVidPnInterface(QCDX_ADAPTER *a, D3DKMDT_HVIDPN h,
                                   const DXGK_VIDPN_INTERFACE **v, BOOLEAN *isV2) {
    /*
     * Try DXGK_VIDPN_INTERFACE_VERSION_V2 first (paired with DxgkDdiSetTimingsFromVidPn
     * and dada_adreno display.c) and fall back to V1 if the OS supplies a V1 VidPN.
     */
    if (isV2) *isV2 = FALSE;
    NTSTATUS v2 = a->Dxgk.DxgkCbQueryVidPnInterface(h, DXGK_VIDPN_INTERFACE_VERSION_V2, v);
    if (NT_SUCCESS(v2)) {
        if (isV2) *isV2 = TRUE;
        return v2;
    }
    return a->Dxgk.DxgkCbQueryVidPnInterface(h, DXGK_VIDPN_INTERFACE_VERSION_V1, v);
}

static NTSTATUS TargetModes(QCDX_ADAPTER *a, D3DKMDT_HVIDPN h, const DXGK_VIDPN_INTERFACE *v, BOOLEAN isV2) {
    D3DKMDT_HVIDPNTARGETMODESET set;
    const DXGK_VIDPNTARGETMODESET_INTERFACE *i;
    NTSTATUS acquired = v->pfnAcquireTargetModeSet(h, 0, &set, &i);
    if (NT_SUCCESS(acquired)) {
        const D3DKMDT_VIDPN_TARGET_MODE *pinned = NULL;
        NTSTATUS pinnedStatus = i->pfnAcquirePinnedModeInfo(set, &pinned);
        if (NT_SUCCESS(pinnedStatus) && pinned) {
            ULONG hz = QcdxSignalRate(a, &pinned->VideoSignalInfo);
            BOOLEAN valid = (hz != 0u);
            i->pfnReleaseModeInfo(set, pinned);
            v->pfnReleaseTargetModeSet(h, set);
            return valid ? STATUS_SUCCESS : STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_TARGET_MODE;
        }
        v->pfnReleaseTargetModeSet(h, set);
        if (!NT_SUCCESS(pinnedStatus) && pinnedStatus != STATUS_GRAPHICS_MODE_NOT_PINNED) return pinnedStatus;
    }

    NTSTATUS status = v->pfnCreateNewTargetModeSet(h, 0, &set, &i);
    if (!NT_SUCCESS(status)) return status;

    for (ULONG n = 0; NT_SUCCESS(status) && n < DADA_RATE_COUNT; n++) {
        D3DKMDT_VIDPN_TARGET_MODE *m = NULL;
        status = i->pfnCreateNewModeInfo(set, &m);
        if (!NT_SUCCESS(status)) break;
        D3DKMDT_MODE_PREFERENCE pref = (QcdxSupportedRates[n] == 120u)
                                       ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;
        /* Preserve factory-initialized MinimumVSyncFreq tail on V1 VidPnInterface (avoids 0x113/7). */
        DadaInitializeTargetModeV1(m, QcdxDisplaySignalForRate(a, QcdxSupportedRates[n]), pref);
        m->WireFormatAndPreference.Rgb = 0x07u; /* 6/8/10 bpc */
        if (isV2) {
            if (a->EnableLtpoVrr != 0u && QcdxSupportedRates[n] == 120u) {
                m->MinimumVSyncFreq.Numerator = 60u;
                m->MinimumVSyncFreq.Denominator = 1u;
            } else {
                m->MinimumVSyncFreq.Numerator = D3DKMDT_FREQUENCY_NOTSPECIFIED;
                m->MinimumVSyncFreq.Denominator = D3DKMDT_FREQUENCY_NOTSPECIFIED;
            }
        }
        status = i->pfnAddMode(set, m);
        if (status == STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
            i->pfnReleaseModeInfo(set, m);
            status = STATUS_SUCCESS;
            continue;
        }
        if (!NT_SUCCESS(status)) {
            i->pfnReleaseModeInfo(set, m);
            break;
        }
    }
    if (NT_SUCCESS(status)) status = v->pfnAssignTargetModeSet(h, 0, set);
    if (!NT_SUCCESS(status)) v->pfnReleaseTargetModeSet(h, set);
    return status;
}

static NTSTATUS APIENTRY IsSupportedVidPn(HANDLE adapter, DXGKARG_ISSUPPORTEDVIDPN *p) {
    QCDX_ADAPTER *a = adapter;
    p->IsVidPnSupported = FALSE;
    if (!p->hDesiredVidPn) {
        p->IsVidPnSupported = TRUE;
        return STATUS_SUCCESS;
    }
    const DXGK_VIDPN_INTERFACE *v;
    BOOLEAN isV2 = FALSE;
    NTSTATUS status = QcdxVidPnInterface(a, p->hDesiredVidPn, &v, &isV2);
    if (!NT_SUCCESS(status)) return status;
    D3DKMDT_HVIDPNTOPOLOGY topology;
    const DXGK_VIDPNTOPOLOGY_INTERFACE *t;
    status = v->pfnGetTopology(p->hDesiredVidPn, &topology, &t);
    if (!NT_SUCCESS(status)) return status;
    SIZE_T count = 0;
    status = t->pfnGetNumPaths(topology, &count);
    if (!NT_SUCCESS(status)) return status;
    if (!count) {
        p->IsVidPnSupported = TRUE;
        return STATUS_SUCCESS;
    }
    if (count != 1) return STATUS_SUCCESS;
    const D3DKMDT_VIDPN_PRESENT_PATH *path;
    status = t->pfnAcquireFirstPathInfo(topology, &path);
    if (!NT_SUCCESS(status)) return status;
    p->IsVidPnSupported = !path->VidPnSourceId && !path->VidPnTargetId &&
                          (QcdxRotationSupported(path->ContentTransformation.Rotation) ||
                           path->ContentTransformation.Rotation == D3DKMDT_VPPR_UNPINNED) &&
                          (path->ContentTransformation.Scaling == D3DKMDT_VPPS_IDENTITY ||
                           path->ContentTransformation.Scaling == D3DKMDT_VPPS_UNPINNED);
    t->pfnReleasePathInfo(topology, path);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY RecommendFunctionalVidPn(HANDLE adapter, const DXGKARG_RECOMMENDFUNCTIONALVIDPN *p) {
    UNREFERENCED_PARAMETER(adapter);
    UNREFERENCED_PARAMETER(p);
    return STATUS_GRAPHICS_NO_RECOMMENDED_FUNCTIONAL_VIDPN;
}

static NTSTATUS APIENTRY EnumVidPnCofuncModality(HANDLE adapter, const DXGKARG_ENUMVIDPNCOFUNCMODALITY *p) {
    QCDX_ADAPTER *a = adapter;
    const DXGK_VIDPN_INTERFACE *v;
    BOOLEAN isV2 = FALSE;
    NTSTATUS status = QcdxVidPnInterface(a, p->hConstrainingVidPn, &v, &isV2);
    if (!NT_SUCCESS(status)) return status;
    if (p->EnumPivotType != D3DKMDT_EPT_VIDPNSOURCE) status = SourceModes(a, p->hConstrainingVidPn, v);
    if (NT_SUCCESS(status) && p->EnumPivotType != D3DKMDT_EPT_VIDPNTARGET) {
        status = TargetModes(a, p->hConstrainingVidPn, v, isV2);
    }
    if (NT_SUCCESS(status)) {
        D3DKMDT_HVIDPNTOPOLOGY topology;
        const DXGK_VIDPNTOPOLOGY_INTERFACE *t;
        status = v->pfnGetTopology(p->hConstrainingVidPn, &topology, &t);
        if (!NT_SUCCESS(status)) return status;
        const D3DKMDT_VIDPN_PRESENT_PATH *path;
        status = t->pfnAcquireFirstPathInfo(topology, &path);
        if (status == STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET || status == STATUS_GRAPHICS_DATASET_IS_EMPTY) {
            return STATUS_SUCCESS;
        }
        if (!NT_SUCCESS(status)) return status;
        D3DKMDT_VIDPN_PRESENT_PATH supported = *path;
        if (QcdxPathSupport(&supported, p)) status = t->pfnUpdatePathSupportInfo(topology, &supported);
        t->pfnReleasePathInfo(topology, path);
    }
    return status;
}

static volatile LONG64 QcdxTimingChangeSeq = 0;

static NTSTATUS QcdxApplyFunctionalVidPn(QCDX_ADAPTER *a, D3DKMDT_HVIDPN hFunctionalVidPn, BOOLEAN active) {
    if (!a || !hFunctionalVidPn) {
        if (a) {
            a->Visible = FALSE;
            a->ScanoutPitch = 0;
            InterlockedExchange(&a->FlipPending, 0);
        }
        return STATUS_SUCCESS;
    }
    const DXGK_VIDPN_INTERFACE *v;
    BOOLEAN isV2 = FALSE;
    NTSTATUS status = QcdxVidPnInterface(a, hFunctionalVidPn, &v, &isV2);
    if (!NT_SUCCESS(status)) return status;
    D3DKMDT_HVIDPNTOPOLOGY topology;
    const DXGK_VIDPNTOPOLOGY_INTERFACE *t;
    status = v->pfnGetTopology(hFunctionalVidPn, &topology, &t);
    if (!NT_SUCCESS(status)) return status;
    SIZE_T count = 0;
    status = t->pfnGetNumPaths(topology, &count);
    if (!NT_SUCCESS(status)) return status;
    if (!count) {
        a->Visible = FALSE;
        a->ScanoutPitch = 0;
        InterlockedExchange(&a->FlipPending, 0);
        return STATUS_SUCCESS;
    }
    const D3DKMDT_VIDPN_PRESENT_PATH *path = NULL;
    status = t->pfnAcquireFirstPathInfo(topology, &path);
    if (!NT_SUCCESS(status)) return status;
    BOOLEAN valid = QcdxRotationSupported(path->ContentTransformation.Rotation);
    t->pfnReleasePathInfo(topology, path);
    if (!valid) return STATUS_GRAPHICS_VIDPN_MODALITY_NOT_SUPPORTED;

    D3DKMDT_HVIDPNSOURCEMODESET set;
    const DXGK_VIDPNSOURCEMODESET_INTERFACE *i;
    status = v->pfnAcquireSourceModeSet(hFunctionalVidPn, 0, &set, &i);
    if (!NT_SUCCESS(status)) return status;
    const D3DKMDT_VIDPN_SOURCE_MODE *m = NULL;
    status = i->pfnAcquirePinnedModeInfo(set, &m);
    if (status == STATUS_GRAPHICS_MODE_NOT_PINNED && !m) status = STATUS_SUCCESS;
    ULONG committedStride = (a->DisplayInfo.Width * 4u + 255u) & ~255u;
    if (NT_SUCCESS(status) && m) {
        BOOLEAN fmtOk = QcdxDisplayFormatSupported(m->Format.Graphics.PixelFormat);
        if (fmtOk) committedStride = m->Format.Graphics.Stride;
        if (m->Type != D3DKMDT_RMT_GRAPHICS ||
            m->Format.Graphics.PrimSurfSize.cx != a->DisplayInfo.Width ||
            m->Format.Graphics.PrimSurfSize.cy != a->DisplayInfo.Height || !fmtOk) {
            status = STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_SOURCE_MODE;
        }
        i->pfnReleaseModeInfo(set, m);
    }
    v->pfnReleaseSourceModeSet(hFunctionalVidPn, set);
    if (!NT_SUCCESS(status)) return status;

    ULONG targetHz = a->RefreshRate ? a->RefreshRate : 120u;
    D3DKMDT_HVIDPNTARGETMODESET targets;
    const DXGK_VIDPNTARGETMODESET_INTERFACE *ti;
    status = v->pfnAcquireTargetModeSet(hFunctionalVidPn, 0, &targets, &ti);
    if (!NT_SUCCESS(status)) return status;
    const D3DKMDT_VIDPN_TARGET_MODE *target = NULL;
    status = ti->pfnAcquirePinnedModeInfo(targets, &target);
    if (NT_SUCCESS(status) && target) {
        targetHz = QcdxSignalRate(a, &target->VideoSignalInfo);
        ti->pfnReleaseModeInfo(targets, target);
    } else if (status == STATUS_GRAPHICS_MODE_NOT_PINNED && !target) {
        status = STATUS_SUCCESS;
    }
    v->pfnReleaseTargetModeSet(hFunctionalVidPn, targets);
    if (!NT_SUCCESS(status)) return status;
    if (!targetHz) return STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_TARGET_MODE;

    /* Apply physical panel rate; fall back gracefully if DSI is temporarily unavailable. */
    NTSTATUS rateStatus = QcdxDisplaySetTargetRate(a, targetHz);
    if (!NT_SUCCESS(rateStatus) && targetHz != 120u) {
        return rateStatus;
    }

    a->ScanoutPitch = committedStride;
    if (active) {
        a->Visible = TRUE;
        QcdxWakeWorker(a);
    } else {
        a->Visible = FALSE;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY CommitVidPn(HANDLE adapter, const DXGKARG_COMMITVIDPN *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p || (p->AffectedVidPnSourceId && p->AffectedVidPnSourceId != D3DDDI_ID_ALL)) {
        return STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_SOURCE;
    }
    return QcdxApplyFunctionalVidPn(a, p->hFunctionalVidPn, TRUE);
}

static NTSTATUS APIENTRY SetTimingsFromVidPn(HANDLE adapter, DXGKARG_SETTIMINGSFROMVIDPN *p) {
    C_ASSERT(sizeof(DXGK_SET_TIMING_PATH_INFO) == 56);
    C_ASSERT(FIELD_OFFSET(DXGK_SET_TIMING_PATH_INFO, OutputFlags) == 0x10);
    C_ASSERT(FIELD_OFFSET(DXGK_SET_TIMING_PATH_INFO, TargetState) == 0x18);
    C_ASSERT(FIELD_OFFSET(DXGK_SET_TIMING_PATH_INFO, DiagnosticInfo) == 0x30);
    C_ASSERT(FIELD_OFFSET(DXGK_SET_TIMING_PATH_INFO, Reserved) == 0x33);

    QCDX_ADAPTER *a = adapter;
    if (!p) return STATUS_SUCCESS;
    if (p->pResultsFlags) {
        p->pResultsFlags->Value = 0u;
    }
    if (a) {
        if (!p->PathCount || !p->hFunctionalVidPn) {
            a->Visible = FALSE;
            a->ScanoutPitch = 0;
            InterlockedExchange(&a->FlipPending, 0);
        } else {
            BOOLEAN active = TRUE;
            ULONG wireCs = a->OutputWireColorSpace;
            ULONG wireFmt = a->SelectedWireFormat;
            BOOLEAN haveTargetInfo = FALSE;
            if (p->pSetTimingPathInfo) {
                active = FALSE;
                for (UINT idx = 0; idx < p->PathCount; idx++) {
                    const DXGK_SET_TIMING_PATH_INFO *pi = &p->pSetTimingPathInfo[idx];
                    if (pi->VidPnTargetId == 0u) {
                        wireCs = (ULONG)pi->OutputWireColorSpace;
                        wireFmt = pi->SelectedWireFormat.Value;
                        haveTargetInfo = TRUE;
                        if (pi->Input.VidPnPathUpdates != 3u && pi->Input.Active) {
                            active = TRUE;
                            break;
                        }
                    }
                }
            }
            (VOID)QcdxApplyFunctionalVidPn(a, p->hFunctionalVidPn, active);
            if (haveTargetInfo) {
                BOOLEAN wantHdr = (a->EnableHdr10 != 0u && QcdxDpuEnabled(a) &&
                                   wireCs == (ULONG)D3DDDI_OUTPUT_WIRE_COLOR_SPACE_G2084_P2020)
                                  ? TRUE : FALSE;
                BOOLEAN hdrChanged = (wantHdr != a->HdrActive);
                a->OutputWireColorSpace = wireCs;
                a->SelectedWireFormat = wireFmt;
                a->HdrActive = wantHdr;
                QcdxTraceRecord(a, 0xF8u, wireCs, wireFmt, (wantHdr ? 1u : 0u) | (hdrChanged ? 2u : 0u), STATUS_SUCCESS);
                if (hdrChanged || wantHdr) {
                    QcdxApplyHdrColorState(a);
                } else if (a->OsGamma && a->OsGamma->Active) {
                    QcdxSyncDsppColor(a);
                }
            }
        }
    }
    if (p->pSetTimingPathInfo) {
        for (UINT idx = 0; idx < p->PathCount; idx++) {
            DXGK_SET_TIMING_PATH_INFO *pi = &p->pSetTimingPathInfo[idx];
            /* Preserve VidPnTargetId (+0x00), Selected (+0x04..+0x0B), and InputFlags (+0x0C). */
            pi->OutputFlags = 0u;
            RtlZeroMemory(&pi->TargetState, sizeof(pi->TargetState));
            pi->TargetState.ConnectionChangeId = (ULONGLONG)InterlockedIncrement64(&QcdxTimingChangeSeq);
            pi->TargetState.TargetId = pi->VidPnTargetId & 0xFFFFFFu;
            pi->TargetState.ConnectionStatus = 14u; /* LinkConfigurationSucceeded (0xE) */
            pi->GlitchCause = 255u;    /* DXGK_GLITCH_CAUSE_NONE */
            pi->GlitchEffect = 255u;   /* DXGK_GLITCH_EFFECT_SEAMLESS */
            pi->GlitchDuration = 255u; /* DXGK_GLITCH_DURATION_NONE */
            pi->Reserved = 0u;         /* +0x33 == 0 */
        }
    }
    /* ADAPTER_DISPLAY::DdiSetTimingsFromVidPn accepts ONLY STATUS_SUCCESS or STATUS_NO_MEMORY. */
    return STATUS_SUCCESS;
}

static __inline BOOLEAN QcdxAllocIsUbwc(const QCDX_ALLOCATION *alloc) {
    if (!alloc) return FALSE;
    const qct_subresource_info_t *sr = &alloc->Info.subresources[0];
    return (sr->planarOffset1 != 0u && sr->planarPitch1 != 0u) ||
           (sr->ubwcFlagPitch != 0u) ||
           (((alloc->Info.flags0 & 1u) != 0u) && ((alloc->Info.tileUbwcFlags & 2u) != 0u));
}

static __inline BOOLEAN QcdxAllocIsTiled(const QCDX_ALLOCATION *alloc) {
    if (!alloc) return FALSE;
    /*
     * Verified against SM8750 qcdx11arm64xum.dll (0x180170f48..0x18017107c),
     * qcdxkm8750.sys (0x1406537f8..0x140653804, 0x140654150..0x14065418c),
     * qcdxkm8480.sys (0x1406f3cd4..0x1406f3ce0), and live Xiaomi 15 primary probes:
     *   - subresources[0].planarOffset1 (+0x110) & planarPitch1 (+0x114) carry Plane 0
     *     UBWC 5.0 flag buffer size (= pixel data offset) & flag pitch (128B on 1200x2670).
     *   - subresources[0].ubwcFlagPitch (+0x108) > 0 identifies secondary/legacy UBWC layout.
     *   - allocFlags (+0x3C) bit 25 (QCT_ALLOC_FLAG_MACROTILE) identifies Macrotile surfaces.
     *   - tileUbwcFlags (+0x8C) bits 0..1 are preserved for legacy DX11 tiled/UBWC paths;
     *     bits 3/4/8/14 (e.g. 0x4118) are DX11 bind/usage flags and NOT Macrotile.
     */
    return QcdxAllocIsUbwc(alloc) ||
           ((alloc->Info.allocFlags & QCT_ALLOC_FLAG_MACROTILE) != 0u) ||
           (((alloc->Info.flags0 & 1u) != 0u) && ((alloc->Info.tileUbwcFlags & 3u) != 0u));
}

static BOOLEAN QcdxMpoFormatInfo(ULONG rawFmt, BOOLEAN allowYuv, PBOOLEAN outIsYuv, PULONG outCanonFmt) {
    if (outIsYuv) *outIsYuv = FALSE;
    switch (rawFmt) {
    case 87u:
    case 91u:
    case D3DDDIFMT_A8R8G8B8:
        if (outCanonFmt) *outCanonFmt = 87u;
        return TRUE;
    case 88u:
    case 93u:
    case D3DDDIFMT_X8R8G8B8:
        if (outCanonFmt) *outCanonFmt = 88u;
        return TRUE;
    case 28u:
    case 29u:
    case D3DDDIFMT_A8B8G8R8:
        if (outCanonFmt) *outCanonFmt = 28u;
        return TRUE;
    case D3DDDIFMT_X8B8G8R8:
        if (outCanonFmt) *outCanonFmt = D3DDDIFMT_X8B8G8R8;
        return TRUE;
    case 24u:
    case D3DDDIFMT_A2B10G10R10:
        if (outCanonFmt) *outCanonFmt = 24u;
        return TRUE;
    case 103u:
    case 0x3231564Eu: /* 'NV12' */
        if (!allowYuv) return FALSE;
        if (outIsYuv) *outIsYuv = TRUE;
        if (outCanonFmt) *outCanonFmt = 103u;
        return TRUE;
    case 107u:
    case D3DDDIFMT_YUY2:
        if (!allowYuv) return FALSE;
        if (outIsYuv) *outIsYuv = TRUE;
        if (outCanonFmt) *outCanonFmt = 107u;
        return TRUE;
    default:
        return FALSE;
    }
}

static ULONG QcdxVrrDurationToHz(UINT duration100ns) {
    if (!duration100ns) return 0u;
    if (duration100ns >= 70000u && duration100ns <= 95000u) return 120u;
    if (duration100ns >= 100000u && duration100ns <= 125000u && DadaRateSupported(90u)) return 90u;
    if (duration100ns >= 145000u && duration100ns <= 190000u) return 60u;
    return 0u;
}

static BOOLEAN QcdxExtractRgbLayout(const QCDX_ADAPTER *a, const QCDX_ALLOCATION *alloc,
                                    ULONG width, ULONG height,
                                    PULONG outPitch, PULONG outDataOff,
                                    PULONG outMetaOff, PULONG outMetaPitch,
                                    PBOOLEAN outTiled, PBOOLEAN outUbwc) {
    if (!width || !height || width > 16384u || height > 16384u) return FALSE;
    ULONGLONG minPitch64 = (ULONGLONG)width * 4ULL;
    ULONGLONG maxPitch64 = minPitch64 * 4ULL;
    if (minPitch64 > 0xFFFFULL) return FALSE;
    ULONG minPitch = (ULONG)minPitch64;
    ULONG maxPitch = (maxPitch64 > 0xFFFFULL) ? 0xFFFFu : (ULONG)maxPitch64;
    ULONG pitch = (minPitch + 255u) & ~255u;
    ULONG dataOffset = 0u;
    ULONG metaOffset = 0u;
    ULONG metaPitch = 0u;
    BOOLEAN isTiled = FALSE;
    BOOLEAN isUbwc = FALSE;

    if (alloc) {
        const qct_subresource_info_t *sr = &alloc->Info.subresources[0];
        isUbwc = QcdxAllocIsUbwc(alloc);
        isTiled = QcdxAllocIsTiled(alloc);
        ULONG candPitch = sr->depth;
        if (candPitch < minPitch || candPitch > maxPitch) {
            candPitch = sr->pitchBytes;
        }
        if (candPitch >= minPitch && candPitch <= maxPitch) {
            pitch = candPitch;
        }
        ULONG candOff = sr->offsetBytes;
        if (isUbwc) {
            if (sr->planarOffset1 != 0u && sr->planarPitch1 != 0u) {
                metaPitch = sr->planarPitch1;
                ULONGLONG computedMeta = (ULONGLONG)candOff;
                ULONGLONG computedData = (ULONGLONG)candOff + sr->planarOffset1;
                if (computedData <= MAXULONG &&
                    computedData < alloc->AlignedSize &&
                    computedMeta < alloc->AlignedSize) {
                    metaOffset = (ULONG)computedMeta;
                    dataOffset = (ULONG)computedData;
                }
            } else {
                metaPitch = sr->ubwcFlagPitch;
                ULONGLONG rawFlagOff = sr->ubwcFlagOffset;
                ULONGLONG computedMeta = (rawFlagOff == 0ULL && candOff > 0u)
                                         ? 0ULL : ((ULONGLONG)candOff + rawFlagOff);
                if ((ULONGLONG)candOff < alloc->AlignedSize &&
                    computedMeta <= MAXULONG &&
                    computedMeta < alloc->AlignedSize) {
                    dataOffset = candOff;
                    metaOffset = (ULONG)computedMeta;
                }
            }
        } else if (isTiled) {
            if (candOff && (ULONGLONG)candOff < alloc->AlignedSize) {
                dataOffset = candOff;
            }
        } else {
            ULONGLONG tmpBytes = (ULONGLONG)pitch * height;
            if (candOff && tmpBytes <= alloc->AlignedSize &&
                (ULONGLONG)candOff <= alloc->AlignedSize - tmpBytes) {
                dataOffset = candOff;
            }
        }
    }

    if (pitch > 0xFFFFu) return FALSE;
    if (isUbwc && (!metaPitch || metaPitch > 0xFFFFu || !QcdxDpuUbwcActive((QCDX_ADAPTER *)a))) {
        return FALSE;
    }
    if (isTiled && !QcdxDpuEnabled((QCDX_ADAPTER *)a)) {
        return FALSE;
    }

    *outPitch = pitch;
    *outDataOff = dataOffset;
    *outMetaOff = metaOffset;
    *outMetaPitch = metaPitch;
    *outTiled = isTiled;
    *outUbwc = isUbwc;
    return TRUE;
}

static BOOLEAN QcdxExtractOverlayLayout(const QCDX_ADAPTER *a, const QCDX_ALLOCATION *alloc,
                                        BOOLEAN isYuv, ULONG canonFmt,
                                        PULONG outSurfW, PULONG outSurfH,
                                        PULONG outPitch, PULONG outDataOff,
                                        PULONG outPlane1Off, PULONG outPlane1Pitch,
                                        PULONG outMetaOff, PULONG outMetaPitch,
                                        PBOOLEAN outTiled, PBOOLEAN outUbwc) {
    if (!a || !alloc || alloc->SegmentId != 1u) return FALSE;
    const qct_subresource_info_t *sr = &alloc->Info.subresources[0];
    ULONG w = sr->width;
    ULONG h = sr->height;
    if (!w || !h || w > 16384u || h > 16384u) return FALSE;
    ULONGLONG allocSize = alloc->AlignedSize ? alloc->AlignedSize : alloc->Info.allocationSize;

    if (!isYuv) {
        if (!QcdxExtractRgbLayout(a, alloc, w, h, outPitch, outDataOff,
                                  outMetaOff, outMetaPitch, outTiled, outUbwc)) {
            return FALSE;
        }
        ULONGLONG reqEnd = *outTiled ? allocSize : ((ULONGLONG)(*outDataOff) + (ULONGLONG)(*outPitch) * h);
        if (reqEnd > allocSize) return FALSE;
        *outSurfW = w;
        *outSurfH = h;
        *outPlane1Off = 0u;
        *outPlane1Pitch = 0u;
        return TRUE;
    }

    if (QcdxAllocIsTiled(alloc)) return FALSE;
    ULONG yOff = sr->offsetBytes;
    ULONG yPitch = sr->pitchBytes;
    if (canonFmt == 103u) {
        if (!yPitch) yPitch = w;
        if (yPitch < w || yPitch > 0xFFFFu) return FALSE;
        ULONGLONG uvOff = 0ULL;
        ULONG uvPitch = 0u;
        if (sr->planarOffset1 != 0u && sr->planarPitch1 != 0u) {
            uvOff = (ULONGLONG)yOff + sr->planarOffset1;
            uvPitch = sr->planarPitch1;
        } else {
            ULONG ah = sr->alignedHeight ? sr->alignedHeight : h;
            if (ah > 16384u) return FALSE;
            uvOff = (ULONGLONG)yOff + (ULONGLONG)yPitch * ah;
            uvPitch = yPitch;
        }
        if (uvOff < yOff || uvOff > MAXULONG || uvPitch < ((w + 1u) & ~1u) || uvPitch > 0xFFFFu) {
            return FALSE;
        }
        ULONGLONG uvEnd = uvOff + (ULONGLONG)uvPitch * (((ULONGLONG)h + 1ULL) / 2ULL);
        if (uvEnd > allocSize) return FALSE;
        *outSurfW = w;
        *outSurfH = h;
        *outPitch = yPitch;
        *outDataOff = yOff;
        *outPlane1Off = (ULONG)uvOff;
        *outPlane1Pitch = uvPitch;
        *outMetaOff = 0u;
        *outMetaPitch = 0u;
        *outTiled = FALSE;
        *outUbwc = FALSE;
        return TRUE;
    }

    /* YUY2 packed 4:2:2 (2 bytes per pixel) */
    ULONGLONG minYuy2Pitch = (ULONGLONG)w * 2ULL;
    if (minYuy2Pitch > 0xFFFFULL) return FALSE;
    if (!yPitch) yPitch = (ULONG)minYuy2Pitch;
    if (yPitch < minYuy2Pitch || yPitch > 0xFFFFu) return FALSE;
    if ((ULONGLONG)yOff + (ULONGLONG)yPitch * h > allocSize) return FALSE;
    *outSurfW = w;
    *outSurfH = h;
    *outPitch = yPitch;
    *outDataOff = yOff;
    *outPlane1Off = 0u;
    *outPlane1Pitch = 0u;
    *outMetaOff = 0u;
    *outMetaPitch = 0u;
    *outTiled = FALSE;
    *outUbwc = FALSE;
    return TRUE;
}

static NTSTATUS SetVidPnSourceAddressEx(HANDLE adapter, const DXGKARG_SETVIDPNSOURCEADDRESS *p,
                                        BOOLEAN isDirectFlip, BOOLEAN hasPresentId, ULONGLONG presentId) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p || p->VidPnSourceId || !a->Framebuffer || !a->Memory.Segment.Cpu) {
        if (a) QcdxTraceRecord(a, 0xF1u, p ? p->VidPnSourceId : 0xDEADu,
                               p ? p->PrimarySegment : 0u, 1u, STATUS_INVALID_PARAMETER);
        return STATUS_INVALID_PARAMETER;
    }
    InterlockedExchange64(&a->LastFlipTime, (LONG64)KeQueryInterruptTime());
    if (a->LtpoActive) {
        InterlockedExchange(&a->LtpoWakePending, 1);
        QcdxWakeDisplay(a);
    }
    QCDX_ALLOCATION *alloc = p->hAllocation;
    ULONG minPitch = a->DisplayInfo.Width * 4u;
    ULONG maxPitch = minPitch * 4u;
    ULONG pitch = (minPitch + 255u) & ~255u;
    ULONG dataOffset = 0u;
    ULONG metaOffset = 0u;
    ULONG metaPitch = 0u;
    BOOLEAN isTiled = FALSE;
    BOOLEAN isUbwc = FALSE;
    if (alloc) {
        isUbwc = QcdxAllocIsUbwc(alloc);
        isTiled = QcdxAllocIsTiled(alloc);
        ULONG candPitch = alloc->Info.subresources[0].depth;
        if (candPitch < minPitch || candPitch > maxPitch) {
            candPitch = alloc->Info.subresources[0].pitchBytes;
        }
        if (candPitch >= minPitch && candPitch <= maxPitch) {
            pitch = candPitch;
        }
        ULONG candOff = alloc->Info.subresources[0].offsetBytes;
        if (isUbwc) {
            const qct_subresource_info_t *sr = &alloc->Info.subresources[0];
            if (sr->planarOffset1 != 0u && sr->planarPitch1 != 0u) {
                /*
                 * Plane 0 RGB UBWC 5.0 layout (qcdx11arm64xum.dll 0x180170f48..0x180171040,
                 * qcdxkm8750.sys 0x1406537f8..0x140653804, verified on live Xiaomi 15):
                 *   offsetBytes (+0x100)   = UBWC flag buffer offset (0x0)
                 *   planarOffset1 (+0x110) = UBWC flag buffer size (= pixel payload offset, 0x15000)
                 *   planarPitch1 (+0x114)  = UBWC flag buffer stride (0x80 = 128 bytes)
                 */
                metaPitch = sr->planarPitch1;
                uint32_t computedMeta = candOff;
                uint32_t computedData = candOff + sr->planarOffset1;
                if (computedData >= candOff &&
                    (ULONGLONG)computedData < alloc->AlignedSize &&
                    (ULONGLONG)computedMeta < alloc->AlignedSize) {
                    metaOffset = computedMeta;
                    dataOffset = computedData;
                }
            } else {
                metaPitch = sr->ubwcFlagPitch;
                uint32_t rawFlagOff = sr->ubwcFlagOffset;
                uint32_t computedMeta = (rawFlagOff == 0u && candOff > 0u)
                                        ? 0u : (uint32_t)(candOff + rawFlagOff);
                if ((ULONGLONG)candOff < alloc->AlignedSize &&
                    (ULONGLONG)computedMeta < alloc->AlignedSize) {
                    dataOffset = candOff;
                    metaOffset = computedMeta;
                }
            }
        } else if (isTiled) {
            if (candOff && (ULONGLONG)candOff < alloc->AlignedSize) {
                dataOffset = candOff;
            }
        } else {
            SIZE_T tmpBytes = (SIZE_T)pitch * a->DisplayInfo.Height;
            if (candOff && (ULONGLONG)candOff + tmpBytes <= alloc->AlignedSize) {
                dataOffset = candOff;
            }
        }
    }
    SIZE_T bytes = (SIZE_T)pitch * a->DisplayInfo.Height;
    ULONGLONG offset = (ULONGLONG)p->PrimaryAddress.QuadPart;
    if (p->PrimarySegment == 1u) {
        if (offset >= QCDX_SEGMENT_ADDRESS) offset -= QCDX_SEGMENT_ADDRESS;
        ULONGLONG reqEnd = isTiled
                           ? (alloc ? alloc->AlignedSize : ((ULONGLONG)dataOffset + bytes))
                           : ((ULONGLONG)dataOffset + bytes);
        if (offset > a->Memory.Segment.Size || reqEnd > a->Memory.Segment.Size - offset) {
            QcdxTraceRecord(a, 0xF1u, (p->PrimarySegment << 16) | (pitch & 0xFFFFu),
                            (uint32_t)(offset & 0xFFFFFFFFULL), (uint32_t)a->Memory.Segment.Size,
                            STATUS_INVALID_PARAMETER);
            return STATUS_INVALID_PARAMETER;
        }
        a->ScanoutSegment = 1u;
        a->ScanoutOffset = offset + dataOffset;
        a->ScanoutBytes = bytes;
        a->ScanoutCpu = isTiled ? NULL : (a->Memory.Segment.Cpu + (SIZE_T)(offset + dataOffset));

        if (QcdxDpuEnabled(a)) {
            ULONGLONG segPhys = a->Memory.Segment.Physical + offset;
            QCDX_DPU_FLIP flip;
            RtlZeroMemory(&flip, sizeof(flip));
            flip.Physical = segPhys + dataOffset;
            flip.MetaPhysical = segPhys + metaOffset;
            flip.WddmAddress = (ULONGLONG)p->PrimaryAddress.QuadPart;
            flip.Pitch = pitch;
            flip.MetaPitch = metaPitch;
            flip.Format = alloc ? alloc->Info.format : (ULONG)a->DisplayInfo.ColorFormat;
            flip.TileUbwcFlags = alloc ? alloc->Info.allocFlags : 0u;
            flip.IsTiled = isTiled;
            flip.IsUbwc = isUbwc;
            flip.IsDirectFlip = isDirectFlip;
            flip.HasPresentId0 = hasPresentId;
            flip.PresentId0 = presentId;
            if (NT_SUCCESS(QcdxDpuQueue(a, &flip))) {
                a->ScanoutPitch = pitch;
                if (!a->ScanoutAddress) {
                    a->ScanoutAddress = (ULONGLONG)p->PrimaryAddress.QuadPart;
                }
                if (hasPresentId && !InterlockedCompareExchange(&a->MpoPlaneActive[0], 0, 0)) {
                    InterlockedExchange64(&a->MpoPresentId[0], (LONG64)presentId);
                    InterlockedExchange(&a->MpoPlaneActive[0], 1);
                }
                if (isDirectFlip) {
                    InterlockedIncrement64(&a->DirectFlipCount);
                }
                return STATUS_SUCCESS;
            }
        }
        if (isTiled) {
            /* Cannot CPU-copy a Macrotiled or UBWC surface to linear UEFI GOP */
            QcdxTraceRecord(a, 0xF1u, 0x5BC00000u | (metaPitch & 0xFFFFu),
                            dataOffset, metaOffset, STATUS_NOT_SUPPORTED);
            return STATUS_INVALID_PARAMETER;
        }
        QcdxDpuRestoreRegisters(a);
        InterlockedIncrement64(&a->GopFallbackCount);
    } else if (p->PrimarySegment == 2u) {
        if (isTiled) return STATUS_INVALID_PARAMETER;
        if (offset >= QCDX_SHARED_ADDRESS) offset -= QCDX_SHARED_ADDRESS;
        if (offset > a->Memory.Shared.Bytes || (ULONGLONG)dataOffset + bytes > a->Memory.Shared.Bytes - offset) {
            QcdxTraceRecord(a, 0xF1u, (p->PrimarySegment << 16) | (pitch & 0xFFFFu),
                            (uint32_t)(offset & 0xFFFFFFFFULL), dataOffset, STATUS_INVALID_PARAMETER);
            return STATUS_INVALID_PARAMETER;
        }
        QcdxDpuRestoreRegisters(a);
        InterlockedIncrement64(&a->GopFallbackCount);
        a->ScanoutSegment = 2u;
        a->ScanoutOffset = offset + dataOffset;
        a->ScanoutBytes = bytes;
        a->ScanoutCpu = NULL;
    } else {
        QcdxTraceRecord(a, 0xF1u, (p->PrimarySegment << 16) | (pitch & 0xFFFFu),
                        (uint32_t)(offset & 0xFFFFFFFFULL), 2u, STATUS_INVALID_PARAMETER);
        return STATUS_INVALID_PARAMETER;
    }
    a->ScanoutPitch = pitch;
    a->ScanoutAddress = (ULONGLONG)p->PrimaryAddress.QuadPart;
    if (hasPresentId) {
        InterlockedExchange64(&a->MpoPresentId[0], (LONG64)presentId);
        InterlockedExchange(&a->MpoPlaneActive[0], 1);
        InterlockedExchange(&a->MpoPlaneActive[1], 0);
    }
    InterlockedExchange(&a->FlipPending, 1);
    QcdxWakeDisplay(a);
    if (isDirectFlip) {
        InterlockedIncrement64(&a->DirectFlipCount);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY SetVidPnSourceAddress(HANDLE adapter, const DXGKARG_SETVIDPNSOURCEADDRESS *p) {
    return SetVidPnSourceAddressEx(adapter, p, FALSE, FALSE, 0ULL);
}

static NTSTATUS APIENTRY OverlayAddress(HANDLE adapter, const DXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY *p) {
    if (!p || p->VidPnSourceId || p->PlaneCount > 1u ||
        (p->PlaneCount && (!p->pPlanes || p->pPlanes[0].LayerIndex))) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!p->PlaneCount || !p->pPlanes[0].Enabled) return STATUS_SUCCESS;
    DXGKARG_SETVIDPNSOURCEADDRESS addr = {0};
    addr.PrimarySegment = p->pPlanes[0].AllocationSegment;
    addr.PrimaryAddress = p->pPlanes[0].AllocationAddress;
    addr.hAllocation = p->pPlanes[0].hAllocation;
    return SetVidPnSourceAddress(adapter, &addr);
}

static NTSTATUS APIENTRY OverlayAddress2(HANDLE adapter, const DXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY2 *p) {
    if (!p || p->VidPnSourceId || p->PlaneCount > 1u ||
        (p->PlaneCount && (!p->pPlanes || p->pPlanes[0].LayerIndex))) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!p->PlaneCount || !p->pPlanes[0].Enabled) return STATUS_SUCCESS;
    DXGKARG_SETVIDPNSOURCEADDRESS addr = {0};
    addr.PrimarySegment = p->pPlanes[0].AllocationSegment;
    addr.PrimaryAddress = p->pPlanes[0].AllocationAddress;
    addr.hAllocation = p->pPlanes[0].hAllocation;
    addr.Flags = p->Flags;
    return SetVidPnSourceAddress(adapter, &addr);
}

static NTSTATUS APIENTRY OverlayAddress3(HANDLE adapter, DXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY3 *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p) return STATUS_INVALID_PARAMETER;
    p->OutputFlags.Value = 0;
    if (p->VidPnSourceId) {
        QcdxTraceRecord(a, 0xF2u, p->VidPnSourceId, p->PlaneCount, 1u, STATUS_INVALID_PARAMETER);
        return STATUS_INVALID_PARAMETER;
    }
    if (p->pPostComposition) {
        const DXGK_MULTIPLANE_OVERLAY_POST_COMPOSITION *pc = p->pPostComposition;
        if (pc->Flags.Value != 0u ||
            (pc->Rotation != 0 && pc->Rotation != D3DDDI_ROTATION_IDENTITY) ||
            pc->SrcRect.left != pc->DstRect.left || pc->SrcRect.top != pc->DstRect.top ||
            pc->SrcRect.right != pc->DstRect.right || pc->SrcRect.bottom != pc->DstRect.bottom) {
            QcdxTraceRecord(a, 0xF2u, pc->Flags.Value, (uint32_t)pc->Rotation, 2u, STATUS_INVALID_PARAMETER);
            return STATUS_INVALID_PARAMETER;
        }
    }

    if (a->EnableLtpoVrr != 0u && p->Duration != 0u) {
        ULONG desiredHz = QcdxVrrDurationToHz(p->Duration);
        if (desiredHz != 0u &&
            (desiredHz != a->RefreshRate || (a->PhysicalRefreshRate != desiredHz && !a->LtpoActive))) {
            if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
                ULONG prevHz = a->RefreshRate;
                if (!NT_SUCCESS(QcdxDisplaySetTargetRate(a, desiredHz))) {
                    a->RefreshRate = prevHz;
                }
            } else {
                a->RefreshRate = desiredHz;
                InterlockedExchange(&a->LtpoWakePending, 1);
                QcdxWakeDisplay(a);
            }
        }
    }

    if (a->EnableDirectFlipMpo < 2u || !QcdxDpuEnabled(a)) {
        if (p->PlaneCount > 1u ||
            (p->PlaneCount && (!p->ppPlanes || !p->ppPlanes[0] || p->ppPlanes[0]->LayerIndex))) {
            return STATUS_INVALID_PARAMETER;
        }
        if (!p->PlaneCount) return STATUS_SUCCESS;
        DXGK_MULTIPLANE_OVERLAY_PLANE3 *plane = p->ppPlanes[0];
        plane->OutputFlags.Value = 0;
        if (!plane->InputFlags.Enabled) return STATUS_SUCCESS;
        if (!plane->ContextCount || !plane->ppContextData || !plane->ppContextData[0]) {
            return STATUS_INVALID_PARAMETER;
        }
        const DXGK_PRIMARYCONTEXTDATA *primary = plane->ppContextData[0];
        DXGKARG_SETVIDPNSOURCEADDRESS addr = {0};
        addr.PrimarySegment = primary->SegmentId;
        addr.PrimaryAddress = primary->SegmentAddress;
        addr.hAllocation = primary->hAllocation;
        addr.Flags.FlipImmediate = plane->InputFlags.FlipImmediate;
        addr.Flags.FlipOnNextVSync = plane->InputFlags.FlipOnNextVSync;
        return SetVidPnSourceAddressEx(adapter, &addr, (a->EnableDirectFlipMpo >= 1u), TRUE, plane->PresentId);
    }

    if (p->PlaneCount > 2u ||
        (p->PlaneCount && (!p->ppPlanes || !p->ppPlanes[0] || p->ppPlanes[0]->LayerIndex))) {
        QcdxTraceRecord(a, 0xF2u, p->PlaneCount,
                        (p->PlaneCount && p->ppPlanes && p->ppPlanes[0]) ? p->ppPlanes[0]->LayerIndex : 0xFFFFu,
                        3u, STATUS_INVALID_PARAMETER);
        return STATUS_INVALID_PARAMETER;
    }
    if (!p->PlaneCount) return STATUS_SUCCESS;

    DXGK_MULTIPLANE_OVERLAY_PLANE3 *plane0 = p->ppPlanes[0];
    plane0->OutputFlags.Value = 0;
    if (!plane0->InputFlags.Enabled) return STATUS_SUCCESS;
    if (!plane0->ContextCount || !plane0->ppContextData || !plane0->ppContextData[0]) {
        return STATUS_INVALID_PARAMETER;
    }
    if (a->EnableHdr10 != 0u && QcdxDpuEnabled(a)) {
        ULONG p0Cs = (ULONG)plane0->PlaneAttributes.ColorSpaceType;
        BOOLEAN flipIsPq = (p0Cs == (ULONG)D3DDDI_COLOR_SPACE_RGB_FULL_G2084_NONE_P2020 ||
                            p0Cs == (ULONG)D3DDDI_COLOR_SPACE_RGB_STUDIO_G2084_NONE_P2020);
        if (plane0->PlaneAttributes.SDRWhiteLevel) {
            a->SdrWhiteLevelNits = (plane0->PlaneAttributes.SDRWhiteLevel * 80u) / 1000u;
        }
        if (p->pHDRMetaData && p->pHDRMetaData->Type == D3DDDI_HDR_METADATA_TYPE_HDR10 &&
            p->pHDRMetaData->Size >= sizeof(D3DDDI_HDR_METADATA_HDR10) &&
            p->pHDRMetaData->pMetaData) {
            const D3DDDI_HDR_METADATA_HDR10 *md = (const D3DDDI_HDR_METADATA_HDR10 *)p->pHDRMetaData->pMetaData;
            a->HdrMetadataValid = TRUE;
            a->HdrMaxMasteringNits = md->MaxMasteringLuminance;
            a->HdrMinMastering10k = md->MinMasteringLuminance;
            a->HdrMaxCllNits = md->MaxContentLightLevel;
            a->HdrMaxFallNits = md->MaxFrameAverageLightLevel;
        } else if (p->pHDRMetaData && p->pHDRMetaData->Type == D3DDDI_HDR_METADATA_TYPE_NONE) {
            a->HdrMetadataValid = FALSE;
        }
        if (p0Cs != a->LastPlane0ColorSpace) {
            a->LastPlane0ColorSpace = p0Cs;
            if (flipIsPq && !a->HdrActive) {
                a->HdrActive = TRUE;
                InterlockedExchange(&a->HdrSyncPending, 1);
                QcdxWakeDisplay(a);
            } else if (!flipIsPq && a->HdrActive &&
                       a->OutputWireColorSpace != (ULONG)D3DDDI_OUTPUT_WIRE_COLOR_SPACE_G2084_P2020) {
                a->HdrActive = FALSE;
                InterlockedExchange(&a->HdrSyncPending, 1);
                QcdxWakeDisplay(a);
            }
        }
    }
    const DXGK_PRIMARYCONTEXTDATA *primary0 = plane0->ppContextData[0];

    if (p->PlaneCount < 2u || !p->ppPlanes[1] || !p->ppPlanes[1]->InputFlags.Enabled) {
        if (p->PlaneCount == 2u && p->ppPlanes[1]) {
            p->ppPlanes[1]->OutputFlags.Value = 0;
            if (p->ppPlanes[1]->LayerIndex != 1u) return STATUS_INVALID_PARAMETER;
        }
        DXGKARG_SETVIDPNSOURCEADDRESS addr = {0};
        addr.PrimarySegment = primary0->SegmentId;
        addr.PrimaryAddress = primary0->SegmentAddress;
        addr.hAllocation = primary0->hAllocation;
        addr.Flags.FlipImmediate = plane0->InputFlags.FlipImmediate;
        addr.Flags.FlipOnNextVSync = plane0->InputFlags.FlipOnNextVSync;
        return SetVidPnSourceAddressEx(adapter, &addr, TRUE, TRUE, plane0->PresentId);
    }

    DXGK_MULTIPLANE_OVERLAY_PLANE3 *plane1 = p->ppPlanes[1];
    plane1->OutputFlags.Value = 0;
    if (plane1->LayerIndex != 1u || !plane1->ContextCount ||
        !plane1->ppContextData || !plane1->ppContextData[0]) {
        return STATUS_INVALID_PARAMETER;
    }
    const DXGK_PRIMARYCONTEXTDATA *ovCtx = plane1->ppContextData[0];
    if (primary0->SegmentId != 1u || ovCtx->SegmentId != 1u || !a->Framebuffer || !a->Memory.Segment.Cpu) {
        return STATUS_INVALID_PARAMETER;
    }

    ULONGLONG segOff0 = (ULONGLONG)primary0->SegmentAddress.QuadPart;
    if (segOff0 >= QCDX_SEGMENT_ADDRESS) segOff0 -= QCDX_SEGMENT_ADDRESS;
    const QCDX_ALLOCATION *alloc0 = primary0->hAllocation;
    ULONG pitch0 = 0u, dataOff0 = 0u, metaOff0 = 0u, metaPitch0 = 0u;
    BOOLEAN tiled0 = FALSE, ubwc0 = FALSE;
    if (!QcdxExtractRgbLayout(a, alloc0, a->DisplayInfo.Width, a->DisplayInfo.Height,
                              &pitch0, &dataOff0, &metaOff0, &metaPitch0, &tiled0, &ubwc0)) {
        return STATUS_INVALID_PARAMETER;
    }
    SIZE_T bytes0 = (SIZE_T)pitch0 * a->DisplayInfo.Height;
    ULONGLONG reqEnd0 = tiled0 ? (alloc0 ? alloc0->AlignedSize : ((ULONGLONG)dataOff0 + bytes0))
                               : ((ULONGLONG)dataOff0 + bytes0);
    if (segOff0 > a->Memory.Segment.Size || reqEnd0 > a->Memory.Segment.Size - segOff0) {
        return STATUS_INVALID_PARAMETER;
    }

    const QCDX_ALLOCATION *alloc1 = ovCtx->hAllocation;
    if (!alloc1) return STATUS_INVALID_PARAMETER;
    BOOLEAN ovYuv = FALSE;
    ULONG ovCanonFmt = 0u;
    if (!QcdxMpoFormatInfo(alloc1->Info.format, TRUE, &ovYuv, &ovCanonFmt)) {
        return STATUS_INVALID_PARAMETER;
    }
    ULONG surfW1 = 0u, surfH1 = 0u, pitch1 = 0u, dataOff1 = 0u;
    ULONG plane1Off = 0u, plane1Pitch = 0u, metaOff1 = 0u, metaPitch1 = 0u;
    BOOLEAN tiled1 = FALSE, ubwc1 = FALSE;
    if (!QcdxExtractOverlayLayout(a, alloc1, ovYuv, ovCanonFmt,
                                  &surfW1, &surfH1, &pitch1, &dataOff1,
                                  &plane1Off, &plane1Pitch, &metaOff1, &metaPitch1,
                                  &tiled1, &ubwc1)) {
        return STATUS_INVALID_PARAMETER;
    }

    ULONGLONG segOff1 = (ULONGLONG)ovCtx->SegmentAddress.QuadPart;
    if (segOff1 >= QCDX_SEGMENT_ADDRESS) segOff1 -= QCDX_SEGMENT_ADDRESS;
    ULONGLONG ovSize = alloc1->AlignedSize ? alloc1->AlignedSize : alloc1->Info.allocationSize;
    if (segOff1 > a->Memory.Segment.Size || ovSize > a->Memory.Segment.Size - segOff1) {
        return STATUS_INVALID_PARAMETER;
    }

    const DXGK_MULTIPLANE_OVERLAY_ATTRIBUTES3 *attr1 = &plane1->PlaneAttributes;
    LONG srcW1 = attr1->SrcRect.right - attr1->SrcRect.left;
    LONG srcH1 = attr1->SrcRect.bottom - attr1->SrcRect.top;
    LONG dstW1 = attr1->DstRect.right - attr1->DstRect.left;
    LONG dstH1 = attr1->DstRect.bottom - attr1->DstRect.top;
    if (attr1->SrcRect.left < 0 || attr1->SrcRect.top < 0 ||
        srcW1 <= 0 || srcH1 <= 0 ||
        attr1->SrcRect.right > (LONG)surfW1 || attr1->SrcRect.bottom > (LONG)surfH1 ||
        attr1->DstRect.left < 0 || attr1->DstRect.top < 0 ||
        dstW1 <= 0 || dstH1 <= 0 ||
        attr1->DstRect.right > (LONG)a->DisplayInfo.Width ||
        attr1->DstRect.bottom > (LONG)a->DisplayInfo.Height) {
        return STATUS_INVALID_PARAMETER;
    }
    if (ovYuv) {
        if ((attr1->SrcRect.left & 1) || (srcW1 & 1) || srcW1 < 2) {
            return STATUS_INVALID_PARAMETER;
        }
        if (ovCanonFmt == 103u && ((attr1->SrcRect.top & 1) || (srcH1 & 1) || srcH1 < 2)) {
            return STATUS_INVALID_PARAMETER;
        }
        LONG leftW = (LONG)(a->DisplayInfo.Width / 2u);
        if (attr1->DstRect.left < leftW && attr1->DstRect.right > leftW) {
            if ((leftW - attr1->DstRect.left) < 2 || (attr1->DstRect.right - leftW) < 2 || srcW1 < 4 ||
                (LONGLONG)(leftW - attr1->DstRect.left) * srcW1 < (LONGLONG)dstW1 * 2LL ||
                (LONGLONG)(attr1->DstRect.right - leftW) * srcW1 < (LONGLONG)dstW1 * 2LL) {
                return STATUS_INVALID_PARAMETER;
            }
        }
    }

    ULONGLONG segPhys0 = a->Memory.Segment.Physical + segOff0;
    ULONGLONG segPhys1 = a->Memory.Segment.Physical + segOff1;

    QCDX_DPU_FLIP flip;
    RtlZeroMemory(&flip, sizeof(flip));
    flip.Physical = segPhys0 + dataOff0;
    flip.MetaPhysical = segPhys0 + metaOff0;
    flip.WddmAddress = (ULONGLONG)primary0->SegmentAddress.QuadPart;
    flip.Pitch = pitch0;
    flip.MetaPitch = metaPitch0;
    flip.Format = alloc0 ? alloc0->Info.format : (ULONG)a->DisplayInfo.ColorFormat;
    flip.TileUbwcFlags = alloc0 ? alloc0->Info.allocFlags : 0u;
    flip.IsTiled = tiled0;
    flip.IsUbwc = ubwc0;
    flip.IsDirectFlip = TRUE;

    flip.HasOverlay = TRUE;
    flip.OverlayPhysical = segPhys1 + dataOff1;
    flip.OverlayPlane1Physical = (plane1Pitch != 0u) ? (segPhys1 + plane1Off) : 0ULL;
    flip.OverlayMetaPhysical = ubwc1 ? (segPhys1 + metaOff1) : 0ULL;
    flip.OverlayPitch = pitch1;
    flip.OverlayPlane1Pitch = plane1Pitch;
    flip.OverlayMetaPitch = metaPitch1;
    flip.OverlayFormat = ovCanonFmt;
    flip.OverlaySrcX = (ULONG)attr1->SrcRect.left;
    flip.OverlaySrcY = (ULONG)attr1->SrcRect.top;
    flip.OverlaySrcWidth = (ULONG)(attr1->SrcRect.right - attr1->SrcRect.left);
    flip.OverlaySrcHeight = (ULONG)(attr1->SrcRect.bottom - attr1->SrcRect.top);
    flip.OverlaySurfaceWidth = surfW1;
    flip.OverlaySurfaceHeight = surfH1;
    flip.OverlayDstX = (ULONG)attr1->DstRect.left;
    flip.OverlayDstY = (ULONG)attr1->DstRect.top;
    flip.OverlayDstWidth = (ULONG)(attr1->DstRect.right - attr1->DstRect.left);
    flip.OverlayDstHeight = (ULONG)(attr1->DstRect.bottom - attr1->DstRect.top);
    flip.OverlayTileUbwcFlags = alloc1->Info.allocFlags;
    flip.OverlayAlphaBlend = (attr1->Blend.Value & 1u) != 0u;
    flip.OverlayIsTiled = tiled1;
    flip.OverlayIsUbwc = ubwc1;
    flip.HasPresentId0 = TRUE;
    flip.PresentId0 = plane0->PresentId;
    flip.HasPresentId1 = TRUE;
    flip.PresentId1 = plane1->PresentId;

    InterlockedExchange64(&a->LastFlipTime, (LONG64)KeQueryInterruptTime());
    if (a->LtpoActive) {
        InterlockedExchange(&a->LtpoWakePending, 1);
        QcdxWakeDisplay(a);
    }

    NTSTATUS status = QcdxDpuQueue(a, &flip);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    a->ScanoutSegment = 1u;
    a->ScanoutOffset = segOff0 + dataOff0;
    a->ScanoutBytes = bytes0;
    a->ScanoutCpu = tiled0 ? NULL : (a->Memory.Segment.Cpu + (SIZE_T)(segOff0 + dataOff0));
    a->ScanoutPitch = pitch0;
    if (!a->ScanoutAddress) {
        a->ScanoutAddress = (ULONGLONG)primary0->SegmentAddress.QuadPart;
    }
    InterlockedIncrement64(&a->DirectFlipCount);
    InterlockedIncrement64(&a->MpoFlipCount);
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY OverlayCaps(HANDLE adapter, DXGKARG_GETMULTIPLANEOVERLAYCAPS *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p || p->VidPnSourceId) return STATUS_INVALID_PARAMETER;
    if (a && a->DisplayActive && a->EnableDirectFlipMpo >= 2u && QcdxDpuEnabled(a)) {
        p->MaxPlanes = 2u;
        p->MaxRGBPlanes = 2u;
        p->MaxYUVPlanes = 1u;
        p->OverlayCaps.Value = 0u;
        p->OverlayCaps.Rotation = 1u;
        p->OverlayCaps.RotationWithoutIndependentFlip = 1u;
        p->OverlayCaps.StretchRGB = 1u;
        p->OverlayCaps.StretchYUV = 1u;
        p->OverlayCaps.BilinearFilter = 1u;
        p->OverlayCaps.Immediate = 1u;
        ULONG maxStretch = 0x41000000u; /* 8.0f */
        ULONG maxShrink = 0x3E800000u;  /* 0.25f */
        RtlCopyMemory(&p->MaxStretchFactor, &maxStretch, sizeof(maxStretch));
        RtlCopyMemory(&p->MaxShrinkFactor, &maxShrink, sizeof(maxShrink));
        return STATUS_SUCCESS;
    }
    p->MaxPlanes = p->MaxRGBPlanes = 1u;
    p->MaxYUVPlanes = 0u;
    p->OverlayCaps.Value = 0x31u; /* Rotation | StretchRGB | StretchYUV */
    ULONG one = 0x3F800000u;
    RtlCopyMemory(&p->MaxStretchFactor, &one, sizeof(one));
    RtlCopyMemory(&p->MaxShrinkFactor, &one, sizeof(one));
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY GetPostCompositionCaps(HANDLE adapter, DXGKARG_GETPOSTCOMPOSITIONCAPS *p) {
    UNREFERENCED_PARAMETER(adapter);
    if (!p || p->VidPnSourceId) return STATUS_INVALID_PARAMETER;
    ULONG one = 0x3F800000u;
    RtlCopyMemory(&p->MaxStretchFactor, &one, sizeof(one));
    RtlCopyMemory(&p->MaxShrinkFactor, &one, sizeof(one));
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY OverlaySupport(HANDLE adapter, DXGKARG_CHECKMULTIPLANEOVERLAYSUPPORT *p) {
    UNREFERENCED_PARAMETER(adapter);
    if (!p) return STATUS_INVALID_PARAMETER;
    p->Supported = FALSE;
    p->ReturnInfo.Value = 0;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY OverlaySupport2(HANDLE adapter, DXGKARG_CHECKMULTIPLANEOVERLAYSUPPORT2 *p) {
    UNREFERENCED_PARAMETER(adapter);
    if (!p) return STATUS_INVALID_PARAMETER;
    p->Supported = FALSE;
    p->ReturnInfo.Value = 0;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY OverlaySupport3(HANDLE adapter, DXGKARG_CHECKMULTIPLANEOVERLAYSUPPORT3 *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p) return STATUS_INVALID_PARAMETER;
    p->Supported = FALSE;
    p->ReturnInfo.Value = 0;
    if (!a->DisplayActive || p->PostCompositionCount) return STATUS_SUCCESS;
    if (!p->PlaneCount) {
        p->Supported = TRUE;
        return STATUS_SUCCESS;
    }
    if (a->EnableDirectFlipMpo < 2u || !QcdxDpuEnabled(a)) {
        if (p->PlaneCount > 1u || !p->ppPlanes || !p->ppPlanes[0]) return STATUS_SUCCESS;
        const DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 *plane = p->ppPlanes[0];
        if (plane->VidPnSourceId || plane->LayerIndex) return STATUS_SUCCESS;
        const QCDX_ALLOCATION *alloc = plane->hAllocation;
        if (alloc) {
            if (alloc->SegmentId != 1u) return STATUS_SUCCESS;
            if (alloc->Info.subresources[0].width != a->DisplayInfo.Width ||
                alloc->Info.subresources[0].height != a->DisplayInfo.Height) {
                return STATUS_SUCCESS;
            }
            BOOLEAN isUbwc = QcdxAllocIsUbwc(alloc);
            BOOLEAN isTiled = QcdxAllocIsTiled(alloc);
            if (isUbwc && !QcdxDpuUbwcActive(a)) return STATUS_SUCCESS;
            if (isTiled && !QcdxDpuEnabled(a)) return STATUS_SUCCESS;
        }
        const DXGK_MULTIPLANE_OVERLAY_ATTRIBUTES3 *attr = &plane->PlaneAttributes;
        if ((attr->Flags.Value & 0x3u) != 0u || (attr->Blend.Value & 0x1u) != 0u) return STATUS_SUCCESS;
        if (attr->Rotation < D3DDDI_ROTATION_IDENTITY || attr->Rotation > D3DDDI_ROTATION_270) return STATUS_SUCCESS;
        LONG w = (LONG)a->DisplayInfo.Width;
        LONG h = (LONG)a->DisplayInfo.Height;
        if (attr->SrcRect.left != 0 || attr->SrcRect.top != 0 ||
            attr->SrcRect.right != w || attr->SrcRect.bottom != h) {
            return STATUS_SUCCESS;
        }
        if (attr->DstRect.left != 0 || attr->DstRect.top != 0 ||
            attr->DstRect.right != w || attr->DstRect.bottom != h) {
            return STATUS_SUCCESS;
        }
        if (attr->ClipRect.left > 0 || attr->ClipRect.top > 0 ||
            attr->ClipRect.right < w || attr->ClipRect.bottom < h) {
            return STATUS_SUCCESS;
        }
        p->Supported = TRUE;
        return STATUS_SUCCESS;
    }

    if (p->PlaneCount > 2u || !p->ppPlanes) return STATUS_SUCCESS;
    LONG dispW = (LONG)a->DisplayInfo.Width;
    LONG dispH = (LONG)a->DisplayInfo.Height;
    LONG leftW = dispW / 2;

    for (UINT idx = 0; idx < p->PlaneCount; idx++) {
        const DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 *plane = p->ppPlanes[idx];
        if (!plane || plane->VidPnSourceId || plane->LayerIndex != idx) return STATUS_SUCCESS;
        const DXGK_MULTIPLANE_OVERLAY_ATTRIBUTES3 *attr = &plane->PlaneAttributes;
        if ((attr->Flags.Value & 0x3u) != 0u) return STATUS_SUCCESS;

        const QCDX_ALLOCATION *alloc = plane->hAllocation;
        if (idx == 0u) {
            if (attr->Blend.Value & 0x1u) return STATUS_SUCCESS;
            if (attr->Rotation < D3DDDI_ROTATION_IDENTITY || attr->Rotation > D3DDDI_ROTATION_270) {
                return STATUS_SUCCESS;
            }
            if (alloc) {
                if (alloc->SegmentId != 1u) return STATUS_SUCCESS;
                if (alloc->Info.subresources[0].width != a->DisplayInfo.Width ||
                    alloc->Info.subresources[0].height != a->DisplayInfo.Height) {
                    return STATUS_SUCCESS;
                }
                BOOLEAN isYuv = FALSE;
                ULONG canonFmt = 0u;
                if (!QcdxMpoFormatInfo(alloc->Info.format, FALSE, &isYuv, &canonFmt)) {
                    return STATUS_SUCCESS;
                }
                ULONG pitch = 0u, dataOff = 0u, metaOff = 0u, metaPitch = 0u;
                BOOLEAN tiled = FALSE, ubwc = FALSE;
                if (!QcdxExtractRgbLayout(a, alloc, a->DisplayInfo.Width, a->DisplayInfo.Height,
                                          &pitch, &dataOff, &metaOff, &metaPitch, &tiled, &ubwc)) {
                    return STATUS_SUCCESS;
                }
            }
            if (attr->SrcRect.left != 0 || attr->SrcRect.top != 0 ||
                attr->SrcRect.right != dispW || attr->SrcRect.bottom != dispH ||
                attr->DstRect.left != 0 || attr->DstRect.top != 0 ||
                attr->DstRect.right != dispW || attr->DstRect.bottom != dispH ||
                attr->ClipRect.left > 0 || attr->ClipRect.top > 0 ||
                attr->ClipRect.right < dispW || attr->ClipRect.bottom < dispH) {
                return STATUS_SUCCESS;
            }
            continue;
        }

        /* Plane 1 (Hardware overlay on ViG2/ViG3): let DWM composite mixed SDR+HDR planes */
        if (a->HdrActive) return STATUS_SUCCESS;
        if (attr->ColorSpaceType == D3DDDI_COLOR_SPACE_RGB_FULL_G2084_NONE_P2020 ||
            attr->ColorSpaceType == D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G2084_LEFT_P2020 ||
            attr->ColorSpaceType == D3DDDI_COLOR_SPACE_RGB_STUDIO_G2084_NONE_P2020 ||
            attr->ColorSpaceType == D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G2084_TOPLEFT_P2020 ||
            attr->ColorSpaceType == D3DDDI_COLOR_SPACE_YCBCR_STUDIO_GHLG_TOPLEFT_P2020 ||
            attr->ColorSpaceType == D3DDDI_COLOR_SPACE_YCBCR_FULL_GHLG_TOPLEFT_P2020) {
            return STATUS_SUCCESS;
        }
        if (p->ppPlanes[0] &&
            p->ppPlanes[0]->PlaneAttributes.ColorSpaceType == D3DDDI_COLOR_SPACE_RGB_FULL_G2084_NONE_P2020) {
            return STATUS_SUCCESS;
        }
        if (attr->Rotation != D3DDDI_ROTATION_IDENTITY) return STATUS_SUCCESS;
        if (attr->Blend.Value & ~1u) return STATUS_SUCCESS;
        if (!alloc || alloc->SegmentId != 1u) return STATUS_SUCCESS;

        BOOLEAN isYuv = FALSE;
        ULONG canonFmt = 0u;
        if (!QcdxMpoFormatInfo(alloc->Info.format, TRUE, &isYuv, &canonFmt)) {
            return STATUS_SUCCESS;
        }

        ULONG surfW = 0u, surfH = 0u, pitch = 0u, dataOff = 0u;
        ULONG plane1Off = 0u, plane1Pitch = 0u, metaOff = 0u, metaPitch = 0u;
        BOOLEAN tiled = FALSE, ubwc = FALSE;
        if (!QcdxExtractOverlayLayout(a, alloc, isYuv, canonFmt,
                                      &surfW, &surfH, &pitch, &dataOff,
                                      &plane1Off, &plane1Pitch, &metaOff, &metaPitch,
                                      &tiled, &ubwc)) {
            return STATUS_SUCCESS;
        }

        LONG srcW = attr->SrcRect.right - attr->SrcRect.left;
        LONG srcH = attr->SrcRect.bottom - attr->SrcRect.top;
        LONG dstW = attr->DstRect.right - attr->DstRect.left;
        LONG dstH = attr->DstRect.bottom - attr->DstRect.top;
        if (attr->SrcRect.left < 0 || attr->SrcRect.top < 0 || srcW <= 0 || srcH <= 0 ||
            attr->SrcRect.right > (LONG)surfW || attr->SrcRect.bottom > (LONG)surfH) {
            return STATUS_SUCCESS;
        }
        if (attr->DstRect.left < 0 || attr->DstRect.top < 0 || dstW <= 0 || dstH <= 0 ||
            attr->DstRect.right > dispW || attr->DstRect.bottom > dispH) {
            return STATUS_SUCCESS;
        }
        if (attr->ClipRect.left > attr->DstRect.left || attr->ClipRect.top > attr->DstRect.top ||
            attr->ClipRect.right < attr->DstRect.right || attr->ClipRect.bottom < attr->DstRect.bottom) {
            return STATUS_SUCCESS;
        }
        if (isYuv) {
            if ((attr->SrcRect.left & 1) || (srcW & 1) || srcW < 2) return STATUS_SUCCESS;
            if (canonFmt == 103u && ((attr->SrcRect.top & 1) || (srcH & 1) || srcH < 2)) {
                return STATUS_SUCCESS;
            }
        }
        if ((LONGLONG)srcW > (LONGLONG)dstW * 4LL || (LONGLONG)dstW > (LONGLONG)srcW * 8LL ||
            (LONGLONG)srcH > (LONGLONG)dstH * 4LL || (LONGLONG)dstH > (LONGLONG)srcH * 8LL) {
            return STATUS_SUCCESS;
        }
        if (attr->DstRect.left < leftW && attr->DstRect.right > leftW) {
            if ((leftW - attr->DstRect.left) < 2 || (attr->DstRect.right - leftW) < 2 || srcW < 4) {
                return STATUS_SUCCESS;
            }
            if (isYuv &&
                ((LONGLONG)(leftW - attr->DstRect.left) * srcW < (LONGLONG)dstW * 2LL ||
                 (LONGLONG)(attr->DstRect.right - leftW) * srcW < (LONGLONG)dstW * 2LL)) {
                return STATUS_SUCCESS;
            }
        }
    }

    p->Supported = TRUE;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY SetVidPnSourceVisibility(HANDLE adapter, const DXGKARG_SETVIDPNSOURCEVISIBILITY *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p || (p->VidPnSourceId && p->VidPnSourceId != D3DDDI_ID_ALL)) return STATUS_INVALID_PARAMETER;
    a->Visible = p->Visible;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY UpdateActiveVidPnPresentPath(HANDLE adapter, const DXGKARG_UPDATEACTIVEVIDPNPRESENTPATH *p) {
    UNREFERENCED_PARAMETER(adapter);
    if (!p || p->VidPnPresentPathInfo.VidPnSourceId || p->VidPnPresentPathInfo.VidPnTargetId) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!QcdxRotationSupported(p->VidPnPresentPathInfo.ContentTransformation.Rotation) ||
        p->VidPnPresentPathInfo.ContentTransformation.Scaling != D3DKMDT_VPPS_IDENTITY) {
        return STATUS_GRAPHICS_VIDPN_MODALITY_NOT_SUPPORTED;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY RecommendMonitorModes(HANDLE adapter, const DXGKARG_RECOMMENDMONITORMODES *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p || p->VideoPresentTargetId) return STATUS_INVALID_PARAMETER;
    const DXGK_MONITORSOURCEMODESET_INTERFACE *i = p->pMonitorSourceModeSetInterface;
    for (ULONG n = 0; n < DADA_RATE_COUNT; n++) {
        D3DKMDT_MONITOR_SOURCE_MODE *m = NULL;
        NTSTATUS status = i->pfnCreateNewModeInfo(p->hMonitorSourceModeSet, &m);
        if (!NT_SUCCESS(status)) return status;
        m->VideoSignalInfo = QcdxDisplaySignalForRate(a, QcdxSupportedRates[n]);
        m->Origin = D3DKMDT_MCO_DRIVER;
        m->Preference = (QcdxSupportedRates[n] == 120u)
                        ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;
        m->ColorBasis = D3DKMDT_CB_SRGB;
        m->ColorCoeffDynamicRanges.FirstChannel = 10;
        m->ColorCoeffDynamicRanges.SecondChannel = 10;
        m->ColorCoeffDynamicRanges.ThirdChannel = 10;
        m->ColorCoeffDynamicRanges.FourthChannel = 0;
        status = i->pfnAddMode(p->hMonitorSourceModeSet, m);
        if (status == STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
            i->pfnReleaseModeInfo(p->hMonitorSourceModeSet, m);
            continue;
        }
        if (!NT_SUCCESS(status)) {
            i->pfnReleaseModeInfo(p->hMonitorSourceModeSet, m);
            return status;
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY QueryVidPnHWCapability(HANDLE adapter, DXGKARG_QUERYVIDPNHWCAPABILITY *p) {
    UNREFERENCED_PARAMETER(adapter);
    if (!p || p->SourceId || p->TargetId) return STATUS_INVALID_PARAMETER;
    RtlZeroMemory(&p->VidPnHWCaps, sizeof(p->VidPnHWCaps));
    p->VidPnHWCaps.DriverRotation = TRUE;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY SetPalette(HANDLE adapter, const DXGKARG_SETPALETTE *p) {
    UNREFERENCED_PARAMETER(adapter);
    UNREFERENCED_PARAMETER(p);
    return STATUS_NOT_SUPPORTED;
}

static NTSTATUS APIENTRY SetPointerPosition(HANDLE adapter, const DXGKARG_SETPOINTERPOSITION *p) {
    UNREFERENCED_PARAMETER(adapter);
    if (!p || p->VidPnSourceId) return STATUS_INVALID_PARAMETER;
    return p->Flags.Visible ? STATUS_NOT_SUPPORTED : STATUS_SUCCESS;
}

static NTSTATUS APIENTRY SetPointerShape(HANDLE adapter, const DXGKARG_SETPOINTERSHAPE *p) {
    UNREFERENCED_PARAMETER(adapter);
    UNREFERENCED_PARAMETER(p);
    return STATUS_NOT_SUPPORTED;
}

static NTSTATUS APIENTRY GetScanLine(HANDLE adapter, DXGKARG_GETSCANLINE *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p || p->VidPnTargetId) return STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_TARGET;
    if (!a->DisplayActive) return STATUS_NOT_SUPPORTED;
    ULONG hz = a->RefreshRate ? a->RefreshRate : 120u;
    ULONGLONG period = 10000000ULL / hz;
    if (!period) period = 83333ULL;
    ULONGLONG activeWindow = (period * 96ULL) / 100ULL;
    if (!activeWindow) activeWindow = period;
    ULONGLONG phase = KeQueryInterruptTime() % period;
    UINT height = a->DisplayInfo.Height ? a->DisplayInfo.Height : 2670u;
    if (phase >= activeWindow) {
        p->InVerticalBlank = TRUE;
        p->ScanLine = 0u;
    } else {
        p->InVerticalBlank = FALSE;
        p->ScanLine = (UINT)((phase * height) / activeWindow);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY StopReleasePostDisplay(PVOID context, D3DDDI_VIDEO_PRESENT_TARGET_ID target,
                                                DXGK_DISPLAY_INFORMATION *display) {
    QCDX_ADAPTER *a = context;
    if (target && target != D3DDDI_ID_UNINITIALIZED) return STATUS_INVALID_PARAMETER;
    if (display && a) *display = a->DisplayInfo;
    return QcdxStopDeviceInternal(a);
}

static NTSTATUS APIENTRY SystemDisplayEnable(PVOID context, D3DDDI_VIDEO_PRESENT_TARGET_ID target,
                                             PDXGKARG_SYSTEM_DISPLAY_ENABLE_FLAGS flags,
                                             UINT *width, UINT *height, D3DDDIFORMAT *format) {
    UNREFERENCED_PARAMETER(flags);
    QCDX_ADAPTER *a = context;
    if (!a || (target && target != D3DDDI_ID_UNINITIALIZED) || !a->Framebuffer) {
        return STATUS_DEVICE_NOT_READY;
    }
    QcdxDpuRestoreRegisters(a);
    *width = a->DisplayInfo.Width;
    *height = a->DisplayInfo.Height;
    *format = a->DisplayInfo.ColorFormat;
    return STATUS_SUCCESS;
}

static VOID APIENTRY SystemDisplayWrite(PVOID context, PVOID source, UINT width, UINT height,
                                        UINT stride, UINT x, UINT y) {
    QCDX_ADAPTER *a = context;
    if (!a || !a->Framebuffer || !source || x >= a->DisplayInfo.Width || y >= a->DisplayInfo.Height ||
        width > stride / 4u) {
        return;
    }
    width = min(width, a->DisplayInfo.Width - x);
    height = min(height, a->DisplayInfo.Height - y);
    for (UINT row = 0; row < height; row++) {
        RtlCopyMemory(a->Framebuffer + (SIZE_T)(row + y) * a->DisplayInfo.Pitch + (SIZE_T)x * 4u,
                      (PUCHAR)source + (SIZE_T)row * stride, (SIZE_T)width * 4u);
    }
    KeMemoryBarrier();
}

static NTSTATUS ResolvePresentSurface(QCDX_ADAPTER *a, const DXGK_ALLOCATIONLIST *info, const RECT *rect,
                                      PVOID *mapOut, ULONG *pitchOut, ULONG *bppOut,
                                      ULONGLONG *sharedAddrOut, SIZE_T *bytesOut, BOOLEAN *sharedMapOut) {
    QCDX_ALLOCATION *alloc = info->hDeviceSpecificAllocation;
    if (!alloc || rect->left < 0 || rect->top < 0 || rect->right <= rect->left || rect->bottom <= rect->top) {
        return STATUS_INVALID_PARAMETER;
    }
    if (QcdxAllocIsTiled(alloc)) {
        return STATUS_NOT_SUPPORTED;
    }
    ULONG bpp = alloc->Info.bpp ? alloc->Info.bpp : 4u;
    ULONG w = alloc->Info.subresources[0].width;
    ULONG h = alloc->Info.subresources[0].height;
    ULONG minPitch = w * bpp;
    ULONG pitch = alloc->Info.subresources[0].depth;
    if (pitch < minPitch || pitch > minPitch * 4u) {
        pitch = alloc->Info.subresources[0].pitchBytes;
    }
    if (pitch < minPitch || pitch > minPitch * 4u) {
        pitch = (minPitch + 255u) & ~255u;
    }
    SIZE_T size = (SIZE_T)alloc->AlignedSize;
    if (!w || !h || (ULONG)rect->right > w || (ULONG)rect->bottom > h ||
        pitch < w * bpp || (SIZE_T)pitch * h > size) {
        return STATUS_INVALID_PARAMETER;
    }
    ULONGLONG offset = (ULONGLONG)info->PhysicalAddress.QuadPart;
    *pitchOut = pitch;
    *bppOut = bpp;
    *bytesOut = size;
    *sharedMapOut = FALSE;
    *sharedAddrOut = 0;
    if (info->SegmentId == 1u) {
        if (offset >= QCDX_SEGMENT_ADDRESS) offset -= QCDX_SEGMENT_ADDRESS;
        if (offset > a->Memory.Segment.Size || size > a->Memory.Segment.Size - offset) return STATUS_INVALID_PARAMETER;
        *mapOut = a->Memory.Segment.Cpu + (SIZE_T)offset;
        return STATUS_SUCCESS;
    }
    if (info->SegmentId == 2u) {
        *mapOut = NULL;
        *sharedAddrOut = offset;
        *sharedMapOut = TRUE;
        return STATUS_SUCCESS;
    }
    return STATUS_INVALID_PARAMETER;
}

NTSTATUS APIENTRY QcdxPresent(HANDLE context, DXGKARG_PRESENT *p) {
    QCDX_CONTEXT *c = context;
    if (!c || !c->Adapter || !p) return STATUS_INVALID_PARAMETER;
    QCDX_ADAPTER *a = c->Adapter;

    if (p->Flags.Flip) {
        p->pDmaBuffer = NULL;
        return STATUS_SUCCESS;
    }
    if (!p->Flags.Blt || !p->pAllocationList ||
        (p->SubRectCnt && (!p->pDstSubRects || p->MultipassOffset >= p->SubRectCnt)) ||
        (!p->SubRectCnt && p->MultipassOffset) ||
        (p->SrcRect.right - p->SrcRect.left) != (p->DstRect.right - p->DstRect.left) ||
        (p->SrcRect.bottom - p->SrcRect.top) != (p->DstRect.bottom - p->DstRect.top)) {
        return STATUS_NOT_SUPPORTED;
    }
    if (p->DmaSize < sizeof(ULONG) || p->DmaBufferPrivateDataSize < sizeof(QCDX_DMA)) {
        return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
    }

    QCDX_DMA *dma = p->pDmaBufferPrivateData;
    RtlZeroMemory(dma, sizeof(*dma));
    ULONG start = p->MultipassOffset;
    dma->PresentCount = p->SubRectCnt
                        ? min(p->SubRectCnt - start, (ULONG)RTL_NUMBER_OF(dma->PresentRects))
                        : 1u;
    for (ULONG i = 0; i < dma->PresentCount; i++) {
        RECT r = p->SubRectCnt ? p->pDstSubRects[start + i] : p->DstRect;
        if (r.left < p->DstRect.left || r.top < p->DstRect.top ||
            r.right > p->DstRect.right || r.bottom > p->DstRect.bottom ||
            r.right <= r.left || r.bottom <= r.top) {
            return STATUS_INVALID_PARAMETER;
        }
        r.left -= p->DstRect.left;
        r.right -= p->DstRect.left;
        r.top -= p->DstRect.top;
        r.bottom -= p->DstRect.top;
        dma->PresentRects[i] = r;
    }

    ULONG srcBpp = 4u, dstBpp = 4u;
    NTSTATUS status = ResolvePresentSurface(a, p->pAllocationList + DXGK_PRESENT_SOURCE_INDEX, &p->SrcRect,
                                            &dma->Source, &dma->SrcPitch, &srcBpp,
                                            &dma->SrcShared, &dma->SrcBytes, &dma->SrcSharedMap);
    if (!NT_SUCCESS(status)) return status;
    status = ResolvePresentSurface(a, p->pAllocationList + DXGK_PRESENT_DESTINATION_INDEX, &p->DstRect,
                                   &dma->Destination, &dma->DstPitch, &dstBpp,
                                   &dma->DstShared, &dma->DstBytes, &dma->DstSharedMap);
    if (!NT_SUCCESS(status)) return status;
    if (srcBpp != dstBpp) return STATUS_NOT_SUPPORTED;

    dma->Operation = QcdxDmaPresent;
    dma->KernelMagic = QCDX_KERNEL_DMA_MAGIC;
    dma->Bytes = srcBpp;
    dma->PresentWidth = (ULONG)(p->SrcRect.right - p->SrcRect.left);
    dma->PresentHeight = (ULONG)(p->SrcRect.bottom - p->SrcRect.top);
    dma->SrcOffset = (ULONG)((SIZE_T)p->SrcRect.top * dma->SrcPitch + (SIZE_T)p->SrcRect.left * srcBpp);
    dma->DstOffset = (ULONG)((SIZE_T)p->DstRect.top * dma->DstPitch + (SIZE_T)p->DstRect.left * dstBpp);

    *(PULONG)p->pDmaBuffer = 0;
    p->pDmaBuffer = (PUCHAR)p->pDmaBuffer + sizeof(ULONG);
    p->pDmaBufferPrivateData = (PUCHAR)p->pDmaBufferPrivateData + sizeof(*dma);
    if (p->SubRectCnt && start + dma->PresentCount < p->SubRectCnt) {
        p->MultipassOffset = start + dma->PresentCount;
        return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
    }
    p->MultipassOffset = 0;
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxPresentToHwQueue(HANDLE hHwQueue, DXGKARG_PRESENT *p) {
    QCDX_HWQUEUE *q = hHwQueue;
    if (!q || !q->Context || !p) return STATUS_INVALID_PARAMETER;
    return QcdxPresent(q->Context, p);
}

NTSTATUS QcdxExecutePresent(QCDX_ADAPTER *a, QCDX_DMA *dma) {
    NTSTATUS status = STATUS_SUCCESS;
    if (dma->SrcSharedMap) {
        status = QcdxMapSharedCpu(a, dma->SrcShared, dma->SrcBytes, &dma->Source, &dma->SourceMdl);
    }
    if (NT_SUCCESS(status) && dma->DstSharedMap) {
        status = QcdxMapSharedCpu(a, dma->DstShared, dma->DstBytes, &dma->Destination, &dma->DestinationMdl);
    }
    if (!NT_SUCCESS(status)) {
        QcdxReleaseMappings(dma);
        return status;
    }

    ULONG bpp = dma->Bytes ? dma->Bytes : 4u;
    for (ULONG i = 0; i < dma->PresentCount; i++) {
        const RECT *r = &dma->PresentRects[i];
        SIZE_T rowBytes = (SIZE_T)(r->right - r->left) * bpp;
        PUCHAR src = (PUCHAR)dma->Source + dma->SrcOffset + (SIZE_T)r->top * dma->SrcPitch + (SIZE_T)r->left * bpp;
        PUCHAR dst = (PUCHAR)dma->Destination + dma->DstOffset + (SIZE_T)r->top * dma->DstPitch + (SIZE_T)r->left * bpp;
        for (LONG y = r->top; y < r->bottom; y++, src += dma->SrcPitch, dst += dma->DstPitch) {
            RtlMoveMemory(dst, src, rowBytes);
        }
    }
    KeMemoryBarrier();

    if (a->DisplayActive && a->Framebuffer && !QcdxDpuEnabled(a) && !dma->DstSharedMap &&
        dma->Destination == a->ScanoutCpu && bpp == 4u) {
        InterlockedExchange(&a->FlipPending, 1);
        QcdxWakeDisplay(a);
    }
    QcdxReleaseMappings(dma);
    return STATUS_SUCCESS;
}

VOID QcdxDisplayRegisterDdi(DRIVER_INITIALIZATION_DATA *d) {
    C_ASSERT(FIELD_OFFSET(DRIVER_INITIALIZATION_DATA, DxgkDdiSetTimingsFromVidPn) == 0x3B8);
    d->DxgkDdiUpdateMonitorLinkInfo = QcdxUpdateMonitorLinkInfo;
    d->DxgkDdiSetTargetAdjustedColorimetry2 = SetTargetAdjustedColorimetry2;
    d->DxgkDdiSetTargetGamma = SetTargetGamma;
    d->DxgkDdiSetTimingsFromVidPn = SetTimingsFromVidPn;
    d->DxgkDdiControlInterrupt2 = ControlInterrupt2;
    d->DxgkDdiControlInterrupt3 = ControlInterrupt3;
    d->DxgkDdiSetPalette = SetPalette;
    d->DxgkDdiSetPointerPosition = SetPointerPosition;
    d->DxgkDdiSetPointerShape = SetPointerShape;
    d->DxgkDdiGetScanLine = GetScanLine;
    d->DxgkDdiIsSupportedVidPn = IsSupportedVidPn;
    d->DxgkDdiRecommendFunctionalVidPn = RecommendFunctionalVidPn;
    d->DxgkDdiEnumVidPnCofuncModality = EnumVidPnCofuncModality;
    d->DxgkDdiCommitVidPn = CommitVidPn;
    d->DxgkDdiSetVidPnSourceAddress = SetVidPnSourceAddress;
    d->DxgkDdiSetVidPnSourceAddressWithMultiPlaneOverlay = OverlayAddress;
    d->DxgkDdiSetVidPnSourceAddressWithMultiPlaneOverlay2 = OverlayAddress2;
    d->DxgkDdiSetVidPnSourceAddressWithMultiPlaneOverlay3 = OverlayAddress3;
    d->DxgkDdiGetMultiPlaneOverlayCaps = OverlayCaps;
    d->DxgkDdiGetPostCompositionCaps = GetPostCompositionCaps;
    d->DxgkDdiCheckMultiPlaneOverlaySupport = OverlaySupport;
    d->DxgkDdiCheckMultiPlaneOverlaySupport2 = OverlaySupport2;
    d->DxgkDdiCheckMultiPlaneOverlaySupport3 = OverlaySupport3;
    d->DxgkDdiSetVidPnSourceVisibility = SetVidPnSourceVisibility;
    d->DxgkDdiUpdateActiveVidPnPresentPath = UpdateActiveVidPnPresentPath;
    d->DxgkDdiRecommendMonitorModes = RecommendMonitorModes;
    d->DxgkDdiQueryVidPnHWCapability = QueryVidPnHWCapability;
    d->DxgkDdiStopDeviceAndReleasePostDisplayOwnership = StopReleasePostDisplay;
    d->DxgkDdiSystemDisplayEnable = SystemDisplayEnable;
    d->DxgkDdiSystemDisplayWrite = SystemDisplayWrite;
}

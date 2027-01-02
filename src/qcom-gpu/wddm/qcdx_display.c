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

static ULONG QcdxNormalizeRotation(D3DKMDT_VIDPN_PRESENT_PATH_ROTATION r) {
    ULONG v = (ULONG)r;
    if (v >= 1u && v <= 16u) {
        ULONG content = (v - 1u) & 3u;
        ULONG offset = (v - 1u) >> 2;
        return ((content + offset) & 3u) + 1u;
    }
    return 0u;
}

static BOOLEAN QcdxRotationSupported(D3DKMDT_VIDPN_PRESENT_PATH_ROTATION r) {
    return QcdxNormalizeRotation(r) != 0u;
}

static BOOLEAN QcdxScalingSupported(D3DKMDT_VIDPN_PRESENT_PATH_SCALING s) {
    ULONG v = (ULONG)s;
    return v <= 5u ||
           s == D3DKMDT_VPPS_UNPINNED ||
           s == D3DKMDT_VPPS_NOTSPECIFIED;
}

static BOOLEAN QcdxDisplayFormatSupported(const QCDX_ADAPTER *a, D3DDDIFORMAT fmt) {
    if (fmt == D3DDDIFMT_A16B16G16R16F) {
        return (a && a->EnableHdr10 != 0u && a->EnableHdrFp16 != 0u) ? TRUE : FALSE;
    }
    return fmt == D3DDDIFMT_X8R8G8B8 ||
           fmt == D3DDDIFMT_A8R8G8B8 ||
           fmt == D3DDDIFMT_A8B8G8R8 ||
           fmt == D3DDDIFMT_X8B8G8R8 ||
           fmt == D3DDDIFMT_A2B10G10R10;
}

static NTSTATUS QcdxDisplayLayout(const DXGK_DISPLAY_INFORMATION *d, SIZE_T *bytes) {
    if (!d || !d->Width || !d->Height || d->Width > 16384u || d->Height > 16384u ||
        d->Pitch < d->Width * 4u || !d->PhysicAddress.QuadPart ||
        !QcdxDisplayFormatSupported(NULL, d->ColorFormat) ||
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

typedef struct {
    ULONG Width;
    ULONG Height;
    ULONG RefreshHz;
} QCDX_VIRT_MODE;

static const QCDX_VIRT_MODE QcdxVirtModes[] = {
    { 1920u, 1080u, 120u },
    { 1920u, 1080u,  60u },
    { 2560u, 1440u, 120u },
    { 2560u, 1440u,  60u },
    { 2560u, 1600u, 120u },
    { 2560u, 1600u,  60u },
    { 2670u, 1200u, 120u },
    { 2670u, 1200u,  60u },
    { 3840u, 2160u, 120u },
    { 3840u, 2160u,  60u },
    { 1280u,  720u, 120u },
    { 1280u,  720u,  60u },
};

static BOOLEAN QcdxVirtHasCustomMode(const QCDX_ADAPTER *a) {
    return (a && a->VirtDisplay.CustomWidth >= 640u && a->VirtDisplay.CustomWidth <= 4096u &&
            a->VirtDisplay.CustomHeight >= 480u && a->VirtDisplay.CustomHeight <= 2160u &&
            a->VirtDisplay.CustomHz >= 30u && a->VirtDisplay.CustomHz <= 144u) ? TRUE : FALSE;
}

static D3DKMDT_VIDEO_SIGNAL_INFO QcdxVirtSignalForMode(ULONG w, ULONG h, ULONG hz) {
    D3DKMDT_VIDEO_SIGNAL_INFO s;
    RtlZeroMemory(&s, sizeof(s));
    ULONG totalW = w + 160u;
    ULONG totalH = h + 64u;
    s.VideoStandard = D3DKMDT_VSS_OTHER;
    s.TotalSize.cx = totalW;
    s.TotalSize.cy = totalH;
    s.ActiveSize.cx = w;
    s.ActiveSize.cy = h;
    s.VSyncFreq.Numerator = hz;
    s.VSyncFreq.Denominator = 1u;
    s.HSyncFreq.Numerator = totalH * hz;
    s.HSyncFreq.Denominator = 1u;
    s.PixelRate = (ULONGLONG)totalW * (ULONGLONG)totalH * (ULONGLONG)hz;
    s.AdditionalSignalInfo.ScanLineOrdering = D3DDDI_VSSLO_PROGRESSIVE;
    s.AdditionalSignalInfo.VSyncFreqDivider = 0u;
    return s;
}

static D3DKMDT_VIDEO_SIGNAL_INFO QcdxPhysDpSignalForTiming(const QCDX_DPU_DP_TIMING *t) {
    D3DKMDT_VIDEO_SIGNAL_INFO s;
    RtlZeroMemory(&s, sizeof(s));
    ULONG totalW = t->HActive + t->HBlank;
    ULONG totalH = t->VActive + t->VBlank;
    ULONG hz = t->RefreshHz ? t->RefreshHz : 60u;
    s.VideoStandard = D3DKMDT_VSS_OTHER;
    s.TotalSize.cx = totalW;
    s.TotalSize.cy = totalH;
    s.ActiveSize.cx = t->HActive;
    s.ActiveSize.cy = t->VActive;
    s.VSyncFreq.Numerator = hz;
    s.VSyncFreq.Denominator = 1u;
    s.HSyncFreq.Numerator = totalH * hz;
    s.HSyncFreq.Denominator = 1u;
    s.PixelRate = t->PixelClockKhz ? ((ULONGLONG)t->PixelClockKhz * 1000ULL)
                                   : ((ULONGLONG)totalW * (ULONGLONG)totalH * (ULONGLONG)hz);
    s.AdditionalSignalInfo.ScanLineOrdering = D3DDDI_VSSLO_PROGRESSIVE;
    s.AdditionalSignalInfo.VSyncFreqDivider = 0u;
    return s;
}

/* Kernel-mode client for \Device\DadaPower DADA_POWER_DP_VIDEO_IOCTL (0x80022018) */
#define QCDX_DADA_POWER_ABI_VERSION      4u
#define QCDX_DADA_POWER_DP_VIDEO_IOCTL   0x80022018u
#define QCDX_DP_VID_OP_PROBE_EDID        0u
#define QCDX_DP_VID_OP_ENABLE_VIDEO      1u
#define QCDX_DP_VID_OP_DISABLE           2u
#define QCDX_DP_VID_OP_STATUS            3u

typedef struct {
    ULONG Version;
    ULONG Op;
    ULONG ReverseCc2;
    ULONG Lanes;
    ULONG Width;
    ULONG Height;
    ULONG RefreshHz;
    ULONG PixelClockKhz;
    ULONG HBlank;
    ULONG HSyncOffset;
    ULONG HSyncWidth;
    ULONG VBlank;
    ULONG VSyncOffset;
    ULONG VSyncWidth;
    ULONG HSyncPositive;
    ULONG VSyncPositive;
} QCDX_DADA_DP_VIDEO_REQ;

typedef struct {
    ULONG Size;
    ULONG Version;
    ULONG Op;
    ULONG Ok;
    ULONG Connected;
    ULONG VideoActive;
    ULONG CcOrient;
    ULONG LinkRateMbps;
    ULONG ActiveLanes;
    ULONG LtCrDone;
    ULONG LtEqDone;
    ULONG MainlinkReady;
    ULONG IntrStatus2;
    ULONG EdidValid;
    ULONG EdidLen;
    ULONG HActive;
    ULONG VActive;
    ULONG HBlank;
    ULONG HSyncOffset;
    ULONG HSyncWidth;
    ULONG VBlank;
    ULONG VSyncOffset;
    ULONG VSyncWidth;
    ULONG HSyncPositive;
    ULONG VSyncPositive;
    ULONG PixelClockKhz;
    ULONG RefreshHz;
    UCHAR Edid[256];
} QCDX_DADA_DP_VIDEO_REP;

static NTSTATUS QcdxCallDadaPowerDpVideo(const QCDX_DADA_DP_VIDEO_REQ *req,
                                         QCDX_DADA_DP_VIDEO_REP *rep) {
    if (!req || !rep || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return STATUS_INVALID_DEVICE_STATE;
    }
    RtlZeroMemory(rep, sizeof(*rep));
    DECLARE_CONST_UNICODE_STRING(devName, L"\\Device\\DadaPower");
    PFILE_OBJECT fileObj = NULL;
    PDEVICE_OBJECT devObj = NULL;
    NTSTATUS st = IoGetDeviceObjectPointer((PUNICODE_STRING)&devName,
                                           FILE_READ_DATA | FILE_WRITE_DATA,
                                           &fileObj,
                                           &devObj);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    QCDX_DADA_DP_VIDEO_REQ reqCopy = *req;
    reqCopy.Version = QCDX_DADA_POWER_ABI_VERSION;

    KEVENT evt;
    IO_STATUS_BLOCK iosb;
    KeInitializeEvent(&evt, NotificationEvent, FALSE);
    RtlZeroMemory(&iosb, sizeof(iosb));
    PIRP irp = IoBuildDeviceIoControlRequest(QCDX_DADA_POWER_DP_VIDEO_IOCTL,
                                             devObj,
                                             &reqCopy,
                                             sizeof(reqCopy),
                                             rep,
                                             sizeof(*rep),
                                             FALSE,
                                             &evt,
                                             &iosb);
    if (!irp) {
        ObDereferenceObject(fileObj);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    IoGetNextIrpStackLocation(irp)->FileObject = fileObj;
    st = IoCallDriver(devObj, irp);
    if (st == STATUS_PENDING) {
        KeWaitForSingleObject(&evt, Executive, KernelMode, FALSE, NULL);
        st = iosb.Status;
    }
    ObDereferenceObject(fileObj);
    return st;
}

static BOOLEAN QcdxPhysDpProbeAndConnect(QCDX_ADAPTER *a, BOOLEAN indicateHpd) {
    if (!a || !a->DisplayActive || a->NumChildren < 2u || a->Stopping ||
        KeGetCurrentIrql() != PASSIVE_LEVEL) {
        return FALSE;
    }
    QCDX_DADA_DP_VIDEO_REQ req;
    QCDX_DADA_DP_VIDEO_REP rep;
    RtlZeroMemory(&req, sizeof(req));
    req.Op = QCDX_DP_VID_OP_PROBE_EDID;
    NTSTATUS st = QcdxCallDadaPowerDpVideo(&req, &rep);
    QcdxTraceRecord(a, 0xDEu, 1u,
                    ((rep.Ok & 1u) << 31) | ((rep.Connected & 1u) << 30) |
                    ((rep.EdidValid & 1u) << 29) | ((rep.EdidLen & 0x1FFu) << 16) |
                    (rep.HActive & 0xFFFFu),
                    ((rep.VActive & 0xFFFFu) << 16) | (rep.RefreshHz & 0xFFFFu),
                    st);
    if (!NT_SUCCESS(st) || !rep.Ok || !rep.Connected) {
        return FALSE;
    }

    if (rep.EdidValid && rep.EdidLen >= 128u && rep.EdidLen <= sizeof(a->VirtDisplay.PhysEdid)) {
        RtlCopyMemory(a->VirtDisplay.PhysEdid, rep.Edid, rep.EdidLen);
        a->VirtDisplay.PhysEdidLen = rep.EdidLen;
        a->VirtDisplay.PhysEdidValid = TRUE;
        ULONG capRate = rep.LinkRateMbps ? rep.LinkRateMbps : 5400u;
        ULONG capLanes = (rep.ActiveLanes >= 1u && rep.ActiveLanes <= 4u) ? rep.ActiveLanes : 2u;
        ULONG maxPclkKhz = QcdxEdidMaxPclkKhzForLink(capRate, capLanes);
        a->VirtDisplay.PhysModeCount = QcdxEdidExtractModes(
            a->VirtDisplay.PhysEdid,
            a->VirtDisplay.PhysEdidLen,
            maxPclkKhz,
            a->VirtDisplay.PhysModes,
            QCDX_MAX_PHYS_DP_MODES);
        if (a->VirtDisplay.PhysModeCount > 0u) {
            a->VirtDisplay.PhysTiming = a->VirtDisplay.PhysModes[0];
        } else if (rep.HActive >= 640u && rep.VActive >= 480u && rep.HBlank > 0u && rep.VBlank > 0u) {
            a->VirtDisplay.PhysTiming.HActive       = rep.HActive;
            a->VirtDisplay.PhysTiming.VActive       = rep.VActive;
            a->VirtDisplay.PhysTiming.HBlank        = rep.HBlank;
            a->VirtDisplay.PhysTiming.HSyncOffset   = rep.HSyncOffset;
            a->VirtDisplay.PhysTiming.HSyncWidth    = rep.HSyncWidth;
            a->VirtDisplay.PhysTiming.VBlank        = rep.VBlank;
            a->VirtDisplay.PhysTiming.VSyncOffset   = rep.VSyncOffset;
            a->VirtDisplay.PhysTiming.VSyncWidth    = rep.VSyncWidth;
            a->VirtDisplay.PhysTiming.HSyncPositive = rep.HSyncPositive;
            a->VirtDisplay.PhysTiming.VSyncPositive = rep.VSyncPositive;
            a->VirtDisplay.PhysTiming.PixelClockKhz = rep.PixelClockKhz;
            a->VirtDisplay.PhysTiming.RefreshHz     = rep.RefreshHz ? rep.RefreshHz : 60u;
            a->VirtDisplay.PhysModes[0] = a->VirtDisplay.PhysTiming;
            a->VirtDisplay.PhysModeCount = 1u;
        } else {
            QcdxEdidSynthCvtRb(1920u, 1080u, 60u, &a->VirtDisplay.PhysTiming);
            a->VirtDisplay.PhysModes[0] = a->VirtDisplay.PhysTiming;
            a->VirtDisplay.PhysModeCount = 1u;
        }
    } else {
        /* Valid DPCD sink without EDID: fall back to safe CTA-861 1920x1080@60Hz + 1280x720@60Hz */
        a->VirtDisplay.PhysEdidValid = FALSE;
        a->VirtDisplay.PhysEdidLen = 0u;
        QcdxEdidSynthCvtRb(1920u, 1080u, 60u, &a->VirtDisplay.PhysModes[0]);
        QcdxEdidSynthCvtRb(1280u, 720u, 60u, &a->VirtDisplay.PhysModes[1]);
        a->VirtDisplay.PhysModeCount = 2u;
        a->VirtDisplay.PhysTiming = a->VirtDisplay.PhysModes[0];
    }

    a->VirtDisplay.PhysLinkRateMbps = rep.LinkRateMbps;
    a->VirtDisplay.PhysActiveLanes  = rep.ActiveLanes;
    a->VirtDisplay.PhysCcOrient     = rep.CcOrient;
    a->VirtDisplay.LastSeenCcOrient = rep.CcOrient;
    a->VirtDisplay.PhysDpMode       = TRUE;
    a->VirtDisplay.Width            = a->VirtDisplay.PhysTiming.HActive;
    a->VirtDisplay.Height           = a->VirtDisplay.PhysTiming.VActive;
    a->VirtDisplay.RefreshRate      = a->VirtDisplay.PhysTiming.RefreshHz;

    if (indicateHpd && a->Dxgk.DxgkCbIndicateChildStatus) {
        if (a->VirtDisplay.Connected) {
            DXGK_CHILD_STATUS offSt;
            RtlZeroMemory(&offSt, sizeof(offSt));
            offSt.Type = StatusConnection;
            offSt.ChildUid = 1u;
            offSt.HotPlug.Connected = FALSE;
            a->VirtDisplay.Connected = FALSE;
            (VOID)a->Dxgk.DxgkCbIndicateChildStatus(a->Dxgk.DeviceHandle, &offSt);
        }
        a->VirtDisplay.Connected = TRUE;
        DXGK_CHILD_STATUS onSt;
        RtlZeroMemory(&onSt, sizeof(onSt));
        onSt.Type = StatusConnection;
        onSt.ChildUid = 1u;
        onSt.HotPlug.Connected = TRUE;
        (VOID)a->Dxgk.DxgkCbIndicateChildStatus(a->Dxgk.DeviceHandle, &onSt);
    } else {
        a->VirtDisplay.Connected = TRUE;
    }
    return TRUE;
}

static BOOLEAN QcdxPanelUngateMdssLocked(QCDX_ADAPTER *a, BOOLEAN deferDpuRestore);

static NTSTATUS QcdxPhysDpEnableStream(QCDX_ADAPTER *a, ULONG w, ULONG h, ULONG hz) {
    if (!a || KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_DEVICE_STATE;
    if (InterlockedCompareExchange(&a->MdssClocksGated, 0, 0) != 0) {
        KeWaitForSingleObject(&a->DisplayPowerLock, Executive, KernelMode, FALSE, NULL);
        BOOLEAN ungated = QcdxPanelUngateMdssLocked(a, FALSE);
        KeReleaseMutex(&a->DisplayPowerLock, FALSE);
        if (!ungated) return STATUS_DEVICE_NOT_READY;
    }
    QCDX_DPU_DP_TIMING t;
    BOOLEAN foundExact = FALSE;
    for (ULONG mi = 0u; mi < a->VirtDisplay.PhysModeCount && mi < QCDX_MAX_PHYS_DP_MODES; mi++) {
        const QCDX_DPU_DP_TIMING *m = &a->VirtDisplay.PhysModes[mi];
        if (m->HActive == w && m->VActive == h &&
            (hz == 0u || (hz + 2u >= m->RefreshHz && m->RefreshHz + 2u >= hz))) {
            t = *m;
            foundExact = TRUE;
            break;
        }
    }
    if (!foundExact) {
        QcdxEdidSynthCvtRb(w, h, hz ? hz : 60u, &t);
    }

    /* Stop any existing DPU INTF_0 scanout before retraining DP link */
    if (QcdxDpuDpActive(a)) {
        QcdxDpuDpStop(a);
    }

    QCDX_DADA_DP_VIDEO_REQ req;
    QCDX_DADA_DP_VIDEO_REP rep;
    RtlZeroMemory(&req, sizeof(req));
    req.Op            = QCDX_DP_VID_OP_ENABLE_VIDEO;
    req.Width         = t.HActive;
    req.Height        = t.VActive;
    req.RefreshHz     = t.RefreshHz;
    req.PixelClockKhz = t.PixelClockKhz;
    req.HBlank        = t.HBlank;
    req.HSyncOffset   = t.HSyncOffset;
    req.HSyncWidth    = t.HSyncWidth;
    req.VBlank        = t.VBlank;
    req.VSyncOffset   = t.VSyncOffset;
    req.VSyncWidth    = t.VSyncWidth;
    req.HSyncPositive = t.HSyncPositive;
    req.VSyncPositive = t.VSyncPositive;

    NTSTATUS st = QcdxCallDadaPowerDpVideo(&req, &rep);
    QcdxTraceRecord(a, 0xDEu, 2u,
                    ((rep.Ok & 1u) << 31) | ((rep.VideoActive & 1u) << 30) |
                    ((rep.LtCrDone & 1u) << 29) | ((rep.LtEqDone & 1u) << 28) |
                    ((rep.ActiveLanes & 0xFu) << 16) | (rep.LinkRateMbps & 0xFFFFu),
                    rep.MainlinkReady,
                    st);
    if (!NT_SUCCESS(st) || !rep.Ok || !rep.VideoActive) {
        a->VirtDisplay.PhysDpActive = FALSE;
        return NT_SUCCESS(st) ? STATUS_DEVICE_NOT_READY : st;
    }

    a->VirtDisplay.PhysLinkRateMbps = rep.LinkRateMbps;
    a->VirtDisplay.PhysActiveLanes  = rep.ActiveLanes;
    a->VirtDisplay.PhysCcOrient     = rep.CcOrient;
    a->VirtDisplay.PhysMlReady      = rep.MainlinkReady;
    a->VirtDisplay.PhysIntr2        = rep.IntrStatus2;

    NTSTATUS dpuSt = QcdxDpuDpStart(a, &t);
    if (!NT_SUCCESS(dpuSt)) {
        QCDX_DADA_DP_VIDEO_REQ disReq;
        QCDX_DADA_DP_VIDEO_REP disRep;
        RtlZeroMemory(&disReq, sizeof(disReq));
        disReq.Op = QCDX_DP_VID_OP_DISABLE;
        (VOID)QcdxCallDadaPowerDpVideo(&disReq, &disRep);
        a->VirtDisplay.PhysDpActive = FALSE;
        return dpuSt;
    }

    a->VirtDisplay.PhysDpActive = TRUE;
    return STATUS_SUCCESS;
}

static VOID QcdxPhysDpDisableStream(QCDX_ADAPTER *a) {
    if (!a) return;
    /* Always stop DPU12 INTF_0 FIRST (waits 20ms frame latch) before cutting DP link/pixel clocks */
    QcdxDpuDpStop(a);
    if (a->VirtDisplay.PhysDpActive && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        QCDX_DADA_DP_VIDEO_REQ req;
        QCDX_DADA_DP_VIDEO_REP rep;
        RtlZeroMemory(&req, sizeof(req));
        req.Op = QCDX_DP_VID_OP_DISABLE;
        (VOID)QcdxCallDadaPowerDpVideo(&req, &rep);
    }
    a->VirtDisplay.PhysDpActive = FALSE;
}

static ULONG QcdxVirtMatchRate(const QCDX_ADAPTER *a, const D3DKMDT_VIDEO_SIGNAL_INFO *s) {
    if (!a || !s || !s->VSyncFreq.Denominator) return 0u;
    ULONG w = s->ActiveSize.cx;
    ULONG h = s->ActiveSize.cy;
    ULONGLONG num = s->VSyncFreq.Numerator;
    ULONGLONG den = s->VSyncFreq.Denominator;
    if (a->VirtDisplay.PhysDpMode && a->VirtDisplay.PhysModeCount > 0u) {
        for (ULONG mi = 0u; mi < a->VirtDisplay.PhysModeCount && mi < QCDX_MAX_PHYS_DP_MODES; mi++) {
            const QCDX_DPU_DP_TIMING *m = &a->VirtDisplay.PhysModes[mi];
            if (w != m->HActive || h != m->VActive) continue;
            ULONG phz = m->RefreshHz ? m->RefreshHz : 60u;
            ULONGLONG lo = den * ((ULONGLONG)phz * 100ULL - 150ULL);
            ULONGLONG hi = den * ((ULONGLONG)phz * 100ULL + 150ULL);
            if (num * 100ULL >= lo && num * 100ULL <= hi) return phz;
        }
        return 0u;
    }
    if (QcdxVirtHasCustomMode(a) && w == a->VirtDisplay.CustomWidth && h == a->VirtDisplay.CustomHeight) {
        ULONG chz = a->VirtDisplay.CustomHz;
        ULONGLONG lo = den * ((ULONGLONG)chz * 100ULL - 150ULL);
        ULONGLONG hi = den * ((ULONGLONG)chz * 100ULL + 150ULL);
        if (num * 100ULL >= lo && num * 100ULL <= hi) return chz;
    }
    for (ULONG i = 0; i < RTL_NUMBER_OF(QcdxVirtModes); i++) {
        if (w != QcdxVirtModes[i].Width || h != QcdxVirtModes[i].Height) continue;
        ULONG mhz = QcdxVirtModes[i].RefreshHz;
        ULONGLONG lo = den * ((ULONGLONG)mhz * 100ULL - 150ULL);
        ULONGLONG hi = den * ((ULONGLONG)mhz * 100ULL + 150ULL);
        if (num * 100ULL >= lo && num * 100ULL <= hi) return mhz;
    }
    return 0u;
}

static BOOLEAN QcdxVirtResSupported(const QCDX_ADAPTER *a, ULONG w, ULONG h) {
    if (a && a->VirtDisplay.PhysDpMode && a->VirtDisplay.PhysModeCount > 0u) {
        for (ULONG mi = 0u; mi < a->VirtDisplay.PhysModeCount && mi < QCDX_MAX_PHYS_DP_MODES; mi++) {
            if (w == a->VirtDisplay.PhysModes[mi].HActive && h == a->VirtDisplay.PhysModes[mi].VActive) {
                return TRUE;
            }
        }
        return FALSE;
    }
    if (QcdxVirtHasCustomMode(a) && w == a->VirtDisplay.CustomWidth && h == a->VirtDisplay.CustomHeight) {
        return TRUE;
    }
    for (ULONG i = 0; i < RTL_NUMBER_OF(QcdxVirtModes); i++) {
        if (w == QcdxVirtModes[i].Width && h == QcdxVirtModes[i].Height) return TRUE;
    }
    return FALSE;
}

static VOID QcdxWriteEdidDtd(UCHAR *d, ULONG w, ULONG h, ULONG hz) {
    ULONG hBlank = 160u;
    ULONG vBlank = 64u;
    ULONGLONG pclk10k = ((ULONGLONG)(w + hBlank) * (ULONGLONG)(h + vBlank) * (ULONGLONG)hz) / 10000ULL;
    if (pclk10k < 1000ULL) pclk10k = 1000ULL;
    if (pclk10k > 65535ULL) pclk10k = 65535ULL;
    d[0] = (UCHAR)(pclk10k & 0xFFu);
    d[1] = (UCHAR)((pclk10k >> 8) & 0xFFu);
    d[2] = (UCHAR)(w & 0xFFu);
    d[3] = (UCHAR)(hBlank & 0xFFu);
    d[4] = (UCHAR)(((w >> 4) & 0xF0u) | ((hBlank >> 8) & 0x0Fu));
    d[5] = (UCHAR)(h & 0xFFu);
    d[6] = (UCHAR)(vBlank & 0xFFu);
    d[7] = (UCHAR)(((h >> 4) & 0xF0u) | ((vBlank >> 8) & 0x0Fu));
    d[8] = 48u;   /* H front porch */
    d[9] = 32u;   /* H sync pulse */
    d[10] = 0x35u;/* V front porch=3, V sync=5 */
    d[11] = 0u;
    d[12] = 0x58u;/* H image size 600mm */
    d[13] = 0x54u;/* V image size 340mm */
    d[14] = 0x21u;/* upper nibbles: 0x258=600, 0x154=340 */
    d[15] = 0u;
    d[16] = 0u;
    d[17] = 0x1Eu;/* Digital separate sync, +H/+V */
}

static VOID QcdxBuildVirtEdid(const QCDX_ADAPTER *a, UCHAR edid[256]) {
    RtlZeroMemory(edid, 256u);
    /* Block 0: EDID 1.4, Digital 10bpc DisplayPort, DCI-P3/BT.709 wide gamut, 27" 16:9 */
    static const UCHAR hdr[38] = {
        0x00,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0x00,
        0x46,0xC4,0x50,0x87,0x01,0x00,0x00,0x00, /* Mfg "QVD", Prod 0x8750, Serial 1 */
        0x01,0x24,0x01,0x04,0xB5,0x3C,0x22,0x78, /* Week 1 2026, EDID 1.4, 10bpc DP, 60x34cm, Gamma 2.2 */
        0x0E,0x0F,0x91,0xAE,0x52,0x43,0xB0,0x26, /* RGB444+PrefTiming+ContFreq, DCI-P3 wide gamut */
        0x0F,0x50,0x54,0x00,0x00,0x00
    };
    RtlCopyMemory(edid, hdr, sizeof(hdr));
    for (ULONG i = 38u; i < 54u; i++) edid[i] = 0x01u; /* Standard timings unused */
    ULONG pW = QcdxVirtHasCustomMode(a) ? a->VirtDisplay.CustomWidth : 1920u;
    ULONG pH = QcdxVirtHasCustomMode(a) ? a->VirtDisplay.CustomHeight : 1080u;
    ULONG pHz = QcdxVirtHasCustomMode(a) ? a->VirtDisplay.CustomHz : 120u;
    QcdxWriteEdidDtd(edid + 54u, pW, pH, pHz);
    QcdxWriteEdidDtd(edid + 72u, 2560u, 1440u, 120u);
    /* Descriptor 3: Display Range Limits (24..144 Hz, 30..280 kHz, 1200 MHz pclk) */
    static const UCHAR rangeDesc[18] = {
        0x00,0x00,0x00,0xFD,0x00, 24u,144u, 30u,255u, 120u, 0x00,0x0A,0x20,0x20,0x20,0x20,0x20,0x20
    };
    RtlCopyMemory(edid + 90u, rangeDesc, sizeof(rangeDesc));
    /* Descriptor 4: Monitor Name "Dada Virtual" */
    static const UCHAR nameDesc[18] = {
        0x00,0x00,0x00,0xFC,0x00, 'D','a','d','a',' ','V','i','r','t','u','a','l','\n'
    };
    RtlCopyMemory(edid + 108u, nameDesc, sizeof(nameDesc));
    edid[126] = 1u; /* 1 CTA-861 extension block */
    UCHAR sum0 = 0u;
    for (ULONG i = 0u; i < 127u; i++) sum0 = (UCHAR)(sum0 + edid[i]);
    edid[127] = (UCHAR)(0u - sum0);

    /* Block 1: CTA-861-G with BT.2020 Colorimetry + HDR10 ST.2084 Static Metadata + VICs */
    static const UCHAR cta[20] = {
        0x02,0x03, 0x14, 0xC0,                   /* CTA rev3, DTD offset=20, underscan+basic */
        0x43, 0x10, 0x3F, 0x61,                  /* Video Data Block: VIC 16 (1080p60), 63 (1080p120), 97 (4K60) */
        0xE3,0x05, 0xC0,0x00,                    /* Colorimetry: BT.2020 RGB + YCC */
        0xE6,0x06, 0x07,0x01, 0xA0,0x8B,0x12,    /* HDR Static Metadata: SDR+HDR+PQ(ST2084), Type1, 1600/400/0.05 nit */
        0x00
    };
    RtlCopyMemory(edid + 128u, cta, sizeof(cta));
    UCHAR sum1 = 0u;
    for (ULONG i = 128u; i < 255u; i++) sum1 = (UCHAR)(sum1 + edid[i]);
    edid[255] = (UCHAR)(0u - sum1);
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
        if (path->VidPnTargetId == 0u) {
            path->ContentTransformation.RotationSupport.Rotate90 = 1;
            path->ContentTransformation.RotationSupport.Rotate180 = 1;
            path->ContentTransformation.RotationSupport.Rotate270 = 1;
        }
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
    a->Target0VidPnOff = FALSE;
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
    a->DispCcPll0 = NULL;
    a->DispCcMisc = NULL;
    a->PanelDsi0 = NULL;
    a->PanelDsi0Phy = NULL;
    InterlockedExchange(&a->MdssClocksGated, 0);
    a->MdssGatedMask = 0u;
    a->MdssGatedGccMask = 0u;
    a->MdssSavedMdpCfgRcgr = 0u;
    a->MdssSavedDsiClkCtrl = 0u;
    a->MdssSavedDsiPhyClkCfg1 = 0u;
    a->MdssSavedDsiPhyCtrl3 = 0u;
    a->MdssSavedDsiPllSysMux = 0u;
    a->MdssPll0Parked = FALSE;
    a->MdssDsiClkGated = FALSE;
    a->MdssDsiPllParked = FALSE;
    a->MdssGdscCollapsed = FALSE;
    a->MdssMiscCmdEnabled = FALSE;
    a->MdssDsiSnap = NULL;
    a->MdssGateCount = 0u;
    a->MdssUngateCount = 0u;
    a->MdssLastGateLevel = 0u;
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
    InterlockedExchange(&a->VsyncTypeMask, 0);
    InterlockedExchange(&a->MpoTraceBudget, 8);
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

/*
 * Upstream SM8750 DISP_CC (0x0AF00000) branch offsets relative to PanelClocks (0x0AF08000).
 * Indices 0..7 are MDSS/DPU/DSI0 leaf branches; index 8 (0xB0) is disp_cc_mdss_ahb_clk,
 * which is always gated LAST and ungated FIRST. MDSS_GDSC (0x9000) is NEVER collapsed so
 * 100% of UEFI-inherited DPU12 + DSI0 + DSI0 PHY + DSC register state is preserved.
 */
static const ULONG kMdssDispCcLeafOffs[] = {
    0x004u, /* disp_cc_mdss_pclk0_clk */
    0x010u, /* disp_cc_mdss_mdp_clk */
    0x020u, /* disp_cc_mdss_mdp_lut_clk */
    0x030u, /* disp_cc_mdss_vsync_clk */
    0x034u, /* disp_cc_mdss_byte0_clk */
    0x038u, /* disp_cc_mdss_byte0_intf_clk */
    0x044u, /* disp_cc_mdss_esc0_clk */
    0x0B4u, /* disp_cc_osc_clk */
};

typedef struct {
    BOOLEAN Valid;
    ULONG Ctrl[0x400u / 4u];  /* DSI0_CTRL 0x0AE94000..0x0AE943FC */
    ULONG Phy[0x200u / 4u];   /* DSI0_PHY  0x0AE95000..0x0AE951FC */
    ULONG Lane[5][7];         /* DSI0_LANE 0x0AE95200..0x0AE95418 (5 lanes x 7 regs, stride 0x80) */
    ULONG Pll[0x400u / 4u];   /* DSI0_PLL  0x0AE95500..0x0AE958FC */
} QCDX_MDSS_DSI_SNAP;

static BOOLEAN QcdxDsiCtrlSkipWrite(ULONG off) {
    return (off == 0x000u || off == 0x004u || off == 0x008u ||
            off == 0x048u || off == 0x04Cu ||
            off == 0x06Cu || off == 0x070u || off == 0x074u || off == 0x078u ||
            off == 0x08Cu || off == 0x090u || off == 0x110u || off == 0x114u ||
            off == 0x118u || off == 0x11Cu || off == 0x15Cu || off == 0x17Cu ||
            off == 0x1D4u || off == 0x1ECu) ? TRUE : FALSE;
}

/* Exact Xiaomi 15 Android msm_drm.ko dsi_phy_hw_v7_2_enable writable CMN offsets (0x0AE95000). */
static const ULONG kDsiPhyExactOffs[] = {
    0x010u, 0x018u, 0x020u, 0x02Cu, 0x034u, 0x038u, 0x040u,
    0x0A0u, 0x0A4u, 0x0A8u, 0x0ACu, 0x0B0u,
    0x0B4u, 0x0B8u, 0x0BCu, 0x0C0u, 0x0C4u, 0x0C8u, 0x0CCu,
    0x0D0u, 0x0D4u, 0x0D8u, 0x0DCu, 0x0E0u, 0x0E4u, 0x0E8u,
    0x0ECu, 0x0F0u, 0x0F4u, 0x0F8u, 0x0FCu, 0x100u, 0x104u, 0x108u, 0x10Cu,
    0x110u, 0x114u, 0x1B0u,
};

/* Skip list inside Xiaomi 15 Android msm_drm.ko dsi_pll_3nm_configure range (0x000..0x260). */
static BOOLEAN QcdxDsiPll3nmSkipWrite(ULONG off) {
    return (off == 0x028u ||
            (off >= 0x0CCu && off <= 0x0D8u) ||
            (off >= 0x0F0u && off <= 0x0FCu) ||
            (off >= 0x1B0u && off <= 0x1CCu) ||
            off == 0x1ECu ||
            (off >= 0x218u && off <= 0x220u)) ? TRUE : FALSE;
}

static BOOLEAN QcdxDispWaitBranchOn(PUCHAR base, ULONG offset) {
    for (ULONG i = 0; i < 1000u; i++) {
        ULONG v = QcdxReadDispReg(base, offset);
        if (v == MAXULONG) return FALSE;
        if ((v & 1u) && ((v & 2u) || !(v & 0x80000000u) || ((v >> 28) & 7u) == 2u)) {
            return TRUE;
        }
        KeStallExecutionProcessor(10);
    }
    return FALSE;
}

static BOOLEAN QcdxDispUpdateRcg(PUCHAR panelClocks, ULONG cmdOff, ULONG cfgVal) {
    WRITE_REGISTER_ULONG((PULONG)(panelClocks + cmdOff + 4u), cfgVal);
    KeMemoryBarrier();
    ULONG cmd = QcdxReadDispReg(panelClocks, cmdOff);
    if (cmd == MAXULONG) return FALSE;
    WRITE_REGISTER_ULONG((PULONG)(panelClocks + cmdOff), cmd | 1u);
    KeMemoryBarrier();
    for (ULONG i = 0; i < 200u; i++) {
        cmd = QcdxReadDispReg(panelClocks, cmdOff);
        if (cmd == MAXULONG) return FALSE;
        if (!(cmd & 1u)) return TRUE;
        KeStallExecutionProcessor(10);
    }
    return FALSE;
}

static VOID QcdxPanelGateMdssLocked(QCDX_ADAPTER *a, ULONG level) {
    if (!a || level == 0u || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    if (InterlockedCompareExchange(&a->MdssClocksGated, 0, 0) != 0) return;
    if (!a->PanelClocks || !a->PanelGcc) return;
    if (QcdxDpuDpActive(a) || a->VirtDisplay.PhysDpActive) return;

    /* Enable DISP_CC_MISC_CMD bit 4 (0x10): hardware MDP dynamic clock gating (dispcc-sm8750). */
    if (!a->MdssMiscCmdEnabled) {
        if (!a->DispCcMisc) {
            PHYSICAL_ADDRESS miscPa;
            miscPa.QuadPart = 0x0AF0F000ULL;
            a->DispCcMisc = MmMapIoSpaceEx(miscPa, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
        }
        if (a->DispCcMisc) {
            ULONG misc = QcdxReadDispReg(a->DispCcMisc, 0u);
            if (misc != MAXULONG && !(misc & 0x10u)) {
                WRITE_REGISTER_ULONG((PULONG)a->DispCcMisc, misc | 0x10u);
                KeMemoryBarrier();
            }
            a->MdssMiscCmdEnabled = TRUE;
        }
    }

    /* Freeze DPU timer/MMIO paths cleanly BEFORE clearing any MDSS clock branch. */
    QcdxDpuSuspendForClockGate(a);

    a->MdssGatedMask = 0u;
    a->MdssGatedGccMask = 0u;
    a->MdssPll0Parked = FALSE;
    a->MdssDsiClkGated = FALSE;
    a->MdssDsiPllParked = FALSE;
    a->MdssGdscCollapsed = FALSE;
    a->MdssSavedMdpCfgRcgr = 0u;
    a->MdssSavedDsiClkCtrl = 0u;
    a->MdssSavedDsiPhyClkCfg1 = 0u;
    a->MdssSavedDsiPhyCtrl3 = 0u;
    a->MdssSavedDsiPllSysMux = 0u;
    a->MdssLastGateLevel = level;

    /*
     * Level 4: snapshot DSI0_CTRL + DSI0_PHY/LANE/PLL + MDSS_TOP + DPU12 BEFORE
     * gating any clock so we can safely collapse DISP_CC_MDSS_CORE_GDSCR (0x0AF09000)
     * and cold-restore the entire display pipeline on wake.
     */
    BOOLEAN canCollapseGdsc = FALSE;
    if (level >= 4u) {
        if (!a->PanelDsi0) {
            PHYSICAL_ADDRESS dsiPa;
            dsiPa.QuadPart = 0x0AE94000ULL;
            a->PanelDsi0 = MmMapIoSpaceEx(dsiPa, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
        }
        if (!a->PanelDsi0Phy) {
            PHYSICAL_ADDRESS phyPa;
            phyPa.QuadPart = 0x0AE95000ULL;
            a->PanelDsi0Phy = MmMapIoSpaceEx(phyPa, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
        }
        if (a->PanelDsi0 && a->PanelDsi0Phy) {
            QCDX_MDSS_DSI_SNAP *snap = (QCDX_MDSS_DSI_SNAP *)a->MdssDsiSnap;
            if (!snap) {
                snap = (QCDX_MDSS_DSI_SNAP *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*snap), QCDX_TAG);
                a->MdssDsiSnap = snap;
            }
            if (snap) {
                /* Preserve the first valid golden DSI0 PHY/PLL/LANE/CTRL baseline snapshot so
                 * repeated lock/unlock cycles never overwrite clean UEFI DisplayDxe state with
                 * transient/degraded register values. */
                if (!snap->Valid) {
                    RtlZeroMemory(snap, sizeof(*snap));
                    for (ULONG i = 0; i < RTL_NUMBER_OF(snap->Ctrl); i++) {
                        snap->Ctrl[i] = QcdxReadDispReg(a->PanelDsi0, i * 4u);
                    }
                    for (ULONG i = 0; i < RTL_NUMBER_OF(snap->Phy); i++) {
                        snap->Phy[i] = QcdxReadDispReg(a->PanelDsi0Phy, i * 4u);
                    }
                    for (ULONG ln = 0; ln < 5u; ln++) {
                        for (ULONG r = 0; r < 7u; r++) {
                            snap->Lane[ln][r] = QcdxReadDispReg(a->PanelDsi0Phy, 0x200u + ln * 0x80u + r * 4u);
                        }
                    }
                    for (ULONG i = 0; i < RTL_NUMBER_OF(snap->Pll); i++) {
                        snap->Pll[i] = QcdxReadDispReg(a->PanelDsi0Phy, 0x500u + i * 4u);
                    }
                    snap->Valid = (snap->Ctrl[0] == 0x20090000u) ? TRUE : FALSE;
                }
                if (snap->Valid && QcdxDpuSaveSnapshot(a) && level >= 5u) {
                    canCollapseGdsc = TRUE;
                }
            }
        }
    }

    /* Level 2: clear DSI0_CLK_CTRL force-on bits (stop HS clock lane) BEFORE gating DSI clocks. */
    if (level >= 2u) {
        if (!a->PanelDsi0) {
            PHYSICAL_ADDRESS dsiPa;
            dsiPa.QuadPart = 0x0AE94000ULL;
            a->PanelDsi0 = MmMapIoSpaceEx(dsiPa, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
        }
        if (a->PanelDsi0) {
            ULONG dsiClk = QcdxReadDispReg(a->PanelDsi0, 0x11Cu);
            if (dsiClk != MAXULONG && (dsiClk & 0x00000B3Fu)) {
                a->MdssSavedDsiClkCtrl = dsiClk;
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0 + 0x11Cu), dsiClk & ~0x00000B3Fu);
                KeMemoryBarrier();
                a->MdssDsiClkGated = TRUE;
            }
        }
    }

    /* Gate MDSS/DPU/DSI0 leaf branch clocks. */
    for (ULONG i = 0; i < RTL_NUMBER_OF(kMdssDispCcLeafOffs); i++) {
        ULONG off = kMdssDispCcLeafOffs[i];
        ULONG v = QcdxReadDispReg(a->PanelClocks, off);
        if (v != MAXULONG && (v & 1u)) {
            a->MdssGatedMask |= (1u << i);
            WRITE_REGISTER_ULONG((PULONG)(a->PanelClocks + off), v & ~1u);
        }
    }
    KeMemoryBarrier();
    KeStallExecutionProcessor(50);

    /* Level 2: park disp_cc_mdss_mdp_clk_src (0x8150) on XO and put Taycan Elu disp_cc_pll0 in standby. */
    if (level >= 2u) {
        ULONG cfg = QcdxReadDispReg(a->PanelClocks, 0x154u);
        if (cfg != MAXULONG && (((cfg >> 8) & 7u) == 1u)) {
            if (!a->DispCcPll0) {
                PHYSICAL_ADDRESS pllPa;
                pllPa.QuadPart = 0x0AF00000ULL;
                a->DispCcPll0 = MmMapIoSpaceEx(pllPa, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
            }
            if (a->DispCcPll0) {
                ULONG mode = QcdxReadDispReg(a->DispCcPll0, 0x00u);
                ULONG opmode = QcdxReadDispReg(a->DispCcPll0, 0x04u);
                if (mode != MAXULONG && opmode != MAXULONG &&
                    (mode & 0x80000001u) == 0x80000001u && (opmode & 1u) == 1u) {
                    if (QcdxDispUpdateRcg(a->PanelClocks, 0x150u, 0x000u)) {
                        a->MdssSavedMdpCfgRcgr = cfg;
                        WRITE_REGISTER_ULONG((PULONG)(a->DispCcPll0 + 0x00u), mode & ~1u);
                        ULONG uctl = QcdxReadDispReg(a->DispCcPll0, 0x18u);
                        if (uctl != MAXULONG) {
                            WRITE_REGISTER_ULONG((PULONG)(a->DispCcPll0 + 0x18u), uctl & ~1u);
                        }
                        WRITE_REGISTER_ULONG((PULONG)(a->DispCcPll0 + 0x04u), 0u);
                        KeMemoryBarrier();
                        for (ULONG i = 0; i < 100u; i++) {
                            if (!(QcdxReadDispReg(a->DispCcPll0, 0x00u) & 0x80000000u)) break;
                            KeStallExecutionProcessor(10);
                        }
                        a->MdssPll0Parked = TRUE;
                    }
                }
            }
        }
    }

    /* Level 3: park 3nm DSI0 PHY PLL (0x0AE95000, upstream dsi_phy_7nm.c) AFTER gating byte/pclk branches. */
    if (level >= 3u) {
        if (!a->PanelDsi0Phy) {
            PHYSICAL_ADDRESS phyPa;
            phyPa.QuadPart = 0x0AE95000ULL;
            a->PanelDsi0Phy = MmMapIoSpaceEx(phyPa, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
        }
        if (a->PanelDsi0Phy) {
            ULONG pllCtrl = QcdxReadDispReg(a->PanelDsi0Phy, 0x03Cu);
            ULONG pllStat = QcdxReadDispReg(a->PanelDsi0Phy, 0x6B0u);
            if (pllCtrl != MAXULONG && pllStat != MAXULONG && (pllCtrl & 1u) && (pllStat & 1u)) {
                ULONG clk1 = QcdxReadDispReg(a->PanelDsi0Phy, 0x014u);
                ULONG ctl0 = QcdxReadDispReg(a->PanelDsi0Phy, 0x024u);
                ULONG ctl3 = QcdxReadDispReg(a->PanelDsi0Phy, 0x030u);
                ULONG smux = QcdxReadDispReg(a->PanelDsi0Phy, 0x528u);
                if (clk1 != MAXULONG && ctl0 != MAXULONG) {
                    a->MdssSavedDsiPhyClkCfg1 = clk1;
                    a->MdssSavedDsiPhyCtrl3 = (ctl3 != MAXULONG) ? ctl3 : 0x04u;
                    a->MdssSavedDsiPllSysMux = (smux != MAXULONG) ? smux : 0xC0u;
                    WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x014u), clk1 & ~0x20u); /* CLK_EN = 0 */
                    WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x03Cu), 0u);           /* PLL_CNTRL = 0 */
                    WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x01Cu), 0u);           /* RBUF_CTRL = 0 */
                    WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x528u), 0u);           /* SYSTEM_MUXES = 0 */
                    WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x024u), ctl0 & ~0x20u);/* PLL_SHUTDOWNB = 0 */
                    KeMemoryBarrier();
                    KeStallExecutionProcessor(1);
                    a->MdssDsiPllParked = TRUE;
                }
            }
            if (canCollapseGdsc) {
                /* Exact Android msm_drm.ko dsi_phy_hw_v7_2_disable sequence before GDSC collapse. */
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x214u), 0u); /* LN0 LPRX_CTRL = 0 */
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x1ACu), 0u); /* DIGTOP_SPARE10 = 0 */
                KeMemoryBarrier();
                KeStallExecutionProcessor(10);
                ULONG c0 = QcdxReadDispReg(a->PanelDsi0Phy, 0x024u);
                if (c0 != MAXULONG) {
                    WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x024u), c0 & ~0x9Fu);
                }
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x0A0u), 0u); /* CMN_LANE_CTRL0 = 0 */
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x024u), 0u); /* CMN_CTRL_0 = 0 */
                KeMemoryBarrier();
                KeStallExecutionProcessor(10);
            }
        }
    }

    /* Gate disp_cc_mdss_ahb_clk (0xB0) LAST among DISP_CC clocks. */
    {
        ULONG ahb = QcdxReadDispReg(a->PanelClocks, 0xB0u);
        if (ahb != MAXULONG && (ahb & 1u)) {
            a->MdssGatedMask |= (1u << 8);
            WRITE_REGISTER_ULONG((PULONG)(a->PanelClocks + 0xB0u), ahb & ~1u);
            KeMemoryBarrier();
        }
    }

    /*
     * Level 4: collapse DISP_CC_MDSS_CORE_GDSCR (0x0AF09000) WHILE GCC_DISP_AHB_CBCR
     * is still ON (GCC_DISP_AHB clocks the DISP_CC register bank itself!).
     */
    BOOLEAN gdscOffOk = FALSE;
    if (canCollapseGdsc && a->PanelClocks) {
        ULONG gdscr = QcdxReadDispReg(a->PanelClocks, 0x1000u);
        if (gdscr != MAXULONG) {
            WRITE_REGISTER_ULONG((PULONG)(a->PanelClocks + 0x1000u), gdscr | 1u); /* SW_COLLAPSE = 1 */
            KeMemoryBarrier();
            for (ULONG i = 0; i < 1000u; i++) {
                ULONG cfg = QcdxReadDispReg(a->PanelClocks, 0x1004u);
                if (cfg != MAXULONG && !(cfg & (1u << 16))) {
                    gdscOffOk = TRUE;
                    break;
                }
                KeStallExecutionProcessor(10);
            }
            a->MdssGdscCollapsed = TRUE;
            /* Allow GDSC rail/clamp handoff to settle before gating GCC_DISP_AHB/HF_AXI. */
            LARGE_INTEGER gdscSettle;
            gdscSettle.QuadPart = -20000LL; /* 2 ms */
            KeDelayExecutionThread(KernelMode, FALSE, &gdscSettle);
        }
    }

    /* Gate GCC_DISP_HF_AXI_CBCR (+0x8) and GCC_DISP_AHB_CBCR (+0x4) AFTER all DISP_CC accesses. */
    {
        ULONG axi = QcdxReadDispReg(a->PanelGcc, 0x8u);
        if (axi != MAXULONG && (axi & 1u)) {
            a->MdssGatedGccMask |= 2u;
            WRITE_REGISTER_ULONG((PULONG)(a->PanelGcc + 0x8u), axi & ~1u);
        }
        ULONG gccAhb = QcdxReadDispReg(a->PanelGcc, 0x4u);
        if (gccAhb != MAXULONG && (gccAhb & 1u)) {
            a->MdssGatedGccMask |= 1u;
            WRITE_REGISTER_ULONG((PULONG)(a->PanelGcc + 0x4u), gccAhb & ~1u);
        }
        KeMemoryBarrier();
    }

    /* Phase 3B.2 (opt-in via EnableMdssMmcxUnvote): drop mmcx.lvl once MDSS_CORE_GDSC is collapsed. */
    a->MdssMmcxUnvoted = FALSE;
    a->MdssSavedMmcxIdx = 0u;
    if (gdscOffOk && level >= 5u) {
        ULONG unvoteMmcx = 0u;
        (VOID)QcdxReadServiceDwordParam(L"EnableMdssMmcxUnvote", &unvoteMmcx);
        if (unvoteMmcx != 0u && QcdxIrisTryUnvoteMmcxForMdss(a, &a->MdssSavedMmcxIdx)) {
            a->MdssMmcxUnvoted = TRUE;
        }
    }

    /* Phase 3B.3: record DisplayGatedSince and mark DisplayGated so QcdxWorker handles
     * OPP step-down and optional GMU Slumber (when EnableGmuSlumber >= 2) asynchronously
     * without blocking DisplayPowerLock on a synchronous HFI call. */
    {
        ULONG enableSlumber = 0u;
        (VOID)QcdxReadServiceDwordParam(L"EnableGmuSlumber", &enableSlumber);
        a->CachedEnableGmuSlumber = enableSlumber;
    }
    a->DisplayGatedSince = KeQueryInterruptTime();
    InterlockedExchange(&a->Hardware.DisplayGated, 1);
    KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);

    a->MdssGateCount++;
    QcdxTraceRecord(a, 0xFDu,
                    ((level & 0xFu) << 24) |
                    (InterlockedCompareExchange(&a->Hardware.StandbyBwZero, 0, 0) ? (1u << 29) : 0u) |
                    (a->MdssMmcxUnvoted ? (1u << 28) : 0u) |
                    (gdscOffOk ? (1u << 23) : 0u) |
                    (a->MdssDsiPllParked ? (1u << 22) : 0u) |
                    (a->MdssDsiClkGated ? (1u << 21) : 0u) |
                    (a->MdssPll0Parked ? (1u << 20) : 0u) |
                    ((a->MdssGatedGccMask & 0xFu) << 16) |
                    (a->MdssGatedMask & 0xFFFFu),
                    a->MdssGateCount,
                    a->MdssSavedMmcxIdx,
                    (NTSTATUS)a->MdssSavedMdpCfgRcgr);
}

static BOOLEAN QcdxPanelUngateMdssLocked(QCDX_ADAPTER *a, BOOLEAN deferDpuRestore) {
    if (!a || InterlockedCompareExchange(&a->MdssClocksGated, 0, 0) == 0) return TRUE;

    ULONG failMask = 0u;
    BOOLEAN wasGdscCollapsed = a->MdssGdscCollapsed;

    /* ZERO: restore mmcx.lvl BEFORE uncollapsing MDSS_CORE_GDSC or touching DISP_CC.
     * IMPORTANT: Do NOT wake QcdxWorker (GpuStart) until AFTER mmcx.lvl, MDSS_CORE_GDSC,
     * DSI_PLL, panel power, and DPU snapshot are completely restored, so prio-15 QcdxWorker
     * never preempts display ungate or contends with mmcx.lvl on AppsRsc! */
    if (a->MdssMmcxUnvoted) {
        if (!QcdxIrisRestoreMmcxForMdss(a, a->MdssSavedMmcxIdx)) {
            failMask |= (1u << 28);
            QcdxWriteServiceDwordParam(L"LastMdssUngateFail", failMask);
            a->MdssUngateCount++;
            QcdxTraceRecord(a, 0xFDu, 0x80000000u | failMask, a->MdssUngateCount, a->MdssLastGateLevel,
                            STATUS_IO_TIMEOUT);
            return FALSE;
        }
        a->MdssMmcxUnvoted = FALSE;
        a->MdssSavedMmcxIdx = 0u;
    }

    /* FIRST: ungate GCC_DISP_AHB_CBCR (+0x4) & GCC_DISP_HF_AXI_CBCR (+0x8) BEFORE touching DISP_CC! */
    if (a->PanelGcc) {
        if (a->MdssGatedGccMask & 1u) {
            ULONG gccAhb = QcdxReadDispReg(a->PanelGcc, 0x4u);
            if (gccAhb != MAXULONG) {
                WRITE_REGISTER_ULONG((PULONG)(a->PanelGcc + 0x4u), gccAhb | 1u);
                KeMemoryBarrier();
                if (!QcdxDispWaitBranchOn(a->PanelGcc, 0x4u)) failMask |= 0x10000u;
            }
        }
        if (a->MdssGatedGccMask & 2u) {
            ULONG axi = QcdxReadDispReg(a->PanelGcc, 0x8u);
            if (axi != MAXULONG) {
                WRITE_REGISTER_ULONG((PULONG)(a->PanelGcc + 0x8u), axi | 1u);
                KeMemoryBarrier();
                if (!QcdxDispWaitBranchOn(a->PanelGcc, 0x8u)) failMask |= 0x20000u;
            }
        }
    }

    /* SECOND: uncollapse DISP_CC_MDSS_CORE_GDSCR (0x0AF09000) now that GCC_DISP_AHB is ON. */
    BOOLEAN gdscOn = TRUE;
    if (wasGdscCollapsed && a->PanelClocks) {
        gdscOn = FALSE;
        ULONG gdscr = QcdxReadDispReg(a->PanelClocks, 0x1000u);
        if (gdscr != MAXULONG) {
            WRITE_REGISTER_ULONG((PULONG)(a->PanelClocks + 0x1000u), gdscr & ~1u); /* SW_COLLAPSE = 0 */
            KeMemoryBarrier();
            for (ULONG i = 0; i < 1000u; i++) {
                ULONG cfg = QcdxReadDispReg(a->PanelClocks, 0x1004u);
                if (cfg != MAXULONG && (cfg & (1u << 16))) {
                    gdscOn = TRUE;
                    break;
                }
                KeStallExecutionProcessor(10);
            }
            if (!gdscOn) failMask |= (1u << 23);
            /* Allow MDSS_CORE_GDSC + DSI PHY power rail to settle before touching DISP_CC/DSI0_PHY. */
            LARGE_INTEGER gdscUpSettle;
            gdscUpSettle.QuadPart = -20000LL; /* 2 ms */
            KeDelayExecutionThread(KernelMode, FALSE, &gdscUpSettle);
        }
    }

    if (a->PanelClocks) {
        if (a->MdssGatedMask & (1u << 8)) {
            ULONG ahb = QcdxReadDispReg(a->PanelClocks, 0xB0u);
            if (ahb != MAXULONG) {
                WRITE_REGISTER_ULONG((PULONG)(a->PanelClocks + 0xB0u), ahb | 1u);
                KeMemoryBarrier();
                if (!QcdxDispWaitBranchOn(a->PanelClocks, 0xB0u)) failMask |= (1u << 8);
            }
        }

        if (a->MdssPll0Parked && a->DispCcPll0) {
            WRITE_REGISTER_ULONG((PULONG)(a->DispCcPll0 + 0x04u), 1u); /* OPMODE = RUN */
            KeMemoryBarrier();
            BOOLEAN locked = FALSE;
            for (ULONG i = 0; i < 1000u; i++) {
                ULONG mode = QcdxReadDispReg(a->DispCcPll0, 0x00u);
                if (mode != MAXULONG && (mode & 0x80000000u)) {
                    locked = TRUE;
                    break;
                }
                KeStallExecutionProcessor(10);
            }
            if (locked) {
                ULONG uctl = QcdxReadDispReg(a->DispCcPll0, 0x18u);
                if (uctl != MAXULONG) {
                    WRITE_REGISTER_ULONG((PULONG)(a->DispCcPll0 + 0x18u), uctl | 1u);
                }
                ULONG mode = QcdxReadDispReg(a->DispCcPll0, 0x00u);
                if (mode != MAXULONG) {
                    WRITE_REGISTER_ULONG((PULONG)(a->DispCcPll0 + 0x00u), mode | 1u);
                }
                KeMemoryBarrier();
                if (!QcdxDispUpdateRcg(a->PanelClocks, 0x150u, a->MdssSavedMdpCfgRcgr)) {
                    failMask |= (1u << 21);
                }
            } else {
                failMask |= (1u << 20);
            }
            a->MdssPll0Parked = FALSE;
        }

        if (wasGdscCollapsed && gdscOn && a->PanelDsi0Phy && a->MdssDsiSnap) {
            const QCDX_MDSS_DSI_SNAP *snap = (const QCDX_MDSS_DSI_SNAP *)a->MdssDsiSnap;
            if (snap->Valid) {
                /* 1. Request REFGEN READY (dsi_7nm_phy_enable V7.2 / SM8750 3nm PHY) */
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x1ACu), 1u);
                KeMemoryBarrier();
                KeStallExecutionProcessor(500);
                BOOLEAN refReady = FALSE;
                for (ULONG i = 0; i < 400u; i++) {
                    ULONG st = QcdxReadDispReg(a->PanelDsi0Phy, 0x140u);
                    if (st != MAXULONG && (st & 1u)) {
                        refReady = TRUE;
                        break;
                    }
                    KeStallExecutionProcessor(5);
                }
                if (!refReady) failMask |= (1u << 24);

                /* 2. De-assert DIGTOP & PLL power-down, hold PLL core reset & resync FIFO off */
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x024u), 0x60u);
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x03Cu), 0u);
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x01Cu), 0u);
                KeMemoryBarrier();

                /* 3. Restore exact upstream DSI0_PHY CMN config registers and power up lanes */
                for (ULONG i = 0; i < RTL_NUMBER_OF(kDsiPhyExactOffs); i++) {
                    ULONG off = kDsiPhyExactOffs[i];
                    ULONG val = snap->Phy[off / 4u];
                    if (val != MAXULONG) {
                        WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + off), val);
                    }
                }
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x024u),
                                     (snap->Phy[0x024u / 4u] != MAXULONG) ? snap->Phy[0x024u / 4u] : 0x7Fu);

                /* 4. Restore DSI0_LANE (5 lanes x 7 regs) */
                for (ULONG ln = 0; ln < 5u; ln++) {
                    for (ULONG r = 0; r < 7u; r++) {
                        if (snap->Lane[ln][r] != MAXULONG) {
                            WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x200u + ln * 0x80u + r * 4u),
                                                 snap->Lane[ln][r]);
                        }
                    }
                }

                /* 5. Exact Android msm_drm.ko dsi_pll_3nm_configure order:
                 *    (a) dsi_pll_3nm_trigger_resets_pre_enable FIRST (0x128: 1->0, 0x28: 0x80->0)
                 *    (b) enable PLL bias (0x24 |= 0x20, 0x528 = 0xC0)
                 *    (c) write full 3nm PLL config (0x000..0x260) */
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x128u), 1u);
                KeMemoryBarrier();
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x128u), 0u);
                KeMemoryBarrier();
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x028u), 0x80u); /* CMN_CTRL_1 reset pulse */
                KeMemoryBarrier();
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x028u), 0u);
                KeMemoryBarrier();

                ULONG c0Now = QcdxReadDispReg(a->PanelDsi0Phy, 0x024u);
                if (c0Now != MAXULONG) {
                    WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x024u), c0Now | 0x20u);
                }
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x528u),
                                     (snap->Pll[0x028u / 4u] != MAXULONG && snap->Pll[0x028u / 4u] != 0u)
                                         ? snap->Pll[0x028u / 4u] : 0xC0u);
                KeMemoryBarrier();
                KeStallExecutionProcessor(1);

                for (ULONG off = 0u; off <= 0x260u; off += 4u) {
                    if (QcdxDsiPll3nmSkipWrite(off)) continue;
                    ULONG val = snap->Pll[off / 4u];
                    if (val != MAXULONG) {
                        WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x500u + off), val);
                    }
                }
                KeMemoryBarrier();

                /* 6. Exact Android msm_drm.ko dsi_pll_3nm_toggle(enable=true) */
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x03Cu), 1u);
                KeMemoryBarrier();
                BOOLEAN dsiLocked = FALSE;
                for (ULONG i = 0; i < 500u; i++) {
                    ULONG st = QcdxReadDispReg(a->PanelDsi0Phy, 0x6B0u);
                    if (st != MAXULONG && (st & 1u)) {
                        dsiLocked = TRUE;
                        break;
                    }
                    KeStallExecutionProcessor(10);
                }
                if (dsiLocked) {
                    WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x030u),
                                         (snap->Phy[0x030u / 4u] != MAXULONG) ? snap->Phy[0x030u / 4u] : 0x04u);
                    ULONG clkCfg1 = (snap->Phy[0x014u / 4u] != MAXULONG) ? snap->Phy[0x014u / 4u] : a->MdssSavedDsiPhyClkCfg1;
                    WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x014u), clkCfg1 | 0x30u);
                    WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x01Cu), 1u);
                    KeMemoryBarrier();
                } else {
                    failMask |= (1u << 22);
                }
                /* Allow DSI0_PLL byte/pclk outputs to stabilize before ungating DISP_CC leaf clocks. */
                LARGE_INTEGER pllSettle;
                pllSettle.QuadPart = -10000LL; /* 1 ms */
                KeDelayExecutionThread(KernelMode, FALSE, &pllSettle);
            }
            a->MdssDsiPllParked = FALSE;
        } else if (a->MdssDsiPllParked && a->PanelDsi0Phy) {
            ULONG ctl0 = QcdxReadDispReg(a->PanelDsi0Phy, 0x024u);
            if (ctl0 != MAXULONG) {
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x024u), ctl0 | 0x20u); /* PLL_SHUTDOWNB = 1 */
            }
            WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x528u),
                                 a->MdssSavedDsiPllSysMux ? a->MdssSavedDsiPllSysMux : 0xC0u);
            KeMemoryBarrier();
            KeStallExecutionProcessor(1);
            WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x03Cu), 1u); /* PLL_CNTRL = 1 */
            KeMemoryBarrier();
            BOOLEAN dsiLocked = FALSE;
            for (ULONG i = 0; i < 500u; i++) {
                ULONG st = QcdxReadDispReg(a->PanelDsi0Phy, 0x6B0u);
                if (st != MAXULONG && (st & 1u)) {
                    dsiLocked = TRUE;
                    break;
                }
                KeStallExecutionProcessor(10);
            }
            if (dsiLocked) {
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x128u), 1u);
                KeMemoryBarrier();
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x128u), 0u);
                KeMemoryBarrier();
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x030u),
                                     a->MdssSavedDsiPhyCtrl3 ? a->MdssSavedDsiPhyCtrl3 : 0x04u);
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x014u), a->MdssSavedDsiPhyClkCfg1 | 0x30u);
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0Phy + 0x01Cu), 1u);
                KeMemoryBarrier();
            } else {
                failMask |= (1u << 22);
            }
            a->MdssDsiPllParked = FALSE;
        }

        for (ULONG idx = RTL_NUMBER_OF(kMdssDispCcLeafOffs); idx-- > 0u;) {
            if (!(a->MdssGatedMask & (1u << idx))) continue;
            ULONG off = kMdssDispCcLeafOffs[idx];
            ULONG v = QcdxReadDispReg(a->PanelClocks, off);
            if (v != MAXULONG) {
                WRITE_REGISTER_ULONG((PULONG)(a->PanelClocks + off), v | 1u);
                KeMemoryBarrier();
                if (!QcdxDispWaitBranchOn(a->PanelClocks, off)) failMask |= (1u << idx);
            }
        }
    }

    if (wasGdscCollapsed && gdscOn && a->PanelDsi0 && a->MdssDsiSnap) {
        const QCDX_MDSS_DSI_SNAP *snap = (const QCDX_MDSS_DSI_SNAP *)a->MdssDsiSnap;
        if (snap->Valid && !(failMask & (1u << 22))) {
            /* Restore non-zero DSI0_CTRL config regs, then run exact Android dsi_ctrl_hw_cmn_soft_reset */
            WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0 + 0x004u), 0u);
            ULONG clkCtrl = (snap->Ctrl[0x11Cu / 4u] != MAXULONG) ? snap->Ctrl[0x11Cu / 4u] : a->MdssSavedDsiClkCtrl;
            WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0 + 0x11Cu), clkCtrl | 0x00200B3Fu);
            KeMemoryBarrier();
            KeStallExecutionProcessor(20);
            for (ULONG i = 0; i < RTL_NUMBER_OF(snap->Ctrl); i++) {
                ULONG off = i * 4u;
                if (QcdxDsiCtrlSkipWrite(off)) continue;
                if (snap->Ctrl[i] != 0u && snap->Ctrl[i] != MAXULONG) {
                    WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0 + off), snap->Ctrl[i]);
                }
            }
            if (snap->Ctrl[0x110u / 4u] != MAXULONG) {
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0 + 0x110u), snap->Ctrl[0x110u / 4u] & 0xAAAAAAAAu);
            }
            WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0 + 0x15Cu), 0u); /* TPG_CTRL = 0 */
            KeMemoryBarrier();
            /* Exact Android dsi_ctrl_hw_cmn_soft_reset: clocks forced ON (0x200B3F), pulse 0x118 */
            WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0 + 0x118u), 1u);
            KeMemoryBarrier();
            KeStallExecutionProcessor(10);
            WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0 + 0x118u), 0u);
            KeMemoryBarrier();
            WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0 + 0x11Cu), clkCtrl);
            KeMemoryBarrier();
            if (snap->Ctrl[0x004u / 4u] != MAXULONG) {
                WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0 + 0x004u), snap->Ctrl[0x004u / 4u]);
            }
            KeMemoryBarrier();
            {
                LARGE_INTEGER dsiSettle;
                dsiSettle.QuadPart = -10000LL; /* 1 ms */
                KeDelayExecutionThread(KernelMode, FALSE, &dsiSettle);
            }
            if (!deferDpuRestore) {
                QcdxDpuRestoreSnapshot(a);
            }
        }
        a->MdssDsiClkGated = FALSE;
        a->MdssGdscCollapsed = FALSE;
    } else if (wasGdscCollapsed) {
        a->MdssDsiClkGated = FALSE;
        a->MdssGdscCollapsed = FALSE;
    } else if (a->MdssDsiClkGated && a->PanelDsi0) {
        WRITE_REGISTER_ULONG((PULONG)(a->PanelDsi0 + 0x11Cu), a->MdssSavedDsiClkCtrl);
        KeMemoryBarrier();
        a->MdssDsiClkGated = FALSE;
    }

    a->MdssGatedMask = 0u;
    a->MdssGatedGccMask = 0u;
    KeMemoryBarrier();
    if (!deferDpuRestore) {
        InterlockedExchange(&a->MdssClocksGated, 0);
    }
    a->MdssUngateCount++;
    if (failMask != 0u) {
        QcdxWriteServiceDwordParam(L"LastMdssUngateFail", failMask);
    }
    QcdxTraceRecord(a, 0xFDu, 0x80000000u | failMask, a->MdssUngateCount, a->MdssLastGateLevel,
                    failMask ? STATUS_IO_TIMEOUT : STATUS_SUCCESS);
    return TRUE;
}

static VOID QcdxPanelStop(QCDX_ADAPTER *a) {
    if (!a) return;
    KeWaitForSingleObject(&a->DisplayPowerLock, Executive, KernelMode, FALSE, NULL);
    (VOID)QcdxPanelUngateMdssLocked(a, FALSE);
    InterlockedExchange(&a->Hardware.DisplayGated, 0);
    a->PanelReady = FALSE;
    if (a->MdssDsiSnap) {
        ExFreePoolWithTag(a->MdssDsiSnap, QCDX_TAG);
        a->MdssDsiSnap = NULL;
    }
    if (a->PanelDsi0Phy) {
        MmUnmapIoSpace(a->PanelDsi0Phy, PAGE_SIZE);
        a->PanelDsi0Phy = NULL;
    }
    if (a->PanelDsi0) {
        MmUnmapIoSpace(a->PanelDsi0, PAGE_SIZE);
        a->PanelDsi0 = NULL;
    }
    if (a->DispCcMisc) {
        MmUnmapIoSpace(a->DispCcMisc, PAGE_SIZE);
        a->DispCcMisc = NULL;
    }
    if (a->DispCcPll0) {
        MmUnmapIoSpace(a->DispCcPll0, PAGE_SIZE);
        a->DispCcPll0 = NULL;
    }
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

static ULONG QcdxEffectiveHdrRefPeakNits(const QCDX_ADAPTER *a) {
    /*
     * Windows 11 with NitsBrightness (Brightness3) scales AdjustedColorimetry.MaxLuminance
     * inversely with the system brightness slider (MaxLuminance ~= PeakNits * SdrWhite / B).
     * Because the Xiaomi 15 O3 OLED already applies Brightness3 directly via stepless MIPI
     * DBV (25..2731 = 2..600 nits), feeding that dynamic MaxLuminance into the DSPP 3D LUT
     * both rebuilt the 17x17x17 LUT on every 1% slider tick (causing stepped feel) and
     * triggered a 4x cliff at 78% when MaxLuminance crossed the 400-nit threshold.
     *
     * Keep a constant, brightness-independent tone-map reference peak matched to the panel's
     * normal 0..100% peak luminance (600 nits clip -> refPeak = 450 nits, knee = 337.5 nits,
     * C1 roll-off clip = 600 nits):
     *   - Zero 3D LUT rebuilds while dragging system brightness -> 100% stepless like SDR.
     *   - Zero cliff regardless of SdrWhiteLevel or HDR Calibration ICC profile.
     *   - Windows "SDR content brightness" slider (80..480 nits) works monotonically while
     *     preserving full HDR highlight headroom up to 600 nits.
     */
    ULONG maxClip = (a && a->HdrPeakNits >= 400u && a->HdrPeakNits <= 1600u) ? a->HdrPeakNits : 1600u;
    ULONG targetClip = (maxClip > 600u) ? 600u : maxClip;
    ULONG refPeak = (targetClip * 3u + 2u) / 4u;
    if (refPeak < 300u) refPeak = 300u;
    if (refPeak > 1200u) refPeak = 1200u;
    return refPeak;
}

static ULONG QcdxComputeTargetDbv(const QCDX_ADAPTER *a, UCHAR brightness,
                                  BOOLEAN *allowHbm, ULONG *peakNitsOut) {
    if (a && a->HdrActive) {
        /*
         * Keep the Windows 0..100% Brightness3 slider (2..600 nits) on the Xiaomi 15 O3
         * OLED panel's factory-calibrated stepless DBV curve (25..2731, 0x0019..0x0AAB),
         * identical to SDR. Explicit OS Boost requests (>600 nits) still continue
         * monotonically above DBV 2731 with no cliff.
         */
        ULONG reqMnits = a->Brightness3Active
                         ? a->BrightnessMillinits
                         : (2000u + ((ULONG)brightness * 598000u + 50u) / 100u);
        return QcdxMillinitsToDbv(a, reqMnits, allowHbm, peakNitsOut);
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
                BOOLEAN drain = (targetHz < a->PhysicalRefreshRate);
                (VOID)QcdxPanelApplyRateLocked(a, targetHz, FALSE, drain);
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
            /*
             * If a mouse move or flip arrived during the ~15 ms step-down window while
             * a->LtpoActive was still FALSE, immediately recover to targetHz instead of
             * leaving the panel at 10 Hz until the next wakeup.
             */
            if (drain && a->LtpoActive && !a->Stopping && a->PanelOn) {
                ULONGLONG postNow = KeQueryInterruptTime();
                ULONGLONG postFlip = (ULONGLONG)InterlockedCompareExchange64(&a->LastFlipTime, 0, 0);
                BOOLEAN postWake = InterlockedExchange(&a->LtpoWakePending, 0) != 0;
                if (postWake || (postFlip && postNow >= postFlip && (postNow - postFlip) < delay100ns)) {
                    (VOID)QcdxPanelApplyRateLocked(a, targetHz, TRUE, FALSE);
                    if (nextWaitOut && targetHz > idleHz) {
                        ULONGLONG elapsed = (postFlip && postNow >= postFlip) ? (postNow - postFlip) : 0ULL;
                        ULONGLONG rem = (elapsed < delay100ns) ? (delay100ns - elapsed) : 500000ULL;
                        if (rem < 500000ULL) rem = 500000ULL;
                        *nextWaitOut = rem;
                    }
                }
            }
        }
    }
    KeReleaseMutex(&a->DisplayPowerLock, FALSE);
}

static VOID QcdxDisplaySyncPanelPowerLocked(QCDX_ADAPTER *a) {
    BOOLEAN wantOn = (a->AdapterOn && a->MonitorOn && !a->Target0VidPnOff) ? TRUE : FALSE;
    ULONG stateBits = (a->AdapterOn ? 1u : 0u) |
                      (a->MonitorOn ? 2u : 0u) |
                      (a->Target0VidPnOff ? 4u : 0u) |
                      (a->PanelOn ? 8u : 0u) |
                      (wantOn ? 16u : 0u) |
                      (a->PanelReady ? 32u : 0u);

    if (a->PanelOn != wantOn) {
        LARGE_INTEGER retryDelay;
        retryDelay.QuadPart = -100000LL; /* 10 ms */
        if (!wantOn) {
            /*
             * Pause new DPU commits and drain any in-flight TE flip FIRST (before any DSI I/O)
             * so MIPI DCS 0x28 (Display Off) never collides with an LTPO 10 Hz / 120 Hz frame.
             */
            a->PanelOn = FALSE;
            a->Visible = FALSE;
            KeMemoryBarrier();
            QcdxDpuPreparePanelOff(a);
            NTSTATUS clkSt = QcdxPanelStartClocksLocked(a);
            NTSTATUS pwrSt = clkSt;
            ULONG enableSleepIn = 0u;
            (VOID)QcdxReadServiceDwordParam(L"EnablePanelSleepIn", &enableSleepIn);
            BOOLEAN wantSleep = (enableSleepIn != 0u) ? TRUE : FALSE;
            if (NT_SUCCESS(clkSt)) {
                pwrSt = STATUS_DEVICE_BUSY;
                for (ULONG attempt = 0; attempt < 25u; attempt++) {
                    pwrSt = DadaPanelPowerEx(FALSE, wantSleep);
                    if (NT_SUCCESS(pwrSt)) break;
                    if (pwrSt != STATUS_DEVICE_BUSY && pwrSt != STATUS_IO_TIMEOUT) break;
                    KeDelayExecutionThread(KernelMode, FALSE, &retryDelay);
                    QcdxDpuPreparePanelOff(a);
                }
            }
            QcdxTraceRecord(a, 0xFCu, 0x00010000u | stateBits | (wantSleep ? 64u : 0u), (ULONG)clkSt, a->PhysicalRefreshRate, pwrSt);
            if (!NT_SUCCESS(pwrSt)) {
                a->PanelOn = TRUE;
                KeMemoryBarrier();
                InterlockedExchange(&a->PanelSyncPending, 1);
                QcdxWakeDisplay(a);
            } else {
                a->PanelSleeping = wantSleep;
                a->RefreshSynced = FALSE;
                a->LtpoActive = FALSE;
                a->PhysicalRefreshRate = a->RefreshRate ? a->RefreshRate : 120u;
                ULONG mdssGateLevel = 2u;
                (VOID)QcdxReadServiceDwordParam(L"EnableMdssGating", &mdssGateLevel);
                if (mdssGateLevel != 0u) {
                    QcdxPanelGateMdssLocked(a, mdssGateLevel);
                }
            }
        } else {
            BOOLEAN wasGdsc = a->MdssGdscCollapsed;
            if (!QcdxPanelUngateMdssLocked(a, wasGdsc)) {
                /* mmcx.lvl rail could not be restored; do not touch unpowered MDSS/DISP_CC/DPU
                 * MMIO. Leave PanelOn=FALSE so QcdxDisplayWorker retries after 250 ms. */
                QcdxWakeDisplay(a);
                return;
            }
            NTSTATUS clkSt = QcdxPanelStartClocksLocked(a);
            NTSTATUS pwrSt = clkSt;
            BOOLEAN wasSleeping = a->PanelSleeping;
            if (NT_SUCCESS(clkSt)) {
                pwrSt = STATUS_DEVICE_BUSY;
                for (ULONG attempt = 0; attempt < 20u; attempt++) {
                    pwrSt = DadaPanelPowerEx(TRUE, wasSleeping);
                    if (NT_SUCCESS(pwrSt)) break;
                    if (pwrSt != STATUS_DEVICE_BUSY && pwrSt != STATUS_IO_TIMEOUT) break;
                    KeDelayExecutionThread(KernelMode, FALSE, &retryDelay);
                }
            }
            if (NT_SUCCESS(pwrSt)) {
                a->PanelSleeping = FALSE;
            }
            QcdxTraceRecord(a, 0xFCu, 0x00020000u | stateBits | (wasSleeping ? 64u : 0u), (ULONG)clkSt, a->PhysicalRefreshRate, pwrSt);
            a->PanelOn = TRUE;
            a->Visible = TRUE;
            a->LtpoActive = FALSE;
            InterlockedExchange64(&a->LastFlipTime, (LONG64)KeQueryInterruptTime());
            if (NT_SUCCESS(pwrSt)) {
                (VOID)QcdxPanelEnsureReadyLocked(a);
                (VOID)QcdxPanelApplyStateLocked(a, a->Brightness, TRUE, TRUE);
                ULONG targetHz = DadaRateSupported(a->RefreshRate) ? a->RefreshRate : 120u;
                (VOID)QcdxPanelApplyRateLocked(a, targetHz, FALSE, FALSE);
                if (wasGdsc) {
                    QcdxDpuRestoreSnapshot(a);
                    KeMemoryBarrier();
                    InterlockedExchange(&a->MdssClocksGated, 0);
                }
                a->LastHdrLutActive = FALSE;
                a->LastHdrLutPeakNits = 0u;
                a->LastHdrLutColorGen = 0u;
                a->LastHdrLutOsGammaGen = 0u;
                if (a->HdrActive) {
                    ULONG refPeak = QcdxEffectiveHdrRefPeakNits(a);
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
            } else if (wasGdsc) {
                QcdxDpuRestoreSnapshot(a);
                KeMemoryBarrier();
                InterlockedExchange(&a->MdssClocksGated, 0);
            }
            KeMemoryBarrier();
            QcdxDpuNotifyPanelOn(a);
            InterlockedExchange(&a->FlipPending, 1);
            QcdxWakeDisplay(a);
            /* Now that mmcx.lvl, MDSS_CORE_GDSC, DSI, DPU, and panel are 100% restored,
             * clear DisplayGated and wake QcdxWorker asynchronously so DisplayPowerLock never
             * blocks on a synchronous HFI call. */
            InterlockedExchange(&a->Hardware.DisplayGated, 0);
            if (InterlockedCompareExchange(&a->GmuSlumbered, 0, 0) != 0 ||
                InterlockedCompareExchange(&a->Hardware.StandbyBwZero, 0, 0) != 0) {
                KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
            }
        }
    } else {
        a->Visible = wantOn;
    }
}

static VOID QcdxDisplaySetTarget0VidPnOff(QCDX_ADAPTER *a, BOOLEAN off) {
    if (!a || !a->DisplayActive || a->Stopping) return;
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    if (a->Target0VidPnOff == off) return;
    KeWaitForSingleObject(&a->DisplayPowerLock, Executive, KernelMode, FALSE, NULL);
    if (a->Target0VidPnOff != off) {
        a->Target0VidPnOff = off;
        QcdxDisplaySyncPanelPowerLocked(a);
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
    QcdxDisplaySyncPanelPowerLocked(a);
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
    if (!a || !a->DisplayActive || !a->PanelOn || !a->ColorConfig || a->Stopping || KeGetCurrentIrql() != PASSIVE_LEVEL) {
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
    QcdxDpuRefreshCursorColor(a);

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
    InterlockedExchange(&a->VsyncTypeMask, 0);
    InterlockedExchange(&a->FlipPending, 0);
    InterlockedExchange(&a->VirtDisplay.VsyncEnabled, 0);
    InterlockedExchange(&a->VirtDisplay.VsyncTypeMask, 0);
    InterlockedExchange(&a->VirtDisplay.Plane0Active, 0);
    QcdxPhysDpDisableStream(a);
    a->VirtDisplay.Connected = FALSE;
    a->VirtDisplay.Active = FALSE;
    a->VirtDisplay.Visible = FALSE;
    a->VirtDisplay.PhysDpMode = FALSE;
    if (a->Target0VidPnOff && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        KeWaitForSingleObject(&a->DisplayPowerLock, Executive, KernelMode, FALSE, NULL);
        a->Target0VidPnOff = FALSE;
        QcdxDisplaySyncPanelPowerLocked(a);
        KeReleaseMutex(&a->DisplayPowerLock, FALSE);
    }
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
    ULONG numChildren = (a->NumChildren >= 2u) ? 2u : 1u;
    if (bytes < (numChildren + 1u) * sizeof(*descriptors)) return STATUS_BUFFER_TOO_SMALL;
    RtlZeroMemory(descriptors, bytes);
    descriptors[0].ChildDeviceType = TypeVideoOutput;
    descriptors[0].ChildUid = 0u;
    descriptors[0].ChildCapabilities.HpdAwareness = HpdAwarenessAlwaysConnected;
    descriptors[0].ChildCapabilities.Type.VideoOutput.InterfaceTechnology = D3DKMDT_VOT_INTERNAL;
    if (numChildren >= 2u) {
        descriptors[1].ChildDeviceType = TypeVideoOutput;
        descriptors[1].ChildUid = 1u;
        descriptors[1].ChildCapabilities.HpdAwareness = HpdAwarenessInterruptible;
        descriptors[1].ChildCapabilities.Type.VideoOutput.InterfaceTechnology = D3DKMDT_VOT_DISPLAYPORT_EXTERNAL;
        descriptors[1].ChildCapabilities.Type.VideoOutput.MonitorOrientationAwareness = D3DKMDT_MOA_NONE;
        descriptors[1].ChildCapabilities.Type.VideoOutput.SupportsSdtvModes = FALSE;
    }
    return STATUS_SUCCESS;
}

NTSTATUS QcdxDisplayChildStatus(QCDX_ADAPTER *a, PDXGK_CHILD_STATUS status) {
    if (!a || !a->DisplayActive || !status) return STATUS_INVALID_PARAMETER;
    if (status->Type != StatusConnection) return STATUS_NOT_SUPPORTED;
    if (status->ChildUid == 0u) {
        status->HotPlug.Connected = TRUE;
        return STATUS_SUCCESS;
    }
    if (status->ChildUid == 1u && a->NumChildren >= 2u) {
        status->HotPlug.Connected = a->VirtDisplay.Connected ? TRUE : FALSE;
        return STATUS_SUCCESS;
    }
    return STATUS_INVALID_PARAMETER;
}

NTSTATUS QcdxDisplayDeviceDescriptor(QCDX_ADAPTER *a, ULONG child, PDXGK_DEVICE_DESCRIPTOR descriptor) {
    if (!a || !a->DisplayActive) return STATUS_MONITOR_NO_DESCRIPTOR;
    if (!descriptor || !descriptor->DescriptorBuffer || !descriptor->DescriptorLength) {
        return STATUS_INVALID_PARAMETER;
    }
    if (child == 1u && a->NumChildren >= 2u) {
        if (!a->VirtDisplay.Connected) return STATUS_MONITOR_NO_DESCRIPTOR;
        if (a->VirtDisplay.PhysDpMode && a->VirtDisplay.PhysEdidValid && a->VirtDisplay.PhysEdidLen >= 128u) {
            ULONG edidBytes = min(a->VirtDisplay.PhysEdidLen, (ULONG)sizeof(a->VirtDisplay.PhysEdid));
            if (descriptor->DescriptorOffset >= edidBytes) {
                return STATUS_MONITOR_NO_MORE_DESCRIPTOR_DATA;
            }
            ULONG copyBytes = min(descriptor->DescriptorLength, edidBytes - descriptor->DescriptorOffset);
            RtlCopyMemory(descriptor->DescriptorBuffer,
                          a->VirtDisplay.PhysEdid + descriptor->DescriptorOffset,
                          copyBytes);
            return STATUS_SUCCESS;
        }
        UCHAR virtEdid[256];
        QcdxBuildVirtEdid(a, virtEdid);
        if (descriptor->DescriptorOffset >= sizeof(virtEdid)) {
            return STATUS_MONITOR_NO_MORE_DESCRIPTOR_DATA;
        }
        ULONG copyBytes = min(descriptor->DescriptorLength, (ULONG)sizeof(virtEdid) - descriptor->DescriptorOffset);
        RtlCopyMemory(descriptor->DescriptorBuffer, virtEdid + descriptor->DescriptorOffset, copyBytes);
        return STATUS_SUCCESS;
    }
    if (child != 0u) {
        return STATUS_INVALID_PARAMETER;
    }
    /* Xiaomi 15 1200x2670 internal panel EDID (same verified block as dada_adreno) */
    static const UCHAR edid[256] = {
        0x00,0xff,0xff,0xff,0xff,0xff,0xff,0x00,0x61,0xa9,0x30,0x08,0x29,0x11,0x26,0x20,
        0x01,0x23,0x01,0x04,0xb5,0x07,0x0f,0x78,0x07,0x0f,0x91,0xae,0x52,0x43,0xb0,0x26,
        0x0f,0x50,0x54,0x00,0x00,0x00,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,
        0x01,0x01,0x01,0x01,0x01,0x01,0x88,0xa3,0xb0,0x40,0x40,0x6e,0x5a,0xa0,0x10,0x10,
        0x88,0x00,0x45,0x9a,0x00,0x00,0x00,0x1e,0xc4,0x51,0xb0,0x40,0x40,0x6e,0x5a,0xa0,
        0x10,0x10,0x88,0x00,0x45,0x9a,0x00,0x00,0x00,0x1e,0x00,0x00,0x00,0xfd,0x08,0x18,
        0x78,0x42,0x4d,0x2a,0x01,0x0a,0x20,0x20,0x20,0x20,0x20,0x20,0x00,0x00,0x00,0xfc,
        0x00,0x58,0x69,0x61,0x6f,0x6d,0x69,0x20,0x31,0x35,0x0a,0x20,0x20,0x20,0x01,0x2e,
        0x02,0x03,0x12,0x80,0xe3,0x05,0xc0,0x80,0xe6,0x06,0x07,0x01,0xa0,0x8b,0x12,0xe2,
        0x00,0xc0,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x6e
    };
    if (descriptor->DescriptorOffset >= sizeof(edid)) {
        return STATUS_MONITOR_NO_MORE_DESCRIPTOR_DATA;
    }
    ULONG copyBytes = min(descriptor->DescriptorLength, (ULONG)sizeof(edid) - descriptor->DescriptorOffset);
    RtlCopyMemory(descriptor->DescriptorBuffer, edid + descriptor->DescriptorOffset, copyBytes);
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxUpdateMonitorLinkInfo(HANDLE adapter, DXGKARG_UPDATEMONITORLINKINFO *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p) return STATUS_INVALID_PARAMETER;
    if (p->VideoPresentTargetId == 1u && a && a->NumChildren >= 2u) {
        p->MonitorLinkInfo.Capabilities.Value = 0;
        p->MonitorLinkInfo.DitheringSupport.Value = 0;
        if (a->EnableHdr10 != 0u) {
            p->MonitorLinkInfo.Capabilities.WideColorSpace = 1;
            p->MonitorLinkInfo.Capabilities.HighColorSpace = 1;
            p->MonitorLinkInfo.Capabilities.DynamicColorSpace = 1;
            p->MonitorLinkInfo.Capabilities.DynamicBitsPerColorChannel = 1;
            p->MonitorLinkInfo.DitheringSupport.Rgb = 0x06u; /* 8bpc | 10bpc */
        }
        return STATUS_SUCCESS;
    }
    if (p->VideoPresentTargetId != 0u) return STATUS_INVALID_PARAMETER;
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
    if (!p) return STATUS_INVALID_PARAMETER;
    if (p->TargetId == 1u && a && a->NumChildren >= 2u) {
        a->VirtDisplay.SdrWhiteLevelNits = p->SdrWhiteLevel;
        return STATUS_SUCCESS;
    }
    if (p->TargetId != 0u) return STATUS_INVALID_PARAMETER;
    if (a) {
        ULONG prevSdrWhite = a->SdrWhiteLevelNits;
        a->AdjustedColorimetry = p->AdjustedColorimetry;
        a->SdrWhiteLevelNits = p->SdrWhiteLevel;
        QcdxTraceRecord(a, 0xFAu, p->SdrWhiteLevel, p->AdjustedColorimetry.MaxLuminance,
                        p->AdjustedColorimetry.StandardColorimetryFlags.Value, STATUS_SUCCESS);
        if (a->HdrActive && !a->Stopping) {
            if (p->SdrWhiteLevel != prevSdrWhite) {
                QcdxDpuRefreshCursorColor(a);
            }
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
    if (!p) return STATUS_INVALID_PARAMETER;
    if (p->TargetId == 1u && a && a->NumChildren >= 2u) {
        return STATUS_SUCCESS;
    }
    if (p->TargetId != 0u) return STATUS_INVALID_PARAMETER;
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

static ULONG QcdxVsyncTypeBit(DXGK_INTERRUPT_TYPE type) {
    /*
     * Only accept VSync types we actually implement in QcdxNotifyVsync.
     * DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY3 is strictly for Hardware Flip Queue
     * (DXGK_MULTIPLANE_OVERLAY_VSYNC_INFO3); software flip-queue MPO3 uses OVERLAY2 (0xA).
     */
    if (type == DXGK_INTERRUPT_CRTC_VSYNC) return 1u;
    if (type == DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2) return 4u;
    return 0u;
}

static NTSTATUS QcdxUpdateVsyncControl(QCDX_ADAPTER *a, DXGK_INTERRUPT_TYPE type,
                                       BOOLEAN enable, ULONG callerTag) {
    ULONG bit = QcdxVsyncTypeBit(type);
    if (!bit) return STATUS_NOT_IMPLEMENTED;
    if (a && a->DisplayActive) {
        LONG newMask = 0;
        for (;;) {
            LONG cur = InterlockedCompareExchange(&a->VsyncTypeMask, 0, 0);
            LONG desired = enable ? (cur | (LONG)bit) : (cur & ~(LONG)bit);
            if (InterlockedCompareExchange(&a->VsyncTypeMask, desired, cur) == cur) {
                newMask = desired;
                break;
            }
        }
        BOOLEAN anyEnabled = (newMask != 0) ? TRUE : FALSE;
        LONG activeType = InterlockedCompareExchange(&a->VsyncInterruptType, 0, 0);
        if (a->MpoReportedCaps || (newMask & 4)) {
            activeType = (LONG)DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2;
            InterlockedExchange(&a->VsyncInterruptType, activeType);
        } else if (newMask & 1) {
            activeType = (LONG)DXGK_INTERRUPT_CRTC_VSYNC;
            InterlockedExchange(&a->VsyncInterruptType, activeType);
        }
        InterlockedExchange(&a->VsyncEnabled, anyEnabled ? 1 : 0);
        QcdxDpuEnableVsync(a, anyEnabled);
        QcdxWakeVsync(a);
        if (anyEnabled) QcdxWakeDisplay(a);
        InterlockedExchange(&a->MpoTraceBudget, 8);
        QcdxTraceRecord(a, 0xF3u,
                        ((callerTag & 0xFu) << 28) | ((enable ? 1u : 0u) << 16) | ((ULONG)type & 0xFFFFu),
                        (ULONG)newMask, (ULONG)activeType,
                        anyEnabled ? STATUS_SUCCESS : (NTSTATUS)1);
    }
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxControlInterrupt(HANDLE adapter, const DXGK_INTERRUPT_TYPE type, BOOLEAN enable) {
    return QcdxUpdateVsyncControl((QCDX_ADAPTER *)adapter, type, enable, 1u);
}

static NTSTATUS APIENTRY ControlInterrupt2(HANDLE adapter, const DXGKARG_CONTROLINTERRUPT2 interruptControl) {
    return QcdxUpdateVsyncControl((QCDX_ADAPTER *)adapter,
                                  interruptControl.InterruptType,
                                  interruptControl.InterruptState == DXGK_INTERRUPT_ENABLE,
                                  2u);
}

static NTSTATUS QcdxUpdateVirtVsyncControl(QCDX_ADAPTER *a, DXGK_INTERRUPT_TYPE type, BOOLEAN enable) {
    ULONG bit = QcdxVsyncTypeBit(type);
    if (!bit) return STATUS_NOT_IMPLEMENTED;
    if (a && a->DisplayActive && a->NumVidPnSources >= 2u) {
        LONG newMask = 0;
        for (;;) {
            LONG cur = InterlockedCompareExchange(&a->VirtDisplay.VsyncTypeMask, 0, 0);
            LONG desired = enable ? (cur | (LONG)bit) : (cur & ~(LONG)bit);
            if (InterlockedCompareExchange(&a->VirtDisplay.VsyncTypeMask, desired, cur) == cur) {
                newMask = desired;
                break;
            }
        }
        BOOLEAN anyEnabled = (newMask != 0) ? TRUE : FALSE;
        if (a->MpoReportedCaps || (newMask & 4)) {
            InterlockedExchange(&a->VirtDisplay.VsyncInterruptType,
                                (LONG)DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2);
        } else if (newMask & 1) {
            InterlockedExchange(&a->VirtDisplay.VsyncInterruptType, (LONG)DXGK_INTERRUPT_CRTC_VSYNC);
        }
        InterlockedExchange(&a->VirtDisplay.VsyncEnabled, anyEnabled ? 1 : 0);
        QcdxWakeVsync(a);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY ControlInterrupt3(HANDLE adapter, const DXGKARG_CONTROLINTERRUPT3 *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p) return STATUS_INVALID_PARAMETER;
    if (p->VidPnSourceId == 1u && a->NumVidPnSources >= 2u) {
        return QcdxUpdateVirtVsyncControl(a, p->InterruptType,
                                          (p->InterruptState == DXGK_INTERRUPT_ENABLE) ? TRUE : FALSE);
    }
    if (p->VidPnSourceId) return STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_SOURCE;
    return QcdxUpdateVsyncControl(a, p->InterruptType,
                                  (p->InterruptState == DXGK_INTERRUPT_ENABLE) ? TRUE : FALSE,
                                  3u);
}

static BOOLEAN QcdxNotifyVirtVsync(PVOID context) {
    QCDX_ADAPTER *a = context;
    DXGKARGCB_NOTIFY_INTERRUPT_DATA notification;
    RtlZeroMemory(&notification, sizeof(notification));
    LONG vsyncMask = InterlockedCompareExchange(&a->VirtDisplay.VsyncTypeMask, 0, 0);
    LONG vsyncType = InterlockedCompareExchange(&a->VirtDisplay.VsyncInterruptType, 0, 0);
    if (a->MpoReportedCaps ||
        (vsyncMask & 4) != 0 ||
        (vsyncMask == 0 && vsyncType == (LONG)DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2)) {
        DXGK_MULTIPLANE_OVERLAY_VSYNC_INFO2 plane0;
        RtlZeroMemory(&plane0, sizeof(plane0));
        UINT planeCount = 0u;
        if (InterlockedCompareExchange(&a->VirtDisplay.Plane0Active, 0, 0) != 0) {
            plane0.LayerIndex = 0u;
            plane0.PresentId = (ULONGLONG)ReadAcquire64(&a->VirtDisplay.PresentId);
            plane0.Flags.Value = 0u;
            planeCount = 1u;
        }
        notification.InterruptType = DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2;
        notification.Flags.ValidPhysicalAdapterMask = 1;
        notification.CrtcVsyncWithMultiPlaneOverlay2.VidPnTargetId = 1u;
        notification.CrtcVsyncWithMultiPlaneOverlay2.PhysicalAdapterMask = 1u;
        notification.CrtcVsyncWithMultiPlaneOverlay2.MultiPlaneOverlayVsyncInfoCount = planeCount;
        notification.CrtcVsyncWithMultiPlaneOverlay2.pMultiPlaneOverlayVsyncInfo = planeCount ? &plane0 : NULL;
        a->Dxgk.DxgkCbNotifyInterrupt(a->Dxgk.DeviceHandle, &notification);
        InterlockedIncrement64(&a->VirtDisplay.VsyncCount);
        InterlockedExchange(&a->SchedulerDpcPending, 1);
        return a->Dxgk.DxgkCbQueueDpc(a->Dxgk.DeviceHandle);
    }
    notification.InterruptType = DXGK_INTERRUPT_CRTC_VSYNC;
    notification.Flags.ValidPhysicalAdapterMask = 1;
    notification.CrtcVsync.VidPnTargetId = 1u;
    notification.CrtcVsync.PhysicalAdapterMask = 1;
    notification.CrtcVsync.PhysicalAddress.QuadPart = (LONGLONG)a->VirtDisplay.ScanoutAddress;
    a->Dxgk.DxgkCbNotifyInterrupt(a->Dxgk.DeviceHandle, &notification);
    InterlockedIncrement64(&a->VirtDisplay.VsyncCount);
    InterlockedExchange(&a->SchedulerDpcPending, 1);
    return a->Dxgk.DxgkCbQueueDpc(a->Dxgk.DeviceHandle);
}

BOOLEAN QcdxNotifyVsync(PVOID context) {
    QCDX_ADAPTER *a = context;
    DXGKARGCB_NOTIFY_INTERRUPT_DATA notification;
    RtlZeroMemory(&notification, sizeof(notification));
    LONG vsyncMask = InterlockedCompareExchange(&a->VsyncTypeMask, 0, 0);
    LONG vsyncType = InterlockedCompareExchange(&a->VsyncInterruptType, 0, 0);
    /*
     * Per WDDM 2.0+ MPO contract (confirmed in dxgkrnl!DdiControlInterrupt3 and
     * dxgmms2!VidSchiDoesVSyncMatchFlip): OS always passes DXGK_INTERRUPT_CRTC_VSYNC (3)
     * to ControlInterrupt3, but whenever the driver reported SupportMultiPlaneOverlay=TRUE,
     * its VSync ISR MUST notify DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2 (0xA).
     */
    if (a->MpoReportedCaps ||
        (vsyncMask & 4) != 0 ||
        (vsyncMask == 0 && vsyncType == (LONG)DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2)) {
        DXGK_MULTIPLANE_OVERLAY_VSYNC_INFO2 planes[QCDX_MAX_MPO_PLANES];
        RtlZeroMemory(planes, sizeof(planes));
        UINT planeCount = 0u;
        for (UINT li = 0u; li < QCDX_MAX_MPO_PLANES; li++) {
            if (InterlockedCompareExchange(&a->MpoPlaneActive[li], 0, 0) != 0) {
                planes[planeCount].LayerIndex = li;
                planes[planeCount].PresentId = (ULONGLONG)ReadAcquire64(&a->MpoPresentId[li]);
                planes[planeCount].Flags.Value = 0u;
                planeCount++;
            }
        }
        notification.InterruptType = DXGK_INTERRUPT_CRTC_VSYNC_WITH_MULTIPLANE_OVERLAY2;
        notification.Flags.ValidPhysicalAdapterMask = 1;
        notification.CrtcVsyncWithMultiPlaneOverlay2.VidPnTargetId = 0u;
        notification.CrtcVsyncWithMultiPlaneOverlay2.PhysicalAdapterMask = 1u;
        notification.CrtcVsyncWithMultiPlaneOverlay2.MultiPlaneOverlayVsyncInfoCount = planeCount;
        notification.CrtcVsyncWithMultiPlaneOverlay2.pMultiPlaneOverlayVsyncInfo = planeCount ? planes : NULL;
        a->Dxgk.DxgkCbNotifyInterrupt(a->Dxgk.DeviceHandle, &notification);
        InterlockedIncrement(&a->VsyncNotifyCount);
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
    InterlockedIncrement(&a->VsyncNotifyCount);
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

    ULONGLONG nextVsync0 = 0;
    ULONGLONG nextVsync1 = 0;
    BOOLEAN timerArmed = FALSE;

    for (;;) {
        if (a->Stopping) break;
        BOOLEAN active0 = a->DisplayActive && !QcdxDpuEnabled(a) && a->VsyncEnabled && !a->Stopping;
        BOOLEAN active1 = a->DisplayActive && (a->NumVidPnSources >= 2u) &&
                          a->VirtDisplay.Connected && a->VirtDisplay.Active &&
                          (InterlockedCompareExchange(&a->VirtDisplay.VsyncEnabled, 0, 0) != 0) &&
                          !a->Stopping;
        if (!active0 && !active1) {
            if (timer && timerArmed) {
                ExCancelTimer(timer, NULL);
                timerArmed = FALSE;
            }
            nextVsync0 = 0;
            nextVsync1 = 0;
            KeWaitForSingleObject(&a->VsyncWake, Executive, KernelMode, FALSE, NULL);
            continue;
        }

        ULONGLONG now = KeQueryInterruptTime();
        ULONGLONG period0 = 0, period1 = 0;
        if (active0) {
            ULONG hz0 = a->RefreshRate ? a->RefreshRate : 60u;
            period0 = (10000000ULL + hz0 / 2u) / hz0;
            if (!nextVsync0 || nextVsync0 > now + period0) nextVsync0 = now + period0;
        } else {
            nextVsync0 = 0;
        }
        if (active1) {
            ULONG hz1 = a->VirtDisplay.RefreshRate ? a->VirtDisplay.RefreshRate : 120u;
            period1 = (10000000ULL + hz1 / 2u) / hz1;
            if (!nextVsync1 || nextVsync1 > now + period1) nextVsync1 = now + period1;
        } else {
            nextVsync1 = 0;
        }

        ULONGLONG earliest = 0;
        if (active0) earliest = nextVsync0;
        if (active1 && (!earliest || nextVsync1 < earliest)) earliest = nextVsync1;

        if (now < earliest) {
            ULONGLONG toVsync = earliest - now;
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
            if (now < earliest) {
                continue;
            }
        }

        timerArmed = FALSE;
        if (active0 && now >= nextVsync0) {
            nextVsync0 += period0;
            if (nextVsync0 <= now) nextVsync0 = now + period0;
            if (a->DisplayActive && !QcdxDpuEnabled(a) && a->VsyncEnabled &&
                a->ScanoutPitch && !a->Stopping) {
                BOOLEAN result = FALSE;
                NTSTATUS status = a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, QcdxNotifyVsync, a, 0, &result);
                if (!NT_SUCCESS(status)) InterlockedExchange(&a->Failed, status);
            }
        }
        if (active1 && now >= nextVsync1) {
            nextVsync1 += period1;
            if (nextVsync1 <= now) nextVsync1 = now + period1;
            if (a->DisplayActive && a->VirtDisplay.Connected && a->VirtDisplay.Active &&
                InterlockedCompareExchange(&a->VirtDisplay.VsyncEnabled, 0, 0) != 0 && !a->Stopping) {
                BOOLEAN result = FALSE;
                (VOID)a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, QcdxNotifyVirtVsync, a, 0, &result);
            }
        }
    }

    if (timer) {
        ExDeleteTimer(timer, TRUE, TRUE, NULL);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static BOOLEAN QcdxQueryRegQword(HANDLE key, PCWSTR nameStr, PULONGLONG outVal) {
    UNICODE_STRING name;
    RtlInitUnicodeString(&name, nameStr);
    union {
        KEY_VALUE_PARTIAL_INFORMATION info;
        UCHAR bytes[FIELD_OFFSET(KEY_VALUE_PARTIAL_INFORMATION, Data) + sizeof(ULONGLONG)];
    } val;
    ULONG len = 0;
    if (NT_SUCCESS(ZwQueryValueKey(key, &name, KeyValuePartialInformation, &val, sizeof(val), &len)) &&
        val.info.Type == REG_QWORD && val.info.DataLength == sizeof(ULONGLONG)) {
        RtlCopyMemory(outVal, val.info.Data, sizeof(ULONGLONG));
        return TRUE;
    }
    return FALSE;
}

static BOOLEAN QcdxQueryRegDword(HANDLE key, PCWSTR nameStr, PULONG outVal) {
    UNICODE_STRING name;
    RtlInitUnicodeString(&name, nameStr);
    union {
        KEY_VALUE_PARTIAL_INFORMATION info;
        UCHAR bytes[FIELD_OFFSET(KEY_VALUE_PARTIAL_INFORMATION, Data) + sizeof(ULONG)];
    } val;
    ULONG len = 0;
    if (NT_SUCCESS(ZwQueryValueKey(key, &name, KeyValuePartialInformation, &val, sizeof(val), &len)) &&
        val.info.Type == REG_DWORD && val.info.DataLength == sizeof(ULONG)) {
        RtlCopyMemory(outVal, val.info.Data, sizeof(ULONG));
        return TRUE;
    }
    return FALSE;
}

/*
 * With SupportSmoothRotation = TRUE + DriverRotation = TRUE, Windows 11 Settings /
 * auto-rotate rotates DWM in-place without calling SetTimingsFromVidPn or
 * UpdateActiveVidPnPresentPath, but immediately updates the active configuration's
 * Rotation DWORD under GraphicsDrivers\Configuration\<ActiveKey>\00\00.
 * Keeping that leaf HANDLE cached on the single-threaded DisplayWorker makes each
 * check a ~2 us ZwQueryValueKey with zero polling when no hardware cursor is visible.
 */
static VOID QcdxSyncRotationFromRegistry(QCDX_ADAPTER *a, BOOLEAN forceRescan) {
    if (!a || a->Stopping || KeGetCurrentIrql() != PASSIVE_LEVEL) return;

    if (forceRescan && a->RotRegKey) {
        ZwClose(a->RotRegKey);
        a->RotRegKey = NULL;
    }

    if (!a->RotRegKey) {
        UNICODE_STRING cfgPath;
        RtlInitUnicodeString(&cfgPath, L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Control\\GraphicsDrivers\\Configuration");
        OBJECT_ATTRIBUTES cfgAttr;
        InitializeObjectAttributes(&cfgAttr, &cfgPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
        HANDLE cfgKey = NULL;
        if (!NT_SUCCESS(ZwOpenKey(&cfgKey, KEY_READ, &cfgAttr))) return;

        HANDLE bestLeaf = NULL;
        ULONGLONG bestTs = 0ULL;
        UNICODE_STRING leafRel;
        RtlInitUnicodeString(&leafRel, L"00\\00");
        union {
            KEY_BASIC_INFORMATION info;
            UCHAR bytes[FIELD_OFFSET(KEY_BASIC_INFORMATION, Name) + 256 * sizeof(WCHAR)];
        } keyBuf;

        for (ULONG idx = 0; idx < 64u; idx++) {
            ULONG resLen = 0;
            NTSTATUS st = ZwEnumerateKey(cfgKey, idx, KeyBasicInformation, &keyBuf, sizeof(keyBuf), &resLen);
            if (!NT_SUCCESS(st)) break;
            if (!keyBuf.info.NameLength || keyBuf.info.NameLength > 256u * sizeof(WCHAR)) continue;

            UNICODE_STRING subName;
            subName.Buffer = keyBuf.info.Name;
            subName.Length = (USHORT)keyBuf.info.NameLength;
            subName.MaximumLength = (USHORT)keyBuf.info.NameLength;
            /* Ignore multi-monitor (+ / *) configuration keys when Target 1 is disconnected */
            if (!a->VirtDisplay.Connected) {
                BOOLEAN isMulti = FALSE;
                ULONG wchars = keyBuf.info.NameLength / sizeof(WCHAR);
                for (ULONG ci = 0u; ci < wchars; ci++) {
                    if (keyBuf.info.Name[ci] == L'+' || keyBuf.info.Name[ci] == L'*') {
                        isMulti = TRUE;
                        break;
                    }
                }
                if (isMulti) continue;
            }
            OBJECT_ATTRIBUTES subAttr;
            InitializeObjectAttributes(&subAttr, &subName, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, cfgKey, NULL);
            HANDLE subKey = NULL;
            if (!NT_SUCCESS(ZwOpenKey(&subKey, KEY_READ, &subAttr))) continue;

            ULONGLONG ts = 0ULL;
            BOOLEAN hasTs = QcdxQueryRegQword(subKey, L"Timestamp", &ts);
            if (hasTs && (!bestLeaf || ts >= bestTs)) {
                OBJECT_ATTRIBUTES leafAttr;
                InitializeObjectAttributes(&leafAttr, &leafRel, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, subKey, NULL);
                HANDLE leafKey = NULL;
                if (NT_SUCCESS(ZwOpenKey(&leafKey, KEY_READ, &leafAttr))) {
                    ULONG rotVal = 0u;
                    if (QcdxQueryRegDword(leafKey, L"Rotation", &rotVal) &&
                        rotVal >= (ULONG)D3DKMDT_VPPR_IDENTITY &&
                        rotVal <= (ULONG)D3DKMDT_VPPR_ROTATE270) {
                        if (bestLeaf) ZwClose(bestLeaf);
                        bestLeaf = leafKey;
                        bestTs = ts;
                    } else {
                        ZwClose(leafKey);
                    }
                }
            }
            ZwClose(subKey);
        }
        ZwClose(cfgKey);
        a->RotRegKey = bestLeaf;
    }

    if (a->RotRegKey) {
        ULONG rotVal = 0u;
        if (QcdxQueryRegDword(a->RotRegKey, L"Rotation", &rotVal)) {
            if (rotVal >= (ULONG)D3DKMDT_VPPR_IDENTITY &&
                rotVal <= (ULONG)D3DKMDT_VPPR_ROTATE270 &&
                rotVal != a->VidPnRotation) {
                a->VidPnRotation = rotVal;
                if (a->EnableHwCursor != 0u) {
                    QcdxDpuRefreshCursorColor(a);
                }
            }
        } else {
            ZwClose(a->RotRegKey);
            a->RotRegKey = NULL;
        }
    }
}

static VOID QcdxPhysDpHotplugTick(QCDX_ADAPTER *a, ULONGLONG *nextWaitOut) {
    if (nextWaitOut) *nextWaitOut = 0ULL;
    if (!a || !a->DisplayActive || a->NumChildren < 2u || a->Stopping || !QcdxDpuEnabled(a) ||
        (!a->PanelOn && !a->VirtDisplay.PhysDpMode)) {
        return;
    }

    const ULONGLONG kPollInterval = 15000000ULL; /* 1.5 s */
    ULONGLONG now = KeQueryInterruptTime();
    if (a->VirtDisplay.LastDpPollTime && now >= a->VirtDisplay.LastDpPollTime &&
        (now - a->VirtDisplay.LastDpPollTime) < kPollInterval) {
        if (nextWaitOut) {
            *nextWaitOut = kPollInterval - (now - a->VirtDisplay.LastDpPollTime);
        }
        return;
    }
    a->VirtDisplay.LastDpPollTime = now;
    if (nextWaitOut) *nextWaitOut = kPollInterval;

    QCDX_DADA_DP_VIDEO_REQ req;
    QCDX_DADA_DP_VIDEO_REP rep;
    RtlZeroMemory(&req, sizeof(req));
    req.Op = QCDX_DP_VID_OP_STATUS;
    NTSTATUS st = QcdxCallDadaPowerDpVideo(&req, &rep);
    if (!NT_SUCCESS(st) || !rep.Ok) {
        return;
    }

    /* 1. Automatic Hot-Unplug: cable detached or downstream HDMI/DP sink lost */
    if (a->VirtDisplay.PhysDpMode && a->VirtDisplay.Connected) {
        BOOLEAN unplugged = (rep.CcOrient == 0u) ||
                            (!rep.Connected) ||
                            (a->VirtDisplay.PhysDpActive && !rep.VideoActive);
        if (unplugged) {
            QcdxTraceRecord(a, 0xDEu, 3u, rep.CcOrient,
                            ((rep.Connected & 1u) << 1) | (rep.VideoActive & 1u),
                            STATUS_SUCCESS);
            QcdxPhysDpDisableStream(a);
            a->VirtDisplay.PhysDpMode = FALSE;
            a->VirtDisplay.Connected = FALSE;
            a->VirtDisplay.Active = FALSE;
            a->VirtDisplay.Visible = FALSE;
            a->VirtDisplay.PhysModeCount = 0u;
            a->VirtDisplay.CableProbePending = FALSE;
            a->VirtDisplay.LastSeenCcOrient = rep.CcOrient;
            InterlockedExchange(&a->VirtDisplay.Plane0Active, 0);
            QcdxWakeVsync(a);
            QcdxDisplaySetTarget0VidPnOff(a, FALSE);
            if (a->Dxgk.DxgkCbIndicateChildStatus) {
                DXGK_CHILD_STATUS offSt;
                RtlZeroMemory(&offSt, sizeof(offSt));
                offSt.Type = StatusConnection;
                offSt.ChildUid = 1u;
                offSt.HotPlug.Connected = FALSE;
                (VOID)a->Dxgk.DxgkCbIndicateChildStatus(a->Dxgk.DeviceHandle, &offSt);
            }
        }
        return;
    }

    /* 2. Automatic Hot-Plug when Target 1 is currently disconnected (never overrides Virtual Display) */
    if (!a->VirtDisplay.Connected) {
        if (rep.CcOrient == 0u) {
            a->VirtDisplay.LastSeenCcOrient = 0u;
            a->VirtDisplay.CableProbePending = FALSE;
            return;
        }
        BOOLEAN bootReady = (!a->VirtDisplay.PhysDpAutoProbed &&
                             a->DisplayStartTime && now >= a->DisplayStartTime &&
                             (now - a->DisplayStartTime) >= 30000000ULL);
        BOOLEAN freshAttach = (a->VirtDisplay.LastSeenCcOrient == 0u);
        if (bootReady) {
            a->VirtDisplay.PhysDpAutoProbed = TRUE;
            a->VirtDisplay.LastSeenCcOrient = rep.CcOrient;
            a->VirtDisplay.CableProbePending = FALSE;
            (VOID)QcdxPhysDpProbeAndConnect(a, TRUE);
        } else if (freshAttach) {
            a->VirtDisplay.LastSeenCcOrient = rep.CcOrient;
            a->VirtDisplay.CableAttachTime = now;
            a->VirtDisplay.CableProbePending = TRUE;
        } else if (a->VirtDisplay.CableProbePending &&
                   now >= a->VirtDisplay.CableAttachTime &&
                   (now - a->VirtDisplay.CableAttachTime) >= 15000000ULL) {
            a->VirtDisplay.CableProbePending = FALSE;
            (VOID)QcdxPhysDpProbeAndConnect(a, TRUE);
        }
    }
}

VOID QcdxDisplayWorker(PVOID context) {
    QCDX_ADAPTER *a = context;
    KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY - 2);
    PEX_TIMER paceTimer = ExAllocateTimer(QcdxScanoutTimerCallback, a, EX_TIMER_HIGH_RESOLUTION);
    EXT_SET_PARAMETERS params;
    ExInitializeSetTimerParameters(&params);
    params.NoWakeTolerance = 0;

    ULONGLONG nextCopy = 0;
    ULONGLONG lastPanelSyncRetry = 0;
    ULONG panelRetryCount = 0;
    BOOLEAN timerArmed = FALSE;

    for (;;) {
        if (a->Stopping) break;
        /* Kick DPU timer first on flip wakeup before slower background ticks */
        QcdxDpuWork(a);
        ULONGLONG panelRetryWait = 0ULL;
        if (a->DisplayActive) {
            BOOLEAN wantOn = (a->AdapterOn && a->MonitorOn && !a->Target0VidPnOff) ? TRUE : FALSE;
            if (a->PanelOn != wantOn) {
                ULONGLONG nowPwr = KeQueryInterruptTime();
                if (panelRetryCount < 10u &&
                    (!lastPanelSyncRetry || nowPwr >= lastPanelSyncRetry + 2500000ULL)) {
                    lastPanelSyncRetry = nowPwr;
                    panelRetryCount++;
                    KeWaitForSingleObject(&a->DisplayPowerLock, Executive, KernelMode, FALSE, NULL);
                    QcdxDisplaySyncPanelPowerLocked(a);
                    KeReleaseMutex(&a->DisplayPowerLock, FALSE);
                    if (a->Stopping) break;
                }
                if (a->PanelOn != wantOn && panelRetryCount < 10u) {
                    panelRetryWait = 2500000ULL; /* 250 ms */
                }
            } else {
                panelRetryCount = 0;
                lastPanelSyncRetry = 0;
            }
        }
        ULONGLONG ltpoWait = 0ULL;
        QcdxDisplayLtpoTick(a, &ltpoWait);
        if (a->Stopping) break;
        ULONGLONG colorWait = 0ULL;
        QcdxColorPoll(a, &colorWait);
        if (a->Stopping) break;
        if (a->DisplayActive && a->EnableHwCursor != 0u && a->CursorRotMode != 2u &&
            a->PanelOn && a->Visible && QcdxDpuEnabled(a)) {
            BOOLEAN rescan = (InterlockedExchange(&a->RotRescanPending, 0) != 0);
            BOOLEAN pending = (InterlockedExchange(&a->RotSyncPending, 0) != 0);
            BOOLEAN curVis = QcdxDpuIsCursorVisible(a);
            /*
             * Piggyback the ~2 us cached-handle Rotation read onto existing DisplayWorker
             * wakeups (SetPointerShape, VidPN changes, LTPO wake, or QcdxColorPoll's
             * existing 250ms/500ms tick) with ZERO extra timers and ZERO ZwNotifyChangeKey.
             */
            if (rescan || pending || curVis) {
                QcdxSyncRotationFromRegistry(a, rescan);
            }
        }
        if (InterlockedExchange(&a->HdrSyncPending, 0) != 0) {
            QcdxApplyHdrColorState(a);
            if (a->Stopping) break;
        }
        ULONGLONG dpWait = 0ULL;
        QcdxPhysDpHotplugTick(a, &dpWait);
        if (a->Stopping) break;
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
        if (panelRetryWait > 0ULL && (!idleWait || panelRetryWait < idleWait)) {
            idleWait = panelRetryWait;
        }
        if (colorWait > 0ULL && (!idleWait || colorWait < idleWait)) {
            idleWait = colorWait;
        }
        if (dpWait > 0ULL && (!idleWait || dpWait < idleWait)) {
            idleWait = dpWait;
        }
        if (idleWait > 0ULL) {
            LARGE_INTEGER timeout;
            timeout.QuadPart = -(LONGLONG)idleWait;
            KeWaitForSingleObject(&a->DisplayWake, Executive, KernelMode, FALSE, &timeout);
        } else {
            KeWaitForSingleObject(&a->DisplayWake, Executive, KernelMode, FALSE, NULL);
        }
    }

    if (a->RotRegKey) {
        ZwClose(a->RotRegKey);
        a->RotRegKey = NULL;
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
                            QcdxDisplayFormatSupported(a, pinned->Format.Graphics.PixelFormat);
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
        D3DDDIFMT_A16B16G16R16F,
    };
    ULONG fmtCount = (a->EnableHdr10 != 0u && a->EnableHdrFp16 != 0u)
                     ? RTL_NUMBER_OF(formats)
                     : (RTL_NUMBER_OF(formats) - 1u);
    for (ULONG k = 0; k < fmtCount; k++) {
        D3DKMDT_VIDPN_SOURCE_MODE *m = NULL;
        status = i->pfnCreateNewModeInfo(set, &m);
        if (!NT_SUCCESS(status)) break;
        ULONG bpp = (formats[k] == D3DDDIFMT_A16B16G16R16F) ? 8u : 4u;
        m->Type = D3DKMDT_RMT_GRAPHICS;
        m->Format.Graphics.PrimSurfSize.cx = a->DisplayInfo.Width;
        m->Format.Graphics.PrimSurfSize.cy = a->DisplayInfo.Height;
        m->Format.Graphics.VisibleRegionSize = m->Format.Graphics.PrimSurfSize;
        m->Format.Graphics.Stride = (a->DisplayInfo.Width * bpp + 255u) & ~255u;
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

    NTSTATUS drrStatus = STATUS_NOT_SUPPORTED;
    for (ULONG n = 0; NT_SUCCESS(status) && n < DADA_RATE_COUNT; n++) {
        D3DKMDT_VIDPN_TARGET_MODE *m = NULL;
        status = i->pfnCreateNewModeInfo(set, &m);
        if (!NT_SUCCESS(status)) break;
        D3DKMDT_MODE_PREFERENCE pref = (QcdxSupportedRates[n] == 120u)
                                       ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;
        /* Preserve factory-initialized MinimumVSyncFreq tail on V1 VidPnInterface (avoids 0x113/7). */
        DadaInitializeTargetModeV1(m, QcdxDisplaySignalForRate(a, QcdxSupportedRates[n]), pref);
        m->WireFormatAndPreference.Rgb = 0x07u; /* 6/8/10 bpc */
        BOOLEAN tryDrr = (isV2 && a->EnableLtpoVrr != 0u && QcdxSupportedRates[n] == 120u) ? TRUE : FALSE;
        if (isV2) {
            if (tryDrr) {
                /*
                 * Expose 60..120 Hz MinimumVSyncFreq directly on the Preferred 120 Hz target mode
                 * (dxgkrnl DMMVIDPNTARGETMODE::Init sets HasMinimumVSyncFreq=1, Min=60, Max=120).
                 * Adding a separate static 120 Hz Preferred mode shadowed the DRR mode and kept
                 * Windows 11 Settings' Dynamic Refresh Rate toggle disabled.
                 */
                m->MinimumVSyncFreq.Numerator = 60u;
                m->MinimumVSyncFreq.Denominator = 1u;
            } else {
                m->MinimumVSyncFreq.Numerator = D3DKMDT_FREQUENCY_NOTSPECIFIED;
                m->MinimumVSyncFreq.Denominator = D3DKMDT_FREQUENCY_NOTSPECIFIED;
            }
        }
        status = i->pfnAddMode(set, m);
        if (tryDrr) {
            drrStatus = status;
            if (!NT_SUCCESS(status) && status != STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET) {
                /* Safe fallback to static 120 Hz so boot can never stall if OS rejects DRR range. */
                m->MinimumVSyncFreq.Numerator = D3DKMDT_FREQUENCY_NOTSPECIFIED;
                m->MinimumVSyncFreq.Denominator = D3DKMDT_FREQUENCY_NOTSPECIFIED;
                status = i->pfnAddMode(set, m);
            }
        }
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
    NTSTATUS staticStatus = status;
    if (NT_SUCCESS(status)) status = v->pfnAssignTargetModeSet(h, 0, set);
    if (!NT_SUCCESS(status)) v->pfnReleaseTargetModeSet(h, set);
    if (a->EnableLtpoVrr != 0u) {
        QcdxTraceRecord(a, 0xF7u, 0xD0010000u | (isV2 ? 2u : 1u),
                        (ULONG)staticStatus, (ULONG)drrStatus, status);
    }
    return status;
}

static NTSTATUS VirtSourceModes(QCDX_ADAPTER *a, D3DKMDT_HVIDPN h, const DXGK_VIDPN_INTERFACE *v) {
    D3DKMDT_HVIDPNSOURCEMODESET set;
    const DXGK_VIDPNSOURCEMODESET_INTERFACE *i;
    NTSTATUS acquired = v->pfnAcquireSourceModeSet(h, 1u, &set, &i);
    if (NT_SUCCESS(acquired)) {
        const D3DKMDT_VIDPN_SOURCE_MODE *pinned = NULL;
        NTSTATUS pinnedStatus = i->pfnAcquirePinnedModeInfo(set, &pinned);
        if (NT_SUCCESS(pinnedStatus) && pinned) {
            BOOLEAN valid = pinned->Type == D3DKMDT_RMT_GRAPHICS &&
                            QcdxVirtResSupported(a, pinned->Format.Graphics.PrimSurfSize.cx,
                                                 pinned->Format.Graphics.PrimSurfSize.cy) &&
                            QcdxDisplayFormatSupported(a, pinned->Format.Graphics.PixelFormat);
            i->pfnReleaseModeInfo(set, pinned);
            v->pfnReleaseSourceModeSet(h, set);
            return valid ? STATUS_SUCCESS : STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_SOURCE_MODE;
        }
        v->pfnReleaseSourceModeSet(h, set);
        if (!NT_SUCCESS(pinnedStatus) && pinnedStatus != STATUS_GRAPHICS_MODE_NOT_PINNED) return pinnedStatus;
    }

    NTSTATUS status = v->pfnCreateNewSourceModeSet(h, 1u, &set, &i);
    if (!NT_SUCCESS(status)) return status;

    static const D3DDDIFORMAT formats[] = {
        D3DDDIFMT_A8R8G8B8,
        D3DDDIFMT_X8R8G8B8,
        D3DDDIFMT_A8B8G8R8,
        D3DDDIFMT_X8B8G8R8,
        D3DDDIFMT_A2B10G10R10,
        D3DDDIFMT_A16B16G16R16F,
    };
    ULONG fmtCount = (a->EnableHdr10 != 0u && a->EnableHdrFp16 != 0u)
                     ? RTL_NUMBER_OF(formats)
                     : (RTL_NUMBER_OF(formats) - 1u);

    BOOLEAN physDp = (a->VirtDisplay.PhysDpMode && a->VirtDisplay.PhysModeCount > 0u);
    BOOLEAN hasCustom = !physDp && QcdxVirtHasCustomMode(a);
    ULONG totalRes = physDp ? min(a->VirtDisplay.PhysModeCount, QCDX_MAX_PHYS_DP_MODES)
                            : (RTL_NUMBER_OF(QcdxVirtModes) + (hasCustom ? 1u : 0u));
    for (ULONG r = 0u; NT_SUCCESS(status) && r < totalRes; r++) {
        ULONG rw, rh;
        if (physDp) {
            rw = a->VirtDisplay.PhysModes[r].HActive;
            rh = a->VirtDisplay.PhysModes[r].VActive;
            BOOLEAN dup = FALSE;
            for (ULONG prev = 0u; prev < r; prev++) {
                if (a->VirtDisplay.PhysModes[prev].HActive == rw &&
                    a->VirtDisplay.PhysModes[prev].VActive == rh) {
                    dup = TRUE;
                    break;
                }
            }
            if (dup) continue;
        } else if (hasCustom && r == 0u) {
            rw = a->VirtDisplay.CustomWidth;
            rh = a->VirtDisplay.CustomHeight;
        } else {
            ULONG idx = hasCustom ? (r - 1u) : r;
            rw = QcdxVirtModes[idx].Width;
            rh = QcdxVirtModes[idx].Height;
            /* Deduplicate identical resolutions across 60/120 Hz entries */
            BOOLEAN dup = (hasCustom && rw == a->VirtDisplay.CustomWidth && rh == a->VirtDisplay.CustomHeight);
            for (ULONG prev = 0u; !dup && prev < idx; prev++) {
                if (QcdxVirtModes[prev].Width == rw && QcdxVirtModes[prev].Height == rh) dup = TRUE;
            }
            if (dup) continue;
        }
        for (ULONG k = 0u; NT_SUCCESS(status) && k < fmtCount; k++) {
            D3DKMDT_VIDPN_SOURCE_MODE *m = NULL;
            status = i->pfnCreateNewModeInfo(set, &m);
            if (!NT_SUCCESS(status)) break;
            ULONG bpp = (formats[k] == D3DDDIFMT_A16B16G16R16F) ? 8u : 4u;
            m->Type = D3DKMDT_RMT_GRAPHICS;
            m->Format.Graphics.PrimSurfSize.cx = rw;
            m->Format.Graphics.PrimSurfSize.cy = rh;
            m->Format.Graphics.VisibleRegionSize = m->Format.Graphics.PrimSurfSize;
            m->Format.Graphics.Stride = (rw * bpp + 255u) & ~255u;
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
    }
    if (NT_SUCCESS(status)) status = v->pfnAssignSourceModeSet(h, 1u, set);
    if (!NT_SUCCESS(status)) v->pfnReleaseSourceModeSet(h, set);
    return status;
}

static NTSTATUS VirtTargetModes(QCDX_ADAPTER *a, D3DKMDT_HVIDPN h, const DXGK_VIDPN_INTERFACE *v, BOOLEAN isV2) {
    D3DKMDT_HVIDPNTARGETMODESET set;
    const DXGK_VIDPNTARGETMODESET_INTERFACE *i;
    NTSTATUS acquired = v->pfnAcquireTargetModeSet(h, 1u, &set, &i);
    if (NT_SUCCESS(acquired)) {
        const D3DKMDT_VIDPN_TARGET_MODE *pinned = NULL;
        NTSTATUS pinnedStatus = i->pfnAcquirePinnedModeInfo(set, &pinned);
        if (NT_SUCCESS(pinnedStatus) && pinned) {
            ULONG hz = QcdxVirtMatchRate(a, &pinned->VideoSignalInfo);
            i->pfnReleaseModeInfo(set, pinned);
            v->pfnReleaseTargetModeSet(h, set);
            return (hz != 0u) ? STATUS_SUCCESS : STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_TARGET_MODE;
        }
        v->pfnReleaseTargetModeSet(h, set);
        if (!NT_SUCCESS(pinnedStatus) && pinnedStatus != STATUS_GRAPHICS_MODE_NOT_PINNED) return pinnedStatus;
    }

    NTSTATUS status = v->pfnCreateNewTargetModeSet(h, 1u, &set, &i);
    if (!NT_SUCCESS(status)) return status;

    BOOLEAN physDp = (a->VirtDisplay.PhysDpMode && a->VirtDisplay.PhysModeCount > 0u);
    BOOLEAN hasCustom = !physDp && QcdxVirtHasCustomMode(a);
    ULONG totalModes = physDp ? min(a->VirtDisplay.PhysModeCount, QCDX_MAX_PHYS_DP_MODES)
                              : (RTL_NUMBER_OF(QcdxVirtModes) + (hasCustom ? 1u : 0u));
    for (ULONG n = 0u; NT_SUCCESS(status) && n < totalModes; n++) {
        ULONG mw, mh, mhz;
        D3DKMDT_MODE_PREFERENCE pref;
        BOOLEAN useExactPhys = FALSE;
        const QCDX_DPU_DP_TIMING *physEntry = NULL;
        if (physDp) {
            physEntry = &a->VirtDisplay.PhysModes[n];
            mw = physEntry->HActive;
            mh = physEntry->VActive;
            mhz = physEntry->RefreshHz ? physEntry->RefreshHz : 60u;
            pref = (n == 0u) ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;
            useExactPhys = TRUE;
        } else if (hasCustom && n == 0u) {
            mw = a->VirtDisplay.CustomWidth;
            mh = a->VirtDisplay.CustomHeight;
            mhz = a->VirtDisplay.CustomHz;
            pref = D3DKMDT_MP_PREFERRED;
        } else {
            ULONG idx = hasCustom ? (n - 1u) : n;
            mw = QcdxVirtModes[idx].Width;
            mh = QcdxVirtModes[idx].Height;
            mhz = QcdxVirtModes[idx].RefreshHz;
            pref = (!hasCustom && idx == 0u) ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;
        }
        D3DKMDT_VIDPN_TARGET_MODE *m = NULL;
        status = i->pfnCreateNewModeInfo(set, &m);
        if (!NT_SUCCESS(status)) break;
        DadaInitializeTargetModeV1(m,
                                   (useExactPhys && physEntry) ? QcdxPhysDpSignalForTiming(physEntry)
                                                               : QcdxVirtSignalForMode(mw, mh, mhz),
                                   pref);
        m->WireFormatAndPreference.Rgb = 0x07u; /* 6/8/10 bpc */
        if (isV2) {
            m->MinimumVSyncFreq.Numerator = D3DKMDT_FREQUENCY_NOTSPECIFIED;
            m->MinimumVSyncFreq.Denominator = D3DKMDT_FREQUENCY_NOTSPECIFIED;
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
    if (NT_SUCCESS(status)) status = v->pfnAssignTargetModeSet(h, 1u, set);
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
    ULONG maxSources = (a && a->NumVidPnSources >= 2u) ? 2u : 1u;
    if (count > maxSources) return STATUS_SUCCESS;

    BOOLEAN ok = TRUE;
    ULONG seenMask = 0u;
    const D3DKMDT_VIDPN_PRESENT_PATH *path = NULL;
    status = t->pfnAcquireFirstPathInfo(topology, &path);
    while (NT_SUCCESS(status) && path) {
        ULONG src = path->VidPnSourceId;
        ULONG tgt = path->VidPnTargetId;
        if (src >= maxSources || tgt != src || (seenMask & (1u << src)) != 0u) {
            ok = FALSE;
        } else if (src == 0u) {
            if (!(QcdxRotationSupported(path->ContentTransformation.Rotation) ||
                  path->ContentTransformation.Rotation == D3DKMDT_VPPR_UNPINNED) ||
                !QcdxScalingSupported(path->ContentTransformation.Scaling)) {
                ok = FALSE;
            }
        } else {
            if (!a->VirtDisplay.Connected ||
                !(path->ContentTransformation.Rotation == D3DKMDT_VPPR_IDENTITY ||
                  path->ContentTransformation.Rotation == D3DKMDT_VPPR_UNPINNED ||
                  path->ContentTransformation.Rotation == D3DKMDT_VPPR_NOTSPECIFIED) ||
                !QcdxScalingSupported(path->ContentTransformation.Scaling)) {
                ok = FALSE;
            }
        }
        seenMask |= (1u << (src & 3u));
        const D3DKMDT_VIDPN_PRESENT_PATH *next = NULL;
        NTSTATUS nextSt = ok ? t->pfnAcquireNextPathInfo(topology, path, &next)
                             : STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET;
        t->pfnReleasePathInfo(topology, path);
        path = next;
        status = nextSt;
    }
    if (status != STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET && !NT_SUCCESS(status)) {
        return status;
    }
    p->IsVidPnSupported = ok;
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

    D3DKMDT_HVIDPNTOPOLOGY topology;
    const DXGK_VIDPNTOPOLOGY_INTERFACE *t;
    status = v->pfnGetTopology(p->hConstrainingVidPn, &topology, &t);
    if (!NT_SUCCESS(status)) return status;

    BOOLEAN hasPath0 = FALSE;
    BOOLEAN hasPath1 = FALSE;
    const D3DKMDT_VIDPN_PRESENT_PATH *path = NULL;
    NTSTATUS walkSt = t->pfnAcquireFirstPathInfo(topology, &path);
    while (NT_SUCCESS(walkSt) && path) {
        if (path->VidPnSourceId == 0u && path->VidPnTargetId == 0u) hasPath0 = TRUE;
        if (path->VidPnSourceId == 1u && path->VidPnTargetId == 1u) hasPath1 = TRUE;
        const D3DKMDT_VIDPN_PRESENT_PATH *next = NULL;
        walkSt = t->pfnAcquireNextPathInfo(topology, path, &next);
        t->pfnReleasePathInfo(topology, path);
        path = next;
    }
    if (walkSt != STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET &&
        walkSt != STATUS_GRAPHICS_DATASET_IS_EMPTY &&
        !NT_SUCCESS(walkSt)) {
        return walkSt;
    }
    if (!hasPath0 && !hasPath1) return STATUS_SUCCESS;

    if (hasPath0) {
        if (!(p->EnumPivotType == D3DKMDT_EPT_VIDPNSOURCE && p->EnumPivot.VidPnSourceId == 0u)) {
            status = SourceModes(a, p->hConstrainingVidPn, v);
        }
        if (NT_SUCCESS(status) &&
            !(p->EnumPivotType == D3DKMDT_EPT_VIDPNTARGET && p->EnumPivot.VidPnTargetId == 0u)) {
            status = TargetModes(a, p->hConstrainingVidPn, v, isV2);
        }
    }
    if (NT_SUCCESS(status) && hasPath1 && a->NumVidPnSources >= 2u) {
        if (!(p->EnumPivotType == D3DKMDT_EPT_VIDPNSOURCE && p->EnumPivot.VidPnSourceId == 1u)) {
            status = VirtSourceModes(a, p->hConstrainingVidPn, v);
        }
        if (NT_SUCCESS(status) &&
            !(p->EnumPivotType == D3DKMDT_EPT_VIDPNTARGET && p->EnumPivot.VidPnTargetId == 1u)) {
            status = VirtTargetModes(a, p->hConstrainingVidPn, v, isV2);
        }
    }

    if (NT_SUCCESS(status)) {
        path = NULL;
        walkSt = t->pfnAcquireFirstPathInfo(topology, &path);
        while (NT_SUCCESS(walkSt) && path) {
            D3DKMDT_VIDPN_PRESENT_PATH supported = *path;
            if (QcdxPathSupport(&supported, p)) {
                NTSTATUS upSt = t->pfnUpdatePathSupportInfo(topology, &supported);
                if (!NT_SUCCESS(upSt)) status = upSt;
            }
            const D3DKMDT_VIDPN_PRESENT_PATH *next = NULL;
            walkSt = NT_SUCCESS(status) ? t->pfnAcquireNextPathInfo(topology, path, &next)
                                        : STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET;
            t->pfnReleasePathInfo(topology, path);
            path = next;
        }
    }
    return status;
}

static volatile LONG64 QcdxTimingChangeSeq = 0;

static NTSTATUS QcdxApplyFunctionalVidPn(QCDX_ADAPTER *a, D3DKMDT_HVIDPN hFunctionalVidPn,
                                         D3DDDI_VIDEO_PRESENT_SOURCE_ID affectedSource,
                                         BOOLEAN active0, BOOLEAN active1) {
    BOOLEAN touch0 = (affectedSource == 0u || affectedSource == D3DDDI_ID_ALL);
    BOOLEAN touch1 = (a && a->NumVidPnSources >= 2u &&
                      (affectedSource == 1u || affectedSource == D3DDDI_ID_ALL));
    if (!a || !hFunctionalVidPn) {
        if (a) {
            if (touch0) {
                a->Visible = FALSE;
                a->ScanoutPitch = 0;
                InterlockedExchange(&a->FlipPending, 0);
            }
            if (touch1) {
                QcdxPhysDpDisableStream(a);
                a->VirtDisplay.Active = FALSE;
                a->VirtDisplay.Visible = FALSE;
                InterlockedExchange(&a->VirtDisplay.Plane0Active, 0);
                QcdxWakeVsync(a);
            }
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

    BOOLEAN hasPath0 = FALSE;
    BOOLEAN hasPath1 = FALSE;
    ULONG rawRot0 = 0u, scaling0 = 0u, rot0 = 0u;
    const D3DKMDT_VIDPN_PRESENT_PATH *path = NULL;
    NTSTATUS walkSt = t->pfnAcquireFirstPathInfo(topology, &path);
    while (NT_SUCCESS(walkSt) && path) {
        if (path->VidPnSourceId == 0u && path->VidPnTargetId == 0u) {
            hasPath0 = TRUE;
            rawRot0 = (ULONG)path->ContentTransformation.Rotation;
            scaling0 = (ULONG)path->ContentTransformation.Scaling;
            rot0 = QcdxNormalizeRotation(path->ContentTransformation.Rotation);
        } else if (path->VidPnSourceId == 1u && path->VidPnTargetId == 1u) {
            hasPath1 = TRUE;
        }
        const D3DKMDT_VIDPN_PRESENT_PATH *next = NULL;
        walkSt = t->pfnAcquireNextPathInfo(topology, path, &next);
        t->pfnReleasePathInfo(topology, path);
        path = next;
    }
    if (walkSt != STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET &&
        walkSt != STATUS_GRAPHICS_DATASET_IS_EMPTY &&
        !NT_SUCCESS(walkSt)) {
        return walkSt;
    }

    if (touch0) {
        if (!hasPath0) {
            a->Visible = FALSE;
            a->ScanoutPitch = 0;
            InterlockedExchange(&a->FlipPending, 0);
        } else {
            if (!rot0) {
                a->LastRotCallInfo = ((active0 ? 0x10u : 0x20u) << 24) | ((scaling0 & 0xFFu) << 16) |
                                     ((rawRot0 & 0xFFu) << 8) | 0xFFu;
                a->RotCallCount++;
                QcdxTraceRecord(a, 0xE8u, (active0 ? 0x10000u : 0x20000u) | (scaling0 & 0xFFFFu),
                                (rawRot0 << 16), a->VidPnRotation, STATUS_GRAPHICS_VIDPN_MODALITY_NOT_SUPPORTED);
                return STATUS_GRAPHICS_VIDPN_MODALITY_NOT_SUPPORTED;
            }
            ULONG prevRot = a->VidPnRotation;
            a->VidPnRotation = rot0;
            a->LastRotCallInfo = ((active0 ? 0x10u : 0x20u) << 24) | ((scaling0 & 0xFFu) << 16) |
                                 ((rawRot0 & 0xFFu) << 8) | (rot0 & 0xFFu);
            a->RotCallCount++;
            if (prevRot != rot0 && a->EnableHwCursor != 0u) {
                QcdxDpuRefreshCursorColor(a);
            }
            InterlockedExchange(&a->RotRescanPending, 1);
            QcdxWakeDisplay(a);
            QcdxTraceRecord(a, 0xE8u, (active0 ? 0x10000u : 0x20000u) | (scaling0 & 0xFFFFu),
                            (rawRot0 << 16) | (rot0 & 0xFFFFu), prevRot, STATUS_SUCCESS);

            D3DKMDT_HVIDPNSOURCEMODESET set;
            const DXGK_VIDPNSOURCEMODESET_INTERFACE *i;
            status = v->pfnAcquireSourceModeSet(hFunctionalVidPn, 0u, &set, &i);
            if (!NT_SUCCESS(status)) return status;
            const D3DKMDT_VIDPN_SOURCE_MODE *m = NULL;
            status = i->pfnAcquirePinnedModeInfo(set, &m);
            if (status == STATUS_GRAPHICS_MODE_NOT_PINNED && !m) status = STATUS_SUCCESS;
            ULONG committedStride = (a->DisplayInfo.Width * 4u + 255u) & ~255u;
            if (NT_SUCCESS(status) && m) {
                BOOLEAN fmtOk = QcdxDisplayFormatSupported(a, m->Format.Graphics.PixelFormat);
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
            status = v->pfnAcquireTargetModeSet(hFunctionalVidPn, 0u, &targets, &ti);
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

            NTSTATUS rateStatus = QcdxDisplaySetTargetRate(a, targetHz);
            if (!NT_SUCCESS(rateStatus) && targetHz != 120u) {
                return rateStatus;
            }
            a->ScanoutPitch = committedStride;
            if (active0) {
                a->Visible = TRUE;
                QcdxWakeWorker(a);
            } else {
                a->Visible = FALSE;
            }
        }
    }

    if (touch1) {
        if (!hasPath1 || !a->VirtDisplay.Connected) {
            QcdxPhysDpDisableStream(a);
            a->VirtDisplay.Active = FALSE;
            a->VirtDisplay.Visible = FALSE;
            InterlockedExchange(&a->VirtDisplay.Plane0Active, 0);
            QcdxWakeVsync(a);
        } else {
            ULONG vw = a->VirtDisplay.Width ? a->VirtDisplay.Width : 1920u;
            ULONG vh = a->VirtDisplay.Height ? a->VirtDisplay.Height : 1080u;
            ULONG vstride = (vw * 4u + 255u) & ~255u;
            D3DKMDT_HVIDPNSOURCEMODESET set1;
            const DXGK_VIDPNSOURCEMODESET_INTERFACE *i1;
            status = v->pfnAcquireSourceModeSet(hFunctionalVidPn, 1u, &set1, &i1);
            if (!NT_SUCCESS(status)) return status;
            const D3DKMDT_VIDPN_SOURCE_MODE *m1 = NULL;
            status = i1->pfnAcquirePinnedModeInfo(set1, &m1);
            if (status == STATUS_GRAPHICS_MODE_NOT_PINNED && !m1) status = STATUS_SUCCESS;
            if (NT_SUCCESS(status) && m1) {
                BOOLEAN fmtOk = QcdxDisplayFormatSupported(a, m1->Format.Graphics.PixelFormat);
                if (m1->Type != D3DKMDT_RMT_GRAPHICS ||
                    !QcdxVirtResSupported(a, m1->Format.Graphics.PrimSurfSize.cx, m1->Format.Graphics.PrimSurfSize.cy) ||
                    !fmtOk) {
                    status = STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_SOURCE_MODE;
                } else {
                    vw = m1->Format.Graphics.PrimSurfSize.cx;
                    vh = m1->Format.Graphics.PrimSurfSize.cy;
                    vstride = m1->Format.Graphics.Stride;
                }
                i1->pfnReleaseModeInfo(set1, m1);
            }
            v->pfnReleaseSourceModeSet(hFunctionalVidPn, set1);
            if (!NT_SUCCESS(status)) return status;

            ULONG vhz = a->VirtDisplay.RefreshRate ? a->VirtDisplay.RefreshRate : (a->VirtDisplay.PhysDpMode ? 60u : 120u);
            D3DKMDT_HVIDPNTARGETMODESET targets1;
            const DXGK_VIDPNTARGETMODESET_INTERFACE *ti1;
            status = v->pfnAcquireTargetModeSet(hFunctionalVidPn, 1u, &targets1, &ti1);
            if (!NT_SUCCESS(status)) return status;
            const D3DKMDT_VIDPN_TARGET_MODE *target1 = NULL;
            status = ti1->pfnAcquirePinnedModeInfo(targets1, &target1);
            if (NT_SUCCESS(status) && target1) {
                vhz = QcdxVirtMatchRate(a, &target1->VideoSignalInfo);
                ti1->pfnReleaseModeInfo(targets1, target1);
            } else if (status == STATUS_GRAPHICS_MODE_NOT_PINNED && !target1) {
                status = STATUS_SUCCESS;
            }
            v->pfnReleaseTargetModeSet(hFunctionalVidPn, targets1);
            if (!NT_SUCCESS(status)) return status;
            if (!vhz) return STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_TARGET_MODE;

            BOOLEAN modeChanged = (!a->VirtDisplay.PhysDpActive ||
                                   a->VirtDisplay.Width != vw ||
                                   a->VirtDisplay.Height != vh ||
                                   a->VirtDisplay.RefreshRate != vhz);
            a->VirtDisplay.Width = vw;
            a->VirtDisplay.Height = vh;
            a->VirtDisplay.Stride = vstride;
            a->VirtDisplay.RefreshRate = vhz;
            a->VirtDisplay.Active = active1 ? TRUE : FALSE;
            a->VirtDisplay.Visible = active1 ? TRUE : FALSE;
            if (a->VirtDisplay.PhysDpMode) {
                if (active1) {
                    if (modeChanged) {
                        (VOID)QcdxPhysDpEnableStream(a, vw, vh, vhz);
                    }
                } else {
                    QcdxPhysDpDisableStream(a);
                }
            }
            QcdxWakeVsync(a);
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY CommitVidPn(HANDLE adapter, const DXGKARG_COMMITVIDPN *p) {
    QCDX_ADAPTER *a = adapter;
    ULONG maxSources = (a && a->NumVidPnSources >= 2u) ? 2u : 1u;
    if (!a || !p || (p->AffectedVidPnSourceId >= maxSources && p->AffectedVidPnSourceId != D3DDDI_ID_ALL)) {
        return STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_SOURCE;
    }
    return QcdxApplyFunctionalVidPn(a, p->hFunctionalVidPn, p->AffectedVidPnSourceId, TRUE, TRUE);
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
            if (a->NumVidPnSources >= 2u) {
                QcdxPhysDpDisableStream(a);
                a->VirtDisplay.Active = FALSE;
                a->VirtDisplay.Visible = FALSE;
                InterlockedExchange(&a->VirtDisplay.Plane0Active, 0);
                QcdxWakeVsync(a);
            }
            QcdxTraceRecord(a, 0xFCu, 0x00030000u, p->PathCount, a->PanelOn ? 1u : 0u, STATUS_SUCCESS);
            QcdxDisplaySetTarget0VidPnOff(a, TRUE);
        } else {
            BOOLEAN active0 = FALSE;
            BOOLEAN active1 = FALSE;
            ULONG wireCs0 = a->OutputWireColorSpace;
            ULONG wireFmt0 = a->SelectedWireFormat;
            BOOLEAN haveTarget0 = FALSE;
            ULONG wireCs1 = a->VirtDisplay.OutputWireColorSpace;
            ULONG wireFmt1 = a->VirtDisplay.SelectedWireFormat;
            BOOLEAN haveTarget1 = FALSE;
            if (p->pSetTimingPathInfo) {
                for (UINT idx = 0; idx < p->PathCount; idx++) {
                    const DXGK_SET_TIMING_PATH_INFO *pi = &p->pSetTimingPathInfo[idx];
                    if (pi->VidPnTargetId == 0u) {
                        wireCs0 = (ULONG)pi->OutputWireColorSpace;
                        wireFmt0 = pi->SelectedWireFormat.Value;
                        haveTarget0 = TRUE;
                        if (pi->Input.VidPnPathUpdates != 3u && pi->Input.Active) {
                            active0 = TRUE;
                        }
                    } else if (pi->VidPnTargetId == 1u && a->NumVidPnSources >= 2u) {
                        wireCs1 = (ULONG)pi->OutputWireColorSpace;
                        wireFmt1 = pi->SelectedWireFormat.Value;
                        haveTarget1 = TRUE;
                        if (pi->Input.VidPnPathUpdates != 3u && pi->Input.Active) {
                            active1 = TRUE;
                        }
                    }
                }
            } else {
                active0 = TRUE;
                active1 = a->VirtDisplay.Connected;
            }
            (VOID)QcdxApplyFunctionalVidPn(a, p->hFunctionalVidPn, D3DDDI_ID_ALL, active0, active1);
            if (haveTarget0) {
                BOOLEAN wantHdr = (a->EnableHdr10 != 0u && QcdxDpuEnabled(a) &&
                                   wireCs0 == (ULONG)D3DDDI_OUTPUT_WIRE_COLOR_SPACE_G2084_P2020)
                                  ? TRUE : FALSE;
                BOOLEAN hdrChanged = (wantHdr != a->HdrActive);
                a->OutputWireColorSpace = wireCs0;
                a->SelectedWireFormat = wireFmt0;
                a->HdrActive = wantHdr;
                a->MpoLayers[1].Enabled = FALSE;
                InterlockedExchange(&a->MpoTraceBudget, 8);
                QcdxTraceRecord(a, 0xF8u, wireCs0, wireFmt0, (wantHdr ? 1u : 0u) | (hdrChanged ? 2u : 0u), STATUS_SUCCESS);
                if (hdrChanged || wantHdr) {
                    QcdxApplyHdrColorState(a);
                } else if (a->OsGamma && a->OsGamma->Active) {
                    QcdxSyncDsppColor(a);
                }
            }
            if (haveTarget1) {
                a->VirtDisplay.OutputWireColorSpace = wireCs1;
                a->VirtDisplay.SelectedWireFormat = wireFmt1;
                a->VirtDisplay.HdrActive = (a->EnableHdr10 != 0u &&
                                            wireCs1 == (ULONG)D3DDDI_OUTPUT_WIRE_COLOR_SPACE_G2084_P2020)
                                           ? TRUE : FALSE;
            }
            /*
             * Auto-blank the physical OLED panel (MIPI DCS 0x28 Display Off, keeping mmcx/GPU/VPU
             * fully powered) whenever Target 0 has no active VidPN path (e.g. Modern Standby
             * screen-off or Second Screen Only), and seamlessly restore whenever Target 0 is active.
             */
            BOOLEAN wantTarget0Off = (!active0) ? TRUE : FALSE;
            QcdxDisplaySetTarget0VidPnOff(a, wantTarget0Off);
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

static BOOLEAN QcdxIsPqColorSpace(D3DDDI_COLOR_SPACE_TYPE cs) {
    return cs == D3DDDI_COLOR_SPACE_RGB_FULL_G2084_NONE_P2020 ||
           cs == D3DDDI_COLOR_SPACE_RGB_STUDIO_G2084_NONE_P2020 ||
           cs == D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G2084_LEFT_P2020 ||
           cs == D3DDDI_COLOR_SPACE_YCBCR_STUDIO_G2084_TOPLEFT_P2020;
}

static BOOLEAN QcdxIsScRgbColorSpace(D3DDDI_COLOR_SPACE_TYPE cs) {
    return cs == D3DDDI_COLOR_SPACE_RGB_FULL_G10_NONE_P709;
}

static BOOLEAN QcdxIsHlgColorSpace(D3DDDI_COLOR_SPACE_TYPE cs) {
    return cs == D3DDDI_COLOR_SPACE_YCBCR_STUDIO_GHLG_TOPLEFT_P2020 ||
           cs == D3DDDI_COLOR_SPACE_YCBCR_FULL_GHLG_TOPLEFT_P2020;
}

static BOOLEAN QcdxIsHdrColorSpace(D3DDDI_COLOR_SPACE_TYPE cs) {
    return QcdxIsPqColorSpace(cs) || QcdxIsScRgbColorSpace(cs) || QcdxIsHlgColorSpace(cs);
}

static BOOLEAN QcdxMpoFormatInfo(const QCDX_ADAPTER *a, ULONG rawFmt, BOOLEAN allowYuv,
                                 PBOOLEAN outIsYuv, PULONG outCanonFmt) {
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
    case 10u:
    case D3DDDIFMT_A16B16G16R16F:
        if (!a || a->EnableHdr10 == 0u || a->EnableHdrFp16 == 0u) return FALSE;
        if (outCanonFmt) *outCanonFmt = 10u;
        return TRUE;
    case 103u:
    case 0x3231564Eu: /* 'NV12' */
        if (!allowYuv) return FALSE;
        if (outIsYuv) *outIsYuv = TRUE;
        if (outCanonFmt) *outCanonFmt = 103u;
        return TRUE;
    case 104u:
    case 0x30313050u: /* 'P010' */
        if (!allowYuv) return FALSE;
        if (outIsYuv) *outIsYuv = TRUE;
        if (outCanonFmt) *outCanonFmt = 104u;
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

static BOOLEAN QcdxClipMpoRects(const RECT *srcRect, const RECT *dstRect, const RECT *clipRect,
                                ULONG surfW, ULONG surfH, LONG dispW, LONG dispH,
                                BOOLEAN isYuv, BOOLEAN is420,
                                ULONG rotation, BOOLEAN isUbwc,
                                RECT *outSrc, RECT *outDst) {
    LONG srcW = srcRect->right - srcRect->left;
    LONG srcH = srcRect->bottom - srcRect->top;
    LONG dstW = dstRect->right - dstRect->left;
    LONG dstH = dstRect->bottom - dstRect->top;
    if (srcRect->left < 0 || srcRect->top < 0 || srcW <= 0 || srcH <= 0 ||
        srcRect->right > (LONG)surfW || srcRect->bottom > (LONG)surfH ||
        dstW <= 0 || dstH <= 0) {
        return FALSE;
    }

    BOOLEAN rot90 = (rotation == (ULONG)D3DDDI_ROTATION_90);
    BOOLEAN rot180 = (rotation == (ULONG)D3DDDI_ROTATION_180);
    BOOLEAN rot270 = (rotation == (ULONG)D3DDDI_ROTATION_270);
    BOOLEAN rot90or270 = (rot90 || rot270);
    if (rot90or270 && !isUbwc) {
        /* SM8750 DPU 12.0 True Inline Rotation v2.0.2 requires UBWC-compressed surfaces */
        return FALSE;
    }

    RECT effDst = *dstRect;
    if (clipRect) {
        if (clipRect->left > effDst.left) effDst.left = clipRect->left;
        if (clipRect->top > effDst.top) effDst.top = clipRect->top;
        if (clipRect->right < effDst.right) effDst.right = clipRect->right;
        if (clipRect->bottom < effDst.bottom) effDst.bottom = clipRect->bottom;
    }
    if (effDst.left < 0) effDst.left = 0;
    if (effDst.top < 0) effDst.top = 0;
    if (effDst.right > dispW) effDst.right = dispW;
    if (effDst.bottom > dispH) effDst.bottom = dispH;

    LONG effDstW = effDst.right - effDst.left;
    LONG effDstH = effDst.bottom - effDst.top;
    if (effDstW <= 0 || effDstH <= 0) return FALSE;

    RECT effSrc = *srcRect;
    if (effDst.left != dstRect->left || effDst.right != dstRect->right ||
        effDst.top != dstRect->top || effDst.bottom != dstRect->bottom) {
        LONGLONG dl0 = effDst.left - dstRect->left;
        LONGLONG dl1 = effDst.right - dstRect->left;
        LONGLONG dt0 = effDst.top - dstRect->top;
        LONGLONG dt1 = effDst.bottom - dstRect->top;
        if (rot270) {
            /* 270 CW: dst +X -> src +Y, dst +Y -> src -X */
            effSrc.top = srcRect->top + (LONG)((dl0 * srcH) / dstW);
            effSrc.bottom = srcRect->top + (LONG)((dl1 * srcH + dstW - 1) / dstW);
            effSrc.right = srcRect->right - (LONG)((dt0 * srcW) / dstH);
            effSrc.left = srcRect->right - (LONG)((dt1 * srcW + dstH - 1) / dstH);
        } else if (rot90) {
            /* 90 CW: dst +X -> src -Y, dst +Y -> src +X */
            effSrc.bottom = srcRect->bottom - (LONG)((dl0 * srcH) / dstW);
            effSrc.top = srcRect->bottom - (LONG)((dl1 * srcH + dstW - 1) / dstW);
            effSrc.left = srcRect->left + (LONG)((dt0 * srcW) / dstH);
            effSrc.right = srcRect->left + (LONG)((dt1 * srcW + dstH - 1) / dstH);
        } else if (rot180) {
            effSrc.right = srcRect->right - (LONG)((dl0 * srcW) / dstW);
            effSrc.left = srcRect->right - (LONG)((dl1 * srcW + dstW - 1) / dstW);
            effSrc.bottom = srcRect->bottom - (LONG)((dt0 * srcH) / dstH);
            effSrc.top = srcRect->bottom - (LONG)((dt1 * srcH + dstH - 1) / dstH);
        } else {
            effSrc.left = srcRect->left + (LONG)((dl0 * srcW) / dstW);
            effSrc.right = srcRect->left + (LONG)((dl1 * srcW + dstW - 1) / dstW);
            effSrc.top = srcRect->top + (LONG)((dt0 * srcH) / dstH);
            effSrc.bottom = srcRect->top + (LONG)((dt1 * srcH + dstH - 1) / dstH);
        }
        if (effSrc.left < srcRect->left) effSrc.left = srcRect->left;
        if (effSrc.right > srcRect->right) effSrc.right = srcRect->right;
        if (effSrc.top < srcRect->top) effSrc.top = srcRect->top;
        if (effSrc.bottom > srcRect->bottom) effSrc.bottom = srcRect->bottom;
    }
    if (isYuv) {
        effSrc.left &= ~1;
        effSrc.right = (effSrc.right + 1) & ~1;
        if (effSrc.right > (LONG)surfW) effSrc.right = (LONG)(surfW & ~1u);
        if (is420) {
            effSrc.top &= ~1;
            effSrc.bottom = (effSrc.bottom + 1) & ~1;
            if (effSrc.bottom > (LONG)surfH) effSrc.bottom = (LONG)(surfH & ~1u);
        }
    }

    LONG effSrcW = effSrc.right - effSrc.left;
    LONG effSrcH = effSrc.bottom - effSrc.top;
    if (effSrc.left < 0 || effSrc.top < 0 || effSrcW <= 0 || effSrcH <= 0 ||
        effSrc.right > (LONG)surfW || effSrc.bottom > (LONG)surfH) {
        return FALSE;
    }
    if (isYuv) {
        if ((effSrc.left & 1) || (effSrcW & 1) || effSrcW < 2) return FALSE;
        if (is420 && ((effSrc.top & 1) || (effSrcH & 1) || effSrcH < 2)) return FALSE;
    }
    LONG postSrcW = rot90or270 ? effSrcH : effSrcW;
    LONG postSrcH = rot90or270 ? effSrcW : effSrcH;
    if (rot90or270) {
        /* SM8750 True Inline Rotation v2.0.2 RT downscale limit without predownscale: 11/5 (2.2x) */
        if ((LONGLONG)postSrcW * 5LL > (LONGLONG)effDstW * 11LL ||
            (LONGLONG)postSrcH * 5LL > (LONGLONG)effDstH * 11LL ||
            (LONGLONG)effDstW > (LONGLONG)postSrcW * 8LL ||
            (LONGLONG)effDstH > (LONGLONG)postSrcH * 8LL) {
            return FALSE;
        }
    } else {
        if ((LONGLONG)postSrcW > (LONGLONG)effDstW * 4LL || (LONGLONG)effDstW > (LONGLONG)postSrcW * 8LL ||
            (LONGLONG)postSrcH > (LONGLONG)effDstH * 4LL || (LONGLONG)effDstH > (LONGLONG)postSrcH * 8LL) {
            return FALSE;
        }
    }

    LONG leftW = dispW / 2;
    if (effDst.left < leftW && effDst.right > leftW) {
        if ((leftW - effDst.left) < 2 || (effDst.right - leftW) < 2 || postSrcW < 4) {
            return FALSE;
        }
        LONG splitAxis = rot90or270 ? effSrcH : effSrcW;
        LONG splitMin = isYuv ? 2 : 1;
        LONG leftSpan = (LONG)(((LONGLONG)(leftW - effDst.left) * splitAxis) / effDstW);
        if (isYuv) leftSpan &= ~1;
        if (leftSpan < splitMin) leftSpan = splitMin;
        if (leftSpan + splitMin > splitAxis) leftSpan = splitAxis - splitMin;
        LONG rightSpan = splitAxis - leftSpan;
        if (leftSpan < splitMin || rightSpan < splitMin) {
            return FALSE;
        }
        if (rot90or270 && (leftSpan > 1088 || rightSpan > 1088)) {
            /* MAX_PRE_ROT_HEIGHT_INLINE_ROT_DEFAULT = 1088 per SSPP pipe */
            return FALSE;
        }
    } else if (rot90or270 && effSrcH > 1088) {
        return FALSE;
    }

    *outSrc = effSrc;
    *outDst = effDst;
    return TRUE;
}

static ULONG QcdxVrrDurationToHz(UINT duration100ns) {
    if (!duration100ns) return 0u;
    if (duration100ns >= 70000u && duration100ns <= 95000u) return 120u;
    if (duration100ns >= 100000u && duration100ns <= 125000u && DadaRateSupported(90u)) return 90u;
    if (duration100ns >= 145000u && duration100ns <= 190000u) return 60u;
    if (duration100ns >= 225000u && duration100ns <= 275000u && DadaRateSupported(40u)) return 40u;
    if (duration100ns >= 300000u && duration100ns <= 365000u && DadaRateSupported(30u)) return 30u;
    if (duration100ns >= 385000u && duration100ns <= 445000u && DadaRateSupported(24u)) return 24u;
    return 0u;
}

static BOOLEAN QcdxExtractRgbLayout(const QCDX_ADAPTER *a, const QCDX_ALLOCATION *alloc,
                                    ULONG width, ULONG height,
                                    PULONG outPitch, PULONG outDataOff,
                                    PULONG outMetaOff, PULONG outMetaPitch,
                                    PBOOLEAN outTiled, PBOOLEAN outUbwc) {
    if (!width || !height || width > 16384u || height > 16384u) return FALSE;
    ULONG bpp = (alloc && (alloc->Info.format == 10u || alloc->Info.format == D3DDDIFMT_A16B16G16R16F)) ? 8u : 4u;
    ULONGLONG minPitch64 = (ULONGLONG)width * bpp;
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
                                        PULONG outMeta1Off, PULONG outMeta1Pitch,
                                        PBOOLEAN outTiled, PBOOLEAN outUbwc) {
    if (!a || !alloc || alloc->SegmentId != 1u) return FALSE;
    const qct_subresource_info_t *sr = &alloc->Info.subresources[0];
    ULONG w = sr->width;
    ULONG h = sr->height;
    if (!w || !h || w > 16384u || h > 16384u) return FALSE;
    ULONGLONG allocSize = alloc->AlignedSize ? alloc->AlignedSize : alloc->Info.allocationSize;
    *outMeta1Off = 0u;
    *outMeta1Pitch = 0u;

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

    ULONG yOff = sr->offsetBytes;
    ULONG yPitch = sr->pitchBytes;
    if (canonFmt == 103u || canonFmt == 104u) {
        BOOLEAN isP010 = (canonFmt == 104u);
        ULONG sampleBytes = isP010 ? 2u : 1u;
        ULONGLONG minYPitch = (ULONGLONG)w * sampleBytes;
        ULONGLONG minUvPitch = (ULONGLONG)((w + 1u) & ~1u) * sampleBytes;
        if (minYPitch > 0xFFFFULL || minUvPitch > 0xFFFFULL) return FALSE;

        /*
         * Match Adreno 830 UMD NV12/P010 subresource layout (qcdx_memory.c:746-812):
         *   - Windows D3D11 P010 is ALWAYS linear (pitchBytes may carry total slice bytes
         *     while ubwcFlagPitch carries actual row stride).
         *   - NV12 may be either Linear OR UBWC 5.0 (Y meta -> Y data -> UV meta -> UV data).
         */
        BOOLEAN isUbwcNv12 = !isP010 &&
                             ((sr->ubwcFlagPitch != 0u && sr->planarOffset1 != 0u) ||
                              (sr->planarFlagPitch1 != 0u) ||
                              ((alloc->Info.allocFlags & QCT_ALLOC_FLAG_MACROTILE) != 0u) ||
                              (((alloc->Info.flags0 & 1u) != 0u) && ((alloc->Info.tileUbwcFlags & 2u) != 0u)));
        if (isUbwcNv12) {
            if (!QcdxDpuUbwcActive((QCDX_ADAPTER *)a)) return FALSE;
            ULONG stride = (sr->ubwcFlagPitch >= w && sr->ubwcFlagPitch <= 0xFFFFu)
                           ? sr->ubwcFlagPitch : ((w + 127u) & ~127u);
            ULONG yH = (h + 31u) & ~31u;
            ULONG hw = (w + 1u) >> 1;
            ULONG hh = (h + 1u) >> 1;
            ULONG uvH = (hh + 31u) & ~31u;
            ULONG yMetaPitch = (sr->planarPitch1 >= 64u && sr->planarPitch1 <= 0xFFFFu &&
                                (sr->planarPitch1 & 63u) == 0u)
                               ? sr->planarPitch1 : ((((w + 31u) / 32u) + 63u) & ~63u);
            ULONG yMetaH = (((h + 7u) / 8u) + 15u) & ~15u;
            ULONGLONG yMetaSz = (sr->planarOffset1 >= 4096u && sr->planarOffset1 <= allocSize &&
                                 (sr->planarOffset1 & 4095u) == 0u)
                                ? (ULONGLONG)sr->planarOffset1
                                : (((ULONGLONG)yMetaPitch * yMetaH + 4095ULL) & ~4095ULL);
            ULONGLONG yDataSz = (sr->pitchBytes >= (ULONGLONG)stride * h &&
                                 sr->pitchBytes <= allocSize &&
                                 (sr->pitchBytes & 4095u) == 0u)
                                ? (ULONGLONG)sr->pitchBytes
                                : (((ULONGLONG)stride * yH + 4095ULL) & ~4095ULL);
            ULONG uvMetaPitch = (sr->planarFlagPitch1 >= 64u && sr->planarFlagPitch1 <= 0xFFFFu &&
                                 (sr->planarFlagPitch1 & 63u) == 0u)
                                ? sr->planarFlagPitch1 : ((((hw + 15u) / 16u) + 63u) & ~63u);
            ULONG uvMetaH = (((hh + 7u) / 8u) + 15u) & ~15u;
            ULONGLONG uvMetaSz = (sr->planarFlagOffset1 >= 4096u && sr->planarFlagOffset1 <= allocSize &&
                                  (sr->planarFlagOffset1 & 4095u) == 0u)
                                 ? (ULONGLONG)sr->planarFlagOffset1
                                 : (((ULONGLONG)uvMetaPitch * uvMetaH + 4095ULL) & ~4095ULL);
            ULONGLONG uvDataSz = (((ULONGLONG)stride * uvH + 4095ULL) & ~4095ULL);

            ULONGLONG yMetaOff = (ULONGLONG)yOff;
            ULONGLONG yDataOff = yMetaOff + yMetaSz;
            ULONGLONG uvMetaOff = yDataOff + yDataSz;
            ULONGLONG uvDataOff = uvMetaOff + uvMetaSz;
            if (uvDataOff + uvDataSz > allocSize || uvDataOff > MAXULONG ||
                stride > 0xFFFFu || yMetaPitch > 0xFFFFu || uvMetaPitch > 0xFFFFu) {
                return FALSE;
            }
            *outSurfW = w;
            *outSurfH = h;
            *outPitch = stride;
            *outDataOff = (ULONG)yDataOff;
            *outPlane1Off = (ULONG)uvDataOff;
            *outPlane1Pitch = stride;
            *outMetaOff = (ULONG)yMetaOff;
            *outMetaPitch = yMetaPitch;
            *outMeta1Off = (ULONG)uvMetaOff;
            *outMeta1Pitch = uvMetaPitch;
            *outTiled = TRUE;
            *outUbwc = TRUE;
            return TRUE;
        }

        if (isP010 && w >= 64u && sr->pitchBytes > w * 8u &&
            sr->ubwcFlagPitch >= w * 2u && sr->ubwcFlagPitch <= w * 8u) {
            yPitch = sr->ubwcFlagPitch;
        } else if (!isP010 && w >= 64u && sr->pitchBytes > w * 4u &&
                   sr->ubwcFlagPitch >= w && sr->ubwcFlagPitch <= w * 4u) {
            yPitch = sr->ubwcFlagPitch;
        } else if (yPitch < minYPitch || yPitch > 0xFFFFu) {
            if (sr->ubwcFlagPitch >= minYPitch && sr->ubwcFlagPitch <= 0xFFFFu) yPitch = sr->ubwcFlagPitch;
            else if (sr->depth >= minYPitch && sr->depth <= 0xFFFFu) yPitch = sr->depth;
            else if (!yPitch) yPitch = (ULONG)minYPitch;
        }
        if (yPitch < minYPitch || yPitch > 0xFFFFu) return FALSE;

        ULONGLONG uvOff = 0ULL;
        ULONG uvPitch = 0u;
        if (sr->planarOffset1 >= (ULONGLONG)yPitch * h &&
            sr->planarPitch1 >= minUvPitch && sr->planarPitch1 <= 0xFFFFu) {
            uvOff = (ULONGLONG)yOff + sr->planarOffset1;
            uvPitch = sr->planarPitch1;
        } else {
            ULONG ah = h;
            if (sr->alignedHeight >= h && sr->alignedHeight <= h + 128u) {
                ah = sr->alignedHeight;
            } else if (sr->pitchBytes > (isP010 ? (w * 8u) : (w * 4u)) && yPitch) {
                ULONG cand = sr->pitchBytes / yPitch;
                if (cand >= h && cand <= h + 128u) ah = cand;
            }
            if (ah > 16384u) return FALSE;
            uvOff = (ULONGLONG)yOff + (ULONGLONG)yPitch * ah;
            uvPitch = yPitch;
        }
        if (uvOff < yOff || uvOff > MAXULONG || uvPitch < minUvPitch || uvPitch > 0xFFFFu) {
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
    if (QcdxAllocIsTiled(alloc)) return FALSE;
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

static VOID QcdxSetMpoPresentId(QCDX_ADAPTER *a, ULONG layer, ULONGLONG presentId) {
    if (!a || layer >= QCDX_MAX_MPO_PLANES || presentId == 0ULL) return;
    /*
     * dxgmms2!VidSchiDoesVSyncMatchFlip compares flip.PresentId == vsync.PresentId with
     * exact equality (cmp; b.ne), NOT <=. Always store the exact latest PresentId without
     * monotonic max() clamping so mode switches or TDR PresentId resets never stall VSync.
     */
    InterlockedExchange64(&a->MpoPresentId[layer], (LONG64)presentId);
    InterlockedExchange(&a->MpoPlaneActive[layer], 1);
}

static NTSTATUS QcdxVirtHandleFlip(QCDX_ADAPTER *a, ULONG segment, ULONGLONG addr,
                                   const QCDX_ALLOCATION *alloc,
                                   BOOLEAN hasPresentId, ULONGLONG presentId) {
    if (!a || a->NumVidPnSources < 2u) return STATUS_INVALID_PARAMETER;
    a->VirtDisplay.ScanoutSegment = segment;
    a->VirtDisplay.ScanoutAddress = addr;
    if (a->VirtDisplay.PhysDpMode && a->VirtDisplay.PhysDpActive &&
        segment == 1u && QcdxDpuDpActive(a) && a->Memory.Segment.Physical != 0ULL) {
        ULONG vw = a->VirtDisplay.Width ? a->VirtDisplay.Width : 1920u;
        ULONG vh = a->VirtDisplay.Height ? a->VirtDisplay.Height : 1080u;
        ULONG fmt = alloc ? alloc->Info.format : (ULONG)D3DDDIFMT_X8R8G8B8;
        ULONG bpp = (fmt == 10u || fmt == D3DDDIFMT_A16B16G16R16F) ? 8u : 4u;
        ULONG minPitch = vw * bpp;
        ULONG maxPitch = minPitch * 4u;
        ULONG pitch = a->VirtDisplay.Stride ? a->VirtDisplay.Stride : ((minPitch + 255u) & ~255u);
        ULONG dataOff = 0u, metaOff = 0u, metaPitch = 0u;
        ULONG surfW = vw, surfH = vh;
        BOOLEAN isTiled = FALSE, isUbwc = FALSE;

        if (alloc) {
            isUbwc = QcdxAllocIsUbwc(alloc);
            isTiled = QcdxAllocIsTiled(alloc);
            const qct_subresource_info_t *sr = &alloc->Info.subresources[0];
            if (sr->width >= vw) surfW = sr->width;
            if (sr->height >= vh) surfH = sr->height;
            ULONG candPitch = sr->depth;
            if (candPitch < minPitch || candPitch > maxPitch) candPitch = sr->pitchBytes;
            if (candPitch >= minPitch && candPitch <= maxPitch) pitch = candPitch;
            ULONG candOff = sr->offsetBytes;
            if (isUbwc) {
                if (sr->planarOffset1 != 0u && sr->planarPitch1 != 0u) {
                    metaPitch = sr->planarPitch1;
                    ULONG cMeta = candOff;
                    ULONG cData = candOff + sr->planarOffset1;
                    if (cData >= candOff && (ULONGLONG)cData < alloc->AlignedSize &&
                        (ULONGLONG)cMeta < alloc->AlignedSize) {
                        metaOff = cMeta;
                        dataOff = cData;
                    }
                } else {
                    metaPitch = sr->ubwcFlagPitch;
                    ULONG rawFlagOff = sr->ubwcFlagOffset;
                    ULONG cMeta = (rawFlagOff == 0u && candOff > 0u) ? 0u : (candOff + rawFlagOff);
                    if ((ULONGLONG)candOff < alloc->AlignedSize && (ULONGLONG)cMeta < alloc->AlignedSize) {
                        dataOff = candOff;
                        metaOff = cMeta;
                    }
                }
            } else if (candOff && (ULONGLONG)candOff < alloc->AlignedSize) {
                dataOff = candOff;
            }
        }

        ULONGLONG segOff = addr;
        if (segOff >= QCDX_SEGMENT_ADDRESS) segOff -= QCDX_SEGMENT_ADDRESS;
        if (segOff < a->Memory.Segment.Size) {
            ULONGLONG segPhys = a->Memory.Segment.Physical + segOff;
            QCDX_DPU_DP_FLIP dpFlip;
            RtlZeroMemory(&dpFlip, sizeof(dpFlip));
            dpFlip.Physical      = segPhys + dataOff;
            dpFlip.MetaPhysical  = isUbwc ? (segPhys + metaOff) : 0ULL;
            dpFlip.Pitch         = pitch;
            dpFlip.MetaPitch     = isUbwc ? metaPitch : 0u;
            dpFlip.Format        = fmt;
            dpFlip.Width         = vw;
            dpFlip.Height        = vh;
            dpFlip.SurfaceWidth  = surfW;
            dpFlip.SurfaceHeight = surfH;
            dpFlip.IsTiled       = isTiled;
            dpFlip.IsUbwc        = isUbwc;
            (VOID)QcdxDpuDpFlip(a, &dpFlip);
        }
    }
    if (hasPresentId && presentId != 0ULL) {
        InterlockedExchange64(&a->VirtDisplay.PresentId, (LONG64)presentId);
        InterlockedExchange(&a->VirtDisplay.Plane0Active, 1);
    }
    InterlockedIncrement64(&a->VirtDisplay.FlipCount);
    return STATUS_SUCCESS;
}

static NTSTATUS SetVidPnSourceAddressEx(HANDLE adapter, const DXGKARG_SETVIDPNSOURCEADDRESS *p,
                                        BOOLEAN isDirectFlip, BOOLEAN hasPresentId, ULONGLONG presentId) {
    QCDX_ADAPTER *a = adapter;
    if (a && p && p->VidPnSourceId == 1u && a->NumVidPnSources >= 2u) {
        return QcdxVirtHandleFlip(a, p->PrimarySegment, (ULONGLONG)p->PrimaryAddress.QuadPart,
                                  (const QCDX_ALLOCATION *)p->hAllocation,
                                  hasPresentId, presentId);
    }
    if (!a || !p || p->VidPnSourceId || !a->Framebuffer || !a->Memory.Segment.Cpu) {
        if (a) QcdxTraceRecord(a, 0xF1u, p ? p->VidPnSourceId : 0xDEADu,
                               p ? p->PrimarySegment : 0u, 1u, STATUS_INVALID_PARAMETER);
        return STATUS_INVALID_PARAMETER;
    }
    InterlockedExchange64(&a->LastFlipTime, (LONG64)KeQueryInterruptTime());
    for (ULONG li = 1u; li < QCDX_MAX_MPO_PLANES; li++) {
        a->MpoLayers[li].Enabled = FALSE;
    }
    if (a->LtpoActive) {
        InterlockedExchange(&a->LtpoWakePending, 1);
        QcdxWakeDisplay(a);
    }
    QCDX_ALLOCATION *alloc = p->hAllocation;
    ULONG bpp = (alloc && (alloc->Info.format == 10u || alloc->Info.format == D3DDDIFMT_A16B16G16R16F)) ? 8u : 4u;
    ULONG minPitch = a->DisplayInfo.Width * bpp;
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
            flip.WddmAddress = (ULONGLONG)p->PrimaryAddress.QuadPart;
            flip.StageCount = 1u;
            flip.IsDirectFlip = isDirectFlip;
            flip.FastSinglePlane = TRUE;
            flip.Stages[0].Physical = segPhys + dataOffset;
            flip.Stages[0].MetaPhysical = segPhys + metaOffset;
            flip.Stages[0].Pitch = pitch;
            flip.Stages[0].MetaPitch = metaPitch;
            flip.Stages[0].Format = alloc ? alloc->Info.format : (ULONG)a->DisplayInfo.ColorFormat;
            flip.Stages[0].ColorSpace = a->LastPlane0ColorSpace;
            if ((flip.Stages[0].Format == 10u || flip.Stages[0].Format == D3DDDIFMT_A16B16G16R16F) &&
                !QcdxIsScRgbColorSpace((D3DDDI_COLOR_SPACE_TYPE)flip.Stages[0].ColorSpace)) {
                flip.Stages[0].ColorSpace = (ULONG)D3DDDI_COLOR_SPACE_RGB_FULL_G10_NONE_P709;
            }
            flip.Stages[0].Rotation = (ULONG)D3DDDI_ROTATION_IDENTITY;
            flip.Stages[0].TileUbwcFlags = alloc ? alloc->Info.allocFlags : 0u;
            flip.Stages[0].PipePair = 0u;
            flip.Stages[0].FullScreenRgb = TRUE;
            flip.Stages[0].IsTiled = isTiled;
            flip.Stages[0].IsUbwc = isUbwc;
            flip.HasPresentId[0] = hasPresentId;
            flip.PresentId[0] = presentId;
            if (NT_SUCCESS(QcdxDpuQueue(a, &flip))) {
                a->ScanoutPitch = pitch;
                if (!a->ScanoutAddress) {
                    a->ScanoutAddress = (ULONGLONG)p->PrimaryAddress.QuadPart;
                }
                if (hasPresentId && presentId != 0ULL && !InterlockedCompareExchange(&a->MpoPlaneActive[0], 0, 0)) {
                    QcdxSetMpoPresentId(a, 0u, presentId);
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
    if (hasPresentId && presentId != 0ULL) {
        QcdxSetMpoPresentId(a, 0u, presentId);
    }
    InterlockedExchange(&a->FlipPending, 1);
    QcdxWakeDisplay(a);
    if (isDirectFlip) {
        InterlockedIncrement64(&a->DirectFlipCount);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY SetVidPnSourceAddress(HANDLE adapter, const DXGKARG_SETVIDPNSOURCEADDRESS *p) {
    QCDX_ADAPTER *a = adapter;
    if (a) InterlockedIncrement(&a->SetAddrCalls);
    return SetVidPnSourceAddressEx(adapter, p, FALSE, FALSE, 0ULL);
}

static NTSTATUS APIENTRY OverlayAddress(HANDLE adapter, const DXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY *p) {
    QCDX_ADAPTER *a = adapter;
    ULONG maxSources = (a && a->NumVidPnSources >= 2u) ? 2u : 1u;
    if (!p || p->VidPnSourceId >= maxSources || p->PlaneCount > 1u ||
        (p->PlaneCount && (!p->pPlanes || p->pPlanes[0].LayerIndex))) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!p->PlaneCount || !p->pPlanes[0].Enabled) return STATUS_SUCCESS;
    DXGKARG_SETVIDPNSOURCEADDRESS addr = {0};
    addr.VidPnSourceId = p->VidPnSourceId;
    addr.PrimarySegment = p->pPlanes[0].AllocationSegment;
    addr.PrimaryAddress = p->pPlanes[0].AllocationAddress;
    addr.hAllocation = p->pPlanes[0].hAllocation;
    return SetVidPnSourceAddress(adapter, &addr);
}

static NTSTATUS APIENTRY OverlayAddress2(HANDLE adapter, const DXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY2 *p) {
    QCDX_ADAPTER *a = adapter;
    ULONG maxSources = (a && a->NumVidPnSources >= 2u) ? 2u : 1u;
    if (!p || p->VidPnSourceId >= maxSources || p->PlaneCount > 1u ||
        (p->PlaneCount && (!p->pPlanes || p->pPlanes[0].LayerIndex))) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!p->PlaneCount || !p->pPlanes[0].Enabled) return STATUS_SUCCESS;
    DXGKARG_SETVIDPNSOURCEADDRESS addr = {0};
    addr.VidPnSourceId = p->VidPnSourceId;
    addr.PrimarySegment = p->pPlanes[0].AllocationSegment;
    addr.PrimaryAddress = p->pPlanes[0].AllocationAddress;
    addr.hAllocation = p->pPlanes[0].hAllocation;
    addr.Flags = p->Flags;
    return SetVidPnSourceAddress(adapter, &addr);
}

static NTSTATUS APIENTRY OverlayAddress3(HANDLE adapter, DXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY3 *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p) return STATUS_INVALID_PARAMETER;
    InterlockedIncrement(&a->OverlayAddr3Calls);
    p->OutputFlags.Value = 0;
    if (p->VidPnSourceId == 1u && a->NumVidPnSources >= 2u) {
        if (!p->PlaneCount || !p->ppPlanes) return STATUS_SUCCESS;
        for (UINT idx = 0u; idx < p->PlaneCount; idx++) {
            DXGK_MULTIPLANE_OVERLAY_PLANE3 *pl = p->ppPlanes[idx];
            if (!pl) continue;
            pl->OutputFlags.Value = 0;
            if (pl->LayerIndex != 0u) continue;
            if (!pl->InputFlags.Enabled) {
                if (pl->PresentId != 0ULL) {
                    InterlockedExchange64(&a->VirtDisplay.PresentId, (LONG64)pl->PresentId);
                    InterlockedExchange(&a->VirtDisplay.Plane0Active, 1);
                }
                continue;
            }
            ULONG seg = 2u;
            ULONGLONG segAddr = 0ULL;
            const QCDX_ALLOCATION *alloc1 = NULL;
            if (pl->ContextCount && pl->ppContextData && pl->ppContextData[0]) {
                seg = pl->ppContextData[0]->SegmentId;
                segAddr = (ULONGLONG)pl->ppContextData[0]->SegmentAddress.QuadPart;
                alloc1 = (const QCDX_ALLOCATION *)pl->ppContextData[0]->hAllocation;
            }
            (VOID)QcdxVirtHandleFlip(a, seg, segAddr, alloc1, TRUE, pl->PresentId);
        }
        return STATUS_SUCCESS;
    }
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
            ULONG prevHz = a->RefreshRate;
            a->RefreshRate = desiredHz;
            InterlockedExchange(&a->LtpoWakePending, 1);
            QcdxWakeDisplay(a);
            if (prevHz != desiredHz) {
                QcdxTraceRecord(a, 0xF7u, 0xD0020000u | (desiredHz & 0xFFFFu),
                                p->Duration, prevHz, STATUS_SUCCESS);
            }
        }
    }

    ULONG maxPlanes = QcdxDpuMaxMpoPlanes(a);
    if (a->EnableDirectFlipMpo < 2u || maxPlanes < 2u) {
        if (p->PlaneCount > QCDX_MAX_MPO_PLANES || (p->PlaneCount && !p->ppPlanes)) {
            QcdxTraceRecord(a, 0xF2u, p->PlaneCount, 0xFFF0u, 3u, STATUS_INVALID_PARAMETER);
            return STATUS_INVALID_PARAMETER;
        }
        if (!p->PlaneCount) return STATUS_SUCCESS;
        DXGK_MULTIPLANE_OVERLAY_PLANE3 *plane0 = NULL;
        for (UINT idx = 0; idx < p->PlaneCount; idx++) {
            DXGK_MULTIPLANE_OVERLAY_PLANE3 *pl = p->ppPlanes[idx];
            if (!pl || pl->LayerIndex >= QCDX_MAX_MPO_PLANES) {
                QcdxTraceRecord(a, 0xF2u, p->PlaneCount, pl ? pl->LayerIndex : 0xFFFFu, 3u, STATUS_INVALID_PARAMETER);
                return STATUS_INVALID_PARAMETER;
            }
            pl->OutputFlags.Value = 0;
            if (!pl->InputFlags.Enabled) {
                a->MpoLayers[pl->LayerIndex].Enabled = FALSE;
                if (pl->PresentId != 0ULL) {
                    a->MpoLayers[pl->LayerIndex].HasPresentId = TRUE;
                    a->MpoLayers[pl->LayerIndex].PresentId = pl->PresentId;
                    InterlockedExchange64(&a->MpoSubmittedId[pl->LayerIndex], (LONG64)pl->PresentId);
                    QcdxSetMpoPresentId(a, pl->LayerIndex, pl->PresentId);
                }
                continue;
            }
            if (pl->LayerIndex == 0u) {
                if (pl->PresentId != 0ULL) {
                    InterlockedExchange64(&a->MpoSubmittedId[0], (LONG64)pl->PresentId);
                }
                plane0 = pl;
            } else {
                /* Graceful single-plane degradation if overlay hardware was disabled mid-session:
                 * still complete Layer 1..3 PresentId and flip plane0 so the desktop never freezes. */
                a->MpoLayers[pl->LayerIndex].Enabled = FALSE;
                if (pl->PresentId != 0ULL) {
                    a->MpoLayers[pl->LayerIndex].HasPresentId = TRUE;
                    a->MpoLayers[pl->LayerIndex].PresentId = pl->PresentId;
                    InterlockedExchange64(&a->MpoSubmittedId[pl->LayerIndex], (LONG64)pl->PresentId);
                    QcdxSetMpoPresentId(a, pl->LayerIndex, pl->PresentId);
                }
            }
        }
        if (!plane0) return STATUS_SUCCESS;
        if (!plane0->ContextCount || !plane0->ppContextData || !plane0->ppContextData[0]) {
            QcdxTraceRecord(a, 0xF2u, p->PlaneCount, 0u, 5u, STATUS_INVALID_PARAMETER);
            return STATUS_INVALID_PARAMETER;
        }
        const DXGK_PRIMARYCONTEXTDATA *primary = plane0->ppContextData[0];
        DXGKARG_SETVIDPNSOURCEADDRESS addr = {0};
        addr.PrimarySegment = primary->SegmentId;
        addr.PrimaryAddress = primary->SegmentAddress;
        addr.hAllocation = primary->hAllocation;
        addr.Flags.FlipImmediate = plane0->InputFlags.FlipImmediate;
        addr.Flags.FlipOnNextVSync = plane0->InputFlags.FlipOnNextVSync;
        return SetVidPnSourceAddressEx(adapter, &addr, (a->EnableDirectFlipMpo >= 1u), TRUE, plane0->PresentId);
    }

    if (p->PlaneCount > maxPlanes || (p->PlaneCount && !p->ppPlanes)) {
        QcdxTraceRecord(a, 0xF2u, p->PlaneCount, 0xFFFFu, 3u, STATUS_INVALID_PARAMETER);
        return STATUS_INVALID_PARAMETER;
    }
    if (!p->PlaneCount) return STATUS_SUCCESS;

    /*
     * WDDM MPO3 partial-plane update + Z-order convention (up to 4 planes: 2 VIG + 2 DMA):
     *   - p->ppPlanes[] only lists planes whose state changed in this call; any omitted
     *     LayerIndex retains its persistent state in a->MpoLayers[].
     *   - A plane with InputFlags.Enabled == 0 disables that layer and STILL carries a
     *     PresentId that MUST be reported in CrtcVsyncWithMultiPlaneOverlay2 so dxgmms2
     *     completes its VidSchFlipQueue entry without timing out (TDR_REASON=3).
     *   - Higher LayerIndex is BOTTOM (LM STAGE_0); LayerIndex 0 is TOP (LM STAGE_{N-1}).
     */
    QCDX_MPO_LAYER_STATE next[QCDX_MAX_MPO_PLANES];
    RtlCopyMemory(next, a->MpoLayers, sizeof(next));

    LONG dispW = (LONG)a->DisplayInfo.Width;
    LONG dispH = (LONG)a->DisplayInfo.Height;
    UINT seenLayers = 0u;
    DXGK_MULTIPLANE_OVERLAY_PLANE3 *hdrMetaPlane = NULL;

    for (UINT idx = 0; idx < p->PlaneCount; idx++) {
        DXGK_MULTIPLANE_OVERLAY_PLANE3 *pl = p->ppPlanes[idx];
        if (!pl || pl->LayerIndex >= maxPlanes || (seenLayers & (1u << pl->LayerIndex)) != 0u) {
            QcdxTraceRecord(a, 0xF2u, p->PlaneCount, pl ? pl->LayerIndex : 0xFFFFu, 6u, STATUS_INVALID_PARAMETER);
            return STATUS_INVALID_PARAMETER;
        }
        seenLayers |= (1u << pl->LayerIndex);
        pl->OutputFlags.Value = 0;
        ULONG li = pl->LayerIndex;

        if (!pl->InputFlags.Enabled) {
            next[li].Enabled = FALSE;
            if (pl->PresentId != 0ULL) {
                next[li].HasPresentId = TRUE;
                next[li].PresentId = pl->PresentId;
                InterlockedExchange64(&a->MpoSubmittedId[li], (LONG64)pl->PresentId);
            }
            continue;
        }

        if (!pl->ContextCount || !pl->ppContextData || !pl->ppContextData[0]) {
            QcdxTraceRecord(a, 0xF2u, li, pl->ContextCount, 7u, STATUS_INVALID_PARAMETER);
            return STATUS_INVALID_PARAMETER;
        }
        const DXGK_PRIMARYCONTEXTDATA *ctx = pl->ppContextData[0];
        if (ctx->SegmentId != 1u || !a->Framebuffer || !a->Memory.Segment.Cpu) {
            QcdxTraceRecord(a, 0xF2u, li, ctx->SegmentId, 8u, STATUS_INVALID_PARAMETER);
            return STATUS_INVALID_PARAMETER;
        }
        const QCDX_ALLOCATION *alloc = ctx->hAllocation;
        const DXGK_MULTIPLANE_OVERLAY_ATTRIBUTES3 *attr = &pl->PlaneAttributes;

        BOOLEAN isYuv = FALSE;
        ULONG canonFmt = alloc ? alloc->Info.format : (ULONG)a->DisplayInfo.ColorFormat;
        if (alloc && !QcdxMpoFormatInfo(a, alloc->Info.format, TRUE, &isYuv, &canonFmt)) {
            QcdxTraceRecord(a, 0xF2u, li, alloc->Info.format, 9u, STATUS_INVALID_PARAMETER);
            return STATUS_INVALID_PARAMETER;
        }

        BOOLEAN fullScreenRgb = !isYuv &&
                                (attr->Rotation == 0 || attr->Rotation == D3DDDI_ROTATION_IDENTITY) &&
                                (!alloc || (alloc->Info.subresources[0].width == a->DisplayInfo.Width &&
                                            alloc->Info.subresources[0].height == a->DisplayInfo.Height)) &&
                                attr->SrcRect.left == 0 && attr->SrcRect.top == 0 &&
                                attr->SrcRect.right == dispW && attr->SrcRect.bottom == dispH &&
                                attr->DstRect.left == 0 && attr->DstRect.top == 0 &&
                                attr->DstRect.right == dispW && attr->DstRect.bottom == dispH &&
                                attr->ClipRect.left <= 0 && attr->ClipRect.top <= 0 &&
                                attr->ClipRect.right >= dispW && attr->ClipRect.bottom >= dispH;

        ULONGLONG segOff = (ULONGLONG)ctx->SegmentAddress.QuadPart;
        if (segOff >= QCDX_SEGMENT_ADDRESS) segOff -= QCDX_SEGMENT_ADDRESS;
        ULONG surfW = a->DisplayInfo.Width, surfH = a->DisplayInfo.Height;
        ULONG pitch = 0u, dataOff = 0u, plane1Off = 0u, plane1Pitch = 0u;
        ULONG metaOff = 0u, metaPitch = 0u, meta1Off = 0u, meta1Pitch = 0u;
        BOOLEAN tiled = FALSE, ubwc = FALSE;
        RECT effSrc = attr->SrcRect, effDst = attr->DstRect;
        SIZE_T bytes = 0;

        if (fullScreenRgb) {
            if (!QcdxExtractRgbLayout(a, alloc, a->DisplayInfo.Width, a->DisplayInfo.Height,
                                      &pitch, &dataOff, &metaOff, &metaPitch, &tiled, &ubwc)) {
                QcdxTraceRecord(a, 0xF2u, li, canonFmt, 10u, STATUS_INVALID_PARAMETER);
                return STATUS_INVALID_PARAMETER;
            }
            bytes = (SIZE_T)pitch * a->DisplayInfo.Height;
            ULONGLONG reqEnd = tiled ? (alloc ? alloc->AlignedSize : ((ULONGLONG)dataOff + bytes))
                                     : ((ULONGLONG)dataOff + bytes);
            if (segOff > a->Memory.Segment.Size || reqEnd > a->Memory.Segment.Size - segOff) {
                QcdxTraceRecord(a, 0xF2u, li, (uint32_t)segOff, 11u, STATUS_INVALID_PARAMETER);
                return STATUS_INVALID_PARAMETER;
            }
            effSrc.left = 0; effSrc.top = 0; effSrc.right = dispW; effSrc.bottom = dispH;
            effDst = effSrc;
        } else {
            if (!alloc) {
                QcdxTraceRecord(a, 0xF2u, li, canonFmt, 12u, STATUS_INVALID_PARAMETER);
                return STATUS_INVALID_PARAMETER;
            }
            if (!QcdxExtractOverlayLayout(a, alloc, isYuv, canonFmt,
                                          &surfW, &surfH, &pitch, &dataOff,
                                          &plane1Off, &plane1Pitch, &metaOff, &metaPitch,
                                          &meta1Off, &meta1Pitch, &tiled, &ubwc)) {
                QcdxTraceRecord(a, 0xF2u, li, alloc->Info.format, 13u, STATUS_INVALID_PARAMETER);
                return STATUS_INVALID_PARAMETER;
            }
            ULONGLONG allocSz = alloc->AlignedSize ? alloc->AlignedSize : alloc->Info.allocationSize;
            if (segOff > a->Memory.Segment.Size || allocSz > a->Memory.Segment.Size - segOff) {
                QcdxTraceRecord(a, 0xF2u, li, (uint32_t)segOff, 14u, STATUS_INVALID_PARAMETER);
                return STATUS_INVALID_PARAMETER;
            }
            BOOLEAN is420 = (canonFmt == 103u || canonFmt == 104u);
            if (!QcdxClipMpoRects(&attr->SrcRect, &attr->DstRect, &attr->ClipRect,
                                  surfW, surfH, dispW, dispH, isYuv, is420,
                                  (ULONG)attr->Rotation, ubwc,
                                  &effSrc, &effDst)) {
                QcdxTraceRecord(a, 0xF2u, li, canonFmt, 15u, STATUS_INVALID_PARAMETER);
                return STATUS_INVALID_PARAMETER;
            }
            bytes = (SIZE_T)allocSz;
        }

        ULONGLONG segPhys = a->Memory.Segment.Physical + segOff;
        next[li].Enabled = TRUE;
        next[li].FullScreenRgb = fullScreenRgb;
        next[li].IsYuv = isYuv;
        next[li].IsTiled = tiled;
        next[li].IsUbwc = ubwc;
        next[li].AlphaBlend = (attr->Blend.Value & 1u) != 0u;
        next[li].Format = canonFmt;
        next[li].ColorSpace = (ULONG)attr->ColorSpaceType;
        next[li].Rotation = fullScreenRgb ? (ULONG)D3DDDI_ROTATION_IDENTITY : (ULONG)attr->Rotation;
        next[li].TileUbwcFlags = alloc ? alloc->Info.allocFlags : 0u;
        next[li].WddmAddress = (ULONGLONG)ctx->SegmentAddress.QuadPart;
        next[li].SegOffset = segOff + dataOff;
        next[li].Bytes = bytes;
        next[li].Physical = segPhys + dataOff;
        next[li].Plane1Physical = (plane1Pitch != 0u) ? (segPhys + plane1Off) : 0ULL;
        next[li].MetaPhysical = ubwc ? (segPhys + metaOff) : 0ULL;
        next[li].Meta1Physical = (ubwc && meta1Pitch != 0u) ? (segPhys + meta1Off) : 0ULL;
        next[li].Pitch = pitch;
        next[li].Plane1Pitch = plane1Pitch;
        next[li].MetaPitch = metaPitch;
        next[li].Meta1Pitch = meta1Pitch;
        next[li].SrcX = (ULONG)effSrc.left;
        next[li].SrcY = (ULONG)effSrc.top;
        next[li].SrcWidth = (ULONG)(effSrc.right - effSrc.left);
        next[li].SrcHeight = (ULONG)(effSrc.bottom - effSrc.top);
        next[li].SurfaceWidth = surfW;
        next[li].SurfaceHeight = surfH;
        next[li].DstX = (ULONG)effDst.left;
        next[li].DstY = (ULONG)effDst.top;
        next[li].DstWidth = (ULONG)(effDst.right - effDst.left);
        next[li].DstHeight = (ULONG)(effDst.bottom - effDst.top);
        if (pl->PresentId != 0ULL) {
            next[li].HasPresentId = TRUE;
            next[li].PresentId = pl->PresentId;
            InterlockedExchange64(&a->MpoSubmittedId[li], (LONG64)pl->PresentId);
        }

        if (!hdrMetaPlane || li == 0u) {
            hdrMetaPlane = pl;
        }
    }

    if (hdrMetaPlane && a->EnableHdr10 != 0u && QcdxDpuEnabled(a)) {
        D3DDDI_COLOR_SPACE_TYPE p0CsEnum = hdrMetaPlane->PlaneAttributes.ColorSpaceType;
        ULONG p0Cs = (ULONG)p0CsEnum;
        BOOLEAN flipIsHdr = QcdxIsPqColorSpace(p0CsEnum) ||
                            (a->EnableHdrFp16 != 0u && QcdxIsScRgbColorSpace(p0CsEnum));
        if (hdrMetaPlane->PlaneAttributes.SDRWhiteLevel) {
            ULONG newWhite = (hdrMetaPlane->PlaneAttributes.SDRWhiteLevel * 80u) / 1000u;
            if (newWhite != a->SdrWhiteLevelNits) {
                a->SdrWhiteLevelNits = newWhite;
                if (a->HdrActive) {
                    QcdxDpuRefreshCursorColor(a);
                }
            }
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
            if (flipIsHdr && !a->HdrActive) {
                a->HdrActive = TRUE;
                InterlockedExchange(&a->HdrSyncPending, 1);
                QcdxWakeDisplay(a);
            } else if (!flipIsHdr && a->HdrActive &&
                       a->OutputWireColorSpace != (ULONG)D3DDDI_OUTPUT_WIRE_COLOR_SPACE_G2084_P2020) {
                a->HdrActive = FALSE;
                InterlockedExchange(&a->HdrSyncPending, 1);
                QcdxWakeDisplay(a);
            }
        }
    }

    /* Collect enabled layers in bottom-to-top order (highest LayerIndex -> LM STAGE_0) */
    ULONG stageLayers[QCDX_MAX_MPO_PLANES];
    ULONG stageCount = 0u;
    UINT enabledMask = 0u;
    for (INT li = (INT)maxPlanes - 1; li >= 0; li--) {
        if (next[li].Enabled) {
            stageLayers[stageCount++] = (ULONG)li;
            enabledMask |= (1u << (ULONG)li);
        }
    }
    if (stageCount == 0u) {
        RtlCopyMemory(a->MpoLayers, next, sizeof(next));
        for (ULONG li = 0u; li < QCDX_MAX_MPO_PLANES; li++) {
            if (next[li].HasPresentId && next[li].PresentId != 0ULL) {
                QcdxSetMpoPresentId(a, li, next[li].PresentId);
            }
        }
        return STATUS_SUCCESS;
    }

    /*
     * Dynamic SSPP pair allocation across SM8750 DPU 12.0:
     *   Pair 0 = VIG0+VIG1, Pair 1 = VIG2+VIG3 (YUV + scaling + 90/270 inline rotation)
     *   Pair 2 = DMA0+DMA1, Pair 3 = DMA2+DMA3 (1:1 RGB, 0/180 rotation, linear + UBWC)
     * Pass 1 reserves VIG pairs for all YUV/scaled/90-270 rotated stages.
     * Pass 2 assigns remaining free pairs (0..maxPairs-1) to 1:1 RGB stages.
     */
    ULONG maxPairs = (maxPlanes >= 4u) ? 4u : 2u;
    UCHAR stagePair[QCDX_MAX_MPO_PLANES];
    BOOLEAN stageNeedsVig[QCDX_MAX_MPO_PLANES];
    BOOLEAN pairUsed[4] = {FALSE, FALSE, FALSE, FALSE};
    for (ULONG s = 0u; s < stageCount; s++) {
        const QCDX_MPO_LAYER_STATE *st = &next[stageLayers[s]];
        ULONG rot = st->Rotation ? st->Rotation : (ULONG)D3DDDI_ROTATION_IDENTITY;
        stageNeedsVig[s] = st->IsYuv ||
                           (st->SrcWidth != st->DstWidth) ||
                           (st->SrcHeight != st->DstHeight) ||
                           (rot == (ULONG)D3DDDI_ROTATION_90) ||
                           (rot == (ULONG)D3DDDI_ROTATION_270);
        stagePair[s] = 0xFFu;
    }
    for (ULONG s = 0u; s < stageCount; s++) {
        if (!stageNeedsVig[s]) continue;
        for (ULONG pair = 0u; pair < 2u; pair++) {
            if (!pairUsed[pair]) {
                pairUsed[pair] = TRUE;
                stagePair[s] = (UCHAR)pair;
                break;
            }
        }
        if (stagePair[s] == 0xFFu) {
            QcdxTraceRecord(a, 0xF2u, stageCount, s, 17u, STATUS_INVALID_PARAMETER);
            return STATUS_INVALID_PARAMETER;
        }
    }
    for (ULONG s = 0u; s < stageCount; s++) {
        if (stagePair[s] != 0xFFu) continue;
        for (ULONG pair = 0u; pair < maxPairs; pair++) {
            if (!pairUsed[pair]) {
                pairUsed[pair] = TRUE;
                stagePair[s] = (UCHAR)pair;
                break;
            }
        }
        if (stagePair[s] == 0xFFu) {
            QcdxTraceRecord(a, 0xF2u, stageCount, s, 18u, STATUS_INVALID_PARAMETER);
            return STATUS_INVALID_PARAMETER;
        }
    }

    const QCDX_MPO_LAYER_STATE *s0 = &next[stageLayers[0]];
    QCDX_DPU_FLIP flip;
    RtlZeroMemory(&flip, sizeof(flip));
    flip.WddmAddress = s0->WddmAddress;
    flip.StageCount = stageCount;
    flip.IsDirectFlip = TRUE;
    flip.FastSinglePlane = (stageCount == 1u && s0->FullScreenRgb &&
                            (s0->Rotation == 0u || s0->Rotation == (ULONG)D3DDDI_ROTATION_IDENTITY));
    for (ULONG li = 0u; li < QCDX_MAX_MPO_PLANES; li++) {
        flip.HasPresentId[li] = next[li].HasPresentId;
        flip.PresentId[li] = next[li].PresentId;
    }
    for (ULONG s = 0u; s < stageCount; s++) {
        const QCDX_MPO_LAYER_STATE *src = &next[stageLayers[s]];
        QCDX_DPU_STAGE_FLIP *dst = &flip.Stages[s];
        dst->Physical = src->Physical;
        dst->Plane1Physical = src->Plane1Physical;
        dst->MetaPhysical = src->IsUbwc ? src->MetaPhysical : 0ULL;
        dst->Meta1Physical = src->IsUbwc ? src->Meta1Physical : 0ULL;
        dst->Pitch = src->Pitch;
        dst->Plane1Pitch = src->Plane1Pitch;
        dst->MetaPitch = src->MetaPitch;
        dst->Meta1Pitch = src->IsUbwc ? src->Meta1Pitch : 0u;
        dst->Format = src->Format;
        dst->ColorSpace = src->ColorSpace;
        dst->Rotation = src->Rotation ? src->Rotation : (ULONG)D3DDDI_ROTATION_IDENTITY;
        dst->TileUbwcFlags = src->TileUbwcFlags;
        dst->SrcX = src->SrcX;
        dst->SrcY = src->SrcY;
        dst->SrcWidth = src->SrcWidth;
        dst->SrcHeight = src->SrcHeight;
        dst->SurfaceWidth = src->SurfaceWidth;
        dst->SurfaceHeight = src->SurfaceHeight;
        dst->DstX = src->DstX;
        dst->DstY = src->DstY;
        dst->DstWidth = src->DstWidth;
        dst->DstHeight = src->DstHeight;
        dst->PipePair = flip.FastSinglePlane ? 0u : stagePair[s];
        dst->FullScreenRgb = src->FullScreenRgb;
        dst->AlphaBlend = (s > 0u) ? src->AlphaBlend : FALSE;
        dst->IsTiled = src->IsTiled;
        dst->IsUbwc = src->IsUbwc;
    }

    InterlockedExchange64(&a->LastFlipTime, (LONG64)KeQueryInterruptTime());
    if (a->LtpoActive) {
        InterlockedExchange(&a->LtpoWakePending, 1);
        QcdxWakeDisplay(a);
    }

    NTSTATUS status = QcdxDpuQueue(a, &flip);
    if (!NT_SUCCESS(status)) {
        ULONG topIdx = stageCount - 1u;
        QcdxTraceRecord(a, 0xF2u,
                        ((flip.Stages[0].Format & 0xFFFFu) << 16) | (flip.Stages[topIdx].Format & 0xFFFFu),
                        ((stageCount & 0xFu) << 12) |
                        ((flip.FastSinglePlane ? 0u : 1u) << 0) |
                        ((stageCount > 1u ? 2u : 0u)) |
                        (flip.Stages[0].IsUbwc ? 4u : 0u) | (flip.Stages[topIdx].IsUbwc ? 8u : 0u),
                        16u, status);
        return status;
    }

    RtlCopyMemory(a->MpoLayers, next, sizeof(next));
    a->ScanoutSegment = 1u;
    a->ScanoutOffset = s0->SegOffset;
    a->ScanoutBytes = s0->Bytes;
    a->ScanoutCpu = (s0->IsTiled || !s0->FullScreenRgb) ? NULL : (a->Memory.Segment.Cpu + (SIZE_T)s0->SegOffset);
    a->ScanoutPitch = s0->Pitch;
    if (!a->ScanoutAddress) {
        a->ScanoutAddress = s0->WddmAddress;
    }
    for (ULONG li = 0u; li < QCDX_MAX_MPO_PLANES; li++) {
        if (next[li].HasPresentId && next[li].PresentId != 0ULL &&
            !InterlockedCompareExchange(&a->MpoPlaneActive[li], 0, 0)) {
            QcdxSetMpoPresentId(a, li, next[li].PresentId);
        }
    }
    if (InterlockedCompareExchange(&a->MpoTraceBudget, 0, 0) > 0 &&
        InterlockedDecrement(&a->MpoTraceBudget) >= 0) {
        QcdxTraceRecord(a, 0xF3u,
                        0x80000000u |
                        ((p->PlaneCount & 0xFu) << 24) |
                        ((seenLayers & 0xFu) << 20) |
                        ((enabledMask & 0xFu) << 16) |
                        ((flip.FastSinglePlane ? 1u : 0u) << 12) |
                        ((stageCount & 0xFu) << 8) |
                        ((ULONG)InterlockedCompareExchange(&a->VsyncTypeMask, 0, 0) & 0xFFu),
                        (ULONG)(next[0].PresentId & 0xFFFFFFFFULL),
                        (ULONG)(next[1].PresentId & 0xFFFFFFFFULL),
                        (NTSTATUS)((((ULONG)ReadAcquire64(&a->MpoPresentId[0]) & 0xFFFFu) << 16) |
                                   ((ULONG)InterlockedCompareExchange(&a->VsyncNotifyCount, 0, 0) & 0xFFFFu)));
    }
    InterlockedIncrement64(&a->DirectFlipCount);
    if (stageCount > 1u || !flip.FastSinglePlane) {
        LONG64 mpoN = InterlockedIncrement64(&a->MpoFlipCount);
        if (mpoN == 1 || (mpoN % 500) == 0) {
            ULONG topIdx = stageCount - 1u;
            QcdxTraceRecord(a, 0xFFu,
                            ((flip.Stages[0].Format & 0xFFFFu) << 16) | (flip.Stages[topIdx].Format & 0xFFFFu),
                            ((flip.Stages[0].ColorSpace & 0xFFFFu) << 16) | (flip.Stages[topIdx].ColorSpace & 0xFFFFu),
                            ((stageCount & 0xFu) << 8) |
                            ((flip.FastSinglePlane ? 0u : 1u) << 0) |
                            ((stageCount > 1u ? 2u : 0u)) |
                            (flip.Stages[0].IsUbwc ? 4u : 0u) | (flip.Stages[topIdx].IsUbwc ? 8u : 0u) |
                            (flip.Stages[topIdx].AlphaBlend ? 16u : 0u),
                            (NTSTATUS)(uint32_t)mpoN);
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY PostMultiPlaneOverlayPresent(HANDLE adapter, const DXGKARG_POSTMULTIPLANEOVERLAYPRESENT *p) {
    UNREFERENCED_PARAMETER(adapter);
    if (!p) return STATUS_INVALID_PARAMETER;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY OverlayCaps(HANDLE adapter, DXGKARG_GETMULTIPLANEOVERLAYCAPS *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p) return STATUS_INVALID_PARAMETER;
    if (p->VidPnSourceId == 1u && a && a->NumVidPnSources >= 2u) {
        p->MaxPlanes = 1u;
        p->MaxRGBPlanes = 1u;
        p->MaxYUVPlanes = 0u;
        p->OverlayCaps.Value = 0u;
        p->OverlayCaps.Immediate = 1u;
        ULONG one = 0x3F800000u;
        RtlCopyMemory(&p->MaxStretchFactor, &one, sizeof(one));
        RtlCopyMemory(&p->MaxShrinkFactor, &one, sizeof(one));
        return STATUS_SUCCESS;
    }
    if (p->VidPnSourceId) return STATUS_INVALID_PARAMETER;
    if (a) InterlockedIncrement(&a->OverlayCapsCalls);
    ULONG maxPlanes = (a && a->DisplayActive && a->EnableDirectFlipMpo >= 2u && QcdxDpuEnabled(a))
                      ? QcdxDpuMaxMpoPlanes(a) : 1u;
    if (maxPlanes >= 2u) {
        p->MaxPlanes = maxPlanes;
        p->MaxRGBPlanes = maxPlanes;
        p->MaxYUVPlanes = 2u;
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
    QCDX_ADAPTER *a = adapter;
    ULONG maxSources = (a && a->NumVidPnSources >= 2u) ? 2u : 1u;
    if (!p || p->VidPnSourceId >= maxSources) return STATUS_INVALID_PARAMETER;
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
    InterlockedIncrement(&a->OverlaySupport3Calls);
    p->Supported = FALSE;
    p->ReturnInfo.Value = 0;
    if (!a->DisplayActive || p->PostCompositionCount) {
        a->LastMpoRejectInfo = 0xE0010000u | (p->PostCompositionCount & 0xFFFFu);
        return STATUS_SUCCESS;
    }
    if (!p->PlaneCount) {
        p->Supported = TRUE;
        return STATUS_SUCCESS;
    }
    /*
     * Partition Source 1 (Virtual Display) planes from Source 0 (Physical OLED) planes so both
     * pure Target 1 probes and mixed multi-display Extended Mode probes are validated accurately.
     */
    const DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 *src0Planes[QCDX_MAX_MPO_PLANES];
    UINT src0Count = 0u;
    UINT src1Count = 0u;
    if (!p->ppPlanes) return STATUS_SUCCESS;
    for (UINT idx = 0u; idx < p->PlaneCount; idx++) {
        const DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 *pl = p->ppPlanes[idx];
        if (!pl) return STATUS_SUCCESS;
        if (pl->VidPnSourceId == 1u) {
            if (a->NumVidPnSources < 2u || !a->VirtDisplay.Connected || !a->VirtDisplay.Active) {
                return STATUS_SUCCESS;
            }
            src1Count++;
            if (src1Count > 1u || pl->LayerIndex != 0u) return STATUS_SUCCESS;
            const DXGK_MULTIPLANE_OVERLAY_ATTRIBUTES3 *va = &pl->PlaneAttributes;
            if ((va->Flags.Value & 0x3u) != 0u || (va->Blend.Value & 0x1u) != 0u) return STATUS_SUCCESS;
            if (va->Rotation != D3DDDI_ROTATION_IDENTITY) return STATUS_SUCCESS;
            if (QcdxIsHlgColorSpace(va->ColorSpaceType)) return STATUS_SUCCESS;
            LONG vw = (LONG)a->VirtDisplay.Width;
            LONG vh = (LONG)a->VirtDisplay.Height;
            if (va->SrcRect.left != 0 || va->SrcRect.top != 0 ||
                va->SrcRect.right != vw || va->SrcRect.bottom != vh ||
                va->DstRect.left != 0 || va->DstRect.top != 0 ||
                va->DstRect.right != vw || va->DstRect.bottom != vh) {
                return STATUS_SUCCESS;
            }
        } else if (pl->VidPnSourceId == 0u) {
            if (src0Count >= QCDX_MAX_MPO_PLANES) {
                a->LastMpoRejectInfo = 0xE0050000u | (p->PlaneCount & 0xFFFFu);
                return STATUS_SUCCESS;
            }
            src0Planes[src0Count++] = pl;
        } else {
            return STATUS_SUCCESS;
        }
    }
    if (src0Count == 0u) {
        p->Supported = TRUE;
        return STATUS_SUCCESS;
    }
    ULONG maxPlanes = QcdxDpuMaxMpoPlanes(a);
    if (a->EnableDirectFlipMpo < 2u || maxPlanes < 2u) {
        if (src0Count > 1u) return STATUS_SUCCESS;
        const DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 *plane = src0Planes[0];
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

    if (src0Count > maxPlanes) {
        a->LastMpoRejectInfo = 0xE0050000u | (src0Count & 0xFFFFu);
        return STATUS_SUCCESS;
    }
    LONG dispW = (LONG)a->DisplayInfo.Width;
    LONG dispH = (LONG)a->DisplayInfo.Height;

    /* Find highest LayerIndex (bottommost stage) and validate cross-plane color space */
    UINT maxLayerIdx = 0u;
    BOOLEAN anyHdrPlane = a->HdrActive;
    BOOLEAN allHdrCompatible = TRUE;
    for (UINT idx = 0u; idx < src0Count; idx++) {
        const DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 *plane = src0Planes[idx];
        if (!plane) return STATUS_SUCCESS;
        if (plane->LayerIndex > maxLayerIdx) maxLayerIdx = plane->LayerIndex;
        D3DDDI_COLOR_SPACE_TYPE cs = plane->PlaneAttributes.ColorSpaceType;
        if (QcdxIsHlgColorSpace(cs)) {
            a->LastMpoRejectInfo = 0xE0020000u | ((ULONG)cs & 0xFFFFu);
            return STATUS_SUCCESS;
        }
        BOOLEAN isPq = QcdxIsPqColorSpace(cs);
        BOOLEAN isScRgb = QcdxIsScRgbColorSpace(cs);
        if (QcdxIsHdrColorSpace(cs)) anyHdrPlane = TRUE;
        if (isScRgb) {
            /* SM8750 SSPP_FP16 (+0x200) converts linear scRGB FP16 -> BT.2020 PQ per pipe
             * (with FP16_UNMULT + LM Coverage blend for premultiplied overlays). */
            const QCDX_ALLOCATION *pa = plane->hAllocation;
            BOOLEAN isFp16Alloc = (!pa || pa->Info.format == 10u || pa->Info.format == D3DDDIFMT_A16B16G16R16F);
            if (!a->EnableHdrFp16 || !isFp16Alloc) {
                if (src0Count >= 2u) {
                    a->LastMpoRejectInfo = 0xE0030000u | ((ULONG)cs & 0xFFFFu);
                    return STATUS_SUCCESS;
                }
                allHdrCompatible = FALSE;
            }
        } else if (!isPq) {
            allHdrCompatible = FALSE;
        }
    }
    if (src0Count >= 2u && anyHdrPlane && (!a->EnableHdr10 || !allHdrCompatible)) {
        a->LastMpoRejectInfo = 0xE0040000u | ((ULONG)src0Planes[0]->PlaneAttributes.ColorSpaceType & 0xFFu) |
                               (((ULONG)src0Planes[1]->PlaneAttributes.ColorSpaceType & 0xFFu) << 8);
        return STATUS_SUCCESS;
    }

    UINT seenLayers = 0u;
    UINT vigNeeded = 0u;
    for (UINT idx = 0u; idx < src0Count; idx++) {
        const DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 *plane = src0Planes[idx];
        if (!plane || plane->VidPnSourceId || plane->LayerIndex >= maxPlanes ||
            (seenLayers & (1u << plane->LayerIndex)) != 0u) {
            a->LastMpoRejectInfo = 0xE0050000u |
                                   (plane ? (((plane->VidPnSourceId & 0xFu) << 12) |
                                             ((plane->LayerIndex & 0xFu) << 8)) : 0xFF00u) |
                                   (idx & 0xFFu);
            return STATUS_SUCCESS;
        }
        seenLayers |= (1u << plane->LayerIndex);
        const DXGK_MULTIPLANE_OVERLAY_ATTRIBUTES3 *attr = &plane->PlaneAttributes;
        if ((attr->Flags.Value & 0x3u) != 0u) {
            a->LastMpoRejectInfo = 0xE0060000u | ((plane->LayerIndex & 0xFu) << 8) | (attr->Flags.Value & 0xFFu);
            return STATUS_SUCCESS;
        }
        if (QcdxIsHlgColorSpace(attr->ColorSpaceType)) {
            a->LastMpoRejectInfo = 0xE0070000u | ((ULONG)attr->ColorSpaceType & 0xFFFFu);
            return STATUS_SUCCESS;
        }
        if (attr->Blend.Value & ~1u) {
            a->LastMpoRejectInfo = 0xE0210000u | ((plane->LayerIndex & 0xFu) << 8) | (attr->Blend.Value & 0xFFu);
            return STATUS_SUCCESS;
        }

        /*
         * WDDM MPO3 Z-order:
         *   - Multi-plane (2..4): highest LayerIndex is BOTTOM (LM STAGE_0, must be opaque);
         *     all higher stages support premultiplied AlphaBlend.
         *   - Single-plane probe: DWM may probe top UI plane with AlphaBlend=1.
         */
        BOOLEAN isBottomOfStack = (src0Count >= 2u && plane->LayerIndex == maxLayerIdx);
        if (isBottomOfStack && (attr->Blend.Value & 0x1u) != 0u) {
            a->LastMpoRejectInfo = 0xE0180000u | (attr->Blend.Value & 0xFFFFu);
            return STATUS_SUCCESS;
        }

        const QCDX_ALLOCATION *alloc = plane->hAllocation;
        BOOLEAN isYuv = FALSE;
        ULONG canonFmt = 0u;
        if (alloc) {
            ULONG effSeg = alloc->Resident.SegmentId ? alloc->Resident.SegmentId : alloc->SegmentId;
            if (effSeg != 1u) {
                a->LastMpoRejectInfo = (plane->LayerIndex == 0u ? 0xE0090000u : 0xE0220000u) |
                                       (effSeg & 0xFFFFu);
                return STATUS_SUCCESS;
            }
            if (!QcdxMpoFormatInfo(a, alloc->Info.format, TRUE, &isYuv, &canonFmt)) {
                a->LastMpoRejectInfo = (plane->LayerIndex == 0u ? 0xE00A0000u : 0xE0230000u) |
                                       (alloc->Info.format & 0xFFFFu);
                return STATUS_SUCCESS;
            }
        }

        BOOLEAN fullScreenRgb = !isYuv &&
                                (attr->Rotation == 0 || attr->Rotation == D3DDDI_ROTATION_IDENTITY) &&
                                (!alloc || (alloc->Info.subresources[0].width == a->DisplayInfo.Width &&
                                            alloc->Info.subresources[0].height == a->DisplayInfo.Height)) &&
                                attr->SrcRect.left == 0 && attr->SrcRect.top == 0 &&
                                attr->SrcRect.right == dispW && attr->SrcRect.bottom == dispH &&
                                attr->DstRect.left == 0 && attr->DstRect.top == 0 &&
                                attr->DstRect.right == dispW && attr->DstRect.bottom == dispH &&
                                attr->ClipRect.left <= 0 && attr->ClipRect.top <= 0 &&
                                attr->ClipRect.right >= dispW && attr->ClipRect.bottom >= dispH;
        if (fullScreenRgb) {
            if (alloc) {
                ULONG pitch = 0u, dataOff = 0u, metaOff = 0u, metaPitch = 0u;
                BOOLEAN tiled = FALSE, ubwc = FALSE;
                if (!QcdxExtractRgbLayout(a, alloc, a->DisplayInfo.Width, a->DisplayInfo.Height,
                                          &pitch, &dataOff, &metaOff, &metaPitch, &tiled, &ubwc)) {
                    a->LastMpoRejectInfo = 0xE00C0000u | (alloc->Info.format & 0xFFFFu);
                    return STATUS_SUCCESS;
                }
            }
            continue;
        }

        /* Custom-rect / scaled / rotated / YUV plane */
        if (attr->Rotation < D3DDDI_ROTATION_IDENTITY || attr->Rotation > D3DDDI_ROTATION_270) {
            a->LastMpoRejectInfo = (plane->LayerIndex == 0u ? 0xE0100000u : 0xE0200000u) |
                                   ((ULONG)attr->Rotation & 0xFFu);
            return STATUS_SUCCESS;
        }
        if (!alloc) {
            a->LastMpoRejectInfo = (plane->LayerIndex == 0u ? 0xE00D0000u : 0xE022FFFFu);
            return STATUS_SUCCESS;
        }
        ULONG surfW = 0u, surfH = 0u, pitch = 0u, dataOff = 0u;
        ULONG plane1Off = 0u, plane1Pitch = 0u, metaOff = 0u, metaPitch = 0u;
        ULONG meta1Off = 0u, meta1Pitch = 0u;
        BOOLEAN tiled = FALSE, ubwc = FALSE;
        if (!QcdxExtractOverlayLayout(a, alloc, isYuv, canonFmt,
                                      &surfW, &surfH, &pitch, &dataOff,
                                      &plane1Off, &plane1Pitch, &metaOff, &metaPitch,
                                      &meta1Off, &meta1Pitch, &tiled, &ubwc)) {
            a->LastMpoRejectInfo = (plane->LayerIndex == 0u ? 0xE0110000u : 0xE0240000u) |
                                   (alloc->Info.format & 0xFFFFu);
            if (isYuv) {
                const qct_subresource_info_t *srDbg = &alloc->Info.subresources[0];
                QcdxTraceRecord(a, 0xF2u,
                                ((srDbg->ubwcFlagPitch & 0xFFFFu) << 16) | (srDbg->planarPitch1 & 0xFFFFu),
                                srDbg->pitchBytes,
                                srDbg->planarOffset1,
                                (NTSTATUS)alloc->Info.allocFlags);
            }
            return STATUS_SUCCESS;
        }
        RECT effSrc, effDst;
        BOOLEAN is420 = (canonFmt == 103u || canonFmt == 104u);
        if (!QcdxClipMpoRects(&attr->SrcRect, &attr->DstRect, &attr->ClipRect,
                              surfW, surfH, dispW, dispH, isYuv, is420,
                              (ULONG)attr->Rotation, ubwc,
                              &effSrc, &effDst)) {
            a->LastMpoRejectInfo = (plane->LayerIndex == 0u ? 0xE0120000u : 0xE0250000u) |
                                   (((ULONG)attr->Rotation & 0xFu) << 12) |
                                   ((ubwc ? 1u : 0u) << 11) |
                                   (canonFmt & 0x7FFu);
            return STATUS_SUCCESS;
        }
        BOOLEAN needsVig = isYuv ||
                           ((effSrc.right - effSrc.left) != (effDst.right - effDst.left)) ||
                           ((effSrc.bottom - effSrc.top) != (effDst.bottom - effDst.top)) ||
                           (attr->Rotation == D3DDDI_ROTATION_90) ||
                           (attr->Rotation == D3DDDI_ROTATION_270);
        if (needsVig) {
            vigNeeded++;
        }
    }

    if (vigNeeded > 2u) {
        a->LastMpoRejectInfo = 0xE0260000u | ((vigNeeded & 0xFFu) << 8) | (p->PlaneCount & 0xFFu);
        return STATUS_SUCCESS;
    }

    InterlockedIncrement(&a->OverlaySupport3Ok);
    p->Supported = TRUE;
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY SetVidPnSourceVisibility(HANDLE adapter, const DXGKARG_SETVIDPNSOURCEVISIBILITY *p) {
    QCDX_ADAPTER *a = adapter;
    ULONG maxSources = (a && a->NumVidPnSources >= 2u) ? 2u : 1u;
    if (!a || !p || (p->VidPnSourceId >= maxSources && p->VidPnSourceId != D3DDDI_ID_ALL)) {
        return STATUS_INVALID_PARAMETER;
    }
    if (p->VidPnSourceId == 0u || p->VidPnSourceId == D3DDDI_ID_ALL) {
        a->Visible = p->Visible;
        QcdxTraceRecord(a, 0xFCu, 0x00040000u | (p->VidPnSourceId & 0xFFFFu),
                        p->Visible ? 1u : 0u, a->PanelOn ? 1u : 0u, STATUS_SUCCESS);
    }
    if ((p->VidPnSourceId == 1u || p->VidPnSourceId == D3DDDI_ID_ALL) && a->NumVidPnSources >= 2u) {
        a->VirtDisplay.Visible = p->Visible;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY UpdateActiveVidPnPresentPath(HANDLE adapter, const DXGKARG_UPDATEACTIVEVIDPNPRESENTPATH *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p) return STATUS_INVALID_PARAMETER;
    if (p->VidPnPresentPathInfo.VidPnSourceId == 1u &&
        p->VidPnPresentPathInfo.VidPnTargetId == 1u &&
        a && a->NumVidPnSources >= 2u) {
        return STATUS_SUCCESS;
    }
    if (p->VidPnPresentPathInfo.VidPnSourceId || p->VidPnPresentPathInfo.VidPnTargetId) {
        return STATUS_INVALID_PARAMETER;
    }
    ULONG rawRot = (ULONG)p->VidPnPresentPathInfo.ContentTransformation.Rotation;
    ULONG scaling = (ULONG)p->VidPnPresentPathInfo.ContentTransformation.Scaling;
    ULONG newRot = QcdxNormalizeRotation(p->VidPnPresentPathInfo.ContentTransformation.Rotation);
    if (!newRot) {
        /* Allow non-rotation path updates (e.g. gamma/copy-protection where Rotation is 0/UNPINNED/NOTSPECIFIED) */
        if (a) {
            a->LastRotCallInfo = (0x31u << 24) | ((scaling & 0xFFu) << 16) | ((rawRot & 0xFFu) << 8) | (a->VidPnRotation & 0xFFu);
            a->RotCallCount++;
            QcdxTraceRecord(a, 0xE8u, 0x31000u | (scaling & 0xFFFFu),
                            (rawRot << 16), a->VidPnRotation, STATUS_SUCCESS);
        }
        return (rawRot == 0u ||
                p->VidPnPresentPathInfo.ContentTransformation.Rotation == D3DKMDT_VPPR_UNPINNED ||
                p->VidPnPresentPathInfo.ContentTransformation.Rotation == D3DKMDT_VPPR_NOTSPECIFIED)
               ? STATUS_SUCCESS : STATUS_GRAPHICS_VIDPN_MODALITY_NOT_SUPPORTED;
    }
    if (a) {
        ULONG prevRot = a->VidPnRotation;
        a->VidPnRotation = newRot;
        a->LastRotCallInfo = (0x30u << 24) | ((scaling & 0xFFu) << 16) | ((rawRot & 0xFFu) << 8) | (newRot & 0xFFu);
        a->RotCallCount++;
        QcdxTraceRecord(a, 0xE8u, 0x30000u | (scaling & 0xFFFFu),
                        (rawRot << 16) | (newRot & 0xFFFFu), prevRot, STATUS_SUCCESS);
        if (prevRot != newRot) {
            if (a->EnableHwCursor != 0u) {
                QcdxDpuRefreshCursorColor(a);
            }
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS APIENTRY RecommendMonitorModes(HANDLE adapter, const DXGKARG_RECOMMENDMONITORMODES *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p) return STATUS_INVALID_PARAMETER;
    if (p->VideoPresentTargetId == 1u && a->NumChildren >= 2u) {
        const DXGK_MONITORSOURCEMODESET_INTERFACE *i = p->pMonitorSourceModeSetInterface;
        BOOLEAN hasCustom = QcdxVirtHasCustomMode(a);
        ULONG totalModes = RTL_NUMBER_OF(QcdxVirtModes) + (hasCustom ? 1u : 0u);
        for (ULONG n = 0u; n < totalModes; n++) {
            ULONG mw, mh, mhz;
            D3DKMDT_MODE_PREFERENCE pref;
            if (hasCustom && n == 0u) {
                mw = a->VirtDisplay.CustomWidth;
                mh = a->VirtDisplay.CustomHeight;
                mhz = a->VirtDisplay.CustomHz;
                pref = D3DKMDT_MP_PREFERRED;
            } else {
                ULONG idx = hasCustom ? (n - 1u) : n;
                mw = QcdxVirtModes[idx].Width;
                mh = QcdxVirtModes[idx].Height;
                mhz = QcdxVirtModes[idx].RefreshHz;
                pref = (!hasCustom && idx == 0u) ? D3DKMDT_MP_PREFERRED : D3DKMDT_MP_NOTPREFERRED;
            }
            D3DKMDT_MONITOR_SOURCE_MODE *m = NULL;
            NTSTATUS status = i->pfnCreateNewModeInfo(p->hMonitorSourceModeSet, &m);
            if (!NT_SUCCESS(status)) return status;
            m->VideoSignalInfo = QcdxVirtSignalForMode(mw, mh, mhz);
            m->Origin = D3DKMDT_MCO_DRIVER;
            m->Preference = pref;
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
    if (p->VideoPresentTargetId) return STATUS_INVALID_PARAMETER;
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
    QCDX_ADAPTER *a = adapter;
    if (!p) return STATUS_INVALID_PARAMETER;
    if (p->SourceId == 1u && p->TargetId == 1u && a && a->NumVidPnSources >= 2u) {
        RtlZeroMemory(&p->VidPnHWCaps, sizeof(p->VidPnHWCaps));
        return STATUS_SUCCESS;
    }
    if (p->SourceId || p->TargetId) return STATUS_INVALID_PARAMETER;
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
    QCDX_ADAPTER *a = adapter;
    if (!a || !p) return STATUS_INVALID_PARAMETER;
    if (p->VidPnSourceId == 1u && a->NumVidPnSources >= 2u) {
        /* Force DWM software cursor on Target 1 so Sunshine WGC/DDA captures the cursor cleanly. */
        return p->Flags.Visible ? STATUS_NOT_SUPPORTED : STATUS_SUCCESS;
    }
    if (p->VidPnSourceId) return STATUS_INVALID_PARAMETER;
    if (!a->DisplayActive || !a->EnableHwCursor || !QcdxDpuEnabled(a)) {
        return p->Flags.Visible ? STATUS_NOT_SUPPORTED : STATUS_SUCCESS;
    }
    if (p->Flags.Visible) {
        ULONGLONG now = KeQueryInterruptTime();
        InterlockedExchange64(&a->LastFlipTime, (LONG64)now);
        if (a->LtpoActive) {
            InterlockedExchange(&a->LtpoWakePending, 1);
            QcdxWakeDisplay(a);
        }
    }
    return QcdxDpuSetCursorPosition(a, p->X, p->Y, p->Flags.Visible ? TRUE : FALSE);
}

static NTSTATUS APIENTRY SetPointerShape(HANDLE adapter, const DXGKARG_SETPOINTERSHAPE *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p) return STATUS_INVALID_PARAMETER;
    if (p->VidPnSourceId == 1u && a->NumVidPnSources >= 2u) {
        return STATUS_NOT_SUPPORTED;
    }
    if (p->VidPnSourceId) return STATUS_INVALID_PARAMETER;
    if (!a->DisplayActive || !a->EnableHwCursor || !QcdxDpuEnabled(a)) {
        return STATUS_NOT_SUPPORTED;
    }
    if (!p->Flags.Color || p->Flags.Monochrome || p->Flags.MaskedColor) {
        return STATUS_NOT_SUPPORTED;
    }
    if (!p->pPixels || !p->Width || !p->Height ||
        p->Width > 128u || p->Height > 128u || p->Pitch < p->Width * 4u) {
        return STATUS_NOT_SUPPORTED;
    }
    if (a->CursorRotMode != 2u) {
        InterlockedExchange(&a->RotSyncPending, 1);
        QcdxWakeDisplay(a);
    }
    return QcdxDpuSetCursorShape(a, p->Width, p->Height, p->Pitch, (const UCHAR *)p->pPixels);
}

static NTSTATUS APIENTRY GetScanLine(HANDLE adapter, DXGKARG_GETSCANLINE *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p) return STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_TARGET;
    if (p->VidPnTargetId == 1u && a->NumChildren >= 2u) {
        if (!a->VirtDisplay.Connected || !a->VirtDisplay.Active) return STATUS_NOT_SUPPORTED;
        ULONG hz = a->VirtDisplay.RefreshRate ? a->VirtDisplay.RefreshRate : 120u;
        ULONGLONG period = 10000000ULL / hz;
        if (!period) period = 83333ULL;
        ULONGLONG activeWindow = (period * 96ULL) / 100ULL;
        if (!activeWindow) activeWindow = period;
        ULONGLONG phase = KeQueryInterruptTime() % period;
        UINT height = a->VirtDisplay.Height ? a->VirtDisplay.Height : 1080u;
        if (phase >= activeWindow) {
            p->InVerticalBlank = TRUE;
            p->ScanLine = 0u;
        } else {
            p->InVerticalBlank = FALSE;
            p->ScanLine = (UINT)((phase * height) / activeWindow);
        }
        return STATUS_SUCCESS;
    }
    if (p->VidPnTargetId) return STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_TARGET;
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

NTSTATUS QcdxDisplayHandleVirtCtlEscape(QCDX_ADAPTER *a, qct_escape_dada_vdisp_ctl_t *ctl) {
    if (!a || !ctl) return STATUS_INVALID_PARAMETER;
    ULONG action = ctl->action;
    ULONG reqW = ctl->reqWidth;
    ULONG reqH = ctl->reqHeight;
    ULONG reqHz = ctl->reqHz;
    NTSTATUS status = STATUS_SUCCESS;

    if (a->DisplayActive && a->NumChildren >= 2u && !a->Stopping && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        if (action == 1u) {
            if (a->VirtDisplay.PhysDpActive) {
                QcdxPhysDpDisableStream(a);
            }
            a->VirtDisplay.PhysDpMode = FALSE;
            if (reqW >= 640u && reqW <= 4096u && reqH >= 480u && reqH <= 2160u) {
                a->VirtDisplay.CustomWidth = reqW & ~1u;
                a->VirtDisplay.CustomHeight = reqH & ~1u;
                a->VirtDisplay.CustomHz = (reqHz >= 30u && reqHz <= 144u) ? reqHz : 120u;
            } else if (reqW == 0u && reqH == 0u) {
                a->VirtDisplay.CustomWidth = 0u;
                a->VirtDisplay.CustomHeight = 0u;
                a->VirtDisplay.CustomHz = 0u;
            }
            if (a->VirtDisplay.Connected && a->Dxgk.DxgkCbIndicateChildStatus) {
                /* Cycle HPD cleanly so Windows re-reads updated custom EDID if already connected */
                DXGK_CHILD_STATUS offSt;
                RtlZeroMemory(&offSt, sizeof(offSt));
                offSt.Type = StatusConnection;
                offSt.ChildUid = 1u;
                offSt.HotPlug.Connected = FALSE;
                a->VirtDisplay.Connected = FALSE;
                (VOID)a->Dxgk.DxgkCbIndicateChildStatus(a->Dxgk.DeviceHandle, &offSt);
            }
            a->VirtDisplay.Connected = TRUE;
            if (a->Dxgk.DxgkCbIndicateChildStatus) {
                DXGK_CHILD_STATUS onSt;
                RtlZeroMemory(&onSt, sizeof(onSt));
                onSt.Type = StatusConnection;
                onSt.ChildUid = 1u;
                onSt.HotPlug.Connected = TRUE;
                status = a->Dxgk.DxgkCbIndicateChildStatus(a->Dxgk.DeviceHandle, &onSt);
            }
        } else if (action == 3u) {
            /* Action 3: Probe physical USB-C DisplayPort via dada_power.sys and hotplug real EDID */
            a->VirtDisplay.PhysDpAutoProbed = TRUE;
            if (!QcdxPhysDpProbeAndConnect(a, TRUE)) {
                status = STATUS_DEVICE_NOT_CONNECTED;
            }
        } else if (action == 2u || action == 4u) {
            QcdxPhysDpDisableStream(a);
            a->VirtDisplay.PhysDpMode = FALSE;
            a->VirtDisplay.Connected = FALSE;
            a->VirtDisplay.Active = FALSE;
            a->VirtDisplay.Visible = FALSE;
            InterlockedExchange(&a->VirtDisplay.Plane0Active, 0);
            QcdxWakeVsync(a);
            QcdxDisplaySetTarget0VidPnOff(a, FALSE);
            if (a->Dxgk.DxgkCbIndicateChildStatus) {
                DXGK_CHILD_STATUS offSt;
                RtlZeroMemory(&offSt, sizeof(offSt));
                offSt.Type = StatusConnection;
                offSt.ChildUid = 1u;
                offSt.HotPlug.Connected = FALSE;
                status = a->Dxgk.DxgkCbIndicateChildStatus(a->Dxgk.DeviceHandle, &offSt);
            }
        }
    } else if (action >= 1u && action <= 4u) {
        status = STATUS_NOT_SUPPORTED;
    }

    QCDX_DPU_DP_STATUS dpuDp;
    QcdxDpuDpQueryStatus(a, &dpuDp);
    ULONG rateCode = 0u;
    if (a->VirtDisplay.PhysLinkRateMbps >= 8100u) rateCode = 4u;
    else if (a->VirtDisplay.PhysLinkRateMbps >= 5400u) rateCode = 3u;
    else if (a->VirtDisplay.PhysLinkRateMbps >= 2700u) rateCode = 2u;
    else if (a->VirtDisplay.PhysLinkRateMbps >= 1620u) rateCode = 1u;

    ctl->enabled = (a->DisplayActive && a->NumChildren >= 2u) ? 1u : 0u;
    ctl->connected = a->VirtDisplay.Connected ? 1u : 0u;
    ctl->active = a->VirtDisplay.Active ? 1u : 0u;
    ctl->visible = a->VirtDisplay.Visible ? 1u : 0u;
    ctl->hdrActive = a->VirtDisplay.HdrActive ? 1u : 0u;
    ctl->vsyncEnabled = (InterlockedCompareExchange(&a->VirtDisplay.VsyncEnabled, 0, 0) != 0) ? 1u : 0u;
    ctl->width = a->VirtDisplay.Width;
    ctl->height = a->VirtDisplay.Height;
    ctl->refreshHz = a->VirtDisplay.RefreshRate;
    ctl->reserved0 = (a->PanelOn ? 1u : 0u) |
                     (a->Target0VidPnOff ? 2u : 0u) |
                     (a->VirtDisplay.PhysDpMode ? 4u : 0u) |
                     (a->VirtDisplay.PhysDpActive ? 8u : 0u) |
                     (a->VirtDisplay.PhysEdidValid ? 16u : 0u) |
                     (dpuDp.Active ? 32u : 0u) |
                     (dpuDp.PipeAttached ? 64u : 0u) |
                     ((a->VirtDisplay.PhysActiveLanes & 0xFu) << 8) |
                     ((rateCode & 0xFu) << 12) |
                     ((dpuDp.FrameCount & 0xFFFFu) << 16);
    ctl->flipCount = (uint64_t)InterlockedCompareExchange64(&a->VirtDisplay.FlipCount, 0, 0);
    ctl->vsyncCount = (uint64_t)InterlockedCompareExchange64(&a->VirtDisplay.VsyncCount, 0, 0);
    ctl->lastPresentId = (uint64_t)ReadAcquire64(&a->VirtDisplay.PresentId);
    return status;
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
    d->DxgkDdiPostMultiPlaneOverlayPresent = PostMultiPlaneOverlayPresent;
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

/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Windows 11 ARM64 AVStream camera minidriver for Xiaomi 15 (dada, SM8750-AB).
 *
 * Exposes 4 distinct KS filter factories on ROOT\DADACAM_AVSTREAM:
 *   0. DadaCamWide   (OVX9100, Back panel,  Rotation=0 / FSSensorOrientation=0 / AcpiPldRotation0; physical sensor mount 90 deg)
 *   1. DadaCamTele3x (S5KJN5,  Back panel,  Rotation=0 / FSSensorOrientation=0 / AcpiPldRotation0; physical sensor mount 90 deg)
 *   2. DadaCamUltra  (S5KJN1,  Back panel,  Rotation=0 / FSSensorOrientation=0 / AcpiPldRotation0; physical sensor mount 90 deg)
 *   3. DadaCamFront  (OV32B40, Front panel, Rotation=0 / FSSensorOrientation=0 / AcpiPldRotation0; physical sensor mount 270 deg)
 *
 * Streams NV12 up to 4K@60fps and 50MP/32MP still via \Device\DadaIsp (0x96C..0x96E)
 * and maps CameraControl / VideoProcAmp / VideoControl / ExtendedCameraControl to 0x96A / 0x96B / 0x96F.
 */
#include "dada_avstream.h"

DRIVER_INITIALIZE DriverEntry;
DRIVER_INITIALIZE DadaCamEntry;
void __security_init_cookie(void);

_Static_assert(sizeof(ACPI_PLD_V2_BUFFER) == 20u, "ACPI_PLD_V2_BUFFER must be 20 bytes");

static PDRIVER_OBJECT gDriverObject = NULL;

/* Locally defined GUIDs/DEVPROPKEYs so linking requires only ks.lib + ksguid.lib */
#define DADA_GUID_INIT_IMPL(l, w1, w2, b0, b1, b2, b3, b4, b5, b6, b7) \
    { (l), (w1), (w2), { (b0), (b1), (b2), (b3), (b4), (b5), (b6), (b7) } }
#define DADA_GUID_INIT(...) DADA_GUID_INIT_IMPL(__VA_ARGS__)

static const GUID DadaNv12Guid      = DADA_GUID_INIT(STATIC_DADA_NV12_SUBTYPE);
static const GUID DadaL8Guid        = DADA_GUID_INIT(STATIC_DADA_L8_SUBTYPE);

static const GUID DadaCatCapture    = DADA_GUID_INIT(STATIC_KSCATEGORY_CAPTURE);
static const GUID DadaCatVideo      = DADA_GUID_INIT(STATIC_KSCATEGORY_VIDEO);
static const GUID DadaCatVideoCam   = DADA_GUID_INIT(STATIC_KSCATEGORY_VIDEO_CAMERA);
static const GUID DadaCatSensorCam  = DADA_GUID_INIT(STATIC_KSCATEGORY_SENSOR_CAMERA);
static const GUID DadaCategories[]  = {
    DADA_GUID_INIT(STATIC_KSCATEGORY_CAPTURE),
    DADA_GUID_INIT(STATIC_KSCATEGORY_VIDEO),
    DADA_GUID_INIT(STATIC_KSCATEGORY_VIDEO_CAMERA),
};
static const GUID DadaCategoriesDiag[] = {
    DADA_GUID_INIT(STATIC_KSCATEGORY_CAPTURE),
    DADA_GUID_INIT(STATIC_KSCATEGORY_VIDEO),
    DADA_GUID_INIT(STATIC_KSCATEGORY_VIDEO_CAMERA),
    DADA_GUID_INIT(STATIC_KSCATEGORY_SENSOR_CAMERA),
};

static const GUID DadaCamRefWide    = DADA_GUID_INIT(STATIC_DADA_CAM_REF_WIDE);
static const GUID DadaCamRefTele3x  = DADA_GUID_INIT(STATIC_DADA_CAM_REF_TELE3X);
static const GUID DadaCamRefUltra   = DADA_GUID_INIT(STATIC_DADA_CAM_REF_ULTRA);
static const GUID DadaCamRefFront   = DADA_GUID_INIT(STATIC_DADA_CAM_REF_FRONT);

static const GUID DadaPropTypeGeneral    = DADA_GUID_INIT(STATIC_KSPROPTYPESETID_General);
static const GUID DadaPinNameVideoStill  = DADA_GUID_INIT(STATIC_PINNAME_VIDEO_STILL);
static const GUID DadaPropSetVideoCtrl   = DADA_GUID_INIT(STATIC_PROPSETID_VIDCAP_VIDEOCONTROL);

static const GUID DadaTargetQueryRemove = {
    0xcb3a4006u, 0x46f0u, 0x11d0u, { 0xb0u, 0x8fu, 0x00u, 0x60u, 0x97u, 0x13u, 0x05u, 0x3fu }
};
static const GUID DadaTargetRemoveComplete = {
    0xcb3a4008u, 0x46f0u, 0x11d0u, { 0xb0u, 0x8fu, 0x00u, 0x60u, 0x97u, 0x13u, 0x05u, 0x3fu }
};

static const DEVPROPKEY DadaDevpkeyPhysicalDeviceLocation = {
    { 0x540b947eu, 0x8b40u, 0x45bcu, { 0xa8u, 0xa2u, 0x6au, 0x0bu, 0x89u, 0x4cu, 0xbdu, 0xa2u } },
    9u
};
static const DEVPROPKEY DadaDevpkeyInterfaceFriendlyName = {
    { 0x026e516eu, 0xb814u, 0x414bu, { 0x83u, 0xcdu, 0x85u, 0x6du, 0x6fu, 0xefu, 0x48u, 0x22u } },
    2u
};

static const DADA_CAM_LENS_META gLensMeta[DADA_CAM_LENS_COUNT] = {
    {
        DADA_CAM_LENS_WIDE,
        &DadaCamRefWide,
        L"8A4F1C01-7D2B-4E9A-B101-444144414301",
        L"Xiaomi 15 Wide Camera (OVX9100)",
        /* Wide (OVX9100): AK7316 bidirectional Hall VCM (stock neutral 0x7E00>>4 = 2016) */
        FALSE, TRUE, TRUE, 4095u, 2016u
    },
    {
        DADA_CAM_LENS_TELE3X,
        &DadaCamRefTele3x,
        L"8A4F1C02-7D2B-4E9A-B101-444144414302",
        L"Xiaomi 15 Tele 3x Camera (S5KJN5)",
        FALSE, TRUE, TRUE, 1023u, 256u
    },
    {
        DADA_CAM_LENS_ULTRA,
        &DadaCamRefUltra,
        L"8A4F1C03-7D2B-4E9A-B101-444144414303",
        L"Xiaomi 15 Ultrawide Camera (S5KJN1)",
        FALSE, FALSE, TRUE, 0u, 0u
    },
    {
        DADA_CAM_LENS_FRONT,
        &DadaCamRefFront,
        L"8A4F1C04-7D2B-4E9A-B101-444144414304",
        L"Xiaomi 15 Front Camera (OV32B40)",
        TRUE, FALSE, FALSE, 0u, 0u
    },
};

/* ---- Helpers ---- */

static __inline ULONG AbsLongToUlong(_In_ LONG v) {
    return (v < 0) ? (0u - (ULONG)v) : (ULONG)v;
}

static ULONG LensIdFromFilter(_In_opt_ PKSFILTER filter) {
    if (!filter || !filter->Descriptor || !filter->Descriptor->ReferenceGuid) {
        return DADA_CAM_LENS_WIDE;
    }
    for (ULONG i = 0; i < DADA_CAM_LENS_COUNT; ++i) {
        if (IsEqualGUID(filter->Descriptor->ReferenceGuid, gLensMeta[i].RefGuid)) {
            return gLensMeta[i].LensId;
        }
    }
    return DADA_CAM_LENS_WIDE;
}

static const DADA_CAM_LENS_META *GetLensMeta(_In_ ULONG lens_id) {
    return (lens_id < DADA_CAM_LENS_COUNT) ? &gLensMeta[lens_id] : &gLensMeta[0];
}

static BOOLEAN ContainsGuidCaseInsensitive(_In_ PCWSTR haystack, _In_ PCWSTR needle) {
    if (!haystack || !needle) return FALSE;
    SIZE_T nlen = wcslen(needle);
    SIZE_T hlen = wcslen(haystack);
    if (nlen == 0 || hlen < nlen) return FALSE;
    for (SIZE_T i = 0; i <= hlen - nlen; ++i) {
        if (_wcsnicmp(haystack + i, needle, nlen) == 0) {
            return TRUE;
        }
    }
    return FALSE;
}

/* ---- Backend \Device\DadaIsp I/O Helpers (PASSIVE_LEVEL) ---- */

static NTSTATUS OpenBackendHandle(_Out_ HANDLE *out_handle, _In_opt_ DADA_AVSTREAM_DEVICE *dev_ctx) {
    *out_handle = NULL;
    UNICODE_STRING dev_path;
    RtlInitUnicodeString(&dev_path, DADA_ISP_DEVICE_PATH_NT);
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, &dev_path, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);

    NTSTATUS status = STATUS_NO_SUCH_DEVICE;
    IO_STATUS_BLOCK io = { 0 };
    HANDLE handle = NULL;

    for (ULONG attempt = 0; attempt < DADA_BACKEND_OPEN_RETRIES; ++attempt) {
        if (dev_ctx && !InterlockedCompareExchange(&dev_ctx->Online, 1, 1)) {
            return STATUS_DEVICE_NOT_READY;
        }
        status = ZwCreateFile(&handle,
                              GENERIC_READ | GENERIC_WRITE | SYNCHRONIZE,
                              &oa,
                              &io,
                              NULL,
                              0,
                              FILE_SHARE_READ | FILE_SHARE_WRITE,
                              FILE_OPEN,
                              FILE_NON_DIRECTORY_FILE | FILE_SYNCHRONOUS_IO_NONALERT,
                              NULL,
                              0);
        if (NT_SUCCESS(status)) {
            *out_handle = handle;
            return STATUS_SUCCESS;
        }
        if (status != STATUS_OBJECT_NAME_NOT_FOUND &&
            status != STATUS_OBJECT_PATH_NOT_FOUND &&
            status != STATUS_NO_SUCH_DEVICE) {
            break;
        }
        if (attempt + 1u < DADA_BACKEND_OPEN_RETRIES) {
            LARGE_INTEGER delay;
            delay.QuadPart = -DADA_BACKEND_RETRY_DELAY_MS * 10000LL;
            KeDelayExecutionThread(KernelMode, FALSE, &delay);
        }
    }
    return status;
}

static NTSTATUS BackendIoctlSync(_In_ HANDLE handle,
                                  _In_ ULONG code,
                                  _In_reads_bytes_opt_(in_bytes) PVOID in_buf,
                                  _In_ ULONG in_bytes,
                                  _Out_writes_bytes_opt_(out_bytes) PVOID out_buf,
                                  _In_ ULONG out_bytes,
                                  _Out_opt_ ULONG_PTR *bytes_returned) {
    IO_STATUS_BLOCK io = { 0 };
    NTSTATUS status = ZwDeviceIoControlFile(handle, NULL, NULL, NULL, &io,
                                            code, in_buf, in_bytes, out_buf, out_bytes);
    if (status == STATUS_PENDING) {
        status = ZwWaitForSingleObject(handle, FALSE, NULL);
        if (NT_SUCCESS(status)) {
            status = io.Status;
        }
    }
    if (bytes_returned) {
        *bytes_returned = NT_SUCCESS(status) ? io.Information : 0;
    }
    return status;
}

static VOID ClosePinStream(_Inout_ DADA_AVSTREAM_PIN *pin_ctx, _In_ BOOLEAN permanent_stop);
static VOID ForceFlashOff(_Inout_ DADA_AVSTREAM_DEVICE *dev);

static VOID CloseAllDevicePinStreams(_Inout_ DADA_AVSTREAM_DEVICE *dev, _In_ BOOLEAN permanent_stop) {
    if (!dev) return;
    KeWaitForSingleObject(&dev->PinListMutex, Executive, KernelMode, FALSE, NULL);
    for (PLIST_ENTRY cur = dev->ActivePins.Flink; cur != &dev->ActivePins; cur = cur->Flink) {
        DADA_AVSTREAM_PIN *pin_ctx = CONTAINING_RECORD(cur, DADA_AVSTREAM_PIN, ListEntry);
        ClosePinStream(pin_ctx, permanent_stop);
    }
    KeReleaseMutex(&dev->PinListMutex, FALSE);
}

static NTSTATUS BackendTargetChangeNotify(_In_ PVOID NotificationStructure, _In_ PVOID Context) {
    PTARGET_DEVICE_REMOVAL_NOTIFICATION hdr = (PTARGET_DEVICE_REMOVAL_NOTIFICATION)NotificationStructure;
    DADA_AVSTREAM_DEVICE *dev = (DADA_AVSTREAM_DEVICE *)Context;
    if (!hdr || !dev) return STATUS_SUCCESS;

    if (IsEqualGUID(&hdr->Event, &DadaTargetQueryRemove) ||
        IsEqualGUID(&hdr->Event, &DadaTargetRemoveComplete)) {
        if (IsEqualGUID(&hdr->Event, &DadaTargetQueryRemove)) {
            ForceFlashOff(dev);
        }
        CloseAllDevicePinStreams(dev, TRUE);

        HANDLE h = NULL;
        KeWaitForSingleObject(&dev->CtrlMutex, Executive, KernelMode, FALSE, NULL);
        h = dev->CtrlHandle;
        dev->CtrlHandle = NULL;
        KeReleaseMutex(&dev->CtrlMutex, FALSE);

        if (h) {
            ZwClose(h);
        }
    }
    return STATUS_SUCCESS;
}

static VOID DetachDeviceCtrlHandle(_Inout_ DADA_AVSTREAM_DEVICE *dev, _In_ BOOLEAN unregister_notify) {
    if (!dev) return;
    PVOID entry = NULL;
    HANDLE h = NULL;

    KeWaitForSingleObject(&dev->CtrlMutex, Executive, KernelMode, FALSE, NULL);
    if (unregister_notify) {
        entry = dev->TargetNotifyEntry;
        dev->TargetNotifyEntry = NULL;
    }
    h = dev->CtrlHandle;
    dev->CtrlHandle = NULL;
    KeReleaseMutex(&dev->CtrlMutex, FALSE);

    if (entry) {
        IoUnregisterPlugPlayNotificationEx(entry);
    }
    if (h) {
        ZwClose(h);
    }
}

static NTSTATUS EnsureDeviceCtrlHandleLocked(_Inout_ DADA_AVSTREAM_DEVICE *dev) {
    if (dev->CtrlHandle) return STATUS_SUCCESS;
    HANDLE h = NULL;
    NTSTATUS status = OpenBackendHandle(&h, dev);
    if (!NT_SUCCESS(status)) return status;

    dev->CtrlHandle = h;
    if (gDriverObject && !dev->TargetNotifyEntry) {
        PFILE_OBJECT file_obj = NULL;
        if (NT_SUCCESS(ObReferenceObjectByHandle(h, 0, *IoFileObjectType, KernelMode, (PVOID *)&file_obj, NULL))) {
            PVOID entry = NULL;
            if (NT_SUCCESS(IoRegisterPlugPlayNotification(EventCategoryTargetDeviceChange,
                                                        0,
                                                        file_obj,
                                                        gDriverObject,
                                                        BackendTargetChangeNotify,
                                                        dev,
                                                        &entry))) {
                dev->TargetNotifyEntry = entry;
            }
            ObDereferenceObject(file_obj);
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DeviceCtrlIoctl(_Inout_ DADA_AVSTREAM_DEVICE *dev,
                                _In_ ULONG code,
                                _In_ PVOID in_buf,
                                _In_ ULONG in_bytes,
                                _Out_ PVOID out_buf,
                                _In_ ULONG out_bytes) {
    if (!dev) return STATUS_INVALID_DEVICE_STATE;

    for (ULONG attempt = 0; attempt < 2u; ++attempt) {
        KeWaitForSingleObject(&dev->CtrlMutex, Executive, KernelMode, FALSE, NULL);
        NTSTATUS status = EnsureDeviceCtrlHandleLocked(dev);
        if (NT_SUCCESS(status)) {
            status = BackendIoctlSync(dev->CtrlHandle, code, in_buf, in_bytes, out_buf, out_bytes, NULL);
        }
        KeReleaseMutex(&dev->CtrlMutex, FALSE);

        if (attempt == 0u &&
            (status == STATUS_DEVICE_REMOVED || status == STATUS_INVALID_HANDLE ||
             status == STATUS_FILE_CLOSED || status == STATUS_NO_SUCH_DEVICE)) {
            DetachDeviceCtrlHandle(dev, TRUE);
            continue;
        }
        return status;
    }
    return STATUS_DEVICE_NOT_READY;
}

static VOID ForceFlashOff(_Inout_ DADA_AVSTREAM_DEVICE *dev) {
    if (!dev) return;
    if (!InterlockedExchange(&dev->FlashActive, 0)) return;

    DADA_ISP_FLASH_REQ req = { 0 };
    DADA_ISP_FLASH_REPLY rep = { 0 };
    req.Size = sizeof(req);
    req.Abi = DADA_ISP_ABI_VERSION;
    req.Mode = DADA_ISP_FLASH_OP_OFF;
    req.ChannelMask = 0x0Fu;
    (VOID)DeviceCtrlIoctl(dev, DADA_ISP_FLASH_IOCTL, &req, sizeof(req), &rep, sizeof(rep));
}

/* ---- Value Mapping Helpers (Integer-Only) ---- */

static ULONG EvToExpLines(_In_ LONG ev) {
    if (ev < DADA_EXP_EV_MIN) ev = DADA_EXP_EV_MIN;
    if (ev > DADA_EXP_EV_MAX) ev = DADA_EXP_EV_MAX;
    /* Map EV [-11..+1] exponentially: EV=-11 -> 16 lines, EV=-5 -> 1024 lines, EV=+1 -> 65535 lines */
    ULONG shift = (ULONG)(ev - DADA_EXP_EV_MIN);
    ULONG lines = 16u << (shift > 12u ? 12u : shift);
    return (lines > 65535u) ? 65535u : lines;
}

static LONG ExpLinesToEv(_In_ ULONG lines) {
    if (lines <= 16u) return DADA_EXP_EV_MIN;
    LONG ev = DADA_EXP_EV_MIN;
    ULONG v = 16u;
    while (ev < DADA_EXP_EV_MAX && (v * 2u) <= lines) {
        v *= 2u;
        ev++;
    }
    return ev;
}

static VOID KelvinToWbGainsQ8(_In_ LONG kelvin, _Out_ ULONG *r_q8, _Out_ ULONG *g_q8, _Out_ ULONG *b_q8) {
    if (kelvin < DADA_WB_KELVIN_MIN) kelvin = DADA_WB_KELVIN_MIN;
    if (kelvin > DADA_WB_KELVIN_MAX) kelvin = DADA_WB_KELVIN_MAX;
    /* 2800K -> (R=220, B=440); 6500K -> (R=420, B=240) in Q8.8 */
    LONG span = DADA_WB_KELVIN_MAX - DADA_WB_KELVIN_MIN;
    LONG pos = kelvin - DADA_WB_KELVIN_MIN;
    *r_q8 = (ULONG)(220L + (200L * pos) / span);
    *g_q8 = 256u;
    *b_q8 = (ULONG)(440L - (200L * pos) / span);
}

static LONG WbGainsQ8ToKelvin(_In_ ULONG r_q8, _In_ ULONG b_q8) {
    if (r_q8 == 0 && b_q8 == 0) return DADA_WB_KELVIN_DEFAULT;
    LONG r = (LONG)r_q8;
    if (r < 220L) r = 220L;
    if (r > 420L) r = 420L;
    LONG kelvin = DADA_WB_KELVIN_MIN + ((r - 220L) * (DADA_WB_KELVIN_MAX - DADA_WB_KELVIN_MIN)) / 200L;
    return ((kelvin + 50L) / 100L) * 100L;
}

static ULONG Map3aAfStateToExtended(_In_ ULONG af_state, _In_ ULONG af_converged, _In_ BOOLEAN has_af) {
    if (!has_af) return KSCAMERA_EXTENDEDPROP_FOCUSSTATE_FOCUSED;
    switch (af_state) {
    case 0u: return KSCAMERA_EXTENDEDPROP_FOCUSSTATE_UNINITIALIZED;
    case 1u:
    case 2u: return KSCAMERA_EXTENDEDPROP_FOCUSSTATE_SEARCHING;
    case 3u:
    case 4u:
    case 5u: return af_converged ? KSCAMERA_EXTENDEDPROP_FOCUSSTATE_FOCUSED : KSCAMERA_EXTENDEDPROP_FOCUSSTATE_FOCUSED;
    default: return KSCAMERA_EXTENDEDPROP_FOCUSSTATE_UNINITIALIZED;
    }
}

/* ---- Backend 3A / Actuator / Flash Calls ---- */

static NTSTATUS Query3aStatus(_In_ DADA_AVSTREAM_FILTER *flt, _Out_ DADA_ISP_3A_REPLY *out_rep) {
    DADA_ISP_3A_REQ req = { 0 };
    RtlZeroMemory(out_rep, sizeof(*out_rep));
    req.Size = sizeof(req);
    req.Abi = DADA_ISP_ABI_VERSION;
    req.LensId = flt->LensId;
    req.Op = DADA_ISP_3A_OP_GET_STATUS;
    NTSTATUS st = DeviceCtrlIoctl(flt->DevCtx, DADA_ISP_3A_CTRL_IOCTL, &req, sizeof(req), out_rep, sizeof(*out_rep));
    if (!NT_SUCCESS(st)) return st;
    return out_rep->NtStatus;
}

static NTSTATUS Apply3aCtrl(_In_ DADA_AVSTREAM_FILTER *flt, _In_ const DADA_ISP_3A_REQ *req, _Out_opt_ DADA_ISP_3A_REPLY *out_rep) {
    DADA_ISP_3A_REPLY rep = { 0 };
    DADA_ISP_3A_REQ copy = *req;
    copy.Size = sizeof(copy);
    copy.Abi = DADA_ISP_ABI_VERSION;
    copy.LensId = flt->LensId;
    NTSTATUS st = DeviceCtrlIoctl(flt->DevCtx, DADA_ISP_3A_CTRL_IOCTL, &copy, sizeof(copy), &rep, sizeof(rep));
    if (out_rep) *out_rep = rep;
    if (!NT_SUCCESS(st)) return st;
    return rep.NtStatus;
}

static VOID Init3aCtrlRmw(_In_ DADA_AVSTREAM_FILTER *flt, _Out_ DADA_ISP_3A_REQ *ctrl) {
    const DADA_CAM_LENS_META *meta = GetLensMeta(flt->LensId);
    DADA_ISP_3A_REPLY rep = { 0 };
    RtlZeroMemory(ctrl, sizeof(*ctrl));
    ctrl->Op = DADA_ISP_3A_OP_SET_CTRL;

    if (NT_SUCCESS(Query3aStatus(flt, &rep))) {
        ctrl->AeMode = rep.AeMode;
        ctrl->AwbMode = rep.AwbMode;
        ctrl->AfMode = rep.AfMode;
        ctrl->ManualExpLines = rep.ExpLines;
        ctrl->ManualGainQ8 = rep.GainQ8 ? rep.GainQ8 : 256u;
        ctrl->ManualGainRQ8 = rep.GainRQ8 ? rep.GainRQ8 : 256u;
        ctrl->ManualGainGQ8 = rep.GainGQ8 ? rep.GainGQ8 : 256u;
        ctrl->ManualGainBQ8 = rep.GainBQ8 ? rep.GainBQ8 : 256u;
        ctrl->ManualVcmDac = rep.VcmDac;
    } else {
        ctrl->AeMode = flt->LastExpAuto ? 1u : 2u;
        ctrl->AwbMode = flt->LastWbAuto ? 1u : 2u;
        ctrl->AfMode = meta->HasAf ? (flt->LastFocusAuto ? 1u : 2u) : 0u;
        ctrl->ManualExpLines = EvToExpLines(flt->LastExpEv);
        ctrl->ManualGainQ8 = 256u;
        KelvinToWbGainsQ8(flt->LastWbKelvin, &ctrl->ManualGainRQ8, &ctrl->ManualGainGQ8, &ctrl->ManualGainBQ8);
        ctrl->ManualVcmDac = flt->LastFocusDac;
    }
}

static NTSTATUS ApplyVcmPosition(_In_ DADA_AVSTREAM_FILTER *flt, _In_ ULONG dac) {
    const DADA_CAM_LENS_META *meta = GetLensMeta(flt->LensId);
    if (!meta->HasAf) return STATUS_NOT_SUPPORTED;
    if (dac > meta->VcmMaxDac) dac = meta->VcmMaxDac;

    DADA_ISP_ACTUATOR_REQ req = { 0 };
    DADA_ISP_ACTUATOR_REPLY rep = { 0 };
    req.Size = sizeof(req);
    req.Abi = DADA_ISP_ABI_VERSION;
    req.LensId = flt->LensId;
    req.Op = DADA_ISP_ACTUATOR_OP_VCM_SET;
    req.Value = dac;
    NTSTATUS st = DeviceCtrlIoctl(flt->DevCtx, DADA_ISP_ACTUATOR_IOCTL, &req, sizeof(req), &rep, sizeof(rep));
    if (!NT_SUCCESS(st)) return st;
    return rep.NtStatus;
}

static NTSTATUS ApplyFlashMode(_In_ DADA_AVSTREAM_FILTER *flt, _In_ ULONG op, _In_ ULONG ma, _In_ ULONG ms) {
    const DADA_CAM_LENS_META *meta = GetLensMeta(flt->LensId);
    if (!meta->HasFlash && op != DADA_ISP_FLASH_OP_OFF) {
        return STATUS_NOT_SUPPORTED;
    }

    DADA_ISP_FLASH_REQ req = { 0 };
    DADA_ISP_FLASH_REPLY rep = { 0 };
    req.Size = sizeof(req);
    req.Abi = DADA_ISP_ABI_VERSION;
    req.Mode = op;
    req.ChannelMask = 0x03u;
    req.CurrentMa = ma;
    req.DurationMs = ms;

    NTSTATUS st = DeviceCtrlIoctl(flt->DevCtx, DADA_ISP_FLASH_IOCTL, &req, sizeof(req), &rep, sizeof(rep));
    if (NT_SUCCESS(st) && NT_SUCCESS(rep.NtStatus)) {
        if (op == DADA_ISP_FLASH_OP_OFF) {
            InterlockedExchange(&flt->DevCtx->FlashActive, 0);
        } else {
            InterlockedExchange(&flt->DevCtx->FlashActive, 1);
        }
    }
    return NT_SUCCESS(st) ? rep.NtStatus : st;
}

/* ---- KS Property BasicSupport Helper ---- */

static NTSTATUS WriteBasicSupportLong(_In_ PIRP irp,
                                      _In_ ULONG access_flags,
                                      _In_ LONG min_val,
                                      _In_ LONG max_val,
                                      _In_ ULONG step_val,
                                      _In_ LONG def_val,
                                      _In_ BOOLEAN write_ranges) {
    PIO_STACK_LOCATION sp = IoGetCurrentIrpStackLocation(irp);
    ULONG out_len = sp->Parameters.DeviceIoControl.OutputBufferLength;

    if (!write_ranges) {
        if (out_len < sizeof(ULONG)) {
            irp->IoStatus.Information = sizeof(ULONG);
            return STATUS_BUFFER_OVERFLOW;
        }
        *(PULONG)irp->AssociatedIrp.SystemBuffer = access_flags;
        irp->IoStatus.Information = sizeof(ULONG);
        return STATUS_SUCCESS;
    }

    typedef struct _DADA_PROP_LONG_SUPPORT {
        KSPROPERTY_DESCRIPTION   Desc;
        KSPROPERTY_MEMBERSHEADER MembersHeader;
        KSPROPERTY_STEPPING_LONG Stepping;
        KSPROPERTY_MEMBERSHEADER DefaultHeader;
        LONG                     DefaultValue;
    } DADA_PROP_LONG_SUPPORT;

    if (out_len == sizeof(ULONG)) {
        *(PULONG)irp->AssociatedIrp.SystemBuffer = access_flags;
        irp->IoStatus.Information = sizeof(ULONG);
        return STATUS_SUCCESS;
    }
    if (out_len < sizeof(KSPROPERTY_DESCRIPTION)) {
        irp->IoStatus.Information = sizeof(DADA_PROP_LONG_SUPPORT);
        return STATUS_BUFFER_OVERFLOW;
    }
    if (out_len < sizeof(DADA_PROP_LONG_SUPPORT)) {
        PKSPROPERTY_DESCRIPTION desc = (PKSPROPERTY_DESCRIPTION)irp->AssociatedIrp.SystemBuffer;
        RtlZeroMemory(desc, sizeof(*desc));
        desc->AccessFlags = access_flags;
        desc->DescriptionSize = sizeof(DADA_PROP_LONG_SUPPORT);
        desc->PropTypeSet.Set = DadaPropTypeGeneral;
        desc->PropTypeSet.Id = 3u; /* VT_I4 */
        desc->MembersListCount = 2u;
        irp->IoStatus.Information = sizeof(KSPROPERTY_DESCRIPTION);
        return STATUS_SUCCESS;
    }

    DADA_PROP_LONG_SUPPORT *sup = (DADA_PROP_LONG_SUPPORT *)irp->AssociatedIrp.SystemBuffer;
    RtlZeroMemory(sup, sizeof(*sup));
    sup->Desc.AccessFlags = access_flags;
    sup->Desc.DescriptionSize = sizeof(*sup);
    sup->Desc.PropTypeSet.Set = DadaPropTypeGeneral;
    sup->Desc.PropTypeSet.Id = 3u; /* VT_I4 */
    sup->Desc.MembersListCount = 2u;

    sup->MembersHeader.MembersFlags = KSPROPERTY_MEMBER_STEPPEDRANGES;
    sup->MembersHeader.MembersSize = sizeof(KSPROPERTY_STEPPING_LONG);
    sup->MembersHeader.MembersCount = 1u;
    sup->Stepping.Bounds.SignedMinimum = min_val;
    sup->Stepping.Bounds.SignedMaximum = max_val;
    sup->Stepping.SteppingDelta = step_val;

    sup->DefaultHeader.MembersFlags = KSPROPERTY_MEMBER_VALUES;
    sup->DefaultHeader.MembersSize = sizeof(LONG);
    sup->DefaultHeader.MembersCount = 1u;
    sup->DefaultHeader.Flags = KSPROPERTY_MEMBER_FLAG_DEFAULT;
    sup->DefaultValue = def_val;

    irp->IoStatus.Information = sizeof(*sup);
    return STATUS_SUCCESS;
}

/* ---- Standard CameraControl & VideoProcAmp Property Handlers ---- */

static NTSTATUS PropCameraControlSupport(_In_ PIRP irp, _In_ PKSPROPERTY req, _In_ PVOID data) {
    UNREFERENCED_PARAMETER(data);
    PKSFILTER filter = KsGetFilterFromIrp(irp);
    if (!filter || !filter->Context) return STATUS_INVALID_DEVICE_STATE;
    DADA_AVSTREAM_FILTER *flt = (DADA_AVSTREAM_FILTER *)filter->Context;
    const DADA_CAM_LENS_META *meta = GetLensMeta(flt->LensId);

    switch (req->Id) {
    case KSPROPERTY_CAMERACONTROL_EXPOSURE:
        return WriteBasicSupportLong(irp, KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_SET | KSPROPERTY_TYPE_BASICSUPPORT,
                                     DADA_EXP_EV_MIN, DADA_EXP_EV_MAX, 1u, DADA_EXP_EV_DEFAULT, TRUE);
    case KSPROPERTY_CAMERACONTROL_FOCUS:
        if (!meta->HasAf) {
            return WriteBasicSupportLong(irp, KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_BASICSUPPORT,
                                         0, 0, 1u, 0, TRUE);
        }
        return WriteBasicSupportLong(irp, KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_SET | KSPROPERTY_TYPE_BASICSUPPORT,
                                     0, (LONG)meta->VcmMaxDac, 1u, (LONG)meta->VcmDefaultDac, TRUE);
    default:
        return STATUS_NOT_SUPPORTED;
    }
}

static NTSTATUS PropCameraControlGet(_In_ PIRP irp, _In_ PKSPROPERTY req, _In_ PVOID data) {
    PKSFILTER filter = KsGetFilterFromIrp(irp);
    if (!filter || !filter->Context || !data) return STATUS_INVALID_PARAMETER;
    DADA_AVSTREAM_FILTER *flt = (DADA_AVSTREAM_FILTER *)filter->Context;
    const DADA_CAM_LENS_META *meta = GetLensMeta(flt->LensId);
    PKSPROPERTY_CAMERACONTROL_S val = (PKSPROPERTY_CAMERACONTROL_S)data;

    DADA_ISP_3A_REPLY rep;
    NTSTATUS st = Query3aStatus(flt, &rep);

    switch (req->Id) {
    case KSPROPERTY_CAMERACONTROL_EXPOSURE:
        val->Capabilities = KSPROPERTY_CAMERACONTROL_FLAGS_AUTO | KSPROPERTY_CAMERACONTROL_FLAGS_MANUAL;
        if (NT_SUCCESS(st)) {
            val->Value = ExpLinesToEv(rep.ExpLines);
            val->Flags = (rep.AeMode == 2u) ? KSPROPERTY_CAMERACONTROL_FLAGS_MANUAL : KSPROPERTY_CAMERACONTROL_FLAGS_AUTO;
        } else {
            val->Value = flt->LastExpEv;
            val->Flags = flt->LastExpAuto ? KSPROPERTY_CAMERACONTROL_FLAGS_AUTO : KSPROPERTY_CAMERACONTROL_FLAGS_MANUAL;
        }
        irp->IoStatus.Information = sizeof(*val);
        return STATUS_SUCCESS;

    case KSPROPERTY_CAMERACONTROL_FOCUS:
        if (!meta->HasAf) {
            val->Capabilities = KSPROPERTY_CAMERACONTROL_FLAGS_AUTO;
            val->Flags = KSPROPERTY_CAMERACONTROL_FLAGS_AUTO;
            val->Value = 0;
        } else {
            val->Capabilities = KSPROPERTY_CAMERACONTROL_FLAGS_AUTO | KSPROPERTY_CAMERACONTROL_FLAGS_MANUAL;
            if (NT_SUCCESS(st)) {
                val->Value = (LONG)rep.VcmDac;
                val->Flags = (rep.AfMode == 2u) ? KSPROPERTY_CAMERACONTROL_FLAGS_MANUAL : KSPROPERTY_CAMERACONTROL_FLAGS_AUTO;
            } else {
                val->Value = (LONG)flt->LastFocusDac;
                val->Flags = flt->LastFocusAuto ? KSPROPERTY_CAMERACONTROL_FLAGS_AUTO : KSPROPERTY_CAMERACONTROL_FLAGS_MANUAL;
            }
        }
        irp->IoStatus.Information = sizeof(*val);
        return STATUS_SUCCESS;

    default:
        return STATUS_NOT_SUPPORTED;
    }
}

static NTSTATUS PropCameraControlSet(_In_ PIRP irp, _In_ PKSPROPERTY req, _In_ PVOID data) {
    PKSFILTER filter = KsGetFilterFromIrp(irp);
    if (!filter || !filter->Context || !data) return STATUS_INVALID_PARAMETER;
    DADA_AVSTREAM_FILTER *flt = (DADA_AVSTREAM_FILTER *)filter->Context;
    const DADA_CAM_LENS_META *meta = GetLensMeta(flt->LensId);
    PKSPROPERTY_CAMERACONTROL_S val = (PKSPROPERTY_CAMERACONTROL_S)data;

    DADA_ISP_3A_REQ ctrl;

    switch (req->Id) {
    case KSPROPERTY_CAMERACONTROL_EXPOSURE: {
        BOOLEAN is_manual = (val->Flags & KSPROPERTY_CAMERACONTROL_FLAGS_MANUAL) != 0;
        flt->LastExpAuto = is_manual ? 0u : 1u;
        flt->LastExpEv = val->Value;
        Init3aCtrlRmw(flt, &ctrl);
#ifdef DADA_ISP_3A_FLAG_SET_AE
        ctrl.Flags = DADA_ISP_3A_FLAG_SET_AE;
#endif
        ctrl.AeMode = is_manual ? 2u : 1u;
        ctrl.ManualExpLines = EvToExpLines(val->Value);
        ctrl.ManualGainQ8 = 256u;
        NTSTATUS st = Apply3aCtrl(flt, &ctrl, NULL);
        return (st == STATUS_DEVICE_NOT_READY || st == STATUS_OBJECT_NAME_NOT_FOUND) ? STATUS_SUCCESS : st;
    }
    case KSPROPERTY_CAMERACONTROL_FOCUS: {
        if (!meta->HasAf) {
            return (val->Flags & KSPROPERTY_CAMERACONTROL_FLAGS_MANUAL) ? STATUS_NOT_SUPPORTED : STATUS_SUCCESS;
        }
        BOOLEAN is_manual = (val->Flags & KSPROPERTY_CAMERACONTROL_FLAGS_MANUAL) != 0;
        ULONG dac = (val->Value < 0) ? 0u : (ULONG)val->Value;
        if (dac > meta->VcmMaxDac) dac = meta->VcmMaxDac;
        flt->LastFocusAuto = is_manual ? 0u : 1u;
        if (is_manual) flt->LastFocusDac = dac;

        Init3aCtrlRmw(flt, &ctrl);
#ifdef DADA_ISP_3A_FLAG_SET_AF
        ctrl.Flags = DADA_ISP_3A_FLAG_SET_AF;
#endif
        ctrl.AfMode = is_manual ? 2u : 1u;
        ctrl.ManualVcmDac = dac;
        ctrl.AfTrigger = is_manual ? 0u : 1u;
        NTSTATUS st = Apply3aCtrl(flt, &ctrl, NULL);
        if (is_manual) {
            NTSTATUS vcm_st = ApplyVcmPosition(flt, dac);
            if (!NT_SUCCESS(vcm_st) && NT_SUCCESS(st)) st = vcm_st;
        }
        return (st == STATUS_DEVICE_NOT_READY || st == STATUS_OBJECT_NAME_NOT_FOUND) ? STATUS_SUCCESS : st;
    }
    default:
        return STATUS_NOT_SUPPORTED;
    }
}

static NTSTATUS PropVideoProcAmpSupport(_In_ PIRP irp, _In_ PKSPROPERTY req, _In_ PVOID data) {
    UNREFERENCED_PARAMETER(data);
    if (req->Id == KSPROPERTY_VIDEOPROCAMP_WHITEBALANCE) {
        return WriteBasicSupportLong(irp, KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_SET | KSPROPERTY_TYPE_BASICSUPPORT,
                                     DADA_WB_KELVIN_MIN, DADA_WB_KELVIN_MAX, (ULONG)DADA_WB_KELVIN_STEP, DADA_WB_KELVIN_DEFAULT, TRUE);
    }
    return STATUS_NOT_SUPPORTED;
}

static NTSTATUS PropVideoProcAmpGet(_In_ PIRP irp, _In_ PKSPROPERTY req, _In_ PVOID data) {
    if (req->Id != KSPROPERTY_VIDEOPROCAMP_WHITEBALANCE) return STATUS_NOT_SUPPORTED;
    PKSFILTER filter = KsGetFilterFromIrp(irp);
    if (!filter || !filter->Context || !data) return STATUS_INVALID_PARAMETER;
    DADA_AVSTREAM_FILTER *flt = (DADA_AVSTREAM_FILTER *)filter->Context;
    PKSPROPERTY_VIDEOPROCAMP_S val = (PKSPROPERTY_VIDEOPROCAMP_S)data;

    DADA_ISP_3A_REPLY rep;
    NTSTATUS st = Query3aStatus(flt, &rep);
    val->Capabilities = KSPROPERTY_VIDEOPROCAMP_FLAGS_AUTO | KSPROPERTY_VIDEOPROCAMP_FLAGS_MANUAL;
    if (NT_SUCCESS(st)) {
        val->Value = WbGainsQ8ToKelvin(rep.GainRQ8, rep.GainBQ8);
        val->Flags = (rep.AwbMode == 2u) ? KSPROPERTY_VIDEOPROCAMP_FLAGS_MANUAL : KSPROPERTY_VIDEOPROCAMP_FLAGS_AUTO;
    } else {
        val->Value = flt->LastWbKelvin;
        val->Flags = flt->LastWbAuto ? KSPROPERTY_VIDEOPROCAMP_FLAGS_AUTO : KSPROPERTY_VIDEOPROCAMP_FLAGS_MANUAL;
    }
    irp->IoStatus.Information = sizeof(*val);
    return STATUS_SUCCESS;
}

static NTSTATUS PropVideoProcAmpSet(_In_ PIRP irp, _In_ PKSPROPERTY req, _In_ PVOID data) {
    if (req->Id != KSPROPERTY_VIDEOPROCAMP_WHITEBALANCE) return STATUS_NOT_SUPPORTED;
    PKSFILTER filter = KsGetFilterFromIrp(irp);
    if (!filter || !filter->Context || !data) return STATUS_INVALID_PARAMETER;
    DADA_AVSTREAM_FILTER *flt = (DADA_AVSTREAM_FILTER *)filter->Context;
    PKSPROPERTY_VIDEOPROCAMP_S val = (PKSPROPERTY_VIDEOPROCAMP_S)data;

    BOOLEAN is_manual = (val->Flags & KSPROPERTY_VIDEOPROCAMP_FLAGS_MANUAL) != 0;
    flt->LastWbAuto = is_manual ? 0u : 1u;
    flt->LastWbKelvin = val->Value;

    DADA_ISP_3A_REQ ctrl;
    Init3aCtrlRmw(flt, &ctrl);
#ifdef DADA_ISP_3A_FLAG_SET_AWB
    ctrl.Flags = DADA_ISP_3A_FLAG_SET_AWB;
#endif
    ctrl.AwbMode = is_manual ? 2u : 1u;
    KelvinToWbGainsQ8(val->Value, &ctrl.ManualGainRQ8, &ctrl.ManualGainGQ8, &ctrl.ManualGainBQ8);
    NTSTATUS st = Apply3aCtrl(flt, &ctrl, NULL);
    return (st == STATUS_DEVICE_NOT_READY || st == STATUS_OBJECT_NAME_NOT_FOUND) ? STATUS_SUCCESS : st;
}

static NTSTATUS PropFlashLegacySupport(_In_ PIRP irp, _In_ PKSPROPERTY req, _In_ PVOID data) {
    UNREFERENCED_PARAMETER(req);
    UNREFERENCED_PARAMETER(data);
    return WriteBasicSupportLong(irp, KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_SET | KSPROPERTY_TYPE_BASICSUPPORT,
                                 0, 2, 1u, 0, FALSE);
}

static NTSTATUS PropFlashLegacyGet(_In_ PIRP irp, _In_ PKSPROPERTY req, _In_ PVOID data) {
    UNREFERENCED_PARAMETER(req);
    PKSFILTER filter = KsGetFilterFromIrp(irp);
    if (!filter || !filter->Context || !data) return STATUS_INVALID_PARAMETER;
    DADA_AVSTREAM_FILTER *flt = (DADA_AVSTREAM_FILTER *)filter->Context;
    const DADA_CAM_LENS_META *meta = GetLensMeta(flt->LensId);
    PKSPROPERTY_CAMERACONTROL_FLASH_S fl = (PKSPROPERTY_CAMERACONTROL_FLASH_S)data;
    fl->Flash = meta->HasFlash ? flt->LastFlashMode : KSPROPERTY_CAMERACONTROL_FLASH_OFF;
    fl->Capabilities = meta->HasFlash ? (KSPROPERTY_CAMERACONTROL_FLASH_FLAGS_AUTO | KSPROPERTY_CAMERACONTROL_FLASH_FLAGS_MANUAL) : 0u;
    irp->IoStatus.Information = sizeof(*fl);
    return STATUS_SUCCESS;
}

static NTSTATUS PropFlashLegacySet(_In_ PIRP irp, _In_ PKSPROPERTY req, _In_ PVOID data) {
    UNREFERENCED_PARAMETER(req);
    PKSFILTER filter = KsGetFilterFromIrp(irp);
    if (!filter || !filter->Context || !data) return STATUS_INVALID_PARAMETER;
    DADA_AVSTREAM_FILTER *flt = (DADA_AVSTREAM_FILTER *)filter->Context;
    const DADA_CAM_LENS_META *meta = GetLensMeta(flt->LensId);
    PKSPROPERTY_CAMERACONTROL_FLASH_S fl = (PKSPROPERTY_CAMERACONTROL_FLASH_S)data;

    if (!meta->HasFlash) {
        return (fl->Flash == KSPROPERTY_CAMERACONTROL_FLASH_OFF) ? STATUS_SUCCESS : STATUS_NOT_SUPPORTED;
    }
    if (fl->Flash != KSPROPERTY_CAMERACONTROL_FLASH_OFF &&
        fl->Flash != KSPROPERTY_CAMERACONTROL_FLASH_ON &&
        fl->Flash != KSPROPERTY_CAMERACONTROL_FLASH_AUTO) {
        return STATUS_INVALID_PARAMETER;
    }
    /* Arm OFF/ON/AUTO without prematurely firing strobe; still pin fires strobe at capture time */
    flt->LastFlashMode = fl->Flash;
    if (fl->Flash == KSPROPERTY_CAMERACONTROL_FLASH_OFF && !flt->LastTorchMode) {
        ForceFlashOff(flt->DevCtx);
    }
    return STATUS_SUCCESS;
}

/* ---- PROPSETID_VIDCAP_VIDEOCONTROL (Still Pin Trigger & Caps) ---- */

static NTSTATUS PropVideoControlSupport(_In_ PIRP irp, _In_ PKSPROPERTY req, _In_ PVOID data) {
    UNREFERENCED_PARAMETER(data);
    switch (req->Id) {
    case KSPROPERTY_VIDEOCONTROL_CAPS:
        return WriteBasicSupportLong(irp, KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_BASICSUPPORT,
                                     0, 0, 0u, 0, FALSE);
    case KSPROPERTY_VIDEOCONTROL_MODE:
        return WriteBasicSupportLong(irp, KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_SET | KSPROPERTY_TYPE_BASICSUPPORT,
                                     0, 0, 0u, 0, FALSE);
    default:
        return STATUS_NOT_SUPPORTED;
    }
}

static NTSTATUS PropVideoControlGet(_In_ PIRP irp, _In_ PKSPROPERTY req, _In_ PVOID data) {
    PKSFILTER filter = KsGetFilterFromIrp(irp);
    if (!filter || !filter->Context || !data) return STATUS_INVALID_PARAMETER;
    DADA_AVSTREAM_FILTER *flt = (DADA_AVSTREAM_FILTER *)filter->Context;
    PIO_STACK_LOCATION sp = IoGetCurrentIrpStackLocation(irp);
    ULONG in_len = sp->Parameters.DeviceIoControl.InputBufferLength;
    ULONG out_len = sp->Parameters.DeviceIoControl.OutputBufferLength;

    switch (req->Id) {
    case KSPROPERTY_VIDEOCONTROL_CAPS: {
        if (out_len < sizeof(KSPROPERTY_VIDEOCONTROL_CAPS_S)) {
            irp->IoStatus.Information = sizeof(KSPROPERTY_VIDEOCONTROL_CAPS_S);
            return STATUS_BUFFER_OVERFLOW;
        }
        PKSPROPERTY_VIDEOCONTROL_CAPS_S caps = (PKSPROPERTY_VIDEOCONTROL_CAPS_S)data;
        ULONG idx = (in_len >= sizeof(KSPROPERTY_VIDEOCONTROL_CAPS_S))
                        ? ((const KSPROPERTY_VIDEOCONTROL_CAPS_S *)req)->StreamIndex
                        : caps->StreamIndex;
        if (idx >= DADA_CAM_PIN_COUNT) return STATUS_INVALID_PARAMETER;
        caps->StreamIndex = idx;
        caps->VideoControlCaps = (idx == DADA_CAM_PIN_STILL)
                                     ? (KS_VideoControlFlag_ExternalTriggerEnable |
                                        KS_VideoControlFlag_Trigger |
                                        KS_VideoControlFlag_IndependentImagePin)
                                     : 0u;
        irp->IoStatus.Information = sizeof(*caps);
        return STATUS_SUCCESS;
    }
    case KSPROPERTY_VIDEOCONTROL_MODE: {
        if (out_len < sizeof(KSPROPERTY_VIDEOCONTROL_MODE_S)) {
            irp->IoStatus.Information = sizeof(KSPROPERTY_VIDEOCONTROL_MODE_S);
            return STATUS_BUFFER_OVERFLOW;
        }
        PKSPROPERTY_VIDEOCONTROL_MODE_S mode = (PKSPROPERTY_VIDEOCONTROL_MODE_S)data;
        ULONG idx = (in_len >= sizeof(KSPROPERTY_VIDEOCONTROL_MODE_S))
                        ? ((const KSPROPERTY_VIDEOCONTROL_MODE_S *)req)->StreamIndex
                        : mode->StreamIndex;
        if (idx >= DADA_CAM_PIN_COUNT) return STATUS_INVALID_PARAMETER;
        mode->StreamIndex = idx;
        mode->Mode = flt->VideoControlMode[idx];
        irp->IoStatus.Information = sizeof(*mode);
        return STATUS_SUCCESS;
    }
    default:
        return STATUS_NOT_SUPPORTED;
    }
}

static NTSTATUS PropVideoControlSet(_In_ PIRP irp, _In_ PKSPROPERTY req, _In_ PVOID data) {
    PKSFILTER filter = KsGetFilterFromIrp(irp);
    if (!filter || !filter->Context || !data) return STATUS_INVALID_PARAMETER;
    DADA_AVSTREAM_FILTER *flt = (DADA_AVSTREAM_FILTER *)filter->Context;
    PIO_STACK_LOCATION sp = IoGetCurrentIrpStackLocation(irp);
    ULONG out_len = sp->Parameters.DeviceIoControl.OutputBufferLength;

    if (req->Id != KSPROPERTY_VIDEOCONTROL_MODE) return STATUS_NOT_SUPPORTED;
    if (out_len < sizeof(KSPROPERTY_VIDEOCONTROL_MODE_S)) return STATUS_BUFFER_TOO_SMALL;

    PKSPROPERTY_VIDEOCONTROL_MODE_S mode = (PKSPROPERTY_VIDEOCONTROL_MODE_S)data;
    if (mode->StreamIndex >= DADA_CAM_PIN_COUNT) return STATUS_INVALID_PARAMETER;
    flt->VideoControlMode[mode->StreamIndex] = mode->Mode;
    if (mode->StreamIndex == DADA_CAM_PIN_STILL && (mode->Mode & KS_VideoControlFlag_Trigger)) {
        KsFilterAcquireControl(filter);
        PKSPIN still_pin = KsFilterGetFirstChildPin(filter, DADA_CAM_PIN_STILL);
        if (still_pin) {
            KsPinAttemptProcessing(still_pin, TRUE);
        }
        KsFilterReleaseControl(filter);
    }
    return STATUS_SUCCESS;
}

/* ---- ExtendedCameraControl (KSPROPERTYSETID_ExtendedCameraControl) ---- */

typedef struct _DADA_EXT_VIDEOPROC {
    KSCAMERA_EXTENDEDPROP_HEADER          Header;
    KSCAMERA_EXTENDEDPROP_VIDEOPROCSETTING Setting;
} DADA_EXT_VIDEOPROC;

/* Diagnostic front sensor only. Use the WDK FACEAUTH_MODE payload even
 * though the setting is carried in Flags. Preserve the caller's scope. */
static NTSTATUS FaceAuthProperty(DADA_AVSTREAM_FILTER *flt, PIRP irp, PVOID data,
                                 ULONG length, BOOLEAN set) {
    if (!flt->DevCtx || !flt->DevCtx->DiagnosticSensorCameraEnabled ||
        flt->LensId != DADA_CAM_LENS_FRONT)
        return STATUS_NOT_SUPPORTED;
    const ULONG need = sizeof(DADA_EXT_VIDEOPROC);
    if (!data || length < need) {
        if (set) return STATUS_BUFFER_TOO_SMALL;
        irp->IoStatus.Information = need;
        return STATUS_BUFFER_OVERFLOW;
    }
    PKSCAMERA_EXTENDEDPROP_HEADER hdr = (PKSCAMERA_EXTENDEDPROP_HEADER)data;
    const ULONG pin = hdr->PinId;
    if (pin != 0u && pin != KSCAMERA_EXTENDEDPROP_FILTERSCOPE) {
        hdr->Result = (ULONG)STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }
    const ULONGLONG disabled = KSCAMERA_EXTENDEDPROP_FACEAUTH_MODE_DISABLED;
    const ULONGLONG background = KSCAMERA_EXTENDEDPROP_FACEAUTH_MODE_BACKGROUND_SUBTRACTION;
    if (set) {
        if (hdr->Version != 1u || hdr->Size != need ||
            (hdr->Flags != disabled && hdr->Flags != background)) {
            hdr->Result = (ULONG)STATUS_INVALID_PARAMETER;
            return STATUS_INVALID_PARAMETER;
        }
        flt->FaceAuthMode = hdr->Flags;
    } else {
        RtlZeroMemory(data, need);
        hdr->Version = 1u;
        hdr->PinId = pin;
        hdr->Size = need;
        hdr->Capability = disabled | background;
        hdr->Flags = flt->FaceAuthMode ? flt->FaceAuthMode : disabled;
        irp->IoStatus.Information = need;
    }
    hdr->Result = 0u;
    return STATUS_SUCCESS;
}

static NTSTATUS PropExtSupport(_In_ PIRP irp, _In_ PKSPROPERTY req, _In_ PVOID data) {
    UNREFERENCED_PARAMETER(data);
    if (req->Id == KSPROPERTY_CAMERACONTROL_EXTENDED_FACEAUTH_MODE) {
        PKSFILTER filter = KsGetFilterFromIrp(irp);
        DADA_AVSTREAM_FILTER *flt = (filter && filter->Context) ? (DADA_AVSTREAM_FILTER *)filter->Context : NULL;
        if (!flt || !flt->DevCtx || !flt->DevCtx->DiagnosticSensorCameraEnabled ||
            flt->LensId != DADA_CAM_LENS_FRONT) {
            return STATUS_NOT_SUPPORTED;
        }
    }
    ULONG flags = KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_SET | KSPROPERTY_TYPE_BASICSUPPORT;
    if (req->Id == KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSSTATE ||
        req->Id == KSPROPERTY_CAMERACONTROL_EXTENDED_MAXVIDFPS_PHOTORES) {
        flags = KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_BASICSUPPORT;
    }
    return WriteBasicSupportLong(irp, flags, 0, 0, 0u, 0, FALSE);
}

static NTSTATUS PropExtGet(_In_ PIRP irp, _In_ PKSPROPERTY req, _In_ PVOID data) {
    PKSFILTER filter = KsGetFilterFromIrp(irp);
    if (!filter || !filter->Context) return STATUS_INVALID_DEVICE_STATE;
    DADA_AVSTREAM_FILTER *flt = (DADA_AVSTREAM_FILTER *)filter->Context;
    const DADA_CAM_LENS_META *meta = GetLensMeta(flt->LensId);
    PIO_STACK_LOCATION sp = IoGetCurrentIrpStackLocation(irp);
    ULONG out_len = sp->Parameters.DeviceIoControl.OutputBufferLength;
    if (req->Id == KSPROPERTY_CAMERACONTROL_EXTENDED_FACEAUTH_MODE)
        return FaceAuthProperty(flt, irp, data, out_len, FALSE);

    typedef struct _DADA_EXT_VALUE {
        KSCAMERA_EXTENDEDPROP_HEADER Header;
        KSCAMERA_EXTENDEDPROP_VALUE  Value;
    } DADA_EXT_VALUE;

    typedef struct _DADA_EXT_PHOTOMODE {
        KSCAMERA_EXTENDEDPROP_HEADER    Header;
        KSCAMERA_EXTENDEDPROP_PHOTOMODE PhotoMode;
    } DADA_EXT_PHOTOMODE;

    typedef struct _DADA_EXT_MAXVIDFPS {
        KSCAMERA_EXTENDEDPROP_HEADER       Header;
        KSCAMERA_MAXVIDEOFPS_FORPHOTORES   MaxVidFps;
    } DADA_EXT_MAXVIDFPS;

    DADA_ISP_3A_REPLY rep = { 0 };
    NTSTATUS qst = Query3aStatus(flt, &rep);

    switch (req->Id) {
    case KSPROPERTY_CAMERACONTROL_EXTENDED_TORCHMODE:
    case KSPROPERTY_CAMERACONTROL_EXTENDED_FLASHMODE: {
        ULONG need = sizeof(DADA_EXT_VALUE);
        if (out_len < need || !data) {
            irp->IoStatus.Information = need;
            return STATUS_BUFFER_OVERFLOW;
        }
        DADA_EXT_VALUE *ext = (DADA_EXT_VALUE *)data;
        RtlZeroMemory(ext, sizeof(*ext));
        ext->Header.Version = 1u;
        ext->Header.PinId = KSCAMERA_EXTENDEDPROP_FILTERSCOPE;
        ext->Header.Size = need;
        ext->Header.Result = 0u;
        if (req->Id == KSPROPERTY_CAMERACONTROL_EXTENDED_TORCHMODE) {
            ext->Header.Capability = meta->HasFlash ?
                (KSCAMERA_EXTENDEDPROP_VIDEOTORCH_OFF | KSCAMERA_EXTENDEDPROP_VIDEOTORCH_ON) :
                KSCAMERA_EXTENDEDPROP_VIDEOTORCH_OFF;
            ext->Header.Flags = (meta->HasFlash && flt->LastTorchMode) ?
                KSCAMERA_EXTENDEDPROP_VIDEOTORCH_ON : KSCAMERA_EXTENDEDPROP_VIDEOTORCH_OFF;
        } else {
            ext->Header.Capability = meta->HasFlash ?
                (KSCAMERA_EXTENDEDPROP_FLASH_OFF | KSCAMERA_EXTENDEDPROP_FLASH_ON | KSCAMERA_EXTENDEDPROP_FLASH_AUTO) :
                KSCAMERA_EXTENDEDPROP_FLASH_OFF;
            if (!meta->HasFlash || flt->LastFlashMode == KSPROPERTY_CAMERACONTROL_FLASH_OFF) {
                ext->Header.Flags = KSCAMERA_EXTENDEDPROP_FLASH_OFF;
            } else if (flt->LastFlashMode == KSPROPERTY_CAMERACONTROL_FLASH_ON) {
                ext->Header.Flags = KSCAMERA_EXTENDEDPROP_FLASH_ON;
            } else {
                ext->Header.Flags = KSCAMERA_EXTENDEDPROP_FLASH_AUTO;
            }
        }
        irp->IoStatus.Information = need;
        return STATUS_SUCCESS;
    }

    case KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSSTATE: {
        ULONG need = sizeof(KSCAMERA_EXTENDEDPROP_HEADER);
        if (out_len < need || !data) {
            irp->IoStatus.Information = need;
            return STATUS_BUFFER_OVERFLOW;
        }
        PKSCAMERA_EXTENDEDPROP_HEADER hdr = (PKSCAMERA_EXTENDEDPROP_HEADER)data;
        RtlZeroMemory(hdr, sizeof(*hdr));
        hdr->Version = 1u;
        hdr->PinId = KSCAMERA_EXTENDEDPROP_FILTERSCOPE;
        hdr->Size = need;
        hdr->Flags = NT_SUCCESS(qst) ?
            Map3aAfStateToExtended(rep.AfState, rep.AfConverged, meta->HasAf) :
            KSCAMERA_EXTENDEDPROP_FOCUSSTATE_FOCUSED;
        irp->IoStatus.Information = need;
        return STATUS_SUCCESS;
    }

    case KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSMODE:
    case KSPROPERTY_CAMERACONTROL_EXTENDED_EXPOSUREMODE:
    case KSPROPERTY_CAMERACONTROL_EXTENDED_WHITEBALANCEMODE: {
        ULONG need = sizeof(DADA_EXT_VIDEOPROC);
        if (out_len < need || !data) {
            irp->IoStatus.Information = need;
            return STATUS_BUFFER_OVERFLOW;
        }
        DADA_EXT_VIDEOPROC *ext = (DADA_EXT_VIDEOPROC *)data;
        RtlZeroMemory(ext, sizeof(*ext));
        ext->Header.Version = 1u;
        ext->Header.PinId = KSCAMERA_EXTENDEDPROP_FILTERSCOPE;
        ext->Header.Size = need;

        if (req->Id == KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSMODE) {
            ext->Header.Capability = meta->HasAf ?
                (KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_AUTO |
                 KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_MANUAL |
                 KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_LOCK |
                 KSCAMERA_EXTENDEDPROP_FOCUS_CONTINUOUS) :
                KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_AUTO;
            if (!meta->HasAf) {
                ext->Header.Flags = KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_AUTO;
            } else if (NT_SUCCESS(qst) && rep.AfMode == 2u) {
                ext->Header.Flags = KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_MANUAL;
            } else if (NT_SUCCESS(qst) && rep.AfMode == 3u) {
                ext->Header.Flags = KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_LOCK;
            } else {
                ext->Header.Flags = KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_AUTO | KSCAMERA_EXTENDEDPROP_FOCUS_CONTINUOUS;
            }
            ext->Setting.Min = 0;
            ext->Setting.Max = (LONG)meta->VcmMaxDac;
            ext->Setting.Step = 1;
            ext->Setting.VideoProc.Value.l = NT_SUCCESS(qst) ? (LONG)rep.VcmDac : (LONG)flt->LastFocusDac;
        } else if (req->Id == KSPROPERTY_CAMERACONTROL_EXTENDED_EXPOSUREMODE) {
            ext->Header.Capability = KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_AUTO |
                                     KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_MANUAL |
                                     KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_LOCK;
            if (NT_SUCCESS(qst) && rep.AeMode == 2u) {
                ext->Header.Flags = KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_MANUAL;
            } else if (NT_SUCCESS(qst) && rep.AeMode == 3u) {
                ext->Header.Flags = KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_LOCK;
            } else {
                ext->Header.Flags = KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_AUTO;
            }
            ext->Setting.Min = DADA_EXP_EV_MIN;
            ext->Setting.Max = DADA_EXP_EV_MAX;
            ext->Setting.Step = 1;
            ext->Setting.VideoProc.Value.l = NT_SUCCESS(qst) ? ExpLinesToEv(rep.ExpLines) : flt->LastExpEv;
        } else {
            ext->Header.Capability = KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_AUTO |
                                     KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_MANUAL |
                                     KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_LOCK;
            if (NT_SUCCESS(qst) && rep.AwbMode == 2u) {
                ext->Header.Flags = KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_MANUAL;
            } else if (NT_SUCCESS(qst) && rep.AwbMode == 3u) {
                ext->Header.Flags = KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_LOCK;
            } else {
                ext->Header.Flags = KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_AUTO;
            }
            ext->Setting.Mode = KSCAMERA_EXTENDEDPROP_WHITEBALANCE_TEMPERATURE;
            ext->Setting.Min = DADA_WB_KELVIN_MIN;
            ext->Setting.Max = DADA_WB_KELVIN_MAX;
            ext->Setting.Step = DADA_WB_KELVIN_STEP;
            ext->Setting.VideoProc.Value.l = NT_SUCCESS(qst) ?
                WbGainsQ8ToKelvin(rep.GainRQ8, rep.GainBQ8) : flt->LastWbKelvin;
        }
        irp->IoStatus.Information = need;
        return STATUS_SUCCESS;
    }

    case KSPROPERTY_CAMERACONTROL_EXTENDED_PHOTOMODE: {
        ULONG need = sizeof(DADA_EXT_PHOTOMODE);
        if (out_len < need || !data) {
            irp->IoStatus.Information = need;
            return STATUS_BUFFER_OVERFLOW;
        }
        DADA_EXT_PHOTOMODE *pm = (DADA_EXT_PHOTOMODE *)data;
        RtlZeroMemory(pm, sizeof(*pm));
        pm->Header.Version = 1u;
        pm->Header.PinId = KSCAMERA_EXTENDEDPROP_FILTERSCOPE;
        pm->Header.Size = need;
        pm->Header.Capability = KSCAMERA_EXTENDEDPROP_PHOTOMODE_NORMAL;
        pm->Header.Flags = KSCAMERA_EXTENDEDPROP_PHOTOMODE_NORMAL;
        pm->PhotoMode.RequestedHistoryFrames = flt->PhotoHistoryFrames;
        pm->PhotoMode.MaxHistoryFrames = 0u;
        pm->PhotoMode.SubMode = KSCAMERA_EXTENDEDPROP_PHOTOMODE_SEQUENCE_SUB_NONE;
        irp->IoStatus.Information = need;
        return STATUS_SUCCESS;
    }

    case KSPROPERTY_CAMERACONTROL_EXTENDED_MAXVIDFPS_PHOTORES: {
        ULONG need = sizeof(DADA_EXT_MAXVIDFPS);
        if (out_len < need || !data) {
            irp->IoStatus.Information = need;
            return STATUS_BUFFER_OVERFLOW;
        }
        ULONG in_len = sp->Parameters.DeviceIoControl.InputBufferLength;
        DADA_EXT_MAXVIDFPS *mv = (DADA_EXT_MAXVIDFPS *)data;
        ULONG pw = mv->MaxVidFps.PhotoResWidth;
        ULONG ph = mv->MaxVidFps.PhotoResHeight;
        if (in_len >= sizeof(KSPROPERTY) + need) {
            const DADA_EXT_MAXVIDFPS *in_mv = (const DADA_EXT_MAXVIDFPS *)((const UCHAR *)req + sizeof(KSPROPERTY));
            if (in_mv->MaxVidFps.PhotoResWidth != 0 || in_mv->MaxVidFps.PhotoResHeight != 0) {
                pw = in_mv->MaxVidFps.PhotoResWidth;
                ph = in_mv->MaxVidFps.PhotoResHeight;
            }
        }
        mv->Header.Version = 1u;
        mv->Header.PinId = KSCAMERA_EXTENDEDPROP_FILTERSCOPE;
        mv->Header.Size = need;
        mv->Header.Capability = 0u;
        mv->Header.Flags = 0u;
        mv->Header.Result = 0u;
        mv->MaxVidFps.PhotoResWidth = pw;
        mv->MaxVidFps.PhotoResHeight = ph;
        if (pw > 4096u || ph > 4096u) {
            mv->MaxVidFps.PreviewFPSNum = 0u;
            mv->MaxVidFps.PreviewFPSDenom = 1u;
            if (flt->LensId == DADA_CAM_LENS_ULTRA) {
                mv->MaxVidFps.CaptureFPSNum = 10u;
            } else {
                mv->MaxVidFps.CaptureFPSNum = 15u;
            }
            mv->MaxVidFps.CaptureFPSDenom = 1u;
        } else {
            mv->MaxVidFps.PreviewFPSNum = 60u;
            mv->MaxVidFps.PreviewFPSDenom = 1u;
            mv->MaxVidFps.CaptureFPSNum = 30u;
            mv->MaxVidFps.CaptureFPSDenom = 1u;
        }
        irp->IoStatus.Information = need;
        return STATUS_SUCCESS;
    }

    default:
        return STATUS_NOT_SUPPORTED;
    }
}

static NTSTATUS PropExtSet(_In_ PIRP irp, _In_ PKSPROPERTY req, _In_ PVOID data) {
    PKSFILTER filter = KsGetFilterFromIrp(irp);
    if (!filter || !filter->Context || !data) return STATUS_INVALID_PARAMETER;
    DADA_AVSTREAM_FILTER *flt = (DADA_AVSTREAM_FILTER *)filter->Context;
    const DADA_CAM_LENS_META *meta = GetLensMeta(flt->LensId);
    PIO_STACK_LOCATION sp = IoGetCurrentIrpStackLocation(irp);
    ULONG out_len = sp->Parameters.DeviceIoControl.OutputBufferLength;
    if (req->Id == KSPROPERTY_CAMERACONTROL_EXTENDED_FACEAUTH_MODE)
        return FaceAuthProperty(flt, irp, data, out_len, TRUE);
    if (out_len < sizeof(KSCAMERA_EXTENDEDPROP_HEADER)) return STATUS_BUFFER_TOO_SMALL;

    PKSCAMERA_EXTENDEDPROP_HEADER hdr = (PKSCAMERA_EXTENDEDPROP_HEADER)data;

    switch (req->Id) {
    case KSPROPERTY_CAMERACONTROL_EXTENDED_TORCHMODE: {
        if (!meta->HasFlash) {
            NTSTATUS st = (hdr->Flags == KSCAMERA_EXTENDEDPROP_VIDEOTORCH_OFF) ? STATUS_SUCCESS : STATUS_NOT_SUPPORTED;
            hdr->Result = (ULONG)st;
            return st;
        }
        if (hdr->Flags & (KSCAMERA_EXTENDEDPROP_VIDEOTORCH_ON | KSCAMERA_EXTENDEDPROP_VIDEOTORCH_ON_ADJUSTABLEPOWER)) {
            flt->LastTorchMode = 1u;
            NTSTATUS st = ApplyFlashMode(flt, DADA_ISP_FLASH_OP_TORCH, 80u, 0u);
            hdr->Result = (ULONG)st;
            return st;
        }
        flt->LastTorchMode = 0u;
        NTSTATUS st = ApplyFlashMode(flt, DADA_ISP_FLASH_OP_OFF, 0u, 0u);
        hdr->Result = (ULONG)st;
        return st;
    }

    case KSPROPERTY_CAMERACONTROL_EXTENDED_FLASHMODE: {
        if (!meta->HasFlash) {
            NTSTATUS st = (hdr->Flags == KSCAMERA_EXTENDEDPROP_FLASH_OFF) ? STATUS_SUCCESS : STATUS_NOT_SUPPORTED;
            hdr->Result = (ULONG)st;
            return st;
        }
        /* Arm OFF/ON/AUTO without prematurely firing strobe; still capture fires strobe after STREAM_OPEN */
        if (hdr->Flags & (KSCAMERA_EXTENDEDPROP_FLASH_ON | KSCAMERA_EXTENDEDPROP_FLASH_ON_ADJUSTABLEPOWER)) {
            flt->LastFlashMode = KSPROPERTY_CAMERACONTROL_FLASH_ON;
        } else if (hdr->Flags & KSCAMERA_EXTENDEDPROP_FLASH_AUTO) {
            flt->LastFlashMode = KSPROPERTY_CAMERACONTROL_FLASH_AUTO;
        } else {
            flt->LastFlashMode = KSPROPERTY_CAMERACONTROL_FLASH_OFF;
            if (!flt->LastTorchMode) {
                ForceFlashOff(flt->DevCtx);
            }
        }
        hdr->Result = 0u;
        return STATUS_SUCCESS;
    }

    case KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSMODE:
    case KSPROPERTY_CAMERACONTROL_EXTENDED_EXPOSUREMODE:
    case KSPROPERTY_CAMERACONTROL_EXTENDED_WHITEBALANCEMODE: {
        PKSCAMERA_EXTENDEDPROP_VIDEOPROCSETTING setting = NULL;
        if (out_len >= sizeof(KSCAMERA_EXTENDEDPROP_HEADER) + sizeof(KSCAMERA_EXTENDEDPROP_VIDEOPROCSETTING)) {
            setting = (PKSCAMERA_EXTENDEDPROP_VIDEOPROCSETTING)(hdr + 1);
        }
        DADA_ISP_3A_REQ ctrl;
        Init3aCtrlRmw(flt, &ctrl);

        if (req->Id == KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSMODE) {
            if (!meta->HasAf) {
                return (hdr->Flags & KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_MANUAL) ? STATUS_NOT_SUPPORTED : STATUS_SUCCESS;
            }
#ifdef DADA_ISP_3A_FLAG_SET_AF
            ctrl.Flags = DADA_ISP_3A_FLAG_SET_AF;
#endif
            if (hdr->Flags & KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_MANUAL) {
                ULONG dac = setting ? (ULONG)setting->VideoProc.Value.l : flt->LastFocusDac;
                if (dac > meta->VcmMaxDac) dac = meta->VcmMaxDac;
                flt->LastFocusAuto = 0u;
                flt->LastFocusDac = dac;
                ctrl.AfMode = 2u;
                ctrl.ManualVcmDac = dac;
                (VOID)ApplyVcmPosition(flt, dac);
            } else if (hdr->Flags & KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_LOCK) {
                ctrl.AfMode = 3u;
            } else {
                flt->LastFocusAuto = 1u;
                ctrl.AfMode = 1u;
                ctrl.AfTrigger = (hdr->Flags & KSCAMERA_EXTENDEDPROP_FOCUS_CONTINUOUS) ? 0u : 1u;
            }
        } else if (req->Id == KSPROPERTY_CAMERACONTROL_EXTENDED_EXPOSUREMODE) {
#ifdef DADA_ISP_3A_FLAG_SET_AE
            ctrl.Flags = DADA_ISP_3A_FLAG_SET_AE;
#endif
            if (hdr->Flags & KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_MANUAL) {
                LONG ev = setting ? setting->VideoProc.Value.l : flt->LastExpEv;
                flt->LastExpAuto = 0u;
                flt->LastExpEv = ev;
                ctrl.AeMode = 2u;
                ctrl.ManualExpLines = EvToExpLines(ev);
                ctrl.ManualGainQ8 = 256u;
            } else if (hdr->Flags & KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_LOCK) {
                ctrl.AeMode = 3u;
            } else {
                flt->LastExpAuto = 1u;
                ctrl.AeMode = 1u;
            }
        } else {
#ifdef DADA_ISP_3A_FLAG_SET_AWB
            ctrl.Flags = DADA_ISP_3A_FLAG_SET_AWB;
#endif
            if (hdr->Flags & KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_MANUAL) {
                LONG k = setting ? setting->VideoProc.Value.l : flt->LastWbKelvin;
                flt->LastWbAuto = 0u;
                flt->LastWbKelvin = k;
                ctrl.AwbMode = 2u;
                KelvinToWbGainsQ8(k, &ctrl.ManualGainRQ8, &ctrl.ManualGainGQ8, &ctrl.ManualGainBQ8);
            } else if (hdr->Flags & KSCAMERA_EXTENDEDPROP_VIDEOPROCFLAG_LOCK) {
                ctrl.AwbMode = 3u;
            } else {
                flt->LastWbAuto = 1u;
                ctrl.AwbMode = 1u;
            }
        }
        NTSTATUS st = Apply3aCtrl(flt, &ctrl, NULL);
        if (st == STATUS_DEVICE_NOT_READY || st == STATUS_OBJECT_NAME_NOT_FOUND) st = STATUS_SUCCESS;
        hdr->Result = (ULONG)st;
        return st;
    }

    case KSPROPERTY_CAMERACONTROL_EXTENDED_PHOTOMODE: {
        if (hdr->Flags & KSCAMERA_EXTENDEDPROP_PHOTOMODE_SEQUENCE) {
            hdr->Result = (ULONG)STATUS_NOT_SUPPORTED;
            return STATUS_NOT_SUPPORTED;
        }
        flt->PhotoModeFlags = KSCAMERA_EXTENDEDPROP_PHOTOMODE_NORMAL;
        flt->PhotoHistoryFrames = 0u;
        hdr->Result = 0u;
        return STATUS_SUCCESS;
    }

    default:
        return STATUS_NOT_SUPPORTED;
    }
}

/* ---- Property Automation Tables ---- */

#define DADA_KSPROP_ITEM(id, get_fn, min_data, set_fn, sup_fn) \
    { \
        .PropertyId = (id), \
        { .GetPropertyHandler = (PFNKSHANDLER)(get_fn) }, \
        .MinProperty = sizeof(KSPROPERTY), \
        .MinData = (min_data), \
        { .SetPropertyHandler = (PFNKSHANDLER)(set_fn) }, \
        .Values = NULL, \
        .RelationsCount = 0u, \
        .Relations = NULL, \
        .SupportHandler = (PFNKSHANDLER)(sup_fn), \
        .SerializedSize = 0u, \
    }

DEFINE_KSPROPERTY_TABLE(CameraControlItems) {
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_EXPOSURE,
                     PropCameraControlGet, sizeof(KSPROPERTY_CAMERACONTROL_S),
                     PropCameraControlSet, PropCameraControlSupport),
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_FOCUS,
                     PropCameraControlGet, sizeof(KSPROPERTY_CAMERACONTROL_S),
                     PropCameraControlSet, PropCameraControlSupport),
};

DEFINE_KSPROPERTY_TABLE(VideoProcAmpItems) {
    DADA_KSPROP_ITEM(KSPROPERTY_VIDEOPROCAMP_WHITEBALANCE,
                     PropVideoProcAmpGet, sizeof(KSPROPERTY_VIDEOPROCAMP_S),
                     PropVideoProcAmpSet, PropVideoProcAmpSupport),
};

DEFINE_KSPROPERTY_TABLE(FlashLegacyItems) {
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_FLASH_PROPERTY_ID,
                     PropFlashLegacyGet, sizeof(KSPROPERTY_CAMERACONTROL_FLASH_S),
                     PropFlashLegacySet, PropFlashLegacySupport),
};

DEFINE_KSPROPERTY_TABLE(VideoControlItems) {
    DADA_KSPROP_ITEM(KSPROPERTY_VIDEOCONTROL_CAPS,
                     PropVideoControlGet, sizeof(KSPROPERTY_VIDEOCONTROL_CAPS_S),
                     NULL, PropVideoControlSupport),
    DADA_KSPROP_ITEM(KSPROPERTY_VIDEOCONTROL_MODE,
                     PropVideoControlGet, sizeof(KSPROPERTY_VIDEOCONTROL_MODE_S),
                     PropVideoControlSet, PropVideoControlSupport),
};

DEFINE_KSPROPERTY_TABLE(ExtendedCameraItems) {
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_EXTENDED_PHOTOMODE,
                     PropExtGet, sizeof(KSCAMERA_EXTENDEDPROP_HEADER),
                     PropExtSet, PropExtSupport),
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_EXTENDED_MAXVIDFPS_PHOTORES,
                     PropExtGet, sizeof(KSCAMERA_EXTENDEDPROP_HEADER),
                     NULL, PropExtSupport),
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_EXTENDED_TORCHMODE,
                     PropExtGet, sizeof(KSCAMERA_EXTENDEDPROP_HEADER),
                     PropExtSet, PropExtSupport),
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_EXTENDED_FLASHMODE,
                     PropExtGet, sizeof(KSCAMERA_EXTENDEDPROP_HEADER),
                     PropExtSet, PropExtSupport),
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_EXTENDED_WHITEBALANCEMODE,
                     PropExtGet, sizeof(KSCAMERA_EXTENDEDPROP_HEADER),
                     PropExtSet, PropExtSupport),
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_EXTENDED_EXPOSUREMODE,
                     PropExtGet, sizeof(KSCAMERA_EXTENDEDPROP_HEADER),
                     PropExtSet, PropExtSupport),
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSMODE,
                     PropExtGet, sizeof(KSCAMERA_EXTENDEDPROP_HEADER),
                     PropExtSet, PropExtSupport),
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSSTATE,
                     PropExtGet, sizeof(KSCAMERA_EXTENDEDPROP_HEADER),
                     NULL, PropExtSupport),
};

DEFINE_KSPROPERTY_SET_TABLE(FilterPropertySets) {
    DEFINE_KSPROPERTY_SET(
        &PROPSETID_VIDCAP_CAMERACONTROL,
        SIZEOF_ARRAY(CameraControlItems),
        CameraControlItems,
        0, NULL),
    DEFINE_KSPROPERTY_SET(
        &PROPSETID_VIDCAP_VIDEOPROCAMP,
        SIZEOF_ARRAY(VideoProcAmpItems),
        VideoProcAmpItems,
        0, NULL),
    DEFINE_KSPROPERTY_SET(
        &PROPSETID_VIDCAP_CAMERACONTROL_FLASH,
        SIZEOF_ARRAY(FlashLegacyItems),
        FlashLegacyItems,
        0, NULL),
    DEFINE_KSPROPERTY_SET(
        &DadaPropSetVideoCtrl,
        SIZEOF_ARRAY(VideoControlItems),
        VideoControlItems,
        0, NULL),
    DEFINE_KSPROPERTY_SET(
        &KSPROPERTYSETID_ExtendedCameraControl,
        SIZEOF_ARRAY(ExtendedCameraItems),
        ExtendedCameraItems,
        0, NULL),
};

static const KSAUTOMATION_TABLE FilterAutomationTable = {
    .PropertySetsCount = SIZEOF_ARRAY(FilterPropertySets),
    .PropertyItemSize = sizeof(KSPROPERTY_ITEM),
    .PropertySets = FilterPropertySets,
    .MethodSetsCount = 0u,
    .MethodItemSize = 0u,
    .MethodSets = NULL,
    .EventSetsCount = 0u,
    .EventItemSize = 0u,
    .EventSets = NULL,
};

DEFINE_KSPROPERTY_TABLE(ExtendedCameraItemsDiag) {
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_EXTENDED_PHOTOMODE,
                     PropExtGet, sizeof(KSCAMERA_EXTENDEDPROP_HEADER),
                     PropExtSet, PropExtSupport),
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_EXTENDED_MAXVIDFPS_PHOTORES,
                     PropExtGet, sizeof(KSCAMERA_EXTENDEDPROP_HEADER),
                     NULL, PropExtSupport),
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_EXTENDED_TORCHMODE,
                     PropExtGet, sizeof(KSCAMERA_EXTENDEDPROP_HEADER),
                     PropExtSet, PropExtSupport),
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_EXTENDED_FLASHMODE,
                     PropExtGet, sizeof(KSCAMERA_EXTENDEDPROP_HEADER),
                     PropExtSet, PropExtSupport),
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_EXTENDED_WHITEBALANCEMODE,
                     PropExtGet, sizeof(KSCAMERA_EXTENDEDPROP_HEADER),
                     PropExtSet, PropExtSupport),
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_EXTENDED_EXPOSUREMODE,
                     PropExtGet, sizeof(KSCAMERA_EXTENDEDPROP_HEADER),
                     PropExtSet, PropExtSupport),
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSMODE,
                     PropExtGet, sizeof(KSCAMERA_EXTENDEDPROP_HEADER),
                     PropExtSet, PropExtSupport),
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_EXTENDED_FOCUSSTATE,
                     PropExtGet, sizeof(KSCAMERA_EXTENDEDPROP_HEADER),
                     NULL, PropExtSupport),
    DADA_KSPROP_ITEM(KSPROPERTY_CAMERACONTROL_EXTENDED_FACEAUTH_MODE,
                     PropExtGet, sizeof(DADA_EXT_VIDEOPROC),
                     PropExtSet, PropExtSupport),
};

DEFINE_KSPROPERTY_SET_TABLE(FilterPropertySetsDiag) {
    DEFINE_KSPROPERTY_SET(
        &PROPSETID_VIDCAP_CAMERACONTROL,
        SIZEOF_ARRAY(CameraControlItems),
        CameraControlItems,
        0, NULL),
    DEFINE_KSPROPERTY_SET(
        &PROPSETID_VIDCAP_VIDEOPROCAMP,
        SIZEOF_ARRAY(VideoProcAmpItems),
        VideoProcAmpItems,
        0, NULL),
    DEFINE_KSPROPERTY_SET(
        &PROPSETID_VIDCAP_CAMERACONTROL_FLASH,
        SIZEOF_ARRAY(FlashLegacyItems),
        FlashLegacyItems,
        0, NULL),
    DEFINE_KSPROPERTY_SET(
        &DadaPropSetVideoCtrl,
        SIZEOF_ARRAY(VideoControlItems),
        VideoControlItems,
        0, NULL),
    DEFINE_KSPROPERTY_SET(
        &KSPROPERTYSETID_ExtendedCameraControl,
        SIZEOF_ARRAY(ExtendedCameraItemsDiag),
        ExtendedCameraItemsDiag,
        0, NULL),
};

static const KSAUTOMATION_TABLE FilterAutomationTableDiag = {
    .PropertySetsCount = SIZEOF_ARRAY(FilterPropertySetsDiag),
    .PropertyItemSize = sizeof(KSPROPERTY_ITEM),
    .PropertySets = FilterPropertySetsDiag,
    .MethodSetsCount = 0u,
    .MethodItemSize = 0u,
    .MethodSets = NULL,
    .EventSetsCount = 0u,
    .EventItemSize = 0u,
    .EventSets = NULL,
};

/* ---- Pin Formats & Per-Lens Negotiation (NV12 up to 4K@60 & 50MP/32MP Still) ---- */

typedef struct _DADA_LENS_MODE_DIM {
    ULONG    LensId;
    BOOLEAN  IsStill;
    ULONG    Width;
    ULONG    Height;
    ULONG    FrameBytes;
    LONGLONG MinInterval;
    LONGLONG MaxInterval;
    LONGLONG DefaultInterval;
} DADA_LENS_MODE_DIM;

static const DADA_LENS_MODE_DIM gLensModes[] = {
    /* Lens 0: Wide (OVX9100) - match proven Windows Camera 4K60 Video + 50MP Still profile */
    { DADA_CAM_LENS_WIDE, FALSE, 1920u, 1080u, DADA_NV12_SIZE(1920u, 1080u), DADA_CAM_INTERVAL_60FPS, DADA_CAM_INTERVAL_MAX,   DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_WIDE, FALSE, 3840u, 2160u, DADA_NV12_SIZE(3840u, 2160u), DADA_CAM_INTERVAL_60FPS, DADA_CAM_INTERVAL_MAX,   DADA_CAM_INTERVAL_60FPS },
    { DADA_CAM_LENS_WIDE, FALSE, 4096u, 2560u, DADA_NV12_SIZE(4096u, 2560u), DADA_CAM_INTERVAL_60FPS, DADA_CAM_INTERVAL_MAX,   DADA_CAM_INTERVAL_60FPS },
    { DADA_CAM_LENS_WIDE, FALSE, 4096u, 3072u, DADA_NV12_SIZE(4096u, 3072u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX,   DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_WIDE, FALSE, 2560u, 1920u, DADA_NV12_SIZE(2560u, 1920u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX,   DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_WIDE, FALSE, 1280u,  720u, DADA_NV12_SIZE(1280u,  720u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX,   DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_WIDE, FALSE,  640u,  480u, DADA_NV12_SIZE( 640u,  480u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX,   DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_WIDE, TRUE,  8192u, 6144u, DADA_NV12_SIZE(8192u, 6144u), 660000LL,                DADA_CAM_INTERVAL_MAX,   DADA_CAM_INTERVAL_15FPS },
    { DADA_CAM_LENS_WIDE, TRUE,  4096u, 3072u, DADA_NV12_SIZE(4096u, 3072u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX,   DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_WIDE, TRUE,  3840u, 2160u, DADA_NV12_SIZE(3840u, 2160u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX,   DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_WIDE, TRUE,  2560u, 1920u, DADA_NV12_SIZE(2560u, 1920u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX,   DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_WIDE, TRUE,  1920u, 1080u, DADA_NV12_SIZE(1920u, 1080u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX,   DADA_CAM_INTERVAL_30FPS },

    /* Lens 1: Tele 3x (S5KJN5) */
    { DADA_CAM_LENS_TELE3X, FALSE, 1920u, 1080u, DADA_NV12_SIZE(1920u, 1080u), DADA_CAM_INTERVAL_60FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_TELE3X, FALSE, 3840u, 2160u, DADA_NV12_SIZE(3840u, 2160u), DADA_CAM_INTERVAL_60FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_60FPS },
    { DADA_CAM_LENS_TELE3X, FALSE, 4096u, 2560u, DADA_NV12_SIZE(4096u, 2560u), DADA_CAM_INTERVAL_60FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_60FPS },
    { DADA_CAM_LENS_TELE3X, FALSE, 4096u, 3072u, DADA_NV12_SIZE(4096u, 3072u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_TELE3X, FALSE, 2560u, 1920u, DADA_NV12_SIZE(2560u, 1920u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_TELE3X, FALSE, 1280u,  720u, DADA_NV12_SIZE(1280u,  720u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_TELE3X, FALSE,  640u,  480u, DADA_NV12_SIZE( 640u,  480u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_TELE3X, TRUE,  8192u, 6144u, DADA_NV12_SIZE(8192u, 6144u), 660000LL,                DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_15FPS },
    { DADA_CAM_LENS_TELE3X, TRUE,  4096u, 3072u, DADA_NV12_SIZE(4096u, 3072u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_TELE3X, TRUE,  3840u, 2160u, DADA_NV12_SIZE(3840u, 2160u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_TELE3X, TRUE,  2560u, 1920u, DADA_NV12_SIZE(2560u, 1920u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_TELE3X, TRUE,  1920u, 1080u, DADA_NV12_SIZE(1920u, 1080u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },

    /* Lens 2: Ultrawide (S5KJN1) - 3456x2160@60 native + IPE0 ICA 1.111x 3840x2160@60 */
    { DADA_CAM_LENS_ULTRA, FALSE, 1920u, 1080u, DADA_NV12_SIZE(1920u, 1080u), DADA_CAM_INTERVAL_60FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_ULTRA, FALSE, 3840u, 2160u, DADA_NV12_SIZE(3840u, 2160u), DADA_CAM_INTERVAL_60FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_60FPS },
    { DADA_CAM_LENS_ULTRA, FALSE, 3456u, 2160u, DADA_NV12_SIZE(3456u, 2160u), DADA_CAM_INTERVAL_60FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_60FPS },
    { DADA_CAM_LENS_ULTRA, FALSE, 4080u, 3072u, DADA_NV12_SIZE(4080u, 3072u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_ULTRA, FALSE, 2560u, 1920u, DADA_NV12_SIZE(2560u, 1920u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_ULTRA, FALSE, 1280u,  720u, DADA_NV12_SIZE(1280u,  720u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_ULTRA, FALSE,  640u,  480u, DADA_NV12_SIZE( 640u,  480u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_ULTRA, TRUE,  8160u, 6144u, DADA_NV12_SIZE(8160u, 6144u), 950000LL,                DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_10FPS },
    { DADA_CAM_LENS_ULTRA, TRUE,  4080u, 3072u, DADA_NV12_SIZE(4080u, 3072u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_ULTRA, TRUE,  3840u, 2160u, DADA_NV12_SIZE(3840u, 2160u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_ULTRA, TRUE,  2560u, 1920u, DADA_NV12_SIZE(2560u, 1920u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_ULTRA, TRUE,  1920u, 1080u, DADA_NV12_SIZE(1920u, 1080u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },

    /* Lens 3: Front (OV32B40) - 3264x1836@60 native + IPE0 ICA 1.176x 3840x2160@60 */
    { DADA_CAM_LENS_FRONT, FALSE, 1920u, 1080u, DADA_NV12_SIZE(1920u, 1080u), DADA_CAM_INTERVAL_60FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_FRONT, FALSE, 3840u, 2160u, DADA_NV12_SIZE(3840u, 2160u), DADA_CAM_INTERVAL_60FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_60FPS },
    { DADA_CAM_LENS_FRONT, FALSE, 3264u, 1836u, DADA_NV12_SIZE(3264u, 1836u), DADA_CAM_INTERVAL_60FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_60FPS },
    { DADA_CAM_LENS_FRONT, FALSE, 3264u, 2448u, DADA_NV12_SIZE(3264u, 2448u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_FRONT, FALSE, 2560u, 1920u, DADA_NV12_SIZE(2560u, 1920u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_FRONT, FALSE, 1280u,  720u, DADA_NV12_SIZE(1280u,  720u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_FRONT, FALSE,  640u,  480u, DADA_NV12_SIZE( 640u,  480u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_FRONT, TRUE,  6528u, 4896u, DADA_NV12_SIZE(6528u, 4896u), DADA_CAM_INTERVAL_15FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_15FPS },
    { DADA_CAM_LENS_FRONT, TRUE,  3840u, 2160u, DADA_NV12_SIZE(3840u, 2160u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_FRONT, TRUE,  3264u, 2448u, DADA_NV12_SIZE(3264u, 2448u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_FRONT, TRUE,  3264u, 1836u, DADA_NV12_SIZE(3264u, 1836u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_FRONT, TRUE,  2560u, 1920u, DADA_NV12_SIZE(2560u, 1920u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
    { DADA_CAM_LENS_FRONT, TRUE,  1920u, 1080u, DADA_NV12_SIZE(1920u, 1080u), DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS },
};

static const DADA_LENS_MODE_DIM *FindLensMode(_In_ ULONG lens_id,
                                              _In_ BOOLEAN is_still,
                                              _In_ ULONG w,
                                              _In_ ULONG h) {
    for (ULONG i = 0; i < RTL_NUMBER_OF(gLensModes); ++i) {
        if (gLensModes[i].LensId == lens_id &&
            gLensModes[i].IsStill == is_still &&
            gLensModes[i].Width == w &&
            gLensModes[i].Height == h) {
            return &gLensModes[i];
        }
    }
    return NULL;
}

static ULONG IntervalToFps(_In_ LONGLONG interval) {
    if (interval <= 0) return DADA_CAM_FPS_DEFAULT;
    ULONG fps = (ULONG)((10000000LL + (interval / 2LL)) / interval);
    return (fps > 0u) ? fps : 1u;
}

#define DADA_CLAMP_BITRATE_LONG(bytes, fps) \
    ((((ULONGLONG)(bytes) * 8ULL * (ULONGLONG)(fps)) > 0x7FFFFFFFULL) \
        ? (LONG)0x7FFFFFFFL \
        : (LONG)((ULONGLONG)(bytes) * 8ULL * (ULONGLONG)(fps)))

#define DADA_CLAMP_BITRATE_DWORD(bytes, fps) \
    ((((ULONGLONG)(bytes) * 8ULL * (ULONGLONG)(fps)) > 0xFFFFFFFFULL) \
        ? 0xFFFFFFFFUL \
        : (ULONG)((ULONGLONG)(bytes) * 8ULL * (ULONGLONG)(fps)))

#ifdef __clang__
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wmissing-braces"
#endif

#define DEFINE_DADA_VIDEO_RANGE(w, h, sflags, min_iv, max_iv, def_iv, min_fps, max_fps, def_fps) \
    { \
        { sizeof(KS_DATARANGE_VIDEO), 0, DADA_NV12_SIZE(w, h), 0, \
          DADA_GUID_INIT(STATIC_KSDATAFORMAT_TYPE_VIDEO), \
          DADA_GUID_INIT(STATIC_DADA_NV12_SUBTYPE), \
          DADA_GUID_INIT(STATIC_KSDATAFORMAT_SPECIFIER_VIDEOINFO) }, \
        TRUE, FALSE, (sflags), 0, \
        { DADA_GUID_INIT(STATIC_KSDATAFORMAT_TYPE_VIDEO), 0, \
          { (w), (h) }, { (w), (h) }, { (w), (h) }, 1, 1, 1, 1, \
          { (w), (h) }, { (w), (h) }, 1, 1, 0, 0, 0, 0, \
          (min_iv), (max_iv), \
          DADA_CLAMP_BITRATE_LONG(DADA_NV12_SIZE(w, h), (min_fps)), \
          DADA_CLAMP_BITRATE_LONG(DADA_NV12_SIZE(w, h), (max_fps)) }, \
        { { 0, 0, (w), (h) }, { 0, 0, (w), (h) }, \
          DADA_CLAMP_BITRATE_DWORD(DADA_NV12_SIZE(w, h), (def_fps)), 0, (def_iv), \
          { sizeof(KS_BITMAPINFOHEADER), (w), (h), 1, 12, DADA_NV12_FOURCC, DADA_NV12_SIZE(w, h), 0, 0, 0, 0 } } \
    }

#define DEFINE_DADA_VIDEO2_RANGE(w, h, ax, ay, sflags, min_iv, max_iv, def_iv, min_fps, max_fps, def_fps) \
    { \
        { sizeof(KS_DATARANGE_VIDEO2), 0, DADA_NV12_SIZE(w, h), 0, \
          DADA_GUID_INIT(STATIC_KSDATAFORMAT_TYPE_VIDEO), \
          DADA_GUID_INIT(STATIC_DADA_NV12_SUBTYPE), \
          DADA_GUID_INIT(STATIC_KSDATAFORMAT_SPECIFIER_VIDEOINFO2) }, \
        TRUE, FALSE, (sflags), 0, \
        { DADA_GUID_INIT(STATIC_KSDATAFORMAT_TYPE_VIDEO), 0, \
          { (w), (h) }, { (w), (h) }, { (w), (h) }, 1, 1, 1, 1, \
          { (w), (h) }, { (w), (h) }, 1, 1, 0, 0, 0, 0, \
          (min_iv), (max_iv), \
          DADA_CLAMP_BITRATE_LONG(DADA_NV12_SIZE(w, h), (min_fps)), \
          DADA_CLAMP_BITRATE_LONG(DADA_NV12_SIZE(w, h), (max_fps)) }, \
        { { 0, 0, (w), (h) }, { 0, 0, (w), (h) }, \
          DADA_CLAMP_BITRATE_DWORD(DADA_NV12_SIZE(w, h), (def_fps)), 0, (def_iv), \
          0, 0, (ax), (ay), 0, 0, \
          { sizeof(KS_BITMAPINFOHEADER), (w), (h), 1, 12, DADA_NV12_FOURCC, DADA_NV12_SIZE(w, h), 0, 0, 0, 0 } } \
    }

#define DEFINE_DADA_L8_VIDEO_RANGE(w, h, sflags, min_iv, max_iv, def_iv, min_fps, max_fps, def_fps) \
    { \
        { sizeof(KS_DATARANGE_VIDEO), 0, DADA_L8_SIZE(w, h), 0, \
          DADA_GUID_INIT(STATIC_KSDATAFORMAT_TYPE_VIDEO), \
          DADA_GUID_INIT(STATIC_DADA_L8_SUBTYPE), \
          DADA_GUID_INIT(STATIC_KSDATAFORMAT_SPECIFIER_VIDEOINFO) }, \
        TRUE, FALSE, (sflags), 0, \
        { DADA_GUID_INIT(STATIC_KSDATAFORMAT_TYPE_VIDEO), 0, \
          { (w), (h) }, { (w), (h) }, { (w), (h) }, 1, 1, 1, 1, \
          { (w), (h) }, { (w), (h) }, 1, 1, 0, 0, 0, 0, \
          (min_iv), (max_iv), \
          DADA_CLAMP_BITRATE_LONG(DADA_L8_SIZE(w, h), (min_fps)), \
          DADA_CLAMP_BITRATE_LONG(DADA_L8_SIZE(w, h), (max_fps)) }, \
        { { 0, 0, (w), (h) }, { 0, 0, (w), (h) }, \
          DADA_CLAMP_BITRATE_DWORD(DADA_L8_SIZE(w, h), (def_fps)), 0, (def_iv), \
          { sizeof(KS_BITMAPINFOHEADER), (w), (h), 1, 8, DADA_L8_FOURCC, DADA_L8_SIZE(w, h), 0, 0, 0, 0 } } \
    }

#define DEFINE_DADA_L8_VIDEO2_RANGE(w, h, ax, ay, sflags, min_iv, max_iv, def_iv, min_fps, max_fps, def_fps) \
    { \
        { sizeof(KS_DATARANGE_VIDEO2), 0, DADA_L8_SIZE(w, h), 0, \
          DADA_GUID_INIT(STATIC_KSDATAFORMAT_TYPE_VIDEO), \
          DADA_GUID_INIT(STATIC_DADA_L8_SUBTYPE), \
          DADA_GUID_INIT(STATIC_KSDATAFORMAT_SPECIFIER_VIDEOINFO2) }, \
        TRUE, FALSE, (sflags), 0, \
        { DADA_GUID_INIT(STATIC_KSDATAFORMAT_TYPE_VIDEO), 0, \
          { (w), (h) }, { (w), (h) }, { (w), (h) }, 1, 1, 1, 1, \
          { (w), (h) }, { (w), (h) }, 1, 1, 0, 0, 0, 0, \
          (min_iv), (max_iv), \
          DADA_CLAMP_BITRATE_LONG(DADA_L8_SIZE(w, h), (min_fps)), \
          DADA_CLAMP_BITRATE_LONG(DADA_L8_SIZE(w, h), (max_fps)) }, \
        { { 0, 0, (w), (h) }, { 0, 0, (w), (h) }, \
          DADA_CLAMP_BITRATE_DWORD(DADA_L8_SIZE(w, h), (def_fps)), 0, (def_iv), \
          0, 0, (ax), (ay), 0, 0, \
          { sizeof(KS_BITMAPINFOHEADER), (w), (h), 1, 8, DADA_L8_FOURCC, DADA_L8_SIZE(w, h), 0, 0, 0, 0 } } \
    }

/* Capture pin ranges */
static const KS_DATARANGE_VIDEO  RangeCap1080p30V1    = DEFINE_DADA_VIDEO_RANGE(1920, 1080, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeCap1080p30V2    = DEFINE_DADA_VIDEO2_RANGE(1920, 1080, 16, 9, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO  RangeCap1080p60V1    = DEFINE_DADA_VIDEO_RANGE(1920, 1080, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_60FPS, 333332LL, DADA_CAM_INTERVAL_60FPS, 30, 60, 60);
static const KS_DATARANGE_VIDEO2 RangeCap1080p60V2    = DEFINE_DADA_VIDEO2_RANGE(1920, 1080, 16, 9, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_60FPS, 333332LL, DADA_CAM_INTERVAL_60FPS, 30, 60, 60);

static const KS_DATARANGE_VIDEO  RangeCap4k30V1       = DEFINE_DADA_VIDEO_RANGE(3840, 2160, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeCap4k30V2       = DEFINE_DADA_VIDEO2_RANGE(3840, 2160, 16, 9, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO  RangeCap4k60V1       = DEFINE_DADA_VIDEO_RANGE(3840, 2160, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_60FPS, 333332LL, DADA_CAM_INTERVAL_60FPS, 30, 60, 60);
static const KS_DATARANGE_VIDEO2 RangeCap4k60V2       = DEFINE_DADA_VIDEO2_RANGE(3840, 2160, 16, 9, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_60FPS, 333332LL, DADA_CAM_INTERVAL_60FPS, 30, 60, 60);

static const KS_DATARANGE_VIDEO  RangeCap4096x2560_60V1 = DEFINE_DADA_VIDEO_RANGE(4096, 2560, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_60FPS, 333332LL, DADA_CAM_INTERVAL_60FPS, 30, 60, 60);
static const KS_DATARANGE_VIDEO2 RangeCap4096x2560_60V2 = DEFINE_DADA_VIDEO2_RANGE(4096, 2560, 16, 10, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_60FPS, 333332LL, DADA_CAM_INTERVAL_60FPS, 30, 60, 60);
static const KS_DATARANGE_VIDEO  RangeCap4096x2560_30V1 = DEFINE_DADA_VIDEO_RANGE(4096, 2560, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeCap4096x2560_30V2 = DEFINE_DADA_VIDEO2_RANGE(4096, 2560, 16, 10, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);

static const KS_DATARANGE_VIDEO  RangeCap4096x3072_30V1 = DEFINE_DADA_VIDEO_RANGE(4096, 3072, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeCap4096x3072_30V2 = DEFINE_DADA_VIDEO2_RANGE(4096, 3072, 4, 3, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);

static const KS_DATARANGE_VIDEO  RangeCap3456x2160_60V1 = DEFINE_DADA_VIDEO_RANGE(3456, 2160, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_60FPS, 333332LL, DADA_CAM_INTERVAL_60FPS, 30, 60, 60);
static const KS_DATARANGE_VIDEO2 RangeCap3456x2160_60V2 = DEFINE_DADA_VIDEO2_RANGE(3456, 2160, 16, 10, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_60FPS, 333332LL, DADA_CAM_INTERVAL_60FPS, 30, 60, 60);
static const KS_DATARANGE_VIDEO  RangeCap3456x2160_30V1 = DEFINE_DADA_VIDEO_RANGE(3456, 2160, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeCap3456x2160_30V2 = DEFINE_DADA_VIDEO2_RANGE(3456, 2160, 16, 10, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO  RangeCap4080x3072_30V1 = DEFINE_DADA_VIDEO_RANGE(4080, 3072, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeCap4080x3072_30V2 = DEFINE_DADA_VIDEO2_RANGE(4080, 3072, 4, 3, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);

static const KS_DATARANGE_VIDEO  RangeCap3264x1836_60V1 = DEFINE_DADA_VIDEO_RANGE(3264, 1836, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_60FPS, 333332LL, DADA_CAM_INTERVAL_60FPS, 30, 60, 60);
static const KS_DATARANGE_VIDEO2 RangeCap3264x1836_60V2 = DEFINE_DADA_VIDEO2_RANGE(3264, 1836, 16, 9, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_60FPS, 333332LL, DADA_CAM_INTERVAL_60FPS, 30, 60, 60);
static const KS_DATARANGE_VIDEO  RangeCap3264x1836_30V1 = DEFINE_DADA_VIDEO_RANGE(3264, 1836, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeCap3264x1836_30V2 = DEFINE_DADA_VIDEO2_RANGE(3264, 1836, 16, 9, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO  RangeCap3264x2448_30V1 = DEFINE_DADA_VIDEO_RANGE(3264, 2448, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeCap3264x2448_30V2 = DEFINE_DADA_VIDEO2_RANGE(3264, 2448, 4, 3, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);

static const KS_DATARANGE_VIDEO  RangeCap2560x1920_30V1 = DEFINE_DADA_VIDEO_RANGE(2560, 1920, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeCap2560x1920_30V2 = DEFINE_DADA_VIDEO2_RANGE(2560, 1920, 4, 3, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO  RangeCap720p30V1       = DEFINE_DADA_VIDEO_RANGE(1280, 720, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeCap720p30V2       = DEFINE_DADA_VIDEO2_RANGE(1280, 720, 16, 9, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO  RangeCap480p30V1       = DEFINE_DADA_VIDEO_RANGE(640, 480, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeCap480p30V2       = DEFINE_DADA_VIDEO2_RANGE(640, 480, 4, 3, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);

/* Diagnostic-only Front L8 ranges (exposed ONLY when EnableDiagnosticSensorCamera == 1) */
static const KS_DATARANGE_VIDEO  RangeDiagL8_480p30V1  = DEFINE_DADA_L8_VIDEO_RANGE(640, 480, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeDiagL8_480p30V2  = DEFINE_DADA_L8_VIDEO2_RANGE(640, 480, 4, 3, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO  RangeDiagL8_720p30V1  = DEFINE_DADA_L8_VIDEO_RANGE(1280, 720, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeDiagL8_720p30V2  = DEFINE_DADA_L8_VIDEO2_RANGE(1280, 720, 16, 9, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO  RangeDiagL8_1080p30V1 = DEFINE_DADA_L8_VIDEO_RANGE(1920, 1080, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeDiagL8_1080p30V2 = DEFINE_DADA_L8_VIDEO2_RANGE(1920, 1080, 16, 9, KS_VIDEOSTREAM_CAPTURE, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);

/* Still pin ranges */
static const KS_DATARANGE_VIDEO  RangeStill8192x6144_15V1 = DEFINE_DADA_VIDEO_RANGE(8192, 6144, KS_VIDEOSTREAM_STILL, 660000LL, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_15FPS, 10, 15, 15);
static const KS_DATARANGE_VIDEO2 RangeStill8192x6144_15V2 = DEFINE_DADA_VIDEO2_RANGE(8192, 6144, 4, 3, KS_VIDEOSTREAM_STILL, 660000LL, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_15FPS, 10, 15, 15);
static const KS_DATARANGE_VIDEO  RangeStill8160x6144_10V1 = DEFINE_DADA_VIDEO_RANGE(8160, 6144, KS_VIDEOSTREAM_STILL, 950000LL, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_10FPS, 10, 10, 10);
static const KS_DATARANGE_VIDEO2 RangeStill8160x6144_10V2 = DEFINE_DADA_VIDEO2_RANGE(8160, 6144, 4, 3, KS_VIDEOSTREAM_STILL, 950000LL, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_10FPS, 10, 10, 10);
static const KS_DATARANGE_VIDEO  RangeStill6528x4896_15V1 = DEFINE_DADA_VIDEO_RANGE(6528, 4896, KS_VIDEOSTREAM_STILL, DADA_CAM_INTERVAL_15FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_15FPS, 10, 15, 15);
static const KS_DATARANGE_VIDEO2 RangeStill6528x4896_15V2 = DEFINE_DADA_VIDEO2_RANGE(6528, 4896, 4, 3, KS_VIDEOSTREAM_STILL, DADA_CAM_INTERVAL_15FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_15FPS, 10, 15, 15);

static const KS_DATARANGE_VIDEO  RangeStill4096x3072_30V1 = DEFINE_DADA_VIDEO_RANGE(4096, 3072, KS_VIDEOSTREAM_STILL, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeStill4096x3072_30V2 = DEFINE_DADA_VIDEO2_RANGE(4096, 3072, 4, 3, KS_VIDEOSTREAM_STILL, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO  RangeStill4080x3072_30V1 = DEFINE_DADA_VIDEO_RANGE(4080, 3072, KS_VIDEOSTREAM_STILL, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeStill4080x3072_30V2 = DEFINE_DADA_VIDEO2_RANGE(4080, 3072, 4, 3, KS_VIDEOSTREAM_STILL, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO  RangeStill3840x2160_30V1 = DEFINE_DADA_VIDEO_RANGE(3840, 2160, KS_VIDEOSTREAM_STILL, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeStill3840x2160_30V2 = DEFINE_DADA_VIDEO2_RANGE(3840, 2160, 16, 9, KS_VIDEOSTREAM_STILL, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO  RangeStill3264x2448_30V1 = DEFINE_DADA_VIDEO_RANGE(3264, 2448, KS_VIDEOSTREAM_STILL, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeStill3264x2448_30V2 = DEFINE_DADA_VIDEO2_RANGE(3264, 2448, 4, 3, KS_VIDEOSTREAM_STILL, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO  RangeStill3264x1836_30V1 = DEFINE_DADA_VIDEO_RANGE(3264, 1836, KS_VIDEOSTREAM_STILL, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeStill3264x1836_30V2 = DEFINE_DADA_VIDEO2_RANGE(3264, 1836, 16, 9, KS_VIDEOSTREAM_STILL, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO  RangeStill2560x1920_30V1 = DEFINE_DADA_VIDEO_RANGE(2560, 1920, KS_VIDEOSTREAM_STILL, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeStill2560x1920_30V2 = DEFINE_DADA_VIDEO2_RANGE(2560, 1920, 4, 3, KS_VIDEOSTREAM_STILL, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO  RangeStill1920x1080_30V1 = DEFINE_DADA_VIDEO_RANGE(1920, 1080, KS_VIDEOSTREAM_STILL, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);
static const KS_DATARANGE_VIDEO2 RangeStill1920x1080_30V2 = DEFINE_DADA_VIDEO2_RANGE(1920, 1080, 16, 9, KS_VIDEOSTREAM_STILL, DADA_CAM_INTERVAL_30FPS, DADA_CAM_INTERVAL_MAX, DADA_CAM_INTERVAL_30FPS, 10, 30, 30);

/* Per-lens Capture PinRanges */
static const PKSDATARANGE PinCaptureRangesWide[] = {
    (PKSDATARANGE)&RangeCap1080p30V2.DataRange,
    (PKSDATARANGE)&RangeCap1080p30V1.DataRange,
    (PKSDATARANGE)&RangeCap1080p60V2.DataRange,
    (PKSDATARANGE)&RangeCap1080p60V1.DataRange,
    (PKSDATARANGE)&RangeCap4k60V2.DataRange,
    (PKSDATARANGE)&RangeCap4k60V1.DataRange,
    (PKSDATARANGE)&RangeCap4k30V2.DataRange,
    (PKSDATARANGE)&RangeCap4k30V1.DataRange,
    (PKSDATARANGE)&RangeCap4096x2560_60V2.DataRange,
    (PKSDATARANGE)&RangeCap4096x2560_60V1.DataRange,
    (PKSDATARANGE)&RangeCap4096x2560_30V2.DataRange,
    (PKSDATARANGE)&RangeCap4096x2560_30V1.DataRange,
    (PKSDATARANGE)&RangeCap4096x3072_30V2.DataRange,
    (PKSDATARANGE)&RangeCap4096x3072_30V1.DataRange,
    (PKSDATARANGE)&RangeCap2560x1920_30V2.DataRange,
    (PKSDATARANGE)&RangeCap2560x1920_30V1.DataRange,
    (PKSDATARANGE)&RangeCap720p30V2.DataRange,
    (PKSDATARANGE)&RangeCap720p30V1.DataRange,
    (PKSDATARANGE)&RangeCap480p30V2.DataRange,
    (PKSDATARANGE)&RangeCap480p30V1.DataRange,
};

static const PKSDATARANGE PinCaptureRangesTele3x[] = {
    (PKSDATARANGE)&RangeCap1080p30V2.DataRange,
    (PKSDATARANGE)&RangeCap1080p30V1.DataRange,
    (PKSDATARANGE)&RangeCap1080p60V2.DataRange,
    (PKSDATARANGE)&RangeCap1080p60V1.DataRange,
    (PKSDATARANGE)&RangeCap4k60V2.DataRange,
    (PKSDATARANGE)&RangeCap4k60V1.DataRange,
    (PKSDATARANGE)&RangeCap4k30V2.DataRange,
    (PKSDATARANGE)&RangeCap4k30V1.DataRange,
    (PKSDATARANGE)&RangeCap4096x2560_60V2.DataRange,
    (PKSDATARANGE)&RangeCap4096x2560_60V1.DataRange,
    (PKSDATARANGE)&RangeCap4096x2560_30V2.DataRange,
    (PKSDATARANGE)&RangeCap4096x2560_30V1.DataRange,
    (PKSDATARANGE)&RangeCap4096x3072_30V2.DataRange,
    (PKSDATARANGE)&RangeCap4096x3072_30V1.DataRange,
    (PKSDATARANGE)&RangeCap2560x1920_30V2.DataRange,
    (PKSDATARANGE)&RangeCap2560x1920_30V1.DataRange,
    (PKSDATARANGE)&RangeCap720p30V2.DataRange,
    (PKSDATARANGE)&RangeCap720p30V1.DataRange,
    (PKSDATARANGE)&RangeCap480p30V2.DataRange,
    (PKSDATARANGE)&RangeCap480p30V1.DataRange,
};

static const PKSDATARANGE PinCaptureRangesUltra[] = {
    (PKSDATARANGE)&RangeCap1080p30V2.DataRange,
    (PKSDATARANGE)&RangeCap1080p30V1.DataRange,
    (PKSDATARANGE)&RangeCap1080p60V2.DataRange,
    (PKSDATARANGE)&RangeCap1080p60V1.DataRange,
    (PKSDATARANGE)&RangeCap4k60V2.DataRange,
    (PKSDATARANGE)&RangeCap4k60V1.DataRange,
    (PKSDATARANGE)&RangeCap4k30V2.DataRange,
    (PKSDATARANGE)&RangeCap4k30V1.DataRange,
    (PKSDATARANGE)&RangeCap3456x2160_60V2.DataRange,
    (PKSDATARANGE)&RangeCap3456x2160_60V1.DataRange,
    (PKSDATARANGE)&RangeCap3456x2160_30V2.DataRange,
    (PKSDATARANGE)&RangeCap3456x2160_30V1.DataRange,
    (PKSDATARANGE)&RangeCap4080x3072_30V2.DataRange,
    (PKSDATARANGE)&RangeCap4080x3072_30V1.DataRange,
    (PKSDATARANGE)&RangeCap2560x1920_30V2.DataRange,
    (PKSDATARANGE)&RangeCap2560x1920_30V1.DataRange,
    (PKSDATARANGE)&RangeCap720p30V2.DataRange,
    (PKSDATARANGE)&RangeCap720p30V1.DataRange,
    (PKSDATARANGE)&RangeCap480p30V2.DataRange,
    (PKSDATARANGE)&RangeCap480p30V1.DataRange,
};

static const PKSDATARANGE PinCaptureRangesFront[] = {
    (PKSDATARANGE)&RangeCap1080p30V2.DataRange,
    (PKSDATARANGE)&RangeCap1080p30V1.DataRange,
    (PKSDATARANGE)&RangeCap1080p60V2.DataRange,
    (PKSDATARANGE)&RangeCap1080p60V1.DataRange,
    (PKSDATARANGE)&RangeCap4k60V2.DataRange,
    (PKSDATARANGE)&RangeCap4k60V1.DataRange,
    (PKSDATARANGE)&RangeCap4k30V2.DataRange,
    (PKSDATARANGE)&RangeCap4k30V1.DataRange,
    (PKSDATARANGE)&RangeCap3264x1836_60V2.DataRange,
    (PKSDATARANGE)&RangeCap3264x1836_60V1.DataRange,
    (PKSDATARANGE)&RangeCap3264x1836_30V2.DataRange,
    (PKSDATARANGE)&RangeCap3264x1836_30V1.DataRange,
    (PKSDATARANGE)&RangeCap3264x2448_30V2.DataRange,
    (PKSDATARANGE)&RangeCap3264x2448_30V1.DataRange,
    (PKSDATARANGE)&RangeCap2560x1920_30V2.DataRange,
    (PKSDATARANGE)&RangeCap2560x1920_30V1.DataRange,
    (PKSDATARANGE)&RangeCap720p30V2.DataRange,
    (PKSDATARANGE)&RangeCap720p30V1.DataRange,
    (PKSDATARANGE)&RangeCap480p30V2.DataRange,
    (PKSDATARANGE)&RangeCap480p30V1.DataRange,
};

static const PKSDATARANGE PinCaptureRangesFrontDiag[] = {
    (PKSDATARANGE)&RangeCap1080p30V2.DataRange,
    (PKSDATARANGE)&RangeCap1080p30V1.DataRange,
    (PKSDATARANGE)&RangeCap1080p60V2.DataRange,
    (PKSDATARANGE)&RangeCap1080p60V1.DataRange,
    (PKSDATARANGE)&RangeCap4k60V2.DataRange,
    (PKSDATARANGE)&RangeCap4k60V1.DataRange,
    (PKSDATARANGE)&RangeCap4k30V2.DataRange,
    (PKSDATARANGE)&RangeCap4k30V1.DataRange,
    (PKSDATARANGE)&RangeCap3264x1836_60V2.DataRange,
    (PKSDATARANGE)&RangeCap3264x1836_60V1.DataRange,
    (PKSDATARANGE)&RangeCap3264x1836_30V2.DataRange,
    (PKSDATARANGE)&RangeCap3264x1836_30V1.DataRange,
    (PKSDATARANGE)&RangeCap3264x2448_30V2.DataRange,
    (PKSDATARANGE)&RangeCap3264x2448_30V1.DataRange,
    (PKSDATARANGE)&RangeCap2560x1920_30V2.DataRange,
    (PKSDATARANGE)&RangeCap2560x1920_30V1.DataRange,
    (PKSDATARANGE)&RangeCap720p30V2.DataRange,
    (PKSDATARANGE)&RangeCap720p30V1.DataRange,
    (PKSDATARANGE)&RangeCap480p30V2.DataRange,
    (PKSDATARANGE)&RangeCap480p30V1.DataRange,
    (PKSDATARANGE)&RangeDiagL8_480p30V2.DataRange,
    (PKSDATARANGE)&RangeDiagL8_480p30V1.DataRange,
    (PKSDATARANGE)&RangeDiagL8_720p30V2.DataRange,
    (PKSDATARANGE)&RangeDiagL8_720p30V1.DataRange,
    (PKSDATARANGE)&RangeDiagL8_1080p30V2.DataRange,
    (PKSDATARANGE)&RangeDiagL8_1080p30V1.DataRange,
};

/* Per-lens Still PinRanges */
static const PKSDATARANGE PinStillRangesWide[] = {
    (PKSDATARANGE)&RangeStill8192x6144_15V2.DataRange,
    (PKSDATARANGE)&RangeStill8192x6144_15V1.DataRange,
    (PKSDATARANGE)&RangeStill4096x3072_30V2.DataRange,
    (PKSDATARANGE)&RangeStill4096x3072_30V1.DataRange,
    (PKSDATARANGE)&RangeStill3840x2160_30V2.DataRange,
    (PKSDATARANGE)&RangeStill3840x2160_30V1.DataRange,
    (PKSDATARANGE)&RangeStill2560x1920_30V2.DataRange,
    (PKSDATARANGE)&RangeStill2560x1920_30V1.DataRange,
    (PKSDATARANGE)&RangeStill1920x1080_30V2.DataRange,
    (PKSDATARANGE)&RangeStill1920x1080_30V1.DataRange,
};

static const PKSDATARANGE PinStillRangesTele3x[] = {
    (PKSDATARANGE)&RangeStill8192x6144_15V2.DataRange,
    (PKSDATARANGE)&RangeStill8192x6144_15V1.DataRange,
    (PKSDATARANGE)&RangeStill4096x3072_30V2.DataRange,
    (PKSDATARANGE)&RangeStill4096x3072_30V1.DataRange,
    (PKSDATARANGE)&RangeStill3840x2160_30V2.DataRange,
    (PKSDATARANGE)&RangeStill3840x2160_30V1.DataRange,
    (PKSDATARANGE)&RangeStill2560x1920_30V2.DataRange,
    (PKSDATARANGE)&RangeStill2560x1920_30V1.DataRange,
    (PKSDATARANGE)&RangeStill1920x1080_30V2.DataRange,
    (PKSDATARANGE)&RangeStill1920x1080_30V1.DataRange,
};

static const PKSDATARANGE PinStillRangesUltra[] = {
    (PKSDATARANGE)&RangeStill8160x6144_10V2.DataRange,
    (PKSDATARANGE)&RangeStill8160x6144_10V1.DataRange,
    (PKSDATARANGE)&RangeStill4080x3072_30V2.DataRange,
    (PKSDATARANGE)&RangeStill4080x3072_30V1.DataRange,
    (PKSDATARANGE)&RangeStill3840x2160_30V2.DataRange,
    (PKSDATARANGE)&RangeStill3840x2160_30V1.DataRange,
    (PKSDATARANGE)&RangeStill2560x1920_30V2.DataRange,
    (PKSDATARANGE)&RangeStill2560x1920_30V1.DataRange,
    (PKSDATARANGE)&RangeStill1920x1080_30V2.DataRange,
    (PKSDATARANGE)&RangeStill1920x1080_30V1.DataRange,
};

static const PKSDATARANGE PinStillRangesFront[] = {
    (PKSDATARANGE)&RangeStill6528x4896_15V2.DataRange,
    (PKSDATARANGE)&RangeStill6528x4896_15V1.DataRange,
    (PKSDATARANGE)&RangeStill3840x2160_30V2.DataRange,
    (PKSDATARANGE)&RangeStill3840x2160_30V1.DataRange,
    (PKSDATARANGE)&RangeStill3264x2448_30V2.DataRange,
    (PKSDATARANGE)&RangeStill3264x2448_30V1.DataRange,
    (PKSDATARANGE)&RangeStill3264x1836_30V2.DataRange,
    (PKSDATARANGE)&RangeStill3264x1836_30V1.DataRange,
    (PKSDATARANGE)&RangeStill2560x1920_30V2.DataRange,
    (PKSDATARANGE)&RangeStill2560x1920_30V1.DataRange,
    (PKSDATARANGE)&RangeStill1920x1080_30V2.DataRange,
    (PKSDATARANGE)&RangeStill1920x1080_30V1.DataRange,
};

#ifdef __clang__
#pragma clang diagnostic pop
#endif

static BOOLEAN ParseVideoDataFormatForLens(_In_ ULONG lens_id,
                                           _In_ BOOLEAN is_still,
                                           _In_ BOOLEAN allow_l8,
                                           _In_opt_ const KSDATAFORMAT *fmt,
                                           _Out_ ULONG *out_w,
                                           _Out_ ULONG *out_h,
                                           _Out_ ULONG *out_bytes,
                                           _Out_ LONGLONG *out_interval,
                                           _Out_ BOOLEAN *out_is_l8) {
    if (!fmt || !IsEqualGUID(&fmt->MajorFormat, &KSDATAFORMAT_TYPE_VIDEO)) {
        return FALSE;
    }

    const BOOLEAN is_nv12 = IsEqualGUID(&fmt->SubFormat, &DadaNv12Guid) ? TRUE : FALSE;
    const BOOLEAN is_l8 = (allow_l8 && !is_still && IsEqualGUID(&fmt->SubFormat, &DadaL8Guid)) ? TRUE : FALSE;
    if (!is_nv12 && !is_l8) {
        return FALSE;
    }

    const KS_BITMAPINFOHEADER *bmi = NULL;
    LONGLONG interval = 0;

    if (IsEqualGUID(&fmt->Specifier, &KSDATAFORMAT_SPECIFIER_VIDEOINFO2)) {
        if (fmt->FormatSize < sizeof(KS_DATAFORMAT_VIDEOINFOHEADER2)) return FALSE;
        const KS_DATAFORMAT_VIDEOINFOHEADER2 *v2 = (const KS_DATAFORMAT_VIDEOINFOHEADER2 *)fmt;
        bmi = &v2->VideoInfoHeader2.bmiHeader;
        interval = v2->VideoInfoHeader2.AvgTimePerFrame;
    } else if (IsEqualGUID(&fmt->Specifier, &KSDATAFORMAT_SPECIFIER_VIDEOINFO)) {
        if (fmt->FormatSize < sizeof(KS_DATAFORMAT_VIDEOINFOHEADER)) return FALSE;
        const KS_DATAFORMAT_VIDEOINFOHEADER *v1 = (const KS_DATAFORMAT_VIDEOINFOHEADER *)fmt;
        bmi = &v1->VideoInfoHeader.bmiHeader;
        interval = v1->VideoInfoHeader.AvgTimePerFrame;
    } else {
        return FALSE;
    }

    if (bmi->biWidth <= 0 || bmi->biHeight == 0 || bmi->biPlanes != 1) {
        return FALSE;
    }
    if (is_l8) {
        if ((bmi->biCompression != DADA_L8_FOURCC && bmi->biCompression != 0u) ||
            bmi->biBitCount != 8) {
            return FALSE;
        }
    } else {
        if (bmi->biCompression != DADA_NV12_FOURCC || bmi->biBitCount != 12) {
            return FALSE;
        }
    }

    ULONG w = (ULONG)bmi->biWidth;
    ULONG h = AbsLongToUlong(bmi->biHeight);
    const DADA_LENS_MODE_DIM *mode = FindLensMode(lens_id, is_still, w, h);
    if (!mode) return FALSE;

    if (interval == 0) interval = mode->DefaultInterval;
    if (interval < mode->MinInterval || interval > mode->MaxInterval) return FALSE;

    ULONG bytes = is_l8 ? DADA_L8_SIZE(w, h) : mode->FrameBytes;
    if (bmi->biSizeImage != 0 && bmi->biSizeImage < bytes) return FALSE;

    *out_w = w;
    *out_h = h;
    *out_bytes = bytes;
    *out_interval = interval;
    *out_is_l8 = is_l8;
    return TRUE;
}

static NTSTATUS PinIntersect(_In_ PVOID context,
                             _In_ PIRP irp,
                             _In_ PKSP_PIN pin,
                             _In_ PKSDATARANGE requested,
                             _In_ PKSDATARANGE supported,
                             _In_ ULONG size,
                             _Out_ PVOID data,
                             _Out_ PULONG data_size) {
    UNREFERENCED_PARAMETER(context);

    if (!requested || !supported || !data_size) return STATUS_INVALID_PARAMETER;
    if (!IsEqualGUID(&requested->MajorFormat, &KSDATAFORMAT_TYPE_VIDEO)) {
        return STATUS_NO_MATCH;
    }

    PKSFILTER filter = irp ? KsGetFilterFromIrp(irp) : NULL;
    ULONG lens_id = filter ? LensIdFromFilter(filter) : DADA_CAM_LENS_WIDE;
    BOOLEAN is_still = (pin && pin->PinId == DADA_CAM_PIN_STILL) ? TRUE : FALSE;
    DADA_AVSTREAM_FILTER *flt = (filter && filter->Context) ? (DADA_AVSTREAM_FILTER *)filter->Context : NULL;
    PKSDEVICE ks_dev = filter ? KsFilterGetDevice(filter) : NULL;
    DADA_AVSTREAM_DEVICE *dev = (flt && flt->DevCtx) ? flt->DevCtx :
        ((ks_dev && ks_dev->Context) ? (DADA_AVSTREAM_DEVICE *)ks_dev->Context : NULL);
    const BOOLEAN allow_l8 = (dev && dev->DiagnosticSensorCameraEnabled &&
                              lens_id == DADA_CAM_LENS_FRONT && !is_still) ? TRUE : FALSE;

    const BOOLEAN sup_nv12 = IsEqualGUID(&supported->SubFormat, &DadaNv12Guid) ? TRUE : FALSE;
    const BOOLEAN sup_l8   = IsEqualGUID(&supported->SubFormat, &DadaL8Guid) ? TRUE : FALSE;
    if (!sup_nv12 && (!sup_l8 || !allow_l8)) {
        return STATUS_NO_MATCH;
    }
    if (!IsEqualGUID(&requested->SubFormat, &supported->SubFormat)) {
        return STATUS_NO_MATCH;
    }

    if (IsEqualGUID(&supported->Specifier, &KSDATAFORMAT_SPECIFIER_VIDEOINFO2)) {
        if (!IsEqualGUID(&requested->Specifier, &KSDATAFORMAT_SPECIFIER_VIDEOINFO2)) {
            return STATUS_NO_MATCH;
        }
        const KS_DATARANGE_VIDEO2 *sup2 = (const KS_DATARANGE_VIDEO2 *)supported;
        ULONG sup_w = (ULONG)sup2->VideoInfoHeader.bmiHeader.biWidth;
        ULONG sup_h = AbsLongToUlong(sup2->VideoInfoHeader.bmiHeader.biHeight);
        const DADA_LENS_MODE_DIM *mode = filter ? FindLensMode(lens_id, is_still, sup_w, sup_h) : NULL;
        if (filter && !mode) return STATUS_NO_MATCH;

        LONGLONG out_iv = sup2->VideoInfoHeader.AvgTimePerFrame;
        if (requested->FormatSize >= sizeof(KS_DATARANGE_VIDEO2)) {
            const KS_DATARANGE_VIDEO2 *req2 = (const KS_DATARANGE_VIDEO2 *)requested;
            ULONG abs_h = AbsLongToUlong(req2->VideoInfoHeader.bmiHeader.biHeight);
            if (req2->VideoInfoHeader.bmiHeader.biWidth != sup2->VideoInfoHeader.bmiHeader.biWidth ||
                abs_h != sup_h) {
                return STATUS_NO_MATCH;
            }
            const ULONG expected_fcc = sup_l8 ? DADA_L8_FOURCC : DADA_NV12_FOURCC;
            if (req2->VideoInfoHeader.bmiHeader.biCompression != 0 &&
                req2->VideoInfoHeader.bmiHeader.biCompression != expected_fcc) {
                return STATUS_NO_MATCH;
            }
            if (req2->VideoInfoHeader.AvgTimePerFrame != 0) {
                if (req2->VideoInfoHeader.AvgTimePerFrame < sup2->ConfigCaps.MinFrameInterval ||
                    req2->VideoInfoHeader.AvgTimePerFrame > sup2->ConfigCaps.MaxFrameInterval) {
                    return STATUS_NO_MATCH;
                }
                if (mode && (req2->VideoInfoHeader.AvgTimePerFrame < mode->MinInterval ||
                             req2->VideoInfoHeader.AvgTimePerFrame > mode->MaxInterval)) {
                    return STATUS_NO_MATCH;
                }
                out_iv = req2->VideoInfoHeader.AvgTimePerFrame;
            }
        }
        *data_size = sizeof(KS_DATAFORMAT_VIDEOINFOHEADER2);
        if (size == 0) return STATUS_BUFFER_OVERFLOW;
        if (size < *data_size) return STATUS_BUFFER_TOO_SMALL;
        PKS_DATAFORMAT_VIDEOINFOHEADER2 out2 = (PKS_DATAFORMAT_VIDEOINFOHEADER2)data;
        out2->DataFormat = sup2->DataRange;
        out2->DataFormat.FormatSize = *data_size;
        out2->VideoInfoHeader2 = sup2->VideoInfoHeader;
        out2->VideoInfoHeader2.AvgTimePerFrame = out_iv;
        out2->VideoInfoHeader2.dwBitRate = DADA_CLAMP_BITRATE_DWORD(sup2->DataRange.SampleSize, IntervalToFps(out_iv));
        return STATUS_SUCCESS;
    }

    if (IsEqualGUID(&supported->Specifier, &KSDATAFORMAT_SPECIFIER_VIDEOINFO)) {
        if (!IsEqualGUID(&requested->Specifier, &KSDATAFORMAT_SPECIFIER_VIDEOINFO)) {
            return STATUS_NO_MATCH;
        }
        const KS_DATARANGE_VIDEO *sup1 = (const KS_DATARANGE_VIDEO *)supported;
        ULONG sup_w = (ULONG)sup1->VideoInfoHeader.bmiHeader.biWidth;
        ULONG sup_h = AbsLongToUlong(sup1->VideoInfoHeader.bmiHeader.biHeight);
        const DADA_LENS_MODE_DIM *mode = filter ? FindLensMode(lens_id, is_still, sup_w, sup_h) : NULL;
        if (filter && !mode) return STATUS_NO_MATCH;

        LONGLONG out_iv = sup1->VideoInfoHeader.AvgTimePerFrame;
        if (requested->FormatSize >= sizeof(KS_DATARANGE_VIDEO)) {
            const KS_DATARANGE_VIDEO *req1 = (const KS_DATARANGE_VIDEO *)requested;
            ULONG abs_h = AbsLongToUlong(req1->VideoInfoHeader.bmiHeader.biHeight);
            if (req1->VideoInfoHeader.bmiHeader.biWidth != sup1->VideoInfoHeader.bmiHeader.biWidth ||
                abs_h != sup_h) {
                return STATUS_NO_MATCH;
            }
            const ULONG expected_fcc = sup_l8 ? DADA_L8_FOURCC : DADA_NV12_FOURCC;
            if (req1->VideoInfoHeader.bmiHeader.biCompression != 0 &&
                req1->VideoInfoHeader.bmiHeader.biCompression != expected_fcc) {
                return STATUS_NO_MATCH;
            }
            if (req1->VideoInfoHeader.AvgTimePerFrame != 0) {
                if (req1->VideoInfoHeader.AvgTimePerFrame < sup1->ConfigCaps.MinFrameInterval ||
                    req1->VideoInfoHeader.AvgTimePerFrame > sup1->ConfigCaps.MaxFrameInterval) {
                    return STATUS_NO_MATCH;
                }
                if (mode && (req1->VideoInfoHeader.AvgTimePerFrame < mode->MinInterval ||
                             req1->VideoInfoHeader.AvgTimePerFrame > mode->MaxInterval)) {
                    return STATUS_NO_MATCH;
                }
                out_iv = req1->VideoInfoHeader.AvgTimePerFrame;
            }
        }
        *data_size = sizeof(KS_DATAFORMAT_VIDEOINFOHEADER);
        if (size == 0) return STATUS_BUFFER_OVERFLOW;
        if (size < *data_size) return STATUS_BUFFER_TOO_SMALL;
        PKS_DATAFORMAT_VIDEOINFOHEADER out1 = (PKS_DATAFORMAT_VIDEOINFOHEADER)data;
        out1->DataFormat = sup1->DataRange;
        out1->DataFormat.FormatSize = *data_size;
        out1->VideoInfoHeader = sup1->VideoInfoHeader;
        out1->VideoInfoHeader.AvgTimePerFrame = out_iv;
        out1->VideoInfoHeader.dwBitRate = DADA_CLAMP_BITRATE_DWORD(sup1->DataRange.SampleSize, IntervalToFps(out_iv));
        return STATUS_SUCCESS;
    }

    return STATUS_NO_MATCH;
}

/* ---- Pin Stream Lifecycle & Frame Processing ---- */

static ULONG ComputeStreamTimeoutMs(_In_ ULONG fps, _In_ BOOLEAN is_still_or_large) {
    ULONG eff_fps = (fps > 0u) ? fps : DADA_CAM_FPS_DEFAULT;
    ULONG timeout_ms = 3000u / eff_fps;
    if (timeout_ms < 1000u) timeout_ms = 1000u;
    if (is_still_or_large && timeout_ms < 2500u) timeout_ms = 2500u;
    if (eff_fps <= 15u && timeout_ms < 2500u) timeout_ms = 2500u;
    if (timeout_ms > 5000u) timeout_ms = 5000u;
    return timeout_ms;
}

static VOID AcquirePinHighResTimer(_Inout_ DADA_AVSTREAM_PIN *pin_ctx) {
    if (!pin_ctx || !pin_ctx->DevCtx || pin_ctx->HighResTimerHeld) return;
    pin_ctx->HighResTimerHeld = TRUE;
    if (InterlockedIncrement(&pin_ctx->DevCtx->HighResTimerRefs) == 1) {
        (VOID)ExSetTimerResolution(10000u, TRUE);
    }
}

static VOID ReleasePinHighResTimer(_Inout_ DADA_AVSTREAM_PIN *pin_ctx) {
    if (!pin_ctx || !pin_ctx->DevCtx || !pin_ctx->HighResTimerHeld) return;
    pin_ctx->HighResTimerHeld = FALSE;
    LONG refs = InterlockedDecrement(&pin_ctx->DevCtx->HighResTimerRefs);
    if (refs <= 0) {
        if (refs < 0) {
            InterlockedExchange(&pin_ctx->DevCtx->HighResTimerRefs, 0);
        }
        (VOID)ExSetTimerResolution(0u, FALSE);
    }
}

static VOID ClosePinStream(_Inout_ DADA_AVSTREAM_PIN *pin_ctx, _In_ BOOLEAN permanent_stop) {
    if (!pin_ctx) return;
    if (permanent_stop) {
        InterlockedExchange(&pin_ctx->Closing, 1);
    }

    KeWaitForSingleObject(&pin_ctx->StreamMutex, Executive, KernelMode, FALSE, NULL);
    if (pin_ctx->StreamFile) {
        if (pin_ctx->StreamHandle != 0) {
            DADA_ISP_STREAM_CLOSE_REQ req = { 0 };
            DADA_ISP_STREAM_CLOSE_REPLY rep = { 0 };
            req.Size = sizeof(req);
            req.Abi = DADA_ISP_ABI_VERSION;
            req.StreamHandle = pin_ctx->StreamHandle;
            (VOID)BackendIoctlSync(pin_ctx->StreamFile, DADA_ISP_STREAM_CLOSE_IOCTL,
                                   &req, sizeof(req), &rep, sizeof(rep), NULL);
            pin_ctx->StreamHandle = 0;
        }
        ZwClose(pin_ctx->StreamFile);
        pin_ctx->StreamFile = NULL;
    }
    ReleasePinHighResTimer(pin_ctx);
    if (pin_ctx->IoBuf &&
        (permanent_stop || pin_ctx->IsStill || pin_ctx->IoBufBytes > (8u * 1024u * 1024u))) {
        ExFreePoolWithTag(pin_ctx->IoBuf, DADA_TAG_BUF);
        pin_ctx->IoBuf = NULL;
        pin_ctx->IoBufBytes = 0;
    }
    pin_ctx->DueTime = 0;
    pin_ctx->StartedTime = 0;
    pin_ctx->FramesDelivered = 0;
    KeReleaseMutex(&pin_ctx->StreamMutex, FALSE);

    ForceFlashOff(pin_ctx->DevCtx);
}

static VOID CloseOtherPinStreamsLocked(_Inout_ DADA_AVSTREAM_DEVICE *dev, _In_ DADA_AVSTREAM_PIN *keep_pin) {
    if (!dev) return;
    KeWaitForSingleObject(&dev->PinListMutex, Executive, KernelMode, FALSE, NULL);
    for (PLIST_ENTRY cur = dev->ActivePins.Flink; cur != &dev->ActivePins; cur = cur->Flink) {
        DADA_AVSTREAM_PIN *other = CONTAINING_RECORD(cur, DADA_AVSTREAM_PIN, ListEntry);
        if (other == keep_pin) continue;
        if (other->StreamHandle != 0 || other->StreamFile != NULL) {
            if (!keep_pin->IsStill && !other->IsStill) {
                InterlockedExchange(&other->Preempted, 1);
            }
            ClosePinStream(other, FALSE);
        }
    }
    KeReleaseMutex(&dev->PinListMutex, FALSE);
}

static NTSTATUS OpenPinStream(_Inout_ DADA_AVSTREAM_PIN *pin_ctx, _In_ BOOLEAN flash_sync) {
    if (!pin_ctx || !pin_ctx->DevCtx || !InterlockedCompareExchange(&pin_ctx->DevCtx->Online, 1, 1)) {
        return STATUS_DEVICE_NOT_READY;
    }
    DADA_AVSTREAM_DEVICE *dev = pin_ctx->DevCtx;

    KeWaitForSingleObject(&dev->StreamTransitionMutex, Executive, KernelMode, FALSE, NULL);
    if (!InterlockedCompareExchange(&dev->Online, 1, 1) ||
        InterlockedCompareExchange(&pin_ctx->Closing, 1, 1)) {
        KeReleaseMutex(&dev->StreamTransitionMutex, FALSE);
        return STATUS_DEVICE_NOT_READY;
    }

    CloseOtherPinStreamsLocked(dev, pin_ctx);

    KeWaitForSingleObject(&pin_ctx->StreamMutex, Executive, KernelMode, FALSE, NULL);
    if (!InterlockedCompareExchange(&dev->Online, 1, 1) ||
        InterlockedCompareExchange(&pin_ctx->Closing, 1, 1)) {
        KeReleaseMutex(&pin_ctx->StreamMutex, FALSE);
        KeReleaseMutex(&dev->StreamTransitionMutex, FALSE);
        return STATUS_DEVICE_NOT_READY;
    }
    if (pin_ctx->StreamHandle != 0 && pin_ctx->StreamFile != NULL) {
        KeReleaseMutex(&pin_ctx->StreamMutex, FALSE);
        KeReleaseMutex(&dev->StreamTransitionMutex, FALSE);
        return STATUS_SUCCESS;
    }

    if (!pin_ctx->StreamFile) {
        NTSTATUS st = OpenBackendHandle(&pin_ctx->StreamFile, dev);
        if (!NT_SUCCESS(st)) {
            KeReleaseMutex(&pin_ctx->StreamMutex, FALSE);
            KeReleaseMutex(&dev->StreamTransitionMutex, FALSE);
            return st;
        }
    }

    const BOOLEAN is_large_or_still = (pin_ctx->IsStill || pin_ctx->Width > 4096u || pin_ctx->Height > 4096u);
    const ULONG fps = pin_ctx->Fps ? pin_ctx->Fps : DADA_CAM_FPS_DEFAULT;
    const ULONG frame_timeout = ComputeStreamTimeoutMs(fps, is_large_or_still);

    DADA_ISP_STREAM_OPEN_REQ req = { 0 };
    DADA_ISP_STREAM_OPEN_REPLY rep = { 0 };
    req.Size = sizeof(req);
    req.Abi = DADA_ISP_ABI_VERSION;
    req.LensId = pin_ctx->LensId;
    req.Width = pin_ctx->Width;
    req.Height = pin_ctx->Height;
    req.Fps = fps;
    req.Flags = DADA_ISP_STREAM_FLAG_ENABLE_OIS |
                DADA_ISP_STREAM_FLAG_USE_OFE |
                DADA_ISP_STREAM_FLAG_USE_IPE |
                (pin_ctx->IsStill ? DADA_ISP_STREAM_FLAG_STILL : 0u) |
                (flash_sync ? DADA_ISP_STREAM_FLAG_FLASH_SYNC : 0u) |
                (pin_ctx->IsL8 ? DADA_ISP_STREAM_FLAG_GRAY_L8 : 0u);
    req.SlotCount = is_large_or_still ? 1u : 3u;
    req.TimeoutMs = (frame_timeout > 2000u) ? frame_timeout : 2000u;

    if (!pin_ctx->IsStill) {
        /* Acquire 1 ms kernel timer resolution BEFORE STREAM_OPEN so sensor/VCM/OIS/ICP bring-up
         * sleeps never quantize to 15.6 ms OS ticks (cuts lens/mode switch latency by ~5x). */
        AcquirePinHighResTimer(pin_ctx);
    }

    NTSTATUS st = STATUS_UNSUCCESSFUL;
    for (ULONG attempt = 0; attempt < DADA_STREAM_BUSY_RETRIES; ++attempt) {
        RtlZeroMemory(&rep, sizeof(rep));
        st = BackendIoctlSync(pin_ctx->StreamFile, DADA_ISP_STREAM_OPEN_IOCTL,
                              &req, sizeof(req), &rep, sizeof(rep), NULL);
        if (NT_SUCCESS(st) && NT_SUCCESS(rep.NtStatus) && rep.StreamHandle != 0) {
            break;
        }
        NTSTATUS err = !NT_SUCCESS(st) ? st : rep.NtStatus;
        if (err != STATUS_DEVICE_BUSY ||
            attempt + 1u >= DADA_STREAM_BUSY_RETRIES ||
            !InterlockedCompareExchange(&dev->Online, 1, 1) ||
            InterlockedCompareExchange(&pin_ctx->Closing, 1, 1)) {
            break;
        }
        KeReleaseMutex(&pin_ctx->StreamMutex, FALSE);
        CloseOtherPinStreamsLocked(dev, pin_ctx);
        LARGE_INTEGER delay;
        delay.QuadPart = -DADA_STREAM_BUSY_DELAY_MS * 10000LL;
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
        KeWaitForSingleObject(&pin_ctx->StreamMutex, Executive, KernelMode, FALSE, NULL);
        if (!InterlockedCompareExchange(&dev->Online, 1, 1) ||
            InterlockedCompareExchange(&pin_ctx->Closing, 1, 1)) {
            if (pin_ctx->StreamFile) {
                ZwClose(pin_ctx->StreamFile);
                pin_ctx->StreamFile = NULL;
            }
            KeReleaseMutex(&pin_ctx->StreamMutex, FALSE);
            KeReleaseMutex(&dev->StreamTransitionMutex, FALSE);
            return STATUS_DEVICE_NOT_READY;
        }
        if (pin_ctx->StreamHandle != 0 && pin_ctx->StreamFile != NULL) {
            KeReleaseMutex(&pin_ctx->StreamMutex, FALSE);
            KeReleaseMutex(&dev->StreamTransitionMutex, FALSE);
            return STATUS_SUCCESS;
        }
        if (!pin_ctx->StreamFile) {
            NTSTATUS reopen_st = OpenBackendHandle(&pin_ctx->StreamFile, dev);
            if (!NT_SUCCESS(reopen_st)) {
                KeReleaseMutex(&pin_ctx->StreamMutex, FALSE);
                KeReleaseMutex(&dev->StreamTransitionMutex, FALSE);
                return reopen_st;
            }
        }
    }

    if (!NT_SUCCESS(st) || !NT_SUCCESS(rep.NtStatus) || rep.StreamHandle == 0) {
        NTSTATUS fail = !NT_SUCCESS(st) ? st : (NT_SUCCESS(rep.NtStatus) ? STATUS_UNSUCCESSFUL : rep.NtStatus);
        ReleasePinHighResTimer(pin_ctx);
        ZwClose(pin_ctx->StreamFile);
        pin_ctx->StreamFile = NULL;
        KeReleaseMutex(&pin_ctx->StreamMutex, FALSE);
        KeReleaseMutex(&dev->StreamTransitionMutex, FALSE);
        return fail;
    }

    pin_ctx->StreamHandle = rep.StreamHandle;
    pin_ctx->BackendWidth = rep.OutputWidth ? rep.OutputWidth : pin_ctx->Width;
    pin_ctx->BackendHeight = rep.OutputHeight ? rep.OutputHeight : pin_ctx->Height;
    pin_ctx->BackendStride = rep.OutputStride ? rep.OutputStride : pin_ctx->BackendWidth;
    pin_ctx->BackendFrameBytes = rep.OutputFrameBytes
                                     ? rep.OutputFrameBytes
                                     : (pin_ctx->IsL8
                                            ? DADA_L8_SIZE(pin_ctx->BackendStride, pin_ctx->BackendHeight)
                                            : DADA_NV12_SIZE(pin_ctx->BackendStride, pin_ctx->BackendHeight));

    ULONGLONG max_payload = (pin_ctx->BackendFrameBytes > pin_ctx->FrameBytes) ?
        (ULONGLONG)pin_ctx->BackendFrameBytes : (ULONGLONG)pin_ctx->FrameBytes;
    ULONGLONG need_io64 = (ULONGLONG)sizeof(DADA_ISP_STREAM_FRAME_REPLY) + max_payload;
    if (need_io64 > 0x10000000ULL) {
        KeReleaseMutex(&pin_ctx->StreamMutex, FALSE);
        ClosePinStream(pin_ctx, FALSE);
        KeReleaseMutex(&dev->StreamTransitionMutex, FALSE);
        return STATUS_INTEGER_OVERFLOW;
    }

    ULONG need_io = (ULONG)need_io64;
    if (need_io > pin_ctx->IoBufBytes) {
        /* Release prior large buffer BEFORE allocating 50 MiB (8K) / 75.5 MiB (50MP) replacement
         * so NonPagedPool does not peak at old + new simultaneously. */
        if (pin_ctx->IoBuf) {
            ExFreePoolWithTag(pin_ctx->IoBuf, DADA_TAG_BUF);
            pin_ctx->IoBuf = NULL;
            pin_ctx->IoBufBytes = 0u;
        }
        PUCHAR new_buf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, need_io, DADA_TAG_BUF);
        if (!new_buf) {
            KeReleaseMutex(&pin_ctx->StreamMutex, FALSE);
            ClosePinStream(pin_ctx, FALSE);
            KeReleaseMutex(&dev->StreamTransitionMutex, FALSE);
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        pin_ctx->IoBuf = new_buf;
        pin_ctx->IoBufBytes = need_io;
    }

    if (!pin_ctx->IsStill) {
        /* Always acquire 1 ms kernel timer resolution for active preview/video streams
         * (including 30 fps) so 1 ms sensor/OFE/IPE waits never quantize to 15.6 ms! */
        AcquirePinHighResTimer(pin_ctx);
    }

    InterlockedExchange(&pin_ctx->Preempted, 0);
    pin_ctx->ConsecutiveErrors = 0u;
    KeReleaseMutex(&pin_ctx->StreamMutex, FALSE);
    KeReleaseMutex(&dev->StreamTransitionMutex, FALSE);
    return STATUS_SUCCESS;
}

static VOID CopyNv12ToStreamBuffer(_Out_writes_bytes_(dst_bytes) PUCHAR dst,
                                   _In_ ULONG dst_bytes,
                                   _In_ ULONG dst_w,
                                   _In_ ULONG dst_h,
                                   _In_reads_bytes_(src_bytes) const UCHAR *src,
                                   _In_ ULONG src_bytes,
                                   _In_ ULONG src_w,
                                   _In_ ULONG src_h,
                                   _In_ ULONG src_stride) {
    ULONG need_dst = DADA_NV12_SIZE(dst_w, dst_h);
    if (dst_bytes < need_dst) return;

    if (src_w == dst_w && src_h == dst_h && src_stride == dst_w && src_bytes >= need_dst) {
        RtlCopyMemory(dst, src, need_dst);
        return;
    }

    ULONG copy_w = (src_w < dst_w) ? src_w : dst_w;
    ULONG copy_h = (src_h < dst_h) ? src_h : dst_h;
    if (copy_w < dst_w || copy_h < dst_h || src_stride < copy_w) {
        RtlZeroMemory(dst, need_dst);
    }
    if (src_stride < copy_w) return;

    /* Copy Y plane */
    for (ULONG y = 0; y < copy_h; ++y) {
        ULONGLONG src_off = (ULONGLONG)y * (ULONGLONG)src_stride;
        if (src_off + (ULONGLONG)copy_w > (ULONGLONG)src_bytes) break;
        RtlCopyMemory(dst + ((SIZE_T)y * dst_w), src + src_off, copy_w);
    }

    /* Copy interleaved UV plane */
    ULONGLONG src_uv_base = (ULONGLONG)src_h * (ULONGLONG)src_stride;
    SIZE_T dst_uv_base = (SIZE_T)dst_h * (SIZE_T)dst_w;
    ULONG copy_uv_h = copy_h / 2u;
    for (ULONG y = 0; y < copy_uv_h; ++y) {
        ULONGLONG src_off = src_uv_base + (ULONGLONG)y * (ULONGLONG)src_stride;
        if (src_off + (ULONGLONG)copy_w > (ULONGLONG)src_bytes) break;
        RtlCopyMemory(dst + dst_uv_base + ((SIZE_T)y * dst_w), src + src_off, copy_w);
    }
}

static VOID CopyL8ToStreamBuffer(_Out_writes_bytes_(dst_bytes) PUCHAR dst,
                                 _In_ ULONG dst_bytes,
                                 _In_ ULONG dst_w,
                                 _In_ ULONG dst_h,
                                 _In_reads_bytes_(src_bytes) const UCHAR *src,
                                 _In_ ULONG src_bytes,
                                 _In_ ULONG src_w,
                                 _In_ ULONG src_h,
                                 _In_ ULONG src_stride) {
    ULONG need_dst = DADA_L8_SIZE(dst_w, dst_h);
    if (dst_bytes < need_dst) return;

    if (src_w == dst_w && src_h == dst_h && src_stride == dst_w && src_bytes >= need_dst) {
        RtlCopyMemory(dst, src, need_dst);
        return;
    }

    ULONG copy_w = (src_w < dst_w) ? src_w : dst_w;
    ULONG copy_h = (src_h < dst_h) ? src_h : dst_h;
    if (copy_w < dst_w || copy_h < dst_h || src_stride < copy_w) {
        RtlZeroMemory(dst, need_dst);
    }
    if (src_stride < copy_w) return;

    for (ULONG y = 0; y < copy_h; ++y) {
        ULONGLONG src_off = (ULONGLONG)y * (ULONGLONG)src_stride;
        if (src_off + (ULONGLONG)copy_w > (ULONGLONG)src_bytes) break;
        RtlCopyMemory(dst + ((SIZE_T)y * dst_w), src + src_off, copy_w);
    }
}

static NTSTATUS UpdatePinAllocatorFraming(_Inout_ PKSPIN pin,
                                          _In_ ULONG frame_bytes,
                                          _In_ BOOLEAN is_still,
                                          _In_ ULONG width) {
    NTSTATUS status = KsEdit(pin, &pin->Descriptor, DADA_TAG_PIN);
    if (!NT_SUCCESS(status)) return status;

    PKSPIN_DESCRIPTOR_EX desc_mut = (PKSPIN_DESCRIPTOR_EX)pin->Descriptor;
    status = KsEdit(pin, &desc_mut->AllocatorFraming, DADA_TAG_PIN);
    if (!NT_SUCCESS(status)) return status;

    PKSALLOCATOR_FRAMING_EX framing = (PKSALLOCATOR_FRAMING_EX)desc_mut->AllocatorFraming;
    /* Video/preview pins MUST have >= 2 buffers (even at 8K 7680x4320) so FrameServer /
     * Windows Camera DXGI SwapChain can hold Frame N on screen while Frame N+1 is captured;
     * Frames=1 on a live video pin deadlocks Windows Camera immediately after Frame 1. */
    framing->FramingItem[0].Frames = is_still ? 1u : ((width > 4096u) ? 2u : 3u);
    framing->FramingItem[0].PhysicalRange.MinFrameSize = frame_bytes;
    framing->FramingItem[0].PhysicalRange.MaxFrameSize = frame_bytes;
    framing->FramingItem[0].PhysicalRange.Stepping = 0u;
    framing->FramingItem[0].FramingRange.Range.MinFrameSize = frame_bytes;
    framing->FramingItem[0].FramingRange.Range.MaxFrameSize = frame_bytes;
    framing->FramingItem[0].FramingRange.Range.Stepping = 0u;
    return STATUS_SUCCESS;
}

static VOID RemovePinFromDeviceList(_Inout_ DADA_AVSTREAM_PIN *v) {
    if (!v || !v->DevCtx) return;
    KeWaitForSingleObject(&v->DevCtx->PinListMutex, Executive, KernelMode, FALSE, NULL);
    if (v->InDeviceList) {
        RemoveEntryList(&v->ListEntry);
        InitializeListHead(&v->ListEntry);
        v->InDeviceList = FALSE;
    }
    KeReleaseMutex(&v->DevCtx->PinListMutex, FALSE);
}

static VOID PinBagFree(_In_ PVOID item) {
    DADA_AVSTREAM_PIN *v = (DADA_AVSTREAM_PIN *)item;
    if (v) {
        RemovePinFromDeviceList(v);
        ClosePinStream(v, TRUE);
        KeWaitForSingleObject(&v->StreamMutex, Executive, KernelMode, FALSE, NULL);
        if (v->IoBuf) {
            ExFreePoolWithTag(v->IoBuf, DADA_TAG_BUF);
            v->IoBuf = NULL;
            v->IoBufBytes = 0;
        }
        KeReleaseMutex(&v->StreamMutex, FALSE);
        ExFreePoolWithTag(v, DADA_TAG_PIN);
    }
}

static DADA_AVSTREAM_PIN *GetPinCtx(_In_opt_ PKSPIN pin) {
    if (!pin || !pin->Context) return NULL;
    DADA_AVSTREAM_PIN *v = (DADA_AVSTREAM_PIN *)pin->Context;
    return (v->Magic == DADA_AVSTREAM_PIN_MAGIC) ? v : NULL;
}

static NTSTATUS PinCreate(_In_ PKSPIN pin, _In_ PIRP irp) {
    UNREFERENCED_PARAMETER(irp);
    PKSFILTER filter = KsPinGetParentFilter(pin);
    PKSDEVICE device = KsPinGetDevice(pin);
    if (!filter || !device || !device->Context) return STATUS_INVALID_DEVICE_STATE;

    DADA_AVSTREAM_DEVICE *dev = (DADA_AVSTREAM_DEVICE *)device->Context;
    ULONG lens_id = LensIdFromFilter(filter);
    BOOLEAN is_still = (pin->Id == DADA_CAM_PIN_STILL ||
                        (pin->Descriptor && pin->Descriptor->PinDescriptor.Name &&
                         IsEqualGUID(pin->Descriptor->PinDescriptor.Name, &DadaPinNameVideoStill)))
                           ? TRUE : FALSE;
    BOOLEAN allow_l8 = (dev->DiagnosticSensorCameraEnabled && lens_id == DADA_CAM_LENS_FRONT && !is_still) ? TRUE : FALSE;

    ULONG w = 0, h = 0, bytes = 0;
    LONGLONG interval = DADA_CAM_INTERVAL_30FPS;
    BOOLEAN is_l8 = FALSE;
    if (!ParseVideoDataFormatForLens(lens_id, is_still, allow_l8, pin->ConnectionFormat,
                                     &w, &h, &bytes, &interval, &is_l8)) {
        return STATUS_NO_MATCH;
    }

    NTSTATUS status = UpdatePinAllocatorFraming(pin, bytes, is_still, w);
    if (!NT_SUCCESS(status)) return status;

    DADA_AVSTREAM_PIN *v = (DADA_AVSTREAM_PIN *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*v), DADA_TAG_PIN);
    if (!v) return STATUS_INSUFFICIENT_RESOURCES;
    RtlZeroMemory(v, sizeof(*v));
    InitializeListHead(&v->ListEntry);
    KeInitializeMutex(&v->StreamMutex, 0);

    status = KsAddItemToObjectBag(pin->Bag, v, PinBagFree);
    if (!NT_SUCCESS(status)) {
        ExFreePoolWithTag(v, DADA_TAG_PIN);
        return status;
    }

    v->Magic = DADA_AVSTREAM_PIN_MAGIC;
    v->IsStill = is_still;
    v->IsL8 = is_l8;
    v->LensId = lens_id;
    v->KsDevice = device;
    v->DevCtx = (DADA_AVSTREAM_DEVICE *)device->Context;
    v->FilterCtx = (DADA_AVSTREAM_FILTER *)filter->Context;
    v->Width = w;
    v->Height = h;
    v->FrameBytes = bytes;
    v->FrameInterval = interval;
    v->Fps = IntervalToFps(interval);
    v->PinState = KSSTATE_STOP;

    KeWaitForSingleObject(&v->DevCtx->PinListMutex, Executive, KernelMode, FALSE, NULL);
    InsertTailList(&v->DevCtx->ActivePins, &v->ListEntry);
    v->InDeviceList = TRUE;
    KeReleaseMutex(&v->DevCtx->PinListMutex, FALSE);

    pin->Context = v;
    pin->StreamHeaderSize = sizeof(KSSTREAM_HEADER) + sizeof(KS_FRAME_INFO);
    return STATUS_SUCCESS;
}

static NTSTATUS PinClose(_In_ PKSPIN pin, _In_ PIRP irp) {
    UNREFERENCED_PARAMETER(irp);
    DADA_AVSTREAM_PIN *v = GetPinCtx(pin);
    if (v) {
        RemovePinFromDeviceList(v);
        ClosePinStream(v, TRUE);
        KeWaitForSingleObject(&v->StreamMutex, Executive, KernelMode, FALSE, NULL);
        if (v->IoBuf) {
            ExFreePoolWithTag(v->IoBuf, DADA_TAG_BUF);
            v->IoBuf = NULL;
            v->IoBufBytes = 0;
        }
        KeReleaseMutex(&v->StreamMutex, FALSE);
        v->Magic = 0u;
        pin->Context = NULL;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS PinSetFormat(_In_ PKSPIN pin,
                             _In_opt_ PKSDATAFORMAT old_fmt,
                             _In_opt_ PKSMULTIPLE_ITEM old_attrs,
                             _In_opt_ const KSDATARANGE *range,
                             _In_opt_ const KSATTRIBUTE_LIST *attrs) {
    UNREFERENCED_PARAMETER(old_fmt);
    UNREFERENCED_PARAMETER(old_attrs);
    UNREFERENCED_PARAMETER(range);
    UNREFERENCED_PARAMETER(attrs);

    PKSFILTER filter = KsPinGetParentFilter(pin);
    PKSDEVICE device = KsPinGetDevice(pin);
    DADA_AVSTREAM_DEVICE *dev = (device && device->Context) ? (DADA_AVSTREAM_DEVICE *)device->Context : NULL;
    ULONG lens_id = filter ? LensIdFromFilter(filter) : DADA_CAM_LENS_WIDE;
    BOOLEAN is_still = (pin->Id == DADA_CAM_PIN_STILL ||
                        (pin->Descriptor && pin->Descriptor->PinDescriptor.Name &&
                         IsEqualGUID(pin->Descriptor->PinDescriptor.Name, &DadaPinNameVideoStill)))
                           ? TRUE : FALSE;
    BOOLEAN allow_l8 = (dev && dev->DiagnosticSensorCameraEnabled && lens_id == DADA_CAM_LENS_FRONT && !is_still) ? TRUE : FALSE;

    ULONG w = 0, h = 0, bytes = 0;
    LONGLONG interval = DADA_CAM_INTERVAL_30FPS;
    BOOLEAN is_l8 = FALSE;
    if (!ParseVideoDataFormatForLens(lens_id, is_still, allow_l8, pin->ConnectionFormat,
                                     &w, &h, &bytes, &interval, &is_l8)) {
        return STATUS_NO_MATCH;
    }

    /* ks.sys calls AVStrMiniPinSetDataFormat during CKsPin::Init BEFORE PinCreate, when
     * pin->Context still holds filter->Context (NOT DADA_AVSTREAM_PIN). Guard with both
     * old_fmt != NULL and GetPinCtx() magic check so we never lock Filter->Context! */
    DADA_AVSTREAM_PIN *v = (old_fmt != NULL) ? GetPinCtx(pin) : NULL;
    if (v) {
        KeWaitForSingleObject(&v->StreamMutex, Executive, KernelMode, FALSE, NULL);
        if (v->StreamHandle != 0 || v->StreamFile != NULL) {
            /* Dynamic Photo <-> Video format switch: cleanly close prior stream instead of failing! */
            KeReleaseMutex(&v->StreamMutex, FALSE);
            ClosePinStream(v, FALSE);
            KeWaitForSingleObject(&v->StreamMutex, Executive, KernelMode, FALSE, NULL);
        }
        ULONG need_io = (ULONG)sizeof(DADA_ISP_STREAM_FRAME_REPLY) + bytes;
        if (v->IoBuf && (need_io > v->IoBufBytes || v->IoBufBytes > (8u * 1024u * 1024u))) {
            ExFreePoolWithTag(v->IoBuf, DADA_TAG_BUF);
            v->IoBuf = NULL;
            v->IoBufBytes = 0;
        }
        v->IsL8 = is_l8;
        v->Width = w;
        v->Height = h;
        v->FrameBytes = bytes;
        v->FrameInterval = interval;
        v->Fps = IntervalToFps(interval);
        KeReleaseMutex(&v->StreamMutex, FALSE);
        return UpdatePinAllocatorFraming(pin, bytes, is_still, w);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS PinState(_In_ PKSPIN pin, _In_ KSSTATE to, _In_ KSSTATE from) {
    DADA_AVSTREAM_PIN *v = GetPinCtx(pin);
    if (!v) return STATUS_INVALID_DEVICE_STATE;

    if (to == KSSTATE_STOP) {
        v->PinState = to;
        v->ConsecutiveErrors = 0u;
        ClosePinStream(v, TRUE);
        InterlockedExchange(&v->Preempted, 0);
        return STATUS_SUCCESS;
    }

    if (to == KSSTATE_ACQUIRE) {
        v->PinState = to;
        if (from > KSSTATE_ACQUIRE) {
            InterlockedExchange(&v->Closing, 1);
        }
        if (v->StreamHandle != 0 || v->StreamFile != NULL) {
            ClosePinStream(v, FALSE);
        }
        v->ConsecutiveErrors = 0u;
        InterlockedExchange(&v->Closing, 0);
        InterlockedExchange(&v->Preempted, 0);
        return STATUS_SUCCESS;
    }

    if (!v->DevCtx || !InterlockedCompareExchange(&v->DevCtx->Online, 1, 1)) {
        return STATUS_DEVICE_NOT_READY;
    }

    if (to == KSSTATE_PAUSE && from == KSSTATE_RUN) {
        /* Pausing/stopping an active stream: never trigger a fresh hardware open on the way down */
        v->PinState = to;
        return STATUS_SUCCESS;
    }

    InterlockedExchange(&v->Closing, 0);
    InterlockedExchange(&v->Preempted, 0);

    if (v->IsStill) {
        /* Still pin acquires hardware stream on-demand in PinProcess when a capture buffer arrives */
        v->PinState = to;
        if (to == KSSTATE_RUN) {
            v->StartedTime = KeQueryInterruptTime();
            v->DueTime = v->StartedTime;
        }
        return STATUS_SUCCESS;
    }

    if (InterlockedCompareExchange(&v->DevCtx->StillBusy, 0, 0) > 0) {
        v->PinState = to;
        if (to == KSSTATE_RUN) {
            v->StartedTime = KeQueryInterruptTime();
            v->DueTime = v->StartedTime;
        }
        return STATUS_SUCCESS;
    }

    NTSTATUS status = OpenPinStream(v, FALSE);
    if (NT_SUCCESS(status)) {
        v->PinState = to;
        if (to == KSSTATE_RUN) {
            v->StartedTime = KeQueryInterruptTime();
            v->DueTime = v->StartedTime;
        }
    }
    return status;
}

static VOID PinReset(_In_ PKSPIN pin) {
    DADA_AVSTREAM_PIN *v = GetPinCtx(pin);
    if (v) {
        v->FramesDelivered = 0;
        v->ConsecutiveErrors = 0u;
        InterlockedExchange(&v->Preempted, 0);
        v->StartedTime = KeQueryInterruptTime();
        v->DueTime = v->StartedTime;
    }
}

static BOOLEAN IsTransientStreamError(_In_ NTSTATUS st) {
    return (st == STATUS_IO_TIMEOUT || st == STATUS_TIMEOUT || st == STATUS_DEVICE_BUSY) ? TRUE : FALSE;
}

static NTSTATUS FailStreamPointer(_In_ PKSSTREAM_POINTER p, _In_ NTSTATUS status) {
    p->StreamHeader->DataUsed = 0;
    KsStreamPointerSetStatusCode(p, status);
    KsStreamPointerAdvanceOffsetsAndUnlock(p, 0, 0, TRUE);
    return status;
}

static NTSTATUS PinProcess(_In_ PKSPIN pin) {
    DADA_AVSTREAM_PIN *v = GetPinCtx(pin);
    if (!v || !v->DevCtx || !InterlockedCompareExchange(&v->DevCtx->Online, 1, 1)) {
        return STATUS_DEVICE_NOT_READY;
    }
    if (InterlockedCompareExchange(&v->Closing, 1, 1) ||
        (!v->IsStill && v->PinState != KSSTATE_RUN)) {
        /* Normal KSSTATE_STOP / PAUSE / ACQUIRE / mode switch: NEVER fail with STATUS_DEVICE_NOT_READY */
        return STATUS_PENDING;
    }

    PKSSTREAM_POINTER p = KsPinGetLeadingEdgeStreamPointer(pin, KSSTREAM_POINTER_STATE_LOCKED);
    if (!p) return STATUS_PENDING;

    if (p->OffsetOut.Remaining < v->FrameBytes || !p->OffsetOut.Data) {
        return FailStreamPointer(p, STATUS_BUFFER_TOO_SMALL);
    }

    BOOLEAN need_flash_strobe = FALSE;
    DADA_AVSTREAM_FILTER *flt = v->FilterCtx;
    const DADA_CAM_LENS_META *meta = GetLensMeta(v->LensId);

    if (!v->IsStill) {
        if (InterlockedCompareExchange(&v->DevCtx->StillBusy, 0, 0) > 0) {
            KsStreamPointerUnlock(p, FALSE);
            LARGE_INTEGER wait;
            wait.QuadPart = -100000LL; /* 10 ms yield while still capture completes */
            KeDelayExecutionThread(KernelMode, FALSE, &wait);
            if (!InterlockedCompareExchange(&v->DevCtx->Online, 1, 1)) {
                return STATUS_DEVICE_NOT_READY;
            }
            if (InterlockedCompareExchange(&v->Closing, 1, 1) || v->PinState != KSSTATE_RUN) {
                return STATUS_PENDING;
            }
            return STATUS_SUCCESS;
        }
        if (InterlockedCompareExchange(&v->Preempted, 0, 0) != 0) {
            KsStreamPointerUnlock(p, FALSE);
            LARGE_INTEGER wait;
            wait.QuadPart = -200000LL; /* 20 ms yield while another lens holds stream */
            KeDelayExecutionThread(KernelMode, FALSE, &wait);
            if (!InterlockedCompareExchange(&v->DevCtx->Online, 1, 1)) {
                return STATUS_DEVICE_NOT_READY;
            }
            if (InterlockedCompareExchange(&v->Closing, 1, 1) || v->PinState != KSSTATE_RUN) {
                return STATUS_PENDING;
            }
            return STATUS_SUCCESS;
        }
        if (v->StreamHandle == 0 || v->StreamFile == NULL) {
            NTSTATUS restore_st = OpenPinStream(v, FALSE);
            if (!NT_SUCCESS(restore_st)) {
                if (!InterlockedCompareExchange(&v->DevCtx->Online, 1, 1)) {
                    return FailStreamPointer(p, STATUS_DEVICE_NOT_READY);
                }
                if (InterlockedCompareExchange(&v->Closing, 1, 1) || v->PinState != KSSTATE_RUN) {
                    KsStreamPointerUnlock(p, FALSE);
                    return STATUS_PENDING;
                }
                v->ConsecutiveErrors++;
                if (!IsTransientStreamError(restore_st) || v->ConsecutiveErrors > 3u) {
                    return FailStreamPointer(p, restore_st);
                }
                KsStreamPointerUnlock(p, FALSE);
                LARGE_INTEGER backoff;
                backoff.QuadPart = -200000LL; /* 20 ms */
                KeDelayExecutionThread(KernelMode, FALSE, &backoff);
                return STATUS_SUCCESS;
            }
            v->ConsecutiveErrors = 0u;
            v->DueTime = KeQueryInterruptTime();
        }
        /* Hardware sensor polling already paces frames; only sleep for >1.5 ms excess cadence */
        ULONGLONG now = KeQueryInterruptTime();
        if (now < v->DueTime) {
            LONGLONG remain = (LONGLONG)(v->DueTime - now);
            if (remain >= 15000LL && (v->Fps <= 30u || remain >= 20000LL)) {
                LARGE_INTEGER wait;
                wait.QuadPart = -remain;
                KeDelayExecutionThread(KernelMode, FALSE, &wait);
            }
        }
    } else {
        /*
         * M5 still-capture flash sync (SPEC.md M5 item 3):
         *  1. Sample MeanLumaQ8 while preview is still running (before closing preview).
         *  2. Open still-mode stream (DADA_ISP_STREAM_FLAG_STILL).
         *  3. Fire DADA_ISP_FLASH_OP_FLASH immediately before DADA_ISP_STREAM_FRAME_IOCTL.
         *  4. Force flash OFF immediately after frame completes or on any abort.
         */
        if (meta->HasFlash && flt != NULL) {
            if (flt->LastFlashMode == KSPROPERTY_CAMERACONTROL_FLASH_ON) {
                need_flash_strobe = TRUE;
            } else if (flt->LastFlashMode == KSPROPERTY_CAMERACONTROL_FLASH_AUTO) {
                DADA_ISP_3A_REPLY a3_pre = { 0 };
                if (NT_SUCCESS(Query3aStatus(flt, &a3_pre)) &&
                    a3_pre.FrameCount > 0u && a3_pre.MeanLumaQ8 < (48u << 8)) {
                    need_flash_strobe = TRUE;
                }
            }
        }

        InterlockedIncrement(&v->DevCtx->StillBusy);
        NTSTATUS open_st = OpenPinStream(v, need_flash_strobe);
        if (!NT_SUCCESS(open_st)) {
            ForceFlashOff(v->DevCtx);
            InterlockedDecrement(&v->DevCtx->StillBusy);
            if (!InterlockedCompareExchange(&v->DevCtx->Online, 1, 1)) {
                return FailStreamPointer(p, STATUS_DEVICE_NOT_READY);
            }
            if (InterlockedCompareExchange(&v->Closing, 1, 1)) {
                KsStreamPointerUnlock(p, FALSE);
                return STATUS_PENDING;
            }
            return FailStreamPointer(p, open_st);
        }
    }

    NTSTATUS status = STATUS_DEVICE_NOT_READY;
    ULONG used_bytes = 0;
    BOOLEAN handle_dead = FALSE;
    const BOOLEAN is_large_or_still = (v->IsStill || v->Width > 4096u || v->Height > 4096u);
    const ULONG timeout_ms = ComputeStreamTimeoutMs(v->Fps, is_large_or_still);

    KeWaitForSingleObject(&v->StreamMutex, Executive, KernelMode, FALSE, NULL);
    BOOLEAN stream_absent = FALSE;
    if (InterlockedCompareExchange(&v->DevCtx->Online, 1, 1) &&
        !InterlockedCompareExchange(&v->Closing, 1, 1) &&
        (v->IsStill || v->PinState == KSSTATE_RUN)) {
        if (v->StreamFile != NULL && v->StreamHandle != 0 && v->IoBuf != NULL) {
            BOOLEAN fired_strobe = FALSE;
            if (v->IsStill && need_flash_strobe && flt != NULL) {
                NTSTATUS fst = ApplyFlashMode(flt, DADA_ISP_FLASH_OP_FLASH, 600u, 300u);
                if (NT_SUCCESS(fst)) {
                    fired_strobe = TRUE;
                }
            }

            DADA_ISP_STREAM_FRAME_REQ req = { 0 };
            req.Size = sizeof(req);
            req.Abi = DADA_ISP_ABI_VERSION;
            req.StreamHandle = v->StreamHandle;
            req.TimeoutMs = timeout_ms;

            ULONG_PTR bytes_ret = 0;
            status = BackendIoctlSync(v->StreamFile, DADA_ISP_STREAM_FRAME_IOCTL,
                                      &req, sizeof(req), v->IoBuf, v->IoBufBytes, &bytes_ret);
            if (fired_strobe) {
                ForceFlashOff(v->DevCtx);
            }
            if (status == STATUS_DEVICE_REMOVED || status == STATUS_INVALID_HANDLE ||
                status == STATUS_FILE_CLOSED || status == STATUS_NO_SUCH_DEVICE) {
                handle_dead = TRUE;
            } else if (NT_SUCCESS(status)) {
                if (bytes_ret < sizeof(DADA_ISP_STREAM_FRAME_REPLY)) {
                    status = STATUS_DATA_ERROR;
                } else {
                    const DADA_ISP_STREAM_FRAME_REPLY *rep = (const DADA_ISP_STREAM_FRAME_REPLY *)v->IoBuf;
                    if (!NT_SUCCESS(rep->NtStatus)) {
                        status = rep->NtStatus;
                        if (status == STATUS_INVALID_HANDLE) handle_dead = TRUE;
                    } else if (rep->FrameOffset < sizeof(*rep) ||
                               (ULONGLONG)rep->FrameOffset + (ULONGLONG)rep->FrameBytes > (ULONGLONG)bytes_ret ||
                               rep->FrameBytes == 0) {
                        status = STATUS_DATA_ERROR;
                    } else {
                        ULONG src_w = rep->Width ? rep->Width : v->BackendWidth;
                        ULONG src_h = rep->Height ? rep->Height : v->BackendHeight;
                        ULONG src_stride = rep->Stride ? rep->Stride : src_w;
                        if (v->IsL8) {
                            CopyL8ToStreamBuffer(p->OffsetOut.Data,
                                                 p->OffsetOut.Remaining,
                                                 v->Width,
                                                 v->Height,
                                                 v->IoBuf + rep->FrameOffset,
                                                 rep->FrameBytes,
                                                 src_w,
                                                 src_h,
                                                 src_stride);
                        } else {
                            CopyNv12ToStreamBuffer(p->OffsetOut.Data,
                                                   p->OffsetOut.Remaining,
                                                   v->Width,
                                                   v->Height,
                                                   v->IoBuf + rep->FrameOffset,
                                                   rep->FrameBytes,
                                                   src_w,
                                                   src_h,
                                                   src_stride);
                        }
                        used_bytes = v->FrameBytes;
                        status = STATUS_SUCCESS;
                    }
                }
            }
        } else {
            /* Stream closed concurrently by PinState(ACQUIRE/STOP) or preemption while waiting for StreamMutex */
            stream_absent = TRUE;
        }
    }
    KeReleaseMutex(&v->StreamMutex, FALSE);

    if (v->IsStill) {
        ClosePinStream(v, FALSE);
        InterlockedDecrement(&v->DevCtx->StillBusy);
    }

    if (NT_SUCCESS(status)) {
        v->ConsecutiveErrors = 0u;
        KSSTREAM_HEADER *hdr = p->StreamHeader;
        ULONGLONG done_now = KeQueryInterruptTime();
        hdr->DataUsed = 0;
        hdr->Duration = v->FrameInterval;
        hdr->OptionsFlags |= KSSTREAM_HEADER_OPTIONSF_DURATIONVALID |
                             KSSTREAM_HEADER_OPTIONSF_SPLICEPOINT;
        ULONG pic_no = (ULONG)(++v->FramesDelivered);
        if (hdr->Size >= sizeof(*hdr) + sizeof(KS_FRAME_INFO)) {
            KS_FRAME_INFO *fi = (KS_FRAME_INFO *)(hdr + 1);
            RtlZeroMemory(fi, sizeof(*fi));
            fi->ExtendedHeaderSize = sizeof(*fi);
            fi->PictureNumber = (LONGLONG)pic_no;
            fi->dwFrameFlags = KS_VIDEO_FLAG_FRAME | KS_VIDEO_FLAG_I_FRAME;
            fi->lSurfacePitch = (LONG)v->Width;
            fi->FrameCompletionNumber = (ULONGLONG)pic_no;
        }
        v->DueTime += (ULONGLONG)v->FrameInterval;
        if (v->DueTime + (ULONGLONG)v->FrameInterval < done_now) {
            v->DueTime = done_now;
        }
        KsStreamPointerAdvanceOffsetsAndUnlock(p, 0, used_bytes, TRUE);
        return STATUS_SUCCESS;
    }

    if (!InterlockedCompareExchange(&v->DevCtx->Online, 1, 1)) {
        ClosePinStream(v, FALSE);
        return FailStreamPointer(p, STATUS_DEVICE_NOT_READY);
    }
    if (InterlockedCompareExchange(&v->Closing, 1, 1) || (!v->IsStill && v->PinState != KSSTATE_RUN)) {
        /* Pin is pausing/acquiring/stopping (e.g. Photo <-> Video switch or StopRecord):
         * unlock stream pointer cleanly so ks.sys cancels it on STOP instead of poisoning
         * FrameServer/MediaCapture with HRESULT 0x80070015 (STATUS_DEVICE_NOT_READY)! */
        KsStreamPointerUnlock(p, FALSE);
        return STATUS_PENDING;
    }
    if (handle_dead || stream_absent) {
        ClosePinStream(v, FALSE);
        if (v->IsStill) {
            return FailStreamPointer(p, STATUS_DEVICE_NOT_READY);
        }
        /* Preview/Video stream was closed/preempted while running: yield & auto-recover cleanly */
        KsStreamPointerUnlock(p, FALSE);
        LARGE_INTEGER wait;
        wait.QuadPart = -100000LL; /* 10 ms */
        KeDelayExecutionThread(KernelMode, FALSE, &wait);
        return STATUS_SUCCESS;
    }
    if (v->IsStill) {
        return FailStreamPointer(p, status);
    }

    v->ConsecutiveErrors++;
    if (!IsTransientStreamError(status) || v->ConsecutiveErrors > 5u) {
        ClosePinStream(v, FALSE);
        return FailStreamPointer(p, status);
    }

    /* Bounded transient frame error: pace slightly and retry next frame */
    KsStreamPointerUnlock(p, FALSE);
    LARGE_INTEGER backoff;
    backoff.QuadPart = -50000LL; /* 5 ms */
    KeDelayExecutionThread(KernelMode, FALSE, &backoff);
    v->DueTime = KeQueryInterruptTime() + (ULONGLONG)v->FrameInterval;
    return STATUS_SUCCESS;
}

/* ---- Filter Dispatch ---- */

static NTSTATUS FilterCreate(_In_ PKSFILTER filter, _In_ PIRP irp) {
    UNREFERENCED_PARAMETER(irp);
    PKSDEVICE device = KsFilterGetDevice(filter);
    if (!device || !device->Context) return STATUS_INVALID_DEVICE_STATE;

    DADA_AVSTREAM_FILTER *flt = (DADA_AVSTREAM_FILTER *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*flt), DADA_TAG_FLT);
    if (!flt) return STATUS_INSUFFICIENT_RESOURCES;
    RtlZeroMemory(flt, sizeof(*flt));

    NTSTATUS st = KsAddItemToObjectBag(filter->Bag, flt, NULL);
    if (!NT_SUCCESS(st)) {
        ExFreePoolWithTag(flt, DADA_TAG_FLT);
        return st;
    }

    ULONG lens_id = LensIdFromFilter(filter);
    const DADA_CAM_LENS_META *meta = GetLensMeta(lens_id);
    flt->Magic = DADA_AVSTREAM_FLT_MAGIC;
    flt->LensId = lens_id;
    flt->KsDevice = device;
    flt->DevCtx = (DADA_AVSTREAM_DEVICE *)device->Context;
    flt->LastExpEv = DADA_EXP_EV_DEFAULT;
    flt->LastExpAuto = 1u;
    flt->LastFocusDac = meta->VcmDefaultDac;
    flt->LastFocusAuto = 1u;
    flt->LastWbKelvin = DADA_WB_KELVIN_DEFAULT;
    flt->LastWbAuto = 1u;
    flt->LastFlashMode = KSPROPERTY_CAMERACONTROL_FLASH_OFF;
    flt->LastTorchMode = 0u;
    flt->FaceAuthMode = KSCAMERA_EXTENDEDPROP_FACEAUTH_MODE_DISABLED;

    filter->Context = flt;
    return STATUS_SUCCESS;
}

static NTSTATUS FilterClose(_In_ PKSFILTER filter, _In_ PIRP irp) {
    UNREFERENCED_PARAMETER(irp);
    DADA_AVSTREAM_FILTER *flt = (DADA_AVSTREAM_FILTER *)filter->Context;
    if (flt && flt->DevCtx) {
        if (flt->LastTorchMode || flt->LastFlashMode != KSPROPERTY_CAMERACONTROL_FLASH_OFF) {
            ForceFlashOff(flt->DevCtx);
            flt->LastTorchMode = 0u;
            flt->LastFlashMode = KSPROPERTY_CAMERACONTROL_FLASH_OFF;
        }
    }
    return STATUS_SUCCESS;
}

/* ---- Device Interface Panel / Orientation Stamping ---- */

static VOID StampCategoryInterfaces(_In_ PKSDEVICE device, _In_ const GUID *category) {
    if (!device || !device->PhysicalDeviceObject) return;
    PWSTR sym_list = NULL;
    NTSTATUS st = IoGetDeviceInterfaces(category,
                                        device->PhysicalDeviceObject,
                                        DEVICE_INTERFACE_INCLUDE_NONACTIVE,
                                        &sym_list);
    if (!NT_SUCCESS(st) || !sym_list) return;

    for (PWSTR cur = sym_list; *cur != L'\0'; cur += wcslen(cur) + 1) {
        for (ULONG i = 0; i < DADA_CAM_LENS_COUNT; ++i) {
            const DADA_CAM_LENS_META *meta = &gLensMeta[i];
            if (!ContainsGuidCaseInsensitive(cur, meta->RefGuidString)) continue;

            UNICODE_STRING link_us;
            RtlInitUnicodeString(&link_us, cur);
            (VOID)IoSetDeviceInterfaceState(&link_us, TRUE);

            ACPI_PLD_V2_BUFFER pld = { 0 };
            pld.Revision = 2u;
            pld.IgnoreColor = 1u;
            pld.UserVisible = 1u;
            pld.Panel = meta->IsFront ? AcpiPldPanelFront : AcpiPldPanelBack;
            pld.VerticalPosition = AcpiPldVPosCenter;
            pld.HorizontalPosition = AcpiPldHPosCenter;
            /* Keep AcpiPldRotation0 matching Rotation=0 / FSSensorOrientation=0 in dada_cam_avstream.inf
             * for upright landscape readout (physical sensor mount is 90 deg Back / 270 deg Front). */
            pld.Rotation = AcpiPldRotation0;

            (VOID)IoSetDeviceInterfacePropertyData(&link_us,
                                                   &DadaDevpkeyPhysicalDeviceLocation,
                                                   LOCALE_NEUTRAL,
                                                   0,
                                                   DEVPROP_TYPE_BINARY,
                                                   sizeof(pld),
                                                   &pld);
            (VOID)IoSetDeviceInterfacePropertyData(&link_us,
                                                   &DadaDevpkeyInterfaceFriendlyName,
                                                   LOCALE_NEUTRAL,
                                                   0,
                                                   DEVPROP_TYPE_STRING,
                                                   (ULONG)((wcslen(meta->FriendlyName) + 1) * sizeof(WCHAR)),
                                                   (PVOID)meta->FriendlyName);
            break;
        }
    }

    ExFreePool(sym_list);
}

static VOID StampAllCameraInterfaces(_In_ PKSDEVICE device) {
    DADA_AVSTREAM_DEVICE *dev = device ? (DADA_AVSTREAM_DEVICE *)device->Context : NULL;
    StampCategoryInterfaces(device, &DadaCatVideoCam);
    StampCategoryInterfaces(device, &DadaCatCapture);
    StampCategoryInterfaces(device, &DadaCatVideo);
    if (dev && dev->DiagnosticSensorCameraEnabled) {
        StampCategoryInterfaces(device, &DadaCatSensorCam);
    }
}

/* ---- Diagnostic KSCATEGORY_SENSOR_CAMERA Opt-In Helpers (Default-OFF) ---- */

static BOOLEAN ReadRegistryDwordEqualsOne(_In_ HANDLE key_handle, _In_ PCWSTR value_name) {
    UNICODE_STRING val_us;
    RtlInitUnicodeString(&val_us, value_name);
    UCHAR buf[sizeof(KEY_VALUE_PARTIAL_INFORMATION) + sizeof(ULONG)];
    ULONG result_len = 0;
    NTSTATUS st = ZwQueryValueKey(key_handle,
                                  &val_us,
                                  KeyValuePartialInformation,
                                  buf,
                                  sizeof(buf),
                                  &result_len);
    if (!NT_SUCCESS(st)) return FALSE;
    const KEY_VALUE_PARTIAL_INFORMATION *info = (const KEY_VALUE_PARTIAL_INFORMATION *)buf;
    if (info->Type != REG_DWORD || info->DataLength != sizeof(ULONG)) return FALSE;
    ULONG val = 0;
    RtlCopyMemory(&val, info->Data, sizeof(val));
    return (val == 1u) ? TRUE : FALSE;
}

static BOOLEAN ReadDiagnosticSensorCameraOptIn(VOID) {
    static const WCHAR kSvcParams[] =
        L"\\Registry\\Machine\\System\\CurrentControlSet\\Services\\dada_cam_avstream\\Parameters";
    static const WCHAR kValName[] = L"EnableDiagnosticSensorCamera";

    UNICODE_STRING path_us;
    RtlInitUnicodeString(&path_us, kSvcParams);
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, &path_us, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);

    HANDLE key = NULL;
    if (NT_SUCCESS(ZwOpenKey(&key, KEY_READ, &oa))) {
        BOOLEAN enabled = ReadRegistryDwordEqualsOne(key, kValName);
        ZwClose(key);
        return enabled;
    }
    /* The INF and diagnostic tool both use Services/.../Parameters.
     * A stale device instance value must never override a service opt-out. */
    return FALSE;
}

static VOID WriteInterfaceRegString(_In_ HANDLE key, _In_ PCWSTR name, _In_ PCWSTR value) {
    UNICODE_STRING name_us;
    RtlInitUnicodeString(&name_us, name);
    (VOID)ZwSetValueKey(key, &name_us, 0, REG_SZ, (PVOID)value, (ULONG)((wcslen(value) + 1u) * sizeof(WCHAR)));
}

static VOID WriteInterfaceRegDword(_In_ HANDLE key, _In_ PCWSTR name, _In_ ULONG value) {
    UNICODE_STRING name_us;
    RtlInitUnicodeString(&name_us, name);
    (VOID)ZwSetValueKey(key, &name_us, 0, REG_DWORD, &value, sizeof(value));
}

static VOID SyncDiagnosticSensorCameraInterface(_In_ PKSDEVICE device, _Inout_ DADA_AVSTREAM_DEVICE *dev) {
    if (!device || !device->PhysicalDeviceObject || !dev) return;

    if (dev->DiagnosticSensorCameraEnabled) {
        if (dev->SensorCamSymLink.Buffer == NULL) {
            UNICODE_STRING ref_front_us;
            RtlInitUnicodeString(&ref_front_us, L"{8A4F1C04-7D2B-4E9A-B101-444144414304}");
            NTSTATUS st = IoRegisterDeviceInterface(device->PhysicalDeviceObject,
                                                    &DadaCatSensorCam,
                                                    &ref_front_us,
                                                    &dev->SensorCamSymLink);
            if (!NT_SUCCESS(st)) {
                RtlZeroMemory(&dev->SensorCamSymLink, sizeof(dev->SensorCamSymLink));
                return;
            }
        }
        if (dev->SensorCamSymLink.Buffer != NULL) {
            (VOID)IoSetDeviceInterfaceState(&dev->SensorCamSymLink, TRUE);
            HANDLE iface_key = NULL;
            if (NT_SUCCESS(IoOpenDeviceInterfaceRegistryKey(&dev->SensorCamSymLink, KEY_WRITE, &iface_key))) {
                const DADA_CAM_LENS_META *front_meta = GetLensMeta(DADA_CAM_LENS_FRONT);
                static const UCHAR kFrontPld[20] = {
                    0x82u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u,
                    0x61u, 0x01u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u,
                    0x00u, 0x00u, 0x00u, 0x00u
                };
                UNICODE_STRING pld_us;
                RtlInitUnicodeString(&pld_us, L"PhysicalDeviceLocation");
                WriteInterfaceRegString(iface_key, L"CLSID", L"{17CCA71B-ECD7-11D0-B908-00A0C9223196}");
                WriteInterfaceRegString(iface_key, L"FriendlyName", front_meta->FriendlyName);
                WriteInterfaceRegString(iface_key, L"Panel", L"Front");
                WriteInterfaceRegDword(iface_key, L"Rotation", 0u);
                WriteInterfaceRegDword(iface_key, L"FSSensorOrientation", 0u);
                WriteInterfaceRegDword(iface_key, L"SensorCameraMode", 1u);
                (VOID)ZwSetValueKey(iface_key, &pld_us, 0, REG_BINARY, (PVOID)kFrontPld, sizeof(kFrontPld));
                ZwClose(iface_key);
            }
        }
        return;
    }

    if (dev->SensorCamSymLink.Buffer != NULL) {
        (VOID)IoSetDeviceInterfaceState(&dev->SensorCamSymLink, FALSE);
        RtlFreeUnicodeString(&dev->SensorCamSymLink);
        RtlZeroMemory(&dev->SensorCamSymLink, sizeof(dev->SensorCamSymLink));
    }

    PWSTR sym_list = NULL;
    if (NT_SUCCESS(IoGetDeviceInterfaces(&DadaCatSensorCam,
                                        device->PhysicalDeviceObject,
                                        DEVICE_INTERFACE_INCLUDE_NONACTIVE,
                                        &sym_list)) && sym_list) {
        const DADA_CAM_LENS_META *front_meta = GetLensMeta(DADA_CAM_LENS_FRONT);
        for (PWSTR cur = sym_list; *cur != L'\0'; cur += wcslen(cur) + 1) {
            if (ContainsGuidCaseInsensitive(cur, front_meta->RefGuidString)) {
                UNICODE_STRING link_us;
                RtlInitUnicodeString(&link_us, cur);
                (VOID)IoSetDeviceInterfaceState(&link_us, FALSE);
            }
        }
        ExFreePool(sym_list);
    }
}

static const KSFILTER_DESCRIPTOR FilterFront;
static const KSFILTER_DESCRIPTOR FilterFrontDiag;

/* ---- Device PnP / Power Dispatch ---- */

static NTSTATUS DeviceAdd(_In_ PKSDEVICE device) {
    DADA_AVSTREAM_DEVICE *dev = (DADA_AVSTREAM_DEVICE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*dev), DADA_TAG_DEV);
    if (!dev) return STATUS_INSUFFICIENT_RESOURCES;
    RtlZeroMemory(dev, sizeof(*dev));

    dev->KsDevice = device;
    InitializeListHead(&dev->ActivePins);
    KeInitializeMutex(&dev->StreamTransitionMutex, 0);
    KeInitializeMutex(&dev->PinListMutex, 0);
    KeInitializeMutex(&dev->CtrlMutex, 0);
    dev->DiagnosticSensorCameraEnabled = ReadDiagnosticSensorCameraOptIn();

    NTSTATUS status = KsAddItemToObjectBag(device->Bag, dev, NULL);
    if (!NT_SUCCESS(status)) {
        ExFreePoolWithTag(dev, DADA_TAG_DEV);
        return status;
    }

    const KSFILTER_DESCRIPTOR *front_desc = dev->DiagnosticSensorCameraEnabled ? &FilterFrontDiag : &FilterFront;
    status = KsCreateFilterFactory(device->FunctionalDeviceObject,
                                   front_desc,
                                   NULL,
                                   NULL,
                                   0,
                                   NULL,
                                   NULL,
                                   &dev->FrontFilterFactory);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    device->Context = dev;
    return STATUS_SUCCESS;
}

static NTSTATUS DeviceStart(_In_ PKSDEVICE device,
                            _In_ PIRP irp,
                            _In_opt_ PCM_RESOURCE_LIST translated,
                            _In_opt_ PCM_RESOURCE_LIST raw) {
    UNREFERENCED_PARAMETER(irp);
    UNREFERENCED_PARAMETER(translated);
    UNREFERENCED_PARAMETER(raw);
    DADA_AVSTREAM_DEVICE *dev = (DADA_AVSTREAM_DEVICE *)device->Context;
    if (dev) {
        const BOOLEAN want_diag = ReadDiagnosticSensorCameraOptIn();
        if (want_diag != dev->DiagnosticSensorCameraEnabled || dev->FrontFilterFactory == NULL) {
            if (dev->FrontFilterFactory != NULL) {
                (VOID)KsFilterFactorySetDeviceClassesState(dev->FrontFilterFactory, FALSE);
                (VOID)KsDeleteFilterFactory(dev->FrontFilterFactory);
                dev->FrontFilterFactory = NULL;
            }
            dev->DiagnosticSensorCameraEnabled = want_diag;
            const KSFILTER_DESCRIPTOR *front_desc = want_diag ? &FilterFrontDiag : &FilterFront;
            NTSTATUS f_st = KsCreateFilterFactory(device->FunctionalDeviceObject,
                                                  front_desc,
                                                  NULL,
                                                  NULL,
                                                  0,
                                                  NULL,
                                                  NULL,
                                                  &dev->FrontFilterFactory);
            if (!NT_SUCCESS(f_st)) {
                return f_st;
            }
        }
        InterlockedExchange(&dev->Online, 1);
        if (dev->FrontFilterFactory != NULL) {
            (VOID)KsFilterFactorySetDeviceClassesState(dev->FrontFilterFactory, TRUE);
        }
        SyncDiagnosticSensorCameraInterface(device, dev);
    }
    StampAllCameraInterfaces(device);
    return STATUS_SUCCESS;
}

static NTSTATUS DevicePostStart(_In_ PKSDEVICE device) {
    DADA_AVSTREAM_DEVICE *dev = (DADA_AVSTREAM_DEVICE *)device->Context;
    if (dev) {
        if (dev->FrontFilterFactory != NULL) {
            (VOID)KsFilterFactorySetDeviceClassesState(dev->FrontFilterFactory, TRUE);
        }
        SyncDiagnosticSensorCameraInterface(device, dev);
    }
    StampAllCameraInterfaces(device);
    return STATUS_SUCCESS;
}

static VOID DeviceTeardown(_In_ PKSDEVICE device) {
    DADA_AVSTREAM_DEVICE *dev = (DADA_AVSTREAM_DEVICE *)device->Context;
    if (!dev) return;

    InterlockedExchange(&dev->Online, 0);
    if (dev->SensorCamSymLink.Buffer != NULL) {
        (VOID)IoSetDeviceInterfaceState(&dev->SensorCamSymLink, FALSE);
        RtlFreeUnicodeString(&dev->SensorCamSymLink);
        RtlZeroMemory(&dev->SensorCamSymLink, sizeof(dev->SensorCamSymLink));
    }
    CloseAllDevicePinStreams(dev, TRUE);
    if (InterlockedExchange(&dev->HighResTimerRefs, 0) > 0) {
        (VOID)ExSetTimerResolution(0u, FALSE);
    }
    ForceFlashOff(dev);
    DetachDeviceCtrlHandle(dev, TRUE);
}

static VOID DeviceStop(_In_ PKSDEVICE device, _In_ PIRP irp) {
    UNREFERENCED_PARAMETER(irp);
    DeviceTeardown(device);
}

static VOID DeviceSetPower(_In_ PKSDEVICE device,
                           _In_ PIRP irp,
                           _In_ DEVICE_POWER_STATE to,
                           _In_ DEVICE_POWER_STATE from) {
    UNREFERENCED_PARAMETER(irp);
    UNREFERENCED_PARAMETER(from);
    DADA_AVSTREAM_DEVICE *dev = (DADA_AVSTREAM_DEVICE *)device->Context;
    if (!dev) return;

    if (to == PowerDeviceD0) {
        InterlockedExchange(&dev->Online, 1);
    } else {
        InterlockedExchange(&dev->Online, 0);
        CloseAllDevicePinStreams(dev, FALSE);
        ForceFlashOff(dev);
    }
}

/* ---- AVStream Descriptors (4 Distinct Camera Filter Factories) ---- */

#ifdef __clang__
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wmissing-braces"
#endif

DECLARE_SIMPLE_FRAMING_EX(
    PinFramingCapWide,
    STATIC_KSMEMORY_TYPE_KERNEL_NONPAGED,
    KSALLOCATOR_REQUIREMENTF_SYSTEM_MEMORY | KSALLOCATOR_REQUIREMENTF_PREFERENCES_ONLY,
    3,
    0,
    DADA_CAM_MIN_FRAME_BYTES,
    DADA_NV12_SIZE(4096u, 3072u));

DECLARE_SIMPLE_FRAMING_EX(
    PinFramingCapTele3x,
    STATIC_KSMEMORY_TYPE_KERNEL_NONPAGED,
    KSALLOCATOR_REQUIREMENTF_SYSTEM_MEMORY | KSALLOCATOR_REQUIREMENTF_PREFERENCES_ONLY,
    3,
    0,
    DADA_CAM_MIN_FRAME_BYTES,
    DADA_NV12_SIZE(4096u, 3072u));

DECLARE_SIMPLE_FRAMING_EX(
    PinFramingCapUltra,
    STATIC_KSMEMORY_TYPE_KERNEL_NONPAGED,
    KSALLOCATOR_REQUIREMENTF_SYSTEM_MEMORY | KSALLOCATOR_REQUIREMENTF_PREFERENCES_ONLY,
    3,
    0,
    DADA_CAM_MIN_FRAME_BYTES,
    DADA_NV12_SIZE(4080u, 3072u));

DECLARE_SIMPLE_FRAMING_EX(
    PinFramingCapFront,
    STATIC_KSMEMORY_TYPE_KERNEL_NONPAGED,
    KSALLOCATOR_REQUIREMENTF_SYSTEM_MEMORY | KSALLOCATOR_REQUIREMENTF_PREFERENCES_ONLY,
    3,
    0,
    DADA_CAM_MIN_FRAME_BYTES,
    DADA_NV12_SIZE(3840u, 2160u));

DECLARE_SIMPLE_FRAMING_EX(
    PinFramingCapFrontDiag,
    STATIC_KSMEMORY_TYPE_KERNEL_NONPAGED,
    KSALLOCATOR_REQUIREMENTF_SYSTEM_MEMORY | KSALLOCATOR_REQUIREMENTF_PREFERENCES_ONLY,
    3,
    0,
    DADA_L8_SIZE(640u, 480u),
    DADA_NV12_SIZE(3840u, 2160u));

DECLARE_SIMPLE_FRAMING_EX(
    PinFramingStill50Mp,
    STATIC_KSMEMORY_TYPE_KERNEL_NONPAGED,
    KSALLOCATOR_REQUIREMENTF_SYSTEM_MEMORY | KSALLOCATOR_REQUIREMENTF_PREFERENCES_ONLY,
    1,
    0,
    DADA_CAM_MIN_FRAME_BYTES,
    DADA_CAM_MAX_FRAME_BYTES);

DECLARE_SIMPLE_FRAMING_EX(
    PinFramingStillUltra,
    STATIC_KSMEMORY_TYPE_KERNEL_NONPAGED,
    KSALLOCATOR_REQUIREMENTF_SYSTEM_MEMORY | KSALLOCATOR_REQUIREMENTF_PREFERENCES_ONLY,
    1,
    0,
    DADA_CAM_MIN_FRAME_BYTES,
    DADA_NV12_SIZE(8160u, 6144u));

DECLARE_SIMPLE_FRAMING_EX(
    PinFramingStillFront,
    STATIC_KSMEMORY_TYPE_KERNEL_NONPAGED,
    KSALLOCATOR_REQUIREMENTF_SYSTEM_MEMORY | KSALLOCATOR_REQUIREMENTF_PREFERENCES_ONLY,
    1,
    0,
    DADA_CAM_MIN_FRAME_BYTES,
    DADA_NV12_SIZE(6528u, 4896u));

static const KSPIN_DISPATCH PinDispatch = {
    PinCreate,
    PinClose,
    PinProcess,
    PinReset,
    PinSetFormat,
    PinState,
    NULL,
    NULL,
    NULL,
    NULL,
};

#define DEFINE_DADA_CAMERA_PINS(var_name, cap_ranges, cap_framing, still_ranges, still_framing) \
    static const KSPIN_DESCRIPTOR_EX var_name[DADA_CAM_PIN_COUNT] = { \
        { \
            &PinDispatch, \
            NULL, \
            { \
                0, NULL, \
                0, NULL, \
                RTL_NUMBER_OF(cap_ranges), \
                (cap_ranges), \
                KSPIN_DATAFLOW_OUT, \
                KSPIN_COMMUNICATION_BOTH, \
                &PINNAME_VIDEO_CAPTURE, \
                NULL, \
                0, \
            }, \
            KSPIN_FLAG_PROCESS_IN_RUN_STATE_ONLY | KSPIN_FLAG_ASYNCHRONOUS_PROCESSING, \
            1, \
            0, \
            &(cap_framing), \
            PinIntersect, \
        }, \
        { \
            &PinDispatch, \
            NULL, \
            { \
                0, NULL, \
                0, NULL, \
                RTL_NUMBER_OF(still_ranges), \
                (still_ranges), \
                KSPIN_DATAFLOW_OUT, \
                KSPIN_COMMUNICATION_BOTH, \
                &DadaPinNameVideoStill, \
                NULL, \
                0, \
            }, \
            KSPIN_FLAG_PROCESS_IN_RUN_STATE_ONLY | KSPIN_FLAG_ASYNCHRONOUS_PROCESSING, \
            1, \
            0, \
            &(still_framing), \
            PinIntersect, \
        }, \
    }

DEFINE_DADA_CAMERA_PINS(CameraPinsWide,      PinCaptureRangesWide,      PinFramingCapWide,      PinStillRangesWide,   PinFramingStill50Mp);
DEFINE_DADA_CAMERA_PINS(CameraPinsTele3x,    PinCaptureRangesTele3x,    PinFramingCapTele3x,    PinStillRangesTele3x, PinFramingStill50Mp);
DEFINE_DADA_CAMERA_PINS(CameraPinsUltra,     PinCaptureRangesUltra,     PinFramingCapUltra,     PinStillRangesUltra,  PinFramingStillUltra);
DEFINE_DADA_CAMERA_PINS(CameraPinsFront,     PinCaptureRangesFront,     PinFramingCapFront,     PinStillRangesFront,  PinFramingStillFront);
DEFINE_DADA_CAMERA_PINS(CameraPinsFrontDiag, PinCaptureRangesFrontDiag, PinFramingCapFrontDiag, PinStillRangesFront,  PinFramingStillFront);

static const KSFILTER_DISPATCH FilterDispatch = {
    FilterCreate,
    FilterClose,
    NULL,
    NULL,
};

#define DEFINE_DADA_CAMERA_FILTER_EX(var_name, auto_table, ref_guid, pins, cats) \
    static const KSFILTER_DESCRIPTOR var_name = { \
        &FilterDispatch, \
        &(auto_table), \
        KSFILTER_DESCRIPTOR_VERSION, \
        KSFILTER_FLAG_PRIORITIZE_REFERENCEGUID, \
        &(ref_guid), \
        RTL_NUMBER_OF(pins), \
        sizeof((pins)[0]), \
        (pins), \
        RTL_NUMBER_OF(cats), \
        (cats), \
        0, \
        sizeof(KSNODE_DESCRIPTOR), \
        NULL, \
        0, \
        NULL, \
        NULL, \
    }

DEFINE_DADA_CAMERA_FILTER_EX(FilterWide,      FilterAutomationTable,     DadaCamRefWide,   CameraPinsWide,      DadaCategories);
DEFINE_DADA_CAMERA_FILTER_EX(FilterTele3x,    FilterAutomationTable,     DadaCamRefTele3x, CameraPinsTele3x,    DadaCategories);
DEFINE_DADA_CAMERA_FILTER_EX(FilterUltra,     FilterAutomationTable,     DadaCamRefUltra,  CameraPinsUltra,     DadaCategories);
DEFINE_DADA_CAMERA_FILTER_EX(FilterFront,     FilterAutomationTable,     DadaCamRefFront,  CameraPinsFront,     DadaCategories);
DEFINE_DADA_CAMERA_FILTER_EX(FilterFrontDiag, FilterAutomationTableDiag, DadaCamRefFront,  CameraPinsFrontDiag, DadaCategoriesDiag);

/* Front filter factory is created dynamically in DeviceAdd based on EnableDiagnosticSensorCamera (default OFF) */
static const KSFILTER_DESCRIPTOR *const CameraFilters[] = {
    &FilterWide,
    &FilterTele3x,
    &FilterUltra,
};

static const KSDEVICE_DISPATCH DeviceDispatch = {
    DeviceAdd,
    DeviceStart,
    DevicePostStart,
    NULL,
    NULL,
    DeviceStop,
    NULL,
    NULL,
    DeviceStop,
    NULL,
    DeviceStop,
    NULL,
    DeviceSetPower,
    NULL,
};

static const KSDEVICE_DESCRIPTOR DeviceDescriptor = {
    &DeviceDispatch,
    RTL_NUMBER_OF(CameraFilters),
    CameraFilters,
    KSDEVICE_DESCRIPTOR_VERSION_2,
    0,
};

#ifdef __clang__
#pragma clang diagnostic pop
#endif

NTSTATUS DriverEntry(_In_ PDRIVER_OBJECT driver_object, _In_ PUNICODE_STRING registry_path) {
    gDriverObject = driver_object;
    return KsInitializeDriver(driver_object, registry_path, &DeviceDescriptor);
}

__declspec(safebuffers) NTSTATUS DadaCamEntry(_In_ PDRIVER_OBJECT driver_object, _In_ PUNICODE_STRING registry_path) {
    __security_init_cookie();
    return DriverEntry(driver_object, registry_path);
}

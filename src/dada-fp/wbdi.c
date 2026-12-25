/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * WBDI (Windows Biometric Driver Interface) device interface & race-free
 * cancelable capture queue for dada_fp.sys (GUID_DEVINTERFACE_BIOMETRIC_READER).
 */
#include <initguid.h>
#include "dada_fp.h"

static NTSTATUS CompleteWbdiPayload(WDFREQUEST Request, const VOID *Data, size_t Size) {
    PVOID output = NULL;
    size_t length = 0;
    NTSTATUS st = WdfRequestRetrieveOutputBuffer(Request, sizeof(ULONG), &output, &length);
    if (!NT_SUCCESS(st)) {
        return st;
    }
    size_t written = 0;
    int rc = FpWbdiPackOutput(output, length, Data, Size, &written);
    if (rc == FP_WBDI_PROBE_SIZE || rc == FP_WBDI_OK) {
        WdfRequestCompleteWithInformation(Request, STATUS_SUCCESS, written);
        return STATUS_PENDING;
    }
    return STATUS_BUFFER_TOO_SMALL;
}

static VOID CompleteCaptureRequest(
    const FP_WBDI_CAPTURE_PARAMETERS *Params,
    WDFREQUEST Request,
    HRESULT WinBioHr,
    ULONG SensorStatus,
    ULONG RejectDetail,
    const UCHAR *VendorData,
    size_t VendorLen)
{
    UCHAR purpose = Params ? Params->Purpose : FP_WINBIO_PURPOSE_IDENTIFY;
    UCHAR flags = Params ? Params->Flags : FP_WINBIO_DATA_FLAG_PROCESSED;
    size_t needed = 0;
    (VOID)FpWbdiBuildCaptureVendorBir(NULL, 0u, WinBioHr, SensorStatus, RejectDetail,
                                      purpose, flags, (WinBioHr == FP_WINBIO_S_OK) ? 80 : -1,
                                      VendorData, VendorLen, &needed);

    PVOID out_buf = NULL;
    size_t out_cap = 0;
    NTSTATUS st = WdfRequestRetrieveOutputBuffer(Request, sizeof(ULONG), &out_buf, &out_cap);
    if (!NT_SUCCESS(st)) {
        WdfRequestComplete(Request, st);
        return;
    }
    if (out_cap < needed) {
        *(PULONG)out_buf = (ULONG)needed;
        WdfRequestCompleteWithInformation(Request, STATUS_SUCCESS, sizeof(ULONG));
        return;
    }

    UCHAR *tmp = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, needed, DADA_FP_POOL_TAG);
    if (!tmp) {
        WdfRequestComplete(Request, STATUS_INSUFFICIENT_RESOURCES);
        return;
    }
    int rc = FpWbdiBuildCaptureVendorBir(tmp, needed, WinBioHr, SensorStatus, RejectDetail,
                                         purpose, flags, (WinBioHr == FP_WINBIO_S_OK) ? 80 : -1,
                                         VendorData, VendorLen, &needed);
    if (rc != FP_WBDI_OK) {
        ExFreePoolWithTag(tmp, DADA_FP_POOL_TAG);
        WdfRequestComplete(Request, STATUS_INVALID_PARAMETER);
        return;
    }

    RtlCopyMemory(out_buf, tmp, needed);
    ExFreePoolWithTag(tmp, DADA_FP_POOL_TAG);
    WdfRequestCompleteWithInformation(Request, STATUS_SUCCESS, needed);
}

NTSTATUS DadaFpWbdiInit(WDFDEVICE Device, DADA_FP_CONTEXT *Ctx) {
    UNREFERENCED_PARAMETER(Ctx);
    return WdfDeviceCreateDeviceInterface(Device, &GUID_DEVINTERFACE_BIOMETRIC_READER, NULL);
}

VOID DadaFpWbdiCancelOnQueue(WDFQUEUE Queue, WDFREQUEST Request) {
    DADA_FP_CONTEXT *ctx = DadaFpContext(WdfIoQueueGetDevice(Queue));
    WdfWaitLockAcquire(ctx->StateLock, NULL);
    (VOID)FpStateCancelCapture(&ctx->Sm, ctx->ActiveCaptureId);
    ctx->ActiveCaptureId = 0ULL;
    ctx->HaveActiveParams = FALSE;
    WdfWaitLockRelease(ctx->StateLock);
    WdfRequestComplete(Request, STATUS_CANCELLED);
}

VOID DadaFpWbdiAbortAll(DADA_FP_CONTEXT *Ctx, HRESULT WinBioHr, NTSTATUS NtSt) {
    for (;;) {
        WDFREQUEST drained[16];
        ULONG count = 0u;

        WdfWaitLockAcquire(Ctx->StateLock, NULL);
        FpStateReset(&Ctx->Sm);
        Ctx->ActiveCaptureId = 0ULL;
        Ctx->HaveActiveParams = FALSE;
        while (count < 16u) {
            WDFREQUEST req = NULL;
            if (!NT_SUCCESS(WdfIoQueueRetrieveNextRequest(Ctx->CaptureQueue, &req))) {
                break;
            }
            drained[count++] = req;
        }
        WdfWaitLockRelease(Ctx->StateLock);

        for (ULONG i = 0u; i < count; i++) {
            if (NT_SUCCESS(NtSt)) {
                CompleteCaptureRequest(NULL, drained[i], WinBioHr, WINBIO_SENSOR_STATUS_UNKNOWN, 0u, NULL, 0u);
            } else {
                WdfRequestComplete(drained[i], NtSt);
            }
        }
        if (count < 16u) break;
    }
}

VOID DadaFpWbdiWorkerTick(DADA_FP_CONTEXT *Ctx) {
    if (InterlockedCompareExchange(&Ctx->Stopping, 0, 0) != 0) return;

    WDFREQUEST req = NULL;
    FP_FINGER_EVENT fev;
    RtlZeroMemory(&fev, sizeof(fev));
    BOOLEAN have_finger = FALSE;
    UINT64 cap_id = 0ULL;
    FP_WBDI_CAPTURE_PARAMETERS params_copy;
    RtlZeroMemory(&params_copy, sizeof(params_copy));
    BOOLEAN have_params = FALSE;

    WdfWaitLockAcquire(Ctx->StateLock, NULL);
    if (!NT_SUCCESS(WdfIoQueueRetrieveNextRequest(Ctx->CaptureQueue, &req))) {
        WdfWaitLockRelease(Ctx->StateLock);
        return;
    }

    if (Ctx->Sm.capture != FP_CAP_ARMED || Ctx->ActiveCaptureId == 0ULL) {
        WdfWaitLockRelease(Ctx->StateLock);
        WdfRequestComplete(req, STATUS_CANCELLED);
        return;
    }

    if (FpStatePopFinger(&Ctx->Sm, &fev) == FP_STATE_OK && fev.state != 0u) {
        have_finger = TRUE;
    } else {
        /* Poll GPIO 85 qbt_ipc input pin level */
        ULONG g76 = 0, g111 = 0, g85 = 0, g85_intr = 0;
        FpHwReadPins(&Ctx->Hw, &g76, &g111, &g85, &g85_intr);
        if (g85 != 0u) {
            have_finger = TRUE;
        }
    }

    if (!have_finger) {
        /* Re-queue waiting capture request under StateLock; WDF handles cancellation while queued */
        NTSTATUS fwd = WdfRequestForwardToIoQueue(req, Ctx->CaptureQueue);
        if (!NT_SUCCESS(fwd)) {
            FpStateReset(&Ctx->Sm);
            Ctx->ActiveCaptureId = 0ULL;
            Ctx->HaveActiveParams = FALSE;
            WdfWaitLockRelease(Ctx->StateLock);
            WdfRequestComplete(req, fwd);
            return;
        }
        WdfWaitLockRelease(Ctx->StateLock);
        return;
    }

    cap_id = Ctx->ActiveCaptureId;
    int bp_rc = FpStateBeginProcessing(&Ctx->Sm, cap_id);
    if (bp_rc != FP_STATE_OK) {
        WdfWaitLockRelease(Ctx->StateLock);
        WdfRequestComplete(req, STATUS_CANCELLED);
        return;
    }
    params_copy = Ctx->ActiveCaptureParams;
    have_params = Ctx->HaveActiveParams;
    WdfWaitLockRelease(Ctx->StateLock);

    /* Finger event arrived: complete with vendor payload (or QTEE identify result if TA loaded) */
    UCHAR vendor_blk[32];
    RtlZeroMemory(vendor_blk, sizeof(vendor_blk));
    RtlCopyMemory(vendor_blk, &fev.state, sizeof(fev.state));
    RtlCopyMemory(vendor_blk + 4u, &fev.x, sizeof(fev.x));
    RtlCopyMemory(vendor_blk + 8u, &fev.y, sizeof(fev.y));
    RtlCopyMemory(vendor_blk + 12u, &fev.id, sizeof(fev.id));

    WdfWaitLockAcquire(Ctx->StateLock, NULL);
    BOOLEAN match = (Ctx->ActiveCaptureId == cap_id && cap_id != 0ULL);
    int st_rc = match ? FpStateCompleteCapture(&Ctx->Sm, cap_id) : FP_STATE_ERR_CANCELED;
    if (match && st_rc == FP_STATE_OK) {
        Ctx->ActiveCaptureId = 0ULL;
        Ctx->HaveActiveParams = FALSE;
        WdfWaitLockRelease(Ctx->StateLock);
        CompleteCaptureRequest(have_params ? &params_copy : NULL, req, WINBIO_S_OK,
                               WINBIO_SENSOR_ACCEPT, 0u, vendor_blk, sizeof(vendor_blk));
        return;
    }
    WdfWaitLockRelease(Ctx->StateLock);
    WdfRequestComplete(req, STATUS_CANCELLED);
}

VOID DadaFpWbdiIoctl(
    WDFQUEUE Queue,
    WDFREQUEST Request,
    size_t OutLen,
    size_t InLen,
    ULONG Code)
{
    UNREFERENCED_PARAMETER(OutLen);
    DADA_FP_CONTEXT *ctx = DadaFpContext(WdfIoQueueGetDevice(Queue));
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;

    if (Code != IOCTL_BIOMETRIC_CAPTURE_DATA &&
        Code != IOCTL_BIOMETRIC_UPDATE_FIRMWARE &&
        InLen != 0u) {
        WdfRequestComplete(Request, STATUS_INVALID_PARAMETER);
        return;
    }

    switch (Code) {
    case IOCTL_BIOMETRIC_GET_ATTRIBUTES: {
        FP_WBDI_SENSOR_ATTRIBUTES *attrs = (FP_WBDI_SENSOR_ATTRIBUTES *)
            ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*attrs), DADA_FP_POOL_TAG);
        if (!attrs) {
            status = STATUS_INSUFFICIENT_RESOURCES;
            break;
        }
        CHAR serial_ascii[32];
        RtlZeroMemory(serial_ascii, sizeof(serial_ascii));
        WdfWaitLockAcquire(ctx->StateLock, NULL);
        if (ctx->UidValid) {
            RtlCopyMemory(serial_ascii, ctx->Uid, sizeof(serial_ascii) - 1u);
        }
        WdfWaitLockRelease(ctx->StateLock);
        FpWbdiBuildAttributes(attrs, serial_ascii[0] ? serial_ascii : NULL, 15u, 3u, WINBIO_CAPABILITY_SENSOR);
        status = CompleteWbdiPayload(Request, attrs, sizeof(*attrs));
        ExFreePoolWithTag(attrs, DADA_FP_POOL_TAG);
        break;
    }
    case IOCTL_BIOMETRIC_RESET: {
        DadaFpWbdiAbortAll(ctx, WINBIO_E_CANCELED, STATUS_SUCCESS);
        FP_WBDI_BLANK_PAYLOAD blank;
        FpWbdiBuildBlank(&blank, WINBIO_S_OK);
        status = CompleteWbdiPayload(Request, &blank, sizeof(blank));
        break;
    }
    case IOCTL_BIOMETRIC_CALIBRATE: {
        FP_WBDI_CALIBRATION_INFO cal;
        FpWbdiBuildCalibration(&cal, WINBIO_S_OK);
        status = CompleteWbdiPayload(Request, &cal, sizeof(cal));
        break;
    }
    case IOCTL_BIOMETRIC_GET_SENSOR_STATUS: {
        FP_WBDI_DIAGNOSTICS diag;
        ULONG sstatus = WINBIO_SENSOR_READY;
        WdfWaitLockAcquire(ctx->StateLock, NULL);
        if (ctx->Sm.power == FP_PWR_FAULT) {
            sstatus = WINBIO_SENSOR_FAILURE;
        } else if (ctx->Sm.capture == FP_CAP_ARMED || ctx->Sm.capture == FP_CAP_IN_PROGRESS) {
            sstatus = WINBIO_SENSOR_BUSY;
        }
        WdfWaitLockRelease(ctx->StateLock);
        FpWbdiBuildDiagnostics(&diag, WINBIO_S_OK, sstatus);
        status = CompleteWbdiPayload(Request, &diag, sizeof(diag));
        break;
    }
    case IOCTL_BIOMETRIC_CAPTURE_DATA: {
        PVOID in_buf = NULL;
        size_t actual_in = 0;
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(FP_WBDI_CAPTURE_PARAMETERS), &in_buf, &actual_in);
        if (!NT_SUCCESS(status)) break;

        int32_t param_hr = FP_WINBIO_S_OK;
        if (FpWbdiValidateCaptureParams(in_buf, InLen, &param_hr) != FP_WBDI_OK) {
            if (param_hr == FP_WINBIO_S_OK) {
                status = STATUS_INVALID_PARAMETER;
                break;
            }
            CompleteCaptureRequest(NULL, Request, param_hr, WINBIO_SENSOR_REJECT, 0u, NULL, 0u);
            return;
        }

        /* Support two-step output buffer size probe immediately if caller passed tiny buffer */
        PVOID out_probe = NULL;
        size_t out_cap = 0;
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(ULONG), &out_probe, &out_cap);
        if (!NT_SUCCESS(status)) break;
        size_t min_cap_bytes = 0;
        (VOID)FpWbdiBuildCaptureVendorBir(NULL, 0u, WINBIO_S_OK, WINBIO_SENSOR_ACCEPT, 0u,
                                          FP_WINBIO_PURPOSE_IDENTIFY, FP_WINBIO_DATA_FLAG_PROCESSED,
                                          80, NULL, 32u, &min_cap_bytes);
        if (out_cap < min_cap_bytes) {
            *(PULONG)out_probe = (ULONG)min_cap_bytes;
            WdfRequestCompleteWithInformation(Request, STATUS_SUCCESS, sizeof(ULONG));
            return;
        }

        WdfWaitLockAcquire(ctx->StateLock, NULL);
        UINT64 cid = 0ULL;
        int rc = FpStateStartCapture(&ctx->Sm, &cid);
        if (rc == FP_STATE_OK) {
            ctx->ActiveCaptureId = cid;
            RtlCopyMemory(&ctx->ActiveCaptureParams, in_buf, sizeof(ctx->ActiveCaptureParams));
            ctx->HaveActiveParams = TRUE;
            status = WdfRequestForwardToIoQueue(Request, ctx->CaptureQueue);
            if (!NT_SUCCESS(status)) {
                FpStateReset(&ctx->Sm);
                ctx->ActiveCaptureId = 0ULL;
                ctx->HaveActiveParams = FALSE;
            }
        }
        WdfWaitLockRelease(ctx->StateLock);

        if (rc == FP_STATE_ERR_BUSY) {
            CompleteCaptureRequest((const FP_WBDI_CAPTURE_PARAMETERS *)in_buf, Request,
                                   WINBIO_E_DATA_COLLECTION_IN_PROGRESS, WINBIO_SENSOR_BUSY, 0u, NULL, 0u);
            return;
        }
        if (rc != FP_STATE_OK) {
            CompleteCaptureRequest((const FP_WBDI_CAPTURE_PARAMETERS *)in_buf, Request,
                                   WINBIO_E_INVALID_DEVICE_STATE, WINBIO_SENSOR_FAILURE, 0u, NULL, 0u);
            return;
        }
        if (!NT_SUCCESS(status)) {
            break;
        }
        KeSetEvent(&ctx->WorkerWake, IO_NO_INCREMENT, FALSE);
        return;
    }
    case IOCTL_BIOMETRIC_UPDATE_FIRMWARE: {
        FP_WBDI_BLANK_PAYLOAD blank;
        FpWbdiBuildBlank(&blank, (int32_t)E_NOTIMPL);
        status = CompleteWbdiPayload(Request, &blank, sizeof(blank));
        break;
    }
    case IOCTL_BIOMETRIC_GET_SUPPORTED_ALGORITHMS: {
        WINBIO_SUPPORTED_ALGORITHMS alg;
        RtlZeroMemory(&alg, sizeof(alg));
        alg.PayloadSize = sizeof(alg);
        alg.WinBioHresult = E_NOTIMPL;
        status = CompleteWbdiPayload(Request, &alg, sizeof(alg));
        break;
    }
    default:
        status = STATUS_INVALID_DEVICE_REQUEST;
        break;
    }

    if (status != STATUS_PENDING) {
        WdfRequestComplete(Request, status);
    }
}

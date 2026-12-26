/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * KMDF 1.33 function driver for ROOT\DADAFP (Xiaomi 15 fingerprint stack):
 *  - GUID_DEVINTERFACE_BIOMETRIC_READER (WBDI)
 *  - \Device\DadaFpDiag / \DosDevices\DadaFpDiag (diagnostic IOCTLs 0x800..0x80D)
 */
#include "dada_fp.h"

DRIVER_INITIALIZE DriverEntry;
DRIVER_INITIALIZE DadaFpEntry;
DRIVER_INITIALIZE FxDriverEntry;
void __security_init_cookie(void);

static EVT_WDF_DRIVER_DEVICE_ADD DadaFpEvtDeviceAdd;
static EVT_WDF_DEVICE_PREPARE_HARDWARE DadaFpPrepareHardware;
static EVT_WDF_DEVICE_RELEASE_HARDWARE DadaFpReleaseHardware;
static EVT_WDF_DEVICE_D0_ENTRY DadaFpD0Entry;
static EVT_WDF_DEVICE_D0_EXIT DadaFpD0Exit;
static EVT_WDF_OBJECT_CONTEXT_CLEANUP DadaFpDeviceCleanup;
static EVT_WDF_OBJECT_CONTEXT_CLEANUP DadaFpCtrlCleanup;

static VOID DadaFpWorkerThread(PVOID Context) {
    DADA_FP_CONTEXT *ctx = (DADA_FP_CONTEXT *)Context;
    while (InterlockedCompareExchange(&ctx->Stopping, 0, 0) == 0) {
        DadaFpWbdiWorkerTick(ctx);

        LARGE_INTEGER wait;
        BOOLEAN active = FALSE;
        WdfWaitLockAcquire(ctx->StateLock, NULL);
        active = (ctx->Sm.capture == FP_CAP_ARMED || ctx->Sm.capture == FP_CAP_IN_PROGRESS);
        WdfWaitLockRelease(ctx->StateLock);
        wait.QuadPart = active ? -50000LL : -500000LL; /* 5 ms active / 50 ms idle */
        KeWaitForSingleObject(&ctx->WorkerWake, Executive, KernelMode, FALSE, &wait);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static NTSTATUS RunQfpTransaction(
    DADA_FP_CONTEXT *Ctx,
    const UCHAR *ReqBuf,
    ULONG ReqLen,
    UCHAR *RspBuf,
    ULONG RspLen,
    LONG *ScmRetOut,
    LONG *QteeResOut)
{
    UNREFERENCED_PARAMETER(Ctx);
    return DadaFpQteeSendCmd(ReqBuf, ReqLen, RspBuf, RspLen, ScmRetOut, QteeResOut);
}

VOID DadaFpDiagIoctl(
    WDFQUEUE Queue,
    WDFREQUEST Request,
    size_t OutLen,
    size_t InLen,
    ULONG Code)
{
    DADA_FP_CONTEXT *ctx = DadaFpContext(DadaFpCtrlContext(WdfIoQueueGetDevice(Queue))->Parent);
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    size_t info = 0u;

    switch (Code) {
    case DADA_FP_DIAG_SNAPSHOT_IOCTL: {
        DADA_FP_SNAPSHOT *snap = NULL;
        if (OutLen < sizeof(*snap)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*snap), (PVOID *)&snap, NULL);
        if (NT_SUCCESS(status)) {
            RtlZeroMemory(snap, sizeof(*snap));
            snap->Size = sizeof(*snap);
            snap->AbiVersion = DADA_FP_ABI_VERSION;

            WdfWaitLockAcquire(ctx->StateLock, NULL);
            snap->PowerState = (df_u32)ctx->Sm.power;
            snap->QteeState = (df_u32)ctx->Sm.qtee;
            snap->CaptureState = (df_u32)ctx->Sm.capture;
            snap->FingerQueueDepth = ctx->Sm.q_count;
            snap->PendingCaptures = (ctx->ActiveCaptureId != 0ULL) ? 1u : 0u;
            snap->ChipId = ctx->ChipIdValid ? ctx->ChipId : 0u;
            if (ctx->UidValid) {
                RtlCopyMemory(snap->Uid, ctx->Uid, sizeof(snap->Uid));
            }
            ULONG g76 = 0, g111 = 0, g85 = 0, g85_intr = 0;
            FpHwReadPins(&ctx->Hw, &g76, &g111, &g85, &g85_intr);
            snap->Gpio76Out = g76;
            snap->Gpio111Out = g111;
            snap->Gpio85In = g85;
            snap->Gpio85IntrStatus = g85_intr;
            WdfWaitLockRelease(ctx->StateLock);

            DadaFpQteeFillSnapshot(snap);
            info = sizeof(*snap);
        }
        break;
    }
    case DADA_FP_DIAG_POWER_IOCTL: {
        DADA_FP_POWER_REQ *req = NULL;
        DADA_FP_POWER_REP *rep = NULL;
        if (InLen < sizeof(*req) || OutLen < sizeof(*rep)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(*req), (PVOID *)&req, NULL);
        if (!NT_SUCCESS(status)) break;
        DADA_FP_POWER_REQ local_req = *req;
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*rep), (PVOID *)&rep, NULL);
        if (!NT_SUCCESS(status)) break;

        RtlZeroMemory(rep, sizeof(*rep));
        LONG ldo_st = 0;
        NTSTATUS hw_st = STATUS_SUCCESS;
        WdfWaitLockAcquire(ctx->StateLock, NULL);
        if (local_req.Intr2Mode != 0u) {
            hw_st = FpHwSetIntr2(&ctx->Hw, local_req.Intr2Mode == 2u);
        } else if (local_req.PowerCycle) {
            hw_st = FpHwPowerCycle(&ctx->Hw, &ldo_st);
            FpStateSetPower(&ctx->Sm, NT_SUCCESS(hw_st) ? FP_PWR_ON : FP_PWR_FAULT);
        } else if (local_req.ResetPulse) {
            hw_st = FpHwResetPulse(&ctx->Hw);
        } else if (local_req.Enable) {
            hw_st = FpHwPowerOn(&ctx->Hw, &ldo_st);
            FpStateSetPower(&ctx->Sm, NT_SUCCESS(hw_st) ? FP_PWR_ON : FP_PWR_FAULT);
        } else {
            hw_st = FpHwPowerOff(&ctx->Hw, &ldo_st);
            FpStateSetPower(&ctx->Sm, FP_PWR_OFF);
        }
        ULONG g76 = 0, g111 = 0, g85 = 0, g85_intr = 0;
        FpHwReadPins(&ctx->Hw, &g76, &g111, &g85, &g85_intr);
        WdfWaitLockRelease(ctx->StateLock);

        rep->NtStatus = (df_i32)hw_st;
        rep->Ldob9Status = (df_i32)ldo_st;
        rep->Gpio76Out = g76;
        rep->Gpio111Out = g111;
        info = sizeof(*rep);
        status = STATUS_SUCCESS;
        break;
    }
    case DADA_FP_DIAG_QTEE_INIT_IOCTL: {
        DADA_FP_QTEE_INFO *rep = NULL;
        if (OutLen < sizeof(*rep)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*rep), (PVOID *)&rep, NULL);
        if (NT_SUCCESS(status)) {
            NTSTATUS qst = DadaFpQteeInit(rep);
            if (NT_SUCCESS(qst)) {
                WdfWaitLockAcquire(ctx->StateLock, NULL);
                if (ctx->Sm.qtee < FP_QTEE_READY) FpStateSetQtee(&ctx->Sm, FP_QTEE_READY);
                WdfWaitLockRelease(ctx->StateLock);
            }
            info = sizeof(*rep);
            status = STATUS_SUCCESS;
        }
        break;
    }
    case DADA_FP_DIAG_LOAD_TA_IOCTL: {
        DADA_FP_LOAD_TA_REQ *req = NULL;
        DADA_FP_LOAD_TA_REP *rep = NULL;
        size_t hdr_off = FIELD_OFFSET(DADA_FP_LOAD_TA_REQ, ElfData);
        if (InLen < hdr_off || OutLen < sizeof(*rep)) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        status = WdfRequestRetrieveInputBuffer(Request, InLen, (PVOID *)&req, NULL);
        if (!NT_SUCCESS(status)) break;
        if (req->ElfSize > DADA_FP_MAX_TA_ELF_SIZE || InLen - hdr_off < req->ElfSize) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }

        CHAR name_copy[32];
        RtlCopyMemory(name_copy, req->Name, sizeof(name_copy));
        name_copy[31] = '\0';
        ULONG elf_sz = req->ElfSize;
        UCHAR *elf_copy = NULL;
        if (elf_sz > 0u) {
            elf_copy = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, elf_sz, DADA_FP_POOL_TAG);
            if (!elf_copy) {
                status = STATUS_INSUFFICIENT_RESOURCES;
                break;
            }
            RtlCopyMemory(elf_copy, req->ElfData, elf_sz);
        }

        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*rep), (PVOID *)&rep, NULL);
        if (NT_SUCCESS(status)) {
            NTSTATUS lst = DadaFpQteeLoadTa(name_copy, elf_copy, elf_sz, rep);
            if (NT_SUCCESS(lst)) {
                WdfWaitLockAcquire(ctx->StateLock, NULL);
                FpStateSetQtee(&ctx->Sm, FP_QTEE_TA_LOADED);
                WdfWaitLockRelease(ctx->StateLock);
            }
            info = sizeof(*rep);
            status = STATUS_SUCCESS;
        }
        if (elf_copy) ExFreePoolWithTag(elf_copy, DADA_FP_POOL_TAG);
        break;
    }
    case DADA_FP_DIAG_SEND_CMD_IOCTL: {
        DADA_FP_SEND_CMD_REQ *req = NULL;
        DADA_FP_SEND_CMD_REP *rep = NULL;
        size_t req_hdr = FIELD_OFFSET(DADA_FP_SEND_CMD_REQ, Data);
        size_t rep_hdr = FIELD_OFFSET(DADA_FP_SEND_CMD_REP, Data);
        if (InLen < req_hdr || OutLen < rep_hdr) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        status = WdfRequestRetrieveInputBuffer(Request, InLen, (PVOID *)&req, NULL);
        if (!NT_SUCCESS(status)) break;
        ULONG req_len = req->ReqLen;
        ULONG rsp_len = req->RspLen;
        if (req_len == 0u || rsp_len == 0u ||
            req_len > DADA_FP_MAX_QFP_CMD_SIZE || rsp_len > DADA_FP_MAX_QFP_CMD_SIZE ||
            InLen - req_hdr < req_len || OutLen - rep_hdr < rsp_len) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        UCHAR *req_buf = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, req_len, DADA_FP_POOL_TAG);
        UCHAR *rsp_buf = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, rsp_len, DADA_FP_POOL_TAG);
        if (!req_buf || !rsp_buf) {
            if (req_buf) ExFreePoolWithTag(req_buf, DADA_FP_POOL_TAG);
            if (rsp_buf) ExFreePoolWithTag(rsp_buf, DADA_FP_POOL_TAG);
            status = STATUS_INSUFFICIENT_RESOURCES;
            break;
        }
        RtlCopyMemory(req_buf, req->Data, req_len);
        RtlZeroMemory(rsp_buf, rsp_len);

        LONG scm_ret = 0, qtee_res = 0;
        NTSTATUS cst = RunQfpTransaction(ctx, req_buf, req_len, rsp_buf, rsp_len, &scm_ret, &qtee_res);

        status = WdfRequestRetrieveOutputBuffer(Request, rep_hdr + rsp_len, (PVOID *)&rep, NULL);
        if (NT_SUCCESS(status)) {
            RtlZeroMemory(rep, rep_hdr);
            rep->NtStatus = (df_i32)cst;
            rep->ScmRet = (df_i32)scm_ret;
            rep->QteeResult = (df_i32)qtee_res;
            rep->ReqLen = req_len;
            rep->RspLen = rsp_len;
            RtlCopyMemory(rep->Data, rsp_buf, rsp_len);
            info = rep_hdr + rsp_len;
            status = STATUS_SUCCESS;
        }
        ExFreePoolWithTag(req_buf, DADA_FP_POOL_TAG);
        ExFreePoolWithTag(rsp_buf, DADA_FP_POOL_TAG);
        break;
    }
    case DADA_FP_DIAG_PROBE_ID_IOCTL: {
        DADA_FP_PROBE_ID_REP *rep = NULL;
        if (OutLen < sizeof(*rep)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        UCHAR req_buf[FP_QFP_SENSOR_ID_REQ_SIZE];
        UCHAR rsp_buf[FP_QFP_SENSOR_ID_RSP_SIZE];
        RtlZeroMemory(rsp_buf, sizeof(rsp_buf));
        FpProtoBuildSensorIdProbe(req_buf, sizeof(req_buf));

        LONG scm_ret = 0, qtee_res = 0;
        NTSTATUS cst = RunQfpTransaction(ctx, req_buf, sizeof(req_buf), rsp_buf, sizeof(rsp_buf), &scm_ret, &qtee_res);

        uint64_t chip_id = 0ULL;
        if (NT_SUCCESS(cst) && qtee_res == 0) {
            (VOID)FpProtoParseSensorIdProbe(rsp_buf, sizeof(rsp_buf), &chip_id);
            WdfWaitLockAcquire(ctx->StateLock, NULL);
            ctx->ChipId = (ULONG)chip_id;
            ctx->ChipIdValid = TRUE;
            WdfWaitLockRelease(ctx->StateLock);
        }

        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*rep), (PVOID *)&rep, NULL);
        if (NT_SUCCESS(status)) {
            RtlZeroMemory(rep, sizeof(*rep));
            rep->NtStatus = (df_i32)cst;
            rep->QteeResult = (df_i32)qtee_res;
            rep->ChipId = (df_u32)chip_id;
            rep->Matched = (chip_id == FP_QFS4008_CHIP_ID) ? 1u : 0u;
            info = sizeof(*rep);
            status = STATUS_SUCCESS;
        }
        break;
    }
    case DADA_FP_DIAG_READ_UID_IOCTL: {
        DADA_FP_READ_UID_REP *rep = NULL;
        if (OutLen < sizeof(*rep)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        UCHAR req_buf[FP_QFP_CALIB_MFG_REQ_SIZE];
        UCHAR rsp_buf[FP_QFP_CALIB_MFG_RSP_SIZE];
        RtlZeroMemory(rsp_buf, sizeof(rsp_buf));
        FpProtoBuildCalibFieldMfgGet(req_buf, sizeof(req_buf), 1ULL);

        LONG scm_ret = 0, qtee_res = 0;
        NTSTATUS cst = RunQfpTransaction(ctx, req_buf, sizeof(req_buf), rsp_buf, sizeof(rsp_buf), &scm_ret, &qtee_res);
        int32_t qfp_st = -1;
        uint8_t uid[32];
        RtlZeroMemory(uid, sizeof(uid));
        if (NT_SUCCESS(cst) && qtee_res == 0) {
            if (FpProtoParseCalibFieldMfgGet(rsp_buf, sizeof(rsp_buf), &qfp_st, uid) == FP_PROTO_OK && qfp_st == 0) {
                WdfWaitLockAcquire(ctx->StateLock, NULL);
                RtlCopyMemory(ctx->Uid, uid, sizeof(uid));
                ctx->UidValid = TRUE;
                WdfWaitLockRelease(ctx->StateLock);
            }
        }

        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*rep), (PVOID *)&rep, NULL);
        if (NT_SUCCESS(status)) {
            RtlZeroMemory(rep, sizeof(*rep));
            rep->NtStatus = (df_i32)cst;
            rep->QteeResult = (df_i32)qtee_res;
            rep->Status = qfp_st;
            RtlCopyMemory(rep->Uid, uid, sizeof(uid));
            info = sizeof(*rep);
            status = STATUS_SUCCESS;
        }
        break;
    }
    case DADA_FP_DIAG_SCAN_PROBE_IOCTL: {
        DADA_FP_SCAN_REQ *req = NULL;
        DADA_FP_SCAN_REP *rep = NULL;
        ULONG arg1 = 0u, arg2 = 0u;
        if (OutLen < sizeof(*rep)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        if (InLen >= sizeof(*req) && NT_SUCCESS(WdfRequestRetrieveInputBuffer(Request, sizeof(*req), (PVOID *)&req, NULL))) {
            arg1 = req->Arg1;
            arg2 = req->Arg2;
        }

        UCHAR req_buf[FP_QFP_SCAN_V1_REQ_SIZE];
        FpProtoBuildScanV1(req_buf, sizeof(req_buf), arg1, arg2);
        UCHAR *rsp_buf = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, FP_QFP_SCAN_V1_RSP_SIZE, DADA_FP_POOL_TAG);
        FP_QFP_SCAN_V1_RSP *parsed = (FP_QFP_SCAN_V1_RSP *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*parsed), DADA_FP_POOL_TAG);
        if (!rsp_buf || !parsed) {
            if (rsp_buf) ExFreePoolWithTag(rsp_buf, DADA_FP_POOL_TAG);
            if (parsed) ExFreePoolWithTag(parsed, DADA_FP_POOL_TAG);
            status = STATUS_INSUFFICIENT_RESOURCES;
            break;
        }
        RtlZeroMemory(rsp_buf, FP_QFP_SCAN_V1_RSP_SIZE);
        RtlZeroMemory(parsed, sizeof(*parsed));

        LONG scm_ret = 0, qtee_res = 0;
        NTSTATUS cst = RunQfpTransaction(ctx, req_buf, sizeof(req_buf), rsp_buf, FP_QFP_SCAN_V1_RSP_SIZE, &scm_ret, &qtee_res);
        int prc = -1;
        ULONG total_bytes = 0u;
        if (NT_SUCCESS(cst) && qtee_res == 0) {
            prc = FpProtoParseScanV1(rsp_buf, FP_QFP_SCAN_V1_RSP_SIZE, parsed);
            if (prc == FP_PROTO_OK) {
                for (uint32_t i = 0; i < parsed->image_count; i++) {
                    total_bytes += parsed->images[i].data_len;
                }
            }
        }

        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*rep), (PVOID *)&rep, NULL);
        if (NT_SUCCESS(status)) {
            RtlZeroMemory(rep, sizeof(*rep));
            rep->NtStatus = (df_i32)cst;
            rep->QteeResult = (df_i32)qtee_res;
            rep->Status = (prc == FP_PROTO_OK) ? parsed->status : prc;
            rep->ImageCount = parsed->image_count;
            rep->TotalBytes = total_bytes;
            if (prc == FP_PROTO_OK && parsed->image_count > 0u && parsed->images[0].data_len > 0u) {
                ULONG copy_n = (parsed->images[0].data_len < 64u) ? parsed->images[0].data_len : 64u;
                RtlCopyMemory(rep->FirstBytes, rsp_buf + (size_t)parsed->images[0].data_offset, copy_n);
            }
            info = sizeof(*rep);
            status = STATUS_SUCCESS;
        }
        ExFreePoolWithTag(rsp_buf, DADA_FP_POOL_TAG);
        ExFreePoolWithTag(parsed, DADA_FP_POOL_TAG);
        break;
    }
    case DADA_FP_DIAG_TRIGGER_FINGER_IOCTL: {
        DADA_FP_FINGER_REQ *req = NULL;
        DADA_FP_BLANK_REP *rep = NULL;
        if (InLen < sizeof(*req) || OutLen < sizeof(*rep)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(*req), (PVOID *)&req, NULL);
        if (!NT_SUCCESS(status)) break;
        DADA_FP_FINGER_REQ local_req = *req;
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*rep), (PVOID *)&rep, NULL);
        if (!NT_SUCCESS(status)) break;

        WdfWaitLockAcquire(ctx->StateLock, NULL);
        (VOID)FpStatePushFinger(&ctx->Sm, local_req.State, local_req.X, local_req.Y, local_req.Id);
        WdfWaitLockRelease(ctx->StateLock);
        KeSetEvent(&ctx->WorkerWake, IO_NO_INCREMENT, FALSE);

        rep->NtStatus = (df_i32)STATUS_SUCCESS;
        rep->Reserved = 0u;
        info = sizeof(*rep);
        status = STATUS_SUCCESS;
        break;
    }
    case DADA_FP_DIAG_LISTENER_CREATE_IOCTL: {
        DADA_FP_LISTENER_REQ *req = NULL;
        DADA_FP_LISTENER_REP *rep = NULL;
        if (InLen < sizeof(*req) || OutLen < sizeof(*rep)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(*req), (PVOID *)&req, NULL);
        if (!NT_SUCCESS(status)) break;
        DADA_FP_LISTENER_REQ local_req = *req;
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*rep), (PVOID *)&rep, NULL);
        if (NT_SUCCESS(status)) {
            (VOID)DadaFpQteeListenerCreate(&local_req, rep);
            info = sizeof(*rep);
            status = STATUS_SUCCESS;
        }
        break;
    }
    case DADA_FP_DIAG_CB_WAIT_IOCTL: {
        DADA_FP_CB_WAIT_REQ *req = NULL;
        DADA_FP_CB_EVENT *ev = NULL;
        ULONG timeout_ms = 1000u;
        if (OutLen < sizeof(*ev)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        if (InLen >= sizeof(*req) && NT_SUCCESS(WdfRequestRetrieveInputBuffer(Request, sizeof(*req), (PVOID *)&req, NULL))) {
            timeout_ms = req->TimeoutMs;
        }
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*ev), (PVOID *)&ev, NULL);
        if (NT_SUCCESS(status)) {
            status = DadaFpQteeCbWait(timeout_ms, ev);
            if (NT_SUCCESS(status)) info = sizeof(*ev);
        }
        break;
    }
    case DADA_FP_DIAG_CB_REPLY_IOCTL: {
        DADA_FP_CB_REPLY *req = NULL;
        if (InLen < sizeof(*req)) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(*req), (PVOID *)&req, NULL);
        if (NT_SUCCESS(status)) {
            status = DadaFpQteeCbReply(req);
        }
        break;
    }
    case DADA_FP_DIAG_SHM_READ_IOCTL: {
        DADA_FP_SHM_READ_REQ *req = NULL;
        UCHAR *out_buf = NULL;
        if (InLen < sizeof(*req)) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(*req), (PVOID *)&req, NULL);
        if (!NT_SUCCESS(status)) break;
        ULONG slot = req->ShmSlot, off = req->Offset, len = req->Length;
        if (len == 0u || len > DADA_FP_MAX_SHM_IO || OutLen < len) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        status = WdfRequestRetrieveOutputBuffer(Request, len, (PVOID *)&out_buf, NULL);
        if (NT_SUCCESS(status)) {
            status = DadaFpQteeShmRead(slot, off, out_buf, len);
            if (NT_SUCCESS(status)) info = len;
        }
        break;
    }
    case DADA_FP_DIAG_SHM_WRITE_IOCTL: {
        DADA_FP_SHM_WRITE_REQ *req = NULL;
        size_t hdr_off = FIELD_OFFSET(DADA_FP_SHM_WRITE_REQ, Data);
        if (InLen <= hdr_off) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        status = WdfRequestRetrieveInputBuffer(Request, InLen, (PVOID *)&req, NULL);
        if (!NT_SUCCESS(status)) break;
        if (req->Length == 0u || req->Length > DADA_FP_MAX_SHM_IO || InLen - hdr_off < req->Length) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        status = DadaFpQteeShmWrite(req->ShmSlot, req->Offset, req->Data, req->Length);
        if (NT_SUCCESS(status)) info = req->Length;
        break;
    }
    case DADA_FP_DIAG_AUX_LOAD_TA_IOCTL: {
        DADA_FP_LOAD_TA_REQ *req = NULL;
        DADA_FP_LOAD_TA_REP *rep = NULL;
        size_t hdr_off = FIELD_OFFSET(DADA_FP_LOAD_TA_REQ, ElfData);
        if (InLen < hdr_off || OutLen < sizeof(*rep)) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        status = WdfRequestRetrieveInputBuffer(Request, InLen, (PVOID *)&req, NULL);
        if (!NT_SUCCESS(status)) break;
        if (req->ElfSize > DADA_FP_MAX_TA_ELF_SIZE || InLen - hdr_off < req->ElfSize) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        CHAR name_copy[32];
        RtlCopyMemory(name_copy, req->Name, sizeof(name_copy));
        name_copy[31] = '\0';
        ULONG elf_sz = req->ElfSize;
        UCHAR *elf_copy = NULL;
        if (elf_sz > 0u) {
            elf_copy = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, elf_sz, DADA_FP_POOL_TAG);
            if (!elf_copy) {
                status = STATUS_INSUFFICIENT_RESOURCES;
                break;
            }
            RtlCopyMemory(elf_copy, req->ElfData, elf_sz);
        }
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*rep), (PVOID *)&rep, NULL);
        if (NT_SUCCESS(status)) {
            (VOID)DadaFpQteeAuxLoadTa(name_copy, elf_copy, elf_sz, rep);
            info = sizeof(*rep);
            status = STATUS_SUCCESS;
        }
        if (elf_copy) ExFreePoolWithTag(elf_copy, DADA_FP_POOL_TAG);
        break;
    }
    case DADA_FP_DIAG_AUX_SEND_CMD_IOCTL: {
        DADA_FP_SEND_CMD_REQ *req = NULL;
        DADA_FP_SEND_CMD_REP *rep = NULL;
        size_t req_hdr = FIELD_OFFSET(DADA_FP_SEND_CMD_REQ, Data);
        size_t rep_hdr = FIELD_OFFSET(DADA_FP_SEND_CMD_REP, Data);
        if (InLen < req_hdr || OutLen < rep_hdr) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        status = WdfRequestRetrieveInputBuffer(Request, InLen, (PVOID *)&req, NULL);
        if (!NT_SUCCESS(status)) break;
        ULONG req_len = req->ReqLen;
        ULONG rsp_len = req->RspLen;
        if (req_len == 0u || rsp_len == 0u ||
            req_len > DADA_FP_MAX_QFP_CMD_SIZE || rsp_len > DADA_FP_MAX_QFP_CMD_SIZE ||
            InLen - req_hdr < req_len || OutLen - rep_hdr < rsp_len) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        UCHAR *req_buf = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, req_len, DADA_FP_POOL_TAG);
        UCHAR *rsp_buf = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, rsp_len, DADA_FP_POOL_TAG);
        if (!req_buf || !rsp_buf) {
            if (req_buf) ExFreePoolWithTag(req_buf, DADA_FP_POOL_TAG);
            if (rsp_buf) ExFreePoolWithTag(rsp_buf, DADA_FP_POOL_TAG);
            status = STATUS_INSUFFICIENT_RESOURCES;
            break;
        }
        RtlCopyMemory(req_buf, req->Data, req_len);
        RtlZeroMemory(rsp_buf, rsp_len);
        LONG scm_ret = 0, qtee_res = 0;
        NTSTATUS cst = DadaFpQteeAuxSendCmd(req_buf, req_len, rsp_buf, rsp_len, &scm_ret, &qtee_res);
        status = WdfRequestRetrieveOutputBuffer(Request, rep_hdr + rsp_len, (PVOID *)&rep, NULL);
        if (NT_SUCCESS(status)) {
            RtlZeroMemory(rep, rep_hdr);
            rep->NtStatus = (df_i32)cst;
            rep->ScmRet = (df_i32)scm_ret;
            rep->QteeResult = (df_i32)qtee_res;
            rep->ReqLen = req_len;
            rep->RspLen = rsp_len;
            RtlCopyMemory(rep->Data, rsp_buf, rsp_len);
            info = rep_hdr + rsp_len;
            status = STATUS_SUCCESS;
        }
        ExFreePoolWithTag(req_buf, DADA_FP_POOL_TAG);
        ExFreePoolWithTag(rsp_buf, DADA_FP_POOL_TAG);
        break;
    }
    case DADA_FP_DIAG_AUX_CLOSE_TA_IOCTL: {
        DadaFpQteeAuxCloseTa();
        status = STATUS_SUCCESS;
        break;
    }
    case DADA_FP_DIAG_KM_CMD_IOCTL: {
        DADA_FP_SEND_CMD_REQ *req = NULL;
        DADA_FP_SEND_CMD_REP *rep = NULL;
        size_t req_hdr = FIELD_OFFSET(DADA_FP_SEND_CMD_REQ, Data);
        size_t rep_hdr = FIELD_OFFSET(DADA_FP_SEND_CMD_REP, Data);
        if (InLen < req_hdr || OutLen < rep_hdr) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        status = WdfRequestRetrieveInputBuffer(Request, InLen, (PVOID *)&req, NULL);
        if (!NT_SUCCESS(status)) break;
        ULONG req_len = req->ReqLen;
        ULONG rsp_len = req->RspLen;
        if (req_len == 0u || rsp_len == 0u ||
            req_len > DADA_FP_MAX_QFP_CMD_SIZE || rsp_len > DADA_FP_MAX_QFP_CMD_SIZE ||
            InLen - req_hdr < req_len || OutLen - rep_hdr < rsp_len) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        UCHAR *req_buf = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, req_len, DADA_FP_POOL_TAG);
        UCHAR *rsp_buf = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, rsp_len, DADA_FP_POOL_TAG);
        if (!req_buf || !rsp_buf) {
            if (req_buf) ExFreePoolWithTag(req_buf, DADA_FP_POOL_TAG);
            if (rsp_buf) ExFreePoolWithTag(rsp_buf, DADA_FP_POOL_TAG);
            status = STATUS_INSUFFICIENT_RESOURCES;
            break;
        }
        RtlCopyMemory(req_buf, req->Data, req_len);
        RtlZeroMemory(rsp_buf, rsp_len);
        ULONG actual_rsp = 0u;
        LONG scm_ret = 0, qtee_res = 0;
        NTSTATUS cst = DadaFpQteeKmSendCmd(req_buf, req_len, rsp_buf, rsp_len, &actual_rsp, &scm_ret, &qtee_res);
        status = WdfRequestRetrieveOutputBuffer(Request, rep_hdr + rsp_len, (PVOID *)&rep, NULL);
        if (NT_SUCCESS(status)) {
            RtlZeroMemory(rep, rep_hdr);
            rep->NtStatus = (df_i32)cst;
            rep->ScmRet = (df_i32)scm_ret;
            rep->QteeResult = (df_i32)qtee_res;
            rep->ReqLen = req_len;
            rep->RspLen = actual_rsp ? actual_rsp : rsp_len;
            RtlCopyMemory(rep->Data, rsp_buf, rsp_len);
            info = rep_hdr + rsp_len;
            status = STATUS_SUCCESS;
        }
        ExFreePoolWithTag(req_buf, DADA_FP_POOL_TAG);
        ExFreePoolWithTag(rsp_buf, DADA_FP_POOL_TAG);
        break;
    }
    case DADA_FP_DIAG_OVERLAY_IOCTL: {
        DADA_FP_OVERLAY_STATE *in_st = NULL;
        DADA_FP_OVERLAY_STATE *out_st = NULL;
        DADA_FP_OVERLAY_STATE cur;
        if (InLen >= sizeof(*in_st)) {
            status = WdfRequestRetrieveInputBuffer(Request, sizeof(*in_st), (PVOID *)&in_st, NULL);
            if (!NT_SUCCESS(status)) break;
            WdfWaitLockAcquire(ctx->StateLock, NULL);
            ctx->Overlay.Mode = in_st->Mode;
            ctx->Overlay.Progress = (in_st->Progress <= 100u) ? in_st->Progress : 100u;
            ctx->Overlay.Seq++;
            cur = ctx->Overlay;
            WdfWaitLockRelease(ctx->StateLock);
        } else {
            WdfWaitLockAcquire(ctx->StateLock, NULL);
            cur = ctx->Overlay;
            WdfWaitLockRelease(ctx->StateLock);
        }
        if (OutLen >= sizeof(*out_st)) {
            status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*out_st), (PVOID *)&out_st, NULL);
            if (NT_SUCCESS(status)) {
                *out_st = cur;
                info = sizeof(*out_st);
                status = STATUS_SUCCESS;
            }
        } else {
            status = STATUS_SUCCESS;
        }
        break;
    }
    default:
        status = STATUS_INVALID_DEVICE_REQUEST;
        break;
    }

    WdfRequestCompleteWithInformation(Request, status, info);
}

static VOID DadaFpCtrlCleanup(WDFOBJECT Object) {
    WDFDEVICE parent = DadaFpCtrlContext(Object)->Parent;
    if (parent) WdfObjectDereference(parent);
}

static NTSTATUS CreateDiagControlDevice(WDFDRIVER Driver, WDFDEVICE Parent, DADA_FP_CONTEXT *Ctx) {
    DECLARE_CONST_UNICODE_STRING(sddl, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)");
    DECLARE_CONST_UNICODE_STRING(nt_name, L"\\Device\\DadaFpDiag");
    DECLARE_CONST_UNICODE_STRING(dos_link, L"\\DosDevices\\DadaFpDiag");

    PWDFDEVICE_INIT init = WdfControlDeviceInitAllocate(Driver, &sddl);
    if (!init) return STATUS_INSUFFICIENT_RESOURCES;
    WdfDeviceInitSetIoType(init, WdfDeviceIoBuffered);
    WdfDeviceInitSetExclusive(init, FALSE);

    NTSTATUS st = WdfDeviceInitAssignName(init, &nt_name);
    if (!NT_SUCCESS(st)) {
        WdfDeviceInitFree(init);
        return st;
    }

    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, DADA_FP_CTRL_CONTEXT);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    attrs.EvtCleanupCallback = DadaFpCtrlCleanup;

    WDFDEVICE ctrl = NULL;
    st = WdfDeviceCreate(&init, &attrs, &ctrl);
    if (!NT_SUCCESS(st)) {
        if (init) WdfDeviceInitFree(init);
        return st;
    }
    WdfObjectReference(Parent);
    DadaFpCtrlContext(ctrl)->Parent = Parent;
    Ctx->ControlDevice = ctrl;

    st = WdfDeviceCreateSymbolicLink(ctrl, &dos_link);
    if (!NT_SUCCESS(st)) return st;

    WDF_IO_QUEUE_CONFIG qcfg;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qcfg, WdfIoQueueDispatchParallel);
    qcfg.PowerManaged = WdfFalse;
    qcfg.EvtIoDeviceControl = DadaFpDiagIoctl;

    WDF_OBJECT_ATTRIBUTES qattrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&qattrs);
    qattrs.ExecutionLevel = WdfExecutionLevelPassive;
    st = WdfIoQueueCreate(ctrl, &qcfg, &qattrs, WDF_NO_HANDLE);
    if (!NT_SUCCESS(st)) return st;

    WdfControlFinishInitializing(ctrl);
    return STATUS_SUCCESS;
}

static NTSTATUS DadaFpPrepareHardware(WDFDEVICE Device, WDFCMRESLIST Raw, WDFCMRESLIST Translated) {
    UNREFERENCED_PARAMETER(Raw);
    UNREFERENCED_PARAMETER(Translated);
    DADA_FP_CONTEXT *ctx = DadaFpContext(Device);
    WdfWaitLockAcquire(ctx->StateLock, NULL);
    NTSTATUS st = FpHwMap(&ctx->Hw);
    WdfWaitLockRelease(ctx->StateLock);
    if (NT_SUCCESS(st) && ctx->ControlDevice) {
        WDFQUEUE q = WdfDeviceGetDefaultQueue(ctx->ControlDevice);
        if (q) WdfIoQueueStart(q);
    }
    return st;
}

static NTSTATUS DadaFpReleaseHardware(WDFDEVICE Device, WDFCMRESLIST Resources) {
    UNREFERENCED_PARAMETER(Resources);
    DADA_FP_CONTEXT *ctx = DadaFpContext(Device);
    if (ctx->ControlDevice) {
        WDFQUEUE q = WdfDeviceGetDefaultQueue(ctx->ControlDevice);
        if (q) WdfIoQueueStopSynchronously(q);
    }
    DadaFpQteeCleanup();
    WdfWaitLockAcquire(ctx->StateLock, NULL);
    FpHwUnmap(&ctx->Hw);
    WdfWaitLockRelease(ctx->StateLock);
    return STATUS_SUCCESS;
}

static NTSTATUS DadaFpD0Entry(WDFDEVICE Device, WDF_POWER_DEVICE_STATE Previous) {
    UNREFERENCED_PARAMETER(Previous);
    DADA_FP_CONTEXT *ctx = DadaFpContext(Device);
    InterlockedExchange(&ctx->Stopping, 0);
    if (!ctx->WorkerThread) {
        HANDLE h = NULL;
        NTSTATUS st = PsCreateSystemThread(&h, THREAD_ALL_ACCESS, NULL, NULL, NULL, DadaFpWorkerThread, ctx);
        if (!NT_SUCCESS(st)) return st;
        ObReferenceObjectByHandle(h, THREAD_ALL_ACCESS, *PsThreadType, KernelMode, (PVOID *)&ctx->WorkerThread, NULL);
        ZwClose(h);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DadaFpD0Exit(WDFDEVICE Device, WDF_POWER_DEVICE_STATE Target) {
    UNREFERENCED_PARAMETER(Target);
    DADA_FP_CONTEXT *ctx = DadaFpContext(Device);
    InterlockedExchange(&ctx->Stopping, 1);
    KeSetEvent(&ctx->WorkerWake, IO_NO_INCREMENT, FALSE);
    if (ctx->WorkerThread) {
        KeWaitForSingleObject(ctx->WorkerThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(ctx->WorkerThread);
        ctx->WorkerThread = NULL;
    }

    DadaFpWbdiAbortAll(ctx, WINBIO_E_CANCELED, STATUS_CANCELLED);

    LONG ldo_st = 0;
    WdfWaitLockAcquire(ctx->StateLock, NULL);
    (VOID)FpHwPowerOff(&ctx->Hw, &ldo_st);
    FpStateSetPower(&ctx->Sm, FP_PWR_OFF);
    WdfWaitLockRelease(ctx->StateLock);
    return STATUS_SUCCESS;
}

static VOID DadaFpDeviceCleanup(WDFOBJECT Object) {
    DADA_FP_CONTEXT *ctx = DadaFpContext(Object);
    if (ctx->ControlDevice) {
        WDFQUEUE q = WdfDeviceGetDefaultQueue(ctx->ControlDevice);
        if (q) WdfIoQueuePurgeSynchronously(q);
        WdfObjectDelete(ctx->ControlDevice);
        ctx->ControlDevice = NULL;
    }
}

static NTSTATUS DadaFpEvtDeviceAdd(WDFDRIVER Driver, PWDFDEVICE_INIT Init) {
    DECLARE_CONST_UNICODE_STRING(sddl, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)");
    WdfDeviceInitSetDeviceType(Init, FILE_DEVICE_BIOMETRIC);
    WdfDeviceInitSetIoType(Init, WdfDeviceIoBuffered);
    WdfDeviceInitSetCharacteristics(Init, FILE_AUTOGENERATED_DEVICE_NAME | FILE_DEVICE_SECURE_OPEN, TRUE);
    NTSTATUS st = WdfDeviceInitAssignSDDLString(Init, &sddl);
    if (!NT_SUCCESS(st)) return st;

    WDF_PNPPOWER_EVENT_CALLBACKS pnp;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnp);
    pnp.EvtDevicePrepareHardware = DadaFpPrepareHardware;
    pnp.EvtDeviceReleaseHardware = DadaFpReleaseHardware;
    pnp.EvtDeviceD0Entry = DadaFpD0Entry;
    pnp.EvtDeviceD0Exit = DadaFpD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(Init, &pnp);

    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, DADA_FP_CONTEXT);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    attrs.EvtCleanupCallback = DadaFpDeviceCleanup;

    WDFDEVICE device = NULL;
    st = WdfDeviceCreate(&Init, &attrs, &device);
    if (!NT_SUCCESS(st)) return st;

    DADA_FP_CONTEXT *ctx = DadaFpContext(device);
    RtlZeroMemory(ctx, sizeof(*ctx));
    ctx->Device = device;
    KeInitializeEvent(&ctx->WorkerWake, SynchronizationEvent, FALSE);
    FpStateInit(&ctx->Sm);

    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ParentObject = device;
    st = WdfWaitLockCreate(&attrs, &ctx->StateLock);
    if (!NT_SUCCESS(st)) return st;

    st = DadaFpWbdiInit(device, ctx);
    if (!NT_SUCCESS(st)) return st;

    WDF_IO_QUEUE_CONFIG qcfg;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qcfg, WdfIoQueueDispatchParallel);
    qcfg.EvtIoDeviceControl = DadaFpWbdiIoctl;
    WDF_OBJECT_ATTRIBUTES qattrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&qattrs);
    qattrs.ExecutionLevel = WdfExecutionLevelPassive;
    st = WdfIoQueueCreate(device, &qcfg, &qattrs, WDF_NO_HANDLE);
    if (!NT_SUCCESS(st)) return st;

    WDF_IO_QUEUE_CONFIG cqcfg;
    WDF_IO_QUEUE_CONFIG_INIT(&cqcfg, WdfIoQueueDispatchManual);
    cqcfg.PowerManaged = WdfFalse;
    cqcfg.EvtIoCanceledOnQueue = DadaFpWbdiCancelOnQueue;
    st = WdfIoQueueCreate(device, &cqcfg, WDF_NO_OBJECT_ATTRIBUTES, &ctx->CaptureQueue);
    if (!NT_SUCCESS(st)) return st;

    return CreateDiagControlDevice(Driver, device, ctx);
}

__declspec(safebuffers) NTSTATUS DadaFpEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    __security_init_cookie();
    return FxDriverEntry(DriverObject, RegistryPath);
}

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    WDF_DRIVER_CONFIG config;
    WDF_DRIVER_CONFIG_INIT(&config, DadaFpEvtDeviceAdd);
    return WdfDriverCreate(DriverObject, RegistryPath, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}

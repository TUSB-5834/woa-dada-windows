/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Kernel-mode client for \Device\DadaSensorsRpc (PMIC_RTR_ADSP_APPS GLINK:
 * MCA 0x800a, UCSI 0x800b, USBC_PAN 0x800c) and \Device\DadaBattery. */
#include "pmic_client.h"

static BOOLEAN dp_pmic_is_stopping(const DP_PMIC_CLIENT *pc) {
    return (pc && pc->Stopping && InterlockedCompareExchange((volatile LONG *)pc->Stopping, 0, 0) != 0) ? TRUE : FALSE;
}

static BOOLEAN dp_pmic_sleep_ms(const DP_PMIC_CLIENT *pc, ULONG ms) {
    if (dp_pmic_is_stopping(pc)) return FALSE;
    LARGE_INTEGER d;
    d.QuadPart = -(LONGLONG)ms * 10000LL;
    if (pc && pc->StopEvent) {
        (void)KeWaitForSingleObject(pc->StopEvent, Executive, KernelMode, FALSE, &d);
    } else {
        KeDelayExecutionThread(KernelMode, FALSE, &d);
    }
    return !dp_pmic_is_stopping(pc);
}

static BOOLEAN open_io_target(DP_PMIC_CLIENT *pc, WDFIOTARGET target, volatile LONG *open_flag, PCWSTR path) {
    if (!pc || !target || !pc->TargetLock || dp_pmic_is_stopping(pc)) return FALSE;
    if (InterlockedCompareExchange(open_flag, 0, 0) != 0) return TRUE;

    WdfWaitLockAcquire(pc->TargetLock, NULL);
    BOOLEAN ok = FALSE;
    if (InterlockedCompareExchange(open_flag, 0, 0) != 0) {
        ok = TRUE;
    } else if (!dp_pmic_is_stopping(pc)) {
        UNICODE_STRING name;
        RtlInitUnicodeString(&name, path);
        WDF_IO_TARGET_OPEN_PARAMS open_params;
        WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&open_params, &name, GENERIC_READ | GENERIC_WRITE);
        open_params.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;
        NTSTATUS st = WdfIoTargetOpen(target, &open_params);
        if (NT_SUCCESS(st)) {
            InterlockedExchange(open_flag, 1);
            ok = TRUE;
        }
    }
    WdfWaitLockRelease(pc->TargetLock);
    return ok;
}

static VOID close_io_target(DP_PMIC_CLIENT *pc, WDFIOTARGET target, volatile LONG *open_flag) {
    if (!pc || !target || !pc->TargetLock) return;
    WdfWaitLockAcquire(pc->TargetLock, NULL);
    if (InterlockedExchange(open_flag, 0) != 0) {
        WdfIoTargetClose(target);
    }
    WdfWaitLockRelease(pc->TargetLock);
}

static NTSTATUS broker_ioctl(
    DP_PMIC_CLIENT *pc,
    WDFIOTARGET target,
    ULONG code,
    const VOID *in_buf,
    ULONG in_len,
    VOID *out_buf,
    ULONG out_len,
    ULONG timeout_ms
) {
    if (!pc || !target || dp_pmic_is_stopping(pc)) return STATUS_CANCELLED;

    WDF_MEMORY_DESCRIPTOR in_desc;
    WDF_MEMORY_DESCRIPTOR out_desc;
    PWDF_MEMORY_DESCRIPTOR in_ptr = NULL;
    PWDF_MEMORY_DESCRIPTOR out_ptr = NULL;
    if (in_buf && in_len > 0u) {
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&in_desc, (PVOID)in_buf, in_len);
        in_ptr = &in_desc;
    }
    if (out_buf && out_len > 0u) {
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&out_desc, out_buf, out_len);
        out_ptr = &out_desc;
    }

    WDF_REQUEST_SEND_OPTIONS opts;
    WDF_REQUEST_SEND_OPTIONS_INIT(&opts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
    opts.Timeout = WDF_REL_TIMEOUT_IN_MS(timeout_ms ? timeout_ms : 1000u);

    ULONG_PTR bytes = 0;
    return WdfIoTargetSendIoctlSynchronously(target, NULL, code, in_ptr, out_ptr, &opts, &bytes);
}

static dp_u16 rd_le16(const dp_u8 *p) {
    return (dp_u16)p[0] | ((dp_u16)p[1] << 8);
}

static dp_u32 rd_le32(const dp_u8 *p) {
    return (dp_u32)p[0] | ((dp_u32)p[1] << 8) | ((dp_u32)p[2] << 16) | ((dp_u32)p[3] << 24);
}

static void wr_le32(dp_u8 *p, dp_u32 v) {
    p[0] = (dp_u8)v;
    p[1] = (dp_u8)(v >> 8);
    p[2] = (dp_u8)(v >> 16);
    p[3] = (dp_u8)(v >> 24);
}

NTSTATUS DpPmicCreate(DP_PMIC_CLIENT *pc, WDFDEVICE device, volatile LONG *stopping, PKEVENT stop_event) {
    RtlZeroMemory(pc, sizeof(*pc));
    pc->Stopping = stopping;
    pc->StopEvent = stop_event;
    pc->Seq = 1u;

    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ParentObject = device;

    NTSTATUS st = WdfWaitLockCreate(&attrs, &pc->TargetLock);
    if (!NT_SUCCESS(st)) return st;
    st = WdfIoTargetCreate(device, &attrs, &pc->SensorsTarget);
    if (!NT_SUCCESS(st)) return st;
    st = WdfIoTargetCreate(device, &attrs, &pc->BatteryTarget);
    return st;
}

VOID DpPmicReset(DP_PMIC_CLIENT *pc) {
    DpPmicClose(pc);
    pc->Seq = 1u;
    RtlZeroMemory(&pc->RxBuf, sizeof(pc->RxBuf));
}

VOID DpPmicCancelAll(DP_PMIC_CLIENT *pc) {
    if (!pc || !pc->TargetLock) return;
    WdfWaitLockAcquire(pc->TargetLock, NULL);
    if (pc->SensorsTarget && InterlockedCompareExchange(&pc->SensorsOpen, 0, 0) != 0) {
        WdfIoTargetStop(pc->SensorsTarget, WdfIoTargetCancelSentIo);
    }
    if (pc->BatteryTarget && InterlockedCompareExchange(&pc->BatteryOpen, 0, 0) != 0) {
        WdfIoTargetStop(pc->BatteryTarget, WdfIoTargetCancelSentIo);
    }
    WdfWaitLockRelease(pc->TargetLock);
}

VOID DpPmicClose(DP_PMIC_CLIENT *pc) {
    if (!pc) return;
    close_io_target(pc, pc->SensorsTarget, &pc->SensorsOpen);
    close_io_target(pc, pc->BatteryTarget, &pc->BatteryOpen);
}

BOOLEAN DpPmicIsSensorsOpen(const DP_PMIC_CLIENT *pc) {
    return (pc && InterlockedCompareExchange((volatile LONG *)&pc->SensorsOpen, 0, 0) != 0) ? TRUE : FALSE;
}

BOOLEAN DpPmicQueryReady(DP_PMIC_CLIENT *pc, DADA_AUDIO_GPR_STATUS_REP *st_out) {
    RtlZeroMemory(st_out, sizeof(*st_out));
    if (dp_pmic_is_stopping(pc)) return FALSE;
    if (!open_io_target(pc, pc->SensorsTarget, &pc->SensorsOpen, L"\\Device\\DadaSensorsRpc")) {
        return FALSE;
    }
    DADA_AUDIO_GPR_STATUS_REQ req = { DADA_PMIC_GLINK_BROKER_VERSION, 0u, 0u, 0u };
    NTSTATUS st = broker_ioctl(
        pc, pc->SensorsTarget, DADA_PMIC_GLINK_STATUS_IOCTL,
        &req, sizeof(req), st_out, sizeof(*st_out), 1000u
    );
    if (!NT_SUCCESS(st)) {
        if (!dp_pmic_is_stopping(pc)) {
            close_io_target(pc, pc->SensorsTarget, &pc->SensorsOpen);
        }
        return FALSE;
    }
    return (st_out->VersionReady && st_out->ChannelAcked && st_out->Rcid != 0u && st_out->RemoteFreeIntents > 0u);
}

static BOOLEAN pop_rx(DP_PMIC_CLIENT *pc, ULONG timeout_ms) {
    if (!DpPmicIsSensorsOpen(pc) || dp_pmic_is_stopping(pc)) return FALSE;
    DADA_AUDIO_GPR_RX_REQ req = { timeout_ms, 0u };
    RtlZeroMemory(&pc->RxBuf, sizeof(pc->RxBuf));
    ULONG io_timeout = (timeout_ms + 500u) > 1000u ? (timeout_ms + 500u) : 1000u;
    NTSTATUS st = broker_ioctl(
        pc, pc->SensorsTarget, DADA_PMIC_GLINK_RX_IOCTL,
        &req, sizeof(req), &pc->RxBuf, sizeof(pc->RxBuf), io_timeout
    );
    return NT_SUCCESS(st) && st != STATUS_TIMEOUT && pc->RxBuf.Bytes > 0u;
}

static VOID dispatch_async(const dp_u8 *pkt, dp_u32 len, DP_PMIC_NOTIFY_CB cb, void *ctx) {
    if (!cb || len < 12u) return;
    DADA_MCA_NOTIFICATION n;
    if (dada_mca_parse_notification(pkt, len, &n) == DadaMcaOk) {
        cb(ctx, n.owner, n.property, n.data, DADA_MCA_DATA_SIZE);
        return;
    }
    dp_u32 owner = rd_le32(pkt);
    dp_u32 type = rd_le32(pkt + 4u);
    dp_u32 op = rd_le32(pkt + 8u);
    /* Both type==2 (NOTIFY) and USBC_PAN USBC_NOTIFY_IND (0x16, with SVID in bits 31:16 e.g. 0xFF010016)
     * or UCSI NOTIFY_IND (0x13) */
    if (type == 2u || (owner == DP_OWNER_USBC_PAN && (op & 0xFFu) == DP_USBC_NOTIFY_IND) ||
        (owner == DP_OWNER_USBC && (op & 0xFFu) == DP_UCSI_NOTIFY_IND)) {
        cb(ctx, owner, op, pkt + 12u, len - 12u);
    }
}

VOID DpPmicDrainAsync(DP_PMIC_CLIENT *pc, ULONG first_timeout_ms, DP_PMIC_NOTIFY_CB cb, void *ctx) {
    ULONG tmo = first_timeout_ms;
    for (unsigned i = 0; i < 16u; i++) {
        if (dp_pmic_is_stopping(pc)) break;
        if (!pop_rx(pc, tmo)) break;
        dispatch_async(pc->RxBuf.Data, pc->RxBuf.Bytes, cb, ctx);
        tmo = 0u;
    }
}

static BOOLEAN mca_transact(
    DP_PMIC_CLIENT *pc,
    dp_u32 opcode,
    dp_u32 prop_id,
    const void *in_buf,
    dp_u32 in_len,
    void *out_buf,
    dp_u32 out_len,
    dp_u32 *remote_rc_out,
    DP_PMIC_NOTIFY_CB cb,
    void *ctx
) {
    if (!DpPmicIsSensorsOpen(pc) || dp_pmic_is_stopping(pc)) return FALSE;
    if (remote_rc_out) *remote_rc_out = 0u;

    dp_u8 req[DADA_MCA_REQUEST_SIZE];
    DADA_MCA_IDENTITY id = { DADA_MCA_OWNER, opcode, prop_id, pc->Seq++ };
    if (pc->Seq == 0u) pc->Seq = 1u;

    if (dada_mca_build_request(req, sizeof(req), &id, in_buf, in_len) != DadaMcaOk) {
        return FALSE;
    }
    NTSTATUS st = broker_ioctl(pc, pc->SensorsTarget, DADA_PMIC_GLINK_TX_IOCTL, req, sizeof(req), NULL, 0u, 1000u);
    if (!NT_SUCCESS(st)) {
        return FALSE;
    }

    for (unsigned tries = 0; tries < 12u; tries++) {
        if (dp_pmic_is_stopping(pc)) return FALSE;
        if (!pop_rx(pc, 250u)) return FALSE;
        if (pc->RxBuf.Bytes == DADA_MCA_RESPONSE_SIZE) {
            DADA_MCA_REPLY rep;
            DADA_MCA_RESULT r = dada_mca_parse_response(pc->RxBuf.Data, pc->RxBuf.Bytes, &id, &rep);
            if (r == DadaMcaOk) {
                if (out_buf && out_len > 0u) {
                    dp_u32 copy_len = (out_len > DADA_MCA_DATA_SIZE) ? DADA_MCA_DATA_SIZE : out_len;
                    RtlCopyMemory(out_buf, rep.data, copy_len);
                }
                return TRUE;
            }
            if (r == DadaMcaRemoteError) {
                if (remote_rc_out) *remote_rc_out = rep.remote_code;
                return FALSE;
            }
        }
        dispatch_async(pc->RxBuf.Data, pc->RxBuf.Bytes, cb, ctx);
    }
    return FALSE;
}

BOOLEAN DpPmicMcaReadBuf(
    DP_PMIC_CLIENT *pc,
    dp_u32 prop_id,
    void *out_buf,
    dp_u32 out_len,
    dp_u32 *remote_rc_out,
    DP_PMIC_NOTIFY_CB cb,
    void *ctx
) {
    return mca_transact(pc, DADA_MCA_READ, prop_id, NULL, 0u, out_buf, out_len, remote_rc_out, cb, ctx);
}

BOOLEAN DpPmicMcaWriteBuf(
    DP_PMIC_CLIENT *pc,
    dp_u32 prop_id,
    const void *in_buf,
    dp_u32 in_len,
    dp_u32 *remote_rc_out,
    DP_PMIC_NOTIFY_CB cb,
    void *ctx
) {
    return mca_transact(pc, DADA_MCA_WRITE, prop_id, in_buf, in_len, NULL, 0u, remote_rc_out, cb, ctx);
}

BOOLEAN DpPmicMcaReadI32(DP_PMIC_CLIENT *pc, dp_u32 prop_id, dp_i32 *val_out, DP_PMIC_NOTIFY_CB cb, void *ctx) {
    dp_u8 buf[4] = {0};
    if (!DpPmicMcaReadBuf(pc, prop_id, buf, sizeof(buf), NULL, cb, ctx)) return FALSE;
    *val_out = (dp_i32)rd_le32(buf);
    return TRUE;
}

BOOLEAN DpPmicMcaWriteI32(DP_PMIC_CLIENT *pc, dp_u32 prop_id, dp_i32 val, DP_PMIC_NOTIFY_CB cb, void *ctx) {
    dp_u8 buf[4];
    wr_le32(buf, (dp_u32)val);
    return DpPmicMcaWriteBuf(pc, prop_id, buf, sizeof(buf), NULL, cb, ctx);
}

BOOLEAN DpPmicMcaWriteU8(DP_PMIC_CLIENT *pc, dp_u32 prop_id, dp_u8 val, DP_PMIC_NOTIFY_CB cb, void *ctx) {
    return DpPmicMcaWriteBuf(pc, prop_id, &val, 1u, NULL, cb, ctx);
}

BOOLEAN DpPmicPanSendCmd(DP_PMIC_CLIENT *pc, dp_u32 cmd, dp_u32 arg) {
    if (!DpPmicIsSensorsOpen(pc) || dp_pmic_is_stopping(pc)) return FALSE;
    /* struct usbc_write_req { pmic_glink_hdr hdr; __le32 cmd, arg, reserved; } (24 bytes) */
    dp_u8 req[24];
    RtlZeroMemory(req, sizeof(req));
    wr_le32(req + 0u, DP_OWNER_USBC_PAN);
    wr_le32(req + 4u, 1u);
    wr_le32(req + 8u, DP_USBC_CMD_WRITE_REQ);
    wr_le32(req + 12u, cmd);
    wr_le32(req + 16u, arg);
    wr_le32(req + 20u, 0u);
    return NT_SUCCESS(broker_ioctl(pc, pc->SensorsTarget, DADA_PMIC_GLINK_TX_IOCTL, req, sizeof(req), NULL, 0u, 1000u));
}

BOOLEAN DpPmicUcsiReadBuf48(DP_PMIC_CLIENT *pc, dp_u8 out48[48], DP_PMIC_NOTIFY_CB cb, void *ctx) {
    if (!DpPmicIsSensorsOpen(pc) || dp_pmic_is_stopping(pc)) return FALSE;
    dp_u8 req[12];
    wr_le32(req + 0u, DP_OWNER_USBC);
    wr_le32(req + 4u, 1u);
    wr_le32(req + 8u, DP_UCSI_READ_BUF_REQ);
    if (!NT_SUCCESS(broker_ioctl(pc, pc->SensorsTarget, DADA_PMIC_GLINK_TX_IOCTL, req, sizeof(req), NULL, 0u, 1000u))) {
        return FALSE;
    }
    for (unsigned tries = 0; tries < 8u; tries++) {
        if (dp_pmic_is_stopping(pc)) return FALSE;
        if (!pop_rx(pc, 250u)) return FALSE;
        if (pc->RxBuf.Bytes >= 64u &&
            rd_le32(pc->RxBuf.Data) == DP_OWNER_USBC &&
            rd_le32(pc->RxBuf.Data + 8u) == DP_UCSI_READ_BUF_REQ) {
            dp_u32 rc = rd_le32(pc->RxBuf.Data + pc->RxBuf.Bytes - 4u);
            if (rc != 0u) return FALSE;
            RtlCopyMemory(out48, pc->RxBuf.Data + 12u, 48u);
            return TRUE;
        }
        dispatch_async(pc->RxBuf.Data, pc->RxBuf.Bytes, cb, ctx);
    }
    return FALSE;
}

static BOOLEAN ucsi_write_control(DP_PMIC_CLIENT *pc, dp_u64 ctrl, DP_PMIC_NOTIFY_CB cb, void *ctx) {
    if (!DpPmicIsSensorsOpen(pc) || dp_pmic_is_stopping(pc)) return FALSE;
    /* UCSI v1.1 write_buf_req: 12-byte hdr + 48-byte v1_buf + 4-byte reserved = 64 bytes */
    dp_u8 req[64];
    RtlZeroMemory(req, sizeof(req));
    wr_le32(req + 0u, DP_OWNER_USBC);
    wr_le32(req + 4u, 1u);
    wr_le32(req + 8u, DP_UCSI_WRITE_BUF_REQ);
    /* UCSI_CONTROL is at offset 8 inside v1_buf (i.e. req + 20) */
    wr_le32(req + 20u, (dp_u32)(ctrl & 0xffffffffULL));
    wr_le32(req + 24u, (dp_u32)(ctrl >> 32));
    if (!NT_SUCCESS(broker_ioctl(pc, pc->SensorsTarget, DADA_PMIC_GLINK_TX_IOCTL, req, sizeof(req), NULL, 0u, 1000u))) {
        return FALSE;
    }
    for (unsigned tries = 0; tries < 8u; tries++) {
        if (dp_pmic_is_stopping(pc)) return FALSE;
        if (!pop_rx(pc, 300u)) return FALSE;
        if (pc->RxBuf.Bytes >= 16u &&
            rd_le32(pc->RxBuf.Data) == DP_OWNER_USBC &&
            rd_le32(pc->RxBuf.Data + 8u) == DP_UCSI_WRITE_BUF_REQ) {
            return rd_le32(pc->RxBuf.Data + 12u) == 0u;
        }
        dispatch_async(pc->RxBuf.Data, pc->RxBuf.Bytes, cb, ctx);
    }
    return FALSE;
}

BOOLEAN DpPmicUcsiInit(DP_PMIC_CLIENT *pc, DP_PMIC_NOTIFY_CB cb, void *ctx) {
    dp_u8 buf[48];
    /* Step 1: Send UCSI_PPM_RESET (0x01) */
    if (!ucsi_write_control(pc, 0x01ULL, cb, ctx)) return FALSE;
    BOOLEAN reset_ok = FALSE;
    for (unsigned poll = 0; poll < 10u; poll++) {
        if (!dp_pmic_sleep_ms(pc, 30u)) return FALSE;
        if (!DpPmicUcsiReadBuf48(pc, buf, cb, ctx)) break;
        dp_u32 cci = rd_le32(buf + 4u);
        if (cci & (1u << 27)) { reset_ok = TRUE; break; } /* RESET_COMPLETE */
    }
    if (!reset_ok) return FALSE;

    /* Step 2: Send UCSI_SET_NOTIFICATION_ENABLE (0x05 | 0xFFFF << 16) */
    if (!ucsi_write_control(pc, 0x05ULL | (0xFFFFULL << 16), cb, ctx)) return FALSE;
    for (unsigned poll = 0; poll < 8u; poll++) {
        if (!dp_pmic_sleep_ms(pc, 20u)) return FALSE;
        if (!DpPmicUcsiReadBuf48(pc, buf, cb, ctx)) break;
        dp_u32 cci = rd_le32(buf + 4u);
        if (cci & (1u << 31)) break;
    }
    /* Step 3: ACK Command Complete (0x04 | BIT17) */
    (void)ucsi_write_control(pc, 0x04ULL | (1ULL << 17), cb, ctx);
    return TRUE;
}

BOOLEAN DpPmicUcsiGetConnectorStatus(
    DP_PMIC_CLIENT *pc,
    dp_u8 conn_num,
    DP_UCSI_CONN_STATUS *out_st,
    DP_PMIC_NOTIFY_CB cb,
    void *ctx
) {
    RtlZeroMemory(out_st, sizeof(*out_st));
    /* Step 1: Send UCSI_GET_CONNECTOR_STATUS (0x12) for connector conn_num */
    dp_u64 cmd = 0x12ULL | ((dp_u64)(conn_num & 0x7fu) << 16);
    if (!ucsi_write_control(pc, cmd, cb, ctx)) return FALSE;

    /* Step 2: Poll READ_BUF until CCI CommandComplete (bit 31) or Error (bit 29) */
    dp_u8 buf[48];
    BOOLEAN ok = FALSE;
    for (unsigned poll = 0; poll < 8u; poll++) {
        if (!dp_pmic_sleep_ms(pc, 15u)) return FALSE;
        if (!DpPmicUcsiReadBuf48(pc, buf, cb, ctx)) break;
        dp_u32 cci = rd_le32(buf + 4u);
        out_st->Version = rd_le16(buf + 0u);
        out_st->Cci = cci;
        if (cci & (1u << 29)) break; /* Error indicator */
        if (cci & (1u << 31)) {      /* Command Completed */
            const dp_u8 *mi = buf + 16u;
            dp_u32 dw0 = rd_le32(mi + 0u);
            dp_u32 rdo = rd_le32(mi + 4u);
            out_st->ConnStatusFlags = (dp_u16)((dw0 >> 16) & 0xffffu);
            out_st->Connected = (dp_u8)((dw0 >> 19) & 1u);
            out_st->PowerDir = (dp_u8)((dw0 >> 20) & 1u);
            out_st->PartnerFlags = (dp_u8)((dw0 >> 21) & 0xffu);
            out_st->PartnerType = (dp_u8)((dw0 >> 29) & 0x7u);
            out_st->Rdo = rdo;
            ok = TRUE;
            break;
        }
    }
    /* Step 3: Send UCSI_ACK_CC_CI (0x04) with Command Completed Ack (bit 17),
     * AND Connector Change Ack (bit 16) if CCI Connector Change Indicator (bits 1..7) is set! */
    dp_u64 ack = 0x04ULL | (1ULL << 17);
    if (out_st->Cci & 0xFEu) ack |= (1ULL << 16);
    (void)ucsi_write_control(pc, ack, cb, ctx);
    return ok;
}

static void decode_usb_pd_pdo(dp_u32 raw, DADA_PD_PDO *dst) {
    dp_u32 type = (raw >> 30) & 0x3u;
    if (type == 0u) {
        /* Fixed supply PDO: bits 19..10 = voltage (50mV units), bits 9..0 = current (10mA units) */
        dp_i32 v = (dp_i32)(((raw >> 10) & 0x3FFu) * 50u);
        dp_i32 c = (dp_i32)((raw & 0x3FFu) * 10u);
        dst->MinVoltMv = v;
        dst->MaxVoltMv = v;
        dst->MaxCurrMa = c;
    } else if (type == 3u && ((raw >> 28) & 0x3u) == 0u) {
        /* Augmented PDO (SPR PPS): bits 24..17 = max_v (100mV), bits 15..8 = min_v (100mV), bits 6..0 = max_i (50mA) */
        dst->MinVoltMv = (dp_i32)(((raw >> 8) & 0xFFu) * 100u);
        dst->MaxVoltMv = (dp_i32)(((raw >> 17) & 0xFFu) * 100u);
        dst->MaxCurrMa = (dp_i32)((raw & 0x7Fu) * 50u);
    }
}

BOOLEAN DpPmicUcsiGetSourcePdos(
    DP_PMIC_CLIENT *pc,
    dp_u8 conn_num,
    DADA_PD_PDO out_pdos[DADA_PD_MAX_PDOS],
    DP_PMIC_NOTIFY_CB cb,
    void *ctx
) {
    RtlZeroMemory(out_pdos, sizeof(DADA_PD_PDO) * DADA_PD_MAX_PDOS);
    unsigned found = 0u;

    /* UCSI_GET_PDOS (0x10):
     * bits 22..16 = connector, bit 23 = partner(1), bits 31..24 = pdo_offset,
     * bits 33..32 = num_pdos - 1 (up to 4 per request), bit 34 = source_pdos(1), bits 36..35 = source_cap_type(0) */
    for (unsigned pass = 0u; pass < 2u; pass++) {
        dp_u32 offset = pass * 4u;
        dp_u32 req_num = (pass == 0u) ? 4u : 3u;
        dp_u64 cmd = 0x10ULL
                   | ((dp_u64)(conn_num & 0x7fu) << 16)
                   | (1ULL << 23)
                   | ((dp_u64)offset << 24)
                   | ((dp_u64)(req_num - 1u) << 32)
                   | (1ULL << 34);
        if (!ucsi_write_control(pc, cmd, cb, ctx)) break;

        dp_u8 buf[48];
        dp_u32 last_cci = 0u;
        BOOLEAN ok = FALSE;
        for (unsigned poll = 0u; poll < 8u; poll++) {
            if (!dp_pmic_sleep_ms(pc, 15u)) return FALSE;
            if (!DpPmicUcsiReadBuf48(pc, buf, cb, ctx)) break;
            dp_u32 cci = rd_le32(buf + 4u);
            last_cci = cci;
            if (cci & (1u << 29)) break;
            if (cci & (1u << 31)) {
                dp_u32 dlen = (cci >> 8) & 0xFFu;
                unsigned n = dlen / 4u;
                if (n > req_num) n = req_num;
                for (unsigned i = 0u; i < n && (offset + i) < DADA_PD_MAX_PDOS; i++) {
                    dp_u32 raw = rd_le32(buf + 16u + i * 4u);
                    if (raw != 0u) {
                        decode_usb_pd_pdo(raw, &out_pdos[offset + i]);
                        if (out_pdos[offset + i].MaxVoltMv > 0) found++;
                    }
                }
                ok = (n == req_num);
                break;
            }
        }
        dp_u64 ack = 0x04ULL | (1ULL << 17);
        if (last_cci & 0xFEu) ack |= (1ULL << 16);
        (void)ucsi_write_control(pc, ack, cb, ctx);
        if (!ok) break;
    }
    return found > 0u;
}

BOOLEAN DpReadBatterySnapshot(DP_PMIC_CLIENT *pc, DB_SAMPLE *sample_out) {
    RtlZeroMemory(sample_out, sizeof(*sample_out));
    if (dp_pmic_is_stopping(pc)) return FALSE;
    if (!open_io_target(pc, pc->BatteryTarget, &pc->BatteryOpen, L"\\Device\\DadaBattery")) {
        return FALSE;
    }
    NTSTATUS st = broker_ioctl(
        pc, pc->BatteryTarget, DB_IOCTL,
        NULL, 0u, sample_out, sizeof(*sample_out), 1000u
    );
    if (!NT_SUCCESS(st)) {
        if (!dp_pmic_is_stopping(pc)) {
            close_io_target(pc, pc->BatteryTarget, &pc->BatteryOpen);
        }
        return FALSE;
    }
    return sample_out->valid != 0u;
}

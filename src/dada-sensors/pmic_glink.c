/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "pmic_glink.h"

#ifdef _KERNEL_MODE
#include "sensors.h"
#define pg_zero(p, n) RtlZeroMemory((p), (n))
#define pg_copy(d, s, n) RtlCopyMemory((d), (s), (n))
#else
#include <string.h>
#define pg_zero(p, n) memset((p), 0, (n))
#define pg_copy(d, s, n) memcpy((d), (s), (n))
#endif

static const char kPmicGlinkChannelName[] = "PMIC_RTR_ADSP_APPS";

static int pg_send_cmd(DADA_GLINK_SEND_FN send_fn, void *ctx, ds_u16 cmd, ds_u16 p1, ds_u32 p2) {
    const ds_u32 msg[2] = { (ds_u32)cmd | ((ds_u32)p1 << 16), p2 };
    return send_fn(ctx, (const ds_u8 *)msg, sizeof(msg));
}

static int pg_grant_intent(DADA_PMIC_GLINK_CORE *core, DADA_GLINK_SEND_FN send_fn, void *ctx, ds_u32 size) {
    if (core->LocalIid == 0xFFFFFFFFu) return 0;
    const ds_u32 next_iid = core->LocalIid + 1u;
    const ds_u32 pkt[4] = {
        GLINK_CMD_INTENT | (DADA_PMIC_CID << 16),
        1u,
        size,
        next_iid
    };
    if (!send_fn(ctx, (const ds_u8 *)pkt, sizeof(pkt))) return 0;
    core->LocalIid = next_iid;
    return 1;
}

static int pg_str_eq_channel(const ds_u8 *buf) {
    for (unsigned i = 0; i < sizeof(kPmicGlinkChannelName); i++) {
        if (buf[i] != (ds_u8)kPmicGlinkChannelName[i]) return 0;
    }
    return 1;
}

void DadaPmicCoreReset(DADA_PMIC_GLINK_CORE *core) {
    pg_zero(core, sizeof(*core));
}

void DadaPmicCoreFlushRx(DADA_PMIC_GLINK_CORE *core) {
    core->RxHead = 0;
    core->RxTail = 0;
    core->RxCount = 0;
    core->FragLen = 0;
    core->FragDrop = 0;
}

ds_u32 DadaPmicCoreCountFreeIntents(const DADA_PMIC_GLINK_CORE *core) {
    ds_u32 free_cnt = 0;
    for (ds_u32 i = 0; i < core->RemoteCount; i++) {
        if (core->RemoteFree[i]) free_cnt++;
    }
    return free_cnt;
}

void DadaPmicCorePoll(DADA_PMIC_GLINK_CORE *core, DADA_GLINK_SEND_FN send_fn, void *ctx) {
    if (!core->Opening) {
        ds_u8 open_pkt[32];
        const ds_u32 hdr[2] = { GLINK_CMD_OPEN | (DADA_PMIC_CID << 16), sizeof(kPmicGlinkChannelName) };
        pg_zero(open_pkt, sizeof(open_pkt));
        pg_copy(open_pkt, hdr, sizeof(hdr));
        pg_copy(open_pkt + 8, kPmicGlinkChannelName, sizeof(kPmicGlinkChannelName));
        if (send_fn(ctx, open_pkt, sizeof(open_pkt))) {
            core->Opening = 1u;
        }
    }
    if (core->Rcid != 0) {
        while (core->LocalIid < DADA_PMIC_LOCAL_INTENTS) {
            if (!pg_grant_intent(core, send_fn, ctx, DADA_PMIC_INTENT_SIZE)) break;
        }
    }
    if (core->Acked && core->Rcid != 0 && DadaPmicCoreCountFreeIntents(core) == 0 && !core->Requested) {
        if (pg_send_cmd(send_fn, ctx, GLINK_CMD_RX_INTENT_REQ, DADA_PMIC_CID, DADA_PMIC_GLINK_MAX_PKT)) {
            core->Requested = 1u;
        }
    }
}

static void pg_push_rx(DADA_PMIC_GLINK_CORE *core, const ds_u8 *data, ds_u32 len, int *rx_queued_out) {
    if (len == 0 || len > DADA_PMIC_GLINK_MAX_PKT) {
        core->RxDropped++;
        return;
    }
    if (core->RxCount >= DADA_PMIC_RX_RING_SLOTS) {
        /* Drop oldest slot so fresh async notifications/replies are never starved. */
        core->RxTail = (core->RxTail + 1u) % DADA_PMIC_RX_RING_SLOTS;
        core->RxCount--;
        core->RxDropped++;
    }
    DADA_PMIC_RX_SLOT *slot = &core->RxRing[core->RxHead];
    slot->Len = len;
    pg_copy(slot->Data, data, len);
    core->RxHead = (core->RxHead + 1u) % DADA_PMIC_RX_RING_SLOTS;
    core->RxCount++;
    core->RxPackets++;
    if (rx_queued_out) *rx_queued_out = 1;
}

int DadaPmicCoreHandleGlink(
    DADA_PMIC_GLINK_CORE *core,
    ds_u16 cmd,
    ds_u16 p1,
    ds_u32 p2,
    ds_u32 tail,
    const ds_u32 *frame,
    DADA_GLINK_FIFO_READ_FN read_fn,
    DADA_GLINK_SEND_FN send_fn,
    void *ctx,
    int *rx_queued_out
) {
    if (rx_queued_out) *rx_queued_out = 0;

    if (cmd == GLINK_CMD_OPEN) {
        ds_u8 name[32];
        ds_u32 nlen = p2 & 0xFFFFu;
        pg_zero(name, sizeof(name));
        if (nlen > 0) read_fn(ctx, tail + 8u, name, nlen < 31u ? nlen : 31u);
        if (!pg_str_eq_channel(name)) return 0;

        core->Rcid = p1;
        core->RemoteCount = 0;
        core->LocalIid = 0;
        core->Requested = 0;
        core->FragLen = 0;
        core->FragDrop = 0;
        (void)pg_send_cmd(send_fn, ctx, GLINK_CMD_OPEN_ACK, p1, 0);
        DadaPmicCorePoll(core, send_fn, ctx);
        return 1;
    }

    if (cmd == GLINK_CMD_OPEN_ACK && p1 == DADA_PMIC_CID) {
        core->Acked = 1u;
        DadaPmicCorePoll(core, send_fn, ctx);
        return 1;
    }

    if (cmd == GLINK_CMD_CLOSE_ACK && p1 == DADA_PMIC_CID) {
        core->Acked = 0;
        core->Opening = 0;
        core->Requested = 0;
        return 1;
    }

    if (!core->Rcid || p1 != core->Rcid) return 0;

    if (cmd == GLINK_CMD_INTENT) {
        core->Requested = 0;
        for (ds_u32 i = 0; i < p2; i++) {
            ds_u32 pair[2] = { 0, 0 };
            read_fn(ctx, tail + 8u + i * 8u, (ds_u8 *)pair, 8u);
            ds_u32 j = 0;
            while (j < core->RemoteCount && core->RemoteIid[j] != pair[1]) j++;
            if (j == DADA_PMIC_MAX_INTENTS) {
                for (ds_u32 k = 0; k < core->RemoteCount; k++) {
                    if (core->RemoteFree[k] && core->RemoteSize[k] < pair[0]) {
                        j = k;
                        break;
                    }
                }
            }
            if (j < DADA_PMIC_MAX_INTENTS) {
                core->RemoteSize[j] = pair[0];
                core->RemoteIid[j] = pair[1];
                core->RemoteFree[j] = 1u;
                if (j + 1u > core->RemoteCount) core->RemoteCount = j + 1u;
            }
        }
        return 1;
    }

    if (cmd == GLINK_CMD_INTENT_REQ_ACK) {
        if (!p2) core->Requested = 0;
        return 1;
    }

    if (cmd == GLINK_CMD_RX_DONE || cmd == GLINK_CMD_RX_DONE_REUSE) {
        for (ds_u32 i = 0; i < core->RemoteCount; i++) {
            if (core->RemoteIid[i] == p2) {
                if (cmd == GLINK_CMD_RX_DONE_REUSE) {
                    core->RemoteFree[i] = 1u;
                } else {
                    core->RemoteCount--;
                    core->RemoteIid[i] = core->RemoteIid[core->RemoteCount];
                    core->RemoteSize[i] = core->RemoteSize[core->RemoteCount];
                    core->RemoteFree[i] = core->RemoteFree[core->RemoteCount];
                }
                break;
            }
        }
        return 1;
    }

    if (cmd == GLINK_CMD_RX_INTENT_REQ) {
        ds_u32 grant_sz = p2 <= DADA_PMIC_INTENT_SIZE ? DADA_PMIC_INTENT_SIZE : 0u;
        int granted = grant_sz != 0 && pg_grant_intent(core, send_fn, ctx, grant_sz);
        (void)pg_send_cmd(send_fn, ctx, GLINK_CMD_INTENT_REQ_ACK, DADA_PMIC_CID, granted ? 1u : 0u);
        return 1;
    }

    if (cmd == GLINK_CMD_TX_DATA || cmd == GLINK_CMD_TX_DATA_CONT) {
        ds_u32 chunk = frame[0];
        ds_u32 left = frame[1];
        if (cmd == GLINK_CMD_TX_DATA) {
            core->FragIid = p2;
            core->FragLen = 0;
            core->FragDrop = 0;
        } else if (core->FragIid != p2) {
            core->FragDrop = 1u;
        }
        if (!core->FragDrop) {
            if (chunk <= DADA_PMIC_INTENT_SIZE - core->FragLen) {
                if (chunk > 0) {
                    read_fn(ctx, tail + 16u, core->FragBuf + core->FragLen, chunk);
                    core->FragLen += chunk;
                }
                if (left == 0) {
                    pg_push_rx(core, core->FragBuf, core->FragLen, rx_queued_out);
                    core->FragLen = 0;
                }
            } else {
                core->FragDrop = 1u;
                core->RxDropped++;
            }
        }
        if (left == 0) {
            core->FragLen = 0;
            core->FragDrop = 0;
        }
        return 1;
    }

    if (cmd == GLINK_CMD_CLOSE) {
        (void)pg_send_cmd(send_fn, ctx, GLINK_CMD_CLOSE_ACK, p1, 0);
        core->Rcid = 0;
        core->Acked = 0;
        core->Opening = 0;
        core->Requested = 0;
        core->RemoteCount = 0;
        core->LocalIid = 0;
        core->FragLen = 0;
        core->FragDrop = 0;
        return 1;
    }

    return 0;
}

int DadaPmicCoreSend(
    DADA_PMIC_GLINK_CORE *core,
    const ds_u8 *pkt,
    ds_u32 len,
    DADA_GLINK_SEND_FN send_fn,
    void *ctx
) {
    if (!pkt || len < 12u || len > DADA_PMIC_GLINK_MAX_PKT) return -1;
    if (!core->Acked || !core->Rcid) return 0;

    ds_u32 best = DADA_PMIC_MAX_INTENTS;
    for (ds_u32 i = 0; i < core->RemoteCount; i++) {
        if (core->RemoteFree[i] && core->RemoteSize[i] >= len) {
            if (best == DADA_PMIC_MAX_INTENTS || core->RemoteSize[i] < core->RemoteSize[best]) {
                best = i;
            }
        }
    }
    if (best == DADA_PMIC_MAX_INTENTS) {
        if (!core->Requested) {
            if (pg_send_cmd(send_fn, ctx, GLINK_CMD_RX_INTENT_REQ, DADA_PMIC_CID, len)) {
                core->Requested = 1u;
            }
        }
        return 0;
    }

    ds_u8 frame[16 + DADA_PMIC_GLINK_MAX_PKT];
    const ds_u32 hdr[4] = {
        GLINK_CMD_TX_DATA | (DADA_PMIC_CID << 16),
        core->RemoteIid[best],
        len,
        0u
    };
    pg_copy(frame, hdr, sizeof(hdr));
    pg_copy(frame + sizeof(hdr), pkt, len);
    if (!send_fn(ctx, frame, sizeof(hdr) + len)) return 0;

    core->RemoteFree[best] = 0;
    core->TxPackets++;
    return 1;
}

ds_u32 DadaPmicCorePopRx(
    DADA_PMIC_GLINK_CORE *core,
    ds_u8 *out_buf,
    ds_u32 out_cap,
    ds_u32 *remaining_out
) {
    if (core->RxCount == 0 || !out_buf) {
        if (remaining_out) *remaining_out = core->RxCount;
        return 0;
    }
    DADA_PMIC_RX_SLOT *slot = &core->RxRing[core->RxTail];
    if (out_cap < slot->Len) {
        if (remaining_out) *remaining_out = core->RxCount;
        return 0;
    }
    ds_u32 len = slot->Len;
    pg_copy(out_buf, slot->Data, len);
    core->RxTail = (core->RxTail + 1u) % DADA_PMIC_RX_RING_SLOTS;
    core->RxCount--;
    if (remaining_out) *remaining_out = core->RxCount;
    return len;
}

#ifdef _KERNEL_MODE

static struct {
    BOOLEAN Initialized;
    KSPIN_LOCK Lock;
    KEVENT RxEvent;
    volatile LONG64 ActiveUntil;
    DADA_PMIC_GLINK_CORE Core;
} gPmicBroker;

VOID DadaPmicGlinkInit(VOID) {
    if (gPmicBroker.Initialized) return;
    KeInitializeSpinLock(&gPmicBroker.Lock);
    KeInitializeEvent(&gPmicBroker.RxEvent, NotificationEvent, FALSE);
    DadaPmicCoreReset(&gPmicBroker.Core);
    gPmicBroker.ActiveUntil = 0;
    gPmicBroker.Initialized = TRUE;
}

VOID DadaPmicGlinkWakeWaiters(VOID) {
    if (gPmicBroker.Initialized) {
        KeSetEvent(&gPmicBroker.RxEvent, IO_NO_INCREMENT, FALSE);
    }
}

VOID DadaPmicGlinkOnStop(BOOLEAN version_ready, DADA_GLINK_SEND_FN send_fn, void *ctx) {
    if (!gPmicBroker.Initialized) return;
    KIRQL irql;
    KeAcquireSpinLock(&gPmicBroker.Lock, &irql);
    if (version_ready && gPmicBroker.Core.Acked) {
        (void)pg_send_cmd(send_fn, ctx, GLINK_CMD_CLOSE, DADA_PMIC_CID, 0);
    }
    DadaPmicCoreReset(&gPmicBroker.Core);
    gPmicBroker.ActiveUntil = 0;
    KeSetEvent(&gPmicBroker.RxEvent, IO_NO_INCREMENT, FALSE);
    KeReleaseSpinLock(&gPmicBroker.Lock, irql);
}

VOID DadaPmicGlinkPoll(BOOLEAN version_ready, BOOLEAN stopping, DADA_GLINK_SEND_FN send_fn, void *ctx) {
    if (!gPmicBroker.Initialized || !version_ready || stopping) return;
    KIRQL irql;
    KeAcquireSpinLock(&gPmicBroker.Lock, &irql);
    DadaPmicCorePoll(&gPmicBroker.Core, send_fn, ctx);
    KeReleaseSpinLock(&gPmicBroker.Lock, irql);
}

BOOLEAN DadaPmicGlinkHandle(
    USHORT cmd,
    USHORT p1,
    ULONG p2,
    ULONG tail,
    const ULONG *frame,
    DADA_GLINK_FIFO_READ_FN read_fn,
    DADA_GLINK_SEND_FN send_fn,
    void *ctx
) {
    if (!gPmicBroker.Initialized) return FALSE;
    int rx_queued = 0;
    KIRQL irql;
    KeAcquireSpinLock(&gPmicBroker.Lock, &irql);
    int handled = DadaPmicCoreHandleGlink(
        &gPmicBroker.Core, cmd, p1, p2, tail, (const ds_u32 *)frame,
        read_fn, send_fn, ctx, &rx_queued
    );
    if (rx_queued) {
        KeSetEvent(&gPmicBroker.RxEvent, IO_NO_INCREMENT, FALSE);
    }
    KeReleaseSpinLock(&gPmicBroker.Lock, irql);
    return handled ? TRUE : FALSE;
}

BOOLEAN DadaPmicGlinkIsActive(ULONGLONG now) {
    if (!gPmicBroker.Initialized) return FALSE;
    ULONGLONG until = (ULONGLONG)InterlockedCompareExchange64(&gPmicBroker.ActiveUntil, 0, 0);
    return now < until;
}

BOOLEAN DadaPmicGlinkHandleIoctl(
    WDFREQUEST request,
    size_t out_len,
    size_t in_len,
    ULONG code,
    BOOLEAN version_ready,
    DADA_GLINK_SEND_FN send_fn,
    void *ctx
) {
    if (code != DADA_PMIC_GLINK_STATUS_IOCTL &&
        code != DADA_PMIC_GLINK_TX_IOCTL &&
        code != DADA_PMIC_GLINK_RX_IOCTL) {
        return FALSE;
    }

    /* \Device\DadaSensorsRpc is already restricted by SDDL D:P(A;;GA;;;SY)(A;;GA;;;BA). */
    if (!gPmicBroker.Initialized) {
        WdfRequestComplete(request, STATUS_DEVICE_NOT_READY);
        return TRUE;
    }

    if (code == DADA_PMIC_GLINK_STATUS_IOCTL) {
        DADA_AUDIO_GPR_STATUS_REQ *req = NULL;
        DADA_AUDIO_GPR_STATUS_REP *rep = NULL;
        if (in_len < sizeof(*req) || out_len < sizeof(*rep)) {
            WdfRequestComplete(request, STATUS_BUFFER_TOO_SMALL);
            return TRUE;
        }
        NTSTATUS status = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
        if (NT_SUCCESS(status)) status = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
        if (!NT_SUCCESS(status)) {
            WdfRequestComplete(request, status);
            return TRUE;
        }
        if (req->Version != DADA_PMIC_GLINK_BROKER_VERSION) {
            WdfRequestComplete(request, STATUS_REVISION_MISMATCH);
            return TRUE;
        }

        RtlZeroMemory(rep, sizeof(*rep));
        rep->Size = sizeof(*rep);
        rep->Version = DADA_PMIC_GLINK_BROKER_VERSION;
        if (req->BootAdspIfNeeded && !DadaTransportIsAdspAlive()) {
            DADA_ADSP_BOOT_REPLY boot_rep;
            RtlZeroMemory(&boot_rep, sizeof(boot_rep));
            rep->BootAttempted = 1u;
            rep->BootNtStatus = (ds_i32)DadaAdspBootFromWindows(&boot_rep);
        }
        InterlockedExchange64(&gPmicBroker.ActiveUntil, (LONG64)(KeQueryInterruptTime() + 10000000ULL));

        KIRQL irql;
        KeAcquireSpinLock(&gPmicBroker.Lock, &irql);
        if (req->FlushRx) {
            DadaPmicCoreFlushRx(&gPmicBroker.Core);
            KeClearEvent(&gPmicBroker.RxEvent);
        }
        if (version_ready) {
            DadaPmicCorePoll(&gPmicBroker.Core, send_fn, ctx);
        }
        rep->AdspAlive = DadaTransportIsAdspAlive() ? 1u : 0u;
        rep->VersionReady = version_ready ? 1u : 0u;
        rep->ChannelOpening = gPmicBroker.Core.Opening;
        rep->ChannelAcked = gPmicBroker.Core.Acked;
        rep->Rcid = gPmicBroker.Core.Rcid;
        rep->LocalIntents = gPmicBroker.Core.LocalIid;
        rep->RemoteIntents = gPmicBroker.Core.RemoteCount;
        rep->RemoteFreeIntents = DadaPmicCoreCountFreeIntents(&gPmicBroker.Core);
        rep->TxPackets = gPmicBroker.Core.TxPackets;
        rep->RxPackets = gPmicBroker.Core.RxPackets;
        rep->RxDropped = gPmicBroker.Core.RxDropped;
        rep->RxQueued = gPmicBroker.Core.RxCount;
        KeReleaseSpinLock(&gPmicBroker.Lock, irql);

        DadaTransportWake();
        WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, sizeof(*rep));
        return TRUE;
    }

    if (code == DADA_PMIC_GLINK_TX_IOCTL) {
        if (in_len < 12u || in_len > DADA_PMIC_GLINK_MAX_PKT) {
            WdfRequestComplete(request, STATUS_INVALID_BUFFER_SIZE);
            return TRUE;
        }
        const ds_u8 *pkt = NULL;
        NTSTATUS status = WdfRequestRetrieveInputBuffer(request, in_len, (PVOID *)&pkt, NULL);
        if (!NT_SUCCESS(status)) {
            WdfRequestComplete(request, status);
            return TRUE;
        }
        if (!version_ready) {
            WdfRequestComplete(request, STATUS_DEVICE_NOT_READY);
            return TRUE;
        }

        InterlockedExchange64(&gPmicBroker.ActiveUntil, (LONG64)(KeQueryInterruptTime() + 10000000ULL));
        int rc = 0;
        for (ULONG attempt = 0; attempt < 50u; attempt++) {
            if (DadaTransportIsStopping()) {
                WdfRequestComplete(request, STATUS_DEVICE_NOT_READY);
                return TRUE;
            }
            KIRQL irql;
            KeAcquireSpinLock(&gPmicBroker.Lock, &irql);
            rc = DadaPmicCoreSend(&gPmicBroker.Core, pkt, (ds_u32)in_len, send_fn, ctx);
            KeReleaseSpinLock(&gPmicBroker.Lock, irql);
            if (rc != 0) break;

            DadaTransportWake();
            LARGE_INTEGER delay;
            delay.QuadPart = -10000LL; /* 1 ms retry */
            KeDelayExecutionThread(KernelMode, FALSE, &delay);
        }
        DadaTransportWake();
        WdfRequestCompleteWithInformation(
            request,
            rc > 0 ? STATUS_SUCCESS : (rc < 0 ? STATUS_INVALID_PARAMETER : STATUS_DEVICE_BUSY),
            rc > 0 ? in_len : 0
        );
        return TRUE;
    }

    /* DADA_PMIC_GLINK_RX_IOCTL */
    DADA_AUDIO_GPR_RX_REQ *req = NULL;
    DADA_AUDIO_GPR_RX_REP *rep = NULL;
    if (in_len < sizeof(*req) || out_len < sizeof(*rep)) {
        WdfRequestComplete(request, STATUS_BUFFER_TOO_SMALL);
        return TRUE;
    }
    NTSTATUS status = WdfRequestRetrieveInputBuffer(request, sizeof(*req), (PVOID *)&req, NULL);
    if (NT_SUCCESS(status)) status = WdfRequestRetrieveOutputBuffer(request, sizeof(*rep), (PVOID *)&rep, NULL);
    if (!NT_SUCCESS(status)) {
        WdfRequestComplete(request, status);
        return TRUE;
    }

    ULONG timeout_ms = req->TimeoutMs > 1000u ? 1000u : req->TimeoutMs;
    ULONGLONG now = KeQueryInterruptTime();
    ULONGLONG deadline = now + (ULONGLONG)timeout_ms * 10000ULL;
    InterlockedExchange64(&gPmicBroker.ActiveUntil, (LONG64)(now + 10000000ULL));

    RtlZeroMemory(rep, FIELD_OFFSET(DADA_AUDIO_GPR_RX_REP, Data));
    for (;;) {
        if (DadaTransportIsStopping()) {
            WdfRequestComplete(request, STATUS_DEVICE_NOT_READY);
            return TRUE;
        }
        KIRQL irql;
        KeAcquireSpinLock(&gPmicBroker.Lock, &irql);
        ds_u32 rem = 0;
        ds_u32 got = DadaPmicCorePopRx(&gPmicBroker.Core, rep->Data, DADA_PMIC_GLINK_MAX_PKT, &rem);
        rep->Bytes = got;
        rep->Remaining = rem;
        rep->RxPackets = gPmicBroker.Core.RxPackets;
        rep->RxDropped = gPmicBroker.Core.RxDropped;
        if (rem == 0) {
            KeClearEvent(&gPmicBroker.RxEvent);
        }
        KeReleaseSpinLock(&gPmicBroker.Lock, irql);

        if (got > 0) {
            WdfRequestCompleteWithInformation(
                request,
                STATUS_SUCCESS,
                FIELD_OFFSET(DADA_AUDIO_GPR_RX_REP, Data) + got
            );
            return TRUE;
        }
        now = KeQueryInterruptTime();
        if (timeout_ms == 0 || now >= deadline) {
            WdfRequestCompleteWithInformation(
                request,
                STATUS_TIMEOUT,
                FIELD_OFFSET(DADA_AUDIO_GPR_RX_REP, Data)
            );
            return TRUE;
        }

        DadaTransportWake();
        LARGE_INTEGER wait;
        wait.QuadPart = -(LONGLONG)(deadline - now);
        (VOID)KeWaitForSingleObject(&gPmicBroker.RxEvent, Executive, KernelMode, FALSE, &wait);
    }
}

#endif

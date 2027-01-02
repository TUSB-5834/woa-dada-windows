/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "audio_glink.h"

#ifdef _KERNEL_MODE
#include "sensors.h"
#define ag_zero(p, n) RtlZeroMemory((p), (n))
#define ag_copy(d, s, n) RtlCopyMemory((d), (s), (n))
#else
#include <string.h>
#define ag_zero(p, n) memset((p), 0, (n))
#define ag_copy(d, s, n) memcpy((d), (s), (n))
#endif

static int ag_send_cmd(DADA_GLINK_SEND_FN send_fn, void *ctx, ds_u16 cmd, ds_u16 p1, ds_u32 p2) {
    const ds_u32 msg[2] = { (ds_u32)cmd | ((ds_u32)p1 << 16), p2 };
    return send_fn(ctx, (const ds_u8 *)msg, sizeof(msg));
}

static int ag_grant_intent(DADA_AUDIO_GLINK_CORE *core, DADA_GLINK_SEND_FN send_fn, void *ctx, ds_u32 size) {
    if (core->LocalIid == 0xFFFFFFFFu) return 0;
    const ds_u32 next_iid = core->LocalIid + 1u;
    const ds_u32 pkt[4] = {
        GLINK_CMD_INTENT | (DADA_AUDIO_CID << 16),
        1u,
        size,
        next_iid
    };
    if (!send_fn(ctx, (const ds_u8 *)pkt, sizeof(pkt))) return 0;
    core->LocalIid = next_iid;
    return 1;
}

static int ag_str_eq_adsp_apps(const ds_u8 *buf) {
    static const char kName[] = "adsp_apps";
    for (unsigned i = 0; i < sizeof(kName); i++) {
        if (buf[i] != (ds_u8)kName[i]) return 0;
    }
    return 1;
}

void DadaAudioCoreReset(DADA_AUDIO_GLINK_CORE *core) {
    ag_zero(core, sizeof(*core));
}

void DadaAudioCoreFlushRx(DADA_AUDIO_GLINK_CORE *core) {
    core->RxHead = 0;
    core->RxTail = 0;
    core->RxCount = 0;
    core->FragLen = 0;
    core->FragDrop = 0;
}

ds_u32 DadaAudioCoreCountFreeIntents(const DADA_AUDIO_GLINK_CORE *core) {
    ds_u32 free_cnt = 0;
    for (ds_u32 i = 0; i < core->RemoteCount; i++) {
        if (core->RemoteFree[i]) free_cnt++;
    }
    return free_cnt;
}

void DadaAudioCorePoll(DADA_AUDIO_GLINK_CORE *core, DADA_GLINK_SEND_FN send_fn, void *ctx) {
    if (!core->Opening) {
        static const char kName[] = "adsp_apps";
        ds_u8 open_pkt[24];
        const ds_u32 hdr[2] = { GLINK_CMD_OPEN | (DADA_AUDIO_CID << 16), sizeof(kName) };
        ag_zero(open_pkt, sizeof(open_pkt));
        ag_copy(open_pkt, hdr, sizeof(hdr));
        ag_copy(open_pkt + 8, kName, sizeof(kName));
        if (send_fn(ctx, open_pkt, sizeof(open_pkt))) {
            core->Opening = 1u;
        }
    }
    if (core->Rcid != 0) {
        while (core->LocalIid < DADA_AUDIO_LOCAL_INTENTS) {
            if (!ag_grant_intent(core, send_fn, ctx, DADA_AUDIO_INTENT_SIZE)) break;
        }
    }
    if (core->Acked && core->Rcid != 0 && DadaAudioCoreCountFreeIntents(core) == 0 && !core->Requested) {
        if (ag_send_cmd(send_fn, ctx, GLINK_CMD_RX_INTENT_REQ, DADA_AUDIO_CID, DADA_AUDIO_GPR_MAX_PKT)) {
            core->Requested = 1u;
        }
    }
}

static void ag_push_rx(DADA_AUDIO_GLINK_CORE *core, const ds_u8 *data, ds_u32 len, int *rx_queued_out) {
    if (len == 0 || len > DADA_AUDIO_GPR_MAX_PKT) {
        core->RxDropped++;
        return;
    }
    if (core->RxCount >= DADA_AUDIO_RX_RING_SLOTS) {
        core->RxDropped++;
        return;
    }
    DADA_AUDIO_RX_SLOT *slot = &core->RxRing[core->RxHead];
    slot->Len = len;
    ag_copy(slot->Data, data, len);
    core->RxHead = (core->RxHead + 1u) % DADA_AUDIO_RX_RING_SLOTS;
    core->RxCount++;
    core->RxPackets++;
    if (rx_queued_out) *rx_queued_out = 1;
}

int DadaAudioCoreHandleGlink(
    DADA_AUDIO_GLINK_CORE *core,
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
        ag_zero(name, sizeof(name));
        if (nlen > 0) read_fn(ctx, tail + 8u, name, nlen < 31u ? nlen : 31u);
        if (!ag_str_eq_adsp_apps(name)) return 0;

        core->Rcid = p1;
        core->RemoteCount = 0;
        core->LocalIid = 0;
        core->Requested = 0;
        core->FragLen = 0;
        core->FragDrop = 0;
        (void)ag_send_cmd(send_fn, ctx, GLINK_CMD_OPEN_ACK, p1, 0);
        DadaAudioCorePoll(core, send_fn, ctx);
        return 1;
    }

    if (cmd == GLINK_CMD_OPEN_ACK && p1 == DADA_AUDIO_CID) {
        core->Acked = 1u;
        DadaAudioCorePoll(core, send_fn, ctx);
        return 1;
    }

    if (cmd == GLINK_CMD_CLOSE_ACK && p1 == DADA_AUDIO_CID) {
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
            if (j == DADA_AUDIO_MAX_INTENTS) {
                for (ds_u32 k = 0; k < core->RemoteCount; k++) {
                    if (core->RemoteFree[k] && core->RemoteSize[k] < pair[0]) {
                        j = k;
                        break;
                    }
                }
            }
            if (j < DADA_AUDIO_MAX_INTENTS) {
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
        ds_u32 grant_sz = p2 <= DADA_AUDIO_INTENT_SIZE ? DADA_AUDIO_INTENT_SIZE : 0u;
        int granted = grant_sz != 0 && ag_grant_intent(core, send_fn, ctx, grant_sz);
        (void)ag_send_cmd(send_fn, ctx, GLINK_CMD_INTENT_REQ_ACK, DADA_AUDIO_CID, granted ? 1u : 0u);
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
            if (chunk <= DADA_AUDIO_INTENT_SIZE - core->FragLen) {
                if (chunk > 0) {
                    read_fn(ctx, tail + 16u, core->FragBuf + core->FragLen, chunk);
                    core->FragLen += chunk;
                }
                if (left == 0) {
                    ag_push_rx(core, core->FragBuf, core->FragLen, rx_queued_out);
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
        (void)ag_send_cmd(send_fn, ctx, GLINK_CMD_CLOSE_ACK, p1, 0);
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

int DadaAudioCoreSendGpr(
    DADA_AUDIO_GLINK_CORE *core,
    const ds_u8 *pkt,
    ds_u32 len,
    DADA_GLINK_SEND_FN send_fn,
    void *ctx
) {
    if (!pkt || len < 24u || len > DADA_AUDIO_GPR_MAX_PKT) return -1;
    if (!core->Acked || !core->Rcid) return 0;

    ds_u32 best = DADA_AUDIO_MAX_INTENTS;
    for (ds_u32 i = 0; i < core->RemoteCount; i++) {
        if (core->RemoteFree[i] && core->RemoteSize[i] >= len) {
            if (best == DADA_AUDIO_MAX_INTENTS || core->RemoteSize[i] < core->RemoteSize[best]) {
                best = i;
            }
        }
    }
    if (best == DADA_AUDIO_MAX_INTENTS) {
        if (!core->Requested) {
            if (ag_send_cmd(send_fn, ctx, GLINK_CMD_RX_INTENT_REQ, DADA_AUDIO_CID, len)) {
                core->Requested = 1u;
            }
        }
        return 0;
    }

    ds_u8 frame[16 + DADA_AUDIO_GPR_MAX_PKT];
    const ds_u32 hdr[4] = {
        GLINK_CMD_TX_DATA | (DADA_AUDIO_CID << 16),
        core->RemoteIid[best],
        len,
        0u
    };
    ag_copy(frame, hdr, sizeof(hdr));
    ag_copy(frame + sizeof(hdr), pkt, len);
    if (!send_fn(ctx, frame, sizeof(hdr) + len)) return 0;

    core->RemoteFree[best] = 0;
    core->TxPackets++;
    return 1;
}

ds_u32 DadaAudioCorePopRx(
    DADA_AUDIO_GLINK_CORE *core,
    ds_u8 *out_buf,
    ds_u32 out_cap,
    ds_u32 *remaining_out
) {
    if (core->RxCount == 0 || !out_buf) {
        if (remaining_out) *remaining_out = core->RxCount;
        return 0;
    }
    DADA_AUDIO_RX_SLOT *slot = &core->RxRing[core->RxTail];
    if (out_cap < slot->Len) {
        if (remaining_out) *remaining_out = core->RxCount;
        return 0;
    }
    ds_u32 len = slot->Len;
    ag_copy(out_buf, slot->Data, len);
    core->RxTail = (core->RxTail + 1u) % DADA_AUDIO_RX_RING_SLOTS;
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
    DADA_AUDIO_GLINK_CORE Core;
} gAudioBroker;

VOID DadaAudioGlinkInit(VOID) {
    if (gAudioBroker.Initialized) return;
    KeInitializeSpinLock(&gAudioBroker.Lock);
    KeInitializeEvent(&gAudioBroker.RxEvent, NotificationEvent, FALSE);
    DadaAudioCoreReset(&gAudioBroker.Core);
    gAudioBroker.ActiveUntil = 0;
    gAudioBroker.Initialized = TRUE;
}

VOID DadaAudioGlinkWakeWaiters(VOID) {
    if (gAudioBroker.Initialized) {
        KeSetEvent(&gAudioBroker.RxEvent, IO_NO_INCREMENT, FALSE);
    }
}

VOID DadaAudioGlinkOnStop(BOOLEAN version_ready, DADA_GLINK_SEND_FN send_fn, void *ctx) {
    if (!gAudioBroker.Initialized) return;
    KIRQL irql;
    KeAcquireSpinLock(&gAudioBroker.Lock, &irql);
    if (version_ready && gAudioBroker.Core.Acked) {
        (void)ag_send_cmd(send_fn, ctx, GLINK_CMD_CLOSE, DADA_AUDIO_CID, 0);
    }
    DadaAudioCoreReset(&gAudioBroker.Core);
    gAudioBroker.ActiveUntil = 0;
    KeSetEvent(&gAudioBroker.RxEvent, IO_NO_INCREMENT, FALSE);
    KeReleaseSpinLock(&gAudioBroker.Lock, irql);
}

VOID DadaAudioGlinkPoll(BOOLEAN version_ready, BOOLEAN stopping, DADA_GLINK_SEND_FN send_fn, void *ctx) {
    if (!gAudioBroker.Initialized || !version_ready || stopping) return;
    KIRQL irql;
    KeAcquireSpinLock(&gAudioBroker.Lock, &irql);
    DadaAudioCorePoll(&gAudioBroker.Core, send_fn, ctx);
    KeReleaseSpinLock(&gAudioBroker.Lock, irql);
}

BOOLEAN DadaAudioGlinkHandle(
    USHORT cmd,
    USHORT p1,
    ULONG p2,
    ULONG tail,
    const ULONG *frame,
    DADA_GLINK_FIFO_READ_FN read_fn,
    DADA_GLINK_SEND_FN send_fn,
    void *ctx
) {
    if (!gAudioBroker.Initialized) return FALSE;
    int rx_queued = 0;
    KIRQL irql;
    KeAcquireSpinLock(&gAudioBroker.Lock, &irql);
    int handled = DadaAudioCoreHandleGlink(
        &gAudioBroker.Core, cmd, p1, p2, tail, (const ds_u32 *)frame,
        read_fn, send_fn, ctx, &rx_queued
    );
    if (rx_queued) {
        KeSetEvent(&gAudioBroker.RxEvent, IO_SOUND_INCREMENT, FALSE);
    }
    KeReleaseSpinLock(&gAudioBroker.Lock, irql);
    return handled ? TRUE : FALSE;
}

BOOLEAN DadaAudioGlinkIsActive(ULONGLONG now) {
    if (!gAudioBroker.Initialized) return FALSE;
    ULONGLONG until = (ULONGLONG)InterlockedCompareExchange64(&gAudioBroker.ActiveUntil, 0, 0);
    return now < until;
}

BOOLEAN DadaAudioGlinkHandleIoctl(
    WDFREQUEST request,
    size_t out_len,
    size_t in_len,
    ULONG code,
    BOOLEAN version_ready,
    DADA_GLINK_SEND_FN send_fn,
    void *ctx
) {
    if (code != DADA_AUDIO_GPR_STATUS_IOCTL &&
        code != DADA_AUDIO_GPR_TX_IOCTL &&
        code != DADA_AUDIO_GPR_RX_IOCTL) {
        return FALSE;
    }

    if (WdfRequestGetRequestorMode(request) != KernelMode) {
        WdfRequestComplete(request, STATUS_ACCESS_DENIED);
        return TRUE;
    }
    if (!gAudioBroker.Initialized) {
        WdfRequestComplete(request, STATUS_DEVICE_NOT_READY);
        return TRUE;
    }

    if (code == DADA_AUDIO_GPR_STATUS_IOCTL) {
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
        if (req->Version != DADA_AUDIO_GPR_BROKER_VERSION) {
            WdfRequestComplete(request, STATUS_REVISION_MISMATCH);
            return TRUE;
        }

        RtlZeroMemory(rep, sizeof(*rep));
        rep->Size = sizeof(*rep);
        rep->Version = DADA_AUDIO_GPR_BROKER_VERSION;
        if (req->BootAdspIfNeeded && !DadaTransportIsAdspAlive()) {
            DADA_ADSP_BOOT_REPLY boot_rep;
            RtlZeroMemory(&boot_rep, sizeof(boot_rep));
            rep->BootAttempted = 1u;
            rep->BootNtStatus = (ds_i32)DadaAdspBootFromWindows(&boot_rep);
        }
        InterlockedExchange64(&gAudioBroker.ActiveUntil, (LONG64)(KeQueryInterruptTime() + 5000000ULL));

        KIRQL irql;
        KeAcquireSpinLock(&gAudioBroker.Lock, &irql);
        if (req->FlushRx) {
            DadaAudioCoreFlushRx(&gAudioBroker.Core);
            KeClearEvent(&gAudioBroker.RxEvent);
        }
        if (version_ready) {
            DadaAudioCorePoll(&gAudioBroker.Core, send_fn, ctx);
        }
        rep->AdspAlive = DadaTransportIsAdspAlive() ? 1u : 0u;
        rep->VersionReady = version_ready ? 1u : 0u;
        rep->ChannelOpening = gAudioBroker.Core.Opening;
        rep->ChannelAcked = gAudioBroker.Core.Acked;
        rep->Rcid = gAudioBroker.Core.Rcid;
        rep->LocalIntents = gAudioBroker.Core.LocalIid;
        rep->RemoteIntents = gAudioBroker.Core.RemoteCount;
        rep->RemoteFreeIntents = DadaAudioCoreCountFreeIntents(&gAudioBroker.Core);
        rep->TxPackets = gAudioBroker.Core.TxPackets;
        rep->RxPackets = gAudioBroker.Core.RxPackets;
        rep->RxDropped = gAudioBroker.Core.RxDropped;
        rep->RxQueued = gAudioBroker.Core.RxCount;
        KeReleaseSpinLock(&gAudioBroker.Lock, irql);

        DadaTransportWake();
        WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, sizeof(*rep));
        return TRUE;
    }

    if (code == DADA_AUDIO_GPR_TX_IOCTL) {
        if (in_len < 24u || in_len > DADA_AUDIO_GPR_MAX_PKT) {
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

        InterlockedExchange64(&gAudioBroker.ActiveUntil, (LONG64)(KeQueryInterruptTime() + 5000000ULL));
        int rc = 0;
        for (ULONG attempt = 0; attempt < 50u; attempt++) {
            if (DadaTransportIsStopping()) {
                WdfRequestComplete(request, STATUS_DEVICE_NOT_READY);
                return TRUE;
            }
            KIRQL irql;
            KeAcquireSpinLock(&gAudioBroker.Lock, &irql);
            rc = DadaAudioCoreSendGpr(&gAudioBroker.Core, pkt, (ds_u32)in_len, send_fn, ctx);
            KeReleaseSpinLock(&gAudioBroker.Lock, irql);
            if (rc != 0) break;

            DadaTransportWake();
            LARGE_INTEGER delay;
            delay.QuadPart = -10000LL; /* 1 ms retry while waiting for remote intent reuse */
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

    /* DADA_AUDIO_GPR_RX_IOCTL */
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

    ULONG timeout_ms = req->TimeoutMs > 250u ? 250u : req->TimeoutMs;
    ULONGLONG now = KeQueryInterruptTime();
    ULONGLONG deadline = now + (ULONGLONG)timeout_ms * 10000ULL;
    InterlockedExchange64(&gAudioBroker.ActiveUntil, (LONG64)(now + 5000000ULL));

    RtlZeroMemory(rep, FIELD_OFFSET(DADA_AUDIO_GPR_RX_REP, Data));
    for (;;) {
        if (DadaTransportIsStopping()) {
            WdfRequestComplete(request, STATUS_DEVICE_NOT_READY);
            return TRUE;
        }
        KIRQL irql;
        KeAcquireSpinLock(&gAudioBroker.Lock, &irql);
        ds_u32 rem = 0;
        ds_u32 got = DadaAudioCorePopRx(&gAudioBroker.Core, rep->Data, DADA_AUDIO_GPR_MAX_PKT, &rem);
        rep->Bytes = got;
        rep->Remaining = rem;
        rep->RxPackets = gAudioBroker.Core.RxPackets;
        rep->RxDropped = gAudioBroker.Core.RxDropped;
        if (rem == 0) {
            KeClearEvent(&gAudioBroker.RxEvent);
        }
        KeReleaseSpinLock(&gAudioBroker.Lock, irql);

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
        (VOID)KeWaitForSingleObject(&gAudioBroker.RxEvent, Executive, KernelMode, FALSE, &wait);
    }
}

#endif

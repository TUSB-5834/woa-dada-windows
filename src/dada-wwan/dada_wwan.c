/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * KMDF 1.33 + NetAdapterCx 2.5 cellular Ethernet-to-QMAPv5 bridge driver
 * for Xiaomi 15 (dada, ROOT\DADAWWAN).
 *
 * Safety invariants:
 *  - Zero hardware touch / zero threads / zero \Device\DadaModem access at OS boot.
 *  - Starts in MediaConnectStateDisconnected until DADA_WWAN_SET_LINK_IOCTL(LinkUp=1).
 *  - Translates Ethernet IPv4 + synthetic ARP gateway <-> QMAP v5/v1 over \Device\DadaModem.
 */
#include <ntifs.h>
#include <wdf.h>
#include <netadaptercx.h>
#include <net/ringcollection.h>
#include <net/virtualaddress.h>
#include "wwan_abi.h"
#include "../dada-modem/proto.h"

#define WWAN_TAG            'WdaD'
#define WWAN_TX_SLOTS       64u
#define WWAN_RX_SLOTS       128u
#define WWAN_MAX_ETH_FRAME  1536u

DRIVER_INITIALIZE DriverEntry;
DRIVER_INITIALIZE DadaWwanEntry;
DRIVER_INITIALIZE FxDriverEntry;
void __security_init_cookie(void);

static const UCHAR kLocalMac[6] = { 0x02u, 0xDAu, 0xDAu, 0x56u, 0x00u, 0x01u };
static const UCHAR kGwMac[6]    = { 0x02u, 0xDAu, 0xDAu, 0x56u, 0x00u, 0xFEu };

typedef struct {
    ULONG Length;
    UCHAR Bytes[WWAN_MAX_ETH_FRAME];
} WWAN_FRAME;

typedef struct _WWAN_STATE {
    WDFDEVICE Device;
    NETADAPTER Adapter;
    KSPIN_LOCK Lock;
    KMUTEX StateMutex;
    KEVENT TxEvent;

    NETPACKETQUEUE TxQueue;
    NETPACKETQUEUE RxQueue;
    BOOLEAN TxRunning;
    BOOLEAN TxArmed;
    BOOLEAN RxRunning;
    BOOLEAN RxArmed;
    BOOLEAN AdapterStarted;
    BOOLEAN LinkUp;
    volatile LONG Stopping;
    volatile LONG ModemConnected;
    volatile LONG LastModemStatus;

    ULONG Ipv4HostOrder;
    ULONG GwHostOrder;
    ULONG Mtu;
    ULONG MuxId;
    ULONG AggrProto;

    ULONG TxHead;
    ULONG TxTail;
    ULONG TxGen;
    ULONG RxHead;
    ULONG RxTail;
    WWAN_FRAME *TxRing;
    WWAN_FRAME *RxRing;

    PKTHREAD TxThread;
    PKTHREAD RxThread;

    volatile LONG64 TxEthFrames;
    volatile LONG64 TxIpv4Sent;
    volatile LONG64 TxArpReplies;
    volatile LONG64 TxDropped;
    volatile LONG64 RxQmapBatches;
    volatile LONG64 RxIpv4Delivered;
    volatile LONG64 RxDropped;
} WWAN_STATE;

typedef struct {
    WWAN_STATE *S;
} WWAN_DEV_CTX;
WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(WWAN_DEV_CTX, WwanGetDevCtx);

typedef struct {
    WWAN_STATE *S;
} WWAN_ADAPTER_CTX;
WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(WWAN_ADAPTER_CTX, WwanGetAdapterCtx);

typedef struct {
    WWAN_STATE *S;
    BOOLEAN IsRx;
    const NET_RING_COLLECTION *Rings;
    NET_EXTENSION VaExt;
} WWAN_QUEUE_CTX;
WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(WWAN_QUEUE_CTX, WwanGetQueueCtx);

static VOID WwanSleepMs(ULONG ms) {
    LARGE_INTEGER dt;
    dt.QuadPart = -10000LL * (LONGLONG)ms;
    KeDelayExecutionThread(KernelMode, FALSE, &dt);
}

static VOID WwanNotifyTx(WWAN_STATE *s) {
    NETPACKETQUEUE notify = NULL;
    KIRQL irql;
    KeAcquireSpinLock(&s->Lock, &irql);
    if (s->TxQueue && s->TxRunning && s->TxArmed && ((s->TxHead + 1u) % WWAN_TX_SLOTS) != s->TxTail) {
        s->TxArmed = FALSE;
        notify = s->TxQueue;
        WdfObjectReference(notify);
    }
    KeReleaseSpinLock(&s->Lock, irql);
    if (notify) {
        NetTxQueueNotifyMoreCompletedPacketsAvailable(notify);
        WdfObjectDereference(notify);
    }
}

static BOOLEAN WwanEnqueueRxEth(WWAN_STATE *s, const UCHAR *eth, ULONG len) {
    if (!s || !s->RxRing || !eth || len < 14u || len > WWAN_MAX_ETH_FRAME) return FALSE;
    BOOLEAN pushed = FALSE;
    NETPACKETQUEUE notify = NULL;
    KIRQL irql;
    KeAcquireSpinLock(&s->Lock, &irql);
    ULONG next = (s->RxHead + 1u) % WWAN_RX_SLOTS;
    if (next != s->RxTail && s->LinkUp) {
        WWAN_FRAME *slot = &s->RxRing[s->RxHead];
        RtlCopyMemory(slot->Bytes, eth, len);
        slot->Length = len;
        s->RxHead = next;
        pushed = TRUE;
        if (s->RxQueue && s->RxRunning && s->RxArmed) {
            s->RxArmed = FALSE;
            notify = s->RxQueue;
            WdfObjectReference(notify);
        }
    }
    KeReleaseSpinLock(&s->Lock, irql);
    if (notify) {
        NetRxQueueNotifyMoreReceivedPacketsAvailable(notify);
        WdfObjectDereference(notify);
    }
    if (!pushed) InterlockedIncrement64(&s->RxDropped);
    return pushed;
}

static NTSTATUS WwanOpenModemHandle(HANDLE *out_handle) {
    *out_handle = NULL;
    UNICODE_STRING name;
    RtlInitUnicodeString(&name, L"\\Device\\DadaModem");
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, &name, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    IO_STATUS_BLOCK iosb;
    RtlZeroMemory(&iosb, sizeof(iosb));
    return ZwCreateFile(out_handle, GENERIC_READ | GENERIC_WRITE | SYNCHRONIZE, &oa, &iosb, NULL,
                        FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ | FILE_SHARE_WRITE, FILE_OPEN,
                        FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0);
}

static VOID WwanTxThreadFn(PVOID ctx) {
    WWAN_STATE *s = (WWAN_STATE *)ctx;
    UCHAR *qmap_buf = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, DADA_MODEM_MAX_IPA_TX, WWAN_TAG);
    UCHAR *eth_copy = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, WWAN_MAX_ETH_FRAME, WWAN_TAG);
    UCHAR arp_rep[64];
    HANDLE hmod = NULL;

    if (!qmap_buf || !eth_copy) {
        if (qmap_buf) ExFreePoolWithTag(qmap_buf, WWAN_TAG);
        if (eth_copy) ExFreePoolWithTag(eth_copy, WWAN_TAG);
        PsTerminateSystemThread(STATUS_INSUFFICIENT_RESOURCES);
        return;
    }

    while (!InterlockedCompareExchange(&s->Stopping, 0, 0)) {
        ULONG eth_len = 0;
        ULONG local_ip = 0, gw_ip = 0, mux_id = 1u, aggr = DADA_WDA_AGGR_QMAPV5;
        BOOLEAN have_pkt = FALSE;

        KIRQL irql;
        KeAcquireSpinLock(&s->Lock, &irql);
        if (s->TxRing && s->TxTail != s->TxHead) {
            WWAN_FRAME *slot = &s->TxRing[s->TxTail];
            eth_len = slot->Length;
            if (eth_len <= WWAN_MAX_ETH_FRAME) {
                RtlCopyMemory(eth_copy, slot->Bytes, eth_len);
                have_pkt = TRUE;
            }
            s->TxTail = (s->TxTail + 1u) % WWAN_TX_SLOTS;
            local_ip = s->Ipv4HostOrder;
            gw_ip = s->GwHostOrder;
            mux_id = s->MuxId ? s->MuxId : 1u;
            aggr = s->AggrProto ? s->AggrProto : DADA_WDA_AGGR_QMAPV5;
        }
        KeReleaseSpinLock(&s->Lock, irql);

        if (!have_pkt) {
            LARGE_INTEGER to;
            to.QuadPart = -10000LL * 50LL; /* 50 ms */
            KeWaitForSingleObject(&s->TxEvent, Executive, KernelMode, FALSE, &to);
            continue;
        }

        WwanNotifyTx(s);
        InterlockedIncrement64(&s->TxEthFrames);

        dm_u32 qlen = 0, alen = 0;
        int kind = DadaWwanHandleTxEth(eth_copy, eth_len, kLocalMac, kGwMac,
                                       local_ip, gw_ip, (dm_u8)mux_id, aggr,
                                       qmap_buf, DADA_MODEM_MAX_IPA_TX, &qlen,
                                       arp_rep, sizeof(arp_rep), &alen);
        if (kind == 2 && alen > 0u) {
            if (WwanEnqueueRxEth(s, arp_rep, alen)) {
                InterlockedIncrement64(&s->TxArpReplies);
            }
        } else if (kind == 1 && qlen > 0u) {
            if (!hmod) {
                NTSTATUS ost = WwanOpenModemHandle(&hmod);
                InterlockedExchange(&s->LastModemStatus, (LONG)ost);
                InterlockedExchange(&s->ModemConnected, NT_SUCCESS(ost) ? 1 : 0);
            }
            if (hmod) {
                IO_STATUS_BLOCK iosb;
                RtlZeroMemory(&iosb, sizeof(iosb));
                NTSTATUS st = ZwDeviceIoControlFile(hmod, NULL, NULL, NULL, &iosb,
                                                    DADA_MODEM_IPA_TX_IOCTL,
                                                    qmap_buf, qlen, NULL, 0);
                InterlockedExchange(&s->LastModemStatus, (LONG)st);
                if (NT_SUCCESS(st)) {
                    InterlockedIncrement64(&s->TxIpv4Sent);
                } else {
                    InterlockedIncrement64(&s->TxDropped);
                    if (st == STATUS_DEVICE_NOT_READY || st == STATUS_INVALID_HANDLE) {
                        ZwClose(hmod);
                        hmod = NULL;
                        InterlockedExchange(&s->ModemConnected, 0);
                    }
                }
            } else {
                InterlockedIncrement64(&s->TxDropped);
            }
        }
    }

    if (hmod) ZwClose(hmod);
    ExFreePoolWithTag(qmap_buf, WWAN_TAG);
    ExFreePoolWithTag(eth_copy, WWAN_TAG);
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID WwanRxThreadFn(PVOID ctx) {
    WWAN_STATE *s = (WWAN_STATE *)ctx;
    DADA_MODEM_IPA_RX_REP *rx_rep = (DADA_MODEM_IPA_RX_REP *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*rx_rep), WWAN_TAG);
    UCHAR *eth_buf = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, WWAN_MAX_ETH_FRAME, WWAN_TAG);
    HANDLE hmod = NULL;

    if (!rx_rep || !eth_buf) {
        if (rx_rep) ExFreePoolWithTag(rx_rep, WWAN_TAG);
        if (eth_buf) ExFreePoolWithTag(eth_buf, WWAN_TAG);
        PsTerminateSystemThread(STATUS_INSUFFICIENT_RESOURCES);
        return;
    }

    while (!InterlockedCompareExchange(&s->Stopping, 0, 0)) {
        if (!hmod) {
            NTSTATUS ost = WwanOpenModemHandle(&hmod);
            InterlockedExchange(&s->LastModemStatus, (LONG)ost);
            InterlockedExchange(&s->ModemConnected, NT_SUCCESS(ost) ? 1 : 0);
            if (!NT_SUCCESS(ost)) {
                WwanSleepMs(200);
                continue;
            }
        }

        DADA_MODEM_RX_REQ req;
        req.TimeoutMs = 100u;
        req.Reserved = 0u;
        IO_STATUS_BLOCK iosb;
        RtlZeroMemory(&iosb, sizeof(iosb));
        NTSTATUS st = ZwDeviceIoControlFile(hmod, NULL, NULL, NULL, &iosb,
                                            DADA_MODEM_IPA_RX_IOCTL,
                                            &req, sizeof(req), rx_rep, sizeof(*rx_rep));
        if (st == STATUS_TIMEOUT || st == STATUS_IO_TIMEOUT) {
            continue;
        }
        if (!NT_SUCCESS(st)) {
            InterlockedExchange(&s->LastModemStatus, (LONG)st);
            if (st != STATUS_DEVICE_NOT_READY) {
                ZwClose(hmod);
                hmod = NULL;
                InterlockedExchange(&s->ModemConnected, 0);
            }
            WwanSleepMs(100);
            continue;
        }

        if (rx_rep->Bytes == 0u || rx_rep->Bytes > DADA_MODEM_MAX_IPA_RX) continue;
        InterlockedIncrement64(&s->RxQmapBatches);

        dm_u32 cur = 0u;
        DADA_QMAP_FRAME f;
        while (DadaQmapNextFrame(rx_rep->Data, rx_rep->Bytes, &cur, &f)) {
            if (f.IsCmd || f.PayloadLen < 20u) continue;
            dm_u32 elen = DadaWwanWrapRxIpv4(rx_rep->Data + f.PayloadOff, f.PayloadLen,
                                             kLocalMac, kGwMac, eth_buf, WWAN_MAX_ETH_FRAME);
            if (elen > 0u) {
                if (WwanEnqueueRxEth(s, eth_buf, elen)) {
                    InterlockedIncrement64(&s->RxIpv4Delivered);
                }
            }
        }
    }

    if (hmod) ZwClose(hmod);
    ExFreePoolWithTag(rx_rep, WWAN_TAG);
    ExFreePoolWithTag(eth_buf, WWAN_TAG);
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID WwanStopWorkersLocked(WWAN_STATE *s) {
    InterlockedExchange(&s->Stopping, 1);
    KeSetEvent(&s->TxEvent, IO_NO_INCREMENT, FALSE);
    if (s->TxThread) {
        KeWaitForSingleObject(s->TxThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(s->TxThread);
        s->TxThread = NULL;
    }
    if (s->RxThread) {
        KeWaitForSingleObject(s->RxThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(s->RxThread);
        s->RxThread = NULL;
    }
    InterlockedExchange(&s->ModemConnected, 0);
}

static NTSTATUS WwanStartWorkersLocked(WWAN_STATE *s) {
    if (s->TxThread && s->RxThread) return STATUS_SUCCESS;
    InterlockedExchange(&s->Stopping, 0);

    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, NULL, OBJ_KERNEL_HANDLE, NULL, NULL);
    HANDLE htx = NULL, hrx = NULL;
    NTSTATUS st = PsCreateSystemThread(&htx, THREAD_ALL_ACCESS, &oa, NULL, NULL, WwanTxThreadFn, s);
    if (!NT_SUCCESS(st)) return st;
    st = ObReferenceObjectByHandle(htx, THREAD_ALL_ACCESS, *PsThreadType, KernelMode, (PVOID *)&s->TxThread, NULL);
    ZwClose(htx);
    if (!NT_SUCCESS(st)) {
        s->TxThread = NULL;
        WwanStopWorkersLocked(s);
        return st;
    }

    st = PsCreateSystemThread(&hrx, THREAD_ALL_ACCESS, &oa, NULL, NULL, WwanRxThreadFn, s);
    if (!NT_SUCCESS(st)) {
        WwanStopWorkersLocked(s);
        return st;
    }
    st = ObReferenceObjectByHandle(hrx, THREAD_ALL_ACCESS, *PsThreadType, KernelMode, (PVOID *)&s->RxThread, NULL);
    ZwClose(hrx);
    if (!NT_SUCCESS(st)) {
        s->RxThread = NULL;
        WwanStopWorkersLocked(s);
        return st;
    }
    return STATUS_SUCCESS;
}

static VOID WwanReturnAllPackets(WWAN_QUEUE_CTX *q) {
    NET_RING *pr = NetRingCollectionGetPacketRing(q->Rings);
    NET_RING *fr = NetRingCollectionGetFragmentRing(q->Rings);
    while (pr->BeginIndex != pr->EndIndex) {
        NET_PACKET *pkt = NetRingGetPacketAtIndex(pr, pr->BeginIndex);
        pkt->Ignore = 1;
        pkt->FragmentCount = 0;
        pr->BeginIndex = NetRingIncrementIndex(pr, pr->BeginIndex);
    }
    fr->BeginIndex = fr->EndIndex;
}

static VOID WwanQueueStart(NETPACKETQUEUE queue) {
    WWAN_QUEUE_CTX *q = WwanGetQueueCtx(queue);
    KIRQL irql;
    KeAcquireSpinLock(&q->S->Lock, &irql);
    if (q->IsRx) q->S->RxRunning = TRUE;
    else q->S->TxRunning = TRUE;
    KeReleaseSpinLock(&q->S->Lock, irql);
}

static VOID WwanQueueStop(NETPACKETQUEUE queue) {
    WWAN_QUEUE_CTX *q = WwanGetQueueCtx(queue);
    KIRQL irql;
    KeAcquireSpinLock(&q->S->Lock, &irql);
    if (q->IsRx) { q->S->RxRunning = FALSE; q->S->RxArmed = FALSE; }
    else { q->S->TxRunning = FALSE; q->S->TxArmed = FALSE; }
    KeReleaseSpinLock(&q->S->Lock, irql);
}

static VOID WwanQueueCleanup(WDFOBJECT obj) {
    WWAN_QUEUE_CTX *q = WwanGetQueueCtx((NETPACKETQUEUE)obj);
    KIRQL irql;
    KeAcquireSpinLock(&q->S->Lock, &irql);
    if (q->IsRx) {
        q->S->RxQueue = NULL;
        q->S->RxRunning = FALSE;
        q->S->RxArmed = FALSE;
    } else {
        q->S->TxQueue = NULL;
        q->S->TxRunning = FALSE;
        q->S->TxArmed = FALSE;
    }
    KeReleaseSpinLock(&q->S->Lock, irql);
}

static VOID WwanQueueNotify(NETPACKETQUEUE queue, BOOLEAN enabled) {
    WWAN_QUEUE_CTX *q = WwanGetQueueCtx(queue);
    WWAN_STATE *s = q->S;
    BOOLEAN ready = FALSE;
    KIRQL irql;
    KeAcquireSpinLock(&s->Lock, &irql);
    if (q->IsRx) {
        s->RxArmed = enabled;
        if (enabled && s->RxRunning && s->RxHead != s->RxTail) {
            s->RxArmed = FALSE;
            ready = TRUE;
        }
    } else {
        s->TxArmed = enabled;
        if (enabled && s->TxRunning && ((s->TxHead + 1u) % WWAN_TX_SLOTS) != s->TxTail) {
            s->TxArmed = FALSE;
            ready = TRUE;
        }
    }
    KeReleaseSpinLock(&s->Lock, irql);
    if (ready) {
        if (q->IsRx) NetRxQueueNotifyMoreReceivedPacketsAvailable(queue);
        else NetTxQueueNotifyMoreCompletedPacketsAvailable(queue);
    }
}

static VOID WwanQueueCancel(NETPACKETQUEUE queue) {
    WWAN_QUEUE_CTX *q = WwanGetQueueCtx(queue);
    WwanQueueStop(queue);
    WwanReturnAllPackets(q);
    KIRQL irql;
    KeAcquireSpinLock(&q->S->Lock, &irql);
    if (q->IsRx) {
        q->S->RxHead = q->S->RxTail = 0u;
    } else {
        q->S->TxHead = q->S->TxTail = 0u;
        q->S->TxGen++;
    }
    KeReleaseSpinLock(&q->S->Lock, irql);
}

static VOID WwanQueueAdvance(NETPACKETQUEUE queue) {
    WWAN_QUEUE_CTX *q = WwanGetQueueCtx(queue);
    WWAN_STATE *s = q->S;
    NET_RING *pr = NetRingCollectionGetPacketRing(q->Rings);
    NET_RING *fr = NetRingCollectionGetFragmentRing(q->Rings);
    BOOLEAN kick_tx = FALSE;

    KIRQL irql;
    KeAcquireSpinLock(&s->Lock, &irql);
    if (q->IsRx) {
        if (!s->RxRunning || !s->RxRing) {
            KeReleaseSpinLock(&s->Lock, irql);
            return;
        }
        while (pr->BeginIndex != pr->EndIndex && fr->BeginIndex != fr->EndIndex && s->RxHead != s->RxTail) {
            NET_PACKET *pkt = NetRingGetPacketAtIndex(pr, pr->BeginIndex);
            NET_FRAGMENT *frag = NetRingGetFragmentAtIndex(fr, fr->BeginIndex);
            PVOID va = NetExtensionGetFragmentVirtualAddress(&q->VaExt, fr->BeginIndex)->VirtualAddress;
            WWAN_FRAME *slot = &s->RxRing[s->RxTail];

            RtlZeroMemory(pkt, sizeof(*pkt));
            pkt->FragmentIndex = fr->BeginIndex;
            pkt->FragmentCount = 1;
            pkt->Layout.Layer2Type = NetPacketLayer2TypeEthernet;
            pkt->Layout.Layer2HeaderLength = 14;
            if (slot->Length >= 14u && slot->Bytes[12] == 0x08u && slot->Bytes[13] == 0x00u) {
                pkt->Layout.Layer3Type = NetPacketLayer3TypeIPv4UnspecifiedOptions;
            }
            if (!va || frag->Capacity < slot->Length) {
                pkt->Ignore = 1;
                frag->ValidLength = 0;
            } else {
                RtlCopyMemory(va, slot->Bytes, slot->Length);
                frag->Offset = 0;
                frag->ValidLength = slot->Length;
            }
            s->RxTail = (s->RxTail + 1u) % WWAN_RX_SLOTS;
            fr->BeginIndex = NetRingIncrementIndex(fr, fr->BeginIndex);
            pr->BeginIndex = NetRingIncrementIndex(pr, pr->BeginIndex);
        }
    } else {
        if (!s->TxRunning || !s->TxRing) {
            KeReleaseSpinLock(&s->Lock, irql);
            return;
        }
        while (pr->BeginIndex != pr->EndIndex) {
            ULONG next = (s->TxHead + 1u) % WWAN_TX_SLOTS;
            if (next == s->TxTail) break;

            NET_PACKET *pkt = NetRingGetPacketAtIndex(pr, pr->BeginIndex);
            BOOLEAN bad = (pkt->Ignore || pkt->FragmentCount == 0 || pkt->FragmentCount > 16 || !s->LinkUp);
            ULONG size = 0u;
            ULONG idx = pkt->FragmentIndex;
            WWAN_FRAME *slot = &s->TxRing[s->TxHead];

            for (ULONG i = 0; !bad && i < pkt->FragmentCount; i++) {
                if (idx >= fr->NumberOfElements) { bad = TRUE; break; }
                NET_FRAGMENT *frag = NetRingGetFragmentAtIndex(fr, idx);
                PVOID va = NetExtensionGetFragmentVirtualAddress(&q->VaExt, idx)->VirtualAddress;
                ULONG len = (ULONG)frag->ValidLength;
                ULONG off = (ULONG)frag->Offset;
                if (!va || off > frag->Capacity || len > frag->Capacity - off || len > WWAN_MAX_ETH_FRAME - size) {
                    bad = TRUE;
                    break;
                }
                if (len > 0u) {
                    RtlCopyMemory(slot->Bytes + size, (const UCHAR *)va + off, len);
                    size += len;
                }
                idx = NetRingIncrementIndex(fr, idx);
            }
            if (!bad && size >= 14u) {
                slot->Length = size;
                s->TxHead = next;
                kick_tx = TRUE;
            } else {
                pkt->Ignore = 1;
            }
            if (pkt->FragmentIndex < fr->NumberOfElements && pkt->FragmentCount <= fr->NumberOfElements) {
                fr->BeginIndex = NetRingAdvanceIndex(fr, pkt->FragmentIndex, pkt->FragmentCount);
            }
            pr->BeginIndex = NetRingIncrementIndex(pr, pr->BeginIndex);
        }
    }
    KeReleaseSpinLock(&s->Lock, irql);
    if (kick_tx) KeSetEvent(&s->TxEvent, IO_NO_INCREMENT, FALSE);
}

static NTSTATUS WwanCreateQueueCommon(NETADAPTER adapter, PVOID init, BOOLEAN is_rx) {
    WWAN_STATE *s = WwanGetAdapterCtx(adapter)->S;
    WDF_OBJECT_ATTRIBUTES attr;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attr, WWAN_QUEUE_CTX);
    attr.EvtCleanupCallback = WwanQueueCleanup;

    NET_PACKET_QUEUE_CONFIG cfg;
    NET_PACKET_QUEUE_CONFIG_INIT(&cfg, WwanQueueAdvance, WwanQueueNotify, WwanQueueCancel);
    cfg.EvtStart = WwanQueueStart;
    cfg.EvtStop = WwanQueueStop;

    NETPACKETQUEUE queue = NULL;
    NTSTATUS st = is_rx
        ? NetRxQueueCreate((NETRXQUEUE_INIT *)init, &attr, &cfg, &queue)
        : NetTxQueueCreate((NETTXQUEUE_INIT *)init, &attr, &cfg, &queue);
    if (!NT_SUCCESS(st)) return st;

    WWAN_QUEUE_CTX *q = WwanGetQueueCtx(queue);
    q->S = s;
    q->IsRx = is_rx;
    q->Rings = is_rx ? NetRxQueueGetRingCollection(queue) : NetTxQueueGetRingCollection(queue);

    NET_EXTENSION_QUERY query;
    NET_EXTENSION_QUERY_INIT(&query,
                             NET_FRAGMENT_EXTENSION_VIRTUAL_ADDRESS_NAME,
                             NET_FRAGMENT_EXTENSION_VIRTUAL_ADDRESS_VERSION_1,
                             NetExtensionTypeFragment);
    if (is_rx) NetRxQueueGetExtension(queue, &query, &q->VaExt);
    else NetTxQueueGetExtension(queue, &query, &q->VaExt);

    KIRQL irql;
    KeAcquireSpinLock(&s->Lock, &irql);
    if (is_rx) s->RxQueue = queue;
    else s->TxQueue = queue;
    KeReleaseSpinLock(&s->Lock, irql);
    return STATUS_SUCCESS;
}

static NTSTATUS WwanCreateTxQueue(NETADAPTER adapter, NETTXQUEUE_INIT *init) {
    return WwanCreateQueueCommon(adapter, init, FALSE);
}

static NTSTATUS WwanCreateRxQueue(NETADAPTER adapter, NETRXQUEUE_INIT *init) {
    return WwanCreateQueueCommon(adapter, init, TRUE);
}

static VOID WwanSetReceiveFilter(NETADAPTER adapter, NETRECEIVEFILTER filter) {
    UNREFERENCED_PARAMETER(adapter);
    UNREFERENCED_PARAMETER(filter);
}

static VOID WwanIoControl(WDFQUEUE queue, WDFREQUEST request, size_t out_len, size_t in_len, ULONG code) {
    WWAN_STATE *s = WwanGetDevCtx(WdfIoQueueGetDevice(queue))->S;
    NTSTATUS st = STATUS_INVALID_DEVICE_REQUEST;
    size_t info = 0;

    if (code == DADA_WWAN_SET_LINK_IOCTL) {
        DADA_WWAN_LINK_CFG *cfg = NULL;
        st = WdfRequestRetrieveInputBuffer(request, sizeof(*cfg), (PVOID *)&cfg, NULL);
        if (NT_SUCCESS(st)) {
            KeWaitForSingleObject(&s->StateMutex, Executive, KernelMode, FALSE, NULL);
            if (cfg->LinkUp) {
                KIRQL irql;
                KeAcquireSpinLock(&s->Lock, &irql);
                s->Ipv4HostOrder = cfg->Ipv4HostOrder;
                s->GwHostOrder = cfg->GwHostOrder;
                s->Mtu = (cfg->Mtu >= 576u && cfg->Mtu <= 1500u) ? cfg->Mtu : 1500u;
                s->MuxId = cfg->MuxId ? cfg->MuxId : 1u;
                s->AggrProto = cfg->AggrProto ? cfg->AggrProto : DADA_WDA_AGGR_QMAPV5;
                s->LinkUp = TRUE;
                KeReleaseSpinLock(&s->Lock, irql);

                st = WwanStartWorkersLocked(s);
                if (NT_SUCCESS(st) && s->Adapter && s->AdapterStarted) {
                    NET_ADAPTER_LINK_STATE ls;
                    NET_ADAPTER_LINK_STATE_INIT(&ls, 1000000000ULL,
                                                MediaConnectStateConnected,
                                                MediaDuplexStateFull,
                                                NetAdapterPauseFunctionTypeUnsupported,
                                                NetAdapterAutoNegotiationFlagNone);
                    NetAdapterSetLinkState(s->Adapter, &ls);
                } else if (!NT_SUCCESS(st)) {
                    KIRQL irql2;
                    KeAcquireSpinLock(&s->Lock, &irql2);
                    s->LinkUp = FALSE;
                    KeReleaseSpinLock(&s->Lock, irql2);
                }
            } else {
                if (s->Adapter && s->AdapterStarted) {
                    NET_ADAPTER_LINK_STATE ls;
                    NET_ADAPTER_LINK_STATE_INIT_DISCONNECTED(&ls);
                    NetAdapterSetLinkState(s->Adapter, &ls);
                }
                KIRQL irql;
                KeAcquireSpinLock(&s->Lock, &irql);
                s->LinkUp = FALSE;
                s->TxHead = s->TxTail = 0u;
                s->RxHead = s->RxTail = 0u;
                KeReleaseSpinLock(&s->Lock, irql);
                WwanStopWorkersLocked(s);
                st = STATUS_SUCCESS;
            }
            KeReleaseMutex(&s->StateMutex, FALSE);
        }
    } else if (code == DADA_WWAN_GET_STATS_IOCTL) {
        DADA_WWAN_STATS *out = NULL;
        st = WdfRequestRetrieveOutputBuffer(request, sizeof(*out), (PVOID *)&out, NULL);
        if (NT_SUCCESS(st)) {
            RtlZeroMemory(out, sizeof(*out));
            out->Size = sizeof(*out);
            KIRQL irql;
            KeAcquireSpinLock(&s->Lock, &irql);
            out->LinkUp = s->LinkUp ? 1u : 0u;
            out->Ipv4HostOrder = s->Ipv4HostOrder;
            out->GwHostOrder = s->GwHostOrder;
            out->Mtu = s->Mtu;
            out->MuxId = s->MuxId;
            out->AggrProto = s->AggrProto;
            KeReleaseSpinLock(&s->Lock, irql);
            out->ModemConnected = (dm_u32)InterlockedCompareExchange(&s->ModemConnected, 0, 0);
            out->LastModemStatus = (dm_i32)InterlockedCompareExchange(&s->LastModemStatus, 0, 0);
            out->TxEthFrames = (dm_u64)InterlockedCompareExchange64(&s->TxEthFrames, 0, 0);
            out->TxIpv4Sent = (dm_u64)InterlockedCompareExchange64(&s->TxIpv4Sent, 0, 0);
            out->TxArpReplies = (dm_u64)InterlockedCompareExchange64(&s->TxArpReplies, 0, 0);
            out->TxDropped = (dm_u64)InterlockedCompareExchange64(&s->TxDropped, 0, 0);
            out->RxQmapBatches = (dm_u64)InterlockedCompareExchange64(&s->RxQmapBatches, 0, 0);
            out->RxIpv4Delivered = (dm_u64)InterlockedCompareExchange64(&s->RxIpv4Delivered, 0, 0);
            out->RxDropped = (dm_u64)InterlockedCompareExchange64(&s->RxDropped, 0, 0);
            info = sizeof(*out);
        }
    }

    UNREFERENCED_PARAMETER(out_len);
    UNREFERENCED_PARAMETER(in_len);
    WdfRequestCompleteWithInformation(request, st, info);
}

static NTSTATUS WwanPrepareHardware(WDFDEVICE device, WDFCMRESLIST raw, WDFCMRESLIST trans) {
    UNREFERENCED_PARAMETER(raw);
    UNREFERENCED_PARAMETER(trans);
    WWAN_STATE *s = WwanGetDevCtx(device)->S;
    if (!s || !s->Adapter || s->AdapterStarted) return STATUS_SUCCESS;

    NET_ADAPTER_LINK_LAYER_CAPABILITIES ll;
    NET_ADAPTER_LINK_LAYER_CAPABILITIES_INIT(&ll, 1000000000ULL, 1000000000ULL);
    NetAdapterSetLinkLayerCapabilities(s->Adapter, &ll);
    NetAdapterSetLinkLayerMtuSize(s->Adapter, 1500u);

    NET_ADAPTER_TX_CAPABILITIES tx;
    NET_ADAPTER_TX_CAPABILITIES_INIT(&tx, 1u);
    tx.MaximumNumberOfFragments = 16u;

    NET_ADAPTER_RX_CAPABILITIES rx;
    NET_ADAPTER_RX_CAPABILITIES_INIT_SYSTEM_MANAGED(&rx, WWAN_MAX_ETH_FRAME, 1u);
    NetAdapterSetDataPathCapabilities(s->Adapter, &tx, &rx);

    NET_ADAPTER_LINK_LAYER_ADDRESS mac;
    NET_ADAPTER_LINK_LAYER_ADDRESS_INIT(&mac, 6u, kLocalMac);
    NetAdapterSetPermanentLinkLayerAddress(s->Adapter, &mac);
    NetAdapterSetCurrentLinkLayerAddress(s->Adapter, &mac);

    NET_ADAPTER_RECEIVE_FILTER_CAPABILITIES rf;
    NET_ADAPTER_RECEIVE_FILTER_CAPABILITIES_INIT(&rf, WwanSetReceiveFilter);
    rf.SupportedPacketFilters = (NET_PACKET_FILTER_FLAGS)(
        NDIS_PACKET_TYPE_DIRECTED | NDIS_PACKET_TYPE_MULTICAST |
        NDIS_PACKET_TYPE_ALL_MULTICAST | NDIS_PACKET_TYPE_BROADCAST);
    rf.MaximumMulticastAddresses = 32u;
    NetAdapterSetReceiveFilterCapabilities(s->Adapter, &rf);

    NET_ADAPTER_LINK_STATE ls;
    NET_ADAPTER_LINK_STATE_INIT_DISCONNECTED(&ls);
    NetAdapterSetLinkState(s->Adapter, &ls);

    NTSTATUS st = NetAdapterStart(s->Adapter);
    if (NT_SUCCESS(st)) s->AdapterStarted = TRUE;
    return st;
}

static NTSTATUS WwanReleaseHardware(WDFDEVICE device, WDFCMRESLIST trans) {
    UNREFERENCED_PARAMETER(trans);
    WWAN_STATE *s = WwanGetDevCtx(device)->S;
    if (!s) return STATUS_SUCCESS;
    KeWaitForSingleObject(&s->StateMutex, Executive, KernelMode, FALSE, NULL);
    KIRQL irql;
    KeAcquireSpinLock(&s->Lock, &irql);
    s->LinkUp = FALSE;
    KeReleaseSpinLock(&s->Lock, irql);
    WwanStopWorkersLocked(s);
    KeReleaseMutex(&s->StateMutex, FALSE);
    return STATUS_SUCCESS;
}

static VOID WwanDeviceCleanup(WDFOBJECT obj) {
    WWAN_DEV_CTX *dctx = WwanGetDevCtx((WDFDEVICE)obj);
    WWAN_STATE *s = dctx->S;
    if (!s) return;
    WwanStopWorkersLocked(s);
    if (s->TxRing) ExFreePoolWithTag(s->TxRing, WWAN_TAG);
    if (s->RxRing) ExFreePoolWithTag(s->RxRing, WWAN_TAG);
    ExFreePoolWithTag(s, WWAN_TAG);
    dctx->S = NULL;
}

static NTSTATUS WwanDeviceAdd(WDFDRIVER driver, PWDFDEVICE_INIT init) {
    UNREFERENCED_PARAMETER(driver);
    NTSTATUS st = NetDeviceInitConfig(init);
    if (!NT_SUCCESS(st)) return st;

    WDF_PNPPOWER_EVENT_CALLBACKS pnp;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnp);
    pnp.EvtDevicePrepareHardware = WwanPrepareHardware;
    pnp.EvtDeviceReleaseHardware = WwanReleaseHardware;
    WdfDeviceInitSetPnpPowerEventCallbacks(init, &pnp);

    WDF_OBJECT_ATTRIBUTES dev_attr;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&dev_attr, WWAN_DEV_CTX);
    dev_attr.ExecutionLevel = WdfExecutionLevelPassive;
    dev_attr.EvtCleanupCallback = WwanDeviceCleanup;

    WDFDEVICE device = NULL;
    st = WdfDeviceCreate(&init, &dev_attr, &device);
    if (!NT_SUCCESS(st)) return st;

    WWAN_STATE *s = (WWAN_STATE *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(WWAN_STATE), WWAN_TAG);
    if (!s) return STATUS_INSUFFICIENT_RESOURCES;
    s->TxRing = (WWAN_FRAME *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(WWAN_FRAME) * WWAN_TX_SLOTS, WWAN_TAG);
    s->RxRing = (WWAN_FRAME *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(WWAN_FRAME) * WWAN_RX_SLOTS, WWAN_TAG);
    if (!s->TxRing || !s->RxRing) {
        if (s->TxRing) ExFreePoolWithTag(s->TxRing, WWAN_TAG);
        if (s->RxRing) ExFreePoolWithTag(s->RxRing, WWAN_TAG);
        ExFreePoolWithTag(s, WWAN_TAG);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    s->Device = device;
    s->Mtu = 1500u;
    s->MuxId = 1u;
    s->AggrProto = DADA_WDA_AGGR_QMAPV5;
    KeInitializeSpinLock(&s->Lock);
    KeInitializeMutex(&s->StateMutex, 0);
    KeInitializeEvent(&s->TxEvent, SynchronizationEvent, FALSE);
    WwanGetDevCtx(device)->S = s;

    DECLARE_CONST_UNICODE_STRING(sym_name, DADA_WWAN_SYMLINK_NAME_W);
    st = WdfDeviceCreateSymbolicLink(device, &sym_name);
    if (!NT_SUCCESS(st)) return st;

    WDF_IO_QUEUE_CONFIG qcfg;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qcfg, WdfIoQueueDispatchParallel);
    qcfg.PowerManaged = WdfFalse;
    qcfg.EvtIoDeviceControl = WwanIoControl;
    st = WdfIoQueueCreate(device, &qcfg, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
    if (!NT_SUCCESS(st)) return st;

    NETADAPTER_INIT *ainit = NetAdapterInitAllocate(device);
    if (!ainit) return STATUS_INSUFFICIENT_RESOURCES;

    NET_ADAPTER_DATAPATH_CALLBACKS dp;
    NET_ADAPTER_DATAPATH_CALLBACKS_INIT(&dp, WwanCreateTxQueue, WwanCreateRxQueue);
    NetAdapterInitSetDatapathCallbacks(ainit, &dp);

    WDF_OBJECT_ATTRIBUTES aattr;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&aattr, WWAN_ADAPTER_CTX);
    NETADAPTER adapter = NULL;
    st = NetAdapterCreate(ainit, &aattr, &adapter);
    NetAdapterInitFree(ainit);
    if (!NT_SUCCESS(st)) return st;

    WwanGetAdapterCtx(adapter)->S = s;
    s->Adapter = adapter;
    return STATUS_SUCCESS;
}

NTSTATUS DriverEntry(PDRIVER_OBJECT driver, PUNICODE_STRING path) {
    WDF_DRIVER_CONFIG cfg;
    WDF_DRIVER_CONFIG_INIT(&cfg, WwanDeviceAdd);
    cfg.DriverPoolTag = WWAN_TAG;
    return WdfDriverCreate(driver, path, WDF_NO_OBJECT_ATTRIBUTES, &cfg, WDF_NO_HANDLE);
}

NTSTATUS DadaWwanEntry(PDRIVER_OBJECT driver, PUNICODE_STRING path) {
    __security_init_cookie();
    return FxDriverEntry(driver, path);
}

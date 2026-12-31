#include "bluetooth.h"
#include "h4.h"
#include "../platform/lock.h"
static EVT_WDF_DRIVER_DEVICE_ADD QbtAdd;
static EVT_WDF_DEVICE_PREPARE_HARDWARE QbtPrepare;
static EVT_WDF_DEVICE_RELEASE_HARDWARE QbtRelease;
static EVT_WDF_DEVICE_D0_ENTRY QbtD0Entry;
static EVT_WDF_DEVICE_D0_EXIT QbtD0Exit;
static EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL QbtIo, QbtChildIo, QbtScoIo;
static EVT_WDF_DPC QbtDpc;
static EVT_WDF_TIMER QbtWatchdog;
static EVT_WDF_DRIVER_UNLOAD QbtUnload;

static KSPIN_LOCK gScoGlobalLock;
static QBT *gScoActiveQbt = NULL;
static DADA_BT_SCO_STATUS gLastScoStatus;
static BOOLEAN gHasLastScoStatus = FALSE;
static WDFDEVICE gScoControlDevice = NULL;
static KMUTEX gProbeHfpMutex;
static PFILE_OBJECT gProbeHfpFile = NULL;
static PDEVICE_OBJECT gProbeHfpDev = NULL;

static VOID FillScoStatusLocked(QBT *c, DADA_BT_SCO_STATUS *st) {
    RtlZeroMemory(st, sizeof(*st));
    st->Version = DADA_BT_SCO_VERSION;
    st->Online = c->Online ? 1u : 0u;
    st->Active = c->ScoActive ? 1u : 0u;
    st->Handle = c->ScoHandle;
    st->LinkType = c->ScoLinkType;
    st->AirMode = c->ScoAirMode;
    st->RxPacketLen = c->ScoRxPacketLen;
    st->TxPacketLen = c->ScoTxPacketLen;
    st->ConfigFlags = c->ScoConfigFlags;
    st->RxPackets = c->ScoRxPackets;
    st->RxGoodPackets = c->ScoRxGoodPackets;
    st->RxBadPackets = c->ScoRxBadPackets;
    st->RxBytes = c->ScoRxBytes;
    st->RxDroppedBytes = c->ScoRxDroppedBytes;
    st->RxRingBuffered = (c->ScoRxWrite - c->ScoRxRead) & (DADA_BT_SCO_RING_SIZE - 1u);
    st->TxPackets = c->ScoTxPackets;
    st->TxBytes = c->ScoTxBytes;
    st->TxDroppedPackets = c->ScoTxDroppedPackets;
    st->TxQueued = c->ScoTxCount;
    st->TxCompleted = c->ScoTxCompleted;
    st->LastCmdOpcode = c->LastScoCmdOpcode;
    st->LastCmdLen = c->LastScoCmdLen;
    RtlCopyMemory(st->LastCmdBytes, c->LastScoCmdBytes, sizeof(st->LastCmdBytes));
    st->PatchedCmdCount = c->PatchedScoCmdCount;
    st->ScoCompleteEvents = c->ScoCompleteEvents;
    st->ScoDisconnectEvents = c->ScoDisconnectEvents;
    RtlCopyMemory(st->LastScoEvent, c->LastScoEvent, sizeof(st->LastScoEvent));
}

static QBT *ScoAcquireQbt(VOID) {
    KIRQL irql;
    KeAcquireSpinLock(&gScoGlobalLock, &irql);
    QBT *c = gScoActiveQbt;
    if (c)
        WdfObjectReference(c->Device);
    KeReleaseSpinLock(&gScoGlobalLock, irql);
    return c;
}

static VOID ScoReleaseQbt(QBT *c) {
    if (c)
        WdfObjectDereference(c->Device);
}

static VOID ScoResetState(QBT *c) {
    WdfSpinLockAcquire(c->ScoLock);
    c->ScoActive = FALSE;
    c->ScoHandle = 0;
    c->ScoLinkType = 0;
    c->ScoAirMode = 0;
    c->ScoRxPacketLen = 0;
    c->ScoTxPacketLen = 0;
    c->Upgraded0428Pending = FALSE;
    c->ScoRxRead = c->ScoRxWrite = 0;
    c->ScoTxRingRead = c->ScoTxRingWrite = c->ScoTxRingCount = 0;
    c->ScoTxRead = c->ScoTxWrite = c->ScoTxCount = 0;
    WdfSpinLockRelease(c->ScoLock);
}

static VOID ProbeHfpCloseLocked(VOID) {
    if (gProbeHfpFile) {
        ObDereferenceObject(gProbeHfpFile);
        gProbeHfpFile = NULL;
        gProbeHfpDev = NULL;
    }
}

static NTSTATUS ProbeSendHfpIoctl(PDEVICE_OBJECT dev, PFILE_OBJECT file, ULONG code,
                                  PVOID inBuf, ULONG inLen, PVOID outBuf, ULONG outLen,
                                  PULONG_PTR outInfo) {
    KEVENT ev;
    IO_STATUS_BLOCK iosb;
    KeInitializeEvent(&ev, NotificationEvent, FALSE);
    RtlZeroMemory(&iosb, sizeof(iosb));
    PIRP irp = IoBuildDeviceIoControlRequest(code, dev, inBuf, inLen, outBuf, outLen, FALSE, &ev, &iosb);
    if (!irp)
        return STATUS_INSUFFICIENT_RESOURCES;
    PIO_STACK_LOCATION sp = IoGetNextIrpStackLocation(irp);
    sp->FileObject = file;
    NTSTATUS st = IoCallDriver(dev, irp);
    if (st == STATUS_PENDING) {
        LARGE_INTEGER to;
        to.QuadPart = -150000000LL; /* 15s timeout */
        NTSTATUS w = KeWaitForSingleObject(&ev, Executive, KernelMode, FALSE, &to);
        if (w == STATUS_TIMEOUT) {
            IoCancelIrp(irp);
            KeWaitForSingleObject(&ev, Executive, KernelMode, FALSE, NULL);
            return STATUS_IO_TIMEOUT;
        }
        st = iosb.Status;
    }
    if (outInfo)
        *outInfo = iosb.Information;
    return st;
}
static NTSTATUS Queue(WDFDEVICE device, WDFQUEUE *q) {
    WDF_IO_QUEUE_CONFIG config;
    WDF_IO_QUEUE_CONFIG_INIT(&config, WdfIoQueueDispatchManual);
    config.PowerManaged = WdfFalse;
    return WdfIoQueueCreate(device, &config, WDF_NO_OBJECT_ATTRIBUTES, q);
}
static VOID FreePackets(QBT *c) {
    for (ULONG i = 0; i < 2; i++)
        while (!IsListEmpty(c->Packets + i)) {
            PLIST_ENTRY e = RemoveHeadList(c->Packets + i);
            ExFreePoolWithTag(CONTAINING_RECORD(e, QBT_PACKET, Link), QBT_TAG);
        }
    c->PacketCount = 0;
}
static VOID CompleteWrite(WDFREQUEST request, NTSTATUS status) {
    ULONG_PTR info = 0;
    if (NT_SUCCESS(status)) {
        PULONG out;
        status = WdfRequestRetrieveOutputBuffer(request, sizeof(ULONG), (PVOID *)&out, NULL);
        if (NT_SUCCESS(status)) {
            *out = QbtRequest(request)->OrigLength;
            info = sizeof(ULONG);
        }
    }
    WdfRequestCompleteWithInformation(request, status, info);
}
static ULONG Take(QBT *c, UCHAR *data, ULONG wanted) {
    WdfInterruptAcquireLock(c->Interrupt);
    ULONG count = 0;
    while (count < wanted && c->RingRead != c->RingWrite) {
        data[count++] = c->Ring[c->RingRead];
        c->RingRead = (c->RingRead + 1) & (QBT_RING_SIZE - 1);
    }
    if (c->Paused && ((c->RingRead - c->RingWrite - 1) & (QBT_RING_SIZE - 1)) >= 1024) {
        QbtWrite(c->U, 0x2ac, 0);
        c->Paused = FALSE;
    }
    WdfInterruptReleaseLock(c->Interrupt);
    return count;
}
static VOID Deliver(QBT *c) {
    for (ULONG type = 0; type < 2; type++)
        while (!IsListEmpty(c->Packets + type)) {
            WDFREQUEST request;
            if (!NT_SUCCESS(WdfIoQueueRetrieveNextRequest(c->Reads[type], &request)))
                break;
            QBT_PACKET *p = CONTAINING_RECORD(c->Packets[type].Flink, QBT_PACKET, Link);
            PBTHX_HCI_READ_WRITE_CONTEXT out;
            NTSTATUS status = WdfRequestRetrieveOutputBuffer(
                request, FIELD_OFFSET(BTHX_HCI_READ_WRITE_CONTEXT, Data) + p->Length, (PVOID *)&out, NULL);
            if (NT_SUCCESS(status)) {
                out->DataLen = p->Length;
                out->Type = type ? HciPacketAclData : HciPacketEvent;
                RtlCopyMemory(out->Data, p->Data, p->Length);
                RemoveEntryList(&p->Link);
                c->PacketCount--;
                ULONG_PTR n = FIELD_OFFSET(BTHX_HCI_READ_WRITE_CONTEXT, Data) + p->Length;
                ExFreePoolWithTag(p, QBT_TAG);
                WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, n);
            } else
                WdfRequestComplete(request, status);
        }
}
static VOID ScoHandleRx(QBT *c, const UCHAR *frame, ULONG total) {
    if (total < 4u)
        return;
    UCHAR psf = (frame[2] >> 4) & 3u;
    ULONG payloadLen = frame[3];
    if (4u + payloadLen != total)
        return;
    WdfSpinLockAcquire(c->ScoLock);
    c->ScoRxPackets++;
    if (psf == 0u)
        c->ScoRxGoodPackets++;
    else
        c->ScoRxBadPackets++;
    c->ScoRxBytes += payloadLen;
    for (ULONG i = 0; i < payloadLen; i++) {
        ULONG next = (c->ScoRxWrite + 1u) & (DADA_BT_SCO_RING_SIZE - 1u);
        if (next == c->ScoRxRead) {
            c->ScoRxRead = (c->ScoRxRead + 1u) & (DADA_BT_SCO_RING_SIZE - 1u);
            c->ScoRxDroppedBytes++;
        }
        c->ScoRxRing[c->ScoRxWrite] = frame[4u + i];
        c->ScoRxWrite = next;
    }
    /* Pace SCO TX 1:1 with WCN7861's hardware 7.5 ms eSCO RX cadence using uniform
     * fixed-size packets so the controller never receives fragmented or overrun TX. */
    if (c->ScoActive && c->ScoTxRingCount > 0u && c->ScoTxCount < 8u) {
        ULONG budget = payloadLen;
        if (budget == 0u) {
            budget = (c->ScoAirMode == 2u) ? (ULONG)c->ScoTxPacketLen * 2u : (ULONG)c->ScoTxPacketLen;
            if (budget == 0u)
                budget = 120u;
        }
        ULONG chunkLen = QbtScoChooseTxChunk(budget, c->HcScoPktLen, c->ScoTxPacketLen);
        ULONG emitted = 0u;
        USHORT handle = c->ScoHandle;
        while (chunkLen > 0u && emitted + chunkLen <= budget && c->ScoTxRingCount >= chunkLen && c->ScoTxCount < 8u) {
            UCHAR *slot = c->ScoTxSlots[c->ScoTxWrite];
            slot[0] = 0x03u;
            slot[1] = (UCHAR)(handle & 0xffu);
            slot[2] = (UCHAR)((handle >> 8) & 0x0fu);
            slot[3] = (UCHAR)chunkLen;
            for (ULONG i = 0; i < chunkLen; i++) {
                slot[4u + i] = c->ScoTxRing[c->ScoTxRingRead];
                c->ScoTxRingRead = (c->ScoTxRingRead + 1u) & (DADA_BT_SCO_RING_SIZE - 1u);
            }
            c->ScoTxRingCount -= chunkLen;
            c->ScoTxSlotLen[c->ScoTxWrite] = (USHORT)(4u + chunkLen);
            c->ScoTxWrite = (c->ScoTxWrite + 1u) % DADA_BT_SCO_TX_SLOTS;
            c->ScoTxCount++;
            emitted += chunkLen;
        }
    }
    WdfSpinLockRelease(c->ScoLock);
}

static BOOLEAN ScoObserveEvent(QBT *c, UCHAR *evt, ULONG *io_len) {
    ULONG len = *io_len;
    if (len < 2u)
        return TRUE;
    UCHAR code = evt[0];
    BOOLEAN forward = TRUE;
    WdfSpinLockAcquire(c->ScoLock);
    if (code == 0x0eu && len >= 13u && evt[3] == 0x05u && evt[4] == 0x10u && evt[5] == 0x00u) {
        /* HCI_Read_Buffer_Size Command Complete */
        c->HcScoPktLen = evt[8];
        c->HcScoMaxPkts = (ULONG)evt[11] | ((ULONG)evt[12] << 8);
    } else if (code == 0x0fu && len >= 6u && evt[4] == 0x3du && evt[5] == 0x04u && c->Upgraded0428Pending) {
        c->Upgraded0428Pending = FALSE;
        evt[4] = 0x28u;
        evt[5] = 0x04u;
    } else if (code == 0x2cu && len >= 19u) {
        c->ScoCompleteEvents++;
        ULONG copy = len < sizeof(c->LastScoEvent) ? len : (ULONG)sizeof(c->LastScoEvent);
        RtlZeroMemory(c->LastScoEvent, sizeof(c->LastScoEvent));
        RtlCopyMemory(c->LastScoEvent, evt, copy);
        if (evt[2] == 0u) {
            c->ScoActive = TRUE;
            c->ScoHandle = (USHORT)(((ULONG)evt[3] | ((ULONG)evt[4] << 8)) & 0x0fffu);
            c->ScoLinkType = evt[11];
            c->ScoRxPacketLen = (USHORT)((ULONG)evt[14] | ((ULONG)evt[15] << 8));
            c->ScoTxPacketLen = (USHORT)((ULONG)evt[16] | ((ULONG)evt[17] << 8));
            c->ScoAirMode = evt[18];
            c->ScoRxRead = c->ScoRxWrite = 0;
            c->ScoTxRingRead = c->ScoTxRingWrite = c->ScoTxRingCount = 0;
            c->ScoTxRead = c->ScoTxWrite = c->ScoTxCount = 0;
        }
    } else if (code == 0x05u && len >= 6u) {
        USHORT handle = (USHORT)(((ULONG)evt[3] | ((ULONG)evt[4] << 8)) & 0x0fffu);
        if (c->ScoActive && handle == c->ScoHandle) {
            c->ScoActive = FALSE;
            c->ScoDisconnectEvents++;
            c->ScoTxRingRead = c->ScoTxRingWrite = c->ScoTxRingCount = 0;
            c->ScoTxRead = c->ScoTxWrite = c->ScoTxCount = 0;
        }
    } else if (code == 0x13u && c->ScoActive) {
        unsigned int curLen = (unsigned int)len;
        unsigned int completed = 0;
        if (!QbtScoFilterCompletedPackets(evt, &curLen, c->ScoHandle, &completed))
            forward = FALSE;
        else
            *io_len = (ULONG)curLen;
        c->ScoTxCompleted += completed;
    }
    WdfSpinLockRelease(c->ScoLock);
    return forward;
}

static VOID Parse(QBT *c) {
    while (c->PacketCount < QBT_RX_LIMIT && !c->Fault) {
        ULONG need = QbtWireLength(c->Frame, c->FrameHave);
        if (!need) {
            ULONG fhead = (ULONG)c->Frame[0] |
                          ((c->FrameHave > 1u ? (ULONG)c->Frame[1] : 0u) << 8) |
                          ((c->FrameHave > 2u ? (ULONG)c->Frame[2] : 0u) << 16) |
                          ((c->FrameHave > 3u ? (ULONG)c->Frame[3] : 0u) << 24);
            QbtSetFault(c, STATUS_DEVICE_PROTOCOL_ERROR, 4u, c->FrameHave, 0u, fhead);
            break;
        }
        ULONG n = Take(c, c->Frame + c->FrameHave, need - c->FrameHave);
        if (!n)
            break;
        c->FrameHave += n;
        if (c->FrameHave != QbtWireLength(c->Frame, c->FrameHave))
            continue;
        UCHAR type = c->Frame[0];
        if (type == 0xfd)
            c->AckPending = TRUE;
        QbtIbsReceived(&c->Ibs, type, KeQueryInterruptTime());
        if (type == 3) {
            ScoHandleRx(c, c->Frame, need);
        } else if (type == 4 || type == 2) {
            /* 0x2edc is the controller's diagnostic ACL handle, not a connection. */
            if (type != 2 || c->Frame[1] != 0xdc || c->Frame[2] != 0x2e) {
                ULONG length = need - 1;
                BOOLEAN forward = TRUE;
                if (type == 4)
                    forward = ScoObserveEvent(c, c->Frame + 1, &length);
                if (forward) {
                    QBT_PACKET *p =
                        ExAllocatePool2(POOL_FLAG_NON_PAGED, FIELD_OFFSET(QBT_PACKET, Data) + length, QBT_TAG);
                    if (!p) {
                        QbtSetFault(c, STATUS_INSUFFICIENT_RESOURCES, 7u, length, 0u, 0u);
                        break;
                    }
                    p->Length = length;
                    RtlCopyMemory(p->Data, c->Frame + 1, length);
                    InsertTailList(c->Packets + (type == 2), &p->Link);
                    c->PacketCount++;
                }
            }
        }
        c->FrameHave = 0;
    }
}
static VOID StartWire(QBT *c, PUCHAR bytes, ULONG length, WDFREQUEST request) {
    c->TxBytes = bytes;
    c->TxLength = length;
    c->TxAt = 0;
    c->TxRequest = request;
    c->TxDone = FALSE;
    c->TxDeadline = KeQueryInterruptTime() + 20000000;
    QbtWrite(c->U, 0x618, 0xffffffff);
    QbtWrite(c->U, 0x270, length);
    QbtWrite(c->U, 0x600, 0x08000000);
    QbtRuntimeFill(c);
}
static VOID QbtDpc(WDFDPC dpc) {
    QBT *c = QbtDevice(WdfDpcGetParentObject(dpc));
    WdfSpinLockAcquire(c->WorkLock);
    if (!c->Online) {
        WdfSpinLockRelease(c->WorkLock);
        return;
    }
    WDFREQUEST complete = NULL;
    WdfInterruptAcquireLock(c->Interrupt);
    if (c->TxDone) {
        c->Ibs.ChangedAt = KeQueryInterruptTime();
        complete = c->TxRequest;
        c->TxRequest = NULL;
        c->TxBytes = NULL;
        c->TxDone = FALSE;
    }
    WdfInterruptReleaseLock(c->Interrupt);
    if (complete)
        CompleteWrite(complete, c->Fault ? c->Fault : STATUS_SUCCESS);
    if (!c->Fault) {
        Deliver(c);
        Parse(c);
        Deliver(c);
    }
    if (c->Fault) {
        InterlockedExchange(&c->Online, 0);
        {
            DADA_BT_SCO_STATUS snap;
            WdfSpinLockAcquire(c->ScoLock);
            FillScoStatusLocked(c, &snap);
            WdfSpinLockRelease(c->ScoLock);
            KIRQL girql;
            KeAcquireSpinLock(&gScoGlobalLock, &girql);
            gLastScoStatus = snap;
            gHasLastScoStatus = TRUE;
            KeReleaseSpinLock(&gScoGlobalLock, girql);
        }
        WdfInterruptAcquireLock(c->Interrupt);
        QbtIrqOff(c);
        if (c->TxBytes)
            QbtWrite(c->U, 0x604, 2);
        complete = c->TxRequest;
        c->TxRequest = NULL;
        c->TxBytes = NULL;
        WdfInterruptReleaseLock(c->Interrupt);
        if (complete)
            CompleteWrite(complete, c->Fault);
        if (c->PendingWrite) {
            CompleteWrite(c->PendingWrite, c->Fault);
            c->PendingWrite = NULL;
        }
        WdfIoQueuePurge(c->Writes, NULL, NULL);
        WdfIoQueuePurge(c->Reads[0], NULL, NULL);
        WdfIoQueuePurge(c->Reads[1], NULL, NULL);
        WdfDeviceSetFailed(c->Device, WdfDeviceFailedNoRestart);
        WdfSpinLockRelease(c->WorkLock);
        return;
    }
    WdfInterruptAcquireLock(c->Interrupt);
    BOOLEAN idle = c->TxBytes == NULL;
    WdfInterruptReleaseLock(c->Interrupt);
    if (idle) {
        if (!c->PendingWrite)
            WdfIoQueueRetrieveNextRequest(c->Writes, &c->PendingWrite);
        WdfSpinLockAcquire(c->ScoLock);
        BOOLEAN scoActive = c->ScoActive;
        BOOLEAN hasScoTx = scoActive && c->ScoTxCount > 0;
        WdfSpinLockRelease(c->ScoLock);
        UCHAR control = 0;
        if (c->AckPending) {
            c->AckPending = FALSE;
            control = 0xfc;
        } else
            control = QbtIbsAction(&c->Ibs, KeQueryInterruptTime(),
                                   c->PendingWrite != NULL || hasScoTx || scoActive);
        if (control == 0xff) {
            QbtSetFault(c, STATUS_IO_TIMEOUT, 5u, c->Ibs.State, 0u, 0u);
            WdfDpcEnqueue(c->Dpc);
        } else if (control || ((c->PendingWrite || hasScoTx) && c->Ibs.State == 0)) {
            ULONG scoWireLen = 0;
            if (!control && !c->PendingWrite && hasScoTx) {
                WdfSpinLockAcquire(c->ScoLock);
                if (c->ScoActive && c->ScoTxCount > 0) {
                    scoWireLen = c->ScoTxSlotLen[c->ScoTxRead];
                    RtlCopyMemory(c->ScoTxWire, c->ScoTxSlots[c->ScoTxRead], scoWireLen);
                    c->ScoTxRead = (c->ScoTxRead + 1u) % DADA_BT_SCO_TX_SLOTS;
                    c->ScoTxCount--;
                    c->ScoTxPackets++;
                    if (scoWireLen >= 4u)
                        c->ScoTxBytes += scoWireLen - 4u;
                }
                WdfSpinLockRelease(c->ScoLock);
            }
            WdfInterruptAcquireLock(c->Interrupt);
            if (c->Online) {
                if (control) {
                    c->AckByte = control;
                    StartWire(c, &c->AckByte, 1, NULL);
                } else if (c->PendingWrite) {
                    QBT_REQUEST *r = QbtRequest(c->PendingWrite);
                    StartWire(c, r->Bytes, r->Length, c->PendingWrite);
                    c->PendingWrite = NULL;
                } else if (scoWireLen > 0) {
                    StartWire(c, c->ScoTxWire, scoWireLen, NULL);
                }
            }
            WdfInterruptReleaseLock(c->Interrupt);
        }
    }
    WdfSpinLockRelease(c->WorkLock);
}
static VOID QbtWatchdog(WDFTIMER timer) {
    QBT *c = QbtDevice(WdfTimerGetParentObject(timer));
    if (!c->Online)
        return;
    WdfSpinLockAcquire(c->WorkLock);
    ULONGLONG now = KeQueryInterruptTime();
    WdfInterruptAcquireLock(c->Interrupt);
    BOOLEAN recovered = FALSE;
    if (c->TxBytes && !c->TxDone) {
        ULONG rawM = QbtRead(c->U, 0x610);
        if (rawM & 1u) {
            /* Hardware already finished TX (M_CMD_DONE latched) but IRQ edge was missed. */
            QbtWrite(c->U, 0x618, rawM);
            c->TxDone = TRUE;
            QbtWrite(c->U, 0x614, 0x3300003c);
            recovered = TRUE;
        }
    }
    if ((QbtRead(c->U, 0x804) & 0x1ffffffu) > 0u) {
        ULONG rawS = QbtRead(c->U, 0x640);
        if (rawS)
            QbtWrite(c->U, 0x648, rawS);
        QbtDrainRx(c);
        recovered = TRUE;
    }
    BOOLEAN expired = !recovered && c->TxBytes && !c->TxDone && now >= c->TxDeadline;
    BOOLEAN idle = c->TxBytes == NULL;
    ULONG txLen = c->TxLength, txAt = c->TxAt;
    WdfInterruptReleaseLock(c->Interrupt);
    if (expired)
        QbtSetFault(c, STATUS_IO_TIMEOUT, 6u, QbtRead(c->U, 0x610), QbtRead(c->U, 0x800), (txLen << 16) | (txAt & 0xffffu));
    BOOLEAN service =
        recovered || expired ||
        (idle && (c->Ibs.State == 2 || (c->Ibs.State == 0 && now - c->Ibs.ChangedAt >= QBT_IBS_IDLE_TICKS)));
    WdfSpinLockRelease(c->WorkLock);
    if (service)
        WdfDpcEnqueue(c->Dpc);
}
static VOID QbtIo(WDFQUEUE queue, WDFREQUEST request, size_t outLength, size_t inLength, ULONG code) {
    QBT *c = QbtDevice(WdfIoQueueGetDevice(queue));
    PVOID in = NULL, out = NULL;
    NTSTATUS status = STATUS_INVALID_PARAMETER;
    size_t offset = FIELD_OFFSET(BTHX_HCI_READ_WRITE_CONTEXT, Data);
    if (WdfRequestGetRequestorMode(request) != KernelMode) {
        WdfRequestComplete(request, STATUS_ACCESS_DENIED);
        return;
    }
    if (inLength) {
        status = WdfRequestRetrieveInputBuffer(request, inLength, &in, NULL);
        if (!NT_SUCCESS(status))
            goto done;
    }
    if (outLength) {
        status = WdfRequestRetrieveOutputBuffer(request, outLength, &out, NULL);
        if (!NT_SUCCESS(status))
            goto done;
    }
    if (code == IOCTL_BTHX_GET_VERSION) {
        if (out && outLength >= sizeof(BTHX_VERSION)) {
            ((PBTHX_VERSION)out)->Version = BTHX_DDI_VERSION_1;
            WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, sizeof(BTHX_VERSION));
            return;
        }
        goto invalid;
    }
    if (code == IOCTL_BTHX_SET_VERSION) {
        status = in && inLength >= sizeof(BTHX_VERSION) && ((PBTHX_VERSION)in)->Version == BTHX_DDI_VERSION_1
                     ? STATUS_SUCCESS
                     : STATUS_NOT_SUPPORTED;
        goto done;
    }
    if (code == IOCTL_BTHX_QUERY_CAPABILITIES) {
        if (!out || outLength < sizeof(BTHX_CAPABILITIES))
            goto invalid;
        PBTHX_CAPABILITIES caps = out;
        RtlZeroMemory(caps, sizeof(*caps));
        caps->MaxAclTransferInSize = QBT_PACKET_MAX;
        caps->ScoSupport = ScoSupportHCIBypass;
        caps->MaxScoChannels = 1;
        WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, sizeof(*caps));
        return;
    }
    if (!c->Online) {
        status = STATUS_DEVICE_POWERED_OFF;
        goto done;
    }
    if (code == IOCTL_BTHX_READ_HCI) {
        if (!in || inLength != sizeof(BTHX_HCI_PACKET_TYPE) || !out ||
            outLength < sizeof(BTHX_HCI_READ_WRITE_CONTEXT))
            goto invalid;
        BTHX_HCI_PACKET_TYPE type = *(BTHX_HCI_PACKET_TYPE *)in;
        if (type != HciPacketEvent && type != HciPacketAclData)
            goto invalid;
        status = WdfRequestForwardToIoQueue(request, c->Reads[type == HciPacketAclData]);
        if (NT_SUCCESS(status)) {
            WdfDpcEnqueue(c->Dpc);
            return;
        }
        goto done;
    }
    if (code == IOCTL_BTHX_WRITE_HCI) {
        if (!in || inLength < offset || !out || outLength != sizeof(ULONG))
            goto invalid;
        PBTHX_HCI_READ_WRITE_CONTEXT h = in;
        ULONG n = h->DataLen;
        if (n > QBT_PACKET_MAX || n > inLength - offset)
            goto invalid;
        if (h->Type == HciPacketCommand) {
            if (n < 3 || n != (ULONG)h->Data[2] + 3)
                goto invalid;
        } else if (h->Type == HciPacketAclData) {
            if (n < 4 || n != (ULONG)h->Data[2] + ((ULONG)h->Data[3] << 8) + 4)
                goto invalid;
        } else
            goto invalid;
        WDF_OBJECT_ATTRIBUTES attrs;
        WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, QBT_REQUEST);
        status = WdfObjectAllocateContext(request, &attrs, NULL);
        if (!NT_SUCCESS(status))
            goto done;
        WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
        attrs.ParentObject = request;
        WDFMEMORY memory;
        QBT_REQUEST *r = QbtRequest(request);
        ULONG opcode = (h->Type == HciPacketCommand && n >= 3) ? ((ULONG)h->Data[0] | ((ULONG)h->Data[1] << 8)) : 0u;
        ULONG allocLen = (h->Type == HciPacketCommand && opcode == 0x0428u && n == 20u) ? 63u : (n + 1u);
        status = WdfMemoryCreate(&attrs, NonPagedPoolNx, QBT_TAG, allocLen, &memory, (PVOID *)&r->Bytes);
        if (!NT_SUCCESS(status))
            goto done;
        r->OrigLength = n;
        r->Length = n + 1;
        r->Bytes[0] = h->Type;
        RtlCopyMemory(r->Bytes + 1, h->Data, n);
        if (h->Type == HciPacketCommand &&
            (opcode == 0x043du || opcode == 0x043eu || opcode == 0x0428u || opcode == 0x0429u || opcode == 0x0026u)) {
            unsigned int outLen = n;
            WdfSpinLockAcquire(c->ScoLock);
            c->LastScoCmdOpcode = opcode;
            c->LastScoCmdLen = n;
            ULONG copy = n < sizeof(c->LastScoCmdBytes) ? n : (ULONG)sizeof(c->LastScoCmdBytes);
            RtlZeroMemory(c->LastScoCmdBytes, sizeof(c->LastScoCmdBytes));
            RtlCopyMemory(c->LastScoCmdBytes, h->Data, copy);
            ULONG flags = c->ScoConfigFlags;
            int patched = QbtScoPatchCommand(r->Bytes + 1, n, allocLen - 1u, flags, &outLen);
            if (patched > 0) {
                c->PatchedScoCmdCount++;
                r->Length = (ULONG)outLen + 1u;
                if (patched == 2)
                    c->Upgraded0428Pending = TRUE;
            }
            WdfSpinLockRelease(c->ScoLock);
        }
        status = WdfRequestForwardToIoQueue(request, c->Writes);
        if (NT_SUCCESS(status)) {
            WdfDpcEnqueue(c->Dpc);
            return;
        }
        goto done;
    }
    status = STATUS_INVALID_DEVICE_REQUEST;
    goto done;
invalid:
    status = STATUS_INVALID_PARAMETER;
done:
    WdfRequestComplete(request, status);
}
static VOID QbtChildIo(WDFQUEUE queue, WDFREQUEST request, size_t outLength, size_t inLength, ULONG code) {
    UNREFERENCED_PARAMETER(outLength);
    UNREFERENCED_PARAMETER(inLength);
    UNREFERENCED_PARAMETER(code);
    WDF_REQUEST_FORWARD_OPTIONS options;
    WDF_REQUEST_FORWARD_OPTIONS_INIT(&options);
    options.Flags = WDF_REQUEST_FORWARD_OPTION_SEND_AND_FORGET;
    WDFDEVICE parent = WdfPdoGetParent(WdfIoQueueGetDevice(queue));
    NTSTATUS status =
        WdfRequestForwardToParentDeviceIoQueue(request, WdfDeviceGetDefaultQueue(parent), &options);
    if (!NT_SUCCESS(status))
        WdfRequestComplete(request, status);
}
static NTSTATUS Child(WDFDEVICE parent) {
    PWDFDEVICE_INIT init = WdfPdoInitAllocate(parent);
    if (!init)
        return STATUS_INSUFFICIENT_RESOURCES;
    DECLARE_CONST_UNICODE_STRING(id, L"Dada\\WCN7861_BLUETOOTH");
    DECLARE_CONST_UNICODE_STRING(compatible, L"MS_BTHX_BTHMINI");
    DECLARE_CONST_UNICODE_STRING(instance, L"0");
    DECLARE_CONST_UNICODE_STRING(text, L"Xiaomi 15 WCN7861 Bluetooth");
    DECLARE_CONST_UNICODE_STRING(location, L"Qualcomm GENI UART");
    NTSTATUS status = WdfPdoInitAssignDeviceID(init, &id);
    if (!NT_SUCCESS(status))
        goto failed;
    status = WdfPdoInitAddHardwareID(init, &id);
    if (!NT_SUCCESS(status))
        goto failed;
    status = WdfPdoInitAddCompatibleID(init, &compatible);
    if (!NT_SUCCESS(status))
        goto failed;
    status = WdfPdoInitAssignInstanceID(init, &instance);
    if (!NT_SUCCESS(status))
        goto failed;
    status = WdfPdoInitAddDeviceText(init, &text, &location, 0x409);
    if (!NT_SUCCESS(status))
        goto failed;
    WdfPdoInitSetDefaultLocale(init, 0x409);
    WdfPdoInitAllowForwardingRequestToParent(init);
    WdfDeviceInitSetDeviceType(init, FILE_DEVICE_BLUETOOTH);
    WDFDEVICE child;
    status = WdfDeviceCreate(&init, WDF_NO_OBJECT_ATTRIBUTES, &child);
    if (!NT_SUCCESS(status))
        goto failed;
    WDF_DEVICE_PNP_CAPABILITIES pnp;
    WDF_DEVICE_PNP_CAPABILITIES_INIT(&pnp);
    pnp.Removable = WdfFalse;
    pnp.SurpriseRemovalOK = WdfFalse;
    pnp.UniqueID = WdfTrue;
    pnp.Address = 0;
    pnp.UINumber = 0;
    WdfDeviceSetPnpCapabilities(child, &pnp);
    WDF_DEVICE_POWER_CAPABILITIES power;
    WDF_DEVICE_POWER_CAPABILITIES_INIT(&power);
    power.DeviceD1 = WdfFalse;
    power.DeviceD2 = WdfFalse;
    power.DeviceState[PowerSystemWorking] = PowerDeviceD0;
    for (ULONG i = PowerSystemSleeping1; i < PowerSystemMaximum; i++)
        power.DeviceState[i] = PowerDeviceD3;
    WdfDeviceSetPowerCapabilities(child, &power);
    WDF_IO_QUEUE_CONFIG config;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&config, WdfIoQueueDispatchParallel);
    config.PowerManaged = WdfFalse;
    config.EvtIoDeviceControl = QbtChildIo;
    config.EvtIoInternalDeviceControl = QbtChildIo;
    status = WdfIoQueueCreate(child, &config, WDF_NO_OBJECT_ATTRIBUTES, NULL);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(child);
        return status;
    }
    status = WdfFdoAddStaticChild(parent, child);
    if (!NT_SUCCESS(status))
        WdfObjectDelete(child);
    return status;
failed:
    if (init)
        WdfDeviceInitFree(init);
    return status;
}
static NTSTATUS QbtPrepare(WDFDEVICE device, WDFCMRESLIST raw, WDFCMRESLIST translated) {
    QBT *c = QbtDevice(device);
    BOOLEAN uart = FALSE, irq = FALSE;
    ULONG snapshot[8] = {0};
    for (ULONG i = 0; i < WdfCmResourceListGetCount(raw); i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR r = WdfCmResourceListGetDescriptor(raw, i);
        if (r->Type == CmResourceTypeMemory && r->u.Memory.Start.QuadPart == 0x898000 &&
            r->u.Memory.Length == 0x4000)
            uart = TRUE;
        if (r->Type == CmResourceTypeInterrupt) {
            snapshot[0] = r->u.Interrupt.Vector;
            snapshot[1] = r->u.Interrupt.Level;
            snapshot[2] = r->Flags;
            snapshot[3] = (ULONG)r->u.Interrupt.Affinity;
            if (r->u.Interrupt.Vector == 493 && !(r->Flags & CM_RESOURCE_INTERRUPT_LATCHED))
                irq = TRUE;
        }
    }
    for (ULONG i = 0; i < WdfCmResourceListGetCount(translated); i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR r = WdfCmResourceListGetDescriptor(translated, i);
        if (r->Type == CmResourceTypeInterrupt) {
            snapshot[4] = r->u.Interrupt.Vector;
            snapshot[5] = r->u.Interrupt.Level;
            snapshot[6] = r->Flags;
            snapshot[7] = (ULONG)r->u.Interrupt.Affinity;
        }
    }
    WDFKEY key;
    if (NT_SUCCESS(WdfDriverOpenParametersRegistryKey(WdfGetDriver(), KEY_SET_VALUE,
                                                       WDF_NO_OBJECT_ATTRIBUTES, &key))) {
        DECLARE_CONST_UNICODE_STRING(name, L"DadaBtInterruptResource");
        WdfRegistryAssignValue(key, &name, REG_BINARY, sizeof(snapshot), snapshot);
        WdfRegistryClose(key);
    }
    /* A ROOT device can report untranslated GSI values as an interrupt level.
     * Reject that resource before KMDF can connect it during the D0 transition. */
    if (!uart || (c->Enabled && (!irq || snapshot[5] <= DISPATCH_LEVEL || snapshot[5] > HIGH_LEVEL))) {
        QbtRecord(c, 1, STATUS_DEVICE_CONFIGURATION_ERROR);
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }
    NTSTATUS status = QbtMap(c, translated);
    QbtRecord(c, 2, status);
    if (!NT_SUCCESS(status))
        QbtUnmap(c);
    return status;
}
static VOID QbtScoIo(WDFQUEUE queue, WDFREQUEST request, size_t outLength, size_t inLength, ULONG code) {
    UNREFERENCED_PARAMETER(queue);
    KPROCESSOR_MODE mode = WdfRequestGetRequestorMode(request);
    if (mode != KernelMode && !SeSinglePrivilegeCheck(RtlConvertLongToLuid(SE_LOAD_DRIVER_PRIVILEGE), mode)) {
        WdfRequestComplete(request, STATUS_ACCESS_DENIED);
        return;
    }
    PVOID in = NULL, out = NULL;
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    ULONG_PTR info = 0;
    if (inLength) {
        status = WdfRequestRetrieveInputBuffer(request, inLength, &in, NULL);
        if (!NT_SUCCESS(status)) {
            WdfRequestComplete(request, status);
            return;
        }
    }
    if (outLength) {
        status = WdfRequestRetrieveOutputBuffer(request, outLength, &out, NULL);
        if (!NT_SUCCESS(status)) {
            WdfRequestComplete(request, status);
            return;
        }
    }

    if (code == IOCTL_DADA_BT_SCO_PROBE_HFP) {
        if (!in || inLength < sizeof(DADA_BT_SCO_HFP_PROBE_REQ) || !out ||
            outLength < sizeof(DADA_BT_SCO_HFP_PROBE_RESP)) {
            WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
            return;
        }
        DADA_BT_SCO_HFP_PROBE_REQ reqCopy = *(const DADA_BT_SCO_HFP_PROBE_REQ *)in;
        const DADA_BT_SCO_HFP_PROBE_REQ *req = &reqCopy;
        DADA_BT_SCO_HFP_PROBE_RESP *resp = (DADA_BT_SCO_HFP_PROBE_RESP *)out;
        RtlZeroMemory(resp, sizeof(*resp));
        KeWaitForSingleObject(&gProbeHfpMutex, Executive, KernelMode, FALSE, NULL);
        if (req->Action == 3u) {
            if (gProbeHfpFile && gProbeHfpDev) {
                resp->ActionStatus = (int)ProbeSendHfpIoctl(gProbeHfpDev, gProbeHfpFile,
                                                            IOCTL_BTHHFP_STREAM_CLOSE, NULL, 0, NULL, 0, NULL);
                ProbeHfpCloseLocked();
            } else {
                resp->ActionStatus = (int)STATUS_DEVICE_NOT_CONNECTED;
            }
            KeReleaseMutex(&gProbeHfpMutex, FALSE);
            WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, sizeof(*resp));
            return;
        }
        if (req->SymLinkChars == 0 || req->SymLinkChars >= 256u) {
            KeReleaseMutex(&gProbeHfpMutex, FALSE);
            WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
            return;
        }
        if (!gProbeHfpFile) {
            UNICODE_STRING sym;
            WCHAR linkBuf[256];
            RtlZeroMemory(linkBuf, sizeof(linkBuf));
            RtlCopyMemory(linkBuf, req->SymLink, req->SymLinkChars * sizeof(WCHAR));
            sym.Buffer = linkBuf;
            sym.Length = (USHORT)(req->SymLinkChars * sizeof(WCHAR));
            sym.MaximumLength = sizeof(linkBuf);
            NTSTATUS ost = IoGetDeviceObjectPointer(&sym, STANDARD_RIGHTS_ALL, &gProbeHfpFile, &gProbeHfpDev);
            resp->OpenStatus = (int)ost;
            if (!NT_SUCCESS(ost)) {
                gProbeHfpFile = NULL;
                gProbeHfpDev = NULL;
                KeReleaseMutex(&gProbeHfpMutex, FALSE);
                WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, sizeof(*resp));
                return;
            }
        }
        BTHHFP_AUDIO_DEVICE_CAPABILTIES caps;
        BTHHFP_AUDIO_DEVICE_CAPABILTIES_INIT(&caps);
        caps.Supports16kHzSampling = req->Supports16kHz ? TRUE : FALSE;
        resp->CapsStatus = (int)ProbeSendHfpIoctl(gProbeHfpDev, gProbeHfpFile,
                                                  IOCTL_BTHHFP_DEVICE_INDICATE_AUDIO_DEVICE_CAPABILITIES,
                                                  &caps, sizeof(caps), NULL, 0, NULL);
        ULONG_PTR descNeed = 0;
        NTSTATUS dst = ProbeSendHfpIoctl(gProbeHfpDev, gProbeHfpFile, IOCTL_BTHHFP_DEVICE_GET_DESCRIPTOR2,
                                         NULL, 0, NULL, 0, &descNeed);
        if (dst == STATUS_BUFFER_TOO_SMALL && descNeed >= sizeof(BTHHFP_DESCRIPTOR2) && descNeed <= 4096u) {
            PBTHHFP_DESCRIPTOR2 desc = (PBTHHFP_DESCRIPTOR2)ExAllocatePool2(POOL_FLAG_NON_PAGED, descNeed, QBT_TAG);
            if (desc) {
                dst = ProbeSendHfpIoctl(gProbeHfpDev, gProbeHfpFile, IOCTL_BTHHFP_DEVICE_GET_DESCRIPTOR2,
                                        NULL, 0, desc, (ULONG)descNeed, NULL);
                if (NT_SUCCESS(dst)) {
                    resp->SupportsVolume = desc->SupportsVolume ? 1u : 0u;
                    resp->SupportsNrec = desc->SupportsNREC ? 1u : 0u;
                    if (desc->FriendlyName.Buffer && desc->FriendlyName.Length > 0) {
                        ULONG chars = desc->FriendlyName.Length / sizeof(WCHAR);
                        if (chars > 63u)
                            chars = 63u;
                        RtlCopyMemory(resp->FriendlyName, desc->FriendlyName.Buffer, chars * sizeof(WCHAR));
                        resp->FriendlyNameChars = chars;
                    }
                }
                ExFreePoolWithTag(desc, QBT_TAG);
            } else {
                dst = STATUS_INSUFFICIENT_RESOURCES;
            }
        }
        resp->DescStatus = (int)dst;
        BOOL connVal = TRUE;
        resp->ConnStatusIoctl = (int)ProbeSendHfpIoctl(gProbeHfpDev, gProbeHfpFile,
                                                       IOCTL_BTHHFP_DEVICE_GET_CONNECTION_STATUS_UPDATE,
                                                       &connVal, sizeof(connVal), &connVal, sizeof(connVal), NULL);
        resp->Connected = connVal ? 1u : 0u;
        HFP_BYPASS_CODEC_ID_VERSION cver = REQ_HFP_BYPASS_CODEC_ID_V1;
        HFP_BYPASS_CODEC_ID_V1 cid;
        cid.CodecId = 0;
        resp->CodecStatus = (int)ProbeSendHfpIoctl(gProbeHfpDev, gProbeHfpFile, IOCTL_BTHHFP_DEVICE_GET_CODEC_ID,
                                                   &cver, sizeof(cver), &cid, sizeof(cid), NULL);
        resp->CodecId = cid.CodecId;
        if (req->Action == 2u) {
            resp->ActionStatus = (int)ProbeSendHfpIoctl(gProbeHfpDev, gProbeHfpFile,
                                                        IOCTL_BTHHFP_STREAM_OPEN, NULL, 0, NULL, 0, NULL);
        } else {
            ProbeHfpCloseLocked();
        }
        KeReleaseMutex(&gProbeHfpMutex, FALSE);
        WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, sizeof(*resp));
        return;
    }

    QBT *c = ScoAcquireQbt();
    if (!c) {
        if (code == IOCTL_DADA_BT_SCO_GET_STATUS && out && outLength >= sizeof(DADA_BT_SCO_STATUS)) {
            KIRQL girql;
            BOOLEAN have = FALSE;
            DADA_BT_SCO_STATUS snap;
            KeAcquireSpinLock(&gScoGlobalLock, &girql);
            if (gHasLastScoStatus) {
                snap = gLastScoStatus;
                have = TRUE;
            }
            KeReleaseSpinLock(&gScoGlobalLock, girql);
            if (have) {
                snap.Online = 0u;
                *(DADA_BT_SCO_STATUS *)out = snap;
                WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, sizeof(snap));
                return;
            }
        }
        WdfRequestComplete(request, STATUS_DEVICE_NOT_CONNECTED);
        return;
    }

    if (code == IOCTL_DADA_BT_SCO_GET_STATUS) {
        if (!out || outLength < sizeof(DADA_BT_SCO_STATUS)) {
            status = STATUS_BUFFER_TOO_SMALL;
        } else {
            DADA_BT_SCO_STATUS *st = (DADA_BT_SCO_STATUS *)out;
            WdfSpinLockAcquire(c->ScoLock);
            FillScoStatusLocked(c, st);
            WdfSpinLockRelease(c->ScoLock);
            status = STATUS_SUCCESS;
            info = sizeof(*st);
        }
    } else if (code == IOCTL_DADA_BT_SCO_READ_RX) {
        if (!out || outLength == 0) {
            status = STATUS_INVALID_PARAMETER;
        } else {
            PUCHAR dst = (PUCHAR)out;
            ULONG want = outLength > DADA_BT_SCO_RING_SIZE ? DADA_BT_SCO_RING_SIZE : (ULONG)outLength;
            ULONG got = 0;
            WdfSpinLockAcquire(c->ScoLock);
            while (got < want && c->ScoRxRead != c->ScoRxWrite) {
                dst[got++] = c->ScoRxRing[c->ScoRxRead];
                c->ScoRxRead = (c->ScoRxRead + 1u) & (DADA_BT_SCO_RING_SIZE - 1u);
            }
            WdfSpinLockRelease(c->ScoLock);
            status = STATUS_SUCCESS;
            info = got;
        }
    } else if (code == IOCTL_DADA_BT_SCO_WRITE_TX) {
        if (!in || inLength == 0 || inLength > 4096u) {
            status = STATUS_INVALID_PARAMETER;
        } else if (!c->Online) {
            status = STATUS_DEVICE_POWERED_OFF;
        } else {
            const UCHAR *src = (const UCHAR *)in;
            ULONG total = (ULONG)inLength;
            WdfSpinLockAcquire(c->ScoLock);
            if (!c->ScoActive) {
                status = STATUS_DEVICE_NOT_CONNECTED;
            } else {
                for (ULONG i = 0; i < total; i++) {
                    if (c->ScoTxRingCount >= DADA_BT_SCO_RING_SIZE) {
                        c->ScoTxRingRead = (c->ScoTxRingRead + 1u) & (DADA_BT_SCO_RING_SIZE - 1u);
                        c->ScoTxRingCount--;
                    }
                    c->ScoTxRing[c->ScoTxRingWrite] = src[i];
                    c->ScoTxRingWrite = (c->ScoTxRingWrite + 1u) & (DADA_BT_SCO_RING_SIZE - 1u);
                    c->ScoTxRingCount++;
                }
                /* Keep TX queue latency bounded (~30 ms) if host clock drifts ahead of eSCO clock. */
                if (c->ScoTxRingCount > 960u) {
                    ULONG drop = (c->ScoTxRingCount - 480u) & ~1u;
                    c->ScoTxRingRead = (c->ScoTxRingRead + drop) & (DADA_BT_SCO_RING_SIZE - 1u);
                    c->ScoTxRingCount -= drop;
                    c->ScoTxDroppedPackets++;
                }
                status = STATUS_SUCCESS;
                info = total;
            }
            WdfSpinLockRelease(c->ScoLock);
        }
    } else if (code == IOCTL_DADA_BT_SCO_SET_CONFIG) {
        if (!in || inLength < sizeof(DADA_BT_SCO_CONFIG)) {
            status = STATUS_INVALID_PARAMETER;
        } else {
            const DADA_BT_SCO_CONFIG *cfg = (const DADA_BT_SCO_CONFIG *)in;
            WdfSpinLockAcquire(c->ScoLock);
            c->ScoConfigFlags = cfg->ConfigFlags;
            WdfSpinLockRelease(c->ScoLock);
            status = STATUS_SUCCESS;
            info = 0;
        }
    }

    ScoReleaseQbt(c);
    WdfRequestCompleteWithInformation(request, status, info);
}

static NTSTATUS QbtRelease(WDFDEVICE device, WDFCMRESLIST resources) {
    UNREFERENCED_PARAMETER(resources);
    QBT *c = QbtDevice(device);
    KIRQL irql;
    KeAcquireSpinLock(&gScoGlobalLock, &irql);
    if (gScoActiveQbt == c)
        gScoActiveQbt = NULL;
    KeReleaseSpinLock(&gScoGlobalLock, irql);
    QbtUnmap(c);
    return STATUS_SUCCESS;
}
static NTSTATUS QbtD0Entry(WDFDEVICE device, WDF_POWER_DEVICE_STATE previous) {
    UNREFERENCED_PARAMETER(previous);
    QBT *c = QbtDevice(device);
    c->Fault = 0;
    c->FaultWhere = c->FaultM = c->FaultS = c->FaultInfo = 0;
    c->RingRead = c->RingWrite = 0;
    c->FrameHave = 0;
    c->Paused = FALSE;
    c->AckPending = FALSE;
    c->TxDone = FALSE;
    c->Ibs.State = 0;
    ScoResetState(c);
    NTSTATUS probe = QbtProbe(c);
    if (!NT_SUCCESS(probe) || !c->Enabled)
        return probe;
    WdfIoQueueStart(c->Writes);
    WdfIoQueueStart(c->Reads[0]);
    WdfIoQueueStart(c->Reads[1]);
    PLATFORM_LOCK_GUARD wcnGuard = {0};
    (VOID)PlatformWcnRadioLockAcquire(&wcnGuard);
    NTSTATUS status = STATUS_UNSUCCESSFUL;
    for (ULONG attempt = 0; attempt < 2u; attempt++) {
        status = QbtStart(c);
        if (NT_SUCCESS(status))
            break;
        QbtStop(c);
        if (attempt + 1u < 2u) {
            LARGE_INTEGER retryDelay;
            retryDelay.QuadPart = -2500000LL;
            KeDelayExecutionThread(KernelMode, FALSE, &retryDelay);
        }
    }
    PlatformLockRelease(&wcnGuard);
    QbtRecord(c, 90, status);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    KIRQL irql;
    KeAcquireSpinLock(&gScoGlobalLock, &irql);
    gScoActiveQbt = c;
    KeReleaseSpinLock(&gScoGlobalLock, irql);
    c->Ibs.ChangedAt = KeQueryInterruptTime();
    WdfTimerStart(c->Timer, WDF_REL_TIMEOUT_IN_MS(100));
    return STATUS_SUCCESS;
}
static NTSTATUS QbtD0Exit(WDFDEVICE device, WDF_POWER_DEVICE_STATE target) {
    UNREFERENCED_PARAMETER(target);
    QBT *c = QbtDevice(device);
    {
        WDFKEY key;
        if (NT_SUCCESS(WdfDriverOpenParametersRegistryKey(WdfGetDriver(), KEY_SET_VALUE,
                                                           WDF_NO_OBJECT_ATTRIBUTES, &key))) {
            DECLARE_CONST_UNICODE_STRING(nFault, L"DadaBtFault");
            DECLARE_CONST_UNICODE_STRING(nWhere, L"DadaBtFaultWhere");
            DECLARE_CONST_UNICODE_STRING(nM, L"DadaBtFaultM");
            DECLARE_CONST_UNICODE_STRING(nS, L"DadaBtFaultS");
            DECLARE_CONST_UNICODE_STRING(nInfo, L"DadaBtFaultInfo");
            DECLARE_CONST_UNICODE_STRING(nPkt, L"DadaBtHcScoPktLen");
            DECLARE_CONST_UNICODE_STRING(nMax, L"DadaBtHcScoMaxPkts");
            WdfRegistryAssignULong(key, &nFault, (ULONG)c->Fault);
            WdfRegistryAssignULong(key, &nWhere, c->FaultWhere);
            WdfRegistryAssignULong(key, &nM, c->FaultM);
            WdfRegistryAssignULong(key, &nS, c->FaultS);
            WdfRegistryAssignULong(key, &nInfo, c->FaultInfo);
            WdfRegistryAssignULong(key, &nPkt, c->HcScoPktLen);
            WdfRegistryAssignULong(key, &nMax, c->HcScoMaxPkts);
            WdfRegistryClose(key);
        }
    }
    KeWaitForSingleObject(&gProbeHfpMutex, Executive, KernelMode, FALSE, NULL);
    ProbeHfpCloseLocked();
    KeReleaseMutex(&gProbeHfpMutex, FALSE);
    KIRQL irql;
    KeAcquireSpinLock(&gScoGlobalLock, &irql);
    if (gScoActiveQbt == c)
        gScoActiveQbt = NULL;
    KeReleaseSpinLock(&gScoGlobalLock, irql);
    InterlockedExchange(&c->Online, 0);
    ScoResetState(c);
    WdfTimerStop(c->Timer, TRUE);
    WdfDpcCancel(c->Dpc, TRUE);
    if (c->TxRequest) {
        CompleteWrite(c->TxRequest, STATUS_DEVICE_POWERED_OFF);
        c->TxRequest = NULL;
    }
    c->TxBytes = NULL;
    if (c->PendingWrite) {
        CompleteWrite(c->PendingWrite, STATUS_DEVICE_POWERED_OFF);
        c->PendingWrite = NULL;
    }
    WdfIoQueuePurgeSynchronously(c->Writes);
    WdfIoQueuePurgeSynchronously(c->Reads[0]);
    WdfIoQueuePurgeSynchronously(c->Reads[1]);
    FreePackets(c);
    QbtStop(c);
    return STATUS_SUCCESS;
}
static NTSTATUS QbtAdd(WDFDRIVER driver, PWDFDEVICE_INIT init) {
    UNREFERENCED_PARAMETER(driver);
    WdfDeviceInitSetDeviceType(init, FILE_DEVICE_BUS_EXTENDER);
    WDF_PNPPOWER_EVENT_CALLBACKS pnp;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnp);
    pnp.EvtDevicePrepareHardware = QbtPrepare;
    pnp.EvtDeviceReleaseHardware = QbtRelease;
    pnp.EvtDeviceD0Entry = QbtD0Entry;
    pnp.EvtDeviceD0Exit = QbtD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(init, &pnp);
    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, QBT);
    WDFDEVICE device;
    NTSTATUS status = WdfDeviceCreate(&init, &attrs, &device);
    if (!NT_SUCCESS(status))
        return status;
    QBT *c = QbtDevice(device);
    c->Device = device;
    c->ScoConfigFlags = DADA_BT_SCO_FLAG_PATCH_ENHANCED | DADA_BT_SCO_FLAG_UPGRADE_LEGACY;
    WDFKEY key;
    ULONG enabled = 0;
    if (NT_SUCCESS(WdfDriverOpenParametersRegistryKey(WdfGetDriver(), KEY_QUERY_VALUE,
                                                      WDF_NO_OBJECT_ATTRIBUTES, &key))) {
        DECLARE_CONST_UNICODE_STRING(value, L"EnableBluetooth");
        WdfRegistryQueryULong(key, &value, &enabled);
        WdfRegistryClose(key);
    }
    c->Enabled = enabled == 1;
    InitializeListHead(c->Packets);
    InitializeListHead(c->Packets + 1);
    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ParentObject = device;
    status = WdfSpinLockCreate(&attrs, &c->WorkLock);
    if (!NT_SUCCESS(status))
        return status;
    status = WdfSpinLockCreate(&attrs, &c->ScoLock);
    if (!NT_SUCCESS(status))
        return status;
    WDF_IO_QUEUE_CONFIG queue;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queue, WdfIoQueueDispatchParallel);
    queue.PowerManaged = WdfFalse;
    queue.EvtIoDeviceControl = QbtIo;
    queue.EvtIoInternalDeviceControl = QbtIo;
    status = WdfIoQueueCreate(device, &queue, WDF_NO_OBJECT_ATTRIBUTES, NULL);
    if (!NT_SUCCESS(status))
        return status;
    status = Queue(device, &c->Writes);
    if (!NT_SUCCESS(status))
        return status;
    for (ULONG i = 0; i < 2; i++) {
        status = Queue(device, c->Reads + i);
        if (!NT_SUCCESS(status))
            return status;
    }
    WDF_DPC_CONFIG dpc;
    WDF_DPC_CONFIG_INIT(&dpc, QbtDpc);
    dpc.AutomaticSerialization = FALSE;
    status = WdfDpcCreate(&dpc, &attrs, &c->Dpc);
    if (!NT_SUCCESS(status))
        return status;
    WDF_TIMER_CONFIG timer;
    WDF_TIMER_CONFIG_INIT_PERIODIC(&timer, QbtWatchdog, 100);
    timer.AutomaticSerialization = FALSE;
    status = WdfTimerCreate(&timer, &attrs, &c->Timer);
    if (!NT_SUCCESS(status))
        return status;
    if (c->Enabled) {
        WDF_INTERRUPT_CONFIG interrupt;
        WDF_INTERRUPT_CONFIG_INIT(&interrupt, QbtIsr, NULL);
        interrupt.EvtInterruptEnable = QbtInterruptEnable;
        interrupt.EvtInterruptDisable = QbtInterruptDisable;
        status = WdfInterruptCreate(device, &interrupt, WDF_NO_OBJECT_ATTRIBUTES, &c->Interrupt);
        if (!NT_SUCCESS(status))
            return status;
    }
    return c->Enabled ? Child(device) : STATUS_SUCCESS;
}
static VOID QbtUnload(WDFDRIVER driver) {
    UNREFERENCED_PARAMETER(driver);
    KeWaitForSingleObject(&gProbeHfpMutex, Executive, KernelMode, FALSE, NULL);
    ProbeHfpCloseLocked();
    KeReleaseMutex(&gProbeHfpMutex, FALSE);
    gScoControlDevice = NULL;
}
DRIVER_INITIALIZE DriverEntry;
DRIVER_INITIALIZE DadaBluetoothEntry;
DRIVER_INITIALIZE FxDriverEntry;
void __security_init_cookie(void);
__declspec(safebuffers) NTSTATUS DadaBluetoothEntry(PDRIVER_OBJECT object, PUNICODE_STRING registry) {
    __security_init_cookie();
    return FxDriverEntry(object, registry);
}
#define DADA_PKG_DIR_DEFINE
#include "../platform/pkg_dir.h"

NTSTATUS DriverEntry(PDRIVER_OBJECT object, PUNICODE_STRING registry) {
    DadaPkgDirSave(registry);
    KeInitializeSpinLock(&gScoGlobalLock);
    KeInitializeMutex(&gProbeHfpMutex, 0);
    WDF_DRIVER_CONFIG config;
    WDF_DRIVER_CONFIG_INIT(&config, QbtAdd);
    config.EvtDriverUnload = QbtUnload;
    WDFDRIVER driver = NULL;
    NTSTATUS status = WdfDriverCreate(object, registry, WDF_NO_OBJECT_ATTRIBUTES, &config, &driver);
    if (!NT_SUCCESS(status))
        return status;
    DECLARE_CONST_UNICODE_STRING(sddl, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)");
    PWDFDEVICE_INIT cinit = WdfControlDeviceInitAllocate(driver, &sddl);
    if (cinit) {
        DECLARE_CONST_UNICODE_STRING(devName, DADA_BT_SCO_DEVICE_NAME);
        DECLARE_CONST_UNICODE_STRING(symName, DADA_BT_SCO_SYMLINK_NAME);
        WdfDeviceInitSetDeviceType(cinit, FILE_DEVICE_BLUETOOTH);
        WdfDeviceInitSetIoType(cinit, WdfDeviceIoBuffered);
        if (NT_SUCCESS(WdfDeviceInitAssignName(cinit, &devName))) {
            WDFDEVICE cdev = NULL;
            if (NT_SUCCESS(WdfDeviceCreate(&cinit, WDF_NO_OBJECT_ATTRIBUTES, &cdev))) {
                WDF_IO_QUEUE_CONFIG cq;
                WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&cq, WdfIoQueueDispatchParallel);
                cq.PowerManaged = WdfFalse;
                cq.EvtIoDeviceControl = QbtScoIo;
                cq.EvtIoInternalDeviceControl = QbtScoIo;
                if (NT_SUCCESS(WdfIoQueueCreate(cdev, &cq, WDF_NO_OBJECT_ATTRIBUTES, NULL)) &&
                    NT_SUCCESS(WdfDeviceCreateSymbolicLink(cdev, &symName))) {
                    WdfControlFinishInitializing(cdev);
                    gScoControlDevice = cdev;
                } else {
                    WdfObjectDelete(cdev);
                }
            }
        }
        if (cinit)
            WdfDeviceInitFree(cinit);
    }
    return STATUS_SUCCESS;
}

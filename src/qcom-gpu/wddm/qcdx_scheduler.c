#include "qcdx_adapter.h"
#include "qcdx_iris_vpu.h"
#include "../../platform/lock.h"

static BOOLEAN IsHardwareJob(const QCDX_DMA *dma) {
    return dma->Operation == QcdxDmaVirtualIbs;
}

static BOOLEAN VerifyPrivDataCrc(const uint8_t *buf, uint32_t totalSize, uint32_t expectedCrc) {
    if (totalSize < QCT_PRIVDATA_HEADER_SIZE || (totalSize & 3u)) {
        return FALSE;
    }
    uint32_t crc = 0;
    const uint32_t *words = (const uint32_t *)buf;
    size_t count = totalSize / 4u;
    for (size_t i = 0; i < count; i++) {
        uint32_t w = (i == 3u) ? 0u : words[i]; /* +0x0C is crc32 */
        crc = (QCT_PRIVDATA_CRC_POLY * (crc >> 31)) ^ (crc << 1) ^ w;
    }
    return crc == expectedCrc;
}

static NTSTATUS ParsePrivDataSubmit(const QCDX_CONTEXT *ctx, const uint8_t *buf, ULONG bufSize, QCDX_DMA *dma) {
    if (!ctx || !buf || bufSize < QCT_PRIVDATA_HEADER_SIZE) return STATUS_INVALID_PARAMETER;

    const qct_privdata_header_t *hdr = (const qct_privdata_header_t *)buf;
    if (hdr->magic != QCT_PRIVDATA_MAGIC) return STATUS_INVALID_PARAMETER;
    if (hdr->totalSize < QCT_PRIVDATA_HEADER_SIZE || hdr->totalSize > bufSize || (hdr->totalSize & 3u)) {
        return STATUS_INVALID_PARAMETER;
    }
    if ((hdr->flags & QCT_PRIVDATA_FLAG_CRC32) &&
        !VerifyPrivDataCrc(buf, hdr->totalSize, hdr->crc32)) {
        return STATUS_INVALID_PARAMETER;
    }

    BOOLEAN isVideoNode = (ctx->Adapter && ctx->Adapter->EnableIrisVpu >= 2u &&
                           (ctx->Node == QCT_VED_NODE_DECODE || ctx->Node == QCT_VED_NODE_ENCODE));
    ULONGLONG savedRoot = dma->RootPhysical;
    BOOLEAN hasVideoSubmit = FALSE;

    ULONG offset = QCT_PRIVDATA_HEADER_SIZE;
    for (uint32_t bIdx = 0; bIdx < hdr->blockCount && offset < hdr->totalSize; bIdx++) {
        if (hdr->totalSize - offset < sizeof(qct_privdata_block_header_t)) {
            QcdxReleaseMappings(dma);
            return STATUS_INVALID_PARAMETER;
        }
        const qct_privdata_block_header_t *blk = (const qct_privdata_block_header_t *)(buf + offset);
        if (blk->blockSize < sizeof(qct_privdata_block_header_t) ||
            blk->blockSize > hdr->totalSize - offset) {
            QcdxReleaseMappings(dma);
            return STATUS_INVALID_PARAMETER;
        }

        if (blk->blockId == QCT_PRIVDATA_BLOCK_END) {
            break;
        } else if (blk->blockId == QCT_PRIVDATA_BLOCK_METADATA) {
            if (blk->blockSize < sizeof(qct_privdata_metadata_block_t)) {
                QcdxReleaseMappings(dma);
                return STATUS_INVALID_PARAMETER;
            }
            const qct_privdata_metadata_block_t *meta = (const qct_privdata_metadata_block_t *)(buf + offset);
            if (meta->clientHint > 6u) {
                QcdxReleaseMappings(dma);
                return STATUS_INVALID_PARAMETER;
            }
        } else if (blk->blockId == QCT_PRIVDATA_BLOCK_HWL && isVideoNode) {
            if (hasVideoSubmit) {
                QcdxReleaseMappings(dma);
                return STATUS_INVALID_PARAMETER;
            }
            ULONG videoBytes = blk->blockSize - (ULONG)sizeof(qct_privdata_block_header_t);
            if (videoBytes > 0x10000u) {
                QcdxReleaseMappings(dma);
                return STATUS_INVALID_PARAMETER;
            }
            dma->VideoRootPhysical = savedRoot;
            dma->VideoNode = ctx->Node;
            dma->VideoPayloadBytes = videoBytes;
            dma->VideoHeapPayload = NULL;
            dma->VideoIbVa = 0ULL;
            dma->VideoIbWords = 0u;
            if (videoBytes > 0u) {
                const uint8_t *videoPtr = buf + offset + sizeof(qct_privdata_block_header_t);
                if (videoBytes <= sizeof(dma->VideoInline)) {
                    RtlCopyMemory(dma->VideoInline, videoPtr, videoBytes);
                } else {
                    PVOID heapCopy = ExAllocatePool2(POOL_FLAG_NON_PAGED, videoBytes, QCDX_TAG);
                    if (!heapCopy) {
                        QcdxReleaseMappings(dma);
                        return STATUS_INSUFFICIENT_RESOURCES;
                    }
                    RtlCopyMemory(heapCopy, videoPtr, videoBytes);
                    dma->VideoHeapPayload = heapCopy;
                }
            }
            hasVideoSubmit = TRUE;
        } else if (blk->blockId == QCT_PRIVDATA_BLOCK_HWL) {
            ULONG inner = sizeof(qct_privdata_block_header_t);
            while (inner < blk->blockSize) {
                if (blk->blockSize - inner < sizeof(qct_privdata_block_header_t)) {
                    QcdxReleaseMappings(dma);
                    return STATUS_INVALID_PARAMETER;
                }
                const uint8_t *innerPtr = buf + offset + inner;
                const qct_privdata_block_header_t *iblk = (const qct_privdata_block_header_t *)innerPtr;
                if (iblk->blockSize < sizeof(qct_privdata_block_header_t) ||
                    iblk->blockSize > blk->blockSize - inner) {
                    QcdxReleaseMappings(dma);
                    return STATUS_INVALID_PARAMETER;
                }

                if (iblk->blockId == QCT_A8X_BLOCK_IB1_CHAINING) {
                    const ULONG hdrSz = (ULONG)FIELD_OFFSET(qct_a8x_ib1_chaining_block_t, entries);
                    if (iblk->blockSize < hdrSz) {
                        QcdxReleaseMappings(dma);
                        return STATUS_INVALID_PARAMETER;
                    }
                    const qct_a8x_ib1_chaining_block_t *chain = (const qct_a8x_ib1_chaining_block_t *)innerPtr;
                    ULONG maxEntries = (iblk->blockSize - hdrSz) / sizeof(qct_ib1_cmdbuf_entry_t);
                    if (chain->numCmdBuffers > maxEntries) {
                        QcdxReleaseMappings(dma);
                        return STATUS_INVALID_PARAMETER;
                    }

                    BOOLEAN containerPacked = (chain->flags & QCT_IB1_CHAIN_FLAG_PACKED_OFFSET) != 0;
                    for (uint32_t e = 0; e < chain->numCmdBuffers; e++) {
                        if (dma->IbCount >= QCDX_MAX_IBS) {
                            QcdxReleaseMappings(dma);
                            return STATUS_INSUFFICIENT_RESOURCES;
                        }
                        const qct_ib1_cmdbuf_entry_t *ent = &chain->entries[e];
                        ULONGLONG baseVa = ((ULONGLONG)ent->gpuVaHi << 32) | ent->gpuVaLo;
                        ULONGLONG ibVa;
                        ULONG words;
                        if (containerPacked) {
                            ULONG offsetDwords = (ent->numDwordsOrPacked >> 20) & 0xFFFu;
                            words = ent->numDwordsOrPacked & 0xFFFFFu;
                            ibVa = baseVa + ((ULONGLONG)offsetDwords * 4ULL);
                        } else {
                            words = ent->numDwordsOrPacked;
                            ibVa = baseVa;
                        }
                        if (!words) {
                            continue;
                        }
                        if (words > 0xFFFFFu || (ibVa & 3ULL) ||
                            !QcdxValidUserGpuVaRangeEx(ctx->Adapter, ibVa, (ULONGLONG)words * 4ULL)) {
                            dma->Ibs[0].Address = ibVa;
                            dma->Ibs[0].Words = words;
                            QcdxReleaseMappings(dma);
                            return STATUS_INVALID_USER_BUFFER;
                        }
                        dma->Ibs[dma->IbCount].Address = ibVa;
                        dma->Ibs[dma->IbCount].Words = words;
                        dma->IbCount++;
                    }
                } else if (iblk->blockId == QCT_A8X_BLOCK_TIMESTAMP) {
                    if (iblk->blockSize < sizeof(qct_a8x_timestamp_block_t)) {
                        QcdxReleaseMappings(dma);
                        return STATUS_INVALID_PARAMETER;
                    }
                    const qct_a8x_timestamp_block_t *ts = (const qct_a8x_timestamp_block_t *)innerPtr;
                    if (ts->timestampDataSize != QCT_A8X_TIMESTAMP_DATA_SIZE) {
                        QcdxReleaseMappings(dma);
                        return STATUS_INVALID_PARAMETER;
                    }
                    ULONGLONG tsVa = ((ULONGLONG)ts->timestampGpuVaHi << 32) | ts->timestampGpuVaLo;
                    if (tsVa) {
                        if ((tsVa & 7ULL) || !QcdxValidUserGpuVaRangeEx(ctx->Adapter, tsVa, QCT_A8X_TIMESTAMP_DATA_SIZE)) {
                            QcdxReleaseMappings(dma);
                            return STATUS_INVALID_USER_BUFFER;
                        }
                        dma->HasTimestampVa = TRUE;
                        dma->TimestampGpuVa = tsVa;
                    }
                } else if (iblk->blockId == QCT_A8X_BLOCK_TLB_FLUSH) {
                    if (iblk->blockSize < QCT_A8X_TLB_FLUSH_BLOCK_SIZE) {
                        QcdxReleaseMappings(dma);
                        return STATUS_INVALID_PARAMETER;
                    }
                    dma->FlushTlb = TRUE;
                }

                inner += iblk->blockSize;
            }
        }

        offset += blk->blockSize;
    }

    if (hasVideoSubmit || isVideoNode) {
        dma->VideoRootPhysical = savedRoot;
        dma->VideoNode = ctx->Node;
        if (!hasVideoSubmit) {
            dma->VideoHeapPayload = NULL;
            dma->VideoPayloadBytes = 0u;
            dma->VideoIbVa = 0ULL;
            dma->VideoIbWords = 0u;
            dma->Operation = QcdxDmaNop;
        } else {
            dma->Operation = QcdxDmaVideoSubmit;
        }
        return STATUS_SUCCESS;
    }
    dma->Operation = dma->IbCount ? QcdxDmaVirtualIbs : QcdxDmaNop;
    return STATUS_SUCCESS;
}

static VOID QcdxSchedLogBegin(QCDX_ADAPTER *a, ULONG node, HANDLE hKmdContext);
static VOID QcdxSchedLogEnd(QCDX_ADAPTER *a, ULONG node, HANDLE hKmdContext);

VOID QcdxFinishJob(QCDX_JOB *job, BOOLEAN signal) {
    UNREFERENCED_PARAMETER(signal);
    QcdxReleaseMappings(&job->Dma);
    if (job->HwQueue) {
        ExReleaseRundownProtection(&job->HwQueue->Jobs);
        job->HwQueue = NULL;
    }
    QCDX_CONTEXT *c = job->Dma.Context;
    if (c) {
        if (job->SchedLogTracked) {
            job->SchedLogTracked = FALSE;
            QcdxSchedLogEnd(c->Adapter, job->Node, c);
        }
        InterlockedDecrement(&c->ActiveJobs);
        ExReleaseRundownProtection(&c->Jobs);
        job->Dma.Context = NULL;
    }
}

VOID QcdxRecycleJob(QCDX_ADAPTER *a, QCDX_JOB *job) {
    if (job->OnVideoQueue) {
        job->OnVideoQueue = FALSE;
        if (InterlockedDecrement(&a->VideoPendingCount) == 0 &&
            InterlockedCompareExchange(&a->PreemptPending, 0, 0) != 0) {
            KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
        }
    } else if (!IsHardwareJob(&job->Dma)) {
        InterlockedDecrement(&a->CpuBarriers);
    }
    if (job->Dynamic) ExFreePoolWithTag(job, QCDX_TAG);
    else ExInterlockedInsertTailList(&a->Free, &job->Entry, &a->QueueLock);
}

static VOID NotifySignaledNativeFencesDirql(QCDX_ADAPTER *a, BOOLEAN forceRescan) {
    if (!a || !a->NativeGpuFenceActive) return;

    ULONG nfCount = 0;
    BOOLEAN overflow = FALSE;
    for (PLIST_ENTRY e = a->NativeFences.Flink; e != &a->NativeFences; e = e->Flink) {
        QCDX_NATIVE_FENCE *f = CONTAINING_RECORD(e, QCDX_NATIVE_FENCE, Entry);
        if (!f->Active || !f->OsGlobalHandle) continue;
        ULONGLONG cur = f->CurrentCpuVa
                        ? (ULONGLONG)InterlockedCompareExchange64(f->CurrentCpuVa, 0, 0)
                        : (ULONGLONG)InterlockedCompareExchange64(&f->LastKnownCurrent, 0, 0);
        ULONGLONG mon = f->MonitoredCpuVa
                        ? (ULONGLONG)InterlockedCompareExchange64(f->MonitoredCpuVa, 0, 0)
                        : (ULONGLONG)InterlockedCompareExchange64(&f->MonitoredValue, 0, 0);
        if (mon != MAXULONGLONG && cur >= mon &&
            (ULONGLONG)InterlockedCompareExchange64(&f->LastNotifiedMonitored, 0, 0) != mon) {
            if (nfCount < RTL_NUMBER_OF(a->NativeFenceNotifyArray)) {
                InterlockedExchange64(&f->LastNotifiedMonitored, (LONG64)mon);
                a->NativeFenceNotifyArray[nfCount++] = f->OsGlobalHandle;
            } else {
                overflow = TRUE;
                break;
            }
        }
    }
    if (nfCount > 0 || forceRescan) {
        DXGKARGCB_NOTIFY_INTERRUPT_DATA nfNotif = {0};
        nfNotif.InterruptType = DXGK_INTERRUPT_NATIVE_FENCE_SIGNALED;
        nfNotif.NativeFenceSignaled.NodeOrdinal = 0;
        nfNotif.NativeFenceSignaled.EngineOrdinal = 0;
        nfNotif.NativeFenceSignaled.SignaledNativeFenceCount = nfCount;
        nfNotif.NativeFenceSignaled.pSignaledNativeFenceArray = nfCount ? a->NativeFenceNotifyArray : NULL;
        a->Dxgk.DxgkCbNotifyInterrupt(a->Dxgk.DeviceHandle, &nfNotif);
        if (nfCount > 0) {
            InterlockedExchangeAdd64(&a->NativeFenceSignaledCount, (LONG64)nfCount);
        } else {
            InterlockedIncrement64(&a->NativeFenceSignaledCount);
        }
        InterlockedExchange(&a->NativeFenceDpcPending, overflow ? 2 : 1);
        a->Dxgk.DxgkCbQueueDpc(a->Dxgk.DeviceHandle);
    }
}

static __forceinline ULONG ActiveRingCount(const QCDX_ADAPTER *a) {
    ULONG n = (a && a->Hardware.NrRings > 1u) ? a->Hardware.NrRings : 1u;
    return (n <= GPU_MAX_RINGS) ? n : GPU_MAX_RINGS;
}

static __forceinline VOID QcdxSignalFenceMonotonic64(QCDX_ADAPTER *a, volatile LONG64 *ptr, ULONGLONG val) {
    if (!ptr) return;
    LONG64 cur = InterlockedCompareExchange64(ptr, 0, 0);
    if ((ULONGLONG)cur > val) {
        if (a) InterlockedIncrement(&a->SchedFenceRegressCnt);
        return;
    }
    while ((ULONGLONG)cur < val) {
        LONG64 prev = InterlockedCompareExchange64(ptr, (LONG64)val, cur);
        if (prev == cur) break;
        cur = prev;
        if ((ULONGLONG)cur > val) {
            if (a) InterlockedIncrement(&a->SchedFenceRegressCnt);
            break;
        }
    }
}

static __forceinline ULONG SelectRingForHwQueue(const QCDX_ADAPTER *a, const QCDX_HWQUEUE *q,
                                                const QCDX_CONTEXT *c, ULONG node, BOOLEAN isHwQueue) {
    ULONG nr = ActiveRingCount(a);
    if (nr <= 1u || !isHwQueue) return 0u;
    ULONG band = c ? c->PriorityBand : 1u;
    INT inProc = c ? c->InProcessPriority : 0;
    ULONG target = QcdxSelectHardwareRingPure(nr, 1, band, inProc, node);
    /* Preserve strict FIFO + RingIrq retirement order within a single HwQueue when its
     * priority band changes (e.g. Focus <-> Normal on window drag / app focus switch). */
    LONG curGen = InterlockedCompareExchange((volatile LONG *)&a->Generation, 0, 0);
    if (q && q->LastRing < nr && q->LastRing != target && q->LastRingGen == curGen) {
        BOOLEAN hwBusy = (q->LastRingFence > 0ULL &&
                          GpuRingCompletedFence(&a->Hardware, q->LastRing) < q->LastRingFence);
        BOOLEAN irqBusy = (q->LastRingHasTicket &&
                           (LONG)(a->RingIrq[q->LastRing].Read - q->LastRingIrqTicket) < 0);
        if (hwBusy || irqBusy) {
            target = q->LastRing;
        }
    }
    return target;
}

static __forceinline BOOLEAN AnyRingIrqPending(const QCDX_ADAPTER *a) {
    ULONG nr = ActiveRingCount(a);
    for (ULONG r = 0u; r < nr; r++) {
        if (a->RingIrq[r].Read != a->RingIrq[r].Write) return TRUE;
    }
    return FALSE;
}

BOOLEAN QcdxHasReadyRingIrq(const QCDX_ADAPTER *a) {
    if (!a || !a->Hardware.Online || !a->Hardware.Memory.Cpu || a->Stopping || a->Failed) return FALSE;
    KeMemoryBarrier();
    ULONG nr = ActiveRingCount(a);
    for (ULONG r = 0u; r < nr; r++) {
        if (a->RingIrq[r].Read == a->RingIrq[r].Write) continue;
        ULONG headSlot = a->RingIrq[r].Read % RTL_NUMBER_OF(a->RingIrq[r].Records);
        if (GpuRingCompletedFence(&a->Hardware, r) >= a->RingIrq[r].Records[headSlot].HardwareFence) {
            return TRUE;
        }
    }
    return FALSE;
}

/*
 * High-resolution 300 us safety net for DirectSubmit when Adreno 830's edge-pulse
 * GSI 332 completion IRQ is missed or coalesced (prevents 8.2 / 24.2 / 98.4 ms stalls
 * waiting for DpuTimerPoll TE DPC while staying 0 Hz when idle).
 */
VOID QcdxArmFenceWatchdog(QCDX_ADAPTER *a) {
    if (!a || !a->FenceWatchdogTimer || a->Stopping || a->Failed) return;
    if (InterlockedCompareExchange(&a->FenceWatchdogArmed, 1, 0) == 0) {
        EXT_SET_PARAMETERS params;
        ExInitializeSetTimerParameters(&params);
        params.NoWakeTolerance = 0;
        ExSetTimer(a->FenceWatchdogTimer, -3000LL, 0LL, &params);
    }
}

VOID QcdxFenceWatchdogCallback(PEX_TIMER timer, PVOID context) {
    QCDX_ADAPTER *a = (QCDX_ADAPTER *)context;
    if (!a || a->Stopping || a->Failed || !a->Hardware.Online || !a->Hardware.Memory.Cpu) {
        if (a) InterlockedExchange(&a->FenceWatchdogArmed, 0);
        return;
    }
    if (QcdxHasReadyRingIrq(a)) {
        InterlockedIncrement(&a->FenceWatchdogHits);
        if (a->Dxgk.DxgkCbSynchronizeExecution && a->Dxgk.DeviceHandle) {
            BOOLEAN result = FALSE;
            (VOID)a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, QcdxInterruptComplete, a, 0, &result);
        }
    }
    KeMemoryBarrier();
    if (!a->Stopping && !a->Failed && AnyRingIrqPending(a)) {
        EXT_SET_PARAMETERS params;
        ExInitializeSetTimerParameters(&params);
        params.NoWakeTolerance = 0;
        ExSetTimer(timer, -3000LL, 0LL, &params);
    } else {
        InterlockedExchange(&a->FenceWatchdogArmed, 0);
        KeMemoryBarrier();
        if (!a->Stopping && !a->Failed && AnyRingIrqPending(a)) {
            QcdxArmFenceWatchdog(a);
        }
    }
}

BOOLEAN QcdxInterruptComplete(PVOID context) {
    QCDX_ADAPTER *a = context;
    if (!a->Hardware.Online || !a->Hardware.Memory.Cpu || a->Stopping || a->Failed) return TRUE;
    KeMemoryBarrier();
    ULONG nr = ActiveRingCount(a);
    ULONG hwQueueNodeMask = 0u;
    BOOLEAN anyRetired = FALSE;
    for (ULONG r = 0u; r < nr; r++) {
        ULONGLONG completed = GpuRingCompletedFence(&a->Hardware, r);
        while (a->RingIrq[r].Read != a->RingIrq[r].Write) {
            KeMemoryBarrier();
            ULONG slot = a->RingIrq[r].Read % RTL_NUMBER_OF(a->RingIrq[r].Records);
            if (a->RingIrq[r].Records[slot].HardwareFence > completed) break;

            if (a->RingIrq[r].Records[slot].ExtraFenceCpuVa) {
                QcdxSignalFenceMonotonic64(a, a->RingIrq[r].Records[slot].ExtraFenceCpuVa,
                                           a->RingIrq[r].Records[slot].ExtraFenceValue);
                a->RingIrq[r].Records[slot].ExtraFenceCpuVa = NULL;
            }

            if (a->RingIrq[r].Records[slot].FenceCpuVa) {
                QcdxSignalFenceMonotonic64(a, a->RingIrq[r].Records[slot].FenceCpuVa,
                                           a->RingIrq[r].Records[slot].FenceValue);
                a->RingIrq[r].Records[slot].FenceCpuVa = NULL;
            }

            ULONG node = a->RingIrq[r].Records[slot].Node;
            if (node < QCDX_MAX_NODES) {
                InterlockedIncrement64(&a->NodeCompleteCount[node]);
            }

            if (a->RingIrq[r].Records[slot].IsHwQueue) {
                if (node < QCDX_MAX_NODES) {
                    hwQueueNodeMask |= (1u << node);
                }
            } else if (a->RingIrq[r].Records[slot].Fence) {
                KeMemoryBarrier();
                DXGKARGCB_NOTIFY_INTERRUPT_DATA notification = {0};
                notification.InterruptType = DXGK_INTERRUPT_DMA_COMPLETED;
                notification.Flags.EvaluateLegacyMonitoredFences = 1;
                notification.DmaCompleted.SubmissionFenceId = a->RingIrq[r].Records[slot].Fence;
                notification.DmaCompleted.NodeOrdinal = node;

                QcdxPublishFence(&a->Completed[node], a->RingIrq[r].Records[slot].Fence);
                a->Dxgk.DxgkCbNotifyInterrupt(a->Dxgk.DeviceHandle, &notification);
            }

            InterlockedIncrement((volatile LONG *)&a->RingIrq[r].Read);
            anyRetired = TRUE;
        }
    }
    if (hwQueueNodeMask) {
        KeMemoryBarrier();
        for (ULONG n = 0u; n < QCDX_MAX_NODES; n++) {
            if (!(hwQueueNodeMask & (1u << n))) continue;
            DXGKARGCB_NOTIFY_INTERRUPT_DATA notification = {0};
            notification.InterruptType = DXGK_INTERRUPT_MONITORED_FENCE_SIGNALED;
            notification.MonitoredFenceSignaled.NodeOrdinal = n;
            notification.MonitoredFenceSignaled.EngineOrdinal = 0;
            a->Dxgk.DxgkCbNotifyInterrupt(a->Dxgk.DeviceHandle, &notification);
        }
    }
    if (anyRetired) {
        InterlockedExchange(&a->SchedulerDpcPending, 1);
        a->Dxgk.DxgkCbQueueDpc(a->Dxgk.DeviceHandle);
    }
    if (a->NativeGpuFenceActive && !IsListEmpty(&a->NativeFences)) {
        NotifySignaledNativeFencesDirql(a, FALSE);
    }
    return TRUE;
}

static BOOLEAN PollAtInterrupt(PVOID context) {
    QCDX_ADAPTER *a = context;
    QcdxInterruptComplete(a);
    return TRUE;
}

static VOID PollCompletion(QCDX_ADAPTER *a) {
    if (a->Stopping || a->Failed || !a->Hardware.Memory.Cpu) return;
    ULONG nr = ActiveRingCount(a);
    BOOLEAN ready = FALSE;
    KeMemoryBarrier();
    for (ULONG r = 0u; r < nr; r++) {
        if (a->RingIrq[r].Read == a->RingIrq[r].Write) continue;
        ULONG headSlot = a->RingIrq[r].Read % RTL_NUMBER_OF(a->RingIrq[r].Records);
        if (GpuRingCompletedFence(&a->Hardware, r) >= a->RingIrq[r].Records[headSlot].HardwareFence) {
            ready = TRUE;
            break;
        }
    }
    if (!ready) return;
    BOOLEAN result = FALSE;
    NTSTATUS status = a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, PollAtInterrupt, a, 0, &result);
    if (!NT_SUCCESS(status)) InterlockedExchange(&a->Failed, status);
}

typedef struct {
    QCDX_ADAPTER *Adapter;
    PULONG Boundaries;
} QCDX_FENCE_SNAPSHOT;

static BOOLEAN FreezeAtInterrupt(PVOID context) {
    QCDX_FENCE_SNAPSHOT *snapshot = context;
    QCDX_ADAPTER *a = snapshot->Adapter;
    InterlockedExchange(&a->Stopping, 1);
    ULONG nodes = QcdxActiveNodes(a);
    for (ULONG node = 0; node < nodes; node++) {
        snapshot->Boundaries[node] = A830FenceLatest(a->LastSubmitted[node], a->Completed[node]);
        a->LastSubmitted[node] = snapshot->Boundaries[node];
    }
    return TRUE;
}

VOID QcdxFreezeFences(QCDX_ADAPTER *a, ULONG boundaries[QCDX_MAX_NODES]) {
    QCDX_FENCE_SNAPSHOT snapshot = {a, boundaries};
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    BOOLEAN result = FALSE;
    NTSTATUS status = a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, FreezeAtInterrupt, &snapshot, 0, &result);
    if (!NT_SUCCESS(status)) FreezeAtInterrupt(&snapshot);
    KeReleaseSpinLock(&a->QueueLock, old);
}

typedef struct {
    QCDX_ADAPTER *Adapter;
    const DXGKARGCB_NOTIFY_INTERRUPT_DATA *Data;
} QCDX_NOTIFY_CTX;

static BOOLEAN NotifyInterruptDataCallback(PVOID context) {
    QCDX_NOTIFY_CTX *ctx = (QCDX_NOTIFY_CTX *)context;
    QCDX_ADAPTER *a = ctx->Adapter;
    a->Dxgk.DxgkCbNotifyInterrupt(a->Dxgk.DeviceHandle, (DXGKARGCB_NOTIFY_INTERRUPT_DATA *)ctx->Data);
    InterlockedExchange(&a->SchedulerDpcPending, 1);
    return a->Dxgk.DxgkCbQueueDpc(a->Dxgk.DeviceHandle);
}

static VOID SignalDxgkData(QCDX_ADAPTER *a, const DXGKARGCB_NOTIFY_INTERRUPT_DATA *data) {
    QCDX_NOTIFY_CTX ctx;
    ctx.Adapter = a;
    ctx.Data = data;
    BOOLEAN result = FALSE;
    NTSTATUS status = a->Dxgk.DxgkCbSynchronizeExecution(
        a->Dxgk.DeviceHandle, NotifyInterruptDataCallback, &ctx, 0, &result);
    if (!NT_SUCCESS(status)) InterlockedExchange(&a->Failed, status);
}

static ULONGLONG QcdxSchedLogTimestamp(QCDX_ADAPTER *a) {
    ULONGLONG ts = 0ULL;
    if (a && a->Hardware.Online && a->Hardware.Registers && !a->Hardware.Fault &&
        NT_SUCCESS(GpuTimestamp(&a->Hardware, &ts))) {
        return ts;
    }
    /* Never inject raw QPC epoch (billions of ticks ahead of CP_ALWAYS_ON_COUNTER)
     * into LastGpuTs during TDR/reset; returning 0 causes EmitLocked to advance +1 safely. */
    return 0ULL;
}

static VOID QcdxSchedLogEmitLocked(QCDX_ADAPTER *a, ULONG node, ULONGLONG ts, HANDLE hKmdContext,
                                   DXGK_SCHEDULING_LOG_CONTEXT_STATE newState,
                                   PBOOLEAN outNeedInterrupt) {
    if (!a || node >= QCDX_MAX_NODES || !hKmdContext) return;
    DXGK_SCHEDULING_LOG_BUFFER *buf = a->SchedLog[node].Buffer;
    ULONG cap = a->SchedLog[node].NumberOfEntries;
    if (!buf || !cap) return;

    if (ts == 0ULL) {
        ts = a->SchedLog[node].LastGpuTs + 1ULL;
    } else if (a->SchedLog[node].LastGpuTs > ts + 19200000ULL) {
        /* GPU CP_ALWAYS_ON_COUNTER restarted after hardware reset/D3: re-sync epoch */
        a->SchedLog[node].LastGpuTs = ts;
    } else if (ts <= a->SchedLog[node].LastGpuTs) {
        ts = a->SchedLog[node].LastGpuTs + 1ULL;
    }
    a->SchedLog[node].LastGpuTs = ts;

    ULONG idx = a->SchedLog[node].NextIndex;
    if (idx >= cap) idx = 0u;
    DXGK_SCHEDULING_LOG_ENTRY *e = &buf->Entries[idx];
    e->GpuTimeStamp = ts;
    e->OperationType = DXGK_SCHEDULING_LOG_OPERATION_CONTEXT_STATE_CHANGE;
    e->ReservedOperationTypeBits = 0u;
    e->ContextStateChange.hKmdContext = hKmdContext;
    e->ContextStateChange.newContextState = newState;

    if (idx == a->SchedLog[node].InterruptEntry && outNeedInterrupt) {
        *outNeedInterrupt = TRUE;
    }
    idx++;
    if (idx >= cap) {
        idx = 0u;
        a->SchedLog[node].WraparoundCount++;
    }
    a->SchedLog[node].NextIndex = idx;

    KeMemoryBarrier();
    ULARGE_INTEGER hdr;
    hdr.LowPart = a->SchedLog[node].NextIndex;
    hdr.HighPart = a->SchedLog[node].WraparoundCount;
    InterlockedExchange64((volatile LONG64 *)&buf->Header.AtomicWraparoundAndEntryIndex.QuadPart,
                          (LONG64)hdr.QuadPart);
}

static VOID QcdxSchedLogRaiseInterrupt(QCDX_ADAPTER *a, ULONG node) {
    if (!a || node >= QCDX_MAX_NODES || a->Stopping || a->Failed) return;
    DXGKARGCB_NOTIFY_INTERRUPT_DATA notify;
    RtlZeroMemory(&notify, sizeof(notify));
    notify.InterruptType = DXGK_INTERRUPT_SCHEDULING_LOG_INTERRUPT;
    notify.SchedulingLogInterrupt.NodeOrdinal = node;
    notify.SchedulingLogInterrupt.EngineOrdinal = 0;
    SignalDxgkData(a, &notify);
}

static VOID QcdxSchedLogBegin(QCDX_ADAPTER *a, ULONG node, HANDLE hKmdContext) {
    if (!a || node >= QCDX_MAX_NODES || !hKmdContext) return;
    ULONGLONG ts = QcdxSchedLogTimestamp(a);
    BOOLEAN needIrq = FALSE;
    KIRQL old;
    KeAcquireSpinLock(&a->SchedLogLock, &old);
    a->SchedLog[node].ActiveCount++;
    if (a->SchedLog[node].RunningContext != hKmdContext) {
        if (a->SchedLog[node].RunningContext != NULL) {
            a->SchedLog[node].PrevRunningContext = a->SchedLog[node].RunningContext;
            QcdxSchedLogEmitLocked(a, node, ts, a->SchedLog[node].RunningContext,
                                   DXGK_SCHEDULING_LOG_CONTEXT_STATE_READY, &needIrq);
        }
        a->SchedLog[node].RunningContext = hKmdContext;
        QcdxSchedLogEmitLocked(a, node, ts, hKmdContext,
                               DXGK_SCHEDULING_LOG_CONTEXT_STATE_RUNNING, &needIrq);
    }
    KeReleaseSpinLock(&a->SchedLogLock, old);
    if (needIrq) QcdxSchedLogRaiseInterrupt(a, node);
}

static VOID QcdxSchedLogEnd(QCDX_ADAPTER *a, ULONG node, HANDLE hKmdContext) {
    if (!a || node >= QCDX_MAX_NODES || !hKmdContext) return;
    ULONGLONG ts = QcdxSchedLogTimestamp(a);
    BOOLEAN needIrq = FALSE;
    KIRQL old;
    KeAcquireSpinLock(&a->SchedLogLock, &old);
    if (a->SchedLog[node].ActiveCount > 0u) {
        a->SchedLog[node].ActiveCount--;
    }
    if (a->SchedLog[node].ActiveCount == 0u) {
        if (a->SchedLog[node].RunningContext != NULL) {
            QcdxSchedLogEmitLocked(a, node, ts, a->SchedLog[node].RunningContext,
                                   DXGK_SCHEDULING_LOG_CONTEXT_STATE_IDLE, &needIrq);
        }
        a->SchedLog[node].RunningContext = NULL;
        a->SchedLog[node].PrevRunningContext = NULL;
    } else if (a->SchedLog[node].RunningContext == hKmdContext &&
               a->SchedLog[node].PrevRunningContext != NULL &&
               a->SchedLog[node].PrevRunningContext != hKmdContext) {
        HANDLE prev = a->SchedLog[node].PrevRunningContext;
        a->SchedLog[node].PrevRunningContext = NULL;
        QcdxSchedLogEmitLocked(a, node, ts, hKmdContext,
                               DXGK_SCHEDULING_LOG_CONTEXT_STATE_IDLE, &needIrq);
        a->SchedLog[node].RunningContext = prev;
        QcdxSchedLogEmitLocked(a, node, ts, prev,
                               DXGK_SCHEDULING_LOG_CONTEXT_STATE_RUNNING, &needIrq);
    } else if (a->SchedLog[node].PrevRunningContext == hKmdContext) {
        a->SchedLog[node].PrevRunningContext = NULL;
    }
    KeReleaseSpinLock(&a->SchedLogLock, old);
    if (needIrq) QcdxSchedLogRaiseInterrupt(a, node);
}

VOID QcdxSchedLogContextDestroyed(QCDX_ADAPTER *a, ULONG node, HANDLE hKmdContext) {
    if (!a || node >= QCDX_MAX_NODES || !hKmdContext) return;
    ULONGLONG ts = QcdxSchedLogTimestamp(a);
    BOOLEAN needIrq = FALSE;
    KIRQL old;
    KeAcquireSpinLock(&a->SchedLogLock, &old);
    if (a->SchedLog[node].PrevRunningContext == hKmdContext) {
        a->SchedLog[node].PrevRunningContext = NULL;
    }
    if (a->SchedLog[node].RunningContext == hKmdContext) {
        QcdxSchedLogEmitLocked(a, node, ts, hKmdContext,
                               DXGK_SCHEDULING_LOG_CONTEXT_STATE_IDLE, &needIrq);
        a->SchedLog[node].RunningContext = NULL;
        if (a->SchedLog[node].ActiveCount > 0u && a->SchedLog[node].PrevRunningContext != NULL) {
            HANDLE prev = a->SchedLog[node].PrevRunningContext;
            a->SchedLog[node].PrevRunningContext = NULL;
            a->SchedLog[node].RunningContext = prev;
            QcdxSchedLogEmitLocked(a, node, ts, prev,
                                   DXGK_SCHEDULING_LOG_CONTEXT_STATE_RUNNING, &needIrq);
        }
    }
    KeReleaseSpinLock(&a->SchedLogLock, old);
    if (needIrq) QcdxSchedLogRaiseInterrupt(a, node);
}

VOID QcdxSchedLogResetAll(QCDX_ADAPTER *a) {
    if (!a) return;
    KIRQL old;
    KeAcquireSpinLock(&a->SchedLogLock, &old);
    RtlZeroMemory(a->SchedLog, sizeof(a->SchedLog));
    KeReleaseSpinLock(&a->SchedLogLock, old);
}

VOID QcdxSchedLogOnReset(QCDX_ADAPTER *a) {
    if (!a) return;
    ULONGLONG ts = QcdxSchedLogTimestamp(a);
    ULONG irqMask = 0u;
    KIRQL old;
    KeAcquireSpinLock(&a->SchedLogLock, &old);
    for (ULONG n = 0u; n < QCDX_MAX_NODES; n++) {
        if (a->SchedLog[n].RunningContext != NULL && a->SchedLog[n].Buffer && a->SchedLog[n].NumberOfEntries) {
            BOOLEAN needIrq = FALSE;
            QcdxSchedLogEmitLocked(a, n, ts, a->SchedLog[n].RunningContext,
                                   DXGK_SCHEDULING_LOG_CONTEXT_STATE_IDLE, &needIrq);
            if (needIrq) irqMask |= (1u << n);
        }
        a->SchedLog[n].ActiveCount = 0u;
        a->SchedLog[n].RunningContext = NULL;
        a->SchedLog[n].PrevRunningContext = NULL;
        a->SchedLog[n].LastGpuTs = ts;
    }
    KeReleaseSpinLock(&a->SchedLogLock, old);
    for (ULONG n = 0u; n < QCDX_MAX_NODES; n++) {
        if (irqMask & (1u << n)) QcdxSchedLogRaiseInterrupt(a, n);
    }
}

static BOOLEAN NotifyInterruptCallback(PVOID context) {
    QCDX_ADAPTER *a = context;
    a->Dxgk.DxgkCbNotifyInterrupt(a->Dxgk.DeviceHandle, &a->Notify);
    InterlockedExchange(&a->SchedulerDpcPending, 1);
    return a->Dxgk.DxgkCbQueueDpc(a->Dxgk.DeviceHandle);
}

static VOID SignalDxgk(QCDX_ADAPTER *a) {
    BOOLEAN result = FALSE;
    NTSTATUS status = a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, NotifyInterruptCallback, a, 0, &result);
    if (!NT_SUCCESS(status)) InterlockedExchange(&a->Failed, status);
}

static BOOLEAN TakePreemption(QCDX_ADAPTER *a, PULONG node, PULONG fence) {
    if (!InterlockedCompareExchange(&a->PreemptPending, 0, 0)) return FALSE;
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    BOOLEAN ready = FALSE;
    ULONG nodes = QcdxActiveNodes(a);
    LONG pendingMask = InterlockedCompareExchange(&a->PreemptPending, 0, 0);
    BOOLEAN gpuIdle = IsListEmpty(&a->Pending) && IsListEmpty(&a->Inflight);
    BOOLEAN videoIdle = IsListEmpty(&a->VideoPending) &&
                        (InterlockedCompareExchange(&a->VideoPendingCount, 0, 0) == 0);
    for (ULONG n = 0u; n < nodes; n++) {
        if (!(pendingMask & (1L << n))) continue;
        BOOLEAN isVideoNode = (n == QCT_VED_NODE_DECODE || n == QCT_VED_NODE_ENCODE);
        if (isVideoNode ? (videoIdle && gpuIdle) : gpuIdle) {
            *node = n;
            *fence = a->Preemption[n];
            InterlockedAnd(&a->PreemptPending, ~(1L << n));
            ready = TRUE;
            break;
        }
    }
    KeReleaseSpinLock(&a->QueueLock, old);
    return ready;
}

VOID QcdxRetire(QCDX_ADAPTER *a) {
    if (a->Failed && !a->Stopping) return;
    ULONGLONG completed[GPU_MAX_RINGS] = {0};
    ULONG nr = ActiveRingCount(a);
    for (ULONG r = 0u; r < nr; r++) {
        completed[r] = GpuRingCompletedFence(&a->Hardware, r);
    }
    LIST_ENTRY retired;
    InitializeListHead(&retired);

    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    PLIST_ENTRY cur = a->Inflight.Flink;
    while (cur != &a->Inflight) {
        PLIST_ENTRY next = cur->Flink;
        QCDX_JOB *job = CONTAINING_RECORD(cur, QCDX_JOB, Entry);
        ULONG r = (job->RingId < nr) ? job->RingId : 0u;
        BOOLEAN irqPending = job->HasIrqTicket && ((LONG)(a->RingIrq[r].Read - job->IrqTicket) < 0);
        BOOLEAN fencePending = job->Fence && A830FenceAfter(job->Fence, a->Completed[job->Node]);
        if (a->Stopping || a->Failed ||
            (job->HardwareFence <= completed[r] && !irqPending && !fencePending)) {
            RemoveEntryList(cur);
            InsertTailList(&retired, &job->Entry);
        }
        cur = next;
    }
    KeReleaseSpinLock(&a->QueueLock, old);

    while (!IsListEmpty(&retired)) {
        PLIST_ENTRY entry = RemoveHeadList(&retired);
        QCDX_JOB *job = CONTAINING_RECORD(entry, QCDX_JOB, Entry);
        QcdxFinishJob(job, TRUE);
        QcdxRecycleJob(a, job);
    }
}

BOOLEAN QcdxRetireFastDpc(QCDX_ADAPTER *a) {
    if (a->Stopping || a->Failed || a->PreemptPending ||
        InterlockedCompareExchange(&a->SuspendPendingCount, 0, 0) != 0) {
        return TRUE;
    }
    ULONGLONG completed[GPU_MAX_RINGS] = {0};
    ULONG nr = ActiveRingCount(a);
    for (ULONG r = 0u; r < nr; r++) {
        completed[r] = GpuRingCompletedFence(&a->Hardware, r);
    }
    LIST_ENTRY retired;
    InitializeListHead(&retired);
    BOOLEAN needWake = FALSE;

    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    PLIST_ENTRY cur = a->Inflight.Flink;
    while (cur != &a->Inflight) {
        PLIST_ENTRY next = cur->Flink;
        QCDX_JOB *job = CONTAINING_RECORD(cur, QCDX_JOB, Entry);
        ULONG r = (job->RingId < nr) ? job->RingId : 0u;
        BOOLEAN irqPending = job->HasIrqTicket && ((LONG)(a->RingIrq[r].Read - job->IrqTicket) < 0);
        BOOLEAN fencePending = job->Fence && A830FenceAfter(job->Fence, a->Completed[job->Node]);
        if (job->HardwareFence <= completed[r] && !irqPending && !fencePending) {
            if (job->Dynamic || job->Dma.VideoHeapPayload ||
                job->Dma.SourceMdl || job->Dma.DestinationMdl) {
                needWake = TRUE;
            } else {
                RemoveEntryList(cur);
                InsertTailList(&retired, &job->Entry);
            }
        }
        cur = next;
    }
    if (!needWake && !IsListEmpty(&a->Pending)) {
        needWake = TRUE;
    }
    KeReleaseSpinLock(&a->QueueLock, old);

    while (!IsListEmpty(&retired)) {
        PLIST_ENTRY entry = RemoveHeadList(&retired);
        QCDX_JOB *job = CONTAINING_RECORD(entry, QCDX_JOB, Entry);
        QcdxFinishJob(job, TRUE);
        QcdxRecycleJob(a, job);
    }
    return needWake;
}

QCDX_JOB *QcdxTakePending(QCDX_ADAPTER *a) {
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    PLIST_ENTRY entry = (!a->Stopping && !a->Failed && !IsListEmpty(&a->Pending))
                        ? RemoveHeadList(&a->Pending) : NULL;
    InterlockedExchange(&a->WorkerBusy, entry ? 1 : 0);
    KeReleaseSpinLock(&a->QueueLock, old);
    return entry ? CONTAINING_RECORD(entry, QCDX_JOB, Entry) : NULL;
}

static NTSTATUS IssueHardwareJob(QCDX_ADAPTER *a, QCDX_JOB *job) {
    ULONG ring = SelectRingForHwQueue(a, job->HwQueue, job->Dma.Context, job->Node, job->IsHwQueue);
    if (a->RingIrq[ring].Write - a->RingIrq[ring].Read >= RTL_NUMBER_OF(a->RingIrq[ring].Records)) {
        return STATUS_DEVICE_BUSY;
    }
    /*
     * Note: FlushTlb (GpuFlushMappings) must run at PASSIVE_LEVEL before QueueLock
     * is acquired in QcdxWorker; GpuSubmitRootBatchRing runs safely at DISPATCH_LEVEL.
     */
    ULONGLONG hwFence = 0ULL;
    NTSTATUS status = GpuSubmitRootBatchRing(&a->Hardware, ring, job->Dma.Ibs, job->Dma.IbCount,
                                             job->Dma.RootPhysical, (ULONGLONG)job->Dma.Context, &hwFence);
    if (!NT_SUCCESS(status)) return status;
    job->RingId = ring;
    job->HardwareFence = hwFence;
    if (job->IsHwQueue && job->Dma.Context) {
        job->SchedLogTracked = TRUE;
        QcdxSchedLogBegin(a, job->Node, job->Dma.Context);
    }

    ULONG slot = a->RingIrq[ring].Write % RTL_NUMBER_OF(a->RingIrq[ring].Records);
    a->RingIrq[ring].Records[slot].HardwareFence = job->HardwareFence;
    a->RingIrq[ring].Records[slot].Fence = job->Fence;
    a->RingIrq[ring].Records[slot].Node = job->Node;
    a->RingIrq[ring].Records[slot].Context = job->Dma.Context;
    a->RingIrq[ring].Records[slot].HwQueue = job->HwQueue;
    a->RingIrq[ring].Records[slot].IsHwQueue = job->IsHwQueue;
    a->RingIrq[ring].Records[slot].FenceCpuVa = job->IsHwQueue ? job->ProgressFenceCpuVa : NULL;
    a->RingIrq[ring].Records[slot].FenceValue = job->IsHwQueue ? job->ProgressFenceId : 0;
    a->RingIrq[ring].Records[slot].ExtraFenceCpuVa = NULL;
    a->RingIrq[ring].Records[slot].ExtraFenceValue = 0;
    KeMemoryBarrier();
    a->RingIrq[ring].Write++;
    job->IrqTicket = a->RingIrq[ring].Write;
    job->HasIrqTicket = TRUE;
    if (job->HwQueue) {
        job->HwQueue->LastRing = ring;
        job->HwQueue->LastRingFence = job->HardwareFence;
        job->HwQueue->LastRingIrqTicket = job->IrqTicket;
        job->HwQueue->LastRingGen = InterlockedCompareExchange(&a->Generation, 0, 0);
        job->HwQueue->LastRingHasTicket = TRUE;
    }

    KeMemoryBarrier();
    if (!a->Hardware.Memory.Cpu || a->RingIrq[ring].Read == a->RingIrq[ring].Write) return STATUS_SUCCESS;
    ULONG headSlot = a->RingIrq[ring].Read % RTL_NUMBER_OF(a->RingIrq[ring].Records);
    if (GpuRingCompletedFence(&a->Hardware, ring) >= a->RingIrq[ring].Records[headSlot].HardwareFence) {
        BOOLEAN result = FALSE;
        a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, QcdxInterruptComplete, a, 0, &result);
    }
    if (AnyRingIrqPending(a)) {
        QcdxArmFenceWatchdog(a);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS IssueDeferredFenceOrNop(QCDX_ADAPTER *a, QCDX_JOB *job) {
    if (job->Dma.Operation == QcdxDmaSignalFence &&
        (!job->Dma.Destination || ((ULONG_PTR)job->Dma.Destination & 7))) {
        return STATUS_INVALID_PARAMETER;
    }
    ULONG ring = SelectRingForHwQueue(a, job->HwQueue, job->Dma.Context, job->Node, job->IsHwQueue);
    if (a->RingIrq[ring].Write - a->RingIrq[ring].Read >= RTL_NUMBER_OF(a->RingIrq[ring].Records)) {
        return STATUS_DEVICE_BUSY;
    }
    job->RingId = ring;
    job->HardwareFence = GpuRingSubmittedFence(&a->Hardware, ring);

    ULONG slot = a->RingIrq[ring].Write % RTL_NUMBER_OF(a->RingIrq[ring].Records);
    a->RingIrq[ring].Records[slot].HardwareFence = job->HardwareFence;
    a->RingIrq[ring].Records[slot].Fence = job->Fence;
    a->RingIrq[ring].Records[slot].Node = job->Node;
    a->RingIrq[ring].Records[slot].Context = job->Dma.Context;
    a->RingIrq[ring].Records[slot].HwQueue = job->HwQueue;
    a->RingIrq[ring].Records[slot].IsHwQueue = job->IsHwQueue;
    if (job->IsHwQueue) {
        a->RingIrq[ring].Records[slot].FenceCpuVa = job->ProgressFenceCpuVa;
        a->RingIrq[ring].Records[slot].FenceValue = job->ProgressFenceId;
        a->RingIrq[ring].Records[slot].ExtraFenceCpuVa = (job->Dma.Operation == QcdxDmaSignalFence)
                                                         ? (volatile LONG64 *)job->Dma.Destination : NULL;
        a->RingIrq[ring].Records[slot].ExtraFenceValue = job->Dma.MonitoredFenceValue;
    } else {
        a->RingIrq[ring].Records[slot].FenceCpuVa = (job->Dma.Operation == QcdxDmaSignalFence)
                                                    ? (volatile LONG64 *)job->Dma.Destination : NULL;
        a->RingIrq[ring].Records[slot].FenceValue = job->Dma.MonitoredFenceValue;
        a->RingIrq[ring].Records[slot].ExtraFenceCpuVa = NULL;
        a->RingIrq[ring].Records[slot].ExtraFenceValue = 0;
    }
    KeMemoryBarrier();
    a->RingIrq[ring].Write++;
    job->IrqTicket = a->RingIrq[ring].Write;
    job->HasIrqTicket = TRUE;
    if (job->HwQueue) {
        job->HwQueue->LastRing = ring;
        job->HwQueue->LastRingFence = job->HardwareFence;
        job->HwQueue->LastRingIrqTicket = job->IrqTicket;
        job->HwQueue->LastRingGen = InterlockedCompareExchange(&a->Generation, 0, 0);
        job->HwQueue->LastRingHasTicket = TRUE;
    }

    KeMemoryBarrier();
    if (!a->Hardware.Memory.Cpu || a->RingIrq[ring].Read == a->RingIrq[ring].Write) return STATUS_SUCCESS;
    ULONG headSlot = a->RingIrq[ring].Read % RTL_NUMBER_OF(a->RingIrq[ring].Records);
    if (GpuRingCompletedFence(&a->Hardware, ring) >= a->RingIrq[ring].Records[headSlot].HardwareFence) {
        BOOLEAN result = FALSE;
        a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, QcdxInterruptComplete, a, 0, &result);
    }
    if (AnyRingIrqPending(a)) {
        QcdxArmFenceWatchdog(a);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS ExecuteCpuJob(QCDX_ADAPTER *a, QCDX_DMA *dma) {
    if (dma->Operation == QcdxDmaNop) return STATUS_SUCCESS;
    if (dma->Operation == QcdxDmaPresent) {
        return QcdxExecutePresent(a, dma);
    }
    if (dma->Operation == QcdxDmaSignalFence) {
        if (!dma->Destination || ((ULONG_PTR)dma->Destination & 7)) return STATUS_INVALID_PARAMETER;
        QcdxSignalFenceMonotonic64(a, (volatile LONG64 *)dma->Destination, dma->MonitoredFenceValue);
        return STATUS_SUCCESS;
    }
    if (dma->Operation == QcdxDmaFill) {
        RtlFillMemoryUlong(dma->Destination, dma->Bytes, dma->Value);
        KeMemoryBarrier();
        return STATUS_SUCCESS;
    }
    if (dma->Operation == QcdxDmaTransfer) {
        RtlMoveMemory(dma->Destination, dma->Source, dma->Bytes);
        KeMemoryBarrier();
        return STATUS_SUCCESS;
    }
    if (dma->Operation == QcdxDmaChunkedFill) {
        return QcdxExecuteChunkedFill(a, dma);
    }
    if (dma->Operation == QcdxDmaChunkedTransfer) {
        return QcdxExecuteChunkedTransfer(a, dma);
    }
    if (dma->Operation == QcdxDmaFlushTlb) {
        if (InterlockedCompareExchange(&a->GmuSlumbered, 0, 0) != 0 || !a->Hardware.Online) {
            InterlockedExchange(&a->PendingTlbFlush, 1);
            return STATUS_SUCCESS;
        }
        return GpuFlushMappings(&a->Hardware, 0);
    }
    if (dma->Operation == QcdxDmaVideoSubmit) {
        return QcdxIrisSubmitVideo(a, dma);
    }
    return STATUS_INVALID_PARAMETER;
}

VOID QcdxWaitGpuIdleForUnmap(QCDX_ADAPTER *a) {
    if (!a || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    InterlockedIncrement(&a->SchedUnmapDrainCnt);
    ULONGLONG deadline = KeQueryInterruptTime() + 2500000ULL; /* 250 ms safety cap */
    while (KeQueryInterruptTime() < deadline) {
        if (a->Stopping || a->Failed || !a->Hardware.Online) break;
        BOOLEAN busy = FALSE;
        KIRQL old;
        KeAcquireSpinLock(&a->QueueLock, &old);
        for (PLIST_ENTRY e = a->Pending.Flink; e != &a->Pending; e = e->Flink) {
            QCDX_JOB *j = CONTAINING_RECORD(e, QCDX_JOB, Entry);
            if (IsHardwareJob(&j->Dma)) {
                busy = TRUE;
                break;
            }
        }
        if (!busy && !IsListEmpty(&a->Inflight)) busy = TRUE;
        KeReleaseSpinLock(&a->QueueLock, old);

        if (!busy && a->Hardware.Memory.Cpu) {
            KeMemoryBarrier();
            if (!GpuAllRingsIdle(&a->Hardware)) {
                busy = TRUE;
            }
        }
        if (!busy) break;

        KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
        if (a->Hardware.Memory.Cpu && GpuAllRingsIdle(&a->Hardware)) {
            KeStallExecutionProcessor(25);
        } else {
            LARGE_INTEGER delay;
            delay.QuadPart = -2000; /* 200 us or wake immediately on GPU IRQ */
            KeWaitForSingleObject(&a->Hardware.Event, Executive, KernelMode, FALSE, &delay);
        }
    }
    /* DestroyProcess calls GpuRestoreDefaultRoot explicitly; do not force a TTBR0 thrash on live unmaps. */
}

static NTSTATUS QcdxEnsureGmuAwake(QCDX_ADAPTER *a) {
    if (!a) return STATUS_INVALID_PARAMETER;
    if (InterlockedCompareExchange(&a->GmuSlumbered, 0, 0) == 0) {
        return a->Hardware.Online ? STATUS_SUCCESS : STATUS_DEVICE_NOT_READY;
    }
    PLATFORM_LOCK_GUARD gpuBootGuard = {0};
    (VOID)PlatformGpuMpssBootLockAcquire(&gpuBootGuard);
    NTSTATUS status = STATUS_UNSUCCESSFUL;
    for (ULONG attempt = 0; attempt < 3u; attempt++) {
        a->Hardware.ResetRetryAttempt = attempt;
        status = GpuStart(&a->Hardware);
        if (NT_SUCCESS(status) ||
            (status != STATUS_INSUFFICIENT_RESOURCES &&
             status != STATUS_IO_TIMEOUT &&
             status != STATUS_DEVICE_BUSY)) {
            break;
        }
        LARGE_INTEGER delay;
        delay.QuadPart = -500000LL; /* 50 ms */
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
    }
    a->Hardware.ResetRetryAttempt = 0u;
    if (NT_SUCCESS(status)) status = GpuMap(&a->Hardware, 0, &a->Memory.Segment, QCDX_SEGMENT_ADDRESS);
    if (NT_SUCCESS(status)) status = GpuMap(&a->Hardware, 0, &a->Memory.Commands, QCDX_COMMAND_ADDRESS);
    if (!NT_SUCCESS(status)) {
        InterlockedExchange(&a->GmuSlumberFaultTripped, 1);
        QcdxTraceRecord(a, 0xFCu, 0x20000004u,
                        (a->Hardware.Stage & 0xFFu) | ((a->Hardware.StartFailSubStage & 0xFFu) << 8),
                        a->Hardware.StartFailReg0, status);
        QcdxWriteServiceDwordParam(L"LastSlumberWakeFailStage",
                                   (a->Hardware.Stage & 0xFFFFu) | ((a->Hardware.StartFailSubStage & 0xFFFFu) << 16));
        QcdxWriteServiceDwordParam(L"LastSlumberWakeFailStatus", (ULONG)status);
        QcdxWriteServiceDwordParam(L"LastSlumberWakeFailReg0", a->Hardware.StartFailReg0);
        QcdxWriteServiceDwordParam(L"LastSlumberWakeFailReg1", a->Hardware.StartFailReg1);
        QcdxWriteServiceDwordParam(L"LastSlumberWakeFailReg2", a->Hardware.StartFailReg2);
        QcdxWriteServiceDwordParam(L"LastSlumberWakeFailRscc", a->Hardware.StartFailRscc);
        QcdxWriteServiceDwordParam(L"LastSlumberWakeFailDbg0", a->Hardware.StartFailDbg0);
        QcdxWriteServiceDwordParam(L"LastSlumberWakeFailDbg1", a->Hardware.StartFailDbg1);
    }
    PlatformLockRelease(&gpuBootGuard);
    if (NT_SUCCESS(status)) {
        InterlockedIncrement(&a->KernelMapGen);
        InterlockedExchange(&a->PendingTlbFlush, 1);
        InterlockedExchange(&a->GmuSlumbered, 0);
        InterlockedIncrement(&a->GmuSlumberExits);
    }
    QcdxTraceRecord(a, 0xFCu, 0x20000002u, (ULONG)a->Hardware.Online, 0u, status);
    return status;
}

static VOID QcdxTryEnterGmuSlumber(QCDX_ADAPTER *a) {
    if (!a || a->Stopping || a->Failed || !a->Hardware.Online) return;
    if (InterlockedCompareExchange(&a->Hardware.DisplayGated, 0, 0) == 0) return;
    if (InterlockedCompareExchange(&a->GmuSlumbered, 0, 0) != 0) return;
    if (InterlockedCompareExchange(&a->GmuSlumberFaultTripped, 0, 0) != 0) return;

    if (a->CachedEnableGmuSlumber < 2u) return;

    ULONGLONG now = KeQueryInterruptTime();
    if (!a->DisplayGatedSince || now < a->DisplayGatedSince || (now - a->DisplayGatedSince) < 150000000ULL) return;
    if (a->Hardware.LastSubmitTime && now >= a->Hardware.LastSubmitTime && (now - a->Hardware.LastSubmitTime) < 150000000ULL) return;

    BOOLEAN canSlumber = FALSE;
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    if (!a->Stopping && !a->Failed &&
        InterlockedCompareExchange(&a->Hardware.DisplayGated, 0, 0) != 0 &&
        IsListEmpty(&a->Pending) && IsListEmpty(&a->Inflight) &&
        !AnyRingIrqPending(a)) {
        KIRQL rOld;
        KeAcquireSpinLock(&a->Hardware.RingLock, &rOld);
        canSlumber = GpuAllRingsIdle(&a->Hardware);
        KeReleaseSpinLock(&a->Hardware.RingLock, rOld);
        if (canSlumber) {
            InterlockedExchange(&a->GmuSlumbered, 1);
        }
    }
    KeReleaseSpinLock(&a->QueueLock, old);
    if (!canSlumber) return;

    PLATFORM_LOCK_GUARD gpuBootGuard = {0};
    (VOID)PlatformGpuMpssBootLockAcquire(&gpuBootGuard);
    GpuStop(&a->Hardware);
    PlatformLockRelease(&gpuBootGuard);
    InterlockedIncrement(&a->GmuSlumberEnters);
    QcdxTraceRecord(a, 0xFCu, 0x20000003u, (ULONG)a->GmuSlumberEnters, 0u, STATUS_SUCCESS);
}

static PLARGE_INTEGER WorkerTimeout(QCDX_ADAPTER *a, PLARGE_INTEGER timeout) {
    BOOLEAN pending = FALSE;
    BOOLEAN preemptActive = FALSE;
    if (!a->Stopping && !a->Failed) {
        KIRQL old;
        KeAcquireSpinLock(&a->QueueLock, &old);
        preemptActive = (a->Hardware.NrRings > 1u &&
                         (InterlockedCompareExchange(&a->Hardware.PreemptState, 0, 0) == GPU_PREEMPT_TRIGGERED ||
                          InterlockedCompareExchange(&a->Hardware.RingSwitchPending, 0, 0) != 0));
        pending = AnyRingIrqPending(a) || !IsListEmpty(&a->Pending) ||
                  !IsListEmpty(&a->Inflight) || a->PreemptPending || a->CpuBarriers ||
                  (InterlockedCompareExchange(&a->SuspendPendingCount, 0, 0) != 0) ||
                  (a->Hardware.NrRings > 1u &&
                   (InterlockedCompareExchange(&a->Hardware.PreemptState, 0, 0) != GPU_PREEMPT_NONE ||
                    InterlockedCompareExchange(&a->Hardware.RingSwitchPending, 0, 0) != 0));
        KeReleaseSpinLock(&a->QueueLock, old);
    }
    ULONGLONG wait100ns = 0;
    if (preemptActive) wait100ns = 5000ULL; /* 500 us tight watchdog for in-flight hardware preemption */
    else if (pending) wait100ns = 20000ULL; /* 2 ms high-res fallback watchdog (avoids 8/15.6 ms tick stall) */
    if (!a->Stopping && !a->Failed &&
        InterlockedCompareExchange(&a->GmuSlumbered, 0, 0) != 0 &&
        InterlockedCompareExchange(&a->Hardware.DisplayGated, 0, 0) == 0) {
        timeout->QuadPart = 0LL;
        return timeout;
    }
    if (!a->Stopping && !a->Failed && a->Hardware.Online) {
        if (a->Hardware.PerfIndex > 1u) {
            if (!wait100ns || 200000ULL < wait100ns) wait100ns = 200000ULL; /* 20 ms DCVS step-down */
        } else if (InterlockedCompareExchange(&a->Hardware.DisplayGated, 0, 0) != 0 &&
                   a->CachedEnableGmuSlumber >= 2u &&
                   InterlockedCompareExchange(&a->GmuSlumberFaultTripped, 0, 0) == 0 &&
                   InterlockedCompareExchange(&a->GmuSlumbered, 0, 0) == 0) {
            if (!wait100ns || 5000000ULL < wait100ns) wait100ns = 5000000ULL; /* 500 ms slumber idle check */
        }
    }
    if (!wait100ns) return NULL;
    timeout->QuadPart = -(LONGLONG)wait100ns;
    return timeout;
}

VOID QcdxWorker(PVOID context) {
    QCDX_ADAPTER *a = context;
    PEX_TIMER preemptTimer = ExAllocateTimer(NULL, NULL, EX_TIMER_HIGH_RESOLUTION);
    KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY - 1);
    for (;;) {
        LARGE_INTEGER timeout;
        PLARGE_INTEGER waitTo = WorkerTimeout(a, &timeout);
        if (preemptTimer && waitTo && (waitTo->QuadPart == -5000LL || waitTo->QuadPart == -20000LL)) {
            /* True high-res wakeup (500 us preempt / 2 ms pending safety net) avoiding 8/15.6 ms
             * Windows timer tick quantization if a GPU IRQ is ever coalesced across IFPC edges. */
            ExSetTimer(preemptTimer, waitTo->QuadPart, 0LL, NULL);
            PVOID waitObjs[2] = { &a->Wake, preemptTimer };
            (VOID)KeWaitForMultipleObjects(2u, waitObjs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
            (VOID)ExCancelTimer(preemptTimer, NULL);
        } else {
            KeWaitForSingleObject(&a->Wake, Executive, KernelMode, FALSE, waitTo);
        }

        PollCompletion(a);
        QcdxRetire(a);
        if (a->Stopping) break;
        if (a->Hardware.Online && a->Hardware.NrRings > 1u && !a->Failed) {
            GpuPreemptCheckTimeout(&a->Hardware);
            if (a->Hardware.Fault && !InterlockedCompareExchange(&a->Failed, (LONG)a->Hardware.Fault, 0)) {
                InterlockedIncrement(&a->TraceFaultCount);
                QcdxTraceRecord(a, QCT_TRACE_GPU_FAULT, 0x9E000001u,
                                (a->Hardware.CurRing << 16) | (a->Hardware.NextRing & 0xFFFFu),
                                a->Hardware.PreemptLastTimeoutCntl, (NTSTATUS)a->Hardware.Fault);
            }
        }

        while (InterlockedCompareExchange(&a->SuspendPendingCount, 0, 0) > 0) {
            HANDLE suspHandle = NULL;
            ULONGLONG suspFence = 0;
            KIRQL ctxOld;
            KeAcquireSpinLock(&a->ContextLock, &ctxOld);
            for (PLIST_ENTRY ce = a->Contexts.Flink; ce != &a->Contexts; ce = ce->Flink) {
                QCDX_CONTEXT *cc = CONTAINING_RECORD(ce, QCDX_CONTEXT, Entry);
                if (InterlockedCompareExchange(&cc->SuspendPending, 0, 0) != 0 &&
                    InterlockedCompareExchange(&cc->ActiveJobs, 0, 0) == 0) {
                    InterlockedExchange(&cc->SuspendPending, 0);
                    InterlockedDecrement(&a->SuspendPendingCount);
                    suspHandle = cc->DxgkHandle;
                    suspFence = cc->PendingSuspendFence;
                    break;
                }
            }
            KeReleaseSpinLock(&a->ContextLock, ctxOld);
            if (!suspHandle) break;
            RtlZeroMemory(&a->Notify, sizeof(a->Notify));
            a->Notify.InterruptType = DXGK_INTERRUPT_SUSPEND_CONTEXT_COMPLETED;
            a->Notify.SuspendContextCompleted.hContext = suspHandle;
            a->Notify.SuspendContextCompleted.ContextSuspendFence = suspFence;
            SignalDxgk(a);
        }

        LONG64 hwFault = InterlockedExchange64(&a->FaultHwFence, 0);
        if (hwFault && a->Failed) {
            LONG faultCode = InterlockedCompareExchange(&a->Failed, 0, 0);
            HANDLE faultQueue = a->FaultHwQueue;
            ULONG faultNode = a->FaultHwNode;
            RtlZeroMemory(&a->Notify, sizeof(a->Notify));
            a->Notify.InterruptType = DXGK_INTERRUPT_HWQUEUE_PAGE_FAULTED;
            a->Notify.HwQueuePageFaulted.FaultedFenceId = (ULONGLONG)hwFault;
            a->Notify.HwQueuePageFaulted.FaultedVirtualAddress = a->LastFaultFar;
            a->Notify.HwQueuePageFaulted.FaultedPrimitiveAPISequenceNumber = MAXULONGLONG;
            a->Notify.HwQueuePageFaulted.FaultedHwQueue = faultQueue;
            a->Notify.HwQueuePageFaulted.NodeOrdinal = faultNode;
            a->Notify.HwQueuePageFaulted.EngineOrdinal = 0;
            a->Notify.HwQueuePageFaulted.FaultedPipelineStage = DXGK_RENDER_PIPELINE_STAGE_UNKNOWN;
            a->Notify.HwQueuePageFaulted.FaultedBindTableEntry = MAXULONG;
            a->Notify.HwQueuePageFaulted.PageFaultFlags =
                DXGK_PAGE_FAULT_ENGINE_RESET_REQUIRED | (faultQueue ? 0u : DXGK_PAGE_FAULT_FENCE_INVALID);
            a->Notify.HwQueuePageFaulted.FaultErrorCode.IsDeviceSpecificCode = 1;
            a->Notify.HwQueuePageFaulted.FaultErrorCode.DeviceSpecificCode = (ULONG)faultCode & 0x7FFFFFFFu;
            SignalDxgk(a);
        }

        LONG64 fault = InterlockedExchange64(&a->FaultFence, 0);
        if (fault && a->Failed) {
            LONG faultCode = InterlockedCompareExchange(&a->Failed, 0, 0);
            RtlZeroMemory(&a->Notify, sizeof(a->Notify));
            a->Notify.InterruptType = DXGK_INTERRUPT_DMA_PAGE_FAULTED;
            a->Notify.DmaPageFaulted.FaultedFenceId = (ULONG)fault;
            a->Notify.DmaPageFaulted.NodeOrdinal = (ULONG)((ULONGLONG)fault >> 32);
            a->Notify.DmaPageFaulted.FaultedPrimitiveAPISequenceNumber = MAXULONGLONG;
            a->Notify.DmaPageFaulted.FaultedPipelineStage = DXGK_RENDER_PIPELINE_STAGE_UNKNOWN;
            a->Notify.DmaPageFaulted.FaultedBindTableEntry = MAXULONG;
            a->Notify.DmaPageFaulted.PageFaultFlags = DXGK_PAGE_FAULT_ENGINE_RESET_REQUIRED;
            a->Notify.DmaPageFaulted.FaultErrorCode.IsDeviceSpecificCode = 1;
            a->Notify.DmaPageFaulted.FaultErrorCode.DeviceSpecificCode = (ULONG)faultCode & 0x7FFFFFFFu;
            SignalDxgk(a);
        }

        if (!a->Failed && !a->Stopping &&
            InterlockedCompareExchange(&a->GmuSlumbered, 0, 0) != 0 &&
            InterlockedCompareExchange(&a->Hardware.DisplayGated, 0, 0) == 0) {
            NTSTATUS wakeSt = QcdxEnsureGmuAwake(a);
            if (!NT_SUCCESS(wakeSt)) {
                InterlockedExchange(&a->Failed, wakeSt);
            }
        }
        if (!a->Failed && !a->Stopping && a->Hardware.Online &&
            InterlockedCompareExchange(&a->Hardware.DisplayGated, 0, 0) == 0 &&
            InterlockedCompareExchange(&a->Hardware.StandbyBwZero, 0, 0) != 0) {
            (VOID)GpuSetStandbyBw(&a->Hardware, FALSE);
        }

        if (a->Hardware.Online && !a->Failed && !a->Stopping) {
            ULONGLONG now = KeQueryInterruptTime();
            if (!a->LastThermalCfgPoll || now - a->LastThermalCfgPoll >= 20000000ULL) {
                a->LastThermalCfgPoll = now;
                QcdxReloadGpuThermalConfig(a);
            }
            GpuGovern(&a->Hardware);
            if (a->TraceFaultCount == 0) QcdxUbwcGuardTick(a);
        }

        for (;;) {
            if (a->Failed || a->Stopping) break;
            if (a->PreemptPending && !IsListEmpty(&a->Inflight)) break;

            ULONG node = 0, preemption = 0;
            while (TakePreemption(a, &node, &preemption)) {
                RtlZeroMemory(&a->Notify, sizeof(a->Notify));
                a->Notify.InterruptType = DXGK_INTERRUPT_DMA_PREEMPTED;
                a->Notify.DmaPreempted.PreemptionFenceId = preemption;
                a->Notify.DmaPreempted.LastCompletedFenceId = a->Completed[node];
                a->Notify.DmaPreempted.NodeOrdinal = node;
                SignalDxgk(a);
            }

            QCDX_JOB *job = QcdxTakePending(a);
            if (!job) break;
            PLIST_ENTRY entry = &job->Entry;
            if (a->Failed || a->Stopping) {
                ExInterlockedInsertHeadList(&a->Pending, entry, &a->QueueLock);
                break;
            }

            BOOLEAN gpuBusy = !IsListEmpty(&a->Inflight);
            BOOLEAN canDeferCpu = (job->Dma.Operation == QcdxDmaSignalFence ||
                                   job->Dma.Operation == QcdxDmaNop);
            if (gpuBusy && !IsHardwareJob(&job->Dma) && !canDeferCpu) {
                InterlockedIncrement(&a->SchedCpuBarrierStallCnt);
                ExInterlockedInsertHeadList(&a->Pending, entry, &a->QueueLock);
                break;
            }

            if (gpuBusy && canDeferCpu) {
                KIRQL old;
                KeAcquireSpinLock(&a->QueueLock, &old);
                NTSTATUS deferred = IssueDeferredFenceOrNop(a, job);
                KeReleaseSpinLock(&a->QueueLock, old);
                if (deferred == STATUS_DEVICE_BUSY) {
                    ExInterlockedInsertHeadList(&a->Pending, entry, &a->QueueLock);
                    break;
                }
                if (NT_SUCCESS(deferred)) {
                    ExInterlockedInsertTailList(&a->Inflight, entry, &a->QueueLock);
                    continue;
                }
            }

            if (job->Dma.Operation == QcdxDmaVirtualIbs &&
                (job->Node == QCT_VED_NODE_DECODE || job->Node == QCT_VED_NODE_ENCODE)) {
                QCDX_DMA videoDma = {0};
                videoDma.Operation = QcdxDmaVideoSubmit;
                videoDma.Context = job->Dma.Context;
                videoDma.VideoRootPhysical = job->Dma.RootPhysical;
                videoDma.VideoNode = job->Node;
                videoDma.VideoIbVa = job->Dma.IbCount ? job->Dma.Ibs[0].Address : 0ULL;
                videoDma.VideoIbWords = job->Dma.IbCount ? job->Dma.Ibs[0].Words : 0u;
                (VOID)QcdxIrisSubmitVideo(a, &videoDma);
                goto complete_job;
            }

            if (job->Dma.Operation == QcdxDmaVirtualIbs) {
                ULONG failStage = 1u;
                QCDX_PROCESS *proc = job->Dma.Context ? job->Dma.Context->AddressSpace : NULL;
                NTSTATUS issued = QcdxEnsureGmuAwake(a);
                LONG curMapGen = InterlockedCompareExchange(&a->KernelMapGen, 0, 0);
                if (NT_SUCCESS(issued) &&
                    (!proc || !curMapGen || proc->KernelMappedRoot != job->Dma.RootPhysical ||
                     InterlockedCompareExchange(&proc->KernelMappedGen, 0, 0) != curMapGen)) {
                    issued = QcdxCopyKernelMappings(a, job->Dma.RootPhysical);
                    if (NT_SUCCESS(issued) && proc) {
                        proc->KernelMappedRoot = job->Dma.RootPhysical;
                        KeMemoryBarrier();
                        InterlockedExchange(&proc->KernelMappedGen, curMapGen);
                    }
                }
                if (NT_SUCCESS(issued) &&
                    (job->Dma.FlushTlb || InterlockedExchange(&a->PendingTlbFlush, 0) != 0)) {
                    failStage = 2u;
                    InterlockedIncrement(&a->SchedTlbFlushCnt);
                    issued = GpuFlushMappings(&a->Hardware, 0);
                }
                if (NT_SUCCESS(issued) && job->Dma.IbCount) {
                    a->LastIbVa = job->Dma.Ibs[0].Address;
                    a->LastIbRoot = job->Dma.RootPhysical;
                    a->LastIbWords = job->Dma.Ibs[0].Words;
                    a->LastIbCount = job->Dma.IbCount;
                }
                if (NT_SUCCESS(issued)) {
                    failStage = 3u;
                    if (InterlockedCompareExchange(&a->Hardware.StandbyBwZero, 0, 0) != 0) {
                        (VOID)GpuSetStandbyBw(&a->Hardware, FALSE);
                    }
                    KIRQL old;
                    KeAcquireSpinLock(&a->QueueLock, &old);
                    issued = IssueHardwareJob(a, job);
                    KeReleaseSpinLock(&a->QueueLock, old);
                    if (issued == STATUS_DEVICE_BUSY) {
                        ExInterlockedInsertHeadList(&a->Pending, entry, &a->QueueLock);
                        break;
                    }
                    if (NT_SUCCESS(issued)) {
                        ExInterlockedInsertTailList(&a->Inflight, entry, &a->QueueLock);
                        continue;
                    }
                }
                InterlockedIncrement(&a->TraceFaultCount);
                QcdxTraceRecord(a, 0xF2u, failStage, job->Node,
                                job->IsHwQueue ? (ULONG)job->ProgressFenceId : job->Fence, issued);
                InterlockedExchange(&a->Failed, issued);
                RtlZeroMemory(&a->Notify, sizeof(a->Notify));
                if (job->IsHwQueue) {
                    a->Notify.InterruptType = DXGK_INTERRUPT_HWQUEUE_PAGE_FAULTED;
                    a->Notify.HwQueuePageFaulted.FaultedFenceId = job->ProgressFenceId;
                    a->Notify.HwQueuePageFaulted.FaultedPrimitiveAPISequenceNumber = MAXULONGLONG;
                    a->Notify.HwQueuePageFaulted.FaultedHwQueue = job->HwQueue ? job->HwQueue->DxgkHandle : NULL;
                    a->Notify.HwQueuePageFaulted.NodeOrdinal = job->Node;
                    a->Notify.HwQueuePageFaulted.FaultedPipelineStage = DXGK_RENDER_PIPELINE_STAGE_UNKNOWN;
                    a->Notify.HwQueuePageFaulted.FaultedBindTableEntry = MAXULONG;
                    a->Notify.HwQueuePageFaulted.PageFaultFlags =
                        DXGK_PAGE_FAULT_ENGINE_RESET_REQUIRED |
                        (job->HwQueue ? 0u : DXGK_PAGE_FAULT_FENCE_INVALID);
                    a->Notify.HwQueuePageFaulted.FaultErrorCode.IsDeviceSpecificCode = 1;
                    a->Notify.HwQueuePageFaulted.FaultErrorCode.DeviceSpecificCode = (ULONG)issued & 0x7FFFFFFFu;
                } else {
                    a->Notify.InterruptType = DXGK_INTERRUPT_DMA_PAGE_FAULTED;
                    a->Notify.DmaPageFaulted.FaultedFenceId = job->Fence;
                    a->Notify.DmaPageFaulted.NodeOrdinal = job->Node;
                    a->Notify.DmaPageFaulted.FaultedPrimitiveAPISequenceNumber = MAXULONGLONG;
                    a->Notify.DmaPageFaulted.FaultedPipelineStage = DXGK_RENDER_PIPELINE_STAGE_UNKNOWN;
                    a->Notify.DmaPageFaulted.FaultedBindTableEntry = MAXULONG;
                    a->Notify.DmaPageFaulted.PageFaultFlags = DXGK_PAGE_FAULT_ENGINE_RESET_REQUIRED;
                    a->Notify.DmaPageFaulted.FaultErrorCode.IsDeviceSpecificCode = 1;
                    a->Notify.DmaPageFaulted.FaultErrorCode.DeviceSpecificCode = (ULONG)issued & 0x7FFFFFFFu;
                }
                SignalDxgk(a);
                QcdxFinishJob(job, TRUE);
                QcdxRecycleJob(a, job);
                break;
            }

            NTSTATUS status = ExecuteCpuJob(a, &job->Dma);
            if (!NT_SUCCESS(status)) {
                InterlockedIncrement(&a->TraceFaultCount);
                QcdxTraceRecord(a, 0xF2u, 4u | (job->Dma.Operation << 8), job->Node,
                                job->IsHwQueue ? (ULONG)job->ProgressFenceId : job->Fence, status);
                InterlockedExchange(&a->Failed, status);
                RtlZeroMemory(&a->Notify, sizeof(a->Notify));
                if (job->IsHwQueue) {
                    a->Notify.InterruptType = DXGK_INTERRUPT_HWQUEUE_PAGE_FAULTED;
                    a->Notify.HwQueuePageFaulted.FaultedFenceId = job->ProgressFenceId;
                    a->Notify.HwQueuePageFaulted.FaultedPrimitiveAPISequenceNumber = MAXULONGLONG;
                    a->Notify.HwQueuePageFaulted.FaultedHwQueue = job->HwQueue ? job->HwQueue->DxgkHandle : NULL;
                    a->Notify.HwQueuePageFaulted.NodeOrdinal = job->Node;
                    a->Notify.HwQueuePageFaulted.FaultedPipelineStage = DXGK_RENDER_PIPELINE_STAGE_UNKNOWN;
                    a->Notify.HwQueuePageFaulted.FaultedBindTableEntry = MAXULONG;
                    a->Notify.HwQueuePageFaulted.PageFaultFlags =
                        DXGK_PAGE_FAULT_ENGINE_RESET_REQUIRED |
                        (job->HwQueue ? 0u : DXGK_PAGE_FAULT_FENCE_INVALID);
                    a->Notify.HwQueuePageFaulted.FaultErrorCode.IsDeviceSpecificCode = 1;
                    a->Notify.HwQueuePageFaulted.FaultErrorCode.DeviceSpecificCode = (ULONG)status & 0x7FFFFFFFu;
                } else {
                    a->Notify.InterruptType = DXGK_INTERRUPT_DMA_PAGE_FAULTED;
                    a->Notify.DmaPageFaulted.FaultedFenceId = job->Fence;
                    a->Notify.DmaPageFaulted.NodeOrdinal = job->Node;
                    a->Notify.DmaPageFaulted.FaultedPrimitiveAPISequenceNumber = MAXULONGLONG;
                    a->Notify.DmaPageFaulted.FaultedPipelineStage = DXGK_RENDER_PIPELINE_STAGE_UNKNOWN;
                    a->Notify.DmaPageFaulted.FaultedBindTableEntry = MAXULONG;
                    a->Notify.DmaPageFaulted.PageFaultFlags = DXGK_PAGE_FAULT_ENGINE_RESET_REQUIRED;
                    a->Notify.DmaPageFaulted.FaultErrorCode.IsDeviceSpecificCode = 1;
                    a->Notify.DmaPageFaulted.FaultErrorCode.DeviceSpecificCode = (ULONG)status & 0x7FFFFFFFu;
                }
                SignalDxgk(a);
                QcdxFinishJob(job, TRUE);
                QcdxRecycleJob(a, job);
                break;
            }

        complete_job:
            if (job->Node < QCDX_MAX_NODES) {
                InterlockedIncrement64(&a->NodeCompleteCount[job->Node]);
            }
            if (job->IsHwQueue) {
                if (job->ProgressFenceCpuVa) {
                    QcdxSignalFenceMonotonic64(a, job->ProgressFenceCpuVa, job->ProgressFenceId);
                    KeMemoryBarrier();
                }
                RtlZeroMemory(&a->Notify, sizeof(a->Notify));
                a->Notify.InterruptType = DXGK_INTERRUPT_MONITORED_FENCE_SIGNALED;
                a->Notify.MonitoredFenceSignaled.NodeOrdinal = job->Node;
                a->Notify.MonitoredFenceSignaled.EngineOrdinal = 0;
                SignalDxgk(a);
            } else if (job->Fence) {
                QcdxPublishFence(&a->Completed[job->Node], job->Fence);
                RtlZeroMemory(&a->Notify, sizeof(a->Notify));
                a->Notify.InterruptType = DXGK_INTERRUPT_DMA_COMPLETED;
                a->Notify.Flags.EvaluateLegacyMonitoredFences = 1;
                a->Notify.DmaCompleted.SubmissionFenceId = job->Fence;
                a->Notify.DmaCompleted.NodeOrdinal = job->Node;
                SignalDxgk(a);
            }
            QcdxFinishJob(job, TRUE);
            QcdxRecycleJob(a, job);
            if (a->Stopping || a->Failed) break;
        }
        if (InterlockedCompareExchange(&a->WorkerBusy, 0, 0) != 0) {
            KIRQL qOld;
            KeAcquireSpinLock(&a->QueueLock, &qOld);
            InterlockedExchange(&a->WorkerBusy, 0);
            KeReleaseSpinLock(&a->QueueLock, qOld);
        }
        QcdxTryEnterGmuSlumber(a);
    }
    if (preemptTimer) {
        ExDeleteTimer(preemptTimer, TRUE, FALSE, NULL);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

VOID QcdxCompleteVideoJob(QCDX_ADAPTER *a, QCDX_JOB *job) {
    if (!a || !job) return;
    if (job->Node < QCDX_MAX_NODES) {
        InterlockedIncrement64(&a->NodeCompleteCount[job->Node]);
    }
    if (job->IsHwQueue) {
        if (job->ProgressFenceCpuVa) {
            QcdxSignalFenceMonotonic64(a, job->ProgressFenceCpuVa, job->ProgressFenceId);
            KeMemoryBarrier();
        }
        DXGKARGCB_NOTIFY_INTERRUPT_DATA notify;
        RtlZeroMemory(&notify, sizeof(notify));
        notify.InterruptType = DXGK_INTERRUPT_MONITORED_FENCE_SIGNALED;
        notify.MonitoredFenceSignaled.NodeOrdinal = job->Node;
        notify.MonitoredFenceSignaled.EngineOrdinal = 0;
        SignalDxgkData(a, &notify);
    } else if (job->Fence) {
        QcdxPublishFence(&a->Completed[job->Node], job->Fence);
        DXGKARGCB_NOTIFY_INTERRUPT_DATA notify;
        RtlZeroMemory(&notify, sizeof(notify));
        notify.InterruptType = DXGK_INTERRUPT_DMA_COMPLETED;
        notify.Flags.EvaluateLegacyMonitoredFences = 1;
        notify.DmaCompleted.SubmissionFenceId = job->Fence;
        notify.DmaCompleted.NodeOrdinal = job->Node;
        SignalDxgkData(a, &notify);
    }
    QcdxFinishJob(job, TRUE);
    QcdxRecycleJob(a, job);
}

VOID QcdxVideoWorker(PVOID context) {
    QCDX_ADAPTER *a = context;
    KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY - 1);
    for (;;) {
        ULONG idleTimeoutMs = 0u;
        QcdxIrisCheckIdleCollapse(a, &idleTimeoutMs);
        LARGE_INTEGER idleTimeout;
        PLARGE_INTEGER waitTimeout = NULL;
        if (idleTimeoutMs > 0u) {
            idleTimeout.QuadPart = -(LONGLONG)idleTimeoutMs * 10000LL;
            waitTimeout = &idleTimeout;
        }
        KeWaitForSingleObject(&a->VideoWake, Executive, KernelMode, FALSE, waitTimeout);
        if (a->Stopping) break;

        for (;;) {
            if (a->Stopping) {
                QcdxIrisDrainAllVideo(a);
                break;
            }
            ULONG inFlight = 0u;
            (VOID)QcdxIrisPollVideoCompletions(a, FALSE, &inFlight);

            PLIST_ENTRY entry = ExInterlockedRemoveHeadList(&a->VideoPending, &a->QueueLock);
            if (!entry) {
                if (inFlight == 0u) break;
                (VOID)QcdxIrisPollVideoCompletions(a, TRUE, &inFlight);
                continue;
            }
            QCDX_JOB *job = CONTAINING_RECORD(entry, QCDX_JOB, Entry);
            BOOLEAN deferred = FALSE;

            if (!a->Failed) {
                if (job->Dma.Operation == QcdxDmaVideoSubmit ||
                    job->Dma.Operation == QcdxDmaVirtualIbs) {
                    if (job->IsHwQueue && job->Dma.Context) {
                        job->SchedLogTracked = TRUE;
                        QcdxSchedLogBegin(a, job->Node, job->Dma.Context);
                    }
                    (VOID)QcdxIrisSubmitVideoAsync(a, job, &deferred);
                } else {
                    QcdxIrisDrainAllVideo(a);
                    (VOID)ExecuteCpuJob(a, &job->Dma);
                }
            } else {
                QcdxIrisDrainAllVideo(a);
            }

            if (!deferred) {
                QcdxCompleteVideoJob(a, job);
            }
        }
    }
    QcdxIrisDrainAllVideo(a);
    PsTerminateSystemThread(STATUS_SUCCESS);
}

NTSTATUS APIENTRY QcdxRender(HANDLE context, DXGKARG_RENDER *p) {
    QCDX_CONTEXT *c = context;
    if (!p || p->MultipassOffset) return STATUS_INVALID_PARAMETER;
    if (p->DmaBufferPrivateDataSize < sizeof(QCDX_DMA)) return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
    if (p->DmaSize < sizeof(ULONG)) return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;

    QCDX_ADAPTER *a = c ? c->Adapter : NULL;
    BOOLEAN isVideoNode = (a && a->EnableIrisVpu >= 2u &&
                           (c->Node == QCT_VED_NODE_DECODE || c->Node == QCT_VED_NODE_ENCODE));

    if (!isVideoNode) {
        if (p->PatchLocationListInSize) return STATUS_INVALID_PARAMETER;
        QCDX_DMA *dma = p->pDmaBufferPrivateData;
        RtlZeroMemory(dma, sizeof(*dma));
        dma->Operation = QcdxDmaNop;
        *(PULONG)p->pDmaBuffer = 0;
        p->pDmaBuffer = (PUCHAR)p->pDmaBuffer + sizeof(ULONG);
        p->pDmaBufferPrivateData = (PUCHAR)p->pDmaBufferPrivateData + sizeof(*dma);
        return STATUS_SUCCESS;
    }

    ULONG cmdLen = p->CommandLength;
    ULONG patchCnt = p->PatchLocationListInSize;
    if (cmdLen > 0x10000u || (cmdLen > 0u && !p->pCommand)) {
        return STATUS_INVALID_PARAMETER;
    }
    if (patchCnt > 0u && (!p->pPatchLocationListIn || !p->pPatchLocationListOut ||
                          p->PatchLocationListOutSize < patchCnt)) {
        return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
    }

    ULONG alignedDma = (cmdLen + 3u) & ~3u;
    if (alignedDma < sizeof(ULONG)) alignedDma = sizeof(ULONG);
    if (alignedDma > p->DmaSize) {
        return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
    }

    QCDX_DMA *dma = (QCDX_DMA *)p->pDmaBufferPrivateData;
    RtlZeroMemory(dma, sizeof(*dma));
    dma->KernelMagic = QCDX_KERNEL_DMA_MAGIC;

    ULONG firstWord = 0u;
    if (cmdLen > 0u) {
        PVOID heapCopy = NULL;
        PUCHAR dstPayload = dma->VideoInline;
        if (cmdLen > sizeof(dma->VideoInline)) {
            heapCopy = ExAllocatePool2(POOL_FLAG_NON_PAGED, cmdLen, QCDX_TAG);
            if (!heapCopy) return STATUS_INSUFFICIENT_RESOURCES;
            dstPayload = (PUCHAR)heapCopy;
        }
        NTSTATUS copySt = STATUS_SUCCESS;
        __try {
            RtlCopyMemory(dstPayload, p->pCommand, cmdLen);
            if (patchCnt > 0u) {
                RtlCopyMemory(p->pPatchLocationListOut, p->pPatchLocationListIn,
                              (SIZE_T)patchCnt * sizeof(D3DDDI_PATCHLOCATIONLIST));
            }
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            copySt = GetExceptionCode();
        }
        if (!NT_SUCCESS(copySt)) {
            if (heapCopy) ExFreePoolWithTag(heapCopy, QCDX_TAG);
            return copySt;
        }

        /* Strip Qualcomm legacy 0x13579024..0x86420135 render header if present */
        ULONG payloadOff = 0u;
        if (cmdLen >= 0x5Cu && *(const uint32_t *)dstPayload == 0x13579024u) {
            ULONG hdrSz = *(const uint32_t *)(dstPayload + 4u);
            if (hdrSz >= 0x5Cu && hdrSz <= cmdLen &&
                *(const uint32_t *)(dstPayload + hdrSz - 4u) == 0x86420135u) {
                payloadOff = hdrSz;
            }
        }
        ULONG payloadBytes = cmdLen - payloadOff;
        if (payloadOff > 0u && payloadBytes > 0u) {
            RtlMoveMemory(dstPayload, dstPayload + payloadOff, payloadBytes);
        }
        if (payloadBytes >= sizeof(ULONG)) {
            firstWord = *(const ULONG *)dstPayload;
        }
        RtlCopyMemory(p->pDmaBuffer, dstPayload, payloadBytes);
        if (alignedDma > payloadBytes) {
            RtlZeroMemory((PUCHAR)p->pDmaBuffer + payloadBytes, alignedDma - payloadBytes);
        }

        dma->Operation = QcdxDmaVideoSubmit;
        dma->VideoHeapPayload = heapCopy;
        dma->VideoNode = c->Node;
        dma->VideoPayloadBytes = payloadBytes;
        if (c->AddressSpace) {
            dma->VideoRootPhysical = (ULONGLONG)InterlockedCompareExchange64(
                (volatile LONG64 *)&c->AddressSpace->Root, 0, 0);
        }
        if (patchCnt > 0u) {
            p->pPatchLocationListOut = (D3DDDI_PATCHLOCATIONLIST *)p->pPatchLocationListOut + patchCnt;
        }
    } else {
        dma->Operation = QcdxDmaNop;
        *(PULONG)p->pDmaBuffer = 0;
    }

    p->pDmaBuffer = (PUCHAR)p->pDmaBuffer + alignedDma;
    p->pDmaBufferPrivateData = (PUCHAR)p->pDmaBufferPrivateData + sizeof(*dma);
    QcdxTraceRecord(a, 0xF6u, c->Node, cmdLen, patchCnt, (NTSTATUS)firstWord);
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxPatch(HANDLE adapter, const DXGKARG_PATCH *p) {
    QCDX_ADAPTER *a = adapter;
    if (!p) return STATUS_INVALID_PARAMETER;
    if (p->Flags.NullRendering || !p->PatchLocationListSubmissionLength || !p->pPatchLocationList) {
        return STATUS_SUCCESS;
    }

    PUCHAR privPayload = NULL;
    ULONG privPayloadBytes = 0u;
    if (p->pDmaBufferPrivateData &&
        p->DmaBufferPrivateDataSubmissionEndOffset >= p->DmaBufferPrivateDataSubmissionStartOffset + sizeof(QCDX_DMA) &&
        p->DmaBufferPrivateDataSubmissionEndOffset <= p->DmaBufferPrivateDataSize) {
        QCDX_DMA *dma = (QCDX_DMA *)((PUCHAR)p->pDmaBufferPrivateData + p->DmaBufferPrivateDataSubmissionStartOffset);
        if (dma->KernelMagic == QCDX_KERNEL_DMA_MAGIC && dma->Operation == QcdxDmaVideoSubmit) {
            privPayload = dma->VideoHeapPayload ? (PUCHAR)dma->VideoHeapPayload : dma->VideoInline;
            privPayloadBytes = dma->VideoPayloadBytes;
        }
    }

    for (UINT i = 0; i < p->PatchLocationListSubmissionLength; i++) {
        UINT idx = p->PatchLocationListSubmissionStart + i;
        if (idx >= p->PatchLocationListSize) break;
        const D3DDDI_PATCHLOCATIONLIST *pl = &p->pPatchLocationList[idx];
        ULONG drvId = pl->DriverId;
        ULONG patchType = drvId & 3u;
        ULONG segId = 0u;
        ULONGLONG baseAddr = (ULONGLONG)p->DmaBufferPhysicalAddress.QuadPart;
        if (p->pAllocationList && pl->AllocationIndex < p->AllocationListSize) {
            segId = p->pAllocationList[pl->AllocationIndex].SegmentId;
            if (p->pAllocationList[pl->AllocationIndex].PhysicalAddress.QuadPart != 0LL) {
                baseAddr = (ULONGLONG)p->pAllocationList[pl->AllocationIndex].PhysicalAddress.QuadPart;
            }
        }
        ULONGLONG addr = baseAddr + (ULONGLONG)pl->AllocationOffset;
        if (a && privPayload) {
            QcdxTraceRecord(a, 0xF7u, drvId, pl->PatchOffset,
                            (pl->AllocationIndex & 0xFFFFu) | ((segId & 0xFFu) << 16),
                            (NTSTATUS)(ULONG)addr);
        }
        if (patchType != 1u) continue;

        ULONG srcShift = (drvId >> 2) & 0x3Fu;
        ULONG dstShift = (drvId >> 8) & 0x3Fu;
        ULONG bitWidth = (drvId >> 14) & 0x7Fu;
        if (bitWidth == 0u || bitWidth > 64u) continue;

        ULONG off = pl->PatchOffset & ~3u;

        if (bitWidth < 32u && srcShift + bitWidth < 32u && dstShift + bitWidth < 32u) {
            ULONG mask = ((1u << bitWidth) - 1u) << dstShift;
            ULONG val = (((ULONG)addr >> srcShift) << dstShift) & mask;
            if (p->pDmaBuffer && off + 4u <= p->DmaBufferSize) {
                ULONG *dst = (ULONG *)((PUCHAR)p->pDmaBuffer + off);
                *dst = (*dst & ~mask) | val;
            }
            if (privPayload && off + 4u <= privPayloadBytes) {
                ULONG *dst = (ULONG *)(privPayload + off);
                *dst = (*dst & ~mask) | val;
            }
        } else {
            ULONGLONG mask = ((bitWidth == 64u) ? ~0ULL : ((1ULL << bitWidth) - 1ULL)) << dstShift;
            ULONGLONG val = ((addr >> srcShift) << dstShift) & mask;
            if (p->pDmaBuffer && off + 8u <= p->DmaBufferSize) {
                ULONGLONG *dst = (ULONGLONG *)((PUCHAR)p->pDmaBuffer + off);
                *dst = (*dst & ~mask) | val;
            }
            if (privPayload && off + 8u <= privPayloadBytes) {
                ULONGLONG *dst = (ULONGLONG *)(privPayload + off);
                *dst = (*dst & ~mask) | val;
            }
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS EnqueueJobEx(QCDX_ADAPTER *a, ULONG node, ULONG fenceId,
                             BOOLEAN isHwQueue, QCDX_HWQUEUE *hwQueue,
                             volatile LONG64 *progressCpuVa, ULONGLONG progressFenceId,
                             const QCDX_DMA *dma) {
    PLIST_ENTRY entry = ExInterlockedRemoveHeadList(&a->Free, &a->QueueLock);
    QCDX_JOB *job = entry ? CONTAINING_RECORD(entry, QCDX_JOB, Entry)
                          : ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(QCDX_JOB), QCDX_TAG);
    if (!job) return STATUS_INSUFFICIENT_RESOURCES;

    job->Dynamic = !entry;
    job->HardwareFence = 0;
    job->Fence = fenceId;
    job->Node = node;
    job->RingId = 0u;
    job->IrqTicket = 0;
    job->HasIrqTicket = FALSE;
    job->IsHwQueue = isHwQueue;
    job->OnVideoQueue = FALSE;
    job->SchedLogTracked = FALSE;
    job->HwQueue = hwQueue;
    job->ProgressFenceCpuVa = progressCpuVa;
    job->ProgressFenceId = progressFenceId;
    job->Dma = *dma;

    BOOLEAN routeVideo = (a->VideoThread != NULL) &&
                         (node == QCT_VED_NODE_DECODE || node == QCT_VED_NODE_ENCODE);
    if (routeVideo) {
        job->OnVideoQueue = TRUE;
        InterlockedIncrement(&a->VideoPendingCount);
        KIRQL old;
        KeAcquireSpinLock(&a->QueueLock, &old);
        InsertTailList(&a->VideoPending, &job->Entry);
        KeReleaseSpinLock(&a->QueueLock, old);
        KeSetEvent(&a->VideoWake, IO_NO_INCREMENT, FALSE);
        return STATUS_SUCCESS;
    }

    if (!IsHardwareJob(&job->Dma)) InterlockedIncrement(&a->CpuBarriers);

    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    InsertTailList(&a->Pending, &job->Entry);
    KeReleaseSpinLock(&a->QueueLock, old);

    KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
    return STATUS_SUCCESS;
}

static NTSTATUS EnqueueJob(QCDX_ADAPTER *a, ULONG node, ULONG fenceId, const QCDX_DMA *dma) {
    return EnqueueJobEx(a, node, fenceId, FALSE, NULL, NULL, 0ULL, dma);
}

NTSTATUS APIENTRY QcdxSubmitCommand(HANDLE adapter, const DXGKARG_SUBMITCOMMAND *p) {
    QCDX_ADAPTER *a = adapter;
    ULONG node = p->hContext ? ((QCDX_CONTEXT *)p->hContext)->Node : p->NodeOrdinal;

    ULONG nodes = QcdxActiveNodes(a);
    KIRQL publish;
    KeAcquireSpinLock(&a->QueueLock, &publish);
    if (node < nodes) {
        QcdxPublishFence(&a->LastSubmitted[node], p->SubmissionFenceId);
        InterlockedIncrement64(&a->NodeSubmitCount[node]);
    }
    KeReleaseSpinLock(&a->QueueLock, publish);

    /* Never return failing NTSTATUS from SubmitCommand (VidSch bugcheck 0x119). */
    NTSTATUS status = STATUS_INVALID_PARAMETER;
    if (p->EngineOrdinal || node >= nodes) {
        goto fail;
    }
    UINT startOff = p->DmaBufferPrivateDataSubmissionStartOffset;
    UINT endOff = p->DmaBufferPrivateDataSubmissionEndOffset;
    if (endOff == startOff) {
        QCDX_DMA nop = {0};
        nop.Operation = QcdxDmaNop;
        status = EnqueueJob(a, node, p->SubmissionFenceId, &nop);
        if (NT_SUCCESS(status)) return STATUS_SUCCESS;
        goto fail;
    }
    if (endOff < startOff || endOff > p->DmaBufferPrivateDataSize || !p->pDmaBufferPrivateData ||
        (startOff % sizeof(QCDX_DMA)) != 0 || ((endOff - startOff) % sizeof(QCDX_DMA)) != 0) {
        goto fail;
    }

    ULONG count = (ULONG)((endOff - startOff) / sizeof(QCDX_DMA));
    QCDX_DMA *slice = (QCDX_DMA *)((PUCHAR)p->pDmaBufferPrivateData + startOff);
    if (p->Flags.NullRendering) {
        for (ULONG i = 0; i < count; i++) QcdxReleaseMappings(&slice[i]);
        QCDX_DMA nop = {0};
        nop.Operation = QcdxDmaNop;
        status = EnqueueJob(a, node, p->SubmissionFenceId, &nop);
        if (NT_SUCCESS(status)) return STATUS_SUCCESS;
        goto fail;
    }

    QCDX_CONTEXT *ctx = (QCDX_CONTEXT *)p->hContext;
    for (ULONG i = 0; i < count; i++) {
        ULONG fence = (i + 1u == count) ? p->SubmissionFenceId : 0u;
        if (slice[i].Operation == QcdxDmaVideoSubmit &&
            slice[i].VideoRootPhysical == 0ULL && ctx && ctx->AddressSpace) {
            slice[i].VideoRootPhysical = (ULONGLONG)InterlockedCompareExchange64(
                (volatile LONG64 *)&ctx->AddressSpace->Root, 0, 0);
        }
        status = EnqueueJob(a, node, fence, &slice[i]);
        if (!NT_SUCCESS(status)) {
            for (ULONG j = i; j < count; j++) QcdxReleaseMappings(&slice[j]);
            goto fail;
        }
        /* Ownership of VideoHeapPayload transferred to job->Dma */
        slice[i].VideoHeapPayload = NULL;
    }
    if (node == QCT_VED_NODE_DECODE || node == QCT_VED_NODE_ENCODE) {
        QcdxTraceRecord(a, QCT_TRACE_SUBMIT_LEGACY, node, slice[0].Operation,
                        slice[0].VideoPayloadBytes, STATUS_SUCCESS);
    }
    return STATUS_SUCCESS;

fail:
    InterlockedIncrement(&a->TraceFaultCount);
    QcdxTraceRecord(a, QCT_TRACE_SUBMIT_LEGACY, node, p->DmaBufferPrivateDataSubmissionStartOffset,
                    p->DmaBufferPrivateDataSubmissionEndOffset, status);
    if (node < QcdxActiveNodes(a)) {
        QCDX_DMA nop = {0};
        nop.Operation = QcdxDmaNop;
        (VOID)EnqueueJob(a, node, p->SubmissionFenceId, &nop);
    }
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxSubmitCommandVirtual(HANDLE adapter, const DXGKARG_SUBMITCOMMANDVIRTUAL *p) {
    QCDX_ADAPTER *a = adapter;
    QCDX_CONTEXT *c = p->hContext;
    ULONG node = c ? c->Node : p->NodeOrdinal;
    ULONG nodes = QcdxActiveNodes(a);
    uint32_t diag0 = p->DmaBufferPrivateDataSize;
    uint32_t diag1 = p->DmaBufferUmdPrivateDataSize;

    KIRQL publish;
    KeAcquireSpinLock(&a->QueueLock, &publish);
    if (node < nodes) {
        QcdxPublishFence(&a->LastSubmitted[node], p->SubmissionFenceId);
        InterlockedIncrement64(&a->NodeSubmitCount[node]);
    }
    KeReleaseSpinLock(&a->QueueLock, publish);

    /* Never return failing NTSTATUS or out-of-band FaultFence from SubmitCommandVirtual (VidSch bugcheck 0x119). */
    NTSTATUS status = STATUS_INVALID_PARAMETER;
    if (p->EngineOrdinal || node >= nodes) goto adapter_fail;

    if (p->Flags.Paging || (c && (c->System || (c->AddressSpace && c->AddressSpace->System)))) {
        if (!c || c->Adapter != a) {
            goto adapter_fail;
        }
        if (!p->DmaBufferPrivateDataSize || !p->pDmaBufferPrivateData) {
            QCDX_DMA nop = {0};
            nop.Operation = QcdxDmaNop;
            status = EnqueueJob(a, node, p->SubmissionFenceId, &nop);
            if (NT_SUCCESS(status)) return STATUS_SUCCESS;
            goto adapter_fail;
        }
        if (p->DmaBufferPrivateDataSize < sizeof(QCDX_DMA)) {
            goto adapter_fail;
        }
        ULONG count = p->DmaBufferPrivateDataSize / (ULONG)sizeof(QCDX_DMA);
        QCDX_DMA *slice = (QCDX_DMA *)p->pDmaBufferPrivateData;
        if (p->Flags.NullRendering) {
            for (ULONG i = 0; i < count; i++) QcdxReleaseMappings(&slice[i]);
            QCDX_DMA nop = {0};
            nop.Operation = QcdxDmaNop;
            status = EnqueueJob(a, node, p->SubmissionFenceId, &nop);
            if (NT_SUCCESS(status)) return STATUS_SUCCESS;
            goto adapter_fail;
        }
        for (ULONG i = 0; i < count; i++) {
            const QCDX_DMA *dmaOp = &slice[i];
            if (dmaOp->Operation != QcdxDmaNop && dmaOp->Operation != QcdxDmaFill &&
                dmaOp->Operation != QcdxDmaTransfer && dmaOp->Operation != QcdxDmaPresent &&
                dmaOp->Operation != QcdxDmaSignalFence && dmaOp->Operation != QcdxDmaFlushTlb &&
                dmaOp->Operation != QcdxDmaChunkedFill && dmaOp->Operation != QcdxDmaChunkedTransfer) {
                for (ULONG j = i; j < count; j++) QcdxReleaseMappings(&slice[j]);
                goto adapter_fail;
            }
            ULONG fence = (i + 1u == count) ? p->SubmissionFenceId : 0u;
            status = EnqueueJob(a, node, fence, dmaOp);
            if (!NT_SUCCESS(status)) {
                for (ULONG j = i; j < count; j++) QcdxReleaseMappings(&slice[j]);
                goto adapter_fail;
            }
        }
        return STATUS_SUCCESS;
    }

    if (!c || c->Adapter != a) {
        status = STATUS_INVALID_HANDLE;
        goto user_fail;
    }
    if (c->Closing) {
        status = STATUS_DEVICE_REMOVED;
        goto user_fail;
    }
    if (!c->Virtual || !c->AddressSpace) {
        status = STATUS_INVALID_DEVICE_STATE;
        goto user_fail;
    }

    ULONGLONG root = (ULONGLONG)InterlockedCompareExchange64((volatile LONG64 *)&c->AddressSpace->Root, 0, 0);
    if (!root || (root & 4095ULL) || (root >> 44)) {
        status = STATUS_INVALID_DEVICE_STATE;
        goto user_fail;
    }

    QCDX_DMA dma;
    RtlZeroMemory(&dma, sizeof(dma));
    dma.RootPhysical = root;

    ULONG privBytes = p->DmaBufferPrivateDataSize;
    if (p->DmaBufferUmdPrivateDataSize && p->DmaBufferUmdPrivateDataSize < privBytes) {
        privBytes = p->DmaBufferUmdPrivateDataSize;
    }
    const uint8_t *privBuf = (const uint8_t *)p->pDmaBufferPrivateData;
    uint32_t privMagic = (privBuf && privBytes >= sizeof(uint32_t)) ? *(const uint32_t *)privBuf : 0u;

    BOOLEAN isVideoNode = (a->EnableIrisVpu >= 2u &&
                           (node == QCT_VED_NODE_DECODE || node == QCT_VED_NODE_ENCODE));

    if (p->Flags.NullRendering) {
        dma.Operation = QcdxDmaNop;
    } else if (privBuf && privBytes >= QCT_PRIVDATA_HEADER_SIZE &&
               (p->DmaBufferUmdPrivateDataSize >= QCT_PRIVDATA_HEADER_SIZE || privMagic == QCT_PRIVDATA_MAGIC)) {
        status = ParsePrivDataSubmit(c, privBuf, privBytes, &dma);
        if (!NT_SUCCESS(status)) {
            if (isVideoNode) {
                diag0 = privMagic;
                diag1 = privBytes;
            } else {
                diag0 = dma.Ibs[0].Address ? (uint32_t)dma.Ibs[0].Address : privMagic;
                diag1 = dma.Ibs[0].Address ? (uint32_t)(dma.Ibs[0].Address >> 32) : privBytes;
            }
            goto user_fail;
        }
        if (isVideoNode && p->DmaBufferSize && p->DmaBufferVirtualAddress && dma.VideoIbVa == 0ULL) {
            if ((p->DmaBufferSize & 3u) || p->DmaBufferSize / 4u > 0xFFFFFu ||
                (p->DmaBufferVirtualAddress & 3ULL) ||
                !QcdxValidUserGpuVaRangeEx(a, p->DmaBufferVirtualAddress, p->DmaBufferSize)) {
                diag0 = (uint32_t)p->DmaBufferVirtualAddress;
                diag1 = (uint32_t)(p->DmaBufferVirtualAddress >> 32);
                status = STATUS_INVALID_USER_BUFFER;
                QcdxReleaseMappings(&dma);
                goto user_fail;
            }
            dma.Operation = QcdxDmaVideoSubmit;
            dma.VideoRootPhysical = root;
            dma.VideoNode = node;
            dma.VideoIbVa = p->DmaBufferVirtualAddress;
            dma.VideoIbWords = p->DmaBufferSize / 4u;
        }
    } else if (p->DmaBufferSize && p->DmaBufferVirtualAddress) {
        if ((p->DmaBufferSize & 3u) || p->DmaBufferSize / 4u > 0xFFFFFu ||
            (p->DmaBufferVirtualAddress & 3ULL) ||
            !QcdxValidUserGpuVaRangeEx(a, p->DmaBufferVirtualAddress, p->DmaBufferSize)) {
            diag0 = (uint32_t)p->DmaBufferVirtualAddress;
            diag1 = (uint32_t)(p->DmaBufferVirtualAddress >> 32);
            status = STATUS_INVALID_USER_BUFFER;
            goto user_fail;
        }
        if (isVideoNode) {
            dma.Operation = QcdxDmaVideoSubmit;
            dma.VideoRootPhysical = root;
            dma.VideoNode = node;
            dma.VideoPayloadBytes = 0u;
            dma.VideoHeapPayload = NULL;
            dma.VideoIbVa = p->DmaBufferVirtualAddress;
            dma.VideoIbWords = p->DmaBufferSize / 4u;
        } else {
            dma.Operation = QcdxDmaVirtualIbs;
            dma.IbCount = 1u;
            dma.Ibs[0].Address = p->DmaBufferVirtualAddress;
            dma.Ibs[0].Words = p->DmaBufferSize / 4u;
        }
    } else {
        dma.Operation = QcdxDmaNop;
    }

    if (c->Closing || !ExAcquireRundownProtection(&c->Jobs)) {
        QcdxReleaseMappings(&dma);
        status = STATUS_DEVICE_REMOVED;
        goto user_fail;
    }
    InterlockedIncrement(&c->ActiveJobs);
    dma.Context = c;

    if (a->EnableDirectSubmit && !p->Flags.Paging && !p->Flags.NullRendering &&
        node != QCT_VED_NODE_DECODE && node != QCT_VED_NODE_ENCODE &&
        dma.Operation == QcdxDmaVirtualIbs && dma.IbCount > 0 &&
        !InterlockedCompareExchange(&a->Stopping, 0, 0) &&
        !InterlockedCompareExchange(&a->Failed, 0, 0) &&
        !InterlockedCompareExchange(&a->PreemptPending, 0, 0) &&
        !InterlockedCompareExchange(&a->GmuSlumbered, 0, 0) &&
        !InterlockedCompareExchange(&a->Hardware.DisplayGated, 0, 0) &&
        !dma.FlushTlb && InterlockedCompareExchange(&a->PendingTlbFlush, 0, 0) == 0) {
        QCDX_PROCESS *proc = c->AddressSpace;
        LONG curMapGen = InterlockedCompareExchange(&a->KernelMapGen, 0, 0);
        LONG procMapGen = proc ? InterlockedCompareExchange(&proc->KernelMappedGen, 0, 0) : 0;
        KeMemoryBarrier();
        if (proc && curMapGen && procMapGen == curMapGen && proc->KernelMappedRoot == root) {
            KIRQL old;
            KeAcquireSpinLock(&a->QueueLock, &old);
            if (!a->Stopping && !a->Failed && !a->PreemptPending &&
                InterlockedCompareExchange(&a->PendingTlbFlush, 0, 0) == 0 &&
                IsListEmpty(&a->Pending) &&
                !InterlockedCompareExchange(&a->WorkerBusy, 0, 0) &&
                (a->RingIrq[0].Write - a->RingIrq[0].Read < RTL_NUMBER_OF(a->RingIrq[0].Records)) &&
                !IsListEmpty(&a->Free)) {
                PLIST_ENTRY entry = RemoveHeadList(&a->Free);
                QCDX_JOB *job = CONTAINING_RECORD(entry, QCDX_JOB, Entry);
                job->Dynamic = FALSE;
                job->HardwareFence = 0;
                job->Fence = p->SubmissionFenceId;
                job->Node = node;
                job->RingId = 0u;
                job->IrqTicket = 0;
                job->HasIrqTicket = FALSE;
                job->IsHwQueue = FALSE;
                job->SchedLogTracked = FALSE;
                job->HwQueue = NULL;
                job->ProgressFenceCpuVa = NULL;
                job->ProgressFenceId = 0;
                job->Dma = dma;

                a->LastIbVa = job->Dma.Ibs[0].Address;
                a->LastIbRoot = job->Dma.RootPhysical;
                a->LastIbWords = job->Dma.Ibs[0].Words;
                a->LastIbCount = job->Dma.IbCount;

                NTSTATUS issued = IssueHardwareJob(a, job);
                if (NT_SUCCESS(issued)) {
                    InsertTailList(&a->Inflight, &job->Entry);
                    KeReleaseSpinLock(&a->QueueLock, old);
                    if (a->Hardware.NrRings > 1u &&
                        (InterlockedCompareExchange(&a->Hardware.PreemptState, 0, 0) == GPU_PREEMPT_TRIGGERED ||
                         InterlockedCompareExchange(&a->Hardware.RingSwitchPending, 0, 0) != 0)) {
                        KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
                    }
                    InterlockedIncrement(&a->TraceSubmitCount);
                    QcdxTraceRecord(a, QCT_TRACE_SUBMIT_VIRT,
                                    ((node & 0xFFu) << 24) | (dma.IbCount & 0xFFFFu),
                                    (uint32_t)dma.Ibs[0].Address, dma.Ibs[0].Words, STATUS_SUCCESS);
                    return STATUS_SUCCESS;
                }
                InsertHeadList(&a->Free, &job->Entry);
            }
            KeReleaseSpinLock(&a->QueueLock, old);
        }
    }

    status = EnqueueJob(a, node, p->SubmissionFenceId, &dma);
    if (NT_SUCCESS(status)) {
        InterlockedIncrement(&a->TraceSubmitCount);
        uint32_t ibCnt = (dma.Operation == QcdxDmaVideoSubmit) ? (dma.VideoIbVa ? 1u : 0u) : dma.IbCount;
        uint32_t ibLo = (dma.Operation == QcdxDmaVideoSubmit)
                        ? (uint32_t)dma.VideoIbVa
                        : (dma.IbCount ? (uint32_t)dma.Ibs[0].Address : 0u);
        uint32_t ibWords = (dma.Operation == QcdxDmaVideoSubmit)
                           ? (dma.VideoIbWords ? dma.VideoIbWords : dma.VideoPayloadBytes)
                           : (dma.IbCount ? dma.Ibs[0].Words : privBytes);
        QcdxTraceRecord(a, QCT_TRACE_SUBMIT_VIRT,
                        ((node & 0xFFu) << 24) | (ibCnt & 0xFFFFu),
                        ibLo, ibWords, STATUS_SUCCESS);
        return STATUS_SUCCESS;
    }

    QcdxReleaseMappings(&dma);
    InterlockedDecrement(&c->ActiveJobs);
    ExReleaseRundownProtection(&c->Jobs);
adapter_fail:
    InterlockedIncrement(&a->TraceFaultCount);
    QcdxTraceRecord(a, QCT_TRACE_SUBMIT_VIRT, 0xA0000000u | (node & 0xFFu), diag0, diag1, status);
    if (node < QcdxActiveNodes(a)) {
        QCDX_DMA nop = {0};
        nop.Operation = QcdxDmaNop;
        (VOID)EnqueueJob(a, node, p->SubmissionFenceId, &nop);
    }
    return STATUS_SUCCESS;

user_fail:
    InterlockedIncrement(&a->TraceFaultCount);
    InterlockedExchange(&a->LastUserFaultStatus, status);
    QcdxTraceRecord(a, QCT_TRACE_SUBMIT_VIRT,
                    0xE0000000u | ((c ? (c->UmdApiType & 0xFFu) : 0u) << 8) | (node & 0xFFu),
                    diag0, diag1, status);
    if (node < QcdxActiveNodes(a)) {
        QCDX_DMA nop = {0};
        nop.Operation = QcdxDmaNop;
        (VOID)EnqueueJob(a, node, p->SubmissionFenceId, &nop);
    }
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxCreateHwQueue(HANDLE hHwContext, DXGKARG_CREATEHWQUEUE *p) {
    QCDX_CONTEXT *c = hHwContext;
    if (!c || !c->Adapter || !p) return STATUS_INVALID_PARAMETER;

    QCDX_HWQUEUE *q = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*q), QCDX_TAG);
    if (!q) return STATUS_INSUFFICIENT_RESOURCES;

    q->Adapter = c->Adapter;
    q->Context = c;
    q->DxgkHandle = p->hHwQueue;
    q->ProgressFenceHandle = p->hHwQueueProgressFence;
    q->ProgressFenceCpuVa = p->HwQueueProgressFenceCPUVirtualAddress;
    q->ProgressFenceGpuVa = p->HwQueueProgressFenceGPUVirtualAddress;
    ExInitializeRundownProtection(&q->Jobs);

    p->hHwQueue = q;
    InterlockedIncrement(&c->Adapter->TraceHwQueueCount);
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxDestroyHwQueue(HANDLE hHwQueue) {
    QCDX_HWQUEUE *q = hHwQueue;
    if (!q) return STATUS_INVALID_HANDLE;

    q->Closing = TRUE;
    if (q->Adapter) {
        KeSetEvent(&q->Adapter->Wake, IO_NO_INCREMENT, FALSE);
    }
    ExWaitForRundownProtectionRelease(&q->Jobs);
    ExFreePoolWithTag(q, QCDX_TAG);
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxSignalMonitoredFence(HANDLE context, DXGKARG_SIGNALMONITOREDFENCE *p) {
    UNREFERENCED_PARAMETER(context);
    if (!p) return STATUS_INVALID_PARAMETER;
    if (p->DmaSize < sizeof(ULONG) || p->DmaBufferPrivateDataSize < sizeof(QCDX_DMA)) {
        return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
    }
    if (!p->pDmaBuffer || !p->pDmaBufferPrivateData || !p->MonitoredFenceCpuVa ||
        ((ULONG_PTR)p->MonitoredFenceCpuVa & 7ULL)) {
        return STATUS_INVALID_PARAMETER;
    }

    QCDX_DMA *dma = (QCDX_DMA *)p->pDmaBufferPrivateData;
    RtlZeroMemory(dma, sizeof(*dma));
    dma->Operation = QcdxDmaSignalFence;
    dma->KernelMagic = QCDX_KERNEL_DMA_MAGIC;
    dma->Destination = p->MonitoredFenceCpuVa;
    dma->MonitoredFenceValue = p->MonitoredFenceValue;

    *(PULONG)p->pDmaBuffer = 0;
    p->pDmaBuffer = (PUCHAR)p->pDmaBuffer + sizeof(ULONG);
    p->pDmaBufferPrivateData = (PUCHAR)p->pDmaBufferPrivateData + sizeof(*dma);
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxSubmitCommandToHwQueue(HANDLE adapter, const DXGKARG_SUBMITCOMMANDTOHWQUEUE *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p) return STATUS_INVALID_PARAMETER;

    QCDX_HWQUEUE *q = p->hHwQueue;
    QCDX_CONTEXT *c = q ? q->Context : NULL;
    ULONG node = c ? c->Node : 0u;
    volatile LONG64 *progCpuVa = (volatile LONG64 *)p->HwQueueProgressFenceCpuVa;
    ULONGLONG progFenceId = p->HwQueueProgressFenceId;
    uint32_t diag0 = p->DmaBufferPrivateDataSize;
    uint32_t diag1 = p->DmaBufferSize;
    NTSTATUS status = STATUS_INVALID_PARAMETER;

    ULONG nodes = QcdxActiveNodes(a);
    if (!q || !c || c->Adapter != a || node >= nodes) {
        status = STATUS_INVALID_HANDLE;
        goto fail_no_rundown;
    }
    InterlockedIncrement64(&a->NodeSubmitCount[node]);
    if (q->Closing || c->Closing) {
        status = STATUS_DEVICE_REMOVED;
        goto fail_no_rundown;
    }
    q->LastSubmittedFence = progFenceId;

    if (!ExAcquireRundownProtection(&c->Jobs)) {
        status = STATUS_DEVICE_REMOVED;
        goto fail_no_rundown;
    }
    if (!ExAcquireRundownProtection(&q->Jobs)) {
        ExReleaseRundownProtection(&c->Jobs);
        status = STATUS_DEVICE_REMOVED;
        goto fail_no_rundown;
    }
    InterlockedIncrement(&c->ActiveJobs);

    const uint8_t *privBuf = (const uint8_t *)p->pDmaBufferPrivateData;
    ULONG privBytes = p->DmaBufferPrivateDataSize;
    uint32_t privMagic = (privBuf && privBytes >= sizeof(uint32_t)) ? *(const uint32_t *)privBuf : 0u;

    /* 1. NullRendering -> fast deferred completion if possible */
    if (p->Flags.NullRendering) {
        QCDX_DMA nop;
        RtlZeroMemory(&nop, FIELD_OFFSET(QCDX_DMA, Ibs));
        nop.Operation = QcdxDmaNop;
        nop.Context = c;
        if (a->EnableDirectSubmit && !c->Suspended &&
            !InterlockedCompareExchange(&a->Stopping, 0, 0) &&
            !InterlockedCompareExchange(&a->Failed, 0, 0) &&
            !InterlockedCompareExchange(&a->PreemptPending, 0, 0)) {
            KIRQL old;
            KeAcquireSpinLock(&a->QueueLock, &old);
            if (!a->Stopping && !a->Failed && !a->PreemptPending &&
                IsListEmpty(&a->Pending) &&
                !InterlockedCompareExchange(&a->WorkerBusy, 0, 0) &&
                !IsListEmpty(&a->Free)) {
                ULONG ring = SelectRingForHwQueue(a, q, c, node, TRUE);
                if (a->RingIrq[ring].Write - a->RingIrq[ring].Read < RTL_NUMBER_OF(a->RingIrq[ring].Records)) {
                    PLIST_ENTRY entry = RemoveHeadList(&a->Free);
                    QCDX_JOB *job = CONTAINING_RECORD(entry, QCDX_JOB, Entry);
                    job->Dynamic = FALSE;
                    job->HardwareFence = 0;
                    job->Fence = 0u;
                    job->Node = node;
                    job->RingId = ring;
                    job->IrqTicket = 0;
                    job->HasIrqTicket = FALSE;
                    job->IsHwQueue = TRUE;
                    job->SchedLogTracked = FALSE;
                    job->HwQueue = q;
                    job->ProgressFenceCpuVa = progCpuVa;
                    job->ProgressFenceId = progFenceId;
                    RtlCopyMemory(&job->Dma, &nop, FIELD_OFFSET(QCDX_DMA, Ibs));
                    InterlockedIncrement(&a->CpuBarriers);
                    NTSTATUS deferred = IssueDeferredFenceOrNop(a, job);
                    if (NT_SUCCESS(deferred)) {
                        InsertTailList(&a->Inflight, &job->Entry);
                        KeReleaseSpinLock(&a->QueueLock, old);
                        InterlockedIncrement(&a->TraceHwQueueSubmitCount);
                        return STATUS_SUCCESS;
                    }
                    InterlockedDecrement(&a->CpuBarriers);
                    InsertHeadList(&a->Free, &job->Entry);
                }
            }
            KeReleaseSpinLock(&a->QueueLock, old);
        }
        status = EnqueueJobEx(a, node, 0u, TRUE, q, progCpuVa, progFenceId, &nop);
        if (NT_SUCCESS(status)) {
            InterlockedIncrement(&a->TraceHwQueueSubmitCount);
            return STATUS_SUCCESS;
        }
        goto fail_release;
    }

    /* 2. Kernel-built DMA buffer from QcdxPresentToHwQueue / QcdxSignalMonitoredFence */
    if (privBuf && privBytes >= sizeof(QCDX_DMA) &&
        ((const QCDX_DMA *)privBuf)->KernelMagic == QCDX_KERNEL_DMA_MAGIC) {
        ULONG maxCount = privBytes / (ULONG)sizeof(QCDX_DMA);
        QCDX_DMA *slice = (QCDX_DMA *)p->pDmaBufferPrivateData;
        ULONG validCount = 0;
        while (validCount < maxCount && slice[validCount].KernelMagic == QCDX_KERNEL_DMA_MAGIC) {
            validCount++;
        }
        if (validCount == 1u &&
            (slice[0].Operation == QcdxDmaSignalFence || slice[0].Operation == QcdxDmaNop) &&
            a->EnableDirectSubmit && !c->Suspended &&
            !InterlockedCompareExchange(&a->Stopping, 0, 0) &&
            !InterlockedCompareExchange(&a->Failed, 0, 0) &&
            !InterlockedCompareExchange(&a->PreemptPending, 0, 0)) {
            KIRQL old;
            KeAcquireSpinLock(&a->QueueLock, &old);
            if (!a->Stopping && !a->Failed && !a->PreemptPending &&
                IsListEmpty(&a->Pending) &&
                !InterlockedCompareExchange(&a->WorkerBusy, 0, 0)) {
                ULONG ring = SelectRingForHwQueue(a, q, c, node, TRUE);
                BOOLEAN sigValid = (slice[0].Operation != QcdxDmaSignalFence) ||
                                   (slice[0].Destination && (((ULONG_PTR)slice[0].Destination & 7ULL) == 0ULL));
                if (sigValid &&
                    a->RingIrq[ring].Read == a->RingIrq[ring].Write &&
                    a->Hardware.Memory.Cpu &&
                    GpuRingCompletedFence(&a->Hardware, ring) >= GpuRingSubmittedFence(&a->Hardware, ring)) {
                    if (slice[0].Operation == QcdxDmaSignalFence) {
                        QcdxSignalFenceMonotonic64(a, (volatile LONG64 *)slice[0].Destination,
                                                   slice[0].MonitoredFenceValue);
                    }
                    if (progCpuVa) {
                        QcdxSignalFenceMonotonic64(a, progCpuVa, progFenceId);
                    }
                    KeMemoryBarrier();
                    if (node < QCDX_MAX_NODES) {
                        InterlockedIncrement64(&a->NodeCompleteCount[node]);
                    }
                    KeReleaseSpinLock(&a->QueueLock, old);

                    DXGKARGCB_NOTIFY_INTERRUPT_DATA notify;
                    RtlZeroMemory(&notify, sizeof(notify));
                    notify.InterruptType = DXGK_INTERRUPT_MONITORED_FENCE_SIGNALED;
                    notify.MonitoredFenceSignaled.NodeOrdinal = node;
                    notify.MonitoredFenceSignaled.EngineOrdinal = 0;
                    SignalDxgkData(a, &notify);

                    if (InterlockedDecrement(&c->ActiveJobs) == 0 &&
                        InterlockedCompareExchange(&a->SuspendPendingCount, 0, 0) != 0) {
                        KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
                    }
                    ExReleaseRundownProtection(&q->Jobs);
                    ExReleaseRundownProtection(&c->Jobs);
                    InterlockedIncrement(&a->TraceHwQueueSubmitCount);
                    return STATUS_SUCCESS;
                }
                if ((a->RingIrq[ring].Write - a->RingIrq[ring].Read < RTL_NUMBER_OF(a->RingIrq[ring].Records)) &&
                    !IsListEmpty(&a->Free)) {
                    PLIST_ENTRY entry = RemoveHeadList(&a->Free);
                    QCDX_JOB *job = CONTAINING_RECORD(entry, QCDX_JOB, Entry);
                    job->Dynamic = FALSE;
                    job->HardwareFence = 0;
                    job->Fence = 0u;
                    job->Node = node;
                    job->IrqTicket = 0;
                    job->HasIrqTicket = FALSE;
                    job->IsHwQueue = TRUE;
                    job->SchedLogTracked = FALSE;
                    job->HwQueue = q;
                    job->ProgressFenceCpuVa = progCpuVa;
                    job->ProgressFenceId = progFenceId;
                    RtlCopyMemory(&job->Dma, &slice[0], FIELD_OFFSET(QCDX_DMA, Ibs));
                    job->Dma.Context = c;
                    InterlockedIncrement(&a->CpuBarriers);
                    NTSTATUS deferred = IssueDeferredFenceOrNop(a, job);
                    if (NT_SUCCESS(deferred)) {
                        InsertTailList(&a->Inflight, &job->Entry);
                        KeReleaseSpinLock(&a->QueueLock, old);
                        InterlockedIncrement(&a->TraceHwQueueSubmitCount);
                        return STATUS_SUCCESS;
                    }
                    InterlockedDecrement(&a->CpuBarriers);
                    InsertHeadList(&a->Free, &job->Entry);
                }
            }
            KeReleaseSpinLock(&a->QueueLock, old);
        }
        if (validCount > 0) {
            for (ULONG i = 0; i < validCount; i++) {
                BOOLEAN isLast = (i + 1u == validCount);
                QCDX_DMA op = slice[i];
                if (isLast) {
                    op.Context = c;
                    status = EnqueueJobEx(a, node, 0u, TRUE, q, progCpuVa, progFenceId, &op);
                } else {
                    op.Context = NULL;
                    status = EnqueueJobEx(a, node, 0u, FALSE, NULL, NULL, 0ULL, &op);
                }
                if (!NT_SUCCESS(status)) {
                    for (ULONG j = i; j < validCount; j++) QcdxReleaseMappings(&slice[j]);
                    goto fail_release;
                }
            }
            InterlockedIncrement(&a->TraceHwQueueSubmitCount);
            return STATUS_SUCCESS;
        }
    }

    /* 3. User-mode GPU submission (Qualcomm 0xCCAABBEE IB1 container or direct virtual IB) */
    QCDX_DMA dma;
    RtlZeroMemory(&dma, FIELD_OFFSET(QCDX_DMA, Ibs));
    dma.Context = c;
    BOOLEAN isVideoNode = (a->EnableIrisVpu >= 2u &&
                           (node == QCT_VED_NODE_DECODE || node == QCT_VED_NODE_ENCODE));

    if (privBuf && privBytes >= QCT_PRIVDATA_HEADER_SIZE && privMagic == QCT_PRIVDATA_MAGIC) {
        if (!c->Virtual || !c->AddressSpace) {
            status = STATUS_INVALID_DEVICE_STATE;
            goto fail_release;
        }
        ULONGLONG root = (ULONGLONG)InterlockedCompareExchange64((volatile LONG64 *)&c->AddressSpace->Root, 0, 0);
        if (!root || (root & 4095ULL) || (root >> 44)) {
            status = STATUS_INVALID_DEVICE_STATE;
            goto fail_release;
        }
        dma.RootPhysical = root;
        status = ParsePrivDataSubmit(c, privBuf, privBytes, &dma);
        if (!NT_SUCCESS(status)) {
            if (isVideoNode) {
                diag0 = privMagic;
                diag1 = privBytes;
            } else {
                diag0 = dma.Ibs[0].Address ? (uint32_t)dma.Ibs[0].Address : privMagic;
                diag1 = dma.Ibs[0].Address ? (uint32_t)(dma.Ibs[0].Address >> 32) : privBytes;
            }
            goto fail_release;
        }
        if (isVideoNode && p->DmaBufferSize && p->DmaBufferVirtualAddress && dma.VideoIbVa == 0ULL) {
            if ((p->DmaBufferSize & 3u) || p->DmaBufferSize / 4u > 0xFFFFFu ||
                (p->DmaBufferVirtualAddress & 3ULL) ||
                !QcdxValidUserGpuVaRangeEx(a, p->DmaBufferVirtualAddress, p->DmaBufferSize)) {
                diag0 = (uint32_t)p->DmaBufferVirtualAddress;
                diag1 = (uint32_t)(p->DmaBufferVirtualAddress >> 32);
                status = STATUS_INVALID_USER_BUFFER;
                QcdxReleaseMappings(&dma);
                goto fail_release;
            }
            dma.Operation = QcdxDmaVideoSubmit;
            dma.VideoRootPhysical = root;
            dma.VideoNode = node;
            dma.VideoIbVa = p->DmaBufferVirtualAddress;
            dma.VideoIbWords = p->DmaBufferSize / 4u;
        }
    } else if (p->DmaBufferSize && p->DmaBufferVirtualAddress) {
        if (!c->Virtual || !c->AddressSpace) {
            status = STATUS_INVALID_DEVICE_STATE;
            goto fail_release;
        }
        ULONGLONG root = (ULONGLONG)InterlockedCompareExchange64((volatile LONG64 *)&c->AddressSpace->Root, 0, 0);
        if (!root || (root & 4095ULL) || (root >> 44)) {
            status = STATUS_INVALID_DEVICE_STATE;
            goto fail_release;
        }
        if ((p->DmaBufferSize & 3u) || p->DmaBufferSize / 4u > 0xFFFFFu ||
            (p->DmaBufferVirtualAddress & 3ULL) ||
            !QcdxValidUserGpuVaRangeEx(a, p->DmaBufferVirtualAddress, p->DmaBufferSize)) {
            diag0 = (uint32_t)p->DmaBufferVirtualAddress;
            diag1 = (uint32_t)(p->DmaBufferVirtualAddress >> 32);
            status = STATUS_INVALID_USER_BUFFER;
            goto fail_release;
        }
        if (isVideoNode) {
            dma.Operation = QcdxDmaVideoSubmit;
            dma.VideoRootPhysical = root;
            dma.VideoNode = node;
            dma.VideoPayloadBytes = 0u;
            dma.VideoHeapPayload = NULL;
            dma.VideoIbVa = p->DmaBufferVirtualAddress;
            dma.VideoIbWords = p->DmaBufferSize / 4u;
        } else {
            dma.RootPhysical = root;
            dma.Operation = QcdxDmaVirtualIbs;
            dma.IbCount = 1u;
            dma.Ibs[0].Address = p->DmaBufferVirtualAddress;
            dma.Ibs[0].Words = p->DmaBufferSize / 4u;
        }
    } else {
        dma.Operation = QcdxDmaNop;
    }

    /* Fast path: DISPATCH_LEVEL direct submission to Adreno 830 CP RB0 with zero worker hop */
    if (a->EnableDirectSubmit && !c->Suspended &&
        node != QCT_VED_NODE_DECODE && node != QCT_VED_NODE_ENCODE &&
        (dma.Operation == QcdxDmaNop || (dma.Operation == QcdxDmaVirtualIbs && dma.IbCount > 0)) &&
        !InterlockedCompareExchange(&a->Stopping, 0, 0) &&
        !InterlockedCompareExchange(&a->Failed, 0, 0) &&
        !InterlockedCompareExchange(&a->PreemptPending, 0, 0) &&
        !InterlockedCompareExchange(&a->GmuSlumbered, 0, 0) &&
        !InterlockedCompareExchange(&a->Hardware.DisplayGated, 0, 0) &&
        !dma.FlushTlb && InterlockedCompareExchange(&a->PendingTlbFlush, 0, 0) == 0) {
        QCDX_PROCESS *proc = c->AddressSpace;
        LONG curMapGen = InterlockedCompareExchange(&a->KernelMapGen, 0, 0);
        LONG procMapGen = proc ? InterlockedCompareExchange(&proc->KernelMappedGen, 0, 0) : 0;
        KeMemoryBarrier();
        if (dma.Operation == QcdxDmaNop ||
            (proc && curMapGen && procMapGen == curMapGen && proc->KernelMappedRoot == dma.RootPhysical)) {
            KIRQL old;
            KeAcquireSpinLock(&a->QueueLock, &old);
            if (!a->Stopping && !a->Failed && !a->PreemptPending &&
                InterlockedCompareExchange(&a->PendingTlbFlush, 0, 0) == 0 &&
                IsListEmpty(&a->Pending) &&
                !InterlockedCompareExchange(&a->WorkerBusy, 0, 0) &&
                !IsListEmpty(&a->Free)) {
                ULONG ring = SelectRingForHwQueue(a, q, c, node, TRUE);
                if (a->RingIrq[ring].Write - a->RingIrq[ring].Read < RTL_NUMBER_OF(a->RingIrq[ring].Records)) {
                    PLIST_ENTRY entry = RemoveHeadList(&a->Free);
                    QCDX_JOB *job = CONTAINING_RECORD(entry, QCDX_JOB, Entry);
                    job->Dynamic = FALSE;
                    job->HardwareFence = 0;
                    job->Fence = 0u;
                    job->Node = node;
                    job->RingId = ring;
                    job->IrqTicket = 0;
                    job->HasIrqTicket = FALSE;
                    job->IsHwQueue = TRUE;
                    job->SchedLogTracked = FALSE;
                    job->HwQueue = q;
                    job->ProgressFenceCpuVa = progCpuVa;
                    job->ProgressFenceId = progFenceId;
                    RtlCopyMemory(&job->Dma, &dma,
                                  FIELD_OFFSET(QCDX_DMA, Ibs) + (SIZE_T)dma.IbCount * sizeof(GPU_IB));

                    NTSTATUS issued;
                    if (dma.Operation == QcdxDmaNop) {
                        InterlockedIncrement(&a->CpuBarriers);
                        issued = IssueDeferredFenceOrNop(a, job);
                        if (!NT_SUCCESS(issued)) InterlockedDecrement(&a->CpuBarriers);
                    } else {
                        a->LastIbVa = job->Dma.Ibs[0].Address;
                        a->LastIbRoot = job->Dma.RootPhysical;
                        a->LastIbWords = job->Dma.Ibs[0].Words;
                        a->LastIbCount = job->Dma.IbCount;
                        issued = IssueHardwareJob(a, job);
                    }
                    if (NT_SUCCESS(issued)) {
                        InsertTailList(&a->Inflight, &job->Entry);
                        KeReleaseSpinLock(&a->QueueLock, old);
                        if (a->Hardware.NrRings > 1u &&
                            (InterlockedCompareExchange(&a->Hardware.PreemptState, 0, 0) == GPU_PREEMPT_TRIGGERED ||
                             InterlockedCompareExchange(&a->Hardware.RingSwitchPending, 0, 0) != 0)) {
                            KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
                        }
                        InterlockedIncrement(&a->TraceSubmitCount);
                        InterlockedIncrement(&a->TraceHwQueueSubmitCount);
                        return STATUS_SUCCESS;
                    }
                    InsertHeadList(&a->Free, &job->Entry);
                }
            }
            KeReleaseSpinLock(&a->QueueLock, old);
        }
    }

    status = EnqueueJobEx(a, node, 0u, TRUE, q, progCpuVa, progFenceId, &dma);
    if (NT_SUCCESS(status)) {
        InterlockedIncrement(&a->TraceSubmitCount);
        InterlockedIncrement(&a->TraceHwQueueSubmitCount);
        return STATUS_SUCCESS;
    }

fail_release:
    QcdxReleaseMappings(&dma);
    InterlockedDecrement(&c->ActiveJobs);
    ExReleaseRundownProtection(&q->Jobs);
    ExReleaseRundownProtection(&c->Jobs);

fail_no_rundown:
    InterlockedIncrement(&a->TraceFaultCount);
    InterlockedExchange(&a->LastUserFaultStatus, status);
    QcdxTraceRecord(a, QCT_TRACE_SUBMIT_VIRT,
                    0xC0000000u | ((c ? (c->UmdApiType & 0xFFu) : 0u) << 8) | (node & 0xFFu),
                    diag0, diag1, status);
    if (progCpuVa) {
        QCDX_DMA nop = {0};
        nop.Operation = QcdxDmaNop;
        (VOID)EnqueueJobEx(a, node < QcdxActiveNodes(a) ? node : 0u, 0u, TRUE, NULL, progCpuVa, progFenceId, &nop);
    }
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxSetupPriorityBands(HANDLE adapter, const DXGKARG_SETUPPRIORITYBANDS *p) {
    if (!adapter || !p) return STATUS_INVALID_PARAMETER;
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxSetContextSchedulingProperties(HANDLE adapter, const DXGKARG_SETCONTEXTSCHEDULINGPROPERTIES *p) {
    if (!adapter || !p || !p->hContext) return STATUS_INVALID_PARAMETER;
    QCDX_CONTEXT *c = p->hContext;
    c->PriorityBand = (ULONG)p->priorityBand;
    c->InProcessPriority = p->inProcessPriority;
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxNotifyContextPriorityChange(HANDLE adapter,
                                                  const DXGKARG_NOTIFYCONTEXTPRIORITYCHANGE *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p || !p->hContext) return STATUS_INVALID_PARAMETER;
    QCDX_CONTEXT *c = p->hContext;
    if (c->Adapter != a) return STATUS_INVALID_HANDLE;

    ULONG prio = (p->SchedulingPriority < 0) ? 0u : (ULONG)p->SchedulingPriority;
    if (prio > 31u) prio = 31u;

    KIRQL old;
    KeAcquireSpinLock(&a->ContextLock, &old);
    c->Priority = prio;
    c->InProcessPriority = p->InProcessPriority;
    KeReleaseSpinLock(&a->ContextLock, old);
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxSuspendContext(HANDLE adapter, const DXGKARG_SUSPENDCONTEXT *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p || !p->hContext) return STATUS_INVALID_PARAMETER;
    QCDX_CONTEXT *c = p->hContext;
    if (c->Adapter != a) return STATUS_INVALID_HANDLE;

    KIRQL old;
    KeAcquireSpinLock(&a->ContextLock, &old);
    c->Suspended = TRUE;
    c->PendingSuspendFence = p->contextSuspendFence;
    if (InterlockedExchange(&c->SuspendPending, 1) == 0) {
        InterlockedIncrement(&a->SuspendPendingCount);
    }
    KeReleaseSpinLock(&a->ContextLock, old);

    KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxResumeContext(HANDLE adapter, const DXGKARG_RESUMECONTEXT *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p || !p->hContext) return STATUS_INVALID_PARAMETER;
    QCDX_CONTEXT *c = p->hContext;
    if (c->Adapter != a) return STATUS_INVALID_HANDLE;

    KIRQL old;
    KeAcquireSpinLock(&a->ContextLock, &old);
    c->Suspended = FALSE;
    KeReleaseSpinLock(&a->ContextLock, old);
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxSetSchedulingLogBuffer(HANDLE adapter, const DXGKARG_SETSCHEDULINGLOGBUFFER *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p || p->NodeOrdinal >= QcdxActiveNodes(a) || p->EngineOrdinal) {
        return STATUS_INVALID_PARAMETER;
    }
    ULONG node = p->NodeOrdinal;
    ULONGLONG ts = QcdxSchedLogTimestamp(a);
    BOOLEAN needIrq = FALSE;
    KIRQL old;
    KeAcquireSpinLock(&a->SchedLogLock, &old);
    if (!p->LogBufferCpuVa || !p->NumberOfEntries) {
        a->SchedLog[node].Buffer = NULL;
        a->SchedLog[node].NumberOfEntries = 0u;
        a->SchedLog[node].InterruptEntry = 0u;
        a->SchedLog[node].NextIndex = 0u;
        a->SchedLog[node].WraparoundCount = 0u;
    } else if (a->SchedLog[node].Buffer == p->LogBufferCpuVa &&
               a->SchedLog[node].NumberOfEntries == p->NumberOfEntries) {
        a->SchedLog[node].InterruptEntry = (p->InterruptEntry < p->NumberOfEntries)
                                           ? p->InterruptEntry : (p->NumberOfEntries - 1u);
    } else {
        a->SchedLog[node].Buffer = p->LogBufferCpuVa;
        a->SchedLog[node].NumberOfEntries = p->NumberOfEntries;
        a->SchedLog[node].InterruptEntry = (p->InterruptEntry < p->NumberOfEntries)
                                           ? p->InterruptEntry : (p->NumberOfEntries - 1u);
        a->SchedLog[node].NextIndex = p->LogBufferCpuVa->Header.FirstFreeEntryIndex % p->NumberOfEntries;
        a->SchedLog[node].WraparoundCount = p->LogBufferCpuVa->Header.WraparoundCount;
        a->SchedLog[node].LastGpuTs = 0ULL;
        if (a->SchedLog[node].ActiveCount > 0u && a->SchedLog[node].RunningContext != NULL) {
            QcdxSchedLogEmitLocked(a, node, ts, a->SchedLog[node].RunningContext,
                                   DXGK_SCHEDULING_LOG_CONTEXT_STATE_RUNNING, &needIrq);
        }
    }
    KeReleaseSpinLock(&a->SchedLogLock, old);
    if (needIrq) QcdxSchedLogRaiseInterrupt(a, node);
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxNotifyFocusPresent(HANDLE adapter) {
    if (!adapter) return STATUS_INVALID_PARAMETER;
    return STATUS_SUCCESS;
}

typedef struct {
    QCDX_ADAPTER *Adapter;
    QCDX_NATIVE_FENCE *Fence;
    BOOLEAN Insert;
    BOOLEAN ForceRescan;
} QCDX_NATIVE_FENCE_SYNC_CTX;

static BOOLEAN NativeFenceListSync(PVOID context) {
    QCDX_NATIVE_FENCE_SYNC_CTX *ctx = context;
    if (ctx->Insert) {
        InsertTailList(&ctx->Adapter->NativeFences, &ctx->Fence->Entry);
    } else {
        RemoveEntryList(&ctx->Fence->Entry);
        InitializeListHead(&ctx->Fence->Entry);
    }
    return TRUE;
}

static BOOLEAN NativeFenceNotifySync(PVOID context) {
    QCDX_NATIVE_FENCE_SYNC_CTX *ctx = context;
    NotifySignaledNativeFencesDirql(ctx->Adapter, ctx->ForceRescan);
    return TRUE;
}

typedef struct {
    QCDX_ADAPTER *Adapter;
    const DXGK_BUILDPAGINGBUFFER_NOTIFY_FENCE_RESIDENCY *Info;
} QCDX_NATIVE_FENCE_RESIDENCY_CTX;

static BOOLEAN NativeFenceResidencySync(PVOID context) {
    QCDX_NATIVE_FENCE_RESIDENCY_CTX *ctx = context;
    QCDX_ADAPTER *a = ctx->Adapter;
    const DXGK_BUILDPAGINGBUFFER_NOTIFY_FENCE_RESIDENCY *info = ctx->Info;
    if (!a || !info || !info->NumFences || !info->FenceResidencyInfo) return TRUE;

    for (UINT i = 0; i < info->NumFences; i++) {
        const DXGK_FENCE_RESIDENCY_INFO *ri = &info->FenceResidencyInfo[i];
        QCDX_NATIVE_FENCE *target = (QCDX_NATIVE_FENCE *)ri->hGlobalNativeFence;
        if (!target) continue;
        for (PLIST_ENTRY e = a->NativeFences.Flink; e != &a->NativeFences; e = e->Flink) {
            QCDX_NATIVE_FENCE *f = CONTAINING_RECORD(e, QCDX_NATIVE_FENCE, Entry);
            if (f == target && f->Magic == QCDX_NATIVE_FENCE_MAGIC && f->Active) {
                InterlockedExchangePointer((PVOID volatile *)&f->CurrentCpuVa,
                                           ri->CurrentValueKernelCpuVa);
                InterlockedExchangePointer((PVOID volatile *)&f->MonitoredCpuVa,
                                           ri->MonitoredValueKernelCpuVa);
                break;
            }
        }
    }
    if (a->NativeGpuFenceActive && !IsListEmpty(&a->NativeFences)) {
        NotifySignaledNativeFencesDirql(a, FALSE);
    }
    return TRUE;
}

NTSTATUS QcdxNotifyNativeFenceResidency(QCDX_ADAPTER *a,
                                        const DXGK_BUILDPAGINGBUFFER_NOTIFY_FENCE_RESIDENCY *info) {
    if (!a || !info) return STATUS_INVALID_PARAMETER;
    if (!info->NumFences) return STATUS_SUCCESS;
    if (!info->FenceResidencyInfo) return STATUS_INVALID_PARAMETER;

    QCDX_NATIVE_FENCE_RESIDENCY_CTX ctx = { a, info };
    if (a->Dxgk.DxgkCbSynchronizeExecution && a->Dxgk.DeviceHandle) {
        BOOLEAN result = FALSE;
        (VOID)a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle,
                                                 NativeFenceResidencySync, &ctx, 0, &result);
    } else {
        (VOID)NativeFenceResidencySync(&ctx);
    }
    return STATUS_SUCCESS;
}

VOID QcdxNativeFenceDpcNotify(QCDX_ADAPTER *a) {
    if (!a) return;
    KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
    if (a->NativeGpuFenceActive && !IsListEmpty(&a->NativeFences) &&
        a->Dxgk.DxgkCbSynchronizeExecution && a->Dxgk.DeviceHandle) {
        QCDX_NATIVE_FENCE_SYNC_CTX ctx = { a, NULL, FALSE, FALSE };
        BOOLEAN result = FALSE;
        (VOID)a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle,
                                                 NativeFenceNotifySync, &ctx, 0, &result);
    }
}

NTSTATUS APIENTRY QcdxCreateNativeFence(HANDLE adapter, DXGKARG_CREATENATIVEFENCE *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p) return STATUS_INVALID_PARAMETER;
    if (!a->NativeGpuFenceActive) return STATUS_NOT_SUPPORTED;

    QCDX_NATIVE_FENCE *f = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*f), QCDX_TAG);
    if (!f) return STATUS_INSUFFICIENT_RESOURCES;

    InitializeListHead(&f->Entry);
    f->Magic = QCDX_NATIVE_FENCE_MAGIC;
    f->Type = p->Type;
    f->Adapter = a;
    f->OsGlobalHandle = p->hGlobalNativeFence;
    f->CurrentValueSystemProcessGpuVa = p->CurrentValueSystemProcessGpuVa;
    f->MonitoredValueSystemProcessGpuVa = p->MonitoredValueSystemProcessGpuVa;
    f->CurrentCpuVa = NULL;
    f->MonitoredCpuVa = NULL;
    f->LastKnownCurrent = 0;
    f->MonitoredValue = -1LL;
    f->LastNotifiedMonitored = -1LL;
    f->RefCount = 1;
    f->Active = TRUE;

    QCDX_NATIVE_FENCE_SYNC_CTX ctx = { a, f, TRUE, FALSE };
    if (a->Dxgk.DxgkCbSynchronizeExecution && a->Dxgk.DeviceHandle) {
        BOOLEAN result = FALSE;
        (VOID)a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, NativeFenceListSync, &ctx, 0, &result);
    } else {
        InsertTailList(&a->NativeFences, &f->Entry);
    }

    p->hGlobalNativeFence = (HANDLE)f;
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxDestroyNativeFence(DXGKARG_DESTROYNATIVEFENCE *p) {
    if (!p || !p->hGlobalNativeFence) return STATUS_INVALID_PARAMETER;
    QCDX_NATIVE_FENCE *f = (QCDX_NATIVE_FENCE *)p->hGlobalNativeFence;
    if (f->Magic != QCDX_NATIVE_FENCE_MAGIC) return STATUS_INVALID_HANDLE;

    QCDX_ADAPTER *a = f->Adapter;
    f->Active = FALSE;
    if (a) {
        QCDX_NATIVE_FENCE_SYNC_CTX ctx = { a, f, FALSE, FALSE };
        if (a->Dxgk.DxgkCbSynchronizeExecution && a->Dxgk.DeviceHandle) {
            BOOLEAN result = FALSE;
            (VOID)a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, NativeFenceListSync, &ctx, 0, &result);
        } else {
            RemoveEntryList(&f->Entry);
        }
    }
    if (InterlockedDecrement(&f->RefCount) <= 0) {
        f->Magic = 0;
        ExFreePoolWithTag(f, QCDX_TAG);
    }
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxOpenNativeFence(HANDLE adapter, DXGKARG_OPENNATIVEFENCE *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p || !p->hGlobalNativeFence) return STATUS_INVALID_PARAMETER;
    if (!a->NativeGpuFenceActive) return STATUS_NOT_SUPPORTED;

    QCDX_NATIVE_FENCE *f = (QCDX_NATIVE_FENCE *)p->hGlobalNativeFence;
    if (f->Magic != QCDX_NATIVE_FENCE_MAGIC || f->Adapter != a || !f->Active) {
        return STATUS_INVALID_HANDLE;
    }

    QCDX_LOCAL_NATIVE_FENCE *lf = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*lf), QCDX_TAG);
    if (!lf) return STATUS_INSUFFICIENT_RESOURCES;

    lf->Magic = QCDX_LOCAL_NATIVE_FENCE_MAGIC;
    lf->Global = f;
    lf->OsLocalHandle = p->hLocalNativeFence;
    lf->DeviceHandle = p->hDevice;
    lf->CurrentValueGpuVa = p->CurrentValueGpuVa;
    lf->MonitoredValueGpuVa = p->MonitoredValueGpuVa;
    InterlockedIncrement(&f->RefCount);

    p->hLocalNativeFence = (HANDLE)lf;
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxCloseNativeFence(HANDLE adapter, DXGKARG_CLOSENATIVEFENCE *p) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !p || !p->hLocalNativeFence) return STATUS_INVALID_PARAMETER;

    QCDX_LOCAL_NATIVE_FENCE *lf = (QCDX_LOCAL_NATIVE_FENCE *)p->hLocalNativeFence;
    if (lf->Magic != QCDX_LOCAL_NATIVE_FENCE_MAGIC) return STATUS_INVALID_HANDLE;

    QCDX_NATIVE_FENCE *f = lf->Global;
    lf->Magic = 0;
    ExFreePoolWithTag(lf, QCDX_TAG);

    if (f && f->Magic == QCDX_NATIVE_FENCE_MAGIC && InterlockedDecrement(&f->RefCount) <= 0) {
        f->Magic = 0;
        ExFreePoolWithTag(f, QCDX_TAG);
    }
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxUpdateMonitoredValues(const DXGKARG_UPDATEMONITOREDVALUES *p) {
    if (!p) return STATUS_INVALID_PARAMETER;
    if (!p->NumFences) return STATUS_SUCCESS;
    if (!p->NativeFenceArray || !p->UpdatedValueArray) return STATUS_INVALID_PARAMETER;

    for (UINT i = 0; i < p->NumFences; i++) {
        QCDX_NATIVE_FENCE *f = (QCDX_NATIVE_FENCE *)p->NativeFenceArray[i];
        if (!f || f->Magic != QCDX_NATIVE_FENCE_MAGIC) continue;
        ULONGLONG val = p->UpdatedValueArray[i];
        if (p->MonitoredValueKernelCpuVa && p->MonitoredValueKernelCpuVa[i]) {
            InterlockedExchangePointer((PVOID volatile *)&f->MonitoredCpuVa,
                                       p->MonitoredValueKernelCpuVa[i]);
            InterlockedExchange64((volatile LONG64 *)p->MonitoredValueKernelCpuVa[i], (LONG64)val);
        }
        InterlockedExchange64(&f->MonitoredValue, (LONG64)val);
    }
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxUpdateCurrentValuesFromCpu(const DXGKARG_UPDATECURRENTVALUESFROMCPU *p) {
    if (!p) return STATUS_INVALID_PARAMETER;
    if (!p->NumFences) return STATUS_SUCCESS;
    if (!p->NativeFenceArray || !p->UpdatedValueArray) return STATUS_INVALID_PARAMETER;

    QCDX_ADAPTER *a = NULL;
    for (UINT i = 0; i < p->NumFences; i++) {
        QCDX_NATIVE_FENCE *f = (QCDX_NATIVE_FENCE *)p->NativeFenceArray[i];
        if (!f || f->Magic != QCDX_NATIVE_FENCE_MAGIC) continue;
        if (!a) a = f->Adapter;
        ULONGLONG val = p->UpdatedValueArray[i];
        if (p->CurrentValueKernelCpuVa && p->CurrentValueKernelCpuVa[i]) {
            InterlockedExchangePointer((PVOID volatile *)&f->CurrentCpuVa,
                                       p->CurrentValueKernelCpuVa[i]);
            if (!p->Flags.NotificationOnly) {
                InterlockedExchange64((volatile LONG64 *)p->CurrentValueKernelCpuVa[i], (LONG64)val);
            }
        }
        if (!p->Flags.NotificationOnly) {
            InterlockedExchange64(&f->LastKnownCurrent, (LONG64)val);
        }
    }

    if (a && a->NativeGpuFenceActive && a->Dxgk.DxgkCbSynchronizeExecution && a->Dxgk.DeviceHandle) {
        QCDX_NATIVE_FENCE_SYNC_CTX ctx = { a, NULL, FALSE, p->Flags.NotificationOnly || p->Flags.AlwaysSignaled };
        BOOLEAN result = FALSE;
        (VOID)a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, NativeFenceNotifySync, &ctx, 0, &result);
    }
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxSetNativeFenceLogBuffer(const DXGKARG_SETNATIVEFENCELOGBUFFER *p) {
    if (!p) return STATUS_INVALID_PARAMETER;
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxUpdateNativeFenceLogs(const DXGKARG_UPDATENATIVEFENCELOGS *p) {
    if (!p) return STATUS_INVALID_PARAMETER;
    return STATUS_SUCCESS;
}

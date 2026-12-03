#include "qcdx_adapter.h"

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

    ULONG offset = QCT_PRIVDATA_HEADER_SIZE;
    for (uint32_t bIdx = 0; bIdx < hdr->blockCount && offset < hdr->totalSize; bIdx++) {
        if (hdr->totalSize - offset < sizeof(qct_privdata_block_header_t)) {
            return STATUS_INVALID_PARAMETER;
        }
        const qct_privdata_block_header_t *blk = (const qct_privdata_block_header_t *)(buf + offset);
        if (blk->blockSize < sizeof(qct_privdata_block_header_t) ||
            blk->blockSize > hdr->totalSize - offset) {
            return STATUS_INVALID_PARAMETER;
        }

        if (blk->blockId == QCT_PRIVDATA_BLOCK_END) {
            break;
        } else if (blk->blockId == QCT_PRIVDATA_BLOCK_METADATA) {
            if (blk->blockSize < sizeof(qct_privdata_metadata_block_t)) {
                return STATUS_INVALID_PARAMETER;
            }
            const qct_privdata_metadata_block_t *meta = (const qct_privdata_metadata_block_t *)(buf + offset);
            if (meta->clientHint > 6u) return STATUS_INVALID_PARAMETER;
        } else if (blk->blockId == QCT_PRIVDATA_BLOCK_HWL) {
            ULONG inner = sizeof(qct_privdata_block_header_t);
            while (inner < blk->blockSize) {
                if (blk->blockSize - inner < sizeof(qct_privdata_block_header_t)) {
                    return STATUS_INVALID_PARAMETER;
                }
                const uint8_t *innerPtr = buf + offset + inner;
                const qct_privdata_block_header_t *iblk = (const qct_privdata_block_header_t *)innerPtr;
                if (iblk->blockSize < sizeof(qct_privdata_block_header_t) ||
                    iblk->blockSize > blk->blockSize - inner) {
                    return STATUS_INVALID_PARAMETER;
                }

                if (iblk->blockId == QCT_A8X_BLOCK_IB1_CHAINING) {
                    const ULONG hdrSz = (ULONG)FIELD_OFFSET(qct_a8x_ib1_chaining_block_t, entries);
                    if (iblk->blockSize < hdrSz) return STATUS_INVALID_PARAMETER;
                    const qct_a8x_ib1_chaining_block_t *chain = (const qct_a8x_ib1_chaining_block_t *)innerPtr;
                    ULONG maxEntries = (iblk->blockSize - hdrSz) / sizeof(qct_ib1_cmdbuf_entry_t);
                    if (chain->numCmdBuffers > maxEntries) return STATUS_INVALID_PARAMETER;

                    BOOLEAN containerPacked = (chain->flags & QCT_IB1_CHAIN_FLAG_PACKED_OFFSET) != 0;
                    for (uint32_t e = 0; e < chain->numCmdBuffers; e++) {
                        if (dma->IbCount >= QCDX_MAX_IBS) return STATUS_INSUFFICIENT_RESOURCES;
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
                        if (!words || words > 0xFFFFFu || (ibVa & 3ULL) ||
                            !QcdxValidUserGpuVaRange(ibVa, (ULONGLONG)words * 4ULL)) {
                            return STATUS_INVALID_USER_BUFFER;
                        }
                        dma->Ibs[dma->IbCount].Address = ibVa;
                        dma->Ibs[dma->IbCount].Words = words;
                        dma->IbCount++;
                    }
                } else if (iblk->blockId == QCT_A8X_BLOCK_TIMESTAMP) {
                    if (iblk->blockSize < sizeof(qct_a8x_timestamp_block_t)) {
                        return STATUS_INVALID_PARAMETER;
                    }
                    const qct_a8x_timestamp_block_t *ts = (const qct_a8x_timestamp_block_t *)innerPtr;
                    if (ts->timestampDataSize != QCT_A8X_TIMESTAMP_DATA_SIZE) {
                        return STATUS_INVALID_PARAMETER;
                    }
                    ULONGLONG tsVa = ((ULONGLONG)ts->timestampGpuVaHi << 32) | ts->timestampGpuVaLo;
                    if (tsVa) {
                        if ((tsVa & 7ULL) || !QcdxValidUserGpuVaRange(tsVa, QCT_A8X_TIMESTAMP_DATA_SIZE)) {
                            return STATUS_INVALID_USER_BUFFER;
                        }
                        dma->HasTimestampVa = TRUE;
                        dma->TimestampGpuVa = tsVa;
                    }
                } else if (iblk->blockId == QCT_A8X_BLOCK_TLB_FLUSH) {
                    if (iblk->blockSize < QCT_A8X_TLB_FLUSH_BLOCK_SIZE) {
                        return STATUS_INVALID_PARAMETER;
                    }
                    if (ctx->UmdApiType != QCT_A8X_TLB_FLUSH_ALLOWED_API) {
                        return STATUS_INVALID_PARAMETER;
                    }
                    dma->FlushTlb = TRUE;
                }

                inner += iblk->blockSize;
            }
        }

        offset += blk->blockSize;
    }

    dma->Operation = dma->IbCount ? QcdxDmaVirtualIbs : QcdxDmaNop;
    return STATUS_SUCCESS;
}

VOID QcdxFinishJob(QCDX_JOB *job, BOOLEAN signal) {
    UNREFERENCED_PARAMETER(signal);
    QcdxReleaseMappings(&job->Dma);
    QCDX_CONTEXT *c = job->Dma.Context;
    if (c) {
        ExReleaseRundownProtection(&c->Jobs);
        job->Dma.Context = NULL;
    }
}

VOID QcdxRecycleJob(QCDX_ADAPTER *a, QCDX_JOB *job) {
    if (!IsHardwareJob(&job->Dma)) InterlockedDecrement(&a->CpuBarriers);
    if (job->Dynamic) ExFreePoolWithTag(job, QCDX_TAG);
    else ExInterlockedInsertTailList(&a->Free, &job->Entry, &a->QueueLock);
}

BOOLEAN QcdxInterruptComplete(PVOID context) {
    QCDX_ADAPTER *a = context;
    if (!a->Hardware.Online || !a->Hardware.Memory.Cpu || a->Stopping || a->Failed) return TRUE;
    ULONGLONG completed = *(volatile ULONGLONG *)a->Hardware.Memory.Cpu;
    KeMemoryBarrier();
    while (a->IrqRead != a->IrqWrite) {
        KeMemoryBarrier();
        ULONG slot = a->IrqRead % RTL_NUMBER_OF(a->IrqRecords);
        if (a->IrqRecords[slot].HardwareFence > completed) break;

        DXGKARGCB_NOTIFY_INTERRUPT_DATA notification = {0};
        notification.InterruptType = DXGK_INTERRUPT_DMA_COMPLETED;
        notification.Flags.EvaluateLegacyMonitoredFences = 1;
        notification.DmaCompleted.SubmissionFenceId = a->IrqRecords[slot].Fence;
        notification.DmaCompleted.NodeOrdinal = a->IrqRecords[slot].Node;

        QcdxPublishFence(&a->Completed[a->IrqRecords[slot].Node], a->IrqRecords[slot].Fence);
        a->Dxgk.DxgkCbNotifyInterrupt(a->Dxgk.DeviceHandle, &notification);

        InterlockedIncrement((volatile LONG *)&a->IrqRead);
        InterlockedExchange(&a->SchedulerDpcPending, 1);
        a->Dxgk.DxgkCbQueueDpc(a->Dxgk.DeviceHandle);
    }
    return TRUE;
}

static BOOLEAN PollAtInterrupt(PVOID context) {
    QCDX_ADAPTER *a = context;
    QcdxInterruptComplete(a);
    return TRUE;
}

static VOID PollCompletion(QCDX_ADAPTER *a) {
    if (a->Stopping || a->Failed || a->IrqRead == a->IrqWrite) return;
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
    for (ULONG node = 0; node < QCDX_NODE_COUNT; node++) {
        snapshot->Boundaries[node] = A830FenceLatest(a->LastSubmitted[node], a->Completed[node]);
        a->LastSubmitted[node] = snapshot->Boundaries[node];
    }
    return TRUE;
}

VOID QcdxFreezeFences(QCDX_ADAPTER *a, ULONG boundaries[QCDX_NODE_COUNT]) {
    QCDX_FENCE_SNAPSHOT snapshot = {a, boundaries};
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    BOOLEAN result = FALSE;
    NTSTATUS status = a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, FreezeAtInterrupt, &snapshot, 0, &result);
    if (!NT_SUCCESS(status)) FreezeAtInterrupt(&snapshot);
    KeReleaseSpinLock(&a->QueueLock, old);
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
    if (!a->PreemptPending) return FALSE;
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    BOOLEAN ready = a->PreemptPending && IsListEmpty(&a->Pending) && IsListEmpty(&a->Inflight);
    if (ready) {
        for (*node = 0; *node < QCDX_NODE_COUNT; (*node)++) {
            if (a->PreemptPending & (1L << *node)) break;
        }
        *fence = a->Preemption[*node];
        InterlockedAnd(&a->PreemptPending, ~(1L << *node));
    }
    KeReleaseSpinLock(&a->QueueLock, old);
    return ready;
}

VOID QcdxRetire(QCDX_ADAPTER *a) {
    if (a->Failed && !a->Stopping) return;
    ULONGLONG completed = a->Hardware.Memory.Cpu ? *(volatile ULONGLONG *)a->Hardware.Memory.Cpu : 0;
    for (;;) {
        PLIST_ENTRY entry = ExInterlockedRemoveHeadList(&a->Inflight, &a->QueueLock);
        if (!entry) break;
        QCDX_JOB *job = CONTAINING_RECORD(entry, QCDX_JOB, Entry);
        if (!a->Stopping && !a->Failed &&
            (job->HardwareFence > completed || A830FenceAfter(job->Fence, a->Completed[job->Node]))) {
            ExInterlockedInsertHeadList(&a->Inflight, entry, &a->QueueLock);
            break;
        }
        QcdxFinishJob(job, TRUE);
        QcdxRecycleJob(a, job);
    }
}

QCDX_JOB *QcdxTakePending(QCDX_ADAPTER *a) {
    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    PLIST_ENTRY entry = (!a->Stopping && !a->Failed && !IsListEmpty(&a->Pending))
                        ? RemoveHeadList(&a->Pending) : NULL;
    KeReleaseSpinLock(&a->QueueLock, old);
    return entry ? CONTAINING_RECORD(entry, QCDX_JOB, Entry) : NULL;
}

static NTSTATUS IssueHardwareJob(QCDX_ADAPTER *a, QCDX_JOB *job) {
    if (a->IrqWrite - a->IrqRead >= RTL_NUMBER_OF(a->IrqRecords)) return STATUS_DEVICE_BUSY;
    if (job->Dma.FlushTlb) {
        NTSTATUS flushStatus = GpuFlushMappings(&a->Hardware, 0);
        if (!NT_SUCCESS(flushStatus)) return flushStatus;
    }
    /*
     * Note: GpuSubmitRootBatch currently emits CP_INDIRECT_BUFFER packets only;
     * dma->HasTimestampVa / dma->TimestampGpuVa is preserved on QCDX_DMA/QCDX_JOB
     * for pre/post CP_REG_TO_MEM emission during runtime bring-up without modifying gpu.c.
     */
    NTSTATUS status = GpuSubmitRootBatch(&a->Hardware, job->Dma.Ibs, job->Dma.IbCount,
                                         job->Dma.RootPhysical, (ULONGLONG)job->Dma.Context);
    if (!NT_SUCCESS(status)) return status;
    job->HardwareFence = a->Hardware.Submitted;

    ULONG slot = a->IrqWrite % RTL_NUMBER_OF(a->IrqRecords);
    a->IrqRecords[slot].HardwareFence = job->HardwareFence;
    a->IrqRecords[slot].Fence = job->Fence;
    a->IrqRecords[slot].Node = job->Node;
    a->IrqRecords[slot].Context = job->Dma.Context;
    KeMemoryBarrier();
    a->IrqWrite++;

    BOOLEAN result = FALSE;
    a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle, QcdxInterruptComplete, a, 0, &result);
    return STATUS_SUCCESS;
}

static NTSTATUS ExecuteCpuJob(QCDX_ADAPTER *a, QCDX_DMA *dma) {
    if (dma->Operation == QcdxDmaNop) return STATUS_SUCCESS;
    if (dma->Operation == QcdxDmaPresent) {
        return QcdxExecutePresent(a, dma);
    }
    if (dma->Operation == QcdxDmaSignalFence) {
        if (!dma->Destination || ((ULONG_PTR)dma->Destination & 7)) return STATUS_INVALID_PARAMETER;
        InterlockedExchange64((volatile LONG64 *)dma->Destination, (LONG64)dma->MonitoredFenceValue);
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
    return STATUS_INVALID_PARAMETER;
}

static PLARGE_INTEGER WorkerTimeout(QCDX_ADAPTER *a, ULONGLONG now, ULONGLONG nextVsync, PLARGE_INTEGER timeout) {
    BOOLEAN pending = FALSE;
    if (!a->Stopping && !a->Failed) {
        KIRQL old;
        KeAcquireSpinLock(&a->QueueLock, &old);
        pending = (a->IrqRead != a->IrqWrite) || !IsListEmpty(&a->Pending) ||
                  !IsListEmpty(&a->Inflight) || a->PreemptPending || a->CpuBarriers;
        KeReleaseSpinLock(&a->QueueLock, old);
    }
    ULONGLONG wait100ns = 0;
    if (pending) wait100ns = 100000ULL; /* 10 ms fallback poll */
    if (a->DisplayActive && a->VsyncEnabled && !a->Stopping) {
        ULONGLONG toVsync = (nextVsync > now) ? (nextVsync - now) : 10000ULL;
        if (!wait100ns || toVsync < wait100ns) wait100ns = toVsync;
    }
    if (!wait100ns) return NULL;
    timeout->QuadPart = -(LONGLONG)wait100ns;
    return timeout;
}

VOID QcdxWorker(PVOID context) {
    QCDX_ADAPTER *a = context;
    ULONGLONG vsyncPeriod = 166667ULL; /* 60 Hz */
    ULONGLONG nextVsync = KeQueryInterruptTime() + vsyncPeriod;
    for (;;) {
        ULONG hz = a->RefreshRate ? a->RefreshRate : 60u;
        vsyncPeriod = (10000000ULL + hz / 2u) / hz;
        ULONGLONG now = KeQueryInterruptTime();
        if (nextVsync > now + vsyncPeriod) nextVsync = now + vsyncPeriod;
        LARGE_INTEGER timeout;
        KeWaitForSingleObject(&a->Wake, Executive, KernelMode, FALSE,
                              WorkerTimeout(a, now, nextVsync, &timeout));

        PollCompletion(a);
        QcdxRetire(a);
        if (a->Stopping) break;

        LONG64 fault = InterlockedExchange64(&a->FaultFence, 0);
        if (fault) {
            LONG faultCode = a->Failed ? InterlockedCompareExchange(&a->Failed, 0, 0)
                                       : InterlockedExchange(&a->LastUserFaultStatus, 0);
            RtlZeroMemory(&a->Notify, sizeof(a->Notify));
            a->Notify.InterruptType = DXGK_INTERRUPT_DMA_PAGE_FAULTED;
            a->Notify.DmaPageFaulted.FaultedFenceId = (ULONG)fault;
            a->Notify.DmaPageFaulted.NodeOrdinal = (ULONG)((ULONGLONG)fault >> 32);
            a->Notify.DmaPageFaulted.PageFaultFlags = DXGK_PAGE_FAULT_ENGINE_RESET_REQUIRED;
            a->Notify.DmaPageFaulted.FaultErrorCode.IsDeviceSpecificCode = 1;
            a->Notify.DmaPageFaulted.FaultErrorCode.DeviceSpecificCode = (ULONG)faultCode & 0x7FFFFFFFu;
            SignalDxgk(a);
        }

        if (a->DisplayActive) {
            now = KeQueryInterruptTime();
            BOOLEAN tick = (a->VsyncEnabled != 0) && (now >= nextVsync);
            if (tick) nextVsync = now + vsyncPeriod;
            QcdxDisplayPumpScanout(a, tick);
        }

        InterlockedExchange(&a->WorkerBusy, 1);
        {
            KIRQL qOld;
            KeAcquireSpinLock(&a->QueueLock, &qOld);
            KeReleaseSpinLock(&a->QueueLock, qOld);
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
            if (gpuBusy && !IsHardwareJob(&job->Dma)) {
                ExInterlockedInsertHeadList(&a->Pending, entry, &a->QueueLock);
                break;
            }

            if (job->Dma.Operation == QcdxDmaVirtualIbs) {
                NTSTATUS copyStatus = QcdxCopyKernelMappings(a, job->Dma.RootPhysical);
                NTSTATUS issued = NT_SUCCESS(copyStatus) ? STATUS_SUCCESS : copyStatus;
                if (NT_SUCCESS(issued)) {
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
                InterlockedExchange(&a->Failed, issued);
                RtlZeroMemory(&a->Notify, sizeof(a->Notify));
                a->Notify.InterruptType = DXGK_INTERRUPT_DMA_PAGE_FAULTED;
                a->Notify.DmaPageFaulted.FaultedFenceId = job->Fence;
                a->Notify.DmaPageFaulted.NodeOrdinal = job->Node;
                a->Notify.DmaPageFaulted.FaultedPrimitiveAPISequenceNumber = MAXULONGLONG;
                a->Notify.DmaPageFaulted.FaultedPipelineStage = DXGK_RENDER_PIPELINE_STAGE_UNKNOWN;
                a->Notify.DmaPageFaulted.FaultedBindTableEntry = MAXULONG;
                a->Notify.DmaPageFaulted.PageFaultFlags = DXGK_PAGE_FAULT_ENGINE_RESET_REQUIRED;
                a->Notify.DmaPageFaulted.FaultErrorCode.IsDeviceSpecificCode = 1;
                a->Notify.DmaPageFaulted.FaultErrorCode.DeviceSpecificCode = (ULONG)issued & 0x7FFFFFFFu;
                SignalDxgk(a);
                QcdxFinishJob(job, TRUE);
                QcdxRecycleJob(a, job);
                break;
            }

            NTSTATUS status = ExecuteCpuJob(a, &job->Dma);
            if (!NT_SUCCESS(status)) {
                InterlockedExchange(&a->Failed, status);
                RtlZeroMemory(&a->Notify, sizeof(a->Notify));
                a->Notify.InterruptType = DXGK_INTERRUPT_DMA_PAGE_FAULTED;
                a->Notify.DmaPageFaulted.FaultedFenceId = job->Fence;
                a->Notify.DmaPageFaulted.NodeOrdinal = job->Node;
                a->Notify.DmaPageFaulted.FaultedPrimitiveAPISequenceNumber = MAXULONGLONG;
                a->Notify.DmaPageFaulted.FaultedPipelineStage = DXGK_RENDER_PIPELINE_STAGE_UNKNOWN;
                a->Notify.DmaPageFaulted.FaultedBindTableEntry = MAXULONG;
                a->Notify.DmaPageFaulted.PageFaultFlags = DXGK_PAGE_FAULT_ENGINE_RESET_REQUIRED;
                a->Notify.DmaPageFaulted.FaultErrorCode.IsDeviceSpecificCode = 1;
                a->Notify.DmaPageFaulted.FaultErrorCode.DeviceSpecificCode = (ULONG)status & 0x7FFFFFFFu;
                SignalDxgk(a);
                QcdxFinishJob(job, TRUE);
                QcdxRecycleJob(a, job);
                break;
            }

            QcdxPublishFence(&a->Completed[job->Node], job->Fence);
            RtlZeroMemory(&a->Notify, sizeof(a->Notify));
            a->Notify.InterruptType = DXGK_INTERRUPT_DMA_COMPLETED;
            a->Notify.DmaCompleted.SubmissionFenceId = job->Fence;
            a->Notify.DmaCompleted.NodeOrdinal = job->Node;
            SignalDxgk(a);
            QcdxFinishJob(job, TRUE);
            QcdxRecycleJob(a, job);
            if (a->Stopping || a->Failed) break;
        }
        InterlockedExchange(&a->WorkerBusy, 0);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

NTSTATUS APIENTRY QcdxRender(HANDLE context, DXGKARG_RENDER *p) {
    UNREFERENCED_PARAMETER(context);
    if (!p || p->MultipassOffset || p->PatchLocationListInSize) return STATUS_INVALID_PARAMETER;
    if (p->DmaBufferPrivateDataSize < sizeof(QCDX_DMA)) return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
    if (p->DmaSize < sizeof(ULONG)) return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
    QCDX_DMA *dma = p->pDmaBufferPrivateData;
    RtlZeroMemory(dma, sizeof(*dma));
    dma->Operation = QcdxDmaNop;
    *(PULONG)p->pDmaBuffer = 0;
    p->pDmaBuffer = (PUCHAR)p->pDmaBuffer + sizeof(ULONG);
    p->pDmaBufferPrivateData = (PUCHAR)p->pDmaBufferPrivateData + sizeof(*dma);
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxPatch(HANDLE adapter, const DXGKARG_PATCH *p) {
    UNREFERENCED_PARAMETER(adapter);
    if (!p) return STATUS_INVALID_PARAMETER;
    return STATUS_SUCCESS;
}

static NTSTATUS EnqueueJob(QCDX_ADAPTER *a, ULONG node, ULONG fenceId, const QCDX_DMA *dma) {
    PLIST_ENTRY entry = ExInterlockedRemoveHeadList(&a->Free, &a->QueueLock);
    QCDX_JOB *job = entry ? CONTAINING_RECORD(entry, QCDX_JOB, Entry)
                          : ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(QCDX_JOB), QCDX_TAG);
    if (!job) return STATUS_INSUFFICIENT_RESOURCES;

    job->Dynamic = !entry;
    job->HardwareFence = 0;
    job->Fence = fenceId;
    job->Node = node;
    job->Dma = *dma;

    if (!IsHardwareJob(&job->Dma)) InterlockedIncrement(&a->CpuBarriers);

    KIRQL old;
    KeAcquireSpinLock(&a->QueueLock, &old);
    InsertTailList(&a->Pending, &job->Entry);
    KeReleaseSpinLock(&a->QueueLock, old);

    KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxSubmitCommand(HANDLE adapter, const DXGKARG_SUBMITCOMMAND *p) {
    QCDX_ADAPTER *a = adapter;
    ULONG node = p->hContext ? ((QCDX_CONTEXT *)p->hContext)->Node : p->NodeOrdinal;

    KIRQL publish;
    KeAcquireSpinLock(&a->QueueLock, &publish);
    if (node < QCDX_NODE_COUNT) QcdxPublishFence(&a->LastSubmitted[node], p->SubmissionFenceId);
    KeReleaseSpinLock(&a->QueueLock, publish);

    /* Never return failing NTSTATUS from SubmitCommand (VidSch bugcheck 0x119). */
    NTSTATUS status = STATUS_INVALID_PARAMETER;
    if (p->EngineOrdinal || node >= QCDX_NODE_COUNT || p->DmaBufferPrivateDataSubmissionStartOffset ||
        p->DmaBufferPrivateDataSubmissionEndOffset != sizeof(QCDX_DMA) ||
        p->DmaBufferPrivateDataSize < sizeof(QCDX_DMA) || !p->pDmaBufferPrivateData) {
        goto fail;
    }

    if (p->Flags.NullRendering) {
        QcdxReleaseMappings((QCDX_DMA *)p->pDmaBufferPrivateData);
        QCDX_DMA nop = {0};
        nop.Operation = QcdxDmaNop;
        status = EnqueueJob(a, node, p->SubmissionFenceId, &nop);
        if (NT_SUCCESS(status)) return STATUS_SUCCESS;
        goto fail;
    }

    const QCDX_DMA *src = (const QCDX_DMA *)p->pDmaBufferPrivateData;
    status = EnqueueJob(a, node, p->SubmissionFenceId, src);
    if (NT_SUCCESS(status)) return STATUS_SUCCESS;

    QcdxReleaseMappings((QCDX_DMA *)p->pDmaBufferPrivateData);
fail:
    if (node < QCDX_NODE_COUNT) {
        InterlockedExchange64(&a->FaultFence, ((LONG64)node << 32) | p->SubmissionFenceId);
    }
    InterlockedExchange(&a->Failed, status);
    KeSetEvent(&a->Wake, 0, FALSE);
    return STATUS_SUCCESS;
}

NTSTATUS APIENTRY QcdxSubmitCommandVirtual(HANDLE adapter, const DXGKARG_SUBMITCOMMANDVIRTUAL *p) {
    QCDX_ADAPTER *a = adapter;
    QCDX_CONTEXT *c = p->hContext;
    ULONG node = c ? c->Node : p->NodeOrdinal;

    KIRQL publish;
    KeAcquireSpinLock(&a->QueueLock, &publish);
    if (node < QCDX_NODE_COUNT) QcdxPublishFence(&a->LastSubmitted[node], p->SubmissionFenceId);
    KeReleaseSpinLock(&a->QueueLock, publish);

    /* Never return failing NTSTATUS from SubmitCommandVirtual (VidSch bugcheck 0x119). */
    NTSTATUS status = STATUS_INVALID_PARAMETER;
    if (p->EngineOrdinal || node >= QCDX_NODE_COUNT) goto adapter_fail;

    if (p->Flags.Paging || (c && (c->System || (c->AddressSpace && c->AddressSpace->System)))) {
        if (!c || c->Adapter != a || p->DmaBufferPrivateDataSize < sizeof(QCDX_DMA) || !p->pDmaBufferPrivateData) {
            goto adapter_fail;
        }
        if (p->Flags.NullRendering) {
            QcdxReleaseMappings((QCDX_DMA *)p->pDmaBufferPrivateData);
            QCDX_DMA nop = {0};
            nop.Operation = QcdxDmaNop;
            status = EnqueueJob(a, node, p->SubmissionFenceId, &nop);
            if (NT_SUCCESS(status)) return STATUS_SUCCESS;
            goto adapter_fail;
        }
        const QCDX_DMA *dma = (const QCDX_DMA *)p->pDmaBufferPrivateData;
        if (dma->Operation != QcdxDmaNop && dma->Operation != QcdxDmaFill &&
            dma->Operation != QcdxDmaTransfer && dma->Operation != QcdxDmaPresent &&
            dma->Operation != QcdxDmaSignalFence) {
            QcdxReleaseMappings((QCDX_DMA *)p->pDmaBufferPrivateData);
            goto adapter_fail;
        }
        status = EnqueueJob(a, node, p->SubmissionFenceId, dma);
        if (NT_SUCCESS(status)) return STATUS_SUCCESS;
        QcdxReleaseMappings((QCDX_DMA *)p->pDmaBufferPrivateData);
        goto adapter_fail;
    }

    if (!c || c->Adapter != a) {
        status = STATUS_INVALID_HANDLE;
        goto user_fail;
    }
    if (InterlockedCompareExchange(&c->Faulted, 0, 0) || c->Closing) {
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

    if (p->Flags.NullRendering) {
        dma.Operation = QcdxDmaNop;
    } else if (p->pDmaBufferPrivateData && p->DmaBufferPrivateDataSize >= QCT_PRIVDATA_HEADER_SIZE) {
        status = ParsePrivDataSubmit(c, (const uint8_t *)p->pDmaBufferPrivateData, p->DmaBufferPrivateDataSize, &dma);
        if (!NT_SUCCESS(status)) goto user_fail;
    } else if (p->DmaBufferSize) {
        if ((p->DmaBufferSize & 3u) || p->DmaBufferSize / 4u > 0xFFFFFu ||
            (p->DmaBufferVirtualAddress & 3ULL) ||
            !QcdxValidUserGpuVaRange(p->DmaBufferVirtualAddress, p->DmaBufferSize)) {
            status = STATUS_INVALID_USER_BUFFER;
            goto user_fail;
        }
        dma.Operation = QcdxDmaVirtualIbs;
        dma.IbCount = 1;
        dma.Ibs[0].Address = p->DmaBufferVirtualAddress;
        dma.Ibs[0].Words = p->DmaBufferSize / 4u;
    } else {
        dma.Operation = QcdxDmaNop;
    }

    if (c->Closing || !ExAcquireRundownProtection(&c->Jobs)) {
        status = STATUS_DEVICE_REMOVED;
        goto user_fail;
    }
    dma.Context = c;

    status = EnqueueJob(a, node, p->SubmissionFenceId, &dma);
    if (NT_SUCCESS(status)) {
        InterlockedIncrement(&a->TraceSubmitCount);
        QcdxTraceRecord(a, QCT_TRACE_SUBMIT_VIRT, node, dma.IbCount, p->DmaBufferPrivateDataSize, STATUS_SUCCESS);
        return STATUS_SUCCESS;
    }

    ExReleaseRundownProtection(&c->Jobs);
adapter_fail:
    QcdxTraceRecord(a, QCT_TRACE_SUBMIT_VIRT, node, p->DmaBufferPrivateDataSize, 1u, status);
    if (node < QCDX_NODE_COUNT) {
        InterlockedExchange64(&a->FaultFence, ((LONG64)node << 32) | p->SubmissionFenceId);
    }
    InterlockedExchange(&a->Failed, status);
    KeSetEvent(&a->Wake, 0, FALSE);
    return STATUS_SUCCESS;

user_fail:
    QcdxTraceRecord(a, QCT_TRACE_SUBMIT_VIRT, node, p->DmaBufferPrivateDataSize, 2u, status);
    if (c && c->Adapter == a) InterlockedExchange(&c->Faulted, 1);
    InterlockedExchange(&a->LastUserFaultStatus, status);
    if (node < QCDX_NODE_COUNT) {
        InterlockedExchange64(&a->FaultFence, ((LONG64)node << 32) | p->SubmissionFenceId);
    }
    KeSetEvent(&a->Wake, 0, FALSE);
    return STATUS_SUCCESS;
}

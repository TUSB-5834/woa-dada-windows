#include "qcdx_adapter.h"
#include "qcdx_iris_vpu.h"
#include "../regs.h"
#include "../../platform/lock.h"

BOOLEAN QcdxIsEscapeSupported(const QCDX_ADAPTER *a, uint32_t escapeCode) {
    switch (escapeCode) {
    case QCT_ESCAPE_GET_SUPPORTED_ESC:
    case QCT_ESCAPE_GET_ENGINE_VA_RESERVATION:
    case QCT_ESCAPE_GET_SECUREMEM_IN_USE:
    case QCT_ESCAPE_DADA_DUMP_TRACE:
    case QCT_ESCAPE_DADA_DPU_INFO:
    case QCT_ESCAPE_DADA_THERMAL_INFO:
    case QCT_ESCAPE_DADA_SCHED_STATS:
    case QCT_ESCAPE_DADA_PREEMPT_STATS:
    case QCT_ESCAPE_DADA_IRIS_INFO:
    case QCT_ESCAPE_DADA_VDISP_CTL:
    case QCT_ESCAPE_GFX_NULL_0:
    case QCT_ESCAPE_GFX_NULL_1:
    case QCT_ESCAPE_PERFCOUNTER_SELECT:
    case QCT_ESCAPE_PERFCOUNTER_DESELECT:
    case QCT_ESCAPE_PERFCOUNTER_READ:
    case QCT_ESCAPE_READ_CALIBRATED_TIMESTAMPS:
    case QCT_ESCAPE_GET_GPU_STATIC_INFO:
    case QCT_ESCAPE_GET_GPU_FREQUENCY:
    case QCT_ESCAPE_GET_GPU_FREQUENCY_INFO:
    case QCT_ESCAPE_GET_GPU_POWER_INFO:
    case QCT_ESCAPE_GET_GPU_STATIC_INFO_V2:
        return TRUE;
    case QCT_ESCAPE_PRESENTINFO2:
    case QCT_ESCAPE_DISPLIB_2:
        return (a && a->DisplayActive) ? TRUE : FALSE;
    case QCT_ESCAPE_PERFCOUNTER_MULTISELECT:
    case QCT_ESCAPE_PERFCOUNTER_MULTIDESELECT:
    case QCT_ESCAPE_POWERSTATE_GET_NUM_STATES:
    case QCT_ESCAPE_POWERSTATE_GET_STATE_DESC:
    case QCT_ESCAPE_POWERSTATE_BEGINREGION:
    case QCT_ESCAPE_POWERSTATE_ENDREGION:
        return (a && a->EnableGgpmCounters != 0u) ? TRUE : FALSE;
    default:
        return (QcdxIrisIsVedEscapeSupportedPure(a ? a->EnableIrisVpu : 0u, escapeCode) != 0)
               ? TRUE : FALSE;
    }
}

static VOID QcdxGetPerfTable(const QCDX_ADAPTER *a, ULONG *freqKhz, ULONG *bw, ULONG *countOut,
                             ULONG *minKhzOut, ULONG *maxKhzOut, ULONG *curKhzOut) {
    ULONG count = 0;
    if (a->Hardware.PerfCount > 1) {
        for (ULONG i = 1; i < a->Hardware.PerfCount && count < GPU_PERF_LEVELS; i++) {
            if (a->Hardware.PerfKhz[i]) {
                freqKhz[count] = a->Hardware.PerfKhz[i];
                bw[count] = a->Hardware.PerfBw[i];
                count++;
            }
        }
    }
    if (!count) {
        freqKhz[0] = 1100000u;
        bw[0] = 0u;
        count = 1;
    }
    ULONG minKhz = freqKhz[0];
    ULONG maxKhz = freqKhz[count - 1];
    if (a->Hardware.MaxKhz && a->Hardware.MaxKhz < maxKhz) maxKhz = a->Hardware.MaxKhz;
    ULONG idx = a->Hardware.PerfIndex;
    ULONG curKhz = (idx > 0 && idx < a->Hardware.PerfCount && a->Hardware.PerfKhz[idx])
                 ? a->Hardware.PerfKhz[idx]
                 : maxKhz;
    *countOut = count;
    *minKhzOut = minKhz;
    *maxKhzOut = maxKhz;
    *curKhzOut = curKhz;
}

static NTSTATUS QcdxHandleMiniportEscape(QCDX_ADAPTER *a, PVOID buf, ULONG size, qct_escape_header_t *hdr) {
    switch (hdr->escapeCode) {
    case QCT_ESCAPE_DADA_DUMP_TRACE: {
        if (size < sizeof(qct_escape_dada_dump_trace_t)) return STATUS_SUCCESS;
        qct_escape_dada_dump_trace_t *dump = (qct_escape_dada_dump_trace_t *)buf;
        ULONG total = (ULONG)InterlockedCompareExchange(&a->TraceSeq, 0, 0);
        ULONG count = min(total, (ULONG)QCT_DADA_TRACE_CAPACITY);
        dump->totalEvents = total;
        dump->returnedCount = count;
        dump->queryCount = (uint32_t)InterlockedCompareExchange(&a->TraceQueryCount, 0, 0);
        dump->escapeCount = (uint32_t)InterlockedCompareExchange(&a->TraceEscapeCount, 0, 0);
        dump->allocCount = (uint32_t)InterlockedCompareExchange(&a->TraceAllocCount, 0, 0);
        dump->ctxCount = (uint32_t)InterlockedCompareExchange(&a->TraceCtxCount, 0, 0);
        dump->submitCount = (uint32_t)InterlockedCompareExchange(&a->TraceSubmitCount, 0, 0);
        dump->faultCount = (uint32_t)InterlockedCompareExchange(&a->TraceFaultCount, 0, 0);
        dump->activeChipRevId = a->ChipRevIdOverride ? a->ChipRevIdOverride : QCT_REVID_ADRENO_830_R1;
        dump->gpuOnline = a->Hardware.Online ? 1u : 0u;
        dump->lastFailedStatus = (int32_t)InterlockedCompareExchange(&a->Failed, 0, 0);
        dump->gpuFaultStatus = (uint32_t)a->Hardware.Fault;
        RtlZeroMemory(dump->entries, sizeof(dump->entries));
        ULONG startSeq = (total > count) ? (total - count) : 0u;
        for (ULONG i = 0; i < count; i++) {
            ULONG slot = (startSeq + i) % QCT_DADA_TRACE_CAPACITY;
            dump->entries[i] = a->TraceRing[slot];
        }
        hdr->status = 0u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_DADA_DPU_INFO: {
        if (size < sizeof(qct_escape_dada_dpu_info_t)) return STATUS_SUCCESS;
        qct_escape_dada_dpu_info_t *info = (qct_escape_dada_dpu_info_t *)buf;
        RtlZeroMemory((uint8_t *)info + sizeof(qct_escape_header_t),
                      sizeof(*info) - sizeof(qct_escape_header_t));
        QcdxDpuFillInfo(a, info);
        hdr->status = 0u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_DADA_THERMAL_INFO: {
        if (size < sizeof(qct_escape_dada_thermal_info_t)) return STATUS_SUCCESS;
        qct_escape_dada_thermal_info_t *t = (qct_escape_dada_thermal_info_t *)buf;
        RtlZeroMemory((uint8_t *)t + sizeof(qct_escape_header_t),
                      sizeof(*t) - sizeof(qct_escape_header_t));
        LONG gpuT = a->Hardware.Thermal ? GpuTemperature(&a->Hardware) : MINLONG;
        LONG perfT = MINLONG, primeT = MINLONG;
        LONG cpuT = GpuCpuTemperature(&a->Hardware, &perfT, &primeT);
        t->gpuTempDeciC = (int32_t)gpuT;
        t->cpuTempDeciC = (int32_t)cpuT;
        t->cpuPerfTempDeciC = (int32_t)perfT;
        t->cpuPrimeTempDeciC = (int32_t)primeT;
        t->gpuUtilPct = (uint32_t)a->Hardware.GpuUtilPct;
        t->coolingBand = (uint32_t)a->Hardware.CoolingBand;
        t->llccStatus = (uint32_t)a->Hardware.LlccStatus |
                        (a->Hardware.HtwLlccActive ? 0x08u : 0u) |
                        (a->EnableGpuLlccPte ? 0x10u : 0u) |
                        (a->EnableContig64kPte ? 0x20u : 0u);
        t->llccHwInfo = (uint32_t)a->Hardware.LlccHwInfo;
        BOOLEAN gmuAwake = (a->Hardware.Online &&
                            InterlockedCompareExchange(&a->GmuSlumbered, 0, 0) == 0);
        t->clxStatus = (uint32_t)a->Hardware.ClxStatus |
                       (a->Hardware.IfpcArmed ? 0x08u : 0u) |
                       (a->Hardware.IfpcActive ? 0x10u : 0u) |
                       ((gmuAwake && GpuGxIsOn(&a->Hardware)) ? 0x20u : 0u) |
                       (InterlockedCompareExchange(&a->GmuSlumbered, 0, 0) ? 0x40u : 0u) |
                       (InterlockedCompareExchange(&a->Hardware.StandbyBwZero, 0, 0) ? 0x80u : 0u) |
                       (((uint32_t)a->GmuSlumberEnters & 0xFFu) << 8) |
                       (((uint32_t)a->GmuSlumberExits & 0xFFu) << 16);
        t->perfIndex = (uint32_t)a->Hardware.PerfIndex;
        t->perfCount = (uint32_t)a->Hardware.PerfCount;
        hdr->status = 0u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_DADA_SCHED_STATS: {
        if (size < sizeof(qct_escape_dada_sched_stats_t)) return STATUS_SUCCESS;
        qct_escape_dada_sched_stats_t *s = (qct_escape_dada_sched_stats_t *)buf;
        s->subSameCtx = (uint32_t)InterlockedCompareExchange(&a->Hardware.SubSameCtx, 0, 0);
        s->subSwitchedSameProc = (uint32_t)InterlockedCompareExchange(&a->Hardware.SubSwitchedSameProc, 0, 0);
        s->subChangedProc = (uint32_t)InterlockedCompareExchange(&a->Hardware.SubChangedProc, 0, 0);
        s->unmapDrainCnt = (uint32_t)InterlockedCompareExchange(&a->SchedUnmapDrainCnt, 0, 0);
        s->tlbFlushCnt = (uint32_t)InterlockedCompareExchange(&a->SchedTlbFlushCnt, 0, 0);
        s->cpuBarrierStallCnt = (uint32_t)InterlockedCompareExchange(&a->SchedCpuBarrierStallCnt, 0, 0);
        s->updatePtCnt = (uint32_t)InterlockedCompareExchange(&a->SchedUpdatePtCnt, 0, 0);
        s->updatePtReplaceCnt = (uint32_t)InterlockedCompareExchange(&a->SchedUpdatePtReplaceCnt, 0, 0);
        if (size >= sizeof(qct_escape_dada_sched_stats_t) + 24u) {
            uint32_t *ext = (uint32_t *)((PUCHAR)buf + sizeof(qct_escape_dada_sched_stats_t));
            ext[0] = (uint32_t)InterlockedCompareExchange(&a->SchedResetCnt, 0, 0);
            ext[1] = (uint32_t)a->LastResetKindNode;
            ext[2] = (uint32_t)a->LastResetRingMask;
            ext[3] = (uint32_t)a->LastResetQueues;
            ext[4] = (uint32_t)InterlockedCompareExchange(&a->SchedFenceRegressCnt, 0, 0);
            ext[5] = (uint32_t)a->LastResetFlags;
            if (size >= sizeof(qct_escape_dada_sched_stats_t) + 48u) {
                ext[6]  = (uint32_t)InterlockedCompareExchange(&a->SchedCopyPtCnt, 0, 0);
                ext[7]  = (uint32_t)InterlockedCompareExchange(&a->SchedCopyPtEntries, 0, 0);
                ext[8]  = (uint32_t)InterlockedCompareExchange(&a->SchedZeroPteCnt, 0, 0);
                ext[9]  = (uint32_t)InterlockedCompareExchange(&a->SchedValAllocPropCnt, 0, 0);
                ext[10] = (uint32_t)InterlockedCompareExchange(&a->EscapePresentDurCnt, 0, 0);
                ext[11] = (uint32_t)InterlockedCompareExchange(&a->EscapePresentInfo2Cnt, 0, 0);
                if (size >= sizeof(qct_escape_dada_sched_stats_t) + 80u) {
                    ext[12] = (uint32_t)a->Hardware.SmmuIdr0;
                    ext[13] = (uint32_t)a->Hardware.SmmuIdr1;
                    ext[14] = (uint32_t)a->Hardware.SmmuIdr2;
                    ext[15] = (uint32_t)a->Hardware.SmmuTcr;
                    ext[16] = (uint32_t)a->Hardware.SmmuActlrOrig;
                    ext[17] = (uint32_t)((a->Hardware.CoherentHtwActive & 0xFFu) |
                                         ((a->SkipPtCacheFlush & 0xFFu) << 8) |
                                         ((a->PtCacheLineBytes & 0xFFFFu) << 16));
                    ext[18] = (uint32_t)InterlockedCompareExchange(&a->SchedPtFlushSkipCnt, 0, 0);
                    ext[19] = (uint32_t)InterlockedCompareExchange(&a->SchedPtFlushLinesCnt, 0, 0);
                    if (size >= sizeof(qct_escape_dada_sched_stats_t) + 96u) {
                        BOOLEAN cxUp = (a->Hardware.Powered && a->Hardware.Registers && a->Hardware.Stage >= 4);
                        ext[20] = cxUp ? (uint32_t)Gr(&a->Hardware, REG_A6XX_GMU_POWER_COUNTER_XOCLK_4_L)
                                       : (uint32_t)InterlockedCompareExchange(&a->Hardware.IfpcCount, 0, 0);
                        ext[21] = cxUp ? (uint32_t)Gr(&a->Hardware, REG_A8XX_GMU_GX_PWR_STATUS)
                                       : 0xFFFFFFFFu;
                        ext[22] = (uint32_t)InterlockedCompareExchange(&a->Hardware.IfpcFencedRetries, 0, 0);
                        ext[23] = (uint32_t)InterlockedCompareExchange(&a->Hardware.IfpcFencedTimeouts, 0, 0);
                        if (size >= sizeof(qct_escape_dada_sched_stats_t) + 112u) {
                            ext[24] = (uint32_t)InterlockedCompareExchange(&a->Hardware.IfpcFenceErrCount, 0, 0);
                            ext[25] = (uint32_t)InterlockedCompareExchange(&a->Hardware.IfpcAhbBusErrCount, 0, 0);
                            ext[26] = cxUp ? (uint32_t)Gr(&a->Hardware, REG_A8XX_GMU_PWR_COL_STATE) : 0xFFFFFFFFu;
                            ext[27] = cxUp ? (uint32_t)Gr(&a->Hardware, REG_A6XX_GMU_AO_AHB_FENCE_CTRL) : 0xFFFFFFFFu;
                            if (size >= sizeof(qct_escape_dada_sched_stats_t) + 116u) {
                                ext[28] = (uint32_t)((a->Hardware.EnableSmartDvfs & 0xFFu) |
                                                     ((a->Hardware.CpuAssistBand & 0xFFu) << 8) |
                                                     ((a->Hardware.SmoothUtilPct & 0xFFu) << 16) |
                                                     ((a->Hardware.SmartDvfsTargetPct & 0xFFu) << 24));
                                if (size >= sizeof(qct_escape_dada_sched_stats_t) + 148u) {
                                    ext[29] = cxUp ? (uint32_t)Gr(&a->Hardware, REG_A8XX_GMU_PWR_COL_KEEPALIVE) : 0xFFFFFFFFu;
                                    ext[30] = cxUp ? (uint32_t)Gr(&a->Hardware, REG_A8XX_GMU_PWR_COL_PREEMPT_KEEPALIVE) : 0xFFFFFFFFu;
                                    ext[31] = cxUp ? (uint32_t)Gr(&a->Hardware, REG_A6XX_GMU_HOST2GMU_INTR_RAW_STATUS) : 0xFFFFFFFFu;
                                    ext[32] = cxUp ? (uint32_t)Gr(&a->Hardware, REG_A6XX_GMU_GMU2HOST_INTR_INFO) : 0xFFFFFFFFu;
                                    ext[33] = a->Hardware.PwrupReglist.Cpu
                                              ? ((const uint32_t *)a->Hardware.PwrupReglist.Cpu)[3]
                                              : 0u;
                                    ext[34] = (uint32_t)((a->Hardware.IfpcGpuOobRef & 0xFFu) |
                                                         ((a->Hardware.IfpcBootOobHeld & 0xFFu) << 8) |
                                                         ((a->Hardware.EnableIfpc & 0xFFu) << 16) |
                                                         ((a->Hardware.IfpcActive & 0xFFu) << 24));
                                    ext[35] = cxUp ? (uint32_t)Gr(&a->Hardware, REG_A6XX_GMU_AO_RBBM_INT_UNMASKED_STATUS) : 0xFFFFFFFFu;
                                    BOOLEAN gxSafe = cxUp && a->Hardware.Stage >= 6 &&
                                                     !a->Hardware.IfpcActive &&
                                                     GpuGxIsOn(&a->Hardware) &&
                                                     ((Gr(&a->Hardware, REG_A6XX_GMU_AO_AHB_FENCE_CTRL) & 3u) == 0u);
                                    ext[36] = gxSafe ? (uint32_t)Gr(&a->Hardware, 0x0012u) : 0xDEAD0000u;
                                    if (size >= sizeof(qct_escape_dada_sched_stats_t) + 156u) {
                                        ext[37] = (uint32_t)a->Hardware.LastFenceStatus;
                                        ext[38] = cxUp ? (uint32_t)Gr(&a->Hardware, REG_A6XX_GMU_AHB_FENCE_RANGE_0) : 0xFFFFFFFFu;
                                    }
                                    if (size >= sizeof(qct_escape_dada_sched_stats_t) + 172u) {
                                        ext[39] = (uint32_t)InterlockedCompareExchange(&a->Hardware.RbbmIrqCount, 0, 0);
                                        ext[40] = (uint32_t)a->Hardware.RbbmIntMask;
                                        ext[41] = (uint32_t)InterlockedCompareExchange(&a->Hardware.RbbmErrMaskCount, 0, 0);
                                        ext[42] = gxSafe ? (uint32_t)Gr(&a->Hardware, REG_A8XX_RBBM_INT_0_MASK) : 0xDEAD0000u;
                                    }
                                    if (size >= sizeof(qct_escape_dada_sched_stats_t) + 180u) {
                                        ext[43] = (uint32_t)InterlockedCompareExchange(&a->Hardware.IsrEntryCount, 0, 0);
                                        ext[44] = gxSafe ? (uint32_t)Gr(&a->Hardware, REG_A8XX_RBBM_INT_0_STATUS) : 0xDEAD0000u;
                                    }
                                    if (size >= sizeof(qct_escape_dada_sched_stats_t) + 184u) {
                                        ext[45] = (uint32_t)InterlockedCompareExchange(&a->FenceWatchdogHits, 0, 0);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        hdr->status = 0u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_DADA_PREEMPT_STATS: {
        if (size < sizeof(qct_escape_dada_preempt_stats_t)) return STATUS_SUCCESS;
        qct_escape_dada_preempt_stats_t *p = (qct_escape_dada_preempt_stats_t *)buf;
        p->enableMultiRing = a->Hardware.EnableMultiRing;
        p->nrRings = a->Hardware.NrRings ? a->Hardware.NrRings : 1u;
        p->preemptLevel = a->Hardware.PreemptLevel;
        p->curRing = a->Hardware.CurRing;
        p->preemptState = (uint32_t)InterlockedCompareExchange(&a->Hardware.PreemptState, 0, 0);
        if (a->Hardware.EnableMultiRing && (a->Hardware.PreemptLevel == 1u || a->Hardware.PreemptLevel == 2u)) {
            p->gfxPreemptGranularity = (uint32_t)D3DKMDT_GRAPHICS_PREEMPTION_PRIMITIVE_BOUNDARY;
            p->computePreemptGranularity = (uint32_t)D3DKMDT_COMPUTE_PREEMPTION_DISPATCH_BOUNDARY;
        } else if (a->Hardware.EnableMultiRing && a->Hardware.PreemptLevel == 3u) {
            p->gfxPreemptGranularity = (uint32_t)D3DKMDT_GRAPHICS_PREEMPTION_DMA_BUFFER_BOUNDARY;
            p->computePreemptGranularity = (uint32_t)D3DKMDT_COMPUTE_PREEMPTION_DISPATCH_BOUNDARY;
        } else {
            p->gfxPreemptGranularity = (uint32_t)D3DKMDT_GRAPHICS_PREEMPTION_DMA_BUFFER_BOUNDARY;
            p->computePreemptGranularity = (uint32_t)D3DKMDT_COMPUTE_PREEMPTION_DMA_BUFFER_BOUNDARY;
        }
        p->preemptTimeoutMs = a->Hardware.PreemptTimeoutMs;
        for (ULONG r = 0u; r < GPU_MAX_RINGS; r++) {
            p->ringSubmitCount[r] = (uint64_t)InterlockedCompareExchange64(&a->Hardware.Rings[r].SubmitCount, 0, 0);
            p->ringCompletedFence[r] = GpuRingCompletedFence(&a->Hardware, r);
        }
        p->preemptTriggerCount = (uint64_t)InterlockedCompareExchange64(&a->Hardware.PreemptTriggerCount, 0, 0);
        p->preemptCompleteCount = (uint64_t)InterlockedCompareExchange64(&a->Hardware.PreemptCompleteCount, 0, 0);
        p->preemptFaultCount = (uint64_t)InterlockedCompareExchange64(&a->Hardware.PreemptFaultCount, 0, 0);
        p->preemptTimeoutCount = (uint64_t)InterlockedCompareExchange64(&a->Hardware.PreemptTimeoutCount, 0, 0);
        p->preemptTotalUs = (uint64_t)InterlockedCompareExchange64(&a->Hardware.PreemptTotal100ns, 0, 0) / 10ULL;
        p->preemptMaxUs = (uint64_t)InterlockedCompareExchange64(&a->Hardware.PreemptMax100ns, 0, 0) / 10ULL;
        p->lastPreemptUs = (uint64_t)InterlockedCompareExchange64(&a->Hardware.LastPreempt100ns, 0, 0) / 10ULL;
        p->reserved = ((uint64_t)a->Hardware.PreemptLastTimeoutRbbm << 32) |
                      ((uint64_t)(a->Hardware.PreemptLastTimeoutLevelSt & 0xFFFFu) << 16) |
                      (uint64_t)(a->Hardware.PreemptLastTimeoutCntl & 0xFFFFu);
        hdr->status = 0u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_DADA_IRIS_INFO: {
        if (size < sizeof(qct_escape_dada_iris_info_t)) return STATUS_SUCCESS;
        qct_escape_dada_iris_info_t *iris = (qct_escape_dada_iris_info_t *)buf;
        (VOID)QcdxIrisHandleInfoEscape(a, iris);
        hdr->status = 0u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_DADA_VDISP_CTL: {
        if (size < sizeof(qct_escape_dada_vdisp_ctl_t)) return STATUS_SUCCESS;
        qct_escape_dada_vdisp_ctl_t *ctl = (qct_escape_dada_vdisp_ctl_t *)buf;
        NTSTATUS vst = QcdxDisplayHandleVirtCtlEscape(a, ctl);
        hdr->status = NT_SUCCESS(vst) ? 0u : 1u;
        return STATUS_SUCCESS;
    }

    case 0x0000DD99u: {
        /* Diagnostic desktop GMU Slumber (GpuStop -> optional hold -> GpuStart) round-trip test.
         * Payload after qct_escape_header_t: uint32_t w[16]
         *   in:  w[0] = op (1 = GpuStop->GpuStart, 2 = GpuStop + hold w[1] ms + GpuStart)
         *        w[1] = holdMs (capped at 5000 ms)
         *   out: w[2] = stopStage, w[3] = cxGdscAfterStop, w[4] = startStatus,
         *        w[5] = startStage, w[6] = gpuFault, w[7] = onlineAfter,
         *        w[8] = nrRingsAfter, w[9] = mapStatus, w[10] = elapsedUs */
        if (size < sizeof(qct_escape_header_t) + 64u) return STATUS_SUCCESS;
        uint32_t *w = (uint32_t *)((uint8_t *)buf + sizeof(qct_escape_header_t));
        uint32_t op = w[0];
        uint32_t holdMs = (op == 2u) ? (w[1] > 5000u ? 5000u : w[1]) : 0u;
        if (op != 1u && op != 2u) {
            hdr->status = 1u;
            return STATUS_SUCCESS;
        }
        ULONGLONG t0 = KeQueryInterruptTime();
        InterlockedExchange(&a->Hardware.DisplayGated, 1);
        InterlockedExchange(&a->GmuSlumbered, 1);
        QcdxWaitGpuIdleForUnmap(a);
        /* Wait briefly for QcdxWorker to become idle */
        for (ULONG wt = 0u; wt < 50u && InterlockedCompareExchange(&a->WorkerBusy, 0, 0) != 0; wt++) {
            LARGE_INTEGER d; d.QuadPart = -10000LL;
            KeDelayExecutionThread(KernelMode, FALSE, &d);
        }
        PLATFORM_LOCK_GUARD gpuBootGuard = {0};
        (VOID)PlatformGpuMpssBootLockAcquire(&gpuBootGuard);
        GpuStop(&a->Hardware);
        w[2] = (uint32_t)a->Hardware.Stage;
        w[3] = (a->Hardware.Gcc && (READ_REGISTER_ULONG((PULONG)(a->Hardware.Gcc + 0x71010u)) & 1u) && a->Hardware.Registers)
               ? (uint32_t)READ_REGISTER_ULONG((PULONG)(a->Hardware.Registers + 0x99094u))
               : 0xDEAD0001u;
        if (holdMs > 0u) {
            LARGE_INTEGER hd; hd.QuadPart = -10000LL * (LONGLONG)holdMs;
            KeDelayExecutionThread(KernelMode, FALSE, &hd);
        }
        NTSTATUS st = GpuStart(&a->Hardware);
        w[4] = (uint32_t)st;
        w[5] = (uint32_t)a->Hardware.Stage;
        w[6] = (uint32_t)a->Hardware.Fault;
        w[7] = (uint32_t)a->Hardware.Online;
        w[8] = (uint32_t)a->Hardware.NrRings;
        NTSTATUS mapSt = st;
        if (NT_SUCCESS(mapSt)) mapSt = GpuMap(&a->Hardware, 0, &a->Memory.Segment, QCDX_SEGMENT_ADDRESS);
        if (NT_SUCCESS(mapSt)) mapSt = GpuMap(&a->Hardware, 0, &a->Memory.Commands, QCDX_COMMAND_ADDRESS);
        w[9] = (uint32_t)mapSt;
        PlatformLockRelease(&gpuBootGuard);
        if (NT_SUCCESS(mapSt)) {
            InterlockedIncrement(&a->KernelMapGen);
            InterlockedExchange(&a->PendingTlbFlush, 1);
            InterlockedExchange(&a->GmuSlumbered, 0);
        }
        InterlockedExchange(&a->Hardware.DisplayGated, 0);
        KeSetEvent(&a->Wake, IO_NO_INCREMENT, FALSE);
        ULONGLONG t1 = KeQueryInterruptTime();
        w[10] = (uint32_t)((t1 >= t0) ? ((t1 - t0) / 10ULL) : 0ULL);
        hdr->status = NT_SUCCESS(mapSt) ? 0u : 1u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_GET_SUPPORTED_ESC: {
        if (size < QCT_ESCAPE_GET_SUPPORTED_ESC_SIZE) return STATUS_SUCCESS;
        qct_escape_get_supported_esc_t *esc = (qct_escape_get_supported_esc_t *)buf;
        const uint32_t minInSize = (uint32_t)(offsetof(qct_escape_get_supported_esc_t, inReserved) -
                                              offsetof(qct_escape_get_supported_esc_t, inStructSize));
        const uint32_t minOutSize = (uint32_t)(offsetof(qct_escape_get_supported_esc_t, outReserved) -
                                               offsetof(qct_escape_get_supported_esc_t, outStructSize));
        if (esc->inStructSize < minInSize || esc->outStructSize < minOutSize ||
            esc->numEscapes > RTL_NUMBER_OF(esc->escapeCodes)) {
            return STATUS_SUCCESS;
        }
        RtlZeroMemory(esc->supported, sizeof(esc->supported));
        for (uint32_t i = 0; i < esc->numEscapes; i++) {
            esc->supported[i] = QcdxIsEscapeSupported(a, esc->escapeCodes[i]) ? 1u : 0u;
        }
        esc->outStatus = esc->numEscapes;
        hdr->status = 0u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_GET_ENGINE_VA_RESERVATION: {
        if (size < QCT_ESCAPE_GET_ENGINE_VA_RESERVATION_SIZE) return STATUS_SUCCESS;
        qct_escape_get_engine_va_reservation_t *esc = (qct_escape_get_engine_va_reservation_t *)buf;
        const uint32_t minInSize = (uint32_t)(offsetof(qct_escape_get_engine_va_reservation_t, inReserved_188) -
                                              offsetof(qct_escape_get_engine_va_reservation_t, inStructSize));
        const uint32_t minOutSize = (uint32_t)(offsetof(qct_escape_get_engine_va_reservation_t, outReserved) -
                                               offsetof(qct_escape_get_engine_va_reservation_t, outStructSize));
        if (esc->inStructSize < minInSize || esc->outStructSize < minOutSize) {
            return STATUS_SUCCESS;
        }

        if (esc->sharedAllocHandle) {
            DXGKARGCB_GETHANDLEDATA get = {0};
            get.Type = DXGK_HANDLE_ALLOCATION;
            get.hObject = (D3DKMT_HANDLE)esc->sharedAllocHandle;
            PVOID allocation = NULL;
            if (a->Dxgk.DxgkCbAcquireHandleData && a->Dxgk.DxgkCbReleaseHandleData) {
                DXGKARG_RELEASE_HANDLE release = NULL;
                allocation = a->Dxgk.DxgkCbAcquireHandleData(&get, &release);
                if (release) {
                    DXGKARGCB_RELEASEHANDLEDATA drop = {release, DXGK_HANDLE_ALLOCATION};
                    a->Dxgk.DxgkCbReleaseHandleData(drop);
                }
            } else if (a->Dxgk.DxgkCbGetHandleData) {
                allocation = a->Dxgk.DxgkCbGetHandleData(&get);
            }
            UNREFERENCED_PARAMETER(allocation);
        }
        /* Render-only WDDM 2.9 driver uses VidMm virtual addressing rather than MDSS/video carveout. */
        esc->gpuVa = 0ULL;
        esc->outStatus = 0u;
        hdr->status = 1u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_GET_SECUREMEM_IN_USE: {
        if (size < QCT_ESCAPE_GET_SECUREMEM_IN_USE_SIZE) return STATUS_SUCCESS;
        qct_escape_get_securemem_in_use_t *esc = (qct_escape_get_securemem_in_use_t *)buf;
        const uint32_t minInSize = (uint32_t)sizeof(esc->inStructSize);
        const uint32_t minOutSize = (uint32_t)(sizeof(esc->outStructSize) + sizeof(esc->outStatus) +
                                               sizeof(esc->secureMemInUse));
        if (esc->inStructSize < minInSize || esc->outStructSize < minOutSize) return STATUS_SUCCESS;
        esc->outStatus = 0u;
        esc->secureMemInUse = 0ULL;
        hdr->status = 0u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_PRESENTINFO2: {
        /* Matches qcdxkm8480.sys 0x1407434c4..0x140743774: 1252B packet, inSize==0x4A0, numLayers<=10. */
        if (!a->DisplayActive || size != QCT_ESCAPE_PRESENTINFO2_SIZE) return STATUS_SUCCESS;
        const qct_escape_present_info2_t *esc = (const qct_escape_present_info2_t *)buf;
        ULONG numSources = a->NumVidPnSources ? a->NumVidPnSources : 1u;
        if (esc->inStructSize != QCT_ESCAPE_PRESENTINFO2_IN_SIZE ||
            esc->vidPnSourceId >= numSources ||
            esc->numLayers > QCT_ESCAPE_PRESENTINFO2_MAX_LAYERS) {
            return STATUS_SUCCESS;
        }
        InterlockedIncrement(&a->EscapePresentInfo2Cnt);
        hdr->status = 0u;
        return STATUS_SUCCESS;
    }

    default:
        hdr->status = 1u;
        return STATUS_SUCCESS;
    }
}

typedef struct {
    ULONG Group;
    ULONG Count;
    ULONG LoBase;
    ULONG SelBase;
    ULONG Pipe;
} QCDX_PERFCTR_GROUP_DESC;

/* Adreno 830 (SM8750 Gen8) perf counter register table verified against stock kgsl gen8_perfcounter_groups. */
static const QCDX_PERFCTR_GROUP_DESC kAdreno830PerfGroups[] = {
    {  0u, 14u, 0x01B0u, 0x08D0u, 0u }, /* CP */
    {  1u,  4u, 0x01CCu, 0x0441u, 0u }, /* RBBM */
    {  2u,  8u, 0x01D4u, 0x9E30u, 1u }, /* PC */
    {  4u,  6u, 0x01F4u, 0xAE60u, 1u }, /* HLSQ */
    {  6u,  4u, 0x0216u, 0x8710u, 1u }, /* TSE */
    {  7u,  4u, 0x021Eu, 0x8720u, 1u }, /* RAS */
    {  8u, 24u, 0x0226u, 0x0E20u, 0u }, /* UCHE */
    {  9u, 12u, 0x0256u, 0xB620u, 1u }, /* TP */
    { 10u, 24u, 0x026Eu, 0xAE80u, 1u }, /* SP */
    { 11u,  8u, 0x029Eu, 0x8E10u, 1u }, /* RB */
    { 23u,  2u, 0x02AEu, 0x0CD8u, 0u }, /* VSC */
    { 24u,  5u, 0x020Cu, 0x8E18u, 1u }, /* CCU */
    { 25u,  4u, 0x02B2u, 0x8730u, 1u }, /* LRZ */
    { 27u,  1u, 0x08E7u, 0x0000u, 0u }, /* ALWAYSON (read-only 19.2 MHz) */
    { 43u,  4u, 0x02C2u, 0x8F10u, 1u }, /* UFC */
};

static const QCDX_PERFCTR_GROUP_DESC *QcdxFindPerfGroup(ULONG group) {
    for (ULONG i = 0; i < RTL_NUMBER_OF(kAdreno830PerfGroups); i++) {
        if (kAdreno830PerfGroups[i].Group == group) return &kAdreno830PerfGroups[i];
    }
    return NULL;
}

static BOOLEAN QcdxPerfSelectLocked(QCDX_ADAPTER *a, ULONG group, ULONG countable,
                                    ULONG *outRegLo, ULONG *outRegHi) {
    const QCDX_PERFCTR_GROUP_DESC *desc = QcdxFindPerfGroup(group);
    if (!desc || !a->Hardware.Online) return FALSE;

    ULONG chosenReg = MAXULONG;
    ULONG freeSlot = MAXULONG;
    ULONG usedMask = 0u;
    for (ULONG i = 0; i < RTL_NUMBER_OF(a->PerfCtrSlots); i++) {
        if (a->PerfCtrSlots[i].RefCount == 0u) {
            if (freeSlot == MAXULONG) freeSlot = i;
            continue;
        }
        if (a->PerfCtrSlots[i].Group == group) {
            if (a->PerfCtrSlots[i].Countable == countable) {
                a->PerfCtrSlots[i].RefCount++;
                chosenReg = a->PerfCtrSlots[i].RegIndex;
                break;
            }
            if (a->PerfCtrSlots[i].RegIndex < 32u) {
                usedMask |= (1u << a->PerfCtrSlots[i].RegIndex);
            }
        }
    }
    if (chosenReg == MAXULONG && freeSlot != MAXULONG) {
        for (ULONG r = 0; r < desc->Count && r < 32u; r++) {
            if (!(usedMask & (1u << r))) {
                NTSTATUS st = desc->SelBase
                              ? GpuPerfCounterWriteSelect(&a->Hardware, desc->Pipe,
                                                          desc->SelBase + r, countable)
                              : STATUS_SUCCESS;
                if (NT_SUCCESS(st)) {
                    a->PerfCtrSlots[freeSlot].Group = group;
                    a->PerfCtrSlots[freeSlot].Countable = countable;
                    a->PerfCtrSlots[freeSlot].RegIndex = r;
                    a->PerfCtrSlots[freeSlot].RefCount = 1u;
                    InterlockedIncrement(&a->Hardware.PerfCtrActiveCount);
                    chosenReg = r;
                }
                break;
            }
        }
    }
    if (chosenReg == MAXULONG) return FALSE;
    *outRegLo = desc->LoBase + chosenReg * 2u;
    *outRegHi = desc->LoBase + chosenReg * 2u + 1u;
    return TRUE;
}

static BOOLEAN QcdxPerfDeselectLocked(QCDX_ADAPTER *a, ULONG group, ULONG countable) {
    for (ULONG i = 0; i < RTL_NUMBER_OF(a->PerfCtrSlots); i++) {
        if (a->PerfCtrSlots[i].RefCount > 0u &&
            a->PerfCtrSlots[i].Group == group &&
            a->PerfCtrSlots[i].Countable == countable) {
            a->PerfCtrSlots[i].RefCount--;
            if (a->PerfCtrSlots[i].RefCount == 0u) {
                RtlZeroMemory(&a->PerfCtrSlots[i], sizeof(a->PerfCtrSlots[i]));
                if (a->Hardware.PerfCtrActiveCount > 0) {
                    InterlockedDecrement(&a->Hardware.PerfCtrActiveCount);
                }
            }
            return TRUE;
        }
    }
    return FALSE;
}

static NTSTATUS QcdxHandleEngineEscape(QCDX_ADAPTER *a, PVOID ownerDevice, PVOID buf, ULONG size, qct_escape_header_t *hdr) {
    uint32_t eng = QCT_ESCAPE_ENGINE_INDEX(hdr->escapeCode);
    if (eng != 0u) {
        if (a && a->EnableIrisVpu >= 2u &&
            (eng == QCT_VED_NODE_DECODE || eng == QCT_VED_NODE_ENCODE)) {
            return QcdxIrisHandleVedEscape(a, ownerDevice, buf, size, hdr);
        }
        hdr->status = 1u;
        return STATUS_SUCCESS;
    }

    switch (hdr->escapeCode) {
    case QCT_ESCAPE_GFX_NULL_0:
    case QCT_ESCAPE_GFX_NULL_1:
        hdr->status = 0u;
        return STATUS_SUCCESS;

    case QCT_ESCAPE_PERFCOUNTER_SELECT: {
        if (size < QCT_ESCAPE_PERFCOUNTER_SELECT_SIZE) return STATUS_SUCCESS;
        qct_escape_perfcounter_select_t *esc = (qct_escape_perfcounter_select_t *)buf;
        if ((esc->inStructSize && esc->inStructSize < 12u) ||
            (esc->outStructSize && esc->outStructSize < 12u)) {
            return STATUS_SUCCESS;
        }
        if (!a->Hardware.Online || KeGetCurrentIrql() > PASSIVE_LEVEL) {
            return STATUS_SUCCESS;
        }
        ULONG regLo = 0u, regHi = 0u;
        KeWaitForSingleObject(&a->PerfCtrLock, Executive, KernelMode, FALSE, NULL);
        BOOLEAN ok = QcdxPerfSelectLocked(a, esc->group, esc->countable, &regLo, &regHi);
        KeReleaseMutex(&a->PerfCtrLock, FALSE);
        if (ok) {
            esc->outRegLo = regLo;
            esc->outRegHi = regHi;
            hdr->status = 0u;
        }
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_PERFCOUNTER_DESELECT: {
        if (size < QCT_ESCAPE_PERFCOUNTER_DESELECT_SIZE) return STATUS_SUCCESS;
        qct_escape_perfcounter_deselect_t *esc = (qct_escape_perfcounter_deselect_t *)buf;
        if (esc->inStructSize && esc->inStructSize < 12u) return STATUS_SUCCESS;
        if (KeGetCurrentIrql() > PASSIVE_LEVEL) return STATUS_SUCCESS;
        KeWaitForSingleObject(&a->PerfCtrLock, Executive, KernelMode, FALSE, NULL);
        (VOID)QcdxPerfDeselectLocked(a, esc->group, esc->countable);
        KeReleaseMutex(&a->PerfCtrLock, FALSE);
        hdr->status = 0u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_PERFCOUNTER_MULTISELECT: {
        if (!a->EnableGgpmCounters) {
            hdr->status = 1u;
            return STATUS_NOT_SUPPORTED;
        }
        if (size < QCT_ESCAPE_PERFCOUNTER_MULTISELECT_MIN_SIZE) return STATUS_SUCCESS;
        qct_escape_perfcounter_multiselect_t *esc = (qct_escape_perfcounter_multiselect_t *)buf;
        ULONG hdrOff = (ULONG)offsetof(qct_escape_perfcounter_multiselect_t, entries);
        ULONG maxEntries = (size - hdrOff) / sizeof(qct_escape_perfcounter_multiselect_entry_t);
        if (!esc->count || esc->count > maxEntries || !a->Hardware.Online || KeGetCurrentIrql() > PASSIVE_LEVEL) {
            return STATUS_SUCCESS;
        }
        KeWaitForSingleObject(&a->PerfCtrLock, Executive, KernelMode, FALSE, NULL);
        ULONG okCount = 0u;
        for (ULONG i = 0; i < esc->count; i++) {
            qct_escape_perfcounter_multiselect_entry_t *ent = &esc->entries[i];
            ULONG regLo = 0u, regHi = 0u;
            if (QcdxPerfSelectLocked(a, ent->group, ent->countable, &regLo, &regHi)) {
                ent->status = 1u;
                ent->outRegLo = regLo;
                ent->outRegHi = regHi;
                okCount++;
            } else {
                ent->status = 0u;
                ent->outRegLo = 0u;
                ent->outRegHi = 0u;
            }
        }
        KeReleaseMutex(&a->PerfCtrLock, FALSE);
        hdr->status = (okCount > 0u) ? 0u : 1u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_PERFCOUNTER_MULTIDESELECT: {
        if (!a->EnableGgpmCounters) {
            hdr->status = 1u;
            return STATUS_NOT_SUPPORTED;
        }
        if (size < QCT_ESCAPE_PERFCOUNTER_MULTIDESELECT_MIN_SIZE) return STATUS_SUCCESS;
        qct_escape_perfcounter_multideselect_t *esc = (qct_escape_perfcounter_multideselect_t *)buf;
        ULONG hdrOff = (ULONG)offsetof(qct_escape_perfcounter_multideselect_t, entries);
        ULONG maxEntries = (size - hdrOff) / sizeof(qct_escape_perfcounter_multideselect_entry_t);
        if (!esc->count || esc->count > maxEntries || KeGetCurrentIrql() > PASSIVE_LEVEL) {
            return STATUS_SUCCESS;
        }
        KeWaitForSingleObject(&a->PerfCtrLock, Executive, KernelMode, FALSE, NULL);
        for (ULONG i = 0; i < esc->count; i++) {
            (VOID)QcdxPerfDeselectLocked(a, esc->entries[i].group, esc->entries[i].countable);
        }
        KeReleaseMutex(&a->PerfCtrLock, FALSE);
        hdr->status = 0u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_POWERSTATE_GET_NUM_STATES: {
        if (!a->EnableGgpmCounters) {
            hdr->status = 1u;
            return STATUS_NOT_SUPPORTED;
        }
        if (size != QCT_ESCAPE_POWERSTATE_GET_NUM_STATES_SIZE) return STATUS_SUCCESS;
        qct_escape_powerstate_get_num_states_t *esc = (qct_escape_powerstate_get_num_states_t *)buf;
        ULONG freqs[GPU_PERF_LEVELS] = {0}, bws[GPU_PERF_LEVELS] = {0};
        ULONG count = 0u, minK = 0u, maxK = 0u, curK = 0u;
        QcdxGetPerfTable(a, freqs, bws, &count, &minK, &maxK, &curK);
        esc->outStructSize = sizeof(esc->outStructSize) + sizeof(esc->numPowerStates);
        esc->numPowerStates = count;
        hdr->status = 0u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_POWERSTATE_GET_STATE_DESC: {
        if (!a->EnableGgpmCounters) {
            hdr->status = 1u;
            return STATUS_NOT_SUPPORTED;
        }
        if (size != QCT_ESCAPE_POWERSTATE_GET_STATE_DESC_SIZE) return STATUS_SUCCESS;
        qct_escape_powerstate_get_state_desc_t *esc = (qct_escape_powerstate_get_state_desc_t *)buf;
        ULONG freqs[GPU_PERF_LEVELS] = {0}, bws[GPU_PERF_LEVELS] = {0};
        ULONG count = 0u, minK = 0u, maxK = 0u, curK = 0u;
        QcdxGetPerfTable(a, freqs, bws, &count, &minK, &maxK, &curK);
        esc->outStructSize = (uint32_t)(sizeof(*esc) - offsetof(qct_escape_powerstate_get_state_desc_t, outStructSize));
        RtlZeroMemory(esc->stateName, sizeof(esc->stateName));
        RtlZeroMemory(esc->stateDesc, sizeof(esc->stateDesc));
        if (esc->stateIndex >= count) {
            (VOID)RtlStringCchPrintfA(esc->stateDesc, sizeof(esc->stateDesc),
                                      "Requested index greater than available: QCT_ESCAPE_POWERSTATE_GET_STATE_DESC, %u.",
                                      esc->stateIndex);
            hdr->status = 1u;
            return STATUS_SUCCESS;
        }
        (VOID)RtlStringCchPrintfA(esc->stateName, sizeof(esc->stateName), "%u MHz", freqs[esc->stateIndex] / 1000u);
        (VOID)RtlStringCchPrintfA(esc->stateDesc, sizeof(esc->stateDesc),
                                  "PerfLevel %u: %u KHz (BW %u MB/s)",
                                  esc->stateIndex, freqs[esc->stateIndex], bws[esc->stateIndex]);
        hdr->status = 0u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_POWERSTATE_BEGINREGION: {
        if (!a->EnableGgpmCounters) {
            hdr->status = 1u;
            return STATUS_NOT_SUPPORTED;
        }
        if (size != QCT_ESCAPE_POWERSTATE_BEGINREGION_SIZE) return STATUS_SUCCESS;
        qct_escape_powerstate_beginregion_t *esc = (qct_escape_powerstate_beginregion_t *)buf;
        ULONG freqs[GPU_PERF_LEVELS] = {0}, bws[GPU_PERF_LEVELS] = {0};
        ULONG count = 0u, minK = 0u, maxK = 0u, curK = 0u;
        QcdxGetPerfTable(a, freqs, bws, &count, &minK, &maxK, &curK);
        esc->outStructSize = (uint32_t)(sizeof(*esc) - offsetof(qct_escape_powerstate_beginregion_t, outStructSize));
        esc->overridden = 0u;
        RtlZeroMemory(esc->errMsg, sizeof(esc->errMsg));
        if (esc->perfLevel >= count) {
            (VOID)RtlStringCchCopyA(esc->errMsg, sizeof(esc->errMsg), "Invalid Performance Level selected.");
            hdr->status = 1u;
            return STATUS_SUCCESS;
        }
        if (!a->GgpmPowerRegionActive) {
            a->GgpmPrevFixedKhz = a->Hardware.FixedKhz;
        }
        ULONG targetKhz = freqs[esc->perfLevel];
        ULONG targetOpp = 0u;
        for (ULONG idx = 1u; idx < a->Hardware.PerfCount; idx++) {
            if (a->Hardware.PerfKhz[idx] == targetKhz) {
                targetOpp = idx;
                break;
            }
        }
        BOOLEAN lockFailed = FALSE;
        if (a->Hardware.Online && targetOpp != 0u && KeGetCurrentIrql() == PASSIVE_LEVEL) {
            KeWaitForSingleObject(&a->Hardware.PowerLock, Executive, KernelMode, FALSE, NULL);
            a->Hardware.FixedKhz = targetKhz;
            if (!NT_SUCCESS(GpuSetFrequency(&a->Hardware, targetOpp))) {
                lockFailed = TRUE;
            }
            KeReleaseMutex(&a->Hardware.PowerLock, FALSE);
        }
        a->GgpmPowerRegionActive = TRUE;
        a->GgpmPowerRegionOverridden = lockFailed;
        a->GgpmPowerOverrideLevel = esc->perfLevel;
        a->GgpmPowerState = esc->perfLevel;
        a->GgpmPowerRegionTargetKhz = targetKhz;
        esc->overridden = lockFailed ? 0u : 1u;
        if (lockFailed) {
            (VOID)RtlStringCchCopyA(esc->errMsg, sizeof(esc->errMsg),
                                    "Selected performance level was overridden.");
        }
        hdr->status = lockFailed ? 1u : 0u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_POWERSTATE_ENDREGION: {
        if (!a->EnableGgpmCounters) {
            hdr->status = 1u;
            return STATUS_NOT_SUPPORTED;
        }
        if (size != QCT_ESCAPE_POWERSTATE_ENDREGION_SIZE) return STATUS_SUCCESS;
        qct_escape_powerstate_endregion_t *esc = (qct_escape_powerstate_endregion_t *)buf;
        esc->outStructSize = (uint32_t)(sizeof(*esc) - offsetof(qct_escape_powerstate_endregion_t, outStructSize));
        esc->result = 0u;
        esc->powerStateSustained = 0u;
        RtlZeroMemory(esc->errMsg, sizeof(esc->errMsg));
        if (!a->GgpmPowerRegionActive) {
            (VOID)RtlStringCchCopyA(esc->errMsg, sizeof(esc->errMsg),
                                    "Target not in override mode. Cannot end what wasn't began");
            hdr->status = 3u;
            return STATUS_SUCCESS;
        }
        if (a->Hardware.Online && a->GgpmPowerRegionTargetKhz != 0u) {
            ULONG curIdx = a->Hardware.PerfIndex;
            ULONG curKhzNow = (curIdx > 0u && curIdx < a->Hardware.PerfCount)
                              ? a->Hardware.PerfKhz[curIdx] : 0u;
            if (curKhzNow != a->GgpmPowerRegionTargetKhz ||
                a->Hardware.FixedKhz != a->GgpmPowerRegionTargetKhz) {
                a->GgpmPowerRegionOverridden = TRUE;
            }
        }
        if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
            KeWaitForSingleObject(&a->Hardware.PowerLock, Executive, KernelMode, FALSE, NULL);
            a->Hardware.FixedKhz = a->GgpmPrevFixedKhz;
            KeReleaseMutex(&a->Hardware.PowerLock, FALSE);
        } else {
            a->Hardware.FixedKhz = a->GgpmPrevFixedKhz;
        }
        a->GgpmPowerRegionActive = FALSE;
        a->GgpmPowerRegionTargetKhz = 0u;
        esc->result = 1u;
        esc->powerStateSustained = a->GgpmPowerRegionOverridden ? 0u : 1u;
        if (!esc->powerStateSustained) {
            (VOID)RtlStringCchCopyA(esc->errMsg, sizeof(esc->errMsg),
                                    "Selected performance overridden during the measurement period");
        }
        hdr->status = 0u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_PERFCOUNTER_READ: {
        if (size < QCT_ESCAPE_PERFCOUNTER_READ_SIZE) return STATUS_SUCCESS;
        qct_escape_perfcounter_read_t *esc = (qct_escape_perfcounter_read_t *)buf;
        if ((esc->inStructSize && esc->inStructSize < 12u) ||
            (esc->outStructSize && esc->outStructSize < 12u)) {
            return STATUS_SUCCESS;
        }
        const QCDX_PERFCTR_GROUP_DESC *desc = QcdxFindPerfGroup(esc->group);
        if (!desc || !a->Hardware.Online || KeGetCurrentIrql() > PASSIVE_LEVEL) {
            return STATUS_SUCCESS;
        }
        ULONG regLo = 0u;
        if (desc->SelBase == 0u) {
            regLo = desc->LoBase; /* ALWAYSON */
        } else {
            KeWaitForSingleObject(&a->PerfCtrLock, Executive, KernelMode, FALSE, NULL);
            for (ULONG i = 0; i < RTL_NUMBER_OF(a->PerfCtrSlots); i++) {
                if (a->PerfCtrSlots[i].RefCount > 0u &&
                    a->PerfCtrSlots[i].Group == esc->group &&
                    a->PerfCtrSlots[i].Countable == esc->countable) {
                    regLo = desc->LoBase + a->PerfCtrSlots[i].RegIndex * 2u;
                    break;
                }
            }
            KeReleaseMutex(&a->PerfCtrLock, FALSE);
        }
        if (regLo) {
            ULONG valLo = 0u, valHi = 0u;
            BOOLEAN doFlush = (esc->flags & 1u) == 0u;
            if (NT_SUCCESS(GpuPerfCounterRead(&a->Hardware, regLo, doFlush, &valLo, &valHi))) {
                esc->outValueLo = valLo;
                esc->outValueHi = valHi;
                hdr->status = 0u;
            }
        }
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_READ_CALIBRATED_TIMESTAMPS: {
        if (size < QCT_ESCAPE_READ_CALIBRATED_TIMESTAMPS_SIZE) return STATUS_SUCCESS;
        qct_escape_read_calibrated_timestamps_t *esc = (qct_escape_read_calibrated_timestamps_t *)buf;
        if (hdr->subCommand && hdr->subCommand != QCT_ESCAPE_SUBCMD_READ_TIMESTAMPS) {
            return STATUS_SUCCESS;
        }
        const uint32_t reqInSize = (uint32_t)(offsetof(qct_escape_read_calibrated_timestamps_t, outStructSize) -
                                              offsetof(qct_escape_read_calibrated_timestamps_t, inReserved));
        const uint32_t reqOutSize = (uint32_t)(sizeof(*esc) -
                                               offsetof(qct_escape_read_calibrated_timestamps_t, gpuAlwaysOnTimestamp));
        if (esc->inStructSize && esc->inStructSize < reqInSize) return STATUS_SUCCESS;
        if (esc->outStructSize && esc->outStructSize < reqOutSize) return STATUS_SUCCESS;

        ULONGLONG gpuTs = 0;
        LARGE_INTEGER freq = {0};
        LARGE_INTEGER before = KeQueryPerformanceCounter(&freq);
        NTSTATUS tsStatus = GpuTimestamp(&a->Hardware, &gpuTs);
        LARGE_INTEGER after = KeQueryPerformanceCounter(NULL);

        if (!NT_SUCCESS(tsStatus)) {
            ULONGLONG f = (ULONGLONG)freq.QuadPart;
            ULONGLONG cpuQpc = (ULONGLONG)after.QuadPart;
            gpuTs = (!f || f == 19200000ULL) ? cpuQpc : (cpuQpc / f) * 19200000ULL + ((cpuQpc % f) * 19200000ULL) / f;
        }

        ULONGLONG delta = (after.QuadPart >= before.QuadPart)
                          ? (ULONGLONG)(after.QuadPart - before.QuadPart) : 0ULL;
        esc->gpuAlwaysOnTimestamp = gpuTs;
        esc->cpuQpc = (uint64_t)after.QuadPart;
        esc->qpcDelta = delta;
        hdr->status = 0u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_GET_GPU_STATIC_INFO: {
        if (size < QCT_ESCAPE_GET_GPU_STATIC_INFO_MIN_SIZE) return STATUS_SUCCESS;
        qct_escape_gpu_static_info_t *esc = (qct_escape_gpu_static_info_t *)buf;
        uint32_t numLevels = esc->numLevels;
        if (numLevels > 64u) return STATUS_SUCCESS;
        SIZE_T expectedSize = numLevels
                              ? (FIELD_OFFSET(qct_escape_gpu_static_info_t, freqKhz) +
                                 (SIZE_T)numLevels * sizeof(esc->freqKhz[0]))
                              : sizeof(*esc);
        if ((SIZE_T)size < expectedSize) return STATUS_SUCCESS;

        ULONG freqs[GPU_PERF_LEVELS] = {0}, bws[GPU_PERF_LEVELS] = {0};
        ULONG count = 0, minKhz = 0, maxKhz = 0, curKhz = 0;
        QcdxGetPerfTable(a, freqs, bws, &count, &minKhz, &maxKhz, &curKhz);

        esc->maxFreqKhz = maxKhz;
        esc->minFreqKhz = minKhz;
        esc->numDomains = 1u;
        if (numLevels == 0u) {
            esc->outNumLevels = 0u;
            esc->freqKhz[0] = count;
            hdr->status = 0u;
        } else if (numLevels == count) {
            esc->outNumLevels = count;
            for (ULONG i = 0; i < count; i++) {
                esc->freqKhz[i] = freqs[i];
            }
            hdr->status = 0u;
        }
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_GET_GPU_FREQUENCY: {
        if (size < QCT_ESCAPE_GET_GPU_FREQUENCY_SIZE) return STATUS_SUCCESS;
        qct_escape_gpu_frequency_t *esc = (qct_escape_gpu_frequency_t *)buf;
        ULONG freqs[GPU_PERF_LEVELS] = {0}, bws[GPU_PERF_LEVELS] = {0};
        ULONG count = 0, minKhz = 0, maxKhz = 0, curKhz = 0;
        QcdxGetPerfTable(a, freqs, bws, &count, &minKhz, &maxKhz, &curKhz);

        esc->maxOrLastFreqKhz = curKhz;
        esc->curFreqKhz = curKhz;
        esc->throttleFlags = a->Hardware.CoolingBand ? 1u : 0u;
        hdr->status = 0u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_GET_GPU_FREQUENCY_INFO: {
        if (size < QCT_ESCAPE_GET_GPU_FREQUENCY_INFO_MIN_SIZE) return STATUS_SUCCESS;
        qct_escape_gpu_frequency_info_t *esc = (qct_escape_gpu_frequency_info_t *)buf;
        uint32_t numLevels = esc->numLevels;
        if (numLevels > 64u) return STATUS_SUCCESS;
        SIZE_T expectedSize = numLevels
                              ? (FIELD_OFFSET(qct_escape_gpu_frequency_info_t, timeInState) +
                                 (SIZE_T)numLevels * sizeof(esc->timeInState[0]))
                              : sizeof(*esc);
        if ((SIZE_T)size < expectedSize) return STATUS_SUCCESS;

        ULONG freqs[GPU_PERF_LEVELS] = {0}, bws[GPU_PERF_LEVELS] = {0};
        ULONG count = 0, minKhz = 0, maxKhz = 0, curKhz = 0;
        QcdxGetPerfTable(a, freqs, bws, &count, &minKhz, &maxKhz, &curKhz);

        ULONGLONG gpuTs = 0;
        if (!NT_SUCCESS(GpuTimestamp(&a->Hardware, &gpuTs))) {
            gpuTs = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;
        }
        esc->totalTimestamp = gpuTs;

        if (numLevels == 0u) {
            esc->outNumLevels = 0u;
            esc->timeInState[0] = count;
            hdr->status = 0u;
        } else if (numLevels == count) {
            esc->outNumLevels = count;
            ULONG outIdx = 0u;
            if (a->Hardware.PerfCount > 1u) {
                for (ULONG i = 1u; i < a->Hardware.PerfCount && outIdx < count; i++) {
                    if (a->Hardware.PerfKhz[i]) {
                        LONG64 ticks = InterlockedCompareExchange64(&a->Hardware.FreqResidency[i], 0, 0);
                        esc->timeInState[outIdx++] = ticks > 0 ? (uint64_t)ticks : 0ULL;
                    }
                }
            }
            while (outIdx < count) esc->timeInState[outIdx++] = 0ULL;
            hdr->status = 0u;
        }
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_GET_GPU_POWER_INFO: {
        if (size < QCT_ESCAPE_GET_GPU_POWER_INFO_SIZE) return STATUS_SUCCESS;
        qct_escape_gpu_power_info_t *esc = (qct_escape_gpu_power_info_t *)buf;
        if (esc->powerStateCount != QCT_ESCAPE_GPU_POWER_STATE_COUNT) return STATUS_SUCCESS;
        ULONGLONG gpuTs = 0;
        if (!NT_SUCCESS(GpuTimestamp(&a->Hardware, &gpuTs))) {
            gpuTs = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;
        }
        esc->totalTimestamp = gpuTs;
        esc->outPowerStateCount = QCT_ESCAPE_GPU_POWER_STATE_COUNT;
        RtlZeroMemory(esc->states, sizeof(esc->states));
        LONG64 activeTicks = InterlockedCompareExchange64(&a->Hardware.PowerActiveTicks, 0, 0);
        LONG64 idleTicks = InterlockedCompareExchange64(&a->Hardware.PowerIdleTicks, 0, 0);
        esc->states[0].activeTime = activeTicks > 0 ? (uint64_t)activeTicks : 0ULL;
        esc->states[0].residency  = esc->states[0].activeTime;
        esc->states[1].activeTime = idleTicks > 0 ? (uint64_t)idleTicks : 0ULL;
        esc->states[1].residency  = esc->states[1].activeTime;
        hdr->status = 0u;
        return STATUS_SUCCESS;
    }

    case QCT_ESCAPE_GET_GPU_STATIC_INFO_V2: {
        if (size < QCT_ESCAPE_GET_GPU_STATIC_INFO_V2_MIN_SIZE) return STATUS_SUCCESS;
        qct_escape_gpu_static_info_v2_t *esc = (qct_escape_gpu_static_info_v2_t *)buf;
        uint32_t numFreq = esc->numFreqLevels;
        uint32_t numBw = esc->numBwLevels;
        if (esc->version > QCT_ESCAPE_GPU_STATIC_INFO_V2_MAX_VER || numFreq > 64u || numBw > 64u) {
            return STATUS_SUCCESS;
        }
        SIZE_T expectedSize = (numFreq || numBw)
                              ? (FIELD_OFFSET(qct_escape_gpu_static_info_v2_t, levels) +
                                 (SIZE_T)(numFreq + numBw) * sizeof(esc->levels[0]))
                              : sizeof(*esc);
        if ((SIZE_T)size < expectedSize) return STATUS_SUCCESS;

        ULONG freqs[GPU_PERF_LEVELS] = {0}, bws[GPU_PERF_LEVELS] = {0};
        ULONG count = 0, minKhz = 0, maxKhz = 0, curKhz = 0;
        QcdxGetPerfTable(a, freqs, bws, &count, &minKhz, &maxKhz, &curKhz);

        esc->maxFreqKhz = maxKhz;
        esc->minFreqKhz = minKhz;
        esc->numDomains = 1u;
        esc->outNumFreqLevels = count;
        esc->outNumBwLevels = count;
        esc->maxBwOrFlags = 1u;

        if (!numFreq && !numBw) {
            hdr->status = 0u;
        } else if (numFreq == count && numBw == count) {
            ULONG idx = 0;
            for (ULONG i = 0; i < count; i++) esc->levels[idx++] = freqs[i];
            for (ULONG i = 0; i < count; i++) esc->levels[idx++] = bws[i];
            hdr->status = 0u;
        }
        return STATUS_SUCCESS;
    }

    default:
        hdr->status = 1u;
        return STATUS_SUCCESS;
    }
}

static NTSTATUS QcdxHandleDispLibEscape(QCDX_ADAPTER *a, PVOID buf, ULONG size, qct_escape_header_t *hdr) {
    switch (hdr->escapeCode) {
    case QCT_ESCAPE_DISPLIB_2: {
        /* QCT_DISPLAYESCAPE_CHECKPRESENTDURATION (0x20000002, 160B): matches qcdxkm8480.sys 0x14073aab4..0x14073abf0. */
        if (!a->DisplayActive || size != QCT_ESCAPE_DISPLIB_CHECKPRESENTDURATION_SIZE) {
            return STATUS_SUCCESS;
        }
        qct_escape_display_check_present_duration_t *esc = (qct_escape_display_check_present_duration_t *)buf;
        ULONG numSources = a->NumVidPnSources ? a->NumVidPnSources : 1u;
        if (esc->inStructSize != 8u || esc->outStructSize != 8u || esc->vidPnSourceId >= numSources) {
            return STATUS_SUCCESS;
        }
        uint32_t smaller = 0u, larger = 0u;
        if (esc->vidPnSourceId == 0u) {
            if (a->EnableLtpoVrr != 0u) {
                static const uint32_t kLtpoRates[] = { 120u, 90u, 60u, 40u, 30u, 24u, 10u };
                QcdxComputePresentDurationPure(kLtpoRates, RTL_NUMBER_OF(kLtpoRates),
                                               esc->desiredDuration100ns, &smaller, &larger);
            } else {
                uint32_t rate = a->RefreshRate ? a->RefreshRate : 120u;
                QcdxComputePresentDurationPure(&rate, 1u, esc->desiredDuration100ns, &smaller, &larger);
            }
        } else {
            if (!a->VirtDisplay.Connected) {
                return STATUS_SUCCESS;
            }
            uint32_t rate = a->VirtDisplay.RefreshRate ? a->VirtDisplay.RefreshRate : 60u;
            QcdxComputePresentDurationPure(&rate, 1u, esc->desiredDuration100ns, &smaller, &larger);
        }
        esc->closestSmaller100ns = smaller;
        esc->closestLarger100ns = larger;
        InterlockedIncrement(&a->EscapePresentDurCnt);
        hdr->status = 0u;
        return STATUS_SUCCESS;
    }

    default:
        hdr->status = 1u;
        return STATUS_SUCCESS;
    }
}

NTSTATUS APIENTRY QcdxEscape(HANDLE adapter, const DXGKARG_ESCAPE *args) {
    QCDX_ADAPTER *a = adapter;
    if (!a || !args || !args->pPrivateDriverData || args->PrivateDriverDataSize < sizeof(qct_escape_header_t)) {
        return STATUS_INVALID_PARAMETER;
    }

    qct_escape_header_t *hdr = (qct_escape_header_t *)args->pPrivateDriverData;
    if (hdr->headerSize != sizeof(qct_escape_header_t)) {
        hdr->status = 1u;
        return STATUS_INVALID_PARAMETER;
    }

    hdr->status = 1u;
    NTSTATUS status;
    switch (QCT_ESCAPE_TARGET(hdr->escapeCode)) {
    case QCT_ESCAPE_TARGET_MINIPORT:
        status = QcdxHandleMiniportEscape(a, args->pPrivateDriverData, args->PrivateDriverDataSize, hdr);
        break;
    case QCT_ESCAPE_TARGET_ENGINE:
        status = QcdxHandleEngineEscape(a, args->hDevice, args->pPrivateDriverData, args->PrivateDriverDataSize, hdr);
        break;
    case QCT_ESCAPE_TARGET_DISPLIB:
        status = QcdxHandleDispLibEscape(a, args->pPrivateDriverData, args->PrivateDriverDataSize, hdr);
        break;
    default:
        hdr->status = 1u;
        status = STATUS_SUCCESS;
        break;
    }
    if (hdr->escapeCode != QCT_ESCAPE_DADA_DUMP_TRACE) {
        InterlockedIncrement(&a->TraceEscapeCount);
        BOOLEAN isEmptyVedEvt = FALSE;
        ULONG traceArg2 = hdr->status;
        if (QCT_ESCAPE_TARGET(hdr->escapeCode) == QCT_ESCAPE_TARGET_ENGINE &&
            (hdr->escapeCode & QCT_ESCAPE_VED_SUBCODE_MASK) == (QCT_ESCAPE_VED_GET_NEXT_EVT & QCT_ESCAPE_VED_SUBCODE_MASK) &&
            args->PrivateDriverDataSize >= sizeof(dx_ved_esc_get_next_evt_t)) {
            const dx_ved_esc_get_next_evt_t *evEsc = (const dx_ved_esc_get_next_evt_t *)args->pPrivateDriverData;
            traceArg2 = evEsc->evtType;
            if (evEsc->evtType == DX_VED_EVT_NONE && hdr->status == 0u && NT_SUCCESS(status)) {
                isEmptyVedEvt = TRUE;
            }
        }
        if (!isEmptyVedEvt) {
            QcdxTraceRecord(a, QCT_TRACE_ESCAPE, hdr->escapeCode, args->PrivateDriverDataSize, traceArg2, status);
        }
    }
    return status;
}

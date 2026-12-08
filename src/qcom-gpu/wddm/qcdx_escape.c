#include "qcdx_adapter.h"

static BOOLEAN QcdxIsEscapeSupported(uint32_t escapeCode) {
    switch (escapeCode) {
    case QCT_ESCAPE_GET_SUPPORTED_ESC:
    case QCT_ESCAPE_GET_ENGINE_VA_RESERVATION:
    case QCT_ESCAPE_GET_SECUREMEM_IN_USE:
    case QCT_ESCAPE_DADA_DUMP_TRACE:
    case QCT_ESCAPE_DADA_DPU_INFO:
    case QCT_ESCAPE_DADA_THERMAL_INFO:
    case QCT_ESCAPE_GFX_NULL_0:
    case QCT_ESCAPE_GFX_NULL_1:
    case QCT_ESCAPE_READ_CALIBRATED_TIMESTAMPS:
    case QCT_ESCAPE_GET_GPU_STATIC_INFO:
    case QCT_ESCAPE_GET_GPU_FREQUENCY:
    case QCT_ESCAPE_GET_GPU_FREQUENCY_INFO:
    case QCT_ESCAPE_GET_GPU_POWER_INFO:
    case QCT_ESCAPE_GET_GPU_STATIC_INFO_V2:
        return TRUE;
    default:
        return FALSE;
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
        t->clxStatus = (uint32_t)a->Hardware.ClxStatus;
        t->perfIndex = (uint32_t)a->Hardware.PerfIndex;
        t->perfCount = (uint32_t)a->Hardware.PerfCount;
        hdr->status = 0u;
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
            esc->supported[i] = QcdxIsEscapeSupported(esc->escapeCodes[i]) ? 1u : 0u;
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

    default:
        hdr->status = 1u;
        return STATUS_SUCCESS;
    }
}

static NTSTATUS QcdxHandleEngineEscape(QCDX_ADAPTER *a, PVOID buf, ULONG size, qct_escape_header_t *hdr) {
    if (QCT_ESCAPE_ENGINE_INDEX(hdr->escapeCode) != 0u) {
        hdr->status = 1u;
        return STATUS_SUCCESS;
    }

    switch (hdr->escapeCode) {
    case QCT_ESCAPE_GFX_NULL_0:
    case QCT_ESCAPE_GFX_NULL_1:
        hdr->status = 0u;
        return STATUS_SUCCESS;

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
        esc->throttleFlags = 0u;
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
            RtlZeroMemory(esc->timeInState, (SIZE_T)count * sizeof(esc->timeInState[0]));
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
        status = QcdxHandleEngineEscape(a, args->pPrivateDriverData, args->PrivateDriverDataSize, hdr);
        break;
    case QCT_ESCAPE_TARGET_DISPLIB:
    default:
        hdr->status = 1u;
        status = STATUS_SUCCESS;
        break;
    }
    if (hdr->escapeCode != QCT_ESCAPE_DADA_DUMP_TRACE) {
        InterlockedIncrement(&a->TraceEscapeCount);
        QcdxTraceRecord(a, QCT_TRACE_ESCAPE, hdr->escapeCode, args->PrivateDriverDataSize, hdr->status, status);
    }
    return status;
}

/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "dada_audio_km.h"

typedef struct {
    ULONG Token;
    ULONG Opcode;
    ULONG RspOpcode;
    ULONG SrcPort;
    ULONG DstPort;
    BOOLEAN Matched;
    ULONG Status;
    ULONG Value;
} GPR_WAIT;

typedef struct {
    BOOLEAN GraphOpen;
    BOOLEAN Streaming;
    BOOLEAN Failed;
    BOOLEAN Busy[DADA_AUDIO_PCM_BUFFERS];
    LONGLONG LastDoneMs;
} ENGINE_FLOW;

typedef struct {
    HANDLE TouchHandle;
    HANDLE SensorsHandle;
    PUCHAR Shm;
    PHYSICAL_ADDRESS ShmPhys;
    ULONGLONG DspAddr;
    ULONG MapHandle;
    BOOLEAN MapPending;
    BOOLEAN CleanupMode;
    BOOLEAN LpassCoreOn;
    BOOLEAN PlayClkOn;
    ULONG MicClocksMask;
    PDADA_MIC_CTX Mic;
    ULONG NextToken;
    ULONG CurrentDir;
    ULONG CurrentStep;
    BOOLEAN VoiceMode;
    BOOLEAN VoiceActive;
    BOOLEAN VoiceOpen;
    BOOLEAN VoiceStarted;
    BOOLEAN VoicePlayBeOpen;
    BOOLEAN VoiceCapBeOpen;
    BOOLEAN VoiceHostRxOpen;
    BOOLEAN VoiceHostRxStreaming;
    BOOLEAN VoiceHostTxOpen;
    BOOLEAN VoiceHostTxStreaming;
    BOOLEAN VoiceBeStarted;
    BOOLEAN VoiceDeregFailed;
    ULONG VoiceSgCount;
    da_u32 VoiceSgs[DADA_VOICE_MAX_SUBGRAPHS];
    ULONG VoiceTxVolCount;
    da_u32 VoiceTxVolIids[DADA_VOICE_MAX_TX_VOL_IIDS];
    ULONG VoicePersistCount;
    ULONGLONG VoicePersistAddr[DADA_VOICE_MAX_PERSIST_BLOCKS];
    ULONG VoicePersistLen[DADA_VOICE_MAX_PERSIST_BLOCKS];
    ULONG VoiceRoute;
    ULONG VoiceMicMuted;
    ULONG VoiceRxMuted;
    LONGLONG VoiceSilentLastMs;
    ENGINE_FLOW Flow[2];
    DADA_AUDIO_GPR_RX_REP RxBuf;
    UCHAR GraphOpenPkt[1024];
    UCHAR ScratchPcm[DADA_AUDIO_PERIOD_BYTES];
} AUDIO_RUNTIME;

#define DADA_VOICE_CMD_NONE    0L
#define DADA_VOICE_CMD_START   1L
#define DADA_VOICE_CMD_CONTROL 2L
#define DADA_VOICE_CMD_STOP    3L

static LONGLONG NowMs(VOID) {
    return (LONGLONG)(KeQueryInterruptTime() / 10000ULL);
}

static NTSTATUS OpenKernelBrokerHandle(PCWSTR nt_device_path, HANDLE *out_handle) {
    *out_handle = NULL;
    UNICODE_STRING name;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK iosb;
    RtlInitUnicodeString(&name, nt_device_path);
    InitializeObjectAttributes(&oa, &name, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    return ZwOpenFile(
        out_handle,
        GENERIC_READ | GENERIC_WRITE | SYNCHRONIZE,
        &oa,
        &iosb,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        FILE_SYNCHRONOUS_IO_NONALERT
    );
}

static NTSTATUS BrokerIoctl(
    HANDLE handle,
    ULONG code,
    const VOID *in_buf,
    ULONG in_len,
    VOID *out_buf,
    ULONG out_len
) {
    IO_STATUS_BLOCK iosb;
    RtlZeroMemory(&iosb, sizeof(iosb));
    return ZwDeviceIoControlFile(
        handle, NULL, NULL, NULL, &iosb,
        code, (PVOID)in_buf, in_len, out_buf, out_len
    );
}

static VOID ShmWriteWords(AUDIO_RUNTIME *rt, ULONG offset, const UCHAR *src, ULONG bytes) {
    if (src != NULL && (bytes & 3u) == 0u) {
        for (ULONG i = 0; i < bytes; i += 4u) {
            ULONG word = *(const ULONG UNALIGNED *)(src + i);
            DadaMmioWrite32(rt->Shm, offset + i, word);
        }
    } else {
        for (ULONG i = 0; i < bytes; i += 4u) {
            ULONG word = 0u;
            if (src != NULL) {
                RtlCopyMemory(&word, src + i, min(4u, bytes - i));
            }
            DadaMmioWrite32(rt->Shm, offset + i, word);
        }
    }
    KeMemoryBarrier();
}

static NTSTATUS EnsureSmmuAudioConfigured(PDADA_AUDIO_DEV dev, AUDIO_RUNTIME *rt) {
    NTSTATUS st = STATUS_OBJECT_NAME_NOT_FOUND;
    for (ULONG attempt = 0u; attempt < 100u; attempt++) {
        if (dev->Stopping) {
            dev->SmmuStatus = STATUS_CANCELLED;
            return STATUS_CANCELLED;
        }
        st = OpenKernelBrokerHandle(DADA_SMMU_DEVICE_NT_PATH, &rt->TouchHandle);
        if (NT_SUCCESS(st)) break;
        if (st != STATUS_OBJECT_NAME_NOT_FOUND && st != STATUS_NO_SUCH_DEVICE) break;
        LARGE_INTEGER delay;
        delay.QuadPart = -1000000LL;
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
    }
    if (!NT_SUCCESS(st)) {
        dev->SmmuStatus = st;
        return st;
    }
    DSB_REQUEST req = { sizeof(req), DADA_SMMU_BROKER_VERSION };
    DSB_AUDIO_REPLY rep;
    RtlZeroMemory(&rep, sizeof(rep));
    st = BrokerIoctl(rt->TouchHandle, DADA_SMMU_AUDIO_IOCTL, &req, sizeof(req), &rep, sizeof(rep));
    dev->SmmuRouteReason = rep.route_reason;
    dev->SmmuSlot0 = rep.slot[0];
    dev->SmmuSlot1 = rep.slot[1];
    if (NT_SUCCESS(st) && rep.route_reason != DSB_OK) {
        st = STATUS_DEVICE_CONFIGURATION_ERROR;
    }
    dev->SmmuStatus = st;
    return st;
}

static NTSTATUS EnsureGlinkAdspAppsReady(PDADA_AUDIO_DEV dev, AUDIO_RUNTIME *rt) {
    NTSTATUS st = STATUS_OBJECT_NAME_NOT_FOUND;
    for (ULONG attempt = 0u; attempt < 100u; attempt++) {
        if (dev->Stopping) {
            dev->GlinkStatus = STATUS_CANCELLED;
            return STATUS_CANCELLED;
        }
        st = OpenKernelBrokerHandle(L"\\Device\\DadaSensorsRpc", &rt->SensorsHandle);
        if (NT_SUCCESS(st)) break;
        if (st != STATUS_OBJECT_NAME_NOT_FOUND && st != STATUS_NO_SUCH_DEVICE) break;
        LARGE_INTEGER delay;
        delay.QuadPart = -1000000LL;
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
    }
    if (!NT_SUCCESS(st)) {
        dev->GlinkStatus = st;
        return st;
    }
    for (ULONG attempt = 0; attempt < 40u; attempt++) {
        if (dev->Stopping) return STATUS_CANCELLED;
        DADA_AUDIO_GPR_STATUS_REQ req = {
            DADA_AUDIO_GPR_BROKER_VERSION,
            attempt == 0u ? 1u : 0u,
            attempt == 0u ? 1u : 0u,
            0u
        };
        DADA_AUDIO_GPR_STATUS_REP rep;
        RtlZeroMemory(&rep, sizeof(rep));
        st = BrokerIoctl(rt->SensorsHandle, DADA_AUDIO_GPR_STATUS_IOCTL, &req, sizeof(req), &rep, sizeof(rep));
        if (!NT_SUCCESS(st)) {
            dev->GlinkStatus = st;
            return st;
        }
        dev->GlinkAcked = rep.ChannelAcked;
        dev->GlinkRemoteIntents = rep.RemoteIntents;
        if (rep.VersionReady && rep.ChannelAcked && rep.Rcid != 0 && rep.RemoteFreeIntents > 0) {
            dev->GlinkStatus = STATUS_SUCCESS;
            return STATUS_SUCCESS;
        }
        DadaSleepMs(50);
    }
    dev->GlinkStatus = STATUS_IO_TIMEOUT;
    return STATUS_IO_TIMEOUT;
}

static NTSTATUS GprSend(PDADA_AUDIO_DEV dev, AUDIO_RUNTIME *rt, const UCHAR *pkt, ULONG len) {
    dev->LastGprOpcode = len >= 24u ? *(const ULONG UNALIGNED *)(pkt + 20) : 0u;
    return BrokerIoctl(rt->SensorsHandle, DADA_AUDIO_GPR_TX_IOCTL, pkt, len, NULL, 0u);
}

static BOOLEAN GprPop(AUDIO_RUNTIME *rt, ULONG timeout_ms) {
    DADA_AUDIO_GPR_RX_REQ req = { timeout_ms, 0u };
    NTSTATUS st = BrokerIoctl(
        rt->SensorsHandle, DADA_AUDIO_GPR_RX_IOCTL,
        &req, sizeof(req), &rt->RxBuf, sizeof(rt->RxBuf)
    );
    return NT_SUCCESS(st) && st != STATUS_TIMEOUT && rt->RxBuf.Bytes >= DADA_GPR_HDR_BYTES;
}

static NTSTATUS SubmitDataBuffer(PDADA_AUDIO_DEV dev, AUDIO_RUNTIME *rt, ULONG dir, ULONG idx) {
    ENGINE_FLOW *flow = &rt->Flow[dir];
    PDADA_PCM_STREAM pcm = &dev->Stream[dir];
    ULONGLONG buf_addr = rt->DspAddr + (dir ? DADA_AUDIO_CAP_BUF_OFF : DADA_AUDIO_PLAY_BUF_OFF) +
                         (ULONGLONG)idx * DADA_AUDIO_PCM_STRIDE;
    UCHAR pkt[80];
    ULONG pkt_len = 0u;

    if (dir == 0u) {
        if (rt->VoiceHostTxStreaming) {
            RtlZeroMemory(rt->ScratchPcm, DADA_AUDIO_PERIOD_BYTES);
            if (dev->VoiceTxRing && rt->VoiceRoute == DADA_VOICE_ROUTE_HOST_DUPLEX && !rt->VoiceMicMuted) {
                KIRQL irql;
                KeAcquireSpinLock(&dev->VoiceTxLock, &irql);
                ULONG avail = dev->VoiceTxCount & ~(DADA_AUDIO_FRAME_BYTES - 1u);
                ULONG take = min(avail, DADA_AUDIO_PERIOD_BYTES);
                if (take > 0u) {
                    ULONG first = min(take, DADA_VOICE_RX_RING_BYTES - dev->VoiceTxTail);
                    RtlCopyMemory(rt->ScratchPcm, dev->VoiceTxRing + dev->VoiceTxTail, first);
                    if (first < take) {
                        RtlCopyMemory(rt->ScratchPcm + first, dev->VoiceTxRing, take - first);
                    }
                    dev->VoiceTxTail = (dev->VoiceTxTail + take) % DADA_VOICE_RX_RING_BYTES;
                    dev->VoiceTxCount -= take;
                }
                KeReleaseSpinLock(&dev->VoiceTxLock, irql);
                if (take > 0u) {
                    const SHORT *sp = (const SHORT *)rt->ScratchPcm;
                    ULONG pk = 0u;
                    for (ULONG k = 0; k < take / 2u; k++) {
                        LONG v = sp[k];
                        ULONG av = (ULONG)(v < 0 ? -v : v);
                        if (av > pk) pk = av;
                    }
                    if ((LONG)pk > InterlockedCompareExchange(&dev->PlayRawPeak, 0, 0)) {
                        InterlockedExchange(&dev->PlayRawPeak, (LONG)pk);
                    }
                }
            }
        } else if (pcm->Pcm && pcm->PcmSize >= DADA_AUDIO_PERIOD_BYTES) {
            ULONG off = (ULONG)InterlockedCompareExchange(&pcm->Offset, 0, 0);
            if (off >= pcm->PcmSize) off = 0u;
            ULONG first = min(DADA_AUDIO_PERIOD_BYTES, pcm->PcmSize - off);
            KeMemoryBarrier();
            RtlCopyMemory(rt->ScratchPcm, pcm->Pcm + off, first);
            if (first < DADA_AUDIO_PERIOD_BYTES) {
                RtlCopyMemory(rt->ScratchPcm + first, pcm->Pcm, DADA_AUDIO_PERIOD_BYTES - first);
            }
            InterlockedExchange(&pcm->Offset, (LONG)((off + DADA_AUDIO_PERIOD_BYTES) % pcm->PcmSize));

            da_i32 gains[2];
            for (ULONG c = 0; c < 2u; c++) {
                gains[c] = InterlockedCompareExchange(&dev->Muted[c], 0, 0)
                           ? 0
                           : InterlockedCompareExchange(&dev->GainQ30[c], 0, 0);
            }
            da_u32 raw_pk = 0u, scl_pk = 0u;
            DadaAudioScalePcm16WithPeaks(rt->ScratchPcm, DADA_AUDIO_PERIOD_BYTES, gains, &raw_pk, &scl_pk);
            if ((LONG)raw_pk > InterlockedCompareExchange(&dev->PlayRawPeak, 0, 0)) {
                InterlockedExchange(&dev->PlayRawPeak, (LONG)raw_pk);
            }
            if ((LONG)scl_pk > InterlockedCompareExchange(&dev->PlayScaledPeak, 0, 0)) {
                InterlockedExchange(&dev->PlayScaledPeak, (LONG)scl_pk);
            }
        } else {
            RtlZeroMemory(rt->ScratchPcm, DADA_AUDIO_PERIOD_BYTES);
        }
        ShmWriteWords(rt, DADA_AUDIO_PLAY_BUF_OFF + idx * DADA_AUDIO_PCM_STRIDE, rt->ScratchPcm, DADA_AUDIO_PERIOD_BYTES);
        pkt_len = DadaArBuildWriteBufferV2(
            pkt, DADA_GPR_PORT_PLAY_STREAM, DADA_IID_PLAY_WR_EP,
            idx, buf_addr, rt->MapHandle, DADA_AUDIO_PERIOD_BYTES
        );
    } else {
        pkt_len = DadaArBuildReadBufferV2(
            pkt, DADA_GPR_PORT_CAP_STREAM, DADA_IID_CAP_RD_EP,
            idx, buf_addr, rt->MapHandle, DADA_AUDIO_PERIOD_BYTES
        );
    }

    flow->Busy[idx] = TRUE;
    NTSTATUS st = GprSend(dev, rt, pkt, pkt_len);
    if (!NT_SUCCESS(st)) {
        flow->Busy[idx] = FALSE;
    } else if (dir == 0u) {
        InterlockedExchangeAdd64(&dev->PlayBytesSubmitted, DADA_AUDIO_PERIOD_BYTES);
    }
    return st;
}

static VOID DispatchGprPacket(PDADA_AUDIO_DEV dev, AUDIO_RUNTIME *rt, GPR_WAIT *wait) {
    const UCHAR *data = rt->RxBuf.Data;
    ULONG len = rt->RxBuf.Bytes;
    if (len < DADA_GPR_HDR_BYTES) return;
    ULONG hdr_bytes = ((data[0] >> 4) & 0xFu) * 4u;
    if (hdr_bytes < DADA_GPR_HDR_BYTES || hdr_bytes > len) return;

    ULONG src_port = *(const ULONG UNALIGNED *)(data + 8);
    ULONG dst_port = *(const ULONG UNALIGNED *)(data + 12);
    ULONG token = *(const ULONG UNALIGNED *)(data + 16);
    ULONG opcode = *(const ULONG UNALIGNED *)(data + 20);
    const UCHAR *payload = data + hdr_bytes;
    ULONG plen = len - hdr_bytes;
    ULONG w0 = plen >= 4u ? *(const ULONG UNALIGNED *)payload : 0u;
    ULONG w1 = plen >= 8u ? *(const ULONG UNALIGNED *)(payload + 4) : 0u;

    /* 1. Streaming data buffer completion (Playback WRITE_DONE_V2 or Capture READ_DONE_V2) */
    if (opcode == DADA_DATA_CMD_RSP_WR_SH_MEM_EP_DONE_V2 ||
        opcode == DADA_DATA_CMD_RSP_RD_SH_MEM_EP_DONE_V2 ||
        (opcode == DADA_GPR_IBASIC_RSP_RESULT &&
         (w0 == DADA_DATA_CMD_WR_SH_MEM_EP_DATA_BUF_V2 || w0 == DADA_DATA_CMD_RD_SH_MEM_EP_DATA_BUF_V2))) {
        ULONG dir = (dst_port == DADA_GPR_PORT_CAP_STREAM) ? 1u : 0u;
        ULONG exp_src = dir ? DADA_IID_CAP_RD_EP : DADA_IID_PLAY_WR_EP;
        ULONG exp_dst = dir ? DADA_GPR_PORT_CAP_STREAM : DADA_GPR_PORT_PLAY_STREAM;
        ENGINE_FLOW *flow = &rt->Flow[dir];
        PDADA_PCM_STREAM pcm = &dev->Stream[dir];
        BOOLEAN voice_rx_tap = (dir == 1u && rt->VoiceHostRxStreaming);
        BOOLEAN voice_tx_inj = (dir == 0u && rt->VoiceHostTxStreaming);
        if (token >= DADA_AUDIO_PCM_BUFFERS || !flow->Busy[token] || src_port != exp_src || dst_port != exp_dst) {
            return;
        }
        if (!flow->Streaming && !voice_rx_tap && !voice_tx_inj) {
            flow->Busy[token] = FALSE;
            return;
        }

        ULONGLONG exp_addr = rt->DspAddr + (dir ? DADA_AUDIO_CAP_BUF_OFF : DADA_AUDIO_PLAY_BUF_OFF) +
                             (ULONGLONG)token * DADA_AUDIO_PCM_STRIDE;
        ULONG dsp_st = 0u;
        ULONG bytes = DADA_AUDIO_PERIOD_BYTES;

        if (opcode == DADA_GPR_IBASIC_RSP_RESULT) {
            dsp_st = w1 ? w1 : 1u;
        } else if (dir == 1u) {
            if (plen < 20u ||
                w1 != (ULONG)exp_addr ||
                *(const ULONG UNALIGNED *)(payload + 8) != (ULONG)(exp_addr >> 32) ||
                *(const ULONG UNALIGNED *)(payload + 12) != rt->MapHandle) {
                return;
            }
            dsp_st = w0;
            bytes = *(const ULONG UNALIGNED *)(payload + 16);
            if (!dsp_st && (bytes == 0u || bytes > DADA_AUDIO_PERIOD_BYTES || (bytes % DADA_AUDIO_FRAME_BYTES) != 0u)) {
                dsp_st = 1u;
            }
            if (!dsp_st && voice_rx_tap && dev->VoiceRxRing) {
                KeMemoryBarrier();
                ULONG shm_off = DADA_AUDIO_CAP_BUF_OFF + token * DADA_AUDIO_PCM_STRIDE;
                for (ULONG i = 0; i < bytes; i += 4u) {
                    ULONG word = DadaMmioRead32(rt->Shm, shm_off + i);
                    *(ULONG *)(rt->ScratchPcm + i) = word;
                }
                KIRQL irql;
                KeAcquireSpinLock(&dev->VoiceRxLock, &irql);
                if (bytes >= DADA_VOICE_RX_RING_BYTES) {
                    dev->VoiceRxHead = dev->VoiceRxTail = dev->VoiceRxCount = 0u;
                } else {
                    if (dev->VoiceRxCount + bytes > DADA_VOICE_RX_RING_BYTES) {
                        ULONG drop = (dev->VoiceRxCount + bytes) - DADA_VOICE_RX_RING_BYTES;
                        drop = (drop + 3u) & ~3u;
                        if (drop > dev->VoiceRxCount) drop = dev->VoiceRxCount;
                        dev->VoiceRxTail = (dev->VoiceRxTail + drop) % DADA_VOICE_RX_RING_BYTES;
                        dev->VoiceRxCount -= drop;
                    }
                    ULONG first = min(bytes, DADA_VOICE_RX_RING_BYTES - dev->VoiceRxHead);
                    RtlCopyMemory(dev->VoiceRxRing + dev->VoiceRxHead, rt->ScratchPcm, first);
                    if (first < bytes) {
                        RtlCopyMemory(dev->VoiceRxRing, rt->ScratchPcm + first, bytes - first);
                    }
                    dev->VoiceRxHead = (dev->VoiceRxHead + bytes) % DADA_VOICE_RX_RING_BYTES;
                    dev->VoiceRxCount += bytes;
                }
                KeReleaseSpinLock(&dev->VoiceRxLock, irql);
                KeSetEvent(&dev->VoiceRxEvent, IO_SOUND_INCREMENT, FALSE);
            } else if (!dsp_st && pcm->Pcm && pcm->PcmSize >= DADA_AUDIO_PERIOD_BYTES &&
                flow->Streaming && (InterlockedCompareExchange(&dev->RunningMask, 0, 0) & 2)) {
                KeMemoryBarrier();
                ULONG wr_off = (ULONG)InterlockedCompareExchange(&pcm->Offset, 0, 0);
                if (wr_off >= pcm->PcmSize) wr_off = 0u;
                ULONG shm_off = DADA_AUDIO_CAP_BUF_OFF + token * DADA_AUDIO_PCM_STRIDE;
                for (ULONG i = 0; i < bytes; i += 4u) {
                    ULONG word = DadaMmioRead32(rt->Shm, shm_off + i);
                    *(ULONG *)(pcm->Pcm + wr_off) = word;
                    wr_off = (wr_off + 4u) % pcm->PcmSize;
                }
                InterlockedExchange(&pcm->Offset, (LONG)wr_off);
            }
        } else {
            if (plen < 16u ||
                w0 != (ULONG)exp_addr ||
                w1 != (ULONG)(exp_addr >> 32) ||
                *(const ULONG UNALIGNED *)(payload + 8) != rt->MapHandle) {
                return;
            }
            dsp_st = *(const ULONG UNALIGNED *)(payload + 12);
        }

        flow->Busy[token] = FALSE;
        flow->LastDoneMs = NowMs();
        if (dsp_st != 0u) {
            dev->LastGprStatus = dsp_st;
            flow->Failed = TRUE;
            return;
        }

        if (dir == 0u) InterlockedExchangeAdd64(&dev->PlayBytesCompleted, bytes);
        else InterlockedExchangeAdd64(&dev->CaptureBytesCompleted, bytes);

        if (flow->Streaming && pcm->PcmSize != 0u) {
            KIRQL irql;
            ULONGLONG before = (ULONGLONG)InterlockedExchangeAdd64(&pcm->TransferredBytes, bytes);
            KeAcquireSpinLock(&pcm->NotifyLock, &irql);
            if (pcm->NotifyEvent && pcm->NotifyBytes &&
                (before / pcm->NotifyBytes) != ((before + bytes) / pcm->NotifyBytes)) {
                KeSetEvent(pcm->NotifyEvent, IO_SOUND_INCREMENT, FALSE);
            }
            KeReleaseSpinLock(&pcm->NotifyLock, irql);
        }
        return;
    }

    /* 2. Synchronous control command response */
    if (wait && !wait->Matched && token == wait->Token &&
        src_port == wait->SrcPort && dst_port == wait->DstPort) {
        if (opcode == DADA_GPR_IBASIC_RSP_RESULT && plen >= 8u && w0 == wait->Opcode &&
            (wait->RspOpcode == 0u || w1 != 0u)) {
            wait->Matched = TRUE;
            wait->Status = w1;
            dev->LastGprStatus = w1;
            return;
        }
        BOOLEAN four_byte_rsp = (opcode == DADA_APM_CMD_RSP_SHARED_MEM_MAP_REGIONS ||
                                 opcode == DADA_APM_CMD_RSP_GET_SPF_STATE);
        if (wait->RspOpcode != 0u && opcode == wait->RspOpcode &&
            plen >= (four_byte_rsp ? 4u : 8u)) {
            wait->Matched = TRUE;
            wait->Value = w0;
            wait->Status = four_byte_rsp ? 0u : w1;
            dev->LastGprStatus = wait->Status;
            return;
        }
    }
}

static VOID PumpEngine(PDADA_AUDIO_DEV dev, AUDIO_RUNTIME *rt, GPR_WAIT *wait, ULONG rx_wait_ms) {
    if (rt->Mic) DadaMicPoll(rt->Mic);
    if (GprPop(rt, rx_wait_ms)) {
        DispatchGprPacket(dev, rt, wait);
        while (GprPop(rt, 0u)) {
            DispatchGprPacket(dev, rt, wait);
        }
    }
    LONG running = InterlockedCompareExchange(&dev->RunningMask, 0, 0);
    for (ULONG dir = 0; dir < 2u; dir++) {
        ENGINE_FLOW *flow = &rt->Flow[dir];
        BOOLEAN voice_rx_tap = (dir == 1u && rt->VoiceHostRxStreaming);
        BOOLEAN voice_tx_inj = (dir == 0u && rt->VoiceHostTxStreaming);
        if (dev->Stopping) continue;
        if (!voice_rx_tap && !voice_tx_inj && (!flow->Streaming || flow->Failed || !(running & (1L << dir)))) continue;
        for (ULONG i = 0; i < DADA_AUDIO_PCM_BUFFERS; i++) {
            if (!flow->Busy[i] && !NT_SUCCESS(SubmitDataBuffer(dev, rt, dir, i))) {
                if (!voice_rx_tap && !voice_tx_inj) flow->Failed = TRUE;
            }
        }
    }
}

static VOID MicPumpCallback(PDADA_AUDIO_DEV dev, PVOID ctx) {
    PumpEngine(dev, (AUDIO_RUNTIME *)ctx, NULL, 0u);
}

static NTSTATUS TransactGpr(
    PDADA_AUDIO_DEV dev,
    AUDIO_RUNTIME *rt,
    const UCHAR *pkt,
    ULONG pkt_len,
    ULONG rsp_opcode,
    ULONG timeout_ms,
    ULONG *dsp_status_out,
    ULONG *value_out
) {
    GPR_WAIT wait;
    RtlZeroMemory(&wait, sizeof(wait));
    wait.Token = *(const ULONG UNALIGNED *)(pkt + 16);
    wait.Opcode = *(const ULONG UNALIGNED *)(pkt + 20);
    wait.RspOpcode = rsp_opcode;
    wait.SrcPort = *(const ULONG UNALIGNED *)(pkt + 12);
    wait.DstPort = *(const ULONG UNALIGNED *)(pkt + 8);
    if (dsp_status_out) *dsp_status_out = MAXULONG;
    if (value_out) *value_out = 0u;

    if (!rt->CleanupMode &&
        (dev->Stopping ||
         (!rt->VoiceMode && !(InterlockedCompareExchange(&dev->RunningMask, 0, 0) & (1L << rt->CurrentDir))))) {
        return STATUS_CANCELLED;
    }

    NTSTATUS st = GprSend(dev, rt, pkt, pkt_len);
    if (!NT_SUCCESS(st)) {
        if (!rt->CleanupMode && dev->FailStep == 0u) {
            dev->FailStep = rt->CurrentStep;
            dev->FailGprOpcode = wait.Opcode;
            dev->FailGprStatus = (ULONG)st;
        }
        return st;
    }

    LONGLONG start = NowMs();
    while (!wait.Matched) {
        PumpEngine(dev, rt, &wait, 2u);
        if (wait.Matched) break;
        if (!rt->CleanupMode &&
            (dev->Stopping ||
             (!rt->VoiceMode && !(InterlockedCompareExchange(&dev->RunningMask, 0, 0) & (1L << rt->CurrentDir))))) {
            return STATUS_CANCELLED;
        }
        if (NowMs() - start > (LONGLONG)timeout_ms) {
            if (!rt->CleanupMode && dev->FailStep == 0u) {
                dev->FailStep = rt->CurrentStep;
                dev->FailGprOpcode = wait.Opcode;
                dev->FailGprStatus = (ULONG)STATUS_IO_TIMEOUT;
            }
            return STATUS_IO_TIMEOUT;
        }
    }

    if (dsp_status_out) *dsp_status_out = wait.Status;
    if (value_out) *value_out = wait.Value;
    if (wait.Status != 0u && !rt->CleanupMode && dev->FailStep == 0u) {
        dev->FailStep = rt->CurrentStep;
        dev->FailGprOpcode = wait.Opcode;
        dev->FailGprStatus = wait.Status;
    }
    return wait.Status == 0u ? STATUS_SUCCESS : STATUS_UNSUCCESSFUL;
}

static NTSTATUS RequestLpassCorePower(PDADA_AUDIO_DEV dev, AUDIO_RUNTIME *rt, BOOLEAN enable) {
    UCHAR pkt[64];
    ULONG dsp_st = 0u;
    if (enable) rt->CurrentStep = 0x07u;
    ULONG len = DadaArBuildPrmHwCore(
        pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken,
        enable ? 1 : 0, 0x08001032u /* PARAM_ID_RSC_HW_CORE */, DADA_Q6PRM_HW_CORE_LPASS
    );
    NTSTATUS st = TransactGpr(
        dev, rt, pkt, len,
        enable ? DADA_PRM_CMD_RSP_REQUEST_HW_RSC : DADA_PRM_CMD_RSP_RELEASE_HW_RSC,
        2000u, &dsp_st, NULL
    );
    if (NT_SUCCESS(st)) rt->LpassCoreOn = enable;
    return st;
}

static NTSTATUS EnsureSpfReadyAndLpassPowered(PDADA_AUDIO_DEV dev, AUDIO_RUNTIME *rt) {
    UCHAR pkt[32];
    for (ULONG attempt = 0; attempt < 20u; attempt++) {
        if (dev->Stopping) return STATUS_CANCELLED;
        ULONG dsp_st = 0u, state = 0u;
        rt->CurrentStep = 0x06u;
        ULONG len = DadaArBuildGetSpfState(pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken);
        NTSTATUS st = TransactGpr(dev, rt, pkt, len, DADA_APM_CMD_RSP_GET_SPF_STATE, 250u, &dsp_st, &state);
        if (st == STATUS_CANCELLED) return st;
        if (NT_SUCCESS(st) && state == 1u) {
            return RequestLpassCorePower(dev, rt, TRUE);
        }
        dev->FailStep = 0u;
        dev->FailGprOpcode = 0u;
        dev->FailGprStatus = 0u;
        DadaSleepMs(100);
    }
    if (dev->FailStep == 0u) {
        dev->FailStep = 0x06u;
        dev->FailGprOpcode = DADA_APM_CMD_GET_SPF_STATE;
        dev->FailGprStatus = (ULONG)STATUS_DEVICE_NOT_READY;
    }
    return STATUS_DEVICE_NOT_READY;
}

static NTSTATUS MapSharedDmaPool(PDADA_AUDIO_DEV dev, AUDIO_RUNTIME *rt) {
    UCHAR pkt[64];
    ULONG dsp_st = 0u, handle = 0u;
    rt->CurrentStep = 0x08u;
    ULONG len = DadaArBuildMapRegions(pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken, rt->DspAddr, DADA_AUDIO_SHM_SIZE);
    rt->MapPending = TRUE;
    NTSTATUS st = TransactGpr(dev, rt, pkt, len, DADA_APM_CMD_RSP_SHARED_MEM_MAP_REGIONS, 2500u, &dsp_st, &handle);
    if (!NT_SUCCESS(st) || handle == 0u) {
        if (NT_SUCCESS(st) || st != STATUS_IO_TIMEOUT) rt->MapPending = FALSE;
        return NT_SUCCESS(st) ? STATUS_UNSUCCESSFUL : st;
    }
    rt->MapHandle = handle;
    rt->MapPending = FALSE;
    dev->ShmMapHandle = handle;
    return STATUS_SUCCESS;
}

static VOID UnmapSharedDmaPool(PDADA_AUDIO_DEV dev, AUDIO_RUNTIME *rt) {
    if (!rt->MapHandle) return;
    UCHAR pkt[48];
    ULONG dsp_st = 0u;
    rt->CleanupMode = TRUE;
    ULONG len = DadaArBuildUnmapRegions(pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken, rt->MapHandle);
    if (NT_SUCCESS(TransactGpr(dev, rt, pkt, len, 0u, 2000u, &dsp_st, NULL)) && dsp_st == 0u) {
        rt->MapHandle = 0u;
        rt->MapPending = FALSE;
        dev->ShmMapHandle = 0u;
    }
}

static NTSTATUS RequestPlayMi2sClock(PDADA_AUDIO_DEV dev, AUDIO_RUNTIME *rt, BOOLEAN enable) {
    UCHAR pkt[96];
    ULONG dsp_st = 0u;
    ULONG len = DadaArBuildPrmClk(
        pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken,
        enable ? 1 : 0, 0x102u /* CLOCK_ID_SEC_MI2S_IBIT */,
        DADA_AUDIO_MI2S_BCLK_HZ, 1u /* CLOCK_ATTRIBUTE_COUPLE_NO */
    );
    NTSTATUS st = TransactGpr(
        dev, rt, pkt, len,
        enable ? DADA_PRM_CMD_RSP_REQUEST_HW_RSC : DADA_PRM_CMD_RSP_RELEASE_HW_RSC,
        2000u, &dsp_st, NULL
    );
    if (NT_SUCCESS(st)) rt->PlayClkOn = enable;
    return st;
}

static NTSTATUS RequestCapturePrmResources(PDADA_AUDIO_DEV dev, AUDIO_RUNTIME *rt, BOOLEAN enable) {
    static const ULONG kParams[4] = { 0x08001A6Eu, 0x08001032u, 0x0800102Cu, 0x0800102Cu };
    static const ULONG kValues[4] = { 1u, 2u, 0x30Cu /* TX_CORE_MCLK */, 0x307u /* VA_CORE_MCLK */ };
    for (ULONG step = 0; step < 4u; step++) {
        ULONG idx = enable ? step : (3u - step);
        if (!enable && !(rt->MicClocksMask & (1u << idx))) continue;
        if (enable) rt->CurrentStep = 0x30u + idx;
        UCHAR pkt[96];
        ULONG len = (idx < 2u)
            ? DadaArBuildPrmHwCore(pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken, enable ? 1 : 0, kParams[idx], kValues[idx])
            : DadaArBuildPrmClk(pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken, enable ? 1 : 0, kValues[idx], 19200000u, 1u);
        ULONG dsp_st = 0u;
        NTSTATUS st = TransactGpr(
            dev, rt, pkt, len,
            enable ? DADA_PRM_CMD_RSP_REQUEST_HW_RSC : DADA_PRM_CMD_RSP_RELEASE_HW_RSC,
            2000u, &dsp_st, NULL
        );
        if (!NT_SUCCESS(st)) {
            if (enable) return st;
        } else if (enable) {
            rt->MicClocksMask |= (1u << idx);
        } else {
            rt->MicClocksMask &= ~(1u << idx);
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS OpenAndStartPlaybackFlow(PDADA_AUDIO_DEV dev, AUDIO_RUNTIME *rt) {
    ENGINE_FLOW *flow = &rt->Flow[0];
    rt->CurrentDir = 0u;
    rt->CleanupMode = FALSE;

    /* Strict hardware bringup order from experience/audio.md:
     * 1. Probe CS35L43 while muted -> 2. Mux Secondary MI2S SD1 pins -> 3. Request PRM 1.536 MHz IBIT
     * -> 4. Inline APM_CMD_GRAPH_OPEN / SetCfg / Prepare / Start -> 5. Submit initial PCM buffers so BCLK/WS toggle
     * -> 6. Configure CS35L43 PLL & unmute at conservative 10 dB gain! */
    rt->CurrentStep = 0x10u;
    NTSTATUS st = dev->AmpsProbed ? STATUS_SUCCESS : DadaI2cAndAmpsInit(dev);
    if (!NT_SUCCESS(st)) return st;

    DadaMi2sPinsConfigure(dev, TRUE);
    rt->CurrentStep = 0x11u;
    st = RequestPlayMi2sClock(dev, rt, TRUE);
    if (!NT_SUCCESS(st)) return st;

    rt->CurrentStep = 0x12u;
    ULONG dsp_st = 0u;
    ULONG len = DadaArBuildGraphOpenPlayback(rt->GraphOpenPkt, sizeof(rt->GraphOpenPkt), ++rt->NextToken);
    st = TransactGpr(dev, rt, rt->GraphOpenPkt, len, 0u, 3000u, &dsp_st, NULL);
    if (!NT_SUCCESS(st)) return st;
    flow->GraphOpen = TRUE;
    InterlockedExchange(&dev->PlayGraphOpen, 1);

    UCHAR pkt[160];
    for (ULONG s = 0; s < DADA_PLAY_SET_CFG_COUNT; s++) {
        rt->CurrentStep = 0x13u + s;
        len = DadaArBuildPlaybackSetCfg(s, ++rt->NextToken, pkt, sizeof(pkt));
        st = TransactGpr(dev, rt, pkt, len, 0u, 2000u, &dsp_st, NULL);
        if (!NT_SUCCESS(st)) return st;
    }

    static const da_u32 kPlaySgs[2] = { DADA_SG_PLAY_STREAM, DADA_SG_PLAY_DEVICE };
    rt->CurrentStep = 0x20u;
    len = DadaArBuildGraphMgmt(pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken, DADA_APM_CMD_GRAPH_PREPARE, kPlaySgs, 2u);
    st = TransactGpr(dev, rt, pkt, len, 0u, 2500u, &dsp_st, NULL);
    if (!NT_SUCCESS(st)) return st;

    rt->CurrentStep = 0x21u;
    len = DadaArBuildGraphMgmt(pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken, DADA_APM_CMD_GRAPH_START, kPlaySgs, 2u);
    st = TransactGpr(dev, rt, pkt, len, 0u, 2500u, &dsp_st, NULL);
    if (!NT_SUCCESS(st)) return st;

    flow->Streaming = TRUE;
    flow->Failed = FALSE;
    flow->LastDoneMs = NowMs();
    rt->CurrentStep = 0x22u;
    for (ULONG i = 0; i < DADA_AUDIO_PCM_BUFFERS; i++) {
        st = SubmitDataBuffer(dev, rt, 0u, i);
        if (!NT_SUCCESS(st)) return st;
    }

    /* Let I2S_SINK start clocking BCLK/WS before locking CS35L43 PLL; pump ADSP during amp bring-up. */
    DadaSleepMs(5);
    PumpEngine(dev, rt, NULL, 0u);
    rt->CurrentStep = 0x23u;
    st = DadaCs35l43StartStream(dev, MicPumpCallback, rt);
    if (!NT_SUCCESS(st) && dev->FailStep == 0u) {
        dev->FailStep = rt->CurrentStep;
        dev->FailGprStatus = (ULONG)st;
    }
    return st;
}

static NTSTATUS OpenAndStartCaptureFlow(PDADA_AUDIO_DEV dev, AUDIO_RUNTIME *rt) {
    ENGINE_FLOW *flow = &rt->Flow[1];
    rt->CurrentDir = 1u;
    rt->CleanupMode = FALSE;

    NTSTATUS st = RequestCapturePrmResources(dev, rt, TRUE);
    if (!NT_SUCCESS(st)) return st;

    rt->CurrentStep = 0x34u;
    st = DadaMicStart(dev, &rt->Mic, MicPumpCallback, rt);
    if (!NT_SUCCESS(st)) {
        if (dev->FailStep == 0u) {
            dev->FailStep = rt->CurrentStep;
            dev->FailGprStatus = (ULONG)st;
        }
        return st;
    }

    rt->CurrentStep = 0x35u;
    ULONG dsp_st = 0u;
    ULONG len = DadaArBuildGraphOpenCapture(rt->GraphOpenPkt, sizeof(rt->GraphOpenPkt), ++rt->NextToken);
    st = TransactGpr(dev, rt, rt->GraphOpenPkt, len, 0u, 3000u, &dsp_st, NULL);
    if (!NT_SUCCESS(st)) return st;
    flow->GraphOpen = TRUE;
    InterlockedExchange(&dev->CaptureGraphOpen, 1);

    UCHAR pkt[160];
    for (ULONG s = 0; s < DADA_CAP_SET_CFG_COUNT; s++) {
        rt->CurrentStep = 0x36u + s;
        len = DadaArBuildCaptureSetCfg(s, ++rt->NextToken, pkt, sizeof(pkt));
        st = TransactGpr(dev, rt, pkt, len, 0u, 2000u, &dsp_st, NULL);
        if (!NT_SUCCESS(st)) return st;
    }

    static const da_u32 kCapSgs[2] = { DADA_SG_CAP_DEVICE, DADA_SG_CAP_STREAM };
    rt->CurrentStep = 0x40u;
    len = DadaArBuildGraphMgmt(pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken, DADA_APM_CMD_GRAPH_PREPARE, kCapSgs, 2u);
    st = TransactGpr(dev, rt, pkt, len, 0u, 2500u, &dsp_st, NULL);
    if (!NT_SUCCESS(st)) return st;

    rt->CurrentStep = 0x41u;
    len = DadaArBuildGraphMgmt(pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken, DADA_APM_CMD_GRAPH_START, kCapSgs, 2u);
    st = TransactGpr(dev, rt, pkt, len, 0u, 2500u, &dsp_st, NULL);
    if (!NT_SUCCESS(st)) return st;

    /* Queue capture READ_SH_MEM_EP buffers ONLY AFTER graph is started */
    flow->Streaming = TRUE;
    flow->Failed = FALSE;
    flow->LastDoneMs = NowMs();
    rt->CurrentStep = 0x42u;
    for (ULONG i = 0; i < DADA_AUDIO_PCM_BUFFERS; i++) {
        st = SubmitDataBuffer(dev, rt, 1u, i);
        if (!NT_SUCCESS(st)) return st;
    }
    return STATUS_SUCCESS;
}

static VOID StopFlow(PDADA_AUDIO_DEV dev, AUDIO_RUNTIME *rt, ULONG dir) {
    ENGINE_FLOW *flow = &rt->Flow[dir];
    rt->CurrentDir = dir;
    rt->CleanupMode = TRUE;
    flow->Streaming = FALSE;
    flow->Failed = TRUE;

    /* Strict power-down order for playback: mute CS35L43 FIRST while BCLK is still alive! */
    if (dir == 0u) {
        DadaCs35l43MuteStream(dev);
    }

    if (flow->GraphOpen) {
        UCHAR pkt[96];
        ULONG dsp_st = 0u;
        const da_u32 sgs[2] = {
            dir ? DADA_SG_CAP_DEVICE : DADA_SG_PLAY_STREAM,
            dir ? DADA_SG_CAP_STREAM : DADA_SG_PLAY_DEVICE
        };
        ULONG len = DadaArBuildGraphMgmt(pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken, DADA_APM_CMD_GRAPH_STOP, sgs, 2u);
        (VOID)TransactGpr(dev, rt, pkt, len, 0u, 2000u, &dsp_st, NULL);
        len = DadaArBuildGraphMgmt(pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken, DADA_APM_CMD_GRAPH_CLOSE, sgs, 2u);
        (VOID)TransactGpr(dev, rt, pkt, len, 0u, 2000u, &dsp_st, NULL);
    }

    if (dir == 1u) {
        if (rt->Mic) {
            DadaMicStop(dev, rt->Mic);
            rt->Mic = NULL;
        }
        (VOID)RequestCapturePrmResources(dev, rt, FALSE);
        InterlockedExchange(&dev->CaptureGraphOpen, 0);
    } else {
        if (rt->PlayClkOn) (VOID)RequestPlayMi2sClock(dev, rt, FALSE);
        DadaMi2sPinsConfigure(dev, FALSE);
        InterlockedExchange(&dev->PlayGraphOpen, 0);
    }

    RtlZeroMemory(flow, sizeof(*flow));
    rt->CleanupMode = FALSE;
}

static VOID FillVoiceReply(
    PDADA_AUDIO_DEV dev,
    const AUDIO_RUNTIME *rt,
    NTSTATUS status,
    ULONG fail_step,
    ULONG spf_state,
    DADA_AUDIO_VOICE_REPLY *out
) {
    RtlZeroMemory(out, sizeof(*out));
    out->Size = sizeof(*out);
    out->Version = DADA_AUDIO_VOICE_ABI_VERSION;
    out->Status = (da_i32)status;
    out->VoiceActive = (rt && rt->VoiceActive) ? 1u : 0u;
    out->FailStep = fail_step;
    out->LastGprOpcode = dev ? dev->LastGprOpcode : 0u;
    out->LastGprStatus = dev ? dev->LastGprStatus : 0u;
    out->Route = rt ? rt->VoiceRoute : DADA_VOICE_ROUTE_EARPIECE;
    out->MicMuted = rt ? rt->VoiceMicMuted : 0u;
    out->RxMuted = rt ? rt->VoiceRxMuted : 0u;
    out->PersistRegistered = rt ? rt->VoicePersistCount : 0u;
    out->SpfState = spf_state;
}

static VOID StopVoiceSession(PDADA_AUDIO_DEV dev, AUDIO_RUNTIME *rt) {
    BOOLEAN prev_cleanup = rt->CleanupMode;
    BOOLEAN prev_voice_mode = rt->VoiceMode;
    rt->CleanupMode = TRUE;
    rt->VoiceMode = TRUE;

    /* Strict power-down order:
     * 1. Mute CS35L43 FIRST while MI2S BCLK is still running!
     * 2. Stop voice subgraphs (if started)
     * 3. Stop & close hardware backends 0x4009 & 0x4002 (if opened)
     * 4. Reverse-deregister all persistent calibration blocks (retain DMA on ANY failure!)
     * 5. Close voice subgraphs (if opened)
     * 6. Stop WCD9395 mic & release PRM clocks / MI2S pins */
    if (dev->AmpsActive) {
        DadaCs35l43MuteStream(dev);
    }

    UCHAR pkt[160];
    ULONG dsp_st = 0u;

    if (rt->VoiceHostRxStreaming) {
        rt->VoiceHostRxStreaming = FALSE;
        InterlockedExchange(&dev->VoiceHostRxActive, 0);
        KeSetEvent(&dev->VoiceRxEvent, IO_NO_INCREMENT, FALSE);
        for (ULONG i = 0; i < DADA_AUDIO_PCM_BUFFERS; i++) {
            rt->Flow[1].Busy[i] = FALSE;
        }
    }
    if (rt->VoiceHostTxStreaming) {
        rt->VoiceHostTxStreaming = FALSE;
        InterlockedExchange(&dev->VoiceHostTxActive, 0);
        for (ULONG i = 0; i < DADA_AUDIO_PCM_BUFFERS; i++) {
            rt->Flow[0].Busy[i] = FALSE;
        }
    }

    if (rt->VoiceStarted && rt->VoiceSgCount > 0u) {
        ULONG len = DadaArBuildGraphMgmt(
            pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken,
            DADA_APM_CMD_GRAPH_STOP, rt->VoiceSgs, rt->VoiceSgCount
        );
        (VOID)TransactGpr(dev, rt, pkt, len, 0u, 3000u, &dsp_st, NULL);
        rt->VoiceStarted = FALSE;
    }

    if (rt->VoiceBeStarted) {
        da_u32 be_stop[4];
        ULONG be_cnt = 0u;
        if (rt->VoiceHostTxOpen) be_stop[be_cnt++] = DADA_SG_PLAY_STREAM;
        if (rt->VoiceHostRxOpen) be_stop[be_cnt++] = DADA_SG_CAP_STREAM;
        be_stop[be_cnt++] = DADA_SG_CAP_DEVICE;
        be_stop[be_cnt++] = DADA_SG_PLAY_DEVICE;
        ULONG len = DadaArBuildGraphMgmt(
            pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken,
            DADA_APM_CMD_GRAPH_STOP, be_stop, be_cnt
        );
        (VOID)TransactGpr(dev, rt, pkt, len, 0u, 2500u, &dsp_st, NULL);
        rt->VoiceBeStarted = FALSE;
    }

    if (rt->VoiceHostTxOpen) {
        const da_u32 sg = DADA_SG_PLAY_STREAM;
        ULONG len = DadaArBuildGraphMgmt(
            pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken,
            DADA_APM_CMD_GRAPH_CLOSE, &sg, 1u
        );
        (VOID)TransactGpr(dev, rt, pkt, len, 0u, 2500u, &dsp_st, NULL);
        rt->VoiceHostTxOpen = FALSE;
    }

    if (rt->VoiceHostRxOpen) {
        const da_u32 sg = DADA_SG_CAP_STREAM;
        ULONG len = DadaArBuildGraphMgmt(
            pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken,
            DADA_APM_CMD_GRAPH_CLOSE, &sg, 1u
        );
        (VOID)TransactGpr(dev, rt, pkt, len, 0u, 2500u, &dsp_st, NULL);
        rt->VoiceHostRxOpen = FALSE;
    }

    if (rt->VoiceCapBeOpen) {
        const da_u32 sg = DADA_SG_CAP_DEVICE;
        ULONG len = DadaArBuildGraphMgmt(
            pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken,
            DADA_APM_CMD_GRAPH_CLOSE, &sg, 1u
        );
        (VOID)TransactGpr(dev, rt, pkt, len, 0u, 2500u, &dsp_st, NULL);
        rt->VoiceCapBeOpen = FALSE;
        InterlockedExchange(&dev->CaptureGraphOpen, 0);
    }

    if (rt->VoicePlayBeOpen) {
        const da_u32 sg = DADA_SG_PLAY_DEVICE;
        ULONG len = DadaArBuildGraphMgmt(
            pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken,
            DADA_APM_CMD_GRAPH_CLOSE, &sg, 1u
        );
        (VOID)TransactGpr(dev, rt, pkt, len, 0u, 2500u, &dsp_st, NULL);
        rt->VoicePlayBeOpen = FALSE;
        InterlockedExchange(&dev->PlayGraphOpen, 0);
    }

    for (LONG i = (LONG)rt->VoicePersistCount - 1; i >= 0; i--) {
        ULONG len = DadaArBuildOobCmdPacket(
            pkt, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, ++rt->NextToken,
            DADA_APM_CMD_DEREGISTER_SHARED_CFG,
            rt->VoicePersistAddr[i], rt->MapHandle, rt->VoicePersistLen[i]
        );
        dsp_st = MAXULONG;
        NTSTATUS st = TransactGpr(dev, rt, pkt, len, 0u, 3000u, &dsp_st, NULL);
        if (!NT_SUCCESS(st) || dsp_st != 0u) {
            rt->VoiceDeregFailed = TRUE;
        }
    }
    rt->VoicePersistCount = 0u;

    if (rt->VoiceOpen && rt->VoiceSgCount > 0u) {
        ULONG len = DadaArBuildGraphMgmt(
            pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken,
            DADA_APM_CMD_GRAPH_CLOSE, rt->VoiceSgs, rt->VoiceSgCount
        );
        (VOID)TransactGpr(dev, rt, pkt, len, 0u, 3000u, &dsp_st, NULL);
        rt->VoiceOpen = FALSE;
    }

    if (rt->Mic) {
        DadaMicStop(dev, rt->Mic);
        rt->Mic = NULL;
    }
    if (rt->MicClocksMask) {
        (VOID)RequestCapturePrmResources(dev, rt, FALSE);
    }
    if (rt->PlayClkOn) {
        (VOID)RequestPlayMi2sClock(dev, rt, FALSE);
    }
    DadaMi2sPinsConfigure(dev, FALSE);

    rt->VoiceActive = FALSE;
    rt->VoiceSgCount = 0u;
    rt->VoiceTxVolCount = 0u;
    InterlockedExchange(&dev->VoiceActive, 0);
    rt->VoiceMode = prev_voice_mode;
    rt->CleanupMode = prev_cleanup;
}

static NTSTATUS StartVoiceSession(
    PDADA_AUDIO_DEV dev,
    AUDIO_RUNTIME *rt,
    const DADA_AUDIO_VOICE_START_REQ *req,
    const UCHAR *payload,
    ULONG payload_bytes,
    ULONG *fail_step_out,
    ULONG *spf_state_out
) {
    BOOLEAN probe_only = (req->Flags & DADA_VOICE_FLAG_PROBE_ONLY) != 0u;
    BOOLEAN open_backends = !probe_only || ((req->Flags & DADA_VOICE_FLAG_PROBE_WITH_BE) != 0u);
    BOOLEAN host_rx = open_backends && (((req->Flags & DADA_VOICE_FLAG_HOST_RX) != 0u) ||
                                        (req->Route == DADA_VOICE_ROUTE_HOST_PCM) ||
                                        (req->Route == DADA_VOICE_ROUTE_HOST_DUPLEX));
    BOOLEAN host_tx = open_backends && (((req->Flags & DADA_VOICE_FLAG_HOST_TX) != 0u) ||
                                        (req->Route == DADA_VOICE_ROUTE_HOST_DUPLEX));
    ULONG fail_step = 0u;
    ULONG spf_state = 0u;
    NTSTATUS st = STATUS_SUCCESS;
    ULONG dsp_st = 0u;
    UCHAR pkt[400];

    if (fail_step_out) *fail_step_out = 0u;
    if (spf_state_out) *spf_state_out = 0u;

    /* Cleanly suspend any active media streams while keeping dev->RunningMask intact
     * so Windows WaveRT streams resume automatically as soon as the voice call ends. */
    if (rt->VoiceActive || rt->VoiceOpen || rt->VoicePersistCount > 0u) {
        StopVoiceSession(dev, rt);
    }
    if (!probe_only) {
        for (ULONG dir = 0; dir < 2u; dir++) {
            if (rt->Flow[dir].GraphOpen || rt->Flow[dir].Streaming) {
                StopFlow(dev, rt, dir);
            }
            if (dir == 1u && dev->Stream[dir].Pcm && dev->Stream[dir].PcmSize) {
                RtlZeroMemory(dev->Stream[dir].Pcm, dev->Stream[dir].PcmSize);
            }
            KeSetEvent(&dev->Stream[dir].IdleEvent, IO_NO_INCREMENT, FALSE);
        }
        rt->VoiceSilentLastMs = NowMs();
    }

    rt->VoiceMode = TRUE;
    rt->CleanupMode = FALSE;
    dev->FailStep = 0u;
    dev->FailGprOpcode = 0u;
    dev->FailGprStatus = 0u;

    /* Step 0x50: Verify SPF state == 1 */
    rt->CurrentStep = 0x50u;
    ULONG len = DadaArBuildGetSpfState(pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken);
    st = TransactGpr(dev, rt, pkt, len, DADA_APM_CMD_RSP_GET_SPF_STATE, 1000u, &dsp_st, &spf_state);
    if (spf_state_out) *spf_state_out = spf_state;
    if (!NT_SUCCESS(st) || spf_state != 1u) {
        fail_step = 0x50u;
        if (NT_SUCCESS(st)) st = STATUS_DEVICE_NOT_READY;
        goto fail;
    }

    rt->VoiceSgCount = req->SubgraphCount;
    RtlCopyMemory(rt->VoiceSgs, req->Subgraphs, req->SubgraphCount * sizeof(da_u32));
    rt->VoiceTxVolCount = req->TxVolCount;
    if (req->TxVolCount > 0u) {
        RtlCopyMemory(rt->VoiceTxVolIids, req->TxVolIids, req->TxVolCount * sizeof(da_u32));
    }
    rt->VoiceRoute = req->Route;
    rt->VoiceMicMuted = req->MicMuted ? 1u : 0u;
    rt->VoiceRxMuted = req->RxMuted ? 1u : 0u;

    /* For real call audio (non-probe), prepare pure hardware backends 0x4002 & 0x4009 FIRST
     * so voice-rx/connections.bin (0x4615:1 -> 0x6010:2) and voice-tx/connections.bin (0x6091:1 -> 0x43af:2)
     * can bind to already-opened backend modules. */
    if (open_backends) {
        rt->CurrentStep = 0x51u;
        st = dev->AmpsProbed ? STATUS_SUCCESS : DadaI2cAndAmpsInit(dev);
        if (!NT_SUCCESS(st)) { fail_step = 0x51u; goto fail; }

        DadaMi2sPinsConfigure(dev, TRUE);
        rt->CurrentStep = 0x52u;
        st = RequestPlayMi2sClock(dev, rt, TRUE);
        if (!NT_SUCCESS(st)) { fail_step = 0x52u; goto fail; }

        rt->CurrentStep = 0x53u;
        st = RequestCapturePrmResources(dev, rt, TRUE);
        if (!NT_SUCCESS(st)) { fail_step = 0x53u; goto fail; }

        rt->CurrentStep = 0x54u;
        st = DadaMicStart(dev, &rt->Mic, MicPumpCallback, rt);
        if (!NT_SUCCESS(st)) { fail_step = 0x54u; goto fail; }

        rt->CurrentStep = 0x55u;
        if (host_rx) {
            len = DadaArBuildGraphOpenPlayBackendWithTap(rt->GraphOpenPkt, sizeof(rt->GraphOpenPkt), ++rt->NextToken);
            st = TransactGpr(dev, rt, rt->GraphOpenPkt, len, 0u, 3000u, &dsp_st, NULL);
        } else {
            len = DadaArBuildGraphOpenPlayBackend(pkt, sizeof(pkt), ++rt->NextToken);
            st = TransactGpr(dev, rt, pkt, len, 0u, 3000u, &dsp_st, NULL);
        }
        if (!NT_SUCCESS(st)) { fail_step = 0x55u; goto fail; }
        rt->VoicePlayBeOpen = TRUE;
        if (host_rx) rt->VoiceHostRxOpen = TRUE;
        InterlockedExchange(&dev->PlayGraphOpen, 1);

        for (ULONG s = 0; s < 3u; s++) {
            rt->CurrentStep = 0x56u;
            len = DadaArBuildPlaybackSetCfg(s, ++rt->NextToken, pkt, sizeof(pkt));
            st = TransactGpr(dev, rt, pkt, len, 0u, 2000u, &dsp_st, NULL);
            if (!NT_SUCCESS(st)) { fail_step = 0x56u; goto fail; }
        }
        if (host_rx) {
            for (ULONG s = 3u; s < DADA_CAP_SET_CFG_COUNT; s++) {
                rt->CurrentStep = 0x56u;
                len = DadaArBuildCaptureSetCfg(s, ++rt->NextToken, pkt, sizeof(pkt));
                st = TransactGpr(dev, rt, pkt, len, 0u, 2000u, &dsp_st, NULL);
                if (!NT_SUCCESS(st)) { fail_step = 0x56u; goto fail; }
            }
        }

        rt->CurrentStep = 0x57u;
        if (host_tx) {
            len = DadaArBuildGraphOpenCapBackendWithHostTx(rt->GraphOpenPkt, sizeof(rt->GraphOpenPkt), ++rt->NextToken);
            st = TransactGpr(dev, rt, rt->GraphOpenPkt, len, 0u, 3000u, &dsp_st, NULL);
        } else {
            len = DadaArBuildGraphOpenCapBackend(pkt, sizeof(pkt), ++rt->NextToken);
            st = TransactGpr(dev, rt, pkt, len, 0u, 3000u, &dsp_st, NULL);
        }
        if (!NT_SUCCESS(st)) { fail_step = 0x57u; goto fail; }
        rt->VoiceCapBeOpen = TRUE;
        if (host_tx) rt->VoiceHostTxOpen = TRUE;
        InterlockedExchange(&dev->CaptureGraphOpen, 1);

        for (ULONG s = 0; s < 3u; s++) {
            rt->CurrentStep = 0x58u;
            len = DadaArBuildCaptureSetCfg(s, ++rt->NextToken, pkt, sizeof(pkt));
            st = TransactGpr(dev, rt, pkt, len, 0u, 2000u, &dsp_st, NULL);
            if (!NT_SUCCESS(st)) { fail_step = 0x58u; goto fail; }
        }
        if (host_tx) {
            for (ULONG s = 0; s < 2u; s++) {
                rt->CurrentStep = 0x58u;
                len = DadaArBuildSalSetCfg(s, ++rt->NextToken, pkt, sizeof(pkt));
                st = TransactGpr(dev, rt, pkt, len, 0u, 2000u, &dsp_st, NULL);
                if (!NT_SUCCESS(st)) { fail_step = 0x58u; goto fail; }
            }
            for (ULONG s = 3u; s < DADA_PLAY_SET_CFG_COUNT; s++) {
                rt->CurrentStep = 0x58u;
                len = DadaArBuildPlaybackSetCfg(s, ++rt->NextToken, pkt, sizeof(pkt));
                st = TransactGpr(dev, rt, pkt, len, 0u, 2000u, &dsp_st, NULL);
                if (!NT_SUCCESS(st)) { fail_step = 0x58u; goto fail; }
            }
        }

        da_u32 be_prep[4];
        ULONG be_prep_cnt = 0u;
        be_prep[be_prep_cnt++] = DADA_SG_PLAY_DEVICE;
        be_prep[be_prep_cnt++] = DADA_SG_CAP_DEVICE;
        if (host_rx) be_prep[be_prep_cnt++] = DADA_SG_CAP_STREAM;
        if (host_tx) be_prep[be_prep_cnt++] = DADA_SG_PLAY_STREAM;
        rt->CurrentStep = 0x59u;
        len = DadaArBuildGraphMgmt(
            pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken, DADA_APM_CMD_GRAPH_PREPARE,
            be_prep, be_prep_cnt
        );
        st = TransactGpr(dev, rt, pkt, len, 0u, 2500u, &dsp_st, NULL);
        if (!NT_SUCCESS(st)) { fail_step = 0x59u; goto fail; }
    }

    /* Step 0x5A: OOB APM_CMD_GRAPH_OPEN for voice-rx + voice-tx (spf + connections) */
    ULONG cur_off = 0u;
    if (req->OpenBytes == 0u || req->OpenBytes > DADA_AUDIO_VOICE_OOB_MAX || req->OpenBytes > payload_bytes) {
        fail_step = 0x5Au;
        st = STATUS_INVALID_PARAMETER;
        goto fail;
    }
    rt->CurrentStep = 0x5Au;
    ShmWriteWords(rt, DADA_AUDIO_VOICE_OOB_OFF, payload + cur_off, req->OpenBytes);
    len = DadaArBuildOobCmdPacket(
        pkt, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, ++rt->NextToken,
        DADA_APM_CMD_GRAPH_OPEN, rt->DspAddr + DADA_AUDIO_VOICE_OOB_OFF, rt->MapHandle, req->OpenBytes
    );
    st = TransactGpr(dev, rt, pkt, len, 0u, 5000u, &dsp_st, NULL);
    if (!NT_SUCCESS(st)) {
        /* Scan OOB APM parameter headers for first non-zero DSP per-param error_code */
        KeMemoryBarrier();
        ULONG scan = 0u, pidx = 0u;
        while (scan + 16u <= req->OpenBytes) {
            ULONG pid = DadaMmioRead32(rt->Shm, DADA_AUDIO_VOICE_OOB_OFF + scan + 4u);
            ULONG psz = DadaMmioRead32(rt->Shm, DADA_AUDIO_VOICE_OOB_OFF + scan + 8u);
            ULONG perr = DadaMmioRead32(rt->Shm, DADA_AUDIO_VOICE_OOB_OFF + scan + 12u);
            if (perr != 0u) {
                dev->LastGprOpcode = pid;
                dev->LastGprStatus = perr;
                if (spf_state_out) *spf_state_out = (pidx << 16) | (spf_state & 0xFFFFu);
                break;
            }
            ULONG al = (psz + 7u) & ~7u;
            if (al < psz || scan + 16u + al > req->OpenBytes) break;
            scan += 16u + al;
            pidx++;
        }
        fail_step = 0x5Au;
        goto fail;
    }
    rt->VoiceOpen = TRUE;
    cur_off += req->OpenBytes;

    /* Step 0x5B: OOB APM_CMD_SET_CFG for non-persistent voice calibration */
    if (req->CalBytes > 0u) {
        if (req->CalBytes > DADA_AUDIO_VOICE_OOB_MAX || cur_off + req->CalBytes > payload_bytes) {
            fail_step = 0x5Bu;
            st = STATUS_INVALID_PARAMETER;
            goto fail;
        }
        rt->CurrentStep = 0x5Bu;
        ShmWriteWords(rt, DADA_AUDIO_VOICE_OOB_OFF, payload + cur_off, req->CalBytes);
        len = DadaArBuildOobCmdPacket(
            pkt, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, ++rt->NextToken,
            DADA_APM_CMD_SET_CFG, rt->DspAddr + DADA_AUDIO_VOICE_OOB_OFF, rt->MapHandle, req->CalBytes
        );
        st = TransactGpr(dev, rt, pkt, len, 0u, 3000u, &dsp_st, NULL);
        if (!NT_SUCCESS(st)) { fail_step = 0x5Bu; goto fail; }
        cur_off += req->CalBytes;
    }

    /* Step 0x5C: OOB APM_CMD_REGISTER_SHARED_CFG for each persistent calibration block (kept resident in DMA!) */
    ULONG persist_shm_off = 0u;
    for (ULONG b = 0; b < req->PersistBlockCount; b++) {
        ULONG bsz = req->PersistBlockSizes[b];
        ULONG aligned_bsz = (bsz + 7u) & ~7u;
        if (bsz == 0u || cur_off + bsz > payload_bytes ||
            persist_shm_off + aligned_bsz > DADA_AUDIO_VOICE_PERSIST_MAX) {
            fail_step = 0x5Cu;
            st = STATUS_INVALID_PARAMETER;
            goto fail;
        }
        rt->CurrentStep = 0x5Cu;
        ULONG dma_off = DADA_AUDIO_VOICE_PERSIST_OFF + persist_shm_off;
        ShmWriteWords(rt, dma_off, payload + cur_off, bsz);
        ULONGLONG block_dsp_addr = rt->DspAddr + dma_off;
        len = DadaArBuildOobCmdPacket(
            pkt, DADA_GPR_PORT_PRIV_APM, DADA_GPR_PORT_APM, ++rt->NextToken,
            DADA_APM_CMD_REGISTER_SHARED_CFG, block_dsp_addr, rt->MapHandle, bsz
        );
        st = TransactGpr(dev, rt, pkt, len, 0u, 3000u, &dsp_st, NULL);
        if (!NT_SUCCESS(st)) { fail_step = 0x5Cu; goto fail; }
        rt->VoicePersistAddr[rt->VoicePersistCount] = block_dsp_addr;
        rt->VoicePersistLen[rt->VoicePersistCount] = bsz;
        rt->VoicePersistCount++;
        cur_off += bsz;
        persist_shm_off += aligned_bsz;
    }

    /* Step 0x5D: Inline VSID configuration on VCPM (miid=4, pid=0x080011BC) */
    rt->CurrentStep = 0x5Du;
    len = DadaArBuildVoiceVsidCfg(pkt, sizeof(pkt), ++rt->NextToken, req->Vsid);
    st = TransactGpr(dev, rt, pkt, len, 0u, 2500u, &dsp_st, NULL);
    if (!NT_SUCCESS(st)) { fail_step = 0x5Du; goto fail; }

    /* Step 0x5E: Inline VCPM runtime configuration (TX PP channel info + fixed cal keys) */
    rt->CurrentStep = 0x5Eu;
    ULONG vol_idx = req->VolumeIndex ? req->VolumeIndex : DADA_VOICE_DEFAULT_VOLUME_INDEX;
    len = DadaArBuildVoiceVcpmRuntimeCfg(pkt, sizeof(pkt), ++rt->NextToken, req->Vsid, vol_idx);
    st = TransactGpr(dev, rt, pkt, len, 0u, 2500u, &dsp_st, NULL);
    if (!NT_SUCCESS(st)) { fail_step = 0x5Eu; goto fail; }

    /* Step 0x5F: Voice GRAPH_PREPARE */
    rt->CurrentStep = 0x5Fu;
    len = DadaArBuildGraphMgmt(
        pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken,
        DADA_APM_CMD_GRAPH_PREPARE, rt->VoiceSgs, rt->VoiceSgCount
    );
    st = TransactGpr(dev, rt, pkt, len, 0u, 4000u, &dsp_st, NULL);
    if (!NT_SUCCESS(st)) { fail_step = 0x5Fu; goto fail; }

    if (probe_only) {
        /* Probe succeeded through OPEN + CAL + PERSIST(5) + VSID + VCPM + PREPARE; tear down cleanly! */
        ULONG registered = rt->VoicePersistCount;
        StopVoiceSession(dev, rt);
        rt->VoiceMode = FALSE;
        if (rt->VoiceDeregFailed) {
            if (fail_step_out) *fail_step_out = 0x6Fu;
            return STATUS_IO_DEVICE_ERROR;
        }
        /* Report how many blocks were successfully registered during the probe via temporary field */
        rt->VoicePersistCount = registered;
        return STATUS_SUCCESS;
    }

    /* Step 0x60: Voice GRAPH_START */
    rt->CurrentStep = 0x60u;
    len = DadaArBuildGraphMgmt(
        pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken,
        DADA_APM_CMD_GRAPH_START, rt->VoiceSgs, rt->VoiceSgCount
    );
    st = TransactGpr(dev, rt, pkt, len, 0u, 4000u, &dsp_st, NULL);
    if (!NT_SUCCESS(st)) { fail_step = 0x60u; goto fail; }
    rt->VoiceStarted = TRUE;

    /* Step 0x61: Hardware backends GRAPH_START (0x4002 + 0x4009 [+ 0x4003 Host-RX] [+ 0x4001 Host-TX]) */
    da_u32 be_start[4];
    ULONG be_start_cnt = 0u;
    be_start[be_start_cnt++] = DADA_SG_PLAY_DEVICE;
    be_start[be_start_cnt++] = DADA_SG_CAP_DEVICE;
    if (host_rx) be_start[be_start_cnt++] = DADA_SG_CAP_STREAM;
    if (host_tx) be_start[be_start_cnt++] = DADA_SG_PLAY_STREAM;
    rt->CurrentStep = 0x61u;
    len = DadaArBuildGraphMgmt(
        pkt, DADA_GPR_PORT_PRIV_APM, ++rt->NextToken,
        DADA_APM_CMD_GRAPH_START, be_start, be_start_cnt
    );
    st = TransactGpr(dev, rt, pkt, len, 0u, 2500u, &dsp_st, NULL);
    if (!NT_SUCCESS(st)) { fail_step = 0x61u; goto fail; }
    rt->VoiceBeStarted = TRUE;

    if (host_rx) {
        KIRQL irql;
        KeAcquireSpinLock(&dev->VoiceRxLock, &irql);
        dev->VoiceRxHead = dev->VoiceRxTail = dev->VoiceRxCount = 0u;
        KeReleaseSpinLock(&dev->VoiceRxLock, irql);
        KeClearEvent(&dev->VoiceRxEvent);
        for (ULONG i = 0; i < DADA_AUDIO_PCM_BUFFERS; i++) {
            rt->Flow[1].Busy[i] = FALSE;
        }
        rt->VoiceHostRxStreaming = TRUE;
        InterlockedExchange(&dev->VoiceHostRxActive, 1);
        for (ULONG i = 0; i < DADA_AUDIO_PCM_BUFFERS; i++) {
            (VOID)SubmitDataBuffer(dev, rt, 1u, i);
        }
    }
    if (host_tx) {
        KIRQL irql;
        KeAcquireSpinLock(&dev->VoiceTxLock, &irql);
        dev->VoiceTxHead = dev->VoiceTxTail = dev->VoiceTxCount = 0u;
        KeReleaseSpinLock(&dev->VoiceTxLock, irql);
        for (ULONG i = 0; i < DADA_AUDIO_PCM_BUFFERS; i++) {
            rt->Flow[0].Busy[i] = FALSE;
        }
        rt->VoiceHostTxStreaming = TRUE;
        InterlockedExchange(&dev->VoiceHostTxActive, 1);
        for (ULONG i = 0; i < DADA_AUDIO_PCM_BUFFERS; i++) {
            (VOID)SubmitDataBuffer(dev, rt, 0u, i);
        }
    }

    /* Step 0x62: Wait 5 ms for I2S_SINK BCLK/WS, lock CS35L43 PLLs, then apply initial route & mic mute */
    DadaSleepMs(5);
    PumpEngine(dev, rt, NULL, 0u);
    rt->CurrentStep = 0x62u;
    st = DadaCs35l43StartStream(dev, MicPumpCallback, rt);
    if (!NT_SUCCESS(st)) { fail_step = 0x62u; goto fail; }

    {
        BOOLEAN host_rx_route = (rt->VoiceRoute == DADA_VOICE_ROUTE_HOST_PCM) ||
                                (rt->VoiceRoute == DADA_VOICE_ROUTE_HOST_DUPLEX);
        BOOLEAN hw_rx_mute = (rt->VoiceRxMuted != 0u) || host_rx_route;
        (VOID)DadaCs35l43SetVoiceRoute(dev, rt->VoiceRoute == DADA_VOICE_ROUTE_SPEAKER, hw_rx_mute);
        if (rt->Mic) {
            DadaMicSetMute(rt->Mic, rt->VoiceRoute == DADA_VOICE_ROUTE_HOST_DUPLEX);
        }
    }

    if (rt->VoiceMicMuted && rt->VoiceTxVolCount > 0u) {
        rt->CurrentStep = 0x63u;
        len = DadaArBuildVoiceMicMuteCfg(
            pkt, sizeof(pkt), ++rt->NextToken, rt->VoiceTxVolIids, rt->VoiceTxVolCount, 1u
        );
        if (len > 0u) {
            (VOID)TransactGpr(dev, rt, pkt, len, 0u, 2000u, &dsp_st, NULL);
        }
    }

    rt->VoiceActive = TRUE;
    InterlockedExchange(&dev->VoiceActive, 1);
    rt->VoiceMode = FALSE;
    return STATUS_SUCCESS;

fail:
    {
        ULONG saved_op = dev->LastGprOpcode;
        ULONG saved_st = dev->LastGprStatus;
        if (fail_step_out) *fail_step_out = fail_step;
        StopVoiceSession(dev, rt);
        dev->LastGprOpcode = saved_op;
        dev->LastGprStatus = saved_st;
    }
    rt->VoiceMode = FALSE;
    return st;
}

static NTSTATUS ApplyVoiceControl(
    PDADA_AUDIO_DEV dev,
    AUDIO_RUNTIME *rt,
    const DADA_AUDIO_VOICE_CONTROL_REQ *req,
    ULONG *fail_step_out
) {
    if (fail_step_out) *fail_step_out = 0u;
    if (!rt->VoiceActive) {
        return STATUS_INVALID_DEVICE_STATE;
    }

    rt->VoiceMode = TRUE;
    rt->CleanupMode = FALSE;
    NTSTATUS st = STATUS_SUCCESS;

    BOOLEAN speaker = (req->Route == DADA_VOICE_ROUTE_SPEAKER);
    BOOLEAN host_pcm = (req->Route == DADA_VOICE_ROUTE_HOST_PCM);
    BOOLEAN host_duplex = (req->Route == DADA_VOICE_ROUTE_HOST_DUPLEX);
    BOOLEAN rx_muted = (req->RxMuted != 0u);
    BOOLEAN hw_rx_muted = rx_muted || host_pcm || host_duplex;
    ULONG new_mic_muted = req->MicMuted ? 1u : 0u;

    NTSTATUS amp_st = DadaCs35l43SetVoiceRoute(dev, speaker, hw_rx_muted);
    if (!NT_SUCCESS(amp_st)) {
        st = amp_st;
        if (fail_step_out) *fail_step_out = 0x68u;
    } else {
        rt->VoiceRoute = host_duplex ? DADA_VOICE_ROUTE_HOST_DUPLEX
                       : host_pcm    ? DADA_VOICE_ROUTE_HOST_PCM
                       : speaker     ? DADA_VOICE_ROUTE_SPEAKER
                                     : DADA_VOICE_ROUTE_EARPIECE;
        rt->VoiceRxMuted = rx_muted ? 1u : 0u;
        if (rt->Mic) {
            DadaMicSetMute(rt->Mic, host_duplex);
        }
    }

    if (rt->VoiceTxVolCount > 0u && new_mic_muted != rt->VoiceMicMuted) {
        UCHAR pkt[256];
        ULONG dsp_st = 0u;
        rt->CurrentStep = 0x69u;
        ULONG len = DadaArBuildVoiceMicMuteCfg(
            pkt, sizeof(pkt), ++rt->NextToken, rt->VoiceTxVolIids, rt->VoiceTxVolCount, new_mic_muted
        );
        if (len > 0u) {
            NTSTATUS mute_st = TransactGpr(dev, rt, pkt, len, 0u, 2000u, &dsp_st, NULL);
            if (!NT_SUCCESS(mute_st)) {
                st = mute_st;
                if (fail_step_out) *fail_step_out = 0x69u;
            } else {
                rt->VoiceMicMuted = new_mic_muted;
            }
        }
    }

    rt->VoiceMode = FALSE;
    return st;
}

static VOID AdvanceSilentStream(PDADA_PCM_STREAM pcm, ULONG dt_ms) {
    ULONG pcm_size = pcm->PcmSize;
    if (!pcm_size || !dt_ms) return;
    if (dt_ms > 25u) dt_ms = 25u;
    ULONG bytes = dt_ms * 192u; /* 48 kHz * 2 ch * 2 B = 192 B/ms */
    KIRQL irql;
    ULONGLONG before = (ULONGLONG)InterlockedExchangeAdd64(&pcm->TransferredBytes, bytes);
    InterlockedExchange(&pcm->Offset, (LONG)((before + bytes) % pcm_size));
    KeAcquireSpinLock(&pcm->NotifyLock, &irql);
    if (pcm->NotifyEvent && pcm->NotifyBytes &&
        (before / pcm->NotifyBytes) != ((before + bytes) / pcm->NotifyBytes)) {
        KeSetEvent(pcm->NotifyEvent, IO_SOUND_INCREMENT, FALSE);
    }
    KeReleaseSpinLock(&pcm->NotifyLock, irql);
}

static VOID HandlePendingVoiceCmd(PDADA_AUDIO_DEV dev, AUDIO_RUNTIME *rt) {
    LONG cmd = InterlockedExchange(&dev->VoiceCmd, DADA_VOICE_CMD_NONE);
    if (cmd == DADA_VOICE_CMD_NONE) return;

    ULONG fail_step = 0u;
    ULONG spf_state = 1u;
    NTSTATUS st = STATUS_SUCCESS;
    if (cmd == DADA_VOICE_CMD_START) {
        BOOLEAN probe_only = (dev->VoiceStartReq.Flags & DADA_VOICE_FLAG_PROBE_ONLY) != 0u;
        st = StartVoiceSession(
            dev, rt, &dev->VoiceStartReq, dev->VoiceStartPayload, dev->VoiceStartPayloadBytes,
            &fail_step, &spf_state
        );
        FillVoiceReply(dev, rt, st, fail_step, spf_state, &dev->VoiceReply);
        if (probe_only) {
            rt->VoicePersistCount = 0u;
        }
    } else if (cmd == DADA_VOICE_CMD_CONTROL) {
        st = ApplyVoiceControl(dev, rt, &dev->VoiceCtrlReq, &fail_step);
        FillVoiceReply(dev, rt, st, fail_step, spf_state, &dev->VoiceReply);
    } else if (cmd == DADA_VOICE_CMD_STOP) {
        StopVoiceSession(dev, rt);
        st = rt->VoiceDeregFailed ? STATUS_IO_DEVICE_ERROR : STATUS_SUCCESS;
        FillVoiceReply(dev, rt, st, rt->VoiceDeregFailed ? 0x6Fu : 0u, spf_state, &dev->VoiceReply);
    }
    KeSetEvent(&dev->VoiceDoneEvent, IO_NO_INCREMENT, FALSE);
}

static VOID AudioWorkerMain(PVOID ctx) {
    PDADA_AUDIO_DEV dev = (PDADA_AUDIO_DEV)ctx;
    AUDIO_RUNTIME *rt = (AUDIO_RUNTIME *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*rt), DADA_AUDIO_TAG);
    NTSTATUS init_st = STATUS_INSUFFICIENT_RESOURCES;
    /* Elevate above dwm.exe (priority 13-15) and normal user apps so ADSP PCM refills cannot starve. */
    KPRIORITY orig_prio = KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY + 6);
    ExSetTimerResolution(10000, TRUE);
    if (!rt) goto exit_fail;

    init_st = EnsureSmmuAudioConfigured(dev, rt);
    if (!NT_SUCCESS(init_st)) goto cleanup;

    init_st = EnsureGlinkAdspAppsReady(dev, rt);
    if (!NT_SUCCESS(init_st)) goto cleanup;

    rt->CurrentDir = (InterlockedCompareExchange(&dev->RunningMask, 0, 0) & 1) ? 0u : 1u;
    rt->VoiceMode = (InterlockedCompareExchange(&dev->VoiceCmd, 0, 0) != DADA_VOICE_CMD_NONE);
    init_st = EnsureSpfReadyAndLpassPowered(dev, rt);
    if (!NT_SUCCESS(init_st)) goto cleanup;

    PHYSICAL_ADDRESS low = { .QuadPart = 0 }, high = { .QuadPart = 0xFFFFFFFFLL }, boundary = { .QuadPart = 0 };
    rt->Shm = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(DADA_AUDIO_SHM_SIZE, low, high, boundary, MmNonCached);
    if (!rt->Shm) {
        init_st = STATUS_INSUFFICIENT_RESOURCES;
        goto cleanup;
    }
    rt->ShmPhys = MmGetPhysicalAddress(rt->Shm);
    if (rt->ShmPhys.HighPart != 0 || (ULONGLONG)rt->ShmPhys.QuadPart + DADA_AUDIO_SHM_SIZE > 0x100000000ULL) {
        init_st = STATUS_CONFLICTING_ADDRESSES;
        goto cleanup;
    }
    rt->DspAddr = (ULONGLONG)rt->ShmPhys.LowPart | (DADA_AUDIO_LPASS_SID << 32);
    dev->DspBaseAddress = rt->DspAddr;
    ShmWriteWords(rt, 0u, NULL, DADA_AUDIO_SHM_SIZE);

    rt->CurrentDir = (InterlockedCompareExchange(&dev->RunningMask, 0, 0) & 1) ? 0u : 1u;
    rt->VoiceMode = (InterlockedCompareExchange(&dev->VoiceCmd, 0, 0) != DADA_VOICE_CMD_NONE);
    init_st = MapSharedDmaPool(dev, rt);
    rt->VoiceMode = FALSE;
    if (!NT_SUCCESS(init_st)) goto cleanup;

    while (!InterlockedCompareExchange(&dev->Stopping, 0, 0)) {
        HandlePendingVoiceCmd(dev, rt);
        LONG mask = InterlockedCompareExchange(&dev->RunningMask, 0, 0);
        if (mask == 0 && !rt->Flow[0].GraphOpen && !rt->Flow[1].GraphOpen &&
            !rt->VoiceActive && InterlockedCompareExchange(&dev->VoiceCmd, 0, 0) == DADA_VOICE_CMD_NONE) {
            break;
        }
        if (!rt->VoiceActive) {
            for (ULONG dir = 0; dir < 2u; dir++) {
                ENGINE_FLOW *flow = &rt->Flow[dir];
                PDADA_PCM_STREAM pcm = &dev->Stream[dir];
                rt->CurrentDir = dir;

                if ((mask & (1L << dir)) && !flow->GraphOpen && !flow->Streaming) {
                    if (pcm->PcmSize) {
                        ULONGLONG done = (ULONGLONG)InterlockedCompareExchange64(&pcm->TransferredBytes, 0, 0);
                        InterlockedExchange(&pcm->Offset, (LONG)(done % pcm->PcmSize));
                    }
                    KeClearEvent(&pcm->IdleEvent);
                    NTSTATUS st = dir ? OpenAndStartCaptureFlow(dev, rt) : OpenAndStartPlaybackFlow(dev, rt);
                    pcm->Status = st;
                    if (!NT_SUCCESS(st)) {
                        StopFlow(dev, rt, dir);
                        InterlockedAnd(&dev->RunningMask, ~(1L << dir));
                        KeSetEvent(&pcm->IdleEvent, IO_NO_INCREMENT, FALSE);
                    }
                    KeSetEvent(&pcm->ReadyEvent, IO_NO_INCREMENT, FALSE);
                }

                mask = InterlockedCompareExchange(&dev->RunningMask, 0, 0);
                if ((flow->GraphOpen || flow->Streaming) &&
                    (!(mask & (1L << dir)) || flow->Failed || (NowMs() - flow->LastDoneMs > 3000))) {
                    if (mask & (1L << dir)) {
                        pcm->Status = STATUS_IO_DEVICE_ERROR;
                    }
                    StopFlow(dev, rt, dir);
                    InterlockedAnd(&dev->RunningMask, ~(1L << dir));
                    KeSetEvent(&pcm->IdleEvent, IO_NO_INCREMENT, FALSE);
                }
            }
        } else if (mask != 0) {
            /* Keep active Windows media streams silently pacing during a voice call so players
             * neither stall nor drop KSSTATE_RUN, and auto-resume hardware audio on hangup. */
            LONGLONG now_ms = NowMs();
            if (rt->VoiceSilentLastMs <= 0 || now_ms < rt->VoiceSilentLastMs) {
                rt->VoiceSilentLastMs = now_ms;
            }
            LONGLONG dt = now_ms - rt->VoiceSilentLastMs;
            if (dt > 0) {
                rt->VoiceSilentLastMs = now_ms;
                for (ULONG dir = 0; dir < 2u; dir++) {
                    if (mask & (1L << dir)) {
                        AdvanceSilentStream(&dev->Stream[dir], (ULONG)dt);
                    }
                }
            }
        }
        PumpEngine(dev, rt, NULL, 5u);
    }

cleanup:
    if (rt) {
        if (rt->VoiceActive || rt->VoiceOpen || rt->VoicePersistCount > 0u ||
            rt->VoicePlayBeOpen || rt->VoiceCapBeOpen) {
            StopVoiceSession(dev, rt);
        }
        for (ULONG dir = 0; dir < 2u; dir++) {
            if (rt->Flow[dir].GraphOpen || rt->Flow[dir].Streaming) {
                StopFlow(dev, rt, dir);
            }
        }
        if (rt->MapHandle && !rt->VoiceDeregFailed) {
            UnmapSharedDmaPool(dev, rt);
        }
        if (rt->LpassCoreOn) {
            rt->CleanupMode = TRUE;
            (VOID)RequestLpassCorePower(dev, rt, FALSE);
        }
        if (rt->Shm) {
            if (!rt->MapHandle && !rt->MapPending && !rt->VoiceDeregFailed) {
                MmFreeContiguousMemorySpecifyCache(rt->Shm, DADA_AUDIO_SHM_SIZE, MmNonCached);
            } else {
                /* Retain DMA pages if ADSP unmap or persistent deregister failed so DSP can never DMA into freed RAM */
                dev->RetainedDma = TRUE;
            }
        }
        if (rt->SensorsHandle) ZwClose(rt->SensorsHandle);
        if (rt->TouchHandle) ZwClose(rt->TouchHandle);
        ExFreePoolWithTag(rt, DADA_AUDIO_TAG);
    }

exit_fail:
    if (InterlockedExchange(&dev->VoiceCmd, DADA_VOICE_CMD_NONE) != DADA_VOICE_CMD_NONE) {
        FillVoiceReply(
            dev, NULL, NT_SUCCESS(init_st) ? STATUS_CANCELLED : init_st,
            dev->FailStep ? dev->FailStep : 0x05u, 0u, &dev->VoiceReply
        );
        KeSetEvent(&dev->VoiceDoneEvent, IO_NO_INCREMENT, FALSE);
    }
    InterlockedExchange(&dev->VoiceActive, 0);
    for (ULONG dir = 0; dir < 2u; dir++) {
        if (!NT_SUCCESS(init_st)) {
            InterlockedAnd(&dev->RunningMask, ~(1L << dir));
            if (dev->Stream[dir].Status == STATUS_PENDING) {
                dev->Stream[dir].Status = init_st;
            }
        }
        if (!(InterlockedCompareExchange(&dev->RunningMask, 0, 0) & (1L << dir)) || dev->Stopping) {
            KeSetEvent(&dev->Stream[dir].ReadyEvent, IO_NO_INCREMENT, FALSE);
            KeSetEvent(&dev->Stream[dir].IdleEvent, IO_NO_INCREMENT, FALSE);
        }
    }
    ExSetTimerResolution(0, FALSE);
    KeSetPriorityThread(KeGetCurrentThread(), orig_prio);
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static NTSTATUS EnsureWorkerLocked(PDADA_AUDIO_DEV dev) {
    if (dev->WorkerThread) {
        LARGE_INTEGER zero = { .QuadPart = 0 };
        if (KeWaitForSingleObject(dev->WorkerThread, Executive, KernelMode, FALSE, &zero) != STATUS_WAIT_0) {
            return STATUS_SUCCESS;
        }
        ObDereferenceObject(dev->WorkerThread);
        dev->WorkerThread = NULL;
    }
    HANDLE h = NULL;
    NTSTATUS st = PsCreateSystemThread(&h, THREAD_ALL_ACCESS, NULL, NULL, NULL, AudioWorkerMain, dev);
    if (!NT_SUCCESS(st)) return st;
    st = ObReferenceObjectByHandle(h, THREAD_ALL_ACCESS, *PsThreadType, KernelMode, (PVOID *)&dev->WorkerThread, NULL);
    ZwClose(h);
    if (!NT_SUCCESS(st)) {
        dev->WorkerThread = NULL;
    }
    return st;
}

NTSTATUS DadaAudioStreamStart(PDADA_AUDIO_DEV dev, BOOLEAN capture) {
    ULONG dir = capture ? 1u : 0u;
    PDADA_PCM_STREAM pcm = &dev->Stream[dir];
    KeWaitForSingleObject(&dev->ControlLock, Executive, KernelMode, FALSE, NULL);
    if (!dev->Started || dev->Stopping || !pcm->Pcm || !pcm->PcmSize) {
        KeReleaseMutex(&dev->ControlLock, FALSE);
        return STATUS_INVALID_DEVICE_STATE;
    }
    if (InterlockedCompareExchange(&dev->VoiceActive, 0, 0) != 0) {
        /* Accept new media streams while in a voice call in silent-pacing mode so they
         * automatically emit sound once the call ends instead of failing with STATUS_DEVICE_BUSY. */
        pcm->Status = STATUS_SUCCESS;
        InterlockedOr(&dev->RunningMask, 1L << dir);
        KeSetEvent(&pcm->IdleEvent, IO_NO_INCREMENT, FALSE);
        KeSetEvent(&pcm->ReadyEvent, IO_NO_INCREMENT, FALSE);
        KeReleaseMutex(&dev->ControlLock, FALSE);
        return STATUS_SUCCESS;
    }
    if (InterlockedCompareExchange(&dev->RunningMask, 0, 0) & (1L << dir)) {
        KeReleaseMutex(&dev->ControlLock, FALSE);
        return NT_SUCCESS(pcm->Status) ? STATUS_SUCCESS : pcm->Status;
    }

    pcm->Status = STATUS_PENDING;
    /* Realign ring cursor to completed hardware position so PAUSE->RUN never drifts ahead of PlayOffset. */
    {
        ULONGLONG done = (ULONGLONG)InterlockedCompareExchange64(&pcm->TransferredBytes, 0, 0);
        InterlockedExchange(&pcm->Offset, (LONG)(done % pcm->PcmSize));
    }
    if (!capture) {
        InterlockedExchange(&dev->PlayRawPeak, 0);
        InterlockedExchange(&dev->PlayScaledPeak, 0);
    }
    dev->FailStep = 0u;
    dev->FailGprOpcode = 0u;
    dev->FailGprStatus = 0u;
    KeClearEvent(&pcm->ReadyEvent);
    KeClearEvent(&pcm->IdleEvent);
    InterlockedOr(&dev->RunningMask, 1L << dir);
    NTSTATUS st = EnsureWorkerLocked(dev);
    if (!NT_SUCCESS(st)) {
        InterlockedAnd(&dev->RunningMask, ~(1L << dir));
        pcm->Status = st;
        KeSetEvent(&pcm->IdleEvent, IO_NO_INCREMENT, FALSE);
        KeReleaseMutex(&dev->ControlLock, FALSE);
        return st;
    }
    KeSetEvent(&dev->WakeEvent, IO_NO_INCREMENT, FALSE);
    LARGE_INTEGER timeout;
    timeout.QuadPart = -120000000LL; /* 12s ceiling covering Windows cold ADSP PAS boot if needed */
    st = KeWaitForSingleObject(&pcm->ReadyEvent, Executive, KernelMode, FALSE, &timeout);
    if (st == STATUS_TIMEOUT) {
        InterlockedAnd(&dev->RunningMask, ~(1L << dir));
        pcm->Status = STATUS_IO_TIMEOUT;
    }
    NTSTATUS final_st = pcm->Status;
    KeReleaseMutex(&dev->ControlLock, FALSE);
    return final_st;
}

VOID DadaAudioStreamStop(PDADA_AUDIO_DEV dev, BOOLEAN capture) {
    ULONG dir = capture ? 1u : 0u;
    PDADA_PCM_STREAM pcm = &dev->Stream[dir];
    KeWaitForSingleObject(&dev->ControlLock, Executive, KernelMode, FALSE, NULL);
    if (InterlockedCompareExchange(&dev->RunningMask, 0, 0) & (1L << dir)) {
        InterlockedAnd(&dev->RunningMask, ~(1L << dir));
        KeSetEvent(&dev->WakeEvent, IO_NO_INCREMENT, FALSE);
        LARGE_INTEGER timeout;
        timeout.QuadPart = -50000000LL; /* 5s clean graph close */
        (VOID)KeWaitForSingleObject(&pcm->IdleEvent, Executive, KernelMode, FALSE, &timeout);
    }
    if (pcm->PcmSize) {
        ULONGLONG done = (ULONGLONG)InterlockedCompareExchange64(&pcm->TransferredBytes, 0, 0);
        InterlockedExchange(&pcm->Offset, (LONG)(done % pcm->PcmSize));
    }
    KeReleaseMutex(&dev->ControlLock, FALSE);
}

NTSTATUS DadaAudioAdapterStart(PDADA_AUDIO_DEV dev, PDEVICE_OBJECT fdo) {
    RtlZeroMemory(dev, sizeof(*dev));
    dev->Fdo = fdo;
    KeInitializeMutex(&dev->I2cLock, 0);
    KeInitializeMutex(&dev->ControlLock, 0);
    KeInitializeEvent(&dev->WakeEvent, SynchronizationEvent, FALSE);
    KeInitializeEvent(&dev->VoiceDoneEvent, NotificationEvent, TRUE);
    KeInitializeSpinLock(&dev->VoiceRxLock);
    KeInitializeEvent(&dev->VoiceRxEvent, SynchronizationEvent, FALSE);
    dev->VoiceRxRing = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, DADA_VOICE_RX_RING_BYTES, DADA_AUDIO_TAG);
    KeInitializeSpinLock(&dev->VoiceTxLock);
    dev->VoiceTxRing = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, DADA_VOICE_RX_RING_BYTES, DADA_AUDIO_TAG);

    da_i32 init_db = -12 * 65536; /* -12.0 dB default software volume */
    da_i32 init_gain = DadaAudioDbToGainQ30(init_db);
    for (ULONG i = 0; i < 2u; i++) {
        dev->VolumeDbQ16[i] = init_db;
        dev->GainQ30[i] = init_gain;
        dev->Muted[i] = 0;
        KeInitializeSpinLock(&dev->Stream[i].NotifyLock);
        KeInitializeEvent(&dev->Stream[i].ReadyEvent, NotificationEvent, FALSE);
        KeInitializeEvent(&dev->Stream[i].IdleEvent, NotificationEvent, TRUE);
    }
    InterlockedExchange(&dev->VolumeLimits, (LONG)QH_VOLUME_READY);
    dev->SmmuSlot0 = dev->SmmuSlot1 = MAXULONG;
    dev->RpmhStatus = STATUS_DEVICE_NOT_READY;
    dev->SmmuStatus = STATUS_DEVICE_NOT_READY;
    dev->GlinkStatus = STATUS_DEVICE_NOT_READY;
    dev->AmpProbeStatus = STATUS_DEVICE_NOT_READY;
    dev->MicStatus = STATUS_DEVICE_NOT_READY;

    PHYSICAL_ADDRESS pa;
    pa.QuadPart = DADA_GCC_PHYS;
    dev->Gcc = (PUCHAR)MmMapIoSpaceEx(pa, DADA_GCC_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = DADA_I2CHUB0_SE0_PHYS;
    dev->Se = (PUCHAR)MmMapIoSpaceEx(pa, DADA_I2CHUB0_SE0_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = DADA_TLMM_PHYS;
    dev->Tlmm = (PUCHAR)MmMapIoSpaceEx(pa, DADA_TLMM_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    if (!dev->Gcc || !dev->Se || !dev->Tlmm) {
        dev->HardwareStatus = STATUS_INSUFFICIENT_RESOURCES;
        DadaAudioAdapterStop(dev);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    /* Probe dual CS35L43 I2C IDs at adapter start while retaining the diagnostic snapshot endpoint
     * even if an external peripheral is transiently unavailable (same pattern as dada_touch). */
    NTSTATUS probe_st = DadaI2cAndAmpsInit(dev);
    dev->HardwareStatus = probe_st;
    dev->Started = TRUE;
    return STATUS_SUCCESS;
}

VOID DadaAudioAdapterStop(PDADA_AUDIO_DEV dev) {
    if (!dev) return;
    InterlockedExchange(&dev->Stopping, 1);
    InterlockedExchange(&dev->RunningMask, 0);
    if (dev->Started) {
        KeSetEvent(&dev->WakeEvent, IO_NO_INCREMENT, FALSE);
        if (dev->WorkerThread) {
            KeWaitForSingleObject(dev->WorkerThread, Executive, KernelMode, FALSE, NULL);
            ObDereferenceObject(dev->WorkerThread);
            dev->WorkerThread = NULL;
        }
        DadaI2cAndAmpsTeardown(dev);
        dev->Started = FALSE;
    } else if (dev->Gcc || dev->Se || dev->Tlmm) {
        DadaI2cAndAmpsTeardown(dev);
    }

    if (dev->VoiceRxRing) {
        ExFreePoolWithTag(dev->VoiceRxRing, DADA_AUDIO_TAG);
        dev->VoiceRxRing = NULL;
    }
    if (dev->VoiceTxRing) {
        ExFreePoolWithTag(dev->VoiceTxRing, DADA_AUDIO_TAG);
        dev->VoiceTxRing = NULL;
    }
    if (dev->Tlmm) { MmUnmapIoSpace(dev->Tlmm, DADA_TLMM_SIZE); dev->Tlmm = NULL; }
    if (dev->Se) { MmUnmapIoSpace(dev->Se, DADA_I2CHUB0_SE0_SIZE); dev->Se = NULL; }
    if (dev->Gcc) { MmUnmapIoSpace(dev->Gcc, DADA_GCC_SIZE); dev->Gcc = NULL; }
}

VOID DadaAudioFillSnapshot(PDADA_AUDIO_DEV dev, DADA_AUDIO_SNAPSHOT *snap) {
    RtlZeroMemory(snap, sizeof(*snap));
    snap->Size = sizeof(*snap);
    snap->Version = DADA_AUDIO_SNAPSHOT_VERSION;
    if (!dev) return;

    LONG mask = InterlockedCompareExchange(&dev->RunningMask, 0, 0);
    snap->HardwareStatus = (da_i32)dev->HardwareStatus;
    snap->RpmhStatus = (da_i32)dev->RpmhStatus;
    snap->SmmuStatus = (da_i32)dev->SmmuStatus;
    snap->SmmuRouteReason = dev->SmmuRouteReason;
    snap->SmmuSlot0 = dev->SmmuSlot0;
    snap->SmmuSlot1 = dev->SmmuSlot1;
    snap->GlinkStatus = (da_i32)dev->GlinkStatus;
    snap->GlinkAcked = dev->GlinkAcked;
    snap->GlinkRemoteIntents = dev->GlinkRemoteIntents;
    snap->I2cProto = dev->I2cProto;
    snap->LastI2cIrq = dev->LastI2cIrq;
    snap->GpioRstCtl[0] = dev->GpioRstCtl[0];
    snap->GpioRstCtl[1] = dev->GpioRstCtl[1];
    snap->AmpProbeStatus = (da_i32)dev->AmpProbeStatus;
    for (ULONG i = 0; i < 2u; i++) {
        snap->AmpDevId[i] = dev->AmpDevId[i];
        snap->AmpRevId[i] = dev->AmpRevId[i];
        snap->AmpStatus1[i] = dev->AmpStatus1[i];
        snap->AmpStatus2[i] = dev->AmpStatus2[i];
        snap->AmpEint1[i] = dev->AmpEint1[i];
        snap->AmpGlobalSts[i] = dev->AmpGlobalSts[i];
        snap->AmpDacIn[i] = dev->AmpDacIn[i];
    }
    for (ULONG i = 0; i < 4u; i++) {
        snap->AmpBootRegs[i] = dev->AmpBootRegs[i];
    }
    snap->AmpsActive = dev->AmpsActive ? 1u : 0u;
    snap->ShmMapHandle = dev->ShmMapHandle;
    snap->DspBaseAddress = dev->DspBaseAddress;
    snap->PlayStatus = (da_i32)dev->Stream[0].Status;
    snap->CaptureStatus = (da_i32)dev->Stream[1].Status;
    snap->PlayRunning = (mask & 1) ? 1u : 0u;
    snap->CaptureRunning = (mask & 2) ? 1u : 0u;
    snap->PlayGraphOpen = (da_u32)InterlockedCompareExchange(&dev->PlayGraphOpen, 0, 0);
    snap->CaptureGraphOpen = (da_u32)InterlockedCompareExchange(&dev->CaptureGraphOpen, 0, 0);
    snap->PlayRawPeak = (da_u32)InterlockedCompareExchange(&dev->PlayRawPeak, 0, 0);
    snap->PlayScaledPeak = (da_u32)InterlockedCompareExchange(&dev->PlayScaledPeak, 0, 0);
    snap->PlayBytesSubmitted = (da_u64)InterlockedCompareExchange64(&dev->PlayBytesSubmitted, 0, 0);
    snap->PlayBytesCompleted = (da_u64)InterlockedCompareExchange64(&dev->PlayBytesCompleted, 0, 0);
    snap->CaptureBytesCompleted = (da_u64)InterlockedCompareExchange64(&dev->CaptureBytesCompleted, 0, 0);
    snap->LastGprOpcode = dev->LastGprOpcode;
    snap->LastGprStatus = dev->LastGprStatus;
    snap->FailStep = dev->FailStep;
    snap->FailGprOpcode = dev->FailGprOpcode;
    snap->FailGprStatus = dev->FailGprStatus;
    snap->MicStatus = (da_i32)dev->MicStatus;
    snap->MicSdwId = dev->MicSdwId;
    for (ULONG c = 0; c < 2u; c++) {
        snap->VolumeDbQ16[c] = InterlockedCompareExchange(&dev->VolumeDbQ16[c], 0, 0);
        snap->Muted[c] = (da_u32)InterlockedCompareExchange(&dev->Muted[c], 0, 0);
    }
}

static NTSTATUS SubmitVoiceCmdLocked(PDADA_AUDIO_DEV dev, LONG cmd, DADA_AUDIO_VOICE_REPLY *reply_out) {
    KeClearEvent(&dev->VoiceDoneEvent);
    InterlockedExchange(&dev->VoiceCmd, cmd);
    NTSTATUS st = EnsureWorkerLocked(dev);
    if (!NT_SUCCESS(st)) {
        InterlockedExchange(&dev->VoiceCmd, DADA_VOICE_CMD_NONE);
        FillVoiceReply(dev, NULL, st, 0x04u, 0u, &dev->VoiceReply);
        KeSetEvent(&dev->VoiceDoneEvent, IO_NO_INCREMENT, FALSE);
        if (reply_out) *reply_out = dev->VoiceReply;
        return st;
    }
    KeSetEvent(&dev->WakeEvent, IO_NO_INCREMENT, FALSE);
    LARGE_INTEGER timeout;
    timeout.QuadPart = -180000000LL; /* 18 s ceiling covering ADSP cold boot + voice graph open */
    st = KeWaitForSingleObject(&dev->VoiceDoneEvent, Executive, KernelMode, FALSE, &timeout);
    if (st == STATUS_TIMEOUT) {
        InterlockedExchange(&dev->VoiceCmd, DADA_VOICE_CMD_NONE);
        FillVoiceReply(dev, NULL, STATUS_IO_TIMEOUT, 0x05u, 0u, &dev->VoiceReply);
    }
    if (reply_out) *reply_out = dev->VoiceReply;
    return (NTSTATUS)dev->VoiceReply.Status;
}

NTSTATUS DadaAudioVoiceStart(
    PDADA_AUDIO_DEV dev,
    const DADA_AUDIO_VOICE_START_REQ *req,
    const UCHAR *payload,
    ULONG payload_bytes,
    DADA_AUDIO_VOICE_REPLY *reply_out
) {
    if (!dev || !req || !payload || !reply_out) return STATUS_INVALID_PARAMETER;
    if (req->Size != sizeof(*req) || req->Version != DADA_AUDIO_VOICE_ABI_VERSION) {
        return STATUS_INVALID_PARAMETER;
    }
    if (req->SubgraphCount == 0u || req->SubgraphCount > DADA_VOICE_MAX_SUBGRAPHS ||
        req->TxVolCount > DADA_VOICE_MAX_TX_VOL_IIDS ||
        req->PersistBlockCount > DADA_VOICE_MAX_PERSIST_BLOCKS ||
        req->OpenBytes == 0u || req->OpenBytes > DADA_AUDIO_VOICE_OOB_MAX ||
        req->CalBytes > DADA_AUDIO_VOICE_OOB_MAX ||
        req->PersistTotalBytes > DADA_AUDIO_VOICE_PERSIST_MAX) {
        return STATUS_INVALID_PARAMETER;
    }
    ULONG sum_persist = 0u, aligned_persist = 0u;
    for (ULONG i = 0; i < req->PersistBlockCount; i++) {
        ULONG bsz = req->PersistBlockSizes[i];
        if (bsz == 0u || bsz > DADA_AUDIO_VOICE_PERSIST_MAX - sum_persist) {
            return STATUS_INVALID_PARAMETER;
        }
        sum_persist += bsz;
        ULONG ab = (bsz + 7u) & ~7u;
        if (ab > DADA_AUDIO_VOICE_PERSIST_MAX - aligned_persist) {
            return STATUS_INVALID_PARAMETER;
        }
        aligned_persist += ab;
    }
    if (sum_persist != req->PersistTotalBytes) {
        return STATUS_INVALID_PARAMETER;
    }
    ULONGLONG expected_payload = (ULONGLONG)req->OpenBytes + (ULONGLONG)req->CalBytes + (ULONGLONG)req->PersistTotalBytes;
    if (expected_payload != (ULONGLONG)payload_bytes) {
        return STATUS_INVALID_PARAMETER;
    }

    KeWaitForSingleObject(&dev->ControlLock, Executive, KernelMode, FALSE, NULL);
    if (!dev->Started || dev->Stopping) {
        FillVoiceReply(dev, NULL, STATUS_INVALID_DEVICE_STATE, 0x01u, 0u, reply_out);
        KeReleaseMutex(&dev->ControlLock, FALSE);
        return STATUS_INVALID_DEVICE_STATE;
    }

    UCHAR *copy = (UCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, payload_bytes, DADA_AUDIO_TAG);
    if (!copy) {
        FillVoiceReply(dev, NULL, STATUS_INSUFFICIENT_RESOURCES, 0x02u, 0u, reply_out);
        KeReleaseMutex(&dev->ControlLock, FALSE);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    RtlCopyMemory(copy, payload, payload_bytes);
    dev->VoiceStartReq = *req;
    dev->VoiceStartPayload = copy;
    dev->VoiceStartPayloadBytes = payload_bytes;

    NTSTATUS st = SubmitVoiceCmdLocked(dev, DADA_VOICE_CMD_START, reply_out);
    dev->VoiceStartPayload = NULL;
    dev->VoiceStartPayloadBytes = 0u;
    ExFreePoolWithTag(copy, DADA_AUDIO_TAG);
    KeReleaseMutex(&dev->ControlLock, FALSE);
    return st;
}

NTSTATUS DadaAudioVoiceControl(
    PDADA_AUDIO_DEV dev,
    const DADA_AUDIO_VOICE_CONTROL_REQ *req,
    DADA_AUDIO_VOICE_REPLY *reply_out
) {
    if (!dev || !req || !reply_out) return STATUS_INVALID_PARAMETER;
    if (req->Size != sizeof(*req) || req->Version != DADA_AUDIO_VOICE_ABI_VERSION) {
        return STATUS_INVALID_PARAMETER;
    }
    KeWaitForSingleObject(&dev->ControlLock, Executive, KernelMode, FALSE, NULL);
    if (!dev->Started || dev->Stopping || !InterlockedCompareExchange(&dev->VoiceActive, 0, 0)) {
        FillVoiceReply(dev, NULL, STATUS_INVALID_DEVICE_STATE, 0x01u, 0u, reply_out);
        KeReleaseMutex(&dev->ControlLock, FALSE);
        return STATUS_INVALID_DEVICE_STATE;
    }
    dev->VoiceCtrlReq = *req;
    NTSTATUS st = SubmitVoiceCmdLocked(dev, DADA_VOICE_CMD_CONTROL, reply_out);
    KeReleaseMutex(&dev->ControlLock, FALSE);
    return st;
}

NTSTATUS DadaAudioVoiceStop(PDADA_AUDIO_DEV dev, DADA_AUDIO_VOICE_REPLY *reply_out) {
    if (!dev || !reply_out) return STATUS_INVALID_PARAMETER;
    KeWaitForSingleObject(&dev->ControlLock, Executive, KernelMode, FALSE, NULL);
    if (!dev->Started || !InterlockedCompareExchange(&dev->VoiceActive, 0, 0)) {
        FillVoiceReply(dev, NULL, STATUS_SUCCESS, 0u, 0u, reply_out);
        KeReleaseMutex(&dev->ControlLock, FALSE);
        return STATUS_SUCCESS;
    }
    NTSTATUS st = SubmitVoiceCmdLocked(dev, DADA_VOICE_CMD_STOP, reply_out);
    KeReleaseMutex(&dev->ControlLock, FALSE);
    return st;
}

VOID DadaAudioVoiceGetStatus(PDADA_AUDIO_DEV dev, DADA_AUDIO_VOICE_REPLY *reply_out) {
    if (!reply_out) return;
    if (!dev) {
        RtlZeroMemory(reply_out, sizeof(*reply_out));
        reply_out->Size = sizeof(*reply_out);
        reply_out->Version = DADA_AUDIO_VOICE_ABI_VERSION;
        reply_out->Status = (da_i32)STATUS_DEVICE_NOT_READY;
        return;
    }
    KeWaitForSingleObject(&dev->ControlLock, Executive, KernelMode, FALSE, NULL);
    *reply_out = dev->VoiceReply;
    reply_out->Size = sizeof(*reply_out);
    reply_out->Version = DADA_AUDIO_VOICE_ABI_VERSION;
    reply_out->VoiceActive = InterlockedCompareExchange(&dev->VoiceActive, 0, 0) ? 1u : 0u;
    KeReleaseMutex(&dev->ControlLock, FALSE);
}

NTSTATUS DadaAudioVoiceReadRxPcm(
    PDADA_AUDIO_DEV dev,
    ULONG timeout_ms,
    UCHAR *out_buf,
    ULONG out_cap,
    ULONG *bytes_out
) {
    if (bytes_out) *bytes_out = 0u;
    if (!dev || !out_buf || out_cap < DADA_AUDIO_FRAME_BYTES || !bytes_out) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!dev->VoiceRxRing) {
        return STATUS_DEVICE_NOT_READY;
    }
    if (timeout_ms > 200u) timeout_ms = 200u;
    ULONG max_aligned = out_cap & ~(DADA_AUDIO_FRAME_BYTES - 1u);

    for (ULONG attempt = 0; attempt < 2u; attempt++) {
        KIRQL irql;
        KeAcquireSpinLock(&dev->VoiceRxLock, &irql);
        ULONG avail = dev->VoiceRxCount & ~(DADA_AUDIO_FRAME_BYTES - 1u);
        if (avail > 0u) {
            ULONG take = min(avail, max_aligned);
            ULONG first = min(take, DADA_VOICE_RX_RING_BYTES - dev->VoiceRxTail);
            RtlCopyMemory(out_buf, dev->VoiceRxRing + dev->VoiceRxTail, first);
            if (first < take) {
                RtlCopyMemory(out_buf + first, dev->VoiceRxRing, take - first);
            }
            dev->VoiceRxTail = (dev->VoiceRxTail + take) % DADA_VOICE_RX_RING_BYTES;
            dev->VoiceRxCount -= take;
            KeReleaseSpinLock(&dev->VoiceRxLock, irql);
            *bytes_out = take;
            return STATUS_SUCCESS;
        }
        KeReleaseSpinLock(&dev->VoiceRxLock, irql);

        if (InterlockedCompareExchange(&dev->VoiceHostRxActive, 0, 0) == 0 ||
            InterlockedCompareExchange(&dev->Stopping, 0, 0) != 0) {
            return STATUS_END_OF_FILE;
        }
        if (attempt > 0u || timeout_ms == 0u) {
            return STATUS_SUCCESS;
        }
        LARGE_INTEGER wait_time;
        wait_time.QuadPart = -(LONGLONG)timeout_ms * 10000LL;
        (VOID)KeWaitForSingleObject(&dev->VoiceRxEvent, Executive, KernelMode, FALSE, &wait_time);
    }
    return STATUS_SUCCESS;
}

NTSTATUS DadaAudioVoiceWriteTxPcm(
    PDADA_AUDIO_DEV dev,
    const UCHAR *in_buf,
    ULONG in_bytes,
    ULONG *written_out
) {
    if (written_out) *written_out = 0u;
    if (!dev || !in_buf || in_bytes < DADA_AUDIO_FRAME_BYTES || !written_out) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!dev->VoiceTxRing || InterlockedCompareExchange(&dev->VoiceHostTxActive, 0, 0) == 0 ||
        InterlockedCompareExchange(&dev->Stopping, 0, 0) != 0) {
        return STATUS_END_OF_FILE;
    }
    ULONG bytes = in_bytes & ~(DADA_AUDIO_FRAME_BYTES - 1u);
    if (bytes > DADA_VOICE_RX_RING_BYTES) {
        in_buf += (bytes - DADA_VOICE_RX_RING_BYTES);
        bytes = DADA_VOICE_RX_RING_BYTES;
    }

    KIRQL irql;
    KeAcquireSpinLock(&dev->VoiceTxLock, &irql);
    if (dev->VoiceTxCount + bytes > DADA_VOICE_RX_RING_BYTES) {
        ULONG drop = (dev->VoiceTxCount + bytes) - DADA_VOICE_RX_RING_BYTES;
        drop = (drop + 3u) & ~3u;
        if (drop > dev->VoiceTxCount) drop = dev->VoiceTxCount;
        dev->VoiceTxTail = (dev->VoiceTxTail + drop) % DADA_VOICE_RX_RING_BYTES;
        dev->VoiceTxCount -= drop;
    }
    ULONG first = min(bytes, DADA_VOICE_RX_RING_BYTES - dev->VoiceTxHead);
    RtlCopyMemory(dev->VoiceTxRing + dev->VoiceTxHead, in_buf, first);
    if (first < bytes) {
        RtlCopyMemory(dev->VoiceTxRing, in_buf + first, bytes - first);
    }
    dev->VoiceTxHead = (dev->VoiceTxHead + bytes) % DADA_VOICE_RX_RING_BYTES;
    dev->VoiceTxCount += bytes;
    KeReleaseSpinLock(&dev->VoiceTxLock, irql);

    *written_out = bytes;
    return STATUS_SUCCESS;
}

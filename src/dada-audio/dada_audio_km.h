/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_AUDIO_KM_H
#define DADA_AUDIO_KM_H

#include <ntddk.h>
#include "dada_audio_hw.h"
#include "../dada-smmu/abi.h"
#include "../dada-sensors/abi.h"
#include "../dada-haptics/abi.h"
#include "../dada-bluetooth/sco.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DADA_AUDIO_TAG 'uDaD'
#define DADA_VOICE_RX_RING_BYTES (64u * 1024u)

typedef struct _DADA_MIC_CTX DADA_MIC_CTX, *PDADA_MIC_CTX;

typedef struct _DADA_PCM_STREAM {
    PUCHAR Pcm;
    ULONG PcmSize;
    ULONG NotifyBytes;
    volatile LONG Offset;
    volatile LONG64 TransferredBytes;
    KSPIN_LOCK NotifyLock;
    PKEVENT NotifyEvent;
    KEVENT ReadyEvent;
    KEVENT IdleEvent;
    volatile LONG StreamAllocated;
    volatile NTSTATUS Status;
} DADA_PCM_STREAM, *PDADA_PCM_STREAM;

typedef struct _DADA_AUDIO_DEV {
    PDEVICE_OBJECT Fdo;
    PUCHAR Gcc;
    PUCHAR Se;
    PUCHAR Tlmm;

    KMUTEX I2cLock;
    ULONG SavedGccVoteBits;
    BOOLEAN ClocksVoted;
    ULONG SavedI2cCtl[2];
    BOOLEAN I2cPinsSaved;
    ULONG SavedRstCtl[2];
    ULONG SavedRstOut[2];
    BOOLEAN RstPinsSaved;
    ULONG SavedIrqCtl[2];
    BOOLEAN IrqPinsSaved;
    ULONG SavedMi2sCtl[3];
    BOOLEAN Mi2sPinsOn;

    ULONG I2cProto;
    ULONG LastI2cIrq;
    ULONG GpioRstCtl[2];
    NTSTATUS RpmhStatus;
    NTSTATUS AmpProbeStatus;
    ULONG AmpDevId[2];
    ULONG AmpRevId[2];
    ULONG AmpStatus1[2];
    ULONG AmpStatus2[2];
    ULONG AmpEint1[2];
    ULONG AmpGlobalSts[2];
    ULONG AmpDacIn[2];
    ULONG AmpBootRegs[4];
    BOOLEAN AmpsProbed;
    BOOLEAN AmpsActive;

    volatile LONG VolumeDbQ16[2];
    volatile LONG GainQ30[2];
    volatile LONG Muted[2];
    volatile LONG VolumeLimits;

    KMUTEX ControlLock;
    PKTHREAD WorkerThread;
    KEVENT WakeEvent;
    volatile LONG RunningMask;
    volatile LONG Stopping;
    BOOLEAN RetainedDma;
    BOOLEAN Started;

    NTSTATUS HardwareStatus;
    NTSTATUS SmmuStatus;
    ULONG SmmuRouteReason;
    ULONG SmmuSlot0;
    ULONG SmmuSlot1;
    NTSTATUS GlinkStatus;
    ULONG GlinkAcked;
    ULONG GlinkRemoteIntents;
    ULONG ShmMapHandle;
    ULONGLONG DspBaseAddress;
    ULONG LastGprOpcode;
    ULONG LastGprStatus;
    ULONG FailStep;
    ULONG FailGprOpcode;
    ULONG FailGprStatus;
    NTSTATUS MicStatus;
    ULONG MicSdwId;
    volatile LONG PlayGraphOpen;
    volatile LONG CaptureGraphOpen;
    volatile LONG PlayRawPeak;
    volatile LONG PlayScaledPeak;
    volatile LONG64 PlayBytesSubmitted;
    volatile LONG64 PlayBytesCompleted;
    volatile LONG64 CaptureBytesCompleted;

    DADA_PCM_STREAM Stream[2];

    /* Synchronized voice-call engine request/status state (owned by AudioWorkerMain under ControlLock) */
    KEVENT VoiceDoneEvent;
    volatile LONG VoiceCmd; /* 0=none, 1=start/probe, 2=control, 3=stop */
    volatile LONG VoiceActive;
    DADA_AUDIO_VOICE_START_REQ VoiceStartReq;
    const UCHAR *VoiceStartPayload;
    ULONG VoiceStartPayloadBytes;
    DADA_AUDIO_VOICE_CONTROL_REQ VoiceCtrlReq;
    DADA_AUDIO_VOICE_REPLY VoiceReply;

    /* Kernel ring buffer for Host-RX voice PCM tap (48 kHz stereo 16-bit LE) */
    KSPIN_LOCK VoiceRxLock;
    KEVENT VoiceRxEvent;
    PUCHAR VoiceRxRing;
    ULONG VoiceRxHead;
    ULONG VoiceRxTail;
    ULONG VoiceRxCount;
    volatile LONG VoiceHostRxActive;

    /* Kernel ring buffer for Host-TX voice PCM injection (48 kHz stereo 16-bit LE) */
    KSPIN_LOCK VoiceTxLock;
    PUCHAR VoiceTxRing;
    ULONG VoiceTxHead;
    ULONG VoiceTxTail;
    ULONG VoiceTxCount;
    volatile LONG VoiceHostTxActive;
} DADA_AUDIO_DEV, *PDADA_AUDIO_DEV;

static __forceinline ULONG DadaMmioRead32(PUCHAR base, ULONG offset) {
    return READ_REGISTER_ULONG((volatile ULONG *)(base + offset));
}

static __forceinline VOID DadaMmioWrite32(PUCHAR base, ULONG offset, ULONG value) {
    WRITE_REGISTER_ULONG((volatile ULONG *)(base + offset), value);
}

static __forceinline PUCHAR DadaTlmmPin(PDADA_AUDIO_DEV dev, ULONG pin) {
    return dev->Tlmm + pin * DADA_TLMM_STRIDE;
}

static __forceinline VOID DadaSleepMs(ULONG ms) {
    LARGE_INTEGER delay;
    delay.QuadPart = -(LONGLONG)ms * 10000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &delay);
}

/* i2c_cs35l43.c */
NTSTATUS DadaI2cAndAmpsInit(PDADA_AUDIO_DEV dev);
VOID DadaI2cAndAmpsTeardown(PDADA_AUDIO_DEV dev);
NTSTATUS DadaCs35l43StartStream(
    PDADA_AUDIO_DEV dev,
    VOID (*service_cb)(PDADA_AUDIO_DEV, PVOID),
    PVOID service_ctx
);
NTSTATUS DadaCs35l43SetVoiceRoute(PDADA_AUDIO_DEV dev, BOOLEAN speaker, BOOLEAN rx_muted);
VOID DadaCs35l43MuteStream(PDADA_AUDIO_DEV dev);
VOID DadaMi2sPinsConfigure(PDADA_AUDIO_DEV dev, BOOLEAN enable);

/* mic_wcd9395.c */
NTSTATUS DadaMicStart(
    PDADA_AUDIO_DEV dev,
    PDADA_MIC_CTX *out_mic,
    VOID (*service_cb)(PDADA_AUDIO_DEV, PVOID),
    PVOID service_ctx
);
VOID DadaMicStop(PDADA_AUDIO_DEV dev, PDADA_MIC_CTX mic);
VOID DadaMicSetMute(PDADA_MIC_CTX mic, BOOLEAN mute);
VOID DadaMicPoll(PDADA_MIC_CTX mic);

/* audio_engine.c */
NTSTATUS DadaAudioAdapterStart(PDADA_AUDIO_DEV dev, PDEVICE_OBJECT fdo);
VOID DadaAudioAdapterStop(PDADA_AUDIO_DEV dev);
NTSTATUS DadaAudioStreamStart(PDADA_AUDIO_DEV dev, BOOLEAN capture);
VOID DadaAudioStreamStop(PDADA_AUDIO_DEV dev, BOOLEAN capture);
VOID DadaAudioFillSnapshot(PDADA_AUDIO_DEV dev, DADA_AUDIO_SNAPSHOT *snap);
NTSTATUS DadaAudioVoiceStart(
    PDADA_AUDIO_DEV dev,
    const DADA_AUDIO_VOICE_START_REQ *req,
    const UCHAR *payload,
    ULONG payload_bytes,
    DADA_AUDIO_VOICE_REPLY *reply_out
);
NTSTATUS DadaAudioVoiceControl(
    PDADA_AUDIO_DEV dev,
    const DADA_AUDIO_VOICE_CONTROL_REQ *req,
    DADA_AUDIO_VOICE_REPLY *reply_out
);
NTSTATUS DadaAudioVoiceStop(PDADA_AUDIO_DEV dev, DADA_AUDIO_VOICE_REPLY *reply_out);
VOID DadaAudioVoiceGetStatus(PDADA_AUDIO_DEV dev, DADA_AUDIO_VOICE_REPLY *reply_out);
NTSTATUS DadaAudioVoiceReadRxPcm(
    PDADA_AUDIO_DEV dev,
    ULONG timeout_ms,
    UCHAR *out_buf,
    ULONG out_cap,
    ULONG *bytes_out
);
NTSTATUS DadaAudioVoiceWriteTxPcm(
    PDADA_AUDIO_DEV dev,
    const UCHAR *in_buf,
    ULONG in_bytes,
    ULONG *written_out
);

/* bth_hfp.cpp */
VOID DadaBthHfpGlobalInit(VOID);
VOID DadaBthHfpGlobalShutdown(VOID);
VOID DadaBthHfpAdapterStart(PDEVICE_OBJECT fdo, PDEVICE_OBJECT pdo);
VOID DadaBthHfpAdapterStop(PDEVICE_OBJECT fdo);
NTSTATUS DadaBthHfpHandleProbeIoctl(
    const DADA_BT_SCO_HFP_PROBE_REQ *req,
    DADA_BT_SCO_HFP_PROBE_RESP *resp
);

#ifdef __cplusplus
}
#endif

#endif

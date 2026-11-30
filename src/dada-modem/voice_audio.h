/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * User-mode voice-call audio controller inside dada_modem_service.exe.
 * Loads verified AudioReach voice-rx/voice-tx graph binaries from
 * C:\ProgramData\Dada\Modem\ro\voice-graph and drives \\.\DadaAudioDiag
 * automatically on QMI_VOICE CONVERSATION transitions & DadaPhone audio controls.
 */
#ifndef DADA_MODEM_VOICE_AUDIO_H
#define DADA_MODEM_VOICE_AUDIO_H

#include <windows.h>
#include "voice_audio_proto.h"

typedef void (*DADA_VOICE_AUDIO_LOG_FN)(const char *line);

typedef struct {
    HANDLE StopEvent;
    HANDLE WakeEvent;
    HANDLE Thread;
    CRITICAL_SECTION Lock;

    DADA_VOICE_ALL_CALLS PendingCalls;
    dm_u32 PendingSlot;
    dm_u32 DesiredRoute;    /* DADA_VOICE_ROUTE_EARPIECE or DADA_VOICE_ROUTE_SPEAKER */
    dm_u32 DesiredMicMuted; /* 0 or 1 */
    dm_u32 AppliedRoute;
    dm_u32 AppliedMicMuted;

    int Active;
    dm_u8 ActiveCallId;
    dm_u8 FailedCallId;
    int Started;
    DADA_VOICE_AUDIO_LOG_FN LogFn;

    /* Host-RX & Host-TX PCM bridge to Windows external audio endpoints (Bluetooth HFP/A2DP / USB) */
    HANDLE BridgeThread;
    HANDLE BridgeTxThread;
    HANDLE BridgeStopEvent;
    UINT BridgeDevId;
    UINT BridgeInDevId;
    int BridgeOutIs8kMono;
    volatile LONG BridgeMuted;
    int HostRxSession;
    int HostDuplexSession;
} DADA_VOICE_AUDIO;

int DadaVoiceAudioStart(DADA_VOICE_AUDIO *va, HANDLE stop_event, DADA_VOICE_AUDIO_LOG_FN log_fn);
void DadaVoiceAudioSyncCalls(DADA_VOICE_AUDIO *va, const DADA_VOICE_ALL_CALLS *calls, dm_u32 active_slot);
void DadaVoiceAudioSetControl(DADA_VOICE_AUDIO *va, const char *route, dm_u8 mic_muted);
void DadaVoiceAudioStop(DADA_VOICE_AUDIO *va);

/* Offline non-calling probe: loads voice-rx/tx assets and runs DADA_VOICE_FLAG_PROBE_ONLY
 * through \\.\DadaAudioDiag without touching Modem or placing any call. Returns 1 on success. */
int DadaVoiceAudioRunProbe(int with_backends, int with_host_rx, int with_host_tx, DADA_VOICE_AUDIO_LOG_FN log_fn);

#endif

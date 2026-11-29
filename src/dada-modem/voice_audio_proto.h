/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Portable AudioReach voice-graph binary parser, IOCTL request packer,
 * and connected-call audio state-machine decision logic.
 */
#ifndef DADA_MODEM_VOICE_AUDIO_PROTO_H
#define DADA_MODEM_VOICE_AUDIO_PROTO_H

#include "proto.h"
#include "voice.h"
#include "../dada-audio/dada_audio_hw.h"

typedef struct {
    const dm_u8 *RxSpf;
    dm_u32 RxSpfLen;
    const dm_u8 *RxConn;
    dm_u32 RxConnLen;
    const dm_u8 *RxCal;
    dm_u32 RxCalLen;
    const dm_u8 *RxPersist;
    dm_u32 RxPersistLen;
    const dm_u8 *TxSpf;
    dm_u32 TxSpfLen;
    const dm_u8 *TxConn;
    dm_u32 TxConnLen;
    const dm_u8 *TxCal;
    dm_u32 TxCalLen;
    const dm_u8 *TxPersist;
    dm_u32 TxPersistLen;
} DADA_VOICE_GRAPH_FILES;

typedef enum {
    DADA_VOICE_AUDIO_ACT_NONE  = 0,
    DADA_VOICE_AUDIO_ACT_START = 1,
    DADA_VOICE_AUDIO_ACT_STOP  = 2
} DADA_VOICE_AUDIO_ACTION;

/* Parse voice-rx/tx graph binaries and pack a ready-to-send DADA_AUDIO_VOICE_START_REQ
 * + contiguous payload buffer for DeviceIoControl(DADA_AUDIO_VOICE_START_IOCTL).
 * Returns total bytes written, or 0 on validation/bounds error. */
dm_u32 DadaVoiceAudioPackStartReq(
    const DADA_VOICE_GRAPH_FILES *files,
    dm_u32 vsid,
    dm_u32 flags,
    dm_u32 route,
    dm_u32 mic_muted,
    dm_u32 rx_muted,
    dm_u32 volume_index,
    dm_u8 *out_buf,
    dm_u32 out_cap
);

/* Decide whether voice audio should start, stop, or remain unchanged given QMI_VOICE calls.
 * Strict rule: ONLY start when a call is in DADA_VOICE_STATE_CONVERSATION (active),
 * never during originating/alerting/incoming/hold/disconnecting. */
DADA_VOICE_AUDIO_ACTION DadaVoiceAudioSelectAction(
    const DADA_VOICE_ALL_CALLS *calls,
    dm_u32 active_slot,
    int current_active,
    dm_u8 current_call_id,
    dm_u32 *vsid_out,
    dm_u8 *call_id_out
);

#endif

/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Pure C17, OS-independent QMI_VOICE (svc 9) protocol codec for Xiaomi 15 (dada).
 * Supports VoNR/VoLTE/CS call control, DTMF, dual-SIM subscription binding, and
 * ALL_CALL_STATUS indication/response parsing.
 */
#ifndef DADA_MODEM_VOICE_H
#define DADA_MODEM_VOICE_H

#include "abi.h"

#ifdef __cplusplus
extern "C" {
#endif

/* QMI_VOICE (svc 9) message IDs (verified against libqmi qmi-service-voice.json) */
#define DADA_VOICE_IND_REGISTER         0x0003u
#define DADA_VOICE_GET_SUPPORTED_MSGS   0x001Eu
#define DADA_VOICE_DIAL_CALL            0x0020u
#define DADA_VOICE_END_CALL             0x0021u
#define DADA_VOICE_ANSWER_CALL          0x0022u
#define DADA_VOICE_BURST_DTMF           0x0028u
#define DADA_VOICE_START_CONT_DTMF      0x0029u
#define DADA_VOICE_STOP_CONT_DTMF       0x002Au
#define DADA_VOICE_ALL_CALL_STATUS_IND  0x002Eu
#define DADA_VOICE_GET_ALL_CALL_INFO    0x002Fu
#define DADA_VOICE_MANAGE_CALLS         0x0031u
#define DADA_VOICE_BIND_SUBSCRIPTION    0x004Eu

/* QMI_VOICE call states */
#define DADA_VOICE_STATE_UNKNOWN        0x00u
#define DADA_VOICE_STATE_ORIGINATION    0x01u
#define DADA_VOICE_STATE_INCOMING       0x02u
#define DADA_VOICE_STATE_CONVERSATION   0x03u
#define DADA_VOICE_STATE_CC_IN_PROGRESS 0x04u
#define DADA_VOICE_STATE_ALERTING       0x05u
#define DADA_VOICE_STATE_HOLD           0x06u
#define DADA_VOICE_STATE_WAITING        0x07u
#define DADA_VOICE_STATE_DISCONNECTING  0x08u
#define DADA_VOICE_STATE_END            0x09u
#define DADA_VOICE_STATE_SETUP          0x0Au
#define DADA_VOICE_STATE_PRE_ALERTING   0x0Bu

/* QMI_VOICE call types */
#define DADA_VOICE_TYPE_VOICE           0x00u
#define DADA_VOICE_TYPE_VOIP            0x02u
#define DADA_VOICE_TYPE_EMERGENCY       0x09u

/* QMI_VOICE call direction */
#define DADA_VOICE_DIR_UNKNOWN          0x00u
#define DADA_VOICE_DIR_MO               0x01u
#define DADA_VOICE_DIR_MT               0x02u

/* QMI_VOICE call mode */
#define DADA_VOICE_MODE_UNKNOWN         0x00u
#define DADA_VOICE_MODE_CDMA            0x01u
#define DADA_VOICE_MODE_GSM             0x02u
#define DADA_VOICE_MODE_UMTS            0x03u
#define DADA_VOICE_MODE_LTE             0x04u
#define DADA_VOICE_MODE_NR5G            0x0Au

#define DADA_VOICE_MAX_CALLS            8u

typedef struct {
    dm_u16 QmiResult;
    dm_u16 QmiError;
    dm_u8 HasCallId;
    dm_u8 CallId;
} DADA_VOICE_CALL_RESP;

typedef struct {
    dm_u8 CallId;
    dm_u8 State;
    dm_u8 Type;
    dm_u8 Direction;
    dm_u8 Mode;
    dm_u8 Multiparty;
    dm_u8 Als;
    dm_u8 AlertingType;
    dm_u8 Presentation;
    dm_u16 EndReason;
    char Number[32];
} DADA_VOICE_CALL_INFO;

typedef struct {
    dm_u16 QmiResult;
    dm_u16 QmiError;
    dm_u32 Count;
    DADA_VOICE_CALL_INFO Calls[DADA_VOICE_MAX_CALLS];
} DADA_VOICE_ALL_CALLS;

const char *DadaVoiceStateName(dm_u8 state);
const char *DadaVoiceDirectionName(dm_u8 dir);
const char *DadaVoiceModeName(dm_u8 mode);

dm_u32 DadaVoiceBuildBindSub(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u8 sub_id);
dm_u32 DadaVoiceBuildIndRegister(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id);
dm_u32 DadaVoiceBuildDialCall(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, const char *number, dm_u8 call_type);
dm_u32 DadaVoiceBuildEndCall(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u8 call_id);
dm_u32 DadaVoiceBuildAnswerCall(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u8 call_id);
dm_u32 DadaVoiceBuildBurstDtmf(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u8 call_id, const char *digits);
dm_u32 DadaVoiceBuildGetAllCallInfo(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id);

int DadaVoiceDecodeCallResp(const dm_u8 *buf, dm_u32 len, dm_u16 expected_msg_id, DADA_VOICE_CALL_RESP *out);
int DadaVoiceDecodeAllCallStatus(const dm_u8 *buf, dm_u32 len, DADA_VOICE_ALL_CALLS *out);

#ifdef __cplusplus
}
#endif

#endif

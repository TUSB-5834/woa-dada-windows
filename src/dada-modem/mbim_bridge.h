/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * User-mode MBBCx (\\.\DadaWwan) <-> QRTR QMI (\\.\DadaModem) bridge running
 * inside dada_modem_service.exe.
 */
#ifndef DADA_MODEM_MBIM_BRIDGE_H
#define DADA_MODEM_MBIM_BRIDGE_H

#include <windows.h>
#include "mbim.h"
#include "ims_dcm_svc.h"
#include "voice.h"
#include "phone_ipc.h"
#include "voice_audio.h"
#include "../dada-wwan/wwan_abi.h"

typedef void (*DADA_MBIM_LOG_FN)(const char *line);

#define DADA_MBIM_QRTR_Q_SLOTS  16u
#define DADA_MBIM_WMS_IND_SLOTS 8u

typedef struct {
    dm_u32 SrcNode;
    dm_u32 SrcPort;
    dm_u32 Len;
    dm_u8 Data[2048];
} DADA_MBIM_QRTR_SLOT;

typedef struct {
    HANDLE ModemDev;
    HANDLE ModemTxDev;
    int OwnsModemTxDev;
    HANDLE WwanDev;
    HANDLE StopEvent;
    HANDLE Thread;
    HANDLE WwanRefreshThread;
    HANDLE QrtrRxEvent;
    CRITICAL_SECTION QrtrLock;
    CRITICAL_SECTION QmiOpLock;
    CRITICAL_SECTION WwanTxLock;
    DADA_WWAN_MBIM_MSG WwanTxBuf;
    DADA_MBIM_QRTR_SLOT QrtrQ[DADA_MBIM_QRTR_Q_SLOTS];
    dm_u32 QrtrHead;
    dm_u32 QrtrTail;

    /* Dedicated QMI_WMS (port 0x402A) RX & unsolicited indication queues */
    HANDLE WmsRxEvent;
    CRITICAL_SECTION WmsLock;
    CRITICAL_SECTION WmsOpLock;
    DADA_MBIM_QRTR_SLOT WmsQ[DADA_MBIM_QRTR_Q_SLOTS];
    dm_u32 WmsHead;
    dm_u32 WmsTail;
    DADA_MBIM_QRTR_SLOT WmsIndQ[DADA_MBIM_WMS_IND_SLOTS];
    dm_u32 WmsIndHead;
    dm_u32 WmsIndTail;
    dm_u16 NextWmsTxn;
    dm_u8 NextSmsConcatRef;
    int WmsInitialized;
    int ImsaBound;
    int LastImsReg;
    dm_u32 LastImsSms;
    dm_u32 LastImsVoip;

    /* Dedicated QMI_VOICE (port 0x402B) RX & unsolicited call-status queues */
    HANDLE VoiceRxEvent;
    CRITICAL_SECTION VoiceLock;
    CRITICAL_SECTION VoiceOpLock;
    DADA_MBIM_QRTR_SLOT VoiceQ[DADA_MBIM_QRTR_Q_SLOTS];
    dm_u32 VoiceHead;
    dm_u32 VoiceTail;
    DADA_MBIM_QRTR_SLOT VoiceIndQ[DADA_MBIM_WMS_IND_SLOTS];
    dm_u32 VoiceIndHead;
    dm_u32 VoiceIndTail;
    dm_u16 NextVoiceTxn;
    int VoiceInitialized;

    /* Phone IPC server (\\.\pipe\DadaPhone) & thread-safe snapshot state */
    CRITICAL_SECTION StateLock;
    DADA_VOICE_ALL_CALLS CurrentCalls;
    char AudioRoute[16];
    dm_u8 AudioMute;
    DADA_PHONE_IPC PhoneIpc;
    DADA_VOICE_AUDIO VoiceAudio;

    dm_u16 NextQmiTxn;
    dm_u32 ActivePdh;
    int WdaConfigured;
    int UserRadioOff;
    int SimProvisioned;
    DWORD BootInitTick;
    DWORD SimFirstSeenTick;
    int StateInitialized;
    int WwanRefreshed;
    int Started;
    DADA_IMSDCM_SVC *ImsDcm;
    DADA_MBIM_LOG_FN LogFn;
    DADA_MBIM_STATE State;
} DADA_MBIM_BRIDGE;

int DadaMbimBridgeStart(DADA_MBIM_BRIDGE *b, HANDLE modem_dev, HANDLE stop_event, DADA_MBIM_LOG_FN log_fn);
void DadaMbimBridgeSetImsDcm(DADA_MBIM_BRIDGE *b, DADA_IMSDCM_SVC *ims_dcm);
void DadaMbimBridgeDeliverQrtr(DADA_MBIM_BRIDGE *b, dm_u32 src_node, dm_u32 src_port, const dm_u8 *data, dm_u32 len);
void DadaMbimBridgeDeliverWms(DADA_MBIM_BRIDGE *b, dm_u32 src_node, dm_u32 src_port, const dm_u8 *data, dm_u32 len);
void DadaMbimBridgeDeliverVoice(DADA_MBIM_BRIDGE *b, dm_u32 src_node, dm_u32 src_port, const dm_u8 *data, dm_u32 len);
void DadaMbimBridgeStop(DADA_MBIM_BRIDGE *b);

#endif

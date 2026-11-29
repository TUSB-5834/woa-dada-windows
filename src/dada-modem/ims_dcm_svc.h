/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Win32 IMS-only DCM relay service thread inside dada_modem_service.exe.
 * Mirrors Linux /opt/dada-ims-dcm/dada-ims-dcm.py using dedicated QRTR ports:
 *  - DADA_MODEM_PORT_IMSDCM  (0x4018): QMI_IMSDCM server (0x0302 / 0x0101)
 *  - DADA_MODEM_PORT_IMS_WDS (0x4029): dedicated WDS client (mux_id = 200)
 */
#ifndef DADA_MODEM_IMS_DCM_SVC_H
#define DADA_MODEM_IMS_DCM_SVC_H

#include <windows.h>
#include "abi.h"
#include "ims_dcm.h"

typedef void (*DADA_IMSDCM_LOG_FN)(const char *line);

#define DADA_IMSDCM_Q_SLOTS 16u

typedef struct {
    dm_u32 SrcNode;
    dm_u32 SrcPort;
    dm_u32 Len;
    dm_u8 Data[1024];
} DADA_IMSDCM_QRTR_ITEM;

typedef struct {
    HANDLE ModemTxDev;
    HANDLE StopEvent;
    HANDLE Thread;
    HANDLE DcmEvent;
    HANDLE WdsEvent;
    CRITICAL_SECTION DcmLock;
    CRITICAL_SECTION WdsLock;
    DADA_IMSDCM_QRTR_ITEM DcmQ[DADA_IMSDCM_Q_SLOTS];
    dm_u32 DcmHead;
    dm_u32 DcmTail;
    DADA_IMSDCM_QRTR_ITEM WdsQ[DADA_IMSDCM_Q_SLOTS];
    dm_u32 WdsHead;
    dm_u32 WdsTail;
    volatile LONG Registered;
    volatile LONG PrimarySlot; /* 1 or 2 */
    int Started;
    int Published;
    int WdaDone;
    dm_u32 MpssNode;
    dm_u16 NextWdsTxn;
    dm_u16 NextIndTxn;
    dm_u32 ImsPdh;
    DADA_IMSDCM_ACTIVATE_REQ ActiveReq;
    char ActiveIp[64];
    DADA_IMSDCM_LOG_FN LogFn;
} DADA_IMSDCM_SVC;

int DadaImsDcmSvcStart(DADA_IMSDCM_SVC *s, HANDLE stop_event, DADA_IMSDCM_LOG_FN log_fn);
void DadaImsDcmSvcSetRegistered(DADA_IMSDCM_SVC *s, int registered, dm_u32 primary_slot_1based);
void DadaImsDcmSvcDeliverDcm(DADA_IMSDCM_SVC *s, dm_u32 src_node, dm_u32 src_port, const dm_u8 *data, dm_u32 len);
void DadaImsDcmSvcDeliverWds(DADA_IMSDCM_SVC *s, dm_u32 src_node, dm_u32 src_port, const dm_u8 *data, dm_u32 len);
void DadaImsDcmSvcStop(DADA_IMSDCM_SVC *s);

#endif

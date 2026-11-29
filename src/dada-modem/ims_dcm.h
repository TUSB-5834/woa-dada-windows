/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Pure C17, OS-independent QMI_IMSDCM (0x0302 / 0x0101) server protocol and
 * QMI_IMSA (0x21) status decoders for Xiaomi 15 (dada) VoNR/VoLTE & SMS-over-IMS.
 */
#ifndef DADA_MODEM_IMS_DCM_H
#define DADA_MODEM_IMS_DCM_H

#include "abi.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DADA_IMSDCM_INSTANCE            0x0101u
#define DADA_IMSDCM_MUX_ID              200u

/* QMI_IMSDCM message IDs */
#define DADA_IMSDCM_PDP_ACTIVATE        0x0020u
#define DADA_IMSDCM_PDP_DEACTIVATE      0x0021u
#define DADA_IMSDCM_RAT_PREF            0x0023u
#define DADA_IMSDCM_LINK_LOCAL          0x002Eu
#define DADA_IMSDCM_WIFI_DISCONNECT     0x0033u
#define DADA_IMSDCM_MODEM_LINK_ADD      0x0034u

/* QMI_IMSA (svc 33) message IDs */
#define DADA_IMSA_GET_REG_STATUS        0x0020u
#define DADA_IMSA_GET_SERVICES_STATUS   0x0021u
#define DADA_IMSA_BIND_SUBSCRIPTION     0x0033u

typedef struct {
    char Apn[32];
    dm_u32 ApnType;
    dm_u32 Rat;
    dm_u32 Family;      /* 0=IPv4, 1=IPv6 */
    dm_u16 Profile;
    dm_u16 Profile3gpp2;
    dm_u32 Sequence;
    dm_u32 Subscription; /* 0-based (slot - 1) */
    dm_u32 Slot;         /* 1-based (1 or 2) */
    dm_u32 Instance;
} DADA_IMSDCM_ACTIVATE_REQ;

typedef struct {
    dm_u16 QmiResult;
    dm_u16 QmiError;
    dm_u8 HasLegacyReg;
    dm_u8 LegacyReg;
    dm_u8 HasRegStatus;
    dm_u8 RegStatus;    /* 0=NotReg, 1=Registering, 2=Registered */
    dm_u16 RegError;
} DADA_IMSA_REG_STATUS;

typedef struct {
    dm_u16 QmiResult;
    dm_u16 QmiError;
    dm_u8 HasSms;
    dm_u32 SmsStatus;   /* 2=FullService */
    dm_u8 HasVoip;
    dm_u32 VoipStatus;  /* 2=FullService */
    dm_u8 HasVt;
    dm_u32 VtStatus;
} DADA_IMSA_SERVICES;

/* RFC 5952 IPv6 formatter (rejects :: and fe80::/10) & IPv4 formatter */
int DadaImsFormatIpv6(const dm_u8 addr[16], char *out, dm_u32 cap);
int DadaImsFormatIpv4(dm_u32 ipv4_host, char *out, dm_u32 cap);

/* QMI_IMSDCM server helpers */
int DadaImsDcmParseActivate(const dm_u8 *qmi, dm_u32 len, dm_u16 *txn_out, DADA_IMSDCM_ACTIVATE_REQ *out);
dm_u32 DadaImsDcmBuildSimpleResp(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u16 msg_id, dm_u16 qmi_error);
dm_u32 DadaImsDcmBuildActivateResp(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id,
                                   const DADA_IMSDCM_ACTIVATE_REQ *req, dm_u8 pdp_id);
dm_u32 DadaImsDcmBuildActivateInd(dm_u8 *buf, dm_u32 cap, dm_u16 ind_txn,
                                  const DADA_IMSDCM_ACTIVATE_REQ *req, dm_u8 pdp_id,
                                  const char *ip_ascii, dm_u16 qmi_error);
dm_u32 DadaImsDcmBuildDeactivateResp(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u16 msg_id,
                                     dm_u8 pdp_id, const dm_u8 *opt_tlv10, dm_u16 opt_tlv10_len);

/* QMI_IMSA client helpers */
dm_u32 DadaImsaBuildBindSub(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u32 sub_id);
int DadaImsaDecodeRegStatus(const dm_u8 *buf, dm_u32 len, DADA_IMSA_REG_STATUS *out);
int DadaImsaDecodeServices(const dm_u8 *buf, dm_u32 len, DADA_IMSA_SERVICES *out);

#ifdef __cplusplus
}
#endif

#endif

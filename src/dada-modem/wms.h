/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Pure C17, OS-independent QMI_WMS (svc 5) protocol codec and 3GPP TS 23.040
 * SMS PDU encoder/decoder (GSM-7 + UCS-2 UTF-8) for Xiaomi 15 (dada).
 */
#ifndef DADA_MODEM_WMS_H
#define DADA_MODEM_WMS_H

#include "abi.h"

#ifdef __cplusplus
extern "C" {
#endif

/* QMI_WMS (svc 5) message IDs */
#define DADA_WMS_SET_EVENT_REPORT       0x0001u
#define DADA_WMS_EVENT_REPORT_IND       0x0001u
#define DADA_WMS_RAW_SEND               0x0020u
#define DADA_WMS_RAW_READ               0x0022u
#define DADA_WMS_DELETE                 0x0024u
#define DADA_WMS_LIST_MESSAGES          0x0031u
#define DADA_WMS_GET_SMSC_ADDRESS       0x0034u
#define DADA_WMS_GET_DOMAIN_PREF        0x0040u
#define DADA_WMS_SEND_ACK               0x0044u
#define DADA_WMS_GET_TRANSPORT_REG      0x0048u
#define DADA_WMS_BIND_SUBSCRIPTION      0x004Cu
#define DADA_WMS_GET_READY              0x005Cu

/* QMI_WMS constants */
#define DADA_WMS_STORAGE_UIM            0x00u
#define DADA_WMS_STORAGE_NV             0x01u
#define DADA_WMS_STORAGE_NONE           0xFFu

#define DADA_WMS_FORMAT_GW_PP           0x06u /* QMI_WMS_MESSAGE_FORMAT_GSM_WCDMA_POINT_TO_POINT */
#define DADA_WMS_MODE_GW                0x01u /* QMI_WMS_MESSAGE_MODE_GSM_WCDMA */
#define DADA_WMS_PROTO_WCDMA            0x01u /* QMI_WMS_MESSAGE_PROTOCOL_WCDMA */

#define DADA_WMS_TAG_MT_READ            0x00u
#define DADA_WMS_TAG_MT_NOT_READ        0x01u
#define DADA_WMS_TAG_MO_SENT            0x02u
#define DADA_WMS_TAG_MO_NOT_SENT        0x03u

#define DADA_SMS_MAX_PDU_BYTES          180u
#define DADA_WMS_LIST_MAX               32u

typedef struct {
    dm_u16 QmiResult;
    dm_u16 QmiError;
    dm_u16 MessageId;
    dm_u8 HasRpCause;
    dm_u16 RpCause;
    dm_u8 HasTpCause;
    dm_u8 TpCause;
    dm_u8 SmsOnIms;
} DADA_WMS_SEND_RESP;

typedef struct {
    dm_u32 MemoryIndex;
    dm_u8 Tag;
} DADA_WMS_LIST_ITEM;

typedef struct {
    dm_u16 QmiResult;
    dm_u16 QmiError;
    dm_u32 Count;
    DADA_WMS_LIST_ITEM Items[DADA_WMS_LIST_MAX];
} DADA_WMS_LIST_RESP;

typedef struct {
    dm_u16 QmiResult;
    dm_u16 QmiError;
    dm_u8 Tag;
    dm_u8 Format;
    dm_u16 PduLen;
    dm_u8 Pdu[DADA_SMS_MAX_PDU_BYTES];
} DADA_WMS_READ_RESP;

typedef struct {
    dm_u16 QmiResult;
    dm_u16 QmiError;
    char Type[4];
    char Digits[32];
} DADA_WMS_SMSC_RESP;

typedef struct {
    /* Kind: 1 = MT_MESSAGE stored (TLV 0x10), 2 = TRANSFER_ROUTE_MT_MESSAGE (TLV 0x11) */
    dm_u8 Kind;
    /* Kind == 1 */
    dm_u8 StorageType;
    dm_u32 MemoryIndex;
    /* Kind == 2 */
    dm_u8 AckRequired; /* 1 if ack_indicator == 0 (SEND_ACK) */
    dm_u32 TransactionId;
    dm_u8 Format;
    dm_u16 PduLen;
    dm_u8 Pdu[DADA_SMS_MAX_PDU_BYTES];
    /* Optional SMS-on-IMS flag (TLV 0x19) */
    dm_u8 SmsOnIms;
} DADA_WMS_EVENT_IND;

typedef struct {
    char Sender[32];
    char Timestamp[24]; /* "YY-MM-DD HH:MM:SS" */
    dm_u8 Dcs;
    dm_u8 HasUdh;
    dm_u16 ConcatRef;   /* 0 if single-part */
    dm_u8 ConcatTotal;  /* 0 or 1 if single-part */
    dm_u8 ConcatSeq;    /* 1..ConcatTotal if multipart */
    char Text[512];     /* UTF-8 decoded text */
} DADA_SMS_DECODED;

/* QMI_WMS builders & decoders */
dm_u32 DadaWmsBuildBindSub(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u8 sub_id);
dm_u32 DadaWmsBuildSetEventReport(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u8 enable_mt);
dm_u32 DadaWmsBuildSendAck(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u32 ind_txn_id, dm_u8 proto, dm_u8 success);
dm_u32 DadaWmsBuildRawSend(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, const dm_u8 *pdu, dm_u16 pdu_len);
int DadaWmsDecodeRawSend(const dm_u8 *buf, dm_u32 len, DADA_WMS_SEND_RESP *out);
dm_u32 DadaWmsBuildListMessages(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u8 storage_type);
int DadaWmsDecodeListMessages(const dm_u8 *buf, dm_u32 len, DADA_WMS_LIST_RESP *out);
dm_u32 DadaWmsBuildRawRead(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u8 storage_type, dm_u32 index);
int DadaWmsDecodeRawRead(const dm_u8 *buf, dm_u32 len, DADA_WMS_READ_RESP *out);
dm_u32 DadaWmsBuildDelete(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u8 storage_type,
                          int has_index, dm_u32 index, int has_tag, dm_u8 tag);
int DadaWmsDecodeSmsc(const dm_u8 *buf, dm_u32 len, DADA_WMS_SMSC_RESP *out);
int DadaWmsDecodeEventInd(const dm_u8 *buf, dm_u32 len, DADA_WMS_EVENT_IND *out);
int DadaWmsDecodeSimpleU8(const dm_u8 *buf, dm_u32 len, dm_u16 expected_msg_id,
                          dm_u8 tlv_type, dm_u8 *val_out);

/* 3GPP TS 23.040 PDU helpers (leading 0x00 SCA byte included for QMI/MBIM) */
int DadaSmsNormalizeDeliverPdu(const dm_u8 *raw, dm_u16 raw_len,
                               dm_u8 *out, dm_u32 out_cap, dm_u16 *out_len);
int DadaSmsEncodeSubmitPdu(const char *recipient, const char *utf8_text,
                           dm_u8 *pdu_out, dm_u32 cap, dm_u16 *len_out);
/* Split arbitrary UTF-8 text into 1..max_parts 3GPP TS 23.040 SUBMIT PDUs (with UDH when >1 part). */
int DadaSmsEncodeSubmitMultipart(const char *recipient, const char *utf8_text, dm_u8 concat_ref,
                                 dm_u8 (*pdus_out)[DADA_SMS_MAX_PDU_BYTES], dm_u16 *lens_out,
                                 dm_u32 max_parts, dm_u32 *part_count_out);
int DadaSmsDecodeDeliverPdu(const dm_u8 *pdu, dm_u32 pdu_len, DADA_SMS_DECODED *out);

#ifdef __cplusplus
}
#endif

#endif

/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Pure C17, OS-independent MBIM 1.0 Errata + Microsoft MBIMEx 2.0 protocol
 * engine for Xiaomi 15 (dada) Windows 11 native Cellular / SIM management.
 */
#ifndef DADA_MODEM_MBIM_H
#define DADA_MODEM_MBIM_H

#include "abi.h"

#ifdef __cplusplus
extern "C" {
#endif

/* MBIM control message types */
#define DADA_MBIM_OPEN_MSG              0x00000001u
#define DADA_MBIM_CLOSE_MSG             0x00000002u
#define DADA_MBIM_COMMAND_MSG           0x00000003u
#define DADA_MBIM_HOST_ERROR_MSG        0x00000004u
#define DADA_MBIM_OPEN_DONE             0x80000001u
#define DADA_MBIM_CLOSE_DONE            0x80000002u
#define DADA_MBIM_COMMAND_DONE          0x80000003u
#define DADA_MBIM_FUNCTION_ERROR_MSG    0x80000004u
#define DADA_MBIM_INDICATE_STATUS_MSG   0x80000007u

/* MBIM command types */
#define DADA_MBIM_CMD_QUERY             0u
#define DADA_MBIM_CMD_SET               1u

/* MBIM status codes */
#define DADA_MBIM_STATUS_SUCCESS        0u
#define DADA_MBIM_STATUS_BUSY           1u
#define DADA_MBIM_STATUS_FAILURE        2u
#define DADA_MBIM_STATUS_SIM_NOT_INS    3u
#define DADA_MBIM_STATUS_NOT_INIT       14u
#define DADA_MBIM_STATUS_NO_DATA_CLASS  15u
#define DADA_MBIM_STATUS_NOT_REG        16u
#define DADA_MBIM_STATUS_NO_DEVICE_SUP  20u
#define DADA_MBIM_STATUS_INVALID_PARAM  22u
#define DADA_MBIM_STATUS_CONTEXT_NOT_ACT 28u

/* Basic Connect CIDs */
#define DADA_MBIM_CID_DEVICE_CAPS           1u
#define DADA_MBIM_CID_SUBSCRIBER_READY      2u
#define DADA_MBIM_CID_RADIO_STATE           3u
#define DADA_MBIM_CID_PIN                   4u
#define DADA_MBIM_CID_PIN_LIST              5u
#define DADA_MBIM_CID_HOME_PROVIDER         6u
#define DADA_MBIM_CID_PREF_PROVIDERS        7u
#define DADA_MBIM_CID_VISIBLE_PROVIDERS     8u
#define DADA_MBIM_CID_REGISTER_STATE        9u
#define DADA_MBIM_CID_PACKET_SERVICE        10u
#define DADA_MBIM_CID_SIGNAL_STATE          11u
#define DADA_MBIM_CID_CONNECT               12u
#define DADA_MBIM_CID_PROV_CONTEXTS         13u
#define DADA_MBIM_CID_IP_CONFIGURATION      15u
#define DADA_MBIM_CID_DEVICE_SERVICES       16u
#define DADA_MBIM_CID_DEV_SVC_SUB_LIST      19u
#define DADA_MBIM_CID_PACKET_STATS          20u
#define DADA_MBIM_CID_IP_PACKET_FILTERS     22u
#define DADA_MBIM_CID_MULTICARRIER_PROV     23u
#define DADA_MBIM_CID_EMERGENCY_MODE        24u

/* Microsoft Basic Connect Extensions CIDs */
#define DADA_MBIM_CID_MS_PROV_CONTEXT_V2    1u
#define DADA_MBIM_CID_MS_NET_BLACKLIST      2u
#define DADA_MBIM_CID_MS_LTE_ATTACH_CFG     3u
#define DADA_MBIM_CID_MS_LTE_ATTACH_STATUS  4u
#define DADA_MBIM_CID_MS_SYS_CAPS           5u
#define DADA_MBIM_CID_MS_DEVICE_CAPS_V2     6u
#define DADA_MBIM_CID_MS_SLOT_MAPPINGS      7u
#define DADA_MBIM_CID_MS_SLOT_INFO_STATUS   8u
#define DADA_MBIM_CID_MS_VERSION            15u

/* SMS CIDs */
#define DADA_MBIM_CID_SMS_CONFIG            1u
#define DADA_MBIM_CID_SMS_READ              2u
#define DADA_MBIM_CID_SMS_SEND              3u
#define DADA_MBIM_CID_SMS_DELETE            4u
#define DADA_MBIM_CID_SMS_STORE_STATUS      5u

/* MBIM SMS flags & message status (USB-IF MBIM 1.0 Section 10.5.17-21) */
#define DADA_MBIM_SMS_FLAG_ALL              0u
#define DADA_MBIM_SMS_FLAG_INDEX            1u
#define DADA_MBIM_SMS_FLAG_NEW              2u
#define DADA_MBIM_SMS_FLAG_OLD              3u
#define DADA_MBIM_SMS_FLAG_SENT             4u
#define DADA_MBIM_SMS_FLAG_DRAFT            5u

#define DADA_MBIM_SMS_STATUS_NEW            0u
#define DADA_MBIM_SMS_STATUS_OLD            1u
#define DADA_MBIM_SMS_STATUS_DRAFT          2u
#define DADA_MBIM_SMS_STATUS_SENT           3u

#define DADA_MBIM_SMS_MAX_SLOTS             32u
#define DADA_MBIM_SMS_MAX_PDU               180u

/* MBIM DataClass bits (Windows 11 WDK 26100 wwan.h: 0x20=LTE, 0x40=5G) */
#define DADA_MBIM_DC_NONE               0x00000000u
#define DADA_MBIM_DC_LTE                0x00000020u
#define DADA_MBIM_DC_5G                 0x00000040u
#define DADA_MBIM_DC_5G_NSA             0x00000040u
#define DADA_MBIM_DC_5G_SA              0x00000040u

/* MBIM Subscriber Ready State */
#define DADA_MBIM_READY_OFF             0u
#define DADA_MBIM_READY_INITIALIZED     1u
#define DADA_MBIM_READY_SIM_NOT_INS     2u
#define DADA_MBIM_READY_BAD_SIM         3u
#define DADA_MBIM_READY_FAILURE         4u
#define DADA_MBIM_READY_DEVICE_LOCKED   6u

/* MBIM Register State */
#define DADA_MBIM_REG_UNKNOWN           0u
#define DADA_MBIM_REG_DEREGISTERED      1u
#define DADA_MBIM_REG_SEARCHING         2u
#define DADA_MBIM_REG_HOME              3u
#define DADA_MBIM_REG_ROAMING           4u
#define DADA_MBIM_REG_PARTNER           5u
#define DADA_MBIM_REG_DENIED            6u

/* MBIM Packet Service State */
#define DADA_MBIM_PS_UNKNOWN            0u
#define DADA_MBIM_PS_ATTACHING          1u
#define DADA_MBIM_PS_ATTACHED           2u
#define DADA_MBIM_PS_DETACHING          3u
#define DADA_MBIM_PS_DETACHED           4u

/* MBIM Activation State */
#define DADA_MBIM_ACT_UNKNOWN           0u
#define DADA_MBIM_ACT_ACTIVATED         1u
#define DADA_MBIM_ACT_ACTIVATING        2u
#define DADA_MBIM_ACT_DEACTIVATED       3u
#define DADA_MBIM_ACT_DEACTIVATING      4u

/* MBIM UICC Slot State */
#define DADA_MBIM_SLOT_UNKNOWN          0u
#define DADA_MBIM_SLOT_OFF_EMPTY        1u
#define DADA_MBIM_SLOT_OFF              2u
#define DADA_MBIM_SLOT_EMPTY            3u
#define DADA_MBIM_SLOT_NOT_READY        4u
#define DADA_MBIM_SLOT_ACTIVE           5u

extern const dm_u8 DADA_MBIM_UUID_BASIC_CONNECT[16];
extern const dm_u8 DADA_MBIM_UUID_SMS[16];
extern const dm_u8 DADA_MBIM_UUID_MS_BC_EXT[16];
extern const dm_u8 DADA_MBIM_UUID_CONTEXT_INTERNET[16];

typedef struct {
    dm_u32 Opened;
    dm_u16 HostMbimVer;
    dm_u16 HostMbimExtVer;

    /* Device identity */
    char DeviceId[32];        /* IMEI */
    char FirmwareInfo[96];    /* MPSS rev */
    char HardwareInfo[64];    /* Xiaomi 15 SM8750-AB */

    /* SIM & multi-slot */
    dm_u32 ReadyState;        /* DADA_MBIM_READY_* */
    char SubscriberId[32];    /* IMSI */
    char SimIccId[32];        /* ICCID */
    dm_u32 PinState;          /* 0=Unlocked, 1=Locked */
    dm_u32 SlotCount;         /* 2 */
    dm_u32 ActiveSlot;        /* 0 or 1 */
    dm_u32 SlotStates[2];     /* DADA_MBIM_SLOT_* */

    /* Radio & registration */
    dm_u32 HwRadioState;      /* 1=On */
    dm_u32 SwRadioState;      /* 0=Off, 1=On */
    dm_u32 RegisterState;     /* DADA_MBIM_REG_* */
    dm_u32 RegisterMode;      /* 1=Auto */
    dm_u32 DataClass;         /* DADA_MBIM_DC_* */
    dm_u32 PacketState;       /* DADA_MBIM_PS_* */
    dm_u32 FrequencyRange;    /* 1=FR1 for 5G, 0 otherwise */
    dm_u64 UplinkSpeed;       /* bps */
    dm_u64 DownlinkSpeed;     /* bps */
    char ProviderId[16];      /* e.g. "46011" */
    char ProviderName[48];    /* e.g. "China Telecom" */

    /* Signal */
    dm_u32 Rssi;              /* 0..31 or 99 */
    dm_u32 ErrorRate;         /* 99 = unknown */
    dm_i32 RsrpDbm;           /* e.g. -89, 0 if unknown */
    dm_i32 SnrTenthDb;        /* e.g. 215 (=21.5 dB), 0 if unknown */
    dm_u32 SignalInterval;    /* default 5 */
    dm_u32 RssiThreshold;     /* default 2 */

    /* Data session 0 */
    dm_u32 ActivationState;   /* DADA_MBIM_ACT_* */
    dm_u32 IpType;            /* 1=IPv4 */
    char Apn[64];             /* active or default APN */
    dm_u32 Ipv4HostOrder;
    dm_u8 Ipv4PrefixLen;
    dm_u32 Ipv4GwHostOrder;
    dm_u32 Ipv4Dns1HostOrder;
    dm_u32 Ipv4Dns2HostOrder;
    dm_u32 Mtu;

    /* Packet stats */
    dm_u64 InOctets;
    dm_u64 InPackets;
    dm_u64 OutOctets;
    dm_u64 OutPackets;
    dm_u32 InDiscards;
    dm_u32 OutDiscards;

    /* SMS store (3GPP PDU) */
    dm_u32 SmsReady;
    char SmsScAddress[32];
    dm_u32 SmsNextIndex;
    dm_u32 SmsLastNewIndex;
    struct {
        dm_u8 Used;
        dm_u8 Status;       /* DADA_MBIM_SMS_STATUS_* */
        dm_u8 ModemStorage; /* 0=UIM, 1=NV, 0xFF=RAM-only */
        dm_u32 Index;       /* 1-based MBIM MessageIndex */
        dm_u32 ModemIndex;
        dm_u16 PduLen;
        dm_u8 Pdu[DADA_MBIM_SMS_MAX_PDU];
    } Sms[DADA_MBIM_SMS_MAX_SLOTS];
} DADA_MBIM_STATE;

typedef struct {
    int (*OnSetRadio)(void *ctx, dm_u32 radio_on, DADA_MBIM_STATE *st);
    int (*OnConnect)(void *ctx, dm_u32 session_id, dm_u32 activate, const char *apn, dm_u32 ip_type, DADA_MBIM_STATE *st);
    int (*OnSwitchSlot)(void *ctx, dm_u32 slot_index, DADA_MBIM_STATE *st);
    void (*OnRefreshStats)(void *ctx, DADA_MBIM_STATE *st);
    int (*OnSmsSend)(void *ctx, const dm_u8 *pdu, dm_u16 pdu_len, dm_u32 *msg_ref_out, DADA_MBIM_STATE *st);
    int (*OnSmsDelete)(void *ctx, dm_u32 flag, dm_u32 index, DADA_MBIM_STATE *st);
    int (*OnSmsSetConfig)(void *ctx, const char *sc_addr, DADA_MBIM_STATE *st);
} DADA_MBIM_OPS;

void DadaMbimStateInit(DADA_MBIM_STATE *st);
dm_u32 DadaMbimSmsStoreAdd(DADA_MBIM_STATE *st, dm_u8 status, dm_u8 modem_storage,
                           dm_u32 modem_index, const dm_u8 *pdu, dm_u16 pdu_len);
void DadaMbimSmsStoreDeleteLocal(DADA_MBIM_STATE *st, dm_u32 flag, dm_u32 index);
dm_u32 DadaMbimRsrpToRssi(dm_i32 rsrp_dbm);
const char *DadaMbimDefaultApnForPlmn(const char *plmn);
const char *DadaMbimProviderNameForPlmn(const char *plmn);

dm_u32 DadaMbimHandleMessage(
    DADA_MBIM_STATE *st,
    const DADA_MBIM_OPS *ops,
    void *ops_ctx,
    const dm_u8 *req,
    dm_u32 req_len,
    dm_u8 *rsp,
    dm_u32 rsp_cap);

dm_u32 DadaMbimBuildIndicate(
    dm_u8 *out,
    dm_u32 cap,
    const dm_u8 uuid[16],
    dm_u32 cid,
    const dm_u8 *info,
    dm_u32 info_len);

dm_u32 DadaMbimBuildIndSubscriberReady(const DADA_MBIM_STATE *st, dm_u8 *out, dm_u32 cap);
dm_u32 DadaMbimBuildIndRadioState(const DADA_MBIM_STATE *st, dm_u8 *out, dm_u32 cap);
dm_u32 DadaMbimBuildIndRegisterState(const DADA_MBIM_STATE *st, dm_u8 *out, dm_u32 cap);
dm_u32 DadaMbimBuildIndPacketService(const DADA_MBIM_STATE *st, dm_u8 *out, dm_u32 cap);
dm_u32 DadaMbimBuildIndSignalState(const DADA_MBIM_STATE *st, dm_u8 *out, dm_u32 cap);
dm_u32 DadaMbimBuildIndConnect(const DADA_MBIM_STATE *st, dm_u32 session_id, dm_u8 *out, dm_u32 cap);
dm_u32 DadaMbimBuildIndIpConfig(const DADA_MBIM_STATE *st, dm_u32 session_id, dm_u8 *out, dm_u32 cap);
dm_u32 DadaMbimBuildIndSlotStatus(const DADA_MBIM_STATE *st, dm_u32 slot_idx, dm_u8 *out, dm_u32 cap);
dm_u32 DadaMbimBuildIndSmsConfig(const DADA_MBIM_STATE *st, dm_u8 *out, dm_u32 cap);
dm_u32 DadaMbimBuildIndSmsRead(const DADA_MBIM_STATE *st, dm_u32 msg_index, dm_u8 *out, dm_u32 cap);
dm_u32 DadaMbimBuildIndSmsStatus(const DADA_MBIM_STATE *st, dm_u32 flag, dm_u32 msg_index, dm_u8 *out, dm_u32 cap);

#ifdef __cplusplus
}
#endif

#endif

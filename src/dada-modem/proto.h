/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Portable C17 QRTR / QMI / RMTFS / PD-Mapper / TQFTP / DMS-UIM-NAS protocol core
 * for Xiaomi 15 (dada, SM8750-AB). Compiles cleanly on both Linux host (ASan/UBSan)
 * and freestanding Windows ARM64.
 */
#ifndef DADA_MODEM_PROTO_H
#define DADA_MODEM_PROTO_H

#include <stddef.h>
#include "abi.h"

/* QRTR protocol constants */
#define DADA_QRTR_VER_1                 1u
#define DADA_QRTR_VER_2                 3u
#define DADA_QRTR_TYPE_DATA             1u
#define DADA_QRTR_TYPE_HELLO            2u
#define DADA_QRTR_TYPE_BYE              3u
#define DADA_QRTR_TYPE_NEW_SERVER       4u
#define DADA_QRTR_TYPE_DEL_SERVER       5u
#define DADA_QRTR_TYPE_RESUME_TX        7u
#define DADA_QRTR_TYPE_NEW_LOOKUP       10u
#define DADA_QRTR_TYPE_DEL_LOOKUP       11u
#define DADA_QRTR_PORT_CTRL             0xFFFFFFFEu
#define DADA_QRTR_LOCAL_NODE            1u

/* Local daemon QRTR service IDs & ephemeral ports */
#define DADA_QMI_SVC_WDS                0x01u
#define DADA_QMI_SVC_DMS                0x02u
#define DADA_QMI_SVC_NAS                0x03u
#define DADA_QMI_SVC_WMS                0x05u
#define DADA_QMI_SVC_VOICE              0x09u
#define DADA_QMI_SVC_UIM                0x0Bu
#define DADA_QMI_SVC_RMTFS              0x0Eu   /* 14 */
#define DADA_QMI_SVC_IMS                0x12u   /* 18 (IMS Settings) */
#define DADA_QMI_SVC_WDA                0x1Au
#define DADA_QMI_SVC_IMSA               0x21u   /* 33 (IMS Application) */
#define DADA_QMI_SVC_DPM                0x2Fu   /* 47 (Data Port Mapper) */
#define DADA_QMI_SVC_IPA                0x31u   /* 49 */
#define DADA_QMI_SVC_SERVREG_LOC        0x40u   /* 64 (pd-mapper SERVREG_LOC) */
#define DADA_QRTR_SVC_QWESC             0x55u   /* 85 (QWES channel on MPSS) */
#define DADA_QMI_SVC_IMSDCM             0x0302u /* 770 (IMS Data Connection Manager) */
#define DADA_QRTR_SVC_QTEELS            0x0423u /* 1059 (QTEE License Service) */
#define DADA_QRTR_SVC_TQFTP             0x1000u /* 4096 */
#define DADA_QRTR_SVC_MINK_MODEM        0x1395u /* 5013 (MINK Modem Opener) */

#define DADA_MODEM_PORT_RMTFS           0x4010u
#define DADA_MODEM_PORT_PDMAP           0x4011u
#define DADA_MODEM_PORT_TQFTP           0x4012u
#define DADA_MODEM_PORT_IPA             0x4013u
#define DADA_MODEM_PORT_IPA_CLIENT      0x4014u
#define DADA_MODEM_PORT_MINK            0x4015u
#define DADA_MODEM_PORT_QTEELS          0x4016u
#define DADA_MODEM_PORT_QWESC_CLI       0x4017u
#define DADA_MODEM_PORT_IMSDCM          0x4018u
#define DADA_MODEM_PORT_QMI_CLIENT      0x4020u
#define DADA_MODEM_PORT_MBIM_CLI        0x4028u
#define DADA_MODEM_PORT_IMS_WDS         0x4029u
#define DADA_MODEM_PORT_WMS_CLI         0x402Au
#define DADA_MODEM_PORT_VOICE_CLI       0x402Bu
#define DADA_MODEM_PORT_VOICE_CLI1      0x402Cu
#define DADA_MODEM_PORT_WMS_CLI1        0x402Du

/* QMI message types */
#define DADA_QMI_REQUEST                0x00u
#define DADA_QMI_RESPONSE               0x02u
#define DADA_QMI_INDICATION             0x04u

/* QMI RMTFS message IDs (linux-msm/rmtfs) */
#define DADA_RMTFS_OPEN                 0x01u
#define DADA_RMTFS_CLOSE                0x02u
#define DADA_RMTFS_RW_IOVEC             0x03u
#define DADA_RMTFS_ALLOC_BUFF           0x04u
#define DADA_RMTFS_GET_DEV_ERROR        0x05u
#define DADA_RMTFS_FORCE_SYNC           0x06u

#define DADA_RMTFS_SECTOR_SIZE          512u
#define DADA_RMTFS_MAX_HANDLES          8u

/* QMI SERVREG_LOC (PD-Mapper) message IDs */
#define DADA_SERVREG_IND_REGISTER       0x20u
#define DADA_SERVREG_GET_DOMAIN_LIST    0x21u
#define DADA_SERVREG_PFR                0x22u

/* QMI DMS / UIM / NAS control-plane message IDs */
#define DADA_DMS_GET_MODEL              0x0022u
#define DADA_DMS_GET_REV                0x0023u
#define DADA_DMS_GET_IDS                0x0025u
#define DADA_DMS_GET_OP_MODE            0x002Du
#define DADA_DMS_SET_OP_MODE            0x002Eu
#define DADA_UIM_READ_TRANSPARENT       0x0020u
#define DADA_UIM_GET_CARD_STATUS        0x002Fu
#define DADA_UIM_SWITCH_SLOT            0x0047u
#define DADA_UIM_GET_SLOTS_STATUS       0x0048u
#define DADA_NAS_GET_SERVING_SYSTEM     0x0024u
#define DADA_NAS_GET_SIGNAL_INFO        0x004Fu

/* Phase 3 QMI_IPA (0x31), WDA (0x1A), and WDS (0x01) message IDs */
#define DADA_IPA_QMI_IND_REGISTER       0x0020u
#define DADA_IPA_QMI_INIT_DRIVER        0x0021u
#define DADA_IPA_QMI_INIT_COMPLETE      0x0022u
#define DADA_IPA_QMI_DRIVER_INIT_DONE   0x0035u

#define DADA_WDA_SET_DATA_FORMAT        0x0020u
#define DADA_WDA_GET_DATA_FORMAT        0x0021u
#define DADA_DPM_OPEN_PORT              0x0020u
#define DADA_DPM_CLOSE_PORT             0x0021u
#define DADA_WDA_EP_TYPE_EMBEDDED       4u /* QMI_DATA_ENDPOINT_TYPE_EMBEDDED (5 is BAM_DMUX) */
#define DADA_WDA_LINK_RAW_IP            2u
#define DADA_WDA_AGGR_QMAP              5u
#define DADA_WDA_AGGR_QMAPV5            9u

#define DADA_WDS_START_NET              0x0020u
#define DADA_WDS_STOP_NET               0x0021u
#define DADA_WDS_GET_PKT_SRVC_STATUS    0x0022u
#define DADA_WDS_GET_SETTINGS           0x002Du
#define DADA_WDS_SET_IP_FAMILY          0x004Du
#define DADA_WDS_BIND_SUBSCRIPTION      0x00AFu
#define DADA_WDS_BIND_MUX_DATA_PORT     0x00A2u

/* QMAP v5 framing constants */
#define DADA_QMAP_FLAG_PAD_MASK         0x3Fu
#define DADA_QMAP_FLAG_NEXT_HDR         0x40u
#define DADA_QMAP_FLAG_CMD              0x80u
#define DADA_QMAPV5_HDR_TYPE_CSUM       0x04u /* (2 << 1), no next hdr */

/* TQFTP opcodes (RFC 1350 + RFC 2347) */
#define DADA_TFTP_OP_RRQ                1u
#define DADA_TFTP_OP_WRQ                2u
#define DADA_TFTP_OP_DATA               3u
#define DADA_TFTP_OP_ACK                4u
#define DADA_TFTP_OP_ERROR              5u
#define DADA_TFTP_OP_OACK               6u

typedef struct {
    dm_u32 Version;
    dm_u32 Type;
    dm_u32 SrcNode;
    dm_u32 SrcPort;
    dm_u32 ConfirmRx;
    dm_u32 Size;
    dm_u32 DstNode;
    dm_u32 DstPort;
    const dm_u8 *Payload;
} DADA_QRTR_PACKET;

typedef struct {
    dm_u8 Flags;
    dm_u16 TxnId;
    dm_u16 MsgId;
    dm_u16 TlvLen;
    const dm_u8 *Tlvs;
} DADA_QMI_MSG;

typedef struct {
    dm_u8 Type;
    dm_u16 Len;
    const dm_u8 *Val;
} DADA_QMI_TLV;

/* QRTR framing */
dm_u32 DadaQrtrPackV1(dm_u8 *out, dm_u32 cap, dm_u32 type, dm_u32 src_node, dm_u32 src_port,
                      dm_u32 dst_node, dm_u32 dst_port, const dm_u8 *payload, dm_u32 payload_len);
dm_u32 DadaQrtrPackNewServer(dm_u8 *out, dm_u32 cap, dm_u32 service, dm_u32 instance,
                             dm_u32 node, dm_u32 port, dm_u32 dst_node);
dm_u32 DadaQrtrPackDelServer(dm_u8 *out, dm_u32 cap, dm_u32 service, dm_u32 instance,
                             dm_u32 node, dm_u32 port, dm_u32 dst_node);
int DadaQrtrUnpack(const dm_u8 *raw, dm_u32 len, DADA_QRTR_PACKET *pkt);

/* QMI TLV helpers */
int DadaQmiDecode(const dm_u8 *buf, dm_u32 len, DADA_QMI_MSG *msg);
dm_u32 DadaQmiBegin(dm_u8 *buf, dm_u32 cap, dm_u8 flags, dm_u16 txn_id, dm_u16 msg_id);
dm_u32 DadaQmiAddTlv(dm_u8 *buf, dm_u32 cap, dm_u32 pos, dm_u8 type, const void *val, dm_u16 len);
dm_u32 DadaQmiAddResult(dm_u8 *buf, dm_u32 cap, dm_u32 pos, dm_u16 result, dm_u16 error);
void DadaQmiFinish(dm_u8 *buf, dm_u32 total_len);
int DadaQmiTlvNext(const dm_u8 *tlvs, dm_u32 tlv_len, dm_u32 *cursor, DADA_QMI_TLV *out);

/* RMTFS safe allowlist + Copy-on-Write backend interface */
typedef struct {
    int (*ReadPartition)(void *ctx, const char *part_name, dm_u64 byte_off, dm_u8 *dst, dm_u32 len);
    int (*WritePartition)(void *ctx, const char *part_name, dm_u64 byte_off, const dm_u8 *src, dm_u32 len);
    int (*SyncPartition)(void *ctx, const char *part_name);
    int (*ReadShmem)(void *ctx, dm_u32 shmem_off, dm_u8 *dst, dm_u32 len);
    int (*WriteShmem)(void *ctx, dm_u32 shmem_off, const dm_u8 *src, dm_u32 len);
} DADA_RMTFS_OPS;

typedef struct {
    int Used;
    dm_u32 CallerId;
    char PartName[16];
} DADA_RMTFS_HANDLE;

typedef struct {
    dm_u64 ShmemPhys;
    dm_u32 ShmemSize;
    dm_u32 NextCallerId;
    DADA_RMTFS_HANDLE Handles[DADA_RMTFS_MAX_HANDLES];
    const DADA_RMTFS_OPS *Ops;
    void *OpsCtx;
    dm_u32 OpenCount;
    dm_u32 ReadSectors;
    dm_u32 WriteSectors;
} DADA_RMTFS_SERVER;

const char *DadaRmtfsMapPath(const char *modem_path);
void DadaRmtfsInit(DADA_RMTFS_SERVER *srv, dm_u64 shmem_phys, dm_u32 shmem_size,
                   const DADA_RMTFS_OPS *ops, void *ops_ctx);
dm_u32 DadaRmtfsHandleQmi(DADA_RMTFS_SERVER *srv, const dm_u8 *req, dm_u32 req_len,
                          dm_u8 *resp, dm_u32 resp_cap);

/* PD-Mapper / SERVREG_LOC database + QMI handler */
#define DADA_PDMAP_MAX_DOMAINS          16u
#define DADA_PDMAP_MAX_SERVICES         128u
#define DADA_PDMAP_STR_MAX              64u

typedef struct {
    char Name[DADA_PDMAP_STR_MAX];
    dm_u32 Instance;
    dm_u8 ServiceDataValid;
    dm_u32 ServiceData;
} DADA_PD_DOMAIN;

typedef struct {
    char ServiceName[DADA_PDMAP_STR_MAX];
    dm_u32 DomainIdx;
} DADA_PD_SERVICE;

typedef struct {
    dm_u32 DomainCount;
    dm_u32 ServiceCount;
    dm_u16 DbRevCount;
    DADA_PD_DOMAIN Domains[DADA_PDMAP_MAX_DOMAINS];
    DADA_PD_SERVICE Services[DADA_PDMAP_MAX_SERVICES];
} DADA_PDMAP_DB;

void DadaPdMapInit(DADA_PDMAP_DB *db);
int DadaPdMapLoadJson(DADA_PDMAP_DB *db, const char *json, dm_u32 len);
dm_u32 DadaPdMapHandleQmi(const DADA_PDMAP_DB *db, const dm_u8 *req, dm_u32 req_len,
                          dm_u8 *resp, dm_u32 resp_cap);

/* TQFTP path sanitizer & multi-session RRQ/WRQ/OACK/DATA handler */
#define DADA_TQFTP_DOMAIN_RO            1
#define DADA_TQFTP_DOMAIN_RW            2
#define DADA_TQFTP_DOMAIN_SHARED        3
#define DADA_TQFTP_MAX_SESSIONS         16u

typedef struct {
    int Domain;
    char RelPath[128];
} DADA_TQFTP_PATH;

typedef struct {
    int (*StatFile)(void *ctx, const DADA_TQFTP_PATH *path, dm_u32 *size_out);
    int (*ReadFileAt)(void *ctx, const DADA_TQFTP_PATH *path, dm_u32 offset, dm_u8 *dst, dm_u32 len, dm_u32 *got_out);
    int (*WriteFileAt)(void *ctx, const DADA_TQFTP_PATH *path, dm_u32 offset, const dm_u8 *src, dm_u32 len, int truncate);
    int (*DeleteFile)(void *ctx, const DADA_TQFTP_PATH *path);
} DADA_TQFTP_OPS;

typedef struct {
    int Active;
    int IsWrite;
    int Finished;
    DADA_TQFTP_PATH Path;
    dm_u32 FileSize;
    dm_u32 EndOffset;
    dm_u32 BlkSize;
    dm_u32 SeekOffset;
    dm_u16 NextBlock;
    dm_u32 RemoteNode;
    dm_u32 RemotePort;
    dm_u32 LastSeq;
} DADA_TQFTP_SESSION;

typedef struct {
    dm_u32 Seq;
    DADA_TQFTP_SESSION Sessions[DADA_TQFTP_MAX_SESSIONS];
} DADA_TQFTP_SERVER;

int DadaTqftpResolvePath(const char *tftp_path, int is_write, DADA_TQFTP_PATH *out);
void DadaTqftpServerInit(DADA_TQFTP_SERVER *srv);
dm_u32 DadaTqftpHandlePacket(DADA_TQFTP_SESSION *sess, const DADA_TQFTP_OPS *ops, void *ops_ctx,
                             dm_u32 src_node, dm_u32 src_port,
                             const dm_u8 *req, dm_u32 req_len, dm_u8 *resp, dm_u32 resp_cap);
dm_u32 DadaTqftpServerHandlePacket(DADA_TQFTP_SERVER *srv, const DADA_TQFTP_OPS *ops, void *ops_ctx,
                                   dm_u32 src_node, dm_u32 src_port,
                                   const dm_u8 *req, dm_u32 req_len, dm_u8 *resp, dm_u32 resp_cap);

/* Phase 2 QMI control-plane encoders/decoders (DMS / UIM / NAS) */
typedef struct {
    dm_u16 QmiResult;
    dm_u16 QmiError;
    char Text[128];
    dm_u8 OperatingMode;
    dm_u8 HasOperatingMode;
} DADA_DMS_INFO;

typedef struct {
    dm_u16 QmiResult;
    dm_u16 QmiError;
    dm_u8 SlotCount;
    dm_u8 CardState[2]; /* 0=Absent, 1=Present, 2=Error */
    dm_u8 UpinState[2];
    dm_u8 AppCount[2];
    dm_u8 PrimaryAppType[2]; /* 1=SIM, 2=USIM, 3=RUIM, 4=CSIM */
} DADA_UIM_CARD_STATUS;

typedef struct {
    dm_u16 QmiResult;
    dm_u16 QmiError;
    dm_u8 RegState; /* 0=NotReg, 1=Reg, 2=Searching, 3=Denied */
    dm_u8 CsAttach;
    dm_u8 PsAttach;
    dm_u8 SelectedNetwork;
    dm_u8 RadioIfCount;
    dm_u8 RadioIf[8]; /* 4=GSM, 5=UMTS, 8=LTE, 12=NR5G */
    dm_u16 Mcc;
    dm_u16 Mnc;
    dm_u8 HasPlmn;
    char OperatorName[64];
} DADA_NAS_SERVING_SYSTEM;

typedef struct {
    dm_u16 QmiResult;
    dm_u16 QmiError;
    dm_u8 HasLte;
    dm_i32 LteRssi;
    dm_i32 LteRsrq;
    dm_i32 LteRsrp;
    dm_i32 LteSnr;
    dm_u8 HasNr5g;
    dm_i32 Nr5gRsrp;
    dm_i32 Nr5gSnr;
    dm_i32 Nr5gRsrq;
} DADA_NAS_SIGNAL_INFO;

dm_u32 DadaQmiBuildEmptyReq(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u16 msg_id);
dm_u32 DadaDmsBuildSetOpMode(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u8 mode);
int DadaDmsDecodeStringResp(const dm_u8 *buf, dm_u32 len, dm_u16 expected_msg_id, DADA_DMS_INFO *out);
int DadaDmsDecodeOpModeResp(const dm_u8 *buf, dm_u32 len, DADA_DMS_INFO *out);
int DadaUimDecodeCardStatus(const dm_u8 *buf, dm_u32 len, DADA_UIM_CARD_STATUS *out);
int DadaNasDecodeServingSystem(const dm_u8 *buf, dm_u32 len, DADA_NAS_SERVING_SYSTEM *out);
int DadaNasDecodeSignalInfo(const dm_u8 *buf, dm_u32 len, DADA_NAS_SIGNAL_INFO *out);

/* Phase 3: QMI_IPA (0x31), WDA (0x1A), WDS (0x01), QMAP v5, and IPv4/ICMP helpers */
typedef struct {
    int ModemReady;
    int IndRegistered;
    int UcReady;
    int InitDriverSent;
    int InitCompleteSent;
    dm_u32 ModemClientNode;
    dm_u32 ModemClientPort;
    dm_u16 NextIndTxn;
    dm_u16 NextCliTxn;
} DADA_IPA_QMI_SERVER;

typedef struct {
    dm_u16 QmiResult;
    dm_u16 QmiError;
    dm_u32 LinkProtocol;
    dm_u32 UlAggrProto;
    dm_u32 DlAggrProto;
    dm_u32 DlMaxDatagrams;
    dm_u32 DlMaxSize;
} DADA_WDA_FORMAT_RESP;

typedef struct {
    dm_u16 QmiResult;
    dm_u16 QmiError;
    dm_u32 PacketDataHandle;
    dm_u16 CallEndReason;
    dm_u16 VerboseType;
    dm_u16 VerboseReason;
} DADA_WDS_START_RESP;

typedef struct {
    dm_u16 QmiResult;
    dm_u16 QmiError;
    dm_u8 HasIpv4;
    dm_u32 Ipv4Addr;    /* host-order u32: (a<<24)|(b<<16)|(c<<8)|d */
    dm_u32 SubnetMask;
    dm_u32 Gateway;
    dm_u32 Dns1;
    dm_u32 Dns2;
    dm_u32 Mtu;
    dm_u8 IpFamily;
    dm_u8 HasIpv6;
    dm_u8 Ipv6Addr[16]; /* network-order 16 bytes from TLV 0x25 */
    dm_u8 Ipv6Prefix;
    dm_u8 HasPcscf;
} DADA_WDS_SETTINGS;

typedef struct {
    dm_u8 MuxId;
    dm_u8 IsCmd;
    dm_u8 HasNextHdr;
    dm_u8 PadLen;
    dm_u32 PayloadOff;
    dm_u32 PayloadLen;
    dm_u32 FrameBytes;
} DADA_QMAP_FRAME;

void DadaIpaQmiServerInit(DADA_IPA_QMI_SERVER *srv);
dm_u32 DadaIpaBuildInitDriverReq(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u32 mem_offset, dm_u8 skip_uc_load);
dm_u32 DadaIpaBuildInitCompleteInd(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id);
dm_u32 DadaIpaHandleServerQmi(DADA_IPA_QMI_SERVER *srv, dm_u32 src_node, dm_u32 src_port,
                              const dm_u8 *req, dm_u32 req_len, dm_u8 *resp, dm_u32 resp_cap,
                              int *should_send_ind_out);
int DadaIpaHandleClientResp(DADA_IPA_QMI_SERVER *srv, const dm_u8 *resp, dm_u32 resp_len,
                            dm_u16 *qmi_res_out, dm_u16 *qmi_err_out, int *should_send_ind_out);

dm_u32 DadaDpmBuildOpenPort(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id,
                            dm_u32 ep_type, dm_u32 iface_id, dm_u32 rx_id, dm_u32 tx_id);
dm_u32 DadaWdaBuildSetDataFormat(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id,
                                 dm_u32 aggr_proto, dm_u32 dl_max_size, dm_u32 iface_id);
int DadaWdaDecodeSetDataFormat(const dm_u8 *buf, dm_u32 len, DADA_WDA_FORMAT_RESP *out);

dm_u32 DadaWdsBuildBindSubscription(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u32 subscription);
dm_u32 DadaWdsBuildBindMux(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u32 iface_id, dm_u8 mux_id);
dm_u32 DadaWdsBuildSetIpFamily(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u8 family);
dm_u32 DadaWdsBuildStartNet(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, const char *apn, dm_u8 ip_family);
dm_u32 DadaWdsBuildStartNetIms(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, const char *apn,
                               dm_u8 ip_family, dm_u8 profile_3gpp, dm_u8 call_type);
int DadaWdsDecodeStartNet(const dm_u8 *buf, dm_u32 len, DADA_WDS_START_RESP *out);
dm_u32 DadaWdsBuildGetSettings(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id);
dm_u32 DadaWdsBuildGetSettingsMask(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u32 req_mask);
int DadaWdsDecodeSettings(const dm_u8 *buf, dm_u32 len, DADA_WDS_SETTINGS *out);
int DadaWdsDecodePktSrvcStatus(const dm_u8 *buf, dm_u32 len, dm_u8 *conn_status_out);
dm_u32 DadaWdsBuildStopNet(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u32 pdh);

dm_u32 DadaQmapV1Pack(dm_u8 *out, dm_u32 cap, dm_u8 mux_id, const dm_u8 *ip_pkt, dm_u32 ip_len);
dm_u32 DadaQmapV5Pack(dm_u8 *out, dm_u32 cap, dm_u8 mux_id, const dm_u8 *ip_pkt, dm_u32 ip_len);
int DadaQmapNextFrame(const dm_u8 *buf, dm_u32 len, dm_u32 *cursor, DADA_QMAP_FRAME *out);

dm_u16 DadaInetChecksum(const dm_u8 *data, dm_u32 len);
dm_u32 DadaBuildIpv4IcmpEcho(dm_u8 *out, dm_u32 cap, dm_u32 src_ip, dm_u32 dst_ip,
                             dm_u16 icmp_id, dm_u16 icmp_seq, dm_u32 payload_len);
int DadaParseIpv4IcmpReply(const dm_u8 *pkt, dm_u32 len, dm_u32 *src_ip_out, dm_u32 *dst_ip_out,
                           dm_u8 *ttl_out, dm_u16 *id_out, dm_u16 *seq_out);

/* Phase 3B: L2 Ethernet + synthetic ARP gateway <-> Raw-IP QMAP v5/v1 bridge helpers */
void DadaWwanComputeSubnet(dm_u32 ip_host, dm_u32 *mask_out, dm_u32 *gw_out, dm_u8 *prefix_out);
int DadaWwanHandleTxEth(const dm_u8 *eth, dm_u32 eth_len,
                        const dm_u8 local_mac[6], const dm_u8 gw_mac[6],
                        dm_u32 local_ip, dm_u32 gw_ip,
                        dm_u8 mux_id, dm_u32 aggr_proto,
                        dm_u8 *qmap_out, dm_u32 qmap_cap, dm_u32 *qmap_len_out,
                        dm_u8 *arp_reply_out, dm_u32 arp_cap, dm_u32 *arp_len_out);
dm_u32 DadaWwanWrapRxIpv4(const dm_u8 *ip_pkt, dm_u32 ip_len,
                          const dm_u8 local_mac[6], const dm_u8 gw_mac[6],
                          dm_u8 *eth_out, dm_u32 eth_cap);

/* Phase 4 QMI SIM/IMEI/Multi-slot helpers for MBIMEx 2.0 */
int DadaDmsDecodeImei(const dm_u8 *buf, dm_u32 len, char *imei_out, dm_u32 cap);
dm_u32 DadaUimBuildReadTransparent(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id,
                                   dm_u8 session_type, dm_u16 file_id,
                                   const dm_u8 *path, dm_u8 path_len);
int DadaUimDecodeReadTransparent(const dm_u8 *buf, dm_u32 len,
                                 dm_u8 *data_out, dm_u32 cap, dm_u32 *len_out);
void DadaUimDecodeIccidBcd(const dm_u8 *bcd, dm_u32 bcd_len, char *out, dm_u32 cap);
void DadaUimDecodeImsiBcd(const dm_u8 *bcd, dm_u32 bcd_len, char *out, dm_u32 cap);
dm_u32 DadaUimBuildSwitchSlot(dm_u8 *buf, dm_u32 cap, dm_u16 txn_id, dm_u8 logical_slot, dm_u32 physical_slot);

#endif

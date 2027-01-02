/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_MODEM_H
#define DADA_MODEM_H

#include <ntddk.h>
#include <wdf.h>
#include "abi.h"

/* Xiaomi 15 (dada, SM8750-AB) verified stock live.dtb + sun_q6v5_pas.c hardware map */
#define DADA_SMEM_PHYS              0x81D00000ULL
#define DADA_SMEM_SIZE              0x00200000u
#define DADA_TCSR_MUTEX_PHYS        0x01F43000ULL
#define DADA_IPCC_PHYS              0x00406000ULL

#define DADA_SMEM_TOC_MAGIC         0x434F5424u
#define DADA_SMEM_PART_MAGIC        0x54525024u
#define DADA_SMEM_CANARY            0xA5A5u

/* APSS (0) <-> MPSS (1) SMEM, SMP2P, IPCC, GLINK identifiers from live.dtb */
#define DADA_MPSS_LOCAL_PID         0u
#define DADA_MPSS_REMOTE_PID        1u
#define DADA_MPSS_CRASH_SMEM_ITEM   421u

#define DADA_IPCC_SEND_ID           0x0Cu
#define DADA_IPCC_CLIENT_MPSS       2u
#define DADA_IPCC_SIGNAL_GLINK      0u
#define DADA_IPCC_SIGNAL_SMP2P      2u

/* qcom,smem = <0x1b3 0x1ac> -> inbound=435 (0x1B3, MPSS->APSS), outbound=428 (0x1AC, APSS->MPSS) */
#define DADA_SMP2P_MAGIC            0x504D5324u
#define DADA_MPSS_SMP2P_IN_ITEM     435u /* 0x1B3 */
#define DADA_MPSS_SMP2P_OUT_ITEM    428u /* 0x1AC */
#define DADA_SMP2P_ITEM_SIZE        0x158u

#define DADA_GLINK_DESC_ITEM        478u
#define DADA_GLINK_TX_ITEM          479u
#define DADA_GLINK_RX_ITEM          480u

#define GLINK_CMD_VERSION           0u
#define GLINK_CMD_VERSION_ACK       1u
#define GLINK_CMD_OPEN              2u
#define GLINK_CMD_CLOSE             3u
#define GLINK_CMD_OPEN_ACK          4u
#define GLINK_CMD_INTENT            5u
#define GLINK_CMD_RX_DONE           6u
#define GLINK_CMD_RX_INTENT_REQ     7u
#define GLINK_CMD_INTENT_REQ_ACK    8u
#define GLINK_CMD_TX_DATA           9u
#define GLINK_CMD_CLOSE_ACK         11u
#define GLINK_CMD_TX_DATA_CONT      12u
#define GLINK_CMD_READ_NOTIF        13u
#define GLINK_CMD_RX_DONE_REUSE     14u
#define GLINK_CMD_SIGNALS           15u
#define GLINK_FEATURES              1u

#define DADA_MODEM_IPCRTR_CID       1u
#define DADA_MODEM_DS_CID           2u

/* MPSS PAS & reserved memory map (covered by UEFI Dada_Reserved_4 and Dada_Reserved_5) */
#define MPSS_DTB_PAS_ID             0x26u
#define MPSS_DTB_MEM_PHYS           0x9B000000ULL
#define MPSS_DTB_MEM_SIZE           0x00080000u

#define MPSS_PAS_ID                 4u
#define MPSS_MEM_PHYS               0x8BA00000ULL
#define MPSS_MEM_SIZE               0x0F600000u

#define MPSS_DSM1_PHYS              0x84A00000ULL
#define MPSS_DSM1_SIZE              0x04900000u
#define MPSS_DSM2_PHYS              0x89300000ULL
#define MPSS_DSM2_SIZE              0x00A80000u

#define MPSS_RMTFS_SIZE             0x00400000u

/* IPA v5.5 + GSI v5.5 hardware map from sm8750.dtsi + ipa_data-sm8750.c */
#define DADA_IPA_REG_PHYS           0x03F40000ULL
#define DADA_IPA_REG_SIZE           0x00010000u
#define DADA_IPA_MEM_PHYS           0x03F50000ULL
#define DADA_IPA_MEM_SIZE           0x00005000u
#define DADA_IPA_GSI_PHYS           0x03E04000ULL
#define DADA_IPA_GSI_SIZE           0x000FC000u
#define DADA_IPA_PAS_ID             15u /* 0x0F */
#define DADA_IPA_GSI_MEM_PHYS       0x9B090000ULL
#define DADA_IPA_GSI_MEM_SIZE       0x0000A000u
#define DADA_IPA_SMEM_ITEM          497u
#define DADA_IPA_SMEM_SIZE          0x0000D800u
#define DADA_IPA_SMMU_SID_0         0x4A0u
#define DADA_IPA_SMMU_SID_1         0x4A2u

/* Transport (SMEM / SMP2P / GLINK / QRTR / AT) */
VOID DadaModemTransportInitialize(VOID);
VOID DadaModemTransportResume(VOID);
NTSTATUS DadaModemTransportStart(VOID);
VOID DadaModemTransportStop(VOID);
VOID DadaModemTransportWake(VOID);
BOOLEAN DadaModemIsDisplayOn(VOID);
BOOLEAN DadaModemTransportIsAlive(VOID);
VOID DadaModemFillSnapshot(DADA_MODEM_SNAPSHOT *snap);
VOID DadaModemDumpSmem(DADA_MODEM_SMEM_DUMP *dump);
NTSTATUS DadaModemSmemAllocItem(ULONG item, ULONG size, ULONGLONG *phys_out);
NTSTATUS DadaModemQrtrSend(const UCHAR *data, ULONG len);
NTSTATUS DadaModemQrtrRecv(ULONG timeout_ms, ULONG filter_port, DADA_MODEM_QRTR_RX_REP *rep);
NTSTATUS DadaModemAtSend(const UCHAR *data, ULONG len);
NTSTATUS DadaModemAtRecv(ULONG timeout_ms, DADA_MODEM_AT_RX_REP *rep);

/* PASSIVE_LEVEL MPSS & IPA PAS / RPMh / QMP / RMTFS shared memory */
NTSTATUS DadaScmCall4Ex(
    ULONGLONG fn_id,
    ULONGLONG arginfo,
    ULONGLONG arg0,
    ULONGLONG arg1,
    ULONGLONG arg2,
    ULONGLONG arg3,
    ULONGLONG *res_a0,
    ULONGLONG *res_a1,
    ULONGLONG *res_a2,
    ULONGLONG *res_a3,
    ULONG *wq_sleeps_out,
    ULONG *wq_timeouts_out,
    ULONG *last_wq_ctx_out);
NTSTATUS DadaScmCall4(
    ULONGLONG fn_id,
    ULONGLONG arginfo,
    ULONGLONG arg0,
    ULONGLONG arg1,
    ULONGLONG arg2,
    ULONGLONG arg3,
    ULONGLONG *res_a0,
    ULONGLONG *res_a1,
    ULONGLONG *res_a2,
    ULONGLONG *res_a3);
NTSTATUS DadaMpssBootFromWindows(DADA_MODEM_BOOT_REPLY *reply);
NTSTATUS DadaMpssShutdownFromWindows(DADA_MODEM_BOOT_REPLY *reply);
NTSTATUS DadaPasVoteIpaPower(BOOLEAN enable, ULONG *ip0_vote_out);
NTSTATUS DadaPasBootIpaFws(DADA_MODEM_BOOT_REPLY *reply);
VOID DadaMpssGetRmtfsInfo(DADA_MODEM_RMTFS_INFO *info);
BOOLEAN DadaMpssIsBooted(VOID);
BOOLEAN DadaMpssIsDsmAssigned(VOID);
NTSTATUS DadaMpssRmtfsRead(ULONG offset, UCHAR *dst, ULONG len);
NTSTATUS DadaMpssRmtfsWrite(ULONG offset, const UCHAR *src, ULONG len);
VOID DadaMpssCleanup(VOID);

/* Phase 4: QTEE EL1 SMCINVOKE + Listener CBO channel (lazy-started via IOCTL) */
NTSTATUS DadaQteeInit(DADA_MODEM_QTEE_INFO *info_out);
NTSTATUS DadaQteeInvoke(const DADA_MODEM_QTEE_INVOKE_REQ *req, DADA_MODEM_QTEE_INVOKE_REP *rep);
NTSTATUS DadaQteeListenerCreate(const DADA_MODEM_QTEE_LISTENER_REQ *req, DADA_MODEM_QTEE_LISTENER_REP *rep);
NTSTATUS DadaQteeCbWait(ULONG timeout_ms, DADA_MODEM_QTEE_CB_EVENT *ev_out);
NTSTATUS DadaQteeCbReply(const DADA_MODEM_QTEE_CB_REPLY *rep);
NTSTATUS DadaQteeShmRead(ULONG slot, ULONG offset, UCHAR *dst, ULONG len);
NTSTATUS DadaQteeShmWrite(ULONG slot, ULONG offset, const UCHAR *src, ULONG len);
NTSTATUS DadaQteeDispatchExternalCbo(const DADA_MODEM_QTEE_CBO_REQ *req, DADA_MODEM_QTEE_CBO_REP *rep);
VOID DadaQteeCleanup(VOID);

/* Phase 3: SM8750 IPA v5.5 + GSI v5.5 data plane (lazy-started via IOCTL) */
VOID DadaIpaSetDevice(WDFDEVICE device);
NTSTATUS DadaIpaStart(DADA_MODEM_IPA_STATUS *status_out);
NTSTATUS DadaIpaEnableData(DADA_MODEM_IPA_STATUS *status_out);
VOID DadaIpaGetStatus(DADA_MODEM_IPA_STATUS *status_out);
NTSTATUS DadaIpaTx(const UCHAR *data, ULONG len);
NTSTATUS DadaIpaRx(ULONG timeout_ms, DADA_MODEM_IPA_RX_REP *rep);
VOID DadaIpaWake(VOID);
VOID DadaIpaStop(VOID);

#endif

/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_SENSORS_H
#define DADA_SENSORS_H

#include <ntddk.h>
#include <wdf.h>
#include <hidport.h>
#include "abi.h"
#include "als_cal.h"
#include "proto.h"
#include "audio_glink.h"
#include "pmic_glink.h"
#include "../dada-smmu/abi.h"

#define DADA_FB_PHYS             0xFC800000ULL
#define DADA_FB_SAMPLE_ROWS      600u
#define DADA_FB_MAP_SIZE         0x002C0000u

#define DADA_SMEM_PHYS           0x81D00000ULL
#define DADA_SMEM_SIZE           0x00200000u
#define DADA_TCSR_MUTEX_PHYS     0x01F43000ULL
#define DADA_IPCC_PHYS           0x00406000ULL

#define DADA_SMEM_TOC_MAGIC      0x434F5424u
#define DADA_SMEM_PART_MAGIC     0x54525024u
#define DADA_SMEM_CANARY         0xA5A5u

#define DADA_IPCC_SEND_ID        0x0Cu
#define DADA_IPCC_CLIENT_LPASS   3u
#define DADA_IPCC_SIGNAL_GLINK   0u
#define DADA_IPCC_SIGNAL_SMP2P   2u

#define DADA_SMP2P_MAGIC         0x504D5324u
#define DADA_SMP2P_IN_ITEM       443u
#define DADA_SMP2P_OUT_ITEM      429u
#define DADA_SMP2P_ITEM_SIZE     0x158u

#define DADA_GLINK_DESC_ITEM     478u
#define DADA_GLINK_TX_ITEM       479u
#define DADA_GLINK_RX_ITEM       480u

#define GLINK_CMD_VERSION        0u
#define GLINK_CMD_VERSION_ACK    1u
#define GLINK_CMD_OPEN           2u
#define GLINK_CMD_CLOSE          3u
#define GLINK_CMD_OPEN_ACK       4u
#define GLINK_CMD_INTENT         5u
#define GLINK_CMD_RX_DONE        6u
#define GLINK_CMD_RX_INTENT_REQ  7u
#define GLINK_CMD_INTENT_REQ_ACK 8u
#define GLINK_CMD_TX_DATA        9u
#define GLINK_CMD_CLOSE_ACK      11u
#define GLINK_CMD_TX_DATA_CONT   12u
#define GLINK_CMD_READ_NOTIF     13u
#define GLINK_CMD_RX_DONE_REUSE  14u
#define GLINK_CMD_SIGNALS        15u
#define GLINK_FEATURES           1u

#define DADA_SEE_CID             6u
#define DADA_RPC_CID             7u
#define DADA_RPC_SIZE            0x10000u
#define DADA_RPC_DATA            (DADA_RPC_SIZE - PAGE_SIZE)
#define DADA_RPC_MAX_SIZE        0x500000u /* Up to 5 MiB contiguous DMA for audiopd dynamic .so.1 fread */
#define DADA_RPC_MAX_DATA        (DADA_RPC_MAX_SIZE - PAGE_SIZE)

NTSTATUS DadaTransportStart(WDFDEVICE filter_device, ULONG axis_sign_mask);
VOID DadaTransportStop(VOID);
VOID DadaTransportControlIo(WDFQUEUE queue, WDFREQUEST request, size_t out_len, size_t in_len, ULONG code);
VOID DadaTransportFileCleanup(WDFFILEOBJECT file_object);
NTSTATUS DadaSensorReadSample(ULONG kind, DADA_SENSOR_SAMPLE *out_sample);
VOID DadaSensorsFillSnapshot(DADA_SENSORS_SNAPSHOT *snap, ULONG hid_active_mask);
BOOLEAN DadaTransportIsAdspAlive(VOID);
BOOLEAN DadaTransportIsAdspReady(VOID);
BOOLEAN DadaTransportIsDisplayOn(VOID);
BOOLEAN DadaTransportIsStopping(VOID);
ULONG DadaTransportReadAdspSmp2pBits(VOID);
VOID DadaTransportWake(VOID);
NTSTATUS DadaAdspBootFromWindows(DADA_ADSP_BOOT_REPLY *reply);
NTSTATUS DadaAdspEnsureAudioRemoteHeap(ULONGLONG *phys_out, ULONGLONG *size_out, BOOLEAN *already_sent_out);
VOID DadaAdspMarkAudioHeapSent(VOID);

#endif

/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Shared kernel/user ABI for ROOT\DADAWWAN (MBBCx 1.0 + NetAdapterCx 2.5 Raw IP 5G NIC). */
#ifndef DADA_WWAN_ABI_H
#define DADA_WWAN_ABI_H

#include "../dada-modem/abi.h"

#define DADA_WWAN_DEVICE_NAME_W       L"\\Device\\DadaWwan"
#define DADA_WWAN_SYMLINK_NAME_W      L"\\DosDevices\\DadaWwan"
#define DADA_WWAN_USER_PATH_W         L"\\\\.\\DadaWwan"

#define DADA_WWAN_CTL_CODE(fn)        ((0x00000022u << 16) | ((fn) << 2))
#define DADA_WWAN_IOCTL_BASE          0x820u
#define DADA_WWAN_SET_LINK_IOCTL      DADA_WWAN_CTL_CODE(DADA_WWAN_IOCTL_BASE + 0u)
#define DADA_WWAN_GET_STATS_IOCTL     DADA_WWAN_CTL_CODE(DADA_WWAN_IOCTL_BASE + 1u)
#define DADA_WWAN_MBIM_ATTACH_IOCTL   DADA_WWAN_CTL_CODE(DADA_WWAN_IOCTL_BASE + 2u)
#define DADA_WWAN_MBIM_RX_IOCTL       DADA_WWAN_CTL_CODE(DADA_WWAN_IOCTL_BASE + 3u)
#define DADA_WWAN_MBIM_TX_IOCTL       DADA_WWAN_CTL_CODE(DADA_WWAN_IOCTL_BASE + 4u)

#define DADA_WWAN_MBIM_MAX_FRAG       4096u

typedef struct {
    dm_u32 Size;
    dm_u32 LinkUp;         /* 0 = disconnect, 1 = connect */
    dm_u32 Ipv4HostOrder;  /* Local IPv4 in host byte order (informational) */
    dm_u32 GwHostOrder;    /* Gateway IPv4 in host byte order (informational) */
    dm_u32 Mtu;            /* 576..1500 (default 1500) */
    dm_u32 MuxId;          /* QMAP mux_id (default 1) */
    dm_u32 AggrProto;      /* 9 = QMAPv5, 5 = QMAPv1 */
    dm_u32 SessionId;      /* MBIM SessionId (default 0) */
} DADA_WWAN_LINK_CFG;

typedef struct {
    dm_u32 Attach;         /* 1 = service handles MBIM, 0 = kernel fallback */
    dm_u32 Reserved;
} DADA_WWAN_MBIM_ATTACH_REQ;

typedef struct {
    dm_u32 TimeoutMs;
    dm_u32 Reserved;
} DADA_WWAN_MBIM_WAIT_REQ;

typedef struct {
    dm_u32 Length;
    dm_u32 Flags;
    dm_u8 Data[DADA_WWAN_MBIM_MAX_FRAG];
} DADA_WWAN_MBIM_MSG;

typedef struct {
    dm_u32 Size;
    dm_u32 LinkUp;
    dm_u32 ModemConnected;
    dm_u32 Ipv4HostOrder;
    dm_u32 GwHostOrder;
    dm_u32 Mtu;
    dm_u32 MuxId;
    dm_u32 AggrProto;
    dm_u64 TxEthFrames;
    dm_u64 TxIpv4Sent;
    dm_u64 TxArpReplies;
    dm_u64 TxDropped;
    dm_u64 RxQmapBatches;
    dm_u64 RxIpv4Delivered;
    dm_u64 RxDropped;
    dm_i32 LastModemStatus;
    dm_u32 ServiceAttached;
    dm_u32 AdapterCount;
    dm_u32 MbimCmdRx;
    dm_u32 MbimRspTx;
    dm_u32 MbimFallback;
    dm_u32 MbimCmdDropped;
    dm_u32 MbimRspDropped;
} DADA_WWAN_STATS;

#endif

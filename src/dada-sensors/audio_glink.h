/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_AUDIO_GLINK_H
#define DADA_AUDIO_GLINK_H

#include "abi.h"

#define DADA_AUDIO_CID              1u
#define DADA_AUDIO_LOCAL_INTENTS    16u
#define DADA_AUDIO_INTENT_SIZE      4096u
#define DADA_AUDIO_MAX_INTENTS      128u
#define DADA_AUDIO_RX_RING_SLOTS    64u

#ifndef GLINK_CMD_VERSION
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
#endif

typedef int (*DADA_GLINK_SEND_FN)(void *ctx, const ds_u8 *data, ds_u32 length);
typedef void (*DADA_GLINK_FIFO_READ_FN)(void *ctx, ds_u32 offset, ds_u8 *data, ds_u32 length);

typedef struct {
    ds_u32 Len;
    ds_u8 Data[DADA_AUDIO_GPR_MAX_PKT];
} DADA_AUDIO_RX_SLOT;

typedef struct {
    ds_u8 Opening;
    ds_u8 Acked;
    ds_u8 Requested;
    ds_u8 Reserved;
    ds_u32 Rcid;
    ds_u32 LocalIid;
    ds_u32 RemoteCount;
    ds_u32 RemoteIid[DADA_AUDIO_MAX_INTENTS];
    ds_u32 RemoteSize[DADA_AUDIO_MAX_INTENTS];
    ds_u8 RemoteFree[DADA_AUDIO_MAX_INTENTS];

    ds_u32 FragIid;
    ds_u32 FragLen;
    ds_u8 FragDrop;
    ds_u8 FragPad[3];
    ds_u8 FragBuf[DADA_AUDIO_INTENT_SIZE];

    ds_u32 RxHead;
    ds_u32 RxTail;
    ds_u32 RxCount;
    ds_u32 TxPackets;
    ds_u32 RxPackets;
    ds_u32 RxDropped;
    DADA_AUDIO_RX_SLOT RxRing[DADA_AUDIO_RX_RING_SLOTS];
} DADA_AUDIO_GLINK_CORE;

void DadaAudioCoreReset(DADA_AUDIO_GLINK_CORE *core);
void DadaAudioCoreFlushRx(DADA_AUDIO_GLINK_CORE *core);
ds_u32 DadaAudioCoreCountFreeIntents(const DADA_AUDIO_GLINK_CORE *core);
void DadaAudioCorePoll(DADA_AUDIO_GLINK_CORE *core, DADA_GLINK_SEND_FN send_fn, void *ctx);
int DadaAudioCoreHandleGlink(
    DADA_AUDIO_GLINK_CORE *core,
    ds_u16 cmd,
    ds_u16 p1,
    ds_u32 p2,
    ds_u32 tail,
    const ds_u32 *frame,
    DADA_GLINK_FIFO_READ_FN read_fn,
    DADA_GLINK_SEND_FN send_fn,
    void *ctx,
    int *rx_queued_out
);
int DadaAudioCoreSendGpr(
    DADA_AUDIO_GLINK_CORE *core,
    const ds_u8 *pkt,
    ds_u32 len,
    DADA_GLINK_SEND_FN send_fn,
    void *ctx
);
ds_u32 DadaAudioCorePopRx(
    DADA_AUDIO_GLINK_CORE *core,
    ds_u8 *out_buf,
    ds_u32 out_cap,
    ds_u32 *remaining_out
);

#ifdef _KERNEL_MODE
#include <wdf.h>

VOID DadaAudioGlinkInit(VOID);
VOID DadaAudioGlinkWakeWaiters(VOID);
VOID DadaAudioGlinkOnStop(BOOLEAN version_ready, DADA_GLINK_SEND_FN send_fn, void *ctx);
VOID DadaAudioGlinkPoll(BOOLEAN version_ready, BOOLEAN stopping, DADA_GLINK_SEND_FN send_fn, void *ctx);
BOOLEAN DadaAudioGlinkHandle(
    USHORT cmd,
    USHORT p1,
    ULONG p2,
    ULONG tail,
    const ULONG *frame,
    DADA_GLINK_FIFO_READ_FN read_fn,
    DADA_GLINK_SEND_FN send_fn,
    void *ctx
);
BOOLEAN DadaAudioGlinkIsActive(ULONGLONG now);
BOOLEAN DadaAudioGlinkHandleIoctl(
    WDFREQUEST request,
    size_t out_len,
    size_t in_len,
    ULONG code,
    BOOLEAN version_ready,
    DADA_GLINK_SEND_FN send_fn,
    void *ctx
);
#endif

#endif

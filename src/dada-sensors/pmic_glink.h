/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_PMIC_GLINK_H
#define DADA_PMIC_GLINK_H

#include "abi.h"
#include "audio_glink.h"

#define DADA_PMIC_CID              2u
#define DADA_PMIC_LOCAL_INTENTS    16u
#define DADA_PMIC_INTENT_SIZE      4096u
#define DADA_PMIC_MAX_INTENTS      128u
#define DADA_PMIC_RX_RING_SLOTS    64u

typedef struct {
    ds_u32 Len;
    ds_u8 Data[DADA_PMIC_GLINK_MAX_PKT];
} DADA_PMIC_RX_SLOT;

typedef struct {
    ds_u8 Opening;
    ds_u8 Acked;
    ds_u8 Requested;
    ds_u8 Reserved;
    ds_u32 Rcid;
    ds_u32 LocalIid;
    ds_u32 RemoteCount;
    ds_u32 RemoteIid[DADA_PMIC_MAX_INTENTS];
    ds_u32 RemoteSize[DADA_PMIC_MAX_INTENTS];
    ds_u8 RemoteFree[DADA_PMIC_MAX_INTENTS];

    ds_u32 FragIid;
    ds_u32 FragLen;
    ds_u8 FragDrop;
    ds_u8 FragPad[3];
    ds_u8 FragBuf[DADA_PMIC_INTENT_SIZE];

    ds_u32 RxHead;
    ds_u32 RxTail;
    ds_u32 RxCount;
    ds_u32 TxPackets;
    ds_u32 RxPackets;
    ds_u32 RxDropped;
    DADA_PMIC_RX_SLOT RxRing[DADA_PMIC_RX_RING_SLOTS];
} DADA_PMIC_GLINK_CORE;

void DadaPmicCoreReset(DADA_PMIC_GLINK_CORE *core);
void DadaPmicCoreFlushRx(DADA_PMIC_GLINK_CORE *core);
ds_u32 DadaPmicCoreCountFreeIntents(const DADA_PMIC_GLINK_CORE *core);
void DadaPmicCorePoll(DADA_PMIC_GLINK_CORE *core, DADA_GLINK_SEND_FN send_fn, void *ctx);
int DadaPmicCoreHandleGlink(
    DADA_PMIC_GLINK_CORE *core,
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
int DadaPmicCoreSend(
    DADA_PMIC_GLINK_CORE *core,
    const ds_u8 *pkt,
    ds_u32 len,
    DADA_GLINK_SEND_FN send_fn,
    void *ctx
);
ds_u32 DadaPmicCorePopRx(
    DADA_PMIC_GLINK_CORE *core,
    ds_u8 *out_buf,
    ds_u32 out_cap,
    ds_u32 *remaining_out
);

#ifdef _KERNEL_MODE
#include <wdf.h>

VOID DadaPmicGlinkInit(VOID);
VOID DadaPmicGlinkWakeWaiters(VOID);
VOID DadaPmicGlinkOnStop(BOOLEAN version_ready, DADA_GLINK_SEND_FN send_fn, void *ctx);
VOID DadaPmicGlinkPoll(BOOLEAN version_ready, BOOLEAN stopping, DADA_GLINK_SEND_FN send_fn, void *ctx);
BOOLEAN DadaPmicGlinkHandle(
    USHORT cmd,
    USHORT p1,
    ULONG p2,
    ULONG tail,
    const ULONG *frame,
    DADA_GLINK_FIFO_READ_FN read_fn,
    DADA_GLINK_SEND_FN send_fn,
    void *ctx
);
BOOLEAN DadaPmicGlinkIsActive(ULONGLONG now);
BOOLEAN DadaPmicGlinkHandleIoctl(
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

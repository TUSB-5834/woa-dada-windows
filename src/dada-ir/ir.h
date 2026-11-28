/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_IR_KM_H
#define DADA_IR_KM_H

#include <ntddk.h>
#include <wdf.h>
#include "core.h"

#define DADA_IR_POOL_TAG        'rIaD'
#define DADA_IR_RING_ELEMS      16u
#define DADA_IR_TRE_BYTES       16u
#define DADA_IR_RING_BYTES      (DADA_IR_RING_ELEMS * DADA_IR_TRE_BYTES) /* 256 */
#define DADA_IR_RING_POOL_BYTES 4096u
#define DADA_IR_DMA_DATA_BYTES  0x28000u /* 160 KiB contiguous DMA buffer (> 150 KB max frame) */

typedef struct {
    WDFDEVICE Device;
    WDFWAITLOCK Lock;

    PUCHAR Gcc;
    PUCHAR Se;
    PUCHAR GpiMap;
    PUCHAR Gpi;
    PUCHAR Pin;

    PUCHAR RingVirt;
    PHYSICAL_ADDRESS RingPhys;
    PUCHAR DataVirt;
    PHYSICAL_ADDRESS DataPhys;

    ULONG SavedVote;
    ULONG ChangedVote;
    BOOLEAN ClocksSaved;

    ULONG SavedPinCtl;
    ULONG SavedPinOut;
    BOOLEAN PinSaved;

    ULONG SavedMasks[6];
    BOOLEAN MasksSaved;

    BOOLEAN Owned[3]; /* [0]=TX ch0, [1]=RX ch1, [2]=EV ch0 */
    BOOLEAN Ready;
    BOOLEAN Pinned;

    ULONG TxWp;
    ULONG EvRp;
    ULONG EvWp;

    DADA_IR_SNAPSHOT Snap;
} DADA_IR_DEV, *PDADA_IR_DEV;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DADA_IR_DEV, DadaIrContext);

NTSTATUS DadaIrHwPrepare(PDADA_IR_DEV dev);
VOID DadaIrHwRelease(PDADA_IR_DEV dev);
NTSTATUS DadaIrHwEnterD0(PDADA_IR_DEV dev);
VOID DadaIrHwExitD0(PDADA_IR_DEV dev);
NTSTATUS DadaIrHwTransmitRaw(PDADA_IR_DEV dev, const uint8_t *data, uint32_t bytes, uint32_t spi_hz, DADA_IR_TX_REPLY *reply);
NTSTATUS DadaIrHwTransmitPattern(PDADA_IR_DEV dev, const DADA_IR_PATTERN_REQ *req, DADA_IR_TX_REPLY *reply);
VOID DadaIrHwGetSnapshot(PDADA_IR_DEV dev, DADA_IR_SNAPSHOT *out);

#endif

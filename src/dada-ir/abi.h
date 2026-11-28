/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_IR_ABI_H
#define DADA_IR_ABI_H

#include <stdint.h>

/* Device paths:
 *   Kernel: \Device\DadaIr
 *   User:   \\.\DadaIr
 */
#define DADA_IR_ABI_VERSION             1u
#define DADA_IR_DEFAULT_SPI_HZ          1920000u
#define DADA_IR_MIN_SPI_HZ              50000u
#define DADA_IR_MAX_SPI_HZ              19200000u
#define DADA_IR_MIN_CARRIER_HZ          20000u
#define DADA_IR_MAX_CARRIER_HZ          60000u
#define DADA_IR_DEFAULT_DUTY_PCT        30u
#define DADA_IR_MAX_PATTERN_COUNT       1024u
#define DADA_IR_MAX_TOTAL_US            600000u
#define DADA_IR_MAX_RAW_BYTES           150000u

/* IOCTLs on \\.\DadaIr (METHOD_BUFFERED, FILE_ANY_ACCESS, FILE_DEVICE_UNKNOWN). */
#define DADA_IR_SNAPSHOT_IOCTL          0x00222500u
#define DADA_IR_TRANSMIT_PATTERN_IOCTL  0x00222504u
#define DADA_IR_TRANSMIT_RAW_IOCTL      0x00222508u

typedef struct {
    uint32_t Size;
    uint32_t Version;
    int32_t HardwareStatus;
    int32_t SmmuStatus;
    uint32_t SmmuRouteReason;
    uint32_t SmmuSlot0;
    uint32_t SmmuSlot1;
    uint32_t SmmuS2cr;
    int32_t ClockStatus;
    int32_t GpiStatus;
    uint32_t SeProto;
    uint32_t IfDisableRo;
    uint32_t GpiiIndex;
    uint32_t GpiiEnabledMask;
    uint32_t DfsEnabled;
    uint32_t DfsLevelCount;
    uint32_t DfsRatesHz[8];
    uint32_t SelectedClkIdx;
    uint32_t SelectedSrcHz;
    uint32_t SelectedDiv;
    uint32_t ActualSpiHz;
    uint32_t DefaultSpiHz;
    uint32_t Gpio29SavedCtl;
    uint32_t Gpio29IdleCtl;
    uint32_t GpiErrorLog;
    uint32_t Ready;
    uint32_t Pinned;
    uint32_t TxCount;
    uint32_t ErrorCount;
    uint64_t TxBytesTotal;
    int32_t LastError;
    uint32_t LastErrorStep;
    uint32_t LastCarrierHz;
    uint32_t LastTxBytes;
} DADA_IR_SNAPSHOT;

typedef struct {
    uint32_t Size;
    uint32_t Version;
    uint32_t CarrierHz;      /* 20000..60000 Hz, e.g. 38000 */
    uint32_t DutyCyclePct;   /* 0 => default 30%, otherwise 10..50 */
    uint32_t SpiHz;          /* 0 => default 1920000 Hz */
    uint32_t PatternCount;   /* 1..DADA_IR_MAX_PATTERN_COUNT alternating mark/space us */
    uint32_t PatternUs[DADA_IR_MAX_PATTERN_COUNT];
} DADA_IR_PATTERN_REQ;

typedef struct {
    uint32_t Size;
    uint32_t Version;
    uint32_t SpiHz;          /* 0 => default 1920000 Hz */
    uint32_t DataBytes;      /* 1..DADA_IR_MAX_RAW_BYTES */
    uint8_t Data[1];         /* Variable-length 8-bit MSB-first SPI bitstream */
} DADA_IR_RAW_REQ;

typedef struct {
    uint32_t Size;
    uint32_t Version;
    uint32_t BytesTransmitted;
    uint32_t ActualSpiHz;
    uint32_t ClkIdx;
    uint32_t ClkDiv;
} DADA_IR_TX_REPLY;

#ifdef __cplusplus
static_assert(sizeof(DADA_IR_SNAPSHOT) == 168, "DADA_IR_SNAPSHOT ABI changed");
static_assert(sizeof(DADA_IR_TX_REPLY) == 24, "DADA_IR_TX_REPLY ABI changed");
#else
_Static_assert(sizeof(DADA_IR_SNAPSHOT) == 168, "DADA_IR_SNAPSHOT ABI changed");
_Static_assert(sizeof(DADA_IR_TX_REPLY) == 24, "DADA_IR_TX_REPLY ABI changed");
#endif

#endif

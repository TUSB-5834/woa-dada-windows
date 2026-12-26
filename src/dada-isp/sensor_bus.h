/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Kernel-mode multi-lens sensor bus (CCI0/1 + QUPv3_2 SE0/SE1 GENI I2C FIFO),
 * power/clock/MCLK/reset bring-up, EEPROM reader, and CSIPHY1..4 -> CSID0..2 ->
 * MC_TFE0..2 paired RDI0/RDI1 capture & ring-buffer streaming hooks.
 */
#pragma once

#include "isp.h"
#include "sensor_desc.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DADA_SENSOR_RING_MAX_SLOTS 4u

typedef struct _DADA_SENSOR_RING_SLOT {
    PUCHAR           Va;
    PHYSICAL_ADDRESS Pa;
    ULONG            AllocBytes;
    ULONG            Buf1Offset;
    PUCHAR           Buf1Va;
    PHYSICAL_ADDRESS Buf1Pa;
    ULONG            Buf1AllocBytes;
} DADA_SENSOR_RING_SLOT;

typedef struct _DADA_SENSOR_FRAME_INFO {
    ULONG     SlotIndex;
    PUCHAR    FrameVa;
    ULONGLONG FramePa;
    ULONG     Width;
    ULONG     Height;
    ULONG     Stride;
    ULONG     FrameBytes;
    ULONG     BayerOrder;
    ULONG     Packets;
    ULONG     MeasuredSize;
    ULONG     PairedMatch;
    ULONG     Rdi0EvenSectors;
    ULONG     Rdi1OddSectors;
    ULONGLONG SofTimestamp;
    ULONGLONG EofTimestamp;
} DADA_SENSOR_FRAME_INFO;

typedef struct _DADA_SENSOR_STREAM_CFG {
    ULONG Flags;        /* bit0: rx_only, bits[13:8]: dt, bits[20:16]: vc */
    ULONG SettleCount;  /* 0 = use reg blob / descriptor default */
    ULONG DataRateMbps; /* 0 = use reg blob / descriptor default */
    ULONG SlotCount;    /* 1..4 (default 3) */
} DADA_SENSOR_STREAM_CFG;

typedef struct _DADA_SENSOR_STREAM DADA_SENSOR_STREAM;

/* Lifecycle & per-bus SensorBusLock initialization */
NTSTATUS DadaSensorBusInit(_In_opt_ WDFDEVICE device);
VOID     DadaSensorBusPowerDown(VOID);
VOID     DadaSensorBusFreeDmaCache(VOID);
VOID     DadaSensorBusCleanup(VOID);

/* Multi-lens probe, EEPROM read, and single-frame paired-RDI capture */
NTSTATUS DadaSensorBusProbeLens(_In_ ULONG lens_id, _Out_ DADA_ISP_SENSOR_REPLY *reply);
NTSTATUS DadaSensorBusReadEeprom(_In_ ULONG lens_id, _In_ USHORT offset,
                                 _Out_writes_bytes_(len) PUCHAR buf, _In_ ULONG len,
                                 _Out_opt_ UCHAR *used_addr7);
NTSTATUS DadaSensorBusCaptureSingleFrame(_In_ ULONG lens_id, _In_ const DADA_ISP_CAPTURE_REQ *req,
                                         _Out_ DADA_ISP_CAPTURE_REPLY *reply);

/* Streaming ring-buffer capture hooks for continuous 30 fps ISP pipeline */
NTSTATUS DadaSensorStreamStart(_Out_ DADA_SENSOR_STREAM **out_stream,
                               _In_ ULONG lens_id,
                               _In_opt_ const DADA_SENSOR_STREAM_CFG *cfg);
NTSTATUS DadaSensorStreamStartMode(_Out_ DADA_SENSOR_STREAM **out_stream,
                                   _In_ ULONG lens_id,
                                   _In_ ULONG req_width,
                                   _In_ ULONG req_height,
                                   _In_ ULONG req_fps,
                                   _In_opt_ const DADA_SENSOR_STREAM_CFG *cfg);
BOOLEAN  DadaSensorStreamGetModeInfo(_In_ const DADA_SENSOR_STREAM *stream,
                                     _Out_ DADA_SENSOR_MODE_INFO *out_mode);
ULONG    DadaSensorStreamGetSlotCount(_In_ const DADA_SENSOR_STREAM *stream);
NTSTATUS DadaSensorStreamPollFrame(_In_ DADA_SENSOR_STREAM *stream,
                                   _In_ ULONG timeout_ms,
                                   _Out_ DADA_SENSOR_FRAME_INFO *out_frame);
VOID     DadaSensorStreamStop(_In_opt_ _Post_invalid_ DADA_SENSOR_STREAM *stream);

/* Serialized runtime sensor I2C/CCI register access (e.g. for 3A AE/AWB updates) */
NTSTATUS DadaSensorBusWriteReg(_In_opt_ DADA_SENSOR_STREAM *stream, _In_ ULONG lens_id,
                               _In_ USHORT reg_addr, _In_ USHORT value, _In_ UCHAR val_bytes);
NTSTATUS DadaSensorBusReadReg(_In_opt_ DADA_SENSOR_STREAM *stream, _In_ ULONG lens_id,
                              _In_ USHORT reg_addr, _Out_writes_bytes_(len) PUCHAR buf, _In_ ULONG len);
NTSTATUS DadaSensorBusApplyExposureGain(_In_opt_ DADA_SENSOR_STREAM *stream, _In_ ULONG lens_id,
                                        _In_ ULONG exposure_lines, _In_ ULONG gain_q8);

#ifdef __cplusplus
}
#endif

/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include <ntddk.h>
#include <wdf.h>
#include "core.h"

#define DN_TAG 'cfND'

typedef struct {
    WDFDEVICE device;
    WDFDEVICE control_device;
    WDFQUEUE pending_reads;
    WDFWAITLOCK io_lock;

    KEVENT poll_wake;
    PKTHREAD poll_thread;
    volatile LONG stopping;
    volatile LONG pending_read_count;

    /* Mapped MMIO regions */
    PUCHAR se;    /* 0x00A80000 (0x4000)  QUP1 SE0 GENI I2C */
    PUCHAR gcc;   /* 0x00100000 (0x60000) GCC clocks */
    PUCHAR tlmm;  /* 0x0F100000 (0x60000) TLMM GPIO 32..35, 75 */
    PUCHAR pdc;   /* 0x0B220000 (0x10000) PDC pin 68 CLKREQ */
    BOOLEAN hw_mapped;
    BOOLEAN pins_saved;
    BOOLEAN clocks_voted;

    ULONG saved_gcc_vote;
    ULONG saved_ctl[5];      /* GPIO 32, 33, 34, 35, 75 */
    ULONG saved_io[5];
    ULONG saved_intr_cfg35;
    ULONG saved_pdc_cfg68;
    ULONG saved_pdc_en2;

    ULONG transport_mode;    /* 1 = GENI I2C, 2 = GPIO bit-bang */
    ULONG geni_proto;
    ULONG geni_fifo_depth;
    ULONG pdc_version;
    ULONG clkreq_wakeup_en;
    ULONG last_i2c_irq;

    DN_CORE core;
} DN_KM_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DN_KM_CONTEXT, DnKmContext)

typedef struct {
    WDFDEVICE parent;
} DN_CONTROL_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DN_CONTROL_CONTEXT, DnControlContext)

NTSTATUS DnHardwareMap(DN_KM_CONTEXT *c);
VOID DnHardwareUnmap(DN_KM_CONTEXT *c);
NTSTATUS DnHardwarePowerOn(DN_KM_CONTEXT *c);
VOID DnHardwarePowerOff(DN_KM_CONTEXT *c);
void DnBindIo(DN_KM_CONTEXT *c, DN_IO *io);
void DnReadLiveGpios(DN_KM_CONTEXT *c, DADA_NFC_SNAPSHOT *snap);
VOID DnRecordProbe(DN_KM_CONTEXT *c, NTSTATUS status);

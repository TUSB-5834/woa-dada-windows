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

    /* Exact Apps-owned TLMM GPIO pages only (no GCC RCG, no PDC, no QUP SE writes) */
    PUCHAR pins32_35; /* 0x0F120000 (0x4000): GPIO 32 SDA, 33 SCL, 34 RESET, 35 CLKREQ */
    PUCHAR pin75;     /* 0x0F14B000 (0x1000): GPIO 75 IRQ */
    BOOLEAN hw_mapped;
    BOOLEAN pins_saved;
    BOOLEAN powered_on;

    ULONG saved_ctl[5];      /* GPIO 32, 33, 34, 35, 75 */
    ULONG saved_io[5];
    ULONG saved_intr_cfg35;

    ULONG transport_mode;    /* 2 = Open-drain GPIO32/33 100 kHz I2C */
    ULONG clkreq_wakeup_en;
    ULONG last_bus_lines;    /* bit1 = SDA high, bit0 = SCL high */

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

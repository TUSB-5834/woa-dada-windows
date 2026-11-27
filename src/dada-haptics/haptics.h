/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include <ntddk.h>
#include <wdf.h>
#include <vhf.h>
#include "core.h"

#define DH_TAG 'paHD'

typedef struct {
    WDFDEVICE device;
    WDFDEVICE control_device;
    WDFTIMER timer;
    WDFWAITLOCK lock;
    VHFHANDLE vhf;
    BOOLEAN vhf_started;
    PVOID display_callback;

    /* SPMI PMIC Arbiter v7 mapped slices for PPIDs 0x7f0 (cfg) and 0x7f1 (ptn) */
    PUCHAR observer[2];
    PUCHAR channel[2];
    ULONG spmi_version;
    ULONG apid[2];
    BOOLEAN irq_owner[2];

    DH_CORE core;
} DH_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DH_CONTEXT, DhContext)

typedef struct {
    WDFDEVICE parent;
} DH_CONTROL_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DH_CONTROL_CONTEXT, DhControlContext)

NTSTATUS DhHardwareMap(DH_CONTEXT *c);
VOID DhHardwareUnmap(DH_CONTEXT *c);
VOID DhHardwareDisableIrqs(DH_CONTEXT *c);
void DhBindIo(DH_CONTEXT *c, DH_IO *io);
VOID DhRecordProbe(DH_CONTEXT *c, NTSTATUS status);

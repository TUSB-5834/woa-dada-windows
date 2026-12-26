/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include <ntddk.h>
#include <wdf.h>
#include <hidport.h>
#include "core.h"

#define DH_TAG 'paHD'

typedef struct {
    WDFDEVICE device;
    WDFDEVICE control_device;
    WDFQUEUE reads;
    WDFTIMER timer;
    WDFWAITLOCK lock;
    PVOID display_callback;

    /* SPMI PMIC Arbiter v7 mapped slices: 0=cfg(0x7f0), 1=ptn(0x7f1), 2=hboost(0x7f2 RO), 3=sdam(0x09d RO) */
    PUCHAR observer[DH_MOD_COUNT];
    PUCHAR channel[DH_MOD_COUNT];
    ULONG spmi_version;
    ULONG apid[DH_MOD_COUNT];
    BOOLEAN irq_owner[DH_MOD_COUNT];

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

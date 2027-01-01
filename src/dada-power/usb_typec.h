/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_POWER_USB_TYPEC_H
#define DADA_POWER_USB_TYPEC_H

#include <ntddk.h>
#include "abi.h"
#include "spmi_v7.h"

typedef struct {
    PUCHAR Smmu;            /* 0x15000000 (0x2000: global + SMR + S2CR) */
    PUCHAR Gcc;             /* 0x00100000 (0x60000) */
    PUCHAR Qmp;             /* 0x088E8000 (0x3000) */
    PUCHAR Qscratch;        /* 0x0A6F8800 (0x1000) */

    dp_u32 Eusb2Apid;
    BOOLEAN Eusb2Found;
    BOOLEAN Eusb2HostApplied;
    dp_u8  Eusb2ForceEnE8;
    dp_u8  Eusb2ForceValED;

    dp_u32 UsbSmmuSlot;
    dp_u32 UsbSmmuSmr;
    dp_u32 UsbSmmuS2cr;
    BOOLEAN UsbSmmuAdded;
    BOOLEAN UsbSmmuChecked;

    dp_u32 ActiveOrient;        /* 0=unknown, 1=CC1(normal), 2=CC2(reverse) */
    dp_u32 OrientSwitchCount;
    BOOLEAN M31HostResynced;
    BOOLEAN QmpUsb3BootInited;
} DP_TYPEC_HW;

NTSTATUS DpTypecInit(DP_TYPEC_HW *hw, DP_SPMI_CTX *spmi, BOOLEAN spmi_ok);
VOID DpTypecUninit(DP_TYPEC_HW *hw);

/* Ensures DWC3 SID 0x40 has non-translating bypass S2CR in Apps SMMU,
 * configures eUSB2 repeater + QSCRATCH for Host mode when DWC3 is Host,
 * applies QMP USB3 Type-C CC orientation mux, and fills status telemetry. */
VOID DpTypecSyncAndSample(
    DP_TYPEC_HW *hw,
    PUCHAR dwc3,
    dp_u32 desired_orient,  /* 0=keep/unknown, 1=CC1(normal), 2=CC2(reverse) */
    BOOLEAN enable_eusb2_host,
    BOOLEAN touch_usb_mmio, /* TRUE only when an actual OTG/UFP/Hub host device is active */
    DADA_POWER_STATUS_REP *rep
);

VOID DpTypecReadDiag(
    DP_TYPEC_HW *hw,
    PUCHAR dwc3,
    DADA_POWER_USB_DIAG_REP *out
);

#endif

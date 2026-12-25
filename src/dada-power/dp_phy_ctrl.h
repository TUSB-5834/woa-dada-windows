/* SPDX-License-Identifier: GPL-3.0-or-later */
/* SM8750 (dada) MDSS DisplayPort Controller + DISPCC DPTX0 + QMP 3nm Combo DP PHY/PLL driver.
 * Enforces strict GCC & DISPCC GDSC/AHB gating before any MMIO access. */
#ifndef DADA_POWER_DP_PHY_CTRL_H
#define DADA_POWER_DP_PHY_CTRL_H

#include <ntddk.h>
#include "abi.h"
#include "dp_edid.h"
#include "dp_wcd939x.h"

typedef struct {
    PUCHAR Gcc;        /* 0x00100000 (0x60000) */
    PUCHAR TcsrRef;    /* 0x0F207000 (0x01000: tcsr_usb3_clkref_en at +0x008) */
    PUCHAR Dispcc;     /* 0x0AF00000 (0x10000) */
    PUCHAR DpCtrl;     /* 0x0AF54000 (0x04000: AHB +0, AUX +0x200, LINK +0x1000, P0 +0x2000, P1 +0x3000) */
    PUCHAR Qmp;        /* 0x088E8000 (0x04000: COM +0, DP_PLL +0x3000, TX0 +0x3400, TX1 +0x3800, DP_PHY +0x3C00) */
    BOOLEAN TcsrRefAdded;
    BOOLEAN UsbAuxClkAdded;
    BOOLEAN ComAuxClkAdded;
    BOOLEAN UsbPipeClkAdded;
    BOOLEAN AuxClkAdded;
    BOOLEAN LinkClkAdded;
    BOOLEAN LinkIntfClkAdded;
    BOOLEAN PixelClkAdded;
    BOOLEAN DpActive;
    BOOLEAN VideoStreamMode;
    dp_u32  ActiveRateMbps;
    dp_u32  ActiveLanes;
    dp_u32  ActiveCcOrient;
    dp_u32  CachedEdidLen;
    dp_u8   CachedEdid[256];
    DP_EDID_MODE CachedMode;
    dp_u32  LinkDropCount;
    dp_u32  HotplugPollDiv;
    dp_u32  SavedComMode;
    dp_u32  SavedComOvrd;
    dp_u32  SavedComTypec;
    dp_u8   ActivePhyLanes;
    BOOLEAN ActivePhyReverse;
} DP_HW_CTX;

NTSTATUS DpHwInit(DP_HW_CTX *hw);
VOID DpHwUninit(DP_HW_CTX *hw);

/* Safe read-only probe + optional temporary AUX clock enable to read DP_HW_VERSION & QMP DP_PHY_REV */
VOID DpHwProbe(DP_HW_CTX *hw, DP_I2C_BUS *i2c3, PUCHAR gpio152, DADA_POWER_DP_REP *rep);

/* Live silicon self-test: lock SM8750 QMP DP PLL at RBR (1.62G), HBR (2.7G), HBR2 (5.4G), then power off cleanly */
VOID DpHwSelfTestPll(DP_HW_CTX *hw, DP_I2C_BUS *i2c3, PUCHAR gpio152, DADA_POWER_DP_REP *rep);

/* Live WCD939x SBU AUX switch CC1/CC2 polarity self-test, then cleanly restore USB mode */
VOID DpHwSelfTestSbu(DP_HW_CTX *hw, DP_I2C_BUS *i2c3, PUCHAR gpio152, DADA_POWER_DP_REP *rep);

/* Full AUX / Link Training / 1080p60 Hardware TPG bring-up for plug-in monitor testing */
BOOLEAN DpHwAuxTransfer(
    DP_HW_CTX *hw,
    BOOLEAN native,
    BOOLEAN is_read,
    dp_u32 addr,
    dp_u8 *buf,
    dp_u32 len,
    BOOLEAN no_send_stop,
    dp_u32 *actual_out
);

VOID DpHwEnableTpg(
    DP_HW_CTX *hw,
    DP_I2C_BUS *i2c3,
    BOOLEAN reverse_cc2,
    dp_u32 force_lanes,
    DADA_POWER_DP_REP *rep
);

VOID DpHwDisable(DP_HW_CTX *hw, DP_I2C_BUS *i2c3);

VOID DpHwDumpDpcd(DP_HW_CTX *hw, DP_I2C_BUS *i2c3, BOOLEAN reverse_cc2, DADA_POWER_DP_REP *rep);

VOID DpHwPollHotplug(DP_HW_CTX *hw, DP_I2C_BUS *i2c3, BOOLEAN cable_attached);

VOID DpHwVideoControl(
    DP_HW_CTX *hw,
    DP_I2C_BUS *i2c3,
    dp_u32 detected_cc_orient,
    const DADA_POWER_DP_VIDEO_REQ *req,
    DADA_POWER_DP_VIDEO_REP *rep
);

#endif

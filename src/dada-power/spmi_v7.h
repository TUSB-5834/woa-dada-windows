/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_POWER_SPMI_V7_H
#define DADA_POWER_SPMI_V7_H

#include "abi.h"

typedef struct {
    dp_u32 Version;
    dp_u32 Count;
    PUCHAR Core;
    PUCHAR Cnfg;
} DP_SPMI_CTX;

NTSTATUS DpSpmiInit(DP_SPMI_CTX *ctx);
VOID DpSpmiUninit(DP_SPMI_CTX *ctx);
BOOLEAN DpSpmiFindPpid(DP_SPMI_CTX *ctx, dp_u32 ppid, dp_u32 *apid_out, dp_u32 *owner_out);
NTSTATUS DpSpmiReadReg(dp_u32 apid, dp_u8 reg, dp_u8 *val_out);
NTSTATUS DpSpmiWriteReg(dp_u32 apid, dp_u8 reg, dp_u8 val);

#endif

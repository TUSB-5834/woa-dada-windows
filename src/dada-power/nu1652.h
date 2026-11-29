/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_POWER_NU1652_H
#define DADA_POWER_NU1652_H

#include "abi.h"
#include "i2c_gpio.h"

#define NU1652_I2C_ADDR         0x41u

typedef struct {
    dp_u32 PowerGood;       /* GPIO57 pwr-det-int == 1 */
    dp_u32 CommOk;
    dp_u32 VoutMv;
    dp_u32 VrectMv;
    dp_u32 IoutMa;
    dp_u32 RxTempC;
    dp_u32 PowerMode;       /* 0=BPP, 1=EPP, ... */
    dp_u32 TxMaxPowerW;
    dp_u32 AdapterType;
    dp_u32 FodApplied;
} DP_NU1652_TELEM;

BOOLEAN DpNu1652ReadTelemetry(DP_I2C_BUS *bus, BOOLEAN power_good, DP_NU1652_TELEM *out);
BOOLEAN DpNu1652ApplyDefaultFod(DP_I2C_BUS *bus);
BOOLEAN DpNu1652SetRxVoutMv(DP_I2C_BUS *bus, dp_u32 vout_mv);

#endif

/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_POWER_I2C_GPIO_H
#define DADA_POWER_I2C_GPIO_H

#include "abi.h"

enum {
    DP_I2C_OK = 0,
    DP_I2C_BUSY = 1,
    DP_I2C_LINES_LOW = 2,
    DP_I2C_CLK_TIMEOUT = 3,
    DP_I2C_NACK = 4,
    DP_I2C_RESTORE_FAILED = 5,
    DP_I2C_UNMAPPED = 6
};

typedef struct {
    PUCHAR SdaBase;   /* TLMM pin page for SDA */
    PUCHAR SclBase;   /* TLMM pin page for SCL */
    PUCHAR SeBase;    /* Optional GENI SE base (to check busy bit 0x40) */
    dp_u32 LastSeStatus;
    dp_u8  HasHwFunc; /* Auto-latched when pins normally use QUP HW func != 0 */
} DP_I2C_BUS;

dp_u32 DpI2cReadReg8(DP_I2C_BUS *bus, dp_u8 addr7, dp_u8 reg, dp_u8 *out, dp_u32 len);
dp_u32 DpI2cWriteReg8(DP_I2C_BUS *bus, dp_u8 addr7, dp_u8 reg, const dp_u8 *data, dp_u32 len);
dp_u32 DpI2cReadReg16BE(DP_I2C_BUS *bus, dp_u8 addr7, dp_u16 reg, dp_u8 *out, dp_u32 len);
dp_u32 DpI2cWriteReg16BE(DP_I2C_BUS *bus, dp_u8 addr7, dp_u16 reg, const dp_u8 *data, dp_u32 len);

#endif

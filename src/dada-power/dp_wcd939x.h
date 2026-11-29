/* SPDX-License-Identifier: GPL-3.0-or-later */
/* WCD939x@0e USB-SS SBU1/SBU2 DisplayPort AUX polarity switch driver (I2C3 / QUP1_SE3)
 * for Xiaomi 15 (dada / SM8750-AB), following mainline drivers/usb/typec/mux/wcd939x-usbss.c. */
#ifndef DADA_POWER_DP_WCD939X_H
#define DADA_POWER_DP_WCD939X_H

#include "i2c_gpio.h"

#define WCD939X_I2C_ADDR  0x0Eu

typedef struct {
    dp_u8 Present;
    dp_u8 SwEnable403;
    dp_u8 SwSelect404;
    dp_u8 SwSelect405;
    dp_u8 UsbSsCntl419;
    dp_u8 DispAuxpThresh080;
    dp_u8 DispAuxpCtl081;
    dp_u8 ResetGpioHigh;
} DP_WCD939X_STATE;

BOOLEAN DpWcd939xReadReg(DP_I2C_BUS *bus, dp_u16 reg, dp_u8 *val);
BOOLEAN DpWcd939xWriteReg(DP_I2C_BUS *bus, dp_u16 reg, dp_u8 val);
BOOLEAN DpWcd939xUpdateBits(DP_I2C_BUS *bus, dp_u16 reg, dp_u8 mask, dp_u8 val);

BOOLEAN DpWcd939xProbe(DP_I2C_BUS *bus, PUCHAR reset_gpio_base, DP_WCD939X_STATE *out);
BOOLEAN DpWcd939xSetAuxMode(DP_I2C_BUS *bus, BOOLEAN enable_dp, BOOLEAN reverse_cc2, BOOLEAN keep_usb);

#endif

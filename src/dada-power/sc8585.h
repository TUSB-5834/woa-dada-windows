/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_POWER_SC8585_H
#define DADA_POWER_SC8585_H

#include "abi.h"
#include "i2c_gpio.h"

#define SC8585_I2C_ADDR         0x6Eu

typedef struct {
    dp_u32 Valid;
    dp_u32 Switching;
    dp_u32 OvpGateStat;
    dp_u32 WpcGateStat;
    dp_u8  Reg0A;       /* CONVERTER_STATE */
    dp_u8  Reg0B;       /* CTRL1 (CHG_EN, QB_EN, WPCGATE, OVPGATE) */
    dp_u8  Reg0D;       /* WDT / SS_TIMEOUT */
    dp_u8  Reg0E;       /* MODE */
    dp_u8  Reg0F;       /* GATE_STAT */
    dp_u8  Reg10;       /* INT_STAT */
    dp_u8  Reg13;       /* FLT_FLAG */
    dp_u8  Pad;
    dp_u32 IbusMa;
    dp_u32 VbusMv;
    dp_u32 VusbMv;
    dp_u32 VwpcMv;
    dp_u32 VoutMv;
    dp_u32 VbatMv;
    dp_i32 TdieC;
} DP_SC8585_TELEM;

BOOLEAN DpSc8585Detect(DP_I2C_BUS *bus, dp_u8 *dev_id_out);
BOOLEAN DpSc8585SetOvpGate(DP_I2C_BUS *bus, BOOLEAN enable);
BOOLEAN DpSc8585SetWpcGate(DP_I2C_BUS *bus, BOOLEAN enable);

/* Programs full hardware safety protections (BAT_OVP 4650mV, BUS_OVP 12V/22V,
 * USB_OVP 14V/22V, BUS_OCP <=5000mA, OUT_OVP 5000mV, PMID2OUT OVP/UVP, 5s WDT,
 * resonance 0x42=0x82, ADC continuous scan) for Forward 2:1 or 4:1 charge pump mode.
 * Does NOT enable CHG_EN; call DpSc8585EnableCharge(TRUE) only after VBUS matches ratio*VBAT. */
BOOLEAN DpSc8585Prepare(DP_I2C_BUS *bus, dp_u32 ratio, dp_u32 bus_ocp_ma);
BOOLEAN DpSc8585Prepare2to1(DP_I2C_BUS *bus, dp_u32 bus_ocp_ma);
BOOLEAN DpSc8585EnableCharge(DP_I2C_BUS *bus, BOOLEAN enable);
BOOLEAN DpSc8585PetWatchdog(DP_I2C_BUS *bus);
BOOLEAN DpSc8585ReadTelemetry(DP_I2C_BUS *bus, DP_SC8585_TELEM *out);

#endif

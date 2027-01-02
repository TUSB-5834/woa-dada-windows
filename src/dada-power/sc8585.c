/* SPDX-License-Identifier: GPL-3.0-or-later */
/* SC8585@6e 2:1 / 4:1 Charge Pump hardware driver (I2C5) for Xiaomi 15 (dada).
 * Strictly follows stock sc8581.c / sc8581_reg.h with SC8585-specific scaling
 * and mandatory 5-second hardware watchdog + OVP/OCP/UCP/PMID2OUT protections. */
#include "sc8585.h"

#define REG_01_BAT_OVP          0x01u
#define REG_03_USB_OVP          0x03u
#define REG_04_WPC_OVP          0x04u
#define REG_05_BUS_OUT_OVP      0x05u
#define REG_06_BUS_OCP          0x06u
#define REG_07_BUS_UCP          0x07u
#define REG_08_PMID2OUT_OVP     0x08u
#define REG_09_PMID2OUT_UVP     0x09u
#define REG_0A_CONV_STAT        0x0Au
#define REG_0B_CTRL1            0x0Bu
#define REG_0C_CTRL2            0x0Cu
#define REG_0D_CTRL3            0x0Du
#define REG_0E_CTRL4            0x0Eu
#define REG_0F_CTRL5            0x0Fu
#define REG_10_INT_STAT         0x10u
#define REG_13_FLT_FLAG         0x13u
#define REG_15_ADC_CTRL         0x15u
#define REG_16_ADC_FN_DIS       0x16u
#define REG_17_ADC_BASE         0x17u
#define REG_27_TDIE_H           0x27u
#define REG_28_TDIE_L           0x28u
#define REG_42_RESONANCE        0x42u
#define REG_6C_BAT_OVP_ALM      0x6Cu
#define REG_6D_BUS_OCP_ALM      0x6Du
#define REG_6E_DEV_ID           0x6Eu

#define BIT_CHG_EN              0x80u
#define BIT_QB_EN               0x40u
#define BIT_ACDRV_MANUAL        0x20u
#define BIT_WPCGATE_EN          0x10u
#define BIT_OVPGATE_EN          0x08u

/* SC8585 ADC LSBs (verified against stock sc8581_reg.h + sc8581.c L783-812):
 * SC8585 IBUS: (raw & 0x0FFF) * 1875 / 1000 (1.875 mA/LSB)
 * VBUS/VUSB/VWPC: (raw & 0x0FFF) * 625 / 100 (6.25 mV/LSB)
 * VOUT/VBAT: (raw & 0x0FFF) * 125 / 100 (1.25 mV/LSB)
 * TDIE: (raw & 0x01FF) * 5 / 10 (0.5 C/LSB) */
static void sc_sleep_ms(LONG ms) {
    LARGE_INTEGER dt;
    dt.QuadPart = -(LONGLONG)ms * 10000LL;
    (void)KeDelayExecutionThread(KernelMode, FALSE, &dt);
}

static dp_u32 update_bits(DP_I2C_BUS *bus, dp_u8 reg, dp_u8 mask, dp_u8 val) {
    dp_u32 err = DP_I2C_BUSY;
    for (unsigned attempt = 0; attempt < 4u; attempt++) {
        dp_u8 cur = 0u;
        err = DpI2cReadReg8(bus, SC8585_I2C_ADDR, reg, &cur, 1u);
        if (err == DP_I2C_OK) {
            dp_u8 next = (dp_u8)((cur & ~mask) | (val & mask));
            err = DpI2cWriteReg8(bus, SC8585_I2C_ADDR, reg, &next, 1u);
            if (err == DP_I2C_OK) return DP_I2C_OK;
        }
        sc_sleep_ms(15);
    }
    return err;
}

BOOLEAN DpSc8585Detect(DP_I2C_BUS *bus, dp_u8 *dev_id_out) {
    dp_u8 id = 0u;
    if (DpI2cReadReg8(bus, SC8585_I2C_ADDR, REG_6E_DEV_ID, &id, 1u) != DP_I2C_OK) return FALSE;
    if (dev_id_out) *dev_id_out = id;
    return (id == 0x85u || id == 0x81u);
}

BOOLEAN DpSc8585SetOvpGate(DP_I2C_BUS *bus, BOOLEAN enable) {
    for (unsigned retry = 0; retry < 5u; retry++) {
        dp_u8 val = enable ? BIT_OVPGATE_EN : 0u;
        if (update_bits(bus, REG_0B_CTRL1, BIT_OVPGATE_EN, val) == DP_I2C_OK) {
            dp_u8 check = 0u;
            if (DpI2cReadReg8(bus, SC8585_I2C_ADDR, REG_0B_CTRL1, &check, 1u) == DP_I2C_OK &&
                (((check & BIT_OVPGATE_EN) != 0u) == enable)) {
                return TRUE;
            }
        }
    }
    return FALSE;
}

BOOLEAN DpSc8585SetWpcGate(DP_I2C_BUS *bus, BOOLEAN enable) {
    for (unsigned retry = 0; retry < 5u; retry++) {
        dp_u8 val = enable ? (BIT_ACDRV_MANUAL | BIT_WPCGATE_EN) : 0u;
        if (update_bits(bus, REG_0B_CTRL1, BIT_ACDRV_MANUAL | BIT_WPCGATE_EN, val) == DP_I2C_OK) {
            dp_u8 check = 0u;
            if (DpI2cReadReg8(bus, SC8585_I2C_ADDR, REG_0B_CTRL1, &check, 1u) == DP_I2C_OK &&
                (((check & BIT_WPCGATE_EN) != 0u) == enable)) {
                return TRUE;
            }
        }
    }
    return FALSE;
}

BOOLEAN DpSc8585Prepare(DP_I2C_BUS *bus, dp_u32 ratio, dp_u32 bus_ocp_ma) {
    BOOLEAN is_4to1 = (ratio == 4u);
    if (bus_ocp_ma < 2500u) bus_ocp_ma = 2500u;
    if (bus_ocp_ma > 5000u) bus_ocp_ma = 5000u;

    /* 1. Ensure CHG_EN is OFF and OVPGATE stays enabled before changing mode/thresholds */
    if (update_bits(bus, REG_0B_CTRL1, BIT_CHG_EN | BIT_ACDRV_MANUAL | BIT_OVPGATE_EN,
                    BIT_ACDRV_MANUAL | BIT_OVPGATE_EN) != DP_I2C_OK) return FALSE;

    /* 2. Mode = Forward 4:1 (0x00) or Forward 2:1 (0x01), parallel sync disabled */
    if (update_bits(bus, REG_0E_CTRL4, 0x87u, is_4to1 ? 0x00u : 0x01u) != DP_I2C_OK) return FALSE;

    /* 3. BAT_OVP enabled (bit7=0), threshold = 4650 mV -> (4650-4450)/25 = 8 */
    if (update_bits(bus, REG_01_BAT_OVP, 0x9Fu, 8u) != DP_I2C_OK) return FALSE;

    /* 4. USB_OVP: 4:1 = 22000mV ((22000-11000)/1000=11), 2:1 = 14000mV ((14000-11000)/1000=3); DG = 20ms */
    if (update_bits(bus, REG_03_USB_OVP, 0x8Fu, is_4to1 ? 11u : 3u) != DP_I2C_OK) return FALSE;

    /* 5. WPC_OVP = 21000 mV -> (21000-11000)/1000 = 10 */
    if (update_bits(bus, REG_04_WPC_OVP, 0x0Fu, 10u) != DP_I2C_OK) return FALSE;

    /* 6. SC8585 BUS_OVP (bits 5..2) + OUT_OVP = 5000mV (bits 1..0 = 1):
     *    4:1 mode: base 15000, step 800 -> 22200mV = 9
     *    2:1 mode: base 7500,  step 400 -> 11900mV = 11 */
    dp_u8 bus_ovp_code = is_4to1 ? 9u : 11u;
    if (update_bits(bus, REG_05_BUS_OUT_OVP, 0x3Fu, (dp_u8)((bus_ovp_code << 2) | 1u)) != DP_I2C_OK) return FALSE;

    /* 7. SC8585 BUS_OCP enabled (bit7=0): base 2100, step 150 */
    dp_u8 ocp_code = (dp_u8)((bus_ocp_ma - 2100u) / 150u);
    if (ocp_code > 0x1Fu) ocp_code = 0x1Fu;
    if (update_bits(bus, REG_06_BUS_OCP, 0x9Fu, ocp_code) != DP_I2C_OK) return FALSE;

    /* 8. BUS_UCP enabled (bit7=0), fall deglitch = 5ms (1 << 4) */
    if (update_bits(bus, REG_07_BUS_UCP, 0xB0u, 0x10u) != DP_I2C_OK) return FALSE;

    /* 9. PMID2OUT_OVP enabled (bit7=0), 600mV -> (600-200)/100 = 4 */
    if (update_bits(bus, REG_08_PMID2OUT_OVP, 0x87u, 4u) != DP_I2C_OK) return FALSE;

    /* 10. PMID2OUT_UVP enabled (bit7=0), 100mV -> (100-50)/50 = 1 */
    if (update_bits(bus, REG_09_PMID2OUT_UVP, 0x87u, 1u) != DP_I2C_OK) return FALSE;

    /* 11. SS_TIMEOUT = 5120ms (5 << 3) | MANDATORY HW WATCHDOG = 5s (4) */
    if (update_bits(bus, REG_0D_CTRL3, 0x3Fu, (dp_u8)((5u << 3) | 4u)) != DP_I2C_OK) return FALSE;

    /* 12. Switching frequency ~540kHz (SC8585: 180 + 6*60 = 540kHz), no sync shift */
    if (update_bits(bus, REG_0C_CTRL2, 0x7Bu, (dp_u8)((6u << 3) | 3u)) != DP_I2C_OK) return FALSE;

    /* 13. Xiaomi resonance register (sc8581.c L1714) */
    dp_u8 res = 0x82u;
    (void)DpI2cWriteReg8(bus, SC8585_I2C_ADDR, REG_42_RESONANCE, &res, 1u);

    /* 14. Enable continuous ADC scan on VBUS/IBUS/VUSB/VWPC/VOUT/VBAT/TDIE */
    dp_u8 adc15 = 0x80u; /* ADC_EN=1, continuous=0, IBUS_ADC_DIS=0 */
    dp_u8 adc16 = 0x06u; /* disable IBAT/TBAT (unsupported on SC8585), enable VBUS/VUSB/VWPC/VOUT/VBAT/TDIE */
    if (DpI2cWriteReg8(bus, SC8585_I2C_ADDR, REG_15_ADC_CTRL, &adc15, 1u) != DP_I2C_OK) return FALSE;
    if (DpI2cWriteReg8(bus, SC8585_I2C_ADDR, REG_16_ADC_FN_DIS, &adc16, 1u) != DP_I2C_OK) return FALSE;

    /* Clear latched fault flags by reading REG_13 */
    dp_u8 flt = 0u;
    (void)DpI2cReadReg8(bus, SC8585_I2C_ADDR, REG_13_FLT_FLAG, &flt, 1u);

    return TRUE;
}

BOOLEAN DpSc8585Prepare2to1(DP_I2C_BUS *bus, dp_u32 bus_ocp_ma) {
    return DpSc8585Prepare(bus, 2u, bus_ocp_ma);
}

BOOLEAN DpSc8585EnableCharge(DP_I2C_BUS *bus, BOOLEAN enable) {
    if (enable) {
        /* Always pet 5s WDT right before enabling CP switching */
        if (!DpSc8585PetWatchdog(bus)) return FALSE;
        return update_bits(bus, REG_0B_CTRL1, BIT_CHG_EN | BIT_QB_EN, BIT_CHG_EN | BIT_QB_EN) == DP_I2C_OK;
    } else {
        dp_u32 err = update_bits(bus, REG_0B_CTRL1, BIT_CHG_EN | BIT_QB_EN, 0u);
        if (err != DP_I2C_OK) return FALSE;
        dp_u8 ctrl = 0u;
        if (DpI2cReadReg8(bus, SC8585_I2C_ADDR, REG_0B_CTRL1, &ctrl, 1u) != DP_I2C_OK ||
            (ctrl & (BIT_CHG_EN | BIT_QB_EN)) != 0u) return FALSE;
        /* Cleanly disarm HW watchdog and continuous ADC when CP is intentionally turned off
         * and read back as disabled. On any unconfirmed disable, retain the WDT fallback. */
        if (update_bits(bus, REG_0D_CTRL3, 0x07u, 0u) != DP_I2C_OK) return FALSE;
        return update_bits(bus, REG_15_ADC_CTRL, 0x80u, 0u) == DP_I2C_OK;
    }
}

BOOLEAN DpSc8585PetWatchdog(DP_I2C_BUS *bus) {
    /* Re-writing WD_TIMEOUT_SET=4 (5s) in REG_0D resets the SC8585 hardware watchdog counter. */
    return update_bits(bus, REG_0D_CTRL3, 0x07u, 4u) == DP_I2C_OK;
}

static dp_u16 be16_at(const dp_u8 *p) {
    return (dp_u16)(((dp_u16)p[0] << 8) | p[1]);
}

BOOLEAN DpSc8585ReadTelemetry(DP_I2C_BUS *bus, DP_SC8585_TELEM *out) {
    /* Atomic read into local struct + retry on transient I2C5 contention with dada_battery.sys;
     * NEVER zero *out on failure so a single busy collision never fakes CpSwitching=0! */
    dp_u8 ctl[10] = {0};
    dp_u8 adc[18] = {0};
    BOOLEAN ok = FALSE;
    for (unsigned attempt = 0; attempt < 4u; attempt++) {
        if (DpI2cReadReg8(bus, SC8585_I2C_ADDR, REG_0A_CONV_STAT, ctl, sizeof(ctl)) == DP_I2C_OK &&
            DpI2cReadReg8(bus, SC8585_I2C_ADDR, REG_17_ADC_BASE, adc, sizeof(adc)) == DP_I2C_OK) {
            ok = TRUE;
            break;
        }
        sc_sleep_ms(15);
    }
    if (!ok) return FALSE;

    DP_SC8585_TELEM tmp;
    RtlZeroMemory(&tmp, sizeof(tmp));
    tmp.Reg0A = ctl[0];
    tmp.Reg0B = ctl[1];
    tmp.Reg0D = ctl[3];
    tmp.Reg0E = ctl[4];
    tmp.Reg0F = ctl[5];
    tmp.Reg10 = ctl[6];
    tmp.Reg13 = ctl[9];

    tmp.Valid = 1u;
    tmp.Switching = (tmp.Reg0A & 0x02u) ? 1u : 0u;
    tmp.OvpGateStat = (tmp.Reg0F & 0x80u) ? 1u : 0u;
    tmp.WpcGateStat = (tmp.Reg0F & 0x40u) ? 1u : 0u;

    /* ADC channels starting at 0x17 (12-bit big-endian, verified against sc8581_reg.h):
     * 0x17=IBUS (1.875mA), 0x19=VBUS (6.25mV), 0x1B=VUSB (6.25mV),
     * 0x1D=VWPC (6.25mV), 0x1F=VOUT (1.25mV), 0x21=VBAT (1.25mV), 0x27=TDIE (0.5C) */
    dp_u32 r_ibus = be16_at(adc + 0u) & 0x0FFFu;
    dp_u32 r_vbus = be16_at(adc + 2u) & 0x0FFFu;
    dp_u32 r_vusb = be16_at(adc + 4u) & 0x0FFFu;
    dp_u32 r_vwpc = be16_at(adc + 6u) & 0x0FFFu;
    dp_u32 r_vout = be16_at(adc + 8u) & 0x0FFFu;
    dp_u32 r_vbat = be16_at(adc + 10u) & 0x0FFFu;
    dp_u32 r_tdie = be16_at(adc + 16u) & 0x01FFu;

    tmp.IbusMa = (r_ibus * 1875u) / 1000u;
    tmp.VbusMv = (r_vbus * 625u) / 100u;
    tmp.VusbMv = (r_vusb * 625u) / 100u;
    tmp.VwpcMv = (r_vwpc * 625u) / 100u;
    tmp.VoutMv = (r_vout * 125u) / 100u;
    tmp.VbatMv = (r_vbat * 125u) / 100u;
    tmp.TdieC  = (dp_i32)(r_tdie / 2u);
    *out = tmp;
    return TRUE;
}

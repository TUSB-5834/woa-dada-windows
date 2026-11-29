/* SPDX-License-Identifier: GPL-3.0-or-later */
/* NU1652@41 Wireless Charging RX Controller (I2C11, 16-bit BE) for Xiaomi 15 (dada).
 * Follows stock nuvolta_1652.c & sm8750-xiaomi-dada-charging.dtsi params_default FOD. */
#include "nu1652.h"

#define REG_SENT_CMD            0x0000u
#define REG_SENT_DATA1          0x0001u
#define REG_SENT_DATA2          0x0002u
#define REG_SENT_DATA3          0x0003u
#define REG_SENT_DATA4          0x0004u
#define REG_SENT_DATA5          0x0005u
#define REG_REV_DATA4           0x0024u
#define REG_REV_DATA5           0x0025u
#define REG_RX_INT_0            0x0060u
#define REG_RX_INT_2            0x0062u
#define REG_RX_DATA_INFO        0x1200u

#define CMD_BUSY                0x55u
#define CMD_START_READ          0x88u
#define CMD_SET_RX_VOUT         0x31u
#define CMD_FOD_SET             0x98u

/* Stock dada params_default FOD table (12 gain/offset pairs = 24 bytes, from dtsi L114):
 * <0xa1c0818 0x7160714 0x6140514 0x5140514 0x5140514 0x4140414> */
static const dp_u8 kDefaultFod[24] = {
    0x0au, 0x1cu, 0x08u, 0x18u, 0x07u, 0x16u, 0x07u, 0x14u,
    0x06u, 0x14u, 0x05u, 0x14u, 0x05u, 0x14u, 0x05u, 0x14u,
    0x05u, 0x14u, 0x05u, 0x14u, 0x04u, 0x14u, 0x04u, 0x14u
};

static BOOLEAN wait_reg_not_busy(DP_I2C_BUS *bus, dp_u16 reg) {
    for (unsigned i = 0; i < 40u; i++) {
        dp_u8 v = 0u;
        if (DpI2cReadReg16BE(bus, NU1652_I2C_ADDR, reg, &v, 1u) != DP_I2C_OK) return FALSE;
        if (v != CMD_BUSY) return TRUE;
        KeStallExecutionProcessor(500u);
    }
    return FALSE;
}

static BOOLEAN wr1(DP_I2C_BUS *bus, dp_u16 reg, dp_u8 v) {
    return DpI2cWriteReg16BE(bus, NU1652_I2C_ADDR, reg, &v, 1u) == DP_I2C_OK;
}

BOOLEAN DpNu1652ReadTelemetry(DP_I2C_BUS *bus, BOOLEAN power_good, DP_NU1652_TELEM *out) {
    RtlZeroMemory(out, sizeof(*out));
    out->PowerGood = power_good ? 1u : 0u;
    if (!power_good) return TRUE;

    if (!wait_reg_not_busy(bus, REG_REV_DATA5)) return FALSE;
    if (!wr1(bus, REG_RX_INT_2, CMD_START_READ)) return FALSE;
    if (!wait_reg_not_busy(bus, REG_REV_DATA4)) return FALSE;

    dp_u8 buf[30];
    RtlZeroMemory(buf, sizeof(buf));
    for (dp_u16 i = 0; i < 30u; i++) {
        if (DpI2cReadReg16BE(bus, NU1652_I2C_ADDR, (dp_u16)(REG_RX_DATA_INFO + i), &buf[i], 1u) != DP_I2C_OK) {
            return FALSE;
        }
    }

    out->CommOk      = 1u;
    out->PowerMode   = buf[3];
    out->TxMaxPowerW = buf[5];
    out->AdapterType = buf[7];
    out->RxTempC     = (dp_u32)buf[14] | ((dp_u32)buf[15] << 8);
    out->IoutMa      = (dp_u32)buf[16] | ((dp_u32)buf[17] << 8);
    out->VrectMv     = (dp_u32)buf[18] | ((dp_u32)buf[19] << 8);
    out->VoutMv      = (dp_u32)buf[20] | ((dp_u32)buf[21] << 8);
    return TRUE;
}

BOOLEAN DpNu1652ApplyDefaultFod(DP_I2C_BUS *bus) {
    if (!wait_reg_not_busy(bus, REG_REV_DATA5)) return FALSE;
    /* Send 12 pairs (24 bytes) in chunks of up to 10 bytes per nuvolta_1652_set_fod() */
    dp_u8 offset_pairs = 0u;
    while (offset_pairs < 12u) {
        dp_u8 chunk_pairs = (12u - offset_pairs > 5u) ? 5u : (dp_u8)(12u - offset_pairs);
        dp_u8 chunk_bytes = (dp_u8)(chunk_pairs * 2u);
        if (!wr1(bus, REG_SENT_CMD, CMD_FOD_SET)) return FALSE;
        if (!wr1(bus, REG_SENT_DATA1, (dp_u8)(chunk_bytes + 3u))) return FALSE;
        if (!wr1(bus, REG_SENT_DATA2, 0u)) return FALSE; /* params type = 0 (default) */
        if (!wr1(bus, REG_SENT_DATA3, (dp_u8)(offset_pairs * 2u))) return FALSE;
        if (!wr1(bus, REG_SENT_DATA4, chunk_bytes)) return FALSE;
        for (dp_u8 i = 0; i < chunk_bytes; i++) {
            if (!wr1(bus, (dp_u16)(REG_SENT_DATA5 + i), kDefaultFod[offset_pairs * 2u + i])) return FALSE;
        }
        if (!wr1(bus, REG_RX_INT_0, (dp_u8)(chunk_bytes + 5u))) return FALSE;

        LARGE_INTEGER d;
        d.QuadPart = -20LL * 10000LL;
        KeDelayExecutionThread(KernelMode, FALSE, &d);
        offset_pairs = (dp_u8)(offset_pairs + chunk_pairs);
    }
    return TRUE;
}

BOOLEAN DpNu1652SetRxVoutMv(DP_I2C_BUS *bus, dp_u32 vout_mv) {
    if (vout_mv < 4500u) vout_mv = 4500u;
    if (vout_mv > 12000u) vout_mv = 12000u; /* safe cap for Qi buck wireless */
    if (!wait_reg_not_busy(bus, REG_REV_DATA5)) return FALSE;
    if (!wr1(bus, REG_SENT_CMD, CMD_SET_RX_VOUT)) return FALSE;
    if (!wr1(bus, REG_SENT_DATA1, 2u)) return FALSE;
    if (!wr1(bus, REG_SENT_DATA2, (dp_u8)(vout_mv & 0xFFu))) return FALSE;
    if (!wr1(bus, REG_SENT_DATA3, (dp_u8)(vout_mv >> 8))) return FALSE;
    if (!wr1(bus, REG_RX_INT_0, 4u)) return FALSE;
    return TRUE;
}

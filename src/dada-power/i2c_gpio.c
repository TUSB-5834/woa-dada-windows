/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Open-drain TLMM GPIO bit-banged I2C master adapted from dada-battery/gauge.c.
 * Always checks GENI SE status (0x40) before taking bus and restores original
 * TLMM pin CTL/IO on every exit path. */
#include "i2c_gpio.h"

#define TLMM_OE   (1u << 9)
#define TLMM_FUNC (15u << 2)
#define TLMM_OUT  2u

typedef struct {
    DP_I2C_BUS *bus;
    dp_u32 orig_ctl[2];
    dp_u32 orig_io[2];
    dp_u32 ctl[2];
    dp_u32 err;
} I2C_XACT;

static __forceinline dp_u32 pin_rd(I2C_XACT *x, unsigned pin, dp_u32 off) {
    PUCHAR base = pin ? x->bus->SclBase : x->bus->SdaBase;
    return READ_REGISTER_ULONG((volatile ULONG *)(base + off));
}

static __forceinline void pin_wr(I2C_XACT *x, unsigned pin, dp_u32 off, dp_u32 val) {
    PUCHAR base = pin ? x->bus->SclBase : x->bus->SdaBase;
    WRITE_REGISTER_ULONG((volatile ULONG *)(base + off), val);
    KeMemoryBarrier();
}

static void wait_bit(void) { KeStallExecutionProcessor(8u); }
static void release_pin(I2C_XACT *x, unsigned pin) { pin_wr(x, pin, 0u, x->ctl[pin]); }
static void low_pin(I2C_XACT *x, unsigned pin) {
    pin_wr(x, pin, 4u, pin_rd(x, pin, 4u) & ~TLMM_OUT);
    pin_wr(x, pin, 0u, x->ctl[pin] | TLMM_OE);
}
static unsigned read_pin(I2C_XACT *x, unsigned pin) { return pin_rd(x, pin, 4u) & 1u; }

static int clock_high(I2C_XACT *x) {
    release_pin(x, 1);
    for (unsigned i = 0; i < 150u; i++) {
        if (read_pin(x, 1)) return 1;
        KeStallExecutionProcessor(10u);
    }
    x->err = DP_I2C_CLK_TIMEOUT;
    return 0;
}

static int i2c_start(I2C_XACT *x) {
    release_pin(x, 0);
    if (!clock_high(x)) return 0;
    wait_bit(); low_pin(x, 0); wait_bit(); low_pin(x, 1); wait_bit();
    return 1;
}

static void i2c_stop(I2C_XACT *x) {
    low_pin(x, 1); low_pin(x, 0); wait_bit();
    if (clock_high(x)) { wait_bit(); release_pin(x, 0); wait_bit(); }
}

static int i2c_send(I2C_XACT *x, dp_u8 byte) {
    for (unsigned i = 0; i < 8u; i++) {
        if (byte & (0x80u >> i)) release_pin(x, 0); else low_pin(x, 0);
        wait_bit();
        if (!clock_high(x)) return 0;
        wait_bit(); low_pin(x, 1);
    }
    release_pin(x, 0); wait_bit();
    if (!clock_high(x)) return 0;
    wait_bit();
    unsigned nack = read_pin(x, 0);
    low_pin(x, 1);
    if (nack) { x->err = DP_I2C_NACK; return 0; }
    return 1;
}

static int i2c_recv(I2C_XACT *x, int ack, dp_u8 *byte) {
    dp_u8 val = 0;
    release_pin(x, 0);
    for (unsigned i = 0; i < 8u; i++) {
        wait_bit();
        if (!clock_high(x)) return 0;
        wait_bit();
        val = (dp_u8)((val << 1) | read_pin(x, 0));
        low_pin(x, 1);
    }
    if (ack) low_pin(x, 0); else release_pin(x, 0);
    wait_bit();
    if (!clock_high(x)) return 0;
    wait_bit(); low_pin(x, 1); release_pin(x, 0);
    *byte = val;
    return 1;
}

static dp_u32 bus_acquire(I2C_XACT *x, DP_I2C_BUS *bus) {
    RtlZeroMemory(x, sizeof(*x));
    x->bus = bus;
    if (!bus || !bus->SdaBase || !bus->SclBase) return DP_I2C_UNMAPPED;
    if (bus->SeBase) {
        dp_u32 st = READ_REGISTER_ULONG((volatile ULONG *)(bus->SeBase + 0x40u));
        bus->LastSeStatus = st;
        if (st == 0xffffffffu || (st & ((1u << 12) | 1u))) return DP_I2C_BUSY;
    }
    for (unsigned p = 0; p < 2u; p++) {
        x->orig_ctl[p] = pin_rd(x, p, 0u);
        x->orig_io[p] = pin_rd(x, p, 4u);
        if (x->orig_ctl[p] == 0xffffffffu) return DP_I2C_BUSY;
        /* If pins normally use QUP HW func (!=0) and are currently in GPIO mode (0),
         * another driver (e.g. dada_battery.sys on I2C5) is mid-bit-bang: yield cleanly! */
        if (bus->HasHwFunc && (x->orig_ctl[p] & TLMM_FUNC) == 0u) return DP_I2C_BUSY;
        x->ctl[p] = (x->orig_ctl[p] & ~(TLMM_OE | TLMM_FUNC | 3u)) | 3u;
    }
    if ((x->orig_ctl[0] & TLMM_FUNC) != 0u && (x->orig_ctl[1] & TLMM_FUNC) != 0u) {
        bus->HasHwFunc = 1u;
    }
    release_pin(x, 0); release_pin(x, 1);
    KeStallExecutionProcessor(80u);
    if (!read_pin(x, 0) || !read_pin(x, 1)) {
        x->err = DP_I2C_LINES_LOW;
    }
    return x->err;
}

static dp_u32 bus_release(I2C_XACT *x) {
    for (unsigned p = 0; p < 2u; p++) {
        pin_wr(x, p, 4u, (pin_rd(x, p, 4u) & ~TLMM_OUT) | (x->orig_io[p] & TLMM_OUT));
        pin_wr(x, p, 0u, x->orig_ctl[p]);
        if (pin_rd(x, p, 0u) != x->orig_ctl[p] ||
            (pin_rd(x, p, 4u) & TLMM_OUT) != (x->orig_io[p] & TLMM_OUT)) {
            if (!x->err) x->err = DP_I2C_RESTORE_FAILED;
        }
    }
    return x->err;
}

dp_u32 DpI2cReadReg8(DP_I2C_BUS *bus, dp_u8 addr7, dp_u8 reg, dp_u8 *out, dp_u32 len) {
    if (!out || len == 0) return DP_I2C_OK;
    I2C_XACT x;
    dp_u32 st = bus_acquire(&x, bus);
    if (st == DP_I2C_OK) {
        int ok = i2c_start(&x) && i2c_send(&x, (dp_u8)(addr7 << 1)) && i2c_send(&x, reg) &&
                 i2c_start(&x) && i2c_send(&x, (dp_u8)((addr7 << 1) | 1u));
        for (dp_u32 i = 0; ok && i < len; i++) {
            ok = i2c_recv(&x, (i + 1u < len) ? 1 : 0, &out[i]);
        }
        i2c_stop(&x);
    } else if (st == DP_I2C_BUSY || st == DP_I2C_UNMAPPED) {
        return st;
    }
    return bus_release(&x);
}

dp_u32 DpI2cWriteReg8(DP_I2C_BUS *bus, dp_u8 addr7, dp_u8 reg, const dp_u8 *data, dp_u32 len) {
    I2C_XACT x;
    dp_u32 st = bus_acquire(&x, bus);
    if (st == DP_I2C_OK) {
        int ok = i2c_start(&x) && i2c_send(&x, (dp_u8)(addr7 << 1)) && i2c_send(&x, reg);
        for (dp_u32 i = 0; ok && i < len; i++) {
            ok = i2c_send(&x, data[i]);
        }
        i2c_stop(&x);
    } else if (st == DP_I2C_BUSY || st == DP_I2C_UNMAPPED) {
        return st;
    }
    return bus_release(&x);
}

dp_u32 DpI2cReadReg16BE(DP_I2C_BUS *bus, dp_u8 addr7, dp_u16 reg, dp_u8 *out, dp_u32 len) {
    if (!out || len == 0) return DP_I2C_OK;
    I2C_XACT x;
    dp_u32 st = bus_acquire(&x, bus);
    if (st == DP_I2C_OK) {
        int ok = i2c_start(&x) && i2c_send(&x, (dp_u8)(addr7 << 1)) &&
                 i2c_send(&x, (dp_u8)(reg >> 8)) && i2c_send(&x, (dp_u8)(reg & 0xffu)) &&
                 i2c_start(&x) && i2c_send(&x, (dp_u8)((addr7 << 1) | 1u));
        for (dp_u32 i = 0; ok && i < len; i++) {
            ok = i2c_recv(&x, (i + 1u < len) ? 1 : 0, &out[i]);
        }
        i2c_stop(&x);
    } else if (st == DP_I2C_BUSY || st == DP_I2C_UNMAPPED) {
        return st;
    }
    return bus_release(&x);
}

dp_u32 DpI2cWriteReg16BE(DP_I2C_BUS *bus, dp_u8 addr7, dp_u16 reg, const dp_u8 *data, dp_u32 len) {
    I2C_XACT x;
    dp_u32 st = bus_acquire(&x, bus);
    if (st == DP_I2C_OK) {
        int ok = i2c_start(&x) && i2c_send(&x, (dp_u8)(addr7 << 1)) &&
                 i2c_send(&x, (dp_u8)(reg >> 8)) && i2c_send(&x, (dp_u8)(reg & 0xffu));
        for (dp_u32 i = 0; ok && i < len; i++) {
            ok = i2c_send(&x, data[i]);
        }
        i2c_stop(&x);
    } else if (st == DP_I2C_BUSY || st == DP_I2C_UNMAPPED) {
        return st;
    }
    return bus_release(&x);
}

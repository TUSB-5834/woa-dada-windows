/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Xiaomi 15 (dada) ST54L NFC hardware transport over exact Apps-owned TLMM pages:
 *   - 0x0F120000 (0x4000): GPIO_32 (SDA), GPIO_33 (SCL), GPIO_34 (RESET), GPIO_35 (CLKREQ)
 *   - 0x0F14B000 (0x1000): GPIO_75 (IRQ)
 *
 * Avoids XPU/Stage-2 protected QUPv3 Wrapper 1 RCG (0x00118014) and PDC (0x0B220000):
 *   - 100 kHz open-drain I2C on GPIO_32/33 (matching verified dada_battery pattern)
 *   - CLKREQ forwarding via TLMM GPIO_35 INTR_CFG WAKEUP_ENABLE (BIT(7)), matching
 *     pinctrl-msm.c msm_gpio_irq_reqres() and st54l_i2c.c st54l_clkreq_irq().
 */
#include "km_nfc.h"

#define TLMM_GPIO32_35_PHYS  0x0f120000ULL
#define TLMM_GPIO32_35_BYTES 0x00004000u
#define TLMM_GPIO75_PHYS     0x0f14b000ULL
#define TLMM_GPIO75_BYTES    0x00001000u

/* Pin indices inside DN_KM_CONTEXT saved arrays: 0=32, 1=33, 2=34, 3=35, 4=75 */
#define IDX_SDA     0u
#define IDX_SCL     1u
#define IDX_RESET   2u
#define IDX_CLKREQ  3u
#define IDX_IRQ     4u

#define TLMM_PULL_NONE   0u
#define TLMM_PULL_DOWN   1u
#define TLMM_PULL_UP     3u
#define TLMM_FUNC_GPIO   (0u << 2)
#define TLMM_OE_BIT      (1u << 9)
#define TLMM_EGPIO_PRES  (1u << 11)
#define TLMM_EGPIO_APPS  (1u << 12)
#define TLMM_OUT_BIT     (1u << 1)

#define TLMM_INTR_ENABLE      (1u << 0)
#define TLMM_INTR_POL_HIGH    (1u << 1)
#define TLMM_INTR_DET_BOTH    (3u << 2)
#define TLMM_INTR_RAW_STATUS  (1u << 4)
#define TLMM_INTR_WAKE_PRES   (1u << 6)
#define TLMM_INTR_WAKE_EN     (1u << 7)

static PUCHAR PinBase(DN_KM_CONTEXT *c, ULONG idx) {
    if (idx < 4u)
        return c->pins32_35 ? (c->pins32_35 + idx * 0x1000u) : NULL;
    if (idx == IDX_IRQ)
        return c->pin75;
    return NULL;
}

static ULONG PinRead(DN_KM_CONTEXT *c, ULONG idx, ULONG off) {
    PUCHAR p = PinBase(c, idx);
    if (!p)
        return 0xffffffffu;
    return READ_REGISTER_ULONG((volatile ULONG *)(p + off));
}

static VOID PinWrite(DN_KM_CONTEXT *c, ULONG idx, ULONG off, ULONG val) {
    PUCHAR p = PinBase(c, idx);
    if (!p)
        return;
    WRITE_REGISTER_ULONG((volatile ULONG *)(p + off), val);
    KeMemoryBarrier();
}

static PUCHAR MapIo(ULONGLONG phys, SIZE_T bytes) {
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)phys;
    return (PUCHAR)MmMapIoSpaceEx(pa, bytes, PAGE_READWRITE | PAGE_NOCACHE);
}

static ULONG ClaimAppsEgpio(ULONG orig_ctl, ULONG new_low10) {
    ULONG keep = orig_ctl & ~0x3ffu;
    if (orig_ctl & TLMM_EGPIO_PRES)
        keep |= TLMM_EGPIO_APPS;
    return keep | (new_low10 & 0x3ffu);
}

static void SleepMs(unsigned ms) {
    if (ms == 0u)
        return;
    if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
        LARGE_INTEGER li;
        li.QuadPart = -(LONGLONG)ms * 10000LL;
        KeDelayExecutionThread(KernelMode, FALSE, &li);
    } else {
        KeStallExecutionProcessor(ms * 1000u);
    }
}

/* Open-drain 100 kHz I2C bus on GPIO_32 (SDA) and GPIO_33 (SCL) */
static void BbSdaRelease(DN_KM_CONTEXT *c) {
    ULONG ctl = ClaimAppsEgpio(c->saved_ctl[IDX_SDA], TLMM_FUNC_GPIO | TLMM_PULL_UP);
    PinWrite(c, IDX_SDA, 0u, ctl);
}

static void BbSdaLow(DN_KM_CONTEXT *c) {
    PinWrite(c, IDX_SDA, 4u, PinRead(c, IDX_SDA, 4u) & ~TLMM_OUT_BIT);
    ULONG ctl = ClaimAppsEgpio(c->saved_ctl[IDX_SDA], TLMM_FUNC_GPIO | TLMM_PULL_UP | TLMM_OE_BIT);
    PinWrite(c, IDX_SDA, 0u, ctl);
}

static void BbSclLow(DN_KM_CONTEXT *c) {
    PinWrite(c, IDX_SCL, 4u, PinRead(c, IDX_SCL, 4u) & ~TLMM_OUT_BIT);
    ULONG ctl = ClaimAppsEgpio(c->saved_ctl[IDX_SCL], TLMM_FUNC_GPIO | TLMM_PULL_UP | TLMM_OE_BIT);
    PinWrite(c, IDX_SCL, 0u, ctl);
}

static int BbSclHighWait(DN_KM_CONTEXT *c) {
    ULONG ctl = ClaimAppsEgpio(c->saved_ctl[IDX_SCL], TLMM_FUNC_GPIO | TLMM_PULL_UP);
    PinWrite(c, IDX_SCL, 0u, ctl);
    for (ULONG i = 0; i < 1000u; i++) {
        if (PinRead(c, IDX_SCL, 4u) & 1u)
            return 1;
        KeStallExecutionProcessor(5u);
    }
    return 0;
}

static ULONG BbSdaRead(DN_KM_CONTEXT *c) {
    return PinRead(c, IDX_SDA, 4u) & 1u;
}

static int BbStart(DN_KM_CONTEXT *c) {
    BbSdaRelease(c);
    if (!BbSclHighWait(c))
        return 0;
    KeStallExecutionProcessor(5u);
    BbSdaLow(c);
    KeStallExecutionProcessor(5u);
    BbSclLow(c);
    KeStallExecutionProcessor(5u);
    return 1;
}

static void BbStop(DN_KM_CONTEXT *c) {
    BbSclLow(c);
    BbSdaLow(c);
    KeStallExecutionProcessor(5u);
    (void)BbSclHighWait(c);
    KeStallExecutionProcessor(5u);
    BbSdaRelease(c);
    KeStallExecutionProcessor(5u);
}

static int BbTxByte(DN_KM_CONTEXT *c, uint8_t b, int *nack_out) {
    *nack_out = 0;
    for (unsigned i = 0; i < 8u; i++) {
        if (b & (0x80u >> i))
            BbSdaRelease(c);
        else
            BbSdaLow(c);
        KeStallExecutionProcessor(5u);
        if (!BbSclHighWait(c))
            return 0;
        KeStallExecutionProcessor(5u);
        BbSclLow(c);
    }
    BbSdaRelease(c);
    KeStallExecutionProcessor(5u);
    if (!BbSclHighWait(c))
        return 0;
    KeStallExecutionProcessor(5u);
    *nack_out = (int)BbSdaRead(c);
    BbSclLow(c);
    return 1;
}

static int BbRxByte(DN_KM_CONTEXT *c, int ack, uint8_t *out) {
    uint8_t v = 0u;
    BbSdaRelease(c);
    for (unsigned i = 0; i < 8u; i++) {
        KeStallExecutionProcessor(5u);
        if (!BbSclHighWait(c))
            return 0;
        KeStallExecutionProcessor(5u);
        v = (uint8_t)((v << 1) | BbSdaRead(c));
        BbSclLow(c);
    }
    if (ack)
        BbSdaLow(c);
    else
        BbSdaRelease(c);
    KeStallExecutionProcessor(5u);
    if (!BbSclHighWait(c))
        return 0;
    KeStallExecutionProcessor(5u);
    BbSclLow(c);
    BbSdaRelease(c);
    *out = v;
    return 1;
}

static int BbI2cTransfer(DN_KM_CONTEXT *c, uint8_t *buf, size_t len, BOOLEAN read) {
    int nack = 0;
    int rc = DN_OK;

    KeEnterCriticalRegion();
    if (!BbStart(c)) {
        BbStop(c);
        rc = DN_ERR_IO;
        goto out;
    }
    if (!BbTxByte(c, (uint8_t)((DN_I2C_ADDR << 1) | (read ? 1u : 0u)), &nack)) {
        BbStop(c);
        rc = DN_ERR_IO;
        goto out;
    }
    if (nack) {
        BbStop(c);
        rc = DN_ERR_NACK;
        goto out;
    }
    for (size_t i = 0; i < len; i++) {
        if (read) {
            if (!BbRxByte(c, (i + 1u) < len, &buf[i])) {
                BbStop(c);
                rc = DN_ERR_IO;
                goto out;
            }
        } else {
            if (!BbTxByte(c, buf[i], &nack) || nack) {
                BbStop(c);
                rc = DN_ERR_IO;
                goto out;
            }
        }
    }
    BbStop(c);

out:
    c->last_bus_lines = ((PinRead(c, IDX_SDA, 4u) & 1u) << 1) | (PinRead(c, IDX_SCL, 4u) & 1u);
    KeLeaveCriticalRegion();
    return rc;
}

static int IoI2cWrite(void *cookie, const uint8_t *data, size_t len) {
    DN_KM_CONTEXT *c = (DN_KM_CONTEXT *)cookie;
    if (!c->powered_on)
        return DN_ERR_STATE;
    return BbI2cTransfer(c, (uint8_t *)data, len, FALSE);
}

static int IoI2cRead(void *cookie, uint8_t *data, size_t len) {
    DN_KM_CONTEXT *c = (DN_KM_CONTEXT *)cookie;
    if (!c->powered_on)
        return DN_ERR_STATE;
    return BbI2cTransfer(c, data, len, TRUE);
}

static void IoSetReset(void *cookie, int high) {
    DN_KM_CONTEXT *c = (DN_KM_CONTEXT *)cookie;
    ULONG io = PinRead(c, IDX_RESET, 4u);
    if (io != 0xffffffffu)
        PinWrite(c, IDX_RESET, 4u, high ? (io | TLMM_OUT_BIT) : (io & ~TLMM_OUT_BIT));
}

static int IoGetIrq(void *cookie) {
    DN_KM_CONTEXT *c = (DN_KM_CONTEXT *)cookie;
    ULONG io = PinRead(c, IDX_IRQ, 4u);
    if (io == 0xffffffffu)
        return -1;
    return (io & 1u) ? 1 : 0;
}

static void IoSleepMs(void *cookie, unsigned ms) {
    UNREFERENCED_PARAMETER(cookie);
    SleepMs(ms);
}

static uint64_t IoNowMs(void *cookie) {
    UNREFERENCED_PARAMETER(cookie);
    return KeQueryInterruptTime() / 10000ULL;
}

void DnBindIo(DN_KM_CONTEXT *c, DN_IO *io) {
    io->cookie = c;
    io->i2c_write = IoI2cWrite;
    io->i2c_read = IoI2cRead;
    io->set_reset = IoSetReset;
    io->get_irq = IoGetIrq;
    io->sleep_ms = IoSleepMs;
    io->now_ms = IoNowMs;
}

NTSTATUS DnHardwareMap(DN_KM_CONTEXT *c) {
    c->pins32_35 = MapIo(TLMM_GPIO32_35_PHYS, TLMM_GPIO32_35_BYTES);
    c->pin75     = MapIo(TLMM_GPIO75_PHYS, TLMM_GPIO75_BYTES);
    if (!c->pins32_35 || !c->pin75) {
        DnHardwareUnmap(c);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    c->hw_mapped = TRUE;
    return STATUS_SUCCESS;
}

VOID DnHardwareUnmap(DN_KM_CONTEXT *c) {
    DnHardwarePowerOff(c);
    if (c->pin75)     { MmUnmapIoSpace(c->pin75, TLMM_GPIO75_BYTES);         c->pin75 = NULL; }
    if (c->pins32_35) { MmUnmapIoSpace(c->pins32_35, TLMM_GPIO32_35_BYTES); c->pins32_35 = NULL; }
    c->hw_mapped = FALSE;
}

NTSTATUS DnHardwarePowerOn(DN_KM_CONTEXT *c) {
    if (!c->hw_mapped || !c->pins32_35 || !c->pin75)
        return STATUS_DEVICE_NOT_READY;

    if (!c->pins_saved) {
        for (ULONG i = 0; i < 5u; i++) {
            c->saved_ctl[i] = PinRead(c, i, 0u);
            c->saved_io[i]  = PinRead(c, i, 4u);
            if (c->saved_ctl[i] == 0xffffffffu)
                return STATUS_IO_DEVICE_ERROR;
        }
        c->saved_intr_cfg35 = PinRead(c, IDX_CLKREQ, 8u);
        c->pins_saved = TRUE;
    }

    /* 1. GPIO34 RESET output high (2 mA, no-pull, Apps eGPIO claim) */
    PinWrite(c, IDX_RESET, 4u, (c->saved_io[IDX_RESET] & ~TLMM_OUT_BIT) | TLMM_OUT_BIT);
    PinWrite(c, IDX_RESET, 0u,
             ClaimAppsEgpio(c->saved_ctl[IDX_RESET], TLMM_FUNC_GPIO | TLMM_PULL_NONE | TLMM_OE_BIT));

    /*
     * 2. GPIO35 CLKREQ input + TLMM WAKEUP_ENABLE (BIT(7)) forwarding to MPM/PDC XO.
     * Keep TLMM_INTR_ENABLE (BIT(0)) = 0 so GIC receives no unassigned summary IRQ.
     */
    PinWrite(c, IDX_CLKREQ, 0u,
             ClaimAppsEgpio(c->saved_ctl[IDX_CLKREQ], TLMM_FUNC_GPIO | TLMM_PULL_NONE));
    ULONG intr35 = (c->saved_intr_cfg35 & ~TLMM_INTR_ENABLE) |
                   TLMM_INTR_RAW_STATUS | TLMM_INTR_DET_BOTH | TLMM_INTR_POL_HIGH;
    if (intr35 & TLMM_INTR_WAKE_PRES)
        intr35 |= TLMM_INTR_WAKE_EN;
    PinWrite(c, IDX_CLKREQ, 8u, intr35);
    PinWrite(c, IDX_CLKREQ, 0x0cu, 0u);
    c->clkreq_wakeup_en = (PinRead(c, IDX_CLKREQ, 8u) & TLMM_INTR_WAKE_EN) ? 1u : 0u;

    /* 3. GPIO75 IRQ input, pull-down, 2 mA */
    PinWrite(c, IDX_IRQ, 0u,
             ClaimAppsEgpio(c->saved_ctl[IDX_IRQ], TLMM_FUNC_GPIO | TLMM_PULL_DOWN));

    /* 4. Release open-drain GPIO32 (SDA) & GPIO33 (SCL) high with pull-ups */
    BbSdaRelease(c);
    if (!BbSclHighWait(c))
        return STATUS_IO_TIMEOUT;
    KeStallExecutionProcessor(50u);
    c->last_bus_lines = ((PinRead(c, IDX_SDA, 4u) & 1u) << 1) | (PinRead(c, IDX_SCL, 4u) & 1u);
    if (c->last_bus_lines != 3u)
        return STATUS_IO_DEVICE_ERROR;

    c->transport_mode = 2u;
    c->powered_on = TRUE;
    return STATUS_SUCCESS;
}

VOID DnHardwarePowerOff(DN_KM_CONTEXT *c) {
    if (c->pins_saved && c->pins32_35 && c->pin75) {
        /* Restore SDA/SCL/CLKREQ/IRQ; keep GPIO34 RESET high because ST54L shares package with eSE */
        PinWrite(c, IDX_SDA, 4u, (PinRead(c, IDX_SDA, 4u) & ~TLMM_OUT_BIT) | (c->saved_io[IDX_SDA] & TLMM_OUT_BIT));
        PinWrite(c, IDX_SDA, 0u, c->saved_ctl[IDX_SDA]);
        PinWrite(c, IDX_SCL, 4u, (PinRead(c, IDX_SCL, 4u) & ~TLMM_OUT_BIT) | (c->saved_io[IDX_SCL] & TLMM_OUT_BIT));
        PinWrite(c, IDX_SCL, 0u, c->saved_ctl[IDX_SCL]);
        PinWrite(c, IDX_IRQ, 0u, c->saved_ctl[IDX_IRQ]);
        PinWrite(c, IDX_CLKREQ, 8u, c->saved_intr_cfg35);
        PinWrite(c, IDX_CLKREQ, 0u, c->saved_ctl[IDX_CLKREQ]);
        c->clkreq_wakeup_en = 0u;
        c->pins_saved = FALSE;
    }
    c->powered_on = FALSE;
    c->transport_mode = 0u;
}

void DnReadLiveGpios(DN_KM_CONTEXT *c, DADA_NFC_SNAPSHOT *snap) {
    snap->hw_mapped = c->hw_mapped ? 1u : 0u;
    snap->transport_mode = c->transport_mode;
    snap->geni_proto = 0u;
    snap->geni_fifo_depth = 0u;
    snap->pdc_version = 0u;
    snap->clkreq_wakeup_en = c->clkreq_wakeup_en;
    snap->last_i2c_irq = c->last_bus_lines;
    snap->gcc_vote_saved = 0u;
    snap->pending_read_count = (uint32_t)InterlockedCompareExchange(&c->pending_read_count, 0, 0);
    if (c->hw_mapped && c->pins32_35 && c->pin75) {
        ULONG sda_in = PinRead(c, IDX_SDA, 4u) & 1u;
        ULONG scl_in = PinRead(c, IDX_SCL, 4u) & 1u;
        snap->last_i2c_irq = (sda_in << 1) | scl_in;
        snap->gpio_reset_val = (PinRead(c, IDX_RESET, 4u) & TLMM_OUT_BIT) ? 1u : (PinRead(c, IDX_RESET, 4u) & 1u);
        snap->gpio_clkreq_val = PinRead(c, IDX_CLKREQ, 4u) & 1u;
        snap->gpio_irq_val = PinRead(c, IDX_IRQ, 4u) & 1u;
        snap->tlmm_gpio35_intr_cfg = PinRead(c, IDX_CLKREQ, 8u);
        snap->pdc_pin68_cfg = PinRead(c, IDX_SDA, 0u); /* Report live GPIO32 CTL for diagnostics */
    }
}

VOID DnRecordProbe(DN_KM_CONTEXT *c, NTSTATUS status) {
    DADA_NFC_SNAPSHOT snap;
    dn_fill_snapshot(&c->core, &snap);
    snap.hw_mapped = c->hw_mapped ? 1u : 0u;
    snap.transport_mode = c->transport_mode;
    snap.clkreq_wakeup_en = c->clkreq_wakeup_en;
    snap.status = (uint32_t)status;

    WDFKEY key;
    if (NT_SUCCESS(WdfDriverOpenParametersRegistryKey(WdfGetDriver(), KEY_SET_VALUE,
                                                      WDF_NO_OBJECT_ATTRIBUTES, &key))) {
        DECLARE_CONST_UNICODE_STRING(status_name, L"InitStatus");
        DECLARE_CONST_UNICODE_STRING(probe_name, L"HardwareProbe");
        WdfRegistryAssignULong(key, &status_name, (ULONG)status);
        WdfRegistryAssignValue(key, &probe_name, REG_BINARY, sizeof(snap), &snap);
        WdfRegistryClose(key);
    }
}

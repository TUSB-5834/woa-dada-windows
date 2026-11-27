/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "km_nfc.h"
#include "../platform/lock.h"

#define QUP1_SE0_PHYS   0x00a80000ULL
#define QUP1_SE0_BYTES  0x00004000u
#define GCC_PHYS        0x00100000ULL
#define GCC_BYTES       0x00060000u
#define TLMM_PHYS       0x0f100000ULL
#define TLMM_BYTES      0x00060000u
#define PDC_PHYS        0x0b220000ULL
#define PDC_BYTES       0x00010000u

/* GCC QUPv3 Wrapper 1 / SE0 registers (from gcc-sm8750.c) */
#define GCC_QUP1_S0_CMD_RCGR      0x18014u
#define GCC_QUP1_S0_CFG_RCGR      0x18018u
#define GCC_QUP1_S0_CBCR          0x18004u
#define GCC_QUP1_M_AHB_CBCR       0x23140u
#define GCC_QUP1_S_AHB_CBCR       0x23144u
#define GCC_QUP1_CORE_CBCR        0x23148u
#define GCC_QUP1_CORE_2X_CBCR     0x2315cu
#define GCC_APCS_BR_ENA_VOTE_1    0x52008u
#define GCC_QUP1_SE0_VOTE_MASK    (0x1fu << 18) /* bits 18..22: CORE_2X, CORE, M_AHB, S_AHB, S0 */
#define GCC_CLK_OFF               (1u << 31)
#define GCC_HWCG                  (1u << 1)

/* TLMM GPIO numbers & bit layout (from pinctrl-sm8750.c) */
#define GPIO_NFC_SDA     32u
#define GPIO_NFC_SCL     33u
#define GPIO_NFC_RESET   34u
#define GPIO_NFC_CLKREQ  35u
#define GPIO_NFC_IRQ     75u

#define TLMM_PULL_NONE   0u
#define TLMM_PULL_DOWN   1u
#define TLMM_PULL_UP     3u
#define TLMM_FUNC_GPIO   (0u << 2)
#define TLMM_FUNC_SE0    (1u << 2)
#define TLMM_OE_BIT      (1u << 9)
#define TLMM_EGPIO_PRES  (1u << 11)
#define TLMM_EGPIO_APPS  (1u << 12)

#define TLMM_INTR_POL_HIGH    (1u << 1)
#define TLMM_INTR_DET_BOTH    (3u << 2)
#define TLMM_INTR_RAW_STATUS  (1u << 4)
#define TLMM_INTR_WAKE_PRES   (1u << 6)
#define TLMM_INTR_WAKE_EN     (1u << 7)

/* PDC registers for GPIO_35 -> wakeirq 68 (from pinctrl-sm8750.c & qcom-pdc.c) */
#define PDC_CLKREQ_PIN        68u
#define PDC_IRQ_EN_BANK2_OFF  (0x0010u + (PDC_CLKREQ_PIN / 32u) * 4u)
#define PDC_IRQ_EN_BANK2_BIT  (1u << (PDC_CLKREQ_PIN % 32u))
#define PDC_IRQ_CFG68_OFF     (0x0110u + PDC_CLKREQ_PIN * 4u)
#define PDC_VERSION_OFF       0x1000u
#define PDC_EDGE_DUAL         0x07u
#define PDC_V32_IRQ_ENABLE    (1u << 3)
#define PDC_V32_GPIO_MASK     (1u << 4)

/* GENI SE I2C registers */
#define GENI_FORCE_DEFAULT_REG       0x020u
#define GENI_OUTPUT_CTRL             0x024u
#define SE_GENI_CGC_CTRL             0x028u
#define SE_GENI_STATUS               0x040u
#define GENI_SER_M_CLK_CFG           0x048u
#define SE_GENI_DFS_IF_CFG           0x064u
#define GENI_FW_REVISION_RO          0x068u
#define SE_GENI_CLK_SEL              0x07cu
#define SE_GENI_BYTE_GRAN            0x254u
#define SE_GENI_DMA_MODE_EN          0x258u
#define SE_GENI_TX_PACKING_CFG0      0x260u
#define SE_GENI_TX_PACKING_CFG1      0x264u
#define SE_I2C_TX_TRANS_LEN          0x26cu
#define SE_I2C_RX_TRANS_LEN          0x270u
#define SE_I2C_SCL_COUNTERS          0x278u
#define SE_GENI_RX_PACKING_CFG0      0x284u
#define SE_GENI_RX_PACKING_CFG1      0x288u
#define SE_GENI_M_CMD0               0x600u
#define SE_GENI_M_CMD_CTRL_REG       0x604u
#define SE_GENI_M_IRQ_STATUS         0x610u
#define SE_GENI_M_IRQ_EN             0x614u
#define SE_GENI_M_IRQ_CLEAR          0x618u
#define SE_GENI_S_IRQ_EN             0x644u
#define SE_GENI_S_IRQ_CLEAR          0x648u
#define SE_GENI_TX_FIFOn             0x700u
#define SE_GENI_RX_FIFOn             0x780u
#define SE_GENI_TX_FIFO_STATUS       0x800u
#define SE_GENI_RX_FIFO_STATUS       0x804u
#define SE_GENI_TX_WATERMARK_REG     0x80cu
#define SE_GENI_RX_WATERMARK_REG     0x810u
#define SE_GENI_RX_RFR_WATERMARK_REG 0x814u
#define SE_GSI_EVENT_EN              0xe18u
#define SE_HW_PARAM_0                0xe24u
#define SE_DMA_GENERAL_CFG           0xe30u

#define M_CMD_DONE     (1u << 0)
#define M_CMD_OVERRUN  (1u << 1)
#define M_ILLEGAL_CMD  (1u << 2)
#define M_CMD_FAILURE  (1u << 3)
#define M_CMD_CANCEL   (1u << 4)
#define M_CMD_ABORT    (1u << 5)
#define M_GP_IRQ_1     (1u << 10) /* I2C NACK */
#define M_GP_IRQ_3     (1u << 12) /* Bus proto error */
#define M_GP_IRQ_4     (1u << 13) /* Arb lost */
#define M_ERRORS       (M_CMD_OVERRUN | M_ILLEGAL_CMD | M_CMD_FAILURE | M_CMD_CANCEL | M_CMD_ABORT | M_GP_IRQ_1 | M_GP_IRQ_3 | M_GP_IRQ_4)

static const ULONG kPins[5] = {
    GPIO_NFC_SDA, GPIO_NFC_SCL, GPIO_NFC_RESET, GPIO_NFC_CLKREQ, GPIO_NFC_IRQ
};

static ULONG Read32(PUCHAR base, ULONG off) {
    return READ_REGISTER_ULONG((volatile ULONG *)(base + off));
}

static VOID Write32(PUCHAR base, ULONG off, ULONG val) {
    WRITE_REGISTER_ULONG((volatile ULONG *)(base + off), val);
    KeMemoryBarrier();
}

static PUCHAR MapIo(ULONGLONG phys, SIZE_T bytes) {
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)phys;
    return (PUCHAR)MmMapIoSpaceEx(pa, bytes, PAGE_READWRITE | PAGE_NOCACHE);
}

static ULONG GpioOff(ULONG pin) {
    return pin * 0x1000u;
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

/* Open-drain GPIO32/33 100 kHz fallback I2C bus if GENI SE0 lacks proto=3 FW */
static void BbSdaRelease(DN_KM_CONTEXT *c) {
    ULONG ctl = ClaimAppsEgpio(c->saved_ctl[0], TLMM_FUNC_GPIO | TLMM_PULL_UP);
    Write32(c->tlmm, GpioOff(GPIO_NFC_SDA) + 0u, ctl);
}

static void BbSdaLow(DN_KM_CONTEXT *c) {
    Write32(c->tlmm, GpioOff(GPIO_NFC_SDA) + 4u, 0u);
    ULONG ctl = ClaimAppsEgpio(c->saved_ctl[0], TLMM_FUNC_GPIO | TLMM_PULL_UP | TLMM_OE_BIT);
    Write32(c->tlmm, GpioOff(GPIO_NFC_SDA) + 0u, ctl);
}

static void BbSclLow(DN_KM_CONTEXT *c) {
    Write32(c->tlmm, GpioOff(GPIO_NFC_SCL) + 4u, 0u);
    ULONG ctl = ClaimAppsEgpio(c->saved_ctl[1], TLMM_FUNC_GPIO | TLMM_PULL_UP | TLMM_OE_BIT);
    Write32(c->tlmm, GpioOff(GPIO_NFC_SCL) + 0u, ctl);
}

static int BbSclHighWait(DN_KM_CONTEXT *c) {
    ULONG ctl = ClaimAppsEgpio(c->saved_ctl[1], TLMM_FUNC_GPIO | TLMM_PULL_UP);
    Write32(c->tlmm, GpioOff(GPIO_NFC_SCL) + 0u, ctl);
    for (ULONG i = 0; i < 500u; i++) {
        if (Read32(c->tlmm, GpioOff(GPIO_NFC_SCL) + 4u) & 1u)
            return 1;
        KeStallExecutionProcessor(5u);
    }
    return 0;
}

static ULONG BbSdaRead(DN_KM_CONTEXT *c) {
    return Read32(c->tlmm, GpioOff(GPIO_NFC_SDA) + 4u) & 1u;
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
    if (!BbStart(c)) {
        BbStop(c);
        return DN_ERR_IO;
    }
    if (!BbTxByte(c, (uint8_t)((DN_I2C_ADDR << 1) | (read ? 1u : 0u)), &nack)) {
        BbStop(c);
        return DN_ERR_IO;
    }
    if (nack) {
        BbStop(c);
        return DN_ERR_NACK;
    }
    for (size_t i = 0; i < len; i++) {
        if (read) {
            if (!BbRxByte(c, (i + 1u) < len, &buf[i])) {
                BbStop(c);
                return DN_ERR_IO;
            }
        } else {
            if (!BbTxByte(c, buf[i], &nack) || nack) {
                BbStop(c);
                return DN_ERR_IO;
            }
        }
    }
    BbStop(c);
    return DN_OK;
}

static void GeniAbortSync(DN_KM_CONTEXT *c) {
    Write32(c->se, SE_GENI_M_CMD_CTRL_REG, 2u);
    for (ULONG i = 0; i < 2000u && (Read32(c->se, SE_GENI_STATUS) & 1u); i++)
        KeStallExecutionProcessor(10u);
    Write32(c->se, SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
}

static int GeniI2cTransfer(DN_KM_CONTEXT *c, uint8_t *buf, size_t len, BOOLEAN read) {
    if (len == 0u)
        return DN_OK;
    if (Read32(c->se, SE_GENI_STATUS) & 1u)
        GeniAbortSync(c);

    ULONG depth = c->geni_fifo_depth ? c->geni_fifo_depth : 16u;
    Write32(c->se, SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
    Write32(c->se, read ? SE_I2C_RX_TRANS_LEN : SE_I2C_TX_TRANS_LEN, (ULONG)len);
    Write32(c->se, SE_GENI_M_CMD0, ((read ? 2u : 1u) << 27) | ((ULONG)DN_I2C_ADDR << 9));

    size_t done = 0u;
    ULONGLONG deadline_ms = (KeQueryInterruptTime() / 10000ULL) + 300ULL;

    for (;;) {
        ULONG irq = Read32(c->se, SE_GENI_M_IRQ_STATUS);
        c->last_i2c_irq = irq;

        if (read) {
            ULONG words = Read32(c->se, SE_GENI_RX_FIFO_STATUS) & 0x1ffffffu;
            while (words-- > 0u && done < len) {
                ULONG w = Read32(c->se, SE_GENI_RX_FIFOn);
                for (ULONG b = 0; b < 4u && done < len; b++)
                    buf[done++] = (uint8_t)(w >> (b * 8u));
            }
        } else if ((irq & M_ERRORS) == 0u && done < len) {
            ULONG used = Read32(c->se, SE_GENI_TX_FIFO_STATUS) & 0xfffffffu;
            while (used++ < depth && done < len) {
                ULONG w = 0u;
                for (ULONG b = 0; b < 4u && done < len; b++)
                    w |= (ULONG)buf[done++] << (b * 8u);
                Write32(c->se, SE_GENI_TX_FIFOn, w);
            }
        }

        if (irq & M_ERRORS) {
            Write32(c->se, SE_GENI_M_IRQ_CLEAR, irq);
            if (Read32(c->se, SE_GENI_STATUS) & 1u)
                GeniAbortSync(c);
            /* Pure address NACK before receiving bytes maps to DN_ERR_NACK (-ENXIO) */
            if ((irq & M_GP_IRQ_1) && (!read || done == 0u))
                return DN_ERR_NACK;
            return DN_ERR_IO;
        }

        if (irq & M_CMD_DONE) {
            Write32(c->se, SE_GENI_M_IRQ_CLEAR, irq);
            return done == len ? DN_OK : DN_ERR_IO;
        }

        if (irq != 0u)
            Write32(c->se, SE_GENI_M_IRQ_CLEAR, irq);

        if ((KeQueryInterruptTime() / 10000ULL) >= deadline_ms) {
            GeniAbortSync(c);
            return DN_ERR_TIMEOUT;
        }
        KeStallExecutionProcessor(10u);
    }
}

static int IoI2cWrite(void *cookie, const uint8_t *data, size_t len) {
    DN_KM_CONTEXT *c = (DN_KM_CONTEXT *)cookie;
    if (c->transport_mode == 1u)
        return GeniI2cTransfer(c, (uint8_t *)data, len, FALSE);
    if (c->transport_mode == 2u)
        return BbI2cTransfer(c, (uint8_t *)data, len, FALSE);
    return DN_ERR_IO;
}

static int IoI2cRead(void *cookie, uint8_t *data, size_t len) {
    DN_KM_CONTEXT *c = (DN_KM_CONTEXT *)cookie;
    if (c->transport_mode == 1u)
        return GeniI2cTransfer(c, data, len, TRUE);
    if (c->transport_mode == 2u)
        return BbI2cTransfer(c, data, len, TRUE);
    return DN_ERR_IO;
}

static void IoSetReset(void *cookie, int high) {
    DN_KM_CONTEXT *c = (DN_KM_CONTEXT *)cookie;
    if (c->tlmm)
        Write32(c->tlmm, GpioOff(GPIO_NFC_RESET) + 4u, high ? 2u : 0u);
}

static int IoGetIrq(void *cookie) {
    DN_KM_CONTEXT *c = (DN_KM_CONTEXT *)cookie;
    if (!c->tlmm)
        return -1;
    return (Read32(c->tlmm, GpioOff(GPIO_NFC_IRQ) + 4u) & 1u) ? 1 : 0;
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
    c->se   = MapIo(QUP1_SE0_PHYS, QUP1_SE0_BYTES);
    c->gcc  = MapIo(GCC_PHYS, GCC_BYTES);
    c->tlmm = MapIo(TLMM_PHYS, TLMM_BYTES);
    c->pdc  = MapIo(PDC_PHYS, PDC_BYTES);
    if (!c->se || !c->gcc || !c->tlmm || !c->pdc) {
        DnHardwareUnmap(c);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    c->hw_mapped = TRUE;
    return STATUS_SUCCESS;
}

VOID DnHardwareUnmap(DN_KM_CONTEXT *c) {
    DnHardwarePowerOff(c);
    if (c->pdc)  { MmUnmapIoSpace(c->pdc, PDC_BYTES);       c->pdc = NULL; }
    if (c->tlmm) { MmUnmapIoSpace(c->tlmm, TLMM_BYTES);     c->tlmm = NULL; }
    if (c->gcc)  { MmUnmapIoSpace(c->gcc, GCC_BYTES);       c->gcc = NULL; }
    if (c->se)   { MmUnmapIoSpace(c->se, QUP1_SE0_BYTES);   c->se = NULL; }
    c->hw_mapped = FALSE;
}

static NTSTATUS EnableClocks(DN_KM_CONTEXT *c) {
    /* Configure GCC_QUPV3_WRAP1_S0_CLK_SRC RCG (0x18014) to 19.2 MHz TCXO */
    Write32(c->gcc, GCC_QUP1_S0_CFG_RCGR, 0u);
    Write32(c->gcc, GCC_QUP1_S0_CMD_RCGR, Read32(c->gcc, GCC_QUP1_S0_CMD_RCGR) | 1u);
    for (ULONG i = 0; i < 500u && (Read32(c->gcc, GCC_QUP1_S0_CMD_RCGR) & 1u); i++)
        KeStallExecutionProcessor(10u);

    PLATFORM_LOCK_GUARD guard = { 0 };
    NTSTATUS st = PlatformLockAcquire(&guard, TRUE);
    if (!NT_SUCCESS(st))
        return st;

    ULONG cur = Read32(c->gcc, GCC_APCS_BR_ENA_VOTE_1);
    ULONG add = GCC_QUP1_SE0_VOTE_MASK & ~cur;
    if (add != 0u) {
        Write32(c->gcc, GCC_APCS_BR_ENA_VOTE_1, cur | add);
        c->saved_gcc_vote |= add;
    }
    c->clocks_voted = TRUE;
    (VOID)PlatformLockRelease(&guard);

    for (ULONG i = 0; i < 300u; i++) {
        ULONG mahb = Read32(c->gcc, GCC_QUP1_M_AHB_CBCR);
        ULONG sahb = Read32(c->gcc, GCC_QUP1_S_AHB_CBCR);
        ULONG core = Read32(c->gcc, GCC_QUP1_CORE_CBCR);
        ULONG c2x  = Read32(c->gcc, GCC_QUP1_CORE_2X_CBCR);
        ULONG s0   = Read32(c->gcc, GCC_QUP1_S0_CBCR);
        BOOLEAN mahb_ok = ((mahb & GCC_HWCG) != 0u) || ((mahb & GCC_CLK_OFF) == 0u);
        BOOLEAN sahb_ok = ((sahb & GCC_HWCG) != 0u) || ((sahb & GCC_CLK_OFF) == 0u);
        if (mahb_ok && sahb_ok &&
            (core & GCC_CLK_OFF) == 0u &&
            (c2x  & GCC_CLK_OFF) == 0u &&
            (s0   & GCC_CLK_OFF) == 0u) {
            return STATUS_SUCCESS;
        }
        KeStallExecutionProcessor(100u);
    }
    return STATUS_IO_TIMEOUT;
}

NTSTATUS DnHardwarePowerOn(DN_KM_CONTEXT *c) {
    if (!c->hw_mapped)
        return STATUS_DEVICE_NOT_READY;

    NTSTATUS st = EnableClocks(c);
    if (!NT_SUCCESS(st))
        return st;

    if (!c->pins_saved) {
        for (ULONG i = 0; i < 5u; i++) {
            c->saved_ctl[i] = Read32(c->tlmm, GpioOff(kPins[i]) + 0u);
            c->saved_io[i]  = Read32(c->tlmm, GpioOff(kPins[i]) + 4u);
        }
        c->saved_intr_cfg35 = Read32(c->tlmm, GpioOff(GPIO_NFC_CLKREQ) + 8u);
        c->saved_pdc_cfg68  = Read32(c->pdc, PDC_IRQ_CFG68_OFF);
        c->saved_pdc_en2    = Read32(c->pdc, PDC_IRQ_EN_BANK2_OFF);
        c->pins_saved = TRUE;
    }

    /* 1. GPIO34 RESET output high (2 mA, no-pull) */
    Write32(c->tlmm, GpioOff(GPIO_NFC_RESET) + 4u, 2u);
    Write32(c->tlmm, GpioOff(GPIO_NFC_RESET) + 0u,
            ClaimAppsEgpio(c->saved_ctl[2], TLMM_FUNC_GPIO | TLMM_PULL_NONE | TLMM_OE_BIT));

    /* 2. GPIO35 CLKREQ input + TLMM WAKEUP_ENABLE -> PDC pin 68 dual-edge XO forwarding */
    Write32(c->tlmm, GpioOff(GPIO_NFC_CLKREQ) + 0u,
            ClaimAppsEgpio(c->saved_ctl[3], TLMM_FUNC_GPIO | TLMM_PULL_NONE));
    ULONG intr35 = c->saved_intr_cfg35 | TLMM_INTR_RAW_STATUS | TLMM_INTR_DET_BOTH | TLMM_INTR_POL_HIGH;
    if (intr35 & TLMM_INTR_WAKE_PRES)
        intr35 |= TLMM_INTR_WAKE_EN;
    Write32(c->tlmm, GpioOff(GPIO_NFC_CLKREQ) + 8u, intr35);
    Write32(c->tlmm, GpioOff(GPIO_NFC_CLKREQ) + 0x0cu, 0u);

    c->pdc_version = Read32(c->pdc, PDC_VERSION_OFF);
    ULONG pdc_cfg = (c->saved_pdc_cfg68 & ~0x07u) | PDC_EDGE_DUAL;
    if (((c->pdc_version >> 8) & 0xffffu) >= 0x0302u) {
        pdc_cfg = (pdc_cfg & ~PDC_V32_GPIO_MASK) | PDC_V32_IRQ_ENABLE;
        Write32(c->pdc, PDC_IRQ_CFG68_OFF, pdc_cfg);
    } else {
        Write32(c->pdc, PDC_IRQ_CFG68_OFF, pdc_cfg);
        Write32(c->pdc, PDC_IRQ_EN_BANK2_OFF, c->saved_pdc_en2 | PDC_IRQ_EN_BANK2_BIT);
    }
    c->clkreq_wakeup_en = 1u;

    /* 3. GPIO75 IRQ input, pull-down, 2 mA */
    Write32(c->tlmm, GpioOff(GPIO_NFC_IRQ) + 0u,
            ClaimAppsEgpio(c->saved_ctl[4], TLMM_FUNC_GPIO | TLMM_PULL_DOWN));

    /* 4. Check QUP1 SE0 GENI protocol (3 = I2C); configure 100 kHz GENI or GPIO bit-bang */
    c->geni_proto = (Read32(c->se, GENI_FW_REVISION_RO) >> 8) & 0xffu;
    ULONG dfs_dis = Read32(c->se, SE_GENI_DFS_IF_CFG) & 1u;

    if (c->geni_proto == 3u && dfs_dis == 0u) {
        Write32(c->tlmm, GpioOff(GPIO_NFC_SDA) + 0u,
                ClaimAppsEgpio(c->saved_ctl[0], TLMM_FUNC_SE0 | TLMM_PULL_UP));
        Write32(c->tlmm, GpioOff(GPIO_NFC_SCL) + 0u,
                ClaimAppsEgpio(c->saved_ctl[1], TLMM_FUNC_SE0 | TLMM_PULL_UP));

        if (Read32(c->se, SE_GENI_STATUS) & 1u)
            GeniAbortSync(c);

        ULONG depth = (Read32(c->se, SE_HW_PARAM_0) >> 16) & 0xffu;
        c->geni_fifo_depth = depth ? depth : 16u;

        Write32(c->se, SE_GENI_CGC_CTRL, Read32(c->se, SE_GENI_CGC_CTRL) | 0x7fu);
        Write32(c->se, SE_DMA_GENERAL_CFG, Read32(c->se, SE_DMA_GENERAL_CFG) | 0x0fu);
        Write32(c->se, GENI_OUTPUT_CTRL, 0x7fu);
        Write32(c->se, GENI_FORCE_DEFAULT_REG, 1u);
        Write32(c->se, SE_GENI_DMA_MODE_EN, 0u);
        Write32(c->se, SE_GSI_EVENT_EN, 0u);
        Write32(c->se, SE_GENI_M_IRQ_EN, 0u);
        Write32(c->se, SE_GENI_S_IRQ_EN, 0u);
        Write32(c->se, SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
        Write32(c->se, SE_GENI_S_IRQ_CLEAR, 0xffffffffu);
        Write32(c->se, SE_GENI_TX_PACKING_CFG0, 0x7f8feu);
        Write32(c->se, SE_GENI_TX_PACKING_CFG1, 0xffefeu);
        Write32(c->se, SE_GENI_RX_PACKING_CFG0, 0x7f8feu);
        Write32(c->se, SE_GENI_RX_PACKING_CFG1, 0xffefeu);
        Write32(c->se, SE_GENI_BYTE_GRAN, 0u);
        Write32(c->se, SE_GENI_TX_WATERMARK_REG, 0u);
        Write32(c->se, SE_GENI_RX_WATERMARK_REG, 1u);
        Write32(c->se, SE_GENI_RX_RFR_WATERMARK_REG, c->geni_fifo_depth > 1u ? c->geni_fifo_depth - 1u : 1u);
        /* 100 kHz Standard Mode from 19.2 MHz TCXO: clk_div=7, t_high=10, t_low=12, t_cycle=26 */
        Write32(c->se, SE_GENI_CLK_SEL, 0u);
        Write32(c->se, GENI_SER_M_CLK_CFG, (7u << 4) | 1u);
        Write32(c->se, SE_I2C_SCL_COUNTERS, (10u << 20) | (12u << 10) | 26u);
        c->transport_mode = 1u;
    } else {
        BbSdaRelease(c);
        (void)BbSclHighWait(c);
        c->transport_mode = 2u;
    }

    return STATUS_SUCCESS;
}

VOID DnHardwarePowerOff(DN_KM_CONTEXT *c) {
    if (c->pins_saved && c->tlmm && c->pdc) {
        /* Keep GPIO34 RESET high if ST54L was initialized (shares package with eSE) */
        Write32(c->tlmm, GpioOff(GPIO_NFC_SDA) + 4u, c->saved_io[0]);
        Write32(c->tlmm, GpioOff(GPIO_NFC_SDA) + 0u, c->saved_ctl[0]);
        Write32(c->tlmm, GpioOff(GPIO_NFC_SCL) + 4u, c->saved_io[1]);
        Write32(c->tlmm, GpioOff(GPIO_NFC_SCL) + 0u, c->saved_ctl[1]);
        Write32(c->tlmm, GpioOff(GPIO_NFC_IRQ) + 0u, c->saved_ctl[4]);
        Write32(c->pdc, PDC_IRQ_CFG68_OFF, c->saved_pdc_cfg68);
        if (((c->pdc_version >> 8) & 0xffffu) < 0x0302u)
            Write32(c->pdc, PDC_IRQ_EN_BANK2_OFF, c->saved_pdc_en2);
        Write32(c->tlmm, GpioOff(GPIO_NFC_CLKREQ) + 8u, c->saved_intr_cfg35);
        Write32(c->tlmm, GpioOff(GPIO_NFC_CLKREQ) + 0u, c->saved_ctl[3]);
        c->clkreq_wakeup_en = 0u;
        c->pins_saved = FALSE;
    }

    if (c->clocks_voted && c->gcc) {
        if (c->saved_gcc_vote != 0u) {
            PLATFORM_LOCK_GUARD guard = { 0 };
            if (NT_SUCCESS(PlatformLockAcquire(&guard, TRUE))) {
                ULONG cur = Read32(c->gcc, GCC_APCS_BR_ENA_VOTE_1);
                Write32(c->gcc, GCC_APCS_BR_ENA_VOTE_1, cur & ~c->saved_gcc_vote);
                c->saved_gcc_vote = 0u;
                (VOID)PlatformLockRelease(&guard);
            }
        }
        c->clocks_voted = FALSE;
    }
    c->transport_mode = 0u;
}

void DnReadLiveGpios(DN_KM_CONTEXT *c, DADA_NFC_SNAPSHOT *snap) {
    snap->hw_mapped = c->hw_mapped ? 1u : 0u;
    snap->transport_mode = c->transport_mode;
    snap->geni_proto = c->geni_proto;
    snap->geni_fifo_depth = c->geni_fifo_depth;
    snap->pdc_version = c->pdc_version;
    snap->clkreq_wakeup_en = c->clkreq_wakeup_en;
    snap->last_i2c_irq = c->last_i2c_irq;
    snap->gcc_vote_saved = c->saved_gcc_vote;
    snap->pending_read_count = (uint32_t)InterlockedCompareExchange(&c->pending_read_count, 0, 0);
    if (c->hw_mapped && c->tlmm && c->pdc) {
        snap->gpio_reset_val = (Read32(c->tlmm, GpioOff(GPIO_NFC_RESET) + 4u) & 2u) ? 1u : 0u;
        snap->gpio_clkreq_val = Read32(c->tlmm, GpioOff(GPIO_NFC_CLKREQ) + 4u) & 1u;
        snap->gpio_irq_val = Read32(c->tlmm, GpioOff(GPIO_NFC_IRQ) + 4u) & 1u;
        snap->tlmm_gpio35_intr_cfg = Read32(c->tlmm, GpioOff(GPIO_NFC_CLKREQ) + 8u);
        snap->pdc_pin68_cfg = Read32(c->pdc, PDC_IRQ_CFG68_OFF);
    }
}

VOID DnRecordProbe(DN_KM_CONTEXT *c, NTSTATUS status) {
    DADA_NFC_SNAPSHOT snap;
    dn_fill_snapshot(&c->core, &snap);
    DnReadLiveGpios(c, &snap);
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

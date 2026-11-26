/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "dada_audio_km.h"
#include "../platform/lock.h"

#define GENI_FORCE_DEFAULT_REG          0x020u
#define GENI_OUTPUT_CTRL                0x024u
#define SE_GENI_CGC_CTRL                0x028u
#define GENI_SER_M_CLK_CFG              0x048u
#define GENI_FW_REVISION_RO             0x068u
#define SE_GENI_CLK_SEL                 0x07Cu
#define SE_GENI_BYTE_GRAN               0x254u
#define SE_GENI_DMA_MODE_EN             0x258u
#define SE_GENI_TX_PACKING_CFG0         0x260u
#define SE_GENI_TX_PACKING_CFG1         0x264u
#define SE_I2C_TX_TRANS_LEN             0x26Cu
#define SE_I2C_RX_TRANS_LEN             0x270u
#define SE_I2C_SCL_COUNTERS             0x278u
#define SE_GENI_RX_PACKING_CFG0         0x284u
#define SE_GENI_RX_PACKING_CFG1         0x288u
#define SE_GENI_M_CMD0                  0x600u
#define SE_GENI_M_CMD_CTRL_REG          0x604u
#define SE_GENI_M_IRQ_STATUS            0x610u
#define SE_GENI_M_IRQ_CLEAR             0x618u
#define SE_GENI_S_IRQ_CLEAR             0x648u
#define SE_GENI_TX_FIFOn                0x700u
#define SE_GENI_RX_FIFOn                0x780u
#define SE_GENI_RX_FIFO_STATUS          0x804u
#define SE_GENI_TX_WATERMARK_REG        0x80Cu
#define SE_GENI_RX_WATERMARK_REG        0x810u
#define SE_GENI_RX_RFR_WATERMARK_REG    0x814u
#define SE_DMA_TX_IRQ_CLR               0xC44u
#define SE_DMA_RX_IRQ_CLR               0xD44u
#define SE_GSI_EVENT_EN                 0xE18u
#define SE_IRQ_EN                       0xE1Cu
#define SE_DMA_GENERAL_CFG              0xE30u

#define M_CMD_DONE                      (1u << 0)
#define M_CMD_OVERRUN                   (1u << 1)
#define M_ILLEGAL_CMD                   (1u << 2)
#define M_CMD_FAILURE                   (1u << 3)
#define M_CMD_CANCEL                    (1u << 4)
#define M_CMD_ABORT                     (1u << 5)
#define M_GP_IRQ_1                      (1u << 10)
#define M_GP_IRQ_3                      (1u << 12)
#define M_GP_IRQ_4                      (1u << 13)
#define M_RX_FIFO_WM                    (1u << 26)
#define M_RX_FIFO_LAST                  (1u << 27)
#define M_ERRORS                        (M_CMD_OVERRUN | M_ILLEGAL_CMD | M_CMD_FAILURE | M_CMD_CANCEL | M_CMD_ABORT | M_GP_IRQ_1 | M_GP_IRQ_3 | M_GP_IRQ_4)

#define I2C_WRITE                       1u
#define I2C_READ                        2u
#define I2C_STOP_STRETCH                (1u << 2)
#define I2C_ADDR_SHIFT                  9u
#define M_OPCODE_SHIFT                  27u
#define GENI_PROTO_I2C                  3u

#define GCC_CLK_OFF                     (1u << 31)
#define GCC_HWCG                        (1u << 1)

static const UCHAR kAmpAddrs[2] = { DADA_CS35L43_ADDR_BOT, DADA_CS35L43_ADDR_TOP };
static const ULONG kAmpResetPins[2] = { DADA_GPIO_SPK_BOT_RST, DADA_GPIO_SPK_TOP_RST };
static const ULONG kAmpIrqPins[2] = { DADA_GPIO_SPK_BOT_IRQ, DADA_GPIO_SPK_TOP_IRQ };
static const ULONG kMi2sPins[3] = { DADA_GPIO_MI2S1_SCK, DADA_GPIO_MI2S1_WS, DADA_GPIO_MI2S1_DATA1 };

static VOID SeWrite(PDADA_AUDIO_DEV dev, ULONG off, ULONG val) {
    DadaMmioWrite32(dev->Se, off, val);
    KeMemoryBarrier();
}

static NTSTATUS VoteI2cHubClocks(PDADA_AUDIO_DEV dev) {
    /* Configure GCC_I2CHUB0_S0 RCG (0x17008) to 19.2 MHz TCXO bypass */
    DadaMmioWrite32(dev->Gcc, DADA_GCC_S0_RCG + 4u, 0u);
    DadaMmioWrite32(dev->Gcc, DADA_GCC_S0_RCG, DadaMmioRead32(dev->Gcc, DADA_GCC_S0_RCG) | 1u);
    KeMemoryBarrier();
    for (ULONG i = 0; i < 500u && (DadaMmioRead32(dev->Gcc, DADA_GCC_S0_RCG) & 1u) != 0; i++) {
        KeStallExecutionProcessor(10);
    }

    PLATFORM_LOCK_GUARD guard = { 0 };
    NTSTATUS lock_st = PlatformLockAcquire(&guard, TRUE);
    if (!NT_SUCCESS(lock_st)) return lock_st;

    ULONG cur = DadaMmioRead32(dev->Gcc, DADA_GCC_APCS_CLK_BR_ENA_VOTE);
    ULONG missing = DADA_GCC_VOTE_I2CHUB0_MASK & ~cur;
    if (missing != 0) {
        DadaMmioWrite32(dev->Gcc, DADA_GCC_APCS_CLK_BR_ENA_VOTE, cur | missing);
        KeMemoryBarrier();
        dev->SavedGccVoteBits |= missing;
    }
    dev->ClocksVoted = TRUE;
    (VOID)PlatformLockRelease(&guard);

    for (ULONG i = 0; i < 300u; i++) {
        ULONG ahb = DadaMmioRead32(dev->Gcc, DADA_GCC_HALT_S_AHB);
        ULONG core = DadaMmioRead32(dev->Gcc, DADA_GCC_HALT_CORE);
        ULONG s0 = DadaMmioRead32(dev->Gcc, DADA_GCC_HALT_S0);
        if (((ahb & GCC_HWCG) != 0 || (ahb & GCC_CLK_OFF) == 0) &&
            (core & GCC_CLK_OFF) == 0 &&
            (s0 & GCC_CLK_OFF) == 0) {
            return STATUS_SUCCESS;
        }
        KeStallExecutionProcessor(100);
    }
    return STATUS_IO_TIMEOUT;
}

static VOID RestoreI2cHubClocks(PDADA_AUDIO_DEV dev) {
    if (!dev->ClocksVoted || !dev->Gcc) return;
    if (dev->SavedGccVoteBits != 0) {
        PLATFORM_LOCK_GUARD guard = { 0 };
        if (NT_SUCCESS(PlatformLockAcquire(&guard, TRUE))) {
            ULONG cur = DadaMmioRead32(dev->Gcc, DADA_GCC_APCS_CLK_BR_ENA_VOTE);
            DadaMmioWrite32(dev->Gcc, DADA_GCC_APCS_CLK_BR_ENA_VOTE, cur & ~dev->SavedGccVoteBits);
            KeMemoryBarrier();
            dev->SavedGccVoteBits = 0;
            (VOID)PlatformLockRelease(&guard);
        }
    }
    dev->ClocksVoted = FALSE;
}

static VOID I2cStartCmd(PDADA_AUDIO_DEV dev, UCHAR addr, ULONG opcode, ULONG len, BOOLEAN stop) {
    ULONG param = (ULONG)addr << I2C_ADDR_SHIFT;
    if (!stop) param |= I2C_STOP_STRETCH;
    SeWrite(dev, SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFFu);
    SeWrite(dev, opcode == I2C_READ ? SE_I2C_RX_TRANS_LEN : SE_I2C_TX_TRANS_LEN, len);
    SeWrite(dev, SE_GENI_M_CMD0, (opcode << M_OPCODE_SHIFT) | param);
}

static NTSTATUS I2cWaitDone(PDADA_AUDIO_DEV dev, UCHAR *rx_out, ULONG rx_len) {
    ULONG got = 0;
    for (ULONG i = 0; i < 25000u; i++) {
        ULONG irq = DadaMmioRead32(dev->Se, SE_GENI_M_IRQ_STATUS);
        if (rx_out != NULL && (irq & (M_RX_FIFO_WM | M_RX_FIFO_LAST)) != 0) {
            ULONG words = DadaMmioRead32(dev->Se, SE_GENI_RX_FIFO_STATUS) & 0x1FFFFFFu;
            while (words-- > 0) {
                ULONG w = DadaMmioRead32(dev->Se, SE_GENI_RX_FIFOn);
                for (ULONG b = 0; b < 4u && got < rx_len; b++) {
                    rx_out[got++] = (UCHAR)(w & 0xFFu);
                    w >>= 8;
                }
            }
        }
        if ((irq & (M_ERRORS | M_CMD_DONE)) != 0) {
            SeWrite(dev, SE_GENI_M_IRQ_CLEAR, irq);
            if ((irq & M_ERRORS) != 0) {
                return (irq & M_GP_IRQ_1) != 0 ? STATUS_NO_SUCH_DEVICE : STATUS_IO_DEVICE_ERROR;
            }
            if (rx_out != NULL && got < rx_len) {
                return STATUS_DATA_ERROR;
            }
            return STATUS_SUCCESS;
        }
        if (irq != 0) {
            SeWrite(dev, SE_GENI_M_IRQ_CLEAR, irq & ~(M_RX_FIFO_WM | M_RX_FIFO_LAST));
        }
        KeStallExecutionProcessor(5);
    }
    SeWrite(dev, SE_GENI_M_CMD_CTRL_REG, 1u << 1);
    KeStallExecutionProcessor(1000);
    SeWrite(dev, SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFFu);
    return STATUS_IO_TIMEOUT;
}

static NTSTATUS Cs35l43ReadLocked(PDADA_AUDIO_DEV dev, UCHAR addr, ULONG reg, ULONG *val_out) {
    da_u32 be_words[2];
    UCHAR rx[4] = { 0 };
    *val_out = 0;
    DadaCs35l43PackBeWrite(reg, 0u, be_words);

    I2cStartCmd(dev, addr, I2C_WRITE, 4u, FALSE);
    SeWrite(dev, SE_GENI_TX_FIFOn, be_words[0]);
    NTSTATUS st = I2cWaitDone(dev, NULL, 0);
    if (!NT_SUCCESS(st)) return st;

    I2cStartCmd(dev, addr, I2C_READ, 4u, TRUE);
    st = I2cWaitDone(dev, rx, 4u);
    if (NT_SUCCESS(st)) {
        *val_out = ((ULONG)rx[0] << 24) | ((ULONG)rx[1] << 16) | ((ULONG)rx[2] << 8) | (ULONG)rx[3];
    }
    return st;
}

static NTSTATUS Cs35l43WriteLocked(PDADA_AUDIO_DEV dev, UCHAR addr, ULONG reg, ULONG val) {
    da_u32 be_words[2];
    DadaCs35l43PackBeWrite(reg, val, be_words);
    I2cStartCmd(dev, addr, I2C_WRITE, 8u, TRUE);
    SeWrite(dev, SE_GENI_TX_FIFOn, be_words[0]);
    SeWrite(dev, SE_GENI_TX_FIFOn, be_words[1]);
    return I2cWaitDone(dev, NULL, 0);
}

static NTSTATUS Cs35l43UpdateBitsLocked(PDADA_AUDIO_DEV dev, UCHAR addr, ULONG reg, ULONG mask, ULONG val) {
    ULONG cur = 0;
    NTSTATUS st = Cs35l43ReadLocked(dev, addr, reg, &cur);
    if (!NT_SUCCESS(st)) return st;
    ULONG next = (cur & ~mask) | (val & mask);
    if (next == cur) return STATUS_SUCCESS;
    return Cs35l43WriteLocked(dev, addr, reg, next);
}

static BOOLEAN IsValidCs35l43DevId(ULONG devid) {
    return (devid & 0x00FFFFFFu) == 0x00035A43u ||
           ((devid >> 4) & 0x00FFFFFFu) == 0x00035A43u;
}

VOID DadaMi2sPinsConfigure(PDADA_AUDIO_DEV dev, BOOLEAN enable) {
    if (!dev->Tlmm) return;
    if (enable && !dev->Mi2sPinsOn) {
        for (ULONG i = 0; i < 3u; i++) {
            PUCHAR pin = DadaTlmmPin(dev, kMi2sPins[i]);
            dev->SavedMi2sCtl[i] = DadaMmioRead32(pin, 0);
            /* func=1 (i2s1_sck / i2s1_ws / i2s1_data1), 8 mA drive, bias-disable=0 */
            DadaMmioWrite32(pin, 0, DadaTlmmMuxCtl(dev->SavedMi2sCtl[i], 1u, 8u, 0u));
        }
        KeMemoryBarrier();
        dev->Mi2sPinsOn = TRUE;
    } else if (!enable && dev->Mi2sPinsOn) {
        for (ULONG i = 0; i < 3u; i++) {
            DadaMmioWrite32(DadaTlmmPin(dev, kMi2sPins[i]), 0, dev->SavedMi2sCtl[i]);
        }
        KeMemoryBarrier();
        dev->Mi2sPinsOn = FALSE;
    }
}

NTSTATUS DadaI2cAndAmpsInit(PDADA_AUDIO_DEV dev) {
    KeWaitForSingleObject(&dev->I2cLock, Executive, KernelMode, FALSE, NULL);
    NTSTATUS status = VoteI2cHubClocks(dev);
    if (!NT_SUCCESS(status)) goto out;

    /* Mux gpio64 (SDA) and gpio65 (SCL) to i2chub0_se0 (func=1, 2mA, pull-up) */
    if (!dev->I2cPinsSaved) {
        for (ULONG i = 0; i < 2u; i++) {
            PUCHAR pin = DadaTlmmPin(dev, DADA_GPIO_I2C_SDA + i);
            dev->SavedI2cCtl[i] = DadaMmioRead32(pin, 0);
            DadaMmioWrite32(pin, 0, DadaTlmmMuxCtl(dev->SavedI2cCtl[i], 1u, 2u, 3u));
        }
        KeMemoryBarrier();
        dev->I2cPinsSaved = TRUE;
    }

    ULONG fw = DadaMmioRead32(dev->Se, GENI_FW_REVISION_RO);
    dev->I2cProto = (fw >> 8) & 0xFFu;
    if (dev->I2cProto != GENI_PROTO_I2C) {
        status = STATUS_DEVICE_CONFIGURATION_ERROR;
        goto out;
    }

    /* Initialize QUPv3 GENI SE0 in polled I2C FIFO mode at 400 kHz */
    SeWrite(dev, SE_GSI_EVENT_EN, 0u);
    SeWrite(dev, SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFFu);
    SeWrite(dev, SE_GENI_S_IRQ_CLEAR, 0xFFFFFFFFu);
    SeWrite(dev, SE_DMA_TX_IRQ_CLR, 0xFFFFFFFFu);
    SeWrite(dev, SE_DMA_RX_IRQ_CLR, 0xFFFFFFFFu);
    SeWrite(dev, SE_IRQ_EN, 0xFFFFFFFFu);
    SeWrite(dev, SE_GENI_CGC_CTRL, DadaMmioRead32(dev->Se, SE_GENI_CGC_CTRL) | 0x7Fu);
    SeWrite(dev, SE_DMA_GENERAL_CFG, DadaMmioRead32(dev->Se, SE_DMA_GENERAL_CFG) | 0xFu);
    SeWrite(dev, GENI_OUTPUT_CTRL, 0x7Fu);
    SeWrite(dev, GENI_FORCE_DEFAULT_REG, 1u);
    SeWrite(dev, SE_IRQ_EN, DadaMmioRead32(dev->Se, SE_IRQ_EN) | 0xFu);
    SeWrite(dev, SE_GENI_DMA_MODE_EN, DadaMmioRead32(dev->Se, SE_GENI_DMA_MODE_EN) & ~1u);
    SeWrite(dev, SE_GSI_EVENT_EN, 0u);
    SeWrite(dev, SE_GENI_RX_WATERMARK_REG, 15u);
    SeWrite(dev, SE_GENI_RX_RFR_WATERMARK_REG, 16u);
    SeWrite(dev, SE_GENI_TX_PACKING_CFG0, 0x7F8FEu);
    SeWrite(dev, SE_GENI_TX_PACKING_CFG1, 0xFFEFEu);
    SeWrite(dev, SE_GENI_RX_PACKING_CFG0, 0x7F8FEu);
    SeWrite(dev, SE_GENI_RX_PACKING_CFG1, 0xFFEFEu);
    SeWrite(dev, SE_GENI_BYTE_GRAN, 0u);
    SeWrite(dev, SE_GENI_TX_WATERMARK_REG, 0u);
    SeWrite(dev, SE_GENI_CLK_SEL, 0u);
    SeWrite(dev, GENI_SER_M_CLK_CFG, (2u << 4) | 1u);
    SeWrite(dev, SE_I2C_SCL_COUNTERS, (5u << 20) | (11u << 10) | 22u);

    /* Configure speaker IRQ pins (gpio84, gpio66) as inputs with pull-up */
    if (!dev->IrqPinsSaved) {
        for (ULONG i = 0; i < 2u; i++) {
            PUCHAR pin = DadaTlmmPin(dev, kAmpIrqPins[i]);
            dev->SavedIrqCtl[i] = DadaMmioRead32(pin, 0);
            DadaMmioWrite32(pin, 0, DadaTlmmMuxCtl(dev->SavedIrqCtl[i], 0u, 2u, 3u));
        }
        KeMemoryBarrier();
        dev->IrqPinsSaved = TRUE;
    }

    /* Claim eGPIO-capable reset pins gpio107 (0x40 Bottom) & gpio108 (0x42 Top) and pulse reset */
    if (!dev->RstPinsSaved) {
        for (ULONG i = 0; i < 2u; i++) {
            PUCHAR pin = DadaTlmmPin(dev, kAmpResetPins[i]);
            dev->SavedRstCtl[i] = DadaMmioRead32(pin, 0);
            dev->SavedRstOut[i] = DadaMmioRead32(pin, 4);
        }
        dev->RstPinsSaved = TRUE;
    }
    for (ULONG i = 0; i < 2u; i++) {
        PUCHAR pin = DadaTlmmPin(dev, kAmpResetPins[i]);
        DadaMmioWrite32(pin, 4, 0u);
        DadaMmioWrite32(pin, 0, DadaTlmmClaimOutputCtl(dev->SavedRstCtl[i], 2u));
    }
    KeMemoryBarrier();
    DadaSleepMs(5);
    for (ULONG i = 0; i < 2u; i++) {
        PUCHAR pin = DadaTlmmPin(dev, kAmpResetPins[i]);
        DadaMmioWrite32(pin, 4, DADA_TLMM_OUT_HIGH);
    }
    KeMemoryBarrier();
    DadaSleepMs(5);

    /* Probe both CS35L43 amplifiers and apply Cirrus errata + safe muted pad config */
    for (ULONG i = 0; i < 2u; i++) {
        UCHAR addr = kAmpAddrs[i];
        status = Cs35l43ReadLocked(dev, addr, CS35L43_REG_DEVID, &dev->AmpDevId[i]);
        if (!NT_SUCCESS(status)) goto out;
        status = Cs35l43ReadLocked(dev, addr, CS35L43_REG_REVID, &dev->AmpRevId[i]);
        if (!NT_SUCCESS(status)) goto out;
        if (!IsValidCs35l43DevId(dev->AmpDevId[i])) {
            status = STATUS_DEVICE_CONFIGURATION_ERROR;
            goto out;
        }

        (VOID)Cs35l43WriteLocked(dev, addr, CS35L43_REG_GLOBAL_ENABLES, 0u);
        (VOID)Cs35l43WriteLocked(dev, addr, CS35L43_REG_BLOCK_ENABLES, 0u);
        status = Cs35l43WriteLocked(dev, addr, CS35L43_REG_ERRATA_7404, 0x11330000u);
        if (!NT_SUCCESS(status)) goto out;
        status = Cs35l43UpdateBitsLocked(dev, addr, CS35L43_REG_GPIO_PAD_CONTROL, 0x07000000u, 4u << 24);
        if (!NT_SUCCESS(status)) goto out;
        status = Cs35l43UpdateBitsLocked(dev, addr, CS35L43_REG_ASP_CONTROL3, 0x00000003u, 0x00000003u);
        if (!NT_SUCCESS(status)) goto out;
        (VOID)Cs35l43WriteLocked(dev, addr, CS35L43_REG_IRQ1_MASK_1, 0xFFFFFFFFu);
        (VOID)Cs35l43UpdateBitsLocked(dev, addr, CS35L43_REG_ALIVE_DCIN_WD, 0x0000007Fu, 0x00000003u);
    }

    dev->AmpsProbed = TRUE;
    status = STATUS_SUCCESS;

out:
    dev->AmpProbeStatus = status;
    KeReleaseMutex(&dev->I2cLock, FALSE);
    return status;
}

/* Must be called ONLY after Secondary MI2S SD1 BCLK (1.536 MHz) & WS (48 kHz) are actively toggling. */
NTSTATUS DadaCs35l43StartStream(PDADA_AUDIO_DEV dev) {
    KeWaitForSingleObject(&dev->I2cLock, Executive, KernelMode, FALSE, NULL);
    if (!dev->AmpsProbed) {
        KeReleaseMutex(&dev->I2cLock, FALSE);
        return STATUS_DEVICE_NOT_READY;
    }

    NTSTATUS status = STATUS_SUCCESS;
    for (ULONG i = 0; i < 2u; i++) {
        UCHAR addr = kAmpAddrs[i];

        /* 1. PLL config for 1.536 MHz BCLK (clk_id = 0 BCLK, extclk_cfg = 0x1B) */
        status = Cs35l43UpdateBitsLocked(dev, addr, CS35L43_REG_REFCLK_INPUT, 0x00000800u, 0x00000800u);
        if (!NT_SUCCESS(status)) goto fail;
        status = Cs35l43UpdateBitsLocked(dev, addr, CS35L43_REG_REFCLK_INPUT, 0x000007E0u, DADA_CS35L43_PLL_CFG_1536KHZ << 5);
        if (!NT_SUCCESS(status)) goto fail;
        status = Cs35l43UpdateBitsLocked(dev, addr, CS35L43_REG_REFCLK_INPUT, 0x00000010u, 0u);
        if (!NT_SUCCESS(status)) goto fail;
        status = Cs35l43UpdateBitsLocked(dev, addr, CS35L43_REG_REFCLK_INPUT, 0x00000007u, 0u);
        if (!NT_SUCCESS(status)) goto fail;
        status = Cs35l43UpdateBitsLocked(dev, addr, CS35L43_REG_REFCLK_INPUT, 0x00000800u, 0u);
        if (!NT_SUCCESS(status)) goto fail;
        status = Cs35l43UpdateBitsLocked(dev, addr, CS35L43_REG_REFCLK_INPUT, 0x00000010u, 0x00000010u);
        if (!NT_SUCCESS(status)) goto fail;

        status = Cs35l43WriteLocked(dev, addr, CS35L43_REG_FS_MON_0, DADA_CS35L43_FS_MON_1536KHZ);
        if (!NT_SUCCESS(status)) goto fail;
        status = Cs35l43UpdateBitsLocked(dev, addr, CS35L43_REG_GLOBAL_SAMPLE_RATE, 0x0000001Fu, 0x03u);
        if (!NT_SUCCESS(status)) goto fail;

        /* 2. Standard I2S 16-bit slot / 16-bit word length */
        status = Cs35l43UpdateBitsLocked(dev, addr, CS35L43_REG_ASP_CONTROL2, 0xFF000744u, (16u << 24) | (2u << 8));
        if (!NT_SUCCESS(status)) goto fail;
        status = Cs35l43UpdateBitsLocked(dev, addr, CS35L43_REG_ASP_DATA_CONTROL5, 0x0000003Fu, 16u);
        if (!NT_SUCCESS(status)) goto fail;

        /* 3. Direct hardware PCM path: Bottom (0x40) = ASPRX1 (Left), Top (0x42) = ASPRX2 (Right) */
        ULONG rx_src = (i == 0u) ? 0x08u : 0x09u;
        ULONG rx_en  = (i == 0u) ? 0x00010000u : 0x00020000u;
        status = Cs35l43WriteLocked(dev, addr, CS35L43_REG_DACPCM1_INPUT, rx_src);
        if (!NT_SUCCESS(status)) goto fail;
        status = Cs35l43WriteLocked(dev, addr, CS35L43_REG_ASP_ENABLES1, rx_en);
        if (!NT_SUCCESS(status)) goto fail;

        /* 4. Conservative safe hardware gain (10 dB analog, 0 dB / -1 dB digital; no Halo speaker protection) */
        ULONG cur_gain = 0, cur_ctrl = 0;
        status = Cs35l43ReadLocked(dev, addr, CS35L43_REG_AMP_GAIN, &cur_gain);
        if (!NT_SUCCESS(status)) goto fail;
        status = Cs35l43WriteLocked(dev, addr, CS35L43_REG_AMP_GAIN, DadaCs35l43EncodeAmpGain(cur_gain, DADA_CS35L43_SAFE_AMP_GAIN_DB));
        if (!NT_SUCCESS(status)) goto fail;

        status = Cs35l43ReadLocked(dev, addr, CS35L43_REG_AMP_CTRL, &cur_ctrl);
        if (!NT_SUCCESS(status)) goto fail;
        status = Cs35l43WriteLocked(dev, addr, CS35L43_REG_AMP_CTRL, DadaCs35l43EncodeAmpCtrl(cur_ctrl, i == 0u ? 0 : -4));
        if (!NT_SUCCESS(status)) goto fail;
    }

    /* Allow PLL to lock on active 1.536 MHz BCLK before enabling boost & Class-D stage */
    DadaSleepMs(5);

    for (ULONG i = 0; i < 2u; i++) {
        UCHAR addr = kAmpAddrs[i];
        (VOID)Cs35l43WriteLocked(dev, addr, CS35L43_REG_ERROR_RELEASE, 0u);
        (VOID)Cs35l43ReadLocked(dev, addr, CS35L43_REG_IRQ1_STS_2, &dev->AmpStatus2[i]);
        status = Cs35l43UpdateBitsLocked(dev, addr, CS35L43_REG_BLOCK_ENABLES, 0x00000031u, (2u << 4) | 1u);
        if (!NT_SUCCESS(status)) goto fail;
        status = Cs35l43WriteLocked(dev, addr, CS35L43_REG_GLOBAL_ENABLES, 1u);
        if (!NT_SUCCESS(status)) goto fail;
    }

    dev->AmpsActive = TRUE;
    KeReleaseMutex(&dev->I2cLock, FALSE);
    return STATUS_SUCCESS;

fail:
    for (ULONG i = 0; i < 2u; i++) {
        (VOID)Cs35l43WriteLocked(dev, kAmpAddrs[i], CS35L43_REG_GLOBAL_ENABLES, 0u);
        (VOID)Cs35l43WriteLocked(dev, kAmpAddrs[i], CS35L43_REG_BLOCK_ENABLES, 0u);
    }
    dev->AmpsActive = FALSE;
    KeReleaseMutex(&dev->I2cLock, FALSE);
    return status;
}

/* Mute CS35L43 BEFORE stopping AudioReach I2S graph or releasing BCLK to prevent pop/fault latch. */
VOID DadaCs35l43MuteStream(PDADA_AUDIO_DEV dev) {
    KeWaitForSingleObject(&dev->I2cLock, Executive, KernelMode, FALSE, NULL);
    if (dev->AmpsActive && dev->Se) {
        for (ULONG i = 0; i < 2u; i++) {
            UCHAR addr = kAmpAddrs[i];
            (VOID)Cs35l43WriteLocked(dev, addr, CS35L43_REG_GLOBAL_ENABLES, 0u);
            (VOID)Cs35l43WriteLocked(dev, addr, CS35L43_REG_BLOCK_ENABLES, 0u);
            (VOID)Cs35l43WriteLocked(dev, addr, CS35L43_REG_ASP_ENABLES1, 0u);
        }
        DadaSleepMs(5);
        dev->AmpsActive = FALSE;
    }
    KeReleaseMutex(&dev->I2cLock, FALSE);
}

VOID DadaI2cAndAmpsTeardown(PDADA_AUDIO_DEV dev) {
    DadaCs35l43MuteStream(dev);
    DadaMi2sPinsConfigure(dev, FALSE);

    KeWaitForSingleObject(&dev->I2cLock, Executive, KernelMode, FALSE, NULL);
    if (dev->Tlmm) {
        if (dev->RstPinsSaved) {
            for (ULONG i = 0; i < 2u; i++) {
                PUCHAR pin = DadaTlmmPin(dev, kAmpResetPins[i]);
                DadaMmioWrite32(pin, 4, 0u);
            }
            KeMemoryBarrier();
            DadaSleepMs(2);
            for (ULONG i = 0; i < 2u; i++) {
                PUCHAR pin = DadaTlmmPin(dev, kAmpResetPins[i]);
                DadaMmioWrite32(pin, 4, dev->SavedRstOut[i]);
                DadaMmioWrite32(pin, 0, dev->SavedRstCtl[i]);
            }
            dev->RstPinsSaved = FALSE;
        }
        if (dev->IrqPinsSaved) {
            for (ULONG i = 0; i < 2u; i++) {
                DadaMmioWrite32(DadaTlmmPin(dev, kAmpIrqPins[i]), 0, dev->SavedIrqCtl[i]);
            }
            dev->IrqPinsSaved = FALSE;
        }
        if (dev->I2cPinsSaved) {
            for (ULONG i = 0; i < 2u; i++) {
                DadaMmioWrite32(DadaTlmmPin(dev, DADA_GPIO_I2C_SDA + i), 0, dev->SavedI2cCtl[i]);
            }
            dev->I2cPinsSaved = FALSE;
        }
        KeMemoryBarrier();
    }
    dev->AmpsProbed = FALSE;
    RestoreI2cHubClocks(dev);
    KeReleaseMutex(&dev->I2cLock, FALSE);
}

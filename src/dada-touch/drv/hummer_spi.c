#include "hummer_spi.h"
#include "entry_trace.h"
#include "../../platform/lock.h"

#define HSP_C_CONFIG            0x00u
#define HSP_C_R_LENGTH          0x04u
#define HSP_C_RING_BASE_LSB     0x08u
#define HSP_C_RING_BASE_MSB     0x0Cu
#define HSP_C_RING_RP_LSB       0x10u
#define HSP_C_RING_RP_MSB       0x14u
#define HSP_C_RING_INT_MOD      0x20u
#define HSP_C_RING_MSI_LSB      0x28u
#define HSP_C_RING_MSI_MSB      0x2Cu
#define HSP_C_RING_RP_UPD_LSB   0x30u
#define HSP_C_RING_RP_UPD_MSB   0x34u

#define HSP_C0_EL_SIZE(sz)      ((ULONG)(sz) << 24)
#define HSP_C0_CHSTATE(v)       (((v) >> 20) & 0xFu)
#define HSP_C0_CHSTATE_MASK     0x00F00000u
#define HSP_C0_DIR_OUT          0x8u
#define HSP_C0_PROTO_GPI        0x2u
#define HSP_C0_SE_PROTO_SPI     0x1u
#define HSP_EV_C0_INTTYPE_IRQ   (1u << 16)
#define HSP_EV_C0_CHTYPE_GPI_EV 0x2u

#define HSP_ST_ERROR            0xFu

#define HSP_CH_ALLOCATE         0u
#define HSP_CH_START            1u
#define HSP_CH_STOP             2u
#define HSP_CH_RESET            9u
#define HSP_CH_DE_ALLOC         10u
#define HSP_EV_CHID             2u
#define HSP_EV_RESET            9u
#define HSP_EV_DE_ALLOC         10u

#define HSP_TRE_TYPE_DMA        0x10u
#define HSP_TRE_TYPE_GO         0x20u
#define HSP_TRE_TYPE_CONFIG0    0x22u
#define HSP_TRE_CHAIN           0x1u
#define HSP_TRE_IEOT            (1u << 9)
#define HSP_TRE_LINK            (1u << 11)
#define HSP_TRE_TYPE_SHIFT      16u

#define HSP_SPI_CMD_DUPLEX      3u

#define HSP_EV_XFER_COMPLETE    0x22u
#define HSP_TCE_SUCCESS         1u
#define HSP_TCE_EOT             2u
#define HSP_TCE_EOB             4u

#define HSP_EE_OFF              0x24000u

#define HSP_CH_CNTXT(n, k)      (0x20000u + 0x4000u * (n) + 0x80u * (k))
#define HSP_CH_QOS(n, k)        (0x2005Cu + 0x4000u * (n) + 0x80u * (k))
#define HSP_CH_SCRATCH(n, k)    (0x20060u + 0x4000u * (n) + 0x80u * (k))
#define HSP_CH_DB(n, k)         (0x22000u + 0x4000u * (n) + 0x8u * (k))
#define HSP_CH_CMD(n)           (0x23008u + 0x4000u * (n))
#define HSP_EE_STATUS(n)        (0x23000u + 0x4000u * (n))
#define HSP_EV_CNTXT(n)         (0x21000u + 0x4000u * (n))
#define HSP_EV_DB(n)            (0x22100u + 0x4000u * (n))
#define HSP_EV_CMD(n)           (0x23010u + 0x4000u * (n))
#define HSP_TYPE_IRQ_MSK(n)     (0x23088u + 0x4000u * (n))
#define HSP_SRC_CH_IRQ(n)       (0x23090u + 0x4000u * (n))
#define HSP_SRC_EV_CH_IRQ(n)    (0x23094u + 0x4000u * (n))
#define HSP_SRC_CH_IRQ_CLR(n)   (0x230A0u + 0x4000u * (n))
#define HSP_SRC_EV_CH_IRQ_CLR(n)(0x230A4u + 0x4000u * (n))
#define HSP_GLOB_IRQ_EN(n)      (0x23108u + 0x4000u * (n))
#define HSP_GPII_IRQ_EN(n)      (0x23120u + 0x4000u * (n))
#define HSP_ERRL(n)             (0x23200u + 0x4000u * (n))
#define HSP_SRC_CH_IRQ_MSK(n)   (0x23098u + 0x4000u * (n))
#define HSP_SRC_EV_IRQ_MSK(n)   (0x2309Cu + 0x4000u * (n))
#define HSP_SRC_IEOB_MSK(n)     (0x230B8u + 0x4000u * (n))
#define HSP_SRC_IEOB_IRQ_CLR(n) (0x230C0u + 0x4000u * (n))

#define HSP_SE_M_IRQ_EN         0x614u
#define HSP_SE_M_IRQ_CLEAR      0x618u
#define HSP_SE_S_IRQ_CLEAR      0x648u
#define HSP_SE_FORCE_DEFAULT    0x020u
#define HSP_SE_OUTPUT_CTRL      0x024u
#define HSP_SE_CGC_CTRL         0x028u
#define HSP_SE_M_CFG_0644       0x644u
#define HSP_SE_WRAP_0E30        0xE30u
#define HSP_SE_DMA_TX_IRQ_CLR   0xC44u
#define HSP_SE_DMA_RX_IRQ_CLR   0xD44u
#define HSP_SE_GENI_DMA_MODE_EN 0x258u
#define HSP_SE_GSI_EVENT_EN     0xE18u
#define HSP_SE_IRQ_EN           0xE1Cu
#define HSP_SE_M_CMD_DONE       (1u << 0)
#define HSP_SE_M_TX_FIFO_WM     (1u << 30)
#define HSP_SE_M_RX_FIFO_WM     (1u << 26)
#define HSP_SE_M_RX_FIFO_LAST   (1u << 27)

#define HSP_POLL_TRIES          1000u
#define HSP_XFER_TRIES          150u

#define HSP_TLMM_STRIDE         0x1000u
#define HSP_OE_BIT              9u
#define HSP_GCC_GPLL0_ENABLE    0x52020u
#define HSP_VOTE_CORE_2X        (1u << 18)
#define HSP_VOTE_CORE           (1u << 19)
#define HSP_VOTE_M_AHB          (1u << 20)
#define HSP_VOTE_S_AHB          (1u << 21)
#define HSP_VOTE_S2             (1u << 24)
#define HSP_VOTE_ALL            (HSP_VOTE_CORE_2X | HSP_VOTE_CORE | HSP_VOTE_M_AHB | HSP_VOTE_S_AHB | HSP_VOTE_S2)

#define HSP_HALT_CORE_2X        0x2315Cu
#define HSP_HALT_S2             0x1827Cu
#define HSP_CBCR_CLK_OFF        (1u << 31)

#define HSP_SMMU_IDR0           0x020u
#define HSP_SMMU_SMR(i)         (0x800u + 4u * (i))
#define HSP_SMMU_S2CR(i)        (0xC00u + 4u * (i))
#define HSP_SMMU_SMR_VALID      0x80000000u
#define HSP_SMMU_TYPE_MASK      (3u << 16)
#define HSP_SMMU_TYPE_BYPASS    (1u << 16)
#define HSP_SMMU_ALLOC_LIMIT    128u
#define HSP_GPI_STREAM_ID       0xB6u
#define HSP_QUP_STREAM_ID       0xA3u
#define HSP_UFS_STREAM_ID       0x60u

static
__declspec(noinline)
ULONG
HspRd (
    _In_ PUCHAR Base,
    _In_ ULONG  Offset
    )
{
    return READ_REGISTER_ULONG ((PULONG)(Base + Offset));
}

static
__declspec(noinline)
VOID
HspWr (
    _In_ PUCHAR Base,
    _In_ ULONG  Offset,
    _In_ ULONG  Value
    )
{
    WRITE_REGISTER_ULONG ((PULONG)(Base + Offset), Value);
    KeMemoryBarrier ();
}

static
PUCHAR
HspGpiAt (
    _In_ PHSP_CTX Ctx,
    _In_ ULONG    Offset
    )
{
    return Ctx->Gpi + (Offset - HSP_EE_OFF);
}

static
ULONG
HspGpiRd (
    _In_ PHSP_CTX Ctx,
    _In_ ULONG    Offset
    )
{
    return HspRd (HspGpiAt (Ctx, Offset), 0);
}

static
VOID
HspGpiWr (
    _In_ PHSP_CTX Ctx,
    _In_ ULONG    Offset,
    _In_ ULONG    Value
    )
{
    HspWr (HspGpiAt (Ctx, Offset), 0, Value);
}

static
ULONG
HspSeRd (
    _In_ PHSP_CTX Ctx,
    _In_ ULONG    Offset
    )
{
    return HspRd (Ctx->Se, Offset);
}

static
VOID
HspSeWr (
    _In_ PHSP_CTX Ctx,
    _In_ ULONG    Offset,
    _In_ ULONG    Value
    )
{
    HspWr (Ctx->Se, Offset, Value);
}

static
VOID
HspWaitUs (
    _In_ ULONG Microseconds
    )
{

    if (Microseconds > 2000) {
        Microseconds = 2000;
    }
    KeStallExecutionProcessor (Microseconds);
}

static
NTSTATUS
HspCmdWait (
    _In_ PHSP_CTX Ctx,
    _In_ ULONG    Cntxt,
    _In_ ULONG    Want
    )
{
    ULONG Index;
    ULONG State;

    for (Index = 0; Index < HSP_POLL_TRIES; Index++) {
        ULONG Value = HspGpiRd (Ctx, Cntxt + HSP_C_CONFIG);
        if (Value == MAXULONG) {
            Ctx->CommandUncertain = TRUE;
            return STATUS_IO_DEVICE_ERROR;
        }
        State = HSP_C0_CHSTATE(Value);
        if (State == Want) {
            return STATUS_SUCCESS;
        }
        if (State == HSP_ST_ERROR) {
            return STATUS_IO_DEVICE_ERROR;
        }
        HspWaitUs (100);
    }
    Ctx->CommandUncertain = TRUE;
    return STATUS_IO_TIMEOUT;
}

static
VOID
HspChanCmd (
    _In_ PHSP_CTX Ctx,
    _In_ ULONG    Channel,
    _In_ ULONG    Opcode
    )
{
    HspGpiWr (Ctx, HSP_CH_CMD (Ctx->Gpii), (Opcode << 24) | (Channel & 0xFFu));
}

static
VOID
HspProgramChan (
    _In_ PHSP_CTX Ctx,
    _In_ ULONG    Channel,
    _In_ BOOLEAN  DirOut,
    _In_ ULONGLONG RingPhys,
    _In_ ULONG    RingLen
    )
{
    ULONG Base = HSP_CH_CNTXT (Ctx->Gpii, Channel);
    ULONG Keep = HspGpiRd (Ctx, Base + HSP_C_CONFIG) & HSP_C0_CHSTATE_MASK;

    HspGpiWr (Ctx, Base + HSP_C_CONFIG,
              Keep | HSP_C0_EL_SIZE (HSP_TRE_BYTES) | (DirOut ? HSP_C0_DIR_OUT : 0u) | HSP_C0_PROTO_GPI);
    HspGpiWr (Ctx, Base + HSP_C_R_LENGTH, RingLen);
    HspGpiWr (Ctx, Base + HSP_C_RING_BASE_LSB, (ULONG)RingPhys);
    HspGpiWr (Ctx, Base + HSP_C_RING_BASE_MSB, (ULONG)(RingPhys >> 32));
    HspGpiWr (Ctx, HSP_CH_DB (Ctx->Gpii, Channel) + (HSP_C_RING_RP_MSB - HSP_C_RING_RP_LSB), (ULONG)(RingPhys >> 32));
    HspGpiWr (Ctx, HSP_CH_SCRATCH (Ctx->Gpii, Channel),
              ((ULONG)(Channel ? 0u : 1u) << 16) | (HSP_C0_SE_PROTO_SPI << 4) | 2u);
    HspGpiWr (Ctx, HSP_CH_SCRATCH (Ctx->Gpii, Channel) + 0x4u, 0);
    HspGpiWr (Ctx, HSP_CH_SCRATCH (Ctx->Gpii, Channel) + 0x8u, 0);
    HspGpiWr (Ctx, HSP_CH_SCRATCH (Ctx->Gpii, Channel) + 0xCu, 0);
    HspGpiWr (Ctx, HSP_CH_QOS (Ctx->Gpii, Channel), 1);
}

static
VOID
HspProgramEv (
    _In_ PHSP_CTX Ctx
    )
{
    ULONG Base = HSP_EV_CNTXT (Ctx->Gpii);

    HspGpiWr (Ctx, Base + HSP_C_CONFIG,
              HSP_C0_EL_SIZE (HSP_TRE_BYTES) | HSP_EV_C0_INTTYPE_IRQ | HSP_EV_C0_CHTYPE_GPI_EV);
    HspGpiWr (Ctx, Base + HSP_C_R_LENGTH, HSP_EV_BYTES);
    HspGpiWr (Ctx, Base + HSP_C_RING_BASE_LSB, (ULONG)Ctx->EvPhys.QuadPart);
    HspGpiWr (Ctx, Base + HSP_C_RING_BASE_MSB, (ULONG)((ULONGLONG)Ctx->EvPhys.QuadPart >> 32));
    HspGpiWr (Ctx, HSP_EV_DB (Ctx->Gpii) + (HSP_C_RING_RP_MSB - HSP_C_RING_RP_LSB), (ULONG)((ULONGLONG)Ctx->EvPhys.QuadPart >> 32));
    HspGpiWr (Ctx, Base + HSP_C_RING_INT_MOD, 0);
    HspGpiWr (Ctx, Base + HSP_C_RING_MSI_LSB, 0);
    HspGpiWr (Ctx, Base + HSP_C_RING_MSI_MSB, 0);
    HspGpiWr (Ctx, Base + HSP_C_RING_RP_UPD_LSB, 0);
    HspGpiWr (Ctx, Base + HSP_C_RING_RP_UPD_MSB, 0);
}

static
VOID
HspSeGpiMode (
    _In_ PHSP_CTX Ctx
    )
{
    ULONG Value;

    HspSeWr (Ctx, HSP_SE_GSI_EVENT_EN, 0);
    HspSeWr (Ctx, HSP_SE_M_IRQ_CLEAR, 0xFFFFFFFFu);
    HspSeWr (Ctx, HSP_SE_S_IRQ_CLEAR, 0xFFFFFFFFu);
    HspSeWr (Ctx, HSP_SE_DMA_TX_IRQ_CLR, 0xFFFFFFFFu);
    HspSeWr (Ctx, HSP_SE_DMA_RX_IRQ_CLR, 0xFFFFFFFFu);
    HspSeWr (Ctx, HSP_SE_CGC_CTRL, HspSeRd (Ctx, HSP_SE_CGC_CTRL) | 0x7Fu);
    HspSeWr (Ctx, HSP_SE_WRAP_0E30, HspSeRd (Ctx, HSP_SE_WRAP_0E30) | 0xFu);
    HspSeWr (Ctx, HSP_SE_OUTPUT_CTRL, 0x7Fu);
    HspSeWr (Ctx, HSP_SE_FORCE_DEFAULT, 1u);
    HspSeWr (Ctx, HSP_SE_IRQ_EN, 0);
    Value = HspSeRd (Ctx, HSP_SE_M_IRQ_EN);
    Value &= ~(HSP_SE_M_CMD_DONE | HSP_SE_M_TX_FIFO_WM | HSP_SE_M_RX_FIFO_WM | HSP_SE_M_RX_FIFO_LAST);
    HspSeWr (Ctx, HSP_SE_M_IRQ_EN, Value);
    HspSeWr (Ctx, HSP_SE_M_CFG_0644, HspSeRd (Ctx, HSP_SE_M_CFG_0644) & ~1u);
    HspSeWr (Ctx, HSP_SE_GENI_DMA_MODE_EN, HspSeRd (Ctx, HSP_SE_GENI_DMA_MODE_EN) | 1u);
    HspSeWr (Ctx, HSP_SE_GSI_EVENT_EN, HspSeRd (Ctx, HSP_SE_GSI_EVENT_EN) | 0xFu);

}

/* Dada: QUPv3 wrapper 1 SE2. Parent configuration is read, not replaced. */
NTSTATUS HspClocksOn(PHSP_CTX Ctx)
{
    ULONG cfg = HspRd(Ctx->Gcc, 0x188C4), source = (cfg >> 8) & 7u;
    ULONGLONG parent, rate;
    if (cfg == MAXULONG || Ctx->ClocksSaved) return STATUS_INVALID_DEVICE_STATE;
    /* SM8750 parent_map_5: TCXO=0, GPLL0 main=1, GPLL0 even=6. */
    if (source == 0) parent = 19200000;
    else if (source == 1) parent = 600000000;
    else if (source == 6) parent = 300000000;
    else return STATUS_NOT_SUPPORTED;
    /* HID divider 0 is bypass, rather than a divide-by-one-half. */
    rate = (cfg & 31u) ? parent * 2 / ((cfg & 31u) + 1u) : parent;
    if (((cfg >> 12) & 3u) != 0) {
        ULONG m = HspRd(Ctx->Gcc, 0x188C8) & 0xffffu;
        ULONG n = (~HspRd(Ctx->Gcc, 0x188CC) & 0xffffu) + m;
        if (!m || !n) return STATUS_DEVICE_CONFIGURATION_ERROR;
        rate = rate * m / n;
    }
    rate /= (HspRd(Ctx->Gcc, 0x1828C) & 15u) + 1u;
    if (!rate || rate > 600000000) return STATUS_DEVICE_CONFIGURATION_ERROR;
    Ctx->ClockRate = (ULONG)rate;
    Ctx->ClockDivider = (ULONG)((rate + 15000000 - 1) / 15000000);
    if (!Ctx->ClockDivider || Ctx->ClockDivider > 4095) return STATUS_DEVICE_CONFIGURATION_ERROR;
    {
        PLATFORM_LOCK_GUARD guard = {0};
        NTSTATUS lockStatus = PlatformGccVoteLockAcquire(&guard);
        if (!NT_SUCCESS(lockStatus)) return lockStatus;
        ULONG old = HspRd(Ctx->Gcc, 0x52008), old2 = HspRd(Ctx->Gcc, 0x52010);
        if (old == MAXULONG || old2 == MAXULONG) {
            PlatformLockRelease(&guard);
            return STATUS_IO_DEVICE_ERROR;
        }
        Ctx->ChangedVotes[0] = HSP_VOTE_ALL & ~old;
        Ctx->ChangedVotes[1] = (1u << 29) & ~old2;
        Ctx->ClocksSaved = TRUE;
        HspWr(Ctx->Gcc, 0x52008, old | HSP_VOTE_ALL);
        HspWr(Ctx->Gcc, 0x52010, old2 | (1u << 29));
        BOOLEAN ok = ((HspRd(Ctx->Gcc, 0x52008) & HSP_VOTE_ALL) == HSP_VOTE_ALL) &&
                     ((HspRd(Ctx->Gcc, 0x52010) & (1u << 29)) != 0);
        PlatformLockRelease(&guard);
        if (!ok) return STATUS_IO_DEVICE_ERROR;
    }
    const ULONG halt[] = {0x2315C, 0x23148, 0x23140, 0x23144, 0x1827C, 0x188BC};
    for (ULONG h = 0; h < RTL_NUMBER_OF(halt); h++) {
        ULONG retry;
        for (retry = 0; retry < 200; retry++) {
            if (!(HspRd(Ctx->Gcc, halt[h]) & HSP_CBCR_CLK_OFF)) break;
            HspWaitUs(100);
        }
        if (retry == 200) return STATUS_IO_TIMEOUT;
    }
    return STATUS_SUCCESS;
}

NTSTATUS HspResetAndConfigurePins(PHSP_CTX Ctx, PUCHAR Pins, PUCHAR Reset)
{
    if (!Ctx || !Pins || !Reset || Ctx->PinsSaved) return STATUS_INVALID_PARAMETER;
    Ctx->Pins = Pins; Ctx->Reset = Reset;
    for (ULONG pin = 0; pin < 4; pin++) Ctx->SavedPins[pin] = HspRd(Pins, pin * HSP_TLMM_STRIDE);
    Ctx->SavedPins[4] = HspRd(Reset, 0); Ctx->SavedPins[5] = HspRd(Reset, HSP_TLMM_STRIDE);
    Ctx->SavedResetData = HspRd(Reset, 4); Ctx->PinsSaved = TRUE;
    /* GPIO40..43: function 1, 6mA, pull-down; RESET161 and IRQ162: GPIO. */
    for (ULONG pin = 0; pin < 4; pin++) {
        HspWr(Pins, pin * HSP_TLMM_STRIDE, (Ctx->SavedPins[pin] & ~0x3ffu) | 0x85u);
        if ((HspRd(Pins, pin * HSP_TLMM_STRIDE) & 0x3ffu) != 0x85u) return STATUS_IO_DEVICE_ERROR;
    }
    HspWr(Reset, HSP_TLMM_STRIDE, Ctx->SavedPins[5] & ~0x3ffu);
    HspWr(Reset, 4, Ctx->SavedResetData & ~2u);
    HspWr(Reset, 0, (Ctx->SavedPins[4] & ~0x3ffu) | (1u << HSP_OE_BIT));
    LARGE_INTEGER delay; delay.QuadPart = -100000;
    KeDelayExecutionThread(KernelMode, FALSE, &delay);
    HspWr(Reset, 4, (Ctx->SavedResetData & ~2u) | 2u);
    delay.QuadPart = -2000000; KeDelayExecutionThread(KernelMode, FALSE, &delay);
    return (HspRd(Reset, 4) & 2u) && !(HspRd(Reset, HSP_TLMM_STRIDE) & 0x3ffu) ? STATUS_SUCCESS : STATUS_IO_DEVICE_ERROR;
}

VOID HspRestoreBoard(PHSP_CTX Ctx)
{
    if (Ctx->PinsSaved) {
        HspWr(Ctx->Reset, 4, Ctx->SavedResetData);
        HspWr(Ctx->Reset, 0, Ctx->SavedPins[4]);
        HspWr(Ctx->Reset, HSP_TLMM_STRIDE, Ctx->SavedPins[5]);
        for (ULONG pin = 0; pin < 4; pin++) HspWr(Ctx->Pins, pin * HSP_TLMM_STRIDE, Ctx->SavedPins[pin]);
        Ctx->PinsSaved = FALSE;
    }
    if (Ctx->ClocksSaved) {
        PLATFORM_LOCK_GUARD guard = {0};
        BOOLEAN locked = NT_SUCCESS(PlatformGccVoteLockAcquire(&guard));
        HspWr(Ctx->Gcc, 0x52008, HspRd(Ctx->Gcc, 0x52008) & ~Ctx->ChangedVotes[0]);
        HspWr(Ctx->Gcc, 0x52010, HspRd(Ctx->Gcc, 0x52010) & ~Ctx->ChangedVotes[1]);
        if (locked) PlatformLockRelease(&guard);
        Ctx->ClocksSaved = FALSE;
    }
}

static uint32_t smmu_read(void *cookie, uint32_t offset)
{
    PHSP_CTX ctx = cookie;
    DadaTrace(100, offset);
    ULONG value = offset < 0x1000 ? HspRd(ctx->Smmu, offset) : HspRd(ctx->SmmuContext, offset - 0x1000);
    DadaTrace(101, value);
    return value;
}

static void smmu_write(void *cookie, uint32_t offset, uint32_t value)
{
    PHSP_CTX ctx = cookie;
    DadaTrace(102, offset); DadaTrace(103, value);
    HspWr(ctx->Smmu, offset, value);
    DadaTrace(104, STATUS_SUCCESS);
}

static NTSTATUS HspConfigureSmmuLocked(PHSP_CTX Ctx)
{
    ULONG Stream[2] = {HSP_GPI_STREAM_ID, HSP_QUP_STREAM_ID};
    ULONG Needed = 0;
    if (!Ctx || !Ctx->Smmu || !Ctx->SmmuContext || Ctx->SmmuReady) return STATUS_INVALID_DEVICE_STATE;
    DssRead(&Ctx->SmmuSnapshot, Ctx, smmu_read, 0x100000);
    if (Ctx->SmmuSnapshot.dma_guard_reason) return STATUS_DEVICE_CONFIGURATION_ERROR;
    ULONG UfsS2cr = Ctx->SmmuSnapshot.stream[0].s2cr;
    Ctx->SmmuAppliedS2cr = UfsS2cr;
    for (ULONG index = 0; index < 2; index++) {
        DSS_STREAM *t = &Ctx->SmmuSnapshot.stream[index + 1];
        Ctx->SmmuSlot[index] = t->matches ? t->slot : Ctx->SmmuSnapshot.first_free[Needed++];
    }
    /* Verify the established route still matches the snapshot before writing
     * only previously invalid GPI/QUP slots. UFS and context banks stay intact. */
    if (smmu_read(Ctx, HSP_SMMU_S2CR(Ctx->SmmuSnapshot.stream[0].slot)) != UfsS2cr)
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    if (Ctx->SmmuSnapshot.stream[0].dma_path == 2) {
        ULONG cbar = (1u << ((Ctx->SmmuSnapshot.idr1 & 0x80000000u) ? 16 : 12)) + (UfsS2cr & 255u) * 4u;
        /* Recheck both translation stages immediately before publishing our
         * stream matches. Read-only context registers are never changed. */
        if ((smmu_read(Ctx, Ctx->SmmuSnapshot.stream[0].cb_offset) & 1u) ||
            ((smmu_read(Ctx, cbar) >> 16) & 3u) != 1) return STATUS_DEVICE_CONFIGURATION_ERROR;
    }
    for (ULONG index = 0; index < 2; index++) {
        if (Ctx->SmmuSnapshot.stream[index + 1].matches) continue;
        ULONG slot = Ctx->SmmuSlot[index];
        if (slot >= 128) goto rollback;
        Ctx->SmmuSavedSmr[index] = smmu_read(Ctx, HSP_SMMU_SMR(slot));
        Ctx->SmmuSavedS2cr[index] = smmu_read(Ctx, HSP_SMMU_S2CR(slot));
        if ((Ctx->SmmuSavedSmr[index] & HSP_SMMU_SMR_VALID) || Ctx->SmmuSavedS2cr[index] == MAXULONG) goto rollback;
        Ctx->SmmuChanged[index] = TRUE;
        smmu_write(Ctx, HSP_SMMU_S2CR(slot), UfsS2cr);
        if (smmu_read(Ctx, HSP_SMMU_S2CR(slot)) != UfsS2cr) goto rollback;
        smmu_write(Ctx, HSP_SMMU_SMR(slot), HSP_SMMU_SMR_VALID | Stream[index]);
        if (smmu_read(Ctx, HSP_SMMU_SMR(slot)) != (HSP_SMMU_SMR_VALID | Stream[index])) goto rollback;
    }
    Ctx->SmmuReady = TRUE;
    return STATUS_SUCCESS;
rollback:
    for (ULONG index = 2; index > 0; index--) {
        ULONG item = index - 1, slot = Ctx->SmmuSlot[item];
        if (!Ctx->SmmuChanged[item]) continue;
        smmu_write(Ctx, HSP_SMMU_SMR(slot), Ctx->SmmuSavedSmr[item]);
        if (smmu_read(Ctx, HSP_SMMU_SMR(slot)) != Ctx->SmmuSavedSmr[item]) { Ctx->Faulted = TRUE; return STATUS_IO_DEVICE_ERROR; }
        int restored = DssRestoreControl(Ctx, smmu_read, smmu_write, HSP_SMMU_S2CR(slot),
                                         Ctx->SmmuSavedS2cr[item], Ctx->SmmuSnapshot.idr1 & 255u);
        DadaTrace(121, (ULONG)restored);
        if (restored < 0) { Ctx->Faulted = TRUE; return STATUS_IO_DEVICE_ERROR; }
        Ctx->SmmuChanged[item] = FALSE;
    }
    return STATUS_IO_DEVICE_ERROR;
}

NTSTATUS HspConfigureSmmu(PHSP_CTX Ctx)
{
    PLATFORM_LOCK_GUARD guard = {0}; NTSTATUS status = PlatformLockAcquire(&guard, TRUE);
    if (status == STATUS_SUCCESS) {
        __try { status = HspConfigureSmmuLocked(Ctx); }
        __finally { NTSTATUS released = PlatformLockRelease(&guard); if (NT_SUCCESS(status)) status = released; }
    }
    Ctx->SmmuSnapshot.status = (ULONG)status;
    return status;
}

static NTSTATUS HspRestoreSmmu(PHSP_CTX Ctx)
{
    if (!Ctx->SmmuChanged[0] && !Ctx->SmmuChanged[1]) { Ctx->SmmuReady = FALSE; return STATUS_SUCCESS; }
    PLATFORM_LOCK_GUARD guard = {0}; NTSTATUS status = PlatformLockAcquire(&guard, TRUE);
    if (status != STATUS_SUCCESS) return status;
    __try {
        ULONG stream[2] = {HSP_GPI_STREAM_ID, HSP_QUP_STREAM_ID};
        for (ULONG index = 2; index > 0; index--) {
            ULONG item = index - 1, slot = Ctx->SmmuSlot[item];
            if (!Ctx->SmmuChanged[item]) continue;
            if (smmu_read(Ctx, HSP_SMMU_SMR(slot)) != (HSP_SMMU_SMR_VALID | stream[item]) ||
                smmu_read(Ctx, HSP_SMMU_S2CR(slot)) != Ctx->SmmuAppliedS2cr) { status = STATUS_DEVICE_BUSY; break; }
            DadaTrace(120, (item << 16) | slot);
            /* DMA is stopped. Disable our match before restoring its routing. */
            smmu_write(Ctx, HSP_SMMU_SMR(slot), Ctx->SmmuSavedSmr[item]);
            if (smmu_read(Ctx, HSP_SMMU_SMR(slot)) != Ctx->SmmuSavedSmr[item]) { status = STATUS_IO_DEVICE_ERROR; break; }
            int restored = DssRestoreControl(Ctx, smmu_read, smmu_write, HSP_SMMU_S2CR(slot),
                                             Ctx->SmmuSavedS2cr[item], Ctx->SmmuSnapshot.idr1 & 255u);
            DadaTrace(121, (ULONG)restored);
            if (restored < 0) { status = STATUS_IO_DEVICE_ERROR; break; }
            Ctx->SmmuChanged[item] = FALSE;
        }
        if (NT_SUCCESS(status)) Ctx->SmmuReady = FALSE;
    }
    __finally { NTSTATUS released = PlatformLockRelease(&guard); if (NT_SUCCESS(status)) status = released; }
    return status;
}

static
VOID
HspWriteTre (
    _In_ PUCHAR Tre,
    _In_ ULONG  Type,
    _In_ ULONG  Flags,
    _In_ ULONG  Length,
    _In_ ULONG  Address,
    _In_ ULONG  Aux
    )
{
    PULONG Words = (PULONG)Tre;

    Words[0] = Address;
    Words[1] = Aux;
    Words[2] = Length;
    Words[3] = (Type << HSP_TRE_TYPE_SHIFT) | Flags;
}

static ULONG HspObserveGpi(PHSP_CTX Ctx, ULONG offset)
{
    DadaTrace(110, offset);
    ULONG value = HspGpiRd(Ctx, offset);
    DadaTrace(111, value);
    return value;
}

static NTSTATUS HspCommand(PHSP_CTX Ctx, BOOLEAN Event, ULONG Channel, ULONG Opcode, ULONG Want)
{
    ULONG Source = Event ? HSP_SRC_EV_CH_IRQ(Ctx->Gpii) : HSP_SRC_CH_IRQ(Ctx->Gpii);
    ULONG Bit = Event ? 1u : 1u << Channel;
    DadaTrace(112, (Event ? 0x80000000u : 0) | (Ctx->Gpii << 16) | (Channel << 12) | (Opcode << 4) | Want);
    HspGpiWr(Ctx, Event ? HSP_SRC_EV_CH_IRQ_CLR(Ctx->Gpii) : HSP_SRC_CH_IRQ_CLR(Ctx->Gpii), Bit);
    if (Event) HspGpiWr(Ctx, HSP_EV_CMD(Ctx->Gpii), (Opcode << 24) | HSP_EV_CHID);
    else HspChanCmd(Ctx, Channel, Opcode);
    NTSTATUS status = STATUS_IO_TIMEOUT;
    if (Opcode == HSP_CH_DE_ALLOC) {
        for (ULONG index = 0; index < HSP_POLL_TRIES; index++) {
            ULONG value = HspGpiRd(Ctx, Source);
            if (value != MAXULONG && (value & Bit)) { status = STATUS_SUCCESS; break; }
            HspWaitUs(100);
        }
        if (!NT_SUCCESS(status)) Ctx->CommandUncertain = TRUE;
    } else status = HspCmdWait(Ctx, Event ? HSP_EV_CNTXT(Ctx->Gpii) : HSP_CH_CNTXT(Ctx->Gpii, Channel), Want);
    (VOID)HspObserveGpi(Ctx, Event ? HSP_EV_CNTXT(Ctx->Gpii) : HSP_CH_CNTXT(Ctx->Gpii, Channel));
    DadaTrace(113, status);
    return status;
}

static
VOID
HspMasks(PHSP_CTX Ctx, BOOLEAN Restore)
{
    ULONG Offsets[6] = { HSP_TYPE_IRQ_MSK(Ctx->Gpii), HSP_SRC_CH_IRQ_MSK(Ctx->Gpii),
        HSP_SRC_EV_IRQ_MSK(Ctx->Gpii), HSP_SRC_IEOB_MSK(Ctx->Gpii),
        HSP_GLOB_IRQ_EN(Ctx->Gpii), HSP_GPII_IRQ_EN(Ctx->Gpii) };
    ULONG Index;
    ULONG Values[6] = { 0, 3, 1, 1, 0, 0 };

    if (!Restore) {
        for (Index = 0; Index < 6; Index++) {
            Ctx->SavedMasks[Index] = HspGpiRd(Ctx, Offsets[Index]);
            if (Ctx->SavedMasks[Index] == MAXULONG) {
                Ctx->Faulted = TRUE;
                return;
            }
        }
        Ctx->MasksSaved = TRUE;
    }

    for (Index = 0; Index < 6; Index++) {
        ULONG value = Restore ? Ctx->SavedMasks[Index] : Values[Index];
        if (Restore) { DadaTrace(150, Offsets[Index]); DadaTrace(151, value); }
        HspGpiWr(Ctx, Offsets[Index], value);
        if (Restore) DadaTrace(152, STATUS_SUCCESS);
        if (HspGpiRd(Ctx, Offsets[Index]) != (Restore ? Ctx->SavedMasks[Index] : Values[Index])) {
            Ctx->Faulted = TRUE;
            return;
        }
    }
    if (Restore) Ctx->MasksSaved = FALSE;
}

static
NTSTATUS
HspStopDma(PHSP_CTX Ctx)
{
    ULONG Channel;
    ULONG State;
    NTSTATUS Status;

    Ctx->Ready = FALSE;
    if (Ctx->CommandUncertain) {
        return STATUS_DEVICE_BUSY;
    }
    for (Channel = 0; Channel < 2; Channel++) {
        if (!Ctx->ChannelOwned[Channel]) continue;
        State = HSP_C0_CHSTATE(HspGpiRd(Ctx, HSP_CH_CNTXT(Ctx->Gpii, Channel)));
        if (State == 2 || State == 4) {
            Status = HspCommand(Ctx, FALSE, Channel, HSP_CH_STOP, 3);
            if (!NT_SUCCESS(Status)) return Status;
        }
        Status = HspCommand(Ctx, FALSE, Channel, HSP_CH_RESET, 1);
        if (!NT_SUCCESS(Status)) return Status;
        Status = HspCommand(Ctx, FALSE, Channel, HSP_CH_DE_ALLOC, 0);
        if (!NT_SUCCESS(Status)) return Status;
        Ctx->ChannelOwned[Channel] = FALSE;
    }
    if (Ctx->EventOwned) {
        Status = HspCommand(Ctx, TRUE, 0, HSP_EV_RESET, 1);
        if (!NT_SUCCESS(Status)) return Status;
        Status = HspCommand(Ctx, TRUE, 0, HSP_EV_DE_ALLOC, 0);
        if (!NT_SUCCESS(Status)) return Status;
        Ctx->EventOwned = FALSE;
    }
    if (Ctx->MasksSaved) {
        HspGpiWr(Ctx, HSP_SRC_CH_IRQ_CLR(Ctx->Gpii), 3);
        HspGpiWr(Ctx, HSP_SRC_EV_CH_IRQ_CLR(Ctx->Gpii), 1);
        /* Polling consumes event-ring entries but does not clear the latched
         * IEOB source. Clear it before restoring any interrupt routing. */
        DadaTrace(153, STATUS_SUCCESS);
        HspGpiWr(Ctx, HSP_SRC_IEOB_IRQ_CLR(Ctx->Gpii), 1);
        DadaTrace(154, STATUS_SUCCESS);
        HspMasks(Ctx, TRUE);
        if (Ctx->MasksSaved) return STATUS_IO_DEVICE_ERROR;
    }
    DadaTrace(122, STATUS_SUCCESS);
    NTSTATUS restored = HspRestoreSmmu(Ctx);
    DadaTrace(123, restored);
    return restored;
}

NTSTATUS
HspInit (
    _Out_ PHSP_CTX Ctx,
    _In_ WDFDEVICE Device,
    _In_ PUCHAR Se,
    _In_ PUCHAR Gpi,
    _In_ PUCHAR Gcc,
    _In_ PUCHAR Smmu
    )
{
    NTSTATUS Status;
    ULONG Index;
    size_t Sizes[5] = { HSP_EV_BYTES, HSP_TX_BYTES, HSP_RX_BYTES, HSP_DATA_BYTES, HSP_DATA_BYTES };
    PVOID Addresses[5];
    PHYSICAL_ADDRESS Logical[5];

    if (Ctx == NULL || Device == NULL || Se == NULL || Gpi == NULL || Gcc == NULL || Smmu == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    RtlZeroMemory(Ctx, sizeof(*Ctx));
    Ctx->Se = Se; Ctx->Gpi = Gpi; Ctx->Device = Device; Ctx->Gcc = Gcc;
    Ctx->Smmu = Smmu;
    PHYSICAL_ADDRESS lowest, highest, boundary;
    lowest.QuadPart = 0; highest.QuadPart = MAXULONG; boundary.QuadPart = 0;
    for (Index = 0; Index < 5; Index++) {
        /* Independent allocations remain pinned if DMA shutdown is uncertain;
         * WDF parent deletion must never free a still-live hardware ring. */
        Ctx->Buffers[Index] = MmAllocateContiguousMemorySpecifyCache(Sizes[Index], lowest, highest, boundary, MmCached);
        if (!Ctx->Buffers[Index]) { Status = STATUS_INSUFFICIENT_RESOURCES; goto fail; }
        Addresses[Index] = Ctx->Buffers[Index];
        Logical[Index] = MmGetPhysicalAddress(Addresses[Index]);
        if (Addresses[Index] == NULL || Logical[Index].QuadPart == 0 || Logical[Index].HighPart != 0 ||
            ((ULONGLONG)Logical[Index].QuadPart & (Sizes[Index] - 1)) != 0) {
            Status = STATUS_DEVICE_CONFIGURATION_ERROR;
            goto fail;
        }
        RtlZeroMemory(Addresses[Index], Sizes[Index]);
    }
    Ctx->EvVirt = Addresses[0]; Ctx->EvPhys = Logical[0];
    Ctx->TxVirt = Addresses[1]; Ctx->TxPhys = Logical[1];
    Ctx->RxVirt = Addresses[2]; Ctx->RxPhys = Logical[2];
    Ctx->TxData = Addresses[3]; Ctx->TxDataAddress = Logical[3];
    Ctx->RxData = Addresses[4]; Ctx->RxDataAddress = Logical[4];
    KeMemoryBarrier();
    return STATUS_SUCCESS;
fail:
    (VOID)HspDeinit(Ctx);
    return Status;
}

NTSTATUS
HspStartDma (_Inout_ PHSP_CTX Ctx)
{
    ULONG Instance, Channel, Value, ErrorBefore;
    NTSTATUS Status;

    if (Ctx == NULL || Ctx->Buffers[4] == NULL || !Ctx->SmmuReady || Ctx->Ready || Ctx->MasksSaved) {
        return STATUS_INVALID_DEVICE_STATE;
    }
    DadaTrace(114, STATUS_SUCCESS);
    HspSeGpiMode(Ctx);
    DadaTrace(115, STATUS_SUCCESS);
    if (HspSeRd(Ctx, HSP_SE_OUTPUT_CTRL) != 0x7Fu ||
        (HspSeRd(Ctx, HSP_SE_CGC_CTRL) & 0x7Fu) != 0x7Fu ||
        (HspSeRd(Ctx, HSP_SE_GENI_DMA_MODE_EN) & 1u) == 0 ||
        (HspSeRd(Ctx, HSP_SE_GSI_EVENT_EN) & 0xFu) != 0xFu) return STATUS_IO_DEVICE_ERROR;
    for (Instance = 1; Instance <= 4; Instance++) {
        Value = HspObserveGpi(Ctx, HSP_EE_STATUS(Instance));
        if (Value == MAXULONG || (Value & 1) == 0) continue;
        ULONG tx = HspObserveGpi(Ctx, HSP_CH_CNTXT(Instance, 0));
        ULONG rx = HspObserveGpi(Ctx, HSP_CH_CNTXT(Instance, 1));
        ULONG ev = HspObserveGpi(Ctx, HSP_EV_CNTXT(Instance));
        if (HSP_C0_CHSTATE(tx) || HSP_C0_CHSTATE(rx) || HSP_C0_CHSTATE(ev)) continue;
        break;
    }
    if (Instance > 4) return STATUS_DEVICE_BUSY;
    Ctx->Gpii = Instance;
    DadaTrace(116, Instance);
    HspMasks(Ctx, FALSE);
    if (Ctx->Faulted || !Ctx->MasksSaved) {
        if (Ctx->MasksSaved) {
            HspMasks(Ctx, TRUE);
        }
        return STATUS_IO_DEVICE_ERROR;
    }
    ErrorBefore = HspGpiRd(Ctx, HSP_ERRL(Ctx->Gpii));
    Status = HspCommand(Ctx, TRUE, 0, 0, 1);
    if (!NT_SUCCESS(Status)) goto fail;
    Ctx->EventOwned = TRUE;
    HspProgramEv(Ctx);
    Ctx->EvRp = 0;
    Ctx->EvWp = HSP_EV_ELEMS - 1;
    HspGpiWr(Ctx, HSP_EV_DB(Ctx->Gpii), (ULONG)(Ctx->EvPhys.QuadPart + Ctx->EvWp * HSP_TRE_BYTES));
    for (Channel = 0; Channel < 2; Channel++) {
        Status = HspCommand(Ctx, FALSE, Channel, HSP_CH_ALLOCATE, 1);
        if (!NT_SUCCESS(Status)) goto fail;
        Ctx->ChannelOwned[Channel] = TRUE;
        HspProgramChan(Ctx, Channel, Channel == 0,
            (ULONGLONG)(Channel == 0 ? Ctx->TxPhys.QuadPart : Ctx->RxPhys.QuadPart),
            Channel == 0 ? HSP_TX_BYTES : HSP_RX_BYTES);
    }
    for (Channel = 0; Channel < 2; Channel++) {
        Status = HspCommand(Ctx, FALSE, Channel, HSP_CH_START, 2);
        if (!NT_SUCCESS(Status)) goto fail;
    }
    Value = HspGpiRd(Ctx, HSP_ERRL(Ctx->Gpii));
    if (ErrorBefore == MAXULONG || Value != ErrorBefore) {
        Status = STATUS_IO_DEVICE_ERROR;
        goto fail;
    }
    Ctx->TxWp = 0; Ctx->RxWp = 0;
    Ctx->Ready = TRUE;
    return STATUS_SUCCESS;
fail:
    Ctx->Faulted = TRUE;
    (VOID)HspStopDma(Ctx);
    return Status;
}

NTSTATUS
HspDeinit (_In_ PHSP_CTX Ctx)
{
    ULONG Index;
    NTSTATUS Status;

    if (Ctx == NULL) return STATUS_INVALID_PARAMETER;
    if (Ctx->MasksSaved || Ctx->EventOwned || Ctx->ChannelOwned[0] || Ctx->ChannelOwned[1] ||
        Ctx->SmmuChanged[0] || Ctx->SmmuChanged[1]) {
        Status = HspStopDma(Ctx);
        if (!NT_SUCCESS(Status)) return Status;
    }
    DadaTrace(124, STATUS_SUCCESS);
    for (Index = 0; Index < 5; Index++) {
        if (Ctx->Buffers[Index] != NULL) {
            DadaTrace(125, Index);
            MmFreeContiguousMemory(Ctx->Buffers[Index]);
            Ctx->Buffers[Index] = NULL;
        }
    }
    Ctx->Ready = FALSE;
    DadaTrace(126, STATUS_SUCCESS);
    return STATUS_SUCCESS;
}

static
NTSTATUS
HspTakeEvent(PHSP_CTX Ctx, ULONG ExpectedTre, ULONG ExpectedRxTre, ULONG ExpectedLength)
{
    ULONG Index, HwPointer, Delta, HwIndex, Count, Code, Type, Channel;
    ULONG TxLength = 0, RxLength = 0, ErrorBefore;
    ULONGLONG Pointer;
    PULONG Tre;
    BOOLEAN TxDone = FALSE, RxDone = FALSE;

    ErrorBefore = HspGpiRd(Ctx, HSP_ERRL(Ctx->Gpii));
    if (ErrorBefore == MAXULONG) return STATUS_IO_DEVICE_ERROR;
    for (Index = 0; Index < HSP_XFER_TRIES; Index++) {
        HwPointer = HspGpiRd(Ctx, HSP_EV_CNTXT(Ctx->Gpii) + HSP_C_RING_RP_LSB);
        Delta = HwPointer - (ULONG)Ctx->EvPhys.QuadPart;
        if (Delta >= HSP_EV_BYTES || Delta % HSP_TRE_BYTES != 0) {
            return STATUS_DEVICE_DATA_ERROR;
        }
        HwIndex = Delta / HSP_TRE_BYTES;
        Count = 0;
        while (Ctx->EvRp != HwIndex && Count++ < HSP_EV_ELEMS) {
            KeMemoryBarrier();
            Tre = (PULONG)((PUCHAR)Ctx->EvVirt + Ctx->EvRp * HSP_TRE_BYTES);
            Type = (Tre[3] >> 16) & 0xFFu;
            Channel = Tre[3] >> 24;
            Code = Tre[2] >> 24;
            Ctx->EvRp = (Ctx->EvRp + 1) % HSP_EV_ELEMS;
            Ctx->EvWp = (Ctx->EvWp + 1) % HSP_EV_ELEMS;
            HspGpiWr(Ctx, HSP_EV_DB(Ctx->Gpii), (ULONG)(Ctx->EvPhys.QuadPart + Ctx->EvWp * HSP_TRE_BYTES));
        if (Type != HSP_EV_XFER_COMPLETE || Channel > 1) return STATUS_DEVICE_PROTOCOL_ERROR;
            Pointer = ((ULONGLONG)Tre[1] << 32) | Tre[0];
            if (Code != HSP_TCE_SUCCESS && Code != HSP_TCE_EOT && Code != HSP_TCE_EOB) return STATUS_IO_DEVICE_ERROR;
            if (Channel == 0 && Pointer == (ULONGLONG)Ctx->TxPhys.QuadPart + ExpectedTre * HSP_TRE_BYTES) {
                TxLength = Tre[2] & 0xFFFFFFu;
                TxDone = TRUE;
            } else if (Channel == 1 && Pointer == (ULONGLONG)Ctx->RxPhys.QuadPart + ExpectedRxTre * HSP_TRE_BYTES) {
                RxLength = Tre[2] & 0xFFFFFFu;
                RxDone = TRUE;
            } else return STATUS_DEVICE_PROTOCOL_ERROR;
        }
        if (TxDone && RxDone && HspGpiRd(Ctx, HSP_CH_CNTXT(Ctx->Gpii, 1) + HSP_C_RING_RP_LSB) ==
            (ULONG)(Ctx->RxPhys.QuadPart + Ctx->RxWp * HSP_TRE_BYTES)) {
            return TxLength == ExpectedLength && RxLength == ExpectedLength ? STATUS_SUCCESS : STATUS_DEVICE_DATA_ERROR;
        }
        if (HspGpiRd(Ctx, HSP_ERRL(Ctx->Gpii)) != ErrorBefore) return STATUS_IO_DEVICE_ERROR;
        HspWaitUs(1000);
    }
    return STATUS_IO_TIMEOUT;
}

NTSTATUS
HspXfer (
    _In_ PHSP_CTX Ctx,
    _In_ const struct hsp_cfg *Cfg,
    _In_ const VOID *Tx,
    _Out_ VOID *Rx,
    _In_ ULONG Len
    )
{
    ULONG Tx0, Tx1, Tx2, Rx0;
    NTSTATUS Status;

    if (Ctx == NULL || Cfg == NULL || Tx == NULL || Rx == NULL || Len == 0 || Len > HSP_DATA_BYTES) return STATUS_INVALID_PARAMETER;
    if (!Ctx->Ready || Ctx->Faulted) return STATUS_INVALID_DEVICE_STATE;
    BOOLEAN trace = Ctx->TraceXfers < 8;
    if (trace) { Ctx->TraceXfers++; DadaTrace(117, Len); }
    RtlCopyMemory(Ctx->TxData, Tx, Len);
    RtlZeroMemory(Ctx->RxData, Len);
    Tx0 = Ctx->TxWp; Tx1 = (Tx0 + 1) % HSP_CH_ELEMS; Tx2 = (Tx0 + 2) % HSP_CH_ELEMS;
    Rx0 = Ctx->RxWp;
    HspWriteTre((PUCHAR)Ctx->TxVirt + Tx0 * HSP_TRE_BYTES, HSP_TRE_TYPE_CONFIG0, HSP_TRE_CHAIN,
        (Cfg->clk_div & 0xFFFu) | ((Cfg->clk_src & 0xFu) << 16),
        (Cfg->word_len & 0x1Fu) | ((Cfg->cpha & 1u) << 12) | ((Cfg->cpol & 1u) << 13) | (3u << 24), 0);
    HspWriteTre((PUCHAR)Ctx->TxVirt + Tx1 * HSP_TRE_BYTES, HSP_TRE_TYPE_GO, HSP_TRE_CHAIN | HSP_TRE_LINK,
        Len, ((Cfg->cs & 7u) << 8) | HSP_SPI_CMD_DUPLEX, 0);
    HspWriteTre((PUCHAR)Ctx->TxVirt + Tx2 * HSP_TRE_BYTES, HSP_TRE_TYPE_DMA, HSP_TRE_IEOT,
        Len, (ULONG)Ctx->TxDataAddress.QuadPart, (ULONG)((ULONGLONG)Ctx->TxDataAddress.QuadPart >> 32));
    HspWriteTre((PUCHAR)Ctx->RxVirt + Rx0 * HSP_TRE_BYTES, HSP_TRE_TYPE_DMA, 0,
        Len, (ULONG)Ctx->RxDataAddress.QuadPart, (ULONG)((ULONGLONG)Ctx->RxDataAddress.QuadPart >> 32));
    Ctx->TxWp = (Tx0 + 3) % HSP_CH_ELEMS;
    Ctx->RxWp = (Rx0 + 1) % HSP_CH_ELEMS;
    KeMemoryBarrier();
    HspGpiWr(Ctx, HSP_CH_DB(Ctx->Gpii, 1), (ULONG)(Ctx->RxPhys.QuadPart + Ctx->RxWp * HSP_TRE_BYTES));
    HspGpiWr(Ctx, HSP_CH_DB(Ctx->Gpii, 0), (ULONG)(Ctx->TxPhys.QuadPart + Ctx->TxWp * HSP_TRE_BYTES));
    Status = HspTakeEvent(Ctx, Tx2, Rx0, Len);
    if (trace || !NT_SUCCESS(Status)) DadaTrace(118, Status);
    if (!NT_SUCCESS(Status)) {
        (VOID)HspObserveGpi(Ctx, HSP_EV_CNTXT(Ctx->Gpii) + HSP_C_RING_BASE_LSB);
        (VOID)HspObserveGpi(Ctx, HSP_EV_CNTXT(Ctx->Gpii) + HSP_C_RING_RP_LSB);
        (VOID)HspObserveGpi(Ctx, HSP_CH_CNTXT(Ctx->Gpii, 0) + HSP_C_RING_BASE_LSB);
        (VOID)HspObserveGpi(Ctx, HSP_CH_CNTXT(Ctx->Gpii, 0) + HSP_C_RING_RP_LSB);
        (VOID)HspObserveGpi(Ctx, HSP_CH_CNTXT(Ctx->Gpii, 1) + HSP_C_RING_BASE_LSB);
        (VOID)HspObserveGpi(Ctx, HSP_CH_CNTXT(Ctx->Gpii, 1) + HSP_C_RING_RP_LSB);
        (VOID)HspObserveGpi(Ctx, HSP_ERRL(Ctx->Gpii));
        (VOID)HspStopDma(Ctx);
        return Status;
    }
    KeMemoryBarrier();
    RtlCopyMemory(Rx, Ctx->RxData, Len);
    return STATUS_SUCCESS;
}

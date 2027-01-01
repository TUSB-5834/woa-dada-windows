/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Kernel-mode multi-lens sensor bus (CCI0 M1, CCI1 M0, QUPv3_2 SE0/SE1 GENI I2C FIFO),
 * power/MCLK1..4/reset/CSIPHY1..4/CSID0..2/MC_TFE0..2 bring-up, EEPROM reader,
 * paired-RDI single-frame capture, and ring-buffer streaming hooks.
 *
 * Safety contracts:
 *  - NEVER writes directly to Apps SMMU (0x15000000); routes through \Device\DadaSmmu (0x00222604).
 *  - NEVER resets or writes shared QUPv3_2 wrapper (0x008C0000); touches only SE0/SE1.
 *  - Acquires PlatformGccVoteLockAcquire around GCC vote registers and never nests Platform*Locks.
 *  - Keeps shared ldof1/ldog3 and RSC_DRV2 ARC/BCM votes active (restore_on_release = FALSE).
 */
#include "sensor_bus.h"
#include "isp.h"
#include "../platform/lock.h"
#include "../platform/pkg_dir.h"
#include "../qcom-cam/csiphy-regs.h"
#include "../qcom-cam/cphy-lanes.h"

/* Ref-counted camera top power & ICP/CPAS/CAMNOC/SMMU bus gates (icp_pas.c) */
NTSTATUS DadaIspTopPowerAcquire(VOID);
VOID     DadaIspTopPowerRelease(VOID);
NTSTATUS DadaIspIcpBusAcquire(VOID);
VOID     DadaIspIcpBusRelease(VOID);
NTSTATUS DadaIspSmmuMapQup2Gpi(VOID);
/* Cross-module Tele OIS power-cycle notification (actuator_ois_flash.c) */
VOID     DadaOisNotifyTelePowerCycle(VOID);

#define SB_TAG                          'sBdD'
#define SB_CMD_DB_MAGIC                 0x0C0330DBu
#define SB_RSC_TCS_OFF                  0x0D00u
#define SB_RSC_TCS_STRIDE               0x02A0u
#define SB_RSC_ACTIVE_TCS               3u
#define SB_RSC_AMC_ENABLE               (1u << 16)
#define SB_RSC_AMC_TRIGGER              (1u << 24)
#define SB_RSC_MSGID_WRITE_ACK          (8u | (1u << 8) | (1u << 16))
#define SB_RSC_MSGID_READ_ACK           (8u | (1u << 8))
#define SB_RSC_CMD_DONE                 ((1u << 8) | (1u << 16))

#define SB_GCC_CLK_OFF                  (1u << 31)
#define SB_QUP2_SHARED_VOTE_MASK        0x0000000Fu /* CORE | S_AHB | M_AHB | CORE_2X */
#define SB_MAX_ACTIVE_STREAMS           8u

/* QUPv3 GENI SE I2C FIFO register offsets (matching dada-audio/i2c_cs35l43.c) */
#define GENI_FORCE_DEFAULT_REG          0x020u
#define GENI_OUTPUT_CTRL                0x024u
#define SE_GENI_CGC_CTRL                0x028u
#define SE_GENI_STATUS                  0x040u
#define GENI_SER_M_CLK_CFG              0x048u
#define GENI_FW_REVISION_RO             0x068u
#define SE_GENI_IF_DISABLE_RO           0x064u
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
#define SE_GENI_M_IRQ_EN                0x614u
#define SE_GENI_M_IRQ_CLEAR             0x618u
#define SE_GENI_S_IRQ_EN                0x644u
#define SE_GENI_S_IRQ_CLEAR             0x648u
#define SE_GENI_IOS                     0x908u
#define SE_GENI_TX_FIFOn                0x700u
#define SE_GENI_RX_FIFOn                0x780u
#define SE_GENI_TX_FIFO_STATUS          0x800u
#define SE_GENI_RX_FIFO_STATUS          0x804u
#define SE_GENI_TX_WATERMARK_REG        0x80Cu
#define SE_GENI_RX_WATERMARK_REG        0x810u
#define SE_GENI_RX_RFR_WATERMARK_REG    0x814u
#define SE_DMA_TX_IRQ_CLR               0xC44u
#define SE_DMA_RX_IRQ_CLR               0xD44u
#define SE_GSI_EVENT_EN                 0xE18u
#define SE_IRQ_EN                       0xE1Cu
#define SE_HW_PARAM_0                   0xE24u
#define SE_DMA_GENERAL_CFG              0xE30u
#define SE_DMA_IF_EN_RO                 0xE40u

#define GENI_M_CMD_DONE                 (1u << 0)
#define GENI_M_CMD_OVERRUN              (1u << 1)
#define GENI_M_ILLEGAL_CMD              (1u << 2)
#define GENI_M_CMD_FAILURE              (1u << 3)
#define GENI_M_CMD_CANCEL               (1u << 4)
#define GENI_M_CMD_ABORT                (1u << 5)
#define GENI_M_GP_IRQ_1                 (1u << 10)
#define GENI_M_GP_IRQ_3                 (1u << 12)
#define GENI_M_GP_IRQ_4                 (1u << 13)
#define GENI_M_RX_FIFO_WM               (1u << 26)
#define GENI_M_RX_FIFO_LAST             (1u << 27)
#define GENI_M_ERRORS                   (GENI_M_CMD_OVERRUN | GENI_M_ILLEGAL_CMD | GENI_M_CMD_FAILURE | \
                                         GENI_M_CMD_CANCEL | GENI_M_CMD_ABORT | GENI_M_GP_IRQ_1 | \
                                         GENI_M_GP_IRQ_3 | GENI_M_GP_IRQ_4)
#define GENI_I2C_WRITE                  1u
#define GENI_I2C_READ                   2u
#define GENI_I2C_STOP_STRETCH           (1u << 2)
#define GENI_I2C_ADDR_SHIFT             9u
#define GENI_M_OPCODE_SHIFT             27u
#define GENI_PROTO_I2C                  3u

/* QUPv3_2 GPI/GSI DMA engine (dada.dtb: qcom,gpi-dma@800000, ee-off=0x10000, GPII 1..4 at +0x14000..+0x23FFF) */
#define SB_QUP2_GPI_BASE_PHYS           0x00814000ULL
#define SB_QUP2_GPI_MAP_SIZE            0x00010000u
#define SB_GPI_EE_BASE_OFF              0x24000u
#define SB_GPI_TRE_BYTES                16u
#define SB_GPI_RING_ELEMS               16u
#define SB_GPI_RING_BYTES               (SB_GPI_RING_ELEMS * SB_GPI_TRE_BYTES)
#define SB_GPI_DATA_BYTES               256u
#define SB_GPI_POOL_BYTES               4096u
#define SB_GPI_POOL_EV_OFF              0u
#define SB_GPI_POOL_TX_OFF              256u
#define SB_GPI_POOL_RX_OFF              512u
#define SB_GPI_POOL_TXDATA_OFF          768u
#define SB_GPI_POOL_RXDATA_OFF          1024u
#define SB_GPI_CH_CNTXT(n, k)           (0x20000u + 0x4000u * (n) + 0x80u * (k))
#define SB_GPI_CH_QOS(n, k)             (0x2005Cu + 0x4000u * (n) + 0x80u * (k))
#define SB_GPI_CH_SCRATCH(n, k)         (0x20060u + 0x4000u * (n) + 0x80u * (k))
#define SB_GPI_CH_DB(n, k)              (0x22000u + 0x4000u * (n) + 0x8u * (k))
#define SB_GPI_EE_STATUS(n)             (0x23000u + 0x4000u * (n))
#define SB_GPI_CH_CMD(n)                (0x23008u + 0x4000u * (n))
#define SB_GPI_EV_CNTXT(n)              (0x21000u + 0x4000u * (n))
#define SB_GPI_EV_DB(n)                 (0x22100u + 0x4000u * (n))
#define SB_GPI_EV_CMD(n)                (0x23010u + 0x4000u * (n))
#define SB_GPI_TYPE_IRQ_MSK(n)          (0x23088u + 0x4000u * (n))
#define SB_GPI_SRC_CH_IRQ(n)            (0x23090u + 0x4000u * (n))
#define SB_GPI_SRC_EV_CH_IRQ(n)         (0x23094u + 0x4000u * (n))
#define SB_GPI_SRC_CH_IRQ_MSK(n)        (0x23098u + 0x4000u * (n))
#define SB_GPI_SRC_EV_IRQ_MSK(n)        (0x2309Cu + 0x4000u * (n))
#define SB_GPI_SRC_CH_IRQ_CLR(n)        (0x230A0u + 0x4000u * (n))
#define SB_GPI_SRC_EV_CH_IRQ_CLR(n)     (0x230A4u + 0x4000u * (n))
#define SB_GPI_SRC_IEOB_MSK(n)          (0x230B8u + 0x4000u * (n))
#define SB_GPI_SRC_IEOB_IRQ_CLR(n)      (0x230C0u + 0x4000u * (n))
#define SB_GPI_GLOB_IRQ_STTS(n)         (0x23100u + 0x4000u * (n))
#define SB_GPI_GLOB_IRQ_EN(n)           (0x23108u + 0x4000u * (n))
#define SB_GPI_GLOB_IRQ_CLR(n)          (0x23110u + 0x4000u * (n))
#define SB_GPI_GPII_IRQ_EN(n)           (0x23120u + 0x4000u * (n))
#define SB_GPI_ERRL(n)                  (0x23200u + 0x4000u * (n))
#define SB_GCC_QUP2_HALT_CORE_2X        0x000232B4u

#define SB_GPI_TRE_DMA                  0x10u
#define SB_GPI_TRE_GO                   0x20u
#define SB_GPI_TRE_CONFIG0              0x22u
#define SB_GPI_TRE_CHAIN                0x0001u
#define SB_GPI_TRE_IEOT                 (1u << 9)
#define SB_GPI_TRE_LINK                 (1u << 11)
#define SB_GPI_EV_XFER_COMPLETE         0x22u
#define SB_GPI_EV_I2C_STATUS            0x21u
#define SB_GPI_TCE_SUCCESS              1u
#define SB_GPI_TCE_EOT                  2u
#define SB_GPI_TCE_EOB                  4u

typedef struct {
    ULONG Addr;
    ULONG Orig[3];
    ULONG Count;
} SB_RPMH_VOTE;

typedef struct {
    PUCHAR  Base;
    ULONG   Offset;
    ULONG   Original;
    ULONG   OriginalCfg;
    BOOLEAN IsRcg;
} SB_REG_SAVE;

typedef struct {
    BOOLEAN  Valid;
    BOOLEAN  SmmuMapped;
    ULONG    FailStage;     /* 1=smmu, 2=fw_rev, 3=if_disable, 4=gpi_map, 5=pool, 6=se_cfg, 7=gpii_busy, 8=gpi_cmd, 9=errl, 10=gpi_xfer, 11=fifo_xfer, 12=clks */
    ULONG    FwRev;         /* 0x068 */
    ULONG    IfDisableRo;   /* 0x064 */
    ULONG    DmaModeEn;     /* 0x258 */
    ULONG    GsiEventEn;    /* 0xE18 */
    ULONG    DmaIfEn;       /* 0xE40 */
    ULONG    CgcCtrl;       /* 0x028 */
    ULONG    DmaGeneralCfg; /* 0xE30 */
    ULONG    ClkSel;        /* 0x07C */
    ULONG    SerMClkCfg;    /* 0x048 */
    ULONG    SclCounters;   /* 0x278 */
    ULONG    MIrqEn;        /* 0x614 */
    ULONG    GeniStatus;    /* 0x040 */
    ULONG    GeniIos;       /* 0x908 */
    ULONG    Gpii;          /* 1..4 */
    ULONG    Ch0State;      /* 0..15 */
    ULONG    TxDelta;       /* 0..15 */
    ULONG    EvDelta;       /* 0..15 */
    ULONG    Errl;          /* SB_GPI_ERRL(gpii) */
    ULONG    LastIrq;       /* raw IRQ / last_ev */
    NTSTATUS SmmuStatus;    /* DadaIspSmmuMapQup2Gpi() status */
} SB_QUP_DIAG;

typedef struct {
    PUCHAR  Gcc;
    PUCHAR  Se;
    PUCHAR  Tlmm;
    PUCHAR  Gpi;
    ULONG   SeIndex;
    ULONG   Gpii;
    ULONG   SavedSeVoteBit;
    ULONG   SavedRcgCmd;
    ULONG   SavedRcgCfg;
    ULONG   SavedDfsCtrl;
    ULONG   SavedPinCtl[2];
    ULONG   SavedGpiMasks[6];
    ULONG   TxFifoDepth;
    PVOID   GpiPool;
    PHYSICAL_ADDRESS GpiPoolPhys;
    PVOID   GpiBufs[5]; /* 0=Ev (+0), 1=Tx (+256), 2=Rx (+512), 3=TxData (+768), 4=RxData (+1024) */
    PHYSICAL_ADDRESS GpiPhys[5];
    ULONG   EvRp;
    ULONG   EvWp;
    ULONG   TxWp;
    ULONG   RxWp;
    ULONG   GpiErrBefore;
    SB_QUP_DIAG Diag;
    BOOLEAN GpiMode;
    BOOLEAN GpiRetried;
    BOOLEAN GpiMasksSaved;
    BOOLEAN GpiEventOwned;
    BOOLEAN GpiChanOwned[2];
    BOOLEAN GpiUncertain;
    BOOLEAN SharedRefHeld;
    BOOLEAN ClocksVoted;
    BOOLEAN ClocksUngated;
    BOOLEAN PinsSaved;
    BOOLEAN RcgSaved;
    BOOLEAN DfsSaved;
} SB_QUP_SE_STATE;

typedef struct {
    PUCHAR  Db;
    PUCHAR  Rsc;
    PUCHAR  Gcc;
    PUCHAR  Camcc;
    BOOLEAN TopPowerHeld;
} SB_BUS_POWER;

struct _DADA_SENSOR_STREAM {
    ULONG                 LensId;
    const DADA_LENS_DESC *Lens;
    DADA_PARSED_REG_BLOB  Parsed;
    PUCHAR                BlobPool;
    SB_BUS_POWER          Power;
    SB_RPMH_VOTE          LensVotes[16];
    ULONG                 LensVoteCount;
    SB_REG_SAVE           LensSaves[96];
    ULONG                 LensSaveCount;
    SB_QUP_SE_STATE       Qup;
    PUCHAR                Tlmm;
    PUCHAR                Mclkcc;
    PUCHAR                Ctrl;
    PUCHAR                Phy;
    PUCHAR                Csid;
    PUCHAR                Tfe;
    UCHAR                 ActiveSlave7;
    USHORT                TnpVerifyWord;
    USHORT                TnpIndInit;
    USHORT                Bank2002Word;
    BOOLEAN               TnpVerifyChecked;
    BOOLEAN               RxOnly;
    BOOLEAN               PhyOn;
    BOOLEAN               RxOn;
    BOOLEAN               DmaOn;
    BOOLEAN               PairedOn;
    BOOLEAN               StreamOn;
    BOOLEAN               Registered;
    BOOLEAN               HardwareStopped;
    BOOLEAN               IcpBusHeld;
    BOOLEAN               LensActiveRefHeld;
    ULONG                 RegisteredSlot;
    ULONG                 SlotCount;
    ULONG                 ActiveSlot;
    ULONG                 HwSlot;
    ULONG                 QueuedSlot;
    BOOLEAN               RegUpdPending;
    ULONGLONG             LastSof;
    PEX_TIMER             PollTimer;
    KEVENT                PollEvent;
    DADA_SENSOR_RING_SLOT Slots[DADA_SENSOR_RING_MAX_SLOTS];
};

static WDFDEVICE gSbDevice = NULL;
static WDFWAITLOCK gBusLocks[DADA_BUS_COUNT] = { NULL, NULL, NULL, NULL };
static WDFWAITLOCK gStreamTableLock = NULL;
static WDFWAITLOCK gSlotCacheLock = NULL;
static volatile LONG gBusLocksInit = 0;
static volatile LONG gLensActiveRef[DADA_LENS_COUNT] = { 0, 0, 0, 0 };
static DADA_SENSOR_STREAM *gActiveStreams[SB_MAX_ACTIVE_STREAMS] = {0};
static DADA_SENSOR_RING_SLOT gSlotCache[DADA_SENSOR_RING_MAX_SLOTS] = {0};
static ULONG gQup2SharedVoteRef = 0u;
static ULONG gQup2SavedSharedBits = 0u;

#define SB_RING_SLOT_CACHE_MAX_BYTES (24u * 1024u * 1024u)

BOOLEAN DadaSensorBusIsLensActive(_In_ ULONG lens_id) {
    if (lens_id >= DADA_LENS_COUNT) return FALSE;
    return (InterlockedCompareExchange(&gLensActiveRef[lens_id], 0, 0) > 0);
}

static VOID SbStreamQuiesceHardware(_Inout_ DADA_SENSOR_STREAM *stream);

/* ---- MMIO & Delay Helpers ---- */
static __forceinline ULONG SbRd32(PUCHAR base, ULONG off) {
    return READ_REGISTER_ULONG((volatile ULONG *)(base + off));
}
static __forceinline USHORT SbRd16(PUCHAR base, ULONG off) {
    return READ_REGISTER_USHORT((volatile USHORT *)(base + off));
}
static __forceinline VOID SbWr32(PUCHAR base, ULONG off, ULONG val) {
    WRITE_REGISTER_ULONG((volatile ULONG *)(base + off), val);
    KeMemoryBarrier();
}

static VOID SbSleepUs(ULONG us) {
    if (us <= 50u) {
        KeStallExecutionProcessor(us);
        return;
    }
    LARGE_INTEGER d;
    d.QuadPart = -(LONGLONG)us * 10LL;
    KeDelayExecutionThread(KernelMode, FALSE, &d);
}

static VOID SbSleepMs(ULONG ms) {
    if (ms > 0u) SbSleepUs(ms * 1000u);
}

static VOID SbPollTimerCallback(_In_ PEX_TIMER Timer, _In_opt_ PVOID Context) {
    UNREFERENCED_PARAMETER(Timer);
    if (Context) {
        KeSetEvent((PKEVENT)Context, IO_NO_INCREMENT, FALSE);
    }
}

static VOID SbWaitPollIntervalUs(_In_ DADA_SENSOR_STREAM *stream, _In_ ULONG us) {
    if (stream && stream->PollTimer) {
        EXT_SET_PARAMETERS params;
        ExInitializeSetTimerParameters(&params);
        params.NoWakeTolerance = 0;
        KeClearEvent(&stream->PollEvent);
        (VOID)ExSetTimer(stream->PollTimer, -((LONGLONG)us * 10LL), 0LL, &params);
        KeWaitForSingleObject(&stream->PollEvent, Executive, KernelMode, FALSE, NULL);
        return;
    }
    SbSleepUs(us);
}

static VOID SbWaitPollInterval(_In_ DADA_SENSOR_STREAM *stream, _In_ ULONG ms) {
    SbWaitPollIntervalUs(stream, ms * 1000u);
}

static NTSTATUS SbPollReg(PUCHAR base, ULONG off, ULONG mask, ULONG expected, ULONG timeout_us) {
    const ULONGLONG deadline = KeQueryInterruptTime() + (ULONGLONG)timeout_us * 10ULL;
    for (;;) {
        if ((SbRd32(base, off) & mask) == expected) return STATUS_SUCCESS;
        if (KeQueryInterruptTime() >= deadline) return STATUS_IO_TIMEOUT;
        SbSleepUs(20u);
    }
}

static PUCHAR SbMapMmio(ULONGLONG phys, ULONG size, BOOLEAN readonly) {
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)phys;
    return (PUCHAR)MmMapIoSpaceEx(pa, size, (readonly ? PAGE_READONLY : PAGE_READWRITE) | PAGE_NOCACHE);
}

static VOID SbUnmapMmio(PUCHAR *ptr, ULONG size) {
    if (ptr && *ptr) {
        MmUnmapIoSpace(*ptr, size);
        *ptr = NULL;
    }
}

/* ---- Per-Bus SensorBusLock Serialization ---- */
static NTSTATUS SbEnsureLocks(VOID) {
    if (InterlockedCompareExchange(&gBusLocksInit, 0, 0) == 2) return STATUS_SUCCESS;
    if (InterlockedCompareExchange(&gBusLocksInit, 1, 0) == 0) {
        WDF_OBJECT_ATTRIBUTES attrs;
        for (ULONG i = 0; i < DADA_BUS_COUNT; i++) {
            if (!gBusLocks[i]) {
                WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
                attrs.ParentObject = gSbDevice;
                NTSTATUS st = WdfWaitLockCreate(&attrs, &gBusLocks[i]);
                if (!NT_SUCCESS(st)) {
                    for (ULONG j = 0; j < i; j++) {
                        if (gBusLocks[j]) { WdfObjectDelete(gBusLocks[j]); gBusLocks[j] = NULL; }
                    }
                    InterlockedExchange(&gBusLocksInit, 0);
                    return st;
                }
            }
        }
        if (!gStreamTableLock) {
            WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
            attrs.ParentObject = gSbDevice;
            NTSTATUS st = WdfWaitLockCreate(&attrs, &gStreamTableLock);
            if (!NT_SUCCESS(st)) {
                for (ULONG j = 0; j < DADA_BUS_COUNT; j++) {
                    if (gBusLocks[j]) { WdfObjectDelete(gBusLocks[j]); gBusLocks[j] = NULL; }
                }
                InterlockedExchange(&gBusLocksInit, 0);
                return st;
            }
        }
        if (!gSlotCacheLock) {
            WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
            attrs.ParentObject = gSbDevice;
            NTSTATUS st = WdfWaitLockCreate(&attrs, &gSlotCacheLock);
            if (!NT_SUCCESS(st)) {
                if (gStreamTableLock) { WdfObjectDelete(gStreamTableLock); gStreamTableLock = NULL; }
                for (ULONG j = 0; j < DADA_BUS_COUNT; j++) {
                    if (gBusLocks[j]) { WdfObjectDelete(gBusLocks[j]); gBusLocks[j] = NULL; }
                }
                InterlockedExchange(&gBusLocksInit, 0);
                return st;
            }
        }
        InterlockedExchange(&gBusLocksInit, 2);
        return STATUS_SUCCESS;
    }
    const ULONGLONG deadline = KeQueryInterruptTime() + 10000000ULL;
    while (InterlockedCompareExchange(&gBusLocksInit, 0, 0) != 2) {
        if (KeQueryInterruptTime() >= deadline) return STATUS_IO_TIMEOUT;
        SbSleepUs(50u);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS SbBusLockAcquire(DADA_BUS_TYPE bus_type) {
    if ((ULONG)bus_type >= DADA_BUS_COUNT) return STATUS_INVALID_PARAMETER;
    NTSTATUS st = SbEnsureLocks();
    if (!NT_SUCCESS(st)) return st;
    WdfWaitLockAcquire(gBusLocks[(ULONG)bus_type], NULL);
    return STATUS_SUCCESS;
}

static VOID SbBusLockRelease(DADA_BUS_TYPE bus_type) {
    if ((ULONG)bus_type < DADA_BUS_COUNT && gBusLocks[(ULONG)bus_type]) {
        WdfWaitLockRelease(gBusLocks[(ULONG)bus_type]);
    }
}

NTSTATUS DadaSensorBusInit(_In_opt_ WDFDEVICE device) {
    gSbDevice = device;
    return SbEnsureLocks();
}

VOID DadaSensorBusPowerDown(VOID) {
    if (InterlockedCompareExchange(&gBusLocksInit, 0, 0) != 2 || !gStreamTableLock) {
        return;
    }
    WdfWaitLockAcquire(gStreamTableLock, NULL);
    for (ULONG i = 0; i < SB_MAX_ACTIVE_STREAMS; i++) {
        DADA_SENSOR_STREAM *s = gActiveStreams[i];
        if (s) {
            SbStreamQuiesceHardware(s);
        }
    }
    WdfWaitLockRelease(gStreamTableLock);
}

VOID DadaSensorBusCleanup(VOID) {
    DadaSensorBusPowerDown();
    if (InterlockedCompareExchange(&gBusLocksInit, 0, 0) == 2) {
        if (gStreamTableLock) {
            WdfWaitLockAcquire(gStreamTableLock, NULL);
            for (ULONG i = 0; i < SB_MAX_ACTIVE_STREAMS; i++) {
                DADA_SENSOR_STREAM *s = gActiveStreams[i];
                if (s) {
                    gActiveStreams[i] = NULL;
                    s->Registered = FALSE;
                    SbStreamQuiesceHardware(s);
                    if (s->BlobPool) {
                        ExFreePoolWithTag(s->BlobPool, SB_TAG);
                        s->BlobPool = NULL;
                    }
                    ExFreePoolWithTag(s, SB_TAG);
                }
            }
            WdfWaitLockRelease(gStreamTableLock);
            WdfObjectDelete(gStreamTableLock);
            gStreamTableLock = NULL;
        }
        DadaSensorBusFreeDmaCache();
        if (gSlotCacheLock) {
            WdfObjectDelete(gSlotCacheLock);
            gSlotCacheLock = NULL;
        }
        for (ULONG i = 0; i < DADA_BUS_COUNT; i++) {
            if (gBusLocks[i]) {
                WdfObjectDelete(gBusLocks[i]);
                gBusLocks[i] = NULL;
            }
        }
        InterlockedExchange(&gBusLocksInit, 0);
    }
    for (ULONG i = 0; i < DADA_LENS_COUNT; i++) {
        InterlockedExchange(&gLensActiveRef[i], 0);
    }
    gQup2SharedVoteRef = 0u;
    gQup2SavedSharedBits = 0u;
    gSbDevice = NULL;
}

/* ---- Register Save / Restore & Clock/GDSC/PLL Helpers ---- */
static VOID SbSaveWr32(SB_REG_SAVE *saves, ULONG *cnt, ULONG cap, PUCHAR base, ULONG off, ULONG val) {
    for (ULONG i = 0; i < *cnt; i++) {
        if (saves[i].Base == base && saves[i].Offset == off) {
            SbWr32(base, off, val);
            return;
        }
    }
    if (*cnt < cap) {
        saves[*cnt].Base        = base;
        saves[*cnt].Offset      = off;
        saves[*cnt].Original    = SbRd32(base, off);
        saves[*cnt].OriginalCfg = 0u;
        saves[*cnt].IsRcg       = FALSE;
        (*cnt)++;
    }
    SbWr32(base, off, val);
}

static VOID SbRestoreAllRegs(PUCHAR gcc, SB_REG_SAVE *saves, ULONG cnt) {
    while (cnt > 0u) {
        cnt--;
        SB_REG_SAVE *s = &saves[cnt];
        if (s->IsRcg) {
            /* Park RCG back onto XO/original clock source BEFORE PLLs are disabled */
            SbWr32(s->Base, s->Offset, SbRd32(s->Base, s->Offset) | 2u);
            SbWr32(s->Base, s->Offset + 4u, s->OriginalCfg);
            SbWr32(s->Base, s->Offset, SbRd32(s->Base, s->Offset) | 1u);
            (VOID)SbPollReg(s->Base, s->Offset, 1u, 0u, 10000u);
            SbWr32(s->Base, s->Offset, s->Original);
        } else if (gcc && s->Base == gcc) {
            PLATFORM_LOCK_GUARD gcc_guard = {0};
            if (NT_SUCCESS(PlatformGccVoteLockAcquire(&gcc_guard))) {
                SbWr32(s->Base, s->Offset, s->Original);
                (VOID)PlatformLockRelease(&gcc_guard);
            }
        } else {
            SbWr32(s->Base, s->Offset, s->Original);
            if ((s->Offset == DADA_CAMCC_TITAN_TOP_GDSC ||
                 s->Offset == DADA_CAMCC_TFE0_GDSC ||
                 s->Offset == 0x11084u ||
                 s->Offset == 0x110ECu) &&
                (s->Original & 3u) == 1u) {
                (VOID)SbPollReg(s->Base, s->Offset + 4u, 0x8000u, 0x8000u, 20000u);
            }
        }
    }
}

static NTSTATUS SbEnableBranch(SB_REG_SAVE *saves, ULONG *cnt, ULONG cap, PUCHAR base, ULONG off, BOOLEAN forced) {
    ULONG v = SbRd32(base, off) | 1u;
    if (forced) v &= ~2u;
    SbSaveWr32(saves, cnt, cap, base, off, v);
    if (forced) return SbPollReg(base, off, SB_GCC_CLK_OFF, 0u, 10000u);
    SbSleepUs(10u);
    return STATUS_SUCCESS;
}

static NTSTATUS SbEnableRcg(SB_REG_SAVE *saves, ULONG *cnt, ULONG cap, PUCHAR base,
                            ULONG cmd_off, ULONG cfg_val, BOOLEAN clear_force) {
    ULONG orig_cfg = SbRd32(base, cmd_off + 4u);
    ULONG orig_cmd = SbRd32(base, cmd_off);
    BOOLEAN found = FALSE;
    for (ULONG i = 0; i < *cnt; i++) {
        if (saves[i].Base == base && saves[i].Offset == cmd_off && saves[i].IsRcg) {
            found = TRUE;
            break;
        }
    }
    if (!found && *cnt < cap) {
        saves[*cnt].Base        = base;
        saves[*cnt].Offset      = cmd_off;
        saves[*cnt].Original    = orig_cmd;
        saves[*cnt].OriginalCfg = orig_cfg;
        saves[*cnt].IsRcg       = TRUE;
        (*cnt)++;
    }
    SbWr32(base, cmd_off + 4u, cfg_val);
    SbWr32(base, cmd_off, orig_cmd | 2u);
    SbWr32(base, cmd_off, SbRd32(base, cmd_off) | 1u);
    NTSTATUS st = SbPollReg(base, cmd_off, 1u, 0u, 10000u);
    if (NT_SUCCESS(st) && clear_force) SbWr32(base, cmd_off, SbRd32(base, cmd_off) & ~2u);
    return st;
}

static NTSTATUS SbEnablePll(SB_REG_SAVE *saves, ULONG *cnt, ULONG cap, PUCHAR camcc,
                            ULONG base, ULONG l_val, ULONG alpha_val, ULONG user_val) {
    ULONG mode = SbRd32(camcc, base);
    if (mode & 0x80000000u) return STATUS_SUCCESS;
    const struct { ULONG off; ULONG val; } regs[] = {
        { base + 0x10u, 0x00440000u | l_val },
        { base + 0x14u, alpha_val },
        { base + 0x18u, user_val },
        { base + 0x1Cu, 0x00000002u },
        { base + 0x20u, 0x19660387u },
        { base + 0x24u, 0x098060A0u },
        { base + 0x28u, 0xB416CB20u },
        { base + 0x04u, 0x00000000u },
    };
    for (ULONG i = 0; i < RTL_NUMBER_OF(regs); i++) {
        SbSaveWr32(saves, cnt, cap, camcc, regs[i].off, regs[i].val);
    }
    SbSaveWr32(saves, cnt, cap, camcc, base + 0x00u, mode | 4u);
    SbSaveWr32(saves, cnt, cap, camcc, base + 0x04u, 1u);
    NTSTATUS st = SbPollReg(camcc, base + 0x00u, 0x80000000u, 0x80000000u, 10000u);
    if (NT_SUCCESS(st)) {
        SbSaveWr32(saves, cnt, cap, camcc, base + 0x18u, SbRd32(camcc, base + 0x18u) | 7u);
        SbSaveWr32(saves, cnt, cap, camcc, base + 0x00u, SbRd32(camcc, base + 0x00u) | 1u);
    }
    return st;
}

static NTSTATUS SbEnableGdsc(SB_REG_SAVE *saves, ULONG *cnt, ULONG cap, PUCHAR camcc, ULONG gdsc_off) {
    if (SbRd32(camcc, gdsc_off + 4u) & 0x10000u) return STATUS_SUCCESS;
    SbSaveWr32(saves, cnt, cap, camcc, gdsc_off, (SbRd32(camcc, gdsc_off) & ~7u) | 0x800u);
    SbSleepUs(1u);
    return SbPollReg(camcc, gdsc_off + 4u, 0x10000u, 0x10000u, 20000u);
}

static VOID SbTlmmClaimPin(SB_REG_SAVE *saves, ULONG *cnt, ULONG cap, PUCHAR tlmm, ULONG pin, ULONG low10) {
    ULONG off = pin * 0x1000u;
    ULONG orig = SbRd32(tlmm, off);
    ULONG ctl = (orig & ~0x3FFu) | (low10 & 0x3FFu);
    /* SM8750 TLMM: BIT(11) EGPIO_PRESENT requires BIT(12)=1 for Apps ownership */
    if (orig & (1u << 11)) ctl |= (1u << 12);
    SbSaveWr32(saves, cnt, cap, tlmm, off, ctl);
}

/* ---- cmd-db & RPMh DRV2 AMC Helpers ---- */
static NTSTATUS SbCmdDbLookup(PUCHAR db, const CHAR *name, ULONG *addr, ULONG *aux, ULONG *len) {
    ULONG key[2] = { 0, 0 };
    for (ULONG i = 0; i < 8u && name[i]; i++) key[i / 4u] |= (ULONG)(UCHAR)name[i] << (8u * (i & 3u));
    if (SbRd32(db, 4u) != SB_CMD_DB_MAGIC) return STATUS_DEVICE_CONFIGURATION_ERROR;
    for (ULONG h = 0; h < 8u; h++) {
        ULONG sh = 8u + h * 16u;
        USHORT slv = SbRd16(db, sh);
        USHORT cnt = SbRd16(db, sh + 6u);
        ULONG start = 144u + SbRd16(db, sh + 2u);
        ULONG data  = 144u + SbRd16(db, sh + 4u);
        if (!slv || cnt > 2048u || start + (ULONG)cnt * 24u > DADA_CMD_DB_SIZE) continue;
        for (ULONG i = 0; i < cnt; i++) {
            ULONG e = start + i * 24u;
            if (SbRd32(db, e) != key[0] || SbRd32(db, e + 4u) != key[1]) continue;
            *addr = SbRd32(db, e + 16u);
            *len  = SbRd16(db, e + 20u);
            *aux  = data + SbRd16(db, e + 22u);
            if (!*addr || *aux + *len > DADA_CMD_DB_SIZE) return STATUS_DATA_ERROR;
            return STATUS_SUCCESS;
        }
    }
    return STATUS_NOT_FOUND;
}

static NTSTATUS SbRpmhXfer(PUCHAR rsc, ULONG addr, ULONG *vals, ULONG count, BOOLEAN write) {
    if (!rsc || !count || count > 3u) return STATUS_INVALID_PARAMETER;
    ULONG major = (SbRd32(rsc, 0u) >> 16) & 0xFFu;
    ULONG wait = (major == 3u) ? 0x20u : 0x10u;
    ULONG ctrl = wait + 4u, state = wait + 8u, enable = wait + 12u;
    ULONG msg  = (major == 3u) ? 0x34u : 0x30u;
    ULONG stride = (major == 3u) ? 24u : 20u;

    PLATFORM_LOCK_GUARD guard = {0};
    NTSTATUS st = PlatformLockAcquire(&guard, FALSE);
    if (!NT_SUCCESS(st)) return st;

    ULONG slot = MAXULONG;
    for (ULONG i = 0; i < SB_RSC_ACTIVE_TCS; i++) {
        ULONG b = SB_RSC_TCS_OFF + i * SB_RSC_TCS_STRIDE;
        if (!SbRd32(rsc, b + ctrl) && !SbRd32(rsc, b + enable) && !SbRd32(rsc, b + wait) &&
            (SbRd32(rsc, b + state) & 1u) && !(SbRd32(rsc, SB_RSC_TCS_OFF + 4u) & (1u << i))) {
            slot = i;
            break;
        }
    }
    if (slot == MAXULONG) {
        (VOID)PlatformLockRelease(&guard);
        return STATUS_DEVICE_BUSY;
    }

    ULONG base = SB_RSC_TCS_OFF + slot * SB_RSC_TCS_STRIDE;
    ULONG mask = (1u << count) - 1u;
    ULONG saved_irq = SbRd32(rsc, SB_RSC_TCS_OFF);
    SbWr32(rsc, SB_RSC_TCS_OFF, saved_irq & ~(1u << slot));

    for (ULONG i = 0; i < count; i++) {
        ULONG off = base + msg + i * stride;
        SbWr32(rsc, off, write ? SB_RSC_MSGID_WRITE_ACK : SB_RSC_MSGID_READ_ACK);
        SbWr32(rsc, off + 4u, addr + (count == 3u ? (i == 0u ? 0u : i == 1u ? 8u : 4u) : 0u));
        SbWr32(rsc, off + 8u, write ? vals[i] : 0u);
    }
    SbWr32(rsc, base + wait, mask);
    SbWr32(rsc, base + enable, mask);
    SbWr32(rsc, base + ctrl, SB_RSC_AMC_ENABLE);
    SbWr32(rsc, base + ctrl, SB_RSC_AMC_ENABLE | SB_RSC_AMC_TRIGGER);

    BOOLEAN done = FALSE;
    const ULONGLONG deadline = KeQueryInterruptTime() + 1000000ULL;
    while (KeQueryInterruptTime() < deadline) {
        done = TRUE;
        for (ULONG i = 0; i < count; i++) {
            if ((SbRd32(rsc, base + msg + 12u + i * stride) & SB_RSC_CMD_DONE) != SB_RSC_CMD_DONE) {
                done = FALSE;
                break;
            }
        }
        if (done && SbRd32(rsc, base + state) != 0u) break;
        done = FALSE;
        SbSleepUs(100u);
    }
    if (done && !write) {
        for (ULONG i = 0; i < count; i++) vals[i] = SbRd32(rsc, base + msg + 16u + i * stride);
    }
    SbWr32(rsc, base + ctrl, SB_RSC_AMC_ENABLE);
    SbWr32(rsc, base + ctrl, 0u);
    SbWr32(rsc, base + enable, 0u);
    SbWr32(rsc, base + wait, 0u);
    SbWr32(rsc, SB_RSC_TCS_OFF + 8u, 1u << slot);
    (VOID)SbPollReg(rsc, SB_RSC_TCS_OFF + 4u, 1u << slot, 0u, 10000u);
    SbWr32(rsc, SB_RSC_TCS_OFF, saved_irq);

    NTSTATUS rel = PlatformLockRelease(&guard);
    return done ? rel : STATUS_IO_TIMEOUT;
}

static NTSTATUS SbRpmhVoteRail(PUCHAR db, PUCHAR rsc, const CHAR *name, ULONG mv_or_lvl, BOOLEAN is_arc,
                               BOOLEAN restore_on_release,
                               SB_RPMH_VOTE *votes, ULONG *vote_cnt, ULONG vote_cap) {
    if (restore_on_release && *vote_cnt >= vote_cap) return STATUS_INSUFFICIENT_RESOURCES;
    ULONG addr = 0, aux = 0, len = 0;
    NTSTATUS st = SbCmdDbLookup(db, name, &addr, &aux, &len);
    if (!NT_SUCCESS(st)) return st;

    ULONG req_val = mv_or_lvl;
    if (is_arc) {
        if (!len || (len & 1u) || len > 64u) return STATUS_DATA_ERROR;
        ULONG idx = 0;
        for (; idx < len / 2u; idx++) {
            if (SbRd16(db, aux + idx * 2u) >= mv_or_lvl) break;
        }
        if (idx == len / 2u) return STATUS_NOT_SUPPORTED;
        req_val = idx;
    }

    ULONG orig[3] = { 0, 0, 0 };
    ULONG cnt = is_arc ? 1u : 3u;
    st = SbRpmhXfer(rsc, addr, orig, cnt, FALSE);
    if (!NT_SUCCESS(st)) return st;
    ULONG vals[3] = { (req_val > orig[0]) ? req_val : orig[0], 7u, 1u };
    if (restore_on_release) {
        SB_RPMH_VOTE *v = &votes[*vote_cnt];
        v->Addr  = addr;
        v->Count = cnt;
        for (ULONG i = 0; i < cnt; i++) v->Orig[i] = orig[i];
        (*vote_cnt)++;
    }
    st = SbRpmhXfer(rsc, addr, vals, cnt, TRUE);
    if (NT_SUCCESS(st) && !is_arc && req_val > orig[0]) {
        ULONG rb[3] = { 0u, 0u, 0u };
        if (NT_SUCCESS(SbRpmhXfer(rsc, addr, rb, cnt, FALSE)) && rb[0] < req_val) {
            /* Some VRM rails (e.g. bobb2 2704->3296mV on 0->1 enable) latch the old voltage on the first write. */
            vals[0] = req_val;
            st = SbRpmhXfer(rsc, addr, vals, cnt, TRUE);
        }
    }
    SbSleepUs(1000u);
    return st;
}

static VOID SbRpmhRestoreAll(PUCHAR rsc, SB_RPMH_VOTE *votes, ULONG count) {
    if (!rsc) return;
    while (count > 0u) {
        count--;
        (VOID)SbRpmhXfer(rsc, votes[count].Addr, votes[count].Orig, votes[count].Count, TRUE);
    }
}

static BOOLEAN SbRpmhIsRailEnabled(PUCHAR db, PUCHAR rsc, const CHAR *name) {
    if (!db || !rsc || !name) return FALSE;
    ULONG addr = 0u, aux = 0u, len = 0u;
    if (!NT_SUCCESS(SbCmdDbLookup(db, name, &addr, &aux, &len))) return FALSE;
    ULONG cur[3] = { 0u, 0u, 0u };
    if (!NT_SUCCESS(SbRpmhXfer(rsc, addr, cur, 3u, FALSE))) return FALSE;
    return ((cur[2] & 1u) != 0u);
}

static VOID SbRpmhDisableRailClean(PUCHAR db, PUCHAR rsc, const CHAR *name) {
    if (!db || !rsc || !name) return;
    ULONG addr = 0u, aux = 0u, len = 0u;
    if (!NT_SUCCESS(SbCmdDbLookup(db, name, &addr, &aux, &len))) return;
    ULONG cur[3] = { 0u, 0u, 0u };
    if (!NT_SUCCESS(SbRpmhXfer(rsc, addr, cur, 3u, FALSE))) return;
    if ((cur[2] & 1u) != 0u) {
        ULONG off_vals[3] = { cur[0], cur[1], 0u };
        (VOID)SbRpmhXfer(rsc, addr, off_vals, 3u, TRUE);
    }
}

/* ---- Ref-Counted TopPower Wrapper & Local Regulator/SE/CAMCC Handles ---- */
static VOID SbPowerContextRelease(SB_BUS_POWER *p) {
    if (!p) return;
    SbUnmapMmio(&p->Camcc, DADA_CAMCC_SIZE);
    SbUnmapMmio(&p->Gcc, DADA_GCC_SIZE);
    SbUnmapMmio(&p->Rsc, DADA_RSC_DRV2_SIZE);
    SbUnmapMmio(&p->Db, DADA_CMD_DB_SIZE);
    if (p->TopPowerHeld) {
        DadaIspTopPowerRelease();
        p->TopPowerHeld = FALSE;
    }
}

static NTSTATUS SbPowerContextAcquire(SB_BUS_POWER *p, BOOLEAN map_camcc) {
    RtlZeroMemory(p, sizeof(*p));
    NTSTATUS st = DadaIspTopPowerAcquire();
    if (!NT_SUCCESS(st)) return st;
    p->TopPowerHeld = TRUE;

    p->Db  = SbMapMmio(DADA_CMD_DB_PHYS, DADA_CMD_DB_SIZE, TRUE);
    p->Rsc = SbMapMmio(DADA_RSC_DRV2_PHYS, DADA_RSC_DRV2_SIZE, FALSE);
    p->Gcc = SbMapMmio(DADA_GCC_PHYS, DADA_GCC_SIZE, FALSE);
    if (map_camcc) {
        p->Camcc = SbMapMmio(DADA_CAMCC_PHYS, DADA_CAMCC_SIZE, FALSE);
    }
    if (!p->Db || !p->Rsc || !p->Gcc || (map_camcc && !p->Camcc)) {
        SbPowerContextRelease(p);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    return STATUS_SUCCESS;
}

/* ---- QUPv3_2 GPI/GSI DMA Helpers (matching verified dada-ir/hardware.c & hummer_spi.c) ---- */
static __forceinline ULONG SbGpiRd(const SB_QUP_SE_STATE *q, ULONG off) {
    if (!q || !q->Gpi || off < SB_GPI_EE_BASE_OFF || (off - SB_GPI_EE_BASE_OFF) >= SB_QUP2_GPI_MAP_SIZE) {
        return MAXULONG;
    }
    return SbRd32(q->Gpi, off - SB_GPI_EE_BASE_OFF);
}
static __forceinline VOID SbGpiWr(const SB_QUP_SE_STATE *q, ULONG off, ULONG val) {
    if (!q || !q->Gpi || off < SB_GPI_EE_BASE_OFF || (off - SB_GPI_EE_BASE_OFF) >= SB_QUP2_GPI_MAP_SIZE) {
        return;
    }
    SbWr32(q->Gpi, off - SB_GPI_EE_BASE_OFF, val);
}

static ULONG SbPackGpiIrqWord(const SB_QUP_DIAG *d) {
    return ((d->Ch0State & 0xFu) << 28) |
           ((d->TxDelta & 0xFu) << 24) |
           ((d->EvDelta & 0xFu) << 20) |
           ((d->Gpii & 0xFu) << 16) |
           ((d->DmaIfEn & 0xFu) << 12) |
           ((d->GeniStatus & 0xFFu) << 4) |
           (d->GeniIos & 0xFu);
}

static ULONG SbPackQupDiagWord(const SB_QUP_DIAG *d, BOOLEAN gpi_mode) {
    ULONG smmu_ok = d->SmmuMapped ? 1u : 0u;
    return 0xD0000000u |
           ((d->IfDisableRo & 0xFu) << 24) |
           ((d->GsiEventEn & 0xFu) << 20) |
           ((d->DmaModeEn & 1u) << 19) |
           ((d->DmaIfEn & 1u) << 18) |
           ((gpi_mode ? 1u : 0u) << 17) |
           (smmu_ok << 16) |
           ((d->FailStage & 0xFu) << 12) |
           (d->Errl & 0xFFFu);
}

static VOID SbQupCaptureDiag(SB_QUP_SE_STATE *q, ULONG fail_stage, ULONG last_irq, BOOLEAN force) {
    if (!q) return;
    if (!force && q->Diag.FailStage != 0u) return;
    q->Diag.Valid = TRUE;
    if (fail_stage != 0u || force) q->Diag.FailStage = fail_stage;
    if (last_irq != 0u || force) q->Diag.LastIrq = last_irq;
    if (q->Se && q->ClocksUngated) {
        q->Diag.FwRev         = SbRd32(q->Se, GENI_FW_REVISION_RO);
        q->Diag.IfDisableRo   = SbRd32(q->Se, SE_GENI_IF_DISABLE_RO);
        q->Diag.DmaModeEn     = SbRd32(q->Se, SE_GENI_DMA_MODE_EN);
        q->Diag.GsiEventEn    = SbRd32(q->Se, SE_GSI_EVENT_EN);
        q->Diag.DmaIfEn       = SbRd32(q->Se, SE_DMA_IF_EN_RO);
        q->Diag.CgcCtrl       = SbRd32(q->Se, SE_GENI_CGC_CTRL);
        q->Diag.DmaGeneralCfg = SbRd32(q->Se, SE_DMA_GENERAL_CFG);
        q->Diag.ClkSel        = SbRd32(q->Se, SE_GENI_CLK_SEL);
        q->Diag.SerMClkCfg    = SbRd32(q->Se, GENI_SER_M_CLK_CFG);
        q->Diag.SclCounters   = SbRd32(q->Se, SE_I2C_SCL_COUNTERS);
        q->Diag.MIrqEn        = SbRd32(q->Se, SE_GENI_M_IRQ_EN);
        q->Diag.GeniStatus    = SbRd32(q->Se, SE_GENI_STATUS);
        q->Diag.GeniIos       = SbRd32(q->Se, SE_GENI_IOS);
    }
    q->Diag.Gpii = q->Gpii;
    if (q->Gpi && q->Gpii >= 1u && q->Gpii <= 4u) {
        q->Diag.Ch0State = (SbGpiRd(q, SB_GPI_CH_CNTXT(q->Gpii, 0u)) >> 20) & 0xFu;
        if (q->GpiPhys[1].QuadPart != 0) {
            ULONG tx_rp = SbGpiRd(q, SB_GPI_CH_CNTXT(q->Gpii, 0u) + 0x10u);
            q->Diag.TxDelta = ((tx_rp - (ULONG)q->GpiPhys[1].QuadPart) / SB_GPI_TRE_BYTES) & 0xFu;
        }
        if (q->GpiPhys[0].QuadPart != 0) {
            ULONG ev_rp = SbGpiRd(q, SB_GPI_EV_CNTXT(q->Gpii) + 0x10u);
            q->Diag.EvDelta = ((ev_rp - (ULONG)q->GpiPhys[0].QuadPart) / SB_GPI_TRE_BYTES) & 0xFu;
        }
        q->Diag.Errl = SbGpiRd(q, SB_GPI_ERRL(q->Gpii));
    }
}

static NTSTATUS SbGpiCmd(SB_QUP_SE_STATE *q, BOOLEAN is_ev, ULONG ch, ULONG opcode, ULONG want_state) {
    if (!q || q->Gpii < 1u || q->Gpii > 4u) return STATUS_INVALID_PARAMETER;
    ULONG src = is_ev ? SB_GPI_SRC_EV_CH_IRQ(q->Gpii) : SB_GPI_SRC_CH_IRQ(q->Gpii);
    ULONG bit = is_ev ? 1u : (1u << ch);
    SbGpiWr(q, is_ev ? SB_GPI_SRC_EV_CH_IRQ_CLR(q->Gpii) : SB_GPI_SRC_CH_IRQ_CLR(q->Gpii), bit);
    if (is_ev) {
        SbGpiWr(q, SB_GPI_EV_CMD(q->Gpii), (opcode << 24) | 0u); /* EV_CHID = 0 on QUPv3_2 (matching dada-ir/hardware.c) */
    } else {
        SbGpiWr(q, SB_GPI_CH_CMD(q->Gpii), (opcode << 24) | (ch & 0xFFu));
    }
    ULONG cntxt = is_ev ? SB_GPI_EV_CNTXT(q->Gpii) : SB_GPI_CH_CNTXT(q->Gpii, ch);
    if (opcode == 10u) { /* DE_ALLOC */
        for (ULONG i = 0; i < 1000u; i++) {
            ULONG v = SbGpiRd(q, src);
            if (v != MAXULONG && (v & bit)) return STATUS_SUCCESS;
            ULONG cv = SbGpiRd(q, cntxt);
            if (cv != MAXULONG && (((cv >> 20) & 0xFu) == 0u)) return STATUS_SUCCESS;
            SbSleepUs(50u);
        }
        q->GpiUncertain = TRUE;
        return STATUS_IO_TIMEOUT;
    }
    for (ULONG i = 0; i < 1000u; i++) {
        ULONG v = SbGpiRd(q, cntxt);
        if (v == MAXULONG) { q->GpiUncertain = TRUE; return STATUS_IO_DEVICE_ERROR; }
        ULONG st = (v >> 20) & 0xFu;
        if (st == want_state) return STATUS_SUCCESS;
        if (st == 0xFu) return STATUS_IO_DEVICE_ERROR;
        SbSleepUs(50u);
    }
    q->GpiUncertain = TRUE;
    return STATUS_IO_TIMEOUT;
}

static VOID SbGpiWriteTre(PUCHAR ring, ULONG idx, ULONG type, ULONG flags, ULONG w0, ULONG w1, ULONG w2) {
    PULONG w = (PULONG)(ring + (idx % SB_GPI_RING_ELEMS) * SB_GPI_TRE_BYTES);
    w[0] = w0;
    w[1] = w1;
    w[2] = w2;
    w[3] = (type << 16) | flags;
}

static NTSTATUS SbGpiStopAndFree(SB_QUP_SE_STATE *q) {
    const BOOLEAN pool_in_hw = (q->GpiEventOwned || q->GpiChanOwned[0] || q->GpiChanOwned[1]);
    if (!q->Gpi) {
        if ((!q->GpiUncertain || !pool_in_hw) && q->GpiPool) {
            MmFreeContiguousMemorySpecifyCache(q->GpiPool, SB_GPI_POOL_BYTES, MmNonCached);
            q->GpiPool = NULL;
            q->GpiPoolPhys.QuadPart = 0;
            for (ULONG i = 0; i < 5u; i++) {
                q->GpiBufs[i] = NULL;
                q->GpiPhys[i].QuadPart = 0;
            }
        }
        q->GpiMode = FALSE;
        return STATUS_SUCCESS;
    }
    if (!q->GpiUncertain && q->Gpii >= 1u && q->Gpii <= 4u) {
        if (q->GpiMasksSaved) {
            SbGpiWr(q, SB_GPI_TYPE_IRQ_MSK(q->Gpii), 0u);
        }
        if (q->Se && q->ClocksUngated && (SbRd32(q->Se, SE_GENI_STATUS) & 1u)) {
            for (ULONG cmd = 4u; cmd >= 2u && (SbRd32(q->Se, SE_GENI_STATUS) & 1u); cmd >>= 1) {
                SbWr32(q->Se, SE_GENI_M_CMD_CTRL_REG, cmd);
                for (ULONG i = 0u; i < 100u && (SbRd32(q->Se, SE_GENI_STATUS) & 1u); i++) {
                    SbSleepUs(50u);
                }
            }
        }
        for (ULONG n = 2u; n > 0u; n--) {
            ULONG ch = n - 1u;
            if (!q->GpiChanOwned[ch]) continue;
            ULONG st = (SbGpiRd(q, SB_GPI_CH_CNTXT(q->Gpii, ch)) >> 20) & 0xFu;
            if (st == 2u || st == 4u) (VOID)SbGpiCmd(q, FALSE, ch, 2u /* STOP */, 3u);
        }
        for (ULONG ch = 0; ch < 2u; ch++) {
            if (!q->GpiChanOwned[ch]) continue;
            (VOID)SbGpiCmd(q, FALSE, ch, 9u /* RESET */, 1u);
            NTSTATUS dst = SbGpiCmd(q, FALSE, ch, 10u /* DE_ALLOC */, 0u);
            ULONG cv = SbGpiRd(q, SB_GPI_CH_CNTXT(q->Gpii, ch));
            BOOLEAN ch_idle = NT_SUCCESS(dst) || (cv != MAXULONG && ((cv >> 20) & 0xFu) == 0u);
            if (ch_idle) {
                SbGpiWr(q, SB_GPI_CH_CNTXT(q->Gpii, ch) + 0x04u, 0u);
                SbGpiWr(q, SB_GPI_CH_CNTXT(q->Gpii, ch) + 0x08u, 0u);
                SbGpiWr(q, SB_GPI_CH_CNTXT(q->Gpii, ch) + 0x0Cu, 0u);
                q->GpiChanOwned[ch] = FALSE;
            } else {
                q->GpiUncertain = TRUE;
            }
        }
        if (q->GpiEventOwned) {
            (VOID)SbGpiCmd(q, TRUE, 0u, 9u, 1u);
            NTSTATUS est = SbGpiCmd(q, TRUE, 0u, 10u, 0u);
            ULONG evv = SbGpiRd(q, SB_GPI_EV_CNTXT(q->Gpii));
            BOOLEAN ev_idle = NT_SUCCESS(est) || (evv != MAXULONG && ((evv >> 20) & 0xFu) == 0u);
            if (ev_idle) {
                SbGpiWr(q, SB_GPI_EV_CNTXT(q->Gpii) + 0x04u, 0u);
                SbGpiWr(q, SB_GPI_EV_CNTXT(q->Gpii) + 0x08u, 0u);
                SbGpiWr(q, SB_GPI_EV_CNTXT(q->Gpii) + 0x0Cu, 0u);
                q->GpiEventOwned = FALSE;
            } else {
                q->GpiUncertain = TRUE;
            }
        }
        /* If STOP timed out earlier yet RESET+DE_ALLOC cleanly returned CH0/CH1/EV to state 0, clear GpiUncertain */
        if (q->GpiUncertain && !q->GpiEventOwned && !q->GpiChanOwned[0] && !q->GpiChanOwned[1]) {
            ULONG ch0 = (SbGpiRd(q, SB_GPI_CH_CNTXT(q->Gpii, 0u)) >> 20) & 0xFu;
            ULONG ch1 = (SbGpiRd(q, SB_GPI_CH_CNTXT(q->Gpii, 1u)) >> 20) & 0xFu;
            ULONG ev  = (SbGpiRd(q, SB_GPI_EV_CNTXT(q->Gpii)) >> 20) & 0xFu;
            if (ch0 == 0u && ch1 == 0u && ev == 0u) {
                q->GpiUncertain = FALSE;
            }
        }
        if (q->GpiMasksSaved) {
            SbGpiWr(q, SB_GPI_SRC_CH_IRQ_CLR(q->Gpii), 3u);
            SbGpiWr(q, SB_GPI_SRC_EV_CH_IRQ_CLR(q->Gpii), 1u);
            SbGpiWr(q, SB_GPI_SRC_IEOB_IRQ_CLR(q->Gpii), 1u);
            SbGpiWr(q, SB_GPI_GLOB_IRQ_CLR(q->Gpii), SbGpiRd(q, SB_GPI_GLOB_IRQ_STTS(q->Gpii)));
            const ULONG offs[6] = {
                SB_GPI_TYPE_IRQ_MSK(q->Gpii), SB_GPI_SRC_CH_IRQ_MSK(q->Gpii),
                SB_GPI_SRC_EV_IRQ_MSK(q->Gpii), SB_GPI_SRC_IEOB_MSK(q->Gpii),
                SB_GPI_GLOB_IRQ_EN(q->Gpii), SB_GPI_GPII_IRQ_EN(q->Gpii)
            };
            for (ULONG i = 0; i < 6u; i++) SbGpiWr(q, offs[i], q->SavedGpiMasks[i]);
            q->GpiMasksSaved = FALSE;
        }
        if (q->Se && q->ClocksUngated) {
            SbWr32(q->Se, SE_GSI_EVENT_EN, 0u);
            SbWr32(q->Se, SE_GENI_DMA_MODE_EN, SbRd32(q->Se, SE_GENI_DMA_MODE_EN) & ~1u);
        }
    }
    SbUnmapMmio(&q->Gpi, SB_QUP2_GPI_MAP_SIZE);
    if ((!q->GpiUncertain || (!q->GpiEventOwned && !q->GpiChanOwned[0] && !q->GpiChanOwned[1])) && q->GpiPool) {
        MmFreeContiguousMemorySpecifyCache(q->GpiPool, SB_GPI_POOL_BYTES, MmNonCached);
        q->GpiPool = NULL;
        q->GpiPoolPhys.QuadPart = 0;
        for (ULONG i = 0; i < 5u; i++) {
            q->GpiBufs[i] = NULL;
            q->GpiPhys[i].QuadPart = 0;
        }
    }
    q->GpiMode = FALSE;
    return STATUS_SUCCESS;
}

static NTSTATUS SbGpiStart(SB_QUP_SE_STATE *q, ULONG se_index) {
    q->SeIndex = se_index;
    if (!q->Se || !q->ClocksUngated || q->GpiUncertain || q->GpiPool != NULL) {
        return STATUS_INVALID_DEVICE_STATE;
    }

    /* Validate IF_DISABLE_RO (0x06C): bit 1 DMA_IF_DISABLE must be 0 to use GPI DMA */
    ULONG if_dis_init = SbRd32(q->Se, SE_GENI_IF_DISABLE_RO);
    if ((if_dis_init & 2u) != 0u) {
        SbQupCaptureDiag(q, 3u, 0u, TRUE);
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    NTSTATUS st = DadaIspSmmuMapQup2Gpi();
    q->Diag.SmmuStatus = st;
    if (!NT_SUCCESS(st)) {
        SbQupCaptureDiag(q, 1u, (ULONG)st, TRUE);
        return st;
    }
    q->Diag.SmmuMapped = TRUE;

    q->Gpi = SbMapMmio(SB_QUP2_GPI_BASE_PHYS, SB_QUP2_GPI_MAP_SIZE, FALSE);
    if (!q->Gpi) {
        SbQupCaptureDiag(q, 4u, 0u, TRUE);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    /* Allocate single 4KB aligned contiguous pool (ev+0, tx+256, rx+512, txdata+768, rxdata+1024) matching dada-ir/hardware.c */
    PHYSICAL_ADDRESS lo, hi, bd;
    lo.QuadPart = 0; hi.QuadPart = MAXULONG; bd.QuadPart = 0;
    q->GpiPool = MmAllocateContiguousMemorySpecifyCache(SB_GPI_POOL_BYTES, lo, hi, bd, MmNonCached);
    if (!q->GpiPool) {
        st = STATUS_INSUFFICIENT_RESOURCES;
        SbQupCaptureDiag(q, 5u, 0u, TRUE);
        goto fail;
    }
    q->GpiPoolPhys = MmGetPhysicalAddress(q->GpiPool);
    if (q->GpiPoolPhys.QuadPart == 0 || q->GpiPoolPhys.HighPart != 0 ||
        (q->GpiPoolPhys.LowPart & 0xFFFu) != 0u) {
        st = STATUS_DEVICE_CONFIGURATION_ERROR;
        SbQupCaptureDiag(q, 5u, 0u, TRUE);
        goto fail;
    }
    RtlZeroMemory(q->GpiPool, SB_GPI_POOL_BYTES);
    {
        static const ULONG kPoolOffs[5] = {
            SB_GPI_POOL_EV_OFF, SB_GPI_POOL_TX_OFF, SB_GPI_POOL_RX_OFF,
            SB_GPI_POOL_TXDATA_OFF, SB_GPI_POOL_RXDATA_OFF
        };
        for (ULONG i = 0; i < 5u; i++) {
            q->GpiBufs[i] = (PUCHAR)q->GpiPool + kPoolOffs[i];
            q->GpiPhys[i].QuadPart = q->GpiPoolPhys.QuadPart + (LONGLONG)kPoolOffs[i];
        }
    }
    KeMemoryBarrier();

    /* Claim a free dynamic GPII instance (1..4 per dada.dtb gpii-mask=0x1e); NEVER touch GPII 0 (0x00810000) or SE7 (dada-ir) */
    ULONG inst = 1u;
    for (; inst <= 4u; inst++) {
        ULONG ee = SbGpiRd(q, SB_GPI_EE_STATUS(inst));
        if (ee == MAXULONG || (ee & 1u) == 0u) continue;
        ULONG tx_st = (SbGpiRd(q, SB_GPI_CH_CNTXT(inst, 0u)) >> 20) & 0xFu;
        ULONG rx_st = (SbGpiRd(q, SB_GPI_CH_CNTXT(inst, 1u)) >> 20) & 0xFu;
        ULONG ev_st = (SbGpiRd(q, SB_GPI_EV_CNTXT(inst)) >> 20) & 0xFu;
        if (tx_st == 0u && rx_st == 0u && ev_st == 0u) {
            q->GpiUncertain = FALSE;
            break;
        }
    }
    if (inst > 4u) {
        ULONG expected_scratch0 = (GENI_PROTO_I2C << 4) | (se_index & 0xFu);
        for (ULONG r = 1u; r <= 4u; r++) {
            ULONG ee = SbGpiRd(q, SB_GPI_EE_STATUS(r));
            if (ee == MAXULONG || (ee & 1u) == 0u) continue;
            ULONG scratch0 = SbGpiRd(q, SB_GPI_CH_SCRATCH(r, 0u));
            /* Critical GPII safety: only reclaim stale slot owned by THIS SE (I2C proto + se_index), NEVER SE7 (dada-ir) */
            if (scratch0 == MAXULONG || (scratch0 & 0x0Fu) == 7u || (scratch0 & 0xFFu) != expected_scratch0) {
                continue;
            }
            q->Gpii = r;
            for (ULONG ch = 0; ch < 2u; ch++) {
                ULONG cst = (SbGpiRd(q, SB_GPI_CH_CNTXT(r, ch)) >> 20) & 0xFu;
                if (cst == 2u || cst == 4u) (VOID)SbGpiCmd(q, FALSE, ch, 2u /* STOP */, 3u);
                (VOID)SbGpiCmd(q, FALSE, ch, 9u /* RESET */, 1u);
                (VOID)SbGpiCmd(q, FALSE, ch, 10u /* DE_ALLOC */, 0u);
                SbGpiWr(q, SB_GPI_CH_CNTXT(r, ch) + 0x04u, 0u);
                SbGpiWr(q, SB_GPI_CH_CNTXT(r, ch) + 0x08u, 0u);
                SbGpiWr(q, SB_GPI_CH_CNTXT(r, ch) + 0x0Cu, 0u);
            }
            (VOID)SbGpiCmd(q, TRUE, 0u, 9u, 1u);
            (VOID)SbGpiCmd(q, TRUE, 0u, 10u, 0u);
            SbGpiWr(q, SB_GPI_EV_CNTXT(r) + 0x04u, 0u);
            SbGpiWr(q, SB_GPI_EV_CNTXT(r) + 0x08u, 0u);
            SbGpiWr(q, SB_GPI_EV_CNTXT(r) + 0x0Cu, 0u);
            ULONG tx_st = (SbGpiRd(q, SB_GPI_CH_CNTXT(r, 0u)) >> 20) & 0xFu;
            ULONG rx_st = (SbGpiRd(q, SB_GPI_CH_CNTXT(r, 1u)) >> 20) & 0xFu;
            ULONG ev_st = (SbGpiRd(q, SB_GPI_EV_CNTXT(r)) >> 20) & 0xFu;
            if (tx_st == 0u && rx_st == 0u && ev_st == 0u) { inst = r; q->GpiUncertain = FALSE; break; }
            q->Gpii = 0u;
        }
    }
    if (inst > 4u) {
        st = STATUS_DEVICE_BUSY;
        SbQupCaptureDiag(q, 7u, 0u, TRUE);
        goto fail;
    }
    q->Gpii = inst;

    /* Ensure serial clock is enabled before canceling any stale GENI command */
    SbWr32(q->Se, SE_GENI_CLK_SEL, 0u);
    SbWr32(q->Se, GENI_SER_M_CLK_CFG, (2u << 4) | 1u);
    if (SbRd32(q->Se, SE_GENI_STATUS) & 1u) {
        for (ULONG cmd = 4u; cmd >= 2u && (SbRd32(q->Se, SE_GENI_STATUS) & 1u); cmd >>= 1) {
            SbWr32(q->Se, SE_GENI_M_CMD_CTRL_REG, cmd);
            for (ULONG i = 0u; i < 100u && (SbRd32(q->Se, SE_GENI_STATUS) & 1u); i++) {
                SbSleepUs(50u);
            }
        }
    }

    /* Configure SE into GSI/GPI DMA mode (matching dada-ir/hardware.c:480-499 & hummer_spi.c) */
    SbWr32(q->Se, GENI_FORCE_DEFAULT_REG, 1u);
    SbSleepUs(100u);
    SbWr32(q->Se, SE_GSI_EVENT_EN, 0u);
    SbWr32(q->Se, SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFFu);
    SbWr32(q->Se, SE_GENI_S_IRQ_CLEAR, 0xFFFFFFFFu);
    SbWr32(q->Se, SE_DMA_TX_IRQ_CLR, 0xFFFFFFFFu);
    SbWr32(q->Se, SE_DMA_RX_IRQ_CLR, 0xFFFFFFFFu);
    SbWr32(q->Se, SE_GENI_CGC_CTRL, SbRd32(q->Se, SE_GENI_CGC_CTRL) | 0x7Fu);
    SbWr32(q->Se, SE_DMA_GENERAL_CFG, SbRd32(q->Se, SE_DMA_GENERAL_CFG) | 0xFu);
    SbWr32(q->Se, GENI_OUTPUT_CTRL, 0x7Fu);
    SbWr32(q->Se, SE_IRQ_EN, 0u);
    SbWr32(q->Se, SE_GENI_M_IRQ_EN, (SbRd32(q->Se, SE_GENI_M_IRQ_EN) | 0x33C0007Eu | GENI_M_ERRORS) & ~0x4C000001u);
    SbWr32(q->Se, SE_GENI_S_IRQ_EN, SbRd32(q->Se, SE_GENI_S_IRQ_EN) & ~1u);
    SbWr32(q->Se, SE_GENI_DMA_MODE_EN, SbRd32(q->Se, SE_GENI_DMA_MODE_EN) | 1u);
    SbWr32(q->Se, SE_GSI_EVENT_EN, SbRd32(q->Se, SE_GSI_EVENT_EN) | 0xFu);
    SbWr32(q->Se, SE_GENI_CLK_SEL, 0u);
    SbWr32(q->Se, GENI_SER_M_CLK_CFG, (2u << 4) | 1u);
    SbWr32(q->Se, SE_I2C_SCL_COUNTERS, (5u << 20) | (11u << 10) | 22u);

    /* Read back & validate GENI GPI configuration (matching dada-ir/hardware.c:495) */
    {
        ULONG if_dis  = SbRd32(q->Se, SE_GENI_IF_DISABLE_RO);
        ULONG dma_en  = SbRd32(q->Se, SE_GENI_DMA_MODE_EN);
        ULONG gsi_ev  = SbRd32(q->Se, SE_GSI_EVENT_EN);
        ULONG cgc     = SbRd32(q->Se, SE_GENI_CGC_CTRL);
        ULONG dma_cfg = SbRd32(q->Se, SE_DMA_GENERAL_CFG);
        ULONG clk_sel = SbRd32(q->Se, SE_GENI_CLK_SEL);
        ULONG ser_clk = SbRd32(q->Se, GENI_SER_M_CLK_CFG);
        if ((if_dis & 2u) != 0u ||
            (dma_en & 1u) == 0u ||
            (gsi_ev & 0xFu) != 0xFu ||
            (cgc & 0x7Fu) != 0x7Fu ||
            (dma_cfg & 0xFu) != 0xFu ||
            clk_sel != 0u ||
            (ser_clk & 1u) == 0u) {
            st = STATUS_IO_DEVICE_ERROR;
            SbQupCaptureDiag(q, 6u, 0u, TRUE);
            goto fail;
        }
    }

    const ULONG offs[6] = {
        SB_GPI_TYPE_IRQ_MSK(inst), SB_GPI_SRC_CH_IRQ_MSK(inst),
        SB_GPI_SRC_EV_IRQ_MSK(inst), SB_GPI_SRC_IEOB_MSK(inst),
        SB_GPI_GLOB_IRQ_EN(inst), SB_GPI_GPII_IRQ_EN(inst)
    };
    const ULONG vals[6] = { 0u, 3u, 1u, 1u, 0u, 0u };
    for (ULONG i = 0; i < 6u; i++) {
        q->SavedGpiMasks[i] = SbGpiRd(q, offs[i]);
        if (q->SavedGpiMasks[i] == MAXULONG) {
            st = STATUS_IO_DEVICE_ERROR;
            SbQupCaptureDiag(q, 8u, 0u, TRUE);
            goto fail;
        }
    }
    q->GpiMasksSaved = TRUE;
    for (ULONG i = 0; i < 6u; i++) SbGpiWr(q, offs[i], vals[i]);
    SbGpiWr(q, SB_GPI_SRC_CH_IRQ_CLR(inst), 3u);
    SbGpiWr(q, SB_GPI_SRC_EV_CH_IRQ_CLR(inst), 1u);
    SbGpiWr(q, SB_GPI_SRC_IEOB_IRQ_CLR(inst), 1u);
    SbGpiWr(q, SB_GPI_GLOB_IRQ_CLR(inst), SbGpiRd(q, SB_GPI_GLOB_IRQ_STTS(inst)));
    q->GpiErrBefore = SbGpiRd(q, SB_GPI_ERRL(inst));

    st = SbGpiCmd(q, TRUE, 0u, 0u /* ALLOCATE */, 1u);
    if (!NT_SUCCESS(st)) { SbQupCaptureDiag(q, 8u, 0u, TRUE); goto fail; }
    q->GpiEventOwned = TRUE;

    {
        ULONG evb = SB_GPI_EV_CNTXT(inst);
        ULONG ev_keep = SbGpiRd(q, evb + 0x00u) & 0x00F00000u;
        SbGpiWr(q, evb + 0x00u, ev_keep | (SB_GPI_TRE_BYTES << 24) | (1u << 16) | 2u);
        SbGpiWr(q, evb + 0x04u, SB_GPI_RING_BYTES);
        SbGpiWr(q, evb + 0x08u, (ULONG)q->GpiPhys[0].QuadPart);
        SbGpiWr(q, evb + 0x0Cu, (ULONG)((ULONGLONG)q->GpiPhys[0].QuadPart >> 32));
        SbGpiWr(q, SB_GPI_EV_DB(inst) + 4u, (ULONG)((ULONGLONG)q->GpiPhys[0].QuadPart >> 32));
        for (ULONG off = 0x20u; off <= 0x34u; off += 4u) {
            SbGpiWr(q, evb + off, 0u);
        }
        q->EvRp = 0u;
        q->EvWp = SB_GPI_RING_ELEMS - 1u;
        SbGpiWr(q, SB_GPI_EV_DB(inst), (ULONG)(q->GpiPhys[0].QuadPart + q->EvWp * SB_GPI_TRE_BYTES));
    }

    for (ULONG ch = 0; ch < 2u; ch++) {
        st = SbGpiCmd(q, FALSE, ch, 0u /* ALLOCATE */, 1u);
        if (!NT_SUCCESS(st)) { SbQupCaptureDiag(q, 8u, 0u, TRUE); goto fail; }
        q->GpiChanOwned[ch] = TRUE;

        ULONG cb = SB_GPI_CH_CNTXT(inst, ch);
        ULONG keep = SbGpiRd(q, cb + 0x00u) & 0x00F00000u;
        ULONGLONG rpa = (ULONGLONG)q->GpiPhys[1u + ch].QuadPart;
        SbGpiWr(q, cb + 0x00u, keep | (SB_GPI_TRE_BYTES << 24) | (ch == 0u ? 8u : 0u) | 2u);
        SbGpiWr(q, cb + 0x04u, SB_GPI_RING_BYTES);
        SbGpiWr(q, cb + 0x08u, (ULONG)rpa);
        SbGpiWr(q, cb + 0x0Cu, (ULONG)(rpa >> 32));
        SbGpiWr(q, SB_GPI_CH_DB(inst, ch) + 4u, (ULONG)(rpa >> 32));
        for (ULONG off = 0x20u; off <= 0x34u; off += 4u) {
            SbGpiWr(q, cb + off, 0u);
        }
        /* SCRATCH0: pair_ch[19:16] | proto[7:4]=3 (I2C) | se_id[3:0] */
        SbGpiWr(q, SB_GPI_CH_SCRATCH(inst, ch) + 0x0u, ((ch ? 0u : 1u) << 16) | (GENI_PROTO_I2C << 4) | (se_index & 0xFu));
        SbGpiWr(q, SB_GPI_CH_SCRATCH(inst, ch) + 0x4u, 0u);
        SbGpiWr(q, SB_GPI_CH_SCRATCH(inst, ch) + 0x8u, 0u);
        SbGpiWr(q, SB_GPI_CH_SCRATCH(inst, ch) + 0xCu, 0u);
        SbGpiWr(q, SB_GPI_CH_QOS(inst, ch), 1u);
    }

    for (ULONG ch = 0; ch < 2u; ch++) {
        st = SbGpiCmd(q, FALSE, ch, 1u /* START */, 2u);
        if (!NT_SUCCESS(st)) { SbQupCaptureDiag(q, 8u, 0u, TRUE); goto fail; }
    }

    ULONG err_after = SbGpiRd(q, SB_GPI_ERRL(inst));
    if (q->GpiErrBefore == MAXULONG || err_after != q->GpiErrBefore) {
        st = STATUS_IO_DEVICE_ERROR;
        SbQupCaptureDiag(q, 9u, err_after, TRUE);
        goto fail;
    }

    q->TxWp = 0u;
    q->RxWp = 0u;
    q->GpiMode = TRUE;
    SbQupCaptureDiag(q, 0u, 0u, FALSE);
    return STATUS_SUCCESS;

fail:
    (VOID)SbGpiStopAndFree(q);
    return st;
}

static NTSTATUS SbGpiPollDone(SB_QUP_SE_STATE *q, BOOLEAN wait_tx, BOOLEAN wait_rx, PULONG out_irq) {
    BOOLEAN tx_done = !wait_tx, rx_done = !wait_rx;
    NTSTATUS err_st = STATUS_SUCCESS;
    ULONG last_ev = 0u;
    ULONG rx_got = 0u;
    ULONG qup_irq = 0u;

    for (ULONG tries = 0; tries < 120u; tries++) {
        ULONG hw_ptr = SbGpiRd(q, SB_GPI_EV_CNTXT(q->Gpii) + 0x10u);
        ULONG delta = hw_ptr - (ULONG)q->GpiPhys[0].QuadPart;
        if (delta < SB_GPI_RING_BYTES && (delta % SB_GPI_TRE_BYTES) == 0u) {
            ULONG hw_idx = delta / SB_GPI_TRE_BYTES;
            ULONG guard = 0u;
            while (q->EvRp != hw_idx && guard++ < SB_GPI_RING_ELEMS) {
                KeMemoryBarrier();
                PULONG ev = (PULONG)((PUCHAR)q->GpiBufs[0] + q->EvRp * SB_GPI_TRE_BYTES);
                ULONG w0 = ev[0], w2 = ev[2], w3 = ev[3];
                ULONG type = (w3 >> 16) & 0xFFu;
                ULONG ch   = (w3 >> 24) & 0xFFu;
                ULONG code = (w2 >> 24) & 0xFFu;
                q->EvRp = (q->EvRp + 1u) % SB_GPI_RING_ELEMS;
                q->EvWp = (q->EvWp + 1u) % SB_GPI_RING_ELEMS;
                SbGpiWr(q, SB_GPI_EV_DB(q->Gpii), (ULONG)(q->GpiPhys[0].QuadPart + q->EvWp * SB_GPI_TRE_BYTES));

                if (type == 0x24u || type == SB_GPI_EV_I2C_STATUS) {
                    /* GPI_QUP_NOTIFY (0x24): w0 holds GENI M_IRQ_STATUS (bit 10 = GP_IRQ_1 = NACK) */
                    qup_irq |= w0;
                    last_ev = (0x50u << 24) | (w0 & 0x00FFFFFFu);
                    if (w0 & GENI_M_GP_IRQ_1) err_st = STATUS_NO_SUCH_DEVICE;
                    else if (w0 & GENI_M_ERRORS) err_st = STATUS_IO_DEVICE_ERROR;
                } else if (type == SB_GPI_EV_XFER_COMPLETE) {
                    if (!qup_irq) {
                        last_ev = (0x40u << 24) | ((code & 0xFFu) << 16) | ((w2 & 0xFFu) << 8) | (ch & 0xFFu);
                    }
                    if (code != SB_GPI_TCE_SUCCESS && code != SB_GPI_TCE_EOT && code != SB_GPI_TCE_EOB) {
                        if (NT_SUCCESS(err_st)) err_st = STATUS_IO_DEVICE_ERROR;
                    }
                    if (ch == 0u) tx_done = TRUE;
                    else if (ch == 1u) {
                        rx_got = w2 & 0xFFFFFFu;
                        rx_done = TRUE;
                    }
                }
            }
        }
        if (tx_done && rx_done) {
            if (NT_SUCCESS(err_st) && wait_rx && rx_got == 0u) {
                err_st = STATUS_NO_SUCH_DEVICE;
            }
            if (NT_SUCCESS(err_st)) {
                q->Diag.FailStage = 0u;
            } else {
                SbQupCaptureDiag(q, 10u, last_ev, TRUE);
            }
            if (out_irq) *out_irq = last_ev;
            return err_st;
        }
        if (tries < 80u) {
            KeStallExecutionProcessor(25u);
        } else {
            SbSleepUs(250u);
        }
    }
    SbQupCaptureDiag(q, 10u, last_ev, TRUE);
    if (out_irq) {
        if (last_ev) {
            *out_irq = last_ev;
        } else if (q->Diag.Errl != q->GpiErrBefore && q->Diag.Errl != 0u) {
            *out_irq = q->Diag.Errl;
        } else {
            *out_irq = SbPackGpiIrqWord(&q->Diag);
        }
    }
    return STATUS_IO_TIMEOUT;
}

static VOID SbGpiRecoverIfError(SB_QUP_SE_STATE *q) {
    if (!q || !q->Gpi || q->Gpii < 1u || q->Gpii > 4u) return;
    ULONG st0 = (SbGpiRd(q, SB_GPI_CH_CNTXT(q->Gpii, 0u)) >> 20) & 0xFu;
    ULONG st1 = (SbGpiRd(q, SB_GPI_CH_CNTXT(q->Gpii, 1u)) >> 20) & 0xFu;
    /* Qualcomm GPI transitions to 0xD (STOP_IN_ERROR) on I2C NACK as well as 0xF (ERROR);
     * both halt the channel until STOP/RESET/DE_ALLOC + re-START. */
    if (st0 != 2u || st1 != 2u) {
        ULONG se_idx = q->SeIndex;
        (VOID)SbGpiStopAndFree(q);
        if (!q->GpiUncertain) {
            (VOID)SbGpiStart(q, se_idx);
        }
    }
}

static NTSTATUS SbGpiI2cWrite(SB_QUP_SE_STATE *q, UCHAR slave7, const UCHAR *tx, ULONG tx_len, BOOLEAN stretch, PULONG out_irq) {
    if (tx_len == 0u || tx_len > SB_GPI_DATA_BYTES) return STATUS_INVALID_PARAMETER;
    SbGpiRecoverIfError(q);
    if (!q->GpiMode) return STATUS_IO_DEVICE_ERROR;
    RtlCopyMemory(q->GpiBufs[3], tx, tx_len);
    KeMemoryBarrier();

    ULONG t0 = q->TxWp;
    ULONG t1 = (t0 + 1u) % SB_GPI_RING_ELEMS;
    ULONG t2 = (t0 + 2u) % SB_GPI_RING_ELEMS;
    /* CONFIG0: t_low=11, t_high=5, t_cycle=22, TX_PACK|RX_PACK, clk_div=2 (400 kHz from 19.2 MHz TCXO) */
    SbGpiWriteTre((PUCHAR)q->GpiBufs[1], t0, SB_GPI_TRE_CONFIG0, SB_GPI_TRE_CHAIN,
                  11u | (5u << 8) | (22u << 16) | (3u << 24), 0u, 2u);
    /* GO: I2C_WRITE (1), slave7, optional stretch */
    SbGpiWriteTre((PUCHAR)q->GpiBufs[1], t1, SB_GPI_TRE_GO, SB_GPI_TRE_CHAIN,
                  GENI_I2C_WRITE | ((ULONG)slave7 << 8) | (stretch ? (1u << 26) : 0u), 0u, 0u);
    /* DMA TX */
    SbGpiWriteTre((PUCHAR)q->GpiBufs[1], t2, SB_GPI_TRE_DMA, SB_GPI_TRE_IEOT,
                  (ULONG)q->GpiPhys[3].QuadPart, (ULONG)((ULONGLONG)q->GpiPhys[3].QuadPart >> 32), tx_len);
    q->TxWp = (t0 + 3u) % SB_GPI_RING_ELEMS;
    KeMemoryBarrier();
    SbGpiWr(q, SB_GPI_CH_DB(q->Gpii, 0u), (ULONG)(q->GpiPhys[1].QuadPart + q->TxWp * SB_GPI_TRE_BYTES));
    NTSTATUS st = SbGpiPollDone(q, TRUE, FALSE, out_irq);
    if ((st == STATUS_IO_TIMEOUT || st == STATUS_IO_DEVICE_ERROR || st == STATUS_NO_SUCH_DEVICE) && !q->GpiRetried) {
        /* Cold-boot QUPv3_2 SE0/SE1 GPI channel can stall or NACK on its first transaction; reset & retry once */
        ULONG se_idx = q->SeIndex;
        q->GpiRetried = TRUE;
        (VOID)SbGpiStopAndFree(q);
        SbSleepUs(500u);
        if (!q->GpiUncertain && NT_SUCCESS(SbGpiStart(q, se_idx))) {
            q->GpiRetried = TRUE;
            RtlCopyMemory(q->GpiBufs[3], tx, tx_len);
            KeMemoryBarrier();
            t0 = q->TxWp;
            t1 = (t0 + 1u) % SB_GPI_RING_ELEMS;
            t2 = (t0 + 2u) % SB_GPI_RING_ELEMS;
            SbGpiWriteTre((PUCHAR)q->GpiBufs[1], t0, SB_GPI_TRE_CONFIG0, SB_GPI_TRE_CHAIN,
                          11u | (5u << 8) | (22u << 16) | (3u << 24), 0u, 2u);
            SbGpiWriteTre((PUCHAR)q->GpiBufs[1], t1, SB_GPI_TRE_GO, SB_GPI_TRE_CHAIN,
                          GENI_I2C_WRITE | ((ULONG)slave7 << 8) | (stretch ? (1u << 26) : 0u), 0u, 0u);
            SbGpiWriteTre((PUCHAR)q->GpiBufs[1], t2, SB_GPI_TRE_DMA, SB_GPI_TRE_IEOT,
                          (ULONG)q->GpiPhys[3].QuadPart, (ULONG)((ULONGLONG)q->GpiPhys[3].QuadPart >> 32), tx_len);
            q->TxWp = (t0 + 3u) % SB_GPI_RING_ELEMS;
            KeMemoryBarrier();
            SbGpiWr(q, SB_GPI_CH_DB(q->Gpii, 0u), (ULONG)(q->GpiPhys[1].QuadPart + q->TxWp * SB_GPI_TRE_BYTES));
            st = SbGpiPollDone(q, TRUE, FALSE, out_irq);
        }
    }
    return st;
}

static NTSTATUS SbGpiI2cRead(SB_QUP_SE_STATE *q, UCHAR slave7, PUCHAR out, ULONG rx_len, PULONG out_irq) {
    if (rx_len == 0u || rx_len > SB_GPI_DATA_BYTES) return STATUS_INVALID_PARAMETER;
    SbGpiRecoverIfError(q);
    if (!q->GpiMode) return STATUS_IO_DEVICE_ERROR;
    RtlZeroMemory(q->GpiBufs[4], rx_len);
    KeMemoryBarrier();

    ULONG r0 = q->RxWp;
    ULONG t0 = q->TxWp;
    /* RX DMA TRE gets IEOT; TX GO TRE for I2C_READ uses LINK only (matching Linux gpi.c) */
    SbGpiWriteTre((PUCHAR)q->GpiBufs[2], r0, SB_GPI_TRE_DMA, SB_GPI_TRE_IEOT,
                  (ULONG)q->GpiPhys[4].QuadPart, (ULONG)((ULONGLONG)q->GpiPhys[4].QuadPart >> 32), rx_len);
    SbGpiWriteTre((PUCHAR)q->GpiBufs[1], t0, SB_GPI_TRE_GO, SB_GPI_TRE_LINK,
                  GENI_I2C_READ | ((ULONG)slave7 << 8), 0u, rx_len);
    q->RxWp = (r0 + 1u) % SB_GPI_RING_ELEMS;
    q->TxWp = (t0 + 1u) % SB_GPI_RING_ELEMS;
    KeMemoryBarrier();
    SbGpiWr(q, SB_GPI_CH_DB(q->Gpii, 1u), (ULONG)(q->GpiPhys[2].QuadPart + q->RxWp * SB_GPI_TRE_BYTES));
    SbGpiWr(q, SB_GPI_CH_DB(q->Gpii, 0u), (ULONG)(q->GpiPhys[1].QuadPart + q->TxWp * SB_GPI_TRE_BYTES));
    NTSTATUS st = SbGpiPollDone(q, FALSE, TRUE, out_irq);
    if (NT_SUCCESS(st)) {
        KeMemoryBarrier();
        RtlCopyMemory(out, q->GpiBufs[4], rx_len);
    } else {
        SbGpiRecoverIfError(q);
    }
    return st;
}

static VOID SbGpiI2cStopOnBus(SB_QUP_SE_STATE *q) {
    ULONG st0 = (SbGpiRd(q, SB_GPI_CH_CNTXT(q->Gpii, 0u)) >> 20) & 0xFu;
    if (st0 != 2u) {
        SbGpiRecoverIfError(q);
        return;
    }
    ULONG t0 = q->TxWp;
    SbGpiWriteTre((PUCHAR)q->GpiBufs[1], t0, SB_GPI_TRE_GO, SB_GPI_TRE_IEOT, 7u /* I2C_STOP_ON_BUS */, 0u, 0u);
    q->TxWp = (t0 + 1u) % SB_GPI_RING_ELEMS;
    KeMemoryBarrier();
    SbGpiWr(q, SB_GPI_CH_DB(q->Gpii, 0u), (ULONG)(q->GpiPhys[1].QuadPart + q->TxWp * SB_GPI_TRE_BYTES));
    (VOID)SbGpiPollDone(q, TRUE, FALSE, NULL);
    SbGpiRecoverIfError(q);
}

/* ---- QUPv3_2 SE0 (0x00880000) & SE1 (0x00884000) GENI I2C (GPI DMA + FIFO) Transport ---- */
static NTSTATUS SbQupSeAcquire(SB_QUP_SE_STATE *q, const DADA_LENS_DESC *lens, PUCHAR gcc, PUCHAR tlmm, PUCHAR se) {
    RtlZeroMemory(q, sizeof(*q));
    const DADA_QUP_SE_DESC *qd = DadaSensorGetQupSeDesc(lens->bus_type);
    if (!qd || !gcc || !tlmm || !se) return STATUS_INVALID_PARAMETER;

    q->Gcc  = gcc;
    q->Tlmm = tlmm;
    q->Se   = se;

    /* 1. Vote SE-specific bit + ref-counted shared CORE/AHB [3:0] under PlatformGccVoteLockAcquire FIRST (matching uart.c) */
    NTSTATUS st = STATUS_SUCCESS;
    {
        PLATFORM_LOCK_GUARD gcc_guard = {0};
        st = PlatformGccVoteLockAcquire(&gcc_guard);
        if (!NT_SUCCESS(st)) goto fail;
        ULONG cur = SbRd32(gcc, qd->gcc_vote_reg);
        ULONG shared_want = (qd->gcc_vote_mask & SB_QUP2_SHARED_VOTE_MASK);
        ULONG se_bit = qd->gcc_se_vote_bit;
        ULONG set_bits = 0u;

        if (gQup2SharedVoteRef == 0u) {
            ULONG missing_shared = shared_want & ~cur;
            gQup2SavedSharedBits = missing_shared;
            set_bits |= missing_shared;
        }
        gQup2SharedVoteRef++;
        q->SharedRefHeld = TRUE;

        if ((cur & se_bit) == 0u) {
            set_bits |= se_bit;
            q->SavedSeVoteBit = se_bit;
        }
        if (set_bits != 0u) {
            SbWr32(gcc, qd->gcc_vote_reg, cur | set_bits);
        }
        {
            /* AuxiliaryOS/XBL can leave QUP2 M/S AHB CBCR BIT1 (HW_CTL) set, breaking QUPv3_2 GPI DMA (cf. UEFI r71 5eee959). */
            ULONG mahb0 = SbRd32(gcc, qd->gcc_halt_m_ahb);
            ULONG sahb0 = SbRd32(gcc, qd->gcc_halt_s_ahb);
            if ((mahb0 & 2u) != 0u) {
                SbWr32(gcc, qd->gcc_halt_m_ahb, mahb0 & ~2u);
            }
            if ((sahb0 & 2u) != 0u) {
                SbWr32(gcc, qd->gcc_halt_s_ahb, sahb0 & ~2u);
            }
        }
        q->ClocksVoted = TRUE;
        NTSTATUS rel_st = PlatformLockRelease(&gcc_guard);
        if (!NT_SUCCESS(rel_st)) { st = rel_st; goto fail; }
    }

    for (ULONG i = 0; i < 300u; i++) {
        ULONG core   = SbRd32(gcc, qd->gcc_halt_core);
        ULONG sahb   = SbRd32(gcc, qd->gcc_halt_s_ahb);
        ULONG mahb   = SbRd32(gcc, qd->gcc_halt_m_ahb);
        ULONG core2x = SbRd32(gcc, SB_GCC_QUP2_HALT_CORE_2X);
        ULONG sclk   = SbRd32(gcc, qd->gcc_halt_se);
        if ((core & SB_GCC_CLK_OFF) == 0u &&
            (core2x & SB_GCC_CLK_OFF) == 0u &&
            ((sahb & 2u) != 0u || (sahb & SB_GCC_CLK_OFF) == 0u) &&
            ((mahb & 2u) != 0u || (mahb & SB_GCC_CLK_OFF) == 0u) &&
            (sclk & SB_GCC_CLK_OFF) == 0u) {
            st = STATUS_SUCCESS;
            break;
        }
        st = STATUS_IO_TIMEOUT;
        SbSleepUs(100u);
    }
    if (!NT_SUCCESS(st)) {
        q->Diag.Valid = TRUE;
        q->Diag.FailStage = 12u;
        goto fail;
    }
    q->ClocksUngated = TRUE;

    /* 2. Disable DFS_EN (cmd_rcgr + 0x14 bit 0, matching dada-bluetooth/uart.c) and park RCG onto 19.2 MHz TCXO */
    q->SavedDfsCtrl = SbRd32(gcc, qd->gcc_rcg_cmd + 0x14u);
    q->DfsSaved = TRUE;
    if (q->SavedDfsCtrl & 1u) {
        SbWr32(gcc, qd->gcc_rcg_cmd + 0x14u, q->SavedDfsCtrl & ~1u);
    }
    q->SavedRcgCmd = SbRd32(gcc, qd->gcc_rcg_cmd);
    q->SavedRcgCfg = SbRd32(gcc, qd->gcc_rcg_cmd + 4u);
    q->RcgSaved = TRUE;
    SbWr32(gcc, qd->gcc_rcg_cmd + 4u, 0u);
    SbWr32(gcc, qd->gcc_rcg_cmd, q->SavedRcgCmd | 1u);
    st = SbPollReg(gcc, qd->gcc_rcg_cmd, 1u, 0u, 10000u);
    if (!NT_SUCCESS(st)) goto fail;

    /* 3. Verify GENI SE protocol == I2C (3) and choose GPI DMA if FIFO_IF_DISABLE_RO (0x064 bit 0) is set
     *    (Keep SDA/SCL TLMM pins unmuxed until AFTER GENI_FORCE_DEFAULT_REG=1 so cold init cannot glitch I2C!) */
    ULONG fw = SbRd32(se, GENI_FW_REVISION_RO);
    if (fw == MAXULONG || ((fw >> 8) & 0xFFu) != GENI_PROTO_I2C) {
        st = STATUS_DEVICE_CONFIGURATION_ERROR;
        SbQupCaptureDiag(q, 2u, fw, TRUE);
        goto fail;
    }
    ULONG if_dis = SbRd32(se, SE_GENI_IF_DISABLE_RO);
    if ((if_dis & 1u) != 0u) {
        st = SbGpiStart(q, qd->se_index);
        if (!NT_SUCCESS(st)) goto fail;
        /* 4. Save & mux SDA/SCL TLMM pins after GENI_FORCE_DEFAULT_REG & GPI channel setup */
        q->SavedPinCtl[0] = SbRd32(tlmm, lens->sda_gpio * 0x1000u);
        q->SavedPinCtl[1] = SbRd32(tlmm, lens->scl_gpio * 0x1000u);
        q->PinsSaved = TRUE;
        {
            ULONG c0 = (q->SavedPinCtl[0] & ~0x3FFu) | (lens->i2c_tlmm_ctl_low10 & 0x3FFu);
            ULONG c1 = (q->SavedPinCtl[1] & ~0x3FFu) | (lens->i2c_tlmm_ctl_low10 & 0x3FFu);
            if (q->SavedPinCtl[0] & (1u << 11)) c0 |= (1u << 12);
            if (q->SavedPinCtl[1] & (1u << 11)) c1 |= (1u << 12);
            SbWr32(tlmm, lens->sda_gpio * 0x1000u, c0);
            SbWr32(tlmm, lens->scl_gpio * 0x1000u, c1);
        }
        SbSleepMs(1u);
        return STATUS_SUCCESS;
    }
    ULONG param0 = SbRd32(se, SE_HW_PARAM_0);
    q->TxFifoDepth = (param0 >> 16) & 0xFFu;
    if (q->TxFifoDepth < 4u || q->TxFifoDepth > 64u) q->TxFifoDepth = 16u;

    /* Enable serial clock BEFORE any cancel/abort so the GENI state machine can retire stale commands */
    SbWr32(se, SE_GENI_CLK_SEL, 0u);
    SbWr32(se, GENI_SER_M_CLK_CFG, (2u << 4) | 1u);
    if (SbRd32(se, SE_GENI_STATUS) & 1u) {
        SbWr32(se, SE_GENI_M_CMD_CTRL_REG, 1u << 2); /* M_GENI_CMD_CANCEL */
        for (ULONG i = 0; i < 200u && (SbRd32(se, SE_GENI_STATUS) & 1u) != 0u; i++) {
            SbSleepUs(25u);
        }
        if (SbRd32(se, SE_GENI_STATUS) & 1u) {
            SbWr32(se, SE_GENI_M_CMD_CTRL_REG, 1u << 1); /* M_GENI_CMD_ABORT */
            for (ULONG i = 0; i < 200u && (SbRd32(se, SE_GENI_STATUS) & 1u) != 0u; i++) {
                SbSleepUs(25u);
            }
        }
    }

    /* Reset GENI protocol state via GENI_FORCE_DEFAULT_REG BEFORE programming SCL/clock/packing registers */
    SbWr32(se, SE_GSI_EVENT_EN, 0u);
    SbWr32(se, SE_IRQ_EN, 0u);
    SbWr32(se, SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFFu);
    SbWr32(se, SE_GENI_S_IRQ_CLEAR, 0xFFFFFFFFu);
    SbWr32(se, SE_DMA_TX_IRQ_CLR, 0xFFFFFFFFu);
    SbWr32(se, SE_DMA_RX_IRQ_CLR, 0xFFFFFFFFu);
    SbWr32(se, SE_GENI_CGC_CTRL, SbRd32(se, SE_GENI_CGC_CTRL) | 0x7Fu);
    SbWr32(se, SE_DMA_GENERAL_CFG, SbRd32(se, SE_DMA_GENERAL_CFG) | 0xFu);
    SbWr32(se, GENI_OUTPUT_CTRL, 0x7Fu);
    SbWr32(se, GENI_FORCE_DEFAULT_REG, 1u);
    SbWr32(se, SE_GENI_DMA_MODE_EN, SbRd32(se, SE_GENI_DMA_MODE_EN) & ~1u);
    SbWr32(se, SE_GENI_RX_WATERMARK_REG, 15u);
    SbWr32(se, SE_GENI_RX_RFR_WATERMARK_REG, 16u);
    SbWr32(se, SE_GENI_TX_PACKING_CFG0, 0x7F8FEu);
    SbWr32(se, SE_GENI_TX_PACKING_CFG1, 0xFFEFEu);
    SbWr32(se, SE_GENI_RX_PACKING_CFG0, 0x7F8FEu);
    SbWr32(se, SE_GENI_RX_PACKING_CFG1, 0xFFEFEu);
    SbWr32(se, SE_GENI_BYTE_GRAN, 0u);
    SbWr32(se, SE_GENI_TX_WATERMARK_REG, 0u);
    /* Must come AFTER GENI_FORCE_DEFAULT_REG=1 so SCL counters & serial clock are not wiped */
    SbWr32(se, SE_GENI_CLK_SEL, 0u);
    SbWr32(se, GENI_SER_M_CLK_CFG, (2u << 4) | 1u);
    SbWr32(se, SE_I2C_SCL_COUNTERS, (5u << 20) | (11u << 10) | 22u);
    SbWr32(se, SE_GENI_M_IRQ_EN, GENI_M_CMD_DONE | GENI_M_ERRORS | GENI_M_RX_FIFO_WM | GENI_M_RX_FIFO_LAST);
    SbWr32(se, SE_GENI_S_IRQ_EN, 0u);
    /* 4. Save & mux SDA/SCL TLMM pins cleanly after GENI FIFO reset */
    q->SavedPinCtl[0] = SbRd32(tlmm, lens->sda_gpio * 0x1000u);
    q->SavedPinCtl[1] = SbRd32(tlmm, lens->scl_gpio * 0x1000u);
    q->PinsSaved = TRUE;
    {
        ULONG c0 = (q->SavedPinCtl[0] & ~0x3FFu) | (lens->i2c_tlmm_ctl_low10 & 0x3FFu);
        ULONG c1 = (q->SavedPinCtl[1] & ~0x3FFu) | (lens->i2c_tlmm_ctl_low10 & 0x3FFu);
        if (q->SavedPinCtl[0] & (1u << 11)) c0 |= (1u << 12);
        if (q->SavedPinCtl[1] & (1u << 11)) c1 |= (1u << 12);
        SbWr32(tlmm, lens->sda_gpio * 0x1000u, c0);
        SbWr32(tlmm, lens->scl_gpio * 0x1000u, c1);
    }
    SbSleepMs(1u);
    SbQupCaptureDiag(q, 0u, 0u, FALSE);
    return STATUS_SUCCESS;

fail:
    return st;
}

static VOID SbQupSeRelease(SB_QUP_SE_STATE *q, const DADA_LENS_DESC *lens) {
    if (!q || !lens) return;
    const DADA_QUP_SE_DESC *qd = DadaSensorGetQupSeDesc(lens->bus_type);
    if (q->GpiMode || q->Gpi || q->GpiPool) {
        (VOID)SbGpiStopAndFree(q);
    }
    if (q->Se && q->ClocksUngated) {
        SbWr32(q->Se, SE_IRQ_EN, 0u);
        SbWr32(q->Se, SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFFu);
        SbWr32(q->Se, GENI_FORCE_DEFAULT_REG, 1u);
    }
    if (q->PinsSaved && q->Tlmm) {
        SbWr32(q->Tlmm, lens->sda_gpio * 0x1000u, q->SavedPinCtl[0]);
        SbWr32(q->Tlmm, lens->scl_gpio * 0x1000u, q->SavedPinCtl[1]);
        q->PinsSaved = FALSE;
    }
    if (q->RcgSaved && q->Gcc && qd) {
        SbWr32(q->Gcc, qd->gcc_rcg_cmd + 4u, q->SavedRcgCfg);
        SbWr32(q->Gcc, qd->gcc_rcg_cmd, q->SavedRcgCmd | 1u);
        (VOID)SbPollReg(q->Gcc, qd->gcc_rcg_cmd, 1u, 0u, 10000u);
        q->RcgSaved = FALSE;
    }
    if (q->DfsSaved && q->Gcc && qd) {
        if (q->SavedDfsCtrl & 1u) {
            SbWr32(q->Gcc, qd->gcc_rcg_cmd + 0x14u, q->SavedDfsCtrl);
        }
        q->DfsSaved = FALSE;
    }
    if (q->ClocksVoted && q->Gcc && qd) {
        PLATFORM_LOCK_GUARD gcc_guard = {0};
        if (NT_SUCCESS(PlatformGccVoteLockAcquire(&gcc_guard))) {
            ULONG cur = SbRd32(q->Gcc, qd->gcc_vote_reg);
            /* Only clear our SE-private bit; keep shared QUPv3_2 wrapper bits (0x000F) active (matching dada-ir) */
            ULONG clr_bits = q->SavedSeVoteBit;
            if (q->SharedRefHeld) {
                if (gQup2SharedVoteRef > 0u) {
                    gQup2SharedVoteRef--;
                }
                q->SharedRefHeld = FALSE;
            }
            if (clr_bits != 0u) {
                SbWr32(q->Gcc, qd->gcc_vote_reg, cur & ~clr_bits);
            }
            (VOID)PlatformLockRelease(&gcc_guard);
        }
        q->SavedSeVoteBit = 0u;
        q->ClocksVoted = FALSE;
    }
}

static NTSTATUS SbQupI2cWaitDone(SB_QUP_SE_STATE *q, UCHAR *rx_out, ULONG rx_len, PULONG out_irq, BOOLEAN clear_diag) {
    PUCHAR se = q->Se;
    ULONG got = 0u;
    if (out_irq) *out_irq = 0u;
    for (ULONG i = 0; i < 25000u; i++) {
        ULONG irq = SbRd32(se, SE_GENI_M_IRQ_STATUS);
        if (rx_out != NULL && (irq & (GENI_M_RX_FIFO_WM | GENI_M_RX_FIFO_LAST)) != 0u) {
            ULONG words = SbRd32(se, SE_GENI_RX_FIFO_STATUS) & 0x1FFFFFFu;
            while (words-- > 0u) {
                ULONG w = SbRd32(se, SE_GENI_RX_FIFOn);
                for (ULONG b = 0; b < 4u && got < rx_len; b++) {
                    rx_out[got++] = (UCHAR)(w & 0xFFu);
                    w >>= 8;
                }
            }
        }
        if ((irq & (GENI_M_ERRORS | GENI_M_CMD_DONE)) != 0u) {
            SbWr32(se, SE_GENI_M_IRQ_CLEAR, irq);
            if ((irq & GENI_M_ERRORS) != 0u) {
                ULONG stv = SbRd32(se, SE_GENI_STATUS) & 0xFFu;
                ULONG ios = SbRd32(se, SE_GENI_IOS) & 0x3Fu;
                ULONG ifd = (SbRd32(se, SE_GENI_IF_DISABLE_RO) & 1u) << 7;
                ULONG dma = (SbRd32(se, SE_GENI_DMA_MODE_EN) & 1u) << 6;
                ULONG diag_irq = (stv << 24) | ((ifd | dma | ios) << 16) | (irq & 0xFFFFu);
                if (clear_diag) SbQupCaptureDiag(q, 11u, diag_irq, TRUE);
                if (out_irq) *out_irq = diag_irq;
                return (irq & GENI_M_GP_IRQ_1) != 0u ? STATUS_NO_SUCH_DEVICE : STATUS_IO_DEVICE_ERROR;
            }
            if (clear_diag) q->Diag.FailStage = 0u;
            if (out_irq) *out_irq = irq;
            if (rx_out != NULL && got < rx_len) return STATUS_DATA_ERROR;
            return STATUS_SUCCESS;
        }
        if (irq != 0u) {
            SbWr32(se, SE_GENI_M_IRQ_CLEAR, irq & ~(GENI_M_RX_FIFO_WM | GENI_M_RX_FIFO_LAST));
        }
        SbSleepUs(5u);
    }
    {
        ULONG ios = SbRd32(se, SE_GENI_IOS) & 0xFFu;
        ULONG stv = SbRd32(se, SE_GENI_STATUS) & 0xFFFFu;
        ULONG diag_irq = 0x80000000u | (ios << 16) | stv;
        if (clear_diag) SbQupCaptureDiag(q, 11u, diag_irq, TRUE);
        if (out_irq) *out_irq = diag_irq;
    }
    SbWr32(se, SE_GENI_M_CMD_CTRL_REG, 1u << 2); /* M_GENI_CMD_CANCEL */
    for (ULONG i = 0; i < 80u && (SbRd32(se, SE_GENI_STATUS) & 1u) != 0u; i++) {
        SbSleepUs(25u);
    }
    if (SbRd32(se, SE_GENI_STATUS) & 1u) {
        SbWr32(se, SE_GENI_M_CMD_CTRL_REG, 1u << 1); /* M_GENI_CMD_ABORT */
        for (ULONG i = 0; i < 80u && (SbRd32(se, SE_GENI_STATUS) & 1u) != 0u; i++) {
            SbSleepUs(25u);
        }
    }
    SbWr32(se, SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFFu);
    return STATUS_IO_TIMEOUT;
}

static NTSTATUS SbQupI2cTxWords(PUCHAR se, ULONG depth, const UCHAR *tx, ULONG tx_len) {
    ULONG off = 0u;
    while (off < tx_len) {
        ULONG used = SbRd32(se, SE_GENI_TX_FIFO_STATUS) & 0xFFFFFFFu;
        if (used >= depth) {
            ULONG irq = SbRd32(se, SE_GENI_M_IRQ_STATUS);
            if (irq & GENI_M_ERRORS) {
                SbWr32(se, SE_GENI_M_IRQ_CLEAR, irq);
                return (irq & GENI_M_GP_IRQ_1) ? STATUS_NO_SUCH_DEVICE : STATUS_IO_DEVICE_ERROR;
            }
            SbSleepUs(5u);
            continue;
        }
        ULONG word = 0u;
        for (ULONG b = 0; b < 4u && off < tx_len; b++, off++) {
            word |= (ULONG)tx[off] << (b * 8u);
        }
        SbWr32(se, SE_GENI_TX_FIFOn, word);
    }
    return STATUS_SUCCESS;
}

static VOID SbQupEnsureIdle(PUCHAR se) {
    if (!se) return;
    if (SbRd32(se, SE_GENI_STATUS) & 1u) {
        SbWr32(se, SE_GENI_M_CMD_CTRL_REG, 1u << 2); /* M_GENI_CMD_CANCEL */
        for (ULONG i = 0; i < 200u; i++) {
            if ((SbRd32(se, SE_GENI_STATUS) & 1u) == 0u) break;
            SbSleepUs(25u);
        }
        if (SbRd32(se, SE_GENI_STATUS) & 1u) {
            SbWr32(se, SE_GENI_M_CMD_CTRL_REG, 1u << 1); /* M_GENI_CMD_ABORT */
            for (ULONG i = 0; i < 200u; i++) {
                if ((SbRd32(se, SE_GENI_STATUS) & 1u) == 0u) break;
                SbSleepUs(25u);
            }
        }
    }
    SbWr32(se, SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFFu);
}

static NTSTATUS SbQupI2cRead16(SB_QUP_SE_STATE *q, UCHAR slave7, USHORT reg_addr, PUCHAR out, ULONG len, PULONG out_irq) {
    if (out_irq) *out_irq = 0u;
    if (!q || !q->Se || !out || len == 0u || len > 128u || slave7 > 0x7Fu) return STATUS_INVALID_PARAMETER;
    UCHAR hdr[2] = { (UCHAR)(reg_addr >> 8), (UCHAR)(reg_addr & 0xFFu) };
    if (!q->GpiMode && (SbRd32(q->Se, SE_GENI_IF_DISABLE_RO) & 1u) != 0u) {
        /* FIFO interface is disabled by QUPv3 firmware; never fall back to FIFO mode */
        if (!q->GpiUncertain && q->GpiPool == NULL) {
            (VOID)SbGpiStart(q, q->SeIndex);
        }
        if (!q->GpiMode) {
            return STATUS_IO_TIMEOUT;
        }
    }
    if (q->GpiMode) {
        NTSTATUS gst = SbGpiI2cWrite(q, slave7, hdr, 2u, TRUE, out_irq);
        if (!NT_SUCCESS(gst)) {
            if (gst == STATUS_IO_TIMEOUT) {
                SbGpiI2cStopOnBus(q);
            } else {
                SbGpiRecoverIfError(q);
            }
            return gst;
        }
        return SbGpiI2cRead(q, slave7, out, len, out_irq);
    }
    SbQupEnsureIdle(q->Se);
    ULONG param = ((ULONG)slave7 << GENI_I2C_ADDR_SHIFT) | GENI_I2C_STOP_STRETCH;
    SbWr32(q->Se, SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFFu);
    SbWr32(q->Se, SE_I2C_TX_TRANS_LEN, 2u);
    SbWr32(q->Se, SE_GENI_M_CMD0, (GENI_I2C_WRITE << GENI_M_OPCODE_SHIFT) | param);
    NTSTATUS st = SbQupI2cTxWords(q->Se, q->TxFifoDepth, hdr, 2u);
    if (NT_SUCCESS(st)) st = SbQupI2cWaitDone(q, NULL, 0u, out_irq, TRUE);
    if (!NT_SUCCESS(st)) {
        /* Release stretched bus cleanly before any retry or next candidate address */
        SbWr32(q->Se, SE_GENI_M_CMD0, (7u << GENI_M_OPCODE_SHIFT)); /* I2C_STOP_ON_BUS */
        (VOID)SbQupI2cWaitDone(q, NULL, 0u, NULL, FALSE);
        SbQupEnsureIdle(q->Se);
        return st;
    }

    SbWr32(q->Se, SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFFu);
    SbWr32(q->Se, SE_I2C_RX_TRANS_LEN, len);
    SbWr32(q->Se, SE_GENI_M_CMD0, (GENI_I2C_READ << GENI_M_OPCODE_SHIFT) | ((ULONG)slave7 << GENI_I2C_ADDR_SHIFT));
    st = SbQupI2cWaitDone(q, out, len, out_irq, TRUE);
    if (!NT_SUCCESS(st)) {
        SbQupEnsureIdle(q->Se);
    }
    return st;
}

static NTSTATUS SbQupI2cWrite16(SB_QUP_SE_STATE *q, UCHAR slave7, USHORT reg_addr, USHORT value, UCHAR val_bytes) {
    if (!q || !q->Se || slave7 > 0x7Fu || (val_bytes != 1u && val_bytes != 2u)) return STATUS_INVALID_PARAMETER;
    UCHAR tx[4];
    tx[0] = (UCHAR)(reg_addr >> 8);
    tx[1] = (UCHAR)(reg_addr & 0xFFu);
    if (val_bytes == 2u) {
        tx[2] = (UCHAR)(value >> 8);
        tx[3] = (UCHAR)(value & 0xFFu);
    } else {
        tx[2] = (UCHAR)(value & 0xFFu);
        tx[3] = 0u;
    }
    ULONG tx_len = 2u + (ULONG)val_bytes;
    if (!q->GpiMode && (SbRd32(q->Se, SE_GENI_IF_DISABLE_RO) & 1u) != 0u) {
        if (!q->GpiUncertain && q->GpiPool == NULL) {
            (VOID)SbGpiStart(q, q->SeIndex);
        }
        if (!q->GpiMode) {
            return STATUS_IO_TIMEOUT;
        }
    }
    if (q->GpiMode) {
        NTSTATUS gst = SbGpiI2cWrite(q, slave7, tx, tx_len, FALSE, NULL);
        if (!NT_SUCCESS(gst)) {
            if (gst == STATUS_IO_TIMEOUT) {
                SbGpiI2cStopOnBus(q);
            } else {
                SbGpiRecoverIfError(q);
            }
        }
        return gst;
    }
    SbQupEnsureIdle(q->Se);
    SbWr32(q->Se, SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFFu);
    SbWr32(q->Se, SE_I2C_TX_TRANS_LEN, tx_len);
    SbWr32(q->Se, SE_GENI_M_CMD0, (GENI_I2C_WRITE << GENI_M_OPCODE_SHIFT) | ((ULONG)slave7 << GENI_I2C_ADDR_SHIFT));
    NTSTATUS st = SbQupI2cTxWords(q->Se, q->TxFifoDepth, tx, tx_len);
    if (!NT_SUCCESS(st)) {
        SbQupEnsureIdle(q->Se);
        return st;
    }
    st = SbQupI2cWaitDone(q, NULL, 0u, NULL, TRUE);
    if (!NT_SUCCESS(st)) SbQupEnsureIdle(q->Se);
    return st;
}

/* ---- CCI0 / CCI1 Master 0/1 Helpers ---- */
static VOID SbCciMasterParams(UCHAR master, ULONG *mbase, ULONG *qbase, ULONG *qtrig,
                              ULONG *rd_done, ULONG *rep_done, ULONG *err_mask, ULONG *clr_mask) {
    if (master == 0u) {
        *mbase = 0x100u; *qbase = 0x300u; *qtrig = 1u;
        *rd_done = 0x00000001u; *rep_done = 0x00000010u;
        *err_mask = 0x18000EE6u; *clr_mask = 0x1A000FF7u;
    } else {
        *mbase = 0x200u; *qbase = 0x500u; *qtrig = 4u;
        *rd_done = 0x00001000u; *rep_done = 0x00010000u;
        *err_mask = 0x60EE6000u; *clr_mask = 0x60FFF000u;
    }
}

static NTSTATUS SbCciInit(PUCHAR cci, UCHAR master, PULONG out_ver) {
    ULONG ver = SbRd32(cci, 0u);
    if (out_ver) *out_ver = ver;
    if (ver < 0x10000000u || ver == MAXULONG) return STATUS_REVISION_MISMATCH;

    SbWr32(cci, 0xC08u, 0x01000000u);
    SbWr32(cci, 0xC00u, 1u);
    SbWr32(cci, 4u, (master == 0u) ? 0x3F1u : 0x3F001u);
    NTSTATUS st = SbPollReg(cci, 0xC0Cu, 0x01000000u, 0x01000000u, 20000u);
    if (!NT_SUCCESS(st)) return st;

    ULONG mbase, qbase, qtrig, rd_done, rep_done, err_mask, clr_mask;
    SbCciMasterParams(master, &mbase, &qbase, &qtrig, &rd_done, &rep_done, &err_mask, &clr_mask);
    SbWr32(cci, 0xC08u, clr_mask | 0x01000000u);
    SbWr32(cci, 0xC00u, 1u);
    SbWr32(cci, mbase + 0x00u, (0x26u << 16) | 0x38u);
    SbWr32(cci, mbase + 0x04u, (0x28u << 16) | 0x28u);
    SbWr32(cci, mbase + 0x08u, (0x16u << 16) | 0x23u);
    SbWr32(cci, mbase + 0x0Cu, 0x3Eu);
    SbWr32(cci, mbase + 0x10u, 0x63u);
    return STATUS_SUCCESS;
}

static VOID SbCciRecover(PUCHAR cci, UCHAR master) {
    ULONG mbase, qbase, qtrig, rd_done, rep_done, err_mask, clr_mask;
    SbCciMasterParams(master, &mbase, &qbase, &qtrig, &rd_done, &rep_done, &err_mask, &clr_mask);
    ULONG halt_bit = (master == 0u) ? 1u : 2u;
    ULONG halt_ack = (master == 0u) ? 0x02000000u : 0x04000000u;
    SbWr32(cci, 0x34u, halt_bit);
    (VOID)SbPollReg(cci, 0xC0Cu, halt_ack, halt_ack, 20000u);
    SbWr32(cci, 0xC08u, halt_ack);
    SbWr32(cci, 0xC00u, 1u);
    SbWr32(cci, 4u, (master == 0u) ? 0x3F1u : 0x3F001u);
    (VOID)SbPollReg(cci, 0xC0Cu, 0x01000000u, 0x01000000u, 20000u);
    SbWr32(cci, 0xC08u, clr_mask | 0x01000000u);
    SbWr32(cci, 0xC00u, 1u);
    SbWr32(cci, 0x34u, 0u);
    SbWr32(cci, mbase + 0x00u, (0x26u << 16) | 0x38u);
    SbWr32(cci, mbase + 0x04u, (0x28u << 16) | 0x28u);
    SbWr32(cci, mbase + 0x08u, (0x16u << 16) | 0x23u);
    SbWr32(cci, mbase + 0x0Cu, 0x3Eu);
    SbWr32(cci, mbase + 0x10u, 0x63u);
}

static NTSTATUS SbCciRead16(PUCHAR cci, UCHAR master, UCHAR slave7, USHORT reg_addr,
                            PUCHAR out, ULONG len, PULONG out_irq) {
    if (!cci || !out || len == 0u || len > 32u || slave7 > 0x7Fu) return STATUS_INVALID_PARAMETER;
    ULONG mbase, qbase, qtrig, rd_done, rep_done, err_mask, clr_mask;
    SbCciMasterParams(master, &mbase, &qbase, &qtrig, &rd_done, &rep_done, &err_mask, &clr_mask);

    ULONG lvl = SbRd32(cci, mbase + 0x1Cu);
    if (lvl <= 16u) {
        while (lvl--) (VOID)SbRd32(cci, mbase + 0x18u);
    }

    SbWr32(cci, 0xC08u, clr_mask);
    SbWr32(cci, 0xC00u, 1u);

    uint32_t words[5] = {0};
    ULONG wcnt = DadaCciEncodeRead16(slave7, reg_addr, len, words);
    if (wcnt == 0u) return STATUS_INVALID_PARAMETER;
    for (ULONG i = 0; i < wcnt; i++) SbWr32(cci, qbase + 0x10u, words[i]);
    SbWr32(cci, qbase + 0x00u, wcnt);
    SbWr32(cci, 8u, qtrig);

    const ULONGLONG deadline = KeQueryInterruptTime() + 500000ULL;
    NTSTATUS st = STATUS_IO_TIMEOUT;
    ULONG irq = 0u;
    while (KeQueryInterruptTime() < deadline) {
        irq = SbRd32(cci, 0xC0Cu);
        if (irq & err_mask) {
            st = (irq & ((master == 0u) ? 0x18000000u : 0x60000000u)) ? STATUS_NO_SUCH_DEVICE : STATUS_IO_DEVICE_ERROR;
            break;
        }
        if (irq & rd_done) {
            st = STATUS_SUCCESS;
            break;
        }
        SbSleepUs(20u);
    }
    if (out_irq) *out_irq = irq;
    if (!NT_SUCCESS(st)) {
        SbCciRecover(cci, master);
        return st;
    }

    SbWr32(cci, 0xC08u, irq & clr_mask);
    SbWr32(cci, 0xC00u, 1u);

    ULONG rx_lvl = SbRd32(cci, mbase + 0x1Cu);
    ULONG offset = 0u;
    for (ULONG i = 0; i < rx_lvl && offset < len; i++) {
        ULONG val = SbRd32(cci, mbase + 0x18u);
        for (ULONG j = 0; j < 4u && offset < len; j++) {
            if (i == 0u && j == 0u) continue; /* CCI RX FIFO leading dummy/count byte */
            out[offset++] = (UCHAR)((val >> (8u * j)) & 0xFFu);
        }
    }
    while (rx_lvl > 0u) {
        ULONG rem = SbRd32(cci, mbase + 0x1Cu);
        if (rem == 0u || rem > 16u) break;
        (VOID)SbRd32(cci, mbase + 0x18u);
        rx_lvl--;
    }
    return (offset == len) ? STATUS_SUCCESS : STATUS_DATA_ERROR;
}

static NTSTATUS SbCciWrite16(PUCHAR cci, UCHAR master, UCHAR slave7, USHORT reg_addr, USHORT value, UCHAR val_bytes) {
    if (!cci || slave7 > 0x7Fu || (val_bytes != 1u && val_bytes != 2u)) return STATUS_INVALID_PARAMETER;
    ULONG mbase, qbase, qtrig, rd_done, rep_done, err_mask, clr_mask;
    SbCciMasterParams(master, &mbase, &qbase, &qtrig, &rd_done, &rep_done, &err_mask, &clr_mask);

    SbWr32(cci, 0xC08u, clr_mask);
    SbWr32(cci, 0xC00u, 1u);

    uint32_t words[6] = {0};
    ULONG cnt = (val_bytes == 2u)
        ? DadaCciEncodeWrite16x16(slave7, reg_addr, value, words)
        : DadaCciEncodeWrite16x8(slave7, reg_addr, (uint8_t)(value & 0xFFu), words);
    if (cnt == 0u) return STATUS_INVALID_PARAMETER;

    for (ULONG i = 0; i < cnt; i++) SbWr32(cci, qbase + 0x10u, words[i]);
    SbWr32(cci, qbase + 0x00u, cnt);
    SbWr32(cci, 8u, qtrig);

    const ULONGLONG deadline = KeQueryInterruptTime() + 1000000ULL;
    while (KeQueryInterruptTime() < deadline) {
        ULONG irq = SbRd32(cci, 0xC0Cu);
        if (irq & err_mask) {
            SbCciRecover(cci, master);
            return (irq & ((master == 0u) ? 0x18000000u : 0x60000000u)) ? STATUS_NO_SUCH_DEVICE : STATUS_IO_DEVICE_ERROR;
        }
        if (irq & rep_done) {
            SbWr32(cci, 0xC08u, irq & clr_mask);
            SbWr32(cci, 0xC00u, 1u);
            return STATUS_SUCCESS;
        }
        SbSleepUs(20u);
    }
    {
        ULONG irq = SbRd32(cci, 0xC0Cu);
        if (irq & err_mask) {
            SbCciRecover(cci, master);
            return (irq & ((master == 0u) ? 0x18000000u : 0x60000000u)) ? STATUS_NO_SUCH_DEVICE : STATUS_IO_DEVICE_ERROR;
        }
        if (irq & rep_done) {
            SbWr32(cci, 0xC08u, irq & clr_mask);
            SbWr32(cci, 0xC00u, 1u);
            return STATUS_SUCCESS;
        }
    }
    SbCciRecover(cci, master);
    return STATUS_IO_TIMEOUT;
}

static NTSTATUS SbCciWriteBurst16(PUCHAR cci, UCHAR master, UCHAR slave7,
                                  USHORT start_addr, const USHORT *values, ULONG count) {
    if (!cci || !values || slave7 > 0x7Fu || count == 0u || count > 4u) return STATUS_INVALID_PARAMETER;
    ULONG mbase, qbase, qtrig, rd_done, rep_done, err_mask, clr_mask;
    SbCciMasterParams(master, &mbase, &qbase, &qtrig, &rd_done, &rep_done, &err_mask, &clr_mask);

    SbWr32(cci, 0xC08u, clr_mask);
    SbWr32(cci, 0xC00u, 1u);

    uint32_t words[7] = {0};
    ULONG cnt = DadaCciEncodeWriteBurst16(slave7, start_addr, values, count, words);
    if (cnt == 0u) return STATUS_INVALID_PARAMETER;

    for (ULONG i = 0; i < cnt; i++) SbWr32(cci, qbase + 0x10u, words[i]);
    SbWr32(cci, qbase + 0x00u, cnt);
    SbWr32(cci, 8u, qtrig);

    const ULONGLONG deadline = KeQueryInterruptTime() + 1000000ULL;
    while (KeQueryInterruptTime() < deadline) {
        ULONG irq = SbRd32(cci, 0xC0Cu);
        if (irq & err_mask) {
            SbCciRecover(cci, master);
            return (irq & ((master == 0u) ? 0x18000000u : 0x60000000u)) ? STATUS_NO_SUCH_DEVICE : STATUS_IO_DEVICE_ERROR;
        }
        if (irq & rep_done) {
            SbWr32(cci, 0xC08u, irq & clr_mask);
            SbWr32(cci, 0xC00u, 1u);
            return STATUS_SUCCESS;
        }
        SbSleepUs(20u);
    }
    {
        ULONG irq = SbRd32(cci, 0xC0Cu);
        if (irq & err_mask) {
            SbCciRecover(cci, master);
            return (irq & ((master == 0u) ? 0x18000000u : 0x60000000u)) ? STATUS_NO_SUCH_DEVICE : STATUS_IO_DEVICE_ERROR;
        }
        if (irq & rep_done) {
            SbWr32(cci, 0xC08u, irq & clr_mask);
            SbWr32(cci, 0xC00u, 1u);
            return STATUS_SUCCESS;
        }
    }
    SbCciRecover(cci, master);
    return STATUS_IO_TIMEOUT;
}

/* ---- Unified Bus Read/Write Dispatch (Requires SensorBusLock Held) ---- */
static NTSTATUS SbRawRead16Locked(const DADA_LENS_DESC *lens, SB_QUP_SE_STATE *qup, PUCHAR ctrl,
                                  UCHAR slave7, USHORT reg_addr, PUCHAR out, ULONG len, PULONG out_irq) {
    if (lens->bus_type == DADA_BUS_CCI0_M1 || lens->bus_type == DADA_BUS_CCI1_M0) {
        return SbCciRead16(ctrl, lens->cci_master, slave7, reg_addr, out, len, out_irq);
    }
    return SbQupI2cRead16(qup, slave7, reg_addr, out, len, out_irq);
}

static NTSTATUS SbRawWrite16Locked(const DADA_LENS_DESC *lens, SB_QUP_SE_STATE *qup, PUCHAR ctrl,
                                   UCHAR slave7, USHORT reg_addr, USHORT value, UCHAR val_bytes) {
    if (lens->bus_type == DADA_BUS_CCI0_M1 || lens->bus_type == DADA_BUS_CCI1_M0) {
        return SbCciWrite16(ctrl, lens->cci_master, slave7, reg_addr, value, val_bytes);
    }
    return SbQupI2cWrite16(qup, slave7, reg_addr, value, val_bytes);
}

/* ---- Lens Power / MCLK / Reset / Bus Setup & Teardown ---- */
static BOOLEAN SbTeleRailsNeedPowerCycle(const DADA_LENS_DESC *lens, const SB_BUS_POWER *bp,
                                         PUCHAR tlmm, PUCHAR mclkcc) {
    if (!lens || lens->lens_id != DADA_LENS_TELE3X) return FALSE;
    if (mclkcc && (SbRd32(mclkcc, lens->mclk_cbcr_off) & 1u) != 0u) return TRUE;
    if (tlmm) {
        ULONG rst_ctl = SbRd32(tlmm, lens->reset_gpio * 0x1000u);
        ULONG rst_io  = SbRd32(tlmm, lens->reset_gpio * 0x1000u + 4u);
        if ((rst_ctl & (1u << 9)) != 0u && (rst_io & 2u) != 0u) return TRUE;
        if (lens->has_avdd_gpio) {
            ULONG avdd_ctl = SbRd32(tlmm, lens->avdd_gpio * 0x1000u);
            ULONG avdd_io  = SbRd32(tlmm, lens->avdd_gpio * 0x1000u + 4u);
            if ((avdd_ctl & (1u << 9)) != 0u && (avdd_io & 2u) != 0u) return TRUE;
        }
    }
    if (bp && bp->Db && bp->Rsc) {
        if (SbRpmhIsRailEnabled(bp->Db, bp->Rsc, "ldob11")) return TRUE;
        if (!DadaSensorBusIsLensActive(DADA_LENS_WIDE) &&
            SbRpmhIsRailEnabled(bp->Db, bp->Rsc, "ldob10")) {
            return TRUE;
        }
    }
    return FALSE;
}

/* Exact stock s5kjn5_tele3x_i power-down sequence:
 *   MCLK=0 (1ms) -> RESET=0 (1ms) -> VDIG=0 (ldob11, 1ms) -> VANA=0 (GPIO 129, 1ms) ->
 *   VAF=0 (ldom7, 0ms) -> VIO=0 (ldob10 if Wide inactive, 1ms) [+ >=12ms discharge if cycling] */
static VOID SbPowerDownTeleSensor(const DADA_LENS_DESC *lens, const SB_BUS_POWER *bp,
                                  PUCHAR tlmm, PUCHAR mclkcc, BOOLEAN discharge_for_repower) {
    if (!lens || lens->lens_id != DADA_LENS_TELE3X) return;

    /* 1. MCLK3 = 0 */
    if (mclkcc) {
        ULONG cbcr = SbRd32(mclkcc, lens->mclk_cbcr_off);
        if (cbcr & 1u) {
            SbWr32(mclkcc, lens->mclk_cbcr_off, cbcr & ~1u);
            (VOID)SbPollReg(mclkcc, lens->mclk_cbcr_off, SB_GCC_CLK_OFF, SB_GCC_CLK_OFF, 5000u);
        }
    }
    SbSleepMs(1u);

    /* 2. RESET = 0 (GPIO 113) */
    if (tlmm) {
        ULONG orig = SbRd32(tlmm, lens->reset_gpio * 0x1000u);
        ULONG ctl = (orig & ~0x3FFu) | 0x201u;
        if (orig & (1u << 11)) ctl |= (1u << 12);
        SbWr32(tlmm, lens->reset_gpio * 0x1000u, ctl);
        SbWr32(tlmm, lens->reset_gpio * 0x1000u + 4u, 0u);
    }
    SbSleepMs(1u);

    /* 3. VDIG = 0 (ldob11) */
    if (bp && bp->Db && bp->Rsc) {
        SbRpmhDisableRailClean(bp->Db, bp->Rsc, "ldob11");
    }
    SbSleepMs(1u);

    /* 4. VANA = 0 (GPIO 129) */
    if (tlmm && lens->has_avdd_gpio) {
        ULONG orig = SbRd32(tlmm, lens->avdd_gpio * 0x1000u);
        ULONG ctl = (orig & ~0x3FFu) | 0x201u;
        if (orig & (1u << 11)) ctl |= (1u << 12);
        SbWr32(tlmm, lens->avdd_gpio * 0x1000u, ctl);
        SbWr32(tlmm, lens->avdd_gpio * 0x1000u + 4u, 0u);
    }
    SbSleepMs(1u);

    /* 5. VAF = 0 (ldom7) & 6. VIO = 0 (ldob10 only when Wide lens is inactive) */
    if (bp && bp->Db && bp->Rsc) {
        SbRpmhDisableRailClean(bp->Db, bp->Rsc, "ldom7");
        if (!DadaSensorBusIsLensActive(DADA_LENS_WIDE)) {
            SbRpmhDisableRailClean(bp->Db, bp->Rsc, "ldob10");
            SbSleepMs(1u);
        }
    }

    DadaOisNotifyTelePowerCycle();
    if (discharge_for_repower) {
        SbSleepMs(12u);
    }
}

/* Re-apply exact stock S5KJN5 power-up after an in-stream retry power-down without re-recording saves/votes */
static NTSTATUS SbRePowerTeleDirect(const DADA_LENS_DESC *lens, const SB_BUS_POWER *bp,
                                    PUCHAR tlmm, PUCHAR mclkcc) {
    NTSTATUS st = STATUS_SUCCESS;
    for (ULONG i = 0; i < lens->rail_count && NT_SUCCESS(st); i++) {
        if (lens->has_avdd_gpio && i == lens->avdd_rail_insert_idx) {
            ULONG orig = SbRd32(tlmm, lens->avdd_gpio * 0x1000u);
            ULONG ctl = (orig & ~0x3FFu) | 0x203u;
            if (orig & (1u << 11)) ctl |= (1u << 12);
            SbWr32(tlmm, lens->avdd_gpio * 0x1000u, ctl);
            SbWr32(tlmm, lens->avdd_gpio * 0x1000u + 4u, 2u);
            SbSleepMs(1u);
        }
        const DADA_REGULATOR_DESC *r = &lens->rails[i];
        st = SbRpmhVoteRail(bp->Db, bp->Rsc, r->name, r->mv, FALSE, FALSE, NULL, NULL, 0u);
        if (NT_SUCCESS(st) && r->post_delay_ms) SbSleepMs(r->post_delay_ms);
    }
    if (!NT_SUCCESS(st)) return st;

    {
        ULONG orig = SbRd32(tlmm, lens->reset_gpio * 0x1000u);
        ULONG ctl = (orig & ~0x3FFu) | 0x203u;
        if (orig & (1u << 11)) ctl |= (1u << 12);
        SbWr32(tlmm, lens->reset_gpio * 0x1000u, ctl);
        SbWr32(tlmm, lens->reset_gpio * 0x1000u + 4u, 2u);
        SbSleepMs(1u);
    }

    SbWr32(mclkcc, lens->mclk_rcg_off + 4u, 1u);
    SbWr32(mclkcc, lens->mclk_rcg_off, SbRd32(mclkcc, lens->mclk_rcg_off) | 2u);
    SbWr32(mclkcc, lens->mclk_rcg_off, SbRd32(mclkcc, lens->mclk_rcg_off) | 1u);
    st = SbPollReg(mclkcc, lens->mclk_rcg_off, 1u, 0u, 10000u);
    if (!NT_SUCCESS(st)) return st;
    SbWr32(mclkcc, lens->mclk_cbcr_off, (SbRd32(mclkcc, lens->mclk_cbcr_off) | 1u) & ~2u);
    st = SbPollReg(mclkcc, lens->mclk_cbcr_off, SB_GCC_CLK_OFF, 0u, 10000u);
    if (!NT_SUCCESS(st)) return st;

    SbSleepMs(8u);
    return STATUS_SUCCESS;
}

static NTSTATUS SbPowerUpLensSensor(const DADA_LENS_DESC *lens, const SB_BUS_POWER *bp,
                                    PUCHAR tlmm, PUCHAR mclkcc,
                                    SB_RPMH_VOTE *votes, ULONG *vote_cnt, ULONG vote_cap,
                                    SB_REG_SAVE *saves, ULONG *save_cnt, ULONG save_cap,
                                    BOOLEAN enable_phy_rails) {
    NTSTATUS st = STATUS_SUCCESS;

    if (lens->lens_id == DADA_LENS_TELE3X && SbTeleRailsNeedPowerCycle(lens, bp, tlmm, mclkcc)) {
        /* Clean full reverse-order power-down + >=12ms discharge if standalone OIS/VCM left Tele rails active */
        SbPowerDownTeleSensor(lens, bp, tlmm, mclkcc, TRUE);
    }

    /* 1. Select MainCamera over AON Camera in CPAS_TOP (0x0AC04000) for AON-capable sensors.
     * Verified against Xiaomi 15 camera.ko (cam_csiphy_util_update_aon_ops & aon_cam_select_params_2_3_0):
     *   aon-camera-id 0 (Front OV32B40, CSIPHY4) -> CPAS_TOP + 0x01E0, clear 0x101 (BIT0|BIT8)
     *   aon-camera-id 1 (Ultra S5KJN1,  CSIPHY2) -> CPAS_TOP + 0x01E4, clear 0x101 (BIT0|BIT8)
     * Android releases both to AON FW (|= 0x101) after close, which persists across kexec-into-auxos
     * and gates cam_asc_mclk2 (gpio91) / cam_asc_mclk4 (gpio93). */
    if (lens->lens_id == DADA_LENS_FRONT || lens->lens_id == DADA_LENS_ULTRA) {
        PUCHAR cpas = SbMapMmio(DADA_CPAS_PHYS, DADA_CPAS_SIZE, FALSE);
        if (cpas) {
            ULONG aon_off = (lens->lens_id == DADA_LENS_FRONT) ? 0x01E0u : 0x01E4u;
            ULONG cur = SbRd32(cpas, aon_off);
            if ((cur & 0x101u) != 0u) {
                SbWr32(cpas, aon_off, cur & ~0x101u);
            }
            SbUnmapMmio(&cpas, DADA_CPAS_SIZE);
        }
    }

    /* 2. Hold sensor RESET LOW first so clean rising edge occurs after rails (& MCLK on siblings) */
    SbTlmmClaimPin(saves, save_cnt, save_cap, tlmm, lens->reset_gpio, 0x201u);
    SbSaveWr32(saves, save_cnt, save_cap, tlmm, lens->reset_gpio * 0x1000u + 4u, 0u);

    /* 2. CSIPHY rails if streaming/capturing (shared ldof1/ldog3 stay active!) */
    if (enable_phy_rails) {
        for (ULONG i = 0; i < 2u && NT_SUCCESS(st); i++) {
            const DADA_REGULATOR_DESC *pr = &lens->csiphy.rails[i];
            if (pr->name) {
                st = SbRpmhVoteRail(bp->Db, bp->Rsc, pr->name, pr->mv, FALSE,
                                    pr->restore_on_release != 0u, votes, vote_cnt, vote_cap);
            }
        }
    }

    /* 3. Sensor power rails + optional AVDD GPIO in verified power-up sequence */
    for (ULONG i = 0; i < lens->rail_count && NT_SUCCESS(st); i++) {
        if (lens->has_avdd_gpio && i == lens->avdd_rail_insert_idx) {
            SbTlmmClaimPin(saves, save_cnt, save_cap, tlmm, lens->avdd_gpio, 0x203u);
            SbSaveWr32(saves, save_cnt, save_cap, tlmm, lens->avdd_gpio * 0x1000u + 4u, 2u);
            SbSleepMs(1u);
        }
        const DADA_REGULATOR_DESC *r = &lens->rails[i];
        st = SbRpmhVoteRail(bp->Db, bp->Rsc, r->name, r->mv, FALSE,
                            r->restore_on_release != 0u, votes, vote_cnt, vote_cap);
        if (NT_SUCCESS(st) && r->post_delay_ms) SbSleepMs(r->post_delay_ms);
    }
    if (!NT_SUCCESS(st)) return st;

    /* 4/5. Power-up RESET & MCLK ordering:
     *  - S5KJN5 (Tele 3x): exact stock order is BOB(2ms)->VIO(1ms)->VAF(0ms)->VANA(1ms)->VDIG(1ms)->RESET=1(1ms)->MCLK=19.2MHz(8ms)
     *    (NO second RESET toggle after MCLK!)
     *  - Siblings (Wide OVX9100, Ultra S5KJN1, Front OV32B40): preserve existing working MCLK -> RESET order */
    if (lens->lens_id == DADA_LENS_TELE3X) {
        SbTlmmClaimPin(saves, save_cnt, save_cap, tlmm, lens->reset_gpio, 0x203u);
        SbSaveWr32(saves, save_cnt, save_cap, tlmm, lens->reset_gpio * 0x1000u + 4u, 2u);
        SbSleepMs(1u);

        st = SbEnableRcg(saves, save_cnt, save_cap, mclkcc, lens->mclk_rcg_off, 1u, FALSE);
        if (NT_SUCCESS(st)) st = SbEnableBranch(saves, save_cnt, save_cap, mclkcc, lens->mclk_cbcr_off, TRUE);
        if (!NT_SUCCESS(st)) return st;

        SbTlmmClaimPin(saves, save_cnt, save_cap, tlmm, lens->mclk_gpio, lens->mclk_tlmm_ctl_low10);
        SbTlmmClaimPin(saves, save_cnt, save_cap, tlmm, lens->sda_gpio, lens->i2c_tlmm_ctl_low10);
        SbTlmmClaimPin(saves, save_cnt, save_cap, tlmm, lens->scl_gpio, lens->i2c_tlmm_ctl_low10);
        SbSleepMs(8u);
        return STATUS_SUCCESS;
    }

    /* 4. Configure MCLK1..4 (19.2 MHz XO) & TLMM mux */
    st = SbEnableRcg(saves, save_cnt, save_cap, mclkcc, lens->mclk_rcg_off, 1u, FALSE);
    if (NT_SUCCESS(st)) st = SbEnableBranch(saves, save_cnt, save_cap, mclkcc, lens->mclk_cbcr_off, TRUE);
    if (!NT_SUCCESS(st)) return st;

    SbTlmmClaimPin(saves, save_cnt, save_cap, tlmm, lens->mclk_gpio, lens->mclk_tlmm_ctl_low10);
    if (lens->bus_type == DADA_BUS_CCI0_M1 || lens->bus_type == DADA_BUS_CCI1_M0) {
        SbTlmmClaimPin(saves, save_cnt, save_cap, tlmm, lens->sda_gpio, lens->i2c_tlmm_ctl_low10);
        SbTlmmClaimPin(saves, save_cnt, save_cap, tlmm, lens->scl_gpio, lens->i2c_tlmm_ctl_low10);
    }
    SbSleepMs(2u);

    /* 5. Crisp hardware reset pulse AFTER rails & MCLK are active, then release RESET HIGH */
    SbSaveWr32(saves, save_cnt, save_cap, tlmm, lens->reset_gpio * 0x1000u + 4u, 0u);
    SbSleepMs(3u);
    SbTlmmClaimPin(saves, save_cnt, save_cap, tlmm, lens->reset_gpio, 0x203u);
    SbSaveWr32(saves, save_cnt, save_cap, tlmm, lens->reset_gpio * 0x1000u + 4u, 2u);
    SbSleepMs((lens->lens_id == DADA_LENS_ULTRA) ? 20u : 15u);
    return STATUS_SUCCESS;
}

static NTSTATUS SbInitControlBusLocked(const DADA_LENS_DESC *lens, const SB_BUS_POWER *bp,
                                       PUCHAR tlmm, PUCHAR ctrl, SB_QUP_SE_STATE *qup,
                                       PULONG out_bus_ver) {
    if (lens->bus_type == DADA_BUS_CCI0_M1 || lens->bus_type == DADA_BUS_CCI1_M0) {
        return SbCciInit(ctrl, lens->cci_master, out_bus_ver);
    }
    NTSTATUS st = SbQupSeAcquire(qup, lens, bp->Gcc, tlmm, ctrl);
    if (out_bus_ver) {
        if (NT_SUCCESS(st)) {
            *out_bus_ver = SbRd32(ctrl, GENI_FW_REVISION_RO);
        } else if (qup->Diag.Valid && qup->Diag.FwRev != 0u) {
            *out_bus_ver = qup->Diag.FwRev;
        }
    }
    return st;
}

/* ---- File Reader for External DSRG / DSR2 Blobs (graceful fallback if missing) ---- */
static NTSTATUS SbReadKernelFile(const WCHAR *nt_path, PUCHAR *out_buf, ULONG *out_size, ULONG max_bytes) {
    *out_buf = NULL;
    *out_size = 0u;
    UNICODE_STRING u;
    RtlInitUnicodeString(&u, nt_path);
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    HANDLE h = NULL;
    IO_STATUS_BLOCK iosb = {0};
    NTSTATUS st = ZwCreateFile(&h, FILE_READ_DATA | SYNCHRONIZE, &oa, &iosb, NULL,
                               FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ, FILE_OPEN,
                               FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
    if (!NT_SUCCESS(st)) return st;

    FILE_STANDARD_INFORMATION fsi = {0};
    st = ZwQueryInformationFile(h, &iosb, &fsi, sizeof(fsi), FileStandardInformation);
    if (!NT_SUCCESS(st) || fsi.EndOfFile.QuadPart <= 0 || (ULONGLONG)fsi.EndOfFile.QuadPart > max_bytes) {
        ZwClose(h);
        return NT_SUCCESS(st) ? STATUS_FILE_TOO_LARGE : st;
    }

    ULONG sz = (ULONG)fsi.EndOfFile.QuadPart;
    PUCHAR buf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, sz, SB_TAG);
    if (!buf) {
        ZwClose(h);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    LARGE_INTEGER off = {0};
    st = ZwReadFile(h, NULL, NULL, NULL, &iosb, buf, sz, &off, NULL);
    ZwClose(h);
    if (!NT_SUCCESS(st) || iosb.Information != sz) {
        ExFreePoolWithTag(buf, SB_TAG);
        return NT_SUCCESS(st) ? STATUS_END_OF_FILE : st;
    }
    *out_buf = buf;
    *out_size = sz;
    return STATUS_SUCCESS;
}

static BOOLEAN SbAsciiStrEqual(_In_opt_ const CHAR *a, _In_opt_ const CHAR *b) {
    if (!a || !b) return (a == b);
    while (*a && *b) {
        if (*a != *b) return FALSE;
        a++;
        b++;
    }
    return (*a == *b);
}

static NTSTATUS SbTryLoadRegBlobFile(const DADA_LENS_DESC *lens, const CHAR *blob_name,
                                     PUCHAR *out_pool, DADA_PARSED_REG_BLOB *out_parsed) {
    if (!lens || !blob_name || !blob_name[0]) return STATUS_OBJECT_NAME_NOT_FOUND;

    WCHAR path[DADA_PKG_DIR_MAX_CHARS];
    PUCHAR raw = NULL;
    ULONG raw_sz = 0u;
    NTSTATUS st = STATUS_OBJECT_NAME_NOT_FOUND;

    /* Prefer external C:\ProgramData\Dada\Isp\, falling back to DriverStore (%13%\isp\). */
    {
        static const WCHAR kPrefix[] = L"\\??\\C:\\ProgramData\\Dada\\Isp\\";
        ULONG pos = 0u;
        for (ULONG i = 0; kPrefix[i] && pos + 2u < RTL_NUMBER_OF(path); i++) path[pos++] = kPrefix[i];
        for (ULONG i = 0; blob_name[i] && pos + 1u < RTL_NUMBER_OF(path); i++) {
            path[pos++] = (WCHAR)(UCHAR)blob_name[i];
        }
        path[pos] = L'\0';
        st = SbReadKernelFile(path, &raw, &raw_sz, DADA_SENSOR_MAX_REG_BLOB_BYTES);
    }

    if (!NT_SUCCESS(st) || !raw) {
        WCHAR rel[128];
        ULONG rpos = 0u;
        static const WCHAR kRelPrefix[] = L"isp\\";
        for (ULONG i = 0; kRelPrefix[i] && rpos + 2u < RTL_NUMBER_OF(rel); i++) rel[rpos++] = kRelPrefix[i];
        for (ULONG i = 0; blob_name[i] && rpos + 1u < RTL_NUMBER_OF(rel); i++) rel[rpos++] = (WCHAR)(UCHAR)blob_name[i];
        rel[rpos] = L'\0';
        if (DadaFwDirBuildPath(rel, path, RTL_NUMBER_OF(path))) {
            st = SbReadKernelFile(path, &raw, &raw_sz, DADA_SENSOR_MAX_REG_BLOB_BYTES);
        }
        if ((!NT_SUCCESS(st) || !raw) && DadaPkgDirBuildPath(rel, path, RTL_NUMBER_OF(path))) {
            st = SbReadKernelFile(path, &raw, &raw_sz, DADA_SENSOR_MAX_REG_BLOB_BYTES);
        }
    }

    if (NT_SUCCESS(st) && raw) {
        if (DadaSensorParseRegBlob(raw, raw_sz, lens, out_parsed) == 0) {
            *out_pool = raw;
            return STATUS_SUCCESS;
        }
        ExFreePoolWithTag(raw, SB_TAG);
        return STATUS_INVALID_IMAGE_FORMAT;
    }
    return NT_SUCCESS(st) ? STATUS_OBJECT_NAME_NOT_FOUND : st;
}

static NTSTATUS SbLoadLensRegBlobOrFallback(const DADA_LENS_DESC *lens,
                                            ULONG req_w, ULONG req_h, ULONG req_fps,
                                            PUCHAR *out_pool, DADA_PARSED_REG_BLOB *out_parsed) {
    *out_pool = NULL;
    const CHAR *mode_blob = DadaSensorGetRegBlobName(lens->lens_id, req_w, req_h, req_fps);
    if (mode_blob && NT_SUCCESS(SbTryLoadRegBlobFile(lens, mode_blob, out_pool, out_parsed))) {
        return STATUS_SUCCESS;
    }

    if (lens->reg_blob_name && !SbAsciiStrEqual(mode_blob, lens->reg_blob_name)) {
        if (NT_SUCCESS(SbTryLoadRegBlobFile(lens, lens->reg_blob_name, out_pool, out_parsed))) {
            out_parsed->mode.is_fallback = 1u;
            return STATUS_SUCCESS;
        }
    }

    if (DadaSensorGetBuiltinFallback(lens->lens_id, out_parsed) == 0) {
        return STATUS_SUCCESS;
    }
    return STATUS_INVALID_IMAGE_FORMAT;
}

/* ---- CSIPHY1..4 (C-PHY & D-PHY), CSID0..2, MC_TFE0..2 Programming ---- */
static VOID SbWriteCphyTable(PUCHAR phy, const PHY_REG *tbl, ULONG cnt, ULONG settle) {
    for (ULONG i = 0; i < cnt; i++) {
        ULONG val = tbl[i].Value;
        if (tbl[i].Kind == 1u && settle) val = settle & 0xFFu;
        if (tbl[i].Kind == 2u && settle) val = (settle >> 8) & 0xFFu;
        if (tbl[i].Kind == 3u) continue;
        SbWr32(phy, tbl[i].Address, val);
        if (tbl[i].Delay) SbSleepUs(tbl[i].Delay);
    }
}

static VOID SbWriteDphyTable(PUCHAR phy, const DADA_CSIPHY_REG_OP *tbl, ULONG cnt,
                             ULONG settle, BOOLEAN skew_cal_en) {
    for (ULONG i = 0; i < cnt; i++) {
        ULONG val = tbl[i].value;
        if (tbl[i].kind == 1u && settle) val = settle & 0xFFu;
        else if (tbl[i].kind == 2u && settle) val = (settle >> 8) & 0xFFu;
        else if (tbl[i].kind == 3u) continue;
        else if (tbl[i].kind == 4u && !skew_cal_en) val = 0u;
        SbWr32(phy, tbl[i].addr, val);
        if (tbl[i].delay_us) SbSleepUs(tbl[i].delay_us);
    }
}

static NTSTATUS SbConfigureCsiphy(PUCHAR phy, const DADA_LENS_DESC *lens,
                                  const DADA_SENSOR_MODE_INFO *mode,
                                  ULONG explicit_rate_mbps, ULONG explicit_settle,
                                  PULONG out_rate_idx) {
    ULONG settle = explicit_settle ? explicit_settle
                                   : (mode->settle_cnt ? mode->settle_cnt : lens->csiphy.default_settle_cnt);
    ULONG lanes_mask = 0u;
    if (mode->phy_type == DADA_PHY_CPHY) {
        lanes_mask = CamCphyLaneMask(lens->csiphy.lane_assign, mode->lanes);
    } else {
        lanes_mask = DadaSensorDphyLaneEnableMask(mode->lanes);
    }
    if (lanes_mask == 0u) return STATUS_INVALID_PARAMETER;

    SbWr32(phy, 0x1014u, 0u);
    SbWriteCphyTable(phy, PhyReset, RTL_NUMBER_OF(PhyReset), 0u);
    SbWr32(phy, 0x1014u, lanes_mask);

    /* AON CAM mux select bits (0x01E0/0x01E4) live in CPAS_TOP (0x0AC04000), not CSIPHY;
     * SbPowerUpLensSensor() already clears them per aon-camera-id before MCLK/probe. */

    if (mode->phy_type == DADA_PHY_CPHY) {
        ULONG base_rate = explicit_rate_mbps ? explicit_rate_mbps
                                             : ((mode->data_rate_mbps * 228u + 50u) / 100u);
        ULONGLONG rate_bps = (ULONGLONG)base_rate * 1000000ULL;
        ULONG r_idx = 0u;
        for (; r_idx < RTL_NUMBER_OF(PhyRates); r_idx++) {
            if (rate_bps <= PhyRates[r_idx].Bandwidth) break;
        }
        if (r_idx >= RTL_NUMBER_OF(PhyRates)) r_idx = RTL_NUMBER_OF(PhyRates) - 1u;
        if (out_rate_idx) *out_rate_idx = r_idx;

        SbWriteCphyTable(phy, PhyCommon, RTL_NUMBER_OF(PhyCommon), 0u);
        SbWriteCphyTable(phy, PhyRates[r_idx].Registers, PhyRates[r_idx].Count, settle);
        SbWriteCphyTable(phy, PhyCphy, RTL_NUMBER_OF(PhyCphy), settle);
        SbWriteCphyTable(phy, PhyResetExit, RTL_NUMBER_OF(PhyResetExit), 0u);
    } else {
        if (out_rate_idx) *out_rate_idx = 0u;
        uint32_t cmn_cnt = 0u, dphy_cnt = 0u, exit_cnt = 0u;
        const DADA_CSIPHY_REG_OP *cmn_tbl  = DadaCsiphyGetCommon2PhRegs(&cmn_cnt);
        const DADA_CSIPHY_REG_OP *dphy_tbl = DadaCsiphyGet2PhRegs(&dphy_cnt);
        const DADA_CSIPHY_REG_OP *exit_tbl = DadaCsiphyGetResetExit2PhRegs(&exit_cnt);
        BOOLEAN skew = (mode->skew_cal_en != 0u) || (explicit_rate_mbps > 1500u);

        SbWriteDphyTable(phy, cmn_tbl, cmn_cnt, 0u, FALSE);
        SbWriteDphyTable(phy, dphy_tbl, dphy_cnt, settle, skew);
        SbWriteDphyTable(phy, exit_tbl, exit_cnt, 0u, FALSE);
    }

    for (ULONG i = 0; i < 22u; i++) SbWr32(phy, 0x102Cu + 4u * i, 0u);
    SbWr32(phy, 0x1014u, lanes_mask);
    return STATUS_SUCCESS;
}

static NTSTATUS SbResetCsid(PUCHAR csid) {
    SbWr32(csid, 0x88u, 0u);
    SbWr32(csid, 0x8Cu, 1u);
    SbWr32(csid, 0x14u, 1u);
    SbWr32(csid, 0x0Cu, 0x11u);
    SbWr32(csid, 0x10u, 1u);
    NTSTATUS st = SbPollReg(csid, 0x84u, 1u, 1u, 50000u);
    if (NT_SUCCESS(st)) {
        SbWr32(csid, 0x8Cu, 1u);
        SbWr32(csid, 0x14u, 1u);
    }
    return st;
}

static NTSTATUS SbEnableRxAndTfeClocks(const DADA_LENS_DESC *lens, PUCHAR camcc,
                                       SB_REG_SAVE *saves, ULONG *save_cnt, ULONG save_cap) {
    NTSTATUS st;
    /* Lock TFE PLL (PLL3/4/5 = 360.28 MHz) and enable TFE0/1/2 GDSC */
    st = SbEnablePll(saves, save_cnt, save_cap, camcc, lens->tfe.pll_off, 0x25u, 0x8777u, 0x0400u);
    if (NT_SUCCESS(st)) st = SbEnableGdsc(saves, save_cnt, save_cap, camcc, lens->tfe.gdsc_off);
    if (NT_SUCCESS(st)) st = SbEnableRcg(saves, save_cnt, save_cap, camcc, lens->csid.cphy_rx_rcg_off, 0x100105u, TRUE);
    if (NT_SUCCESS(st)) st = SbEnableRcg(saves, save_cnt, save_cap, camcc, lens->csid.csid_rcg_off, 0x100105u, TRUE);
    if (NT_SUCCESS(st)) st = SbEnableRcg(saves, save_cnt, save_cap, camcc, lens->tfe.rcg_off, 0x100601u, TRUE);
    if (NT_SUCCESS(st)) st = SbEnableRcg(saves, save_cnt, save_cap, camcc, lens->csiphy.timer_rcg_off, 0x100105u, TRUE);

    const ULONG branches[] = {
        lens->csiphy.timer_cbcr_off,
        lens->csiphy.phy_cbcr_off,
        lens->csid.cphy_rx_cbcr_off,
        lens->csid.csid_cbcr_off,
        lens->tfe.main_cbcr_off,
        lens->tfe.rt_main_cbcr_off,
        lens->tfe.bayer_cbcr_off,
        lens->tfe.rt_bayer_cbcr_off,
        lens->tfe.main_ahb_cbcr_off,
        lens->tfe.bayer_ahb_cbcr_off,
    };
    for (ULONG i = 0; i < RTL_NUMBER_OF(branches) && NT_SUCCESS(st); i++) {
        st = SbEnableBranch(saves, save_cnt, save_cap, camcc, branches[i], FALSE);
    }
    return st;
}

static VOID SbProgramCsidAndTfe(PUCHAR csid, PUCHAR tfe, const DADA_LENS_DESC *lens,
                                const DADA_SENSOR_MODE_INFO *mode,
                                UCHAR vc, UCHAR dt, BOOLEAN rx_only,
                                ULONGLONG buf0_pa, ULONGLONG buf1_pa) {
    SbWr32(csid, 0x88u, 0u);  SbWr32(csid, 0x98u, 0u);  SbWr32(csid, 0xA8u, 0u);
    SbWr32(csid, 0xB8u, 0u);  SbWr32(csid, 0xC8u, 0u);  SbWr32(csid, 0x118u, 0u);
    SbWr32(csid, 0x8Cu, MAXULONG); SbWr32(csid, 0x9Cu, MAXULONG); SbWr32(csid, 0xACu, MAXULONG);
    SbWr32(csid, 0xBCu, MAXULONG); SbWr32(csid, 0xCCu, MAXULONG); SbWr32(csid, 0x11Cu, MAXULONG);
    SbWr32(csid, 0x14u, 1u);

    DADA_CSIPHY_DESC eff_phy = lens->csiphy;
    eff_phy.phy_type = mode->phy_type;
    eff_phy.lanes    = mode->lanes;
    if (mode->phy_type == DADA_PHY_DPHY && mode->lanes == 2u) eff_phy.lane_assign = 0x0010u;

    SbWr32(csid, 0x400u, DadaSensorBuildCsidRxCfg0(&eff_phy));
    SbWr32(csid, 0x404u, DadaSensorBuildCsidRxCfg1(&eff_phy));
    SbWr32(csid, 0x408u, DadaSensorBuildCsidCaptureCtrl(&eff_phy, vc, dt));

    const ULONG csid_cfg1 = 0x00001991u;
    SbWr32(csid, 0xE0Cu, 0u);
    SbWr32(csid, 0xE10u, csid_cfg1);
    SbWr32(csid, 0xE14u, 0x09u);
    SbWr32(csid, 0xE48u, 0u); SbWr32(csid, 0xE4Cu, 1u); SbWr32(csid, 0xE50u, 1u); SbWr32(csid, 0xE54u, 0u);
    SbWr32(csid, 0xE58u, ((ULONG)mode->width - 1u) << 16);
    SbWr32(csid, 0xE5Cu, ((ULONG)mode->height - 1u) << 16);
    SbWr32(csid, 0xE60u, 0u); SbWr32(csid, 0xE64u, 0u); SbWr32(csid, 0xE68u, 0u); SbWr32(csid, 0xE6Cu, 0u);
    SbWr32(csid, 0xE88u, 3u);
    SbWr32(csid, 0xE8Cu, ((ULONG)mode->height << 16) | (ULONG)mode->width);

    if (rx_only) {
        SbWr32(csid, 0xE04u, 0u);
        SbWr32(csid, 0xE00u, SbRd32(csid, 0xE00u) & ~0x80000000u);
        return;
    }

    const ULONG rdi_cfg0 = DadaSensorBuildCsidRdiCfg0(vc, dt);
    SbWr32(csid, 0xE00u, rdi_cfg0);

    SbWr32(tfe, 0x80u, 0u);
    SbWr32(tfe, 0x818u, 0u);
    SbWr32(tfe, 0x81Cu, 0u);
    SbWr32(tfe, 0x84u, MAXULONG); SbWr32(tfe, 0x7Cu, 1u);
    SbWr32(tfe, 0x820u, MAXULONG); SbWr32(tfe, 0x824u, MAXULONG); SbWr32(tfe, 0x830u, 1u);
    SbWr32(tfe, 0x808u, 0x07FFFFFFu);
    SbWr32(tfe, 0x924u, 0u);
    SbWr32(tfe, 0x858u, 0x1036u);
    SbWr32(tfe, 0x240Cu, ((ULONG)mode->height << 16) | (ULONG)mode->width);
    SbWr32(tfe, 0x2410u, 0u);
    SbWr32(tfe, 0x2414u, mode->stride);
    SbWr32(tfe, 0x2418u, 0x0Cu);
    SbWr32(tfe, 0x2408u, mode->frame_bytes >> 8);
    SbWr32(tfe, 0x2428u, 0u);
    SbWr32(tfe, 0x247Cu, 11u << 8);
    SbWr32(tfe, 0x2430u, 0u); SbWr32(tfe, 0x2434u, 1u); SbWr32(tfe, 0x2438u, 0u); SbWr32(tfe, 0x243Cu, 1u);
    SbWr32(tfe, 0x2460u, 1u);
    SbWr32(tfe, 0x2464u, MAXULONG);
    SbWr32(tfe, 0x1ECu, 3u);
    SbWr32(tfe, 0x2468u, 0u); SbWr32(tfe, 0x2470u, 0u); SbWr32(tfe, 0x2478u, 0u);
    SbWr32(tfe, 0x2404u, (ULONG)(buf0_pa >> 8));
    SbWr32(tfe, 0x2400u, 1u);

    /* Paired RDI1 / WM24 at buf1_pa (PA[8]==1) */
    static const ULONG kWmCopyOffs[16] = {
        0x2408u, 0x240Cu, 0x2410u, 0x2414u, 0x2418u, 0x2428u,
        0x2430u, 0x2434u, 0x2438u, 0x243Cu, 0x2460u, 0x2464u,
        0x2468u, 0x2470u, 0x2478u, 0x247Cu
    };
    for (ULONG i = 0; i < RTL_NUMBER_OF(kWmCopyOffs); i++) {
        SbWr32(tfe, kWmCopyOffs[i] + 0x100u, SbRd32(tfe, kWmCopyOffs[i]));
    }
    SbWr32(tfe, 0x2504u, (ULONG)(buf1_pa >> 8));
    SbWr32(tfe, 0x2500u, 1u);

    static const ULONG kCsidRdiCopyOffs[13] = {
        0xE0Cu, 0xE48u, 0xE4Cu, 0xE50u, 0xE54u, 0xE58u, 0xE5Cu,
        0xE60u, 0xE64u, 0xE68u, 0xE6Cu, 0xE88u, 0xE8Cu
    };
    for (ULONG i = 0; i < RTL_NUMBER_OF(kCsidRdiCopyOffs); i++) {
        SbWr32(csid, kCsidRdiCopyOffs[i] + 0x200u, SbRd32(csid, kCsidRdiCopyOffs[i]));
    }
    SbWr32(csid, 0x128u, 0u);
    SbWr32(csid, 0x12Cu, MAXULONG);
    SbWr32(csid, 0x14u, 1u);
    SbWr32(csid, 0x1010u, csid_cfg1 & ~1u);
    SbWr32(csid, 0x1014u, 0u);
    SbWr32(csid, 0x1000u, rdi_cfg0);
    SbWr32(csid, 0x1004u, 1u);

    SbWr32(csid, 0x28u, 0u);
    SbWr32(csid, 0xE04u, 1u);
    SbWr32(csid, 0x18u, 0x300u);
    SbWr32(csid, 0x1Cu, 0x300u);
    SbWr32(csid, 0x20u, 1u);
}

static BOOLEAN SbRegOpHasSpecialDelay(const DADA_SENSOR_REG_OP *op, USHORT cur_page) {
    if (op->delay_ms != 0u) return TRUE;
    if (cur_page == 0x4000u) {
        /* Generic/S5KJN1 SW reset (0x0103/0x6010=1 -> 5ms) & S5KJN1 boot (0x6226=1 -> 10ms) */
        if ((op->addr == 0x0103u || op->addr == 0x6010u || op->addr == 0x6226u) &&
            (op->val & 0xFFu) == 1u) return TRUE;
        /* S5KJN5 MCU/TNP boot release (0x7002=0x0008 -> stock 5000us delay in Chromatix sensormodule) */
        if (op->addr == 0x7002u && op->val == 0x0008u) return TRUE;
        /* Stream on/off & frame_count poll entries must never merge into a multi-word burst */
        if (op->addr == 0x0100u || op->addr == 0x0005u) return TRUE;
    }
    return FALSE;
}

static NTSTATUS SbApplyRegSectionLocked(const DADA_LENS_DESC *lens, SB_QUP_SE_STATE *qup, PUCHAR ctrl,
                                        UCHAR slave7, const DADA_PARSED_REG_BLOB *parsed,
                                        DADA_REG_SECTION sec, PULONG regs_written, BOOLEAN allow_burst) {
    ULONG cnt = 0u;
    if (sec == DADA_REG_SEC_INIT) cnt = parsed->init_count;
    else if (sec == DADA_REG_SEC_MODE) cnt = parsed->mode_count;
    else if (sec == DADA_REG_SEC_ON) cnt = parsed->on_count;
    else if (sec == DADA_REG_SEC_OFF) cnt = parsed->off_count;

    const BOOLEAN use_cci_burst = allow_burst &&
                                  (lens->bus_type == DADA_BUS_CCI0_M1 || lens->bus_type == DADA_BUS_CCI1_M0);
    USHORT cur_page = 0x4000u;

    for (ULONG i = 0; i < cnt; i++) {
        DADA_SENSOR_REG_OP op;
        if (DadaSensorGetRegOp(parsed, sec, i, &op) != 0) return STATUS_DATA_ERROR;

        if (op.addr == 0xFCFCu && op.val_bytes == DADA_REG_VAL_WIDTH_16) {
            cur_page = op.val;
        }

        /* Stock S5KJN5 streamOff[2] (0x0005 == 0xFF, 1-byte, op=4 POLL, timeout 30ms) was flattened into
         * DSR2 without the op=4 flag; poll read-only frame_count 0x0005 instead of writing to it. */
        if (sec == DADA_REG_SEC_OFF && lens->lens_id == DADA_LENS_TELE3X &&
            cur_page == 0x4000u && op.addr == 0x0005u && op.val_bytes == 1u && op.val == 0xFFu) {
            const ULONG poll_ms = (op.delay_ms != 0u) ? op.delay_ms : 30u;
            for (ULONG p = 0u; p < poll_ms; p++) {
                UCHAR fc = 0u;
                if (NT_SUCCESS(SbRawRead16Locked(lens, qup, ctrl, slave7, 0x0005u, &fc, 1u, NULL)) &&
                    fc == 0xFFu) {
                    break;
                }
                SbSleepMs(1u);
            }
            if (regs_written) (*regs_written)++;
            continue;
        }

        if (use_cci_burst && op.val_bytes == DADA_REG_VAL_WIDTH_16 &&
            !SbRegOpHasSpecialDelay(&op, cur_page) && op.addr != 0xFCFCu) {
            USHORT burst_vals[4];
            burst_vals[0] = op.val;
            ULONG run = 1u;
            while (run < 4u && (i + run) < cnt) {
                DADA_SENSOR_REG_OP next;
                if (DadaSensorGetRegOp(parsed, sec, i + run, &next) != 0) return STATUS_DATA_ERROR;
                if (next.val_bytes != DADA_REG_VAL_WIDTH_16 ||
                    SbRegOpHasSpecialDelay(&next, cur_page) ||
                    next.addr == 0xFCFCu ||
                    ((ULONG)op.addr + 2u * run) != (ULONG)next.addr) {
                    break;
                }
                burst_vals[run++] = next.val;
            }
            if (run > 1u) {
                NTSTATUS st = SbCciWriteBurst16(ctrl, lens->cci_master, slave7, op.addr, burst_vals, run);
                if (!NT_SUCCESS(st)) return st;
                if (regs_written) *regs_written += run;
                i += run - 1u;
                continue;
            }
        }

        NTSTATUS st = SbRawWrite16Locked(lens, qup, ctrl, slave7, op.addr, op.val, op.val_bytes);
        if (!NT_SUCCESS(st)) return st;
        if (regs_written) (*regs_written)++;

        if (op.delay_ms) {
            SbSleepMs(op.delay_ms);
        } else if (cur_page == 0x4000u) {
            /* Enforce exact stock Chromatix V5.2.1 delays that DSR2 blobs omit when delayUsRecId wasn't exported:
             *  - S5KJN5 INIT[10]: 0x7002 = 0x0008 -> 5000us (use 8ms safe margin so 0x6170..0x8108/0x2006 never race MCU boot)
             *  - S5KJN5 OFF[1]:   0x0100 = 0x0000 -> 5000us
             *  - S5KJN1 INIT[5]:  0x6010 = 0x0001 -> 5000us; INIT[6]: 0x6226 = 0x0001 -> 10000us
             *  - Generic SW reset 0x0103 = 0x01   -> 5000us */
            if (op.addr == 0x7002u && op.val == 0x0008u) {
                SbSleepMs(8u);
            } else if (op.addr == 0x6226u && (op.val & 0xFFu) == 1u) {
                SbSleepMs(10u);
            } else if ((op.addr == 0x0103u || op.addr == 0x6010u) && (op.val & 0xFFu) == 1u) {
                SbSleepMs(5u);
            } else if (sec == DADA_REG_SEC_OFF && lens->lens_id == DADA_LENS_TELE3X &&
                       op.addr == 0x0100u && op.val == 0x0000u) {
                SbSleepMs(5u);
            }
        }
    }
    return STATUS_SUCCESS;
}

/* Re-write ONLY page 0x2006 (S5KJN5 TNP SRAM) using direct 0xFCFC=0x2006 + 4-word CCI bursts,
 * without resetting the sensor or disturbing verified 0x4000/0x2000/0x2002 direct writes. */
static NTSTATUS SbApplyS5kTnpPageBurstLocked(const DADA_LENS_DESC *lens, SB_QUP_SE_STATE *qup, PUCHAR ctrl,
                                             UCHAR slave7, const DADA_PARSED_REG_BLOB *parsed,
                                             PULONG out_words_written) {
    if (out_words_written) *out_words_written = 0u;
    const ULONG cnt = parsed->init_count;
    USHORT cur_page = 0x4000u;
    BOOLEAN page_selected = FALSE;
    ULONG written = 0u;

    for (ULONG i = 0u; i < cnt; i++) {
        DADA_SENSOR_REG_OP op;
        if (DadaSensorGetRegOp(parsed, DADA_REG_SEC_INIT, i, &op) != 0) return STATUS_DATA_ERROR;
        if (op.addr == 0xFCFCu && op.val_bytes == DADA_REG_VAL_WIDTH_16) {
            cur_page = op.val;
            continue;
        }
        if (cur_page != 0x2006u) continue;

        if (!page_selected) {
            NTSTATUS pst = SbRawWrite16Locked(lens, qup, ctrl, slave7, 0xFCFCu, 0x2006u, DADA_REG_VAL_WIDTH_16);
            if (!NT_SUCCESS(pst)) return pst;
            page_selected = TRUE;
        }

        if (op.val_bytes != DADA_REG_VAL_WIDTH_16) {
            NTSTATUS st1 = SbRawWrite16Locked(lens, qup, ctrl, slave7, op.addr, op.val, op.val_bytes);
            if (!NT_SUCCESS(st1)) {
                (VOID)SbRawWrite16Locked(lens, qup, ctrl, slave7, 0xFCFCu, 0x4000u, DADA_REG_VAL_WIDTH_16);
                return st1;
            }
            written++;
            continue;
        }

        USHORT burst_vals[4];
        burst_vals[0] = op.val;
        ULONG run = 1u;
        while (run < 4u && (i + run) < cnt) {
            DADA_SENSOR_REG_OP next;
            if (DadaSensorGetRegOp(parsed, DADA_REG_SEC_INIT, i + run, &next) != 0) return STATUS_DATA_ERROR;
            if (next.addr == 0xFCFCu || next.val_bytes != DADA_REG_VAL_WIDTH_16 ||
                ((ULONG)op.addr + 2u * run) != (ULONG)next.addr) {
                break;
            }
            burst_vals[run++] = next.val;
        }
        const BOOLEAN is_cci = (lens->bus_type == DADA_BUS_CCI0_M1 || lens->bus_type == DADA_BUS_CCI1_M0);
        NTSTATUS st = (run > 1u && is_cci)
            ? SbCciWriteBurst16(ctrl, lens->cci_master, slave7, op.addr, burst_vals, run)
            : SbRawWrite16Locked(lens, qup, ctrl, slave7, op.addr, op.val, DADA_REG_VAL_WIDTH_16);
        if (!NT_SUCCESS(st)) {
            (VOID)SbRawWrite16Locked(lens, qup, ctrl, slave7, 0xFCFCu, 0x4000u, DADA_REG_VAL_WIDTH_16);
            return st;
        }
        if (run > 1u && is_cci) {
            written += run;
            i += run - 1u;
        } else {
            written++;
        }
    }

    if (page_selected) {
        NTSTATUS pst = SbRawWrite16Locked(lens, qup, ctrl, slave7, 0xFCFCu, 0x4000u, DADA_REG_VAL_WIDTH_16);
        if (!NT_SUCCESS(pst)) return pst;
    }
    if (out_words_written) *out_words_written = written;
    return STATUS_SUCCESS;
}

static NTSTATUS SbWriteKernelFile(const WCHAR *nt_path, const UCHAR *buf, ULONG size) {
    UNICODE_STRING u;
    RtlInitUnicodeString(&u, nt_path);
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    HANDLE h = NULL;
    IO_STATUS_BLOCK iosb = {0};
    NTSTATUS st = ZwCreateFile(&h, FILE_WRITE_DATA | SYNCHRONIZE, &oa, &iosb, NULL,
                               FILE_ATTRIBUTE_NORMAL, 0, FILE_OVERWRITE_IF,
                               FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE | FILE_WRITE_THROUGH, NULL, 0);
    if (!NT_SUCCESS(st)) return st;
    LARGE_INTEGER off = {0};
    st = ZwWriteFile(h, NULL, NULL, NULL, &iosb, (PVOID)buf, size, &off, NULL);
    ZwClose(h);
    return (NT_SUCCESS(st) && iosb.Information == size) ? STATUS_SUCCESS : (NT_SUCCESS(st) ? STATUS_IO_DEVICE_ERROR : st);
}

static VOID SbCacheCleanInvalidate(_In_opt_ PVOID va, _In_ ULONG bytes) {
    if (!va || bytes == 0u) return;
#if defined(__aarch64__) || defined(_M_ARM64)
    ULONG_PTR p = (ULONG_PTR)va & ~(ULONG_PTR)63u;
    const ULONG_PTR end = (ULONG_PTR)va + (ULONG_PTR)bytes;
    while (p < end) {
        __asm__ __volatile__("dc civac, %0" : : "r"(p) : "memory");
        p += 64u;
    }
    __asm__ __volatile__("dsb sy" : : : "memory");
#else
    KeMemoryBarrier();
#endif
}

static VOID SbAllocRingSlotFree(DADA_SENSOR_RING_SLOT *slot) {
    if (slot->Buf1Va) {
        MmFreeContiguousMemorySpecifyCache(slot->Buf1Va, slot->Buf1AllocBytes, MmCached);
        slot->Buf1Va = NULL;
    }
    slot->Buf1Pa.QuadPart = 0;
    slot->Buf1AllocBytes = 0u;
    if (slot->Va) {
        MmFreeContiguousMemorySpecifyCache(slot->Va, slot->AllocBytes, MmCached);
        slot->Va = NULL;
    }
    slot->Pa.QuadPart = 0;
    slot->AllocBytes = 0u;
    slot->Buf1Offset = 0u;
}

VOID DadaSensorBusFreeDmaCache(VOID) {
    if (gSlotCacheLock) {
        WdfWaitLockAcquire(gSlotCacheLock, NULL);
    }
    for (ULONG i = 0; i < DADA_SENSOR_RING_MAX_SLOTS; i++) {
        SbAllocRingSlotFree(&gSlotCache[i]);
    }
    if (gSlotCacheLock) {
        WdfWaitLockRelease(gSlotCacheLock);
    }
}

static VOID SbReleaseRingSlotCached(ULONG slot_idx, DADA_SENSOR_RING_SLOT *slot) {
    if (!slot || !slot->Va) return;
    if (slot_idx < DADA_SENSOR_RING_MAX_SLOTS && gSlotCacheLock &&
        slot->Buf1Va != NULL &&
        slot->AllocBytes <= SB_RING_SLOT_CACHE_MAX_BYTES &&
        slot->Buf1AllocBytes <= SB_RING_SLOT_CACHE_MAX_BYTES) {
        DADA_SENSOR_RING_SLOT evicted = {0};
        WdfWaitLockAcquire(gSlotCacheLock, NULL);
        if (gSlotCache[slot_idx].Va == NULL ||
            gSlotCache[slot_idx].AllocBytes < slot->AllocBytes ||
            gSlotCache[slot_idx].Buf1AllocBytes < slot->Buf1AllocBytes) {
            evicted = gSlotCache[slot_idx];
            gSlotCache[slot_idx] = *slot;
            RtlZeroMemory(slot, sizeof(*slot));
        }
        WdfWaitLockRelease(gSlotCacheLock);
        if (evicted.Va || evicted.Buf1Va) {
            SbAllocRingSlotFree(&evicted);
        }
        if (!slot->Va) return;
    }
    SbAllocRingSlotFree(slot);
}

static PUCHAR SbAllocBelow4G(ULONG alloc_sz, BOOLEAN prefer_outside_icp, _Out_ PHYSICAL_ADDRESS *out_pa) {
    PHYSICAL_ADDRESS low = {0}, high = {0}, boundary = {0};
    out_pa->QuadPart = 0;
    PUCHAR va = NULL;
    if (prefer_outside_icp) {
        low.QuadPart = 0ULL;
        high.QuadPart = 0x9FFFFFFFULL;
        va = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(alloc_sz, low, high, boundary, MmCached);
        if (!va) {
            low.QuadPart = 0xE0000000ULL;
            high.QuadPart = 0xFFFF0000ULL;
            va = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(alloc_sz, low, high, boundary, MmCached);
        }
    }
    if (!va) {
        low.QuadPart = 0ULL;
        high.QuadPart = 0xFFFF0000ULL;
        va = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(alloc_sz, low, high, boundary, MmCached);
    }
    if (!va) return NULL;
    PHYSICAL_ADDRESS pa = MmGetPhysicalAddress(va);
    if (pa.HighPart != 0 ||
        (ULONGLONG)pa.QuadPart + alloc_sz > 0x100000000ULL ||
        (pa.LowPart & 0xFFFu) != 0u) {
        MmFreeContiguousMemorySpecifyCache(va, alloc_sz, MmCached);
        return NULL;
    }
    *out_pa = pa;
    return va;
}

static NTSTATUS SbAllocRingSlot(ULONG slot_idx, DADA_SENSOR_RING_SLOT *slot, ULONG frame_bytes) {
    RtlZeroMemory(slot, sizeof(*slot));
    if (frame_bytes == 0u || frame_bytes > 0x08000000u) {
        return STATUS_INVALID_PARAMETER;
    }
    /* Split buf0 (RDI0 even + OFE input) and buf1 (RDI1 odd stitch-only) into two
     * independent MmCached contiguous allocations so CPU RDI0+RDI1 stitching runs at
     * cached RAM bandwidth (~1-2ms instead of 30-45ms on MmNonCached).
     * Reuse high-water cached slots across camera switches to prevent <4 GiB fragmentation. */
    const ULONG buf0_alloc = (frame_bytes + 0x1FFFu) & ~0xFFFu;
    const ULONG buf1_off   = 0x100u;
    const ULONG buf1_alloc = (frame_bytes + buf1_off + 0x1FFFu) & ~0xFFFu;

    if (slot_idx < DADA_SENSOR_RING_MAX_SLOTS && gSlotCacheLock) {
        DADA_SENSOR_RING_SLOT cached = {0};
        DADA_SENSOR_RING_SLOT undersized = {0};
        WdfWaitLockAcquire(gSlotCacheLock, NULL);
        if (gSlotCache[slot_idx].Va != NULL && gSlotCache[slot_idx].Buf1Va != NULL) {
            if (gSlotCache[slot_idx].AllocBytes >= buf0_alloc &&
                gSlotCache[slot_idx].Buf1AllocBytes >= buf1_alloc) {
                cached = gSlotCache[slot_idx];
                RtlZeroMemory(&gSlotCache[slot_idx], sizeof(gSlotCache[slot_idx]));
            } else {
                undersized = gSlotCache[slot_idx];
                RtlZeroMemory(&gSlotCache[slot_idx], sizeof(gSlotCache[slot_idx]));
            }
        }
        WdfWaitLockRelease(gSlotCacheLock);
        if (undersized.Va || undersized.Buf1Va) {
            SbAllocRingSlotFree(&undersized);
        }
        if (cached.Va) {
            cached.Buf1Offset = buf1_off;
            RtlZeroMemory(cached.Va, frame_bytes);
            RtlZeroMemory(cached.Buf1Va + buf1_off, frame_bytes);
            SbCacheCleanInvalidate(cached.Va, frame_bytes);
            SbCacheCleanInvalidate(cached.Buf1Va + buf1_off, frame_bytes);
            *slot = cached;
            return STATUS_SUCCESS;
        }
    }

    PHYSICAL_ADDRESS pa0 = {0}, pa1 = {0};
    PUCHAR va0 = SbAllocBelow4G(buf0_alloc, FALSE, &pa0);
    if (!va0) {
        DadaSensorBusFreeDmaCache();
        va0 = SbAllocBelow4G(buf0_alloc, FALSE, &pa0);
        if (!va0) return STATUS_INSUFFICIENT_RESOURCES;
    }
    PUCHAR va1 = SbAllocBelow4G(buf1_alloc, TRUE, &pa1);
    if (!va1) {
        DadaSensorBusFreeDmaCache();
        va1 = SbAllocBelow4G(buf1_alloc, TRUE, &pa1);
        if (!va1) {
            MmFreeContiguousMemorySpecifyCache(va0, buf0_alloc, MmCached);
            return STATUS_INSUFFICIENT_RESOURCES;
        }
    }
    RtlZeroMemory(va0, buf0_alloc);
    RtlZeroMemory(va1, buf1_alloc);
    SbCacheCleanInvalidate(va0, buf0_alloc);
    SbCacheCleanInvalidate(va1, buf1_alloc);
    slot->Va             = va0;
    slot->Pa             = pa0;
    slot->AllocBytes     = buf0_alloc;
    slot->Buf1Offset     = buf1_off;
    slot->Buf1Va         = va1;
    slot->Buf1Pa         = pa1;
    slot->Buf1AllocBytes = buf1_alloc;
    return STATUS_SUCCESS;
}

static NTSTATUS SbAllocRingSlots(DADA_SENSOR_STREAM *s) {
    (VOID)SbEnsureLocks();
    for (ULONG i = 0; i < s->SlotCount; i++) {
        NTSTATUS st = SbAllocRingSlot(i, &s->Slots[i], s->Parsed.mode.frame_bytes);
        if (!NT_SUCCESS(st)) {
            if (st == STATUS_INSUFFICIENT_RESOURCES && i >= 1u) {
                /* Graceful step-down (3 -> 2 -> 1) when <4 GiB contiguous RAM is tight */
                s->SlotCount = i;
                return STATUS_SUCCESS;
            }
            return st;
        }
    }
    return STATUS_SUCCESS;
}

static BOOLEAN SbStitchPairedSlot(const DADA_SENSOR_RING_SLOT *slot, ULONG frame_bytes,
                                  PULONG out_even, PULONG out_odd) {
    const PUCHAR buf1_va = (slot->Buf1Va ? slot->Buf1Va : slot->Va) + slot->Buf1Offset;
    const ULONG expected_even = (frame_bytes + 0x1FFu) >> 9;
    const ULONG expected_odd  = frame_bytes >> 9;

    /* Fast 64-checkpoint probe: invalidate ONLY the 64 sampled 256B even+odd probe sectors
     * (32 KiB instead of 26 MiB) before verifying both RDI0 and RDI1 DMA populated fresh data. */
    ULONG sample_even_nz = 0u, sample_odd_nz = 0u, sample_cnt = 0u;
    const ULONG step_sectors = (expected_odd > 64u) ? (expected_odd / 64u) : 1u;
    const ULONG step_bytes = step_sectors << 9;
    for (ULONG off = 0u; off + 0x100u < frame_bytes && sample_cnt < 64u; off += step_bytes) {
        sample_cnt++;
        const ULONG odd_len = (frame_bytes - (off + 0x100u) < 0x100u) ? (frame_bytes - (off + 0x100u)) : 0x100u;
        SbCacheCleanInvalidate(slot->Va + off, 0x100u);
        SbCacheCleanInvalidate(buf1_va + off + 0x100u, odd_len);
        const ULONG *p0 = (const ULONG *)(slot->Va + off);
        const ULONG *p1 = (const ULONG *)(buf1_va + off + 0x100u);
        if ((p0[0] | p0[16] | p0[32] | p0[48]) != 0u) sample_even_nz++;
        if ((p1[0] | p1[16] | p1[32] | p1[48]) != 0u) sample_odd_nz++;
    }

    const BOOLEAN have_both = (sample_even_nz > 0u && sample_odd_nz > 0u);
    if (have_both) {
        /* Pass 1: Invalidate ONLY odd 256B sectors of buf1_va (6.5 MiB) with ONE dsb sy. */
#if defined(__aarch64__) || defined(_M_ARM64)
        for (ULONG off = 0x100u; off < frame_bytes; off += 0x200u) {
            const ULONG chunk = (frame_bytes - off < 0x100u) ? (frame_bytes - off) : 0x100u;
            const ULONG_PTR s0 = (ULONG_PTR)(buf1_va + off) & ~(ULONG_PTR)63u;
            const ULONG_PTR s1 = (ULONG_PTR)(buf1_va + off) + chunk;
            for (ULONG_PTR p = s0; p < s1; p += 64u) {
                __asm__ __volatile__("dc civac, %0" : : "r"(p) : "memory");
            }
        }
        __asm__ __volatile__("dsb sy" : : : "memory");
#endif
        /* Pass 2: Copy odd 256B sectors buf1_va -> slot->Va and clean+invalidate each dst odd
         * sector while hot in L1 cache, finishing with ONE dsb sy (3x fewer dc civac total). */
        for (ULONG off = 0x100u; off < frame_bytes; off += 0x200u) {
            const ULONG chunk = (frame_bytes - off < 0x100u) ? (frame_bytes - off) : 0x100u;
            PUCHAR dst_odd = slot->Va + off;
            RtlCopyMemory(dst_odd, buf1_va + off, chunk);
#if defined(__aarch64__) || defined(_M_ARM64)
            const ULONG_PTR d0 = (ULONG_PTR)dst_odd & ~(ULONG_PTR)63u;
            const ULONG_PTR d1 = (ULONG_PTR)dst_odd + chunk;
            for (ULONG_PTR p = d0; p < d1; p += 64u) {
                __asm__ __volatile__("dc civac, %0" : : "r"(p) : "memory");
            }
#endif
        }
#if defined(__aarch64__) || defined(_M_ARM64)
        __asm__ __volatile__("dsb sy" : : : "memory");
#else
        KeMemoryBarrier();
#endif
    }

    const ULONG even_est = (sample_cnt > 0u && sample_even_nz == sample_cnt) ? expected_even : sample_even_nz;
    const ULONG odd_est  = (sample_cnt > 0u && sample_odd_nz == sample_cnt)  ? expected_odd  : sample_odd_nz;
    if (out_even) *out_even = even_est;
    if (out_odd)  *out_odd  = odd_est;
    return (have_both && sample_even_nz == sample_cnt && sample_odd_nz == sample_cnt);
}

/* ---- Public API: Multi-Lens Probe (CCI0/CCI1/QUPv3_2 SE0/SE1) ---- */
NTSTATUS DadaSensorBusProbeLens(_In_ ULONG lens_id, _Out_ DADA_ISP_SENSOR_REPLY *reply) {
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size        = sizeof(*reply);
    reply->Abi         = DADA_ISP_ABI_VERSION;
    reply->SensorIndex = lens_id;

    const DADA_LENS_DESC *lens = DadaSensorGetLensDesc(lens_id);
    if (!lens) {
        reply->NtStatus = STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }

    reply->SlaveAddress7Bit = lens->slave_addr_7bit;
    reply->IdRegister       = lens->chip_id_reg;
    reply->ExpectedChipId   = lens->expected_chip_id;

    SB_BUS_POWER bp = {0};
    NTSTATUS status = SbPowerContextAcquire(&bp, FALSE);
    if (!NT_SUCCESS(status)) {
        reply->NtStatus = status;
        return status;
    }

    PUCHAR tlmm   = SbMapMmio(DADA_TLMM_PHYS, DADA_TLMM_SIZE, FALSE);
    PUCHAR mclkcc = SbMapMmio(DADA_CAM_MCLKCC_PHYS, DADA_CAM_MCLKCC_SIZE, FALSE);
    PUCHAR ctrl   = SbMapMmio(lens->ctrl_mmio_phys, lens->ctrl_mmio_size, FALSE);
    if (!tlmm || !mclkcc || !ctrl) {
        SbUnmapMmio(&ctrl, lens->ctrl_mmio_size);
        SbUnmapMmio(&mclkcc, DADA_CAM_MCLKCC_SIZE);
        SbUnmapMmio(&tlmm, DADA_TLMM_SIZE);
        SbPowerContextRelease(&bp);
        reply->NtStatus = STATUS_INSUFFICIENT_RESOURCES;
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    SB_RPMH_VOTE votes[16];
    ULONG vote_cnt = 0u;
    SB_REG_SAVE saves[32];
    ULONG save_cnt = 0u;
    SB_QUP_SE_STATE qup = {0};
    BOOLEAN bus_locked = FALSE;

    reply->Step = 1u;
    InterlockedIncrement(&gLensActiveRef[lens_id]);
    status = SbPowerUpLensSensor(lens, &bp, tlmm, mclkcc,
                                   votes, &vote_cnt, RTL_NUMBER_OF(votes),
                                   saves, &save_cnt, RTL_NUMBER_OF(saves), FALSE);
    if (!NT_SUCCESS(status)) goto cleanup;

    reply->Step = 2u;
    status = SbBusLockAcquire(lens->bus_type);
    if (!NT_SUCCESS(status)) goto cleanup;
    bus_locked = TRUE;

    status = SbInitControlBusLocked(lens, &bp, tlmm, ctrl, &qup, &reply->CciVersion);
    if (!NT_SUCCESS(status)) goto cleanup;

    reply->Step = 3u;
    UCHAR candidates[3] = { lens->slave_addr_7bit, lens->alt_slave_addr_7bit, 0x7Au };
    ULONG cand_cnt = (lens->bus_type == DADA_BUS_QUP2_SE0 && lens->slave_addr_7bit == 0x3Du) ? 3u
                   : (lens->alt_slave_addr_7bit ? 2u : 1u);

    const ULONG max_attempts = (lens->bus_type == DADA_BUS_QUP2_SE0 || lens->bus_type == DADA_BUS_QUP2_SE1) ? 2u : 1u;
    NTSTATUS probe_st = STATUS_NO_SUCH_DEVICE;
    for (ULONG att = 0; att < max_attempts; att++) {
        if (att > 0u) {
            SbQupSeRelease(&qup, lens);
            SbSleepMs(5u);
            status = SbInitControlBusLocked(lens, &bp, tlmm, ctrl, &qup, &reply->CciVersion);
            if (!NT_SUCCESS(status)) goto cleanup;
        }
        probe_st = STATUS_NO_SUCH_DEVICE;
        for (ULONG c = 0; c < cand_cnt; c++) {
            if (candidates[c] == 0u) continue;
            UCHAR id_bytes[2] = { 0, 0 };
            ULONG irq = 0u;
            probe_st = SbRawRead16Locked(lens, &qup, ctrl, candidates[c], lens->chip_id_reg, id_bytes, 2u, &irq);
            reply->CciIrq = irq;
            if (NT_SUCCESS(probe_st)) {
                ULONG obs = ((ULONG)id_bytes[0] << 8) | (ULONG)id_bytes[1];
                reply->SlaveAddress7Bit = candidates[c];
                reply->ObservedChipId   = obs;
                if (obs == lens->expected_chip_id || (lens->alt_chip_id && obs == lens->alt_chip_id)) {
                    reply->ChipIdMatched = 1u;
                }
                break;
            }
            if (probe_st == STATUS_IO_TIMEOUT && (att + 1u) < max_attempts) {
                break;
            }
        }
        if (NT_SUCCESS(probe_st)) break;
    }
    status = probe_st;

    /* Diagnostic EEPROM ACK check if primary sensor probe NACKed (skip on bus timeout so SE diag stays intact) */
    if (!NT_SUCCESS(status) && status != STATUS_IO_TIMEOUT && lens->eeprom_slave_7bit) {
        UCHAR ee_buf[2] = { 0, 0 };
        ULONG irq = 0u;
        if (NT_SUCCESS(SbRawRead16Locked(lens, &qup, ctrl, lens->eeprom_slave_7bit, 0x0000u, ee_buf, 2u, &irq))) {
            reply->ObservedChipId = 0xE000u | ((ULONG)ee_buf[0] << 8) | (ULONG)ee_buf[1];
        }
    }

cleanup:
    if (lens->bus_type == DADA_BUS_QUP2_SE0 || lens->bus_type == DADA_BUS_QUP2_SE1) {
        if (!NT_SUCCESS(status) && qup.Diag.Valid) {
            if (reply->CciVersion == 0u && qup.Diag.FwRev != 0u) {
                reply->CciVersion = qup.Diag.FwRev;
            }
            if (reply->CciIrq == 0u) {
                reply->CciIrq = (qup.Diag.LastIrq != 0u) ? qup.Diag.LastIrq : SbPackGpiIrqWord(&qup.Diag);
            }
            if (reply->ObservedChipId == 0u) {
                reply->ObservedChipId = SbPackQupDiagWord(&qup.Diag, qup.GpiMode || qup.Diag.Gpii != 0u);
            }
        }
        SbQupSeRelease(&qup, lens);
    }
    if (bus_locked) SbBusLockRelease(lens->bus_type);

    if (lens->lens_id == DADA_LENS_TELE3X) {
        SbPowerDownTeleSensor(lens, &bp, tlmm, mclkcc, FALSE);
    }
    SbRestoreAllRegs(bp.Gcc, saves, save_cnt);
    SbRpmhRestoreAll(bp.Rsc, votes, vote_cnt);
    InterlockedDecrement(&gLensActiveRef[lens_id]);
    SbUnmapMmio(&ctrl, lens->ctrl_mmio_size);
    SbUnmapMmio(&mclkcc, DADA_CAM_MCLKCC_SIZE);
    SbUnmapMmio(&tlmm, DADA_TLMM_SIZE);
    SbPowerContextRelease(&bp);

    reply->NtStatus = status;
    return status;
}

/* ---- Public API: Multi-Lens EEPROM Reader ---- */
NTSTATUS DadaSensorBusReadEeprom(_In_ ULONG lens_id, _In_ USHORT offset,
                                 _Out_writes_bytes_(len) PUCHAR buf, _In_ ULONG len,
                                 _Out_opt_ UCHAR *used_addr7) {
    if (used_addr7) *used_addr7 = 0u;
    if (!buf || len == 0u || len > 32768u) return STATUS_INVALID_PARAMETER;
    const DADA_LENS_DESC *lens = DadaSensorGetLensDesc(lens_id);
    if (!lens || !lens->eeprom_slave_7bit) return STATUS_NOT_SUPPORTED;
    if ((ULONG)offset + len > lens->eeprom_size_bytes) return STATUS_BUFFER_OVERFLOW;

    SB_BUS_POWER bp = {0};
    NTSTATUS status = SbPowerContextAcquire(&bp, FALSE);
    if (!NT_SUCCESS(status)) return status;

    PUCHAR tlmm   = SbMapMmio(DADA_TLMM_PHYS, DADA_TLMM_SIZE, FALSE);
    PUCHAR mclkcc = SbMapMmio(DADA_CAM_MCLKCC_PHYS, DADA_CAM_MCLKCC_SIZE, FALSE);
    PUCHAR ctrl   = SbMapMmio(lens->ctrl_mmio_phys, lens->ctrl_mmio_size, FALSE);
    if (!tlmm || !mclkcc || !ctrl) {
        SbUnmapMmio(&ctrl, lens->ctrl_mmio_size);
        SbUnmapMmio(&mclkcc, DADA_CAM_MCLKCC_SIZE);
        SbUnmapMmio(&tlmm, DADA_TLMM_SIZE);
        SbPowerContextRelease(&bp);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    SB_RPMH_VOTE votes[16];
    ULONG vote_cnt = 0u;
    SB_REG_SAVE saves[32];
    ULONG save_cnt = 0u;
    SB_QUP_SE_STATE qup = {0};
    BOOLEAN bus_locked = FALSE;

    InterlockedIncrement(&gLensActiveRef[lens_id]);
    status = SbPowerUpLensSensor(lens, &bp, tlmm, mclkcc,
                                   votes, &vote_cnt, RTL_NUMBER_OF(votes),
                                   saves, &save_cnt, RTL_NUMBER_OF(saves), FALSE);
    if (!NT_SUCCESS(status)) goto cleanup;

    status = SbBusLockAcquire(lens->bus_type);
    if (!NT_SUCCESS(status)) goto cleanup;
    bus_locked = TRUE;

    status = SbInitControlBusLocked(lens, &bp, tlmm, ctrl, &qup, NULL);
    if (!NT_SUCCESS(status)) goto cleanup;

    const ULONG chunk_max = 32u;
    UCHAR addr_cands[3] = { lens->eeprom_slave_7bit, 0x52u, 0x54u };
    UCHAR active_ee = lens->eeprom_slave_7bit;

    ULONG first_chunk = (len < chunk_max) ? len : chunk_max;
    status = STATUS_NO_SUCH_DEVICE;
    for (ULONG a = 0; a < RTL_NUMBER_OF(addr_cands); a++) {
        status = SbRawRead16Locked(lens, &qup, ctrl, addr_cands[a], offset, buf, first_chunk, NULL);
        if (NT_SUCCESS(status)) {
            active_ee = addr_cands[a];
            if (used_addr7) *used_addr7 = active_ee;
            break;
        }
        if (lens->bus_type == DADA_BUS_QUP2_SE0 || lens->bus_type == DADA_BUS_QUP2_SE1) break;
    }
    if (NT_SUCCESS(status)) {
        for (ULONG done = first_chunk; done < len;) {
            ULONG chunk = len - done;
            if (chunk > chunk_max) chunk = chunk_max;
            status = SbRawRead16Locked(lens, &qup, ctrl, active_ee, (USHORT)(offset + done), buf + done, chunk, NULL);
            if (!NT_SUCCESS(status)) break;
            done += chunk;
        }
    }

cleanup:
    if (lens->bus_type == DADA_BUS_QUP2_SE0 || lens->bus_type == DADA_BUS_QUP2_SE1) {
        SbQupSeRelease(&qup, lens);
    }
    if (bus_locked) SbBusLockRelease(lens->bus_type);
    if (lens->lens_id == DADA_LENS_TELE3X) {
        SbPowerDownTeleSensor(lens, &bp, tlmm, mclkcc, FALSE);
    }
    SbRestoreAllRegs(bp.Gcc, saves, save_cnt);
    SbRpmhRestoreAll(bp.Rsc, votes, vote_cnt);
    InterlockedDecrement(&gLensActiveRef[lens_id]);
    SbUnmapMmio(&ctrl, lens->ctrl_mmio_size);
    SbUnmapMmio(&mclkcc, DADA_CAM_MCLKCC_SIZE);
    SbUnmapMmio(&tlmm, DADA_TLMM_SIZE);
    SbPowerContextRelease(&bp);
    return status;
}

typedef struct {
    BOOLEAN TnpChecked;
    USHORT  TnpWord;
    USHORT  TnpIndirectWord;
    USHORT  Pll0306Word;
    ULONG   RegsWritten;
    ULONG   MclkTlmm;
} SB_START_TNP_DIAG;

static NTSTATUS SbReadS5kjn5TnpDiag(const DADA_LENS_DESC *lens, SB_QUP_SE_STATE *qup, PUCHAR ctrl,
                                    UCHAR slave7, USHORT *out_direct, USHORT *out_indirect,
                                    USHORT *out_pll0306, USHORT *out_2002_1e84, USHORT *out_2000_22e4) {
    UCHAR b_dir[2] = { 0u, 0u }, b_ind[2] = { 0u, 0u }, b_pll[2] = { 0u, 0u };
    UCHAR b_2002[2] = { 0u, 0u }, b_2000[2] = { 0u, 0u };
    NTSTATUS st = SbRawWrite16Locked(lens, qup, ctrl, slave7, 0xFCFCu, 0x2006u, 2u);
    if (NT_SUCCESS(st)) {
        st = SbRawRead16Locked(lens, qup, ctrl, slave7, 0x0000u, b_dir, 2u, NULL);
    }
    if (NT_SUCCESS(st)) {
        st = SbRawWrite16Locked(lens, qup, ctrl, slave7, 0xFCFCu, 0x2002u, 2u);
        if (NT_SUCCESS(st)) {
            (VOID)SbRawRead16Locked(lens, qup, ctrl, slave7, 0x1E84u, b_2002, 2u, NULL);
        }
    }
    if (NT_SUCCESS(st)) {
        st = SbRawWrite16Locked(lens, qup, ctrl, slave7, 0xFCFCu, 0x2000u, 2u);
        if (NT_SUCCESS(st)) {
            (VOID)SbRawRead16Locked(lens, qup, ctrl, slave7, 0x22E4u, b_2000, 2u, NULL);
        }
    }
    if (NT_SUCCESS(st)) {
        st = SbRawWrite16Locked(lens, qup, ctrl, slave7, 0xFCFCu, 0x4000u, 2u);
    }
    if (NT_SUCCESS(st)) {
        (VOID)SbRawRead16Locked(lens, qup, ctrl, slave7, 0x0306u, b_pll, 2u, NULL);
        if (NT_SUCCESS(SbRawWrite16Locked(lens, qup, ctrl, slave7, 0x602Cu, 0x2006u, 2u)) &&
            NT_SUCCESS(SbRawWrite16Locked(lens, qup, ctrl, slave7, 0x602Eu, 0x0000u, 2u))) {
            (VOID)SbRawRead16Locked(lens, qup, ctrl, slave7, 0x6F12u, b_ind, 2u, NULL);
        }
    } else {
        (VOID)SbRawWrite16Locked(lens, qup, ctrl, slave7, 0xFCFCu, 0x4000u, 2u);
    }
    if (out_direct)    *out_direct    = (USHORT)(((USHORT)b_dir[0] << 8) | (USHORT)b_dir[1]);
    if (out_indirect)  *out_indirect  = (USHORT)(((USHORT)b_ind[0] << 8) | (USHORT)b_ind[1]);
    if (out_pll0306)   *out_pll0306   = (USHORT)(((USHORT)b_pll[0] << 8) | (USHORT)b_pll[1]);
    if (out_2002_1e84) *out_2002_1e84 = (USHORT)(((USHORT)b_2002[0] << 8) | (USHORT)b_2002[1]);
    if (out_2000_22e4) *out_2000_22e4 = (USHORT)(((USHORT)b_2000[0] << 8) | (USHORT)b_2000[1]);
    return st;
}

/* ---- Streaming Ring-Buffer Engine ---- */
static NTSTATUS SbSensorStreamStartInternal(_Out_ DADA_SENSOR_STREAM **out_stream,
                                            _In_ ULONG lens_id,
                                            _In_ ULONG req_w,
                                            _In_ ULONG req_h,
                                            _In_ ULONG req_fps,
                                            _In_opt_ const DADA_SENSOR_STREAM_CFG *cfg,
                                            _In_ BOOLEAN acquire_icp_bus,
                                            _Out_opt_ SB_QUP_DIAG *out_qup_diag,
                                            _Out_opt_ BOOLEAN *out_gpi_mode,
                                            _Out_opt_ SB_START_TNP_DIAG *out_tnp_diag) {
    if (out_qup_diag) RtlZeroMemory(out_qup_diag, sizeof(*out_qup_diag));
    if (out_gpi_mode) *out_gpi_mode = FALSE;
    if (out_tnp_diag) RtlZeroMemory(out_tnp_diag, sizeof(*out_tnp_diag));
    if (!out_stream) return STATUS_INVALID_PARAMETER;
    *out_stream = NULL;

    const DADA_LENS_DESC *lens = DadaSensorGetLensDesc(lens_id);
    if (!lens) return STATUS_INVALID_PARAMETER;

    DADA_SENSOR_STREAM *s = (DADA_SENSOR_STREAM *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*s), SB_TAG);
    if (!s) return STATUS_INSUFFICIENT_RESOURCES;
    RtlZeroMemory(s, sizeof(*s));
    s->LensId = lens_id;
    s->Lens   = lens;
    KeInitializeEvent(&s->PollEvent, SynchronizationEvent, FALSE);
    s->PollTimer = ExAllocateTimer(SbPollTimerCallback, &s->PollEvent, EX_TIMER_HIGH_RESOLUTION);
    s->RxOnly = (cfg && (cfg->Flags & 1u) != 0u);
    s->SlotCount = (cfg && cfg->SlotCount >= 1u && cfg->SlotCount <= DADA_SENSOR_RING_MAX_SLOTS)
                   ? cfg->SlotCount : 3u;

    NTSTATUS status = SbLoadLensRegBlobOrFallback(lens, req_w, req_h, req_fps, &s->BlobPool, &s->Parsed);
    if (!NT_SUCCESS(status)) goto fail;

    if (s->Parsed.mode.width > 4096u || s->Parsed.mode.height > 4096u ||
        s->Parsed.mode.frame_bytes > (32u * 1024u * 1024u)) {
        /* 50MP/32MP RAW10 (~63-126 MiB per paired slot) must stay 1-slot to fit <4 GiB DMA budget */
        s->SlotCount = 1u;
    }

    const BOOLEAN is_qup2_bus = (lens->bus_type == DADA_BUS_QUP2_SE0 || lens->bus_type == DADA_BUS_QUP2_SE1);
    if (!is_qup2_bus) {
        if (!s->RxOnly && acquire_icp_bus) {
            status = DadaIspIcpBusAcquire();
            if (!NT_SUCCESS(status)) goto fail;
            s->IcpBusHeld = TRUE;
        }
        if (!s->RxOnly) {
            status = SbAllocRingSlots(s);
            if (!NT_SUCCESS(status)) goto fail;
        }
    }

    s->Tlmm   = SbMapMmio(DADA_TLMM_PHYS, DADA_TLMM_SIZE, FALSE);
    s->Mclkcc = SbMapMmio(DADA_CAM_MCLKCC_PHYS, DADA_CAM_MCLKCC_SIZE, FALSE);
    s->Ctrl   = SbMapMmio(lens->ctrl_mmio_phys, lens->ctrl_mmio_size, FALSE);
    if (!is_qup2_bus) {
        s->Phy  = SbMapMmio(lens->csiphy.mmio_phys, lens->csiphy.mmio_size, FALSE);
        s->Csid = SbMapMmio(lens->csid.mmio_phys, lens->csid.mmio_size, FALSE);
        s->Tfe  = SbMapMmio(lens->tfe.mmio_phys, lens->tfe.mmio_size, FALSE);
        if (!s->Phy || !s->Csid || !s->Tfe) {
            status = STATUS_INSUFFICIENT_RESOURCES;
            goto fail;
        }
    }
    if (!s->Tlmm || !s->Mclkcc || !s->Ctrl) {
        status = STATUS_INSUFFICIENT_RESOURCES;
        goto fail;
    }

    status = SbPowerContextAcquire(&s->Power, !is_qup2_bus);
    if (!NT_SUCCESS(status)) goto fail;

    /* For QUP2 lenses (S5KJN1 Ultra), match DadaSensorBusProbeLens() exact state during probe/init/mode;
     * for CCI lenses (including S5KJN5 Tele3x), keep CSIPHY rails & TFE/CSID clocks enabled upfront (M2.4). */
    InterlockedIncrement(&gLensActiveRef[lens_id]);
    s->LensActiveRefHeld = TRUE;
    status = SbPowerUpLensSensor(lens, &s->Power, s->Tlmm, s->Mclkcc,
                                   s->LensVotes, &s->LensVoteCount, RTL_NUMBER_OF(s->LensVotes),
                                   s->LensSaves, &s->LensSaveCount, RTL_NUMBER_OF(s->LensSaves), !is_qup2_bus);
    if (!NT_SUCCESS(status)) goto fail;

    if (!is_qup2_bus) {
        status = SbEnableRxAndTfeClocks(lens, s->Power.Camcc, s->LensSaves, &s->LensSaveCount, RTL_NUMBER_OF(s->LensSaves));
        if (!NT_SUCCESS(status)) goto fail;
    }

    status = SbBusLockAcquire(lens->bus_type);
    if (!NT_SUCCESS(status)) goto fail;

    status = SbInitControlBusLocked(lens, &s->Power, s->Tlmm, s->Ctrl, &s->Qup, NULL);
    if (!NT_SUCCESS(status)) {
        SbBusLockRelease(lens->bus_type);
        goto fail;
    }

    /* Probe & identify sensor slave address (retry once with full SE cycle on cold QUPv3_2 timeout) */
    UCHAR cands[3] = { lens->slave_addr_7bit, lens->alt_slave_addr_7bit, 0x7Au };
    ULONG cand_cnt = (lens->bus_type == DADA_BUS_QUP2_SE0 && lens->slave_addr_7bit == 0x3Du) ? 3u
                   : (lens->alt_slave_addr_7bit ? 2u : 1u);
    NTSTATUS id_st = STATUS_NO_SUCH_DEVICE;
    const ULONG max_attempts = (lens->bus_type == DADA_BUS_QUP2_SE0 || lens->bus_type == DADA_BUS_QUP2_SE1) ? 2u : 1u;
    for (ULONG att = 0; att < max_attempts && !s->ActiveSlave7; att++) {
        if (att > 0u) {
            SbQupSeRelease(&s->Qup, lens);
            SbSleepMs(5u);
            status = SbInitControlBusLocked(lens, &s->Power, s->Tlmm, s->Ctrl, &s->Qup, NULL);
            if (!NT_SUCCESS(status)) {
                SbBusLockRelease(lens->bus_type);
                goto fail;
            }
        }
        for (ULONG c = 0; c < cand_cnt; c++) {
            if (!cands[c]) continue;
            UCHAR id_bytes[2] = { 0, 0 };
            id_st = SbRawRead16Locked(lens, &s->Qup, s->Ctrl, cands[c], lens->chip_id_reg, id_bytes, 2u, NULL);
            if (NT_SUCCESS(id_st)) {
                ULONG obs = ((ULONG)id_bytes[0] << 8) | (ULONG)id_bytes[1];
                if (obs == lens->expected_chip_id || (lens->alt_chip_id && obs == lens->alt_chip_id)) {
                    s->ActiveSlave7 = cands[c];
                    break;
                }
                id_st = STATUS_REVISION_MISMATCH;
            }
        }
        if (s->ActiveSlave7 || NT_SUCCESS(id_st)) break;
    }
    if (!s->ActiveSlave7) {
        SbBusLockRelease(lens->bus_type);
        status = id_st;
        goto fail;
    }

    /* Program sensor init + S5KJN5 readback verification + mode registers */
    ULONG regs_written = 0u;
    USHORT tnp_indirect_word = 0u;
    USHORT pll0306_word = 0u;
    /* Use single 16-bit CCI writes for S5KJN5 Tele3x, and NEVER use CCI bursts on QUPv3 GENI I2C buses (S5KJN1 Ultra / OV32B40 Front) */
    BOOLEAN use_burst = (lens->bus_type == DADA_BUS_CCI0_M1 || lens->bus_type == DADA_BUS_CCI1_M0) &&
                        (lens_id != DADA_LENS_TELE3X);
    UCHAR target_dt = (cfg && ((cfg->Flags >> 8) & 0x3Fu)) ? (UCHAR)((cfg->Flags >> 8) & 0x3Fu) : s->Parsed.mode.mipi_dt;
    if (target_dt == 0u) target_dt = lens->default_mipi_dt ? lens->default_mipi_dt : 0x2Bu;
    UCHAR target_vc = (cfg && ((cfg->Flags >> 16) & 0x1Fu)) ? (UCHAR)((cfg->Flags >> 16) & 0x1Fu) : s->Parsed.mode.mipi_vc;

    status = SbApplyRegSectionLocked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7, &s->Parsed, DADA_REG_SEC_INIT, &regs_written, use_burst);
    if (NT_SUCCESS(status) && lens_id == DADA_LENS_TELE3X &&
        s->Parsed.magic != 0u && s->Parsed.init_count > 0u) {
        USHORT tnp_direct = 0u, tnp_ind = 0u, pll_w = 0u, bank2002_w = 0u, bank2000_w = 0u;
        NTSTATUS vst = SbReadS5kjn5TnpDiag(lens, &s->Qup, s->Ctrl, s->ActiveSlave7,
                                           &tnp_direct, &tnp_ind, &pll_w, &bank2002_w, &bank2000_w);
        if (!NT_SUCCESS(vst)) {
            status = vst;
        } else {
            s->TnpVerifyWord    = (tnp_direct == 0x535Au) ? tnp_direct : ((tnp_ind == 0x535Au) ? tnp_ind : tnp_direct);
            s->TnpIndInit       = tnp_ind;
            s->Bank2002Word     = bank2002_w;
            s->TnpVerifyChecked = TRUE;
            tnp_indirect_word   = tnp_ind;
            pll0306_word        = pll_w;

            /* Verify core direct-page writes (0x4000:0x0306=0x00C0, 0x2002:0x1E84=0x282B, 0x2000:0x22E4=0x0300).
             * If any fail, perform one clean stock power-down/power-up retry before failing cleanly. */
            if (pll_w != 0x00C0u || bank2002_w != 0x282Bu || bank2000_w != 0x0300u) {
                DbgPrint("dada_isp: S5KJN5 direct INIT verify failed: pll=0x%04x 2002:1e84=0x%04x 2000:22e4=0x%04x tnp_dir=0x%04x tnp_ind=0x%04x; retrying after full power-cycle\n",
                         (ULONG)pll_w, (ULONG)bank2002_w, (ULONG)bank2000_w, (ULONG)tnp_direct, (ULONG)tnp_ind);
                SbPowerDownTeleSensor(lens, &s->Power, s->Tlmm, s->Mclkcc, TRUE);
                status = SbRePowerTeleDirect(lens, &s->Power, s->Tlmm, s->Mclkcc);
                if (NT_SUCCESS(status)) {
                    status = SbInitControlBusLocked(lens, &s->Power, s->Tlmm, s->Ctrl, &s->Qup, NULL);
                }
                if (NT_SUCCESS(status)) {
                    ULONG retry_written = 0u;
                    status = SbApplyRegSectionLocked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7,
                                                     &s->Parsed, DADA_REG_SEC_INIT, &retry_written, use_burst);
                    if (NT_SUCCESS(status)) {
                        regs_written = retry_written;
                        vst = SbReadS5kjn5TnpDiag(lens, &s->Qup, s->Ctrl, s->ActiveSlave7,
                                                  &tnp_direct, &tnp_ind, &pll_w, &bank2002_w, &bank2000_w);
                        if (!NT_SUCCESS(vst)) {
                            status = vst;
                        } else {
                            s->TnpVerifyWord  = (tnp_direct == 0x535Au) ? tnp_direct : ((tnp_ind == 0x535Au) ? tnp_ind : tnp_direct);
                            s->TnpIndInit     = tnp_ind;
                            s->Bank2002Word   = bank2002_w;
                            tnp_indirect_word = tnp_ind;
                            pll0306_word      = pll_w;
                            if (pll_w != 0x00C0u || bank2002_w != 0x282Bu || bank2000_w != 0x0300u) {
                                DbgPrint("dada_isp: S5KJN5 direct INIT retry STILL failed: pll=0x%04x 2002:1e84=0x%04x 2000:22e4=0x%04x\n",
                                         (ULONG)pll_w, (ULONG)bank2002_w, (ULONG)bank2000_w);
                                tnp_indirect_word = bank2002_w;
                                status = STATUS_DATA_ERROR;
                            }
                        }
                    }
                }
            }

            /* If core direct-page writes are verified but 0x2006:0x0000 != 0x535A, first retry ONLY the 0x2006 TNP page
             * using direct 0xFCFC=0x2006 + 4-word CCI bursts; if STILL != 0x535A, do one clean full stock power-cycle
             * and re-run FULL INIT with 4-word CCI bursts enabled (matching Android op=1 WRITE_BURST). */
            if (NT_SUCCESS(status) && tnp_direct != 0x535Au && tnp_ind != 0x535Au) {
                ULONG tnp_burst_words = 0u;
                DbgPrint("dada_isp: S5KJN5 TNP 0x2006:0x0000 readback=0x%04x (ind=0x%04x pll=0x%04x 2002:1e84=0x%04x 2000:22e4=0x%04x); retrying 0x2006 direct burst write\n",
                         (ULONG)tnp_direct, (ULONG)tnp_ind, (ULONG)pll_w, (ULONG)bank2002_w, (ULONG)bank2000_w);
                NTSTATUS bst = SbApplyS5kTnpPageBurstLocked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7,
                                                            &s->Parsed, &tnp_burst_words);
                if (!NT_SUCCESS(bst)) {
                    status = bst;
                } else {
                    vst = SbReadS5kjn5TnpDiag(lens, &s->Qup, s->Ctrl, s->ActiveSlave7,
                                              &tnp_direct, &tnp_ind, &pll_w, &bank2002_w, &bank2000_w);
                    if (!NT_SUCCESS(vst)) {
                        status = vst;
                    } else {
                        s->TnpVerifyWord  = (tnp_direct == 0x535Au) ? tnp_direct : ((tnp_ind == 0x535Au) ? tnp_ind : tnp_direct);
                        s->TnpIndInit     = tnp_ind;
                        s->Bank2002Word   = bank2002_w;
                        tnp_indirect_word = tnp_ind;
                        pll0306_word      = pll_w;
                        DbgPrint("dada_isp: S5KJN5 post-burst TNP readback: tnp_dir=0x%04x tnp_ind=0x%04x pll=0x%04x 2002:1e84=0x%04x 2000:22e4=0x%04x burst_words=%u\n",
                                 (ULONG)tnp_direct, (ULONG)tnp_ind, (ULONG)pll_w, (ULONG)bank2002_w, (ULONG)bank2000_w, tnp_burst_words);
                    }
                }
                if (NT_SUCCESS(status) && tnp_direct != 0x535Au && tnp_ind != 0x535Au) {
                    DbgPrint("dada_isp: S5KJN5 TNP STILL unverified after 0x2006 burst (dir=0x%04x ind=0x%04x); retrying full power-cycle + burst INIT\n",
                             (ULONG)tnp_direct, (ULONG)tnp_ind);
                    SbPowerDownTeleSensor(lens, &s->Power, s->Tlmm, s->Mclkcc, TRUE);
                    status = SbRePowerTeleDirect(lens, &s->Power, s->Tlmm, s->Mclkcc);
                    if (NT_SUCCESS(status)) {
                        status = SbInitControlBusLocked(lens, &s->Power, s->Tlmm, s->Ctrl, &s->Qup, NULL);
                    }
                    if (NT_SUCCESS(status)) {
                        ULONG burst_init_written = 0u;
                        status = SbApplyRegSectionLocked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7,
                                                         &s->Parsed, DADA_REG_SEC_INIT, &burst_init_written, TRUE);
                        if (NT_SUCCESS(status)) {
                            regs_written = burst_init_written;
                            vst = SbReadS5kjn5TnpDiag(lens, &s->Qup, s->Ctrl, s->ActiveSlave7,
                                                      &tnp_direct, &tnp_ind, &pll_w, &bank2002_w, &bank2000_w);
                            if (!NT_SUCCESS(vst)) {
                                status = vst;
                            } else {
                                s->TnpVerifyWord  = (tnp_direct == 0x535Au) ? tnp_direct : ((tnp_ind == 0x535Au) ? tnp_ind : tnp_direct);
                                s->TnpIndInit     = tnp_ind;
                                s->Bank2002Word   = bank2002_w;
                                tnp_indirect_word = tnp_ind;
                                pll0306_word      = pll_w;
                                DbgPrint("dada_isp: S5KJN5 post-cycle burst INIT readback: tnp_dir=0x%04x tnp_ind=0x%04x pll=0x%04x 2002:1e84=0x%04x 2000:22e4=0x%04x regs=%u\n",
                                         (ULONG)tnp_direct, (ULONG)tnp_ind, (ULONG)pll_w, (ULONG)bank2002_w, (ULONG)bank2000_w, regs_written);
                            }
                        }
                    }
                }
            }
        }
    }
    if (NT_SUCCESS(status)) {
        status = SbApplyRegSectionLocked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7, &s->Parsed, DADA_REG_SEC_MODE, &regs_written, use_burst);
    }
    /* Note: OVX9100 0x4684 is the interleaved PD stream Data Type (stock 0x19 for modes with 0x468f=0x20);
     * NEVER overwrite 0x4684 to target_dt (0x2B), otherwise CSID RDI0/RDI1 cannot filter out PD lines and
     * injects 1 PD line every 4 image lines directly into the main Bayer frame. */
    if (NT_SUCCESS(status) && lens_id == DADA_LENS_FRONT) {
        /* OV32B40 MODE tables emit VC=2/0x10 in 0x4813; align sensor MIPI VC to CSID target_vc */
        status = SbRawWrite16Locked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7, 0x4813u, target_vc, 1u);
    } else if (NT_SUCCESS(status) && lens_id == DADA_LENS_TELE3X && s->Parsed.magic != 0u &&
               cfg && ((cfg->Flags & 0x00200000u) != 0u)) {
        /* Keep stock S5KJN5 0x0E00=0x0003 by default (CSID RDI0/RDI1 hardware-filter strictly on VC=0, DT=0x2B);
         * only override 0x0E00=0x0000 if caller explicitly sets diagnostic flag bit 21. */
        status = SbRawWrite16Locked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7, 0xFCFCu, 0x4000u, 2u);
        if (NT_SUCCESS(status)) {
            status = SbRawWrite16Locked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7, 0x0E00u, 0x0000u, 2u);
        }
    }
    SbBusLockRelease(lens->bus_type);
    if (!NT_SUCCESS(status)) goto fail;

    /* For QUP2 lenses (S5KJN1 Ultra), acquire ICP bus, DMA slots, CSIPHY rails & TFE/CSID clocks only after I2C probe+INIT+MODE */
    if (is_qup2_bus) {
        if (!s->RxOnly && acquire_icp_bus) {
            status = DadaIspIcpBusAcquire();
            if (!NT_SUCCESS(status)) goto fail;
            s->IcpBusHeld = TRUE;
        }
        if (!s->RxOnly) {
            status = SbAllocRingSlots(s);
            if (!NT_SUCCESS(status)) goto fail;
        }
        s->Power.Camcc = SbMapMmio(DADA_CAMCC_PHYS, DADA_CAMCC_SIZE, FALSE);
        s->Phy         = SbMapMmio(lens->csiphy.mmio_phys, lens->csiphy.mmio_size, FALSE);
        s->Csid        = SbMapMmio(lens->csid.mmio_phys, lens->csid.mmio_size, FALSE);
        s->Tfe         = SbMapMmio(lens->tfe.mmio_phys, lens->tfe.mmio_size, FALSE);
        if (!s->Power.Camcc || !s->Phy || !s->Csid || !s->Tfe) {
            status = STATUS_INSUFFICIENT_RESOURCES;
            goto fail;
        }
        for (ULONG i = 0; i < 2u && NT_SUCCESS(status); i++) {
            const DADA_REGULATOR_DESC *pr = &lens->csiphy.rails[i];
            if (pr->name) {
                status = SbRpmhVoteRail(s->Power.Db, s->Power.Rsc, pr->name, pr->mv, FALSE,
                                        pr->restore_on_release != 0u,
                                        s->LensVotes, &s->LensVoteCount, RTL_NUMBER_OF(s->LensVotes));
            }
        }
        if (NT_SUCCESS(status)) {
            status = SbEnableRxAndTfeClocks(lens, s->Power.Camcc, s->LensSaves, &s->LensSaveCount, RTL_NUMBER_OF(s->LensSaves));
        }
        if (!NT_SUCCESS(status)) goto fail;
    }

    /* Verify CSID & MC_TFE versions, reset CSID, configure CSIPHY1..4 & CSID/TFE paired RDI0/RDI1 */
    if (SbRd32(s->Csid, 0u) != lens->csid.expected_version ||
        SbRd32(s->Tfe, 0u)  != lens->tfe.expected_version) {
        status = STATUS_REVISION_MISMATCH;
        goto fail;
    }
    status = SbResetCsid(s->Csid);
    if (!NT_SUCCESS(status)) goto fail;

    status = SbConfigureCsiphy(s->Phy, lens, &s->Parsed.mode,
                               cfg ? cfg->DataRateMbps : 0u,
                               cfg ? cfg->SettleCount : 0u, NULL);
    if (!NT_SUCCESS(status)) goto fail;
    s->PhyOn = TRUE;

    ULONGLONG buf0_pa = s->RxOnly ? 0ULL : (ULONGLONG)s->Slots[0].Pa.QuadPart;
    ULONGLONG buf1_pa = s->RxOnly ? 0ULL
                        : ((s->Slots[0].Buf1Pa.QuadPart != 0)
                               ? (ULONGLONG)(s->Slots[0].Buf1Pa.QuadPart + s->Slots[0].Buf1Offset)
                               : (ULONGLONG)(s->Slots[0].Pa.QuadPart + s->Slots[0].Buf1Offset));

    SbProgramCsidAndTfe(s->Csid, s->Tfe, lens, &s->Parsed.mode, target_vc, target_dt, s->RxOnly, buf0_pa, buf1_pa);
    s->RxOn = TRUE;
    if (!s->RxOnly) {
        s->DmaOn    = TRUE;
        s->PairedOn = TRUE;
    }

    /* Stream ON */
    status = SbBusLockAcquire(lens->bus_type);
    if (!NT_SUCCESS(status)) goto fail;
    status = SbApplyRegSectionLocked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7, &s->Parsed, DADA_REG_SEC_ON, NULL, use_burst);
    if (NT_SUCCESS(status) && lens_id == DADA_LENS_TELE3X && s->Parsed.magic != 0u) {
        /* Allow S5KJN5 first frame SOF (~35ms at 30fps, ~66ms at 15fps) without clobbering 16-bit 0x0100 */
        UCHAR fcnt = 0xFFu;
        for (ULONG w = 0u; w < 50u; w++) {
            if (NT_SUCCESS(SbRawRead16Locked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7, 0x0005u, &fcnt, 1u, NULL)) &&
                fcnt != 0xFFu) {
                break;
            }
            SbSleepMs(1u);
        }
        if (fcnt == 0xFFu) {
            UCHAR r05 = 0xEEu, r0100[2] = {0xEE, 0xEE}, r0e00[2] = {0xEE, 0xEE}, r0720[2] = {0xEE, 0xEE};
            UCHAR r0112[2] = {0xEE, 0xEE}, r0114[2] = {0xEE, 0xEE}, r2006[2] = {0xEE, 0xEE};
            (VOID)SbRawWrite16Locked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7, 0xFCFCu, 0x4000u, 2u);
            (VOID)SbRawRead16Locked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7, 0x0005u, &r05, 1u, NULL);
            (VOID)SbRawRead16Locked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7, 0x0100u, r0100, 2u, NULL);
            (VOID)SbRawRead16Locked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7, 0x0E00u, r0e00, 2u, NULL);
            (VOID)SbRawRead16Locked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7, 0x0720u, r0720, 2u, NULL);
            (VOID)SbRawRead16Locked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7, 0x0112u, r0112, 2u, NULL);
            (VOID)SbRawRead16Locked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7, 0x0114u, r0114, 2u, NULL);
            if (NT_SUCCESS(SbRawWrite16Locked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7, 0xFCFCu, 0x2006u, 2u))) {
                (VOID)SbRawRead16Locked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7, 0x0000u, r2006, 2u, NULL);
            }
            (VOID)SbRawWrite16Locked(lens, &s->Qup, s->Ctrl, s->ActiveSlave7, 0xFCFCu, 0x4000u, 2u);
            DbgPrint("dada_isp: S5KJN5 stream_on diag fcnt=0x%02x 0100=%02x%02x 0e00=%02x%02x 0720=%02x%02x 0112=%02x%02x 0114=%02x%02x 2006:0000=%02x%02x\n",
                     r05, r0100[0], r0100[1], r0e00[0], r0e00[1], r0720[0], r0720[1],
                     r0112[0], r0112[1], r0114[0], r0114[1], r2006[0], r2006[1]);
        }
    }
    SbBusLockRelease(lens->bus_type);
    if (!NT_SUCCESS(status)) goto fail;
    s->StreamOn = TRUE;

    status = SbEnsureLocks();
    if (!NT_SUCCESS(status)) goto fail;
    WdfWaitLockAcquire(gStreamTableLock, NULL);
    BOOLEAN registered = FALSE;
    for (ULONG i = 0; i < SB_MAX_ACTIVE_STREAMS; i++) {
        if (gActiveStreams[i] == NULL) {
            gActiveStreams[i] = s;
            s->Registered = TRUE;
            s->RegisteredSlot = i;
            registered = TRUE;
            break;
        }
    }
    WdfWaitLockRelease(gStreamTableLock);
    if (!registered) {
        status = STATUS_INSUFFICIENT_RESOURCES;
        goto fail;
    }

    *out_stream = s;
    return STATUS_SUCCESS;

fail:
    if (out_qup_diag && s->Qup.Diag.Valid) *out_qup_diag = s->Qup.Diag;
    if (out_gpi_mode) *out_gpi_mode = (s->Qup.GpiMode || s->Qup.Diag.Gpii != 0u);
    if (out_tnp_diag) {
        out_tnp_diag->TnpChecked      = s->TnpVerifyChecked;
        out_tnp_diag->TnpWord         = s->TnpVerifyWord;
        out_tnp_diag->TnpIndirectWord = tnp_indirect_word;
        out_tnp_diag->Pll0306Word     = pll0306_word;
        out_tnp_diag->RegsWritten     = regs_written;
        out_tnp_diag->MclkTlmm        = s->Tlmm ? (SbRd32(s->Tlmm, lens->mclk_gpio * 0x1000u) & 0xFFFFu) : 0xFFFFu;
    }
    DadaSensorStreamStop(s);
    return status;
}

NTSTATUS DadaSensorStreamStart(_Out_ DADA_SENSOR_STREAM **out_stream,
                               _In_ ULONG lens_id,
                               _In_opt_ const DADA_SENSOR_STREAM_CFG *cfg) {
    return SbSensorStreamStartInternal(out_stream, lens_id, 0u, 0u, 0u, cfg, FALSE, NULL, NULL, NULL);
}

NTSTATUS DadaSensorStreamStartMode(_Out_ DADA_SENSOR_STREAM **out_stream,
                                   _In_ ULONG lens_id,
                                   _In_ ULONG req_width,
                                   _In_ ULONG req_height,
                                   _In_ ULONG req_fps,
                                   _In_opt_ const DADA_SENSOR_STREAM_CFG *cfg) {
    return SbSensorStreamStartInternal(out_stream, lens_id, req_width, req_height, req_fps, cfg, FALSE, NULL, NULL, NULL);
}

BOOLEAN DadaSensorStreamGetModeInfo(_In_ const DADA_SENSOR_STREAM *stream,
                                    _Out_ DADA_SENSOR_MODE_INFO *out_mode) {
    if (!out_mode) return FALSE;
    RtlZeroMemory(out_mode, sizeof(*out_mode));
    if (!stream || stream->HardwareStopped) return FALSE;
    *out_mode = stream->Parsed.mode;
    return TRUE;
}

ULONG DadaSensorStreamGetSlotCount(_In_ const DADA_SENSOR_STREAM *stream) {
    return stream ? stream->SlotCount : 0u;
}

static VOID SbQueueNextSlot(_Inout_ DADA_SENSOR_STREAM *stream) {
    if (!stream || stream->SlotCount <= 1u || stream->RegUpdPending) return;
    const ULONG next_idx = (stream->HwSlot + 1u) % stream->SlotCount;
    const ULONGLONG next_pa0 = (ULONGLONG)stream->Slots[next_idx].Pa.QuadPart;
    const ULONGLONG next_pa1 = (stream->Slots[next_idx].Buf1Pa.QuadPart != 0)
                                   ? ((ULONGLONG)stream->Slots[next_idx].Buf1Pa.QuadPart + (ULONGLONG)stream->Slots[next_idx].Buf1Offset)
                                   : (next_pa0 + (ULONGLONG)stream->Slots[next_idx].Buf1Offset);
    SbWr32(stream->Tfe, 0x2404u, (ULONG)(next_pa0 >> 8));
    SbWr32(stream->Tfe, 0x2504u, (ULONG)(next_pa1 >> 8));
    SbWr32(stream->Csid, 0x18u, 0x300u);
    SbWr32(stream->Csid, 0x1Cu, 0x300u);
    SbWr32(stream->Csid, 0x20u, 1u);
    stream->QueuedSlot = next_idx;
    stream->RegUpdPending = TRUE;
}

NTSTATUS DadaSensorStreamPollFrame(_In_ DADA_SENSOR_STREAM *stream,
                                   _In_ ULONG timeout_ms,
                                   _Out_ DADA_SENSOR_FRAME_INFO *out_frame) {
    if (!stream || !out_frame) return STATUS_INVALID_PARAMETER;
    if (stream->HardwareStopped || !stream->Csid) return STATUS_DEVICE_NOT_READY;
    RtlZeroMemory(out_frame, sizeof(*out_frame));

    const ULONG eff_ms = (timeout_ms >= 20u && timeout_ms <= 10000u) ? timeout_ms : 1000u;
    const ULONGLONG deadline = KeQueryInterruptTime() + (ULONGLONG)eff_ms * 10000ULL;

    while (KeQueryInterruptTime() < deadline) {
        ULONG pkts = SbRd32(stream->Csid, 0x440u);
        ULONG msz  = SbRd32(stream->Csid, 0xE94u);
        if (stream->RxOnly) {
            if (pkts >= 100u) {
                out_frame->Packets      = pkts;
                out_frame->MeasuredSize = msz;
                out_frame->Width        = stream->Parsed.mode.width;
                out_frame->Height       = stream->Parsed.mode.height;
                out_frame->Stride       = stream->Parsed.mode.stride;
                out_frame->BayerOrder   = stream->Parsed.mode.bayer_order;
                return STATUS_SUCCESS;
            }
            SbWaitPollInterval(stream, 1u);
            continue;
        }

        /* Track SOF transitions mid-frame so WM23/WM24 REG_UPDATE is ALWAYS pre-queued
         * BEFORE the next SOF! This guarantees TFE hardware atomically switches ring slots
         * at every frame boundary and NEVER overwrites a slot while CPU/OFE reads it (zero tearing!). */
        ULONGLONG sof0 = ((ULONGLONG)SbRd32(stream->Csid, 0xEA4u) << 32) | (ULONGLONG)SbRd32(stream->Csid, 0xEA0u);
        ULONGLONG eof0 = ((ULONGLONG)SbRd32(stream->Csid, 0xEB4u) << 32) | (ULONGLONG)SbRd32(stream->Csid, 0xEB0u);
        BOOLEAN advanced_on_sof = FALSE;
        ULONG prev_hw_slot = stream->HwSlot;
        if (sof0 != 0ULL && sof0 != stream->LastSof) {
            if (stream->RegUpdPending) {
                prev_hw_slot = stream->HwSlot;
                stream->HwSlot = stream->QueuedSlot;
                stream->RegUpdPending = FALSE;
                advanced_on_sof = TRUE;
            }
            stream->LastSof = sof0;
            /* Pre-queue next slot NOW (mid-frame) so the upcoming SOF switches atomically */
            SbQueueNextSlot(stream);
        }

        ULONG rdi0_irq = SbRd32(stream->Csid, 0x114u);
        ULONG rdi1_irq = SbRd32(stream->Csid, 0x124u);
        if ((rdi0_irq & rdi1_irq) & 0x08u) {
            sof0 = ((ULONGLONG)SbRd32(stream->Csid, 0xEA4u) << 32) | (ULONGLONG)SbRd32(stream->Csid, 0xEA0u);
            ULONGLONG sof1 = ((ULONGLONG)SbRd32(stream->Csid, 0x10A4u) << 32) | (ULONGLONG)SbRd32(stream->Csid, 0x10A0u);
            eof0 = ((ULONGLONG)SbRd32(stream->Csid, 0xEB4u) << 32) | (ULONGLONG)SbRd32(stream->Csid, 0xEB0u);
            ULONGLONG eof1 = ((ULONGLONG)SbRd32(stream->Csid, 0x10B4u) << 32) | (ULONGLONG)SbRd32(stream->Csid, 0x10B0u);
            if (sof0 != 0ULL && sof0 != stream->LastSof) {
                if (stream->RegUpdPending) {
                    prev_hw_slot = stream->HwSlot;
                    stream->HwSlot = stream->QueuedSlot;
                    stream->RegUpdPending = FALSE;
                    advanced_on_sof = TRUE;
                }
                stream->LastSof = sof0;
                SbQueueNextSlot(stream);
            }
            ULONGLONG sof_diff = (sof0 >= sof1) ? (sof0 - sof1) : (sof1 - sof0);
            ULONGLONG eof_diff = (eof0 >= eof1) ? (eof0 - eof1) : (eof1 - eof0);
            /* Accept exact or <=64-tick paired SOF/EOF match, or timestamp-unclocked CSID1 (sof==eof==0) when both RDI0/RDI1 EOF fired */
            BOOLEAN paired_match = ((sof0 != 0ULL && eof0 > sof0 && sof_diff <= 64ULL && eof_diff <= 64ULL) ||
                                    (sof0 == 0ULL && sof1 == 0ULL && eof0 == 0ULL && eof1 == 0ULL));

            /* Clear RDI0/RDI1 EOF */
            SbWr32(stream->Csid, 0x118u, 0x08u);
            SbWr32(stream->Csid, 0x128u, 0x08u);
            SbWr32(stream->Csid, 0x14u, 1u);

            ULONG completed_idx = stream->HwSlot;
            if (sof0 == 0ULL && eof0 == 0ULL) {
                /* Timestamp-unclocked CSID fallback */
                completed_idx = stream->ActiveSlot;
                ULONG next_idx = (completed_idx + 1u) % stream->SlotCount;
                if (stream->SlotCount > 1u) {
                    stream->HwSlot = completed_idx;
                    stream->RegUpdPending = FALSE;
                    SbQueueNextSlot(stream);
                    stream->ActiveSlot = next_idx;
                }
            } else if (eof0 >= sof0) {
                /* Clean VBLANK: completed frame is in HwSlot; ensure next slot is queued before upcoming SOF */
                completed_idx = stream->HwSlot;
                SbQueueNextSlot(stream);
            } else if (advanced_on_sof) {
                /* Next SOF already fired and hardware atomically switched away from prev_hw_slot -> prev_hw_slot is 100% frozen! */
                completed_idx = prev_hw_slot;
                SbQueueNextSlot(stream);
            } else if (stream->SlotCount > 1u) {
                /* Next SOF fired WITHOUT a queued slot switch -> TFE is actively overwriting HwSlot right now.
                 * Arm next slot and skip this torn frame so OFE never reads a half-overwritten buffer! */
                SbQueueNextSlot(stream);
                SbWaitPollIntervalUs(stream, 250u);
                continue;
            }
            stream->ActiveSlot = stream->HwSlot;

            DADA_SENSOR_RING_SLOT *done_slot = &stream->Slots[completed_idx];
            ULONG even_cnt = 0u, odd_cnt = 0u;
            const BOOLEAN full_stitch = SbStitchPairedSlot(done_slot, stream->Parsed.mode.frame_bytes, &even_cnt, &odd_cnt);
            if (!paired_match && full_stitch &&
                (sof0 == 0ULL || eof0 == 0ULL || (sof_diff <= 4096ULL && eof_diff <= 4096ULL))) {
                paired_match = TRUE;
            }

            out_frame->SlotIndex       = completed_idx;
            out_frame->FrameVa         = done_slot->Va;
            out_frame->FramePa         = (ULONGLONG)done_slot->Pa.QuadPart;
            out_frame->Width           = stream->Parsed.mode.width;
            out_frame->Height          = stream->Parsed.mode.height;
            out_frame->Stride          = stream->Parsed.mode.stride;
            out_frame->FrameBytes      = stream->Parsed.mode.frame_bytes;
            out_frame->BayerOrder      = stream->Parsed.mode.bayer_order;
            out_frame->Packets         = pkts;
            out_frame->MeasuredSize    = msz;
            out_frame->PairedMatch     = (paired_match && even_cnt > 0u && odd_cnt > 0u) ? 1u : 0u;
            out_frame->Rdi0EvenSectors = even_cnt;
            out_frame->Rdi1OddSectors  = odd_cnt;
            out_frame->SofTimestamp    = sof0;
            out_frame->EofTimestamp    = eof0;
            return STATUS_SUCCESS;
        }
        SbWaitPollIntervalUs(stream, 250u);
    }
    return STATUS_IO_TIMEOUT;
}

static VOID SbStreamQuiesceHardware(_Inout_ DADA_SENSOR_STREAM *stream) {
    if (!stream || stream->HardwareStopped) return;
    stream->HardwareStopped = TRUE;
    const DADA_LENS_DESC *lens = stream->Lens;

    /* 1. Sensor stream-off under SensorBusLock */
    if (stream->StreamOn && stream->Ctrl && lens && stream->ActiveSlave7) {
        if (NT_SUCCESS(SbBusLockAcquire(lens->bus_type))) {
            (VOID)SbApplyRegSectionLocked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7,
                                          &stream->Parsed, DADA_REG_SEC_OFF, NULL, TRUE);
            SbBusLockRelease(lens->bus_type);
        }
        stream->StreamOn = FALSE;
    }

    /* 2. Assert sensor RESET LOW on non-Tele lenses (Tele follows strict reverse MCLK->RESET->VDIG->VANA->VIO below) */
    if (stream->Tlmm && lens && lens->lens_id != DADA_LENS_TELE3X) {
        SbSaveWr32(stream->LensSaves, &stream->LensSaveCount, RTL_NUMBER_OF(stream->LensSaves),
                   stream->Tlmm, lens->reset_gpio * 0x1000u + 4u, 0u);
        SbSleepMs(20u);
    }

    /* 3. Stop CSID RDI0/RDI1 -> TFE WM24/WM23 -> CSIPHY lanes -> CSID idle/reset */
    if (stream->RxOn && stream->Csid) {
        SbWr32(stream->Csid, 0xE04u, 0u);
        SbWr32(stream->Csid, 0xE00u, SbRd32(stream->Csid, 0xE00u) & ~0x80000000u);
        stream->RxOn = FALSE;
    }
    if (stream->PairedOn && stream->Csid && stream->Tfe) {
        SbWr32(stream->Csid, 0x1004u, 0u);
        SbWr32(stream->Csid, 0x1000u, SbRd32(stream->Csid, 0x1000u) & ~0x80000000u);
        SbWr32(stream->Tfe, 0x2500u, 0u);
        (VOID)SbPollReg(stream->Tfe, 0x2500u, 1u, 0u, 50000u);
        stream->PairedOn = FALSE;
    }
    if (stream->DmaOn && stream->Tfe) {
        SbWr32(stream->Tfe, 0x2400u, 0u);
        (VOID)SbPollReg(stream->Tfe, 0x2400u, 1u, 0u, 50000u);
        stream->DmaOn = FALSE;
    }
    if (stream->PhyOn && stream->Phy) {
        SbWr32(stream->Phy, 0x1014u, 0u);
        stream->PhyOn = FALSE;
    }
    if (stream->Csid) {
        if (!NT_SUCCESS(SbPollReg(stream->Csid, 0xE74u, 1u, 1u, 50000u))) {
            (VOID)SbResetCsid(stream->Csid);
        }
    }

    /* 4. Release QUPv3_2 SE (if used), power down Tele in exact reverse order, restore TLMM/CAMCC/MCLKCC/non-shared rails & TopPower */
    if (lens && (lens->bus_type == DADA_BUS_QUP2_SE0 || lens->bus_type == DADA_BUS_QUP2_SE1)) {
        SbQupSeRelease(&stream->Qup, lens);
    }
    if (lens && lens->lens_id == DADA_LENS_TELE3X) {
        SbPowerDownTeleSensor(lens, &stream->Power, stream->Tlmm, stream->Mclkcc, FALSE);
    }
    SbRestoreAllRegs(stream->Power.Gcc, stream->LensSaves, stream->LensSaveCount);
    stream->LensSaveCount = 0u;
    SbRpmhRestoreAll(stream->Power.Rsc, stream->LensVotes, stream->LensVoteCount);
    stream->LensVoteCount = 0u;
    if (stream->LensActiveRefHeld && lens && lens->lens_id < DADA_LENS_COUNT) {
        InterlockedDecrement(&gLensActiveRef[lens->lens_id]);
        stream->LensActiveRefHeld = FALSE;
    }
    SbPowerContextRelease(&stream->Power);
    if (stream->IcpBusHeld) {
        stream->IcpBusHeld = FALSE;
        DadaIspIcpBusRelease();
    }

    /* 5. Unmap MMIO & free ring buffers */
    if (lens) {
        SbUnmapMmio(&stream->Tfe, lens->tfe.mmio_size);
        SbUnmapMmio(&stream->Csid, lens->csid.mmio_size);
        SbUnmapMmio(&stream->Phy, lens->csiphy.mmio_size);
        SbUnmapMmio(&stream->Ctrl, lens->ctrl_mmio_size);
    }
    SbUnmapMmio(&stream->Mclkcc, DADA_CAM_MCLKCC_SIZE);
    SbUnmapMmio(&stream->Tlmm, DADA_TLMM_SIZE);

    for (ULONG i = 0; i < DADA_SENSOR_RING_MAX_SLOTS; i++) {
        SbReleaseRingSlotCached(i, &stream->Slots[i]);
    }
}

VOID DadaSensorStreamStop(_In_opt_ _Post_invalid_ DADA_SENSOR_STREAM *stream) {
    if (!stream) return;
    if (stream->Registered && gStreamTableLock) {
        WdfWaitLockAcquire(gStreamTableLock, NULL);
        if (stream->Registered &&
            stream->RegisteredSlot < SB_MAX_ACTIVE_STREAMS &&
            gActiveStreams[stream->RegisteredSlot] == stream) {
            gActiveStreams[stream->RegisteredSlot] = NULL;
        }
        stream->Registered = FALSE;
        SbStreamQuiesceHardware(stream);
        WdfWaitLockRelease(gStreamTableLock);
    } else {
        SbStreamQuiesceHardware(stream);
    }

    if (stream->PollTimer) {
        ExDeleteTimer(stream->PollTimer, TRUE, TRUE, NULL);
        stream->PollTimer = NULL;
    }
    if (stream->BlobPool) {
        ExFreePoolWithTag(stream->BlobPool, SB_TAG);
        stream->BlobPool = NULL;
    }
    ExFreePoolWithTag(stream, SB_TAG);
}

/* ---- Public API: Single-Frame Capture Across All 4 Lenses ---- */
NTSTATUS DadaSensorBusCaptureSingleFrame(_In_ ULONG lens_id, _In_ const DADA_ISP_CAPTURE_REQ *req,
                                         _Out_ DADA_ISP_CAPTURE_REPLY *reply) {
    const DADA_ISP_CAPTURE_REQ in_req = *req;
    RtlZeroMemory(reply, sizeof(*reply));
    reply->Size = sizeof(*reply);
    reply->Abi  = DADA_ISP_ABI_VERSION;
    reply->FirstNonZeroOff = MAXULONG;

    const DADA_LENS_DESC *lens = DadaSensorGetLensDesc(lens_id);
    if (!lens) {
        reply->NtStatus = STATUS_INVALID_PARAMETER;
        return STATUS_INVALID_PARAMETER;
    }

    const BOOLEAN rx_only = ((in_req.Flags & 1u) != 0u);
    const ULONG timeout_ms = (in_req.TimeoutMs >= 100u && in_req.TimeoutMs <= 10000u) ? in_req.TimeoutMs : 1000u;

    NTSTATUS status = STATUS_SUCCESS;
    DADA_SENSOR_STREAM *stream = NULL;
    DADA_SENSOR_STREAM_CFG cfg;
    RtlZeroMemory(&cfg, sizeof(cfg));
    cfg.Flags        = in_req.Flags;
    cfg.SettleCount  = in_req.SettleCount;
    cfg.DataRateMbps = in_req.DataRateMbps;
    cfg.SlotCount    = 1u;

    ULONG req_w = 0u, req_h = 0u, req_fps = 0u;
    switch ((in_req.Flags >> 4) & 0xFu) {
        case 1u: req_w = 4096u; req_h = 3072u; req_fps = 30u; break;
        case 2u: req_w = 8192u; req_h = 6144u; req_fps = 15u; break;
        case 3u: req_w = 4096u; req_h = 2560u; req_fps = 60u; break;
        case 4u: req_w = 4096u; req_h = 2560u; req_fps = 30u; break;
        case 5u: req_w = 7680u; req_h = 4320u; req_fps = 30u; break;
        case 6u: req_w = 3456u; req_h = 2160u; req_fps = 30u; break;
        case 7u: req_w = 3840u; req_h = 2160u; req_fps = 30u; break;
        default: break;
    }
    reply->Step = 1u;
    SB_QUP_DIAG qup_diag = {0};
    BOOLEAN qup_gpi_mode = FALSE;
    SB_START_TNP_DIAG tnp_diag = {0};
    status = SbSensorStreamStartInternal(&stream, lens_id, req_w, req_h, req_fps, &cfg, !rx_only, &qup_diag, &qup_gpi_mode, &tnp_diag);
    if (!NT_SUCCESS(status) || !stream) {
        if (tnp_diag.TnpChecked && tnp_diag.TnpWord != 0x535Au) {
            reply->Step           = 4u;
            reply->SensorChipId   = lens->expected_chip_id;
            reply->RegsWritten    = tnp_diag.RegsWritten;
            reply->MeasuredSize   = ((ULONG)tnp_diag.Pll0306Word << 16) | (ULONG)tnp_diag.TnpIndirectWord;
            reply->TfeTopSplitter = (tnp_diag.MclkTlmm << 16) | (ULONG)tnp_diag.TnpWord;
        } else if (qup_diag.Valid && (lens->bus_type == DADA_BUS_QUP2_SE0 || lens->bus_type == DADA_BUS_QUP2_SE1)) {
            reply->CsidVersion    = qup_diag.FwRev;
            reply->CsidIrq        = (qup_diag.LastIrq != 0u) ? qup_diag.LastIrq : SbPackGpiIrqWord(&qup_diag);
            reply->CsidRxIrq      = SbPackQupDiagWord(&qup_diag, qup_gpi_mode);
            reply->CsidRdi0Irq    = qup_diag.Errl;
            reply->CsidRdi1Irq    = ((qup_diag.ClkSel & 0xFFFFu) << 16) | (qup_diag.SerMClkCfg & 0xFFFFu);
            reply->CsidRdi0Status = ((qup_diag.CgcCtrl & 0xFFFFu) << 16) | (qup_diag.DmaGeneralCfg & 0xFFFFu);
        }
        reply->NtStatus = status;
        return status;
    }

    const BOOLEAN icp_bus_held = stream->IcpBusHeld;

    reply->Width         = stream->Parsed.mode.width;
    reply->Height        = stream->Parsed.mode.height;
    reply->Stride        = stream->Parsed.mode.stride;
    reply->FrameBytes    = stream->Parsed.mode.frame_bytes;
    reply->SensorChipId  = lens->expected_chip_id;
    reply->RegsWritten   = stream->Parsed.init_count + stream->Parsed.mode_count + stream->Parsed.on_count;
    reply->CsidVersion   = SbRd32(stream->Csid, 0u);
    reply->TfeVersion    = SbRd32(stream->Tfe, 0u);
    if (icp_bus_held) {
        PUCHAR cpas_ro = SbMapMmio(DADA_CPAS_PHYS, DADA_CPAS_SIZE, TRUE);
        if (cpas_ro) {
            reply->CpasRtStatus  = SbRd32(cpas_ro, 0xF0u);
            reply->CpasNrtStatus = SbRd32(cpas_ro, 0xF8u);
            SbUnmapMmio(&cpas_ro, DADA_CPAS_SIZE);
        }
    }

    reply->Step = 8u;
    DADA_SENSOR_FRAME_INFO finfo = {0};
    status = DadaSensorStreamPollFrame(stream, timeout_ms, &finfo);

    reply->CsidIrq        = SbRd32(stream->Csid, 0x84u);
    reply->CsidRxIrq      = SbRd32(stream->Csid, 0xB4u);
    reply->CsidRdi0Irq    = SbRd32(stream->Csid, 0x114u);
    reply->CsidRdi1Irq    = SbRd32(stream->Csid, 0x124u);
    reply->CsidRdi0Status = SbRd32(stream->Csid, 0xE74u);
    reply->CsidShortPkt   = SbRd32(stream->Csid, 0x418u);
    reply->CsidLongPkt    = SbRd32(stream->Csid, 0x420u);
    reply->TfeIrq         = SbRd32(stream->Tfe, 0x88u);
    reply->TfeBusIrq      = SbRd32(stream->Tfe, 0x828u);
    reply->TfeWmConsumed  = SbRd32(stream->Tfe, 0x2490u);
    reply->TfeWmClient    = SbRd32(stream->Tfe, 0x249Cu);
    reply->TfeTopSplitter = SbRd32(stream->Tfe, 0x1BCu);
    reply->Packets        = SbRd32(stream->Csid, 0x440u);
    reply->MeasuredSize   = SbRd32(stream->Csid, 0xE94u);
    if (reply->Packets == 0u && reply->MeasuredSize == 0u && stream->StreamOn && stream->ActiveSlave7) {
        /* Diagnostic readback when 0 CSI packets arrived:
         * MeasuredSize: [31:24]=reg 0x0005 hi (frame cnt), [23:16]=MCLK_CBCR[31:24], [15:0]=reg 0x0100
         * TfeTopSplitter: [31:16]=TLMM mclk ctl, [15:0]=0x2006:0x0000 (TNP header check for S5K) */
        UCHAR b0[2] = { 0xEE, 0xEE }, b1[2] = { 0xEE, 0xEE }, b2[2] = { 0xEE, 0xEE };
        UCHAR b_ind[2] = { 0xEE, 0xEE }, b_6014[2] = { 0xEE, 0xEE }, b_7002[2] = { 0xEE, 0xEE };
        if (NT_SUCCESS(SbBusLockAcquire(lens->bus_type))) {
            (VOID)SbRawRead16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7, 0x0005u, b0, 2u, NULL);
            (VOID)SbRawRead16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7, 0x0100u, b1, 2u, NULL);
            if (lens->reg_val_width == DADA_REG_VAL_WIDTH_16) {
                (VOID)SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7, 0xFCFCu, 0x2006u, 2u);
                (VOID)SbRawRead16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7, 0x0000u, b2, 2u, NULL);
                (VOID)SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7, 0xFCFCu, 0x4000u, 2u);
                if (lens_id == DADA_LENS_TELE3X) {
                    (VOID)SbRawRead16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7, 0x6014u, b_6014, 2u, NULL);
                    (VOID)SbRawRead16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7, 0x7002u, b_7002, 2u, NULL);
                    if (NT_SUCCESS(SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7, 0x602Cu, 0x2006u, 2u)) &&
                        NT_SUCCESS(SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7, 0x602Eu, 0x0000u, 2u))) {
                        (VOID)SbRawRead16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7, 0x6F12u, b_ind, 2u, NULL);
                    }
                }
            }
            SbBusLockRelease(lens->bus_type);
        }
        ULONG mclk_cbcr = stream->Mclkcc ? SbRd32(stream->Mclkcc, lens->mclk_cbcr_off) : 0xFF000000u;
        ULONG mclk_cfg  = stream->Mclkcc ? SbRd32(stream->Mclkcc, lens->mclk_rcg_off + 4u) : 0xFFFFu;
        ULONG mclk_tlmm = stream->Tlmm ? (SbRd32(stream->Tlmm, lens->mclk_gpio * 0x1000u) & 0xFFFFu) : 0xFFFFu;
        if (lens_id == DADA_LENS_TELE3X && stream->Tlmm) {
            if (reply->TfeWmClient == 0u) {
                ULONG avdd_ctl = lens->has_avdd_gpio ? SbRd32(stream->Tlmm, lens->avdd_gpio * 0x1000u) : 0xFFu;
                ULONG avdd_io  = lens->has_avdd_gpio ? SbRd32(stream->Tlmm, lens->avdd_gpio * 0x1000u + 4u) : 0xFu;
                ULONG rst_io   = SbRd32(stream->Tlmm, lens->reset_gpio * 0x1000u + 4u);
                reply->TfeWmClient = ((avdd_ctl & 0xFFu) << 24) | ((avdd_io & 0xFu) << 20) |
                                     ((rst_io & 0xFu) << 16) | (ULONG)stream->Bank2002Word;
            }
            if (reply->TfeWmConsumed == 0u) {
                reply->TfeWmConsumed = ((ULONG)stream->TnpIndInit << 16) | (((ULONG)b_ind[0] << 8) | (ULONG)b_ind[1]);
            }
            if (reply->Rdi0EvenSectors == 0u) {
                reply->Rdi0EvenSectors = ((ULONG)stream->TnpVerifyWord << 16) | (((ULONG)b_6014[0] << 8) | (ULONG)b_6014[1]);
            }
            if (reply->Rdi1OddSectors == 0u) {
                reply->Rdi1OddSectors = ((mclk_cfg & 0xFFFFu) << 16) | (((ULONG)b_7002[0] << 8) | (ULONG)b_7002[1]);
            }
        }
        reply->MeasuredSize = ((ULONG)b0[0] << 24) | (((mclk_cbcr >> 24) & 0xFFu) << 16) | ((ULONG)b1[0] << 8) | (ULONG)b1[1];
        reply->TfeTopSplitter = (mclk_tlmm << 16) | ((ULONG)b2[0] << 8) | (ULONG)b2[1];
    }
    reply->PairedMatch    = finfo.PairedMatch;
    if (reply->Packets > 0u) {
        reply->Rdi0EvenSectors = finfo.Rdi0EvenSectors;
        reply->Rdi1OddSectors  = finfo.Rdi1OddSectors;
    }

    if (!rx_only && stream->Slots[0].Va) {
        const PUCHAR va = stream->Slots[0].Va;
        const ULONGLONG dma_pa = (ULONGLONG)stream->Slots[0].Pa.QuadPart;
        const ULONG frame_bytes = stream->Parsed.mode.frame_bytes;
        reply->FramePhys = dma_pa;
        reply->FirstWord0 = *(const ULONG *)(va + 0u);
        reply->FirstWord1 = *(const ULONG *)(va + 4u);

        ULONG nz = 0u, even_nz = 0u, odd_nz = 0u;
        ULONG first_nz = MAXULONG, last_nz = 0u;
        for (ULONG i = 0; i < frame_bytes; i += 4u) {
            if (*(const ULONG *)(va + i) != 0u) {
                nz += 4u;
                if (((dma_pa + (ULONGLONG)i) & 0x100ULL) == 0ULL) even_nz += 4u;
                else odd_nz += 4u;
                if (first_nz == MAXULONG) first_nz = i;
                last_nz = i + 4u;
            }
        }
        reply->NonZeroBytes    = nz;
        reply->Even256NonZero  = even_nz;
        reply->Odd256NonZero   = odd_nz;
        reply->FirstNonZeroOff = first_nz;
        reply->LastNonZeroOff  = last_nz;

        if (nz > 0u) {
            if (NT_SUCCESS(SbWriteKernelFile(L"\\??\\C:\\ProgramData\\Dada\\Isp\\capture_raw10.bin", va, frame_bytes))) {
                reply->FrameSavedOk = 1u;
            }
        }
        if (NT_SUCCESS(status)) reply->Step = 9u;
    }

    DadaSensorStreamStop(stream);
    reply->NtStatus = status;
    return status;
}

/* ---- Public API: Serialized Runtime Register Access (3A Exposure/Gain/AWB) ---- */
NTSTATUS DadaSensorBusWriteReg(_In_opt_ DADA_SENSOR_STREAM *stream, _In_ ULONG lens_id,
                               _In_ USHORT reg_addr, _In_ USHORT value, _In_ UCHAR val_bytes) {
    const DADA_LENS_DESC *lens = DadaSensorGetLensDesc(lens_id);
    if (!lens) return STATUS_INVALID_PARAMETER;
    if (!stream || stream->HardwareStopped || stream->LensId != lens_id || !stream->Ctrl || !stream->ActiveSlave7) {
        return STATUS_DEVICE_NOT_READY;
    }
    NTSTATUS st = SbBusLockAcquire(lens->bus_type);
    if (!NT_SUCCESS(st)) return st;
    st = SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7,
                            reg_addr, value, val_bytes ? val_bytes : lens->reg_val_width);
    SbBusLockRelease(lens->bus_type);
    return st;
}

NTSTATUS DadaSensorBusReadReg(_In_opt_ DADA_SENSOR_STREAM *stream, _In_ ULONG lens_id,
                              _In_ USHORT reg_addr, _Out_writes_bytes_(len) PUCHAR buf, _In_ ULONG len) {
    const DADA_LENS_DESC *lens = DadaSensorGetLensDesc(lens_id);
    if (!lens || !buf || len == 0u) return STATUS_INVALID_PARAMETER;
    if (!stream || stream->HardwareStopped || stream->LensId != lens_id || !stream->Ctrl || !stream->ActiveSlave7) {
        return STATUS_DEVICE_NOT_READY;
    }
    NTSTATUS st = SbBusLockAcquire(lens->bus_type);
    if (!NT_SUCCESS(st)) return st;
    st = SbRawRead16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7, reg_addr, buf, len, NULL);
    SbBusLockRelease(lens->bus_type);
    return st;
}

NTSTATUS DadaSensorBusApplyExposureGain(_In_opt_ DADA_SENSOR_STREAM *stream, _In_ ULONG lens_id,
                                        _In_ ULONG exposure_lines, _In_ ULONG gain_q8) {
    const DADA_LENS_DESC *lens = DadaSensorGetLensDesc(lens_id);
    if (!lens) return STATUS_INVALID_PARAMETER;
    if (!stream || stream->HardwareStopped || stream->LensId != lens_id || !stream->Ctrl || !stream->ActiveSlave7) {
        return STATUS_DEVICE_NOT_READY;
    }

    USHORT exp_reg = 0u, exp_val = 0u, gain_reg = 0u, gain_val = 0u;
    UCHAR reg_vw = 0u;
    if (DadaSensorComputeAeRegValues(lens_id, exposure_lines, gain_q8,
                                     &exp_reg, &exp_val, &gain_reg, &gain_val, &reg_vw) != 0) {
        return STATUS_INVALID_PARAMETER;
    }

    NTSTATUS st = SbBusLockAcquire(lens->bus_type);
    if (!NT_SUCCESS(st)) return st;

    if (reg_vw == DADA_REG_VAL_WIDTH_16) {
        /* Samsung S5KJN5 (Tele) & S5KJN1 (Ultra): explicitly select bank 0xFCFC = 0x4000
         * and wrap exposure + gain in stock group parameter hold (0x0104).
         * S5KJN5 mode blobs initialize BOTH 0x0202 (primary CIT) and 0x0226 (CIT2) to 0x0014
         * (20 lines = pitch black), so update both primary (0x0202/0x0204) and secondary
         * (0x0226/0x0206) registers atomically on S5KJN5! */
        const BOOLEAN is_jn5 = (lens_id == DADA_LENS_TELE3X);
        BOOLEAN hold_entered = FALSE;

        st = SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7,
                                0xFCFCu, 0x4000u, 2u);
        if (NT_SUCCESS(st)) {
            st = SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7,
                                    0x0104u, is_jn5 ? 0x0101u : 0x0001u, is_jn5 ? 2u : 1u);
            if (NT_SUCCESS(st)) hold_entered = TRUE;
        }
        if (NT_SUCCESS(st) && is_jn5 && stream->Parsed.mode.height == 2560u) {
            /* S5KJN5 4096x2560 (s5kjn5_tele3x.bin) has stock FLL=0x0A62 (2658); extend 0x0340
             * atomically whenever CIT > 2624 so low-light exposure up to 3008 lines never clamps. */
            const USHORT fll_val = (exp_val > 2624u) ? (USHORT)(exp_val + 32u) : 0x0A62u;
            st = SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7,
                                    0x0340u, fll_val, 2u);
        }
        if (NT_SUCCESS(st) && is_jn5 && exp_reg != 0x0202u) {
            st = SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7,
                                    0x0202u, exp_val, 2u);
        }
        if (NT_SUCCESS(st)) {
            st = SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7,
                                    exp_reg, exp_val, 2u);
        }
        if (NT_SUCCESS(st) && is_jn5 && gain_reg != 0x0204u) {
            st = SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7,
                                    0x0204u, gain_val, 2u);
        }
        if (NT_SUCCESS(st)) {
            st = SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7,
                                    gain_reg, gain_val, 2u);
        }
        if (hold_entered) {
            NTSTATUS hst = SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7,
                                              0x0104u, is_jn5 ? 0x0001u : 0x0000u, is_jn5 ? 2u : 1u);
            if (NT_SUCCESS(st)) st = hst;
        }
    } else {
        /* OmniVision OVX9100 (Wide, group 0) & OV32B40 (Front, stock group 3):
         * wrap exposure (including upper byte 0x3500 = 0x00) and gain in stock 0x3208 group hold + launch.
         * Stock com.qti.sensor.dada_ofilm_ovx9100_wide_i.so masks both 0x3502 and 0x3509 to even (& 0xFE). */
        const UCHAR grp = (lens_id == DADA_LENS_FRONT) ? 3u : 0u;
        const USHORT exp_eff = (lens_id == DADA_LENS_WIDE && exp_val > 4u) ? (USHORT)(exp_val & 0xFFFEu) : exp_val;
        const USHORT gain_lo = (lens_id == DADA_LENS_WIDE) ? (USHORT)(gain_val & 0xFEu) : (USHORT)(gain_val & 0xFFu);
        BOOLEAN hold_entered = FALSE;

        st = SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7,
                                0x3208u, (USHORT)grp, 1u);
        if (NT_SUCCESS(st)) hold_entered = TRUE;
        if (NT_SUCCESS(st) && exp_reg == 0x3501u) {
            st = SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7,
                                    0x3500u, 0x00u, 1u);
        }
        if (NT_SUCCESS(st)) {
            st = SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7,
                                    exp_reg, (USHORT)((exp_eff >> 8) & 0xFFu), 1u);
        }
        if (NT_SUCCESS(st)) {
            st = SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7,
                                    (USHORT)(exp_reg + 1u), (USHORT)(exp_eff & 0xFFu), 1u);
        }
        if (NT_SUCCESS(st)) {
            st = SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7,
                                    gain_reg, (USHORT)((gain_val >> 8) & 0xFFu), 1u);
        }
        if (NT_SUCCESS(st)) {
            st = SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7,
                                    (USHORT)(gain_reg + 1u), gain_lo, 1u);
        }
        if (hold_entered) {
            NTSTATUS end_st = SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7,
                                                 0x3208u, (USHORT)(0x10u | grp), 1u);
            if (NT_SUCCESS(st) && NT_SUCCESS(end_st)) {
                st = SbRawWrite16Locked(lens, &stream->Qup, stream->Ctrl, stream->ActiveSlave7,
                                        0x3208u, (USHORT)(0xA0u | grp), 1u);
            } else if (NT_SUCCESS(st)) {
                st = end_st;
            }
        }
    }

    SbBusLockRelease(lens->bus_type);
    return st;
}

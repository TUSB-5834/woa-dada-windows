/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * SM8750 Iris VPU35 (vpu35_4v.mbn / HFI Gen2) Hardware Bring-Up, VedEscape,
 * [0x80000000, 0xDFFFFFFF] 32-Bit DMA Allocator/Staging, & Video Decode/Encode.
 *
 * Verified against mainline Linux SM8750 drivers/media/platform/qcom/iris/
 * and drivers/clk/qcom/{videocc,gcc}-sm8750.c + Xiaomi 15 live.dts:
 *   - Iris VPU MMIO:      0x0AA00000 (0xF0000 bytes, V6 aperture)
 *   - video_cc MMIO:      0x0AAF0000 (0x10000 bytes, PLL0 Taycan Elu 720 MHz)
 *   - Firmware carveout:  0x9C300000 (0x800000 = 8 MiB, inside UEFI Dada_Reserved_5)
 *   - Apps SMMU SIDs:     0x1940 (non_secure_cb), 0x1947 (non_secure_pixel_cb)
 *   - TZ PAS ID:          9 (IRIS_PAS_ID) + QCOM_SCM_MP_VIDEO_VAR (0x42000C08)
 *   - HFI Gen2 queues:    1 MiB contiguous WC in [0x80000000, 0xDFFFFFFF]
 */
#include "qcdx_adapter.h"
#include "qcdx_iris_vpu.h"
#include "../../dada-smmu/abi.h"
#include "../../platform/lock.h"

/* External SMC helper shared with gpu-pas.c (gpu-smc.S) */
extern VOID GpuSmc(ULONGLONG *registers);

/* SM8750 physical hardware constants */
#define IRIS_VPU_PHYS               0x0AA00000ULL
#define IRIS_VPU_SIZE               0x000F0000u
#define IRIS_VIDEOCC_PHYS           0x0AAF0000ULL
#define IRIS_VIDEOCC_SIZE           0x00010000u
#define IRIS_FW_CARVEOUT_PHYS       0x9C300000ULL
#define IRIS_FW_CARVEOUT_SIZE       0x00800000u

#define IRIS_SMMU_SID_NON_SECURE    0x1940u
#define IRIS_SMMU_SID_PIXEL         0x1947u

#define IRIS_PAS_ID                 9ULL
#define IRIS_SCM_PAS_INIT_IMAGE     0x42000201ULL
#define IRIS_SCM_PAS_MEM_SETUP      0x42000202ULL
#define IRIS_SCM_PAS_AUTH_AND_RESET 0x42000205ULL
#define IRIS_SCM_PAS_SHUTDOWN       0x42000206ULL
#define IRIS_SCM_MP_VIDEO_VAR       0x42000C08ULL
#define IRIS_SCM_WQ_ACK             0x42002401ULL
#define IRIS_SCM_WQ_RESUME          0x42002402ULL
#define IRIS_SCM_WQ_GET             0xC2002403ULL

/* TZ CP config for VPU3/VPU35 (iris_platform_vpu3x.c) */
#define IRIS_CP_START               0x00000000u
#define IRIS_CP_SIZE                0x25800000u
#define IRIS_CP_NONPIXEL_START      0x01000000u
#define IRIS_CP_NONPIXEL_SIZE       0x24800000u

/* GCC video clock registers (gcc-sm8750.c) */
#define GCC_VIDEO_AHB_CBCR          0x32004u
#define GCC_VIDEO_AXI0_CBCR         0x32018u
#define GCC_VIDEO_AXI1_CBCR         0x32028u
#define GCC_VIDEO_XO_CBCR           0x32038u

/* video_cc registers (videocc-sm8750.c) */
#define VCC_PLL0_MODE               0x0000u
#define VCC_PLL0_OPMODE             0x0004u
#define VCC_PLL0_L_VAL              0x0010u
#define VCC_PLL0_ALPHA_VAL          0x0014u
#define VCC_PLL0_USER_CTL           0x0018u
#define VCC_PLL0_USER_CTL_U         0x001Cu
#define VCC_PLL0_CONFIG_CTL         0x0020u
#define VCC_PLL0_CONFIG_CTL_U       0x0024u
#define VCC_PLL0_CONFIG_CTL_U1      0x0028u

#define VCC_MVS0_CMD_RCGR           0x8000u
#define VCC_AHB_CMD_RCGR            0x8018u
#define VCC_MVS0C_GDSCR             0x8034u
#define VCC_MVS0C_CFG_GDSCR         0x8038u
#define VCC_MVS0C_DLY_REG           0x8040u
#define VCC_MVS0C_CBCR              0x804Cu
#define VCC_MVS0C_FREERUN_CBCR      0x805Cu
#define VCC_MVS0_GDSCR              0x8068u
#define VCC_MVS0_CFG_GDSCR          0x806Cu
#define VCC_MVS0_DLY_REG            0x8074u
#define VCC_MVS0_CBCR               0x807Cu
#define VCC_MVS0_FREERUN_CBCR       0x808Cu
#define VCC_MVS0_FREERUN_MEM        0x8090u
#define VCC_AHB_CBCR                0x80A4u
#define VCC_XO_CMD_RCGR             0x80BCu
#define VCC_XO_CBCR                 0x80D4u
#define VCC_SLEEP_CBCR              0x80F8u
#define VCC_MISC_CFG_REG            0x9F24u

/* Iris VPU V6 register offsets (iris_vpu_register_defines.h + iris_vpu_common.c) */
#define IRIS_CPU_CS_A2HSOFTINTCLR   0x000A001Cu
#define IRIS_CTRL_INIT              0x000A0048u
#define IRIS_CTRL_STATUS            0x000A004Cu
#define IRIS_QTBL_INFO              0x000A0050u
#define IRIS_QTBL_ADDR              0x000A0054u
#define IRIS_CPU_CS_SCIACMDARG3     0x000A0058u
#define IRIS_SFR_ADDR               0x000A005Cu
#define IRIS_UC_REGION_ADDR         0x000A0064u
#define IRIS_UC_REGION_SIZE         0x000A0068u
#define IRIS_CPU_CS_H2XSOFTINTEN    0x000A0148u
#define IRIS_CPU_IC_SOFTINT         0x000A0150u
#define IRIS_CPU_CS_X2RPMH          0x000A0168u

#define IRIS_WRAPPER_INTR_STATUS    0x000B000Cu
#define IRIS_WRAPPER_INTR_MASK      0x000B0010u
#define IRIS_WRAPPER_SPARE_0        0x000B0078u
#define IRIS_WRAPPER_CORE_PWR_ST    0x000B0080u
#define IRIS_WRAPPER_CORE_CLK_CFG   0x000B0088u

/* HFI Gen2 protocol constants (exact match to iris_hfi_gen2_defines.h + iris_hfi_common.h) */
#define IRIS_HFI_VIDEO_ARCH_LX              0x00000001u
#define IRIS_HFI_CMD_INIT                   0x01000001u
#define IRIS_HFI_CMD_OPEN                   0x01000003u
#define IRIS_HFI_CMD_CLOSE                  0x01000004u
#define IRIS_HFI_CMD_START                  0x01000005u
#define IRIS_HFI_CMD_STOP                   0x01000006u
#define IRIS_HFI_CMD_DRAIN                  0x01000007u
#define IRIS_HFI_CMD_RESUME                 0x01000008u
#define IRIS_HFI_CMD_BUFFER                 0x01000009u
#define IRIS_HFI_CMD_SUBSCRIBE_MODE         0x0100000Bu
#define IRIS_HFI_CMD_SETTINGS_CHANGE        0x0100000Cu
#define IRIS_HFI_CMD_PAUSE                  0x01000011u

#define IRIS_HFI_PROP_IMAGE_VERSION         0x03000001u
#define IRIS_HFI_PROP_UBWC_MAX_CHANNELS     0x03000003u
#define IRIS_HFI_PROP_UBWC_MAL_LENGTH       0x03000004u
#define IRIS_HFI_PROP_UBWC_HBB              0x03000005u
#define IRIS_HFI_PROP_UBWC_SWZL_LVL1        0x03000006u
#define IRIS_HFI_PROP_UBWC_SWZL_LVL2        0x03000007u
#define IRIS_HFI_PROP_UBWC_SWZL_LVL3        0x03000008u
#define IRIS_HFI_PROP_UBWC_BANK_SPREAD      0x03000009u

#define IRIS_HFI_PROP_CODEC                 0x03000100u
#define IRIS_HFI_PROP_COLOR_FORMAT          0x03000101u
#define IRIS_HFI_PROP_BITSTREAM_RESOLUTION  0x03000103u
#define IRIS_HFI_PROP_LINEAR_STRIDE_SCANLINE 0x03000104u
#define IRIS_HFI_PROP_CROP_OFFSETS          0x03000105u
#define IRIS_HFI_PROP_PROFILE               0x03000107u
#define IRIS_HFI_PROP_LEVEL                 0x03000108u
#define IRIS_HFI_PROP_STAGE                 0x0300010Au
#define IRIS_HFI_PROP_PIPE                  0x0300010Bu
#define IRIS_HFI_PROP_FRAME_RATE            0x0300010Cu
#define IRIS_HFI_PROP_LUMA_CHROMA_BIT_DEPTH 0x0300010Fu
#define IRIS_HFI_PROP_CODED_FRAMES          0x03000120u
#define IRIS_HFI_PROP_CABAC_SESSION         0x03000121u
#define IRIS_HFI_PROP_BUFFER_FW_MIN_OUTPUT_COUNT 0x03000124u
#define IRIS_HFI_PROP_PIC_ORDER_CNT_TYPE    0x03000128u
#define IRIS_HFI_PROP_RATE_CONTROL          0x0300012Au
#define IRIS_HFI_PROP_TOTAL_BITRATE         0x0300013Bu
#define IRIS_HFI_PROP_MAX_GOP_FRAMES        0x03000146u
#define IRIS_HFI_PROP_SIGNAL_COLOR_INFO     0x03000155u
#define IRIS_HFI_PROP_PICTURE_TYPE          0x03000162u
#define IRIS_HFI_PROP_DEC_DEFAULT_HEADER    0x03000168u
#define IRIS_HFI_PROP_NO_OUTPUT             0x0300016Au
#define IRIS_HFI_PROP_BUFFER_MARK           0x0300016Cu
#define IRIS_HFI_PROP_OPB_ENABLE            0x03000184u
#define IRIS_HFI_PROP_UBWC_STRIDE_SCANLINE  0x03000190u
#define IRIS_HFI_PROP_COMV_BUFFER_COUNT     0x03000193u

#define IRIS_HFI_MODE_PORT_SETTINGS_CHANGE  0x00000001u
#define IRIS_HFI_MODE_PROPERTY              0x00000002u

#define IRIS_HFI_PORT_NONE                  0x00000000u
#define IRIS_HFI_PORT_BITSTREAM             0x00000001u
#define IRIS_HFI_PORT_RAW                   0x00000002u

#define IRIS_HFI_PAYLOAD_NONE               0x00000000u
#define IRIS_HFI_PAYLOAD_U32                0x00000001u
#define IRIS_HFI_PAYLOAD_S32                0x00000002u
#define IRIS_HFI_PAYLOAD_U64                0x00000003u
#define IRIS_HFI_PAYLOAD_S64                0x00000004u
#define IRIS_HFI_PAYLOAD_STRUCTURE          0x00000005u
#define IRIS_HFI_PAYLOAD_BLOB               0x00000006u
#define IRIS_HFI_PAYLOAD_STRING             0x00000007u
#define IRIS_HFI_PAYLOAD_Q16                0x00000008u
#define IRIS_HFI_PAYLOAD_U32_ENUM           0x00000009u
#define IRIS_HFI_PAYLOAD_U32_PACK           0x0000000Au
#define IRIS_HFI_PAYLOAD_U32_ARRAY          0x0000000Bu
#define IRIS_HFI_PAYLOAD_64B                0x0000000Du

#define IRIS_HFI_HOST_NONE                  0x00000000u
#define IRIS_HFI_HOST_INTR_REQUIRED         0x00000001u
#define IRIS_HFI_HOST_RESPONSE_REQUIRED     0x00000002u
#define IRIS_HFI_HOST_NON_DISCARDABLE       0x00000004u
#define IRIS_HFI_HOST_GET_PROPERTY          0x00000008u

#define IRIS_HFI_FW_SUCCESS                 0x00000001u
#define IRIS_HFI_FW_INFORMATION             0x00000002u
#define IRIS_HFI_FW_SESSION_ERROR           0x00000004u
#define IRIS_HFI_FW_SYSTEM_ERROR            0x00000008u

#define IRIS_HFI_BUF_FLAG_RELEASE           0x00000001u
#define IRIS_HFI_BUF_FLAG_READONLY          0x00000010u
#define IRIS_HFI_BUF_FLAG_CODECCONFIG       0x00000100u
#define IRIS_HFI_BUF_FLAG_CB_NON_SECURE     0x00000200u

/* enum hfi_codec_type from iris_hfi_gen2_defines.h */
#define IRIS_HFI_CODEC_DEC_H264             1u
#define IRIS_HFI_CODEC_ENC_H264             2u
#define IRIS_HFI_CODEC_DEC_HEVC             3u
#define IRIS_HFI_CODEC_ENC_HEVC             4u
#define IRIS_HFI_CODEC_DEC_VP9              5u
#define IRIS_HFI_CODEC_DEC_VP8              6u
#define IRIS_HFI_CODEC_DEC_AV1              7u

#define IRIS_HFI_COLOR_NV12                 1u
#define IRIS_HFI_COLOR_NV12_UBWC            2u
#define IRIS_HFI_COLOR_P010                 3u
#define IRIS_HFI_COLOR_TP10_UBWC            4u

#define IRIS_HFI_MSG_SYS_INIT_DONE          0x02000003u
#define IRIS_HFI_MSG_SYS_SESSION_INIT_DONE  0x02000005u
#define IRIS_HFI_MSG_EVENT_NOTIFY           0x00021002u
#define IRIS_HFI_MSG_DEC_FRAME_DONE         0x00121001u
#define IRIS_HFI_MSG_ENC_FRAME_DONE         0x00121002u
#define IRIS_HFI_MSG_FLUSH_DONE             0x00121003u
#define IRIS_HFI_MSG_EOS_COMPLETE_DONE      0x00121004u

/* Shared queue memory layout inside a single 1 MiB UC_REGION */
#define IRIS_UC_REGION_BYTES        0x00100000u /* 1 MiB */
#define IRIS_QUEUE_RING_BYTES       0x00010000u /* 64 KiB per queue (16384 DWORDs) */
#define IRIS_SFR_OFFSET             0x000F0000u
#define IRIS_SFR_BYTES              0x00001000u
#define IRIS_IFACEQ_NUMQ            3u
#define IRIS_IFACEQ_DFLT_QHDR       0x0101u

#define IRIS_ELF_PT_LOAD            1u
#define IRIS_ELF_EM_XTENSA          0x5Eu
#define IRIS_MDT_TYPE_MASK          (7u << 24)
#define IRIS_MDT_TYPE_HASH          (2u << 24)

#define IRIS_MAX_SESSIONS           16u
#define IRIS_MAX_EVENTS             32u
#define IRIS_MAX_DMA_ALLOC_BYTES    QCDX_IRIS_MAX_DMA_ALLOC_BYTES

#pragma pack(push, 1)
typedef struct {
    UCHAR  Ident[16];
    USHORT Type;
    USHORT Machine;
    ULONG  Version;
    ULONG  Entry;
    ULONG  PhOff;
    ULONG  ShOff;
    ULONG  Flags;
    USHORT EhSize;
    USHORT PhEntSize;
    USHORT PhNum;
    USHORT ShEntSize;
    USHORT ShNum;
    USHORT ShStrNdx;
} IRIS_ELF32_EHDR;

typedef struct {
    ULONG Type;
    ULONG Offset;
    ULONG VAddr;
    ULONG PAddr;
    ULONG FileSz;
    ULONG MemSz;
    ULONG Flags;
    ULONG Align;
} IRIS_ELF32_PHDR;
#pragma pack(pop)

typedef struct {
    ULONG Status;
    ULONG StartAddr;
    USHORT QueueType;
    USHORT HeaderType;
    ULONG QSize;
    ULONG PktSize;
    ULONG PktDropCnt;
    ULONG RxWm;
    ULONG TxWm;
    ULONG RxReq;
    ULONG TxReq;
    ULONG RxIrqStatus;
    ULONG TxIrqStatus;
    ULONG ReadIdx;
    ULONG WriteIdx;
} IRIS_HFI_QHDR;

typedef struct {
    ULONG Version;
    ULONG Size;
    ULONG Qhdr0Offset;
    ULONG QhdrSize;
    ULONG NumQ;
    ULONG NumActiveQ;
    PVOID DeviceAddr;
    CHAR  Name[256];
    IRIS_HFI_QHDR QHdr[IRIS_IFACEQ_NUMQ];
} IRIS_HFI_QTBL_HDR;

typedef struct {
    ULONG Size;
    ULONG SessionId;
    ULONG HeaderId;
    ULONG Reserved[4];
    ULONG NumPackets;
} IRIS_HFI_HEADER;

typedef struct {
    ULONG Size;
    ULONG Type;
    ULONG Flags;
    ULONG PayloadInfo;
    ULONG Port;
    ULONG PacketId;
    ULONG Reserved[2];
} IRIS_HFI_PACKET;

typedef struct {
    ULONG     Type;
    ULONG     Index;
    ULONGLONG BaseAddress;
    ULONG     AddrOffset;
    ULONG     BufferSize;
    ULONG     DataOffset;
    ULONG     DataSize;
    ULONGLONG Timestamp;
    ULONG     Flags;
    ULONG     ControlFlags;
    ULONG     Reserved[4];
} IRIS_HFI_BUFFER;

C_ASSERT(sizeof(IRIS_HFI_QHDR) == 56u);
C_ASSERT(FIELD_OFFSET(IRIS_HFI_QTBL_HDR, QHdr) == 288u);
C_ASSERT(sizeof(IRIS_HFI_QTBL_HDR) == 456u);
C_ASSERT(sizeof(IRIS_HFI_HEADER) == 32u);
C_ASSERT(sizeof(IRIS_HFI_PACKET) == 32u);
C_ASSERT(sizeof(IRIS_HFI_BUFFER) == 64u);

typedef struct {
    PUCHAR    Cpu;
    ULONGLONG Phys;
    ULONG     Bytes;
} IRIS_DMA_BUF;

typedef struct {
    ULONG Type;
    ULONG Flags;
    ULONG PayloadSize;
    UCHAR Payload[0x204];
} IRIS_SESSION_EVT;

typedef struct {
    BOOLEAN   Active;
    BOOLEAN   Started;
    BOOLEAN   InputStarted;
    BOOLEAN   OutputStarted;
    BOOLEAN   IsEncode;
    BOOLEAN   IntBufsSubmitted;
    BOOLEAN   DpbBufsSubmitted;
    BOOLEAN   InputBufDone;
    BOOLEAN   OutputBufDone;
    BOOLEAN   IntBufReleased;
    BOOLEAN   PscPending;
    BOOLEAN   PscReceived;
    BOOLEAN   SessionErrored;
    BOOLEAN   NeedsReconfig;
    BOOLEAN   ForceIdr;
    ULONG     Ubwc;
    ULONG     Handle;
    ULONG     HfiSessionId;
    ULONG     Codec;
    ULONG     Width;
    ULONG     Height;
    ULONG     PixelFormat;
    ULONG     NumDpbs;
    ULONG     DynamicBufMode;
    ULONG     FpsNum;
    ULONG     FpsDen;
    ULONG     EncProfile;
    ULONG     EncLevel;
    ULONG     EncRcMode;
    ULONG     EncBitrate;
    ULONG     EncIntraPeriod;
    ULONG     FramesSubmitted;
    ULONG     FramesCompleted;
    UCHAR     CurrPicIdx;
    ULONG     PscBitRes;
    ULONG     PscCrop[2];
    ULONG     PscBitDepth;
    ULONG     PscCodedFrames;
    ULONG     PscMinOutCnt;
    ULONG     PscPocType;
    ULONG     PscProfile;
    ULONG     PscLevel;
    ULONG     PscColorInfo;
    ULONG     OutStrideY;
    ULONG     OutScanlineY;
    ULONG     OutAllocPitch;
    ULONG     OutAllocYScanlines;
    ULONG     OutFrameBytes;
    BOOLEAN   OutIsUbwc;
    ULONG     QueuedComvCount;
    ULONG     AllocW;
    ULONG     AllocH;
    uint32_t  IntBufCount;
    uint32_t  IntBufTypes[4];
    uint32_t  IntBufSizes[4];
    IRIS_DMA_BUF IntBufs[4];
    IRIS_DMA_BUF LineBuf;
    IRIS_DMA_BUF NonComvBuf;
    IRIS_DMA_BUF DpbBufs[32];
    IRIS_DMA_BUF RetiredBufs[8];
    ULONG     RetiredCount;
    ULONGLONG DpbAddrs[64];
    ULONG     DpbSizes[64];
    IRIS_DMA_BUF StagingIn;
    IRIS_DMA_BUF StagingOut;
    dx_ved_esc_enc_session_desc_t EncDesc;
    ULONG     SeqHdrSize;
    UCHAR     SeqHdrBytes[0x200];
    ULONG     EvtHead;
    ULONG     EvtTail;
    ULONG     EvtCount;
    IRIS_SESSION_EVT Evts[IRIS_MAX_EVENTS];
    ULONG     PendingFenceSignals;
    ULONG     LastOutFilledLen;
    ULONG     LastOutFilledOffset;
    ULONG     LastFrameType;
    ULONGLONG LastOutputCookie;
    ULONGLONG LastInputCookie;
    ULONGLONG LastTimestamp;
    CHAR      DebugTag[128];
    ULONG     DebugFlag;
} IRIS_SESSION;

typedef struct QCDX_IRIS_STATE {
    KMUTEX    Lock;
    BOOLEAN   LockInit;
    ULONG     State;         /* 0=off, 1=booting, 2=hfi_ready, 3=error */
    ULONG     LastStep;
    NTSTATUS  InitStatus;
    LONG      ScmStatus;
    ULONGLONG ScmResult;
    PUCHAR    VpuRegs;
    PUCHAR    VideoCc;
    PUCHAR    QueueVa;
    ULONGLONG QueuePhys;
    BOOLEAN   PasBooted;
    BOOLEAN   SmmuMapped;
    ULONG     SmmuSlots[2];
    ULONG     SmmuReason;
    ULONG     FwBytes;
    ULONG     FwPhNum;
    ULONG     HeaderId;
    ULONG     PacketId;
    ULONG     HfiInitOk;
    ULONG     HfiMsgCount;
    ULONG     HfiDbgCount;
    ULONG     LastMsgType;
    ULONG     LastMsgFlags;
    CHAR      FwVersion[96];
    CHAR      SfrText[64];
    ULONG     GlobalDbgLevel;
    ULONG     GlobalDbgFlags;
    ULONGLONG TimestampStoreVa;
    ULONG     TimestampStoreSize;
    ULONG     ActiveSessionCount;
    IRIS_SESSION Sessions[IRIS_MAX_SESSIONS];
} QCDX_IRIS_STATE;

static __inline ULONG IrisRd(PUCHAR base, ULONG off) {
    return READ_REGISTER_ULONG((volatile ULONG *)(base + off));
}

static __inline VOID IrisWr(PUCHAR base, ULONG off, ULONG val) {
    WRITE_REGISTER_ULONG((volatile ULONG *)(base + off), val);
    KeMemoryBarrier();
}

static VOID IrisSleepMs(ULONG ms) {
    LARGE_INTEGER delay;
    delay.QuadPart = -(LONGLONG)ms * 10000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &delay);
}

static NTSTATUS IrisPoll(PUCHAR base, ULONG off, ULONG mask, ULONG expect, ULONG timeoutUs) {
    ULONGLONG end = KeQueryInterruptTime() + (ULONGLONG)timeoutUs * 10ULL;
    for (;;) {
        ULONG v = IrisRd(base, off);
        if (v == MAXULONG) return STATUS_IO_DEVICE_ERROR;
        if ((v & mask) == expect) return STATUS_SUCCESS;
        if (KeQueryInterruptTime() >= end) return STATUS_IO_TIMEOUT;
        KeStallExecutionProcessor(10);
    }
}

static NTSTATUS IrisWaitBranch(PUCHAR base, ULONG off, ULONG timeoutUs) {
    ULONGLONG end = KeQueryInterruptTime() + (ULONGLONG)timeoutUs * 10ULL;
    for (;;) {
        ULONG v = IrisRd(base, off);
        if (v == MAXULONG) return STATUS_IO_DEVICE_ERROR;
        if ((v & 1u) && ((v & 2u) || !(v & 0x80000000u) || ((v >> 28) & 7u) == 2u)) {
            return STATUS_SUCCESS;
        }
        if (KeQueryInterruptTime() >= end) return STATUS_IO_TIMEOUT;
        KeStallExecutionProcessor(10);
    }
}

static NTSTATUS IrisSetRcg(PUCHAR cc, ULONG cmdOff, ULONG cfgVal) {
    IrisWr(cc, cmdOff + 4u, cfgVal);
    IrisWr(cc, cmdOff, IrisRd(cc, cmdOff) | 1u);
    return IrisPoll(cc, cmdOff, 1u, 0u, 10000u);
}

static USHORT IrisDbHalf(GPU *g, ULONG off) {
    return (USHORT)(GpuRead(g->Db, off & ~3u) >> ((off & 3u) * 8u));
}

static NTSTATUS IrisVoteRail(GPU *g, PCSTR name, ULONG minLevel) {
    if (!g || !g->Db || !g->Rsc) return STATUS_DEVICE_NOT_READY;
    ULONG addr = 0, aux = 0, len = 0;
    NTSTATUS st = GpuDb(g, name, &addr, &aux, &len);
    if (!NT_SUCCESS(st) || !len || (len & 1u)) return st;
    ULONG idx = MAXULONG;
    for (ULONG i = 0; i < len / 2u; i++) {
        USHORT v = IrisDbHalf(g, aux + i * 2u);
        if (v >= minLevel) {
            idx = i;
            break;
        }
        if (v) idx = i;
    }
    if (idx == MAXULONG) return STATUS_NOT_SUPPORTED;
    return GpuRscWrite(g, addr, idx);
}

static NTSTATUS IrisVoteBcm(GPU *g, PCSTR name, ULONG khz) {
    if (!g || !g->Db || !g->Rsc) return STATUS_DEVICE_NOT_READY;
    ULONG addr = 0, aux = 0, len = 0;
    NTSTATUS st = GpuDb(g, name, &addr, &aux, &len);
    if (!NT_SUCCESS(st) || len < 8u || (aux & 3u) || aux > 0x20000u - 8u) return st;
    ULONG unit = GpuRead(g->Db, aux);
    ULONG width = GpuRead(g->Db, aux + 4u) & 0xFFFFu;
    if (!unit || !width) return STATUS_DEVICE_CONFIGURATION_ERROR;
    ULONGLONG scaled = ((ULONGLONG)khz * width / 4u) * 1000ULL;
    ULONGLONG vote = scaled / unit;
    if (scaled && !vote) vote = 1ULL;
    if (vote > 0x3FFFu) vote = 0x3FFFu;
    ULONG cmd = 0x60000000u | (ULONG)vote;
    return GpuRscWrite(g, addr, cmd);
}

static BOOLEAN IrisCarveoutReserved(ULONGLONG base, ULONGLONG len) {
    PPHYSICAL_MEMORY_RANGE ranges = MmGetPhysicalMemoryRanges();
    if (!ranges) return FALSE;
    BOOLEAN reserved = TRUE;
    for (ULONG i = 0; ranges[i].NumberOfBytes.QuadPart; i++) {
        ULONGLONG rStart = (ULONGLONG)ranges[i].BaseAddress.QuadPart;
        ULONGLONG rEnd = rStart + (ULONGLONG)ranges[i].NumberOfBytes.QuadPart;
        if (rStart < base + len && rEnd > base) {
            reserved = FALSE;
            break;
        }
    }
    ExFreePool(ranges);
    return reserved;
}

static NTSTATUS IrisSmcInvokeRaw(const ULONGLONG request[8], ULONGLONG reg[8], QCDX_IRIS_STATE *s) {
    ULONGLONG id = request[0];
    ULONGLONG cookie = 0;
    const ULONGLONG end = KeQueryInterruptTime() + 30000000ULL; /* 3s */
    ULONG loops = 0;
    for (;;) {
        RtlCopyMemory(reg, request, 8u * sizeof(ULONGLONG));
        reg[0] = id;
        reg[6] = cookie;
        KeMemoryBarrier();
        GpuSmc(reg);
        s->ScmStatus = (LONG)reg[0];
        s->ScmResult = reg[1];
        if ((LONG)reg[0] != 1) return STATUS_SUCCESS;
        loops++;
        if (KeQueryInterruptTime() >= end) return STATUS_IO_TIMEOUT;
        if ((loops & 31u) == 0u) IrisSleepMs(1);
        id = reg[0];
        cookie = reg[6];
    }
}

static NTSTATUS IrisSmcCall(ULONGLONG fn, ULONGLONG arginfo,
                            ULONGLONG a0, ULONGLONG a1, ULONGLONG a2, ULONGLONG a3,
                            QCDX_IRIS_STATE *s) {
    PLATFORM_LOCK_GUARD pilGuard = {0};
    NTSTATUS lockSt = PlatformPilLockAcquire(&pilGuard);
    if (!NT_SUCCESS(lockSt)) return lockSt;

    const ULONGLONG original[8] = { fn, arginfo, a0, a1, a2, a3, 0, 0 };
    ULONGLONG req[8], reg[8];
    NTSTATUS result = STATUS_DEVICE_BUSY;
    RtlCopyMemory(req, original, sizeof(req));

    for (ULONG step = 0; step < 32u; step++) {
        NTSTATUS st = IrisSmcInvokeRaw(req, reg, s);
        if (!NT_SUCCESS(st)) {
            result = st;
            goto out;
        }
        if ((LONG)reg[0] == -12 && req[0] == fn) {
            IrisSleepMs(30);
            continue;
        }
        if (reg[0] != 2ULL && reg[0] != 3ULL) {
            result = (reg[0] == 0ULL && reg[1] == 0ULL) ? STATUS_SUCCESS : STATUS_DEVICE_HARDWARE_ERROR;
            goto out;
        }
        const ULONGLONG queue = reg[1];
        const ULONGLONG ctx = reg[2];
        BOOLEAN wake = (reg[0] == 3ULL);
        if (!wake) {
            const ULONGLONG getReq[8] = { IRIS_SCM_WQ_GET, 0, 0, 0, 0, 0, 0, 0 };
            const ULONGLONG end = KeQueryInterruptTime() + 30000000ULL;
            BOOLEAN ready = FALSE;
            do {
                st = IrisSmcInvokeRaw(getReq, reg, s);
                if (!NT_SUCCESS(st)) break;
                if (reg[0] == 0ULL && reg[1] == queue && (reg[2] == 1ULL || reg[2] == 2ULL)) {
                    ready = TRUE;
                    break;
                }
                IrisSleepMs(1);
            } while (KeQueryInterruptTime() < end);
            if (!ready) {
                result = STATUS_IO_TIMEOUT;
                goto out;
            }
        }
        RtlZeroMemory(req, sizeof(req));
        req[0] = wake ? IRIS_SCM_WQ_ACK : IRIS_SCM_WQ_RESUME;
        req[1] = 1ULL;
        req[2] = ctx;
    }

out:
    PlatformLockRelease(&pilGuard);
    return result;
}

static NTSTATUS IrisMapSmmuStreams(QCDX_IRIS_STATE *s) {
    if (s->SmmuMapped) return STATUS_SUCCESS;

    DECLARE_CONST_UNICODE_STRING(devName, DADA_SMMU_DEVICE_NT_PATH);
    PFILE_OBJECT fileObj = NULL;
    PDEVICE_OBJECT devObj = NULL;
    NTSTATUS st = IoGetDeviceObjectPointer((PUNICODE_STRING)&devName,
                                           FILE_READ_DATA | FILE_WRITE_DATA,
                                           &fileObj, &devObj);
    if (!NT_SUCCESS(st)) {
        return st;
    }

    DADA_SMMU_MAP_REQ req;
    DADA_SMMU_MAP_REPLY rep;
    RtlZeroMemory(&req, sizeof(req));
    RtlZeroMemory(&rep, sizeof(rep));
    req.size = sizeof(req);
    req.version = DADA_SMMU_BROKER_VERSION;
    req.client_tag = 0x33555056u; /* "VPU3" */
    req.count = 2u;
    req.ids[0] = IRIS_SMMU_SID_NON_SECURE;
    req.ids[1] = IRIS_SMMU_SID_PIXEL;
    req.masks[0] = 0u;
    req.masks[1] = 0u;

    KEVENT evt;
    IO_STATUS_BLOCK iosb;
    KeInitializeEvent(&evt, NotificationEvent, FALSE);
    RtlZeroMemory(&iosb, sizeof(iosb));

    PIRP irp = IoBuildDeviceIoControlRequest(DADA_SMMU_MAP_STREAMS_IOCTL,
                                             devObj,
                                             &req, sizeof(req),
                                             &rep, sizeof(rep),
                                             FALSE,
                                             &evt,
                                             &iosb);
    if (!irp) {
        ObDereferenceObject(fileObj);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    st = IoCallDriver(devObj, irp);
    if (st == STATUS_PENDING) {
        KeWaitForSingleObject(&evt, Executive, KernelMode, FALSE, NULL);
        st = iosb.Status;
    }
    ObDereferenceObject(fileObj);

    s->SmmuReason = rep.route_reason;
    s->SmmuSlots[0] = rep.slots[0];
    s->SmmuSlots[1] = rep.slots[1];
    if (NT_SUCCESS(st) && rep.route_reason == DSB_OK) {
        s->SmmuMapped = TRUE;
        return STATUS_SUCCESS;
    }
    return NT_SUCCESS(st) ? STATUS_DEVICE_CONFIGURATION_ERROR : st;
}

static NTSTATUS IrisReadFirmwareFile(const WCHAR *pathStr, PUCHAR *outBuf, ULONG *outBytes) {
    UNICODE_STRING path;
    RtlInitUnicodeString(&path, pathStr);
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, &path, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);

    HANDLE h = NULL;
    IO_STATUS_BLOCK iosb;
    RtlZeroMemory(&iosb, sizeof(iosb));
    NTSTATUS st = ZwCreateFile(&h, FILE_READ_DATA | SYNCHRONIZE, &oa, &iosb, NULL,
                               FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ, FILE_OPEN,
                               FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
    if (!NT_SUCCESS(st)) return st;

    FILE_STANDARD_INFORMATION fsi;
    RtlZeroMemory(&fsi, sizeof(fsi));
    st = ZwQueryInformationFile(h, &iosb, &fsi, sizeof(fsi), FileStandardInformation);
    if (!NT_SUCCESS(st) || fsi.EndOfFile.QuadPart <= 0 ||
        fsi.EndOfFile.QuadPart > (LONGLONG)IRIS_FW_CARVEOUT_SIZE) {
        ZwClose(h);
        return NT_SUCCESS(st) ? STATUS_INVALID_IMAGE_FORMAT : st;
    }

    ULONG len = (ULONG)fsi.EndOfFile.QuadPart;
    PUCHAR buf = ExAllocatePool2(POOL_FLAG_NON_PAGED, len, QCDX_TAG);
    if (!buf) {
        ZwClose(h);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    LARGE_INTEGER off;
    off.QuadPart = 0;
    st = ZwReadFile(h, NULL, NULL, NULL, &iosb, buf, len, &off, NULL);
    ZwClose(h);
    if (!NT_SUCCESS(st) || iosb.Information != len) {
        ExFreePoolWithTag(buf, QCDX_TAG);
        return NT_SUCCESS(st) ? STATUS_END_OF_FILE : st;
    }

    *outBuf = buf;
    *outBytes = len;
    return STATUS_SUCCESS;
}

static NTSTATUS IrisLoadAndAuthFirmware(QCDX_IRIS_STATE *s) {
    if (s->PasBooted) return STATUS_SUCCESS;

    PUCHAR fw = NULL;
    ULONG fwLen = 0;
    NTSTATUS st = IrisReadFirmwareFile(L"\\??\\C:\\Dada\\M3\\firmware\\vpu35_4v.mbn", &fw, &fwLen);
    if (!NT_SUCCESS(st)) {
        st = IrisReadFirmwareFile(L"\\SystemRoot\\System32\\drivers\\vpu35_4v.mbn", &fw, &fwLen);
    }
    if (!NT_SUCCESS(st)) return st;

    s->FwBytes = fwLen;
    if (fwLen < sizeof(IRIS_ELF32_EHDR)) {
        ExFreePoolWithTag(fw, QCDX_TAG);
        return STATUS_INVALID_IMAGE_FORMAT;
    }

    const IRIS_ELF32_EHDR *eh = (const IRIS_ELF32_EHDR *)fw;
    if (eh->Ident[0] != 0x7Fu || eh->Ident[1] != 'E' || eh->Ident[2] != 'L' || eh->Ident[3] != 'F' ||
        eh->Ident[4] != 1u || eh->Machine != IRIS_ELF_EM_XTENSA ||
        eh->PhEntSize != sizeof(IRIS_ELF32_PHDR) || !eh->PhNum || eh->PhNum > 64u ||
        (ULONGLONG)eh->PhOff + (ULONGLONG)eh->PhNum * sizeof(IRIS_ELF32_PHDR) > fwLen) {
        ExFreePoolWithTag(fw, QCDX_TAG);
        return STATUS_INVALID_IMAGE_FORMAT;
    }
    s->FwPhNum = eh->PhNum;

    const IRIS_ELF32_PHDR *ph = (const IRIS_ELF32_PHDR *)(fw + eh->PhOff);
    ULONG hdrSize = ph[0].FileSz;
    ULONG hashOff = 0, hashSize = 0;
    ULONG minPAddr = MAXULONG;
    ULONG maxEnd = 0;
    BOOLEAN hasLoad = FALSE;

    for (ULONG i = 0; i < eh->PhNum; i++) {
        if ((ph[i].Flags & IRIS_MDT_TYPE_MASK) == IRIS_MDT_TYPE_HASH) {
            hashOff = ph[i].Offset;
            hashSize = ph[i].FileSz;
            continue;
        }
        if (ph[i].Type != IRIS_ELF_PT_LOAD || !ph[i].MemSz) continue;
        if (ph[i].FileSz > ph[i].MemSz ||
            (ULONGLONG)ph[i].Offset + ph[i].FileSz > fwLen) {
            ExFreePoolWithTag(fw, QCDX_TAG);
            return STATUS_INVALID_IMAGE_FORMAT;
        }
        if (ph[i].PAddr < minPAddr) minPAddr = ph[i].PAddr;
        if (ph[i].PAddr + ph[i].MemSz > maxEnd) maxEnd = ph[i].PAddr + ph[i].MemSz;
        hasLoad = TRUE;
    }

    if (!hasLoad || !hdrSize || !hashSize || hdrSize > fwLen ||
        (ULONGLONG)hashOff + hashSize > fwLen ||
        maxEnd <= minPAddr || (maxEnd - minPAddr) > IRIS_FW_CARVEOUT_SIZE) {
        ExFreePoolWithTag(fw, QCDX_TAG);
        return STATUS_INVALID_IMAGE_FORMAT;
    }

    ULONG metaBytes = hdrSize + hashSize;
    ULONG metaAlloc = (metaBytes + PAGE_SIZE - 1u) & ~(PAGE_SIZE - 1u);
    PHYSICAL_ADDRESS low = {0}, high = {0}, bound = {0};
    high.QuadPart = 0xFFFFFFFFLL;
    PUCHAR meta = MmAllocateContiguousMemorySpecifyCache(metaAlloc, low, high, bound, MmNonCached);
    if (!meta) {
        ExFreePoolWithTag(fw, QCDX_TAG);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    RtlZeroMemory(meta, metaAlloc);
    RtlCopyMemory(meta, fw, hdrSize);
    RtlCopyMemory(meta + hdrSize, fw + hashOff, hashSize);
    KeMemoryBarrier();

    s->LastStep = 61u;
    ULONGLONG metaPhys = (ULONGLONG)MmGetPhysicalAddress(meta).QuadPart;
    st = IrisSmcCall(IRIS_SCM_PAS_INIT_IMAGE, 0x82ULL, IRIS_PAS_ID, metaPhys, 0ULL, 0ULL, s);
    if (!NT_SUCCESS(st)) {
        MmFreeContiguousMemorySpecifyCache(meta, metaAlloc, MmNonCached);
        ExFreePoolWithTag(fw, QCDX_TAG);
        return st;
    }

    s->LastStep = 62u;
    st = IrisSmcCall(IRIS_SCM_PAS_MEM_SETUP, 0x3ULL, IRIS_PAS_ID,
                     IRIS_FW_CARVEOUT_PHYS, IRIS_FW_CARVEOUT_SIZE, 0ULL, s);
    if (!NT_SUCCESS(st)) {
        MmFreeContiguousMemorySpecifyCache(meta, metaAlloc, MmNonCached);
        ExFreePoolWithTag(fw, QCDX_TAG);
        return st;
    }

    s->LastStep = 63u;
    PHYSICAL_ADDRESS carvePa;
    carvePa.QuadPart = (LONGLONG)IRIS_FW_CARVEOUT_PHYS;
    PUCHAR carveVa = MmMapIoSpaceEx(carvePa, IRIS_FW_CARVEOUT_SIZE,
                                    PAGE_READWRITE | PAGE_WRITECOMBINE);
    if (!carveVa) {
        MmFreeContiguousMemorySpecifyCache(meta, metaAlloc, MmNonCached);
        ExFreePoolWithTag(fw, QCDX_TAG);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    RtlZeroMemory(carveVa, IRIS_FW_CARVEOUT_SIZE);
    for (ULONG i = 0; i < eh->PhNum; i++) {
        if (ph[i].Type != IRIS_ELF_PT_LOAD || !ph[i].MemSz) continue;
        if ((ph[i].Flags & IRIS_MDT_TYPE_MASK) == IRIS_MDT_TYPE_HASH) continue;
        ULONG dstOff = ph[i].PAddr - minPAddr;
        if (ph[i].FileSz) {
            RtlCopyMemory(carveVa + dstOff, fw + ph[i].Offset, ph[i].FileSz);
        }
    }
    KeMemoryBarrier();
    MmUnmapIoSpace(carveVa, IRIS_FW_CARVEOUT_SIZE);
    ExFreePoolWithTag(fw, QCDX_TAG);
    fw = NULL;

    s->LastStep = 64u;
    st = IrisSmcCall(IRIS_SCM_PAS_AUTH_AND_RESET, 0x1ULL, IRIS_PAS_ID, 0ULL, 0ULL, 0ULL, s);
    MmFreeContiguousMemorySpecifyCache(meta, metaAlloc, MmNonCached);
    if (!NT_SUCCESS(st)) return st;

    s->PasBooted = TRUE;

    s->LastStep = 65u;
    /* Configure TZ non-secure video address split [0..0x25800000) secure, [0x25800000..0xE0000000) non-secure. */
    st = IrisSmcCall(IRIS_SCM_MP_VIDEO_VAR, 0x4ULL,
                     IRIS_CP_START, IRIS_CP_SIZE,
                     IRIS_CP_NONPIXEL_START, IRIS_CP_NONPIXEL_SIZE, s);
    return st;
}

static NTSTATUS IrisPowerAndClocksOn(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s) {
    if (!a->Hardware.Gcc) return STATUS_DEVICE_NOT_READY;

    s->LastStep = 20u;
    (VOID)IrisVoteRail(&a->Hardware, "mxc.lvl", 256u);
    (VOID)IrisVoteRail(&a->Hardware, "mmcx.lvl", 256u);
    (VOID)IrisVoteBcm(&a->Hardware, "CN1", 57000u);

    s->LastStep = 30u;
    PUCHAR gcc = a->Hardware.Gcc;
    IrisWr(gcc, GCC_VIDEO_AHB_CBCR, IrisRd(gcc, GCC_VIDEO_AHB_CBCR) | 1u);
    IrisWr(gcc, GCC_VIDEO_XO_CBCR, IrisRd(gcc, GCC_VIDEO_XO_CBCR) | 1u);
    IrisWr(gcc, GCC_VIDEO_AXI1_CBCR, IrisRd(gcc, GCC_VIDEO_AXI1_CBCR) | 1u);
    IrisWr(gcc, GCC_VIDEO_AXI0_CBCR, IrisRd(gcc, GCC_VIDEO_AXI0_CBCR) | 1u);
    KeStallExecutionProcessor(100);

    s->LastStep = 40u;
    if (!s->VideoCc) {
        PHYSICAL_ADDRESS pa;
        pa.QuadPart = (LONGLONG)IRIS_VIDEOCC_PHYS;
        s->VideoCc = MmMapIoSpaceEx(pa, IRIS_VIDEOCC_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
        if (!s->VideoCc) return STATUS_INSUFFICIENT_RESOURCES;
    }
    PUCHAR cc = s->VideoCc;

    IrisWr(cc, VCC_MVS0_DLY_REG, IrisRd(cc, VCC_MVS0_DLY_REG) | 0x03E00000u);
    IrisWr(cc, VCC_MVS0C_DLY_REG, IrisRd(cc, VCC_MVS0C_DLY_REG) | 0x03E00000u);
    IrisWr(cc, VCC_MISC_CFG_REG, IrisRd(cc, VCC_MISC_CFG_REG) | 1u);

    IrisWr(cc, VCC_AHB_CBCR, IrisRd(cc, VCC_AHB_CBCR) | 1u);
    IrisWr(cc, VCC_SLEEP_CBCR, IrisRd(cc, VCC_SLEEP_CBCR) | 1u);
    IrisWr(cc, VCC_XO_CBCR, IrisRd(cc, VCC_XO_CBCR) | 1u);

    s->LastStep = 41u;
    if (!(IrisRd(cc, VCC_PLL0_MODE) & 0x80000000u)) {
        IrisWr(cc, VCC_PLL0_L_VAL, 0x25u);
        IrisWr(cc, VCC_PLL0_ALPHA_VAL, 0x8000u);
        IrisWr(cc, VCC_PLL0_CONFIG_CTL, 0x19660387u);
        IrisWr(cc, VCC_PLL0_CONFIG_CTL_U, 0x098060A0u);
        IrisWr(cc, VCC_PLL0_CONFIG_CTL_U1, 0xB416CB20u);
        IrisWr(cc, VCC_PLL0_USER_CTL, 0x00000000u);
        IrisWr(cc, VCC_PLL0_USER_CTL_U, 0x00000002u);
        IrisWr(cc, VCC_PLL0_OPMODE, 0u);
        IrisWr(cc, VCC_PLL0_MODE, IrisRd(cc, VCC_PLL0_MODE) | 4u);
        IrisWr(cc, VCC_PLL0_OPMODE, 1u);
        NTSTATUS pllSt = IrisPoll(cc, VCC_PLL0_MODE, 0x80000000u, 0x80000000u, 10000u);
        if (!NT_SUCCESS(pllSt)) return pllSt;
        IrisWr(cc, VCC_PLL0_USER_CTL, IrisRd(cc, VCC_PLL0_USER_CTL) | 1u);
        IrisWr(cc, VCC_PLL0_MODE, IrisRd(cc, VCC_PLL0_MODE) | 1u);
    }

    s->LastStep = 42u;
    NTSTATUS st = IrisSetRcg(cc, VCC_AHB_CMD_RCGR, 0x000u);
    if (NT_SUCCESS(st)) st = IrisSetRcg(cc, VCC_XO_CMD_RCGR, 0x000u);
    if (NT_SUCCESS(st)) st = IrisSetRcg(cc, VCC_MVS0_CMD_RCGR, 0x101u);
    if (!NT_SUCCESS(st)) return st;

    s->LastStep = 43u;
    ULONG g = IrisRd(cc, VCC_MVS0C_GDSCR);
    g = (g & ~0x00FFF001u) | (2u << 20) | (2u << 16) | (6u << 12) | (1u << 11);
    IrisWr(cc, VCC_MVS0C_GDSCR, g);
    st = IrisPoll(cc, VCC_MVS0C_CFG_GDSCR, (1u << 16), (1u << 16), 10000u);
    if (!NT_SUCCESS(st)) return st;

    s->LastStep = 44u;
    IrisWr(cc, VCC_MVS0C_FREERUN_CBCR, IrisRd(cc, VCC_MVS0C_FREERUN_CBCR) | 1u);
    IrisWr(cc, VCC_MVS0C_CBCR, IrisRd(cc, VCC_MVS0C_CBCR) | 1u);
    st = IrisWaitBranch(cc, VCC_MVS0C_FREERUN_CBCR, 10000u);
    if (NT_SUCCESS(st)) st = IrisWaitBranch(cc, VCC_MVS0C_CBCR, 10000u);
    if (!NT_SUCCESS(st)) return st;

    s->LastStep = 45u;
    g = IrisRd(cc, VCC_MVS0_GDSCR);
    g = (g & ~0x00FFF001u) | (2u << 20) | (2u << 16) | (6u << 12) | (1u << 11);
    IrisWr(cc, VCC_MVS0_GDSCR, g);
    st = IrisPoll(cc, VCC_MVS0_CFG_GDSCR, (1u << 16), (1u << 16), 10000u);
    if (!NT_SUCCESS(st)) return st;

    s->LastStep = 46u;
    IrisWr(cc, VCC_MVS0_FREERUN_MEM, IrisRd(cc, VCC_MVS0_FREERUN_MEM) & ~(1u << 3));
    IrisWr(cc, VCC_MVS0_FREERUN_CBCR, IrisRd(cc, VCC_MVS0_FREERUN_CBCR) | 1u);
    IrisWr(cc, VCC_MVS0_CBCR, IrisRd(cc, VCC_MVS0_CBCR) | 1u);
    st = IrisWaitBranch(cc, VCC_MVS0_FREERUN_CBCR, 10000u);
    if (NT_SUCCESS(st)) st = IrisWaitBranch(cc, VCC_MVS0_CBCR, 10000u);
    return st;
}

static NTSTATUS IrisDmaAlloc32(ULONG bytes, IRIS_DMA_BUF *out) {
    if (!out || !bytes || bytes > IRIS_MAX_DMA_ALLOC_BYTES) {
        return STATUS_INVALID_PARAMETER;
    }
    ULONG aligned = (bytes + PAGE_SIZE - 1u) & ~(PAGE_SIZE - 1u);
    if (aligned < bytes || aligned > IRIS_MAX_DMA_ALLOC_BYTES) {
        return STATUS_INVALID_PARAMETER;
    }
    PHYSICAL_ADDRESS low = {0}, high = {0}, bound = {0};
    low.QuadPart = (LONGLONG)IRIS_DMA_WINDOW_BASE;
    high.QuadPart = (LONGLONG)(IRIS_DMA_WINDOW_END - 1ULL);
    PUCHAR cpu = MmAllocateContiguousMemorySpecifyCache(aligned, low, high, bound, MmWriteCombined);
    if (!cpu) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    ULONGLONG phys = (ULONGLONG)MmGetPhysicalAddress(cpu).QuadPart;
    if (!QcdxIrisDmaWindowValidPure(phys, aligned)) {
        MmFreeContiguousMemorySpecifyCache(cpu, aligned, MmWriteCombined);
        return STATUS_INVALID_ADDRESS;
    }
    RtlZeroMemory(cpu, aligned);
    KeMemoryBarrier();
    out->Cpu = cpu;
    out->Phys = phys;
    out->Bytes = aligned;
    return STATUS_SUCCESS;
}

static VOID IrisDmaFree32(IRIS_DMA_BUF *buf) {
    if (!buf) return;
    if (buf->Cpu && buf->Bytes) {
        MmFreeContiguousMemorySpecifyCache(buf->Cpu, buf->Bytes, MmWriteCombined);
    }
    RtlZeroMemory(buf, sizeof(*buf));
}

static NTSTATUS IrisEnsureStagingBuf(IRIS_DMA_BUF *buf, ULONG minBytes) {
    if (buf->Cpu && buf->Bytes >= minBytes) {
        return STATUS_SUCCESS;
    }
    IrisDmaFree32(buf);
    return IrisDmaAlloc32(minBytes, buf);
}

static NTSTATUS IrisInitQueues(QCDX_IRIS_STATE *s) {
    if (!s->QueueVa) {
        PHYSICAL_ADDRESS low, high, bound;
        low.QuadPart = (LONGLONG)IRIS_DMA_WINDOW_BASE;
        high.QuadPart = (LONGLONG)(IRIS_DMA_WINDOW_END - 1ULL);
        bound.QuadPart = 0LL;
        s->QueueVa = MmAllocateContiguousMemorySpecifyCache(
            IRIS_UC_REGION_BYTES, low, high, bound, MmWriteCombined);
        if (!s->QueueVa) return STATUS_INSUFFICIENT_RESOURCES;
        s->QueuePhys = (ULONGLONG)MmGetPhysicalAddress(s->QueueVa).QuadPart;
        if (s->QueuePhys < IRIS_DMA_WINDOW_BASE || s->QueuePhys + IRIS_UC_REGION_BYTES > IRIS_DMA_WINDOW_END) {
            MmFreeContiguousMemorySpecifyCache(s->QueueVa, IRIS_UC_REGION_BYTES, MmWriteCombined);
            s->QueueVa = NULL;
            s->QueuePhys = 0ULL;
            return STATUS_INVALID_ADDRESS;
        }
    }

    RtlZeroMemory(s->QueueVa, IRIS_UC_REGION_BYTES);
    IRIS_HFI_QTBL_HDR *tbl = (IRIS_HFI_QTBL_HDR *)s->QueueVa;
    tbl->Version = 0u;
    tbl->Size = sizeof(IRIS_HFI_QTBL_HDR);
    tbl->Qhdr0Offset = FIELD_OFFSET(IRIS_HFI_QTBL_HDR, QHdr);
    tbl->QhdrSize = sizeof(IRIS_HFI_QHDR);
    tbl->NumQ = IRIS_IFACEQ_NUMQ;
    tbl->NumActiveQ = IRIS_IFACEQ_NUMQ;
    tbl->DeviceAddr = (PVOID)s;
    RtlCopyMemory(tbl->Name, "iris-hfi-queues", 16u);

    for (ULONG q = 0; q < IRIS_IFACEQ_NUMQ; q++) {
        ULONG ringOff = (ULONG)sizeof(IRIS_HFI_QTBL_HDR) + q * IRIS_QUEUE_RING_BYTES;
        IRIS_HFI_QHDR *qh = &tbl->QHdr[q];
        qh->Status = 1u;
        qh->StartAddr = (ULONG)(s->QueuePhys + ringOff);
        qh->QueueType = (USHORT)q;
        qh->HeaderType = IRIS_IFACEQ_DFLT_QHDR;
        qh->QSize = IRIS_QUEUE_RING_BYTES / sizeof(ULONG);
        qh->PktSize = 0u;
        qh->RxWm = 1u;
        qh->TxWm = 1u;
        qh->RxReq = (q == 2u) ? 0u : 1u;
        qh->TxReq = 0u;
        qh->ReadIdx = 0u;
        qh->WriteIdx = 0u;
    }

    *(volatile ULONG *)(s->QueueVa + IRIS_SFR_OFFSET) = IRIS_SFR_BYTES;
    KeMemoryBarrier();
    return STATUS_SUCCESS;
}

static NTSTATUS IrisQueueWrite(QCDX_IRIS_STATE *s, const VOID *pkt, ULONG pktSize) {
    if (!s->QueueVa || !pkt || !pktSize || (pktSize & 3u) || pktSize >= IRIS_QUEUE_RING_BYTES) {
        return STATUS_INVALID_PARAMETER;
    }
    IRIS_HFI_QTBL_HDR *tbl = (IRIS_HFI_QTBL_HDR *)s->QueueVa;
    volatile IRIS_HFI_QHDR *qh = &tbl->QHdr[0];
    PUCHAR ring = s->QueueVa + sizeof(IRIS_HFI_QTBL_HDR);

    ULONG wBytes = qh->WriteIdx * 4u;
    ULONG rBytes = qh->ReadIdx * 4u;
    if (wBytes >= IRIS_QUEUE_RING_BYTES || rBytes >= IRIS_QUEUE_RING_BYTES) {
        return STATUS_DEVICE_DATA_ERROR;
    }
    ULONG avail = (wBytes < rBytes) ? (rBytes - wBytes) : (IRIS_QUEUE_RING_BYTES - (wBytes - rBytes));
    if (avail <= pktSize) return STATUS_INSUFFICIENT_RESOURCES;

    qh->TxReq = 0u;
    ULONG nextW = wBytes + pktSize;
    if (nextW < IRIS_QUEUE_RING_BYTES) {
        RtlCopyMemory(ring + wBytes, pkt, pktSize);
    } else {
        ULONG tail = IRIS_QUEUE_RING_BYTES - wBytes;
        RtlCopyMemory(ring + wBytes, pkt, tail);
        if (pktSize > tail) {
            RtlCopyMemory(ring, (const UCHAR *)pkt + tail, pktSize - tail);
        }
        nextW = pktSize - tail;
    }
    KeMemoryBarrier();
    qh->WriteIdx = nextW / 4u;
    KeMemoryBarrier();
    IrisWr(s->VpuRegs, IRIS_CPU_IC_SOFTINT, 1u);
    return STATUS_SUCCESS;
}

static BOOLEAN IrisQueueRead(QCDX_IRIS_STATE *s, ULONG qIdx, VOID *outBuf, ULONG outCap, ULONG *outSize) {
    if (!s->QueueVa || qIdx >= IRIS_IFACEQ_NUMQ || !outBuf || outCap < 32u) return FALSE;
    IRIS_HFI_QTBL_HDR *tbl = (IRIS_HFI_QTBL_HDR *)s->QueueVa;
    volatile IRIS_HFI_QHDR *qh = &tbl->QHdr[qIdx];
    PUCHAR ring = s->QueueVa + sizeof(IRIS_HFI_QTBL_HDR) + qIdx * IRIS_QUEUE_RING_BYTES;

    KeMemoryBarrier();
    ULONG wBytes = qh->WriteIdx * 4u;
    ULONG rBytes = qh->ReadIdx * 4u;
    if (rBytes == wBytes || rBytes >= IRIS_QUEUE_RING_BYTES || wBytes >= IRIS_QUEUE_RING_BYTES) {
        if (qIdx == 1u) qh->RxReq = 1u;
        KeMemoryBarrier();
        return FALSE;
    }

    ULONG pktSize = *(volatile ULONG *)(ring + rBytes);
    if (!pktSize || pktSize > IRIS_QUEUE_RING_BYTES || (pktSize & 3u)) {
        qh->ReadIdx = wBytes / 4u;
        KeMemoryBarrier();
        return FALSE;
    }

    ULONG copyBytes = (pktSize <= outCap) ? pktSize : outCap;
    ULONG nextR = rBytes + pktSize;
    if (rBytes + copyBytes <= IRIS_QUEUE_RING_BYTES) {
        RtlCopyMemory(outBuf, ring + rBytes, copyBytes);
    } else {
        ULONG tail = IRIS_QUEUE_RING_BYTES - rBytes;
        RtlCopyMemory(outBuf, ring + rBytes, tail);
        RtlCopyMemory((UCHAR *)outBuf + tail, ring, copyBytes - tail);
    }
    if (nextR >= IRIS_QUEUE_RING_BYTES) nextR -= IRIS_QUEUE_RING_BYTES;

    if (qIdx == 1u) qh->RxReq = 1u;
    qh->ReadIdx = nextR / 4u;
    KeMemoryBarrier();
    if (outSize) *outSize = pktSize;
    return TRUE;
}

static VOID IrisAppendPkt(IRIS_HFI_HEADER *hdr, ULONG type, ULONG flags,
                          ULONG payloadInfo, ULONG port, ULONG *pktId,
                          const VOID *payload, ULONG payloadBytes) {
    IRIS_HFI_PACKET *pkt = (IRIS_HFI_PACKET *)((UCHAR *)hdr + hdr->Size);
    ULONG total = (ULONG)sizeof(IRIS_HFI_PACKET) + payloadBytes;
    RtlZeroMemory(pkt, total);
    pkt->Size = total;
    pkt->Type = type;
    pkt->Flags = flags;
    pkt->PayloadInfo = payloadInfo;
    pkt->Port = port;
    pkt->PacketId = (*pktId)++;
    if (payload && payloadBytes) {
        RtlCopyMemory((UCHAR *)pkt + sizeof(IRIS_HFI_PACKET), payload, payloadBytes);
    }
    hdr->NumPackets++;
    hdr->Size += total;
}

static VOID IrisCaptureSfr(QCDX_IRIS_STATE *s) {
    if (!s->QueueVa) return;
    const CHAR *src = (const CHAR *)(s->QueueVa + IRIS_SFR_OFFSET + 4u);
    RtlZeroMemory(s->SfrText, sizeof(s->SfrText));
    for (ULONG i = 0; i < sizeof(s->SfrText) - 1u; i++) {
        CHAR c = src[i];
        if (!c) break;
        s->SfrText[i] = (c >= 0x20 && c < 0x7F) ? c : ' ';
    }
}

static VOID IrisSessionPushEvent(IRIS_SESSION *sess, ULONG evtType, ULONG flags,
                                 const VOID *payload, ULONG payloadBytes) {
    if (!sess || !sess->Active) return;
    if (sess->EvtCount >= IRIS_MAX_EVENTS) {
        /* Overwrite oldest event to stay bounded */
        sess->EvtHead = (sess->EvtHead + 1u) % IRIS_MAX_EVENTS;
        sess->EvtCount--;
    }
    IRIS_SESSION_EVT *e = &sess->Evts[sess->EvtTail];
    RtlZeroMemory(e, sizeof(*e));
    e->Type = evtType;
    e->Flags = flags;
    ULONG copyLen = (payloadBytes <= sizeof(e->Payload)) ? payloadBytes : (ULONG)sizeof(e->Payload);
    e->PayloadSize = copyLen;
    if (payload && copyLen) {
        RtlCopyMemory(e->Payload, payload, copyLen);
    }
    sess->EvtTail = (sess->EvtTail + 1u) % IRIS_MAX_EVENTS;
    sess->EvtCount++;
}

static IRIS_SESSION *IrisLookupSession(QCDX_IRIS_STATE *s, uint64_t handle) {
    if (!s || handle == 0ULL || handle > IRIS_MAX_SESSIONS) return NULL;
    IRIS_SESSION *sess = &s->Sessions[handle - 1ULL];
    return sess->Active ? sess : NULL;
}

static NTSTATUS IrisDrainMessages(QCDX_IRIS_STATE *s, ULONG expectSessionId,
                                  ULONG expectType, ULONG expectPacketId,
                                  ULONG timeoutMs, BOOLEAN *gotOk, IRIS_SESSION *outSess) {
    UCHAR pktBuf[1024];
    ULONGLONG end = KeQueryInterruptTime() + (ULONGLONG)timeoutMs * 10000ULL;
    if (gotOk) *gotOk = FALSE;

    do {
        if (s->VpuRegs) {
            ULONG intr = IrisRd(s->VpuRegs, IRIS_WRAPPER_INTR_STATUS);
            if (intr & (0xCu | 0x40000000u)) {
                IrisWr(s->VpuRegs, IRIS_CPU_CS_A2HSOFTINTCLR, 1u);
            }
        }

        ULONG dbgSize = 0;
        while (IrisQueueRead(s, 2u, pktBuf, sizeof(pktBuf), &dbgSize)) {
            s->HfiDbgCount++;
        }

        ULONG msgSize = 0;
        while (IrisQueueRead(s, 1u, pktBuf, sizeof(pktBuf), &msgSize)) {
            s->HfiMsgCount++;
            if (msgSize < sizeof(IRIS_HFI_HEADER)) continue;
            const IRIS_HFI_HEADER *hdr = (const IRIS_HFI_HEADER *)pktBuf;
            ULONG off = (ULONG)sizeof(IRIS_HFI_HEADER);
            ULONG lim = (msgSize < sizeof(pktBuf)) ? msgSize : (ULONG)sizeof(pktBuf);
            IRIS_SESSION *pktSess = IrisLookupSession(s, hdr->SessionId);
            BOOLEAN sessMatch = (hdr->SessionId == expectSessionId) ||
                                (expectType == IRIS_HFI_CMD_OPEN && hdr->SessionId == 0u);
            BOOLEAN sawPsc = FALSE;
            BOOLEAN sawSessErr = FALSE;
            BOOLEAN sawMatch = FALSE;
            NTSTATUS matchSt = STATUS_SUCCESS;

            for (ULONG i = 0; i < hdr->NumPackets && off + sizeof(IRIS_HFI_PACKET) <= lim; i++) {
                const IRIS_HFI_PACKET *p = (const IRIS_HFI_PACKET *)(pktBuf + off);
                if (p->Size < sizeof(IRIS_HFI_PACKET) || off + p->Size > lim) break;
                const UCHAR *pl = (const UCHAR *)p + sizeof(IRIS_HFI_PACKET);
                ULONG plBytes = p->Size - (ULONG)sizeof(IRIS_HFI_PACKET);
                s->LastMsgType = p->Type;
                s->LastMsgFlags = p->Flags;
                if (p->Flags & IRIS_HFI_FW_SYSTEM_ERROR) {
                    s->State = 3u;
                    IrisCaptureSfr(s);
                    if (pktSess) {
                        IrisSessionPushEvent(pktSess, DX_VED_EVT_FATAL_ERROR, p->Flags, NULL, 0u);
                    }
                    return STATUS_DEVICE_HARDWARE_ERROR;
                }
                if (p->Type == IRIS_HFI_PROP_IMAGE_VERSION && plBytes > 0u) {
                    ULONG vlen = plBytes;
                    if (vlen > sizeof(s->FwVersion) - 1u) vlen = sizeof(s->FwVersion) - 1u;
                    RtlZeroMemory(s->FwVersion, sizeof(s->FwVersion));
                    for (ULONG k = 0; k < vlen; k++) {
                        UCHAR ch = pl[k];
                        s->FwVersion[k] = (ch >= 0x20u && ch < 0x7Fu) ? (CHAR)ch : ' ';
                    }
                    while (vlen > 0u && s->FwVersion[vlen - 1u] == ' ') {
                        s->FwVersion[--vlen] = '\0';
                    }
                }
                if (pktSess && plBytes >= 4u && !(p->Flags & IRIS_HFI_FW_INFORMATION)) {
                    ULONG v0 = 0u;
                    RtlCopyMemory(&v0, pl, sizeof(v0));
                    switch (p->Type) {
                    case IRIS_HFI_PROP_BITSTREAM_RESOLUTION:
                        pktSess->PscBitRes = v0;
                        break;
                    case IRIS_HFI_PROP_CROP_OFFSETS:
                        if (plBytes >= 8u) {
                            RtlCopyMemory(pktSess->PscCrop, pl, sizeof(pktSess->PscCrop));
                        }
                        break;
                    case IRIS_HFI_PROP_LUMA_CHROMA_BIT_DEPTH:
                        pktSess->PscBitDepth = v0;
                        break;
                    case IRIS_HFI_PROP_CODED_FRAMES:
                        pktSess->PscCodedFrames = v0;
                        break;
                    case IRIS_HFI_PROP_BUFFER_FW_MIN_OUTPUT_COUNT:
                        pktSess->PscMinOutCnt = v0;
                        break;
                    case IRIS_HFI_PROP_PIC_ORDER_CNT_TYPE:
                        pktSess->PscPocType = v0;
                        break;
                    case IRIS_HFI_PROP_PROFILE:
                        pktSess->PscProfile = v0;
                        break;
                    case IRIS_HFI_PROP_LEVEL:
                        pktSess->PscLevel = v0;
                        break;
                    case IRIS_HFI_PROP_SIGNAL_COLOR_INFO:
                        pktSess->PscColorInfo = v0;
                        break;
                    default:
                        break;
                    }
                }
                if (p->Type == IRIS_HFI_CMD_BUFFER &&
                    plBytes >= sizeof(IRIS_HFI_BUFFER) &&
                    pktSess) {
                    const IRIS_HFI_BUFFER *hb = (const IRIS_HFI_BUFFER *)pl;
                    if (hb->Flags & IRIS_HFI_BUF_FLAG_RELEASE) {
                        pktSess->IntBufReleased = TRUE;
                    } else {
                        BOOLEAN isOutBuf = pktSess->IsEncode
                                           ? (hb->Type == IRIS_HFI_BUF_BIN)
                                           : (hb->Type == IRIS_HFI_BUF_RAW);
                        BOOLEAN isInBuf  = pktSess->IsEncode
                                           ? (hb->Type == IRIS_HFI_BUF_RAW)
                                           : (hb->Type == IRIS_HFI_BUF_BIN);
                        if (isInBuf) {
                            pktSess->InputBufDone = TRUE;
                        }
                        if (isOutBuf) {
                            pktSess->LastOutFilledLen = hb->DataSize;
                            pktSess->LastOutFilledOffset = hb->DataOffset;
                            pktSess->LastTimestamp = hb->Timestamp;
                            pktSess->OutputBufDone = TRUE;
                        }
                    }
                }
                if (p->Type == IRIS_HFI_CMD_SETTINGS_CHANGE && pktSess) {
                    pktSess->PscPending = TRUE;
                    pktSess->PscReceived = TRUE;
                    if (hdr->SessionId == expectSessionId) {
                        sawPsc = TRUE;
                    }
                }
                if (outSess && hdr->SessionId == expectSessionId &&
                    (p->Type == IRIS_HFI_CMD_DRAIN || p->Type == IRIS_HFI_MSG_EOS_COMPLETE_DONE)) {
                    IrisSessionPushEvent(outSess, DX_VED_EVT_EOS_COMPLETE, 0u, NULL, 0u);
                }
                if (outSess && hdr->SessionId == expectSessionId &&
                    p->Type == IRIS_HFI_MSG_FLUSH_DONE) {
                    IrisSessionPushEvent(outSess, DX_VED_EVT_FLUSH_DONE, 0u, NULL, 0u);
                }
                if (expectType != 0u && sessMatch && (p->Flags & IRIS_HFI_FW_SESSION_ERROR)) {
                    sawSessErr = TRUE;
                }
                if (expectType != 0u && expectType != IRIS_HFI_CMD_BUFFER &&
                    expectType != IRIS_HFI_CMD_SETTINGS_CHANGE &&
                    p->Type == expectType && sessMatch &&
                    (expectPacketId == 0u || p->PacketId == expectPacketId)) {
                    sawMatch = TRUE;
                    if (expectType == IRIS_HFI_CMD_INIT || expectType == IRIS_HFI_CMD_OPEN) {
                        if (p->Flags & IRIS_HFI_FW_SUCCESS) {
                            if (expectType == IRIS_HFI_CMD_INIT) s->HfiInitOk = 1u;
                            matchSt = STATUS_SUCCESS;
                        } else {
                            matchSt = STATUS_UNSUCCESSFUL;
                        }
                    } else {
                        matchSt = STATUS_SUCCESS;
                    }
                }
                off += p->Size;
            }

            if (sawSessErr) {
                if (pktSess) pktSess->SessionErrored = TRUE;
                return STATUS_UNSUCCESSFUL;
            }
            if (expectType == IRIS_HFI_CMD_SETTINGS_CHANGE && sawPsc) {
                if (gotOk) *gotOk = TRUE;
                return STATUS_SUCCESS;
            }
            if (expectType == IRIS_HFI_CMD_BUFFER && expectPacketId != 0u &&
                sessMatch && outSess && outSess->IntBufReleased) {
                if (gotOk) *gotOk = TRUE;
                return STATUS_SUCCESS;
            }
            if (expectType == IRIS_HFI_CMD_BUFFER && expectPacketId == 0u &&
                sessMatch && outSess && outSess->OutputBufDone) {
                if (gotOk) *gotOk = TRUE;
                return STATUS_SUCCESS;
            }
            if (expectType == IRIS_HFI_CMD_BUFFER && sawPsc) {
                return STATUS_MORE_PROCESSING_REQUIRED;
            }
            if (sawMatch) {
                if (NT_SUCCESS(matchSt) && gotOk) *gotOk = TRUE;
                return matchSt;
            }
        }
        if (timeoutMs == 0u) break;
        IrisSleepMs(1);
    } while (KeQueryInterruptTime() < end);

    if (expectType == 0u) {
        if (gotOk) *gotOk = TRUE;
        return STATUS_SUCCESS;
    }
    IrisCaptureSfr(s);
    return STATUS_IO_TIMEOUT;
}

static VOID IrisShutdownLocked(QCDX_IRIS_STATE *s);

static NTSTATUS IrisBootLocked(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s) {
    if (s->State == 2u) {
        if (s->VpuRegs) {
            ULONG stReg = IrisRd(s->VpuRegs, IRIS_CTRL_STATUS);
            if ((stReg & 0xFEu) == 0u && (stReg & 1u) != 0u) {
                return STATUS_SUCCESS;
            }
            s->State = 3u;
        } else {
            return STATUS_SUCCESS;
        }
    }
    if (s->State == 3u) {
        IrisShutdownLocked(s);
    }
    s->State = 1u;
    s->LastStep = 10u;
    s->InitStatus = STATUS_PENDING;
    s->HfiInitOk = 0u;
    s->HfiMsgCount = 0u;
    s->HfiDbgCount = 0u;
    RtlZeroMemory(s->FwVersion, sizeof(s->FwVersion));
    RtlZeroMemory(s->SfrText, sizeof(s->SfrText));

    if (!IrisCarveoutReserved(IRIS_FW_CARVEOUT_PHYS, IRIS_FW_CARVEOUT_SIZE)) {
        s->InitStatus = STATUS_DEVICE_CONFIGURATION_ERROR;
        s->State = 3u;
        return s->InitStatus;
    }

    NTSTATUS st = IrisPowerAndClocksOn(a, s);
    if (!NT_SUCCESS(st)) {
        s->InitStatus = st;
        s->State = 3u;
        return st;
    }

    s->LastStep = 50u;
    st = IrisMapSmmuStreams(s);
    if (!NT_SUCCESS(st)) {
        s->InitStatus = st;
        s->State = 3u;
        return st;
    }

    s->LastStep = 60u;
    st = IrisLoadAndAuthFirmware(s);
    if (!NT_SUCCESS(st)) {
        s->InitStatus = st;
        s->State = 3u;
        return st;
    }

    s->LastStep = 70u;
    st = IrisInitQueues(s);
    if (!NT_SUCCESS(st)) {
        s->InitStatus = st;
        s->State = 3u;
        return st;
    }

    s->LastStep = 80u;
    if (!s->VpuRegs) {
        PHYSICAL_ADDRESS pa;
        pa.QuadPart = (LONGLONG)IRIS_VPU_PHYS;
        s->VpuRegs = MmMapIoSpaceEx(pa, IRIS_VPU_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
        if (!s->VpuRegs) {
            s->InitStatus = STATUS_INSUFFICIENT_RESOURCES;
            s->State = 3u;
            return s->InitStatus;
        }
    }

    IrisWr(s->VpuRegs, IRIS_WRAPPER_CORE_CLK_CFG, 0u);
    IrisWr(s->VpuRegs, IRIS_WRAPPER_INTR_MASK, IrisRd(s->VpuRegs, IRIS_WRAPPER_INTR_MASK) & ~0xCu);

    IrisWr(s->VpuRegs, IRIS_UC_REGION_ADDR, (ULONG)s->QueuePhys);
    IrisWr(s->VpuRegs, IRIS_UC_REGION_SIZE, IRIS_UC_REGION_BYTES);
    IrisWr(s->VpuRegs, IRIS_QTBL_ADDR, (ULONG)s->QueuePhys);
    IrisWr(s->VpuRegs, IRIS_QTBL_INFO, 1u);
    IrisWr(s->VpuRegs, IRIS_SFR_ADDR, (ULONG)(s->QueuePhys + IRIS_SFR_OFFSET) + IRIS_HFI_VIDEO_ARCH_LX);
    IrisWr(s->VpuRegs, IRIS_WRAPPER_SPARE_0, 1u);

    s->LastStep = 81u;
    IrisWr(s->VpuRegs, IRIS_CTRL_INIT, 1u);
    IrisWr(s->VpuRegs, IRIS_CPU_CS_SCIACMDARG3, 1u);

    ULONG ctrlSt = 0u;
    for (ULONG tries = 0; tries < 2000u; tries++) {
        ctrlSt = IrisRd(s->VpuRegs, IRIS_CTRL_STATUS);
        if (ctrlSt != 0u) break;
        KeStallExecutionProcessor(100);
    }
    if (!ctrlSt || (ctrlSt & 0xFEu) != 0u) {
        IrisCaptureSfr(s);
        s->InitStatus = ctrlSt ? STATUS_DEVICE_HARDWARE_ERROR : STATUS_IO_TIMEOUT;
        s->State = 3u;
        return s->InitStatus;
    }

    IrisWr(s->VpuRegs, IRIS_CPU_CS_H2XSOFTINTEN, 1u);
    IrisWr(s->VpuRegs, IRIS_CPU_CS_X2RPMH, 0u);

    s->LastStep = 90u;
    UCHAR cmdBuf[512];
    RtlZeroMemory(cmdBuf, sizeof(cmdBuf));
    IRIS_HFI_HEADER *hdr = (IRIS_HFI_HEADER *)cmdBuf;
    hdr->Size = sizeof(IRIS_HFI_HEADER);
    hdr->SessionId = 0u;
    hdr->HeaderId = s->HeaderId++;
    hdr->NumPackets = 0u;

    ULONG vArch = IRIS_HFI_VIDEO_ARCH_LX;
    ULONG vMaxCh = 8u;
    ULONG vMal = 32u;
    ULONG vHbb = 16u;
    ULONG vSwzl1 = 0u;
    ULONG vSwzl2 = 1u;
    ULONG vSwzl3 = 1u;
    ULONG vSpread = 1u;

    IrisAppendPkt(hdr, IRIS_HFI_CMD_INIT,
                  IRIS_HFI_HOST_RESPONSE_REQUIRED | IRIS_HFI_HOST_INTR_REQUIRED | IRIS_HFI_HOST_NON_DISCARDABLE,
                  IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_NONE, &s->PacketId, &vArch, sizeof(vArch));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_UBWC_MAX_CHANNELS, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_NONE, &s->PacketId, &vMaxCh, sizeof(vMaxCh));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_UBWC_MAL_LENGTH, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_NONE, &s->PacketId, &vMal, sizeof(vMal));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_UBWC_HBB, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_NONE, &s->PacketId, &vHbb, sizeof(vHbb));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_UBWC_SWZL_LVL1, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_NONE, &s->PacketId, &vSwzl1, sizeof(vSwzl1));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_UBWC_SWZL_LVL2, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_NONE, &s->PacketId, &vSwzl2, sizeof(vSwzl2));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_UBWC_SWZL_LVL3, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_NONE, &s->PacketId, &vSwzl3, sizeof(vSwzl3));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_UBWC_BANK_SPREAD, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_NONE, &s->PacketId, &vSpread, sizeof(vSpread));

    st = IrisQueueWrite(s, hdr, hdr->Size);
    if (!NT_SUCCESS(st)) {
        s->InitStatus = st;
        s->State = 3u;
        return st;
    }

    s->LastStep = 91u;
    BOOLEAN ok = FALSE;
    st = IrisDrainMessages(s, 0u, IRIS_HFI_CMD_INIT, 0u, 500u, &ok, NULL);
    if (!NT_SUCCESS(st) || !ok) {
        s->InitStatus = NT_SUCCESS(st) ? STATUS_UNSUCCESSFUL : st;
        s->State = 3u;
        return s->InitStatus;
    }

    s->LastStep = 95u;
    RtlZeroMemory(cmdBuf, sizeof(cmdBuf));
    hdr->Size = sizeof(IRIS_HFI_HEADER);
    hdr->SessionId = 0u;
    hdr->HeaderId = s->HeaderId++;
    hdr->NumPackets = 0u;
    IrisAppendPkt(hdr, IRIS_HFI_PROP_IMAGE_VERSION,
                  IRIS_HFI_HOST_RESPONSE_REQUIRED | IRIS_HFI_HOST_INTR_REQUIRED | IRIS_HFI_HOST_GET_PROPERTY,
                  IRIS_HFI_PAYLOAD_NONE, IRIS_HFI_PORT_NONE, &s->PacketId, NULL, 0u);
    if (NT_SUCCESS(IrisQueueWrite(s, hdr, hdr->Size))) {
        (VOID)IrisDrainMessages(s, 0u, IRIS_HFI_PROP_IMAGE_VERSION, 0u, 300u, &ok, NULL);
    }

    s->LastStep = 99u;
    s->InitStatus = STATUS_SUCCESS;
    s->State = 2u;
    return STATUS_SUCCESS;
}

static ULONG IrisMapVedCodecToHfi(ULONG vedCodec, BOOLEAN isEncode) {
    if (isEncode) {
        switch (vedCodec) {
        case DX_VED_CODEC_H264:      return IRIS_HFI_CODEC_ENC_H264;
        case DX_VED_CODEC_HEVC_8BIT:
        case DX_VED_CODEC_HEVC_10BIT:return IRIS_HFI_CODEC_ENC_HEVC;
        default:                     return 0u;
        }
    }
    switch (vedCodec) {
    case DX_VED_CODEC_H264:      return IRIS_HFI_CODEC_DEC_H264;
    case DX_VED_CODEC_HEVC_8BIT:
    case DX_VED_CODEC_HEVC_10BIT:return IRIS_HFI_CODEC_DEC_HEVC;
    case DX_VED_CODEC_VP8:       return IRIS_HFI_CODEC_DEC_VP8;
    case DX_VED_CODEC_VP9_8BIT:
    case DX_VED_CODEC_VP9_10BIT: return IRIS_HFI_CODEC_DEC_VP9;
    case DX_VED_CODEC_AV1:       return IRIS_HFI_CODEC_DEC_AV1;
    default:                     return 0u;
    }
}

static ULONG IrisPortForIntBufType(ULONG bufType) {
    switch (bufType) {
    case IRIS_HFI_BUF_SCRATCH:   /* HFI_BUFFER_BIN */
    case IRIS_HFI_BUF_LINE:      /* HFI_BUFFER_LINE */
    case IRIS_HFI_BUF_SCRATCH_1: /* HFI_BUFFER_COMV */
    case IRIS_HFI_BUF_PERSIST_1: /* HFI_BUFFER_NON_COMV */
        return IRIS_HFI_PORT_BITSTREAM;
    case IRIS_HFI_BUF_DPB:
    case IRIS_HFI_BUF_RAW:
    case IRIS_HFI_BUF_SCRATCH_2: /* HFI_BUFFER_VPSS */
        return IRIS_HFI_PORT_RAW;
    case IRIS_HFI_BUF_PERSIST:
    case IRIS_HFI_BUF_ARP:
    default:
        return IRIS_HFI_PORT_NONE;
    }
}

static NTSTATUS IrisSendSessionSimpleCmd(QCDX_IRIS_STATE *s, IRIS_SESSION *sess, ULONG cmdType,
                                         ULONG port, ULONG payloadVal, BOOLEAN hasPayload,
                                         ULONG timeoutMs) {
    if (!s || !sess || !sess->Active || s->State != 2u) {
        return STATUS_DEVICE_NOT_READY;
    }
    UCHAR buf[128];
    RtlZeroMemory(buf, sizeof(buf));
    IRIS_HFI_HEADER *hdr = (IRIS_HFI_HEADER *)buf;
    hdr->Size = sizeof(IRIS_HFI_HEADER);
    /* Per iris_hfi_gen2_command.c:814, HFI_CMD_OPEN is a system-level header (session_id=0)
     * carrying the new session_id in the U32 payload. */
    hdr->SessionId = (cmdType == IRIS_HFI_CMD_OPEN) ? 0u : sess->HfiSessionId;
    hdr->HeaderId = s->HeaderId++;
    hdr->NumPackets = 0u;
    ULONG flags = IRIS_HFI_HOST_RESPONSE_REQUIRED | IRIS_HFI_HOST_INTR_REQUIRED;
    if (cmdType == IRIS_HFI_CMD_CLOSE || cmdType == IRIS_HFI_CMD_STOP || cmdType == IRIS_HFI_CMD_DRAIN) {
        flags |= IRIS_HFI_HOST_NON_DISCARDABLE;
    }
    IrisAppendPkt(hdr, cmdType, flags,
                  hasPayload ? IRIS_HFI_PAYLOAD_U32 : IRIS_HFI_PAYLOAD_NONE,
                  port, &s->PacketId,
                  hasPayload ? &payloadVal : NULL,
                  hasPayload ? sizeof(payloadVal) : 0u);
    NTSTATUS st = IrisQueueWrite(s, hdr, hdr->Size);
    if (!NT_SUCCESS(st)) return st;
    BOOLEAN ok = FALSE;
    return IrisDrainMessages(s, sess->HfiSessionId, cmdType, 0u, timeoutMs, &ok, sess);
}

static NTSTATUS IrisCalcDecIntBufSizes(IRIS_SESSION *sess) {
    uint32_t cnt = 0u;
    if (!QcdxIrisCalcDecIntBufSizesPure(sess->Width, sess->Height, sess->Codec, sess->NumDpbs,
                                        sess->IntBufTypes, sess->IntBufSizes, &cnt)) {
        return STATUS_INVALID_PARAMETER;
    }
    sess->IntBufCount = cnt;
    return STATUS_SUCCESS;
}

static NTSTATUS IrisCalcEncIntBufSizes(IRIS_SESSION *sess) {
    uint32_t cnt = 0u;
    if (!QcdxIrisCalcEncIntBufSizesPure(sess->Width, sess->Height,
                                        sess->IntBufTypes, sess->IntBufSizes, &cnt)) {
        return STATUS_INVALID_PARAMETER;
    }
    sess->IntBufCount = cnt;
    return STATUS_SUCCESS;
}

static NTSTATUS IrisAllocSessionInternalBufs(IRIS_SESSION *sess) {
    for (ULONG i = 0; i < 4u; i++) {
        IrisDmaFree32(&sess->IntBufs[i]);
    }
    IrisDmaFree32(&sess->LineBuf);
    IrisDmaFree32(&sess->NonComvBuf);
    for (ULONG i = 0; i < RTL_NUMBER_OF(sess->DpbBufs); i++) {
        IrisDmaFree32(&sess->DpbBufs[i]);
    }
    for (ULONG i = 0; i < RTL_NUMBER_OF(sess->RetiredBufs); i++) {
        IrisDmaFree32(&sess->RetiredBufs[i]);
    }
    sess->RetiredCount = 0u;
    sess->IntBufsSubmitted = FALSE;
    sess->DpbBufsSubmitted = FALSE;

    for (ULONG i = 0; i < sess->IntBufCount && i < 4u; i++) {
        if (!sess->IntBufSizes[i]) continue;
        ULONG bytes = sess->IntBufSizes[i];
        if (!sess->IsEncode && sess->IntBufTypes[i] == IRIS_HFI_BUF_PERSIST) {
            /* Match SM8750 vpu35_4v.mbn minimum PERSIST buffer sizes per codec */
            ULONG minPersist = 0x80000u;
            if (sess->Codec == DX_VED_CODEC_VP9_8BIT || sess->Codec == DX_VED_CODEC_VP9_10BIT) {
                minPersist = 0x8E0000u;
            } else if (sess->Codec == DX_VED_CODEC_AV1) {
                minPersist = 0x1D0000u;
            }
            if (bytes < minPersist) bytes = minPersist;
        }
        NTSTATUS st = IrisDmaAlloc32(bytes, &sess->IntBufs[i]);
        if (!NT_SUCCESS(st)) {
            for (ULONG j = 0; j < 4u; j++) IrisDmaFree32(&sess->IntBufs[j]);
            return st;
        }
    }

    if (!sess->IsEncode) {
        ULONGLONG w = QcdxIrisClampDim(sess->Width, 1280u, 64u, DX_VED_MAX_WIDTH);
        ULONGLONG h = QcdxIrisClampDim(sess->Height, 720u, 64u, DX_VED_MAX_HEIGHT);
        sess->AllocW = (ULONG)w;
        sess->AllocH = (ULONG)h;

        /* Generous SM8750 LINE buffer (covers hfi_buffer_line_* + size_vpss_lb with OPB_ENABLE=1) */
        ULONGLONG feTop = 640ULL * ((w + 15ULL) & ~15ULL) * 3ULL;
        ULONGLONG vpssLb = ((((w + 31ULL) / 32ULL) * 256ULL + 32ULL * 256ULL) * 2ULL) +
                           (64ULL * ((h + 7ULL) & ~7ULL));
        ULONGLONG lineBytes = ((feTop + vpssLb + 0x100000ULL) + 0xFFFULL) & ~0xFFFULL;
        if (lineBytes < 0x200000ULL) lineBytes = 0x200000ULL;
        if (lineBytes > 0x1000000ULL) lineBytes = 0x1000000ULL;

        /* SM8750 NON_COMV buffer (covers H264D/H265D BSE cmd + VPP_CMD_MAX_SIZE 1 MiB + HW_PIC) */
        ULONG nonComvBytes = 0x200000u;

        NTSTATUS st = IrisDmaAlloc32((ULONG)lineBytes, &sess->LineBuf);
        if (NT_SUCCESS(st)) st = IrisDmaAlloc32(nonComvBytes, &sess->NonComvBuf);
        if (!NT_SUCCESS(st)) {
            for (ULONG j = 0; j < 4u; j++) IrisDmaFree32(&sess->IntBufs[j]);
            IrisDmaFree32(&sess->LineBuf);
            IrisDmaFree32(&sess->NonComvBuf);
            return st;
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS IrisSendPropPkt(QCDX_IRIS_STATE *s, IRIS_SESSION *sess,
                                ULONG propId, ULONG payloadInfo, ULONG port,
                                const VOID *data, ULONG len) {
    UCHAR buf[128];
    if (sizeof(IRIS_HFI_HEADER) + sizeof(IRIS_HFI_PACKET) + len > sizeof(buf)) {
        return STATUS_BUFFER_OVERFLOW;
    }
    RtlZeroMemory(buf, sizeof(buf));
    IRIS_HFI_HEADER *hdr = (IRIS_HFI_HEADER *)buf;
    hdr->Size = sizeof(IRIS_HFI_HEADER);
    hdr->SessionId = sess->HfiSessionId;
    hdr->HeaderId = s->HeaderId++;
    IrisAppendPkt(hdr, propId, IRIS_HFI_HOST_NONE, payloadInfo, port, &s->PacketId, data, len);
    return IrisQueueWrite(s, hdr, hdr->Size);
}

static NTSTATUS IrisSendSubscribeMode(QCDX_IRIS_STATE *s, IRIS_SESSION *sess,
                                      ULONG port, ULONG mode,
                                      const ULONG *props, ULONG propCount) {
    UCHAR buf[256];
    ULONG payload[16];
    if (propCount + 1u > RTL_NUMBER_OF(payload)) {
        return STATUS_INVALID_PARAMETER;
    }
    payload[0] = mode;
    for (ULONG i = 0; i < propCount; i++) {
        payload[1u + i] = props[i];
    }
    ULONG plBytes = (propCount + 1u) * (ULONG)sizeof(ULONG);
    RtlZeroMemory(buf, sizeof(buf));
    IRIS_HFI_HEADER *hdr = (IRIS_HFI_HEADER *)buf;
    hdr->Size = sizeof(IRIS_HFI_HEADER);
    hdr->SessionId = sess->HfiSessionId;
    hdr->HeaderId = s->HeaderId++;
    IrisAppendPkt(hdr, IRIS_HFI_CMD_SUBSCRIBE_MODE,
                  IRIS_HFI_HOST_RESPONSE_REQUIRED | IRIS_HFI_HOST_INTR_REQUIRED,
                  IRIS_HFI_PAYLOAD_U32_ARRAY, port, &s->PacketId, payload, plBytes);
    NTSTATUS st = IrisQueueWrite(s, hdr, hdr->Size);
    if (!NT_SUCCESS(st)) return st;
    BOOLEAN ok = FALSE;
    return IrisDrainMessages(s, sess->HfiSessionId, IRIS_HFI_CMD_SUBSCRIBE_MODE, 0u, 200u, &ok, sess);
}

static NTSTATUS IrisQueueSingleBuf(QCDX_IRIS_STATE *s, IRIS_SESSION *sess,
                                   ULONG bufType, ULONG port,
                                   const IRIS_DMA_BUF *dmaBuf, ULONG idx,
                                   ULONG dataSize, ULONGLONG timestamp) {
    if (!dmaBuf || !dmaBuf->Cpu || !dmaBuf->Bytes) {
        return STATUS_INVALID_PARAMETER;
    }
    UCHAR buf[160];
    RtlZeroMemory(buf, sizeof(buf));
    IRIS_HFI_HEADER *hdr = (IRIS_HFI_HEADER *)buf;
    hdr->Size = sizeof(IRIS_HFI_HEADER);
    hdr->SessionId = sess->HfiSessionId;
    hdr->HeaderId = s->HeaderId++;

    IRIS_HFI_BUFFER hb;
    RtlZeroMemory(&hb, sizeof(hb));
    hb.Type = bufType;
    hb.Index = idx;
    hb.BaseAddress = dmaBuf->Phys;
    hb.BufferSize = dmaBuf->Bytes;
    hb.DataOffset = 0u;
    hb.DataSize = dataSize;
    hb.Timestamp = timestamp;
    hb.Flags = IRIS_HFI_BUF_FLAG_CB_NON_SECURE;
    IrisAppendPkt(hdr, IRIS_HFI_CMD_BUFFER, IRIS_HFI_HOST_INTR_REQUIRED,
                  IRIS_HFI_PAYLOAD_STRUCTURE, port, &s->PacketId, &hb, sizeof(hb));
    return IrisQueueWrite(s, hdr, hdr->Size);
}

static NTSTATUS IrisReleaseAndRetireBuf(QCDX_IRIS_STATE *s, IRIS_SESSION *sess,
                                        ULONG bufType, ULONG port,
                                        IRIS_DMA_BUF *dmaBuf) {
    if (!dmaBuf || !dmaBuf->Cpu || !dmaBuf->Bytes) {
        return STATUS_SUCCESS;
    }
    UCHAR buf[160];
    RtlZeroMemory(buf, sizeof(buf));
    IRIS_HFI_HEADER *hdr = (IRIS_HFI_HEADER *)buf;
    hdr->Size = sizeof(IRIS_HFI_HEADER);
    hdr->SessionId = sess->HfiSessionId;
    hdr->HeaderId = s->HeaderId++;

    IRIS_HFI_BUFFER hb;
    RtlZeroMemory(&hb, sizeof(hb));
    hb.Type = bufType;
    hb.Index = 0u;
    hb.BaseAddress = dmaBuf->Phys;
    hb.BufferSize = dmaBuf->Bytes;
    hb.Flags = IRIS_HFI_BUF_FLAG_RELEASE | IRIS_HFI_BUF_FLAG_CB_NON_SECURE;

    ULONG pktId = s->PacketId;
    IrisAppendPkt(hdr, IRIS_HFI_CMD_BUFFER,
                  IRIS_HFI_HOST_RESPONSE_REQUIRED | IRIS_HFI_HOST_INTR_REQUIRED,
                  IRIS_HFI_PAYLOAD_STRUCTURE, port, &s->PacketId, &hb, sizeof(hb));
    sess->IntBufReleased = FALSE;
    NTSTATUS st = IrisQueueWrite(s, hdr, hdr->Size);
    if (NT_SUCCESS(st)) {
        BOOLEAN ok = FALSE;
        (VOID)IrisDrainMessages(s, sess->HfiSessionId, IRIS_HFI_CMD_BUFFER,
                                pktId, 100u, &ok, sess);
    }
    if (sess->RetiredCount < RTL_NUMBER_OF(sess->RetiredBufs)) {
        sess->RetiredBufs[sess->RetiredCount++] = *dmaBuf;
        RtlZeroMemory(dmaBuf, sizeof(*dmaBuf));
    } else if (sess->IntBufReleased) {
        IrisDmaFree32(dmaBuf);
    } else {
        /* Keep leaked-to-FW pages mapped until session close if slot full */
        RtlZeroMemory(dmaBuf, sizeof(*dmaBuf));
    }
    return st;
}

static ULONG IrisGetDecodePscProps(ULONG vedCodec, ULONG outProps[12]) {
    ULONG n = 0u;
    outProps[n++] = IRIS_HFI_PROP_BITSTREAM_RESOLUTION;
    outProps[n++] = IRIS_HFI_PROP_CROP_OFFSETS;
    outProps[n++] = IRIS_HFI_PROP_LUMA_CHROMA_BIT_DEPTH;
    outProps[n++] = IRIS_HFI_PROP_CODED_FRAMES;
    outProps[n++] = IRIS_HFI_PROP_BUFFER_FW_MIN_OUTPUT_COUNT;
    if (vedCodec == DX_VED_CODEC_H264) {
        outProps[n++] = IRIS_HFI_PROP_PIC_ORDER_CNT_TYPE;
    }
    outProps[n++] = IRIS_HFI_PROP_PROFILE;
    outProps[n++] = IRIS_HFI_PROP_LEVEL;
    outProps[n++] = IRIS_HFI_PROP_SIGNAL_COLOR_INFO;
    return n;
}

static NTSTATUS IrisSendDecodePortProps(QCDX_IRIS_STATE *s, IRIS_SESSION *sess, ULONG port) {
    /*
     * Per SM8750 Linux iris_hfi_gen2_command.c (lines 970-1015) and vpufix16 (0x1402371a0):
     *   - On HFI_PORT_BITSTREAM (1): PROFILE/LEVEL use U32_ENUM (9), SIGNAL_COLOR_INFO uses U32_PACK (10).
     *   - On HFI_PORT_RAW (2) (echoing PSC params): ALL 32-bit properties use U32 (1), CROP_OFFSETS uses 64B (13).
     */
    ULONG enumType = (port == IRIS_HFI_PORT_BITSTREAM) ? IRIS_HFI_PAYLOAD_U32_ENUM : IRIS_HFI_PAYLOAD_U32;
    ULONG packType = (port == IRIS_HFI_PORT_BITSTREAM) ? IRIS_HFI_PAYLOAD_U32_PACK : IRIS_HFI_PAYLOAD_U32;

    NTSTATUS st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_BITSTREAM_RESOLUTION,
                                  IRIS_HFI_PAYLOAD_U32, port, &sess->PscBitRes, sizeof(sess->PscBitRes));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_CROP_OFFSETS,
                         IRIS_HFI_PAYLOAD_64B, port, sess->PscCrop, sizeof(sess->PscCrop));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_LUMA_CHROMA_BIT_DEPTH,
                         IRIS_HFI_PAYLOAD_U32, port, &sess->PscBitDepth, sizeof(sess->PscBitDepth));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_CODED_FRAMES,
                         IRIS_HFI_PAYLOAD_U32, port, &sess->PscCodedFrames, sizeof(sess->PscCodedFrames));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_BUFFER_FW_MIN_OUTPUT_COUNT,
                         IRIS_HFI_PAYLOAD_U32, port, &sess->PscMinOutCnt, sizeof(sess->PscMinOutCnt));
    if (!NT_SUCCESS(st)) return st;
    if (sess->Codec == DX_VED_CODEC_H264) {
        st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_PIC_ORDER_CNT_TYPE,
                             IRIS_HFI_PAYLOAD_U32, port, &sess->PscPocType, sizeof(sess->PscPocType));
        if (!NT_SUCCESS(st)) return st;
    }
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_PROFILE,
                         enumType, port, &sess->PscProfile, sizeof(sess->PscProfile));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_LEVEL,
                         enumType, port, &sess->PscLevel, sizeof(sess->PscLevel));
    if (!NT_SUCCESS(st)) return st;
    return IrisSendPropPkt(s, sess, IRIS_HFI_PROP_SIGNAL_COLOR_INFO,
                           packType, port, &sess->PscColorInfo, sizeof(sess->PscColorInfo));
}

/*
 * SM8750 vpu35_4v.mbn Phase 1 (Input Port / BITSTREAM Only):
 *   CODEC -> DEC_DEFAULT_HEADER -> Input Props -> STAGE/PIPE -> PERSIST (NONE) ->
 *   BIN + COMV_COUNT/COMV + NON_COMV + LINE (BITSTREAM) ->
 *   SUBSCRIBE_MODE(PSC + NO_OUTPUT on BITSTREAM) -> HFI_CMD_START(BITSTREAM).
 * Never configure or start HFI_PORT_RAW before FW signals HFI_CMD_SETTINGS_CHANGE!
 */
static NTSTATUS IrisStartDecodeInputPort(QCDX_IRIS_STATE *s, IRIS_SESSION *sess) {
    if (!s || !sess || !sess->Active || s->State != 2u) {
        return STATUS_DEVICE_NOT_READY;
    }
    if (sess->SessionErrored) {
        return STATUS_UNSUCCESSFUL;
    }
    if (sess->InputStarted) {
        return STATUS_SUCCESS;
    }
    ULONG hfiCodec = IrisMapVedCodecToHfi(sess->Codec, FALSE);
    if (!hfiCodec) {
        return STATUS_NOT_SUPPORTED;
    }
    if (sess->IntBufCount == 0u || !sess->LineBuf.Cpu) {
        NTSTATUS szSt = IrisCalcDecIntBufSizes(sess);
        if (!NT_SUCCESS(szSt)) return szSt;
        szSt = IrisAllocSessionInternalBufs(sess);
        if (!NT_SUCCESS(szSt)) return szSt;
    }

    ULONG colorFmt = (sess->PixelFormat == DX_VED_FMT_P010) ? IRIS_HFI_COLOR_P010 : IRIS_HFI_COLOR_NV12;
    ULONG w = QcdxIrisClampDim(sess->Width, 1280u, 64u, DX_VED_MAX_WIDTH);
    ULONG h = QcdxIrisClampDim(sess->Height, 720u, 64u, DX_VED_MAX_HEIGHT);
    ULONG alignMask = (sess->Codec == DX_VED_CODEC_HEVC_8BIT || sess->Codec == DX_VED_CODEC_HEVC_10BIT) ? 31u : 15u;
    ULONG alignedW = (w + alignMask) & ~alignMask;
    ULONG alignedH = (h + alignMask) & ~alignMask;

    sess->PscBitRes = ((alignedW & 0xFFFFu) << 16) | (alignedH & 0xFFFFu);
    sess->PscCrop[0] = 0u;
    sess->PscCrop[1] = (((alignedW - w) & 0xFFFFu) << 16) | ((alignedH - h) & 0xFFFFu);
    sess->PscBitDepth = (colorFmt == IRIS_HFI_COLOR_P010) ? 0x000A000Au : 0x00080008u;
    sess->PscCodedFrames = 1u;
    sess->PscMinOutCnt = 4u;
    sess->PscPocType = 0u;
    if (sess->Codec == DX_VED_CODEC_H264) {
        sess->PscProfile = 4u;   /* HFI_H264_PROFILE_HIGH */
        sess->PscLevel = 0x12u;  /* HFI_H264_LEVEL_5_2 */
    } else if (sess->Codec == DX_VED_CODEC_HEVC_8BIT || sess->Codec == DX_VED_CODEC_HEVC_10BIT) {
        sess->PscProfile = (sess->Codec == DX_VED_CODEC_HEVC_10BIT) ? 2u : 1u;
        sess->PscLevel = 0xB4u;
    } else if (sess->Codec == DX_VED_CODEC_VP9_8BIT || sess->Codec == DX_VED_CODEC_VP9_10BIT) {
        sess->PscProfile = (sess->Codec == DX_VED_CODEC_VP9_10BIT) ? 2u : 0u;
        sess->PscLevel = 0x33u;
    } else {
        sess->PscProfile = 0u;
        sess->PscLevel = 0x0Du;
    }
    sess->PscColorInfo = 0x14000003u;

    NTSTATUS st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_CODEC, IRIS_HFI_PAYLOAD_U32_ENUM,
                                  IRIS_HFI_PORT_NONE, &hfiCodec, sizeof(hfiCodec));
    if (!NT_SUCCESS(st)) return st;

    ULONG defHdr = 0u;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_DEC_DEFAULT_HEADER, IRIS_HFI_PAYLOAD_U32,
                         IRIS_HFI_PORT_BITSTREAM, &defHdr, sizeof(defHdr));
    if (!NT_SUCCESS(st)) return st;

    st = IrisSendDecodePortProps(s, sess, IRIS_HFI_PORT_BITSTREAM);
    if (!NT_SUCCESS(st)) return st;

    ULONG stage = ((ULONGLONG)w * (ULONGLONG)h < 0xE1000ULL) ? 1u : 2u;
    ULONG pipe = 4u;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_STAGE, IRIS_HFI_PAYLOAD_U32,
                         IRIS_HFI_PORT_NONE, &stage, sizeof(stage));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_PIPE, IRIS_HFI_PAYLOAD_U32,
                         IRIS_HFI_PORT_NONE, &pipe, sizeof(pipe));
    if (!NT_SUCCESS(st)) return st;

    if (!sess->IntBufsSubmitted) {
        const IRIS_DMA_BUF *persistBuf = NULL;
        const IRIS_DMA_BUF *binBuf = NULL;
        const IRIS_DMA_BUF *comvBuf = NULL;
        const IRIS_DMA_BUF *nonComvBuf = NULL;
        for (ULONG i = 0; i < sess->IntBufCount && i < 4u; i++) {
            if (!sess->IntBufs[i].Cpu || !sess->IntBufs[i].Bytes) continue;
            if (sess->IntBufTypes[i] == IRIS_HFI_BUF_PERSIST) persistBuf = &sess->IntBufs[i];
            else if (sess->IntBufTypes[i] == IRIS_HFI_BUF_SCRATCH) binBuf = &sess->IntBufs[i];
            else if (sess->IntBufTypes[i] == IRIS_HFI_BUF_SCRATCH_1) comvBuf = &sess->IntBufs[i];
            else if (sess->IntBufTypes[i] == IRIS_HFI_BUF_PERSIST_1) nonComvBuf = &sess->IntBufs[i];
        }
        if (!nonComvBuf && sess->NonComvBuf.Cpu) nonComvBuf = &sess->NonComvBuf;

        if (persistBuf) {
            st = IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_PERSIST, IRIS_HFI_PORT_NONE, persistBuf, 0u, 0u, 0ULL);
            if (!NT_SUCCESS(st)) return st;
        }
        if (binBuf) {
            st = IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_SCRATCH, IRIS_HFI_PORT_BITSTREAM, binBuf, 0u, 0u, 0ULL);
            if (!NT_SUCCESS(st)) return st;
        }
        if (comvBuf) {
            ULONG numComv = (sess->NumDpbs >= 8u && sess->NumDpbs <= 20u)
                            ? sess->NumDpbs
                            : ((sess->Codec == DX_VED_CODEC_AV1) ? 11u : 8u);
            st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_COMV_BUFFER_COUNT, IRIS_HFI_PAYLOAD_U32,
                                 IRIS_HFI_PORT_BITSTREAM, &numComv, sizeof(numComv));
            if (!NT_SUCCESS(st)) return st;
            st = IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_SCRATCH_1, IRIS_HFI_PORT_BITSTREAM, comvBuf, 0u, 0u, 0ULL);
            if (!NT_SUCCESS(st)) return st;
            sess->QueuedComvCount = numComv;
        }
        if (nonComvBuf) {
            st = IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_PERSIST_1, IRIS_HFI_PORT_BITSTREAM, nonComvBuf, 0u, 0u, 0ULL);
            if (!NT_SUCCESS(st)) return st;
        }
        if (sess->LineBuf.Cpu) {
            st = IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_LINE, IRIS_HFI_PORT_BITSTREAM, &sess->LineBuf, 0u, 0u, 0ULL);
            if (!NT_SUCCESS(st)) return st;
        }
        sess->IntBufsSubmitted = TRUE;
    }

    ULONG pscProps[12];
    ULONG pscCount = IrisGetDecodePscProps(sess->Codec, pscProps);
    st = IrisSendSubscribeMode(s, sess, IRIS_HFI_PORT_BITSTREAM,
                               IRIS_HFI_MODE_PORT_SETTINGS_CHANGE, pscProps, pscCount);
    if (!NT_SUCCESS(st)) return st;

    ULONG noOutProp = IRIS_HFI_PROP_NO_OUTPUT;
    st = IrisSendSubscribeMode(s, sess, IRIS_HFI_PORT_BITSTREAM,
                               IRIS_HFI_MODE_PROPERTY, &noOutProp, 1u);
    if (!NT_SUCCESS(st)) return st;

    st = IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_START, IRIS_HFI_PORT_BITSTREAM, 0u, FALSE, 300u);
    if (!NT_SUCCESS(st)) return st;

    sess->InputStarted = TRUE;
    sess->Started = TRUE;
    sess->NeedsReconfig = FALSE;
    return STATUS_SUCCESS;
}

/*
 * SM8750 vpu35_4v.mbn Phase 2 (Output Port / RAW after HFI_CMD_SETTINGS_CHANGE):
 *   OPB_ENABLE=1 + COLOR_FORMAT + LINEAR_STRIDE_SCANLINE (RAW) -> STAGE/PIPE ->
 *   HFI_CMD_RESUME(SETTINGS_CHANGE on BITSTREAM) ->
 *   SUBSCRIBE_MODE(PSC on RAW) -> echo PSC props on RAW ->
 *   SUBSCRIBE_MODE(PROPERTY on RAW) -> HFI_CMD_START(RAW) -> queue DPB[0..3] (RAW).
 */
static NTSTATUS IrisStartDecodeOutputPort(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s, IRIS_SESSION *sess) {
    if (!s || !sess || !sess->Active || s->State != 2u) {
        return STATUS_DEVICE_NOT_READY;
    }

    ULONG pscW = (sess->PscBitRes >> 16) & 0xFFFFu;
    ULONG pscH = sess->PscBitRes & 0xFFFFu;
    ULONG w = QcdxIrisClampDim(pscW ? pscW : sess->Width, 1280u, 64u, DX_VED_MAX_WIDTH);
    ULONG h = QcdxIrisClampDim(pscH ? pscH : sess->Height, 720u, 64u, DX_VED_MAX_HEIGHT);
    BOOLEAN is10Bit = (sess->PixelFormat == DX_VED_FMT_P010) ||
                      ((sess->PscBitDepth & 0xFFFFu) > 8u) ||
                      ((sess->PscBitDepth >> 16) > 8u);
    BOOLEAN isUbwc = sess->OutIsUbwc || (sess->Ubwc != 0u);
    ULONG colorFmt = isUbwc
                     ? (is10Bit ? IRIS_HFI_COLOR_TP10_UBWC : IRIS_HFI_COLOR_NV12_UBWC)
                     : (is10Bit ? IRIS_HFI_COLOR_P010 : IRIS_HFI_COLOR_NV12);
    ULONG bppMul = (!isUbwc && is10Bit) ? 2u : 1u;
    ULONG strideY = isUbwc
                    ? (is10Bit ? (((((w + 191u) & ~191u) * 4u) / 3u + 255u) & ~255u)
                               : ((w + 127u) & ~127u))
                    : (((w * bppMul) + 127u) & ~127u);
    if (sess->OutAllocPitch > strideY &&
        sess->OutAllocPitch <= strideY * 2u &&
        (sess->OutAllocPitch & 127u) == 0u) {
        strideY = sess->OutAllocPitch;
    }
    ULONG scanlineY = isUbwc && is10Bit ? ((h + 15u) & ~15u) : ((h + 31u) & ~31u);
    if (sess->OutAllocYScanlines > scanlineY &&
        sess->OutAllocYScanlines <= scanlineY * 2u &&
        (sess->OutAllocYScanlines & 15u) == 0u) {
        scanlineY = sess->OutAllocYScanlines;
    }
    ULONG scanlineUV = (isUbwc && is10Bit)
                       ? ((((h + 1u) >> 1) + 15u) & ~15u)
                       : ((((h + 1u) >> 1) + 31u) & ~31u);
    sess->OutStrideY = strideY;
    sess->OutScanlineY = scanlineY;

    ULONG step = 1u;
    ULONG opbEnable = 1u;
    NTSTATUS st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_OPB_ENABLE, IRIS_HFI_PAYLOAD_U32,
                                  IRIS_HFI_PORT_RAW, &opbEnable, sizeof(opbEnable));
    if (!NT_SUCCESS(st)) goto fail;

    step = 2u;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_COLOR_FORMAT, IRIS_HFI_PAYLOAD_U32_ENUM,
                         IRIS_HFI_PORT_RAW, &colorFmt, sizeof(colorFmt));
    if (!NT_SUCCESS(st)) goto fail;

    step = 3u;
    if (isUbwc) {
        ULONG metaStrideY, metaScanlineY, metaStrideUV, metaScanlineUV;
        if (is10Bit) {
            metaStrideY = (((w + 47u) / 48u) + 63u) & ~63u;
            metaScanlineY = (((h + 3u) / 4u) + 15u) & ~15u;
            metaStrideUV = (((((w + 1u) >> 1) + 23u) / 24u) + 63u) & ~63u;
            metaScanlineUV = (((((h + 1u) >> 1) + 3u) / 4u) + 15u) & ~15u;
        } else {
            metaStrideY = (((w + 31u) / 32u) + 63u) & ~63u;
            metaScanlineY = (((h + 7u) / 8u) + 15u) & ~15u;
            metaStrideUV = (((((w + 1u) >> 1) + 15u) / 16u) + 63u) & ~63u;
            metaScanlineUV = (((((h + 1u) >> 1) + 7u) / 8u) + 15u) & ~15u;
        }
        ULONG ubwcStride[4] = {
            ((strideY & 0xFFFFu) << 16) | (scanlineY & 0xFFFFu),
            ((strideY & 0xFFFFu) << 16) | (scanlineUV & 0xFFFFu),
            ((metaStrideY & 0xFFFFu) << 16) | (metaScanlineY & 0xFFFFu),
            ((metaStrideUV & 0xFFFFu) << 16) | (metaScanlineUV & 0xFFFFu)
        };
        st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_UBWC_STRIDE_SCANLINE, IRIS_HFI_PAYLOAD_U32_ARRAY,
                             IRIS_HFI_PORT_RAW, ubwcStride, sizeof(ubwcStride));
        if (!NT_SUCCESS(st)) goto fail;

        ULONGLONG yMeta  = (((ULONGLONG)metaStrideY * metaScanlineY) + 4095ULL) & ~4095ULL;
        ULONGLONG yData  = (((ULONGLONG)strideY * scanlineY) + 4095ULL) & ~4095ULL;
        ULONGLONG uvMeta = (((ULONGLONG)metaStrideUV * metaScanlineUV) + 4095ULL) & ~4095ULL;
        ULONGLONG uvData = (((ULONGLONG)strideY * scanlineUV) + 4095ULL) & ~4095ULL;
        ULONGLONG ubwcSz = yMeta + yData + uvMeta + uvData;
        sess->OutFrameBytes = (ubwcSz <= IRIS_MAX_DMA_ALLOC_BYTES) ? (ULONG)ubwcSz : IRIS_MAX_DMA_ALLOC_BYTES;
    } else {
        ULONG linStride[2] = {
            ((strideY & 0xFFFFu) << 16) | (scanlineY & 0xFFFFu),
            ((strideY & 0xFFFFu) << 16) | ((scanlineY / 2u) & 0xFFFFu)
        };
        st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_LINEAR_STRIDE_SCANLINE, IRIS_HFI_PAYLOAD_64B,
                             IRIS_HFI_PORT_RAW, linStride, sizeof(linStride));
        if (!NT_SUCCESS(st)) goto fail;
        ULONGLONG linSz = ((ULONGLONG)strideY * (ULONGLONG)scanlineY * 3ULL) / 2ULL;
        sess->OutFrameBytes = (linSz <= IRIS_MAX_DMA_ALLOC_BYTES) ? (ULONG)linSz : IRIS_MAX_DMA_ALLOC_BYTES;
    }

    /*
     * Per SM8750 Linux iris_common.c:114 and vpufix16 (0x140233b00..0x140233b0c):
     * After OPB_ENABLE + COLOR_FORMAT + LINEAR_STRIDE_SCANLINE and BEFORE STAGE/PIPE +
     * HFI_CMD_RESUME(SETTINGS_CHANGE) + HFI_CMD_START(PORT_RAW), reconfigure COMV (and
     * BIN/LINE if PSC resolution grew) so HFI_PROP_COMV_BUFFER_COUNT >= PscMinOutCnt!
     */
    step = 31u;
    {
        ULONG wantComvCnt = (sess->PscMinOutCnt > 4u) ? sess->PscMinOutCnt : 4u;
        if (wantComvCnt > 32u) wantComvCnt = 32u;
        BOOLEAN resGrew = (w > sess->AllocW || h > sess->AllocH);
        if (wantComvCnt != sess->QueuedComvCount || resGrew) {
            uint32_t newTypes[4] = {0}, newSizes[4] = {0}, newCnt = 0u;
            if (QcdxIrisCalcDecIntBufSizesPure(w, h, sess->Codec, wantComvCnt,
                                               newTypes, newSizes, &newCnt)) {
                for (ULONG i = 0; i < sess->IntBufCount && i < 4u; i++) {
                    if (sess->IntBufTypes[i] == IRIS_HFI_BUF_SCRATCH_1) {
                        ULONG reqComvSz = 0u;
                        for (ULONG k = 0; k < newCnt; k++) {
                            if (newTypes[k] == IRIS_HFI_BUF_SCRATCH_1) reqComvSz = newSizes[k];
                        }
                        if (reqComvSz > 0u) {
                            st = IrisReleaseAndRetireBuf(s, sess, IRIS_HFI_BUF_SCRATCH_1,
                                                         IRIS_HFI_PORT_BITSTREAM, &sess->IntBufs[i]);
                            if (!NT_SUCCESS(st)) goto fail;
                            st = IrisDmaAlloc32(reqComvSz, &sess->IntBufs[i]);
                            if (!NT_SUCCESS(st)) goto fail;
                            sess->IntBufSizes[i] = reqComvSz;
                            st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_COMV_BUFFER_COUNT,
                                                 IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_BITSTREAM,
                                                 &wantComvCnt, sizeof(wantComvCnt));
                            if (!NT_SUCCESS(st)) goto fail;
                            st = IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_SCRATCH_1,
                                                    IRIS_HFI_PORT_BITSTREAM, &sess->IntBufs[i],
                                                    0u, 0u, 0ULL);
                            if (!NT_SUCCESS(st)) goto fail;
                            sess->QueuedComvCount = wantComvCnt;
                        }
                    } else if (resGrew && sess->IntBufTypes[i] == IRIS_HFI_BUF_SCRATCH) {
                        ULONG reqBinSz = 0u;
                        for (ULONG k = 0; k < newCnt; k++) {
                            if (newTypes[k] == IRIS_HFI_BUF_SCRATCH) reqBinSz = newSizes[k];
                        }
                        if (reqBinSz > sess->IntBufs[i].Bytes) {
                            st = IrisReleaseAndRetireBuf(s, sess, IRIS_HFI_BUF_SCRATCH,
                                                         IRIS_HFI_PORT_BITSTREAM, &sess->IntBufs[i]);
                            if (!NT_SUCCESS(st)) goto fail;
                            st = IrisDmaAlloc32(reqBinSz, &sess->IntBufs[i]);
                            if (!NT_SUCCESS(st)) goto fail;
                            sess->IntBufSizes[i] = reqBinSz;
                            st = IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_SCRATCH,
                                                    IRIS_HFI_PORT_BITSTREAM, &sess->IntBufs[i],
                                                    0u, 0u, 0ULL);
                            if (!NT_SUCCESS(st)) goto fail;
                        }
                    }
                }
            }
            if (resGrew || !sess->OutputStarted) {
                ULONGLONG feTop = 640ULL * ((ULONGLONG)((w + 15u) & ~15u)) * 3ULL;
                ULONGLONG vpssLb = ((((ULONGLONG)w + 31ULL) / 32ULL) * 256ULL + 32ULL * 256ULL) * 2ULL +
                                   (64ULL * (((ULONGLONG)h + 7ULL) & ~7ULL));
                ULONGLONG reqLine = ((feTop + vpssLb + 0x100000ULL) + 0xFFFULL) & ~0xFFFULL;
                if (reqLine < 0x200000ULL) reqLine = 0x200000ULL;
                if (reqLine > 0x1000000ULL) reqLine = 0x1000000ULL;
                if (reqLine > sess->LineBuf.Bytes || !sess->OutputStarted) {
                    st = IrisReleaseAndRetireBuf(s, sess, IRIS_HFI_BUF_LINE,
                                                 IRIS_HFI_PORT_BITSTREAM, &sess->LineBuf);
                    if (!NT_SUCCESS(st)) goto fail;
                    st = IrisDmaAlloc32((ULONG)reqLine, &sess->LineBuf);
                    if (!NT_SUCCESS(st)) goto fail;
                    st = IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_LINE,
                                            IRIS_HFI_PORT_BITSTREAM, &sess->LineBuf,
                                            0u, 0u, 0ULL);
                    if (!NT_SUCCESS(st)) goto fail;
                }
                sess->AllocW = w;
                sess->AllocH = h;
            }
        }
    }

    step = 4u;
    ULONG stage = ((ULONGLONG)w * (ULONGLONG)h < 0xE1000ULL) ? 1u : 2u;
    ULONG pipe = 4u;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_STAGE, IRIS_HFI_PAYLOAD_U32,
                         IRIS_HFI_PORT_NONE, &stage, sizeof(stage));
    if (!NT_SUCCESS(st)) goto fail;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_PIPE, IRIS_HFI_PAYLOAD_U32,
                         IRIS_HFI_PORT_NONE, &pipe, sizeof(pipe));
    if (!NT_SUCCESS(st)) goto fail;

    step = 5u;
    if (sess->PscPending) {
        sess->PscPending = FALSE;
        st = IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_RESUME, IRIS_HFI_PORT_BITSTREAM,
                                      IRIS_HFI_CMD_SETTINGS_CHANGE, TRUE, 200u);
        if (!NT_SUCCESS(st)) goto fail;
    }

    if (!sess->OutputStarted) {
        step = 6u;
        ULONG pscProps[12];
        ULONG pscCount = IrisGetDecodePscProps(sess->Codec, pscProps);
        st = IrisSendSubscribeMode(s, sess, IRIS_HFI_PORT_RAW,
                                   IRIS_HFI_MODE_PORT_SETTINGS_CHANGE, pscProps, pscCount);
        if (!NT_SUCCESS(st)) goto fail;

        step = 7u;
        st = IrisSendDecodePortProps(s, sess, IRIS_HFI_PORT_RAW);
        if (!NT_SUCCESS(st)) goto fail;

        step = 8u;
        ULONG rawProps[2] = { IRIS_HFI_PROP_PICTURE_TYPE, IRIS_HFI_PROP_CABAC_SESSION };
        ULONG rawPropCnt = (sess->Codec == DX_VED_CODEC_H264) ? 2u : 1u;
        st = IrisSendSubscribeMode(s, sess, IRIS_HFI_PORT_RAW,
                                   IRIS_HFI_MODE_PROPERTY, rawProps, rawPropCnt);
        if (!NT_SUCCESS(st)) goto fail;

        if (a) {
            QcdxTraceRecord(a, 0xF8u, 6u, sess->PscBitRes,
                            ((sess->PscMinOutCnt & 0xFFFFu) << 16) |
                            ((sess->PscProfile & 0xFFu) << 8) |
                            (sess->PscLevel & 0xFFu),
                            (NTSTATUS)sess->PscColorInfo);
        }

        step = 9u;
        st = IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_START, IRIS_HFI_PORT_RAW, 0u, FALSE, 300u);
        if (!NT_SUCCESS(st)) goto fail;

        sess->OutputStarted = TRUE;
    }

    if (!sess->DpbBufsSubmitted) {
        step = 10u;
        ULONG dpbCnt = sess->PscMinOutCnt ? sess->PscMinOutCnt : 4u;
        if (dpbCnt > RTL_NUMBER_OF(sess->DpbBufs)) dpbCnt = RTL_NUMBER_OF(sess->DpbBufs);
        if (dpbCnt < 4u) dpbCnt = 4u;
        ULONGLONG aw = ((ULONGLONG)w + 127ULL) & ~127ULL;
        ULONGLONG ah = ((ULONGLONG)h + 31ULL) & ~31ULL;
        ULONGLONG dpbBytes = (aw * ah * 2ULL + 0x20000ULL + 0xFFFFULL) & ~0xFFFFULL;
        if (dpbBytes < 0x40000ULL) dpbBytes = 0x40000ULL;
        if (dpbBytes > IRIS_MAX_DMA_ALLOC_BYTES) dpbBytes = IRIS_MAX_DMA_ALLOC_BYTES;
        for (ULONG i = 0; i < dpbCnt; i++) {
            if (!sess->DpbBufs[i].Cpu || sess->DpbBufs[i].Bytes < (ULONG)dpbBytes) {
                IrisDmaFree32(&sess->DpbBufs[i]);
                st = IrisDmaAlloc32((ULONG)dpbBytes, &sess->DpbBufs[i]);
                if (!NT_SUCCESS(st)) goto fail;
            }
            st = IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_DPB, IRIS_HFI_PORT_RAW,
                                    &sess->DpbBufs[i], i, 0u, 0ULL);
            if (!NT_SUCCESS(st)) goto fail;
        }
        sess->DpbBufsSubmitted = TRUE;
    }
    return STATUS_SUCCESS;

fail:
    if (a) {
        QcdxTraceRecord(a, 0xF8u, 5u, step, s->LastMsgType, st);
    }
    return st;
}

static NTSTATUS IrisConfigureSessionProps(QCDX_IRIS_STATE *s, IRIS_SESSION *sess, BOOLEAN startIfNeeded) {
    if (!s || !sess || !sess->Active || s->State != 2u) {
        return STATUS_DEVICE_NOT_READY;
    }
    if (!sess->IsEncode) {
        return startIfNeeded ? IrisStartDecodeInputPort(s, sess) : STATUS_SUCCESS;
    }
    ULONG hfiCodec = IrisMapVedCodecToHfi(sess->Codec, TRUE);
    if (!hfiCodec) {
        return STATUS_NOT_SUPPORTED;
    }

    if (!sess->IntBufsSubmitted && sess->IntBufCount == 0u) {
        NTSTATUS szSt = IrisCalcEncIntBufSizes(sess);
        if (NT_SUCCESS(szSt)) {
            (VOID)IrisAllocSessionInternalBufs(sess);
        }
    }

    UCHAR buf[2048];
    RtlZeroMemory(buf, sizeof(buf));
    IRIS_HFI_HEADER *hdr = (IRIS_HFI_HEADER *)buf;
    hdr->Size = sizeof(IRIS_HFI_HEADER);
    hdr->SessionId = sess->HfiSessionId;
    hdr->HeaderId = s->HeaderId++;
    hdr->NumPackets = 0u;

    ULONG colorFmt = (sess->PixelFormat == DX_VED_FMT_P010) ? IRIS_HFI_COLOR_P010 : IRIS_HFI_COLOR_NV12;
    ULONG w = QcdxIrisClampDim(sess->Width, 1280u, 96u, DX_VED_MAX_WIDTH);
    ULONG h = QcdxIrisClampDim(sess->Height, 720u, 96u, DX_VED_MAX_HEIGHT);
    ULONG alignedW = (w + 15u) & ~15u;
    ULONG alignedH = (h + 15u) & ~15u;
    ULONG resPacked = ((alignedW & 0xFFFFu) << 16) | (alignedH & 0xFFFFu);

    IrisAppendPkt(hdr, IRIS_HFI_PROP_CODEC, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32_ENUM, IRIS_HFI_PORT_NONE, &s->PacketId, &hfiCodec, sizeof(hfiCodec));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_COLOR_FORMAT, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32_ENUM, IRIS_HFI_PORT_RAW, &s->PacketId, &colorFmt, sizeof(colorFmt));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_BITSTREAM_RESOLUTION, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32_PACK, IRIS_HFI_PORT_RAW, &s->PacketId, &resPacked, sizeof(resPacked));

    ULONG fpsNum = sess->FpsNum ? sess->FpsNum : 30u;
    ULONG fpsDen = sess->FpsDen ? sess->FpsDen : 1u;
    ULONG fpsQ16 = (fpsNum << 16) / fpsDen;
    if (fpsQ16 == 0u) fpsQ16 = (30u << 16);
    ULONG profile = sess->EncProfile ? sess->EncProfile : 1u;
    ULONG level = sess->EncLevel ? sess->EncLevel : 41u;
    ULONG rcMode = sess->EncRcMode ? sess->EncRcMode : 1u;
    ULONG bitrate = sess->EncBitrate ? sess->EncBitrate : 4000000u;
    ULONG gop = sess->EncIntraPeriod ? sess->EncIntraPeriod : 30u;

    IrisAppendPkt(hdr, IRIS_HFI_PROP_PROFILE, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32_ENUM, IRIS_HFI_PORT_BITSTREAM, &s->PacketId, &profile, sizeof(profile));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_LEVEL, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32_ENUM, IRIS_HFI_PORT_BITSTREAM, &s->PacketId, &level, sizeof(level));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_FRAME_RATE, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_RAW, &s->PacketId, &fpsQ16, sizeof(fpsQ16));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_RATE_CONTROL, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32_ENUM, IRIS_HFI_PORT_BITSTREAM, &s->PacketId, &rcMode, sizeof(rcMode));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_TOTAL_BITRATE, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_BITSTREAM, &s->PacketId, &bitrate, sizeof(bitrate));
    IrisAppendPkt(hdr, IRIS_HFI_PROP_MAX_GOP_FRAMES, IRIS_HFI_HOST_NONE,
                  IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_BITSTREAM, &s->PacketId, &gop, sizeof(gop));

    if (!sess->IntBufsSubmitted && sess->IntBufCount > 0u) {
        for (ULONG i = 0; i < sess->IntBufCount && i < 4u; i++) {
            if (!sess->IntBufs[i].Cpu || !sess->IntBufs[i].Bytes) continue;
            IRIS_HFI_BUFFER hb;
            RtlZeroMemory(&hb, sizeof(hb));
            hb.Type = sess->IntBufTypes[i];
            hb.Index = 0u;
            hb.BaseAddress = sess->IntBufs[i].Phys;
            hb.BufferSize = sess->IntBufs[i].Bytes;
            hb.Flags = IRIS_HFI_BUF_FLAG_CB_NON_SECURE;
            IrisAppendPkt(hdr, IRIS_HFI_CMD_BUFFER, IRIS_HFI_HOST_INTR_REQUIRED,
                          IRIS_HFI_PAYLOAD_STRUCTURE, IrisPortForIntBufType(hb.Type),
                          &s->PacketId, &hb, sizeof(hb));
        }
        sess->IntBufsSubmitted = TRUE;
    }

    NTSTATUS st = IrisQueueWrite(s, hdr, hdr->Size);
    if (!NT_SUCCESS(st)) return st;
    sess->NeedsReconfig = FALSE;

    if (startIfNeeded && !sess->Started) {
        st = IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_START, IRIS_HFI_PORT_BITSTREAM, 0u, FALSE, 300u);
        if (!NT_SUCCESS(st)) return st;
        sess->InputStarted = TRUE;
        sess->OutputStarted = TRUE;
        sess->Started = TRUE;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS IrisConfigureAndStartSession(QCDX_IRIS_STATE *s, IRIS_SESSION *sess) {
    return IrisConfigureSessionProps(s, sess, TRUE);
}

static VOID IrisDestroySessionLocked(QCDX_IRIS_STATE *s, IRIS_SESSION *sess) {
    if (!sess || !sess->Active) return;

    if (s && s->State == 2u) {
        if (sess->InputStarted || sess->Started) {
            (VOID)IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_STOP, IRIS_HFI_PORT_BITSTREAM, 0u, FALSE, 100u);
        }
        if (!sess->IsEncode && sess->OutputStarted) {
            (VOID)IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_STOP, IRIS_HFI_PORT_RAW, 0u, FALSE, 100u);
        }
        sess->InputStarted = FALSE;
        sess->OutputStarted = FALSE;
        sess->Started = FALSE;
        (VOID)IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_CLOSE, IRIS_HFI_PORT_NONE, 0u, FALSE, 150u);
        /* Drain any trailing FW buffer-release packets before freeing DMA pages */
        IrisSleepMs(5);
        {
            BOOLEAN dummyOk = FALSE;
            (VOID)IrisDrainMessages(s, sess->HfiSessionId, 0u, 0u, 0u, &dummyOk, NULL);
        }
    }

    for (ULONG i = 0; i < 4u; i++) {
        IrisDmaFree32(&sess->IntBufs[i]);
    }
    IrisDmaFree32(&sess->LineBuf);
    IrisDmaFree32(&sess->NonComvBuf);
    for (ULONG i = 0; i < RTL_NUMBER_OF(sess->DpbBufs); i++) {
        IrisDmaFree32(&sess->DpbBufs[i]);
    }
    for (ULONG i = 0; i < RTL_NUMBER_OF(sess->RetiredBufs); i++) {
        IrisDmaFree32(&sess->RetiredBufs[i]);
    }
    sess->RetiredCount = 0u;
    IrisDmaFree32(&sess->StagingIn);
    IrisDmaFree32(&sess->StagingOut);

    if (s && s->ActiveSessionCount > 0u) {
        s->ActiveSessionCount--;
    }
    RtlZeroMemory(sess, sizeof(*sess));
}

static VOID IrisShutdownLocked(QCDX_IRIS_STATE *s) {
    for (ULONG i = 0; i < IRIS_MAX_SESSIONS; i++) {
        if (s->Sessions[i].Active) {
            IrisDestroySessionLocked(s, &s->Sessions[i]);
        }
    }
    if (s->PasBooted) {
        (VOID)IrisSmcCall(IRIS_SCM_PAS_SHUTDOWN, 0x1ULL, IRIS_PAS_ID, 0ULL, 0ULL, 0ULL, s);
        s->PasBooted = FALSE;
    }
    if (s->VpuRegs) {
        MmUnmapIoSpace(s->VpuRegs, IRIS_VPU_SIZE);
        s->VpuRegs = NULL;
    }
    if (s->VideoCc) {
        MmUnmapIoSpace(s->VideoCc, IRIS_VIDEOCC_SIZE);
        s->VideoCc = NULL;
    }
    if (s->QueueVa) {
        MmFreeContiguousMemorySpecifyCache(s->QueueVa, IRIS_UC_REGION_BYTES, MmWriteCombined);
        s->QueueVa = NULL;
        s->QueuePhys = 0ULL;
    }
    s->State = 0u;
    s->HfiInitOk = 0u;
}

static QCDX_IRIS_STATE *IrisEnsureState(QCDX_ADAPTER *a) {
    QCDX_IRIS_STATE *s = (QCDX_IRIS_STATE *)a->IrisVpu;
    if (s) return s;
    s = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*s), QCDX_TAG);
    if (!s) return NULL;
    KeInitializeMutex(&s->Lock, 0);
    s->LockInit = TRUE;
    s->InitStatus = STATUS_NOT_SUPPORTED;
    if (InterlockedCompareExchangePointer(&a->IrisVpu, s, NULL) != NULL) {
        ExFreePoolWithTag(s, QCDX_TAG);
        return (QCDX_IRIS_STATE *)a->IrisVpu;
    }
    return s;
}

static VOID IrisFillBufferReqmt(const IRIS_SESSION *sess, ULONG pixelFormat, dx_ved_buffer_reqmt_t *req) {
    RtlZeroMemory(req, sizeof(*req));
    ULONGLONG w = QcdxIrisClampDim(sess ? sess->Width : 0u, 1280u, 64u, DX_VED_MAX_WIDTH);
    ULONGLONG h = QcdxIrisClampDim(sess ? sess->Height : 0u, 720u, 64u, DX_VED_MAX_HEIGHT);
    ULONGLONG alignedW = (w + 127ULL) & ~127ULL;
    ULONGLONG alignedH = (h + 31ULL) & ~31ULL;

    req->pixelFormat = pixelFormat;
    req->alignment[0] = PAGE_SIZE;
    req->alignment[1] = PAGE_SIZE;

    if (pixelFormat == DX_VED_FMT_BITSTREAM) {
        ULONGLONG bsBytes = (w * h * 2ULL + 0xFFFULL) & ~0xFFFULL;
        if (bsBytes < 0x100000ULL) bsBytes = 0x100000ULL;
        if (bsBytes > IRIS_MAX_DMA_ALLOC_BYTES) bsBytes = IRIS_MAX_DMA_ALLOC_BYTES;
        req->size[0] = (ULONG)bsBytes;
        req->size[1] = 0u;
        req->height[0] = 1u;
        req->stride[0] = (ULONG)bsBytes;
        req->bufferCount = 4u;
        req->flags = 1u;
    } else if (pixelFormat == DX_VED_FMT_P010) {
        ULONGLONG stride = alignedW * 2ULL;
        ULONGLONG ySize = stride * alignedH;
        ULONGLONG uvSize = stride * (alignedH / 2ULL);
        req->size[0] = (ULONG)((ySize + uvSize + 0xFFFULL) & ~0xFFFULL);
        req->size[1] = (ULONG)uvSize;
        req->height[0] = (ULONG)alignedH;
        req->height[1] = (ULONG)(alignedH / 2ULL);
        req->stride[0] = (ULONG)stride;
        req->stride[1] = (ULONG)stride;
        req->bufferCount = (sess && sess->NumDpbs >= 4u) ? sess->NumDpbs : 8u;
        req->flags = 0u;
    } else {
        ULONGLONG stride = alignedW;
        ULONGLONG ySize = stride * alignedH;
        ULONGLONG uvSize = stride * (alignedH / 2ULL);
        req->size[0] = (ULONG)((ySize + uvSize + 0xFFFULL) & ~0xFFFULL);
        req->size[1] = (ULONG)uvSize;
        req->height[0] = (ULONG)alignedH;
        req->height[1] = (ULONG)(alignedH / 2ULL);
        req->stride[0] = (ULONG)stride;
        req->stride[1] = (ULONG)stride;
        req->bufferCount = (sess && sess->NumDpbs >= 4u) ? sess->NumDpbs : 8u;
        req->flags = 0u;
    }
}

VOID QcdxIrisPopulateAdapterVideoInfo(qct_video_info2_t *out) {
    QcdxIrisPopulateVideoInfoPure(out);
}

NTSTATUS QcdxIrisHandleInfoEscape(QCDX_ADAPTER *a, qct_escape_dada_iris_info_t *info) {
    if (!a || !info) return STATUS_INVALID_PARAMETER;
    ULONG reqAction = info->action;
    RtlZeroMemory((UCHAR *)info + sizeof(qct_escape_header_t),
                  sizeof(*info) - sizeof(qct_escape_header_t));
    info->action = reqAction;
    info->enabled = a->EnableIrisVpu;

    if (!a->EnableIrisVpu) {
        info->initStatus = (int32_t)STATUS_NOT_SUPPORTED;
        return STATUS_SUCCESS;
    }
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        info->initStatus = (int32_t)STATUS_INVALID_DEVICE_STATE;
        return STATUS_SUCCESS;
    }
    if (!ExAcquireRundownProtection(&a->IrisVpuRundown)) {
        info->initStatus = (int32_t)STATUS_DEVICE_REMOVED;
        return STATUS_SUCCESS;
    }

    QCDX_IRIS_STATE *s = IrisEnsureState(a);
    if (!s) {
        ExReleaseRundownProtection(&a->IrisVpuRundown);
        info->initStatus = (int32_t)STATUS_INSUFFICIENT_RESOURCES;
        return STATUS_SUCCESS;
    }

    KeWaitForSingleObject(&s->Lock, Executive, KernelMode, FALSE, NULL);
    if (reqAction == 1u) {
        (VOID)IrisBootLocked(a, s);
    } else if (reqAction == 2u) {
        IrisShutdownLocked(s);
        s->InitStatus = STATUS_SUCCESS;
    }

    info->state = s->State;
    info->lastStep = s->LastStep;
    info->initStatus = (int32_t)s->InitStatus;
    info->scmStatus = (int32_t)s->ScmStatus;
    info->scmResult = s->ScmResult;
    if (s->VpuRegs) {
        info->ctrlStatus = IrisRd(s->VpuRegs, IRIS_CTRL_STATUS);
        info->intrStatus = IrisRd(s->VpuRegs, IRIS_WRAPPER_INTR_STATUS);
        info->corePowerSt = IrisRd(s->VpuRegs, IRIS_WRAPPER_CORE_PWR_ST);
    }
    if (s->VideoCc) {
        info->pllMode = IrisRd(s->VideoCc, VCC_PLL0_MODE);
        info->mvs0cGdscr = IrisRd(s->VideoCc, VCC_MVS0C_GDSCR);
        info->mvs0Gdscr = IrisRd(s->VideoCc, VCC_MVS0_GDSCR);
    }
    info->smmuSlots[0] = s->SmmuSlots[0];
    info->smmuSlots[1] = s->SmmuSlots[1];
    info->smmuReason = s->SmmuReason;
    info->hfiInitOk = s->HfiInitOk;
    info->hfiMsgCount = s->HfiMsgCount;
    info->hfiDbgCount = s->HfiDbgCount;
    info->lastMsgType = s->LastMsgType;
    info->lastMsgFlags = s->LastMsgFlags;
    info->queuePhys = s->QueuePhys;
    info->fwBytes = s->FwBytes;
    info->fwPhNum = s->FwPhNum;
    RtlCopyMemory(info->fwVersion, s->FwVersion, sizeof(info->fwVersion));
    RtlCopyMemory(info->sfrText, s->SfrText, sizeof(info->sfrText));
    KeReleaseMutex(&s->Lock, FALSE);
    ExReleaseRundownProtection(&a->IrisVpuRundown);
    return STATUS_SUCCESS;
}

NTSTATUS QcdxIrisHandleVedEscape(QCDX_ADAPTER *a, PVOID buf, ULONG size, qct_escape_header_t *hdr) {
    if (!a || !buf || !hdr || hdr->headerSize != QCT_ESCAPE_HEADER_SIZE) {
        if (hdr) hdr->status = 1u;
        return STATUS_SUCCESS;
    }
    if (a->EnableIrisVpu < 2u || KeGetCurrentIrql() != PASSIVE_LEVEL) {
        hdr->status = 2u;
        return STATUS_SUCCESS;
    }
    if (!ExAcquireRundownProtection(&a->IrisVpuRundown)) {
        hdr->status = 2u;
        return STATUS_SUCCESS;
    }

    QCDX_IRIS_STATE *s = IrisEnsureState(a);
    if (!s) {
        ExReleaseRundownProtection(&a->IrisVpuRundown);
        hdr->status = 2u;
        return STATUS_SUCCESS;
    }

    uint32_t normCode = QCT_ESCAPE_VED_BASE | (hdr->escapeCode & QCT_ESCAPE_VED_SUBCODE_MASK);
    hdr->status = 1u;

    KeWaitForSingleObject(&s->Lock, Executive, KernelMode, FALSE, NULL);

    switch (normCode) {
    case QCT_ESCAPE_VED_SET_DBG_INFO: {
        if (size < QCT_VED_ESC_SET_DBG_INFO_SIZE) break;
        const dx_ved_esc_set_dbg_info_t *esc = (const dx_ved_esc_set_dbg_info_t *)buf;
        s->GlobalDbgLevel = esc->dbgLevel;
        s->GlobalDbgFlags = esc->dbgFlags;
        hdr->status = 0u;
        break;
    }

    case QCT_ESCAPE_VED_SET_TIMESTAMP_STORE: {
        if (size < QCT_VED_ESC_SET_TS_STORE_SIZE) break;
        const dx_ved_esc_set_timestamp_store_t *esc = (const dx_ved_esc_set_timestamp_store_t *)buf;
        if (esc->timestampSize < 8u) {
            hdr->status = 2u;
            break;
        }
        s->TimestampStoreVa = esc->timestampVa;
        s->TimestampStoreSize = esc->timestampSize;
        hdr->status = 0u;
        break;
    }

    case QCT_ESCAPE_VED_ENC_GET_EXT_CAPS: {
        if (size < QCT_VED_ESC_ENC_GET_EXT_CAPS_SIZE) break;
        dx_ved_esc_enc_get_ext_caps_t *esc = (dx_ved_esc_enc_get_ext_caps_t *)buf;
        ULONG w = esc->width ? esc->width : 1920u;
        ULONG h = esc->height ? esc->height : 1080u;
        if (esc->codec != DX_VED_CODEC_H264 &&
            esc->codec != DX_VED_CODEC_HEVC_8BIT &&
            esc->codec != DX_VED_CODEC_HEVC_10BIT) {
            esc->outStatus = 2u;
            hdr->status = 2u;
            break;
        }
        ULONG mbW = (w + 15u) / 16u;
        ULONG mbH = (h + 15u) / 16u;
        esc->maxMbCount = mbW * mbH;
        esc->minQp = 0xFFFFFFFFu;
        esc->maxQp = 0xFFFFFFFFu;
        esc->maxBitrateOrTiles = 0x200u;
        esc->bframeSupport = 1u;
        esc->sliceFlags = (esc->codec == DX_VED_CODEC_H264) ? 0x33u : 0x1Fu;
        esc->extCaps0 = 1u;
        esc->extCaps1 = 0u;
        esc->outStatus = 0u;
        hdr->status = 0u;
        break;
    }

    case QCT_ESCAPE_VED_SESSION_CREATE: {
        if (size < QCT_VED_ESC_SESSION_CREATE_SIZE) break;
        dx_ved_esc_session_create_t *esc = (dx_ved_esc_session_create_t *)buf;

        NTSTATUS bootSt = IrisBootLocked(a, s);
        if (!NT_SUCCESS(bootSt)) {
            hdr->status = 2u;
            break;
        }

        IRIS_SESSION *freeSess = NULL;
        ULONG slotIdx = 0u;
        for (ULONG i = 0; i < IRIS_MAX_SESSIONS; i++) {
            if (!s->Sessions[i].Active) {
                freeSess = &s->Sessions[i];
                slotIdx = i + 1u;
                break;
            }
        }
        if (!freeSess) {
            hdr->status = 2u;
            break;
        }

        RtlZeroMemory(freeSess, sizeof(*freeSess));
        freeSess->Active = TRUE;
        freeSess->Handle = slotIdx;
        freeSess->HfiSessionId = slotIdx;
        freeSess->IsEncode = (QCT_ESCAPE_ENGINE_INDEX(hdr->escapeCode) == QCT_VED_NODE_ENCODE);

        NTSTATUS openSt = IrisSendSessionSimpleCmd(s, freeSess, IRIS_HFI_CMD_OPEN,
                                                   IRIS_HFI_PORT_NONE, freeSess->HfiSessionId, TRUE, 300u);
        if (!NT_SUCCESS(openSt)) {
            RtlZeroMemory(freeSess, sizeof(*freeSess));
            hdr->status = 2u;
            break;
        }

        s->ActiveSessionCount++;
        esc->preamble.sessionHandle = slotIdx;
        esc->preamble.majorVersion = QCT_VED_API_MAJOR;
        esc->preamble.minorVersion = QCT_VED_API_MINOR;
        esc->preamble.recommendedEngineId = QCT_ESCAPE_ENGINE_INDEX(hdr->escapeCode);
        hdr->status = 0u;
        break;
    }

    case QCT_ESCAPE_VED_SESSION_DESTROY: {
        if (size < QCT_VED_ESC_SESSION_DESTROY_SIZE) break;
        dx_ved_esc_session_destroy_t *esc = (dx_ved_esc_session_destroy_t *)buf;
        if (esc->preamble.sessionHandle == 0ULL || esc->preamble.sessionHandle > IRIS_MAX_SESSIONS) {
            hdr->status = 2u;
            break;
        }
        /* Drain pending WorkerThread video commands before tearing down the session */
        if (InterlockedCompareExchange(&a->CpuBarriers, 0, 0) > 0) {
            KeReleaseMutex(&s->Lock, FALSE);
            for (ULONG waitMs = 0; waitMs < 50u && InterlockedCompareExchange(&a->CpuBarriers, 0, 0) > 0; waitMs++) {
                IrisSleepMs(1);
            }
            KeWaitForSingleObject(&s->Lock, Executive, KernelMode, FALSE, NULL);
        }
        IRIS_SESSION *sess = &s->Sessions[esc->preamble.sessionHandle - 1ULL];
        /* Idempotent teardown: succeed cleanly even if already destroyed */
        if (sess->Active) {
            IrisDestroySessionLocked(s, sess);
        }
        hdr->status = 0u;
        break;
    }

    case QCT_ESCAPE_VED_SESSION_SET_PROPERTY: {
        if (size < sizeof(dx_ved_esc_prop_hdr_t)) break;
        const dx_ved_esc_prop_hdr_t *ph = (const dx_ved_esc_prop_hdr_t *)buf;
        IRIS_SESSION *sess = IrisLookupSession(s, ph->preamble.sessionHandle);
        if (!sess) {
            hdr->status = 2u;
            break;
        }
        if (ph->propId == DX_VED_PROP_BUFFER_REQMT) {
            if (size < QCT_VED_ESC_PROP_BUF_REQMT_SIZE) break;
            hdr->status = 0u;
        } else if (ph->propId == DX_VED_PROP_DEC_SESSION_DESC) {
            if (size < QCT_VED_ESC_DEC_SESSION_DESC_SIZE) break;
            const dx_ved_esc_dec_session_desc_t *desc = (const dx_ved_esc_dec_session_desc_t *)buf;
            if (!IrisMapVedCodecToHfi(desc->codecType, FALSE) ||
                !QcdxIrisValidDimensionsPure(desc->width, desc->height)) {
                hdr->status = 2u;
                break;
            }
            sess->IsEncode = FALSE;
            sess->Codec = desc->codecType;
            sess->Width = QcdxIrisClampDim(desc->width, 1280u, 64u, DX_VED_MAX_WIDTH);
            sess->Height = QcdxIrisClampDim(desc->height, 720u, 64u, DX_VED_MAX_HEIGHT);
            sess->PixelFormat = desc->pixelFormat ? desc->pixelFormat : DX_VED_FMT_NV12;
            if (!NT_SUCCESS(IrisCalcDecIntBufSizes(sess)) ||
                !NT_SUCCESS(IrisAllocSessionInternalBufs(sess))) {
                hdr->status = 2u;
                break;
            }
            /* Defer HFI_CMD_START until OPB_CONFIG (0x2003) / VED_CMD_START_SESSION / first frame */
            sess->NeedsReconfig = TRUE;
            hdr->status = 0u;
        } else if (ph->propId == DX_VED_PROP_DEC_DPB_INFO) {
            if (size < QCT_VED_ESC_DEC_DPB_INFO_SIZE) break;
            const dx_ved_esc_dec_dpb_info_t *dpb = (const dx_ved_esc_dec_dpb_info_t *)buf;
            sess->NumDpbs = (dpb->numDpbs > 64u) ? 64u : dpb->numDpbs;
            sess->DynamicBufMode = dpb->dynamicBufModeOn;
            if (!sess->IsEncode && sess->Codec && !sess->Started) {
                (VOID)IrisCalcDecIntBufSizes(sess);
                (VOID)IrisAllocSessionInternalBufs(sess);
            }
            sess->NeedsReconfig = TRUE;
            hdr->status = 0u;
        } else if (ph->propId == DX_VED_PROP_DEC_YUV_CONFIG) {
            if (size < QCT_VED_ESC_DEC_YUV_CONFIG_SIZE) break;
            const dx_ved_esc_dec_yuv_config_t *yuv = (const dx_ved_esc_dec_yuv_config_t *)buf;
            if (!QcdxIrisValidDimensionsPure(yuv->width, yuv->height)) {
                hdr->status = 2u;
                break;
            }
            if (yuv->pixelFormat) sess->PixelFormat = yuv->pixelFormat;
            sess->Ubwc = yuv->compressedOrUbwc;
            if (yuv->width) sess->Width = QcdxIrisClampDim(yuv->width, sess->Width, 64u, DX_VED_MAX_WIDTH);
            if (yuv->height) sess->Height = QcdxIrisClampDim(yuv->height, sess->Height, 64u, DX_VED_MAX_HEIGHT);
            if (!sess->IsEncode && sess->Codec && !sess->InputStarted) {
                (VOID)IrisCalcDecIntBufSizes(sess);
                (VOID)IrisAllocSessionInternalBufs(sess);
            }
            sess->NeedsReconfig = TRUE;
            hdr->status = 0u;
        } else if (ph->propId == DX_VED_PROP_ENC_SESSION_DESC) {
            if (size < QCT_VED_ESC_ENC_SESSION_DESC_SIZE) break;
            const dx_ved_esc_enc_session_desc_t *enc = (const dx_ved_esc_enc_session_desc_t *)buf;
            if (!IrisMapVedCodecToHfi(enc->codecType, TRUE) ||
                !QcdxIrisValidDimensionsPure(enc->width, enc->height)) {
                /* e.g. AV1 encode not supported on vpu35_4v.mbn */
                hdr->status = 2u;
                break;
            }
            sess->IsEncode = TRUE;
            sess->Codec = enc->codecType;
            sess->Width = QcdxIrisClampDim(enc->width, 1280u, 96u, DX_VED_MAX_WIDTH);
            sess->Height = QcdxIrisClampDim(enc->height, 720u, 96u, DX_VED_MAX_HEIGHT);
            sess->PixelFormat = enc->pixelFormat ? enc->pixelFormat : DX_VED_FMT_NV12;
            sess->EncDesc = *enc;
            /* Parse encParams (+0x98..+0x157): profile, level, rcMode, bitrate, intraPeriod, fps */
            {
                const UCHAR *ep = enc->encParams;
                ULONG epProfile = QcdxIrisReadU32(ep + 0x00u);
                ULONG epLevel   = QcdxIrisReadU32(ep + 0x04u);
                ULONG epRc      = QcdxIrisReadU32(ep + 0x08u);
                ULONG epBitrate = QcdxIrisReadU32(ep + 0x0Cu);
                ULONG epIntra   = QcdxIrisReadU32(ep + 0x10u);
                ULONG epFpsNum  = QcdxIrisReadU32(ep + 0x14u);
                ULONG epFpsDen  = QcdxIrisReadU32(ep + 0x18u);
                if (epProfile) sess->EncProfile = epProfile;
                if (epLevel)   sess->EncLevel = epLevel;
                if (epRc)      sess->EncRcMode = epRc;
                if (epBitrate) sess->EncBitrate = epBitrate;
                if (epIntra)   sess->EncIntraPeriod = epIntra;
                if (epFpsNum)  sess->FpsNum = epFpsNum;
                if (epFpsDen)  sess->FpsDen = epFpsDen;
            }
            if (!NT_SUCCESS(IrisCalcEncIntBufSizes(sess)) ||
                !NT_SUCCESS(IrisAllocSessionInternalBufs(sess))) {
                hdr->status = 2u;
                break;
            }
            sess->NeedsReconfig = TRUE;
            hdr->status = 0u;
        } else if (ph->propId == DX_VED_PROP_ENC_FULL_CONFIG) {
            if (size < QCT_VED_ESC_ENC_FULL_CONFIG_SIZE) break;
            const dx_ved_esc_enc_full_config_t *cfg = (const dx_ved_esc_enc_full_config_t *)buf;
            ULONG cfgCodec = QcdxIrisReadU32(cfg->encConfig + 0x88u);
            ULONG cfgProfile = QcdxIrisReadU32(cfg->encConfig + 0xA8u);
            ULONG cfgLevel = QcdxIrisReadU32(cfg->encConfig + 0xACu);
            ULONG cfgRc = QcdxIrisReadU32(cfg->encConfig + 0x08u);
            ULONG cfgBitrate = QcdxIrisReadU32(cfg->encConfig + 0x0Cu);
            if (cfgCodec && IrisMapVedCodecToHfi(cfgCodec, TRUE)) {
                sess->IsEncode = TRUE;
                sess->Codec = cfgCodec;
            }
            if (cfgProfile) sess->EncProfile = cfgProfile;
            if (cfgLevel) sess->EncLevel = cfgLevel;
            if (cfgRc) sess->EncRcMode = cfgRc;
            if (cfgBitrate) sess->EncBitrate = cfgBitrate;
            if (sess->IsEncode && sess->Codec) {
                if (!sess->Started) {
                    (VOID)IrisCalcEncIntBufSizes(sess);
                    (VOID)IrisAllocSessionInternalBufs(sess);
                    if (!NT_SUCCESS(IrisConfigureAndStartSession(s, sess))) {
                        hdr->status = 2u;
                        break;
                    }
                } else {
                    (VOID)IrisConfigureSessionProps(s, sess, FALSE);
                }
            }
            hdr->status = 0u;
        } else {
            hdr->status = 2u;
        }
        break;
    }

    case QCT_ESCAPE_VED_SESSION_GET_PROPERTY: {
        if (size < sizeof(dx_ved_esc_prop_hdr_t)) break;
        const dx_ved_esc_prop_hdr_t *ph = (const dx_ved_esc_prop_hdr_t *)buf;
        IRIS_SESSION *sess = IrisLookupSession(s, ph->preamble.sessionHandle);
        if (!sess) {
            hdr->status = 2u;
            break;
        }
        if (ph->propId == DX_VED_PROP_BUFFER_REQMT) {
            if (size < QCT_VED_ESC_PROP_BUF_REQMT_SIZE) break;
            dx_ved_esc_prop_buf_reqmt_t *esc = (dx_ved_esc_prop_buf_reqmt_t *)buf;
            ULONG fmt = esc->reqmt.pixelFormat ? esc->reqmt.pixelFormat
                        : (sess->PixelFormat ? sess->PixelFormat : DX_VED_FMT_NV12);
            IrisFillBufferReqmt(sess, fmt, &esc->reqmt);
            hdr->status = 0u;
        } else if (ph->propId == DX_VED_PROP_DEC_SESSION_DESC) {
            if (size < QCT_VED_ESC_DEC_SESSION_DESC_SIZE) break;
            dx_ved_esc_dec_session_desc_t *desc = (dx_ved_esc_dec_session_desc_t *)buf;
            desc->codecType = sess->Codec;
            desc->width = sess->Width;
            desc->height = sess->Height;
            desc->pixelFormat = sess->PixelFormat;
            hdr->status = 0u;
        } else if (ph->propId == DX_VED_PROP_DEC_DPB_INFO) {
            if (size < QCT_VED_ESC_DEC_DPB_INFO_SIZE) break;
            dx_ved_esc_dec_dpb_info_t *dpb = (dx_ved_esc_dec_dpb_info_t *)buf;
            dpb->numDpbs = sess->NumDpbs ? sess->NumDpbs : 8u;
            dpb->dynamicBufModeOn = sess->DynamicBufMode;
            hdr->status = 0u;
        } else if (ph->propId == DX_VED_PROP_ENC_SESSION_DESC) {
            if (size < QCT_VED_ESC_ENC_SESSION_DESC_SIZE) break;
            dx_ved_esc_enc_session_desc_t *encOut = (dx_ved_esc_enc_session_desc_t *)buf;
            encOut->codecType = sess->Codec;
            encOut->width = sess->Width;
            encOut->height = sess->Height;
            encOut->pixelFormat = sess->PixelFormat;
            RtlCopyMemory(encOut->encParams, sess->EncDesc.encParams, sizeof(encOut->encParams));
            hdr->status = 0u;
        } else if (ph->propId == DX_VED_PROP_ENC_FULL_CONFIG) {
            if (size < QCT_VED_ESC_ENC_FULL_CONFIG_SIZE) break;
            dx_ved_esc_enc_full_config_t *cfg = (dx_ved_esc_enc_full_config_t *)buf;
            RtlZeroMemory(cfg->encConfig, sizeof(cfg->encConfig));
            RtlZeroMemory(cfg->portReqmts, sizeof(cfg->portReqmts));
            RtlCopyMemory(cfg->encConfig, &sess->EncDesc.codecType,
                          sizeof(dx_ved_esc_enc_session_desc_t) - offsetof(dx_ved_esc_enc_session_desc_t, codecType));
            /* 4 port requirements: 0=Input YUV, 1=Output Bitstream, 2=Recon/Ref, 3=Metadata */
            cfg->portReqmts[0].slotPropId = DX_VED_PROP_BUFFER_REQMT;
            IrisFillBufferReqmt(sess, sess->PixelFormat ? sess->PixelFormat : DX_VED_FMT_NV12,
                                &cfg->portReqmts[0].reqmt);
            cfg->portReqmts[1].slotPropId = DX_VED_PROP_BUFFER_REQMT;
            IrisFillBufferReqmt(sess, DX_VED_FMT_BITSTREAM, &cfg->portReqmts[1].reqmt);
            cfg->portReqmts[2].slotPropId = DX_VED_PROP_BUFFER_REQMT;
            IrisFillBufferReqmt(sess, sess->PixelFormat ? sess->PixelFormat : DX_VED_FMT_NV12,
                                &cfg->portReqmts[2].reqmt);
            cfg->portReqmts[3].slotPropId = DX_VED_PROP_BUFFER_REQMT;
            IrisFillBufferReqmt(sess, DX_VED_FMT_BITSTREAM, &cfg->portReqmts[3].reqmt);
            cfg->portReqmts[3].reqmt.size[0] = 0x10000u;
            cfg->portReqmts[3].reqmt.stride[0] = 0x10000u;
            hdr->status = 0u;
        } else {
            hdr->status = 2u;
        }
        break;
    }

    case QCT_ESCAPE_VED_SESSION_SET_DBG_INFO: {
        if (size < QCT_VED_ESC_SESSION_SET_DBG_SIZE) break;
        const dx_ved_esc_session_set_dbg_info_t *esc = (const dx_ved_esc_session_set_dbg_info_t *)buf;
        IRIS_SESSION *sess = IrisLookupSession(s, esc->preamble.sessionHandle);
        if (!sess) {
            hdr->status = 2u;
            break;
        }
        RtlCopyMemory(sess->DebugTag, esc->debugTag, sizeof(sess->DebugTag));
        sess->DebugTag[sizeof(sess->DebugTag) - 1u] = '\0';
        sess->DebugFlag = esc->debugFlag;
        hdr->status = 0u;
        break;
    }

    case QCT_ESCAPE_VED_GET_NEXT_EVT: {
        if (size < QCT_VED_ESC_GET_NEXT_EVT_SIZE) break;
        dx_ved_esc_get_next_evt_t *esc = (dx_ved_esc_get_next_evt_t *)buf;
        IRIS_SESSION *sess = IrisLookupSession(s, esc->preamble.sessionHandle);
        if (!sess) {
            hdr->status = 2u;
            break;
        }
        /* Opportunistically drain any pending HFI messages before dequeuing */
        if (s->State == 2u) {
            BOOLEAN dummyOk = FALSE;
            (VOID)IrisDrainMessages(s, sess->HfiSessionId, 0u, 0u, 0u, &dummyOk, sess);
        }
        esc->evtType = DX_VED_EVT_NONE;
        esc->evtFlags = 0u;
        RtlZeroMemory(esc->evtPayload, sizeof(esc->evtPayload));
        if (sess->EvtCount > 0u) {
            const IRIS_SESSION_EVT *ev = &sess->Evts[sess->EvtHead];
            esc->evtType = ev->Type;
            esc->evtFlags = ev->Flags;
            if (ev->PayloadSize > 0u) {
                ULONG cp = (ev->PayloadSize <= sizeof(esc->evtPayload))
                           ? ev->PayloadSize : (ULONG)sizeof(esc->evtPayload);
                RtlCopyMemory(esc->evtPayload, ev->Payload, cp);
            }
            sess->EvtHead = (sess->EvtHead + 1u) % IRIS_MAX_EVENTS;
            sess->EvtCount--;
        } else if ((esc->preamble.flags & 1u) != 0u && sess->PendingFenceSignals > 0u) {
            esc->evtType = DX_VED_EVT_FENCE_SIGNALED;
            sess->PendingFenceSignals--;
        }
        hdr->status = 0u;
        break;
    }

    case QCT_ESCAPE_VED_SESSION_POWER_IND: {
        if (size < QCT_VED_ESC_POWER_IND_SIZE) break;
        const dx_ved_esc_session_power_ind_t *esc = (const dx_ved_esc_session_power_ind_t *)buf;
        IRIS_SESSION *sess = IrisLookupSession(s, esc->preamble.sessionHandle);
        if (!sess) {
            hdr->status = 2u;
            break;
        }
        sess->FpsNum = esc->fpsNum;
        sess->FpsDen = esc->fpsDen ? esc->fpsDen : 1u;
        hdr->status = 0u;
        break;
    }

    default:
        hdr->status = 1u;
        break;
    }

    KeReleaseMutex(&s->Lock, FALSE);
    ExReleaseRundownProtection(&a->IrisVpuRundown);
    return STATUS_SUCCESS;
}

static NTSTATUS IrisStageBufferDesc(QCDX_ADAPTER *a, ULONGLONG root,
                                    const dx_ved_buf_desc_t *desc,
                                    ULONG fallbackBytes, BOOLEAN isInput,
                                    IRIS_DMA_BUF *stagingBuf,
                                    PVOID *userCpuOut, PMDL *userMdlOut,
                                    ULONGLONG *dmaPhysOut, ULONG *bytesOut) {
    *userCpuOut = NULL;
    *userMdlOut = NULL;
    *dmaPhysOut = 0ULL;
    *bytesOut = 0u;

    ULONG bytes = desc->size ? desc->size : fallbackBytes;
    if (!desc->gpuVa || !bytes || bytes > IRIS_MAX_DMA_ALLOC_BYTES) {
        return STATUS_INVALID_PARAMETER;
    }
    ULONGLONG va = desc->gpuVa + (ULONGLONG)desc->offset;
    if (va < desc->gpuVa) {
        return STATUS_INVALID_PARAMETER;
    }

    PVOID userCpu = NULL;
    PMDL userMdl = NULL;
    ULONGLONG contigPhys32 = 0ULL;
    NTSTATUS st = STATUS_SUCCESS;

    if (va >= QCDX_VIDEO_VA_BASE && va < QCDX_VIDEO_VA_END) {
        st = QcdxMapVideoVaCpu(a, root, va, bytes, &userCpu, &userMdl);
    } else if (va >= QCDX_SEGMENT_ADDRESS &&
        va - QCDX_SEGMENT_ADDRESS < a->Memory.Segment.Size &&
        bytes <= a->Memory.Segment.Size - (va - QCDX_SEGMENT_ADDRESS) &&
        a->Memory.Segment.Cpu) {
        ULONGLONG segOff = va - QCDX_SEGMENT_ADDRESS;
        userCpu = a->Memory.Segment.Cpu + (SIZE_T)segOff;
        ULONGLONG segPhys = a->Memory.Segment.Physical + segOff;
        if (QcdxIrisDmaWindowValidPure(segPhys, bytes)) {
            contigPhys32 = segPhys;
        }
    } else if (va >= QCDX_SHARED_ADDRESS &&
               va - QCDX_SHARED_ADDRESS < a->Memory.Shared.Bytes &&
               bytes <= a->Memory.Shared.Bytes - (va - QCDX_SHARED_ADDRESS)) {
        st = QcdxMapSharedCpu(a, va, bytes, &userCpu, &userMdl);
    } else {
        st = QcdxMapUserGpuVaForVideo(a, root, va, bytes, &userCpu, &userMdl, &contigPhys32);
    }
    if (!NT_SUCCESS(st)) {
        return st;
    }

    /* Always bounce through MmWriteCombined 32-bit VPU DMA staging buffers to guarantee
     * ARM64 non-coherent DRAM visibility (no stale CPU L1/L2 cache lines) and 256B tail padding. */
    (VOID)contigPhys32;
    ULONG allocBytes = isInput ? ((bytes + 255u) & ~255u) : bytes;
    st = IrisEnsureStagingBuf(stagingBuf, allocBytes);
    if (!NT_SUCCESS(st)) {
        if (userMdl) {
            MmUnmapLockedPages(userCpu, userMdl);
            IoFreeMdl(userMdl);
        }
        return st;
    }
    if (isInput) {
        RtlCopyMemory(stagingBuf->Cpu, userCpu, bytes);
        if (allocBytes > bytes) {
            RtlZeroMemory(stagingBuf->Cpu + bytes, allocBytes - bytes);
        }
        KeMemoryBarrier();
    } else {
        RtlZeroMemory(stagingBuf->Cpu, allocBytes);
        KeMemoryBarrier();
    }
    *dmaPhysOut = stagingBuf->Phys;

    *userCpuOut = userCpu;
    *userMdlOut = userMdl;
    *bytesOut = bytes;
    return STATUS_SUCCESS;
}

static NTSTATUS IrisExecuteFrameSubmit(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s,
                                       IRIS_SESSION *sess, ULONGLONG root,
                                       const dx_ved_buf_desc_t *inDesc,
                                       const dx_ved_buf_desc_t *outDesc,
                                       ULONG inBytesHint, ULONG outBytesHint,
                                       BOOLEAN isEncode) {
    if (!sess || !sess->Active) return STATUS_INVALID_HANDLE;
    if (sess->SessionErrored) return STATUS_UNSUCCESSFUL;
    if (!sess->InputStarted && !sess->Started) {
        NTSTATUS st = IrisConfigureAndStartSession(s, sess);
        if (!NT_SUCCESS(st)) {
            QcdxTraceRecord(a, 0xF8u, 0u, s->LastMsgType, s->LastMsgFlags, st);
            return st;
        }
    }

    PVOID inCpu = NULL, outCpu = NULL;
    PMDL inMdl = NULL, outMdl = NULL;
    ULONGLONG inPhys = 0ULL, outPhys = 0ULL;
    ULONG inBytes = 0u, outBytes = 0u;

    NTSTATUS st = IrisStageBufferDesc(a, root, inDesc, inBytesHint, TRUE,
                                      &sess->StagingIn, &inCpu, &inMdl, &inPhys, &inBytes);
    if (!NT_SUCCESS(st)) {
        QcdxTraceRecord(a, 0xF8u, 2u, (ULONG)inDesc->gpuVa, inBytesHint, st);
        return st;
    }

    if (!isEncode) {
        BOOLEAN outIsUbwc = FALSE;
        ULONG outPitch = 0u, outYScan = 0u, outAllocBytes = 0u, outDbg0 = 0u, outDbg1 = 0u;
        if (QcdxQueryVideoAllocLayout(a, outDesc->gpuVa, &outIsUbwc, &outPitch,
                                      &outYScan, &outAllocBytes, &outDbg0, &outDbg1)) {
            sess->OutIsUbwc = outIsUbwc;
            sess->OutAllocPitch = outPitch;
            sess->OutAllocYScanlines = outYScan;
            if (outAllocBytes > outBytesHint && outAllocBytes <= IRIS_MAX_DMA_ALLOC_BYTES) {
                outBytesHint = outAllocBytes;
            }
            if (!sess->OutputStarted) {
                QcdxTraceRecord(a, 0xF8u, 7u, outDbg0, outDbg1,
                                (NTSTATUS)((outIsUbwc ? 0x80000000u : 0u) | (outAllocBytes & 0x7FFFFFFFu)));
            }
        }
    }

    st = IrisStageBufferDesc(a, root, outDesc, outBytesHint, FALSE,
                             &sess->StagingOut, &outCpu, &outMdl, &outPhys, &outBytes);
    if (!NT_SUCCESS(st)) {
        QcdxTraceRecord(a, 0xF8u, 3u, (ULONG)outDesc->gpuVa, outBytesHint, st);
        if (inMdl) {
            MmUnmapLockedPages(inCpu, inMdl);
            IoFreeMdl(inMdl);
        }
        return st;
    }

    sess->LastOutFilledLen = 0u;
    sess->LastOutFilledOffset = 0u;
    sess->InputBufDone = FALSE;
    sess->OutputBufDone = FALSE;
    sess->PscPending = FALSE;
    sess->FramesSubmitted++;

    if (!isEncode) {
        /*
         * SM8750 vpu35_4v.mbn Two-Phase Decode:
         *   - Before Phase 2 (OutputStarted == FALSE): queue ONLY HFI_BUFFER_BITSTREAM on
         *     PORT_BITSTREAM so FW parses SPS/PPS and delivers HFI_CMD_SETTINGS_CHANGE.
         *     Then run IrisStartDecodeOutputPort (OPB_ENABLE + COLOR_FORMAT + LINEAR_STRIDE +
         *     RESUME(PSC) + SUBSCRIBE(RAW) + echo PSC props + START(RAW) + DPB[0..3]),
         *     ensure StagingOut fits OutStrideY*OutScanlineY*3/2, and queue HFI_BUFFER_RAW!
         *   - Once OutputStarted == TRUE: queue HFI_BUFFER_RAW then HFI_BUFFER_BITSTREAM.
         */
        ULONG inBufTotal = (inBytes + 255u) & ~255u;
        if (sess->StagingIn.Bytes < inBufTotal) inBufTotal = sess->StagingIn.Bytes;

        if (!sess->OutputStarted) {
            UCHAR inPkt[160];
            RtlZeroMemory(inPkt, sizeof(inPkt));
            IRIS_HFI_HEADER *ih = (IRIS_HFI_HEADER *)inPkt;
            ih->Size = sizeof(IRIS_HFI_HEADER);
            ih->SessionId = sess->HfiSessionId;
            ih->HeaderId = s->HeaderId++;

            IRIS_HFI_BUFFER hfiIn;
            RtlZeroMemory(&hfiIn, sizeof(hfiIn));
            hfiIn.Type = IRIS_HFI_BUF_BIN;
            hfiIn.Index = 0u;
            hfiIn.BaseAddress = inPhys;
            hfiIn.BufferSize = inBufTotal;
            hfiIn.DataOffset = 0u;
            hfiIn.DataSize = inBytes;
            hfiIn.Timestamp = sess->LastTimestamp;
            hfiIn.Flags = IRIS_HFI_BUF_FLAG_CB_NON_SECURE;
            IrisAppendPkt(ih, IRIS_HFI_CMD_BUFFER, IRIS_HFI_HOST_INTR_REQUIRED,
                          IRIS_HFI_PAYLOAD_STRUCTURE, IRIS_HFI_PORT_BITSTREAM,
                          &s->PacketId, &hfiIn, sizeof(hfiIn));

            st = IrisQueueWrite(s, ih, ih->Size);
            if (NT_SUCCESS(st)) {
                BOOLEAN pscOk = FALSE;
                st = IrisDrainMessages(s, sess->HfiSessionId, IRIS_HFI_CMD_SETTINGS_CHANGE,
                                       0u, 150u, &pscOk, sess);
                if (NT_SUCCESS(st) || sess->PscPending) {
                    st = IrisStartDecodeOutputPort(a, s, sess);
                }
                if (NT_SUCCESS(st) && sess->OutputStarted) {
                    ULONG hfiRawBytes = sess->OutFrameBytes ? sess->OutFrameBytes : outBytes;
                    if (outBytes > hfiRawBytes && outBytes <= IRIS_MAX_DMA_ALLOC_BYTES) {
                        hfiRawBytes = outBytes;
                    }
                    if (hfiRawBytes > sess->StagingOut.Bytes) {
                        st = IrisEnsureStagingBuf(&sess->StagingOut, hfiRawBytes);
                        if (NT_SUCCESS(st)) {
                            RtlZeroMemory(sess->StagingOut.Cpu, hfiRawBytes);
                            KeMemoryBarrier();
                            outPhys = sess->StagingOut.Phys;
                        }
                    }
                    if (NT_SUCCESS(st)) {
                        UCHAR outPkt[160];
                        RtlZeroMemory(outPkt, sizeof(outPkt));
                        IRIS_HFI_HEADER *oh = (IRIS_HFI_HEADER *)outPkt;
                        oh->Size = sizeof(IRIS_HFI_HEADER);
                        oh->SessionId = sess->HfiSessionId;
                        oh->HeaderId = s->HeaderId++;

                        IRIS_HFI_BUFFER hfiOut;
                        RtlZeroMemory(&hfiOut, sizeof(hfiOut));
                        hfiOut.Type = IRIS_HFI_BUF_RAW;
                        hfiOut.Index = 0u;
                        hfiOut.BaseAddress = outPhys;
                        hfiOut.BufferSize = hfiRawBytes;
                        hfiOut.DataOffset = 0u;
                        hfiOut.DataSize = 0u;
                        hfiOut.Flags = IRIS_HFI_BUF_FLAG_CB_NON_SECURE;
                        IrisAppendPkt(oh, IRIS_HFI_CMD_BUFFER, IRIS_HFI_HOST_INTR_REQUIRED,
                                      IRIS_HFI_PAYLOAD_STRUCTURE, IRIS_HFI_PORT_RAW,
                                      &s->PacketId, &hfiOut, sizeof(hfiOut));
                        st = IrisQueueWrite(s, oh, oh->Size);
                        if (NT_SUCCESS(st)) {
                            BOOLEAN ok = FALSE;
                            st = IrisDrainMessages(s, sess->HfiSessionId, IRIS_HFI_CMD_BUFFER,
                                                   0u, 150u, &ok, sess);
                        }
                    }
                }
            }
        } else {
            ULONG hfiRawBytes = sess->OutFrameBytes ? sess->OutFrameBytes : outBytes;
            if (outBytes > hfiRawBytes && outBytes <= IRIS_MAX_DMA_ALLOC_BYTES) {
                hfiRawBytes = outBytes;
            }
            if (hfiRawBytes > sess->StagingOut.Bytes) {
                st = IrisEnsureStagingBuf(&sess->StagingOut, hfiRawBytes);
                if (NT_SUCCESS(st)) {
                    RtlZeroMemory(sess->StagingOut.Cpu, hfiRawBytes);
                    KeMemoryBarrier();
                    outPhys = sess->StagingOut.Phys;
                }
            }
            if (NT_SUCCESS(st)) {
                UCHAR cmdBuf[256];
                RtlZeroMemory(cmdBuf, sizeof(cmdBuf));
                IRIS_HFI_HEADER *hdr = (IRIS_HFI_HEADER *)cmdBuf;
                hdr->Size = sizeof(IRIS_HFI_HEADER);
                hdr->SessionId = sess->HfiSessionId;
                hdr->HeaderId = s->HeaderId++;

                IRIS_HFI_BUFFER hfiOut;
                RtlZeroMemory(&hfiOut, sizeof(hfiOut));
                hfiOut.Type = IRIS_HFI_BUF_RAW;
                hfiOut.Index = 0u;
                hfiOut.BaseAddress = outPhys;
                hfiOut.BufferSize = hfiRawBytes;
                hfiOut.Flags = IRIS_HFI_BUF_FLAG_CB_NON_SECURE;

                IRIS_HFI_BUFFER hfiIn;
                RtlZeroMemory(&hfiIn, sizeof(hfiIn));
                hfiIn.Type = IRIS_HFI_BUF_BIN;
                hfiIn.Index = 0u;
                hfiIn.BaseAddress = inPhys;
                hfiIn.BufferSize = inBufTotal;
                hfiIn.DataSize = inBytes;
                hfiIn.Timestamp = sess->LastTimestamp;
                hfiIn.Flags = IRIS_HFI_BUF_FLAG_CB_NON_SECURE;

                IrisAppendPkt(hdr, IRIS_HFI_CMD_BUFFER, IRIS_HFI_HOST_INTR_REQUIRED,
                              IRIS_HFI_PAYLOAD_STRUCTURE, IRIS_HFI_PORT_RAW,
                              &s->PacketId, &hfiOut, sizeof(hfiOut));
                IrisAppendPkt(hdr, IRIS_HFI_CMD_BUFFER, IRIS_HFI_HOST_INTR_REQUIRED,
                              IRIS_HFI_PAYLOAD_STRUCTURE, IRIS_HFI_PORT_BITSTREAM,
                              &s->PacketId, &hfiIn, sizeof(hfiIn));

                st = IrisQueueWrite(s, hdr, hdr->Size);
                if (NT_SUCCESS(st)) {
                    BOOLEAN ok = FALSE;
                    st = IrisDrainMessages(s, sess->HfiSessionId, IRIS_HFI_CMD_BUFFER,
                                           0u, 150u, &ok, sess);
                    if (sess->PscPending && !sess->OutputBufDone) {
                        (VOID)IrisStartDecodeOutputPort(a, s, sess);
                        st = IrisDrainMessages(s, sess->HfiSessionId, IRIS_HFI_CMD_BUFFER,
                                               0u, 150u, &ok, sess);
                    }
                }
            }
        }

        if (!sess->OutputBufDone && sess->OutputStarted && s->State == 2u) {
            /* Flush standalone IDR frame from FW reorder DPB into queued HFI_BUFFER_RAW */
            UCHAR drainBuf[96];
            RtlZeroMemory(drainBuf, sizeof(drainBuf));
            IRIS_HFI_HEADER *dh = (IRIS_HFI_HEADER *)drainBuf;
            dh->Size = sizeof(IRIS_HFI_HEADER);
            dh->SessionId = sess->HfiSessionId;
            dh->HeaderId = s->HeaderId++;
            IrisAppendPkt(dh, IRIS_HFI_CMD_DRAIN,
                          IRIS_HFI_HOST_RESPONSE_REQUIRED | IRIS_HFI_HOST_INTR_REQUIRED | IRIS_HFI_HOST_NON_DISCARDABLE,
                          IRIS_HFI_PAYLOAD_NONE, IRIS_HFI_PORT_BITSTREAM, &s->PacketId, NULL, 0u);
            if (NT_SUCCESS(IrisQueueWrite(s, dh, dh->Size))) {
                BOOLEAN ok = FALSE;
                st = IrisDrainMessages(s, sess->HfiSessionId, IRIS_HFI_CMD_BUFFER, 0u, 200u, &ok, sess);
                (VOID)IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_RESUME,
                                               IRIS_HFI_PORT_BITSTREAM,
                                               IRIS_HFI_CMD_DRAIN, TRUE, 100u);
            }
        }
    } else {
        UCHAR cmdBuf[256];
        RtlZeroMemory(cmdBuf, sizeof(cmdBuf));
        IRIS_HFI_HEADER *hdr = (IRIS_HFI_HEADER *)cmdBuf;
        hdr->Size = sizeof(IRIS_HFI_HEADER);
        hdr->SessionId = sess->HfiSessionId;
        hdr->HeaderId = s->HeaderId++;

        IRIS_HFI_BUFFER hfiOut;
        RtlZeroMemory(&hfiOut, sizeof(hfiOut));
        hfiOut.Type = IRIS_HFI_BUF_BIN;
        hfiOut.Index = 0u;
        hfiOut.BaseAddress = outPhys;
        hfiOut.BufferSize = outBytes;
        hfiOut.Flags = IRIS_HFI_BUF_FLAG_CB_NON_SECURE;

        IRIS_HFI_BUFFER hfiIn;
        RtlZeroMemory(&hfiIn, sizeof(hfiIn));
        hfiIn.Type = IRIS_HFI_BUF_RAW;
        hfiIn.Index = 0u;
        hfiIn.BaseAddress = inPhys;
        hfiIn.BufferSize = inBytes;
        hfiIn.DataSize = inBytes;
        hfiIn.Timestamp = sess->LastTimestamp;
        hfiIn.Flags = IRIS_HFI_BUF_FLAG_CB_NON_SECURE;

        IrisAppendPkt(hdr, IRIS_HFI_CMD_BUFFER, IRIS_HFI_HOST_INTR_REQUIRED,
                      IRIS_HFI_PAYLOAD_STRUCTURE, IRIS_HFI_PORT_BITSTREAM,
                      &s->PacketId, &hfiOut, sizeof(hfiOut));
        IrisAppendPkt(hdr, IRIS_HFI_CMD_BUFFER, IRIS_HFI_HOST_INTR_REQUIRED,
                      IRIS_HFI_PAYLOAD_STRUCTURE, IRIS_HFI_PORT_RAW,
                      &s->PacketId, &hfiIn, sizeof(hfiIn));

        st = IrisQueueWrite(s, hdr, hdr->Size);
        if (NT_SUCCESS(st)) {
            BOOLEAN ok = FALSE;
            st = IrisDrainMessages(s, sess->HfiSessionId, IRIS_HFI_CMD_BUFFER, 0u, 150u, &ok, sess);
        }
    }

    if (NT_SUCCESS(st)) {
        sess->FramesCompleted++;
    }
    ULONG ySample = 0u;
    if (outCpu && sess->StagingOut.Cpu) {
        KeMemoryBarrier();
        if (outBytes >= 4u) {
            RtlCopyMemory(&ySample, sess->StagingOut.Cpu, sizeof(ySample));
        }
        if (NT_SUCCESS(st) || sess->OutputBufDone || ySample != 0u) {
            ULONG copyLen = (sess->LastOutFilledLen && sess->LastOutFilledLen <= outBytes)
                            ? sess->LastOutFilledLen : outBytes;
            if (copyLen > sess->StagingOut.Bytes) copyLen = sess->StagingOut.Bytes;
            RtlCopyMemory(outCpu, sess->StagingOut.Cpu, copyLen);
            KeMemoryBarrier();
        }
    }

    QcdxTraceRecord(a, 0xF9u, s->LastMsgType, s->LastMsgFlags, ySample,
                    (NTSTATUS)((sess->OutputStarted ? 8u : 0u) |
                               (sess->OutputBufDone ? 4u : 0u) |
                               (sess->InputBufDone ? 2u : 0u) |
                               (sess->PscReceived ? 1u : 0u)));

    if (isEncode && NT_SUCCESS(st)) {
        dx_ved_evt_encode_done_t encEvt;
        RtlZeroMemory(&encEvt, sizeof(encEvt));
        encEvt.flags = 0x5u; /* outputAvailable | inputReleased */
        encEvt.outputBfr = outDesc->gpuVa;
        encEvt.filledOffset = sess->LastOutFilledOffset;
        encEvt.filledLen = sess->LastOutFilledLen;
        encEvt.frameType = sess->LastFrameType ? sess->LastFrameType : 8u;
        encEvt.pts = sess->LastTimestamp;
        encEvt.dts = sess->LastTimestamp;
        encEvt.inputBfr = inDesc->gpuVa;
        IrisSessionPushEvent(sess, DX_VED_EVT_ENCODE_DONE, 0u, &encEvt, sizeof(encEvt));
    }
    if (NT_SUCCESS(st)) {
        sess->PendingFenceSignals++;
    }

    if (outMdl) {
        MmUnmapLockedPages(outCpu, outMdl);
        IoFreeMdl(outMdl);
    }
    if (inMdl) {
        MmUnmapLockedPages(inCpu, inMdl);
        IoFreeMdl(inMdl);
    }
    QcdxTraceRecord(a, 0xF8u, 4u, inBytes, sess->LastOutFilledLen, st);
    return st;
}

static NTSTATUS IrisExecuteDirectVedCmd(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s,
                                        ULONGLONG root, ULONG node,
                                        const UCHAR *cmdBytes, ULONG cmdAvail) {
    if (cmdAvail < sizeof(ved_cmd_hdr_t)) {
        return STATUS_INVALID_PARAMETER;
    }
    const ved_cmd_hdr_t *ch = (const ved_cmd_hdr_t *)cmdBytes;
    if (ch->major != QCT_VED_API_MAJOR || ch->minor != QCT_VED_API_MINOR ||
        ch->cmdSize < sizeof(ved_cmd_hdr_t) || ch->cmdSize > cmdAvail) {
        return STATUS_INVALID_PARAMETER;
    }

    if (ch->cmdId == VED_CMD_BATCH) {
        uint32_t numCmds = 0u, off = 0u, cmdEnd = 0u;
        if (!QcdxIrisParseBatchHeaderPure(cmdBytes, cmdAvail, &numCmds, &off, &cmdEnd)) {
            return STATUS_INVALID_PARAMETER;
        }
        uint32_t idx = 0u;
        while (off + sizeof(ved_cmd_hdr_t) <= cmdEnd && (numCmds == 0u || idx < numCmds)) {
            const ved_cmd_hdr_t *sub = (const ved_cmd_hdr_t *)(cmdBytes + off);
            if (sub->cmdSize < sizeof(ved_cmd_hdr_t) || sub->cmdSize > cmdEnd - off) {
                return STATUS_INVALID_PARAMETER;
            }
            if (sub->cmdId != VED_CMD_BATCH) {
                NTSTATUS st = IrisExecuteDirectVedCmd(a, s, root, node, cmdBytes + off, sub->cmdSize);
                if (!NT_SUCCESS(st)) return st;
            }
            off += sub->cmdSize;
            idx++;
        }
        return STATUS_SUCCESS;
    }

    IRIS_SESSION *sess = IrisLookupSession(s, ch->sessionHandle);
    if (!sess) {
        return STATUS_INVALID_HANDLE;
    }

    switch (ch->cmdId) {
    case VED_CMD_START_SESSION: {
        NTSTATUS st = IrisConfigureAndStartSession(s, sess);
        if (!NT_SUCCESS(st)) {
            QcdxTraceRecord(a, 0xF8u, 0u, s->LastMsgType, s->LastMsgFlags, st);
        }
        return st;
    }

    case VED_CMD_STOP_SESSION:
        if (sess->InputStarted || sess->Started) {
            NTSTATUS st = IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_STOP, IRIS_HFI_PORT_BITSTREAM, 0u, FALSE, 200u);
            if (!sess->IsEncode && sess->OutputStarted) {
                (VOID)IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_STOP, IRIS_HFI_PORT_RAW, 0u, FALSE, 200u);
            }
            sess->InputStarted = FALSE;
            sess->OutputStarted = FALSE;
            sess->Started = FALSE;
            return st;
        }
        return STATUS_SUCCESS;

    case VED_CMD_EOS_COMPLETE:
        (VOID)IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_DRAIN, IRIS_HFI_PORT_BITSTREAM, 0u, FALSE, 200u);
        IrisSessionPushEvent(sess, DX_VED_EVT_EOS_COMPLETE, 0u, NULL, 0u);
        return STATUS_SUCCESS;

    case VED_CMD_FLUSH:
        (VOID)IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_STOP, IRIS_HFI_PORT_BITSTREAM, 0u, FALSE, 200u);
        IrisSessionPushEvent(sess, DX_VED_EVT_FLUSH_DONE, 0u, NULL, 0u);
        return STATUS_SUCCESS;

    case VED_CMD_SET_INTERNAL_BUFFERS: {
        if (ch->cmdSize < 0x70u) return STATUS_INVALID_PARAMETER;
        /* Capture up to 4 internal buffer slots if user supplied non-zero VAs at +0x40..+0x6F */
        for (ULONG i = 0u; i < 4u; i++) {
            ULONGLONG va = 0ULL;
            RtlCopyMemory(&va, cmdBytes + 0x40u + i * 8u, sizeof(va));
            ULONG sz = QcdxIrisReadU32(cmdBytes + 0x60u + i * 4u);
            if (va != 0ULL && i < RTL_NUMBER_OF(sess->DpbAddrs)) {
                sess->DpbAddrs[i] = va;
                sess->DpbSizes[i] = sz;
            }
        }
        if (!sess->IsEncode) {
            /* Decode sessions allocate & queue PERSIST/BIN/COMV(+COUNT)/NON_COMV/LINE in
             * IrisStartDecodeInputPort after HFI_PROP_CODEC & DEC_DEFAULT_HEADER are set. */
            return STATUS_SUCCESS;
        }
        if (sess->IntBufCount == 0u) {
            NTSTATUS szSt = sess->IsEncode ? IrisCalcEncIntBufSizes(sess) : IrisCalcDecIntBufSizes(sess);
            if (!NT_SUCCESS(szSt)) return szSt;
            szSt = IrisAllocSessionInternalBufs(sess);
            if (!NT_SUCCESS(szSt)) return szSt;
        }
        if (!sess->IntBufsSubmitted && sess->IntBufCount > 0u) {
            UCHAR hfiBuf[512];
            RtlZeroMemory(hfiBuf, sizeof(hfiBuf));
            IRIS_HFI_HEADER *hh = (IRIS_HFI_HEADER *)hfiBuf;
            hh->Size = sizeof(IRIS_HFI_HEADER);
            hh->SessionId = sess->HfiSessionId;
            hh->HeaderId = s->HeaderId++;
            for (ULONG i = 0u; i < sess->IntBufCount && i < 4u; i++) {
                if (!sess->IntBufs[i].Cpu || !sess->IntBufs[i].Bytes) continue;
                IRIS_HFI_BUFFER hb;
                if ((SIZE_T)hh->Size + sizeof(IRIS_HFI_PACKET) + sizeof(hb) > sizeof(hfiBuf)) {
                    return STATUS_BUFFER_OVERFLOW;
                }
                RtlZeroMemory(&hb, sizeof(hb));
                hb.Type = sess->IntBufTypes[i];
                hb.Index = i;
                hb.BaseAddress = sess->IntBufs[i].Phys;
                hb.BufferSize = sess->IntBufs[i].Bytes;
                hb.Flags = IRIS_HFI_BUF_FLAG_CB_NON_SECURE;
                IrisAppendPkt(hh, IRIS_HFI_CMD_BUFFER, IRIS_HFI_HOST_INTR_REQUIRED,
                              IRIS_HFI_PAYLOAD_STRUCTURE, IrisPortForIntBufType(hb.Type),
                              &s->PacketId, &hb, sizeof(hb));
            }
            NTSTATUS qSt = IrisQueueWrite(s, hh, hh->Size);
            if (!NT_SUCCESS(qSt)) return qSt;
            sess->IntBufsSubmitted = TRUE;
        }
        return STATUS_SUCCESS;
    }

    case VED_CMD_QUERY_DECODE_STATS: {
        if (ch->cmdSize < 0x58u) return STATUS_INVALID_PARAMETER;
        ULONGLONG dstVa = 0ULL;
        RtlCopyMemory(&dstVa, cmdBytes + 0x20u, sizeof(dstVa));
        if (dstVa != 0ULL) {
            PVOID dstCpu = NULL;
            PMDL dstMdl = NULL;
            NTSTATUS mst = QcdxMapUserGpuVaForVideo(a, root, dstVa, 32u, &dstCpu, &dstMdl, NULL);
            if (!NT_SUCCESS(mst)) return mst;
            struct {
                ULONG FramesSubmitted;
                ULONG FramesCompleted;
                ULONG LastOutBytes;
                ULONG Reserved;
                ULONGLONG LastTimestamp;
                ULONGLONG Reserved2;
            } stats = {
                sess->FramesSubmitted, sess->FramesCompleted, sess->LastOutFilledLen, 0u,
                sess->LastTimestamp, 0ULL
            };
            RtlCopyMemory(dstCpu, &stats, sizeof(stats));
            KeMemoryBarrier();
            MmUnmapLockedPages(dstCpu, dstMdl);
            IoFreeMdl(dstMdl);
        }
        return STATUS_SUCCESS;
    }

    case VED_CMD_QUERY_TIMESTAMP: {
        if (ch->cmdSize != DX_VED_QUERY_TIMESTAMP_SIZE) return STATUS_INVALID_PARAMETER;
        ULONGLONG tsVa = 0ULL;
        RtlCopyMemory(&tsVa, cmdBytes + 0x28u, sizeof(tsVa));
        if (!tsVa) tsVa = s->TimestampStoreVa;
        if (tsVa != 0ULL) {
            PVOID tsCpu = NULL;
            PMDL tsMdl = NULL;
            NTSTATUS mst = QcdxMapUserGpuVaForVideo(a, root, tsVa, sizeof(ULONGLONG), &tsCpu, &tsMdl, NULL);
            if (!NT_SUCCESS(mst)) return mst;
            ULONGLONG qpc = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;
            RtlCopyMemory(tsCpu, &qpc, sizeof(qpc));
            KeMemoryBarrier();
            MmUnmapLockedPages(tsCpu, tsMdl);
            IoFreeMdl(tsMdl);
        }
        return STATUS_SUCCESS;
    }

    case VED_CMD_SET_PREDICATION:
        return STATUS_NOT_SUPPORTED;

    case VED_CMD_COPY_DATA: {
        if (ch->cmdSize < 0x58u) return STATUS_INVALID_PARAMETER;
        dx_ved_buf_desc_t srcDesc, dstDesc;
        RtlCopyMemory(&srcDesc, cmdBytes + 0x28u, sizeof(srcDesc));
        RtlCopyMemory(&dstDesc, cmdBytes + 0x40u, sizeof(dstDesc));
        ULONG cpBytes = (srcDesc.size && dstDesc.size)
                        ? ((srcDesc.size < dstDesc.size) ? srcDesc.size : dstDesc.size)
                        : (srcDesc.size ? srcDesc.size : dstDesc.size);
        if (!srcDesc.gpuVa || !dstDesc.gpuVa || !cpBytes || cpBytes > IRIS_MAX_DMA_ALLOC_BYTES) {
            return STATUS_INVALID_PARAMETER;
        }
        ULONGLONG srcVa = srcDesc.gpuVa + (ULONGLONG)srcDesc.offset;
        ULONGLONG dstVa = dstDesc.gpuVa + (ULONGLONG)dstDesc.offset;
        if (srcVa < srcDesc.gpuVa || dstVa < dstDesc.gpuVa) {
            return STATUS_INVALID_PARAMETER;
        }
        PVOID srcCpu = NULL, dstCpu = NULL;
        PMDL srcMdl = NULL, dstMdl = NULL;
        NTSTATUS mst = QcdxMapUserGpuVaForVideo(a, root, srcVa, cpBytes, &srcCpu, &srcMdl, NULL);
        if (!NT_SUCCESS(mst)) return mst;
        mst = QcdxMapUserGpuVaForVideo(a, root, dstVa, cpBytes, &dstCpu, &dstMdl, NULL);
        if (NT_SUCCESS(mst)) {
            RtlCopyMemory(dstCpu, srcCpu, cpBytes);
            KeMemoryBarrier();
            MmUnmapLockedPages(dstCpu, dstMdl);
            IoFreeMdl(dstMdl);
        }
        MmUnmapLockedPages(srcCpu, srcMdl);
        IoFreeMdl(srcMdl);
        return mst;
    }

    case VED_CMD_FRAME_META: {
        if (ch->cmdSize != DX_VED_FRAME_META_SIZE) return STATUS_INVALID_PARAMETER;
        ULONGLONG ts = 0ULL;
        RtlCopyMemory(&ts, cmdBytes + 0x28u, sizeof(ts));
        if (ts) sess->LastTimestamp = ts;
        return STATUS_SUCCESS;
    }

    case VED_CMD_SET_META_DATA: {
        if (ch->cmdSize < 0x58u) return STATUS_INVALID_PARAMETER;
        ULONG frameType = QcdxIrisReadU32(cmdBytes + 0x48u);
        ULONG dynBitrate = QcdxIrisReadU32(cmdBytes + 0x4Cu);
        if (frameType) {
            sess->LastFrameType = frameType;
            sess->ForceIdr = (frameType == 1u);
        }
        if (dynBitrate && dynBitrate != sess->EncBitrate) {
            sess->EncBitrate = dynBitrate;
            if (sess->IsEncode && sess->Started && s->State == 2u) {
                UCHAR propBuf[128];
                RtlZeroMemory(propBuf, sizeof(propBuf));
                IRIS_HFI_HEADER *ph = (IRIS_HFI_HEADER *)propBuf;
                ph->Size = sizeof(IRIS_HFI_HEADER);
                ph->SessionId = sess->HfiSessionId;
                ph->HeaderId = s->HeaderId++;
                IrisAppendPkt(ph, IRIS_HFI_PROP_TOTAL_BITRATE, IRIS_HFI_HOST_NONE,
                              IRIS_HFI_PAYLOAD_U32, IRIS_HFI_PORT_BITSTREAM,
                              &s->PacketId, &dynBitrate, sizeof(dynBitrate));
                (VOID)IrisQueueWrite(s, ph, ph->Size);
            }
        }
        return STATUS_SUCCESS;
    }

    case VED_CMD_PROCESS_FRAME: {
        BOOLEAN isEnc = (node == QCT_VED_NODE_ENCODE) || sess->IsEncode;
        if (isEnc) {
            if (ch->cmdSize < DX_VED_PROCESS_FRAME_ENC_MIN_SIZE) return STATUS_INVALID_PARAMETER;
            const dx_ved_buf_desc_t *inYuv = (const dx_ved_buf_desc_t *)(cmdBytes + 0x48u);
            const dx_ved_buf_desc_t *outBs = (const dx_ved_buf_desc_t *)(cmdBytes + 0x68u);
            if (!inYuv->gpuVa || !outBs->gpuVa) return STATUS_INVALID_PARAMETER;
            ULONG w = 0u, h = 0u, inSz = 0u;
            RtlCopyMemory(&w, cmdBytes + 0x88u, sizeof(w));
            RtlCopyMemory(&h, cmdBytes + 0x8Cu, sizeof(h));
            RtlCopyMemory(&inSz, cmdBytes + 0x94u, sizeof(inSz));
            if (!QcdxIrisValidDimensionsPure(w, h)) return STATUS_INVALID_PARAMETER;
            RtlCopyMemory(&sess->LastTimestamp, cmdBytes + 0x40u, sizeof(sess->LastTimestamp));
            if (ch->cmdSize >= 0x36Cu) {
                sess->LastFrameType = cmdBytes[0x368u];
            }
            ULONGLONG uw = QcdxIrisClampDim(w ? w : sess->Width, 1280u, 96u, DX_VED_MAX_WIDTH);
            ULONGLONG uh = QcdxIrisClampDim(h ? h : sess->Height, 720u, 96u, DX_VED_MAX_HEIGHT);
            ULONG defIn = (ULONG)((uw * uh * 3ULL) / 2ULL);
            return IrisExecuteFrameSubmit(a, s, sess, root, inYuv, outBs,
                                          inSz ? inSz : defIn,
                                          outBs->size ? outBs->size : 0x100000u, TRUE);
        } else {
            dx_ved_buf_desc_t inCopy, outCopy;
            uint32_t decW = 0u, decH = 0u, picValid = 0u;
            uint8_t currPic = 0u;
            if (!QcdxIrisExtractDecode0x1003Pure(cmdBytes, ch->cmdSize,
                                                 &inCopy, &outCopy,
                                                 &decW, &decH, &currPic, &picValid)) {
                QcdxTraceRecord(a, 0xF8u, 1u, (ULONG)inCopy.gpuVa, (ULONG)outCopy.gpuVa, STATUS_INVALID_PARAMETER);
                return STATUS_INVALID_PARAMETER;
            }
            sess->CurrPicIdx = currPic;
            if (picValid && decW && decH && QcdxIrisValidDimensionsPure(decW, decH)) {
                sess->Width = decW;
                sess->Height = decH;
            }
            ULONGLONG uw = QcdxIrisClampDim(sess->Width, 1280u, 64u, DX_VED_MAX_WIDTH);
            ULONGLONG uh = QcdxIrisClampDim(sess->Height, 720u, 64u, DX_VED_MAX_HEIGHT);
            ULONG defOut = (ULONG)((uw * uh * 3ULL) / 2ULL);
            return IrisExecuteFrameSubmit(a, s, sess, root, &inCopy, &outCopy,
                                          inCopy.size ? inCopy.size : 0x10000u,
                                          outCopy.size ? outCopy.size : defOut, FALSE);
        }
    }

    default:
        return STATUS_INVALID_PARAMETER;
    }
}

static NTSTATUS IrisExecuteIb1ChainingVideo(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s,
                                            const QCDX_DMA *dma,
                                            const UCHAR *payload, ULONG bytes) {
    ULONG inner = 0u;
    NTSTATUS st = STATUS_SUCCESS;
    while (inner < bytes) {
        if (bytes - inner < sizeof(qct_privdata_block_header_t)) {
            return STATUS_INVALID_PARAMETER;
        }
        const UCHAR *innerPtr = payload + inner;
        const qct_privdata_block_header_t *iblk = (const qct_privdata_block_header_t *)innerPtr;
        if (iblk->blockSize < sizeof(qct_privdata_block_header_t) ||
            iblk->blockSize > bytes - inner) {
            return STATUS_INVALID_PARAMETER;
        }
        if (iblk->blockId == QCT_A8X_BLOCK_IB1_CHAINING) {
            uint64_t vas[QCDX_MAX_IBS] = {0};
            uint32_t wordsArr[QCDX_MAX_IBS] = {0};
            uint32_t cnt = 0u;
            if (!QcdxIrisParseIb1ChainingBlockPure(innerPtr, iblk->blockSize, QCDX_MAX_IBS,
                                                   vas, wordsArr, &cnt)) {
                return STATUS_INVALID_PARAMETER;
            }
            if (cnt == 0u && dma->VideoIbVa != 0ULL && dma->VideoIbWords != 0u) {
                vas[0] = dma->VideoIbVa;
                wordsArr[0] = dma->VideoIbWords;
                cnt = 1u;
            }
            for (uint32_t i = 0u; i < cnt; i++) {
                uint32_t words = wordsArr[i];
                if (words == 0u && i == 0u && dma->VideoIbWords != 0u) {
                    words = dma->VideoIbWords;
                }
                if (words == 0u || words > 0xFFFFFu) {
                    return STATUS_INVALID_PARAMETER;
                }
                ULONG cmdBytesLen = words * 4u;
                PVOID cmdCpu = NULL;
                PMDL cmdMdl = NULL;
                st = QcdxMapUserGpuVaForVideo(a, dma->VideoRootPhysical, vas[i], cmdBytesLen,
                                              &cmdCpu, &cmdMdl, NULL);
                if (!NT_SUCCESS(st)) return st;
                st = IrisExecuteDirectVedCmd(a, s, dma->VideoRootPhysical, dma->VideoNode,
                                             (const UCHAR *)cmdCpu, cmdBytesLen);
                MmUnmapLockedPages(cmdCpu, cmdMdl);
                IoFreeMdl(cmdMdl);
                if (!NT_SUCCESS(st)) return st;
            }
        }
        inner += iblk->blockSize;
    }
    return STATUS_SUCCESS;
}

NTSTATUS QcdxIrisSubmitVideo(QCDX_ADAPTER *a, const QCDX_DMA *dma) {
    if (!a || !dma || a->EnableIrisVpu < 2u) {
        return STATUS_SUCCESS;
    }
    if (!ExAcquireRundownProtection(&a->IrisVpuRundown)) {
        return STATUS_SUCCESS;
    }

    const UCHAR *payload = dma->VideoHeapPayload ? (const UCHAR *)dma->VideoHeapPayload : dma->VideoInline;
    ULONG bytes = dma->VideoPayloadBytes;
    BOOLEAN hasVirtualIb = (dma->VideoIbVa != 0ULL && dma->VideoIbWords != 0u);
    if ((!payload || bytes < sizeof(qct_privdata_block_header_t)) && !hasVirtualIb) {
        QcdxTraceRecord(a, 0xF5u, dma->VideoNode, bytes, 0u, STATUS_INVALID_PARAMETER);
        ExReleaseRundownProtection(&a->IrisVpuRundown);
        return STATUS_SUCCESS;
    }

    QCDX_IRIS_STATE *s = IrisEnsureState(a);
    if (!s) {
        QcdxTraceRecord(a, 0xF5u, dma->VideoNode, bytes, 1u, STATUS_INSUFFICIENT_RESOURCES);
        ExReleaseRundownProtection(&a->IrisVpuRundown);
        return STATUS_SUCCESS;
    }

    IRIS_SESSION *errSess = NULL;
    ULONG traceTag = 0u;
    NTSTATUS st = STATUS_SUCCESS;

    KeWaitForSingleObject(&s->Lock, Executive, KernelMode, FALSE, NULL);
    st = IrisBootLocked(a, s);
    if (NT_SUCCESS(st)) {
        if (bytes >= sizeof(qct_privdata_block_header_t)) {
            const qct_privdata_block_header_t *sub = (const qct_privdata_block_header_t *)payload;
            traceTag = (ULONG)sub->blockId;
            if (sub->blockId == QCT_A8X_BLOCK_IB1_CHAINING ||
                sub->blockId == QCT_A8X_BLOCK_TIMESTAMP ||
                sub->blockId == QCT_A8X_BLOCK_TLB_FLUSH) {
                st = IrisExecuteIb1ChainingVideo(a, s, dma, payload, bytes);
            } else {
                if (bytes >= sizeof(ved_cmd_hdr_t)) {
                    const ved_cmd_hdr_t *ch = (const ved_cmd_hdr_t *)payload;
                    errSess = IrisLookupSession(s, ch->sessionHandle);
                }
                st = IrisExecuteDirectVedCmd(a, s, dma->VideoRootPhysical, dma->VideoNode, payload, bytes);
            }
        } else {
            traceTag = 0xD1BA0000u;
            if (dma->VideoIbWords == 0u || dma->VideoIbWords > 0xFFFFFu) {
                st = STATUS_INVALID_PARAMETER;
            } else {
                ULONG cmdBytesLen = dma->VideoIbWords * 4u;
                PVOID cmdCpu = NULL;
                PMDL cmdMdl = NULL;
                st = QcdxMapUserGpuVaForVideo(a, dma->VideoRootPhysical, dma->VideoIbVa,
                                              cmdBytesLen, &cmdCpu, &cmdMdl, NULL);
                if (NT_SUCCESS(st)) {
                    if (cmdBytesLen >= sizeof(ved_cmd_hdr_t)) {
                        const ved_cmd_hdr_t *ch = (const ved_cmd_hdr_t *)cmdCpu;
                        errSess = IrisLookupSession(s, ch->sessionHandle);
                    }
                    st = IrisExecuteDirectVedCmd(a, s, dma->VideoRootPhysical, dma->VideoNode,
                                                 (const UCHAR *)cmdCpu, cmdBytesLen);
                    MmUnmapLockedPages(cmdCpu, cmdMdl);
                    IoFreeMdl(cmdMdl);
                }
            }
        }
    }

    if (!NT_SUCCESS(st)) {
        if (errSess) {
            IrisSessionPushEvent(errSess, DX_VED_EVT_FATAL_ERROR, (ULONG)st, NULL, 0u);
        }
    }
    QcdxTraceRecord(a, 0xF5u, dma->VideoNode, bytes, traceTag, st);
    KeReleaseMutex(&s->Lock, FALSE);
    ExReleaseRundownProtection(&a->IrisVpuRundown);
    return STATUS_SUCCESS;
}

VOID QcdxIrisShutdown(QCDX_ADAPTER *a) {
    if (!a) return;
    ExWaitForRundownProtectionRelease(&a->IrisVpuRundown);
    QCDX_IRIS_STATE *s = (QCDX_IRIS_STATE *)InterlockedExchangePointer(&a->IrisVpu, NULL);
    if (!s) return;
    if (s->LockInit && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        KeWaitForSingleObject(&s->Lock, Executive, KernelMode, FALSE, NULL);
        IrisShutdownLocked(s);
        KeReleaseMutex(&s->Lock, FALSE);
    } else {
        IrisShutdownLocked(s);
    }
    ExFreePoolWithTag(s, QCDX_TAG);
}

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
#include "qcdx_iris_bs_synth.h"
#include "qcdx_iris_av1_synth.h"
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
#define IRIS_HFI_PROP_DEBUG_CONFIG          0x0300000Au
#define IRIS_HFI_PROP_DEBUG_LOG_LEVEL       0x0300000Bu

#define IRIS_HFI_PROP_CODEC                 0x03000100u
#define IRIS_HFI_PROP_COLOR_FORMAT          0x03000101u
#define IRIS_HFI_PROP_BITSTREAM_RESOLUTION  0x03000103u
#define IRIS_HFI_PROP_LINEAR_STRIDE_SCANLINE 0x03000104u
#define IRIS_HFI_PROP_CROP_OFFSETS          0x03000105u
#define IRIS_HFI_PROP_PROFILE               0x03000107u
#define IRIS_HFI_PROP_LEVEL                 0x03000108u
#define IRIS_HFI_PROP_TIER                  0x03000109u
#define IRIS_HFI_PROP_STAGE                 0x0300010Au
#define IRIS_HFI_PROP_PIPE                  0x0300010Bu
#define IRIS_HFI_PROP_FRAME_RATE            0x0300010Cu
#define IRIS_HFI_PROP_LUMA_CHROMA_BIT_DEPTH 0x0300010Fu
#define IRIS_HFI_PROP_CODED_FRAMES          0x03000120u
#define IRIS_HFI_PROP_CABAC_SESSION         0x03000121u
#define IRIS_HFI_PROP_BUFFER_HOST_MAX_COUNT 0x03000123u
#define IRIS_HFI_PROP_BUFFER_FW_MIN_OUTPUT_COUNT 0x03000124u
#define IRIS_HFI_PROP_PIC_ORDER_CNT_TYPE    0x03000128u
#define IRIS_HFI_PROP_RATE_CONTROL          0x0300012Au
#define IRIS_HFI_PROP_TIME_DELTA_BASED_RC   0x0300012Bu
#define IRIS_HFI_PROP_QP_PACKED             0x0300012Eu
#define IRIS_HFI_PROP_MIN_QP_PACKED         0x0300012Fu
#define IRIS_HFI_PROP_MAX_QP_PACKED         0x03000130u
#define IRIS_HFI_PROP_TOTAL_BITRATE         0x0300013Bu
#define IRIS_HFI_PROP_REQUEST_SYNC_FRAME    0x03000145u
#define IRIS_HFI_PROP_MAX_GOP_FRAMES        0x03000146u
#define IRIS_HFI_PROP_MAX_B_FRAMES          0x03000147u
#define IRIS_HFI_PROP_SEQ_HEADER_MODE       0x03000149u
#define IRIS_HFI_PROP_SIGNAL_COLOR_INFO     0x03000155u
#define IRIS_HFI_PROP_DECODE_ORDER_OUTPUT   0x0300015Bu
#define IRIS_HFI_PROP_PICTURE_TYPE          0x03000162u
#define IRIS_HFI_PROP_DEC_DEFAULT_HEADER    0x03000168u
#define IRIS_HFI_PROP_NO_OUTPUT             0x0300016Au
#define IRIS_HFI_PROP_BUFFER_MARK           0x0300016Cu
#define IRIS_HFI_PROP_WORST_COMPRESSION_RATIO 0x03000174u
#define IRIS_HFI_PROP_WORST_COMPLEXITY_FACTOR 0x03000175u
#define IRIS_HFI_PROP_RAW_RESOLUTION        0x03000178u
#define IRIS_HFI_PROP_TOTAL_PEAK_BITRATE    0x0300017Cu
#define IRIS_HFI_PROP_AV1_FILM_GRAIN_PRESENT  0x03000180u
#define IRIS_HFI_PROP_AV1_SUPER_BLOCK_ENABLED 0x03000181u
#define IRIS_HFI_PROP_AV1_OP_POINT            0x03000182u
#define IRIS_HFI_PROP_OPB_ENABLE            0x03000184u
#define IRIS_HFI_PROP_AV1_DRAP_CONFIG       0x03000189u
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

#define IRIS_PIPE_DEPTH             4u
#define IRIS_ENC_PIPE_DEPTH         6u
#define IRIS_SLOT_CAP               IRIS_ENC_PIPE_DEPTH
#define IRIS_ENC_REORDER_RING       16u
#define IRIS_SMMU_PHYS_BASE         0x15000000ULL
#define IRIS_SMMU_APERTURE_SIZE     0x00100000u
#define IRIS_DMA_MDL_CHUNK_BYTES    (15u * 1024u * 1024u) /* 3840 pages: Mdl->Size = 30768 < 32767 */
#define IRIS_DMA_MAX_CHUNKS         26u                   /* 26 * 15 MiB = 390 MiB >= 384 MiB */

typedef struct {
    PUCHAR    Cpu;                              /* Non-NULL for single-chunk CPU-mapped or legacy contig */
    PUCHAR    ChunkCpu[IRIS_DMA_MAX_CHUNKS];    /* Per-chunk CPU VA when CpuMapped && VcmMapped */
    PMDL      Mdls[IRIS_DMA_MAX_CHUNKS];        /* Each <= 15 MiB so 16-bit Mdl->Size never overflows */
    ULONG     ChunkBytes[IRIS_DMA_MAX_CHUNKS];
    ULONG     ChunkCount;
    ULONGLONG Phys;                             /* VPU DMA address: contiguous VCM IOVA or 32-bit phys */
    ULONG     Bytes;
    BOOLEAN   Cached;
    BOOLEAN   CpuMapped;
    BOOLEAN   VcmMapped;
} IRIS_DMA_BUF;

static __inline BOOLEAN IrisDmaValid(const IRIS_DMA_BUF *b) {
    return (b && b->Phys != 0ULL && b->Bytes != 0u) ? TRUE : FALSE;
}

typedef struct {
    BOOLEAN      InUse;
    BOOLEAN      InputDone;
    BOOLEAN      OutputDone;
    BOOLEAN      NoOutput;
    BOOLEAN      SkipFirstEmptyFbd; /* Patch 25d: AV1 show_frame==0 && showable_frame==1 */
    BOOLEAN      DualFbdFrame;      /* TRUE for entire lifetime of a dual-FBD slot */
    BOOLEAN      DirectOut;         /* TRUE when VPU writes directly into user D3D11 texture via VCM */
    ULONG        DirectIova;
    ULONG        DirectBytes;
    ULONG        InBytes;
    ULONG        OutBytes;
    ULONG        OutFilledLen;
    ULONG        ChromaDelta;
    ULONGLONG    OutVa;
    ULONGLONG    OutRoot;
    ULONGLONG    SubmitQpc;
    ULONG        UsIn;
    ULONG        UsMap;
    QCDX_JOB    *Job;
} IRIS_PIPE_SLOT;

typedef struct {
    BOOLEAN      InUse;
    BOOLEAN      InputDone;
    BOOLEAN      OutputDone;
    BOOLEAN      EventEmitted;
    BOOLEAN      DirectIn;
    ULONG        DirectInIova;
    ULONG        DirectInBytes;
    ULONG        OutBytes;
    ULONG        OutFilledLen;
    ULONG        OutFilledOffset;
    ULONG        HfiPicType;
    ULONGLONG    OutVa;
    ULONGLONG    OutRoot;
    ULONGLONG    OutBfr;
    ULONGLONG    InBfr;
    ULONGLONG    Timestamp;
    ULONGLONG    InputCookie;
} IRIS_ENC_SLOT;

typedef struct {
    BOOLEAN              Active;
    PUCHAR               SmmuBase;
    ULONG                CbBase;
    ULONG                PageShift;
    ULONG                CbIdx;
    ULONG                OrigS2cr[2];
    PUCHAR               L1Cpu;
    ULONGLONG            L1Phys;
    PUCHAR               L2Cpu[4];
    ULONGLONG            L2Phys[4];
    PUCHAR               L3Cpu[2048];
    ULONGLONG            L3Phys[2048];
    qcdx_iris_vcm_alloc_t Alloc;
} IRIS_VCM;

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
    BOOLEAN   NoOutputFlag;
    BOOLEAN   IntBufReleased;
    BOOLEAN   PscPending;
    BOOLEAN   PscReceived;
    BOOLEAN   SessionErrored;
    BOOLEAN   NeedsReconfig;
    BOOLEAN   ForceIdr;
    PKEVENT   EvtReady;
    ULONG     Ubwc;
    ULONG     Handle;
    ULONG     HfiSessionId;
    PVOID     OwnerDevice;
    PVOID     OwnerProcess;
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
    ULONG     EncPeakBitrate;
    ULONG     EncIntraPeriod;
    ULONG     EncBFrames;
    ULONG     EncQp;
    ULONG     EncMinQp;
    ULONG     EncMaxQp;
    ULONG     ActiveBFrames;
    ULONG     AppliedHfiRc;
    ULONG     AppliedEncBitrate;
    ULONG     AppliedEncPeakBitrate;
    ULONG     AppliedEncFpsQ16;
    ULONG     AppliedEncQp;
    ULONG     AppliedEncMinQp;
    ULONG     AppliedEncMaxQp;
    ULONG     AppliedEncIntraPeriod;
    ULONGLONG EncCookieTs[IRIS_ENC_REORDER_RING];
    ULONGLONG EncCookieVal[IRIS_ENC_REORDER_RING];
    ULONG     EncCookiePos;
    ULONGLONG EncDtsRing[IRIS_ENC_REORDER_RING];
    ULONG     EncDtsHead;
    ULONG     EncDtsCount;
    BOOLEAN   EncColorInfoValid;
    ULONG     EncColorPrimaries;
    ULONG     EncColorTransfer;
    ULONG     EncColorMatrix;
    ULONG     EncColorFullRange;
    BOOLEAN   EncHdrMdcvValid;
    BOOLEAN   EncHdrCllValid;
    ULONG     EncHdrMaxCll;
    ULONG     EncHdrMaxFall;
    ULONG     EncHdrMaxMaster;
    ULONG     EncHdrMinMaster;
    ULONG     EncHdrPrimBits[8];
    ULONG     EncInStrideY;
    ULONG     EncInScanlineY;
    ULONG     EncInYBytes;
    ULONG     EncInUvBytes;
    ULONG     EncInFrameBytes;
    ULONG     LastHfiPicType;
    BOOLEAN   EncSeqHdrSent;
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
    ULONG     PscTier;
    ULONG     PscColorInfo;
    ULONG     PscAv1FilmGrain;
    ULONG     PscAv1SuperBlock;
    ULONG     OutStrideY;
    ULONG     OutScanlineY;
    ULONG     OutAllocPitch;
    ULONG     OutAllocYScanlines;
    ULONG     OutFrameBytes;
    ULONG     OutYPlaneBytes;
    ULONG     OutUvPlaneBytes;
    ULONG     CurChromaDelta;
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
    IRIS_DMA_BUF PartialBuf;
    IRIS_DMA_BUF DpbBufs[32];
    IRIS_DMA_BUF RetiredBufs[8];
    ULONG     RetiredCount;
    ULONGLONG DpbAddrs[64];
    ULONG     DpbSizes[64];
    uint64_t  CachedDpbVa[64];
    uint32_t  CachedDpbChromaDelta[64];
    IRIS_DMA_BUF StagingIn[IRIS_SLOT_CAP];
    IRIS_DMA_BUF StagingOut[IRIS_SLOT_CAP];
    ULONG     DirectOutIova[IRIS_PIPE_DEPTH];
    ULONG     DirectOutCap[IRIS_PIPE_DEPTH];
    ULONG     DirectInIova[IRIS_ENC_PIPE_DEPTH];
    ULONG     DirectInCap[IRIS_ENC_PIPE_DEPTH];
    PPFN_NUMBER DirectPfnScratch;
    ULONG     DirectPfnScratchCap;
    IRIS_DMA_BUF Av1DefStagingIn;
    IRIS_PIPE_SLOT Pipe[IRIS_PIPE_DEPTH];
    ULONG     PipeHead;
    ULONG     PipeTail;
    ULONG     PipeCount;
    BOOLEAN   PipeHasDualFbd;
    IRIS_ENC_SLOT EncPipe[IRIS_ENC_PIPE_DEPTH];
    ULONG     EncPipeCount;
    ULONG     EncNextSlot;
    BOOLEAN   Av1DefValid;
    BOOLEAN   Av1DefInputDone;
    BOOLEAN   Av1DefOutputDone;
    ULONG     Av1DefNumTiles;
    ULONG     Av1DefRawBytes;
    ULONG     Av1DefRawCap;
    ULONG     Av1DefTilesCap;
    qcdx_dxva_picparams_av1_t Av1DefPic;
    qcdx_dxva_tile_av1_t     *Av1DefTiles;
    PUCHAR                    Av1DefRawBs;
    qcdx_iris_av1_state_t Av1State;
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

typedef struct {
    ULONG   Address;
    ULONG   Original;
    BOOLEAN Active;
} IRIS_RPMH_VOTE;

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
    PUCHAR    RpmhRsc;
    PUCHAR    CmdDb;
    BOOLEAN   PerfBoostActive;
    ULONG     CurrentPllMhz;
    ULONG     TargetPllMhz;
    ULONG     RpmhVoteCount;
    IRIS_RPMH_VOTE RpmhVotes[6];
    ULONGLONG LastIdleTime100ns;
    ULONG     IdleCollapseCount;
    ULONG     ConsecutiveEmptyPolls;
    PEX_TIMER HiResTimer;
    BOOLEAN   EnableDirectOut;
    IRIS_VCM  Vcm;
    IRIS_DMA_BUF QueueBuf;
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
    PVOID     TimestampStoreOwnerProcess;
    ULONG     ActiveSessionCount;
    ULONG     EncSubmitCount;
    ULONG     EncSubmitFailCount;
    ULONG     EncWaitTimeoutCount;
    NTSTATUS  LastEncSubmitStatus;
    KEVENT    SessionEvtReady[IRIS_MAX_SESSIONS];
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

/* Sub-millisecond high-resolution kernel timer wait (vpufix16 Patch 6):
 * eliminates 15.625 ms default Windows timer quantization even when apps
 * do not call timeBeginPeriod(1). */
static VOID IrisWaitHiResUs(QCDX_IRIS_STATE *s, ULONG us) {
    if (s && !s->HiResTimer) {
        s->HiResTimer = ExAllocateTimer(NULL, NULL, EX_TIMER_HIGH_RESOLUTION);
    }
    if (s && s->HiResTimer) {
        ExSetTimer(s->HiResTimer, -(LONGLONG)us * 10LL, 0LL, NULL);
        KeWaitForSingleObject(s->HiResTimer, Executive, KernelMode, FALSE, NULL);
        return;
    }
    IrisSleepMs(1);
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
    /* Force-enable the RCG root clock (CMD_ROOT_EN = BIT(1)) across source/divider
     * updates, matching Linux clk_rcg2_set_force_enable() / clk_rcg2_clear_force_enable().
     * Without CMD_ROOT_EN, switching an RCG whose downstream CBCR branches are gated
     * (CMD_ROOT_OFF = BIT(31) == 1) leaves CMD_UPDATE (BIT(0)) stuck and deadlocks
     * the glitch-free mux if the old parent PLL is subsequently put into standby. */
    ULONG cmd = IrisRd(cc, cmdOff);
    BOOLEAN forced = ((cmd & 2u) == 0u);
    if (forced) {
        IrisWr(cc, cmdOff, cmd | 2u);
        (VOID)IrisPoll(cc, cmdOff, 0x80000000u, 0u, 2000u);
    }
    IrisWr(cc, cmdOff + 4u, cfgVal);
    IrisWr(cc, cmdOff, IrisRd(cc, cmdOff) | 1u);
    NTSTATUS st = IrisPoll(cc, cmdOff, 1u, 0u, 10000u);
    if (forced) {
        IrisWr(cc, cmdOff, IrisRd(cc, cmdOff) & ~2u);
    }
    return st;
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

static NTSTATUS IrisReadFirmwareFileInDir(HANDLE rootDir, const WCHAR *pathStr, PUCHAR *outBuf, ULONG *outBytes) {
    UNICODE_STRING path;
    RtlInitUnicodeString(&path, pathStr);
    OBJECT_ATTRIBUTES oa;
    InitializeObjectAttributes(&oa, &path, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, rootDir, NULL);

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

static NTSTATUS IrisReadFirmwareFile(const WCHAR *pathStr, PUCHAR *outBuf, ULONG *outBytes) {
    return IrisReadFirmwareFileInDir(NULL, pathStr, outBuf, outBytes);
}

static NTSTATUS IrisLoadAndAuthFirmware(QCDX_IRIS_STATE *s) {
    if (s->PasBooted) return STATUS_SUCCESS;

    PUCHAR fw = NULL;
    ULONG fwLen = 0;
    /* Search order:
     *   1. External override (\SystemRoot\System32\drivers\dada-gpu\vpu35_4v.mbn)
     *   2. Adreno UMD extension DriverStore directory (qcadreno181_umd.inf %13%)
     *   3. Legacy paths and own KMD DriverStore (%13%) fallback */
    NTSTATUS st = IrisReadFirmwareFile(L"\\SystemRoot\\System32\\drivers\\dada-gpu\\vpu35_4v.mbn", &fw, &fwLen);
    if (!NT_SUCCESS(st)) {
        WCHAR umdVpuPath[300];
        if (GpuBuildUmdFirmwarePath(L"vpu35_4v.mbn", umdVpuPath, RTL_NUMBER_OF(umdVpuPath))) {
            st = IrisReadFirmwareFile(umdVpuPath, &fw, &fwLen);
        }
    }
    if (!NT_SUCCESS(st)) {
        st = IrisReadFirmwareFile(L"\\??\\C:\\Dada\\M3\\firmware\\vpu35_4v.mbn", &fw, &fwLen);
    }
    if (!NT_SUCCESS(st)) {
        st = IrisReadFirmwareFile(L"\\SystemRoot\\System32\\drivers\\vpu35_4v.mbn", &fw, &fwLen);
    }
    if (!NT_SUCCESS(st) && DadaGpuDriverObject) {
        HANDLE drvDir = NULL;
        if (NT_SUCCESS(IoGetDriverDirectory(DadaGpuDriverObject, DriverDirectoryImage, 0, &drvDir)) && drvDir) {
            st = IrisReadFirmwareFileInDir(drvDir, L"vpu35_4v.mbn", &fw, &fwLen);
            ZwClose(drvDir);
        }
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
    if (!(IrisRd(cc, VCC_PLL0_MODE) & 0x80000000u) ||
        !(IrisRd(cc, VCC_PLL0_MODE) & 1u) ||
        !(IrisRd(cc, VCC_PLL0_USER_CTL) & 1u) ||
        !(IrisRd(cc, VCC_PLL0_OPMODE) & 1u)) {
        /* Place Taycan Elu PLL0 into clean OFF/RESET state before reprogramming so
         * wakeup after idle collapse starts from the exact same state as cold boot. */
        IrisWr(cc, VCC_PLL0_MODE, IrisRd(cc, VCC_PLL0_MODE) & ~1u);
        IrisWr(cc, VCC_PLL0_USER_CTL, IrisRd(cc, VCC_PLL0_USER_CTL) & ~1u);
        IrisWr(cc, VCC_PLL0_OPMODE, 0u);
        IrisWr(cc, VCC_PLL0_MODE, IrisRd(cc, VCC_PLL0_MODE) & ~4u);
        KeStallExecutionProcessor(5);

        IrisWr(cc, VCC_PLL0_L_VAL, 0x25u);
        IrisWr(cc, VCC_PLL0_ALPHA_VAL, 0x8000u);
        IrisWr(cc, VCC_PLL0_CONFIG_CTL, 0x19660387u);
        IrisWr(cc, VCC_PLL0_CONFIG_CTL_U, 0x098060A0u);
        IrisWr(cc, VCC_PLL0_CONFIG_CTL_U1, 0xB416CB20u);
        IrisWr(cc, VCC_PLL0_USER_CTL, 0x00000000u);
        IrisWr(cc, VCC_PLL0_USER_CTL_U, 0x00000002u);
        IrisWr(cc, VCC_PLL0_OPMODE, 0u);
        IrisWr(cc, VCC_PLL0_MODE, IrisRd(cc, VCC_PLL0_MODE) | 4u);
        KeStallExecutionProcessor(5);
        IrisWr(cc, VCC_PLL0_OPMODE, 1u);
        NTSTATUS pllSt = IrisPoll(cc, VCC_PLL0_MODE, 0x80000000u, 0x80000000u, 10000u);
        if (!NT_SUCCESS(pllSt)) return pllSt;
        IrisWr(cc, VCC_PLL0_USER_CTL, IrisRd(cc, VCC_PLL0_USER_CTL) | 1u);
        IrisWr(cc, VCC_PLL0_MODE, IrisRd(cc, VCC_PLL0_MODE) | 1u);
        KeStallExecutionProcessor(5);
    }

    s->LastStep = 421u;
    NTSTATUS st = IrisSetRcg(cc, VCC_AHB_CMD_RCGR, 0x000u);
    if (NT_SUCCESS(st)) {
        s->LastStep = 422u;
        st = IrisSetRcg(cc, VCC_XO_CMD_RCGR, 0x000u);
    }
    if (NT_SUCCESS(st)) {
        s->LastStep = 423u;
        st = IrisSetRcg(cc, VCC_MVS0_CMD_RCGR, 0x101u);
    }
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
    if (NT_SUCCESS(st)) s->CurrentPllMhz = 720u;
    return st;
}

#define IRIS_RPMH_RSC_PHYS  0x16520000ULL
#define IRIS_RPMH_RSC_SIZE  0x10000u
#define IRIS_CMDDB_PHYS     0x81C60000ULL
#define IRIS_CMDDB_SIZE     0x20000u

static USHORT IrisCmdDb16(PUCHAR db, ULONG off) {
    return (USHORT)(IrisRd(db, off & ~3u) >> (8u * (off & 3u)));
}

static NTSTATUS IrisRpmhFind(PUCHAR db, const CHAR *name, ULONG *addrOut, ULONG *auxOut, ULONG *lenOut) {
    if (!db || IrisRd(db, 4u) != 0x0C0330DBu) return STATUS_DEVICE_CONFIGURATION_ERROR;
    ULONG key[2] = {0u, 0u};
    for (ULONG i = 0; i < 8u && name[i]; i++) {
        key[i / 4u] |= ((ULONG)(UCHAR)name[i]) << (8u * (i & 3u));
    }
    for (ULONG h = 0; h < 8u; h++) {
        ULONG sh = 8u + h * 16u;
        ULONG slv = IrisCmdDb16(db, sh);
        ULONG cnt = IrisCmdDb16(db, sh + 6u);
        ULONG start = 144u + IrisCmdDb16(db, sh + 2u);
        ULONG data = 144u + IrisCmdDb16(db, sh + 4u);
        if (!slv || cnt > 2048u || start + cnt * 24u > IRIS_CMDDB_SIZE) continue;
        for (ULONG i = 0; i < cnt; i++) {
            ULONG e = start + i * 24u;
            if (IrisRd(db, e) != key[0] || IrisRd(db, e + 4u) != key[1]) continue;
            *addrOut = IrisRd(db, e + 16u);
            *lenOut = IrisCmdDb16(db, e + 20u);
            *auxOut = data + IrisCmdDb16(db, e + 22u);
            if (!*addrOut || *auxOut + *lenOut > IRIS_CMDDB_SIZE) return STATUS_DATA_ERROR;
            return STATUS_SUCCESS;
        }
    }
    return STATUS_NOT_FOUND;
}

static NTSTATUS IrisRpmhXfer1(PUCHAR rsc, ULONG address, PULONG val, BOOLEAN write) {
    if (!rsc || !val) return STATUS_INVALID_PARAMETER;
    ULONG major = (IrisRd(rsc, 0u) >> 16) & 255u;
    ULONG cfg = IrisRd(rsc, 0xCu);
    if ((major != 2u && major != 3u) || ((cfg >> 12) & 63u) < 3u || ((cfg >> 27) & 31u) < 3u) {
        return STATUS_REVISION_MISMATCH;
    }
    PLATFORM_LOCK_GUARD guard = {0};
    NTSTATUS st = PlatformLockAcquire(&guard, FALSE);
    if (!NT_SUCCESS(st)) return st;

    ULONG waitOff = (major == 3u) ? 0x20u : 0x10u;
    ULONG ctrlOff = waitOff + 4u;
    ULONG statOff = waitOff + 8u;
    ULONG enOff   = waitOff + 12u;
    ULONG msgOff  = (major == 3u) ? 0x34u : 0x30u;
    ULONG stride  = (major == 3u) ? 24u : 20u;
    ULONG cmds    = (cfg >> 27) & 31u;
    ULONG irq     = IrisRd(rsc, 0xD00u);
    ULONG slot    = MAXULONG;
    BOOLEAN triggered = FALSE, done = FALSE;

    for (ULONG i = 0; i < 3u; i++) {
        ULONG b = 0xD00u + i * 0x2A0u;
        ULONG en = IrisRd(rsc, b + enOff);
        for (ULONG j = 0; j < cmds; j++) {
            if (en & (1u << j)) {
                ULONG pend = IrisRd(rsc, b + msgOff + 4u + j * stride);
                if (((pend ^ address) & ~0xFu) == 0u) {
                    st = STATUS_DEVICE_BUSY;
                    goto out;
                }
            }
        }
    }
    for (ULONG i = 0; i < 3u; i++) {
        ULONG b = 0xD00u + i * 0x2A0u;
        if (!IrisRd(rsc, b + ctrlOff) && !IrisRd(rsc, b + enOff) && !IrisRd(rsc, b + waitOff) &&
            (IrisRd(rsc, b + statOff) & 1u) && !(IrisRd(rsc, 0xD04u) & (1u << i))) {
            slot = i;
            break;
        }
    }
    if (slot == MAXULONG) {
        st = STATUS_DEVICE_BUSY;
        goto out;
    }

    {
        ULONG b = 0xD00u + slot * 0x2A0u;
        IrisWr(rsc, 0xD00u, irq & ~(1u << slot));
        IrisWr(rsc, b + msgOff, 8u | 0x100u | (write ? 0x10000u : 0u));
        IrisWr(rsc, b + msgOff + 4u, address);
        IrisWr(rsc, b + msgOff + 8u, write ? *val : 0u);
        IrisWr(rsc, b + waitOff, 1u);
        IrisWr(rsc, b + enOff, 1u);
        IrisWr(rsc, b + ctrlOff, 0x10000u);
        if (IrisRd(rsc, b + msgOff + 12u) & 0x10100u) {
            st = STATUS_IO_DEVICE_ERROR;
            goto cleanup;
        }
        triggered = TRUE;
        IrisWr(rsc, b + ctrlOff, 0x1010000u);
        ULONGLONG deadline = KeQueryInterruptTime() + 1000000ULL; /* 100ms */
        do {
            ULONG ms = IrisRd(rsc, b + msgOff + 12u);
            ULONG ss = IrisRd(rsc, b + statOff);
            if ((ms & 0x10100u) == 0x10100u && ss && ss != MAXULONG) {
                done = TRUE;
                break;
            }
            KeStallExecutionProcessor(50);
        } while (KeQueryInterruptTime() < deadline);
        st = done ? STATUS_SUCCESS : STATUS_IO_TIMEOUT;
        if (done && !write) {
            *val = IrisRd(rsc, b + msgOff + 16u);
        }
cleanup:
        if (!triggered || done) {
            IrisWr(rsc, b + ctrlOff, 0x10000u);
            IrisWr(rsc, b + ctrlOff, 0u);
            IrisWr(rsc, b + enOff, 0u);
            IrisWr(rsc, b + waitOff, 0u);
            IrisWr(rsc, 0xD08u, 1u << slot);
            if (NT_SUCCESS(IrisPoll(rsc, 0xD04u, 1u << slot, 0u, 10000u))) {
                IrisWr(rsc, 0xD00u, irq);
            }
        }
    }
out:
    {
        NTSTATUS rel = PlatformLockRelease(&guard);
        return NT_SUCCESS(st) ? rel : st;
    }
}

BOOLEAN QcdxIrisTryUnvoteMmcxForMdss(QCDX_ADAPTER *a, PULONG savedIdxOut) {
    if (!a || !savedIdxOut || KeGetCurrentIrql() != PASSIVE_LEVEL) return FALSE;
    *savedIdxOut = 0u;

    /* Never drop mmcx.lvl while Iris VPU is powered on / active. */
    if (ExAcquireRundownProtection(&a->IrisVpuRundown)) {
        QCDX_IRIS_STATE *s = (QCDX_IRIS_STATE *)a->IrisVpu;
        BOOLEAN irisBusy = (s && (s->State != 0u || s->PerfBoostActive)) ? TRUE : FALSE;
        ExReleaseRundownProtection(&a->IrisVpuRundown);
        if (irisBusy) return FALSE;
    }

    PHYSICAL_ADDRESS dbPa, rscPa;
    dbPa.QuadPart = (LONGLONG)IRIS_CMDDB_PHYS;
    rscPa.QuadPart = (LONGLONG)IRIS_RPMH_RSC_PHYS;
    PUCHAR cmdDb = (PUCHAR)MmMapIoSpaceEx(dbPa, IRIS_CMDDB_SIZE, PAGE_READONLY | PAGE_NOCACHE);
    PUCHAR rsc = (PUCHAR)MmMapIoSpaceEx(rscPa, IRIS_RPMH_RSC_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    BOOLEAN unvoted = FALSE;
    if (cmdDb && rsc) {
        ULONG addr = 0u, aux = 0u, len = 0u;
        if (NT_SUCCESS(IrisRpmhFind(cmdDb, "mmcx.lvl", &addr, &aux, &len)) &&
            ((addr >> 16) & 7u) == 3u) {
            ULONG cur = 0u;
            if (NT_SUCCESS(IrisRpmhXfer1(rsc, addr, &cur, FALSE)) && cur > 0u) {
                ULONG zero = 0u;
                if (NT_SUCCESS(IrisRpmhXfer1(rsc, addr, &zero, TRUE))) {
                    *savedIdxOut = cur;
                    unvoted = TRUE;
                }
            }
        }
    }
    if (rsc) MmUnmapIoSpace(rsc, IRIS_RPMH_RSC_SIZE);
    if (cmdDb) MmUnmapIoSpace(cmdDb, IRIS_CMDDB_SIZE);
    return unvoted;
}

VOID QcdxIrisRestoreMmcxForMdss(QCDX_ADAPTER *a, ULONG savedIdx) {
    UNREFERENCED_PARAMETER(a);
    if (!savedIdx || KeGetCurrentIrql() != PASSIVE_LEVEL) return;

    PHYSICAL_ADDRESS dbPa, rscPa;
    dbPa.QuadPart = (LONGLONG)IRIS_CMDDB_PHYS;
    rscPa.QuadPart = (LONGLONG)IRIS_RPMH_RSC_PHYS;
    PUCHAR cmdDb = (PUCHAR)MmMapIoSpaceEx(dbPa, IRIS_CMDDB_SIZE, PAGE_READONLY | PAGE_NOCACHE);
    PUCHAR rsc = (PUCHAR)MmMapIoSpaceEx(rscPa, IRIS_RPMH_RSC_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    if (cmdDb && rsc) {
        ULONG addr = 0u, aux = 0u, len = 0u;
        if (NT_SUCCESS(IrisRpmhFind(cmdDb, "mmcx.lvl", &addr, &aux, &len)) &&
            ((addr >> 16) & 7u) == 3u) {
            ULONG cur = 0u;
            NTSTATUS rdSt = IrisRpmhXfer1(rsc, addr, &cur, FALSE);
            if (!NT_SUCCESS(rdSt) || cur < savedIdx) {
                for (ULONG attempt = 0u; attempt < 5u; attempt++) {
                    ULONG target = savedIdx;
                    NTSTATUS wrSt = IrisRpmhXfer1(rsc, addr, &target, TRUE);
                    if (NT_SUCCESS(wrSt)) break;
                    LARGE_INTEGER dt; dt.QuadPart = -20000LL; /* 2 ms retry on AppsRsc busy */
                    KeDelayExecutionThread(KernelMode, FALSE, &dt);
                }
                KeStallExecutionProcessor(500);
            }
        }
    }
    if (rsc) MmUnmapIoSpace(rsc, IRIS_RPMH_RSC_SIZE);
    if (cmdDb) MmUnmapIoSpace(cmdDb, IRIS_CMDDB_SIZE);
}

static NTSTATUS IrisRpmhVoteArc(QCDX_IRIS_STATE *s, const CHAR *name, ULONG cornerLevel) {
    ULONG addr = 0u, aux = 0u, len = 0u;
    NTSTATUS st = IrisRpmhFind(s->CmdDb, name, &addr, &aux, &len);
    if (!NT_SUCCESS(st)) return st;
    if (((addr >> 16) & 7u) != 3u || !len || (len & 1u) || len > 64u) return STATUS_DATA_ERROR;
    ULONG idx = 0u;
    for (; idx < len / 2u; idx++) {
        if (IrisCmdDb16(s->CmdDb, aux + idx * 2u) >= cornerLevel) break;
    }
    if (idx >= len / 2u) return STATUS_NOT_SUPPORTED;

    /* Deduplicate by RPMh address so dynamic DVFS transitions preserve pre-boost Original */
    IRIS_RPMH_VOTE *v = NULL;
    for (ULONG i = 0u; i < s->RpmhVoteCount; i++) {
        if (s->RpmhVotes[i].Active && s->RpmhVotes[i].Address == addr) {
            v = &s->RpmhVotes[i];
            break;
        }
    }
    ULONG orig = 0u;
    if (v) {
        orig = v->Original;
    } else {
        if (s->RpmhVoteCount >= RTL_NUMBER_OF(s->RpmhVotes)) return STATUS_INSUFFICIENT_RESOURCES;
        st = IrisRpmhXfer1(s->RpmhRsc, addr, &orig, FALSE);
        if (!NT_SUCCESS(st)) return st;
        v = &s->RpmhVotes[s->RpmhVoteCount++];
        v->Address = addr;
        v->Original = orig;
        v->Active = TRUE;
    }
    ULONG target = (idx > orig) ? idx : orig;
    st = IrisRpmhXfer1(s->RpmhRsc, addr, &target, TRUE);
    if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
        LARGE_INTEGER delay;
        delay.QuadPart = -5000LL; /* 500 us */
        (VOID)KeDelayExecutionThread(KernelMode, FALSE, &delay);
    } else {
        KeStallExecutionProcessor(500);
    }
    return st;
}

static NTSTATUS IrisRpmhVoteBcm(QCDX_IRIS_STATE *s, const CHAR *name, ULONGLONG bwBytesPerSec) {
    ULONG addr = 0u, aux = 0u, len = 0u;
    NTSTATUS st = IrisRpmhFind(s->CmdDb, name, &addr, &aux, &len);
    if (!NT_SUCCESS(st)) return st;
    if (((addr >> 16) & 7u) != 5u || len < 8u || (aux & 3u)) return STATUS_DATA_ERROR;
    ULONG unit = IrisRd(s->CmdDb, aux);
    ULONG width = IrisCmdDb16(s->CmdDb, aux + 4u);
    if (!unit || !width) return STATUS_DATA_ERROR;

    IRIS_RPMH_VOTE *v = NULL;
    for (ULONG i = 0u; i < s->RpmhVoteCount; i++) {
        if (s->RpmhVotes[i].Active && s->RpmhVotes[i].Address == addr) {
            v = &s->RpmhVotes[i];
            break;
        }
    }
    ULONG orig = 0u;
    if (v) {
        orig = v->Original & ~0x40000000u;
    } else {
        if (s->RpmhVoteCount >= RTL_NUMBER_OF(s->RpmhVotes)) return STATUS_INSUFFICIENT_RESOURCES;
        st = IrisRpmhXfer1(s->RpmhRsc, addr, &orig, FALSE);
        if (!NT_SUCCESS(st)) return st;
        v = &s->RpmhVotes[s->RpmhVoteCount++];
        v->Address = addr;
        v->Original = orig | 0x40000000u;
        v->Active = TRUE;
    }
    ULONG x = (orig >> 14) & 0x3FFFu;
    ULONG y = orig & 0x3FFFu;
    ULONGLONG vote64 = ((bwBytesPerSec * (ULONGLONG)width) / 32ULL + (ULONGLONG)unit - 1ULL) / (ULONGLONG)unit;
    ULONG vote = (vote64 > 0x3FFFULL) ? 0x3FFFu : (ULONG)vote64;
    if (vote < y) vote = y;
    ULONG val = 0x60000000u | (x << 14) | vote;
    return IrisRpmhXfer1(s->RpmhRsc, addr, &val, TRUE);
}

/* Exact SM8750 Linux alpha_pll_lucid_5lpe_set_rate / __alpha_pll_trion_set_rate
 * glitch-free Taycan Elu PLL0 rate change via BIT(14) LATCH_INPUT + BIT(13) ACK_LATCH. */
static NTSTATUS IrisSetPll0Mhz(QCDX_IRIS_STATE *s, ULONG targetMhz) {
    if (!s || !s->VideoCc) return STATUS_DEVICE_NOT_READY;
    ULONG lVal = 0x25u, alphaVal = 0x8000u, effMhz = 720u;
    if (targetMhz >= 1890u)      { lVal = 0x62u; alphaVal = 0x7000u; effMhz = 1890u; }
    else if (targetMhz >= 1710u) { lVal = 0x59u; alphaVal = 0x1000u; effMhz = 1710u; }
    else if (targetMhz >= 1600u) { lVal = 0x53u; alphaVal = 0x5555u; effMhz = 1600u; }
    else if (targetMhz >= 1332u) { lVal = 0x45u; alphaVal = 0x6000u; effMhz = 1332u; }
    else if (targetMhz >= 1260u) { lVal = 0x41u; alphaVal = 0xA000u; effMhz = 1260u; }
    else if (targetMhz >= 1014u) { lVal = 0x34u; alphaVal = 0xD000u; effMhz = 1014u; }
    if (s->CurrentPllMhz == effMhz) return STATUS_SUCCESS;

    PUCHAR cc = s->VideoCc;
    ULONG curL = IrisRd(cc, VCC_PLL0_L_VAL);
    IrisWr(cc, VCC_PLL0_L_VAL, (curL & ~0xFFu) | (lVal & 0xFFu));
    IrisWr(cc, VCC_PLL0_ALPHA_VAL, alphaVal);

    /* Latch input (BIT(14) = LUCID_5LPE_PLL_LATCH_INPUT) */
    IrisWr(cc, VCC_PLL0_MODE, IrisRd(cc, VCC_PLL0_MODE) | (1u << 14));
    KeStallExecutionProcessor(2);
    NTSTATUS ackSt = IrisPoll(cc, VCC_PLL0_MODE, (1u << 13), (1u << 13), 500u);
    /* Return latch input to 0 */
    IrisWr(cc, VCC_PLL0_MODE, IrisRd(cc, VCC_PLL0_MODE) & ~(1u << 14));
    if (!NT_SUCCESS(ackSt)) {
        return ackSt;
    }

    NTSTATUS lockSt = IrisPoll(cc, VCC_PLL0_MODE, 0x80000000u, 0x80000000u, 10000u);
    KeStallExecutionProcessor(100);
    if (NT_SUCCESS(lockSt)) {
        s->CurrentPllMhz = effMhz;
    } else if (effMhz >= 1890u) {
        /* 1890 MHz failed PLL_LOCK_DET: step down cleanly to verified 1710 MHz (0x59 / 0x1000)
         * before falling all the way back to 720 MHz so real-time encode keeps peak throughput. */
        ULONG curL1 = IrisRd(cc, VCC_PLL0_L_VAL);
        IrisWr(cc, VCC_PLL0_L_VAL, (curL1 & ~0xFFu) | 0x59u);
        IrisWr(cc, VCC_PLL0_ALPHA_VAL, 0x1000u);
        IrisWr(cc, VCC_PLL0_MODE, IrisRd(cc, VCC_PLL0_MODE) | (1u << 14));
        KeStallExecutionProcessor(2);
        NTSTATUS ack1 = IrisPoll(cc, VCC_PLL0_MODE, (1u << 13), (1u << 13), 500u);
        IrisWr(cc, VCC_PLL0_MODE, IrisRd(cc, VCC_PLL0_MODE) & ~(1u << 14));
        NTSTATUS lock1 = NT_SUCCESS(ack1) ? IrisPoll(cc, VCC_PLL0_MODE, 0x80000000u, 0x80000000u, 10000u) : ack1;
        KeStallExecutionProcessor(100);
        if (NT_SUCCESS(lock1)) {
            s->CurrentPllMhz = 1710u;
            return STATUS_SUCCESS;
        }
        ULONG curL2 = IrisRd(cc, VCC_PLL0_L_VAL);
        IrisWr(cc, VCC_PLL0_L_VAL, (curL2 & ~0xFFu) | 0x25u);
        IrisWr(cc, VCC_PLL0_ALPHA_VAL, 0x8000u);
        IrisWr(cc, VCC_PLL0_MODE, IrisRd(cc, VCC_PLL0_MODE) | (1u << 14));
        KeStallExecutionProcessor(2);
        (VOID)IrisPoll(cc, VCC_PLL0_MODE, (1u << 13), (1u << 13), 500u);
        IrisWr(cc, VCC_PLL0_MODE, IrisRd(cc, VCC_PLL0_MODE) & ~(1u << 14));
        (VOID)IrisPoll(cc, VCC_PLL0_MODE, 0x80000000u, 0x80000000u, 10000u);
        s->CurrentPllMhz = 720u;
    } else if (effMhz > 720u) {
        /* Revert L/ALPHA back to safe 720 MHz so PLL0 is never left stranded at a higher OPP */
        ULONG curL2 = IrisRd(cc, VCC_PLL0_L_VAL);
        IrisWr(cc, VCC_PLL0_L_VAL, (curL2 & ~0xFFu) | 0x25u);
        IrisWr(cc, VCC_PLL0_ALPHA_VAL, 0x8000u);
        IrisWr(cc, VCC_PLL0_MODE, IrisRd(cc, VCC_PLL0_MODE) | (1u << 14));
        KeStallExecutionProcessor(2);
        (VOID)IrisPoll(cc, VCC_PLL0_MODE, (1u << 13), (1u << 13), 500u);
        IrisWr(cc, VCC_PLL0_MODE, IrisRd(cc, VCC_PLL0_MODE) & ~(1u << 14));
        (VOID)IrisPoll(cc, VCC_PLL0_MODE, 0x80000000u, 0x80000000u, 10000u);
        s->CurrentPllMhz = 720u;
    }
    return lockSt;
}

static VOID IrisDropPerfBoostLocked(QCDX_IRIS_STATE *s) {
    if (!s) return;
    if (s->VideoCc && s->CurrentPllMhz > 720u) {
        (VOID)IrisSetPll0Mhz(s, 720u);
    }
    if (s->RpmhRsc && s->RpmhVoteCount > 0u) {
        while (s->RpmhVoteCount > 0u) {
            IRIS_RPMH_VOTE *v = &s->RpmhVotes[s->RpmhVoteCount - 1u];
            if (v->Active) {
                ULONG val = v->Original;
                (VOID)IrisRpmhXfer1(s->RpmhRsc, v->Address, &val, TRUE);
                v->Active = FALSE;
            }
            s->RpmhVoteCount--;
        }
    }
    s->PerfBoostActive = FALSE;
    s->TargetPllMhz = (s->CurrentPllMhz > 0u) ? 720u : 0u;
}

static ULONGLONG IrisComputeAggregateLoadLocked(const QCDX_IRIS_STATE *s) {
    if (!s) return 0ULL;
    ULONGLONG total = 0ULL;
    for (ULONG i = 0u; i < IRIS_MAX_SESSIONS; i++) {
        const IRIS_SESSION *sess = &s->Sessions[i];
        if (!sess->Active) continue;
        ULONG w = sess->Width ? sess->Width : 1280u;
        ULONG h = sess->Height ? sess->Height : 720u;
        ULONG fps = 60u;
        if (sess->FpsNum > 0u) {
            ULONG den = sess->FpsDen ? sess->FpsDen : 1u;
            if (sess->FpsNum > 10000u && den <= 1u) {
                fps = sess->FpsNum >> 16;
            } else {
                fps = sess->FpsNum / den;
            }
            if (fps < 15u) fps = 15u;
            if (fps > 240u) fps = 240u;
        }
        BOOLEAN is10Bit = (sess->PixelFormat == DX_VED_FMT_P010) ||
                          (sess->Codec == DX_VED_CODEC_HEVC_10BIT) ||
                          (sess->Codec == DX_VED_CODEC_VP9_10BIT) ||
                          ((sess->PscBitDepth & 0xFFFFu) > 8u) ||
                          ((sess->PscBitDepth >> 16) > 8u);
        BOOLEAN isAv1 = (sess->Codec == DX_VED_CODEC_AV1);
        ULONG weightPct = 100u;
        if (sess->IsEncode) {
            weightPct = is10Bit ? 175u : 150u;
            /* Real-time STAGE_1 (CBR) low-latency streaming (>=60 fps, e.g. Sunshine/Moonlight):
             * boost straight to peak 1890 MHz for minimum per-frame encode latency; 5s idle collapse
             * still powers the VPU completely off once streaming stops. */
            if (QcdxIrisMapVedEncRcModePure(sess->EncRcMode) == 1u && fps >= 60u) {
                weightPct = 1000u;
            }
        } else if (is10Bit || isAv1) {
            weightPct = 125u;
        }
        ULONGLONG sessPxPerSec = ((ULONGLONG)w * (ULONGLONG)h * (ULONGLONG)fps * (ULONGLONG)weightPct) / 100ULL;
        total += sessPxPerSec;
    }
    return total;
}

/* Dynamic 7-step SM8750 Iris VPU35 DVFS:
 *   720 / 1014 / 1260 / 1332 / 1600 / 1710 / 1890 MHz
 * Enforces strict voltage-before-frequency on step-up and frequency-before-voltage on step-down,
 * scaling RPMh mxc/mmcx corners and MM0/SH0/MC0 interconnect bandwidth proportionally to active load. */
static VOID IrisUpdatePerfLevelLocked(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s) {
    if (!s || s->State != 2u || !s->VideoCc) return;
    /* Default cap 1710 MHz: highest hardware-verified locked Taycan Elu PLL0 OPP on SM8750
     * (1890 MHz times out PLL_LOCK_DET on current mmcx corner; registry IrisVpuPllMhz still overrides). */
    ULONG maxMhz = 1710u;
    ULONG regMhz = 0u;
    if (QcdxReadServiceDwordParam(L"IrisVpuPllMhz", &regMhz)) {
        maxMhz = regMhz;
    }
    ULONGLONG loadPxPerSec = IrisComputeAggregateLoadLocked(s);
    ULONG wantMhz = (s->ActiveSessionCount == 0u)
                    ? 720u
                    : QcdxIrisComputeTargetPllMhzPure(loadPxPerSec, maxMhz);
    ULONG curMhz = s->CurrentPllMhz ? s->CurrentPllMhz : 720u;
    s->TargetPllMhz = wantMhz;

    if (wantMhz <= 720u) {
        if (s->PerfBoostActive || curMhz > 720u) {
            IrisDropPerfBoostLocked(s);
            if (a) {
                ULONG lReg = s->VideoCc ? (IrisRd(s->VideoCc, VCC_PLL0_L_VAL) & 0xFFu) : 0u;
                QcdxTraceRecord(a, 0xF9u, (wantMhz << 16) | (s->CurrentPllMhz & 0xFFFFu),
                                6u, lReg, STATUS_SUCCESS);
            }
        }
        return;
    }
    if (wantMhz == curMhz && s->PerfBoostActive) {
        return;
    }

    if (!s->CmdDb) {
        PHYSICAL_ADDRESS pa;
        pa.QuadPart = (LONGLONG)IRIS_CMDDB_PHYS;
        s->CmdDb = MmMapIoSpaceEx(pa, IRIS_CMDDB_SIZE, PAGE_READONLY | PAGE_NOCACHE);
    }
    if (!s->RpmhRsc) {
        PHYSICAL_ADDRESS pa;
        pa.QuadPart = (LONGLONG)IRIS_RPMH_RSC_PHYS;
        s->RpmhRsc = MmMapIoSpaceEx(pa, IRIS_RPMH_RSC_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    }
    if (!s->CmdDb || !s->RpmhRsc) {
        if (a) QcdxTraceRecord(a, 0xF9u, wantMhz, 1u, 0u, STATUS_INSUFFICIENT_RESOURCES);
        return;
    }

    /* Required corners per SM8750 sm8750.dtsi iris_opp_table (mxc.lvl + mmcx.lvl) */
    ULONG mxcCorner  = (wantMhz >= 1710u) ? 256u : 192u;
    ULONG mmcxCorner = (wantMhz >= 1890u) ? 384u
                     : (wantMhz >= 1710u) ? 320u
                     : (wantMhz >= 1600u) ? 256u
                     : (wantMhz >= 1332u) ? 192u : 128u;
    ULONGLONG bwBytes = QcdxIrisComputeTargetBwBytesPure(wantMhz);
    ULONG step = 2u;
    NTSTATUS st = STATUS_SUCCESS;

    if (wantMhz < curMhz) {
        /* Step-DOWN invariant: lower PLL frequency BEFORE dropping voltage corners & BW */
        step = 7u;
        st = IrisSetPll0Mhz(s, wantMhz);
        if (NT_SUCCESS(st)) {
            step = 8u;
            (VOID)IrisRpmhVoteBcm(s, "MM0", bwBytes);
            (VOID)IrisRpmhVoteBcm(s, "SH0", bwBytes);
            (VOID)IrisRpmhVoteBcm(s, "MC0", bwBytes);
            (VOID)IrisRpmhVoteArc(s, "mmcx.lvl", mmcxCorner);
            (VOID)IrisRpmhVoteArc(s, "mxc.lvl", mxcCorner);
            s->PerfBoostActive = TRUE;
        }
    } else {
        /* Step-UP invariant: raise voltage corners & BW BEFORE increasing PLL frequency */
        st = IrisRpmhVoteArc(s, "mxc.lvl", mxcCorner);
        if (NT_SUCCESS(st)) {
            step = 3u;
            st = IrisRpmhVoteArc(s, "mmcx.lvl", mmcxCorner);
        }
        if (NT_SUCCESS(st)) {
            step = 4u;
            (VOID)IrisRpmhVoteBcm(s, "MM0", bwBytes);
            (VOID)IrisRpmhVoteBcm(s, "SH0", bwBytes);
            (VOID)IrisRpmhVoteBcm(s, "MC0", bwBytes);
            s->PerfBoostActive = TRUE;
            step = 5u;
            st = IrisSetPll0Mhz(s, wantMhz);
            if (!NT_SUCCESS(st) && curMhz <= 720u) {
                IrisDropPerfBoostLocked(s);
            }
        } else if (!s->PerfBoostActive) {
            IrisDropPerfBoostLocked(s);
        }
    }
    if (a) {
        ULONG lReg = s->VideoCc ? (IrisRd(s->VideoCc, VCC_PLL0_L_VAL) & 0xFFu) : 0u;
        QcdxTraceRecord(a, 0xF9u, (wantMhz << 16) | (s->CurrentPllMhz & 0xFFFFu),
                        step, lReg, st);
    }
}

/* =========================================================================
 * SM8750 apps_smmu (0x15000000) 3.5 GiB Stage-1 VCM ([0x25800000..0xFFE00000))
 * Enables 8K HEVC/VP9/AV1 non-contiguous 64-bit page allocations mapped into
 * VPU35's 32-bit IOVA window with 4 KiB guard pages & auto-fallback to legacy
 * 32-bit physical DMA if EnableIrisSmmuVcm==0 or no free CB is writable.
 * ========================================================================= */

static PUCHAR IrisVcmAllocPtPage(ULONGLONG *physOut) {
    PHYSICAL_ADDRESS low = {0}, high = {0}, bound = {0};
    high.QuadPart = 0xFFFFFFFFFFFULL;
    PUCHAR cpu = MmAllocateContiguousMemorySpecifyCache(PAGE_SIZE, low, high, bound, MmWriteCombined);
    if (!cpu) return NULL;
    RtlZeroMemory(cpu, PAGE_SIZE);
    KeMemoryBarrier();
    *physOut = (ULONGLONG)MmGetPhysicalAddress(cpu).QuadPart;
    return cpu;
}

static VOID IrisVcmFreePtPage(PUCHAR cpu) {
    if (cpu) {
        MmFreeContiguousMemorySpecifyCache(cpu, PAGE_SIZE, MmWriteCombined);
    }
}

static VOID IrisVcmFlushTlbLocked(QCDX_IRIS_STATE *s) {
    if (!s || !s->Vcm.Active || !s->Vcm.SmmuBase) return;
    KeMemoryBarrier();
    PLATFORM_LOCK_GUARD guard = {0};
    if (!NT_SUCCESS(PlatformLockAcquire(&guard, TRUE))) return;
    __try {
        PUCHAR cb = s->Vcm.SmmuBase + s->Vcm.CbBase + ((SIZE_T)s->Vcm.CbIdx << s->Vcm.PageShift);
        IrisWr(cb, 0x610u, 0u); /* TLBIASID (ASID=0) */
        IrisWr(cb, 0x618u, 0u); /* TLBIALL */
        IrisWr(cb, 0x7F0u, 0u); /* TLBSYNC */
        (VOID)IrisPoll(cb, 0x7F4u, 1u, 0u, 10000u);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
    }
    (VOID)PlatformLockRelease(&guard);
}

static VOID IrisVcmFreeAllPtPages(IRIS_VCM *vcm) {
    for (ULONG i = 0u; i < RTL_NUMBER_OF(vcm->L3Cpu); i++) {
        if (vcm->L3Cpu[i]) {
            IrisVcmFreePtPage(vcm->L3Cpu[i]);
            vcm->L3Cpu[i] = NULL;
            vcm->L3Phys[i] = 0ULL;
        }
    }
    for (ULONG i = 0u; i < RTL_NUMBER_OF(vcm->L2Cpu); i++) {
        if (vcm->L2Cpu[i]) {
            IrisVcmFreePtPage(vcm->L2Cpu[i]);
            vcm->L2Cpu[i] = NULL;
            vcm->L2Phys[i] = 0ULL;
        }
    }
    if (vcm->L1Cpu) {
        IrisVcmFreePtPage(vcm->L1Cpu);
        vcm->L1Cpu = NULL;
        vcm->L1Phys = 0ULL;
    }
}

static VOID IrisVcmStopLocked(QCDX_IRIS_STATE *s) {
    if (!s) return;
    IRIS_VCM *vcm = &s->Vcm;
    if (vcm->Active && vcm->SmmuBase) {
        PLATFORM_LOCK_GUARD guard = {0};
        if (NT_SUCCESS(PlatformLockAcquire(&guard, TRUE))) {
            __try {
                for (ULONG k = 0u; k < 2u; k++) {
                    ULONG slot = s->SmmuSlots[k];
                    if (slot < 127u && vcm->OrigS2cr[k] != 0u) {
                        IrisWr(vcm->SmmuBase, 0xC00u + slot * 4u, vcm->OrigS2cr[k]);
                    }
                }
                PUCHAR cb = vcm->SmmuBase + vcm->CbBase + ((SIZE_T)vcm->CbIdx << vcm->PageShift);
                IrisWr(cb, 0x000u, 0u); /* SCTLR = 0 */
                IrisWr(cb, 0x618u, 0u);
                IrisWr(cb, 0x7F0u, 0u);
                (VOID)IrisPoll(cb, 0x7F4u, 1u, 0u, 10000u);
            } __except (EXCEPTION_EXECUTE_HANDLER) {
            }
            (VOID)PlatformLockRelease(&guard);
        }
    }
    vcm->Active = FALSE;
    IrisVcmFreeAllPtPages(vcm);
    if (vcm->SmmuBase) {
        MmUnmapIoSpace(vcm->SmmuBase, IRIS_SMMU_APERTURE_SIZE);
        vcm->SmmuBase = NULL;
    }
}

static VOID IrisVcmStartLocked(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s) {
    if (!s || !s->SmmuMapped || s->Vcm.Active) return;
    ULONG enVcm = 1u;
    if (QcdxReadServiceDwordParam(L"EnableIrisSmmuVcm", &enVcm) && enVcm == 0u) {
        return;
    }
    if (s->SmmuSlots[0] >= 127u || s->SmmuSlots[1] >= 127u) return;

    IRIS_VCM *vcm = &s->Vcm;
    RtlZeroMemory(vcm, sizeof(*vcm));

    /* Pre-allocate L1 + 4x L2 page tables (20 KiB total) before taking PlatformLock */
    vcm->L1Cpu = IrisVcmAllocPtPage(&vcm->L1Phys);
    if (!vcm->L1Cpu) return;
    PULONGLONG l1 = (PULONGLONG)vcm->L1Cpu;
    for (ULONG g = 0u; g < 4u; g++) {
        vcm->L2Cpu[g] = IrisVcmAllocPtPage(&vcm->L2Phys[g]);
        if (!vcm->L2Cpu[g]) {
            IrisVcmFreeAllPtPages(vcm);
            return;
        }
        l1[g] = vcm->L2Phys[g] | 3ULL; /* Valid table descriptor */
    }
    KeMemoryBarrier();

    PHYSICAL_ADDRESS pa = {0};
    pa.QuadPart = (LONGLONG)IRIS_SMMU_PHYS_BASE;
    vcm->SmmuBase = MmMapIoSpaceEx(pa, IRIS_SMMU_APERTURE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    if (!vcm->SmmuBase) {
        IrisVcmFreeAllPtPages(vcm);
        return;
    }

    NTSTATUS st = STATUS_NOT_FOUND;
    ULONG chosenCb = MAXULONG;
    ULONG origS2cr0 = 0u;
    ULONG origS2cr1 = 0u;
    PLATFORM_LOCK_GUARD guard = {0};
    NTSTATUS lockSt = PlatformLockAcquire(&guard, TRUE);
    if (NT_SUCCESS(lockSt)) {
        __try {
            PUCHAR m = vcm->SmmuBase;
            ULONG id0 = IrisRd(m, 0x20u);
            ULONG id1 = IrisRd(m, 0x24u);
            ULONG id2 = IrisRd(m, 0x28u);
            ULONG numCb = id1 & 0xFFu;
            ULONG pageShift = (id1 & 0x80000000u) ? 16u : 12u;
            ULONG numPages = 1u << (((id1 >> 28) & 7u) + 1u);
            ULONG cbBase = numPages << pageShift;
            ULONG gr1Base = 1u << pageShift;
            ULONG groups = id0 & 0xFFu;
            if (groups > 128u) groups = 128u;

            if (id0 != MAXULONG && id1 != MAXULONG && numCb >= 16u &&
                cbBase + (numCb << pageShift) <= IRIS_SMMU_APERTURE_SIZE) {
                BOOLEAN cbUsed[256];
                RtlZeroMemory(cbUsed, sizeof(cbUsed));
                for (ULONG slot = 0u; slot < groups; slot++) {
                    ULONG smr = IrisRd(m, 0x800u + slot * 4u);
                    if (!(smr & 0x80000000u)) continue;
                    ULONG s2cr = IrisRd(m, 0xC00u + slot * 4u);
                    if (((s2cr >> 16) & 3u) == 0u) {
                        cbUsed[s2cr & 0xFFu] = TRUE;
                    }
                }
                origS2cr0 = IrisRd(m, 0xC00u + s->SmmuSlots[0] * 4u);
                origS2cr1 = IrisRd(m, 0xC00u + s->SmmuSlots[1] * 4u);

                /* Scan from top down (numCb-2 .. 8) to avoid low firmware/display/UFS CBs */
                for (LONG cand = (LONG)numCb - 2; cand >= 8; cand--) {
                    ULONG cbIdx = (ULONG)cand;
                    if (cbUsed[cbIdx]) continue;
                    PUCHAR cb = m + cbBase + ((SIZE_T)cbIdx << pageShift);
                    ULONG sctlrOrig = IrisRd(cb, 0x000u);
                    if (sctlrOrig == MAXULONG || (sctlrOrig & 1u)) continue;

                    ULONG cbarOrig = IrisRd(m, gr1Base + cbIdx * 4u);
                    ULONG cba2rOrig = IrisRd(m, gr1Base + 0x800u + cbIdx * 4u);
                    if (cbarOrig == MAXULONG || cba2rOrig == MAXULONG) continue;

                    /* Test-write CBAR (S1_TRANS_S2_BYPASS | BPSHCFG=NSH | MEMATTR=WB) & CBA2R (VA64) */
                    IrisWr(m, gr1Base + cbIdx * 4u, 0x0001F300u);
                    IrisWr(m, gr1Base + 0x800u + cbIdx * 4u, 1u);
                    ULONG cbarRd = IrisRd(m, gr1Base + cbIdx * 4u);
                    ULONG cba2rRd = IrisRd(m, gr1Base + 0x800u + cbIdx * 4u);
                    if (((cbarRd >> 16) & 3u) != 1u || (cba2rRd & 1u) != 1u) {
                        IrisWr(m, gr1Base + cbIdx * 4u, cbarOrig);
                        IrisWr(m, gr1Base + 0x800u + cbIdx * 4u, cba2rOrig);
                        continue;
                    }

                    /* Program AArch64 Stage-1 4K 39-bit (T0SZ=25) CB */
                    IrisWr(cb, 0x000u, 0u);
                    IrisWr(cb, 0x010u, 0x00038010u | ((id2 >> 4) & 0x7u)); /* TCR2 */
                    IrisWr(cb, 0x030u, 0x00803019u);                        /* TCR: EPD1=1, SH0=ISH, NC walk, 4K, T0SZ=25 */
                    IrisWr(cb, 0x020u, (ULONG)vcm->L1Phys);
                    IrisWr(cb, 0x024u, (ULONG)(vcm->L1Phys >> 32));
                    IrisWr(cb, 0x028u, 0u);
                    IrisWr(cb, 0x02Cu, 0u);
                    IrisWr(cb, 0x038u, 0x00F4FF44u);                        /* MAIR0: Attr0=NC, Attr1=IWB/OWB */
                    IrisWr(cb, 0x03Cu, 0u);
                    IrisWr(cb, 0x058u, 0xFFFFFFFFu);                        /* Clear FSR */
                    IrisWr(cb, 0x610u, 0u);
                    IrisWr(cb, 0x618u, 0u);
                    IrisWr(cb, 0x7F0u, 0u);
                    (VOID)IrisPoll(cb, 0x7F4u, 1u, 0u, 10000u);
                    IrisWr(cb, 0x000u, 0x00001127u);                        /* M|TRE|AFE|CFRE|HUPCF|ASIDPNE */
                    ULONG sctlrRd = IrisRd(cb, 0x000u);
                    if (!(sctlrRd & 1u)) {
                        IrisWr(cb, 0x000u, 0u);
                        IrisWr(m, gr1Base + cbIdx * 4u, cbarOrig);
                        IrisWr(m, gr1Base + 0x800u + cbIdx * 4u, cba2rOrig);
                        continue;
                    }

                    /* Route Iris SIDs 0x1940 & 0x1947 to this Stage-1 CB */
                    ULONG transS2cr = cbIdx & 0xFFu; /* TYPE=0 (Translation) */
                    IrisWr(m, 0xC00u + s->SmmuSlots[0] * 4u, transS2cr);
                    IrisWr(m, 0xC00u + s->SmmuSlots[1] * 4u, transS2cr);
                    if (IrisRd(m, 0xC00u + s->SmmuSlots[0] * 4u) != transS2cr ||
                        IrisRd(m, 0xC00u + s->SmmuSlots[1] * 4u) != transS2cr) {
                        IrisWr(m, 0xC00u + s->SmmuSlots[0] * 4u, origS2cr0);
                        IrisWr(m, 0xC00u + s->SmmuSlots[1] * 4u, origS2cr1);
                        IrisWr(cb, 0x000u, 0u);
                        IrisWr(m, gr1Base + cbIdx * 4u, cbarOrig);
                        IrisWr(m, gr1Base + 0x800u + cbIdx * 4u, cba2rOrig);
                        continue;
                    }
                    IrisWr(cb, 0x618u, 0u);
                    IrisWr(cb, 0x7F0u, 0u);
                    (VOID)IrisPoll(cb, 0x7F4u, 1u, 0u, 10000u);

                    vcm->CbBase = cbBase;
                    vcm->PageShift = pageShift;
                    vcm->CbIdx = cbIdx;
                    vcm->OrigS2cr[0] = origS2cr0;
                    vcm->OrigS2cr[1] = origS2cr1;
                    chosenCb = cbIdx;
                    st = STATUS_SUCCESS;
                    break;
                }
            }
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            st = STATUS_IO_DEVICE_ERROR;
        }
        (VOID)PlatformLockRelease(&guard);
    } else {
        st = lockSt;
    }

    if (NT_SUCCESS(st)) {
        QcdxIrisVcmInitPure(&vcm->Alloc);
        vcm->Active = TRUE;
        ULONG enDirect = 1u;
        if (QcdxReadServiceDwordParam(L"EnableIrisDirectOut", &enDirect) && enDirect == 0u) {
            s->EnableDirectOut = FALSE;
        } else {
            s->EnableDirectOut = TRUE;
        }
    } else {
        IrisVcmFreeAllPtPages(vcm);
        MmUnmapIoSpace(vcm->SmmuBase, IRIS_SMMU_APERTURE_SIZE);
        vcm->SmmuBase = NULL;
    }
    if (a) {
        QcdxTraceRecord(a, 0xF7u,
                        ((chosenCb & 0xFFFFu) << 16) | (vcm->Active ? 1u : 0u),
                        origS2cr0, (ULONG)(vcm->L1Phys >> 12), st);
    }
}

static NTSTATUS IrisVcmMapPfnsNoFlushLocked(QCDX_IRIS_STATE *s, ULONG iova,
                                            const PFN_NUMBER *pfns, ULONG pages, BOOLEAN cached) {
    IRIS_VCM *vcm = &s->Vcm;
    /* ARM64 Stage-1 4K leaf PTE: nG(0x800) | AF(0x400) | SH=ISH(0x300) | AP=RW(0x40) | AttrIndx | Page(3) */
    ULONGLONG attr = cached ? 0x0000000000000F47ULL : 0x0000000000000F43ULL;

    ULONG p = 0u;
    while (p < pages) {
        ULONG va = iova + (p << 12);
        ULONG l3Idx = va >> 21; /* 0..2047 covering 4 GiB */
        if (l3Idx >= RTL_NUMBER_OF(vcm->L3Cpu)) return STATUS_INVALID_ADDRESS;
        if (!vcm->L3Cpu[l3Idx]) {
            ULONGLONG l3Phys = 0ULL;
            PUCHAR l3Cpu = IrisVcmAllocPtPage(&l3Phys);
            if (!l3Cpu) return STATUS_INSUFFICIENT_RESOURCES;
            vcm->L3Cpu[l3Idx] = l3Cpu;
            vcm->L3Phys[l3Idx] = l3Phys;
            ULONG gi = l3Idx >> 9;
            ULONG e2 = l3Idx & 511u;
            ((PULONGLONG)vcm->L2Cpu[gi])[e2] = l3Phys | 3ULL;
        }
        PULONGLONG l3 = (PULONGLONG)vcm->L3Cpu[l3Idx];
        ULONG startE = (va >> 12) & 511u;
        ULONG chunk = 512u - startE;
        if (chunk > pages - p) chunk = pages - p;
        for (ULONG k = 0u; k < chunk; k++) {
            l3[startE + k] = ((ULONGLONG)pfns[p + k] << 12) | attr;
        }
        p += chunk;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS IrisVcmMapMdlNoFlushLocked(QCDX_IRIS_STATE *s, ULONG iova, PMDL mdl,
                                           ULONG bytes, BOOLEAN cached) {
    return IrisVcmMapPfnsNoFlushLocked(s, iova, MmGetMdlPfnArray(mdl), bytes >> 12, cached);
}

static VOID IrisVcmUnmapPagesLocked(QCDX_IRIS_STATE *s, ULONG iova, ULONG bytes) {
    IRIS_VCM *vcm = &s->Vcm;
    ULONG pages = bytes >> 12;
    ULONG p = 0u;
    while (p < pages) {
        ULONG va = iova + (p << 12);
        ULONG l3Idx = va >> 21;
        ULONG startE = (va >> 12) & 511u;
        ULONG chunk = 512u - startE;
        if (chunk > pages - p) chunk = pages - p;
        if (l3Idx < RTL_NUMBER_OF(vcm->L3Cpu) && vcm->L3Cpu[l3Idx]) {
            PULONGLONG l3 = (PULONGLONG)vcm->L3Cpu[l3Idx];
            for (ULONG k = 0u; k < chunk; k++) {
                l3[startE + k] = 0ULL;
            }
        }
        p += chunk;
    }
    IrisVcmFlushTlbLocked(s);
}

static BOOLEAN IrisEnsureDirectOutIovaLocked(QCDX_IRIS_STATE *s, IRIS_SESSION *sess,
                                             ULONG slotIdx, ULONG needBytes) {
    if (!s || !s->Vcm.Active || !sess || slotIdx >= IRIS_PIPE_DEPTH || !needBytes ||
        needBytes > IRIS_MAX_DMA_ALLOC_BYTES) {
        return FALSE;
    }
    ULONG aligned = (needBytes + PAGE_SIZE - 1u) & ~(PAGE_SIZE - 1u);
    if (sess->DirectOutIova[slotIdx] && sess->DirectOutCap[slotIdx] >= aligned) {
        return TRUE;
    }
    if (sess->DirectOutIova[slotIdx] && sess->DirectOutCap[slotIdx]) {
        IrisVcmUnmapPagesLocked(s, sess->DirectOutIova[slotIdx], sess->DirectOutCap[slotIdx]);
        (VOID)QcdxIrisVcmFreePure(&s->Vcm.Alloc, sess->DirectOutIova[slotIdx], sess->DirectOutCap[slotIdx]);
        sess->DirectOutIova[slotIdx] = 0u;
        sess->DirectOutCap[slotIdx] = 0u;
    }
    ULONG iova = QcdxIrisVcmAllocPure(&s->Vcm.Alloc, aligned);
    if (!iova) return FALSE;
    sess->DirectOutIova[slotIdx] = iova;
    sess->DirectOutCap[slotIdx] = aligned;
    return TRUE;
}

static BOOLEAN IrisTryMapDirectOutLocked(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s,
                                         IRIS_SESSION *sess, ULONG slotIdx,
                                         ULONGLONG root, ULONGLONG outVa,
                                         ULONG chromaDelta, ULONG curOutAllocBytes,
                                         ULONG *directIovaOut, ULONG *directBytesOut) {
    if (!a || !s || !s->Vcm.Active || !s->EnableDirectOut || !sess || slotIdx >= IRIS_ENC_PIPE_DEPTH) {
        return FALSE;
    }
    if (!outVa || (outVa & (PAGE_SIZE - 1ULL)) != 0ULL || !sess->OutFrameBytes || !curOutAllocBytes) {
        return FALSE;
    }
    ULONG alignedRaw = (sess->OutFrameBytes + PAGE_SIZE - 1u) & ~(PAGE_SIZE - 1u);
    if (!alignedRaw || alignedRaw > IRIS_MAX_DMA_ALLOC_BYTES) return FALSE;

    BOOLEAN splitPlanes = FALSE;
    ULONG mapBytes = alignedRaw;
    ULONG yBytes = 0u, uvBytes = 0u;
    if (chromaDelta == 0u || (sess->OutYPlaneBytes != 0u && chromaDelta == sess->OutYPlaneBytes)) {
        if (curOutAllocBytes < alignedRaw) return FALSE;
    } else if (sess->OutYPlaneBytes != 0u && sess->OutUvPlaneBytes != 0u &&
               (sess->OutYPlaneBytes & (PAGE_SIZE - 1u)) == 0u &&
               (chromaDelta & (PAGE_SIZE - 1u)) == 0u &&
               sess->OutYPlaneBytes < chromaDelta) {
        yBytes = sess->OutYPlaneBytes;
        uvBytes = (sess->OutUvPlaneBytes + PAGE_SIZE - 1u) & ~(PAGE_SIZE - 1u);
        if ((ULONGLONG)chromaDelta + (ULONGLONG)uvBytes > (ULONGLONG)curOutAllocBytes) return FALSE;
        if (yBytes + uvBytes < alignedRaw || yBytes + uvBytes > IRIS_MAX_DMA_ALLOC_BYTES) return FALSE;
        mapBytes = yBytes + uvBytes;
        splitPlanes = TRUE;
    } else {
        return FALSE;
    }

    ULONG totalPages = mapBytes >> 12;
    if (!sess->DirectPfnScratch || sess->DirectPfnScratchCap < totalPages) {
        if (sess->DirectPfnScratch) {
            ExFreePoolWithTag(sess->DirectPfnScratch, QCDX_TAG);
            sess->DirectPfnScratch = NULL;
            sess->DirectPfnScratchCap = 0u;
        }
        sess->DirectPfnScratch = ExAllocatePool2(POOL_FLAG_NON_PAGED,
                                                 (SIZE_T)totalPages * sizeof(PFN_NUMBER), QCDX_TAG);
        if (!sess->DirectPfnScratch) return FALSE;
        sess->DirectPfnScratchCap = totalPages;
    }

    NTSTATUS st;
    if (!splitPlanes) {
        st = QcdxFetchVideoVaPfns(a, root, outVa, mapBytes, sess->DirectPfnScratch, totalPages);
    } else {
        ULONG yPages = yBytes >> 12;
        ULONG uvPages = uvBytes >> 12;
        st = QcdxFetchVideoVaPfns(a, root, outVa, yBytes, sess->DirectPfnScratch, yPages);
        if (NT_SUCCESS(st)) {
            st = QcdxFetchVideoVaPfns(a, root, outVa + (ULONGLONG)chromaDelta, uvBytes,
                                      sess->DirectPfnScratch + yPages, uvPages);
        }
    }
    if (!NT_SUCCESS(st)) return FALSE;

    if (!IrisEnsureDirectOutIovaLocked(s, sess, slotIdx, mapBytes)) return FALSE;
    ULONG iova = sess->DirectOutIova[slotIdx];
    /* Map with Attr0=NC (0xF43) to match dxgmms2 MmWriteCombined user texture pages exactly */
    st = IrisVcmMapPfnsNoFlushLocked(s, iova, sess->DirectPfnScratch, totalPages, FALSE);
    if (!NT_SUCCESS(st)) {
        IrisVcmUnmapPagesLocked(s, iova, mapBytes);
        return FALSE;
    }
    IrisVcmFlushTlbLocked(s);
    *directIovaOut = iova;
    *directBytesOut = mapBytes;
    return TRUE;
}

static BOOLEAN IrisEnsureDirectInIovaLocked(QCDX_IRIS_STATE *s, IRIS_SESSION *sess,
                                            ULONG slotIdx, ULONG needBytes) {
    if (!s || !s->Vcm.Active || !sess || slotIdx >= IRIS_ENC_PIPE_DEPTH || !needBytes ||
        needBytes > IRIS_MAX_DMA_ALLOC_BYTES) {
        return FALSE;
    }
    ULONG aligned = (needBytes + PAGE_SIZE - 1u) & ~(PAGE_SIZE - 1u);
    if (sess->DirectInIova[slotIdx] && sess->DirectInCap[slotIdx] >= aligned) {
        return TRUE;
    }
    if (sess->DirectInIova[slotIdx] && sess->DirectInCap[slotIdx]) {
        IrisVcmUnmapPagesLocked(s, sess->DirectInIova[slotIdx], sess->DirectInCap[slotIdx]);
        (VOID)QcdxIrisVcmFreePure(&s->Vcm.Alloc, sess->DirectInIova[slotIdx], sess->DirectInCap[slotIdx]);
        sess->DirectInIova[slotIdx] = 0u;
        sess->DirectInCap[slotIdx] = 0u;
    }
    ULONG iova = QcdxIrisVcmAllocPure(&s->Vcm.Alloc, aligned);
    if (!iova) return FALSE;
    sess->DirectInIova[slotIdx] = iova;
    sess->DirectInCap[slotIdx] = aligned;
    return TRUE;
}

/* Ephemeral DirectIn VCM zero-copy for hardware encode: maps user D3D11 NV12/P010
 * texture pages directly into apps_smmu CB81 (stitching 4K-aligned Y + ZeroPage
 * padding rows + UV planes when D3D11 height isn't 32-row aligned, e.g. 4K/8K).
 * Unmapped immediately when FW releases PORT_RAW (InputDone) BEFORE DX_VED_EVT_ENCODE_DONE. */
static BOOLEAN IrisTryMapDirectInLocked(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s,
                                        IRIS_SESSION *sess, ULONG slotIdx,
                                        ULONGLONG root, ULONGLONG encInVa,
                                        ULONG srcPitch, ULONG srcUvOff, ULONG srcAllocBytes,
                                        ULONG *directIovaOut, ULONG *directBytesOut) {
    if (!a || !s || !s->Vcm.Active || !s->EnableDirectOut || !sess || slotIdx >= IRIS_ENC_PIPE_DEPTH) {
        return FALSE;
    }
    ULONG dstStride = sess->EncInStrideY;
    ULONG dstYBytes = sess->EncInYBytes;
    ULONG dstFrameBytes = sess->EncInFrameBytes;
    ULONG h = sess->Height ? sess->Height : 720u;
    if (!encInVa || (encInVa & (PAGE_SIZE - 1ULL)) != 0ULL ||
        !dstStride || !dstYBytes || !dstFrameBytes || srcPitch != dstStride) {
        return FALSE;
    }
    ULONG alignedFrame = (dstFrameBytes + PAGE_SIZE - 1u) & ~(PAGE_SIZE - 1u);
    if (!alignedFrame || alignedFrame > IRIS_MAX_DMA_ALLOC_BYTES) {
        return FALSE;
    }
    ULONG totalPages = alignedFrame >> 12;
    ULONG yRealBytes = dstStride * h;
    ULONG uvRealBytes = dstStride * ((h + 1u) / 2u);
    ULONG uvRealAligned = (uvRealBytes + PAGE_SIZE - 1u) & ~(PAGE_SIZE - 1u);

    BOOLEAN contiguous = FALSE;
    if (srcUvOff == dstYBytes && srcAllocBytes >= alignedFrame) {
        contiguous = TRUE;
    } else {
        if (!a->Memory.ZeroPagePhys) return FALSE;
        if ((srcUvOff & (PAGE_SIZE - 1u)) != 0u ||
            (dstYBytes & (PAGE_SIZE - 1u)) != 0u ||
            (yRealBytes & (PAGE_SIZE - 1u)) != 0u) {
            return FALSE;
        }
        if (srcUvOff < yRealBytes || dstYBytes < yRealBytes) return FALSE;
        if ((ULONGLONG)srcUvOff + (ULONGLONG)uvRealAligned > (ULONGLONG)srcAllocBytes) return FALSE;
        if ((dstYBytes >> 12) + (uvRealAligned >> 12) > totalPages) return FALSE;
    }

    if (!sess->DirectPfnScratch || sess->DirectPfnScratchCap < totalPages) {
        if (sess->DirectPfnScratch) {
            ExFreePoolWithTag(sess->DirectPfnScratch, QCDX_TAG);
            sess->DirectPfnScratch = NULL;
            sess->DirectPfnScratchCap = 0u;
        }
        sess->DirectPfnScratch = ExAllocatePool2(POOL_FLAG_NON_PAGED,
                                                 (SIZE_T)totalPages * sizeof(PFN_NUMBER), QCDX_TAG);
        if (!sess->DirectPfnScratch) return FALSE;
        sess->DirectPfnScratchCap = totalPages;
    }

    NTSTATUS st;
    if (contiguous) {
        st = QcdxFetchVideoVaPfns(a, root, encInVa, alignedFrame, sess->DirectPfnScratch, totalPages);
    } else {
        ULONG yRealPages = yRealBytes >> 12;
        ULONG dstYPages = dstYBytes >> 12;
        ULONG uvPages = uvRealAligned >> 12;
        PFN_NUMBER zeroPfn = (PFN_NUMBER)(a->Memory.ZeroPagePhys >> 12);
        st = QcdxFetchVideoVaPfns(a, root, encInVa, yRealBytes, sess->DirectPfnScratch, yRealPages);
        if (NT_SUCCESS(st)) {
            for (ULONG p = yRealPages; p < dstYPages; p++) {
                sess->DirectPfnScratch[p] = zeroPfn;
            }
            st = QcdxFetchVideoVaPfns(a, root, encInVa + (ULONGLONG)srcUvOff, uvRealAligned,
                                      sess->DirectPfnScratch + dstYPages, uvPages);
            if (NT_SUCCESS(st)) {
                for (ULONG p = dstYPages + uvPages; p < totalPages; p++) {
                    sess->DirectPfnScratch[p] = zeroPfn;
                }
            }
        }
    }
    if (!NT_SUCCESS(st)) return FALSE;

    if (!IrisEnsureDirectInIovaLocked(s, sess, slotIdx, alignedFrame)) return FALSE;
    ULONG iova = sess->DirectInIova[slotIdx];
    /* Map with Attr0=NC (0xF43) to match dxgmms2 MmWriteCombined D3D11 surfaces */
    st = IrisVcmMapPfnsNoFlushLocked(s, iova, sess->DirectPfnScratch, totalPages, FALSE);
    if (!NT_SUCCESS(st)) {
        IrisVcmUnmapPagesLocked(s, iova, alignedFrame);
        return FALSE;
    }
    IrisVcmFlushTlbLocked(s);
    *directIovaOut = iova;
    *directBytesOut = alignedFrame;
    return TRUE;
}

static NTSTATUS IrisDmaAllocFull(QCDX_IRIS_STATE *s, ULONG bytes, BOOLEAN cached,
                                 BOOLEAN needCpuMap, IRIS_DMA_BUF *out) {
    if (!out || !bytes || bytes > IRIS_MAX_DMA_ALLOC_BYTES) {
        return STATUS_INVALID_PARAMETER;
    }
    ULONG aligned = (bytes + PAGE_SIZE - 1u) & ~(PAGE_SIZE - 1u);
    if (aligned < bytes || aligned > IRIS_MAX_DMA_ALLOC_BYTES) {
        return STATUS_INVALID_PARAMETER;
    }
    MEMORY_CACHING_TYPE ctype = cached ? MmCached : MmWriteCombined;

    if (s && s->Vcm.Active) {
        ULONG numChunks = (aligned + IRIS_DMA_MDL_CHUNK_BYTES - 1u) / IRIS_DMA_MDL_CHUNK_BYTES;
        if (numChunks == 0u || numChunks > IRIS_DMA_MAX_CHUNKS) {
            return STATUS_INVALID_PARAMETER;
        }
        ULONG iova = QcdxIrisVcmAllocPure(&s->Vcm.Alloc, aligned);
        if (!iova) {
            return STATUS_INSUFFICIENT_RESOURCES;
        }

        IRIS_DMA_BUF tmp;
        RtlZeroMemory(&tmp, sizeof(tmp));
        tmp.Phys = (ULONGLONG)iova;
        tmp.Bytes = aligned;
        tmp.Cached = cached;
        tmp.CpuMapped = needCpuMap;
        tmp.VcmMapped = TRUE;

        PHYSICAL_ADDRESS low = {0}, high = {0}, skip = {0};
        high.QuadPart = 0xFFFFFFFFFFFULL;
        ULONG rem = aligned;
        ULONG curOff = 0u;
        NTSTATUS st = STATUS_SUCCESS;

        for (ULONG c = 0u; c < numChunks; c++) {
            ULONG chunkSz = (rem > IRIS_DMA_MDL_CHUNK_BYTES) ? IRIS_DMA_MDL_CHUNK_BYTES : rem;
            PMDL mdl = MmAllocatePagesForMdlEx(low, high, skip, chunkSz, ctype, MM_ALLOCATE_FULLY_REQUIRED);
            if (!mdl) {
                st = STATUS_INSUFFICIENT_RESOURCES;
                break;
            }
            PUCHAR cpu = NULL;
            if (needCpuMap) {
                cpu = MmMapLockedPagesSpecifyCache(mdl, KernelMode, ctype, NULL, FALSE,
                                                   NormalPagePriority | MdlMappingNoExecute);
                if (!cpu) {
                    MmFreePagesFromMdl(mdl);
                    ExFreePool(mdl);
                    st = STATUS_INSUFFICIENT_RESOURCES;
                    break;
                }
                RtlZeroMemory(cpu, chunkSz);
            }
            st = IrisVcmMapMdlNoFlushLocked(s, iova + curOff, mdl, chunkSz, cached);
            if (!NT_SUCCESS(st)) {
                if (cpu) MmUnmapLockedPages(cpu, mdl);
                MmFreePagesFromMdl(mdl);
                ExFreePool(mdl);
                break;
            }
            tmp.Mdls[c] = mdl;
            tmp.ChunkCpu[c] = cpu;
            tmp.ChunkBytes[c] = chunkSz;
            tmp.ChunkCount = c + 1u;
            curOff += chunkSz;
            rem -= chunkSz;
        }

        if (!NT_SUCCESS(st)) {
            if (curOff > 0u) {
                IrisVcmUnmapPagesLocked(s, iova, curOff);
            }
            for (ULONG c = 0u; c < tmp.ChunkCount; c++) {
                if (tmp.ChunkCpu[c] && tmp.Mdls[c]) {
                    MmUnmapLockedPages(tmp.ChunkCpu[c], tmp.Mdls[c]);
                }
                if (tmp.Mdls[c]) {
                    MmFreePagesFromMdl(tmp.Mdls[c]);
                    ExFreePool(tmp.Mdls[c]);
                }
            }
            (VOID)QcdxIrisVcmFreePure(&s->Vcm.Alloc, iova, aligned);
            return st;
        }

        IrisVcmFlushTlbLocked(s);
        if (needCpuMap && tmp.ChunkCount == 1u) {
            tmp.Cpu = tmp.ChunkCpu[0];
        }
        *out = tmp;
        return STATUS_SUCCESS;
    }

    /* Fallback: contiguous 32-bit physical DMA window [0x80000000, 0xDFFFFFFF] */
    PHYSICAL_ADDRESS low = {0}, high = {0}, bound = {0};
    low.QuadPart = (LONGLONG)IRIS_DMA_WINDOW_BASE;
    high.QuadPart = (LONGLONG)(IRIS_DMA_WINDOW_END - 1ULL);
    PUCHAR cpu = MmAllocateContiguousMemorySpecifyCache(aligned, low, high, bound, ctype);
    if (!cpu) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    ULONGLONG phys = (ULONGLONG)MmGetPhysicalAddress(cpu).QuadPart;
    if (!QcdxIrisDmaWindowValidPure(phys, aligned)) {
        MmFreeContiguousMemorySpecifyCache(cpu, aligned, ctype);
        return STATUS_INVALID_ADDRESS;
    }
    RtlZeroMemory(cpu, aligned);
    KeMemoryBarrier();
    RtlZeroMemory(out, sizeof(*out));
    out->Cpu = cpu;
    out->Phys = phys;
    out->Bytes = aligned;
    out->Cached = cached;
    out->CpuMapped = TRUE;
    out->VcmMapped = FALSE;
    return STATUS_SUCCESS;
}

static NTSTATUS IrisDmaAllocEx(QCDX_IRIS_STATE *s, ULONG bytes, BOOLEAN cached, IRIS_DMA_BUF *out) {
    return IrisDmaAllocFull(s, bytes, cached, TRUE, out);
}

static NTSTATUS IrisDmaAlloc(QCDX_IRIS_STATE *s, ULONG bytes, IRIS_DMA_BUF *out) {
    /* VPU-only internal/DPB buffers: skip Kernel VA System PTE mapping (saves 650+ MiB PTEs on 8K). */
    return IrisDmaAllocFull(s, bytes, FALSE, FALSE, out);
}

static VOID IrisDmaFree(QCDX_IRIS_STATE *s, IRIS_DMA_BUF *buf) {
    if (!buf) return;
    if (buf->VcmMapped && buf->ChunkCount > 0u) {
        if (s && s->Vcm.Active && buf->Phys && buf->Bytes) {
            IrisVcmUnmapPagesLocked(s, (ULONG)buf->Phys, buf->Bytes);
            (VOID)QcdxIrisVcmFreePure(&s->Vcm.Alloc, (ULONG)buf->Phys, buf->Bytes);
        }
        for (ULONG c = 0u; c < buf->ChunkCount && c < IRIS_DMA_MAX_CHUNKS; c++) {
            if (buf->ChunkCpu[c] && buf->Mdls[c]) {
                MmUnmapLockedPages(buf->ChunkCpu[c], buf->Mdls[c]);
            }
            if (buf->Mdls[c]) {
                MmFreePagesFromMdl(buf->Mdls[c]);
                ExFreePool(buf->Mdls[c]);
            }
        }
    } else if (buf->Cpu && buf->Bytes) {
        MmFreeContiguousMemorySpecifyCache(buf->Cpu, buf->Bytes,
                                           buf->Cached ? MmCached : MmWriteCombined);
    }
    RtlZeroMemory(buf, sizeof(*buf));
}

static NTSTATUS IrisEnsureStagingBufEx(QCDX_IRIS_STATE *s, IRIS_DMA_BUF *buf, ULONG minBytes, BOOLEAN cached) {
    BOOLEAN wantVcm = (s && s->Vcm.Active) ? TRUE : FALSE;
    if (IrisDmaValid(buf) && buf->CpuMapped && buf->Bytes >= minBytes &&
        buf->Cached == cached && buf->VcmMapped == wantVcm) {
        return STATUS_SUCCESS;
    }
    IrisDmaFree(s, buf);
    return IrisDmaAllocFull(s, minBytes, cached, TRUE, buf);
}

static VOID IrisDmaZeroHead(const IRIS_DMA_BUF *buf, ULONG maxBytes) {
    if (!IrisDmaValid(buf) || !buf->CpuMapped) return;
    PUCHAR p = buf->VcmMapped ? buf->ChunkCpu[0] : buf->Cpu;
    ULONG avail = buf->VcmMapped ? buf->ChunkBytes[0] : buf->Bytes;
    if (!p || !avail) return;
    ULONG n = (maxBytes < avail) ? maxBytes : avail;
    RtlZeroMemory(p, n);
}

static ULONG IrisDmaReadU32Head(const IRIS_DMA_BUF *buf) {
    if (!IrisDmaValid(buf) || !buf->CpuMapped) return 0u;
    PUCHAR p = buf->VcmMapped ? buf->ChunkCpu[0] : buf->Cpu;
    ULONG avail = buf->VcmMapped ? buf->ChunkBytes[0] : buf->Bytes;
    if (!p || avail < 4u) return 0u;
    ULONG v = 0u;
    RtlCopyMemory(&v, p, sizeof(v));
    return v;
}

static NTSTATUS IrisCopyDmaBufToVideoVa(QCDX_ADAPTER *a, ULONGLONG root, ULONGLONG dstVa,
                                        const IRIS_DMA_BUF *src, ULONG srcOff, ULONG copyBytes) {
    if (!a || !dstVa || !IrisDmaValid(src) || !src->CpuMapped || !copyBytes) {
        return STATUS_INVALID_PARAMETER;
    }
    if ((ULONGLONG)srcOff + (ULONGLONG)copyBytes > (ULONGLONG)src->Bytes) {
        return STATUS_BUFFER_OVERFLOW;
    }
    if (!src->VcmMapped) {
        if (!src->Cpu) return STATUS_INVALID_PARAMETER;
        return QcdxCopyVideoVaChunked(a, root, dstVa, src->Cpu + srcOff, copyBytes, TRUE);
    }
    ULONG curOff = 0u;
    ULONG rem = copyBytes;
    ULONG dstOff = 0u;
    for (ULONG c = 0u; c < src->ChunkCount && rem > 0u; c++) {
        ULONG cSz = src->ChunkBytes[c];
        if (srcOff >= curOff + cSz) {
            curOff += cSz;
            continue;
        }
        ULONG inChunkOff = (srcOff > curOff) ? (srcOff - curOff) : 0u;
        ULONG take = cSz - inChunkOff;
        if (take > rem) take = rem;
        if (!src->ChunkCpu[c]) return STATUS_INVALID_PARAMETER;
        NTSTATUS st = QcdxCopyVideoVaChunked(a, root, dstVa + (ULONGLONG)dstOff,
                                             src->ChunkCpu[c] + inChunkOff, take, TRUE);
        if (!NT_SUCCESS(st)) return st;
        dstOff += take;
        rem -= take;
        curOff += cSz;
    }
    return (rem == 0u) ? STATUS_SUCCESS : STATUS_BUFFER_OVERFLOW;
}

static ULONG IrisDmaReadHead(const IRIS_DMA_BUF *buf, UCHAR *out, ULONG maxBytes) {
    if (!IrisDmaValid(buf) || !buf->CpuMapped || !out || !maxBytes) return 0u;
    if (!buf->VcmMapped) {
        if (!buf->Cpu) return 0u;
        ULONG n = (maxBytes < buf->Bytes) ? maxBytes : buf->Bytes;
        RtlCopyMemory(out, buf->Cpu, n);
        return n;
    }
    ULONG copied = 0u;
    for (ULONG c = 0u; c < buf->ChunkCount && copied < maxBytes; c++) {
        if (!buf->ChunkCpu[c] || !buf->ChunkBytes[c]) break;
        ULONG take = maxBytes - copied;
        if (take > buf->ChunkBytes[c]) take = buf->ChunkBytes[c];
        RtlCopyMemory(out + copied, buf->ChunkCpu[c], take);
        copied += take;
    }
    return copied;
}

static NTSTATUS IrisCopyVideoVaToDmaBufAtOffset(QCDX_ADAPTER *a, ULONGLONG root, ULONGLONG srcVa,
                                                const IRIS_DMA_BUF *dst, ULONG dstOff, ULONG copyBytes) {
    if (!a || !srcVa || !IrisDmaValid(dst) || !dst->CpuMapped || !copyBytes) {
        return STATUS_INVALID_PARAMETER;
    }
    if ((ULONGLONG)dstOff + (ULONGLONG)copyBytes > (ULONGLONG)dst->Bytes) {
        return STATUS_BUFFER_OVERFLOW;
    }
    if (!dst->VcmMapped) {
        if (!dst->Cpu) return STATUS_INVALID_PARAMETER;
        return QcdxCopyVideoVaChunked(a, root, srcVa, dst->Cpu + dstOff, copyBytes, FALSE);
    }
    ULONG curOff = 0u;
    ULONG rem = copyBytes;
    ULONG srcOff = 0u;
    for (ULONG c = 0u; c < dst->ChunkCount && rem > 0u; c++) {
        ULONG cSz = dst->ChunkBytes[c];
        if (dstOff >= curOff + cSz) {
            curOff += cSz;
            continue;
        }
        ULONG inChunkOff = (dstOff > curOff) ? (dstOff - curOff) : 0u;
        ULONG take = cSz - inChunkOff;
        if (take > rem) take = rem;
        if (!dst->ChunkCpu[c]) return STATUS_INVALID_PARAMETER;
        NTSTATUS st = QcdxCopyVideoVaChunked(a, root, srcVa + (ULONGLONG)srcOff,
                                             dst->ChunkCpu[c] + inChunkOff, take, FALSE);
        if (!NT_SUCCESS(st)) return st;
        srcOff += take;
        rem -= take;
        curOff += cSz;
    }
    return (rem == 0u) ? STATUS_SUCCESS : STATUS_BUFFER_OVERFLOW;
}

static NTSTATUS IrisCopyVideoVaToDmaBuf(QCDX_ADAPTER *a, ULONGLONG root, ULONGLONG srcVa,
                                        const IRIS_DMA_BUF *dst, ULONG copyBytes) {
    return IrisCopyVideoVaToDmaBufAtOffset(a, root, srcVa, dst, 0u, copyBytes);
}

static NTSTATUS IrisInitQueues(QCDX_IRIS_STATE *s) {
    if (!s->QueueVa) {
        NTSTATUS st = IrisDmaAllocEx(s, IRIS_UC_REGION_BYTES, FALSE, &s->QueueBuf);
        if (!NT_SUCCESS(st)) return st;
        s->QueueVa = s->QueueBuf.Cpu;
        s->QueuePhys = s->QueueBuf.Phys;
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
    const UCHAR *src = (const UCHAR *)(s->QueueVa + IRIS_SFR_OFFSET + 4u);
    ULONG maxScan = 1024u;
    if (IRIS_SFR_OFFSET + 4u + maxScan > IRIS_UC_REGION_BYTES) {
        maxScan = IRIS_UC_REGION_BYTES - IRIS_SFR_OFFSET - 4u;
    }
    /* Measure full SFR text (skipping embedded single NULs between banner and crash text) */
    ULONG len = 0u;
    for (ULONG i = 0u; i < maxScan; i++) {
        UCHAR c = src[i];
        if (c == 0u) {
            if (i + 1u < maxScan && src[i + 1u] >= 0x20u && src[i + 1u] < 0x7Fu) {
                continue;
            }
            break;
        }
        len = i + 1u;
    }
    while (len > 0u && (src[len - 1u] == ' ' || src[len - 1u] == '\r' || src[len - 1u] == '\n' || src[len - 1u] == 0u)) {
        len--;
    }
    ULONG cap = (ULONG)(sizeof(s->SfrText) - 1u);
    ULONG start = (len > cap) ? (len - cap) : 0u;
    RtlZeroMemory(s->SfrText, sizeof(s->SfrText));
    ULONG out = 0u;
    for (ULONG i = start; i < len && out < cap; i++) {
        UCHAR c = src[i];
        if (c == 0u) {
            s->SfrText[out++] = '|';
        } else {
            s->SfrText[out++] = (c >= 0x20u && c < 0x7Fu) ? (CHAR)c : ' ';
        }
    }
    s->SfrText[out] = '\0';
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
    if (sess->EvtReady) {
        KeSetEvent(sess->EvtReady, IO_NO_INCREMENT, FALSE);
    }
}

static IRIS_SESSION *IrisLookupSession(QCDX_IRIS_STATE *s, uint64_t handle) {
    if (!s || handle == 0ULL || handle > IRIS_MAX_SESSIONS) return NULL;
    IRIS_SESSION *sess = &s->Sessions[handle - 1ULL];
    return sess->Active ? sess : NULL;
}

static IRIS_SESSION *IrisLookupOwnedSession(QCDX_IRIS_STATE *s, uint64_t handle, PVOID ownerDevice) {
    IRIS_SESSION *sess = IrisLookupSession(s, handle);
    if (!sess) return NULL;
    PVOID curProc = (PVOID)PsGetCurrentProcess();
    if (sess->OwnerProcess && sess->OwnerProcess != curProc) return NULL;
    if (ownerDevice && sess->OwnerDevice && sess->OwnerDevice != ownerDevice) return NULL;
    return sess;
}

static ULONG IrisCollectEncodeSlotsLocked(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s,
                                          IRIS_SESSION *sess);

static NTSTATUS IrisQueueSingleBuf(QCDX_IRIS_STATE *s, IRIS_SESSION *sess,
                                   ULONG bufType, ULONG port,
                                   const IRIS_DMA_BUF *dmaBuf, ULONG idx,
                                   ULONG dataSize, ULONGLONG timestamp);

static NTSTATUS IrisDrainMessages(QCDX_IRIS_STATE *s, ULONG expectSessionId,
                                  ULONG expectType, ULONG expectPacketId,
                                  ULONG timeoutMs, BOOLEAN *gotOk, IRIS_SESSION *outSess) {
    UCHAR pktBuf[1024];
    ULONGLONG start = KeQueryInterruptTime();
    ULONGLONG end = start + (ULONGLONG)timeoutMs * 10000ULL;
    uint32_t spinBudgetUs = 0u;
    (VOID)QcdxIrisComputePollDelayUsPure(s->CurrentPllMhz, 0u, &spinBudgetUs);
    ULONGLONG spinEnd = start + (ULONGLONG)spinBudgetUs * 10ULL;
    ULONG emptyIters = 0u;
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
            if (s->State != 3u && dbgSize > 17u) {
                ULONG limDbg = (dbgSize < sizeof(pktBuf)) ? dbgSize : (ULONG)(sizeof(pktBuf) - 1u);
                ULONG curLen = 0u;
                while (curLen < sizeof(s->SfrText) - 1u && s->SfrText[curLen] != '\0') curLen++;
                if (curLen > 0u && curLen < sizeof(s->SfrText) - 4u) {
                    if (s->SfrText[0] == 'I' && s->SfrText[1] == 'n' && s->SfrText[2] == 'i' && s->SfrText[3] == 't') {
                        curLen = 0u;
                        RtlZeroMemory(s->SfrText, sizeof(s->SfrText));
                    } else {
                        s->SfrText[curLen++] = '|';
                    }
                }
                for (ULONG di = 17u; di < limDbg && curLen < sizeof(s->SfrText) - 1u; di++) {
                    UCHAR ch = pktBuf[di];
                    if (ch == 0u) break;
                    if (ch >= 0x20u && ch < 0x7Fu) {
                        s->SfrText[curLen++] = (CHAR)ch;
                    }
                }
                s->SfrText[curLen] = '\0';
            }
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
            BOOLEAN sawNoOutInHdr = FALSE;
            BOOLEAN skippedDualInHdr = FALSE;
            LONG    inDoneSlotInHdr = -1;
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
                    case IRIS_HFI_PROP_TIER:
                        pktSess->PscTier = v0;
                        break;
                    case IRIS_HFI_PROP_SIGNAL_COLOR_INFO:
                        pktSess->PscColorInfo = v0;
                        break;
                    case IRIS_HFI_PROP_AV1_FILM_GRAIN_PRESENT:
                        pktSess->PscAv1FilmGrain = v0;
                        break;
                    case IRIS_HFI_PROP_AV1_SUPER_BLOCK_ENABLED:
                        pktSess->PscAv1SuperBlock = v0;
                        break;
                    case IRIS_HFI_PROP_PICTURE_TYPE:
                        pktSess->LastHfiPicType = v0;
                        break;
                    case IRIS_HFI_PROP_NO_OUTPUT:
                        pktSess->NoOutputFlag = TRUE;
                        break;
                    default:
                        break;
                    }
                }
                if (pktSess && p->Type == IRIS_HFI_PROP_NO_OUTPUT) {
                    pktSess->NoOutputFlag = TRUE;
                    sawNoOutInHdr = TRUE;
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
                        if (hb->Index == 0xFEu) {
                            if (isInBuf) pktSess->Av1DefInputDone = TRUE;
                            if (isOutBuf) pktSess->Av1DefOutputDone = TRUE;
                        } else if (hb->Index < (pktSess->IsEncode ? IRIS_ENC_PIPE_DEPTH : IRIS_PIPE_DEPTH)) {
                            ULONG slotIdx = hb->Index;
                            if (pktSess->IsEncode) {
                                IRIS_ENC_SLOT *es = &pktSess->EncPipe[slotIdx];
                                if (isInBuf) {
                                    pktSess->InputBufDone = TRUE;
                                    if (es->InUse) {
                                        es->InputDone = TRUE;
                                    }
                                }
                                if (isOutBuf) {
                                    pktSess->LastOutFilledLen = hb->DataSize;
                                    pktSess->LastOutFilledOffset = hb->DataOffset;
                                    if (hb->Timestamp != 0ULL) pktSess->LastTimestamp = hb->Timestamp;
                                    pktSess->OutputBufDone = TRUE;
                                    if (es->InUse) {
                                        es->OutFilledLen = hb->DataSize;
                                        es->OutFilledOffset = hb->DataOffset;
                                        if (hb->Timestamp != 0ULL) es->Timestamp = hb->Timestamp;
                                        es->HfiPicType = pktSess->LastHfiPicType;
                                        es->OutputDone = TRUE;
                                    }
                                }
                            } else {
                                IRIS_PIPE_SLOT *ps = &pktSess->Pipe[slotIdx];
                                if (isInBuf) {
                                    pktSess->InputBufDone = TRUE;
                                    if (ps->InUse) {
                                        ps->InputDone = TRUE;
                                        inDoneSlotInHdr = (LONG)slotIdx;
                                    }
                                }
                                if (isOutBuf) {
                                    /* vpufix16 Patch 25d: AV1 show_frame==0 && showable_frame==1 emits an
                                     * initial 0-byte FBD #1 followed by visible show_existing_frame FBD #2.
                                     * Re-queue StagingOut[slotIdx] and keep slot alive for FBD #2! */
                                    if (ps->InUse && ps->SkipFirstEmptyFbd && hb->DataSize == 0u) {
                                        ps->SkipFirstEmptyFbd = FALSE;
                                        skippedDualInHdr = TRUE;
                                        (VOID)IrisQueueSingleBuf(s, pktSess, IRIS_HFI_BUF_RAW, IRIS_HFI_PORT_RAW,
                                                                 &pktSess->StagingOut[slotIdx], slotIdx, 0u, 0ULL);
                                    } else {
                                        pktSess->LastOutFilledLen = hb->DataSize;
                                        pktSess->LastOutFilledOffset = hb->DataOffset;
                                        pktSess->LastTimestamp = hb->Timestamp;
                                        pktSess->OutputBufDone = TRUE;
                                        if (ps->InUse) {
                                            ps->OutFilledLen = hb->DataSize;
                                            ps->OutputDone = TRUE;
                                        }
                                    }
                                }
                            }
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
                if (outSess && !outSess->IsEncode && hdr->SessionId == expectSessionId &&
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

            if (sawNoOutInHdr && pktSess && !skippedDualInHdr) {
                ULONG targetSlot = (inDoneSlotInHdr >= 0)
                                   ? (ULONG)inDoneSlotInHdr
                                   : (pktSess->PipeHead % IRIS_PIPE_DEPTH);
                if (pktSess->Pipe[targetSlot].InUse &&
                    !pktSess->Pipe[targetSlot].DualFbdFrame &&
                    !pktSess->Pipe[targetSlot].SkipFirstEmptyFbd) {
                    pktSess->Pipe[targetSlot].NoOutput = TRUE;
                }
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
                sessMatch && outSess &&
                (outSess->OutputBufDone || (outSess->InputBufDone && outSess->NoOutputFlag))) {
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
        if (KeQueryInterruptTime() < spinEnd) {
            KeStallExecutionProcessor(10);
        } else {
            ULONG waitUs = QcdxIrisComputePollDelayUsPure(s->CurrentPllMhz, emptyIters, NULL);
            if (outSess && outSess->IsEncode && outSess->AppliedHfiRc == 1u && waitUs > 100u) {
                /* Tight 100 us polling for STAGE_1 real-time streaming encode to eliminate
                 * 250..800 us completion-wakeup jitter per frame. */
                waitUs = 100u;
            }
            if (emptyIters < 16u) emptyIters++;
            IrisWaitHiResUs(s, waitUs);
        }
    } while (KeQueryInterruptTime() < end);

    if (expectType == 0u) {
        if (gotOk) *gotOk = TRUE;
        return STATUS_SUCCESS;
    }
    if (s->HfiDbgCount == 0u) {
        IrisCaptureSfr(s);
    }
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
    CHAR savedSfr[sizeof(s->SfrText)];
    BOOLEAN hadCrashSfr = FALSE;
    if (s->State == 3u) {
        if (s->SfrText[0] != '\0') {
            RtlCopyMemory(savedSfr, s->SfrText, sizeof(savedSfr));
            hadCrashSfr = TRUE;
        }
        IrisShutdownLocked(s);
    }
    s->State = 1u;
    s->LastStep = 10u;
    s->InitStatus = STATUS_PENDING;
    s->HfiInitOk = 0u;
    s->HfiMsgCount = 0u;
    s->HfiDbgCount = 0u;
    RtlZeroMemory(s->FwVersion, sizeof(s->FwVersion));
    if (hadCrashSfr) {
        RtlCopyMemory(s->SfrText, savedSfr, sizeof(s->SfrText));
    } else {
        RtlZeroMemory(s->SfrText, sizeof(s->SfrText));
    }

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

    s->LastStep = 55u;
    IrisVcmStartLocked(a, s);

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

static ULONG IrisPortForIntBufType(ULONG bufType, BOOLEAN isEncode) {
    switch (bufType) {
    case IRIS_HFI_BUF_SCRATCH:      /* HFI_BUFFER_BIN */
    case IRIS_HFI_BUF_LINE:         /* HFI_BUFFER_LINE */
    case IRIS_HFI_BUF_SCRATCH_1:    /* HFI_BUFFER_COMV */
    case IRIS_HFI_BUF_PERSIST_1:    /* HFI_BUFFER_NON_COMV */
    case IRIS_HFI_BUF_PARTIAL_DATA: /* HFI_BUFFER_PARTIAL_DATA (AV1 IBC) */
        return IRIS_HFI_PORT_BITSTREAM;
    case IRIS_HFI_BUF_DPB:
        /* Per Linux iris_hfi_gen2_command.c:127/143: DPB/SCRATCH_2 is PORT_RAW on decode, PORT_BITSTREAM on encode */
        return isEncode ? IRIS_HFI_PORT_BITSTREAM : IRIS_HFI_PORT_RAW;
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
    ULONGLONG px = (ULONGLONG)sess->Width * (ULONGLONG)sess->Height;
    ULONG reconCnt = (sess->EncBFrames > 1u) ? 5u
                   : ((sess->EncBFrames > 0u) ? 4u
                   : ((px > 4096ULL * 2160ULL) ? 2u : 3u));
    if (!QcdxIrisCalcEncIntBufSizesExPure(sess->Width, sess->Height, sess->Codec, reconCnt,
                                          sess->IntBufTypes, sess->IntBufSizes, &cnt)) {
        return STATUS_INVALID_PARAMETER;
    }
    sess->IntBufCount = cnt;
    return STATUS_SUCCESS;
}

static NTSTATUS IrisAllocSessionInternalBufs(QCDX_IRIS_STATE *s, IRIS_SESSION *sess) {
    for (ULONG i = 0; i < 4u; i++) {
        IrisDmaFree(s, &sess->IntBufs[i]);
    }
    IrisDmaFree(s, &sess->LineBuf);
    IrisDmaFree(s, &sess->NonComvBuf);
    IrisDmaFree(s, &sess->PartialBuf);
    for (ULONG i = 0; i < RTL_NUMBER_OF(sess->DpbBufs); i++) {
        IrisDmaFree(s, &sess->DpbBufs[i]);
    }
    for (ULONG i = 0; i < RTL_NUMBER_OF(sess->RetiredBufs); i++) {
        IrisDmaFree(s, &sess->RetiredBufs[i]);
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
        NTSTATUS st = IrisDmaAlloc(s, bytes, &sess->IntBufs[i]);
        if (!NT_SUCCESS(st) && !sess->IsEncode &&
            sess->IntBufTypes[i] == IRIS_HFI_BUF_PERSIST && bytes > 0x200000u) {
            /* Graceful fallback if 9.3 MiB contiguous 32-bit physical memory is fragmented */
            st = IrisDmaAlloc(s, 0x200000u, &sess->IntBufs[i]);
            if (!NT_SUCCESS(st)) {
                st = IrisDmaAlloc(s, 0x100000u, &sess->IntBufs[i]);
            }
        }
        if (!NT_SUCCESS(st)) {
            for (ULONG j = 0; j < 4u; j++) IrisDmaFree(s, &sess->IntBufs[j]);
            return st;
        }
    }

    if (!sess->IsEncode) {
        ULONGLONG w = QcdxIrisClampDim(sess->Width, 1280u, 64u, DX_VED_MAX_WIDTH);
        ULONGLONG h = QcdxIrisClampDim(sess->Height, 720u, 64u, DX_VED_MAX_HEIGHT);
        sess->AllocW = (ULONG)w;
        sess->AllocH = (ULONG)h;

        /* Generous SM8750 LINE buffer (covers hfi_buffer_line_* + size_vpss_lb with OPB_ENABLE=1;
         * AV1 OPB multiplies by 2 per iris_vpu_buffer.c:812, up to 32 MiB for 8K in VCM mode). */
        ULONGLONG feTop = 640ULL * ((w + 15ULL) & ~15ULL) * 3ULL;
        ULONGLONG vpssLb = ((((w + 31ULL) / 32ULL) * 256ULL + 32ULL * 256ULL) * 2ULL) +
                           (64ULL * ((h + 7ULL) & ~7ULL));
        ULONGLONG lineBytes = feTop + vpssLb + 0x100000ULL;
        if (sess->Codec == DX_VED_CODEC_AV1) {
            lineBytes = (lineBytes + 0x100000ULL) * 2ULL;
        }
        lineBytes = (lineBytes + 0xFFFULL) & ~0xFFFULL;
        if (lineBytes < 0x200000ULL) lineBytes = 0x200000ULL;
        ULONGLONG lineMax = (s && s->Vcm.Active) ? 0x4000000ULL : 0x1000000ULL;
        if (lineBytes > lineMax) lineBytes = lineMax;

        /* Exact SM8750 hfi_buffer_non_comv_h265d/h264d (0 for VP9/AV1, >=0x220000 for 4K HEVC) */
        ULONG nonComvBytes = QcdxIrisCalcDecNonComvBytesPure((ULONG)w, (ULONG)h, sess->Codec);
        /* Exact SM8750 hfi_buffer_ibc_av1d (HFI_BUFFER_PARTIAL_DATA=0x5, required for AV1) */
        ULONG partialBytes = (sess->Codec == DX_VED_CODEC_AV1)
                             ? QcdxIrisCalcAv1PartialBytesPure((ULONG)w, (ULONG)h)
                             : 0u;

        NTSTATUS st = IrisDmaAlloc(s, (ULONG)lineBytes, &sess->LineBuf);
        if (NT_SUCCESS(st) && nonComvBytes > 0u) st = IrisDmaAlloc(s, nonComvBytes, &sess->NonComvBuf);
        if (NT_SUCCESS(st) && partialBytes > 0u) st = IrisDmaAlloc(s, partialBytes, &sess->PartialBuf);
        if (!NT_SUCCESS(st)) {
            for (ULONG j = 0; j < 4u; j++) IrisDmaFree(s, &sess->IntBufs[j]);
            IrisDmaFree(s, &sess->LineBuf);
            IrisDmaFree(s, &sess->NonComvBuf);
            IrisDmaFree(s, &sess->PartialBuf);
            return st;
        }
    } else {
        /* SM8750 VPU35 encoder also requires HFI_BUFFER_LINE (8) and HFI_BUFFER_DPB / SCRATCH_2 (6) on PORT_BITSTREAM */
        ULONG w = QcdxIrisClampDim(sess->Width, 1280u, 96u, DX_VED_MAX_WIDTH);
        ULONG h = QcdxIrisClampDim(sess->Height, 720u, 96u, DX_VED_MAX_HEIGHT);
        BOOLEAN is10Bit = (sess->PixelFormat == DX_VED_FMT_P010) || (sess->Codec == DX_VED_CODEC_HEVC_10BIT);
        ULONGLONG px = (ULONGLONG)w * (ULONGLONG)h;
        ULONG reconCnt = (sess->EncBFrames > 1u) ? 5u
                       : ((sess->EncBFrames > 0u) ? 4u
                       : ((px > 4096ULL * 2160ULL) ? 2u : 3u));
        ULONG lineBytes = QcdxIrisCalcEncLineBytesPure(w, h, sess->Codec, is10Bit ? 1 : 0);
        ULONG dpbBytes = QcdxIrisCalcEncDpbBytesPure(w, h, is10Bit ? 1 : 0, reconCnt);
        sess->AllocW = w;
        sess->AllocH = h;
        NTSTATUS st = IrisDmaAlloc(s, lineBytes, &sess->LineBuf);
        if (NT_SUCCESS(st)) st = IrisDmaAlloc(s, dpbBytes, &sess->DpbBufs[0]);
        if (!NT_SUCCESS(st)) {
            for (ULONG j = 0; j < 4u; j++) IrisDmaFree(s, &sess->IntBufs[j]);
            IrisDmaFree(s, &sess->LineBuf);
            IrisDmaFree(s, &sess->DpbBufs[0]);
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
    if (!IrisDmaValid(dmaBuf)) {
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
    if (!IrisDmaValid(dmaBuf)) {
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
        IrisDmaFree(s, dmaBuf);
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
    if (vedCodec == DX_VED_CODEC_H264) {
        outProps[n++] = IRIS_HFI_PROP_CODED_FRAMES;
    }
    outProps[n++] = IRIS_HFI_PROP_BUFFER_FW_MIN_OUTPUT_COUNT;
    if (vedCodec == DX_VED_CODEC_H264) {
        outProps[n++] = IRIS_HFI_PROP_PIC_ORDER_CNT_TYPE;
    }
    outProps[n++] = IRIS_HFI_PROP_PROFILE;
    outProps[n++] = IRIS_HFI_PROP_LEVEL;
    if (vedCodec == DX_VED_CODEC_HEVC_8BIT || vedCodec == DX_VED_CODEC_HEVC_10BIT ||
        vedCodec == DX_VED_CODEC_AV1) {
        outProps[n++] = IRIS_HFI_PROP_TIER;
    }
    if (vedCodec == DX_VED_CODEC_AV1) {
        outProps[n++] = IRIS_HFI_PROP_AV1_FILM_GRAIN_PRESENT;
        outProps[n++] = IRIS_HFI_PROP_AV1_SUPER_BLOCK_ENABLED;
    }
    if (vedCodec != DX_VED_CODEC_VP9_8BIT && vedCodec != DX_VED_CODEC_VP9_10BIT) {
        outProps[n++] = IRIS_HFI_PROP_SIGNAL_COLOR_INFO;
    }
    return n;
}

static NTSTATUS IrisSendDecodePortProps(QCDX_IRIS_STATE *s, IRIS_SESSION *sess, ULONG port) {
    /*
     * Per SM8750 Linux iris_hfi_gen2_command.c / iris_hfi_gen2.c:1787-1875 & vpufix16 (0x1402371a0):
     *   - On HFI_PORT_BITSTREAM (1): PROFILE/LEVEL/TIER use U32_ENUM (9), SIGNAL_COLOR_INFO uses U32_PACK (10).
     *   - On HFI_PORT_RAW (2) (echoing PSC params): ALL 32-bit properties use U32 (1), CROP_OFFSETS uses 64B (13).
     */
    ULONG enumType = (port == IRIS_HFI_PORT_BITSTREAM) ? IRIS_HFI_PAYLOAD_U32_ENUM : IRIS_HFI_PAYLOAD_U32;
    ULONG packType = (port == IRIS_HFI_PORT_BITSTREAM) ? IRIS_HFI_PAYLOAD_U32_PACK : IRIS_HFI_PAYLOAD_U32;
    BOOLEAN isHevc = (sess->Codec == DX_VED_CODEC_HEVC_8BIT || sess->Codec == DX_VED_CODEC_HEVC_10BIT);
    BOOLEAN isVp9  = (sess->Codec == DX_VED_CODEC_VP9_8BIT || sess->Codec == DX_VED_CODEC_VP9_10BIT);
    BOOLEAN isAv1  = (sess->Codec == DX_VED_CODEC_AV1);

    NTSTATUS st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_BITSTREAM_RESOLUTION,
                                  IRIS_HFI_PAYLOAD_U32, port, &sess->PscBitRes, sizeof(sess->PscBitRes));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_CROP_OFFSETS,
                         IRIS_HFI_PAYLOAD_64B, port, sess->PscCrop, sizeof(sess->PscCrop));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_LUMA_CHROMA_BIT_DEPTH,
                         IRIS_HFI_PAYLOAD_U32, port, &sess->PscBitDepth, sizeof(sess->PscBitDepth));
    if (!NT_SUCCESS(st)) return st;
    if (sess->Codec == DX_VED_CODEC_H264) {
        st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_CODED_FRAMES,
                             IRIS_HFI_PAYLOAD_U32, port, &sess->PscCodedFrames, sizeof(sess->PscCodedFrames));
        if (!NT_SUCCESS(st)) return st;
    }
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
    if (isHevc || isAv1) {
        st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_TIER,
                             enumType, port, &sess->PscTier, sizeof(sess->PscTier));
        if (!NT_SUCCESS(st)) return st;
    }
    if (isAv1) {
        st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_AV1_FILM_GRAIN_PRESENT,
                             enumType, port, &sess->PscAv1FilmGrain, sizeof(sess->PscAv1FilmGrain));
        if (!NT_SUCCESS(st)) return st;
        st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_AV1_SUPER_BLOCK_ENABLED,
                             enumType, port, &sess->PscAv1SuperBlock, sizeof(sess->PscAv1SuperBlock));
        if (!NT_SUCCESS(st)) return st;
    }
    if (!isVp9) {
        st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_SIGNAL_COLOR_INFO,
                             packType, port, &sess->PscColorInfo, sizeof(sess->PscColorInfo));
    }
    return st;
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
    if (sess->IntBufCount == 0u || !IrisDmaValid(&sess->LineBuf)) {
        NTSTATUS szSt = IrisCalcDecIntBufSizes(sess);
        if (!NT_SUCCESS(szSt)) return szSt;
        szSt = IrisAllocSessionInternalBufs(s, sess);
        if (!NT_SUCCESS(szSt)) return szSt;
    }

    BOOLEAN is10BitIn = (sess->PixelFormat == DX_VED_FMT_P010) ||
                        (sess->Codec == DX_VED_CODEC_HEVC_10BIT) ||
                        (sess->Codec == DX_VED_CODEC_VP9_10BIT);
    ULONG w = QcdxIrisClampDim(sess->Width, 1280u, 64u, DX_VED_MAX_WIDTH);
    ULONG h = QcdxIrisClampDim(sess->Height, 720u, 64u, DX_VED_MAX_HEIGHT);
    ULONG alignMask = (sess->Codec == DX_VED_CODEC_HEVC_8BIT || sess->Codec == DX_VED_CODEC_HEVC_10BIT) ? 31u : 15u;
    ULONG alignedW = (w + alignMask) & ~alignMask;
    ULONG alignedH = (h + alignMask) & ~alignMask;

    sess->PscBitRes = ((alignedW & 0xFFFFu) << 16) | (alignedH & 0xFFFFu);
    sess->PscCrop[0] = 0u;
    sess->PscCrop[1] = (((alignedW - w) & 0xFFFFu) << 16) | ((alignedH - h) & 0xFFFFu);
    sess->PscBitDepth = is10BitIn ? 0x000A000Au : 0x00080008u;
    sess->PscCodedFrames = 1u;
    /* Per vpufix16 (0x235bd0 + 0x27911c): AV1 starts with PscMinOutCnt=11, others 8 */
    sess->PscMinOutCnt = (sess->Codec == DX_VED_CODEC_AV1) ? 11u : 8u;
    sess->PscPocType = 0u;
    /* Exact SM8750 vpufix16 (0x350240) HFI Gen2 default profile/level/tier enum values */
    if (sess->Codec == DX_VED_CODEC_H264) {
        sess->PscProfile = 4u;   /* H264 HIGH */
        sess->PscLevel = 0x12u;  /* 18 = H264 LEVEL 6.1 (vpufix16 Entry[0]) */
        sess->PscTier = 0u;
    } else if (sess->Codec == DX_VED_CODEC_HEVC_8BIT || sess->Codec == DX_VED_CODEC_HEVC_10BIT) {
        sess->PscProfile = is10BitIn ? 2u : 0u; /* 0=MAIN, 2=MAIN_10 */
        sess->PscLevel = 0x0Cu;  /* 12 = HEVC LEVEL 6.2 (vpufix16 Entry[1]) */
        sess->PscTier = 0u;      /* vpufix16 initializes tier=0 before PSC */
    } else if (sess->Codec == DX_VED_CODEC_VP9_8BIT || sess->Codec == DX_VED_CODEC_VP9_10BIT) {
        sess->PscProfile = is10BitIn ? 2u : 0u; /* 0=PROFILE_0, 2=PROFILE_2 */
        sess->PscLevel = 0x0Du;  /* 13 = VP9 LEVEL 6.2 (vpufix16 Entry[2]) */
        sess->PscTier = 0u;
    } else {
        sess->PscProfile = 0u;
        sess->PscLevel = 0x11u;  /* 17 = AV1 LEVEL 6.1 (vpufix16 Entry[3]) */
        sess->PscTier = 0u;
    }
    sess->PscColorInfo = 0x14000003u;
    sess->PscAv1FilmGrain = 0u;
    sess->PscAv1SuperBlock = 0u;

    NTSTATUS st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_CODEC, IRIS_HFI_PAYLOAD_U32_ENUM,
                                  IRIS_HFI_PORT_NONE, &hfiCodec, sizeof(hfiCodec));
    if (!NT_SUCCESS(st)) return st;

    ULONG defHdr = 0u;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_DEC_DEFAULT_HEADER, IRIS_HFI_PAYLOAD_U32,
                         IRIS_HFI_PORT_BITSTREAM, &defHdr, sizeof(defHdr));
    if (!NT_SUCCESS(st)) return st;

    st = IrisSendDecodePortProps(s, sess, IRIS_HFI_PORT_BITSTREAM);
    if (!NT_SUCCESS(st)) return st;

    /* Per vpufix16 InitProps (0x236C08..0x236C7C): also set PROFILE & LEVEL on PORT_RAW */
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_PROFILE, IRIS_HFI_PAYLOAD_U32_ENUM,
                         IRIS_HFI_PORT_RAW, &sess->PscProfile, sizeof(sess->PscProfile));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_LEVEL, IRIS_HFI_PAYLOAD_U32_ENUM,
                         IRIS_HFI_PORT_RAW, &sess->PscLevel, sizeof(sess->PscLevel));
    if (!NT_SUCCESS(st)) return st;

    /* Per vpufix16 (0x140236c80..0x140236d74): enable DECODE_ORDER_OUTPUT=1 so vpu35_4v.mbn
     * emits every decoded frame immediately without needing destructive per-frame HFI_CMD_DRAIN! */
    ULONG hostMaxCnt = 64u;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_BUFFER_HOST_MAX_COUNT, IRIS_HFI_PAYLOAD_U32,
                         IRIS_HFI_PORT_BITSTREAM, &hostMaxCnt, sizeof(hostMaxCnt));
    if (!NT_SUCCESS(st)) return st;

    ULONG decOrderOut = 1u;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_DECODE_ORDER_OUTPUT, IRIS_HFI_PAYLOAD_U32,
                         IRIS_HFI_PORT_BITSTREAM, &decOrderOut, sizeof(decOrderOut));
    if (!NT_SUCCESS(st)) return st;

    if (sess->Codec == DX_VED_CODEC_AV1) {
        ULONG zeroVal = 0u;
        st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_AV1_DRAP_CONFIG, IRIS_HFI_PAYLOAD_U32,
                             IRIS_HFI_PORT_BITSTREAM, &zeroVal, sizeof(zeroVal));
        if (!NT_SUCCESS(st)) return st;
        st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_AV1_OP_POINT, IRIS_HFI_PAYLOAD_U32,
                             IRIS_HFI_PORT_BITSTREAM, &zeroVal, sizeof(zeroVal));
        if (!NT_SUCCESS(st)) return st;
    }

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
            if (!IrisDmaValid(&sess->IntBufs[i])) continue;
            if (sess->IntBufTypes[i] == IRIS_HFI_BUF_PERSIST) persistBuf = &sess->IntBufs[i];
            else if (sess->IntBufTypes[i] == IRIS_HFI_BUF_SCRATCH) binBuf = &sess->IntBufs[i];
            else if (sess->IntBufTypes[i] == IRIS_HFI_BUF_SCRATCH_1) comvBuf = &sess->IntBufs[i];
            else if (sess->IntBufTypes[i] == IRIS_HFI_BUF_PERSIST_1) nonComvBuf = &sess->IntBufs[i];
        }
        if (!nonComvBuf && IrisDmaValid(&sess->NonComvBuf)) nonComvBuf = &sess->NonComvBuf;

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
        if (IrisDmaValid(&sess->LineBuf)) {
            st = IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_LINE, IRIS_HFI_PORT_BITSTREAM, &sess->LineBuf, 0u, 0u, 0ULL);
            if (!NT_SUCCESS(st)) return st;
        }
        if (IrisDmaValid(&sess->PartialBuf)) {
            st = IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_PARTIAL_DATA, IRIS_HFI_PORT_BITSTREAM, &sess->PartialBuf, 0u, 0u, 0ULL);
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
    sess->Width = w;
    sess->Height = h;
    IrisUpdatePerfLevelLocked(a, s);
    BOOLEAN is10Bit = (sess->PixelFormat == DX_VED_FMT_P010) ||
                      (sess->Codec == DX_VED_CODEC_HEVC_10BIT) ||
                      (sess->Codec == DX_VED_CODEC_VP9_10BIT) ||
                      ((sess->PscBitDepth & 0xFFFFu) > 8u) ||
                      ((sess->PscBitDepth >> 16) > 8u);
    /* Per vpufix16 Patch 15 & 21b (qcdx11arm64xum.dll @ 0x2FF71C copy-paste bug):
     * 1. Windows D3D11 10-bit P010 decode surfaces are ALWAYS Linear P010 (never TP10 UBWC).
     * 2. For 8-bit NV12, trust QcdxQueryVideoAllocLayout's ground-truth OutIsUbwc whenever
     *    the destination D3D11 allocation layout has been resolved. */
    BOOLEAN isUbwc = is10Bit
                     ? FALSE
                     : ((sess->OutAllocPitch != 0u) ? sess->OutIsUbwc : (sess->Ubwc != 0u));
    ULONG colorFmt = isUbwc
                     ? (is10Bit ? IRIS_HFI_COLOR_TP10_UBWC : IRIS_HFI_COLOR_NV12_UBWC)
                     : (is10Bit ? IRIS_HFI_COLOR_P010 : IRIS_HFI_COLOR_NV12);
    ULONG bppMul = (!isUbwc && is10Bit) ? 2u : 1u;
    ULONG strideY = isUbwc
                    ? (is10Bit ? ((((((w + 191u) / 192u) * 192u) * 4u) / 3u + 255u) & ~255u)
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
            ULONG w192 = ((w + 191u) / 192u) * 192u;
            metaStrideY = (((w192 + 47u) / 48u) + 63u) & ~63u;
            metaScanlineY = (((scanlineY + 3u) / 4u) + 15u) & ~15u;
            metaStrideUV = ((((w192 >> 1) + 23u) / 24u) + 63u) & ~63u;
            metaScanlineUV = (((scanlineUV + 3u) / 4u) + 15u) & ~15u;
        } else {
            metaStrideY = (((w + 31u) / 32u) + 63u) & ~63u;
            metaScanlineY = (((scanlineY + 7u) / 8u) + 15u) & ~15u;
            metaStrideUV = (((((w + 1u) >> 1) + 15u) / 16u) + 63u) & ~63u;
            metaScanlineUV = (((scanlineUV + 7u) / 8u) + 15u) & ~15u;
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
        sess->OutYPlaneBytes = (ULONG)(yMeta + yData);
        sess->OutUvPlaneBytes = (ULONG)(uvMeta + uvData);
        sess->OutFrameBytes = (ubwcSz <= IRIS_MAX_DMA_ALLOC_BYTES) ? (ULONG)ubwcSz : IRIS_MAX_DMA_ALLOC_BYTES;
    } else {
        /* Per SM8750 Linux iris_hfi_gen2_command.c:520 & iris_hfi_gen2_response.c:558:
         * HFI_PROP_LINEAR_STRIDE_SCANLINE carries stride in PIXELS (NOT bytes)!
         * For P010 (2 bytes/px), passing byte pitch (3840) caused vpu35_4v.mbn to
         * double-multiply to 7680 B/row (12.53 MiB into a 6.27 MiB StagingOut DMA buffer)! */
        ULONG hfiLinStride = is10Bit ? (strideY / 2u) : strideY;
        ULONG linStride[2] = {
            ((hfiLinStride & 0xFFFFu) << 16) | (scanlineY & 0xFFFFu),
            ((hfiLinStride & 0xFFFFu) << 16) | ((scanlineY / 2u) & 0xFFFFu)
        };
        st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_LINEAR_STRIDE_SCANLINE, IRIS_HFI_PAYLOAD_64B,
                             IRIS_HFI_PORT_RAW, linStride, sizeof(linStride));
        if (!NT_SUCCESS(st)) goto fail;
        ULONGLONG ySz = (ULONGLONG)strideY * (ULONGLONG)scanlineY;
        ULONGLONG uvSz = ySz / 2ULL;
        ULONGLONG linSz = ySz + uvSz;
        sess->OutYPlaneBytes = (ULONG)ySz;
        sess->OutUvPlaneBytes = (ULONG)uvSz;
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
        BOOLEAN isVp9 = (sess->Codec == DX_VED_CODEC_VP9_8BIT || sess->Codec == DX_VED_CODEC_VP9_10BIT);
        if (resGrew || (!isVp9 && wantComvCnt != sess->QueuedComvCount)) {
            uint32_t newTypes[4] = {0}, newSizes[4] = {0}, newCnt = 0u;
            if (QcdxIrisCalcDecIntBufSizesPure(w, h, sess->Codec, wantComvCnt,
                                               newTypes, newSizes, &newCnt)) {
                for (ULONG i = 0; i < sess->IntBufCount && i < 4u; i++) {
                    if (sess->IntBufTypes[i] == IRIS_HFI_BUF_SCRATCH_1) {
                        ULONG reqComvSz = 0u;
                        for (ULONG k = 0; k < newCnt; k++) {
                            if (newTypes[k] == IRIS_HFI_BUF_SCRATCH_1) reqComvSz = newSizes[k];
                        }
                        if (reqComvSz > sess->IntBufs[i].Bytes || wantComvCnt > sess->QueuedComvCount) {
                            st = IrisReleaseAndRetireBuf(s, sess, IRIS_HFI_BUF_SCRATCH_1,
                                                         IRIS_HFI_PORT_BITSTREAM, &sess->IntBufs[i]);
                            if (!NT_SUCCESS(st)) goto fail;
                            st = IrisDmaAlloc(s, reqComvSz, &sess->IntBufs[i]);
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
                            st = IrisDmaAlloc(s, reqBinSz, &sess->IntBufs[i]);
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
                ULONGLONG reqLine = feTop + vpssLb + 0x100000ULL;
                if (sess->Codec == DX_VED_CODEC_AV1) {
                    reqLine = (reqLine + 0x100000ULL) * 2ULL;
                }
                reqLine = (reqLine + 0xFFFULL) & ~0xFFFULL;
                if (reqLine < 0x200000ULL) reqLine = 0x200000ULL;
                ULONGLONG lineMax = (s && s->Vcm.Active) ? 0x4000000ULL : 0x1000000ULL;
                if (reqLine > lineMax) reqLine = lineMax;
                if (reqLine > sess->LineBuf.Bytes) {
                    st = IrisReleaseAndRetireBuf(s, sess, IRIS_HFI_BUF_LINE,
                                                 IRIS_HFI_PORT_BITSTREAM, &sess->LineBuf);
                    if (!NT_SUCCESS(st)) goto fail;
                    st = IrisDmaAlloc(s, (ULONG)reqLine, &sess->LineBuf);
                    if (!NT_SUCCESS(st)) goto fail;
                    st = IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_LINE,
                                            IRIS_HFI_PORT_BITSTREAM, &sess->LineBuf,
                                            0u, 0u, 0ULL);
                    if (!NT_SUCCESS(st)) goto fail;
                }
                if (sess->Codec == DX_VED_CODEC_AV1) {
                    ULONG reqPartial = QcdxIrisCalcAv1PartialBytesPure(w, h);
                    if (reqPartial > sess->PartialBuf.Bytes) {
                        st = IrisReleaseAndRetireBuf(s, sess, IRIS_HFI_BUF_PARTIAL_DATA,
                                                     IRIS_HFI_PORT_BITSTREAM, &sess->PartialBuf);
                        if (!NT_SUCCESS(st)) goto fail;
                        st = IrisDmaAlloc(s, reqPartial, &sess->PartialBuf);
                        if (!NT_SUCCESS(st)) goto fail;
                        st = IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_PARTIAL_DATA,
                                                IRIS_HFI_PORT_BITSTREAM, &sess->PartialBuf,
                                                0u, 0u, 0ULL);
                        if (!NT_SUCCESS(st)) goto fail;
                    }
                }
                {
                    ULONG reqNonComv = QcdxIrisCalcDecNonComvBytesPure(w, h, sess->Codec);
                    if (reqNonComv > sess->NonComvBuf.Bytes) {
                        st = IrisReleaseAndRetireBuf(s, sess, IRIS_HFI_BUF_PERSIST_1,
                                                     IRIS_HFI_PORT_BITSTREAM, &sess->NonComvBuf);
                        if (!NT_SUCCESS(st)) goto fail;
                        st = IrisDmaAlloc(s, reqNonComv, &sess->NonComvBuf);
                        if (!NT_SUCCESS(st)) goto fail;
                        st = IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_PERSIST_1,
                                                IRIS_HFI_PORT_BITSTREAM, &sess->NonComvBuf,
                                                0u, 0u, 0ULL);
                        if (!NT_SUCCESS(st)) goto fail;
                    }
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
        ULONG rawProps[4];
        ULONG rawPropCnt = 0u;
        rawProps[rawPropCnt++] = IRIS_HFI_PROP_PICTURE_TYPE;
        if (sess->Codec == DX_VED_CODEC_H264) {
            rawProps[rawPropCnt++] = IRIS_HFI_PROP_CABAC_SESSION;
        } else if (sess->Codec == DX_VED_CODEC_AV1) {
            rawProps[rawPropCnt++] = IRIS_HFI_PROP_WORST_COMPRESSION_RATIO;
            rawProps[rawPropCnt++] = IRIS_HFI_PROP_WORST_COMPLEXITY_FACTOR;
        }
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
        /* vpu35_4v.mbn DPB references are ALWAYS UBWC (NV12_UBWC 8-bit, TP10_UBWC 10-bit),
         * even when OPB outputs Linear P010 (~95 MiB at 8K vs ~63.6 MiB TP10_UBWC).
         * Exact UBWC sizing saves ~350 MiB RAM on 8K 10-bit while guaranteeing >= required bytes. */
        ULONGLONG dpbBytes = (ULONGLONG)QcdxIrisCalcUbwcPlaneBytesPure(w, h, is10Bit ? 1 : 0);
        dpbBytes = (dpbBytes + 0x1FFFFULL) & ~0xFFFFULL;
        if (isUbwc && sess->OutFrameBytes && (ULONGLONG)sess->OutFrameBytes + 0x10000ULL > dpbBytes) {
            dpbBytes = ((ULONGLONG)sess->OutFrameBytes + 0x1FFFFULL) & ~0xFFFFULL;
        }
        if (dpbBytes < 0x40000ULL) dpbBytes = 0x40000ULL;
        if (dpbBytes > IRIS_MAX_DMA_ALLOC_BYTES) dpbBytes = IRIS_MAX_DMA_ALLOC_BYTES;
        for (ULONG i = 0; i < dpbCnt; i++) {
            if (!IrisDmaValid(&sess->DpbBufs[i]) || sess->DpbBufs[i].Bytes < (ULONG)dpbBytes) {
                IrisDmaFree(s, &sess->DpbBufs[i]);
                st = IrisDmaAlloc(s, (ULONG)dpbBytes, &sess->DpbBufs[i]);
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

/* Map Windows Media Foundation MFVideoPrimaries / MFVideoTransferFunction /
 * MFVideoTransferMatrix enums (passed by Qualcomm HEVC/H264 MFT + qcvidencarm64xum.DLL
 * in DX_VED_PROP_ENC_FULL_CONFIG +0x178/+0x1B4) to ITU-T H.273 / ISO/IEC 23091-4 codes
 * for Iris VPU35 HFI_PROP_SIGNAL_COLOR_INFO (0x03000155). */
static ULONG IrisMapMfPrimariesToIso(ULONG mfP) {
    switch (mfP) {
    case 2u:  return 1u;  /* MFVideoPrimaries_BT709 -> BT.709 */
    case 3u:  return 4u;  /* MFVideoPrimaries_BT470_2_SysM -> BT.470M */
    case 4u:  return 5u;  /* MFVideoPrimaries_BT470_2_SysBG -> BT.470BG */
    case 5u:  return 6u;  /* MFVideoPrimaries_SMPTE170M -> SMPTE 170M */
    case 6u:  return 7u;  /* MFVideoPrimaries_SMPTE240M -> SMPTE 240M */
    case 7u:  return 22u; /* MFVideoPrimaries_EBU3213 -> EBU Tech 3213 */
    case 8u:  return 6u;  /* MFVideoPrimaries_SMPTE_C -> SMPTE 170M */
    case 9u:  return 9u;  /* MFVideoPrimaries_BT2020 -> BT.2020 */
    case 10u: return 10u; /* MFVideoPrimaries_XYZ -> CIE XYZ */
    case 11u: return 11u; /* MFVideoPrimaries_DCI_P3 -> SMPTE RP 431-2 */
    case 13u: return 12u; /* MFVideoPrimaries_Display_P3 -> SMPTE EG 432-1 */
    default:  return 2u;  /* Unspecified */
    }
}

static ULONG IrisMapMfTransferToIso(ULONG mfT) {
    switch (mfT) {
    case 1u:  return 8u;  /* MFVideoTransFunc_10 -> Linear */
    case 4u:  return 4u;  /* MFVideoTransFunc_22 -> Gamma 2.2 */
    case 5u:  return 1u;  /* MFVideoTransFunc_709 -> BT.709 */
    case 6u:  return 7u;  /* MFVideoTransFunc_240M -> SMPTE 240M */
    case 7u:  return 13u; /* MFVideoTransFunc_sRGB -> IEC 61966-2-1 */
    case 8u:  return 5u;  /* MFVideoTransFunc_28 -> Gamma 2.8 */
    case 9u:  return 9u;  /* MFVideoTransFunc_Log_100 -> Log 100:1 */
    case 10u: return 10u; /* MFVideoTransFunc_Log_316 -> Log 316:1 */
    case 11u: return 1u;  /* MFVideoTransFunc_709_sym -> BT.709 */
    case 12u: return 14u; /* MFVideoTransFunc_2020_const -> BT.2020 10-bit */
    case 13u: return 14u; /* MFVideoTransFunc_2020 -> BT.2020 10-bit */
    case 15u: return 16u; /* MFVideoTransFunc_2084 -> SMPTE ST 2084 (PQ) */
    case 16u: return 18u; /* MFVideoTransFunc_HLG -> ARIB STD-B67 (HLG) */
    case 18u: return 12u; /* MFVideoTransFunc_BT1361_ECG -> BT.1361 */
    case 19u: return 17u; /* MFVideoTransFunc_SMPTE428 -> SMPTE ST 428 */
    default:  return 2u;  /* Unspecified */
    }
}

static ULONG IrisMapMfMatrixToIso(ULONG mfM) {
    switch (mfM) {
    case 1u:  return 1u;  /* MFVideoTransferMatrix_BT709 -> BT.709 */
    case 2u:  return 6u;  /* MFVideoTransferMatrix_BT601 -> SMPTE 170M / BT.601 */
    case 3u:  return 7u;  /* MFVideoTransferMatrix_SMPTE240M -> SMPTE 240M */
    case 4u:  return 9u;  /* MFVideoTransferMatrix_BT2020_10 -> BT.2020nc */
    case 5u:  return 9u;  /* MFVideoTransferMatrix_BT2020_12 -> BT.2020nc */
    case 6u:  return 0u;  /* MFVideoTransferMatrix_Identity -> GBR/Identity */
    case 7u:  return 4u;  /* MFVideoTransferMatrix_FCC47 -> FCC */
    case 8u:  return 8u;  /* MFVideoTransferMatrix_YCgCo -> YCgCo */
    case 9u:  return 11u; /* MFVideoTransferMatrix_SMPTE2085 -> Y'D'zD'x */
    case 10u: return 12u; /* MFVideoTransferMatrix_Chroma -> Chroma-derived nc */
    case 11u: return 13u; /* MFVideoTransferMatrix_Chroma_const -> Chroma-derived c */
    case 12u: return 14u; /* MFVideoTransferMatrix_ICtCp -> ICtCp */
    default:  return 2u;  /* Unspecified */
    }
}

static NTSTATUS IrisStartEncodeSession(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s, IRIS_SESSION *sess) {
    if (!s || !sess || !sess->Active || s->State != 2u) {
        return STATUS_DEVICE_NOT_READY;
    }
    if (sess->SessionErrored) {
        return STATUS_UNSUCCESSFUL;
    }
    if (sess->Started) {
        return STATUS_SUCCESS;
    }
    ULONG hfiCodec = IrisMapVedCodecToHfi(sess->Codec, TRUE);
    if (!hfiCodec) {
        return STATUS_NOT_SUPPORTED;
    }

    if (sess->IntBufCount == 0u || !IrisDmaValid(&sess->LineBuf) || !IrisDmaValid(&sess->DpbBufs[0])) {
        NTSTATUS szSt = IrisCalcEncIntBufSizes(sess);
        if (!NT_SUCCESS(szSt)) return szSt;
        szSt = IrisAllocSessionInternalBufs(s, sess);
        if (!NT_SUCCESS(szSt)) return szSt;
    }

    BOOLEAN isHevc = (sess->Codec == DX_VED_CODEC_HEVC_8BIT || sess->Codec == DX_VED_CODEC_HEVC_10BIT);
    BOOLEAN is10Bit = (sess->PixelFormat == DX_VED_FMT_P010) || (sess->Codec == DX_VED_CODEC_HEVC_10BIT);
    ULONG w = QcdxIrisClampDim(sess->Width, 1280u, 96u, DX_VED_MAX_WIDTH);
    ULONG h = QcdxIrisClampDim(sess->Height, 720u, 96u, DX_VED_MAX_HEIGHT);
    ULONG codecAlign = isHevc ? 32u : 16u;
    ULONG alignedW = (w + codecAlign - 1u) & ~(codecAlign - 1u);
    ULONG alignedH = (h + codecAlign - 1u) & ~(codecAlign - 1u);

    ULONG colorFmt = is10Bit ? IRIS_HFI_COLOR_P010 : IRIS_HFI_COLOR_NV12;
    ULONG strideY = is10Bit ? (((w * 2u) + 255u) & ~255u) : ((w + 127u) & ~127u);
    ULONG scanlineY = (h + 31u) & ~31u;
    ULONG scanlineUV = scanlineY / 2u;
    sess->EncInStrideY = strideY;
    sess->EncInScanlineY = scanlineY;
    sess->EncInYBytes = strideY * scanlineY;
    sess->EncInUvBytes = strideY * scanlineUV;
    sess->EncInFrameBytes = sess->EncInYBytes + sess->EncInUvBytes;

    ULONG rawRes = ((w & 0xFFFFu) << 16) | (h & 0xFFFFu);
    ULONG bsRes = ((alignedW & 0xFFFFu) << 16) | (alignedH & 0xFFFFu);
    ULONG rawCrop[2] = { 0u, 0u };
    ULONG bsCrop[2] = { 0u, (((alignedW - w) & 0xFFFFu) << 16) | ((alignedH - h) & 0xFFFFu) };
    /* Per SM8750 Linux iris_hfi_gen2_command.c:520: HFI_PROP_LINEAR_STRIDE_SCANLINE
     * carries stride in PIXELS (not bytes); passing byte pitch for P010 causes VPU35
     * to read 2x past StagingIn and trip watchdog 0x05000002. */
    ULONG hfiLinStride = is10Bit ? (strideY / 2u) : strideY;
    ULONG linStride[2] = { ((hfiLinStride & 0xFFFFu) << 16) | (scanlineY & 0xFFFFu),
                           ((hfiLinStride & 0xFFFFu) << 16) | (scanlineUV & 0xFFFFu) };
    /* Emit VUI colorimetry: honor UMD/MFT color info (incl. HDR10 BT.2020 + ST.2084 PQ),
     * auto-promote to BT.2020/ST.2084 PQ when HDR10 static metadata (MDCV/CLL) is attached
     * on HEVC 10-bit (covers callers omitting MF_MT_PIXEL_ASPECT_RATIO where QCOM MFT
     * skips UpdateColourDescInEncParams), else default BT.709 (HD+) / BT.601 (SD). */
    ULONG colorInfo;
    if (sess->EncColorInfoValid) {
        colorInfo = QcdxIrisPackColorInfoPure(sess->EncColorPrimaries,
                                              sess->EncColorTransfer,
                                              sess->EncColorMatrix,
                                              sess->EncColorFullRange ? 1 : 0);
    } else if (isHevc && is10Bit && (sess->EncHdrMdcvValid || sess->EncHdrCllValid)) {
        colorInfo = QcdxIrisPackColorInfoPure(9u, 16u, 9u, 0);
    } else {
        colorInfo = (w >= 1280u || h >= 720u)
                    ? QcdxIrisPackColorInfoPure(1u, 1u, 1u, 0)
                    : QcdxIrisPackColorInfoPure(6u, 6u, 6u, 0);
    }

    ULONG fpsNum = sess->FpsNum ? sess->FpsNum : 30u;
    ULONG fpsDen = sess->FpsDen ? sess->FpsDen : 1u;
    ULONGLONG fpsQ16_64 = (fpsNum > 10000u && fpsDen <= 1u)
                          ? (ULONGLONG)fpsNum
                          : (((ULONGLONG)fpsNum << 16) / (ULONGLONG)fpsDen);
    if (fpsQ16_64 < (1ULL << 16) || fpsQ16_64 > (240ULL << 16)) {
        fpsQ16_64 = (30ULL << 16);
    }
    ULONG fpsQ16 = (ULONG)fpsQ16_64;

    ULONG hfiProfile = QcdxIrisMapVedEncProfilePure(sess->Codec, sess->EncProfile, is10Bit ? 1 : 0);
    ULONG hfiLevel = QcdxIrisMapVedEncLevelPure(sess->Codec, sess->EncLevel, w, h);
    ULONG hfiRc = QcdxIrisMapVedEncRcModePure(sess->EncRcMode);
    /* Match Linux mainline iris_ctrls.c:534-542: STAGE_1 for CBR, STAGE_2 for VBR/CQP.
     * Honor requested B-frames (0..2) in STAGE_2 (VBR/CQP) for HEVC or non-Baseline H.264 <= 4K. */
    ULONG stage = (hfiRc == 1u) ? 1u : 2u;
    ULONG bframes = QcdxIrisClampEncBFramesPure(sess->EncBFrames, stage, isHevc ? 1 : 0, hfiProfile, w, h);
    sess->ActiveBFrames = bframes;
    sess->AppliedHfiRc = hfiRc;
    ULONG bitrate = sess->EncBitrate ? sess->EncBitrate : 8000000u;
    if (bitrate < 64000u) bitrate = 64000u;
    if (bitrate > 200000000u) bitrate = 200000000u;
    ULONG peakBitrate = (sess->EncPeakBitrate >= bitrate) ? sess->EncPeakBitrate : bitrate;
    if (peakBitrate > 240000000u) peakBitrate = 240000000u;
    ULONG gop = sess->EncIntraPeriod ? sess->EncIntraPeriod : 30u;
    if (gop > 65535u) gop = 65535u;
    ULONG seqHdrMode = 4u; /* HFI_SEQ_HEADER_PREFIX_WITH_SYNC_FRAME */
    ULONG timeDeltaRc = 0u;
    ULONG hostMaxCnt = 64u;

    if (a) {
        QcdxTraceRecord(a, 0xF8u, 9u,
                        ((sess->Codec & 0xFFu) << 24) | ((hfiRc & 0xFFu) << 16) |
                        ((sess->EncRcMode & 0xFFu) << 8) | ((bframes & 0xFu) << 4) | (stage & 0xFu),
                        ((hfiProfile & 0xFFu) << 24) | ((hfiLevel & 0xFFu) << 16) |
                        ((fpsQ16 >> 16) & 0xFFFFu),
                        (NTSTATUS)bitrate);
        QcdxTraceRecord(a, 0xF8u, 12u,
                        ((sess->EncQp & 0xFFFFu) << 16) | ((sess->EncMinQp & 0xFFu) << 8) | (sess->EncMaxQp & 0xFFu),
                        ((sess->EncBFrames & 0xFFu) << 24) | ((bframes & 0xFFu) << 16) | (gop & 0xFFFFu),
                        (NTSTATUS)peakBitrate);
    }

    /* 1. Codec (PORT_NONE) */
    NTSTATUS st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_CODEC, IRIS_HFI_PAYLOAD_U32_ENUM,
                                  IRIS_HFI_PORT_NONE, &hfiCodec, sizeof(hfiCodec));
    if (!NT_SUCCESS(st)) return st;

    /* 2. Input port (PORT_RAW) config params (matches sm8550_venc_input_config_params) */
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_COLOR_FORMAT, IRIS_HFI_PAYLOAD_U32_ENUM,
                         IRIS_HFI_PORT_RAW, &colorFmt, sizeof(colorFmt));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_RAW_RESOLUTION, IRIS_HFI_PAYLOAD_U32_PACK,
                         IRIS_HFI_PORT_RAW, &rawRes, sizeof(rawRes));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_CROP_OFFSETS, IRIS_HFI_PAYLOAD_64B,
                         IRIS_HFI_PORT_RAW, rawCrop, sizeof(rawCrop));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_LINEAR_STRIDE_SCANLINE, IRIS_HFI_PAYLOAD_64B,
                         IRIS_HFI_PORT_RAW, linStride, sizeof(linStride));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_SIGNAL_COLOR_INFO, IRIS_HFI_PAYLOAD_U32_PACK,
                         IRIS_HFI_PORT_RAW, &colorInfo, sizeof(colorInfo));
    if (!NT_SUCCESS(st)) return st;

    /* 3. Output port (PORT_BITSTREAM) config params (matches sm8550_venc_output_config_params) */
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_BITSTREAM_RESOLUTION, IRIS_HFI_PAYLOAD_U32_PACK,
                         IRIS_HFI_PORT_BITSTREAM, &bsRes, sizeof(bsRes));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_CROP_OFFSETS, IRIS_HFI_PAYLOAD_64B,
                         IRIS_HFI_PORT_BITSTREAM, bsCrop, sizeof(bsCrop));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_FRAME_RATE, IRIS_HFI_PAYLOAD_Q16,
                         IRIS_HFI_PORT_BITSTREAM, &fpsQ16, sizeof(fpsQ16));
    if (!NT_SUCCESS(st)) return st;

    /* 4. Encoder controls (exact port routing from Linux mainline iris_hfi_gen2.c inst_fw_cap_sm8550_enc[]) */
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_PROFILE, IRIS_HFI_PAYLOAD_U32_ENUM,
                         IRIS_HFI_PORT_BITSTREAM, &hfiProfile, sizeof(hfiProfile));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_LEVEL, IRIS_HFI_PAYLOAD_U32_ENUM,
                         IRIS_HFI_PORT_BITSTREAM, &hfiLevel, sizeof(hfiLevel));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_STAGE, IRIS_HFI_PAYLOAD_U32,
                         IRIS_HFI_PORT_NONE, &stage, sizeof(stage));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_SEQ_HEADER_MODE, IRIS_HFI_PAYLOAD_U32_ENUM,
                         IRIS_HFI_PORT_BITSTREAM, &seqHdrMode, sizeof(seqHdrMode));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_RATE_CONTROL, IRIS_HFI_PAYLOAD_U32_ENUM,
                         IRIS_HFI_PORT_BITSTREAM, &hfiRc, sizeof(hfiRc));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_TIME_DELTA_BASED_RC, IRIS_HFI_PAYLOAD_U32,
                         IRIS_HFI_PORT_BITSTREAM, &timeDeltaRc, sizeof(timeDeltaRc));
    if (!NT_SUCCESS(st)) return st;
    if (hfiRc == 3u) {
        /* HFI_RC_OFF (CQP): honor caller-supplied QP (1..51 or packed I/P/B; default 20) */
        ULONG qpPack = QcdxIrisPackCqpPure(sess->EncQp);
        st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_QP_PACKED, IRIS_HFI_PAYLOAD_U32_PACK,
                             IRIS_HFI_PORT_RAW, &qpPack, sizeof(qpPack));
        if (!NT_SUCCESS(st)) return st;
        sess->AppliedEncQp = qpPack;
    } else {
        st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_TOTAL_BITRATE, IRIS_HFI_PAYLOAD_U32,
                             IRIS_HFI_PORT_RAW, &bitrate, sizeof(bitrate));
        if (!NT_SUCCESS(st)) return st;
        sess->AppliedEncBitrate = bitrate;
        if (hfiRc == 1u || sess->EncPeakBitrate >= bitrate) {
            st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_TOTAL_PEAK_BITRATE, IRIS_HFI_PAYLOAD_U32,
                                 IRIS_HFI_PORT_RAW, &peakBitrate, sizeof(peakBitrate));
            if (!NT_SUCCESS(st) && hfiRc == 1u) return st;
            sess->AppliedEncPeakBitrate = peakBitrate;
        }
        /* Apply optional Min/Max QP bounds (non-fatal if firmware rejects out-of-range combo) */
        ULONG minQp = (sess->EncMinQp >= 1u && sess->EncMinQp <= 51u) ? sess->EncMinQp : 0u;
        ULONG maxQp = (sess->EncMaxQp >= 1u && sess->EncMaxQp <= 51u) ? sess->EncMaxQp : 0u;
        if (minQp > 0u && (maxQp == 0u || minQp <= maxQp)) {
            ULONG minPack = QcdxIrisPackMinMaxQpPure(minQp);
            (VOID)IrisSendPropPkt(s, sess, IRIS_HFI_PROP_MIN_QP_PACKED, IRIS_HFI_PAYLOAD_U32_PACK,
                                  IRIS_HFI_PORT_RAW, &minPack, sizeof(minPack));
            sess->AppliedEncMinQp = minQp;
        }
        if (maxQp > 0u && maxQp >= minQp) {
            ULONG maxPack = QcdxIrisPackMinMaxQpPure(maxQp);
            (VOID)IrisSendPropPkt(s, sess, IRIS_HFI_PROP_MAX_QP_PACKED, IRIS_HFI_PAYLOAD_U32_PACK,
                                  IRIS_HFI_PORT_RAW, &maxPack, sizeof(maxPack));
            sess->AppliedEncMaxQp = maxQp;
        }
    }
    sess->AppliedEncFpsQ16 = fpsQ16;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_MAX_GOP_FRAMES, IRIS_HFI_PAYLOAD_U32,
                         IRIS_HFI_PORT_RAW, &gop, sizeof(gop));
    if (!NT_SUCCESS(st)) return st;
    sess->AppliedEncIntraPeriod = gop;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_MAX_B_FRAMES, IRIS_HFI_PAYLOAD_U32,
                         IRIS_HFI_PORT_BITSTREAM, &bframes, sizeof(bframes));
    if (!NT_SUCCESS(st)) return st;
    if (!isHevc) {
        ULONG cabac = (hfiProfile == 0u || hfiProfile == 1u) ? 0u : 1u;
        st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_CABAC_SESSION, IRIS_HFI_PAYLOAD_U32,
                             IRIS_HFI_PORT_BITSTREAM, &cabac, sizeof(cabac));
        if (!NT_SUCCESS(st)) return st;
    }
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_BUFFER_HOST_MAX_COUNT, IRIS_HFI_PAYLOAD_U32,
                         IRIS_HFI_PORT_BITSTREAM, &hostMaxCnt, sizeof(hostMaxCnt));
    if (!NT_SUCCESS(st)) return st;
    st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_BUFFER_HOST_MAX_COUNT, IRIS_HFI_PAYLOAD_U32,
                         IRIS_HFI_PORT_RAW, &hostMaxCnt, sizeof(hostMaxCnt));
    if (!NT_SUCCESS(st)) return st;

    /* 5. Queue encoder internal buffers: ARP (NONE) + BIN/COMV(+COUNT)/NON_COMV/LINE/DPB (BITSTREAM) */
    if (!sess->IntBufsSubmitted) {
        for (ULONG i = 0u; i < sess->IntBufCount && i < 4u; i++) {
            if (!IrisDmaValid(&sess->IntBufs[i])) continue;
            ULONG bt = sess->IntBufTypes[i];
            ULONG bp = IrisPortForIntBufType(bt, TRUE);
            if (bt == IRIS_HFI_BUF_SCRATCH_1) {
                ULONG comvCnt = 4u;
                st = IrisSendPropPkt(s, sess, IRIS_HFI_PROP_COMV_BUFFER_COUNT, IRIS_HFI_PAYLOAD_U32,
                                     IRIS_HFI_PORT_BITSTREAM, &comvCnt, sizeof(comvCnt));
                if (!NT_SUCCESS(st)) return st;
            }
            st = IrisQueueSingleBuf(s, sess, bt, bp, &sess->IntBufs[i], 0u, 0u, 0ULL);
            if (!NT_SUCCESS(st)) return st;
        }
        if (IrisDmaValid(&sess->LineBuf)) {
            st = IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_LINE, IRIS_HFI_PORT_BITSTREAM,
                                    &sess->LineBuf, 0u, 0u, 0ULL);
            if (!NT_SUCCESS(st)) return st;
        }
        if (IrisDmaValid(&sess->DpbBufs[0])) {
            st = IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_DPB, IRIS_HFI_PORT_BITSTREAM,
                                    &sess->DpbBufs[0], 0u, 0u, 0ULL);
            if (!NT_SUCCESS(st)) return st;
        }
        sess->IntBufsSubmitted = TRUE;
    }

    /* 6. Per Linux mainline iris_hfi_gen2_command.c:908,1062, ENCODER sessions skip
     * HFI_CMD_SUBSCRIBE_MODE completely and start PORT_BITSTREAM + PORT_RAW directly. */
    st = IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_START, IRIS_HFI_PORT_BITSTREAM, 0u, FALSE, 300u);
    if (!NT_SUCCESS(st)) return st;
    sess->OutputStarted = TRUE;

    st = IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_START, IRIS_HFI_PORT_RAW, 0u, FALSE, 300u);
    if (!NT_SUCCESS(st)) return st;
    sess->InputStarted = TRUE;
    sess->Started = TRUE;
    sess->NeedsReconfig = FALSE;
    IrisUpdatePerfLevelLocked(a, s);
    return STATUS_SUCCESS;
}

static NTSTATUS IrisConfigureSessionProps(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s, IRIS_SESSION *sess, BOOLEAN startIfNeeded) {
    if (!s || !sess || !sess->Active || s->State != 2u) {
        return STATUS_DEVICE_NOT_READY;
    }
    if (!sess->IsEncode) {
        return startIfNeeded ? IrisStartDecodeInputPort(s, sess) : STATUS_SUCCESS;
    }
    if (startIfNeeded && !sess->Started) {
        return IrisStartEncodeSession(a, s, sess);
    }
    if (sess->Started) {
        if (sess->AppliedHfiRc == 3u) {
            ULONG qpPack = QcdxIrisPackCqpPure(sess->EncQp);
            if (qpPack != sess->AppliedEncQp) {
                (VOID)IrisSendPropPkt(s, sess, IRIS_HFI_PROP_QP_PACKED, IRIS_HFI_PAYLOAD_U32_PACK,
                                      IRIS_HFI_PORT_RAW, &qpPack, sizeof(qpPack));
                sess->AppliedEncQp = qpPack;
            }
        } else {
            if (sess->EncBitrate >= 64000u && sess->EncBitrate != sess->AppliedEncBitrate) {
                ULONG br = (sess->EncBitrate > 200000000u) ? 200000000u : sess->EncBitrate;
                (VOID)IrisSendPropPkt(s, sess, IRIS_HFI_PROP_TOTAL_BITRATE, IRIS_HFI_PAYLOAD_U32,
                                      IRIS_HFI_PORT_RAW, &br, sizeof(br));
                sess->AppliedEncBitrate = br;
            }
            ULONG wantPeak = (sess->EncPeakBitrate >= sess->AppliedEncBitrate)
                             ? sess->EncPeakBitrate : sess->AppliedEncBitrate;
            if (wantPeak > 240000000u) wantPeak = 240000000u;
            if (wantPeak >= 64000u && wantPeak != sess->AppliedEncPeakBitrate &&
                (sess->AppliedHfiRc == 1u || sess->EncPeakBitrate >= sess->AppliedEncBitrate)) {
                (VOID)IrisSendPropPkt(s, sess, IRIS_HFI_PROP_TOTAL_PEAK_BITRATE, IRIS_HFI_PAYLOAD_U32,
                                      IRIS_HFI_PORT_RAW, &wantPeak, sizeof(wantPeak));
                sess->AppliedEncPeakBitrate = wantPeak;
            }
            ULONG minQp = (sess->EncMinQp >= 1u && sess->EncMinQp <= 51u) ? sess->EncMinQp : 0u;
            ULONG maxQp = (sess->EncMaxQp >= 1u && sess->EncMaxQp <= 51u) ? sess->EncMaxQp : 0u;
            if (minQp > 0u && minQp != sess->AppliedEncMinQp && (maxQp == 0u || minQp <= maxQp)) {
                ULONG minPack = QcdxIrisPackMinMaxQpPure(minQp);
                (VOID)IrisSendPropPkt(s, sess, IRIS_HFI_PROP_MIN_QP_PACKED, IRIS_HFI_PAYLOAD_U32_PACK,
                                      IRIS_HFI_PORT_RAW, &minPack, sizeof(minPack));
                sess->AppliedEncMinQp = minQp;
            }
            if (maxQp > 0u && maxQp != sess->AppliedEncMaxQp && maxQp >= minQp) {
                ULONG maxPack = QcdxIrisPackMinMaxQpPure(maxQp);
                (VOID)IrisSendPropPkt(s, sess, IRIS_HFI_PROP_MAX_QP_PACKED, IRIS_HFI_PAYLOAD_U32_PACK,
                                      IRIS_HFI_PORT_RAW, &maxPack, sizeof(maxPack));
                sess->AppliedEncMaxQp = maxQp;
            }
        }
        if (sess->EncIntraPeriod) {
            ULONG wantGop = (sess->EncIntraPeriod > 65535u) ? 65535u : sess->EncIntraPeriod;
            if (wantGop != sess->AppliedEncIntraPeriod) {
                (VOID)IrisSendPropPkt(s, sess, IRIS_HFI_PROP_MAX_GOP_FRAMES, IRIS_HFI_PAYLOAD_U32,
                                      IRIS_HFI_PORT_RAW, &wantGop, sizeof(wantGop));
                sess->AppliedEncIntraPeriod = wantGop;
            }
        }
        if (sess->FpsNum) {
            ULONG fpsDen = sess->FpsDen ? sess->FpsDen : 1u;
            ULONGLONG fpsQ16_64 = (sess->FpsNum > 10000u && fpsDen <= 1u)
                                  ? (ULONGLONG)sess->FpsNum
                                  : (((ULONGLONG)sess->FpsNum << 16) / (ULONGLONG)fpsDen);
            if (fpsQ16_64 >= (1ULL << 16) && fpsQ16_64 <= (240ULL << 16)) {
                ULONG fpsQ16 = (ULONG)fpsQ16_64;
                if (fpsQ16 != sess->AppliedEncFpsQ16) {
                    (VOID)IrisSendPropPkt(s, sess, IRIS_HFI_PROP_FRAME_RATE, IRIS_HFI_PAYLOAD_Q16,
                                          IRIS_HFI_PORT_BITSTREAM, &fpsQ16, sizeof(fpsQ16));
                    sess->AppliedEncFpsQ16 = fpsQ16;
                }
            }
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS IrisConfigureAndStartSession(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s, IRIS_SESSION *sess) {
    return IrisConfigureSessionProps(a, s, sess, TRUE);
}

static VOID IrisDestroySessionLocked(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s, IRIS_SESSION *sess) {
    if (!sess || !sess->Active) return;

    BOOLEAN safeToFreeDma = TRUE;
    if (s && s->State == 2u) {
        if (sess->InputStarted || sess->Started) {
            (VOID)IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_STOP, IRIS_HFI_PORT_BITSTREAM, 0u, FALSE, 150u);
        }
        if (!sess->IsEncode && sess->OutputStarted) {
            (VOID)IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_STOP, IRIS_HFI_PORT_RAW, 0u, FALSE, 150u);
        }
        sess->InputStarted = FALSE;
        sess->OutputStarted = FALSE;
        sess->Started = FALSE;
        NTSTATUS closeSt = IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_CLOSE, IRIS_HFI_PORT_NONE, 0u, FALSE, 250u);
        if (!NT_SUCCESS(closeSt)) {
            /* FW did not acknowledge session close: avoid returning DMA pages to OS
             * while VPU hardware could still access them (prevents DMA UAF BSOD). */
            safeToFreeDma = FALSE;
        }
        /* Drain any trailing FW buffer-release packets before freeing DMA pages */
        IrisSleepMs(5);
        {
            BOOLEAN dummyOk = FALSE;
            (VOID)IrisDrainMessages(s, sess->HfiSessionId, 0u, 0u, 0u, &dummyOk, NULL);
        }
    }

    if (safeToFreeDma) {
        for (ULONG i = 0; i < 4u; i++) {
            IrisDmaFree(s, &sess->IntBufs[i]);
        }
        IrisDmaFree(s, &sess->LineBuf);
        IrisDmaFree(s, &sess->NonComvBuf);
        IrisDmaFree(s, &sess->PartialBuf);
        for (ULONG i = 0; i < RTL_NUMBER_OF(sess->DpbBufs); i++) {
            IrisDmaFree(s, &sess->DpbBufs[i]);
        }
        for (ULONG i = 0; i < RTL_NUMBER_OF(sess->RetiredBufs); i++) {
            IrisDmaFree(s, &sess->RetiredBufs[i]);
        }
        for (ULONG i = 0; i < IRIS_SLOT_CAP; i++) {
            IrisDmaFree(s, &sess->StagingIn[i]);
            IrisDmaFree(s, &sess->StagingOut[i]);
            if (i < IRIS_PIPE_DEPTH && sess->DirectOutIova[i] && sess->DirectOutCap[i]) {
                if (s && s->Vcm.Active) {
                    IrisVcmUnmapPagesLocked(s, sess->DirectOutIova[i], sess->DirectOutCap[i]);
                    (VOID)QcdxIrisVcmFreePure(&s->Vcm.Alloc, sess->DirectOutIova[i], sess->DirectOutCap[i]);
                }
                sess->DirectOutIova[i] = 0u;
                sess->DirectOutCap[i] = 0u;
            }
            if (i < IRIS_ENC_PIPE_DEPTH && sess->DirectInIova[i] && sess->DirectInCap[i]) {
                if (s && s->Vcm.Active) {
                    IrisVcmUnmapPagesLocked(s, sess->DirectInIova[i], sess->DirectInCap[i]);
                    (VOID)QcdxIrisVcmFreePure(&s->Vcm.Alloc, sess->DirectInIova[i], sess->DirectInCap[i]);
                }
                sess->DirectInIova[i] = 0u;
                sess->DirectInCap[i] = 0u;
            }
        }
        IrisDmaFree(s, &sess->Av1DefStagingIn);
    }
    if (sess->DirectPfnScratch) {
        ExFreePoolWithTag(sess->DirectPfnScratch, QCDX_TAG);
        sess->DirectPfnScratch = NULL;
        sess->DirectPfnScratchCap = 0u;
    }
    if (sess->Av1DefTiles) {
        ExFreePoolWithTag(sess->Av1DefTiles, QCDX_TAG);
        sess->Av1DefTiles = NULL;
    }
    if (sess->Av1DefRawBs) {
        ExFreePoolWithTag(sess->Av1DefRawBs, QCDX_TAG);
        sess->Av1DefRawBs = NULL;
    }
    sess->RetiredCount = 0u;
    PKEVENT evtReady = sess->EvtReady;

    RtlZeroMemory(sess, sizeof(*sess));
    if (evtReady) {
        KeSetEvent(evtReady, IO_NO_INCREMENT, FALSE);
    }

    if (s && s->ActiveSessionCount > 0u) {
        s->ActiveSessionCount--;
        if (s->ActiveSessionCount == 0u) {
            IrisDropPerfBoostLocked(s);
            s->LastIdleTime100ns = KeQueryInterruptTime();
            if (a) {
                KeSetEvent(&a->VideoWake, IO_NO_INCREMENT, FALSE);
            }
        } else {
            IrisUpdatePerfLevelLocked(a, s);
        }
    }
}

static VOID IrisShutdownLocked(QCDX_IRIS_STATE *s) {
    for (ULONG i = 0; i < IRIS_MAX_SESSIONS; i++) {
        if (s->Sessions[i].Active) {
            IrisDestroySessionLocked(NULL, s, &s->Sessions[i]);
        }
    }
    IrisDropPerfBoostLocked(s);
    if (s->PasBooted) {
        (VOID)IrisSmcCall(IRIS_SCM_PAS_SHUTDOWN, 0x1ULL, IRIS_PAS_ID, 0ULL, 0ULL, 0ULL, s);
        s->PasBooted = FALSE;
    }
    /* Power-cycle mvs0 and mvs0c GDSCs & branch clocks and park Taycan Elu PLL0 in standby
     * so idle VPU draws minimal static leakage and subsequent IrisBootLocked starts clean. */
    if (s->VideoCc) {
        PUCHAR cc = s->VideoCc;
        IrisWr(cc, VCC_MVS0_CBCR, IrisRd(cc, VCC_MVS0_CBCR) & ~1u);
        IrisWr(cc, VCC_MVS0_FREERUN_CBCR, IrisRd(cc, VCC_MVS0_FREERUN_CBCR) & ~1u);
        IrisWr(cc, VCC_MVS0_GDSCR, IrisRd(cc, VCC_MVS0_GDSCR) | 1u);
        (VOID)IrisPoll(cc, VCC_MVS0_CFG_GDSCR, (1u << 16), 0u, 10000u);
        IrisWr(cc, VCC_MVS0C_CBCR, IrisRd(cc, VCC_MVS0C_CBCR) & ~1u);
        IrisWr(cc, VCC_MVS0C_FREERUN_CBCR, IrisRd(cc, VCC_MVS0C_FREERUN_CBCR) & ~1u);
        IrisWr(cc, VCC_MVS0C_GDSCR, IrisRd(cc, VCC_MVS0C_GDSCR) | 1u);
        (VOID)IrisPoll(cc, VCC_MVS0C_CFG_GDSCR, (1u << 16), 0u, 10000u);
        /* Park MVS0 RCG on XO (with CMD_ROOT_EN inside IrisSetRcg) BEFORE putting PLL0 into
         * standby/off. Never disable PLL0 if MVS0 failed to park, and keep VideoCC critical
         * housekeeping clocks (VCC_AHB_CBCR / VCC_SLEEP_CBCR / VCC_XO_CBCR) always-on per
         * upstream SM8750 videocc-sm8750.c to prevent RCG/register deadlocks on next wakeup. */
        NTSTATUS parkSt = IrisSetRcg(cc, VCC_MVS0_CMD_RCGR, 0x000u);
        if (NT_SUCCESS(parkSt)) {
            IrisWr(cc, VCC_PLL0_MODE, IrisRd(cc, VCC_PLL0_MODE) & ~1u);
            IrisWr(cc, VCC_PLL0_USER_CTL, IrisRd(cc, VCC_PLL0_USER_CTL) & ~1u);
            IrisWr(cc, VCC_PLL0_OPMODE, 0u);
            (VOID)IrisPoll(cc, VCC_PLL0_MODE, 0x80000000u, 0u, 1000u);
            IrisWr(cc, VCC_PLL0_MODE, IrisRd(cc, VCC_PLL0_MODE) & ~4u);
        }
        MmUnmapIoSpace(s->VideoCc, IRIS_VIDEOCC_SIZE);
        s->VideoCc = NULL;
    }
    s->CurrentPllMhz = 0u;
    s->TargetPllMhz = 0u;
    if (s->RpmhRsc) {
        MmUnmapIoSpace(s->RpmhRsc, IRIS_RPMH_RSC_SIZE);
        s->RpmhRsc = NULL;
    }
    if (s->CmdDb) {
        MmUnmapIoSpace(s->CmdDb, IRIS_CMDDB_SIZE);
        s->CmdDb = NULL;
    }
    if (s->HiResTimer) {
        ExDeleteTimer(s->HiResTimer, TRUE, FALSE, NULL);
        s->HiResTimer = NULL;
    }
    if (s->VpuRegs) {
        MmUnmapIoSpace(s->VpuRegs, IRIS_VPU_SIZE);
        s->VpuRegs = NULL;
    }
    if (s->QueueVa) {
        IrisDmaFree(s, &s->QueueBuf);
        s->QueueVa = NULL;
        s->QueuePhys = 0ULL;
    }
    IrisVcmStopLocked(s);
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
    for (ULONG ei = 0u; ei < IRIS_MAX_SESSIONS; ei++) {
        KeInitializeEvent(&s->SessionEvtReady[ei], NotificationEvent, FALSE);
    }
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
        /* Per vpufix16 Patch 21: Linear P010 uses 0x80 (128B) alignment, matching UMD BA0/BA1 */
        req->alignment[0] = 0x80u;
        req->alignment[1] = 0x80u;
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
    ULONG reqParam  = info->enabled;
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
    } else if (reqAction == 3u) {
        /* Force IDR on the calling process's active encode session(s) */
        PVOID curProc = PsGetCurrentProcess();
        for (ULONG si = 0u; si < IRIS_MAX_SESSIONS; si++) {
            IRIS_SESSION *sess = &s->Sessions[si];
            if (sess->Active && sess->IsEncode && sess->OwnerProcess == curProc) {
                sess->ForceIdr = TRUE;
            }
        }
    } else if (reqAction == 4u) {
        /* Update GOP / IntraPeriod (1..65535) on the calling process's active encode session(s) */
        if (reqParam >= 1u) {
            ULONG newGop = (reqParam > 65535u) ? 65535u : reqParam;
            PVOID curProc = PsGetCurrentProcess();
            for (ULONG si = 0u; si < IRIS_MAX_SESSIONS; si++) {
                IRIS_SESSION *sess = &s->Sessions[si];
                if (sess->Active && sess->IsEncode && sess->OwnerProcess == curProc) {
                    sess->EncIntraPeriod = newGop;
                    if (sess->Started && s->State == 2u) {
                        (VOID)IrisConfigureSessionProps(a, s, sess, FALSE);
                    }
                }
            }
        }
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
    if (reqAction == 5u) {
        /* Compact binary snapshot of active encode session(s) for user-mode hang diagnostics */
        ULONG diag[16];
        RtlZeroMemory(diag, sizeof(diag));
        diag[0] = 0x454E4331u; /* 'ENC1' */
        diag[7] = (ULONG)s->LastEncSubmitStatus;
        diag[8] = (s->ActiveSessionCount << 8);
        diag[9] = s->EncSubmitCount;
        diag[10] = s->EncSubmitFailCount;
        diag[11] = s->EncWaitTimeoutCount;
        for (ULONG si = 0u; si < IRIS_MAX_SESSIONS; si++) {
            IRIS_SESSION *esess = &s->Sessions[si];
            if (esess->Active && esess->IsEncode) {
                diag[1] = esess->FramesSubmitted;
                diag[2] = esess->FramesCompleted;
                diag[3] = esess->EncPipeCount;
                diag[4] = esess->EvtCount;
                diag[5] = esess->PendingFenceSignals;
                diag[6] = esess->LastOutFilledLen;
                diag[8] |= (esess->SessionErrored ? 1u : 0u) |
                           (esess->Started ? 2u : 0u) |
                           (esess->OutputBufDone ? 4u : 0u) |
                           (esess->InputBufDone ? 8u : 0u);
                break;
            }
        }
        RtlCopyMemory(info->sfrText, diag, sizeof(info->sfrText));
    }
    QcdxTraceRecord(a, 0xF7u,
                    ((s->Vcm.CbIdx & 0xFFFFu) << 16) | (s->Vcm.Active ? 1u : 0u),
                    ((s->Vcm.Alloc.usedBytes >> 20) << 16) | ((s->Vcm.Alloc.peakBytes >> 20) & 0xFFFFu),
                    (ULONG)(s->QueuePhys >> 12),
                    (NTSTATUS)s->State);
    KeReleaseMutex(&s->Lock, FALSE);
    ExReleaseRundownProtection(&a->IrisVpuRundown);
    return STATUS_SUCCESS;
}

NTSTATUS QcdxIrisHandleVedEscape(QCDX_ADAPTER *a, PVOID ownerDevice, PVOID buf, ULONG size, qct_escape_header_t *hdr) {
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
        s->TimestampStoreOwnerProcess = (PVOID)PsGetCurrentProcess();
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
        ULONG mbPerSec = mbW * mbH * 120u;
        if (mbPerSec < 3888000u) mbPerSec = 3888000u; /* 4K120 / 8K30 MB/sec capacity for B-frame cap */
        esc->maxMbCount = mbPerSec;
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
        QcdxIrisAv1StateInitPure(&freeSess->Av1State);
        freeSess->Active = TRUE;
        freeSess->Handle = slotIdx;
        freeSess->HfiSessionId = slotIdx;
        freeSess->EvtReady = &s->SessionEvtReady[slotIdx - 1u];
        KeResetEvent(freeSess->EvtReady);
        freeSess->OwnerDevice = ownerDevice;
        freeSess->OwnerProcess = (PVOID)PsGetCurrentProcess();
        freeSess->IsEncode = (QCT_ESCAPE_ENGINE_INDEX(hdr->escapeCode) == QCT_VED_NODE_ENCODE);

        NTSTATUS openSt = IrisSendSessionSimpleCmd(s, freeSess, IRIS_HFI_CMD_OPEN,
                                                   IRIS_HFI_PORT_NONE, freeSess->HfiSessionId, TRUE, 300u);
        if (!NT_SUCCESS(openSt)) {
            RtlZeroMemory(freeSess, sizeof(*freeSess));
            hdr->status = 2u;
            break;
        }

        s->ActiveSessionCount++;
        s->LastIdleTime100ns = 0ULL;
        IrisUpdatePerfLevelLocked(a, s);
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
        IRIS_SESSION *preSess = &s->Sessions[esc->preamble.sessionHandle - 1ULL];
        if (preSess->Active &&
            ((preSess->OwnerProcess && preSess->OwnerProcess != (PVOID)PsGetCurrentProcess()) ||
             (ownerDevice && preSess->OwnerDevice && preSess->OwnerDevice != ownerDevice))) {
            hdr->status = 2u;
            break;
        }
        /* Drain pending VideoWorker / WorkerThread video commands & in-flight HFI frames before teardown */
        if (InterlockedCompareExchange(&a->VideoPendingCount, 0, 0) > 0 ||
            InterlockedCompareExchange(&a->CpuBarriers, 0, 0) > 0) {
            KeReleaseMutex(&s->Lock, FALSE);
            for (ULONG waitIter = 0;
                 waitIter < 200u && (InterlockedCompareExchange(&a->VideoPendingCount, 0, 0) > 0 ||
                                     InterlockedCompareExchange(&a->CpuBarriers, 0, 0) > 0);
                 waitIter++) {
                IrisWaitHiResUs(NULL, 1000u);
            }
            QcdxIrisDrainAllVideo(a);
            KeWaitForSingleObject(&s->Lock, Executive, KernelMode, FALSE, NULL);
        }
        IRIS_SESSION *sess = &s->Sessions[esc->preamble.sessionHandle - 1ULL];
        /* Idempotent teardown: succeed cleanly even if already destroyed; enforce caller ownership */
        if (sess->Active) {
            if ((sess->OwnerProcess && sess->OwnerProcess != (PVOID)PsGetCurrentProcess()) ||
                (ownerDevice && sess->OwnerDevice && sess->OwnerDevice != ownerDevice)) {
                hdr->status = 2u;
                break;
            }
            IrisDestroySessionLocked(a, s, sess);
        }
        hdr->status = 0u;
        break;
    }

    case QCT_ESCAPE_VED_SESSION_SET_PROPERTY: {
        if (size < sizeof(dx_ved_esc_prop_hdr_t)) break;
        const dx_ved_esc_prop_hdr_t *ph = (const dx_ved_esc_prop_hdr_t *)buf;
        IRIS_SESSION *sess = IrisLookupOwnedSession(s, ph->preamble.sessionHandle, ownerDevice);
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
            if (sess->Codec == DX_VED_CODEC_AV1) {
                QcdxIrisAv1StateInitPure(&sess->Av1State);
            }
            sess->Width = QcdxIrisClampDim(desc->width, 1280u, 64u, DX_VED_MAX_WIDTH);
            sess->Height = QcdxIrisClampDim(desc->height, 720u, 64u, DX_VED_MAX_HEIGHT);
            sess->PixelFormat = desc->pixelFormat ? desc->pixelFormat : DX_VED_FMT_NV12;
            if (!NT_SUCCESS(IrisCalcDecIntBufSizes(sess)) ||
                !NT_SUCCESS(IrisAllocSessionInternalBufs(s, sess))) {
                hdr->status = 2u;
                break;
            }
            /* Defer HFI_CMD_START until OPB_CONFIG (0x2003) / VED_CMD_START_SESSION / first frame */
            sess->NeedsReconfig = TRUE;
            IrisUpdatePerfLevelLocked(a, s);
            hdr->status = 0u;
        } else if (ph->propId == DX_VED_PROP_DEC_DPB_INFO) {
            if (size < QCT_VED_ESC_DEC_DPB_INFO_SIZE) break;
            dx_ved_esc_dec_dpb_info_t *dpb = (dx_ved_esc_dec_dpb_info_t *)buf;
            if (dpb->numDpbs == 0u) {
                dpb->numDpbs = 0x40u;
            }
            sess->NumDpbs = (dpb->numDpbs > 64u) ? 64u : dpb->numDpbs;
            sess->DynamicBufMode = dpb->dynamicBufModeOn;
            if (!sess->IsEncode && sess->Codec && !sess->Started) {
                (VOID)IrisCalcDecIntBufSizes(sess);
                (VOID)IrisAllocSessionInternalBufs(s, sess);
            }
            /* Per vpufix16 (0x6D7DDC..0x6D8334, Patch 13) & qcdx11arm64xum.dll (0x1806da5dc..0x1806da6bc):
             * 1. UMD reads [esc+0x94] (0x68=P010 10-bit, 0x1FA=NV12 8-bit) into [this+0x2f20]
             *    and [esc+0x4B8] bit 0 (isUbwc) into [this+0x2f24].
             * 2. UMD copies 4 x 0x108 B IntBufReqs from [esc+0x98..+0x4B7] into [this+0x8f0]
             *    and at 0x1806da6a0..0x1806da6ac REQUIRES IntBufReqs[0].nSize (+0x8C = esc+0x124) != 0
             *    AND IntBufReqs[0].nActualCount (+0xA4 = esc+0x13C) != 0, otherwise 0x1806da2d0
             *    returns E_FAIL (0x80004005) for every HEVC/VP9 DecoderBeginFrame!
             *    Mirror vpufix16 Patch 13: 4096 B, align 0x80, count 1 for IntBufReqs[0]; 0 for [1..3]. */
            {
                ULONG umdFmt = QcdxIrisReadU32(dpb->dpbData + 0x00u);
                if ((umdFmt == 0x68u || umdFmt == DX_VED_FMT_P010) && sess->PixelFormat == 0u) {
                    sess->PixelFormat = DX_VED_FMT_P010;
                }
                BOOLEAN is10BitDpb = (sess->PixelFormat == DX_VED_FMT_P010) ||
                                     (umdFmt == 0x68u) ||
                                     (umdFmt == DX_VED_FMT_P010) ||
                                     (sess->Codec == DX_VED_CODEC_HEVC_10BIT) ||
                                     (sess->Codec == DX_VED_CODEC_VP9_10BIT);
                ULONG dpbFmt = is10BitDpb ? 0x68u : 0x1FAu;
                ULONG flags4b8 = QcdxIrisReadU32(dpb->dpbData + 0x428u);
                ULONG int0Size = 4096u;
                ULONG int0Align = 0x80u;
                ULONG int0Count = 1u;
                flags4b8 = (flags4b8 & ~1u) | ((!is10BitDpb && sess->Ubwc) ? 1u : 0u);
                RtlCopyMemory(dpb->dpbData + 0x04u, &dpbFmt, sizeof(dpbFmt));
                RtlZeroMemory(dpb->dpbData + 0x08u, 0x420u);
                RtlCopyMemory(dpb->dpbData + 0x08u + 0x8Cu, &int0Size, sizeof(int0Size));
                RtlCopyMemory(dpb->dpbData + 0x08u + 0x94u, &int0Align, sizeof(int0Align));
                RtlCopyMemory(dpb->dpbData + 0x08u + 0xA4u, &int0Count, sizeof(int0Count));
                RtlCopyMemory(dpb->dpbData + 0x428u, &flags4b8, sizeof(flags4b8));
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
                (VOID)IrisAllocSessionInternalBufs(s, sess);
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
                !NT_SUCCESS(IrisAllocSessionInternalBufs(s, sess))) {
                hdr->status = 2u;
                break;
            }
            sess->NeedsReconfig = TRUE;
            hdr->status = 0u;
        } else if (ph->propId == DX_VED_PROP_ENC_FULL_CONFIG) {
            if (size < QCT_VED_ESC_ENC_FULL_CONFIG_SIZE) break;
            /* Verified byte-for-byte against qcvidencarm64xum.DLL (0x18001bd1c..0x18001c9c0, 0x18001f818)
             * and qcdxkm8480.sys (0x1407c7528..0x1407c81d4, 0x1407cbba0..0x1407cbc6c):
             *   IN (+0x110..+0x15D): CodecType, IpW, IpH, OpW, OpH, PixFmt, FpsNum, FpsDen,
             *                        Profile, Level, RCMode, MSliceMode, GOP, BFrames, MeanBR, PeakBR
             *   OUT:
             *     +0x1E0 (0x108 B): Input YUV QCT_VED_BUF_REQMT
             *     +0x2E8 (0x108 B): Output Bitstream QCT_VED_BUF_REQMT
             *     +0x3F0 (4 x 0x108 B): Internal buffer QCT_VED_BUF_REQMTs */
            UCHAR *rawEsc = (UCHAR *)buf;
            ULONG cfgCodec   = QcdxIrisReadU32(rawEsc + 0x110u);
            ULONG cfgIpW     = QcdxIrisReadU32(rawEsc + 0x114u);
            ULONG cfgIpH     = QcdxIrisReadU32(rawEsc + 0x118u);
            ULONG cfgOpW     = QcdxIrisReadU32(rawEsc + 0x11Cu);
            ULONG cfgOpH     = QcdxIrisReadU32(rawEsc + 0x120u);
            ULONG cfgPixFmt  = QcdxIrisReadU32(rawEsc + 0x124u);
            ULONG cfgFpsNum  = QcdxIrisReadU32(rawEsc + 0x128u);
            ULONG cfgFpsDen  = QcdxIrisReadU32(rawEsc + 0x12Cu);
            ULONG cfgProfile = QcdxIrisReadU32(rawEsc + 0x130u);
            ULONG cfgLevel   = QcdxIrisReadU32(rawEsc + 0x134u);
            ULONG cfgRc      = QcdxIrisReadU32(rawEsc + 0x138u);
            ULONG cfgGop     = QcdxIrisReadU32(rawEsc + 0x140u);
            ULONG cfgBFrames = QcdxIrisDecodeVedBFramesPure(QcdxIrisReadU32(rawEsc + 0x144u));
            ULONG cfgQp      = QcdxIrisReadU32(rawEsc + 0x148u);
            ULONG cfgMeanBr  = QcdxIrisReadU32(rawEsc + 0x14Cu);
            ULONG cfgPeakBr  = QcdxIrisReadU32(rawEsc + 0x150u);
            ULONG cfgMinQp   = rawEsc[0x15Cu];
            ULONG cfgMaxQp   = rawEsc[0x15Du];
            ULONG cfgVuiFlags = QcdxIrisReadU32(rawEsc + 0x178u);
            ULONG cfgExtFlags = QcdxIrisReadU32(rawEsc + 0x198u);
            ULONG cfgIsoColor = QcdxIrisReadU32(rawEsc + 0x1B4u);

            if (!IrisMapVedCodecToHfi(cfgCodec, TRUE)) {
                /* Reject unsupported encode codecs (e.g. AV1 on SM8750 vpu35_4v.mbn) */
                hdr->status = 2u;
                break;
            }
            ULONG useW = cfgOpW ? cfgOpW : cfgIpW;
            ULONG useH = cfgOpH ? cfgOpH : cfgIpH;
            if (!QcdxIrisValidDimensionsPure(useW, useH)) {
                hdr->status = 2u;
                break;
            }
            sess->IsEncode = TRUE;
            sess->Codec = cfgCodec;
            sess->Width = QcdxIrisClampDim(useW, 1280u, 96u, DX_VED_MAX_WIDTH);
            sess->Height = QcdxIrisClampDim(useH, 720u, 96u, DX_VED_MAX_HEIGHT);
            if (cfgPixFmt == DX_VED_FMT_P010 || cfgPixFmt == 0x68u || cfgCodec == DX_VED_CODEC_HEVC_10BIT) {
                sess->PixelFormat = DX_VED_FMT_P010;
            } else {
                sess->PixelFormat = DX_VED_FMT_NV12;
            }
            if (cfgFpsNum) sess->FpsNum = cfgFpsNum;
            if (cfgFpsDen) sess->FpsDen = cfgFpsDen;
            if (cfgProfile) sess->EncProfile = cfgProfile;
            if (cfgLevel) sess->EncLevel = cfgLevel;
            sess->EncRcMode = cfgRc;
            if (cfgGop) sess->EncIntraPeriod = cfgGop;
            sess->EncBFrames = (cfgBFrames > 2u) ? 2u : cfgBFrames;
            if (cfgQp) sess->EncQp = cfgQp;
            if (cfgMeanBr) sess->EncBitrate = cfgMeanBr;
            if (cfgPeakBr) sess->EncPeakBitrate = cfgPeakBr;
            sess->EncMinQp = cfgMinQp;
            sess->EncMaxQp = cfgMaxQp;

            /* Parse Qualcomm VED VUI colorimetry (qcvidencarm64xum.DLL +0x178/+0x198/+0x1B4).
             * Both the extended path (cfgExtFlags & 0x1000 -> cfgIsoColor) and the legacy path
             * (cfgVuiFlags bits [18:15]/[22:19]/[24:23]) carry Windows MFVideo* enum values,
             * which we map to ITU-T H.273 codes for Iris VPU35 HFI_PROP_SIGNAL_COLOR_INFO. */
            sess->EncColorInfoValid = FALSE;
            {
                ULONG mfP = 0u, mfT = 0u, mfM = 0u;
                BOOLEAN hasVui = FALSE;
                if (cfgExtFlags & 0x1000u) {
                    mfP = cfgIsoColor & 0x3Fu;
                    mfT = (cfgIsoColor >> 6) & 0x3Fu;
                    mfM = (cfgIsoColor >> 12) & 0x3Fu;
                    hasVui = (mfP || mfT || mfM) ? TRUE : FALSE;
                } else if (cfgVuiFlags & 0x5000u) {
                    mfP = (cfgVuiFlags >> 15) & 0xFu;
                    mfT = (cfgVuiFlags >> 19) & 0xFu;
                    mfM = (cfgVuiFlags >> 23) & 0x3u;
                    hasVui = (mfP || mfT || mfM) ? TRUE : FALSE;
                }
                if (hasVui) {
                    sess->EncColorPrimaries = IrisMapMfPrimariesToIso(mfP);
                    sess->EncColorTransfer  = IrisMapMfTransferToIso(mfT);
                    sess->EncColorMatrix    = IrisMapMfMatrixToIso(mfM);
                    sess->EncColorFullRange = (cfgVuiFlags >> 13) & 1u;
                    sess->EncColorInfoValid = TRUE;
                }
            }
            if (a) {
                QcdxTraceRecord(a, 0xF8u, 10u, cfgVuiFlags, cfgExtFlags, (NTSTATUS)cfgIsoColor);
            }

            if (!sess->Started) {
                if (!NT_SUCCESS(IrisCalcEncIntBufSizes(sess)) ||
                    !NT_SUCCESS(IrisAllocSessionInternalBufs(s, sess))) {
                    hdr->status = 2u;
                    break;
                }
            } else if (sess->FramesSubmitted == 0u &&
                       (QcdxIrisMapVedEncRcModePure(sess->EncRcMode) != sess->AppliedHfiRc ||
                        sess->EncBFrames != sess->ActiveBFrames ||
                        (sess->EncIntraPeriod &&
                         ((sess->EncIntraPeriod > 65535u) ? 65535u : sess->EncIntraPeriod) != sess->AppliedEncIntraPeriod))) {
                /* MFT updated RC mode / B-frames / GOP via a second ENC_FULL_CONFIG after START_SESSION
                 * but before Frame 0: stop the idle HFI session so Frame 0 restarts with new props. */
                (VOID)IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_STOP, IRIS_HFI_PORT_BITSTREAM, 0u, FALSE, 200u);
                (VOID)IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_STOP, IRIS_HFI_PORT_RAW, 0u, FALSE, 200u);
                sess->InputStarted = FALSE;
                sess->OutputStarted = FALSE;
                sess->Started = FALSE;
                if (!NT_SUCCESS(IrisCalcEncIntBufSizes(sess)) ||
                    !NT_SUCCESS(IrisAllocSessionInternalBufs(s, sess))) {
                    hdr->status = 2u;
                    break;
                }
            } else {
                (VOID)IrisConfigureSessionProps(a, s, sess, FALSE);
            }

            /* Write back exact Input YUV (+0x1E0), Output Bitstream (+0x2E8), and 4x Internal (+0x3F0) reqmts */
            {
                BOOLEAN is10Bit = (sess->PixelFormat == DX_VED_FMT_P010);
                ULONG inStride = is10Bit ? (((sess->Width * 2u) + 255u) & ~255u) : ((sess->Width + 127u) & ~127u);
                ULONG inScanY = (sess->Height + 31u) & ~31u;
                ULONG inBytes = ((inStride * (inScanY + inScanY / 2u)) + 0xFFFu) & ~0xFFFu;
                ULONGLONG bsBytes64 = ((ULONGLONG)sess->Width * (ULONGLONG)sess->Height * 2ULL + 0xFFFULL) & ~0xFFFULL;
                if (bsBytes64 < 0x200000ULL) bsBytes64 = 0x200000ULL;
                if (bsBytes64 > 0x2000000ULL) bsBytes64 = 0x2000000ULL;
                ULONG bsBytes = (ULONG)bsBytes64;

                QcdxIrisFillQctBufReqmt108Pure(rawEsc + 0x1E0u, inBytes, 4096u, 4u, 16u, 4u, 1u);
                QcdxIrisFillQctBufReqmt108Pure(rawEsc + 0x2E8u, bsBytes, 4096u, 4u, 16u, 4u, 2u);
                /* Per qcvidencarm64xum.DLL 0x180021488 & 0x180021584: BOTH intBuf[0] and intBuf[1]
                 * must be non-zero (size/handle/gpuVa), while intBuf[2..3] are optional. */
                QcdxIrisFillQctBufReqmt108Pure(rawEsc + 0x3F0u, 4096u, 0x80u, 1u, 1u, 1u, 0u);
                QcdxIrisFillQctBufReqmt108Pure(rawEsc + 0x3F0u + 0x108u, 4096u, 0x80u, 1u, 1u, 1u, 0u);
                RtlZeroMemory(rawEsc + 0x3F0u + 2u * 0x108u, 2u * 0x108u);
                ((dx_ved_esc_prop_hdr_t *)buf)->preamble.recommendedEngineId = QCT_ESCAPE_ENGINE_INDEX(hdr->escapeCode);
            }
            sess->NeedsReconfig = TRUE;
            IrisUpdatePerfLevelLocked(a, s);
            hdr->status = 0u;
        } else {
            hdr->status = 2u;
        }
        break;
    }

    case QCT_ESCAPE_VED_SESSION_GET_PROPERTY: {
        if (size < sizeof(dx_ved_esc_prop_hdr_t)) break;
        const dx_ved_esc_prop_hdr_t *ph = (const dx_ved_esc_prop_hdr_t *)buf;
        IRIS_SESSION *sess = IrisLookupOwnedSession(s, ph->preamble.sessionHandle, ownerDevice);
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
        IRIS_SESSION *sess = IrisLookupOwnedSession(s, esc->preamble.sessionHandle, ownerDevice);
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
        IRIS_SESSION *sess = IrisLookupOwnedSession(s, esc->preamble.sessionHandle, ownerDevice);
        if (!sess) {
            /* Session already torn down (e.g. after VPU recovery): return NONE + error status
             * so qcvidencarm64xum.DLL's event thread exits instead of spinning on FATAL_ERROR. */
            esc->evtType = DX_VED_EVT_NONE;
            esc->evtFlags = 0u;
            RtlZeroMemory(esc->evtPayload, sizeof(esc->evtPayload));
            hdr->status = 2u;
            break;
        }
        /* Opportunistically drain any pending HFI messages before dequeuing */
        if (s->State == 2u) {
            BOOLEAN dummyOk = FALSE;
            (VOID)IrisDrainMessages(s, sess->HfiSessionId, 0u, 0u, 0u, &dummyOk, sess);
            if (sess->IsEncode && sess->EncPipeCount > 0u) {
                (VOID)IrisCollectEncodeSlotsLocked(a, s, sess);
            }
        }
        /* Return immediately when EvtCount == 0: per qcvidencarm64xum.DLL sub_180021790
         * (0x18002191c..0x1800219fc), the UMD event thread waits on its WDDM Monitored Fence
         * (D3DKMTWaitForSynchronizationObjectFromCpu + WaitForSingleObject) and drains GET_NEXT_EVT
         * in a loop until DX_VED_EVT_NONE (0). Blocking inside GET_NEXT_EVT lets iteration N steal
         * Frame N+1's DX_VED_EVT_ENCODE_DONE before Frame N+1's Monitored Fence is waited on,
         * desynchronizing v39 from EvtCount and stranding evt=1 in KMD until 1000 ms timeout.
         * IrisExecuteFrameSubmit already pushes DX_VED_EVT_ENCODE_DONE synchronously BEFORE
         * QcdxCompleteVideoJob signals the Monitored Fence, so UMD wakes in ~10 us with 0 lag. */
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
        IRIS_SESSION *sess = IrisLookupOwnedSession(s, esc->preamble.sessionHandle, ownerDevice);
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

typedef struct {
    QCDX_JOB *Job;
    BOOLEAN   Deferred;
    ULONG     DoneCount;
    QCDX_JOB *DoneJobs[IRIS_MAX_SESSIONS * IRIS_PIPE_DEPTH];
} IRIS_ASYNC_CTX;

static __inline ULONG IrisQpcDeltaUs(QCDX_ADAPTER *a, ULONGLONG t0, ULONGLONG t1) {
    if (t1 <= t0) return 0u;
    ULONGLONG freqKhz = (a && a->QpcFreqKhz) ? a->QpcFreqKhz : 19200ULL;
    ULONGLONG us = ((t1 - t0) * 1000ULL) / freqKhz;
    return (us > 0xFFFFULL) ? 0xFFFFu : (ULONG)us;
}

static __inline ULONG IrisMaxPipeDepth(const QCDX_IRIS_STATE *s, ULONG outBytes) {
    if (!s || !s->Vcm.Active) return 1u;
    /* Direct VCM zero-copy uses 0 private StagingOut RAM -> full 4-deep pipe even at 8K! */
    if (s->EnableDirectOut) return IRIS_PIPE_DEPTH;
    /* Copy-Back fallback: cap >=32 MiB (8K) private StagingOut slots at 3 */
    return (outBytes >= 32u * 1024u * 1024u) ? 3u : IRIS_PIPE_DEPTH;
}

static VOID IrisCopyBackAndReleaseSlotLocked(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s,
                                             IRIS_SESSION *sess, ULONG slotIdx,
                                             NTSTATUS slotSt, IRIS_ASYNC_CTX *ctx) {
    IRIS_PIPE_SLOT *ps = &sess->Pipe[slotIdx];
    if (!ps->InUse) return;

    ULONGLONG tCopy0 = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;
    ULONG ySample = 0u;
    if (ps->DirectOut) {
        /* VPU35 already wrote pixels directly into user D3D11 texture pages.
         * Unmap CB81 leaf PTEs & flush TLB BEFORE signalling WDDM fence completion
         * so VidMm can never evict/destroy pages while VPU holds a mapping. */
        KeMemoryBarrier();
        if (s && s->Vcm.Active && ps->DirectIova && ps->DirectBytes) {
            IrisVcmUnmapPagesLocked(s, ps->DirectIova, ps->DirectBytes);
        }
    } else if (ps->OutVa && IrisDmaValid(&sess->StagingOut[slotIdx]) && !ps->NoOutput) {
        KeMemoryBarrier();
        if (ps->OutBytes >= 4u) {
            ySample = IrisDmaReadU32Head(&sess->StagingOut[slotIdx]);
        }
        if (ps->OutputDone || (NT_SUCCESS(slotSt) && ySample != 0u)) {
            if (ps->ChromaDelta != 0u &&
                sess->OutYPlaneBytes != 0u &&
                sess->OutUvPlaneBytes != 0u &&
                ps->ChromaDelta != sess->OutYPlaneBytes &&
                (ULONGLONG)ps->ChromaDelta + (ULONGLONG)sess->OutUvPlaneBytes <= (ULONGLONG)ps->OutBytes &&
                (ULONGLONG)sess->OutYPlaneBytes + (ULONGLONG)sess->OutUvPlaneBytes <= (ULONGLONG)sess->StagingOut[slotIdx].Bytes) {
                ULONG yCopy = (sess->OutYPlaneBytes < ps->ChromaDelta)
                              ? sess->OutYPlaneBytes : ps->ChromaDelta;
                (VOID)IrisCopyDmaBufToVideoVa(a, ps->OutRoot, ps->OutVa,
                                              &sess->StagingOut[slotIdx], 0u, yCopy);
                (VOID)IrisCopyDmaBufToVideoVa(a, ps->OutRoot, ps->OutVa + (ULONGLONG)ps->ChromaDelta,
                                              &sess->StagingOut[slotIdx], sess->OutYPlaneBytes,
                                              sess->OutUvPlaneBytes);
            } else {
                ULONG copyLen = (ps->OutFilledLen && ps->OutFilledLen <= ps->OutBytes)
                                ? ps->OutFilledLen : ps->OutBytes;
                if (copyLen > sess->StagingOut[slotIdx].Bytes) copyLen = sess->StagingOut[slotIdx].Bytes;
                (VOID)IrisCopyDmaBufToVideoVa(a, ps->OutRoot, ps->OutVa,
                                              &sess->StagingOut[slotIdx], 0u, copyLen);
            }
            KeMemoryBarrier();
        }
    }
    ULONGLONG tCopy1 = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;

    if (NT_SUCCESS(slotSt)) {
        sess->FramesCompleted++;
        sess->PendingFenceSignals++;
    }
    if (sess->FramesCompleted <= 3u || (sess->FramesCompleted % 30u) == 0u || !NT_SUCCESS(slotSt)) {
        ULONG usHfi = IrisQpcDeltaUs(a, ps->SubmitQpc, tCopy0);
        ULONG usCopy = IrisQpcDeltaUs(a, tCopy0, tCopy1);
        QcdxTraceRecord(a, 0xFAu,
                        ((ps->UsIn & 0xFFFFu) << 16) | (ps->UsMap & 0xFFFFu),
                        ((usHfi & 0xFFFFu) << 16) | (usCopy & 0xFFFFu),
                        (ps->DirectOut ? 0x80000000u : 0u) | ((s->CurrentPllMhz & 0x7FFFu) << 16) | (sess->FramesCompleted & 0xFFFFu),
                        slotSt);
    }

    QCDX_JOB *doneJob = ps->Job;
    if (ps->DualFbdFrame) sess->PipeHasDualFbd = FALSE;
    RtlZeroMemory(ps, sizeof(*ps));
    if (sess->PipeCount > 0u) sess->PipeCount--;
    if (sess->PipeCount == 0u) sess->PipeHasDualFbd = FALSE;
    sess->PipeHead = (sess->PipeHead + 1u) % IRIS_PIPE_DEPTH;

    if (doneJob && ctx && ctx->DoneCount < RTL_NUMBER_OF(ctx->DoneJobs)) {
        ctx->DoneJobs[ctx->DoneCount++] = doneJob;
    }
}

static USHORT IrisFloatBitsToChroma50k(ULONG bits) {
    LONG q15 = QcdxFloatBitsToQ15(bits);
    if (q15 <= 0) return 0u;
    if (q15 >= 32768) return 50000u;
    ULONG v = (ULONG)(((LONGLONG)q15 * 50000LL + 16384LL) >> 15);
    return (v > 50000u) ? 50000u : (USHORT)v;
}

static ULONG IrisBuildHevcHdr10Sei(const IRIS_SESSION *sess, UCHAR outBuf[96]) {
    if (!sess || (!sess->EncHdrMdcvValid && !sess->EncHdrCllValid)) return 0u;
    UCHAR rbsp[64];
    ULONG r = 0u;

    if (sess->EncHdrMdcvValid) {
        /* ITU-T H.265 D.2.28 mastering_display_colour_volume (payloadType=137, payloadSize=24).
         * Order per H.265: G(x,y), B(x,y), R(x,y), W(x,y) in 0.00002 units;
         * MT_CUSTOM_VIDEO_PRIMARIES order: R(x,y)[0..1], G(x,y)[2..3], B(x,y)[4..5], W(x,y)[6..7]. */
        USHORT gx = IrisFloatBitsToChroma50k(sess->EncHdrPrimBits[2]);
        USHORT gy = IrisFloatBitsToChroma50k(sess->EncHdrPrimBits[3]);
        USHORT bx = IrisFloatBitsToChroma50k(sess->EncHdrPrimBits[4]);
        USHORT by = IrisFloatBitsToChroma50k(sess->EncHdrPrimBits[5]);
        USHORT rx = IrisFloatBitsToChroma50k(sess->EncHdrPrimBits[0]);
        USHORT ry = IrisFloatBitsToChroma50k(sess->EncHdrPrimBits[1]);
        USHORT wx = IrisFloatBitsToChroma50k(sess->EncHdrPrimBits[6]);
        USHORT wy = IrisFloatBitsToChroma50k(sess->EncHdrPrimBits[7]);
        ULONG maxLum = sess->EncHdrMaxMaster;
        if (maxLum > 0u && maxLum <= 10000u) maxLum *= 10000u; /* nits -> 0.0001 cd/m^2 */
        ULONG minLum = sess->EncHdrMinMaster;

        rbsp[r++] = 137u;
        rbsp[r++] = 24u;
        rbsp[r++] = (UCHAR)(gx >> 8); rbsp[r++] = (UCHAR)(gx & 0xFFu);
        rbsp[r++] = (UCHAR)(gy >> 8); rbsp[r++] = (UCHAR)(gy & 0xFFu);
        rbsp[r++] = (UCHAR)(bx >> 8); rbsp[r++] = (UCHAR)(bx & 0xFFu);
        rbsp[r++] = (UCHAR)(by >> 8); rbsp[r++] = (UCHAR)(by & 0xFFu);
        rbsp[r++] = (UCHAR)(rx >> 8); rbsp[r++] = (UCHAR)(rx & 0xFFu);
        rbsp[r++] = (UCHAR)(ry >> 8); rbsp[r++] = (UCHAR)(ry & 0xFFu);
        rbsp[r++] = (UCHAR)(wx >> 8); rbsp[r++] = (UCHAR)(wx & 0xFFu);
        rbsp[r++] = (UCHAR)(wy >> 8); rbsp[r++] = (UCHAR)(wy & 0xFFu);
        rbsp[r++] = (UCHAR)(maxLum >> 24); rbsp[r++] = (UCHAR)((maxLum >> 16) & 0xFFu);
        rbsp[r++] = (UCHAR)((maxLum >> 8) & 0xFFu); rbsp[r++] = (UCHAR)(maxLum & 0xFFu);
        rbsp[r++] = (UCHAR)(minLum >> 24); rbsp[r++] = (UCHAR)((minLum >> 16) & 0xFFu);
        rbsp[r++] = (UCHAR)((minLum >> 8) & 0xFFu); rbsp[r++] = (UCHAR)(minLum & 0xFFu);
    }

    if (sess->EncHdrCllValid) {
        /* ITU-T H.265 D.2.35 content_light_level_info (payloadType=144, payloadSize=4) */
        USHORT cll = (sess->EncHdrMaxCll > 65535u) ? 65535u : (USHORT)sess->EncHdrMaxCll;
        USHORT fall = (sess->EncHdrMaxFall > 65535u) ? 65535u : (USHORT)sess->EncHdrMaxFall;
        rbsp[r++] = 144u;
        rbsp[r++] = 4u;
        rbsp[r++] = (UCHAR)(cll >> 8);  rbsp[r++] = (UCHAR)(cll & 0xFFu);
        rbsp[r++] = (UCHAR)(fall >> 8); rbsp[r++] = (UCHAR)(fall & 0xFFu);
    }

    rbsp[r++] = 0x80u; /* rbsp_trailing_bits */

    ULONG o = 0u;
    outBuf[o++] = 0x00u; outBuf[o++] = 0x00u; outBuf[o++] = 0x00u; outBuf[o++] = 0x01u;
    outBuf[o++] = 0x4Eu; /* NAL_UNIT_PREFIX_SEI (39 << 1) */
    outBuf[o++] = 0x01u; /* nuh_temporal_id_plus1 = 1 */
    ULONG zeros = 0u;
    for (ULONG i = 0u; i < r && o + 2u < 96u; i++) {
        UCHAR b = rbsp[i];
        if (zeros >= 2u && b <= 3u) {
            outBuf[o++] = 0x03u;
            zeros = 0u;
        }
        outBuf[o++] = b;
        zeros = (b == 0u) ? (zeros + 1u) : 0u;
    }
    return o;
}

static ULONG IrisCollectEncodeSlotsLocked(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s,
                                          IRIS_SESSION *sess) {
    if (!a || !s || !sess || !sess->IsEncode || sess->EncPipeCount == 0u) {
        return 0u;
    }
    ULONG emitted = 0u;
    BOOLEAN isHevc = (sess->Codec == DX_VED_CODEC_HEVC_8BIT || sess->Codec == DX_VED_CODEC_HEVC_10BIT);

    for (ULONG pass = 0u; pass < IRIS_ENC_PIPE_DEPTH; pass++) {
        ULONG slotIdx = (sess->EncNextSlot + pass) % IRIS_ENC_PIPE_DEPTH;
        IRIS_ENC_SLOT *es = &sess->EncPipe[slotIdx];
        if (!es->InUse) continue;

        /* Unmap ephemeral DirectIn CB81 leaf PTEs immediately once FW releases PORT_RAW
         * (or on session error), strictly BEFORE signalling inputBufferReleased to UMD. */
        if (es->DirectIn && (es->InputDone || sess->SessionErrored)) {
            KeMemoryBarrier();
            if (s->Vcm.Active && es->DirectInIova && es->DirectInBytes) {
                IrisVcmUnmapPagesLocked(s, es->DirectInIova, es->DirectInBytes);
            }
            es->DirectIn = FALSE;
            es->DirectInIova = 0u;
            es->DirectInBytes = 0u;
        }

        if (es->OutputDone && !es->EventEmitted && (!es->DirectIn || es->InputDone)) {
            ULONG filledLen = es->OutFilledLen;
            ULONG srcOff = es->OutFilledOffset;
            ULONG bsHeadWord = 0u;
            UCHAR bsHead[0x200];
            ULONG headAvail = 0u;

            if (filledLen > 0u && IrisDmaValid(&sess->StagingOut[slotIdx])) {
                KeMemoryBarrier();
                ULONG copyLen = (filledLen <= es->OutBytes) ? filledLen : es->OutBytes;
                if (srcOff < sess->StagingOut[slotIdx].Bytes &&
                    copyLen > sess->StagingOut[slotIdx].Bytes - srcOff) {
                    copyLen = sess->StagingOut[slotIdx].Bytes - srcOff;
                }
                if (srcOff == 0u) {
                    headAvail = IrisDmaReadHead(&sess->StagingOut[slotIdx], bsHead,
                                                (copyLen < sizeof(bsHead)) ? copyLen : (ULONG)sizeof(bsHead));
                    if (headAvail >= 4u) {
                        bsHeadWord = QcdxIrisReadU32(bsHead);
                    }
                }
                UCHAR seiBuf[96];
                ULONG seiLen = 0u;
                ULONG paramEnd = 0u;
                if (isHevc && srcOff == 0u && headAvail > 4u &&
                    (sess->EncHdrMdcvValid || sess->EncHdrCllValid)) {
                    UCHAR tmpHdr[0x200];
                    paramEnd = QcdxIrisExtractAnnexBSeqHdrPure(bsHead, headAvail, 1, tmpHdr, sizeof(tmpHdr));
                    if (paramEnd > 0u && paramEnd < copyLen) {
                        seiLen = IrisBuildHevcHdr10Sei(sess, seiBuf);
                        if (seiLen > 0u && copyLen + seiLen > es->OutBytes) {
                            seiLen = 0u;
                        }
                    }
                }
                if (es->OutVa && copyLen > 0u && srcOff < sess->StagingOut[slotIdx].Bytes) {
                    if (seiLen > 0u && paramEnd > 0u && paramEnd < copyLen) {
                        (VOID)QcdxCopyVideoVaChunked(a, es->OutRoot, es->OutVa,
                                                     bsHead, paramEnd, TRUE);
                        (VOID)QcdxCopyVideoVaChunked(a, es->OutRoot, es->OutVa + (ULONGLONG)paramEnd,
                                                     seiBuf, seiLen, TRUE);
                        (VOID)IrisCopyDmaBufToVideoVa(a, es->OutRoot,
                                                      es->OutVa + (ULONGLONG)(paramEnd + seiLen),
                                                      &sess->StagingOut[slotIdx], paramEnd,
                                                      copyLen - paramEnd);
                        copyLen += seiLen;
                    } else {
                        (VOID)IrisCopyDmaBufToVideoVa(a, es->OutRoot, es->OutVa,
                                                      &sess->StagingOut[slotIdx], srcOff, copyLen);
                    }
                    KeMemoryBarrier();
                }
                filledLen = copyLen;
            }

            if (!sess->EncSeqHdrSent && headAvail > 4u) {
                UCHAR seqBuf[0x204];
                RtlZeroMemory(seqBuf, sizeof(seqBuf));
                ULONG seqLen = QcdxIrisExtractAnnexBSeqHdrPure(bsHead, headAvail, isHevc ? 1 : 0,
                                                               seqBuf + 4u, 0x200u);
                if (seqLen > 0u) {
                    RtlCopyMemory(seqBuf, &seqLen, sizeof(seqLen));
                    RtlCopyMemory(sess->SeqHdrBytes, seqBuf + 4u, seqLen);
                    sess->SeqHdrSize = seqLen;
                    sess->EncSeqHdrSent = TRUE;
                    IrisSessionPushEvent(sess, DX_VED_EVT_SEQ_HDR_DONE, 0u, seqBuf, 4u + seqLen);
                }
            }

            /* Per qcvidencarm64xmfth2648480.DLL (0x1800de684..0x1800df5ec) & qcvidencarm64xum.DLL (0x1800226ac):
             *   0x01 = I, 0x02 = P, 0x04 = B, 0x08 = SKIPPED (must have filledLen==0!), 0x10 = IDR (CleanPoint=1). */
            ULONG vedFt = 2u;
            if (es->HfiPicType & 1u) vedFt = 0x10u;
            else if (es->HfiPicType & 8u) vedFt = 1u;
            else if (es->HfiPicType & 4u) vedFt = 4u;
            else if (es->HfiPicType & 2u) vedFt = 2u;
            else if (headAvail >= 5u) {
                for (ULONG bi = 0u; bi + 4u < headAvail; bi++) {
                    if (bsHead[bi] == 0u && bsHead[bi + 1u] == 0u &&
                        (bsHead[bi + 2u] == 1u || (bsHead[bi + 2u] == 0u && bsHead[bi + 3u] == 1u))) {
                        ULONG nOff = (bsHead[bi + 2u] == 1u) ? (bi + 3u) : (bi + 4u);
                        if (nOff < headAvail) {
                            UCHAR nb = bsHead[nOff];
                            if (!isHevc) {
                                UCHAR nt = nb & 0x1Fu;
                                if (nt == 5u) { vedFt = 0x10u; break; }
                                if (nt == 1u) { vedFt = 2u; break; }
                            } else {
                                UCHAR nt = (nb >> 1) & 0x3Fu;
                                if (nt == 19u || nt == 20u || nt == 21u) { vedFt = 0x10u; break; }
                                if (nt <= 9u) { vedFt = 2u; break; }
                            }
                        }
                        bi = nOff;
                    }
                }
                if (sess->FramesCompleted == 0u) vedFt = 0x10u;
            } else if (sess->FramesCompleted == 0u) {
                vedFt = 0x10u;
            }
            if (filledLen == 0u) {
                vedFt = 0x08u; /* SKIPPED per qcvidencarm64xum.DLL */
            }

            dx_ved_evt_encode_done_t encEvt;
            RtlZeroMemory(&encEvt, sizeof(encEvt));
            /* Per qcvidencarm64xum.DLL HandleBufferDone (0x180022570..0x1800228d0) &
             * qcvidencarm64xmfth2648480.DLL (0x1800df24c..0x1800df40c):
             *   bit 0 = outputDataReady, bit 1 = outputBufferReleased, bit 2 = inputBufferReleased;
             *   metaCookie (+0x88 / esc+0x110) must equal outputBfr (+0x08 / esc+0x90);
             *   reconStatsCookie (+0x150 / esc+0x1D8) carries 0x1003 +0x118 inputCookie for MFT sample lookup. */
            ULONGLONG outPts = es->Timestamp;
            ULONGLONG outDts = outPts;
            ULONGLONG outCookie = es->InputCookie;
            if (sess->ActiveBFrames > 0u) {
                /* Match reordered B/P output PTS back to its original inputCookie and pop monotonic DTS */
                for (ULONG ci = 0u; ci < IRIS_ENC_REORDER_RING; ci++) {
                    ULONG idx = (sess->EncCookiePos + IRIS_ENC_REORDER_RING - 1u - ci) % IRIS_ENC_REORDER_RING;
                    if (sess->EncCookieTs[idx] == outPts && sess->EncCookieVal[idx] != 0ULL) {
                        outCookie = sess->EncCookieVal[idx];
                        break;
                    }
                }
                if (sess->EncDtsCount > 0u) {
                    outDts = sess->EncDtsRing[sess->EncDtsHead % IRIS_ENC_REORDER_RING];
                    sess->EncDtsHead = (sess->EncDtsHead + 1u) % IRIS_ENC_REORDER_RING;
                    sess->EncDtsCount--;
                    if (outDts > outPts) outDts = outPts;
                }
            }
            encEvt.flags = 0x7u;
            encEvt.outputBfr = es->OutBfr;
            encEvt.filledOffset = 0u;
            encEvt.filledLen = filledLen;
            encEvt.frameType = vedFt;
            encEvt.pts = outPts;
            encEvt.dts = outDts;
            encEvt.metaCookie = es->OutBfr;
            encEvt.inputBfr = es->InBfr;
            encEvt.reconStatsCookie = outCookie;
            IrisSessionPushEvent(sess, DX_VED_EVT_ENCODE_DONE, 0u, &encEvt, sizeof(encEvt));

            sess->FramesCompleted++;
            sess->PendingFenceSignals++;
            es->EventEmitted = TRUE;
            emitted++;

            if (sess->FramesCompleted <= 3u || (sess->FramesCompleted % 30u) == 0u) {
                QcdxTraceRecord(a, 0xF8u, 5u, (slotIdx << 24) | (filledLen & 0xFFFFFFu),
                                bsHeadWord, (NTSTATUS)vedFt);
            }
        }

        if ((es->EventEmitted && es->InputDone) || sess->SessionErrored) {
            RtlZeroMemory(es, sizeof(*es));
            if (sess->EncPipeCount > 0u) sess->EncPipeCount--;
        }
    }
    return emitted;
}

static ULONG IrisCollectReadySlotsLocked(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s,
                                         IRIS_SESSION *sess, IRIS_ASYNC_CTX *ctx) {
    ULONG collected = 0u;
    while (sess->PipeCount > 0u) {
        ULONG head = sess->PipeHead % IRIS_PIPE_DEPTH;
        IRIS_PIPE_SLOT *ps = &sess->Pipe[head];
        if (!ps->InUse) {
            sess->PipeHead = (sess->PipeHead + 1u) % IRIS_PIPE_DEPTH;
            sess->PipeCount--;
            continue;
        }
        BOOLEAN ready = ps->OutputDone || (ps->InputDone && ps->NoOutput) || sess->SessionErrored;
        if (!ready) break;
        IrisCopyBackAndReleaseSlotLocked(a, s, sess, head,
                                         sess->SessionErrored ? STATUS_UNSUCCESSFUL : STATUS_SUCCESS,
                                         ctx);
        collected++;
    }
    return collected;
}

static VOID IrisDrainSessionPipeLocked(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s,
                                       IRIS_SESSION *sess, ULONG targetMaxInFlight,
                                       IRIS_ASYNC_CTX *ctx) {
    if (!s || !sess || sess->PipeCount <= targetMaxInFlight) return;

    ULONGLONG start = KeQueryInterruptTime();
    uint32_t spinBudgetUs = 0u;
    (VOID)QcdxIrisComputePollDelayUsPure(s->CurrentPllMhz, 0u, &spinBudgetUs);
    ULONGLONG spinEnd = start + (ULONGLONG)spinBudgetUs * 10ULL;
    ULONGLONG timeoutEnd = start + 2500000ULL; /* 250 ms safety cap */
    ULONG emptyIters = 0u;

    while (sess->PipeCount > targetMaxInFlight) {
        BOOLEAN dummyOk = FALSE;
        (VOID)IrisDrainMessages(s, sess->HfiSessionId, 0u, 0u, 0u, &dummyOk, sess);
        ULONG got = IrisCollectReadySlotsLocked(a, s, sess, ctx);
        if (got > 0u) emptyIters = 0u;
        if (sess->PipeCount <= targetMaxInFlight) break;
        ULONGLONG now = KeQueryInterruptTime();
        if (now >= timeoutEnd) {
            /* Force-complete oldest stuck slot so WDDM fences never deadlock */
            ULONG head = sess->PipeHead % IRIS_PIPE_DEPTH;
            IrisCopyBackAndReleaseSlotLocked(a, s, sess, head, STATUS_IO_TIMEOUT, ctx);
            continue;
        }
        if (now < spinEnd) {
            KeStallExecutionProcessor(10);
        } else {
            ULONG waitUs = QcdxIrisComputePollDelayUsPure(s->CurrentPllMhz, emptyIters, NULL);
            if (emptyIters < 16u) emptyIters++;
            IrisWaitHiResUs(s, waitUs);
        }
    }
}

static VOID IrisFinishCollectedJobs(QCDX_ADAPTER *a, const IRIS_ASYNC_CTX *ctx) {
    if (!a || !ctx) return;
    for (ULONG i = 0u; i < ctx->DoneCount; i++) {
        if (ctx->DoneJobs[i]) {
            QcdxCompleteVideoJob(a, ctx->DoneJobs[i]);
        }
    }
}

static NTSTATUS IrisStageDecodeBitstream(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s, ULONGLONG root,
                                         IRIS_SESSION *sess,
                                         const dx_ved_buf_desc_t *inDesc,
                                         ULONG fallbackBytes,
                                         const UCHAR *picParams, ULONG picParamsLen,
                                         const UCHAR *qmatrix, ULONG qmatrixLen,
                                         const UCHAR *av1Tiles, ULONG av1NumTiles,
                                         IRIS_DMA_BUF *stagingBuf,
                                         ULONGLONG *dmaPhysOut, ULONG *bytesOut,
                                         BOOLEAN *outDualFbd) {
    *dmaPhysOut = 0ULL;
    *bytesOut = 0u;
    if (outDualFbd) *outDualFbd = FALSE;

    ULONG rawBytes = inDesc->size ? inDesc->size : fallbackBytes;
    if (!inDesc->gpuVa || !rawBytes || rawBytes > QCDX_MAX_MDL_BYTES) {
        return STATUS_INVALID_PARAMETER;
    }
    ULONGLONG va = inDesc->gpuVa + (ULONGLONG)inDesc->offset;
    if (va < inDesc->gpuVa) {
        return STATUS_INVALID_PARAMETER;
    }

    PVOID userCpu = NULL;
    PMDL userMdl = NULL;
    ULONGLONG contigPhys32 = 0ULL;
    NTSTATUS st = STATUS_SUCCESS;

    if (va >= QCDX_VIDEO_VA_BASE && va < QCDX_VIDEO_VA_END) {
        st = QcdxMapVideoVaCpu(a, root, va, rawBytes, &userCpu, &userMdl);
    } else if (va >= QCDX_SEGMENT_ADDRESS &&
               va - QCDX_SEGMENT_ADDRESS < a->Memory.Segment.Size &&
               rawBytes <= a->Memory.Segment.Size - (va - QCDX_SEGMENT_ADDRESS) &&
               a->Memory.Segment.Cpu) {
        userCpu = a->Memory.Segment.Cpu + (SIZE_T)(va - QCDX_SEGMENT_ADDRESS);
    } else if (va >= QCDX_SHARED_ADDRESS &&
               va - QCDX_SHARED_ADDRESS < a->Memory.Shared.Bytes &&
               rawBytes <= a->Memory.Shared.Bytes - (va - QCDX_SHARED_ADDRESS)) {
        st = QcdxMapSharedCpuEx(a, va, rawBytes, MmWriteCombined, &userCpu, &userMdl);
    } else {
        st = QcdxMapUserGpuVaForVideo(a, root, va, rawBytes, &userCpu, &userMdl, &contigPhys32);
    }
    (VOID)contigPhys32;
    if (!NT_SUCCESS(st)) {
        return st;
    }

    const uint8_t *rawBs = (const uint8_t *)userCpu;

    /* AV1 OBU synthesis path (vpufix16 FN_22c9c8 + FN_22b000 + FN_229e90 + Patch 22/24/25d) */
    if (sess->Codec == DX_VED_CODEC_AV1 &&
        picParams && picParamsLen >= sizeof(qcdx_dxva_picparams_av1_t) &&
        av1Tiles && av1NumTiles > 0u) {
        const qcdx_dxva_picparams_av1_t *curPic = (const qcdx_dxva_picparams_av1_t *)picParams;

        /* 1. Flush any deferred AV1 frame (vpufix16 FN_22c9c8) now that nextRefMap is known */
        if (sess->Av1DefValid) {
            sess->Av1DefValid = FALSE;
            uint8_t defRefresh = 0u;
            (void)QcdxAv1ComputeRefreshFlagsEx(&sess->Av1State, &sess->Av1DefPic,
                                               curPic->RefFrameMapTextureIndex, &defRefresh);
            if (defRefresh != 0u && sess->Av1DefRawBs && sess->Av1DefTiles &&
                sess->Av1DefNumTiles > 0u && sess->Av1DefRawBytes > 0u) {
                ULONGLONG defNeed = (ULONGLONG)sess->Av1DefRawBytes +
                                    ((ULONGLONG)sess->Av1DefNumTiles * 4ULL) + 4096ULL;
                if (defNeed < 0x10000ULL) defNeed = 0x10000ULL;
                if (defNeed <= 0x800000ULL) {
                    ULONG defAlloc = ((ULONG)defNeed + 255u) & ~255u;
                    if (NT_SUCCESS(IrisEnsureStagingBufEx(s, &sess->Av1DefStagingIn, defAlloc, TRUE)) &&
                        sess->Av1DefStagingIn.Cpu) {
                        uint8_t defShow = 0u, defDual = 0u;
                        ULONG defBytes = 0u;
                        __try {
                            defBytes = QcdxIrisAv1SynthFrameModePure(&sess->Av1State,
                                                                     &sess->Av1DefPic,
                                                                     defRefresh,
                                                                     2u, /* show_frame=0, showable=0 (DPB-only) */
                                                                     sess->Av1DefTiles,
                                                                     sess->Av1DefNumTiles,
                                                                     sess->Av1DefRawBs,
                                                                     sess->Av1DefRawBytes,
                                                                     sess->Av1DefStagingIn.Cpu,
                                                                     sess->Av1DefStagingIn.Bytes,
                                                                     &defShow, &defDual);
                        } __except (EXCEPTION_EXECUTE_HANDLER) {
                            defBytes = 0u;
                        }
                        if (defBytes > 0u) {
                            ULONG defPad = (defBytes + 255u) & ~255u;
                            if (defPad > sess->Av1DefStagingIn.Bytes) defPad = sess->Av1DefStagingIn.Bytes;
                            if (defPad > defBytes) {
                                RtlZeroMemory(sess->Av1DefStagingIn.Cpu + defBytes, defPad - defBytes);
                            }
                            KeMemoryBarrier();
                            sess->Av1DefInputDone = FALSE;
                            sess->Av1DefOutputDone = FALSE;
                            /* vpu35_4v.mbn consumes one PORT_RAW buffer (0-byte NO_OUTPUT FBD)
                             * for every mode=2 hidden AV1 frame; pair RAW(0xFE)+BIN(0xFE) so
                             * it never steals a visible frame's StagingOut buffer! */
                            BOOLEAN queuedRaw = FALSE;
                            if (sess->OutputStarted && IrisDmaValid(&sess->StagingOut[0])) {
                                queuedRaw = NT_SUCCESS(IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_RAW,
                                                                          IRIS_HFI_PORT_RAW,
                                                                          &sess->StagingOut[0], 0xFEu,
                                                                          0u, 0ULL));
                            }
                            if (NT_SUCCESS(IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_BIN,
                                                              IRIS_HFI_PORT_BITSTREAM,
                                                              &sess->Av1DefStagingIn, 0xFEu,
                                                              defBytes, sess->LastTimestamp))) {
                                ULONGLONG wStart = KeQueryInterruptTime();
                                ULONGLONG wEnd = wStart + 500000ULL; /* 50 ms cap */
                                while ((!(sess->Av1DefInputDone && (!queuedRaw || sess->Av1DefOutputDone))) &&
                                       KeQueryInterruptTime() < wEnd) {
                                    BOOLEAN dOk = FALSE;
                                    (VOID)IrisDrainMessages(s, sess->HfiSessionId, 0u, 0u, 0u, &dOk, sess);
                                    if (sess->SessionErrored) break;
                                    KeStallExecutionProcessor(10);
                                }
                            }
                        }
                    }
                }
            }
        }

        ULONGLONG av1Need = (ULONGLONG)rawBytes + ((ULONGLONG)av1NumTiles * 4ULL) + 4096ULL;
        if (av1Need < 0x10000ULL) av1Need = 0x10000ULL;
        if (av1Need > 0x800000ULL) { /* 8 MiB cap (vpufix16 Patch 24) */
            if (userMdl) {
                MmUnmapLockedPages(userCpu, userMdl);
                IoFreeMdl(userMdl);
            }
            return STATUS_BUFFER_OVERFLOW;
        }
        ULONG allocBytes = ((ULONG)av1Need + 255u) & ~255u;
        st = IrisEnsureStagingBufEx(s, stagingBuf, allocBytes, TRUE);
        if (!NT_SUCCESS(st) || !stagingBuf->Cpu) {
            if (userMdl) {
                MmUnmapLockedPages(userCpu, userMdl);
                IoFreeMdl(userMdl);
            }
            return NT_SUCCESS(st) ? STATUS_INSUFFICIENT_RESOURCES : st;
        }

        /* 2. Resolve current frame refreshFlags & mode (vpufix16 0x22d448..0x22d48c) */
        uint8_t refreshFlags = 0u;
        uint32_t synthMode = 0u;
        int gotSlot = QcdxAv1ComputeRefreshFlagsEx(&sess->Av1State, curPic, NULL, &refreshFlags);
        BOOLEAN shouldDefer = FALSE;
        if (!gotSlot) {
            /* All 8 reference slots currently referenced: decode visible output now (mode=1,
             * refreshFlags=0) and save frame to update evicted slot when next frame arrives. */
            refreshFlags = 0u;
            synthMode = 1u;
            shouldDefer = TRUE;
        } else {
            uint32_t sf = (curPic->format >> 2) & 1u;
            uint32_t ft = curPic->format & 3u;
            synthMode = (!sf && ft != 0u) ? 1u : 0u;
        }

        if (shouldDefer && rawBytes <= 0x800000u && av1NumTiles <= 4096u) {
            ULONG tileBytes = av1NumTiles * (ULONG)sizeof(qcdx_dxva_tile_av1_t);
            if (!sess->Av1DefTiles || sess->Av1DefTilesCap < av1NumTiles) {
                if (sess->Av1DefTiles) ExFreePoolWithTag(sess->Av1DefTiles, QCDX_TAG);
                sess->Av1DefTiles = ExAllocatePool2(POOL_FLAG_NON_PAGED, tileBytes, QCDX_TAG);
                sess->Av1DefTilesCap = sess->Av1DefTiles ? av1NumTiles : 0u;
            }
            if (!sess->Av1DefRawBs || sess->Av1DefRawCap < rawBytes) {
                if (sess->Av1DefRawBs) ExFreePoolWithTag(sess->Av1DefRawBs, QCDX_TAG);
                ULONG newCap = (rawBytes + 0xFFFFu) & ~0xFFFFu;
                if (newCap < rawBytes) newCap = rawBytes;
                sess->Av1DefRawBs = ExAllocatePool2(POOL_FLAG_NON_PAGED, newCap, QCDX_TAG);
                sess->Av1DefRawCap = sess->Av1DefRawBs ? newCap : 0u;
            }
            if (sess->Av1DefTiles && sess->Av1DefRawBs) {
                RtlCopyMemory(&sess->Av1DefPic, curPic, sizeof(sess->Av1DefPic));
                RtlCopyMemory(sess->Av1DefTiles, av1Tiles, tileBytes);
                RtlCopyMemory(sess->Av1DefRawBs, rawBs, rawBytes);
                sess->Av1DefNumTiles = av1NumTiles;
                sess->Av1DefRawBytes = rawBytes;
                sess->Av1DefValid = TRUE;
            }
        }

        uint8_t showFrame = 0u, dualFbd = 0u;
        ULONG finalBytes = 0u;
        NTSTATUS synthSt = STATUS_SUCCESS;
        __try {
            finalBytes = QcdxIrisAv1SynthFrameModePure(&sess->Av1State,
                                                       curPic,
                                                       refreshFlags,
                                                       synthMode,
                                                       (const qcdx_dxva_tile_av1_t *)av1Tiles,
                                                       av1NumTiles,
                                                       rawBs, rawBytes,
                                                       stagingBuf->Cpu, stagingBuf->Bytes,
                                                       &showFrame, &dualFbd);
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            synthSt = GetExceptionCode();
            finalBytes = 0u;
        }
        if (userMdl) {
            MmUnmapLockedPages(userCpu, userMdl);
            IoFreeMdl(userMdl);
        }
        if (sess->FramesSubmitted <= 1u || !NT_SUCCESS(synthSt) || finalBytes == 0u) {
            QcdxTraceRecord(a, 0xF8u, 8u, (av1NumTiles << 16) | (finalBytes & 0xFFFFu),
                            rawBytes, NT_SUCCESS(synthSt) ? (finalBytes ? STATUS_SUCCESS : STATUS_INVALID_PARAMETER) : synthSt);
        }
        if (!NT_SUCCESS(synthSt) || finalBytes == 0u) {
            return NT_SUCCESS(synthSt) ? STATUS_INVALID_PARAMETER : synthSt;
        }
        ULONG padEnd = (finalBytes + 255u) & ~255u;
        if (padEnd > stagingBuf->Bytes) padEnd = stagingBuf->Bytes;
        if (padEnd > finalBytes) {
            RtlZeroMemory(stagingBuf->Cpu + finalBytes, padEnd - finalBytes);
        }
        KeMemoryBarrier();
        *dmaPhysOut = stagingBuf->Phys;
        *bytesOut = finalBytes;
        if (outDualFbd) *outDualFbd = (dualFbd != 0u);
        return STATUS_SUCCESS;
    }

    uint8_t synthHdr[2048];
    ULONG synthLen = 0u;
    BOOLEAN rewriteHevc = FALSE;

    if (picParams && picParamsLen > 0u) {
        if (sess->Codec == DX_VED_CODEC_H264) {
            int hasSps = 0, hasPps = 0;
            QcdxIrisH264ScanHeadersPure(rawBs, rawBytes, &hasSps, &hasPps);
            if (!hasSps || !hasPps) {
                uint32_t ppsId = 0u;
                (void)QcdxIrisH264ParseSlicePpsIdPure(rawBs, rawBytes, &ppsId);
                synthLen = QcdxIrisH264SynthHeadersPure(picParams, picParamsLen,
                                                        qmatrix, qmatrixLen,
                                                        ppsId, synthHdr, sizeof(synthHdr));
            }
        } else if (sess->Codec == DX_VED_CODEC_HEVC_8BIT || sess->Codec == DX_VED_CODEC_HEVC_10BIT) {
            int hasVps = 0, hasSps = 0, hasPps = 0;
            QcdxIrisHevcScanHeadersPure(rawBs, rawBytes, &hasVps, &hasSps, &hasPps);
            if (!hasVps || !hasSps || !hasPps) {
                uint32_t ppsId = 0u;
                (void)QcdxIrisHevcParseSlicePpsIdPure(rawBs, rawBytes, &ppsId);
                synthLen = QcdxIrisHevcSynthHeadersPure(picParams, picParamsLen,
                                                        qmatrix, qmatrixLen,
                                                        ppsId, synthHdr, sizeof(synthHdr));
                if (synthLen > 0u && picParamsLen >= sizeof(qcdx_dxva_picparams_hevc_t)) {
                    const qcdx_dxva_picparams_hevc_t *hpp = (const qcdx_dxva_picparams_hevc_t *)picParams;
                    if (hpp->num_short_term_ref_pic_sets > 0u || hpp->num_long_term_ref_pics_sps > 0u) {
                        rewriteHevc = TRUE;
                    }
                }
            }
        }
    }

    ULONGLONG needEst = (ULONGLONG)synthLen + (ULONGLONG)rawBytes + (rewriteHevc ? 65536ULL : 0ULL) + 256ULL;
    if (needEst > IRIS_DMA_MDL_CHUNK_BYTES) {
        if (userMdl) {
            MmUnmapLockedPages(userCpu, userMdl);
            IoFreeMdl(userMdl);
        }
        return STATUS_BUFFER_OVERFLOW;
    }
    ULONG allocBytes = ((ULONG)needEst + 255u) & ~255u;
    st = IrisEnsureStagingBufEx(s, stagingBuf, allocBytes, TRUE);
    if (!NT_SUCCESS(st) || !stagingBuf->Cpu) {
        if (userMdl) {
            MmUnmapLockedPages(userCpu, userMdl);
            IoFreeMdl(userMdl);
        }
        return st;
    }

    ULONG finalBytes = 0u;
    if (synthLen > 0u) {
        RtlCopyMemory(stagingBuf->Cpu, synthHdr, synthLen);
        finalBytes = synthLen;
    }
    if (rewriteHevc) {
        ULONG rwLen = QcdxIrisHevcRewriteSlicesPure(picParams, picParamsLen,
                                                    rawBs, rawBytes,
                                                    stagingBuf->Cpu + finalBytes,
                                                    stagingBuf->Bytes - finalBytes);
        if (rwLen > 0u) {
            finalBytes += rwLen;
        } else {
            RtlCopyMemory(stagingBuf->Cpu + finalBytes, rawBs, rawBytes);
            finalBytes += rawBytes;
        }
    } else {
        RtlCopyMemory(stagingBuf->Cpu + finalBytes, rawBs, rawBytes);
        finalBytes += rawBytes;
    }

    ULONG padEnd = (finalBytes + 255u) & ~255u;
    if (padEnd > stagingBuf->Bytes) padEnd = stagingBuf->Bytes;
    if (padEnd > finalBytes) {
        RtlZeroMemory(stagingBuf->Cpu + finalBytes, padEnd - finalBytes);
    }
    KeMemoryBarrier();

    if (userMdl) {
        MmUnmapLockedPages(userCpu, userMdl);
        IoFreeMdl(userMdl);
    }
    *dmaPhysOut = stagingBuf->Phys;
    *bytesOut = finalBytes;
    return STATUS_SUCCESS;
}

static NTSTATUS IrisExecuteFrameSubmit(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s,
                                       IRIS_SESSION *sess, ULONGLONG root,
                                       const dx_ved_buf_desc_t *inDesc,
                                       const dx_ved_buf_desc_t *outDesc,
                                       ULONG inBytesHint, ULONG outBytesHint,
                                       BOOLEAN isEncode,
                                       const UCHAR *picParams, ULONG picParamsLen,
                                       const UCHAR *qmatrix, ULONG qmatrixLen,
                                       const UCHAR *av1Tiles, ULONG av1NumTiles,
                                       ULONG chromaDelta,
                                       IRIS_ASYNC_CTX *asyncCtx) {
    if (!sess || !sess->Active) return STATUS_INVALID_HANDLE;
    if (sess->SessionErrored) return STATUS_UNSUCCESSFUL;
    if (!sess->InputStarted && !sess->Started) {
        NTSTATUS st = IrisConfigureAndStartSession(a, s, sess);
        if (!NT_SUCCESS(st)) {
            QcdxTraceRecord(a, 0xF8u, 0u, s->LastMsgType, s->LastMsgFlags, st);
            return st;
        }
    }

    ULONG curOutAllocBytes = 0u;
    if (!isEncode) {
        sess->CurChromaDelta = chromaDelta;
        BOOLEAN outIsUbwc = FALSE;
        ULONG outPitch = 0u, outYScan = 0u, outAllocBytes = 0u, outDbg0 = 0u, outDbg1 = 0u;
        ULONGLONG outVa = outDesc->gpuVa + (ULONGLONG)outDesc->offset;
        if (QcdxQueryVideoAllocLayout(a, outVa, &outIsUbwc, &outPitch,
                                      &outYScan, &outAllocBytes, &outDbg0, &outDbg1)) {
            sess->OutIsUbwc = outIsUbwc;
            sess->OutAllocPitch = outPitch;
            sess->OutAllocYScanlines = outYScan;
            curOutAllocBytes = outAllocBytes;
            if (outAllocBytes > outBytesHint && outAllocBytes <= IRIS_MAX_DMA_ALLOC_BYTES) {
                outBytesHint = outAllocBytes;
            }
            if (!sess->OutputStarted) {
                QcdxTraceRecord(a, 0xF8u, 7u, outDbg0, outDbg1,
                                (NTSTATUS)((outIsUbwc ? 0x80000000u : 0u) | (outAllocBytes & 0x7FFFFFFFu)));
            }
        }
    }

    ULONG estOut = (sess->OutFrameBytes > outBytesHint) ? sess->OutFrameBytes : outBytesHint;
    ULONG maxPipe = (!isEncode && sess->OutputStarted && asyncCtx && asyncCtx->Job)
                    ? IrisMaxPipeDepth(s, estOut)
                    : 1u;

    /* Steady-state 4-deep (or 3-deep for 8K) async HFI decode pipeline */
    if (maxPipe > 1u) {
        /* Preserve strict per-node WDDM FIFO fence ordering across concurrent sessions */
        for (ULONG si = 0u; si < IRIS_MAX_SESSIONS; si++) {
            IRIS_SESSION *other = &s->Sessions[si];
            if (other != sess && other->Active && other->PipeCount > 0u) {
                IrisDrainSessionPipeLocked(a, s, other, 0u, asyncCtx);
            }
        }
        if ((sess->PipeHasDualFbd || (sess->Codec == DX_VED_CODEC_AV1 && sess->Av1DefValid)) && sess->PipeCount > 0u) {
            /* Drain in-flight pipe before pairing deferred mode=2 RAW(0xFE)+BIN(0xFE) or after a dual-FBD slot */
            IrisDrainSessionPipeLocked(a, s, sess, 0u, asyncCtx);
        } else if (sess->PipeCount >= maxPipe) {
            IrisDrainSessionPipeLocked(a, s, sess, maxPipe - 1u, asyncCtx);
        }
        ULONG slotIdx = sess->PipeTail % IRIS_PIPE_DEPTH;
        ULONGLONG inPhys = 0ULL, outPhys = 0ULL;
        ULONG inBytes = 0u, outBytes = 0u;
        BOOLEAN dualFbd = FALSE;
        ULONGLONG t0 = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;

        NTSTATUS st = IrisStageDecodeBitstream(a, s, root, sess, inDesc, inBytesHint,
                                               picParams, picParamsLen, qmatrix, qmatrixLen,
                                               av1Tiles, av1NumTiles,
                                               &sess->StagingIn[slotIdx], &inPhys, &inBytes, &dualFbd);
        if (!NT_SUCCESS(st)) {
            QcdxTraceRecord(a, 0xF8u, 2u, (ULONG)inDesc->gpuVa, inBytesHint, st);
            return st;
        }
        if (dualFbd && sess->PipeCount > 0u) {
            /* Keep PORT_RAW FIFO exclusive for dual-FBD (FBD #1 empty + FBD #2 visible) */
            IrisDrainSessionPipeLocked(a, s, sess, 0u, asyncCtx);
        }
        ULONGLONG t1 = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;

        ULONGLONG outVa = outDesc->gpuVa + (ULONGLONG)outDesc->offset;
        ULONG hfiRawNeed = sess->OutFrameBytes ? sess->OutFrameBytes : outBytesHint;
        if (outBytesHint > hfiRawNeed && outBytesHint <= IRIS_MAX_DMA_ALLOC_BYTES) hfiRawNeed = outBytesHint;
        if (!outDesc->gpuVa || outVa < outDesc->gpuVa || !hfiRawNeed || hfiRawNeed > IRIS_MAX_DMA_ALLOC_BYTES) {
            QcdxTraceRecord(a, 0xF8u, 3u, (ULONG)outDesc->gpuVa, hfiRawNeed, STATUS_INVALID_PARAMETER);
            return STATUS_INVALID_PARAMETER;
        }
        BOOLEAN useDirect = FALSE;
        ULONG directIova = 0u, directBytes = 0u;
        if (!dualFbd && IrisTryMapDirectOutLocked(a, s, sess, slotIdx, root, outVa,
                                                  chromaDelta, curOutAllocBytes,
                                                  &directIova, &directBytes)) {
            useDirect = TRUE;
            outPhys = (ULONGLONG)directIova;
            outBytes = directBytes;
        } else {
            st = IrisEnsureStagingBufEx(s, &sess->StagingOut[slotIdx], hfiRawNeed, TRUE);
            if (!NT_SUCCESS(st)) {
                QcdxTraceRecord(a, 0xF8u, 3u, (ULONG)outDesc->gpuVa, hfiRawNeed, st);
                return st;
            }
            IrisDmaZeroHead(&sess->StagingOut[slotIdx], 16u);
            KeMemoryBarrier();
            outPhys = sess->StagingOut[slotIdx].Phys;
            outBytes = hfiRawNeed;
        }
        ULONGLONG t2 = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;

        ULONG inBufTotal = (inBytes + 255u) & ~255u;
        if (sess->StagingIn[slotIdx].Bytes < inBufTotal) inBufTotal = sess->StagingIn[slotIdx].Bytes;

        UCHAR cmdBuf[256];
        RtlZeroMemory(cmdBuf, sizeof(cmdBuf));
        IRIS_HFI_HEADER *hdr = (IRIS_HFI_HEADER *)cmdBuf;
        hdr->Size = sizeof(IRIS_HFI_HEADER);
        hdr->SessionId = sess->HfiSessionId;
        hdr->HeaderId = s->HeaderId++;

        IRIS_HFI_BUFFER hfiOut;
        RtlZeroMemory(&hfiOut, sizeof(hfiOut));
        hfiOut.Type = IRIS_HFI_BUF_RAW;
        hfiOut.Index = slotIdx;
        hfiOut.BaseAddress = outPhys;
        hfiOut.BufferSize = outBytes;
        hfiOut.Flags = IRIS_HFI_BUF_FLAG_CB_NON_SECURE;

        IRIS_HFI_BUFFER hfiIn;
        RtlZeroMemory(&hfiIn, sizeof(hfiIn));
        hfiIn.Type = IRIS_HFI_BUF_BIN;
        hfiIn.Index = slotIdx;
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

        IRIS_PIPE_SLOT *ps = &sess->Pipe[slotIdx];
        RtlZeroMemory(ps, sizeof(*ps));
        ps->InUse = TRUE;
        ps->SkipFirstEmptyFbd = dualFbd;
        ps->DualFbdFrame = dualFbd;
        ps->DirectOut = useDirect;
        ps->DirectIova = directIova;
        ps->DirectBytes = directBytes;
        if (dualFbd) sess->PipeHasDualFbd = TRUE;
        ps->InBytes = inBytes;
        ps->OutBytes = outBytes;
        ps->ChromaDelta = chromaDelta;
        ps->OutVa = outVa;
        ps->OutRoot = root;
        ps->SubmitQpc = t2;
        ps->UsIn = IrisQpcDeltaUs(a, t0, t1);
        ps->UsMap = IrisQpcDeltaUs(a, t1, t2);
        ps->Job = asyncCtx->Job;

        st = IrisQueueWrite(s, hdr, hdr->Size);
        if (!NT_SUCCESS(st)) {
            if (useDirect && directIova && directBytes) {
                IrisVcmUnmapPagesLocked(s, directIova, directBytes);
            }
            RtlZeroMemory(ps, sizeof(*ps));
            return st;
        }
        sess->PipeTail = (sess->PipeTail + 1u) % IRIS_PIPE_DEPTH;
        sess->PipeCount++;
        sess->FramesSubmitted++;
        asyncCtx->Deferred = TRUE;

        /* Opportunistically drain any already-finished older frames without blocking */
        {
            BOOLEAN dummyOk = FALSE;
            (VOID)IrisDrainMessages(s, sess->HfiSessionId, 0u, 0u, 0u, &dummyOk, sess);
            (VOID)IrisCollectReadySlotsLocked(a, s, sess, asyncCtx);
        }
        return STATUS_SUCCESS;
    }

    /* Multi-slot non-colliding HFI Gen2 encode pipeline (STAGE_2 lookahead safe):
     * Each in-flight frame uses its own StagingIn[slotIdx]/StagingOut[slotIdx] (Index=0..3)
     * so VPU35 never sees duplicate buffer attachment (vbuffer.c:770). Frames buffered by
     * STAGE_2 complete cleanly on the next submission, GET_NEXT_EVT poll, or HFI_CMD_DRAIN. */
    if (isEncode) {
        ULONGLONG t0 = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;
        BOOLEAN dummyOk = FALSE;
        (VOID)IrisDrainMessages(s, sess->HfiSessionId, 0u, 0u, 0u, &dummyOk, sess);
        (VOID)IrisCollectEncodeSlotsLocked(a, s, sess);

        /* Pick a free slot; if all slots are in-flight, poll with adaptive HiResTimer up to 500 ms */
        ULONG slotIdx = IRIS_ENC_PIPE_DEPTH;
        ULONGLONG slotWaitEnd = KeQueryInterruptTime() + 5000000ULL;
        ULONG slotWaitIters = 0u;
        for (;;) {
            for (ULONG i = 0u; i < IRIS_ENC_PIPE_DEPTH; i++) {
                ULONG cand = (sess->EncNextSlot + i) % IRIS_ENC_PIPE_DEPTH;
                if (!sess->EncPipe[cand].InUse) {
                    slotIdx = cand;
                    break;
                }
            }
            if (slotIdx < IRIS_ENC_PIPE_DEPTH || sess->SessionErrored) break;
            (VOID)IrisDrainMessages(s, sess->HfiSessionId, 0u, 0u, 0u, &dummyOk, sess);
            (VOID)IrisCollectEncodeSlotsLocked(a, s, sess);
            if (KeQueryInterruptTime() >= slotWaitEnd) break;
            ULONG waitUs = QcdxIrisComputePollDelayUsPure(s->CurrentPllMhz, slotWaitIters, NULL);
            if (slotWaitIters < 16u) slotWaitIters++;
            IrisWaitHiResUs(s, waitUs);
        }
        if (sess->SessionErrored) return STATUS_UNSUCCESSFUL;
        if (slotIdx >= IRIS_ENC_PIPE_DEPTH) {
            QcdxTraceRecord(a, 0xF8u, 4u, sess->EncPipeCount, sess->FramesCompleted, STATUS_IO_TIMEOUT);
            return STATUS_IO_TIMEOUT;
        }

        ULONGLONG encInVa = inDesc->gpuVa + (ULONGLONG)inDesc->offset;
        ULONG dstStride = sess->EncInStrideY;
        ULONG dstScanY = sess->EncInScanlineY;
        ULONG dstYBytes = sess->EncInYBytes;
        ULONG dstFrameBytes = sess->EncInFrameBytes;
        BOOLEAN is10Bit = (sess->PixelFormat == DX_VED_FMT_P010) || (sess->Codec == DX_VED_CODEC_HEVC_10BIT);
        ULONG w = sess->Width ? sess->Width : 1280u;
        ULONG h = sess->Height ? sess->Height : 720u;
        ULONG rowBytes = is10Bit ? (w * 2u) : w;
        BOOLEAN usedDirectIn = FALSE;
        ULONG directInIova = 0u, directInBytes = 0u;
        NTSTATUS st = STATUS_SUCCESS;
        if (!inDesc->gpuVa || encInVa < inDesc->gpuVa || !dstStride || !dstScanY || !dstFrameBytes ||
            dstFrameBytes > IRIS_MAX_DMA_ALLOC_BYTES) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            BOOLEAN inIsUbwc = FALSE;
            ULONG srcPitch = 0u, srcYScan = 0u, srcAllocBytes = 0u, dbg0 = 0u, dbg1 = 0u;
            (VOID)QcdxQueryVideoAllocLayout(a, encInVa, &inIsUbwc, &srcPitch, &srcYScan,
                                            &srcAllocBytes, &dbg0, &dbg1);
            if (srcPitch < rowBytes || srcPitch > rowBytes * 4u) {
                srcPitch = dstStride;
            }
            ULONG srcUvOff = chromaDelta ? chromaDelta
                                         : (srcYScan >= h ? (srcPitch * srcYScan) : (srcPitch * h));

            /* Fast path: DirectIn VCM zero-copy (maps user D3D11 NV12/P010 pages into CB81).
             * Keep StagingIn when ActiveBFrames > 0 so reordered B-frame inputs remain safe
             * even if UMD recycles input textures on output completion. */
            if (!inIsUbwc && sess->ActiveBFrames == 0u &&
                IrisTryMapDirectInLocked(a, s, sess, slotIdx, root, encInVa,
                                         srcPitch, srcUvOff, srcAllocBytes,
                                         &directInIova, &directInBytes)) {
                usedDirectIn = TRUE;
                KeMemoryBarrier();
            } else {
                st = IrisEnsureStagingBufEx(s, &sess->StagingIn[slotIdx], (dstFrameBytes + 255u) & ~255u, FALSE);
                if (NT_SUCCESS(st)) {
                    if (srcPitch == dstStride) {
                        ULONG yCopy = dstStride * h;
                        ULONG uvCopy = dstStride * ((h + 1u) / 2u);
                        if (srcAllocBytes != 0u && yCopy > srcAllocBytes) yCopy = srcAllocBytes;
                        if (srcAllocBytes != 0u && srcUvOff < srcAllocBytes && uvCopy > srcAllocBytes - srcUvOff) {
                            uvCopy = srcAllocBytes - srcUvOff;
                        }
                        st = IrisCopyVideoVaToDmaBufAtOffset(a, root, encInVa, &sess->StagingIn[slotIdx], 0u, yCopy);
                        if (NT_SUCCESS(st) && uvCopy > 0u) {
                            st = IrisCopyVideoVaToDmaBufAtOffset(a, root, encInVa + (ULONGLONG)srcUvOff,
                                                                 &sess->StagingIn[slotIdx], dstYBytes, uvCopy);
                        }
                    } else {
                        for (ULONG r = 0u; r < h && NT_SUCCESS(st); r++) {
                            st = IrisCopyVideoVaToDmaBufAtOffset(a, root,
                                                                 encInVa + (ULONGLONG)r * (ULONGLONG)srcPitch,
                                                                 &sess->StagingIn[slotIdx], r * dstStride, rowBytes);
                        }
                        ULONG uvH = (h + 1u) / 2u;
                        for (ULONG r = 0u; r < uvH && NT_SUCCESS(st); r++) {
                            st = IrisCopyVideoVaToDmaBufAtOffset(a, root,
                                                                 encInVa + (ULONGLONG)srcUvOff + (ULONGLONG)r * (ULONGLONG)srcPitch,
                                                                 &sess->StagingIn[slotIdx], dstYBytes + r * dstStride, rowBytes);
                        }
                    }
                    if (NT_SUCCESS(st)) {
                        KeMemoryBarrier();
                    }
                }
            }
        }
        if (!NT_SUCCESS(st)) {
            QcdxTraceRecord(a, 0xF8u, 2u, (ULONG)inDesc->gpuVa, inBytesHint, st);
            return st;
        }
        ULONGLONG t1 = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;

        ULONGLONG outVa = outDesc->gpuVa + (ULONGLONG)outDesc->offset;
        ULONG outBytes = outDesc->size ? outDesc->size : outBytesHint;
        if (outBytesHint > outBytes && outBytesHint <= IRIS_MAX_DMA_ALLOC_BYTES) outBytes = outBytesHint;
        if (!outDesc->gpuVa || outVa < outDesc->gpuVa || !outBytes || outBytes > IRIS_MAX_DMA_ALLOC_BYTES) {
            if (usedDirectIn) IrisVcmUnmapPagesLocked(s, directInIova, directInBytes);
            QcdxTraceRecord(a, 0xF8u, 3u, (ULONG)outDesc->gpuVa, outBytesHint, STATUS_INVALID_PARAMETER);
            return STATUS_INVALID_PARAMETER;
        }
        ULONG stageOutBytes = (outBytes < 0x200000u) ? 0x200000u : outBytes;
        st = IrisEnsureStagingBufEx(s, &sess->StagingOut[slotIdx], stageOutBytes, TRUE);
        if (!NT_SUCCESS(st)) {
            if (usedDirectIn) IrisVcmUnmapPagesLocked(s, directInIova, directInBytes);
            QcdxTraceRecord(a, 0xF8u, 3u, (ULONG)outDesc->gpuVa, stageOutBytes, st);
            return st;
        }
        IrisDmaZeroHead(&sess->StagingOut[slotIdx], 16u);
        KeMemoryBarrier();
        ULONGLONG t2 = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;

        if (sess->ForceIdr && sess->FramesSubmitted > 0u) {
            ULONG syncReq = 2u; /* HFI_SYNC_FRAME_REQUEST_WITH_PREFIX_SEQ_HDR */
            (VOID)IrisSendPropPkt(s, sess, IRIS_HFI_PROP_REQUEST_SYNC_FRAME,
                                  IRIS_HFI_PAYLOAD_U32_ENUM, IRIS_HFI_PORT_RAW,
                                  &syncReq, sizeof(syncReq));
        }
        sess->ForceIdr = FALSE;
        sess->LastHfiPicType = 0u;
        sess->OutputBufDone = FALSE;
        sess->InputBufDone = FALSE;
        sess->FramesSubmitted++;

        IRIS_ENC_SLOT *es = &sess->EncPipe[slotIdx];
        RtlZeroMemory(es, sizeof(*es));
        es->InUse = TRUE;
        es->DirectIn = usedDirectIn;
        es->DirectInIova = directInIova;
        es->DirectInBytes = directInBytes;
        es->OutBytes = outBytes;
        es->OutVa = outVa;
        es->OutRoot = root;
        es->OutBfr = outDesc->gpuVa;
        es->InBfr = encInVa;
        es->Timestamp = sess->LastTimestamp;
        es->InputCookie = sess->LastInputCookie;
        if (sess->ActiveBFrames > 0u) {
            ULONG cPos = sess->EncCookiePos % IRIS_ENC_REORDER_RING;
            sess->EncCookieTs[cPos] = es->Timestamp;
            sess->EncCookieVal[cPos] = es->InputCookie;
            sess->EncCookiePos = (cPos + 1u) % IRIS_ENC_REORDER_RING;
            if (sess->EncDtsCount < IRIS_ENC_REORDER_RING) {
                ULONG dPos = (sess->EncDtsHead + sess->EncDtsCount) % IRIS_ENC_REORDER_RING;
                sess->EncDtsRing[dPos] = es->Timestamp;
                sess->EncDtsCount++;
            }
        }
        sess->EncPipeCount++;
        sess->EncNextSlot = (slotIdx + 1u) % IRIS_ENC_PIPE_DEPTH;

        /* Match Linux mainline iris_hfi_gen2_session_queue_buffer: separate HFI headers
         * for PORT_BITSTREAM (output) and PORT_RAW (input). */
        IRIS_DMA_BUF directInDesc;
        const IRIS_DMA_BUF *inQueueBuf = &sess->StagingIn[slotIdx];
        if (usedDirectIn) {
            RtlZeroMemory(&directInDesc, sizeof(directInDesc));
            directInDesc.Phys = (ULONGLONG)directInIova;
            directInDesc.Bytes = directInBytes;
            inQueueBuf = &directInDesc;
        }
        st = IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_BIN, IRIS_HFI_PORT_BITSTREAM,
                                &sess->StagingOut[slotIdx], slotIdx, 0u, 0ULL);
        if (NT_SUCCESS(st)) {
            st = IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_RAW, IRIS_HFI_PORT_RAW,
                                    inQueueBuf, slotIdx, dstFrameBytes, es->Timestamp);
        }
        if (!NT_SUCCESS(st)) {
            if (usedDirectIn) IrisVcmUnmapPagesLocked(s, directInIova, directInBytes);
            RtlZeroMemory(es, sizeof(*es));
            if (sess->EncPipeCount > 0u) sess->EncPipeCount--;
            return st;
        }

        /* STAGE_1 (hfiRc == 1, CBR_CFR) has ZERO firmware lookahead -> every frame (including Frame 0)
         * completes immediately in HW! Wait synchronously right here so DX_VED_EVT_FRAME_DONE is queued
         * BEFORE the WDDM submit fence returns and qcvidencarm64xum wakes up with 0-frame pipeline lag
         * (saving a full 8.33 ms @ 120fps / 16.67 ms @ 60fps in Sunshine/Moonlight).
         * STAGE_2 (VBR/CQP) holds 1 + ActiveBFrames frames in FW lookahead before emitting Frame 0. */
        BOOLEAN gotOut = FALSE;
        ULONG minLookahead = (sess->AppliedHfiRc == 1u) ? 0u : (1u + sess->ActiveBFrames);
        if (sess->EncPipeCount <= minLookahead) {
            (VOID)IrisDrainMessages(s, sess->HfiSessionId, 0u, 0u, 0u, &gotOut, sess);
        } else if (sess->AppliedHfiRc == 1u) {
            /* STAGE_1 (CBR_CFR): wait until BOTH PORT_BITSTREAM (OutputDone) and PORT_RAW
             * (InputDone when DirectIn) have arrived for this slot (up to 100 ms). Waiting on
             * a single IRIS_HFI_CMD_BUFFER packet returns early whenever PORT_RAW arrives before
             * PORT_BITSTREAM, leaving OutputDone=FALSE and stalling GET_NEXT_EVT for 15..124 ms. */
            ULONGLONG doneEnd = KeQueryInterruptTime() + 1000000ULL; /* 100 ms max */
            while (!sess->SessionErrored &&
                   (!es->OutputDone || (es->DirectIn && !es->InputDone)) &&
                   KeQueryInterruptTime() < doneEnd) {
                BOOLEAN dOk = FALSE;
                (VOID)IrisDrainMessages(s, sess->HfiSessionId, 0u, 0u, 0u, &dOk, sess);
                if (!es->OutputDone || (es->DirectIn && !es->InputDone)) {
                    IrisWaitHiResUs(s, 100u);
                }
            }
            if (!sess->SessionErrored && (!es->OutputDone || (es->DirectIn && !es->InputDone))) {
                s->EncWaitTimeoutCount++;
                QcdxTraceRecord(a, 0xF8u, 0xEEu,
                                (slotIdx << 24) | ((es->OutputDone ? 1u : 0u) << 16) |
                                ((es->InputDone ? 1u : 0u) << 8) | (es->DirectIn ? 1u : 0u),
                                sess->FramesSubmitted, STATUS_IO_TIMEOUT);
            }
        } else {
            (VOID)IrisDrainMessages(s, sess->HfiSessionId, IRIS_HFI_CMD_BUFFER, 0u, 100u, &gotOut, sess);
        }
        (VOID)IrisCollectEncodeSlotsLocked(a, s, sess);
        if (sess->SessionErrored) {
            return STATUS_UNSUCCESSFUL;
        }

        ULONGLONG t3 = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;
        if (sess->FramesSubmitted <= 3u || (sess->FramesSubmitted % 30u) == 0u) {
            ULONG usIn  = IrisQpcDeltaUs(a, t0, t1);
            ULONG usMap = IrisQpcDeltaUs(a, t1, t2);
            ULONG usHfi = IrisQpcDeltaUs(a, t2, t3);
            QcdxTraceRecord(a, 0xFAu,
                            ((usIn & 0xFFFFu) << 16) | (usMap & 0xFFFFu),
                            ((usHfi & 0xFFFFu) << 16) | (sess->EncPipeCount & 0xFFFFu),
                            (usedDirectIn ? 0x80000000u : 0u) | ((s->CurrentPllMhz & 0x7FFFu) << 16) |
                            (sess->FramesSubmitted & 0xFFFFu),
                            STATUS_SUCCESS);
            QcdxTraceRecord(a, 0xF8u, 4u, (slotIdx << 24) | (dstFrameBytes & 0xFFFFFFu),
                            sess->LastOutFilledLen,
                            (NTSTATUS)((sess->FramesCompleted << 16) | (sess->EncPipeCount & 0xFFFFu)));
        }
        return STATUS_SUCCESS;
    }

    /* Synchronous path (Frame 0 PSC or 1-deep decode fallback): drain any in-flight frames first */
    if (sess->PipeCount > 0u) {
        IrisDrainSessionPipeLocked(a, s, sess, 0u, asyncCtx);
    }

    ULONGLONG inPhys = 0ULL, outPhys = 0ULL;
    ULONG inBytes = 0u, outBytes = 0u;
    BOOLEAN dualFbd = FALSE;
    NTSTATUS st = STATUS_SUCCESS;
    ULONGLONG t0 = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;

    if (!isEncode) {
        st = IrisStageDecodeBitstream(a, s, root, sess, inDesc, inBytesHint,
                                      picParams, picParamsLen, qmatrix, qmatrixLen,
                                      av1Tiles, av1NumTiles,
                                      &sess->StagingIn[0], &inPhys, &inBytes, &dualFbd);
    } else {
        /* Stage linear NV12/P010 user D3D11 surface into 128B/256B x 32-row aligned StagingIn[0] */
        ULONGLONG encInVa = inDesc->gpuVa + (ULONGLONG)inDesc->offset;
        ULONG dstStride = sess->EncInStrideY;
        ULONG dstScanY = sess->EncInScanlineY;
        ULONG dstYBytes = sess->EncInYBytes;
        ULONG dstFrameBytes = sess->EncInFrameBytes;
        BOOLEAN is10Bit = (sess->PixelFormat == DX_VED_FMT_P010) || (sess->Codec == DX_VED_CODEC_HEVC_10BIT);
        ULONG w = sess->Width ? sess->Width : 1280u;
        ULONG h = sess->Height ? sess->Height : 720u;
        ULONG rowBytes = is10Bit ? (w * 2u) : w;
        if (!inDesc->gpuVa || encInVa < inDesc->gpuVa || !dstStride || !dstScanY || !dstFrameBytes ||
            dstFrameBytes > IRIS_MAX_DMA_ALLOC_BYTES) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            st = IrisEnsureStagingBufEx(s, &sess->StagingIn[0], (dstFrameBytes + 255u) & ~255u, FALSE);
            if (NT_SUCCESS(st)) {
                BOOLEAN inIsUbwc = FALSE;
                ULONG srcPitch = 0u, srcYScan = 0u, srcAllocBytes = 0u, dbg0 = 0u, dbg1 = 0u;
                (VOID)QcdxQueryVideoAllocLayout(a, encInVa, &inIsUbwc, &srcPitch, &srcYScan,
                                                &srcAllocBytes, &dbg0, &dbg1);
                /* Guard against Adreno subresources[0].pitchBytes carrying Y-plane byte size
                 * (e.g. 0x1FE000 = 1920*1088) instead of row stride. */
                if (srcPitch < rowBytes || srcPitch > rowBytes * 4u) {
                    srcPitch = dstStride;
                }
                ULONG srcUvOff = chromaDelta ? chromaDelta
                                             : (srcYScan >= h ? (srcPitch * srcYScan) : (srcPitch * h));
                if (srcPitch == dstStride) {
                    /* Fast 2-plane bulk copy (e.g. 1920x1080 NV12 -> 1920x1088 aligned StagingIn[0]) */
                    ULONG yCopy = dstStride * h;
                    ULONG uvCopy = dstStride * ((h + 1u) / 2u);
                    if (srcAllocBytes != 0u && yCopy > srcAllocBytes) yCopy = srcAllocBytes;
                    if (srcAllocBytes != 0u && srcUvOff < srcAllocBytes && uvCopy > srcAllocBytes - srcUvOff) {
                        uvCopy = srcAllocBytes - srcUvOff;
                    }
                    st = IrisCopyVideoVaToDmaBufAtOffset(a, root, encInVa, &sess->StagingIn[0], 0u, yCopy);
                    if (NT_SUCCESS(st) && uvCopy > 0u) {
                        st = IrisCopyVideoVaToDmaBufAtOffset(a, root, encInVa + (ULONGLONG)srcUvOff,
                                                             &sess->StagingIn[0], dstYBytes, uvCopy);
                    }
                } else {
                    /* General row-by-row repack for arbitrary D3D11 input pitch */
                    for (ULONG r = 0u; r < h && NT_SUCCESS(st); r++) {
                        st = IrisCopyVideoVaToDmaBufAtOffset(a, root,
                                                             encInVa + (ULONGLONG)r * (ULONGLONG)srcPitch,
                                                             &sess->StagingIn[0], r * dstStride, rowBytes);
                    }
                    ULONG uvH = (h + 1u) / 2u;
                    for (ULONG r = 0u; r < uvH && NT_SUCCESS(st); r++) {
                        st = IrisCopyVideoVaToDmaBufAtOffset(a, root,
                                                             encInVa + (ULONGLONG)srcUvOff + (ULONGLONG)r * (ULONGLONG)srcPitch,
                                                             &sess->StagingIn[0], dstYBytes + r * dstStride, rowBytes);
                    }
                }
                if (NT_SUCCESS(st)) {
                    KeMemoryBarrier();
                    inPhys = sess->StagingIn[0].Phys;
                    inBytes = dstFrameBytes;
                }
            }
        }
    }
    if (!NT_SUCCESS(st)) {
        QcdxTraceRecord(a, 0xF8u, 2u, (ULONG)inDesc->gpuVa, inBytesHint, st);
        return st;
    }
    ULONGLONG t1 = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;

    ULONGLONG outVa = outDesc->gpuVa + (ULONGLONG)outDesc->offset;
    outBytes = outDesc->size ? outDesc->size : outBytesHint;
    if (outBytesHint > outBytes && outBytesHint <= IRIS_MAX_DMA_ALLOC_BYTES) outBytes = outBytesHint;
    if (!outDesc->gpuVa || outVa < outDesc->gpuVa || !outBytes || outBytes > IRIS_MAX_DMA_ALLOC_BYTES) {
        QcdxTraceRecord(a, 0xF8u, 3u, (ULONG)outDesc->gpuVa, outBytesHint, STATUS_INVALID_PARAMETER);
        return STATUS_INVALID_PARAMETER;
    }
    ULONG stageOutBytes = (isEncode && outBytes < 0x200000u) ? 0x200000u : outBytes;
    st = IrisEnsureStagingBufEx(s, &sess->StagingOut[0], stageOutBytes, TRUE);
    if (!NT_SUCCESS(st)) {
        QcdxTraceRecord(a, 0xF8u, 3u, (ULONG)outDesc->gpuVa, stageOutBytes, st);
        return st;
    }
    IrisDmaZeroHead(&sess->StagingOut[0], 16u);
    KeMemoryBarrier();
    outPhys = sess->StagingOut[0].Phys;
    ULONGLONG t2 = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;

    sess->LastOutFilledLen = 0u;
    sess->LastOutFilledOffset = 0u;
    sess->InputBufDone = FALSE;
    sess->OutputBufDone = FALSE;
    sess->NoOutputFlag = FALSE;
    sess->PscPending = FALSE;
    sess->FramesSubmitted++;

    if (!isEncode) {
        ULONG inBufTotal = (inBytes + 255u) & ~255u;
        if (sess->StagingIn[0].Bytes < inBufTotal) inBufTotal = sess->StagingIn[0].Bytes;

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
                                       0u, 200u, &pscOk, sess);
                if (NT_SUCCESS(st) || sess->PscPending) {
                    st = IrisStartDecodeOutputPort(a, s, sess);
                }
                if (NT_SUCCESS(st) && sess->OutputStarted) {
                    ULONG hfiRawBytes = sess->OutFrameBytes ? sess->OutFrameBytes : outBytes;
                    if (outBytes > hfiRawBytes && outBytes <= IRIS_MAX_DMA_ALLOC_BYTES) {
                        hfiRawBytes = outBytes;
                    }
                    if (hfiRawBytes > sess->StagingOut[0].Bytes) {
                        st = IrisEnsureStagingBufEx(s, &sess->StagingOut[0], hfiRawBytes, TRUE);
                        if (NT_SUCCESS(st)) {
                            outPhys = sess->StagingOut[0].Phys;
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
                                                   0u, 200u, &ok, sess);
                        }
                    }
                }
            }
        } else {
            ULONG hfiRawBytes = sess->OutFrameBytes ? sess->OutFrameBytes : outBytes;
            if (outBytes > hfiRawBytes && outBytes <= IRIS_MAX_DMA_ALLOC_BYTES) {
                hfiRawBytes = outBytes;
            }
            if (hfiRawBytes > sess->StagingOut[0].Bytes) {
                st = IrisEnsureStagingBufEx(s, &sess->StagingOut[0], hfiRawBytes, TRUE);
                if (NT_SUCCESS(st)) {
                    outPhys = sess->StagingOut[0].Phys;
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
                                           0u, 200u, &ok, sess);
                    if (NT_SUCCESS(st) && dualFbd && sess->OutputBufDone && sess->LastOutFilledLen == 0u) {
                        /* Synchronous Patch 25d: re-queue StagingOut[0] for FBD #2 */
                        sess->OutputBufDone = FALSE;
                        if (NT_SUCCESS(IrisQueueSingleBuf(s, sess, IRIS_HFI_BUF_RAW, IRIS_HFI_PORT_RAW,
                                                          &sess->StagingOut[0], 0u, 0u, 0ULL))) {
                            st = IrisDrainMessages(s, sess->HfiSessionId, IRIS_HFI_CMD_BUFFER,
                                                   0u, 200u, &ok, sess);
                        }
                    }
                    if (sess->PscPending && !sess->OutputBufDone && !sess->NoOutputFlag) {
                        (VOID)IrisStartDecodeOutputPort(a, s, sess);
                        st = IrisDrainMessages(s, sess->HfiSessionId, IRIS_HFI_CMD_BUFFER,
                                               0u, 200u, &ok, sess);
                    }
                }
            }
        }
    } else {
        if (sess->ForceIdr && sess->FramesSubmitted > 1u) {
            ULONG syncReq = 2u; /* HFI_SYNC_FRAME_REQUEST_WITH_PREFIX_SEQ_HDR */
            (VOID)IrisSendPropPkt(s, sess, IRIS_HFI_PROP_REQUEST_SYNC_FRAME,
                                  IRIS_HFI_PAYLOAD_U32_ENUM, IRIS_HFI_PORT_RAW,
                                  &syncReq, sizeof(syncReq));
        }
        sess->ForceIdr = FALSE;
        sess->LastHfiPicType = 0u;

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
        hfiOut.BufferSize = stageOutBytes;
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
            st = IrisDrainMessages(s, sess->HfiSessionId, IRIS_HFI_CMD_BUFFER, 0u, 300u, &ok, sess);
        }
    }

    ULONGLONG t3 = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;
    if (NT_SUCCESS(st)) {
        sess->FramesCompleted++;
    }
    ULONG ySample = 0u;
    if (outVa && IrisDmaValid(&sess->StagingOut[0]) && !sess->NoOutputFlag) {
        KeMemoryBarrier();
        if (outBytes >= 4u) {
            ySample = IrisDmaReadU32Head(&sess->StagingOut[0]);
        }
        if (sess->OutputBufDone || (NT_SUCCESS(st) && ySample != 0u)) {
            if (!isEncode &&
                sess->CurChromaDelta != 0u &&
                sess->OutYPlaneBytes != 0u &&
                sess->OutUvPlaneBytes != 0u &&
                sess->CurChromaDelta != sess->OutYPlaneBytes &&
                (ULONGLONG)sess->CurChromaDelta + (ULONGLONG)sess->OutUvPlaneBytes <= (ULONGLONG)outBytes &&
                (ULONGLONG)sess->OutYPlaneBytes + (ULONGLONG)sess->OutUvPlaneBytes <= (ULONGLONG)sess->StagingOut[0].Bytes) {
                ULONG yCopy = (sess->OutYPlaneBytes < sess->CurChromaDelta)
                              ? sess->OutYPlaneBytes : sess->CurChromaDelta;
                (VOID)IrisCopyDmaBufToVideoVa(a, root, outVa,
                                              &sess->StagingOut[0], 0u, yCopy);
                (VOID)IrisCopyDmaBufToVideoVa(a, root, outVa + (ULONGLONG)sess->CurChromaDelta,
                                              &sess->StagingOut[0], sess->OutYPlaneBytes,
                                              sess->OutUvPlaneBytes);
            } else {
                ULONG copyLen = (sess->LastOutFilledLen && sess->LastOutFilledLen <= outBytes)
                                ? sess->LastOutFilledLen : outBytes;
                if (copyLen > sess->StagingOut[0].Bytes) copyLen = sess->StagingOut[0].Bytes;
                (VOID)IrisCopyDmaBufToVideoVa(a, root, outVa,
                                              &sess->StagingOut[0], 0u, copyLen);
            }
            KeMemoryBarrier();
        }
    }
    ULONGLONG t4 = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;

    if (isEncode && NT_SUCCESS(st)) {
        UCHAR bsHead[0x200];
        ULONG headAvail = 0u;
        BOOLEAN isHevc = (sess->Codec == DX_VED_CODEC_HEVC_8BIT || sess->Codec == DX_VED_CODEC_HEVC_10BIT);
        if (sess->LastOutFilledLen > 4u && IrisDmaValid(&sess->StagingOut[0])) {
            headAvail = IrisDmaReadHead(&sess->StagingOut[0], bsHead,
                                        (sess->LastOutFilledLen < sizeof(bsHead))
                                        ? sess->LastOutFilledLen : (ULONG)sizeof(bsHead));
        }
        /* On first IDR frame, extract genuine hardware SPS/PPS[/VPS] NALs for DX_VED_EVT_SEQ_HDR_DONE */
        if (!sess->EncSeqHdrSent && headAvail > 4u) {
            UCHAR seqBuf[0x204];
            RtlZeroMemory(seqBuf, sizeof(seqBuf));
            ULONG seqLen = QcdxIrisExtractAnnexBSeqHdrPure(bsHead, headAvail, isHevc ? 1 : 0,
                                                           seqBuf + 4u, 0x200u);
            if (seqLen > 0u) {
                RtlCopyMemory(seqBuf, &seqLen, sizeof(seqLen));
                RtlCopyMemory(sess->SeqHdrBytes, seqBuf + 4u, seqLen);
                sess->SeqHdrSize = seqLen;
                sess->EncSeqHdrSent = TRUE;
                IrisSessionPushEvent(sess, DX_VED_EVT_SEQ_HDR_DONE, 0u, seqBuf, 4u + seqLen);
            }
        }
        /* Map HFI Gen2 PICTURE_TYPE (1=IDR, 2=P, 4=B, 8=I) -> VED frameType (8=IDR, 1=I, 2=P, 4=B);
         * fall back to Annex-B NAL scan so every periodic IDR gets MFSampleExtension_CleanPoint. */
        ULONG vedFt = 2u;
        if (sess->LastHfiPicType & 1u) vedFt = 8u;
        else if (sess->LastHfiPicType & 8u) vedFt = 1u;
        else if (sess->LastHfiPicType & 4u) vedFt = 4u;
        else if (sess->LastHfiPicType & 2u) vedFt = 2u;
        else if (headAvail >= 5u) {
            for (ULONG bi = 0u; bi + 4u < headAvail; bi++) {
                if (bsHead[bi] == 0u && bsHead[bi + 1u] == 0u &&
                    (bsHead[bi + 2u] == 1u || (bsHead[bi + 2u] == 0u && bsHead[bi + 3u] == 1u))) {
                    ULONG nOff = (bsHead[bi + 2u] == 1u) ? (bi + 3u) : (bi + 4u);
                    if (nOff < headAvail) {
                        UCHAR nb = bsHead[nOff];
                        if (!isHevc) {
                            UCHAR nt = nb & 0x1Fu;
                            if (nt == 5u) { vedFt = 8u; break; }
                            if (nt == 1u) { vedFt = 2u; break; }
                        } else {
                            UCHAR nt = (nb >> 1) & 0x3Fu;
                            if (nt == 19u || nt == 20u || nt == 21u) { vedFt = 8u; break; }
                            if (nt <= 9u) { vedFt = 2u; break; }
                        }
                    }
                    bi = nOff;
                }
            }
            if (sess->FramesCompleted == 1u) vedFt = 8u;
        } else if (sess->FramesCompleted == 1u) {
            vedFt = 8u;
        }

        dx_ved_evt_encode_done_t encEvt;
        RtlZeroMemory(&encEvt, sizeof(encEvt));
        encEvt.flags = 0x5u; /* bit 0 = outputAvailable | bit 2 = inputReleased */
        encEvt.outputBfr = outDesc->gpuVa;
        encEvt.filledOffset = sess->LastOutFilledOffset;
        encEvt.filledLen = sess->LastOutFilledLen;
        encEvt.frameType = vedFt;
        encEvt.pts = sess->LastTimestamp;
        encEvt.dts = sess->LastTimestamp;
        /* Per qcvidencarm64xum.DLL HandleBufferDone (0x180022438): matched against baseGpuVa + lumaOffset */
        encEvt.inputBfr = inDesc->gpuVa + (ULONGLONG)inDesc->offset;
        IrisSessionPushEvent(sess, DX_VED_EVT_ENCODE_DONE, 0u, &encEvt, sizeof(encEvt));
    }
    if (NT_SUCCESS(st)) {
        sess->PendingFenceSignals++;
    }

    if (sess->FramesSubmitted <= 3u || (sess->FramesSubmitted % 30u) == 0u || !NT_SUCCESS(st)) {
        ULONG usIn   = IrisQpcDeltaUs(a, t0, t1);
        ULONG usMap  = IrisQpcDeltaUs(a, t1, t2);
        ULONG usHfi  = IrisQpcDeltaUs(a, t2, t3);
        ULONG usCopy = IrisQpcDeltaUs(a, t3, t4);
        QcdxTraceRecord(a, 0xFAu,
                        ((usIn & 0xFFFFu) << 16) | (usMap & 0xFFFFu),
                        ((usHfi & 0xFFFFu) << 16) | (usCopy & 0xFFFFu),
                        (s->CurrentPllMhz << 16) | (sess->FramesSubmitted & 0xFFFFu),
                        st);
    }
    QcdxTraceRecord(a, 0xF9u, s->LastMsgType, s->LastMsgFlags, ySample,
                    (NTSTATUS)((sess->OutputStarted ? 8u : 0u) |
                               (sess->OutputBufDone ? 4u : 0u) |
                               (sess->InputBufDone ? 2u : 0u) |
                               (sess->PscReceived ? 1u : 0u)));
    QcdxTraceRecord(a, 0xF8u, 4u, inBytes, sess->LastOutFilledLen, st);
    return st;
}

static NTSTATUS IrisExecuteDirectVedCmd(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s,
                                        ULONGLONG root, ULONG node,
                                        const UCHAR *cmdBytes, ULONG cmdAvail,
                                        IRIS_ASYNC_CTX *asyncCtx) {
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
                BOOLEAN isLastSub = (off + sub->cmdSize >= cmdEnd) ||
                                    (numCmds != 0u && idx + 1u >= numCmds);
                QCDX_JOB *savedJob = asyncCtx ? asyncCtx->Job : NULL;
                if (asyncCtx && !isLastSub) asyncCtx->Job = NULL;
                NTSTATUS st = IrisExecuteDirectVedCmd(a, s, root, node, cmdBytes + off, sub->cmdSize, asyncCtx);
                if (asyncCtx && !isLastSub) asyncCtx->Job = savedJob;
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
        NTSTATUS st = IrisConfigureAndStartSession(a, s, sess);
        if (!NT_SUCCESS(st)) {
            QcdxTraceRecord(a, 0xF8u, 0u, s->LastMsgType, s->LastMsgFlags, st);
        }
        return st;
    }

    case VED_CMD_STOP_SESSION:
        IrisDrainSessionPipeLocked(a, s, sess, 0u, asyncCtx);
        if (sess->IsEncode && sess->EncPipeCount > 0u) {
            BOOLEAN dummyOk = FALSE;
            (VOID)IrisDrainMessages(s, sess->HfiSessionId, 0u, 0u, 20u, &dummyOk, sess);
            (VOID)IrisCollectEncodeSlotsLocked(a, s, sess);
        }
        if (sess->InputStarted || sess->OutputStarted || sess->Started) {
            NTSTATUS st = IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_STOP, IRIS_HFI_PORT_BITSTREAM, 0u, FALSE, 200u);
            if (sess->OutputStarted || sess->IsEncode) {
                (VOID)IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_STOP, IRIS_HFI_PORT_RAW, 0u, FALSE, 200u);
            }
            sess->InputStarted = FALSE;
            sess->OutputStarted = FALSE;
            sess->Started = FALSE;
            RtlZeroMemory(sess->EncPipe, sizeof(sess->EncPipe));
            sess->EncPipeCount = 0u;
            return st;
        }
        return STATUS_SUCCESS;

    case VED_CMD_EOS_COMPLETE:
        IrisDrainSessionPipeLocked(a, s, sess, 0u, asyncCtx);
        if (sess->IsEncode) {
            ULONG drainWait = (sess->EncPipeCount > 0u) ? 200u : 40u;
            NTSTATUS drainSt = IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_DRAIN,
                                                        IRIS_HFI_PORT_RAW, 0u, FALSE, drainWait);
            ULONGLONG eosEnd = KeQueryInterruptTime() + 5000000ULL; /* 500 ms max to collect drained outputs */
            for (;;) {
                BOOLEAN dummyOk = FALSE;
                (VOID)IrisDrainMessages(s, sess->HfiSessionId, 0u, 0u, 5u, &dummyOk, sess);
                (VOID)IrisCollectEncodeSlotsLocked(a, s, sess);
                BOOLEAN pendingOut = FALSE;
                for (ULONG i = 0u; i < IRIS_ENC_PIPE_DEPTH; i++) {
                    if (sess->EncPipe[i].InUse && !sess->EncPipe[i].EventEmitted) {
                        pendingOut = TRUE;
                        break;
                    }
                }
                if (!pendingOut || sess->SessionErrored || KeQueryInterruptTime() >= eosEnd) {
                    break;
                }
            }
            QcdxTraceRecord(a, 0xF8u, 6u,
                            (sess->FramesCompleted << 16) | (sess->EncPipeCount & 0xFFFFu),
                            sess->LastOutFilledLen, drainSt);
            RtlZeroMemory(sess->EncPipe, sizeof(sess->EncPipe));
            sess->EncPipeCount = 0u;
            sess->EncDtsHead = 0u;
            sess->EncDtsCount = 0u;
            IrisSessionPushEvent(sess, DX_VED_EVT_EOS_COMPLETE, 0u, NULL, 0u);
            return STATUS_SUCCESS;
        }
        (VOID)IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_DRAIN,
                                       IRIS_HFI_PORT_BITSTREAM, 0u, FALSE, 200u);
        IrisSessionPushEvent(sess, DX_VED_EVT_EOS_COMPLETE, 0u, NULL, 0u);
        return STATUS_SUCCESS;

    case VED_CMD_FLUSH:
        IrisDrainSessionPipeLocked(a, s, sess, 0u, asyncCtx);
        if (sess->IsEncode && sess->EncPipeCount > 0u) {
            BOOLEAN dummyOk = FALSE;
            (VOID)IrisDrainMessages(s, sess->HfiSessionId, 0u, 0u, 20u, &dummyOk, sess);
            (VOID)IrisCollectEncodeSlotsLocked(a, s, sess);
        }
        if (sess->Started) {
            (VOID)IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_STOP, IRIS_HFI_PORT_BITSTREAM, 0u, FALSE, 200u);
            if (sess->IsEncode) {
                (VOID)IrisSendSessionSimpleCmd(s, sess, IRIS_HFI_CMD_STOP, IRIS_HFI_PORT_RAW, 0u, FALSE, 200u);
            }
            sess->InputStarted = FALSE;
            sess->OutputStarted = FALSE;
            sess->Started = FALSE;
            RtlZeroMemory(sess->EncPipe, sizeof(sess->EncPipe));
            sess->EncPipeCount = 0u;
        }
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
        /* Both decode and encode sessions queue KMD-managed VCM/DMA internal buffers
         * inside IrisStartDecodeInputPort / IrisStartEncodeSession after HFI_PROP_CODEC. */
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
        if (!tsVa && s->TimestampStoreOwnerProcess == sess->OwnerProcess) tsVa = s->TimestampStoreVa;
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
        /* Verified against qcvidencarm64xum.DLL 0x18001bb78..0x18001bbd8 (size=0x1078):
         *   +0x40 uint64 flags: bit 0 = CLL valid (+0x48 MaxCLL, +0x4C MaxFALL),
         *                       bit 1 = MDCV valid (+0x50 MaxMaster, +0x54 MinMaster, +0x58..+0x77 8x float primaries) */
        if (ch->cmdSize < 0x58u) return STATUS_INVALID_PARAMETER;
        ULONG mFlags = QcdxIrisReadU32(cmdBytes + 0x40u);
        if (sess->IsEncode && ch->cmdSize >= 0x78u && (mFlags & 3u) != 0u) {
            if (mFlags & 1u) {
                sess->EncHdrMaxCll  = QcdxIrisReadU32(cmdBytes + 0x48u);
                sess->EncHdrMaxFall = QcdxIrisReadU32(cmdBytes + 0x4Cu);
                sess->EncHdrCllValid = (sess->EncHdrMaxCll > 0u || sess->EncHdrMaxFall > 0u) ? TRUE : FALSE;
            }
            if (mFlags & 2u) {
                sess->EncHdrMaxMaster = QcdxIrisReadU32(cmdBytes + 0x50u);
                sess->EncHdrMinMaster = QcdxIrisReadU32(cmdBytes + 0x54u);
                for (ULONG pi = 0u; pi < 8u; pi++) {
                    sess->EncHdrPrimBits[pi] = QcdxIrisReadU32(cmdBytes + 0x58u + pi * 4u);
                }
                sess->EncHdrMdcvValid = (sess->EncHdrMaxMaster > 0u || sess->EncHdrPrimBits[0] != 0u) ? TRUE : FALSE;
            }
            if (a) {
                QcdxTraceRecord(a, 0xF8u, 11u, mFlags,
                                (sess->EncHdrMaxMaster << 16) | (sess->EncHdrMaxCll & 0xFFFFu),
                                (NTSTATUS)sess->EncHdrPrimBits[0]);
            }
            return STATUS_SUCCESS;
        }
        ULONG frameType = QcdxIrisReadU32(cmdBytes + 0x48u);
        ULONG dynBitrate = QcdxIrisReadU32(cmdBytes + 0x4Cu);
        if (frameType) {
            sess->LastFrameType = frameType;
            sess->ForceIdr = (frameType == 1u);
        }
        if (dynBitrate >= 64000u && dynBitrate != sess->EncBitrate) {
            ULONG clampedBr = (dynBitrate > 200000000u) ? 200000000u : dynBitrate;
            sess->EncBitrate = clampedBr;
            if (sess->EncPeakBitrate < clampedBr) sess->EncPeakBitrate = clampedBr;
            if (sess->IsEncode && sess->Started && s->State == 2u) {
                (VOID)IrisConfigureSessionProps(a, s, sess, FALSE);
            }
        }
        return STATUS_SUCCESS;
    }

    case VED_CMD_PROCESS_FRAME: {
        BOOLEAN isEnc = (node == QCT_VED_NODE_ENCODE) || sess->IsEncode;
        if (isEnc) {
            qcdx_iris_enc_0x1003_info_t encInfo;
            if (!QcdxIrisExtractEnc0x1003Pure(cmdBytes, ch->cmdSize, &encInfo)) {
                QcdxTraceRecord(a, 0xF8u, 1u, ch->cmdSize, sess->Codec, STATUS_INVALID_PARAMETER);
                return STATUS_INVALID_PARAMETER;
            }
            if (!QcdxIrisValidDimensionsPure(encInfo.width, encInfo.height)) {
                return STATUS_INVALID_PARAMETER;
            }
            sess->LastTimestamp = encInfo.timestamp;
            sess->LastInputCookie = encInfo.inputCookie;
            sess->LastFrameType = encInfo.frameType;
            if (encInfo.frameType == 1u || encInfo.frameType == 8u) {
                sess->ForceIdr = TRUE;
            }
            BOOLEAN dynChanged = FALSE;
            if (encInfo.dynBitrate >= 64000u && encInfo.dynBitrate <= 200000000u &&
                encInfo.dynBitrate != sess->EncBitrate) {
                sess->EncBitrate = encInfo.dynBitrate;
                if (sess->EncPeakBitrate < encInfo.dynBitrate) {
                    sess->EncPeakBitrate = encInfo.dynBitrate;
                }
                dynChanged = TRUE;
            }
            if (encInfo.dynQp != 0u && encInfo.dynQp != sess->EncQp) {
                ULONG q0 = encInfo.dynQp & 0xFFu;
                ULONG q1 = (encInfo.dynQp >> 8) & 0xFFu;
                ULONG q2 = (encInfo.dynQp >> 16) & 0xFFu;
                ULONG q3 = (encInfo.dynQp >> 24) & 0xFFu;
                if (q3 == 0u && q0 >= 1u && q0 <= 51u && q1 <= 51u && q2 <= 51u) {
                    sess->EncQp = encInfo.dynQp;
                    dynChanged = TRUE;
                }
            }
            if (a && (sess->FramesSubmitted == 0u || dynChanged || encInfo.dynFlags != 0u ||
                      encInfo.dynField2 != 0u || encInfo.dynField3 != 0u || encInfo.dynField4 != 0u)) {
                QcdxTraceRecord(a, 0xF8u, 13u, encInfo.dynBitrate,
                                ((encInfo.dynQp & 0xFFFFu) << 16) | (encInfo.dynFlags & 0xFFFFu),
                                (NTSTATUS)encInfo.encFlags);
                if (encInfo.dynField2 != 0u || encInfo.dynField3 != 0u || encInfo.dynField4 != 0u) {
                    QcdxTraceRecord(a, 0xF8u, 14u, encInfo.dynField2, encInfo.dynField3,
                                    (NTSTATUS)encInfo.dynField4);
                }
            }
            if (dynChanged && sess->Started && s->State == 2u) {
                (VOID)IrisConfigureSessionProps(a, s, sess, FALSE);
            }
            ULONGLONG uw = QcdxIrisClampDim(encInfo.width ? encInfo.width : sess->Width, 1280u, 96u, DX_VED_MAX_WIDTH);
            ULONGLONG uh = QcdxIrisClampDim(encInfo.height ? encInfo.height : sess->Height, 720u, 96u, DX_VED_MAX_HEIGHT);
            ULONG defIn = (ULONG)((uw * uh * 3ULL) / 2ULL);
            ULONG outSz = encInfo.outBs.size ? encInfo.outBs.size : 0x200000u;
            return IrisExecuteFrameSubmit(a, s, sess, root, &encInfo.inYuv, &encInfo.outBs,
                                          defIn, outSz, TRUE,
                                          NULL, 0u, NULL, 0u, NULL, 0u, encInfo.chromaDelta, asyncCtx);
        } else {
            qcdx_iris_dec_0x1003_info_t decInfo;
            if (!QcdxIrisExtractDecode0x1003ExPure(cmdBytes, ch->cmdSize, sess->Codec,
                                                   sess->CachedDpbVa, sess->CachedDpbChromaDelta,
                                                   &decInfo)) {
                QcdxTraceRecord(a, 0xF8u, 1u, ch->cmdSize, sess->Codec, STATUS_INVALID_PARAMETER);
                return STATUS_INVALID_PARAMETER;
            }
            sess->CurrPicIdx = decInfo.currPicIdx;
            if (!sess->Codec && decInfo.codec) {
                sess->Codec = decInfo.codec;
            }
            if (decInfo.widthPx && decInfo.heightPx &&
                QcdxIrisValidDimensionsPure(decInfo.widthPx, decInfo.heightPx)) {
                sess->Width = decInfo.widthPx;
                sess->Height = decInfo.heightPx;
            }
            ULONGLONG uw = QcdxIrisClampDim(sess->Width, 1280u, 64u, DX_VED_MAX_WIDTH);
            ULONGLONG uh = QcdxIrisClampDim(sess->Height, 720u, 64u, DX_VED_MAX_HEIGHT);
            ULONG defOut = (ULONG)((uw * uh * 3ULL) / 2ULL);
            const UCHAR *picPtr = (decInfo.picParamsOff && decInfo.picParamsOff + decInfo.picParamsLen <= ch->cmdSize)
                                  ? (cmdBytes + decInfo.picParamsOff) : NULL;
            const UCHAR *qmatPtr = (decInfo.qmatrixOff && decInfo.qmatrixOff + decInfo.qmatrixLen <= ch->cmdSize)
                                   ? (cmdBytes + decInfo.qmatrixOff) : NULL;
            const UCHAR *av1TilesPtr = (decInfo.av1TilesOff && decInfo.av1NumTiles > 0u &&
                                        (ULONGLONG)decInfo.av1TilesOff + (ULONGLONG)decInfo.av1NumTiles * 16ULL <= ch->cmdSize)
                                       ? (cmdBytes + decInfo.av1TilesOff) : NULL;
            return IrisExecuteFrameSubmit(a, s, sess, root, &decInfo.inBs, &decInfo.outYuv,
                                          decInfo.inBs.size ? decInfo.inBs.size : 0x10000u,
                                          decInfo.outYuv.size ? decInfo.outYuv.size : defOut, FALSE,
                                          picPtr, picPtr ? decInfo.picParamsLen : 0u,
                                          qmatPtr, qmatPtr ? decInfo.qmatrixLen : 0u,
                                          av1TilesPtr, av1TilesPtr ? decInfo.av1NumTiles : 0u,
                                          decInfo.chromaDelta, asyncCtx);
        }
    }

    default:
        return STATUS_INVALID_PARAMETER;
    }
}

static NTSTATUS IrisExecuteIb1ChainingVideo(QCDX_ADAPTER *a, QCDX_IRIS_STATE *s,
                                            const QCDX_DMA *dma,
                                            const UCHAR *payload, ULONG bytes,
                                            IRIS_ASYNC_CTX *asyncCtx,
                                            IRIS_SESSION **errSessOut) {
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
            BOOLEAN isLastBlock = (inner + iblk->blockSize >= bytes);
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
                if (errSessOut && !*errSessOut && cmdBytesLen >= sizeof(ved_cmd_hdr_t)) {
                    const ved_cmd_hdr_t *ch = (const ved_cmd_hdr_t *)cmdCpu;
                    *errSessOut = IrisLookupSession(s, ch->sessionHandle);
                }
                BOOLEAN allowDefer = isLastBlock && (i + 1u == cnt);
                QCDX_JOB *savedJob = asyncCtx ? asyncCtx->Job : NULL;
                if (asyncCtx && !allowDefer) asyncCtx->Job = NULL;
                st = IrisExecuteDirectVedCmd(a, s, dma->VideoRootPhysical, dma->VideoNode,
                                             (const UCHAR *)cmdCpu, cmdBytesLen, asyncCtx);
                if (asyncCtx && !allowDefer) asyncCtx->Job = savedJob;
                MmUnmapLockedPages(cmdCpu, cmdMdl);
                IoFreeMdl(cmdMdl);
                if (!NT_SUCCESS(st)) return st;
            }
        }
        inner += iblk->blockSize;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS IrisSubmitVideoCore(QCDX_ADAPTER *a, const QCDX_DMA *dma,
                                    QCDX_JOB *asyncJob, BOOLEAN *deferredOut) {
    if (deferredOut) *deferredOut = FALSE;
    if (!a || !dma || a->EnableIrisVpu < 2u) {
        return STATUS_SUCCESS;
    }
    if (!ExAcquireRundownProtection(&a->IrisVpuRundown)) {
        return STATUS_SUCCESS;
    }

    const UCHAR *payload = dma->VideoHeapPayload ? (const UCHAR *)dma->VideoHeapPayload : dma->VideoInline;
    ULONG bytes = dma->VideoPayloadBytes;
    BOOLEAN hasVirtualIb = (dma->VideoIbVa != 0ULL && dma->VideoIbWords != 0u);
    QCDX_IRIS_STATE *s = IrisEnsureState(a);
    if (!s) {
        QcdxTraceRecord(a, 0xF5u, dma->VideoNode, bytes, 1u, STATUS_INSUFFICIENT_RESOURCES);
        ExReleaseRundownProtection(&a->IrisVpuRundown);
        return STATUS_SUCCESS;
    }

    IRIS_ASYNC_CTX asyncCtx;
    RtlZeroMemory(&asyncCtx, sizeof(asyncCtx));
    asyncCtx.Job = asyncJob;

    IRIS_SESSION *errSess = NULL;
    ULONG traceTag = 0u;
    NTSTATUS st = STATUS_SUCCESS;

    KeWaitForSingleObject(&s->Lock, Executive, KernelMode, FALSE, NULL);
    if ((!payload || bytes < sizeof(qct_privdata_block_header_t)) && !hasVirtualIb) {
        st = STATUS_INVALID_PARAMETER;
    } else {
        st = IrisBootLocked(a, s);
    }
    if (NT_SUCCESS(st)) {
        s->ConsecutiveEmptyPolls = 0u;
        if (bytes >= sizeof(qct_privdata_block_header_t)) {
            const qct_privdata_block_header_t *sub = (const qct_privdata_block_header_t *)payload;
            traceTag = (ULONG)sub->blockId;
            if (sub->blockId == QCT_A8X_BLOCK_IB1_CHAINING ||
                sub->blockId == QCT_A8X_BLOCK_TIMESTAMP ||
                sub->blockId == QCT_A8X_BLOCK_TLB_FLUSH) {
                st = IrisExecuteIb1ChainingVideo(a, s, dma, payload, bytes, &asyncCtx, &errSess);
            } else {
                if (bytes >= sizeof(ved_cmd_hdr_t)) {
                    const ved_cmd_hdr_t *ch = (const ved_cmd_hdr_t *)payload;
                    errSess = IrisLookupSession(s, ch->sessionHandle);
                }
                st = IrisExecuteDirectVedCmd(a, s, dma->VideoRootPhysical, dma->VideoNode,
                                             payload, bytes, &asyncCtx);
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
                                                 (const UCHAR *)cmdCpu, cmdBytesLen, &asyncCtx);
                    MmUnmapLockedPages(cmdCpu, cmdMdl);
                    IoFreeMdl(cmdMdl);
                }
            }
        }
    }

    if (dma->VideoNode == QCT_VED_NODE_ENCODE) {
        s->EncSubmitCount++;
        s->LastEncSubmitStatus = st;
        if (!NT_SUCCESS(st)) s->EncSubmitFailCount++;
    }
    if (!NT_SUCCESS(st)) {
        if (errSess) {
            IrisSessionPushEvent(errSess, DX_VED_EVT_FATAL_ERROR, (ULONG)st, NULL, 0u);
        }
    }
    /* Strict WDDM FIFO fence invariant: if this submission is NOT deferred into the
     * async pipe (e.g. error path, non-frame cmd, or sync fallback), drain ALL older
     * in-flight async slots BEFORE returning so we NEVER complete Fence N before N-1
     * (prevents 0x119 VIDEO_SCHEDULER_INTERNAL_ERROR BSOD!). */
    if (asyncJob != NULL && !asyncCtx.Deferred) {
        for (ULONG i = 0u; i < IRIS_MAX_SESSIONS; i++) {
            IRIS_SESSION *psess = &s->Sessions[i];
            if (psess->Active && psess->PipeCount > 0u) {
                IrisDrainSessionPipeLocked(a, s, psess, 0u, &asyncCtx);
            }
        }
    }
    QcdxTraceRecord(a, 0xF5u, dma->VideoNode, bytes, traceTag, st);
    KeReleaseMutex(&s->Lock, FALSE);

    if (deferredOut) *deferredOut = asyncCtx.Deferred;
    IrisFinishCollectedJobs(a, &asyncCtx);
    ExReleaseRundownProtection(&a->IrisVpuRundown);
    return STATUS_SUCCESS;
}

NTSTATUS QcdxIrisSubmitVideo(QCDX_ADAPTER *a, const QCDX_DMA *dma) {
    return IrisSubmitVideoCore(a, dma, NULL, NULL);
}

NTSTATUS QcdxIrisSubmitVideoAsync(QCDX_ADAPTER *a, QCDX_JOB *job, BOOLEAN *deferredOut) {
    if (deferredOut) *deferredOut = FALSE;
    if (!a || !job) return STATUS_INVALID_PARAMETER;
    if (job->Dma.Operation == QcdxDmaVideoSubmit) {
        return IrisSubmitVideoCore(a, &job->Dma, job, deferredOut);
    }
    QCDX_DMA videoDma;
    RtlZeroMemory(&videoDma, sizeof(videoDma));
    videoDma.Operation = QcdxDmaVideoSubmit;
    videoDma.Context = job->Dma.Context;
    videoDma.VideoRootPhysical = job->Dma.RootPhysical;
    videoDma.VideoNode = job->Node;
    videoDma.VideoIbVa = job->Dma.IbCount ? job->Dma.Ibs[0].Address : 0ULL;
    videoDma.VideoIbWords = job->Dma.IbCount ? job->Dma.Ibs[0].Words : 0u;
    return IrisSubmitVideoCore(a, &videoDma, job, deferredOut);
}

ULONG QcdxIrisPollVideoCompletions(QCDX_ADAPTER *a, BOOLEAN waitShort, ULONG *inFlightOut) {
    if (inFlightOut) *inFlightOut = 0u;
    if (!a || a->EnableIrisVpu < 2u || !a->IrisVpu) return 0u;
    if (!ExAcquireRundownProtection(&a->IrisVpuRundown)) return 0u;

    QCDX_IRIS_STATE *s = (QCDX_IRIS_STATE *)a->IrisVpu;
    IRIS_ASYNC_CTX asyncCtx;
    RtlZeroMemory(&asyncCtx, sizeof(asyncCtx));
    ULONG totalInFlight = 0u;

    KeWaitForSingleObject(&s->Lock, Executive, KernelMode, FALSE, NULL);
    if (s->State == 2u) {
        ULONGLONG start = KeQueryInterruptTime();
        uint32_t spinBudgetUs = 0u;
        ULONG waitUs = QcdxIrisComputePollDelayUsPure(s->CurrentPllMhz, s->ConsecutiveEmptyPolls, &spinBudgetUs);
        ULONGLONG spinEnd = start + (ULONGLONG)spinBudgetUs * 10ULL;
        ULONGLONG freqKhz = (a->QpcFreqKhz != 0ULL) ? a->QpcFreqKhz : 19200ULL;
        ULONGLONG maxSlotTicks = freqKhz * 250ULL; /* 250 ms per-slot watchdog */
        for (;;) {
            BOOLEAN dummyOk = FALSE;
            (VOID)IrisDrainMessages(s, 0u, 0u, 0u, 0u, &dummyOk, NULL);
            ULONGLONG nowQpc = (ULONGLONG)KeQueryPerformanceCounter(NULL).QuadPart;
            totalInFlight = 0u;
            for (ULONG i = 0u; i < IRIS_MAX_SESSIONS; i++) {
                IRIS_SESSION *sess = &s->Sessions[i];
                if (!sess->Active || sess->PipeCount == 0u) continue;
                (VOID)IrisCollectReadySlotsLocked(a, s, sess, &asyncCtx);
                if (sess->PipeCount > 0u) {
                    ULONG head = sess->PipeHead % IRIS_PIPE_DEPTH;
                    IRIS_PIPE_SLOT *ps = &sess->Pipe[head];
                    if (ps->InUse && nowQpc >= ps->SubmitQpc && (nowQpc - ps->SubmitQpc) >= maxSlotTicks) {
                        IrisCopyBackAndReleaseSlotLocked(a, s, sess, head, STATUS_IO_TIMEOUT, &asyncCtx);
                    }
                }
                totalInFlight += sess->PipeCount;
            }
            if (asyncCtx.DoneCount > 0u || totalInFlight == 0u) {
                s->ConsecutiveEmptyPolls = 0u;
            }
            if (!waitShort || asyncCtx.DoneCount > 0u || totalInFlight == 0u ||
                !IsListEmpty(&a->VideoPending) || a->Stopping) {
                break;
            }
            if (spinBudgetUs > 0u && KeQueryInterruptTime() < spinEnd) {
                KeStallExecutionProcessor(10);
            } else {
                if (s->ConsecutiveEmptyPolls < 16u) s->ConsecutiveEmptyPolls++;
                IrisWaitHiResUs(s, waitUs);
                break;
            }
        }
    } else {
        /* VPU entered error/shutdown state: force-complete any remaining in-flight slots */
        for (ULONG i = 0u; i < IRIS_MAX_SESSIONS; i++) {
            IRIS_SESSION *sess = &s->Sessions[i];
            if (!sess->Active || sess->PipeCount == 0u) continue;
            while (sess->PipeCount > 0u) {
                ULONG head = sess->PipeHead % IRIS_PIPE_DEPTH;
                IrisCopyBackAndReleaseSlotLocked(a, s, sess, head, STATUS_DEVICE_HARDWARE_ERROR, &asyncCtx);
            }
        }
    }
    KeReleaseMutex(&s->Lock, FALSE);

    if (inFlightOut) *inFlightOut = totalInFlight;
    IrisFinishCollectedJobs(a, &asyncCtx);
    ExReleaseRundownProtection(&a->IrisVpuRundown);
    return asyncCtx.DoneCount;
}

VOID QcdxIrisCheckIdleCollapse(QCDX_ADAPTER *a, ULONG *nextTimeoutMsOut) {
    if (nextTimeoutMsOut) *nextTimeoutMsOut = 0u;
    if (!a || a->EnableIrisVpu < 2u || !a->IrisVpu || a->Stopping) return;
    if (!ExAcquireRundownProtection(&a->IrisVpuRundown)) return;

    QCDX_IRIS_STATE *s = (QCDX_IRIS_STATE *)a->IrisVpu;
    if (s && s->LockInit) {
        KeWaitForSingleObject(&s->Lock, Executive, KernelMode, FALSE, NULL);
        if (s->State == 2u && s->ActiveSessionCount == 0u) {
            ULONG idleMs = 5000u;
            ULONG regMs = 0u;
            if (QcdxReadServiceDwordParam(L"IrisIdleCollapseMs", &regMs)) {
                idleMs = regMs;
            }
            if (idleMs > 0u) {
                if (idleMs < 1000u) idleMs = 1000u;
                if (idleMs > 600000u) idleMs = 600000u;
                ULONGLONG now100ns = KeQueryInterruptTime();
                if (s->LastIdleTime100ns == 0ULL) {
                    s->LastIdleTime100ns = now100ns;
                }
                ULONGLONG elapsedMs = (now100ns >= s->LastIdleTime100ns)
                                      ? ((now100ns - s->LastIdleTime100ns) / 10000ULL)
                                      : 0ULL;
                if (elapsedMs >= (ULONGLONG)idleMs) {
                    if (InterlockedCompareExchange(&a->VideoPendingCount, 0, 0) == 0 &&
                        IsListEmpty(&a->VideoPending)) {
                        IrisShutdownLocked(s);
                        s->IdleCollapseCount++;
                        s->LastIdleTime100ns = 0ULL;
                        QcdxTraceRecord(a, 0xF9u, 0x49444C45u /* 'IDLE' */,
                                        s->IdleCollapseCount, idleMs, STATUS_SUCCESS);
                    } else if (nextTimeoutMsOut) {
                        *nextTimeoutMsOut = 250u;
                    }
                } else if (nextTimeoutMsOut) {
                    *nextTimeoutMsOut = idleMs - (ULONG)elapsedMs;
                }
            }
        }
        KeReleaseMutex(&s->Lock, FALSE);
    }
    ExReleaseRundownProtection(&a->IrisVpuRundown);
}

VOID QcdxIrisDrainAllVideo(QCDX_ADAPTER *a) {
    if (!a || !a->IrisVpu) return;
    if (!ExAcquireRundownProtection(&a->IrisVpuRundown)) return;

    QCDX_IRIS_STATE *s = (QCDX_IRIS_STATE *)a->IrisVpu;
    IRIS_ASYNC_CTX asyncCtx;
    RtlZeroMemory(&asyncCtx, sizeof(asyncCtx));

    KeWaitForSingleObject(&s->Lock, Executive, KernelMode, FALSE, NULL);
    for (ULONG i = 0u; i < IRIS_MAX_SESSIONS; i++) {
        IRIS_SESSION *sess = &s->Sessions[i];
        if (sess->Active && sess->PipeCount > 0u) {
            IrisDrainSessionPipeLocked(a, s, sess, 0u, &asyncCtx);
        }
    }
    KeReleaseMutex(&s->Lock, FALSE);

    IrisFinishCollectedJobs(a, &asyncCtx);
    ExReleaseRundownProtection(&a->IrisVpuRundown);
}

VOID QcdxIrisCleanupOwner(QCDX_ADAPTER *a, PVOID ownerDevice, PVOID ownerProcess) {
    if (!a || !a->EnableIrisVpu || (!ownerDevice && !ownerProcess)) return;
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    if (!ExAcquireRundownProtection(&a->IrisVpuRundown)) return;

    QCDX_IRIS_STATE *s = (QCDX_IRIS_STATE *)a->IrisVpu;
    if (!s || !s->LockInit) {
        ExReleaseRundownProtection(&a->IrisVpuRundown);
        return;
    }

    BOOLEAN anyMatch = FALSE;
    KeWaitForSingleObject(&s->Lock, Executive, KernelMode, FALSE, NULL);
    for (ULONG i = 0u; i < IRIS_MAX_SESSIONS; i++) {
        IRIS_SESSION *sess = &s->Sessions[i];
        if (!sess->Active) continue;
        if ((ownerDevice && sess->OwnerDevice == ownerDevice) ||
            (ownerProcess && sess->OwnerProcess == ownerProcess)) {
            anyMatch = TRUE;
            break;
        }
    }
    KeReleaseMutex(&s->Lock, FALSE);
    if (!anyMatch) {
        ExReleaseRundownProtection(&a->IrisVpuRundown);
        return;
    }

    if (InterlockedCompareExchange(&a->VideoPendingCount, 0, 0) > 0 ||
        InterlockedCompareExchange(&a->CpuBarriers, 0, 0) > 0) {
        for (ULONG waitIter = 0u;
             waitIter < 200u && (InterlockedCompareExchange(&a->VideoPendingCount, 0, 0) > 0 ||
                                 InterlockedCompareExchange(&a->CpuBarriers, 0, 0) > 0);
             waitIter++) {
            IrisWaitHiResUs(NULL, 1000u);
        }
    }
    QcdxIrisDrainAllVideo(a);

    KeWaitForSingleObject(&s->Lock, Executive, KernelMode, FALSE, NULL);
    for (ULONG i = 0u; i < IRIS_MAX_SESSIONS; i++) {
        IRIS_SESSION *sess = &s->Sessions[i];
        if (!sess->Active) continue;
        if ((ownerDevice && sess->OwnerDevice == ownerDevice) ||
            (ownerProcess && sess->OwnerProcess == ownerProcess)) {
            ULONG h = sess->Handle;
            IrisDestroySessionLocked(a, s, sess);
            QcdxTraceRecord(a, 0xF9u,
                            (ownerDevice ? 1u : 2u),
                            (h << 16) | (s->ActiveSessionCount & 0xFFFFu),
                            (ULONG)(s->Vcm.Alloc.usedBytes >> 20),
                            STATUS_SUCCESS);
        }
    }
    KeReleaseMutex(&s->Lock, FALSE);
    ExReleaseRundownProtection(&a->IrisVpuRundown);
}

VOID QcdxIrisShutdown(QCDX_ADAPTER *a) {
    if (!a) return;
    QcdxIrisDrainAllVideo(a);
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

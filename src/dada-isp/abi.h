/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Public IOCTL ABI between dada_isp.sys (ROOT\DADAISP) and dada_isp_collector.exe.
 * Targets Xiaomi 15 (dada, SM8750) full Qualcomm hardware ISP (ICP0/ICP1 + IPE0/OFE + MC_TFE + CCI).
 */
#pragma once

#ifdef _KERNEL_MODE
#include <ntddk.h>
#else
#include <stdint.h>
typedef uint8_t  UCHAR;
typedef uint16_t USHORT;
typedef uint32_t ULONG;
typedef int32_t  LONG;
typedef uint64_t ULONGLONG;
#endif

#define DADA_ISP_ABI_VERSION          3u
#define DADA_ISP_DEVICE_PATH_NT       L"\\Device\\DadaIsp"
#define DADA_ISP_DOS_NAME_NT          L"\\DosDevices\\DadaIsp"
#define DADA_ISP_DOS_NAME_WIN32       L"\\\\.\\DadaIsp"

#ifndef CTL_CODE
#define FILE_DEVICE_UNKNOWN           0x00000022u
#define METHOD_BUFFERED               0u
#define METHOD_OUT_DIRECT             2u
#define FILE_READ_ACCESS              0x0001u
#define FILE_WRITE_ACCESS             0x0002u
#define CTL_CODE(t, f, m, a)          (((t) << 16) | ((a) << 14) | ((f) << 2) | (m))
#endif

#define DADA_ISP_SNAPSHOT_IOCTL       CTL_CODE(FILE_DEVICE_UNKNOWN, 0x960, METHOD_BUFFERED, FILE_READ_ACCESS)
#define DADA_ISP_BOOT_ICP_IOCTL       CTL_CODE(FILE_DEVICE_UNKNOWN, 0x961, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)
#define DADA_ISP_HFI_PING_IOCTL       CTL_CODE(FILE_DEVICE_UNKNOWN, 0x962, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)
#define DADA_ISP_SHUTDOWN_ICP_IOCTL   CTL_CODE(FILE_DEVICE_UNKNOWN, 0x963, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)
#define DADA_ISP_PROBE_SENSOR_IOCTL   CTL_CODE(FILE_DEVICE_UNKNOWN, 0x964, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)
#define DADA_ISP_CREATE_HANDLE_IOCTL  CTL_CODE(FILE_DEVICE_UNKNOWN, 0x965, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)
#define DADA_ISP_CAPTURE_RAW_IOCTL    CTL_CODE(FILE_DEVICE_UNKNOWN, 0x966, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)
#define DADA_ISP_OFE_CONFIG_IOCTL     CTL_CODE(FILE_DEVICE_UNKNOWN, 0x967, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)
#define DADA_ISP_OFE_FRAME_IOCTL      CTL_CODE(FILE_DEVICE_UNKNOWN, 0x968, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)
#define DADA_ISP_IPE_FRAME_IOCTL      CTL_CODE(FILE_DEVICE_UNKNOWN, 0x969, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)
#define DADA_ISP_ACTUATOR_IOCTL       CTL_CODE(FILE_DEVICE_UNKNOWN, 0x96A, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)
#define DADA_ISP_FLASH_IOCTL          CTL_CODE(FILE_DEVICE_UNKNOWN, 0x96B, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)
#define DADA_ISP_STREAM_OPEN_IOCTL    CTL_CODE(FILE_DEVICE_UNKNOWN, 0x96C, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)
#define DADA_ISP_STREAM_FRAME_IOCTL   CTL_CODE(FILE_DEVICE_UNKNOWN, 0x96D, METHOD_OUT_DIRECT, FILE_READ_ACCESS | FILE_WRITE_ACCESS)
#define DADA_ISP_STREAM_CLOSE_IOCTL   CTL_CODE(FILE_DEVICE_UNKNOWN, 0x96E, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)
#define DADA_ISP_3A_CTRL_IOCTL        CTL_CODE(FILE_DEVICE_UNKNOWN, 0x96F, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)

#define DADA_ISP_CORE_ICP0            0u
#define DADA_ISP_CORE_ICP1            1u
#define DADA_ISP_CORE_BOTH            2u

#define DADA_ISP_SENSOR_WIDE_OVX9100  0u
#define DADA_ISP_SENSOR_TELE_S5KJN5   1u
#define DADA_ISP_SENSOR_ULTRA_S5KJN1  2u
#define DADA_ISP_SENSOR_FRONT_OV32B40 3u
#define DADA_ISP_SENSOR_MAX_COUNT     4u

#define DADA_ISP_CAPTURE_LENS_SHIFT   24u
#define DADA_ISP_CAPTURE_LENS_MASK    0x0F000000u

#define DADA_ISP_OFE_FLAG_SYNTHETIC   0x00000001u
#define DADA_ISP_OFE_FLAG_CFG_ONLY    0x00000002u
#define DADA_ISP_OFE_FLAG_DRYRUN      0x00000004u /* Run 20: host validation only, no FRAME_PROCESS */
#define DADA_ISP_OFE_FLAG_PA8_CROSS   0x00000008u

/* Diagnostic-only bisect switches for DADA_ISP_OFE_FRAME_REQ.Flags (collector CLI).
 * Not part of the stable contract: never set these on a production path. */
#define DADA_ISP_OFE_FLAG_DIAG_NOFE         0x00000010u /* skip FE slout coordinates */
#define DADA_ISP_OFE_FLAG_DIAG_NOWE         0x00000020u /* skip WE slout coordinates */
#define DADA_ISP_OFE_FLAG_HOST_CDM          0x00000040u /* program host CDM instead of firmware CDM */
#define DADA_ISP_OFE_FLAG_DIAG_NONCACHED    0x00000100u /* allocate frame buffers MmNonCached */
#define DADA_ISP_OFE_FLAG_DIAG_RAWPA        0x00000200u /* feed unshifted 32-bit PA in buf_ptr[] */
#define DADA_ISP_OFE_FLAG_STRIPE256         0x00000800u /* 256px OFE stripes for diagnosis */
#define DADA_ISP_OFE_FLAG_DIAG_NOIQ         0x00000400u /* do not attach IQ settings */
#define DADA_ISP_OFE_FLAG_DIAG_NO_DEMOSAIC  0x00001000u /* force ANCHOR demosaic MODULE_CFG.EN=0 */
#define DADA_ISP_OFE_FLAG_DIAG_NO_CONV21    0x00002000u /* force MAIN conv21 MODULE_CFG.EN=0 */
#define DADA_ISP_OFE_FLAG_DIAG_MUX_RGB      0x00004000u /* set TOP_CORE_CFG_0.MUX_RGB_OUT (bit 13) */
#define DADA_ISP_OFE_FLAG_DIAG_CLAMP14      0x00008000u /* set OFE CRC clampMax = 255<<6 (0x3FC0) */
#define DADA_ISP_OFE_FLAG_DIAG_MUX_ANR      0x00010000u /* set TOP_CORE_CFG_0.MUX_ANR_SRC_SEL (bit 14) */
#define DADA_ISP_OFE_FLAG_DIAG_TOP_GBR      0x00020000u /* set TOP_CORE_CFG_0.FE0_UNPACK_MODE = 1 (GBR) */
#define DADA_ISP_OFE_FLAG_DIAG_DEMUX        0x00040000u /* force MAIN_PP_CLC_DEMUX MODULE_CFG.EN=1 */
#define DADA_ISP_OFE_FLAG_DIAG_TOP_YUV      0x00080000u /* set TOP_CORE_CFG_0.FE0_UNPACK_MODE = 13 (YUV420 control) */
#define DADA_ISP_OFE_FLAG_DIAG_NO_XFORM     0x00100000u /* force MAIN_PP_CLC_COLOR_XFORM (YUV_CSTR2Y) MODULE_CFG.EN=0 */
#define DADA_ISP_OFE_FLAG_DIAG_COSITED      0x00200000u /* set ANCHOR_CLC_DEMOSAIC COSITED_RGB_EN (bit 10) */
#define DADA_ISP_OFE_FLAG_DIAG_SKIP_VALIDATE \
    (DADA_ISP_OFE_FLAG_DIAG_NOFE | DADA_ISP_OFE_FLAG_DIAG_NOWE | DADA_ISP_OFE_FLAG_DIAG_RAWPA)

#define DADA_ISP_IPE_FLAG_CHAIN_OFE   0x00000001u /* Run OFE (ICP1) RAW10->NV12 first, then feed NV12 into IPE0 (ICP0) */
#define DADA_ISP_IPE_FLAG_SYNTHETIC   0x00000002u /* Use synthetic pattern if capture_raw10.bin missing */
#define DADA_ISP_IPE_FLAG_PA8_CROSS   0x00000004u /* Force PA[8] crossing (+0x100 offset) on buffers */
#define DADA_ISP_IPE_FLAG_CFG_ONLY    0x00000008u /* Stop after IPE0 CONFIG_IO */
#define DADA_ISP_IPE_FLAG_OPMODE_RT   0x10000000u /* Use IPE RT opMode instead of NRT */

typedef struct _DADA_ISP_CORE_REQ {
    ULONG Size;
    ULONG Abi;
    ULONG CoreMask; /* 0 = ICP0, 1 = ICP1, 2 = both */
    ULONG Flags;
} DADA_ISP_CORE_REQ;

typedef struct _DADA_ISP_CORE_STATE {
    ULONG Booted;
    ULONG PasId;
    ULONG Step;
    LONG  NtStatus;
    LONG  ScmStatus;
    ULONG ScmServiceResult;
    ULONG ScmCalls;
    ULONG ScmInterrupted;
    ULONG HfiVersion;      /* CSR +0x024, expect 0x01000100 */
    ULONG ApiVersion;      /* CSR +0x044, expect 0x03000016 */
    ULONG HostInitReq;     /* CSR +0x028 */
    ULONG IcpInitResp;     /* CSR +0x02C */
    ULONG SharedMemIova;   /* CSR +0x030 */
    ULONG SharedMemSize;   /* CSR +0x034 */
    ULONG QtblOffset;      /* CSR +0x038 */
    ULONG Reserved;
    ULONGLONG CarveoutPhys;
    ULONG CarveoutSize;
    ULONG CarveoutReservedOk;
    ULONG LoadedSegments;
    ULONG LoadedBytes;
    UCHAR SfrMessage[512];
} DADA_ISP_CORE_STATE;

typedef struct _DADA_ISP_SNAPSHOT {
    ULONG Size;
    ULONG Abi;
    ULONG TitanTopGdsc;
    ULONG Ipe0Gdsc;
    ULONG OfeGdsc;
    ULONG CpasHwVersion;
    ULONG CpasFeatureInfo;
    ULONG CrmVersion;
    ULONG Csid0Version;
    ULONG Tfe0Version;
    ULONG Cci0Version;
    ULONG Cci1Version;
    ULONG SmmuId0;
    ULONG SmmuId1;
    ULONG SmmuIcpRouteFound;
    ULONG SmmuIfeRouteFound;
    DADA_ISP_CORE_STATE Core[2];
} DADA_ISP_SNAPSHOT;

typedef struct _DADA_ISP_BOOT_REPLY {
    ULONG Size;
    ULONG Abi;
    LONG  OverallStatus;
    ULONG Reserved;
    DADA_ISP_CORE_STATE Core[2];
} DADA_ISP_BOOT_REPLY;

typedef struct _DADA_ISP_PING_REQ {
    ULONG Size;
    ULONG Abi;
    ULONG CoreIndex;    /* 0 = ICP0, 1 = ICP1 */
    ULONG TimeoutMs;
    ULONGLONG ClientData;
} DADA_ISP_PING_REQ;

typedef struct _DADA_ISP_PING_REPLY {
    ULONG Size;
    ULONG Abi;
    ULONG CoreIndex;
    ULONG Step;
    LONG  NtStatus;
    ULONG InitDoneError;
    ULONG PingReplyType;
    ULONG Reserved;
    ULONGLONG EchoClientData;
    ULONG CmdWriteIdx;
    ULONG CmdReadIdx;
    ULONG MsgWriteIdx;
    ULONG MsgReadIdx;
} DADA_ISP_PING_REPLY;

typedef struct _DADA_ISP_SENSOR_REQ {
    ULONG Size;
    ULONG Abi;
    ULONG SensorIndex; /* 0 = Wide OVX9100, 1 = Tele S5KJN5, 2 = Ultra S5KJN1, 3 = Front OV32B40 */
    ULONG Reserved;
} DADA_ISP_SENSOR_REQ;

typedef struct _DADA_ISP_SENSOR_REPLY {
    ULONG Size;
    ULONG Abi;
    ULONG SensorIndex;
    ULONG Step;
    LONG  NtStatus;
    ULONG CciVersion;
    ULONG CciIrq;
    ULONG SlaveAddress7Bit;
    ULONG IdRegister;
    ULONG ExpectedChipId;
    ULONG ObservedChipId;
    ULONG ChipIdMatched;
} DADA_ISP_SENSOR_REPLY;

typedef struct _DADA_ISP_HANDLE_REQ {
    ULONG Size;
    ULONG Abi;
    ULONG CoreIndex;   /* 0 = ICP0 (IPE0 Domain 1), 1 = ICP1 (OFE Domain 4) */
    ULONG HandleType;  /* 0x000A0002 = RT, 0x000A0003 = NRT, 0x000A0004 = SRT */
    ULONG TimeoutMs;
    ULONG Reserved;
    ULONGLONG UserArg1;
    ULONGLONG UserArg2;
} DADA_ISP_HANDLE_REQ;

typedef struct _DADA_ISP_HANDLE_REPLY {
    ULONG Size;
    ULONG Abi;
    ULONG CoreIndex;
    ULONG Step;
    LONG  NtStatus;
    ULONG ReplyPacketType; /* 0x01020008 (IPE0) or 0x04020008 (OFE) */
    ULONG ErrorType;
    ULONG Handle;
    ULONGLONG EchoUserArg1;
    ULONGLONG EchoUserArg2;
    ULONG CmdWriteIdx;
    ULONG CmdReadIdx;
    ULONG MsgWriteIdx;
    ULONG MsgReadIdx;
} DADA_ISP_HANDLE_REPLY;

typedef struct _DADA_ISP_CAPTURE_REQ {
    ULONG Size;
    ULONG Abi;
    ULONG Flags;        /* bit0:rx_only bits[7:4]:mode_hint (1=4096x3072,2=max_res,3=60fps,4=4096x2560) bits[13:8]:dt_override bits[20:16]:vc_override bits[27:24]:lens */
    ULONG SettleCount;  /* 0 = use sensor bin / PhyRates default */
    ULONG TimeoutMs;    /* 100..5000 (default 1000) */
    ULONG DataRateMbps; /* 0 = C-PHY default (hdr->data_rate_mbps * 2.28), else explicit Mbps */
} DADA_ISP_CAPTURE_REQ;

typedef struct _DADA_ISP_CAPTURE_REPLY {
    ULONG Size;
    ULONG Abi;
    ULONG Step;
    LONG  NtStatus;
    ULONG Width;
    ULONG Height;
    ULONG Stride;
    ULONG FrameBytes;
    ULONG SensorChipId;
    ULONG RegsWritten;
    ULONG PhyRateIndex;
    ULONG CpasRtStatus;
    ULONG CpasNrtStatus;
    ULONG CsidVersion;
    ULONG TfeVersion;
    ULONG CsidIrq;
    ULONG CsidRxIrq;
    ULONG CsidRdi0Irq;
    ULONG CsidRdi1Irq;
    ULONG CsidRdi0Status;
    ULONG CsidShortPkt;
    ULONG CsidLongPkt;
    ULONG TfeIrq;
    ULONG TfeBusIrq;
    ULONG TfeWmConsumed;
    ULONG TfeWmClient;
    ULONG TfeTopSplitter;
    ULONG Packets;
    ULONG MeasuredSize;
    ULONG PairedMatch;
    ULONG Rdi0EvenSectors;
    ULONG Rdi1OddSectors;
    ULONG NonZeroBytes;
    ULONG Even256NonZero;
    ULONG Odd256NonZero;
    ULONG FirstNonZeroOff;
    ULONG LastNonZeroOff;
    ULONG FirstWord0;
    ULONG FirstWord1;
    ULONG FrameSavedOk;
    ULONGLONG FramePhys;
} DADA_ISP_CAPTURE_REPLY;

typedef struct _DADA_ISP_OFE_CONFIG_REQ {
    ULONG Size;
    ULONG Abi;
    ULONG HandleType;   /* 1 = OFE_RT, 2 = OFE_NON_RT (default), 3 = OFE_SEMI_RT */
    ULONG Width;        /* default 2560 */
    ULONG Height;       /* default 1920 */
    ULONG InFormat;     /* default 2 = MIPI_10 */
    ULONG OutFormat;    /* default 20 = LINEAR_NV12 */
    ULONG OutPort;      /* default 0 = VIDEO_FULL (1 = DISPLAY_FULL) */
    ULONG Flags;        /* bit0: keep handle open (skip DESTROY) */
    ULONG TimeoutMs;    /* default 1500 */
} DADA_ISP_OFE_CONFIG_REQ;

typedef struct _DADA_ISP_OFE_CONFIG_REPLY {
    ULONG Size;
    ULONG Abi;
    ULONG Step;
    LONG  NtStatus;
    ULONG InitDoneError;
    ULONG Handle;
    ULONG HandleErrType;
    ULONG ConfigAckType;
    ULONG ConfigErrType;
    ULONG ConfigRc;
    ULONG DestroyAckType;
    ULONG DestroyErrType;
    ULONG DestroyStatus;
    ULONG ConfigIova;
    ULONG CmdWriteIdx;
    ULONG CmdReadIdx;
    ULONG MsgWriteIdx;
    ULONG MsgReadIdx;
    UCHAR DebugLog[512];
} DADA_ISP_OFE_CONFIG_REPLY;

typedef struct _DADA_ISP_OFE_FRAME_REQ {
    ULONG Size;
    ULONG Abi;
    ULONG Width;      /* default 2560 */
    ULONG Height;     /* default 1920 */
    ULONG OutPort;    /* default 0 = VIDEO_FULL */
    ULONG TimeoutMs;  /* default 3000 */
    ULONG Flags;      /* bit0: synthetic test pattern if capture_raw10.bin missing */
    ULONG Reserved;
} DADA_ISP_OFE_FRAME_REQ;

typedef struct _DADA_ISP_OFE_FRAME_REPLY {
    ULONG Size;
    ULONG Abi;
    ULONG Step;
    LONG  NtStatus;
    ULONG Handle;
    ULONG ConfigErrType;
    ULONG ConfigRc;
    ULONG FrameAckType;
    ULONG FrameErrType;
    ULONG FrameResult;
    ULONG DestroyAckType;
    ULONG DestroyErrType;
    ULONG RawLoadedOk;
    ULONG NonZeroY;
    ULONG NonZeroUV;
    ULONG Nv12SavedOk;
    ULONG LogSavedOk;
    ULONG DbgBytesTotal;
    ULONGLONG RawPhys;
    ULONGLONG Nv12Phys;
    UCHAR DebugLog[512];
} DADA_ISP_OFE_FRAME_REPLY;

typedef struct _DADA_ISP_IPE_FRAME_REQ {
    ULONG Size;
    ULONG Abi;
    ULONG Width;      /* default 2560 */
    ULONG Height;     /* default 1920 */
    ULONG OutPort;    /* 0 = IPE_OUTPUT_IMAGE_DISPLAY (8), 1 = IPE_OUTPUT_IMAGE_VIDEO (9) */
    ULONG TimeoutMs;  /* default 3000 */
    ULONG Flags;      /* DADA_ISP_IPE_FLAG_* (bit0 = chain OFE -> IPE0) */
    ULONG MuxMode;    /* 0 = auto (1), else explicit muxMode */
} DADA_ISP_IPE_FRAME_REQ;

typedef struct _DADA_ISP_IPE_FRAME_REPLY {
    ULONG Size;
    ULONG Abi;
    ULONG Step;
    LONG  NtStatus;
    ULONG OfeHandle;
    ULONG IpeHandle;
    ULONG ConfigErrType;
    ULONG ConfigRc;
    ULONG FrameAckType;
    ULONG FrameErrType;
    ULONG FrameResult;
    ULONG DestroyAckType;
    ULONG DestroyErrType;
    ULONG OfeNonZeroY;
    ULONG OfeNonZeroUV;
    ULONG NonZeroY;
    ULONG NonZeroUV;
    ULONG Nv12SavedOk;
    ULONG LogSavedOk;
    ULONG DbgBytesTotal;
    ULONGLONG InPhys;
    ULONGLONG OutPhys;
    UCHAR DebugLog[512];
} DADA_ISP_IPE_FRAME_REPLY;

/* 0x96A: DADA_ISP_ACTUATOR_IOCTL (VCM + OIS) */
#define DADA_ISP_ACTUATOR_OP_VCM_INIT     0u
#define DADA_ISP_ACTUATOR_OP_VCM_SET      1u
#define DADA_ISP_ACTUATOR_OP_VCM_PARK     2u
#define DADA_ISP_ACTUATOR_OP_VCM_STATUS   3u
#define DADA_ISP_ACTUATOR_OP_OIS_INIT     4u
#define DADA_ISP_ACTUATOR_OP_OIS_SET_MODE 5u
#define DADA_ISP_ACTUATOR_OP_OIS_SHUTDOWN 6u
#define DADA_ISP_ACTUATOR_OP_OIS_STATUS   7u

#define DADA_ISP_ACTUATOR_FLAG_LOAD_FW    0x00000001u

typedef struct _DADA_ISP_ACTUATOR_REQ {
    ULONG Size;
    ULONG Abi;
    ULONG LensId; /* 0=WIDE, 1=TELE3X, 2=ULTRA, 3=FRONT */
    ULONG Op;     /* DADA_ISP_ACTUATOR_OP_* */
    ULONG Value;  /* VCM DAC position or OIS mode */
    ULONG Flags;  /* DADA_ISP_ACTUATOR_FLAG_* */
} DADA_ISP_ACTUATOR_REQ;

typedef struct _DADA_ISP_ACTUATOR_REPLY {
    ULONG Size;
    ULONG Abi;
    ULONG LensId;
    ULONG Op;
    LONG  NtStatus;
    ULONG Model;
    ULONG Supported;
    ULONG Initialized;
    ULONG CurrentVal;     /* VCM DAC or OIS mode */
    ULONG MinVal;
    ULONG MaxVal;
    ULONG AppsDirect;
    ULONG SscApoisManaged;
    ULONG FwFoundMask;
    ULONG FwLoaded;
    ULONG FallbackActive;
    UCHAR SlaveAddress7Bit;
    UCHAR Reserved[3];
    ULONG CciVersion;
    ULONG CciIrq;
    ULONG ProgBytes;
    ULONG CoeffBytes;
    ULONG MemBytes;
} DADA_ISP_ACTUATOR_REPLY;

/* 0x96B: DADA_ISP_FLASH_IOCTL (PM8550 SPMI 0x1EE) */
#define DADA_ISP_FLASH_OP_OFF             0u
#define DADA_ISP_FLASH_OP_TORCH           1u
#define DADA_ISP_FLASH_OP_FLASH           2u
#define DADA_ISP_FLASH_OP_STATUS          3u

typedef struct _DADA_ISP_FLASH_REQ {
    ULONG Size;
    ULONG Abi;
    ULONG Mode;        /* DADA_ISP_FLASH_OP_* */
    ULONG ChannelMask; /* bits [3:0], 0 = default (0x03) */
    ULONG CurrentMa;   /* mA per channel (0 = safe default, clamped to HW cap) */
    ULONG DurationMs;  /* ms safety timer (clamped to HW cap; 0 = torch continuous) */
} DADA_ISP_FLASH_REQ;

typedef struct _DADA_ISP_FLASH_REPLY {
    ULONG Size;
    ULONG Abi;
    LONG  NtStatus;
    ULONG Initialized;
    ULONG OwnershipOk;
    ULONG SpmiOwner;
    ULONG SpmiVersion;
    ULONG Apid;
    UCHAR PeriphType;
    UCHAR PeriphSubtype;
    UCHAR Status1;
    UCHAR Status2;
    UCHAR Status3;
    UCHAR ActiveMask;
    UCHAR SafetyClamped;
    UCHAR Reserved;
    ULONG Mode;
    ULONG AppliedCurrentMa[4];
    ULONG AppliedDurationMs[4];
} DADA_ISP_FLASH_REPLY;

/* 0x96C..0x96E: Streaming Session Engine */
#define DADA_ISP_STREAM_FLAG_RAW_ONLY     0x00000001u /* Output packed RAW10 instead of OFE NV12 */
#define DADA_ISP_STREAM_FLAG_USE_IPE      0x00000002u /* Chain OFE -> IPE0 inside stream */
#define DADA_ISP_STREAM_FLAG_DISABLE_3A   0x00000004u /* Skip per-frame 3A analysis/control */
#define DADA_ISP_STREAM_FLAG_ENABLE_OIS   0x00000008u /* Initialize lens OIS on STREAM_OPEN */
#define DADA_ISP_STREAM_FLAG_SYNTHETIC    0x00000010u /* Generate synthetic NV12 frames if sensor offline */
#define DADA_ISP_STREAM_FLAG_USE_OFE      0x00000020u /* Use hardware ICP1/OFE RAW10->NV12 instead of SW demosaic */
#define DADA_ISP_STREAM_FLAG_STILL        0x00000040u /* High-resolution still capture stream */
#define DADA_ISP_STREAM_FLAG_FLASH_SYNC   0x00000080u /* Synchronize LED flash strobe with capture frame */
#define DADA_ISP_STREAM_FLAG_GRAY_L8      0x00000100u /* Output 8-bit luma-only (L8) plane */

typedef struct _DADA_ISP_STREAM_OPEN_REQ {
    ULONG Size;
    ULONG Abi;
    ULONG LensId;     /* 0=WIDE, 1=TELE3X, 2=ULTRA, 3=FRONT */
    ULONG Width;      /* 0 = lens native width, else requested NV12 width */
    ULONG Height;     /* 0 = lens native height, else requested NV12 height */
    ULONG Fps;        /* 0 = 30 */
    ULONG Flags;      /* DADA_ISP_STREAM_FLAG_* */
    ULONG SlotCount;  /* 1..4 (0 = default 3) */
    ULONG TimeoutMs;  /* Open/frame poll timeout (0 = default 2000) */
    ULONG Reserved;
} DADA_ISP_STREAM_OPEN_REQ;

typedef struct _DADA_ISP_STREAM_OPEN_REPLY {
    ULONG Size;
    ULONG Abi;
    ULONG StreamHandle;
    LONG  NtStatus;
    ULONG Step;
    ULONG LensId;
    ULONG Panel;          /* 0=Back, 1=Front */
    ULONG OrientationDeg; /* 90=Back, 270=Front */
    ULONG NativeWidth;
    ULONG NativeHeight;
    ULONG OutputWidth;
    ULONG OutputHeight;
    ULONG OutputStride;
    ULONG OutputFrameBytes;
    ULONG BayerOrder;
    ULONG HasAf;
    ULONG OisMode;
    ULONG ActiveSlotCount;
} DADA_ISP_STREAM_OPEN_REPLY;

typedef struct _DADA_ISP_STREAM_FRAME_REQ {
    ULONG Size;
    ULONG Abi;
    ULONG StreamHandle;
    ULONG TimeoutMs; /* 0 = use open default */
    ULONG Flags;     /* bit0 = header_only; 0x80 (FLASH_SYNC stream only) = force a new strobe */
    ULONG Reserved;
} DADA_ISP_STREAM_FRAME_REQ;

/* Returned via METHOD_OUT_DIRECT at output offset 0; if caller output buffer >=
 * sizeof(DADA_ISP_STREAM_FRAME_REPLY) + FrameBytes, NV12 payload immediately follows
 * at byte offset FrameOffset (= sizeof(DADA_ISP_STREAM_FRAME_REPLY)). */
typedef struct _DADA_ISP_STREAM_FRAME_REPLY {
    ULONG     Size;
    ULONG     Abi;
    ULONG     StreamHandle;
    LONG      NtStatus;
    ULONG     Step;
    ULONG     FrameIndex;
    ULONG     Width;
    ULONG     Height;
    ULONG     Stride;
    ULONG     FrameOffset;
    ULONG     FrameBytes;
    ULONG     SensorPackets;
    ULONG     PairedMatch;
    ULONG     ExpLines;
    ULONG     GainQ8;
    ULONG     GainRQ8;
    ULONG     GainGQ8;
    ULONG     GainBQ8;
    ULONG     VcmDac;
    ULONG     AfState;
    ULONG     AeConverged;
    ULONG     AwbConverged;
    ULONG     AfConverged;
    ULONG     MeanLumaQ8;
    ULONG     Reserved;
    ULONGLONG Sharpness;
    ULONGLONG TimestampUs;
} DADA_ISP_STREAM_FRAME_REPLY;

/* DADA_ISP_STREAM_FRAME_REPLY.Reserved HW ISP execution telemetry flags [7:0]
 * and HwFramesExecuted counter shift [31:16] */
#define DADA_ISP_FRAME_HW_USE_OFE         0x00000001u
#define DADA_ISP_FRAME_HW_USE_IPE         0x00000002u
#define DADA_ISP_FRAME_HW_OFE_EXECUTED    0x00000004u
#define DADA_ISP_FRAME_HW_IPE_EXECUTED    0x00000008u
#define DADA_ISP_FRAME_HW_FLASH_SYNCED    0x00000010u
#define DADA_ISP_FRAME_HW_OIS_ACTIVE      0x00000020u
#define DADA_ISP_FRAME_HW_BLOB_FALLBACK   0x00000040u
#define DADA_ISP_FRAME_HW_AWB_APPLIED     0x00000080u
#define DADA_ISP_FRAME_HW_COUNT_SHIFT     16u

typedef struct _DADA_ISP_STREAM_CLOSE_REQ {
    ULONG Size;
    ULONG Abi;
    ULONG StreamHandle;
    ULONG Reserved;
} DADA_ISP_STREAM_CLOSE_REQ;

typedef struct _DADA_ISP_STREAM_CLOSE_REPLY {
    ULONG Size;
    ULONG Abi;
    ULONG StreamHandle;
    LONG  NtStatus;
    ULONG FramesDelivered;
    ULONG DroppedFrames;
} DADA_ISP_STREAM_CLOSE_REPLY;

/* 0x96F: DADA_ISP_3A_CTRL_IOCTL */
#define DADA_ISP_3A_OP_GET_STATUS         0u
#define DADA_ISP_3A_OP_SET_CTRL           1u
#define DADA_ISP_3A_OP_TRIGGER_AF         2u

#define DADA_ISP_3A_FLAG_SET_AE           0x0001u
#define DADA_ISP_3A_FLAG_SET_AWB          0x0002u
#define DADA_ISP_3A_FLAG_SET_AF           0x0004u

typedef struct _DADA_ISP_3A_REQ {
    ULONG  Size;
    ULONG  Abi;
    ULONG  LensId;
    ULONG  Op;             /* DADA_ISP_3A_OP_* */
    ULONG  AeMode;         /* 0=OFF, 1=AUTO, 2=MANUAL, 3=LOCKED */
    ULONG  AwbMode;        /* 0=OFF, 1=AUTO, 2=MANUAL, 3=LOCKED */
    ULONG  AfMode;         /* 0=OFF, 1=AUTO, 2=MANUAL, 3=LOCKED */
    ULONG  ManualExpLines;
    ULONG  ManualGainQ8;
    ULONG  ManualGainRQ8;
    ULONG  ManualGainGQ8;
    ULONG  ManualGainBQ8;
    ULONG  ManualVcmDac;
    USHORT AfTrigger;
    USHORT Flags;          /* DADA_ISP_3A_FLAG_SET_* (0 = update all domains) */
} DADA_ISP_3A_REQ;

typedef struct _DADA_ISP_3A_REPLY {
    ULONG     Size;
    ULONG     Abi;
    ULONG     LensId;
    LONG      NtStatus;
    ULONG     AeMode;
    ULONG     AwbMode;
    ULONG     AfMode;
    ULONG     ExpLines;
    ULONG     GainQ8;
    ULONG     GainRQ8;
    ULONG     GainGQ8;
    ULONG     GainBQ8;
    ULONG     VcmDac;
    ULONG     AfState;
    ULONG     AfBestDac;
    ULONG     AeConverged;
    ULONG     AwbConverged;
    ULONG     AfConverged;
    ULONG     FrameCount;
    ULONG     MeanLumaQ8;
    ULONGLONG Sharpness;
} DADA_ISP_3A_REPLY;

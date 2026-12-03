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

#define DADA_ISP_CORE_ICP0            0u
#define DADA_ISP_CORE_ICP1            1u
#define DADA_ISP_CORE_BOTH            2u

#define DADA_ISP_SENSOR_WIDE_OVX9100  0u
#define DADA_ISP_SENSOR_TELE_S5KJN5   1u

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
    ULONG SensorIndex; /* 0 = Wide OVX9100, 1 = Tele S5KJN5 */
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
    ULONG Flags;        /* bit0:rx bit1:frame bit2:prime bit3:qos bit4:force2b bit5:crmorder bits[15:8]:dt bits[19:16]:vc */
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
    ULONG CsidVersion;
    ULONG TfeVersion;
    ULONG CsidIrq;
    ULONG CsidRxIrq;
    ULONG TfeIrq;
    ULONG TfeBusIrq;
    ULONG Packets;
    ULONG MeasuredSize;
    ULONG NonZeroBytes;
    ULONG FirstWord0;
    ULONG FirstWord1;
    ULONG FrameSavedOk;
    ULONG PhyRateIndex;
    ULONG CpasRtStatus;
    ULONG CsidShortPkt;
    ULONG CsidLongPkt;
    ULONG CsidRdi0Irq;
    ULONG CsidRdi0Status;
    ULONG TfeWmConsumed;
    ULONG TfeWmFrame;
    ULONG TfeWmFifo;
    ULONG TfeWmClient;
    ULONG TfeOverflow;
    ULONG TfeSizeErr;
    ULONG TfeTopSplitter;
    ULONG CamNocRdiFill;
    ULONG HfTbuOtLow;
    ULONG SmmuCbFsr;
    ULONG SmmuIfeS2cr;
    ULONG ScmQosRet;
    ULONGLONG FramePhys;
    ULONG CsidLongPkt1;
    ULONG CsidCphyPkt;
    ULONG CsidRdi0Err;
    ULONG CsidRdi0Cfg0;
    ULONG SmmuCbCbar;
    ULONG SmmuCbSctlr;
    ULONG SmmuGfsr;
    ULONG SmmuGfsynr0;
    ULONG SmmuGfsynr1;
    ULONG TfeBusIrq1;
    ULONG TfeViolation;
    ULONG TfeWmStatus0;
    ULONG TfeWmStatus1;
    ULONG CpasNrtStatus;
} DADA_ISP_CAPTURE_REPLY;

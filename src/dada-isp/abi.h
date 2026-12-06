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
    ULONG Flags;        /* bit0:rx bit1:frame bit2:prime bit3:qos bit4:force2b bit5:crmorder bit6:cached bit7:nopixstore bits[13:8]:dt bit14:rdiqos bit15:prefetch bits[20:16]:vc bit21:shift256 bit22:ubwc0 bit23:forcehf bit24:nocread bit25:tbu64 bit26:lowpa bit27:evenonly bit28:tbuatos bit29:rton bit30:shdrm bit31:vcrop16 */
    ULONG SettleCount;  /* 0 = use sensor bin / PhyRates default */
    ULONG TimeoutMs;    /* 100..5000 (default 1000) */
    ULONG DataRateMbps; /* 0 = C-PHY default (hdr->data_rate_mbps * 2.28), else explicit Mbps */
    ULONG ExtraFlags;   /* bit0..23:diag bit24:s1pt bit25:s1nc bit26:s1mask3 bit30:s1id */
    ULONG QtbFlags;     /* bit0:qtbinit bit1:qtb18mdp bit2:qtb1p bit3:qtbrestore bit4:noqmip bit5:gemread bit6:gemsync bit7:crmhw */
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
    ULONG Even256NonZero;
    ULONG Odd256NonZero;
    ULONG FirstNonZeroOff;
    ULONG LastNonZeroOff;
    ULONG CsidRdi0Bytes;
    ULONG TfeDebugTop;
    ULONG ScmRdiQosRet;
    ULONG MnocHf0Qos;
    ULONG MnocHf1Qos;
    ULONG SmmuCbFarLo;
    ULONG SmmuCbFsynr0;
    ULONG SmmuCr0;
    ULONG GccHfAxiCbcr;
    ULONG CamccRtAxiCbcr;
    ULONG CamRpmh[5];
    ULONG NocRtErrVld;
    ULONG NocRtErrLog0;
    ULONG NocRtErrLog1;
    ULONG NocRtSbmStat;
    ULONG NocRt4MaxWr;
    ULONG ScmIoStatus;
    ULONG HfTbuStat0;
    ULONG HfTbuStat1;
    ULONGLONG HfTbuPort0Ot;
    ULONGLONG HfTbuPort1Ot;
    ULONG NocRt0MaxWr;
    ULONG NocRt1MaxWr;
    ULONG NocRt2MaxWr;
    ULONG SmmuMdpS2cr;
    ULONG SmmuMdpSctlr;
    ULONG SmmuAltIdCount;
    ULONG SmmuAltIdBank;
    ULONG SmmuAltIdSctlr;
    ULONG Smmu1cMatches;
    ULONG MnocHf0Regs[4]; /* 0x29000, 0x29004, 0x2900C, 0x29010 */
    ULONG MnocHf1Regs[4]; /* 0x2A000, 0x2A004, 0x2A00C, 0x2A010 */
    ULONG NocRtMainCtl;
    ULONG NocRtErrLog0Hi;
    ULONG NocRtErrLog1Hi;
    ULONG NocRtErrLog2Lo;
    ULONG NocRtErrLog2Hi;
    ULONG NocRtErrLog3Lo;
    ULONG NocRtErrLog3Hi;
    ULONG NocRtErrVldBefore;
    ULONG NocRt4MaxWrBefore;
    ULONG NocRt4MaxWrAfterStop;
    ULONGLONG HfTbuPort0Peak;
    ULONGLONG HfTbuPort1Peak;
    ULONG MdpTbuStat0;
    ULONG MdpTbuStat1;
    ULONG TfePwrIso;
    ULONG TfeWmBwLimit;
    ULONG NocRtSbmStatBefore;
    ULONG NocRtSenseBefore;
    ULONG NocRtSenseAfter;
    ULONG NocRt4Regs[8]; /* 0x5200,0x5208,0x5210,0x5230,0x5234,0x5238,0x5240,0x5248 */
    ULONG NocRt4DynAttr; /* 0x5408 */
    ULONG NocNrtErrVld;  /* 0x0AC62010 */
    ULONG HfTbuId;
    ULONG MdpTbuId;
    ULONG SfTbuId;
    ULONG SfTbuStat0;
    ULONG SfTbuStat1;
    ULONG HfTbuAtosStatus;
    ULONGLONG HfTbuAtosPar;
    ULONG SmmuCbActlr;
    ULONG SmmuMdpActlr;
    ULONG SmmuAnyFaultBank;
    ULONG SmmuAnyFaultFsr;
    ULONG SmmuAnyFaultFarLo;
    ULONG SmmuAnyFaultFsynr0;
    ULONG CpasCaps[2];
    ULONG GccRegs[9];
    ULONG CamccRegs[16];
    ULONG MnocSfRegs[5];
    ULONGLONG HfTbuTrace[8];
    ULONGLONG MdpTbuTrace[8];
    ULONG NocRt4MaxWrAfterBusOff;
    ULONG SmmuDumpCount;
    ULONG SmmuDump[16][5];
    ULONG CsidRdi0Camif1;
    ULONG CsidRdi0RupAup;
    ULONG CsidRdi0FrameId;
    ULONG CsidRdi0Measure1;
    ULONG CsidDebugViol;
    ULONG CsidRdi0BytesPong;
    ULONG CsidRdi0Cfg1;
    ULONG CsidRxIrq2;
    ULONG CsidRxIrqMid;
    ULONG CsidUnmapLong0;
    ULONG CsidShortPkt1;
    ULONG CrmCheck[7];
    ULONG HfTbuStat1And;
    ULONG HfTbuStat1Or;
    ULONG Gcc26Extra[8];
    ULONG CpasExtra[8];
    ULONG SmmuSacr;
    ULONG SmmuRouteStatus;
    ULONG Gcc7dBefore[10];
    ULONG Gcc7dAfter[10];
    ULONG ThrottleRt0[8];
    ULONG ThrottleRt1[8];
    ULONG NocRtSbmExtra[4];
    ULONG SmmuS1Bank;
    ULONG SmmuS1CbOff;
    ULONG SmmuS1FsrAfter;
    ULONG SmmuS1FarLo;
    ULONG SmmuS1Fsynr0;
    ULONG SmmuCb4Regs[4];
    ULONGLONG SmmuS1Ttbr0Pa;
    ULONGLONG SmmuS1Iova;
    ULONG QtbCfgBefore[6]; /* mdp(+18,+20), sf(+18,+20), cam_hf(+18,+20) */
    ULONG QtbCfgAfter[4];  /* cam_hf(+18,+20) post-init, cam_hf(+18,+20) post-capture */
    /* v47 read-only CAMNOC_RT timeline (only sampled while CPAS RT Q-channel is accepted) */
    ULONG NocRtSenseAfterQch;      /* 0x300 right after Q-channel accept */
    ULONG NocRtSenseAfterSensor;   /* 0x300 after sensor init, before WM enable */
    ULONG NocRtSenseAfterWm;       /* 0x300 after WM23 enable, before stream-on */
    ULONG NocRtSampleCount;
    ULONG NocRtErrFirstSample;     /* first sample index with ERRVLD=1, MAXULONG if never */
    ULONG NocRtSenseSamples[16];   /* 0x300 */
    ULONG NocRtErrVldSamples[16];  /* 0x010 */
    ULONG NocRt4MaxWrSamples[16];  /* 0x5220 */
    ULONG NocRtSbmSamples[16];     /* 0x248 */
    ULONG TfeWmStatusSamples[16];  /* TFE 0x2480 */
    ULONG GemHf0Regs[5];           /* 0x24133000 + 0x00..0x10 */
    ULONG GemHf1Regs[5];           /* 0x241B3000 + 0x00..0x10 */
    ULONG MnocHf0Ext[5];           /* 0x017A9000 + 0x18,0x20,0x24,0x40,0x48 */
    ULONG MnocHf1Ext[5];           /* 0x017AA000 + 0x18,0x20,0x24,0x40,0x48 */
    ULONG GemHf0Ext[5];            /* 0x24133000 + 0x18,0x20,0x24,0x40,0x48 */
    ULONG GemHf1Ext[5];            /* 0x241B3000 + 0x18,0x20,0x24,0x40,0x48 */
    ULONG MnocErrRegs[18];         /* 0x01782000 ERL(0x00..0x3C) + SBM(0x200..0x248) + post_init(0x2008,0x2088) */
} DADA_ISP_CAPTURE_REPLY;

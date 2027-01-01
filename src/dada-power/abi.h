/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_POWER_ABI_H
#define DADA_POWER_ABI_H

#ifdef _KERNEL_MODE
#include <ntddk.h>
typedef UCHAR dp_u8;
typedef USHORT dp_u16;
typedef ULONG dp_u32;
typedef LONG dp_i32;
typedef ULONGLONG dp_u64;
#else
#include <stdint.h>
typedef uint8_t dp_u8;
typedef uint16_t dp_u16;
typedef uint32_t dp_u32;
typedef int32_t dp_i32;
typedef uint64_t dp_u64;
#endif

#define DADA_POWER_ABI_VERSION          4u

/* IOCTLs on \\.\DadaPower (\Device\DadaPower) */
#define DADA_POWER_PROBE_IOCTL          0x80022000u
#define DADA_POWER_SC8585_WAKE_IOCTL    0x80022004u
#define DADA_POWER_STATUS_IOCTL         0x80022008u
#define DADA_POWER_CTRL_IOCTL           0x8002200Cu
#define DADA_POWER_MCA_IOCTL            0x80022010u
#define DADA_POWER_DP_IOCTL             0x80022014u
#define DADA_POWER_DP_VIDEO_IOCTL       0x80022018u
#define DADA_POWER_USB_DIAG_IOCTL       0x8002201Cu

enum {
    DADA_DP_VID_OP_PROBE_EDID   = 0,
    DADA_DP_VID_OP_ENABLE_VIDEO = 1,
    DADA_DP_VID_OP_DISABLE      = 2,
    DADA_DP_VID_OP_STATUS       = 3,
    DADA_DP_VID_OP_DIAG_DUMP    = 4
};

typedef struct {
    dp_u32 Version;
    dp_u32 Op;
    dp_u32 ReverseCc2; /* 0=auto from PD_MCA ccOrient, 1=CC1(normal), 2=CC2(reverse) */
    dp_u32 Lanes;      /* 0=auto */
    dp_u32 Width;
    dp_u32 Height;
    dp_u32 RefreshHz;
    dp_u32 PixelClockKhz;
    dp_u32 HBlank;
    dp_u32 HSyncOffset;
    dp_u32 HSyncWidth;
    dp_u32 VBlank;
    dp_u32 VSyncOffset;
    dp_u32 VSyncWidth;
    dp_u32 HSyncPositive;
    dp_u32 VSyncPositive;
} DADA_POWER_DP_VIDEO_REQ;

typedef struct {
    dp_u32 Size;
    dp_u32 Version;
    dp_u32 Op;
    dp_u32 Ok;
    dp_u32 Connected;
    dp_u32 VideoActive;
    dp_u32 CcOrient;
    dp_u32 LinkRateMbps;
    dp_u32 ActiveLanes;
    dp_u32 LtCrDone;
    dp_u32 LtEqDone;
    dp_u32 MainlinkReady;
    dp_u32 IntrStatus2;
    dp_u32 EdidValid;
    dp_u32 EdidLen;
    dp_u32 HActive;
    dp_u32 VActive;
    dp_u32 HBlank;
    dp_u32 HSyncOffset;
    dp_u32 HSyncWidth;
    dp_u32 VBlank;
    dp_u32 VSyncOffset;
    dp_u32 VSyncWidth;
    dp_u32 HSyncPositive;
    dp_u32 VSyncPositive;
    dp_u32 PixelClockKhz;
    dp_u32 RefreshHz;
    dp_u8  Edid[256];
} DADA_POWER_DP_VIDEO_REP;

enum {
    DADA_DP_OP_PROBE        = 0,
    DADA_DP_OP_SELFTEST_PLL = 1,
    DADA_DP_OP_SELFTEST_SBU = 2,
    DADA_DP_OP_ENABLE_TPG   = 3,
    DADA_DP_OP_DISABLE      = 4,
    DADA_DP_OP_DUMP_DPCD    = 5
};

typedef struct {
    dp_u32 Version;
    dp_u32 Op;
    dp_u32 ReverseCc2;
    dp_u32 Lanes;
} DADA_POWER_DP_REQ;

typedef struct {
    dp_u32 Size;
    dp_u32 Version;
    dp_u32 Op;
    dp_u32 Ok;

    /* WCD939x@0e SBU AUX switch (I2C3 / QUP1_SE3) */
    dp_u32 WcdPresent;
    dp_u32 WcdResetGpioHigh;
    dp_u8  WcdSwEnable403;
    dp_u8  WcdSwSelect404;
    dp_u8  WcdUsbSsCntl419;
    dp_u8  WcdDispAuxpCtl081;
    dp_u32 SbuTestCc1;
    dp_u32 SbuTestCc2;

    /* Power domains & clocks */
    dp_u32 DispDomainOn;
    dp_u32 UsbPhyDomainOn;
    dp_u32 GccUsb30Gdscr;
    dp_u32 GccUsb3PhyGdscr;
    dp_u32 DispccMdssGdscr;
    dp_u32 DispccAhbCbcr;
    dp_u32 DispccAuxCbcr;
    dp_u32 DispccLinkCbcr;
    dp_u32 DispccPixelCbcr;

    /* MDSS DP Controller & QMP DP PHY */
    dp_u32 DpHwVersion;
    dp_u32 DpAuxStatus;
    dp_u32 DpHpdIntStatus;
    dp_u32 QmpComMode00;
    dp_u32 QmpDpPhyRev;
    dp_u32 QmpDpPhyStatus;

    /* QMP DP PLL lock self-test (RBR=bit0, HBR=bit1, HBR2=bit2) */
    dp_u32 PllLockMask;
    dp_u32 PllCReady[3];
    dp_u32 PllCmnStatus[3];
    dp_u32 PllPhyStatus[3];

    /* Sink DPCD / EDID / Link Training (populated during ENABLE_TPG with sink attached) */
    dp_u32 DpcdValid;
    dp_u32 DpcdMaxRateMbps;
    dp_u32 DpcdMaxLanes;
    dp_u32 EdidValid;
    dp_u32 EdidWidth;
    dp_u32 EdidHeight;
    dp_u32 EdidPclkKhz;
    dp_u32 LtCrDone;
    dp_u32 LtEqDone;
} DADA_POWER_DP_REP;

typedef struct {
    dp_u32 Version;
    dp_u32 IsWrite;
    dp_u32 PropId;
    dp_u32 DataLen;
    dp_u8  Data[96];
} DADA_POWER_MCA_REQ;

typedef struct {
    dp_u32 Ok;
    dp_u32 RemoteRc;
    dp_u32 PropId;
    dp_u32 Reserved;
    dp_u8  Data[96];
} DADA_POWER_MCA_REP;

/* Flags in DADA_POWER_PROBE_REQ */
#define DADA_PROBE_FLAG_WAKE_SC8585     0x00000001u

/* Control commands in DADA_POWER_CTRL_REQ */
#define DADA_CTRL_CMD_NOP               0u
#define DADA_CTRL_CMD_SET_AUTO_BUCK     1u
#define DADA_CTRL_CMD_SET_SUSPEND       2u
#define DADA_CTRL_CMD_FORCE_RESYNC      3u
#define DADA_CTRL_CMD_FORCE_ORIENT      4u  /* 0=auto, 1=CC1(normal), 2=CC2(reverse) */
#define DADA_CTRL_CMD_SET_OTG_BOOST     5u  /* 0=off, 1=on */
#define DADA_CTRL_CMD_SET_FAST_CHG      6u  /* 0=off, 1=on */
#define DADA_CTRL_CMD_SET_WLS_CHG       7u  /* 0=off, 1=on */

/* JEITA zones reported in DADA_POWER_STATUS_REP */
#define DADA_JEITA_UNKNOWN              0u
#define DADA_JEITA_COLD_STOP            1u  /* < 0.0 C */
#define DADA_JEITA_COOL_LOW             2u  /* 0.0 .. 5.0 C */
#define DADA_JEITA_COOL_MID             3u  /* 5.0 .. 10.0 C */
#define DADA_JEITA_COOL_HIGH            4u  /* 10.0 .. 15.0 C */
#define DADA_JEITA_NORMAL               5u  /* 15.0 .. 45.0 C */
#define DADA_JEITA_WARM_LOW             6u  /* 45.0 .. 48.0 C */
#define DADA_JEITA_WARM_HIGH            7u  /* 48.0 .. 55.0 C */
#define DADA_JEITA_HOT_STOP             8u  /* >= 55.0 C */

#define DADA_PD_MAX_PDOS                7u

typedef struct {
    dp_u32 Version;
    dp_u32 Flags;
} DADA_POWER_PROBE_REQ;

typedef struct {
    dp_u32 Version;
    dp_u32 Cmd;
    dp_u32 Value;
    dp_u32 Reserved;
} DADA_POWER_CTRL_REQ;

typedef struct {
    dp_i32 MinVoltMv;
    dp_i32 MaxVoltMv;
    dp_i32 MaxCurrMa;
} DADA_PD_PDO;

typedef struct {
    dp_u32 Size;
    dp_u32 Version;
    dp_u32 TickCount;
    dp_u32 WorkerRunning;

    /* PMIC GLINK & Sync Status */
    dp_u32 PmicOpen;
    dp_u32 PmicAcked;
    dp_u32 PmicRcid;
    dp_u32 PmicRemoteFree;
    dp_u32 SyncDone;
    dp_u32 SyncErrors;
    dp_u32 AsyncRxCount;
    dp_u32 LastNotifyType;
    dp_i32 LastNotifyVal;
    dp_u32 BoostNotifyCount;
    dp_u32 Sc8585Present;
    dp_u32 Sc8585OvpGateEn;

    /* Battery Gauge (from \Device\DadaBattery or ADSP fallback) */
    dp_u32 GaugeSource;             /* 0=none, 1=DadaBattery, 2=ADSP */
    dp_u32 GaugeValid;
    dp_u32 VbatMv;
    dp_i32 IbatMa;
    dp_u32 Soc;
    dp_i32 TbatDeciC;               /* tenths of deg C (e.g. 305 = 30.5 C) */

    /* MCA SubPMIC Live Telemetry */
    dp_i32 UsbOnline;
    dp_i32 UsbRealType;             /* enum xm_charger_type */
    dp_i32 BusVoltMv;
    dp_i32 BusCurrMa;
    dp_i32 VsysVoltMv;
    dp_i32 ChgStatus;
    dp_i32 ChgType;
    dp_i32 AdspIclMa;
    dp_i32 AdspTermVoltMv;
    dp_i32 AdspTermCurrMa;
    dp_i32 OtgBoostEnStat;
    dp_i32 OtgGateEnStat;
    dp_i32 WlsCurrMa;

    /* PD & Type-C Live Telemetry (owner=0x800a, 0x210xx) */
    dp_i32 PdDataRole;              /* 0x2100c */
    dp_i32 PdCurrentState;          /* 0x2100d */
    dp_i32 TypecMode;               /* 0x21015 */
    dp_i32 TypecCcOrient;           /* 0x21016 */
    dp_i32 OtgPlugin;               /* 0x21020 */
    dp_i32 SnkSrcMode;              /* 0x21022 */
    dp_i32 CcStatus;                /* 0x21023 */
    dp_i32 PpsMaxPowerW;            /* 0x2101b */
    dp_u32 PdoValid;
    DADA_PD_PDO Pdos[DADA_PD_MAX_PDOS];

    /* Buck Policy & Applied State */
    dp_u32 AutoBuckEnabled;
    dp_u32 ManualSuspend;
    dp_u32 JeitaZone;
    dp_u32 PolicyEnableChg;
    dp_u32 PolicySuspend;
    dp_i32 PolicyIclMa;
    dp_i32 PolicyIchgMa;
    dp_i32 PolicyVtermMv;
    dp_i32 PolicyItermMa;
    dp_i32 PolicyVindpmMv;
    dp_u32 BuckApplyCount;
    dp_u32 BuckWriteErrors;

    /* Phase 3: Type-C USBC_PAN + UCSI + PHY + SMMU State */
    dp_u32 PanEnSent;
    dp_u32 PanNotifyCount;
    dp_u32 PanOrient;               /* raw: 0=CC1, 1=CC2, 2=NONE, 0xff=unset */
    dp_u32 PanMuxCtrl;              /* 0=NONE, 1=USB3, 2=DP4LN, 3=USB3_DP */
    dp_u32 PanSvid;
    dp_u32 UcsiInitDone;
    dp_u32 UcsiValid;
    dp_u32 UcsiCci;
    dp_u32 UcsiConnStatus;          /* raw ConnectorStatusFlags (16-bit) */
    dp_u32 UcsiConnected;           /* 0 or 1 */
    dp_u32 UcsiPowerDir;            /* 0=Consumer(Sink), 1=Provider(Source/OTG) */
    dp_u32 UcsiPartnerType;         /* 1=DFP, 2=UFP, ... */
    dp_u32 UcsiRdo;

    dp_u32 UsbSmmuSlot;
    dp_u32 UsbSmmuSmr;
    dp_u32 UsbSmmuS2cr;
    dp_u32 UsbSmmuAdded;

    dp_u32 Eusb2HostApplied;
    dp_u32 Eusb2ForceEnE8;
    dp_u32 Eusb2ForceValED;
    dp_u32 QscratchHsPhyCtrl;       /* 0x0A6F8810 */
    dp_u32 QscratchSsPhyCtrl;       /* 0x0A6F8830 */
    dp_u32 GccUsb30Gdscr;           /* 0x00139004 */
    dp_u32 GccUsb3PhyGdscr;
    dp_u32 QmpAccessible;
    dp_u32 QmpModeCtrl00;           /* 0x088e8000 + 0x00 */
    dp_u32 QmpResetOvrd10;          /* 0x088e8000 + 0x10 */
    dp_u32 QmpTypecCtrl1C;          /* 0x088e8000 + 0x1c */
    dp_u32 QmpPcsStatus;            /* 0x088e8000 + 0x1e44 */
    dp_u32 ActiveOrient;            /* 0=unknown, 1=CC1(normal), 2=CC2(reverse) */
    dp_u32 OrientSwitchCount;
    dp_u32 XhciPortSc1;
    dp_u32 XhciPortSc2;

    /* Phase 4: Wired Fast Charging (PD 9V + PD PPS + SC8585 2:1 CP) */
    dp_u32 FastChgEnabled;
    dp_u32 FastChgState;            /* 0=IDLE, 1=PD9V, 2=PPS_PREP, 3=CP_ACTIVE, 4=LOCKOUT */
    dp_u32 FastChgRatio;            /* 0=none/buck, 2=SC8585 2:1, 4=SC8585 4:1 (65-85W) */
    dp_u32 FastChgFaultReason;
    dp_u32 FastChgReqPpsMv;
    dp_u32 FastChgReqPpsMa;
    dp_u32 CpSwitching;
    dp_u32 CpVbusMv;
    dp_u32 CpIbusMa;
    dp_u32 CpVbatMv;
    dp_i32 CpTdieC;
    dp_u32 CpFaultReg13;

    /* Phase 5: Wireless Charging (NU1652@41 + SC8585 WPCGATE + ADSP WLS) */
    dp_u32 WlsEnabled;
    dp_u32 WlsPowerGood;            /* GPIO57 pwr-det-int */
    dp_u32 WlsCommOk;
    dp_u32 WlsFodApplied;
    dp_u32 WlsWpcGateEn;
    dp_u32 WlsVoutMv;
    dp_u32 WlsVrectMv;
    dp_u32 WlsIoutMa;
    dp_u32 WlsTempC;
    dp_u32 WlsPowerMode;
    dp_u32 WlsTxMaxPowerW;
    dp_u32 WlsAdapterType;
    dp_i32 WlsAppliedIclMa;
} DADA_POWER_STATUS_REP;

typedef struct {
    dp_u32 Size;
    dp_u32 Version;

    /* GPIO snapshots (raw CTL and IN_OUT words for key power GPIOs) */
    dp_u32 Gpio57Ctl, Gpio57Io;     /* NU1652 pwr-det-int */
    dp_u32 Gpio68Ctl, Gpio68Io;     /* SC8585 cp-int */
    dp_u32 Gpio69Ctl, Gpio69Io;     /* NU1652 rx-int */
    dp_u32 Gpio94Ctl, Gpio94Io;     /* NU1652 sleep-rx-gpio */
    dp_u32 Gpio110Ctl, Gpio110Io;   /* SC8585 cp-nlpm-gpio */
    dp_u32 Gpio196Ctl, Gpio196Io;   /* NU1652 hall-int2 */

    /* I2C5 (QUP1 SE5, GPIO 52/53): BQ27Z561@55, SC8585@6e, HL7603@77 */
    dp_u32 I2c5SeStatus;
    dp_u32 Bq27Ok;
    dp_u32 Bq27VoltageMv;
    dp_i32 Bq27CurrentMa;
    dp_u32 Bq27Soc;
    dp_u32 Bq27TempDk;

    dp_u32 Sc8585Ok;
    dp_u32 Sc8585Err;
    dp_u8  Sc8585DeviceId;          /* reg 0x6E: expect 0x85 */
    dp_u8  Sc8585Regs00_17[24];     /* regs 0x00..0x17 */
    dp_u8  Sc8585Pad[3];

    dp_u32 Hl7603Ok;
    dp_u32 Hl7603Err;
    dp_u8  Hl7603Regs00_07[8];

    /* I2C11 (QUP2 SE3, GPIO 12/13): NU1652@41 (16-bit reg addr) */
    dp_u32 I2c11SeStatus;
    dp_u32 Nu1652Ok;
    dp_u32 Nu1652Err;
    dp_u8  Nu1652Regs00_0F[16];
    dp_u8  Nu1652Regs20_2F[16];
    dp_u8  Nu1652Regs60_63[4];

    /* SPMI v7.2 PMIH010x SID 7 */
    dp_u32 SpmiVersion;
    dp_u32 Eusb2Apid;
    dp_u32 Eusb2Owner;
    dp_u32 Eusb2Ok;
    dp_u8  Eusb2Status08;
    dp_u8  Eusb2EnCtl46;
    dp_u8  Eusb2Tune50_5B[12];
    dp_u8  Eusb2Pad[2];

    dp_u32 PmihGpioApid[3];         /* SID 7 GPIO 8 (0x78f), 9 (0x790), 10 (0x791) */
    dp_u32 PmihGpioOwner[3];
    dp_u8  PmihGpioStatus[3];       /* reg 0x08 */
    dp_u8  PmihGpioMode[3];         /* reg 0x40 */
    dp_u8  PmihGpioOut[3];          /* reg 0x44 */
    dp_u8  PmihGpioEn[3];           /* reg 0x46 */

    /* DWC3 @ 0x0A600000 read-only snapshot */
    dp_u32 Dwc3Mapped;
    dp_u32 Dwc3Gsnpsid;             /* 0xC120 */
    dp_u32 Dwc3Gctl;                /* 0xC110 */
    dp_u32 Dwc3Gsts;                /* 0xC118 */
    dp_u32 Dwc3Gusb2PhyCfg;         /* 0xC200 */
    dp_u32 Dwc3Gusb3PipeCtl;        /* 0xC2C0 */
    dp_u32 Dwc3Dctl;                /* 0xC704 */
    dp_u32 Dwc3Dsts;                /* 0xC70C */
    dp_u32 XhciUsbCmd;              /* 0x0020 */
    dp_u32 XhciUsbSts;              /* 0x0024 */
    dp_u32 XhciPortSc1;             /* 0x0420 (USB2) */
    dp_u32 XhciPortSc2;             /* 0x0430 (USB3) */
} DADA_POWER_PROBE_REP;

typedef struct {
    dp_u32 Size;
    dp_u32 Version;
    dp_u32 Usb30PwrOn;
    dp_u32 Usb3PhyPwrOn;
    /* GCC USB3/PHY clocks & resets */
    dp_u32 GccUsb30Gdscr;           /* 0x39004 */
    dp_u32 GccMasterCbcr;           /* 0x39018 */
    dp_u32 GccSleepCbcr;            /* 0x39028 */
    dp_u32 GccMockUtmiCbcr;         /* 0x3902C */
    dp_u32 GccPhyAuxCbcr;           /* 0x39064 */
    dp_u32 GccPhyComAuxCbcr;        /* 0x39068 */
    dp_u32 GccPhyPipeCbcr;          /* 0x3906C */
    dp_u32 GccPhyPipeSrc;           /* 0x39070 */
    dp_u32 GccCfgNocCbcr;           /* 0x3908C */
    dp_u32 GccAggreCbcr;            /* 0x39090 */
    dp_u32 GccUsb3PhyGdscr;         /* 0x50018 */
    dp_u32 GccQusb2Bcr;             /* 0x12000 */
    dp_u32 GccUsb30Bcr;             /* 0x39000 */
    dp_u32 GccUsb3DpPhyBcr;         /* 0x50008 */
    dp_u32 GccUsb3PhyBcr;           /* 0x50014 */
    /* QSCRATCH @ 0x0A6F8800 */
    dp_u32 QscratchGeneralCfg;      /* 0x0008 */
    dp_u32 QscratchHsPhyCtrl;       /* 0x0010 */
    dp_u32 QscratchSsPhyCtrl;       /* 0x0030 */
    /* DWC3 @ 0x0A600000 */
    dp_u32 Dwc3CapLen;              /* 0x0000 */
    dp_u32 Dwc3HcsParams1;          /* 0x0004 */
    dp_u32 Dwc3Off20;               /* 0x0020 */
    dp_u32 Dwc3Off24;               /* 0x0024 */
    dp_u32 Dwc3Off30;               /* 0x0030 */
    dp_u32 Dwc3Off34;               /* 0x0034 */
    dp_u32 Dwc3Port420;             /* 0x0420 */
    dp_u32 Dwc3Port430;             /* 0x0430 */
    dp_u32 Dwc3Port440;             /* 0x0440 */
    dp_u32 Dwc3Gctl;                /* 0xC110 */
    dp_u32 Dwc3Gusb2PhyCfg;         /* 0xC200 */
    dp_u32 Dwc3Gusb3PipeCtl;        /* 0xC2C0 */
    /* M31 eUSB2 PHY @ 0x088E3000 & EUD */
    dp_u32 M31Valid;
    dp_u32 M31UtmiCtrl0;            /* 0x03C */
    dp_u32 M31UtmiCtrl5;            /* 0x050 */
    dp_u32 M31HsPhyCtrlCommon0;     /* 0x054 */
    dp_u32 M31HsPhyCtrl2;           /* 0x064 */
    dp_u32 M31Cfg0;                 /* 0x094 */
    dp_u32 M31FselSel;              /* 0x0B8 */
    dp_u32 M31Cfg1;                 /* 0x154 */
    dp_u32 EudEnable;               /* 0x088E2000 */
    /* QMP v8 USB3 PCS @ 0x088E8000 */
    dp_u32 QmpComMode;              /* 0x0000 */
    dp_u32 QmpComPd;                /* 0x0008 */
    dp_u32 QmpComTypec;             /* 0x0010 */
    dp_u32 QmpComRstOvrd;           /* 0x001C */
    dp_u32 QmpPcsSwReset;           /* 0x1E00 */
    dp_u32 QmpPcsStatus1;           /* 0x1E14 */
    dp_u32 QmpPcsPdCtrl;            /* 0x1E40 */
    dp_u32 QmpPcsStartCtrl;         /* 0x1E44 */
    dp_u32 QmpPcsAon;               /* 0x2000 */
} DADA_POWER_USB_DIAG_REP;

#endif

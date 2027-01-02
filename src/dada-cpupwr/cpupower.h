#pragma once
#include <ntifs.h>
#define PEP_KERNEL_INFORMATION_VERSION 3
#include <pepfx.h>
#include "policy.h"
#include "recovery.h"

#define SM_CPU_SUSPEND 0xC4000001u
#define SM_PSCI_VERSION 0x84000000u
#define SM_PSCI_FEATURES 0x8400000Au
#define SM_PSCI_SET_SUSPEND_MODE 0x8400000Fu
#define SM_PSCI_C4_STATE 0x00000004u
#define SM_PSCI_CL5_STATE 0x01000054u
#define SM_PSCI_SS3_STATE 0x0200C354u

typedef struct {
    ULONG Count, Words[120];
} SM_REPLY;
typedef struct {
    ULONG Number;
    POHANDLE KernelHandle;
} SM_CORE;
/* SystemProcessorPerformanceInformation: cumulative CPU times in 100 ns. */
typedef struct {
    ULONGLONG Idle, Kernel, User, Reserved[2];
    ULONG Interrupts;
} SM_CPU_TIME;
C_ASSERT(sizeof(SM_CPU_TIME) == 48);
NTSYSAPI NTSTATUS NTAPI ZwQuerySystemInformation(ULONG information, PVOID buffer, ULONG length,
                                                 PULONG returned);
typedef struct {
    ULONG Count;
    ULONG RespMask; /* bit i = 1 -> CMD_MSGID_RESP_REQ (0x10108), 0 -> NOACK (0x10008) */
    ULONG WaitMask; /* bit i = 1 -> CMD_WAIT_FOR_CMPL (complete=1), 0 -> complete=0 */
    ULONG Addr[16];
    ULONG Data[16];
} SM_TCS_PLAN;

typedef struct {
    PUCHAR CmdDb, Rsc, Pdc, RpmhStats;
    ULONG RscMajor;
    ULONG PdcVersion, PdcPin1Cfg, PdcPin1Armed;
    ULONG Sh0Addr, Sh0Unit, Sh0Width;
    ULONG Mc0Addr, Mc0Unit, Mc0Width;
    ULONG AcvAddr;
    volatile LONG Mode;
    volatile LONG ForceRefresh;
    volatile LONG RscBusy;
    ULONG Available;
    ULONG InitTried;
    ULONG CurrentTier;
    ULONG TargetTier;
    ULONG Sh0Vote, Mc0Vote, AcvVote;
    ULONG AcvRelease;
    ULONG UpStreak;
    ULONG VotesOk, VotesFail, SkipsBusy;
    NTSTATUS LastStatus;
    ULONGLONG DownSince;
    ULONGLONG ZeroSince;
    ULONGLONG LastVoteTime;
    /* Atomic last-CPU apps-pc RPMh Sleep/Wake TCS state (matches upstream rpmh-rsc.c) */
    volatile LONG SleepMode;    /* 0=off, 1=MM0 proof, 2=CXPC, 3=CXPC+XO */
    volatile LONG SleepPlanGen; /* odd=updating, even=published */
    ULONG SleepFlushedGen;
    ULONG SleepPlanMode;
    ULONG SleepApplied;         /* currently flushed level in TCS 3..6 (0..3) */
    ULONG SleepEnters;
    ULONG SleepExits;
    ULONG SleepFails;
    ULONG SleepTcsMask;         /* bitmask of TCS 3..6 currently enabled (bits 0..3) */
    ULONG ArcAddr[5];           /* 0=xo, 1=cx, 2=mx, 3=mxc, 4=mmcx */
    ULONG ArcOrig[5];
    ULONG BcmAddr[9];           /* 0=SH1,1=SN0,2=SN2,3=SN4,4=MM0,5=CN0,6=CN1,7=IP0,8=QUP1 */
    ULONG BcmOrig[9];
    ULONG Mc4Addr, Sh5Addr;     /* Android sleep-set BCMs: MC4 (0x5005c), SH5 (0x50060) */
    ULONG VrmAddr[5];           /* 0=clka8, 1=ldof1, 2=ldog3, 3=ldoj1, 4=ldoi3 */
    SM_TCS_PLAN Plan[4];        /* 0=TCS3(SLP0), 1=TCS4(SLP1), 2=TCS5(WAK0), 3=TCS6(WAK1) */
    BOOLEAN SleepBaselineReady;
    ULONG UfsAutoHibern8;
    ULONG UfsAhitApplied;
    PUCHAR UfsGdsc;             /* 0x00177000 (1 page RO) for UFS_PHY_GDSC PWR_ON interlock */
    PUCHAR Pcie0Gdsc;           /* 0x0016B000 (1 page RO) for PCIE_0_GDSC PWR_ON interlock */
    PUCHAR Gcc52;               /* 0x00152000 (1 page RW) for screen-off QUP1/CE1 clock gate */
    PUCHAR GccQup;              /* 0x00123000 (1 page RW) for QUP1 M/S AHB HWCG */
    PUCHAR TcsrUsb;             /* 0x0F206000 (2 pages RW) for tcsr_usb2/usb3_clkref_en */
    PUCHAR UsbPrimGdsc;         /* 0x00139000 (1 page RO) for USB30_PRIM_GDSC PWR_ON check */
    PUCHAR UsbPhyGdsc;          /* 0x00150000 (1 page RW) for USB3_PHY_GDSC screen-off collapse */
    ULONG UsbPhyGated;
    ULONG SavedTcsrUsb2;
    ULONG SavedTcsrUsb3;
    ULONG SavedUsbPhyGdsc;
    ULONGLONG DisplayOffSince;
    ULONG ScreenOffBcmsUnvoted;
    ULONG SavedGcc52000;
    volatile LONG QupGateLock;
    volatile LONG QupGated;
    ULONG SavedGcc52008;
    ULONG SavedGcc52010;
} SM_DDR;
typedef struct {
    PUCHAR Mailbox, Doorbell;
    ULONG Token;
    SM_CORE Core[8];
    volatile LONG RegisteredMask, Fault, Stopping, Retention, DisplayOn, BoostWake;
    volatile LONG RetentionEntries, RetentionRejects;
    volatile LONG PsciBounceCount[8], PsciBounceSkipped[8], PsciBounceStreak[8];
    ULONGLONG PsciBounceUntil[8];
    volatile LONG LastBounceState, LastBounceDt, LastBounceCpu;
    volatile LONG ClusterIdleMask; /* bit 0 = Perf (D0), bit 1 = Prime (D1) */
    volatile LONG ClusterCl5Cores[2];
    volatile LONG ClusterIdleEntries[2], ClusterIdleTests[2], ClusterIdleDenied, ClusterIdleRejects;
    volatile LONG ClusterIdleLastErr;
    ULONG ClusterIdleLatency;
    ULONG PlatformIdleSupported;
    ULONG PlatformStateCount;
    ULONG PlatformIdleMode;
    volatile LONG PlatformIdleEnabled;
    volatile LONG AppsPcEnabled;
    volatile LONG AllCoresIdleMask;
    volatile ULONGLONG CoreWakeupCycles[8];
    volatile LONG PlatformIdleTests, PlatformIdlePreExec, PlatformIdleComplete, ResidencyQueries;
    volatile LONG AppsPcAttempts, AppsPcEntries, AppsPcDenied, AppsPcRejects, AppsPcLastErr;
    PUCHAR Gicr;
    volatile LONG GicrWakeFixes;
    volatile LONG64 PlatformIdleResidency100ns, PlatformIdleTransitions;
    ULONGLONG SystemLatency;
    ULONG PsciVersion;
    LONG PsciSuspendFeatures, PsciSetModeFeatures;
    PVOID DisplayPowerHandle;
    BOOLEAN DisplayPowerTried;
    ULONG NominalKhz[2];
    volatile LONG Applied[2];
    volatile LONG Desired[2];
    volatile LONG Ceiling[2];
    ULONG Busy[2];
    SM_CPU_TIME Previous[8];
    ULONGLONG LastSample;
    KEVENT Wake;
    PETHREAD Thread;
    PDEVICE_OBJECT ControlDevice;
    BOOLEAN ShutdownRegistered;
    PUCHAR Thermal[2];
    volatile LONG CoolingBand[2];
    ULONGLONG CoolingSince[2];
    BOOLEAN Runtime, PluginRegistered, LinkCreated;
    NTSTATUS InitStatus, LastResult;
    ULONG Queries, Sets, LastCommand, LastDomain, LastIndex;
    ULONG ObservedLevel[2], ObservedKhz[2], FirmwareKhz[2][16];
    LONG Temperature[2];
    ULONG SensorMask[2];
    LONG SensorTemperature[2][16];
    SM_RECOVERY Recovery;
    LONG LastFirmwareStatus, ErrorFirmwareStatus;
    ULONG Errors, ErrorCommand, ErrorDomain, ErrorIndex;
    NTSTATUS ErrorResult;
    ULONGLONG LastObservation;
    SM_DDR Ddr;
} SM_CONTEXT;
extern SM_CONTEXT Sm;

NTSTATUS SmScmiInitialize(VOID);
VOID SmScmiClose(VOID);
NTSTATUS SmScmiRequest(ULONG command, ULONG domain, ULONG index, SM_REPLY *reply);
NTSTATUS SmScmiSet(ULONG domain, ULONG index);
LONG SmPsci(ULONG function, ULONG state);
VOID SmRequestPerf(ULONG domain, ULONG desired, ULONG ceiling);
VOID SmWake(VOID);
ULONGLONG SmPollInterval100ns(VOID);
VOID SmThermalInitialize(VOID);
VOID SmThermalClose(VOID);
VOID SmThermalUpdate(VOID);
ULONG SmEffectiveCeiling(ULONG domain);
VOID SmDdrInitialize(VOID);
VOID SmDdrUpdate(VOID);
VOID SmDdrShutdownRestore(VOID);
VOID SmDdrClose(VOID);
VOID SmDdrSetMode(ULONG mode);
VOID SmDdrSetSleepMode(ULONG mode);
BOOLEAN SmDdrPrepareAppsPcAtomic(VOID);
VOID SmDdrRestoreQupAtomic(VOID);
NTSTATUS SmObserve(VOID);
VOID SmRecordError(ULONG command, ULONG domain, ULONG index, NTSTATUS result, LONG firmware);
ULONG SmReadRuntimeMode(PUNICODE_STRING);
ULONG SmReadUlongParam(PCWSTR name, ULONG fallback);
NTSTATUS SmCreateControlDevice(PDRIVER_OBJECT);
VOID SmDeleteControlDevice(PDRIVER_OBJECT);
VOID SmInitRecord(NTSTATUS);
DRIVER_DISPATCH SmCreateClose;
DRIVER_DISPATCH SmControl;
PEPCALLBACKNOTIFYDPM SmDeviceNotification;
PEPCALLBACKNOTIFYPPM SmProcessorNotification;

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
    PUCHAR CmdDb, Rsc;
    ULONG RscMajor;
    ULONG Sh0Addr, Sh0Unit, Sh0Width;
    ULONG Mc0Addr, Mc0Unit, Mc0Width;
    ULONG AcvAddr;
    volatile LONG Mode;
    volatile LONG ForceRefresh;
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
} SM_DDR;
typedef struct {
    PUCHAR Mailbox, Doorbell;
    ULONG Token;
    SM_CORE Core[8];
    volatile LONG RegisteredMask, Fault, Stopping, Retention, DisplayOn, BoostWake;
    volatile LONG RetentionEntries, RetentionRejects;
    volatile LONG PsciBounceCount[8], PsciBounceSkipped[8], PsciBounceStreak[8];
    ULONGLONG PsciBounceUntil[8];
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
    volatile LONG PlatformIdleTests, PlatformIdlePreExec, PlatformIdleComplete, ResidencyQueries;
    volatile LONG AppsPcAttempts, AppsPcEntries, AppsPcDenied, AppsPcRejects, AppsPcLastErr;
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
VOID SmDdrClose(VOID);
VOID SmDdrSetMode(ULONG mode);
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

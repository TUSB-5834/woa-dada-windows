/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_SENSORS_ABI_H
#define DADA_SENSORS_ABI_H

#ifdef _KERNEL_MODE
#include <ntddk.h>
typedef UCHAR ds_u8;
typedef USHORT ds_u16;
typedef ULONG ds_u32;
typedef LONG ds_i32;
typedef ULONGLONG ds_u64;
typedef LONGLONG ds_i64;
#else
#include <stdint.h>
typedef uint8_t ds_u8;
typedef uint16_t ds_u16;
typedef uint32_t ds_u32;
typedef int32_t ds_i32;
typedef uint64_t ds_u64;
typedef int64_t ds_i64;
#endif

/* Xiaomi 15 (dada) ADSP FastRPC compute-cb@1 uses context bank reg=<3> (SIDs 0x1003/0x1043). */
#define DADA_FASTRPC_CB_SID      3ULL
#define DADA_FASTRPC_SID_OFFSET  (DADA_FASTRPC_CB_SID << 32)

/* IOCTLs served on \\.\DadaSensorsRpc (\Device\DadaSensorsRpc). */
#define DADA_RPC_INVOKE                      0x80012004u
#define DADA_SENSOR_READ                     0x80012008u
#define DADA_SENSORS_SNAPSHOT_IOCTL          0x8001200Cu
#define DADA_SENSORS_BOOT_ADSP_IOCTL         0x80012010u
#define DADA_SENSORS_SET_ALS_CAL_IOCTL       0x80012014u
#define DADA_SENSORS_SET_DISPLAY_STATE_IOCTL 0x80012018u
#define DADA_SENSORS_ALS_DIAG_IOCTL          0x8001201Cu

/* Kernel-mode-only AudioReach GPR broker IOCTLs over GLINK "adsp_apps" (LCID 1). */
#define DADA_AUDIO_GPR_STATUS_IOCTL  0x80012020u
#define DADA_AUDIO_GPR_TX_IOCTL      0x80012024u
#define DADA_AUDIO_GPR_RX_IOCTL      0x80012028u

/* PMIC GLINK ("PMIC_RTR_ADSP_APPS", LCID 2) broker IOCTLs for UCSI / MCA charging / Type-C. */
#define DADA_PMIC_GLINK_STATUS_IOCTL 0x80012030u
#define DADA_PMIC_GLINK_TX_IOCTL     0x80012034u
#define DADA_PMIC_GLINK_RX_IOCTL     0x80012038u
#define DADA_GLINK_OPENS_IOCTL       0x8001203Cu

#define DADA_GLINK_OPEN_LOG_MAX      32u

typedef struct {
    ds_u32 Rcid;
    ds_u32 Len;
    char Name[32];
} DADA_GLINK_OPEN_ENTRY;

typedef struct {
    ds_u32 Count;
    ds_u32 TotalSeen;
    DADA_GLINK_OPEN_ENTRY Entries[DADA_GLINK_OPEN_LOG_MAX];
} DADA_GLINK_OPEN_LOG;

#define DADA_AUDIO_GPR_BROKER_VERSION  1u
#define DADA_AUDIO_GPR_MAX_PKT         1024u
#define DADA_PMIC_GLINK_BROKER_VERSION 1u
#define DADA_PMIC_GLINK_MAX_PKT        1024u

typedef struct {
    ds_u32 Version;
    ds_u32 BootAdspIfNeeded;
    ds_u32 FlushRx;
    ds_u32 Reserved;
} DADA_AUDIO_GPR_STATUS_REQ;

typedef struct {
    ds_u32 Size;
    ds_u32 Version;
    ds_u32 AdspAlive;
    ds_u32 VersionReady;
    ds_u32 ChannelOpening;
    ds_u32 ChannelAcked;
    ds_u32 Rcid;
    ds_u32 LocalIntents;
    ds_u32 RemoteIntents;
    ds_u32 RemoteFreeIntents;
    ds_u32 TxPackets;
    ds_u32 RxPackets;
    ds_u32 RxDropped;
    ds_u32 RxQueued;
    ds_u32 BootAttempted;
    ds_i32 BootNtStatus;
} DADA_AUDIO_GPR_STATUS_REP;

typedef struct {
    ds_u32 TimeoutMs;
    ds_u32 Reserved;
} DADA_AUDIO_GPR_RX_REQ;

typedef struct {
    ds_u32 Bytes;
    ds_u32 Remaining;
    ds_u32 RxPackets;
    ds_u32 RxDropped;
    ds_u8 Data[DADA_AUDIO_GPR_MAX_PKT];
} DADA_AUDIO_GPR_RX_REP;

#define DADA_SENSORS_SNAPSHOT_VERSION 1u
#define DADA_ALS_CAL_VERSION          1u
#define DADA_ALS_MAX_DBV_KNOTS        32u

typedef struct {
    ds_u32 Version;
    ds_u16 CenterX;
    ds_u16 CenterY;
    ds_u32 KnotCount;
    ds_u32 ScaleChQ20[4];                         /* Q20 channel scale (1048576 = 1.0) */
    ds_i32 LuxCoefQ24[4];                         /* Q24 C/R/G/B lux coefficients (16777216 = 1.0) */
    ds_u16 Dbv[DADA_ALS_MAX_DBV_KNOTS];           /* Monotonic DBV knots (0..2731) */
    ds_u32 LeakR[DADA_ALS_MAX_DBV_KNOTS][4];      /* Millicounts [C, R, G, B] at full Red */
    ds_u32 LeakG[DADA_ALS_MAX_DBV_KNOTS][4];      /* Millicounts [C, R, G, B] at full Green */
    ds_u32 LeakB[DADA_ALS_MAX_DBV_KNOTS][4];      /* Millicounts [C, R, G, B] at full Blue */
    ds_u32 LeakW[DADA_ALS_MAX_DBV_KNOTS][4];      /* Millicounts [C, R, G, B] at full White */
} DADA_ALS_CAL_DATA;

typedef struct {
    ds_u32 Size;
    ds_u32 DisplayOn;                             /* 0 = panel off, 1 = panel on/dimmed */
    ds_u32 BrightnessPercent;                     /* 0..100 Windows brightness level */
    ds_u32 Dbv;                                   /* Physical panel DBV (0 or 25..2731) */
} DADA_DISPLAY_STATE;

typedef struct {
    ds_u32 Size;
    ds_u32 CalLoaded;
    ds_u32 KnotCount;
    ds_u32 StreamingMode;
    ds_u32 DisplayOn;
    ds_u32 BrightnessPercent;
    ds_u32 Dbv;
    ds_u32 HoldRemaining;
    ds_u32 CenterX;
    ds_u32 CenterY;
    ds_u32 LinearRgbQ16[3];                       /* Gamma-2.2 linear [R, G, B] in 0..65536 */
    ds_u32 PreviewRgb12;                          /* 0xRGB 4-bit per channel preview */
    ds_u32 MeasChMilli[4];                        /* Measured unscaled [C, R, G, B] millicounts */
    ds_u32 LeakChMilli[4];                        /* Predicted screen-leak [C, R, G, B] millicounts */
    ds_u32 RawMilliLux;
    ds_u32 LeakMilliLux;
    ds_u32 CompMilliLux;
    ds_u32 FilteredMilliLux;
} DADA_ALS_DIAG;

typedef struct {
    ds_u32 Size;
    ds_u32 Step;
    ds_i32 NtStatus;
    ds_i32 ScmRet;
    ds_u64 ScmRes0;
    ds_u64 ScmRes1;
    ds_u64 ScmRes2;
    ds_u32 WaitqSleeps;
    ds_u32 InterruptedRetries;
    ds_u32 DtbCrc32;
    ds_u32 AdspCrc32;
} DADA_ADSP_BOOT_REPLY;

enum DadaSensorKind {
    DadaLight = 0,
    DadaSimpleOrientation = 1,
    DadaGyro = 2,
    DadaAccel = 3,
    DadaRotation = 4,
    DadaGravity = 5,
    DadaLinearAccel = 6,
    DadaMagnetometer = 7,
    DadaRelativeOrientation = 8,
    DadaGeomagneticOrientation = 9,
    DadaProximity = 10,
    DadaPedometer = 11,
    DadaActivity = 12,
    DadaSensorCount = 13
};

typedef struct {
    ds_u32 Offset, Length;
} DADA_RPC_ARGUMENT;

typedef struct {
    ds_u32 Handle, Scalar, Count;
    ds_i32 Result;
    DADA_RPC_ARGUMENT Arg[16];
    ds_u8 Data[1];
} DADA_RPC_PACKET;

typedef struct {
    ds_i32 Status;
    ds_u32 Accuracy;
    ds_u64 Time;
    ds_i32 Micro[4];
} DADA_SENSOR_SAMPLE;

typedef struct {
    ds_u64 SuidLow;
    ds_u64 SuidHigh;
    ds_u32 Stage;
    ds_u32 Rate;
    ds_u32 Events;
    ds_i32 LastStatus;
    ds_u32 Accuracy;
    ds_u32 Reserved;
    ds_u64 LastTime;
    ds_i32 Micro[4];
} DADA_SENSOR_DIAG_ENTRY;

typedef struct {
    ds_u32 Size;
    ds_u32 Version;
    ds_i32 LinkStatus;
    ds_i32 SmmuStatus;
    ds_u32 SmmuRouteReason;
    ds_u32 SmmuSlot0;
    ds_u32 SmmuSlot1;
    ds_u32 SmmuSmr0;
    ds_u32 SmmuSmr1;
    ds_u32 SmmuS2cr;
    ds_u32 SmemPartition;
    ds_u32 SmemPartitionSize;
    ds_u32 GlinkTxLength;
    ds_u32 GlinkRxLength;
    ds_u32 GlinkVersionReady;
    ds_u32 RpcOpening;
    ds_u32 RpcAcked;
    ds_u32 RpcRcid;
    ds_u32 RpcRemoteIntents;
    ds_u32 RpcInvokes;
    ds_u32 RpcResponses;
    ds_i32 RpcLastResult;
    ds_u32 SeeOpening;
    ds_u32 SeeAcked;
    ds_u32 SeeRcid;
    ds_u32 SeeRemoteIntents;
    ds_u32 SeeOwnNode;
    ds_u32 SeeServiceNode;
    ds_u32 SeeServicePort;
    ds_u32 SeePacketsRx;
    ds_u32 HidActiveMask;
    ds_u32 AxisSignMask;
    DADA_SENSOR_DIAG_ENTRY Sensors[DadaSensorCount];
} DADA_SENSORS_SNAPSHOT;

#ifdef __cplusplus
static_assert(sizeof(DADA_SENSOR_SAMPLE) == 32, "DADA_SENSOR_SAMPLE ABI changed");
static_assert(sizeof(DADA_SENSOR_DIAG_ENTRY) == 64, "DADA_SENSOR_DIAG_ENTRY ABI changed");
static_assert(sizeof(DADA_SENSORS_SNAPSHOT) == 128 + 64 * DadaSensorCount, "DADA_SENSORS_SNAPSHOT ABI changed");
#else
_Static_assert(sizeof(DADA_SENSOR_SAMPLE) == 32, "DADA_SENSOR_SAMPLE ABI changed");
_Static_assert(sizeof(DADA_SENSOR_DIAG_ENTRY) == 64, "DADA_SENSOR_DIAG_ENTRY ABI changed");
_Static_assert(sizeof(DADA_SENSORS_SNAPSHOT) == 128 + 64 * DadaSensorCount, "DADA_SENSORS_SNAPSHOT ABI changed");
#endif

#endif

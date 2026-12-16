/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Shared kernel/user-mode ABI for Xiaomi 15 (dada, SM8750-AB) fingerprint driver
 * (\\.\DadaFpDiag -> \Device\DadaFpDiag).
 */
#ifndef DADA_FP_ABI_H
#define DADA_FP_ABI_H

#ifdef _KERNEL_MODE
#include <ntddk.h>
typedef UCHAR df_u8;
typedef USHORT df_u16;
typedef ULONG df_u32;
typedef LONG df_i32;
typedef ULONGLONG df_u64;
typedef LONGLONG df_i64;
#else
#include <stdint.h>
typedef uint8_t df_u8;
typedef uint16_t df_u16;
typedef uint32_t df_u32;
typedef int32_t df_i32;
typedef uint64_t df_u64;
typedef int64_t df_i64;
#endif

#define DADA_FP_ABI_VERSION             1u
#define DADA_FP_CB_TRACE_CAP            16u
#define DADA_FP_MAX_SHM_IO              65536u
#define DADA_FP_MAX_TA_ELF_SIZE         (20u * 1024u * 1024u)
#define DADA_FP_MAX_QFP_CMD_SIZE        (512u * 1024u)

#define DADA_FP_DIAG_CTL(fn)            ((0x00220000u) | (((df_u32)(fn)) << 2))

#define DADA_FP_DIAG_SNAPSHOT_IOCTL         DADA_FP_DIAG_CTL(0x800u) /* 0x00222000 */
#define DADA_FP_DIAG_POWER_IOCTL            DADA_FP_DIAG_CTL(0x801u) /* 0x00222004 */
#define DADA_FP_DIAG_QTEE_INIT_IOCTL        DADA_FP_DIAG_CTL(0x802u) /* 0x00222008 */
#define DADA_FP_DIAG_LOAD_TA_IOCTL          DADA_FP_DIAG_CTL(0x803u) /* 0x0022200C */
#define DADA_FP_DIAG_SEND_CMD_IOCTL         DADA_FP_DIAG_CTL(0x804u) /* 0x00222010 */
#define DADA_FP_DIAG_PROBE_ID_IOCTL         DADA_FP_DIAG_CTL(0x805u) /* 0x00222014 */
#define DADA_FP_DIAG_READ_UID_IOCTL         DADA_FP_DIAG_CTL(0x806u) /* 0x00222018 */
#define DADA_FP_DIAG_SCAN_PROBE_IOCTL       DADA_FP_DIAG_CTL(0x807u) /* 0x0022201C */
#define DADA_FP_DIAG_TRIGGER_FINGER_IOCTL   DADA_FP_DIAG_CTL(0x808u) /* 0x00222020 */
#define DADA_FP_DIAG_LISTENER_CREATE_IOCTL  DADA_FP_DIAG_CTL(0x809u) /* 0x00222024 */
#define DADA_FP_DIAG_CB_WAIT_IOCTL          DADA_FP_DIAG_CTL(0x80Au) /* 0x00222028 */
#define DADA_FP_DIAG_CB_REPLY_IOCTL         DADA_FP_DIAG_CTL(0x80Bu) /* 0x0022202C */
#define DADA_FP_DIAG_SHM_READ_IOCTL         DADA_FP_DIAG_CTL(0x80Cu) /* 0x00222030 */
#define DADA_FP_DIAG_SHM_WRITE_IOCTL        DADA_FP_DIAG_CTL(0x80Du) /* 0x00222034 */
#define DADA_FP_DIAG_AUX_LOAD_TA_IOCTL      DADA_FP_DIAG_CTL(0x80Eu) /* 0x00222038 */
#define DADA_FP_DIAG_AUX_SEND_CMD_IOCTL     DADA_FP_DIAG_CTL(0x80Fu) /* 0x0022203C */
#define DADA_FP_DIAG_AUX_CLOSE_TA_IOCTL     DADA_FP_DIAG_CTL(0x810u) /* 0x00222040 */
#define DADA_FP_DIAG_KM_CMD_IOCTL           DADA_FP_DIAG_CTL(0x811u) /* 0x00222044 */
#define DADA_FP_DIAG_OVERLAY_IOCTL          DADA_FP_DIAG_CTL(0x812u) /* 0x00222048 */

#define DADA_FP_OVERLAY_HIDDEN              0u
#define DADA_FP_OVERLAY_IDENTIFY            1u
#define DADA_FP_OVERLAY_ENROLL              2u
#define DADA_FP_OVERLAY_MATCHED             3u
#define DADA_FP_OVERLAY_REJECTED            4u

typedef struct {
    df_u32 Mode;      /* DADA_FP_OVERLAY_* */
    df_u32 Progress;  /* 0..100 for enroll */
    df_u32 Seq;       /* monotonic update counter */
    df_u32 Reserved;
} DADA_FP_OVERLAY_STATE;

typedef struct {
    df_u32 Cxt;
    df_u32 Op;
    df_u32 Counts;
    df_u32 ListenerId;
    df_u32 CmdId;
    df_i32 Result;
} DADA_FP_CB_TRACE;

typedef struct {
    df_u32 Size;
    df_u32 AbiVersion;
    df_u32 PowerState;
    df_u32 QteeState;
    df_u32 CaptureState;
    df_u32 Gpio76Out;
    df_u32 Gpio111Out;
    df_u32 Gpio85In;
    df_u32 Gpio85IntrStatus;
    df_u32 QteeReady;
    df_u32 ShmBridgeEnabled;
    df_u32 ClientEnvId;
    df_u32 AppLoaderId;
    df_u32 AppObjId;
    df_u32 ActiveMemSlots;
    df_u32 ListenerRingCount;
    df_u32 CbTraceCount;
    df_u32 ChipId;
    df_u32 PendingCaptures;
    df_u32 FingerQueueDepth;
    df_u8  Uid[32];
    DADA_FP_CB_TRACE CbTraces[DADA_FP_CB_TRACE_CAP];
} DADA_FP_SNAPSHOT;

typedef struct {
    df_u32 Enable;
    df_u32 ResetPulse;
    df_u32 PowerCycle;
    df_u32 Intr2Mode; /* 0 = normal power op, 1 = GPIO111 LOW, 2 = GPIO111 HIGH */
} DADA_FP_POWER_REQ;

typedef struct {
    df_i32 NtStatus;
    df_i32 Ldob9Status;
    df_u32 Gpio76Out;
    df_u32 Gpio111Out;
} DADA_FP_POWER_REP;

typedef struct {
    df_u32 Size;
    df_u32 Ready;
    df_u32 ShmBridgeEnabled;
    df_u32 ClientEnvId;
    df_u32 AppLoaderId;
    df_u32 QteeVersion;
    df_i32 NtStatus;
    df_i32 ScmRet;
    df_i32 QteeResult;
    df_u32 Reserved;
} DADA_FP_QTEE_INFO;

typedef struct {
    df_u8  Name[32];
    df_u32 ElfSize;
    df_u8  ElfData[1];
} DADA_FP_LOAD_TA_REQ;

typedef struct {
    df_i32 NtStatus;
    df_i32 QteeResult;
    df_u32 LookupState;
    df_u32 AppObjId;
    df_u32 TaMemSlot;
    df_u32 Reserved;
} DADA_FP_LOAD_TA_REP;

typedef struct {
    df_u32 ReqLen;
    df_u32 RspLen;
    df_u8  Data[1];
} DADA_FP_SEND_CMD_REQ;

typedef struct {
    df_i32 NtStatus;
    df_i32 ScmRet;
    df_i32 QteeResult;
    df_u32 ReqLen;
    df_u32 RspLen;
    df_u32 Reserved;
    df_u8  Data[1];
} DADA_FP_SEND_CMD_REP;

typedef struct {
    df_i32 NtStatus;
    df_i32 QteeResult;
    df_u32 ChipId;
    df_u32 Matched;
} DADA_FP_PROBE_ID_REP;

typedef struct {
    df_i32 NtStatus;
    df_i32 QteeResult;
    df_i32 Status;
    df_u8  Uid[32];
    df_u32 Reserved;
} DADA_FP_READ_UID_REP;

typedef struct {
    df_u32 Arg1;
    df_u32 Arg2;
} DADA_FP_SCAN_REQ;

typedef struct {
    df_i32 NtStatus;
    df_i32 QteeResult;
    df_i32 Status;
    df_u32 ImageCount;
    df_u32 TotalBytes;
    df_u8  FirstBytes[64];
    df_u32 Reserved;
} DADA_FP_SCAN_REP;

typedef struct {
    df_u32 State;
    df_u32 X;
    df_u32 Y;
    df_u32 Id;
} DADA_FP_FINGER_REQ;

typedef struct {
    df_i32 NtStatus;
    df_u32 Reserved;
} DADA_FP_BLANK_REP;

typedef struct {
    df_u32 ListenerId;
    df_u32 ShmSize;
} DADA_FP_LISTENER_REQ;

typedef struct {
    df_i32 NtStatus;
    df_i32 QteeResult;
    df_u32 ShmSlot;
    df_u32 CboObjId;
    df_u32 MemObjId;
    df_u32 ShmSize;
    df_u32 Reused;
    df_u32 Reserved;
} DADA_FP_LISTENER_REP;

typedef struct {
    df_u32 TimeoutMs;
    df_u32 Reserved;
} DADA_FP_CB_WAIT_REQ;

typedef struct {
    df_u32 CbId;
    df_u32 ListenerId;
    df_u32 ShmSlot;
    df_u32 Op;
    df_u32 ShmSize;
    df_u32 Reserved;
} DADA_FP_CB_EVENT;

typedef struct {
    df_u32 CbId;
    df_i32 QteeResult;
} DADA_FP_CB_REPLY;

typedef struct {
    df_u32 ShmSlot;
    df_u32 Offset;
    df_u32 Length;
    df_u32 Reserved;
} DADA_FP_SHM_READ_REQ;

typedef struct {
    df_u32 ShmSlot;
    df_u32 Offset;
    df_u32 Length;
    df_u32 Reserved;
    df_u8  Data[1];
} DADA_FP_SHM_WRITE_REQ;

#endif /* DADA_FP_ABI_H */

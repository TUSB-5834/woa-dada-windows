#pragma once
#include <ntddk.h>
#include <wdf.h>
#include <vhf.h>
#include "core.h"
#include "feedback.h"

#define DK_TAG 'yeKD'
#define DK_QUEUE 64u
#define DK_GET CTL_CODE(FILE_DEVICE_UNKNOWN, 0x820, METHOD_BUFFERED, FILE_READ_ACCESS)
#define DK_SET CTL_CODE(FILE_DEVICE_UNKNOWN, 0x821, METHOD_BUFFERED, FILE_WRITE_ACCESS)

typedef struct {
    UCHAR id, value;
} DK_REPORT;
typedef struct {
    ULONG Size, Version, Status, Online, InputMask, Raw, Stable, Armed;
    ULONG PonStatus, GpioStatus, PonSubtype, GpioType, GpioSubtype, GpioMode, GpioEnable, GpioPull, GpioVin;
    ULONG PonApid, GpioApid, SpmiVersion, Samples, Failures, TotalFailures;
    ULONG PressPower, PressUp, PressDown, ReleasePower, ReleaseUp, ReleaseDown, Repeats, ReportsSent,
        QueueDepth;
} DK_SNAPSHOT;
C_ASSERT(sizeof(DK_SNAPSHOT) == 128);

typedef struct {
    WDFDEVICE device;
    WDFTIMER timer;
    WDFWORKITEM work;
    VHFHANDLE vhf;
    KSPIN_LOCK queue_lock;
    BOOLEAN online, credit, sending;
    ULONG head, count, reports, samples, requested_mask;
    NTSTATUS fault;
    DK_REPORT queue[DK_QUEUE], current;
    DK_CORE core;
    DK_FEEDBACK feedback;
    WDFIOTARGET haptics_target;
    WDFIOTARGET audio_target;
    ULONGLONG haptics_retry_after_ms;
    ULONGLONG audio_retry_after_ms;
    DK_SNAPSHOT hardware;
    PUCHAR map, cfg, observer[2];
    volatile LONG display_on;
    PVOID display_power;
} DK_CONTEXT;
WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DK_CONTEXT, DkContext)

NTSTATUS DkHardwareMap(DK_CONTEXT *, WDFCMRESLIST);
VOID DkHardwareUnmap(DK_CONTEXT *);
NTSTATUS DkHardwareRead(DK_CONTEXT *, UCHAR *);
VOID DkRecordInit(DK_CONTEXT *, NTSTATUS);

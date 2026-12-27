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
#define DK_GET_IRQ CTL_CODE(FILE_DEVICE_UNKNOWN, 0x822, METHOD_BUFFERED, FILE_READ_ACCESS)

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
    ULONG Size, Version, IrqMode, IrqRawVector, IrqTranslatedVector, IrqWakeCapable;
    ULONG PonIrqApid, GpioIrqApid, IrqTotal, IrqPon, IrqGpio, IrqSpurious;
    ULONG LastSpuriousApid, BootMasked, D0Entries, D0Exits;
} DK_IRQ_SNAPSHOT;
C_ASSERT(sizeof(DK_IRQ_SNAPSHOT) == 64);

typedef struct {
    WDFDEVICE device;
    WDFTIMER timer;
    PEX_TIMER wake_timer;
    WDFWORKITEM poll_work;
    WDFWORKITEM work;
    WDFINTERRUPT interrupt;
    VHFHANDLE vhf;
    KSPIN_LOCK queue_lock;
    BOOLEAN online, credit, sending, irq_mode;
    volatile LONG online_flag;
    ULONG head, count, reports, samples, requested_mask, apid_count;
    NTSTATUS fault;
    DK_REPORT queue[DK_QUEUE], current;
    DK_CORE core;
    DK_FEEDBACK feedback;
    WDFIOTARGET haptics_target;
    WDFIOTARGET audio_target;
    ULONGLONG haptics_retry_after_ms;
    ULONGLONG audio_retry_after_ms;
    ULONGLONG display_off_ms;
    ULONGLONG last_power_release_ms;
    DK_SNAPSHOT hardware;
    DK_IRQ_SNAPSHOT irq_diag;
    PUCHAR map, cfg, intr, observer[2], channel[2], irq_reg[2];
    ULONG pon_irq_apid, gpio_irq_apid;
    volatile LONG display_on;
    PVOID display_power;
} DK_CONTEXT;
WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DK_CONTEXT, DkContext)

NTSTATUS DkHardwareMap(DK_CONTEXT *, WDFCMRESLIST, WDFCMRESLIST, PFN_WDF_INTERRUPT_ISR,
                       PFN_WDF_INTERRUPT_ENABLE, PFN_WDF_INTERRUPT_DISABLE);
VOID DkHardwareUnmap(DK_CONTEXT *);
NTSTATUS DkHardwareRead(DK_CONTEXT *, UCHAR *);
NTSTATUS DkHardwareSetInterrupts(DK_CONTEXT *, BOOLEAN);
VOID DkHardwareMaskUnexpectedApids(DK_CONTEXT *, BOOLEAN);
BOOLEAN DkHardwareHandleIrq(DK_CONTEXT *, UCHAR *);
VOID DkRecordInit(DK_CONTEXT *, NTSTATUS);
VOID DkRecordIrqDiag(DK_CONTEXT *);

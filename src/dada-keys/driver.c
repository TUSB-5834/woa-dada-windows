#include "keys.h"

DRIVER_INITIALIZE DriverEntry;
DRIVER_INITIALIZE DadaKeysEntry;
DRIVER_INITIALIZE FxDriverEntry;
void __security_init_cookie(void);
static EVT_WDF_DRIVER_DEVICE_ADD Add;
static EVT_WDF_DEVICE_PREPARE_HARDWARE Prepare;
static EVT_WDF_DEVICE_RELEASE_HARDWARE Release;
static EVT_WDF_DEVICE_D0_ENTRY Start;
static EVT_WDF_DEVICE_D0_EXIT Stop;
static EVT_WDF_OBJECT_CONTEXT_CLEANUP Cleanup;
static EVT_WDF_TIMER Poll;
static EVT_WDF_WORKITEM PollWork;
static EVT_WDF_WORKITEM Send;
static EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL Control;
static EVT_VHF_READY_FOR_NEXT_READ_REPORT Ready;
static EVT_WDF_INTERRUPT_ISR DkIsr;
static EVT_WDF_INTERRUPT_ENABLE DkIrqEnable;
static EVT_WDF_INTERRUPT_DISABLE DkIrqDisable;
static EXT_CALLBACK WakeTimerDpc;

static VOID InitTrace(WDFDRIVER driver, ULONG stage, NTSTATUS status) {
    WDFKEY key;
    if (NT_SUCCESS(WdfDriverOpenParametersRegistryKey(driver, KEY_SET_VALUE, WDF_NO_OBJECT_ATTRIBUTES, &key))) {
        DECLARE_CONST_UNICODE_STRING(stage_name, L"InitStage");
        DECLARE_CONST_UNICODE_STRING(status_name, L"InitStatus");
        WdfRegistryAssignULong(key, &stage_name, stage);
        WdfRegistryAssignULong(key, &status_name, (ULONG)status);
        WdfRegistryClose(key);
    }
}

static UCHAR Descriptor[] = {
    /* System Control: System Power Down, report 1. */
    0x05, 0x01, 0x09, 0x80, 0xa1, 0x01, 0x85, 0x01, 0x09, 0x81, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95,
    0x01, 0x81, 0x02, 0x95, 0x07, 0x81, 0x03, 0xc0,
    /* Consumer Control: Volume Increment/Decrement, report 2. */
    0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01, 0x85, 0x02, 0x09, 0xe9, 0x09, 0xea, 0x15, 0x00, 0x25, 0x01, 0x75,
    0x01, 0x95, 0x02, 0x81, 0x02, 0x95, 0x06, 0x81, 0x03, 0xc0};

static VOID Ready(PVOID context) {
    DK_CONTEXT *c = context;
    KIRQL irql;
    KeAcquireSpinLock(&c->queue_lock, &irql);
    c->credit = TRUE;
    BOOLEAN schedule = c->online && c->count;
    KeReleaseSpinLock(&c->queue_lock, irql);
    if (schedule)
        WdfWorkItemEnqueue(c->work);
}
static VOID FlushReportsPassive(DK_CONTEXT *c) {
    for (;;) {
        KIRQL irql;
        KeAcquireSpinLock(&c->queue_lock, &irql);
        if (!c->vhf || !c->credit || !c->count || c->sending) {
            KeReleaseSpinLock(&c->queue_lock, irql);
            return;
        }
        c->credit = FALSE;
        c->sending = TRUE;
        c->current = c->queue[c->head];
        c->head = (c->head + 1) % DK_QUEUE;
        c->count--;
        KeReleaseSpinLock(&c->queue_lock, irql);
        HID_XFER_PACKET packet = {(PUCHAR)&c->current, sizeof(c->current), c->current.id};
        NTSTATUS status = VhfReadReportSubmit(c->vhf, &packet);
        KeAcquireSpinLock(&c->queue_lock, &irql);
        c->sending = FALSE;
        if (NT_SUCCESS(status))
            c->reports++;
        else
            c->fault = status;
        KeReleaseSpinLock(&c->queue_lock, irql);
        if (!NT_SUCCESS(status)) {
            DkRecordInit(c, status);
            WdfDeviceSetFailed(c->device, WdfDeviceFailedNoRestart);
            return;
        }
    }
}
static VOID Send(WDFWORKITEM item) {
    FlushReportsPassive(DkContext(WdfWorkItemGetParentObject(item)));
}
static VOID Neutral(DK_CONTEXT *c) {
    KIRQL irql;
    KeAcquireSpinLock(&c->queue_lock, &irql);
    c->head = 0;
    c->count = 2;
    c->queue[0] = (DK_REPORT){1, 0};
    c->queue[1] = (DK_REPORT){2, 0};
    KeReleaseSpinLock(&c->queue_lock, irql);
    WdfWorkItemEnqueue(c->work);
}
static VOID QueueAction(DK_CONTEXT *c, DK_ACTION action) {
    ULONG needed = action.power_changed + (action.volume ? 2u : 0u);
    if (!needed)
        return;
    KIRQL irql;
    KeAcquireSpinLock(&c->queue_lock, &irql);
    if (needed > DK_QUEUE - c->count) {
        /* A slow HID reader must never leave an indefinite pressed key. */
        c->head = 0;
        c->count = 2;
        c->queue[0] = (DK_REPORT){1, 0};
        c->queue[1] = (DK_REPORT){2, 0};
        c->fault = STATUS_BUFFER_OVERFLOW;
        c->core.mask = 0;
        c->requested_mask = 0;
    } else {
        if (action.power_changed) {
            c->queue[(c->head + c->count) % DK_QUEUE] = (DK_REPORT){1, action.power};
            c->count++;
        }
        if (action.volume) {
            c->queue[(c->head + c->count) % DK_QUEUE] = (DK_REPORT){2, action.volume};
            c->count++;
            c->queue[(c->head + c->count) % DK_QUEUE] = (DK_REPORT){2, 0};
            c->count++;
        }
    }
    KeReleaseSpinLock(&c->queue_lock, irql);
    WdfWorkItemEnqueue(c->work);
}
static ULONG QueryAudioLimits(DK_CONTEXT *c, ULONGLONG now_ms) {
    if (!c->audio_target || now_ms < c->audio_retry_after_ms)
        return 0u;
    DECLARE_CONST_UNICODE_STRING(name, L"\\Device\\DadaAudioDiag");
    WDF_IO_TARGET_OPEN_PARAMS p;
    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&p, &name, GENERIC_READ);
    p.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;
    if (!NT_SUCCESS(WdfIoTargetOpen(c->audio_target, &p))) {
        c->audio_retry_after_ms = now_ms + 1000ULL;
        return 0u;
    }
    ULONG limits = 0u;
    WDF_MEMORY_DESCRIPTOR out;
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&out, &limits, sizeof(limits));
    WDF_REQUEST_SEND_OPTIONS opt;
    WDF_REQUEST_SEND_OPTIONS_INIT(&opt, WDF_REQUEST_SEND_OPTION_TIMEOUT);
    WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&opt, WDF_REL_TIMEOUT_IN_MS(5));
    NTSTATUS st = WdfIoTargetSendIoctlSynchronously(c->audio_target, NULL, QH_VOLUME, NULL, &out, &opt, NULL);
    WdfIoTargetClose(c->audio_target);
    return NT_SUCCESS(st) ? limits : 0u;
}
static BOOLEAN SendKeyHaptics(DK_CONTEXT *c, ULONGLONG now_ms, ULONG amp, ULONG repeats, ULONG src_flag) {
    if (!c->haptics_target || now_ms < c->haptics_retry_after_ms)
        return FALSE;
    DECLARE_CONST_UNICODE_STRING(name, L"\\Device\\QcomHaptics");
    WDF_IO_TARGET_OPEN_PARAMS p;
    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&p, &name, GENERIC_WRITE);
    p.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;
    if (!NT_SUCCESS(WdfIoTargetOpen(c->haptics_target, &p))) {
        c->haptics_retry_after_ms = now_ms + 1000ULL;
        return FALSE;
    }
    DADA_HAPTICS_PLAY_REQ req = { sizeof(req), amp, 18u, repeats, 27u, src_flag };
    WDF_MEMORY_DESCRIPTOR in_desc;
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&in_desc, &req, sizeof(req));
    WDF_REQUEST_SEND_OPTIONS opt;
    WDF_REQUEST_SEND_OPTIONS_INIT(&opt, WDF_REQUEST_SEND_OPTION_TIMEOUT);
    WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&opt, WDF_REL_TIMEOUT_IN_MS(5));
    NTSTATUS st = WdfIoTargetSendIoctlSynchronously(c->haptics_target, NULL, DADA_HAPTICS_PLAY_IOCTL, &in_desc, NULL, &opt, NULL);
    WdfIoTargetClose(c->haptics_target);
    return NT_SUCCESS(st);
}
static VOID SchedulePoll(DK_CONTEXT *c, ULONG delay_ms) {
    if (c->irq_mode && c->wake_timer) {
        EXT_SET_PARAMETERS params;
        ExInitializeSetTimerParameters(&params);
        params.NoWakeTolerance = 0;
        ExSetTimer(c->wake_timer, -(LONGLONG)delay_ms * 10000LL, 0, &params);
    } else {
        WdfTimerStart(c->timer, WDF_REL_TIMEOUT_IN_MS(delay_ms));
    }
}
static VOID WakeTimerDpc(PEX_TIMER timer, PVOID context) {
    UNREFERENCED_PARAMETER(timer);
    DK_CONTEXT *c = (DK_CONTEXT *)context;
    if (c && InterlockedCompareExchange(&c->online_flag, 0, 0) && c->poll_work)
        WdfWorkItemEnqueue(c->poll_work);
}
static VOID ProcessSampleLocked(DK_CONTEXT *c, BOOLEAN from_irq, UCHAR pon_pending) {
    UCHAR sample = 0u;
    NTSTATUS status = STATUS_SUCCESS;
    if (c->irq_mode && c->core.failures)
        status = DkHardwareSetInterrupts(c, TRUE);
    if (NT_SUCCESS(status))
        status = DkHardwareRead(c, &sample);
    c->samples++;
    c->hardware.Status = (ULONG)status;
    ULONGLONG now_ms = KeQueryInterruptTime() / 10000ULL;
    uint8_t prev_stable = c->core.stable;
    DK_ACTION action = {0};
    if (!NT_SUCCESS(status)) {
        action = dk_failure(&c->core);
        QueueAction(c, action);
        RtlZeroMemory(&c->feedback, sizeof(c->feedback));
    } else {
        BOOLEAN screen_off = (InterlockedCompareExchange(&c->display_on, 0, 0) == 0);
        BOOLEAN fast_power_wake = FALSE;
        if (from_irq && c->irq_mode && screen_off) {
            /* PMK8550 PON KPDPWR_N is already hardware-debounced in silicon (>=15.6 ms)
             * before asserting GSIV 778. When the display is off (Modern Standby / DRIPS /
             * apps-pc), confirm the power-button edge immediately instead of waiting on a
             * 32 ms software debounce window that DRIPS can preempt before release. */
            if ((sample & DK_POWER) != (c->core.stable & DK_POWER)) {
                action = dk_sample(&c->core, sample, now_ms);
                QueueAction(c, action);
                DK_ACTION confirm = dk_sample(&c->core, sample, now_ms + DK_DEBOUNCE_MS);
                QueueAction(c, confirm);
                if (confirm.volume)
                    action.volume = confirm.volume;
                fast_power_wake = TRUE;
            } else if ((pon_pending & 0x80u) && !(sample & DK_POWER) && !(c->core.stable & DK_POWER) &&
                       (c->core.armed & DK_POWER) && (c->core.mask & DK_POWER) &&
                       now_ms >= c->last_power_release_ms + 300ULL &&
                       now_ms >= c->display_off_ms + 300ULL) {
                /* Ultra-fast tap whose press+release completed while APSS was waking from
                 * apps-pc: PON bit 7 hardware IRQ fired, so emit a clean press+release pulse. */
                UCHAR pressed = (UCHAR)(sample | DK_POWER);
                QueueAction(c, dk_sample(&c->core, pressed, now_ms));
                QueueAction(c, dk_sample(&c->core, pressed, now_ms + DK_DEBOUNCE_MS));
                QueueAction(c, dk_sample(&c->core, sample, now_ms + DK_DEBOUNCE_MS + 1ULL));
                action = dk_sample(&c->core, sample, now_ms + 2ULL * DK_DEBOUNCE_MS + 1ULL);
                QueueAction(c, action);
                c->last_power_release_ms = now_ms;
                fast_power_wake = TRUE;
            }
        }
        if (!fast_power_wake) {
            action = dk_sample(&c->core, sample, now_ms);
            QueueAction(c, action);
        }
        if ((prev_stable & DK_POWER) && !(c->core.stable & DK_POWER))
            c->last_power_release_ms = now_ms;
        uint8_t effective = (uint8_t)(c->core.stable & c->core.armed & c->core.mask);
        ULONG limits = 0u;
        if (c->feedback.volume && now_ms >= c->feedback.volume_at_ms &&
            (now_ms - c->feedback.volume_at_ms) >= 270ULL)
            limits = QueryAudioLimits(c, now_ms);
        uint32_t fb = dk_feedback_step(&c->feedback, effective, action.volume, now_ms, limits);
        if (fb == DK_FB_LIMIT_2X1200MV) {
            if (SendKeyHaptics(c, now_ms, 149u, 1u, DADA_HAPTICS_PLAY_SRC_VOLUME_LIMIT))
                c->feedback.limited = 2u;
        } else if (fb == DK_FB_PULSE_800MV) {
            (VOID)SendKeyHaptics(c, now_ms, 100u, 0u, DADA_HAPTICS_PLAY_SRC_KEYS);
        }
    }
    if (!InterlockedCompareExchange(&c->online_flag, 0, 0))
        return;
    if (c->irq_mode) {
        BOOLEAN active = c->core.raw || c->core.stable ||
                         (c->core.candidate != c->core.stable) || c->core.failures ||
                         c->feedback.volume;
        if (active) {
            ULONG next_ms = c->core.failures ? 100u : 10u;
            SchedulePoll(c, next_ms);
        }
    } else {
        ULONG next_ms = (InterlockedCompareExchange(&c->display_on, 0, 0) ||
                         c->core.raw || c->core.stable || c->core.candidate || c->feedback.volume)
                            ? 10u
                            : 30u;
        SchedulePoll(c, next_ms);
    }
}
static VOID Poll(WDFTIMER timer) {
    DK_CONTEXT *c = DkContext(WdfTimerGetParentObject(timer));
    if (!InterlockedCompareExchange(&c->online_flag, 0, 0))
        return;
    ProcessSampleLocked(c, FALSE, 0u);
}
static VOID PollWork(WDFWORKITEM item) {
    WDFDEVICE device = WdfWorkItemGetParentObject(item);
    DK_CONTEXT *c = DkContext(device);
    WdfObjectAcquireLock(device);
    if (InterlockedCompareExchange(&c->online_flag, 0, 0))
        ProcessSampleLocked(c, FALSE, 0u);
    WdfObjectReleaseLock(device);
    FlushReportsPassive(c);
}
static BOOLEAN DkIsr(WDFINTERRUPT interrupt, ULONG message_id) {
    UNREFERENCED_PARAMETER(message_id);
    WDFDEVICE device = WdfInterruptGetDevice(interrupt);
    DK_CONTEXT *c = DkContext(device);
    BOOLEAN handled = FALSE;
    UCHAR pon_pending = 0u;
    WdfObjectAcquireLock(device);
    if (InterlockedCompareExchange(&c->online_flag, 0, 0)) {
        handled = DkHardwareHandleIrq(c, &pon_pending);
        if (handled)
            ProcessSampleLocked(c, TRUE, pon_pending);
    }
    WdfObjectReleaseLock(device);
    if (handled)
        FlushReportsPassive(c);
    return handled;
}
static NTSTATUS DkIrqEnable(WDFINTERRUPT interrupt, WDFDEVICE device) {
    UNREFERENCED_PARAMETER(interrupt);
    DK_CONTEXT *c = DkContext(device);
    WdfObjectAcquireLock(device);
    DkHardwareMaskUnexpectedApids(c, TRUE);
    NTSTATUS status = DkHardwareSetInterrupts(c, TRUE);
    DkRecordIrqDiag(c);
    WdfObjectReleaseLock(device);
    return status;
}
static NTSTATUS DkIrqDisable(WDFINTERRUPT interrupt, WDFDEVICE device) {
    UNREFERENCED_PARAMETER(interrupt);
    DK_CONTEXT *c = DkContext(device);
    WdfObjectAcquireLock(device);
    NTSTATUS status = DkHardwareSetInterrupts(c, FALSE);
    DkRecordIrqDiag(c);
    WdfObjectReleaseLock(device);
    return status;
}
static VOID Snapshot(DK_CONTEXT *c, DK_SNAPSHOT *out) {
    *out = c->hardware;
    out->Size = sizeof(*out);
    out->Version = 1;
    out->Online = c->online;
    out->InputMask = c->core.mask;
    out->Raw = c->core.raw;
    out->Stable = c->core.stable;
    out->Armed = c->core.armed;
    out->Samples = c->samples;
    out->Failures = c->core.failures;
    out->TotalFailures = c->core.total_failures;
    out->PressPower = c->core.press[0];
    out->PressUp = c->core.press[1];
    out->PressDown = c->core.press[2];
    out->ReleasePower = c->core.release[0];
    out->ReleaseUp = c->core.release[1];
    out->ReleaseDown = c->core.release[2];
    out->Repeats = c->core.repeats;
    KIRQL irql;
    KeAcquireSpinLock(&c->queue_lock, &irql);
    out->ReportsSent = c->reports;
    out->QueueDepth = c->count;
    if (c->fault)
        out->Status = (ULONG)c->fault;
    KeReleaseSpinLock(&c->queue_lock, irql);
}
static VOID Control(WDFQUEUE queue, WDFREQUEST request, size_t out_length, size_t in_length, ULONG code) {
    DK_CONTEXT *c = DkContext(WdfIoQueueGetDevice(queue));
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    if (code == DK_GET) {
        DK_SNAPSHOT *buffer;
        status = WdfRequestRetrieveOutputBuffer(request, sizeof(*buffer), (PVOID *)&buffer, NULL);
        if (NT_SUCCESS(status)) {
            Snapshot(c, buffer);
            WdfRequestCompleteWithInformation(request, status, sizeof(*buffer));
            return;
        }
    } else if (code == DK_GET_IRQ) {
        DK_IRQ_SNAPSHOT *buffer;
        status = WdfRequestRetrieveOutputBuffer(request, sizeof(*buffer), (PVOID *)&buffer, NULL);
        if (NT_SUCCESS(status)) {
            c->irq_diag.Size = sizeof(*buffer);
            c->irq_diag.Version = 1u;
            *buffer = c->irq_diag;
            WdfRequestCompleteWithInformation(request, status, sizeof(*buffer));
            return;
        }
    } else if (code == DK_SET) {
        ULONG *mask;
        status = WdfRequestRetrieveInputBuffer(request, sizeof(*mask), (PVOID *)&mask, NULL);
        if (NT_SUCCESS(status)) {
            if (in_length != sizeof(*mask) || out_length || (*mask & ~DK_ALL))
                status = STATUS_INVALID_PARAMETER;
            else if (!c->online)
                status = STATUS_DEVICE_NOT_READY;
            else {
                c->requested_mask = *mask;
                c->fault = 0;
                QueueAction(c, dk_enable(&c->core, (UCHAR)*mask));
                WDFKEY key;
                if (NT_SUCCESS(WdfDriverOpenParametersRegistryKey(WdfGetDriver(), KEY_SET_VALUE,
                                                                  WDF_NO_OBJECT_ATTRIBUTES, &key))) {
                    DECLARE_CONST_UNICODE_STRING(name, L"InputMask");
                    WdfRegistryAssignULong(key, &name, *mask);
                    WdfRegistryClose(key);
                }
            }
        }
    }
    WdfRequestComplete(request, status);
}
static NTSTATUS Prepare(WDFDEVICE device, WDFCMRESLIST raw, WDFCMRESLIST translated) {
    DK_CONTEXT *c = DkContext(device);
    NTSTATUS status = DkHardwareMap(c, raw, translated, DkIsr, DkIrqEnable, DkIrqDisable);
    DkRecordInit(c, status);
    if (!NT_SUCCESS(status))
        DkHardwareUnmap(c);
    return status;
}
static NTSTATUS Release(WDFDEVICE device, WDFCMRESLIST resources) {
    UNREFERENCED_PARAMETER(resources);
    DkHardwareUnmap(DkContext(device));
    return STATUS_SUCCESS;
}
static const GUID kKeysDisplayStateGuid = {
    0x6fe69556, 0x704a, 0x47a0, {0x8f, 0x24, 0xc2, 0x8d, 0x93, 0x6f, 0xda, 0x47}};

static NTSTATUS NTAPI DkDisplayPowerCallback(LPCGUID guid, PVOID value, ULONG len, PVOID ctx) {
    DK_CONTEXT *c = (DK_CONTEXT *)ctx;
    if (c && guid && value && len >= sizeof(ULONG) &&
        RtlCompareMemory(guid, &kKeysDisplayStateGuid, sizeof(GUID)) == sizeof(GUID)) {
        LONG on = (*(const ULONG *)value != 0u) ? 1 : 0;
        LONG prev = InterlockedExchange(&c->display_on, on);
        if (prev != on) {
            if (!on)
                c->display_off_ms = KeQueryInterruptTime() / 10000ULL;
            else if (!c->irq_mode && InterlockedCompareExchange(&c->online_flag, 0, 0))
                SchedulePoll(c, 10u);
        }
    }
    return STATUS_SUCCESS;
}

static NTSTATUS Start(WDFDEVICE device, WDF_POWER_DEVICE_STATE previous) {
    UNREFERENCED_PARAMETER(previous);
    DK_CONTEXT *c = DkContext(device);
    c->irq_diag.D0Entries++;
    if (c->irq_mode) {
        (VOID)DkHardwareSetInterrupts(c, FALSE);
        DkHardwareMaskUnexpectedApids(c, TRUE);
    }
    UCHAR sample;
    NTSTATUS status = DkHardwareRead(c, &sample);
    if (!NT_SUCCESS(status))
        return status;
    RtlZeroMemory(&c->core, sizeof(c->core));
    RtlZeroMemory(&c->feedback, sizeof(c->feedback));
    c->core.mask = (UCHAR)c->requested_mask;
    dk_sample(&c->core, sample, KeQueryInterruptTime() / 10000ULL);
    KIRQL irql;
    KeAcquireSpinLock(&c->queue_lock, &irql);
    c->online = TRUE;
    KeReleaseSpinLock(&c->queue_lock, irql);
    InterlockedExchange(&c->online_flag, 1);
    if (!c->hardware.Version) {
        status = VhfStart(c->vhf);
        if (!NT_SUCCESS(status)) {
            InterlockedExchange(&c->online_flag, 0);
            KeAcquireSpinLock(&c->queue_lock, &irql);
            c->online = FALSE;
            KeReleaseSpinLock(&c->queue_lock, irql);
            DkRecordInit(c, status);
            return status;
        }
        c->hardware.Version = 1;
    }
    Neutral(c);
    c->display_on = 1;
    if (!c->display_power) {
        (VOID)PoRegisterPowerSettingCallback(NULL, &kKeysDisplayStateGuid, DkDisplayPowerCallback,
                                             c, &c->display_power);
    }
    DkRecordIrqDiag(c);
    if (!c->irq_mode || c->core.raw || c->core.stable)
        SchedulePoll(c, 10u);
    return STATUS_SUCCESS;
}
static NTSTATUS Stop(WDFDEVICE device, WDF_POWER_DEVICE_STATE target) {
    UNREFERENCED_PARAMETER(target);
    DK_CONTEXT *c = DkContext(device);
    c->irq_diag.D0Exits++;
    InterlockedExchange(&c->online_flag, 0);
    KIRQL irql;
    KeAcquireSpinLock(&c->queue_lock, &irql);
    c->online = FALSE;
    KeReleaseSpinLock(&c->queue_lock, irql);
    if (c->display_power) {
        (VOID)PoUnregisterPowerSettingCallback(c->display_power);
        c->display_power = NULL;
    }
    if (c->wake_timer)
        (VOID)ExCancelTimer(c->wake_timer, NULL);
    WdfTimerStop(c->timer, TRUE);
    if (c->poll_work)
        WdfWorkItemFlush(c->poll_work);
    WdfObjectAcquireLock(device);
    dk_enable(&c->core, 0);
    Neutral(c);
    DkRecordIrqDiag(c);
    WdfObjectReleaseLock(device);
    WdfWorkItemFlush(c->work);
    return STATUS_SUCCESS;
}
static VOID Cleanup(WDFOBJECT object) {
    DK_CONTEXT *c = DkContext(object);
    if (c->wake_timer) {
        ExDeleteTimer(c->wake_timer, TRUE, TRUE, NULL);
        c->wake_timer = NULL;
    }
    if (c->vhf) {
        VhfDelete(c->vhf, TRUE);
        c->vhf = NULL;
    }
}
static NTSTATUS Add(WDFDRIVER driver, PWDFDEVICE_INIT init) {
    UNREFERENCED_PARAMETER(driver);
    WdfDeviceInitSetDeviceType(init, FILE_DEVICE_UNKNOWN);
    WdfDeviceInitSetCharacteristics(init, FILE_AUTOGENERATED_DEVICE_NAME, TRUE);
    DECLARE_CONST_UNICODE_STRING(sddl, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)");
    NTSTATUS status = WdfDeviceInitAssignSDDLString(init, &sddl);
    InitTrace(driver, 1, status);
    if (!NT_SUCCESS(status))
        return status;
    WDF_PNPPOWER_EVENT_CALLBACKS pnp;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnp);
    pnp.EvtDevicePrepareHardware = Prepare;
    pnp.EvtDeviceReleaseHardware = Release;
    pnp.EvtDeviceD0Entry = Start;
    pnp.EvtDeviceD0Exit = Stop;
    WdfDeviceInitSetPnpPowerEventCallbacks(init, &pnp);
    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, DK_CONTEXT);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    attrs.SynchronizationScope = WdfSynchronizationScopeDevice;
    attrs.EvtCleanupCallback = Cleanup;
    WDFDEVICE device;
    status = WdfDeviceCreate(&init, &attrs, &device);
    InitTrace(driver, 2, status);
    if (!NT_SUCCESS(status))
        return status;
    DK_CONTEXT *c = DkContext(device);
    c->device = device;
    KeInitializeSpinLock(&c->queue_lock);
    WDFKEY key;
    if (NT_SUCCESS(WdfDriverOpenParametersRegistryKey(WdfGetDriver(), KEY_QUERY_VALUE,
                                                      WDF_NO_OBJECT_ATTRIBUTES, &key))) {
        DECLARE_CONST_UNICODE_STRING(name, L"InputMask");
        WdfRegistryQueryULong(key, &name, &c->requested_mask);
        c->requested_mask &= DK_ALL;
        WdfRegistryClose(key);
    }
    DECLARE_CONST_UNICODE_STRING(link, L"\\DosDevices\\DadaKeys");
    status = WdfDeviceCreateSymbolicLink(device, &link);
    InitTrace(driver, 3, status);
    if (!NT_SUCCESS(status))
        return status;
    WDF_IO_QUEUE_CONFIG queue;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queue, WdfIoQueueDispatchParallel);
    queue.PowerManaged = WdfFalse;
    queue.EvtIoDeviceControl = Control;
    status = WdfIoQueueCreate(device, &queue, WDF_NO_OBJECT_ATTRIBUTES, NULL);
    InitTrace(driver, 4, status);
    if (!NT_SUCCESS(status))
        return status;
    WDF_TIMER_CONFIG timer;
    WDF_TIMER_CONFIG_INIT(&timer, Poll);
    timer.UseHighResolutionTimer = TRUE;
    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ParentObject = device;
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    status = WdfTimerCreate(&timer, &attrs, &c->timer);
    InitTrace(driver, 5, status);
    if (!NT_SUCCESS(status))
        return status;
    WDF_WORKITEM_CONFIG work;
    WDF_WORKITEM_CONFIG_INIT(&work, Send);
    work.AutomaticSerialization = FALSE;
    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ParentObject = device;
    status = WdfWorkItemCreate(&work, &attrs, &c->work);
    InitTrace(driver, 6, status);
    if (!NT_SUCCESS(status))
        return status;
    WDF_WORKITEM_CONFIG poll_cfg;
    WDF_WORKITEM_CONFIG_INIT(&poll_cfg, PollWork);
    poll_cfg.AutomaticSerialization = FALSE;
    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ParentObject = device;
    status = WdfWorkItemCreate(&poll_cfg, &attrs, &c->poll_work);
    if (!NT_SUCCESS(status))
        return status;
    c->wake_timer = ExAllocateTimer(WakeTimerDpc, c, EX_TIMER_HIGH_RESOLUTION);
    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ParentObject = device;
    (VOID)WdfIoTargetCreate(device, &attrs, &c->haptics_target);
    (VOID)WdfIoTargetCreate(device, &attrs, &c->audio_target);
    VHF_CONFIG config;
    VHF_CONFIG_INIT(&config, WdfDeviceWdmGetDeviceObject(device), sizeof(Descriptor), Descriptor);
    config.VhfClientContext = c;
    config.VendorID = 0x17cb;
    config.ProductID = 0x8752;
    config.VersionNumber = 0x0100;
    config.EvtVhfReadyForNextReadReport = Ready;
    status = VhfCreate(&config, &c->vhf);
    InitTrace(driver, 7, status);
    DkRecordInit(c, status);
    return status;
}
__declspec(safebuffers) NTSTATUS DadaKeysEntry(PDRIVER_OBJECT object, PUNICODE_STRING path) {
    __security_init_cookie();
    return FxDriverEntry(object, path);
}
NTSTATUS DriverEntry(PDRIVER_OBJECT object, PUNICODE_STRING path) {
    WDF_DRIVER_CONFIG config;
    WDF_DRIVER_CONFIG_INIT(&config, Add);
    return WdfDriverCreate(object, path, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}

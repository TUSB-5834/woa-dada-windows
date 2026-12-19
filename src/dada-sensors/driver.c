/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "sensors.h"

DRIVER_INITIALIZE DriverEntry;
DRIVER_INITIALIZE DadaSensorsEntry;
DRIVER_INITIALIZE FxDriverEntry;
void __security_init_cookie(void);

#pragma pack(push, 1)
typedef struct {
    UCHAR Id, Connection, Reporting, Power, State, Primary;
    ULONG Interval, MinimumInterval;
    USHORT Sensitivity;
    ULONG Minimum, Maximum;
} HID_FEATURE_REPORT;

typedef struct {
    UCHAR Id, State, Event;
    LONG Value[5];
} HID_INPUT_REPORT;
#pragma pack(pop)

#define COMMON_FEATURE(minimum)                                                                              \
    0x75, 0x08, 0x95, 0x01, 0x15, 0x01, 0x25, 0x03, 0x0a, 0x09, 0x03, 0xa1, 0x02, 0x1a, 0x30, 0x08, 0x2a,    \
        0x32, 0x08, 0xb1, 0x00, 0xc0, 0x25, 0x06, 0x0a, 0x16, 0x03, 0xa1, 0x02, 0x1a, 0x40, 0x08, 0x2a,      \
        0x45, 0x08, 0xb1, 0x00, 0xc0, 0x0a, 0x19, 0x03, 0xa1, 0x02, 0x1a, 0x50, 0x08, 0x2a, 0x55, 0x08,      \
        0xb1, 0x00, 0xc0, 0x25, 0x07, 0x0a, 0x01, 0x02, 0xa1, 0x02, 0x1a, 0x00, 0x08, 0x2a, 0x06, 0x08,      \
        0xb1, 0x00, 0xc0, 0x15, 0x00, 0x25, 0x01, 0x0a, 0x1e, 0x03, 0xb1, 0x02, 0x75, 0x20, 0x15, minimum,   \
        0x26, 0x60, 0xea, 0x65, 0x19, 0x55, 0x00, 0x0a, 0x0e, 0x03, 0xb1, 0x02, 0x0a, 0x04, 0x03, 0xb1, 0x02
#define COMMON_INPUT                                                                                         \
    0x75, 0x08, 0x15, 0x01, 0x25, 0x07, 0x65, 0x00, 0x55, 0x00, 0x0a, 0x01, 0x02, 0xa1, 0x02, 0x1a, 0x00,    \
        0x08, 0x2a, 0x06, 0x08, 0x81, 0x00, 0xc0, 0x25, 0x0c, 0x0a, 0x02, 0x02, 0xa1, 0x02, 0x1a, 0x10,      \
        0x08, 0x2a, 0x1b, 0x08, 0x81, 0x00, 0xc0
#define LE32(n)                                                                                              \
    (UCHAR)((ULONG)(n) & 255u), (UCHAR)(((ULONG)(n) >> 8) & 255u), (UCHAR)(((ULONG)(n) >> 16) & 255u),       \
        (UCHAR)((ULONG)(n) >> 24)
#define MOTION_REPORT(id, type, unit, field, limit)                                                          \
    0x09, type, 0xa1, 0x00, 0x85, id, COMMON_FEATURE(20), 0x75, 0x10, 0x15, 0x00, 0x27, 0xff, 0xff, 0x00,    \
        0x00, 0x65, unit, 0x55, 0x0d, 0x0a, field, 0x14, 0xb1, 0x02, 0x75, 0x20, 0x17, LE32(-(limit)), 0x27, \
        LE32(limit), 0x0a, field, 0x34, 0xb1, 0x02, 0x0a, field, 0x24, 0xb1, 0x02, COMMON_INPUT, 0x75, 0x20, \
        0x17, LE32(-(limit)), 0x27, LE32(limit), 0x65, unit, 0x55, 0x0d, 0x0a, (field) + 1, 0x04, 0x81,      \
        0x02, 0x0a, (field) + 2, 0x04, 0x81, 0x02, 0x0a, (field) + 3, 0x04, 0x81, 0x02, 0xc0
#define COMPASS_REPORT(id, limit)                                                                            \
    0x09, 0x83, 0xa1, 0x00, 0x85, id, COMMON_FEATURE(20), 0x75, 0x10, 0x15, 0x00, 0x27, 0xff, 0xff, 0x00,    \
        0x00, 0x65, 0x00, 0x55, 0x0d, 0x0a, 0x84, 0x14, 0xb1, 0x02, 0x75, 0x20, 0x17, LE32(-(limit)), 0x27,  \
        LE32(limit), 0x0a, 0x84, 0x34, 0xb1, 0x02, 0x0a, 0x84, 0x24, 0xb1, 0x02, COMMON_INPUT, 0x75, 0x20,   \
        0x17, LE32(-(limit)), 0x27, LE32(limit), 0x65, 0x00, 0x55, 0x0d, 0x0a, 0x85, 0x04, 0x81, 0x02,       \
        0x0a, 0x86, 0x04, 0x81, 0x02, 0x0a, 0x87, 0x04, 0x81, 0x02, 0x75, 0x08, 0x95, 0x01, 0x15, 0x01,      \
        0x25, 0x03, 0x65, 0x00, 0x55, 0x00, 0x0a, 0x88, 0x04, 0xa1, 0x02, 0x1a, 0xe0, 0x08, 0x2a, 0xe2,      \
        0x08, 0x81, 0x00, 0xc0, 0xc0
#define QUATERNION_REPORT(id, type)                                                                          \
    0x65, 0x00, 0x55, 0x00, 0x09, type, 0xa1, 0x00, 0x85, id, COMMON_FEATURE(100), 0x75, 0x10, 0x15, 0x00,   \
        0x27, 0xff, 0xff, 0x00, 0x00, 0x65, 0x00, 0x55, 0x0a, 0x0a, 0x83, 0x14, 0xb1, 0x02, 0x75, 0x20,      \
        0x17, LE32(-1000000), 0x27, LE32(1000000), 0x0a, 0x83, 0x34, 0xb1, 0x02, 0x0a, 0x83, 0x24, 0xb1,     \
        0x02, COMMON_INPUT, 0x75, 0x20, 0x95, 0x04, 0x17, LE32(-1000000), 0x27, LE32(1000000), 0x65, 0x00,   \
        0x55, 0x0a, 0x0a, 0x83, 0x04, 0x81, 0x02, 0x75, 0x08, 0x95, 0x01, 0x15, 0x01, 0x25, 0x03, 0x65,      \
        0x00, 0x55, 0x00, 0x0a, 0x88, 0x04, 0xa1, 0x02, 0x1a, 0xe0, 0x08, 0x2a, 0xe2, 0x08, 0x81, 0x00,      \
        0xc0, 0xc0

static const UCHAR kHidReportDescriptor[] = {
    /* 1: Ambient Light (0x41) */
    0x05, 0x20, 0x09, 0x41, 0xa1, 0x00, 0x85, 0x01, COMMON_FEATURE(100), 0x75, 0x10, 0x15, 0x00, 0x26, 0x10, 0x27,
    0x65, 0x00, 0x55, 0x0e, 0x0a, 0xd1, 0xe4, 0xb1, 0x02, 0x75, 0x20, 0x27, 0x00, 0xca, 0x9a, 0x3b, 0x65, 0x01,
    0x55, 0x0d, 0x0a, 0xd1, 0x34, 0xb1, 0x02, 0x0a, 0xd1, 0x24, 0xb1, 0x02, COMMON_INPUT, 0x75, 0x20, 0x15, 0x00,
    0x27, 0x00, 0xca, 0x9a, 0x3b, 0x65, 0x01, 0x55, 0x0d, 0x0a, 0xd1, 0x04, 0x81, 0x02, 0xc0,
    /* 2: Simple Orientation (0x8F) */
    0x65, 0x00, 0x55, 0x00, 0x09, 0x8f, 0xa1, 0x00, 0x85, 0x02, COMMON_FEATURE(100), COMMON_INPUT,
    0x15, 0x00, 0x25, 0x05, 0x0a, 0x89, 0x04, 0x81, 0x02, 0xc0,
    /* 3: Gyroscope 3D (0x76) */
    MOTION_REPORT(3, 0x76, 0x15, 0x56, 2000000),
    /* 4: Accelerometer 3D (0x73) */
    0x65, 0x00, 0x55, 0x00, MOTION_REPORT(4, 0x73, 0x1a, 0x52, 16000),
    /* 5: Device Orientation Quaternion (0x8A) */
    QUATERNION_REPORT(5, 0x8a),
    /* 6: Gravity 3D (0x7B) */
    0x65, 0x00, 0x55, 0x00, MOTION_REPORT(6, 0x7b, 0x1a, 0x52, 16000),
    /* 7: Linear Acceleration 3D (0x7C) */
    0x65, 0x00, 0x55, 0x00, MOTION_REPORT(7, 0x7c, 0x1a, 0x52, 16000),
    /* 8: Compass 3D / Magnetometer (0x83) */
    0x65, 0x00, 0x55, 0x00, COMPASS_REPORT(8, 100000000),
    /* 9: Relative Orientation Quaternion (0x8E) */
    QUATERNION_REPORT(9, 0x8e),
    /* 10: Geomagnetic Orientation Quaternion (0xC1) */
    QUATERNION_REPORT(10, 0xc1),
};

static const HID_DESCRIPTOR kHidDescriptor = {
    9, 0x21, 0x0111, 0, 1, { { 0x22, sizeof(kHidReportDescriptor) } }
};
static const HID_DEVICE_ATTRIBUTES kHidAttributes = {
    sizeof(HID_DEVICE_ATTRIBUTES), 0x2717, 0x8750, 0x0101, { 0, 0, 0, 0 }
};

typedef struct {
    HID_FEATURE_REPORT Feature;
    UCHAR FeatureSize, ReportSize;
    ULONG Kind;
} HID_SENSOR_CONFIG;

static const HID_SENSOR_CONFIG kConfigs[] = {
    { {  1, 1, 1, 2, 4, 1, 300, 100,  500,                0, 1000000000u }, 24,  7, DadaLight },
    { {  2, 1, 1, 2, 4, 1, 200, 100,  100,                0,      16000u }, 14,  4, DadaSimpleOrientation },
    { {  3, 1, 1, 2, 4, 1,  20,  20,  100,  (ULONG)-2000000,    2000000u }, 24, 15, DadaGyro },
    { {  4, 1, 1, 2, 4, 1,  20,  20,    5,    (ULONG)-16000,      16000u }, 24, 15, DadaAccel },
    { {  5, 1, 1, 2, 4, 1, 100, 100, 1000,  (ULONG)-1000000,    1000000u }, 24, 20, DadaRotation },
    { {  6, 1, 1, 2, 4, 1,  20,  20,    5,    (ULONG)-16000,      16000u }, 24, 15, DadaGravity },
    { {  7, 1, 1, 2, 4, 1,  20,  20,    5,    (ULONG)-16000,      16000u }, 24, 15, DadaLinearAccel },
    { {  8, 1, 1, 2, 4, 1,  50,  20,  100, (ULONG)-100000000, 100000000u }, 24, 16, DadaMagnetometer },
    { {  9, 1, 1, 2, 4, 1, 100, 100, 1000,  (ULONG)-1000000,    1000000u }, 24, 20, DadaRelativeOrientation },
    { { 10, 1, 1, 2, 4, 1, 100, 100, 1000,  (ULONG)-1000000,    1000000u }, 24, 20, DadaGeomagneticOrientation },
};

typedef struct {
    HID_FEATURE_REPORT Feature;
    HID_INPUT_REPORT Report;
    ULONGLONG Time, Due, ReportDue;
} HUB_SENSOR;

typedef struct {
    WDFQUEUE Reads;
    WDFTIMER Timer;
    WDFDEVICE ControlDevice;
    BOOLEAN On;
    HUB_SENSOR Sensors[RTL_NUMBER_OF(kConfigs)];
} HUB_CONTEXT;
WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(HUB_CONTEXT, HubContext);

static BOOLEAN IsQuaternionKind(ULONG kind) {
    return kind == DadaRotation || kind == DadaRelativeOrientation || kind == DadaGeomagneticOrientation;
}

static BOOLEAN IsSensorPolling(const HUB_SENSOR *s, ULONG kind) {
    UNREFERENCED_PARAMETER(kind);
    if (!DadaTransportIsDisplayOn()) return FALSE;
    return (s->Feature.Power == 2 || s->Feature.Power == 3) &&
           (s->Report.State != 2 || (s->Feature.Reporting != 1 && s->Feature.Reporting != 4));
}

static NTSTATUS CopyOut(WDFREQUEST request, const VOID *data, size_t size) {
    WDFMEMORY memory;
    NTSTATUS status = WdfRequestRetrieveOutputMemory(request, &memory);
    if (NT_SUCCESS(status)) status = WdfMemoryCopyFromBuffer(memory, 0, (PVOID)data, size);
    if (NT_SUCCESS(status)) WdfRequestSetInformation(request, size);
    return status;
}

static VOID ScheduleHub(HUB_CONTEXT *hub) {
    if (!hub->On) return;
    if (!DadaTransportIsDisplayOn()) {
        /* Quiet 1s check while display is off so sensors resume cleanly on wake without polling ADSP. */
        WdfTimerStart(hub->Timer, -10000000LL);
        return;
    }
    ULONGLONG due = MAXULONGLONG, now = KeQueryInterruptTime();
    for (ULONG i = 0; i < RTL_NUMBER_OF(hub->Sensors); i++) {
        if (IsSensorPolling(&hub->Sensors[i], kConfigs[i].Kind)) due = min(due, hub->Sensors[i].Due);
    }
    if (due != MAXULONGLONG) {
        WdfTimerStart(hub->Timer, -(LONGLONG)max(due > now ? (due - now) : 0ULL, 1ULL));
    }
}

static VOID HubPollTimer(WDFTIMER timer) {
    HUB_CONTEXT *hub = HubContext(WdfTimerGetParentObject(timer));
    if (!hub->On) return;
    ULONGLONG now = KeQueryInterruptTime();
    for (ULONG i = 0; i < RTL_NUMBER_OF(hub->Sensors); i++) {
        HUB_SENSOR *s = &hub->Sensors[i];
        ULONG kind = kConfigs[i].Kind;
        if (!IsSensorPolling(s, kind) || now < s->Due) continue;
        s->Due = now + (ULONGLONG)min(max(s->Feature.Interval, s->Feature.MinimumInterval), 2000u) * 10000ULL;

        DADA_SENSOR_SAMPLE sample;
        RtlZeroMemory(&sample, sizeof(sample));
        NTSTATUS st = DadaSensorReadSample(kind, &sample);
        NTSTATUS ready = NT_SUCCESS(st) ? (NTSTATUS)sample.Status : st;
        ULONGLONG time = sample.Time;
        LONG values[5] = { 0 };
        RtlCopyMemory(values, sample.Micro, sizeof(sample.Micro));
        if (IsQuaternionKind(kind)) {
            for (ULONG j = 0; j < 4; j++) values[j] = sample.Micro[(j + 1) % 4];
            values[4] = (LONG)min(max(sample.Accuracy, 1u), 3u);
        } else if (kind == DadaMagnetometer) {
            values[3] = (LONG)min(max(sample.Accuracy, 1u), 3u);
        }

        s->Feature.State = NT_SUCCESS(ready) && time &&
                           (kind != DadaSimpleOrientation || (ULONG)values[0] <= 5u) ? 2 : 4;
        HID_INPUT_REPORT report = { kConfigs[i].Feature.Id, s->Feature.State, 4, { 0 } };
        RtlCopyMemory(report.Value, s->Feature.State == 2 ? values : s->Report.Value, sizeof(values));

        if (report.State != s->Report.State) {
            report.Event = 2;
        } else if (s->Feature.Reporting == 1 || s->Feature.Reporting == 4) {
            continue;
        } else if (report.State != 2 || time == s->Time || now < s->ReportDue) {
            continue;
        } else if (s->Time && (s->Feature.Reporting == 3 || s->Feature.Reporting == 6)) {
            ULONGLONG diff = 0;
            ULONG dims = IsQuaternionKind(kind) ? 4u
                       : (kind == DadaGyro || kind == DadaAccel || kind == DadaGravity ||
                          kind == DadaLinearAccel || kind == DadaMagnetometer) ? 3u : 1u;
            for (ULONG j = 0; j < dims; j++) {
                LONGLONG d = (LONGLONG)report.Value[j] - s->Report.Value[j];
                diff = max(diff, (ULONGLONG)(d < 0 ? -d : d));
            }
            BOOLEAN accuracy_changed =
                (IsQuaternionKind(kind) && report.Value[4] != s->Report.Value[4]) ||
                (kind == DadaMagnetometer && report.Value[3] != s->Report.Value[3]);
            if (!accuracy_changed &&
                (kind == DadaLight
                    ? diff * 10000ULL < max((ULONGLONG)s->Report.Value[0] * s->Feature.Sensitivity, 1ULL)
                    : diff < (kind == DadaSimpleOrientation ? 1u : max(s->Feature.Sensitivity, 1u)))) {
                continue;
            }
            report.Event = 6;
        }

        WDFREQUEST req;
        if (NT_SUCCESS(WdfIoQueueRetrieveNextRequest(hub->Reads, &req))) {
            NTSTATUS copy_st = CopyOut(req, &report, kConfigs[i].ReportSize);
            if (NT_SUCCESS(copy_st)) {
                s->Report = report;
                s->Time = report.Event == 2 ? 0 : time;
                s->ReportDue = s->Time ? now + (ULONGLONG)s->Feature.Interval * 10000ULL : 0;
            }
            WdfRequestComplete(req, copy_st);
        }
    }
    ScheduleHub(hub);
}

static ULONG ReadAxisSignMaskParameter(VOID) {
    ULONG mask = 0;
    WDFKEY key = NULL;
    if (NT_SUCCESS(WdfDriverOpenParametersRegistryKey(WdfGetDriver(), KEY_READ, WDF_NO_OBJECT_ATTRIBUTES, &key))) {
        DECLARE_CONST_UNICODE_STRING(val_name, L"AxisSignMask");
        (VOID)WdfRegistryQueryULong(key, &val_name, &mask);
        WdfRegistryClose(key);
    }
    return mask & 7u;
}

static NTSTATUS CreateRpcControlDevice(HUB_CONTEXT *hub) {
    DECLARE_CONST_UNICODE_STRING(kControlSddl, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)");
    PWDFDEVICE_INIT cinit = WdfControlDeviceInitAllocate(
        WdfGetDriver(), &kControlSddl);
    if (!cinit) return STATUS_INSUFFICIENT_RESOURCES;

    DECLARE_CONST_UNICODE_STRING(nt_name, L"\\Device\\DadaSensorsRpc");
    DECLARE_CONST_UNICODE_STRING(dos_name, L"\\DosDevices\\DadaSensorsRpc");
    NTSTATUS status = WdfDeviceInitAssignName(cinit, &nt_name);
    if (!NT_SUCCESS(status)) {
        WdfDeviceInitFree(cinit);
        return status;
    }
    WdfDeviceInitSetIoType(cinit, WdfDeviceIoBuffered);

    WDF_FILEOBJECT_CONFIG fcfg;
    WDF_FILEOBJECT_CONFIG_INIT(&fcfg, WDF_NO_EVENT_CALLBACK, WDF_NO_EVENT_CALLBACK, DadaTransportFileCleanup);
    WdfDeviceInitSetFileObjectConfig(cinit, &fcfg, WDF_NO_OBJECT_ATTRIBUTES);

    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    WDFDEVICE cdev = NULL;
    status = WdfDeviceCreate(&cinit, &attrs, &cdev);
    if (!NT_SUCCESS(status)) {
        if (cinit) WdfDeviceInitFree(cinit);
        return status;
    }
    status = WdfDeviceCreateSymbolicLink(cdev, &dos_name);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(cdev);
        return status;
    }
    WDF_IO_QUEUE_CONFIG qcfg;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qcfg, WdfIoQueueDispatchParallel);
    qcfg.PowerManaged = WdfFalse;
    qcfg.EvtIoDeviceControl = DadaTransportControlIo;
    status = WdfIoQueueCreate(cdev, &qcfg, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(cdev);
        return status;
    }
    WdfControlFinishInitializing(cdev);
    hub->ControlDevice = cdev;
    return STATUS_SUCCESS;
}

static NTSTATUS HubD0Entry(WDFDEVICE device, WDF_POWER_DEVICE_STATE previous) {
    UNREFERENCED_PARAMETER(previous);
    HUB_CONTEXT *hub = HubContext(device);
    NTSTATUS status = DadaTransportStart(device, ReadAxisSignMaskParameter());
    if (!NT_SUCCESS(status)) return status;
    hub->On = TRUE;
    for (ULONG i = 0; i < RTL_NUMBER_OF(hub->Sensors); i++) {
        hub->Sensors[i].Due = hub->Sensors[i].ReportDue = hub->Sensors[i].Time = 0;
    }
    ScheduleHub(hub);
    return STATUS_SUCCESS;
}

static NTSTATUS HubD0Exit(WDFDEVICE device, WDF_POWER_DEVICE_STATE target) {
    UNREFERENCED_PARAMETER(target);
    HUB_CONTEXT *hub = HubContext(device);
    hub->On = FALSE;
    WdfTimerStop(hub->Timer, TRUE);
    DadaTransportStop();
    return STATUS_SUCCESS;
}

static VOID HubEvtCleanup(WDFOBJECT object) {
    HUB_CONTEXT *hub = HubContext(object);
    DadaTransportStop();
    if (hub->ControlDevice != NULL) {
        WdfObjectDelete(hub->ControlDevice);
        hub->ControlDevice = NULL;
    }
}

static VOID HubInternalIoControl(WDFQUEUE queue, WDFREQUEST request, size_t output, size_t input, ULONG code) {
    HUB_CONTEXT *hub = HubContext(WdfIoQueueGetDevice(queue));
    NTSTATUS status = STATUS_NOT_SUPPORTED;
    switch (code) {
    case IOCTL_HID_GET_DEVICE_DESCRIPTOR:
        status = CopyOut(request, &kHidDescriptor, sizeof(kHidDescriptor));
        break;
    case IOCTL_HID_GET_DEVICE_ATTRIBUTES:
        status = CopyOut(request, &kHidAttributes, sizeof(kHidAttributes));
        break;
    case IOCTL_HID_GET_REPORT_DESCRIPTOR:
        status = CopyOut(request, kHidReportDescriptor, sizeof(kHidReportDescriptor));
        break;
    case IOCTL_HID_READ_REPORT:
        status = WdfRequestForwardToIoQueue(request, hub->Reads);
        if (NT_SUCCESS(status)) return;
        break;
    case IOCTL_HID_GET_FEATURE:
    case IOCTL_HID_SET_FEATURE:
    case IOCTL_HID_GET_INPUT_REPORT: {
        PHID_XFER_PACKET p = (PHID_XFER_PACKET)WdfRequestWdmGetIrp(request)->UserBuffer;
        if ((code == IOCTL_HID_SET_FEATURE ? input : output) < sizeof(HID_XFER_PACKET) || !p || !p->reportBuffer) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        ULONG idx = 0;
        while (idx < RTL_NUMBER_OF(hub->Sensors) && kConfigs[idx].Feature.Id != p->reportId) ++idx;
        if (idx == RTL_NUMBER_OF(hub->Sensors)) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        HUB_SENSOR *s = &hub->Sensors[idx];
        size_t size = (code == IOCTL_HID_GET_INPUT_REPORT) ? kConfigs[idx].ReportSize : kConfigs[idx].FeatureSize;
        if (p->reportBufferLen < size) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        if (code == IOCTL_HID_SET_FEATURE) {
            HID_FEATURE_REPORT f;
            RtlZeroMemory(&f, sizeof(f));
            RtlCopyMemory(&f, p->reportBuffer, size);
            if (f.Id != p->reportId || f.Reporting < 1 || f.Reporting > 6 || f.Power < 1 || f.Power > 6 ||
                f.Interval < s->Feature.MinimumInterval || f.Interval > 60000u ||
                (!idx && f.Sensitivity > 10000u)) {
                status = STATUS_INVALID_PARAMETER;
                break;
            }
            s->Feature.Reporting = f.Reporting;
            s->Feature.Power = f.Power;
            s->Feature.Interval = f.Interval;
            s->Feature.Sensitivity = f.Sensitivity;
            s->Due = s->ReportDue = s->Time = 0;
            WdfTimerStop(hub->Timer, FALSE);
            ScheduleHub(hub);
        } else if (code == IOCTL_HID_GET_INPUT_REPORT) {
            HID_INPUT_REPORT r = s->Report;
            r.Event = 5;
            RtlCopyMemory(p->reportBuffer, &r, size);
        } else {
            RtlCopyMemory(p->reportBuffer, &s->Feature, size);
        }
        if (code != IOCTL_HID_SET_FEATURE) WdfRequestSetInformation(request, size);
        status = STATUS_SUCCESS;
        break;
    }
    case IOCTL_HID_GET_STRING: {
        WDF_REQUEST_PARAMETERS params;
        WDF_REQUEST_PARAMETERS_INIT(&params);
        WdfRequestGetParameters(request, &params);
        ULONG str_id = PtrToUlong(params.Parameters.DeviceIoControl.Type3InputBuffer) & 0xffffu;
        static const WCHAR kVendor[] = L"Xiaomi", kProduct[] = L"Xiaomi 15 Sensors", kSerial[] = L"DADASENSORS";
        status = str_id == HID_STRING_ID_IMANUFACTURER   ? CopyOut(request, kVendor, sizeof(kVendor))
               : str_id == HID_STRING_ID_IPRODUCT        ? CopyOut(request, kProduct, sizeof(kProduct))
               : str_id == HID_STRING_ID_ISERIALNUMBER   ? CopyOut(request, kSerial, sizeof(kSerial))
                                                         : STATUS_NOT_SUPPORTED;
        break;
    }
    }
    WdfRequestComplete(request, status);
}

static NTSTATUS HubDeviceAdd(WDFDRIVER driver, PWDFDEVICE_INIT init) {
    UNREFERENCED_PARAMETER(driver);
    WdfFdoInitSetFilter(init);
    WDF_PNPPOWER_EVENT_CALLBACKS pnp;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnp);
    pnp.EvtDeviceD0Entry = HubD0Entry;
    pnp.EvtDeviceD0Exit = HubD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(init, &pnp);

    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, HUB_CONTEXT);
    attrs.SynchronizationScope = WdfSynchronizationScopeDevice;
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    attrs.EvtCleanupCallback = HubEvtCleanup;

    WDFDEVICE device = NULL;
    NTSTATUS status = WdfDeviceCreate(&init, &attrs, &device);
    if (!NT_SUCCESS(status)) return status;

    HUB_CONTEXT *hub = HubContext(device);
    for (ULONG i = 0; i < RTL_NUMBER_OF(hub->Sensors); i++) {
        hub->Sensors[i].Feature = kConfigs[i].Feature;
        hub->Sensors[i].Report = (HID_INPUT_REPORT){ kConfigs[i].Feature.Id, 4, 1, { 0 } };
    }

    WDF_IO_QUEUE_CONFIG qcfg;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qcfg, WdfIoQueueDispatchParallel);
    qcfg.PowerManaged = WdfFalse;
    qcfg.EvtIoInternalDeviceControl = HubInternalIoControl;
    status = WdfIoQueueCreate(device, &qcfg, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
    if (!NT_SUCCESS(status)) return status;

    WDF_IO_QUEUE_CONFIG_INIT(&qcfg, WdfIoQueueDispatchManual);
    qcfg.PowerManaged = WdfFalse;
    status = WdfIoQueueCreate(device, &qcfg, WDF_NO_OBJECT_ATTRIBUTES, &hub->Reads);
    if (!NT_SUCCESS(status)) return status;

    WDF_TIMER_CONFIG tcfg;
    WDF_TIMER_CONFIG_INIT(&tcfg, HubPollTimer);
    WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ParentObject = device;
    attrs.ExecutionLevel = WdfExecutionLevelPassive;
    status = WdfTimerCreate(&tcfg, &attrs, &hub->Timer);
    if (!NT_SUCCESS(status)) return status;

    return CreateRpcControlDevice(hub);
}

NTSTATUS DriverEntry(PDRIVER_OBJECT driver, PUNICODE_STRING path) {
    WDF_DRIVER_CONFIG config;
    WDF_DRIVER_CONFIG_INIT(&config, HubDeviceAdd);
    config.DriverPoolTag = 'SdaD';
    return WdfDriverCreate(driver, path, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}

NTSTATUS DadaSensorsEntry(PDRIVER_OBJECT driver, PUNICODE_STRING path) {
    __security_init_cookie();
    return FxDriverEntry(driver, path);
}

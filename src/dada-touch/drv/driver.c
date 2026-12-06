/* SPDX-License-Identifier: GPL-3.0-or-later */
/* HID plumbing derived from Ace 5 Pro syna-touch; board binding is dada-only. */
#include <ntddk.h>
#include <wdf.h>
#include <hidport.h>
#include "hummer_spi.h"
#include "hummer_rpmh.h"
#include "tcm.h"
#include "tap_haptics.h"
#include "public.h"
#include "entry_trace.h"
#include "smmu_broker.h"
#include "../../dada-haptics/abi.h"
#include "../../platform/lock.h"

DRIVER_INITIALIZE DriverEntry;
DRIVER_INITIALIZE DadaImageEntry;
DRIVER_INITIALIZE FxDriverEntry;
void __security_init_cookie(void);

/* Initialize GS before any protected helper or the WDF entry stub runs. */
__declspec(safebuffers) NTSTATUS DadaImageEntry(PDRIVER_OBJECT object, PUNICODE_STRING path)
{
    __security_init_cookie();
    DadaTraceInit(path); DadaTrace(1, STATUS_SUCCESS);
    NTSTATUS status = FxDriverEntry(object, path);
    DadaTrace(3, status);
    return status;
}
EVT_WDF_DRIVER_DEVICE_ADD DadaAdd;
EVT_WDF_DEVICE_PREPARE_HARDWARE DadaPrepare;
EVT_WDF_DEVICE_RELEASE_HARDWARE DadaRelease;
EVT_WDF_DEVICE_D0_ENTRY DadaStart;
EVT_WDF_DEVICE_D0_EXIT DadaStop;
EVT_WDF_IO_QUEUE_IO_INTERNAL_DEVICE_CONTROL DadaHid;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL DadaSnapshot;
EVT_WDF_TIMER DadaPoll;
EVT_WDF_OBJECT_CONTEXT_CLEANUP DadaCleanup;
EVT_WDF_OBJECT_CONTEXT_CLEANUP DadaDiagCleanup;

#define POINT_DESC 0x05,0x0d,0x09,0x22,0xa1,0x02,0x09,0x42,0x25,0x01,0x75,0x01,0x81,0x02,0x09,0x32, \
    0x81,0x02,0x09,0x47,0x81,0x02,0x95,0x05,0x81,0x03,0x75,0x08,0x95,0x01,0x09,0x51, \
    0x25,0x09,0x81,0x02,0x05,0x01,0x26,0xff,0x7f,0x75,0x10,0x09,0x30,0x81,0x02,0x26,0xff,0x7f, \
    0x09,0x31,0x81,0x02,0xc0
static const UCHAR ReportDescriptor[] = {
    0x05,0x0d,0x09,0x04,0xa1,0x01,0x85,DTC_REPORT_ID,0x15,0x00,0x95,0x01,
    POINT_DESC,POINT_DESC,POINT_DESC,POINT_DESC,POINT_DESC,
    POINT_DESC,POINT_DESC,POINT_DESC,POINT_DESC,POINT_DESC,
    0x05,0x0d,0x09,0x54,0x75,0x08,0x95,0x01,0x25,0x0a,0x81,0x02,
    0x09,0x55,0xb1,0x02,0xc0
};
static const HID_DESCRIPTOR HidDescriptor = {9,0x21,0x0100,0,1,{{0x22,sizeof(ReportDescriptor)}}};
static const HID_DEVICE_ATTRIBUTES HidAttributes = {sizeof(HID_DEVICE_ATTRIBUTES),0x06cb,0x3910,0x0100,{0}};
C_ASSERT(sizeof(DTC_HID_REPORT) == 62);

typedef struct {
    WDFDEVICE device;
    WDFQUEUE reports;
    WDFTIMER poll;
    WDFWAITLOCK lock;
    WDFDEVICE diagnostic;
    PVOID mapped[9];
    ULONG mapped_count;
    HSP_CTX spi;
    HRPMH rpmh;
    DTC_CONTEXT tcm;
    volatile LONG stopping;
    DADA_TOUCH_SNAPSHOT snapshot;
    DTC_HID_REPORT pending;
    BOOLEAN pending_valid;
    DTH_STATE tap;
    WDFIOTARGET haptics;
    ULONGLONG haptics_retry_after_ms;
    DADA_SMMU_STAGE1_STATE stage1;
} DADA_CONTEXT;
WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DADA_CONTEXT, DadaContext);
typedef struct { WDFDEVICE target; } DADA_DIAG_CONTEXT;
WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DADA_DIAG_CONTEXT, DadaDiagContext);

VOID DadaDiagCleanup(WDFOBJECT object)
{
    WDFDEVICE target = DadaDiagContext(object)->target;
    if (target) WdfObjectDereference(target);
}
VOID DadaCleanup(WDFOBJECT object)
{
    DADA_CONTEXT *d = DadaContext(object);
    if (d->diagnostic) { WdfObjectDelete(d->diagnostic); d->diagnostic = NULL; }
}

static NTSTATUS create_diagnostic(WDFDRIVER driver, WDFDEVICE target)
{
    DECLARE_CONST_UNICODE_STRING(security, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)");
    DECLARE_CONST_UNICODE_STRING(name, L"\\Device\\DadaTouchDiag");
    DECLARE_CONST_UNICODE_STRING(link, L"\\DosDevices\\DadaTouchDiag");
    PWDFDEVICE_INIT init = WdfControlDeviceInitAllocate(driver, &security);
    if (!init) return STATUS_INSUFFICIENT_RESOURCES;
    WdfDeviceInitSetIoType(init, WdfDeviceIoBuffered);
    WdfDeviceInitSetExclusive(init, FALSE);
    NTSTATUS status = WdfDeviceInitAssignName(init, &name);
    DadaTrace(41, status);
    if (!NT_SUCCESS(status)) { WdfDeviceInitFree(init); return status; }
    WDF_OBJECT_ATTRIBUTES attributes;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attributes, DADA_DIAG_CONTEXT);
    attributes.ExecutionLevel = WdfExecutionLevelPassive;
    attributes.EvtCleanupCallback = DadaDiagCleanup;
    WDFDEVICE device;
    status = WdfDeviceCreate(&init, &attributes, &device);
    DadaTrace(42, status);
    if (!NT_SUCCESS(status)) { if (init) WdfDeviceInitFree(init); return status; }
    WdfObjectReference(target); DadaDiagContext(device)->target = target;
    DadaContext(target)->diagnostic = device;
    status = WdfDeviceCreateSymbolicLink(device, &link);
    DadaTrace(43, status);
    if (!NT_SUCCESS(status)) return status;
    WDF_IO_QUEUE_CONFIG queue;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queue, WdfIoQueueDispatchParallel);
    queue.PowerManaged = WdfFalse; queue.EvtIoDeviceControl = DadaSnapshot;
    status = WdfIoQueueCreate(device, &queue, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
    DadaTrace(44, status);
    if (NT_SUCCESS(status)) WdfControlFinishInitializing(device);
    return status;
}

static const ULONG Bases[] = {0x00a88000,0x00a14000,0x0f128000,0x00100000,
                             0x16520000,0x81c60000,0x15000000,0x0f1a1000,0x15001000};
static const ULONG Sizes[] = {0x4000,0x10000,0x4000,0x60000,0x10000,0x20000,0x1000,0x2000,0xff000};

static NTSTATUS copy_report(WDFREQUEST request, const VOID *source, size_t bytes)
{
    WDFMEMORY memory;
    NTSTATUS status = WdfRequestRetrieveOutputMemory(request, &memory);
    if (!NT_SUCCESS(status)) return status;
    status = WdfMemoryCopyFromBuffer(memory, 0, (PVOID)source, bytes);
    if (NT_SUCCESS(status)) WdfRequestSetInformation(request, bytes);
    return status;
}

NTSTATUS DriverEntry(PDRIVER_OBJECT object, PUNICODE_STRING path)
{
    DadaTrace(10, STATUS_SUCCESS);
    WDF_DRIVER_CONFIG config;
    WDF_DRIVER_CONFIG_INIT(&config, DadaAdd);
    NTSTATUS status = WdfDriverCreate(object, path, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
    DadaTrace(11, status); return status;
}

NTSTATUS DadaAdd(WDFDRIVER driver, PWDFDEVICE_INIT init)
{
    UNICODE_STRING service_path;
    RtlInitUnicodeString(&service_path, WdfDriverGetRegistryPath(driver));
    DadaTraceInit(&service_path);
    DadaTrace(20, STATUS_SUCCESS);
    WDF_PNPPOWER_EVENT_CALLBACKS callbacks;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&callbacks);
    callbacks.EvtDevicePrepareHardware = DadaPrepare;
    callbacks.EvtDeviceReleaseHardware = DadaRelease;
    callbacks.EvtDeviceD0Entry = DadaStart; callbacks.EvtDeviceD0Exit = DadaStop;
    WdfFdoInitSetFilter(init); WdfDeviceInitSetPnpPowerEventCallbacks(init, &callbacks);
    WdfDeviceInitSetIoType(init, WdfDeviceIoBuffered);
    WDF_OBJECT_ATTRIBUTES attributes;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attributes, DADA_CONTEXT);
    attributes.ExecutionLevel = WdfExecutionLevelPassive;
    attributes.EvtCleanupCallback = DadaCleanup;
    WDFDEVICE device;
    NTSTATUS status = WdfDeviceCreate(&init, &attributes, &device);
    DadaTrace(21, status);
    if (!NT_SUCCESS(status)) return status;
    DADA_CONTEXT *d = DadaContext(device); d->device = device;
    WDF_OBJECT_ATTRIBUTES_INIT(&attributes); attributes.ParentObject = device;
    status = WdfWaitLockCreate(&attributes, &d->lock);
    DadaTrace(22, status);
    if (!NT_SUCCESS(status)) return status;
    WDF_IO_QUEUE_CONFIG queue;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queue, WdfIoQueueDispatchParallel);
    queue.EvtIoInternalDeviceControl = DadaHid;
    status = WdfIoQueueCreate(device, &queue, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
    DadaTrace(23, status);
    if (!NT_SUCCESS(status)) return status;
    WDF_IO_QUEUE_CONFIG_INIT(&queue, WdfIoQueueDispatchManual);
    status = WdfIoQueueCreate(device, &queue, WDF_NO_OBJECT_ATTRIBUTES, &d->reports);
    DadaTrace(24, status);
    if (!NT_SUCCESS(status)) return status;
    WDF_OBJECT_ATTRIBUTES_INIT(&attributes); attributes.ParentObject = device;
    (VOID)WdfIoTargetCreate(device, &attributes, &d->haptics);
    status = create_diagnostic(driver, device);
    DadaTrace(25, status); return status;
}

NTSTATUS DadaPrepare(WDFDEVICE device, WDFCMRESLIST raw, WDFCMRESLIST resources)
{
    DadaTrace(30, STATUS_SUCCESS);
    UNREFERENCED_PARAMETER(raw);
    DADA_CONTEXT *d = DadaContext(device); d->snapshot.stage = 1;
    /* Validate the entire translated resource list before mapping anything. */
    ULONG count = WdfCmResourceListGetCount(resources), found = 0;
    for (ULONG i = 0; i < count; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR r = WdfCmResourceListGetDescriptor(resources, i);
        if (!r || r->Type != CmResourceTypeMemory || found >= RTL_NUMBER_OF(Bases) ||
            r->u.Memory.Start.QuadPart != Bases[found] || r->u.Memory.Length != Sizes[found])
            return STATUS_DEVICE_CONFIGURATION_ERROR;
        found++;
    }
    if (found != RTL_NUMBER_OF(Bases)) return STATUS_DEVICE_CONFIGURATION_ERROR;
    for (ULONG i = 0; i < found; i++) {
        PHYSICAL_ADDRESS address; address.QuadPart = Bases[i];
        d->mapped[i] = MmMapIoSpaceEx(address, Sizes[i], (i == 5 ? PAGE_READONLY : PAGE_READWRITE) | PAGE_NOCACHE);
        if (!d->mapped[i]) {
            for (ULONG j = 0; j < i; j++) MmUnmapIoSpace(d->mapped[j], Sizes[j]);
            return STATUS_INSUFFICIENT_RESOURCES;
        }
    }
    d->mapped_count = found;
    DadaTrace(31, STATUS_SUCCESS);
    return STATUS_SUCCESS;
}

static int attention(void *cookie)
{
    DADA_CONTEXT *d = cookie;
    return !(READ_REGISTER_ULONG((PULONG)((PUCHAR)d->mapped[7] + 0x1004)) & 1u);
}
static void delay(void *cookie, unsigned ms)
{
    UNREFERENCED_PARAMETER(cookie);
    LARGE_INTEGER interval; interval.QuadPart = -(LONGLONG)ms * 10000;
    KeDelayExecutionThread(KernelMode, FALSE, &interval);
}
static int transfer(void *cookie, const uint8_t *tx, uint8_t *rx, size_t bytes)
{
    DADA_CONTEXT *d = cookie;
    struct hsp_cfg cfg = {4,0,0,d->spi.ClockDivider,0,0};
    return NT_SUCCESS(HspXfer(&d->spi, &cfg, tx, rx, (ULONG)bytes)) ? 0 : -1;
}

NTSTATUS DadaStart(WDFDEVICE device, WDF_POWER_DEVICE_STATE previous)
{
    DadaTrace(50, STATUS_SUCCESS);
    UNREFERENCED_PARAMETER(previous);
    DADA_CONTEXT *d = DadaContext(device);
    if (d->spi.CommandUncertain) return STATUS_SUCCESS;
    DadaTrace(70, STATUS_SUCCESS);
    NTSTATUS status = HspInit(&d->spi, device, d->mapped[0], d->mapped[1], d->mapped[3], d->mapped[6]);
    DadaTrace(71, status);
    if (!NT_SUCCESS(status)) goto done;
    d->spi.SmmuContext = d->mapped[8];
    d->snapshot.stage = 2;
    status = HrpmhInit(&d->rpmh, d->mapped[4], d->mapped[5]);
    if (!NT_SUCCESS(status)) goto done;
    status = HrpmhVoteLdo(&d->rpmh, 12, 1800);
    if (!NT_SUCCESS(status)) goto done;
    status = HrpmhVoteLdo(&d->rpmh, 16, 3000);
    if (!NT_SUCCESS(status)) goto done;
    d->snapshot.stage = 3;
    DadaTrace(72, STATUS_SUCCESS);
    status = HspClocksOn(&d->spi); if (!NT_SUCCESS(status)) goto done;
    DadaTrace(73, STATUS_SUCCESS);
    /* Do not run transfers against an unloaded or non-SPI serial-engine image. */
    if (((READ_REGISTER_ULONG((PULONG)((PUCHAR)d->mapped[0] + 0x68)) >> 8) & 0xffu) != 1) {
        status = STATUS_DEVICE_CONFIGURATION_ERROR; goto done;
    }
    d->snapshot.stage = 4;
    status = HspResetAndConfigurePins(&d->spi, d->mapped[2], d->mapped[7]);
    if (!NT_SUCCESS(status)) goto done;
    d->snapshot.stage = 5;
    DadaTrace(74, STATUS_SUCCESS);
    status = HspConfigureSmmu(&d->spi); DadaTrace(75, status); if (!NT_SUCCESS(status)) goto done;
    d->snapshot.stage = 6;
    DadaTrace(76, STATUS_SUCCESS);
    status = HspStartDma(&d->spi); DadaTrace(77, status); if (!NT_SUCCESS(status)) goto done;
    d->snapshot.stage = 7;
    DadaTrace(78, STATUS_SUCCESS);
    DTC_IO io = {d, transfer, delay, attention};
    int result = DtcInitialize(&d->tcm, &io);
    DadaTrace(79, (ULONG)result);
    if (result != DTC_OK) { status = STATUS_DEVICE_PROTOCOL_ERROR; goto done; }
    WDF_TIMER_CONFIG timer; WDF_TIMER_CONFIG_INIT(&timer, DadaPoll); timer.AutomaticSerialization = FALSE;
    WDF_OBJECT_ATTRIBUTES attrs; WDF_OBJECT_ATTRIBUTES_INIT(&attrs);
    attrs.ParentObject = device; attrs.ExecutionLevel = WdfExecutionLevelPassive;
    if (!d->poll) { status = WdfTimerCreate(&timer, &attrs, &d->poll); if (!NT_SUCCESS(status)) goto done; }
    DthReset(&d->tap);
    InterlockedExchange(&d->stopping, 0); d->snapshot.stage = 8;
    WdfTimerStart(d->poll, WDF_REL_TIMEOUT_IN_MS(8));
done:
    /* Persist owned protocol state before any failure-path hardware cleanup. */
    DadaTrace(130, d->tcm.init_stage); DadaTrace(131, d->tcm.last_command);
    DadaTrace(132, d->tcm.code); DadaTrace(133, d->tcm.length); DadaTrace(134, d->tcm.messages);
    DadaTrace(135, d->tcm.build_id); DadaTrace(136, d->tcm.max_write); DadaTrace(137, d->tcm.config_size);
    DadaTrace(138, d->tcm.max_x); DadaTrace(139, d->tcm.max_y); DadaTrace(140, d->tcm.max_contacts);
    DadaTrace(141, d->tcm.app_status);
    for (ULONG i = 0; i < d->tcm.command_log_count; i++) {
        const DTC_COMMAND_RECORD *command = &d->tcm.command_log[i];
        DadaTrace(240, command->request); DadaTrace(241, command->response);
        DadaTrace(242, (ULONG)command->result); DadaTrace(243, command->messages);
    }
    for (ULONG i = 0; i < 4; i++) {
        ULONG part; RtlCopyMemory(&part, d->tcm.part_number + 4 * i, sizeof(part));
        DadaTrace(142 + i, part);
    }
    DadaTrace(190, d->tcm.last_header); DadaTrace(191, d->tcm.continuation_header);
    DadaTrace(192, d->tcm.read_complete); DadaTrace(193, d->tcm.last_padding); DadaTrace(194, d->tcm.read_payload_bytes);
    DadaTrace(198, d->tcm.report_config_bytes);
    const UCHAR *format_data = d->tcm.report_config;
    ULONG format_bytes = d->tcm.report_config_bytes;
    if (!format_bytes && d->tcm.init_stage == 8 && d->tcm.last_command == 0x25) {
        format_data = d->tcm.payload;
        format_bytes = d->tcm.length < d->tcm.read_payload_bytes ? d->tcm.length : d->tcm.read_payload_bytes;
    }
    if (format_bytes > 128) format_bytes = 128;
    DadaTrace(199, format_bytes);
    for (ULONG i = 0; i < format_bytes; i += 4) {
        ULONG value = 0, bytes = format_bytes - i < 4 ? format_bytes - i : 4;
        RtlCopyMemory(&value, format_data + i, bytes);
        DadaTrace(200 + i / 4, value);
    }
    DadaTrace(50 + d->snapshot.stage, status);
    d->snapshot.last_status = (ULONG)status;
    DbgPrintEx(DPFLTR_IHVDRIVER_ID, DPFLTR_ERROR_LEVEL, "DadaTouch stage=%lu status=%08lx cmd=%02x response=%02x len=%u\n",
               d->snapshot.stage, status, d->tcm.last_command, d->tcm.code, d->tcm.length);
    if (!NT_SUCCESS(status)) {
        d->tcm.ready = 0;
        NTSTATUS stopped = HspDeinit(&d->spi);
        if (NT_SUCCESS(stopped)) {
            DadaTrace(127, STATUS_SUCCESS); HspRestoreBoard(&d->spi); DadaTrace(128, STATUS_SUCCESS);
        }
    }
    /* Retain the read-only status endpoint when hardware initialization fails.
     * No timer or HID input runs until tcm.ready is set. */
    return STATUS_SUCCESS;
}

static void deliver(DADA_CONTEXT *d)
{
    WDFREQUEST request;
    if (d->pending_valid && NT_SUCCESS(WdfIoQueueRetrieveNextRequest(d->reports, &request))) {
        NTSTATUS status = copy_report(request, &d->pending, sizeof(d->pending));
        WdfRequestComplete(request, status);
        if (NT_SUCCESS(status)) { d->snapshot.reports_delivered++; d->pending_valid = FALSE; }
    }
}

static void send_touch_haptics(DADA_CONTEXT *d, ULONGLONG now_ms, ULONG amplitude, ULONG src_flag)
{
    if (!d->haptics || now_ms < d->haptics_retry_after_ms || InterlockedCompareExchange(&d->stopping, 0, 0))
        return;
    DECLARE_CONST_UNICODE_STRING(name, L"\\Device\\QcomHaptics");
    WDF_IO_TARGET_OPEN_PARAMS p;
    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&p, &name, GENERIC_WRITE);
    p.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;
    if (!NT_SUCCESS(WdfIoTargetOpen(d->haptics, &p))) {
        d->haptics_retry_after_ms = now_ms + 1000ULL;
        return;
    }
    DADA_HAPTICS_PLAY_REQ req = { sizeof(req), amplitude, 18u, 0u, 27u, src_flag };
    WDF_MEMORY_DESCRIPTOR in_desc;
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&in_desc, &req, sizeof(req));
    WDF_REQUEST_SEND_OPTIONS opt;
    WDF_REQUEST_SEND_OPTIONS_INIT(&opt, WDF_REQUEST_SEND_OPTION_TIMEOUT);
    WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&opt, WDF_REL_TIMEOUT_IN_MS(5));
    (VOID)WdfIoTargetSendIoctlSynchronously(d->haptics, NULL, DADA_HAPTICS_PLAY_IOCTL, &in_desc, NULL, &opt, NULL);
    WdfIoTargetClose(d->haptics);
}

VOID DadaPoll(WDFTIMER timer)
{
    DADA_CONTEXT *d = DadaContext(WdfTimerGetParentObject(timer));
    if (InterlockedCompareExchange(&d->stopping, 0, 0)) return;
    ULONGLONG now_ms = KeQueryInterruptTime() / 10000ULL;
    uint16_t pressed = 0u, held = 0u;
    WdfWaitLockAcquire(d->lock, NULL);
    deliver(d);
    /* Keep undelivered lift events; do not advance controller state over them. */
    if (d->tcm.ready && !d->pending_valid && attention(d)) {
        int result = DtcRead(&d->tcm);
        if (result == DTC_OK && d->tcm.code == 0x11) {
            result = DtcDecode(&d->tcm, d->tcm.payload, d->tcm.length, &d->pending);
            if (result == DTC_OK) {
                d->pending_valid = TRUE;
                pressed = DthUpdate(&d->tap, now_ms, d->tcm.active, d->tcm.previous_x, d->tcm.previous_y);
            }
        }
        if (result < 0) {
            d->tcm.invalid_frames++; d->snapshot.last_status = STATUS_DEVICE_PROTOCOL_ERROR;
            DtcRelease(&d->tcm, &d->pending); d->pending_valid = TRUE;
            DthReset(&d->tap);
            if (result == DTC_IO_ERROR) d->tcm.ready = 0;
        }
        deliver(d);
    }
    if (d->tcm.ready)
        held = DthHold(&d->tap, now_ms);
    BOOLEAN again = d->tcm.ready;
    WdfWaitLockRelease(d->lock);
    if (held)
        send_touch_haptics(d, now_ms, 149u, DADA_HAPTICS_PLAY_SRC_TOUCH_HOLD);
    else if (pressed)
        send_touch_haptics(d, now_ms, 100u, DADA_HAPTICS_PLAY_SRC_TOUCH_TAP);
    if (again && !InterlockedCompareExchange(&d->stopping, 0, 0)) WdfTimerStart(timer, WDF_REL_TIMEOUT_IN_MS(8));
}

NTSTATUS DadaStop(WDFDEVICE device, WDF_POWER_DEVICE_STATE next)
{
    UNREFERENCED_PARAMETER(next);
    DADA_CONTEXT *d = DadaContext(device); InterlockedExchange(&d->stopping, 1);
    if (d->poll) WdfTimerStop(d->poll, TRUE);
    WdfWaitLockAcquire(d->lock, NULL);
    d->tcm.ready = 0; d->pending_valid = FALSE;
    DthReset(&d->tap);
    NTSTATUS status = HspDeinit(&d->spi);
    if (NT_SUCCESS(status)) HspRestoreBoard(&d->spi);
    WdfWaitLockRelease(d->lock);
    return status;
}
static uint32_t broker_read(void *cookie, uint32_t offset);
static void broker_write(void *cookie, uint32_t offset, uint32_t value);
static void broker_write64(void *cookie, uint32_t offset, uint64_t value);

NTSTATUS DadaRelease(WDFDEVICE device, WDFCMRESLIST resources)
{
    UNREFERENCED_PARAMETER(resources);
    DADA_CONTEXT *d = DadaContext(device);
    NTSTATUS status = DadaStop(device, WdfPowerDeviceD3Final);
    if (!NT_SUCCESS(status)) return status;
    WdfWaitLockAcquire(d->lock, NULL);
    if (d->stage1.active && d->mapped_count == 9) {
        PLATFORM_LOCK_GUARD guard = {0};
        if (NT_SUCCESS(PlatformLockAcquire(&guard, TRUE))) {
            DADA_SMMU_STAGE1_REQ off_req = { sizeof(off_req), DADA_SMMU_BROKER_VERSION, 0u, d->stage1.orig_smr & 0x7fffu, 0u, 0u, 0u, 0u, 0ULL };
            DADA_SMMU_STAGE1_REPLY off_rep;
            (VOID)DsbConfigureStage1(&off_rep, &d->stage1, &off_req, d, broker_read, broker_write, broker_write64, 0x100000);
            (VOID)PlatformLockRelease(&guard);
        }
    }
    for (ULONG i = 0; i < d->mapped_count; i++) { MmUnmapIoSpace(d->mapped[i], Sizes[i]); d->mapped[i] = NULL; }
    d->mapped_count = 0; WdfWaitLockRelease(d->lock); return STATUS_SUCCESS;
}

VOID DadaHid(WDFQUEUE queue, WDFREQUEST request, size_t output, size_t input, ULONG code)
{
    UNREFERENCED_PARAMETER(output); UNREFERENCED_PARAMETER(input);
    NTSTATUS status;
    switch (code) {
    case IOCTL_HID_GET_DEVICE_DESCRIPTOR: status = copy_report(request, &HidDescriptor, sizeof(HidDescriptor)); break;
    case IOCTL_HID_GET_DEVICE_ATTRIBUTES: status = copy_report(request, &HidAttributes, sizeof(HidAttributes)); break;
    case IOCTL_HID_GET_REPORT_DESCRIPTOR: status = copy_report(request, ReportDescriptor, sizeof(ReportDescriptor)); break;
    case IOCTL_HID_READ_REPORT:
        status = WdfRequestForwardToIoQueue(request, DadaContext(WdfIoQueueGetDevice(queue))->reports);
        if (NT_SUCCESS(status)) return;
        break;
    case IOCTL_HID_GET_FEATURE: {
        WDF_REQUEST_PARAMETERS params; WDF_REQUEST_PARAMETERS_INIT(&params); WdfRequestGetParameters(request, &params);
        if (params.Parameters.DeviceIoControl.OutputBufferLength < sizeof(HID_XFER_PACKET)) { status = STATUS_BUFFER_TOO_SMALL; break; }
        HID_XFER_PACKET packet; RtlCopyMemory(&packet, WdfRequestWdmGetIrp(request)->UserBuffer, sizeof(packet));
        if (packet.reportId != DTC_REPORT_ID || packet.reportBufferLen < 2) { status = STATUS_INVALID_PARAMETER; break; }
        packet.reportBuffer[0] = DTC_REPORT_ID; packet.reportBuffer[1] = DTC_CONTACTS;
        WdfRequestSetInformation(request, 2); status = STATUS_SUCCESS; break;
    }
    case IOCTL_HID_GET_STRING: {
        WDF_REQUEST_PARAMETERS params; WDF_REQUEST_PARAMETERS_INIT(&params); WdfRequestGetParameters(request, &params);
        ULONG id = PtrToUlong(params.Parameters.DeviceIoControl.Type3InputBuffer) & 0xffff;
        const WCHAR manufacturer[] = L"Synaptics", product[] = L"Xiaomi 15 S3910 Touchscreen";
        if (id == HID_STRING_ID_IMANUFACTURER) status = copy_report(request, manufacturer, sizeof(manufacturer));
        else if (id == HID_STRING_ID_IPRODUCT) status = copy_report(request, product, sizeof(product));
        else status = STATUS_NOT_SUPPORTED;
        break;
    }
    default: status = STATUS_NOT_SUPPORTED; break;
    }
    WdfRequestComplete(request, status);
}

static uint32_t broker_read(void *cookie, uint32_t offset)
{
    DADA_CONTEXT *d = cookie;
    if (offset >= 0x100000 || (offset & 3)) return UINT32_MAX;
    PUCHAR base = offset < 0x1000 ? d->mapped[6] : d->mapped[8];
    return READ_REGISTER_ULONG((volatile ULONG *)(base + (offset < 0x1000 ? offset : offset - 0x1000)));
}
static void broker_write(void *cookie, uint32_t offset, uint32_t value)
{
    DADA_CONTEXT *d = cookie;
    if (offset >= 0x100000 || (offset & 3)) return;
    PUCHAR base = offset < 0x1000 ? d->mapped[6] : d->mapped[8];
    WRITE_REGISTER_ULONG((volatile ULONG *)(base + (offset < 0x1000 ? offset : offset - 0x1000)), value);
}
static void broker_write64(void *cookie, uint32_t offset, uint64_t value)
{
    DADA_CONTEXT *d = cookie;
    if (offset + 8u > 0x100000u || (offset & 7u) || offset < 0x1000u) return;
    WRITE_REGISTER_ULONG64((volatile ULONG64 *)((PUCHAR)d->mapped[8] + (offset - 0x1000u)), value);
}
static int broker_configure(DADA_CONTEXT *d, DSB_REPLY *reply)
{
    __try { return DsbConfigureWlan(reply, d, broker_read, broker_write, 0x100000); }
    __except(EXCEPTION_EXECUTE_HANDLER) { reply->route_reason = DSB_IO_ERROR; return DSB_IO_ERROR; }
}
static void broker_request(WDFQUEUE queue, WDFREQUEST request, size_t input)
{
    if (WdfRequestGetRequestorMode(request) != KernelMode) {
        WdfRequestComplete(request, STATUS_ACCESS_DENIED); return;
    }
    DSB_REQUEST *in; DSB_REPLY *reply;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(request, sizeof(*in), (PVOID *)&in, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }
    if (input != sizeof(*in) || in->size != sizeof(*in) || in->version != DADA_SMMU_BROKER_VERSION) {
        WdfRequestComplete(request, STATUS_INVALID_PARAMETER); return;
    }
    status = WdfRequestRetrieveOutputBuffer(request, sizeof(*reply), (PVOID *)&reply, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }
    RtlZeroMemory(reply, sizeof(*reply));
    reply->size = sizeof(*reply); reply->version = DADA_SMMU_BROKER_VERSION;
    DADA_CONTEXT *d = DadaContext(DadaDiagContext(WdfIoQueueGetDevice(queue))->target);
    WdfWaitLockAcquire(d->lock, NULL);
    if (d->mapped_count != 9 || d->stopping || !d->spi.SmmuReady) status = STATUS_DEVICE_NOT_READY;
    else {
        PLATFORM_LOCK_GUARD guard = {0}; status = PlatformLockAcquire(&guard, TRUE);
        if (NT_SUCCESS(status)) {
            int result = broker_configure(d, reply);
            status = result == DSB_OK ? STATUS_SUCCESS : STATUS_DEVICE_CONFIGURATION_ERROR;
            NTSTATUS released = PlatformLockRelease(&guard);
            if (NT_SUCCESS(status)) status = released;
        }
    }
    WdfWaitLockRelease(d->lock);
    DadaTrace(600, status);
    WdfRequestSetInformation(request, sizeof(*reply)); WdfRequestComplete(request, status);
}

static int broker_fastrpc_configure(DADA_CONTEXT *d, DSB_FASTRPC_REPLY *reply)
{
    __try { return DsbConfigureFastrpc(reply, d, broker_read, broker_write, 0x100000); }
    __except(EXCEPTION_EXECUTE_HANDLER) { reply->route_reason = DSB_IO_ERROR; return DSB_IO_ERROR; }
}
static int broker_audio_configure(DADA_CONTEXT *d, DSB_AUDIO_REPLY *reply)
{
    __try { return DsbConfigureAudio(reply, d, broker_read, broker_write, 0x100000); }
    __except(EXCEPTION_EXECUTE_HANDLER) { reply->route_reason = DSB_IO_ERROR; return DSB_IO_ERROR; }
}
static void broker_pair_request(WDFQUEUE queue, WDFREQUEST request, size_t input, BOOLEAN audio)
{
    if (WdfRequestGetRequestorMode(request) != KernelMode) {
        WdfRequestComplete(request, STATUS_ACCESS_DENIED); return;
    }
    DSB_REQUEST *in; DSB_FASTRPC_REPLY *reply;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(request, sizeof(*in), (PVOID *)&in, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }
    if (input != sizeof(*in) || in->size != sizeof(*in) || in->version != DADA_SMMU_BROKER_VERSION) {
        WdfRequestComplete(request, STATUS_INVALID_PARAMETER); return;
    }
    status = WdfRequestRetrieveOutputBuffer(request, sizeof(*reply), (PVOID *)&reply, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }
    RtlZeroMemory(reply, sizeof(*reply));
    reply->size = sizeof(*reply); reply->version = DADA_SMMU_BROKER_VERSION;
    DADA_CONTEXT *d = DadaContext(DadaDiagContext(WdfIoQueueGetDevice(queue))->target);
    WdfWaitLockAcquire(d->lock, NULL);
    if (d->mapped_count != 9 || d->stopping || !d->spi.SmmuReady) status = STATUS_DEVICE_NOT_READY;
    else {
        PLATFORM_LOCK_GUARD guard = {0}; status = PlatformLockAcquire(&guard, TRUE);
        if (NT_SUCCESS(status)) {
            int result = audio ? broker_audio_configure(d, reply) : broker_fastrpc_configure(d, reply);
            status = result == DSB_OK ? STATUS_SUCCESS : STATUS_DEVICE_CONFIGURATION_ERROR;
            NTSTATUS released = PlatformLockRelease(&guard);
            if (NT_SUCCESS(status)) status = released;
        }
    }
    WdfWaitLockRelease(d->lock);
    DadaTrace(audio ? 602 : 601, status);
    WdfRequestSetInformation(request, sizeof(*reply)); WdfRequestComplete(request, status);
}

static int broker_camera_configure(DADA_CONTEXT *d, DSB_CAMERA_REPLY *reply)
{
    __try { return DsbConfigureCamera(reply, d, broker_read, broker_write, 0x100000); }
    __except(EXCEPTION_EXECUTE_HANDLER) { reply->route_reason = DSB_IO_ERROR; return DSB_IO_ERROR; }
}
static void broker_camera_request(WDFQUEUE queue, WDFREQUEST request, size_t input)
{
    if (WdfRequestGetRequestorMode(request) != KernelMode) {
        WdfRequestComplete(request, STATUS_ACCESS_DENIED); return;
    }
    DSB_REQUEST *in; DSB_CAMERA_REPLY *reply;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(request, sizeof(*in), (PVOID *)&in, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }
    if (input != sizeof(*in) || in->size != sizeof(*in) || in->version != DADA_SMMU_BROKER_VERSION) {
        WdfRequestComplete(request, STATUS_INVALID_PARAMETER); return;
    }
    status = WdfRequestRetrieveOutputBuffer(request, sizeof(*reply), (PVOID *)&reply, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }
    RtlZeroMemory(reply, sizeof(*reply));
    reply->size = sizeof(*reply); reply->version = DADA_SMMU_BROKER_VERSION;
    DADA_CONTEXT *d = DadaContext(DadaDiagContext(WdfIoQueueGetDevice(queue))->target);
    WdfWaitLockAcquire(d->lock, NULL);
    if (d->mapped_count != 9 || d->stopping || !d->spi.SmmuReady) status = STATUS_DEVICE_NOT_READY;
    else {
        PLATFORM_LOCK_GUARD guard = {0}; status = PlatformLockAcquire(&guard, TRUE);
        if (NT_SUCCESS(status)) {
            int result = broker_camera_configure(d, reply);
            status = result == DSB_OK ? STATUS_SUCCESS : STATUS_DEVICE_CONFIGURATION_ERROR;
            NTSTATUS released = PlatformLockRelease(&guard);
            if (NT_SUCCESS(status)) status = released;
        }
    }
    WdfWaitLockRelease(d->lock);
    DadaTrace(603, status);
    WdfRequestSetInformation(request, sizeof(*reply)); WdfRequestComplete(request, status);
}

static int broker_route_configure(DADA_CONTEXT *d, const DADA_SMMU_ROUTE_REQ *in, DADA_SMMU_ROUTE_REPLY *reply)
{
    __try { return DsbSetRoute(reply, in->sid, in->s2cr, d, broker_read, broker_write, 0x100000); }
    __except(EXCEPTION_EXECUTE_HANDLER) { reply->route_reason = DSB_IO_ERROR; return DSB_IO_ERROR; }
}
static void broker_route_request(WDFQUEUE queue, WDFREQUEST request, size_t input)
{
    if (WdfRequestGetRequestorMode(request) != KernelMode) {
        WdfRequestComplete(request, STATUS_ACCESS_DENIED); return;
    }
    DADA_SMMU_ROUTE_REQ *in; DADA_SMMU_ROUTE_REPLY *reply;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(request, sizeof(*in), (PVOID *)&in, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }
    if (input != sizeof(*in) || in->size != sizeof(*in) || in->version != DADA_SMMU_BROKER_VERSION) {
        WdfRequestComplete(request, STATUS_INVALID_PARAMETER); return;
    }
    status = WdfRequestRetrieveOutputBuffer(request, sizeof(*reply), (PVOID *)&reply, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }
    RtlZeroMemory(reply, sizeof(*reply));
    reply->size = sizeof(*reply); reply->version = DADA_SMMU_BROKER_VERSION;
    DADA_CONTEXT *d = DadaContext(DadaDiagContext(WdfIoQueueGetDevice(queue))->target);
    WdfWaitLockAcquire(d->lock, NULL);
    if (d->mapped_count != 9 || d->stopping || !d->spi.SmmuReady) status = STATUS_DEVICE_NOT_READY;
    else {
        PLATFORM_LOCK_GUARD guard = {0}; status = PlatformLockAcquire(&guard, TRUE);
        if (NT_SUCCESS(status)) {
            int result = broker_route_configure(d, in, reply);
            status = result == DSB_OK ? STATUS_SUCCESS : STATUS_DEVICE_CONFIGURATION_ERROR;
            NTSTATUS released = PlatformLockRelease(&guard);
            if (NT_SUCCESS(status)) status = released;
        }
    }
    WdfWaitLockRelease(d->lock);
    DadaTrace(604, status);
    WdfRequestSetInformation(request, sizeof(*reply)); WdfRequestComplete(request, status);
}

static int broker_stage1_configure(DADA_CONTEXT *d, const DADA_SMMU_STAGE1_REQ *in, DADA_SMMU_STAGE1_REPLY *reply)
{
    __try { return DsbConfigureStage1(reply, &d->stage1, in, d, broker_read, broker_write, broker_write64, 0x100000); }
    __except(EXCEPTION_EXECUTE_HANDLER) { reply->route_reason = DSB_IO_ERROR; return DSB_IO_ERROR; }
}
static void broker_stage1_request(WDFQUEUE queue, WDFREQUEST request, size_t input)
{
    if (WdfRequestGetRequestorMode(request) != KernelMode) {
        WdfRequestComplete(request, STATUS_ACCESS_DENIED); return;
    }
    DADA_SMMU_STAGE1_REQ *in; DADA_SMMU_STAGE1_REPLY *reply;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(request, sizeof(*in), (PVOID *)&in, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }
    if (input != sizeof(*in) || in->size != sizeof(*in) || in->version != DADA_SMMU_BROKER_VERSION) {
        WdfRequestComplete(request, STATUS_INVALID_PARAMETER); return;
    }
    status = WdfRequestRetrieveOutputBuffer(request, sizeof(*reply), (PVOID *)&reply, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }
    RtlZeroMemory(reply, sizeof(*reply));
    reply->size = sizeof(*reply); reply->version = DADA_SMMU_BROKER_VERSION;
    DADA_CONTEXT *d = DadaContext(DadaDiagContext(WdfIoQueueGetDevice(queue))->target);
    WdfWaitLockAcquire(d->lock, NULL);
    if (d->mapped_count != 9 || d->stopping || !d->spi.SmmuReady) status = STATUS_DEVICE_NOT_READY;
    else {
        PLATFORM_LOCK_GUARD guard = {0}; status = PlatformLockAcquire(&guard, TRUE);
        if (NT_SUCCESS(status)) {
            int result = broker_stage1_configure(d, in, reply);
            status = result == DSB_OK ? STATUS_SUCCESS : STATUS_DEVICE_CONFIGURATION_ERROR;
            NTSTATUS released = PlatformLockRelease(&guard);
            if (NT_SUCCESS(status)) status = released;
        }
    }
    WdfWaitLockRelease(d->lock);
    DadaTrace(605, status);
    WdfRequestSetInformation(request, sizeof(*reply)); WdfRequestComplete(request, status);
}

VOID DadaSnapshot(WDFQUEUE queue, WDFREQUEST request, size_t output, size_t input, ULONG code)
{
    UNREFERENCED_PARAMETER(output);
    if (code == DADA_SMMU_WLAN_IOCTL) { broker_request(queue, request, input); return; }
    if (code == DADA_SMMU_FASTRPC_IOCTL) { broker_pair_request(queue, request, input, FALSE); return; }
    if (code == DADA_SMMU_AUDIO_IOCTL) { broker_pair_request(queue, request, input, TRUE); return; }
    if (code == DADA_SMMU_CAMERA_IOCTL) { broker_camera_request(queue, request, input); return; }
    if (code == DADA_SMMU_SET_ROUTE_IOCTL) { broker_route_request(queue, request, input); return; }
    if (code == DADA_SMMU_STAGE1_IOCTL) { broker_stage1_request(queue, request, input); return; }
    if (code != DADA_TOUCH_SNAPSHOT_IOCTL || input) { WdfRequestComplete(request, STATUS_INVALID_DEVICE_REQUEST); return; }
    DADA_TOUCH_SNAPSHOT *result;
    NTSTATUS status = WdfRequestRetrieveOutputBuffer(request, sizeof(*result), (PVOID *)&result, NULL);
    if (NT_SUCCESS(status)) {
        DADA_CONTEXT *d = DadaContext(DadaDiagContext(WdfIoQueueGetDevice(queue))->target);
        WdfWaitLockAcquire(d->lock, NULL); *result = d->snapshot;
        result->size = sizeof(*result); result->version = DADA_TOUCH_SNAPSHOT_VERSION; result->ready = d->tcm.ready;
        result->gpi_instance = d->spi.Gpii; result->source_clock_hz = d->spi.ClockRate; result->spi_divider = d->spi.ClockDivider;
        result->messages = d->tcm.messages; result->frames = d->tcm.frames; result->invalid_frames = d->tcm.invalid_frames;
        result->max_x = d->tcm.max_x; result->max_y = d->tcm.max_y; result->max_contacts = d->tcm.max_contacts;
        result->firmware_build = d->tcm.build_id; result->last_command = d->tcm.last_command;
        result->last_response = d->tcm.code; result->last_length = d->tcm.length;
        result->initialization_stage = d->tcm.init_stage;
        result->touch_reports = d->tcm.touch_reports; result->raw_reports = d->tcm.raw_reports;
        result->other_reports = d->tcm.other_reports;
        result->last_command_response = d->tcm.last_command_response;
        result->last_command_length = d->tcm.last_command_length;
        result->raw_prefix_bytes = d->tcm.raw_prefix_bytes;
        RtlCopyMemory(result->raw_prefix, d->tcm.raw_prefix, sizeof(result->raw_prefix));
        RtlCopyMemory(result->part_number, d->tcm.part_number, sizeof(d->tcm.part_number));
        result->transport = d->spi.FifoMode ? 1 : 2; result->fifo_disabled = d->spi.Fifo.interface_disabled;
        result->tx_depth = d->spi.Fifo.tx_depth; result->rx_depth = d->spi.Fifo.rx_depth;
        result->fifo_reason = d->spi.Fifo.reason; result->fifo_irq = d->spi.Fifo.last_irq;
        result->fifo_rx_status = d->spi.Fifo.last_rx; result->fifo_tx_bytes = d->spi.Fifo.tx_bytes;
        result->fifo_rx_bytes = d->spi.Fifo.rx_bytes;
        result->fifo_initial_disabled = d->spi.Fifo.initial_interface_disabled;
        result->fifo_control = d->spi.Fifo.fifo_control; result->geni_status = d->spi.Fifo.status;
        result->fifo_tx_status = d->spi.Fifo.tx_status; result->geni_command = d->spi.Fifo.command;
        result->geni_command_error = d->spi.Fifo.command_error; result->geni_firmware_error = d->spi.Fifo.firmware_error;
        result->geni_clock_control = d->spi.Fifo.clock_control; result->geni_master_clock = d->spi.Fifo.master_clock;
        result->geni_dma_mode = d->spi.Fifo.dma_mode; result->geni_ios = d->spi.Fifo.ios;
        result->geni_firmware_revision = d->spi.Fifo.firmware_revision; result->geni_clock_gate = d->spi.Fifo.clock_gate;
        result->geni_output_control = d->spi.Fifo.output_control; result->smmu = d->spi.SmmuSnapshot;
        WdfWaitLockRelease(d->lock); WdfRequestSetInformation(request, sizeof(*result));
    }
    WdfRequestComplete(request, status);
}

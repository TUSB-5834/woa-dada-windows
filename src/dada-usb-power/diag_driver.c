#include <ntddk.h>
#include <wdf.h>
#include "diag_public.h"
#include "smem_transport.h"

#define DADA_SMEM_PHYSICAL 0x81d00000ull
typedef struct {
    PUCHAR mapped;
    ULONG mapped_length, generation, windows_build, unexpected_writes, range_errors;
    BOOLEAN active;
    DADA_SMEM smem;
} DADA_DEVICE_CONTEXT;
WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DADA_DEVICE_CONTEXT, DadaContext)
DRIVER_INITIALIZE DriverEntry;
EVT_WDF_DRIVER_DEVICE_ADD DadaDeviceAdd;
EVT_WDF_DEVICE_PREPARE_HARDWARE DadaPrepareHardware;
EVT_WDF_DEVICE_RELEASE_HARDWARE DadaReleaseHardware;
EVT_WDF_DEVICE_D0_ENTRY DadaD0Entry;
EVT_WDF_DEVICE_D0_EXIT DadaD0Exit;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL DadaDeviceControl;

static uint32_t read32(void *cookie, unsigned region, uint32_t offset)
{
    DADA_DEVICE_CONTEXT *context = (DADA_DEVICE_CONTEXT *)cookie;
    if (region != DADA_SMEM_REGION || !context->active || !context->mapped ||
        (offset & 3) || context->mapped_length < 4 || offset > context->mapped_length - 4) {
        ++context->range_errors;
        return 0;
    }
    return READ_REGISTER_ULONG((volatile ULONG *)(context->mapped + offset));
}
static void write32(void *cookie, unsigned region, uint32_t offset, uint32_t value)
{
    DADA_DEVICE_CONTEXT *context = (DADA_DEVICE_CONTEXT *)cookie;
    UNREFERENCED_PARAMETER(region); UNREFERENCED_PARAMETER(offset); UNREFERENCED_PARAMETER(value);
    ++context->unexpected_writes;
    /* Diagnostic mode never writes shared memory, locks, IPCC or PMIC. */
}
static void fence(void *cookie) { UNREFERENCED_PARAMETER(cookie); KeMemoryBarrier(); }
static void stall(void *cookie, uint32_t us)
{ UNREFERENCED_PARAMETER(cookie); KeStallExecutionProcessor(us); }

NTSTATUS DriverEntry(PDRIVER_OBJECT driver, PUNICODE_STRING path)
{
    WDF_DRIVER_CONFIG config;
    WDF_DRIVER_CONFIG_INIT(&config, DadaDeviceAdd);
    return WdfDriverCreate(driver, path, WDF_NO_OBJECT_ATTRIBUTES, &config, WDF_NO_HANDLE);
}
NTSTATUS DadaDeviceAdd(WDFDRIVER driver, PWDFDEVICE_INIT init)
{
    DECLARE_CONST_UNICODE_STRING(name, L"\\Device\\DadaUsbDiag");
    DECLARE_CONST_UNICODE_STRING(link, L"\\DosDevices\\DadaUsbDiag");
    DECLARE_CONST_UNICODE_STRING(security, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)");
    WDF_PNPPOWER_EVENT_CALLBACKS callbacks;
    WDF_OBJECT_ATTRIBUTES attributes;
    WDF_IO_QUEUE_CONFIG queue;
    WDFDEVICE device;
    DADA_DEVICE_CONTEXT *context;
    NTSTATUS status;
    UNREFERENCED_PARAMETER(driver);
    WdfDeviceInitSetDeviceType(init, FILE_DEVICE_UNKNOWN);
    WdfDeviceInitSetIoType(init, WdfDeviceIoBuffered);
    status = WdfDeviceInitAssignName(init, &name);
    if (!NT_SUCCESS(status)) return status;
    status = WdfDeviceInitAssignSDDLString(init, &security);
    if (!NT_SUCCESS(status)) return status;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&callbacks);
    callbacks.EvtDevicePrepareHardware = DadaPrepareHardware;
    callbacks.EvtDeviceReleaseHardware = DadaReleaseHardware;
    callbacks.EvtDeviceD0Entry = DadaD0Entry;
    callbacks.EvtDeviceD0Exit = DadaD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(init, &callbacks);
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attributes, DADA_DEVICE_CONTEXT);
    attributes.ExecutionLevel = WdfExecutionLevelPassive;
    status = WdfDeviceCreate(&init, &attributes, &device);
    if (!NT_SUCCESS(status)) return status;
    context = DadaContext(device);
    PsGetVersion(NULL, NULL, &context->windows_build, NULL);
    status = WdfDeviceCreateSymbolicLink(device, &link);
    if (!NT_SUCCESS(status)) return status;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queue, WdfIoQueueDispatchSequential);
    queue.EvtIoDeviceControl = DadaDeviceControl;
    return WdfIoQueueCreate(device, &queue, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
}
NTSTATUS DadaPrepareHardware(WDFDEVICE device, WDFCMRESLIST raw, WDFCMRESLIST translated)
{
    DADA_DEVICE_CONTEXT *context = DadaContext(device);
    ULONG index, count = WdfCmResourceListGetCount(translated);
    PCM_PARTIAL_RESOURCE_DESCRIPTOR resource, smem_resource = NULL;
    UNREFERENCED_PARAMETER(raw);
    for (index = 0; index < count; ++index) {
        resource = WdfCmResourceListGetDescriptor(translated, index);
        if (!resource || resource->Type != CmResourceTypeMemory) continue;
        if (resource->u.Memory.Start.QuadPart != DADA_SMEM_PHYSICAL ||
            resource->u.Memory.Length != DADA_SMEM_SIZE || smem_resource)
            return STATUS_DEVICE_CONFIGURATION_ERROR;
        smem_resource = resource;
    }
    if (!smem_resource || context->mapped) return STATUS_DEVICE_CONFIGURATION_ERROR;
    context->mapped = (PUCHAR)MmMapIoSpaceEx(smem_resource->u.Memory.Start,
        smem_resource->u.Memory.Length, PAGE_READONLY | PAGE_NOCACHE);
    if (!context->mapped) return STATUS_INSUFFICIENT_RESOURCES;
    context->mapped_length = smem_resource->u.Memory.Length;
    return STATUS_SUCCESS;
}
NTSTATUS DadaReleaseHardware(WDFDEVICE device, WDFCMRESLIST resources)
{
    DADA_DEVICE_CONTEXT *context = DadaContext(device);
    UNREFERENCED_PARAMETER(resources);
    context->active = FALSE;
    dada_smem_detach(&context->smem);
    if (context->mapped) MmUnmapIoSpace(context->mapped, context->mapped_length);
    context->mapped = NULL; context->mapped_length = 0;
    return STATUS_SUCCESS;
}
NTSTATUS DadaD0Entry(WDFDEVICE device, WDF_POWER_DEVICE_STATE previous)
{
    DADA_DEVICE_CONTEXT *context = DadaContext(device);
    DADA_SMEM_IO io = { context, read32, write32, fence, stall };
    UNREFERENCED_PARAMETER(previous);
    if (!context->mapped) return STATUS_DEVICE_NOT_READY;
    ++context->generation; context->active = TRUE;
    dada_smem_init(&context->smem, &io);
    return STATUS_SUCCESS;
}
NTSTATUS DadaD0Exit(WDFDEVICE device, WDF_POWER_DEVICE_STATE target)
{
    DADA_DEVICE_CONTEXT *context = DadaContext(device);
    UNREFERENCED_PARAMETER(target);
    context->active = FALSE;
    dada_smem_detach(&context->smem);
    return STATUS_SUCCESS;
}
VOID DadaDeviceControl(WDFQUEUE queue, WDFREQUEST request, size_t out_length,
                      size_t in_length, ULONG code)
{
    static const uint32_t item_ids[DADA_DIAG_ITEM_COUNT] = {
        DADA_SMEM_IN_ITEM, DADA_SMEM_OUT_ITEM, DADA_SMEM_DESC_ITEM,
        DADA_SMEM_TX_ITEM, DADA_SMEM_RX_ITEM
    };
    DADA_DEVICE_CONTEXT *context = DadaContext(WdfIoQueueGetDevice(queue));
    DADA_DIAG_SNAPSHOT *snapshot;
    NTSTATUS status;
    ULONG index, word;
    UNREFERENCED_PARAMETER(out_length);
    if (code != DADA_DIAG_IOCTL_SNAPSHOT || in_length != 0) {
        WdfRequestComplete(request, STATUS_INVALID_DEVICE_REQUEST); return;
    }
    if (!context->active || !context->mapped) {
        WdfRequestComplete(request, STATUS_DEVICE_NOT_READY); return;
    }
    status = WdfRequestRetrieveOutputBuffer(request, sizeof(*snapshot), (PVOID *)&snapshot, NULL);
    if (!NT_SUCCESS(status)) { WdfRequestComplete(request, status); return; }
    RtlZeroMemory(snapshot, sizeof(*snapshot));
    snapshot->size = sizeof(*snapshot); snapshot->version = DADA_DIAG_VERSION;
    snapshot->generation = context->generation; snapshot->windows_build = context->windows_build;
    snapshot->toc_magic = read32(context, DADA_SMEM_REGION, DADA_SMEM_SIZE - 0x1000u);
    snapshot->toc_version = read32(context, DADA_SMEM_REGION, DADA_SMEM_SIZE - 0x1000u + 4);
    snapshot->toc_entries = read32(context, DADA_SMEM_REGION, DADA_SMEM_SIZE - 0x1000u + 8);
    snapshot->attach_result = dada_smem_attach(&context->smem);
    snapshot->partition = context->smem.partition; snapshot->partition_size = context->smem.partition_size;
    if (snapshot->attach_result == DadaSmemOk) {
        snapshot->free_uncached = read32(context, DADA_SMEM_REGION, snapshot->partition + 12);
        snapshot->free_cached = read32(context, DADA_SMEM_REGION, snapshot->partition + 16);
    }
    for (index = 0; index < DADA_DIAG_ITEM_COUNT; ++index) {
        DADA_DIAG_ITEM *item = &snapshot->items[index];
        item->item = item_ids[index]; item->result = snapshot->attach_result;
        if (snapshot->attach_result != DadaSmemOk) continue;
        item->result = dada_smem_find(&context->smem, item->item, &item->offset, &item->size);
        /* Only SMP2P headers and GLINK cursors are logged; no FIFO payload. */
        if (item->result == DadaSmemOk && index < 3 && item->size >= 16) {
            item->header_word_count = 4;
            for (word = 0; word < 4; ++word)
                item->header[word] = read32(context, DADA_SMEM_REGION, item->offset + word * 4);
        }
    }
    snapshot->unexpected_writes = context->unexpected_writes;
    snapshot->range_errors = context->range_errors;
    WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, sizeof(*snapshot));
}

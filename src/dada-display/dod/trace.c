#include "adapter.h"

static HANDLE TraceKey;
typedef struct {
    ULONG Stage, Status, Irql;
    volatile LONG Sequence;
} DADA_TRACE_EVENT;
static DADA_TRACE_EVENT Events[128];
static volatile LONG EventCount;
BOOLEAN DadaDisplayTraceInit(PUNICODE_STRING path) {
    EventCount = 0;
    RtlZeroMemory(Events, sizeof(Events));
    WCHAR buffer[512]; UNICODE_STRING key;
    RtlInitEmptyUnicodeString(&key, buffer, sizeof(buffer));
    if (!NT_SUCCESS(RtlAppendUnicodeStringToString(&key, path)) ||
        !NT_SUCCESS(RtlAppendUnicodeToString(&key, L"\\Parameters"))) return FALSE;
    OBJECT_ATTRIBUTES attributes;
    InitializeObjectAttributes(&attributes, &key, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    ULONG disposition;
    NTSTATUS status = ZwCreateKey(&TraceKey, KEY_SET_VALUE | KEY_QUERY_VALUE, &attributes, 0, NULL, REG_OPTION_NON_VOLATILE, &disposition);
    if (!NT_SUCCESS(status)) return FALSE;
    UNICODE_STRING name;
    ULONG build = 16;
    RtlInitUnicodeString(&name, L"TraceBuild");
    (void)ZwSetValueKey(TraceKey, &name, 0, REG_DWORD, &build, sizeof(build));
    return DadaDisplayControlsRequested();
}
BOOLEAN DadaDisplayControlsRequested(VOID) {
    if (!TraceKey) return FALSE;
    UNICODE_STRING name; UCHAR storage[64]; ULONG used;
    RtlInitUnicodeString(&name, L"EnablePanelControl");
    NTSTATUS status = ZwQueryValueKey(TraceKey, &name, KeyValuePartialInformation, storage, sizeof(storage), &used);
    PKEY_VALUE_PARTIAL_INFORMATION value = (PVOID)storage;
    return NT_SUCCESS(status) && value->Type == REG_DWORD && value->DataLength == 4 && *(PULONG)value->Data == 1;
}
VOID DadaDisplayTraceClose(VOID) { if (TraceKey) { ZwClose(TraceKey); TraceKey = NULL; } }
VOID DadaDisplayTraceData(PCWSTR name, PVOID data, ULONG bytes) {
    if (!TraceKey || KeGetCurrentIrql() != PASSIVE_LEVEL || bytes > 256) return;
    UNICODE_STRING key;
    RtlInitUnicodeString(&key, name);
    (void)ZwSetValueKey(TraceKey, &key, 0, REG_BINARY, data, bytes);
}
// A registry breadcrumb has no filesystem open/flush in graphics callbacks.
VOID DadaDisplayTrace(ULONG stage, NTSTATUS status, const DXGK_DISPLAY_INFORMATION *display) {
    // Graphics callbacks can run above PASSIVE_LEVEL. Keep their order/status
    // in nonpaged memory, then publish at the next passive lifecycle callback.
    // Never issue a registry call or schedule asynchronous work at raised IRQL.
    KIRQL irql = KeGetCurrentIrql();
    LONG sequence = InterlockedIncrement(&EventCount);
    if (sequence > 0 && sequence <= (LONG)RTL_NUMBER_OF(Events)) {
        DADA_TRACE_EVENT *event = &Events[sequence - 1];
        event->Stage = stage; event->Status = (ULONG)status; event->Irql = irql;
        KeMemoryBarrier();
        InterlockedExchange(&event->Sequence, sequence);
    }
    if (!TraceKey || irql != PASSIVE_LEVEL) return;
    UNICODE_STRING name;
    LONG count = min(sequence, (LONG)RTL_NUMBER_OF(Events));
    RtlInitUnicodeString(&name, L"LifecycleTrace");
    (void)ZwSetValueKey(TraceKey, &name, 0, REG_BINARY, Events, count * sizeof(Events[0]));
    RtlInitUnicodeString(&name, L"LastStatus");
    (void)ZwSetValueKey(TraceKey, &name, 0, REG_DWORD, &status, sizeof(status));
    RtlInitUnicodeString(&name, L"LastStage");
    (void)ZwSetValueKey(TraceKey, &name, 0, REG_DWORD, &stage, sizeof(stage));
    if (!NT_SUCCESS(status)) {
        RtlInitUnicodeString(&name, L"LastFailureStage");
        (void)ZwSetValueKey(TraceKey, &name, 0, REG_DWORD, &stage, sizeof(stage));
        RtlInitUnicodeString(&name, L"LastFailureStatus");
        (void)ZwSetValueKey(TraceKey, &name, 0, REG_DWORD, &status, sizeof(status));
    }
    if (display) {
        RtlInitUnicodeString(&name, L"PostDisplayInfo");
        (void)ZwSetValueKey(TraceKey, &name, 0, REG_BINARY, (PVOID)display, sizeof(*display));
    }
}

#include "adapter.h"

static HANDLE TraceKey;
typedef struct {
    ULONG Stage, Status, Irql;
    volatile LONG Sequence;
} DADA_TRACE_EVENT;
static DADA_TRACE_EVENT Events[128];
static volatile LONG EventCount;
// Mode enumeration can fill the bounded trace before the first Present.
// Preserve startup acceptance independently without enlarging the log.
static volatile LONG StartupStart, StartupCommit, StartupPresent, StartupStop, StartupDirty;
BOOLEAN DadaDisplayTraceInit(PUNICODE_STRING path) {
    EventCount = 0;
    StartupStart = StartupCommit = StartupPresent = StartupStop = 0;
    StartupDirty = 1;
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
    ULONG build = 21;
    RtlInitUnicodeString(&name, L"TraceBuild");
    (void)ZwSetValueKey(TraceKey, &name, 0, REG_DWORD, &build, sizeof(build));
    return DadaDisplayControlsRequested();
}
ULONG DadaDisplayQueryDword(PCWSTR valueName, ULONG fallback) {
    if (!TraceKey || KeGetCurrentIrql() != PASSIVE_LEVEL) return fallback;
    UNICODE_STRING name; UCHAR storage[64]; ULONG used;
    RtlInitUnicodeString(&name, valueName);
    NTSTATUS status = ZwQueryValueKey(TraceKey, &name, KeyValuePartialInformation, storage, sizeof(storage), &used);
    PKEY_VALUE_PARTIAL_INFORMATION value = (PVOID)storage;
    if (NT_SUCCESS(status) && value->Type == REG_DWORD && value->DataLength == 4) return *(PULONG)value->Data;
    return fallback;
}
BOOLEAN DadaDisplayControlsRequested(VOID) {
    return DadaDisplayQueryDword(L"EnablePanelControl", 0) == 1;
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
    if (stage == 60 && NT_SUCCESS(status)) {
        InterlockedExchange(&StartupStart, sequence);
        InterlockedExchange(&StartupCommit, 0);
        InterlockedExchange(&StartupPresent, 0);
        InterlockedExchange(&StartupDirty, 1);
    } else if (stage == 71 && NT_SUCCESS(status)) {
        (void)InterlockedCompareExchange(&StartupCommit, sequence, 0);
        InterlockedExchange(&StartupDirty, 1);
    } else if (stage == 80 && NT_SUCCESS(status)) {
        (void)InterlockedCompareExchange(&StartupPresent, sequence, 0);
        InterlockedExchange(&StartupDirty, 1);
    } else if (stage == 90 || stage == 91 || stage == 99) {
        InterlockedExchange(&StartupStop, sequence);
        InterlockedExchange(&StartupDirty, 1);
    }
    if (sequence > 0 && sequence <= (LONG)RTL_NUMBER_OF(Events)) {
        DADA_TRACE_EVENT *event = &Events[sequence - 1];
        event->Stage = stage; event->Status = (ULONG)status; event->Irql = irql;
        KeMemoryBarrier();
        InterlockedExchange(&event->Sequence, sequence);
    }
    if (!TraceKey || irql != PASSIVE_LEVEL) return;
    UNICODE_STRING name;
    if (InterlockedExchange(&StartupDirty, 0)) {
        PCWSTR names[] = {L"StartupStartSequence", L"StartupCommitSequence", L"StartupPresentSequence", L"StartupStopSequence"};
        LONG values[] = {InterlockedCompareExchange(&StartupStart, 0, 0), InterlockedCompareExchange(&StartupCommit, 0, 0),
                         InterlockedCompareExchange(&StartupPresent, 0, 0), InterlockedCompareExchange(&StartupStop, 0, 0)};
        for (ULONG i = 0; i < RTL_NUMBER_OF(names); i++) {
            RtlInitUnicodeString(&name, names[i]);
            (void)ZwSetValueKey(TraceKey, &name, 0, REG_DWORD, values + i, sizeof(values[i]));
        }
    }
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

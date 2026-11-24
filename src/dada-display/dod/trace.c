#include "adapter.h"

static HANDLE TraceKey;
BOOLEAN DadaDisplayTraceInit(PUNICODE_STRING path) {
    WCHAR buffer[512]; UNICODE_STRING key;
    RtlInitEmptyUnicodeString(&key, buffer, sizeof(buffer));
    if (!NT_SUCCESS(RtlAppendUnicodeStringToString(&key, path)) ||
        !NT_SUCCESS(RtlAppendUnicodeToString(&key, L"\\Parameters"))) return FALSE;
    OBJECT_ATTRIBUTES attributes;
    InitializeObjectAttributes(&attributes, &key, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    ULONG disposition;
    NTSTATUS status = ZwCreateKey(&TraceKey, KEY_SET_VALUE | KEY_QUERY_VALUE, &attributes, 0, NULL, REG_OPTION_NON_VOLATILE, &disposition);
    if (!NT_SUCCESS(status)) return FALSE;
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
// A registry breadcrumb has no filesystem open/flush in graphics callbacks.
VOID DadaDisplayTrace(ULONG stage, NTSTATUS status, const DXGK_DISPLAY_INFORMATION *display) {
    if (!TraceKey || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    UNICODE_STRING name;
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

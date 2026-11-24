#include "bluetooth.h"

VOID QbtRecord(QBT *controller, ULONG stage, NTSTATUS status) {
    WDFKEY key;
    if (KeGetCurrentIrql() != PASSIVE_LEVEL)
        return;
    if (controller->TraceCount + 2 <= RTL_NUMBER_OF(controller->Trace)) {
        controller->Trace[controller->TraceCount++] = stage;
        controller->Trace[controller->TraceCount++] = (ULONG)status;
    }
    if (!NT_SUCCESS(WdfDriverOpenParametersRegistryKey(WdfGetDriver(), KEY_SET_VALUE,
                                                       WDF_NO_OBJECT_ATTRIBUTES, &key)))
        return;
    DECLARE_CONST_UNICODE_STRING(stage_name, L"DadaBtStage");
    DECLARE_CONST_UNICODE_STRING(status_name, L"DadaBtStatus");
    DECLARE_CONST_UNICODE_STRING(trace_name, L"DadaBtTrace");
    WdfRegistryAssignULong(key, &stage_name, stage);
    WdfRegistryAssignULong(key, &status_name, (ULONG)status);
    WdfRegistryAssignValue(key, &trace_name, REG_BINARY, controller->TraceCount * sizeof(ULONG),
                           controller->Trace);
    WdfRegistryClose(key);
}

/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include <ntifs.h>
#include "gpu-render.h"
#include "gpu-pas.h"

static HANDLE TraceFile;
static HANDLE TraceKey;
static KMUTEX TraceLock;
static ULONG TraceCount;
static struct {
    ULONG Magic;
    NTSTATUS Status;
    DADA_ZAP_RESULT Result;
} TraceRecords[64];

static VOID OpenDesktopTrace(PDRIVER_OBJECT driver)
{
    UNREFERENCED_PARAMETER(driver);
    DECLARE_CONST_UNICODE_STRING(path,
        L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Services\\dada_adreno\\Parameters");
    DECLARE_CONST_UNICODE_STRING(enable, L"RecordStartup");
    OBJECT_ATTRIBUTES attributes;
    InitializeObjectAttributes(&attributes, (PUNICODE_STRING)&path,
        OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    union {
        KEY_VALUE_PARTIAL_INFORMATION Info;
        UCHAR Bytes[FIELD_OFFSET(KEY_VALUE_PARTIAL_INFORMATION, Data) + sizeof(ULONG)];
    } value;
    HANDLE key;
    if (!NT_SUCCESS(ZwOpenKey(&key, KEY_QUERY_VALUE | KEY_SET_VALUE, &attributes))) return;
    ULONG length, enabled = 0;
    if (NT_SUCCESS(ZwQueryValueKey(key, (PUNICODE_STRING)&enable, KeyValuePartialInformation,
            &value, sizeof(value), &length)) && value.Info.Type == REG_DWORD &&
            value.Info.DataLength == sizeof(enabled)) {
        RtlCopyMemory(&enabled, value.Info.Data, sizeof(enabled));
    }
    if (enabled != 1) { ZwClose(key); return; }
    KeInitializeMutex(&TraceLock, 0);
    TraceCount = 0;
    TraceKey = key;
}

VOID DadaRenderOpenTrace(PDRIVER_OBJECT driver)
{
    OpenDesktopTrace(driver);
    // The WinPE launcher sets the volume on the existing volatile MiniNT key.
    DECLARE_CONST_UNICODE_STRING(name,
        L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Control\\MiniNT");
    OBJECT_ATTRIBUTES attributes;
    InitializeObjectAttributes(&attributes, (PUNICODE_STRING)&name,
        OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    HANDLE key;
    if (NT_SUCCESS(ZwOpenKey(&key, KEY_QUERY_VALUE, &attributes))) {
        DadaOpenGpuTrace(key, &TraceFile);
        ZwClose(key);
    }
}

VOID DadaRenderCloseTrace(VOID)
{
    if (TraceKey) {
        ZwClose(TraceKey);
        TraceKey = NULL;
    }
    if (TraceFile) {
        ZwClose(TraceFile);
        TraceFile = NULL;
    }
}

static NTSTATUS TraceIfEnabled(HANDLE file, const DADA_ZAP_RESULT *result, NTSTATUS status)
{
    if (TraceKey && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        DECLARE_CONST_UNICODE_STRING(value, L"StartupRecords");
        KeWaitForSingleObject(&TraceLock, Executive, KernelMode, FALSE, NULL);
        if (TraceCount < RTL_NUMBER_OF(TraceRecords)) {
            ULONG index = TraceCount++;
            TraceRecords[index].Magic = 0x3150415a;
            TraceRecords[index].Status = status;
            TraceRecords[index].Result = *result;
            C_ASSERT(sizeof(TraceRecords[0]) == 48);
            ZwSetValueKey(TraceKey, (PUNICODE_STRING)&value, 0, REG_BINARY, TraceRecords,
                TraceCount * (ULONG)sizeof(TraceRecords[0]));
            ZwFlushKey(TraceKey);
        }
        KeReleaseMutex(&TraceLock, FALSE);
    }
    return file ? DadaWriteGpuTrace(file, result, status) : STATUS_SUCCESS;
}

VOID DadaRenderRecord(DADA_RENDER_STAGE stage, NTSTATUS status)
{
    if ((TraceFile || TraceKey) && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        DADA_ZAP_RESULT record = {0};
        record.Step = stage;
        TraceIfEnabled(TraceFile, &record, status);
    }
}

NTSTATUS DadaRenderAuthenticate(VOID)
{
    DADA_ZAP_RESULT result;
    return DadaAuthenticateGpu(&result, TraceIfEnabled, TraceFile);
}

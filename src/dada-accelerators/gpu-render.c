/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include <ntifs.h>
#include "gpu-render.h"
#include "gpu-pas.h"

static HANDLE TraceFile;

VOID DadaRenderOpenTrace(VOID)
{
    // Only the RAM-boot WinPE launcher creates this key and the trace file.
    DECLARE_CONST_UNICODE_STRING(name,
        L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Control\\MiniNT\\DadaRender");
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
    if (TraceFile) {
        ZwClose(TraceFile);
        TraceFile = NULL;
    }
}

static NTSTATUS TraceIfEnabled(HANDLE file, const DADA_ZAP_RESULT *result, NTSTATUS status)
{
    return file ? DadaWriteGpuTrace(file, result, status) : STATUS_SUCCESS;
}

VOID DadaRenderRecord(DADA_RENDER_STAGE stage, NTSTATUS status)
{
    if (TraceFile && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        DADA_ZAP_RESULT record = {0};
        record.Step = stage;
        DadaWriteGpuTrace(TraceFile, &record, status);
    }
}

NTSTATUS DadaRenderAuthenticate(VOID)
{
    DADA_ZAP_RESULT result;
    return DadaAuthenticateGpu(&result, TraceIfEnabled, TraceFile);
}

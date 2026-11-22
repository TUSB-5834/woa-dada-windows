/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Append entry-stage records only to the explicitly configured test ESP log. */
#include "entry_trace.h"
#include "trace_path.h"
/* The documented ZwFlushBuffersFile prototype is supplied by ntifs.h;
 * this unit otherwise uses ntddk.h, which must not be mixed with ntifs.h. */
NTSYSAPI NTSTATUS NTAPI ZwFlushBuffersFile(HANDLE file, PIO_STATUS_BLOCK io);

static WCHAR trace_name[512];
static UNICODE_STRING trace_path;

void DadaTraceInit(PUNICODE_STRING service_path)
{
    HANDLE service, parameters;
    OBJECT_ATTRIBUTES attributes;
    UNICODE_STRING parameter_name, value_name;
    RtlInitUnicodeString(&parameter_name, L"Parameters");
    RtlInitUnicodeString(&value_name, L"TraceFile");
    UCHAR data[1200]; ULONG bytes;
    trace_path.Length = 0;
    InitializeObjectAttributes(&attributes, service_path, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    if (!NT_SUCCESS(ZwOpenKey(&service, KEY_QUERY_VALUE | KEY_ENUMERATE_SUB_KEYS, &attributes))) return;
    InitializeObjectAttributes(&attributes, &parameter_name, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, service, NULL);
    NTSTATUS status = ZwOpenKey(&parameters, KEY_QUERY_VALUE, &attributes);
    ZwClose(service);
    if (!NT_SUCCESS(status)) return;
    status = ZwQueryValueKey(parameters, &value_name, KeyValuePartialInformation, data, sizeof(data), &bytes);
    ZwClose(parameters);
    if (!NT_SUCCESS(status) || bytes < FIELD_OFFSET(KEY_VALUE_PARTIAL_INFORMATION, Data)) return;
    PKEY_VALUE_PARTIAL_INFORMATION value = (PKEY_VALUE_PARTIAL_INFORMATION)data;
    if (value->Type != REG_SZ || value->DataLength < 2 || value->DataLength > sizeof(trace_name) ||
        value->DataLength % 2 || value->DataLength > bytes - FIELD_OFFSET(KEY_VALUE_PARTIAL_INFORMATION, Data)) return;
    RtlCopyMemory(trace_name, value->Data, value->DataLength);
    trace_name[RTL_NUMBER_OF(trace_name) - 1] = 0;
    ULONG length = value->DataLength / sizeof(WCHAR);
    if (trace_name[length - 1] != 0) return;
    if (!DadaTracePathValid((const uint16_t *)trace_name, length - 1, 1, 1)) return;
    RtlInitUnicodeString(&trace_path, trace_name);
}

void DadaTrace(ULONG stage, NTSTATUS status)
{
    if (!trace_path.Length || KeGetCurrentIrql() != PASSIVE_LEVEL) return;
    struct { ULONG magic, stage, status, reserved; ULONGLONG ticks; } record =
        {0x33435444u, stage, (ULONG)status, 0, KeQueryInterruptTime()};
    OBJECT_ATTRIBUTES attributes; IO_STATUS_BLOCK io; HANDLE file;
    InitializeObjectAttributes(&attributes, &trace_path, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    NTSTATUS result = ZwCreateFile(&file, FILE_APPEND_DATA | SYNCHRONIZE, &attributes, &io, NULL,
        FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ | FILE_SHARE_WRITE, FILE_OPEN_IF,
        FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0);
    if (!NT_SUCCESS(result)) return;
    (VOID)ZwWriteFile(file, NULL, NULL, NULL, &io, &record, sizeof(record), NULL, NULL);
    (VOID)ZwFlushBuffersFile(file, &io);
    ZwClose(file);
}

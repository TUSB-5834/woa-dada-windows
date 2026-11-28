/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * Demand-start, RAM-boot WinPE comparison of PAS 13 before WDDM is involved.
 * The board check is independent of any user-supplied service parameters.
 */
#include <ntifs.h>
#include "gpu-pas.h"

static NTSTATUS OpenKey(PCWSTR path, PHANDLE key)
{
    UNICODE_STRING name;
    RtlInitUnicodeString(&name,path);
    OBJECT_ATTRIBUTES attr;
    InitializeObjectAttributes(&attr,&name,OBJ_KERNEL_HANDLE|OBJ_CASE_INSENSITIVE,NULL,NULL);
    return ZwOpenKey(key,KEY_READ,&attr);
}

static void Report(HANDLE key, PCWSTR name, ULONG type, PVOID value, ULONG bytes)
{
    UNICODE_STRING entry;
    RtlInitUnicodeString(&entry,name);
    ZwSetValueKey(key,&entry,0,type,value,bytes);
}

/* The launcher supplies only the GUID returned by the existing ESP detector.
 * Open the fixed, pre-created trace file. Every complete record is flushed
 * before moving on, so Android can identify the last boundary after a reset.
 */
static NTSTATUS OpenTrace(HANDLE service, PHANDLE file)
{
    DECLARE_CONST_UNICODE_STRING(valueName, L"EspVolumeGuid");
    union {
        KEY_VALUE_PARTIAL_INFORMATION info;
        UCHAR bytes[FIELD_OFFSET(KEY_VALUE_PARTIAL_INFORMATION, Data) + 39 * sizeof(WCHAR)];
    } value;
    ULONG bytes;
    NTSTATUS status = ZwQueryValueKey(service, (PUNICODE_STRING)&valueName,
        KeyValuePartialInformation, &value, sizeof(value), &bytes);
    if (!NT_SUCCESS(status)) return status;
    if (value.info.Type != REG_SZ || value.info.DataLength != 39 * sizeof(WCHAR))
        return STATUS_INVALID_PARAMETER;
    WCHAR text[39];
    RtlCopyMemory(text, value.info.Data, sizeof(text));
    if (text[0] != L'{' || text[37] != L'}' || text[38]) return STATUS_INVALID_PARAMETER;
    UNICODE_STRING name;
    GUID guid;
    RtlInitUnicodeString(&name, text);
    status = RtlGUIDFromString(&name, &guid);
    if (!NT_SUCCESS(status)) return status;
    WCHAR path[] = L"\\??\\Volume{00000000-0000-0000-0000-000000000000}\\EFI\\DADA\\GPU-PAS-TRACE\\stage.bin";
    RtlCopyMemory(path + RTL_NUMBER_OF(L"\\??\\Volume") - 1, text, 38 * sizeof(WCHAR));
    RtlInitUnicodeString(&name, path);
    OBJECT_ATTRIBUTES attr;
    InitializeObjectAttributes(&attr, &name, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    IO_STATUS_BLOCK io;
    return ZwCreateFile(file, FILE_APPEND_DATA | SYNCHRONIZE, &attr, &io, NULL,
        FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ, FILE_OPEN,
        FILE_NON_DIRECTORY_FILE | FILE_WRITE_THROUGH | FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0);
}

static NTSTATUS Trace(HANDLE file, const DADA_ZAP_RESULT *result, NTSTATUS status)
{
    struct { ULONG magic; NTSTATUS status; DADA_ZAP_RESULT result; } record = {
        0x3150415a, status, *result
    };
    C_ASSERT(sizeof(record) == 48);
    IO_STATUS_BLOCK io;
    NTSTATUS written = ZwWriteFile(file, NULL, NULL, NULL, &io, &record, sizeof(record), NULL, NULL);
    if (!NT_SUCCESS(written)) return written;
    if (io.Information != sizeof(record)) return STATUS_DEVICE_DATA_ERROR;
    return ZwFlushBuffersFile(file, &io);
}

DRIVER_INITIALIZE DriverEntry;
NTSTATUS DriverEntry(PDRIVER_OBJECT object,PUNICODE_STRING path)
{
    UNREFERENCED_PARAMETER(object);
    HANDLE h;
    NTSTATUS status=OpenKey(L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Control\\MiniNT",&h);
    if (!NT_SUCCESS(status)) return STATUS_NOT_SUPPORTED;
    ZwClose(h);
    status=OpenKey(L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Enum\\ACPI\\DADG8750",&h);
    if (!NT_SUCCESS(status)) return STATUS_NO_SUCH_DEVICE;
    ZwClose(h);
    OBJECT_ATTRIBUTES attr;
    InitializeObjectAttributes(&attr,path,OBJ_KERNEL_HANDLE|OBJ_CASE_INSENSITIVE,NULL,NULL);
    status=ZwOpenKey(&h,KEY_QUERY_VALUE | KEY_SET_VALUE,&attr);
    if (!NT_SUCCESS(status)) return status;
    HANDLE file;
    status = OpenTrace(h, &file);
    if (!NT_SUCCESS(status)) { ZwClose(h); return status; }
    DADA_ZAP_RESULT r = {0};
    status = Trace(file, &r, STATUS_PENDING);
    if (NT_SUCCESS(status)) status = DadaAuthenticateGpu(&r, Trace, file);
    ZwClose(file);
    Report(h,L"ZapStatus",REG_DWORD,&status,4);
    Report(h,L"ZapStage",REG_DWORD,&r.Step,4);
    Report(h,L"ZapCalls",REG_DWORD,&r.Calls,4);
    Report(h,L"ZapInterrupted",REG_DWORD,&r.Interrupted,4);
    Report(h,L"ZapSleeps",REG_DWORD,&r.Sleeps,4);
    Report(h,L"ZapLastFunction",REG_DWORD,&r.LastFunction,4);
    Report(h,L"ZapScm",REG_QWORD,&r.Scm,8);
    Report(h,L"ZapResult",REG_QWORD,&r.ServiceResult,8);
    Report(h,L"ZapIncomplete",REG_DWORD,&r.Incomplete,4);
    ZwClose(h);
    return status;
}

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
    status = DadaOpenGpuTrace(h, &file);
    if (!NT_SUCCESS(status)) { ZwClose(h); return status; }
    DADA_ZAP_RESULT r = {0};
    status = DadaWriteGpuTrace(file, &r, STATUS_PENDING);
    if (NT_SUCCESS(status)) status = DadaAuthenticateGpu(&r, DadaWriteGpuTrace, file);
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

/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#pragma once
#include <ntddk.h>

typedef struct {
    ULONG Step, Calls, Interrupted, Sleeps, LastFunction, Incomplete;
    LONGLONG Scm, ServiceResult;
} DADA_ZAP_RESULT;
typedef NTSTATUS (*DADA_ZAP_TRACE)(HANDLE file, const DADA_ZAP_RESULT *result, NTSTATUS status);
NTSTATUS DadaAuthenticateGpu(DADA_ZAP_RESULT *result, DADA_ZAP_TRACE trace, HANDLE file);
NTSTATUS DadaOpenGpuTrace(HANDLE key, PHANDLE file);
NTSTATUS DadaWriteGpuTrace(HANDLE file, const DADA_ZAP_RESULT *result, NTSTATUS status);

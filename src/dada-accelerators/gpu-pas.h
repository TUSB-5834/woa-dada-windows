/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#pragma once
#include <ntddk.h>

typedef struct {
    ULONG Step, Calls, Interrupted, Sleeps, LastFunction, Incomplete;
    LONGLONG Scm, ServiceResult;
} DADA_ZAP_RESULT;
NTSTATUS DadaAuthenticateGpu(DADA_ZAP_RESULT *result);

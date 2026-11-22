/* SPDX-License-Identifier: GPL-3.0-or-later */
/* A native driver-load control: no devices, WDF, MMIO, DMA or hardware writes. */
#include <ntddk.h>
#include "entry_trace.h"
void __security_init_cookie(void);
DRIVER_INITIALIZE DadaLoaderProbeEntry;
DRIVER_UNLOAD DadaLoaderProbeUnload;

void DadaLoaderProbeUnload(PDRIVER_OBJECT object)
{
    UNREFERENCED_PARAMETER(object);
    DadaTrace(92, STATUS_SUCCESS);
}
__declspec(safebuffers) NTSTATUS DadaLoaderProbeEntry(PDRIVER_OBJECT object, PUNICODE_STRING path)
{
    __security_init_cookie();
    DadaTraceInit(path); DadaTrace(91, STATUS_SUCCESS);
    object->DriverUnload = DadaLoaderProbeUnload;
    return STATUS_SUCCESS;
}

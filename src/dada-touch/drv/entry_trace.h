/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_TOUCH_ENTRY_TRACE_H
#define DADA_TOUCH_ENTRY_TRACE_H
#include <ntddk.h>
void DadaTraceInit(PUNICODE_STRING service_path);
void DadaTrace(ULONG stage, NTSTATUS status);
#endif

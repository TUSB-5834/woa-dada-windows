/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include <stdint.h>
int32_t DadaInterlockedExchange(volatile int32_t *, int32_t);
int32_t DadaInterlockedCompareExchange(volatile int32_t *, int32_t, int32_t);
int32_t DadaInterlockedDecrement(volatile int32_t *);

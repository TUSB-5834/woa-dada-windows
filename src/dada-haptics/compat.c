/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Full-barrier 32-bit MSVC intrinsic ABI used by the official VHF static library. */
#include "compat.h"

int32_t DadaInterlockedExchange(volatile int32_t *address, int32_t value) {
    return __atomic_exchange_n(address, value, __ATOMIC_SEQ_CST);
}

int32_t DadaInterlockedCompareExchange(volatile int32_t *address, int32_t value, int32_t expected) {
    __atomic_compare_exchange_n(address, &expected, value, 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
    return expected;
}

int32_t DadaInterlockedDecrement(volatile int32_t *address) {
    return __atomic_sub_fetch(address, 1, __ATOMIC_SEQ_CST);
}

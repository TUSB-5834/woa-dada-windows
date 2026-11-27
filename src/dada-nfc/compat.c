/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "compat.h"

long DadaNfcInterlockedCompareExchange(long volatile *Destination, long Exchange, long Comperand) {
    __atomic_compare_exchange_n(Destination, &Comperand, Exchange, 0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
    return Comperand;
}

long DadaNfcInterlockedExchange(long volatile *Target, long Value) {
    return __atomic_exchange_n(Target, Value, __ATOMIC_SEQ_CST);
}

long DadaNfcInterlockedIncrement(long volatile *Addend) {
    return __atomic_add_fetch(Addend, 1, __ATOMIC_SEQ_CST);
}

long DadaNfcInterlockedDecrement(long volatile *Addend) {
    return __atomic_sub_fetch(Addend, 1, __ATOMIC_SEQ_CST);
}

/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
long DadaNfcInterlockedCompareExchange(long volatile *Destination, long Exchange, long Comperand);
long DadaNfcInterlockedExchange(long volatile *Target, long Value);
long DadaNfcInterlockedIncrement(long volatile *Addend);
long DadaNfcInterlockedDecrement(long volatile *Addend);

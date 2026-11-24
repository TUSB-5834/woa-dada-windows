#ifndef DADA_DISPLAY_RATES_H
#define DADA_DISPLAY_RATES_H
#include <stdint.h>

typedef struct { uint8_t Type, Length, Data[4]; } DADA_MODE_COMMAND;
/* Exact fixed-mode timing-switch packets from dada's active stock panel DT.
 * These do not reset the panel, PHY or DSC configuration. */
static inline uint32_t DadaRateCommands(uint32_t hz, DADA_MODE_COMMAND *out) {
    if (!out || (hz != 60 && hz != 90 && hz != 120)) return 0;
    DADA_MODE_COMMAND c[] = {
        {0x39, 3, {0xf0, 0xaa, 0x1b}}, {0x15, 2, {0xd0, 0}},
        {0x15, 2, {0x75, 0}}, {0x15, 2, {0x6c, hz == 90 ? 3 : 2}},
        {hz == 60 ? 0x39 : 0x15, hz == 60 ? 4 : 2, {0x71, hz == 60 ? 1 : 0, 1, 0}},
        {0x39, 3, {0xf0, 0xaa, 0x10}}, {0x15, 2, {0xcf, 0x16}}
    };
    uint32_t n = hz == 120 ? 5 : 7;
    for (uint32_t i = 0; i < n; i++) out[i] = c[i];
    return n;
}
static inline uint32_t DadaRateFromPeriod(uint32_t ticks) {
    const uint32_t hz[] = {60, 90, 120};
    if (!ticks) return 0;
    for (uint32_t i = 0; i < 3; i++) {
        uint64_t product = (uint64_t)ticks * hz[i];
        if (product >= 9500000 && product <= 10500000) return hz[i];
    }
    return 0;
}
#endif

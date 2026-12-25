#ifndef DADA_DISPLAY_RATES_H
#define DADA_DISPLAY_RATES_H
#include <stdint.h>

#define DADA_RATE_COUNT 6u

typedef struct { uint8_t Type, Length, Data[4]; } DADA_MODE_COMMAND;

static inline int DadaRateSupported(uint32_t hz) {
    return hz == 24 || hz == 30 || hz == 40 || hz == 60 || hz == 90 || hz == 120;
}

static inline int DadaRateIsLtpoIdleFloor(uint32_t hz) {
    return hz == 24 || hz == 30 || hz == 40 || hz == 60;
}

/* Exact fixed-mode timing-switch packets from dada's active stock panel DT
 * (normal_{24,30,40,60,90,120}hz). These do not reset panel, PHY or DSC. */
static inline uint32_t DadaRateCommands(uint32_t hz, DADA_MODE_COMMAND *out) {
    if (!out || !DadaRateSupported(hz)) return 0;
    uint8_t skip = (hz == 90 || hz == 120) ? 0u : (uint8_t)(120u / hz - 1u);
    DADA_MODE_COMMAND c[] = {
        {0x39, 3, {0xf0, 0xaa, 0x1b, 0}},
        {0x15, 2, {0xd0, 0x00, 0, 0}},
        {0x15, 2, {0x75, 0x00, 0, 0}},
        {0x15, 2, {0x6c, hz == 90 ? 0x03 : 0x02, 0, 0}},
        {skip ? 0x39 : 0x15, skip ? 4 : 2, {0x71, skip ? 0x01 : 0x00, skip, 0x00}},
        {0x39, 3, {0xf0, 0xaa, 0x10, 0}},
        {0x15, 2, {0xcf, 0x16, 0, 0}}
    };
    uint32_t n = hz == 120 ? 5u : 7u;
    for (uint32_t i = 0; i < n; i++) out[i] = c[i];
    return n;
}

static inline uint32_t DadaRateFromPeriod(uint32_t ticks) {
    static const uint32_t hz[DADA_RATE_COUNT] = {24, 30, 40, 60, 90, 120};
    if (!ticks) return 0;
    for (uint32_t i = 0; i < DADA_RATE_COUNT; i++) {
        uint64_t product = (uint64_t)ticks * hz[i];
        if (product >= 9500000 && product <= 10500000) return hz[i];
    }
    return 0;
}
#endif

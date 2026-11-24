#pragma once
#include <stdint.h>

#define DK_POWER 1u
#define DK_UP 2u
#define DK_DOWN 4u
#define DK_ALL 7u
#define DK_DEBOUNCE_MS 32u
#define DK_REPEAT_START_MS 400u
#define DK_REPEAT_MS 80u

typedef struct {
    uint8_t power_changed, power, volume;
} DK_ACTION;

typedef struct {
    uint8_t initialized, raw, candidate, stable, armed, mask, power_reported, volume_held;
    uint32_t failures, total_failures, press[3], release[3], repeats;
    uint64_t changed_at[3], repeat_at;
    uint8_t repeating;
} DK_CORE;

uint8_t dk_decode(uint8_t pon, uint8_t gpio);
DK_ACTION dk_sample(DK_CORE *, uint8_t sample, uint64_t now_ms);
DK_ACTION dk_failure(DK_CORE *);
DK_ACTION dk_enable(DK_CORE *, uint8_t mask);

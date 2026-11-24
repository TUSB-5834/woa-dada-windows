#include "core.h"

uint8_t dk_decode(uint8_t pon, uint8_t gpio) {
    return (uint8_t)(((pon >> 7) & 1u) | ((gpio & 1u) ? 0u : DK_UP) | ((pon & 0x40u) ? DK_DOWN : 0u));
}

DK_ACTION dk_enable(DK_CORE *c, uint8_t mask) {
    DK_ACTION action = {c->power_reported != 0, 0, 0};
    c->mask = mask & DK_ALL;
    c->armed = (uint8_t)(~c->stable & DK_ALL);
    c->power_reported = c->volume_held = c->repeating = 0;
    return action;
}

DK_ACTION dk_failure(DK_CORE *c) {
    DK_ACTION action = {0};
    c->total_failures++;
    if (c->failures < 4)
        c->failures++;
    if (c->failures == 4) {
        action.power_changed = c->power_reported != 0;
        c->stable = c->candidate = c->armed = c->power_reported = c->volume_held = 0;
        c->repeating = 0;
    }
    return action;
}

DK_ACTION dk_sample(DK_CORE *c, uint8_t sample, uint64_t now) {
    DK_ACTION action = {0};
    c->raw = sample & DK_ALL;
    c->failures = 0;
    if (!c->initialized) {
        c->initialized = 1;
        c->candidate = c->stable = c->raw;
        c->armed = (uint8_t)(~c->raw & DK_ALL);
        for (unsigned i = 0; i < 3; i++)
            c->changed_at[i] = now;
        return action;
    }
    for (unsigned i = 0; i < 3; i++) {
        uint8_t bit = (uint8_t)(1u << i);
        if ((c->raw ^ c->candidate) & bit) {
            c->candidate ^= bit;
            c->changed_at[i] = now;
        }
        if (((c->stable ^ c->candidate) & bit) && now - c->changed_at[i] >= DK_DEBOUNCE_MS) {
            c->stable ^= bit;
            if (c->stable & bit)
                c->press[i]++;
            else
                c->release[i]++;
        }
    }
    c->armed |= (uint8_t)(~(c->stable | c->raw) & DK_ALL);
    uint8_t effective = c->stable & c->armed & c->mask;
    action.power = effective & DK_POWER;
    action.power_changed = action.power != c->power_reported;
    c->power_reported = action.power;
    uint8_t volume = (effective >> 1) & 3u;
    if (volume != 1 && volume != 2) {
        c->volume_held = c->repeating = 0;
    } else if (volume != c->volume_held) {
        action.volume = volume;
        c->volume_held = volume;
        c->repeat_at = now;
        c->repeating = 0;
    } else if (now - c->repeat_at >= (c->repeating ? DK_REPEAT_MS : DK_REPEAT_START_MS)) {
        action.volume = volume;
        c->repeat_at = now;
        c->repeating = 1;
        c->repeats++;
    }
    return action;
}

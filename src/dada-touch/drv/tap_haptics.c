/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "tap_haptics.h"
#include <string.h>

void DthReset(DTH_STATE *s) {
    if (s)
        memset(s, 0, sizeof(*s));
}

uint16_t DthUpdate(DTH_STATE *s, uint64_t now_ms, uint16_t active_mask,
                   const uint16_t x[DTC_CONTACTS], const uint16_t y[DTC_CONTACTS]) {
    if (!s || !x || !y)
        return 0u;
    uint16_t valid_mask = (uint16_t)(active_mask & ((1u << DTC_CONTACTS) - 1u));
    for (unsigned i = 0; i < DTC_CONTACTS; i++) {
        uint16_t bit = (uint16_t)(1u << i);
        if (!(valid_mask & bit))
            continue;
        DTH_POINT *p = &s->points[i];
        if (!(s->active_mask & bit)) {
            p->started_ms = now_ms;
            p->start_x = x[i];
            p->start_y = y[i];
            s->pending_hold_mask |= bit;
        } else {
            uint16_t dx = (x[i] > p->start_x) ? (uint16_t)(x[i] - p->start_x) : (uint16_t)(p->start_x - x[i]);
            uint16_t dy = (y[i] > p->start_y) ? (uint16_t)(y[i] - p->start_y) : (uint16_t)(p->start_y - y[i]);
            if (dx > DTH_SLOP_NORMALIZED || dy > DTH_SLOP_NORMALIZED)
                s->pending_hold_mask = (uint16_t)(s->pending_hold_mask & (uint16_t)~bit);
        }
    }
    uint16_t newly_pressed = (uint16_t)(valid_mask & (uint16_t)~s->active_mask);
    s->active_mask = valid_mask;
    s->pending_hold_mask = (uint16_t)(s->pending_hold_mask & valid_mask);
    return newly_pressed;
}

uint16_t DthHold(DTH_STATE *s, uint64_t now_ms) {
    if (!s)
        return 0u;
    uint16_t held = 0u;
    for (unsigned i = 0; i < DTC_CONTACTS; i++) {
        uint16_t bit = (uint16_t)(1u << i);
        if ((s->pending_hold_mask & bit) && now_ms >= s->points[i].started_ms &&
            (now_ms - s->points[i].started_ms) > DTH_HOLD_DELAY_MS) {
            held |= bit;
        }
    }
    s->pending_hold_mask = (uint16_t)(s->pending_hold_mask & (uint16_t)~held);
    return held;
}

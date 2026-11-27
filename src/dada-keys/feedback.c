/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "feedback.h"

uint32_t dk_feedback_step(DK_FEEDBACK *f, uint8_t state, uint8_t volume_action,
                          uint64_t now_ms, uint32_t limits) {
    uint32_t out = 0u;
    uint8_t pressed = (uint8_t)(state & (uint8_t)~f->state);
    uint8_t vol_only = (state == DK_UP || state == DK_DOWN) ? state : 0u;

    if (pressed & DK_POWER) {
        f->power_at_ms = now_ms;
        f->power_done = 0u;
    }
    if ((state & DK_POWER) && (state & (DK_UP | DK_DOWN))) {
        f->power_done = 1u;
        if (pressed)
            out = DK_FB_PULSE_800MV;
    }
    if ((f->state & DK_POWER) && !(state & DK_POWER) && !f->power_done) {
        out = DK_FB_PULSE_800MV;
    }
    if (state == DK_POWER && !f->power_done && now_ms >= f->power_at_ms &&
        (now_ms - f->power_at_ms) >= 2400u) {
        f->power_done = 1u;
        out = DK_FB_PULSE_800MV;
    }

    if (vol_only != f->volume) {
        f->volume_at_ms = now_ms;
        f->limited = 0u;
    }

    int at_boundary = ((limits & QH_VOLUME_READY) != 0u) &&
                      ((limits & (vol_only == DK_UP ? QH_VOLUME_MAX : QH_VOLUME_MIN)) != 0u);
    if (vol_only && (limits & QH_VOLUME_READY) && !at_boundary)
        f->limited = 0u;

    if (vol_only && f->limited != 2u && now_ms >= f->volume_at_ms &&
        (now_ms - f->volume_at_ms) >= 270u && (at_boundary || f->limited == 1u)) {
        f->limited = 1u;
        out = DK_FB_LIMIT_2X1200MV;
    } else if (volume_action && f->limited == 0u) {
        out = DK_FB_PULSE_800MV;
    }

    f->volume = vol_only;
    f->state = state;
    return out;
}

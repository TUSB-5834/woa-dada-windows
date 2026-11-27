/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include <stdint.h>
#include "core.h"
#include "../dada-haptics/abi.h"

#define DK_FB_PULSE_800MV    1u
#define DK_FB_LIMIT_2X1200MV 2u

typedef struct {
    uint64_t power_at_ms;
    uint64_t volume_at_ms;
    uint8_t state;
    uint8_t volume;
    uint8_t limited;
    uint8_t power_done;
} DK_FEEDBACK;

/*
 * Evaluate tactile feedback for debounced button state & volume action:
 * - Volume Up/Down press or repeat -> 1x 800 mV pulse (suppressed once limit double-pulse fires)
 * - Volume held >= 270 ms at min/max audio limit -> 2x 1200 mV double-pulse once
 * - Power short-press release -> 1x 800 mV pulse
 * - Power held alone >= 2400 ms -> 1x 800 mV pulse (cancels subsequent release pulse)
 * - Power + Volume chord -> 1x 800 mV pulse (cancels subsequent power release pulse)
 */
uint32_t dk_feedback_step(DK_FEEDBACK *f, uint8_t effective_state, uint8_t volume_action,
                          uint64_t now_ms, uint32_t audio_limits);

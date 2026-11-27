/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_TOUCH_TAP_HAPTICS_H
#define DADA_TOUCH_TAP_HAPTICS_H

#include <stdint.h>
#include "tcm.h"

#define DTH_HOLD_DELAY_MS    495u
#define DTH_SLOP_NORMALIZED  512u /* ~1.5% of 0..32767 normalized touch range */

typedef struct {
    uint64_t started_ms;
    uint16_t start_x;
    uint16_t start_y;
} DTH_POINT;

typedef struct {
    DTH_POINT points[DTC_CONTACTS];
    uint16_t active_mask;
    uint16_t pending_hold_mask;
} DTH_STATE;

void DthReset(DTH_STATE *s);
uint16_t DthUpdate(DTH_STATE *s, uint64_t now_ms, uint16_t active_mask,
                   const uint16_t x[DTC_CONTACTS], const uint16_t y[DTC_CONTACTS]);
uint16_t DthHold(DTH_STATE *s, uint64_t now_ms);

#endif

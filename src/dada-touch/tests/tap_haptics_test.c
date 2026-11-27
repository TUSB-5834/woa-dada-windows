/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdint.h>
#include "../drv/tap_haptics.h"

int main(void) {
    DTH_STATE s;
    DthReset(&s);
    uint16_t x[DTC_CONTACTS] = {0}, y[DTC_CONTACTS] = {0};

    /* Finger 0 touches down at (5000, 10000) */
    x[0] = 5000u;
    y[0] = 10000u;
    assert(DthUpdate(&s, 100u, 0x01u, x, y) == 0x01u);
    assert(DthHold(&s, 595u) == 0u);
    /* Crosses > 495 ms stationary -> hold triggers once */
    assert(DthHold(&s, 596u) == 0x01u);
    assert(DthHold(&s, 700u) == 0u);

    /* Second finger touches down -> triggers tap for finger 1 only */
    x[1] = 20000u;
    y[1] = 12000u;
    assert(DthUpdate(&s, 800u, 0x03u, x, y) == 0x02u);

    /* Finger 1 drags > 512 units -> cancels hold for finger 1 */
    x[1] = 20600u;
    assert(DthUpdate(&s, 900u, 0x03u, x, y) == 0u);
    assert(DthHold(&s, 1400u) == 0u);

    /* Lift all fingers -> no tap, clears active mask */
    assert(DthUpdate(&s, 1500u, 0u, x, y) == 0u);
    assert(s.active_mask == 0u && s.pending_hold_mask == 0u);
    return 0;
}

#include <assert.h>
#include <stdint.h>
#include "../core.h"
#include "../feedback.h"

static DK_ACTION stable(DK_CORE *c, uint8_t value, uint64_t now) {
    dk_sample(c, value, now);
    return dk_sample(c, value, now + DK_DEBOUNCE_MS);
}
static void test_decode(void) {
    assert(dk_decode(0, 1) == 0);
    assert(dk_decode(0x80, 1) == DK_POWER);
    assert(dk_decode(0x40, 1) == DK_DOWN);
    assert(dk_decode(0, 0) == DK_UP);
    assert(dk_decode(0xff, 0xfe) == DK_ALL);
}
static void test_debounce_repeat(void) {
    DK_CORE c = {0};
    c.mask = DK_ALL;
    dk_sample(&c, 0, 0);
    dk_sample(&c, DK_UP, 10);
    dk_sample(&c, 0, 20);
    dk_sample(&c, DK_UP, 30);
    assert(dk_sample(&c, DK_UP, 61).volume == 0);
    assert(dk_sample(&c, DK_UP, 62).volume == 1);
    assert(c.press[1] == 1 && c.press[0] == 0);
    assert(dk_sample(&c, DK_UP, 461).volume == 0);
    assert(dk_sample(&c, DK_UP, 462).volume == 1);
    assert(dk_sample(&c, DK_UP, 542).volume == 1);
    assert(c.repeats == 2);
    stable(&c, 0, 600);
    assert(c.release[1] == 1);
    DK_ACTION action = stable(&c, DK_POWER | DK_DOWN, 700);
    assert(action.power_changed && action.power && action.volume == 2);
    action = stable(&c, DK_POWER | DK_UP | DK_DOWN, 800);
    assert(!action.power_changed && !action.volume);
    action = stable(&c, 0, 900);
    assert(action.power_changed && !action.power);
}
static void test_held_and_failure(void) {
    DK_CORE c = {0};
    c.mask = DK_ALL;
    assert(!dk_sample(&c, DK_POWER, 0).power_changed);
    assert(!dk_sample(&c, DK_POWER, 50).power_changed);
    stable(&c, 0, 60);
    assert(stable(&c, DK_POWER, 120).power_changed);
    for (unsigned i = 0; i < 3; i++)
        assert(!dk_failure(&c).power_changed);
    DK_ACTION action = dk_failure(&c);
    assert(action.power_changed && !action.power);
    action = stable(&c, DK_POWER, 200);
    assert(!action.power_changed && !action.power);
    stable(&c, 0, 300);
    assert(stable(&c, DK_POWER, 400).power_changed);
    action = dk_enable(&c, DK_UP | DK_DOWN);
    assert(action.power_changed && !action.power);
    assert(!dk_sample(&c, DK_POWER, 500).power_changed);
    dk_enable(&c, DK_ALL);
    assert(!dk_sample(&c, DK_POWER, 600).power_changed);
    stable(&c, 0, 700);
    assert(stable(&c, DK_POWER, 800).power_changed);
}
static void test_wrap_and_capture(void) {
    DK_CORE c = {0};
    dk_sample(&c, 0, UINT64_MAX - 40);
    DK_ACTION action = stable(&c, DK_UP, UINT64_MAX - 10);
    assert(!action.volume && c.press[1] == 1);
    dk_enable(&c, DK_ALL);
    assert(!dk_sample(&c, DK_UP, 50).volume);
    stable(&c, 0, 60);
    assert(stable(&c, DK_UP, 120).volume == 1);
}
static void test_feedback(void) {
    DK_FEEDBACK f = {0};
    /* Power short press -> pulse on release */
    assert(dk_feedback_step(&f, DK_POWER, 0, 100, 0) == 0);
    assert(dk_feedback_step(&f, 0, 0, 200, 0) == DK_FB_PULSE_800MV);
    /* Power long hold >= 2400 ms -> pulse at 2400 ms, none on release */
    assert(dk_feedback_step(&f, DK_POWER, 0, 1000, 0) == 0);
    assert(dk_feedback_step(&f, DK_POWER, 0, 3399, 0) == 0);
    assert(dk_feedback_step(&f, DK_POWER, 0, 3400, 0) == DK_FB_PULSE_800MV);
    assert(dk_feedback_step(&f, 0, 0, 3500, 0) == 0);
    /* Volume press -> 800 mV, reaching max limit after >= 270 ms -> 2x 1200 mV */
    assert(dk_feedback_step(&f, DK_UP, 1, 4000, QH_VOLUME_READY) == DK_FB_PULSE_800MV);
    assert(dk_feedback_step(&f, DK_UP, 1, 4400, QH_VOLUME_READY | QH_VOLUME_MAX) == DK_FB_LIMIT_2X1200MV);
    f.limited = 2u;
    assert(dk_feedback_step(&f, DK_UP, 1, 4480, QH_VOLUME_READY | QH_VOLUME_MAX) == 0);
    assert(dk_feedback_step(&f, 0, 0, 4500, QH_VOLUME_READY | QH_VOLUME_MAX) == 0);
}
int main(void) {
    test_decode();
    test_debounce_repeat();
    test_held_and_failure();
    test_wrap_and_capture();
    test_feedback();
    return 0;
}

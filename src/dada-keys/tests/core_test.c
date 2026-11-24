#include <assert.h>
#include <stdint.h>
#include "../core.h"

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
int main(void) {
    test_decode();
    test_debounce_repeat();
    test_held_and_failure();
    test_wrap_and_capture();
    return 0;
}

#include <assert.h>
#include <stdint.h>
typedef uint32_t ULONG;
#include "../policy.h"
#include "../protocol.h"
#include "../recovery.h"
int main(void) {
    SM_RECOVERY recovery = {0};
    assert(SmRecoverySample(&recovery, 1) == 0);
    assert(SmRecoverySample(&recovery, 0) == 1);
    assert(SmRecoverySample(&recovery, 1) == 1);
    assert(SmRecoverySample(&recovery, 1) == 1);
    assert(SmRecoverySample(&recovery, 0) == 1);
    assert(recovery.HealthySamples == 0 && recovery.Recoveries == 0);
    for (unsigned i = 0; i < 1000; i++) assert(SmRecoverySample(&recovery, 0) == 1);
    assert(SmRecoverySample(&recovery, 1) == 1);
    assert(SmRecoverySample(&recovery, 1) == 1);
    assert(SmRecoverySample(&recovery, 1) == 0);
    assert(recovery.Recoveries == 1 && recovery.HealthySamples == 0);
    assert(SmRecoverySample(&recovery, 1) == 0);
    assert(SmRecoverySample(&recovery, 0) == 1);
    assert(SmRecoverySample(&recovery, 1) == 1);
    assert(SmRecoverySample(&recovery, 1) == 1);
    assert(SmRecoverySample(&recovery, 1) == 0);
    assert(recovery.Recoveries == 2);
    assert(SmFirmwareBusy(-6));
    assert(!SmFirmwareBusy(0));
    assert(!SmFirmwareBusy(-3));
    assert(!SmFirmwareBusy(-8));
    assert(SmReplyValid(1, 0x41300, 0x41300, 8));
    assert(SmReplyValid(1, 0x41300, 0x41300, 488));
    assert(!SmReplyValid(0, 1, 1, 8));
    assert(!SmReplyValid(3, 1, 1, 8));
    assert(!SmReplyValid(1, 1, 2, 8));
    assert(!SmReplyValid(1, 1, 1, 4));
    assert(!SmReplyValid(1, 1, 1, 9));
    assert(!SmReplyValid(1, 1, 1, 492));
    assert(!SmReplyValid(1, 1, 1, UINT32_MAX));
    for (ULONG i = 0; i < 8; i++)
        assert(SmDomain(i) == (i < 6 ? 0u : 1u));
    for (ULONG d = 0; d < 2; d++) {
        for (ULONG i = 1; i < SM_LEVEL_COUNT; i++)
            assert(SmFrequencyKhz[d][i] > SmFrequencyKhz[d][i - 1]);
        for (ULONG ceiling = 0; ceiling < SM_LEVEL_COUNT; ceiling++) {
            for (ULONG desired = 0; desired < SM_LEVEL_COUNT; desired++) {
                for (ULONG level = 0; level < SM_LEVEL_COUNT; level++) {
                    assert(SmDemand(d, level, 0, desired, ceiling) == 0);
                    assert(SmDemand(d, level, 2, desired, ceiling) == 0);
                    assert(SmDemand(d, level, 5, desired, ceiling) == 0);
                    for (ULONG busy = 6; busy <= 101; busy += 7)
                        assert(SmDemand(d, level, busy, desired, ceiling) <= ceiling);
                }
            }
        }
        assert(SmChooseLevel(d, 0, 0) == 0);
        assert(SmChooseLevel(d, UINT32_MAX, SmFrequencyKhz[d][15]) == 15);
        assert(SmChooseLevel(d, SmFrequencyKhz[d][10] + 1, SmFrequencyKhz[d][10]) == 10);
    }
    /* Domain 0 moderate-burst cooperation (35-79% busy) is slew-limited to 2x khz per tick. */
    assert(SmDemand(0, 0, 90, 0, 15) == 3);
    assert(SmDemand(0, 0, 50, 12, 15) == 3);
    assert(SmDemand(0, 3, 50, 12, 15) == 8);
    assert(SmDemand(0, 8, 50, 12, 15) == 12);
    assert(SmDemand(0, 8, 50, 12, 10) == 10);
    /* Domain 1 moderate-burst cooperation (>=40% busy) obeys strict 2x/tick slew cap;
     * light background load (<40% busy) stays at floor to preserve battery. */
    assert(SmDemand(1, 0, 90, 15, 15) == 5);
    assert(SmDemand(1, 0, 50, 15, 15) == 5);
    assert(SmDemand(1, 5, 50, 15, 15) == 15);
    assert(SmDemand(1, 5, 50, 15, 9) == 9);
    assert(SmDemand(1, 0, 35, 15, 15) == 0);
    assert(SmFrequencyKhz[0][15] == 3532800 && SmFrequencyKhz[1][15] == 4320000);
    for (ULONG i = 0; i < 16; i++)
        assert(SmChooseState(i, 15, 0) == 15 - i);
    assert(SmChooseState(16, 15, 0) == UINT32_MAX);
    assert(SmChooseState(0, 16, 0) == UINT32_MAX);
    assert(SmChooseState(0, 0, 1) == UINT32_MAX);
    /* Smooth 8-band thermal ladder (0..7) + standby screen-off ceiling. */
    assert(SmCoolingBand(0, 869) == 0);
    assert(SmCoolingBand(0, 870) == 1);
    assert(SmCoolingBand(1, 830) == 1);
    assert(SmCoolingBand(1, 820) == 0);
    assert(SmCoolingBand(1, 920) == 2);
    assert(SmCoolingBand(2, 880) == 2);
    assert(SmCoolingBand(2, 870) == 1);
    assert(SmCoolingBand(2, 960) == 3);
    assert(SmCoolingBand(3, 920) == 3);
    assert(SmCoolingBand(3, 910) == 2);
    assert(SmCoolingBand(3, 990) == 4);
    assert(SmCoolingBand(4, 970) == 4);
    assert(SmCoolingBand(4, 960) == 3);
    assert(SmCoolingBand(4, 1020) == 5);
    assert(SmCoolingBand(5, 1000) == 5);
    assert(SmCoolingBand(5, 990) == 4);
    assert(SmCoolingBand(5, 1050) == 6);
    assert(SmCoolingBand(6, 1030) == 6);
    assert(SmCoolingBand(6, 1020) == 5);
    assert(SmCoolingBand(0, 1080) == 7);
    assert(SmCoolingBand(7, 990) == 7);
    assert(SmCoolingBand(7, 980) == 6);
    assert(SmCoolingCeiling(0, 0) == 15 && SmCoolingCeiling(0, 1) == 13 &&
           SmCoolingCeiling(0, 2) == 11 && SmCoolingCeiling(0, 3) == 10 &&
           SmCoolingCeiling(0, 4) == 9 && SmCoolingCeiling(0, 5) == 8 &&
           SmCoolingCeiling(0, 6) == 7 && SmCoolingCeiling(0, 7) == 0);
    assert(SmCoolingCeiling(1, 0) == 15 && SmCoolingCeiling(1, 1) == 11 &&
           SmCoolingCeiling(1, 2) == 9 && SmCoolingCeiling(1, 3) == 6 &&
           SmCoolingCeiling(1, 4) == 5 && SmCoolingCeiling(1, 5) == 4 &&
           SmCoolingCeiling(1, 6) == 3 && SmCoolingCeiling(1, 7) == 0);
    assert(SmStandbyCeiling(0, 1) == 15 && SmStandbyCeiling(1, 1) == 15);
    assert(SmStandbyCeiling(0, 0) == 3 && SmStandbyCeiling(1, 0) == 0);
    /* Automatic DDR/LLCC tier selection: idle floor vs burst/gaming Tier 3. */
    assert(SmDdrSelectTargetTier(0, 0, 0, 0) == 0);
    assert(SmDdrSelectTargetTier(0, 0, 25, 20) == 0);
    assert(SmDdrSelectTargetTier(0, 0, 50, 0) == 1); /* floor spike cannot pin Tier 3 */
    assert(SmDdrSelectTargetTier(5, 0, 10, 0) == 1);
    assert(SmDdrSelectTargetTier(4, 0, 45, 0) == 2);
    assert(SmDdrSelectTargetTier(8, 0, 10, 0) == 2);
    assert(SmDdrSelectTargetTier(6, 0, 60, 0) == 3);
    assert(SmDdrSelectTargetTier(10, 0, 20, 0) == 3);
    assert(SmDdrSelectTargetTier(0, 6, 20, 0) == 3);
    return 0;
}

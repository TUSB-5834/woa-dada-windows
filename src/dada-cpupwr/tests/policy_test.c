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
            for (ULONG level = 0; level < SM_LEVEL_COUNT; level++) {
                assert(SmDemand(d, level, 0, ceiling) == 0);
                for (ULONG busy = 1; busy <= 101; busy++)
                    assert(SmDemand(d, level, busy, ceiling) <= ceiling);
            }
        }
        assert(SmChooseLevel(d, 0, 0) == 0);
        assert(SmChooseLevel(d, UINT32_MAX, SmFrequencyKhz[d][15]) == 15);
        assert(SmChooseLevel(d, SmFrequencyKhz[d][10] + 1, SmFrequencyKhz[d][10]) == 10);
    }
    assert(SmFrequencyKhz[0][15] == 3532800 && SmFrequencyKhz[1][15] == 4320000);
    for (ULONG i = 0; i < 16; i++)
        assert(SmChooseState(i, 15, 0) == 15 - i);
    assert(SmChooseState(16, 15, 0) == UINT32_MAX);
    assert(SmChooseState(0, 16, 0) == UINT32_MAX);
    assert(SmChooseState(0, 0, 1) == UINT32_MAX);
    assert(SmCoolingBand(0, 869) == 0);
    assert(SmCoolingBand(0, 870) == 1);
    assert(SmCoolingBand(1, 800) == 1);
    assert(SmCoolingBand(1, 780) == 0);
    assert(SmCoolingBand(0, 990) == 2);
    assert(SmCoolingBand(2, 820) == 2);
    assert(SmCoolingBand(2, 810) == 1);
    return 0;
}

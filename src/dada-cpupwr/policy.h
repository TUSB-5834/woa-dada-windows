#pragma once
#define SM_DOMAIN_COUNT 2u
#define SM_LEVEL_COUNT 16u

static const ULONG SmFrequencyKhz[SM_DOMAIN_COUNT][SM_LEVEL_COUNT] = {
    {384000, 556800, 748800, 960000, 1152000, 1363200, 1555200, 1785600, 1996800, 2227200, 2400000, 2745600,
     2918400, 3072000, 3321600, 3532800},
    {1017600, 1209600, 1401600, 1689600, 1958400, 2246400, 2438400, 2649600, 2841600, 3072000, 3283200,
     3513600, 3801600, 4089600, 4204800, 4320000}};

#define SM_COOLING_BAND_EMERGENCY 4u

static inline ULONG SmCoolingBand(ULONG band, int temperature) {
    if (temperature >= 990)
        return SM_COOLING_BAND_EMERGENCY;
    if (band >= SM_COOLING_BAND_EMERGENCY)
        return temperature <= 850 ? 3u : SM_COOLING_BAND_EMERGENCY;
    if (temperature >= 960)
        return 3u;
    if (band == 3u)
        return temperature <= 910 ? 2u : 3u;
    if (temperature >= 920)
        return 2u;
    if (band == 2u)
        return temperature <= 870 ? 1u : 2u;
    if (temperature >= 870)
        return 1u;
    if (band == 1u)
        return temperature <= 820 ? 0u : 1u;
    return 0u;
}

static inline ULONG SmCoolingCeiling(ULONG domain, ULONG band) {
    static const ULONG ceilings[SM_DOMAIN_COUNT][5] = {
        {15u, 13u, 11u, 10u, 0u}, /* D0: 3532.8, 3072.0, 2745.6, 2400.0, 384.0 MHz */
        {15u, 11u, 9u, 6u, 0u},   /* D1: 4320.0(4089.6), 3513.6, 3072.0, 2438.4, 1017.6 MHz */
    };
    if (domain >= SM_DOMAIN_COUNT || band >= SM_COOLING_BAND_EMERGENCY)
        return 0u;
    return ceilings[domain][band];
}

/* When the console display is off (standby), cap Domain 1 at floor (1017.6 MHz)
 * and Domain 0 at 960 MHz (L3) so background tasks never burn high voltage in pocket. */
static inline ULONG SmStandbyCeiling(ULONG domain, ULONG display_on) {
    if (domain >= SM_DOMAIN_COUNT)
        return 0u;
    if (!display_on)
        return domain ? 0u : 3u;
    return SM_LEVEL_COUNT - 1;
}

static inline ULONG SmDomain(ULONG core) {
    return core < 6 ? 0u : 1u;
}
static inline ULONG SmClampLevel(ULONG level) {
    return level < SM_LEVEL_COUNT ? level : SM_LEVEL_COUNT - 1;
}
static inline ULONG SmLevelFromState(ULONG state) {
    return SM_LEVEL_COUNT - 1 - SmClampLevel(state);
}
static inline ULONG SmChooseState(ULONG desired, ULONG minimum, ULONG maximum) {
    if (minimum >= SM_LEVEL_COUNT || maximum >= SM_LEVEL_COUNT || desired >= SM_LEVEL_COUNT ||
        minimum < maximum)
        return 0xffffffffu;
    if (desired < maximum)
        desired = maximum;
    if (desired > minimum)
        desired = minimum;
    return SmLevelFromState(desired);
}
/* Discrete states are ordered fastest to slowest by the PEP contract.
 * Keep raw kHz units so NominalPerformance * 1000 never overflows 32-bit ULONG in Windows PPM. */
static inline ULONG SmChooseLevel(ULONG domain, ULONG desired, ULONG maximum) {
    ULONG level;
    if (desired > maximum)
        desired = maximum;
    for (level = 0; level < SM_LEVEL_COUNT - 1; ++level)
        if (SmFrequencyKhz[domain][level] >= desired)
            break;
    while (level > 0 && SmFrequencyKhz[domain][level] > maximum)
        --level;
    return level;
}

/* A single busy core can raise its domain. OS desired levels can pull Domain 0
 * up during moderate bursts (35-79% busy where khz*busy/70 would otherwise stall
 * at 384 MHz), strictly bounded by the hardware-proven 2x/tick slew rate so boot
 * and burst transitions never trigger a PMIC rail droop / HARD_RESET. */
static inline ULONG SmDemand(ULONG domain, ULONG current, ULONG busy, ULONG desired, ULONG ceiling) {
    ULONG khz, target, level, slew_cap;
    current = SmClampLevel(current);
    ceiling = SmClampLevel(ceiling);
    desired = SmClampLevel(desired);
    if (desired > ceiling)
        desired = ceiling;
    if (busy <= 2)
        return 0;
    if (busy > 100)
        busy = 100;
    khz = SmFrequencyKhz[domain][current];
    target = busy >= 80 ? khz * 2 : khz * busy / 70;
    if (target >= khz * 7 / 8 && target <= khz && current <= ceiling)
        level = current;
    else
        level = SmChooseLevel(domain, target, SmFrequencyKhz[domain][ceiling]);
    if (domain == 0 && busy >= 35 && desired > level) {
        slew_cap = SmChooseLevel(domain, khz * 2, SmFrequencyKhz[domain][ceiling]);
        level = desired < slew_cap ? desired : slew_cap;
    }
    return level;
}

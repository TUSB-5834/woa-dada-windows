#pragma once
#define SM_DOMAIN_COUNT 2u
#define SM_LEVEL_COUNT 16u

static const ULONG SmFrequencyKhz[SM_DOMAIN_COUNT][SM_LEVEL_COUNT] = {
    {384000, 556800, 748800, 960000, 1152000, 1363200, 1555200, 1785600, 1996800, 2227200, 2400000, 2745600,
     2918400, 3072000, 3321600, 3532800},
    {1017600, 1209600, 1401600, 1689600, 1958400, 2246400, 2438400, 2649600, 2841600, 3072000, 3283200,
     3513600, 3801600, 4089600, 4204800, 4320000}};

#define SM_COOLING_BAND_EMERGENCY 7u

/* Smooth 8-band thermal ladder (0..7) for SM8750 Oryon CPU:
 * Bands 4..6 bridge the 99..105 C sustained gaming range smoothly without
 * cliff-dropping to 384/1017 MHz + DDR floor; Band 7 (>= 108 C) retains
 * hard emergency protection well below the 115-120 C hardware shutdown. */
static inline ULONG SmCoolingBand(ULONG band, int temperature) {
    if (temperature >= 1080)
        return SM_COOLING_BAND_EMERGENCY;
    if (band >= SM_COOLING_BAND_EMERGENCY)
        return temperature <= 980 ? 6u : SM_COOLING_BAND_EMERGENCY;
    if (temperature >= 1050)
        return 6u;
    if (band == 6u)
        return temperature <= 1020 ? 5u : 6u;
    if (temperature >= 1020)
        return 5u;
    if (band == 5u)
        return temperature <= 990 ? 4u : 5u;
    if (temperature >= 990)
        return 4u;
    if (band == 4u)
        return temperature <= 960 ? 3u : 4u;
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
    static const ULONG ceilings[SM_DOMAIN_COUNT][8] = {
        /* D0 (Perf):  3532.8, 3072.0, 2745.6, 2400.0, 2227.2, 1996.8, 1785.6, 384.0 MHz */
        {15u, 13u, 11u, 10u, 9u, 8u, 7u, 0u},
        /* D1 (Prime): 4320.0, 3513.6, 3072.0, 2438.4, 2246.4, 1958.4, 1689.6, 1017.6 MHz */
        {15u, 11u, 9u, 6u, 5u, 4u, 3u, 0u},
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
 * (>=35% busy) and Domain 1 Prime (>=40% busy) up during moderate bursts where
 * khz*busy/70 would otherwise stall at low clocks, strictly bounded by the
 * hardware-proven 2x/tick slew rate so boot and burst transitions never trigger
 * a PMIC rail droop / HARD_RESET. */
static inline ULONG SmDemand(ULONG domain, ULONG current, ULONG busy, ULONG desired, ULONG ceiling) {
    ULONG khz, target, level, slew_cap, coop_busy;
    current = SmClampLevel(current);
    ceiling = SmClampLevel(ceiling);
    desired = SmClampLevel(desired);
    if (desired > ceiling)
        desired = ceiling;
    if (busy <= 5)
        return 0;
    if (busy > 100)
        busy = 100;
    khz = SmFrequencyKhz[domain][current];
    target = busy >= 80 ? khz * 2 : khz * busy / 70;
    if (target >= khz * 7 / 8 && target <= khz && current <= ceiling)
        level = current;
    else
        level = SmChooseLevel(domain, target, SmFrequencyKhz[domain][ceiling]);
    coop_busy = domain ? 40u : 35u;
    if (busy >= coop_busy && desired > level) {
        slew_cap = SmChooseLevel(domain, khz * 2, SmFrequencyKhz[domain][ceiling]);
        level = desired < slew_cap ? desired : slew_cap;
    }
    return level;
}

/* Select automatic LPDDR5X (MC0) + LLCC (SH0) bandwidth tier (0..3):
 * - Gaming / heavy bursts (high CPU OPP or sustained load on boosted CPU) jump straight to Tier 3
 *   (8533 MT/s LPDDR5X + 1066 MHz LLCC).
 * - Desktop idle noise (a single 10 ms timer/DWM burst while CPU sits at 384/1017 MHz floor)
 *   cannot pin DDR at Tier 3, keeping desktop idle at Tier 0 (0x80 floor) to save ~0.8 W. */
static inline ULONG SmDdrSelectTargetTier(ULONG a0, ULONG a1, ULONG b0, ULONG b1) {
    if (a0 >= 10u || a1 >= 6u || ((a0 >= 6u || a1 >= 2u) && (b0 >= 60u || b1 >= 55u)))
        return 3u;
    if (a0 >= 8u || a1 >= 4u || ((a0 >= 4u || a1 >= 1u) && (b0 >= 45u || b1 >= 40u)))
        return 2u;
    if (a0 >= 5u || a1 >= 2u || b0 >= 35u || b1 >= 30u)
        return 1u;
    return 0u;
}

#pragma once

#ifdef QCDX_KM_8750
/*
 * Android-aligned closed-loop step_wise thermal governor for Adreno 830 (SM8750).
 * Matches Xiaomi 15 stock Android thermal_zone23..30 (gpuss-0..7):
 *   - Passive target: 105.0 C (1050 deci-C), step down 1 OPP level per 250 ms
 *     across all 14 hardware OPPs (1100 -> 1050 -> 967 -> 900 -> 832 -> ... -> 160 MHz).
 *   - Recovery hysteresis: <= 101.5 C steps up 1 OPP level per 250 ms; <= 90.0 C resets to 0.
 *   - Rapid protection: >= 110.0 C steps down 2 levels per interval;
 *     >= 115.0 C clamps immediately to minimum OPP (160 MHz), safely below SM8750
 *     120 C hot / 125 C critical hardware thresholds.
 */
static inline ULONG GpuStepWiseCooling(ULONG band,ULONG maxBand,int temperature,
                                       ULONGLONG now,ULONGLONG *lastStep) {
    if(!maxBand)return 0;
    if(band>maxBand)band=maxBand;
    if(temperature>=1150){*lastStep=now;return maxBand;}
    if(temperature<=900){*lastStep=now;return 0;}
    if(*lastStep && now>=*lastStep && (now-*lastStep)<2500000ULL)return band;
    if(temperature>=1100){*lastStep=now;return (band+2u<maxBand)?(band+2u):maxBand;}
    if(temperature>=1050){*lastStep=now;return (band<maxBand)?(band+1u):maxBand;}
    if(temperature<=1015 && band>0u){*lastStep=now;return band-1u;}
    return band;
}
#else
static inline ULONG GpuCoolingBand(ULONG band,int temperature) {
    if(temperature>=1080)return 4;
    if(band>=4)return temperature<=980?3u:4u;
    if(temperature>=1030)return 3;
    if(band==3)return temperature<=950?2u:3u;
    if(temperature>=980)return 2;
    if(band==2)return temperature<=920?1u:2u;
    if(temperature>=940)return 1;
    if(band==1)return temperature<=880?0u:1u;
    return 0;
}
static inline ULONG GpuCoolingKhz(ULONG band) {
    switch(band) {
        case 0: return 0;
        case 1: return 967000;
        case 2: return 832000;
        case 3: return 660000;
        default: return 160000;
    }
}
#endif
static inline ULONG GpuChooseLevel(const ULONG *khz,ULONG maximum,ULONG desired) {
    ULONG level=1;
    while(level<maximum && khz[level]<desired)++level;
    return level;
}
static inline ULONG GpuDelayDown(ULONG target,ULONG current,ULONG busy,ULONG ceiling,ULONG *samples) {
    if(target<current && busy>2 && current<=ceiling && ++*samples<2)return current;
    *samples=0;return target;
}
/* Thermal/admin ceilings override the 342 MHz floor and pending-work boost. */
static inline ULONG GpuResponsiveDemand(const ULONG *khz,
    ULONG current,ULONG busy,ULONG ceiling,
    int slowPending,int holdRaised) {
    if(current>ceiling)return ceiling;
#ifdef QCDX_KM_8750
    ULONG target=GpuChooseLevel(khz,ceiling,160000);
#else
    ULONG target=GpuChooseLevel(khz,ceiling,342000);
#endif
    if(busy>2 || slowPending) {
#ifdef QCDX_KM_8750
        ULONG demand=(slowPending || busy>=65)?khz[current]*2:khz[current]*busy/50;
#else
        ULONG demand=(slowPending || busy>=80)?khz[current]*2:khz[current]*busy/70;
#endif
        ULONG level=!slowPending && demand>=khz[current]*7/8 && demand<=khz[current]?
            current:GpuChooseLevel(khz,ceiling,demand);
        if(target<level)target=level;
    }
    if(holdRaised && target<current)target=current;
    return target;
}

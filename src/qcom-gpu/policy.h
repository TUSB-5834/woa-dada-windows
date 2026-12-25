#pragma once

#ifdef QCDX_KM_8750
/*
 * Closed-loop step_wise thermal governor for Adreno 830 (SM8750, hot=120 C / crit=125 C).
 *   - Passive target (default 110.0 C / 1100 deci-C): steps down 1 OPP per 250 ms,
 *     holding at or above floorBand (default 832 MHz OPP) while temperature < emergDeciC.
 *   - Recovery hysteresis: <= target-3.5 C steps up 1 OPP per 250 ms; <= 90.0 C resets to 0.
 *   - Emergency protection: >= emergDeciC (default 118.0 C) overrides floorBand and steps
 *     down 2 OPPs per 250 ms; >= emergDeciC+3.0 C (121.0 C) clamps immediately to 160 MHz,
 *     safely below SM8750 125 C critical hardware shutdown.
 */
static inline ULONG GpuStepWiseCooling(ULONG band,ULONG maxBand,ULONG floorBand,
                                       int temperature,int targetDeciC,int emergDeciC,
                                       ULONGLONG now,ULONGLONG *lastStep) {
    if(!maxBand)return 0;
    if(floorBand>maxBand)floorBand=maxBand;
    if(band>maxBand)band=maxBand;
    int critDeciC=emergDeciC+50;
    if(critDeciC>1230)critDeciC=1230;
    int hystDeciC=targetDeciC-35;
    if(temperature>=critDeciC){*lastStep=now;return maxBand;}
    if(temperature<=900){*lastStep=now;return 0;}
    if(*lastStep && now>=*lastStep && (now-*lastStep)<2500000ULL)return band;
    if(temperature>=emergDeciC){*lastStep=now;return (band+1u<maxBand)?(band+1u):maxBand;}
    if(band>floorBand) {
        if(temperature<=emergDeciC-15){*lastStep=now;return band-1u;}
        return band;
    }
    if(temperature>=targetDeciC){
        *lastStep=now;
        return (band<floorBand)?(band+1u):floorBand;
    }
    if(temperature<=hystDeciC && band>0u){*lastStep=now;return band-1u;}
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
#ifdef QCDX_KM_8750
/*
 * Inter-frame hysteresis for 3D workloads (e.g. DX12 exclusive fullscreen double-buffering):
 * while the GPU has received submits within the last 250 ms (`active != 0`), never cliff-drop
 * from 1100 MHz straight to 160 MHz on a single 20 ms CPU-bound frame gap. Require 8 low-busy
 * samples (~160 ms) and step down smoothly by 1 OPP; when truly idle (`!active`), drop cleanly
 * to 160 MHz to preserve desktop idle power. Thermal ceilings (`current > ceiling`) apply at once.
 */
static inline ULONG GpuDelayDown8750(ULONG target,ULONG current,ULONG busy,ULONG ceiling,
                                     int active,ULONG *samples) {
    if(target<current && current<=ceiling) {
        if(active) {
            if(++*samples<8u)return current;
            *samples=0;
            return (current>1u && target<current-1u)?(current-1u):target;
        }
        if(busy>2u && ++*samples<2u)return current;
    }
    *samples=0;
    return target;
}
#endif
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
        ULONG demand;
        if(slowPending || busy>=80)demand=khz[ceiling];
        else if(busy>=55)demand=khz[current]*2;
        else demand=khz[current]*busy/45;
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

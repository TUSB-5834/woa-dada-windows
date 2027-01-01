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
static inline ULONG GpuDelayDown8750(ULONG target,ULONG current,ULONG busy,ULONG smoothBusy,
                                     ULONG ceiling,int active,ULONG *samples) {
    if(target<current && current<=ceiling) {
        if(active) {
            /* Light desktop/UI load (<25%): return quickly to 160 MHz like Android KGSL
             * instead of crawling down 1 OPP per 160 ms (~1.5 s). Heavy 3D workloads
             * keep full 8-sample inter-frame hysteresis to avoid cliff-drops. */
            if(smoothBusy<25u && busy<25u) {
                if(++*samples<2u)return current;
                *samples=0;
                return target;
            }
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
#ifdef QCDX_KM_8750
/*
 * CPU-GPU Shared Thermal Budget governor for SM8750 (Oryon CPU + Adreno 830 share silicon/VC).
 * When CPU is hot (>= targetDeciC, default 90.0 C) AND GPU is NOT GPU-bound (smoothBusy < 80%),
 * gently step down GPU ceiling toward floorBand (default 660 MHz SVS_L0) every 500 ms so GPU
 * turbo voltage corners (448 @ 1100 MHz vs 144 @ 660 MHz) stop starving Oryon CPU cores.
 * Under severe CPU throttling (>= targetDeciC + 8.0 C) with light GPU load (< 70%), allow
 * 1 extra step below floorBand (607 MHz SVS).
 * When workload becomes genuinely GPU-bound (smoothBusy >= 84%) OR CPU cools (<= target - 5.0 C),
 * release the cap smoothly (or immediately if CPU <= 80.0 C) so GPU benchmarks run at full 1100 MHz.
 */
static inline ULONG GpuCpuSharedCooling8750(ULONG band,ULONG maxBand,ULONG floorBand,
                                            int cpuTempDeciC,int targetDeciC,
                                            ULONG smoothBusy,ULONGLONG now,ULONGLONG *lastStep) {
    if(!maxBand || targetDeciC<=0 || cpuTempDeciC==MINLONG){*lastStep=now;return 0;}
    if(floorBand>maxBand)floorBand=maxBand;
    if(band>maxBand)band=maxBand;
    if(cpuTempDeciC<=800){*lastStep=now;return 0;}
    if(*lastStep && now>=*lastStep && (now-*lastStep)<5000000ULL)return band;
    ULONG effFloor=floorBand;
    if(cpuTempDeciC>=targetDeciC+80 && smoothBusy<70u && effFloor<maxBand) {
        effFloor=floorBand+1u;
    }
    if(smoothBusy>=84u) {
        *lastStep=now;
        return (band>0u)?(band-1u):0u;
    }
    if(cpuTempDeciC>=targetDeciC && smoothBusy<80u) {
        *lastStep=now;
        if(band<effFloor)return band+1u;
        if(band>effFloor)return band-1u;
        return band;
    }
    if(cpuTempDeciC<=targetDeciC-50 && band>0u) {
        *lastStep=now;
        return band-1u;
    }
    return band;
}

/*
 * Smart proportional utilization-tracking DVFS for Adreno 830 (SM8750).
 * Avoids the legacy ratchet trap (busy>=55% doubling to 1100 MHz and holding there at 40% busy),
 * instead tracking targetPct (~68%) with EWMA-smoothed load and an 82%..106% deadband so
 * CPU-bound games settle smoothly at the 660 MHz (SVS_L0) efficiency cliff while GPU-bound
 * workloads (busy >= 88% or smoothBusy >= 82% or slowPending) still jump straight to ceiling.
 */
static inline ULONG GpuSmartDemand8750(const ULONG *khz,
                                       ULONG current,ULONG busy,ULONG smoothBusy,
                                       ULONG ceiling,ULONG targetPct,
                                       int slowPending,int holdRaised) {
    if(current>ceiling)return ceiling;
    if(targetPct<45u)targetPct=45u;
    if(targetPct>85u)targetPct=85u;
    ULONG target=GpuChooseLevel(khz,ceiling,160000);
    if(busy>2u || smoothBusy>2u || slowPending) {
        ULONG level;
        if(slowPending || smoothBusy>=82u) {
            level=ceiling;
        } else if(busy>=88u) {
            /* Single 20 ms burst (e.g. desktop swipe/scroll at 160 MHz): double proportionally
             * (160 -> 342 -> 660 -> 1100 MHz in 60 ms) instead of slamming 1100 MHz turbo. */
            ULONG demand=khz[current]*2u;
            level=GpuChooseLevel(khz,ceiling,demand);
        } else if(busy>=78u) {
            ULONG demand=(khz[current]*5u)/4u;
            level=GpuChooseLevel(khz,ceiling,demand);
        } else {
            ULONG halfSum=(smoothBusy+busy)/2u;
            ULONG effBusy=(smoothBusy>halfSum)?smoothBusy:halfSum;
            ULONG demand=(khz[current]*effBusy)/targetPct;
            if(demand>=(khz[current]*82u)/100u &&
               demand<=(khz[current]*104u)/100u) {
                level=current;
            } else {
                level=GpuChooseLevel(khz,ceiling,demand);
            }
        }
        if(target<level)target=level;
    }
    if(holdRaised && target<current)target=current;
    return target;
}
#endif

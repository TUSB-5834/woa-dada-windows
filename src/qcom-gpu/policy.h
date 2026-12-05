#pragma once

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
    ULONG target=GpuChooseLevel(khz,ceiling,342000);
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

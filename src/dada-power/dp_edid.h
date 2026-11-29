/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Portable DisplayPort DPCD, VESA EDID 1.3/1.4, and Link/Timing math library.
 * Zero kernel dependencies so it can be host unit-tested under ASan + UBSan. */
#ifndef DADA_POWER_DP_EDID_H
#define DADA_POWER_DP_EDID_H

#include "abi.h"

typedef struct {
    dp_u8  Valid;
    dp_u8  RevMajor;
    dp_u8  RevMinor;
    dp_u32 MaxLinkRateMbps;  /* 1620, 2700, 5400, 8100 */
    dp_u8  MaxLanes;         /* 1, 2, 4 */
    dp_u8  EnhancedFraming;
    dp_u8  Tps3Supported;
    dp_u8  Tps4Supported;
} DP_DPCD_CAPS;

typedef struct {
    dp_u8  Valid;
    char   Manufacturer[4];
    char   MonitorName[14];
    dp_u16 ProductCode;
    dp_u32 PixelClockKhz;
    dp_u16 HActive;
    dp_u16 HBlank;
    dp_u16 HSyncOffset;
    dp_u16 HSyncWidth;
    dp_u16 VActive;
    dp_u16 VBlank;
    dp_u16 VSyncOffset;
    dp_u16 VSyncWidth;
    dp_u8  HSyncPositive;
    dp_u8  VSyncPositive;
    dp_u8  ExtensionCount;
} DP_EDID_MODE;

typedef struct {
    dp_u32 LinkRateMbps;     /* 1620, 2700, 5400, 8100 */
    dp_u8  Lanes;            /* 1, 2, 4 */
    dp_u32 Mvid;
    dp_u32 Nvid;
    dp_u32 ValidBoundaryLink;
    dp_u32 DelayStartLink;
    dp_u8  TuSize;           /* 64 */
    dp_u8  Feasible;
} DP_LINK_TIMING_PARAMS;

int DpParseDpcdCaps(const dp_u8 dpcd[16], DP_DPCD_CAPS *out);
int DpParseEdidBlock0(const dp_u8 edid[128], DP_EDID_MODE *out);
void DpGetDefault1080p60Mode(DP_EDID_MODE *out);
int DpComputeLinkParams(
    const DP_EDID_MODE *mode,
    dp_u8 bpc,
    dp_u32 max_rate_mbps,
    dp_u8 max_lanes,
    DP_LINK_TIMING_PARAMS *out
);

/* Link Training helpers (DP 1.4 spec 3.5.1.2) */
int DpCheckCrDone(const dp_u8 lane_status[6], dp_u8 lanes);
int DpCheckEqDone(const dp_u8 lane_status[6], dp_u8 lanes);
void DpExtractAdjustReq(const dp_u8 lane_status[6], dp_u8 lanes, dp_u8 vswing[4], dp_u8 preemph[4]);

#endif

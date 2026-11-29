/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Host ASan+UBSan unit test for DisplayPort DPCD/EDID/Bandwidth/Link-Training library. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "dp_edid.h"

static void build_test_edid(
    dp_u8 edid[128],
    dp_u32 pclk_khz,
    dp_u16 hact, dp_u16 hblk, dp_u16 hso, dp_u16 hsw,
    dp_u16 vact, dp_u16 vblk, dp_u16 vso, dp_u16 vsw,
    const char *name
) {
    memset(edid, 0, 128);
    static const dp_u8 hdr[8] = { 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00 };
    memcpy(edid, hdr, 8);
    /* Manufacturer "XIA": X=24, I=9, A=1 -> (24<<10)|(9<<5)|1 = 0x6121 */
    edid[8] = 0x61; edid[9] = 0x21;
    edid[10] = 0x34; edid[11] = 0x12;
    edid[18] = 1; edid[19] = 4; /* EDID 1.4 */

    dp_u8 *p = edid + 54;
    dp_u16 pclk10 = (dp_u16)(pclk_khz / 10u);
    p[0] = (dp_u8)(pclk10 & 0xFFu);
    p[1] = (dp_u8)(pclk10 >> 8);
    p[2] = (dp_u8)(hact & 0xFFu);
    p[3] = (dp_u8)(hblk & 0xFFu);
    p[4] = (dp_u8)(((hact >> 4) & 0xF0u) | ((hblk >> 8) & 0x0Fu));
    p[5] = (dp_u8)(vact & 0xFFu);
    p[6] = (dp_u8)(vblk & 0xFFu);
    p[7] = (dp_u8)(((vact >> 4) & 0xF0u) | ((vblk >> 8) & 0x0Fu));
    p[8] = (dp_u8)(hso & 0xFFu);
    p[9] = (dp_u8)(hsw & 0xFFu);
    p[10] = (dp_u8)(((vso & 0x0Fu) << 4) | (vsw & 0x0Fu));
    p[11] = (dp_u8)((((hso >> 8) & 0x03u) << 6) | (((hsw >> 8) & 0x03u) << 4) |
                    (((vso >> 4) & 0x03u) << 2) | ((vsw >> 4) & 0x03u));
    p[17] = 0x1Eu; /* Digital separate, +HSync, +VSync */

    dp_u8 *n = edid + 72;
    n[3] = 0xFCu;
    size_t nl = strlen(name);
    if (nl > 13) nl = 13;
    memcpy(n + 5, name, nl);
    if (nl < 13) n[5 + nl] = 0x0Au;

    dp_u8 sum = 0;
    for (unsigned i = 0; i < 127; i++) sum = (dp_u8)(sum + edid[i]);
    edid[127] = (dp_u8)(0u - sum);
}

int main(void) {
    /* 1. DPCD parsing */
    dp_u8 dpcd[16] = { 0x14, 0x1E, 0xC4, 0x80 }; /* DP 1.4, HBR3 (8100), 4 lanes + enhanced + TPS3 + TPS4 */
    DP_DPCD_CAPS caps;
    assert(DpParseDpcdCaps(dpcd, &caps) == 1);
    assert(caps.RevMajor == 1 && caps.RevMinor == 4);
    assert(caps.MaxLinkRateMbps == 8100 && caps.MaxLanes == 4);
    assert(caps.EnhancedFraming == 1 && caps.Tps3Supported == 1 && caps.Tps4Supported == 1);

    dpcd[1] = 0xFF; /* invalid rate */
    assert(DpParseDpcdCaps(dpcd, &caps) == 0);

    /* 2. EDID 1080p60 & 4K60 parsing + checksum check */
    dp_u8 edid[128];
    build_test_edid(edid, 148500, 1920, 280, 88, 44, 1080, 45, 4, 5, "XIAOMI-4K");
    DP_EDID_MODE mode;
    assert(DpParseEdidBlock0(edid, &mode) == 1);
    assert(strcmp(mode.Manufacturer, "XIA") == 0);
    assert(strcmp(mode.MonitorName, "XIAOMI-4K") == 0);
    assert(mode.HActive == 1920 && mode.VActive == 1080 && mode.PixelClockKhz == 148500);
    assert(mode.HSyncPositive == 1 && mode.VSyncPositive == 1);

    edid[127] ^= 0x01; /* corrupt checksum */
    assert(DpParseEdidBlock0(edid, &mode) == 0);

    /* 3. Link bandwidth, MVID/NVID, TU computation */
    DpGetDefault1080p60Mode(&mode);
    DP_LINK_TIMING_PARAMS lp;
    assert(DpComputeLinkParams(&mode, 8, 5400, 2, &lp) == 1);
    assert(lp.LinkRateMbps == 2700 && lp.Lanes == 2 && lp.Feasible == 1);
    assert(lp.Nvid == 0x8000 && lp.Mvid > 17000 && lp.Mvid < 19000);
    assert(lp.ValidBoundaryLink >= 50 && lp.ValidBoundaryLink <= 60);

    /* 4K60 8bpc (594 MHz) requires HBR2 4 lanes (17.28 Gbps effective > 14.26 Gbps) */
    build_test_edid(edid, 594000, 3840, 560, 176, 88, 2160, 90, 8, 10, "UHD60");
    assert(DpParseEdidBlock0(edid, &mode) == 1);
    assert(DpComputeLinkParams(&mode, 8, 5400, 4, &lp) == 1);
    assert(lp.LinkRateMbps == 5400 && lp.Lanes == 4);
    assert(DpComputeLinkParams(&mode, 8, 2700, 2, &lp) == 0); /* infeasible */

    /* 4. Link training status & swing/pre-emphasis clamping */
    dp_u8 lst[6] = { 0x11, 0x00, 0x00, 0x00, 0xFB, 0x00 }; /* CR done on 2 lanes, req vs=3 pe=3 -> clamped */
    assert(DpCheckCrDone(lst, 2) == 1);
    assert(DpCheckEqDone(lst, 2) == 0);
    dp_u8 vs[4], pe[4];
    DpExtractAdjustReq(lst, 2, vs, pe);
    assert(vs[0] == 3 && pe[0] == 0);
    assert(vs[1] == 3 && pe[1] == 0);

    lst[0] = 0x77; lst[2] = 0x01;
    assert(DpCheckEqDone(lst, 2) == 1);

    printf("ALL DP EDID/DPCD/LT TESTS PASSED\n");
    return 0;
}

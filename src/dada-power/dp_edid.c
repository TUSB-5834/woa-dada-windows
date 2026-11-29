/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Portable DisplayPort DPCD, VESA EDID 1.3/1.4, Link Bandwidth/MVID/NVID, and LT helpers. */
#include "dp_edid.h"
#include <string.h>

static dp_u32 dpcd_bw_code_to_mbps(dp_u8 code) {
    switch (code) {
    case 0x06u: return 1620u; /* RBR */
    case 0x0Au: return 2700u; /* HBR */
    case 0x14u: return 5400u; /* HBR2 */
    case 0x1Eu: return 8100u; /* HBR3 */
    default:    return 0u;
    }
}

int DpParseDpcdCaps(const dp_u8 dpcd[16], DP_DPCD_CAPS *out) {
    if (!dpcd || !out) return 0;
    memset(out, 0, sizeof(*out));
    dp_u32 rate = dpcd_bw_code_to_mbps(dpcd[1]);
    dp_u8 lanes = (dp_u8)(dpcd[2] & 0x1Fu);
    if (dpcd[0] < 0x10u || rate == 0u || (lanes != 1u && lanes != 2u && lanes != 4u)) {
        return 0;
    }
    out->Valid           = 1u;
    out->RevMajor        = (dp_u8)((dpcd[0] >> 4) & 0x0Fu);
    out->RevMinor        = (dp_u8)(dpcd[0] & 0x0Fu);
    out->MaxLinkRateMbps = rate;
    out->MaxLanes        = lanes;
    out->EnhancedFraming = (dpcd[2] & 0x80u) ? 1u : 0u;
    out->Tps3Supported   = (dpcd[2] & 0x40u) ? 1u : 0u;
    out->Tps4Supported   = (dpcd[3] & 0x80u) ? 1u : 0u;
    return 1;
}

int DpParseEdidBlock0(const dp_u8 edid[128], DP_EDID_MODE *out) {
    static const dp_u8 kHeader[8] = { 0x00u, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0x00u };
    if (!edid || !out) return 0;
    memset(out, 0, sizeof(*out));

    if (memcmp(edid, kHeader, 8) != 0) return 0;
    dp_u8 sum = 0u;
    for (unsigned i = 0; i < 128u; i++) sum = (dp_u8)(sum + edid[i]);
    if (sum != 0u) return 0;

    dp_u16 mfg = (dp_u16)(((dp_u16)edid[8] << 8) | edid[9]);
    out->Manufacturer[0] = (char)('@' + ((mfg >> 10) & 0x1Fu));
    out->Manufacturer[1] = (char)('@' + ((mfg >> 5) & 0x1Fu));
    out->Manufacturer[2] = (char)('@' + (mfg & 0x1Fu));
    out->Manufacturer[3] = '\0';
    out->ProductCode     = (dp_u16)((dp_u16)edid[10] | ((dp_u16)edid[11] << 8));
    out->ExtensionCount  = edid[126];

    /* Parse up to 4 18-byte descriptors at offsets 54, 72, 90, 108 */
    for (unsigned d = 0; d < 4u; d++) {
        const dp_u8 *p = edid + 54u + d * 18u;
        dp_u16 pclk10 = (dp_u16)((dp_u16)p[0] | ((dp_u16)p[1] << 8));
        if (pclk10 != 0u && !out->Valid) {
            out->PixelClockKhz = (dp_u32)pclk10 * 10u;
            out->HActive       = (dp_u16)(p[2] | ((dp_u16)(p[4] & 0xF0u) << 4));
            out->HBlank        = (dp_u16)(p[3] | ((dp_u16)(p[4] & 0x0Fu) << 8));
            out->VActive       = (dp_u16)(p[5] | ((dp_u16)(p[7] & 0xF0u) << 4));
            out->VBlank        = (dp_u16)(p[6] | ((dp_u16)(p[7] & 0x0Fu) << 8));
            out->HSyncOffset   = (dp_u16)(p[8] | ((dp_u16)(p[11] & 0xC0u) << 2));
            out->HSyncWidth    = (dp_u16)(p[9] | ((dp_u16)(p[11] & 0x30u) << 4));
            out->VSyncOffset   = (dp_u16)(((p[10] >> 4) & 0x0Fu) | ((dp_u16)(p[11] & 0x0Cu) << 2));
            out->VSyncWidth    = (dp_u16)((p[10] & 0x0Fu) | ((dp_u16)(p[11] & 0x03u) << 4));
            out->HSyncPositive = (p[17] & 0x02u) ? 1u : 0u;
            out->VSyncPositive = (p[17] & 0x04u) ? 1u : 0u;
            if (out->HActive >= 640u && out->VActive >= 480u && out->HBlank > 0u && out->VBlank > 0u) {
                out->Valid = 1u;
            }
        } else if (pclk10 == 0u && p[2] == 0u && p[3] == 0xFCu) {
            unsigned n = 0u;
            for (; n < 13u; n++) {
                dp_u8 ch = p[5u + n];
                if (ch == 0x0Au || ch == 0x00u) break;
                out->MonitorName[n] = (ch >= 0x20u && ch < 0x7Fu) ? (char)ch : ' ';
            }
            out->MonitorName[n] = '\0';
        }
    }
    return out->Valid ? 1 : 0;
}

void DpGetDefault1080p60Mode(DP_EDID_MODE *out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->Valid         = 1u;
    out->Manufacturer[0] = 'D'; out->Manufacturer[1] = 'A'; out->Manufacturer[2] = 'D';
    memcpy(out->MonitorName, "1080p60 TPG", 12);
    out->PixelClockKhz = 148500u;
    out->HActive       = 1920u;
    out->HBlank        = 280u;
    out->HSyncOffset   = 88u;
    out->HSyncWidth    = 44u;
    out->VActive       = 1080u;
    out->VBlank        = 45u;
    out->VSyncOffset   = 4u;
    out->VSyncWidth    = 5u;
    out->HSyncPositive = 1u;
    out->VSyncPositive = 1u;
}

int DpComputeLinkParams(
    const DP_EDID_MODE *mode,
    dp_u8 bpc,
    dp_u32 max_rate_mbps,
    dp_u8 max_lanes,
    DP_LINK_TIMING_PARAMS *out
) {
    static const dp_u32 kRates[4] = { 1620u, 2700u, 5400u, 8100u };
    if (!mode || !mode->Valid || !out || (bpc != 6u && bpc != 8u && bpc != 10u)) return 0;
    memset(out, 0, sizeof(*out));
    if (max_lanes == 0u || max_lanes > 4u) max_lanes = 4u;

    /* Required uncompressed video bandwidth in kbps (8b/10b effective link capacity = 80% of symbol rate):
     * req_kbps = pclk_khz * bpc * 3
     * cap_kbps = link_rate_mbps * 1000 * lanes * 8 / 10 = link_rate_mbps * 800 * lanes */
    dp_u64 req_kbps = (dp_u64)mode->PixelClockKhz * (dp_u64)bpc * 3ULL;
    dp_u32 chosen_rate = 0u;
    dp_u8  chosen_lanes = 0u;

    /* Prefer minimum link rate that fits within max_lanes with >= 2% margin */
    for (unsigned r = 0; r < 4u && chosen_rate == 0u; r++) {
        if (kRates[r] > max_rate_mbps) continue;
        dp_u8 lane_choices[3] = { 1u, 2u, 4u };
        for (unsigned li = 0; li < 3u; li++) {
            dp_u8 l = lane_choices[li];
            if (l > max_lanes) continue;
            dp_u64 cap_kbps = (dp_u64)kRates[r] * 800ULL * (dp_u64)l;
            if (cap_kbps * 98ULL >= req_kbps * 100ULL) {
                chosen_rate = kRates[r];
                chosen_lanes = l;
                break;
            }
        }
    }
    if (chosen_rate == 0u) return 0;

    /* Standard DP synchronous Mvid/Nvid: Nvid = 0x8000 (32768), link_sym_khz = rate_mbps * 100 */
    dp_u32 nvid = 0x8000u;
    dp_u32 link_sym_khz = chosen_rate * 100u;
    dp_u32 mvid = (dp_u32)(((dp_u64)mode->PixelClockKhz * (dp_u64)nvid + (link_sym_khz / 2u)) / link_sym_khz);

    /* Transfer Unit valid boundary (TU=64): valid_symbols = ceil(64 * req / cap) */
    dp_u64 cap_kbps = (dp_u64)chosen_rate * 800ULL * (dp_u64)chosen_lanes;
    dp_u32 valid_bd = (dp_u32)((64ULL * req_kbps + cap_kbps - 1ULL) / cap_kbps);
    if (valid_bd < 1u) valid_bd = 1u;
    if (valid_bd > 64u) valid_bd = 64u;

    out->LinkRateMbps      = chosen_rate;
    out->Lanes             = chosen_lanes;
    out->Mvid              = mvid;
    out->Nvid              = nvid;
    out->TuSize            = 64u;
    out->ValidBoundaryLink = valid_bd;
    out->DelayStartLink    = (dp_u32)((64u - valid_bd) + 1u);
    out->Feasible          = 1u;
    return 1;
}

int DpCheckCrDone(const dp_u8 lane_status[6], dp_u8 lanes) {
    if (!lane_status || lanes == 0u || lanes > 4u) return 0;
    for (dp_u8 i = 0; i < lanes; i++) {
        dp_u8 st = (dp_u8)((lane_status[i / 2u] >> ((i & 1u) ? 4u : 0u)) & 0x0Fu);
        if ((st & 0x01u) == 0u) return 0; /* CR_DONE bit 0 */
    }
    return 1;
}

int DpCheckEqDone(const dp_u8 lane_status[6], dp_u8 lanes) {
    if (!lane_status || lanes == 0u || lanes > 4u) return 0;
    if ((lane_status[2] & 0x01u) == 0u) return 0; /* INTERLANE_ALIGN_DONE */
    for (dp_u8 i = 0; i < lanes; i++) {
        dp_u8 st = (dp_u8)((lane_status[i / 2u] >> ((i & 1u) ? 4u : 0u)) & 0x0Fu);
        if ((st & 0x07u) != 0x07u) return 0; /* CR + EQ + SYMBOL_LOCKED */
    }
    return 1;
}

void DpExtractAdjustReq(const dp_u8 lane_status[6], dp_u8 lanes, dp_u8 vswing[4], dp_u8 preemph[4]) {
    if (!lane_status || !vswing || !preemph) return;
    for (dp_u8 i = 0; i < 4u; i++) { vswing[i] = 0u; preemph[i] = 0u; }
    if (lanes > 4u) lanes = 4u;
    /* DPCD 0x206 = lane_status[4] (lanes 0,1), DPCD 0x207 = lane_status[5] (lanes 2,3) */
    for (dp_u8 i = 0; i < lanes; i++) {
        dp_u8 req = (dp_u8)((lane_status[4u + (i / 2u)] >> ((i & 1u) ? 4u : 0u)) & 0x0Fu);
        dp_u8 vs  = (dp_u8)(req & 0x03u);
        dp_u8 pe  = (dp_u8)((req >> 2) & 0x03u);
        if (vs + pe > 3u) pe = (dp_u8)(3u - vs);
        vswing[i]  = vs;
        preemph[i] = pe;
    }
}

/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Portable VESA EDID 1.4 + CTA-861 Multi-Mode Parser for qcdxkm8750.sys & host tests. */
#pragma once

#include <stdint.h>

#define QCDX_MAX_PHYS_DP_MODES 32u

typedef struct {
    uint32_t HActive;
    uint32_t VActive;
    uint32_t HBlank;
    uint32_t HSyncOffset;
    uint32_t HSyncWidth;
    uint32_t VBlank;
    uint32_t VSyncOffset;
    uint32_t VSyncWidth;
    uint32_t HSyncPositive;
    uint32_t VSyncPositive;
    uint32_t PixelClockKhz;
    uint32_t RefreshHz;
} QCDX_DPU_DP_TIMING;

static __inline uint32_t QcdxEdidComputeRefreshHz(uint32_t pclkKhz, uint32_t htot, uint32_t vtot) {
    if (!pclkKhz || !htot || !vtot) return 0u;
    uint64_t denom = (uint64_t)htot * (uint64_t)vtot;
    return (uint32_t)(((uint64_t)pclkKhz * 1000ULL + denom / 2ULL) / denom);
}

static __inline uint32_t QcdxEdidMaxPclkKhzForLink(uint32_t maxRateMbps, uint32_t maxLanes) {
    if (!maxRateMbps) maxRateMbps = 5400u;
    if (!maxLanes || maxLanes > 4u) maxLanes = 2u;
    /* 8bpc RGB888 = 24 bits/pixel; 8b/10b effective capacity = rateMbps * 800 kbps * lanes.
     * Keep 2% TU margin: maxPclk = (rate * 800 * lanes * 98) / 2400. */
    uint64_t capKbps = (uint64_t)maxRateMbps * 800ULL * (uint64_t)maxLanes;
    return (uint32_t)((capKbps * 98ULL) / 2400ULL);
}

static __inline void QcdxEdidAddModeUnique(
    QCDX_DPU_DP_TIMING *modes,
    uint32_t *count,
    uint32_t maxModes,
    const QCDX_DPU_DP_TIMING *cand,
    uint32_t maxPclkKhz
) {
    if (!modes || !count || !cand || *count >= maxModes) return;
    if (cand->HActive < 640u || cand->HActive > 4096u ||
        cand->VActive < 480u || cand->VActive > 2160u ||
        cand->HBlank <= (cand->HSyncOffset + cand->HSyncWidth) ||
        cand->VBlank <= (cand->VSyncOffset + cand->VSyncWidth) ||
        cand->HSyncWidth == 0u || cand->VSyncWidth == 0u ||
        cand->PixelClockKhz < 20000u ||
        cand->RefreshHz < 24u || cand->RefreshHz > 144u) {
        return;
    }
    if (maxPclkKhz > 0u && cand->PixelClockKhz > maxPclkKhz) {
        return;
    }
    for (uint32_t i = 0u; i < *count; i++) {
        if (modes[i].HActive == cand->HActive && modes[i].VActive == cand->VActive) {
            uint32_t diff = (modes[i].RefreshHz > cand->RefreshHz)
                            ? (modes[i].RefreshHz - cand->RefreshHz)
                            : (cand->RefreshHz - modes[i].RefreshHz);
            if (diff <= 1u) {
                return; /* Already have higher-priority timing for this (W, H, Hz) */
            }
        }
    }
    modes[(*count)++] = *cand;
}

static __inline int QcdxEdidParseDtd(const uint8_t p[18], QCDX_DPU_DP_TIMING *out) {
    uint32_t pclk10 = (uint32_t)p[0] | ((uint32_t)p[1] << 8);
    if (pclk10 == 0u) return 0;
    if ((p[17] & 0x80u) != 0u) return 0; /* Skip interlaced DTDs */

    uint32_t hact = (uint32_t)p[2] | (((uint32_t)p[4] & 0xF0u) << 4);
    uint32_t hbl  = (uint32_t)p[3] | (((uint32_t)p[4] & 0x0Fu) << 8);
    uint32_t vact = (uint32_t)p[5] | (((uint32_t)p[7] & 0xF0u) << 4);
    uint32_t vbl  = (uint32_t)p[6] | (((uint32_t)p[7] & 0x0Fu) << 8);
    uint32_t hfp  = (uint32_t)p[8] | (((uint32_t)p[11] & 0xC0u) << 2);
    uint32_t hsw  = (uint32_t)p[9] | (((uint32_t)p[11] & 0x30u) << 4);
    uint32_t vfp  = ((uint32_t)p[10] >> 4) | (((uint32_t)p[11] & 0x0Cu) << 2);
    uint32_t vsw  = ((uint32_t)p[10] & 0x0Fu) | (((uint32_t)p[11] & 0x03u) << 4);
    if (hact < 640u || vact < 480u || hbl <= hfp + hsw || vbl <= vfp + vsw || !hsw || !vsw) {
        return 0;
    }

    uint32_t pclk = pclk10 * 10u;
    out->HActive       = hact;
    out->VActive       = vact;
    out->HBlank        = hbl;
    out->HSyncOffset   = hfp;
    out->HSyncWidth    = hsw;
    out->VBlank        = vbl;
    out->VSyncOffset   = vfp;
    out->VSyncWidth    = vsw;
    out->HSyncPositive = (p[17] & 0x02u) ? 1u : 0u;
    out->VSyncPositive = (p[17] & 0x04u) ? 1u : 0u;
    out->PixelClockKhz = pclk;
    out->RefreshHz     = QcdxEdidComputeRefreshHz(pclk, hact + hbl, vact + vbl);
    return (out->RefreshHz >= 24u && out->RefreshHz <= 144u) ? 1 : 0;
}

static __inline void QcdxEdidSynthCvtRb(uint32_t w, uint32_t h, uint32_t hz, QCDX_DPU_DP_TIMING *out) {
    out->HActive = w;
    out->VActive = h;
    out->RefreshHz = hz;
    if (w == 1920u && h == 1080u && hz == 60u) {
        out->HBlank = 280u; out->HSyncOffset = 88u; out->HSyncWidth = 44u;
        out->VBlank = 45u;  out->VSyncOffset = 4u;  out->VSyncWidth = 5u;
        out->HSyncPositive = 1u; out->VSyncPositive = 1u;
        out->PixelClockKhz = 148500u;
        return;
    }
    if (w == 1280u && h == 720u && hz == 60u) {
        out->HBlank = 370u; out->HSyncOffset = 110u; out->HSyncWidth = 40u;
        out->VBlank = 30u;  out->VSyncOffset = 5u;   out->VSyncWidth = 5u;
        out->HSyncPositive = 1u; out->VSyncPositive = 1u;
        out->PixelClockKhz = 74250u;
        return;
    }
    if (w == 640u && h == 480u && hz == 60u) {
        out->HBlank = 160u; out->HSyncOffset = 16u; out->HSyncWidth = 96u;
        out->VBlank = 45u;  out->VSyncOffset = 10u; out->VSyncWidth = 2u;
        out->HSyncPositive = 0u; out->VSyncPositive = 0u;
        out->PixelClockKhz = 25175u;
        return;
    }
    out->HBlank = 160u;
    out->HSyncOffset = 48u;
    out->HSyncWidth = 32u;
    out->VBlank = (h >= 1440u) ? 48u : 38u;
    out->VSyncOffset = 3u;
    out->VSyncWidth = 6u;
    out->HSyncPositive = 1u;
    out->VSyncPositive = 0u;
    out->PixelClockKhz = (uint32_t)(((uint64_t)(w + out->HBlank) * (uint64_t)(h + out->VBlank) *
                                     (uint64_t)hz + 500ULL) / 1000ULL);
}

static __inline int QcdxEdidLookupCtaVic(uint8_t vic, QCDX_DPU_DP_TIMING *out) {
    typedef struct {
        uint8_t Vic;
        uint16_t W, H, HBl, HFp, HSw, VBl, VFp, VSw;
        uint8_t HPol, VPol, Hz;
        uint32_t Pclk;
    } QCDX_CTA_VIC_ENTRY;

    static const QCDX_CTA_VIC_ENTRY kVics[] = {
        {   1u,  640u,  480u,  160u,   16u,  96u,  45u, 10u,  2u, 0u, 0u,  60u,  25175u },
        {   2u,  720u,  480u,  138u,   16u,  62u,  45u,  9u,  6u, 0u, 0u,  60u,  27000u },
        {   3u,  720u,  480u,  138u,   16u,  62u,  45u,  9u,  6u, 0u, 0u,  60u,  27000u },
        {   4u, 1280u,  720u,  370u,  110u,  40u,  30u,  5u,  5u, 1u, 1u,  60u,  74250u },
        {  16u, 1920u, 1080u,  280u,   88u,  44u,  45u,  4u,  5u, 1u, 1u,  60u, 148500u },
        {  19u, 1280u,  720u,  700u,  440u,  40u,  30u,  5u,  5u, 1u, 1u,  50u,  74250u },
        {  31u, 1920u, 1080u,  720u,  528u,  44u,  45u,  4u,  5u, 1u, 1u,  50u, 148500u },
        {  32u, 1920u, 1080u,  830u,  638u,  44u,  45u,  4u,  5u, 1u, 1u,  24u,  74250u },
        {  33u, 1920u, 1080u,  720u,  528u,  44u,  45u,  4u,  5u, 1u, 1u,  25u,  74250u },
        {  34u, 1920u, 1080u,  280u,   88u,  44u,  45u,  4u,  5u, 1u, 1u,  30u,  74250u },
        {  63u, 1920u, 1080u,  280u,   88u,  44u,  45u,  4u,  5u, 1u, 1u, 120u, 297000u },
        {  64u, 1920u, 1080u,  720u,  528u,  44u,  45u,  4u,  5u, 1u, 1u, 100u, 297000u },
        {  93u, 3840u, 2160u, 1660u, 1276u,  88u,  90u,  8u, 10u, 1u, 1u,  24u, 297000u },
        {  94u, 3840u, 2160u, 1440u, 1056u,  88u,  90u,  8u, 10u, 1u, 1u,  25u, 297000u },
        {  95u, 3840u, 2160u,  560u,  176u,  88u,  90u,  8u, 10u, 1u, 1u,  30u, 297000u },
        {  96u, 3840u, 2160u, 1440u, 1056u,  88u,  90u,  8u, 10u, 1u, 1u,  50u, 594000u },
        {  97u, 3840u, 2160u,  560u,  176u,  88u,  90u,  8u, 10u, 1u, 1u,  60u, 594000u },
        {  98u, 4096u, 2160u, 1404u, 1020u,  88u,  90u,  8u, 10u, 1u, 1u,  24u, 297000u },
        { 100u, 4096u, 2160u,  304u,   88u,  88u,  90u,  8u, 10u, 1u, 1u,  30u, 297000u },
        { 102u, 4096u, 2160u,  304u,   88u,  88u,  90u,  8u, 10u, 1u, 1u,  60u, 594000u },
    };
    for (uint32_t i = 0u; i < (uint32_t)(sizeof(kVics) / sizeof(kVics[0])); i++) {
        if (kVics[i].Vic == vic) {
            out->HActive       = kVics[i].W;
            out->VActive       = kVics[i].H;
            out->HBlank        = kVics[i].HBl;
            out->HSyncOffset   = kVics[i].HFp;
            out->HSyncWidth    = kVics[i].HSw;
            out->VBlank        = kVics[i].VBl;
            out->VSyncOffset   = kVics[i].VFp;
            out->VSyncWidth    = kVics[i].VSw;
            out->HSyncPositive = kVics[i].HPol;
            out->VSyncPositive = kVics[i].VPol;
            out->RefreshHz     = kVics[i].Hz;
            out->PixelClockKhz = kVics[i].Pclk;
            return 1;
        }
    }
    return 0;
}

/*
 * Parse all progressive modes from a 128/256-byte EDID into outModes[0..maxModes-1],
 * filtered by maxPclkKhz (0 = no filter). Preferred timing is placed at index 0.
 */
static __inline uint32_t QcdxEdidExtractModes(
    const uint8_t *edid,
    uint32_t edidLen,
    uint32_t maxPclkKhz,
    QCDX_DPU_DP_TIMING *outModes,
    uint32_t maxModes
) {
    uint32_t count = 0u;
    if (!edid || edidLen < 128u || !outModes || !maxModes) return 0u;

    /* Validate Block 0 header + checksum */
    static const uint8_t kHdr[8] = { 0x00u, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0x00u };
    for (uint32_t i = 0u; i < 8u; i++) {
        if (edid[i] != kHdr[i]) return 0u;
    }
    uint8_t sum0 = 0u;
    for (uint32_t i = 0u; i < 128u; i++) sum0 = (uint8_t)(sum0 + edid[i]);
    if (sum0 != 0u) return 0u;

    /* 1. Block 0 DTDs (offsets 54, 72, 90, 108) */
    for (uint32_t d = 0u; d < 4u; d++) {
        QCDX_DPU_DP_TIMING t;
        if (QcdxEdidParseDtd(edid + 54u + d * 18u, &t)) {
            QcdxEdidAddModeUnique(outModes, &count, maxModes, &t, maxPclkKhz);
        }
    }

    /* 2. Block 1 CTA-861 Extension (if present & valid checksum) */
    if (edidLen >= 256u && edid[128] == 0x02u) {
        uint8_t sum1 = 0u;
        for (uint32_t i = 128u; i < 256u; i++) sum1 = (uint8_t)(sum1 + edid[i]);
        uint8_t dtdOff = edid[130];
        if (sum1 == 0u && dtdOff >= 4u && dtdOff <= 127u) {
            /* 2a. CTA-861 DTDs */
            for (uint32_t off = 128u + (uint32_t)dtdOff; off + 18u <= 255u; off += 18u) {
                if (edid[off] == 0u && edid[off + 1u] == 0u) break;
                QCDX_DPU_DP_TIMING t;
                if (QcdxEdidParseDtd(edid + off, &t)) {
                    QcdxEdidAddModeUnique(outModes, &count, maxModes, &t, maxPclkKhz);
                }
            }
            /* 2b. CTA-861 Data Blocks -> Video Data Block (tag 2) VICs */
            uint32_t pos = 132u;
            uint32_t end = 128u + (uint32_t)dtdOff;
            while (pos < end) {
                uint8_t hdr = edid[pos++];
                uint8_t tag = (uint8_t)((hdr >> 5) & 0x07u);
                uint8_t len = (uint8_t)(hdr & 0x1Fu);
                if (pos + len > end) break;
                if (tag == 2u) {
                    for (uint32_t k = 0u; k < len; k++) {
                        uint8_t raw = edid[pos + k];
                        uint8_t vic = (raw >= 129u && raw <= 192u) ? (uint8_t)(raw & 0x7Fu) : raw;
                        QCDX_DPU_DP_TIMING t;
                        if (QcdxEdidLookupCtaVic(vic, &t)) {
                            QcdxEdidAddModeUnique(outModes, &count, maxModes, &t, maxPclkKhz);
                        }
                    }
                }
                pos += len;
            }
        }
    }

    /* 3. Block 0 Standard Timings (edid[38..53], 8 pairs) */
    for (uint32_t s = 0u; s < 8u; s++) {
        uint8_t b0 = edid[38u + s * 2u];
        uint8_t b1 = edid[39u + s * 2u];
        if ((b0 == 0x01u && b1 == 0x01u) || (b0 == 0x00u && b1 == 0x00u) ||
            (b0 == 0x20u && b1 == 0x20u)) {
            continue;
        }
        uint32_t w = ((uint32_t)b0 + 31u) * 8u;
        uint32_t aspect = (uint32_t)(b1 >> 6) & 3u;
        uint32_t h = (aspect == 0u) ? ((w * 10u) / 16u) :
                     (aspect == 1u) ? ((w * 3u) / 4u) :
                     (aspect == 2u) ? ((w * 4u) / 5u) : ((w * 9u) / 16u);
        uint32_t hz = (uint32_t)(b1 & 0x3Fu) + 60u;
        QCDX_DPU_DP_TIMING t;
        QcdxEdidSynthCvtRb(w, h, hz, &t);
        QcdxEdidAddModeUnique(outModes, &count, maxModes, &t, maxPclkKhz);
    }

    /* 4. Block 0 Established Timings (edid[35..37]) */
    uint8_t et1 = edid[35], et2 = edid[36];
    struct { uint8_t Byte; uint8_t Mask; uint16_t W, H; uint8_t Hz; } kEst[] = {
        { 1u, 0x01u,  800u,  600u, 60u },
        { 2u, 0x40u,  800u,  600u, 75u },
        { 2u, 0x08u, 1024u,  768u, 60u },
        { 2u, 0x02u, 1024u,  768u, 75u },
        { 2u, 0x01u, 1280u, 1024u, 75u },
        { 1u, 0x20u,  640u,  480u, 60u },
        { 1u, 0x04u,  640u,  480u, 75u },
    };
    for (uint32_t i = 0u; i < (uint32_t)(sizeof(kEst) / sizeof(kEst[0])); i++) {
        uint8_t val = (kEst[i].Byte == 1u) ? et1 : et2;
        if ((val & kEst[i].Mask) != 0u) {
            QCDX_DPU_DP_TIMING t;
            QcdxEdidSynthCvtRb(kEst[i].W, kEst[i].H, kEst[i].Hz, &t);
            QcdxEdidAddModeUnique(outModes, &count, maxModes, &t, maxPclkKhz);
        }
    }

    /* Guarantee at least 1080p60 / 720p60 if high-res EDID modes all exceeded narrow link */
    if (count == 0u) {
        QCDX_DPU_DP_TIMING fb;
        QcdxEdidSynthCvtRb(1920u, 1080u, 60u, &fb);
        QcdxEdidAddModeUnique(outModes, &count, maxModes, &fb, maxPclkKhz);
        QcdxEdidSynthCvtRb(1280u, 720u, 60u, &fb);
        QcdxEdidAddModeUnique(outModes, &count, maxModes, &fb, maxPclkKhz);
    }

    return count;
}

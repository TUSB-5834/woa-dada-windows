#pragma once

#define DADA_COLOR_MAGIC   0x43444144u /* 'DADC' */
#define DADA_STATUS_MAGIC  0x53444144u /* 'DADS' */
#define DADA_COLOR_VERSION 1u

#define DADA_COLOR_FLAG_LUT3D      (1u << 0)
#define DADA_COLOR_FLAG_IGC        (1u << 1)
#define DADA_COLOR_FLAG_MATRIX     (1u << 2)
#define DADA_COLOR_FLAG_DITHER     (1u << 3)
#define DADA_COLOR_FLAG_VIDEO_HBM  (1u << 5)
#define DADA_COLOR_FLAG_DC_DIM     (1u << 6)
#define DADA_COLOR_FLAG_AUTO_IGC   (1u << 7)

#define DADA_LUT3D_ENTRIES 4913u /* 17 * 17 * 17 */
#define DADA_IGC_ENTRIES   257u  /* 0..256 */

typedef struct {
    ULONG Magic;
    ULONG Version;
    ULONG Generation;
    ULONG Flags;
    ULONG ColorPreset;
    ULONG VideoStyle;
    ULONG Vsdr2HdrLevel;
    ULONG ReservedHdrNits;
    ULONG VideoBoostPct;
    ULONG ColorTempK;
    ULONG SaturationPct;
    ULONG Reserved[5];
    ULONG ReservedMatrix0[12];
    /* IEEE-754 float bit patterns (stored as ULONG to keep kernel FPU-free).
       SdrMatrix: 3x4 rows [r0..r2,0, g0..g2,0, b0..b2,0] */
    ULONG SdrMatrix[12];
    ULONG IgcLut[DADA_IGC_ENTRIES];
    ULONG Lut3D[DADA_LUT3D_ENTRIES];
} DADA_COLOR_CONFIG;

typedef struct {
    ULONG Magic;
    ULONG Version;
    ULONG AppliedGeneration;
    ULONG Reserved0;
    ULONG ScanoutFormat;
    ULONG Reserved1;
    ULONG BrightnessPct;
    ULONG PanelDbv;
    ULONG HbmActive;
    ULONG DcDimmingActive;
    ULONG ActiveFlags;
    ULONG EffectivePeakNits;
    ULONG ColorPreset;
    ULONG VideoStyle;
    ULONG ComputeActive;
    ULONG ComputeFaults;
} DADA_COLOR_STATUS;

static __inline VOID DadaColorInitDefault(DADA_COLOR_CONFIG *cfg) {
    RtlZeroMemory(cfg, sizeof(*cfg));
    cfg->Magic = DADA_COLOR_MAGIC;
    cfg->Version = DADA_COLOR_VERSION;
    cfg->Generation = 0u;
    cfg->Flags = DADA_COLOR_FLAG_DITHER;
    cfg->ColorTempK = 6500u;
    cfg->SaturationPct = 100u;
    cfg->SdrMatrix[0]  = 0x3f800000u; /* 1.0f */
    cfg->SdrMatrix[5]  = 0x3f800000u; /* 1.0f */
    cfg->SdrMatrix[10] = 0x3f800000u; /* 1.0f */
    for (ULONG i = 0; i < DADA_IGC_ENTRIES; i++) {
        cfg->IgcLut[i] = (i * 65535u + 128u) / 256u;
    }
    for (ULONG r = 0; r < 17u; r++) {
        ULONG rv = ((r * 1023u + 8u) / 16u) << 20;
        for (ULONG g = 0; g < 17u; g++) {
            ULONG gv = ((g * 1023u + 8u) / 16u) << 10;
            for (ULONG b = 0; b < 17u; b++) {
                ULONG bv = (b * 1023u + 8u) / 16u;
                cfg->Lut3D[r * 289u + g * 17u + b] = rv | gv | bv;
            }
        }
    }
}

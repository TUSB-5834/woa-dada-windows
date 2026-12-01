#pragma once

#define DADA_COLOR_MAGIC   0x43444144u /* 'DADC' */
#define DADA_STATUS_MAGIC  0x53444144u /* 'DADS' */
#define DADA_COLOR_VERSION 1u

#define DADA_COLOR_FLAG_LUT3D      (1u << 0)
#define DADA_COLOR_FLAG_IGC        (1u << 1)
#define DADA_COLOR_FLAG_MATRIX     (1u << 2)
#define DADA_COLOR_FLAG_DITHER     (1u << 3)
#define DADA_COLOR_FLAG_HDR_HBM    (1u << 4)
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
    ULONG HdrMaxNits;
    ULONG VideoBoostPct;
    ULONG ColorTempK;
    ULONG SaturationPct;
    ULONG Reserved[5];
    /* IEEE-754 float bit patterns (stored as ULONG to keep kernel FPU-free).
       HdrMatrix: 3x4 rows [m0.x,m0.y,m0.z,rolloff, m1.x,m1.y,m1.z,knee, m2.x,m2.y,m2.z,0]
       SdrMatrix: 3x4 rows [r0..r2,0, g0..g2,0, b0..b2,0] */
    ULONG HdrMatrix[12];
    ULONG SdrMatrix[12];
    ULONG IgcLut[DADA_IGC_ENTRIES];
    ULONG Lut3D[DADA_LUT3D_ENTRIES];
} DADA_COLOR_CONFIG;

typedef struct {
    ULONG Magic;
    ULONG Version;
    ULONG AppliedGeneration;
    ULONG HdrActive;
    ULONG ScanoutFormat;
    ULONG SdrWhiteLevel;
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

/* IEEE-754 float bit patterns for exact Linear BT.709 (scRGB) -> Xiaomi 15 native panel D65:
   R: [0.742134, 0.225290, 0.032577], rolloff = 0.50
   G: [0.036601, 0.913410, 0.011324], knee    = 0.72
   B: [0.014685, 0.069729, 0.794890], unused  = 0.00 */
static __inline VOID DadaColorInitDefault(DADA_COLOR_CONFIG *cfg) {
    RtlZeroMemory(cfg, sizeof(*cfg));
    cfg->Magic = DADA_COLOR_MAGIC;
    cfg->Version = DADA_COLOR_VERSION;
    cfg->Generation = 0u;
    cfg->Flags = DADA_COLOR_FLAG_DITHER | DADA_COLOR_FLAG_HDR_HBM;
    cfg->HdrMaxNits = 1600u;
    cfg->ColorTempK = 6500u;
    cfg->SaturationPct = 100u;
    cfg->HdrMatrix[0]  = 0x3f3dfc7eu; /* 0.742134f */
    cfg->HdrMatrix[1]  = 0x3e66b26cu; /* 0.225290f */
    cfg->HdrMatrix[2]  = 0x3d056f76u; /* 0.032577f */
    cfg->HdrMatrix[3]  = 0x3f000000u; /* 0.50f rolloff */
    cfg->HdrMatrix[4]  = 0x3d15eaeeu; /* 0.036601f */
    cfg->HdrMatrix[5]  = 0x3f69d53du; /* 0.913410f */
    cfg->HdrMatrix[6]  = 0x3c39884cu; /* 0.011324f */
    cfg->HdrMatrix[7]  = 0x3f3851ecu; /* 0.72f knee */
    cfg->HdrMatrix[8]  = 0x3c70995bu; /* 0.014685f */
    cfg->HdrMatrix[9]  = 0x3d8ece14u; /* 0.069729f */
    cfg->HdrMatrix[10] = 0x3f4b7de9u; /* 0.794890f */
    cfg->HdrMatrix[11] = 0x00000000u;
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

/* Kernel FPU-free conversion of positive rational num/den to IEEE-754 float bits. */
static __inline ULONG DadaRationalToFloatBits(ULONG num, ULONG den) {
    if (!num || !den) return 0u;
    ULONGLONG n = num, d = den;
    LONG exp = 127;
    while (n < d) { n <<= 1; exp--; if (exp <= 0) return 0u; }
    while (n >= (d << 1)) { d <<= 1; exp++; if (exp >= 255) return 0x7f800000u; }
    /* Now 1.0 <= n/d < 2.0. Extract 23 mantissa bits with round-to-nearest. */
    ULONGLONG rem = n - d;
    ULONGLONG mant = ((rem << 24) + (d >> 1)) / d;
    mant >>= 1;
    if (mant >= (1ULL << 23)) { mant = 0; exp++; }
    if (exp >= 255) return 0x7f800000u;
    return ((ULONG)exp << 23) | ((ULONG)mant & 0x7fffffu);
}

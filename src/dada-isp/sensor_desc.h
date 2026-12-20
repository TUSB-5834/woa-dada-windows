/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Portable C11 4-lens hardware topology descriptors, DSRG/DSR2 sensor register
 * table parser/validator, CSIPHY/CSID/TFE parameter builders, and built-in
 * fallback register tables for Xiaomi 15 (dada, SM8750-AB).
 */
#pragma once

#include <stdint.h>
#include <stddef.h>
#include "hfi_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Canonical 4-lens indices (matches SPEC.md §4.1.1 & §4.3) */
typedef enum _DADA_LENS_ID {
    DADA_LENS_WIDE   = 0u, /* OVX9100, CCI0 M1, CSIPHY3 (C-PHY), CSID0 -> MC_TFE0 */
    DADA_LENS_TELE3X = 1u, /* S5KJN5,  CCI1 M0, CSIPHY1 (D-PHY), CSID1 -> MC_TFE1 */
    DADA_LENS_ULTRA  = 2u, /* S5KJN1,  QUPv3_2 SE0, CSIPHY2 (D-PHY), CSID2 -> MC_TFE2 */
    DADA_LENS_FRONT  = 3u, /* OV32B40, QUPv3_2 SE1, CSIPHY4 (D-PHY), CSID0/Lite1 -> MC_TFE0/IFE-Lite1 */
    DADA_LENS_COUNT  = 4u
} DADA_LENS_ID;

typedef enum _DADA_BUS_TYPE {
    DADA_BUS_CCI0_M1  = 0u, /* 0x0AC7B000 master 1 */
    DADA_BUS_CCI1_M0  = 1u, /* 0x0AC7C000 master 0 */
    DADA_BUS_QUP2_SE0 = 2u, /* 0x00880000 QUPv3_2 SE0 GENI I2C */
    DADA_BUS_QUP2_SE1 = 3u, /* 0x00884000 QUPv3_2 SE1 GENI I2C */
    DADA_BUS_COUNT    = 4u
} DADA_BUS_TYPE;

typedef enum _DADA_PHY_TYPE {
    DADA_PHY_DPHY = 0u, /* 2-phase D-PHY */
    DADA_PHY_CPHY = 1u  /* 3-phase C-PHY */
} DADA_PHY_TYPE;

typedef enum _DADA_BAYER_ORDER {
    DADA_BAYER_RGGB = 0u,
    DADA_BAYER_GRBG = 1u,
    DADA_BAYER_BGGR = 2u,
    DADA_BAYER_GBRG = 3u
} DADA_BAYER_ORDER;

typedef enum _DADA_ACTUATOR_TYPE {
    DADA_ACTUATOR_NONE    = 0u,
    DADA_ACTUATOR_AK7316  = 1u,
    DADA_ACTUATOR_GT9764V = 2u
} DADA_ACTUATOR_TYPE;

typedef enum _DADA_OIS_TYPE {
    DADA_OIS_NONE         = 0u,
    DADA_OIS_SSC_APOIS    = 1u, /* AK7323 owned by SSC/ADSP SEE (do NOT touch Apps QUP) */
    DADA_OIS_APPS_BU24619 = 2u  /* BU24619 Apps-direct on CCI1 M0 */
} DADA_OIS_TYPE;

typedef enum _DADA_LENS_PANEL {
    DADA_LENS_PANEL_BACK  = 0u,
    DADA_LENS_PANEL_FRONT = 1u
} DADA_LENS_PANEL;

typedef enum _DADA_REG_SECTION {
    DADA_REG_SEC_INIT = 0u,
    DADA_REG_SEC_MODE = 1u,
    DADA_REG_SEC_ON   = 2u,
    DADA_REG_SEC_OFF  = 3u
} DADA_REG_SECTION;

/* Versioned DSR2 binary sensor register table ('DSR2' = 0x32525344) */
#define DADA_SENSOR_REG_BIN_V2_MAGIC    0x32525344u /* 'DSR2' */
#define DADA_SENSOR_REG_BIN_V2_VERSION  1u

#define DADA_REG_VAL_WIDTH_8            1u
#define DADA_REG_VAL_WIDTH_16           2u

#define DADA_DSR2_FLAG_16BIT_VAL        (1u << 0)
#define DADA_DSR2_FLAG_SKEW_CAL         (1u << 1)

#define DADA_SENSOR_MAX_REG_ENTRIES     65536u
#define DADA_SENSOR_MAX_REG_BLOB_BYTES  (512u * 1024u)

#pragma pack(push, 1)
typedef struct _DADA_SENSOR_REG_V2_HDR {
    uint32_t magic;          /* 'DSR2' (0x32525344) */
    uint16_t version;        /* DADA_SENSOR_REG_BIN_V2_VERSION (1) */
    uint16_t flags;          /* DADA_DSR2_FLAG_* */
    uint8_t  val_width;      /* Default entry value width: 1 (8-bit) or 2 (16-bit) */
    uint8_t  bayer_order;    /* DADA_BAYER_ORDER (0=R,1=GR,2=B,3=GB) */
    uint8_t  phy_type;       /* DADA_PHY_TYPE (0=D-PHY, 1=C-PHY) */
    uint8_t  lanes;          /* 1..4 */
    uint16_t width;          /* Output active width in pixels */
    uint16_t height;         /* Output active height in lines */
    uint32_t stride;         /* 16-byte aligned line stride in bytes */
    uint32_t data_rate_mbps; /* Per-lane Mbps (D-PHY) or Msps/trio base (C-PHY) */
    uint32_t settle_cnt;     /* CSIPHY settle count (0 = driver default) */
    uint16_t init_count;
    uint16_t mode_count;
    uint16_t on_count;
    uint16_t off_count;
    uint8_t  mipi_dt;        /* MIPI CSI-2 data type (0 -> 0x2B RAW10) */
    uint8_t  mipi_vc;        /* MIPI CSI-2 virtual channel (0..31) */
    uint16_t reserved;
} DADA_SENSOR_REG_V2_HDR;

typedef struct _DADA_SENSOR_REG_V2_ENTRY {
    uint16_t addr;
    uint16_t val;            /* 8-bit value in low byte, or 16-bit big-endian value */
    uint8_t  val_bytes;      /* 0 = inherit hdr->val_width, 1 = 8-bit, 2 = 16-bit */
    uint8_t  delay_ms;
} DADA_SENSOR_REG_V2_ENTRY;
#pragma pack(pop)

_Static_assert(sizeof(DADA_SENSOR_REG_V2_HDR) == 40u, "DADA_SENSOR_REG_V2_HDR size mismatch");
_Static_assert(sizeof(DADA_SENSOR_REG_V2_ENTRY) == 6u, "DADA_SENSOR_REG_V2_ENTRY size mismatch");

/* Unified normalized register operation */
typedef struct _DADA_SENSOR_REG_OP {
    uint16_t addr;
    uint16_t val;
    uint8_t  val_bytes; /* 1 or 2 */
    uint8_t  delay_ms;
} DADA_SENSOR_REG_OP;

typedef struct _DADA_SENSOR_MODE_INFO {
    uint16_t width;
    uint16_t height;
    uint32_t stride;
    uint32_t frame_bytes;
    uint32_t data_rate_mbps;
    uint32_t settle_cnt;
    uint8_t  bayer_order;
    uint8_t  phy_type;
    uint8_t  lanes;
    uint8_t  val_width;
    uint8_t  mipi_dt;
    uint8_t  mipi_vc;
    uint8_t  skew_cal_en;
    uint8_t  is_fallback;
} DADA_SENSOR_MODE_INFO;

typedef struct _DADA_PARSED_REG_BLOB {
    uint32_t              magic; /* 'DSRG', 'DSR2', or 0 for built-in fallback */
    DADA_SENSOR_MODE_INFO mode;
    uint32_t              init_count;
    uint32_t              mode_count;
    uint32_t              on_count;
    uint32_t              off_count;
    const uint8_t        *raw_blob;
    uint32_t              raw_blob_bytes;
    const DADA_SENSOR_REG_OP *fallback_init;
    const DADA_SENSOR_REG_OP *fallback_mode;
    const DADA_SENSOR_REG_OP *fallback_on;
    const DADA_SENSOR_REG_OP *fallback_off;
} DADA_PARSED_REG_BLOB;

/* Hardware power, clock, GPIO, bus, PHY, CSID, and TFE topology descriptors */
#define DADA_MAX_SENSOR_RAILS 8u

typedef struct _DADA_REGULATOR_DESC {
    const char *name;               /* cmd-db resource name (e.g. "bobb2", "ldob10") */
    uint32_t    mv;                 /* Target voltage in mV */
    uint8_t     post_delay_ms;      /* Power-up settle delay after enabling rail */
    uint8_t     restore_on_release; /* 0 = keep active (shared rails like ldof1/ldog3) */
    uint16_t    reserved;
} DADA_REGULATOR_DESC;

typedef struct _DADA_QUP_SE_DESC {
    uint64_t se_phys;         /* 0x00880000 (SE0) or 0x00884000 (SE1) */
    uint32_t se_size;         /* 0x4000 */
    uint32_t se_index;        /* 0 or 1 */
    uint32_t gcc_vote_reg;    /* 0x00052010 */
    uint32_t gcc_vote_mask;   /* CORE|S_AHB|M_AHB|CORE_2X|S0(or S1) */
    uint32_t gcc_se_vote_bit; /* BIT(4) for SE0, BIT(5) for SE1 */
    uint32_t gcc_halt_core;   /* 0x232A0 */
    uint32_t gcc_halt_s_ahb;  /* 0x2329C */
    uint32_t gcc_halt_m_ahb;  /* 0x23298 */
    uint32_t gcc_halt_se;     /* 0x1E004 (SE0) or 0x1E140 (SE1) */
    uint32_t gcc_rcg_cmd;     /* 0x1E014 (SE0) or 0x1E150 (SE1) */
} DADA_QUP_SE_DESC;

typedef struct _DADA_CSIPHY_DESC {
    uint64_t mmio_phys;       /* 0x0ADAB000/0x0ADAD000/0x0ADAF000/0x0ADB1000 */
    uint32_t mmio_size;       /* 0x2000 */
    uint32_t index;           /* 1..4 */
    uint8_t  phy_type;        /* DADA_PHY_DPHY or DADA_PHY_CPHY */
    uint8_t  lanes;           /* 3 (C-PHY) or 4 (D-PHY) */
    uint16_t lane_assign;     /* 0x0210 (C-PHY) or 0x3210 (D-PHY) */
    uint32_t timer_rcg_off;   /* CAMCC csiNphytimer_clk_src */
    uint32_t timer_cbcr_off;  /* CAMCC csiNphytimer_clk */
    uint32_t phy_cbcr_off;    /* CAMCC csiphyN_clk */
    uint32_t default_rate_mbps;
    uint32_t default_settle_cnt;
    DADA_REGULATOR_DESC rails[2]; /* ldof1/ldoi3 (0.88V) + ldog3 (1.2V) */
} DADA_CSIPHY_DESC;

typedef struct _DADA_CSID_DESC {
    uint64_t mmio_phys;         /* 0x0AD27000/0x0AD2A000/0x0AD2D000 */
    uint32_t mmio_size;         /* 0x3000 */
    uint32_t index;             /* 0..2 */
    uint32_t expected_version;  /* 0x30000006 */
    uint32_t cphy_rx_rcg_off;   /* 0x11068 */
    uint32_t csid_rcg_off;      /* 0x112C0 */
    uint32_t cphy_rx_cbcr_off;  /* 0x10020 */
    uint32_t csid_cbcr_off;     /* 0x112D8 */
    /* Optional IFE-Lite / CSID-Lite alternative DT node metadata */
    uint64_t lite_mmio_phys;    /* 0x0AD6D000 (Lite0) or 0x0AD72000 (Lite1) or 0 */
    uint32_t lite_mmio_size;    /* 0x2800 */
    uint32_t lite_index;        /* 3 or 4 */
} DADA_CSID_DESC;

typedef struct _DADA_TFE_DESC {
    uint64_t mmio_phys;         /* 0x0AC86000/0x0AC96000/0x0ACA6000 */
    uint32_t mmio_size;         /* 0x10000 */
    uint32_t index;             /* 0..2 */
    uint32_t expected_version;  /* 0x10000000 */
    uint32_t gdsc_off;          /* 0x11004 / 0x11084 / 0x110EC */
    uint32_t pll_off;           /* 0x3000 / 0x4000 / 0x5000 */
    uint32_t rcg_off;           /* 0x11018 / 0x11098 / 0x11100 */
    uint32_t main_cbcr_off;
    uint32_t rt_main_cbcr_off;
    uint32_t bayer_cbcr_off;
    uint32_t rt_bayer_cbcr_off;
    uint32_t main_ahb_cbcr_off;
    uint32_t bayer_ahb_cbcr_off;
} DADA_TFE_DESC;

typedef struct _DADA_LENS_DESC {
    uint32_t    lens_id;          /* DADA_LENS_ID */
    uint32_t    dt_cell_index;    /* DT cell-index: 0=Wide, 3=Tele3x, 2=Ultra, 1=Front */
    const char *name;             /* Short canonical name */
    const char *sensor_model;     /* "OVX9100", "S5KJN5", "S5KJN1", "OV32B40" */
    const char *reg_blob_name;    /* File name under C:\ProgramData\Dada\Isp\ */

    DADA_BUS_TYPE bus_type;
    uint64_t    ctrl_mmio_phys;   /* CCI0/1 or QUPv3_2 SE0/1 physical base */
    uint32_t    ctrl_mmio_size;
    uint8_t     cci_master;       /* 0 or 1 (for CCI) */
    uint8_t     slave_addr_7bit;
    uint8_t     alt_slave_addr_7bit; /* 0 if none */
    uint8_t     reg_val_width;    /* 1 (8-bit) or 2 (16-bit) */
    uint32_t    sda_gpio;
    uint32_t    scl_gpio;
    uint32_t    i2c_tlmm_ctl_low10;

    uint16_t    chip_id_reg;
    uint16_t    expected_chip_id;
    uint16_t    alt_chip_id;      /* 0 if single ID */
    uint8_t     chip_id_bytes;    /* 2 */
    uint8_t     eeprom_slave_7bit;
    uint16_t    eeprom_size_bytes;

    uint32_t    mclk_gpio;
    uint32_t    mclk_tlmm_ctl_low10;
    uint32_t    mclk_rcg_off;     /* relative to CAM_MCLKCC 0x01760000 */
    uint32_t    mclk_cbcr_off;

    uint32_t    reset_gpio;
    uint8_t     has_avdd_gpio;
    uint32_t    avdd_gpio;
    uint8_t     avdd_rail_insert_idx; /* Power-up step index where avdd_gpio is asserted */
    uint8_t     rail_count;
    DADA_REGULATOR_DESC rails[DADA_MAX_SENSOR_RAILS];

    DADA_CSIPHY_DESC csiphy;
    DADA_CSID_DESC   csid;
    DADA_TFE_DESC    tfe;

    DADA_ACTUATOR_TYPE actuator_type;
    uint8_t     actuator_addr_7bit;
    DADA_OIS_TYPE ois_type;
    uint8_t     ois_addr_7bit;
    DADA_LENS_PANEL panel;
    uint16_t    sensor_orientation_deg; /* 90 = Back, 270 = Front */

    uint16_t    default_width;
    uint16_t    default_height;
    uint32_t    default_stride;
    uint8_t     default_bayer_order;
    uint8_t     default_mipi_dt;
    uint16_t    exp_reg;          /* Coarse integration time reg (0 -> 0x0202 default for 16-bit) */
    uint16_t    gain_reg;         /* Analog gain reg (0 -> 0x0204 default for 16-bit) */
} DADA_LENS_DESC;

/* D-PHY CSIPHY v2.3.0 register element (mirrors PHY_REG in qcom-cam/csiphy-regs.h) */
typedef struct _DADA_CSIPHY_REG_OP {
    uint32_t addr;
    uint32_t value;
    uint32_t delay_us;
    uint32_t kind; /* 0=default, 1=settle_lo, 2=settle_hi, 3=skip, 4=skew_cal */
} DADA_CSIPHY_REG_OP;

/* Descriptor accessors & validators */
const DADA_LENS_DESC   *DadaSensorGetLensDesc(uint32_t lens_id);
const DADA_QUP_SE_DESC *DadaSensorGetQupSeDesc(DADA_BUS_TYPE bus_type);
const char             *DadaSensorGetRegBlobName(uint32_t lens_id, uint32_t width, uint32_t height, uint32_t fps);
int DadaSensorValidateAllDescs(void);

/* AE register value computation across all 4 sensors (returns 0 on success) */
int DadaSensorComputeAeRegValues(uint32_t lens_id, uint32_t exposure_lines, uint32_t gain_q8,
                                 uint16_t *out_exp_reg, uint16_t *out_exp_val,
                                 uint16_t *out_gain_reg, uint16_t *out_gain_val,
                                 uint8_t *out_reg_val_bytes);

/* DSRG ('DSRG') and DSR2 ('DSR2') register blob parser & built-in fallback */
int DadaSensorParseRegBlob(const uint8_t *blob, uint32_t blob_bytes,
                           const DADA_LENS_DESC *lens, DADA_PARSED_REG_BLOB *out);
int DadaSensorGetRegOp(const DADA_PARSED_REG_BLOB *parsed, DADA_REG_SECTION section,
                       uint32_t index, DADA_SENSOR_REG_OP *out_op);
int DadaSensorGetBuiltinFallback(uint32_t lens_id, DADA_PARSED_REG_BLOB *out);

/* Portable CCI & CSID/CSIPHY encoding helpers */
uint32_t DadaCciEncodeWrite16x16(uint8_t slave7, uint16_t reg_addr, uint16_t value,
                                 uint32_t out_words[6]);
uint32_t DadaCciEncodeWriteBurst16(uint8_t slave7, uint16_t start_addr,
                                   const uint16_t *values, uint32_t count,
                                   uint32_t out_words[7]);
uint32_t DadaSensorDphyLaneEnableMask(uint8_t lanes);
uint32_t DadaSensorBuildCsidRxCfg0(const DADA_CSIPHY_DESC *phy);
uint32_t DadaSensorBuildCsidRxCfg1(const DADA_CSIPHY_DESC *phy);
uint32_t DadaSensorBuildCsidCaptureCtrl(const DADA_CSIPHY_DESC *phy, uint8_t vc, uint8_t dt);
uint32_t DadaSensorBuildCsidRdiCfg0(uint8_t vc, uint8_t dt);

/* CSIPHY v2.3.0 D-PHY register sequences (verified against cam_csiphy_2_3_0_hwreg.h) */
const DADA_CSIPHY_REG_OP *DadaCsiphyGetCommon2PhRegs(uint32_t *out_count);
const DADA_CSIPHY_REG_OP *DadaCsiphyGet2PhRegs(uint32_t *out_count);
const DADA_CSIPHY_REG_OP *DadaCsiphyGetResetExit2PhRegs(uint32_t *out_count);

#ifdef __cplusplus
}
#endif

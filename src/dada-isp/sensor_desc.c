/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Portable C11 4-lens hardware descriptors, DSRG/DSR2 parser & validator,
 * CSIPHY v2.3.0 D-PHY register tables, and built-in fallback register sequences
 * for Xiaomi 15 (dada, SM8750-AB).
 */
#include "sensor_desc.h"

#ifdef _KERNEL_MODE
#include <ntddk.h>
#define SD_MEMSET(p, v, n) RtlFillMemory((p), (n), (UCHAR)(v))
#define SD_MEMCPY(d, s, n) RtlCopyMemory((d), (s), (n))
#else
#include <string.h>
#define SD_MEMSET(p, v, n) memset((p), (v), (n))
#define SD_MEMCPY(d, s, n) memcpy((d), (s), (n))
#endif

static uint32_t AlignUpU32(uint32_t v, uint32_t align) {
    return (v + align - 1u) & ~(align - 1u);
}

/* ---- QUPv3_2 SE0 (0x00880000) & SE1 (0x00884000) GCC/MMIO Descriptors ---- */
static const DADA_QUP_SE_DESC gQupSeDescs[2] = {
    {
        /* QUPv3_2 SE0 -> Ultrawide S5KJN1 (gpio0=SDA, gpio1=SCL) */
        .se_phys        = 0x00880000ULL,
        .se_size        = 0x00004000u,
        .se_index       = 0u,
        .gcc_vote_reg   = 0x00052010u,
        .gcc_vote_mask  = (1u << 0) | (1u << 1) | (1u << 2) | (1u << 3) | (1u << 4), /* CORE|S_AHB|M_AHB|CORE_2X|S0 */
        .gcc_se_vote_bit = (1u << 4),
        .gcc_halt_core  = 0x000232A0u,
        .gcc_halt_s_ahb = 0x0002329Cu,
        .gcc_halt_m_ahb = 0x00023298u,
        .gcc_halt_se    = 0x0001E004u,
        .gcc_rcg_cmd    = 0x0001E014u,
    },
    {
        /* QUPv3_2 SE1 -> Front OV32B40 (gpio4=SDA, gpio5=SCL) */
        .se_phys        = 0x00884000ULL,
        .se_size        = 0x00004000u,
        .se_index       = 1u,
        .gcc_vote_reg   = 0x00052010u,
        .gcc_vote_mask  = (1u << 0) | (1u << 1) | (1u << 2) | (1u << 3) | (1u << 5), /* CORE|S_AHB|M_AHB|CORE_2X|S1 */
        .gcc_se_vote_bit = (1u << 5),
        .gcc_halt_core  = 0x000232A0u,
        .gcc_halt_s_ahb = 0x0002329Cu,
        .gcc_halt_m_ahb = 0x00023298u,
        .gcc_halt_se    = 0x0001E140u,
        .gcc_rcg_cmd    = 0x0001E150u,
    }
};

/* ---- 4-Lens Topology Matrix (verified against dada.dtb & camcc-sm8750.c) ---- */
static const DADA_LENS_DESC gLensDescs[DADA_LENS_COUNT] = {
    /* 0: Wide — OVX9100 (CCI0 M1, CSIPHY3 C-PHY 3-trio, CSID0 -> MC_TFE0) */
    {
        .lens_id                = DADA_LENS_WIDE,
        .dt_cell_index          = 0u,
        .name                   = "wide",
        .sensor_model           = "OVX9100",
        .reg_blob_name          = "ovx9100_mode24.bin",
        .bus_type               = DADA_BUS_CCI0_M1,
        .ctrl_mmio_phys         = 0x0AC7B000ULL,
        .ctrl_mmio_size         = 0x00001000u,
        .cci_master             = 1u,
        .slave_addr_7bit        = 0x10u,
        .alt_slave_addr_7bit    = 0x36u,
        .reg_val_width          = DADA_REG_VAL_WIDTH_8,
        .sda_gpio               = 115u,
        .scl_gpio               = 116u,
        .i2c_tlmm_ctl_low10     = 0x004u, /* func=1 (cci_i2c_sda1/scl1), bias-disable, 2mA */
        .chip_id_reg            = 0x300Au,
        .expected_chip_id       = 0x5650u,
        .alt_chip_id            = 0u,
        .chip_id_bytes          = 2u,
        .eeprom_slave_7bit      = 0x50u,
        .eeprom_size_bytes      = 16384u,
        .mclk_gpio              = 90u,
        .mclk_tlmm_ctl_low10    = 0x204u, /* OE | func=1 (cam_mclk), 2mA */
        .mclk_rcg_off           = 0x401Cu,
        .mclk_cbcr_off          = 0x4034u,
        .reset_gpio             = 6u,
        .has_avdd_gpio          = 1u,
        .avdd_gpio              = 127u,
        .avdd_rail_insert_idx   = 2u, /* after bobb2 & ldob2 */
        .rail_count             = 5u,
        .rails = {
            { "bobb2",  3296u, 2u, 1u, 0u },
            { "ldob2",  3304u, 1u, 1u, 0u },
            { "ldob10", 1800u, 1u, 1u, 0u },
            { "smpi7",  1300u, 1u, 1u, 0u },
            { "ldoi1",  1200u, 2u, 1u, 0u },
        },
        .csiphy = {
            .mmio_phys          = 0x0ADAF000ULL,
            .mmio_size          = 0x00002000u,
            .index              = 3u,
            .phy_type           = DADA_PHY_CPHY,
            .lanes              = 3u,
            .lane_assign        = 0x0210u,
            .timer_rcg_off      = 0x10064u,
            .timer_cbcr_off     = 0x1007Cu,
            .phy_cbcr_off       = 0x10080u,
            .default_rate_mbps  = 2400u,
            .default_settle_cnt = 0x1Au,
            .rails = {
                { "ldof1", 880u,  0u, 0u, 0u },
                { "ldog3", 1200u, 0u, 0u, 0u },
            },
        },
        .csid = {
            .mmio_phys          = 0x0AD27000ULL,
            .mmio_size          = 0x00003000u,
            .index              = 0u,
            .expected_version   = 0x30000006u,
            .cphy_rx_rcg_off    = 0x11068u,
            .csid_rcg_off       = 0x112C0u,
            .cphy_rx_cbcr_off   = 0x10020u,
            .csid_cbcr_off      = 0x112D8u,
            .lite_mmio_phys     = 0ULL,
            .lite_mmio_size     = 0u,
            .lite_index         = 0u,
        },
        .tfe = {
            .mmio_phys          = 0x0AC86000ULL,
            .mmio_size          = 0x00010000u,
            .index              = 0u,
            .expected_version   = 0x10000000u,
            .gdsc_off           = 0x11004u,
            .pll_off            = 0x03000u,
            .rcg_off            = 0x11018u,
            .main_cbcr_off      = 0x11030u,
            .rt_main_cbcr_off   = 0x11040u,
            .bayer_cbcr_off     = 0x11044u,
            .rt_bayer_cbcr_off  = 0x11054u,
            .main_ahb_cbcr_off  = 0x11060u,
            .bayer_ahb_cbcr_off = 0x11064u,
        },
        .actuator_type          = DADA_ACTUATOR_AK7316,
        .actuator_addr_7bit     = 0x0Cu,
        .ois_type               = DADA_OIS_SSC_APOIS,
        .ois_addr_7bit          = 0x0Eu,
        .panel                  = DADA_LENS_PANEL_BACK,
        .sensor_orientation_deg = 90u,
        .default_width          = 2560u,
        .default_height         = 1920u,
        .default_stride         = 3200u,
        .default_bayer_order    = DADA_BAYER_RGGB,
        .default_mipi_dt        = 0x2Bu,
        .exp_reg                = 0x0202u,
        .gain_reg               = 0x0204u,
    },

    /* 1: Tele 3x — S5KJN5 (CCI1 M0, CSIPHY1 D-PHY 4-lane, CSID1 -> MC_TFE1) */
    {
        .lens_id                = DADA_LENS_TELE3X,
        .dt_cell_index          = 3u,
        .name                   = "tele3x",
        .sensor_model           = "S5KJN5",
        .reg_blob_name          = "s5kjn5_tele3x.bin",
        .bus_type               = DADA_BUS_CCI1_M0,
        .ctrl_mmio_phys         = 0x0AC7C000ULL,
        .ctrl_mmio_size         = 0x00001000u,
        .cci_master             = 0u,
        .slave_addr_7bit        = 0x2Du,
        .alt_slave_addr_7bit    = 0x10u,
        .reg_val_width          = DADA_REG_VAL_WIDTH_16,
        .sda_gpio               = 117u,
        .scl_gpio               = 118u,
        .i2c_tlmm_ctl_low10     = 0x004u, /* func=1 (cci_i2c_sda2/scl2), bias-disable, 2mA */
        .chip_id_reg            = 0x0000u,
        .expected_chip_id       = 0x38E5u,
        .alt_chip_id            = 0u,
        .chip_id_bytes          = 2u,
        .eeprom_slave_7bit      = 0x50u,
        .eeprom_size_bytes      = 16384u,
        .mclk_gpio              = 92u,
        .mclk_tlmm_ctl_low10    = 0x204u, /* OE | func=1 (cam_mclk), 2mA */
        .mclk_rcg_off           = 0x4054u,
        .mclk_cbcr_off          = 0x406Cu,
        .reset_gpio             = 113u,
        .has_avdd_gpio          = 1u,
        .avdd_gpio              = 129u,
        .avdd_rail_insert_idx   = 3u, /* after bobb2, ldob10, ldom7 */
        .rail_count             = 4u,
        .rails = {
            { "bobb2",  3296u, 2u, 1u, 0u },
            { "ldob10", 1800u, 1u, 1u, 0u },
            { "ldom7",  3104u, 0u, 1u, 0u },
            { "ldob11", 1000u, 1u, 1u, 0u },
        },
        .csiphy = {
            .mmio_phys          = 0x0ADAB000ULL,
            .mmio_size          = 0x00002000u,
            .index              = 1u,
            .phy_type           = DADA_PHY_DPHY,
            .lanes              = 4u,
            .lane_assign        = 0x3210u,
            .timer_rcg_off      = 0x10024u,
            .timer_cbcr_off     = 0x1003Cu,
            .phy_cbcr_off       = 0x10040u,
            .default_rate_mbps  = 1500u,
            .default_settle_cnt = 0x19u,
            .rails = {
                { "ldof1", 880u,  0u, 0u, 0u },
                { "ldog3", 1200u, 0u, 0u, 0u },
            },
        },
        .csid = {
            .mmio_phys          = 0x0AD2A000ULL,
            .mmio_size          = 0x00003000u,
            .index              = 1u,
            .expected_version   = 0x30000006u,
            .cphy_rx_rcg_off    = 0x11068u,
            .csid_rcg_off       = 0x112C0u,
            .cphy_rx_cbcr_off   = 0x10020u,
            .csid_cbcr_off      = 0x112D8u,
            .lite_mmio_phys     = 0ULL,
            .lite_mmio_size     = 0u,
            .lite_index         = 0u,
        },
        .tfe = {
            .mmio_phys          = 0x0AC96000ULL,
            .mmio_size          = 0x00010000u,
            .index              = 1u,
            .expected_version   = 0x10000000u,
            .gdsc_off           = 0x11084u,
            .pll_off            = 0x04000u,
            .rcg_off            = 0x11098u,
            .main_cbcr_off      = 0x110B0u,
            .rt_main_cbcr_off   = 0x110C0u,
            .bayer_cbcr_off     = 0x110C4u,
            .rt_bayer_cbcr_off  = 0x110D4u,
            .main_ahb_cbcr_off  = 0x110E0u,
            .bayer_ahb_cbcr_off = 0x110E4u,
        },
        .actuator_type          = DADA_ACTUATOR_GT9764V,
        .actuator_addr_7bit     = 0x0Cu,
        .ois_type               = DADA_OIS_APPS_BU24619,
        .ois_addr_7bit          = 0x3Cu,
        .panel                  = DADA_LENS_PANEL_BACK,
        .sensor_orientation_deg = 90u,
        .default_width          = 2048u,
        .default_height         = 1536u,
        .default_stride         = 2560u,
        .default_bayer_order    = DADA_BAYER_GRBG,
        .default_mipi_dt        = 0x2Bu,
        .exp_reg                = 0x0226u,
        .gain_reg               = 0x0206u,
    },

    /* 2: Ultrawide — S5KJN1 (QUPv3_2 SE0, CSIPHY2 D-PHY 4-lane, CSID2 -> MC_TFE2) */
    {
        .lens_id                = DADA_LENS_ULTRA,
        .dt_cell_index          = 2u,
        .name                   = "ultra",
        .sensor_model           = "S5KJN1",
        .reg_blob_name          = "s5kjn1_ultra.bin",
        .bus_type               = DADA_BUS_QUP2_SE0,
        .ctrl_mmio_phys         = 0x00880000ULL,
        .ctrl_mmio_size         = 0x00004000u,
        .cci_master             = 0u,
        .slave_addr_7bit        = 0x3Du, /* 8-bit 0x7A >> 1 */
        .alt_slave_addr_7bit    = 0x2Du,
        .reg_val_width          = DADA_REG_VAL_WIDTH_16,
        .sda_gpio               = 0u,
        .scl_gpio               = 1u,
        .i2c_tlmm_ctl_low10     = 0x004u, /* func=1 (qup2_se0_l0/l1), bias-disable, 2mA */
        .chip_id_reg            = 0x0000u,
        .expected_chip_id       = 0x38E1u,
        .alt_chip_id            = 0u,
        .chip_id_bytes          = 2u,
        .eeprom_slave_7bit      = 0x50u,
        .eeprom_size_bytes      = 16384u,
        .mclk_gpio              = 91u,
        .mclk_tlmm_ctl_low10    = 0x204u, /* OE | func=1 (cam_aon_mclk2), 2mA */
        .mclk_rcg_off           = 0x4038u,
        .mclk_cbcr_off          = 0x4050u,
        .reset_gpio             = 3u,
        .has_avdd_gpio          = 0u,
        .avdd_gpio              = 0u,
        .avdd_rail_insert_idx   = 0u,
        .rail_count             = 4u,
        .rails = {
            { "bobb2", 3296u, 2u, 1u, 0u },
            { "ldom6", 2800u, 1u, 1u, 0u },
            { "ldom4", 1800u, 1u, 1u, 0u },
            { "ldom2", 1056u, 2u, 1u, 0u },
        },
        .csiphy = {
            .mmio_phys          = 0x0ADAD000ULL,
            .mmio_size          = 0x00002000u,
            .index              = 2u,
            .phy_type           = DADA_PHY_DPHY,
            .lanes              = 4u,
            .lane_assign        = 0x3210u,
            .timer_rcg_off      = 0x10044u,
            .timer_cbcr_off     = 0x1005Cu,
            .phy_cbcr_off       = 0x10060u,
            .default_rate_mbps  = 1500u,
            .default_settle_cnt = 0x19u,
            .rails = {
                { "ldoi3", 880u,  0u, 0u, 0u },
                { "ldog3", 1200u, 0u, 0u, 0u },
            },
        },
        .csid = {
            .mmio_phys          = 0x0AD2D000ULL,
            .mmio_size          = 0x00003000u,
            .index              = 2u,
            .expected_version   = 0x30000006u,
            .cphy_rx_rcg_off    = 0x11068u,
            .csid_rcg_off       = 0x112C0u,
            .cphy_rx_cbcr_off   = 0x10020u,
            .csid_cbcr_off      = 0x112D8u,
            .lite_mmio_phys     = 0x0AD6D000ULL,
            .lite_mmio_size     = 0x00002800u,
            .lite_index         = 3u,
        },
        .tfe = {
            .mmio_phys          = 0x0ACA6000ULL,
            .mmio_size          = 0x00010000u,
            .index              = 2u,
            .expected_version   = 0x10000000u,
            .gdsc_off           = 0x110ECu,
            .pll_off            = 0x05000u,
            .rcg_off            = 0x11100u,
            .main_cbcr_off      = 0x11118u,
            .rt_main_cbcr_off   = 0x11128u,
            .bayer_cbcr_off     = 0x1112Cu,
            .rt_bayer_cbcr_off  = 0x1113Cu,
            .main_ahb_cbcr_off  = 0x11148u,
            .bayer_ahb_cbcr_off = 0x1114Cu,
        },
        .actuator_type          = DADA_ACTUATOR_NONE,
        .actuator_addr_7bit     = 0u,
        .ois_type               = DADA_OIS_NONE,
        .ois_addr_7bit          = 0u,
        .panel                  = DADA_LENS_PANEL_BACK,
        .sensor_orientation_deg = 90u,
        .default_width          = 2048u,
        .default_height         = 1536u,
        .default_stride         = 2560u,
        .default_bayer_order    = DADA_BAYER_GRBG,
        .default_mipi_dt        = 0x2Bu,
        .exp_reg                = 0x0202u,
        .gain_reg               = 0x0204u,
    },

    /* 3: Front — OV32B40 (QUPv3_2 SE1, CSIPHY4 D-PHY 4-lane, CSID0->MC_TFE0 / CSID-Lite1) */
    {
        .lens_id                = DADA_LENS_FRONT,
        .dt_cell_index          = 1u,
        .name                   = "front",
        .sensor_model           = "OV32B40",
        .reg_blob_name          = "ov32b40_front.bin",
        .bus_type               = DADA_BUS_QUP2_SE1,
        .ctrl_mmio_phys         = 0x00884000ULL,
        .ctrl_mmio_size         = 0x00004000u,
        .cci_master             = 0u,
        .slave_addr_7bit        = 0x10u,
        .alt_slave_addr_7bit    = 0x36u,
        .reg_val_width          = DADA_REG_VAL_WIDTH_8,
        .sda_gpio               = 4u,
        .scl_gpio               = 5u,
        .i2c_tlmm_ctl_low10     = 0x004u, /* func=1 (qup2_se1_l0/l1), bias-disable, 2mA */
        .chip_id_reg            = 0x300Au,
        .expected_chip_id       = 0x3242u,
        .alt_chip_id            = 0x5632u,
        .chip_id_bytes          = 2u,
        .eeprom_slave_7bit      = 0x51u,
        .eeprom_size_bytes      = 8192u,
        .mclk_gpio              = 93u,
        .mclk_tlmm_ctl_low10    = 0x204u, /* OE | func=1 (cam_aon_mclk4), 2mA */
        .mclk_rcg_off           = 0x4070u,
        .mclk_cbcr_off          = 0x4088u,
        .reset_gpio             = 7u,
        .has_avdd_gpio          = 0u,
        .avdd_gpio              = 0u,
        .avdd_rail_insert_idx   = 0u,
        .rail_count             = 4u,
        .rails = {
            { "bobb2", 3296u, 2u, 1u, 0u },
            { "ldom3", 2800u, 1u, 1u, 0u },
            { "ldom5", 1800u, 1u, 1u, 0u },
            { "ldom1", 1104u, 2u, 1u, 0u },
        },
        .csiphy = {
            .mmio_phys          = 0x0ADB1000ULL,
            .mmio_size          = 0x00002000u,
            .index              = 4u,
            .phy_type           = DADA_PHY_DPHY,
            .lanes              = 4u,
            .lane_assign        = 0x3210u,
            .timer_rcg_off      = 0x10084u,
            .timer_cbcr_off     = 0x1009Cu,
            .phy_cbcr_off       = 0x100A0u,
            .default_rate_mbps  = 1500u,
            .default_settle_cnt = 0x19u,
            .rails = {
                { "ldoi3", 880u,  0u, 0u, 0u },
                { "ldog3", 1200u, 0u, 0u, 0u },
            },
        },
        .csid = {
            .mmio_phys          = 0x0AD27000ULL, /* Verified paired-RDI MC_TFE0 route */
            .mmio_size          = 0x00003000u,
            .index              = 0u,
            .expected_version   = 0x30000006u,
            .cphy_rx_rcg_off    = 0x11068u,
            .csid_rcg_off       = 0x112C0u,
            .cphy_rx_cbcr_off   = 0x10020u,
            .csid_cbcr_off      = 0x112D8u,
            .lite_mmio_phys     = 0x0AD72000ULL,
            .lite_mmio_size     = 0x00002800u,
            .lite_index         = 4u,
        },
        .tfe = {
            .mmio_phys          = 0x0AC86000ULL,
            .mmio_size          = 0x00010000u,
            .index              = 0u,
            .expected_version   = 0x10000000u,
            .gdsc_off           = 0x11004u,
            .pll_off            = 0x03000u,
            .rcg_off            = 0x11018u,
            .main_cbcr_off      = 0x11030u,
            .rt_main_cbcr_off   = 0x11040u,
            .bayer_cbcr_off     = 0x11044u,
            .rt_bayer_cbcr_off  = 0x11054u,
            .main_ahb_cbcr_off  = 0x11060u,
            .bayer_ahb_cbcr_off = 0x11064u,
        },
        .actuator_type          = DADA_ACTUATOR_NONE,
        .actuator_addr_7bit     = 0u,
        .ois_type               = DADA_OIS_NONE,
        .ois_addr_7bit          = 0u,
        .panel                  = DADA_LENS_PANEL_FRONT,
        .sensor_orientation_deg = 270u,
        .default_width          = 1632u,
        .default_height         = 1224u,
        .default_stride         = 2048u,
        .default_bayer_order    = DADA_BAYER_BGGR,
        .default_mipi_dt        = 0x2Bu,
        .exp_reg                = 0x0202u,
        .gain_reg               = 0x0204u,
    }
};

/* ---- Built-in Minimal Fallback Register Sequences (when external .bin absent) ---- */
static const DADA_SENSOR_REG_OP gOv8BitInit[] = {
    { 0x0103u, 0x01u, 1u, 5u }, /* Software reset */
};
static const DADA_SENSOR_REG_OP gOv8BitMode[] = {
    { 0x0100u, 0x00u, 1u, 1u }, /* Standby */
};
static const DADA_SENSOR_REG_OP gOv8BitOn[] = {
    { 0x0100u, 0x01u, 1u, 2u }, /* Stream ON */
};
static const DADA_SENSOR_REG_OP gOv8BitOff[] = {
    { 0x0100u, 0x00u, 1u, 2u }, /* Stream OFF */
};

static const DADA_SENSOR_REG_OP gSam16BitInit[] = {
    { 0xFCFCu, 0x4000u, 2u, 0u }, /* Direct page select */
    { 0x0103u, 0x0100u, 2u, 5u }, /* Software reset */
};
static const DADA_SENSOR_REG_OP gSam16BitMode[] = {
    { 0xFCFCu, 0x4000u, 2u, 0u },
    { 0x0100u, 0x0000u, 2u, 1u }, /* Standby */
};
static const DADA_SENSOR_REG_OP gSam16BitOn[] = {
    { 0x0100u, 0x0100u, 2u, 2u }, /* Stream ON (16-bit 0x0100) */
};
static const DADA_SENSOR_REG_OP gSam16BitOff[] = {
    { 0x0100u, 0x0000u, 2u, 2u }, /* Stream OFF */
};

/* ---- CSIPHY v2.3.0 D-PHY Register Tables (from cam_csiphy_2_3_0_hwreg.h) ---- */
static const DADA_CSIPHY_REG_OP gCsiphyCommon2Ph[] = {
    { 0x1084u, 0x00u, 0u, 0u },
    { 0x108Cu, 0x00u, 1u, 0u }, /* 2-phase mode (vs 0x0E for 3-phase) */
    { 0x101Cu, 0x7Au, 0u, 0u },
    { 0x1018u, 0x01u, 0u, 0u },
};

static const DADA_CSIPHY_REG_OP gCsiphyResetExit2Ph[] = {
    { 0x1000u, 0x02u, 0u, 0u }, /* 2-phase reset exit */
};

static const DADA_CSIPHY_REG_OP gCsiphy2PhRegs[] = {
    /* Clock lane + 4 data lanes common init */
    { 0x0E94u, 0x00u, 0u,    0u }, { 0x0EA0u, 0x00u, 0u,    0u },
    { 0x0E90u, 0x0Fu, 0u,    0u }, { 0x0E98u, 0x08u, 0u,    0u }, { 0x0E94u, 0x07u, 0xD1u, 0u },
    { 0x0094u, 0x00u, 0u,    0u }, { 0x00A0u, 0x00u, 0u,    0u },
    { 0x0090u, 0x0Fu, 0u,    0u }, { 0x0098u, 0x08u, 0u,    0u }, { 0x0094u, 0x07u, 0xD1u, 0u },
    { 0x0494u, 0x00u, 0u,    0u }, { 0x04A0u, 0x00u, 0u,    0u },
    { 0x0490u, 0x0Fu, 0u,    0u }, { 0x0498u, 0x08u, 0u,    0u }, { 0x0494u, 0x07u, 0xD1u, 0u },
    { 0x0894u, 0x00u, 0u,    0u }, { 0x08A0u, 0x00u, 0u,    0u },
    { 0x0890u, 0x0Fu, 0u,    0u }, { 0x0898u, 0x08u, 0u,    0u }, { 0x0894u, 0x07u, 0xD1u, 0u },
    { 0x0C94u, 0x00u, 0u,    0u }, { 0x0CA0u, 0x00u, 0u,    0u },
    { 0x0C90u, 0x0Fu, 0u,    0u }, { 0x0C98u, 0x08u, 0u,    0u }, { 0x0C94u, 0x07u, 0xD1u, 0u },
    /* Clock lane 0x0E00 */
    { 0x0E30u, 0x00u, 0u, 0u }, { 0x0E28u, 0x04u, 0u, 0u }, { 0x0E00u, 0x80u, 0u, 0u },
    { 0x0E0Cu, 0xFFu, 0u, 0u }, { 0x0E38u, 0x1Fu, 0u, 0u }, { 0x0E2Cu, 0x01u, 0u, 0u },
    { 0x0E34u, 0x0Fu, 0u, 0u }, { 0x0E1Cu, 0x0Au, 0u, 0u }, { 0x0E14u, 0x60u, 0u, 0u },
    { 0x0E3Cu, 0xB8u, 0u, 0u }, { 0x0E04u, 0x0Cu, 0u, 0u }, { 0x0E20u, 0x00u, 0u, 0u },
    { 0x0E08u, 0x19u, 0u, 1u }, { 0x0E10u, 0x52u, 0u, 0u },
    /* Data lane 0 (0x0000) */
    { 0x0030u, 0x00u, 0u, 0u }, { 0x0000u, 0x8Cu, 0u, 0u }, { 0x0038u, 0xFEu, 0u, 0u },
    { 0x002Cu, 0x01u, 0u, 0u }, { 0x0034u, 0x0Fu, 0u, 0u }, { 0x001Cu, 0x0Au, 0u, 0u },
    { 0x0014u, 0x60u, 0u, 0u }, { 0x003Cu, 0xB8u, 0u, 0u }, { 0x0004u, 0x0Cu, 0u, 0u },
    { 0x0020u, 0x00u, 0u, 0u }, { 0x0008u, 0x19u, 0u, 1u }, { 0x0010u, 0x52u, 0u, 0u },
    /* Data lane 1 (0x0400) */
    { 0x0430u, 0x00u, 0u, 0u }, { 0x0400u, 0x8Cu, 0u, 0u }, { 0x0438u, 0xFEu, 0u, 0u },
    { 0x042Cu, 0x01u, 0u, 0u }, { 0x0434u, 0x0Fu, 0u, 0u }, { 0x041Cu, 0x0Au, 0u, 0u },
    { 0x0414u, 0x60u, 0u, 0u }, { 0x043Cu, 0xB8u, 0u, 0u }, { 0x0404u, 0x0Cu, 0u, 0u },
    { 0x0420u, 0x00u, 0u, 0u }, { 0x0408u, 0x19u, 0u, 1u }, { 0x0410u, 0x52u, 0u, 0u },
    /* Data lane 2 (0x0800) */
    { 0x0830u, 0x00u, 0u, 0u }, { 0x0800u, 0x8Cu, 0u, 0u }, { 0x0838u, 0xFEu, 0u, 0u },
    { 0x082Cu, 0x01u, 0u, 0u }, { 0x0834u, 0x0Fu, 0u, 0u }, { 0x081Cu, 0x0Au, 0u, 0u },
    { 0x0814u, 0x60u, 0u, 0u }, { 0x083Cu, 0xB8u, 0u, 0u }, { 0x0804u, 0x0Cu, 0u, 0u },
    { 0x0820u, 0x00u, 0u, 0u }, { 0x0808u, 0x19u, 0u, 1u }, { 0x0810u, 0x52u, 0u, 0u },
    /* Data lane 3 (0x0C00) */
    { 0x0C30u, 0x00u, 0u, 0u }, { 0x0C00u, 0x8Cu, 0u, 0u }, { 0x0C38u, 0xFEu, 0u, 0u },
    { 0x0C2Cu, 0x01u, 0u, 0u }, { 0x0C34u, 0x0Fu, 0u, 0u }, { 0x0C1Cu, 0x0Au, 0u, 0u },
    { 0x0C14u, 0x60u, 0u, 0u }, { 0x0C3Cu, 0xB8u, 0u, 0u }, { 0x0C04u, 0x0Cu, 0u, 0u },
    { 0x0C20u, 0x00u, 0u, 0u }, { 0x0C08u, 0x19u, 0u, 1u }, { 0x0C10u, 0x52u, 0u, 0u },
    /* Skew calibration (kind=4: applied when skew_cal_en != 0, else 0) */
    { 0x0094u, 0xD7u, 0u, 4u }, { 0x005Cu, 0x00u, 0u, 4u }, { 0x0060u, 0xFDu, 0u, 4u }, { 0x0064u, 0x7Fu, 0u, 4u },
    { 0x0494u, 0xD7u, 0u, 4u }, { 0x045Cu, 0x00u, 0u, 4u }, { 0x0460u, 0xFDu, 0u, 4u }, { 0x0464u, 0x7Fu, 0u, 4u },
    { 0x0894u, 0xD7u, 0u, 4u }, { 0x085Cu, 0x00u, 0u, 4u }, { 0x0860u, 0xFDu, 0u, 4u }, { 0x0864u, 0x7Fu, 0u, 4u },
    { 0x0C94u, 0xD7u, 0u, 4u }, { 0x0C5Cu, 0x00u, 0u, 4u }, { 0x0C60u, 0xFDu, 0u, 4u }, { 0x0C64u, 0x7Fu, 0u, 4u },
};

const DADA_LENS_DESC *DadaSensorGetLensDesc(uint32_t lens_id) {
    if (lens_id >= DADA_LENS_COUNT) return NULL;
    return &gLensDescs[lens_id];
}

const DADA_QUP_SE_DESC *DadaSensorGetQupSeDesc(DADA_BUS_TYPE bus_type) {
    if (bus_type == DADA_BUS_QUP2_SE0) return &gQupSeDescs[0];
    if (bus_type == DADA_BUS_QUP2_SE1) return &gQupSeDescs[1];
    return NULL;
}

const char *DadaSensorGetRegBlobName(uint32_t lens_id, uint32_t width, uint32_t height, uint32_t fps) {
    const DADA_LENS_DESC *lens = DadaSensorGetLensDesc(lens_id);
    if (!lens) return NULL;
    if (width == 0u && height == 0u && fps == 0u) {
        return lens->reg_blob_name;
    }

    switch (lens_id) {
    case DADA_LENS_WIDE:
        if (width > 4096u || height > 4096u) {
            return (fps > 0u && fps <= 15u) ? "ovx9100_8192x6144_12fps.bin" : "ovx9100_8192x6144_30fps.bin";
        }
        if (width == 4096u && height == 2560u && fps >= 45u) {
            return "ovx9100_4096x2560_60fps.bin";
        }
        if (width == 4096u && height == 3072u && fps <= 30u) {
            return lens->reg_blob_name; /* ovx9100_mode24.bin (4096x3072@30 4:3) */
        }
        if (fps >= 45u) {
            return "ovx9100_4096x2304_60fps.bin";
        }
        if (width >= 3840u || height >= 2160u ||
            (width >= 1280u && height > 0u && width * 9u == height * 16u)) {
            return "ovx9100_4096x2304_30fps.bin";
        }
        return lens->reg_blob_name; /* ovx9100_mode24.bin */

    case DADA_LENS_TELE3X:
        if (width > 4096u || height > 4096u) {
            return "s5kjn5_8192x6144_15fps.bin";
        }
        if (fps >= 45u || (width == 4096u && height == 2560u && fps == 0u)) {
            return "s5kjn5_4096x2560_60fps.bin";
        }
        if (width == lens->default_width && height == lens->default_height) {
            return lens->reg_blob_name; /* s5kjn5_tele3x.bin */
        }
        if (width >= 3840u && height > 0u && height <= 2560u && fps >= 25u && fps < 45u) {
            return lens->reg_blob_name; /* s5kjn5_tele3x.bin */
        }
        if (width >= 1280u && height > 0u && width * 9u == height * 16u && fps > 0u && fps <= 45u) {
            /* 16:9 preview (1920x1080/1280x720@30): use 4096x2560 60fps-capable mode for smooth 30fps & faster AF */
            return lens->reg_blob_name; /* s5kjn5_tele3x.bin */
        }
        if (fps == 0u || fps <= 30u) {
            return "s5kjn5_4096x3072_30fps.bin";
        }
        return lens->reg_blob_name; /* s5kjn5_tele3x.bin */

    case DADA_LENS_ULTRA:
        if (width > 4096u || height > 4096u) {
            return "s5kjn1_8160x6144_10fps.bin";
        }
        if (fps >= 45u || (width == 3456u && height == 2160u)) {
            return "s5kjn1_3456x2160_60fps.bin";
        }
        return lens->reg_blob_name; /* s5kjn1_ultra.bin (4080x3072@30.01fps) */

    case DADA_LENS_FRONT:
        if (width > 4096u || height > 4096u) {
            return "ov32b40_6528x4896_15fps.bin";
        }
        if (fps >= 45u) {
            return "ov32b40_3264x1836_60fps.bin";
        }
        if (width > 0u && width <= 1632u && fps > 0u && fps <= 15u) {
            return "ov32b40_1632x1224_10fps.bin";
        }
        return lens->reg_blob_name; /* ov32b40_front.bin */

    default:
        return lens->reg_blob_name;
    }
}

int DadaSensorValidateAllDescs(void) {
    for (uint32_t i = 0; i < DADA_LENS_COUNT; i++) {
        const DADA_LENS_DESC *d = &gLensDescs[i];
        if (d->lens_id != i) return -1;
        if (!d->name || !d->sensor_model || !d->reg_blob_name) return -2;
        if (d->slave_addr_7bit > 0x7Fu || d->alt_slave_addr_7bit > 0x7Fu) return -3;
        if (d->reg_val_width != DADA_REG_VAL_WIDTH_8 && d->reg_val_width != DADA_REG_VAL_WIDTH_16) return -4;
        if (d->rail_count == 0u || d->rail_count > DADA_MAX_SENSOR_RAILS) return -5;
        if (d->csiphy.lanes == 0u || d->csiphy.lanes > 4u) return -6;
        if (d->default_width < 64u || d->default_height < 64u) return -7;
        if ((d->default_width & 1u) != 0u || (d->default_height & 1u) != 0u) return -8;
        if ((d->default_stride & 15u) != 0u || d->default_stride < (uint32_t)(d->default_width * 5u) / 4u) return -9;
        if (d->bus_type == DADA_BUS_QUP2_SE0 || d->bus_type == DADA_BUS_QUP2_SE1) {
            const DADA_QUP_SE_DESC *qup = DadaSensorGetQupSeDesc(d->bus_type);
            if (!qup || qup->se_phys != d->ctrl_mmio_phys) return -10;
        }
    }
    return 0;
}

static int ValidateGeom(uint16_t width, uint16_t height, uint32_t stride, uint32_t *out_frame_bytes) {
    if (width < 64u || height < 64u || (width & 1u) != 0u || (height & 1u) != 0u) return -1;
    uint32_t min_stride = ((uint32_t)width * 5u) / 4u;
    if (stride == 0u || (stride & 15u) != 0u || stride < min_stride) return -2;
    uint64_t raw = (uint64_t)stride * (uint64_t)height;
    uint64_t aligned = (raw + 0xFFULL) & ~0xFFULL;
    if (aligned == 0ULL || aligned > 0x08000000ULL) return -3; /* Cap at 128 MiB */
    *out_frame_bytes = (uint32_t)aligned;
    return 0;
}

int DadaSensorParseRegBlob(const uint8_t *blob, uint32_t blob_bytes,
                           const DADA_LENS_DESC *lens, DADA_PARSED_REG_BLOB *out) {
    if (!blob || !out || blob_bytes < 4u || blob_bytes > DADA_SENSOR_MAX_REG_BLOB_BYTES) return -1;
    SD_MEMSET(out, 0, sizeof(*out));

    uint32_t magic = 0u;
    SD_MEMCPY(&magic, blob, sizeof(magic));

    if (magic == DADA_SENSOR_REG_BIN_MAGIC) {
        if (blob_bytes < (uint32_t)sizeof(DADA_SENSOR_REG_BIN_HDR)) return -2;
        DADA_SENSOR_REG_BIN_HDR hdr;
        SD_MEMCPY(&hdr, blob, sizeof(hdr));

        uint32_t frame_bytes = 0u;
        if (ValidateGeom(hdr.width, hdr.height, hdr.stride, &frame_bytes) != 0) return -3;

        uint64_t total_entries = (uint64_t)hdr.init_count + hdr.mode_count + hdr.on_count + hdr.off_count;
        if (total_entries > DADA_SENSOR_MAX_REG_ENTRIES) return -4;
        uint64_t need_bytes = (uint64_t)sizeof(DADA_SENSOR_REG_BIN_HDR) +
                              total_entries * (uint64_t)sizeof(DADA_SENSOR_REG_ENTRY);
        if (need_bytes > (uint64_t)blob_bytes) return -5;

        out->magic              = DADA_SENSOR_REG_BIN_MAGIC;
        out->mode.width         = hdr.width;
        out->mode.height        = hdr.height;
        out->mode.stride        = hdr.stride;
        out->mode.frame_bytes   = frame_bytes;
        out->mode.data_rate_mbps = hdr.data_rate_mbps;
        out->mode.settle_cnt    = hdr.settle_cnt;
        out->mode.bayer_order   = lens ? lens->default_bayer_order : (uint8_t)DADA_BAYER_RGGB;
        out->mode.phy_type      = lens ? lens->csiphy.phy_type : (uint8_t)DADA_PHY_CPHY;
        out->mode.lanes         = lens ? lens->csiphy.lanes : 3u;
        out->mode.val_width     = DADA_REG_VAL_WIDTH_8;
        out->mode.mipi_dt       = lens ? lens->default_mipi_dt : 0x2Bu;
        out->mode.mipi_vc       = 0u;
        out->mode.skew_cal_en   = 0u;
        out->mode.is_fallback   = 0u;
        out->init_count         = hdr.init_count;
        out->mode_count         = hdr.mode_count;
        out->on_count           = hdr.on_count;
        out->off_count          = hdr.off_count;
        out->raw_blob           = blob;
        out->raw_blob_bytes     = blob_bytes;
        return 0;
    }

    if (magic == DADA_SENSOR_REG_BIN_V2_MAGIC) {
        if (blob_bytes < (uint32_t)sizeof(DADA_SENSOR_REG_V2_HDR)) return -2;
        DADA_SENSOR_REG_V2_HDR hdr;
        SD_MEMCPY(&hdr, blob, sizeof(hdr));

        if (hdr.version != DADA_SENSOR_REG_BIN_V2_VERSION) return -6;
        if (hdr.val_width != DADA_REG_VAL_WIDTH_8 && hdr.val_width != DADA_REG_VAL_WIDTH_16) return -7;
        if (hdr.bayer_order > DADA_BAYER_GBRG) return -8;
        if (hdr.phy_type > DADA_PHY_CPHY) return -9;
        if (hdr.lanes == 0u || hdr.lanes > 4u) return -10;
        if (hdr.phy_type == DADA_PHY_CPHY && hdr.lanes > 3u) return -10;
        if (hdr.mipi_vc >= 32u) return -11;

        uint32_t frame_bytes = 0u;
        if (ValidateGeom(hdr.width, hdr.height, hdr.stride, &frame_bytes) != 0) return -3;

        uint64_t total_entries = (uint64_t)hdr.init_count + hdr.mode_count + hdr.on_count + hdr.off_count;
        if (total_entries > DADA_SENSOR_MAX_REG_ENTRIES) return -4;
        uint64_t need_bytes = (uint64_t)sizeof(DADA_SENSOR_REG_V2_HDR) +
                              total_entries * (uint64_t)sizeof(DADA_SENSOR_REG_V2_ENTRY);
        if (need_bytes > (uint64_t)blob_bytes) return -5;

        /* Validate per-entry val_bytes overrides */
        const uint8_t *entries_ptr = blob + sizeof(DADA_SENSOR_REG_V2_HDR);
        for (uint64_t i = 0; i < total_entries; i++) {
            DADA_SENSOR_REG_V2_ENTRY e;
            SD_MEMCPY(&e, entries_ptr + i * sizeof(DADA_SENSOR_REG_V2_ENTRY), sizeof(e));
            if (e.val_bytes != 0u && e.val_bytes != DADA_REG_VAL_WIDTH_8 && e.val_bytes != DADA_REG_VAL_WIDTH_16) {
                return -12;
            }
        }

        out->magic               = DADA_SENSOR_REG_BIN_V2_MAGIC;
        out->mode.width          = hdr.width;
        out->mode.height         = hdr.height;
        out->mode.stride         = hdr.stride;
        out->mode.frame_bytes    = frame_bytes;
        out->mode.data_rate_mbps = hdr.data_rate_mbps;
        out->mode.settle_cnt     = hdr.settle_cnt;
        out->mode.bayer_order    = hdr.bayer_order;
        out->mode.phy_type       = hdr.phy_type;
        out->mode.lanes          = hdr.lanes;
        out->mode.val_width      = ((hdr.flags & DADA_DSR2_FLAG_16BIT_VAL) != 0u)
                                     ? (uint8_t)DADA_REG_VAL_WIDTH_16 : hdr.val_width;
        out->mode.mipi_dt        = hdr.mipi_dt ? hdr.mipi_dt : 0x2Bu;
        out->mode.mipi_vc        = hdr.mipi_vc;
        out->mode.skew_cal_en    = ((hdr.flags & DADA_DSR2_FLAG_SKEW_CAL) != 0u ||
                                    (hdr.phy_type == DADA_PHY_DPHY && hdr.data_rate_mbps > 1500u)) ? 1u : 0u;
        out->mode.is_fallback    = 0u;
        out->init_count          = hdr.init_count;
        out->mode_count          = hdr.mode_count;
        out->on_count            = hdr.on_count;
        out->off_count           = hdr.off_count;
        out->raw_blob            = blob;
        out->raw_blob_bytes      = blob_bytes;
        return 0;
    }

    return -13;
}

int DadaSensorGetRegOp(const DADA_PARSED_REG_BLOB *parsed, DADA_REG_SECTION section,
                       uint32_t index, DADA_SENSOR_REG_OP *out_op) {
    if (!parsed || !out_op) return -1;

    uint32_t sec_count = 0u;
    uint32_t sec_base = 0u;
    const DADA_SENSOR_REG_OP *fb_arr = NULL;

    switch (section) {
    case DADA_REG_SEC_INIT:
        sec_count = parsed->init_count;
        sec_base = 0u;
        fb_arr = parsed->fallback_init;
        break;
    case DADA_REG_SEC_MODE:
        sec_count = parsed->mode_count;
        sec_base = parsed->init_count;
        fb_arr = parsed->fallback_mode;
        break;
    case DADA_REG_SEC_ON:
        sec_count = parsed->on_count;
        sec_base = parsed->init_count + parsed->mode_count;
        fb_arr = parsed->fallback_on;
        break;
    case DADA_REG_SEC_OFF:
        sec_count = parsed->off_count;
        sec_base = parsed->init_count + parsed->mode_count + parsed->on_count;
        fb_arr = parsed->fallback_off;
        break;
    default:
        return -2;
    }

    if (index >= sec_count) return -3;

    if (parsed->magic == 0u) {
        if (!fb_arr) return -4;
        *out_op = fb_arr[index];
        return 0;
    }

    const uint32_t flat_idx = sec_base + index;
    if (parsed->magic == DADA_SENSOR_REG_BIN_MAGIC) {
        uint64_t off = (uint64_t)sizeof(DADA_SENSOR_REG_BIN_HDR) +
                       (uint64_t)flat_idx * (uint64_t)sizeof(DADA_SENSOR_REG_ENTRY);
        if (!parsed->raw_blob || off + sizeof(DADA_SENSOR_REG_ENTRY) > parsed->raw_blob_bytes) return -5;
        DADA_SENSOR_REG_ENTRY e;
        SD_MEMCPY(&e, parsed->raw_blob + off, sizeof(e));
        out_op->addr      = e.addr;
        out_op->val       = (uint16_t)e.val;
        out_op->val_bytes = DADA_REG_VAL_WIDTH_8;
        out_op->delay_ms  = e.delay_ms;
        return 0;
    }

    if (parsed->magic == DADA_SENSOR_REG_BIN_V2_MAGIC) {
        uint64_t off = (uint64_t)sizeof(DADA_SENSOR_REG_V2_HDR) +
                       (uint64_t)flat_idx * (uint64_t)sizeof(DADA_SENSOR_REG_V2_ENTRY);
        if (!parsed->raw_blob || off + sizeof(DADA_SENSOR_REG_V2_ENTRY) > parsed->raw_blob_bytes) return -5;
        DADA_SENSOR_REG_V2_ENTRY e;
        SD_MEMCPY(&e, parsed->raw_blob + off, sizeof(e));
        uint8_t vw = (e.val_bytes != 0u) ? e.val_bytes : parsed->mode.val_width;
        if (vw != DADA_REG_VAL_WIDTH_8 && vw != DADA_REG_VAL_WIDTH_16) return -6;
        out_op->addr      = e.addr;
        out_op->val       = (vw == DADA_REG_VAL_WIDTH_8) ? (uint16_t)(e.val & 0xFFu) : e.val;
        out_op->val_bytes = vw;
        out_op->delay_ms  = e.delay_ms;
        return 0;
    }

    return -6;
}

int DadaSensorGetBuiltinFallback(uint32_t lens_id, DADA_PARSED_REG_BLOB *out) {
    const DADA_LENS_DESC *lens = DadaSensorGetLensDesc(lens_id);
    if (!lens || !out) return -1;
    SD_MEMSET(out, 0, sizeof(*out));

    uint32_t stride = lens->default_stride;
    if (stride == 0u) stride = AlignUpU32(((uint32_t)lens->default_width * 5u) / 4u, 16u);
    uint32_t frame_bytes = 0u;
    if (ValidateGeom(lens->default_width, lens->default_height, stride, &frame_bytes) != 0) return -2;

    out->magic               = 0u;
    out->mode.width          = lens->default_width;
    out->mode.height         = lens->default_height;
    out->mode.stride         = stride;
    out->mode.frame_bytes    = frame_bytes;
    out->mode.data_rate_mbps = lens->csiphy.default_rate_mbps;
    out->mode.settle_cnt     = lens->csiphy.default_settle_cnt;
    out->mode.bayer_order    = lens->default_bayer_order;
    out->mode.phy_type       = lens->csiphy.phy_type;
    out->mode.lanes          = lens->csiphy.lanes;
    out->mode.val_width      = lens->reg_val_width;
    out->mode.mipi_dt        = lens->default_mipi_dt;
    out->mode.mipi_vc        = 0u;
    out->mode.skew_cal_en    = (lens->csiphy.phy_type == DADA_PHY_DPHY &&
                                lens->csiphy.default_rate_mbps > 1500u) ? 1u : 0u;
    out->mode.is_fallback    = 1u;

    if (lens->reg_val_width == DADA_REG_VAL_WIDTH_16) {
        out->init_count    = (uint32_t)(sizeof(gSam16BitInit) / sizeof(gSam16BitInit[0]));
        out->mode_count    = (uint32_t)(sizeof(gSam16BitMode) / sizeof(gSam16BitMode[0]));
        out->on_count      = (uint32_t)(sizeof(gSam16BitOn)   / sizeof(gSam16BitOn[0]));
        out->off_count     = (uint32_t)(sizeof(gSam16BitOff)  / sizeof(gSam16BitOff[0]));
        out->fallback_init = gSam16BitInit;
        out->fallback_mode = gSam16BitMode;
        out->fallback_on   = gSam16BitOn;
        out->fallback_off  = gSam16BitOff;
    } else {
        out->init_count    = (uint32_t)(sizeof(gOv8BitInit) / sizeof(gOv8BitInit[0]));
        out->mode_count    = (uint32_t)(sizeof(gOv8BitMode) / sizeof(gOv8BitMode[0]));
        out->on_count      = (uint32_t)(sizeof(gOv8BitOn)   / sizeof(gOv8BitOn[0]));
        out->off_count     = (uint32_t)(sizeof(gOv8BitOff)  / sizeof(gOv8BitOff[0]));
        out->fallback_init = gOv8BitInit;
        out->fallback_mode = gOv8BitMode;
        out->fallback_on   = gOv8BitOn;
        out->fallback_off  = gOv8BitOff;
    }
    return 0;
}

uint32_t DadaCciEncodeWrite16x16(uint8_t slave7, uint16_t reg_addr, uint16_t value,
                                 uint32_t out_words[6]) {
    if (!out_words || slave7 > 0x7Fu) return 0u;
    /*
     * 2-byte big-endian write to 16-bit reg addr (matching qcom-cam/cci.c):
     *   payload = [0x49, addr_hi, addr_lo, val_hi, val_lo] (5 bytes -> 2 words)
     */
    out_words[0] = 6u; /* LOCK */
    out_words[1] = 1u | ((uint32_t)slave7 << 4) | (3u << 16); /* SET_PARAM: slave + Fast+ */
    out_words[2] = 0x49u | ((uint32_t)(reg_addr >> 8) << 8) |
                   ((uint32_t)(reg_addr & 0xFFu) << 16) |
                   ((uint32_t)(value >> 8) << 24);
    out_words[3] = (uint32_t)(value & 0xFFu);
    out_words[4] = 7u;     /* UNLOCK */
    out_words[5] = 0x308u; /* REPORT */
    return 6u;
}

uint32_t DadaCciEncodeWriteBurst16(uint8_t slave7, uint16_t start_addr,
                                   const uint16_t *values, uint32_t count,
                                   uint32_t out_words[7]) {
    if (!out_words || !values || slave7 > 0x7Fu || count == 0u || count > 4u) return 0u;
    uint8_t payload[12];
    for (uint32_t i = 0u; i < 12u; i++) payload[i] = 0u;

    const uint32_t i2c_bytes = 2u + 2u * count; /* 16-bit addr + count * 16-bit BE values */
    payload[0] = (uint8_t)(0x09u | (i2c_bytes << 4));
    payload[1] = (uint8_t)(start_addr >> 8);
    payload[2] = (uint8_t)(start_addr & 0xFFu);
    for (uint32_t i = 0u; i < count; i++) {
        payload[3u + 2u * i] = (uint8_t)(values[i] >> 8);
        payload[4u + 2u * i] = (uint8_t)(values[i] & 0xFFu);
    }

    const uint32_t total_bytes = 1u + i2c_bytes;
    const uint32_t data_words = (total_bytes + 3u) / 4u; /* 2 for count=1..2, 3 for count=3..4 */
    out_words[0] = 6u; /* LOCK */
    out_words[1] = 1u | ((uint32_t)slave7 << 4) | (3u << 16); /* SET_PARAM: slave + Fast+ */
    for (uint32_t w = 0u; w < data_words; w++) {
        out_words[2u + w] = (uint32_t)payload[w * 4u + 0u] |
                            ((uint32_t)payload[w * 4u + 1u] << 8) |
                            ((uint32_t)payload[w * 4u + 2u] << 16) |
                            ((uint32_t)payload[w * 4u + 3u] << 24);
    }
    out_words[2u + data_words] = 7u;     /* UNLOCK */
    out_words[3u + data_words] = 0x308u; /* REPORT */
    return 4u + data_words;
}

uint32_t DadaSensorDphyLaneEnableMask(uint8_t lanes) {
    /* Verified against cam_csiphy_dev.h: DPHY_CLK_LN=BIT(7), DPHY_LANE_n=BIT(2*n) */
    uint32_t mask = (1u << 7); /* Clock lane */
    for (uint8_t i = 0u; i < lanes && i < 4u; i++) {
        mask |= (1u << (2u * i));
    }
    return (lanes == 0u || lanes > 4u) ? 0u : mask;
}

uint32_t DadaSensorBuildCsidRxCfg0(const DADA_CSIPHY_DESC *phy) {
    if (!phy || phy->lanes == 0u || phy->lanes > 4u) return 0u;
    /*
     * Verified against cam_ife_csid_lite880.h & cam_ife_csid_lite980.h:
     *   bits [3:0]   = lane_num (lanes - 1)
     *   bits [19:4]  = lane_cfg (lane_assign, e.g. 0x0210 C-PHY, 0x3210 D-PHY)
     *   bits [23:20] = phy_num  (phy_sel_base_idx=1 -> phy->index + 1)
     *   bit  [24]    = phy_type (1 = C-PHY, 0 = D-PHY)
     */
    uint32_t phy_type_bit = (phy->phy_type == DADA_PHY_CPHY) ? (1u << 24) : 0u;
    uint32_t phy_sel = ((phy->index + 1u) & 0xFu) << 20;
    uint32_t lane_cfg = ((uint32_t)phy->lane_assign & 0xFFFFu) << 4;
    uint32_t lane_num = ((uint32_t)phy->lanes - 1u) & 0xFu;
    return phy_type_bit | phy_sel | lane_cfg | lane_num;
}

uint32_t DadaSensorBuildCsidRxCfg1(const DADA_CSIPHY_DESC *phy) {
    if (!phy) return 0x00000041u;
    /* ecc_correction_en (bit 0) | misr_en (bit 6) | epd_mode (bit 8 for C-PHY) */
    return (phy->phy_type == DADA_PHY_CPHY) ? 0x00000141u : 0x00000041u;
}

uint32_t DadaSensorBuildCsidCaptureCtrl(const DADA_CSIPHY_DESC *phy, uint8_t vc, uint8_t dt) {
    uint32_t v = (uint32_t)(vc & 0x1Fu);
    uint32_t d = (uint32_t)(dt & 0x3Fu);
    uint32_t en = (phy && phy->phy_type == DADA_PHY_CPHY) ? 7u : 3u;
    return (v << 26) | (d << 20) | (v << 15) | (v << 10) | (d << 4) | en;
}

uint32_t DadaSensorBuildCsidRdiCfg0(uint8_t vc, uint8_t dt) {
    uint32_t v = (uint32_t)(vc & 0x1Fu);
    uint32_t d = (uint32_t)(dt & 0x3Fu);
    uint32_t fmt = 2u; /* MIPI_RAW_10 (0x2B) */
    if (d == 0x2Au) fmt = 1u;      /* MIPI_RAW_8 */
    else if (d == 0x2Cu) fmt = 3u; /* MIPI_RAW_12 */
    return 0x80000260u | (fmt << 12) | (v << 22) | (d << 16);
}

const DADA_CSIPHY_REG_OP *DadaCsiphyGetCommon2PhRegs(uint32_t *out_count) {
    if (out_count) *out_count = (uint32_t)(sizeof(gCsiphyCommon2Ph) / sizeof(gCsiphyCommon2Ph[0]));
    return gCsiphyCommon2Ph;
}

const DADA_CSIPHY_REG_OP *DadaCsiphyGet2PhRegs(uint32_t *out_count) {
    if (out_count) *out_count = (uint32_t)(sizeof(gCsiphy2PhRegs) / sizeof(gCsiphy2PhRegs[0]));
    return gCsiphy2PhRegs;
}

const DADA_CSIPHY_REG_OP *DadaCsiphyGetResetExit2PhRegs(uint32_t *out_count) {
    if (out_count) *out_count = (uint32_t)(sizeof(gCsiphyResetExit2Ph) / sizeof(gCsiphyResetExit2Ph[0]));
    return gCsiphyResetExit2Ph;
}

int DadaSensorComputeAeRegValues(uint32_t lens_id, uint32_t exposure_lines, uint32_t gain_q8,
                                 uint16_t *out_exp_reg, uint16_t *out_exp_val,
                                 uint16_t *out_gain_reg, uint16_t *out_gain_val,
                                 uint8_t *out_reg_val_bytes) {
    const DADA_LENS_DESC *lens = DadaSensorGetLensDesc(lens_id);
    if (!lens || !out_exp_reg || !out_exp_val || !out_gain_reg || !out_gain_val || !out_reg_val_bytes) {
        return -1;
    }

    if (exposure_lines < 1u) exposure_lines = 1u;
    if (exposure_lines > 0xFFFFu) exposure_lines = 0xFFFFu;
    if (gain_q8 < 0x100u) gain_q8 = 0x100u; /* min 1.0x */

    if (lens->reg_val_width == DADA_REG_VAL_WIDTH_16) {
        /* Samsung S5KJN5 (0x0226/0x0206) / S5KJN1 (0x0202/0x0204): CIT (lines), 1x = 32 = gain_q8 >> 3 */
        const uint16_t exp_reg  = lens->exp_reg  ? lens->exp_reg  : 0x0202u;
        const uint16_t gain_reg = lens->gain_reg ? lens->gain_reg : 0x0204u;
        uint32_t sam_gain = gain_q8 >> 3;
        if (sam_gain < 32u) sam_gain = 32u;
        if (sam_gain > 0xFFFFu) sam_gain = 0xFFFFu;
        *out_exp_reg       = exp_reg;
        *out_exp_val       = (uint16_t)exposure_lines;
        *out_gain_reg      = gain_reg;
        *out_gain_val      = (uint16_t)sam_gain;
        *out_reg_val_bytes = DADA_REG_VAL_WIDTH_16;
    } else {
        /* OmniVision OVX9100 (0x0100 = 1x) / OV32B40 (0x0800 = 1x, verified against init & mode7) */
        const uint16_t exp_base = (lens->exp_reg != 0u && lens->exp_reg != 0x0202u)
            ? ((lens->exp_reg == 0x3500u) ? 0x3501u : lens->exp_reg)
            : 0x3501u;
        const uint16_t gain_base = (lens->gain_reg != 0u && lens->gain_reg != 0x0204u)
            ? lens->gain_reg
            : 0x3508u;
        uint32_t ov_gain;
        if (lens_id == DADA_LENS_FRONT) {
            /* OV32B40 0x3508/0x3509 uses 1x = 0x0800 (Q11 = gain_q8 << 3), cap 15.5x (0x7C00) */
            if (gain_q8 <= 0x0100u) {
                ov_gain = 0x0800u;
            } else if (gain_q8 >= 0x0F80u) {
                ov_gain = 0x7C00u;
            } else {
                ov_gain = gain_q8 << 3;
            }
        } else {
            /* OVX9100 0x3508/0x3509 uses 1x = 0x0100 (Q8), cap 31.99x (0x1FFF) */
            ov_gain = (gain_q8 > 0x1FFFu) ? 0x1FFFu : gain_q8;
        }
        *out_exp_reg       = exp_base;
        *out_exp_val       = (uint16_t)exposure_lines;
        *out_gain_reg      = gain_base;
        *out_gain_val      = (uint16_t)ov_gain;
        *out_reg_val_bytes = DADA_REG_VAL_WIDTH_8;
    }
    return 0;
}

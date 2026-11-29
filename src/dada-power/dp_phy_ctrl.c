/* SPDX-License-Identifier: GPL-3.0-or-later */
/* SM8750 (dada) MDSS DisplayPort Controller + DISPCC DPTX0 + QMP Combo DP PHY/PLL implementation.
 * Register offsets verified against:
 *   - drivers/clk/qcom/dispcc-sm8750.c
 *   - drivers/phy/qualcomm/phy-qcom-qmp-combo.c (sm8750_usb3dpphy_cfg, qmp_combo_offsets_v8)
 *   - drivers/gpu/drm/msm/dp/{dp_reg.h, dp_aux.c, dp_ctrl.c}
 *   - Xiaomi 15 (dada) live.dts (qcom,dp_display@af54000, qcom,dp_pll@88eb000, wcd939x_i2c@e) */
#include "dp_phy_ctrl.h"

#define DP_GCC_PHYS                 0x00100000ULL
#define DP_GCC_SIZE                 0x00060000u
#define DP_TCSR_REF_PHYS            0x0F207000ULL
#define DP_TCSR_REF_SIZE            0x00001000u
#define TCSR_USB3_CLKREF_OFF        0x00000008u /* 0x0F207008: tcsr_usb3_clkref_en (BIT 0) */
#define DP_DISPCC_PHYS              0x0AF00000ULL
#define DP_DISPCC_SIZE              0x00010000u
#define DP_CTRL_PHYS                0x0AF54000ULL
#define DP_CTRL_SIZE                0x00004000u
#define DP_QMP_PHYS                 0x088E8000ULL
#define DP_QMP_SIZE                 0x00004000u

/* GCC clock / GDSC gates (verified on SM8750 live hardware & gcc-sm8750.c) */
#define GCC_DISP_AHB_CBCR           0x00027004u
#define GCC_DISP_HF_AXI_CBCR        0x00027008u
#define GCC_USB30_PRIM_GDSCR        0x00039004u
#define GCC_USB30_PRIM_MASTER_CBCR  0x00039018u
#define GCC_USB3_PRIM_PHY_AUX_CBCR  0x00039064u
#define GCC_USB3_PRIM_PHY_COM_CBCR  0x00039068u
#define GCC_USB3_PRIM_PHY_PIPE_CBCR 0x0003906Cu
#define GCC_CFG_NOC_USB3_AXI_CBCR   0x0003908Cu
#define GCC_USB3_DP_PHY_PRIM_BCR    0x00050008u
#define GCC_USB3_PHY_GDSCR          0x00050018u
#define GDSCR_PWR_ON                0x80000000u
#define CBCR_CLK_OFF                0x80000000u

/* DISPCC offsets (dispcc-sm8750.c) */
#define DISPCC_MDSS_GDSCR           0x9004u
#define DISPCC_MDSS_AHB_CBCR        0x80B0u
#define DISPCC_DPTX0_LINK_CBCR      0x804Cu
#define DISPCC_DPTX0_LINK_INTF_CBCR 0x8054u
#define DISPCC_DPTX0_PIXEL0_CBCR    0x805Cu
#define DISPCC_DPTX0_AUX_CBCR       0x8064u
#define DISPCC_DPTX0_LINK_RCGR      0x81E8u /* CMD=+0, CFG=+4 */
#define DISPCC_DPTX0_LINK_DIV       0x8200u
#define DISPCC_DPTX0_PIXEL0_RCGR    0x8204u /* CMD=+0, CFG=+4, M=+8, N=+C, D=+10 */
#define DISPCC_DPTX0_AUX_RCGR       0x8234u /* CMD=+0, CFG=+4 */

/* MDSS DP sub-block offsets relative to 0x0AF54000 (live.dts L41923) */
#define DP_AHB_OFF                  0x0000u
#define DP_AUX_OFF                  0x0200u
#define DP_LINK_OFF                 0x1000u
#define DP_P0_OFF                   0x2000u

/* DP_AHB registers */
#define REG_DP_HW_VERSION           (DP_AHB_OFF + 0x00u)
#define REG_DP_SW_RESET             (DP_AHB_OFF + 0x10u)
#define REG_DP_PHY_CTRL             (DP_AHB_OFF + 0x14u)
#define REG_DP_CLK_CTRL             (DP_AHB_OFF + 0x18u)
#define REG_DP_CLK_ACTIVE           (DP_AHB_OFF + 0x1Cu)
#define REG_DP_INTR_STATUS          (DP_AHB_OFF + 0x20u)
#define REG_DP_INTR_STATUS2         (DP_AHB_OFF + 0x24u)

/* DP_AUX registers */
#define REG_DP_HPD_CTRL             (DP_AUX_OFF + 0x00u)
#define REG_DP_HPD_INT_STATUS       (DP_AUX_OFF + 0x04u)
#define REG_DP_AUX_CTRL             (DP_AUX_OFF + 0x30u)
#define REG_DP_AUX_DATA             (DP_AUX_OFF + 0x34u)
#define REG_DP_AUX_TRANS_CTRL       (DP_AUX_OFF + 0x38u)
#define REG_DP_TIMEOUT_COUNT        (DP_AUX_OFF + 0x3Cu)
#define REG_DP_AUX_LIMITS           (DP_AUX_OFF + 0x40u)
#define REG_DP_AUX_STATUS           (DP_AUX_OFF + 0x44u)
#define REG_DP_PHY_AUX_INT_CLEAR    (DP_AUX_OFF + 0x4Cu)
#define REG_DP_PHY_AUX_INT_STATUS   (DP_AUX_OFF + 0xBCu)

/* DP_LINK registers */
#define REG_DP_MAINLINK_CTRL        (DP_LINK_OFF + 0x00u)
#define REG_DP_STATE_CTRL           (DP_LINK_OFF + 0x04u)
#define REG_DP_CONFIG_CTRL          (DP_LINK_OFF + 0x08u)
#define REG_DP_SW_MVID              (DP_LINK_OFF + 0x10u)
#define REG_DP_SW_NVID              (DP_LINK_OFF + 0x18u)
#define REG_DP_TOTAL_HOR_VER        (DP_LINK_OFF + 0x1Cu)
#define REG_DP_START_HOR_VER        (DP_LINK_OFF + 0x20u)
#define REG_DP_HSYNC_VSYNC_POL      (DP_LINK_OFF + 0x24u)
#define REG_DP_ACTIVE_HOR_VER       (DP_LINK_OFF + 0x28u)
#define REG_DP_MISC1_MISC0          (DP_LINK_OFF + 0x2Cu)
#define REG_DP_VALID_BOUNDARY       (DP_LINK_OFF + 0x30u)
#define REG_DP_VALID_BOUNDARY_2     (DP_LINK_OFF + 0x34u)
#define REG_DP_LANE_MAPPING         (DP_LINK_OFF + 0x38u)
#define REG_DP_MAINLINK_READY       (DP_LINK_OFF + 0x40u)
#define REG_DP_TU                   (DP_LINK_OFF + 0x4Cu)

/* DP_P0 registers (Timing Engine + Hardware TPG) */
#define REG_DP_BIST_ENABLE          (DP_P0_OFF + 0x00u)
#define REG_DP_TIMING_ENGINE_EN     (DP_P0_OFF + 0x10u)
#define REG_DP_INTF_CONFIG          (DP_P0_OFF + 0x14u)
#define REG_DP_INTF_HSYNC_CTL       (DP_P0_OFF + 0x18u)
#define REG_DP_INTF_VSYNC_PER_F0    (DP_P0_OFF + 0x1Cu)
#define REG_DP_INTF_VSYNC_PW_F0     (DP_P0_OFF + 0x24u)
#define REG_DP_INTF_DISP_V_START    (DP_P0_OFF + 0x2Cu)
#define REG_DP_INTF_DISP_V_END      (DP_P0_OFF + 0x34u)
#define REG_DP_INTF_ACT_V_START     (DP_P0_OFF + 0x3Cu)
#define REG_DP_INTF_ACT_V_END       (DP_P0_OFF + 0x44u)
#define REG_DP_INTF_DISP_HCTL       (DP_P0_OFF + 0x4Cu)
#define REG_DP_INTF_ACT_HCTL        (DP_P0_OFF + 0x50u)
#define REG_DP_INTF_POLARITY_CTL    (DP_P0_OFF + 0x58u)
#define REG_DP_TPG_MAIN_CONTROL     (DP_P0_OFF + 0x60u)
#define REG_DP_TPG_VIDEO_CONFIG     (DP_P0_OFF + 0x64u)

/* QMP Combo v8 sub-block offsets relative to 0x088E8000 (qmp_combo_offsets_v8) */
#define QMP_COM_OFF                 0x0000u
#define QMP_DP_SERDES_OFF           0x3000u
#define QMP_DP_TX0_OFF              0x3400u
#define QMP_DP_TX1_OFF              0x3800u
#define QMP_DP_PHY_OFF              0x3C00u

#define QMP_COM_PHY_MODE_CTRL       (QMP_COM_OFF + 0x00u)
#define QMP_COM_SW_RESET            (QMP_COM_OFF + 0x04u)
#define QMP_COM_POWER_DOWN_CTRL     (QMP_COM_OFF + 0x08u)
#define QMP_COM_SWI_CTRL            (QMP_COM_OFF + 0x0Cu)
#define QMP_COM_TYPEC_CTRL          (QMP_COM_OFF + 0x10u)
#define QMP_COM_TYPEC_PWRDN_CTRL    (QMP_COM_OFF + 0x14u)
#define QMP_COM_RESET_OVRD_CTRL     (QMP_COM_OFF + 0x1Cu)

/* QSERDES DP PHY registers (relative to QMP_DP_PHY_OFF = 0x3C00) */
#define DP_PHY_REV_ID0              0x000u
#define DP_PHY_REV_ID1              0x004u
#define DP_PHY_REV_ID2              0x008u
#define DP_PHY_REV_ID3              0x00Cu
#define DP_PHY_CFG                  0x010u
#define DP_PHY_CFG_1                0x014u
#define DP_PHY_PD_CTL               0x018u
#define DP_PHY_MODE                 0x01Cu
#define DP_PHY_AUX_CFG0             0x020u
#define DP_PHY_AUX_CFG1             0x024u
#define DP_PHY_AUX_CFG2             0x028u
#define DP_PHY_AUX_CFG3             0x02Cu
#define DP_PHY_AUX_CFG4             0x030u
#define DP_PHY_AUX_CFG5             0x034u
#define DP_PHY_AUX_CFG6             0x038u
#define DP_PHY_AUX_CFG7             0x03Cu
#define DP_PHY_AUX_CFG8             0x040u
#define DP_PHY_AUX_CFG9             0x044u
#define DP_PHY_AUX_INT_MASK         0x054u
#define DP_PHY_VCO_DIV              0x070u
#define DP_PHY_TX0_TX1_LANE_CTL     0x078u
#define DP_PHY_TX2_TX3_LANE_CTL     0x09Cu
#define DP_PHY_STATUS_V6            0x0E4u
#define DP_PHY_STATUS_V8            0x114u

/* QSERDES COM v6/v8 offsets (relative to QMP_DP_SERDES_OFF = 0x3000) */
#define COM_RESETSM_CNTRL           0x118u
#define COM_BIAS_EN_CLKBUFLR_EN     0x0DCu
#define COM_CMN_STATUS_V6           0x1D0u
#define COM_C_READY_STATUS_V6       0x1F8u
#define COM_CMN_STATUS_V8           0x2C8u
#define COM_C_READY_STATUS_V8       0x2F0u

/* QSERDES TX v6/v8 offsets (relative to QMP_DP_TX0_OFF / QMP_DP_TX1_OFF) */
#define TX_EMP_POST1_LVL            0x00Cu
#define TX_DRV_LVL                  0x014u
#define TX_TRANSCEIVER_BIAS_EN      0x054u
#define TX_HIGHZ_DRVR_EN            0x058u
#define TX_POL_INV                  0x05Cu

typedef struct { dp_u16 off; dp_u8 val; } QMP_REG_VAL;

/* Mainline sm8750_usb3dpphy_cfg -> qmp_v6_dp_serdes_tbl (phy-qcom-qmp-combo.c L1455) */
static const QMP_REG_VAL kSm8750DpSerdesInit[] = {
    { 0x17Cu, 0x15u }, /* SVS_MODE_CLK_SEL */
    { 0x110u, 0x3Bu }, /* SYSCLK_EN_SEL */
    { 0x0E4u, 0x02u }, /* SYS_CLK_CTRL */
    { 0x0E0u, 0x0Cu }, /* CLK_ENABLE1 */
    { 0x0E8u, 0x06u }, /* SYSCLK_BUF_ENABLE */
    { 0x164u, 0x30u }, /* CLK_SELECT */
    { 0x0F4u, 0x0Fu }, /* PLL_IVCO */
    { 0x078u, 0x36u }, /* PLL_CCTRL_MODE0 */
    { 0x074u, 0x16u }, /* PLL_RCTRL_MODE0 */
    { 0x070u, 0x06u }, /* CP_CTRL_MODE0 */
    { 0x090u, 0x00u }, /* DIV_FRAC_START1_MODE0 */
    { 0x174u, 0x12u }, /* CMN_CONFIG_1 */
    { 0x0A0u, 0x3Fu }, /* INTEGLOOP_GAIN0_MODE0 */
    { 0x0A4u, 0x00u }, /* INTEGLOOP_GAIN1_MODE0 */
    { 0x140u, 0x00u }, /* VCO_TUNE_MAP */
    { 0x0BCu, 0x0Au }, /* BG_TIMER */
    { 0x07Cu, 0x14u }, /* PLL_CORE_CLK_DIV_MODE0 */
    { 0x13Cu, 0x00u }, /* VCO_TUNE_CTRL */
    { 0x0DCu, 0x17u }, /* PLL_BIAS_EN_CLK_BUFLR_EN */
    { 0x170u, 0x0Fu }, /* CORE_CLK_EN */
};

/* Mainline sm8750_usb3dpphy_cfg -> qmp_v6_dp_serdes_tbl_{rbr,hbr,hbr2,hbr3} (L1637-1683) */
static const QMP_REG_VAL kSm8750DpSerdesRbr[] = {
    { 0x03Cu, 0x05u }, { 0x088u, 0x34u }, { 0x094u, 0xC0u }, { 0x098u, 0x0Bu },
    { 0x080u, 0x37u }, { 0x084u, 0x04u }, { 0x120u, 0x04u }, { 0x058u, 0x71u }, { 0x05Cu, 0x0Cu },
};
static const QMP_REG_VAL kSm8750DpSerdesHbr[] = {
    { 0x03Cu, 0x03u }, { 0x088u, 0x34u }, { 0x094u, 0xC0u }, { 0x098u, 0x0Bu },
    { 0x080u, 0x07u }, { 0x084u, 0x07u }, { 0x120u, 0x08u }, { 0x058u, 0x71u }, { 0x05Cu, 0x0Cu },
};
static const QMP_REG_VAL kSm8750DpSerdesHbr2[] = {
    { 0x03Cu, 0x01u }, { 0x088u, 0x46u }, { 0x094u, 0x00u }, { 0x098u, 0x05u },
    { 0x080u, 0x0Fu }, { 0x084u, 0x0Eu }, { 0x120u, 0x08u }, { 0x058u, 0x97u }, { 0x05Cu, 0x10u },
};
static const QMP_REG_VAL kSm8750DpSerdesHbr3[] = {
    { 0x03Cu, 0x00u }, { 0x088u, 0x34u }, { 0x094u, 0xC0u }, { 0x098u, 0x0Bu },
    { 0x080u, 0x17u }, { 0x084u, 0x15u }, { 0x120u, 0x08u }, { 0x058u, 0x71u }, { 0x05Cu, 0x0Cu },
};

/* Mainline sm8750_usb3dpphy_cfg -> qmp_v6_dp_tx_tbl (L1535) */
static const QMP_REG_VAL kSm8750DpTxInit[] = {
    { 0x0C8u, 0x40u }, /* VMODE_CTRL1 */
    { 0x020u, 0x30u }, /* PRE_STALL_LDO_BOOST_EN */
    { 0x02Cu, 0x3Bu }, /* INTERFACE_SELECT */
    { 0x008u, 0x0Fu }, /* CLKBUF_ENABLE */
    { 0x01Cu, 0x03u }, /* RESET_TSYNC_EN */
    { 0x0C0u, 0x0Fu }, /* TRAN_DRVR_EMP_EN */
    { 0x060u, 0x00u }, /* PARRATE_REC_DETECT_IDLE_EN */
    { 0x0C4u, 0x00u }, /* TX_INTERFACE_MODE */
    { 0x03Cu, 0x0Cu }, /* RES_CODE_LANE_OFFSET_TX */
    { 0x040u, 0x0Cu }, /* RES_CODE_LANE_OFFSET_RX */
    { 0x024u, 0x04u }, /* TX_BAND */
};

/* Stock Xiaomi 15 (dada) live.dts L41887-41890 voltage swing & pre-emphasis tables */
static const dp_u8 kDadaSwingHbrRbr[4][4] = {
    { 0x27u, 0x2Fu, 0x36u, 0x3Fu },
    { 0x31u, 0x3Eu, 0x3Fu, 0xFFu },
    { 0x36u, 0x3Fu, 0xFFu, 0xFFu },
    { 0x3Fu, 0xFFu, 0xFFu, 0xFFu },
};
static const dp_u8 kDadaPreHbrRbr[4][4] = {
    { 0x20u, 0x2Du, 0x34u, 0x3Au },
    { 0x20u, 0x2Eu, 0x35u, 0xFFu },
    { 0x20u, 0x2Eu, 0xFFu, 0xFFu },
    { 0x22u, 0xFFu, 0xFFu, 0xFFu },
};
static const dp_u8 kDadaSwingHbr23[4][4] = {
    { 0x22u, 0x32u, 0x36u, 0x3Au },
    { 0x29u, 0x39u, 0x3Fu, 0xFFu },
    { 0x30u, 0x3Fu, 0xFFu, 0xFFu },
    { 0x3Fu, 0xFFu, 0xFFu, 0xFFu },
};
static const dp_u8 kDadaPreHbr23[4][4] = {
    { 0x20u, 0x2Cu, 0x35u, 0x3Bu },
    { 0x22u, 0x2Eu, 0x36u, 0xFFu },
    { 0x22u, 0x31u, 0xFFu, 0xFFu },
    { 0x24u, 0xFFu, 0xFFu, 0xFFu },
};

static PUCHAR map_io(ULONGLONG phys, SIZE_T size, BOOLEAN ro) {
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)phys;
    return (PUCHAR)MmMapIoSpaceEx(pa, size, (ro ? PAGE_READONLY : PAGE_READWRITE) | PAGE_NOCACHE);
}

static void unmap_io(PUCHAR *p, SIZE_T size) {
    if (*p) { MmUnmapIoSpace(*p, size); *p = NULL; }
}

static __forceinline dp_u32 rd32(PUCHAR base, dp_u32 off) {
    return READ_REGISTER_ULONG((volatile ULONG *)(base + off));
}

static __forceinline void wr32(PUCHAR base, dp_u32 off, dp_u32 val) {
    WRITE_REGISTER_ULONG((volatile ULONG *)(base + off), val);
    KeMemoryBarrier();
}

static BOOLEAN poll_mask(PUCHAR base, dp_u32 off, dp_u32 mask, dp_u32 want, ULONG timeout_us, dp_u32 *last_out) {
    dp_u32 v = 0u;
    for (ULONG elapsed = 0; elapsed <= timeout_us; elapsed += 50u) {
        v = rd32(base, off);
        if ((v & mask) == want) {
            if (last_out) *last_out = v;
            return TRUE;
        }
        KeStallExecutionProcessor(50u);
    }
    if (last_out) *last_out = v;
    return FALSE;
}

static void write_tbl(PUCHAR base, const QMP_REG_VAL *tbl, unsigned count) {
    for (unsigned i = 0; i < count; i++) {
        wr32(base, tbl[i].off, tbl[i].val);
    }
}

NTSTATUS DpHwInit(DP_HW_CTX *hw) {
    RtlZeroMemory(hw, sizeof(*hw));
    hw->Gcc     = map_io(DP_GCC_PHYS, DP_GCC_SIZE, FALSE);
    hw->TcsrRef = map_io(DP_TCSR_REF_PHYS, DP_TCSR_REF_SIZE, FALSE);
    hw->Dispcc  = map_io(DP_DISPCC_PHYS, DP_DISPCC_SIZE, FALSE);
    hw->DpCtrl  = map_io(DP_CTRL_PHYS, DP_CTRL_SIZE, FALSE);
    hw->Qmp     = map_io(DP_QMP_PHYS, DP_QMP_SIZE, FALSE);
    return STATUS_SUCCESS;
}

VOID DpHwUninit(DP_HW_CTX *hw) {
    unmap_io(&hw->Qmp, DP_QMP_SIZE);
    unmap_io(&hw->DpCtrl, DP_CTRL_SIZE);
    unmap_io(&hw->Dispcc, DP_DISPCC_SIZE);
    unmap_io(&hw->TcsrRef, DP_TCSR_REF_SIZE);
    unmap_io(&hw->Gcc, DP_GCC_SIZE);
}

static BOOLEAN check_disp_domain_on(DP_HW_CTX *hw, DADA_POWER_DP_REP *rep) {
    if (!hw->Gcc || !hw->Dispcc) return FALSE;
    dp_u32 g_ahb = rd32(hw->Gcc, GCC_DISP_AHB_CBCR);
    dp_u32 g_axi = rd32(hw->Gcc, GCC_DISP_HF_AXI_CBCR);
    dp_u32 mdss_gdsc = rd32(hw->Dispcc, DISPCC_MDSS_GDSCR);
    dp_u32 mdss_ahb  = rd32(hw->Dispcc, DISPCC_MDSS_AHB_CBCR);
    if (rep) {
        rep->DispccMdssGdscr = mdss_gdsc;
        rep->DispccAhbCbcr   = mdss_ahb;
        rep->DispccAuxCbcr   = rd32(hw->Dispcc, DISPCC_DPTX0_AUX_CBCR);
        rep->DispccLinkCbcr  = rd32(hw->Dispcc, DISPCC_DPTX0_LINK_CBCR);
        rep->DispccPixelCbcr = rd32(hw->Dispcc, DISPCC_DPTX0_PIXEL0_CBCR);
    }
    return (g_ahb != MAXULONG && (g_ahb & 1u) != 0u) &&
           (g_axi != MAXULONG && (g_axi & 1u) != 0u) &&
           (mdss_gdsc != MAXULONG && ((mdss_gdsc & (1u << 16)) != 0u || (mdss_gdsc & GDSCR_PWR_ON) != 0u)) &&
           (mdss_ahb != MAXULONG && (mdss_ahb & 1u) != 0u);
}

static BOOLEAN check_usb_phy_domain_on(DP_HW_CTX *hw, DADA_POWER_DP_REP *rep) {
    if (!hw->Gcc) return FALSE;
    dp_u32 u30 = rd32(hw->Gcc, GCC_USB30_PRIM_GDSCR);
    dp_u32 phy = rd32(hw->Gcc, GCC_USB3_PHY_GDSCR);
    dp_u32 m_cbcr = rd32(hw->Gcc, GCC_USB30_PRIM_MASTER_CBCR);
    dp_u32 a_cbcr = rd32(hw->Gcc, GCC_CFG_NOC_USB3_AXI_CBCR);
    if (rep) {
        rep->GccUsb30Gdscr   = u30;
        rep->GccUsb3PhyGdscr = phy;
    }
    return (u30 != MAXULONG && (u30 & GDSCR_PWR_ON) != 0u) &&
           (phy != MAXULONG && (phy & GDSCR_PWR_ON) != 0u) &&
           (m_cbcr != MAXULONG && (m_cbcr & CBCR_CLK_OFF) == 0u) &&
           (a_cbcr != MAXULONG && (a_cbcr & CBCR_CLK_OFF) == 0u);
}

static BOOLEAN rcg_set_parent(PUCHAR dispcc, dp_u32 cmd_off, dp_u32 src_sel, dp_u32 hid_div) {
    dp_u32 cfg = ((src_sel & 0x7u) << 8) | (hid_div & 0x1Fu);
    wr32(dispcc, cmd_off + 4u, cfg);
    dp_u32 cmd = rd32(dispcc, cmd_off);
    wr32(dispcc, cmd_off, cmd | 1u); /* UPDATE */
    return poll_mask(dispcc, cmd_off, 1u, 0u, 2000u, NULL);
}

static BOOLEAN enable_branch(PUCHAR dispcc, dp_u32 cbcr_off, BOOLEAN *added_flag) {
    dp_u32 v = rd32(dispcc, cbcr_off);
    if (v == MAXULONG) return FALSE;
    if ((v & 1u) == 0u) {
        wr32(dispcc, cbcr_off, v | 1u);
        if (added_flag) *added_flag = TRUE;
    }
    dp_u32 last = 0u;
    if (poll_mask(dispcc, cbcr_off, CBCR_CLK_OFF, 0u, 3000u, &last)) return TRUE;
    return ((last & 1u) != 0u) && (((last >> 28) & 7u) == 2u);
}

static void disable_branch_if_added(PUCHAR dispcc, dp_u32 cbcr_off, BOOLEAN *added_flag) {
    if (!dispcc || !added_flag || !(*added_flag)) return;
    dp_u32 v = rd32(dispcc, cbcr_off);
    if (v != MAXULONG) {
        wr32(dispcc, cbcr_off, v & ~1u);
    }
    *added_flag = FALSE;
}

static void qmp_dp_aux_init_hw(DP_HW_CTX *hw) {
    PUCHAR phy = hw->Qmp + QMP_DP_PHY_OFF;
    PUCHAR com = hw->Qmp + QMP_DP_SERDES_OFF;
    /* qmp_v4_dp_aux_init + dada live.dts aux-cfg0..9 (L41905-41914) */
    wr32(phy, DP_PHY_PD_CTL, 0x01u | 0x02u | 0x04u | 0x20u | 0x40u);
    wr32(com, COM_BIAS_EN_CLKBUFLR_EN, 0x17u);
    wr32(phy, DP_PHY_AUX_CFG0, 0x00u);
    wr32(phy, DP_PHY_AUX_CFG1, 0x13u);
    wr32(phy, DP_PHY_AUX_CFG2, 0xA4u);
    wr32(phy, DP_PHY_AUX_CFG3, 0x00u);
    wr32(phy, DP_PHY_AUX_CFG4, 0x0Au);
    wr32(phy, DP_PHY_AUX_CFG5, 0x26u);
    wr32(phy, DP_PHY_AUX_CFG6, 0x0Au);
    wr32(phy, DP_PHY_AUX_CFG7, 0x03u);
    wr32(phy, DP_PHY_AUX_CFG8, 0xB7u);
    wr32(phy, DP_PHY_AUX_CFG9, 0x03u);
    wr32(phy, DP_PHY_AUX_INT_MASK, 0x1Fu);
}

static void qmp_dp_set_swing(DP_HW_CTX *hw, dp_u32 rate_mbps, dp_u8 vs, dp_u8 pe) {
    if (vs > 3u) vs = 3u;
    if (pe > 3u) pe = 3u;
    if (vs + pe > 3u) pe = (dp_u8)(3u - vs);
    BOOLEAN high = (rate_mbps >= 5400u);
    dp_u8 drv = high ? kDadaSwingHbr23[vs][pe] : kDadaSwingHbrRbr[vs][pe];
    dp_u8 emp = high ? kDadaPreHbr23[vs][pe]   : kDadaPreHbrRbr[vs][pe];
    if (drv == 0xFFu) drv = 0x3Fu;
    if (emp == 0xFFu) emp = 0x20u;
    wr32(hw->Qmp + QMP_DP_TX0_OFF, TX_DRV_LVL, drv);
    wr32(hw->Qmp + QMP_DP_TX1_OFF, TX_DRV_LVL, drv);
    wr32(hw->Qmp + QMP_DP_TX0_OFF, TX_EMP_POST1_LVL, emp);
    wr32(hw->Qmp + QMP_DP_TX1_OFF, TX_EMP_POST1_LVL, emp);
}

static BOOLEAN qmp_dp_power_on_and_lock(
    DP_HW_CTX *hw,
    dp_u32 rate_mbps,
    dp_u8 lanes,
    BOOLEAN reverse_cc2,
    dp_u32 *cready_out,
    dp_u32 *cmn_out,
    dp_u32 *physt_out
) {
    PUCHAR com = hw->Qmp + QMP_DP_SERDES_OFF;
    PUCHAR tx0 = hw->Qmp + QMP_DP_TX0_OFF;
    PUCHAR tx1 = hw->Qmp + QMP_DP_TX1_OFF;
    PUCHAR phy = hw->Qmp + QMP_DP_PHY_OFF;

    const QMP_REG_VAL *rate_tbl = kSm8750DpSerdesRbr;
    unsigned rate_cnt = RTL_NUMBER_OF(kSm8750DpSerdesRbr);
    dp_u32 vco_div = 0x1u;
    if (rate_mbps == 2700u) {
        rate_tbl = kSm8750DpSerdesHbr;  rate_cnt = RTL_NUMBER_OF(kSm8750DpSerdesHbr);  vco_div = 0x1u;
    } else if (rate_mbps == 5400u) {
        rate_tbl = kSm8750DpSerdesHbr2; rate_cnt = RTL_NUMBER_OF(kSm8750DpSerdesHbr2); vco_div = 0x2u;
    } else if (rate_mbps == 8100u) {
        rate_tbl = kSm8750DpSerdesHbr3; rate_cnt = RTL_NUMBER_OF(kSm8750DpSerdesHbr3); vco_div = 0x0u;
    }

    /* Enable DP mode in DP_COM alongside existing USB3 mode (bit 1 = DP, bit 0 = USB3)
     * and release SW_DPPHY_RESET | SW_DPPHY_RESET_MUX (bits 0..1 of RESET_OVRD_CTRL @ 0x1C)
     * which UEFI leaves asserted in USB3-only mode (phy-qcom-qmp-combo.c L4176-4214)! */
    dp_u32 cur_mode = rd32(hw->Qmp, QMP_COM_PHY_MODE_CTRL) & 0xFFu;
    dp_u32 cur_ovrd = rd32(hw->Qmp, QMP_COM_RESET_OVRD_CTRL) & 0xFFu;
    wr32(hw->Qmp, QMP_COM_POWER_DOWN_CTRL, 0x01u);
    wr32(hw->Qmp, QMP_COM_PHY_MODE_CTRL, cur_mode | 0x02u);
    wr32(hw->Qmp, QMP_COM_RESET_OVRD_CTRL, cur_ovrd & ~0x03u);
    wr32(hw->Qmp, QMP_COM_SWI_CTRL, (rd32(hw->Qmp, QMP_COM_SWI_CTRL) & 0xFFu) & ~0x03u);
    wr32(hw->Qmp, QMP_COM_SW_RESET, (rd32(hw->Qmp, QMP_COM_SW_RESET) & 0xFFu) & ~0x01u);
    KeStallExecutionProcessor(100u);

    qmp_dp_aux_init_hw(hw);

    write_tbl(com, kSm8750DpSerdesInit, RTL_NUMBER_OF(kSm8750DpSerdesInit));
    write_tbl(com, rate_tbl, rate_cnt);
    write_tbl(tx0, kSm8750DpTxInit, RTL_NUMBER_OF(kSm8750DpTxInit));
    write_tbl(tx1, kSm8750DpTxInit, RTL_NUMBER_OF(kSm8750DpTxInit));
    qmp_dp_set_swing(hw, rate_mbps, 0u, 0u);

    /* qmp_v456_configure_dp_phy */
    wr32(phy, DP_PHY_CFG_1, 0x0Fu);
    dp_u32 pd = 0x01u | 0x04u | 0x20u | 0x40u;
    if (lanes == 4u || reverse_cc2)  pd |= 0x08u; /* LANE_0_1 */
    if (lanes == 4u || !reverse_cc2) pd |= 0x10u; /* LANE_2_3 */
    wr32(phy, DP_PHY_PD_CTL, pd);
    wr32(phy, DP_PHY_MODE, reverse_cc2 ? 0x4Cu : 0x5Cu);

    wr32(phy, DP_PHY_AUX_CFG1, 0x13u);
    wr32(phy, DP_PHY_AUX_CFG2, 0xA4u);
    wr32(phy, DP_PHY_TX0_TX1_LANE_CTL, 0x05u);
    wr32(phy, DP_PHY_TX2_TX3_LANE_CTL, 0x05u);
    wr32(phy, DP_PHY_VCO_DIV, vco_div);

    wr32(phy, DP_PHY_CFG, 0x01u);
    wr32(phy, DP_PHY_CFG, 0x05u);
    wr32(phy, DP_PHY_CFG, 0x01u);
    wr32(phy, DP_PHY_CFG, 0x09u);
    wr32(com, COM_RESETSM_CNTRL, 0x20u);

    /* Poll V8 (0x2F0/0x2C8, sm8750 qmp_v8_usb3phy_regs_layout) AND V6 (0x1F8/0x1D0) simultaneously */
    dp_u32 cr6 = 0u, cr8 = 0u, cmn6 = 0u, cmn8 = 0u, st6 = 0u, st8 = 0u;
    BOOLEAN ok_cr = FALSE, ok_cmn = FALSE, ok_phy = FALSE;
    for (ULONG us = 0u; us <= 10000u; us += 50u) {
        cr6 = rd32(com, COM_C_READY_STATUS_V6);
        cr8 = rd32(com, COM_C_READY_STATUS_V8);
        if (((cr8 & 0x01u) != 0u) || ((cr6 & 0x01u) != 0u)) { ok_cr = TRUE; break; }
        KeStallExecutionProcessor(50u);
    }
    for (ULONG us = 0u; us <= 10000u; us += 50u) {
        cmn6 = rd32(com, COM_CMN_STATUS_V6);
        cmn8 = rd32(com, COM_CMN_STATUS_V8);
        if (((cmn8 & 0x03u) == 0x03u) || ((cmn6 & 0x03u) == 0x03u)) { ok_cmn = TRUE; break; }
        KeStallExecutionProcessor(50u);
    }

    wr32(phy, DP_PHY_CFG, 0x19u);
    for (ULONG us = 0u; us <= 10000u; us += 50u) {
        st6 = rd32(phy, DP_PHY_STATUS_V6);
        st8 = rd32(phy, DP_PHY_STATUS_V8);
        if (((st6 & 0x03u) == 0x03u) || ((st8 & 0x03u) == 0x03u)) { ok_phy = TRUE; break; }
        KeStallExecutionProcessor(50u);
    }

    /* Configure TX lane bias/drvr & final TSYNC toggle (qmp_v4_configure_dp_phy L3952-3993) */
    dp_u32 bias0 = 0x3Fu, bias1 = 0x3Fu, drvr0 = 0x10u, drvr1 = 0x10u;
    if (lanes == 2u) {
        bias0 = reverse_cc2 ? 0x3Fu : 0x15u;
        bias1 = reverse_cc2 ? 0x15u : 0x3Fu;
    } else if (lanes == 1u) {
        bias0 = reverse_cc2 ? 0x3Eu : 0x15u;
        bias1 = reverse_cc2 ? 0x15u : 0x3Eu;
        drvr0 = reverse_cc2 ? 0x13u : 0x10u;
        drvr1 = reverse_cc2 ? 0x10u : 0x13u;
    }
    wr32(tx0, TX_HIGHZ_DRVR_EN, drvr0);
    wr32(tx0, TX_TRANSCEIVER_BIAS_EN, bias0);
    wr32(tx1, TX_HIGHZ_DRVR_EN, drvr1);
    wr32(tx1, TX_TRANSCEIVER_BIAS_EN, bias1);

    wr32(phy, DP_PHY_CFG, 0x18u);
    KeStallExecutionProcessor(2000u);
    wr32(phy, DP_PHY_CFG, 0x19u);
    (void)poll_mask(phy, DP_PHY_STATUS_V6, 0x02u, 0x02u, 5000u, &st6);
    st8 = rd32(phy, DP_PHY_STATUS_V8);

    wr32(tx0, TX_POL_INV, 0x0Au);
    wr32(tx1, TX_POL_INV, 0x0Au);
    qmp_dp_set_swing(hw, rate_mbps, 0u, 0u);

    /* Pack low byte = V6 offset, high byte = V8 offset for crystal-clear silicon diagnostics */
    if (cready_out) *cready_out = ((cr8 & 0xFFu) << 8) | (cr6 & 0xFFu);
    if (cmn_out)    *cmn_out    = ((cmn8 & 0xFFu) << 8) | (cmn6 & 0xFFu);
    if (physt_out)  *physt_out  = ((st8 & 0xFFu) << 8) | (st6 & 0xFFu);
    return ok_cr && ok_cmn && ok_phy;
}

static void qmp_dp_power_off_hw(DP_HW_CTX *hw, dp_u32 restore_com_mode) {
    if (!hw->Qmp) return;
    wr32(hw->Qmp + QMP_DP_PHY_OFF, DP_PHY_PD_CTL, 0x02u); /* DP_PHY_PD_CTL_PSR_PWRDN */
    wr32(hw->Qmp, QMP_COM_PHY_MODE_CTRL, restore_com_mode & 0xFFu);
}

VOID DpHwProbe(DP_HW_CTX *hw, DP_I2C_BUS *i2c3, PUCHAR gpio152, DADA_POWER_DP_REP *rep) {
    RtlZeroMemory(rep, sizeof(*rep));
    rep->Size    = sizeof(*rep);
    rep->Version = DADA_POWER_ABI_VERSION;
    rep->Op      = DADA_DP_OP_PROBE;

    /* 1. Probe WCD939x@0e SBU AUX switch over I2C3 (non-destructive) */
    DP_WCD939X_STATE wcd;
    if (i2c3 && DpWcd939xProbe(i2c3, gpio152, &wcd)) {
        rep->WcdPresent        = wcd.Present;
        rep->WcdSwEnable403    = wcd.SwEnable403;
        rep->WcdSwSelect404    = wcd.SwSelect404;
        rep->WcdUsbSsCntl419   = wcd.UsbSsCntl419;
        rep->WcdDispAuxpCtl081 = wcd.DispAuxpCtl081;
        rep->WcdResetGpioHigh  = wcd.ResetGpioHigh;
    } else if (gpio152) {
        rep->WcdResetGpioHigh = (READ_REGISTER_ULONG((volatile ULONG *)(gpio152 + 4u)) & 1u) ? 1u : 0u;
    }

    /* 2. Probe DISPCC & MDSS DP Controller (strictly gated on MDSS GDSC + AHB) */
    BOOLEAN disp_on = check_disp_domain_on(hw, rep);
    rep->DispDomainOn = disp_on ? 1u : 0u;
    if (disp_on && hw->DpCtrl) {
        BOOLEAN added_aux = FALSE;
        (void)rcg_set_parent(hw->Dispcc, DISPCC_DPTX0_AUX_RCGR, 0u, 1u); /* BI_TCXO 19.2MHz */
        if (enable_branch(hw->Dispcc, DISPCC_DPTX0_AUX_CBCR, &added_aux)) {
            rep->DispccAuxCbcr  = rd32(hw->Dispcc, DISPCC_DPTX0_AUX_CBCR);
            rep->DpHwVersion    = rd32(hw->DpCtrl, REG_DP_HW_VERSION);
            rep->DpAuxStatus    = rd32(hw->DpCtrl, REG_DP_AUX_STATUS);
            rep->DpHpdIntStatus = rd32(hw->DpCtrl, REG_DP_HPD_INT_STATUS);
            disable_branch_if_added(hw->Dispcc, DISPCC_DPTX0_AUX_CBCR, &added_aux);
        }
    }

    /* 3. Probe QMP Combo DP PHY revision (strictly gated on USB30 + USB3_PHY GDSCs) */
    BOOLEAN phy_on = check_usb_phy_domain_on(hw, rep);
    rep->UsbPhyDomainOn = phy_on ? 1u : 0u;
    if (phy_on && hw->Qmp) {
        PUCHAR dp_phy = hw->Qmp + QMP_DP_PHY_OFF;
        rep->QmpComMode00 = rd32(hw->Qmp, QMP_COM_PHY_MODE_CTRL);
        rep->QmpDpPhyRev  = (rd32(dp_phy, DP_PHY_REV_ID0) & 0xFFu) |
                            ((rd32(dp_phy, DP_PHY_REV_ID1) & 0xFFu) << 8) |
                            ((rd32(dp_phy, DP_PHY_REV_ID2) & 0xFFu) << 16) |
                            ((rd32(dp_phy, DP_PHY_REV_ID3) & 0xFFu) << 24);
        rep->QmpDpPhyStatus = rd32(dp_phy, DP_PHY_STATUS_V6);
    }

    rep->Ok = (rep->DpHwVersion != 0u && rep->DpHwVersion != MAXULONG) ? 1u : 0u;
}

VOID DpHwSelfTestPll(DP_HW_CTX *hw, DP_I2C_BUS *i2c3, PUCHAR gpio152, DADA_POWER_DP_REP *rep) {
    DpHwProbe(hw, i2c3, gpio152, rep);
    rep->Op = DADA_DP_OP_SELFTEST_PLL;
    if (!rep->UsbPhyDomainOn || !hw->Qmp) {
        rep->Ok = 0u;
        return;
    }

    /* Ensure 19.2MHz QMP USB3/DP reference clock (tcsr_usb3_clkref_en @ 0x0F207008),
     * GCC USB3 PHY AUX/COM/PIPE clocks (0x39064/0x39068/0x3906C), GCC_USB3_DP_PHY_PRIM_BCR (0x50008),
     * and DISPCC DPTX0 AUX clock + MDSS DP_PHY_CTRL (0x0AF54014) are all out of reset! */
    BOOLEAN added_ref = FALSE, added_aux = FALSE, added_com_aux = FALSE, added_pipe = FALSE, added_dp_aux = FALSE;
    dp_u32 orig_dp_bcr = 0u;
    if (hw->TcsrRef) {
        dp_u32 tr = rd32(hw->TcsrRef, TCSR_USB3_CLKREF_OFF);
        if (tr != MAXULONG && (tr & 1u) == 0u) {
            wr32(hw->TcsrRef, TCSR_USB3_CLKREF_OFF, tr | 1u);
            added_ref = TRUE;
            KeStallExecutionProcessor(200u);
        }
    }
    if (hw->Gcc) {
        (void)enable_branch(hw->Gcc, GCC_USB3_PRIM_PHY_AUX_CBCR, &added_aux);
        (void)enable_branch(hw->Gcc, GCC_USB3_PRIM_PHY_COM_CBCR, &added_com_aux);
        (void)enable_branch(hw->Gcc, GCC_USB3_PRIM_PHY_PIPE_CBCR, &added_pipe);
        orig_dp_bcr = rd32(hw->Gcc, GCC_USB3_DP_PHY_PRIM_BCR);
        if (orig_dp_bcr != MAXULONG && (orig_dp_bcr & 1u) != 0u) {
            wr32(hw->Gcc, GCC_USB3_DP_PHY_PRIM_BCR, orig_dp_bcr & ~1u);
            KeStallExecutionProcessor(200u);
        }
    }
    if (rep->DispDomainOn && hw->Dispcc && hw->DpCtrl) {
        (void)rcg_set_parent(hw->Dispcc, DISPCC_DPTX0_AUX_RCGR, 0u, 1u);
        if (enable_branch(hw->Dispcc, DISPCC_DPTX0_AUX_CBCR, &added_dp_aux)) {
            wr32(hw->DpCtrl, REG_DP_PHY_CTRL, 0u);
        }
    }

    dp_u32 orig_mode = rd32(hw->Qmp, QMP_COM_PHY_MODE_CTRL) & 0xFFu;
    dp_u32 orig_ovrd = rd32(hw->Qmp, QMP_COM_RESET_OVRD_CTRL) & 0xFFu;
    dp_u32 cr = 0u, cmn = 0u, st = 0u;
    static const dp_u32 kTestRates[3] = { 1620u, 2700u, 5400u };
    dp_u32 mask = 0u;

    for (unsigned i = 0; i < 3u; i++) {
        if (qmp_dp_power_on_and_lock(hw, kTestRates[i], 2u, FALSE, &cr, &cmn, &st)) {
            mask |= (1u << i);
        }
        rep->PllCReady[i]    = cr;
        rep->PllCmnStatus[i] = cmn;
        rep->PllPhyStatus[i] = st;
    }

    /* If PLL didn't lock, expose diagnostic readbacks in DpAuxStatus/QmpDpPhyStatus */
    if (mask == 0u) {
        dp_u32 pd_rb = rd32(hw->Qmp + QMP_DP_PHY_OFF, DP_PHY_PD_CTL) & 0xFFu;
        dp_u32 bi_rb = rd32(hw->Qmp + QMP_DP_SERDES_OFF, COM_BIAS_EN_CLKBUFLR_EN) & 0xFFu;
        dp_u32 ov_rb = rd32(hw->Qmp, QMP_COM_RESET_OVRD_CTRL) & 0xFFu;
        dp_u32 tr_rb = hw->TcsrRef ? (rd32(hw->TcsrRef, TCSR_USB3_CLKREF_OFF) & 0xFFu) : 0xFFu;
        rep->QmpDpPhyStatus = (pd_rb << 24) | (bi_rb << 16) | (ov_rb << 8) | tr_rb;
        rep->DpAuxStatus    = ((orig_ovrd & 0xFFu) << 8) | (orig_dp_bcr & 0xFFu);
    }

    /* Cleanly power down DP PHY and restore original COM mode, reset override, and temp clocks */
    qmp_dp_power_off_hw(hw, orig_mode);
    wr32(hw->Qmp, QMP_COM_RESET_OVRD_CTRL, orig_ovrd);
    disable_branch_if_added(hw->Dispcc, DISPCC_DPTX0_AUX_CBCR, &added_dp_aux);
    if (hw->Gcc && orig_dp_bcr != MAXULONG && (orig_dp_bcr & 1u) != 0u) {
        wr32(hw->Gcc, GCC_USB3_DP_PHY_PRIM_BCR, orig_dp_bcr);
    }
    disable_branch_if_added(hw->Gcc, GCC_USB3_PRIM_PHY_PIPE_CBCR, &added_pipe);
    disable_branch_if_added(hw->Gcc, GCC_USB3_PRIM_PHY_COM_CBCR, &added_com_aux);
    disable_branch_if_added(hw->Gcc, GCC_USB3_PRIM_PHY_AUX_CBCR, &added_aux);
    if (added_ref && hw->TcsrRef) {
        wr32(hw->TcsrRef, TCSR_USB3_CLKREF_OFF, rd32(hw->TcsrRef, TCSR_USB3_CLKREF_OFF) & ~1u);
    }

    rep->PllLockMask = mask;
    rep->Ok = (mask == 0x7u) ? 1u : 0u;
}

VOID DpHwSelfTestSbu(DP_HW_CTX *hw, DP_I2C_BUS *i2c3, PUCHAR gpio152, DADA_POWER_DP_REP *rep) {
    DpHwProbe(hw, i2c3, gpio152, rep);
    rep->Op = DADA_DP_OP_SELFTEST_SBU;
    if (!rep->WcdPresent || !i2c3) {
        rep->Ok = 0u;
        return;
    }

    dp_u8 cc1_en = 0u, cc1_sel = 0u, cc2_en = 0u, cc2_sel = 0u;
    BOOLEAN ok1 = DpWcd939xSetAuxMode(i2c3, TRUE, FALSE, TRUE) &&
                  DpWcd939xReadReg(i2c3, 0x403u, &cc1_en) &&
                  DpWcd939xReadReg(i2c3, 0x404u, &cc1_sel);
    BOOLEAN ok2 = DpWcd939xSetAuxMode(i2c3, TRUE, TRUE, TRUE) &&
                  DpWcd939xReadReg(i2c3, 0x403u, &cc2_en) &&
                  DpWcd939xReadReg(i2c3, 0x404u, &cc2_sel);
    /* Restore normal USB-only mode cleanly */
    BOOLEAN ok3 = DpWcd939xSetAuxMode(i2c3, FALSE, FALSE, TRUE);

    rep->SbuTestCc1 = ((dp_u32)cc1_en << 8) | cc1_sel;
    rep->SbuTestCc2 = ((dp_u32)cc2_en << 8) | cc2_sel;
    rep->Ok = (ok1 && ok2 && ok3 &&
               (cc1_en & 0x60u) == 0x60u && (cc1_sel & 0xC0u) == 0x40u &&
               (cc2_en & 0x60u) == 0x60u && (cc2_sel & 0xC0u) == 0x80u) ? 1u : 0u;
}

BOOLEAN DpHwAuxTransfer(
    DP_HW_CTX *hw,
    BOOLEAN native,
    BOOLEAN is_read,
    dp_u32 addr,
    dp_u8 *buf,
    dp_u32 len,
    BOOLEAN no_send_stop,
    dp_u32 *actual_out
) {
    if (actual_out) *actual_out = 0u;
    if (!hw || !hw->DpCtrl || len == 0u || len > 16u || !buf) return FALSE;

    dp_u8 hdr[4];
    hdr[0] = (dp_u8)(((addr >> 16) & 0x0Fu) | (is_read ? 0x10u : 0x00u));
    hdr[1] = (dp_u8)((addr >> 8) & 0xFFu);
    hdr[2] = (dp_u8)(addr & 0xFFu);
    hdr[3] = (dp_u8)(len - 1u);

    dp_u32 tx_bytes = is_read ? 4u : (4u + len);
    for (dp_u32 i = 0; i < tx_bytes; i++) {
        dp_u32 b = (i < 4u) ? hdr[i] : buf[i - 4u];
        dp_u32 reg = ((b & 0xFFu) << 8) | (i == 0u ? 0x80000000u : 0u);
        wr32(hw->DpCtrl, REG_DP_AUX_DATA, reg);
    }

    wr32(hw->DpCtrl, REG_DP_AUX_TRANS_CTRL, 0u);
    /* Clear PHY AUX interrupts (dp_aux.c L64-70) & AHB AUX status bits */
    (void)rd32(hw->DpCtrl, REG_DP_PHY_AUX_INT_STATUS);
    wr32(hw->DpCtrl, REG_DP_PHY_AUX_INT_CLEAR, 0x1Fu);
    wr32(hw->DpCtrl, REG_DP_PHY_AUX_INT_CLEAR, 0x9Fu);
    wr32(hw->DpCtrl, REG_DP_PHY_AUX_INT_CLEAR, 0x00u);
    wr32(hw->DpCtrl, REG_DP_INTR_STATUS, 0x09249248u);

    dp_u32 ctrl = 0x200u; /* GO */
    if (!native) {
        ctrl |= 0x100u; /* I2C */
        if (no_send_stop) ctrl |= 0x800u;
    }
    wr32(hw->DpCtrl, REG_DP_AUX_TRANS_CTRL, ctrl);

    /* Poll up to 40ms for AUX_XFER_DONE (bit 3) or any error bit */
    dp_u32 intr = 0u;
    const dp_u32 err_mask = (1u << 6) | (1u << 9) | (1u << 12) | (1u << 15) | (1u << 18) | (1u << 21) | (1u << 27);
    for (ULONG us = 0; us < 40000u; us += 100u) {
        intr = rd32(hw->DpCtrl, REG_DP_INTR_STATUS);
        if (intr & ((1u << 3) | err_mask)) break;
        KeStallExecutionProcessor(100u);
    }
    wr32(hw->DpCtrl, REG_DP_AUX_TRANS_CTRL, 0u);
    if ((intr & (1u << 3)) == 0u || (intr & err_mask) != 0u) return FALSE;

    if (is_read) {
        wr32(hw->DpCtrl, REG_DP_AUX_DATA, 0x80000001u); /* INDEX_WRITE | READ */
        (void)rd32(hw->DpCtrl, REG_DP_AUX_DATA);        /* discard first dummy byte */
        dp_u32 got = 0u;
        for (dp_u32 i = 0; i < len; i++) {
            dp_u32 v = rd32(hw->DpCtrl, REG_DP_AUX_DATA);
            buf[i] = (dp_u8)((v >> 8) & 0xFFu);
            if (((v >> 16) & 0xFFu) != i) break;
            got++;
        }
        if (actual_out) *actual_out = got;
        return got > 0u;
    }

    if (actual_out) *actual_out = len;
    return TRUE;
}

VOID DpHwEnableTpg(
    DP_HW_CTX *hw,
    DP_I2C_BUS *i2c3,
    BOOLEAN reverse_cc2,
    dp_u32 force_lanes,
    DADA_POWER_DP_REP *rep
) {
    DpHwProbe(hw, i2c3, NULL, rep);
    rep->Op = DADA_DP_OP_ENABLE_TPG;
    if (!rep->DispDomainOn || !rep->UsbPhyDomainOn || !hw->DpCtrl || !hw->Qmp) {
        rep->Ok = 0u;
        return;
    }

    if (i2c3 && rep->WcdPresent) {
        (void)DpWcd939xSetAuxMode(i2c3, TRUE, reverse_cc2, force_lanes <= 2u);
    }

    hw->SavedComMode = rd32(hw->Qmp, QMP_COM_PHY_MODE_CTRL) & 0xFFu;
    hw->SavedComOvrd = rd32(hw->Qmp, QMP_COM_RESET_OVRD_CTRL) & 0xFFu;
    if (hw->TcsrRef) {
        dp_u32 tr = rd32(hw->TcsrRef, TCSR_USB3_CLKREF_OFF);
        if (tr != MAXULONG && (tr & 1u) == 0u) {
            wr32(hw->TcsrRef, TCSR_USB3_CLKREF_OFF, tr | 1u);
            hw->TcsrRefAdded = TRUE;
        }
    }
    if (hw->Gcc) {
        (void)enable_branch(hw->Gcc, GCC_USB3_PRIM_PHY_AUX_CBCR, &hw->UsbAuxClkAdded);
        (void)enable_branch(hw->Gcc, GCC_USB3_PRIM_PHY_COM_CBCR, &hw->ComAuxClkAdded);
        (void)enable_branch(hw->Gcc, GCC_USB3_PRIM_PHY_PIPE_CBCR, &hw->UsbPipeClkAdded);
    }
    (void)rcg_set_parent(hw->Dispcc, DISPCC_DPTX0_AUX_RCGR, 0u, 1u);
    (void)enable_branch(hw->Dispcc, DISPCC_DPTX0_AUX_CBCR, &hw->AuxClkAdded);
    wr32(hw->DpCtrl, REG_DP_PHY_CTRL, 0u);

    /* Reset & enable DP AUX block */
    wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x02u);
    KeStallExecutionProcessor(1000u);
    wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x00u);
    wr32(hw->DpCtrl, REG_DP_TIMEOUT_COUNT, 0xFFFFu);
    wr32(hw->DpCtrl, REG_DP_AUX_LIMITS, 0xFFFFu);
    wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x01u);

    /* Read DPCD (0x00000, 16 bytes) & EDID block 0 (I2C 0x50, 128 bytes) if sink attached */
    dp_u8 dpcd[16] = {0};
    dp_u32 got = 0u;
    DP_DPCD_CAPS caps;
    RtlZeroMemory(&caps, sizeof(caps));
    if (DpHwAuxTransfer(hw, TRUE, TRUE, 0x00000u, dpcd, 16u, FALSE, &got) && got == 16u) {
        if (DpParseDpcdCaps(dpcd, &caps)) {
            rep->DpcdValid       = 1u;
            rep->DpcdMaxRateMbps = caps.MaxLinkRateMbps;
            rep->DpcdMaxLanes    = caps.MaxLanes;
        }
    }

    DP_EDID_MODE mode;
    DpGetDefault1080p60Mode(&mode);
    dp_u8 edid[128] = {0};
    dp_u8 off0 = 0u;
    if (rep->DpcdValid && DpHwAuxTransfer(hw, FALSE, FALSE, 0x50u, &off0, 1u, TRUE, &got)) {
        BOOLEAN edid_ok = TRUE;
        for (dp_u32 off = 0; off < 128u; off += 16u) {
            if (!DpHwAuxTransfer(hw, FALSE, TRUE, 0x50u, edid + off, 16u, (off + 16u < 128u), &got) || got != 16u) {
                edid_ok = FALSE;
                break;
            }
        }
        if (edid_ok && DpParseEdidBlock0(edid, &mode)) {
            rep->EdidValid   = 1u;
            rep->EdidWidth   = mode.HActive;
            rep->EdidHeight  = mode.VActive;
            rep->EdidPclkKhz = mode.PixelClockKhz;
        }
    }

    dp_u8 max_l = (force_lanes == 4u) ? 4u : 2u;
    if (caps.Valid && caps.MaxLanes < max_l) max_l = caps.MaxLanes;
    dp_u32 max_r = caps.Valid ? caps.MaxLinkRateMbps : 2700u;

    DP_LINK_TIMING_PARAMS lp;
    if (!DpComputeLinkParams(&mode, 8u, max_r, max_l, &lp)) {
        DpGetDefault1080p60Mode(&mode);
        (void)DpComputeLinkParams(&mode, 8u, 2700u, 2u, &lp);
    }

    /* Power on & lock QMP DP PLL at chosen link rate */
    dp_u32 cr = 0u, cmn = 0u, st = 0u;
    BOOLEAN locked = qmp_dp_power_on_and_lock(hw, lp.LinkRateMbps, lp.Lanes, reverse_cc2, &cr, &cmn, &st);
    rep->PllLockMask     = locked ? 1u : 0u;
    rep->PllCReady[0]    = cr;
    rep->PllCmnStatus[0] = cmn;
    rep->PllPhyStatus[0] = st;
    if (!locked) {
        DpHwDisable(hw, i2c3);
        rep->Ok = 0u;
        return;
    }

    /* Enable DISPCC DPTX0 link, link_intf, and pixel0 clocks from DP0 PHY PLL */
    (void)rcg_set_parent(hw->Dispcc, DISPCC_DPTX0_LINK_RCGR, 1u, 1u);   /* DP0_PHY_PLL_LINK_CLK */
    (void)enable_branch(hw->Dispcc, DISPCC_DPTX0_LINK_CBCR, &hw->LinkClkAdded);
    (void)enable_branch(hw->Dispcc, DISPCC_DPTX0_LINK_INTF_CBCR, &hw->LinkIntfClkAdded);
    (void)rcg_set_parent(hw->Dispcc, DISPCC_DPTX0_PIXEL0_RCGR, 2u, 1u); /* DP0_PHY_PLL_VCO_DIV_CLK */
    (void)enable_branch(hw->Dispcc, DISPCC_DPTX0_PIXEL0_CBCR, &hw->PixelClkAdded);

    /* Configure DP Mainlink & run Link Training if DPCD sink responded */
    wr32(hw->DpCtrl, REG_DP_MAINLINK_CTRL, 0x02u);
    KeStallExecutionProcessor(1000u);
    wr32(hw->DpCtrl, REG_DP_MAINLINK_CTRL, 0x00u);
    wr32(hw->DpCtrl, REG_DP_LANE_MAPPING, 0xE4u); /* 0->0, 1->1, 2->2, 3->3 */
    dp_u32 cfg = 0x01u | ((dp_u32)(lp.Lanes - 1u) << 4) | (1u << 8) | (caps.EnhancedFraming ? 0x40u : 0u);
    wr32(hw->DpCtrl, REG_DP_CONFIG_CTRL, cfg);
    wr32(hw->DpCtrl, REG_DP_MAINLINK_CTRL, 0x01u);

    if (rep->DpcdValid) {
        dp_u8 pwr = 1u;
        (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00600u, &pwr, 1u, FALSE, &got); /* D0 */
        dp_u8 bw_set[2] = {
            (dp_u8)(lp.LinkRateMbps / 270u),
            (dp_u8)(lp.Lanes | (caps.EnhancedFraming ? 0x80u : 0u))
        };
        (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00100u, bw_set, 2u, FALSE, &got);

        /* TPS1: Clock Recovery */
        wr32(hw->DpCtrl, REG_DP_STATE_CTRL, 0x01u);
        dp_u8 tp1[5] = { 0x21u, 0x00u, 0x00u, 0x00u, 0x00u };
        (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00102u, tp1, 1u + lp.Lanes, FALSE, &got);
        dp_u8 lst[6] = {0};
        for (unsigned tries = 0; tries < 5u; tries++) {
            KeStallExecutionProcessor(500u);
            if (!DpHwAuxTransfer(hw, TRUE, TRUE, 0x00202u, lst, 6u, FALSE, &got)) break;
            if (DpCheckCrDone(lst, lp.Lanes)) { rep->LtCrDone = 1u; break; }
            dp_u8 vs[4], pe[4];
            DpExtractAdjustReq(lst, lp.Lanes, vs, pe);
            qmp_dp_set_swing(hw, lp.LinkRateMbps, vs[0], pe[0]);
            for (dp_u8 l = 0; l < lp.Lanes; l++) {
                tp1[1u + l] = (dp_u8)(vs[l] | (pe[l] << 3) | (vs[l] == 3u ? 0x04u : 0u) | (pe[l] == 3u ? 0x20u : 0u));
            }
            (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00103u, tp1 + 1u, lp.Lanes, FALSE, &got);
        }

        /* TPS2/TPS3: Channel Equalization */
        if (rep->LtCrDone) {
            dp_u32 eq_pat = caps.Tps3Supported ? 0x04u : 0x02u;
            dp_u8  dpcd_pat = caps.Tps3Supported ? 0x23u : 0x22u;
            wr32(hw->DpCtrl, REG_DP_STATE_CTRL, eq_pat);
            tp1[0] = dpcd_pat;
            (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00102u, tp1, 1u + lp.Lanes, FALSE, &got);
            for (unsigned tries = 0; tries < 5u; tries++) {
                KeStallExecutionProcessor(500u);
                if (!DpHwAuxTransfer(hw, TRUE, TRUE, 0x00202u, lst, 6u, FALSE, &got)) break;
                if (DpCheckEqDone(lst, lp.Lanes)) { rep->LtEqDone = 1u; break; }
                dp_u8 vs[4], pe[4];
                DpExtractAdjustReq(lst, lp.Lanes, vs, pe);
                qmp_dp_set_swing(hw, lp.LinkRateMbps, vs[0], pe[0]);
                for (dp_u8 l = 0; l < lp.Lanes; l++) {
                    tp1[1u + l] = (dp_u8)(vs[l] | (pe[l] << 3) | (vs[l] == 3u ? 0x04u : 0u) | (pe[l] == 3u ? 0x20u : 0u));
                }
                (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00103u, tp1 + 1u, lp.Lanes, FALSE, &got);
            }
        }
        dp_u8 pat_off = 0x00u;
        (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00102u, &pat_off, 1u, FALSE, &got);
    }

    /* Program MSA & P0 Hardware Checkered Color-Bar TPG (1080p60 or EDID mode) */
    dp_u32 htot = (dp_u32)mode.HActive + mode.HBlank;
    dp_u32 vtot = (dp_u32)mode.VActive + mode.VBlank;
    dp_u32 hstart = (dp_u32)mode.HBlank - mode.HSyncOffset;
    dp_u32 vstart = (dp_u32)mode.VBlank - mode.VSyncOffset;
    wr32(hw->DpCtrl, REG_DP_SW_MVID, lp.Mvid);
    wr32(hw->DpCtrl, REG_DP_SW_NVID, lp.Nvid);
    wr32(hw->DpCtrl, REG_DP_TOTAL_HOR_VER, (vtot << 16) | htot);
    wr32(hw->DpCtrl, REG_DP_START_HOR_VER, (vstart << 16) | hstart);
    wr32(hw->DpCtrl, REG_DP_HSYNC_VSYNC_POL,
         ((dp_u32)mode.VSyncWidth << 16) | mode.HSyncWidth |
         (mode.HSyncPositive ? 0u : (1u << 15)) | (mode.VSyncPositive ? 0u : (1u << 31)));
    wr32(hw->DpCtrl, REG_DP_ACTIVE_HOR_VER, ((dp_u32)mode.VActive << 16) | mode.HActive);
    wr32(hw->DpCtrl, REG_DP_MISC1_MISC0, 0x01u | (1u << 5)); /* sync clk, 8bpc RGB */
    wr32(hw->DpCtrl, REG_DP_TU, lp.TuSize);
    wr32(hw->DpCtrl, REG_DP_VALID_BOUNDARY, (lp.DelayStartLink << 16) | lp.ValidBoundaryLink);

    wr32(hw->DpCtrl, REG_DP_INTF_HSYNC_CTL, (htot << 16) | mode.HSyncWidth);
    wr32(hw->DpCtrl, REG_DP_INTF_VSYNC_PER_F0, vtot * htot);
    wr32(hw->DpCtrl, REG_DP_INTF_VSYNC_PW_F0, (dp_u32)mode.VSyncWidth * htot);
    wr32(hw->DpCtrl, REG_DP_INTF_DISP_V_START, vstart * htot);
    wr32(hw->DpCtrl, REG_DP_INTF_DISP_V_END, (vstart + mode.VActive) * htot - 1u);
    wr32(hw->DpCtrl, REG_DP_INTF_DISP_HCTL, ((hstart + mode.HActive - 1u) << 16) | hstart);
    wr32(hw->DpCtrl, REG_DP_TPG_VIDEO_CONFIG, 0x01u | 0x04u); /* 8-bit RGB */
    wr32(hw->DpCtrl, REG_DP_TPG_MAIN_CONTROL, 0x100u);        /* Checkered color-bar TPG */
    wr32(hw->DpCtrl, REG_DP_TIMING_ENGINE_EN, 0x01u);
    wr32(hw->DpCtrl, REG_DP_STATE_CTRL, 0x80u);               /* SEND_VIDEO */

    hw->DpActive = TRUE;
    rep->Ok = 1u;
}

VOID DpHwDisable(DP_HW_CTX *hw, DP_I2C_BUS *i2c3) {
    if (!hw) return;
    if (hw->DpCtrl && hw->DpActive) {
        wr32(hw->DpCtrl, REG_DP_TIMING_ENGINE_EN, 0x00u);
        wr32(hw->DpCtrl, REG_DP_TPG_MAIN_CONTROL, 0x00u);
        wr32(hw->DpCtrl, REG_DP_STATE_CTRL, 0x100u); /* PUSH_IDLE */
        wr32(hw->DpCtrl, REG_DP_MAINLINK_CTRL, 0x00u);
        wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x00u);
    }
    if (hw->Qmp && hw->DpActive) {
        qmp_dp_power_off_hw(hw, hw->SavedComMode);
        wr32(hw->Qmp, QMP_COM_RESET_OVRD_CTRL, hw->SavedComOvrd);
    }
    if (hw->Gcc) {
        disable_branch_if_added(hw->Gcc, GCC_USB3_PRIM_PHY_PIPE_CBCR, &hw->UsbPipeClkAdded);
        disable_branch_if_added(hw->Gcc, GCC_USB3_PRIM_PHY_COM_CBCR, &hw->ComAuxClkAdded);
        disable_branch_if_added(hw->Gcc, GCC_USB3_PRIM_PHY_AUX_CBCR, &hw->UsbAuxClkAdded);
    }
    if (hw->TcsrRef && hw->TcsrRefAdded) {
        wr32(hw->TcsrRef, TCSR_USB3_CLKREF_OFF, rd32(hw->TcsrRef, TCSR_USB3_CLKREF_OFF) & ~1u);
        hw->TcsrRefAdded = FALSE;
    }
    if (hw->Dispcc) {
        disable_branch_if_added(hw->Dispcc, DISPCC_DPTX0_PIXEL0_CBCR, &hw->PixelClkAdded);
        disable_branch_if_added(hw->Dispcc, DISPCC_DPTX0_LINK_INTF_CBCR, &hw->LinkIntfClkAdded);
        disable_branch_if_added(hw->Dispcc, DISPCC_DPTX0_LINK_CBCR, &hw->LinkClkAdded);
        disable_branch_if_added(hw->Dispcc, DISPCC_DPTX0_AUX_CBCR, &hw->AuxClkAdded);
    }
    if (i2c3) {
        (void)DpWcd939xSetAuxMode(i2c3, FALSE, FALSE, TRUE);
    }
    hw->DpActive = FALSE;
}

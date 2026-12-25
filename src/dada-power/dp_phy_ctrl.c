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
#define DP_PHY_AUX_INT_CLEAR        0x058u
#define DP_PHY_VCO_DIV              0x070u
#define DP_PHY_TX0_TX1_LANE_CTL     0x078u
#define DP_PHY_TX2_TX3_LANE_CTL     0x09Cu
#define DP_PHY_AUX_INT_STATUS_V6    0x0DCu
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
    { 0x0F4u, 0x07u }, /* PLL_IVCO (SM8750 3nm golden: 0x07) */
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

/* SM8750 3nm DP TX init (verified against live Android 2-lane HBR2 dp_ln_tx0 golden dump) */
static const QMP_REG_VAL kSm8750DpTxInit[] = {
    { 0x02Cu, 0x3Bu }, /* INTERFACE_SELECT */
    { 0x008u, 0x0Fu }, /* CLKBUF_ENABLE */
    { 0x01Cu, 0x03u }, /* RESET_TSYNC_EN */
    { 0x034u, 0x60u }, /* 3nm TX lane calibration 0 */
    { 0x038u, 0x60u }, /* 3nm TX lane calibration 1 */
    { 0x0C0u, 0x0Fu }, /* TRAN_DRVR_EMP_EN */
    { 0x060u, 0x00u }, /* PARRATE_REC_DETECT_IDLE_EN */
    { 0x0C4u, 0x00u }, /* TX_INTERFACE_MODE */
    { 0x03Cu, 0x0Cu }, /* RES_CODE_LANE_OFFSET_TX */
    { 0x040u, 0x0Cu }, /* RES_CODE_LANE_OFFSET_RX */
    { 0x024u, 0x04u }, /* TX_BAND */
};

static const QMP_REG_VAL kSm8750DpTxInitV6[] = {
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

static const QMP_REG_VAL kSm8750DpSerdesAndroidExtra[] = {
    { 0x040u, 0x3Fu },
    { 0x048u, 0x0Au },
    { 0x04Cu, 0x01u },
    { 0x06Cu, 0x19u },
    { 0x09Cu, 0x33u },
    { 0x0A8u, 0x53u },
    { 0x0ACu, 0x02u },
    { 0x0B0u, 0x01u },
    { 0x128u, 0x80u },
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

static void dp_delay_us(ULONG us) {
    if (us >= 500u && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        LARGE_INTEGER d;
        d.QuadPart = -(LONGLONG)us * 10LL;
        KeDelayExecutionThread(KernelMode, FALSE, &d);
    } else if (us > 0u) {
        KeStallExecutionProcessor(us);
    }
}

static BOOLEAN poll_mask(PUCHAR base, dp_u32 off, dp_u32 mask, dp_u32 want, ULONG timeout_us, dp_u32 *last_out) {
    dp_u32 v = 0u;
    ULONG elapsed = 0u;
    while (elapsed <= timeout_us) {
        v = rd32(base, off);
        if ((v & mask) == want) {
            if (last_out) *last_out = v;
            return TRUE;
        }
        ULONG step = (elapsed < 500u) ? 50u : 1000u;
        dp_delay_us(step);
        elapsed += step;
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

static dp_u64 gcd_u64(dp_u64 a, dp_u64 b) {
    while (b != 0ULL) {
        dp_u64 t = a % b;
        a = b;
        b = t;
    }
    return a ? a : 1ULL;
}

static BOOLEAN rcg_set_pixel_mnd(PUCHAR dispcc, dp_u32 cmd_off, dp_u32 src_sel,
                                 dp_u32 parent_khz, dp_u32 target_khz) {
    if (!dispcc || parent_khz == 0u || target_khz == 0u) return FALSE;
    if (target_khz >= parent_khz) {
        wr32(dispcc, cmd_off + 0x08u, 0u);
        wr32(dispcc, cmd_off + 0x0Cu, 0u);
        wr32(dispcc, cmd_off + 0x10u, 0u);
        return rcg_set_parent(dispcc, cmd_off, src_sel, 1u);
    }

    /* Choose integer HID pre-divider (1..16 -> hid_val = 2*div - 1) and 16-bit dual-edge M/N/D:
     * target_khz = (parent_khz / pre_div) * M / N, with M <= N <= 65535 and 2*M <= N when M < N. */
    dp_u32 best_hid = 1u, best_m = 0u, best_n = 0u;
    dp_u64 best_err = ~0ULL;
    for (dp_u32 div = 1u; div <= 16u; div++) {
        dp_u64 src2 = (dp_u64)parent_khz * 2ULL;
        dp_u64 denom_base = (dp_u64)div * 2ULL;
        /* Check exact integer divider first (no MND needed) */
        dp_u64 int_rate = src2 / denom_base;
        dp_u64 int_err = (int_rate > target_khz) ? (int_rate - target_khz) : (target_khz - int_rate);
        if (int_err < best_err) {
            best_err = int_err;
            best_hid = div * 2u - 1u;
            best_m = 0u;
            best_n = 0u;
            if (int_err == 0ULL) break;
        }

        if (target_khz >= int_rate) continue;
        dp_u64 num = (dp_u64)target_khz * div;
        dp_u64 den = (dp_u64)parent_khz;
        dp_u64 g = gcd_u64(num, den);
        num /= g;
        den /= g;
        /* Scale down if denominator exceeds 16-bit MND width */
        if (den > 65535ULL) {
            dp_u64 scale = (den + 65534ULL) / 65535ULL;
            num = (num + scale / 2ULL) / scale;
            den = (den + scale / 2ULL) / scale;
            if (num == 0ULL) num = 1ULL;
            if (den <= num) den = num + 1ULL;
            if (den > 65535ULL) den = 65535ULL;
        }
        /* Dual-edge MND works best when 2*M <= N; if 2*M > N and div > 1 we already tried smaller div */
        if (num * 2ULL > den && div < 16u) continue;
        dp_u64 actual = ((dp_u64)parent_khz * num) / ((dp_u64)div * den);
        dp_u64 err = (actual > target_khz) ? (actual - target_khz) : (target_khz - actual);
        if (err < best_err) {
            best_err = err;
            best_hid = div * 2u - 1u;
            best_m = (dp_u32)num;
            best_n = (dp_u32)den;
            if (err == 0ULL) break;
        }
    }

    dp_u32 cfg = ((src_sel & 0x7u) << 8) | (best_hid & 0x1Fu);
    if (best_m > 0u && best_n > best_m) {
        dp_u32 m_reg = best_m & 0xFFFFu;
        dp_u32 not_n_minus_m = (~(best_n - best_m)) & 0xFFFFu;
        dp_u32 not_2d = (~best_n) & 0xFFFFu;
        wr32(dispcc, cmd_off + 0x08u, m_reg);
        wr32(dispcc, cmd_off + 0x0Cu, not_n_minus_m);
        wr32(dispcc, cmd_off + 0x10u, not_2d);
        cfg |= (2u << 12); /* DUAL_EDGE MND mode */
    } else {
        wr32(dispcc, cmd_off + 0x08u, 0u);
        wr32(dispcc, cmd_off + 0x0Cu, 0u);
        wr32(dispcc, cmd_off + 0x10u, 0u);
    }
    wr32(dispcc, cmd_off + 4u, cfg);
    dp_u32 cmd = rd32(dispcc, cmd_off);
    wr32(dispcc, cmd_off, cmd | 1u);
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
    /* Upstream qmp_v4_dp_aux_init + SM8750 3nm golden PD_CTL=0x7D (no PSR_PWRDN) & aux-cfg0..9 */
    wr32(phy, DP_PHY_PD_CTL, 0x01u | 0x04u | 0x08u | 0x10u | 0x20u | 0x40u);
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
    BOOLEAN use_tx0 = (hw->ActivePhyLanes != 2u) || hw->ActivePhyReverse;
    BOOLEAN use_tx1 = (hw->ActivePhyLanes != 2u) || !hw->ActivePhyReverse;
    if (use_tx0) {
        wr32(hw->Qmp + QMP_DP_TX0_OFF, TX_DRV_LVL, drv);
        wr32(hw->Qmp + QMP_DP_TX0_OFF, TX_EMP_POST1_LVL, emp);
    }
    if (use_tx1) {
        wr32(hw->Qmp + QMP_DP_TX1_OFF, TX_DRV_LVL, drv);
        wr32(hw->Qmp + QMP_DP_TX1_OFF, TX_EMP_POST1_LVL, emp);
    }
}

static void qmp_dp_tx_enable_tsync(
    DP_HW_CTX *hw,
    dp_u32 rate_mbps,
    dp_u8 lanes,
    BOOLEAN reverse_cc2,
    dp_u32 tx_pol_inv
) {
    PUCHAR tx0 = hw->Qmp + QMP_DP_TX0_OFF;
    PUCHAR tx1 = hw->Qmp + QMP_DP_TX1_OFF;
    PUCHAR phy = hw->Qmp + QMP_DP_PHY_OFF;
    dp_u32 st6 = 0u;

    /* Upstream qmp_v4_configure_dp_phy(): MUST run AFTER DISPCC link clocks are enabled!
     * In Pin Assignment D (lanes==2), ONLY touch the DP-owned TX block (tx0 for CC2 reverse,
     * tx1 for CC1 normal) so the USB3-owned lane block stays untouched (matches Android golden). */
    BOOLEAN use_tx0 = (lanes != 2u) || reverse_cc2;
    BOOLEAN use_tx1 = (lanes != 2u) || !reverse_cc2;
    dp_u32 bias0 = 0x3Fu, bias1 = 0x3Fu, drvr0 = 0x10u, drvr1 = 0x10u;
    if (lanes == 1u) {
        bias0 = reverse_cc2 ? 0x3Eu : 0x15u;
        bias1 = reverse_cc2 ? 0x15u : 0x3Eu;
        drvr0 = reverse_cc2 ? 0x13u : 0x10u;
        drvr1 = reverse_cc2 ? 0x10u : 0x13u;
    }
    if (use_tx0) {
        wr32(tx0, TX_HIGHZ_DRVR_EN, drvr0);
        wr32(tx0, TX_TRANSCEIVER_BIAS_EN, bias0);
    }
    if (use_tx1) {
        wr32(tx1, TX_HIGHZ_DRVR_EN, drvr1);
        wr32(tx1, TX_TRANSCEIVER_BIAS_EN, bias1);
    }

    wr32(phy, DP_PHY_CFG, 0x18u);
    dp_delay_us(2000u);
    wr32(phy, DP_PHY_CFG, 0x19u);
    (void)poll_mask(phy, DP_PHY_STATUS_V6, 0x02u, 0x02u, 10000u, &st6);

    if (use_tx0) wr32(tx0, TX_POL_INV, tx_pol_inv);
    if (use_tx1) wr32(tx1, TX_POL_INV, tx_pol_inv);
    qmp_dp_set_swing(hw, rate_mbps, 0u, 0u);
}

static BOOLEAN qmp_dp_power_on_and_lock(
    DP_HW_CTX *hw,
    dp_u32 rate_mbps,
    dp_u8 lanes,
    BOOLEAN reverse_cc2,
    dp_u32 tx_pol_inv,
    dp_u32 com_mode_val,
    dp_u32 typec_ctrl_val,
    BOOLEAN run_tsync_now,
    dp_u32 tx_profile, /* 0=3nm golden, 1=3nm+AndroidExtraPll, 2=V6 classic (.18) */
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

    /* Follow upstream qmp_combo_com_init() reset/mode/orientation sequence cleanly */
    hw->ActivePhyLanes   = lanes;
    hw->ActivePhyReverse = reverse_cc2;
    dp_u32 cur_ovrd = rd32(hw->Qmp, QMP_COM_RESET_OVRD_CTRL) & 0xFFu;
    wr32(hw->Qmp, QMP_COM_POWER_DOWN_CTRL, 0x01u);
    wr32(hw->Qmp, QMP_COM_RESET_OVRD_CTRL, cur_ovrd | 0x03u); /* assert SW_DPPHY_RESET_MUX | SW_DPPHY_RESET */
    KeStallExecutionProcessor(50u);
    wr32(hw->Qmp, QMP_COM_TYPEC_CTRL, typec_ctrl_val & 0xFFu);
    wr32(hw->Qmp, QMP_COM_PHY_MODE_CTRL, com_mode_val & 0xFFu);
    wr32(hw->Qmp, QMP_COM_RESET_OVRD_CTRL, cur_ovrd & ~0x03u);
    wr32(hw->Qmp, QMP_COM_SWI_CTRL, (rd32(hw->Qmp, QMP_COM_SWI_CTRL) & 0xFFu) & ~0x03u);
    wr32(hw->Qmp, QMP_COM_SW_RESET, (rd32(hw->Qmp, QMP_COM_SW_RESET) & 0xFFu) & ~0x01u);
    KeStallExecutionProcessor(100u);

    qmp_dp_aux_init_hw(hw);

    write_tbl(com, kSm8750DpSerdesInit, RTL_NUMBER_OF(kSm8750DpSerdesInit));
    if (tx_profile == 1u) {
        write_tbl(com, kSm8750DpSerdesAndroidExtra, RTL_NUMBER_OF(kSm8750DpSerdesAndroidExtra));
    } else if (tx_profile == 2u) {
        wr32(com, 0x0F4u, 0x0Fu); /* V6 PLL_IVCO */
    }
    write_tbl(com, rate_tbl, rate_cnt);
    BOOLEAN use_tx0 = (lanes != 2u) || reverse_cc2;
    BOOLEAN use_tx1 = (lanes != 2u) || !reverse_cc2;
    const QMP_REG_VAL *tx_tbl = (tx_profile == 2u) ? kSm8750DpTxInitV6 : kSm8750DpTxInit;
    unsigned tx_cnt = (tx_profile == 2u) ? RTL_NUMBER_OF(kSm8750DpTxInitV6) : RTL_NUMBER_OF(kSm8750DpTxInit);
    if (use_tx0) write_tbl(tx0, tx_tbl, tx_cnt);
    if (use_tx1) write_tbl(tx1, tx_tbl, tx_cnt);
    qmp_dp_set_swing(hw, rate_mbps, 0u, 0u);

    /* qmp_v456_configure_dp_phy + qmp_combo_configure_dp_mode:
     * Upstream Linux EXPLICITLY omits DP_PHY_PD_CTL_PSR_PWRDN (0x02) during active TX! */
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
    if (tx_profile == 1u) {
        wr32(phy, 0x074u, 0x10u);
        wr32(phy, 0x0C8u, 0x22u);
    }

    wr32(phy, DP_PHY_CFG, 0x01u);
    wr32(phy, DP_PHY_CFG, 0x05u);
    wr32(phy, DP_PHY_CFG, 0x01u);
    wr32(phy, DP_PHY_CFG, 0x09u);
    wr32(com, COM_RESETSM_CNTRL, 0x20u);

    /* Poll V8 (0x2F0/0x2C8, sm8750 qmp_v8_usb3phy_regs_layout) AND V6 (0x1F8/0x1D0) simultaneously */
    dp_u32 cr6 = 0u, cr8 = 0u, cmn6 = 0u, cmn8 = 0u, st6 = 0u, st8 = 0u;
    BOOLEAN ok_cr = FALSE, ok_cmn = FALSE, ok_phy = FALSE;
    for (ULONG us = 0u; us <= 10000u;) {
        cr6 = rd32(com, COM_C_READY_STATUS_V6);
        cr8 = rd32(com, COM_C_READY_STATUS_V8);
        if (((cr8 & 0x01u) != 0u) || ((cr6 & 0x01u) != 0u)) { ok_cr = TRUE; break; }
        ULONG step = (us < 500u) ? 50u : 1000u;
        dp_delay_us(step);
        us += step;
    }
    for (ULONG us = 0u; us <= 10000u;) {
        cmn6 = rd32(com, COM_CMN_STATUS_V6);
        cmn8 = rd32(com, COM_CMN_STATUS_V8);
        if (((cmn8 & 0x03u) == 0x03u) || ((cmn6 & 0x03u) == 0x03u)) { ok_cmn = TRUE; break; }
        ULONG step = (us < 500u) ? 50u : 1000u;
        dp_delay_us(step);
        us += step;
    }

    wr32(phy, DP_PHY_CFG, 0x19u);
    for (ULONG us = 0u; us <= 10000u;) {
        st6 = rd32(phy, DP_PHY_STATUS_V6);
        st8 = rd32(phy, DP_PHY_STATUS_V8);
        if (((st6 & 0x03u) == 0x03u) || ((st8 & 0x03u) == 0x03u)) { ok_phy = TRUE; break; }
        ULONG step = (us < 500u) ? 50u : 1000u;
        dp_delay_us(step);
        us += step;
    }

    if (run_tsync_now) {
        qmp_dp_tx_enable_tsync(hw, rate_mbps, lanes, reverse_cc2, tx_pol_inv);
        st6 = rd32(phy, DP_PHY_STATUS_V6);
        st8 = rd32(phy, DP_PHY_STATUS_V8);
    }

    /* Pack low byte = V6 offset, high byte = V8 offset for crystal-clear silicon diagnostics */
    if (cready_out) *cready_out = ((cr8 & 0xFFu) << 8) | (cr6 & 0xFFu);
    if (cmn_out)    *cmn_out    = ((cmn8 & 0xFFu) << 8) | (cmn6 & 0xFFu);
    if (physt_out)  *physt_out  = ((st8 & 0xFFu) << 8) | (st6 & 0xFFu);
    return ok_cr && ok_cmn && ok_phy;
}

static void qmp_dp_power_off_hw(DP_HW_CTX *hw, dp_u32 restore_com_mode) {
    if (!hw->Qmp) return;
    wr32(hw->Qmp + QMP_DP_PHY_OFF, DP_PHY_CFG, 0x00u);
    wr32(hw->Qmp + QMP_DP_PHY_OFF, DP_PHY_PD_CTL, 0x02u); /* DP_PHY_PD_CTL_PSR_PWRDN */
    wr32(hw->Qmp, QMP_COM_TYPEC_CTRL, hw->SavedComTypec & 0xFFu);
    wr32(hw->Qmp, QMP_COM_PHY_MODE_CTRL, restore_com_mode & 0x01u);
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
    hw->SavedComTypec = rd32(hw->Qmp, QMP_COM_TYPEC_CTRL) & 0xFFu;
    dp_u32 cr = 0u, cmn = 0u, st = 0u;
    static const dp_u32 kTestRates[3] = { 1620u, 2700u, 5400u };
    dp_u32 mask = 0u;

    for (unsigned i = 0; i < 3u; i++) {
        if (qmp_dp_power_on_and_lock(hw, kTestRates[i], 2u, FALSE, 0x0Au, orig_mode | 0x02u, 0u, TRUE, 0u, &cr, &cmn, &st)) {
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

static dp_u32 g_last_aux_intr = 0u;
static dp_u32 g_last_aux_status = 0u;
static dp_u32 g_last_trans_ctrl = 0u;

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
    g_last_aux_intr = 0u;
    if (!hw || !hw->DpCtrl || len > 16u) return FALSE;
    if (len > 0u && !buf) return FALSE;
    if (native && len == 0u) return FALSE;

    /* Qualcomm MDSS DP AUX header (dp_aux.c dp_aux_cmd_fifo_tx):
     *   bit 7..4: request nibble (bit 4=READ, bit 6=I2C_MOT)
     *   bit 3..0: addr[19:16]
     *   byte 1..2: addr[15:0]
     *   byte 3: len - 1 (omitted for 0-byte address-only I2C STOP) */
    dp_u8 hdr[4];
    dp_u8 cmd = is_read ? 0x10u : 0x00u;
    if (!native && no_send_stop) cmd |= 0x40u; /* DP_AUX_I2C_MOT */
    hdr[0] = (dp_u8)(((addr >> 16) & 0x0Fu) | cmd);
    hdr[1] = (dp_u8)((addr >> 8) & 0xFFu);
    hdr[2] = (dp_u8)(addr & 0xFFu);
    hdr[3] = (len > 0u) ? (dp_u8)(len - 1u) : 0u;

    dp_u32 hdr_len = (len == 0u) ? 3u : 4u;
    dp_u32 tx_bytes = is_read ? hdr_len : (hdr_len + len);
    dp_u32 ctrl = 0x200u; /* GO */
    if (!native) {
        ctrl |= 0x100u; /* I2C */
        if (no_send_stop) ctrl |= 0x800u;
    }

    const dp_u32 defer_mask = (1u << 12) | (1u << 21); /* CONSECUTIVE_NACK_DEFER | DEFER_I2C */
    const dp_u32 hard_err   = (1u << 6) | (1u << 9) | (1u << 15) | (1u << 18) | (1u << 27);
    const dp_u32 err_mask   = defer_mask | hard_err;

    /* Retry on I2C/AUX DEFER (HDMI bridges frequently defer while clocking 100kHz DDC) */
    for (unsigned attempt = 0u; attempt < 16u; attempt++) {
        for (dp_u32 i = 0; i < tx_bytes; i++) {
            dp_u32 b = (i < hdr_len) ? hdr[i] : buf[i - hdr_len];
            dp_u32 reg = ((b & 0xFFu) << 8) | (i == 0u ? 0x80000000u : 0u);
            wr32(hw->DpCtrl, REG_DP_AUX_DATA, reg);
        }

        wr32(hw->DpCtrl, REG_DP_AUX_TRANS_CTRL, 0u);
        if (hw->Qmp) {
            PUCHAR phy = hw->Qmp + QMP_DP_PHY_OFF;
            (void)rd32(phy, DP_PHY_AUX_INT_STATUS_V6);
            wr32(phy, DP_PHY_AUX_INT_CLEAR, 0x1Fu);
            wr32(phy, DP_PHY_AUX_INT_CLEAR, 0x9Fu);
            wr32(phy, DP_PHY_AUX_INT_CLEAR, 0x00u);
        }
        /* REG_DP_INTR_STATUS has 3 bits per interrupt: STATUS(3k), ACK(3k+1), MASK(3k+2).
         * Keep MASK bits (0x24924920, matching Android dp_ahb +0x20) while ACKing (0x12492490). */
        wr32(hw->DpCtrl, REG_DP_INTR_STATUS, 0x24924920u | 0x12492490u);
        (void)rd32(hw->DpCtrl, REG_DP_INTR_STATUS);
        wr32(hw->DpCtrl, REG_DP_AUX_TRANS_CTRL, ctrl);

        dp_u32 intr = 0u;
        for (ULONG us = 0; us < 40000u;) {
            intr = rd32(hw->DpCtrl, REG_DP_INTR_STATUS);
            if (intr & ((1u << 3) | err_mask)) break;
            ULONG step = (us < 500u) ? 100u : 1000u;
            dp_delay_us(step);
            us += step;
        }
        g_last_aux_intr = intr;
        g_last_aux_status = rd32(hw->DpCtrl, REG_DP_AUX_STATUS);
        g_last_trans_ctrl = rd32(hw->DpCtrl, REG_DP_AUX_TRANS_CTRL);
        wr32(hw->DpCtrl, REG_DP_AUX_TRANS_CTRL, 0u);
        wr32(hw->DpCtrl, REG_DP_INTR_STATUS, 0x24924920u | 0x12492490u);

        if ((intr & (1u << 3)) != 0u && (intr & err_mask) == 0u) {
            if (is_read && len > 0u) {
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

        if ((intr & defer_mask) != 0u || (!native && (intr & (1u << 18)) != 0u && attempt < 4u)) {
            dp_delay_us(2000u);
            continue;
        }
        break;
    }

    return FALSE;
}

static VOID dp_hw_disable_internal(DP_HW_CTX *hw, DP_I2C_BUS *i2c3, BOOLEAN force_hw_off);

VOID DpHwEnableTpg(
    DP_HW_CTX *hw,
    DP_I2C_BUS *i2c3,
    BOOLEAN reverse_cc2,
    dp_u32 force_lanes,
    DADA_POWER_DP_REP *rep
) {
    if (hw && hw->DpActive) {
        DpHwDisable(hw, i2c3);
        dp_delay_us(5000u);
    }
    DpHwProbe(hw, i2c3, NULL, rep);
    rep->Op = DADA_DP_OP_ENABLE_TPG;
    if (!rep->DispDomainOn || !rep->UsbPhyDomainOn || !hw->DpCtrl || !hw->Qmp) {
        rep->Ok = 0u;
        return;
    }

    hw->SavedComMode  = 0x01u; /* Always restore clean USB3-only mode on disable */
    hw->SavedComOvrd  = rd32(hw->Qmp, QMP_COM_RESET_OVRD_CTRL) & 0xFFu;
    hw->SavedComTypec = rd32(hw->Qmp, QMP_COM_TYPEC_CTRL) & 0xFFu;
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
    wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x12u);
    dp_delay_us(1000u);
    wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x10u);
    wr32(hw->DpCtrl, REG_DP_TIMEOUT_COUNT, 0xFFFFu);
    wr32(hw->DpCtrl, REG_DP_AUX_LIMITS, 0xFFFFu);
    wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x11u);

    /* Multi-stage DPCD probe to isolate exact QMP AUX bring-up requirement:
     *   Pass 0: Untouched QMP (identical to 26.12.02.1/26.12.14.1)
     *   Pass 1: QMP COM DP-release + qmp_dp_aux_init_hw()
     *   Pass 2: Full qmp_dp_power_on_and_lock(RBR 1620, 2-lane) then AUX */
    dp_u8 dpcd[16] = {0};
    dp_u32 got = 0u;
    DP_DPCD_CAPS caps;
    RtlZeroMemory(&caps, sizeof(caps));
    BOOLEAN sbu_candidates[2] = { !reverse_cc2, reverse_cc2 };
    dp_u32 last_dpcd_intr = 0u;
    dp_u32 aux_pass_hit = 0u;
    for (unsigned pass = 0u; pass < 3u && !rep->DpcdValid; pass++) {
        if (pass == 0u) {
            dp_u32 cur_mode = rd32(hw->Qmp, QMP_COM_PHY_MODE_CTRL) & 0xFFu;
            dp_u32 cur_ovrd = rd32(hw->Qmp, QMP_COM_RESET_OVRD_CTRL) & 0xFFu;
            wr32(hw->Qmp, QMP_COM_POWER_DOWN_CTRL, 0x01u);
            wr32(hw->Qmp, QMP_COM_TYPEC_CTRL, 0x00u);
            wr32(hw->Qmp, QMP_COM_PHY_MODE_CTRL, cur_mode | 0x02u);
            wr32(hw->Qmp, QMP_COM_RESET_OVRD_CTRL, cur_ovrd & ~0x03u);
            wr32(hw->Qmp, QMP_COM_SWI_CTRL, (rd32(hw->Qmp, QMP_COM_SWI_CTRL) & 0xFFu) & ~0x03u);
            wr32(hw->Qmp, QMP_COM_SW_RESET, (rd32(hw->Qmp, QMP_COM_SW_RESET) & 0xFFu) & ~0x01u);
            KeStallExecutionProcessor(100u);
            wr32(hw->Qmp + QMP_DP_PHY_OFF, DP_PHY_CFG, 0x00u);
            wr32(hw->Qmp + QMP_DP_PHY_OFF, DP_PHY_MODE, reverse_cc2 ? 0x4Cu : 0x5Cu);
            qmp_dp_aux_init_hw(hw);
            dp_delay_us(1000u);
        } else if (pass == 2u) {
            dp_u32 cr0 = 0u, cmn0 = 0u, st0 = 0u;
            (void)qmp_dp_power_on_and_lock(hw, 1620u, 2u, reverse_cc2, 0x0Au, 0x03u, 0x00u, TRUE, 0u, &cr0, &cmn0, &st0);
            dp_delay_us(2000u);
        }
        for (unsigned si = 0u; si < 2u; si++) {
            if (i2c3 && rep->WcdPresent) {
                (void)DpWcd939xSetAuxMode(i2c3, TRUE, sbu_candidates[si], TRUE);
                dp_delay_us(20000u);
            }
            wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x12u);
            dp_delay_us(1000u);
            wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x10u);
            wr32(hw->DpCtrl, REG_DP_TIMEOUT_COUNT, 0xFFFFu);
            wr32(hw->DpCtrl, REG_DP_AUX_LIMITS, 0xFFFFu);
            wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x11u);
            RtlZeroMemory(dpcd, sizeof(dpcd));
            if (DpHwAuxTransfer(hw, TRUE, TRUE, 0x00000u, dpcd, 16u, FALSE, &got) && got == 16u &&
                DpParseDpcdCaps(dpcd, &caps)) {
                rep->DpcdValid       = 1u;
                rep->DpcdMaxRateMbps = caps.MaxLinkRateMbps;
                rep->DpcdMaxLanes    = caps.MaxLanes;
                aux_pass_hit         = (pass + 1u) | (si << 4);
                break;
            }
            last_dpcd_intr = g_last_aux_intr;
        }
    }

    dp_u32 edid_diag = last_dpcd_intr;
    /* Wake DP sink / HDMI bridge into D0 BEFORE reading EDID over I2C-over-AUX */
    if (rep->DpcdValid) {
        dp_u8 pwr = 1u;
        BOOLEAN d0_ok = DpHwAuxTransfer(hw, TRUE, FALSE, 0x00600u, &pwr, 1u, FALSE, &got);
        edid_diag = (d0_ok ? 0x10000000u : 0u) | (g_last_aux_intr & 0x0FFFFFFFu);
        dp_delay_us(5000u);
    }

    DP_EDID_MODE mode;
    DpGetDefault1080p60Mode(&mode);
    dp_u8 edid[128] = {0};
    dp_u8 off0 = 0u;
    dp_u32 edid_r_diag = 0u;
    if (rep->DpcdValid) {
        /* Standard DP I2C-over-AUX EDID Block 0 read */
        BOOLEAN w_ok = DpHwAuxTransfer(hw, FALSE, FALSE, 0x50u, &off0, 1u, TRUE, &got);
        edid_diag = (w_ok ? 0x20000000u : 0x40000000u) | (g_last_aux_intr & 0x0FFFFFFFu);
        if (w_ok) {
            BOOLEAN edid_ok = TRUE;
            for (dp_u32 off = 0; off < 128u; off += 16u) {
                if (!DpHwAuxTransfer(hw, FALSE, TRUE, 0x50u, edid + off, 16u, TRUE, &got) || got != 16u) {
                    edid_r_diag = ((off & 0xFFu) << 24) | ((got & 0x1Fu) << 19) | (g_last_aux_intr & 0x7FFFFu);
                    edid_ok = FALSE;
                    break;
                }
            }
            (void)DpHwAuxTransfer(hw, FALSE, TRUE, 0x50u, NULL, 0u, FALSE, &got);
            if (edid_ok) {
                edid_r_diag = ((dp_u32)edid[0] << 24) | ((dp_u32)edid[1] << 16) | ((dp_u32)edid[126] << 8) | edid[127];
                if (DpParseEdidBlock0(edid, &mode)) {
                    rep->EdidValid   = 1u;
                    rep->EdidWidth   = mode.HActive;
                    rep->EdidHeight  = mode.VActive;
                    rep->EdidPclkKhz = mode.PixelClockKhz;
                }
            }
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

    /* Direct clean Link Training bring-up (no destructive multi-relock with active CBCRs):
     *   Try 0: HBR2 5400 x 1-lane (4.32 Gbps eff > 1080p60 3.56 Gbps; proven CR=1, EQ=1 on silicon!)
     *   Try 1: HBR  2700 x 2-lane (fallback if sink caps < HBR2) */
    typedef struct {
        dp_u32 RateMbps;
        dp_u8  TrainLanes;
        dp_u32 TypecCtrl;
        BOOLEAN PhyRev;
    } DP_LT_VARIANT;
    dp_u32 orig_link_div = rd32(hw->Dispcc, DISPCC_DPTX0_LINK_DIV);
    dp_u32 sw_tc = reverse_cc2 ? 0x03u : 0x02u;
    DP_LT_VARIANT variants[2] = {
        { (force_lanes == 1u ? 1620u : (force_lanes == 3u ? 2700u : lp.LinkRateMbps)),
          (force_lanes == 4u ? 1u : lp.Lanes), sw_tc, reverse_cc2 },
        { (max_r >= 5400u ? 5400u : max_r), 1u, sw_tc, reverse_cc2 },
    };
    unsigned max_vars = rep->DpcdValid ? 2u : 1u;
    dp_u32 cr = 0u, cmn = 0u, st = 0u;
    dp_u32 ml_ready_tp1 = 0u, ml_ready_tp2 = 0u;
    dp_u32 clk_active = 0u, clk_ctrl = 0u;
    dp_u32 reg_1084 = 0u, cur_link_div = orig_link_div;
    dp_u32 win_var = 0xFFu;
    dp_u8 lst[6] = {0};
    dp_u8 v_lst0[2] = {0};
    dp_u32 active_rate = lp.LinkRateMbps;
    dp_u8  active_lanes = lp.Lanes;

    for (unsigned vi = 0u; vi < max_vars; vi++) {
        dp_u32 try_rate  = variants[vi].RateMbps;
        dp_u8  try_lanes = variants[vi].TrainLanes;
        dp_u8  try_phy_l = (try_lanes == 1u) ? 1u : 2u;
        /* Gate off link/pixel branches cleanly BEFORE re-locking QMP DP PLL */
        disable_branch_if_added(hw->Dispcc, DISPCC_DPTX0_PIXEL0_CBCR, &hw->PixelClkAdded);
        disable_branch_if_added(hw->Dispcc, DISPCC_DPTX0_LINK_INTF_CBCR, &hw->LinkIntfClkAdded);
        disable_branch_if_added(hw->Dispcc, DISPCC_DPTX0_LINK_CBCR, &hw->LinkClkAdded);

        /* Step 1: Lock QMP DP PLL (DP0_PHY_PLL_LINK_CLK + VCO_DIV_CLK active) */
        BOOLEAN locked = qmp_dp_power_on_and_lock(
            hw, try_rate, try_phy_l, variants[vi].PhyRev, 0x0Au,
            0x03u, variants[vi].TypecCtrl, FALSE, 1u, &cr, &cmn, &st);
        rep->PllLockMask     = locked ? 1u : 0u;
        rep->PllCReady[0]    = cr;
        rep->PllCmnStatus[0] = cmn;
        rep->PllPhyStatus[0] = st;
        if (!locked) {
            if (vi == 0u && !rep->DpcdValid) {
                dp_hw_disable_internal(hw, i2c3, TRUE);
                rep->Ok = 0u;
                return;
            }
            continue;
        }

        /* Step 2: Enable DISPCC DPTX0 link, link_intf, and pixel0 clocks from DP0 PHY PLL */
        dp_u32 vco_div_khz = (try_rate <= 1620u) ? 810000u : 1350000u;
        (void)rcg_set_parent(hw->Dispcc, DISPCC_DPTX0_LINK_RCGR, 1u, 1u);
        wr32(hw->Dispcc, DISPCC_DPTX0_LINK_DIV, 0u);
        cur_link_div = rd32(hw->Dispcc, DISPCC_DPTX0_LINK_DIV);
        (void)enable_branch(hw->Dispcc, DISPCC_DPTX0_LINK_CBCR, &hw->LinkClkAdded);
        (void)enable_branch(hw->Dispcc, DISPCC_DPTX0_LINK_INTF_CBCR, &hw->LinkIntfClkAdded);
        (void)rcg_set_pixel_mnd(hw->Dispcc, DISPCC_DPTX0_PIXEL0_RCGR, 2u, vco_div_khz, mode.PixelClockKhz);
        (void)enable_branch(hw->Dispcc, DISPCC_DPTX0_PIXEL0_CBCR, &hw->PixelClkAdded);

        /* Step 3: Enable TX drivers & pulse TSYNC (0x18->0x19) AFTER link clocks are running! */
        qmp_dp_tx_enable_tsync(hw, try_rate, try_phy_l, variants[vi].PhyRev, 0x0Au);
        wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x12u);
        dp_delay_us(500u);
        wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x10u);
        wr32(hw->DpCtrl, REG_DP_TIMEOUT_COUNT, 0xFFFFu);
        wr32(hw->DpCtrl, REG_DP_AUX_LIMITS, 0xFFFFu);
        wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x11u);

        wr32(hw->DpCtrl, REG_DP_TIMING_ENGINE_EN, 0x00u);
        wr32(hw->DpCtrl, REG_DP_BIST_ENABLE, 0x00u);
        wr32(hw->DpCtrl, REG_DP_TPG_MAIN_CONTROL, 0x00u);
        wr32(hw->DpCtrl, REG_DP_STATE_CTRL, 0x00u);
        wr32(hw->DpCtrl, REG_DP_MAINLINK_CTRL, 0x02u);
        dp_delay_us(1000u);
        wr32(hw->DpCtrl, REG_DP_MAINLINK_CTRL, 0x00u);
        wr32(hw->DpCtrl, REG_DP_LANE_MAPPING, 0xE4u);
        dp_u32 cfg = 0x01u | ((dp_u32)(try_lanes - 1u) << 4) | (1u << 8) | (caps.EnhancedFraming ? 0x40u : 0u);
        wr32(hw->DpCtrl, REG_DP_CONFIG_CTRL, cfg);
        wr32(hw->DpCtrl, REG_DP_MAINLINK_CTRL, 0x02000001u); /* ENABLE | FB_BOUNDARY_SEL */
        dp_delay_us(1000u);

        clk_active = rd32(hw->DpCtrl, REG_DP_CLK_ACTIVE);
        clk_ctrl   = rd32(hw->DpCtrl, REG_DP_CLK_CTRL);

        if (!rep->DpcdValid) break;

        dp_u8 bw_set[2] = {
            (dp_u8)(try_rate / 270u),
            (dp_u8)(try_lanes | (caps.EnhancedFraming ? 0x80u : 0u))
        };
        (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00100u, bw_set, 2u, FALSE, &got);
        dp_u8 coding_set[2] = { 0x00u, 0x01u };
        (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00107u, coding_set, 2u, FALSE, &got);

        dp_u32 rd_int = dpcd[14] & 0x7Fu;
        ULONG eq_wait_us = (rd_int > 0u && rd_int <= 4u) ? (rd_int * 4000u) : 4000u;

        /* TPS1: Clock Recovery */
        wr32(hw->DpCtrl, REG_DP_STATE_CTRL, 0x00u);
        KeStallExecutionProcessor(100u);
        wr32(hw->DpCtrl, REG_DP_STATE_CTRL, 0x01u);
        (void)poll_mask(hw->DpCtrl, REG_DP_MAINLINK_READY, 0x08u, 0x08u, 5000u, &ml_ready_tp1);
        reg_1084 = rd32(hw->DpCtrl, DP_LINK_OFF + 0x84u);
        dp_u8 tp1[5] = { 0x21u, 0x00u, 0x00u, 0x00u, 0x00u };
        (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00102u, tp1, 1u + try_lanes, FALSE, &got);
        RtlZeroMemory(lst, sizeof(lst));
        BOOLEAN v_cr = FALSE, v_eq = FALSE;
        for (unsigned tries = 0; tries < 5u; tries++) {
            dp_delay_us(1000u);
            if (!DpHwAuxTransfer(hw, TRUE, TRUE, 0x00202u, lst, 6u, FALSE, &got)) break;
            if (DpCheckCrDone(lst, try_lanes)) { v_cr = TRUE; break; }
            dp_u8 vs[4], pe[4];
            DpExtractAdjustReq(lst, try_lanes, vs, pe);
            dp_u8 max_vs = vs[0], max_pe = pe[0];
            for (dp_u8 l = 1u; l < try_lanes; l++) {
                if (vs[l] > max_vs) max_vs = vs[l];
                if (pe[l] > max_pe) max_pe = pe[l];
            }
            qmp_dp_set_swing(hw, try_rate, max_vs, max_pe);
            for (dp_u8 l = 0; l < try_lanes; l++) {
                tp1[1u + l] = (dp_u8)(vs[l] | (pe[l] << 3) | (vs[l] == 3u ? 0x04u : 0u) | (pe[l] == 3u ? 0x20u : 0u));
            }
            (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00103u, tp1 + 1u, try_lanes, FALSE, &got);
        }

        /* TPS2/TPS3: Channel Equalization */
        if (v_cr) {
            rep->LtCrDone = 1u;
            dp_u32 eq_pat = caps.Tps3Supported ? 0x04u : 0x02u;
            dp_u8  dpcd_pat = caps.Tps3Supported ? 0x23u : 0x22u;
            wr32(hw->DpCtrl, REG_DP_STATE_CTRL, 0x00u);
            KeStallExecutionProcessor(100u);
            wr32(hw->DpCtrl, REG_DP_STATE_CTRL, eq_pat);
            (void)poll_mask(hw->DpCtrl, REG_DP_MAINLINK_READY, eq_pat << 3, eq_pat << 3, 5000u, &ml_ready_tp2);
            tp1[0] = dpcd_pat;
            (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00102u, tp1, 1u + try_lanes, FALSE, &got);
            for (unsigned tries = 0; tries < 6u; tries++) {
                dp_delay_us(eq_wait_us);
                if (!DpHwAuxTransfer(hw, TRUE, TRUE, 0x00202u, lst, 6u, FALSE, &got)) break;
                if (DpCheckEqDone(lst, try_lanes)) { v_eq = TRUE; break; }
                dp_u8 vs[4], pe[4];
                DpExtractAdjustReq(lst, try_lanes, vs, pe);
                dp_u8 max_vs = vs[0], max_pe = pe[0];
                for (dp_u8 l = 1u; l < try_lanes; l++) {
                    if (vs[l] > max_vs) max_vs = vs[l];
                    if (pe[l] > max_pe) max_pe = pe[l];
                }
                qmp_dp_set_swing(hw, try_rate, max_vs, max_pe);
                for (dp_u8 l = 0; l < try_lanes; l++) {
                    tp1[1u + l] = (dp_u8)(vs[l] | (pe[l] << 3) | (vs[l] == 3u ? 0x04u : 0u) | (pe[l] == 3u ? 0x20u : 0u));
                }
                (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00103u, tp1 + 1u, try_lanes, FALSE, &got);
            }
        }

        v_lst0[vi] = lst[0];
        dp_u8 pat_off = 0x00u;
        (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00102u, &pat_off, 1u, FALSE, &got);

        if (v_cr && v_eq) {
            rep->LtEqDone = 1u;
            win_var = vi;
            active_rate  = try_rate;
            active_lanes = try_lanes;
            break;
        }
    }

    /* Recompute Mvid/Nvid/TU if winning LT rate or lane count differs from initial lp */
    if (active_rate != lp.LinkRateMbps || active_lanes != lp.Lanes) {
        dp_u64 req_kbps = (dp_u64)mode.PixelClockKhz * 24ULL;
        dp_u64 cap_kbps = (dp_u64)active_rate * 800ULL * (dp_u64)active_lanes;
        dp_u32 link_sym_khz = active_rate * 100u;
        lp.LinkRateMbps = active_rate;
        lp.Lanes = active_lanes;
        lp.Mvid = (dp_u32)(((dp_u64)mode.PixelClockKhz * (dp_u64)lp.Nvid + (link_sym_khz / 2u)) / link_sym_khz);
        dp_u32 vbd = (dp_u32)((64ULL * req_kbps + cap_kbps - 1ULL) / cap_kbps);
        if (vbd < 1u) vbd = 1u;
        if (vbd > 64u) vbd = 64u;
        lp.ValidBoundaryLink = vbd;
        lp.DelayStartLink = (dp_u32)((64u - vbd) + 1u);
    }

    if (!rep->DpcdValid) {
        dp_u32 pd_rb = rd32(hw->Qmp + QMP_DP_PHY_OFF, DP_PHY_PD_CTL) & 0xFFu;
        dp_u32 cf_rb = rd32(hw->Qmp + QMP_DP_PHY_OFF, DP_PHY_CFG) & 0xFFu;
        dp_u32 a2_rb = rd32(hw->Qmp + QMP_DP_PHY_OFF, DP_PHY_AUX_CFG2) & 0xFFu;
        dp_u32 pi_rb = rd32(hw->DpCtrl, REG_DP_PHY_AUX_INT_STATUS) & 0xFFu;
        rep->PllCReady[1]    = edid_diag;
        rep->PllCmnStatus[1] = (pd_rb << 24) | (cf_rb << 16) | (a2_rb << 8) | pi_rb;
        rep->PllCReady[2]    = clk_ctrl | (aux_pass_hit << 24);
        rep->PllCmnStatus[2] = clk_active;
        rep->PllPhyStatus[2] = aux_pass_hit;
    } else {
        (void)edid_r_diag;
        (void)v_lst0;
        rep->DpAuxStatus     = ((dp_u32)lst[5] << 24) | ((dp_u32)lst[4] << 16) | ((dp_u32)lst[2] << 8) | lst[0];
        rep->PllCReady[1]    = 0u;
        rep->PllCmnStatus[1] = 0u;
        rep->PllPhyStatus[1] = ((ml_ready_tp2 & 0xFFFFu) << 16) | (ml_ready_tp1 & 0xFFFFu);
        rep->PllCReady[2]    = ((win_var & 0xFFu) << 24) | ((orig_link_div & 0xFFu) << 16) |
                               ((cur_link_div & 0xFFu) << 8) | (reg_1084 & 0xFFu);
        rep->PllCmnStatus[2] = clk_active;
        rep->PllPhyStatus[2] = rd32(hw->Dispcc, DISPCC_DPTX0_PIXEL0_CBCR);
    }

    wr32(hw->DpCtrl, REG_DP_STATE_CTRL, 0x00u);
    KeStallExecutionProcessor(100u);

    /* Program MSA & P0 Hardware Checkered Color-Bar TPG (1080p60 or EDID mode)
     * matching upstream msm_dp_panel_timing_cfg() + msm_dp_panel_tpg_enable(). */
    dp_u32 htot = (dp_u32)mode.HActive + mode.HBlank;
    dp_u32 vtot = (dp_u32)mode.VActive + mode.VBlank;
    dp_u32 hstart = (dp_u32)mode.HBlank - mode.HSyncOffset;
    dp_u32 vstart = (dp_u32)mode.VBlank - mode.VSyncOffset;
    dp_u32 hfp = mode.HSyncOffset;
    dp_u32 vfp = mode.VSyncOffset;
    wr32(hw->DpCtrl, REG_DP_SW_MVID, lp.Mvid);
    wr32(hw->DpCtrl, REG_DP_SW_NVID, lp.Nvid);
    wr32(hw->DpCtrl, REG_DP_TOTAL_HOR_VER, (vtot << 16) | htot);
    wr32(hw->DpCtrl, REG_DP_START_HOR_VER, (vstart << 16) | hstart);
    wr32(hw->DpCtrl, REG_DP_HSYNC_VSYNC_POL,
         ((dp_u32)mode.VSyncWidth << 16) | mode.HSyncWidth |
         (mode.HSyncPositive ? 0u : (1u << 15)) | (mode.VSyncPositive ? 0u : (1u << 31)));
    wr32(hw->DpCtrl, REG_DP_ACTIVE_HOR_VER, ((dp_u32)mode.VActive << 16) | mode.HActive);
    wr32(hw->DpCtrl, REG_DP_MISC1_MISC0, 0x01u | (1u << 5)); /* sync clk, 8bpc RGB */
    wr32(hw->DpCtrl, REG_DP_TU, (lp.TuSize > 0u) ? (lp.TuSize - 1u) : 63u); /* tu_size_minus1 */
    wr32(hw->DpCtrl, REG_DP_VALID_BOUNDARY, (lp.DelayStartLink << 16) | lp.ValidBoundaryLink);
    wr32(hw->DpCtrl, REG_DP_VALID_BOUNDARY_2, 0u);
    wr32(hw->DpCtrl, REG_DP_INTF_CONFIG, rd32(hw->DpCtrl, REG_DP_INTF_CONFIG) & ~0x10u); /* non-widebus */

    dp_u32 disp_v_start = vstart * htot + hstart;
    dp_u32 disp_v_end   = (vtot - vfp) * htot - 1u - hfp;
    wr32(hw->DpCtrl, REG_DP_INTF_HSYNC_CTL, (htot << 16) | mode.HSyncWidth);
    wr32(hw->DpCtrl, REG_DP_INTF_VSYNC_PER_F0, vtot * htot);
    wr32(hw->DpCtrl, REG_DP_INTF_VSYNC_PW_F0, (dp_u32)mode.VSyncWidth * htot);
    wr32(hw->DpCtrl, REG_DP_INTF_DISP_V_START, disp_v_start);
    wr32(hw->DpCtrl, REG_DP_INTF_DISP_V_END, disp_v_end);
    wr32(hw->DpCtrl, REG_DP_INTF_ACT_V_START, 0u);
    wr32(hw->DpCtrl, REG_DP_INTF_ACT_V_END, 0u);
    wr32(hw->DpCtrl, REG_DP_INTF_DISP_HCTL, ((hstart + mode.HActive - 1u) << 16) | hstart);
    wr32(hw->DpCtrl, REG_DP_INTF_ACT_HCTL, 0u);
    wr32(hw->DpCtrl, REG_DP_INTF_POLARITY_CTL, 0u);
    wr32(hw->DpCtrl, REG_DP_TPG_MAIN_CONTROL, 0x100u);        /* Checkered color-bar TPG */
    wr32(hw->DpCtrl, REG_DP_TPG_VIDEO_CONFIG, 0x01u | 0x04u); /* 8-bit RGB */
    wr32(hw->DpCtrl, REG_DP_BIST_ENABLE, 0x01u);              /* DPBIST_EN */
    wr32(hw->DpCtrl, REG_DP_TIMING_ENGINE_EN, 0x01u);
    wr32(hw->DpCtrl, REG_DP_INTR_STATUS2, 0x00000492u);       /* ACK status2 bits */
    wr32(hw->DpCtrl, REG_DP_STATE_CTRL, 0x80u);               /* SEND_VIDEO */

    /* Wait 60ms (~3.6 frames @ 60Hz) and verify TX READY_FOR_VIDEO + RX SINK_STATUS + live error count! */
    dp_u32 vid_rdy = 0u;
    (void)poll_mask(hw->DpCtrl, REG_DP_MAINLINK_READY, 0x01u, 0x01u, 50000u, &vid_rdy);
    if (rep->DpcdValid) {
        dp_u8 post_lst[6] = {0};
        dp_u8 err_cnt[2] = {0};
        /* First read clears any stale link-training symbol errors */
        (void)DpHwAuxTransfer(hw, TRUE, TRUE, 0x00210u, err_cnt, 2u, FALSE, &got);
        dp_delay_us(60000u);
        dp_u32 intr2 = rd32(hw->DpCtrl, REG_DP_INTR_STATUS2);
        (void)DpHwAuxTransfer(hw, TRUE, TRUE, 0x00202u, post_lst, 6u, FALSE, &got);
        (void)DpHwAuxTransfer(hw, TRUE, TRUE, 0x00210u, err_cnt, 2u, FALSE, &got);
        rep->PllCReady[1]    = ((dp_u32)post_lst[3] << 24) | ((dp_u32)post_lst[2] << 16) |
                               ((dp_u32)post_lst[0] << 8) | (vid_rdy & 0xFFu);
        rep->PllCmnStatus[1] = ((intr2 & 0xFFFFu) << 16) | ((dp_u32)err_cnt[1] << 8) | err_cnt[0];
    }

    hw->DpActive = TRUE;
    rep->Ok = 1u;
}

static VOID dp_hw_disable_internal(DP_HW_CTX *hw, DP_I2C_BUS *i2c3, BOOLEAN force_hw_off) {
    if (!hw) return;
    BOOLEAN do_hw = hw->DpActive || force_hw_off;
    BOOLEAN disp_on = check_disp_domain_on(hw, NULL);
    BOOLEAN phy_on  = check_usb_phy_domain_on(hw, NULL);
    if (hw->DpCtrl && hw->Dispcc && do_hw && disp_on) {
        /* Strictly gate every MDSS_DP sub-block write on its exact DISPCC CBCR being ON
         * to prevent ARM64 NOC SError if called from an early failure path! */
        if ((rd32(hw->Dispcc, DISPCC_DPTX0_PIXEL0_CBCR) & CBCR_CLK_OFF) == 0u) {
            wr32(hw->DpCtrl, REG_DP_TIMING_ENGINE_EN, 0x00u);
            wr32(hw->DpCtrl, REG_DP_BIST_ENABLE, 0x00u);
            wr32(hw->DpCtrl, REG_DP_TPG_MAIN_CONTROL, 0x00u);
        }
        if ((rd32(hw->Dispcc, DISPCC_DPTX0_LINK_CBCR) & CBCR_CLK_OFF) == 0u) {
            wr32(hw->DpCtrl, REG_DP_STATE_CTRL, 0x100u); /* PUSH_IDLE */
            wr32(hw->DpCtrl, REG_DP_MAINLINK_CTRL, 0x00u);
        }
        if ((rd32(hw->Dispcc, DISPCC_DPTX0_AUX_CBCR) & CBCR_CLK_OFF) == 0u) {
            wr32(hw->DpCtrl, REG_DP_AUX_CTRL, rd32(hw->DpCtrl, REG_DP_AUX_CTRL) & ~0x01u);
        }
    }
    if (hw->Qmp && do_hw && phy_on) {
        qmp_dp_power_off_hw(hw, hw->SavedComMode ? hw->SavedComMode : 0x01u);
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
    hw->VideoStreamMode = FALSE;
    hw->ActiveRateMbps = 0u;
    hw->ActiveLanes = 0u;
}

VOID DpHwDisable(DP_HW_CTX *hw, DP_I2C_BUS *i2c3) {
    dp_hw_disable_internal(hw, i2c3, FALSE);
}

static void fill_video_mode_rep(DADA_POWER_DP_VIDEO_REP *rep, const DP_EDID_MODE *m) {
    if (!rep || !m) return;
    rep->HActive       = m->HActive;
    rep->VActive       = m->VActive;
    rep->HBlank        = m->HBlank;
    rep->HSyncOffset   = m->HSyncOffset;
    rep->HSyncWidth    = m->HSyncWidth;
    rep->VBlank        = m->VBlank;
    rep->VSyncOffset   = m->VSyncOffset;
    rep->VSyncWidth    = m->VSyncWidth;
    rep->HSyncPositive = m->HSyncPositive;
    rep->VSyncPositive = m->VSyncPositive;
    rep->PixelClockKhz = m->PixelClockKhz;
    dp_u64 htot = (dp_u64)m->HActive + m->HBlank;
    dp_u64 vtot = (dp_u64)m->VActive + m->VBlank;
    if (htot > 0ULL && vtot > 0ULL && m->PixelClockKhz > 0u) {
        rep->RefreshHz = (dp_u32)(((dp_u64)m->PixelClockKhz * 1000ULL + (htot * vtot) / 2ULL) / (htot * vtot));
    }
}

static BOOLEAN read_edid_blocks(DP_HW_CTX *hw, dp_u8 edid_out[256], dp_u32 *len_out) {
    if (len_out) *len_out = 0u;
    RtlZeroMemory(edid_out, 256u);
    dp_u32 got = 0u;
    dp_u8 off0 = 0u;
    if (!DpHwAuxTransfer(hw, FALSE, FALSE, 0x50u, &off0, 1u, TRUE, &got)) {
        return FALSE;
    }
    for (dp_u32 off = 0u; off < 128u; off += 16u) {
        if (!DpHwAuxTransfer(hw, FALSE, TRUE, 0x50u, edid_out + off, 16u, TRUE, &got) || got != 16u) {
            (void)DpHwAuxTransfer(hw, FALSE, TRUE, 0x50u, NULL, 0u, FALSE, &got);
            return FALSE;
        }
    }
    (void)DpHwAuxTransfer(hw, FALSE, TRUE, 0x50u, NULL, 0u, FALSE, &got);

    dp_u32 total = 128u;
    if (edid_out[126] >= 1u) {
        dp_u8 off128 = 128u;
        if (DpHwAuxTransfer(hw, FALSE, FALSE, 0x50u, &off128, 1u, TRUE, &got)) {
            BOOLEAN b1_ok = TRUE;
            for (dp_u32 off = 0u; off < 128u; off += 16u) {
                if (!DpHwAuxTransfer(hw, FALSE, TRUE, 0x50u, edid_out + 128u + off, 16u, TRUE, &got) || got != 16u) {
                    b1_ok = FALSE;
                    break;
                }
            }
            (void)DpHwAuxTransfer(hw, FALSE, TRUE, 0x50u, NULL, 0u, FALSE, &got);
            if (b1_ok) {
                dp_u8 sum = 0u;
                for (unsigned i = 0; i < 128u; i++) sum = (dp_u8)(sum + edid_out[128u + i]);
                if (sum == 0u) total = 256u;
            }
        }
    }
    if (len_out) *len_out = total;
    return TRUE;
}

static BOOLEAN probe_dpcd_and_edid_locked(
    DP_HW_CTX *hw,
    DP_I2C_BUS *i2c3,
    BOOLEAN wcd_present,
    BOOLEAN reverse_cc2,
    dp_u8 dpcd_out[16],
    DP_DPCD_CAPS *caps_out,
    dp_u8 edid_out[256],
    dp_u32 *edid_len_out,
    DP_EDID_MODE *mode_out
) {
    RtlZeroMemory(dpcd_out, 16u);
    RtlZeroMemory(caps_out, sizeof(*caps_out));
    RtlZeroMemory(edid_out, 256u);
    if (edid_len_out) *edid_len_out = 0u;
    DpGetDefault1080p60Mode(mode_out);

    if (!hw->DpActive) {
        wr32(hw->DpCtrl, REG_DP_SW_RESET, 0x01u);
        dp_delay_us(1000u);
        wr32(hw->DpCtrl, REG_DP_SW_RESET, 0x00u);
        dp_delay_us(1000u);
    }
    wr32(hw->DpCtrl, REG_DP_PHY_CTRL, 0u);
    wr32(hw->DpCtrl, REG_DP_HPD_CTRL, 0x01u);

    dp_u32 got = 0u;
    dp_u32 sw_tc = reverse_cc2 ? 0x03u : 0x02u;
    BOOLEAN sbu_candidates[2] = { reverse_cc2, !reverse_cc2 };
    BOOLEAN dpcd_ok = FALSE;
    for (unsigned pass = 0u; pass < 2u && !dpcd_ok; pass++) {
        if (pass == 0u && !hw->DpActive) {
            /* SM8750 3nm golden AUX bring-up: preserve SW QMP_COM_TYPEC_CTRL (0x02 CC1 / 0x03 CC2)
             * so live USB 3.0 SuperSpeed links on the dock NEVER drop during DP AUX/EDID probe! */
            dp_u32 cur_mode = rd32(hw->Qmp, QMP_COM_PHY_MODE_CTRL) & 0xFFu;
            dp_u32 cur_ovrd = rd32(hw->Qmp, QMP_COM_RESET_OVRD_CTRL) & 0xFFu;
            wr32(hw->Qmp, QMP_COM_POWER_DOWN_CTRL, 0x01u);
            wr32(hw->Qmp, QMP_COM_TYPEC_CTRL, sw_tc);
            wr32(hw->Qmp, QMP_COM_PHY_MODE_CTRL, cur_mode | 0x02u);
            wr32(hw->Qmp, QMP_COM_RESET_OVRD_CTRL, cur_ovrd & ~0x03u);
            wr32(hw->Qmp, QMP_COM_SWI_CTRL, (rd32(hw->Qmp, QMP_COM_SWI_CTRL) & 0xFFu) & ~0x03u);
            wr32(hw->Qmp, QMP_COM_SW_RESET, (rd32(hw->Qmp, QMP_COM_SW_RESET) & 0xFFu) & ~0x01u);
            KeStallExecutionProcessor(100u);
            wr32(hw->Qmp + QMP_DP_PHY_OFF, DP_PHY_CFG, 0x00u);
            wr32(hw->Qmp + QMP_DP_PHY_OFF, DP_PHY_MODE, reverse_cc2 ? 0x4Cu : 0x5Cu);
            qmp_dp_aux_init_hw(hw);
            dp_delay_us(1000u);
        } else if (pass == 1u && !hw->DpActive) {
            dp_u32 cr0 = 0u, cmn0 = 0u, st0 = 0u;
            (void)qmp_dp_power_on_and_lock(hw, 1620u, 2u, reverse_cc2, 0x0Au, 0x03u, sw_tc, TRUE, 1u, &cr0, &cmn0, &st0);
            dp_delay_us(2000u);
        }
        for (unsigned si = 0u; si < 2u; si++) {
            if (i2c3 && wcd_present) {
                (void)DpWcd939xSetAuxMode(i2c3, TRUE, sbu_candidates[si], TRUE);
                /* WCD939x analog switch + leakage canceller needs ~20ms to settle before AUX reset! */
                dp_delay_us(20000u);
            }
            /* Reset MDSS_DP AUX controller AFTER QMP AUX PHY & WCD939x SBU switch have settled! */
            wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x12u);
            dp_delay_us(1000u);
            wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x10u);
            wr32(hw->DpCtrl, REG_DP_TIMEOUT_COUNT, 0xFFFFu);
            wr32(hw->DpCtrl, REG_DP_AUX_LIMITS, 0xFFFFu);
            wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x11u);
            RtlZeroMemory(dpcd_out, 16u);
            if (DpHwAuxTransfer(hw, TRUE, TRUE, 0x00000u, dpcd_out, 16u, FALSE, &got) &&
                got == 16u && DpParseDpcdCaps(dpcd_out, caps_out)) {
                dpcd_ok = TRUE;
                break;
            }
        }
    }
    if (!dpcd_ok) return FALSE;

    dp_u8 pwr = 1u;
    (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00600u, &pwr, 1u, FALSE, &got);
    /* Wait for DP-to-HDMI bridge ICs to power HDMI +5V and read downstream EDID EEPROM
     * instead of returning an internal fallback stub EDID (typically takes 30-100 ms). */
    dp_u8 sink_cnt = 0u;
    BOOLEAN sink_cnt_valid = FALSE;
    for (unsigned wait_ms = 0u; wait_ms < 120u; wait_ms += 10u) {
        dp_delay_us(10000u);
        if (wait_ms >= 30u) {
            if (DpHwAuxTransfer(hw, TRUE, TRUE, 0x00200u, &sink_cnt, 1u, FALSE, &got) && got == 1u) {
                sink_cnt_valid = TRUE;
                if ((sink_cnt & 0x3Fu) > 0u) break;
            }
        }
    }

    dp_u32 elen = 0u;
    if (read_edid_blocks(hw, edid_out, &elen) && elen >= 128u) {
        DP_EDID_MODE parsed;
        if (DpParseEdidBlock0(edid_out, &parsed)) {
            /* If no monitor name (0xFC) yet, wait 80ms and re-read once in case bridge just
             * finished reading downstream HDMI EEPROM after waking from D3. */
            if (parsed.MonitorName[0] == '\0') {
                dp_u8 edid_retry[256];
                dp_u32 elen_retry = 0u;
                DP_EDID_MODE parsed_retry;
                dp_delay_us(80000u);
                if (read_edid_blocks(hw, edid_retry, &elen_retry) && elen_retry >= 128u &&
                    DpParseEdidBlock0(edid_retry, &parsed_retry)) {
                    RtlCopyMemory(edid_out, edid_retry, 256u);
                    elen = elen_retry;
                    parsed = parsed_retry;
                }
            }
            *mode_out = parsed;
            if (edid_len_out) *edid_len_out = elen;
        }
    } else if ((dpcd_out[5] & 0x01u) != 0u && sink_cnt_valid && (sink_cnt & 0x3Fu) == 0u) {
        /* Bare Type-C DP-to-HDMI dock with 0 downstream sinks and no EDID: do NOT report a phantom monitor! */
        return FALSE;
    }
    return TRUE;
}

static dp_u32 pack4_le(const dp_u8 *b) {
    return (dp_u32)b[0] | ((dp_u32)b[1] << 8) | ((dp_u32)b[2] << 16) | ((dp_u32)b[3] << 24);
}

VOID DpHwDumpDpcd(DP_HW_CTX *hw, DP_I2C_BUS *i2c3, BOOLEAN reverse_cc2, DADA_POWER_DP_REP *rep) {
    DpHwProbe(hw, i2c3, NULL, rep);
    rep->Op = DADA_DP_OP_DUMP_DPCD;
    if (!rep->DispDomainOn || !rep->UsbPhyDomainOn || !hw->DpCtrl || !hw->Qmp) {
        rep->Ok = 0u;
        return;
    }

    BOOLEAN added_ref = FALSE, added_uaux = FALSE, added_ucom = FALSE, added_upipe = FALSE, added_aux = FALSE;
    if (!hw->DpActive) {
        if (hw->TcsrRef) {
            dp_u32 tr = rd32(hw->TcsrRef, TCSR_USB3_CLKREF_OFF);
            if (tr != MAXULONG && (tr & 1u) == 0u) {
                wr32(hw->TcsrRef, TCSR_USB3_CLKREF_OFF, tr | 1u);
                added_ref = TRUE;
            }
        }
        if (hw->Gcc) {
            (void)enable_branch(hw->Gcc, GCC_USB3_PRIM_PHY_AUX_CBCR, &added_uaux);
            (void)enable_branch(hw->Gcc, GCC_USB3_PRIM_PHY_COM_CBCR, &added_ucom);
            (void)enable_branch(hw->Gcc, GCC_USB3_PRIM_PHY_PIPE_CBCR, &added_upipe);
        }
        (void)rcg_set_parent(hw->Dispcc, DISPCC_DPTX0_AUX_RCGR, 0u, 1u);
        (void)enable_branch(hw->Dispcc, DISPCC_DPTX0_AUX_CBCR, &added_aux);
        wr32(hw->DpCtrl, REG_DP_SW_RESET, 0x01u);
        dp_delay_us(1000u);
        wr32(hw->DpCtrl, REG_DP_SW_RESET, 0x00u);
        dp_delay_us(1000u);
        wr32(hw->DpCtrl, REG_DP_PHY_CTRL, 0u);
        wr32(hw->DpCtrl, REG_DP_HPD_CTRL, 0x01u);
        wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x12u);
        dp_delay_us(1000u);
        wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x10u);
        wr32(hw->DpCtrl, REG_DP_TIMEOUT_COUNT, 0xFFFFu);
        wr32(hw->DpCtrl, REG_DP_AUX_LIMITS, 0xFFFFu);
        wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x11u);
    }

    dp_u8 dpcd[16] = {0}, dfp[4] = {0}, sink[8] = {0}, branch[12] = {0};
    dp_u32 got = 0u;
    BOOLEAN dpcd_ok = FALSE;
    dp_u32 combo_intr[4] = {0};
    dp_u32 combo_hit = 0xFFu;
    dp_u32 orig_tc = rd32(hw->Qmp, QMP_COM_TYPEC_CTRL) & 0xFFu;
    typedef struct { dp_u32 tc; BOOLEAN wcd_rev; } AUX_COMBO;
    AUX_COMBO combos[4] = {
        { 0x03u, TRUE  },
        { 0x00u, TRUE  },
        { 0x00u, FALSE },
        { 0x03u, FALSE },
    };
    if (!hw->DpActive) {
        dp_u32 cur_mode = rd32(hw->Qmp, QMP_COM_PHY_MODE_CTRL) & 0xFFu;
        dp_u32 cur_ovrd = rd32(hw->Qmp, QMP_COM_RESET_OVRD_CTRL) & 0xFFu;
        wr32(hw->Qmp, QMP_COM_POWER_DOWN_CTRL, 0x01u);
        wr32(hw->Qmp, QMP_COM_PHY_MODE_CTRL, cur_mode | 0x02u);
        wr32(hw->Qmp, QMP_COM_RESET_OVRD_CTRL, cur_ovrd & ~0x03u);
        wr32(hw->Qmp, QMP_COM_SWI_CTRL, (rd32(hw->Qmp, QMP_COM_SWI_CTRL) & 0xFFu) & ~0x03u);
        wr32(hw->Qmp, QMP_COM_SW_RESET, (rd32(hw->Qmp, QMP_COM_SW_RESET) & 0xFFu) & ~0x01u);
        KeStallExecutionProcessor(100u);
        wr32(hw->Qmp + QMP_DP_PHY_OFF, DP_PHY_CFG, 0x00u);
        wr32(hw->Qmp + QMP_DP_PHY_OFF, DP_PHY_MODE, reverse_cc2 ? 0x4Cu : 0x5Cu);
        qmp_dp_aux_init_hw(hw);
        wr32(hw->Qmp + QMP_DP_PHY_OFF, DP_PHY_PD_CTL, 0x7Du);
        dp_delay_us(1000u);
    }
    for (unsigned ci = 0u; ci < 4u && !dpcd_ok; ci++) {
        if (!hw->DpActive) {
            wr32(hw->Qmp, QMP_COM_TYPEC_CTRL, combos[ci].tc);
            wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x12u);
            dp_delay_us(1000u);
            wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x10u);
            wr32(hw->DpCtrl, REG_DP_TIMEOUT_COUNT, 0xFFFFu);
            wr32(hw->DpCtrl, REG_DP_AUX_LIMITS, 0xFFFFu);
            wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x11u);
        }
        if (i2c3 && rep->WcdPresent) {
            (void)DpWcd939xSetAuxMode(i2c3, TRUE, combos[ci].wcd_rev, TRUE);
            dp_delay_us(2000u);
        }
        RtlZeroMemory(dpcd, sizeof(dpcd));
        if (DpHwAuxTransfer(hw, TRUE, TRUE, 0x00000u, dpcd, 16u, FALSE, &got) && got == 16u) {
            dpcd_ok = TRUE;
            combo_hit = ci;
            break;
        }
        combo_intr[ci] = g_last_aux_intr;
    }

    if (dpcd_ok) {
        dp_u8 pwr = 1u;
        (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00600u, &pwr, 1u, FALSE, &got);
        dp_delay_us(10000u);
        (void)DpHwAuxTransfer(hw, TRUE, TRUE, 0x00080u, dfp, 4u, FALSE, &got);
        (void)DpHwAuxTransfer(hw, TRUE, TRUE, 0x00200u, sink, 8u, FALSE, &got);
        (void)DpHwAuxTransfer(hw, TRUE, TRUE, 0x00500u, branch, 12u, FALSE, &got);
        rep->DpcdValid    = 1u;
        rep->PllCReady[0] = pack4_le(dpcd + 0u);
        rep->PllCReady[1] = pack4_le(dpcd + 4u);
        rep->PllCReady[2] = pack4_le(dpcd + 8u);
        rep->PllCmnStatus[0] = pack4_le(sink + 0u);
        rep->PllCmnStatus[1] = pack4_le(sink + 4u);
        rep->PllCmnStatus[2] = pack4_le(dfp + 0u);
        rep->PllPhyStatus[0] = pack4_le(branch + 0u);
        rep->PllPhyStatus[1] = pack4_le(branch + 4u);
        rep->PllPhyStatus[2] = pack4_le(branch + 8u);
        rep->DpAuxStatus     = pack4_le(dpcd + 12u);
        rep->DpHpdIntStatus  = combo_hit;
        rep->Ok = 1u;
    } else {
        PUCHAR phy = hw->Qmp + QMP_DP_PHY_OFF;
        rep->DpAuxStatus    = g_last_aux_intr;
        rep->DpHpdIntStatus = (g_last_aux_status & 0xFFFFu) |
                              ((rd32(phy, DP_PHY_AUX_INT_STATUS_V6) & 0xFFu) << 16) |
                              ((rd32(hw->DpCtrl, REG_DP_AUX_CTRL) & 0xFFu) << 24);
        rep->PllCReady[0]   = combo_intr[0];
        rep->PllCReady[1]   = combo_intr[1];
        rep->PllCReady[2]   = combo_intr[2];
        rep->PllCmnStatus[0]= combo_intr[3];
        rep->PllCmnStatus[1]= rd32(hw->DpCtrl, DP_AUX_OFF + 0x4Cu);
        rep->PllCmnStatus[2]= rd32(hw->DpCtrl, DP_AUX_OFF + 0x54u);
        rep->PllPhyStatus[0]= rd32(phy, 0x0DCu);
        rep->PllPhyStatus[1]= rd32(phy, 0x10Cu);
        rep->PllPhyStatus[2]= rd32(hw->DpCtrl, REG_DP_CLK_ACTIVE);
        rep->Ok = 0u;
    }

    if (!hw->DpActive) {
        wr32(hw->Qmp, QMP_COM_TYPEC_CTRL, orig_tc);
        if ((rd32(hw->Qmp + QMP_DP_PHY_OFF, DP_PHY_CFG) & 0xFFu) != 0u) {
            qmp_dp_power_off_hw(hw, 0x01u);
        }
        if (i2c3) (void)DpWcd939xSetAuxMode(i2c3, FALSE, FALSE, TRUE);
        disable_branch_if_added(hw->Dispcc, DISPCC_DPTX0_AUX_CBCR, &added_aux);
        if (hw->Gcc) {
            disable_branch_if_added(hw->Gcc, GCC_USB3_PRIM_PHY_PIPE_CBCR, &added_upipe);
            disable_branch_if_added(hw->Gcc, GCC_USB3_PRIM_PHY_COM_CBCR, &added_ucom);
            disable_branch_if_added(hw->Gcc, GCC_USB3_PRIM_PHY_AUX_CBCR, &added_uaux);
        }
        if (added_ref && hw->TcsrRef) {
            dp_u32 tr = rd32(hw->TcsrRef, TCSR_USB3_CLKREF_OFF);
            if (tr != MAXULONG) wr32(hw->TcsrRef, TCSR_USB3_CLKREF_OFF, tr & ~1u);
        }
    }
}

VOID DpHwPollHotplug(DP_HW_CTX *hw, DP_I2C_BUS *i2c3, BOOLEAN cable_attached) {
    if (!hw) return;
    if (!cable_attached) {
        hw->CachedEdidLen = 0u;
        RtlZeroMemory(hw->CachedEdid, sizeof(hw->CachedEdid));
        RtlZeroMemory(&hw->CachedMode, sizeof(hw->CachedMode));
        hw->LinkDropCount = 0u;
        if (hw->DpActive) {
            DpHwDisable(hw, i2c3);
        }
        return;
    }

    if (!hw->DpActive || !hw->VideoStreamMode || !hw->DpCtrl) {
        hw->LinkDropCount = 0u;
        return;
    }

    /* Check downstream sink lock every 2nd worker tick (~2s) to detect HDMI cable/dongle unplug
     * even while the Type-C dock itself stays connected to the phone. */
    hw->HotplugPollDiv++;
    if ((hw->HotplugPollDiv & 1u) != 0u) return;

    dp_u8 st[6] = {0};
    dp_u32 got = 0u;
    BOOLEAN aux_ok = DpHwAuxTransfer(hw, TRUE, TRUE, 0x00200u, st, 6u, FALSE, &got) && (got == 6u);
    /* Hot-unplug is AUX loss or SINK_COUNT==0; do not disconnect a live display on transient EQ status. */
    BOOLEAN sink_alive = aux_ok && ((st[0] & 0x3Fu) > 0u);
    if (sink_alive) {
        hw->LinkDropCount = 0u;
    } else {
        hw->LinkDropCount++;
        if (hw->LinkDropCount >= 2u) {
            hw->CachedEdidLen = 0u;
            RtlZeroMemory(hw->CachedEdid, sizeof(hw->CachedEdid));
            RtlZeroMemory(&hw->CachedMode, sizeof(hw->CachedMode));
            hw->LinkDropCount = 0u;
            DpHwDisable(hw, i2c3);
        }
    }
}

VOID DpHwVideoControl(
    DP_HW_CTX *hw,
    DP_I2C_BUS *i2c3,
    dp_u32 detected_cc_orient,
    const DADA_POWER_DP_VIDEO_REQ *req_in,
    DADA_POWER_DP_VIDEO_REP *rep
) {
    DADA_POWER_DP_VIDEO_REQ req_local;
    if (req_in) {
        req_local = *req_in;
    } else {
        RtlZeroMemory(&req_local, sizeof(req_local));
        req_local.Op = DADA_DP_VID_OP_STATUS;
    }
    const DADA_POWER_DP_VIDEO_REQ *req = &req_local;

    RtlZeroMemory(rep, sizeof(*rep));
    rep->Size    = sizeof(*rep);
    rep->Version = DADA_POWER_ABI_VERSION;
    rep->Op      = req_in ? req->Op : DADA_DP_VID_OP_STATUS;
    if (!hw || !req_in) return;

    if (req->Op == DADA_DP_VID_OP_DISABLE) {
        hw->CachedEdidLen = 0u;
        RtlZeroMemory(hw->CachedEdid, sizeof(hw->CachedEdid));
        RtlZeroMemory(&hw->CachedMode, sizeof(hw->CachedMode));
        hw->LinkDropCount = 0u;
        DpHwDisable(hw, i2c3);
        rep->Ok = 1u;
        return;
    }

    if (req->Op == DADA_DP_VID_OP_DIAG_DUMP) {
        DADA_POWER_DP_REP pr;
        DpHwProbe(hw, i2c3, NULL, &pr);
        dp_u32 *out = (dp_u32 *)rep->Edid;
        RtlZeroMemory(rep->Edid, sizeof(rep->Edid));
        dp_u32 pg = req->ReverseCc2;
        if (pr.UsbPhyDomainOn && hw->Qmp) {
            dp_u32 com0 = rd32(hw->Qmp + QMP_COM_OFF, 0x00u);
            BOOLEAN dp_phy_clk_on = hw->DpActive && ((com0 & 0x02u) != 0u);
            PUCHAR base = NULL;
            dp_u32 off0 = 0u;
            if (dp_phy_clk_on) {
                if      (pg == 0u)  { base = hw->Qmp + QMP_DP_PHY_OFF;    off0 = 0x000u; }
                else if (pg == 1u)  { base = hw->Qmp + QMP_DP_PHY_OFF;    off0 = 0x100u; }
                else if (pg == 2u)  { base = hw->Qmp + QMP_DP_TX0_OFF;    off0 = 0x000u; }
                else if (pg == 3u)  { base = hw->Qmp + QMP_DP_TX0_OFF;    off0 = 0x100u; }
                else if (pg == 4u)  { base = hw->Qmp + QMP_DP_TX1_OFF;    off0 = 0x000u; }
                else if (pg == 5u)  { base = hw->Qmp + QMP_DP_SERDES_OFF; off0 = 0x000u; }
                else if (pg == 6u)  { base = hw->Qmp + QMP_DP_SERDES_OFF; off0 = 0x100u; }
                else if (pg == 7u && pr.DispDomainOn && hw->DpCtrl) { base = hw->DpCtrl + DP_AHB_OFF;  off0 = 0x000u; }
                else if (pg == 8u && pr.DispDomainOn && hw->DpCtrl) { base = hw->DpCtrl + DP_LINK_OFF; off0 = 0x000u; }
                else if (pg == 9u && pr.DispDomainOn && hw->DpCtrl) { base = hw->DpCtrl + DP_LINK_OFF; off0 = 0x100u; }
                else if (pg == 10u) { base = hw->Qmp + 0x1600u;           off0 = 0x000u; }
                else if (pg == 11u) { base = hw->Qmp + 0x1700u;           off0 = 0x000u; }
                if (base) {
                    for (unsigned i = 0; i < 64u; i++) out[i] = rd32(base, off0 + i * 4u);
                }
            }
        }
        rep->EdidLen = 256u;
        rep->Ok = 1u;
        return;
    }

    if (req->Op == DADA_DP_VID_OP_STATUS) {
        BOOLEAN attached = (detected_cc_orient == 1u || detected_cc_orient == 2u);
        rep->CcOrient     = attached ? detected_cc_orient : 0u;
        rep->Connected    = (attached && (hw->DpActive || hw->CachedEdidLen >= 128u)) ? 1u : 0u;
        rep->VideoActive  = (attached && hw->DpActive && hw->VideoStreamMode) ? 1u : 0u;
        rep->LinkRateMbps = attached ? hw->ActiveRateMbps : 0u;
        rep->ActiveLanes  = attached ? hw->ActiveLanes : 0u;
        rep->EdidValid    = (attached && hw->CachedEdidLen >= 128u) ? 1u : 0u;
        rep->EdidLen      = attached ? hw->CachedEdidLen : 0u;
        if (attached && hw->CachedEdidLen > 0u && hw->CachedEdidLen <= sizeof(rep->Edid)) {
            RtlCopyMemory(rep->Edid, hw->CachedEdid, hw->CachedEdidLen);
            fill_video_mode_rep(rep, &hw->CachedMode);
        }
        if (attached && hw->DpActive && hw->DpCtrl) {
            DADA_POWER_DP_REP pr;
            DpHwProbe(hw, i2c3, NULL, &pr);
            if (pr.DispDomainOn) {
                rep->MainlinkReady = rd32(hw->DpCtrl, REG_DP_MAINLINK_READY);
                rep->IntrStatus2   = rd32(hw->DpCtrl, REG_DP_INTR_STATUS2);
            }
        }
        rep->Ok = 1u;
        return;
    }

    dp_u32 cc_orient = detected_cc_orient;
    if (req->ReverseCc2 == 1u) cc_orient = 1u;
    else if (req->ReverseCc2 == 2u) cc_orient = 2u;
    if (cc_orient != 1u && cc_orient != 2u) cc_orient = 2u;
    BOOLEAN reverse_cc2 = (cc_orient == 2u);
    rep->CcOrient = cc_orient;

    DADA_POWER_DP_REP pr;
    DpHwProbe(hw, i2c3, NULL, &pr);
    if (!pr.DispDomainOn || !pr.UsbPhyDomainOn || !hw->DpCtrl || !hw->Qmp) {
        rep->Ok = 0u;
        return;
    }

    if (req->Op == DADA_DP_VID_OP_PROBE_EDID) {
        if (hw->DpActive && hw->CachedEdidLen >= 128u) {
            rep->Connected    = 1u;
            rep->VideoActive  = hw->VideoStreamMode ? 1u : 0u;
            rep->LinkRateMbps = hw->ActiveRateMbps;
            rep->ActiveLanes  = hw->ActiveLanes;
            rep->EdidValid    = 1u;
            rep->EdidLen      = hw->CachedEdidLen;
            RtlCopyMemory(rep->Edid, hw->CachedEdid, hw->CachedEdidLen);
            fill_video_mode_rep(rep, &hw->CachedMode);
            rep->Ok = 1u;
            return;
        }
        BOOLEAN added_ref = FALSE, added_uaux = FALSE, added_ucom = FALSE, added_upipe = FALSE, added_aux = FALSE;
        if (hw->TcsrRef) {
            dp_u32 tr = rd32(hw->TcsrRef, TCSR_USB3_CLKREF_OFF);
            if (tr != MAXULONG && (tr & 1u) == 0u) {
                wr32(hw->TcsrRef, TCSR_USB3_CLKREF_OFF, tr | 1u);
                added_ref = TRUE;
            }
        }
        if (hw->Gcc) {
            (void)enable_branch(hw->Gcc, GCC_USB3_PRIM_PHY_AUX_CBCR, &added_uaux);
            (void)enable_branch(hw->Gcc, GCC_USB3_PRIM_PHY_COM_CBCR, &added_ucom);
            (void)enable_branch(hw->Gcc, GCC_USB3_PRIM_PHY_PIPE_CBCR, &added_upipe);
        }
        (void)rcg_set_parent(hw->Dispcc, DISPCC_DPTX0_AUX_RCGR, 0u, 1u);
        (void)enable_branch(hw->Dispcc, DISPCC_DPTX0_AUX_CBCR, &added_aux);
        dp_u8 dpcd[16];
        DP_DPCD_CAPS caps;
        dp_u8 edid[256];
        dp_u32 elen = 0u;
        DP_EDID_MODE mode;
        dp_u32 saved_tc = rd32(hw->Qmp, QMP_COM_TYPEC_CTRL) & 0xFFu;
        BOOLEAN ok = probe_dpcd_and_edid_locked(hw, i2c3, pr.WcdPresent != 0u, reverse_cc2,
                                                dpcd, &caps, edid, &elen, &mode);
        if (!hw->DpActive) {
            /* Restore QMP_COM_TYPEC_CTRL cleanly so usb_typec.c never triggers a USB3 PCS reset */
            wr32(hw->Qmp, QMP_COM_TYPEC_CTRL, saved_tc);
            if (!ok && i2c3) (void)DpWcd939xSetAuxMode(i2c3, FALSE, FALSE, TRUE);
            disable_branch_if_added(hw->Dispcc, DISPCC_DPTX0_AUX_CBCR, &added_aux);
            if (hw->Gcc) {
                disable_branch_if_added(hw->Gcc, GCC_USB3_PRIM_PHY_PIPE_CBCR, &added_upipe);
                disable_branch_if_added(hw->Gcc, GCC_USB3_PRIM_PHY_COM_CBCR, &added_ucom);
                disable_branch_if_added(hw->Gcc, GCC_USB3_PRIM_PHY_AUX_CBCR, &added_uaux);
            }
            if (added_ref && hw->TcsrRef) {
                wr32(hw->TcsrRef, TCSR_USB3_CLKREF_OFF, rd32(hw->TcsrRef, TCSR_USB3_CLKREF_OFF) & ~1u);
            }
        }
        if (ok) {
            rep->Connected = 1u;
            rep->LinkRateMbps = caps.MaxLinkRateMbps;
            /* Expose verified 1-lane HBR2 (4.32 Gbps, up to 1920x1200@60 / 1920x1080@72)
             * until SM8750 Windows Pin-D physical Lane 1 EQ is resolved, so Windows selects
             * EDID modes guaranteed to lock cleanly on both CC1 and CC2 with USB 3.0 active. */
            rep->ActiveLanes  = 1u;
            if (elen >= 128u) {
                hw->CachedEdidLen = elen;
                RtlCopyMemory(hw->CachedEdid, edid, elen);
                hw->CachedMode = mode;
                rep->EdidValid = 1u;
                rep->EdidLen   = elen;
                RtlCopyMemory(rep->Edid, edid, elen);
                fill_video_mode_rep(rep, &mode);
            }
        } else if (!hw->DpActive) {
            hw->CachedEdidLen = 0u;
        }
        rep->Ok = ok ? 1u : 0u;
        return;
    }

    if (req->Op != DADA_DP_VID_OP_ENABLE_VIDEO) {
        rep->Ok = 0u;
        return;
    }

    /* ENABLE_VIDEO: full DP AUX + EDID + QMP PLL + DISPCC + TSYNC + Link Training + MSA + SEND_VIDEO (TPG=0, BIST=0) */
    if (hw->DpActive) {
        DpHwDisable(hw, i2c3);
        dp_delay_us(3000u);
    }

    hw->SavedComMode  = 0x01u;
    hw->SavedComOvrd  = rd32(hw->Qmp, QMP_COM_RESET_OVRD_CTRL) & 0xFFu;
    hw->SavedComTypec = rd32(hw->Qmp, QMP_COM_TYPEC_CTRL) & 0xFFu;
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

    dp_u8 dpcd[16];
    DP_DPCD_CAPS caps;
    dp_u8 edid[256];
    dp_u32 elen = 0u;
    DP_EDID_MODE mode;
    BOOLEAN dpcd_ok = probe_dpcd_and_edid_locked(hw, i2c3, pr.WcdPresent != 0u, reverse_cc2,
                                                 dpcd, &caps, edid, &elen, &mode);
    if (!dpcd_ok) {
        dp_hw_disable_internal(hw, i2c3, TRUE);
        rep->MainlinkReady = 0xDEAD0001u;
        rep->IntrStatus2   = g_last_aux_intr;
        rep->Ok = 0u;
        return;
    }

    rep->Connected = 1u;
    if (elen >= 128u) {
        hw->CachedEdidLen = elen;
        RtlCopyMemory(hw->CachedEdid, edid, elen);
        hw->CachedMode = mode;
        rep->EdidValid = 1u;
        rep->EdidLen   = elen;
        RtlCopyMemory(rep->Edid, edid, elen);
    }

    /* Allow caller (qcdxkm8750.sys) to override timing if explicitly requested */
    if (req->Width >= 640u && req->Height >= 480u && req->PixelClockKhz >= 25000u &&
        req->HBlank > 0u && req->VBlank > 0u) {
        mode.HActive       = (dp_u16)req->Width;
        mode.VActive       = (dp_u16)req->Height;
        mode.PixelClockKhz = req->PixelClockKhz;
        mode.HBlank        = (dp_u16)req->HBlank;
        mode.HSyncOffset   = (dp_u16)req->HSyncOffset;
        mode.HSyncWidth    = (dp_u16)req->HSyncWidth;
        mode.VBlank        = (dp_u16)req->VBlank;
        mode.VSyncOffset   = (dp_u16)req->VSyncOffset;
        mode.VSyncWidth    = (dp_u16)req->VSyncWidth;
        mode.HSyncPositive = req->HSyncPositive ? 1u : 0u;
        mode.VSyncPositive = req->VSyncPositive ? 1u : 0u;
        mode.Valid         = 1u;
    }
    fill_video_mode_rep(rep, &mode);

    dp_u8 max_l = (req->Lanes == 4u) ? 4u : 2u;
    if (caps.MaxLanes < max_l) max_l = caps.MaxLanes;
    dp_u32 max_r = caps.MaxLinkRateMbps;

    DP_LINK_TIMING_PARAMS lp;
    if (!DpComputeLinkParams(&mode, 8u, max_r, max_l, &lp)) {
        DpGetDefault1080p60Mode(&mode);
        (void)DpComputeLinkParams(&mode, 8u, 2700u, 2u, &lp);
    }

    /* SM8750 3nm golden Pin Assignment D: QMP_COM_TYPEC_CTRL=0x00 + ComMode=0x03 + PhyLanes=2
     * (verified on Android 5400Mbpsx2 AND Windows DPCD Combo 1!).
     * Include polarity / config / 4-lane fallbacks so any board/cable lane polarity locks on first call. */
    typedef struct {
        dp_u32  Rate;
        dp_u8   Lanes;
        dp_u8   PhyLanes;
        dp_u32  ComMode;
        dp_u32  TypecCtrl;
        dp_u32  TxProfile;
        BOOLEAN PhyRev;
    } DP_TRY_CFG;
    dp_u32 hi_rate = (max_r >= 5400u) ? 5400u : max_r;
    dp_u32 sw_tc   = reverse_cc2 ? 0x03u : 0x02u;
    DP_TRY_CFG tries_cfg[5] = {
        { lp.LinkRateMbps, lp.Lanes, 2u, 0x03u, sw_tc, 1u, reverse_cc2 }, /* 0: Pin D 2-lane (USB3+DP) + 3nm + 0xC8=0x22 */
        { hi_rate,         1u,       1u, 0x03u, sw_tc, 1u, reverse_cc2 }, /* 1: Pin D 1-lane HBR2 (bias=0x3E/drvr=0x13, verified 0x07 on CC1+CC2!) */
        { hi_rate,         1u,       2u, 0x03u, sw_tc, 1u, reverse_cc2 }, /* 2: Pin D 1-lane HBR2 (bias=0x3F/drvr=0x10) */
        { 2700u,           1u,       1u, 0x03u, sw_tc, 1u, reverse_cc2 }, /* 3: Pin D 1-lane HBR fallback */
        { 1620u,           1u,       1u, 0x03u, sw_tc, 1u, reverse_cc2 }, /* 4: Pin D 1-lane RBR fallback */
    };
    dp_u32 active_rate = lp.LinkRateMbps;
    dp_u8  active_lanes = lp.Lanes;
    BOOLEAN lt_ok = FALSE;
    dp_u32 got = 0u;
    dp_u32 rd_int = dpcd[14] & 0x7Fu;
    ULONG eq_wait_us = (rd_int > 0u && rd_int <= 4u) ? (rd_int * 4000u) : 4000u;
    dp_u32 diag_ci = 0xFu, diag_rate = 0u, diag_lanes = 0u;
    dp_u8  per_ci_lst0[4] = { 0xFFu, 0xFFu, 0xFFu, 0xFFu };
    dp_u8  per_ci_lst4[4] = { 0xFFu, 0xFFu, 0xFFu, 0xFFu };

    for (unsigned ci = 0u; ci < 5u && !lt_ok; ci++) {
        dp_u32  try_rate     = tries_cfg[ci].Rate;
        dp_u8   try_lanes    = tries_cfg[ci].Lanes;
        dp_u8   try_phylanes = tries_cfg[ci].PhyLanes;
        dp_u32  try_commode  = tries_cfg[ci].ComMode;
        dp_u32  try_tc       = tries_cfg[ci].TypecCtrl;
        dp_u32  try_prof     = tries_cfg[ci].TxProfile;
        BOOLEAN try_rev      = tries_cfg[ci].PhyRev;
        if (try_rate > max_r || try_lanes > max_l) continue;
        /* Verify link capacity covers requested video mode */
        dp_u64 req_kbps = (dp_u64)mode.PixelClockKhz * 24ULL;
        dp_u64 cap_kbps = (dp_u64)try_rate * 800ULL * (dp_u64)try_lanes;
        if (cap_kbps < req_kbps) continue;

        disable_branch_if_added(hw->Dispcc, DISPCC_DPTX0_PIXEL0_CBCR, &hw->PixelClkAdded);
        disable_branch_if_added(hw->Dispcc, DISPCC_DPTX0_LINK_INTF_CBCR, &hw->LinkIntfClkAdded);
        disable_branch_if_added(hw->Dispcc, DISPCC_DPTX0_LINK_CBCR, &hw->LinkClkAdded);

        dp_u32 cr = 0u, cmn = 0u, st = 0u;
        if (!qmp_dp_power_on_and_lock(hw, try_rate, try_phylanes, try_rev, 0x0Au,
                                      try_commode, try_tc, FALSE, try_prof, &cr, &cmn, &st)) {
            if (ci < 4u) per_ci_lst0[ci] = 0xEEu;
            continue;
        }

        dp_u32 vco_div_khz = (try_rate <= 1620u) ? 810000u : 1350000u;
        (void)rcg_set_parent(hw->Dispcc, DISPCC_DPTX0_LINK_RCGR, 1u, 1u);
        wr32(hw->Dispcc, DISPCC_DPTX0_LINK_DIV, 0u);
        BOOLEAN link_on = enable_branch(hw->Dispcc, DISPCC_DPTX0_LINK_CBCR, &hw->LinkClkAdded);
        (void)enable_branch(hw->Dispcc, DISPCC_DPTX0_LINK_INTF_CBCR, &hw->LinkIntfClkAdded);
        (void)rcg_set_pixel_mnd(hw->Dispcc, DISPCC_DPTX0_PIXEL0_RCGR, 2u, vco_div_khz, mode.PixelClockKhz);
        BOOLEAN pix_on = enable_branch(hw->Dispcc, DISPCC_DPTX0_PIXEL0_CBCR, &hw->PixelClkAdded);
        if (!link_on || !pix_on) continue;

        qmp_dp_tx_enable_tsync(hw, try_rate, try_phylanes, try_rev, 0x0Au);

        /* Reset MDSS_DP AUX FSM after QMP PHY relock so Link Training AUX reads/writes never stall */
        wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x12u);
        dp_delay_us(500u);
        wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x10u);
        wr32(hw->DpCtrl, REG_DP_TIMEOUT_COUNT, 0xFFFFu);
        wr32(hw->DpCtrl, REG_DP_AUX_LIMITS, 0xFFFFu);
        wr32(hw->DpCtrl, REG_DP_AUX_CTRL, 0x11u);

        wr32(hw->DpCtrl, REG_DP_TIMING_ENGINE_EN, 0x00u);
        wr32(hw->DpCtrl, REG_DP_BIST_ENABLE, 0x00u);
        wr32(hw->DpCtrl, REG_DP_TPG_MAIN_CONTROL, 0x00u);
        wr32(hw->DpCtrl, REG_DP_STATE_CTRL, 0x00u);
        wr32(hw->DpCtrl, REG_DP_MAINLINK_CTRL, 0x02u);
        dp_delay_us(1000u);
        wr32(hw->DpCtrl, REG_DP_MAINLINK_CTRL, 0x00u);
        wr32(hw->DpCtrl, REG_DP_LANE_MAPPING, 0xE4u);
        dp_u32 cfg = 0x01u | ((dp_u32)(try_lanes - 1u) << 4) | (1u << 8) | (caps.EnhancedFraming ? 0x40u : 0u);
        wr32(hw->DpCtrl, REG_DP_CONFIG_CTRL, cfg);
        wr32(hw->DpCtrl, REG_DP_MAINLINK_CTRL, 0x02000001u);
        dp_delay_us(1000u);

        dp_u8 bw_set[2] = { (dp_u8)(try_rate / 270u), (dp_u8)(try_lanes | (caps.EnhancedFraming ? 0x80u : 0u)) };
        dp_u8 coding_set[2] = { 0x00u, 0x01u };
        (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00100u, bw_set, 2u, FALSE, &got);
        (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00107u, coding_set, 2u, FALSE, &got);

        wr32(hw->DpCtrl, REG_DP_STATE_CTRL, 0x00u);
        KeStallExecutionProcessor(100u);
        wr32(hw->DpCtrl, REG_DP_STATE_CTRL, 0x01u);
        (void)poll_mask(hw->DpCtrl, REG_DP_MAINLINK_READY, 0x08u, 0x08u, 5000u, NULL);
        dp_u8 tp[5] = { 0x21u, 0x00u, 0x00u, 0x00u, 0x00u };
        (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00102u, tp, 1u + try_lanes, FALSE, &got);

        dp_u8 lst[6] = {0};
        BOOLEAN v_cr = FALSE, v_eq = FALSE;
        for (unsigned t = 0; t < 5u; t++) {
            dp_delay_us(1000u);
            if (!DpHwAuxTransfer(hw, TRUE, TRUE, 0x00202u, lst, 6u, FALSE, &got)) break;
            if (DpCheckCrDone(lst, try_lanes)) {
                dp_u8 vs[4], pe[4];
                DpExtractAdjustReq(lst, try_lanes, vs, pe);
                dp_u8 mvs = vs[0], mpe = pe[0];
                for (dp_u8 l = 1u; l < try_lanes; l++) {
                    if (vs[l] > mvs) mvs = vs[l];
                    if (pe[l] > mpe) mpe = pe[l];
                }
                qmp_dp_set_swing(hw, try_rate, mvs, mpe);
                for (dp_u8 l = 0; l < try_lanes; l++) {
                    tp[1u + l] = (dp_u8)(vs[l] | (pe[l] << 3) | (vs[l] == 3u ? 0x04u : 0u) | (pe[l] == 3u ? 0x20u : 0u));
                }
                v_cr = TRUE;
                break;
            }
            dp_u8 vs[4], pe[4];
            DpExtractAdjustReq(lst, try_lanes, vs, pe);
            dp_u8 mvs = vs[0], mpe = pe[0];
            for (dp_u8 l = 1u; l < try_lanes; l++) {
                if (vs[l] > mvs) mvs = vs[l];
                if (pe[l] > mpe) mpe = pe[l];
            }
            qmp_dp_set_swing(hw, try_rate, mvs, mpe);
            for (dp_u8 l = 0; l < try_lanes; l++) {
                tp[1u + l] = (dp_u8)(vs[l] | (pe[l] << 3) | (vs[l] == 3u ? 0x04u : 0u) | (pe[l] == 3u ? 0x20u : 0u));
            }
            (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00103u, tp + 1u, try_lanes, FALSE, &got);
        }
        if (v_cr) {
            rep->LtCrDone = 1u;
            dp_u32 eq_pat = caps.Tps3Supported ? 0x04u : 0x02u;
            dp_u8 dpcd_pat = caps.Tps3Supported ? 0x23u : 0x22u;
            wr32(hw->DpCtrl, REG_DP_STATE_CTRL, 0x00u);
            KeStallExecutionProcessor(100u);
            wr32(hw->DpCtrl, REG_DP_STATE_CTRL, eq_pat);
            (void)poll_mask(hw->DpCtrl, REG_DP_MAINLINK_READY, eq_pat << 3, eq_pat << 3, 5000u, NULL);
            tp[0] = dpcd_pat;
            (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00102u, tp, 1u + try_lanes, FALSE, &got);
            for (unsigned t = 0; t < 6u; t++) {
                dp_delay_us(eq_wait_us);
                if (!DpHwAuxTransfer(hw, TRUE, TRUE, 0x00202u, lst, 6u, FALSE, &got)) break;
                if (DpCheckEqDone(lst, try_lanes)) { v_eq = TRUE; break; }
                dp_u8 vs[4], pe[4];
                DpExtractAdjustReq(lst, try_lanes, vs, pe);
                dp_u8 mvs = vs[0], mpe = pe[0];
                for (dp_u8 l = 1u; l < try_lanes; l++) {
                    if (vs[l] > mvs) mvs = vs[l];
                    if (pe[l] > mpe) mpe = pe[l];
                }
                qmp_dp_set_swing(hw, try_rate, mvs, mpe);
                for (dp_u8 l = 0; l < try_lanes; l++) {
                    tp[1u + l] = (dp_u8)(vs[l] | (pe[l] << 3) | (vs[l] == 3u ? 0x04u : 0u) | (pe[l] == 3u ? 0x20u : 0u));
                }
                (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00103u, tp + 1u, try_lanes, FALSE, &got);
            }
        }
        if (ci < 4u) {
            per_ci_lst0[ci] = lst[0];
            per_ci_lst4[ci] = lst[4];
        }
        if (diag_ci == 0xFu) { diag_ci = ci; diag_rate = try_rate; diag_lanes = try_lanes; }
        dp_u8 pat_off = 0x00u;
        (void)DpHwAuxTransfer(hw, TRUE, FALSE, 0x00102u, &pat_off, 1u, FALSE, &got);

        if (v_cr && v_eq) {
            rep->LtEqDone = 1u;
            active_rate  = try_rate;
            active_lanes = try_lanes;
            lt_ok = TRUE;
        }
    }

    if (!lt_ok) {
        dp_hw_disable_internal(hw, i2c3, TRUE);
        rep->LinkRateMbps  = diag_rate;
        rep->ActiveLanes   = diag_lanes;
        rep->MainlinkReady = ((dp_u32)per_ci_lst0[3] << 24) | ((dp_u32)per_ci_lst0[2] << 16) |
                             ((dp_u32)per_ci_lst0[1] << 8) | per_ci_lst0[0];
        rep->IntrStatus2   = ((dp_u32)per_ci_lst4[3] << 24) | ((dp_u32)per_ci_lst4[2] << 16) |
                             ((dp_u32)per_ci_lst4[1] << 8) | per_ci_lst4[0];
        rep->Ok = 0u;
        return;
    }

    /* Compute final MSA / TU for the trained (active_rate, active_lanes) */
    dp_u64 req_kbps = (dp_u64)mode.PixelClockKhz * 24ULL;
    dp_u64 cap_kbps = (dp_u64)active_rate * 800ULL * (dp_u64)active_lanes;
    dp_u32 link_sym_khz = active_rate * 100u;
    dp_u32 nvid = 0x8000u;
    dp_u32 mvid = (dp_u32)(((dp_u64)mode.PixelClockKhz * (dp_u64)nvid + (link_sym_khz / 2u)) / link_sym_khz);
    dp_u32 vbd = (dp_u32)((64ULL * req_kbps + cap_kbps - 1ULL) / cap_kbps);
    if (vbd < 1u) vbd = 1u;
    if (vbd > 64u) vbd = 64u;
    dp_u32 dly = (dp_u32)((64u - vbd) + 1u);

    dp_u32 htot = (dp_u32)mode.HActive + mode.HBlank;
    dp_u32 vtot = (dp_u32)mode.VActive + mode.VBlank;
    dp_u32 hstart = (dp_u32)mode.HBlank - mode.HSyncOffset;
    dp_u32 vstart = (dp_u32)mode.VBlank - mode.VSyncOffset;

    wr32(hw->DpCtrl, REG_DP_STATE_CTRL, 0x00u);
    KeStallExecutionProcessor(100u);
    wr32(hw->DpCtrl, REG_DP_SW_MVID, mvid);
    wr32(hw->DpCtrl, REG_DP_SW_NVID, nvid);
    wr32(hw->DpCtrl, REG_DP_TOTAL_HOR_VER, (vtot << 16) | htot);
    wr32(hw->DpCtrl, REG_DP_START_HOR_VER, (vstart << 16) | hstart);
    wr32(hw->DpCtrl, REG_DP_HSYNC_VSYNC_POL,
         ((dp_u32)mode.VSyncWidth << 16) | mode.HSyncWidth |
         (mode.HSyncPositive ? 0u : (1u << 15)) | (mode.VSyncPositive ? 0u : (1u << 31)));
    wr32(hw->DpCtrl, REG_DP_ACTIVE_HOR_VER, ((dp_u32)mode.VActive << 16) | mode.HActive);
    wr32(hw->DpCtrl, REG_DP_MISC1_MISC0, 0x01u | (1u << 5)); /* sync clk, 8bpc RGB */
    wr32(hw->DpCtrl, REG_DP_TU, 63u);                        /* tu_size_minus1 */
    wr32(hw->DpCtrl, REG_DP_VALID_BOUNDARY, (dly << 16) | vbd);
    wr32(hw->DpCtrl, REG_DP_VALID_BOUNDARY_2, 0u);
    wr32(hw->DpCtrl, REG_DP_INTF_CONFIG, rd32(hw->DpCtrl, REG_DP_INTF_CONFIG) & ~0x10u); /* non-widebus -> DPU12 INTF_0 */

    /* Disable internal TPG/BIST/TimingEngine so MDSS_DP consumes live pixel stream from DPU12 INTF_0! */
    wr32(hw->DpCtrl, REG_DP_TPG_MAIN_CONTROL, 0x00u);
    wr32(hw->DpCtrl, REG_DP_BIST_ENABLE, 0x00u);
    wr32(hw->DpCtrl, REG_DP_TIMING_ENGINE_EN, 0x00u);
    wr32(hw->DpCtrl, REG_DP_INTR_STATUS2, 0x00000492u);
    wr32(hw->DpCtrl, REG_DP_STATE_CTRL, 0x80u); /* SEND_VIDEO */

    hw->DpActive        = TRUE;
    hw->VideoStreamMode = TRUE;
    hw->ActiveRateMbps  = active_rate;
    hw->ActiveLanes     = active_lanes;
    hw->ActiveCcOrient  = cc_orient;

    rep->VideoActive   = 1u;
    rep->LinkRateMbps  = active_rate;
    rep->ActiveLanes   = active_lanes;
    rep->MainlinkReady = rd32(hw->DpCtrl, REG_DP_MAINLINK_READY);
    rep->IntrStatus2   = rd32(hw->DpCtrl, REG_DP_INTR_STATUS2);
    rep->Ok            = 1u;
}

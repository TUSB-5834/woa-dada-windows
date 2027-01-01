/* SPDX-License-Identifier: GPL-3.0-or-later */
/* WCD939x@0e USB-SS SBU1/SBU2 DP AUX switch driver (I2C3: QUP1_SE3 0x00A8C000, GPIO 44/45).
 * Register layout & sequence verified against mainline wcd939x-usbss.c. */
#include "dp_wcd939x.h"

#define WCD_REG_PAGE_SEL                0x00u

#define WCD_USBSS_MG1_BIAS              0x025u
#define WCD_USBSS_MG2_BIAS              0x029u
#define WCD_USBSS_MG_BIAS_PCOMP_DYN     0x08u

#define WCD_USBSS_DISP_AUXP_THRESH      0x080u
#define WCD_USBSS_DISP_AUXP_OVPON_CM    0xE0u
#define WCD_USBSS_DISP_AUXP_CTL         0x081u
#define WCD_USBSS_DISP_AUXP_LK_MASK     0x07u

#define WCD_USBSS_SWITCH_ENABLE         0x403u
#define WCD_SW_EN_DEVICE                0x80u
#define WCD_SW_EN_DP_AUXP               0x40u
#define WCD_SW_EN_DP_AUXM               0x20u
#define WCD_SW_EN_DNL                   0x10u
#define WCD_SW_EN_DPR                   0x08u
#define WCD_SW_EN_SENSE                 0x04u
#define WCD_SW_EN_MIC                   0x02u
#define WCD_SW_EN_AGND                  0x01u

#define WCD_USBSS_SWITCH_SELECT0        0x404u
#define WCD_SW_SEL0_DP_AUXP_MG2         0x80u
#define WCD_SW_SEL0_DP_AUXM_MG2         0x40u
#define WCD_SW_SEL0_DNL_MASK            0x30u
#define WCD_SW_SEL0_DNL_DN              0x10u
#define WCD_SW_SEL0_DPR_MASK            0x0Cu
#define WCD_SW_SEL0_DPR_DP              0x04u
#define WCD_SW_SEL0_SENSE               0x02u
#define WCD_SW_SEL0_MIC                 0x01u

#define WCD_USBSS_SWITCH_SELECT1        0x405u
#define WCD_SW_SEL1_AGND                0x01u

#define WCD_USBSS_EQUALIZER1            0x415u
#define WCD_EQ1_EN                      0x80u

#define WCD_USBSS_USB_SS_CNTL           0x419u
#define WCD_CNTL_STANDBY_MASK           0x10u
#define WCD_CNTL_RCO_EN_MASK            0x08u
#define WCD_CNTL_MODE_MASK              0x07u
#define WCD_CNTL_MODE_USB               0x05u

#define WCD_USBSS_AUDIO_FSM_START       0x433u
#define WCD_FSM_TRIG                    0x01u

static BOOLEAN select_page(DP_I2C_BUS *bus, dp_u8 page) {
    return DpI2cWriteReg8(bus, WCD939X_I2C_ADDR, WCD_REG_PAGE_SEL, &page, 1u) == DP_I2C_OK;
}

BOOLEAN DpWcd939xReadReg(DP_I2C_BUS *bus, dp_u16 reg, dp_u8 *val) {
    dp_u8 page = (dp_u8)(reg >> 8);
    dp_u8 off  = (dp_u8)(reg & 0xFFu);
    if (!select_page(bus, page)) return FALSE;
    return DpI2cReadReg8(bus, WCD939X_I2C_ADDR, off, val, 1u) == DP_I2C_OK;
}

BOOLEAN DpWcd939xWriteReg(DP_I2C_BUS *bus, dp_u16 reg, dp_u8 val) {
    dp_u8 page = (dp_u8)(reg >> 8);
    dp_u8 off  = (dp_u8)(reg & 0xFFu);
    if (!select_page(bus, page)) return FALSE;
    return DpI2cWriteReg8(bus, WCD939X_I2C_ADDR, off, &val, 1u) == DP_I2C_OK;
}

BOOLEAN DpWcd939xUpdateBits(DP_I2C_BUS *bus, dp_u16 reg, dp_u8 mask, dp_u8 val) {
    dp_u8 cur = 0u;
    if (!DpWcd939xReadReg(bus, reg, &cur)) return FALSE;
    dp_u8 next = (dp_u8)((cur & ~mask) | (val & mask));
    return DpWcd939xWriteReg(bus, reg, next);
}

BOOLEAN DpWcd939xProbe(DP_I2C_BUS *bus, PUCHAR reset_gpio_base, DP_WCD939X_STATE *out) {
    if (!out) return FALSE;
    RtlZeroMemory(out, sizeof(*out));
    if (reset_gpio_base) {
        dp_u32 io = READ_REGISTER_ULONG((volatile ULONG *)(reset_gpio_base + 4u));
        out->ResetGpioHigh = (io & 1u) ? 1u : 0u;
    }

    dp_u8 v403 = 0u, v404 = 0u, v405 = 0u, v419 = 0u, v080 = 0u, v081 = 0u;
    if (!DpWcd939xReadReg(bus, WCD_USBSS_SWITCH_ENABLE, &v403)) return FALSE;
    if (!DpWcd939xReadReg(bus, WCD_USBSS_SWITCH_SELECT0, &v404)) return FALSE;
    (void)DpWcd939xReadReg(bus, WCD_USBSS_SWITCH_SELECT1, &v405);
    (void)DpWcd939xReadReg(bus, WCD_USBSS_USB_SS_CNTL, &v419);
    (void)DpWcd939xReadReg(bus, WCD_USBSS_DISP_AUXP_THRESH, &v080);
    (void)DpWcd939xReadReg(bus, WCD_USBSS_DISP_AUXP_CTL, &v081);

    out->Present           = 1u;
    out->SwEnable403       = v403;
    out->SwSelect404       = v404;
    out->SwSelect405       = v405;
    out->UsbSsCntl419      = v419;
    out->DispAuxpThresh080 = v080;
    out->DispAuxpCtl081    = v081;
    return TRUE;
}

BOOLEAN DpWcd939xSetAuxMode(DP_I2C_BUS *bus, BOOLEAN enable_dp, BOOLEAN reverse_cc2, BOOLEAN keep_usb) {
    /* Fast no-op path: if the switch matrix is already in the exact requested state AND
     * out of hardware standby (reg 0x419 bit 4 == 0, RCO_EN == 1, mode == USB),
     * avoid pulsing WCD_USBSS_AUDIO_FSM_START (keeps USB 2.0 D+/D- 100% glitch-free). */
    dp_u8 cur403 = 0u, cur404 = 0u, cur419 = 0u;
    dp_u8 want403 = WCD_SW_EN_DEVICE |
                    (keep_usb ? (WCD_SW_EN_DNL | WCD_SW_EN_DPR) : 0u) |
                    (enable_dp ? (WCD_SW_EN_DP_AUXP | WCD_SW_EN_DP_AUXM) : 0u);
    dp_u8 want404 = (keep_usb ? (WCD_SW_SEL0_DNL_DN | WCD_SW_SEL0_DPR_DP) : 0u) |
                    (enable_dp ? (reverse_cc2 ? WCD_SW_SEL0_DP_AUXP_MG2 : WCD_SW_SEL0_DP_AUXM_MG2) : 0u);
    if (DpWcd939xReadReg(bus, WCD_USBSS_SWITCH_ENABLE, &cur403) &&
        DpWcd939xReadReg(bus, WCD_USBSS_SWITCH_SELECT0, &cur404) &&
        DpWcd939xReadReg(bus, WCD_USBSS_USB_SS_CNTL, &cur419) &&
        cur403 == want403 && cur404 == want404 &&
        (cur419 & WCD_CNTL_STANDBY_MASK) == 0u &&
        (cur419 & WCD_CNTL_RCO_EN_MASK) != 0u &&
        (cur419 & WCD_CNTL_MODE_MASK) == WCD_CNTL_MODE_USB) {
        return TRUE;
    }

    /* Exit WCD939x hardware standby (reg 0x419 bit 4 = 0) if Android kexec left it in standby (0x1d).
     * Per wcd939x-i2c.c, wait 10ms after clearing STANDBY_STATE before configuring switches. */
    if ((cur419 & WCD_CNTL_STANDBY_MASK) != 0u) {
        (void)DpWcd939xUpdateBits(bus, WCD_USBSS_USB_SS_CNTL,
                                  WCD_CNTL_STANDBY_MASK | WCD_CNTL_RCO_EN_MASK | WCD_CNTL_MODE_MASK,
                                  WCD_CNTL_RCO_EN_MASK | WCD_CNTL_MODE_USB);
        for (unsigned ms = 0; ms < 10u; ms++) KeStallExecutionProcessor(1000u);
    }

    if (!DpWcd939xUpdateBits(bus, WCD_USBSS_SWITCH_ENABLE,
                             WCD_SW_EN_DP_AUXP | WCD_SW_EN_DP_AUXM |
                             WCD_SW_EN_SENSE | WCD_SW_EN_MIC | WCD_SW_EN_AGND |
                             (keep_usb ? 0u : (WCD_SW_EN_DNL | WCD_SW_EN_DPR)),
                             0u)) {
        return FALSE;
    }

    if (!DpWcd939xUpdateBits(bus, WCD_USBSS_SWITCH_SELECT0,
                             WCD_SW_SEL0_DP_AUXP_MG2 | WCD_SW_SEL0_DP_AUXM_MG2 |
                             WCD_SW_SEL0_SENSE | WCD_SW_SEL0_MIC,
                             0u)) {
        return FALSE;
    }

    (void)DpWcd939xUpdateBits(bus, WCD_USBSS_MG1_BIAS, WCD_USBSS_MG_BIAS_PCOMP_DYN, WCD_USBSS_MG_BIAS_PCOMP_DYN);
    (void)DpWcd939xUpdateBits(bus, WCD_USBSS_MG2_BIAS, WCD_USBSS_MG_BIAS_PCOMP_DYN, WCD_USBSS_MG_BIAS_PCOMP_DYN);
    (void)DpWcd939xUpdateBits(bus, WCD_USBSS_AUDIO_FSM_START, WCD_FSM_TRIG, WCD_FSM_TRIG);
    KeStallExecutionProcessor(50u);

    if (!DpWcd939xUpdateBits(bus, WCD_USBSS_USB_SS_CNTL, WCD_CNTL_MODE_MASK, WCD_CNTL_MODE_USB)) {
        return FALSE;
    }

    if (keep_usb) {
        (void)DpWcd939xUpdateBits(bus, WCD_USBSS_EQUALIZER1, 0xC0u, 0xC0u);
        (void)DpWcd939xUpdateBits(bus, WCD_USBSS_SWITCH_SELECT0,
                                  WCD_SW_SEL0_DNL_MASK | WCD_SW_SEL0_DPR_MASK,
                                  WCD_SW_SEL0_DNL_DN | WCD_SW_SEL0_DPR_DP);
        (void)DpWcd939xUpdateBits(bus, WCD_USBSS_SWITCH_ENABLE,
                                  WCD_SW_EN_DEVICE | WCD_SW_EN_DNL | WCD_SW_EN_DPR,
                                  WCD_SW_EN_DEVICE | WCD_SW_EN_DNL | WCD_SW_EN_DPR);
    }

    if (enable_dp) {
        /* Leakage canceller coefficient = 1 (matching Android Xiaomi 15 2-000e reg 0x81=0xC1, 0x80=0xE0) */
        if (!DpWcd939xUpdateBits(bus, WCD_USBSS_DISP_AUXP_CTL, WCD_USBSS_DISP_AUXP_LK_MASK, 1u)) return FALSE;
        if (!DpWcd939xUpdateBits(bus, WCD_USBSS_DISP_AUXP_THRESH, WCD_USBSS_DISP_AUXP_OVPON_CM, WCD_USBSS_DISP_AUXP_OVPON_CM)) return FALSE;

        /* Normal (CC1): AUXP->MG1 (0), AUXM->MG2 (1). Reverse (CC2): AUXP->MG2 (1), AUXM->MG1 (0). */
        dp_u8 aux_sel = reverse_cc2 ? WCD_SW_SEL0_DP_AUXP_MG2 : WCD_SW_SEL0_DP_AUXM_MG2;
        if (!DpWcd939xUpdateBits(bus, WCD_USBSS_SWITCH_SELECT0,
                                 WCD_SW_SEL0_DP_AUXP_MG2 | WCD_SW_SEL0_DP_AUXM_MG2,
                                 aux_sel)) {
            return FALSE;
        }
        if (!DpWcd939xUpdateBits(bus, WCD_USBSS_SWITCH_ENABLE,
                                 WCD_SW_EN_DEVICE | WCD_SW_EN_DP_AUXP | WCD_SW_EN_DP_AUXM,
                                 WCD_SW_EN_DEVICE | WCD_SW_EN_DP_AUXP | WCD_SW_EN_DP_AUXM)) {
            return FALSE;
        }
        KeStallExecutionProcessor(50u);
    }

    return TRUE;
}

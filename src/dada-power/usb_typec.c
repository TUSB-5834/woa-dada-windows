/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Phase 3 Type-C USB2/USB3 + Reversible CC Orientation + SMMU/QSCRATCH/eUSB2 Host support
 * for Xiaomi 15 (dada / SM8750-AB). */
#include "usb_typec.h"
#include "../platform/lock.h"

#define APPS_SMMU_PHYS          0x15000000ULL
#define APPS_SMMU_MAP_SIZE      0x00002000u
#define GCC_BASE_PHYS           0x00100000ULL
#define GCC_MAP_SIZE            0x00060000u
#define QMP_PHY_PHYS            0x088E8000ULL
#define QMP_PHY_MAP_SIZE        0x00003000u
#define QSCRATCH_PHYS           0x0A6F8800ULL
#define QSCRATCH_MAP_SIZE       0x00001000u

/* Apps SMMU global0 offsets */
#define SMMU_IDR0               0x0020u
#define SMMU_SMR(i)             (0x0800u + 4u * (i))
#define SMMU_S2CR(i)            (0x0C00u + 4u * (i))
#define SMMU_SMR_VALID          0x80000000u
#define SMMU_SID_UFS            0x0060u
#define SMMU_SID_USB_DWC3       0x0040u

/* GCC offsets on SM8750 (verified against Linux v6.18 gcc-sm8750.c) */
#define GCC_USB30_PRIM_GDSCR            0x00039004u
#define GCC_USB30_PRIM_MASTER_CBCR      0x00039018u
#define GCC_CFG_NOC_USB3_PRIM_AXI_CBCR  0x0003908Cu
#define GCC_USB3_PHY_GDSCR              0x0005001Cu
#define GDSCR_PWR_ON                    0x80000000u
#define CBCR_CLK_OFF                    0x80000000u

/* DWC3 QSCRATCH offsets */
#define QSCRATCH_HS_PHY_CTRL    0x0010u
#define QSCRATCH_SS_PHY_CTRL    0x0030u
#define UTMI_OTG_VBUS_VALID     (1u << 20)
#define SW_SESSVLD_SEL          (1u << 28)
#define LANE0_PWR_PRESENT       (1u << 24)

/* QMP USB3/DP Combo PHY DP_COM & PCS offsets (phy-qcom-qmp-dp-com-v3.h + live.dts L26074) */
#define QMP_DP_COM_PHY_MODE_CTRL    0x0000u
#define QMP_DP_COM_POWER_DOWN_CTRL  0x0008u
#define QMP_DP_COM_TYPEC_CTRL       0x0010u
#define QMP_DP_COM_RESET_OVRD_CTRL  0x001Cu
#define QMP_PCS_SW_RESET            0x1E00u
#define QMP_PCS_POWER_DOWN_CTRL     0x1E14u
#define QMP_PCS_START_CTRL          0x1E40u
#define QMP_PCS_STATUS1             0x1E44u

#define QMP_MODE_USB3               0x01u
#define QMP_SW_USB3PHY_RESET        (1u << 2)
#define QMP_SW_USB3PHY_RESET_MUX    (1u << 3)
#define QMP_SW_PORTSELECT_VAL       0x01u
#define QMP_SW_PORTSELECT_MUX       0x02u

/* SPMI eUSB2 repeater registers (SID 7 PPID 0x7fd) */
#define EUSB2_EN_CTL1               0x46u
#define EUSB2_RPTR_EN               0x80u
#define EUSB2_TUNE_BASE             0x50u
#define EUSB2_FORCE_EN_5            0xE8u
#define EUSB2_FORCE_VAL_5           0xEDu
#define EUSB2_CLK_19P2M_EN          0x40u

/* Stock Xiaomi 15 qcom,host-param-override-seq (live.dts L12433) */
static const dp_u8 kEusb2HostTune[12] = {
    0x00u, 0x0fu, 0x05u, 0x07u, 0x03u, 0x03u,
    0x00u, 0x03u, 0x02u, 0x03u, 0x01u, 0x02u
};

static PUCHAR map_mmio(ULONGLONG phys, SIZE_T bytes, BOOLEAN ro) {
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)phys;
    return (PUCHAR)MmMapIoSpaceEx(pa, bytes, (ro ? PAGE_READONLY : PAGE_READWRITE) | PAGE_NOCACHE);
}

static void unmap_mmio(PUCHAR *p, SIZE_T bytes) {
    if (*p) { MmUnmapIoSpace(*p, bytes); *p = NULL; }
}

static dp_u32 rd32(PUCHAR base, dp_u32 off) {
    return READ_REGISTER_ULONG((volatile ULONG *)(base + off));
}

static void wr32(PUCHAR base, dp_u32 off, dp_u32 val) {
    WRITE_REGISTER_ULONG((volatile ULONG *)(base + off), val);
    KeMemoryBarrier();
}

NTSTATUS DpTypecInit(DP_TYPEC_HW *hw, DP_SPMI_CTX *spmi, BOOLEAN spmi_ok) {
    RtlZeroMemory(hw, sizeof(*hw));
    hw->UsbSmmuSlot = MAXULONG;
    hw->Smmu     = map_mmio(APPS_SMMU_PHYS, APPS_SMMU_MAP_SIZE, FALSE);
    hw->Gcc      = map_mmio(GCC_BASE_PHYS, GCC_MAP_SIZE, TRUE);
    hw->Qmp      = map_mmio(QMP_PHY_PHYS, QMP_PHY_MAP_SIZE, FALSE);
    hw->Qscratch = map_mmio(QSCRATCH_PHYS, QSCRATCH_MAP_SIZE, FALSE);

    if (spmi_ok && spmi) {
        dp_u32 owner = MAXULONG;
        if (DpSpmiFindPpid(spmi, 0x7fdu, &hw->Eusb2Apid, &owner) && owner == 0u) {
            hw->Eusb2Found = TRUE;
        }
    }
    return STATUS_SUCCESS;
}

VOID DpTypecUninit(DP_TYPEC_HW *hw) {
    /* If we added a dynamic SMMU SMR slot for USB, leave it intact while USBXHCI is running!
     * Removing an active USBXHCI DMA SMR while xHCI is running would fault the host controller. */
    unmap_mmio(&hw->Qscratch, QSCRATCH_MAP_SIZE);
    unmap_mmio(&hw->Qmp, QMP_PHY_MAP_SIZE);
    unmap_mmio(&hw->Gcc, GCC_MAP_SIZE);
    unmap_mmio(&hw->Smmu, APPS_SMMU_MAP_SIZE);
}

static BOOLEAN smmu_match_sid(dp_u32 smr, dp_u32 sid) {
    return (smr & SMMU_SMR_VALID) != 0u &&
           (((smr ^ sid) & ~(smr >> 16) & 0x7fffu) == 0u);
}

static VOID ensure_usb_smmu(DP_TYPEC_HW *hw) {
    if (hw->UsbSmmuChecked || !hw->Smmu) return;

    PLATFORM_LOCK_GUARD guard = { 0 };
    if (!NT_SUCCESS(PlatformLockAcquire(&guard, TRUE))) return;
    hw->UsbSmmuChecked = TRUE;

    dp_u32 idr0 = rd32(hw->Smmu, SMMU_IDR0);
    dp_u32 count = idr0 & 0xffu;
    if (idr0 == MAXULONG || count == 0u) goto done;
    if (count > 128u) count = 128u;

    dp_u32 ufs_slot = MAXULONG, ufs_s2cr = 0u;
    dp_u32 usb_slot = MAXULONG, free_slot = MAXULONG;

    for (dp_u32 s = 0u; s < count; s++) {
        dp_u32 smr = rd32(hw->Smmu, SMMU_SMR(s));
        if (smr == MAXULONG) goto done;
        if ((smr & SMMU_SMR_VALID) == 0u) {
            if (free_slot == MAXULONG) free_slot = s;
            continue;
        }
        if (smmu_match_sid(smr, SMMU_SID_UFS) && ufs_slot == MAXULONG) {
            ufs_slot = s;
            ufs_s2cr = rd32(hw->Smmu, SMMU_S2CR(s));
        }
        if (smmu_match_sid(smr, SMMU_SID_USB_DWC3) && usb_slot == MAXULONG) {
            usb_slot = s;
        }
    }

    if (usb_slot != MAXULONG) {
        hw->UsbSmmuSlot = usb_slot;
        hw->UsbSmmuSmr  = rd32(hw->Smmu, SMMU_SMR(usb_slot));
        hw->UsbSmmuS2cr = rd32(hw->Smmu, SMMU_S2CR(usb_slot));
        goto done;
    }

    /* DWC3 SID 0x40 missing from SMMU: program safe bypass matching UFS 0x60! */
    if (ufs_slot != MAXULONG && free_slot != MAXULONG && ufs_s2cr != MAXULONG) {
        dp_u32 wanted = SMMU_SMR_VALID | SMMU_SID_USB_DWC3;
        if ((rd32(hw->Smmu, SMMU_SMR(free_slot)) & SMMU_SMR_VALID) == 0u) {
            wr32(hw->Smmu, SMMU_S2CR(free_slot), ufs_s2cr);
            wr32(hw->Smmu, SMMU_SMR(free_slot), wanted);
            if (rd32(hw->Smmu, SMMU_SMR(free_slot)) == wanted &&
                rd32(hw->Smmu, SMMU_S2CR(free_slot)) == ufs_s2cr) {
                hw->UsbSmmuSlot = free_slot;
                hw->UsbSmmuSmr  = wanted;
                hw->UsbSmmuS2cr = ufs_s2cr;
                hw->UsbSmmuAdded = TRUE;
            } else {
                wr32(hw->Smmu, SMMU_SMR(free_slot), 0u);
            }
        }
    }
done:
    PlatformLockRelease(&guard);
}

static VOID set_eusb2_mode(DP_TYPEC_HW *hw, BOOLEAN enable_host) {
    if (!hw->Eusb2Found) return;

    dp_u8 en46 = 0u, e8 = 0u, ed = 0u, t1 = 0u;
    (void)DpSpmiReadReg(hw->Eusb2Apid, EUSB2_EN_CTL1, &en46);
    (void)DpSpmiReadReg(hw->Eusb2Apid, EUSB2_FORCE_EN_5, &e8);
    (void)DpSpmiReadReg(hw->Eusb2Apid, EUSB2_FORCE_VAL_5, &ed);
    (void)DpSpmiReadReg(hw->Eusb2Apid, EUSB2_TUNE_BASE + 1u, &t1);

    if (enable_host) {
        if (!hw->Eusb2HostApplied || (en46 & EUSB2_RPTR_EN) == 0u ||
            e8 != EUSB2_CLK_19P2M_EN || ed != EUSB2_CLK_19P2M_EN || t1 != kEusb2HostTune[1]) {
            (void)DpSpmiWriteReg(hw->Eusb2Apid, EUSB2_EN_CTL1, EUSB2_RPTR_EN);
            for (dp_u8 i = 0u; i < 12u; i++) {
                (void)DpSpmiWriteReg(hw->Eusb2Apid, (dp_u8)(EUSB2_TUNE_BASE + i), kEusb2HostTune[i]);
            }
            (void)DpSpmiWriteReg(hw->Eusb2Apid, EUSB2_FORCE_EN_5, EUSB2_CLK_19P2M_EN);
            (void)DpSpmiWriteReg(hw->Eusb2Apid, EUSB2_FORCE_VAL_5, EUSB2_CLK_19P2M_EN);
            (void)DpSpmiReadReg(hw->Eusb2Apid, EUSB2_FORCE_EN_5, &e8);
            (void)DpSpmiReadReg(hw->Eusb2Apid, EUSB2_FORCE_VAL_5, &ed);
            hw->Eusb2HostApplied = TRUE;
        }
    } else {
        /* Isolate DWC3 Host 15k D+/D- pull-downs & USB2 Port Reset SE0 bursts while pure charger attached */
        if (hw->Eusb2HostApplied || (en46 & EUSB2_RPTR_EN) != 0u) {
            (void)DpSpmiWriteReg(hw->Eusb2Apid, EUSB2_EN_CTL1, 0x00u);
            hw->Eusb2HostApplied = FALSE;
        }
    }
    hw->Eusb2ForceEnE8 = e8;
    hw->Eusb2ForceValED = ed;
}

static VOID apply_qmp_orientation(DP_TYPEC_HW *hw, dp_u32 orient) {
    if (!hw->Qmp || (orient != 1u && orient != 2u)) return;
    dp_u32 target_ctrl = (orient == 2u) ? (QMP_SW_PORTSELECT_MUX | QMP_SW_PORTSELECT_VAL)
                                        : QMP_SW_PORTSELECT_MUX;
    dp_u32 cur_ctrl = rd32(hw->Qmp, QMP_DP_COM_TYPEC_CTRL);
    dp_u32 cur_mode = rd32(hw->Qmp, QMP_DP_COM_PHY_MODE_CTRL);

    if ((cur_ctrl & 0x03u) == target_ctrl && (cur_mode & QMP_MODE_USB3) != 0u && hw->ActiveOrient == orient) {
        return;
    }

    /* Follow phy-qcom-qmp-combo.c orientation switch sequence safely:
     * hold USB3 PCS reset via RESET_OVRD_CTRL (0x1C), flip TYPEC_CTRL (0x10), ensure USB3_MODE, release reset. */
    dp_u32 ovrd = rd32(hw->Qmp, QMP_DP_COM_RESET_OVRD_CTRL) & 0xFFu;
    wr32(hw->Qmp, QMP_DP_COM_RESET_OVRD_CTRL, ovrd | QMP_SW_USB3PHY_RESET_MUX | QMP_SW_USB3PHY_RESET);
    wr32(hw->Qmp, QMP_DP_COM_POWER_DOWN_CTRL, 0x01u);
    wr32(hw->Qmp, QMP_DP_COM_TYPEC_CTRL, ((cur_ctrl & 0xFFu) & ~0x03u) | target_ctrl);
    if ((cur_mode & QMP_MODE_USB3) == 0u) {
        wr32(hw->Qmp, QMP_DP_COM_PHY_MODE_CTRL, (cur_mode & 0xFFu) | QMP_MODE_USB3);
    }
    KeStallExecutionProcessor(50u);
    wr32(hw->Qmp, QMP_DP_COM_RESET_OVRD_CTRL, ovrd & ~(QMP_SW_USB3PHY_RESET_MUX | QMP_SW_USB3PHY_RESET));
    /* Ensure PCS is un-reset and started if already initialized by UEFI/ACPI */
    if (rd32(hw->Qmp, QMP_PCS_POWER_DOWN_CTRL) != 0u) {
        wr32(hw->Qmp, QMP_PCS_SW_RESET, 0x00u);
        wr32(hw->Qmp, QMP_PCS_START_CTRL, 0x03u);
    }

    hw->ActiveOrient = orient;
    hw->OrientSwitchCount++;
}

VOID DpTypecSyncAndSample(
    DP_TYPEC_HW *hw,
    PUCHAR dwc3,
    dp_u32 desired_orient,
    BOOLEAN enable_eusb2_host,
    BOOLEAN touch_usb_mmio,
    DADA_POWER_STATUS_REP *rep
) {
    ensure_usb_smmu(hw);
    rep->UsbSmmuSlot  = hw->UsbSmmuSlot;
    rep->UsbSmmuSmr   = hw->UsbSmmuSmr;
    rep->UsbSmmuS2cr  = hw->UsbSmmuS2cr;
    rep->UsbSmmuAdded = hw->UsbSmmuAdded ? 1u : 0u;

    /* ALWAYS check GCC USB30_PRIM_GDSCR PWR_ON (bit 31) BEFORE touching DWC3/QSCRATCH/QMP MMIO!
     * Reading DWC3/QSCRATCH while USBXHCI has power-collapsed/D3-suspended USB30_PRIM triggers
     * an SM8750 NOC external abort -> silent hard reboot! */
    BOOLEAN usb30_pwr_on = FALSE;
    if (hw->Gcc) {
        rep->GccUsb30Gdscr   = rd32(hw->Gcc, GCC_USB30_PRIM_GDSCR);
        rep->GccUsb3PhyGdscr = rd32(hw->Gcc, GCC_USB3_PHY_GDSCR);
        dp_u32 m_cbcr = rd32(hw->Gcc, GCC_USB30_PRIM_MASTER_CBCR);
        dp_u32 a_cbcr = rd32(hw->Gcc, GCC_CFG_NOC_USB3_PRIM_AXI_CBCR);
        usb30_pwr_on = ((rep->GccUsb30Gdscr & GDSCR_PWR_ON) != 0u) &&
                       ((m_cbcr & CBCR_CLK_OFF) == 0u) &&
                       ((a_cbcr & CBCR_CLK_OFF) == 0u);
    }

    /* SPMI eUSB2 repeater lives on always-on PMIC: safe to isolate/enable regardless of USB30 GDSC */
    set_eusb2_mode(hw, enable_eusb2_host);
    rep->Eusb2HostApplied = hw->Eusb2HostApplied ? 1u : 0u;
    rep->Eusb2ForceEnE8   = hw->Eusb2ForceEnE8;
    rep->Eusb2ForceValED  = hw->Eusb2ForceValED;

    /* Only touch DWC3/QSCRATCH/QMP MMIO when an actual USB Host/OTG/Hub device is active AND USB30 GDSC is ON!
     * Never poll DWC3/QSCRATCH while idle/unplugged or on a wall charger so Modern Standby / D3 can never NOC-abort. */
    if (!touch_usb_mmio || !usb30_pwr_on) {
        if (desired_orient == 0u) {
            hw->ActiveOrient = 0u;
        }
        rep->QmpAccessible     = 0u;
        rep->ActiveOrient      = hw->ActiveOrient;
        rep->OrientSwitchCount = hw->OrientSwitchCount;
        return;
    }

    BOOLEAN dwc3_is_host = FALSE;
    if (dwc3) {
        dp_u32 gctl = rd32(dwc3, 0xC110u);
        dwc3_is_host = ((gctl >> 12) & 0x3u) == 1u;
        rep->XhciPortSc1 = rd32(dwc3, 0x0420u);
        rep->XhciPortSc2 = rd32(dwc3, 0x0430u);
    }

    if (dwc3_is_host && hw->Qscratch) {
        /* In Host mode, clear UEFI peripheral VBUS session-valid override in QSCRATCH */
        dp_u32 hs = rd32(hw->Qscratch, QSCRATCH_HS_PHY_CTRL);
        if (hs & (UTMI_OTG_VBUS_VALID | SW_SESSVLD_SEL)) {
            wr32(hw->Qscratch, QSCRATCH_HS_PHY_CTRL, hs & ~(UTMI_OTG_VBUS_VALID | SW_SESSVLD_SEL));
        }
        dp_u32 ss = rd32(hw->Qscratch, QSCRATCH_SS_PHY_CTRL);
        if (ss & LANE0_PWR_PRESENT) {
            wr32(hw->Qscratch, QSCRATCH_SS_PHY_CTRL, ss & ~LANE0_PWR_PRESENT);
        }
    }

    if (hw->Qscratch) {
        rep->QscratchHsPhyCtrl = rd32(hw->Qscratch, QSCRATCH_HS_PHY_CTRL);
        rep->QscratchSsPhyCtrl = rd32(hw->Qscratch, QSCRATCH_SS_PHY_CTRL);
    }

    /* Only access QMP PHY MMIO when USB30 GDSC is PWR_ON (bit 31) and xHCI USB3 port power is ON (bit 9) */
    BOOLEAN qmp_on = hw->Qmp != NULL && usb30_pwr_on && ((rep->XhciPortSc2 & 0x00000200u) != 0u);
    rep->QmpAccessible = qmp_on ? 1u : 0u;

    if (qmp_on) {
        if (desired_orient == 1u || desired_orient == 2u) {
            apply_qmp_orientation(hw, desired_orient);
        }
        rep->QmpModeCtrl00  = rd32(hw->Qmp, QMP_DP_COM_PHY_MODE_CTRL);
        rep->QmpResetOvrd10 = rd32(hw->Qmp, QMP_DP_COM_RESET_OVRD_CTRL);
        rep->QmpTypecCtrl1C = rd32(hw->Qmp, QMP_DP_COM_TYPEC_CTRL);
        rep->QmpPcsStatus   = rd32(hw->Qmp, QMP_PCS_STATUS1);
    }

    rep->ActiveOrient = hw->ActiveOrient;
    rep->OrientSwitchCount = hw->OrientSwitchCount;
}

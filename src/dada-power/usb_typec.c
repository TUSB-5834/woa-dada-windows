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
#define GCC_USB3_PRIM_PHY_AUX_CBCR      0x00039064u
#define GCC_USB3_PRIM_PHY_COM_AUX_CBCR  0x00039068u
#define GCC_USB3_PRIM_PHY_PIPE_CBCR     0x0003906Cu
#define GCC_CFG_NOC_USB3_PRIM_AXI_CBCR  0x0003908Cu
#define GCC_USB3_PHY_GDSCR              0x00050018u
#define GDSCR_PWR_ON                    0x80000000u
#define CBCR_CLK_EN                     0x00000001u
#define CBCR_CLK_OFF                    0x80000000u

/* TCSR reference clocks (dada-live.dtb clock-controller@f204008) */
#define TCSR_USB2_CLKREF_PHYS           0x0F206000ULL /* reg at +0x08 */
#define TCSR_USB3_CLKREF_PHYS           0x0F207000ULL /* reg at +0x08 */

/* DWC3 QSCRATCH offsets */
#define QSCRATCH_GENERAL_CFG    0x0008u
#define QSCRATCH_HS_PHY_CTRL    0x0010u
#define QSCRATCH_SS_PHY_CTRL    0x0030u
#define PIPE_UTMI_CLK_SEL       (1u << 0)
#define PIPE3_PHYSTATUS_SW      (1u << 3)
#define PIPE_UTMI_CLK_DIS       (1u << 8)
#define UTMI_OTG_VBUS_VALID     (1u << 20)
#define SW_SESSVLD_SEL          (1u << 28)
#define LANE0_PWR_PRESENT       (1u << 24)

/* QMP USB3/DP Combo PHY DP_COM & v8 PCS offsets (phy-qcom-qmp-pcs-v8.h + live.dts) */
#define QMP_DP_COM_PHY_MODE_CTRL    0x0000u
#define QMP_DP_COM_SW_RESET         0x0004u
#define QMP_DP_COM_POWER_DOWN_CTRL  0x0008u
#define QMP_DP_COM_SWI_CTRL         0x000Cu
#define QMP_DP_COM_TYPEC_CTRL       0x0010u
#define QMP_DP_COM_RESET_OVRD_CTRL  0x001Cu
#define QMP_PCS_SW_RESET            0x1E00u
#define QMP_PCS_STATUS1             0x1E14u
#define QMP_PCS_POWER_DOWN_CTRL     0x1E40u
#define QMP_PCS_START_CTRL          0x1E44u
#define QMP_PCS_PHYSTATUS           (1u << 6)

/* M31 eUSB2 PHY @ 0x088E3000 */
#define M31_PHY_PHYS                0x088E3000ULL
#define M31_UTMI_CTRL0              0x03Cu
#define M31_UTMI_CTRL5              0x050u
#define M31_HS_PHY_CTRL_COMMON0     0x054u
#define M31_HS_PHY_CTRL2            0x064u
#define M31_CFG0                    0x094u
#define M31_FSEL_SEL                0x0B8u
#define M31_CFG1                    0x154u
#define M31_XCFGI_7_0               0x15Cu
#define M31_XCFGI_31_24             0x168u
#define M31_XCFGI_39_32             0x16Cu
#define M31_XCFGI_71_64             0x17Cu
#define M31_XCFGI_159_152           0x1A8u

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
    hw->Gcc      = map_mmio(GCC_BASE_PHYS, GCC_MAP_SIZE, FALSE);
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

/* Factory Xiaomi 15 (dada / SM8750) QMP v8 USB3 init sequence (dada-live.dtb ssphy@88e8000) */
typedef struct { dp_u16 off; dp_u8 val; } QMP_REG_INIT;

static const QMP_REG_INIT kSm8750QmpUsb3InitSeq[] = {
    /* SERDES (0x1000) */
    {0x1000u,0xc0u},{0x1004u,0x01u},{0x1010u,0x02u},{0x1014u,0x16u},{0x1018u,0x36u},{0x101cu,0x04u},
    {0x1020u,0x16u},{0x1024u,0x41u},{0x1028u,0x41u},{0x102cu,0x00u},{0x1030u,0x55u},{0x1034u,0x75u},
    {0x1038u,0x01u},{0x103cu,0x01u},{0x1048u,0x25u},{0x104cu,0x02u},{0x1050u,0x5cu},{0x1054u,0x0fu},
    {0x1058u,0x5cu},{0x105cu,0x0fu},{0x1060u,0xc0u},{0x1064u,0x01u},{0x1070u,0x02u},{0x1074u,0x16u},
    {0x1078u,0x36u},{0x1080u,0x08u},{0x1084u,0x1au},{0x1088u,0x41u},{0x108cu,0x00u},{0x1090u,0x55u},
    {0x1094u,0x75u},{0x1098u,0x01u},{0x10a8u,0x25u},{0x10acu,0x02u},{0x10bcu,0x0au},{0x10c0u,0x01u},
    {0x10ccu,0x62u},{0x10d0u,0x02u},{0x10e8u,0x0cu},{0x1110u,0x1au},{0x1124u,0x14u},{0x1140u,0x04u},
    {0x1170u,0x20u},{0x1174u,0x16u},{0x11a4u,0xb6u},{0x11a8u,0x4au},{0x11acu,0x36u},{0x11b4u,0x0cu},
    /* TXA (0x1400) */
    {0x1434u,0x00u},{0x1438u,0x00u},{0x143cu,0x1fu},{0x1440u,0x09u},{0x1484u,0xf5u},{0x148cu,0x11u},
    {0x1490u,0x31u},{0x1494u,0x5fu},{0x14a4u,0x12u},{0x14e4u,0x21u},
    /* RXA (0x1600) */
    {0x1608u,0x0au},{0x1614u,0x06u},{0x1630u,0x2fu},{0x1634u,0x7fu},{0x163cu,0xffu},{0x1640u,0x0fu},
    {0x1644u,0x99u},{0x164cu,0x08u},{0x1650u,0x08u},{0x1654u,0x00u},{0x1658u,0x0au},{0x1660u,0x20u},
    {0x16d4u,0x54u},{0x16d8u,0x0fu},{0x16dcu,0x13u},{0x16ecu,0x0eu},{0x16f0u,0x4au},{0x16f4u,0x0au},
    {0x16f8u,0x07u},{0x16fcu,0x00u},{0x1710u,0x27u},{0x1718u,0x0cu},{0x171cu,0x04u},{0x1724u,0x0eu},
    {0x175cu,0x3fu},{0x1760u,0xbfu},{0x1764u,0xffu},{0x1768u,0xdfu},{0x176cu,0xedu},{0x1770u,0x19u},
    {0x1774u,0x09u},{0x1778u,0x91u},{0x177cu,0xb7u},{0x1780u,0xaau},{0x17a0u,0x04u},{0x17a4u,0x38u},
    {0x17a8u,0x0cu},{0x17b0u,0x10u},{0x17e4u,0x14u},{0x17f8u,0x08u},
    /* TXB (0x1800) */
    {0x1834u,0x00u},{0x1838u,0x00u},{0x183cu,0x1fu},{0x1840u,0x09u},{0x1884u,0xf5u},{0x188cu,0x11u},
    {0x1890u,0x31u},{0x1894u,0x5fu},{0x18a4u,0x12u},{0x18e4u,0x05u},
    /* RXB (0x1A00) */
    {0x1a08u,0x0au},{0x1a14u,0x06u},{0x1a30u,0x2fu},{0x1a34u,0x7fu},{0x1a3cu,0xffu},{0x1a40u,0x0fu},
    {0x1a44u,0x99u},{0x1a4cu,0x08u},{0x1a50u,0x08u},{0x1a54u,0x00u},{0x1a58u,0x0au},{0x1a60u,0x20u},
    {0x1ad4u,0x54u},{0x1ad8u,0x0fu},{0x1adcu,0x13u},{0x1aecu,0x0eu},{0x1af0u,0x4au},{0x1af4u,0x0au},
    {0x1af8u,0x07u},{0x1afcu,0x00u},{0x1b10u,0x27u},{0x1b18u,0x0cu},{0x1b1cu,0x04u},{0x1b24u,0x0eu},
    {0x1b5cu,0x3fu},{0x1b60u,0xbfu},{0x1b64u,0xffu},{0x1b68u,0xdfu},{0x1b6cu,0xedu},{0x1b70u,0x19u},
    {0x1b74u,0x09u},{0x1b78u,0x91u},{0x1b7cu,0xb7u},{0x1b80u,0xaau},{0x1ba0u,0x04u},{0x1ba4u,0x38u},
    {0x1ba8u,0x0cu},{0x1bb0u,0x10u},{0x1be4u,0x14u},{0x1bf8u,0x08u},
    /* PCS (0x1E00) + Host eye tuning + PCS_USB (0x2100) */
    {0x1ec4u,0xc4u},{0x1ec8u,0x89u},{0x1eccu,0x20u},{0x1ed8u,0x13u},{0x1edcu,0x21u},{0x1f38u,0x1fu},
    {0x1f6cu,0x17u},{0x1f88u,0x55u},{0x1f90u,0xe7u},{0x1f94u,0x03u},{0x1fb0u,0x0au},{0x1fc0u,0x88u},
    {0x1fc4u,0x13u},{0x1fd0u,0x0cu},{0x1fdcu,0x4bu},{0x1fecu,0x10u},
    {0x2118u,0xf8u},{0x213cu,0x07u},{0x2140u,0x40u},{0x2144u,0x00u},
};

static VOID enable_gcc_cbcr(PUCHAR gcc, dp_u32 off) {
    if (!gcc) return;
    PLATFORM_LOCK_GUARD guard = { 0 };
    if (!NT_SUCCESS(PlatformLockAcquire(&guard, TRUE))) return;
    dp_u32 v = rd32(gcc, off);
    if ((v & CBCR_CLK_EN) == 0u) {
        wr32(gcc, off, v | CBCR_CLK_EN);
    }
    for (unsigned i = 0; i < 200u; i++) {
        if ((rd32(gcc, off) & CBCR_CLK_OFF) == 0u) break;
        KeStallExecutionProcessor(10u);
    }
    PlatformLockRelease(&guard);
}

static VOID enable_tcsr_refclk(ULONGLONG page_phys) {
    PUCHAR p = map_mmio(page_phys, 0x1000u, FALSE);
    if (!p) return;
    dp_u32 v = rd32(p, 0x08u);
    if ((v & 1u) == 0u) {
        wr32(p, 0x08u, v | 1u);
    }
    unmap_mmio(&p, 0x1000u);
}

static VOID m31_update(PUCHAR m31, dp_u32 off, dp_u32 mask, dp_u32 val) {
    dp_u32 cur = rd32(m31, off);
    wr32(m31, off, (cur & ~mask) | (val & mask));
}

/* Re-establish M31 eUSB2 PHY <-> PMIC eUSB2 repeater RAP link in Host mode (after AuxiliaryOS kexec). */
static VOID resync_m31_eusb2_host(DP_TYPEC_HW *hw) {
    if (!hw || hw->M31HostResynced) return;
    enable_tcsr_refclk(TCSR_USB2_CLKREF_PHYS);

    /* Pulse PMIC eUSB2 repeater into a clean Host state BEFORE M31 UTMI_POR release */
    if (hw->Eusb2Found) {
        (void)DpSpmiWriteReg(hw->Eusb2Apid, EUSB2_EN_CTL1, 0x00u);
        KeStallExecutionProcessor(500u);
        (void)DpSpmiWriteReg(hw->Eusb2Apid, EUSB2_EN_CTL1, EUSB2_RPTR_EN);
        for (dp_u8 i = 0u; i < 12u; i++) {
            (void)DpSpmiWriteReg(hw->Eusb2Apid, (dp_u8)(EUSB2_TUNE_BASE + i), kEusb2HostTune[i]);
        }
        (void)DpSpmiWriteReg(hw->Eusb2Apid, EUSB2_FORCE_EN_5, EUSB2_CLK_19P2M_EN);
        (void)DpSpmiWriteReg(hw->Eusb2Apid, EUSB2_FORCE_VAL_5, EUSB2_CLK_19P2M_EN);
        hw->Eusb2HostApplied = TRUE;
    }

    PUCHAR m31 = map_mmio(M31_PHY_PHYS, 0x1000u, FALSE);
    if (m31) {
        /* Exact phy-msm-m31-eusb2.c (Xiaomi 15 Android kernel) setup -> fsel=6 -> override -> reset sequence */
        m31_update(m31, M31_CFG0, 0x02u, 0x02u);                 /* UTMI_OVERRIDE = 1 */
        m31_update(m31, M31_UTMI_CTRL5, 0x02u, 0x02u);           /* UTMI_POR = 1 */
        m31_update(m31, M31_CFG1, 0x01u, 0x01u);                 /* USB_PHY_CFG1_PLL_EN = 1! */
        m31_update(m31, M31_FSEL_SEL, 0x01u, 0x01u);             /* FSEL_SELECT = 1 */
        m31_update(m31, M31_HS_PHY_CTRL_COMMON0, 0x71u, 0x61u);  /* PHY_ENABLE=1, FSEL=6 */
        m31_update(m31, M31_XCFGI_159_152, 0x80u, 0x80u);        /* SE0_TIMEOUT = 1 */
        m31_update(m31, M31_XCFGI_39_32, 0x0Cu, 0x00u);          /* HSTX_PREEMPHASIS = 0 */
        m31_update(m31, M31_XCFGI_71_64, 0x0Fu, 0x07u);          /* HSTX_SWING = 7 */
        m31_update(m31, M31_XCFGI_31_24, 0x07u, 0x00u);          /* HSTX_SLEW = 0 */
        m31_update(m31, M31_XCFGI_7_0, 0x03u, 0x00u);            /* PLL_LOCK_TIME = 0 */
        KeStallExecutionProcessor(100u);
        m31_update(m31, M31_HS_PHY_CTRL2, 0x0Cu, 0x0Cu);         /* SUSPEND_N_SEL=1, SUSPEND_N=1 */
        m31_update(m31, M31_UTMI_CTRL0, 0x01u, 0x01u);           /* UTMI_SLEEP = 1 */
        m31_update(m31, M31_HS_PHY_CTRL_COMMON0, 0x06u, 0x02u);  /* SIDDQ_SEL=1, SIDDQ=0 */
        m31_update(m31, M31_UTMI_CTRL5, 0x02u, 0x00u);           /* UTMI_POR = 0 -> triggers RAP sync */
        m31_update(m31, M31_HS_PHY_CTRL2, 0x08u, 0x00u);         /* SUSPEND_N_SEL = 0 */
        m31_update(m31, M31_CFG0, 0x02u, 0x00u);                 /* UTMI_OVERRIDE = 0 */
        unmap_mmio(&m31, 0x1000u);
        hw->M31HostResynced = TRUE;
    }
}

/* Bring up SM8750 QMP v8 USB3 PHY and clear AuxiliaryOS kexec UTMI-as-PIPE fallback when needed. */
static VOID ensure_qmp_usb3_and_pipe(DP_TYPEC_HW *hw, dp_u32 orient) {
    if (!hw || !hw->Qmp || !hw->Qscratch) return;

    dp_u32 pcs_pd   = rd32(hw->Qmp, QMP_PCS_POWER_DOWN_CTRL) & 0xFFu;
    dp_u32 pcs_rst  = rd32(hw->Qmp, QMP_PCS_SW_RESET) & 0xFFu;
    dp_u32 gen_cfg  = rd32(hw->Qscratch, QSCRATCH_GENERAL_CFG);
    BOOLEAN need_qmp  = ((pcs_pd & 0x01u) == 0u) || ((pcs_rst & 0x01u) != 0u);
    BOOLEAN need_pipe = ((gen_cfg & (PIPE_UTMI_CLK_SEL | PIPE3_PHYSTATUS_SW)) != 0u);
    if (!need_qmp && !need_pipe) return;

    enable_tcsr_refclk(TCSR_USB3_CLKREF_PHYS);
    enable_gcc_cbcr(hw->Gcc, GCC_USB3_PRIM_PHY_AUX_CBCR);
    enable_gcc_cbcr(hw->Gcc, GCC_USB3_PRIM_PHY_COM_AUX_CBCR);

    if (need_qmp) {
        dp_u32 target_ctrl = (orient == 2u) ? (QMP_SW_PORTSELECT_MUX | QMP_SW_PORTSELECT_VAL)
                                            : QMP_SW_PORTSELECT_MUX;
        wr32(hw->Qmp, QMP_DP_COM_POWER_DOWN_CTRL, 0x01u);
        dp_u32 cur_mode = rd32(hw->Qmp, QMP_DP_COM_PHY_MODE_CTRL) & 0xFFu;
        wr32(hw->Qmp, QMP_DP_COM_PHY_MODE_CTRL, cur_mode | QMP_MODE_USB3);
        wr32(hw->Qmp, QMP_DP_COM_TYPEC_CTRL, target_ctrl);
        dp_u32 ovrd = rd32(hw->Qmp, QMP_DP_COM_RESET_OVRD_CTRL) & 0xFFu;
        wr32(hw->Qmp, QMP_DP_COM_RESET_OVRD_CTRL, ovrd & ~(QMP_SW_USB3PHY_RESET_MUX | QMP_SW_USB3PHY_RESET));
        wr32(hw->Qmp, QMP_DP_COM_SWI_CTRL, rd32(hw->Qmp, QMP_DP_COM_SWI_CTRL) & ~0x03u);
        wr32(hw->Qmp, QMP_DP_COM_SW_RESET, rd32(hw->Qmp, QMP_DP_COM_SW_RESET) & ~0x01u);

        /* Power up USB3 PCS, write factory SM8750 SERDES/TX/RX/PCS/PCS_USB tables, release reset, start */
        wr32(hw->Qmp, QMP_PCS_POWER_DOWN_CTRL, 0x01u);
        for (unsigned i = 0; i < (unsigned)(sizeof(kSm8750QmpUsb3InitSeq) / sizeof(kSm8750QmpUsb3InitSeq[0])); i++) {
            wr32(hw->Qmp, kSm8750QmpUsb3InitSeq[i].off, kSm8750QmpUsb3InitSeq[i].val);
        }
        KeStallExecutionProcessor(20u);
        wr32(hw->Qmp, QMP_PCS_SW_RESET, 0x00u);
        wr32(hw->Qmp, QMP_PCS_START_CTRL, 0x03u);

        /* Poll PHYSTATUS (bit 6 of PCS_STATUS1) == 0 up to 20 ms */
        BOOLEAN phy_ready = FALSE;
        for (unsigned i = 0; i < 400u; i++) {
            if ((rd32(hw->Qmp, QMP_PCS_STATUS1) & QMP_PCS_PHYSTATUS) == 0u) {
                phy_ready = TRUE;
                break;
            }
            KeStallExecutionProcessor(50u);
        }
        if (orient == 1u || orient == 2u) hw->ActiveOrient = orient;
        hw->QmpUsb3BootInited = phy_ready;
        if (!phy_ready) return;
    }

    if (need_pipe) {
        /* Cleanly switch DWC3 PIPE3 clock back from UTMI-as-PIPE fallback to live QMP USB3 PIPE clock */
        dp_u32 g = rd32(hw->Qscratch, QSCRATCH_GENERAL_CFG);
        wr32(hw->Qscratch, QSCRATCH_GENERAL_CFG, g | PIPE_UTMI_CLK_DIS);
        KeStallExecutionProcessor(100u);
        g = (g | PIPE_UTMI_CLK_DIS) & ~(PIPE_UTMI_CLK_SEL | PIPE3_PHYSTATUS_SW);
        wr32(hw->Qscratch, QSCRATCH_GENERAL_CFG, g);
        KeStallExecutionProcessor(100u);
        wr32(hw->Qscratch, QSCRATCH_GENERAL_CFG, g & ~PIPE_UTMI_CLK_DIS);
        /* Ensure GCC PIPE clock branch is enabled */
        enable_gcc_cbcr(hw->Gcc, GCC_USB3_PRIM_PHY_PIPE_CBCR);
    }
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
    /* Ensure PCS is un-reset and started if powered up */
    if ((rd32(hw->Qmp, QMP_PCS_POWER_DOWN_CTRL) & 0x01u) != 0u) {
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
        dp_u32 caplen = rd32(dwc3, 0x0000u) & 0xFFu;
        if (caplen < 0x20u || caplen > 0x40u) caplen = 0x30u;
        rep->XhciPortSc1 = rd32(dwc3, caplen + 0x400u);
        rep->XhciPortSc2 = rd32(dwc3, caplen + 0x410u);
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

    /* Only access QMP/M31 PHY MMIO when USB30 GDSC and USB3 PHY GDSC are both PWR_ON.
     * Do NOT gate on PORTSC.PP (0x200), because after ACPI USB0._PS3->_PS0 collapses USB3_PHY_GDSC,
     * xHCI HCRST stalls waiting for QMP PIPE clock until we re-initialize QMP v8 USB3 PHY! */
    BOOLEAN usb3_phy_on = (rep->GccUsb3PhyGdscr & GDSCR_PWR_ON) != 0u;
    BOOLEAN qmp_on = hw->Qmp != NULL && usb30_pwr_on && usb3_phy_on;
    rep->QmpAccessible = qmp_on ? 1u : 0u;

    if (qmp_on) {
        /* If AuxiliaryOS kexec left QMP USB3 uninitialized, QSCRATCH in UTMI-as-PIPE fallback,
         * or M31 eUSB2 PLL_EN (CFG1 bit 0) disabled, recover both PHYs cleanly. */
        dp_u32 pre_gen = hw->Qscratch ? rd32(hw->Qscratch, QSCRATCH_GENERAL_CFG) : 0u;
        BOOLEAN m31_pll_off = FALSE;
        if (!hw->M31HostResynced) {
            PUCHAR m31_chk = map_mmio(M31_PHY_PHYS, 0x1000u, TRUE);
            if (m31_chk) {
                m31_pll_off = ((rd32(m31_chk, M31_CFG1) & 0x01u) == 0u);
                unmap_mmio(&m31_chk, 0x1000u);
            }
        }
        BOOLEAN was_kexec_usb = ((pre_gen & (PIPE_UTMI_CLK_SEL | PIPE3_PHYSTATUS_SW)) != 0u) ||
                                ((rd32(hw->Qmp, QMP_PCS_POWER_DOWN_CTRL) & 0x01u) == 0u) ||
                                m31_pll_off || hw->UsbSmmuAdded;
        ensure_qmp_usb3_and_pipe(hw, desired_orient);
        if (was_kexec_usb && !hw->M31HostResynced && enable_eusb2_host) {
            resync_m31_eusb2_host(hw);
        }
        if (desired_orient == 1u || desired_orient == 2u) {
            apply_qmp_orientation(hw, desired_orient);
        }
        rep->QmpModeCtrl00  = rd32(hw->Qmp, QMP_DP_COM_PHY_MODE_CTRL);
        rep->QmpResetOvrd10 = rd32(hw->Qmp, QMP_DP_COM_RESET_OVRD_CTRL);
        rep->QmpTypecCtrl1C = rd32(hw->Qmp, QMP_DP_COM_TYPEC_CTRL);
        rep->QmpPcsStatus   = rd32(hw->Qmp, QMP_PCS_STATUS1);
    }

    if (hw->Qscratch) {
        rep->QscratchHsPhyCtrl = rd32(hw->Qscratch, QSCRATCH_HS_PHY_CTRL);
        rep->QscratchSsPhyCtrl = rd32(hw->Qscratch, QSCRATCH_SS_PHY_CTRL);
    }

    rep->ActiveOrient = hw->ActiveOrient;
    rep->OrientSwitchCount = hw->OrientSwitchCount;
}

VOID DpTypecReadDiag(
    DP_TYPEC_HW *hw,
    PUCHAR dwc3,
    DADA_POWER_USB_DIAG_REP *out
) {
    RtlZeroMemory(out, sizeof(*out));
    out->Size = sizeof(*out);
    out->Version = DADA_POWER_ABI_VERSION;
    if (!hw) return;

    BOOLEAN usb30_on = FALSE;
    BOOLEAN phy_on = FALSE;
    if (hw->Gcc) {
        out->GccUsb30Gdscr    = rd32(hw->Gcc, 0x39004u);
        out->GccMasterCbcr    = rd32(hw->Gcc, 0x39018u);
        out->GccSleepCbcr     = rd32(hw->Gcc, 0x39028u);
        out->GccMockUtmiCbcr  = rd32(hw->Gcc, 0x3902Cu);
        out->GccPhyAuxCbcr    = rd32(hw->Gcc, 0x39064u);
        out->GccPhyComAuxCbcr = rd32(hw->Gcc, 0x39068u);
        out->GccPhyPipeCbcr   = rd32(hw->Gcc, 0x3906Cu);
        out->GccPhyPipeSrc    = rd32(hw->Gcc, 0x39070u);
        out->GccCfgNocCbcr    = rd32(hw->Gcc, 0x3908Cu);
        out->GccAggreCbcr     = rd32(hw->Gcc, 0x39090u);
        out->GccUsb3PhyGdscr  = rd32(hw->Gcc, 0x50018u);
        out->GccQusb2Bcr      = rd32(hw->Gcc, 0x12000u);
        out->GccUsb30Bcr      = rd32(hw->Gcc, 0x39000u);
        out->GccUsb3DpPhyBcr  = rd32(hw->Gcc, 0x50008u);
        out->GccUsb3PhyBcr    = rd32(hw->Gcc, 0x50014u);

        usb30_on = ((out->GccUsb30Gdscr & GDSCR_PWR_ON) != 0u) &&
                   ((out->GccMasterCbcr & CBCR_CLK_OFF) == 0u) &&
                   ((out->GccCfgNocCbcr & CBCR_CLK_OFF) == 0u);
        phy_on   = ((out->GccUsb3PhyGdscr & GDSCR_PWR_ON) != 0u);
    }
    out->Usb30PwrOn = usb30_on ? 1u : 0u;
    out->Usb3PhyPwrOn = phy_on ? 1u : 0u;

    if (usb30_on && hw->Qscratch) {
        out->QscratchGeneralCfg = rd32(hw->Qscratch, 0x0008u);
        out->QscratchHsPhyCtrl  = rd32(hw->Qscratch, 0x0010u);
        out->QscratchSsPhyCtrl  = rd32(hw->Qscratch, 0x0030u);
    }
    if (usb30_on && dwc3) {
        out->Dwc3CapLen       = rd32(dwc3, 0x0000u);
        out->Dwc3HcsParams1   = rd32(dwc3, 0x0004u);
        out->Dwc3Off20        = rd32(dwc3, 0x0020u);
        out->Dwc3Off24        = rd32(dwc3, 0x0024u);
        out->Dwc3Off30        = rd32(dwc3, 0x0030u);
        out->Dwc3Off34        = rd32(dwc3, 0x0034u);
        out->Dwc3Port420      = rd32(dwc3, 0x0420u);
        out->Dwc3Port430      = rd32(dwc3, 0x0430u);
        out->Dwc3Port440      = rd32(dwc3, 0x0440u);
        out->Dwc3Gctl         = rd32(dwc3, 0xC110u);
        out->Dwc3Gusb2PhyCfg  = rd32(dwc3, 0xC200u);
        out->Dwc3Gusb3PipeCtl = rd32(dwc3, 0xC2C0u);
    }
    if (usb30_on && phy_on) {
        PUCHAR m31 = map_mmio(0x088E3000ULL, 0x1000u, TRUE);
        if (m31) {
            out->M31Valid           = 1u;
            out->M31UtmiCtrl0       = rd32(m31, 0x03Cu);
            out->M31UtmiCtrl5       = rd32(m31, 0x050u);
            out->M31HsPhyCtrlCommon0= rd32(m31, 0x054u);
            out->M31HsPhyCtrl2      = rd32(m31, 0x064u);
            out->M31Cfg0            = rd32(m31, 0x094u);
            out->M31FselSel         = rd32(m31, 0x0B8u);
            out->M31Cfg1            = rd32(m31, 0x154u);
            unmap_mmio(&m31, 0x1000u);
        }
        PUCHAR eud = map_mmio(0x088E2000ULL, 0x1000u, TRUE);
        if (eud) {
            out->EudEnable = rd32(eud, 0x0000u);
            unmap_mmio(&eud, 0x1000u);
        }
        if (hw->Qmp) {
            out->QmpComMode      = rd32(hw->Qmp, 0x0000u);
            out->QmpComPd        = rd32(hw->Qmp, 0x0008u);
            out->QmpComTypec     = rd32(hw->Qmp, 0x0010u);
            out->QmpComRstOvrd   = rd32(hw->Qmp, 0x001Cu);
            out->QmpPcsSwReset   = rd32(hw->Qmp, 0x1E00u);
            out->QmpPcsStatus1   = rd32(hw->Qmp, 0x1E14u);
            out->QmpPcsPdCtrl    = rd32(hw->Qmp, 0x1E40u);
            out->QmpPcsStartCtrl = rd32(hw->Qmp, 0x1E44u);
            out->QmpPcsAon       = rd32(hw->Qmp, 0x2000u);
        }
    }
}

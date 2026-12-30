/*
 * BAR0 access, endpoint configuration and the ath12k power-on reset
 * (ath12k pci.c: ath12k_pci_read32/write32, ath12k_pci_sw_reset,
 * ath12k_pci_msi_alloc; wifi7/pci.c PEACH probe).
 */
#include "wcn7861.h"
#ifndef DADA_WLAN
#include "../platform/lock.h"
#else
#include "../dada-touch/drv/entry_trace.h"
#endif

ULONG
WcnBarRead (
    _In_ PWCN_DEVICE Dev,
    _In_ ULONG Offset
    )
{
    if (InterlockedCompareExchange (&Dev->CestaInDrv, 0, 0) != 0) {
        WcnPcieCestaSetDrv (Dev, FALSE);
    }
    return READ_REGISTER_ULONG ((volatile ULONG *)(Dev->Bar + Offset));
}

VOID
WcnBarWrite (
    _In_ PWCN_DEVICE Dev,
    _In_ ULONG Offset,
    _In_ ULONG Value
    )
{
    if (InterlockedCompareExchange (&Dev->CestaInDrv, 0, 0) != 0) {
        WcnPcieCestaSetDrv (Dev, FALSE);
    }
    WRITE_REGISTER_ULONG ((volatile ULONG *)(Dev->Bar + Offset), Value);
}

ULONG
WcnCfgRead (
    _In_ PWCN_DEVICE Dev,
    _In_ ULONG Offset
    )
{
    if (InterlockedCompareExchange (&Dev->CestaInDrv, 0, 0) != 0) {
        WcnPcieCestaSetDrv (Dev, FALSE);
    }
    return READ_REGISTER_ULONG ((volatile ULONG *)(Dev->Config + Offset));
}

VOID
WcnCfgWrite (
    _In_ PWCN_DEVICE Dev,
    _In_ ULONG Offset,
    _In_ ULONG Value
    )
{
    if (InterlockedCompareExchange (&Dev->CestaInDrv, 0, 0) != 0) {
        WcnPcieCestaSetDrv (Dev, FALSE);
    }
    WRITE_REGISTER_ULONG ((volatile ULONG *)(Dev->Config + Offset), Value);
}

ULONG
WcnDbiRead (
    _In_ PWCN_DEVICE Dev,
    _In_ ULONG Offset
    )
{
    if (KeGetCurrentIrql () <= DISPATCH_LEVEL &&
        InterlockedCompareExchange (&Dev->CestaInDrv, 0, 0) != 0) {
        WcnPcieCestaSetDrv (Dev, FALSE);
    }
    return READ_REGISTER_ULONG ((volatile ULONG *)(Dev->Dbi + Offset));
}

VOID
WcnDbiWrite (
    _In_ PWCN_DEVICE Dev,
    _In_ ULONG Offset,
    _In_ ULONG Value
    )
{
    if (KeGetCurrentIrql () <= DISPATCH_LEVEL &&
        InterlockedCompareExchange (&Dev->CestaInDrv, 0, 0) != 0) {
        WcnPcieCestaSetDrv (Dev, FALSE);
    }
    WRITE_REGISTER_ULONG ((volatile ULONG *)(Dev->Dbi + Offset), Value);
}

static
VOID
WcnSelectWindow (
    _In_ PWCN_DEVICE Dev,
    _In_ ULONG Offset
    )
{
    ULONG Window = (Offset >> WCN_WINDOW_SHIFT) & WCN_WINDOW_MASK;

    if (Window != Dev->Window) {
        WcnBarWrite (Dev, WCN_WINDOW_REG, WCN_WINDOW_ENABLE | Window);
        (VOID)WcnBarRead (Dev, WCN_WINDOW_REG);
        Dev->Window = Window;
    }
}

/* SoC address space access through the BAR0 sliding window. */
ULONG
WcnRead (
    _In_ PWCN_DEVICE Dev,
    _In_ ULONG Offset
    )
{
    KIRQL Irql;
    ULONG Value;

    WcnMhiEnsureAwake (Dev);
    if (Offset < WCN_WINDOW_START) {
        return WcnBarRead (Dev, Offset);
    }
    KeAcquireSpinLock (&Dev->WindowLock, &Irql);
    WcnSelectWindow (Dev, Offset);
    if (Offset >= WCN_MHI_REGION_START && Offset <= WCN_MHI_REGION_END) {
        Value = WcnBarRead (Dev, (Offset - WCN_MHI_REGION_START) & WCN_WINDOW_RANGE);
    } else {
        Value = WcnBarRead (Dev, WCN_WINDOW_START + (Offset & WCN_WINDOW_RANGE));
    }
    KeReleaseSpinLock (&Dev->WindowLock, Irql);
    return Value;
}

VOID
WcnWrite (
    _In_ PWCN_DEVICE Dev,
    _In_ ULONG Offset,
    _In_ ULONG Value
    )
{
    KIRQL Irql;

    WcnMhiEnsureAwake (Dev);
    if (Offset < WCN_WINDOW_START) {
        WcnBarWrite (Dev, Offset, Value);
        return;
    }
    KeAcquireSpinLock (&Dev->WindowLock, &Irql);
    WcnSelectWindow (Dev, Offset);
    if (Offset >= WCN_MHI_REGION_START && Offset <= WCN_MHI_REGION_END) {
        WcnBarWrite (Dev, (Offset - WCN_MHI_REGION_START) & WCN_WINDOW_RANGE, Value);
    } else {
        WcnBarWrite (Dev, WCN_WINDOW_START + (Offset & WCN_WINDOW_RANGE), Value);
    }
    KeReleaseSpinLock (&Dev->WindowLock, Irql);
}

static
ULONG
WcnCfgFindCapability (
    _In_ PWCN_DEVICE Dev,
    _In_ UCHAR Id
    )
{
    ULONG Offset = WcnCfgRead (Dev, 0x34) & 0xFC;
    ULONG Count;
    ULONG Header;

    for (Count = 0; Offset >= 0x40 && Count < 48; Count++) {
        Header = WcnCfgRead (Dev, Offset);
        if ((Header & 0xFF) == Id) {
            return Offset;
        }
        Offset = (Header >> 8) & 0xFC;
    }
    return 0;
}

static
ULONG
WcnDbiFindCapability (
    _In_ PWCN_DEVICE Dev,
    _In_ UCHAR Id
    )
{
    ULONG Offset;
    ULONG Count;
    ULONG Header;

    if (Dev->Dbi == NULL || Dev->DbiLength < 0x100) {
        return 0;
    }
    Offset = WcnDbiRead (Dev, 0x34) & 0xFC;
    for (Count = 0; Offset >= 0x40 && Offset + 0x14 <= Dev->DbiLength && Count < 48; Count++) {
        Header = WcnDbiRead (Dev, Offset);
        if ((Header & 0xFF) == Id) {
            return Offset;
        }
        Offset = (Header >> 8) & 0xFC;
    }
    return 0;
}

static
ULONG
WcnCfgFindExtCapability (
    _In_ PWCN_DEVICE Dev,
    _In_ USHORT Id
    )
{
    ULONG Offset = 0x100;
    ULONG Count;
    ULONG Header;

    if (Dev->Config == NULL || Dev->ConfigLength < 0x104) {
        return 0;
    }
    for (Count = 0; Offset >= 0x100 && Offset + 4 <= Dev->ConfigLength && Count < 48; Count++) {
        Header = WcnCfgRead (Dev, Offset);
        if (Header == 0 || Header == MAXULONG) {
            return 0;
        }
        if ((Header & 0xFFFFUL) == Id) {
            return Offset;
        }
        Offset = (Header >> 20) & 0xFFCUL;
    }
    return 0;
}

static
ULONG
WcnDbiFindExtCapability (
    _In_ PWCN_DEVICE Dev,
    _In_ USHORT Id
    )
{
    ULONG Offset = 0x100;
    ULONG Count;
    ULONG Header;

    if (Dev->Dbi == NULL || Dev->DbiLength < 0x104) {
        return 0;
    }
    for (Count = 0; Offset >= 0x100 && Offset + 4 <= Dev->DbiLength && Count < 48; Count++) {
        Header = WcnDbiRead (Dev, Offset);
        if (Header == 0 || Header == MAXULONG) {
            return 0;
        }
        if ((Header & 0xFFFFUL) == Id) {
            return Offset;
        }
        Offset = (Header >> 20) & 0xFFCUL;
    }
    return 0;
}

static
ULONG
WcnPcieTpoUs (
    _In_ ULONG Scale,
    _In_ ULONG Value
    )
{
    ULONG Mult = (Scale == 0) ? 2u : (Scale == 1) ? 10u : 100u;
    return Value * Mult;
}

/*
 * Identity, bus mastering, ASPM off (ath12k_pci_aspm_disable) and MSI pointed
 * at the DWC iMSI-RX target UEFI programmed into the root port. All 32 vectors
 * land in iMSI controller 0, i.e. on msi0. MSI itself is enabled after the
 * SoC reset, as ath12k_pci_power_up does.
 */
NTSTATUS
WcnPcieSetup (
    _In_ PWCN_DEVICE Dev
    )
{
    ULONG Id;
    ULONG Express;
    ULONG Msi;
    ULONG Control;
    ULONG Mmc;
    ULONG Mme;
    ULONG AddressLow;
    ULONG AddressHigh;
    BOOLEAN Is64;
    ULONG Version;

#ifdef DADA_WLAN
    DadaTrace(840, STATUS_SUCCESS);
#endif
    Id = WcnCfgRead (Dev, 0x00);
#ifdef DADA_WLAN
    DadaTrace(841, Id);
#endif

    if (Id != WCN_PCI_ID) {
        return STATUS_DEVICE_NOT_CONNECTED;
    }

#ifdef DADA_WLAN
    /* No endpoint DMA before its SMMU route and all initial buffers validate. */
    DadaTrace(842, STATUS_SUCCESS);
    WcnCfgWrite(Dev, 0x04, (WcnCfgRead(Dev, 0x04) & 0xffff & ~4u) | 0x0402);
    DadaTrace(843, WcnCfgRead(Dev, 0x04));
    if (WcnCfgRead(Dev, 0x04) & 4u) return STATUS_DEVICE_BUSY;
#else
    WcnCfgWrite (Dev, 0x04, (WcnCfgRead (Dev, 0x04) & 0xFFFF) | 0x0406);
#endif

    Express = WcnCfgFindCapability (Dev, 0x10);
    Dev->PciePmCap = WcnCfgFindCapability (Dev, 0x01);
#ifdef DADA_WLAN
    DadaTrace(844, Express);
#endif
    if (Express != 0 && Express + 0x14 <= Dev->ConfigLength) {
        Dev->PcieExpressCap = Express;
        Dev->PcieLnkCap = WcnCfgRead (Dev, Express + 0x0C);
        Dev->PcieLnkCtlSaved = WcnCfgRead (Dev, Express + 0x10);
        WcnCfgWrite (Dev, Express + 0x10, Dev->PcieLnkCtlSaved & ~0x3UL);
        Dev->PcieLnkCtlNow = WcnCfgRead (Dev, Express + 0x10);
        if (Express + 0x2C <= Dev->ConfigLength) {
            Dev->PcieDevCap2 = WcnCfgRead (Dev, Express + 0x24);
            Dev->PcieDevCtl2Saved = WcnCfgRead (Dev, Express + 0x28);
            Dev->PcieDevCtl2Now = Dev->PcieDevCtl2Saved;
        }
    }
    Dev->PcieL1ssCapOff = WcnCfgFindExtCapability (Dev, 0x001E);
    if (Dev->PcieL1ssCapOff != 0 && Dev->PcieL1ssCapOff + 0x10 <= Dev->ConfigLength) {
        Dev->PcieL1ssCap = WcnCfgRead (Dev, Dev->PcieL1ssCapOff + 0x04);
        Dev->PcieL1ssCtl1Saved = WcnCfgRead (Dev, Dev->PcieL1ssCapOff + 0x08);
        Dev->PcieL1ssCtl2Saved = WcnCfgRead (Dev, Dev->PcieL1ssCapOff + 0x0C);
        Dev->PcieL1ssCtl1Now = Dev->PcieL1ssCtl1Saved;
        Dev->PcieL1ssCtl2Now = Dev->PcieL1ssCtl2Saved;
    }
    Dev->PcieRpExpressCap = WcnDbiFindCapability (Dev, 0x10);
    if (Dev->PcieRpExpressCap != 0) {
        Dev->PcieRpLnkCap = WcnDbiRead (Dev, Dev->PcieRpExpressCap + 0x0C);
        Dev->PcieRpLnkCtlSaved = WcnDbiRead (Dev, Dev->PcieRpExpressCap + 0x10);
        Dev->PcieRpLnkCtlNow = Dev->PcieRpLnkCtlSaved;
        if (Dev->PcieRpExpressCap + 0x2C <= Dev->DbiLength) {
            Dev->PcieRpDevCap2 = WcnDbiRead (Dev, Dev->PcieRpExpressCap + 0x24);
            Dev->PcieRpDevCtl2Saved = WcnDbiRead (Dev, Dev->PcieRpExpressCap + 0x28);
            Dev->PcieRpDevCtl2Now = Dev->PcieRpDevCtl2Saved;
        }
    }
    Dev->PcieRpL1ssCapOff = WcnDbiFindExtCapability (Dev, 0x001E);
    if (Dev->PcieRpL1ssCapOff != 0 && Dev->PcieRpL1ssCapOff + 0x10 <= Dev->DbiLength) {
        Dev->PcieRpL1ssCap = WcnDbiRead (Dev, Dev->PcieRpL1ssCapOff + 0x04);
        Dev->PcieRpL1ssCtl1Saved = WcnDbiRead (Dev, Dev->PcieRpL1ssCapOff + 0x08);
        Dev->PcieRpL1ssCtl2Saved = WcnDbiRead (Dev, Dev->PcieRpL1ssCapOff + 0x0C);
        Dev->PcieRpL1ssCtl1Now = Dev->PcieRpL1ssCtl1Saved;
        Dev->PcieRpL1ssCtl2Now = Dev->PcieRpL1ssCtl2Saved;
    }
    Dev->PcieAspmRestored = FALSE;
    Dev->PcieL1ssRestored = FALSE;

    Msi = WcnCfgFindCapability (Dev, 0x05);
#ifdef DADA_WLAN
    DadaTrace(845, Msi);
#endif
    if (Msi == 0) {

        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }
    Control = WcnCfgRead (Dev, Msi) >> 16;
    Mmc = (Control >> 1) & 0x7;
    Is64 = (Control & 0x80) != 0;
#ifdef DADA_WLAN
    DadaTrace(846, STATUS_SUCCESS);
#endif
    AddressLow = WcnDbiRead (Dev, DBI_MSI_ADDR_LO);
    AddressHigh = WcnDbiRead (Dev, DBI_MSI_ADDR_HI);
#ifdef DADA_WLAN
    DadaTrace(847, AddressLow);
#endif
    if (AddressLow == 0 && AddressHigh == 0) {

        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    WcnCfgWrite (Dev, Msi + 0x04, AddressLow);
    if (Is64) {
        WcnCfgWrite (Dev, Msi + 0x08, AddressHigh);
        WcnCfgWrite (Dev, Msi + 0x0C, 0);
        if (Control & 0x100) {
            WcnCfgWrite (Dev, Msi + 0x10, 0);
        }
    } else {
        WcnCfgWrite (Dev, Msi + 0x08, 0);
        if (Control & 0x100) {
            WcnCfgWrite (Dev, Msi + 0x0C, 0);
        }
    }
    Mme = (Mmc >= 5) ? 5 : 0;
    Dev->MultiMsi = (Mme == 5);
    WcnCfgWrite (Dev, Msi, (WcnCfgRead (Dev, Msi) & ~((0x7UL << 20) | (1UL << 16))) | (Mme << 20));

#ifdef DADA_WLAN
    WcnDbiWrite (Dev, DBI_MSI_INTR0_MASK, MAXULONG);
    WcnDbiWrite (Dev, DBI_MSI_INTR0_ENABLE, 0);
#else
    WcnDbiWrite (Dev, DBI_MSI_INTR0_MASK, 0);
    WcnDbiWrite (Dev, DBI_MSI_INTR0_STATUS, MAXULONG);
    WcnDbiWrite (Dev, DBI_MSI_INTR0_ENABLE, MAXULONG);
#endif

#ifdef DADA_WLAN
    DadaTrace(848, STATUS_SUCCESS);
#endif
    Version = WcnRead (Dev, WCN_TCSR_SOC_HW_VERSION);
#ifdef DADA_WLAN
    DadaTrace(849, Version);
#endif

    if (((Version >> 8) & 0xF) != 2) {
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }
    return STATUS_SUCCESS;
}

VOID
WcnPcieMsiEnable (
    _In_ PWCN_DEVICE Dev,
    _In_ BOOLEAN Enable
    )
{
#ifdef DADA_WLAN
    if (!Enable) {
        InterlockedExchange(&Dev->DadaMsiActive, 0);
        WcnDbiWrite(Dev, DBI_MSI_INTR0_MASK, MAXULONG);
        WcnDbiWrite(Dev, DBI_MSI_INTR0_ENABLE, 0);
    }
#endif
    ULONG Msi = WcnCfgFindCapability (Dev, 0x05);
    ULONG Value;

    if (Msi == 0) {
        return;
    }
    Value = WcnCfgRead (Dev, Msi);
    Value = Enable ? (Value | (1UL << 16)) : (Value & ~(1UL << 16));
    WcnCfgWrite (Dev, Msi, Value);
}

VOID
WcnPcieSetD3Hot (
    _In_ PWCN_DEVICE Dev,
    _In_ BOOLEAN Enable
    )
{
    if (!Dev->Config || !Dev->PciePmCap || Dev->PciePmCap + 0x08 > Dev->ConfigLength) {
        return;
    }
    ULONG Pmcsr = WcnCfgRead (Dev, Dev->PciePmCap + 0x04);
    if (Pmcsr == MAXULONG) {
        return;
    }
    ULONG Next = Enable ? ((Pmcsr & ~0x3UL) | 0x3UL) : (Pmcsr & ~0x3UL);
    if (Next != Pmcsr) {
        WcnCfgWrite (Dev, Dev->PciePmCap + 0x04, Next);
        (VOID)WcnCfgRead (Dev, Dev->PciePmCap + 0x04);
        Dev->InD3Hot = Enable;
        if (!Enable) {
            if (KeGetCurrentIrql () == PASSIVE_LEVEL) {
                WcnSleep (15);
            } else {
                for (ULONG ms = 0; ms < 15; ms++) {
                    KeStallExecutionProcessor (1000);
                }
            }
        }
    }
}

VOID
WcnPcieAspmRestore (
    _In_ PWCN_DEVICE Dev
    )
{
    ULONG EpCtl;
    ULONG RpCtl;

    if (!Dev->EnablePcieAspmL1 || Dev->PcieAspmRestored) {
        return;
    }
    if (!Dev->Config || !Dev->Dbi || !Dev->PcieExpressCap || !Dev->PcieRpExpressCap) {
        return;
    }
    if (((Dev->PcieLnkCap >> 10) & 0x2UL) == 0 || ((Dev->PcieRpLnkCap >> 10) & 0x2UL) == 0) {
        return;
    }

    /* Disable ASPM L1 on both ends while programming L1SS timing/enables (PCIe spec). */
    WcnCfgWrite (Dev, Dev->PcieExpressCap + 0x10, WcnCfgRead (Dev, Dev->PcieExpressCap + 0x10) & ~0x3UL);
    WcnDbiWrite (Dev, Dev->PcieRpExpressCap + 0x10, WcnDbiRead (Dev, Dev->PcieRpExpressCap + 0x10) & ~0x3UL);

    if (Dev->EnablePcieL1ss && Dev->PcieL1ssCapOff && Dev->PcieRpL1ssCapOff &&
        (Dev->PcieL1ssCap & 0x10UL) && (Dev->PcieRpL1ssCap & 0x10UL)) {
        BOOLEAN LtrEnabled = FALSE;
        if ((Dev->PcieDevCap2 & 0x800UL) && (Dev->PcieRpDevCap2 & 0x800UL)) {
            WcnDbiWrite (Dev, Dev->PcieRpExpressCap + 0x28,
                         WcnDbiRead (Dev, Dev->PcieRpExpressCap + 0x28) | 0x400UL);
            Dev->PcieRpDevCtl2Now = WcnDbiRead (Dev, Dev->PcieRpExpressCap + 0x28);
            WcnCfgWrite (Dev, Dev->PcieExpressCap + 0x28,
                         WcnCfgRead (Dev, Dev->PcieExpressCap + 0x28) | 0x400UL);
            Dev->PcieDevCtl2Now = WcnCfgRead (Dev, Dev->PcieExpressCap + 0x28);
            LtrEnabled = ((Dev->PcieRpDevCtl2Now & 0x400UL) != 0) && ((Dev->PcieDevCtl2Now & 0x400UL) != 0);
        }
        ULONG EpTcm = (Dev->PcieL1ssCap >> 8) & 0xFFUL;
        ULONG RpTcm = (Dev->PcieRpL1ssCap >> 8) & 0xFFUL;
        ULONG Tcm = (EpTcm > RpTcm) ? EpTcm : RpTcm;

        ULONG EpScale = (Dev->PcieL1ssCap >> 16) & 0x3UL;
        ULONG EpVal = (Dev->PcieL1ssCap >> 19) & 0x1FUL;
        ULONG RpScale = (Dev->PcieRpL1ssCap >> 16) & 0x3UL;
        ULONG RpVal = (Dev->PcieRpL1ssCap >> 19) & 0x1FUL;
        ULONG TpoCtl2 = (WcnPcieTpoUs (EpScale, EpVal) >= WcnPcieTpoUs (RpScale, RpVal))
                            ? ((EpVal << 3) | EpScale)
                            : ((RpVal << 3) | RpScale);
        if (TpoCtl2 == 0) {
            TpoCtl2 = Dev->PcieRpL1ssCtl2Saved ? Dev->PcieRpL1ssCtl2Saved
                                               : (Dev->PcieL1ssCtl2Saved ? Dev->PcieL1ssCtl2Saved : 0x28UL);
        }

        ULONG LtrTh = (Dev->PcieRpL1ssCtl1Saved & 0xFFFF0000UL)
                          ? (Dev->PcieRpL1ssCtl1Saved & 0xFFFF0000UL)
                          : ((2UL << 29) | (0x96UL << 16));
        ULONG L1ssEn = Dev->PcieL1ssCap & Dev->PcieRpL1ssCap & 0x0FUL;
        if (!LtrEnabled) {
            L1ssEn &= ~0x05UL;
        }
        if (L1ssEn != 0) {
            WcnDbiWrite (Dev, Dev->PcieRpL1ssCapOff + 0x0C, TpoCtl2);
            WcnCfgWrite (Dev, Dev->PcieL1ssCapOff + 0x0C, TpoCtl2);
            Dev->PcieRpL1ssCtl2Now = WcnDbiRead (Dev, Dev->PcieRpL1ssCapOff + 0x0C);
            Dev->PcieL1ssCtl2Now = WcnCfgRead (Dev, Dev->PcieL1ssCapOff + 0x0C);

            ULONG Ctl1 = LtrTh | (Tcm << 8) | L1ssEn;
            WcnDbiWrite (Dev, Dev->PcieRpL1ssCapOff + 0x08, Ctl1);
            WcnCfgWrite (Dev, Dev->PcieL1ssCapOff + 0x08, Ctl1);
            Dev->PcieRpL1ssCtl1Now = WcnDbiRead (Dev, Dev->PcieRpL1ssCapOff + 0x08);
            Dev->PcieL1ssCtl1Now = WcnCfgRead (Dev, Dev->PcieL1ssCapOff + 0x08);
            Dev->PcieL1ssRestored = TRUE;
        }
    }

    /* PCIe spec order: enable ASPM L1 on upstream (Root Port) before downstream (Endpoint). */
    RpCtl = (WcnDbiRead (Dev, Dev->PcieRpExpressCap + 0x10) & ~0x3UL) | 0x2UL;
    WcnDbiWrite (Dev, Dev->PcieRpExpressCap + 0x10, RpCtl);
    Dev->PcieRpLnkCtlNow = WcnDbiRead (Dev, Dev->PcieRpExpressCap + 0x10);

    EpCtl = (WcnCfgRead (Dev, Dev->PcieExpressCap + 0x10) & ~0x3UL) | 0x2UL;
    if (Dev->EnablePcieL1ss && (Dev->PcieLnkCap & (1UL << 18))) {
        EpCtl |= 0x100UL; /* Enable Clock Power Management (CLKREQ#) */
    }
    WcnCfgWrite (Dev, Dev->PcieExpressCap + 0x10, EpCtl);
    Dev->PcieLnkCtlNow = WcnCfgRead (Dev, Dev->PcieExpressCap + 0x10);
    Dev->PcieAspmRestored = TRUE;
#ifdef DADA_WLAN
    DadaTrace(852, Dev->PcieLnkCtlNow);
#endif
}

VOID
WcnPcieAspmDisable (
    _In_ PWCN_DEVICE Dev
    )
{
    if (!Dev->PcieAspmRestored && !Dev->PcieL1ssRestored) {
        return;
    }
    if (Dev->Config && Dev->PcieExpressCap) {
        WcnCfgWrite (Dev, Dev->PcieExpressCap + 0x10, WcnCfgRead (Dev, Dev->PcieExpressCap + 0x10) & ~0x103UL);
        Dev->PcieLnkCtlNow = WcnCfgRead (Dev, Dev->PcieExpressCap + 0x10);
    }
    if (Dev->Dbi && Dev->PcieRpExpressCap) {
        WcnDbiWrite (Dev, Dev->PcieRpExpressCap + 0x10, Dev->PcieRpLnkCtlSaved);
        Dev->PcieRpLnkCtlNow = WcnDbiRead (Dev, Dev->PcieRpExpressCap + 0x10);
    }
    if (Dev->PcieL1ssRestored) {
        if (Dev->Config && Dev->PcieL1ssCapOff) {
            WcnCfgWrite (Dev, Dev->PcieL1ssCapOff + 0x08, Dev->PcieL1ssCtl1Saved);
            WcnCfgWrite (Dev, Dev->PcieL1ssCapOff + 0x0C, Dev->PcieL1ssCtl2Saved);
            Dev->PcieL1ssCtl1Now = WcnCfgRead (Dev, Dev->PcieL1ssCapOff + 0x08);
            Dev->PcieL1ssCtl2Now = WcnCfgRead (Dev, Dev->PcieL1ssCapOff + 0x0C);
        }
        if (Dev->Dbi && Dev->PcieRpL1ssCapOff) {
            WcnDbiWrite (Dev, Dev->PcieRpL1ssCapOff + 0x08, Dev->PcieRpL1ssCtl1Saved);
            WcnDbiWrite (Dev, Dev->PcieRpL1ssCapOff + 0x0C, Dev->PcieRpL1ssCtl2Saved);
            Dev->PcieRpL1ssCtl1Now = WcnDbiRead (Dev, Dev->PcieRpL1ssCapOff + 0x08);
            Dev->PcieRpL1ssCtl2Now = WcnDbiRead (Dev, Dev->PcieRpL1ssCapOff + 0x0C);
        }
        Dev->PcieL1ssRestored = FALSE;
    }
    Dev->PcieAspmRestored = FALSE;
}

VOID
WcnPcieAspmReconfigure (
    _In_ PWCN_DEVICE Dev
    )
{
    WcnMhiEnsureAwake (Dev);
    WcnPcieAspmDisable (Dev);
    if (Dev->EnablePcieAspmL1) {
        WcnPcieAspmRestore (Dev);
    }
}

/* ath12k_pci_sw_reset */
VOID
WcnPcieSwReset (
    _In_ PWCN_DEVICE Dev,
    _In_ BOOLEAN PowerOn
    )
{
    ULONG Value;
    ULONG Index;

    if (PowerOn) {
        Value = WcnRead (Dev, WCN_PARF_LTSSM);
#ifdef DADA_WLAN
        Dev->DadaSwResetCount++;
        Dev->DadaLastLtssmBefore = Value;
        Dev->DadaLastHotRstBefore = WcnRead (Dev, WCN_GCC_PCIE_HOT_RST);
        Dev->DadaLastGlobalRstBefore = WcnRead (Dev, WCN_SOC_GLOBAL_RESET);
#endif
        for (Index = 0; Value != WCN_PARF_LTSSM_VALUE && Index < 5; Index++) {
            if (Value == MAXULONG) {
                WcnSleep (5);
            }
            WcnWrite (Dev, WCN_PARF_LTSSM, WCN_PARF_LTSSM_VALUE);
            Value = WcnRead (Dev, WCN_PARF_LTSSM);
        }

        WcnWrite (Dev, WCN_GCC_PCIE_HOT_RST, WcnRead (Dev, WCN_GCC_PCIE_HOT_RST) | 0x10);

        WcnSleep (5);

        WcnWrite (Dev, WCN_PCIE_INT_ALL_CLEAR, MAXULONG);
        WcnWrite (Dev, WCN_WLAON_QFPROM_PWR_CTRL, WcnRead (Dev, WCN_WLAON_QFPROM_PWR_CTRL) & ~0x4UL);
    }

    WcnWrite (Dev, WCN_TXVECDB, 0);
    WcnWrite (Dev, WCN_TXVECSTATUS, 0);
    WcnWrite (Dev, WCN_RXVECDB, 0);
    WcnWrite (Dev, WCN_RXVECSTATUS, 0);

    Value = WcnRead (Dev, WCN_Q6_COOKIE);

    WcnSleep (10);
    WcnWrite (Dev, WCN_WLAON_WARM_SW_ENTRY, 0);
    WcnSleep (10);
    Value = WcnRead (Dev, WCN_WLAON_WARM_SW_ENTRY);

    Value = WcnRead (Dev, WCN_SOC_GLOBAL_RESET) | 1;
    WcnWrite (Dev, WCN_SOC_GLOBAL_RESET, Value);
    (VOID)WcnRead (Dev, WCN_SOC_GLOBAL_RESET);
#ifdef DADA_WLAN
    WcnSleep ((PowerOn && Dev->DadaSwResetCount > 1u) ? 50u : 10u);
#else
    WcnSleep (10);
#endif
    Value &= ~1UL;
    WcnWrite (Dev, WCN_SOC_GLOBAL_RESET, Value);
    (VOID)WcnRead (Dev, WCN_SOC_GLOBAL_RESET);
#ifdef DADA_WLAN
    WcnSleep ((PowerOn && Dev->DadaSwResetCount > 1u) ? 50u : 10u);
#else
    WcnSleep (10);
#endif
    Value = WcnRead (Dev, WCN_SOC_GLOBAL_RESET);
#ifdef DADA_WLAN
    if (PowerOn) {
        Dev->DadaLastGlobalRstAfter = Value;
    }
#endif

    /* the window register is cleared by the global reset */
    WcnBarWrite (Dev, WCN_WINDOW_REG, WCN_WINDOW_ENABLE | Dev->Window);
    (VOID)WcnBarRead (Dev, WCN_WINDOW_REG);

#ifdef DADA_WLAN
    if (PowerOn) {
        Dev->DadaLastMhiCtrlPreReset = WcnBarRead (Dev, MHI_CTRL);
        Dev->DadaLastMhiStatusPreReset = WcnBarRead (Dev, MHI_STATUS);
    }
#endif
    WcnBarWrite (Dev, MHI_CTRL, MHI_CTRL_RESET);
    WcnSleep (10);
#ifdef DADA_WLAN
    if (PowerOn) {
        Dev->DadaLastMhiCtrlPostReset = WcnBarRead (Dev, MHI_CTRL);
        Dev->DadaLastMhiStatusPostReset = WcnBarRead (Dev, MHI_STATUS);
    }
#endif
}

static
UCHAR
WcnCrc8 (
    _In_reads_bytes_ (Length) const UCHAR *Data,
    _In_ ULONG Length
    )
{
    UCHAR Crc = 0;
    ULONG Index;
    ULONG Bit;

    /* crc8_populate_msb with polynomial x^2 + x + 1 (QCOM_PCIE_CRC8_POLYNOMIAL) */
    for (Index = 0; Index < Length; Index++) {
        Crc ^= Data[Index];
        for (Bit = 0; Bit < 8; Bit++) {
            Crc = (Crc & 0x80) ? (UCHAR)((Crc << 1) ^ 0x07) : (UCHAR)(Crc << 1);
        }
    }
    return Crc;
}

/* pcie-qcom qcom_pcie_config_sid_1_9_0 for the two iommu-map entries */
NTSTATUS
WcnPcieConfigSid (
    _In_ PWCN_DEVICE Dev
    )
{
    static const ULONG Map[2][2] = { { 0x0000, WCN_SID_BASE }, { WCN_EP_BDF, WCN_SID_BASE + 1 } };
    ULONG Index;
    ULONG Entry;
    ULONG Value;
    UCHAR Bdf[2];
    UCHAR Hash;
    UCHAR Current;

    if (Dev->Parf == NULL || Dev->ParfLength < PARF_BDF_TO_SID_CFG + 4) {
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    for (Entry = 0; Entry < 256; Entry++) {
        WRITE_REGISTER_ULONG ((volatile ULONG *)(Dev->Parf + PARF_BDF_TO_SID_TABLE + 4 * Entry), 0);
    }
    for (Index = 0; Index < RTL_NUMBER_OF (Map); Index++) {
        Bdf[0] = (UCHAR)(Map[Index][0] >> 8);
        Bdf[1] = (UCHAR)Map[Index][0];
        Hash = WcnCrc8 (Bdf, sizeof (Bdf));
        Value = READ_REGISTER_ULONG ((volatile ULONG *)(Dev->Parf + PARF_BDF_TO_SID_TABLE + 4 * Hash));
        while (Value != 0) {
            Current = Hash++;
            if ((Value & 0xFF) == 0) {
                WRITE_REGISTER_ULONG ((volatile ULONG *)(Dev->Parf + PARF_BDF_TO_SID_TABLE + 4 * Current), Value | Hash);
            }
            Value = READ_REGISTER_ULONG ((volatile ULONG *)(Dev->Parf + PARF_BDF_TO_SID_TABLE + 4 * Hash));
        }
        Value = (Map[Index][0] << 16) | ((Map[Index][1] - WCN_SID_BASE) << 8);
        WRITE_REGISTER_ULONG ((volatile ULONG *)(Dev->Parf + PARF_BDF_TO_SID_TABLE + 4 * Hash), Value);
    }

    Value = READ_REGISTER_ULONG ((volatile ULONG *)(Dev->Parf + PARF_BDF_TO_SID_CFG));
    WRITE_REGISTER_ULONG ((volatile ULONG *)(Dev->Parf + PARF_BDF_TO_SID_CFG), Value & ~PARF_BDF_TO_SID_BYPASS);

    return STATUS_SUCCESS;
}

#ifndef DADA_WLAN
static
BOOLEAN
WcnSmrOverlaps (
    _In_ ULONG Smr,
    _In_ ULONG Id,
    _In_ ULONG Mask
    )
{
    ULONG SmrMask = (Smr >> 16) & 0x7FFF;

    return (Smr & SMMU_SMR_VALID) != 0 && (((Smr ^ Id) & ~(SmrMask | Mask) & 0x7FFF) == 0);
}

/*
 * Route the PCIe0 streams (0x1400-0x1401, one SMR with mask 1) through the
 * context the UFS stream uses. Without a matching SMR the first WCN7861 DMA
 * read (BHI) is an unmatched-stream fault and the SoC drops to crash dump
 * mode (900E). Free slots are taken from the top so the touch driver, which
 * scans from the bottom, does not race for the same one.
 */
static
NTSTATUS
WcnSmmuSetupLocked (VOID)
{
    const ULONG Id = WCN_SID_BASE;
    const ULONG Mask = 0x1;
    const ULONG Wanted = SMMU_SMR_VALID | (Mask << 16) | Id;
    PHYSICAL_ADDRESS Physical;
    volatile ULONG *Smmu;
    ULONG Count;
    ULONG Slot;
    ULONG Smr;
    ULONG UfsS2cr = MAXULONG;
    ULONG Existing = MAXULONG;
    ULONG Free = MAXULONG;
    NTSTATUS Status = STATUS_SUCCESS;

    Physical.QuadPart = SMMU_BASE;
    Smmu = MmMapIoSpaceEx (Physical, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    if (Smmu == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    Count = READ_REGISTER_ULONG (&Smmu[SMMU_IDR0 / 4]) & 0xFF;
#ifdef DADA_WLAN
    if (Count > 127) Count = 127; /* Match the touch path's reliable emulated groups. */
#endif

    if (Count == 0 || Count > 256) {
        Status = STATUS_DEVICE_CONFIGURATION_ERROR;
        goto out;
    }

    for (Slot = 0; Slot < Count; Slot++) {
        Smr = READ_REGISTER_ULONG (&Smmu[SMMU_SMR (Slot) / 4]);
        if (WcnSmrOverlaps (Smr, SMMU_UFS_SID, 0) && UfsS2cr == MAXULONG) {
            UfsS2cr = READ_REGISTER_ULONG (&Smmu[SMMU_S2CR (Slot) / 4]);
        }
        if (WcnSmrOverlaps (Smr, Id, Mask)) {

            if (Existing != MAXULONG || Smr != Wanted) {
                Status = STATUS_DEVICE_CONFIGURATION_ERROR;
                goto out;
            }
            Existing = Slot;
        }
        if ((Smr & SMMU_SMR_VALID) == 0) {
            Free = Slot;
        }
    }

    if (UfsS2cr == MAXULONG || (UfsS2cr & 0x3) != 0) {

        Status = STATUS_NOT_FOUND;
        goto out;
    }
    if (Existing != MAXULONG) {
        if (READ_REGISTER_ULONG (&Smmu[SMMU_S2CR (Existing) / 4]) != UfsS2cr) {
            Status = STATUS_DEVICE_CONFIGURATION_ERROR;
        }
        goto out;
    }
    if (Free == MAXULONG) {
        Status = STATUS_INSUFFICIENT_RESOURCES;
        goto out;
    }

    if ((READ_REGISTER_ULONG (&Smmu[SMMU_SMR (Free) / 4]) & SMMU_SMR_VALID) != 0) {
        Status = STATUS_DEVICE_BUSY;
        goto out;
    }
    WRITE_REGISTER_ULONG (&Smmu[SMMU_S2CR (Free) / 4], UfsS2cr);
    WRITE_REGISTER_ULONG (&Smmu[SMMU_SMR (Free) / 4], Wanted);

    if (READ_REGISTER_ULONG (&Smmu[SMMU_SMR (Free) / 4]) != Wanted ||
        READ_REGISTER_ULONG (&Smmu[SMMU_S2CR (Free) / 4]) != UfsS2cr) {
        WRITE_REGISTER_ULONG (&Smmu[SMMU_SMR (Free) / 4], 0);
        Status = STATUS_IO_DEVICE_ERROR;
    }

out:
    MmUnmapIoSpace ((PVOID)Smmu, PAGE_SIZE);
    return Status;
}

NTSTATUS WcnSmmuSetup(VOID) {
    PLATFORM_LOCK_GUARD guard={0};NTSTATUS status=PlatformLockAcquire(&guard,TRUE);
    if(status!=STATUS_SUCCESS)return status;
    __try {
        status=WcnSmmuSetupLocked();
    }
    __finally {NTSTATUS released=PlatformLockRelease(&guard);if(NT_SUCCESS(status))status=released;}
    return status;
}
#else
#include "../dada-smmu/abi.h"
NTSTATUS WcnSmmuSetup(PWCN_DEVICE Dev)
{
    DECLARE_CONST_UNICODE_STRING(name, DADA_SMMU_DEVICE_NT_PATH);
    WDFIOTARGET target;
    NTSTATUS status = WdfIoTargetCreate(Dev->Device, WDF_NO_OBJECT_ATTRIBUTES, &target);
    if (!NT_SUCCESS(status)) return status;
    WDF_IO_TARGET_OPEN_PARAMS open;
    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&open, &name, GENERIC_READ | GENERIC_WRITE);
    open.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;
    for (ULONG attempt = 0u; attempt < 100u; attempt++) {
        status = WdfIoTargetOpen(target, &open);
        if (NT_SUCCESS(status)) break;
        if (status != STATUS_OBJECT_NAME_NOT_FOUND && status != STATUS_NO_SUCH_DEVICE && status != STATUS_DEVICE_NOT_READY) break;
        LARGE_INTEGER delay;
        delay.QuadPart = -1000000LL;
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
    }
    if (NT_SUCCESS(status)) {
        DSB_REQUEST request = {sizeof(request), DADA_SMMU_BROKER_VERSION};
        DSB_REPLY reply = {0}; ULONG_PTR bytes = 0;
        WDF_MEMORY_DESCRIPTOR input, output;
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&input, &request, sizeof(request));
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&output, &reply, sizeof(reply));
        WDF_REQUEST_SEND_OPTIONS options;
        WDF_REQUEST_SEND_OPTIONS_INIT(&options, WDF_REQUEST_SEND_OPTION_TIMEOUT);
        options.Timeout = WDF_REL_TIMEOUT_IN_SEC(2);
        status = WdfIoTargetSendIoctlSynchronously(target, NULL, DADA_SMMU_WLAN_IOCTL,
                                                  &input, &output, &options, &bytes);
        if (bytes == sizeof(reply) && reply.size == sizeof(reply) && reply.version == DADA_SMMU_BROKER_VERSION) {
            Dev->DadaSmmu = reply.snapshot;
            Dev->DadaDmaGuardReason = reply.snapshot.dma_guard_reason ? reply.snapshot.dma_guard_reason : reply.route_reason;
            if (NT_SUCCESS(status) && (Dev->DadaDmaGuardReason || reply.smr != 0x80011400u ||
                                       reply.s2cr != reply.snapshot.stream[0].s2cr)) status = STATUS_DEVICE_CONFIGURATION_ERROR;
        } else if (NT_SUCCESS(status)) {
            Dev->DadaDmaGuardReason = 40; status = STATUS_DEVICE_CONFIGURATION_ERROR;
        }
        WdfIoTargetClose(target);
    }
    WdfObjectDelete(target); return status;
}
#endif

/* =========================================================================
 * Xiaomi 15 (SM8750 / sun / dada) PCI0 CESTA autonomous L1.2 power control.
 * Exact sequences and CRM v2 offsets from live dada DT + pci-msm.c + crm-v2.c
 * + pcie-pdc.c + sun.c.
 * ========================================================================= */
#define CESTA_CRM_BASE_PHYS     0x01D01000ULL
#define CESTA_CRM_CRMC_PAGE     0x01D03000ULL /* CRMC starts at +0x800 */
#define CESTA_PCIE_SM_PHYS      0x01D07000ULL
#define CESTA_PCIE_PDC_PHYS     0x0B360000ULL
#define CESTA_TLMM_103_PHYS     0x0F167000ULL
#define CESTA_APPS_RSC_PHYS     0x16520000ULL

#define CESTA_PARF_L1SUB_TIMER  0x0180u
#define CESTA_PARF_L1SUB_RESET  0x80000000u
#define CESTA_PARF_CFG          0x2C48u
#define CESTA_PARF_CLKREQ_SEL   (1u << 0)
#define CESTA_PARF_TO_EXT_EN    (1u << 3)
#define CESTA_PARF_LEGACY_TO    (1u << 31)

#define CESTA_SM_BRANCH_OFF     0x1000u
#define CESTA_SM_PWR_CTRL_OFF   0x1040u
#define CESTA_SM_PWR_MASK_OFF   0x1048u
#define CESTA_SM_START_OFF      0x1090u

#define CESTA_CRM_PERF_ST0      0x0000u
#define CESTA_CRM_BW_PT_ST0     0x00B0u
#define CESTA_CRM_CHN_STRIDE    0x0014u
#define CESTA_CRM_RES_STRIDE    0x002Cu
#define CESTA_CRM_CHN_BUSY      0x0370u
#define CESTA_CRM_CHN_UPDATE    0x0374u
#define CESTA_CRMC_CURR_PERF    0x0824u /* +0x800 + 0x24 */

#define CESTA_PDC_IRQ_SEL_0     0x4800u
#define CESTA_PDC_IRQ_CFG_10    (0x0110u + 10u * 4u)
#define CESTA_PDC_FALLING_EN    (0x2u | (1u << 3))

#define CESTA_SN4_ADDR          0x00050020u
#define CESTA_BCM_UNVOTE        0x40000000u
#define CESTA_BCM_SN4_ACTIVE    0x60200080u
#define CESTA_BW_PT_ZERO        0x60000000u
#define CESTA_PERF_L1SS         1u
#define CESTA_PERF_GEN1         2u
#define CESTA_PERF_GEN3         4u
#define CESTA_SW1_BASE          0x13B0u
#define CESTA_SW1_BW_PT         0x0060u
#define CESTA_SW1_IRQ_CLR       0x0174u
#define CESTA_SW1_PT_TRIG       0x0270u

static const ULONG kCestaSmSeq[13] = {
    0x1C018081u, 0x70074002u, 0x50028000u, 0x28007003u,
    0x80804002u, 0x70021C01u, 0x18001802u, 0x70005000u,
    0x10004000u, 0x80814002u, 0x18001C01u, 0x1C018080u,
    0x00000100u
};
static const ULONG kCestaBranchSeq[7] = {
    0x00000004u, 0x0000001Cu, 0x00000024u, 0x0000002Cu,
    0x00000000u, 0x00000000u, 0x00000000u
};
/* sun.c pcie_crm_hw_0 nodes: 0=MC0, 1=SH0, 2=SH1(mask=1), 3=SN4, 4=IP0, 5=ACV */
/* Exact Stock Android pcie_crm_hw_drv_0 BW_PT votes (MC0, SH0, SH1, SN4, IP0, ACV):
 * IP0 MUST be 0x00000000 (no BIT29), ACV=0x60000000, active floor=0x60004001/0x60000001. */
static const ULONG kCestaBwPtActive[6] = {
    0x60004001u, 0x60004001u, 0x60000001u, 0x60004001u, 0x00000000u, 0x60000000u
};
static const ULONG kCestaBwPtSleep[6] = {
    0x60000000u, 0x60000000u, 0x60000000u, 0x60000000u, 0x00000000u, 0x60000000u
};

static __inline ULONG CestaRd (PUCHAR Base, ULONG Off) {
    return READ_REGISTER_ULONG ((volatile ULONG *)(Base + Off));
}
static __inline VOID CestaWr (PUCHAR Base, ULONG Off, ULONG Val) {
    WRITE_REGISTER_ULONG ((volatile ULONG *)(Base + Off), Val);
}

static BOOLEAN
CestaSwitchHwDrv0Locked (
    _In_ PWCN_DEVICE Dev,
    _In_ ULONG PerfSt0,
    _In_ ULONG PerfSt1,
    _In_ BOOLEAN BwSt0Active,
    _In_ BOOLEAN WaitCurrActive
    )
{
    PUCHAR Crm = Dev->CestaCrmBase;
    ULONG Upd = CestaRd (Crm, CESTA_CRM_CHN_UPDATE);
    ULONG Ch = (Upd & 1u) ? 1u : 0u;
    ULONG Bit = 1u << Ch;

    CestaWr (Crm, CESTA_CRM_PERF_ST0 + 0u + Ch * CESTA_CRM_CHN_STRIDE, PerfSt0 & 7u);
    CestaWr (Crm, CESTA_CRM_PERF_ST0 + 4u + Ch * CESTA_CRM_CHN_STRIDE, PerfSt1 & 7u);
    for (ULONG n = 0; n < 6u; n++) {
        ULONG st0 = BwSt0Active ? kCestaBwPtActive[n] : kCestaBwPtSleep[n];
        ULONG st1 = kCestaBwPtActive[n];
        CestaWr (Crm, CESTA_CRM_BW_PT_ST0 + 0u + Ch * CESTA_CRM_CHN_STRIDE + n * CESTA_CRM_RES_STRIDE, st0);
        CestaWr (Crm, CESTA_CRM_BW_PT_ST0 + 4u + Ch * CESTA_CRM_CHN_STRIDE + n * CESTA_CRM_RES_STRIDE, st1);
    }
    KeMemoryBarrier ();
    CestaWr (Crm, CESTA_CRM_CHN_UPDATE, Bit);
    KeMemoryBarrier ();

    BOOLEAN Switched = FALSE;
    for (ULONG i = 0; i < 200u; i++) {
        if ((CestaRd (Crm, CESTA_CRM_CHN_BUSY) & Bit) == Bit) {
            Switched = TRUE;
            break;
        }
        KeStallExecutionProcessor (50);
    }
    if (Switched && WaitCurrActive && Dev->CestaCrmCPage) {
        for (ULONG i = 0; i < 400u; i++) {
            if ((CestaRd (Dev->CestaCrmCPage, CESTA_CRMC_CURR_PERF) & 7u) >= 2u) {
                break;
            }
            KeStallExecutionProcessor (25);
        }
    }
    return Switched;
}

static BOOLEAN
CestaAppsRscWriteBcm (
    _In_ ULONG Addr,
    _In_ ULONG Val
    )
{
    if (KeGetCurrentIrql () != PASSIVE_LEVEL) {
        return FALSE;
    }
    UNICODE_STRING EvName;
    RtlInitUnicodeString (&EvName, L"\\Device\\AnyLaySys.AppsRsc.Drv2.Serialization.v1");
    KeEnterCriticalRegion ();
    HANDLE hEv = NULL;
    PKEVENT Ev = IoCreateSynchronizationEvent (&EvName, &hEv);
    if (!Ev) {
        KeLeaveCriticalRegion ();
        return FALSE;
    }
    LARGE_INTEGER To;
    To.QuadPart = -500000LL; /* 50 ms */
    if (KeWaitForSingleObject (Ev, Executive, KernelMode, FALSE, &To) != STATUS_SUCCESS) {
        ZwClose (hEv);
        KeLeaveCriticalRegion ();
        return FALSE;
    }

    BOOLEAN Ok = FALSE;
    PHYSICAL_ADDRESS Pa;
    Pa.QuadPart = CESTA_APPS_RSC_PHYS;
    PUCHAR Rsc = (PUCHAR)MmMapIoSpaceEx (Pa, 0x3000, PAGE_READWRITE | PAGE_NOCACHE);
    if (Rsc) {
        ULONG Slot = MAXULONG, Base = 0;
        for (ULONG t = 0; t < 3u; t++) {
            ULONG b = 0x0D00u + t * 0x2A0u;
            if (!CestaRd (Rsc, b + 0x24u) && !CestaRd (Rsc, b + 0x2Cu) &&
                !CestaRd (Rsc, b + 0x20u) && !(CestaRd (Rsc, 0x0D04u) & (1u << t))) {
                Slot = t;
                Base = b;
                break;
            }
        }
        if (Slot != MAXULONG) {
            ULONG Irq = CestaRd (Rsc, 0x0D00u);
            ULONG Bit = 1u << Slot;
            CestaWr (Rsc, 0x0D00u, Irq & ~Bit);
            CestaWr (Rsc, Base + 0x34u, 0x10108u);
            CestaWr (Rsc, Base + 0x38u, Addr);
            CestaWr (Rsc, Base + 0x3Cu, Val);
            CestaWr (Rsc, Base + 0x20u, 1u);
            CestaWr (Rsc, Base + 0x2Cu, 1u);
            CestaWr (Rsc, Base + 0x24u, (1u << 16));
            CestaWr (Rsc, Base + 0x24u, (1u << 16) | (1u << 24));
            for (ULONG i = 0; i < 1000u; i++) {
                if ((CestaRd (Rsc, Base + 0x40u) & 0x10100u) == 0x10100u) {
                    Ok = TRUE;
                    break;
                }
                KeStallExecutionProcessor (10);
            }
            CestaWr (Rsc, Base + 0x24u, (1u << 16));
            CestaWr (Rsc, Base + 0x24u, 0u);
            CestaWr (Rsc, Base + 0x2Cu, 0u);
            CestaWr (Rsc, Base + 0x20u, 0u);
            CestaWr (Rsc, 0x0D08u, Bit);
            CestaWr (Rsc, 0x0D00u, Irq);
        }
        MmUnmapIoSpace (Rsc, 0x3000);
    }

    KeSetEvent (Ev, IO_NO_INCREMENT, FALSE);
    ZwClose (hEv);
    KeLeaveCriticalRegion ();
    return Ok;
}

static VOID
CestaClearSwDrv1 (
    _In_ PUCHAR CrmBase
    )
{
    for (ULONG n = 0; n < 16u; n++) {
        ULONG off = CESTA_SW1_BASE + CESTA_SW1_BW_PT + n * 0x10u;
        CestaWr (CrmBase, off + 0u, CESTA_BW_PT_ZERO);
        CestaWr (CrmBase, off + 4u, CESTA_BW_PT_ZERO);
        CestaWr (CrmBase, off + 8u, CESTA_BW_PT_ZERO);
    }
    KeMemoryBarrier ();
    CestaWr (CrmBase, CESTA_SW1_BASE + CESTA_SW1_PT_TRIG, 1u);
    KeStallExecutionProcessor (5);
    CestaWr (CrmBase, CESTA_SW1_BASE + CESTA_SW1_PT_TRIG, 0u);
    KeStallExecutionProcessor (200);
    CestaWr (CrmBase, CESTA_SW1_BASE + CESTA_SW1_IRQ_CLR, 1u);
}

VOID
WcnPcieCestaEnsureInit (
    _In_ PWCN_DEVICE Dev
    )
{
    if (!Dev || !Dev->EnablePcieCesta || Dev->CestaReady || !Dev->Parf ||
        !Dev->PcieAspmRestored || !Dev->PcieL1ssRestored || KeGetCurrentIrql () != PASSIVE_LEVEL) {
        return;
    }

    PHYSICAL_ADDRESS Pa;
    if (!Dev->CestaCrmBase) {
        Pa.QuadPart = CESTA_CRM_BASE_PHYS;
        Dev->CestaCrmBase = (PUCHAR)MmMapIoSpaceEx (Pa, 0x2000, PAGE_READWRITE | PAGE_NOCACHE);
    }
    if (!Dev->CestaCrmCPage) {
        Pa.QuadPart = CESTA_CRM_CRMC_PAGE;
        Dev->CestaCrmCPage = (PUCHAR)MmMapIoSpaceEx (Pa, 0x1000, PAGE_READONLY | PAGE_NOCACHE);
    }
    if (!Dev->CestaSm) {
        Pa.QuadPart = CESTA_PCIE_SM_PHYS;
        Dev->CestaSm = (PUCHAR)MmMapIoSpaceEx (Pa, 0x2000, PAGE_READWRITE | PAGE_NOCACHE);
    }
    if (!Dev->CestaPdc) {
        Pa.QuadPart = CESTA_PCIE_PDC_PHYS;
        Dev->CestaPdc = (PUCHAR)MmMapIoSpaceEx (Pa, 0x5000, PAGE_READWRITE | PAGE_NOCACHE);
    }
    if (!Dev->CestaTlmm) {
        Pa.QuadPart = CESTA_TLMM_103_PHYS;
        Dev->CestaTlmm = (PUCHAR)MmMapIoSpaceEx (Pa, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    }
    if (!Dev->CestaCrmBase || !Dev->CestaCrmCPage || !Dev->CestaSm || !Dev->CestaPdc) {
        return;
    }

    /* 0. Clear any stale SW_DRV1 (0x01D023B0) BW_PT votes (0xA0000001) so CRMB_PT
     *    can drop cleanly to 0x60000000 in L1.2 (idempotent if UEFI already cleared it). */
    CestaClearSwDrv1 (Dev->CestaCrmBase);

    /* 1. Ensure PCIE_SM 13+7 sequence is loaded and started (skip reload if UEFI already started it) */
    if ((CestaRd (Dev->CestaSm, CESTA_SM_START_OFF) & 1u) == 0u) {
        CestaWr (Dev->CestaSm, CESTA_SM_PWR_CTRL_OFF, 0u);
        CestaWr (Dev->CestaSm, CESTA_SM_PWR_MASK_OFF, 0u);
        for (ULONG i = 0; i < 13u; i++) {
            CestaWr (Dev->CestaSm, i * 4u, kCestaSmSeq[i]);
        }
        for (ULONG i = 0; i < 7u; i++) {
            CestaWr (Dev->CestaSm, CESTA_SM_BRANCH_OFF + i * 4u, kCestaBranchSeq[i]);
        }
        KeMemoryBarrier ();
        CestaWr (Dev->CestaSm, CESTA_SM_START_OFF, CestaRd (Dev->CestaSm, CESTA_SM_START_OFF) | 1u);
        KeMemoryBarrier ();
    }

    /* 2. Switch PCIE_CRM HW_DRV0 into D0_STATE (Gen1 ST0=2, ST1=2, BW_PT=ACTIVE) and verify CURR >= 2 */
    KIRQL OldIrql;
    KeAcquireSpinLock (&Dev->CestaLock, &OldIrql);
    BOOLEAN Ok = CestaSwitchHwDrv0Locked (Dev, CESTA_PERF_GEN1, CESTA_PERF_GEN1, TRUE, TRUE);
    ULONG Cur = CestaRd (Dev->CestaCrmCPage, CESTA_CRMC_CURR_PERF) & 7u;
    KeReleaseSpinLock (&Dev->CestaLock, OldIrql);
    if (!Ok || Cur < 2u) {
        return;
    }

    /* 3. Match Android msm_pcie_parf_cesta_config(): route CLKREQ/TO to CESTA,
     *    but KEEP PARF_L1SUB_TIMER = 0 and PCIE_PDC disabled while in D0_STATE!
     *    (They are armed ONLY inside WcnPcieCestaSetDrv(TRUE) and disarmed on FALSE.) */
    CestaWr (Dev->Parf, CESTA_PARF_L1SUB_TIMER, 0u);
    ULONG Pcfg = CestaRd (Dev->Parf, CESTA_PARF_CFG);
    Pcfg &= ~CESTA_PARF_LEGACY_TO;
    CestaWr (Dev->Parf, CESTA_PARF_CFG, Pcfg | CESTA_PARF_CLKREQ_SEL | CESTA_PARF_TO_EXT_EN);
    KeMemoryBarrier ();

    /* 4. Drop HLOS static SN4 vote if UEFI hadn't already omitted it */
    (VOID)CestaAppsRscWriteBcm (CESTA_SN4_ADDR, CESTA_BCM_UNVOTE);

    Dev->CestaReady = TRUE;
}

VOID
WcnPcieCestaSetDrv (
    _In_ PWCN_DEVICE Dev,
    _In_ BOOLEAN EnterDrv
    )
{
    if (!Dev || !Dev->CestaReady || !Dev->CestaCrmBase) {
        return;
    }
    if (EnterDrv) {
        if (!Dev->EnablePcieCesta) {
            return;
        }
        if (Dev->EnablePcieCesta == 1u && InterlockedCompareExchange (&Dev->DisplayOn, 0, 0) != 0) {
            return;
        }
        if (InterlockedCompareExchange (&Dev->CestaInDrv, 0, 0) != 0) {
            return;
        }
    } else {
        if (InterlockedCompareExchange (&Dev->CestaInDrv, 0, 0) == 0) {
            return;
        }
    }

    KIRQL OldIrql;
    KeAcquireSpinLock (&Dev->CestaLock, &OldIrql);
    if (EnterDrv) {
        if (InterlockedCompareExchange (&Dev->CestaInDrv, 0, 0) == 0) {
            /* Guard against SW_DRV1 (0x01D023B0) reverting to 0xA0000001 (which holds
             * ACV=1 & IP0=1 in CRMB_PT and blocks ddr/cxsd/aosd even during L1.2!). */
            if (CestaRd (Dev->CestaCrmBase, CESTA_SW1_BASE + CESTA_SW1_BW_PT) != 0x20000000u ||
                CestaRd (Dev->CestaCrmBase, CESTA_SW1_BASE + CESTA_SW1_BW_PT + 4u * 0x10u) != 0x20000000u ||
                CestaRd (Dev->CestaCrmBase, CESTA_SW1_BASE + CESTA_SW1_BW_PT + 5u * 0x10u) != 0x20000000u) {
                CestaClearSwDrv1 (Dev->CestaCrmBase);
            }
            /* Match Stock Android msm_pcie_cesta_enable_drv() + 2-step CRM switch:
             * 1. Arm L1SS timeout + TLMM GPIO 103 wake BIT(7) + PCIE_PDC (64, 0xA).
             * 2. Step 1 switch: PERF_OL ST0=1 (L1SS), ST1=Gen1, BW_PT ST0=ACTIVE, ST1=ACTIVE.
             * 3. Step 2 switch: PERF_OL ST0=1 (L1SS), ST1=Gen1, BW_PT ST0=ZERO,   ST1=ACTIVE. */
            if (Dev->Parf) {
                CestaWr (Dev->Parf, CESTA_PARF_L1SUB_TIMER, CESTA_PARF_L1SUB_RESET);
                KeMemoryBarrier ();
                CestaWr (Dev->Parf, CESTA_PARF_L1SUB_TIMER, CESTA_PARF_L1SUB_RESET | (5000u * 20u));
            }
            if (Dev->CestaTlmm) {
                CestaWr (Dev->CestaTlmm, 0x08u, CestaRd (Dev->CestaTlmm, 0x08u) | (1u << 7));
            }
            if (Dev->CestaPdc) {
                CestaWr (Dev->CestaPdc, CESTA_PDC_IRQ_SEL_0, 64u);
                CestaWr (Dev->CestaPdc, CESTA_PDC_IRQ_CFG_10, CESTA_PDC_FALLING_EN);
            }
            KeMemoryBarrier ();
            if (CestaSwitchHwDrv0Locked (Dev, CESTA_PERF_L1SS, CESTA_PERF_GEN1, TRUE, FALSE) &&
                CestaSwitchHwDrv0Locked (Dev, CESTA_PERF_L1SS, CESTA_PERF_GEN1, FALSE, FALSE)) {
                InterlockedExchange (&Dev->CestaInDrv, 1);
                Dev->CestaDrvEntries++;
            } else {
                (VOID)CestaSwitchHwDrv0Locked (Dev, CESTA_PERF_GEN1, CESTA_PERF_GEN1, TRUE, TRUE);
                if (Dev->Parf) {
                    CestaWr (Dev->Parf, CESTA_PARF_L1SUB_TIMER, 0u);
                }
                if (Dev->CestaTlmm) {
                    CestaWr (Dev->CestaTlmm, 0x08u, CestaRd (Dev->CestaTlmm, 0x08u) & ~(1u << 7));
                }
                if (Dev->CestaPdc) {
                    CestaWr (Dev->CestaPdc, CESTA_PDC_IRQ_CFG_10, 0x2u);
                    CestaWr (Dev->CestaPdc, CESTA_PDC_IRQ_SEL_0, 0u);
                }
            }
        }
    } else {
        if (InterlockedCompareExchange (&Dev->CestaInDrv, 0, 0) != 0) {
            /* Match Stock Android reverse 2-step wake:
             * 1. Step 1 switch: BW_PT ST0=ACTIVE (PERF_OL ST0 stays 1).
             * 2. Step 2 switch: PERF_OL ST0=Gen1 (wait CURR >= 2).
             * 3. Disarm L1SS timer + PCIE_PDC + TLMM GPIO 103 wake BIT(7). */
            (VOID)CestaSwitchHwDrv0Locked (Dev, CESTA_PERF_L1SS, CESTA_PERF_GEN1, TRUE, FALSE);
            (VOID)CestaSwitchHwDrv0Locked (Dev, CESTA_PERF_GEN1, CESTA_PERF_GEN1, TRUE, TRUE);
            if (Dev->Parf) {
                CestaWr (Dev->Parf, CESTA_PARF_L1SUB_TIMER, 0u);
            }
            if (Dev->CestaTlmm) {
                CestaWr (Dev->CestaTlmm, 0x08u, CestaRd (Dev->CestaTlmm, 0x08u) & ~(1u << 7));
            }
            if (Dev->CestaPdc) {
                CestaWr (Dev->CestaPdc, CESTA_PDC_IRQ_CFG_10, 0x2u);
                CestaWr (Dev->CestaPdc, CESTA_PDC_IRQ_SEL_0, 0u);
            }
            KeMemoryBarrier ();
            InterlockedExchange (&Dev->CestaInDrv, 0);
            Dev->CestaDrvExits++;
        }
    }
    KeReleaseSpinLock (&Dev->CestaLock, OldIrql);
}

VOID
WcnPcieCestaCleanup (
    _In_ PWCN_DEVICE Dev
    )
{
    if (!Dev) {
        return;
    }
    if (Dev->CestaReady) {
        WcnPcieCestaSetDrv (Dev, FALSE);
        (VOID)CestaAppsRscWriteBcm (CESTA_SN4_ADDR, CESTA_BCM_SN4_ACTIVE);
        if (Dev->Parf) {
            CestaWr (Dev->Parf, CESTA_PARF_L1SUB_TIMER, 0u);
            ULONG Pcfg = CestaRd (Dev->Parf, CESTA_PARF_CFG);
            CestaWr (Dev->Parf, CESTA_PARF_CFG, (Pcfg & ~(CESTA_PARF_CLKREQ_SEL | CESTA_PARF_TO_EXT_EN)) | CESTA_PARF_LEGACY_TO);
        }
        if (Dev->CestaPdc) {
            CestaWr (Dev->CestaPdc, CESTA_PDC_IRQ_CFG_10, 0x2u);
            CestaWr (Dev->CestaPdc, CESTA_PDC_IRQ_SEL_0, 0u);
        }
        Dev->CestaReady = FALSE;
    }
    if (Dev->CestaTlmm) { MmUnmapIoSpace (Dev->CestaTlmm, PAGE_SIZE); Dev->CestaTlmm = NULL; }
    if (Dev->CestaPdc) { MmUnmapIoSpace (Dev->CestaPdc, 0x5000); Dev->CestaPdc = NULL; }
    if (Dev->CestaSm) { MmUnmapIoSpace (Dev->CestaSm, 0x2000); Dev->CestaSm = NULL; }
    if (Dev->CestaCrmCPage) { MmUnmapIoSpace (Dev->CestaCrmCPage, 0x1000); Dev->CestaCrmCPage = NULL; }
    if (Dev->CestaCrmBase) { MmUnmapIoSpace (Dev->CestaCrmBase, 0x2000); Dev->CestaCrmBase = NULL; }
}

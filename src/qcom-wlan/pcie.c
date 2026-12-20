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
    return READ_REGISTER_ULONG ((volatile ULONG *)(Dev->Bar + Offset));
}

VOID
WcnBarWrite (
    _In_ PWCN_DEVICE Dev,
    _In_ ULONG Offset,
    _In_ ULONG Value
    )
{
    WRITE_REGISTER_ULONG ((volatile ULONG *)(Dev->Bar + Offset), Value);
}

ULONG
WcnCfgRead (
    _In_ PWCN_DEVICE Dev,
    _In_ ULONG Offset
    )
{
    return READ_REGISTER_ULONG ((volatile ULONG *)(Dev->Config + Offset));
}

VOID
WcnCfgWrite (
    _In_ PWCN_DEVICE Dev,
    _In_ ULONG Offset,
    _In_ ULONG Value
    )
{
    WRITE_REGISTER_ULONG ((volatile ULONG *)(Dev->Config + Offset), Value);
}

ULONG
WcnDbiRead (
    _In_ PWCN_DEVICE Dev,
    _In_ ULONG Offset
    )
{
    return READ_REGISTER_ULONG ((volatile ULONG *)(Dev->Dbi + Offset));
}

VOID
WcnDbiWrite (
    _In_ PWCN_DEVICE Dev,
    _In_ ULONG Offset,
    _In_ ULONG Value
    )
{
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
    WcnSleep (10);
    Value &= ~1UL;
    WcnWrite (Dev, WCN_SOC_GLOBAL_RESET, Value);
    (VOID)WcnRead (Dev, WCN_SOC_GLOBAL_RESET);
    WcnSleep (10);
    Value = WcnRead (Dev, WCN_SOC_GLOBAL_RESET);

    /* the window register is cleared by the global reset */
    WcnBarWrite (Dev, WCN_WINDOW_REG, WCN_WINDOW_ENABLE | Dev->Window);
    (VOID)WcnBarRead (Dev, WCN_WINDOW_REG);

    WcnBarWrite (Dev, MHI_CTRL, MHI_CTRL_RESET);
    WcnSleep (10);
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

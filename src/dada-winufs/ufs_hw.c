/* SPDX-License-Identifier: GPL-2.0-only */
/* SM8750 UFSHCI 4.0 Legacy-UTRL hardware transport for dada-winufs. */

#include "winufs.h"

ULONG WinUfsReadReg(PWINUFS_EXT Ext, ULONG Offset)
{
    return StorPortReadRegisterUlong(Ext, (PULONG)(Ext->MmioBase + Offset));
}

VOID WinUfsWriteReg(PWINUFS_EXT Ext, ULONG Offset, ULONG Value)
{
    StorPortWriteRegisterUlong(Ext, (PULONG)(Ext->MmioBase + Offset), Value);
}

static BOOLEAN WinUfsWaitReg(PWINUFS_EXT Ext, ULONG Offset, ULONG Mask, ULONG Expected, ULONG TimeoutMs)
{
    ULONG i;
    ULONG steps = TimeoutMs * 20U; /* 50 us per step */
    for (i = 0; i <= steps; i++) {
        if ((WinUfsReadReg(Ext, Offset) & Mask) == Expected) {
            return TRUE;
        }
        StorPortStallExecution(50);
    }
    return FALSE;
}

static BOOLEAN WinUfsSendUic(PWINUFS_EXT Ext, ULONG Cmd, ULONG Arg1, ULONG Arg2, ULONG Arg3)
{
    if (!WinUfsWaitReg(Ext, UFS_REG_CONTROLLER_STATUS, UFS_HCS_UIC_READY, UFS_HCS_UIC_READY, 100)) {
        return FALSE;
    }
    WinUfsWriteReg(Ext, UFS_REG_INTERRUPT_STATUS, UFS_INT_UIC_COMMAND_COMPLETE | UFS_INT_UIC_LINK_STARTUP);
    WinUfsWriteReg(Ext, UFS_REG_UIC_ARG1, Arg1);
    WinUfsWriteReg(Ext, UFS_REG_UIC_ARG2, Arg2);
    WinUfsWriteReg(Ext, UFS_REG_UIC_ARG3, Arg3);
    WinUfsWriteReg(Ext, UFS_REG_UIC_COMMAND, Cmd);

    if (!WinUfsWaitReg(Ext, UFS_REG_INTERRUPT_STATUS,
                       UFS_INT_UIC_COMMAND_COMPLETE, UFS_INT_UIC_COMMAND_COMPLETE, 500)) {
        return FALSE;
    }
    WinUfsWriteReg(Ext, UFS_REG_INTERRUPT_STATUS, UFS_INT_UIC_COMMAND_COMPLETE);
    return (WinUfsReadReg(Ext, UFS_REG_UIC_ARG2) & UFS_UIC_RESULT_MASK) == 0U;
}

static uint64_t WinUfsUcdPhys(PWINUFS_EXT Ext, ULONG Slot)
{
    return Ext->DmaPhysBase + sizeof(WINUFS_DMA_HEADER) + ((uint64_t)Slot * sizeof(WINUFS_UCD));
}

uint64_t WinUfsBouncePhys(PWINUFS_EXT Ext, ULONG Slot)
{
    return WinUfsUcdPhys(Ext, Slot) + offsetof(WINUFS_UCD, Bounce);
}

VOID WinUfsProgramCryptoReadUtrd(
    PWINUFS_EXT Ext,
    ULONG Slot,
    uint64_t PhysBlock4K,
    uint32_t BlockCount4K,
    uint8_t KeySlot,
    uint64_t Dun,
    ULONG PrdtCount)
{
    UFS_UTRD *utrd = &Ext->DmaHeader->Utrd[Slot];
    WINUFS_UCD *ucd = &Ext->Ucds[Slot];
    uint64_t physLba = Ext->UserdataStartLba + PhysBlock4K;
    ULONG wireType = (Ext->HciVersion == UFS_HCI_VERSION_10 || Ext->HciVersion == UFS_HCI_VERSION_11)
                         ? UFS_UTP_CMD_SCSI
                         : UFS_UTP_CMD_NATIVE;

    RtlZeroMemory(utrd, sizeof(*utrd));
    RtlZeroMemory(ucd->CmdUpiu, 32);
    RtlZeroMemory(ucd->RspUpiu, 64);

    utrd->Header[3] = (uint8_t)((wireType << 4) | (UFS_UTP_DIR_DEVICE_TO_HOST << 1) | 0x01U);
    utrd->Header[8] = UFS_OCS_INVALID;
    if (KeySlot != WINUFS_INVALID_SLOT) {
        uint32_t dunLo = (uint32_t)(Dun & 0xFFFFFFFFULL);
        uint32_t dunHi = (uint32_t)(Dun >> 32);
        utrd->Header[0] = KeySlot;
        utrd->Header[2] = UFS_UTRD_CRYPTO_ENABLE;
        RtlCopyMemory(&utrd->Header[4], &dunLo, 4U);
        RtlCopyMemory(&utrd->Header[12], &dunHi, 4U);
    }
    utrd->CommandDescBase = WinUfsUcdPhys(Ext, Slot);
    utrd->ResponseUpiuLength = (uint16_t)(WINUFS_RSP_UPIU_SIZE / 4U);
    utrd->ResponseUpiuOffset = (uint16_t)(WINUFS_UCD_RSP_OFFSET / 4U);
    utrd->PrdtLength = (uint16_t)PrdtCount;
    utrd->PrdtOffset = (uint16_t)(WINUFS_UCD_PRDT_OFFSET / 4U);

    ucd->CmdUpiu[0] = UFS_UPIU_COMMAND;
    ucd->CmdUpiu[1] = UFS_UPIU_FLAG_READ;
    ucd->CmdUpiu[2] = (uint8_t)Ext->Handoff.Lun;
    ucd->CmdUpiu[3] = (uint8_t)Slot;
    ucd->CmdUpiu[4] = 0;
    UfsWriteBe32(&ucd->CmdUpiu[12], BlockCount4K * 4096U);
    ucd->CmdUpiu[16] = SCSIOP_READ16;
    UfsWriteBe32(&ucd->CmdUpiu[18], (uint32_t)(physLba >> 32));
    UfsWriteBe32(&ucd->CmdUpiu[22], (uint32_t)(physLba & 0xFFFFFFFFULL));
    UfsWriteBe32(&ucd->CmdUpiu[26], BlockCount4K);
}

VOID WinUfsProgramCryptoWriteUtrd(
    PWINUFS_EXT Ext,
    ULONG Slot,
    uint64_t PhysBlock4K,
    uint32_t BlockCount4K,
    uint8_t KeySlot,
    uint64_t Dun,
    ULONG PrdtCount)
{
    UFS_UTRD *utrd = &Ext->DmaHeader->Utrd[Slot];
    WINUFS_UCD *ucd = &Ext->Ucds[Slot];
    uint64_t physLba = Ext->UserdataStartLba + PhysBlock4K;
    ULONG wireType = (Ext->HciVersion == UFS_HCI_VERSION_10 || Ext->HciVersion == UFS_HCI_VERSION_11)
                         ? UFS_UTP_CMD_SCSI
                         : UFS_UTP_CMD_NATIVE;

    RtlZeroMemory(utrd, sizeof(*utrd));
    RtlZeroMemory(ucd->CmdUpiu, 32);
    RtlZeroMemory(ucd->RspUpiu, 64);

    utrd->Header[3] = (uint8_t)((wireType << 4) | (UFS_UTP_DIR_HOST_TO_DEVICE << 1) | 0x01U);
    utrd->Header[8] = UFS_OCS_INVALID;
    if (KeySlot != WINUFS_INVALID_SLOT) {
        uint32_t dunLo = (uint32_t)(Dun & 0xFFFFFFFFULL);
        uint32_t dunHi = (uint32_t)(Dun >> 32);
        utrd->Header[0] = KeySlot;
        utrd->Header[2] = UFS_UTRD_CRYPTO_ENABLE;
        RtlCopyMemory(&utrd->Header[4], &dunLo, 4U);
        RtlCopyMemory(&utrd->Header[12], &dunHi, 4U);
    }
    utrd->CommandDescBase = WinUfsUcdPhys(Ext, Slot);
    utrd->ResponseUpiuLength = (uint16_t)(WINUFS_RSP_UPIU_SIZE / 4U);
    utrd->ResponseUpiuOffset = (uint16_t)(WINUFS_UCD_RSP_OFFSET / 4U);
    utrd->PrdtLength = (uint16_t)PrdtCount;
    utrd->PrdtOffset = (uint16_t)(WINUFS_UCD_PRDT_OFFSET / 4U);

    ucd->CmdUpiu[0] = UFS_UPIU_COMMAND;
    ucd->CmdUpiu[1] = UFS_UPIU_FLAG_WRITE;
    ucd->CmdUpiu[2] = (uint8_t)Ext->Handoff.Lun;
    ucd->CmdUpiu[3] = (uint8_t)Slot;
    ucd->CmdUpiu[4] = 0;
    UfsWriteBe32(&ucd->CmdUpiu[12], BlockCount4K * 4096U);
    ucd->CmdUpiu[16] = SCSIOP_WRITE16;
    UfsWriteBe32(&ucd->CmdUpiu[18], (uint32_t)(physLba >> 32));
    UfsWriteBe32(&ucd->CmdUpiu[22], (uint32_t)(physLba & 0xFFFFFFFFULL));
    UfsWriteBe32(&ucd->CmdUpiu[26], BlockCount4K);
}

BOOLEAN WinUfsPollSingleSlot(PWINUFS_EXT Ext, ULONG Slot, ULONG TimeoutMs)
{
    if (!WinUfsWaitReg(Ext, UFS_REG_UTRL_DOORBELL, (1U << Slot), 0U, TimeoutMs)) {
        return FALSE;
    }
    WinUfsDmaRmb();
    WinUfsWriteReg(Ext, UFS_REG_INTERRUPT_STATUS, UFS_INT_UTP_TRANSFER_COMPLETE);
    return TRUE;
}

/* Synchronous polled 4 KiB ICE read on slot 0 (called only during WinUfsHwInit with IRQ masked). */
BOOLEAN WinUfsReadBlockPolled(
    PWINUFS_EXT Ext,
    uint64_t PhysBlock4K,
    uint8_t KeySlot,
    uint64_t Dun,
    uint8_t Out[4096])
{
    UFS_UTRD *utrd = &Ext->DmaHeader->Utrd[0];
    WINUFS_UCD *ucd = &Ext->Ucds[0];

    if (!Ext->HandoffValid || PhysBlock4K >= Ext->UserdataNumLbas) {
        return FALSE;
    }

    ucd->Prdt[0].Address = WinUfsBouncePhys(Ext, 0);
    ucd->Prdt[0].Reserved = 0;
    ucd->Prdt[0].Size = 4096U - 1U;
    WinUfsProgramCryptoReadUtrd(Ext, 0, PhysBlock4K, 1U, KeySlot, Dun, 1U);

    WinUfsWriteReg(Ext, UFS_REG_INTERRUPT_STATUS, UFS_INT_UTP_TRANSFER_COMPLETE);
    WinUfsDmaWmb();
    WinUfsWriteReg(Ext, UFS_REG_UTRL_DOORBELL, 1U);

    if (!WinUfsPollSingleSlot(Ext, 0, 500)) {
        WinUfsWriteReg(Ext, UFS_REG_UTRL_CLEAR, ~1U);
        (void)WinUfsWaitReg(Ext, UFS_REG_UTRL_DOORBELL, 1U, 0U, 200);
        return FALSE;
    }

    if (utrd->Header[8] != UFS_OCS_SUCCESS ||
        ucd->RspUpiu[6] != 0U ||
        ucd->RspUpiu[7] != SCSISTAT_GOOD) {
        return FALSE;
    }

    RtlCopyMemory(Out, ucd->Bounce, 4096U);
    return TRUE;
}

static BOOLEAN WinUfsSendNopOutPolled(PWINUFS_EXT Ext)
{
    UFS_UTRD *utrd = &Ext->DmaHeader->Utrd[0];
    WINUFS_UCD *ucd = &Ext->Ucds[0];
    uint64_t ucdPhys = WinUfsUcdPhys(Ext, 0);
    ULONG wireType;
    ULONG attempt;

    wireType = (Ext->HciVersion == UFS_HCI_VERSION_10 || Ext->HciVersion == UFS_HCI_VERSION_11)
                   ? UFS_UTP_CMD_DEVICE_MANAGEMENT
                   : UFS_UTP_CMD_NATIVE;

    for (attempt = 0; attempt < 6; attempt++) {
        RtlZeroMemory(utrd, sizeof(*utrd));
        RtlZeroMemory(ucd->CmdUpiu, 64);
        RtlZeroMemory(ucd->RspUpiu, 64);

        utrd->Header[3] = (uint8_t)((wireType << 4) | (UFS_UTP_DIR_NONE << 1));
        utrd->Header[8] = UFS_OCS_INVALID;
        utrd->CommandDescBase = ucdPhys;
        utrd->ResponseUpiuLength = (uint16_t)(WINUFS_RSP_UPIU_SIZE / 4U);
        utrd->ResponseUpiuOffset = (uint16_t)(WINUFS_UCD_RSP_OFFSET / 4U);
        utrd->PrdtLength = 0;
        utrd->PrdtOffset = (uint16_t)(WINUFS_UCD_PRDT_OFFSET / 4U);

        ucd->CmdUpiu[0] = UFS_UPIU_NOP_OUT;
        ucd->CmdUpiu[3] = 0; /* task tag */

        WinUfsWriteReg(Ext, UFS_REG_INTERRUPT_STATUS, UFS_INT_UTP_TRANSFER_COMPLETE);
        WinUfsDmaWmb();
        WinUfsWriteReg(Ext, UFS_REG_UTRL_DOORBELL, 1U);

        if (WinUfsWaitReg(Ext, UFS_REG_UTRL_DOORBELL, 1U, 0U, 200)) {
            WinUfsDmaRmb();
            WinUfsWriteReg(Ext, UFS_REG_INTERRUPT_STATUS, UFS_INT_UTP_TRANSFER_COMPLETE);
            if (utrd->Header[8] == UFS_OCS_SUCCESS &&
                (ucd->RspUpiu[0] & UFS_UPIU_TRANSACTION_MASK) == UFS_UPIU_NOP_IN) {
                return TRUE;
            }
        } else {
            WinUfsWriteReg(Ext, UFS_REG_UTRL_CLEAR, ~1U);
            (void)WinUfsWaitReg(Ext, UFS_REG_UTRL_DOORBELL, 1U, 0U, 200);
        }
        StorPortStallExecution(5000);
    }

    return FALSE;
}

static BOOLEAN WinUfsProgramLists(PWINUFS_EXT Ext)
{
    uint64_t utrlPhys = Ext->DmaPhysBase;
    uint64_t utmrlPhys = Ext->DmaPhysBase + 1024U;
    ULONG readyMask = UFS_HCS_UTRL_READY | UFS_HCS_UTMRL_READY;

    /* Ensure MCQ is disabled so SM8750 uses legacy UTRL doorbells. */
    if ((Ext->Cap & UFS_CAP_MCQ) && Ext->MmioLength >= (UFS_REG_MEM_CFG + sizeof(ULONG))) {
        ULONG memCfg = WinUfsReadReg(Ext, UFS_REG_MEM_CFG);
        if (memCfg & UFS_MEM_CFG_MCQ_ENABLE) {
            WinUfsWriteReg(Ext, UFS_REG_MEM_CFG, memCfg & ~UFS_MEM_CFG_MCQ_ENABLE);
        }
    }

    /* Stop any running lists before reprogramming base addresses. */
    WinUfsWriteReg(Ext, UFS_REG_UTRL_RUN_STOP, 0);
    WinUfsWriteReg(Ext, UFS_REG_UTMRL_RUN_STOP, 0);
    (void)WinUfsWaitReg(Ext, UFS_REG_UTRL_RUN_STOP, 1U, 0U, 50);
    (void)WinUfsWaitReg(Ext, UFS_REG_UTMRL_RUN_STOP, 1U, 0U, 50);

    WinUfsWriteReg(Ext, UFS_REG_UTRL_BASE_L, (ULONG)(utrlPhys & 0xFFFFFFFFULL));
    WinUfsWriteReg(Ext, UFS_REG_UTRL_BASE_H, (ULONG)(utrlPhys >> 32));
    WinUfsWriteReg(Ext, UFS_REG_UTMRL_BASE_L, (ULONG)(utmrlPhys & 0xFFFFFFFFULL));
    WinUfsWriteReg(Ext, UFS_REG_UTMRL_BASE_H, (ULONG)(utmrlPhys >> 32));
    WinUfsDmaWmb();

    if (!WinUfsWaitReg(Ext, UFS_REG_CONTROLLER_STATUS, readyMask, readyMask, 500)) {
        return FALSE;
    }

    WinUfsWriteReg(Ext, UFS_REG_UTRL_RUN_STOP, 1U);
    WinUfsWriteReg(Ext, UFS_REG_UTMRL_RUN_STOP, 1U);
    WinUfsDmaWmb();
    return TRUE;
}

static VOID WinUfsProgramHandoffKeys(PWINUFS_EXT Ext)
{
    ULONG i;

    Ext->Hce = WinUfsReadReg(Ext, UFS_REG_CONTROLLER_ENABLE);
    if ((Ext->Cap & UFS_CAP_CRYPTO) && Ext->MmioLength >= (UFS_REG_CRYPTO_CAPABILITIES + 4U)) {
        Ext->CryptoCap = WinUfsReadReg(Ext, UFS_REG_CRYPTO_CAPABILITIES);
        Ext->IceSlots = ((Ext->CryptoCap >> 8) & 0xFFU) + 1U;
    }

    if (!Ext->HandoffValid || Ext->DumpMode) {
        return;
    }

    Ext->IceProgrammedMask = 0;
    Ext->SwSecretOkMask = 0;
    for (i = 0; i < 8U; i++) {
        Ext->RoleToSlot[i] = WINUFS_INVALID_SLOT;
        Ext->KeySmcStatus[i] = 0;
        Ext->KeyShmStatus[i] = 0;
    }

    for (i = 0; i < Ext->Handoff.Count && i < UFS_KEY_HANDOFF_ENTRIES; i++) {
        const UFS_KEY_HANDOFF_ENTRY *e = &Ext->Handoff.Entries[i];
        int64_t shmRc = 0;
        int64_t rc;
        if (e->Size != QCOM_SCM_WRAPPED_KEY_SIZE) {
            Ext->KeySmcStatus[i] = -22;
            continue;
        }
        rc = WinUfsScmProgramIceKey(Ext, i, e->Wrapped, e->Size, &shmRc);
        Ext->KeySmcStatus[i] = rc;
        Ext->KeyShmStatus[i] = shmRc;
        if (rc == 0) {
            Ext->IceProgrammedMask |= (1U << i);
            if (e->Role < 8U) {
                Ext->RoleToSlot[e->Role] = (uint8_t)i;
            }
        }
        if (e->Role >= UFS_KEY_ROLE_DE_SYSTEM && e->Role <= UFS_KEY_ROLE_CE_USER0) {
            int64_t swRc = WinUfsScmDeriveSwSecret(Ext, e->Wrapped, e->Size, Ext->SwSecrets[i]);
            if (swRc == 0) {
                Ext->SwSecretOkMask |= (1U << i);
            }
        }
    }
}

BOOLEAN WinUfsHwInit(PWINUFS_EXT Ext)
{
    ULONG hce;
    ULONG hcs;

    Ext->AllocatedMask = 0;
    Ext->ActiveMask = 0;
    RtlZeroMemory(Ext->Slots, sizeof(Ext->Slots));

    WinUfsWriteReg(Ext, UFS_REG_INTERRUPT_ENABLE, 0);
    WinUfsWriteReg(Ext, UFS_REG_INTERRUPT_STATUS, 0xFFFFFFFFU);

    hce = WinUfsReadReg(Ext, UFS_REG_CONTROLLER_ENABLE);
    hcs = WinUfsReadReg(Ext, UFS_REG_CONTROLLER_STATUS);

    if ((hce & UFS_HCE_ENABLE) && (hcs & UFS_HCS_DEVICE_PRESENT)) {
        /* Warm handoff from AuxiliaryOS / UEFI: link & PHY are already up. */
        Ext->LinkWarm = TRUE;
    } else {
        /* Cold fallback: enable HCE (with crypto if advertised) and link startup. */
        ULONG enable = UFS_HCE_ENABLE;
        if (Ext->Cap & UFS_CAP_CRYPTO) {
            enable |= UFS_HCE_CRYPTO_GENERAL_ENABLE;
        }
        Ext->LinkWarm = FALSE;
        WinUfsWriteReg(Ext, UFS_REG_CONTROLLER_ENABLE, 0);
        (void)WinUfsWaitReg(Ext, UFS_REG_CONTROLLER_ENABLE, UFS_HCE_ENABLE, 0, 100);
        WinUfsWriteReg(Ext, UFS_REG_CONTROLLER_ENABLE, enable);
        if (!WinUfsWaitReg(Ext, UFS_REG_CONTROLLER_ENABLE, UFS_HCE_ENABLE, UFS_HCE_ENABLE, 1000)) {
            KeBugCheckEx(0xE17F0003U, 1, WinUfsReadReg(Ext, UFS_REG_CONTROLLER_ENABLE),
                         WinUfsReadReg(Ext, UFS_REG_CONTROLLER_STATUS), Ext->Cap);
        }
        if (!WinUfsSendUic(Ext, UFS_UIC_DME_LINK_STARTUP, 0, 0, 0)) {
            KeBugCheckEx(0xE17F0003U, 2, WinUfsReadReg(Ext, UFS_REG_UIC_ARG2),
                         WinUfsReadReg(Ext, UFS_REG_CONTROLLER_STATUS), Ext->Cap);
        }
        if (!WinUfsWaitReg(Ext, UFS_REG_CONTROLLER_STATUS,
                           UFS_HCS_DEVICE_PRESENT, UFS_HCS_DEVICE_PRESENT, 500)) {
            KeBugCheckEx(0xE17F0003U, 3, WinUfsReadReg(Ext, UFS_REG_CONTROLLER_ENABLE),
                         WinUfsReadReg(Ext, UFS_REG_CONTROLLER_STATUS), Ext->Cap);
        }
    }

    /* Disable interrupt aggregation so every completed UTRD raises UTRCS immediately. */
    WinUfsWriteReg(Ext, UFS_REG_UTRL_IA, 0);

    if (!WinUfsProgramLists(Ext)) {
        KeBugCheckEx(0xE17F0004U,
                     WinUfsReadReg(Ext, UFS_REG_CONTROLLER_ENABLE),
                     WinUfsReadReg(Ext, UFS_REG_CONTROLLER_STATUS),
                     WinUfsReadReg(Ext, UFS_REG_MEM_CFG),
                     (ULONG_PTR)Ext->DmaPhysBase);
    }

    if (!WinUfsSendNopOutPolled(Ext)) {
        KeBugCheckEx(0xE17F0005U,
                     Ext->DmaHeader->Utrd[0].Header[8],
                     UfsReadBe32(Ext->Ucds[0].RspUpiu),
                     WinUfsReadReg(Ext, UFS_REG_UTRL_DOORBELL),
                     WinUfsReadReg(Ext, UFS_REG_INTERRUPT_STATUS));
    }

    WinUfsProgramHandoffKeys(Ext);
    WinUfsVdiskInit(Ext);

    WinUfsWriteReg(Ext, UFS_REG_INTERRUPT_STATUS, 0xFFFFFFFFU);
    Ext->IntMask = UFS_INT_RUNTIME_MASK;
    if (!Ext->DumpMode) {
        WinUfsWriteReg(Ext, UFS_REG_INTERRUPT_ENABLE, Ext->IntMask);
    }
    Ext->HwInitialized = TRUE;
    Ext->Stopped = FALSE;
    return TRUE;
}

VOID WinUfsHwStop(PWINUFS_EXT Ext)
{
    if (!Ext->MmioBase) {
        return;
    }
    WinUfsWriteReg(Ext, UFS_REG_INTERRUPT_ENABLE, 0);
    if (Ext->ActiveMask != 0) {
        WinUfsWriteReg(Ext, UFS_REG_UTRL_CLEAR, ~Ext->ActiveMask);
        (void)WinUfsWaitReg(Ext, UFS_REG_UTRL_DOORBELL, Ext->ActiveMask, 0, 500);
    }
    WinUfsWriteReg(Ext, UFS_REG_UTRL_RUN_STOP, 0);
    WinUfsWriteReg(Ext, UFS_REG_UTMRL_RUN_STOP, 0);
    WinUfsWriteReg(Ext, UFS_REG_INTERRUPT_STATUS, 0xFFFFFFFFU);
    Ext->Stopped = TRUE;
}

BOOLEAN WinUfsAllocSlotLocked(PWINUFS_EXT Ext, PULONG OutSlot)
{
    ULONG i;
    for (i = 0; i < Ext->NumSlots; i++) {
        if (!(Ext->AllocatedMask & (1U << i))) {
            *OutSlot = i;
            return TRUE;
        }
    }
    return FALSE;
}

ULONG WinUfsBuildDirectSgPrdt(
    PWINUFS_EXT Ext,
    ULONG Slot,
    PSTOR_SCATTER_GATHER_LIST Sg,
    ULONG DataLen)
{
    WINUFS_UCD *ucd = &Ext->Ucds[Slot];
    ULONG prdIdx = 0;
    ULONG remaining = DataLen;
    ULONG i;

    if (!Sg || DataLen == 0U) {
        return 0;
    }

    for (i = 0; i < Sg->NumberOfElements && remaining > 0U; i++) {
        uint64_t pa = (uint64_t)Sg->List[i].PhysicalAddress.QuadPart;
        ULONG segLen = Sg->List[i].Length;
        if (segLen > remaining) {
            segLen = remaining;
        }
        while (segLen > 0U) {
            ULONG chunk = (segLen > UFS_PRD_MAX_BYTES) ? UFS_PRD_MAX_BYTES : segLen;
            if (prdIdx >= WINUFS_MAX_PRDT) {
                return (ULONG)-1;
            }
            ucd->Prdt[prdIdx].Address = pa;
            ucd->Prdt[prdIdx].Reserved = 0;
            ucd->Prdt[prdIdx].Size = chunk - 1U;
            prdIdx++;
            pa += chunk;
            segLen -= chunk;
            remaining -= chunk;
        }
    }

    return (remaining == 0U) ? prdIdx : (ULONG)-1;
}

static BOOLEAN WinUfsNeedsBounce(PWINUFS_SRB_EXT SrbExt, ULONG DataLen)
{
    ULONG i;
    PSTOR_SCATTER_GATHER_LIST sg;

    if (DataLen == 0) {
        return FALSE;
    }
    if ((DataLen & 3U) != 0U) {
        return TRUE;
    }
    sg = SrbExt ? SrbExt->SgList : NULL;
    if (!sg || sg->NumberOfElements == 0) {
        return TRUE;
    }
    for (i = 0; i < sg->NumberOfElements; i++) {
        uint64_t pa = (uint64_t)sg->List[i].PhysicalAddress.QuadPart;
        ULONG len = sg->List[i].Length;
        if ((pa & 3ULL) != 0ULL || (len & 3U) != 0U) {
            return TRUE;
        }
    }
    return FALSE;
}

static ULONG WinUfsBuildPrdt(PWINUFS_EXT Ext, ULONG Slot, PSTORAGE_REQUEST_BLOCK Srb,
                             PWINUFS_SRB_EXT SrbExt, ULONG DataLen, BOOLEAN IsDataIn,
                             PBOOLEAN UsedBounce, PVOID *OutUserBuf)
{
    WINUFS_UCD *ucd = &Ext->Ucds[Slot];
    PSTOR_SCATTER_GATHER_LIST sg = SrbExt ? SrbExt->SgList : NULL;
    ULONG prdIdx = 0;
    ULONG remaining = DataLen;
    ULONG i;

    *UsedBounce = FALSE;
    *OutUserBuf = NULL;

    if (DataLen == 0) {
        return 0;
    }

    if (WinUfsNeedsBounce(SrbExt, DataLen)) {
        PVOID buf = SrbGetDataBuffer(Srb);
        ULONG paddedLen = (DataLen + 3U) & ~3U;
        if (!buf || paddedLen > WINUFS_BOUNCE_SIZE) {
            return (ULONG)-1;
        }
        RtlZeroMemory(ucd->Bounce, paddedLen);
        if (!IsDataIn) {
            RtlCopyMemory(ucd->Bounce, buf, DataLen);
        }
        ucd->Prdt[0].Address = WinUfsBouncePhys(Ext, Slot);
        ucd->Prdt[0].Reserved = 0;
        ucd->Prdt[0].Size = paddedLen - 1U;
        *UsedBounce = TRUE;
        *OutUserBuf = buf;
        return 1;
    }

    for (i = 0; i < sg->NumberOfElements && remaining > 0; i++) {
        uint64_t pa = (uint64_t)sg->List[i].PhysicalAddress.QuadPart;
        ULONG segLen = sg->List[i].Length;
        if (segLen > remaining) {
            segLen = remaining;
        }
        while (segLen > 0) {
            ULONG chunk = (segLen > UFS_PRD_MAX_BYTES) ? UFS_PRD_MAX_BYTES : segLen;
            if (prdIdx >= WINUFS_MAX_PRDT) {
                return (ULONG)-1;
            }
            ucd->Prdt[prdIdx].Address = pa;
            ucd->Prdt[prdIdx].Reserved = 0;
            ucd->Prdt[prdIdx].Size = chunk - 1U;
            prdIdx++;
            pa += chunk;
            segLen -= chunk;
            remaining -= chunk;
        }
    }

    if (remaining != 0) {
        return (ULONG)-1;
    }
    return prdIdx;
}

VOID WinUfsCompleteSlot(PWINUFS_EXT Ext, ULONG Slot)
{
    WINUFS_SLOT *slotState = &Ext->Slots[Slot];
    PSTORAGE_REQUEST_BLOCK srb = slotState->Srb;
    UFS_UTRD *utrd = &Ext->DmaHeader->Utrd[Slot];
    WINUFS_UCD *ucd = &Ext->Ucds[Slot];
    uint8_t ocs;
    uint8_t resp;
    uint8_t scsiStatus;
    uint8_t flags;
    UCHAR srbStatus = SRB_STATUS_ERROR;

    if (slotState->IsVdiskChunked) {
        BOOLEAN ok = (utrd->Header[8] == UFS_OCS_SUCCESS &&
                      ucd->RspUpiu[6] == 0U &&
                      ucd->RspUpiu[7] == SCSISTAT_GOOD);
        WinUfsVdiskOnChunkDoneLocked(Ext, Slot, ok);
        return;
    }

    Ext->ActiveMask &= ~(1U << Slot);
    Ext->AllocatedMask &= ~(1U << Slot);
    slotState->InUse = FALSE;
    slotState->Srb = NULL;

    if (!srb) {
        return;
    }

    ocs = utrd->Header[8];
    if (slotState->IsIoctlCryptoRead) {
        PSRB_IO_CONTROL ioctl = (PSRB_IO_CONTROL)SrbGetDataBuffer(srb);
        if (ocs != UFS_OCS_SUCCESS) {
            if (ioctl) ioctl->ReturnCode = 0x1000U | ocs;
            SrbSetSrbStatus(srb, SRB_STATUS_ERROR);
        } else if (ucd->RspUpiu[6] != 0 || ucd->RspUpiu[7] != SCSISTAT_GOOD) {
            if (ioctl) ioctl->ReturnCode = 0x2000U | ((ULONG)ucd->RspUpiu[6] << 8) | ucd->RspUpiu[7];
            SrbSetSrbStatus(srb, SRB_STATUS_ERROR);
        } else {
            if (slotState->UserBuffer && slotState->ExpectedLength > 0) {
                RtlCopyMemory(slotState->UserBuffer, ucd->Bounce, slotState->ExpectedLength);
            }
            if (ioctl) ioctl->ReturnCode = 0;
            SrbSetSrbStatus(srb, SRB_STATUS_SUCCESS);
        }
        slotState->IsIoctlCryptoRead = FALSE;
        Ext->TotalCompleted++;
        StorPortNotification(RequestComplete, Ext, srb);
        return;
    }

    if (ocs != UFS_OCS_SUCCESS) {
        srbStatus = (ocs == UFS_OCS_ABORTED) ? SRB_STATUS_ABORTED : SRB_STATUS_ERROR;
        SrbSetSrbStatus(srb, srbStatus);
        StorPortNotification(RequestComplete, Ext, srb);
        return;
    }

    resp = ucd->RspUpiu[6];
    scsiStatus = ucd->RspUpiu[7];
    flags = ucd->RspUpiu[1];

    if (resp != 0) {
        /*
         * JEDEC UFS returns Response=0x01 (Target Failure) when probing unconfigured
         * LUNs (e.g., LUN 6/7) or unsupported target commands. Preserve sense data if
         * CHECK CONDITION was returned; otherwise report SELECTION_TIMEOUT so Storport
         * treats the absent LUN cleanly without failing the bus.
         */
        if (scsiStatus == SCSISTAT_CHECK_CONDITION) {
            uint16_t dataSegLen = UfsReadBe16(&ucd->RspUpiu[10]);
            SrbSetScsiStatus(srb, scsiStatus);
            srbStatus = SRB_STATUS_ERROR;
            if (dataSegLen >= 2U && (size_t)dataSegLen <= (WINUFS_RSP_UPIU_SIZE - 32U)) {
                uint16_t senseLen = UfsReadBe16(&ucd->RspUpiu[32]);
                PVOID senseBuf = SrbGetSenseInfoBuffer(srb);
                UCHAR senseBufLen = SrbGetSenseInfoBufferLength(srb);
                if (senseBuf && senseBufLen > 0 && senseLen > 0) {
                    ULONG maxAvail = (ULONG)dataSegLen - 2U;
                    ULONG copyLen = senseLen;
                    if (copyLen > maxAvail) copyLen = maxAvail;
                    if (copyLen > senseBufLen) copyLen = senseBufLen;
                    RtlCopyMemory(senseBuf, &ucd->RspUpiu[34], copyLen);
                    SrbSetSenseInfoBufferLength(srb, (UCHAR)copyLen);
                    srbStatus |= SRB_STATUS_AUTOSENSE_VALID;
                }
            }
            SrbSetSrbStatus(srb, srbStatus);
        } else {
            SrbSetSrbStatus(srb, SRB_STATUS_SELECTION_TIMEOUT);
        }
        StorPortNotification(RequestComplete, Ext, srb);
        return;
    }
    Ext->TotalCompleted++;

    ULONG actualLen = slotState->ExpectedLength;
    if (slotState->ExpectedLength > 0) {
        if (flags & UFS_UPIU_FLAG_UNDERFLOW) {
            uint32_t residual = UfsReadBe32(&ucd->RspUpiu[12]);
            actualLen = (residual >= slotState->ExpectedLength) ? 0U : (slotState->ExpectedLength - residual);
            SrbSetDataTransferLength(srb, actualLen);
        }
        if (slotState->UsingBounce && slotState->IsDataIn && slotState->UserBuffer && actualLen > 0) {
            RtlCopyMemory(slotState->UserBuffer, ucd->Bounce, actualLen);
        }
    }

    SrbSetScsiStatus(srb, scsiStatus);

    if (scsiStatus == SCSISTAT_GOOD) {
        srbStatus = (flags & UFS_UPIU_FLAG_OVERFLOW) ? SRB_STATUS_DATA_OVERRUN : SRB_STATUS_SUCCESS;
    } else if (scsiStatus == SCSISTAT_CHECK_CONDITION) {
        uint16_t dataSegLen = UfsReadBe16(&ucd->RspUpiu[10]);
        srbStatus = SRB_STATUS_ERROR;
        if (dataSegLen >= 2U && (size_t)dataSegLen <= (WINUFS_RSP_UPIU_SIZE - 32U)) {
            uint16_t senseLen = UfsReadBe16(&ucd->RspUpiu[32]);
            PVOID senseBuf = SrbGetSenseInfoBuffer(srb);
            UCHAR senseBufLen = SrbGetSenseInfoBufferLength(srb);
            if (senseBuf && senseBufLen > 0 && senseLen > 0) {
                ULONG maxAvail = (ULONG)dataSegLen - 2U;
                ULONG copyLen = senseLen;
                if (copyLen > maxAvail) {
                    copyLen = maxAvail;
                }
                if (copyLen > senseBufLen) {
                    copyLen = senseBufLen;
                }
                RtlCopyMemory(senseBuf, &ucd->RspUpiu[34], copyLen);
                SrbSetSenseInfoBufferLength(srb, (UCHAR)copyLen);
                srbStatus |= SRB_STATUS_AUTOSENSE_VALID;
            }
        }
    } else if (scsiStatus == SCSISTAT_BUSY) {
        srbStatus = SRB_STATUS_BUSY;
    } else {
        srbStatus = SRB_STATUS_ERROR;
    }

    SrbSetSrbStatus(srb, srbStatus);
    StorPortNotification(RequestComplete, Ext, srb);
}

static BOOLEAN WinUfsIsBlockedUserdataWrite(PWINUFS_EXT Ext, UCHAR Lun, PCDB Cdb, UCHAR CdbLen)
{
    uint64_t lba = 0;
    uint64_t count = 0;
    uint64_t end;
    uint64_t udStart;
    uint64_t udEnd;

    if (!Ext->HandoffValid || Lun != Ext->Handoff.Lun || !Cdb || CdbLen == 0) {
        return FALSE;
    }

    switch (Cdb->AsByte[0]) {
    case SCSIOP_WRITE6: /* 0x0A */
        if (CdbLen < 6) return TRUE;
        lba = ((uint64_t)(Cdb->AsByte[1] & 0x1FU) << 16) |
              ((uint64_t)Cdb->AsByte[2] << 8) |
              (uint64_t)Cdb->AsByte[3];
        count = Cdb->AsByte[4] ? (uint64_t)Cdb->AsByte[4] : 256ULL;
        break;
    case SCSIOP_WRITE: /* 0x2A WRITE(10) */
    case SCSIOP_WRITE_VERIFY: /* 0x2E */
    case SCSIOP_WRITE_SAME: /* 0x41 */
        if (CdbLen < 10) return TRUE;
        lba = UfsReadBe32(&Cdb->AsByte[2]);
        count = UfsReadBe16(&Cdb->AsByte[7]);
        break;
    case SCSIOP_WRITE12: /* 0xAA */
        if (CdbLen < 12) return TRUE;
        lba = UfsReadBe32(&Cdb->AsByte[2]);
        count = UfsReadBe32(&Cdb->AsByte[6]);
        break;
    case SCSIOP_WRITE16: /* 0x8A */
    case SCSIOP_WRITE_VERIFY16: /* 0x8E */
    case SCSIOP_WRITE_SAME16: /* 0x93 */
        if (CdbLen < 16) return TRUE;
        lba = ((uint64_t)UfsReadBe32(&Cdb->AsByte[2]) << 32) | UfsReadBe32(&Cdb->AsByte[6]);
        count = UfsReadBe32(&Cdb->AsByte[10]);
        break;
    case SCSIOP_UNMAP: /* 0x42 */
        /* Block physical UNMAP on the userdata LUN to protect Android F2FS. */
        return TRUE;
    default:
        return FALSE;
    }

    if (count == 0) {
        return FALSE;
    }
    udStart = Ext->UserdataStartLba;
    udEnd = udStart + Ext->UserdataNumLbas;
    end = lba + count;
    if (end < lba) {
        return TRUE;
    }
    return (lba < udEnd && end > udStart);
}

static VOID WinUfsRejectWriteProtected(PWINUFS_EXT Ext, PSTORAGE_REQUEST_BLOCK Srb)
{
    PVOID senseBuf = SrbGetSenseInfoBuffer(Srb);
    UCHAR senseLen = SrbGetSenseInfoBufferLength(Srb);
    UCHAR status = SRB_STATUS_ERROR;

    Ext->WriteBlockedCount++;
    SrbSetScsiStatus(Srb, SCSISTAT_CHECK_CONDITION);
    if (senseBuf && senseLen >= 18U) {
        uint8_t *s = (uint8_t *)senseBuf;
        RtlZeroMemory(s, 18U);
        s[0] = 0x70; /* Current errors, fixed format */
        s[2] = 0x07; /* DATA PROTECT */
        s[7] = 10;   /* Additional sense length */
        s[12] = 0x27;/* WRITE PROTECTED */
        s[13] = 0x00;
        SrbSetSenseInfoBufferLength(Srb, 18U);
        status |= SRB_STATUS_AUTOSENSE_VALID;
    }
    SrbSetSrbStatus(Srb, status);
    StorPortNotification(RequestComplete, Ext, Srb);
}

BOOLEAN WinUfsSubmitScsiSrb(PWINUFS_EXT Ext, PSTORAGE_REQUEST_BLOCK Srb, PWINUFS_SRB_EXT SrbExt)
{
    UCHAR pathId = 0, targetId = 0, lun = 0;
    UCHAR cdbLen;
    PCDB cdb;
    ULONG dataLen;
    ULONG srbFlags;
    ULONG direction;
    uint8_t upiuFlags;
    uint8_t upiuLun;
    ULONG wireType;
    ULONG slot;
    ULONG prdtCount;
    BOOLEAN usedBounce = FALSE;
    PVOID userBuf = NULL;
    UFS_UTRD *utrd;
    WINUFS_UCD *ucd;

    SrbGetPathTargetLun(Srb, &pathId, &targetId, &lun);

    /* Bus 1: virtual VHDX SCSI LUNs backed by F2FS + fscrypt v2 + UFS ICE. */
    if (pathId == 1) {
        return WinUfsSubmitVdiskSrb(Ext, Srb, SrbExt, targetId, lun);
    }

    /* Bus 0: physical UFS LUN 0..7. */
    if (pathId != 0 || targetId != 0 || lun >= WINUFS_MAX_LUNS) {
        SrbSetSrbStatus(Srb, SRB_STATUS_SELECTION_TIMEOUT);
        StorPortNotification(RequestComplete, Ext, Srb);
        return TRUE;
    }

    cdbLen = SrbGetCdbLength(Srb);
    cdb = SrbGetCdb(Srb);
    if (!cdb || cdbLen == 0 || cdbLen > 16) {
        SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
        StorPortNotification(RequestComplete, Ext, Srb);
        return TRUE;
    }

    /* Hard security boundary: never allow direct physical writes into Android userdata. */
    if (WinUfsIsBlockedUserdataWrite(Ext, lun, cdb, cdbLen)) {
        WinUfsRejectWriteProtected(Ext, Srb);
        return TRUE;
    }

    STOR_LOCK_HANDLE lockHandle;
    BOOLEAN locked = FALSE;

    if (!Ext->DumpMode) {
        StorPortAcquireSpinLock(Ext, InterruptLock, NULL, &lockHandle);
        locked = TRUE;
    }

    if (Ext->Stopped || !Ext->HwInitialized) {
        if (locked) {
            StorPortReleaseSpinLock(Ext, &lockHandle);
        }
        SrbSetSrbStatus(Srb, SRB_STATUS_BUSY);
        StorPortNotification(RequestComplete, Ext, Srb);
        return TRUE;
    }

    if (!WinUfsAllocSlotLocked(Ext, &slot)) {
        if (locked) {
            StorPortReleaseSpinLock(Ext, &lockHandle);
        }
        SrbSetSrbStatus(Srb, SRB_STATUS_BUSY);
        StorPortNotification(RequestComplete, Ext, Srb);
        return TRUE;
    }

    Ext->AllocatedMask |= (1U << slot);
    Ext->Slots[slot].InUse = TRUE;
    Ext->Slots[slot].Srb = NULL;
    if (locked) {
        StorPortReleaseSpinLock(Ext, &lockHandle);
        locked = FALSE;
    }

    dataLen = SrbGetDataTransferLength(Srb);
    srbFlags = SrbGetSrbFlags(Srb);

    if (dataLen == 0) {
        direction = UFS_UTP_DIR_NONE;
        upiuFlags = 0;
    } else if (srbFlags & SRB_FLAGS_DATA_IN) {
        direction = UFS_UTP_DIR_DEVICE_TO_HOST;
        upiuFlags = UFS_UPIU_FLAG_READ;
    } else if (srbFlags & SRB_FLAGS_DATA_OUT) {
        direction = UFS_UTP_DIR_HOST_TO_DEVICE;
        upiuFlags = UFS_UPIU_FLAG_WRITE;
    } else {
        direction = UFS_UTP_DIR_NONE;
        upiuFlags = 0;
        dataLen = 0;
    }

    if (dataLen > 0 && SrbExt && !SrbExt->SgList) {
        /* Under StorSynchronizeHalfDuplex, HwBuildIo is not invoked by Storport. */
        SrbExt->SgList = StorPortGetScatterGatherList(Ext, (PSCSI_REQUEST_BLOCK)Srb);
    }

    prdtCount = WinUfsBuildPrdt(Ext, slot, Srb, SrbExt, dataLen,
                                (direction == UFS_UTP_DIR_DEVICE_TO_HOST),
                                &usedBounce, &userBuf);
    if (prdtCount == (ULONG)-1) {
        KeBugCheckEx(0xE17F0006U, dataLen, cdb->AsByte[0],
                     (SrbExt && SrbExt->SgList) ? SrbExt->SgList->NumberOfElements : 0xFFFFU,
                     srbFlags);
    }

    wireType = (Ext->HciVersion == UFS_HCI_VERSION_10 || Ext->HciVersion == UFS_HCI_VERSION_11)
                   ? UFS_UTP_CMD_SCSI
                   : UFS_UTP_CMD_NATIVE;

    /* JEDEC UFS: route REPORT LUNS on LUN 0 to REPORT LUNS Well-Known LUN (0x81). */
    upiuLun = (lun == 0 && cdb->AsByte[0] == SCSIOP_REPORT_LUNS) ? UFS_UPIU_REPORT_LUNS_WLUN : lun;

    utrd = &Ext->DmaHeader->Utrd[slot];
    ucd = &Ext->Ucds[slot];

    RtlZeroMemory(utrd, sizeof(*utrd));
    RtlZeroMemory(ucd->CmdUpiu, 32);
    RtlZeroMemory(ucd->RspUpiu, 64);

    /* Bit 0 (I=1): mark as interrupt command so IS.UTRCS asserts immediately on completion. */
    utrd->Header[3] = (uint8_t)((wireType << 4) | (direction << 1) | 0x01U);
    utrd->Header[8] = UFS_OCS_INVALID;
    utrd->CommandDescBase = WinUfsUcdPhys(Ext, slot);
    utrd->ResponseUpiuLength = (uint16_t)(WINUFS_RSP_UPIU_SIZE / 4U);
    utrd->ResponseUpiuOffset = (uint16_t)(WINUFS_UCD_RSP_OFFSET / 4U);
    utrd->PrdtLength = (uint16_t)prdtCount;
    utrd->PrdtOffset = (uint16_t)(WINUFS_UCD_PRDT_OFFSET / 4U);

    ucd->CmdUpiu[0] = UFS_UPIU_COMMAND;
    ucd->CmdUpiu[1] = upiuFlags;
    ucd->CmdUpiu[2] = upiuLun;
    ucd->CmdUpiu[3] = (uint8_t)slot;
    ucd->CmdUpiu[4] = 0; /* SCSI command set */
    UfsWriteBe32(&ucd->CmdUpiu[12], dataLen);
    RtlCopyMemory(&ucd->CmdUpiu[16], cdb, cdbLen);

    if (!Ext->DumpMode) {
        StorPortAcquireSpinLock(Ext, InterruptLock, NULL, &lockHandle);
        locked = TRUE;
    }
    Ext->Slots[slot].Srb = Srb;
    Ext->Slots[slot].UserBuffer = userBuf;
    Ext->Slots[slot].ExpectedLength = dataLen;
    Ext->Slots[slot].UsingBounce = usedBounce;
    Ext->Slots[slot].IsDataIn = (direction == UFS_UTP_DIR_DEVICE_TO_HOST);
    Ext->Slots[slot].IsIoctlCryptoRead = FALSE;
    Ext->Slots[slot].IsVdiskChunked = FALSE;
    Ext->ActiveMask |= (1U << slot);
    Ext->TotalSubmitted++;

    WinUfsDmaWmb();
    WinUfsWriteReg(Ext, UFS_REG_UTRL_DOORBELL, (1U << slot));
    if (locked) {
        StorPortReleaseSpinLock(Ext, &lockHandle);
    }

    if (Ext->DumpMode) {
        if (WinUfsWaitReg(Ext, UFS_REG_UTRL_DOORBELL, (1U << slot), 0U, 5000)) {
            WinUfsDmaRmb();
            WinUfsWriteReg(Ext, UFS_REG_INTERRUPT_STATUS, UFS_INT_UTP_TRANSFER_COMPLETE);
            WinUfsCompleteSlot(Ext, slot);
        } else {
            WinUfsWriteReg(Ext, UFS_REG_UTRL_CLEAR, ~(1U << slot));
            (void)WinUfsWaitReg(Ext, UFS_REG_UTRL_DOORBELL, (1U << slot), 0U, 200);
            Ext->ActiveMask &= ~(1U << slot);
            Ext->AllocatedMask &= ~(1U << slot);
            Ext->Slots[slot].InUse = FALSE;
            Ext->Slots[slot].Srb = NULL;
            SrbSetSrbStatus(Srb, SRB_STATUS_TIMEOUT);
            StorPortNotification(RequestComplete, Ext, Srb);
        }
    }

    return TRUE;
}

BOOLEAN WinUfsHandleIoctl(PWINUFS_EXT Ext, PSTORAGE_REQUEST_BLOCK Srb)
{
    PVOID dataBuf = SrbGetDataBuffer(Srb);
    ULONG dataLen = SrbGetDataTransferLength(Srb);
    PSRB_IO_CONTROL ioctl;
    ULONG payloadLen;

    if (!dataBuf || dataLen < sizeof(SRB_IO_CONTROL)) {
        SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
        StorPortNotification(RequestComplete, Ext, Srb);
        return TRUE;
    }

    ioctl = (PSRB_IO_CONTROL)dataBuf;
    if (ioctl->HeaderLength != sizeof(SRB_IO_CONTROL) ||
        RtlCompareMemory(ioctl->Signature, DADA_IOCTL_SIGNATURE, 8U) != 8U) {
        SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
        StorPortNotification(RequestComplete, Ext, Srb);
        return TRUE;
    }

    payloadLen = dataLen - sizeof(SRB_IO_CONTROL);

    if (ioctl->ControlCode == DADA_IOCTL_GET_STATUS) {
        DADA_WINUFS_STATUS *st;
        ULONG i;
        if (payloadLen < sizeof(DADA_WINUFS_STATUS) || ioctl->Length < sizeof(DADA_WINUFS_STATUS)) {
            ioctl->ReturnCode = 1;
            SrbSetSrbStatus(Srb, SRB_STATUS_DATA_OVERRUN);
            StorPortNotification(RequestComplete, Ext, Srb);
            return TRUE;
        }
        st = (DADA_WINUFS_STATUS *)((uint8_t *)dataBuf + sizeof(SRB_IO_CONTROL));
        RtlZeroMemory(st, sizeof(*st));
        st->HandoffPhys = (uint64_t)Ext->HandoffPhys.QuadPart;
        st->HandoffLength = Ext->HandoffLength;
        st->HandoffValid = Ext->HandoffValid ? 1U : 0U;
        st->HandoffZeroed = Ext->HandoffZeroed ? 1U : 0U;
        st->HandoffMagic = Ext->HandoffRawMagic;
        st->HandoffVersion = Ext->Handoff.Version;
        st->UserdataLun = Ext->Handoff.Lun;
        st->DataUnit = Ext->Handoff.DataUnit;
        st->UserdataStartSector = Ext->Handoff.StartSector;
        st->UserdataSectors = Ext->Handoff.Sectors;
        st->KeyCount = Ext->Handoff.Count;
        st->WriteRangeCount = Ext->WriteRangeCount;
        st->Cap = Ext->Cap;
        st->HciVersion = Ext->HciVersion;
        st->HwVersion = Ext->HwVersion;
        st->Hce = Ext->Hce;
        st->CryptoCap = Ext->CryptoCap;
        st->IceSlots = Ext->IceSlots;
        st->IceProgrammedMask = Ext->IceProgrammedMask;
        st->SwSecretOkMask = Ext->SwSecretOkMask;
        st->WriteBlockedCount = Ext->WriteBlockedCount;
        for (i = 0; i < 8U; i++) {
            st->RoleToSlot[i] = Ext->RoleToSlot[i];
            st->KeySmcStatus[i] = Ext->KeySmcStatus[i];
            st->KeyShmStatus[i] = Ext->KeyShmStatus[i];
        }
        ioctl->ReturnCode = 0;
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, Ext, Srb);
        return TRUE;
    }

    if (ioctl->ControlCode == DADA_IOCTL_TEST_WRITE_GUARD) {
        DADA_WRITE_GUARD_TEST *req;
        if (payloadLen < sizeof(DADA_WRITE_GUARD_TEST) || ioctl->Length < sizeof(DADA_WRITE_GUARD_TEST)) {
            ioctl->ReturnCode = 1;
            SrbSetSrbStatus(Srb, SRB_STATUS_DATA_OVERRUN);
            StorPortNotification(RequestComplete, Ext, Srb);
            return TRUE;
        }
        req = (DADA_WRITE_GUARD_TEST *)((uint8_t *)dataBuf + sizeof(SRB_IO_CONTROL));
        req->Allowed = WinUfsIsRangeWritable(Ext, req->StartBlock4K, req->BlockCount4K) ? 1U : 0U;
        req->WriteRangeCount = Ext->WriteRangeCount;
        if (Ext->WriteRanges && Ext->WriteRangeCount > 0U) {
            req->FirstRangeStart = Ext->WriteRanges[0].Start;
            req->FirstRangeCount = Ext->WriteRanges[0].Count;
        } else {
            req->FirstRangeStart = 0U;
            req->FirstRangeCount = 0U;
        }
        ioctl->ReturnCode = 0;
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, Ext, Srb);
        return TRUE;
    }

    if (ioctl->ControlCode == DADA_IOCTL_READ_CRYPTO_BLOCK) {
        DADA_READ_CRYPTO_REQ *req;
        STOR_LOCK_HANDLE lockHandle;
        ULONG slot;
        uint8_t keySlot = WINUFS_INVALID_SLOT;
        BOOLEAN useCrypto = FALSE;
        uint64_t physLba;
        ULONG wireType;
        UFS_UTRD *utrd;
        WINUFS_UCD *ucd;
        uint32_t dunLo, dunHi;

        if (payloadLen < sizeof(DADA_READ_CRYPTO_REQ) || ioctl->Length < sizeof(DADA_READ_CRYPTO_REQ)) {
            ioctl->ReturnCode = 1;
            SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
            StorPortNotification(RequestComplete, Ext, Srb);
            return TRUE;
        }
        req = (DADA_READ_CRYPTO_REQ *)((uint8_t *)dataBuf + sizeof(SRB_IO_CONTROL));
        if (!Ext->HandoffValid || !Ext->HwInitialized || Ext->Stopped ||
            req->DataUnitIndex >= Ext->UserdataNumLbas) {
            ioctl->ReturnCode = 2;
            SrbSetSrbStatus(Srb, SRB_STATUS_ERROR);
            StorPortNotification(RequestComplete, Ext, Srb);
            return TRUE;
        }
        if (req->Role != 0U) {
            if (req->Role >= 8U || Ext->RoleToSlot[req->Role] == WINUFS_INVALID_SLOT) {
                ioctl->ReturnCode = 3;
                SrbSetSrbStatus(Srb, SRB_STATUS_ERROR);
                StorPortNotification(RequestComplete, Ext, Srb);
                return TRUE;
            }
            keySlot = Ext->RoleToSlot[req->Role];
            useCrypto = TRUE;
        }

        StorPortAcquireSpinLock(Ext, InterruptLock, NULL, &lockHandle);
        if (!WinUfsAllocSlotLocked(Ext, &slot)) {
            StorPortReleaseSpinLock(Ext, &lockHandle);
            SrbSetSrbStatus(Srb, SRB_STATUS_BUSY);
            StorPortNotification(RequestComplete, Ext, Srb);
            return TRUE;
        }
        Ext->AllocatedMask |= (1U << slot);
        Ext->Slots[slot].InUse = TRUE;
        Ext->Slots[slot].Srb = NULL;
        StorPortReleaseSpinLock(Ext, &lockHandle);

        physLba = Ext->UserdataStartLba + req->DataUnitIndex;
        wireType = (Ext->HciVersion == UFS_HCI_VERSION_10 || Ext->HciVersion == UFS_HCI_VERSION_11)
                       ? UFS_UTP_CMD_SCSI
                       : UFS_UTP_CMD_NATIVE;

        utrd = &Ext->DmaHeader->Utrd[slot];
        ucd = &Ext->Ucds[slot];
        RtlZeroMemory(utrd, sizeof(*utrd));
        RtlZeroMemory(ucd->CmdUpiu, 32);
        RtlZeroMemory(ucd->RspUpiu, 64);
        RtlZeroMemory(ucd->Bounce, 4096);

        utrd->Header[3] = (uint8_t)((wireType << 4) | (UFS_UTP_DIR_DEVICE_TO_HOST << 1) | 0x01U);
        utrd->Header[8] = UFS_OCS_INVALID;
        if (useCrypto) {
            dunLo = (uint32_t)(req->Dun & 0xFFFFFFFFULL);
            dunHi = (uint32_t)(req->Dun >> 32);
            utrd->Header[0] = keySlot;
            utrd->Header[2] = UFS_UTRD_CRYPTO_ENABLE;
            RtlCopyMemory(&utrd->Header[4], &dunLo, 4U);
            RtlCopyMemory(&utrd->Header[12], &dunHi, 4U);
        }
        utrd->CommandDescBase = WinUfsUcdPhys(Ext, slot);
        utrd->ResponseUpiuLength = (uint16_t)(WINUFS_RSP_UPIU_SIZE / 4U);
        utrd->ResponseUpiuOffset = (uint16_t)(WINUFS_UCD_RSP_OFFSET / 4U);
        utrd->PrdtLength = 1U;
        utrd->PrdtOffset = (uint16_t)(WINUFS_UCD_PRDT_OFFSET / 4U);

        ucd->Prdt[0].Address = WinUfsBouncePhys(Ext, slot);
        ucd->Prdt[0].Reserved = 0;
        ucd->Prdt[0].Size = 4096U - 1U;

        /* SCSI READ(16) of 1 logical block (4096 bytes) on userdata LUN. */
        ucd->CmdUpiu[0] = UFS_UPIU_COMMAND;
        ucd->CmdUpiu[1] = UFS_UPIU_FLAG_READ;
        ucd->CmdUpiu[2] = (uint8_t)Ext->Handoff.Lun;
        ucd->CmdUpiu[3] = (uint8_t)slot;
        ucd->CmdUpiu[4] = 0;
        UfsWriteBe32(&ucd->CmdUpiu[12], 4096U);
        ucd->CmdUpiu[16] = SCSIOP_READ16; /* 0x88 */
        UfsWriteBe32(&ucd->CmdUpiu[18], (uint32_t)(physLba >> 32));
        UfsWriteBe32(&ucd->CmdUpiu[22], (uint32_t)(physLba & 0xFFFFFFFFULL));
        UfsWriteBe32(&ucd->CmdUpiu[26], 1U); /* 1 block = 4096 bytes */

        StorPortAcquireSpinLock(Ext, InterruptLock, NULL, &lockHandle);
        Ext->Slots[slot].Srb = Srb;
        Ext->Slots[slot].UserBuffer = req->Data;
        Ext->Slots[slot].ExpectedLength = 4096U;
        Ext->Slots[slot].UsingBounce = TRUE;
        Ext->Slots[slot].IsDataIn = TRUE;
        Ext->Slots[slot].IsIoctlCryptoRead = TRUE;
        Ext->Slots[slot].IsVdiskChunked = FALSE;
        Ext->ActiveMask |= (1U << slot);
        Ext->TotalSubmitted++;

        WinUfsDmaWmb();
        WinUfsWriteReg(Ext, UFS_REG_UTRL_DOORBELL, (1U << slot));
        StorPortReleaseSpinLock(Ext, &lockHandle);
        return TRUE;
    }

    if (ioctl->ControlCode == DADA_IOCTL_LIST_VDISKS) {
        DADA_LIST_VDISKS_RESP *resp;
        ULONG i;
        if (payloadLen < sizeof(DADA_LIST_VDISKS_RESP) || ioctl->Length < sizeof(DADA_LIST_VDISKS_RESP)) {
            ioctl->ReturnCode = 1;
            SrbSetSrbStatus(Srb, SRB_STATUS_DATA_OVERRUN);
            StorPortNotification(RequestComplete, Ext, Srb);
            return TRUE;
        }
        resp = (DADA_LIST_VDISKS_RESP *)((uint8_t *)dataBuf + sizeof(SRB_IO_CONTROL));
        RtlZeroMemory(resp, sizeof(*resp));
        resp->Diag = Ext->VdiskDiag;
        for (i = 0; i < F2FS_RO_MAX_VDISKS; i++) {
            const F2FS_VDISK *d = &Ext->Vdisks[i];
            DADA_VDISK_INFO *o = &resp->Disks[i];
            o->Present = d->Present ? 1U : 0U;
            o->Encrypted = d->Encrypted ? 1U : 0U;
            o->Pinned = d->Pinned ? 1U : 0U;
            o->Writable = d->Writable ? 1U : 0U;
            o->Ino = d->Ino;
            o->KeySlot = d->KeySlot;
            o->LogicalSectorSize = d->LogicalSectorSize;
            o->BlockSize = d->BlockSize;
            o->VirtualSizeBytes = d->VirtualSizeBytes;
            o->FileSizeBytes = d->FileSizeBytes;
            o->ExtentCount = d->ExtentCount;
            RtlCopyMemory(o->VirtualDiskId, d->VirtualDiskId, 16U);
            RtlCopyMemory(o->Path, d->Path, F2FS_RO_PATH_MAX);
        }
        ioctl->ReturnCode = 0;
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, Ext, Srb);
        return TRUE;
    }

    if (ioctl->ControlCode == DADA_IOCTL_TEST_WRITE_GUARD) {
        DADA_WRITE_GUARD_TEST *req;
        if (payloadLen < sizeof(DADA_WRITE_GUARD_TEST) || ioctl->Length < sizeof(DADA_WRITE_GUARD_TEST)) {
            ioctl->ReturnCode = 1;
            SrbSetSrbStatus(Srb, SRB_STATUS_DATA_OVERRUN);
            StorPortNotification(RequestComplete, Ext, Srb);
            return TRUE;
        }
        req = (DADA_WRITE_GUARD_TEST *)((uint8_t *)dataBuf + sizeof(SRB_IO_CONTROL));
        req->Allowed = WinUfsIsRangeWritable(Ext, req->StartBlock4K, req->BlockCount4K) ? 1U : 0U;
        req->WriteRangeCount = Ext->WriteRangeCount;
        if (Ext->WriteRanges && Ext->WriteRangeCount > 0U) {
            req->FirstRangeStart = Ext->WriteRanges[0].Start;
            req->FirstRangeCount = Ext->WriteRanges[0].Count;
        } else {
            req->FirstRangeStart = 0U;
            req->FirstRangeCount = 0U;
        }
        ioctl->ReturnCode = 0;
        SrbSetSrbStatus(Srb, SRB_STATUS_SUCCESS);
        StorPortNotification(RequestComplete, Ext, Srb);
        return TRUE;
    }

    SrbSetSrbStatus(Srb, SRB_STATUS_INVALID_REQUEST);
    StorPortNotification(RequestComplete, Ext, Srb);
    return TRUE;
}

BOOLEAN WinUfsProcessInterrupt(PWINUFS_EXT Ext)
{
    ULONG is;
    ULONG doorbell;
    ULONG completed;
    ULONG slot;

    if (!Ext->MmioBase) {
        return FALSE;
    }

    is = WinUfsReadReg(Ext, UFS_REG_INTERRUPT_STATUS);
    if ((is & Ext->IntMask) == 0U) {
        return FALSE;
    }

    WinUfsWriteReg(Ext, UFS_REG_INTERRUPT_STATUS, is);
    WinUfsDmaRmb();

    doorbell = WinUfsReadReg(Ext, UFS_REG_UTRL_DOORBELL);
    completed = Ext->ActiveMask & ~doorbell;

    while (completed != 0U) {
        for (slot = 0; slot < Ext->NumSlots; slot++) {
            if (completed & (1U << slot)) {
                completed &= ~(1U << slot);
                WinUfsCompleteSlot(Ext, slot);
            }
        }
        doorbell = WinUfsReadReg(Ext, UFS_REG_UTRL_DOORBELL);
        completed = Ext->ActiveMask & ~doorbell;
    }

    if (is & UFS_INT_FATAL_MASK) {
        /* Fail any remaining active requests so Storport triggers bus reset cleanly. */
        ULONG remaining = Ext->ActiveMask;
        for (slot = 0; slot < Ext->NumSlots; slot++) {
            if (remaining & (1U << slot)) {
                PSTORAGE_REQUEST_BLOCK srb = Ext->Slots[slot].Srb;
                Ext->ActiveMask &= ~(1U << slot);
                Ext->AllocatedMask &= ~(1U << slot);
                Ext->Slots[slot].InUse = FALSE;
                Ext->Slots[slot].Srb = NULL;
                if (srb) {
                    SrbSetSrbStatus(srb, SRB_STATUS_ERROR);
                    StorPortNotification(RequestComplete, Ext, srb);
                }
            }
        }
    }

    return TRUE;
}

BOOLEAN WinUfsResetController(PWINUFS_EXT Ext)
{
    ULONG slot;
    ULONG active = Ext->ActiveMask;

    WinUfsWriteReg(Ext, UFS_REG_INTERRUPT_ENABLE, 0);
    if (active != 0U) {
        WinUfsWriteReg(Ext, UFS_REG_UTRL_CLEAR, ~active);
        (void)WinUfsWaitReg(Ext, UFS_REG_UTRL_DOORBELL, active, 0U, 500);
    }

    for (slot = 0; slot < Ext->NumSlots; slot++) {
        if (Ext->Slots[slot].InUse) {
            PSTORAGE_REQUEST_BLOCK srb = Ext->Slots[slot].Srb;
            Ext->Slots[slot].InUse = FALSE;
            Ext->Slots[slot].Srb = NULL;
            if (srb) {
                SrbSetSrbStatus(srb, SRB_STATUS_BUS_RESET);
                StorPortNotification(RequestComplete, Ext, srb);
            }
        }
    }
    Ext->AllocatedMask = 0;
    Ext->ActiveMask = 0;

    return WinUfsHwInit(Ext);
}

/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "dada_audio_km.h"

#define DADA_SWR2_PHYS      0x07630000ULL
#define DADA_SWR2_SIZE      0x00006000u
#define DADA_VA_MACRO_PHYS  0x07660000ULL
#define DADA_VA_MACRO_SIZE  0x00004000u
#define DADA_TX_MACRO_PHYS  0x06AE0000ULL
#define DADA_TX_MACRO_SIZE  0x00002000u
#define DADA_LPI_TLMM_PHYS  0x07760000ULL
#define DADA_LPI_TLMM_SIZE  0x00010000u

struct _DADA_MIC_CTX {
    PUCHAR Bus;
    PUCHAR Va;
    PUCHAR Tx;
    PUCHAR LpiPins;
    ULONG SavedLpiPin[4];
    ULONG SavedReset[2];
    ULONG SavedTxClk[2];
    ULONG SavedVaClk[4];
    ULONG SavedBusCfg;
    VOID (*Service)(PDADA_AUDIO_DEV, PVOID);
    PVOID ServiceCtx;
    ULONG CmdId;
    ULONGLONG SettleAt;
    BOOLEAN ResetClaimed;
};

static const ULONG kLpiPinNums[4] = { 0u, 1u, 2u, 14u };
static const ULONG kVaSaveRegs[4] = { 0x00u, 0x04u, 0x08u, 0x80u };

static PUCHAR MapUncached(ULONGLONG phys, ULONG size) {
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)phys;
    return (PUCHAR)MmMapIoSpaceEx(pa, size, PAGE_READWRITE | PAGE_NOCACHE);
}

static VOID MicWaitMs(PDADA_AUDIO_DEV dev, PDADA_MIC_CTX mic, ULONG ms) {
    for (ULONG i = 0; i < ms; i++) {
        if (mic->Service) mic->Service(dev, mic->ServiceCtx);
        DadaSleepMs(1);
    }
}

static VOID WcdResetOutput(PDADA_AUDIO_DEV dev, ULONG orig_ctl, BOOLEAN high) {
    PUCHAR pin = DadaTlmmPin(dev, DADA_GPIO_WCD_RESET);
    DadaMmioWrite32(pin, 4, high ? DADA_TLMM_OUT_HIGH : 0u);
    DadaMmioWrite32(pin, 0, DadaTlmmClaimOutputCtl(orig_ctl, 6u));
    KeMemoryBarrier();
}

static NTSTATUS MicSdwTransfer(
    PDADA_AUDIO_DEV dev,
    PDADA_MIC_CTX mic,
    BOOLEAN is_read,
    ULONG reg,
    ULONG *val_io,
    BOOLEAN broadcast
) {
    BOOLEAN bank_switch = broadcast && (reg == 0x60u || reg == 0x70u);
    ULONG id = bank_switch ? 15u : (mic->CmdId = (mic->CmdId % 14u) + 1u);
    for (ULONG i = 0; ((DadaMmioRead32(mic->Bus, 0x5050u) >> 8) & 31u) >= 8u; i++) {
        if (i == 100u) return STATUS_IO_TIMEOUT;
        MicWaitMs(dev, mic, 1u);
    }
    if (bank_switch) DadaMmioWrite32(mic->Bus, 0x5008u, 1u << 10);
    ULONG cmd = reg | (id << 16) | ((broadcast ? 15u : 1u) << 20) | ((is_read ? 1u : (*val_io & 0xFFu)) << 24);
    if (is_read) KeStallExecutionProcessor(100);
    DadaMmioWrite32(mic->Bus, is_read ? 0x5024u : 0x5020u, cmd);
    if (!is_read) KeStallExecutionProcessor(150);
    if (is_read || broadcast) MicWaitMs(dev, mic, 1u);
    if (!is_read && !bank_switch) return STATUS_SUCCESS;

    for (ULONG i = 0; i < 100u; i++) {
        if (bank_switch) {
            if ((DadaMmioRead32(mic->Bus, 0x104Cu) & 1u) == (reg == 0x70u ? 1u : 0u)) {
                return STATUS_SUCCESS;
            }
        } else if ((DadaMmioRead32(mic->Bus, 0x5050u) >> 16) & 31u) {
            ULONG data = DadaMmioRead32(mic->Bus, 0x5040u);
            if (((data >> 8) & 15u) == id) {
                *val_io = data & 0xFFu;
                return STATUS_SUCCESS;
            }
        }
        MicWaitMs(dev, mic, 1u);
    }
    return STATUS_IO_TIMEOUT;
}

static NTSTATUS MicSdwWrite(PDADA_AUDIO_DEV dev, PDADA_MIC_CTX mic, ULONG reg, ULONG val) {
    return MicSdwTransfer(dev, mic, FALSE, reg, &val, FALSE);
}

static NTSTATUS MicRunSequence(PDADA_AUDIO_DEV dev, PDADA_MIC_CTX mic, const DADA_MIC_REG_OP *seq, ULONG count) {
    for (ULONG i = 0; i < count; i++) {
        const DADA_MIC_REG_OP *op = &seq[i];
        if (op->Space == 3u) {
            MicWaitMs(dev, mic, op->Value);
        } else if (op->Space == 2u) {
            NTSTATUS st = MicSdwWrite(dev, mic, op->Reg, op->Value);
            if (!NT_SUCCESS(st)) return st;
        } else {
            DadaMmioWrite32(op->Space == 1u ? mic->Va : mic->Tx, op->Reg, op->Value);
        }
    }
    return STATUS_SUCCESS;
}

NTSTATUS DadaMicStart(
    PDADA_AUDIO_DEV dev,
    PDADA_MIC_CTX *out_mic,
    VOID (*service_cb)(PDADA_AUDIO_DEV, PVOID),
    PVOID service_ctx
) {
    *out_mic = NULL;
    PDADA_MIC_CTX mic = (PDADA_MIC_CTX)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*mic), DADA_AUDIO_TAG);
    if (!mic) return STATUS_INSUFFICIENT_RESOURCES;

    mic->Service = service_cb;
    mic->ServiceCtx = service_ctx;
    mic->Bus = MapUncached(DADA_SWR2_PHYS, DADA_SWR2_SIZE);
    mic->Va = MapUncached(DADA_VA_MACRO_PHYS, DADA_VA_MACRO_SIZE);
    mic->Tx = MapUncached(DADA_TX_MACRO_PHYS, DADA_TX_MACRO_SIZE);
    mic->LpiPins = MapUncached(DADA_LPI_TLMM_PHYS, DADA_LPI_TLMM_SIZE);

    NTSTATUS status = STATUS_INSUFFICIENT_RESOURCES;
    if (!mic->Bus || !mic->Va || !mic->Tx || !mic->LpiPins || !dev->Tlmm) goto fail;

    if (DadaMmioRead32(mic->Bus, 0) != 0x02010000u) {
        status = STATUS_DEVICE_CONFIGURATION_ERROR;
        goto fail;
    }

    mic->SavedBusCfg = DadaMmioRead32(mic->Bus, 4u);
    mic->SavedReset[0] = DadaMmioRead32(DadaTlmmPin(dev, DADA_GPIO_WCD_RESET), 0u);
    mic->SavedReset[1] = DadaMmioRead32(DadaTlmmPin(dev, DADA_GPIO_WCD_RESET), 4u);
    for (ULONG i = 0; i < 4u; i++) {
        ULONG off = kLpiPinNums[i] * 0x1000u;
        mic->SavedLpiPin[i] = DadaMmioRead32(mic->LpiPins, off);
        DadaMmioWrite32(mic->LpiPins, off, (mic->SavedLpiPin[i] & ~0x3FFu) | (i == 1u ? 6u : 4u));
    }
    for (ULONG i = 0; i < 2u; i++) mic->SavedTxClk[i] = DadaMmioRead32(mic->Tx, i * 4u);
    for (ULONG i = 0; i < 4u; i++) mic->SavedVaClk[i] = DadaMmioRead32(mic->Va, kVaSaveRegs[i]);
    mic->ResetClaimed = TRUE;

    /* Reset WCD9395 via gpio101 (low -> macro clocks on -> high) */
    WcdResetOutput(dev, mic->SavedReset[0], FALSE);
    MicWaitMs(dev, mic, 20u);

    DadaMmioWrite32(mic->Tx, 0x00u, 1u);
    DadaMmioWrite32(mic->Tx, 0x04u, 1u);
    DadaMmioWrite32(mic->Va, 0x00u, 1u);
    DadaMmioWrite32(mic->Va, 0x04u, 1u);
    DadaMmioWrite32(mic->Va, 0x80u, 2u);
    DadaMmioWrite32(mic->Tx, 0x88u, 0x60u);
    DadaMmioWrite32(mic->Tx, 0xA4u, 0x0Cu);
    for (ULONG i = 0; i < 6u; i++) DadaMmioWrite32(mic->Tx, 0xC0u + i * 4u, 0x0Eu);
    DadaMmioWrite32(mic->Va, 0xA4u, 0x0Cu);
    DadaMmioWrite32(mic->Va, 0xDCu, 0x06u);
    for (ULONG i = 0; i < 3u; i++) DadaMmioWrite32(mic->Va, 0xD0u + i * 4u, 0xCCu);
    DadaMmioWrite32(mic->Va, 0x08u, 3u);
    MicWaitMs(dev, mic, 1u);
    DadaMmioWrite32(mic->Va, 0x08u, 1u);

    WcdResetOutput(dev, mic->SavedReset[0], TRUE);
    MicWaitMs(dev, mic, 20u);

    /* Bring up SoundWire master swr2 (0x07630000) and enumerate WCD9395 TX slave */
    DadaMmioWrite32(mic->Bus, 0x08u, 1u);
    MicWaitMs(dev, mic, 1u);
    DadaMmioWrite32(mic->Bus, 0x08u, 0u);
    DadaMmioWrite32(mic->Bus, 0x101Cu, 0x5000Fu);
    DadaMmioWrite32(mic->Bus, 0x105Cu, 0x5000Fu);
    DadaMmioWrite32(mic->Bus, 0x500u, 1u);
    DadaMmioWrite32(mic->Bus, 0x1048u, DadaMmioRead32(mic->Bus, 0x1048u) | (31u << 17));
    DadaMmioWrite32(mic->Bus, 0x18u, 1u);
    DadaMmioWrite32(mic->Bus, 0x5060u, 1u);
    DadaMmioWrite32(mic->Bus, 0x314u, 0x80000003u);
    DadaMmioWrite32(mic->Bus, 0x5004u, 0u);
    DadaMmioWrite32(mic->Bus, 0x5008u, MAXULONG);
    DadaMmioWrite32(mic->Bus, 0x04u, 2u);
    DadaMmioWrite32(mic->Bus, 0x04u, 3u);

    for (ULONG i = 0; !(DadaMmioRead32(mic->Bus, 0x1090u) & 4u); i++) {
        if (i == 200u) {
            status = STATUS_IO_TIMEOUT;
            goto fail;
        }
        MicWaitMs(dev, mic, 1u);
    }

    ULONG sdw_id = 0;
    for (ULONG i = 0; i < 25u; i++) {
        status = MicSdwTransfer(dev, mic, TRUE, 0x50u, &sdw_id, FALSE);
        if (NT_SUCCESS(status) && sdw_id == 0x23u) break;
        MicWaitMs(dev, mic, 1u);
    }
    dev->MicSdwId = sdw_id;
    if (!NT_SUCCESS(status) || sdw_id != 0x23u) {
        status = STATUS_DEVICE_CONFIGURATION_ERROR;
        goto fail;
    }

    status = MicSdwWrite(dev, mic, 0x3001u, 0xC0u);
    if (!NT_SUCCESS(status)) goto fail;
    MicWaitMs(dev, mic, 10u);
    status = MicSdwWrite(dev, mic, 0x3001u, 0x80u);
    if (!NT_SUCCESS(status)) goto fail;

    da_u32 bias_cnt = 0;
    const DADA_MIC_REG_OP *bias_seq = DadaMicGetBiasSequence(&bias_cnt);
    status = MicRunSequence(dev, mic, bias_seq, bias_cnt);
    if (!NT_SUCCESS(status)) goto fail;

    /* Configure SoundWire PDM data ports: Slave Port 1 (ADC1/2) -> Master Port 3 (0x1324) */
    for (ULONG bank = 0; bank < 2u; bank++) {
        for (ULONG port = 0; port < 2u; port++) {
            ULONG host = 0x1324u + port * 0x100u + bank * 0x40u;
            ULONG slave = 0x120u + port * 0x100u + bank * 0x10u;
            DadaMmioWrite32(mic->Bus, host, ((port ? 2u : 3u) << 24) | 3u);
            DadaMmioWrite32(mic->Bus, host + 4u, port + 1u);
            status = MicSdwWrite(dev, mic, slave + 2u, 3u);
            if (!NT_SUCCESS(status)) goto fail;
            status = MicSdwWrite(dev, mic, slave + 8u, port + 1u);
            if (!NT_SUCCESS(status)) goto fail;
            status = MicSdwWrite(dev, mic, slave, port ? 2u : 3u);
            if (!NT_SUCCESS(status)) goto fail;
        }
    }

    ULONG next_bank = (DadaMmioRead32(mic->Bus, 0x104Cu) & 1u) ^ 1u;
    ULONG divider = 1u;
    status = MicSdwTransfer(dev, mic, FALSE, next_bank ? 0xF0u : 0xE0u, &divider, TRUE);
    if (!NT_SUCCESS(status)) goto fail;
    ULONG shape = 15u;
    status = MicSdwTransfer(dev, mic, FALSE, next_bank ? 0x70u : 0x60u, &shape, TRUE);
    if (!NT_SUCCESS(status)) goto fail;

    /* Reset DEC0/DEC1 TX Macro paths to clean 48 kHz defaults */
    for (ULONG d = 0; d < 2u; d++) {
        static const ULONG kDecRegs[] = { 0x400u, 0x404u, 0x408u, 0x40Cu, 0x418u, 0x41Cu, 0x420u };
        static const ULONG kDecVals[] = { 0x04u,  0x10u,  0x0Bu,  0x00u,  0x01u,  0x3Cu,  0x20u  };
        for (ULONG j = 0; j < RTL_NUMBER_OF(kDecRegs); j++) {
            DadaMmioWrite32(mic->Tx, kDecRegs[j] + d * 0x80u, kDecVals[j]);
        }
    }
    DadaMmioWrite32(mic->Tx, 0x42Cu, 0x0Au);

    da_u32 start_cnt = 0;
    const DADA_MIC_REG_OP *start_seq = DadaMicGetStartSequence(&start_cnt);
    status = MicRunSequence(dev, mic, start_seq, start_cnt);
    if (!NT_SUCCESS(status)) goto fail;

    mic->SettleAt = KeQueryInterruptTime() + 2800000ULL; /* 280 ms HPF settle */
    dev->MicStatus = STATUS_SUCCESS;
    *out_mic = mic;
    return STATUS_SUCCESS;

fail:
    dev->MicStatus = status;
    DadaMicStop(dev, mic);
    return status;
}

VOID DadaMicStop(PDADA_AUDIO_DEV dev, PDADA_MIC_CTX mic) {
    if (!mic) return;
    if (mic->ResetClaimed) {
        DadaMmioWrite32(mic->Bus, 4u, 0u);
        PUCHAR rst_pin = DadaTlmmPin(dev, DADA_GPIO_WCD_RESET);
        DadaMmioWrite32(rst_pin, 4u, mic->SavedReset[1]);
        DadaMmioWrite32(rst_pin, 0u, mic->SavedReset[0]);
        for (ULONG d = 0; d < 2u; d++) DadaMmioWrite32(mic->Tx, 0x400u + d * 0x80u, 4u);
        for (ULONG i = 0; i < 2u; i++) DadaMmioWrite32(mic->Tx, i * 4u, mic->SavedTxClk[i]);
        for (ULONG i = 0; i < 4u; i++) {
            DadaMmioWrite32(mic->Va, kVaSaveRegs[i], mic->SavedVaClk[i]);
            DadaMmioWrite32(mic->LpiPins, kLpiPinNums[i] * 0x1000u, mic->SavedLpiPin[i]);
        }
        DadaMmioWrite32(mic->Bus, 4u, mic->SavedBusCfg);
        KeMemoryBarrier();
    }
    if (mic->Bus) MmUnmapIoSpace(mic->Bus, DADA_SWR2_SIZE);
    if (mic->Va) MmUnmapIoSpace(mic->Va, DADA_VA_MACRO_SIZE);
    if (mic->Tx) MmUnmapIoSpace(mic->Tx, DADA_TX_MACRO_SIZE);
    if (mic->LpiPins) MmUnmapIoSpace(mic->LpiPins, DADA_LPI_TLMM_SIZE);
    ExFreePoolWithTag(mic, DADA_AUDIO_TAG);
}

VOID DadaMicPoll(PDADA_MIC_CTX mic) {
    if (!mic || !mic->SettleAt || KeQueryInterruptTime() < mic->SettleAt) return;
    da_u32 cnt = 0;
    const DADA_MIC_REG_OP *seq = DadaMicGetSettledSequence(&cnt);
    for (ULONG i = 0; i < cnt; i++) {
        DadaMmioWrite32(mic->Tx, seq[i].Reg, seq[i].Value);
    }
    mic->SettleAt = 0;
}

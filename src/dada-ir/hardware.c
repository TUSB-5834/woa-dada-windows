/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "ir.h"
#include "../dada-smmu/abi.h"
#include "../platform/lock.h"

/* GENI SE registers */
#define SE_FORCE_DEFAULT        0x020u
#define SE_OUTPUT_CTRL          0x024u
#define SE_CGC_CTRL             0x028u
#define SE_GENI_STATUS          0x040u
#define SE_GENI_FW_REV_RO       0x068u
#define SE_GENI_IF_DISABLE_RO   0x06Cu
#define SE_GENI_DMA_MODE_EN     0x258u
#define SE_SPI_TX_TRANS_LEN     0x26Cu
#define SE_M_CMD_CTRL           0x604u
#define SE_M_IRQ_EN             0x614u
#define SE_M_IRQ_CLEAR          0x618u
#define SE_S_IRQ_EN             0x644u
#define SE_S_IRQ_CLEAR          0x648u
#define SE_DMA_TX_IRQ_CLR       0xC44u
#define SE_DMA_RX_IRQ_CLR       0xD44u
#define SE_GSI_EVENT_EN         0xE18u
#define SE_IRQ_EN               0xE1Cu
#define SE_WRAP_0E30            0xE30u
#define SE_DMA_IF_EN_RO         0xE40u

/* GPII per-instance register offsets */
#define GPI_CH_CNTXT(k)         (0x0000u + 0x80u * (k))
#define GPI_CH_QOS(k)           (0x005Cu + 0x80u * (k))
#define GPI_CH_SCRATCH(k)       (0x0060u + 0x80u * (k))
#define GPI_EV_CNTXT            0x1000u
#define GPI_CH_DB(k)            (0x2000u + 0x08u * (k))
#define GPI_EV_DB               0x2100u
#define GPI_STATUS              0x3000u
#define GPI_CH_CMD              0x3008u
#define GPI_EV_CMD              0x3010u
#define GPI_TYPE_IRQ_MSK        0x3088u
#define GPI_SRC_CH_IRQ          0x3090u
#define GPI_SRC_EV_IRQ          0x3094u
#define GPI_SRC_CH_IRQ_MSK      0x3098u
#define GPI_SRC_EV_IRQ_MSK      0x309Cu
#define GPI_SRC_CH_IRQ_CLR      0x30A0u
#define GPI_SRC_EV_IRQ_CLR      0x30A4u
#define GPI_SRC_IEOB_MSK        0x30B8u
#define GPI_SRC_IEOB_CLR        0x30C0u
#define GPI_GLOB_IRQ_STTS       0x3100u
#define GPI_GLOB_IRQ_EN         0x3108u
#define GPI_GLOB_IRQ_CLR        0x3110u
#define GPI_GPII_IRQ_EN         0x3120u
#define GPI_ERRL                0x3200u

/* Context field offsets */
#define C_CONFIG                0x00u
#define C_R_LENGTH              0x04u
#define C_RING_BASE_LSB         0x08u
#define C_RING_BASE_MSB         0x0Cu
#define C_RING_RP_LSB           0x10u
#define C_RING_INT_MOD          0x20u
#define C_RING_MSI_LSB          0x28u
#define C_RING_MSI_MSB          0x2Cu
#define C_RING_RP_UPD_LSB       0x30u
#define C_RING_RP_UPD_MSB       0x34u

#define CH_STATE(v)             (((v) >> 20) & 0xFu)
#define CH_STATE_MASK           0x00F00000u
#define CH_STATE_ERROR          0xFu

#define GPI_OP_ALLOCATE         0u
#define GPI_OP_START            1u
#define GPI_OP_STOP             2u
#define GPI_OP_RESET            9u
#define GPI_OP_DE_ALLOC         10u

#define CBCR_CLK_OFF            (1u << 31)

#define EV_OFF_IN_POOL          0u
#define TX_OFF_IN_POOL          256u
#define RX_OFF_IN_POOL          512u

static ULONG Rd(PUCHAR base, ULONG offset) {
    return READ_REGISTER_ULONG((PULONG)(base + offset));
}

static VOID Wr(PUCHAR base, ULONG offset, ULONG value) {
    WRITE_REGISTER_ULONG((PULONG)(base + offset), value);
    KeMemoryBarrier();
}

static VOID SleepUs(ULONG us) {
    if (us <= 200u) {
        KeStallExecutionProcessor(us);
    } else {
        LARGE_INTEGER delay;
        delay.QuadPart = -(LONGLONG)us * 10LL;
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
    }
}

/* Safety invariant: IR LED MOSFET gate (GPIO29) MUST stay driven LOW whenever not transmitting. */
static VOID PinIdleLow(PDADA_IR_DEV dev) {
    if (!dev->Pin) return;
    ULONG base_ctl = dev->PinSaved ? (dev->SavedPinCtl & ~0x3FFu) : 0u;
    Wr(dev->Pin, 0x04u, 0u);
    Wr(dev->Pin, 0x00u, base_ctl | DADA_IR_GPIO29_IDLE_CTL);
    dev->Snap.Gpio29IdleCtl = Rd(dev->Pin, 0x00u);
}

static VOID PinActiveMosi(PDADA_IR_DEV dev) {
    if (!dev->Pin) return;
    ULONG base_ctl = dev->PinSaved ? (dev->SavedPinCtl & ~0x3FFu) : 0u;
    Wr(dev->Pin, 0x00u, base_ctl | DADA_IR_GPIO29_ACTIVE_CTL);
}

static ULONG GpiState(PDADA_IR_DEV dev, ULONG idx) {
    ULONG off = (idx == 2u) ? GPI_EV_CNTXT : GPI_CH_CNTXT(idx);
    return CH_STATE(Rd(dev->Gpi, off + C_CONFIG));
}

static NTSTATUS GpiCommand(PDADA_IR_DEV dev, ULONG idx, ULONG opcode, ULONG want_state) {
    BOOLEAN is_ev = (idx == 2u);
    ULONG src = is_ev ? GPI_SRC_EV_IRQ : GPI_SRC_CH_IRQ;
    ULONG clr = is_ev ? GPI_SRC_EV_IRQ_CLR : GPI_SRC_CH_IRQ_CLR;
    ULONG bit = is_ev ? 1u : (1u << idx);
    ULONG chid = is_ev ? 0u : idx;

    Wr(dev->Gpi, clr, bit);
    Wr(dev->Gpi, is_ev ? GPI_EV_CMD : GPI_CH_CMD, (opcode << 24) | chid);

    for (ULONG i = 0u; i < 1000u; i++) {
        ULONG val = Rd(dev->Gpi, is_ev ? GPI_EV_CNTXT : GPI_CH_CNTXT(idx));
        if (val == MAXULONG) return STATUS_IO_DEVICE_ERROR;
        ULONG st = CH_STATE(val);
        if (opcode == GPI_OP_DE_ALLOC) {
            ULONG irq = Rd(dev->Gpi, src);
            if (irq != MAXULONG && (irq & bit)) return STATUS_SUCCESS;
            if (st == 0u) return STATUS_SUCCESS;
        } else {
            if (st == want_state) return STATUS_SUCCESS;
            if (st == CH_STATE_ERROR) return STATUS_IO_DEVICE_ERROR;
        }
        SleepUs(100u);
    }
    return STATUS_IO_TIMEOUT;
}

static VOID GpiMasks(PDADA_IR_DEV dev, BOOLEAN restore) {
    const ULONG offs[6] = {
        GPI_TYPE_IRQ_MSK, GPI_SRC_CH_IRQ_MSK, GPI_SRC_EV_IRQ_MSK,
        GPI_SRC_IEOB_MSK, GPI_GLOB_IRQ_EN, GPI_GPII_IRQ_EN
    };
    const ULONG vals[6] = { 0u, 3u, 1u, 1u, 0u, 0u };

    if (!restore) {
        for (ULONG i = 0u; i < 6u; i++) {
            ULONG v = Rd(dev->Gpi, offs[i]);
            if (v == MAXULONG) return;
            dev->SavedMasks[i] = v;
        }
        dev->MasksSaved = TRUE;
    } else if (!dev->MasksSaved) {
        return;
    }

    for (ULONG i = 0u; i < 6u; i++) {
        Wr(dev->Gpi, offs[i], restore ? dev->SavedMasks[i] : vals[i]);
    }
    if (restore) dev->MasksSaved = FALSE;
}

static VOID GpiProgramRing(PDADA_IR_DEV dev, ULONG offset, ULONGLONG phys, ULONG config) {
    ULONG keep = Rd(dev->Gpi, offset + C_CONFIG) & CH_STATE_MASK;
    Wr(dev->Gpi, offset + C_CONFIG, keep | config);
    Wr(dev->Gpi, offset + C_R_LENGTH, DADA_IR_RING_BYTES);
    Wr(dev->Gpi, offset + C_RING_BASE_LSB, (ULONG)(phys & 0xFFFFFFFFULL));
    Wr(dev->Gpi, offset + C_RING_BASE_MSB, (ULONG)(phys >> 32));
}

static NTSTATUS StopGpi(PDADA_IR_DEV dev) {
    dev->Ready = FALSE;
    dev->Snap.Ready = 0u;
    PinIdleLow(dev);

    if (!dev->Gpi || !dev->Se) return STATUS_SUCCESS;

    Wr(dev->Gpi, GPI_TYPE_IRQ_MSK, 0u);

    /* Abort/cancel any in-flight GENI SE master command. */
    for (ULONG cmd = 4u; cmd >= 2u && (Rd(dev->Se, SE_GENI_STATUS) & 1u); cmd >>= 1) {
        Wr(dev->Se, SE_M_CMD_CTRL, cmd);
        for (ULONG i = 0u; i < 100u && (Rd(dev->Se, SE_GENI_STATUS) & 1u); i++) {
            SleepUs(1000u);
        }
    }

    for (ULONG n = 2u; n > 0u; n--) {
        ULONG ch = n - 1u;
        if (!dev->Owned[ch]) continue;
        ULONG st = GpiState(dev, ch);
        if (st == 2u || st == 4u) {
            (VOID)GpiCommand(dev, ch, GPI_OP_STOP, 3u);
        }
    }

    NTSTATUS status = STATUS_SUCCESS;
    for (ULONG i = 0u; i < 3u; i++) {
        if (!dev->Owned[i]) continue;
        status = GpiCommand(dev, i, GPI_OP_RESET, 1u);
        if (NT_SUCCESS(status)) {
            status = GpiCommand(dev, i, GPI_OP_DE_ALLOC, 0u);
        }
        if (!NT_SUCCESS(status)) {
            dev->Pinned = TRUE;
            dev->Snap.Pinned = 1u;
            return status;
        }
        dev->Owned[i] = FALSE;
        ULONG off = (i == 2u) ? GPI_EV_CNTXT : GPI_CH_CNTXT(i);
        Wr(dev->Gpi, off + C_R_LENGTH, 0u);
        Wr(dev->Gpi, off + C_RING_BASE_LSB, 0u);
        Wr(dev->Gpi, off + C_RING_BASE_MSB, 0u);
    }

    Wr(dev->Gpi, GPI_SRC_CH_IRQ_CLR, 3u);
    Wr(dev->Gpi, GPI_SRC_EV_IRQ_CLR, 1u);
    Wr(dev->Gpi, GPI_SRC_IEOB_CLR, 1u);
    Wr(dev->Gpi, GPI_GLOB_IRQ_CLR, Rd(dev->Gpi, GPI_GLOB_IRQ_STTS));
    GpiMasks(dev, TRUE);
    Wr(dev->Se, SE_GSI_EVENT_EN, 0u);

    if ((Rd(dev->Se, SE_GENI_STATUS) & 1u) || (Rd(dev->Se, SE_DMA_IF_EN_RO) & 1u)) {
        dev->Pinned = TRUE;
        dev->Snap.Pinned = 1u;
        return STATUS_IO_TIMEOUT;
    }

    return STATUS_SUCCESS;
}

static NTSTATUS ClocksOn(PDADA_IR_DEV dev) {
    if (!dev->Gcc) return STATUS_INVALID_DEVICE_STATE;
    if (!dev->ClocksSaved) {
        PLATFORM_LOCK_GUARD guard = { 0 };
        NTSTATUS lock_st = PlatformGccVoteLockAcquire(&guard);
        if (!NT_SUCCESS(lock_st)) {
            dev->Snap.ClockStatus = (int32_t)lock_st;
            return lock_st;
        }
        ULONG old = Rd(dev->Gcc, DADA_IR_GCC_VOTE_REG);
        if (old == MAXULONG) {
            PlatformLockRelease(&guard);
            dev->Snap.ClockStatus = (int32_t)STATUS_IO_DEVICE_ERROR;
            return STATUS_IO_DEVICE_ERROR;
        }
        dev->SavedVote = old;
        dev->ChangedVote = DADA_IR_GCC_VOTE_ALL & ~old;
        dev->ClocksSaved = TRUE;
        Wr(dev->Gcc, DADA_IR_GCC_VOTE_REG, old | DADA_IR_GCC_VOTE_ALL);
        BOOLEAN ok = (Rd(dev->Gcc, DADA_IR_GCC_VOTE_REG) & DADA_IR_GCC_VOTE_ALL) == DADA_IR_GCC_VOTE_ALL;
        PlatformLockRelease(&guard);
        if (!ok) {
            dev->Snap.ClockStatus = (int32_t)STATUS_IO_DEVICE_ERROR;
            return STATUS_IO_DEVICE_ERROR;
        }
    }

    const ULONG halts[5] = {
        DADA_IR_GCC_HALT_CORE, DADA_IR_GCC_HALT_S_AHB,
        DADA_IR_GCC_HALT_M_AHB, DADA_IR_GCC_HALT_CORE_2X,
        DADA_IR_GCC_HALT_S7
    };
    for (ULONG h = 0u; h < 5u; h++) {
        ULONG retry;
        for (retry = 0u; retry < 200u; retry++) {
            if (!(Rd(dev->Gcc, halts[h]) & CBCR_CLK_OFF)) break;
            SleepUs(100u);
        }
        if (retry == 200u) {
            dev->Snap.ClockStatus = (int32_t)STATUS_IO_TIMEOUT;
            return STATUS_IO_TIMEOUT;
        }
    }

    ULONG dfs_cmd = Rd(dev->Gcc, DADA_IR_GCC_S7_DFS_CMD);
    dev->Snap.DfsEnabled = (dfs_cmd != MAXULONG && (dfs_cmd & 1u)) ? 1u : 0u;
    dev->Snap.DfsLevelCount = 0u;
    for (ULONG l = 0u; l < 8u; l++) {
        uint32_t rate = DadaIrDecodeRcgRateHz(
            Rd(dev->Gcc, DADA_IR_GCC_S7_DFS_CFG(l)),
            Rd(dev->Gcc, DADA_IR_GCC_S7_DFS_M(l)),
            Rd(dev->Gcc, DADA_IR_GCC_S7_DFS_N(l)));
        dev->Snap.DfsRatesHz[l] = rate;
        if (rate != 0u) dev->Snap.DfsLevelCount++;
    }

    uint32_t rcg_rate = DadaIrDecodeRcgRateHz(
        Rd(dev->Gcc, DADA_IR_GCC_S7_CFG_RCGR),
        Rd(dev->Gcc, DADA_IR_GCC_S7_M_REG),
        Rd(dev->Gcc, DADA_IR_GCC_S7_N_REG));
    if (rcg_rate == 0u) rcg_rate = 19200000u;

    /* If DFS reports enabled but all decoded table entries are 0, fall back to active RCG. */
    int use_dfs = (dev->Snap.DfsEnabled && dev->Snap.DfsLevelCount > 0u) ? 1 : 0;
    if (!use_dfs) {
        dev->Snap.DfsRatesHz[0] = rcg_rate;
    }

    uint32_t idx = 0u, div = 0u, actual = 0u;
    if (!DadaIrSelectSpiClock(use_dfs, dev->Snap.DfsRatesHz, rcg_rate,
                              DADA_IR_DEFAULT_SPI_HZ, &idx, &div, &actual)) {
        dev->Snap.ClockStatus = (int32_t)STATUS_DEVICE_CONFIGURATION_ERROR;
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    dev->Snap.SelectedClkIdx = idx;
    dev->Snap.SelectedSrcHz = use_dfs ? dev->Snap.DfsRatesHz[idx] : rcg_rate;
    dev->Snap.SelectedDiv = div;
    dev->Snap.ActualSpiHz = actual;
    dev->Snap.ClockStatus = (int32_t)STATUS_SUCCESS;
    return STATUS_SUCCESS;
}

static VOID ClocksOff(PDADA_IR_DEV dev) {
    if (dev->ClocksSaved && dev->Gcc) {
        /* Only clear IR's private SE7 clock bit; never clear QUPv3 wrap 1 shared
         * wrapper bits (0x00f) which dada_bluetooth (SE2) may still rely on! */
        ULONG private_vote = dev->ChangedVote & DADA_IR_GCC_VOTE_S7;
        if (private_vote) {
            PLATFORM_LOCK_GUARD guard = { 0 };
            BOOLEAN locked = NT_SUCCESS(PlatformGccVoteLockAcquire(&guard));
            ULONG cur = Rd(dev->Gcc, DADA_IR_GCC_VOTE_REG);
            if (cur != MAXULONG) {
                Wr(dev->Gcc, DADA_IR_GCC_VOTE_REG, cur & ~private_vote);
            }
            if (locked) PlatformLockRelease(&guard);
        }
        dev->ClocksSaved = FALSE;
        dev->ChangedVote = 0u;
    }
}

static NTSTATUS EnsureSmmuConfigured(PDADA_IR_DEV dev, BOOLEAN allow_wait) {
    if (dev->Snap.SmmuStatus == (int32_t)STATUS_SUCCESS && dev->Snap.SmmuRouteReason == DSB_OK &&
        dev->Snap.SmmuSlot0 < 128u && dev->Snap.SmmuSlot1 < 128u) {
        return STATUS_SUCCESS;
    }

    WDFIOTARGET target = NULL;
    NTSTATUS status = WdfIoTargetCreate(dev->Device, WDF_NO_OBJECT_ATTRIBUTES, &target);
    if (!NT_SUCCESS(status)) {
        dev->Snap.SmmuStatus = (int32_t)status;
        return status;
    }

    DECLARE_CONST_UNICODE_STRING(name, DADA_SMMU_DEVICE_NT_PATH);
    WDF_IO_TARGET_OPEN_PARAMS open_params;
    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&open_params, (PUNICODE_STRING)&name,
                                                GENERIC_READ | GENERIC_WRITE);
    open_params.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;

    ULONG max_attempts = allow_wait ? 100u : 1u;
    for (ULONG attempt = 0u; attempt < max_attempts; attempt++) {
        status = WdfIoTargetOpen(target, &open_params);
        if (NT_SUCCESS(status)) break;
        if (status != STATUS_OBJECT_NAME_NOT_FOUND && status != STATUS_NO_SUCH_DEVICE) break;
        if (attempt + 1u < max_attempts) SleepUs(100000u);
    }
    if (NT_SUCCESS(status)) {
        DADA_SMMU_MAP_REQ req;
        DADA_SMMU_MAP_REPLY rep;
        RtlZeroMemory(&req, sizeof(req));
        RtlZeroMemory(&rep, sizeof(rep));
        req.size = sizeof(req);
        req.version = DADA_SMMU_BROKER_VERSION;
        req.client_tag = DADA_SMMU_TAG_IR;
        req.count = 2u;
        req.ids[0] = 0x0436u;
        req.ids[1] = 0x0423u;
        req.masks[0] = 0u;
        req.masks[1] = 0u;

        WDF_MEMORY_DESCRIPTOR in_desc, out_desc;
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&in_desc, &req, sizeof(req));
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&out_desc, &rep, sizeof(rep));

        WDF_REQUEST_SEND_OPTIONS opts;
        WDF_REQUEST_SEND_OPTIONS_INIT(&opts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
        WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&opts, WDF_REL_TIMEOUT_IN_MS(500));

        status = WdfIoTargetSendIoctlSynchronously(target, NULL, DADA_SMMU_MAP_STREAMS_IOCTL,
                                                   &in_desc, &out_desc, &opts, NULL);
        dev->Snap.SmmuRouteReason = rep.route_reason;
        dev->Snap.SmmuSlot0 = rep.slots[0];
        dev->Snap.SmmuSlot1 = rep.slots[1];
        dev->Snap.SmmuS2cr = rep.s2cr;
        if (NT_SUCCESS(status) && rep.route_reason != DSB_OK) {
            status = STATUS_DEVICE_CONFIGURATION_ERROR;
        }
        WdfIoTargetClose(target);
    }
    WdfObjectDelete(target);
    dev->Snap.SmmuStatus = (int32_t)status;
    return status;
}

static NTSTATUS StartGpi(PDADA_IR_DEV dev) {
    if (dev->Ready) return STATUS_SUCCESS;
    if (dev->Pinned) return STATUS_DEVICE_BUSY;

    ULONG fw_rev = Rd(dev->Se, SE_GENI_FW_REV_RO);
    ULONG if_dis = Rd(dev->Se, SE_GENI_IF_DISABLE_RO);
    dev->Snap.SeProto = (fw_rev >> 8) & 0xFFu;
    dev->Snap.IfDisableRo = if_dis;
    if (fw_rev == MAXULONG || dev->Snap.SeProto != DADA_IR_SE_PROTO_SPI) {
        dev->Snap.GpiStatus = (int32_t)STATUS_DEVICE_CONFIGURATION_ERROR;
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    /* Probe enabled GPII mask across GPII 0..4. */
    ULONG mask = 0u;
    for (ULONG i = 0u; i < DADA_IR_GPI_MAX_PROBE; i++) {
        PUCHAR cand = dev->GpiMap + i * DADA_IR_GPI_STRIDE;
        ULONG st = Rd(cand, GPI_STATUS);
        if (st != MAXULONG && (st & 1u)) {
            mask |= (1u << i);
        }
    }
    dev->Snap.GpiiEnabledMask = mask;

    /* Prefer GPII 1..4 (dynamic APPS mask 0x1e), falling back to GPII 0 (static IR GPII). */
    const ULONG order[DADA_IR_GPI_MAX_PROBE] = { 1u, 2u, 3u, 4u, 0u };
    ULONG chosen = MAXULONG;
    BOOLEAN need_reclaim = FALSE;

    for (ULONG p = 0u; p < DADA_IR_GPI_MAX_PROBE; p++) {
        ULONG idx = order[p];
        if (!(mask & (1u << idx))) continue;
        PUCHAR cand = dev->GpiMap + idx * DADA_IR_GPI_STRIDE;
        ULONG s0 = CH_STATE(Rd(cand, GPI_CH_CNTXT(0) + C_CONFIG));
        ULONG s1 = CH_STATE(Rd(cand, GPI_CH_CNTXT(1) + C_CONFIG));
        ULONG se = CH_STATE(Rd(cand, GPI_EV_CNTXT + C_CONFIG));
        if (s0 == 0u && s1 == 0u && se == 0u) {
            chosen = idx;
            need_reclaim = FALSE;
            break;
        }
        /* Reclaim a GPII left allocated to our own SE7 SPI protocol (0x17). */
        if ((Rd(cand, GPI_CH_SCRATCH(0)) & 0xFFu) == (DADA_IR_GPI_SCRATCH0(0) & 0xFFu)) {
            chosen = idx;
            need_reclaim = TRUE;
            break;
        }
    }

    if (chosen == MAXULONG) {
        dev->Snap.GpiStatus = (int32_t)STATUS_DEVICE_BUSY;
        return STATUS_DEVICE_BUSY;
    }

    dev->Gpi = dev->GpiMap + chosen * DADA_IR_GPI_STRIDE;
    dev->Snap.GpiiIndex = chosen;

    if (need_reclaim) {
        dev->Owned[0] = (GpiState(dev, 0u) != 0u);
        dev->Owned[1] = (GpiState(dev, 1u) != 0u);
        dev->Owned[2] = (GpiState(dev, 2u) != 0u);
        NTSTATUS st = StopGpi(dev);
        if (!NT_SUCCESS(st)) {
            dev->Snap.GpiStatus = (int32_t)st;
            return st;
        }
    } else if (Rd(dev->Se, SE_GENI_STATUS) & 1u) {
        NTSTATUS st = StopGpi(dev);
        if (!NT_SUCCESS(st)) {
            dev->Snap.GpiStatus = (int32_t)st;
            return st;
        }
    }

    /* Configure GENI SE7 for GPI-DMA SPI mode. */
    Wr(dev->Se, SE_GSI_EVENT_EN, 0u);
    Wr(dev->Se, SE_M_IRQ_CLEAR, MAXULONG);
    Wr(dev->Se, SE_S_IRQ_CLEAR, MAXULONG);
    Wr(dev->Se, SE_DMA_TX_IRQ_CLR, MAXULONG);
    Wr(dev->Se, SE_DMA_RX_IRQ_CLR, MAXULONG);
    Wr(dev->Se, SE_CGC_CTRL, Rd(dev->Se, SE_CGC_CTRL) | 0x7Fu);
    Wr(dev->Se, SE_WRAP_0E30, Rd(dev->Se, SE_WRAP_0E30) | 0x0Fu);
    Wr(dev->Se, SE_OUTPUT_CTRL, 0x7Fu);
    Wr(dev->Se, SE_FORCE_DEFAULT, 1u);
    Wr(dev->Se, SE_IRQ_EN, 0u);
    Wr(dev->Se, SE_M_IRQ_EN, (Rd(dev->Se, SE_M_IRQ_EN) | 0x33C0007Eu) & ~0x4C000001u);
    Wr(dev->Se, SE_S_IRQ_EN, Rd(dev->Se, SE_S_IRQ_EN) & ~1u);
    Wr(dev->Se, SE_GENI_DMA_MODE_EN, Rd(dev->Se, SE_GENI_DMA_MODE_EN) | 1u);
    Wr(dev->Se, SE_GSI_EVENT_EN, Rd(dev->Se, SE_GSI_EVENT_EN) | 0x0Fu);

    if ((Rd(dev->Se, SE_GENI_DMA_MODE_EN) & 1u) == 0u ||
        (Rd(dev->Se, SE_GSI_EVENT_EN) & 0x0Fu) != 0x0Fu) {
        dev->Snap.GpiStatus = (int32_t)STATUS_IO_DEVICE_ERROR;
        return STATUS_IO_DEVICE_ERROR;
    }

    GpiMasks(dev, FALSE);
    if (!dev->MasksSaved) {
        dev->Snap.GpiStatus = (int32_t)STATUS_IO_DEVICE_ERROR;
        return STATUS_IO_DEVICE_ERROR;
    }
    Wr(dev->Gpi, GPI_SRC_CH_IRQ_CLR, 3u);
    Wr(dev->Gpi, GPI_SRC_EV_IRQ_CLR, 1u);
    Wr(dev->Gpi, GPI_SRC_IEOB_CLR, 1u);
    Wr(dev->Gpi, GPI_GLOB_IRQ_CLR, Rd(dev->Gpi, GPI_GLOB_IRQ_STTS));

    ULONG err_before = Rd(dev->Gpi, GPI_ERRL);

    RtlZeroMemory(dev->RingVirt, DADA_IR_RING_POOL_BYTES);
    KeMemoryBarrier();

    ULONGLONG ev_phys = (ULONGLONG)dev->RingPhys.QuadPart + EV_OFF_IN_POOL;
    ULONGLONG tx_phys = (ULONGLONG)dev->RingPhys.QuadPart + TX_OFF_IN_POOL;
    ULONGLONG rx_phys = (ULONGLONG)dev->RingPhys.QuadPart + RX_OFF_IN_POOL;

    NTSTATUS status = GpiCommand(dev, 2u, GPI_OP_ALLOCATE, 1u);
    if (!NT_SUCCESS(status)) goto fail;
    dev->Owned[2] = TRUE;

    /* Event ring: element_size=16 (0x10<<24), int_type=IRQ (1<<16), type=GPI_EV (2). */
    GpiProgramRing(dev, GPI_EV_CNTXT, ev_phys, 0x10010002u);
    for (ULONG off = C_RING_INT_MOD; off <= C_RING_RP_UPD_MSB; off += 4u) {
        Wr(dev->Gpi, GPI_EV_CNTXT + off, 0u);
    }
    Wr(dev->Gpi, GPI_EV_DB + 4u, (ULONG)(ev_phys >> 32));
    Wr(dev->Gpi, GPI_EV_DB, (ULONG)(ev_phys + (DADA_IR_RING_ELEMS - 1u) * DADA_IR_TRE_BYTES));

    for (ULONG ch = 0u; ch < 2u; ch++) {
        status = GpiCommand(dev, ch, GPI_OP_ALLOCATE, 1u);
        if (!NT_SUCCESS(status)) goto fail;
        dev->Owned[ch] = TRUE;

        ULONGLONG ch_phys = (ch == 0u) ? tx_phys : rx_phys;
        ULONG cfg = 0x10000002u | ((ch == 0u) ? 8u : 0u); /* el=16, dir=OUT for TX, proto=GPI */
        GpiProgramRing(dev, GPI_CH_CNTXT(ch), ch_phys, cfg);
        Wr(dev->Gpi, GPI_CH_DB(ch) + 4u, (ULONG)(ch_phys >> 32));
        Wr(dev->Gpi, GPI_CH_SCRATCH(ch) + 0x0u, DADA_IR_GPI_SCRATCH0(ch == 0u ? 1u : 0u));
        Wr(dev->Gpi, GPI_CH_SCRATCH(ch) + 0x4u, 0u);
        Wr(dev->Gpi, GPI_CH_SCRATCH(ch) + 0x8u, 0u);
        Wr(dev->Gpi, GPI_CH_SCRATCH(ch) + 0xCu, 0u);
        Wr(dev->Gpi, GPI_CH_QOS(ch), 1u);
    }

    for (ULONG ch = 0u; ch < 2u; ch++) {
        status = GpiCommand(dev, ch, GPI_OP_START, 2u);
        if (!NT_SUCCESS(status)) goto fail;
    }

    ULONG err_after = Rd(dev->Gpi, GPI_ERRL);
    dev->Snap.GpiErrorLog = err_after;
    if (err_before == MAXULONG || err_after != err_before) {
        status = STATUS_IO_DEVICE_ERROR;
        goto fail;
    }

    dev->TxWp = 0u;
    dev->EvRp = 0u;
    dev->EvWp = DADA_IR_RING_ELEMS - 1u;
    dev->Ready = TRUE;
    dev->Snap.Ready = 1u;
    dev->Snap.GpiStatus = (int32_t)STATUS_SUCCESS;
    return STATUS_SUCCESS;

fail:
    dev->Snap.GpiStatus = (int32_t)status;
    (VOID)StopGpi(dev);
    return status;
}

static NTSTATUS EnsureReadyLocked(PDADA_IR_DEV dev, BOOLEAN allow_wait) {
    if (dev->Ready) return STATUS_SUCCESS;
    if (dev->Pinned) return STATUS_DEVICE_BUSY;
    if (!dev->Gcc || !dev->Se || !dev->GpiMap || !dev->Pin || !dev->RingVirt || !dev->DataVirt) {
        return STATUS_DEVICE_NOT_READY;
    }

    NTSTATUS status = ClocksOn(dev);
    if (!NT_SUCCESS(status)) {
        dev->Snap.HardwareStatus = (int32_t)status;
        return status;
    }

    status = EnsureSmmuConfigured(dev, allow_wait);
    if (!NT_SUCCESS(status)) {
        dev->Snap.HardwareStatus = (int32_t)status;
        return status;
    }

    status = StartGpi(dev);
    dev->Snap.HardwareStatus = (int32_t)status;
    return status;
}

static NTSTATUS PollEventLocked(PDADA_IR_DEV dev, ULONG expected_tre_lsb, ULONG expected_bytes) {
    ULONGLONG ev_phys = (ULONGLONG)dev->RingPhys.QuadPart + EV_OFF_IN_POOL;
    ULONG rp = Rd(dev->Gpi, GPI_EV_CNTXT + C_RING_RP_LSB);
    if (rp == MAXULONG) return STATUS_IO_DEVICE_ERROR;

    ULONG delta = rp - (ULONG)ev_phys;
    if (delta >= DADA_IR_RING_BYTES || (delta % DADA_IR_TRE_BYTES) != 0u) {
        return STATUS_DEVICE_DATA_ERROR;
    }

    ULONG hw_idx = delta / DADA_IR_TRE_BYTES;
    NTSTATUS result = STATUS_PENDING;

    while (dev->EvRp != hw_idx) {
        KeMemoryBarrier();
        volatile ULONG *ev = (volatile ULONG *)(dev->RingVirt + EV_OFF_IN_POOL + dev->EvRp * DADA_IR_TRE_BYTES);
        ULONG w0 = ev[0];
        ULONG w1 = ev[1];
        ULONG w2 = ev[2];
        ULONG w3 = ev[3];
        ULONG code = w2 >> 24;
        ULONG type = (w3 >> 16) & 0xFFu;

        if (type != 0x31u) {
            if (((w3 >> 16) & 0xFFFFu) == 0x0022u &&
                w0 == expected_tre_lsb && w1 == 0u &&
                (code == 1u || code == 2u || code == 4u) &&
                (w2 & 0x00FFFFFFu) == expected_bytes) {
                result = STATUS_SUCCESS;
            } else {
                result = STATUS_IO_DEVICE_ERROR;
            }
        }

        dev->EvRp = (dev->EvRp + 1u) % DADA_IR_RING_ELEMS;
        dev->EvWp = (dev->EvRp + DADA_IR_RING_ELEMS - 1u) % DADA_IR_RING_ELEMS;
        Wr(dev->Gpi, GPI_EV_DB, (ULONG)(ev_phys + dev->EvWp * DADA_IR_TRE_BYTES));

        if (result != STATUS_PENDING) break;
    }

    return result;
}

NTSTATUS DadaIrHwPrepare(PDADA_IR_DEV dev) {
    RtlZeroMemory(&dev->Snap, sizeof(dev->Snap));
    dev->Snap.Size = sizeof(dev->Snap);
    dev->Snap.Version = DADA_IR_ABI_VERSION;
    dev->Snap.DefaultSpiHz = DADA_IR_DEFAULT_SPI_HZ;
    dev->Snap.SmmuSlot0 = MAXULONG;
    dev->Snap.SmmuSlot1 = MAXULONG;
    dev->Snap.GpiiIndex = MAXULONG;

    if (dev->Pinned) {
        dev->Snap.Pinned = 1u;
        dev->Snap.HardwareStatus = (int32_t)STATUS_DEVICE_BUSY;
        return STATUS_DEVICE_BUSY;
    }

    PHYSICAL_ADDRESS addr;
    addr.QuadPart = (LONGLONG)DADA_IR_GCC_PHYS;
    dev->Gcc = MmMapIoSpaceEx(addr, DADA_IR_GCC_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    addr.QuadPart = (LONGLONG)DADA_IR_SE_PHYS;
    dev->Se = MmMapIoSpaceEx(addr, DADA_IR_SE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    addr.QuadPart = (LONGLONG)DADA_IR_GPI_BASE_PHYS;
    dev->GpiMap = MmMapIoSpaceEx(addr, DADA_IR_GPI_MAP_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    addr.QuadPart = (LONGLONG)DADA_IR_TLMM_MOSI_PHYS;
    dev->Pin = MmMapIoSpaceEx(addr, DADA_IR_TLMM_MOSI_SIZE, PAGE_READWRITE | PAGE_NOCACHE);

    if (!dev->Gcc || !dev->Se || !dev->GpiMap || !dev->Pin) {
        DadaIrHwRelease(dev);
        dev->Snap.HardwareStatus = (int32_t)STATUS_INSUFFICIENT_RESOURCES;
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    /* Immediately capture and drive GPIO29 LOW before doing any controller setup. */
    dev->SavedPinCtl = Rd(dev->Pin, 0x00u);
    dev->SavedPinOut = Rd(dev->Pin, 0x04u);
    dev->PinSaved = TRUE;
    dev->Snap.Gpio29SavedCtl = dev->SavedPinCtl;
    PinIdleLow(dev);

    PHYSICAL_ADDRESS lowest, highest, boundary;
    lowest.QuadPart = 0;
    highest.QuadPart = MAXULONG;
    boundary.QuadPart = 0;

    dev->RingVirt = MmAllocateContiguousMemorySpecifyCache(
        DADA_IR_RING_POOL_BYTES, lowest, highest, boundary, MmNonCached);
    dev->DataVirt = MmAllocateContiguousMemorySpecifyCache(
        DADA_IR_DMA_DATA_BYTES, lowest, highest, boundary, MmNonCached);

    if (!dev->RingVirt || !dev->DataVirt) {
        DadaIrHwRelease(dev);
        dev->Snap.HardwareStatus = (int32_t)STATUS_INSUFFICIENT_RESOURCES;
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    dev->RingPhys = MmGetPhysicalAddress(dev->RingVirt);
    dev->DataPhys = MmGetPhysicalAddress(dev->DataVirt);
    if (dev->RingPhys.QuadPart == 0 || dev->RingPhys.HighPart != 0 ||
        ((ULONGLONG)dev->RingPhys.QuadPart & 0xFFULL) != 0ULL ||
        dev->DataPhys.QuadPart == 0 || dev->DataPhys.HighPart != 0) {
        DadaIrHwRelease(dev);
        dev->Snap.HardwareStatus = (int32_t)STATUS_DEVICE_CONFIGURATION_ERROR;
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    RtlZeroMemory(dev->RingVirt, DADA_IR_RING_POOL_BYTES);
    RtlZeroMemory(dev->DataVirt, 4096u);
    KeMemoryBarrier();
    return STATUS_SUCCESS;
}

NTSTATUS DadaIrHwEnterD0(PDADA_IR_DEV dev) {
    WdfWaitLockAcquire(dev->Lock, NULL);
    PinIdleLow(dev);
    /* Best-effort non-blocking bring-up in D0Entry; never sleep inside PnP StartDevice
     * waiting for sibling ROOT\DEVGEN\DADASMMU. Lazy retry completes on first IOCTL/transmit. */
    (VOID)EnsureReadyLocked(dev, FALSE);
    WdfWaitLockRelease(dev->Lock);
    return STATUS_SUCCESS;
}

VOID DadaIrHwExitD0(PDADA_IR_DEV dev) {
    WdfWaitLockAcquire(dev->Lock, NULL);
    (VOID)StopGpi(dev);
    PinIdleLow(dev);
    ClocksOff(dev);
    WdfWaitLockRelease(dev->Lock);
}

VOID DadaIrHwRelease(PDADA_IR_DEV dev) {
    WdfWaitLockAcquire(dev->Lock, NULL);
    (VOID)StopGpi(dev);
    PinIdleLow(dev);
    ClocksOff(dev);

    if (!dev->Pinned) {
        if (dev->RingVirt) {
            MmFreeContiguousMemory(dev->RingVirt);
            dev->RingVirt = NULL;
        }
        if (dev->DataVirt) {
            MmFreeContiguousMemory(dev->DataVirt);
            dev->DataVirt = NULL;
        }
    }

    if (dev->Pin) { MmUnmapIoSpace(dev->Pin, DADA_IR_TLMM_MOSI_SIZE); dev->Pin = NULL; }
    if (dev->GpiMap) { MmUnmapIoSpace(dev->GpiMap, DADA_IR_GPI_MAP_SIZE); dev->GpiMap = NULL; dev->Gpi = NULL; }
    if (dev->Se) { MmUnmapIoSpace(dev->Se, DADA_IR_SE_SIZE); dev->Se = NULL; }
    if (dev->Gcc) { MmUnmapIoSpace(dev->Gcc, DADA_IR_GCC_SIZE); dev->Gcc = NULL; }
    WdfWaitLockRelease(dev->Lock);
}

static NTSTATUS TransmitRawLocked(
    PDADA_IR_DEV dev,
    const uint8_t *data,
    uint32_t bytes,
    uint32_t spi_hz,
    uint32_t carrier_hz,
    DADA_IR_TX_REPLY *reply
) {
    if (!data || bytes == 0u || bytes > DADA_IR_MAX_RAW_BYTES) {
        return STATUS_INVALID_PARAMETER;
    }

    NTSTATUS status = EnsureReadyLocked(dev, TRUE);
    if (!NT_SUCCESS(status)) {
        dev->Snap.ErrorCount++;
        dev->Snap.LastError = (int32_t)status;
        dev->Snap.LastErrorStep = 1u;
        return status;
    }

    uint32_t req_spi_hz = (spi_hz != 0u) ? spi_hz : DADA_IR_DEFAULT_SPI_HZ;
    int use_dfs = (dev->Snap.DfsEnabled && dev->Snap.DfsLevelCount > 0u) ? 1 : 0;
    uint32_t clk_idx = 0u, clk_div = 0u, actual_spi_hz = 0u;
    if (!DadaIrSelectSpiClock(use_dfs, dev->Snap.DfsRatesHz, dev->Snap.DfsRatesHz[0],
                              req_spi_hz, &clk_idx, &clk_div, &actual_spi_hz)) {
        dev->Snap.ErrorCount++;
        dev->Snap.LastError = (int32_t)STATUS_INVALID_PARAMETER;
        dev->Snap.LastErrorStep = 2u;
        return STATUS_INVALID_PARAMETER;
    }

    /* Copy bitstream into non-cached 32-bit DMA buffer and force a trailing zero byte
     * if the caller did not end with 0x00, ensuring MOSI settles LOW at frame end. */
    uint32_t tx_bytes = bytes;
    if (data != dev->DataVirt) {
        RtlCopyMemory(dev->DataVirt, data, bytes);
    }
    if (dev->DataVirt[bytes - 1u] != 0u && tx_bytes < DADA_IR_DMA_DATA_BYTES) {
        dev->DataVirt[tx_bytes++] = 0u;
    }

    ULONG idx0 = dev->TxWp;
    ULONG idx1 = (idx0 + 1u) % DADA_IR_RING_ELEMS;
    ULONG idx2 = (idx0 + 2u) % DADA_IR_RING_ELEMS;
    ULONG next_wp = (idx0 + 3u) % DADA_IR_RING_ELEMS;

    DADA_IR_TRE *tx_ring = (DADA_IR_TRE *)(dev->RingVirt + TX_OFF_IN_POOL);
    DadaIrBuildConfig0Tre(&tx_ring[idx0], 8u, clk_idx, clk_div);
    DadaIrBuildGoTxTre(&tx_ring[idx1], 0u);
    DadaIrBuildDmaTxTre(&tx_ring[idx2], (uint64_t)dev->DataPhys.QuadPart, tx_bytes);

    ULONGLONG tx_phys = (ULONGLONG)dev->RingPhys.QuadPart + TX_OFF_IN_POOL;
    ULONG expected_tre_lsb = (ULONG)(tx_phys + idx2 * DADA_IR_TRE_BYTES);

    Wr(dev->Se, SE_SPI_TX_TRANS_LEN, tx_bytes);
    Wr(dev->Gpi, GPI_SRC_IEOB_CLR, 1u);
    dev->TxWp = next_wp;
    KeMemoryBarrier();

    /* Switch GPIO29 to SPI MOSI only for the active transfer window. */
    PinActiveMosi(dev);
    Wr(dev->Gpi, GPI_CH_DB(0), (ULONG)(tx_phys + next_wp * DADA_IR_TRE_BYTES));

    /* Compute generous timeout based on actual SPI rate: frame_ms + 500ms, clamped [500ms, 5000ms]. */
    ULONGLONG frame_ms = ((ULONGLONG)tx_bytes * 8000ULL) / (ULONGLONG)actual_spi_hz;
    ULONGLONG timeout_ms = frame_ms + 500ULL;
    if (timeout_ms < 500ULL) timeout_ms = 500ULL;
    if (timeout_ms > 5000ULL) timeout_ms = 5000ULL;
    ULONGLONG deadline = KeQueryInterruptTime() + timeout_ms * 10000ULL;

    status = STATUS_IO_TIMEOUT;
    for (;;) {
        NTSTATUS poll = PollEventLocked(dev, expected_tre_lsb, tx_bytes);
        if (poll != STATUS_PENDING) {
            status = poll;
            break;
        }
        if (KeQueryInterruptTime() >= deadline) {
            status = STATUS_IO_TIMEOUT;
            break;
        }
        SleepUs(500u);
    }

    /* Immediately drive GPIO29 LOW regardless of transfer outcome. */
    PinIdleLow(dev);
    Wr(dev->Gpi, GPI_SRC_IEOB_CLR, 1u);
    dev->Snap.GpiErrorLog = Rd(dev->Gpi, GPI_ERRL);

    if (!NT_SUCCESS(status)) {
        dev->Snap.ErrorCount++;
        dev->Snap.LastError = (int32_t)status;
        dev->Snap.LastErrorStep = 3u;
        (VOID)StopGpi(dev);
        return status;
    }

    dev->Snap.SelectedClkIdx = clk_idx;
    dev->Snap.SelectedDiv = clk_div;
    dev->Snap.ActualSpiHz = actual_spi_hz;
    dev->Snap.TxCount++;
    dev->Snap.TxBytesTotal += (uint64_t)tx_bytes;
    dev->Snap.LastTxBytes = tx_bytes;
    if (carrier_hz != 0u) dev->Snap.LastCarrierHz = carrier_hz;

    if (reply) {
        reply->Size = sizeof(*reply);
        reply->Version = DADA_IR_ABI_VERSION;
        reply->BytesTransmitted = tx_bytes;
        reply->ActualSpiHz = actual_spi_hz;
        reply->ClkIdx = clk_idx;
        reply->ClkDiv = clk_div;
    }
    return STATUS_SUCCESS;
}

NTSTATUS DadaIrHwTransmitRaw(
    PDADA_IR_DEV dev,
    const uint8_t *data,
    uint32_t bytes,
    uint32_t spi_hz,
    DADA_IR_TX_REPLY *reply
) {
    WdfWaitLockAcquire(dev->Lock, NULL);
    NTSTATUS status = TransmitRawLocked(dev, data, bytes, spi_hz, 0u, reply);
    WdfWaitLockRelease(dev->Lock);
    return status;
}

NTSTATUS DadaIrHwTransmitPattern(
    PDADA_IR_DEV dev,
    const DADA_IR_PATTERN_REQ *req,
    DADA_IR_TX_REPLY *reply
) {
    if (!req || req->Version != DADA_IR_ABI_VERSION ||
        req->PatternCount == 0u || req->PatternCount > DADA_IR_MAX_PATTERN_COUNT) {
        return STATUS_INVALID_PARAMETER;
    }

    WdfWaitLockAcquire(dev->Lock, NULL);

    NTSTATUS status = EnsureReadyLocked(dev, TRUE);
    if (!NT_SUCCESS(status)) {
        dev->Snap.ErrorCount++;
        dev->Snap.LastError = (int32_t)status;
        dev->Snap.LastErrorStep = 10u;
        WdfWaitLockRelease(dev->Lock);
        return status;
    }

    uint32_t req_spi_hz = (req->SpiHz != 0u) ? req->SpiHz : DADA_IR_DEFAULT_SPI_HZ;
    int use_dfs = (dev->Snap.DfsEnabled && dev->Snap.DfsLevelCount > 0u) ? 1 : 0;
    uint32_t clk_idx = 0u, clk_div = 0u, actual_spi_hz = 0u;
    if (!DadaIrSelectSpiClock(use_dfs, dev->Snap.DfsRatesHz, dev->Snap.DfsRatesHz[0],
                              req_spi_hz, &clk_idx, &clk_div, &actual_spi_hz)) {
        dev->Snap.ErrorCount++;
        dev->Snap.LastError = (int32_t)STATUS_INVALID_PARAMETER;
        dev->Snap.LastErrorStep = 11u;
        WdfWaitLockRelease(dev->Lock);
        return STATUS_INVALID_PARAMETER;
    }

    /* Encode directly into a temporary paged-pool buffer (or encode directly into DataVirt!).
     * Encoding directly into DataVirt avoids any 150 KiB pool allocation and works under dev->Lock. */
    uint32_t encoded_bytes = 0u;
    if (!DadaIrEncodePatternToSpi8(req->CarrierHz, req->DutyCyclePct,
                                   req->PatternUs, req->PatternCount,
                                   actual_spi_hz, dev->DataVirt,
                                   DADA_IR_MAX_RAW_BYTES, &encoded_bytes)) {
        dev->Snap.ErrorCount++;
        dev->Snap.LastError = (int32_t)STATUS_INVALID_PARAMETER;
        dev->Snap.LastErrorStep = 12u;
        WdfWaitLockRelease(dev->Lock);
        return STATUS_INVALID_PARAMETER;
    }

    /* Transmit directly from DataVirt (DataVirt already contains the trailing 0x00 byte). */
    status = TransmitRawLocked(dev, dev->DataVirt, encoded_bytes, actual_spi_hz, req->CarrierHz, reply);
    WdfWaitLockRelease(dev->Lock);
    return status;
}

VOID DadaIrHwGetSnapshot(PDADA_IR_DEV dev, DADA_IR_SNAPSHOT *out) {
    WdfWaitLockAcquire(dev->Lock, NULL);
    if (!dev->Ready && !dev->Pinned) {
        (VOID)EnsureReadyLocked(dev, TRUE);
    }
    if (dev->Pin) {
        dev->Snap.Gpio29IdleCtl = Rd(dev->Pin, 0x00u);
    }
    if (dev->Gpi) {
        dev->Snap.GpiErrorLog = Rd(dev->Gpi, GPI_ERRL);
    }
    *out = dev->Snap;
    WdfWaitLockRelease(dev->Lock);
}

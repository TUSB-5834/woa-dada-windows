#include <ntifs.h>
#include "packet.h"
#include "rates.h"
NTSTATUS DadaMeasureTe(PULONG out);

static ULONG Read(PUCHAR base, ULONG offset) {
    return READ_REGISTER_ULONG((PULONG)(base + offset));
}
static VOID Write(PUCHAR base, ULONG offset, ULONG value) {
    WRITE_REGISTER_ULONG((PULONG)(base + offset), value);
}
static NTSTATUS Packet(PUCHAR base, const DADA_PACKET *packet, BOOLEAN receive, BOOLEAN lp, PULONG irq) {
    if (Read(base, 8) & 2) return STATUS_DEVICE_BUSY;
    ULONG control = Read(base, 4);
    if ((control & 7) != 5 || Read(base, 0) != 0x20090000) return STATUS_DEVICE_NOT_READY;
    static const ULONG offsets[] = {0x11c, 4, 0x3c, 0x84, 0x100, 0x104, 0x110, 0x15c, 0x390, 0x4c};
    ULONG saved[RTL_NUMBER_OF(offsets)];
    for (ULONG i = 0; i < RTL_NUMBER_OF(offsets); i++) saved[i] = Read(base, offsets[i]);
    if (saved[7]) return STATUS_DEVICE_BUSY;
    if (receive) {
        Write(base, 0x1d4, 1);
        Write(base, 0x1d4, 0);
    }
    Write(base, 0x11c, saved[0] | 0x200b3f);
    Write(base, 0x84, (saved[3] & ~0xf000fu) | 0x1004);
    Write(base, 0x100, 0);
    Write(base, 0x104, 0);
    Write(base, 0x110, (saved[6] & 0xaaaaaaaau) | 0x100001);
    Write(base, 0x15c, 0x30006);
    for (ULONG i = 0; i < packet->FifoWords; i++) Write(base, 0x17c, packet->Words[i]);
    Write(base, 0x3c, (saved[2] & 0x00ffffffu) | (lp ? 0x14000000u : 0x10000000u));
    Write(base, 0x390, saved[8] & ~2u);
    Write(base, 0x4c, packet->DmaBytes);
    KeMemoryBarrier();
    Write(base, 0x90, 1);
    NTSTATUS status = STATUS_IO_TIMEOUT;
    for (ULONG spin = 0; spin < 200u; spin++) {
        *irq = Read(base, 0x110);
        if (*irq & 1) { status = STATUS_SUCCESS; break; }
        KeStallExecutionProcessor(5);
    }
    if (!NT_SUCCESS(status)) {
        ULONGLONG deadline = KeQueryInterruptTime() + 1000000;
        LARGE_INTEGER pause;
        pause.QuadPart = -10000;
        do {
            *irq = Read(base, 0x110);
            if (*irq & 1) { status = STATUS_SUCCESS; break; }
            KeDelayExecutionThread(KernelMode, FALSE, &pause);
        } while (KeQueryInterruptTime() < deadline);
    }
    // An unfinished DMA owns its configuration. Leave it untouched and block
    // subsequent packets on the busy/TPG checks rather than reset the link.
    if (Read(base, 8) & 2) return STATUS_IO_TIMEOUT;
    {
        Write(base, 0x15c, 0);
        Write(base, 0x1ec, 1);
        KeStallExecutionProcessor(1);
        Write(base, 0x1ec, 0);
    }
    for (ULONG i = RTL_NUMBER_OF(offsets); i--;) {
        if (offsets[i] == 0x110) Write(base, offsets[i], (saved[i] & 0xaaaaaaaau) | 0x100001);
        else Write(base, offsets[i], saved[i]);
    }
    return status;
}

static NTSTATUS Transfer(PUCHAR base, ULONG type, const UCHAR *data, ULONG length,
                         BOOLEAN lp, PULONG irq) {
    DADA_PACKET p;
    if (!DadaPacketBuild(&p, type, data, length)) return STATUS_INVALID_PARAMETER;
    return Packet(base, &p, type == 6, lp, irq);
}

NTSTATUS DadaPanelPower(BOOLEAN on) {
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_DEVICE_STATE;
    PHYSICAL_ADDRESS p; p.QuadPart = 0xae94000;
    PUCHAR base = MmMapIoSpaceEx(p, 0x1000, PAGE_READWRITE | PAGE_NOCACHE);
    if (!base) return STATUS_INSUFFICIENT_RESOURCES;
    UCHAR command = on ? 0x29 : 0x28; ULONG irq = 0;
    NTSTATUS status = Transfer(base, 5, &command, 1, FALSE, &irq);
    if (NT_SUCCESS(status)) {
        LARGE_INTEGER delay; delay.QuadPart = -200000;
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
    }
    MmUnmapIoSpace(base, 0x1000); return status;
}

static NTSTATUS ReadPanel(PUCHAR base, UCHAR command, PULONG response, PULONG irq) {
    const UCHAR maximum[] = {2, 0};
    NTSTATUS status = Transfer(base, 0x37, maximum, sizeof(maximum), TRUE, irq);
    if (NT_SUCCESS(status)) status = Transfer(base, 6, &command, 1, TRUE, irq);
    for (ULONG i = 0; i < 4; i++) response[i] = Read(base, 0x6c + 4 * i);
    ULONG type = response[0] >> 24;
    if (NT_SUCCESS(status) && type != 0x21 && type != 0x22) status = STATUS_IO_DEVICE_ERROR;
    return status;
}

NTSTATUS DadaPanelRead(UCHAR command, PULONG response, PULONG irq) {
    if (KeGetCurrentIrql() != PASSIVE_LEVEL ||
        (command != 0x0a && command != 0x52 && command != 0xda && command != 0xdb && command != 0xdc))
        return STATUS_INVALID_PARAMETER;
    PHYSICAL_ADDRESS p;
    p.QuadPart = 0xae94000;
    PUCHAR base = MmMapIoSpaceEx(p, 0x1000, PAGE_READWRITE | PAGE_NOCACHE);
    if (!base) return STATUS_INSUFFICIENT_RESOURCES;
    NTSTATUS status = ReadPanel(base, command, response, irq);
    MmUnmapIoSpace(base, 0x1000);
    return status;
}

static BOOLEAN sO3ModeSynced = FALSE;

static NTSTATUS SyncO3NormalMode(PUCHAR base, PULONG irq) {
    /*
     * Xiaomi 15 O3 retail driver (mi_dsi_panel.c) keeps page 0x10 reg 0xd0 = 0x05
     * across the full SDR+HBM DBV range (d0 04 is CONFIG_FACTORY_BUILD-only and
     * lifts low-DBV OLED black floor into a brownish-yellow glow) and sets
     * page 0x11 c1 = 03 ff (mi_dsi_panel_auto_limit_by_dbv) before locking pages.
     */
    static const UCHAR page11[] = {0xf0, 0xaa, 0x11};
    static const UCHAR aclNorm[] = {0xc1, 0x03, 0xff};
    static const UCHAR page10[] = {0xf0, 0xaa, 0x10};
    static const UCHAR step1[] = {0x65, 0x01};
    static const UCHAR modeRetail[] = {0xd0, 0x05};
    static const UCHAR lockFf[] = {0xff, 0x5a, 0x00};
    static const UCHAR lockF0[] = {0xf0, 0xaa, 0x00};
    NTSTATUS status = Transfer(base, 0x39, page11, sizeof(page11), TRUE, irq);
    if (NT_SUCCESS(status)) status = Transfer(base, 0x39, aclNorm, sizeof(aclNorm), TRUE, irq);
    if (NT_SUCCESS(status)) status = Transfer(base, 0x39, page10, sizeof(page10), FALSE, irq);
    if (NT_SUCCESS(status)) status = Transfer(base, 0x15, step1, sizeof(step1), FALSE, irq);
    if (NT_SUCCESS(status)) status = Transfer(base, 0x15, modeRetail, sizeof(modeRetail), FALSE, irq);
    if (NT_SUCCESS(status)) status = Transfer(base, 0x39, lockFf, sizeof(lockFf), TRUE, irq);
    if (NT_SUCCESS(status)) status = Transfer(base, 0x39, lockF0, sizeof(lockF0), TRUE, irq);
    return status;
}

NTSTATUS DadaPanelBrightnessEx(ULONG dbv, BOOLEAN allowHbm, PULONG response, PULONG irq, PULONG previous) {
    /* Factory manual limit is 2731 (~600 nits). Safe HBM ceiling from DT hbm-on-command is 6143 (0x17ff, ~1600-1800 nits). */
    ULONG ceiling = allowHbm ? 6143u : 2731u;
    if (KeGetCurrentIrql() != PASSIVE_LEVEL || dbv < 25 || dbv > ceiling) return STATUS_INVALID_PARAMETER;
    PHYSICAL_ADDRESS p;
    p.QuadPart = 0xae94000;
    PUCHAR base = MmMapIoSpaceEx(p, 0x1000, PAGE_READWRITE | PAGE_NOCACHE);
    if (!base) return STATUS_INSUFFICIENT_RESOURCES;
    NTSTATUS status = ReadPanel(base, 0x52, response, irq);
    if (NT_SUCCESS(status) && (response[0] >> 24) != 0x22) status = STATUS_IO_DEVICE_ERROR;
    if (NT_SUCCESS(status)) {
        *previous = (response[0] >> 8) & 0xffffu; // DCS 16-bit big-endian DBV.
        if (!sO3ModeSynced) status = SyncO3NormalMode(base, irq);
        UCHAR data[] = {0x51, (UCHAR)(dbv >> 8), (UCHAR)dbv};
        if (NT_SUCCESS(status)) status = Transfer(base, 0x39, data, sizeof(data), FALSE, irq); // DT bl-dsc-cmd-state=HS.
        if (NT_SUCCESS(status)) status = ReadPanel(base, 0x52, response, irq);
        if (NT_SUCCESS(status) && ((response[0] >> 24) != 0x22 || ((response[0] >> 8) & 0xffffu) != dbv))
            status = STATUS_IO_DEVICE_ERROR;
        if (NT_SUCCESS(status)) {
            sO3ModeSynced = TRUE;
        } else if (*previous >= 25 && *previous <= 6143u) {
            data[1] = (UCHAR)(*previous >> 8); data[2] = (UCHAR)*previous;
            (void)Transfer(base, 0x39, data, sizeof(data), FALSE, irq);
        }
    }
    MmUnmapIoSpace(base, 0x1000);
    return status;
}

NTSTATUS DadaPanelBrightness(ULONG dbv, PULONG response, PULONG irq, PULONG previous) {
    return DadaPanelBrightnessEx(dbv, FALSE, response, irq, previous);
}

static NTSTATUS TransferRetry(PUCHAR base, ULONG type, const UCHAR *data, ULONG length,
                              BOOLEAN lp, PULONG irq) {
    LARGE_INTEGER retryDelay;
    retryDelay.QuadPart = -10000LL; /* 1 ms */
    NTSTATUS status = STATUS_DEVICE_BUSY;
    for (ULONG attempt = 0; attempt < 16u; attempt++) {
        status = Transfer(base, type, data, length, lp, irq);
        if (status != STATUS_DEVICE_BUSY) break;
        KeDelayExecutionThread(KernelMode, FALSE, &retryDelay);
    }
    return status;
}

/*
 * Extended panel power transition with optional MIPI DCS 0x10 (Sleep In) / 0x11 (Sleep Out).
 * Matches stock Xiaomi 15 O3 DT (qcom,mdss_dsi_o3_42_0d_0a_dsc_cmd):
 *   off-command-state = "dsi_hs_mode": 0x28 -> 20 ms -> 0x10 -> 120 ms (0x78)
 *   on-command-state  = "dsi_lp_mode": 0x11 -> 120 ms (0x78) -> 0x29 -> 20 ms
 */
NTSTATUS DadaPanelPowerEx(BOOLEAN on, BOOLEAN sleepMode) {
    if (KeGetCurrentIrql() != PASSIVE_LEVEL) return STATUS_INVALID_DEVICE_STATE;
    if (!sleepMode) return DadaPanelPower(on);
    PHYSICAL_ADDRESS p; p.QuadPart = 0xae94000;
    PUCHAR base = MmMapIoSpaceEx(p, 0x1000, PAGE_READWRITE | PAGE_NOCACHE);
    if (!base) return STATUS_INSUFFICIENT_RESOURCES;
    ULONG irq = 0;
    NTSTATUS status;
    LARGE_INTEGER delay;
    if (!on) {
        UCHAR dispOff = 0x28u;
        UCHAR sleepIn = 0x10u;
        status = TransferRetry(base, 5, &dispOff, 1, FALSE, &irq);
        if (NT_SUCCESS(status)) {
            delay.QuadPart = -200000LL; /* 20 ms */
            KeDelayExecutionThread(KernelMode, FALSE, &delay);
            status = TransferRetry(base, 5, &sleepIn, 1, FALSE, &irq);
            if (NT_SUCCESS(status)) {
                delay.QuadPart = -1200000LL; /* 120 ms (DT 0x78) */
                KeDelayExecutionThread(KernelMode, FALSE, &delay);
            }
        }
    } else {
        UCHAR sleepOut = 0x11u;
        UCHAR dispOn = 0x29u;
        status = TransferRetry(base, 5, &sleepOut, 1, TRUE, &irq);
        if (NT_SUCCESS(status)) {
            delay.QuadPart = -1200000LL; /* 120 ms (DT 0x78) */
            KeDelayExecutionThread(KernelMode, FALSE, &delay);
            status = TransferRetry(base, 5, &dispOn, 1, TRUE, &irq);
            if (NT_SUCCESS(status)) {
                delay.QuadPart = -200000LL; /* 20 ms */
                KeDelayExecutionThread(KernelMode, FALSE, &delay);
                sO3ModeSynced = FALSE;
            }
        }
    }
    MmUnmapIoSpace(base, 0x1000);
    return status;
}

NTSTATUS DadaPanelSetDcDimming(BOOLEAN enable, PULONG irq) {
    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !irq) return STATUS_INVALID_PARAMETER;
    PHYSICAL_ADDRESS p;
    p.QuadPart = 0xae94000;
    PUCHAR base = MmMapIoSpaceEx(p, 0x1000, PAGE_READWRITE | PAGE_NOCACHE);
    if (!base) return STATUS_INSUFFICIENT_RESOURCES;
    /* Xiaomi 15 DT: mi,mdss-dsi-dc-on-command = 15 6c 02; dc-off = 15 6c 00 */
    UCHAR cmd[] = {0x6c, enable ? (UCHAR)0x02 : (UCHAR)0x00};
    NTSTATUS status = Transfer(base, 0x15, cmd, sizeof(cmd), FALSE, irq);
    MmUnmapIoSpace(base, 0x1000);
    return status;
}

/*
 * Rate-aware DC dimming control for Xiaomi 15 O3 DDIC (active-panel.dts):
 *   120/60/40/30/24/10/1 Hz family: 0x6c = 0x02 (DC ON) / 0x00 (DC OFF)
 *   90 Hz family:                   0x6c = 0x03 (DC ON) / 0x01 (DC OFF)
 * Uses LP mode + busy retry matching DT mi,mdss-dsi-dc-{on,off}-command-state = "dsi_lp_mode".
 */
NTSTATUS DadaPanelSetDcDimmingForRate(BOOLEAN enable, ULONG hz, PULONG irq) {
    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !irq) return STATUS_INVALID_PARAMETER;
    PHYSICAL_ADDRESS p;
    p.QuadPart = 0xae94000;
    PUCHAR base = MmMapIoSpaceEx(p, 0x1000, PAGE_READWRITE | PAGE_NOCACHE);
    if (!base) return STATUS_INSUFFICIENT_RESOURCES;
    UCHAR val = ((hz == 90u) ? (UCHAR)0x01u : (UCHAR)0x00u) | (enable ? (UCHAR)0x02u : (UCHAR)0x00u);
    UCHAR cmd[] = {0x6c, val};
    NTSTATUS status = TransferRetry(base, 0x15, cmd, sizeof(cmd), TRUE, irq);
    MmUnmapIoSpace(base, 0x1000);
    return status;
}

static NTSTATUS Rate(PUCHAR base, ULONG hz, PULONG completed, PULONG irq) {
    DADA_MODE_COMMAND commands[7];
    ULONG count = DadaRateCommands(hz, commands);
    if (!count) return STATUS_INVALID_PARAMETER;
    *completed = 0;
    for (ULONG i = 0; i < count; i++) {
        NTSTATUS status = TransferRetry(base, commands[i].Type, commands[i].Data, commands[i].Length, TRUE, irq);
        if (!NT_SUCCESS(status)) return status;
        (*completed)++;
    }
    return STATUS_SUCCESS;
}

NTSTATUS DadaPanelSetRateFast(ULONG hz, PULONG completed, PULONG irq) {
    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !DadaRateSupported(hz) || !completed || !irq)
        return STATUS_INVALID_PARAMETER;
    PHYSICAL_ADDRESS p;
    p.QuadPart = 0xae94000;
    PUCHAR base = MmMapIoSpaceEx(p, 0x1000, PAGE_READWRITE | PAGE_NOCACHE);
    if (!base) return STATUS_INSUFFICIENT_RESOURCES;
    NTSTATUS status = Rate(base, hz, completed, irq);
    MmUnmapIoSpace(base, 0x1000);
    return status;
}

/*
 * Extended manual-skip rate switch for Xiaomi 15 O3 DDIC (mdss_dsi_o3_42_0d_0a_dsc_cmd):
 * Supports standard DT fixed rates (24/30/40/60/90/120 Hz) plus LTPO idle skip floors
 * 10 Hz (skip = 0x0b = 11 -> 120/12) and 1 Hz (skip = 0x77 = 119 -> 120/120), matching
 * the skip encoding in active-panel.dts timing@auto_120_to_{10,1}hz, while preserving
 * the active DC dimming state in register 0x6c bit 1 across every switch.
 */
NTSTATUS DadaPanelSetRateSkipEx(ULONG hz, BOOLEAN dcDimming, PULONG completed, PULONG irq) {
    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !completed || !irq)
        return STATUS_INVALID_PARAMETER;
    UCHAR reg6c = ((hz == 90u) ? (UCHAR)0x01u : (UCHAR)0x00u) | (dcDimming ? (UCHAR)0x02u : (UCHAR)0x00u);
    DADA_MODE_COMMAND commands[7];
    ULONG count = 0;
    if (DadaRateSupported(hz)) {
        count = DadaRateCommands(hz, commands);
        if (!count) return STATUS_INVALID_PARAMETER;
        for (ULONG i = 0; i < count; i++) {
            if (commands[i].Length >= 2u && commands[i].Data[0] == 0x6cu) {
                commands[i].Data[1] = reg6c;
            }
        }
    } else if (hz == 10u || hz == 1u) {
        UCHAR skip = (hz == 10u) ? (UCHAR)0x0bu : (UCHAR)0x77u;
        DADA_MODE_COMMAND ext[] = {
            {0x39, 3, {0xf0, 0xaa, 0x1b, 0}},
            {0x15, 2, {0xd0, 0x00, 0, 0}},
            {0x15, 2, {0x75, 0x00, 0, 0}},
            {0x15, 2, {0x6c, reg6c, 0, 0}},
            {0x39, 4, {0x71, 0x01, skip, 0x00}},
            {0x39, 3, {0xf0, 0xaa, 0x10, 0}},
            {0x15, 2, {0xcf, 0x16, 0, 0}}
        };
        count = RTL_NUMBER_OF(ext);
        for (ULONG i = 0; i < count; i++) commands[i] = ext[i];
    } else {
        return STATUS_INVALID_PARAMETER;
    }
    PHYSICAL_ADDRESS p;
    p.QuadPart = 0xae94000;
    PUCHAR base = MmMapIoSpaceEx(p, 0x1000, PAGE_READWRITE | PAGE_NOCACHE);
    if (!base) return STATUS_INSUFFICIENT_RESOURCES;
    *completed = 0;
    NTSTATUS status = STATUS_SUCCESS;
    for (ULONG i = 0; i < count; i++) {
        status = TransferRetry(base, commands[i].Type, commands[i].Data, commands[i].Length, TRUE, irq);
        if (!NT_SUCCESS(status)) break;
        (*completed)++;
    }
    MmUnmapIoSpace(base, 0x1000);
    return status;
}

NTSTATUS DadaPanelSetRateSkip(ULONG hz, PULONG completed, PULONG irq) {
    return DadaPanelSetRateSkipEx(hz, TRUE, completed, irq);
}

/*
 * Stock Xiaomi 15 DDIC hardware ADFR/auto-LTPO mode from active-panel.dts:
 *   minHz == 10: timing@auto_120_to_10hz_index_09 (d5/d7=0b, d2=02 01 03 04 0b 07 09 0b..., d0=11)
 *   minHz == 1:  timing@auto_120_to_1hz_index_05  (d5/d7=77, d2=04 01 03 04 0b 0b 0b 0b 0b 00 0e e0 00, d0=11)
 */
NTSTATUS DadaPanelSetAutoLtpo(ULONG minHz, PULONG completed, PULONG irq) {
    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !completed || !irq || (minHz != 10u && minHz != 1u))
        return STATUS_INVALID_PARAMETER;
    static const UCHAR c71[] = {0x71, 0x00};
    static const UCHAR c75[] = {0x75, 0x01};
    static const UCHAR p1b[] = {0xf0, 0xaa, 0x1b};
    static const UCHAR c65[] = {0x65, 0x0c};
    static const UCHAR d5_10[] = {0xd5, 0x0b, 0x0b, 0x0b, 0x0b};
    static const UCHAR d7_10[] = {0xd7, 0x0b, 0x0b, 0x0b, 0x0b};
    static const UCHAR d2_10[] = {0xd2, 0x02, 0x01, 0x03, 0x04, 0x0b, 0x07, 0x09, 0x0b, 0x00, 0x00, 0x00, 0x00, 0x00};
    static const UCHAR d5_1[] = {0xd5, 0x77, 0x77, 0x77, 0x77};
    static const UCHAR d7_1[] = {0xd7, 0x77, 0x77, 0x77, 0x77};
    static const UCHAR d2_1[] = {0xd2, 0x04, 0x01, 0x03, 0x04, 0x0b, 0x0b, 0x0b, 0x0b, 0x0b, 0x00, 0x0e, 0xe0, 0x00};
    static const UCHAR cd0[] = {0xd0, 0x11};
    static const UCHAR p10[] = {0xf0, 0xaa, 0x10};
    static const UCHAR ccf[] = {0xcf, 0x09};

    const struct { ULONG Type; const UCHAR *Data; ULONG Length; } seq[] = {
        {0x15, c71, sizeof(c71)},
        {0x15, c75, sizeof(c75)},
        {0x39, p1b, sizeof(p1b)},
        {0x15, c65, sizeof(c65)},
        {0x39, (minHz == 1u) ? d5_1 : d5_10, 5u},
        {0x15, c65, sizeof(c65)},
        {0x39, (minHz == 1u) ? d7_1 : d7_10, 5u},
        {0x39, (minHz == 1u) ? d2_1 : d2_10, 14u},
        {0x15, cd0, sizeof(cd0)},
        {0x39, p10, sizeof(p10)},
        {0x15, ccf, sizeof(ccf)},
    };
    PHYSICAL_ADDRESS p;
    p.QuadPart = 0xae94000;
    PUCHAR base = MmMapIoSpaceEx(p, 0x1000, PAGE_READWRITE | PAGE_NOCACHE);
    if (!base) return STATUS_INSUFFICIENT_RESOURCES;
    *completed = 0;
    NTSTATUS status = STATUS_SUCCESS;
    for (ULONG i = 0; i < RTL_NUMBER_OF(seq); i++) {
        status = TransferRetry(base, seq[i].Type, seq[i].Data, seq[i].Length, TRUE, irq);
        if (!NT_SUCCESS(status)) break;
        (*completed)++;
    }
    MmUnmapIoSpace(base, 0x1000);
    return status;
}

NTSTATUS DadaPanelRefresh(ULONG hz, PULONG out) {
    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !DadaRateSupported(hz))
        return STATUS_INVALID_PARAMETER;
    NTSTATUS status = DadaMeasureTe(out + 8);
    if (!NT_SUCCESS(status)) return status;
    ULONG previous = DadaRateFromPeriod(out[15]);
    out[6] = previous;
    if (!previous) return STATUS_NOT_SUPPORTED;
    PHYSICAL_ADDRESS p;
    p.QuadPart = 0xae94000;
    PUCHAR base = MmMapIoSpaceEx(p, 0x1000, PAGE_READWRITE | PAGE_NOCACHE);
    if (!base) return STATUS_INSUFFICIENT_RESOURCES;
    status = Rate(base, hz, out + 4, out + 7);
    if (NT_SUCCESS(status)) {
        LARGE_INTEGER pause; pause.QuadPart = -1000000;
        KeDelayExecutionThread(KernelMode, FALSE, &pause);
        status = DadaMeasureTe(out + 24);
        if (NT_SUCCESS(status) && DadaRateFromPeriod(out[31]) != hz) status = STATUS_IO_DEVICE_ERROR;
    }
    if (!NT_SUCCESS(status)) {
        ULONG restored = 0;
        out[5] = (ULONG)Rate(base, previous, &restored, out + 7);
    }
    MmUnmapIoSpace(base, 0x1000);
    return status;
}

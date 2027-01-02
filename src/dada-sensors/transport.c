/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "sensors.h"

typedef struct {
    ULONG Pid, Tid;
    ULONGLONG Context;
    ULONG Handle, Scalar;
    ULONGLONG Address, Size;
} RPC_MESSAGE;

typedef struct {
    ULONGLONG Pointer, Length;
} RPC_ARGUMENT;

typedef struct {
    ULONG Count, Index;
} RPC_BUFFER;

typedef struct {
    ULONGLONG Address, Size;
} RPC_PAGE;

typedef struct {
    volatile LONG State; /* 0=free, 1=queued, 2=sent */
    WDFREQUEST Request;
    WDFFILEOBJECT File;
    PUCHAR Data;
    ULONG DataSize;
    PHYSICAL_ADDRESS Physical;
    RPC_MESSAGE Message;
    ULONG Offset[16];
    ULONG ArgLen[16];
    ULONG ArgOff[16];
    ULONG ArgCount;
    ULONG InCount;
    ULONG Pid;
    UCHAR Pd;
    LONG Result;
    BOOLEAN Sent;
    BOOLEAN ReleaseSent;
    BOOLEAN IsAudioHeapInit;
    ULONGLONG Release;
} RPC_CALL;

typedef struct {
    DADA_SENSOR_SAMPLE Value;
    volatile LONG Sequence;
    volatile LONG Events;
} SEE_SAMPLE_SLOT;

typedef struct {
    ULONGLONG Suid[2];
    UCHAR Stage;
    UCHAR Rate;
    UCHAR Alternate;
} SEE_SENSOR_STATE;

typedef struct {
    const CHAR *Name;
    ULONG SampleKind;
    ULONG RequestId;
    VOID (*Event)(ULONG kind, ULONG msg_id, DADA_SEE_PB payload);
} SEE_TYPE_SPEC;

static struct {
    WDFDEVICE FilterDevice;
    WDFWAITLOCK Lock;
    KSPIN_LOCK TxLock;
    BOOLEAN Initialized;
    BOOLEAN Running;
    volatile LONG Stopping;
    volatile LONG ActiveIo;
    KEVENT IoDrainedEvent;
    KEVENT WakeEvent;
    PKTHREAD Thread;

    PUCHAR Smem;
    PUCHAR Mutex;
    PUCHAR Ipcc;
    ULONG Partition;
    ULONG PartitionSize;
    PUCHAR Smp2pIn;
    ULONG Smp2pInSize;
    PUCHAR Smp2pOut;
    volatile LONG Smp2pSleepDirty;
    ULONG Smp2pSleepSent;
    PUCHAR Desc;
    PUCHAR TxFifo;
    ULONG TxLength;
    PUCHAR RxFifo;
    ULONG RxLength;
    BOOLEAN VersionSent;
    BOOLEAN VersionReady;
    NTSTATUS LinkStatus;

    BOOLEAN SmmuReady;
    NTSTATUS SmmuStatus;
    ULONG SmmuRouteReason;
    ULONG SmmuSlot[2];
    ULONG SmmuSmr[2];
    ULONG SmmuS2cr;

    /* FastRPC channel ("fastrpcglink-apps-dsp", LCID 7) */
    BOOLEAN RpcOpening;
    BOOLEAN RpcAcked;
    BOOLEAN RpcRequested;
    ULONG RpcRcid;
    ULONG RpcCount;
    ULONG RpcIid[8];
    ULONG RpcSize[8];
    BOOLEAN RpcFree[8];
    ULONG RpcLocalIid;
    ULONGLONG RpcSequence;
    ULONG RpcInvokes;
    ULONG RpcResponses;
    LONG RpcLastResult;
    volatile LONG64 RpcFastUntil;
    RPC_CALL Calls[4];
    WDFFILEOBJECT RpcSessionFile[4];
    ULONG RpcSessionPid[4];
    UCHAR RpcSessionPd[4];

    /* QRTR/SEE channel ("IPCRTR", LCID 6) */
    BOOLEAN SeeOpening;
    BOOLEAN SeeAcked;
    BOOLEAN SeeRequested;
    ULONG SeeRcid;
    ULONG SeeCount;
    ULONG SeeIid[8];
    ULONG SeeSize[8];
    BOOLEAN SeeFree[8];
    ULONG SeeLocalIid;
    ULONG SeeOwnNode;
    ULONG SeeNode;
    ULONG SeePort;
    ULONG SeeResumeNode;
    ULONG SeeResumePort;
    USHORT SeeTxn;
    ULONGLONG SeeDue;
    ULONG SeePacketsRx;

    ULONG AxisSignMask;
    ULONGLONG AlsOemReadyAt;
    WDFWAITLOCK AlsLock;
    PUCHAR FramebufferTop;
    PVOID PowerHandle;
    volatile LONG DisplayPowerOn;
    volatile LONG BrightnessPct;
    volatile LONG CurrentDbv;
    BOOLEAN AlsCalLoaded;
    BOOLEAN AlsStreaming;
    DADA_ALS_CAL_DATA AlsCal;
    DADA_ALS_FILTER_STATE AlsFilter;
    DADA_ALS_DIAG AlsDiag;

    SEE_SENSOR_STATE Sensors[13];
    SEE_SAMPLE_SLOT Samples[DadaSensorCount];
    SEE_SAMPLE_SLOT ActivityAlt;
    volatile LONG64 Demands[DadaSensorCount];
    DADA_GLINK_OPEN_LOG OpenLog;
} gBus;

/* GUID_CONSOLE_DISPLAY_STATE: 6fe69556-704a-47a0-8f24-c28d936fda47 */
static const GUID kConsoleDisplayStateGuid = {
    0x6fe69556u, 0x704au, 0x47a0u, { 0x8fu, 0x24u, 0xc2u, 0x8du, 0x93u, 0x6fu, 0xdau, 0x47u }
};

static NTSTATUS DisplayPowerCallback(LPCGUID setting_guid, PVOID value, ULONG value_len, PVOID context) {
    UNREFERENCED_PARAMETER(context);
    if (setting_guid && value && value_len >= sizeof(ULONG) &&
        RtlCompareMemory(setting_guid, &kConsoleDisplayStateGuid, sizeof(GUID)) == sizeof(GUID)) {
        ULONG state = *(const ULONG *)value;
        LONG next = state != 0u ? 1 : 0;
        if (InterlockedExchange(&gBus.DisplayPowerOn, next) != next) {
            InterlockedExchange(&gBus.Smp2pSleepDirty, 1);
            if (gBus.Running) KeSetEvent(&gBus.WakeEvent, IO_NO_INCREMENT, FALSE);
        }
    }
    return STATUS_SUCCESS;
}

static __forceinline ULONG Rd32(PUCHAR base, ULONG offset) {
    return READ_REGISTER_ULONG((volatile ULONG *)(base + offset));
}
static __forceinline VOID Wr32(PUCHAR base, ULONG offset, ULONG value) {
    WRITE_REGISTER_ULONG((volatile ULONG *)(base + offset), value);
}
static __forceinline USHORT Rd16(PUCHAR base, ULONG offset) {
    return READ_REGISTER_USHORT((volatile USHORT *)(base + offset));
}
static __forceinline VOID Wr16(PUCHAR base, ULONG offset, USHORT value) {
    WRITE_REGISTER_USHORT((volatile USHORT *)(base + offset), value);
}

static VOID SleepMs(ULONG ms) {
    LARGE_INTEGER interval;
    interval.QuadPart = -(LONGLONG)ms * 10000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &interval);
}

static VOID KickIpcc(ULONG signal) {
    KeMemoryBarrier();
    if (gBus.Ipcc) Wr32(gBus.Ipcc, DADA_IPCC_SEND_ID, (DADA_IPCC_CLIENT_LPASS << 16) | signal);
}

static BOOLEAN SmemLock(VOID) {
    if (!gBus.Mutex) return FALSE;
    for (ULONG retry = 0; retry < 100000; retry++) {
        Wr32(gBus.Mutex, 0, 1);
        KeMemoryBarrier();
        if (Rd32(gBus.Mutex, 0) == 1) return TRUE;
        KeStallExecutionProcessor(1);
    }
    return FALSE;
}

static VOID SmemUnlock(VOID) {
    KeMemoryBarrier();
    if (gBus.Mutex) Wr32(gBus.Mutex, 0, 0);
}

static PUCHAR SmemFind(ULONG wanted, ULONG *size_out) {
    if (!gBus.Smem || !gBus.Partition) return NULL;
    ULONG free_off = Rd32(gBus.Smem, gBus.Partition + 12);
    ULONG cursor = 32;
    while (cursor + 16 <= free_off && cursor + 16 <= gBus.PartitionSize) {
        ULONG base = gBus.Partition + cursor;
        ULONG item_size = Rd32(gBus.Smem, base + 4);
        USHORT pad_data = Rd16(gBus.Smem, base + 8);
        USHORT pad_hdr = Rd16(gBus.Smem, base + 10);
        if (Rd16(gBus.Smem, base) != DADA_SMEM_CANARY) return NULL;
        if (item_size < pad_data || cursor + 16 + pad_hdr + item_size > gBus.PartitionSize) return NULL;
        if (Rd16(gBus.Smem, base + 2) == wanted) {
            if (size_out) *size_out = item_size - pad_data;
            return gBus.Smem + base + 16 + pad_hdr;
        }
        cursor += 16 + pad_hdr + item_size;
    }
    return NULL;
}

static PUCHAR SmemAlloc(ULONG item, ULONG size) {
    PUCHAR found = NULL;
    ULONG aligned = (size + 7u) & ~7u;
    if (!SmemLock()) return NULL;
    found = SmemFind(item, NULL);
    if (!found) {
        ULONG free_off = Rd32(gBus.Smem, gBus.Partition + 12);
        ULONG cached = Rd32(gBus.Smem, gBus.Partition + 16);
        if (free_off + 16 + aligned <= cached && cached <= gBus.PartitionSize) {
            ULONG base = gBus.Partition + free_off;
            Wr16(gBus.Smem, base, DADA_SMEM_CANARY);
            Wr16(gBus.Smem, base + 2, (USHORT)item);
            Wr32(gBus.Smem, base + 4, aligned);
            Wr16(gBus.Smem, base + 8, (USHORT)(aligned - size));
            Wr16(gBus.Smem, base + 10, 0);
            Wr32(gBus.Smem, base + 12, 0);
            KeMemoryBarrier();
            Wr32(gBus.Smem, gBus.Partition + 12, free_off + 16 + aligned);
            found = gBus.Smem + base + 16;
        }
    }
    SmemUnlock();
    return found;
}

static VOID FifoRead(ULONG offset, UCHAR *data, ULONG length) {
    for (ULONG idx = 0; idx < length; idx += 4) {
        ULONG word = Rd32(gBus.RxFifo, ((offset + idx) % gBus.RxLength) & ~3u);
        RtlCopyMemory(data + idx, &word, min(4u, length - idx));
    }
}

static BOOLEAN GlinkSend(const UCHAR *data, ULONG length) {
    KIRQL irql;
    KeAcquireSpinLock(&gBus.TxLock, &irql);
    if (!gBus.Desc || !gBus.TxFifo || gBus.TxLength < 32) {
        KeReleaseSpinLock(&gBus.TxLock, irql);
        return FALSE;
    }
    ULONG head = Rd32(gBus.Desc, 4);
    ULONG tail = Rd32(gBus.Desc, 0);
    if (head >= gBus.TxLength || tail >= gBus.TxLength) {
        KeReleaseSpinLock(&gBus.TxLock, irql);
        return FALSE;
    }
    ULONG avail = (tail <= head) ? (gBus.TxLength - head + tail) : (tail - head);
    ULONG padded = (length + 7u) & ~7u;
    if (avail < padded + 16u) {
        KeReleaseSpinLock(&gBus.TxLock, irql);
        return FALSE;
    }
    for (ULONG idx = 0; idx < padded; idx += 4) {
        ULONG word = 0;
        if (idx < length) RtlCopyMemory(&word, data + idx, min(4u, length - idx));
        Wr32(gBus.TxFifo, (head + idx) % gBus.TxLength, word);
    }
    KeMemoryBarrier();
    Wr32(gBus.Desc, 4, (head + padded) % gBus.TxLength);
    KickIpcc(DADA_IPCC_SIGNAL_GLINK);
    KeReleaseSpinLock(&gBus.TxLock, irql);
    return TRUE;
}

static int AudioGlinkSendCb(void *ctx, const ds_u8 *data, ds_u32 length) {
    UNREFERENCED_PARAMETER(ctx);
    return GlinkSend((const UCHAR *)data, (ULONG)length) ? 1 : 0;
}

static void AudioGlinkFifoReadCb(void *ctx, ds_u32 offset, ds_u8 *data, ds_u32 length) {
    UNREFERENCED_PARAMETER(ctx);
    FifoRead((ULONG)offset, (UCHAR *)data, (ULONG)length);
}

static BOOLEAN GlinkCmd(USHORT cmd, USHORT param1, ULONG param2) {
    const ULONG msg[2] = { (ULONG)cmd | ((ULONG)param1 << 16), param2 };
    return GlinkSend((const UCHAR *)msg, sizeof(msg));
}

/* Publish/read lock-free seqlock sensor sample slots. */
static VOID PublishSample(SEE_SAMPLE_SLOT *slot, const LONG *values, ULONG accuracy, NTSTATUS status) {
    InterlockedIncrement(&slot->Sequence);
    RtlCopyMemory(slot->Value.Micro, values, sizeof(slot->Value.Micro));
    slot->Value.Accuracy = accuracy;
    slot->Value.Status = (ds_i32)status;
    slot->Value.Time = NT_SUCCESS(status) ? KeQueryInterruptTime() : 0;
    if (NT_SUCCESS(status)) InterlockedIncrement(&slot->Events);
    InterlockedIncrement(&slot->Sequence);
}

static VOID PublishScalar(SEE_SAMPLE_SLOT *slot, LONG x, NTSTATUS status) {
    const LONG v[4] = { x, 0, 0, 0 };
    PublishSample(slot, v, 0, status);
}

static VOID PublishVector(ULONG kind, const ULONG *bits, ULONG scale, ULONG limit, ULONG accuracy) {
    ds_i32 v[4] = {
        DadaSeeScaled(bits[0], scale, limit),
        DadaSeeScaled(bits[1], scale, limit),
        DadaSeeScaled(bits[2], scale, limit),
        0
    };
    DadaSeeApplyAxisSign(v, gBus.AxisSignMask);
    PublishSample(&gBus.Samples[kind], (const LONG *)v, accuracy, STATUS_SUCCESS);
}

static VOID EventLight(ULONG kind, ULONG id, DADA_SEE_PB payload) {
    UNREFERENCED_PARAMETER(id);
    DADA_SEE_LIGHT_EVENT ev;
    if (!DadaSeeDecodeLightEvent(payload, gBus.AlsStreaming ? 1 : 0, &ev)) return;

    LONG micro[4] = { 0, 0, 0, 0 };
    WdfWaitLockAcquire(gBus.AlsLock, NULL);
    ds_u32 disp_on = (ds_u32)InterlockedCompareExchange(&gBus.DisplayPowerOn, 0, 0);
    ds_u32 pct = (ds_u32)InterlockedCompareExchange(&gBus.BrightnessPct, 0, 0);
    ds_u32 dbv = disp_on ? (ds_u32)InterlockedCompareExchange(&gBus.CurrentDbv, 0, 0) : 0u;
    ds_u32 rgb_q16[3] = { 0, 0, 0 };
    ds_u32 preview_rgb12 = 0;

    if (gBus.FramebufferTop != NULL && disp_on && dbv > 0u) {
        DadaAlsSampleFramebufferLinearRgb(
            gBus.FramebufferTop,
            DADA_FB_SAMPLE_ROWS,
            DADA_ALS_PANEL_PITCH,
            DADA_ALS_PANEL_WIDTH,
            gBus.AlsCal.CenterX,
            gBus.AlsCal.CenterY,
            rgb_q16,
            &preview_rgb12);
    }

    ds_u32 leak_ch[4] = { 0, 0, 0, 0 };
    if (gBus.AlsCalLoaded && disp_on && dbv > 0u) {
        DadaAlsInterpolateLeakage(&gBus.AlsCal, dbv, rgb_q16, leak_ch);
    }

    ds_u32 meas_ch[4] = { 0, 0, 0, 0 };
    ds_u32 raw_mlux = 0, leak_mlux = 0, comp_mlux = 0, hold_rem = 0;
    if (ev.HasChannels) {
        for (ULONG c = 0; c < 4u; c++) {
            ds_i32 sc = DadaSeeScaled(ev.ChBits[c], 65536000u, 2000000000u);
            meas_ch[c] = sc > 0 ? (ds_u32)sc : 0u;
        }
        DadaAlsComputeRawAndCompLux(&gBus.AlsCal, meas_ch, leak_ch, &raw_mlux, &leak_mlux, &comp_mlux);
    } else {
        ds_i32 sc = DadaSeeScaled(ev.LuxBits, 65536000u, 1000000000u);
        raw_mlux = sc > 0 ? (ds_u32)sc : 0u;
        comp_mlux = DadaAlsCompensateScalarLux(&gBus.AlsCal, raw_mlux, leak_ch, &leak_mlux);
    }

    /* TCS3720 integrates for 1 ms (a_time_us=1000) asynchronously against the 120 Hz (8.33 ms)
     * OLED PWM cycle. Reject isolated 1-3 frame PWM-off/partial-edge dropouts where measured raw lux
     * falls below 60% of predicted screen self-emission while the display state is steady. */
    ds_u32 filtered_mlux = gBus.AlsFilter.FilteredMilliLux;
    if (ev.HasChannels && gBus.AlsFilter.Initialized && leak_mlux >= 10000u &&
        raw_mlux * 5u < leak_mlux * 3u && gBus.AlsFilter.PwmSkipCount < 3u) {
        gBus.AlsFilter.PwmSkipCount++;
        hold_rem = gBus.AlsFilter.HoldSamples;
    } else {
        gBus.AlsFilter.PwmSkipCount = 0u;
        filtered_mlux = DadaAlsFilterUpdate(&gBus.AlsFilter, leak_mlux, comp_mlux, &hold_rem);
    }

    gBus.AlsDiag.Size = sizeof(DADA_ALS_DIAG);
    gBus.AlsDiag.CalLoaded = gBus.AlsCalLoaded ? 1u : 0u;
    gBus.AlsDiag.KnotCount = gBus.AlsCal.KnotCount;
    gBus.AlsDiag.StreamingMode = gBus.AlsStreaming ? 1u : 0u;
    gBus.AlsDiag.DisplayOn = disp_on;
    gBus.AlsDiag.BrightnessPercent = pct;
    gBus.AlsDiag.Dbv = dbv;
    gBus.AlsDiag.HoldRemaining = hold_rem;
    gBus.AlsDiag.CenterX = gBus.AlsCal.CenterX;
    gBus.AlsDiag.CenterY = gBus.AlsCal.CenterY;
    for (ULONG c = 0; c < 3u; c++) gBus.AlsDiag.LinearRgbQ16[c] = rgb_q16[c];
    gBus.AlsDiag.PreviewRgb12 = preview_rgb12;
    for (ULONG c = 0; c < 4u; c++) {
        gBus.AlsDiag.MeasChMilli[c] = meas_ch[c];
        gBus.AlsDiag.LeakChMilli[c] = leak_ch[c];
    }
    gBus.AlsDiag.RawMilliLux = raw_mlux;
    gBus.AlsDiag.LeakMilliLux = leak_mlux;
    gBus.AlsDiag.CompMilliLux = comp_mlux;
    gBus.AlsDiag.FilteredMilliLux = filtered_mlux;

    micro[0] = (LONG)min(filtered_mlux, 1000000000u);
    micro[1] = (LONG)min(raw_mlux, 1000000000u);
    micro[2] = (LONG)min(leak_mlux, 1000000000u);
    micro[3] = (LONG)(((dbv & 0xfffu) << 12) | (preview_rgb12 & 0xfffu));
    WdfWaitLockRelease(gBus.AlsLock);

    PublishSample(&gBus.Samples[kind], micro, 0, STATUS_SUCCESS);
}

static VOID EventSimpleOrientationAndAccel(ULONG kind, ULONG id, DADA_SEE_PB payload) {
    UNREFERENCED_PARAMETER(id);
    DADA_SEE_MEASUREMENT m;
    if (!DadaSeeMeasurement(payload, DADA_SEE_FORMAT_FLOATS, 3, 1, &m)) return;
    PublishVector(DadaAccel, m.Bits, 6682812u, 16000u, max(m.Status, 1u));
    ds_i32 orient = DadaSeeSimpleOrientationFromAccel(m.Bits);
    if (orient >= 0) PublishScalar(&gBus.Samples[kind], orient, STATUS_SUCCESS);
}

static VOID EventGyro(ULONG kind, ULONG id, DADA_SEE_PB payload) {
    UNREFERENCED_PARAMETER(id);
    DADA_SEE_MEASUREMENT m;
    if (DadaSeeMeasurement(payload, DADA_SEE_FORMAT_FLOATS, 3, 1, &m)) {
        PublishVector(kind, m.Bits, 3754936206u, 2000000u, max(m.Status, 1u));
    }
}

static VOID EventQuaternion(ULONG kind, ULONG id, DADA_SEE_PB payload) {
    UNREFERENCED_PARAMETER(id);
    DADA_SEE_MEASUREMENT m;
    ds_i32 q[4];
    if (DadaSeeMeasurement(payload, DADA_SEE_FORMAT_FLOATS, 4, 0, &m) && DadaSeeQuaternion(m.Bits, q)) {
        PublishSample(&gBus.Samples[kind], (const LONG *)q, max(m.Status, 1u), STATUS_SUCCESS);
    }
}

static VOID EventGravity(ULONG kind, ULONG id, DADA_SEE_PB payload) {
    UNREFERENCED_PARAMETER(id);
    DADA_SEE_MEASUREMENT m;
    if (!DadaSeeMeasurement(payload, DADA_SEE_FORMAT_GRAVITY, 6, 0, &m)) return;
    PublishVector(kind, m.Bits, 6682812u, 16000u, max(m.Status, 1u));
    PublishVector(DadaLinearAccel, m.Bits + 3, 6682812u, 16000u, max(m.Status, 1u));
}

static VOID EventMagnetometer(ULONG kind, ULONG id, DADA_SEE_PB payload) {
    UNREFERENCED_PARAMETER(id);
    DADA_SEE_MEASUREMENT m;
    if (DadaSeeMeasurement(payload, DADA_SEE_FORMAT_FLOATS, 3, 0, &m)) {
        PublishVector(kind, m.Bits, 655360000u, 100000000u, max(m.Status, 1u));
    }
}

static VOID EventProximity(ULONG kind, ULONG id, DADA_SEE_PB payload) {
    if (id != 769u && id != 771u) return;
    ds_u32 near_val = MAXULONG, status = 0, tag = 0;
    ds_u64 val = 0;
    DADA_SEE_PB data;
    while (payload.At < payload.End) {
        if (!DadaSeeField(&payload, &tag, &data, &val)) return;
        if (!data.At) {
            if (tag == 1) near_val = (ds_u32)val;
            else if (tag == 3) status = (ds_u32)val;
        }
    }
    if (status >= 1 && status <= 3 && near_val <= 1) {
        PublishScalar(&gBus.Samples[kind], (LONG)near_val, STATUS_SUCCESS);
    }
}

static VOID EventPedometer(ULONG kind, ULONG id, DADA_SEE_PB payload) {
    if (id != 1028u) return;
    ds_u32 tag = 0;
    ds_u64 val = 0, steps = 0;
    BOOLEAN found = FALSE;
    DADA_SEE_PB data;
    while (payload.At < payload.End) {
        if (!DadaSeeField(&payload, &tag, &data, &val)) return;
        if (tag == 1 && !data.At) { steps = val; found = TRUE; }
    }
    if (found) PublishScalar(&gBus.Samples[kind], (LONG)min(steps, 0x7fffffffULL), STATUS_SUCCESS);
}

static VOID EventActivity(ULONG kind, ULONG id, DADA_SEE_PB payload) {
    UNREFERENCED_PARAMETER(id);
    ds_u32 tag = 0;
    ds_u64 val = 0, state = 0;
    DADA_SEE_PB data;
    while (payload.At < payload.End) {
        if (!DadaSeeField(&payload, &tag, &data, &val)) return;
        if (tag == 1 && !data.At) state = val;
    }
    PublishScalar(kind == DadaSensorCount ? &gBus.ActivityAlt : &gBus.Samples[kind], (LONG)(state & 0xffu), STATUS_SUCCESS);
}

static VOID EventIgnore(ULONG kind, ULONG id, DADA_SEE_PB payload) {
    UNREFERENCED_PARAMETER(kind);
    UNREFERENCED_PARAMETER(id);
    UNREFERENCED_PARAMETER(payload);
}

static const SEE_TYPE_SPEC kSensorSpecs[13] = {
    { "ambient_light_cal_strm", DadaLight,                  513,                        EventLight },
    { "accel",                  DadaSimpleOrientation,      513,                        EventSimpleOrientationAndAccel },
    { "gyro",                   DadaGyro,                   513,                        EventGyro },
    { "rotv",                   DadaRotation,               513,                        EventQuaternion },
    { "gravity",                DadaGravity,                513,                        EventGravity },
    { "mag",                    DadaMagnetometer,           513,                        EventMagnetometer },
    { "game_rv",                DadaRelativeOrientation,    513,                        EventQuaternion },
    { "geomag_rv",              DadaGeomagneticOrientation, 513,                        EventQuaternion },
    { "proximity",              DadaProximity,              514,                        EventProximity },
    { "pedometer",              DadaPedometer,              514,                        EventPedometer },
    { "motion_detect",          DadaActivity,               514,                        EventActivity },
    { "ar",                     DadaSensorCount,            514,                        EventActivity },
    { "ambient_light_raw",      DadaSensorCount,            DADA_SEE_MSGID_OEM_CONFIG,  EventIgnore }
};
#define SEE_AR_INDEX      11u
#define SEE_ALS_OEM_INDEX 12u

static const CHAR *SeeSensorName(ULONG idx) {
    if (idx == 0u && gBus.Sensors[idx].Alternate) return "ambient_light";
    return (idx == 10u && gBus.Sensors[idx].Alternate) ? "amd" : kSensorSpecs[idx].Name;
}

static VOID SeeSetSlotState(ULONG idx, NTSTATUS status) {
    if (idx == SEE_ALS_OEM_INDEX) return;
    PublishScalar(idx == SEE_AR_INDEX ? &gBus.ActivityAlt : &gBus.Samples[kSensorSpecs[idx].SampleKind], 0, status);
    if (idx == 1u) PublishScalar(&gBus.Samples[DadaAccel], 0, status);
    if (idx == 4u) PublishScalar(&gBus.Samples[DadaLinearAccel], 0, status);
}

static VOID SeeResetAll(NTSTATUS status) {
    RtlZeroMemory(gBus.Sensors, sizeof(gBus.Sensors));
    gBus.AlsOemReadyAt = 0;
    gBus.AlsStreaming = FALSE;
    if (gBus.AlsLock != NULL) {
        WdfWaitLockAcquire(gBus.AlsLock, NULL);
        gBus.AlsFilter.Initialized = 0;
        WdfWaitLockRelease(gBus.AlsLock);
    } else {
        gBus.AlsFilter.Initialized = 0;
    }
    for (ULONG i = 0; i < DadaSensorCount; i++) PublishScalar(&gBus.Samples[i], 0, status);
    PublishScalar(&gBus.ActivityAlt, 0, status);
}

static DADA_SENSOR_SAMPLE ReadSlot(SEE_SAMPLE_SLOT *slot) {
    for (ULONG tries = 0; tries < 4; tries++) {
        LONG seq1 = InterlockedCompareExchange(&slot->Sequence, 0, 0);
        KeMemoryBarrier();
        DADA_SENSOR_SAMPLE s = slot->Value;
        KeMemoryBarrier();
        LONG seq2 = InterlockedCompareExchange(&slot->Sequence, 0, 0);
        if (!(seq1 & 1) && seq1 == seq2) return s;
    }
    DADA_SENSOR_SAMPLE not_ready;
    RtlZeroMemory(&not_ready, sizeof(not_ready));
    not_ready.Status = (ds_i32)STATUS_DEVICE_NOT_READY;
    return not_ready;
}

NTSTATUS DadaSensorReadSample(ULONG kind, DADA_SENSOR_SAMPLE *out_sample) {
    if (!out_sample || kind >= DadaSensorCount) return STATUS_INVALID_PARAMETER;
    InterlockedExchange64(&gBus.Demands[kind], (LONG64)KeQueryInterruptTime());
    if (gBus.Running) KeSetEvent(&gBus.WakeEvent, IO_NO_INCREMENT, FALSE);
    *out_sample = ReadSlot(&gBus.Samples[kind]);
    if (kind == DadaActivity && gBus.Sensors[SEE_AR_INDEX].Stage == 3) {
        DADA_SENSOR_SAMPLE alt = ReadSlot(&gBus.ActivityAlt);
        if (NT_SUCCESS((NTSTATUS)alt.Status) && alt.Time) *out_sample = alt;
    }
    return STATUS_SUCCESS;
}

static BOOLEAN SeeSensorActive(ULONG kind, ULONGLONG now) {
    if (kind >= DadaSensorCount) return FALSE;
    ULONGLONG demand = (ULONGLONG)InterlockedCompareExchange64(&gBus.Demands[kind], 0, 0);
    return demand != 0 && (now >= demand ? (now - demand) < 50000000ULL : TRUE);
}

static BOOLEAN SeeSendPacket(ULONG type, ULONG node, ULONG port, const UCHAR *data, ULONG size) {
    if (size > 1024 || !gBus.SeeAcked || !gBus.SeeRcid) return FALSE;
    ULONG idx;
    for (idx = 0; idx < gBus.SeeCount && !(gBus.SeeFree[idx] && gBus.SeeSize[idx] >= 32 + size); idx++);
    if (idx == gBus.SeeCount) {
        if (!gBus.SeeRequested) gBus.SeeRequested = GlinkCmd(GLINK_CMD_RX_INTENT_REQ, DADA_SEE_CID, 32 + size);
        return FALSE;
    }
    UCHAR pkt[16 + 32 + 1024];
    ULONG hdr[12] = {
        GLINK_CMD_TX_DATA | (DADA_SEE_CID << 16), gBus.SeeIid[idx], 32 + size, 0,
        1, type, gBus.SeeOwnNode, (type == 1 || type == 7) ? 0x100u : 0xfffffffeu, 0, size, node, port
    };
    RtlCopyMemory(pkt, hdr, sizeof(hdr));
    if (size) RtlCopyMemory(pkt + sizeof(hdr), data, size);
    if (!GlinkSend(pkt, sizeof(hdr) + size)) return FALSE;
    gBus.SeeFree[idx] = FALSE;
    return TRUE;
}

static BOOLEAN SeeSendRequest(const ULONGLONG *suid, ULONG req_id, const UCHAR *body, UCHAR size) {
    if (size > 80) return FALSE;
    UCHAR pkt[128] = { 0 };
    pkt[0] = 0;
    *(USHORT UNALIGNED *)(pkt + 1) = ++gBus.SeeTxn;
    *(USHORT UNALIGNED *)(pkt + 3) = 0x20;
    pkt[7] = 1;
    UCHAR *p = pkt + 12;
    *p++ = 0x0a; *p++ = 18; *p++ = 9;
    RtlCopyMemory(p, suid, 8); p += 8;
    *p++ = 17;
    RtlCopyMemory(p, suid + 1, 8); p += 8;
    *p++ = 0x15;
    RtlCopyMemory(p, &req_id, 4); p += 4;
    *p++ = 0x1a; *p++ = 4; *p++ = 8; *p++ = 1; *p++ = 16; *p++ = 0;
    *p++ = 0x22; *p++ = (UCHAR)(size + 2); *p++ = 0x12; *p++ = size;
    if (size) RtlCopyMemory(p, body, size);
    p += size;
    *(USHORT UNALIGNED *)(pkt + 5) = (USHORT)(p - pkt - 7);
    *(USHORT UNALIGNED *)(pkt + 8) = (USHORT)(p - pkt - 10);
    *(USHORT UNALIGNED *)(pkt + 10) = (USHORT)(p - pkt - 12);
    return SeeSendPacket(1, gBus.SeeNode, gBus.SeePort, pkt, (ULONG)(p - pkt));
}

static VOID SeePoll(VOID) {
    if (!gBus.VersionReady || gBus.Stopping) return;
    if (gBus.SeeResumePort) {
        ULONG confirm[5] = { 7, gBus.SeeOwnNode, 0x100, 0, 0 };
        if (!SeeSendPacket(7, gBus.SeeResumeNode, gBus.SeeResumePort, (const UCHAR *)confirm, sizeof(confirm))) return;
        gBus.SeeResumePort = 0;
    }
    if (!gBus.SeeOpening) {
        const ULONG open_cmd[4] = { GLINK_CMD_OPEN | (DADA_SEE_CID << 16), 7, 0x52435049u, 0x00005254u }; /* "IPCRTR\0" */
        gBus.SeeOpening = GlinkSend((const UCHAR *)open_cmd, sizeof(open_cmd));
    }
    if (!gBus.SeeRcid || !gBus.SeeAcked || !gBus.SeeCount || KeQueryInterruptTime() < gBus.SeeDue) return;
    gBus.SeeDue = KeQueryInterruptTime() + 10000000ULL; /* 1s retry cadence until subscribed */
    if (!gBus.SeePort) {
        ULONG hello[5] = { 2, 0, 0, 0, 0 };
        SeeSendPacket(2, 0xffffffffu, 0xfffffffeu, (const UCHAR *)hello, sizeof(hello));
        return;
    }
    for (ULONG i = 0; i < RTL_NUMBER_OF(gBus.Sensors); i++) {
        SEE_SENSOR_STATE *st = &gBus.Sensors[i];
        if (!st->Stage) {
            static const ULONGLONG kLookupUid[2] = { 0xababababababababULL, 0xababababababababULL };
            UCHAR body[32];
            UCHAR n = (UCHAR)strlen(SeeSensorName(i));
            /* Omit default_only=1 for ambient_light (i==0) and ambient_light_raw so sns_suid returns
             * the streaming ALS SUID (sensor_type=2) alongside the default on-change SUID. */
            UCHAR req_len = (i == 0u || i == SEE_ALS_OEM_INDEX) ? (UCHAR)(n + 4) : (UCHAR)(n + 6);
            body[0] = 10; body[1] = n;
            RtlCopyMemory(body + 2, SeeSensorName(i), n);
            body[n + 2] = 16; body[n + 3] = 1;
            body[n + 4] = 24; body[n + 5] = 1;
            if (SeeSendRequest(kLookupUid, 512, body, req_len)) st->Stage = 1;
        } else {
            ULONGLONG now = KeQueryInterruptTime();
            BOOLEAN raw_accel = (i == 1u) && SeeSensorActive(DadaAccel, now);
            BOOLEAN active = raw_accel ||
                (i == SEE_AR_INDEX ? SeeSensorActive(DadaActivity, now)
                 : i == SEE_ALS_OEM_INDEX ? (SeeSensorActive(DadaLight, now) || SeeSensorActive(DadaProximity, now))
                 : SeeSensorActive(kSensorSpecs[i].SampleKind, now)) ||
                (i == 4u && SeeSensorActive(DadaLinearAccel, now));
            ULONG req_id = (i == 0u) ? (gBus.AlsStreaming ? 513u : 514u) : kSensorSpecs[i].RequestId;
            UCHAR rate = (UCHAR)((i == 0u || i >= 5u || i == 3u) ? 2u : (i == 1u && !raw_accel) ? 0u : 1u);
            if (active && (st->Stage == 2u || (st->Stage == 3u && req_id == 513u && st->Rate != rate))) {
                if (i == 0u || i == 8u) {
                    /* Xiaomi 15 sns_tcs3720_fb shares one instance across ALS and proximity, initializes
                     * current_bk=255 (which disables TCS3720 internal VSync 0xb1[3] on first DRI IRQ), and
                     * uses a 100 ms power-rail warmup timer. Send OEM_CONFIG BACKLIGHT=0 on ambient_light_raw
                     * (sensor_type=3) first and wait 150 ms before enabling ambient_light or proximity. */
                    UCHAR oem_stage = gBus.Sensors[SEE_ALS_OEM_INDEX].Stage;
                    if (oem_stage < 3u) {
                        continue;
                    }
                    if (oem_stage == 3u && now < gBus.AlsOemReadyAt) {
                        if (gBus.SeeDue > gBus.AlsOemReadyAt) gBus.SeeDue = gBus.AlsOemReadyAt;
                        continue;
                    }
                }
                static const UCHAR kRates[3][5] = {
                    { 13, 0, 0, 16, 65 }, /* 9.0 Hz  */
                    { 13, 0, 0, 72, 66 }, /* 50.0 Hz */
                    { 13, 0, 0, 32, 65 }  /* 10.0 Hz */
                };
                UCHAR oem_body[8];
                const UCHAR *body = NULL;
                UCHAR body_len = 0;
                if (req_id == 513u) {
                    body = kRates[rate];
                    body_len = 5u;
                } else if (req_id == DADA_SEE_MSGID_OEM_CONFIG) {
                    body_len = (UCHAR)DadaSeeEncodeOemBacklight(0u, oem_body, sizeof(oem_body));
                    body = oem_body;
                }
                if (SeeSendRequest(st->Suid, req_id, body, body_len)) {
                    st->Stage = 3u;
                    st->Rate = rate;
                    if (i == SEE_ALS_OEM_INDEX) {
                        gBus.AlsOemReadyAt = now + 1500000ULL; /* 150 ms > 100 ms TCS3720 rail settle */
                        if (gBus.SeeDue > gBus.AlsOemReadyAt) gBus.SeeDue = gBus.AlsOemReadyAt;
                    }
                }
            } else if (st->Stage == 3u && !active &&
                       (i != SEE_ALS_OEM_INDEX || (gBus.Sensors[0].Stage != 3u && gBus.Sensors[8].Stage != 3u)) &&
                       SeeSendRequest(st->Suid, 10u, NULL, 0)) {
                st->Stage = 2u;
                if (i == 0u && gBus.AlsLock != NULL) {
                    WdfWaitLockAcquire(gBus.AlsLock, NULL);
                    gBus.AlsFilter.Initialized = 0;
                    WdfWaitLockRelease(gBus.AlsLock);
                }
                if (i == SEE_ALS_OEM_INDEX) gBus.AlsOemReadyAt = 0;
                SeeSetSlotState(i, STATUS_DEVICE_NOT_READY);
            }
        }
    }
}

static VOID SeeHandleEvent(const ULONGLONG *source, DADA_SEE_PB event) {
    ds_u32 tag = 0, id = 0;
    ds_u64 val = 0;
    DADA_SEE_PB data, payload = { 0, 0 };
    while (event.At < event.End) {
        if (!DadaSeeField(&event, &tag, &data, &val)) return;
        if (tag == 1) id = (ds_u32)val;
        else if (tag == 3) payload = data;
    }
    if (!payload.At) return;
    if (id == 768u && source[0] == 0xababababababababULL && source[1] == 0xababababababababULL) {
        ULONGLONG suid[2] = { 0, 0 };
        BOOLEAN suid_stream = FALSE;
        LONG sensor_idx = -1;
        while (payload.At < payload.End) {
            if (!DadaSeeField(&payload, &tag, &data, &val)) return;
            if (tag == 1 && data.At) {
                for (ULONG i = 0; i < RTL_NUMBER_OF(gBus.Sensors); i++) {
                    SIZE_T n = strlen(SeeSensorName(i));
                    if ((SIZE_T)(data.End - data.At) == n && RtlCompareMemory(data.At, SeeSensorName(i), n) == n) {
                        sensor_idx = (LONG)i;
                    }
                }
            } else if (tag == 2 && data.At) {
                ULONGLONG cand[2] = { 0, 0 };
                while (data.At < data.End) {
                    DADA_SEE_PB field;
                    if (!DadaSeeField(&data, &tag, &field, &val)) return;
                    if (tag == 1 || tag == 2) cand[tag - 1] = val;
                }
                if (cand[0] || cand[1]) {
                    if (cand[0] == DADA_TCS3720_ALS_STREAM_SUID_LO &&
                        cand[1] == DADA_TCS3720_ALS_STREAM_SUID_HI) {
                        suid[0] = cand[0];
                        suid[1] = cand[1];
                        suid_stream = TRUE;
                    } else if (!suid[0] && !suid[1]) {
                        suid[0] = cand[0];
                        suid[1] = cand[1];
                    }
                }
            }
        }
        if (sensor_idx < 0) return;
        SEE_SENSOR_STATE *st = &gBus.Sensors[sensor_idx];
        if (!suid[0] && !suid[1]) {
            if ((sensor_idx == 0 || sensor_idx == 10) && !st->Alternate) {
                st->Alternate = 1;
                st->Stage = 0;
                SeeSetSlotState((ULONG)sensor_idx, STATUS_DEVICE_NOT_READY);
            } else {
                SeeSetSlotState((ULONG)sensor_idx, STATUS_NO_SUCH_DEVICE);
            }
            return;
        }
        if (st->Stage < 2 || RtlCompareMemory(st->Suid, suid, sizeof(suid)) != sizeof(suid)) {
            if (st->Stage == 3u) {
                (VOID)SeeSendRequest(st->Suid, 10u, NULL, 0);
            }
            RtlCopyMemory(st->Suid, suid, sizeof(suid));
            if (sensor_idx == 0) gBus.AlsStreaming = (BOOLEAN)(suid_stream || !st->Alternate);
            st->Stage = 2;
            SeeSetSlotState((ULONG)sensor_idx, STATUS_DEVICE_NOT_READY);
        }
        return;
    }
    if (id != 1025u && id != 769u && id != 771u && id != 1028u && id != 775u && id != 772u && id != 800u) return;
    for (ULONG i = 0; i < RTL_NUMBER_OF(gBus.Sensors); i++) {
        SEE_SENSOR_STATE *st = &gBus.Sensors[i];
        if (st->Stage == 3u && RtlCompareMemory(st->Suid, source, sizeof(st->Suid)) == sizeof(st->Suid)) {
            kSensorSpecs[i].Event(kSensorSpecs[i].SampleKind, id, payload);
            return;
        }
    }
}

static VOID SeeReceiveQrtr(const UCHAR *pkt, ULONG size) {
    if (size < 32) return;
    const ULONG UNALIGNED *h = (const ULONG UNALIGNED *)pkt;
    if (h[0] != 1u || h[5] > size - 32u) return;
    gBus.SeePacketsRx++;
    if (h[6] != MAXULONG) gBus.SeeOwnNode = h[6];
    size = h[5];
    pkt += 32;
    if (h[1] == 1u && h[4]) {
        gBus.SeeResumeNode = h[2];
        gBus.SeeResumePort = h[3];
    }
    if (h[1] == 2u) {
        gBus.SeeDue = 0;
        return;
    }
    if (h[1] == 4u && size >= 20u) {
        const ULONG UNALIGNED *v = (const ULONG UNALIGNED *)pkt;
        if (v[1] == 400u && (v[2] & 255u) == 1u && (gBus.SeeNode != v[3] || gBus.SeePort != v[4])) {
            gBus.SeeNode = v[3];
            gBus.SeePort = v[4];
            gBus.SeeDue = 0;
            SeeResetAll(STATUS_DEVICE_NOT_READY);
        }
        return;
    }
    if (h[1] != 1u || h[2] != gBus.SeeNode || h[3] != gBus.SeePort || size < 7u || (pkt[0] != 2u && pkt[0] != 4u)) return;
    BOOLEAN response = pkt[0] == 2u;
    USHORT msg_id = *(const USHORT UNALIGNED *)(pkt + 3);
    if (msg_id != (response ? 0x20u : 0x21u)) return;
    ULONG bytes = *(const USHORT UNALIGNED *)(pkt + 5);
    if (bytes > size - 7u) return;
    pkt += 7;
    while (bytes >= 3u) {
        UCHAR tlv_type = pkt[0];
        ULONG count = *(const USHORT UNALIGNED *)(pkt + 1);
        pkt += 3;
        bytes -= 3;
        if (count > bytes) return;
        if (response) {
            if ((tlv_type == 2u && count == 4u && *(const USHORT UNALIGNED *)pkt) ||
                (tlv_type == 0x11u && count == 4u && *(const ULONG UNALIGNED *)pkt)) {
                SeeResetAll(STATUS_DEVICE_PROTOCOL_ERROR);
            }
        } else if (tlv_type == 2u && count >= 2u) {
            ULONG n = *(const USHORT UNALIGNED *)pkt;
            if (n > count - 2u) return;
            DADA_SEE_PB pb = { pkt + 2, pkt + 2 + n };
            ULONGLONG source[2] = { 0, 0 };
            while (pb.At < pb.End) {
                ds_u32 tag = 0;
                ds_u64 val = 0;
                DADA_SEE_PB data;
                if (!DadaSeeField(&pb, &tag, &data, &val)) return;
                if (tag == 1u && data.At) {
                    while (data.At < data.End) {
                        DADA_SEE_PB field;
                        if (!DadaSeeField(&data, &tag, &field, &val)) return;
                        if (tag == 1u || tag == 2u) source[tag - 1u] = val;
                    }
                } else if (tag == 2u && data.At) {
                    SeeHandleEvent(source, data);
                }
            }
        }
        pkt += count;
        bytes -= count;
    }
    gBus.SeeDue = 0;
    SeePoll();
}

static BOOLEAN SeeHandleGlink(USHORT cmd, USHORT p1, ULONG p2, ULONG tail, const ULONG *frame) {
    if (cmd == GLINK_CMD_OPEN) {
        UCHAR name[32] = { 0 };
        FifoRead(tail + 8, name, min(p2 & 0xffffu, 31u));
        if (strcmp((const CHAR *)name, "IPCRTR") != 0) return FALSE;
        gBus.SeeRcid = p1;
        gBus.SeeOwnNode = 1;
        gBus.SeeCount = 0;
        gBus.SeeNode = gBus.SeePort = gBus.SeeResumePort = 0;
        gBus.SeeDue = 0;
        GlinkCmd(GLINK_CMD_OPEN_ACK, p1, 0);
        gBus.SeeLocalIid = 1;
        const ULONG intent[4] = { GLINK_CMD_INTENT | (DADA_SEE_CID << 16), 1, 2048, gBus.SeeLocalIid };
        GlinkSend((const UCHAR *)intent, sizeof(intent));
        SeePoll();
        return TRUE;
    }
    if (cmd == GLINK_CMD_OPEN_ACK && p1 == DADA_SEE_CID) {
        gBus.SeeAcked = TRUE;
        GlinkCmd(GLINK_CMD_RX_INTENT_REQ, DADA_SEE_CID, 1100);
        return TRUE;
    }
    if (cmd == GLINK_CMD_CLOSE_ACK && p1 == DADA_SEE_CID) {
        gBus.SeeAcked = FALSE;
        gBus.SeeOpening = FALSE;
        return TRUE;
    }
    if (!gBus.SeeRcid || p1 != gBus.SeeRcid) return FALSE;
    if (cmd == GLINK_CMD_INTENT) {
        gBus.SeeRequested = FALSE;
        for (ULONG i = 0; i < p2; i++) {
            ULONG pair[2];
            FifoRead(tail + 8 + i * 8, (UCHAR *)pair, 8);
            ULONG j;
            for (j = 0; j < gBus.SeeCount && gBus.SeeIid[j] != pair[1]; j++);
            if (j < 8) {
                gBus.SeeSize[j] = pair[0];
                gBus.SeeIid[j] = pair[1];
                gBus.SeeFree[j] = TRUE;
                gBus.SeeCount = max(gBus.SeeCount, j + 1);
            }
        }
        gBus.SeeDue = 0;
        return TRUE;
    }
    if (cmd == GLINK_CMD_INTENT_REQ_ACK) {
        if (!p2) gBus.SeeRequested = FALSE;
        return TRUE;
    }
    if (cmd == GLINK_CMD_RX_DONE || cmd == GLINK_CMD_RX_DONE_REUSE) {
        for (ULONG i = 0; i < gBus.SeeCount; i++) {
            if (gBus.SeeIid[i] == p2) {
                if (cmd == GLINK_CMD_RX_DONE_REUSE) gBus.SeeFree[i] = TRUE;
                else {
                    --gBus.SeeCount;
                    gBus.SeeIid[i] = gBus.SeeIid[gBus.SeeCount];
                    gBus.SeeSize[i] = gBus.SeeSize[gBus.SeeCount];
                    gBus.SeeFree[i] = gBus.SeeFree[gBus.SeeCount];
                }
                break;
            }
        }
        return TRUE;
    }
    if (cmd == GLINK_CMD_RX_INTENT_REQ) {
        ULONG intent[4] = { GLINK_CMD_INTENT | (DADA_SEE_CID << 16), 1, 2048, gBus.SeeLocalIid + 1 };
        BOOLEAN granted = p2 <= 2048u && gBus.SeeLocalIid < MAXULONG && GlinkSend((const UCHAR *)intent, sizeof(intent));
        if (granted) gBus.SeeLocalIid++;
        GlinkCmd(GLINK_CMD_INTENT_REQ_ACK, DADA_SEE_CID, granted);
        return TRUE;
    }
    if (cmd == GLINK_CMD_TX_DATA || cmd == GLINK_CMD_TX_DATA_CONT) {
        if (cmd == GLINK_CMD_TX_DATA && !frame[1] && frame[0] <= 2048u) {
            UCHAR buf[2048];
            FifoRead(tail + 16, buf, frame[0]);
            SeeReceiveQrtr(buf, frame[0]);
        }
        return TRUE;
    }
    if (cmd == GLINK_CMD_CLOSE) {
        GlinkCmd(GLINK_CMD_CLOSE_ACK, p1, 0);
        gBus.SeeRcid = 0;
        gBus.SeeAcked = FALSE;
        gBus.SeeOpening = FALSE;
        gBus.SeeCount = 0;
        gBus.SeeNode = gBus.SeePort = 0;
        SeeResetAll(STATUS_DEVICE_NOT_CONNECTED);
        return TRUE;
    }
    return FALSE;
}

/* Request FastRPC cb@3 SMR programming from the standalone SMMU service (\\Device\\DadaSmmu). */
static NTSTATUS EnsureSmmuFastrpcConfigured(VOID) {
    if (gBus.SmmuReady) return STATUS_SUCCESS;
    if (!gBus.FilterDevice) return STATUS_DEVICE_NOT_READY;
    WDFIOTARGET target = NULL;
    NTSTATUS status = WdfIoTargetCreate(gBus.FilterDevice, WDF_NO_OBJECT_ATTRIBUTES, &target);
    if (!NT_SUCCESS(status)) {
        gBus.SmmuStatus = status;
        return status;
    }
    DECLARE_CONST_UNICODE_STRING(name, DADA_SMMU_DEVICE_NT_PATH);
    WDF_IO_TARGET_OPEN_PARAMS open_params;
    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&open_params, (PUNICODE_STRING)&name, GENERIC_READ | GENERIC_WRITE);
    open_params.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;
    for (ULONG attempt = 0u; attempt < 100u; attempt++) {
        status = WdfIoTargetOpen(target, &open_params);
        if (NT_SUCCESS(status)) break;
        if (status != STATUS_OBJECT_NAME_NOT_FOUND && status != STATUS_NO_SUCH_DEVICE) break;
        LARGE_INTEGER delay;
        delay.QuadPart = -1000000LL;
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
    }
    if (NT_SUCCESS(status)) {
        DSB_REQUEST req = { sizeof(req), DADA_SMMU_BROKER_VERSION };
        DSB_FASTRPC_REPLY rep;
        RtlZeroMemory(&rep, sizeof(rep));
        WDF_MEMORY_DESCRIPTOR in_desc, out_desc;
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&in_desc, &req, sizeof(req));
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&out_desc, &rep, sizeof(rep));
        WDF_REQUEST_SEND_OPTIONS opts;
        WDF_REQUEST_SEND_OPTIONS_INIT(&opts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
        WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&opts, WDF_REL_TIMEOUT_IN_MS(500));
        status = WdfIoTargetSendIoctlSynchronously(target, NULL, DADA_SMMU_FASTRPC_IOCTL, &in_desc, &out_desc, &opts, NULL);
        gBus.SmmuRouteReason = rep.route_reason;
        gBus.SmmuSlot[0] = rep.slot[0];
        gBus.SmmuSlot[1] = rep.slot[1];
        gBus.SmmuSmr[0] = rep.smr[0];
        gBus.SmmuSmr[1] = rep.smr[1];
        gBus.SmmuS2cr = rep.s2cr;
        if (NT_SUCCESS(status) && rep.route_reason == DSB_OK) {
            gBus.SmmuReady = TRUE;
        } else if (NT_SUCCESS(status)) {
            status = STATUS_DEVICE_CONFIGURATION_ERROR;
        }
        WdfIoTargetClose(target);
    }
    WdfObjectDelete(target);
    gBus.SmmuStatus = status;
    return status;
}

static VOID RpcQueueReleaseLocked(RPC_CALL *c) {
    if (!c->Data || c->DataSize < PAGE_SIZE || !c->Pid || c->Release) return;
    ULONG rel_off = c->DataSize - PAGE_SIZE;
    PUCHAR data = c->Data + rel_off;
    RtlZeroMemory(data, 516);
    RPC_ARGUMENT *a = (RPC_ARGUMENT *)data;
    RPC_BUFFER *b = (RPC_BUFFER *)(a + 1);
    RPC_PAGE *p = (RPC_PAGE *)(b + 1);
    a->Pointer = (ULONGLONG)(ULONG_PTR)(data + 512);
    a->Length = 4;
    b->Count = 1;
    b->Index = 0;
    p->Address = DadaFastrpcEncodePageAddr((ds_u64)c->Physical.QuadPart, rel_off);
    p->Size = PAGE_SIZE;
    RtlCopyMemory(data + 512, &c->Pid, 4);
    c->ReleaseSent = FALSE;
    KeMemoryBarrier();
    UCHAR pd = c->Pd ? c->Pd : 2u;
    c->Release = (++gBus.RpcSequence << 16) | ((ULONGLONG)(c - gBus.Calls + 3) << 8) | (ULONGLONG)pd;
}

static VOID RpcEvtRequestCancel(WDFREQUEST request) {
    WdfWaitLockAcquire(gBus.Lock, NULL);
    for (ULONG i = 0; i < RTL_NUMBER_OF(gBus.Calls); i++) {
        RPC_CALL *c = &gBus.Calls[i];
        if (c->Request == request) {
            c->Request = NULL;
            if (!c->Sent) c->State = 0;
            break;
        }
    }
    WdfWaitLockRelease(gBus.Lock);
    WdfRequestComplete(request, STATUS_CANCELLED);
}

static BOOLEAN RpcSendMsg(const RPC_MESSAGE *msg) {
    if (!gBus.RpcAcked || !gBus.RpcRcid) return FALSE;
    ULONG idx;
    for (idx = 0; idx < gBus.RpcCount && !(gBus.RpcFree[idx] && gBus.RpcSize[idx] >= sizeof(*msg)); idx++);
    if (idx == gBus.RpcCount) {
        if (!gBus.RpcRequested) gBus.RpcRequested = GlinkCmd(GLINK_CMD_RX_INTENT_REQ, DADA_RPC_CID, sizeof(*msg));
        return FALSE;
    }
    UCHAR pkt[16 + sizeof(*msg)];
    ULONG hdr[4] = { GLINK_CMD_TX_DATA | (DADA_RPC_CID << 16), gBus.RpcIid[idx], sizeof(*msg), 0 };
    RtlCopyMemory(pkt, hdr, sizeof(hdr));
    RtlCopyMemory(pkt + 16, msg, sizeof(*msg));
    if (!GlinkSend(pkt, sizeof(pkt))) return FALSE;
    gBus.RpcFree[idx] = FALSE;
    return TRUE;
}

static VOID RpcPoll(VOID) {
    if (!gBus.VersionReady || gBus.Stopping) return;
    WdfWaitLockAcquire(gBus.Lock, NULL);
    BOOLEAN pending = FALSE;
    for (ULONG i = 0; i < RTL_NUMBER_OF(gBus.Calls); i++) {
        pending |= (gBus.Calls[i].State == 1 || (gBus.Calls[i].Release && !gBus.Calls[i].ReleaseSent));
    }
    if (!gBus.RpcOpening && pending) {
        static const CHAR kRpcName[] = "fastrpcglink-apps-dsp";
        UCHAR open_pkt[32] = { 0 };
        ULONG hdr[2] = { GLINK_CMD_OPEN | (DADA_RPC_CID << 16), sizeof(kRpcName) };
        RtlCopyMemory(open_pkt, hdr, 8);
        RtlCopyMemory(open_pkt + 8, kRpcName, sizeof(kRpcName));
        gBus.RpcOpening = GlinkSend(open_pkt, sizeof(open_pkt));
    }
    for (ULONG i = 0; i < RTL_NUMBER_OF(gBus.Calls); i++) {
        RPC_CALL *c = &gBus.Calls[i];
        if (!c->Release || c->ReleaseSent) continue;
        RPC_MESSAGE m = {
            0, 0, c->Release, 1u, 0x01010000u,
            DadaFastrpcEncodePageAddr((ds_u64)c->Physical.QuadPart, c->DataSize - PAGE_SIZE), PAGE_SIZE
        };
        c->ReleaseSent = RpcSendMsg(&m);
    }
    for (ULONG i = 0; i < RTL_NUMBER_OF(gBus.Calls); i++) {
        RPC_CALL *c = &gBus.Calls[i];
        if (c->State != 1 || !c->Request) continue;
        KeMemoryBarrier();
        if (RpcSendMsg(&c->Message)) {
            c->Sent = TRUE;
            c->State = 2;
        }
    }
    WdfWaitLockRelease(gBus.Lock);
}

static BOOLEAN RpcHandleGlink(USHORT cmd, USHORT p1, ULONG p2, ULONG tail, const ULONG *frame) {
    if (cmd == GLINK_CMD_OPEN) {
        CHAR name[32] = { 0 };
        FifoRead(tail + 8, (UCHAR *)name, min(p2 & 0xffffu, 31u));
        if (strcmp(name, "fastrpcglink-apps-dsp") != 0) return FALSE;
        gBus.RpcRcid = p1;
        gBus.RpcLocalIid = 1;
        gBus.RpcCount = 0;
        GlinkCmd(GLINK_CMD_OPEN_ACK, p1, 0);
        const ULONG intent[4] = { GLINK_CMD_INTENT | (DADA_RPC_CID << 16), 1, 64, gBus.RpcLocalIid };
        GlinkSend((const UCHAR *)intent, sizeof(intent));
        return TRUE;
    }
    if (cmd == GLINK_CMD_OPEN_ACK && p1 == DADA_RPC_CID) {
        gBus.RpcAcked = TRUE;
        return TRUE;
    }
    if (cmd == GLINK_CMD_CLOSE_ACK && p1 == DADA_RPC_CID) {
        gBus.RpcAcked = FALSE;
        gBus.RpcOpening = FALSE;
        return TRUE;
    }
    if (!gBus.RpcRcid || p1 != gBus.RpcRcid) return FALSE;
    if (cmd == GLINK_CMD_INTENT) {
        gBus.RpcRequested = FALSE;
        for (ULONG i = 0; i < p2; i++) {
            ULONG pair[2];
            FifoRead(tail + 8 + i * 8, (UCHAR *)pair, 8);
            ULONG j;
            for (j = 0; j < gBus.RpcCount && gBus.RpcIid[j] != pair[1]; j++);
            if (j < 8) {
                gBus.RpcIid[j] = pair[1];
                gBus.RpcSize[j] = pair[0];
                gBus.RpcFree[j] = TRUE;
                gBus.RpcCount = max(gBus.RpcCount, j + 1);
            }
        }
        return TRUE;
    }
    if (cmd == GLINK_CMD_INTENT_REQ_ACK) {
        if (!p2) gBus.RpcRequested = FALSE;
        return TRUE;
    }
    if (cmd == GLINK_CMD_RX_DONE || cmd == GLINK_CMD_RX_DONE_REUSE) {
        for (ULONG i = 0; i < gBus.RpcCount; i++) {
            if (gBus.RpcIid[i] == p2) {
                if (cmd == GLINK_CMD_RX_DONE_REUSE) gBus.RpcFree[i] = TRUE;
                else {
                    --gBus.RpcCount;
                    gBus.RpcIid[i] = gBus.RpcIid[gBus.RpcCount];
                    gBus.RpcSize[i] = gBus.RpcSize[gBus.RpcCount];
                    gBus.RpcFree[i] = gBus.RpcFree[gBus.RpcCount];
                }
                break;
            }
        }
        return TRUE;
    }
    if (cmd == GLINK_CMD_RX_INTENT_REQ) {
        ULONG intent[4] = { GLINK_CMD_INTENT | (DADA_RPC_CID << 16), 1, 64, gBus.RpcLocalIid + 1 };
        BOOLEAN granted = p2 <= 64u && gBus.RpcLocalIid < MAXULONG && GlinkSend((const UCHAR *)intent, sizeof(intent));
        if (granted) gBus.RpcLocalIid++;
        GlinkCmd(GLINK_CMD_INTENT_REQ_ACK, DADA_RPC_CID, granted);
        return TRUE;
    }
    if (cmd == GLINK_CMD_TX_DATA || cmd == GLINK_CMD_TX_DATA_CONT) {
        if (cmd == GLINK_CMD_TX_DATA && !frame[1] && frame[0] >= 12u && frame[0] <= 64u) {
            UCHAR resp[64];
            FifoRead(tail + 16, resp, frame[0]);
            ULONGLONG context = 0;
            LONG result = 0;
            RtlCopyMemory(&context, resp, 8);
            RtlCopyMemory(&result, resp + 8, 4);
            if ((context & 0xffffffffULL) == 0xABCDABCDu) return TRUE;

            WDFREQUEST done_req = NULL;
            ULONG done_bytes = 0;
            BOOLEAN mark_audio_heap_done = FALSE;
            WdfWaitLockAcquire(gBus.Lock, NULL);
            for (ULONG i = 0; i < RTL_NUMBER_OF(gBus.Calls); i++) {
                RPC_CALL *c = &gBus.Calls[i];
                if (c->Release && (c->Release >> 8) == (context >> 8)) {
                    c->Release = 0;
                    c->File = NULL;
                    continue;
                }
                if (!c->Sent || (c->Message.Context >> 8) != (context >> 8)) continue;
                c->Sent = FALSE;
                if (c->IsAudioHeapInit && result == 0) mark_audio_heap_done = TRUE;
                c->IsAudioHeapInit = FALSE;
                gBus.RpcResponses++;
                gBus.RpcLastResult = result;
                InterlockedExchange64(&gBus.RpcFastUntil, (LONG64)(KeQueryInterruptTime() + 1000000ULL));
                KeMemoryBarrier();
                if (c->Request != NULL) {
                    NTSTATUS unmark = WdfRequestUnmarkCancelable(c->Request);
                    if (unmark != STATUS_CANCELLED) {
                        done_req = c->Request;
                        c->Request = NULL;
                        DADA_RPC_PACKET *out_pkt = NULL;
                        size_t out_cap = 0;
                        if (NT_SUCCESS(WdfRequestRetrieveOutputBuffer(done_req, FIELD_OFFSET(DADA_RPC_PACKET, Data), (PVOID *)&out_pkt, &out_cap))) {
                            out_pkt->Result = result;
                            done_bytes = FIELD_OFFSET(DADA_RPC_PACKET, Data);
                            for (ULONG a = c->InCount; a < c->ArgCount; a++) {
                                if (c->ArgOff[a] <= out_cap && c->ArgLen[a] <= out_cap - c->ArgOff[a]) {
                                    RtlCopyMemory((PUCHAR)out_pkt + c->ArgOff[a], c->Data + c->Offset[a], c->ArgLen[a]);
                                    done_bytes = max(done_bytes, c->ArgOff[a] + c->ArgLen[a]);
                                }
                            }
                        }
                    }
                }
                c->State = 0;
            }
            WdfWaitLockRelease(gBus.Lock);
            if (mark_audio_heap_done) {
                DadaAdspMarkAudioHeapSent();
            }
            if (done_req != NULL) {
                WdfRequestCompleteWithInformation(done_req, STATUS_SUCCESS, done_bytes);
            }
        }
        return TRUE;
    }
    if (cmd == GLINK_CMD_CLOSE) {
        GlinkCmd(GLINK_CMD_CLOSE_ACK, p1, 0);
        gBus.RpcRcid = 0;
        gBus.RpcAcked = FALSE;
        gBus.RpcOpening = FALSE;
        gBus.RpcCount = 0;
        WDFREQUEST cancel_reqs[4] = { NULL, NULL, NULL, NULL };
        WdfWaitLockAcquire(gBus.Lock, NULL);
        for (ULONG i = 0; i < RTL_NUMBER_OF(gBus.Calls); i++) {
            RPC_CALL *c = &gBus.Calls[i];
            c->Sent = FALSE;
            c->Release = 0;
            if (c->Request != NULL && WdfRequestUnmarkCancelable(c->Request) != STATUS_CANCELLED) {
                cancel_reqs[i] = c->Request;
                c->Request = NULL;
            }
            c->State = 0;
        }
        WdfWaitLockRelease(gBus.Lock);
        for (ULONG i = 0; i < RTL_NUMBER_OF(cancel_reqs); i++) {
            if (cancel_reqs[i]) WdfRequestComplete(cancel_reqs[i], STATUS_DEVICE_NOT_CONNECTED);
        }
        return TRUE;
    }
    return FALSE;
}

static BOOLEAN EnsureSmemAndGlinkReady(VOID) {
    if (!gBus.Smem || !gBus.Mutex || !gBus.Ipcc) {
        gBus.LinkStatus = STATUS_INSUFFICIENT_RESOURCES;
        return FALSE;
    }
    if (!gBus.Partition) {
        ULONG toc = DADA_SMEM_SIZE - 0x1000u;
        if (Rd32(gBus.Smem, toc) != DADA_SMEM_TOC_MAGIC) {
            gBus.LinkStatus = STATUS_DEVICE_NOT_READY;
            return FALSE;
        }
        ULONG count = Rd32(gBus.Smem, toc + 8);
        for (ULONG i = 0; i < count && i < 64u; i++) {
            ULONG entry = toc + 32u + i * 48u;
            USHORT h0 = Rd16(gBus.Smem, entry + 12);
            USHORT h1 = Rd16(gBus.Smem, entry + 14);
            if ((h0 == 0 && h1 == 2) || (h0 == 2 && h1 == 0)) {
                gBus.Partition = Rd32(gBus.Smem, entry);
                gBus.PartitionSize = Rd32(gBus.Smem, entry + 4);
            }
        }
        if (!gBus.Partition || gBus.Partition + gBus.PartitionSize > DADA_SMEM_SIZE ||
            Rd32(gBus.Smem, gBus.Partition) != DADA_SMEM_PART_MAGIC) {
            gBus.Partition = 0;
            gBus.LinkStatus = STATUS_DEVICE_NOT_READY;
            return FALSE;
        }
    }
    if (!gBus.Smp2pOut) {
        gBus.Smp2pIn = SmemFind(DADA_SMP2P_IN_ITEM, &gBus.Smp2pInSize);
        gBus.Smp2pOut = SmemAlloc(DADA_SMP2P_OUT_ITEM, DADA_SMP2P_ITEM_SIZE);
        if (!gBus.Smp2pOut) {
            gBus.LinkStatus = STATUS_DEVICE_NOT_READY;
            return FALSE;
        }
        /* SM8750 ADSP SMP2P negotiates version 1 (matching upstream Linux drivers/soc/qcom/smp2p.c
         * and live ADSP_IN/MPSS_IN ver=1, feat=1). Publish BOTH standard outbound entries:
         *   entry[0] @ +20: "master-kernel" (state = 0)
         *   entry[1] @ +40: "sleepstate"    (bit 12 = PROC_AWAKE_ID: 0x1000 awake, 0x0000 asleep)
         * so ADSP qsh_process (sleepstate_see) cleanly pauses non-wakeup SEE threads on lock-screen
         * instead of hitting sns_watchdog.c:84 timeout during Windows DRIPS. */
        UCHAR ver = (gBus.Smp2pIn != NULL && READ_REGISTER_UCHAR(gBus.Smp2pIn + 4) != 0)
                    ? READ_REGISTER_UCHAR(gBus.Smp2pIn + 4) : 1u;
        if (ver > 1u) ver = 1u;
        if (Rd32(gBus.Smp2pOut, 0) != DADA_SMP2P_MAGIC ||
            (Rd32(gBus.Smp2pOut, 4) & 0xFFu) != ver ||
            Rd16(gBus.Smp2pOut, 14) < 2u) {
            for (ULONG i = 0; i < DADA_SMP2P_ITEM_SIZE; i += 4) Wr32(gBus.Smp2pOut, i, 0);
            Wr32(gBus.Smp2pOut, 0, DADA_SMP2P_MAGIC);
            Wr16(gBus.Smp2pOut, 8, 0);
            Wr16(gBus.Smp2pOut, 10, 2);
            Wr16(gBus.Smp2pOut, 12, 16);
            /* Entry 0 at offset 20: "master-kernel" */
            Wr32(gBus.Smp2pOut, 20, 0x7473616Du); /* "mast" */
            Wr32(gBus.Smp2pOut, 24, 0x6B2D7265u); /* "er-k" */
            Wr32(gBus.Smp2pOut, 28, 0x656E7265u); /* "erne" */
            Wr32(gBus.Smp2pOut, 32, 0x0000006Cu); /* "l\0\0\0" */
            Wr32(gBus.Smp2pOut, 36, 0u);
            /* Entry 1 at offset 40: "sleepstate" (bit 12 = PROC_AWAKE_ID) */
            ULONG awake_val = InterlockedCompareExchange(&gBus.DisplayPowerOn, 0, 0) ? 0x00001000u : 0u;
            Wr32(gBus.Smp2pOut, 40, 0x65656C73u); /* "slee" */
            Wr32(gBus.Smp2pOut, 44, 0x61747370u); /* "psta" */
            Wr32(gBus.Smp2pOut, 48, 0x00006574u); /* "te\0\0" */
            Wr32(gBus.Smp2pOut, 52, 0u);
            Wr32(gBus.Smp2pOut, 56, awake_val);
            gBus.Smp2pSleepSent = awake_val;
            InterlockedExchange(&gBus.Smp2pSleepDirty, 0);
            KeMemoryBarrier();
            Wr16(gBus.Smp2pOut, 14, 2);
            KeMemoryBarrier();
            Wr32(gBus.Smp2pOut, 4, (1u << 8) | ver);
            KeMemoryBarrier();
        }
        KickIpcc(DADA_IPCC_SIGNAL_SMP2P);
    } else if (InterlockedExchange(&gBus.Smp2pSleepDirty, 0) != 0) {
        ULONG awake_val = InterlockedCompareExchange(&gBus.DisplayPowerOn, 0, 0) ? 0x00001000u : 0u;
        if (awake_val != gBus.Smp2pSleepSent && Rd16(gBus.Smp2pOut, 14) >= 2u) {
            Wr32(gBus.Smp2pOut, 56, awake_val);
            KeMemoryBarrier();
            gBus.Smp2pSleepSent = awake_val;
            KickIpcc(DADA_IPCC_SIGNAL_SMP2P);
        }
    }
    if (!gBus.Desc || !gBus.TxFifo) {
        ULONG desc_len = 0;
        gBus.Desc = SmemFind(DADA_GLINK_DESC_ITEM, &desc_len);
        gBus.TxFifo = SmemFind(DADA_GLINK_TX_ITEM, &gBus.TxLength);
        if (!gBus.Desc || !gBus.TxFifo || gBus.TxLength < 32u) {
            gBus.Desc = NULL;
            gBus.TxFifo = NULL;
            gBus.LinkStatus = STATUS_DEVICE_NOT_READY;
            return FALSE;
        }
    }
    if (!gBus.VersionSent) {
        gBus.VersionSent = GlinkCmd(GLINK_CMD_VERSION, 1, GLINK_FEATURES);
    }
    if (!gBus.RxFifo) {
        gBus.RxFifo = SmemFind(DADA_GLINK_RX_ITEM, &gBus.RxLength);
        if (!gBus.RxFifo || gBus.RxLength < 32u) {
            gBus.RxFifo = NULL;
            gBus.LinkStatus = STATUS_DEVICE_NOT_READY;
            return FALSE;
        }
    }
    gBus.LinkStatus = gBus.VersionReady ? STATUS_SUCCESS : STATUS_PENDING;
    return TRUE;
}

static VOID PollGlinkOnce(VOID) {
    if (!EnsureSmemAndGlinkReady()) return;
    if (!gBus.Stopping && gBus.VersionReady) {
        RpcPoll();
        SeePoll();
        DadaAudioGlinkPoll(gBus.VersionReady, gBus.Stopping != 0, AudioGlinkSendCb, NULL);
        DadaPmicGlinkPoll(gBus.VersionReady, gBus.Stopping != 0, AudioGlinkSendCb, NULL);
    }
    for (ULONG msgs = 0; msgs < 128u; msgs++) {
        ULONG head = Rd32(gBus.Desc, 12);
        ULONG tail = Rd32(gBus.Desc, 8);
        if (head >= gBus.RxLength || tail >= gBus.RxLength) return;
        ULONG avail = (head < tail) ? (gBus.RxLength - tail + head) : (head - tail);
        if (avail < 8u) return;

        UCHAR msg[8];
        FifoRead(tail, msg, 8);
        USHORT cmd = *(const USHORT UNALIGNED *)(msg + 0);
        USHORT p1 = *(const USHORT UNALIGNED *)(msg + 2);
        ULONG p2 = *(const ULONG UNALIGNED *)(msg + 4);
        ULONG size = 8u;
        ULONG frame[2] = { 0, 0 };
        if (cmd == GLINK_CMD_OPEN) {
            size = 8u + (((p2 & 0xffffu) + 7u) & ~7u);
        } else if (cmd == GLINK_CMD_INTENT) {
            if (p2 > (gBus.RxLength - 8u) / 8u) return;
            size = 8u + p2 * 8u;
        } else if (cmd == GLINK_CMD_TX_DATA || cmd == GLINK_CMD_TX_DATA_CONT) {
            if (avail < 16u) return;
            FifoRead(tail + 8u, (UCHAR *)frame, sizeof(frame));
            if (frame[0] > gBus.RxLength - 16u) return;
            size = (16u + frame[0] + 7u) & ~7u;
        }
        if (avail < size) return;

        if (cmd == GLINK_CMD_OPEN) {
            ULONG idx = gBus.OpenLog.Count;
            gBus.OpenLog.TotalSeen++;
            if (idx < DADA_GLINK_OPEN_LOG_MAX) {
                ULONG nlen = p2 & 0xFFFFu;
                ULONG copylen = nlen < 31u ? nlen : 31u;
                RtlZeroMemory(&gBus.OpenLog.Entries[idx], sizeof(gBus.OpenLog.Entries[idx]));
                gBus.OpenLog.Entries[idx].Rcid = p1;
                gBus.OpenLog.Entries[idx].Len = nlen;
                if (copylen > 0) FifoRead(tail + 8u, (UCHAR *)gBus.OpenLog.Entries[idx].Name, copylen);
                gBus.OpenLog.Count = idx + 1u;
            }
        }

        ULONG cid = DadaAudioGlinkHandle(cmd, p1, p2, tail, frame, AudioGlinkFifoReadCb, AudioGlinkSendCb, NULL) ? DADA_AUDIO_CID
                  : RpcHandleGlink(cmd, p1, p2, tail, frame) ? DADA_RPC_CID
                  : SeeHandleGlink(cmd, p1, p2, tail, frame) ? DADA_SEE_CID
                  : DadaPmicGlinkHandle(cmd, p1, p2, tail, frame, AudioGlinkFifoReadCb, AudioGlinkSendCb, NULL) ? DADA_PMIC_CID
                  : 0u;
        if (cid) {
            Wr32(gBus.Desc, 8, (tail + size) % gBus.RxLength);
            if ((cmd == GLINK_CMD_TX_DATA || cmd == GLINK_CMD_TX_DATA_CONT) && !frame[1]) {
                GlinkCmd(GLINK_CMD_RX_DONE_REUSE, (USHORT)cid, p2);
            }
            continue;
        }

        if (cmd == GLINK_CMD_VERSION) {
            GlinkCmd(GLINK_CMD_VERSION_ACK, 1, GLINK_FEATURES & p2);
        } else if (cmd == GLINK_CMD_VERSION_ACK) {
            if (p1 == 1u && p2 == GLINK_FEATURES) {
                gBus.VersionReady = TRUE;
                gBus.LinkStatus = STATUS_SUCCESS;
            }
        } else if (cmd == GLINK_CMD_CLOSE) {
            GlinkCmd(GLINK_CMD_CLOSE_ACK, p1, 0);
        } else if (cmd == GLINK_CMD_READ_NOTIF) {
            Wr32(gBus.Desc, 8, (tail + size) % gBus.RxLength);
            KickIpcc(DADA_IPCC_SIGNAL_GLINK);
            continue;
        }
        Wr32(gBus.Desc, 8, (tail + size) % gBus.RxLength);
    }
}

static BOOLEAN IsRpcFastActive(VOID) {
    if (KeQueryInterruptTime() >= (ULONGLONG)InterlockedCompareExchange64(&gBus.RpcFastUntil, 0, 0)) return FALSE;
    for (ULONG i = 0; i < RTL_NUMBER_OF(gBus.Calls); i++) {
        if (gBus.Calls[i].State != 0) return TRUE;
    }
    return FALSE;
}

static VOID WorkerThread(PVOID context) {
    UNREFERENCED_PARAMETER(context);
    KPRIORITY base_prio = KeQueryPriorityThread(KeGetCurrentThread());
    BOOLEAN audio_boosted = FALSE;
    while (!InterlockedCompareExchange(&gBus.Stopping, 0, 0)) {
        ULONGLONG now = KeQueryInterruptTime();
        BOOLEAN audio_active = DadaAudioGlinkIsActive(now);
        if (audio_active != audio_boosted) {
            /* Elevate above dwm.exe (priority 13-15) while audio GPR is active so GLINK RX never starves. */
            KeSetPriorityThread(KeGetCurrentThread(), audio_active ? (LOW_REALTIME_PRIORITY + 6) : base_prio);
            audio_boosted = audio_active;
        }
        PollGlinkOnce();
        if (!gBus.VersionReady) {
            LARGE_INTEGER wait;
            wait.QuadPart = -2500000LL; /* 250 ms while waiting for ADSP SMEM/GLINK */
            KeWaitForSingleObject(&gBus.WakeEvent, Executive, KernelMode, FALSE, &wait);
            continue;
        }
        if (IsRpcFastActive() && !audio_active) {
            KeStallExecutionProcessor(50);
            continue;
        }
        now = KeQueryInterruptTime();
        audio_active = DadaAudioGlinkIsActive(now);
        if (audio_active != audio_boosted) {
            KeSetPriorityThread(KeGetCurrentThread(), audio_active ? (LOW_REALTIME_PRIORITY + 6) : base_prio);
            audio_boosted = audio_active;
        }
        BOOLEAN any_active = FALSE;
        for (ULONG i = 0; i < DadaSensorCount; i++) {
            if (SeeSensorActive(i, now)) { any_active = TRUE; break; }
        }
        LARGE_INTEGER wait;
        wait.QuadPart = (audio_active || DadaPmicGlinkIsActive(now)) ? -10000LL : (any_active ? -50000LL : -500000LL); /* 1 ms audio/pmic, 5 ms sensor, 50 ms idle */
        KeWaitForSingleObject(&gBus.WakeEvent, Executive, KernelMode, FALSE, &wait);
    }
    if (audio_boosted) {
        KeSetPriorityThread(KeGetCurrentThread(), base_prio);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID HandleRpcInvoke(WDFREQUEST request, size_t out_len, size_t in_len) {
    ULONG base = FIELD_OFFSET(DADA_RPC_PACKET, Data);
    if (in_len < base || out_len < base) {
        WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
        return;
    }
    DADA_RPC_PACKET *q = NULL;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(request, in_len, (PVOID *)&q, NULL);
    if (!NT_SUCCESS(status)) {
        WdfRequestComplete(request, status);
        return;
    }
    PVOID out_check = NULL;
    status = WdfRequestRetrieveOutputBuffer(request, out_len, &out_check, NULL);
    if (!NT_SUCCESS(status)) {
        WdfRequestComplete(request, status);
        return;
    }
    if (q->Count > 16u || q->Count != ((q->Scalar >> 16) & 255u) + ((q->Scalar >> 8) & 255u) || (q->Scalar & 255u)) {
        WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
        return;
    }
    ULONG in_cnt = (q->Scalar >> 16) & 255u;
    ULONG used = (40u * q->Count + 388u + 127u) & ~127u;
    for (ULONG i = 0; i < q->Count; i++) {
        SIZE_T limit = i < in_cnt ? in_len : out_len;
        DADA_RPC_ARGUMENT *a = &q->Arg[i];
        if (a->Offset < base || a->Offset > limit || a->Length > limit - a->Offset) {
            WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
            return;
        }
        used = (used + 127u) & ~127u;
        if (used >= DADA_RPC_MAX_DATA || a->Length > DADA_RPC_MAX_DATA - used) {
            WdfRequestComplete(request, STATUS_BUFFER_TOO_SMALL);
            return;
        }
        used += a->Length;
    }

    BOOLEAN is_create_static = (q->Handle == 1u && q->Scalar == 0x08030000u && q->Count == 3u &&
                                q->Arg[0].Length == 12u && q->Arg[2].Length == 16u);
    ULONGLONG audio_heap_phys = 0ULL, audio_heap_size = 0ULL;
    BOOLEAN audio_heap_sent = FALSE;
    if (is_create_static) {
        status = DadaAdspEnsureAudioRemoteHeap(&audio_heap_phys, &audio_heap_size, &audio_heap_sent);
        if (!NT_SUCCESS(status)) {
            WdfRequestComplete(request, status);
            return;
        }
    }

    WdfWaitLockAcquire(gBus.Lock, NULL);
    if (!gBus.Running || gBus.Stopping || !gBus.VersionReady) {
        WdfWaitLockRelease(gBus.Lock);
        WdfRequestComplete(request, STATUS_DEVICE_NOT_READY);
        return;
    }
    status = EnsureSmmuFastrpcConfigured();
    if (!NT_SUCCESS(status)) {
        WdfWaitLockRelease(gBus.Lock);
        WdfRequestComplete(request, status);
        return;
    }
    WDFFILEOBJECT file = WdfRequestGetFileObject(request);
    for (ULONG i = 0; i < RTL_NUMBER_OF(gBus.Calls); i++) {
        if (gBus.Calls[i].File == file && gBus.Calls[i].Release) {
            WdfWaitLockRelease(gBus.Lock);
            WdfRequestComplete(request, STATUS_DEVICE_BUSY);
            return;
        }
    }
    RPC_CALL *c = NULL;
    for (ULONG i = 0; i < RTL_NUMBER_OF(gBus.Calls); i++) {
        if (gBus.Calls[i].File == file && gBus.Calls[i].State == 0) {
            c = &gBus.Calls[i];
            break;
        }
    }
    if (!c) {
        for (ULONG i = 0; i < RTL_NUMBER_OF(gBus.Calls); i++) {
            if (!gBus.Calls[i].File && gBus.Calls[i].State == 0) {
                c = &gBus.Calls[i];
                break;
            }
        }
    }
    if (!c) {
        WdfWaitLockRelease(gBus.Lock);
        WdfRequestComplete(request, STATUS_DEVICE_BUSY);
        return;
    }
    ULONG need_size = (used + PAGE_SIZE + (PAGE_SIZE - 1u)) & ~(PAGE_SIZE - 1u);
    if (need_size < DADA_RPC_SIZE) need_size = DADA_RPC_SIZE;
    if (!c->Data || c->DataSize < need_size) {
        ULONG alloc_size = DADA_RPC_SIZE;
        while (alloc_size < need_size && alloc_size < DADA_RPC_MAX_SIZE) alloc_size <<= 1;
        if (alloc_size > DADA_RPC_MAX_SIZE) alloc_size = DADA_RPC_MAX_SIZE;
        PHYSICAL_ADDRESS low = { .QuadPart = 0 }, high = { .QuadPart = 0xffffffffULL }, boundary = { .QuadPart = 0 };
        PUCHAR new_buf = (PUCHAR)MmAllocateContiguousMemorySpecifyCache(alloc_size, low, high, boundary, MmNonCached);
        if (!new_buf) {
            WdfWaitLockRelease(gBus.Lock);
            WdfRequestComplete(request, STATUS_INSUFFICIENT_RESOURCES);
            return;
        }
        if (c->Data && c->DataSize) {
            MmFreeContiguousMemorySpecifyCache(c->Data, c->DataSize, MmNonCached);
        }
        c->Data = new_buf;
        c->DataSize = alloc_size;
        c->Physical = MmGetPhysicalAddress(c->Data);
    }

    RtlZeroMemory(c->Data, used);
    RPC_ARGUMENT *args = (RPC_ARGUMENT *)c->Data;
    RPC_BUFFER *bufs = (RPC_BUFFER *)(args + q->Count);
    RPC_PAGE *pages = (RPC_PAGE *)(bufs + q->Count);
    ULONG at = (40u * q->Count + 388u + 127u) & ~127u;
    for (ULONG i = 0; i < q->Count; i++) {
        at = (at + 127u) & ~127u;
        c->Offset[i] = at;
        c->ArgLen[i] = q->Arg[i].Length;
        c->ArgOff[i] = q->Arg[i].Offset;
        args[i].Pointer = (ULONGLONG)(ULONG_PTR)(c->Data + at);
        args[i].Length = q->Arg[i].Length;
        bufs[i].Count = q->Arg[i].Length ? 1u : 0u;
        bufs[i].Index = i;
        pages[i].Address = DadaFastrpcEncodePageAddr((ds_u64)c->Physical.QuadPart, at);
        pages[i].Size = (q->Arg[i].Length + (at & (PAGE_SIZE - 1u)) + PAGE_SIZE - 1u) & ~(PAGE_SIZE - 1u);
        if (i < in_cnt && q->Arg[i].Length) {
            RtlCopyMemory(c->Data + at, (const UCHAR *)q + q->Arg[i].Offset, q->Arg[i].Length);
        }
        at += q->Arg[i].Length;
    }

    c->IsAudioHeapInit = FALSE;
    if (is_create_static) {
        ULONG *inbuf_words = (ULONG *)(c->Data + c->Offset[0]);
        ULONGLONG *page_pair = (ULONGLONG *)(c->Data + c->Offset[2]);
        if (!audio_heap_sent && audio_heap_phys != 0ULL && audio_heap_size != 0ULL) {
            inbuf_words[2] = 1u; /* inbuf.pageslen = 1 */
            page_pair[0] = audio_heap_phys;
            page_pair[1] = audio_heap_size;
            c->IsAudioHeapInit = TRUE;
        } else {
            inbuf_words[2] = 0u; /* remote heap already sent this boot */
            page_pair[0] = 0ULL;
            page_pair[1] = 0ULL;
        }
    }

    ULONG req_pid = WdfRequestGetRequestorProcessId(request);
    UCHAR req_pd = is_create_static ? 1u : 2u; /* 1 = USER_PD (audiopd), 2 = SENSORS_PD (sensorspd) */
    /* Support multiple independent static PD sessions (e.g. sensorspd + audiopd) from one service
     * process by binding the client_id carried in arg[0] of INIT_ATTACH / INIT_CREATE_STATIC and
     * the PD type (USER_PD=1 vs SENSORS_PD=2) to each open WDFFILEOBJECT handle. */
    if (q->Handle == 1u && in_cnt >= 1u && q->Arg[0].Length >= sizeof(ULONG)) {
        ULONG init_pid = *(const ULONG UNALIGNED *)((const UCHAR *)q + q->Arg[0].Offset);
        if (init_pid != 0u) {
            req_pid = init_pid;
            ULONG slot = RTL_NUMBER_OF(gBus.RpcSessionFile);
            for (ULONG i = 0; i < RTL_NUMBER_OF(gBus.RpcSessionFile); i++) {
                if (gBus.RpcSessionFile[i] == file) { slot = i; break; }
                if (!gBus.RpcSessionFile[i] && slot == RTL_NUMBER_OF(gBus.RpcSessionFile)) slot = i;
            }
            if (slot < RTL_NUMBER_OF(gBus.RpcSessionFile)) {
                gBus.RpcSessionFile[slot] = file;
                gBus.RpcSessionPid[slot] = init_pid;
                gBus.RpcSessionPd[slot] = req_pd;
            }
        }
    } else {
        for (ULONG i = 0; i < RTL_NUMBER_OF(gBus.RpcSessionFile); i++) {
            if (gBus.RpcSessionFile[i] == file && gBus.RpcSessionPid[i] != 0u) {
                req_pid = gBus.RpcSessionPid[i];
                if (gBus.RpcSessionPd[i] != 0u) req_pd = gBus.RpcSessionPd[i];
                break;
            }
        }
    }
    c->ArgCount = q->Count;
    c->InCount = in_cnt;
    c->File = file;
    c->Pid = req_pid;
    c->Pd = req_pd;
    c->Message = (RPC_MESSAGE){
        q->Handle == 1u ? 0u : req_pid,
        HandleToUlong(PsGetCurrentThreadId()),
        (++gBus.RpcSequence << 16) | ((ULONGLONG)(c - gBus.Calls + 1) << 8) | (ULONGLONG)req_pd,
        q->Handle,
        q->Scalar,
        DadaFastrpcEncodePageAddr((ds_u64)c->Physical.QuadPart, 0),
        (used + PAGE_SIZE - 1u) & ~(PAGE_SIZE - 1u)
    };
    c->Result = 0;
    c->Sent = FALSE;
    c->Request = request;
    status = WdfRequestMarkCancelableEx(request, RpcEvtRequestCancel);
    if (!NT_SUCCESS(status)) {
        c->Request = NULL;
        c->State = 0;
        WdfWaitLockRelease(gBus.Lock);
        WdfRequestComplete(request, status);
        return;
    }
    c->State = 1;
    gBus.RpcInvokes++;
    InterlockedExchange64(&gBus.RpcFastUntil, (LONG64)(KeQueryInterruptTime() + 1000000ULL));
    WdfWaitLockRelease(gBus.Lock);
    KeSetEvent(&gBus.WakeEvent, IO_NO_INCREMENT, FALSE);
}

VOID DadaTransportFileCleanup(WDFFILEOBJECT file_object) {
    if (!gBus.Initialized) return;
    WDFREQUEST cancel_reqs[4] = { NULL, NULL, NULL, NULL };
    WdfWaitLockAcquire(gBus.Lock, NULL);
    for (ULONG i = 0; i < RTL_NUMBER_OF(gBus.RpcSessionFile); i++) {
        if (gBus.RpcSessionFile[i] == file_object) {
            gBus.RpcSessionFile[i] = NULL;
            gBus.RpcSessionPid[i] = 0u;
            gBus.RpcSessionPd[i] = 0u;
        }
    }
    BOOLEAN release_queued = FALSE;
    for (ULONG i = 0; i < RTL_NUMBER_OF(gBus.Calls); i++) {
        RPC_CALL *c = &gBus.Calls[i];
        if (c->File == file_object) {
            if (c->Request != NULL && WdfRequestUnmarkCancelable(c->Request) != STATUS_CANCELLED) {
                cancel_reqs[i] = c->Request;
                c->Request = NULL;
                if (!c->Sent) c->State = 0;
            }
            if (!release_queued) {
                RpcQueueReleaseLocked(c);
                release_queued = TRUE;
            } else {
                c->File = NULL;
            }
        }
    }
    WdfWaitLockRelease(gBus.Lock);
    for (ULONG i = 0; i < RTL_NUMBER_OF(cancel_reqs); i++) {
        if (cancel_reqs[i]) WdfRequestComplete(cancel_reqs[i], STATUS_CANCELLED);
    }
    if (gBus.Running) KeSetEvent(&gBus.WakeEvent, IO_NO_INCREMENT, FALSE);
}

VOID DadaSensorsFillSnapshot(DADA_SENSORS_SNAPSHOT *snap, ULONG hid_active_mask) {
    RtlZeroMemory(snap, sizeof(*snap));
    snap->Size = sizeof(*snap);
    snap->Version = DADA_SENSORS_SNAPSHOT_VERSION;
    snap->LinkStatus = (ds_i32)gBus.LinkStatus;
    snap->SmmuStatus = (ds_i32)gBus.SmmuStatus;
    snap->SmmuRouteReason = gBus.SmmuRouteReason;
    snap->SmmuSlot0 = gBus.SmmuSlot[0];
    snap->SmmuSlot1 = gBus.SmmuSlot[1];
    snap->SmmuSmr0 = gBus.SmmuSmr[0];
    snap->SmmuSmr1 = gBus.SmmuSmr[1];
    snap->SmmuS2cr = gBus.SmmuS2cr;
    snap->SmemPartition = gBus.Partition;
    snap->SmemPartitionSize = gBus.PartitionSize;
    snap->GlinkTxLength = gBus.TxLength;
    snap->GlinkRxLength = gBus.RxLength;
    snap->GlinkVersionReady = gBus.VersionReady;
    snap->RpcOpening = gBus.RpcOpening;
    snap->RpcAcked = gBus.RpcAcked;
    snap->RpcRcid = gBus.RpcRcid;
    snap->RpcRemoteIntents = gBus.RpcCount;
    snap->RpcInvokes = gBus.RpcInvokes;
    snap->RpcResponses = gBus.RpcResponses;
    snap->RpcLastResult = gBus.RpcLastResult;
    snap->SeeOpening = gBus.SeeOpening;
    snap->SeeAcked = gBus.SeeAcked;
    snap->SeeRcid = gBus.SeeRcid;
    snap->SeeRemoteIntents = gBus.SeeCount;
    snap->SeeOwnNode = gBus.SeeOwnNode;
    snap->SeeServiceNode = gBus.SeeNode;
    snap->SeeServicePort = gBus.SeePort;
    snap->SeePacketsRx = gBus.SeePacketsRx;
    snap->HidActiveMask = hid_active_mask;
    snap->AxisSignMask = gBus.AxisSignMask;

    for (ULONG k = 0; k < DadaSensorCount; k++) {
        DADA_SENSOR_SAMPLE sample = ReadSlot(&gBus.Samples[k]);
        DADA_SENSOR_DIAG_ENTRY *e = &snap->Sensors[k];
        e->Events = (ULONG)InterlockedCompareExchange(&gBus.Samples[k].Events, 0, 0);
        e->LastStatus = sample.Status;
        e->Accuracy = sample.Accuracy;
        e->LastTime = sample.Time;
        RtlCopyMemory(e->Micro, sample.Micro, sizeof(e->Micro));
    }
    for (ULONG i = 0; i < RTL_NUMBER_OF(kSensorSpecs); i++) {
        ULONG k = kSensorSpecs[i].SampleKind;
        if (k >= DadaSensorCount) continue;
        snap->Sensors[k].SuidLow = gBus.Sensors[i].Suid[0];
        snap->Sensors[k].SuidHigh = gBus.Sensors[i].Suid[1];
        snap->Sensors[k].Stage = gBus.Sensors[i].Stage;
        snap->Sensors[k].Rate = gBus.Sensors[i].Rate;
        if (i == 1u) {
            snap->Sensors[DadaAccel].SuidLow = gBus.Sensors[i].Suid[0];
            snap->Sensors[DadaAccel].SuidHigh = gBus.Sensors[i].Suid[1];
            snap->Sensors[DadaAccel].Stage = gBus.Sensors[i].Stage;
            snap->Sensors[DadaAccel].Rate = gBus.Sensors[i].Rate;
        } else if (i == 4u) {
            snap->Sensors[DadaLinearAccel].SuidLow = gBus.Sensors[i].Suid[0];
            snap->Sensors[DadaLinearAccel].SuidHigh = gBus.Sensors[i].Suid[1];
            snap->Sensors[DadaLinearAccel].Stage = gBus.Sensors[i].Stage;
            snap->Sensors[DadaLinearAccel].Rate = gBus.Sensors[i].Rate;
        }
    }
}

static VOID DadaTransportControlIoBody(WDFQUEUE queue, WDFREQUEST request, size_t out_len, size_t in_len, ULONG code) {
    UNREFERENCED_PARAMETER(queue);
    if (code == DADA_RPC_INVOKE) {
        HandleRpcInvoke(request, out_len, in_len);
        return;
    }
    if (code == DADA_SENSOR_READ) {
        ULONG *kind = NULL;
        DADA_SENSOR_SAMPLE *out = NULL;
        NTSTATUS status = WdfRequestRetrieveInputBuffer(request, sizeof(*kind), (PVOID *)&kind, NULL);
        if (NT_SUCCESS(status)) status = WdfRequestRetrieveOutputBuffer(request, sizeof(*out), (PVOID *)&out, NULL);
        if (NT_SUCCESS(status)) status = DadaSensorReadSample(*kind, out);
        WdfRequestCompleteWithInformation(request, status, NT_SUCCESS(status) ? sizeof(*out) : 0);
        return;
    }
    if (code == DADA_SENSORS_SNAPSHOT_IOCTL) {
        if (in_len != 0) {
            WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
            return;
        }
        DADA_SENSORS_SNAPSHOT *snap = NULL;
        NTSTATUS status = WdfRequestRetrieveOutputBuffer(request, sizeof(*snap), (PVOID *)&snap, NULL);
        if (NT_SUCCESS(status)) {
            /* Attempt non-blocking SMMU status refresh if not yet configured so collector can inspect it. */
            if (!gBus.SmmuReady && gBus.VersionReady) (VOID)EnsureSmmuFastrpcConfigured();
            DadaSensorsFillSnapshot(snap, 0);
        }
        WdfRequestCompleteWithInformation(request, status, NT_SUCCESS(status) ? sizeof(*snap) : 0);
        return;
    }
    if (code == DADA_SENSORS_BOOT_ADSP_IOCTL) {
        if (in_len != 0) {
            WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
            return;
        }
        DADA_ADSP_BOOT_REPLY *reply = NULL;
        NTSTATUS status = WdfRequestRetrieveOutputBuffer(request, sizeof(*reply), (PVOID *)&reply, NULL);
        if (NT_SUCCESS(status)) {
            (VOID)DadaAdspBootFromWindows(reply);
            WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, sizeof(*reply));
            return;
        }
        WdfRequestComplete(request, status);
        return;
    }
    if (code == DADA_SENSORS_SET_ALS_CAL_IOCTL) {
        if (out_len != 0) {
            WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
            return;
        }
        const DADA_ALS_CAL_DATA *in_cal = NULL;
        NTSTATUS status = WdfRequestRetrieveInputBuffer(request, sizeof(*in_cal), (PVOID *)&in_cal, NULL);
        if (NT_SUCCESS(status)) {
            if (!DadaAlsValidateCal(in_cal)) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                WdfWaitLockAcquire(gBus.AlsLock, NULL);
                RtlCopyMemory(&gBus.AlsCal, in_cal, sizeof(gBus.AlsCal));
                gBus.AlsCalLoaded = TRUE;
                gBus.AlsFilter.Initialized = 0;
                WdfWaitLockRelease(gBus.AlsLock);
            }
        }
        WdfRequestCompleteWithInformation(request, status, 0);
        return;
    }
    if (code == DADA_SENSORS_SET_DISPLAY_STATE_IOCTL) {
        if (out_len != 0) {
            WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
            return;
        }
        const DADA_DISPLAY_STATE *st_in = NULL;
        NTSTATUS status = WdfRequestRetrieveInputBuffer(request, sizeof(*st_in), (PVOID *)&st_in, NULL);
        if (NT_SUCCESS(status)) {
            if (st_in->Size != sizeof(*st_in) || st_in->BrightnessPercent > 100u || st_in->Dbv > 4095u) {
                status = STATUS_INVALID_PARAMETER;
            } else {
                InterlockedExchange(&gBus.BrightnessPct, (LONG)st_in->BrightnessPercent);
                ds_u32 dbv = st_in->Dbv ? st_in->Dbv : DadaAlsBrightnessToDbv(st_in->BrightnessPercent, 1u);
                InterlockedExchange(&gBus.CurrentDbv, (LONG)dbv);
                if (st_in->DisplayOn <= 1u && gBus.PowerHandle == NULL) {
                    InterlockedExchange(&gBus.DisplayPowerOn, (LONG)st_in->DisplayOn);
                }
            }
        }
        WdfRequestCompleteWithInformation(request, status, 0);
        return;
    }
    if (code == DADA_SENSORS_ALS_DIAG_IOCTL) {
        if (in_len != 0) {
            WdfRequestComplete(request, STATUS_INVALID_PARAMETER);
            return;
        }
        DADA_ALS_DIAG *out_diag = NULL;
        NTSTATUS status = WdfRequestRetrieveOutputBuffer(request, sizeof(*out_diag), (PVOID *)&out_diag, NULL);
        if (NT_SUCCESS(status)) {
            WdfWaitLockAcquire(gBus.AlsLock, NULL);
            ds_u32 disp_on = (ds_u32)InterlockedCompareExchange(&gBus.DisplayPowerOn, 0, 0);
            gBus.AlsDiag.Size = sizeof(DADA_ALS_DIAG);
            gBus.AlsDiag.CalLoaded = gBus.AlsCalLoaded ? 1u : 0u;
            gBus.AlsDiag.KnotCount = gBus.AlsCal.KnotCount;
            gBus.AlsDiag.StreamingMode = gBus.AlsStreaming ? 1u : 0u;
            gBus.AlsDiag.DisplayOn = disp_on;
            gBus.AlsDiag.BrightnessPercent = (ds_u32)InterlockedCompareExchange(&gBus.BrightnessPct, 0, 0);
            gBus.AlsDiag.Dbv = disp_on ? (ds_u32)InterlockedCompareExchange(&gBus.CurrentDbv, 0, 0) : 0u;
            gBus.AlsDiag.CenterX = gBus.AlsCal.CenterX;
            gBus.AlsDiag.CenterY = gBus.AlsCal.CenterY;
            RtlCopyMemory(out_diag, &gBus.AlsDiag, sizeof(*out_diag));
            WdfWaitLockRelease(gBus.AlsLock);
        }
        WdfRequestCompleteWithInformation(request, status, NT_SUCCESS(status) ? sizeof(*out_diag) : 0);
        return;
    }
    if (code == DADA_GLINK_OPENS_IOCTL) {
        DADA_GLINK_OPEN_LOG *out_log = NULL;
        NTSTATUS status = WdfRequestRetrieveOutputBuffer(request, sizeof(*out_log), (PVOID *)&out_log, NULL);
        if (NT_SUCCESS(status)) {
            RtlCopyMemory(out_log, &gBus.OpenLog, sizeof(*out_log));
        }
        WdfRequestCompleteWithInformation(request, status, NT_SUCCESS(status) ? sizeof(*out_log) : 0);
        return;
    }
    if (DadaAudioGlinkHandleIoctl(request, out_len, in_len, code, gBus.VersionReady, AudioGlinkSendCb, NULL)) {
        return;
    }
    if (DadaPmicGlinkHandleIoctl(request, out_len, in_len, code, gBus.VersionReady, AudioGlinkSendCb, NULL)) {
        return;
    }
    WdfRequestComplete(request, STATUS_INVALID_DEVICE_REQUEST);
}

VOID DadaTransportControlIo(WDFQUEUE queue, WDFREQUEST request, size_t out_len, size_t in_len, ULONG code) {
    if (!gBus.Initialized || InterlockedCompareExchange(&gBus.Stopping, 0, 0) != 0) {
        WdfRequestComplete(request, STATUS_DEVICE_NOT_READY);
        return;
    }
    InterlockedIncrement(&gBus.ActiveIo);
    KeClearEvent(&gBus.IoDrainedEvent);
    if (InterlockedCompareExchange(&gBus.Stopping, 0, 0) != 0) {
        if (InterlockedDecrement(&gBus.ActiveIo) == 0) {
            KeSetEvent(&gBus.IoDrainedEvent, IO_NO_INCREMENT, FALSE);
        }
        WdfRequestComplete(request, STATUS_DEVICE_NOT_READY);
        return;
    }
    DadaTransportControlIoBody(queue, request, out_len, in_len, code);
    if (InterlockedDecrement(&gBus.ActiveIo) == 0 &&
        InterlockedCompareExchange(&gBus.Stopping, 0, 0) != 0) {
        KeSetEvent(&gBus.IoDrainedEvent, IO_NO_INCREMENT, FALSE);
    }
}

BOOLEAN DadaTransportIsStopping(VOID) {
    return (!gBus.Initialized || InterlockedCompareExchange(&gBus.Stopping, 0, 0) != 0) ? TRUE : FALSE;
}

ULONG DadaTransportReadAdspSmp2pBits(VOID) {
    PUCHAR smp2p = gBus.Smp2pIn;
    ULONG sz = gBus.Smp2pInSize;
    if (!smp2p && gBus.Smem && gBus.Partition) {
        smp2p = SmemFind(DADA_SMP2P_IN_ITEM, &sz);
    }
    if (!smp2p || sz < 20u || Rd32(smp2p, 0) != DADA_SMP2P_MAGIC) return 0u;
    USHORT valid_entries = Rd16(smp2p, 14u);
    if (valid_entries > 16u) valid_entries = 16u;
    for (USHORT i = 0; i < valid_entries; i++) {
        ULONG off = 20u + (ULONG)i * 20u;
        if (off + 20u > sz) break;
        CHAR name[17];
        for (ULONG c = 0; c < 16u; c += 4u) {
            ULONG w = Rd32(smp2p, off + c);
            RtlCopyMemory(name + c, &w, 4u);
        }
        name[16] = 0;
        if (RtlEqualMemory(name, "slave-kernel", 13u)) {
            return Rd32(smp2p, off + 16u);
        }
    }
    return 0u;
}

BOOLEAN DadaTransportIsAdspReady(VOID) {
    return gBus.VersionReady ? TRUE : FALSE;
}

BOOLEAN DadaTransportIsDisplayOn(VOID) {
    return InterlockedCompareExchange(&gBus.DisplayPowerOn, 0, 0) != 0 ? TRUE : FALSE;
}

BOOLEAN DadaTransportIsAdspAlive(VOID) {
    if (gBus.VersionReady || gBus.RxFifo != NULL) return TRUE;
    if (gBus.Smem && gBus.Partition) {
        ULONG rx_len = 0;
        if (SmemFind(DADA_GLINK_RX_ITEM, &rx_len) != NULL && rx_len >= 32u) return TRUE;
    }
    return FALSE;
}

VOID DadaTransportWake(VOID) {
    if (gBus.Running) {
        KPRIORITY boost = DadaAudioGlinkIsActive(KeQueryInterruptTime()) ? IO_SOUND_INCREMENT : IO_NO_INCREMENT;
        KeSetEvent(&gBus.WakeEvent, boost, FALSE);
    }
}

NTSTATUS DadaTransportStart(WDFDEVICE filter_device, ULONG axis_sign_mask) {
    gBus.FilterDevice = filter_device;
    if (!gBus.Initialized) {
        NTSTATUS status = WdfWaitLockCreate(WDF_NO_OBJECT_ATTRIBUTES, &gBus.Lock);
        if (!NT_SUCCESS(status)) return status;
        status = WdfWaitLockCreate(WDF_NO_OBJECT_ATTRIBUTES, &gBus.AlsLock);
        if (!NT_SUCCESS(status)) return status;
        KeInitializeSpinLock(&gBus.TxLock);
        KeInitializeEvent(&gBus.IoDrainedEvent, NotificationEvent, TRUE);
        KeInitializeEvent(&gBus.WakeEvent, SynchronizationEvent, FALSE);
        DadaAlsInitDefaultCal(&gBus.AlsCal);
        gBus.DisplayPowerOn = 1;
        gBus.BrightnessPct = 25;
        gBus.CurrentDbv = (LONG)DadaAlsBrightnessToDbv(25u, 1u);
        DadaAudioGlinkInit();
        DadaPmicGlinkInit();
        gBus.SmmuSlot[0] = gBus.SmmuSlot[1] = MAXULONG;
        gBus.SmmuStatus = STATUS_DEVICE_NOT_READY;
        gBus.LinkStatus = STATUS_DEVICE_NOT_READY;
        SeeResetAll(STATUS_DEVICE_NOT_READY);
        gBus.Initialized = TRUE;
    }
    if (gBus.Running) return STATUS_SUCCESS;

    gBus.AxisSignMask = axis_sign_mask & 7u;
    gBus.Stopping = 0;
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = DADA_SMEM_PHYS;
    gBus.Smem = (PUCHAR)MmMapIoSpaceEx(pa, DADA_SMEM_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = DADA_TCSR_MUTEX_PHYS;
    gBus.Mutex = (PUCHAR)MmMapIoSpaceEx(pa, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = DADA_IPCC_PHYS;
    gBus.Ipcc = (PUCHAR)MmMapIoSpaceEx(pa, PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    if (!gBus.Smem || !gBus.Mutex || !gBus.Ipcc) {
        DadaTransportStop();
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    pa.QuadPart = DADA_FB_PHYS;
    gBus.FramebufferTop = (PUCHAR)MmMapIoSpaceEx(pa, DADA_FB_MAP_SIZE, PAGE_READONLY | PAGE_WRITECOMBINE);
    if (gBus.PowerHandle == NULL) {
        (VOID)PoRegisterPowerSettingCallback(
            NULL, &kConsoleDisplayStateGuid, DisplayPowerCallback, NULL, &gBus.PowerHandle);
    }

    HANDLE thread_handle = NULL;
    NTSTATUS status = PsCreateSystemThread(&thread_handle, THREAD_ALL_ACCESS, NULL, NULL, NULL, WorkerThread, NULL);
    if (!NT_SUCCESS(status)) {
        DadaTransportStop();
        return status;
    }
    ObReferenceObjectByHandle(thread_handle, THREAD_ALL_ACCESS, *PsThreadType, KernelMode, (PVOID *)&gBus.Thread, NULL);
    ZwClose(thread_handle);
    gBus.Running = TRUE;
    return STATUS_SUCCESS;
}

VOID DadaTransportStop(VOID) {
    InterlockedExchange(&gBus.Stopping, 1);
    DadaPmicGlinkWakeWaiters();
    DadaAudioGlinkWakeWaiters();

    if (gBus.PowerHandle != NULL) {
        (VOID)PoUnregisterPowerSettingCallback(gBus.PowerHandle);
        gBus.PowerHandle = NULL;
    }
    if (gBus.Thread != NULL) {
        KeSetEvent(&gBus.WakeEvent, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(gBus.Thread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(gBus.Thread);
        gBus.Thread = NULL;
    }
    gBus.Running = FALSE;

    if (gBus.Initialized) {
        /* Drain all in-flight \Device\DadaSensorsRpc control IOCTLs before unmapping SMEM/IPCC. */
        for (ULONG wait_round = 0; wait_round < 40u; wait_round++) {
            if (InterlockedCompareExchange(&gBus.ActiveIo, 0, 0) <= 0) break;
            DadaPmicGlinkWakeWaiters();
            DadaAudioGlinkWakeWaiters();
            LARGE_INTEGER step;
            step.QuadPart = -500000LL; /* 50 ms */
            (VOID)KeWaitForSingleObject(&gBus.IoDrainedEvent, Executive, KernelMode, FALSE, &step);
        }

        WDFREQUEST cancel_reqs[4] = { NULL, NULL, NULL, NULL };
        WdfWaitLockAcquire(gBus.Lock, NULL);
        for (ULONG i = 0; i < RTL_NUMBER_OF(gBus.RpcSessionFile); i++) {
            gBus.RpcSessionFile[i] = NULL;
            gBus.RpcSessionPid[i] = 0u;
            gBus.RpcSessionPd[i] = 0u;
        }
        for (ULONG i = 0; i < RTL_NUMBER_OF(gBus.Calls); i++) {
            RPC_CALL *c = &gBus.Calls[i];
            if (c->Request != NULL && WdfRequestUnmarkCancelable(c->Request) != STATUS_CANCELLED) {
                cancel_reqs[i] = c->Request;
                c->Request = NULL;
            }
            if (!c->Sent && c->Data != NULL) {
                MmFreeContiguousMemorySpecifyCache(c->Data, c->DataSize ? c->DataSize : DADA_RPC_SIZE, MmNonCached);
                c->Data = NULL;
                c->DataSize = 0;
            }
            c->State = 0;
            c->File = NULL;
            c->Release = 0;
        }
        WdfWaitLockRelease(gBus.Lock);
        for (ULONG i = 0; i < RTL_NUMBER_OF(cancel_reqs); i++) {
            if (cancel_reqs[i]) WdfRequestComplete(cancel_reqs[i], STATUS_DEVICE_NOT_CONNECTED);
        }
    }

    if (gBus.VersionReady) {
        if (gBus.RpcAcked) GlinkCmd(GLINK_CMD_CLOSE, DADA_RPC_CID, 0);
        if (gBus.SeeAcked) GlinkCmd(GLINK_CMD_CLOSE, DADA_SEE_CID, 0);
    }
    DadaAudioGlinkOnStop(gBus.VersionReady, AudioGlinkSendCb, NULL);
    DadaPmicGlinkOnStop(gBus.VersionReady, AudioGlinkSendCb, NULL);
    if (gBus.VersionReady) {
        SleepMs(5);
    }
    gBus.VersionSent = FALSE;
    gBus.VersionReady = FALSE;
    gBus.RpcOpening = gBus.RpcAcked = gBus.RpcRequested = FALSE;
    gBus.RpcRcid = gBus.RpcCount = 0;
    gBus.SeeOpening = gBus.SeeAcked = gBus.SeeRequested = FALSE;
    gBus.SeeRcid = gBus.SeeCount = gBus.SeeNode = gBus.SeePort = 0;
    gBus.Partition = gBus.PartitionSize = 0;
    {
        KIRQL irql;
        KeAcquireSpinLock(&gBus.TxLock, &irql);
        gBus.Smp2pIn = gBus.Smp2pOut = gBus.Desc = gBus.TxFifo = gBus.RxFifo = NULL;
        gBus.TxLength = gBus.RxLength = 0;
        KeReleaseSpinLock(&gBus.TxLock, irql);
    }
    SeeResetAll(STATUS_DEVICE_NOT_CONNECTED);

    if (gBus.FramebufferTop) { MmUnmapIoSpace(gBus.FramebufferTop, DADA_FB_MAP_SIZE); gBus.FramebufferTop = NULL; }
    if (gBus.Ipcc) { MmUnmapIoSpace(gBus.Ipcc, PAGE_SIZE); gBus.Ipcc = NULL; }
    if (gBus.Mutex) { MmUnmapIoSpace(gBus.Mutex, PAGE_SIZE); gBus.Mutex = NULL; }
    if (gBus.Smem) { MmUnmapIoSpace(gBus.Smem, DADA_SMEM_SIZE); gBus.Smem = NULL; }
    gBus.FilterDevice = NULL;
}

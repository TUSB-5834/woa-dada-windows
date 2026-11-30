/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <portcls.h>
#include <ksmedia.h>
#include <wdmguid.h>
#ifndef BOOL
typedef int BOOL;
#endif
#ifndef DWORD
typedef unsigned long DWORD;
#endif
#include <bthhfpddi.h>
#include "dada_audio_km.h"

#define HFP_SAMPLE_RATE      8000u
#define HFP_CHANNELS         1u
#define HFP_BITS             16u
#define HFP_FRAME_BYTES      2u
#define HFP_PERIOD_BYTES     80u   /* 5 ms @ 8 kHz mono 16-bit */
#define HFP_MAX_SLOTS        2u
#define HFP_PENDING_MAX      8u

static const GUID kGuidBthHfpBypass = {
    0xbe446647, 0xf655, 0x4919, { 0x8b, 0xd0, 0x12, 0x5b, 0xa5, 0xd4, 0xce, 0x65 }
};
static const GUID kGuidIfArrival = {
    0xcb3a4004, 0x46f0, 0x11d0, { 0xb0, 0x8f, 0x00, 0x60, 0x97, 0x13, 0x05, 0x3f }
};
static const GUID kGuidIfRemoval = {
    0xcb3a4005, 0x46f0, 0x11d0, { 0xb0, 0x8f, 0x00, 0x60, 0x97, 0x13, 0x05, 0x3f }
};
static const DEVPROPKEY kDevPkeyFriendlyName = {
    { 0x026e516e, 0xb814, 0x414b, { 0x83, 0xcd, 0x85, 0x6d, 0x6f, 0xef, 0x48, 0x22 } }, 2
};

static NTSTATUS HfpQueryInterface(PUNKNOWN obj, REFIID req, REFIID t1, REFIID t2, PVOID *out) {
    *out = nullptr;
    if (!IsEqualGUIDAligned(req, IID_IUnknown) &&
        !IsEqualGUIDAligned(req, t1) &&
        !IsEqualGUIDAligned(req, t2)) {
        return STATUS_NOINTERFACE;
    }
    *out = obj;
    obj->AddRef();
    return STATUS_SUCCESS;
}

/* ============================================================================
 * APC-free synchronous IOCTL helper (uses IoAllocateIrp + CompletionRoutine).
 * Safe at PASSIVE_LEVEL with KMUTEX; never depends on Special Kernel APCs.
 * ============================================================================ */

struct HfpSyncCtx {
    KEVENT Done;
    IO_STATUS_BLOCK Iosb;
};

static NTSTATUS HfpSyncCompletion(PDEVICE_OBJECT dev, PIRP irp, PVOID ctx_void) {
    UNREFERENCED_PARAMETER(dev);
    auto *ctx = static_cast<HfpSyncCtx *>(ctx_void);
    ctx->Iosb = irp->IoStatus;
    KeSetEvent(&ctx->Done, IO_NO_INCREMENT, FALSE);
    return STATUS_MORE_PROCESSING_REQUIRED;
}

static NTSTATUS SendIoctlSync(
    PDEVICE_OBJECT dev,
    PFILE_OBJECT file,
    ULONG code,
    PVOID in_buf,
    ULONG in_len,
    PVOID out_buf,
    ULONG out_len,
    ULONG timeout_ms,
    PULONG_PTR out_info
) {
    if (!dev || !file) return STATUS_INVALID_DEVICE_STATE;
    ULONG method = code & 3u;
    PVOID sys_buf = nullptr;
    ULONG sys_len = 0u;
    if (method == METHOD_BUFFERED) {
        sys_len = in_len > out_len ? in_len : out_len;
        if (sys_len > 0u) {
            sys_buf = ExAllocatePool2(POOL_FLAG_NON_PAGED, sys_len, DADA_AUDIO_TAG);
            if (!sys_buf) return STATUS_INSUFFICIENT_RESOURCES;
            if (in_buf && in_len > 0u) RtlCopyMemory(sys_buf, in_buf, in_len);
        }
    }

    PIRP irp = IoAllocateIrp(dev->StackSize, FALSE);
    if (!irp) {
        if (sys_buf) ExFreePoolWithTag(sys_buf, DADA_AUDIO_TAG);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    HfpSyncCtx ctx;
    KeInitializeEvent(&ctx.Done, NotificationEvent, FALSE);
    RtlZeroMemory(&ctx.Iosb, sizeof(ctx.Iosb));

    irp->RequestorMode = KernelMode;
    irp->Flags = 0;
    irp->AssociatedIrp.SystemBuffer = (method == METHOD_BUFFERED) ? sys_buf : nullptr;
    irp->UserBuffer = (method == METHOD_NEITHER) ? out_buf : nullptr;
    irp->IoStatus.Status = STATUS_NOT_SUPPORTED;
    irp->IoStatus.Information = 0;

    PIO_STACK_LOCATION sp = IoGetNextIrpStackLocation(irp);
    sp->MajorFunction = IRP_MJ_DEVICE_CONTROL;
    sp->MinorFunction = 0;
    sp->FileObject = file;
    sp->DeviceObject = dev;
    sp->Parameters.DeviceIoControl.IoControlCode = code;
    sp->Parameters.DeviceIoControl.InputBufferLength = in_len;
    sp->Parameters.DeviceIoControl.OutputBufferLength = out_len;
    sp->Parameters.DeviceIoControl.Type3InputBuffer = (method == METHOD_NEITHER) ? in_buf : nullptr;

    IoSetCompletionRoutine(irp, HfpSyncCompletion, &ctx, TRUE, TRUE, TRUE);
    NTSTATUS st = IoCallDriver(dev, irp);
    if (st == STATUS_PENDING) {
        LARGE_INTEGER to;
        to.QuadPart = -static_cast<LONGLONG>(timeout_ms) * 10000LL;
        NTSTATUS w = KeWaitForSingleObject(&ctx.Done, Executive, KernelMode, FALSE, &to);
        if (w == STATUS_TIMEOUT) {
            IoCancelIrp(irp);
            KeWaitForSingleObject(&ctx.Done, Executive, KernelMode, FALSE, nullptr);
            st = STATUS_IO_TIMEOUT;
        } else {
            st = ctx.Iosb.Status;
        }
    } else {
        st = ctx.Iosb.Status;
    }

    ULONG_PTR info = ctx.Iosb.Information;
    if (method == METHOD_BUFFERED && sys_buf) {
        if (NT_SUCCESS(st) && out_buf && out_len > 0u) {
            ULONG copy = static_cast<ULONG>(info);
            if (copy > out_len) copy = out_len;
            if (copy > 0u) RtlCopyMemory(out_buf, sys_buf, copy);
        }
        ExFreePoolWithTag(sys_buf, DADA_AUDIO_TAG);
    }

    IoFreeIrp(irp);
    if (out_info) *out_info = info;
    return st;
}

/* ============================================================================
 * Per-headset HFP SCO-Bypass state & WaveRT stream state
 * ============================================================================ */

struct HfpPcmStream {
    PUCHAR Pcm;
    ULONG PcmSize;
    ULONG NotifyBytes;
    volatile LONG Offset;
    volatile LONG64 TransferredBytes;
    KSPIN_LOCK NotifyLock;
    PKEVENT NotifyEvent;
    volatile LONG Allocated;
    volatile LONG Running;
};

struct HfpSlot;

class HfpTopoMiniport final : public IMiniportTopology {
    LONG mRef = 1;
public:
    HfpSlot *Slot;
    BOOLEAN Capture;
    PPORTEVENTS PortEvents = nullptr;
    PCFILTER_DESCRIPTOR FilterDesc;
    PCPIN_DESCRIPTOR Pins[2];

    HfpTopoMiniport(HfpSlot *slot, BOOLEAN capture);
    ~HfpTopoMiniport() {
        if (PortEvents) PortEvents->Release();
    }
    STDMETHODIMP QueryInterface(REFIID iid, PVOID *out) override {
        return HfpQueryInterface(this, iid, IID_IMiniportTopology, IID_IMiniport, out);
    }
    STDMETHODIMP_(ULONG) AddRef() override { return InterlockedIncrement(&mRef); }
    STDMETHODIMP_(ULONG) Release() override {
        ULONG r = InterlockedDecrement(&mRef);
        if (!r) delete this;
        return r;
    }
    STDMETHODIMP Init(PUNKNOWN adapter, PRESOURCELIST res, PPORTTOPOLOGY port) override {
        UNREFERENCED_PARAMETER(adapter);
        UNREFERENCED_PARAMETER(res);
        if (port) {
            (VOID)port->QueryInterface(IID_IPortEvents, reinterpret_cast<PVOID *>(&PortEvents));
        }
        return STATUS_SUCCESS;
    }
    STDMETHODIMP GetDescription(PPCFILTER_DESCRIPTOR *desc) override {
        *desc = &FilterDesc;
        return STATUS_SUCCESS;
    }
    STDMETHODIMP DataRangeIntersection(ULONG, PKSDATARANGE, PKSDATARANGE, ULONG, PVOID, PULONG) override {
        return STATUS_NOT_IMPLEMENTED;
    }
    VOID SignalJackChange();
};

struct HfpSlot {
    BOOLEAN InUse;
    ULONG Index;
    WCHAR SymLink[256];
    ULONG SymLinkChars;
    WCHAR FriendlyName[256];
    ULONG FriendlyNameChars;
    GUID ContainerId;
    GUID InputPinCategory;
    GUID OutputPinCategory;
    BOOLEAN SupportsVolume;
    BOOLEAN SupportsNrec;
    volatile LONG Connected;
    UCHAR CodecId;
    ULONG DiagIntersectCalls;
    ULONG DiagNewStreamCalls;
    ULONG DiagLastFmtRate;
    ULONG DiagLastFmtCh;
    ULONG DiagLastFmtMask;
    NTSTATUS DiagLastFailStatus;
    ULONG DiagAllocCalls;
    ULONG DiagAllocCountArg;
    ULONG DiagAllocReqArg;
    NTSTATUS DiagAllocStatus;
    ULONG DiagStateCalls;
    ULONG DiagLastState;

    PFILE_OBJECT HfpFile;
    PDEVICE_OBJECT HfpDev;

    /* Async connection-status IRP */
    PIRP ConnIrp;
    BOOL ConnBuf;
    volatile LONG ConnPending;
    volatile LONG ConnCompleted;
    NTSTATUS ConnIrpStatus;

    /* PortCls registered subdevices */
    BOOLEAN Registered;
    WCHAR SpkTopoName[32];
    WCHAR SpkWaveName[32];
    WCHAR MicTopoName[32];
    WCHAR MicWaveName[32];
    PPORT SpkTopoPort;
    PPORT SpkWavePort;
    PPORT MicTopoPort;
    PPORT MicWavePort;
    HfpTopoMiniport *SpkTopoMini;
    HfpTopoMiniport *MicTopoMini;

    /* Stream & SCO pump state */
    KMUTEX StreamLock;
    volatile LONG ActiveMask; /* bit 0 = render, bit 1 = capture */
    volatile LONG ScoOpen;
    ULONG StreamOpenCount;
    ULONG ScoRxBytesTotal;
    ULONG ScoTxBytesTotal;
    HfpPcmStream Stream[2]; /* 0 = render (speaker), 1 = capture (mic) */

    PKTHREAD PumpThread;
    KEVENT PumpWake;
    volatile LONG PumpStop;
};

struct HfpPendingEvent {
    BOOLEAN Arrival;
    WCHAR SymLink[256];
    ULONG Chars;
};

struct HfpManager {
    BOOLEAN Initialized;
    KMUTEX Lock;
    PDEVICE_OBJECT Fdo;
    PDEVICE_OBJECT Pdo;
    PVOID PnpNotify;
    PKTHREAD Thread;
    KEVENT WakeEvent;
    volatile LONG Stopping;

    KSPIN_LOCK QueueLock;
    HfpPendingEvent Queue[HFP_PENDING_MAX];
    ULONG QueueHead;
    ULONG QueueTail;
    ULONG QueueCount;

    HfpSlot Slots[HFP_MAX_SLOTS];

    /* Manual diagnostic probe state (KMUTEX-protected) */
    KMUTEX ProbeLock;
    PFILE_OBJECT ProbeFile;
    PDEVICE_OBJECT ProbeDev;
};

static HfpManager gMgr = {};

/* ============================================================================
 * Audio format descriptors for 8 kHz mono 16-bit PCM (CVSD over HCI)
 * ============================================================================ */

static KSDATARANGE_AUDIO gHfpPcmRange = {
    {
        sizeof(KSDATARANGE_AUDIO), 0, HFP_FRAME_BYTES, 0,
        STATICGUIDOF(KSDATAFORMAT_TYPE_AUDIO),
        STATICGUIDOF(KSDATAFORMAT_SUBTYPE_PCM),
        STATICGUIDOF(KSDATAFORMAT_SPECIFIER_WAVEFORMATEX)
    },
    HFP_CHANNELS,
    HFP_BITS,
    HFP_BITS,
    HFP_SAMPLE_RATE,
    HFP_SAMPLE_RATE
};

static KSDATARANGE gHfpAnalogRange = {
    sizeof(KSDATARANGE), 0, 0, 0,
    STATICGUIDOF(KSDATAFORMAT_TYPE_AUDIO),
    STATICGUIDOF(KSDATAFORMAT_SUBTYPE_ANALOG),
    STATICGUIDOF(KSDATAFORMAT_SPECIFIER_NONE)
};

static PKSDATARANGE gHfpPcmRanges[] = { reinterpret_cast<PKSDATARANGE>(&gHfpPcmRange) };
static PKSDATARANGE gHfpAnalogRanges[] = { &gHfpAnalogRange };

static KSDATAFORMAT_WAVEFORMATEXTENSIBLE gHfpPcmFormat = {
    {
        sizeof(KSDATAFORMAT_WAVEFORMATEXTENSIBLE), 0, HFP_FRAME_BYTES, 0,
        STATICGUIDOF(KSDATAFORMAT_TYPE_AUDIO),
        STATICGUIDOF(KSDATAFORMAT_SUBTYPE_PCM),
        STATICGUIDOF(KSDATAFORMAT_SPECIFIER_WAVEFORMATEX)
    },
    {
        {
            WAVE_FORMAT_EXTENSIBLE,
            HFP_CHANNELS,
            HFP_SAMPLE_RATE,
            HFP_SAMPLE_RATE * HFP_FRAME_BYTES,
            HFP_FRAME_BYTES,
            HFP_BITS,
            22
        },
        { HFP_BITS },
        KSAUDIO_SPEAKER_MONO,
        STATICGUIDOF(KSDATAFORMAT_SUBTYPE_PCM)
    }
};

static NTSTATUS ValidateHfpFormat(HfpSlot *slot, PKSDATAFORMAT fmt) {
    if (!fmt || fmt->FormatSize < sizeof(KSDATAFORMAT_WAVEFORMATEX) ||
        !IsEqualGUIDAligned(fmt->MajorFormat, KSDATAFORMAT_TYPE_AUDIO) ||
        !IsEqualGUIDAligned(fmt->SubFormat, KSDATAFORMAT_SUBTYPE_PCM) ||
        !IsEqualGUIDAligned(fmt->Specifier, KSDATAFORMAT_SPECIFIER_WAVEFORMATEX)) {
        if (slot) slot->DiagLastFailStatus = STATUS_NO_MATCH;
        return STATUS_NO_MATCH;
    }
    auto *wf = &reinterpret_cast<PKSDATAFORMAT_WAVEFORMATEX>(fmt)->WaveFormatEx;
    if (slot) {
        slot->DiagLastFmtRate = wf->nSamplesPerSec;
        slot->DiagLastFmtCh = (static_cast<ULONG>(wf->nChannels) << 16) | wf->wBitsPerSample;
    }
    if (wf->nChannels != HFP_CHANNELS ||
        wf->nSamplesPerSec != HFP_SAMPLE_RATE ||
        wf->wBitsPerSample != HFP_BITS ||
        wf->nBlockAlign != HFP_FRAME_BYTES ||
        wf->nAvgBytesPerSec != HFP_SAMPLE_RATE * HFP_FRAME_BYTES) {
        if (slot) slot->DiagLastFailStatus = STATUS_NOT_SUPPORTED;
        return STATUS_NO_MATCH;
    }
    if (wf->wFormatTag == WAVE_FORMAT_PCM) return STATUS_SUCCESS;
    if (wf->wFormatTag != WAVE_FORMAT_EXTENSIBLE || wf->cbSize < 22 || fmt->FormatSize < sizeof(gHfpPcmFormat)) {
        if (slot) slot->DiagLastFailStatus = STATUS_INVALID_PARAMETER;
        return STATUS_NO_MATCH;
    }
    auto *ext = reinterpret_cast<PWAVEFORMATEXTENSIBLE>(wf);
    if (slot) slot->DiagLastFmtMask = ext->dwChannelMask;
    /* Accept mono with channel mask 0, SPEAKER_FRONT_LEFT (1), or KSAUDIO_SPEAKER_MONO (4). */
    BOOLEAN ok_mask = (ext->dwChannelMask == 0u || ext->dwChannelMask == 1u || ext->dwChannelMask == KSAUDIO_SPEAKER_MONO);
    if (ext->Samples.wValidBitsPerSample == HFP_BITS && ok_mask &&
        IsEqualGUIDAligned(ext->SubFormat, KSDATAFORMAT_SUBTYPE_PCM)) {
        return STATUS_SUCCESS;
    }
    if (slot) slot->DiagLastFailStatus = STATUS_DATA_ERROR;
    return STATUS_NO_MATCH;
}

/* ============================================================================
 * Topology property & event handlers
 * ============================================================================ */

static NTSTATUS HfpTopoPropHandler(PPCPROPERTY_REQUEST req) {
    auto *mini = static_cast<HfpTopoMiniport *>(req->MajorTarget);
    HfpSlot *slot = mini->Slot;
    ULONG expected_pin = mini->Capture ? 0u : 1u;

    if (IsEqualGUIDAligned(*req->PropertyItem->Set, KSPROPSETID_BtAudio)) {
        if (req->Verb & KSPROPERTY_TYPE_BASICSUPPORT) {
            if (req->ValueSize < sizeof(ULONG)) return STATUS_BUFFER_TOO_SMALL;
            *static_cast<ULONG *>(req->Value) = KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_BASICSUPPORT;
            req->ValueSize = sizeof(ULONG);
            return STATUS_SUCCESS;
        }
        ULONG ioctl = (req->PropertyItem->Id == KSPROPERTY_ONESHOT_RECONNECT)
                          ? IOCTL_BTHHFP_DEVICE_REQUEST_CONNECT
                          : IOCTL_BTHHFP_DEVICE_REQUEST_DISCONNECT;
        req->ValueSize = 0;
        if (slot->HfpDev && slot->HfpFile) {
            return SendIoctlSync(slot->HfpDev, slot->HfpFile, ioctl, nullptr, 0, nullptr, 0, 5000u, nullptr);
        }
        return STATUS_DEVICE_NOT_CONNECTED;
    }

    if (req->InstanceSize < sizeof(ULONG) || *static_cast<ULONG *>(req->Instance) != expected_pin) {
        return STATUS_INVALID_PARAMETER;
    }
    if (req->Verb & KSPROPERTY_TYPE_BASICSUPPORT) {
        if (req->ValueSize < sizeof(ULONG)) return STATUS_BUFFER_TOO_SMALL;
        *static_cast<ULONG *>(req->Value) = KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_BASICSUPPORT;
        req->ValueSize = sizeof(ULONG);
        return STATUS_SUCCESS;
    }

    if (req->PropertyItem->Id == KSPROPERTY_JACK_DESCRIPTION) {
        ULONG needed = sizeof(KSMULTIPLE_ITEM) + sizeof(KSJACK_DESCRIPTION);
        if (!req->ValueSize) { req->ValueSize = needed; return STATUS_BUFFER_OVERFLOW; }
        if (req->ValueSize < needed) return STATUS_BUFFER_TOO_SMALL;
        auto *multi = static_cast<PKSMULTIPLE_ITEM>(req->Value);
        multi->Size = needed;
        multi->Count = 1;
        auto *jack = reinterpret_cast<PKSJACK_DESCRIPTION>(multi + 1);
        RtlZeroMemory(jack, sizeof(*jack));
        jack->ChannelMapping = KSAUDIO_SPEAKER_MONO;
        jack->ConnectionType = eConnTypeOtherDigital;
        jack->GeoLocation = eGeoLocNotApplicable;
        jack->GenLocation = eGenLocOther;
        jack->PortConnection = ePortConnUnknown;
        jack->IsConnected = InterlockedCompareExchange(&slot->Connected, 0, 0) ? TRUE : FALSE;
        req->ValueSize = needed;
        return STATUS_SUCCESS;
    }
    if (req->PropertyItem->Id == KSPROPERTY_JACK_DESCRIPTION2) {
        ULONG needed = sizeof(KSMULTIPLE_ITEM) + sizeof(KSJACK_DESCRIPTION2);
        if (!req->ValueSize) { req->ValueSize = needed; return STATUS_BUFFER_OVERFLOW; }
        if (req->ValueSize < needed) return STATUS_BUFFER_TOO_SMALL;
        auto *multi = static_cast<PKSMULTIPLE_ITEM>(req->Value);
        multi->Size = needed;
        multi->Count = 1;
        auto *j2 = reinterpret_cast<PKSJACK_DESCRIPTION2>(multi + 1);
        RtlZeroMemory(j2, sizeof(*j2));
        j2->JackCapabilities = JACKDESC2_PRESENCE_DETECT_CAPABILITY;
        req->ValueSize = needed;
        return STATUS_SUCCESS;
    }
    if (req->PropertyItem->Id == KSPROPERTY_JACK_CONTAINERID) {
        if (!req->ValueSize) { req->ValueSize = sizeof(GUID); return STATUS_BUFFER_OVERFLOW; }
        if (req->ValueSize < sizeof(GUID)) return STATUS_BUFFER_TOO_SMALL;
        RtlCopyMemory(req->Value, &slot->ContainerId, sizeof(GUID));
        req->ValueSize = sizeof(GUID);
        return STATUS_SUCCESS;
    }
    return STATUS_NOT_SUPPORTED;
}

static NTSTATUS HfpTopoEventHandler(PPCEVENT_REQUEST req) {
    auto *mini = static_cast<HfpTopoMiniport *>(req->MajorTarget);
    if (req->Verb == PCEVENT_VERB_ADD && mini->PortEvents && req->EventEntry) {
        mini->PortEvents->AddEventToEventList(req->EventEntry);
        return STATUS_SUCCESS;
    }
    return STATUS_SUCCESS;
}

static PCPROPERTY_ITEM gHfpTopoProps[] = {
    { &KSPROPSETID_Jack, KSPROPERTY_JACK_DESCRIPTION, KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_BASICSUPPORT, HfpTopoPropHandler },
    { &KSPROPSETID_Jack, KSPROPERTY_JACK_DESCRIPTION2, KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_BASICSUPPORT, HfpTopoPropHandler },
    { &KSPROPSETID_Jack, KSPROPERTY_JACK_CONTAINERID, KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_BASICSUPPORT, HfpTopoPropHandler },
    { &KSPROPSETID_BtAudio, KSPROPERTY_ONESHOT_RECONNECT, KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_BASICSUPPORT, HfpTopoPropHandler },
    { &KSPROPSETID_BtAudio, KSPROPERTY_ONESHOT_DISCONNECT, KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_BASICSUPPORT, HfpTopoPropHandler },
};
static PCEVENT_ITEM gHfpTopoEvents[] = {
    { &KSEVENTSETID_PinCapsChange, KSEVENT_PINCAPS_JACKINFOCHANGE, KSEVENT_TYPE_ENABLE | KSEVENT_TYPE_BASICSUPPORT, HfpTopoEventHandler },
};
DEFINE_PCAUTOMATION_TABLE_PROP_EVENT(gHfpTopoAutomation, gHfpTopoProps, gHfpTopoEvents);

static PCCONNECTION_DESCRIPTOR gHfpTopoConns[] = { { PCFILTER_NODE, 0, PCFILTER_NODE, 1 } };

HfpTopoMiniport::HfpTopoMiniport(HfpSlot *slot, BOOLEAN capture) : Slot(slot), Capture(capture) {
    RtlZeroMemory(Pins, sizeof(Pins));
    if (capture) {
        Pins[0].KsPinDescriptor = { 0, nullptr, 0, nullptr, 1, gHfpAnalogRanges, KSPIN_DATAFLOW_IN, KSPIN_COMMUNICATION_NONE, &slot->InputPinCategory, nullptr, 0 };
        Pins[1].KsPinDescriptor = { 0, nullptr, 0, nullptr, 1, gHfpAnalogRanges, KSPIN_DATAFLOW_OUT, KSPIN_COMMUNICATION_NONE, &KSCATEGORY_AUDIO, nullptr, 0 };
    } else {
        Pins[0].KsPinDescriptor = { 0, nullptr, 0, nullptr, 1, gHfpAnalogRanges, KSPIN_DATAFLOW_IN, KSPIN_COMMUNICATION_NONE, &KSCATEGORY_AUDIO, nullptr, 0 };
        Pins[1].KsPinDescriptor = { 0, nullptr, 0, nullptr, 1, gHfpAnalogRanges, KSPIN_DATAFLOW_OUT, KSPIN_COMMUNICATION_NONE, &slot->OutputPinCategory, nullptr, 0 };
    }
    FilterDesc = {
        0, &gHfpTopoAutomation, sizeof(PCPIN_DESCRIPTOR), 2, Pins,
        0, 0, nullptr, 1, gHfpTopoConns, 0, nullptr
    };
}

VOID HfpTopoMiniport::SignalJackChange() {
    if (PortEvents) {
        PortEvents->GenerateEventList(
            const_cast<GUID *>(&KSEVENTSETID_PinCapsChange),
            KSEVENT_PINCAPS_JACKINFOCHANGE,
            TRUE,
            Capture ? 0u : 1u,
            FALSE,
            0u
        );
    }
}

/* ============================================================================
 * SCO Pump Thread & Stream Start/Stop (bridges WaveRT <-> \Device\DadaBtSco)
 * ============================================================================ */

static VOID AdvanceWaveNotify(HfpPcmStream *s, ULONG prev_off, ULONG cur_off, ULONG added) {
    if (!added || !s->NotifyBytes || !s->PcmSize) return;
    BOOLEAN crossed = (cur_off < prev_off) ||
                      ((prev_off / s->NotifyBytes) != (cur_off / s->NotifyBytes));
    if (!crossed) return;
    KIRQL irql;
    KeAcquireSpinLock(&s->NotifyLock, &irql);
    if (s->NotifyEvent) KeSetEvent(s->NotifyEvent, IO_NO_INCREMENT, FALSE);
    KeReleaseSpinLock(&s->NotifyLock, irql);
}

static VOID HfpScoPumpThreadMain(PVOID ctx) {
    auto *slot = static_cast<HfpSlot *>(ctx);
    PFILE_OBJECT sco_file = nullptr;
    PDEVICE_OBJECT sco_dev = nullptr;
    UCHAR rx_buf[360];
    UCHAR tx_buf[360];
    BOOLEAN rx_seen = FALSE;
    ULONG rx_empty_ticks = 0u;
    ULONGLONG tx_last_qpc = 0ULL;
    ULONG tx_frac_100ns = 0u;

    UNICODE_STRING sco_name;
    RtlInitUnicodeString(&sco_name, DADA_BT_SCO_DEVICE_NAME);

    while (!InterlockedCompareExchange(&slot->PumpStop, 0, 0)) {
        LONG mask = InterlockedCompareExchange(&slot->ActiveMask, 0, 0);
        if (mask == 0) {
            if (sco_file) {
                ObDereferenceObject(sco_file);
                sco_file = nullptr;
                sco_dev = nullptr;
            }
            rx_seen = FALSE;
            rx_empty_ticks = 0u;
            tx_last_qpc = 0ULL;
            tx_frac_100ns = 0u;
            KeWaitForSingleObject(&slot->PumpWake, Executive, KernelMode, FALSE, nullptr);
            continue;
        }

        if (!sco_file) {
            if (!NT_SUCCESS(IoGetDeviceObjectPointer(&sco_name, FILE_READ_DATA | FILE_WRITE_DATA, &sco_file, &sco_dev))) {
                sco_file = nullptr;
                sco_dev = nullptr;
            }
        }

        /* Always drain WCN7861 SCO RX (120 B every 7.5 ms) whenever any HFP stream is active.
         * This both prevents RX ring overflow in render-only mode and provides an exact 7.5 ms
         * hardware crystal clock to lock both Capture and Render 1:1 with zero drift or overrun. */
        ULONG rx_hw_bytes = 0u;
        if (sco_dev && sco_file) {
            ULONG_PTR got = 0;
            if (NT_SUCCESS(SendIoctlSync(
                    sco_dev, sco_file, IOCTL_DADA_BT_SCO_READ_RX,
                    nullptr, 0, rx_buf, sizeof(rx_buf), 20u, &got))) {
                rx_hw_bytes = static_cast<ULONG>(got) & ~1u;
                if (rx_hw_bytes > sizeof(rx_buf)) rx_hw_bytes = sizeof(rx_buf);
            }
        }
        if (rx_hw_bytes > 0u) {
            rx_seen = TRUE;
            rx_empty_ticks = 0u;
        } else {
            rx_empty_ticks++;
        }

        /* Capture (Bluetooth HFP Microphone -> Windows WaveRT) */
        if (mask & 2) {
            HfpPcmStream *cap = &slot->Stream[1];
            if (InterlockedCompareExchange(&cap->Running, 0, 0) && cap->Pcm && cap->PcmSize >= HFP_PERIOD_BYTES) {
                ULONG n = rx_hw_bytes;
                if (n > 0u) {
                    slot->ScoRxBytesTotal += n;
                } else if (!rx_seen || rx_empty_ticks >= 6u) {
                    RtlZeroMemory(rx_buf, HFP_PERIOD_BYTES);
                    n = HFP_PERIOD_BYTES;
                }
                if (n > 0u) {
                    ULONG sz = cap->PcmSize;
                    ULONG off = static_cast<ULONG>(InterlockedCompareExchange(&cap->Offset, 0, 0)) % sz;
                    ULONG prev = off;
                    ULONG first = (off + n <= sz) ? n : (sz - off);
                    RtlCopyMemory(cap->Pcm + off, rx_buf, first);
                    if (n > first) RtlCopyMemory(cap->Pcm, rx_buf + first, n - first);
                    off = (off + n) % sz;
                    InterlockedExchange(&cap->Offset, static_cast<LONG>(off));
                    InterlockedExchangeAdd64(&cap->TransferredBytes, static_cast<LONG64>(n));
                    AdvanceWaveNotify(cap, prev, off, n);
                }
            }
        }

        /* Render (Windows WaveRT -> Bluetooth HFP Speaker)
         * Wait until first SCO RX packet confirms eSCO is live, then lock TX 1:1 to exact
         * 60-byte aligned hardware RX ticks (typically 120 B / 7.5 ms = 2 x 60 B packets). */
        if (mask & 1) {
            HfpPcmStream *ren = &slot->Stream[0];
            if (InterlockedCompareExchange(&ren->Running, 0, 0) && ren->Pcm && ren->PcmSize >= HFP_PERIOD_BYTES) {
                ULONG n = 0u;
                BOOLEAN send_sco = FALSE;
                if (rx_hw_bytes >= 60u) {
                    n = (rx_hw_bytes / 60u) * 60u;
                    if (n > sizeof(tx_buf)) n = (sizeof(tx_buf) / 60u) * 60u;
                    send_sco = TRUE;
                    tx_last_qpc = KeQueryInterruptTime();
                    tx_frac_100ns = 0u;
                } else if (!rx_seen || rx_empty_ticks >= 6u) {
                    /* Advance WaveRT smoothly during initial eSCO handshake or dropout without flooding SCO TX. */
                    ULONGLONG now = KeQueryInterruptTime();
                    if (tx_last_qpc == 0ULL) {
                        tx_last_qpc = now;
                        n = HFP_PERIOD_BYTES;
                    } else if (now > tx_last_qpc) {
                        ULONGLONG delta = now - tx_last_qpc;
                        tx_last_qpc = now;
                        if (delta > 300000ULL) delta = 300000ULL;
                        ULONGLONG total_100ns = delta + tx_frac_100ns;
                        ULONGLONG samples = total_100ns / 1250ULL;
                        tx_frac_100ns = static_cast<ULONG>(total_100ns - samples * 1250ULL);
                        n = static_cast<ULONG>(samples * 2ULL);
                        if (n > sizeof(tx_buf)) n = sizeof(tx_buf);
                    }
                }
                if (n >= 2u) {
                    ULONG sz = ren->PcmSize;
                    ULONG off = static_cast<ULONG>(InterlockedCompareExchange(&ren->Offset, 0, 0)) % sz;
                    ULONG prev = off;
                    ULONG first = (off + n <= sz) ? n : (sz - off);
                    RtlCopyMemory(tx_buf, ren->Pcm + off, first);
                    if (n > first) RtlCopyMemory(tx_buf + first, ren->Pcm, n - first);
                    off = (off + n) % sz;
                    InterlockedExchange(&ren->Offset, static_cast<LONG>(off));
                    InterlockedExchangeAdd64(&ren->TransferredBytes, static_cast<LONG64>(n));
                    AdvanceWaveNotify(ren, prev, off, n);
                    if (send_sco && sco_dev && sco_file) {
                        ULONG_PTR sent = 0;
                        if (NT_SUCCESS(SendIoctlSync(
                                sco_dev, sco_file, IOCTL_DADA_BT_SCO_WRITE_TX,
                                tx_buf, n, nullptr, 0, 20u, &sent))) {
                            slot->ScoTxBytesTotal += static_cast<ULONG>(sent);
                        }
                    }
                }
            }
        } else {
            tx_last_qpc = 0ULL;
            tx_frac_100ns = 0u;
        }

        DadaSleepMs(4u);
    }

    if (sco_file) {
        ObDereferenceObject(sco_file);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static NTSTATUS HfpStreamStart(HfpSlot *slot, BOOLEAN capture) {
    LONG bit = capture ? 2 : 1;
    KeWaitForSingleObject(&slot->StreamLock, Executive, KernelMode, FALSE, nullptr);
    LONG prev_mask = InterlockedOr(&slot->ActiveMask, bit);
    InterlockedExchange(&slot->Stream[capture ? 1 : 0].Running, 1);

    NTSTATUS st = STATUS_SUCCESS;
    if (prev_mask == 0 && !InterlockedCompareExchange(&slot->ScoOpen, 0, 0)) {
        if (slot->HfpDev && slot->HfpFile) {
            st = SendIoctlSync(
                slot->HfpDev, slot->HfpFile, IOCTL_BTHHFP_STREAM_OPEN,
                nullptr, 0, nullptr, 0, 10000u, nullptr
            );
            if (st == STATUS_DEVICE_BUSY) st = STATUS_SUCCESS;
            if (NT_SUCCESS(st)) {
                InterlockedExchange(&slot->ScoOpen, 1);
                slot->StreamOpenCount++;
            }
        } else {
            st = STATUS_DEVICE_NOT_CONNECTED;
        }
    }

    if (NT_SUCCESS(st)) {
        KeSetEvent(&slot->PumpWake, IO_NO_INCREMENT, FALSE);
    } else {
        InterlockedExchange(&slot->Stream[capture ? 1 : 0].Running, 0);
        InterlockedAnd(&slot->ActiveMask, ~bit);
    }
    KeReleaseMutex(&slot->StreamLock, FALSE);
    return st;
}

static VOID HfpStreamStop(HfpSlot *slot, BOOLEAN capture) {
    LONG bit = capture ? 2 : 1;
    KeWaitForSingleObject(&slot->StreamLock, Executive, KernelMode, FALSE, nullptr);
    InterlockedExchange(&slot->Stream[capture ? 1 : 0].Running, 0);
    LONG prev_mask = InterlockedAnd(&slot->ActiveMask, ~bit);
    LONG new_mask = prev_mask & ~bit;
    if (new_mask == 0 && InterlockedExchange(&slot->ScoOpen, 0)) {
        if (slot->HfpDev && slot->HfpFile) {
            (VOID)SendIoctlSync(
                slot->HfpDev, slot->HfpFile, IOCTL_BTHHFP_STREAM_CLOSE,
                nullptr, 0, nullptr, 0, 5000u, nullptr
            );
        }
    }
    KeReleaseMutex(&slot->StreamLock, FALSE);
}

/* ============================================================================
 * HFP WaveRT Miniport & Stream
 * ============================================================================ */

static PCPIN_DESCRIPTOR gHfpRenderWavePins[] = {
    { 1, 1, 0, nullptr, { 0, nullptr, 0, nullptr, 1, gHfpPcmRanges, KSPIN_DATAFLOW_IN, KSPIN_COMMUNICATION_SINK, &KSCATEGORY_AUDIO, nullptr, 0 } },
    { 0, 0, 0, nullptr, { 0, nullptr, 0, nullptr, 1, gHfpAnalogRanges, KSPIN_DATAFLOW_OUT, KSPIN_COMMUNICATION_NONE, &KSCATEGORY_AUDIO, nullptr, 0 } }
};
static PCNODE_DESCRIPTOR gHfpRenderWaveNodes[] = { { 0, nullptr, &KSNODETYPE_DAC, nullptr } };
static PCCONNECTION_DESCRIPTOR gHfpRenderWaveConns[] = { { PCFILTER_NODE, 0, 0, 1 }, { 0, 0, PCFILTER_NODE, 1 } };
static PCFILTER_DESCRIPTOR gHfpRenderWaveFilter = {
    0, nullptr, sizeof(PCPIN_DESCRIPTOR), 2, gHfpRenderWavePins,
    sizeof(PCNODE_DESCRIPTOR), 1, gHfpRenderWaveNodes, 2, gHfpRenderWaveConns, 0, nullptr
};

static PCPIN_DESCRIPTOR gHfpCaptureWavePins[] = {
    { 1, 1, 0, nullptr, { 0, nullptr, 0, nullptr, 1, gHfpPcmRanges, KSPIN_DATAFLOW_OUT, KSPIN_COMMUNICATION_SINK, &KSCATEGORY_AUDIO, nullptr, 0 } },
    { 0, 0, 0, nullptr, { 0, nullptr, 0, nullptr, 1, gHfpAnalogRanges, KSPIN_DATAFLOW_IN, KSPIN_COMMUNICATION_NONE, &KSCATEGORY_AUDIO, nullptr, 0 } }
};
static PCNODE_DESCRIPTOR gHfpCaptureWaveNodes[] = { { 0, nullptr, &KSNODETYPE_ADC, nullptr } };
static PCCONNECTION_DESCRIPTOR gHfpCaptureWaveConns[] = { { PCFILTER_NODE, 1, 0, 1 }, { 0, 0, PCFILTER_NODE, 0 } };
static PCFILTER_DESCRIPTOR gHfpCaptureWaveFilter = {
    0, nullptr, sizeof(PCPIN_DESCRIPTOR), 2, gHfpCaptureWavePins,
    sizeof(PCNODE_DESCRIPTOR), 1, gHfpCaptureWaveNodes, 2, gHfpCaptureWaveConns, 0, nullptr
};

class HfpWaveStream final : public IMiniportWaveRTStreamNotification {
    LONG mRef = 1;
    HfpSlot *mSlot;
    HfpPcmStream *mPcm;
    BOOLEAN mCapture;
    PPORTWAVERTSTREAM mPort;
    PMDL mMdl = nullptr;
    KSSTATE mState = KSSTATE_STOP;

public:
    HfpWaveStream(HfpSlot *slot, PPORTWAVERTSTREAM port, BOOLEAN capture)
        : mSlot(slot), mPcm(&slot->Stream[capture ? 1 : 0]), mCapture(capture), mPort(port) {
        mPort->AddRef();
    }
    ~HfpWaveStream() {
        if (mMdl) FreeAudioBuffer(mMdl, mPcm->PcmSize);
        KIRQL irql;
        KeAcquireSpinLock(&mPcm->NotifyLock, &irql);
        mPcm->NotifyEvent = nullptr;
        KeReleaseSpinLock(&mPcm->NotifyLock, irql);
        mPort->Release();
        InterlockedExchange(&mPcm->Allocated, 0);
    }

    STDMETHODIMP QueryInterface(REFIID iid, PVOID *out) override {
        return HfpQueryInterface(this, iid, IID_IMiniportWaveRTStreamNotification, IID_IMiniportWaveRTStream, out);
    }
    STDMETHODIMP_(ULONG) AddRef() override { return InterlockedIncrement(&mRef); }
    STDMETHODIMP_(ULONG) Release() override {
        ULONG r = InterlockedDecrement(&mRef);
        if (!r) delete this;
        return r;
    }
    STDMETHODIMP SetFormat(PKSDATAFORMAT fmt) override {
        return mState == KSSTATE_STOP ? ValidateHfpFormat(mSlot, fmt) : STATUS_INVALID_DEVICE_STATE;
    }
    STDMETHODIMP SetState(KSSTATE next) override {
        mSlot->DiagStateCalls++;
        mSlot->DiagLastState = static_cast<ULONG>(next);
        if (next > KSSTATE_RUN) return STATUS_INVALID_PARAMETER;
        NTSTATUS st = STATUS_SUCCESS;
        if (next == KSSTATE_RUN) {
            st = HfpStreamStart(mSlot, mCapture);
        } else if (mState == KSSTATE_RUN) {
            HfpStreamStop(mSlot, mCapture);
        }
        if (next == KSSTATE_STOP) {
            InterlockedExchange(&mPcm->Offset, 0);
            InterlockedExchange64(&mPcm->TransferredBytes, 0);
        }
        if (NT_SUCCESS(st)) mState = next;
        else mSlot->DiagLastFailStatus = st;
        return st;
    }
    STDMETHODIMP GetPosition(PKSAUDIO_POSITION pos) override {
        if (!mPcm->PcmSize) return STATUS_INVALID_DEVICE_STATE;
        pos->PlayOffset = static_cast<ULONGLONG>(InterlockedCompareExchange64(&mPcm->TransferredBytes, 0, 0)) % mPcm->PcmSize;
        pos->WriteOffset = pos->PlayOffset;
        return STATUS_SUCCESS;
    }
    STDMETHODIMP AllocateAudioBuffer(ULONG req, PMDL *mdl, ULONG *actual, ULONG *off, MEMORY_CACHING_TYPE *cache) override {
        return AllocateBufferWithNotification(0, req, mdl, actual, off, cache);
    }
    STDMETHODIMP AllocateBufferWithNotification(
        ULONG count, ULONG req, PMDL *mdl, ULONG *actual, ULONG *off, MEMORY_CACHING_TYPE *cache
    ) override {
        mSlot->DiagAllocCalls++;
        mSlot->DiagAllocCountArg = count;
        mSlot->DiagAllocReqArg = req;
        if (mMdl || !req || count > 8 || req > 256 * 1024) {
            mSlot->DiagAllocStatus = STATUS_INVALID_PARAMETER;
            return STATUS_INVALID_PARAMETER;
        }
        ULONG unit = (count >= 2u) ? (count * 16u) : 16u; /* 1 ms = 16 bytes @ 8 kHz mono 16-bit */
        ULONG sz = (req / unit) * unit;
        if (sz < 160u) sz = 160u;
        PHYSICAL_ADDRESS high;
        high.QuadPart = MAXLONGLONG;
        mMdl = mPort->AllocatePagesForMdl(high, sz);
        if (!mMdl) {
            mSlot->DiagAllocStatus = STATUS_INSUFFICIENT_RESOURCES;
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        mPcm->Pcm = static_cast<PUCHAR>(mPort->MapAllocatedPages(mMdl, MmCached));
        if (!mPcm->Pcm) {
            mPort->FreePagesFromMdl(mMdl);
            mMdl = nullptr;
            mSlot->DiagAllocStatus = STATUS_NO_MEMORY;
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        RtlZeroMemory(mPcm->Pcm, sz);
        mPcm->PcmSize = sz;
        mPcm->NotifyBytes = count ? (sz / count) : 0u;
        *mdl = mMdl;
        *actual = sz;
        *off = 0u;
        *cache = MmCached;
        mSlot->DiagAllocStatus = STATUS_SUCCESS;
        return STATUS_SUCCESS;
    }
    STDMETHODIMP_(VOID) FreeAudioBuffer(PMDL mdl, ULONG sz) override {
        UNREFERENCED_PARAMETER(sz);
        if (!mdl || mdl != mMdl) return;
        HfpStreamStop(mSlot, mCapture);
        mPort->UnmapAllocatedPages(mPcm->Pcm, mMdl);
        mPort->FreePagesFromMdl(mMdl);
        mPcm->Pcm = nullptr;
        mPcm->PcmSize = 0u;
        mMdl = nullptr;
    }
    STDMETHODIMP_(VOID) FreeBufferWithNotification(PMDL mdl, ULONG sz) override {
        FreeAudioBuffer(mdl, sz);
    }
    STDMETHODIMP_(VOID) GetHWLatency(PKSRTAUDIO_HWLATENCY lat) override {
        RtlZeroMemory(lat, sizeof(*lat));
        lat->FifoSize = HFP_PERIOD_BYTES * 2u;
    }
    STDMETHODIMP GetPositionRegister(PKSRTAUDIO_HWREGISTER reg) override {
        UNREFERENCED_PARAMETER(reg);
        return STATUS_NOT_SUPPORTED;
    }
    STDMETHODIMP GetClockRegister(PKSRTAUDIO_HWREGISTER reg) override {
        UNREFERENCED_PARAMETER(reg);
        return STATUS_NOT_SUPPORTED;
    }
    STDMETHODIMP RegisterNotificationEvent(PKEVENT ev) override {
        KIRQL irql;
        KeAcquireSpinLock(&mPcm->NotifyLock, &irql);
        NTSTATUS st = (mPcm->NotifyEvent && mPcm->NotifyEvent != ev) ? STATUS_INSUFFICIENT_RESOURCES : STATUS_SUCCESS;
        if (NT_SUCCESS(st)) mPcm->NotifyEvent = ev;
        KeReleaseSpinLock(&mPcm->NotifyLock, irql);
        return st;
    }
    STDMETHODIMP UnregisterNotificationEvent(PKEVENT ev) override {
        KIRQL irql;
        KeAcquireSpinLock(&mPcm->NotifyLock, &irql);
        if (mPcm->NotifyEvent == ev) mPcm->NotifyEvent = nullptr;
        KeReleaseSpinLock(&mPcm->NotifyLock, irql);
        return STATUS_SUCCESS;
    }
};

class HfpWaveMiniport final : public IMiniportWaveRT {
    LONG mRef = 1;
    HfpSlot *mSlot;
    BOOLEAN mCapture;

public:
    HfpWaveMiniport(HfpSlot *slot, BOOLEAN capture) : mSlot(slot), mCapture(capture) {}
    STDMETHODIMP QueryInterface(REFIID iid, PVOID *out) override {
        return HfpQueryInterface(this, iid, IID_IMiniportWaveRT, IID_IMiniport, out);
    }
    STDMETHODIMP_(ULONG) AddRef() override { return InterlockedIncrement(&mRef); }
    STDMETHODIMP_(ULONG) Release() override {
        ULONG r = InterlockedDecrement(&mRef);
        if (!r) delete this;
        return r;
    }
    STDMETHODIMP Init(PUNKNOWN adapter, PRESOURCELIST res, PPORTWAVERT port) override {
        UNREFERENCED_PARAMETER(adapter);
        UNREFERENCED_PARAMETER(res);
        UNREFERENCED_PARAMETER(port);
        return STATUS_SUCCESS;
    }
    STDMETHODIMP GetDescription(PPCFILTER_DESCRIPTOR *desc) override {
        *desc = mCapture ? &gHfpCaptureWaveFilter : &gHfpRenderWaveFilter;
        return STATUS_SUCCESS;
    }
    STDMETHODIMP DataRangeIntersection(
        ULONG pin, PKSDATARANGE range, PKSDATARANGE match, ULONG out_size, PVOID out_fmt, PULONG needed
    ) override {
        UNREFERENCED_PARAMETER(match);
        mSlot->DiagIntersectCalls++;
        if (pin != 0 || range->FormatSize < sizeof(KSDATARANGE_AUDIO)) return STATUS_NO_MATCH;
        auto *aud = reinterpret_cast<PKSDATARANGE_AUDIO>(range);
        if (aud->MaximumChannels < HFP_CHANNELS ||
            aud->MinimumBitsPerSample > HFP_BITS ||
            aud->MaximumBitsPerSample < HFP_BITS ||
            aud->MinimumSampleFrequency > HFP_SAMPLE_RATE ||
            aud->MaximumSampleFrequency < HFP_SAMPLE_RATE) {
            return STATUS_NO_MATCH;
        }
        *needed = sizeof(gHfpPcmFormat);
        if (!out_size) return STATUS_BUFFER_OVERFLOW;
        if (out_size < sizeof(gHfpPcmFormat)) return STATUS_BUFFER_TOO_SMALL;
        RtlCopyMemory(out_fmt, &gHfpPcmFormat, sizeof(gHfpPcmFormat));
        return STATUS_SUCCESS;
    }
    STDMETHODIMP NewStream(
        PMINIPORTWAVERTSTREAM *out_stream, PPORTWAVERTSTREAM port, ULONG pin, BOOLEAN input, PKSDATAFORMAT fmt
    ) override {
        *out_stream = nullptr;
        mSlot->DiagNewStreamCalls++;
        if (pin != 0 || input != mCapture || !NT_SUCCESS(ValidateHfpFormat(mSlot, fmt))) {
            return STATUS_INVALID_PARAMETER;
        }
        HfpPcmStream *s = &mSlot->Stream[mCapture ? 1 : 0];
        if (InterlockedCompareExchange(&s->Allocated, 1, 0) != 0) {
            return STATUS_DEVICE_BUSY;
        }
        auto *created = new HfpWaveStream(mSlot, port, mCapture);
        if (!created) {
            InterlockedExchange(&s->Allocated, 0);
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        *out_stream = created;
        return STATUS_SUCCESS;
    }
    STDMETHODIMP GetDeviceDescription(PDEVICE_DESCRIPTION desc) override {
        RtlZeroMemory(desc, sizeof(*desc));
        desc->Version = DEVICE_DESCRIPTION_VERSION;
        desc->Master = TRUE;
        desc->ScatterGather = TRUE;
        desc->Dma64BitAddresses = TRUE;
        desc->InterfaceType = Internal;
        desc->MaximumLength = 256 * 1024;
        return STATUS_SUCCESS;
    }
};

/* ============================================================================
 * Async Connection Status Notification & Dynamic PortCls Registration
 * ============================================================================ */

static BOOLEAN ContainsSubstrI(const WCHAR *hay, ULONG hay_len, const WCHAR *needle) {
    ULONG nlen = 0;
    while (needle[nlen]) nlen++;
    if (nlen == 0 || hay_len < nlen) return FALSE;
    for (ULONG i = 0; i + nlen <= hay_len; i++) {
        BOOLEAN match = TRUE;
        for (ULONG j = 0; j < nlen; j++) {
            WCHAR a = hay[i + j];
            WCHAR b = needle[j];
            if (a >= L'A' && a <= L'Z') a = static_cast<WCHAR>(a + 32);
            if (b >= L'A' && b <= L'Z') b = static_cast<WCHAR>(b + 32);
            if (a != b) { match = FALSE; break; }
        }
        if (match) return TRUE;
    }
    return FALSE;
}

static NTSTATUS ConnNotifyCompletion(PDEVICE_OBJECT dev, PIRP irp, PVOID ctx_void) {
    UNREFERENCED_PARAMETER(dev);
    auto *slot = static_cast<HfpSlot *>(ctx_void);
    slot->ConnIrpStatus = irp->IoStatus.Status;
    InterlockedExchange(&slot->ConnPending, 0);
    InterlockedExchange(&slot->ConnCompleted, 1);
    KeSetEvent(&gMgr.WakeEvent, IO_NO_INCREMENT, FALSE);
    return STATUS_MORE_PROCESSING_REQUIRED;
}

static VOID ArmConnNotification(HfpSlot *slot) {
    if (!slot->HfpDev || !slot->HfpFile || !slot->ConnIrp) return;
    if (InterlockedCompareExchange(&slot->ConnPending, 1, 0) != 0) return;
    InterlockedExchange(&slot->ConnCompleted, 0);
    slot->ConnBuf = FALSE; /* bImmediate = FALSE (wait for status change) */
    IoReuseIrp(slot->ConnIrp, STATUS_NOT_SUPPORTED);
    slot->ConnIrp->RequestorMode = KernelMode;
    slot->ConnIrp->Flags = 0;
    slot->ConnIrp->AssociatedIrp.SystemBuffer = nullptr;
    slot->ConnIrp->UserBuffer = &slot->ConnBuf;
    PIO_STACK_LOCATION sp = IoGetNextIrpStackLocation(slot->ConnIrp);
    sp->MajorFunction = IRP_MJ_DEVICE_CONTROL;
    sp->MinorFunction = 0;
    sp->FileObject = slot->HfpFile;
    sp->DeviceObject = slot->HfpDev;
    sp->Parameters.DeviceIoControl.IoControlCode = IOCTL_BTHHFP_DEVICE_GET_CONNECTION_STATUS_UPDATE;
    sp->Parameters.DeviceIoControl.InputBufferLength = sizeof(slot->ConnBuf);
    sp->Parameters.DeviceIoControl.OutputBufferLength = sizeof(slot->ConnBuf);
    sp->Parameters.DeviceIoControl.Type3InputBuffer = &slot->ConnBuf;
    IoSetCompletionRoutine(slot->ConnIrp, ConnNotifyCompletion, slot, TRUE, TRUE, TRUE);
    (VOID)IoCallDriver(slot->HfpDev, slot->ConnIrp);
}

static VOID SetTopoFriendlyName(PDEVICE_OBJECT pdo, PCWSTR ref_name, const WCHAR *friendly, ULONG chars) {
    if (!pdo || !friendly || !chars) return;
    UNICODE_STRING ref;
    RtlInitUnicodeString(&ref, ref_name);
    const GUID *cats[2] = { &KSCATEGORY_AUDIO, &KSCATEGORY_TOPOLOGY };
    for (ULONG i = 0; i < 2u; i++) {
        UNICODE_STRING link;
        RtlZeroMemory(&link, sizeof(link));
        if (NT_SUCCESS(IoRegisterDeviceInterface(pdo, cats[i], &ref, &link))) {
            (VOID)IoSetDeviceInterfacePropertyData(
                &link, &kDevPkeyFriendlyName, LOCALE_NEUTRAL, PLUGPLAY_PROPERTY_PERSISTENT,
                DEVPROP_TYPE_STRING_INDIRECT, (chars + 1u) * sizeof(WCHAR), const_cast<WCHAR *>(friendly)
            );
            RtlFreeUnicodeString(&link);
        }
    }
}

static NTSTATUS RegisterDynamicSubdevice(
    PDEVICE_OBJECT fdo,
    REFGUID cls,
    PCWSTR name,
    PUNKNOWN miniport,
    PPORT *port_out
) {
    *port_out = nullptr;
    NTSTATUS st = PcNewPort(port_out, cls);
    if (NT_SUCCESS(st)) {
        st = (*port_out)->Init(fdo, nullptr, miniport, nullptr, nullptr);
    }
    if (NT_SUCCESS(st)) {
        st = PcRegisterSubdevice(fdo, const_cast<PWSTR>(name), *port_out);
    }
    if (!NT_SUCCESS(st) && *port_out) {
        (*port_out)->Release();
        *port_out = nullptr;
    }
    return st;
}

static VOID UnregisterDynamicSubdevice(PDEVICE_OBJECT fdo, PPORT *port_ptr) {
    if (!port_ptr || !*port_ptr) return;
    IUnregisterSubdevice *unreg = nullptr;
    if (NT_SUCCESS((*port_ptr)->QueryInterface(IID_IUnregisterSubdevice, reinterpret_cast<PVOID *>(&unreg)))) {
        (VOID)unreg->UnregisterSubdevice(fdo, *port_ptr);
        unreg->Release();
    }
    (*port_ptr)->Release();
    *port_ptr = nullptr;
}

static VOID TeardownSlot(HfpSlot *slot) {
    if (!slot->InUse) return;
    /* Cancel pending async connection IRP */
    if (slot->ConnIrp) {
        if (InterlockedCompareExchange(&slot->ConnPending, 0, 0)) {
            IoCancelIrp(slot->ConnIrp);
            for (ULONG i = 0; i < 100u && InterlockedCompareExchange(&slot->ConnPending, 0, 0); i++) {
                DadaSleepMs(10u);
            }
        }
        IoFreeIrp(slot->ConnIrp);
        slot->ConnIrp = nullptr;
    }
    /* Stop any running streams */
    HfpStreamStop(slot, FALSE);
    HfpStreamStop(slot, TRUE);
    if (slot->PumpThread) {
        InterlockedExchange(&slot->PumpStop, 1);
        KeSetEvent(&slot->PumpWake, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(slot->PumpThread, Executive, KernelMode, FALSE, nullptr);
        ObDereferenceObject(slot->PumpThread);
        slot->PumpThread = nullptr;
    }
    /* Unregister PortCls subdevices */
    if (slot->Registered && gMgr.Fdo) {
        if (slot->SpkWavePort && slot->SpkTopoPort) {
            IUnregisterPhysicalConnection *up = nullptr;
            if (NT_SUCCESS(slot->SpkWavePort->QueryInterface(
                    IID_IUnregisterPhysicalConnection, reinterpret_cast<PVOID *>(&up)))) {
                (VOID)up->UnregisterPhysicalConnection(gMgr.Fdo, slot->SpkWavePort, 1, slot->SpkTopoPort, 0);
                up->Release();
            }
        }
        if (slot->MicTopoPort && slot->MicWavePort) {
            IUnregisterPhysicalConnection *up = nullptr;
            if (NT_SUCCESS(slot->MicTopoPort->QueryInterface(
                    IID_IUnregisterPhysicalConnection, reinterpret_cast<PVOID *>(&up)))) {
                (VOID)up->UnregisterPhysicalConnection(gMgr.Fdo, slot->MicTopoPort, 1, slot->MicWavePort, 1);
                up->Release();
            }
        }
        UnregisterDynamicSubdevice(gMgr.Fdo, &slot->SpkWavePort);
        UnregisterDynamicSubdevice(gMgr.Fdo, &slot->SpkTopoPort);
        UnregisterDynamicSubdevice(gMgr.Fdo, &slot->MicWavePort);
        UnregisterDynamicSubdevice(gMgr.Fdo, &slot->MicTopoPort);
        if (slot->SpkTopoMini) { slot->SpkTopoMini->Release(); slot->SpkTopoMini = nullptr; }
        if (slot->MicTopoMini) { slot->MicTopoMini->Release(); slot->MicTopoMini = nullptr; }
        slot->Registered = FALSE;
    }
    if (slot->HfpFile) {
        ObDereferenceObject(slot->HfpFile);
        slot->HfpFile = nullptr;
        slot->HfpDev = nullptr;
    }
    slot->InUse = FALSE;
}

static VOID HandleArrival(const WCHAR *sym_str, ULONG chars) {
    if (!gMgr.Fdo || !gMgr.Pdo) return;
    /* Only bind Hands-Free Audio Gateway headsets (UUID 0000111e), not Phone HF (0000111f). */
    if (!ContainsSubstrI(sym_str, chars, L"0000111e")) return;

    HfpSlot *slot = nullptr;
    for (ULONG i = 0; i < HFP_MAX_SLOTS; i++) {
        if (gMgr.Slots[i].InUse && gMgr.Slots[i].SymLinkChars == chars &&
            RtlCompareMemory(gMgr.Slots[i].SymLink, sym_str, chars * sizeof(WCHAR)) == chars * sizeof(WCHAR)) {
            return; /* already registered */
        }
        if (!gMgr.Slots[i].InUse && !slot) slot = &gMgr.Slots[i];
    }
    if (!slot) return;

    ULONG idx = static_cast<ULONG>(slot - gMgr.Slots);
    RtlZeroMemory(slot, sizeof(*slot));
    slot->Index = idx;
    slot->SymLinkChars = chars < 255u ? chars : 255u;
    RtlCopyMemory(slot->SymLink, sym_str, slot->SymLinkChars * sizeof(WCHAR));
    slot->SymLink[slot->SymLinkChars] = L'\0';
    KeInitializeMutex(&slot->StreamLock, 0);
    KeInitializeEvent(&slot->PumpWake, SynchronizationEvent, FALSE);
    KeInitializeSpinLock(&slot->Stream[0].NotifyLock);
    KeInitializeSpinLock(&slot->Stream[1].NotifyLock);

    UNICODE_STRING sym;
    sym.Buffer = slot->SymLink;
    sym.Length = static_cast<USHORT>(slot->SymLinkChars * sizeof(WCHAR));
    sym.MaximumLength = sizeof(slot->SymLink);
    NTSTATUS st = IoGetDeviceObjectPointer(&sym, STANDARD_RIGHTS_ALL, &slot->HfpFile, &slot->HfpDev);
    if (!NT_SUCCESS(st)) return;
    slot->InUse = TRUE;

    /* Indicate CVSD 8 kHz capability (linear PCM over HCI, zero software codec overhead) */
    BTHHFP_AUDIO_DEVICE_CAPABILTIES caps;
    BTHHFP_AUDIO_DEVICE_CAPABILTIES_INIT(&caps);
    caps.Supports16kHzSampling = FALSE;
    (VOID)SendIoctlSync(
        slot->HfpDev, slot->HfpFile, IOCTL_BTHHFP_DEVICE_INDICATE_AUDIO_DEVICE_CAPABILITIES,
        &caps, sizeof(caps), nullptr, 0, 5000u, nullptr
    );

    /* Query BTHHFP_DESCRIPTOR2 */
    ULONG_PTR need = 0;
    st = SendIoctlSync(
        slot->HfpDev, slot->HfpFile, IOCTL_BTHHFP_DEVICE_GET_DESCRIPTOR2,
        nullptr, 0, nullptr, 0, 5000u, &need
    );
    if (st != STATUS_BUFFER_TOO_SMALL || need < sizeof(BTHHFP_DESCRIPTOR2) || need > 4096u) {
        TeardownSlot(slot);
        return;
    }
    auto *desc = static_cast<PBTHHFP_DESCRIPTOR2>(ExAllocatePool2(POOL_FLAG_NON_PAGED, need, DADA_AUDIO_TAG));
    if (!desc) {
        TeardownSlot(slot);
        return;
    }
    st = SendIoctlSync(
        slot->HfpDev, slot->HfpFile, IOCTL_BTHHFP_DEVICE_GET_DESCRIPTOR2,
        nullptr, 0, desc, static_cast<ULONG>(need), 5000u, nullptr
    );
    if (NT_SUCCESS(st)) {
        slot->InputPinCategory = desc->InputPinCategory;
        slot->OutputPinCategory = desc->OutputPinCategory;
        slot->ContainerId = desc->ContainerId;
        slot->SupportsVolume = desc->SupportsVolume ? TRUE : FALSE;
        slot->SupportsNrec = desc->SupportsNREC ? TRUE : FALSE;
        if (desc->FriendlyName.Buffer && desc->FriendlyName.Length > 0) {
            ULONG n = desc->FriendlyName.Length / sizeof(WCHAR);
            if (n > 255u) n = 255u;
            RtlCopyMemory(slot->FriendlyName, desc->FriendlyName.Buffer, n * sizeof(WCHAR));
            slot->FriendlyName[n] = L'\0';
            slot->FriendlyNameChars = n;
        }
    }
    ExFreePoolWithTag(desc, DADA_AUDIO_TAG);
    if (!NT_SUCCESS(st)) {
        TeardownSlot(slot);
        return;
    }

    /* Initial connection status */
    BOOL conn_val = TRUE;
    if (NT_SUCCESS(SendIoctlSync(
            slot->HfpDev, slot->HfpFile, IOCTL_BTHHFP_DEVICE_GET_CONNECTION_STATUS_UPDATE,
            &conn_val, sizeof(conn_val), &conn_val, sizeof(conn_val), 5000u, nullptr))) {
        InterlockedExchange(&slot->Connected, conn_val ? 1 : 0);
    }

    /* Start SCO pump thread */
    HANDLE th = nullptr;
    st = PsCreateSystemThread(&th, THREAD_ALL_ACCESS, nullptr, nullptr, nullptr, HfpScoPumpThreadMain, slot);
    if (NT_SUCCESS(st)) {
        (VOID)ObReferenceObjectByHandle(th, THREAD_ALL_ACCESS, *PsThreadType, KernelMode,
                                        reinterpret_cast<PVOID *>(&slot->PumpThread), nullptr);
        ZwClose(th);
    } else {
        TeardownSlot(slot);
        return;
    }

    /* Build unique subdevice names for this slot */
    WCHAR digit = static_cast<WCHAR>(L'0' + idx);
    const WCHAR kSpkTopo[] = { L'B',L't',L'h',L'S',L'p',L'k',L'T',L'o',L'p',L'o',digit,0 };
    const WCHAR kSpkWave[] = { L'B',L't',L'h',L'S',L'p',L'k',L'W',L'a',L'v',L'e',digit,0 };
    const WCHAR kMicTopo[] = { L'B',L't',L'h',L'M',L'i',L'c',L'T',L'o',L'p',L'o',digit,0 };
    const WCHAR kMicWave[] = { L'B',L't',L'h',L'M',L'i',L'c',L'W',L'a',L'v',L'e',digit,0 };
    RtlCopyMemory(slot->SpkTopoName, kSpkTopo, sizeof(kSpkTopo));
    RtlCopyMemory(slot->SpkWaveName, kSpkWave, sizeof(kSpkWave));
    RtlCopyMemory(slot->MicTopoName, kMicTopo, sizeof(kMicTopo));
    RtlCopyMemory(slot->MicWaveName, kMicWave, sizeof(kMicWave));

    SetTopoFriendlyName(gMgr.Pdo, slot->SpkTopoName, slot->FriendlyName, slot->FriendlyNameChars);
    SetTopoFriendlyName(gMgr.Pdo, slot->MicTopoName, slot->FriendlyName, slot->FriendlyNameChars);

    auto *spk_topo = new HfpTopoMiniport(slot, FALSE);
    auto *spk_wave = new HfpWaveMiniport(slot, FALSE);
    auto *mic_topo = new HfpTopoMiniport(slot, TRUE);
    auto *mic_wave = new HfpWaveMiniport(slot, TRUE);
    if (!spk_topo || !spk_wave || !mic_topo || !mic_wave) {
        if (spk_topo) spk_topo->Release();
        if (spk_wave) spk_wave->Release();
        if (mic_topo) mic_topo->Release();
        if (mic_wave) mic_wave->Release();
        TeardownSlot(slot);
        return;
    }

    /* Keep one ref to topo miniports so we can fire jack-change events */
    spk_topo->AddRef();
    mic_topo->AddRef();
    slot->SpkTopoMini = spk_topo;
    slot->MicTopoMini = mic_topo;

    st = RegisterDynamicSubdevice(gMgr.Fdo, CLSID_PortTopology, slot->SpkTopoName, spk_topo, &slot->SpkTopoPort);
    spk_topo->Release();
    if (NT_SUCCESS(st)) {
        st = RegisterDynamicSubdevice(gMgr.Fdo, CLSID_PortWaveRT, slot->SpkWaveName, spk_wave, &slot->SpkWavePort);
    }
    spk_wave->Release();
    if (NT_SUCCESS(st)) {
        st = PcRegisterPhysicalConnection(gMgr.Fdo, slot->SpkWavePort, 1, slot->SpkTopoPort, 0);
    }
    if (NT_SUCCESS(st)) {
        st = RegisterDynamicSubdevice(gMgr.Fdo, CLSID_PortTopology, slot->MicTopoName, mic_topo, &slot->MicTopoPort);
    }
    mic_topo->Release();
    if (NT_SUCCESS(st)) {
        st = RegisterDynamicSubdevice(gMgr.Fdo, CLSID_PortWaveRT, slot->MicWaveName, mic_wave, &slot->MicWavePort);
    }
    mic_wave->Release();
    if (NT_SUCCESS(st)) {
        st = PcRegisterPhysicalConnection(gMgr.Fdo, slot->MicTopoPort, 1, slot->MicWavePort, 1);
    }

    slot->Registered = TRUE;
    if (!NT_SUCCESS(st)) {
        TeardownSlot(slot);
        return;
    }

    /* Arm async connection status notification */
    slot->ConnIrp = IoAllocateIrp(slot->HfpDev->StackSize, FALSE);
    if (slot->ConnIrp) {
        ArmConnNotification(slot);
    }
}

static VOID HandleRemoval(const WCHAR *sym_str, ULONG chars) {
    for (ULONG i = 0; i < HFP_MAX_SLOTS; i++) {
        if (gMgr.Slots[i].InUse && gMgr.Slots[i].SymLinkChars == chars &&
            RtlCompareMemory(gMgr.Slots[i].SymLink, sym_str, chars * sizeof(WCHAR)) == chars * sizeof(WCHAR)) {
            TeardownSlot(&gMgr.Slots[i]);
            break;
        }
    }
}

static NTSTATUS HfpPnpNotifyCallback(PVOID notify_struct, PVOID ctx) {
    UNREFERENCED_PARAMETER(ctx);
    auto *ev = static_cast<PDEVICE_INTERFACE_CHANGE_NOTIFICATION>(notify_struct);
    if (!ev || !ev->SymbolicLinkName || !ev->SymbolicLinkName->Buffer) return STATUS_SUCCESS;
    BOOLEAN arrival = IsEqualGUIDAligned(ev->Event, kGuidIfArrival);
    BOOLEAN removal = IsEqualGUIDAligned(ev->Event, kGuidIfRemoval);
    if (!arrival && !removal) return STATUS_SUCCESS;

    ULONG chars = ev->SymbolicLinkName->Length / sizeof(WCHAR);
    if (chars == 0 || chars >= 256u) return STATUS_SUCCESS;

    KIRQL irql;
    KeAcquireSpinLock(&gMgr.QueueLock, &irql);
    if (gMgr.QueueCount < HFP_PENDING_MAX) {
        HfpPendingEvent *dst = &gMgr.Queue[gMgr.QueueTail];
        dst->Arrival = arrival;
        dst->Chars = chars;
        RtlCopyMemory(dst->SymLink, ev->SymbolicLinkName->Buffer, chars * sizeof(WCHAR));
        dst->SymLink[chars] = L'\0';
        gMgr.QueueTail = (gMgr.QueueTail + 1u) % HFP_PENDING_MAX;
        gMgr.QueueCount++;
    }
    KeReleaseSpinLock(&gMgr.QueueLock, irql);
    KeSetEvent(&gMgr.WakeEvent, IO_NO_INCREMENT, FALSE);
    return STATUS_SUCCESS;
}

static VOID HfpManagerThreadMain(PVOID ctx) {
    UNREFERENCED_PARAMETER(ctx);
    while (!InterlockedCompareExchange(&gMgr.Stopping, 0, 0)) {
        /* Drain PnP queue */
        for (;;) {
            HfpPendingEvent ev;
            BOOLEAN have = FALSE;
            KIRQL irql;
            KeAcquireSpinLock(&gMgr.QueueLock, &irql);
            if (gMgr.QueueCount > 0u) {
                ev = gMgr.Queue[gMgr.QueueHead];
                gMgr.QueueHead = (gMgr.QueueHead + 1u) % HFP_PENDING_MAX;
                gMgr.QueueCount--;
                have = TRUE;
            }
            KeReleaseSpinLock(&gMgr.QueueLock, irql);
            if (!have) break;
            if (ev.Arrival) HandleArrival(ev.SymLink, ev.Chars);
            else HandleRemoval(ev.SymLink, ev.Chars);
        }

        /* Process completed async connection-status updates */
        for (ULONG i = 0; i < HFP_MAX_SLOTS; i++) {
            HfpSlot *s = &gMgr.Slots[i];
            if (s->InUse && InterlockedExchange(&s->ConnCompleted, 0)) {
                if (NT_SUCCESS(s->ConnIrpStatus)) {
                    LONG next_conn = s->ConnBuf ? 1 : 0;
                    LONG prev_conn = InterlockedExchange(&s->Connected, next_conn);
                    if (prev_conn != next_conn) {
                        if (s->SpkTopoMini) s->SpkTopoMini->SignalJackChange();
                        if (s->MicTopoMini) s->MicTopoMini->SignalJackChange();
                    }
                    if (!InterlockedCompareExchange(&gMgr.Stopping, 0, 0)) {
                        ArmConnNotification(s);
                    }
                }
            }
        }

        LARGE_INTEGER to;
        to.QuadPart = -5000000LL; /* 500 ms periodic wakeup */
        KeWaitForSingleObject(&gMgr.WakeEvent, Executive, KernelMode, FALSE, &to);
    }

    for (ULONG i = 0; i < HFP_MAX_SLOTS; i++) {
        TeardownSlot(&gMgr.Slots[i]);
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

/* ============================================================================
 * Public entry points
 * ============================================================================ */

extern "C" VOID DadaBthHfpGlobalInit(VOID) {
    if (!gMgr.Initialized) {
        KeInitializeMutex(&gMgr.Lock, 0);
        KeInitializeMutex(&gMgr.ProbeLock, 0);
        KeInitializeSpinLock(&gMgr.QueueLock);
        KeInitializeEvent(&gMgr.WakeEvent, SynchronizationEvent, FALSE);
        gMgr.Initialized = TRUE;
    }
}

extern "C" VOID DadaBthHfpAdapterStart(PDEVICE_OBJECT fdo, PDEVICE_OBJECT pdo) {
    DadaBthHfpGlobalInit();
    KeWaitForSingleObject(&gMgr.Lock, Executive, KernelMode, FALSE, nullptr);
    if (!gMgr.Thread) {
        gMgr.Fdo = fdo;
        gMgr.Pdo = pdo;
        InterlockedExchange(&gMgr.Stopping, 0);
        HANDLE th = nullptr;
        if (NT_SUCCESS(PsCreateSystemThread(&th, THREAD_ALL_ACCESS, nullptr, nullptr, nullptr, HfpManagerThreadMain, nullptr))) {
            (VOID)ObReferenceObjectByHandle(th, THREAD_ALL_ACCESS, *PsThreadType, KernelMode,
                                            reinterpret_cast<PVOID *>(&gMgr.Thread), nullptr);
            ZwClose(th);
            (VOID)IoRegisterPlugPlayNotification(
                EventCategoryDeviceInterfaceChange,
                PNPNOTIFY_DEVICE_INTERFACE_INCLUDE_EXISTING_INTERFACES,
                const_cast<GUID *>(&kGuidBthHfpBypass),
                fdo->DriverObject,
                HfpPnpNotifyCallback,
                nullptr,
                &gMgr.PnpNotify
            );
        }
    }
    KeReleaseMutex(&gMgr.Lock, FALSE);
}

extern "C" VOID DadaBthHfpAdapterStop(PDEVICE_OBJECT fdo) {
    UNREFERENCED_PARAMETER(fdo);
    if (!gMgr.Initialized) return;
    KeWaitForSingleObject(&gMgr.Lock, Executive, KernelMode, FALSE, nullptr);
    if (gMgr.PnpNotify) {
        (VOID)IoUnregisterPlugPlayNotificationEx(gMgr.PnpNotify);
        gMgr.PnpNotify = nullptr;
    }
    if (gMgr.Thread) {
        InterlockedExchange(&gMgr.Stopping, 1);
        KeSetEvent(&gMgr.WakeEvent, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(gMgr.Thread, Executive, KernelMode, FALSE, nullptr);
        ObDereferenceObject(gMgr.Thread);
        gMgr.Thread = nullptr;
    }
    gMgr.Pdo = nullptr;
    gMgr.Fdo = nullptr;
    KeReleaseMutex(&gMgr.Lock, FALSE);
}

extern "C" VOID DadaBthHfpGlobalShutdown(VOID) {
    DadaBthHfpAdapterStop(nullptr);
    if (gMgr.Initialized) {
        KeWaitForSingleObject(&gMgr.ProbeLock, Executive, KernelMode, FALSE, nullptr);
        if (gMgr.ProbeFile) {
            ObDereferenceObject(gMgr.ProbeFile);
            gMgr.ProbeFile = nullptr;
            gMgr.ProbeDev = nullptr;
        }
        KeReleaseMutex(&gMgr.ProbeLock, FALSE);
    }
}

extern "C" NTSTATUS DadaBthHfpHandleProbeIoctl(
    const DADA_BT_SCO_HFP_PROBE_REQ *req_in,
    DADA_BT_SCO_HFP_PROBE_RESP *resp
) {
    DadaBthHfpGlobalInit();
    DADA_BT_SCO_HFP_PROBE_REQ req = *req_in;
    RtlZeroMemory(resp, sizeof(*resp));

    /* Action == 0: instant read-only snapshot of active HFP slot 0 */
    if (req.Action == 0u) {
        HfpSlot *s = &gMgr.Slots[0];
        resp->OpenStatus = static_cast<int>(s->DiagAllocStatus);
        resp->DescStatus = static_cast<int>((s->DiagAllocCalls << 16) | (s->DiagNewStreamCalls & 0xffffu));
        resp->Connected = InterlockedCompareExchange(&s->Connected, 0, 0) ? 1u : 0u;
        resp->CodecId = s->DiagAllocReqArg;
        resp->SupportsVolume = s->DiagAllocCountArg;
        resp->SupportsNrec = (s->DiagStateCalls << 16) | (s->DiagLastState & 0xffffu);
        resp->CapsStatus = static_cast<int>(s->StreamOpenCount);
        resp->ConnStatusIoctl = static_cast<int>(s->ScoRxBytesTotal);
        resp->CodecStatus = static_cast<int>(s->ScoTxBytesTotal);
        resp->ActionStatus = static_cast<int>(s->DiagLastFailStatus);
        ULONG n = s->FriendlyNameChars < 63u ? s->FriendlyNameChars : 63u;
        if (n > 0u) {
            RtlCopyMemory(resp->FriendlyName, s->FriendlyName, n * sizeof(WCHAR));
            resp->FriendlyNameChars = n;
        }
        return STATUS_SUCCESS;
    }
    /* Action == 4: directly open SCO stream on active Slot 0 (uses already-open HfpFile) */
    if (req.Action == 4u) {
        HfpSlot *s = &gMgr.Slots[0];
        resp->ActionStatus = s->InUse ? static_cast<int>(HfpStreamStart(s, TRUE))
                                      : static_cast<int>(STATUS_DEVICE_NOT_CONNECTED);
        resp->Connected = InterlockedCompareExchange(&s->Connected, 0, 0) ? 1u : 0u;
        return STATUS_SUCCESS;
    }
    /* Action == 5: directly close SCO stream on active Slot 0 */
    if (req.Action == 5u) {
        HfpSlot *s = &gMgr.Slots[0];
        if (s->InUse) HfpStreamStop(s, TRUE);
        resp->ActionStatus = STATUS_SUCCESS;
        return STATUS_SUCCESS;
    }

    KeWaitForSingleObject(&gMgr.ProbeLock, Executive, KernelMode, FALSE, nullptr);
    if (req.Action == 3u) {
        if (gMgr.ProbeFile && gMgr.ProbeDev) {
            resp->ActionStatus = static_cast<int>(SendIoctlSync(
                gMgr.ProbeDev, gMgr.ProbeFile, IOCTL_BTHHFP_STREAM_CLOSE,
                nullptr, 0, nullptr, 0, 5000u, nullptr
            ));
            ObDereferenceObject(gMgr.ProbeFile);
            gMgr.ProbeFile = nullptr;
            gMgr.ProbeDev = nullptr;
        } else {
            resp->ActionStatus = static_cast<int>(STATUS_DEVICE_NOT_CONNECTED);
        }
        KeReleaseMutex(&gMgr.ProbeLock, FALSE);
        return STATUS_SUCCESS;
    }

    if (req.SymLinkChars == 0u || req.SymLinkChars >= 256u) {
        KeReleaseMutex(&gMgr.ProbeLock, FALSE);
        return STATUS_INVALID_PARAMETER;
    }

    if (!gMgr.ProbeFile) {
        WCHAR link_buf[256];
        RtlZeroMemory(link_buf, sizeof(link_buf));
        RtlCopyMemory(link_buf, req.SymLink, req.SymLinkChars * sizeof(WCHAR));
        UNICODE_STRING sym;
        sym.Buffer = link_buf;
        sym.Length = static_cast<USHORT>(req.SymLinkChars * sizeof(WCHAR));
        sym.MaximumLength = sizeof(link_buf);
        NTSTATUS ost = IoGetDeviceObjectPointer(&sym, STANDARD_RIGHTS_ALL, &gMgr.ProbeFile, &gMgr.ProbeDev);
        resp->OpenStatus = static_cast<int>(ost);
        if (!NT_SUCCESS(ost)) {
            gMgr.ProbeFile = nullptr;
            gMgr.ProbeDev = nullptr;
            KeReleaseMutex(&gMgr.ProbeLock, FALSE);
            return STATUS_SUCCESS;
        }
    }

    BTHHFP_AUDIO_DEVICE_CAPABILTIES caps;
    BTHHFP_AUDIO_DEVICE_CAPABILTIES_INIT(&caps);
    caps.Supports16kHzSampling = req.Supports16kHz ? TRUE : FALSE;
    resp->CapsStatus = static_cast<int>(SendIoctlSync(
        gMgr.ProbeDev, gMgr.ProbeFile, IOCTL_BTHHFP_DEVICE_INDICATE_AUDIO_DEVICE_CAPABILITIES,
        &caps, sizeof(caps), nullptr, 0, 5000u, nullptr
    ));

    ULONG_PTR desc_need = 0;
    NTSTATUS dst = SendIoctlSync(
        gMgr.ProbeDev, gMgr.ProbeFile, IOCTL_BTHHFP_DEVICE_GET_DESCRIPTOR2,
        nullptr, 0, nullptr, 0, 5000u, &desc_need
    );
    if (dst == STATUS_BUFFER_TOO_SMALL && desc_need >= sizeof(BTHHFP_DESCRIPTOR2) && desc_need <= 4096u) {
        auto *desc = static_cast<PBTHHFP_DESCRIPTOR2>(
            ExAllocatePool2(POOL_FLAG_NON_PAGED, desc_need, DADA_AUDIO_TAG)
        );
        if (desc) {
            dst = SendIoctlSync(
                gMgr.ProbeDev, gMgr.ProbeFile, IOCTL_BTHHFP_DEVICE_GET_DESCRIPTOR2,
                nullptr, 0, desc, static_cast<ULONG>(desc_need), 5000u, nullptr
            );
            if (NT_SUCCESS(dst)) {
                resp->SupportsVolume = desc->SupportsVolume ? 1u : 0u;
                resp->SupportsNrec = desc->SupportsNREC ? 1u : 0u;
                if (desc->FriendlyName.Buffer && desc->FriendlyName.Length > 0) {
                    ULONG chars = desc->FriendlyName.Length / sizeof(WCHAR);
                    if (chars > 63u) chars = 63u;
                    RtlCopyMemory(resp->FriendlyName, desc->FriendlyName.Buffer, chars * sizeof(WCHAR));
                    resp->FriendlyNameChars = chars;
                }
            }
            ExFreePoolWithTag(desc, DADA_AUDIO_TAG);
        } else {
            dst = STATUS_INSUFFICIENT_RESOURCES;
        }
    }
    resp->DescStatus = static_cast<int>(dst);

    BOOL conn_val = TRUE;
    resp->ConnStatusIoctl = static_cast<int>(SendIoctlSync(
        gMgr.ProbeDev, gMgr.ProbeFile, IOCTL_BTHHFP_DEVICE_GET_CONNECTION_STATUS_UPDATE,
        &conn_val, sizeof(conn_val), &conn_val, sizeof(conn_val), 5000u, nullptr
    ));
    resp->Connected = conn_val ? 1u : 0u;

    if (conn_val) {
        HFP_BYPASS_CODEC_ID_VERSION cver = REQ_HFP_BYPASS_CODEC_ID_V1;
        HFP_BYPASS_CODEC_ID_V1 cid;
        cid.CodecId = 0;
        resp->CodecStatus = static_cast<int>(SendIoctlSync(
            gMgr.ProbeDev, gMgr.ProbeFile, IOCTL_BTHHFP_DEVICE_GET_CODEC_ID,
            &cver, sizeof(cver), &cid, sizeof(cid), 5000u, nullptr
        ));
        resp->CodecId = cid.CodecId;
    }

    if (req.Action == 2u) {
        resp->ActionStatus = static_cast<int>(SendIoctlSync(
            gMgr.ProbeDev, gMgr.ProbeFile, IOCTL_BTHHFP_STREAM_OPEN,
            nullptr, 0, nullptr, 0, 10000u, nullptr
        ));
    } else {
        ObDereferenceObject(gMgr.ProbeFile);
        gMgr.ProbeFile = nullptr;
        gMgr.ProbeDev = nullptr;
    }

    KeReleaseMutex(&gMgr.ProbeLock, FALSE);
    return STATUS_SUCCESS;
}

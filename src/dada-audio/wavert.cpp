/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <initguid.h>
#include <portcls.h>
#include <ksmedia.h>
#include "dada_audio_km.h"

extern "C" void __security_init_cookie(void);
extern "C" NTKERNELAPI BOOLEAN SeSinglePrivilegeCheck(LUID PrivilegeValue, KPROCESSOR_MODE PreviousMode);

void *operator new(size_t size) {
    return ExAllocatePool2(POOL_FLAG_NON_PAGED, size ? size : 1, DADA_AUDIO_TAG);
}
void operator delete(void *ptr) noexcept {
    if (ptr) ExFreePoolWithTag(ptr, DADA_AUDIO_TAG);
}
void operator delete(void *ptr, size_t) noexcept {
    operator delete(ptr);
}

static PDEVICE_OBJECT gDiagDevice = nullptr;
static PDEVICE_OBJECT gPdo = nullptr;
static PDADA_AUDIO_DEV gActiveDev = nullptr;

static NTSTATUS QueryInterfaceHelper(PUNKNOWN obj, REFIID req, REFIID type, REFIID base, PVOID *out) {
    *out = nullptr;
    if (!IsEqualGUIDAligned(req, IID_IUnknown) &&
        !IsEqualGUIDAligned(req, type) &&
        !IsEqualGUIDAligned(req, base)) {
        return STATUS_NOINTERFACE;
    }
    *out = obj;
    obj->AddRef();
    return STATUS_SUCCESS;
}

static KSDATARANGE_AUDIO gPcmRange = {
    {
        sizeof(KSDATARANGE_AUDIO), 0, DADA_AUDIO_FRAME_BYTES, 0,
        STATICGUIDOF(KSDATAFORMAT_TYPE_AUDIO),
        STATICGUIDOF(KSDATAFORMAT_SUBTYPE_PCM),
        STATICGUIDOF(KSDATAFORMAT_SPECIFIER_WAVEFORMATEX)
    },
    DADA_AUDIO_CHANNELS,
    DADA_AUDIO_BITS,
    DADA_AUDIO_BITS,
    DADA_AUDIO_SAMPLE_RATE,
    DADA_AUDIO_SAMPLE_RATE
};

static KSDATARANGE gAnalogRange = {
    sizeof(KSDATARANGE), 0, 0, 0,
    STATICGUIDOF(KSDATAFORMAT_TYPE_AUDIO),
    STATICGUIDOF(KSDATAFORMAT_SUBTYPE_ANALOG),
    STATICGUIDOF(KSDATAFORMAT_SPECIFIER_NONE)
};

static PKSDATARANGE gPcmRanges[] = { reinterpret_cast<PKSDATARANGE>(&gPcmRange) };
static PKSDATARANGE gAnalogRanges[] = { &gAnalogRange };

static KSDATAFORMAT_WAVEFORMATEXTENSIBLE gPcmFormat = {
    {
        sizeof(KSDATAFORMAT_WAVEFORMATEXTENSIBLE), 0, DADA_AUDIO_FRAME_BYTES, 0,
        STATICGUIDOF(KSDATAFORMAT_TYPE_AUDIO),
        STATICGUIDOF(KSDATAFORMAT_SUBTYPE_PCM),
        STATICGUIDOF(KSDATAFORMAT_SPECIFIER_WAVEFORMATEX)
    },
    {
        {
            WAVE_FORMAT_EXTENSIBLE,
            DADA_AUDIO_CHANNELS,
            DADA_AUDIO_SAMPLE_RATE,
            DADA_AUDIO_SAMPLE_RATE * DADA_AUDIO_FRAME_BYTES,
            DADA_AUDIO_FRAME_BYTES,
            DADA_AUDIO_BITS,
            22
        },
        { DADA_AUDIO_BITS },
        KSAUDIO_SPEAKER_STEREO,
        STATICGUIDOF(KSDATAFORMAT_SUBTYPE_PCM)
    }
};

static NTSTATUS ValidateWaveFormat(PKSDATAFORMAT fmt) {
    if (!fmt || fmt->FormatSize < sizeof(KSDATAFORMAT_WAVEFORMATEX) ||
        !IsEqualGUIDAligned(fmt->MajorFormat, KSDATAFORMAT_TYPE_AUDIO) ||
        !IsEqualGUIDAligned(fmt->SubFormat, KSDATAFORMAT_SUBTYPE_PCM) ||
        !IsEqualGUIDAligned(fmt->Specifier, KSDATAFORMAT_SPECIFIER_WAVEFORMATEX)) {
        return STATUS_NO_MATCH;
    }
    auto *wf = &reinterpret_cast<PKSDATAFORMAT_WAVEFORMATEX>(fmt)->WaveFormatEx;
    if (wf->nChannels != DADA_AUDIO_CHANNELS ||
        wf->nSamplesPerSec != DADA_AUDIO_SAMPLE_RATE ||
        wf->wBitsPerSample != DADA_AUDIO_BITS ||
        wf->nBlockAlign != DADA_AUDIO_FRAME_BYTES ||
        wf->nAvgBytesPerSec != DADA_AUDIO_SAMPLE_RATE * DADA_AUDIO_FRAME_BYTES) {
        return STATUS_NO_MATCH;
    }
    if (wf->wFormatTag == WAVE_FORMAT_PCM) return STATUS_SUCCESS;
    if (wf->wFormatTag != WAVE_FORMAT_EXTENSIBLE || wf->cbSize < 22 || fmt->FormatSize < sizeof(gPcmFormat)) {
        return STATUS_NO_MATCH;
    }
    auto *ext = reinterpret_cast<PWAVEFORMATEXTENSIBLE>(wf);
    return ext->Samples.wValidBitsPerSample == DADA_AUDIO_BITS &&
           ext->dwChannelMask == KSAUDIO_SPEAKER_STEREO &&
           IsEqualGUIDAligned(ext->SubFormat, KSDATAFORMAT_SUBTYPE_PCM)
           ? STATUS_SUCCESS : STATUS_NO_MATCH;
}

static NTSTATUS HandleJackProperty(PPCPROPERTY_REQUEST req, ULONG expected_pin) {
    if (req->InstanceSize < sizeof(ULONG) || *static_cast<ULONG *>(req->Instance) != expected_pin) {
        return STATUS_INVALID_PARAMETER;
    }
    if (req->Verb & KSPROPERTY_TYPE_BASICSUPPORT) {
        if (req->ValueSize < sizeof(ULONG)) return STATUS_BUFFER_TOO_SMALL;
        *static_cast<ULONG *>(req->Value) = KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_BASICSUPPORT;
        req->ValueSize = sizeof(ULONG);
        return STATUS_SUCCESS;
    }
    ULONG needed = sizeof(KSMULTIPLE_ITEM) + sizeof(KSJACK_DESCRIPTION);
    if (!req->ValueSize) {
        req->ValueSize = needed;
        return STATUS_BUFFER_OVERFLOW;
    }
    if (req->ValueSize < needed) return STATUS_BUFFER_TOO_SMALL;
    auto *multi = static_cast<PKSMULTIPLE_ITEM>(req->Value);
    multi->Size = needed;
    multi->Count = 1;
    auto *jack = reinterpret_cast<PKSJACK_DESCRIPTION>(multi + 1);
    RtlZeroMemory(jack, sizeof(*jack));
    jack->ChannelMapping = KSAUDIO_SPEAKER_STEREO;
    jack->ConnectionType = eConnTypeUnknown;
    jack->GeoLocation = eGeoLocNotApplicable;
    jack->GenLocation = eGenLocInternal;
    jack->PortConnection = ePortConnIntegratedDevice;
    jack->IsConnected = TRUE;
    req->ValueSize = needed;
    return STATUS_SUCCESS;
}

static NTSTATUS VolumePropertyHandler(PPCPROPERTY_REQUEST req);
static NTSTATUS SpeakerJackHandler(PPCPROPERTY_REQUEST req) { return HandleJackProperty(req, 1u); }
static NTSTATUS MicJackHandler(PPCPROPERTY_REQUEST req) { return HandleJackProperty(req, 0u); }

static constexpr ULONG kVolAccess = KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_SET | KSPROPERTY_TYPE_BASICSUPPORT;
static PCPROPERTY_ITEM gVolItems[] = {
    { &KSPROPSETID_Audio, KSPROPERTY_AUDIO_VOLUMELEVEL, kVolAccess, VolumePropertyHandler }
};
static PCPROPERTY_ITEM gMuteItems[] = {
    { &KSPROPSETID_Audio, KSPROPERTY_AUDIO_MUTE, kVolAccess, VolumePropertyHandler }
};
DEFINE_PCAUTOMATION_TABLE_PROP(gVolAutomation, gVolItems);
DEFINE_PCAUTOMATION_TABLE_PROP(gMuteAutomation, gMuteItems);

static PCPROPERTY_ITEM gSpkJackItems[] = {
    { &KSPROPSETID_Jack, KSPROPERTY_JACK_DESCRIPTION, KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_BASICSUPPORT, SpeakerJackHandler }
};
static PCPROPERTY_ITEM gMicJackItems[] = {
    { &KSPROPSETID_Jack, KSPROPERTY_JACK_DESCRIPTION, KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_BASICSUPPORT, MicJackHandler }
};
DEFINE_PCAUTOMATION_TABLE_PROP(gSpkJackAutomation, gSpkJackItems);
DEFINE_PCAUTOMATION_TABLE_PROP(gMicJackAutomation, gMicJackItems);

static PCNODE_DESCRIPTOR gSpkTopoNodes[] = {
    { 0, &gVolAutomation, &KSNODETYPE_VOLUME, nullptr },
    { 0, &gMuteAutomation, &KSNODETYPE_MUTE, nullptr }
};

static PCPIN_DESCRIPTOR gRenderWavePins[] = {
    { 1, 1, 0, nullptr, { 0, nullptr, 0, nullptr, 1, gPcmRanges, KSPIN_DATAFLOW_IN, KSPIN_COMMUNICATION_SINK, &KSCATEGORY_AUDIO, nullptr, 0 } },
    { 0, 0, 0, nullptr, { 0, nullptr, 0, nullptr, 1, gAnalogRanges, KSPIN_DATAFLOW_OUT, KSPIN_COMMUNICATION_NONE, &KSCATEGORY_AUDIO, nullptr, 0 } }
};
static PCNODE_DESCRIPTOR gRenderWaveNodes[] = { { 0, nullptr, &KSNODETYPE_DAC, nullptr } };
static PCCONNECTION_DESCRIPTOR gRenderWaveConns[] = { { PCFILTER_NODE, 0, 0, 1 }, { 0, 0, PCFILTER_NODE, 1 } };
static PCFILTER_DESCRIPTOR gRenderWaveFilter = {
    0, nullptr, sizeof(PCPIN_DESCRIPTOR), 2, gRenderWavePins,
    sizeof(PCNODE_DESCRIPTOR), 1, gRenderWaveNodes, 2, gRenderWaveConns, 0, nullptr
};

static PCPIN_DESCRIPTOR gSpkTopoPins[] = {
    { 0, 0, 0, nullptr, { 0, nullptr, 0, nullptr, 1, gAnalogRanges, KSPIN_DATAFLOW_IN, KSPIN_COMMUNICATION_NONE, &KSCATEGORY_AUDIO, nullptr, 0 } },
    { 0, 0, 0, nullptr, { 0, nullptr, 0, nullptr, 1, gAnalogRanges, KSPIN_DATAFLOW_OUT, KSPIN_COMMUNICATION_NONE, &KSNODETYPE_SPEAKER, nullptr, 0 } }
};
static PCCONNECTION_DESCRIPTOR gSpkTopoConns[] = {
    { PCFILTER_NODE, 0, 0, 1 }, { 0, 0, 1, 1 }, { 1, 0, PCFILTER_NODE, 1 }
};
static PCFILTER_DESCRIPTOR gSpkTopoFilter = {
    0, &gSpkJackAutomation, sizeof(PCPIN_DESCRIPTOR), 2, gSpkTopoPins,
    sizeof(PCNODE_DESCRIPTOR), 2, gSpkTopoNodes, 3, gSpkTopoConns, 0, nullptr
};

static PCPIN_DESCRIPTOR gCaptureWavePins[] = {
    { 1, 1, 0, nullptr, { 0, nullptr, 0, nullptr, 1, gPcmRanges, KSPIN_DATAFLOW_OUT, KSPIN_COMMUNICATION_SINK, &KSCATEGORY_AUDIO, nullptr, 0 } },
    { 0, 0, 0, nullptr, { 0, nullptr, 0, nullptr, 1, gAnalogRanges, KSPIN_DATAFLOW_IN, KSPIN_COMMUNICATION_NONE, &KSCATEGORY_AUDIO, nullptr, 0 } }
};
static PCNODE_DESCRIPTOR gCaptureWaveNodes[] = { { 0, nullptr, &KSNODETYPE_ADC, nullptr } };
static PCCONNECTION_DESCRIPTOR gCaptureWaveConns[] = { { PCFILTER_NODE, 1, 0, 1 }, { 0, 0, PCFILTER_NODE, 0 } };
static PCFILTER_DESCRIPTOR gCaptureWaveFilter = {
    0, nullptr, sizeof(PCPIN_DESCRIPTOR), 2, gCaptureWavePins,
    sizeof(PCNODE_DESCRIPTOR), 1, gCaptureWaveNodes, 2, gCaptureWaveConns, 0, nullptr
};

static PCPIN_DESCRIPTOR gMicTopoPins[] = {
    { 0, 0, 0, nullptr, { 0, nullptr, 0, nullptr, 1, gAnalogRanges, KSPIN_DATAFLOW_IN, KSPIN_COMMUNICATION_NONE, &KSNODETYPE_MICROPHONE, nullptr, 0 } },
    { 0, 0, 0, nullptr, { 0, nullptr, 0, nullptr, 1, gAnalogRanges, KSPIN_DATAFLOW_OUT, KSPIN_COMMUNICATION_NONE, &KSCATEGORY_AUDIO, nullptr, 0 } }
};
static PCCONNECTION_DESCRIPTOR gMicTopoConns[] = { { PCFILTER_NODE, 0, PCFILTER_NODE, 1 } };
static PCFILTER_DESCRIPTOR gMicTopoFilter = {
    0, &gMicJackAutomation, sizeof(PCPIN_DESCRIPTOR), 2, gMicTopoPins,
    0, 0, nullptr, 1, gMicTopoConns, 0, nullptr
};

class DadaWaveStream final : public IMiniportWaveRTStreamNotification {
    LONG mRef = 1;
    PDADA_AUDIO_DEV mDev;
    PDADA_PCM_STREAM mPcm;
    BOOLEAN mCapture;
    PPORTWAVERTSTREAM mPort;
    PMDL mMdl = nullptr;
    KSSTATE mState = KSSTATE_STOP;

public:
    DadaWaveStream(PDADA_AUDIO_DEV dev, PPORTWAVERTSTREAM port, BOOLEAN capture)
        : mDev(dev), mPcm(&dev->Stream[capture ? 1 : 0]), mCapture(capture), mPort(port) {
        mPort->AddRef();
    }
    ~DadaWaveStream() {
        if (mMdl) FreeAudioBuffer(mMdl, mPcm->PcmSize);
        KIRQL irql;
        KeAcquireSpinLock(&mPcm->NotifyLock, &irql);
        mPcm->NotifyEvent = nullptr;
        KeReleaseSpinLock(&mPcm->NotifyLock, irql);
        mPort->Release();
        InterlockedExchange(&mPcm->StreamAllocated, 0);
    }

    STDMETHODIMP QueryInterface(REFIID iid, PVOID *out) override {
        return QueryInterfaceHelper(this, iid, IID_IMiniportWaveRTStreamNotification, IID_IMiniportWaveRTStream, out);
    }
    STDMETHODIMP_(ULONG) AddRef() override { return InterlockedIncrement(&mRef); }
    STDMETHODIMP_(ULONG) Release() override {
        ULONG r = InterlockedDecrement(&mRef);
        if (!r) delete this;
        return r;
    }
    STDMETHODIMP SetFormat(PKSDATAFORMAT fmt) override {
        return mState == KSSTATE_STOP ? ValidateWaveFormat(fmt) : STATUS_INVALID_DEVICE_STATE;
    }
    STDMETHODIMP SetState(KSSTATE next) override {
        if (next > KSSTATE_RUN) return STATUS_INVALID_PARAMETER;
        NTSTATUS st = STATUS_SUCCESS;
        if (next == KSSTATE_RUN) {
            st = DadaAudioStreamStart(mDev, mCapture);
        } else if (mState == KSSTATE_RUN) {
            DadaAudioStreamStop(mDev, mCapture);
        }
        if (next == KSSTATE_STOP) {
            InterlockedExchange(&mPcm->Offset, 0);
            InterlockedExchange64(&mPcm->TransferredBytes, 0);
        }
        if (NT_SUCCESS(st)) mState = next;
        return st;
    }
    STDMETHODIMP GetPosition(PKSAUDIO_POSITION pos) override {
        if (!mPcm->PcmSize) return STATUS_INVALID_DEVICE_STATE;
        if (!NT_SUCCESS(mPcm->Status) && mState == KSSTATE_RUN) return mPcm->Status;
        pos->PlayOffset = static_cast<ULONGLONG>(InterlockedCompareExchange64(&mPcm->TransferredBytes, 0, 0)) % mPcm->PcmSize;
        pos->WriteOffset = mCapture ? pos->PlayOffset : static_cast<ULONGLONG>(InterlockedCompareExchange(&mPcm->Offset, 0, 0));
        return STATUS_SUCCESS;
    }
    STDMETHODIMP AllocateAudioBuffer(ULONG req, PMDL *mdl, ULONG *actual, ULONG *off, MEMORY_CACHING_TYPE *cache) override {
        return AllocateBufferWithNotification(0, req, mdl, actual, off, cache);
    }
    STDMETHODIMP AllocateBufferWithNotification(
        ULONG count,
        ULONG req,
        PMDL *mdl,
        ULONG *actual,
        ULONG *off,
        MEMORY_CACHING_TYPE *cache
    ) override {
        if (mMdl || !req || count > 2 || req > 1024 * 1024) return STATUS_INVALID_PARAMETER;
        ULONG unit = DADA_AUDIO_PERIOD_BYTES * 2u;
        ULONG min_sz = (DADA_AUDIO_PCM_BUFFERS + 1u) * unit;
        ULONG sz = ((req + unit - 1u) / unit) * unit;
        if (sz < min_sz) sz = min_sz;
        PHYSICAL_ADDRESS high;
        high.QuadPart = MAXLONGLONG;
        mMdl = mPort->AllocatePagesForMdl(high, sz);
        if (!mMdl) return STATUS_INSUFFICIENT_RESOURCES;
        mPcm->Pcm = static_cast<PUCHAR>(mPort->MapAllocatedPages(mMdl, MmCached));
        if (!mPcm->Pcm) {
            mPort->FreePagesFromMdl(mMdl);
            mMdl = nullptr;
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        RtlZeroMemory(mPcm->Pcm, sz);
        mPcm->PcmSize = sz;
        mPcm->NotifyBytes = count ? (sz / count) : 0u;
        *mdl = mMdl;
        *actual = sz;
        *off = 0u;
        *cache = MmCached;
        return STATUS_SUCCESS;
    }
    STDMETHODIMP_(VOID) FreeAudioBuffer(PMDL mdl, ULONG sz) override {
        UNREFERENCED_PARAMETER(sz);
        if (!mdl || mdl != mMdl) return;
        DadaAudioStreamStop(mDev, mCapture);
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
        lat->FifoSize = mCapture ? 0u : DADA_AUDIO_PCM_BUFFERS * DADA_AUDIO_PERIOD_BYTES;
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

class DadaWaveMiniport final : public IMiniportWaveRT {
    LONG mRef = 1;
    PDADA_AUDIO_DEV mDev;
    BOOLEAN mCapture;

public:
    DadaWaveMiniport(PDADA_AUDIO_DEV dev, BOOLEAN capture) : mDev(dev), mCapture(capture) {}
    STDMETHODIMP QueryInterface(REFIID iid, PVOID *out) override {
        return QueryInterfaceHelper(this, iid, IID_IMiniportWaveRT, IID_IMiniport, out);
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
        *desc = mCapture ? &gCaptureWaveFilter : &gRenderWaveFilter;
        return STATUS_SUCCESS;
    }
    STDMETHODIMP DataRangeIntersection(
        ULONG pin,
        PKSDATARANGE range,
        PKSDATARANGE match,
        ULONG out_size,
        PVOID out_fmt,
        PULONG needed
    ) override {
        UNREFERENCED_PARAMETER(match);
        if (pin != 0 || range->FormatSize < sizeof(KSDATARANGE_AUDIO)) return STATUS_NO_MATCH;
        auto *aud = reinterpret_cast<PKSDATARANGE_AUDIO>(range);
        if (aud->MaximumChannels < DADA_AUDIO_CHANNELS ||
            aud->MinimumBitsPerSample > DADA_AUDIO_BITS ||
            aud->MaximumBitsPerSample < DADA_AUDIO_BITS ||
            aud->MinimumSampleFrequency > DADA_AUDIO_SAMPLE_RATE ||
            aud->MaximumSampleFrequency < DADA_AUDIO_SAMPLE_RATE) {
            return STATUS_NO_MATCH;
        }
        *needed = sizeof(gPcmFormat);
        if (!out_size) return STATUS_BUFFER_OVERFLOW;
        if (out_size < sizeof(gPcmFormat)) return STATUS_BUFFER_TOO_SMALL;
        RtlCopyMemory(out_fmt, &gPcmFormat, sizeof(gPcmFormat));
        return STATUS_SUCCESS;
    }
    STDMETHODIMP NewStream(
        PMINIPORTWAVERTSTREAM *out_stream,
        PPORTWAVERTSTREAM port,
        ULONG pin,
        BOOLEAN input,
        PKSDATAFORMAT fmt
    ) override {
        *out_stream = nullptr;
        if (pin != 0 || input != mCapture || !NT_SUCCESS(ValidateWaveFormat(fmt))) {
            return STATUS_INVALID_PARAMETER;
        }
        PDADA_PCM_STREAM slot = &mDev->Stream[mCapture ? 1 : 0];
        if (InterlockedCompareExchange(&slot->StreamAllocated, 1, 0) != 0) {
            return STATUS_DEVICE_BUSY;
        }
        auto *created = new DadaWaveStream(mDev, port, mCapture);
        if (!created) {
            InterlockedExchange(&slot->StreamAllocated, 0);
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
        desc->MaximumLength = 1024 * 1024;
        return STATUS_SUCCESS;
    }
};

class DadaTopologyMiniport final : public IMiniportTopology {
    LONG mRef = 1;
    BOOLEAN mCapture;

public:
    PDADA_AUDIO_DEV Dev;
    DadaTopologyMiniport(PDADA_AUDIO_DEV dev, BOOLEAN capture) : mCapture(capture), Dev(dev) {}
    STDMETHODIMP QueryInterface(REFIID iid, PVOID *out) override {
        return QueryInterfaceHelper(this, iid, IID_IMiniportTopology, IID_IMiniport, out);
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
        UNREFERENCED_PARAMETER(port);
        return STATUS_SUCCESS;
    }
    STDMETHODIMP GetDescription(PPCFILTER_DESCRIPTOR *desc) override {
        *desc = mCapture ? &gMicTopoFilter : &gSpkTopoFilter;
        return STATUS_SUCCESS;
    }
    STDMETHODIMP DataRangeIntersection(ULONG, PKSDATARANGE, PKSDATARANGE, ULONG, PVOID, PULONG) override {
        return STATUS_NOT_IMPLEMENTED;
    }
};

static NTSTATUS VolumePropertyHandler(PPCPROPERTY_REQUEST req) {
    BOOLEAN is_mute = (req->PropertyItem->Id == KSPROPERTY_AUDIO_MUTE);
    ULONG full = sizeof(KSPROPERTY_DESCRIPTION) + sizeof(KSPROPERTY_MEMBERSHEADER) + 2u * sizeof(KSPROPERTY_STEPPING_LONG);
    if (req->Verb & KSPROPERTY_TYPE_BASICSUPPORT) {
        if (req->ValueSize < sizeof(ULONG)) return STATUS_BUFFER_TOO_SMALL;
        if (req->ValueSize < sizeof(KSPROPERTY_DESCRIPTION)) {
            *static_cast<ULONG *>(req->Value) = kVolAccess;
            req->ValueSize = sizeof(ULONG);
            return STATUS_SUCCESS;
        }
        auto *desc = static_cast<PKSPROPERTY_DESCRIPTION>(req->Value);
        RtlZeroMemory(desc, sizeof(*desc));
        desc->AccessFlags = kVolAccess;
        desc->DescriptionSize = full;
        desc->PropTypeSet.Set = KSPROPTYPESETID_General;
        desc->PropTypeSet.Id = is_mute ? VT_BOOL : VT_I4;
        desc->MembersListCount = 1;
        if (req->ValueSize >= full) {
            auto *mem = reinterpret_cast<PKSPROPERTY_MEMBERSHEADER>(desc + 1);
            *mem = { KSPROPERTY_MEMBER_STEPPEDRANGES, sizeof(KSPROPERTY_STEPPING_LONG), 2, KSPROPERTY_MEMBER_FLAG_BASICSUPPORT_MULTICHANNEL };
            auto *rng = reinterpret_cast<PKSPROPERTY_STEPPING_LONG>(mem + 1);
            for (ULONG i = 0; i < 2u; i++) {
                rng[i].SteppingDelta = is_mute ? 1 : DADA_VOLUME_STEP;
                rng[i].Reserved = 0;
                rng[i].Bounds.SignedMinimum = is_mute ? 0 : DADA_VOLUME_MIN;
                rng[i].Bounds.SignedMaximum = is_mute ? 1 : 0;
            }
            req->ValueSize = full;
        } else {
            req->ValueSize = sizeof(*desc);
        }
        return STATUS_SUCCESS;
    }

    if (req->InstanceSize < sizeof(ULONG)) return STATUS_INVALID_PARAMETER;
    ULONG ch = *static_cast<ULONG *>(req->Instance);
    if (ch > 1u && ch != static_cast<ULONG>(-1)) return STATUS_INVALID_PARAMETER;
    if (!req->ValueSize) {
        req->ValueSize = sizeof(LONG);
        return STATUS_BUFFER_OVERFLOW;
    }
    if (req->ValueSize < sizeof(LONG)) return STATUS_BUFFER_TOO_SMALL;

    auto *dev = static_cast<DadaTopologyMiniport *>(req->MajorTarget)->Dev;
    auto *val = static_cast<LONG *>(req->Value);
    volatile LONG *arr = is_mute ? dev->Muted : dev->VolumeDbQ16;

    if (req->Verb & KSPROPERTY_TYPE_GET) {
        *val = InterlockedCompareExchange(&arr[ch == static_cast<ULONG>(-1) ? 0u : ch], 0, 0);
    } else if (req->Verb & KSPROPERTY_TYPE_SET) {
        LONG level = is_mute ? (*val ? 1 : 0) : *val;
        if (!is_mute && (level < DADA_VOLUME_MIN || level > 0)) return STATUS_INVALID_PARAMETER;
        if (!is_mute) {
            level = -((-level + DADA_VOLUME_STEP / 2) / DADA_VOLUME_STEP) * DADA_VOLUME_STEP;
        }
        LONG gain = is_mute ? 0 : DadaAudioDbToGainQ30(level);
        for (ULONG i = 0; i < 2u; i++) {
            if (ch == i || ch == static_cast<ULONG>(-1)) {
                if (!is_mute) InterlockedExchange(&dev->GainQ30[i], gain);
                InterlockedExchange(&arr[i], level);
            }
        }
        LONG v0 = InterlockedCompareExchange(&dev->VolumeDbQ16[0], 0, 0);
        LONG v1 = InterlockedCompareExchange(&dev->VolumeDbQ16[1], 0, 0);
        LONG m0 = InterlockedCompareExchange(&dev->Muted[0], 0, 0);
        LONG m1 = InterlockedCompareExchange(&dev->Muted[1], 0, 0);
        ULONG lim = QH_VOLUME_READY;
        if ((m0 && m1) || (v0 <= DADA_VOLUME_MIN && v1 <= DADA_VOLUME_MIN)) lim |= QH_VOLUME_MIN;
        if ((!m0 && v0 >= 0) || (!m1 && v1 >= 0)) lim |= QH_VOLUME_MAX;
        InterlockedExchange(&dev->VolumeLimits, static_cast<LONG>(lim));
    } else {
        return STATUS_INVALID_DEVICE_REQUEST;
    }
    req->ValueSize = sizeof(LONG);
    return STATUS_SUCCESS;
}

struct DadaDeviceExtension {
    UCHAR PortClassData[PORT_CLASS_DEVICE_EXTENSION_SIZE];
    DADA_AUDIO_DEV Dev;
};

static PDADA_AUDIO_DEV GetDev(PDEVICE_OBJECT dev_obj) {
    return &static_cast<DadaDeviceExtension *>(dev_obj->DeviceExtension)->Dev;
}

static void DestroyDiagDevice(void) {
    if (gDiagDevice) {
        UNICODE_STRING sym;
        RtlInitUnicodeString(&sym, L"\\DosDevices\\DadaAudioDiag");
        (VOID)IoDeleteSymbolicLink(&sym);
        IoDeleteDevice(gDiagDevice);
        gDiagDevice = nullptr;
    }
}

static void CreateDiagDevice(PDRIVER_OBJECT driver) {
    if (gDiagDevice) return;
    UNICODE_STRING nt_name, sym;
    RtlInitUnicodeString(&nt_name, L"\\Device\\DadaAudioDiag");
    RtlInitUnicodeString(&sym, L"\\DosDevices\\DadaAudioDiag");
    PDEVICE_OBJECT cdev = nullptr;
    NTSTATUS st = IoCreateDevice(
        driver, 0, &nt_name, FILE_DEVICE_UNKNOWN, FILE_DEVICE_SECURE_OPEN,
        FALSE, &cdev
    );
    if (NT_SUCCESS(st)) {
        if (NT_SUCCESS(IoCreateSymbolicLink(&sym, &nt_name))) {
            cdev->Flags &= ~DO_DEVICE_INITIALIZING;
            gDiagDevice = cdev;
        } else {
            IoDeleteDevice(cdev);
        }
    }
}

static NTSTATUS RegisterSubdevicePair(
    PDEVICE_OBJECT dev_obj,
    PIRP irp,
    PRESOURCELIST res,
    REFGUID cls,
    PCWSTR name,
    PUNKNOWN miniport,
    PPORT *port_out
) {
    NTSTATUS st = PcNewPort(port_out, cls);
    if (NT_SUCCESS(st)) st = (*port_out)->Init(dev_obj, irp, miniport, nullptr, res);
    if (NT_SUCCESS(st)) st = PcRegisterSubdevice(dev_obj, const_cast<PWSTR>(name), *port_out);
    miniport->Release();
    return st;
}

static NTSTATUS StartDevice(PDEVICE_OBJECT dev_obj, PIRP irp, PRESOURCELIST res) {
    PDADA_AUDIO_DEV dev = GetDev(dev_obj);
    NTSTATUS st = DadaAudioAdapterStart(dev, dev_obj);
    gActiveDev = dev;
    CreateDiagDevice(dev_obj->DriverObject);
    if (!NT_SUCCESS(st)) {
        return st;
    }

    for (ULONG idx = 0; idx < 2u && NT_SUCCESS(st); idx++) {
        BOOLEAN capture = (idx != 0u);
        auto *topo = new DadaTopologyMiniport(dev, capture);
        auto *wave = new DadaWaveMiniport(dev, capture);
        if (!topo || !wave) {
            if (topo) topo->Release();
            if (wave) wave->Release();
            st = STATUS_INSUFFICIENT_RESOURCES;
            break;
        }
        PPORT topo_port = nullptr, wave_port = nullptr;
        st = RegisterSubdevicePair(dev_obj, irp, res, CLSID_PortTopology, capture ? L"TopologyMic" : L"Topology", topo, &topo_port);
        if (NT_SUCCESS(st)) {
            st = RegisterSubdevicePair(dev_obj, irp, res, CLSID_PortWaveRT, capture ? L"WaveMic" : L"Wave", wave, &wave_port);
        } else {
            wave->Release();
        }
        if (NT_SUCCESS(st)) {
            st = capture
                ? PcRegisterPhysicalConnection(dev_obj, topo_port, 1, wave_port, 1)
                : PcRegisterPhysicalConnection(dev_obj, wave_port, 1, topo_port, 0);
        }
        if (topo_port) topo_port->Release();
        if (wave_port) wave_port->Release();
    }

    if (!NT_SUCCESS(st)) {
        DadaAudioAdapterStop(dev);
    } else {
        DadaBthHfpAdapterStart(dev_obj, gPdo);
    }
    return st;
}

static NTSTATUS AddDevice(PDRIVER_OBJECT driver, PDEVICE_OBJECT pdo) {
    gPdo = pdo;
    return PcAddAdapterDevice(driver, pdo, StartDevice, 16, sizeof(DadaDeviceExtension));
}

static NTSTATUS DispatchDiagOrPortCls(PDEVICE_OBJECT dev_obj, PIRP irp) {
    if (dev_obj != gDiagDevice) {
        return PcDispatchIrp(dev_obj, irp);
    }
    PIO_STACK_LOCATION sp = IoGetCurrentIrpStackLocation(irp);
    NTSTATUS st = STATUS_INVALID_DEVICE_REQUEST;
    ULONG_PTR info = 0;

    if (sp->MajorFunction == IRP_MJ_CREATE) {
        LUID load_drv_priv = { SE_LOAD_DRIVER_PRIVILEGE, 0 };
        st = (irp->RequestorMode == KernelMode || SeSinglePrivilegeCheck(load_drv_priv, irp->RequestorMode))
             ? STATUS_SUCCESS : STATUS_ACCESS_DENIED;
    } else if (sp->MajorFunction == IRP_MJ_CLOSE) {
        st = STATUS_SUCCESS;
    } else if (sp->MajorFunction == IRP_MJ_DEVICE_CONTROL &&
               sp->Parameters.DeviceIoControl.IoControlCode == QH_VOLUME) {
        if (sp->Parameters.DeviceIoControl.OutputBufferLength < sizeof(ULONG)) {
            st = STATUS_BUFFER_TOO_SMALL;
        } else if (!irp->AssociatedIrp.SystemBuffer) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            ULONG lim = gActiveDev ? static_cast<ULONG>(InterlockedCompareExchange(&gActiveDev->VolumeLimits, 0, 0)) : 0u;
            *static_cast<ULONG *>(irp->AssociatedIrp.SystemBuffer) = lim;
            info = sizeof(ULONG);
            st = STATUS_SUCCESS;
        }
    } else if (sp->MajorFunction == IRP_MJ_DEVICE_CONTROL &&
               sp->Parameters.DeviceIoControl.IoControlCode == DADA_AUDIO_SNAPSHOT_IOCTL) {
        if (sp->Parameters.DeviceIoControl.OutputBufferLength < sizeof(DADA_AUDIO_SNAPSHOT)) {
            st = STATUS_BUFFER_TOO_SMALL;
        } else if (!irp->AssociatedIrp.SystemBuffer) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            DadaAudioFillSnapshot(gActiveDev, static_cast<DADA_AUDIO_SNAPSHOT *>(irp->AssociatedIrp.SystemBuffer));
            info = sizeof(DADA_AUDIO_SNAPSHOT);
            st = STATUS_SUCCESS;
        }
    } else if (sp->MajorFunction == IRP_MJ_DEVICE_CONTROL &&
               sp->Parameters.DeviceIoControl.IoControlCode == DADA_AUDIO_VOICE_START_IOCTL) {
        ULONG in_len = sp->Parameters.DeviceIoControl.InputBufferLength;
        ULONG out_len = sp->Parameters.DeviceIoControl.OutputBufferLength;
        if (out_len < sizeof(DADA_AUDIO_VOICE_REPLY)) {
            st = STATUS_BUFFER_TOO_SMALL;
        } else if (in_len <= sizeof(DADA_AUDIO_VOICE_START_REQ) || !irp->AssociatedIrp.SystemBuffer || !gActiveDev) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            const auto *req = static_cast<const DADA_AUDIO_VOICE_START_REQ *>(irp->AssociatedIrp.SystemBuffer);
            const UCHAR *payload = static_cast<const UCHAR *>(irp->AssociatedIrp.SystemBuffer) + sizeof(*req);
            DADA_AUDIO_VOICE_REPLY rep;
            RtlZeroMemory(&rep, sizeof(rep));
            NTSTATUS vst = DadaAudioVoiceStart(gActiveDev, req, payload, in_len - sizeof(*req), &rep);
            if (rep.Size == 0u) {
                rep.Size = sizeof(rep);
                rep.Version = DADA_AUDIO_VOICE_ABI_VERSION;
                rep.Status = static_cast<da_i32>(vst);
            }
            RtlCopyMemory(irp->AssociatedIrp.SystemBuffer, &rep, sizeof(rep));
            info = sizeof(rep);
            st = STATUS_SUCCESS;
        }
    } else if (sp->MajorFunction == IRP_MJ_DEVICE_CONTROL &&
               sp->Parameters.DeviceIoControl.IoControlCode == DADA_AUDIO_VOICE_CONTROL_IOCTL) {
        ULONG in_len = sp->Parameters.DeviceIoControl.InputBufferLength;
        ULONG out_len = sp->Parameters.DeviceIoControl.OutputBufferLength;
        if (out_len < sizeof(DADA_AUDIO_VOICE_REPLY)) {
            st = STATUS_BUFFER_TOO_SMALL;
        } else if (in_len < sizeof(DADA_AUDIO_VOICE_CONTROL_REQ) || !irp->AssociatedIrp.SystemBuffer || !gActiveDev) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            DADA_AUDIO_VOICE_CONTROL_REQ req =
                *static_cast<const DADA_AUDIO_VOICE_CONTROL_REQ *>(irp->AssociatedIrp.SystemBuffer);
            DADA_AUDIO_VOICE_REPLY rep;
            RtlZeroMemory(&rep, sizeof(rep));
            NTSTATUS vst = DadaAudioVoiceControl(gActiveDev, &req, &rep);
            if (rep.Size == 0u) {
                rep.Size = sizeof(rep);
                rep.Version = DADA_AUDIO_VOICE_ABI_VERSION;
                rep.Status = static_cast<da_i32>(vst);
            }
            RtlCopyMemory(irp->AssociatedIrp.SystemBuffer, &rep, sizeof(rep));
            info = sizeof(rep);
            st = STATUS_SUCCESS;
        }
    } else if (sp->MajorFunction == IRP_MJ_DEVICE_CONTROL &&
               sp->Parameters.DeviceIoControl.IoControlCode == DADA_AUDIO_VOICE_STOP_IOCTL) {
        ULONG out_len = sp->Parameters.DeviceIoControl.OutputBufferLength;
        if (out_len < sizeof(DADA_AUDIO_VOICE_REPLY)) {
            st = STATUS_BUFFER_TOO_SMALL;
        } else if (!irp->AssociatedIrp.SystemBuffer || !gActiveDev) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            DADA_AUDIO_VOICE_REPLY rep;
            RtlZeroMemory(&rep, sizeof(rep));
            (VOID)DadaAudioVoiceStop(gActiveDev, &rep);
            RtlCopyMemory(irp->AssociatedIrp.SystemBuffer, &rep, sizeof(rep));
            info = sizeof(rep);
            st = STATUS_SUCCESS;
        }
    } else if (sp->MajorFunction == IRP_MJ_DEVICE_CONTROL &&
               sp->Parameters.DeviceIoControl.IoControlCode == DADA_AUDIO_VOICE_STATUS_IOCTL) {
        ULONG out_len = sp->Parameters.DeviceIoControl.OutputBufferLength;
        if (out_len < sizeof(DADA_AUDIO_VOICE_REPLY)) {
            st = STATUS_BUFFER_TOO_SMALL;
        } else if (!irp->AssociatedIrp.SystemBuffer) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            DADA_AUDIO_VOICE_REPLY rep;
            DadaAudioVoiceGetStatus(gActiveDev, &rep);
            RtlCopyMemory(irp->AssociatedIrp.SystemBuffer, &rep, sizeof(rep));
            info = sizeof(rep);
            st = STATUS_SUCCESS;
        }
    } else if (sp->MajorFunction == IRP_MJ_DEVICE_CONTROL &&
               sp->Parameters.DeviceIoControl.IoControlCode == DADA_AUDIO_VOICE_RX_READ_IOCTL) {
        ULONG in_len = sp->Parameters.DeviceIoControl.InputBufferLength;
        ULONG out_len = sp->Parameters.DeviceIoControl.OutputBufferLength;
        if (out_len < DADA_AUDIO_FRAME_BYTES) {
            st = STATUS_BUFFER_TOO_SMALL;
        } else if (!irp->AssociatedIrp.SystemBuffer || !gActiveDev) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            ULONG timeout_ms = 25u;
            if (in_len >= sizeof(DADA_AUDIO_VOICE_RX_READ_REQ)) {
                timeout_ms = static_cast<const DADA_AUDIO_VOICE_RX_READ_REQ *>(irp->AssociatedIrp.SystemBuffer)->TimeoutMs;
            }
            ULONG bytes_got = 0u;
            st = DadaAudioVoiceReadRxPcm(
                gActiveDev, timeout_ms, static_cast<UCHAR *>(irp->AssociatedIrp.SystemBuffer),
                out_len, &bytes_got
            );
            info = NT_SUCCESS(st) ? bytes_got : 0u;
        }
    } else if (sp->MajorFunction == IRP_MJ_DEVICE_CONTROL &&
               sp->Parameters.DeviceIoControl.IoControlCode == DADA_AUDIO_BTH_HFP_PROBE_IOCTL) {
        ULONG in_len = sp->Parameters.DeviceIoControl.InputBufferLength;
        ULONG out_len = sp->Parameters.DeviceIoControl.OutputBufferLength;
        if (in_len < sizeof(DADA_BT_SCO_HFP_PROBE_REQ) || out_len < sizeof(DADA_BT_SCO_HFP_PROBE_RESP) ||
            !irp->AssociatedIrp.SystemBuffer) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            DADA_BT_SCO_HFP_PROBE_REQ req =
                *static_cast<const DADA_BT_SCO_HFP_PROBE_REQ *>(irp->AssociatedIrp.SystemBuffer);
            DADA_BT_SCO_HFP_PROBE_RESP resp;
            st = DadaBthHfpHandleProbeIoctl(&req, &resp);
            if (NT_SUCCESS(st)) {
                RtlCopyMemory(irp->AssociatedIrp.SystemBuffer, &resp, sizeof(resp));
                info = sizeof(resp);
            }
        }
    } else if (sp->MajorFunction == IRP_MJ_DEVICE_CONTROL &&
               sp->Parameters.DeviceIoControl.IoControlCode == DADA_AUDIO_VOICE_TX_WRITE_IOCTL) {
        ULONG in_len = sp->Parameters.DeviceIoControl.InputBufferLength;
        if (in_len < DADA_AUDIO_FRAME_BYTES || !irp->AssociatedIrp.SystemBuffer || !gActiveDev) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            ULONG written = 0u;
            st = DadaAudioVoiceWriteTxPcm(
                gActiveDev, static_cast<const UCHAR *>(irp->AssociatedIrp.SystemBuffer),
                in_len, &written
            );
            info = NT_SUCCESS(st) ? written : 0u;
        }
    }
    irp->IoStatus.Status = st;
    irp->IoStatus.Information = info;
    IoCompleteRequest(irp, IO_NO_INCREMENT);
    return st;
}

static NTSTATUS DispatchPnp(PDEVICE_OBJECT dev_obj, PIRP irp) {
    if (dev_obj == gDiagDevice) {
        irp->IoStatus.Status = STATUS_NOT_SUPPORTED;
        irp->IoStatus.Information = 0;
        IoCompleteRequest(irp, IO_NO_INCREMENT);
        return STATUS_NOT_SUPPORTED;
    }
    PIO_STACK_LOCATION sp = IoGetCurrentIrpStackLocation(irp);
    if (sp->MinorFunction == IRP_MN_STOP_DEVICE ||
        sp->MinorFunction == IRP_MN_REMOVE_DEVICE ||
        sp->MinorFunction == IRP_MN_SURPRISE_REMOVAL) {
        DadaBthHfpAdapterStop(dev_obj);
        PDADA_AUDIO_DEV dev = GetDev(dev_obj);
        DadaAudioAdapterStop(dev);
        if (sp->MinorFunction == IRP_MN_REMOVE_DEVICE) {
            if (gActiveDev == dev) gActiveDev = nullptr;
            DestroyDiagDevice();
        }
    }
    return PcDispatchIrp(dev_obj, irp);
}

static NTSTATUS DispatchPower(PDEVICE_OBJECT dev_obj, PIRP irp) {
    if (dev_obj == gDiagDevice) {
        PoStartNextPowerIrp(irp);
        irp->IoStatus.Status = STATUS_SUCCESS;
        irp->IoStatus.Information = 0;
        IoCompleteRequest(irp, IO_NO_INCREMENT);
        return STATUS_SUCCESS;
    }
    PIO_STACK_LOCATION sp = IoGetCurrentIrpStackLocation(irp);
    if (sp->MinorFunction == IRP_MN_SET_POWER && KeGetCurrentIrql() == PASSIVE_LEVEL) {
        BOOLEAN is_shutdown =
            (sp->Parameters.Power.Type == SystemPowerState &&
             sp->Parameters.Power.State.SystemState >= PowerSystemShutdown) ||
            (sp->Parameters.Power.Type == DevicePowerState &&
             sp->Parameters.Power.State.DeviceState != PowerDeviceD0 &&
             (sp->Parameters.Power.ShutdownType == PowerActionShutdown ||
              sp->Parameters.Power.ShutdownType == PowerActionShutdownReset ||
              sp->Parameters.Power.ShutdownType == PowerActionShutdownOff));
        if (is_shutdown) {
            DadaBthHfpAdapterStop(dev_obj);
            PDADA_AUDIO_DEV dev = GetDev(dev_obj);
            DadaAudioAdapterStop(dev);
        }
    }
    return PcDispatchIrp(dev_obj, irp);
}

static VOID (*gPortClsUnload)(PDRIVER_OBJECT) = nullptr;

static VOID DadaAudioUnload(PDRIVER_OBJECT driver) {
    DadaBthHfpGlobalShutdown();
    DestroyDiagDevice();
    if (gPortClsUnload) gPortClsUnload(driver);
}

extern "C" NTSTATUS DriverEntry(PDRIVER_OBJECT driver, PUNICODE_STRING reg_path) {
    DadaBthHfpGlobalInit();
    NTSTATUS st = PcInitializeAdapterDriver(driver, reg_path, AddDevice);
    if (NT_SUCCESS(st)) {
        driver->MajorFunction[IRP_MJ_PNP] = DispatchPnp;
        driver->MajorFunction[IRP_MJ_POWER] = DispatchPower;
        driver->MajorFunction[IRP_MJ_CREATE] = DispatchDiagOrPortCls;
        driver->MajorFunction[IRP_MJ_CLOSE] = DispatchDiagOrPortCls;
        driver->MajorFunction[IRP_MJ_DEVICE_CONTROL] = DispatchDiagOrPortCls;
        gPortClsUnload = driver->DriverUnload;
        driver->DriverUnload = DadaAudioUnload;
    }
    return st;
}

extern "C" NTSTATUS DadaAudioEntry(PDRIVER_OBJECT driver, PUNICODE_STRING reg_path) {
    __security_init_cookie();
    return DriverEntry(driver, reg_path);
}

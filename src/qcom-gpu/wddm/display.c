#include "adapter.h"
#include "dpu.h"
#ifdef DADA_UNIFIED_GPU
#include "../../dada-accelerators/gpu-render.h"
#endif

#ifdef DADA_UNIFIED_GPU
static ULONG QueryDadaDword(PCWSTR valueName,ULONG fallback) {
    UNICODE_STRING path=RTL_CONSTANT_STRING(L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Services\\dada_adreno\\Parameters");
    UNICODE_STRING name;RtlInitUnicodeString(&name,valueName);
    OBJECT_ATTRIBUTES attributes;HANDLE key;
    InitializeObjectAttributes(&attributes,&path,OBJ_KERNEL_HANDLE|OBJ_CASE_INSENSITIVE,NULL,NULL);
    if(!NT_SUCCESS(ZwOpenKey(&key,KEY_QUERY_VALUE,&attributes)))return fallback;
    UCHAR storage[sizeof(KEY_VALUE_PARTIAL_INFORMATION)+sizeof(ULONG)];ULONG used=0;
    PKEY_VALUE_PARTIAL_INFORMATION value=(PVOID)storage;
    NTSTATUS read=ZwQueryValueKey(key,&name,KeyValuePartialInformation,storage,sizeof(storage),&used);
    ZwClose(key);
    if(NT_SUCCESS(read) && value->Type==REG_DWORD && value->DataLength==sizeof(ULONG))return *(PULONG)value->Data;
    return fallback;
}
static ULONG DadaUnifiedRates(const A830_ADAPTER *a,ULONG out[DADA_RATE_COUNT]) {
    if(!a->ControlsEnabled){out[0]=120u;return 1u;}
    static const ULONG rates[DADA_RATE_COUNT]={24u,30u,40u,60u,90u,120u};
    for(ULONG i=0;i<DADA_RATE_COUNT;i++)out[i]=rates[i];
    return DADA_RATE_COUNT;
}
static ULONG DadaUnifiedSignalRate(const D3DKMDT_VIDEO_SIGNAL_INFO *s) {
    if(s->ActiveSize.cx!=1200 || s->ActiveSize.cy!=2670 ||
       s->TotalSize.cx!=1264 || s->TotalSize.cy!=2760 || !s->VSyncFreq.Denominator ||
       s->ScanLineOrdering!=D3DDDI_VSSLO_PROGRESSIVE)return 0;
    if(s->VSyncFreq.Numerator==D3DKMDT_FREQUENCY_NOTSPECIFIED &&
       s->VSyncFreq.Denominator==D3DKMDT_FREQUENCY_NOTSPECIFIED &&
       s->HSyncFreq.Numerator==D3DKMDT_FREQUENCY_NOTSPECIFIED &&
       s->HSyncFreq.Denominator==D3DKMDT_FREQUENCY_NOTSPECIFIED &&
       s->PixelRate==D3DKMDT_FREQUENCY_NOTSPECIFIED)return 120u;
    static const ULONG rates[DADA_RATE_COUNT]={24u,30u,40u,60u,90u,120u};
    for(ULONG i=0;i<DADA_RATE_COUNT;i++)
        if((UINT64)s->VSyncFreq.Denominator*rates[i]==s->VSyncFreq.Numerator &&
            s->PixelRate==(UINT64)1264*2760*rates[i] &&
            s->HSyncFreq.Numerator==(UINT64)s->HSyncFreq.Denominator*2760*rates[i])return rates[i];
    return 0;
}
#endif

NTSTATUS A830DisplayStart(A830_ADAPTER *a) {
#ifdef DADA_UNIFIED_GPU
    a->ControlsEnabled=QueryDadaDword(L"EnablePanelControl",0)==1;
    a->EnableDpuDirectScanout=QueryDadaDword(L"EnableDpuDirectScanout",0)==1;
    a->DisableGpuColorCompute=QueryDadaDword(L"DisableGpuColorCompute",0)==1;
    a->RefreshRate=120u;a->RefreshSynced=FALSE;a->PanelReady=FALSE;
    a->Dbv=307u;a->Brightness=10u;a->SdrWhiteLevel=200u;a->ScanoutFormat=D3DDDIFMT_A8R8G8B8;
    a->HdrActive=FALSE;a->HbmActive=FALSE;a->DcDimmingActive=FALSE;a->EffectivePeakNits=600u;
    A830ColorInit(a);
    InterlockedExchange(&a->ConnectionReported,0);
    InterlockedExchange(&a->ConnectionPending,1);
    a->DisplayInfo.TargetId=D3DDDI_ID_UNINITIALIZED;
    NTSTATUS status=a->Dxgk.DxgkCbAcquirePostDisplayOwnership(a->Dxgk.DeviceHandle,&a->DisplayInfo);
    if(!NT_SUCCESS(status))return status;
    DXGK_DISPLAY_INFORMATION *d=&a->DisplayInfo;
    if(!DadaFramebufferValid(d->Width,d->Height,d->Pitch,(ULONGLONG)d->PhysicAddress.QuadPart,
                             DADA_FRAMEBUFFER_BASE,DADA_FRAMEBUFFER_RESOURCE_BYTES))
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    status=A830DisplayLayout(d,&a->FramebufferSize);if(!NT_SUCCESS(status))return status;
#else
    /* Read once at PASSIVE startup; mode enumeration and current-mode queries
       use the same bounded value. The inherited panel is already 120 Hz. */
    a->RefreshRate=60;
    UNICODE_STRING path=RTL_CONSTANT_STRING(L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Services\\qcom_gpu\\Parameters");
    UNICODE_STRING name=RTL_CONSTANT_STRING(L"RefreshRate");OBJECT_ATTRIBUTES attributes;HANDLE key;
    InitializeObjectAttributes(&attributes,&path,OBJ_KERNEL_HANDLE|OBJ_CASE_INSENSITIVE,NULL,NULL);
    if(NT_SUCCESS(ZwOpenKey(&key,KEY_QUERY_VALUE,&attributes))) {
        UCHAR storage[sizeof(KEY_VALUE_PARTIAL_INFORMATION)+sizeof(ULONG)];ULONG used=0;
        PKEY_VALUE_PARTIAL_INFORMATION value=(PVOID)storage;
        NTSTATUS read=ZwQueryValueKey(key,&name,KeyValuePartialInformation,storage,sizeof(storage),&used);ZwClose(key);
        if(NT_SUCCESS(read) && value->Type==REG_DWORD && value->DataLength==sizeof(ULONG) && *(PULONG)value->Data==120)a->RefreshRate=120;
    }
    NTSTATUS status=a->Dxgk.DxgkCbAcquirePostDisplayOwnership(a->Dxgk.DeviceHandle,&a->DisplayInfo);
    if(!NT_SUCCESS(status))return status;
    DXGK_DISPLAY_INFORMATION *d=&a->DisplayInfo;
    status=A830DisplayLayout(d,&a->FramebufferSize);if(!NT_SUCCESS(status))return status;
#endif

    a->Framebuffer=MmMapIoSpaceEx(d->PhysicAddress,a->FramebufferSize,PAGE_READWRITE|PAGE_WRITECOMBINE);
    if(!a->Framebuffer)return STATUS_INSUFFICIENT_RESOURCES;
#ifdef DADA_UNIFIED_GPU
    if(a->ControlsEnabled) {
        NTSTATUS clkStatus=A830PanelStartClocks(a);
        DadaRenderRecord(DadaRenderPanelClocks,clkStatus);
        if(!NT_SUCCESS(clkStatus))a->ControlsEnabled=FALSE;
    }
#endif
    a->Visible=TRUE;a->PanelOn=a->AdapterOn=a->MonitorOn=TRUE;return STATUS_SUCCESS;
}
VOID A830DisplayStop(A830_ADAPTER *a) {
    if(!NT_SUCCESS(A830DpuStop(a)))return;
    if(a->Framebuffer)MmUnmapIoSpace(a->Framebuffer,a->FramebufferSize);
    a->Framebuffer=NULL;a->FramebufferSize=0;
#ifdef DADA_UNIFIED_GPU
    A830ColorStop(a);
    A830PanelStop(a);
#endif
}
static NTSTATUS Interface(A830_ADAPTER *a,D3DKMDT_HVIDPN h,const DXGK_VIDPN_INTERFACE **v,BOOLEAN *isV2) {
    if(isV2)*isV2=FALSE;
#ifdef DADA_UNIFIED_GPU
    NTSTATUS v2=a->Dxgk.DxgkCbQueryVidPnInterface(h,DXGK_VIDPN_INTERFACE_VERSION_V2,v);
    if(NT_SUCCESS(v2)){if(isV2)*isV2=TRUE;return v2;}
#endif
    return a->Dxgk.DxgkCbQueryVidPnInterface(h,DXGK_VIDPN_INTERFACE_VERSION_V1,v);
}
static NTSTATUS SourceModes(A830_ADAPTER *a,D3DKMDT_HVIDPN h,const DXGK_VIDPN_INTERFACE *v) {
    D3DKMDT_HVIDPNSOURCEMODESET set;const DXGK_VIDPNSOURCEMODESET_INTERFACE *i;
    NTSTATUS acquired=v->pfnAcquireSourceModeSet(h,0,&set,&i);
    if(NT_SUCCESS(acquired)) {
        const D3DKMDT_VIDPN_SOURCE_MODE *pinned=NULL;NTSTATUS pinnedStatus=i->pfnAcquirePinnedModeInfo(set,&pinned);
        if(NT_SUCCESS(pinnedStatus) && pinned) {
#ifdef DADA_UNIFIED_GPU
            BOOLEAN fmtOk=A830DisplayFormatSupported(pinned->Format.Graphics.PixelFormat);
#else
            BOOLEAN fmtOk=pinned->Format.Graphics.PixelFormat==a->DisplayInfo.ColorFormat;
#endif
            BOOLEAN valid=pinned->Type==D3DKMDT_RMT_GRAPHICS && pinned->Format.Graphics.PrimSurfSize.cx==a->DisplayInfo.Width &&
                pinned->Format.Graphics.PrimSurfSize.cy==a->DisplayInfo.Height && fmtOk;
            i->pfnReleaseModeInfo(set,pinned);v->pfnReleaseSourceModeSet(h,set);
            return valid?STATUS_SUCCESS:STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_SOURCE_MODE;
        }
        v->pfnReleaseSourceModeSet(h,set);
        if(!NT_SUCCESS(pinnedStatus) && pinnedStatus!=STATUS_GRAPHICS_MODE_NOT_PINNED)return pinnedStatus;
    }
    NTSTATUS status=v->pfnCreateNewSourceModeSet(h,0,&set,&i);if(!NT_SUCCESS(status))return status;
#ifdef DADA_UNIFIED_GPU
    static const D3DDDIFORMAT formats[]={
        D3DDDIFMT_A8R8G8B8,
        D3DDDIFMT_X8R8G8B8,
        D3DDDIFMT_A16B16G16R16F,
        D3DDDIFMT_A2B10G10R10,
        D3DDDIFMT_A8B8G8R8
    };
    for(ULONG k=0;k<RTL_NUMBER_OF(formats);k++) {
        D3DKMDT_VIDPN_SOURCE_MODE *m=NULL;status=i->pfnCreateNewModeInfo(set,&m);
        if(!NT_SUCCESS(status))break;
        ULONG bpp=A830PixelBytes(formats[k]);
        m->Type=D3DKMDT_RMT_GRAPHICS;m->Format.Graphics.PrimSurfSize.cx=a->DisplayInfo.Width;
        m->Format.Graphics.PrimSurfSize.cy=a->DisplayInfo.Height;m->Format.Graphics.VisibleRegionSize=m->Format.Graphics.PrimSurfSize;
        m->Format.Graphics.Stride=(a->DisplayInfo.Width*bpp+255)&~255u;
        m->Format.Graphics.PixelFormat=formats[k];
        m->Format.Graphics.ColorBasis=D3DKMDT_CB_SCRGB;m->Format.Graphics.PixelValueAccessMode=D3DKMDT_PVAM_DIRECT;
        status=i->pfnAddMode(set,m);
        if(status==STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET){i->pfnReleaseModeInfo(set,m);status=STATUS_SUCCESS;continue;}
        if(!NT_SUCCESS(status)){i->pfnReleaseModeInfo(set,m);break;}
    }
#else
    D3DKMDT_VIDPN_SOURCE_MODE *m=NULL;status=i->pfnCreateNewModeInfo(set,&m);
    if(NT_SUCCESS(status)) {
        m->Type=D3DKMDT_RMT_GRAPHICS;m->Format.Graphics.PrimSurfSize.cx=a->DisplayInfo.Width;
        m->Format.Graphics.PrimSurfSize.cy=a->DisplayInfo.Height;m->Format.Graphics.VisibleRegionSize=m->Format.Graphics.PrimSurfSize;
        m->Format.Graphics.Stride=(a->DisplayInfo.Width*4+255)&~255u;
        m->Format.Graphics.PixelFormat=a->DisplayInfo.ColorFormat;
        m->Format.Graphics.ColorBasis=D3DKMDT_CB_SCRGB;m->Format.Graphics.PixelValueAccessMode=D3DKMDT_PVAM_DIRECT;
        status=i->pfnAddMode(set,m);if(!NT_SUCCESS(status))i->pfnReleaseModeInfo(set,m);
    }
#endif
    if(NT_SUCCESS(status))status=v->pfnAssignSourceModeSet(h,0,set);
    if(!NT_SUCCESS(status))v->pfnReleaseSourceModeSet(h,set);return status;
}
static NTSTATUS TargetModes(A830_ADAPTER *a,D3DKMDT_HVIDPN h,const DXGK_VIDPN_INTERFACE *v,BOOLEAN isV2) {
    UNREFERENCED_PARAMETER(isV2);
    D3DKMDT_HVIDPNTARGETMODESET set;const DXGK_VIDPNTARGETMODESET_INTERFACE *i;
    NTSTATUS acquired=v->pfnAcquireTargetModeSet(h,0,&set,&i);
    if(NT_SUCCESS(acquired)) {
        const D3DKMDT_VIDPN_TARGET_MODE *pinned=NULL;NTSTATUS pinnedStatus=i->pfnAcquirePinnedModeInfo(set,&pinned);
        if(NT_SUCCESS(pinnedStatus) && pinned) {
#ifdef DADA_UNIFIED_GPU
            ULONG hz=DadaUnifiedSignalRate(&pinned->VideoSignalInfo);
            BOOLEAN valid=hz!=0 && (a->ControlsEnabled || hz==120u);
#else
            BOOLEAN valid=pinned->VideoSignalInfo.ActiveSize.cx==a->DisplayInfo.Width && pinned->VideoSignalInfo.ActiveSize.cy==a->DisplayInfo.Height;
#endif
            i->pfnReleaseModeInfo(set,pinned);v->pfnReleaseTargetModeSet(h,set);
            return valid?STATUS_SUCCESS:STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_TARGET_MODE;
        }
        v->pfnReleaseTargetModeSet(h,set);
        if(!NT_SUCCESS(pinnedStatus) && pinnedStatus!=STATUS_GRAPHICS_MODE_NOT_PINNED)return pinnedStatus;
    }
    NTSTATUS status=v->pfnCreateNewTargetModeSet(h,0,&set,&i);if(!NT_SUCCESS(status))return status;
#ifdef DADA_UNIFIED_GPU
    ULONG rates[DADA_RATE_COUNT];ULONG rateCount=DadaUnifiedRates(a,rates);
    for(ULONG n=0;NT_SUCCESS(status) && n<rateCount;n++) {
        D3DKMDT_VIDPN_TARGET_MODE *m=NULL;status=i->pfnCreateNewModeInfo(set,&m);
        if(!NT_SUCCESS(status))break;
        D3DKMDT_MODE_PREFERENCE pref=(rates[n]==120u)?D3DKMDT_MP_PREFERRED:D3DKMDT_MP_NOTPREFERRED;
        DadaInitializeTargetModeV1(m,A830SignalForRate(a,rates[n]),pref);
        m->WireFormatAndPreference.Rgb=0x06u;
        if(isV2) {
            m->MinimumVSyncFreq.Numerator=D3DKMDT_FREQUENCY_NOTSPECIFIED;
            m->MinimumVSyncFreq.Denominator=D3DKMDT_FREQUENCY_NOTSPECIFIED;
        }
        status=i->pfnAddMode(set,m);
        if(status==STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET){i->pfnReleaseModeInfo(set,m);status=STATUS_SUCCESS;continue;}
        if(!NT_SUCCESS(status)){i->pfnReleaseModeInfo(set,m);break;}
    }
    if(NT_SUCCESS(status) && isV2 && a->ControlsEnabled) {
        D3DKMDT_VIDPN_TARGET_MODE *drr=NULL;NTSTATUS drrStatus=i->pfnCreateNewModeInfo(set,&drr);
        if(NT_SUCCESS(drrStatus)) {
            DadaInitializeTargetModeV1(drr,A830SignalForRate(a,120u),D3DKMDT_MP_NOTPREFERRED);
            drr->WireFormatAndPreference.Rgb=0x06u;
            drr->MinimumVSyncFreq.Numerator=60u;
            drr->MinimumVSyncFreq.Denominator=1u;
            drrStatus=i->pfnAddMode(set,drr);
            if(!NT_SUCCESS(drrStatus))i->pfnReleaseModeInfo(set,drr);
        }
    }
#else
    D3DKMDT_VIDPN_TARGET_MODE *m=NULL;status=i->pfnCreateNewModeInfo(set,&m);
    if(NT_SUCCESS(status)) {
        m->VideoSignalInfo=A830Signal(a);m->Preference=D3DKMDT_MP_PREFERRED;
        status=i->pfnAddMode(set,m);if(!NT_SUCCESS(status))i->pfnReleaseModeInfo(set,m);
    }
#endif
    if(NT_SUCCESS(status))status=v->pfnAssignTargetModeSet(h,0,set);
    if(!NT_SUCCESS(status))v->pfnReleaseTargetModeSet(h,set);return status;
}
static NTSTATUS APIENTRY Supported(HANDLE adapter,DXGKARG_ISSUPPORTEDVIDPN *p) {
    A830_ADAPTER *a=adapter;p->IsVidPnSupported=FALSE;if(!p->hDesiredVidPn){p->IsVidPnSupported=TRUE;return STATUS_SUCCESS;}
    const DXGK_VIDPN_INTERFACE *v;BOOLEAN isV2=FALSE;NTSTATUS status=Interface(a,p->hDesiredVidPn,&v,&isV2);if(!NT_SUCCESS(status))return status;
    D3DKMDT_HVIDPNTOPOLOGY topology;const DXGK_VIDPNTOPOLOGY_INTERFACE *t;
    status=v->pfnGetTopology(p->hDesiredVidPn,&topology,&t);if(!NT_SUCCESS(status))return status;
    SIZE_T count=0;status=t->pfnGetNumPaths(topology,&count);if(!NT_SUCCESS(status))return status;
    if(!count){p->IsVidPnSupported=TRUE;return STATUS_SUCCESS;}if(count!=1)return STATUS_SUCCESS;
    const D3DKMDT_VIDPN_PRESENT_PATH *path;
    status=t->pfnAcquireFirstPathInfo(topology,&path);if(!NT_SUCCESS(status))return status;
    p->IsVidPnSupported=!path->VidPnSourceId && !path->VidPnTargetId &&
        (A830RotationSupported(path->ContentTransformation.Rotation) || path->ContentTransformation.Rotation==D3DKMDT_VPPR_UNPINNED) &&
        (path->ContentTransformation.Scaling==D3DKMDT_VPPS_IDENTITY || path->ContentTransformation.Scaling==D3DKMDT_VPPS_UNPINNED);

    t->pfnReleasePathInfo(topology,path);return STATUS_SUCCESS;
}
static NTSTATUS CofuncModes(HANDLE adapter,const DXGKARG_ENUMVIDPNCOFUNCMODALITY *p) {
    A830_ADAPTER *a=adapter;const DXGK_VIDPN_INTERFACE *v;BOOLEAN isV2=FALSE;
    NTSTATUS status=Interface(a,p->hConstrainingVidPn,&v,&isV2);if(!NT_SUCCESS(status))return status;
    if(p->EnumPivotType!=D3DKMDT_EPT_VIDPNSOURCE){status=SourceModes(a,p->hConstrainingVidPn,v);}
    if(NT_SUCCESS(status) && p->EnumPivotType!=D3DKMDT_EPT_VIDPNTARGET){status=TargetModes(a,p->hConstrainingVidPn,v,isV2);}
    if(NT_SUCCESS(status)) {
        D3DKMDT_HVIDPNTOPOLOGY topology;const DXGK_VIDPNTOPOLOGY_INTERFACE *t;
        status=v->pfnGetTopology(p->hConstrainingVidPn,&topology,&t);if(!NT_SUCCESS(status))return status;
        const D3DKMDT_VIDPN_PRESENT_PATH *path;
        status=t->pfnAcquireFirstPathInfo(topology,&path);
        if(status==STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET || status==STATUS_GRAPHICS_DATASET_IS_EMPTY)return STATUS_SUCCESS;
        if(!NT_SUCCESS(status))return status;
        D3DKMDT_VIDPN_PRESENT_PATH supported=*path;
        if(A830PathSupport(&supported,p))status=t->pfnUpdatePathSupportInfo(topology,&supported);
        t->pfnReleasePathInfo(topology,path);
    }
    return status;
}
static NTSTATUS APIENTRY Cofunc(HANDLE adapter,const DXGKARG_ENUMVIDPNCOFUNCMODALITY *p) {
    NTSTATUS status=CofuncModes(adapter,p);return status;
}
static NTSTATUS APIENTRY Recommend(HANDLE adapter,const DXGKARG_RECOMMENDFUNCTIONALVIDPN *p) {
    UNREFERENCED_PARAMETER(adapter);UNREFERENCED_PARAMETER(p);return STATUS_GRAPHICS_NO_RECOMMENDED_FUNCTIONAL_VIDPN;
}
static NTSTATUS APIENTRY Commit(HANDLE adapter,const DXGKARG_COMMITVIDPN *p) {
    A830_ADAPTER *a=adapter;if(p->AffectedVidPnSourceId && p->AffectedVidPnSourceId!=D3DDDI_ID_ALL)return STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_SOURCE;
    const DXGK_VIDPN_INTERFACE *v;BOOLEAN isV2=FALSE;NTSTATUS status=Interface(a,p->hFunctionalVidPn,&v,&isV2);if(!NT_SUCCESS(status))return status;
    D3DKMDT_HVIDPNTOPOLOGY topology;const DXGK_VIDPNTOPOLOGY_INTERFACE *t;
    status=v->pfnGetTopology(p->hFunctionalVidPn,&topology,&t);if(!NT_SUCCESS(status))return status;
    SIZE_T count=0;status=t->pfnGetNumPaths(topology,&count);if(!NT_SUCCESS(status))return status;

    if(!count){a->Visible=FALSE;a->ScanoutPitch=0;InterlockedExchange(&a->FlipPending,0);return STATUS_SUCCESS;}
    const D3DKMDT_VIDPN_PRESENT_PATH *path=NULL;
    status=t->pfnAcquireFirstPathInfo(topology,&path);if(!NT_SUCCESS(status))return status;
    BOOLEAN valid=A830RotationSupported(path->ContentTransformation.Rotation);

    t->pfnReleasePathInfo(topology,path);
    if(!valid)return STATUS_GRAPHICS_VIDPN_MODALITY_NOT_SUPPORTED;
    D3DKMDT_HVIDPNSOURCEMODESET set;const DXGK_VIDPNSOURCEMODESET_INTERFACE *i;
    status=v->pfnAcquireSourceModeSet(p->hFunctionalVidPn,0,&set,&i);if(!NT_SUCCESS(status))return status;
    const D3DKMDT_VIDPN_SOURCE_MODE *m=NULL;status=i->pfnAcquirePinnedModeInfo(set,&m);
    if(status==STATUS_GRAPHICS_MODE_NOT_PINNED && !m)status=STATUS_SUCCESS;
#ifdef DADA_UNIFIED_GPU
    ULONG committedFormat=a->ScanoutFormat?a->ScanoutFormat:D3DDDIFMT_A8R8G8B8;
    ULONG committedStride=(a->DisplayInfo.Width*4+255)&~255u;
#endif
    if(NT_SUCCESS(status) && m) {
#ifdef DADA_UNIFIED_GPU
        BOOLEAN fmtOk=A830DisplayFormatSupported(m->Format.Graphics.PixelFormat);
        if(fmtOk){committedFormat=m->Format.Graphics.PixelFormat;committedStride=m->Format.Graphics.Stride;}
#else
        BOOLEAN fmtOk=m->Format.Graphics.PixelFormat==a->DisplayInfo.ColorFormat;
#endif
        if(m->Type!=D3DKMDT_RMT_GRAPHICS || m->Format.Graphics.PrimSurfSize.cx!=a->DisplayInfo.Width ||
            m->Format.Graphics.PrimSurfSize.cy!=a->DisplayInfo.Height || !fmtOk)
            status=STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_SOURCE_MODE;
        i->pfnReleaseModeInfo(set,m);
    }
    v->pfnReleaseSourceModeSet(p->hFunctionalVidPn,set);
#ifdef DADA_UNIFIED_GPU
    if(!NT_SUCCESS(status))return status;
    D3DKMDT_HVIDPNTARGETMODESET targets;const DXGK_VIDPNTARGETMODESET_INTERFACE *ti;
    status=v->pfnAcquireTargetModeSet(p->hFunctionalVidPn,0,&targets,&ti);
    if(!NT_SUCCESS(status))return status;
    const D3DKMDT_VIDPN_TARGET_MODE *target=NULL;
    status=ti->pfnAcquirePinnedModeInfo(targets,&target);
    ULONG hz=0;
    if(NT_SUCCESS(status) && target){hz=DadaUnifiedSignalRate(&target->VideoSignalInfo);ti->pfnReleaseModeInfo(targets,target);}
    v->pfnReleaseTargetModeSet(p->hFunctionalVidPn,targets);
    if(!NT_SUCCESS(status))return status;
    if(!hz)return STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_TARGET_MODE;
    BOOLEAN traceFirst=InterlockedCompareExchange(&a->LoggedCommit,1,0)==0;
    if(traceFirst)DadaRenderRecord(DadaRenderCommitVidPn,(NTSTATUS)(0x00010000u|(hz&0xffffu)));
    if(a->PanelOn) {
        status=A830SetRate(a,hz);
    } else {
        a->RefreshRate=hz;a->RefreshSynced=FALSE;status=STATUS_SUCCESS;
    }
    if(traceFirst)DadaRenderRecord(DadaRenderCommitVidPn,status);
    if(NT_SUCCESS(status)) {
        a->ScanoutFormat=committedFormat;
        a->ScanoutPitch=committedStride;
        a->Visible=TRUE;
        BOOLEAN wantHdr=(committedFormat==D3DDDIFMT_A16B16G16R16F);
        if(wantHdr!=a->HdrActive) {
            a->HdrActive=wantHdr;
            InterlockedExchange(&a->PanelSyncPending,1);
        }
        A830WakeDisplay(a);
    }
#endif
    return status;
}
static NTSTATUS APIENTRY Address(HANDLE adapter,const DXGKARG_SETVIDPNSOURCEADDRESS *p) {
    A830_ADAPTER *a=adapter;

    if(p->VidPnSourceId || !a->Framebuffer || !a->Memory.Segment.Cpu)return STATUS_INVALID_PARAMETER;
    A830_ALLOCATION *allocation=p->hAllocation;
#ifdef DADA_UNIFIED_GPU
    ULONG allocBpp=allocation?A830PixelBytes(allocation->Resource.Format):4u;
    if(allocation && (!allocBpp || !A830DisplayFormatSupported((D3DDDIFORMAT)allocation->Resource.Format) ||
        allocation->Resource.Pitch<a->DisplayInfo.Width*allocBpp || allocation->Resource.Width!=a->DisplayInfo.Width ||
        allocation->Resource.Height!=a->DisplayInfo.Height || allocation->Resource.Size<(SIZE_T)allocation->Resource.Pitch*a->DisplayInfo.Height)) {
        return STATUS_INVALID_PARAMETER;
    }
    if(allocation)a->ScanoutFormat=allocation->Resource.Format;
#else
    if(allocation && ((allocation->Resource.Format!=D3DDDIFMT_X8R8G8B8 && allocation->Resource.Format!=D3DDDIFMT_A8R8G8B8) || allocation->Resource.Pitch<a->DisplayInfo.Width*4 || allocation->Resource.Width!=a->DisplayInfo.Width ||
        allocation->Resource.Height!=a->DisplayInfo.Height || allocation->Resource.Size<(SIZE_T)allocation->Resource.Pitch*a->DisplayInfo.Height)) {
        return STATUS_INVALID_PARAMETER;
    }
#endif
#ifdef DADA_UNIFIED_GPU
    ULONG segBpp=a->ScanoutFormat?A830PixelBytes(a->ScanoutFormat):4u;
    if(!segBpp)segBpp=4u;
    ULONG pitch=allocation?allocation->Resource.Pitch:(a->DisplayInfo.Width*segBpp+255)&~255u;
    BOOLEAN needsConvert=(allocation?allocation->Resource.Format:a->ScanoutFormat)!=D3DDDIFMT_A8R8G8B8 &&
        (allocation?allocation->Resource.Format:a->ScanoutFormat)!=D3DDDIFMT_X8R8G8B8 &&
        (allocation?allocation->Resource.Format:a->ScanoutFormat)!=0;
    if(a->ColorConfig && (a->ColorConfig->Flags&(DADA_COLOR_FLAG_LUT3D|DADA_COLOR_FLAG_IGC|DADA_COLOR_FLAG_MATRIX)))
        needsConvert=TRUE;
#else
    ULONG pitch=allocation?allocation->Resource.Pitch:(a->DisplayInfo.Width*4+255)&~255u;
    BOOLEAN needsConvert=FALSE;
#endif
    SIZE_T bytes=(SIZE_T)pitch*a->DisplayInfo.Height;
    ULONGLONG offset=(ULONGLONG)p->PrimaryAddress.QuadPart;
    if(allocation && allocation->Buffer.Mdl) {
        if(A830DpuEnabled(a)) {
            if(needsConvert || QcomGpuScanoutBusy(a) || !allocation->Buffer.Contiguous || allocation->Buffer.Physical>MAXULONG ||
               bytes-1>MAXULONG-allocation->Buffer.Physical)
                return QcomGpuScanoutQueue(a,allocation,0,pitch,(ULONGLONG)p->PrimaryAddress.QuadPart);
            /* Bridge teardown sees either this transient pin or the published
               pending/active physical address; there is no unowned window. */
            InterlockedIncrement(&allocation->ScanoutReferences);
            NTSTATUS status=A830DpuQueue(a,allocation->Buffer.Physical,pitch,(ULONGLONG)p->PrimaryAddress.QuadPart);
            InterlockedDecrement(&allocation->ScanoutReferences);return status;
        }
        if(QcomGpuScanoutEnabled(a)) {
            a->ScanoutPitch=pitch;
            return QcomGpuScanoutQueue(a,allocation,0,pitch,(ULONGLONG)p->PrimaryAddress.QuadPart);
        }
        a->ScanoutOffset=0;a->ScanoutPitch=pitch;a->ScanoutAddress=(ULONGLONG)p->PrimaryAddress.QuadPart;
        a->ScanoutCpu=allocation->Buffer.Cpu;
        InterlockedExchange(&a->FlipPending,1);A830WakeDisplay(a);return STATUS_SUCCESS;
    }
    if(offset>=A830_SEGMENT_ADDRESS)offset-=A830_SEGMENT_ADDRESS;
    if(p->PrimarySegment!=1 || offset>A830_SEGMENT_BYTES || bytes>A830_SEGMENT_BYTES-offset)return STATUS_INVALID_PARAMETER;
    if(A830DpuEnabled(a)) {
        ULONGLONG physical=a->Memory.Segment.Physical+offset;
        if(QcomGpuScanoutBusy(a) || physical>MAXULONG || bytes-1>MAXULONG-physical)
            return QcomGpuScanoutQueue(a,NULL,offset,pitch,(ULONGLONG)p->PrimaryAddress.QuadPart);
        return A830DpuQueue(a,physical,pitch,(ULONGLONG)p->PrimaryAddress.QuadPart);
    }
    if(QcomGpuScanoutEnabled(a)) {
        a->ScanoutPitch=pitch;
        return QcomGpuScanoutQueue(a,NULL,offset,pitch,(ULONGLONG)p->PrimaryAddress.QuadPart);
    }
    a->ScanoutOffset=offset;a->ScanoutPitch=pitch;a->ScanoutAddress=(ULONGLONG)p->PrimaryAddress.QuadPart;
    a->ScanoutCpu=a->Memory.Segment.Cpu+(SIZE_T)offset;
    InterlockedExchange(&a->FlipPending,1);A830WakeDisplay(a);
    return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY OverlayAddress(HANDLE adapter,const DXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY *p) {
    if(p->VidPnSourceId || p->PlaneCount>1 || (p->PlaneCount && (!p->pPlanes || p->pPlanes[0].LayerIndex)))return STATUS_INVALID_PARAMETER;
    if(!p->PlaneCount || !p->pPlanes[0].Enabled)return STATUS_SUCCESS;
    const DXGK_MULTIPLANE_OVERLAY_PLANE *plane=p->pPlanes;
    DXGKARG_SETVIDPNSOURCEADDRESS address={0};address.PrimarySegment=plane->AllocationSegment;
    address.PrimaryAddress=plane->AllocationAddress;address.hAllocation=plane->hAllocation;
    return Address(adapter,&address);
}
static NTSTATUS APIENTRY OverlayAddress2(HANDLE adapter,const DXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY2 *p) {
    if(p->VidPnSourceId || p->PlaneCount>1 || (p->PlaneCount && (!p->pPlanes || p->pPlanes[0].LayerIndex)))return STATUS_INVALID_PARAMETER;
    if(!p->PlaneCount || !p->pPlanes[0].Enabled)return STATUS_SUCCESS;
    const DXGK_MULTIPLANE_OVERLAY_PLANE2 *plane=p->pPlanes;
    DXGKARG_SETVIDPNSOURCEADDRESS address={0};address.PrimarySegment=plane->AllocationSegment;
    address.PrimaryAddress=plane->AllocationAddress;address.hAllocation=plane->hAllocation;address.Flags=p->Flags;
    return Address(adapter,&address);
}
static NTSTATUS APIENTRY OverlayAddress3(HANDLE adapter,DXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY3 *p) {
    p->OutputFlags.Value=0;
    if(p->VidPnSourceId || p->PlaneCount>1 || p->pPostComposition ||
        (p->PlaneCount && (!p->ppPlanes || !p->ppPlanes[0] || p->ppPlanes[0]->LayerIndex)))return STATUS_INVALID_PARAMETER;
    if(!p->PlaneCount)return STATUS_SUCCESS;
    DXGK_MULTIPLANE_OVERLAY_PLANE3 *plane=p->ppPlanes[0];plane->OutputFlags.Value=0;
    if(!plane->InputFlags.Enabled)return STATUS_SUCCESS;
    if(!plane->ContextCount || !plane->ppContextData || !plane->ppContextData[0])return STATUS_INVALID_PARAMETER;
    const DXGK_PRIMARYCONTEXTDATA *primary=plane->ppContextData[0];
    DXGKARG_SETVIDPNSOURCEADDRESS address={0};address.PrimarySegment=primary->SegmentId;
    address.PrimaryAddress=primary->SegmentAddress;address.hAllocation=primary->hAllocation;
    address.Flags.FlipImmediate=plane->InputFlags.FlipImmediate;address.Flags.FlipOnNextVSync=plane->InputFlags.FlipOnNextVSync;
    return Address(adapter,&address);
}
static NTSTATUS APIENTRY OverlayCaps(HANDLE adapter,DXGKARG_GETMULTIPLANEOVERLAYCAPS *p) {
    UNREFERENCED_PARAMETER(adapter);if(p->VidPnSourceId)return STATUS_INVALID_PARAMETER;
    p->MaxPlanes=p->MaxRGBPlanes=1;p->MaxYUVPlanes=0;p->OverlayCaps.Value=0;
    ULONG one=0x3f800000u;RtlCopyMemory(&p->MaxStretchFactor,&one,sizeof(one));
    RtlCopyMemory(&p->MaxShrinkFactor,&one,sizeof(one));return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY OverlaySupport(HANDLE adapter,DXGKARG_CHECKMULTIPLANEOVERLAYSUPPORT *p) {
    UNREFERENCED_PARAMETER(adapter);p->Supported=FALSE;p->ReturnInfo.Value=0;return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY OverlaySupport2(HANDLE adapter,DXGKARG_CHECKMULTIPLANEOVERLAYSUPPORT2 *p) {
    UNREFERENCED_PARAMETER(adapter);p->Supported=FALSE;p->ReturnInfo.Value=0;return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY OverlaySupport3(HANDLE adapter,DXGKARG_CHECKMULTIPLANEOVERLAYSUPPORT3 *p) {
#ifdef DADA_UNIFIED_GPU
    A830_ADAPTER *a=adapter;
    if(!a || !p)return STATUS_INVALID_PARAMETER;
    p->Supported=FALSE;p->ReturnInfo.Value=0;
    if(p->PostCompositionCount)return STATUS_SUCCESS;
    if(!p->PlaneCount){p->Supported=TRUE;return STATUS_SUCCESS;}
    if(p->PlaneCount>1 || !p->ppPlanes || !p->ppPlanes[0])return STATUS_SUCCESS;
    const DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE2 *plane=p->ppPlanes[0];
    if(plane->VidPnSourceId || plane->LayerIndex)return STATUS_SUCCESS;
    const A830_ALLOCATION *alloc=plane->hAllocation;
    if(alloc && (!A830DisplayFormatSupported((D3DDDIFORMAT)alloc->Resource.Format) ||
        alloc->Resource.Width!=a->DisplayInfo.Width || alloc->Resource.Height!=a->DisplayInfo.Height))
        return STATUS_SUCCESS;
    const DXGK_MULTIPLANE_OVERLAY_ATTRIBUTES3 *attr=&plane->PlaneAttributes;
    if((attr->Flags.Value&0x3u)!=0 || (attr->Blend.Value&0x1u)!=0)return STATUS_SUCCESS;
    if(attr->Rotation<D3DDDI_ROTATION_IDENTITY || attr->Rotation>D3DDDI_ROTATION_270)return STATUS_SUCCESS;
    LONG w=(LONG)a->DisplayInfo.Width,h=(LONG)a->DisplayInfo.Height;
    if(attr->SrcRect.left!=0 || attr->SrcRect.top!=0 || attr->SrcRect.right!=w || attr->SrcRect.bottom!=h)
        return STATUS_SUCCESS;
    if(attr->DstRect.left!=0 || attr->DstRect.top!=0 || attr->DstRect.right!=w || attr->DstRect.bottom!=h)
        return STATUS_SUCCESS;
    if(attr->ClipRect.left>0 || attr->ClipRect.top>0 || attr->ClipRect.right<w || attr->ClipRect.bottom<h)
        return STATUS_SUCCESS;
    p->Supported=TRUE;
    return STATUS_SUCCESS;
#else
    UNREFERENCED_PARAMETER(adapter);p->Supported=FALSE;p->ReturnInfo.Value=0;return STATUS_SUCCESS;
#endif
}
static NTSTATUS APIENTRY Visible(HANDLE adapter,const DXGKARG_SETVIDPNSOURCEVISIBILITY *p) {
    A830_ADAPTER *a=adapter;if(p->VidPnSourceId && p->VidPnSourceId!=D3DDDI_ID_ALL)return STATUS_INVALID_PARAMETER;
    a->Visible=p->Visible;return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY Update(HANDLE adapter,const DXGKARG_UPDATEACTIVEVIDPNPRESENTPATH *p) {
    UNREFERENCED_PARAMETER(adapter);
    if(p->VidPnPresentPathInfo.VidPnSourceId || p->VidPnPresentPathInfo.VidPnTargetId)return STATUS_INVALID_PARAMETER;
    if(!A830RotationSupported(p->VidPnPresentPathInfo.ContentTransformation.Rotation) ||
        p->VidPnPresentPathInfo.ContentTransformation.Scaling!=D3DKMDT_VPPS_IDENTITY)return STATUS_GRAPHICS_VIDPN_MODALITY_NOT_SUPPORTED;

    return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY MonitorModes(HANDLE adapter,const DXGKARG_RECOMMENDMONITORMODES *p) {
    A830_ADAPTER *a=adapter;if(p->VideoPresentTargetId)return STATUS_INVALID_PARAMETER;
    const DXGK_MONITORSOURCEMODESET_INTERFACE *i=p->pMonitorSourceModeSetInterface;
#ifdef DADA_UNIFIED_GPU
    ULONG rates[DADA_RATE_COUNT];ULONG rateCount=DadaUnifiedRates(a,rates);
    for(ULONG n=0;n<rateCount;n++) {
        D3DKMDT_MONITOR_SOURCE_MODE *m;
        NTSTATUS status=i->pfnCreateNewModeInfo(p->hMonitorSourceModeSet,&m);if(!NT_SUCCESS(status))return status;
        m->VideoSignalInfo=A830SignalForRate(a,rates[n]);m->Origin=D3DKMDT_MCO_DRIVER;
        m->Preference=rates[n]==120u?D3DKMDT_MP_PREFERRED:D3DKMDT_MP_NOTPREFERRED;
        m->ColorBasis=D3DKMDT_CB_SRGB;m->ColorCoeffDynamicRanges.FirstChannel=10;m->ColorCoeffDynamicRanges.SecondChannel=10;
        m->ColorCoeffDynamicRanges.ThirdChannel=10;m->ColorCoeffDynamicRanges.FourthChannel=0;
        status=i->pfnAddMode(p->hMonitorSourceModeSet,m);
        if(status==STATUS_GRAPHICS_MODE_ALREADY_IN_MODESET){i->pfnReleaseModeInfo(p->hMonitorSourceModeSet,m);continue;}
        if(!NT_SUCCESS(status)){i->pfnReleaseModeInfo(p->hMonitorSourceModeSet,m);return status;}
    }
    return STATUS_SUCCESS;
#else
    D3DKMDT_MONITOR_SOURCE_MODE *m;
    NTSTATUS status=i->pfnCreateNewModeInfo(p->hMonitorSourceModeSet,&m);if(!NT_SUCCESS(status))return status;
    m->VideoSignalInfo=A830Signal(a);m->Origin=D3DKMDT_MCO_DRIVER;m->Preference=D3DKMDT_MP_PREFERRED;
    m->ColorBasis=D3DKMDT_CB_SRGB;m->ColorCoeffDynamicRanges.FirstChannel=8;m->ColorCoeffDynamicRanges.SecondChannel=8;
    m->ColorCoeffDynamicRanges.ThirdChannel=8;m->ColorCoeffDynamicRanges.FourthChannel=8;
    status=i->pfnAddMode(p->hMonitorSourceModeSet,m);if(!NT_SUCCESS(status))i->pfnReleaseModeInfo(p->hMonitorSourceModeSet,m);return status;
#endif
}
#ifdef DADA_UNIFIED_GPU
static NTSTATUS APIENTRY SetTimingsFromVidPn(HANDLE adapter,DXGKARG_SETTIMINGSFROMVIDPN *p) {
    A830_ADAPTER *a=adapter;
    if(!a || !p)return STATUS_INVALID_PARAMETER;
    if(p->pResultsFlags)p->pResultsFlags->Value=0;
    if(p->PathCount && !p->pSetTimingPathInfo)return STATUS_INVALID_PARAMETER;
    BOOLEAN activePath=FALSE;
    for(UINT k=0;k<p->PathCount;k++) {
        DXGK_SET_TIMING_PATH_INFO *pi=&p->pSetTimingPathInfo[k];
        if(pi->VidPnTargetId)return STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_TARGET;
        UINT updates=pi->InputFlags&0x3u;
        BOOLEAN isActive=(pi->InputFlags&0x4u)!=0;
        if(updates!=3u && isActive)activePath=TRUE;
    }
    if(!p->hFunctionalVidPn || (p->PathCount && !activePath)) {
        for(UINT k=0;k<p->PathCount;k++) {
            DXGK_SET_TIMING_PATH_INFO *pi=&p->pSetTimingPathInfo[k];
            pi->OutputFlags=0;
            pi->TargetState.TargetId=0;
            pi->TargetState.ConnectionStatus=14u;
            pi->TargetState.Reserved=0;
            pi->DiagnosticInfo=0x00ffffffu;
        }
        a->Visible=FALSE;a->ScanoutPitch=0;InterlockedExchange(&a->FlipPending,0);
        return STATUS_SUCCESS;
    }
    const DXGK_VIDPN_INTERFACE *v=NULL;BOOLEAN isV2=FALSE;
    NTSTATUS status=Interface(a,p->hFunctionalVidPn,&v,&isV2);if(!NT_SUCCESS(status))return status;
    D3DKMDT_HVIDPNTOPOLOGY topology;const DXGK_VIDPNTOPOLOGY_INTERFACE *t=NULL;
    status=v->pfnGetTopology(p->hFunctionalVidPn,&topology,&t);if(!NT_SUCCESS(status))return status;
    SIZE_T count=0;status=t->pfnGetNumPaths(topology,&count);if(!NT_SUCCESS(status))return status;
    if(!count) {
        for(UINT k=0;k<p->PathCount;k++) {
            DXGK_SET_TIMING_PATH_INFO *pi=&p->pSetTimingPathInfo[k];
            pi->OutputFlags=0;
            pi->TargetState.TargetId=0;
            pi->TargetState.ConnectionStatus=14u;
            pi->TargetState.Reserved=0;
            pi->DiagnosticInfo=0x00ffffffu;
        }
        a->Visible=FALSE;a->ScanoutPitch=0;InterlockedExchange(&a->FlipPending,0);
        return STATUS_SUCCESS;
    }
    const D3DKMDT_VIDPN_PRESENT_PATH *path=NULL;
    status=t->pfnAcquireFirstPathInfo(topology,&path);if(!NT_SUCCESS(status))return status;
    BOOLEAN valid=A830RotationSupported(path->ContentTransformation.Rotation);
    t->pfnReleasePathInfo(topology,path);
    if(!valid)return STATUS_GRAPHICS_VIDPN_MODALITY_NOT_SUPPORTED;
    D3DKMDT_HVIDPNSOURCEMODESET set;const DXGK_VIDPNSOURCEMODESET_INTERFACE *i=NULL;
    status=v->pfnAcquireSourceModeSet(p->hFunctionalVidPn,0,&set,&i);if(!NT_SUCCESS(status))return status;
    const D3DKMDT_VIDPN_SOURCE_MODE *m=NULL;status=i->pfnAcquirePinnedModeInfo(set,&m);
    if(status==STATUS_GRAPHICS_MODE_NOT_PINNED && !m)status=STATUS_SUCCESS;
    ULONG committedFormat=a->ScanoutFormat?a->ScanoutFormat:D3DDDIFMT_A8R8G8B8;
    ULONG committedBpp=A830PixelBytes(committedFormat);if(!committedBpp)committedBpp=4u;
    ULONG committedStride=(a->DisplayInfo.Width*committedBpp+255)&~255u;
    if(NT_SUCCESS(status) && m) {
        BOOLEAN fmtOk=A830DisplayFormatSupported(m->Format.Graphics.PixelFormat);
        if(fmtOk){committedFormat=m->Format.Graphics.PixelFormat;committedStride=m->Format.Graphics.Stride;}
        if(m->Type!=D3DKMDT_RMT_GRAPHICS || m->Format.Graphics.PrimSurfSize.cx!=a->DisplayInfo.Width ||
            m->Format.Graphics.PrimSurfSize.cy!=a->DisplayInfo.Height || !fmtOk)
            status=STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_SOURCE_MODE;
        i->pfnReleaseModeInfo(set,m);
    }
    v->pfnReleaseSourceModeSet(p->hFunctionalVidPn,set);
    if(!NT_SUCCESS(status))return status;
    D3DKMDT_HVIDPNTARGETMODESET targets;const DXGK_VIDPNTARGETMODESET_INTERFACE *ti=NULL;
    status=v->pfnAcquireTargetModeSet(p->hFunctionalVidPn,0,&targets,&ti);if(!NT_SUCCESS(status))return status;
    const D3DKMDT_VIDPN_TARGET_MODE *target=NULL;
    status=ti->pfnAcquirePinnedModeInfo(targets,&target);
    ULONG hz=0;
    if(NT_SUCCESS(status) && target){hz=DadaUnifiedSignalRate(&target->VideoSignalInfo);ti->pfnReleaseModeInfo(targets,target);}
    v->pfnReleaseTargetModeSet(p->hFunctionalVidPn,targets);
    if(!NT_SUCCESS(status))return status;
    if(!hz)return STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_TARGET_MODE;
    BOOLEAN traceFirst=InterlockedCompareExchange(&a->LoggedCommit,1,0)==0;
    if(traceFirst)DadaRenderRecord(DadaRenderCommitVidPn,(NTSTATUS)(0x00020000u|(hz&0xffffu)));
    if(a->PanelOn) {
        status=A830SetRate(a,hz);
    } else {
        a->RefreshRate=hz;a->RefreshSynced=FALSE;status=STATUS_SUCCESS;
    }
    if(traceFirst)DadaRenderRecord(DadaRenderCommitVidPn,status);
    if(!NT_SUCCESS(status))return status;
    for(UINT k=0;k<p->PathCount;k++) {
        DXGK_SET_TIMING_PATH_INFO *pi=&p->pSetTimingPathInfo[k];
        pi->OutputFlags=0;
        pi->TargetState.TargetId=0;
        pi->TargetState.ConnectionStatus=14u;
        pi->TargetState.Reserved=0;
        pi->DiagnosticInfo=0x00ffffffu;
    }
    a->ScanoutFormat=committedFormat;
    a->ScanoutPitch=committedStride;
    a->Visible=TRUE;
    A830WakeDisplay(a);
    return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY AdjustedColorimetry2(HANDLE adapter,PDXGKARG_SETTARGETADJUSTEDCOLORIMETRY2 p) {
    A830_ADAPTER *a=adapter;
    if(!p || p->TargetId)return STATUS_INVALID_PARAMETER;
    ULONG white=p->SdrWhiteLevel?p->SdrWhiteLevel:200u;
    if(white<80u)white=80u;
    if(white>480u)white=480u;
    InterlockedExchange((volatile LONG *)&a->SdrWhiteLevel,(LONG)white);
    A830WakeDisplay(a);
    return STATUS_SUCCESS;
}
#ifndef STATUS_ALREADY_COMPLETE
#define STATUS_ALREADY_COMPLETE ((NTSTATUS)0x000000FFL)
#endif
static NTSTATUS APIENTRY DisplayDetectControl(HANDLE adapter,const DXGKARG_DISPLAYDETECTCONTROL *p) {
    A830_ADAPTER *a=adapter;
    if(!a || !p)return STATUS_INVALID_PARAMETER;
    UINT type=p->Type;
    if(type==1u && p->TargetId)return STATUS_INVALID_PARAMETER;
    if(type<1u || type>4u)return STATUS_INVALID_PARAMETER;
    if((type==1u || type==2u || type==3u) && !InterlockedCompareExchange(&a->ConnectionReported,0,0))
        InterlockedExchange(&a->ConnectionPending,1);
    return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY QueryConnectionChange(HANDLE adapter,DXGKARG_QUERYCONNECTIONCHANGE *p) {
    A830_ADAPTER *a=adapter;
    if(!a || !p)return STATUS_INVALID_PARAMETER;
    RtlZeroMemory(p,sizeof(*p));
    if(!InterlockedExchange(&a->ConnectionPending,0))
        return STATUS_ALREADY_COMPLETE;
    InterlockedExchange(&a->ConnectionReported,1);
    p->ConnectionChange.ConnectionChangeId=(ULONGLONG)InterlockedIncrement64(&a->ConnectionChangeId);
    p->ConnectionChange.TargetId=0;
    p->ConnectionChange.ConnectionStatus=10u;
    p->ConnectionChange.MonitorConnect.LinkTargetType=D3DKMDT_VOT_INTERNAL;
    return STATUS_SUCCESS;
}
#endif
static NTSTATUS APIENTRY HardwareCaps(HANDLE adapter,DXGKARG_QUERYVIDPNHWCAPABILITY *p) {
    UNREFERENCED_PARAMETER(adapter);if(p->SourceId || p->TargetId)return STATUS_INVALID_PARAMETER;
    RtlZeroMemory(&p->VidPnHWCaps,sizeof(p->VidPnHWCaps));p->VidPnHWCaps.DriverRotation=TRUE;return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY Palette(HANDLE adapter,const DXGKARG_SETPALETTE *p) {
    UNREFERENCED_PARAMETER(adapter);UNREFERENCED_PARAMETER(p);return STATUS_NOT_SUPPORTED;
}
static NTSTATUS APIENTRY PointerPosition(HANDLE adapter,const DXGKARG_SETPOINTERPOSITION *p) {
    UNREFERENCED_PARAMETER(adapter);
#ifdef DADA_UNIFIED_GPU
    if(p->VidPnSourceId)return STATUS_INVALID_PARAMETER;
    return p->Flags.Visible?STATUS_NOT_SUPPORTED:STATUS_SUCCESS;
#else
    UNREFERENCED_PARAMETER(p);return STATUS_NOT_SUPPORTED;
#endif
}
static NTSTATUS APIENTRY PointerShape(HANDLE adapter,const DXGKARG_SETPOINTERSHAPE *p) {
    UNREFERENCED_PARAMETER(adapter);UNREFERENCED_PARAMETER(p);return STATUS_NOT_SUPPORTED;
}
static NTSTATUS APIENTRY ScanLine(HANDLE adapter,DXGKARG_GETSCANLINE *p) {
    UNREFERENCED_PARAMETER(adapter);
    if(p->VidPnTargetId)return STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_TARGET;
    return STATUS_NOT_SUPPORTED;
}
static NTSTATUS StopOwnership(PVOID context,D3DDDI_VIDEO_PRESENT_TARGET_ID target,DXGK_DISPLAY_INFORMATION *display) {
    A830_ADAPTER *a=context;if(target && target!=D3DDDI_ID_UNINITIALIZED)return STATUS_INVALID_PARAMETER;
    *display=a->DisplayInfo;return A830AdapterStop(a);
}
static NTSTATUS SystemEnable(PVOID context,D3DDDI_VIDEO_PRESENT_TARGET_ID target,PDXGKARG_SYSTEM_DISPLAY_ENABLE_FLAGS flags,UINT *width,UINT *height,D3DDDIFORMAT *format) {
    UNREFERENCED_PARAMETER(flags);A830_ADAPTER *a=context;
    if((target && target!=D3DDDI_ID_UNINITIALIZED) || !a->Framebuffer)return STATUS_DEVICE_NOT_READY;
    *width=a->DisplayInfo.Width;*height=a->DisplayInfo.Height;*format=a->DisplayInfo.ColorFormat;return STATUS_SUCCESS;
}
static VOID SystemWrite(PVOID context,PVOID source,UINT width,UINT height,UINT stride,UINT x,UINT y) {
    A830_ADAPTER *a=context;
    if(!a->Framebuffer || !source || x>=a->DisplayInfo.Width || y>=a->DisplayInfo.Height || width>stride/4)return;
    width=min(width,a->DisplayInfo.Width-x);height=min(height,a->DisplayInfo.Height-y);
    for(UINT row=0;row<height;row++)RtlCopyMemory(a->Framebuffer+(SIZE_T)(row+y)*a->DisplayInfo.Pitch+(SIZE_T)x*4,
        (PUCHAR)source+(SIZE_T)row*stride,(SIZE_T)width*4);
    KeMemoryBarrier();
}
VOID A830DisplayDdi(DRIVER_INITIALIZATION_DATA *d) {
    d->DxgkDdiSetPalette=Palette;d->DxgkDdiSetPointerPosition=PointerPosition;d->DxgkDdiSetPointerShape=PointerShape;
    d->DxgkDdiGetScanLine=ScanLine;
    d->DxgkDdiIsSupportedVidPn=Supported;d->DxgkDdiRecommendFunctionalVidPn=Recommend;
    d->DxgkDdiEnumVidPnCofuncModality=Cofunc;d->DxgkDdiCommitVidPn=Commit;
    d->DxgkDdiSetVidPnSourceAddress=Address;d->DxgkDdiSetVidPnSourceAddressWithMultiPlaneOverlay=OverlayAddress;d->DxgkDdiSetVidPnSourceVisibility=Visible;
    d->DxgkDdiSetVidPnSourceAddressWithMultiPlaneOverlay2=OverlayAddress2;d->DxgkDdiSetVidPnSourceAddressWithMultiPlaneOverlay3=OverlayAddress3;
    d->DxgkDdiGetMultiPlaneOverlayCaps=OverlayCaps;d->DxgkDdiCheckMultiPlaneOverlaySupport=OverlaySupport;
    d->DxgkDdiCheckMultiPlaneOverlaySupport2=OverlaySupport2;d->DxgkDdiCheckMultiPlaneOverlaySupport3=OverlaySupport3;
    d->DxgkDdiUpdateActiveVidPnPresentPath=Update;d->DxgkDdiRecommendMonitorModes=MonitorModes;
    d->DxgkDdiQueryVidPnHWCapability=HardwareCaps;d->DxgkDdiStopDeviceAndReleasePostDisplayOwnership=StopOwnership;
    d->DxgkDdiSystemDisplayEnable=SystemEnable;d->DxgkDdiSystemDisplayWrite=SystemWrite;
#ifdef DADA_UNIFIED_GPU
    /* Keep WDDM 2.9 (0xE003) on CommitVidPn + QueryChildStatus: registering the
       partial WDDM 2.2 SetTimingsFromVidPn/DisplayDetectControl/QueryConnectionChange
       subset without companion SetTargetGamma/GetPostCompositionCaps DDIs causes
       Windows 11 26300 dxgkrnl to reject the target path (QDC_ALL_PATHS = 0). */
    d->DxgkDdiSetTargetAdjustedColorimetry2=AdjustedColorimetry2;
#endif
}

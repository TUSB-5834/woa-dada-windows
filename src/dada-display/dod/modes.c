#include "adapter.h"

D3DKMDT_VIDEO_SIGNAL_INFO DadaSignal(ULONG hz) {
    D3DKMDT_VIDEO_SIGNAL_INFO s={0};s.VideoStandard=D3DKMDT_VSS_OTHER;
    s.ActiveSize.cx=1200;s.ActiveSize.cy=2670;s.TotalSize.cx=1264;s.TotalSize.cy=2760;
    // This DSI command-mode panel exposes frame cadence through TE, not a
    // continuous RGB pixel/line clock. Keep the frame rate explicit while
    // leaving those video-mode frequencies unspecified, as KMDOD does.
    s.PixelRate=D3DKMDT_FREQUENCY_NOTSPECIFIED;s.VSyncFreq.Numerator=hz;s.VSyncFreq.Denominator=1;
    s.HSyncFreq.Numerator=s.HSyncFreq.Denominator=D3DKMDT_FREQUENCY_NOTSPECIFIED;
    s.ScanLineOrdering=D3DDDI_VSSLO_PROGRESSIVE;
    // VSyncFreqDivider is for Miracast and must be zero for an internal panel.
    s.AdditionalSignalInfo.VSyncFreqDivider=0;return s;
}
static ULONG SignalRate(const D3DKMDT_VIDEO_SIGNAL_INFO *s) {
    if(s->ActiveSize.cx!=1200 || s->ActiveSize.cy!=2670 ||
       s->TotalSize.cx!=1264 || s->TotalSize.cy!=2760 || !s->VSyncFreq.Denominator ||
       s->ScanLineOrdering!=D3DDDI_VSSLO_PROGRESSIVE)return 0;
    if(s->VSyncFreq.Numerator==D3DKMDT_FREQUENCY_NOTSPECIFIED &&
       s->VSyncFreq.Denominator==D3DKMDT_FREQUENCY_NOTSPECIFIED &&
       s->HSyncFreq.Numerator==D3DKMDT_FREQUENCY_NOTSPECIFIED &&
       s->HSyncFreq.Denominator==D3DKMDT_FREQUENCY_NOTSPECIFIED &&
       s->PixelRate==D3DKMDT_FREQUENCY_NOTSPECIFIED)return 120;
    const ULONG rates[]={60,90,120};
    for(ULONG i=0;i<RTL_NUMBER_OF(rates);i++)
        if((UINT64)s->VSyncFreq.Denominator*rates[i]==s->VSyncFreq.Numerator &&
            s->PixelRate==D3DKMDT_FREQUENCY_NOTSPECIFIED &&
            s->HSyncFreq.Numerator==D3DKMDT_FREQUENCY_NOTSPECIFIED &&
            s->HSyncFreq.Denominator==D3DKMDT_FREQUENCY_NOTSPECIFIED)return rates[i];
    return 0;
}
static BOOLEAN RotationSupported(D3DKMDT_VIDPN_PRESENT_PATH_ROTATION r) {return r>=D3DKMDT_VPPR_IDENTITY && r<=D3DKMDT_VPPR_ROTATE270;}
static BOOLEAN SourceShape(const DADA_ADAPTER *a,ULONG w,ULONG h) {return (w==a->Display.Width && h==a->Display.Height) || (w==a->Display.Height && h==a->Display.Width);}
static BOOLEAN PathSupport(D3DKMDT_VIDPN_PRESENT_PATH *path,const DXGKARG_ENUMVIDPNCOFUNCMODALITY *p) {
    BOOLEAN changed=FALSE;
    BOOLEAN pivot=p->EnumPivot.VidPnSourceId==path->VidPnSourceId && p->EnumPivot.VidPnTargetId==path->VidPnTargetId;
    if(!(pivot && p->EnumPivotType==D3DKMDT_EPT_SCALING) && path->ContentTransformation.Scaling==D3DKMDT_VPPS_UNPINNED) {
        RtlZeroMemory(&path->ContentTransformation.ScalingSupport,sizeof(path->ContentTransformation.ScalingSupport));
        path->ContentTransformation.ScalingSupport.Identity=1;changed=TRUE;
    }
    if(!(pivot && p->EnumPivotType==D3DKMDT_EPT_ROTATION) && path->ContentTransformation.Rotation==D3DKMDT_VPPR_UNPINNED) {
        RtlZeroMemory(&path->ContentTransformation.RotationSupport,sizeof(path->ContentTransformation.RotationSupport));
        path->ContentTransformation.RotationSupport.Identity=1;path->ContentTransformation.RotationSupport.Offset0=1;
        path->ContentTransformation.RotationSupport.Rotate90=1;path->ContentTransformation.RotationSupport.Rotate180=1;path->ContentTransformation.RotationSupport.Rotate270=1;changed=TRUE;
    }
    return changed;
}
static NTSTATUS Interface(DADA_ADAPTER *a,D3DKMDT_HVIDPN h,const DXGK_VIDPN_INTERFACE **v) {
    return a->Dxgk.DxgkCbQueryVidPnInterface(h,DXGK_VIDPN_INTERFACE_VERSION_V1,v);
}
static NTSTATUS SourceModes(DADA_ADAPTER *a,D3DKMDT_HVIDPN h,const DXGK_VIDPN_INTERFACE *v) {
    D3DKMDT_HVIDPNSOURCEMODESET set;const DXGK_VIDPNSOURCEMODESET_INTERFACE *i;
    NTSTATUS acquired=v->pfnAcquireSourceModeSet(h,0,&set,&i);
    if(NT_SUCCESS(acquired)) {
        const D3DKMDT_VIDPN_SOURCE_MODE *pinned=NULL;NTSTATUS pinnedStatus=i->pfnAcquirePinnedModeInfo(set,&pinned);
        if(NT_SUCCESS(pinnedStatus) && pinned) {
            BOOLEAN valid=pinned->Type==D3DKMDT_RMT_GRAPHICS && SourceShape(a,pinned->Format.Graphics.PrimSurfSize.cx,pinned->Format.Graphics.PrimSurfSize.cy) && pinned->Format.Graphics.PixelFormat==D3DDDIFMT_A8R8G8B8;
            i->pfnReleaseModeInfo(set,pinned);v->pfnReleaseSourceModeSet(h,set);
            return valid?STATUS_SUCCESS:STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_SOURCE_MODE;
        }
        v->pfnReleaseSourceModeSet(h,set);
        if(!NT_SUCCESS(pinnedStatus) && pinnedStatus!=STATUS_GRAPHICS_MODE_NOT_PINNED)return pinnedStatus;
    }
    NTSTATUS status=v->pfnCreateNewSourceModeSet(h,0,&set,&i);if(!NT_SUCCESS(status))return status;
    for(ULONG n=0;n<2;n++) {
        D3DKMDT_VIDPN_SOURCE_MODE *m=NULL;status=i->pfnCreateNewModeInfo(set,&m);
        if(!NT_SUCCESS(status))break;
        m->Type=D3DKMDT_RMT_GRAPHICS;
        m->Format.Graphics.PrimSurfSize.cx=n?a->Display.Height:a->Display.Width;
        m->Format.Graphics.PrimSurfSize.cy=n?a->Display.Width:a->Display.Height;
        m->Format.Graphics.VisibleRegionSize=m->Format.Graphics.PrimSurfSize;
        m->Format.Graphics.Stride=m->Format.Graphics.PrimSurfSize.cx*4;
        m->Format.Graphics.PixelFormat=D3DDDIFMT_A8R8G8B8;
        m->Format.Graphics.ColorBasis=D3DKMDT_CB_SCRGB;
        m->Format.Graphics.PixelValueAccessMode=D3DKMDT_PVAM_DIRECT;
        status=i->pfnAddMode(set,m);
        if(!NT_SUCCESS(status)){i->pfnReleaseModeInfo(set,m);break;}
    }
    if(NT_SUCCESS(status))status=v->pfnAssignSourceModeSet(h,0,set);
    if(!NT_SUCCESS(status))v->pfnReleaseSourceModeSet(h,set);return status;
}
static NTSTATUS TargetModes(DADA_ADAPTER *a,D3DKMDT_HVIDPN h,const DXGK_VIDPN_INTERFACE *v) {
    D3DKMDT_HVIDPNTARGETMODESET set;const DXGK_VIDPNTARGETMODESET_INTERFACE *i;
    NTSTATUS acquired=v->pfnAcquireTargetModeSet(h,0,&set,&i);
    if(NT_SUCCESS(acquired)) {
        const D3DKMDT_VIDPN_TARGET_MODE *pinned=NULL;NTSTATUS pinnedStatus=i->pfnAcquirePinnedModeInfo(set,&pinned);
        if(NT_SUCCESS(pinnedStatus) && pinned) {
            BOOLEAN valid=SignalRate(&pinned->VideoSignalInfo)!=0;
            i->pfnReleaseModeInfo(set,pinned);v->pfnReleaseTargetModeSet(h,set);
            return valid?STATUS_SUCCESS:STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_TARGET_MODE;
        }
        v->pfnReleaseTargetModeSet(h,set);
        if(!NT_SUCCESS(pinnedStatus) && pinnedStatus!=STATUS_GRAPHICS_MODE_NOT_PINNED)return pinnedStatus;
    }
    NTSTATUS status=v->pfnCreateNewTargetModeSet(h,0,&set,&i);if(!NT_SUCCESS(status))return status;
    ULONG rates[3]; ULONG rateCount=DadaModeRates(a,rates);
    for(ULONG n=0;n<rateCount;n++) {
        D3DKMDT_VIDPN_TARGET_MODE *m=NULL;status=i->pfnCreateNewModeInfo(set,&m);
        if(!NT_SUCCESS(status))break;
        D3DKMDT_VIDEO_PRESENT_TARGET_MODE_ID id=m->Id;
        RtlZeroMemory(m,sizeof(*m));m->Id=id;
        m->VideoSignalInfo=DadaSignal(rates[n]);
        // KMDOD without VSync control must leave every target frequency
        // unspecified. Keep this native desktop path independent of panel I/O.
        m->VideoSignalInfo.PixelRate=D3DKMDT_FREQUENCY_NOTSPECIFIED;
        m->VideoSignalInfo.VSyncFreq.Numerator=m->VideoSignalInfo.VSyncFreq.Denominator=D3DKMDT_FREQUENCY_NOTSPECIFIED;
        m->VideoSignalInfo.HSyncFreq.Numerator=m->VideoSignalInfo.HSyncFreq.Denominator=D3DKMDT_FREQUENCY_NOTSPECIFIED;
        // Initialize the newer field consistently with the unspecified mode.
        m->MinimumVSyncFreq=m->VideoSignalInfo.VSyncFreq;
        m->Preference=rates[n]==120?D3DKMDT_MP_PREFERRED:D3DKMDT_MP_NOTPREFERRED;
        DadaDisplayTraceData(L"LastTargetMode",m,sizeof(*m));
        status=i->pfnAddMode(set,m);
        DadaDisplayTrace(344,status,NULL);
        if(!NT_SUCCESS(status)){i->pfnReleaseModeInfo(set,m);break;}
    }
    if(NT_SUCCESS(status))status=v->pfnAssignTargetModeSet(h,0,set);
    if(!NT_SUCCESS(status))v->pfnReleaseTargetModeSet(h,set);return status;
}
static NTSTATUS SupportedInfo(HANDLE adapter,DXGKARG_ISSUPPORTEDVIDPN *p) {
    DADA_ADAPTER *a=adapter;p->IsVidPnSupported=FALSE;if(!p->hDesiredVidPn){p->IsVidPnSupported=TRUE;return STATUS_SUCCESS;}
    const DXGK_VIDPN_INTERFACE *v;NTSTATUS status=Interface(a,p->hDesiredVidPn,&v);if(!NT_SUCCESS(status))return status;
    D3DKMDT_HVIDPNTOPOLOGY topology;const DXGK_VIDPNTOPOLOGY_INTERFACE *t;
    status=v->pfnGetTopology(p->hDesiredVidPn,&topology,&t);if(!NT_SUCCESS(status))return status;
    SIZE_T count=0;status=t->pfnGetNumPaths(topology,&count);if(!NT_SUCCESS(status))return status;
    if(!count){p->IsVidPnSupported=TRUE;return STATUS_SUCCESS;}if(count!=1)return STATUS_SUCCESS;
    const D3DKMDT_VIDPN_PRESENT_PATH *path;
    status=t->pfnAcquireFirstPathInfo(topology,&path);if(!NT_SUCCESS(status))return status;
    p->IsVidPnSupported=!path->VidPnSourceId && !path->VidPnTargetId &&
        (RotationSupported(path->ContentTransformation.Rotation) || path->ContentTransformation.Rotation==D3DKMDT_VPPR_UNPINNED) &&
        (path->ContentTransformation.Scaling==D3DKMDT_VPPS_IDENTITY || path->ContentTransformation.Scaling==D3DKMDT_VPPS_UNPINNED);

    t->pfnReleasePathInfo(topology,path);return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY Supported(HANDLE adapter,DXGKARG_ISSUPPORTEDVIDPN *p) {
    NTSTATUS status=SupportedInfo(adapter,p);
    DadaDisplayTrace(p->IsVidPnSupported?320:321,status,NULL);return status;
}
static NTSTATUS CofuncModes(HANDLE adapter,const DXGKARG_ENUMVIDPNCOFUNCMODALITY *p) {
    DADA_ADAPTER *a=adapter;const DXGK_VIDPN_INTERFACE *v;
    NTSTATUS status=Interface(a,p->hConstrainingVidPn,&v);if(!NT_SUCCESS(status))return status;
    if(p->EnumPivotType!=D3DKMDT_EPT_VIDPNSOURCE){status=SourceModes(a,p->hConstrainingVidPn,v);DadaDisplayTrace(340,status,NULL);}
    if(NT_SUCCESS(status) && p->EnumPivotType!=D3DKMDT_EPT_VIDPNTARGET){status=TargetModes(a,p->hConstrainingVidPn,v);DadaDisplayTrace(341,status,NULL);}
    if(NT_SUCCESS(status)) {
        D3DKMDT_HVIDPNTOPOLOGY topology;const DXGK_VIDPNTOPOLOGY_INTERFACE *t;
        status=v->pfnGetTopology(p->hConstrainingVidPn,&topology,&t);if(!NT_SUCCESS(status))return status;
        const D3DKMDT_VIDPN_PRESENT_PATH *path;
        status=t->pfnAcquireFirstPathInfo(topology,&path);
        if(status==STATUS_GRAPHICS_NO_MORE_ELEMENTS_IN_DATASET || status==STATUS_GRAPHICS_DATASET_IS_EMPTY)return STATUS_SUCCESS;
        if(!NT_SUCCESS(status))return status;
        D3DKMDT_VIDPN_PRESENT_PATH supported=*path;
        if(PathSupport(&supported,p))status=t->pfnUpdatePathSupportInfo(topology,&supported);
        DadaDisplayTrace(342,status,NULL);
        t->pfnReleasePathInfo(topology,path);
    }
    return status;
}
static NTSTATUS APIENTRY Cofunc(HANDLE adapter,const DXGKARG_ENUMVIDPNCOFUNCMODALITY *p) {
    NTSTATUS status=CofuncModes(adapter,p);
    DadaDisplayTrace(70,status,&((DADA_ADAPTER *)adapter)->Display);return status;
}
static NTSTATUS APIENTRY Recommend(HANDLE adapter,const DXGKARG_RECOMMENDFUNCTIONALVIDPN *p) {
    UNREFERENCED_PARAMETER(adapter);UNREFERENCED_PARAMETER(p);return STATUS_GRAPHICS_NO_RECOMMENDED_FUNCTIONAL_VIDPN;
}
static NTSTATUS CommitModes(HANDLE adapter,const DXGKARG_COMMITVIDPN *p) {
    DADA_ADAPTER *a=adapter;if(p->AffectedVidPnSourceId && p->AffectedVidPnSourceId!=D3DDDI_ID_ALL)return STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_SOURCE;
    const DXGK_VIDPN_INTERFACE *v;NTSTATUS status=Interface(a,p->hFunctionalVidPn,&v);if(!NT_SUCCESS(status))return status;
    D3DKMDT_HVIDPNTOPOLOGY topology;const DXGK_VIDPNTOPOLOGY_INTERFACE *t;
    status=v->pfnGetTopology(p->hFunctionalVidPn,&topology,&t);if(!NT_SUCCESS(status))return status;
    SIZE_T count=0;status=t->pfnGetNumPaths(topology,&count);if(!NT_SUCCESS(status))return status;

    if(!count){a->Visible=FALSE;return STATUS_SUCCESS;}
    const D3DKMDT_VIDPN_PRESENT_PATH *path=NULL;
    status=t->pfnAcquireFirstPathInfo(topology,&path);if(!NT_SUCCESS(status))return status;
    D3DKMDT_VIDPN_PRESENT_PATH_ROTATION rotation=path->ContentTransformation.Rotation;
    BOOLEAN valid=RotationSupported(rotation);

    t->pfnReleasePathInfo(topology,path);
    if(!valid)return STATUS_GRAPHICS_VIDPN_MODALITY_NOT_SUPPORTED;
    D3DKMDT_HVIDPNSOURCEMODESET set;const DXGK_VIDPNSOURCEMODESET_INTERFACE *i;
    status=v->pfnAcquireSourceModeSet(p->hFunctionalVidPn,0,&set,&i);if(!NT_SUCCESS(status))return status;
    const D3DKMDT_VIDPN_SOURCE_MODE *m=NULL;status=i->pfnAcquirePinnedModeInfo(set,&m);
    if(status==STATUS_GRAPHICS_MODE_NOT_PINNED && !m)status=STATUS_SUCCESS;
    if(NT_SUCCESS(status) && m) {
        if(m->Type!=D3DKMDT_RMT_GRAPHICS || !SourceShape(a,m->Format.Graphics.PrimSurfSize.cx,m->Format.Graphics.PrimSurfSize.cy) || m->Format.Graphics.PixelFormat!=D3DDDIFMT_A8R8G8B8)
            status=STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_SOURCE_MODE;
        i->pfnReleaseModeInfo(set,m);
    }
    v->pfnReleaseSourceModeSet(p->hFunctionalVidPn,set);
    if(!NT_SUCCESS(status))return status;
    D3DKMDT_HVIDPNTARGETMODESET targets;const DXGK_VIDPNTARGETMODESET_INTERFACE *ti;
    status=v->pfnAcquireTargetModeSet(p->hFunctionalVidPn,0,&targets,&ti);
    if(!NT_SUCCESS(status))return status;
    const D3DKMDT_VIDPN_TARGET_MODE *target=NULL;
    status=ti->pfnAcquirePinnedModeInfo(targets,&target);
    ULONG hz=0;
    if(NT_SUCCESS(status) && target){hz=SignalRate(&target->VideoSignalInfo);ti->pfnReleaseModeInfo(targets,target);}
    v->pfnReleaseTargetModeSet(p->hFunctionalVidPn,targets);
    if(!NT_SUCCESS(status))return status;
    if(!hz)return STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_TARGET_MODE;
    KeWaitForSingleObject(&a->Lock,Executive,KernelMode,FALSE,NULL);
    status=DadaSetRate(a,hz);if(NT_SUCCESS(status)){a->Visible=TRUE;a->Rotation=rotation;}
    KeReleaseMutex(&a->Lock,FALSE);return status;
}
static NTSTATUS APIENTRY Commit(HANDLE adapter,const DXGKARG_COMMITVIDPN *p) {
    NTSTATUS status=CommitModes(adapter,p);
    DadaDisplayTrace(71,status,&((DADA_ADAPTER *)adapter)->Display);return status;
}
static NTSTATUS APIENTRY Visible(HANDLE adapter,const DXGKARG_SETVIDPNSOURCEVISIBILITY *p) {
    DADA_ADAPTER *a=adapter;if(p->VidPnSourceId && p->VidPnSourceId!=D3DDDI_ID_ALL)return STATUS_INVALID_PARAMETER;
    a->Visible=p->Visible;return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY Update(HANDLE adapter,const DXGKARG_UPDATEACTIVEVIDPNPRESENTPATH *p) {
    DADA_ADAPTER *a=adapter;
    if(p->VidPnPresentPathInfo.VidPnSourceId || p->VidPnPresentPathInfo.VidPnTargetId)return STATUS_INVALID_PARAMETER;
    if(!RotationSupported(p->VidPnPresentPathInfo.ContentTransformation.Rotation) ||
        p->VidPnPresentPathInfo.ContentTransformation.Scaling!=D3DKMDT_VPPS_IDENTITY)return STATUS_GRAPHICS_VIDPN_MODALITY_NOT_SUPPORTED;
    KeWaitForSingleObject(&a->Lock,Executive,KernelMode,FALSE,NULL);
    a->Rotation=p->VidPnPresentPathInfo.ContentTransformation.Rotation;
    KeReleaseMutex(&a->Lock,FALSE);return STATUS_SUCCESS;
}
static NTSTATUS MonitorModesInfo(HANDLE adapter,const DXGKARG_RECOMMENDMONITORMODES *p) {
    DADA_ADAPTER *a=adapter;if(p->VideoPresentTargetId)return STATUS_INVALID_PARAMETER;
    ULONG rates[3];ULONG rateCount=DadaModeRates(a,rates);
    const DXGK_MONITORSOURCEMODESET_INTERFACE *i=p->pMonitorSourceModeSetInterface;
    for(ULONG n=0;n<rateCount;n++) {
        D3DKMDT_MONITOR_SOURCE_MODE *m;
        NTSTATUS status=i->pfnCreateNewModeInfo(p->hMonitorSourceModeSet,&m);if(!NT_SUCCESS(status))return status;
        m->VideoSignalInfo=DadaSignal(rates[n]);m->Origin=D3DKMDT_MCO_DRIVER;
        m->Preference=rates[n]==120?D3DKMDT_MP_PREFERRED:D3DKMDT_MP_NOTPREFERRED;
        m->ColorBasis=D3DKMDT_CB_SRGB;
        m->ColorCoeffDynamicRanges.FirstChannel=m->ColorCoeffDynamicRanges.SecondChannel=8;
        m->ColorCoeffDynamicRanges.ThirdChannel=m->ColorCoeffDynamicRanges.FourthChannel=8;
        status=i->pfnAddMode(p->hMonitorSourceModeSet,m);
        if(!NT_SUCCESS(status)){i->pfnReleaseModeInfo(p->hMonitorSourceModeSet,m);return status;}
    }
    return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY MonitorModes(HANDLE adapter,const DXGKARG_RECOMMENDMONITORMODES *p) {
    NTSTATUS status=MonitorModesInfo(adapter,p);
    DadaDisplayTrace(322,status,NULL);return status;
}
static NTSTATUS APIENTRY HardwareCaps(HANDLE adapter,DXGKARG_QUERYVIDPNHWCAPABILITY *p) {
    UNREFERENCED_PARAMETER(adapter);if(p->SourceId || p->TargetId)return STATUS_INVALID_PARAMETER;
    RtlZeroMemory(&p->VidPnHWCaps,sizeof(p->VidPnHWCaps));p->VidPnHWCaps.DriverRotation=TRUE;DadaDisplayTrace(323,STATUS_SUCCESS,NULL);return STATUS_SUCCESS;
}
static NTSTATUS APIENTRY Palette(HANDLE adapter,const DXGKARG_SETPALETTE *p) {
    UNREFERENCED_PARAMETER(adapter);UNREFERENCED_PARAMETER(p);return STATUS_NOT_SUPPORTED;
}
static NTSTATUS APIENTRY PointerPosition(HANDLE adapter,const DXGKARG_SETPOINTERPOSITION *p) {
    UNREFERENCED_PARAMETER(adapter);
    if(p->VidPnSourceId)return STATUS_INVALID_PARAMETER;
    // A software-cursor driver still has to acknowledge hiding the HW cursor.
    NTSTATUS status=p->Flags.Visible?STATUS_NOT_SUPPORTED:STATUS_SUCCESS;
    DadaDisplayTrace(324,status,NULL);return status;
}
static NTSTATUS APIENTRY PointerShape(HANDLE adapter,const DXGKARG_SETPOINTERSHAPE *p) {
    UNREFERENCED_PARAMETER(adapter);UNREFERENCED_PARAMETER(p);DadaDisplayTrace(325,STATUS_NOT_SUPPORTED,NULL);return STATUS_NOT_SUPPORTED;
}
static NTSTATUS StopOwnership(PVOID context,D3DDDI_VIDEO_PRESENT_TARGET_ID target,DXGK_DISPLAY_INFORMATION *display) {
    DADA_ADAPTER *a=context;if(target && target!=D3DDDI_ID_UNINITIALIZED)return STATUS_INVALID_PARAMETER;
    *display=a->Display;return DadaAdapterStop(a);
}
static NTSTATUS SystemEnable(PVOID context,D3DDDI_VIDEO_PRESENT_TARGET_ID target,PDXGKARG_SYSTEM_DISPLAY_ENABLE_FLAGS flags,UINT *width,UINT *height,D3DDDIFORMAT *format) {
    UNREFERENCED_PARAMETER(flags);DADA_ADAPTER *a=context;
    if((target && target!=D3DDDI_ID_UNINITIALIZED) || !a->Framebuffer)return STATUS_DEVICE_NOT_READY;
    *width=a->Display.Width;*height=a->Display.Height;*format=a->Display.ColorFormat;return STATUS_SUCCESS;
}
static VOID SystemWrite(PVOID context,PVOID source,UINT width,UINT height,UINT stride,UINT x,UINT y) {
    DADA_ADAPTER *a=context;
    if(!a->Framebuffer || !source || x>=a->Display.Width || y>=a->Display.Height || width>stride/4)return;
    width=min(width,a->Display.Width-x);height=min(height,a->Display.Height-y);
    for(UINT row=0;row<height;row++)RtlCopyMemory(a->Framebuffer+(SIZE_T)(row+y)*a->Display.Pitch+(SIZE_T)x*4,
        (PUCHAR)source+(SIZE_T)row*stride,(SIZE_T)width*4);
    KeMemoryBarrier();
}
VOID DadaModesDdi(PKMDDOD_INITIALIZATION_DATA d) {
    d->DxgkDdiSetPalette=Palette;d->DxgkDdiSetPointerPosition=PointerPosition;d->DxgkDdiSetPointerShape=PointerShape;
    // A software display has neither scan-line queries nor hardware VSync
    // interrupt control. dxgkrnl rejects registering only one of this pair.
    d->DxgkDdiIsSupportedVidPn=Supported;
    d->DxgkDdiRecommendFunctionalVidPn=Recommend;d->DxgkDdiEnumVidPnCofuncModality=Cofunc;
    d->DxgkDdiCommitVidPn=Commit;d->DxgkDdiSetVidPnSourceVisibility=Visible;
    d->DxgkDdiUpdateActiveVidPnPresentPath=Update;d->DxgkDdiRecommendMonitorModes=MonitorModes;
    d->DxgkDdiQueryVidPnHWCapability=HardwareCaps;
    d->DxgkDdiStopDeviceAndReleasePostDisplayOwnership=StopOwnership;
    d->DxgkDdiSystemDisplayEnable=SystemEnable;d->DxgkDdiSystemDisplayWrite=SystemWrite;
}

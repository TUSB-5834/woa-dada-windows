// Windows host test using the actual SDK type, including its WDDM 2.9 tail.
#include <ntddk.h>
#include <dispmprt.h>
#include "../dod/target-mode.h"

__declspec(dllimport) void __stdcall ExitProcess(unsigned int code);

void *memcpy(void *destination,const void *source,size_t length) {
    UCHAR *d=destination;const UCHAR *s=source;
    for(size_t i=0;i<length;i++)d[i]=s[i];
    return destination;
}
void *memset(void *destination,int value,size_t length) {
    UCHAR *d=destination;
    for(size_t i=0;i<length;i++)d[i]=(UCHAR)value;
    return destination;
}

static int V1AddModeAcceptsTail(const D3DKMDT_VIDPN_TARGET_MODE *mode) {
    // Captured AddModeImpl checks both DWORDs against ~0 for interface V1.
    return mode->MinimumVSyncFreq.Numerator==D3DKMDT_FREQUENCY_UNINITIALIZED &&
        mode->MinimumVSyncFreq.Denominator==D3DKMDT_FREQUENCY_UNINITIALIZED;
}

void TestEntry(void) {
    struct {
        UINT64 Before;
        D3DKMDT_VIDPN_TARGET_MODE Mode;
        UINT64 After;
    } guarded;
    UCHAR *bytes=(UCHAR *)&guarded;
    for(SIZE_T i=0;i<sizeof(guarded);i++)bytes[i]=0xff;
    guarded.Mode.Id=37;
    D3DKMDT_VIDEO_SIGNAL_INFO signal={0};
    signal.VideoStandard=D3DKMDT_VSS_OTHER;
    signal.ActiveSize.cx=1200;signal.ActiveSize.cy=2670;
    signal.TotalSize.cx=1264;signal.TotalSize.cy=2760;
    signal.PixelRate=D3DKMDT_FREQUENCY_NOTSPECIFIED;
    signal.VSyncFreq.Numerator=signal.VSyncFreq.Denominator=D3DKMDT_FREQUENCY_NOTSPECIFIED;
    signal.HSyncFreq=signal.VSyncFreq;
    signal.ScanLineOrdering=D3DDDI_VSSLO_PROGRESSIVE;
    DadaInitializeTargetModeV1(&guarded.Mode,signal,D3DKMDT_MP_PREFERRED);
    if(!V1AddModeAcceptsTail(&guarded.Mode))ExitProcess(1);
    if(guarded.Mode.Id!=37 || guarded.Before!=~(UINT64)0 || guarded.After!=~(UINT64)0)ExitProcess(2);
    const UCHAR *actual=(const UCHAR *)&guarded.Mode.VideoSignalInfo;
    const UCHAR *expected=(const UCHAR *)&signal;
    for(SIZE_T i=0;i<sizeof(signal);i++)if(actual[i]!=expected[i])ExitProcess(3);
    if(guarded.Mode.WireFormatAndPreference.Value!=(UINT)D3DKMDT_MP_PREFERRED)ExitProcess(4);
    // A complete 120 Hz signal is valid in the V1 prefix, while its minimum
    // frequency tail still belongs to the OS factory.
    signal.VSyncFreq.Numerator=120;signal.VSyncFreq.Denominator=1;
    signal.HSyncFreq.Numerator=2760*120;signal.HSyncFreq.Denominator=1;
    signal.PixelRate=(UINT64)1264*2760*120;
    DadaInitializeTargetModeV1(&guarded.Mode,signal,D3DKMDT_MP_PREFERRED);
    if(!V1AddModeAcceptsTail(&guarded.Mode) || guarded.Mode.VideoSignalInfo.PixelRate!=signal.PixelRate)ExitProcess(7);
    // Replay the crash and the withdrawn recovery candidate: both violate V1.
    guarded.Mode.MinimumVSyncFreq.Numerator=120;
    guarded.Mode.MinimumVSyncFreq.Denominator=1;
    if(V1AddModeAcceptsTail(&guarded.Mode))ExitProcess(5);
    guarded.Mode.MinimumVSyncFreq.Numerator=guarded.Mode.MinimumVSyncFreq.Denominator=D3DKMDT_FREQUENCY_NOTSPECIFIED;
    if(V1AddModeAcceptsTail(&guarded.Mode))ExitProcess(6);
    ExitProcess(0);
}

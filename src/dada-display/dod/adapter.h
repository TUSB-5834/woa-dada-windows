#ifndef DADA_DOD_ADAPTER_H
#define DADA_DOD_ADAPTER_H
#include <ntddk.h>
#include <dispmprt.h>

#define DADA_TAG 'pDdD'
typedef struct {
    DXGKRNL_INTERFACE Dxgk;
    DXGK_DISPLAY_INFORMATION Display;
    PUCHAR Framebuffer, Clocks;
    SIZE_T Bytes;
    KMUTEX Lock;
    BOOLEAN AddedAhb, Started, Visible, PanelOn;
    BOOLEAN MonitorOn, AdapterOn;
    BOOLEAN PanelReady;
    BOOLEAN ControlsEnabled;
    ULONG Refresh, Dbv;
    volatile LONG FirstPresent;
    PUCHAR VsyncMdp;
    ULONG VsyncIntf, VsyncFrame;
    PEX_TIMER VsyncTimer;
    volatile LONG VsyncEnabled, VsyncNotifications, VsyncSyncStatus, VsyncFrames;
    volatile LONGLONG VsyncFirstTick, VsyncLastTick;
    D3DKMDT_VIDPN_PRESENT_PATH_ROTATION Rotation;
    UCHAR Brightness;
} DADA_ADAPTER;

NTSTATUS DadaPanelRead(UCHAR command, PULONG response, PULONG irq);
NTSTATUS DadaPanelBrightness(ULONG dbv, PULONG response, PULONG irq, PULONG previous);
NTSTATUS DadaPanelRefresh(ULONG hz, PULONG out);
NTSTATUS DadaPanelPower(BOOLEAN on);
NTSTATUS DadaMeasureTe(PULONG out);
VOID DadaModesDdi(PKMDDOD_INITIALIZATION_DATA d);
NTSTATUS DadaAdapterStop(PVOID context);
NTSTATUS APIENTRY DadaPresent(HANDLE context, const DXGKARG_PRESENT_DISPLAYONLY *p);
NTSTATUS DadaSetRate(DADA_ADAPTER *a, ULONG hz);
NTSTATUS DadaPanelReady(DADA_ADAPTER *a);
NTSTATUS DadaVsyncInit(DADA_ADAPTER *a);
VOID DadaVsyncStop(DADA_ADAPTER *a);
VOID DadaVsyncRecord(DADA_ADAPTER *a);
BOOLEAN DadaVsyncInterrupt(PVOID context, ULONG message);
NTSTATUS APIENTRY DadaVsyncControl(HANDLE context, DXGK_INTERRUPT_TYPE type, BOOLEAN enabled);
NTSTATUS APIENTRY DadaVsyncScanLine(HANDLE context, DXGKARG_GETSCANLINE *scan);
BOOLEAN DadaDisplayTraceInit(PUNICODE_STRING path);
BOOLEAN DadaDisplayControlsRequested(VOID);
VOID DadaDisplayTrace(ULONG stage, NTSTATUS status, const DXGK_DISPLAY_INFORMATION *display);
VOID DadaDisplayTraceData(PCWSTR name, PVOID data, ULONG bytes);
NTSTATUS DadaBrightnessInterface(PVOID context, PQUERY_INTERFACE query);
D3DKMDT_VIDEO_SIGNAL_INFO DadaSignal(ULONG hz);
static inline ULONG DadaModeRates(const DADA_ADAPTER *a, PULONG rates) {
    if (!a->ControlsEnabled) { rates[0] = 120; return 1; }
    rates[0] = 60; rates[1] = 90; rates[2] = 120; return 3;
}
#endif

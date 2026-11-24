#include "adapter.h"

#define DADA_MDP_BASE 0x0ae01000
#define DADA_MDP_BYTES 0x90000
static ULONG Read(DADA_ADAPTER *a, ULONG offset) {
    return READ_REGISTER_ULONG((PULONG)(a->VsyncMdp + a->VsyncIntf + offset));
}
static BOOLEAN Sample(PVOID context) {
    DADA_ADAPTER *a = context;
    if (!a->Started || !a->VsyncEnabled || !a->VsyncMdp) return FALSE;
    ULONG frame = Read(a, 0xac);
    if (frame == a->VsyncFrame) return FALSE;
    a->VsyncFrame = frame;
    DXGKARGCB_NOTIFY_INTERRUPT_DATA notification = {0};
    notification.InterruptType = DXGK_INTERRUPT_DISPLAYONLY_VSYNC;
    notification.DisplayOnlyVsync.VidPnTargetId = 0;
    a->Dxgk.DxgkCbNotifyInterrupt(a->Dxgk.DeviceHandle, &notification);
    a->Dxgk.DxgkCbQueueDpc(a->Dxgk.DeviceHandle);
    InterlockedIncrement(&a->VsyncNotifications);
    return TRUE;
}
static VOID Poll(PEX_TIMER timer, PVOID context) {
    UNREFERENCED_PARAMETER(timer);
    DADA_ADAPTER *a = context;
    if (!a->VsyncEnabled) return;
    BOOLEAN handled = FALSE;
    // The graphics kernel serializes this software interrupt path at its ISR
    // level even when ACPI exposes no interrupt line. Never notify at DPC IRQL
    // directly, and never synthesize a frame from the nominal refresh rate.
    NTSTATUS status = a->Dxgk.DxgkCbSynchronizeExecution(a->Dxgk.DeviceHandle,
                                                        Sample, a, 0, &handled);
    InterlockedExchange(&a->VsyncSyncStatus, status);
}
NTSTATUS DadaVsyncInit(DADA_ADAPTER *a) {
    if (!a->Dxgk.DxgkCbNotifyInterrupt || !a->Dxgk.DxgkCbQueueDpc ||
        !a->Dxgk.DxgkCbSynchronizeExecution) return STATUS_NOT_SUPPORTED;
    PHYSICAL_ADDRESS address; address.QuadPart = DADA_MDP_BASE;
    a->VsyncMdp = MmMapIoSpaceEx(address, DADA_MDP_BYTES, PAGE_READONLY | PAGE_NOCACHE);
    if (!a->VsyncMdp) return STATUS_INSUFFICIENT_RESOURCES;
    // Inherited SM8750 command-mode INTF bank. Read only: do not configure
    // DPU IRQs, reset scanout, change auto-refresh, or acknowledge a TE event.
    BOOLEAN found = FALSE;
    for (ULONG i = 0; i < 4; i++) {
        a->VsyncIntf = 0x34000 + i * 0x1000;
        ULONG tear = Read(a, 0x284), sync = Read(a, 0x288), refresh = Read(a, 0x2b4);
        if (tear != MAXULONG && sync != MAXULONG && refresh != MAXULONG &&
            (tear & 1) && (sync & 0x180000) == 0x180000 && refresh == 0x80000001) {
            found = TRUE; break;
        }
    }
    if (!found) return STATUS_DEVICE_CONFIGURATION_ERROR;
    a->VsyncFrame = Read(a, 0xac);
    a->VsyncTimer = ExAllocateTimer(Poll, a, EX_TIMER_HIGH_RESOLUTION);
    if (!a->VsyncTimer) return STATUS_INSUFFICIENT_RESOURCES;
    return STATUS_SUCCESS;
}
VOID DadaVsyncStop(DADA_ADAPTER *a) {
    InterlockedExchange(&a->VsyncEnabled, FALSE);
    if (a->VsyncTimer) {
        // Drain our own callback before unmapping its registers or freeing the
        // adapter. The callback never takes the passive adapter mutex.
        ExDeleteTimer(a->VsyncTimer, TRUE, TRUE, NULL);
        a->VsyncTimer = NULL;
    }
    if (a->VsyncMdp) MmUnmapIoSpace(a->VsyncMdp, DADA_MDP_BYTES);
    a->VsyncMdp = NULL;
}
NTSTATUS APIENTRY DadaVsyncControl(HANDLE context, DXGK_INTERRUPT_TYPE type, BOOLEAN enabled) {
    DADA_ADAPTER *a = context;
    if (type != DXGK_INTERRUPT_CRTC_VSYNC && type != DXGK_INTERRUPT_DISPLAYONLY_VSYNC)
        return STATUS_NOT_SUPPORTED;
    if (!a->Started || !a->VsyncTimer) return STATUS_DEVICE_NOT_READY;
    if (enabled) {
        a->VsyncFrame = Read(a, 0xac);
        InterlockedExchange(&a->VsyncEnabled, TRUE);
        ExSetTimer(a->VsyncTimer, -10000, 10000, NULL);
    } else {
        InterlockedExchange(&a->VsyncEnabled, FALSE);
        ExCancelTimer(a->VsyncTimer, NULL);
    }
    ULONG snapshot[] = {a->VsyncIntf, a->VsyncFrame, (ULONG)a->VsyncNotifications,
                        (ULONG)a->VsyncSyncStatus, enabled};
    DadaDisplayTraceData(L"VsyncControl", snapshot, sizeof(snapshot));
    DadaDisplayTrace(enabled ? 350 : 351, STATUS_SUCCESS, NULL);
    return STATUS_SUCCESS;
}
BOOLEAN DadaVsyncInterrupt(PVOID context, ULONG message) {
    UNREFERENCED_PARAMETER(message);
    return Sample(context);
}
NTSTATUS APIENTRY DadaVsyncScanLine(HANDLE context, DXGKARG_GETSCANLINE *scan) {
    DADA_ADAPTER *a = context;
    if (scan->VidPnTargetId) return STATUS_GRAPHICS_INVALID_VIDEO_PRESENT_TARGET;
    if (!a->Started || !a->VsyncMdp) return STATUS_DEVICE_NOT_READY;
    ULONG line = Read(a, 0x2b0) & 0xffff;
    scan->InVerticalBlank = line >= a->Display.Height;
    scan->ScanLine = scan->InVerticalBlank ? 0 : line;
    return STATUS_SUCCESS;
}

#include "adapter.h"
#include "rotation.h"

static DADA_RECT Rect(const RECT *r) {
    DADA_RECT value = {r->left, r->top, r->right, r->bottom}; return value;
}
NTSTATUS APIENTRY DadaPresent(HANDLE context, const DXGKARG_PRESENT_DISPLAYONLY *p) {
    DADA_ADAPTER *a = context;
    if (!p || p->VidPnSourceId || !p->pSource || ((ULONG_PTR)p->pSource & 3) || p->BytesPerPixel != 4 ||
        p->Pitch <= 0 || (p->Pitch & 3) || p->Pitch > 65536 || p->NumMoves > 4096 || p->NumDirtyRects > 4096 ||
        (p->NumMoves && !p->pMoves) || (p->NumDirtyRects && !p->pDirtyRect)) return STATUS_INVALID_PARAMETER;
    KeWaitForSingleObject(&a->Lock, Executive, KernelMode, FALSE, NULL);
    NTSTATUS status = STATUS_SUCCESS;
    if (!a->Started || !a->Framebuffer) { status = STATUS_DEVICE_NOT_READY; goto done; }
    if (!a->Visible || !a->MonitorOn) goto done;
    ULONG quarter = p->Flags.Rotate ? (ULONG)a->Rotation - (ULONG)D3DKMDT_VPPR_IDENTITY : 0;
    if (quarter > 3) { status = STATUS_INVALID_PARAMETER; goto done; }
    ULONG width = quarter & 1 ? a->Display.Height : a->Display.Width;
    ULONG height = quarter & 1 ? a->Display.Width : a->Display.Height;
    if ((ULONG)p->Pitch < width * 4) { status = STATUS_INVALID_PARAMETER; goto done; }
    for (ULONG i = 0; i < p->NumMoves; i++) {
        DADA_RECT r = Rect(&p->pMoves[i].DestRect);
        if (!DadaMoveValid(&r,p->pMoves[i].SourcePoint.x,p->pMoves[i].SourcePoint.y,width,height)) {
            status = STATUS_INVALID_PARAMETER; goto done;
        }
    }
    for (ULONG i = 0; i < p->NumDirtyRects; i++) {
        DADA_RECT r = Rect(&p->pDirtyRect[i]);
        if (!DadaRectValid(&r,width,height)) { status = STATUS_INVALID_PARAMETER; goto done; }
    }
    __try {
        for (ULONG i = 0; i < p->NumMoves; i++) {
            DADA_RECT r = Rect(&p->pMoves[i].DestRect);
            DadaRotatedMove(a->Framebuffer,a->Display.Pitch,a->Display.Width,a->Display.Height,
                           quarter,&r,p->pMoves[i].SourcePoint.x,p->pMoves[i].SourcePoint.y);
        }
        for (ULONG i = 0; i < p->NumDirtyRects; i++) {
            DADA_RECT r = Rect(&p->pDirtyRect[i]);
            DadaRotatedDirty(a->Framebuffer,a->Display.Pitch,a->Display.Width,a->Display.Height,
                            p->pSource,(ULONG)p->Pitch,quarter,&r);
        }
        KeMemoryBarrier();
        DadaLtpoOnPresent(a);
        if (InterlockedCompareExchange(&a->FirstPresent, 1, 0) == 0)
            DadaDisplayTrace(80, STATUS_SUCCESS, &a->Display);
    } __except (EXCEPTION_EXECUTE_HANDLER) { status = GetExceptionCode(); }
done:
    KeReleaseMutex(&a->Lock, FALSE);
    return status;
}

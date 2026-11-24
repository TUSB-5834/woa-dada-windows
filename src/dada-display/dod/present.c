#include "adapter.h"
#include "blit.h"

static DADA_RECT Rect(const RECT *r) {
    DADA_RECT value = {r->left, r->top, r->right, r->bottom}; return value;
}
NTSTATUS APIENTRY DadaPresent(HANDLE context, const DXGKARG_PRESENT_DISPLAYONLY *p) {
    DADA_ADAPTER *a = context;
    if (!p || p->VidPnSourceId || !p->pSource || p->BytesPerPixel != 4 || p->Pitch < 4800 ||
        p->Pitch > 65536 || p->NumMoves > 4096 || p->NumDirtyRects > 4096 ||
        (p->NumMoves && !p->pMoves) || (p->NumDirtyRects && !p->pDirtyRect)) return STATUS_INVALID_PARAMETER;
    for (ULONG i = 0; i < p->NumMoves; i++) {
        DADA_RECT r = Rect(&p->pMoves[i].DestRect);
        if (!DadaMoveValid(&r, p->pMoves[i].SourcePoint.x, p->pMoves[i].SourcePoint.y, 1200, 2670))
            return STATUS_INVALID_PARAMETER;
    }
    for (ULONG i = 0; i < p->NumDirtyRects; i++) {
        DADA_RECT r = Rect(&p->pDirtyRect[i]);
        if (!DadaRectValid(&r, 1200, 2670)) return STATUS_INVALID_PARAMETER;
    }
    KeWaitForSingleObject(&a->Lock, Executive, KernelMode, FALSE, NULL);
    NTSTATUS status = STATUS_DEVICE_NOT_READY;
    if (a->Started && a->Framebuffer) {
        status = STATUS_SUCCESS;
        __try {
            // pSource is supplied by dxgkrnl; catch inaccessible present pages.
            for (ULONG i = 0; i < p->NumMoves; i++) {
                DADA_RECT r = Rect(&p->pMoves[i].DestRect);
                DadaMove(a->Framebuffer, a->Display.Pitch, &r, p->pMoves[i].SourcePoint.x, p->pMoves[i].SourcePoint.y);
            }
            for (ULONG i = 0; i < p->NumDirtyRects; i++) {
                DADA_RECT r = Rect(&p->pDirtyRect[i]);
                DadaDirty(a->Framebuffer, a->Display.Pitch, p->pSource, (ULONG)p->Pitch, &r);
            }
            KeMemoryBarrier();
        } __except (EXCEPTION_EXECUTE_HANDLER) { status = GetExceptionCode(); }
    }
    KeReleaseMutex(&a->Lock, FALSE);
    return status;
}

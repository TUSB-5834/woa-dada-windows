#ifndef DADA_DOD_ROTATION_H
#define DADA_DOD_ROTATION_H
#include "blit.h"

/* quarter=0/1/2/3 means clockwise 0/90/180/270 degrees. */
static inline void DadaRotatedPoint(uint32_t w, uint32_t h, uint32_t quarter,
                                   int32_t x, int32_t y, int32_t *dx, int32_t *dy) {
    if (quarter == 1) { *dx = (int32_t)w - 1 - y; *dy = x; }
    else if (quarter == 2) { *dx = (int32_t)w - 1 - x; *dy = (int32_t)h - 1 - y; }
    else if (quarter == 3) { *dx = y; *dy = (int32_t)h - 1 - x; }
    else { *dx = x; *dy = y; }
}
static inline DADA_RECT DadaRotatedRect(uint32_t w, uint32_t h, uint32_t quarter,
                                       const DADA_RECT *r) {
    DADA_RECT out;
    if (quarter == 1) out = (DADA_RECT){(int32_t)w-r->Bottom,r->Left,(int32_t)w-r->Top,r->Right};
    else if (quarter == 2) out = (DADA_RECT){(int32_t)w-r->Right,(int32_t)h-r->Bottom,(int32_t)w-r->Left,(int32_t)h-r->Top};
    else if (quarter == 3) out = (DADA_RECT){r->Top,(int32_t)h-r->Right,r->Bottom,(int32_t)h-r->Left};
    else out = *r;
    return out;
}
static inline void DadaRotatedDirty(uint8_t *frame, uint32_t pitch, uint32_t w, uint32_t h,
                                   const uint8_t *source, uint32_t sourcePitch,
                                   uint32_t quarter, const DADA_RECT *r) {
    if (!quarter) { DadaDirty(frame,pitch,source,sourcePitch,r); return; }
    for (int32_t y=r->Top;y<r->Bottom;y++) {
        const uint32_t *row=(const uint32_t *)(source+(size_t)y*sourcePitch);
        for (int32_t x=r->Left;x<r->Right;x++) {
            int32_t dx,dy; DadaRotatedPoint(w,h,quarter,x,y,&dx,&dy);
            *(uint32_t *)(frame+(size_t)dy*pitch+(size_t)dx*4)=row[x];
        }
    }
}
static inline void DadaRotatedMove(uint8_t *frame, uint32_t pitch, uint32_t w, uint32_t h,
                                  uint32_t quarter, const DADA_RECT *dest, int32_t x, int32_t y) {
    DADA_RECT source={x,y,x+dest->Right-dest->Left,y+dest->Bottom-dest->Top};
    DADA_RECT d=DadaRotatedRect(w,h,quarter,dest),s=DadaRotatedRect(w,h,quarter,&source);
    DadaMove(frame,pitch,&d,s.Left,s.Top);
}
#endif

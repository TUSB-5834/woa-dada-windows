#ifndef DADA_DOD_BLIT_H
#define DADA_DOD_BLIT_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>

typedef struct { int32_t Left, Top, Right, Bottom; } DADA_RECT;
static inline int DadaRectValid(const DADA_RECT *r, uint32_t w, uint32_t h) {
    return r && r->Left >= 0 && r->Top >= 0 && r->Right >= r->Left && r->Bottom >= r->Top &&
           (uint32_t)r->Right <= w && (uint32_t)r->Bottom <= h;
}
static inline int DadaMoveValid(const DADA_RECT *r, int32_t x, int32_t y, uint32_t w, uint32_t h) {
    return DadaRectValid(r, w, h) && x >= 0 && y >= 0 &&
        (uint64_t)x + (uint32_t)(r->Right - r->Left) <= w &&
        (uint64_t)y + (uint32_t)(r->Bottom - r->Top) <= h;
}
static inline void DadaMove(uint8_t *frame, uint32_t pitch, const DADA_RECT *r, int32_t x, int32_t y) {
    int32_t height = r->Bottom - r->Top;
    size_t bytes = (size_t)(r->Right - r->Left) * 4;
    for (int32_t i = 0; i < height; i++) {
        int32_t row = r->Top > y ? height - 1 - i : i;
        memmove(frame + (size_t)(r->Top + row) * pitch + (size_t)r->Left * 4,
                frame + (size_t)(y + row) * pitch + (size_t)x * 4, bytes);
    }
}
static inline void DadaDirty(uint8_t *frame, uint32_t pitch, const uint8_t *source,
                              uint32_t sourcePitch, const DADA_RECT *r) {
    for (int32_t row = r->Top; row < r->Bottom; row++)
        memcpy(frame + (size_t)row * pitch + (size_t)r->Left * 4,
               source + (size_t)row * sourcePitch + (size_t)r->Left * 4,
               (size_t)(r->Right - r->Left) * 4);
}
#endif

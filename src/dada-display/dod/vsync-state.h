#ifndef DADA_VSYNC_STATE_H
#define DADA_VSYNC_STATE_H
#include <stdint.h>
// A stalled/invalid counter read is not a VSync. After a long gap resynchronize
// on the next sample rather than fabricating notifications for missed frames.
static inline uint32_t DadaVsyncFrameDelta(uint32_t previous, uint32_t current) {
    uint32_t delta = current - previous;
    return current != UINT32_MAX && delta <= 16 ? delta : 0;
}
#endif

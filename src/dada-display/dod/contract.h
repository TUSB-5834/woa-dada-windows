#ifndef DADA_DISPLAY_CONTRACT_H
#define DADA_DISPLAY_CONTRACT_H
#include <stdint.h>
#define DADA_FRAMEBUFFER_BASE 0xfc800000ull
#define DADA_FRAMEBUFFER_RESOURCE_BYTES 0x02000000ull
static inline int DadaFramebufferValid(uint32_t width, uint32_t height, uint32_t pitch,
                                       uint64_t address, uint64_t resource, uint64_t bytes) {
    if (width != 1200 || height != 2670 || pitch != 4800 || !address || (address & 3)) return 0;
    if (resource != DADA_FRAMEBUFFER_BASE || bytes != DADA_FRAMEBUFFER_RESOURCE_BYTES) return 0;
    uint64_t needed = (uint64_t)pitch * height;
    return address >= resource && address - resource <= bytes && needed <= bytes - (address - resource);
}
#endif

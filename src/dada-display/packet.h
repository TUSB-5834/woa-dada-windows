#ifndef DADA_DISPLAY_PACKET_H
#define DADA_DISPLAY_PACKET_H
#include <stdint.h>

#define DADA_PAYLOAD_MAX 64u
#define DADA_FIFO_WORDS 18u
typedef struct {
    uint32_t Words[DADA_FIFO_WORDS];
    uint32_t DmaBytes;
    uint32_t FifoWords;
} DADA_PACKET;

/* Embedded Qualcomm command header, not an on-wire MIPI header (no ECC here).
 * FIFO has an even-DWORD requirement; the extra DWORD is NOT DMA payload. */
static inline int DadaPacketBuild(DADA_PACKET *p, uint32_t type,
                                  const uint8_t *data, uint32_t length) {
    if (!p || !data || !length || length > DADA_PAYLOAD_MAX) return 0;
    if ((type == 0x05 || type == 0x06) && length != 1) return 0;
    if ((type == 0x15 || type == 0x37) && length != 2) return 0;
    if (type != 0x05 && type != 0x06 && type != 0x15 && type != 0x37 && type != 0x39) return 0;
    for (uint32_t i = 0; i < DADA_FIFO_WORDS; i++) p->Words[i] = 0;
    if (type == 0x39) {
        p->Words[0] = 0xc0390000u | length;
        p->DmaBytes = 4 + ((length + 3) & ~3u);
        for (uint32_t i = 0; i < p->DmaBytes - 4; i++) {
            uint32_t b = i < length ? data[i] : 255u;
            p->Words[1 + i / 4] |= b << ((i % 4) * 8);
        }
    } else {
        p->Words[0] = (type == 0x06 ? 0xa0000000u : 0x80000000u) |
                      (type << 16) | data[0] | (length == 2 ? (uint32_t)data[1] << 8 : 0);
        p->DmaBytes = 4;
    }
    p->FifoWords = (p->DmaBytes / 4 + 1) & ~1u;
    return 1;
}
#endif

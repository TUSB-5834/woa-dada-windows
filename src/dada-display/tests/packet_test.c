#include <assert.h>
#include <string.h>
#include "../packet.h"

int main(void) {
    DADA_PACKET p;
    const uint8_t read[] = {0x52}, max[] = {2, 0}, bl[] = {0x51, 0x01, 0x33};
    assert(DadaPacketBuild(&p, 6, read, 1));
    assert(p.Words[0] == 0xa0060052 && p.Words[1] == 0);
    assert(p.DmaBytes == 4 && p.FifoWords == 2);
    assert(DadaPacketBuild(&p, 0x37, max, 2));
    assert(p.Words[0] == 0x80370002);
    assert(DadaPacketBuild(&p, 0x39, bl, 3));
    assert(p.Words[0] == 0xc0390003 && p.Words[1] == 0xff330151);
    assert(p.DmaBytes == 8 && p.FifoWords == 2);
    uint8_t bytes[DADA_PAYLOAD_MAX];
    memset(bytes, 0x55, sizeof(bytes));
    for (uint32_t n = 1; n <= sizeof(bytes); n++) {
        assert(DadaPacketBuild(&p, 0x39, bytes, n));
        assert(p.DmaBytes == 4 + ((n + 3) & ~3u));
        assert(p.FifoWords * 4 >= p.DmaBytes && p.FifoWords <= DADA_FIFO_WORDS);
        for (uint32_t i = 0; i < p.DmaBytes - 4; i++)
            assert(((p.Words[1 + i / 4] >> (i % 4 * 8)) & 255) == (i < n ? 0x55 : 255));
        if (p.FifoWords * 4 > p.DmaBytes) assert(p.Words[p.FifoWords - 1] == 0);
    }
    assert(!DadaPacketBuild(&p, 0x39, bytes, sizeof(bytes) + 1));
    assert(!DadaPacketBuild(&p, 0x39, bytes, 0));
    assert(!DadaPacketBuild(&p, 6, bytes, 2));
    assert(!DadaPacketBuild(&p, 0x15, bytes, 1));
    assert(!DadaPacketBuild(&p, 0x44, bytes, 2));
    assert(!DadaPacketBuild(&p, 5, 0, 1));
    assert(!DadaPacketBuild(0, 5, read, 1));
    return 0;
}

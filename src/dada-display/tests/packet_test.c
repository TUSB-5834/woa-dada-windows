#include <assert.h>
#include <string.h>
#include "../packet.h"
#include "../rates.h"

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
    DADA_MODE_COMMAND commands[7];
    const uint32_t rates[DADA_RATE_COUNT] = {24, 30, 40, 60, 90, 120};
    const uint8_t expectedSkip[DADA_RATE_COUNT] = {4, 3, 2, 1, 0, 0};
    for (uint32_t i = 0; i < DADA_RATE_COUNT; i++) {
        uint32_t hz = rates[i];
        assert(DadaRateSupported(hz));
        uint32_t n = DadaRateCommands(hz, commands);
        assert(n == (hz == 120 ? 5u : 7u));
        for (uint32_t j = 0; j < n; j++)
            assert(DadaPacketBuild(&p, commands[j].Type, commands[j].Data, commands[j].Length));
        assert(commands[3].Data[0] == 0x6c && commands[3].Data[1] == (hz == 90 ? 3 : 2));
        if (expectedSkip[i]) {
            assert(commands[4].Type == 0x39 && commands[4].Length == 4);
            assert(commands[4].Data[0] == 0x71 && commands[4].Data[1] == 0x01 &&
                   commands[4].Data[2] == expectedSkip[i] && commands[4].Data[3] == 0x00);
        } else {
            assert(commands[4].Type == 0x15 && commands[4].Length == 2);
            assert(commands[4].Data[0] == 0x71 && commands[4].Data[1] == 0x00);
        }
        assert(DadaRateFromPeriod(10000000 / hz) == hz);
        // Hardware TE on dada runs ~1.6% fast; verify all 6 modes match cleanly.
        assert(DadaRateFromPeriod((uint32_t)((10000000ull * 1000ull) / (hz * 1016ull))) == hz);
    }
    assert(!DadaRateSupported(144));
    assert(!DadaRateSupported(48));
    assert(!DadaRateCommands(144, commands));
    assert(!DadaRateCommands(60, 0));
    assert(!DadaRateFromPeriod(0));
    assert(!DadaRateFromPeriod(500000));
    assert(!DadaRateFromPeriod(370000));
    assert(DadaRateFromPeriod(82105) == 120);
    return 0;
}

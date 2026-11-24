#include <assert.h>
#include <limits.h>
#include "../dod/blit.h"

int main(void) {
    uint32_t frame[8 * 8], original[8 * 8], expected[8 * 8];
    const DADA_RECT targets[] = {{1,1,7,7}, {0,0,6,6}, {2,2,8,8}, {2,0,8,6}, {0,2,6,8}};
    const int32_t starts[][2] = {{0,0}, {1,1}, {0,0}, {0,2}, {2,0}};
    for (size_t n = 0; n < sizeof(targets)/sizeof(*targets); n++) {
        for (uint32_t i = 0; i < 64; i++) frame[i] = original[i] = expected[i] = i;
        const DADA_RECT *r = &targets[n];
        assert(DadaMoveValid(r, starts[n][0], starts[n][1], 8, 8));
        for (int32_t y = r->Top; y < r->Bottom; y++)
            for (int32_t x = r->Left; x < r->Right; x++)
                expected[y*8+x] = original[(y-r->Top+starts[n][1])*8+x-r->Left+starts[n][0]];
        DadaMove((uint8_t*)frame, 32, r, starts[n][0], starts[n][1]);
        assert(!memcmp(frame, expected, sizeof(frame)));
    }
    uint32_t source[10*8];
    for (uint32_t i = 0; i < 80; i++) source[i] = 0xabc00000+i;
    DADA_RECT dirty = {1,2,7,6};
    memcpy(expected, frame, sizeof(frame));
    for (int32_t y = dirty.Top; y < dirty.Bottom; y++)
        for (int32_t x = dirty.Left; x < dirty.Right; x++) expected[y*8+x] = source[y*10+x];
    DadaDirty((uint8_t*)frame, 32, (uint8_t*)source, 40, &dirty);
    assert(!memcmp(frame, expected, sizeof(frame)));
    DADA_RECT bad[] = {{-1,0,2,2},{0,0,9,1},{2,0,1,1},{0,0,INT_MAX,INT_MAX}};
    for (size_t i = 0; i < sizeof(bad)/sizeof(*bad); i++) assert(!DadaRectValid(&bad[i],8,8));
    assert(!DadaMoveValid(&dirty, INT_MAX, INT_MAX, 8, 8));
    assert(!DadaMoveValid(&dirty, 3, 3, 8, 8));
    return 0;
}

#include <assert.h>
#include "../dod/vsync-state.h"
int main(void) {
    assert(!DadaVsyncFrameDelta(100, 100));
    assert(DadaVsyncFrameDelta(100, 101) == 1);
    assert(DadaVsyncFrameDelta(100, 103) == 3);
    assert(DadaVsyncFrameDelta(100, 116) == 16);
    assert(!DadaVsyncFrameDelta(100, 117));
    assert(!DadaVsyncFrameDelta(100, UINT32_MAX));
    assert(!DadaVsyncFrameDelta(100, 0));
    assert(DadaVsyncFrameDelta(UINT32_MAX - 1, 0) == 2);
    assert(!DadaVsyncFrameDelta(0, 0x80000000));
    return 0;
}

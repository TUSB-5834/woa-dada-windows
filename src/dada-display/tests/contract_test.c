#include <assert.h>
#include "../dod/contract.h"
int main(void) {
    uint64_t base = DADA_FRAMEBUFFER_BASE, size = DADA_FRAMEBUFFER_RESOURCE_BYTES;
    assert(DadaFramebufferValid(1200,2670,4800,base,base,size));
    assert(DadaFramebufferValid(1200,2670,4800,base+size-4800ull*2670,base,size));
    assert(!DadaFramebufferValid(1200,2670,4800,base+size-4800ull*2670+4,base,size));
    assert(!DadaFramebufferValid(1200,2670,4800,base-4,base,size));
    assert(!DadaFramebufferValid(1200,2670,4800,0,base,size));
    assert(!DadaFramebufferValid(1200,2670,4800,UINT64_MAX-3,base,size));
    assert(!DadaFramebufferValid(1024,768,4096,base,base,size));
    assert(!DadaFramebufferValid(1200,2670,4799,base,base,size));
    assert(!DadaFramebufferValid(1200,2670,4800,base,base,size+4096));
    return 0;
}

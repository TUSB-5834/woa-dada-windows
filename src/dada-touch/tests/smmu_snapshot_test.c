/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../drv/smmu_snapshot.h"
static uint32_t regs[1024];
static unsigned reads;
static uint32_t rd(void *cookie, uint32_t offset)
{
    assert(cookie == regs && !(offset % 4) && offset < 0x1000); reads++;
    return regs[offset / 4];
}
static void setup(void)
{
    memset(regs, 0, sizeof(regs)); regs[0x20/4] = 8; reads = 0;
    regs[0x800/4] = 0x80000060; regs[0xc00/4] = 0x10000;
}
int main(void)
{
    DSS_SNAPSHOT s; uint32_t before[1024];
    setup(); memcpy(before, regs, sizeof(regs)); DssRead(&s, regs, rd);
    assert(!s.dma_guard_reason && s.free_slots == 7 && s.stream[0].slot == 0 && s.stream[1].slot == UINT32_MAX);
    assert(!memcmp(before, regs, sizeof(regs)));
    regs[0xc00/4] = 127; DssRead(&s, regs, rd);
    assert(s.dma_guard_reason == 4 && s.stream[0].s2cr == 127); /* Could be emulated bypass: requires CB evidence. */
    setup(); regs[0x804/4] = 0x800000b6; regs[0xc04/4] = 0x20000; DssRead(&s, regs, rd);
    assert(s.dma_guard_reason == 5);
    setup(); regs[0x804/4] = 0x800000a3; regs[0xc04/4] = 0x10001; DssRead(&s, regs, rd);
    assert(s.dma_guard_reason == 7);
    setup(); regs[0x804/4] = 0x80010060; DssRead(&s, regs, rd);
    assert(s.dma_guard_reason == 9 && s.stream[0].matches == 2);
    setup(); regs[0x800/4] = 0; DssRead(&s, regs, rd); assert(s.dma_guard_reason == 3);
    setup(); regs[0x20/4] = 0; DssRead(&s, regs, rd); assert(s.dma_guard_reason == 1 && reads == 3);
    setup(); regs[0x804/4] = UINT32_MAX; DssRead(&s, regs, rd); assert(s.dma_guard_reason == 2);
    setup(); regs[0x20/4] = 255; DssRead(&s, regs, rd); assert(s.free_slots == 127 && !s.dma_guard_reason);
    setup(); regs[0x20/4] = 1; DssRead(&s, regs, rd); assert(s.dma_guard_reason == 8);
    puts("Read-only SMMU tests passed: bounds, masked/duplicate matches, translating/fault contexts, absent mappings and free-slot limits");
}

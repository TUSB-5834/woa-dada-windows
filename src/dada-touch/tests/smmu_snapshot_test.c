/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../drv/smmu_snapshot.h"
static uint32_t regs[0x100000/4], before[0x100000/4];
static unsigned reads;
static unsigned writes, write_blocked;
static void wr(void *cookie, uint32_t offset, uint32_t value)
{
    assert(cookie == regs && offset >= 0xc00 && offset < 0xe00 && !(offset & 3));
    assert(!(((value >> 16) & 3u) == 0 && (value & 255u) >= 83));
    writes++;
    if (!write_blocked) regs[offset / 4] = value;
}
static uint32_t rd(void *cookie, uint32_t offset)
{
    assert(cookie == regs && !(offset % 4) && offset < sizeof(regs));
    if (offset >= 0x800 && offset < 0xc00) assert(offset < 0xa00); /* No unreliable groups above 127. */
    reads++;
    return regs[offset / 4];
}
static void setup(void)
{
    memset(regs, 0, sizeof(regs)); regs[0x20/4] = 8; regs[0x24/4] = (5u << 28) | 8; reads = 0;
    regs[0x800/4] = 0x80000060; regs[0xc00/4] = 0x10000;
}
int main(void)
{
    DSS_SNAPSHOT s;
    setup(); memcpy(before, regs, sizeof(regs)); DssRead(&s, regs, rd, sizeof(regs));
    assert(!s.dma_guard_reason && s.free_slots == 7 && s.stream[0].slot == 0 && s.stream[1].slot == UINT32_MAX);
    assert(!memcmp(before, regs, sizeof(regs)));
    regs[0xc00/4] = 127; DssRead(&s, regs, rd, sizeof(regs));
    assert(s.dma_guard_reason == 10 && s.stream[0].s2cr == 127); /* Out-of-range context index is rejected. */
    setup(); regs[0x804/4] = 0x800000b6; regs[0xc04/4] = 0x20000; DssRead(&s, regs, rd, sizeof(regs));
    assert(s.dma_guard_reason == 5);
    setup(); regs[0x804/4] = 0x800000a3; regs[0xc04/4] = 0x10001; DssRead(&s, regs, rd, sizeof(regs));
    assert(s.dma_guard_reason == 7);
    setup(); regs[0x804/4] = 0x80010060; DssRead(&s, regs, rd, sizeof(regs));
    assert(s.dma_guard_reason == 9 && s.stream[0].matches == 2);
    setup(); regs[0x800/4] = 0; DssRead(&s, regs, rd, sizeof(regs)); assert(s.dma_guard_reason == 3);
    setup(); regs[0x20/4] = 0; DssRead(&s, regs, rd, sizeof(regs)); assert(s.dma_guard_reason == 1 && reads == 4);
    setup(); regs[0x804/4] = UINT32_MAX; DssRead(&s, regs, rd, sizeof(regs)); assert(s.dma_guard_reason == 2);
    setup(); regs[0x20/4] = 255; DssRead(&s, regs, rd, sizeof(regs)); assert(s.free_slots == 127 && !s.dma_guard_reason);
    setup(); regs[0x20/4] = 1; DssRead(&s, regs, rd, sizeof(regs)); assert(s.dma_guard_reason == 8);
    setup(); regs[0xc00/4] = 0; regs[0x1000/4] = 0x10000;
    DssRead(&s, regs, rd, sizeof(regs));
    assert(!s.dma_guard_reason && s.stream[0].dma_path == 2 && s.stream[0].cb_offset == 0x40000);
    memcpy(before, regs, sizeof(regs)); DssRead(&s, regs, rd, sizeof(regs)); assert(!memcmp(before, regs, sizeof(regs)));
    regs[0x40000/4] = 1; DssRead(&s, regs, rd, sizeof(regs)); assert(s.dma_guard_reason == 4);
    regs[0x40000/4] = 0x80; DssRead(&s, regs, rd, sizeof(regs)); assert(!s.dma_guard_reason && s.stream[0].dma_path == 2);
    regs[0x40000/4] = 0; regs[0x1000/4] = 0; DssRead(&s, regs, rd, sizeof(regs)); assert(s.dma_guard_reason == 4);
    regs[0x1000/4] = 0x10000; DssRead(&s, regs, rd, 0x1000); assert(s.dma_guard_reason == 10);
    regs[0x40000/4] = UINT32_MAX; DssRead(&s, regs, rd, sizeof(regs)); assert(s.dma_guard_reason == 2);
    setup(); regs[0x24/4] = 0xa0000008; regs[0xc00/4] = 7; regs[(0x10000 + 7*4)/4] = 0x10000;
    DssRead(&s, regs, rd, sizeof(regs)); assert(!s.dma_guard_reason && s.stream[0].cb_offset == 0xf0000);
    regs[0x24/4] = 0xf0000008; DssRead(&s, regs, rd, sizeof(regs)); assert(s.dma_guard_reason == 10);
    setup(); regs[0xc00/4] = 0x100ff; DssRead(&s, regs, rd, sizeof(regs));
    assert(!s.dma_guard_reason && s.stream[0].dma_path == 1 && s.stream[0].cb_offset == UINT32_MAX);
    /* Exact dma7 device values: stage 1 disabled despite nonzero controls. */
    setup(); regs[0x20/4] = 0x4c017e7f; regs[0x24/4] = 0x60000053; regs[0x28/4] = 0x5111;
    regs[0/4] = 0x2c0406; regs[0xc00/4] = 0; regs[0x1000/4] = 0x1f000; regs[0x80000/4] = 0x0a9f00e0;
    memcpy(before, regs, sizeof(regs)); DssRead(&s, regs, rd, sizeof(regs));
    assert(!s.dma_guard_reason && s.stream[0].dma_path == 2 && s.stream[0].cb_offset == 0x80000);
    assert(!memcmp(before, regs, sizeof(regs)));
    regs[0x80000/4] |= 1; DssRead(&s, regs, rd, sizeof(regs)); assert(s.dma_guard_reason == 4);
    regs[0x80000/4] &= ~1u; regs[0x1000/4] = 0x2f000;
    DssRead(&s, regs, rd, sizeof(regs)); assert(s.dma_guard_reason == 4);
    setup(); regs[0x800/4] = 0; writes = write_blocked = 0;
    assert(DssRestoreControl(regs, rd, wr, 0xc00, 0xff, 83) == DSS_RESTORE_SKIPPED && !writes);
    assert(DssRestoreControl(regs, rd, wr, 0xc00, 0x30000, 83) == DSS_RESTORE_SKIPPED && !writes);
    assert(DssRestoreControl(regs, rd, wr, 0xbfc, 1, 83) == DSS_RESTORE_BAD_CONFIG && !writes);
    regs[0x800/4] = 0x80000060;
    assert(DssRestoreControl(regs, rd, wr, 0xc00, 1, 83) == DSS_RESTORE_BUSY && !writes);
    regs[0x800/4] = 0;
    assert(DssRestoreControl(regs, rd, wr, 0xc00, 1, 83) == DSS_RESTORE_OK && writes == 1 && regs[0xc00/4] == 1);
    assert(DssRestoreControl(regs, rd, wr, 0xc00, 0x100ff, 83) == DSS_RESTORE_OK);
    assert(DssRestoreControl(regs, rd, wr, 0xc00, 0x20000, 83) == DSS_RESTORE_OK);
    write_blocked = 1;
    assert(DssRestoreControl(regs, rd, wr, 0xc00, 1, 83) == DSS_RESTORE_IO_ERROR);
    puts("SMMU DMA guard tests passed: hardware/emulated bypass, active translation and fault rejection, 4K/64K layout, read-only bounds and capped stream groups");
}

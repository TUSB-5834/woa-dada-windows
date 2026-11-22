/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "smmu_snapshot.h"
#include <string.h>
void DssRead(DSS_SNAPSHOT *s, void *cookie, uint32_t (*read)(void *, uint32_t))
{
    static const uint32_t sid[] = {0x60, 0xb6, 0xa3};
    memset(s, 0, sizeof(*s));
    for (unsigned i = 0; i < 3; i++) s->stream[i].slot = UINT32_MAX;
    s->idr0 = read(cookie, 0x20); s->idr1 = read(cookie, 0x24); s->idr2 = read(cookie, 0x28);
    unsigned count = s->idr0 & 255u;
    if (s->idr0 == UINT32_MAX || !count) { s->dma_guard_reason = 1; return; }
    for (unsigned slot = 0; slot < count; slot++) {
        uint32_t smr = read(cookie, 0x800 + slot * 4);
        if (smr == UINT32_MAX) { s->dma_guard_reason = 2; return; }
        if (!(smr & 0x80000000u)) { if (slot < 128) s->free_slots++; continue; }
        for (unsigned i = 0; i < 3; i++) {
            if (((smr ^ sid[i]) & ~(smr >> 16) & 0x7fffu) != 0) continue;
            DSS_STREAM *t = &s->stream[i]; t->matches++;
            if (t->matches == 1) {
                t->slot = slot; t->smr = smr; t->s2cr = read(cookie, 0xc00 + slot * 4);
                if (t->s2cr == UINT32_MAX) { s->dma_guard_reason = 2; return; }
            }
        }
    }
    for (unsigned i = 0; i < 3; i++) if (s->stream[i].matches > 1) { s->dma_guard_reason = 9; return; }
    if (!s->stream[0].matches) { s->dma_guard_reason = 3; return; }
    unsigned needed = 0;
    for (unsigned i = 0; i < 3; i++) {
        if (!s->stream[i].matches) { needed++; continue; }
        if ((s->stream[i].s2cr & (3u << 16)) != (1u << 16)) { s->dma_guard_reason = 4 + i; return; }
        if (s->stream[i].s2cr != s->stream[0].s2cr) { s->dma_guard_reason = 7; return; }
    }
    if (needed > s->free_slots) s->dma_guard_reason = 8;
}

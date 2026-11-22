/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "smmu_snapshot.h"
#include <string.h>
static void path(DSS_SNAPSHOT *s, DSS_STREAM *t, void *cookie,
                 uint32_t (*read)(void *, uint32_t), uint32_t bytes)
{
    unsigned type = (t->s2cr >> 16) & 3u;
    if (type == 1) { t->dma_path = 1; return; }
    if (type != 0 || s->idr1 == UINT32_MAX) return;
    unsigned cb = t->s2cr & 255u, count = s->idr1 & 255u;
    unsigned shift = (s->idr1 & 0x80000000u) ? 16 : 12;
    unsigned pages = 1u << (((s->idr1 >> 28) & 7u) + 1);
    uint64_t base = (uint64_t)pages << shift;
    uint64_t offset = base + ((uint64_t)cb << shift);
    uint64_t cbar = (1u << shift) + cb * 4u;
    if (cb >= count || offset + 4 > bytes || cbar + 4 > bytes) {
        s->dma_guard_reason = 10; return;
    }
    t->cb_offset = (uint32_t)offset;
    t->cbar = read(cookie, (uint32_t)cbar); t->sctlr = read(cookie, (uint32_t)offset);
    if (t->cbar == UINT32_MAX || t->sctlr == UINT32_MAX) { s->dma_guard_reason = 2; return; }
    /* SCTLR.M disables stage-1 translation; fault/interrupt control bits may
     * remain set. CBAR must also bypass stage 2. Never copy an active context. */
    if (!(t->sctlr & 1u) && ((t->cbar >> 16) & 3u) == 1) t->dma_path = 2;
}
void DssRead(DSS_SNAPSHOT *s, void *cookie, uint32_t (*read)(void *, uint32_t), uint32_t bytes)
{
    static const uint32_t sid[] = {0x60, 0xb6, 0xa3};
    memset(s, 0, sizeof(*s));
    for (unsigned i = 0; i < 3; i++) {
        s->stream[i].slot = s->stream[i].cbar = s->stream[i].sctlr = s->stream[i].cb_offset = UINT32_MAX;
    }
    s->first_free[0] = s->first_free[1] = UINT32_MAX;
    if (bytes < 0x1000) { s->dma_guard_reason = 10; return; }
    s->idr0 = read(cookie, 0x20); s->idr1 = read(cookie, 0x24); s->idr2 = read(cookie, 0x28);
    s->global_control = read(cookie, 0);
    unsigned count = s->idr0 & 255u;
    if (s->idr0 == UINT32_MAX || !count) { s->dma_guard_reason = 1; return; }
    /* Qualcomm firmware only reliably emulates the first 128 groups; Linux
     * also limits these on affected implementations. Never scan beyond them. */
    s->scanned_groups = count < 128 ? count : 128;
    for (unsigned slot = 0; slot < s->scanned_groups; slot++) {
        uint32_t smr = read(cookie, 0x800 + slot * 4);
        if (smr == UINT32_MAX) { s->dma_guard_reason = 2; return; }
        if (!(smr & 0x80000000u)) {
            if (s->free_slots < 2) s->first_free[s->free_slots] = slot;
            s->free_slots++; continue;
        }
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
        path(s, &s->stream[i], cookie, read, bytes);
        if (s->dma_guard_reason) return;
        if (!s->stream[i].dma_path) { s->dma_guard_reason = 4 + i; return; }
        if (s->stream[i].s2cr != s->stream[0].s2cr) { s->dma_guard_reason = 7; return; }
    }
    if (needed > s->free_slots) s->dma_guard_reason = 8;
}

int DssRestoreControl(void *cookie, uint32_t (*read)(void *, uint32_t),
                      void (*write)(void *, uint32_t, uint32_t), uint32_t offset,
                      uint32_t original, uint32_t banks)
{
    if (!read || !write || offset < 0xc00 || offset >= 0xe00 || (offset & 3) || !banks || banks > 255)
        return DSS_RESTORE_BAD_CONFIG;
    uint32_t slot = (offset - 0xc00) / 4, type = (original >> 16) & 3;
    uint32_t smr = read(cookie, 0x800 + slot * 4);
    if (smr & 0x80000000u) return DSS_RESTORE_BUSY;
    if (type == 3 || (type == 0 && (original & 255u) >= banks)) return DSS_RESTORE_SKIPPED;
    write(cookie, offset, original);
    return read(cookie, offset) == original ? DSS_RESTORE_OK : DSS_RESTORE_IO_ERROR;
}

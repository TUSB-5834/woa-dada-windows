/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "report_format.h"
#include <string.h>

int DtrCompile(const uint8_t *code, size_t bytes, DTR_LAYOUT *out)
{
    DTR_LAYOUT l = {0}; unsigned in_loop = 0, closed = 0, fields = 0;
    if (!code || !out || !bytes || bytes > 4096) return -1;
    for (unsigned pc = 0; pc < bytes;) {
        unsigned op = code[pc++];
        if (!op) {
            if (in_loop || !closed || (fields & 14u) != 14u || (l.mode == 1 && !(fields & 1u))) return -1;
            l.program_end = (uint16_t)(pc - 1); *out = l; return 0;
        }
        if (op == 1 || op == 2) {
            if (in_loop || closed) return -1;
            l.mode = (uint8_t)op; l.loop_start = (uint16_t)pc; in_loop = 1; continue;
        }
        if (op == 3) {
            if (!in_loop) return -1;
            l.loop_end = (uint16_t)(pc - 1); in_loop = 0; closed = 1; continue;
        }
        if (op == 4) continue; /* Pad cursor to the next byte. */
        if (pc >= bytes) return -1;
        unsigned width = code[pc++];
        if (op >= 6 && op <= 9) {
            if (!in_loop || !width || width > (op < 8 ? 8u : 16u)) return -1;
            unsigned flag = 1u << (op - 6);
            if (fields & flag) return -1;
            fields |= flag;
            if (op == 6) l.explicit_index = 1;
        }
        if (op == 0x18) {
            if (!width || width > 8 || in_loop) return -1;
            if (!closed) {
                if (l.count_before_loop) return -1;
                l.count_before_loop = 1;
            }
        }
    }
    return -1; /* A firmware program must terminate. */
}

static int advance(const uint8_t *code, unsigned begin, unsigned end, size_t *bit, size_t total)
{
    for (unsigned pc = begin; pc < end;) {
        unsigned op = code[pc++];
        if (op == 4) *bit = (*bit + 7u) & ~(size_t)7u;
        else { if (pc >= end) return -1; *bit += code[pc++]; }
        if (*bit > total) return -1;
    }
    return 0;
}

static int entity(const uint8_t *code, unsigned *pc, const uint8_t *data, size_t total,
                  size_t *bit, unsigned *op, uint32_t *value)
{
    *op = code[(*pc)++]; *value = 0;
    if (*op == 4) { *bit = (*bit + 7u) & ~(size_t)7u; return *bit <= total ? 0 : -1; }
    unsigned width = code[(*pc)++];
    if (*bit > total || width > total - *bit) return -1;
    if ((*op >= 6 && *op <= 9) || *op == 0x18) {
        for (unsigned i = 0; i < width; i++) {
            size_t pos = *bit + i;
            *value |= (uint32_t)((data[pos / 8] >> (pos % 8)) & 1u) << i;
        }
    }
    *bit += width; return 0;
}

int DtrDecode(const uint8_t *code, const DTR_LAYOUT *l, const uint8_t *data, size_t bytes,
              unsigned contacts, unsigned max_x, unsigned max_y, DTR_FRAME *out)
{
    if (!code || !l || !data || !out || bytes > 16384 || !contacts || contacts > DTR_CONTACTS ||
        !max_x || !max_y || !l->mode || l->loop_start > l->loop_end || l->loop_end >= l->program_end) return -1;
    DTR_FRAME frame = {0}; size_t bit = 0, total = bytes * 8; unsigned count = 0, seen = 0;
    for (unsigned pc = 0; pc + 1 < l->loop_start;) {
        unsigned op; uint32_t value;
        if (entity(code, &pc, data, total, &bit, &op, &value)) return -1;
        if (op == 0x18) { if (value > contacts) return -1; count = value; }
    }
    unsigned wanted = l->mode == 2 ? contacts : l->count_before_loop ? count : contacts;
    for (unsigned i = 0; i < wanted; i++) {
        if (l->mode == 1 && !l->count_before_loop) {
            size_t tail = bit;
            if (!advance(code, l->loop_end + 1, l->program_end, &tail, total) && total - tail < 8) break;
        }
        unsigned id = i, classification = 0; uint32_t x = 0, y = 0;
        for (unsigned pc = l->loop_start; pc < l->loop_end;) {
            unsigned op; uint32_t value;
            if (entity(code, &pc, data, total, &bit, &op, &value)) return -1;
            if (op == 6) id = value;
            else if (op == 7) classification = value;
            else if (op == 8) x = value;
            else if (op == 9) y = value;
        }
        if (id >= contacts || (seen & (1u << id))) return -1;
        seen |= 1u << id;
        if (classification == 1 || classification == 2) {
            if (x > max_x || y > max_y) return -1;
            frame.active |= (uint16_t)(1u << id); frame.x[id] = (uint16_t)x; frame.y[id] = (uint16_t)y;
        }
    }
    for (unsigned pc = l->loop_end + 1; pc < l->program_end;) {
        unsigned op; uint32_t value;
        if (entity(code, &pc, data, total, &bit, &op, &value)) return -1;
        if (op == 0x18 && value > contacts) return -1;
    }
    if (total - bit >= 8) return -1; /* Only sub-byte alignment padding is accepted. */
    *out = frame; return 0;
}

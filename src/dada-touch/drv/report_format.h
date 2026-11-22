/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_REPORT_FORMAT_H
#define DADA_REPORT_FORMAT_H
#include <stddef.h>
#include <stdint.h>
#define DTR_CONTACTS 10u
typedef struct {
    uint16_t loop_start, loop_end, program_end;
    uint8_t mode, explicit_index, count_before_loop;
} DTR_LAYOUT;
typedef struct { uint16_t active, x[DTR_CONTACTS], y[DTR_CONTACTS]; } DTR_FRAME;
/* TouchComm configuration opcodes follow synaptics_touchcom_func_touch.h.
 * One bounded object loop; unknown entities retain their advertised bit widths. */
int DtrCompile(const uint8_t *, size_t, DTR_LAYOUT *);
int DtrDecode(const uint8_t *, const DTR_LAYOUT *, const uint8_t *, size_t,
              unsigned contacts, unsigned max_x, unsigned max_y, DTR_FRAME *);
#endif

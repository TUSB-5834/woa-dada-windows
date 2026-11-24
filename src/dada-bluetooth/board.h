#pragma once

/* Qualcomm board reply: status, subcommand, board-length, big-endian board ID. */
static inline int QbtBoardId(const unsigned char *frame, unsigned length) {
    if (length != 11 || frame[0] != 4 || frame[1] != 0x0e || frame[2] != 8 || frame[4] != 0 ||
        frame[5] != 0xfc || frame[6] != 0 || frame[7] != 0x23 || frame[8] != 2)
        return -1;
    return ((unsigned)frame[9] << 8) | frame[10];
}

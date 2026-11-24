#include "../board.h"
#include "../h4.h"
#include "../ibs.h"
#include "../nvm.h"
#include <assert.h>
#include <string.h>

static void test_frames(void) {
    unsigned char frame[5] = {4, 0x0e, 7, 0, 0};
    assert(QbtWireLength(frame, 0) == 1);
    assert(QbtWireLength(frame, 1) == 3);
    assert(QbtWireLength(frame, 2) == 3);
    assert(QbtWireLength(frame, 3) == 10);
    frame[0] = 2;
    frame[3] = 0xfc;
    frame[4] = 0x0f;
    assert(QbtWireLength(frame, 4) == 5);
    assert(QbtWireLength(frame, 5) == 4097);
    frame[3]++;
    assert(QbtWireLength(frame, 5) == 0);
    frame[3] = 0xff;
    frame[4] = 0xff;
    assert(QbtWireLength(frame, 5) == 0);
    frame[0] = 0xfd;
    assert(QbtWireLength(frame, 1) == 1);
    frame[0] = 0x34;
    frame[3] = 255;
    assert(QbtWireLength(frame, 4) == 259);
    frame[0] = 0xff;
    assert(QbtWireLength(frame, 1) == 0);
}

static void test_ibs(void) {
    QBT_IBS state = {0};
    assert(QbtIbsAction(&state, QBT_IBS_IDLE_TICKS - 1, 0) == 0);
    assert(QbtIbsAction(&state, QBT_IBS_IDLE_TICKS, 1) == 0);
    assert(QbtIbsAction(&state, QBT_IBS_IDLE_TICKS, 0) == 0xfe);
    unsigned long long now = QBT_IBS_IDLE_TICKS + 1;
    assert(QbtIbsAction(&state, now, 1) == 0xfd);
    assert(QbtIbsAction(&state, now + 1, 1) == 0);
    assert(QbtIbsAction(&state, now + QBT_IBS_RETRY_TICKS, 1) == 0xfd);
    QbtIbsReceived(&state, 0xfd, now + QBT_IBS_RETRY_TICKS);
    assert(state.State == 2);
    QbtIbsReceived(&state, 0xfc, now + QBT_IBS_RETRY_TICKS);
    assert(state.State == 0);
    assert(QbtIbsAction(&state, now + 10 * QBT_IBS_IDLE_TICKS, 0) == 0xfe);
    assert(QbtIbsAction(&state, now + 10 * QBT_IBS_IDLE_TICKS, 1) == 0xfd);
    assert(QbtIbsAction(&state, state.Deadline, 1) == 0xff);
}

static void test_nvm(void) {
    unsigned char blob[36] = {2, 32, 0, 0, 17, 0, 2, 0};
    blob[18] = 2;
    blob[20] = 6;
    const unsigned char address[6] = {6, 5, 4, 3, 2, 1};
    assert(QbtPatchNvm(blob, sizeof(blob), address));
    assert(blob[17] == 0x15);
    assert(memcmp(blob + 30, address, sizeof(address)) == 0);
    for (unsigned length = 0; length < sizeof(blob); length++) {
        unsigned char copy[36];
        memcpy(copy, blob, sizeof(copy));
        assert(!QbtPatchNvm(copy, length, address));
        assert(memcmp(copy, blob, sizeof(copy)) == 0);
    }
    blob[17] = 0;
    blob[20] = 7;
    unsigned char copy[36];
    memcpy(copy, blob, sizeof(copy));
    assert(!QbtPatchNvm(blob, sizeof(blob), address));
    assert(memcmp(blob, copy, sizeof(copy)) == 0);
    blob[20] = 6;
    blob[18] = 17;
    assert(!QbtPatchNvm(blob, sizeof(blob), address));
    blob[18] = 2;
    blob[6] = 1;
    assert(!QbtPatchNvm(blob, sizeof(blob), address));
    blob[0] = 1;
    assert(!QbtPatchNvm(blob, sizeof(blob), address));
}

int main(void) {
    unsigned char board[] = {4, 0x0e, 8, 1, 0, 0xfc, 0, 0x23, 2, 0, 0x36};
    assert(QbtBoardId(board, sizeof(board)) == 0x36);
    board[9] = 0x12;
    assert(QbtBoardId(board, sizeof(board)) == 0x1236);
    for (unsigned n = 0; n < sizeof(board); n++)
        assert(QbtBoardId(board, n) == -1);
    board[8] = 3;
    assert(QbtBoardId(board, sizeof(board)) == -1);
    test_frames();
    test_ibs();
    test_nvm();
    return 0;
}

#include "../board.h"
#include "../h4.h"
#include "../ibs.h"
#include "../nvm.h"
#include "../sco.h"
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
    frame[0] = 3;
    frame[1] = 0x01;
    frame[2] = 0x00;
    frame[3] = 60;
    assert(QbtWireLength(frame, 1) == 4);
    assert(QbtWireLength(frame, 3) == 4);
    assert(QbtWireLength(frame, 4) == 64);
    frame[3] = 255;
    assert(QbtWireLength(frame, 4) == 259);
    frame[0] = 0xff;
    assert(QbtWireLength(frame, 1) == 0);
}

static void test_sco(void) {
    /* 0x043D Enhanced Setup Synchronous Connection (CVSD, non-zero bypass path -> patched to HCI) */
    unsigned char cmd[66];
    memset(cmd, 0, sizeof(cmd));
    cmd[0] = 0x3d;
    cmd[1] = 0x04;
    cmd[2] = 59;
    cmd[13] = 0x02; /* CVSD */
    cmd[18] = 0x02;
    cmd[53] = 0x01; /* PCM/Bypass */
    cmd[54] = 0x01;
    cmd[55] = 16;
    cmd[56] = 16;
    unsigned int out_len = 0;
    assert(QbtScoPatchCommand(cmd, 62, sizeof(cmd), 0, &out_len) == 0);
    assert(cmd[53] == 0x01);
    assert(QbtScoPatchCommand(cmd, 62, sizeof(cmd), DADA_BT_SCO_FLAG_PATCH_ENHANCED, &out_len) == 1);
    assert(out_len == 62);
    assert(cmd[53] == 0x00 && cmd[54] == 0x00 && cmd[55] == 0x00 && cmd[56] == 0x00);
    assert(cmd[35] == 0x04 && cmd[40] == 0x04 && cmd[45] == 16 && cmd[49] == 0x02);

    /* 0x0428 Legacy Setup Synchronous Connection -> upgraded to 0x043D HCI */
    memset(cmd, 0, sizeof(cmd));
    cmd[0] = 0x28;
    cmd[1] = 0x04;
    cmd[2] = 17;
    cmd[3] = 0x0b; cmd[4] = 0x00; /* handle 0x000b */
    cmd[5] = 0x40; cmd[6] = 0x1f; /* 8000 */
    cmd[9] = 0x40; cmd[10] = 0x1f;
    cmd[13] = 0x0a; cmd[14] = 0x00; /* max latency 10 */
    cmd[15] = 0x60; cmd[16] = 0x00; /* CVSD linear PCM */
    cmd[17] = 0x01; /* retx effort */
    cmd[18] = 0xc0; cmd[19] = 0x03; /* pkt type */
    assert(QbtScoPatchCommand(cmd, 20, sizeof(cmd), DADA_BT_SCO_FLAG_UPGRADE_LEGACY, &out_len) == 2);
    assert(out_len == 62);
    assert(cmd[0] == 0x3d && cmd[1] == 0x04 && cmd[2] == 59);
    assert(cmd[3] == 0x0b && cmd[13] == 0x02 && cmd[35] == 0x04 && cmd[53] == 0x00 && cmd[54] == 0x00);
    assert(cmd[57] == 0x0a && cmd[59] == 0xc0 && cmd[60] == 0x03 && cmd[61] == 0x01);

    /* HCI_Number_Of_Completed_Packets filtering */
    unsigned char evt[11] = {0x13, 9, 2, 0x0c, 0x00, 1, 0, 0x02, 0x00, 3, 0};
    unsigned int elen = 11, completed = 0;
    assert(QbtScoFilterCompletedPackets(evt, &elen, 0x0002, &completed) == 1);
    assert(completed == 3 && elen == 7 && evt[1] == 5 && evt[2] == 1 && evt[3] == 0x0c);
    unsigned char evt2[7] = {0x13, 5, 1, 0x02, 0x00, 2, 0};
    elen = 7;
    assert(QbtScoFilterCompletedPackets(evt2, &elen, 0x0002, &completed) == 0);
    assert(completed == 2);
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
    test_sco();
    assert(QbtScoChooseTxChunk(120u, 0u, 60u) == 120u);
    assert(QbtScoChooseTxChunk(120u, 240u, 60u) == 120u);
    assert(QbtScoChooseTxChunk(120u, 120u, 60u) == 120u);
    assert(QbtScoChooseTxChunk(120u, 60u, 60u) == 60u);
    assert(QbtScoChooseTxChunk(120u, 48u, 60u) == 48u);
    assert(QbtScoChooseTxChunk(60u, 60u, 60u) == 60u);
    assert(QbtScoChooseTxChunk(0u, 60u, 60u) == 60u);
    test_ibs();
    test_nvm();
    return 0;
}

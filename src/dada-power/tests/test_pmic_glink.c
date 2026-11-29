/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Host ASan+UBSan unit test for PMIC_RTR_ADSP_APPS GLINK broker + MCA wire protocol. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "pmic_glink.h"
#include "mca_wire.h"

static ds_u8 gTxBuf[8192];
static ds_u32 gTxCount = 0;
static ds_u8 gRxFifo[4096];

static int mock_send(void *ctx, const ds_u8 *data, ds_u32 len) {
    (void)ctx;
    assert(len <= sizeof(gTxBuf));
    memcpy(gTxBuf, data, len);
    gTxCount++;
    return 1;
}
static void mock_read(void *ctx, ds_u32 offset, ds_u8 *data, ds_u32 len) {
    (void)ctx;
    memcpy(data, gRxFifo + offset, len);
}

int main(void) {
    DADA_PMIC_GLINK_CORE core;
    DadaPmicCoreReset(&core);
    DadaPmicCorePoll(&core, mock_send, NULL);
    assert(core.Opening == 1 && gTxCount == 1);
    assert(memcmp(gTxBuf + 8, "PMIC_RTR_ADSP_APPS", 19) == 0);

    /* Remote OPEN("PMIC_RTR_ADSP_APPS") with rcid=9 */
    memset(gRxFifo, 0, sizeof(gRxFifo));
    memcpy(gRxFifo + 8, "PMIC_RTR_ADSP_APPS", 19);
    int queued = 0;
    ds_u32 frame[2] = {0, 0};
    assert(DadaPmicCoreHandleGlink(&core, GLINK_CMD_OPEN, 9, 19, 0, frame, mock_read, mock_send, NULL, &queued) == 1);
    assert(core.Rcid == 9 && core.LocalIid == DADA_PMIC_LOCAL_INTENTS);

    /* OPEN_ACK */
    assert(DadaPmicCoreHandleGlink(&core, GLINK_CMD_OPEN_ACK, DADA_PMIC_CID, 0, 0, frame, mock_read, mock_send, NULL, &queued) == 1);
    assert(core.Acked == 1);

    /* Remote INTENT: size=512, iid=100 */
    ds_u32 intent_pair[2] = {512, 100};
    memcpy(gRxFifo + 8, intent_pair, 8);
    assert(DadaPmicCoreHandleGlink(&core, GLINK_CMD_INTENT, 9, 1, 0, frame, mock_read, mock_send, NULL, &queued) == 1);
    assert(DadaPmicCoreCountFreeIntents(&core) == 1);

    /* Send 12-byte UCSI read request */
    ds_u32 ucsi_req[3] = {32779u, 1u, 0x11u};
    assert(DadaPmicCoreSend(&core, (const ds_u8 *)ucsi_req, sizeof(ucsi_req), mock_send, NULL) == 1);
    assert(core.TxPackets == 1 && DadaPmicCoreCountFreeIntents(&core) == 0);

    /* Reuse intent and send 276-byte MCA request */
    assert(DadaPmicCoreHandleGlink(&core, GLINK_CMD_RX_DONE_REUSE, 9, 100, 0, frame, mock_read, mock_send, NULL, &queued) == 1);
    assert(DadaPmicCoreCountFreeIntents(&core) == 1);
    ds_u8 mca_req[DADA_MCA_REQUEST_SIZE];
    DADA_MCA_IDENTITY id = {DADA_MCA_OWNER, DADA_MCA_READ, 0x20001u, 42u};
    assert(dada_mca_build_request(mca_req, sizeof(mca_req), &id, NULL, 0) == DadaMcaOk);
    assert(DadaPmicCoreSend(&core, mca_req, sizeof(mca_req), mock_send, NULL) == 1);

    /* Receive 2-chunk fragmented reply */
    ds_u8 fake_rep[280];
    memset(fake_rep, 0x5a, sizeof(fake_rep));
    memcpy(gRxFifo + 16, fake_rep, 140);
    frame[0] = 140; frame[1] = 140;
    assert(DadaPmicCoreHandleGlink(&core, GLINK_CMD_TX_DATA, 9, 1, 0, frame, mock_read, mock_send, NULL, &queued) == 1);
    assert(queued == 0);
    memcpy(gRxFifo + 16, fake_rep + 140, 140);
    frame[0] = 140; frame[1] = 0;
    assert(DadaPmicCoreHandleGlink(&core, GLINK_CMD_TX_DATA_CONT, 9, 1, 0, frame, mock_read, mock_send, NULL, &queued) == 1);
    assert(queued == 1 && core.RxCount == 1);

    ds_u8 out[300];
    ds_u32 rem = 99;
    assert(DadaPmicCorePopRx(&core, out, sizeof(out), &rem) == 280);
    assert(rem == 0 && memcmp(out, fake_rep, 280) == 0);
    printf("PMIC_GLINK + MCA_WIRE HOST ASAN/UBSAN TESTS PASSED!\n");
    return 0;
}

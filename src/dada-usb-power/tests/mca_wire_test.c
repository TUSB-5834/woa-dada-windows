#include "mca_wire.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    /* Literal vectors specify the Linux ABI independently of C packing. */
    const uint8_t write_prefix[36] = {
        0x0a,0x80,0,0, 1,0,0,0, 2,0,0,0, 0x1a,0x20,0,0,
        0x44,0x33,0x22,0x11, 2,0,0,0, 1,0,0,0,
        9,7,0,0, 10,7,0,0
    };
    uint8_t request[DADA_MCA_REQUEST_SIZE + 1];
    uint8_t payload[16];
    uint8_t cp_present = 1;
    DADA_MCA_IDENTITY id = {DADA_MCA_OWNER,DADA_MCA_WRITE,
        DADA_MCA_OTG_CONFIG_PROPERTY,0x11223344u};
    DADA_MCA_REPLY reply;
    DADA_MCA_NOTIFICATION event;
    uint8_t response[DADA_MCA_RESPONSE_SIZE + 1] = {0};
    uint8_t notification[DADA_MCA_NOTIFY_SIZE] = {0};
    size_t i;

    dada_mca_pack_otg_config(payload, 2, 1, 0x709, 0x70a);
    memset(request, 0xa5, sizeof(request));
    assert(dada_mca_build_request(request, sizeof(request), &id,
        payload, sizeof(payload)) == DadaMcaOk);
    assert(memcmp(request, write_prefix, sizeof(write_prefix)) == 0);
    for (i = sizeof(write_prefix); i < DADA_MCA_REQUEST_SIZE; ++i)
        assert(request[i] == 0);
    assert(request[DADA_MCA_REQUEST_SIZE] == 0xa5);

    id.property = DADA_MCA_CP_STATE_PROPERTY;
    assert(dada_mca_build_request(request, sizeof(request), &id,
        &cp_present, sizeof(cp_present)) == DadaMcaOk);
    assert(request[12] == 0x1c && request[20] == 1 && request[21] == 0);

    id.opcode = DADA_MCA_READ;
    assert(dada_mca_build_request(request, sizeof(request), &id,
        NULL, 0) == DadaMcaOk);
    for (i = 20; i < DADA_MCA_REQUEST_SIZE; ++i) assert(request[i] == 0);
    assert(dada_mca_build_request(request, DADA_MCA_REQUEST_SIZE - 1,
        &id, NULL, 0) == DadaMcaInvalidLength);
    assert(dada_mca_build_request(request, sizeof(request), &id,
        payload, sizeof(payload)) == DadaMcaInvalidArgument);
    id.opcode = DADA_MCA_WRITE;
    assert(dada_mca_build_request(request, sizeof(request), &id,
        payload, 257) == DadaMcaInvalidArgument);

    id.property = DADA_MCA_OTG_CONFIG_PROPERTY;
    /* Response buffer is deliberately unaligned. */
    memcpy(response + 1, write_prefix, 16);
    memcpy(response + 21, write_prefix + 16, 4);
    response[25] = 0x5a;
    assert(dada_mca_parse_response(response + 1, DADA_MCA_RESPONSE_SIZE,
        &id, &reply) == DadaMcaOk);
    assert(reply.remote_code == 0 && reply.data[0] == 0x5a);
    assert(dada_mca_parse_response(response + 1, DADA_MCA_RESPONSE_SIZE - 1,
        &id, &reply) == DadaMcaInvalidLength && reply.data == NULL);
    response[21] ^= 1; /* Stale sequence must not complete a request. */
    assert(dada_mca_parse_response(response + 1, DADA_MCA_RESPONSE_SIZE,
        &id, &reply) == DadaMcaIdentityMismatch && reply.data == NULL);
    response[21] ^= 1;
    response[17] = 1;
    assert(dada_mca_parse_response(response + 1, DADA_MCA_RESPONSE_SIZE,
        &id, &reply) == DadaMcaRemoteError);
    assert(reply.remote_code == 1 && reply.data == NULL);

    notification[0] = 0x0a; notification[1] = 0x80;
    notification[4] = 2; notification[12] = 3; notification[16] = 1;
    assert(dada_mca_parse_notification(notification, sizeof(notification),
        &event) == DadaMcaOk);
    assert(event.owner == DADA_MCA_OWNER && event.property == 3 && event.data[0] == 1);
    assert(dada_mca_parse_response(notification, sizeof(notification), &id,
        &reply) == DadaMcaInvalidLength && reply.data == NULL);
    notification[4] = 1;
    assert(dada_mca_parse_notification(notification, sizeof(notification),
        &event) == DadaMcaIdentityMismatch && event.data == NULL);

    puts("MCA wire ABI checks passed (host only; no hardware accessed)");
    return 0;
}

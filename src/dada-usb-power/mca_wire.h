#ifndef DADA_MCA_WIRE_H
#define DADA_MCA_WIRE_H

#include <stddef.h>
#include <stdint.h>

/* Wire ABI from 7Night-kqx/linux@77be43d98547ab4c4eebc98a5ad1a72da9cab3b3,
 * drivers/power/supply/mca/mca_common/mca_adsp_glink.c. No hardware access. */
#define DADA_MCA_OWNER 0x800au
#define DADA_MCA_QBG_OWNER 0x8009u
#define DADA_MCA_READ 1u
#define DADA_MCA_WRITE 2u
#define DADA_MCA_DATA_SIZE 256u
#define DADA_MCA_REQUEST_SIZE 276u
#define DADA_MCA_RESPONSE_SIZE 280u
#define DADA_MCA_NOTIFY_SIZE 272u
#define DADA_MCA_OTG_CONFIG_PROPERTY 0x201au
#define DADA_MCA_CP_STATE_PROPERTY 0x201cu

typedef enum {
    DadaMcaOk,
    DadaMcaInvalidArgument,
    DadaMcaInvalidLength,
    DadaMcaIdentityMismatch,
    DadaMcaRemoteError
} DADA_MCA_RESULT;

typedef struct {
    uint32_t owner;
    uint32_t opcode;
    uint32_t property;
    uint32_t sequence;
} DADA_MCA_IDENTITY;

typedef struct {
    uint32_t remote_code;
    const uint8_t *data; /* Borrowed payload; NULL on every failure. */
} DADA_MCA_REPLY;

typedef struct {
    uint32_t owner;
    uint32_t property;
    const uint8_t *data;
} DADA_MCA_NOTIFICATION;

DADA_MCA_RESULT dada_mca_build_request(
    uint8_t *out, size_t capacity, const DADA_MCA_IDENTITY *id,
    const void *value, size_t value_size);
DADA_MCA_RESULT dada_mca_parse_response(
    const void *message, size_t size, const DADA_MCA_IDENTITY *expected,
    DADA_MCA_REPLY *reply);
DADA_MCA_RESULT dada_mca_parse_notification(
    const void *message, size_t size, DADA_MCA_NOTIFICATION *notification);

/* These pack data only. CP presence must come from the real device;
 * callers must establish the link and wait for CP_STATE ACK before OTG_CFG. */
void dada_mca_pack_otg_config(uint8_t out[16], uint32_t boost_source,
    uint32_t gpio_chip_type, uint32_t boost_enable, uint32_t ovp_enable);

#endif

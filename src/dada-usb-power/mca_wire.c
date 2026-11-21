#include "mca_wire.h"
#include <string.h>

static uint32_t read_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
        ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void write_le32(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
    p[2] = (uint8_t)(value >> 16);
    p[3] = (uint8_t)(value >> 24);
}

static int valid_owner(uint32_t owner)
{
    return owner == DADA_MCA_OWNER || owner == DADA_MCA_QBG_OWNER;
}

static int valid_identity(const DADA_MCA_IDENTITY *id)
{
    return id && valid_owner(id->owner) && id->property <= 0x7fffffffu &&
        (id->opcode == DADA_MCA_READ || id->opcode == DADA_MCA_WRITE);
}

DADA_MCA_RESULT dada_mca_build_request(
    uint8_t *out, size_t capacity, const DADA_MCA_IDENTITY *id,
    const void *value, size_t value_size)
{
    if (!out || !valid_identity(id)) return DadaMcaInvalidArgument;
    if (capacity < DADA_MCA_REQUEST_SIZE) return DadaMcaInvalidLength;
    if (id->opcode == DADA_MCA_READ) {
        if (value || value_size) return DadaMcaInvalidArgument;
    } else if (!value || !value_size || value_size > DADA_MCA_DATA_SIZE) {
        return DadaMcaInvalidArgument;
    }
    memset(out, 0, DADA_MCA_REQUEST_SIZE);
    write_le32(out, id->owner);
    write_le32(out + 4, 1);
    write_le32(out + 8, id->opcode);
    write_le32(out + 12, id->property);
    write_le32(out + 16, id->sequence);
    if (id->opcode == DADA_MCA_WRITE) memcpy(out + 20, value, value_size);
    return DadaMcaOk;
}

DADA_MCA_RESULT dada_mca_parse_response(
    const void *message, size_t size, const DADA_MCA_IDENTITY *expected,
    DADA_MCA_REPLY *reply)
{
    const uint8_t *p = (const uint8_t *)message;
    if (reply) { reply->remote_code = 0; reply->data = NULL; }
    if (!p || !reply || !valid_identity(expected)) return DadaMcaInvalidArgument;
    if (size != DADA_MCA_RESPONSE_SIZE) return DadaMcaInvalidLength;
    if (read_le32(p) != expected->owner || read_le32(p + 4) != 1 ||
        read_le32(p + 8) != expected->opcode ||
        read_le32(p + 12) != expected->property ||
        read_le32(p + 20) != expected->sequence) return DadaMcaIdentityMismatch;
    reply->remote_code = read_le32(p + 16);
    if (reply->remote_code) return DadaMcaRemoteError;
    reply->data = p + 24;
    return DadaMcaOk;
}

DADA_MCA_RESULT dada_mca_parse_notification(
    const void *message, size_t size, DADA_MCA_NOTIFICATION *notification)
{
    const uint8_t *p = (const uint8_t *)message;
    if (notification) memset(notification, 0, sizeof(*notification));
    if (!p || !notification) return DadaMcaInvalidArgument;
    if (size != DADA_MCA_NOTIFY_SIZE) return DadaMcaInvalidLength;
    if (!valid_owner(read_le32(p)) || read_le32(p + 4) != 2)
        return DadaMcaIdentityMismatch;
    notification->owner = read_le32(p);
    notification->property = read_le32(p + 12);
    notification->data = p + 16;
    return DadaMcaOk;
}

void dada_mca_pack_otg_config(uint8_t out[16], uint32_t boost_source,
    uint32_t gpio_chip_type, uint32_t boost_enable, uint32_t ovp_enable)
{
    write_le32(out, boost_source);
    write_le32(out + 4, gpio_chip_type);
    write_le32(out + 8, boost_enable);
    write_le32(out + 12, ovp_enable);
}

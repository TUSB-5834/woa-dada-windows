/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * OS-independent C17 Qfp wire codecs & split-ELF reassembler for Xiaomi 15
 * (dada, SM8750-AB, Qualcomm QFS4008 / fpapp).
 */
#include "fp_proto.h"
#include <string.h>

static uint16_t rd16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static int32_t rds32(const uint8_t *p) {
    return (int32_t)rd32(p);
}

static uint64_t rd64(const uint8_t *p) {
    return (uint64_t)rd32(p) | ((uint64_t)rd32(p + 4) << 32);
}

static void wr16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void wr64(uint8_t *p, uint64_t v) {
    wr32(p, (uint32_t)(v & 0xFFFFFFFFULL));
    wr32(p + 4, (uint32_t)(v >> 32));
}

int FpProtoReassembleSplitElf(
    const uint8_t *mdt_data,
    size_t mdt_len,
    const FP_ELF_SEGMENT *segments,
    size_t segment_count,
    uint8_t *out_buf,
    size_t out_cap,
    size_t *out_size)
{
    if (!mdt_data || mdt_len < 52u || !segments || !out_size) {
        return FP_PROTO_ERR_INVALID;
    }
    if (mdt_data[0] != 0x7Fu || mdt_data[1] != 'E' || mdt_data[2] != 'L' || mdt_data[3] != 'F') {
        return FP_PROTO_ERR_FORMAT;
    }

    uint8_t elf_class = mdt_data[4];
    uint64_t e_phoff = 0;
    uint16_t e_phentsize = 0;
    uint16_t e_phnum = 0;

    if (elf_class == 1u) {
        if (mdt_len < 52u) return FP_PROTO_ERR_FORMAT;
        e_phoff = rd32(mdt_data + 0x1Cu);
        e_phentsize = rd16(mdt_data + 0x2Au);
        e_phnum = rd16(mdt_data + 0x2Cu);
        if (e_phentsize < 32u) return FP_PROTO_ERR_FORMAT;
    } else if (elf_class == 2u) {
        if (mdt_len < 64u) return FP_PROTO_ERR_FORMAT;
        e_phoff = rd64(mdt_data + 0x20u);
        e_phentsize = rd16(mdt_data + 0x36u);
        e_phnum = rd16(mdt_data + 0x38u);
        if (e_phentsize < 56u) return FP_PROTO_ERR_FORMAT;
    } else {
        return FP_PROTO_ERR_FORMAT;
    }

    if (e_phnum == 0u || e_phnum > 64u) {
        return FP_PROTO_ERR_FORMAT;
    }
    uint64_t ph_table_bytes = (uint64_t)e_phnum * (uint64_t)e_phentsize;
    if (e_phoff > (uint64_t)mdt_len || ph_table_bytes > (uint64_t)mdt_len - e_phoff) {
        return FP_PROTO_ERR_RANGE;
    }
    if (segment_count < (size_t)e_phnum) {
        return FP_PROTO_ERR_INVALID;
    }

    uint64_t hdr_end = e_phoff + ph_table_bytes;
    uint64_t max_end = hdr_end;

    for (uint16_t i = 0; i < e_phnum; i++) {
        const uint8_t *ph = mdt_data + (size_t)e_phoff + (size_t)i * (size_t)e_phentsize;
        uint64_t p_offset = (elf_class == 1u) ? (uint64_t)rd32(ph + 0x04u) : rd64(ph + 0x08u);
        size_t slen = segments[i].len;

        if (slen > 0u && !segments[i].data) {
            return FP_PROTO_ERR_INVALID;
        }
        if (i == 0u && slen == 0u) {
            /* Segment 0 defaults to ELF header + program headers inside mdt_data */
            continue;
        }
        if (slen == 0u) {
            continue;
        }
        if (p_offset > UINT64_MAX - (uint64_t)slen) {
            return FP_PROTO_ERR_OVERFLOW;
        }
        uint64_t seg_end = p_offset + (uint64_t)slen;
        if (seg_end > max_end) {
            max_end = seg_end;
        }
    }

    if (max_end > (uint64_t)SIZE_MAX) {
        return FP_PROTO_ERR_OVERFLOW;
    }
    *out_size = (size_t)max_end;

    if (!out_buf) {
        return (out_cap == 0u) ? FP_PROTO_OK : FP_PROTO_ERR_INVALID;
    }
    if ((size_t)max_end > out_cap) {
        return FP_PROTO_ERR_SIZE;
    }

    memset(out_buf, 0, (size_t)max_end);
    /* Write ELF header + program header table from mdt_data */
    memcpy(out_buf, mdt_data, (size_t)hdr_end);

    for (uint16_t i = 0; i < e_phnum; i++) {
        const uint8_t *ph = mdt_data + (size_t)e_phoff + (size_t)i * (size_t)e_phentsize;
        uint64_t p_offset = (elf_class == 1u) ? (uint64_t)rd32(ph + 0x04u) : rd64(ph + 0x08u);
        if (segments[i].len > 0u) {
            memcpy(out_buf + (size_t)p_offset, segments[i].data, segments[i].len);
        }
    }

    return FP_PROTO_OK;
}

int FpProtoBuildSensorIdProbe(uint8_t *req, size_t req_cap) {
    if (!req || req_cap < FP_QFP_SENSOR_ID_REQ_SIZE) return FP_PROTO_ERR_SIZE;
    memset(req, 0, FP_QFP_SENSOR_ID_REQ_SIZE);
    wr64(req + 0x08u, 4ULL);
    wr32(req + 0x10u, 1u);
    return FP_PROTO_OK;
}

int FpProtoParseSensorIdProbe(const uint8_t *rsp, size_t rsp_len, uint64_t *chip_id_out) {
    if (!rsp || !chip_id_out) return FP_PROTO_ERR_INVALID;
    if (rsp_len < FP_QFP_SENSOR_ID_RSP_SIZE) return FP_PROTO_ERR_SIZE;
    *chip_id_out = rd64(rsp + 0x18u);
    return FP_PROTO_OK;
}

int FpProtoBuildCalibFieldMfgGet(uint8_t *req, size_t req_cap, uint64_t request_id) {
    if (!req || req_cap < FP_QFP_CALIB_MFG_REQ_SIZE) return FP_PROTO_ERR_SIZE;
    memset(req, 0, FP_QFP_CALIB_MFG_REQ_SIZE);
    wr32(req + 0x00u, FP_QFP_CMD_CALIB_MFG_GET);
    wr32(req + 0x04u, 2u);  /* version */
    wr32(req + 0x08u, 1u);  /* deviceId */
    wr32(req + 0x0Cu, 21u); /* controlId */
    wr32(req + 0x10u, 38u); /* data_len */
    wr64(req + 0x18u, request_id);
    /* 38-byte payload at +0x20 */
    wr16(req + 0x20u, 11u);  /* op = 11 */
    wr16(req + 0x22u, 0u);   /* progress = 0 */
    wr16(req + 0x24u, 100u); /* field_id = 100 */
    return FP_PROTO_OK;
}

int FpProtoParseCalibFieldMfgGet(const uint8_t *rsp, size_t rsp_len, int32_t *status_out, uint8_t uid_out[32]) {
    if (!rsp || !status_out || !uid_out) return FP_PROTO_ERR_INVALID;
    if (rsp_len < FP_QFP_CALIB_MFG_RSP_SIZE) return FP_PROTO_ERR_SIZE;
    *status_out = rds32(rsp + 0x00u);
    memcpy(uid_out, rsp + 0x12u, 32u);
    uid_out[31] = '\0';
    return FP_PROTO_OK;
}

int FpProtoBuildOpenFramework(uint8_t *req, size_t req_cap, uint32_t stage, int32_t retry_counter, uint64_t request_id) {
    if (!req || req_cap < FP_QFP_OPEN_FW_REQ_SIZE) return FP_PROTO_ERR_SIZE;
    memset(req, 0, FP_QFP_OPEN_FW_REQ_SIZE);
    wr32(req + 0x00u, FP_QFP_CMD_OPEN_FRAMEWORK);
    wr32(req + 0x04u, 2u);
    wr32(req + 0x08u, stage);
    /* +0x10..+0x17 reserved0 (0) */
    wr32(req + 0x18u, (uint32_t)retry_counter);
    /* +0x1C..+0x1F reserved1 (0) */
    wr64(req + 0x20u, request_id);
    return FP_PROTO_OK;
}

int FpProtoParseOpenFramework(const uint8_t *rsp, size_t rsp_len, FP_QFP_OPEN_FW_RSP *out) {
    if (!rsp || !out) return FP_PROTO_ERR_INVALID;
    if (rsp_len < FP_QFP_OPEN_FW_RSP_SIZE) return FP_PROTO_ERR_SIZE;
    memset(out, 0, sizeof(*out));
    out->status = rds32(rsp + 0x00u);
    out->supported_ver = rd32(rsp + 0x04u);
    memcpy(out->framework_info, rsp + 0x08u, 140u);
    out->next_stage = rd32(rsp + 0x94u);
    out->retry_counter = rds32(rsp + 0x98u);
    out->reserved = rd32(rsp + 0x9Cu);
    return FP_PROTO_OK;
}

int FpProtoBuildGetSensorProps(uint8_t *req, size_t req_cap, uint64_t request_id) {
    if (!req || req_cap < FP_QFP_SENSOR_PROPS_REQ_SIZE) return FP_PROTO_ERR_SIZE;
    memset(req, 0, FP_QFP_SENSOR_PROPS_REQ_SIZE);
    wr32(req + 0x00u, FP_QFP_CMD_GET_SENSOR_PROPS);
    wr32(req + 0x04u, 3u);
    wr64(req + 0x08u, request_id);
    return FP_PROTO_OK;
}

int FpProtoParseGetSensorProps(const uint8_t *rsp, size_t rsp_len, FP_QFP_SENSOR_PROPS_RSP *out) {
    if (!rsp || !out) return FP_PROTO_ERR_INVALID;
    if (rsp_len < FP_QFP_SENSOR_PROPS_RSP_SIZE) return FP_PROTO_ERR_SIZE;
    memset(out, 0, sizeof(*out));
    out->status = rds32(rsp + 0x00u);
    out->supported_ver = rd32(rsp + 0x04u);
    out->chip_id = rd32(rsp + 0x08u);
    memcpy(out->serial_no, rsp + 0x0Cu, 32u);
    memcpy(out->otp_serial, rsp + 0x2Cu, 32u);
    out->strength = rd32(rsp + 0x4Cu);
    out->nav_gestures = rd32(rsp + 0x50u);
    out->max_enrollments = rd32(rsp + 0x54u);
    memcpy(out->hw_ver, rsp + 0x58u, 64u);
    memcpy(out->fw_ver, rsp + 0x98u, 64u);
    memcpy(out->sw_ver, rsp + 0xD8u, 256u);
    out->loc_x = rds32(rsp + 0x1D8u);
    out->loc_y = rds32(rsp + 0x1DCu);
    out->loc_w = rd32(rsp + 0x1E0u);
    out->loc_h = rd32(rsp + 0x1E4u);
    out->shape = rd32(rsp + 0x1E8u);
    return FP_PROTO_OK;
}

int FpProtoBuildRetrieveIpc(uint8_t *req, size_t req_cap, uint64_t request_id) {
    if (!req || req_cap < FP_QFP_RETRIEVE_IPC_REQ_SIZE) return FP_PROTO_ERR_SIZE;
    memset(req, 0, FP_QFP_RETRIEVE_IPC_REQ_SIZE);
    wr32(req + 0x00u, FP_QFP_CMD_RETRIEVE_IPC);
    wr32(req + 0x04u, 2u);
    wr64(req + 0x08u, request_id);
    return FP_PROTO_OK;
}

int FpProtoParseRetrieveIpc(const uint8_t *rsp, size_t rsp_len, FP_QFP_RETRIEVE_IPC_RSP *out) {
    if (!rsp || !out) return FP_PROTO_ERR_INVALID;
    if (rsp_len < FP_QFP_RETRIEVE_IPC_RSP_SIZE) return FP_PROTO_ERR_SIZE;
    memset(out, 0, sizeof(*out));
    out->status = rds32(rsp + 0x00u);
    out->supported_ver = rd32(rsp + 0x04u);
    out->num_msg = rd32(rsp + 0x08u);
    memcpy(out->msg_buf, rsp + 0x0Cu, 1280u);
    return FP_PROTO_OK;
}

int FpProtoBuildTouchInfo(
    uint8_t out[40],
    uint32_t touch_id,
    uint32_t touch_state,
    uint32_t x,
    uint32_t y,
    uint64_t timestamp_ms)
{
    if (!out) return FP_PROTO_ERR_INVALID;
    if (touch_id < 1u || touch_id > 10u) return FP_PROTO_ERR_RANGE;
    memset(out, 0, 40u);
    wr32(out + 0x00u, 0u);
    wr32(out + 0x04u, touch_id);
    wr32(out + 0x08u, touch_state);
    wr32(out + 0x0Cu, x);
    wr32(out + 0x10u, y);
    wr64(out + 0x20u, timestamp_ms);
    return FP_PROTO_OK;
}

int FpProtoBuildIdentifyCapture(
    uint8_t *req,
    size_t req_cap,
    uint32_t flags,
    const uint8_t touch_info[40],
    const uint8_t enrollee_id[37],
    uint64_t request_id)
{
    if (!req || req_cap < FP_QFP_IDENTIFY_REQ_SIZE) return FP_PROTO_ERR_SIZE;
    memset(req, 0, FP_QFP_IDENTIFY_REQ_SIZE);
    wr32(req + 0x00u, FP_QFP_CMD_IDENTIFY_CAPTURE);
    wr32(req + 0x04u, 4u);
    wr32(req + 0x08u, flags);
    if (enrollee_id) {
        memcpy(req + 0x50u, enrollee_id, 37u);
    }
    if (touch_info) {
        memcpy(req + 0x88u, touch_info, 40u);
        wr32(req + 0xD8u, 1u); /* num_touch_info = 1 */
    } else {
        wr32(req + 0xD8u, 0u);
    }
    wr64(req + 0xE0u, request_id);
    return FP_PROTO_OK;
}

int FpProtoParseIdentifyCapture(const uint8_t *rsp, size_t rsp_len, FP_QFP_IDENTIFY_RSP *out) {
    if (!rsp || !out) return FP_PROTO_ERR_INVALID;
    if (rsp_len < FP_QFP_IDENTIFY_RSP_SIZE) return FP_PROTO_ERR_SIZE;
    memset(out, 0, sizeof(*out));
    out->status = rds32(rsp + 0x00u);
    out->supported_ver = rd32(rsp + 0x04u);
    out->matched = rd32(rsp + 0x08u);
    memcpy(out->enrollee_id, rsp + 0x0Cu, 37u);
    memcpy(out->finger_id, rsp + 0x31u, 16u);
    out->identify_type = rd32(rsp + 0x3F0u);
    out->tz_h2fm_state = rd32(rsp + 0x3F4u);
    out->lockout_type = rd32(rsp + 0x3F8u);
    out->lockout_remaining_ms = rd64(rsp + 0x400u);
    return FP_PROTO_OK;
}

int FpProtoBuildEnrollBegin(
    uint8_t *req,
    size_t req_cap,
    uint32_t session_mode,
    uint32_t num_fingers,
    const uint8_t enrollee_id[37],
    const uint8_t finger_ids[5][16],
    uint64_t request_id)
{
    if (!req || req_cap < FP_QFP_ENROLL_BEGIN_REQ_SIZE) return FP_PROTO_ERR_SIZE;
    if (num_fingers > 5u) return FP_PROTO_ERR_RANGE;
    memset(req, 0, FP_QFP_ENROLL_BEGIN_REQ_SIZE);
    wr32(req + 0x00u, FP_QFP_CMD_ENROLL_BEGIN);
    wr32(req + 0x04u, 3u);
    wr32(req + 0x08u, session_mode);
    wr32(req + 0x0Cu, num_fingers);
    if (enrollee_id) {
        memcpy(req + 0x10u, enrollee_id, 37u);
    }
    if (finger_ids) {
        memcpy(req + 0x35u, finger_ids, 5u * 16u);
    }
    /* +0x85..+0x87 is 3-byte pad; request_id at +0x88 */
    wr64(req + 0x88u, request_id);
    return FP_PROTO_OK;
}

int FpProtoParseEnrollBegin(const uint8_t *rsp, size_t rsp_len, FP_QFP_ENROLL_BEGIN_RSP *out) {
    if (!rsp || !out) return FP_PROTO_ERR_INVALID;
    if (rsp_len < FP_QFP_ENROLL_BEGIN_RSP_SIZE) return FP_PROTO_ERR_SIZE;
    memset(out, 0, sizeof(*out));
    out->status = rds32(rsp + 0x00u);
    out->supported_ver = rd32(rsp + 0x04u);
    memcpy(out->data, rsp + 0x08u, 88u);
    return FP_PROTO_OK;
}

int FpProtoBuildEnrollCapture(
    uint8_t *req,
    size_t req_cap,
    uint32_t flags,
    const uint8_t touch_info[40],
    uint64_t request_id)
{
    if (!req || req_cap < FP_QFP_ENROLL_CAPTURE_REQ_SIZE) return FP_PROTO_ERR_SIZE;
    memset(req, 0, FP_QFP_ENROLL_CAPTURE_REQ_SIZE);
    wr32(req + 0x00u, FP_QFP_CMD_ENROLL_CAPTURE);
    wr32(req + 0x04u, 3u);
    wr32(req + 0x08u, flags);
    if (touch_info) {
        memcpy(req + 0x10u, touch_info, 40u);
    }
    wr64(req + 0x38u, request_id);
    return FP_PROTO_OK;
}

int FpProtoParseEnrollCapture(const uint8_t *rsp, size_t rsp_len, FP_QFP_ENROLL_CAPTURE_RSP *out) {
    if (!rsp || !out) return FP_PROTO_ERR_INVALID;
    if (rsp_len < FP_QFP_ENROLL_CAPTURE_RSP_SIZE) return FP_PROTO_ERR_SIZE;
    memset(out, 0, sizeof(*out));
    out->status = rds32(rsp + 0x00u);
    out->supported_ver = rd32(rsp + 0x04u);
    memcpy(out->enroll_result, rsp + 0x08u, 268u);
    return FP_PROTO_OK;
}

int FpProtoBuildEnrollCommit(uint8_t *req, size_t req_cap, uint64_t slot_mask, uint64_t request_id) {
    if (!req || req_cap < FP_QFP_ENROLL_COMMIT_REQ_SIZE) return FP_PROTO_ERR_SIZE;
    memset(req, 0, FP_QFP_ENROLL_COMMIT_REQ_SIZE);
    wr32(req + 0x00u, FP_QFP_CMD_ENROLL_COMMIT);
    wr32(req + 0x04u, 2u);
    wr64(req + 0x08u, slot_mask);
    wr64(req + 0x10u, request_id);
    return FP_PROTO_OK;
}

int FpProtoBuildEnrollCancel(uint8_t *req, size_t req_cap, uint64_t request_id) {
    if (!req || req_cap < FP_QFP_ENROLL_CANCEL_REQ_SIZE) return FP_PROTO_ERR_SIZE;
    memset(req, 0, FP_QFP_ENROLL_CANCEL_REQ_SIZE);
    wr32(req + 0x00u, FP_QFP_CMD_ENROLL_CANCEL);
    wr32(req + 0x04u, 2u);
    wr64(req + 0x08u, request_id);
    return FP_PROTO_OK;
}

int FpProtoBuildSetStoragePath(uint8_t *req, size_t req_cap, const char *enrollee_id, const char *storage_path, uint64_t request_id) {
    if (!req || req_cap < FP_QFP_SET_STORAGE_REQ_SIZE) return FP_PROTO_ERR_SIZE;
    memset(req, 0, FP_QFP_SET_STORAGE_REQ_SIZE);
    wr32(req + 0x00u, FP_QFP_CMD_SET_STORAGE_PATH);
    wr32(req + 0x04u, 2u);
    if (enrollee_id) {
        size_t n = 0;
        while (n < 36u && enrollee_id[n] != '\0') { req[0x08u + n] = (uint8_t)enrollee_id[n]; n++; }
    }
    if (storage_path) {
        size_t n = 0;
        while (n < 255u && storage_path[n] != '\0') { req[0x2Du + n] = (uint8_t)storage_path[n]; n++; }
    }
    wr64(req + 0x130u, request_id);
    return FP_PROTO_OK;
}

int FpProtoBuildDeleteFinger(uint8_t *req, size_t req_cap, const char *enrollee_id, const char *finger_id, uint64_t request_id) {
    if (!req || req_cap < FP_QFP_DELETE_FINGER_REQ_SIZE) return FP_PROTO_ERR_SIZE;
    memset(req, 0, FP_QFP_DELETE_FINGER_REQ_SIZE);
    wr32(req + 0x00u, FP_QFP_CMD_DELETE_FINGER);
    wr32(req + 0x04u, 2u);
    if (enrollee_id) {
        size_t n = 0;
        while (n < 36u && enrollee_id[n] != '\0') { req[0x08u + n] = (uint8_t)enrollee_id[n]; n++; }
    }
    if (finger_id) {
        size_t n = 0;
        while (n < 15u && finger_id[n] != '\0') { req[0x2Du + n] = (uint8_t)finger_id[n]; n++; }
    }
    wr64(req + 0x40u, request_id);
    return FP_PROTO_OK;
}

int FpProtoBuildPreEnroll(uint8_t *req, size_t req_cap) {
    if (!req || req_cap < FP_QFP_PRE_ENROLL_REQ_SIZE) return FP_PROTO_ERR_SIZE;
    memset(req, 0, FP_QFP_PRE_ENROLL_REQ_SIZE);
    wr32(req + 0x00u, FP_QFP_CMD_PRE_ENROLL);
    wr32(req + 0x04u, 1u);
    return FP_PROTO_OK;
}

int FpProtoBuildPostEnroll(uint8_t *req, size_t req_cap) {
    if (!req || req_cap < FP_QFP_POST_ENROLL_REQ_SIZE) return FP_PROTO_ERR_SIZE;
    memset(req, 0, FP_QFP_POST_ENROLL_REQ_SIZE);
    wr32(req + 0x00u, FP_QFP_CMD_POST_ENROLL);
    wr32(req + 0x04u, 1u);
    return FP_PROTO_OK;
}

int FpProtoBuildGenerateChallenge(uint8_t *req, size_t req_cap, uint64_t request_id) {
    if (!req || req_cap < FP_QFP_GEN_CHALLENGE_REQ_SIZE) return FP_PROTO_ERR_SIZE;
    memset(req, 0, FP_QFP_GEN_CHALLENGE_REQ_SIZE);
    wr32(req + 0x00u, FP_QFP_CMD_GENERATE_CHALLENGE);
    wr32(req + 0x04u, 2u);
    wr64(req + 0x08u, request_id);
    return FP_PROTO_OK;
}

int FpProtoParseChallengeRsp(const uint8_t *rsp, size_t rsp_len, int32_t *status_out, uint32_t *ver_out, uint64_t *challenge_out) {
    if (!rsp || rsp_len < FP_QFP_PRE_ENROLL_RSP_SIZE) return FP_PROTO_ERR_SIZE;
    if (status_out) *status_out = rds32(rsp + 0x00u);
    if (ver_out) *ver_out = rd32(rsp + 0x04u);
    if (challenge_out) *challenge_out = rd64(rsp + 0x08u);
    return FP_PROTO_OK;
}

int FpProtoBuildVerifyEnroll(uint8_t *req, size_t req_cap, const uint8_t auth_token[80], uint64_t request_id) {
    if (!req || req_cap < FP_QFP_VERIFY_ENROLL_REQ_SIZE) return FP_PROTO_ERR_SIZE;
    memset(req, 0, FP_QFP_VERIFY_ENROLL_REQ_SIZE);
    wr32(req + 0x00u, FP_QFP_CMD_VERIFY_ENROLL);
    wr32(req + 0x04u, 2u);
    if (auth_token) memcpy(req + 0x08u, auth_token, 80u);
    wr64(req + 0x58u, request_id);
    return FP_PROTO_OK;
}

int FpProtoBuildSetEncapsulatedKey(uint8_t *req, size_t req_cap, const uint8_t *key, uint32_t key_len, uint64_t request_id) {
    if (!req || req_cap < FP_QFP_SET_ENCAP_KEY_REQ_SIZE) return FP_PROTO_ERR_SIZE;
    if (key_len > 1024u) return FP_PROTO_ERR_RANGE;
    memset(req, 0, FP_QFP_SET_ENCAP_KEY_REQ_SIZE);
    wr32(req + 0x00u, FP_QFP_CMD_SET_ENCAP_KEY);
    wr32(req + 0x04u, 2u);
    wr32(req + 0x08u, key_len);
    if (key && key_len > 0u) memcpy(req + 0x0Cu, key, key_len);
    wr64(req + 0x410u, request_id);
    return FP_PROTO_OK;
}

int FpProtoParseStatusRsp(const uint8_t *rsp, size_t rsp_len, FP_QFP_STATUS_RSP *out) {
    if (!rsp || !out) return FP_PROTO_ERR_INVALID;
    if (rsp_len < FP_QFP_ENROLL_COMMIT_RSP_SIZE) return FP_PROTO_ERR_SIZE;
    out->status = rds32(rsp + 0x00u);
    out->supported_ver = rd32(rsp + 0x04u);
    return FP_PROTO_OK;
}

int FpProtoBuildScanV1(uint8_t *req, size_t req_cap, uint32_t arg1, uint32_t arg2) {
    if (!req || req_cap < FP_QFP_SCAN_V1_REQ_SIZE) return FP_PROTO_ERR_SIZE;
    memset(req, 0, FP_QFP_SCAN_V1_REQ_SIZE);
    wr32(req + 0x00u, FP_QFP_CMD_SCAN_V1);
    wr32(req + 0x04u, 1u);
    wr32(req + 0x08u, arg1);
    wr32(req + 0x0Cu, arg2);
    return FP_PROTO_OK;
}

int FpProtoParseScanV1(const uint8_t *rsp, size_t rsp_len, FP_QFP_SCAN_V1_RSP *out) {
    if (!rsp || !out) return FP_PROTO_ERR_INVALID;
    if (rsp_len < FP_QFP_SCAN_V1_HDR_SIZE) return FP_PROTO_ERR_SIZE;

    memset(out, 0, sizeof(*out));
    out->status = rds32(rsp + 0x00u);
    out->supported_ver = rd32(rsp + 0x04u);
    out->image_count = rd32(rsp + 0x08u);
    if (out->image_count > FP_QFP_SCAN_V1_MAX_IMAGES) {
        return FP_PROTO_ERR_RANGE;
    }

    for (uint32_t i = 0; i < out->image_count; i++) {
        const uint8_t *d = rsp + 0x0Cu + (size_t)i * 32u;
        uint32_t meta0 = rd32(d + 0x00u);
        uint32_t frame_id = rd32(d + 0x04u);
        uint32_t meta2 = rd32(d + 0x08u);
        uint32_t len = rd32(d + 0x0Cu);
        uint64_t off = rd64(d + 0x10u);
        uint32_t meta3 = rd32(d + 0x18u);
        uint32_t meta4 = rd32(d + 0x1Cu);

        if (off < (uint64_t)FP_QFP_SCAN_V1_HDR_SIZE) {
            return FP_PROTO_ERR_RANGE;
        }
        if (off > (uint64_t)rsp_len ||
            (uint64_t)len > (uint64_t)rsp_len - off) {
            return FP_PROTO_ERR_OVERFLOW;
        }

        out->images[i].meta0 = meta0;
        out->images[i].frame_id = frame_id;
        out->images[i].meta2 = meta2;
        out->images[i].data_len = len;
        out->images[i].data_offset = off;
        out->images[i].meta3 = meta3;
        out->images[i].meta4 = meta4;
    }

    for (uint32_t i = 0; i < FP_QFP_SCAN_V1_MAX_IMAGES; i++) {
        memcpy(out->scan_touch_s[i], rsp + 0x14Cu + (size_t)i * 28u, 28u);
    }

    return FP_PROTO_OK;
}

int FpProtoBuildAirImageCapture(uint8_t *req, size_t req_cap, uint32_t flags, uint64_t request_id) {
    if (!req || req_cap < FP_QFP_AIR_CAPTURE_REQ_SIZE) return FP_PROTO_ERR_SIZE;
    memset(req, 0, FP_QFP_AIR_CAPTURE_REQ_SIZE);
    wr32(req + 0x00u, FP_QFP_CMD_AIR_IMAGE_CAPTURE);
    wr32(req + 0x04u, 2u);
    wr32(req + 0x08u, flags);
    wr64(req + 0x10u, request_id);
    return FP_PROTO_OK;
}

int FpProtoParseAirImageCapture(const uint8_t *rsp, size_t rsp_len, FP_QFP_AIR_CAPTURE_RSP *out) {
    if (!rsp || !out) return FP_PROTO_ERR_INVALID;
    if (rsp_len < FP_QFP_AIR_CAPTURE_RSP_SIZE) return FP_PROTO_ERR_SIZE;
    memset(out, 0, sizeof(*out));
    out->status = rds32(rsp + 0x00u);
    out->supported_ver = rd32(rsp + 0x04u);
    memcpy(out->payload, rsp + 0x08u, 260u);
    return FP_PROTO_OK;
}

int FpProtoBuildVfsHeader(uint8_t *req, size_t req_cap, const FP_QFP_VFS_META *meta) {
    if (!req || !meta || req_cap < FP_QFP_VFS_HDR_SIZE) return FP_PROTO_ERR_INVALID;
    if (meta->vfs_state < 1u || meta->vfs_state > 4u) return FP_PROTO_ERR_RANGE;
    if (meta->file_size > FP_QFP_VFS_MAX_FILE_SIZE) return FP_PROTO_ERR_RANGE;
    if (meta->buffer_size > FP_QFP_VFS_STAGE2_CHUNK_MAX) return FP_PROTO_ERR_RANGE;
    if ((uint64_t)meta->offset > (uint64_t)meta->file_size ||
        (uint64_t)meta->buffer_size > (uint64_t)meta->file_size - (uint64_t)meta->offset) {
        return FP_PROTO_ERR_OVERFLOW;
    }

    memset(req, 0, FP_QFP_VFS_HDR_SIZE);
    wr32(req + 0x00u, FP_QFP_CMD_VFS);
    wr32(req + 0x04u, meta->file_id);
    wr32(req + 0x08u, meta->file_id_dup);
    wr32(req + 0x0Cu, meta->total_size);
    wr32(req + 0x10u, meta->vfs_mode);
    wr32(req + 0x14u, meta->vfs_state);
    /* +0x18..+0x1F reserved (0) */
    memcpy(req + 0x20u, meta->file_name, 32u);
    memcpy(req + 0x40u, meta->file_path, 256u);
    wr32(req + 0x140u, meta->file_size);
    /* +0x144 reserved (0) */
    wr32(req + 0x148u, meta->offset);
    wr32(req + 0x14Cu, meta->buffer_size);
    wr64(req + 0x150u, meta->tail_flag);
    return FP_PROTO_OK;
}

int FpProtoValidateVfsRsp(const uint8_t *rsp, size_t rsp_len, FP_QFP_VFS_META *meta_out) {
    if (!rsp || !meta_out) return FP_PROTO_ERR_INVALID;
    if (rsp_len < FP_QFP_VFS_HDR_SIZE) return FP_PROTO_ERR_SIZE;

    memset(meta_out, 0, sizeof(*meta_out));
    meta_out->status = rds32(rsp + 0x00u);
    meta_out->file_id = rd32(rsp + 0x04u);
    meta_out->file_id_dup = rd32(rsp + 0x08u);
    meta_out->total_size = rd32(rsp + 0x0Cu);
    meta_out->vfs_mode = rd32(rsp + 0x10u);
    meta_out->vfs_state = rd32(rsp + 0x14u);
    memcpy(meta_out->file_name, rsp + 0x20u, 32u);
    memcpy(meta_out->file_path, rsp + 0x40u, 256u);
    meta_out->file_size = rd32(rsp + 0x140u);
    meta_out->offset = rd32(rsp + 0x148u);
    meta_out->buffer_size = rd32(rsp + 0x14Cu);
    meta_out->tail_flag = rd64(rsp + 0x150u);

    if (meta_out->vfs_state < 1u || meta_out->vfs_state > 4u) return FP_PROTO_ERR_RANGE;
    if (meta_out->file_size > FP_QFP_VFS_MAX_FILE_SIZE) return FP_PROTO_ERR_RANGE;
    if (meta_out->buffer_size > FP_QFP_VFS_STAGE2_CHUNK_MAX) return FP_PROTO_ERR_RANGE;
    if ((uint64_t)meta_out->offset > (uint64_t)meta_out->file_size ||
        (uint64_t)meta_out->buffer_size > (uint64_t)meta_out->file_size - (uint64_t)meta_out->offset) {
        return FP_PROTO_ERR_OVERFLOW;
    }
    if (meta_out->tail_flag == 0ULL) return FP_PROTO_ERR_FORMAT;
    if ((size_t)meta_out->buffer_size > rsp_len - FP_QFP_VFS_HDR_SIZE) {
        return FP_PROTO_ERR_SIZE;
    }
    return FP_PROTO_OK;
}

/* =========================================================================
 * Minimal freestanding CBOR codecs for SM8750 KeyMint 3.0 & Gatekeeper
 * ========================================================================= */
static int cbor_put_head(uint8_t *buf, size_t cap, size_t *pos, uint8_t major, uint64_t val) {
    uint8_t m = (uint8_t)(major << 5);
    if (val < 24ULL) {
        if (*pos + 1u > cap) return FP_PROTO_ERR_SIZE;
        buf[(*pos)++] = (uint8_t)(m | (uint8_t)val);
        return FP_PROTO_OK;
    }
    if (val <= 0xFFULL) {
        if (*pos + 2u > cap) return FP_PROTO_ERR_SIZE;
        buf[(*pos)++] = (uint8_t)(m | 24u);
        buf[(*pos)++] = (uint8_t)val;
        return FP_PROTO_OK;
    }
    if (val <= 0xFFFFULL) {
        if (*pos + 3u > cap) return FP_PROTO_ERR_SIZE;
        buf[(*pos)++] = (uint8_t)(m | 25u);
        buf[(*pos)++] = (uint8_t)(val >> 8);
        buf[(*pos)++] = (uint8_t)(val & 0xFFu);
        return FP_PROTO_OK;
    }
    if (val <= 0xFFFFFFFFULL) {
        if (*pos + 5u > cap) return FP_PROTO_ERR_SIZE;
        buf[(*pos)++] = (uint8_t)(m | 26u);
        buf[(*pos)++] = (uint8_t)(val >> 24);
        buf[(*pos)++] = (uint8_t)(val >> 16);
        buf[(*pos)++] = (uint8_t)(val >> 8);
        buf[(*pos)++] = (uint8_t)(val & 0xFFu);
        return FP_PROTO_OK;
    }
    if (*pos + 9u > cap) return FP_PROTO_ERR_SIZE;
    buf[(*pos)++] = (uint8_t)(m | 27u);
    for (int i = 7; i >= 0; i--) {
        buf[(*pos)++] = (uint8_t)((val >> (i * 8)) & 0xFFu);
    }
    return FP_PROTO_OK;
}

static int cbor_put_bstr(uint8_t *buf, size_t cap, size_t *pos, const uint8_t *data, size_t len) {
    int rc = cbor_put_head(buf, cap, pos, 2u, (uint64_t)len);
    if (rc != FP_PROTO_OK) return rc;
    if (len > cap - *pos) return FP_PROTO_ERR_SIZE;
    if (len > 0u) memcpy(buf + *pos, data, len);
    *pos += len;
    return FP_PROTO_OK;
}

static int cbor_get_head(const uint8_t *buf, size_t len, size_t *pos, uint8_t *major_out, uint64_t *val_out) {
    if (*pos >= len) return FP_PROTO_ERR_FORMAT;
    uint8_t b = buf[(*pos)++];
    *major_out = (uint8_t)(b >> 5);
    uint8_t ai = (uint8_t)(b & 0x1Fu);
    if (ai < 24u) {
        *val_out = ai;
        return FP_PROTO_OK;
    }
    if (ai == 24u) {
        if (len - *pos < 1u) return FP_PROTO_ERR_FORMAT;
        *val_out = buf[(*pos)++];
        return FP_PROTO_OK;
    }
    if (ai == 25u) {
        if (len - *pos < 2u) return FP_PROTO_ERR_FORMAT;
        *val_out = ((uint64_t)buf[*pos] << 8) | (uint64_t)buf[*pos + 1u];
        *pos += 2u;
        return FP_PROTO_OK;
    }
    if (ai == 26u) {
        if (len - *pos < 4u) return FP_PROTO_ERR_FORMAT;
        *val_out = ((uint64_t)buf[*pos] << 24) | ((uint64_t)buf[*pos + 1u] << 16) |
                   ((uint64_t)buf[*pos + 2u] << 8) | (uint64_t)buf[*pos + 3u];
        *pos += 4u;
        return FP_PROTO_OK;
    }
    if (ai == 27u) {
        if (len - *pos < 8u) return FP_PROTO_ERR_FORMAT;
        uint64_t v = 0ULL;
        for (size_t i = 0; i < 8u; i++) v = (v << 8) | (uint64_t)buf[*pos + i];
        *pos += 8u;
        *val_out = v;
        return FP_PROTO_OK;
    }
    return FP_PROTO_ERR_FORMAT;
}

static int cbor_skip_item(const uint8_t *buf, size_t len, size_t *pos, int depth) {
    if (depth > 8) return FP_PROTO_ERR_FORMAT;
    uint8_t maj = 0;
    uint64_t val = 0;
    int rc = cbor_get_head(buf, len, pos, &maj, &val);
    if (rc != FP_PROTO_OK) return rc;
    if (maj == 2u || maj == 3u) {
        if (val > (uint64_t)(len - *pos)) return FP_PROTO_ERR_FORMAT;
        *pos += (size_t)val;
        return FP_PROTO_OK;
    }
    if (maj == 4u) {
        for (uint64_t i = 0; i < val; i++) {
            rc = cbor_skip_item(buf, len, pos, depth + 1);
            if (rc != FP_PROTO_OK) return rc;
        }
        return FP_PROTO_OK;
    }
    if (maj == 5u) {
        for (uint64_t i = 0; i < val; i++) {
            rc = cbor_skip_item(buf, len, pos, depth + 1);
            if (rc != FP_PROTO_OK) return rc;
            rc = cbor_skip_item(buf, len, pos, depth + 1);
            if (rc != FP_PROTO_OK) return rc;
        }
        return FP_PROTO_OK;
    }
    if (maj == 6u) {
        return cbor_skip_item(buf, len, pos, depth + 1);
    }
    return FP_PROTO_OK;
}

int FpKmBuildGetHmacParams(uint8_t *req, size_t req_cap, size_t *req_len_out) {
    if (!req || !req_len_out || req_cap < 4u) return FP_PROTO_ERR_SIZE;
    wr32(req, FP_KM_CMD_GET_HMAC_PARAMS);
    *req_len_out = 4u;
    return FP_PROTO_OK;
}

int FpKmParseGetHmacParams(const uint8_t *rsp, size_t rsp_len, int32_t *km_status_out,
                           uint8_t seed_out[32], uint8_t nonce_out[32]) {
    if (!rsp || !km_status_out || !seed_out || !nonce_out) return FP_PROTO_ERR_INVALID;
    if (rsp_len < 8u) return FP_PROTO_ERR_SIZE;
    *km_status_out = rds32(rsp + 0u);
    uint32_t cbor_len = rd32(rsp + 4u);
    if (*km_status_out != 0) return FP_PROTO_OK;
    if (cbor_len == 0u || (size_t)cbor_len > rsp_len - 8u) return FP_PROTO_ERR_SIZE;

    const uint8_t *cbor = rsp + 8u;
    size_t pos = 0u;
    uint8_t maj = 0;
    uint64_t pairs = 0;
    if (cbor_get_head(cbor, cbor_len, &pos, &maj, &pairs) != FP_PROTO_OK || maj != 5u) {
        return FP_PROTO_ERR_FORMAT;
    }
    int got_seed = 0, got_nonce = 0;
    memset(seed_out, 0, 32u);
    memset(nonce_out, 0, 32u);
    for (uint64_t i = 0; i < pairs; i++) {
        uint8_t kmaj = 0; uint64_t key = 0;
        if (cbor_get_head(cbor, cbor_len, &pos, &kmaj, &key) != FP_PROTO_OK) return FP_PROTO_ERR_FORMAT;
        if (kmaj == 0u && (key == 0x29u || key == 0x2Au)) {
            uint8_t vmaj = 0; uint64_t vlen = 0;
            if (cbor_get_head(cbor, cbor_len, &pos, &vmaj, &vlen) != FP_PROTO_OK ||
                vmaj != 2u || vlen > (uint64_t)(cbor_len - pos)) {
                return FP_PROTO_ERR_FORMAT;
            }
            size_t cp = (vlen > 32u) ? 32u : (size_t)vlen;
            if (key == 0x29u) { memcpy(seed_out, cbor + pos, cp); got_seed = 1; }
            else              { memcpy(nonce_out, cbor + pos, cp); got_nonce = 1; }
            pos += (size_t)vlen;
        } else {
            if (cbor_skip_item(cbor, cbor_len, &pos, 0) != FP_PROTO_OK) return FP_PROTO_ERR_FORMAT;
        }
    }
    return (got_seed && got_nonce) ? FP_PROTO_OK : FP_PROTO_ERR_FORMAT;
}

int FpKmBuildComputeSharedHmac(uint8_t *req, size_t req_cap,
                               const uint8_t seed[32], const uint8_t nonce[32],
                               size_t *req_len_out) {
    if (!req || !seed || !nonce || !req_len_out || req_cap < 81u) return FP_PROTO_ERR_SIZE;
    wr32(req, FP_KM_CMD_COMPUTE_SHARED_HMAC);
    size_t pos = 4u;
    uint8_t elem[72];
    memcpy(elem + 0u, seed, 32u);
    memcpy(elem + 32u, nonce, 32u);
    wr64(elem + 64u, 32ULL);

    if (cbor_put_head(req, req_cap, &pos, 5u, 1ULL) != FP_PROTO_OK) return FP_PROTO_ERR_SIZE;
    if (cbor_put_head(req, req_cap, &pos, 0u, 0x2BULL) != FP_PROTO_OK) return FP_PROTO_ERR_SIZE;
    if (cbor_put_bstr(req, req_cap, &pos, elem, sizeof(elem)) != FP_PROTO_OK) return FP_PROTO_ERR_SIZE;
    *req_len_out = pos;
    return FP_PROTO_OK;
}

int FpKmBuildGkEnroll(uint8_t *req, size_t req_cap, uint32_t uid,
                      const uint8_t *password, size_t password_len, size_t *req_len_out) {
    if (!req || !password || password_len == 0u || !req_len_out) return FP_PROTO_ERR_INVALID;
    if (req_cap < 32u + password_len) return FP_PROTO_ERR_SIZE;
    wr32(req, FP_GK_CMD_ENROLL);
    size_t pos = 4u;
    if (cbor_put_head(req, req_cap, &pos, 5u, 2ULL) != FP_PROTO_OK) return FP_PROTO_ERR_SIZE;
    if (cbor_put_head(req, req_cap, &pos, 0u, 3ULL) != FP_PROTO_OK) return FP_PROTO_ERR_SIZE;
    if (cbor_put_head(req, req_cap, &pos, 0u, (uint64_t)uid) != FP_PROTO_OK) return FP_PROTO_ERR_SIZE;
    if (cbor_put_head(req, req_cap, &pos, 0u, 8ULL) != FP_PROTO_OK) return FP_PROTO_ERR_SIZE;
    if (cbor_put_bstr(req, req_cap, &pos, password, password_len) != FP_PROTO_OK) return FP_PROTO_ERR_SIZE;
    *req_len_out = pos;
    return FP_PROTO_OK;
}

int FpKmParseGkEnroll(const uint8_t *rsp, size_t rsp_len, int32_t *gk_status_out,
                      uint8_t *handle_out, size_t handle_cap, size_t *handle_len_out) {
    if (!rsp || !gk_status_out || !handle_out || !handle_len_out) return FP_PROTO_ERR_INVALID;
    if (rsp_len < 8u) return FP_PROTO_ERR_SIZE;
    *handle_len_out = 0u;
    *gk_status_out = rds32(rsp + 0u);
    uint32_t cbor_len = rd32(rsp + 4u);
    if (*gk_status_out != 0) return FP_PROTO_OK;
    if (cbor_len == 0u || (size_t)cbor_len > rsp_len - 8u) return FP_PROTO_ERR_SIZE;

    const uint8_t *cbor = rsp + 8u;
    size_t pos = 0u;
    uint8_t maj = 0; uint64_t pairs = 0;
    if (cbor_get_head(cbor, cbor_len, &pos, &maj, &pairs) != FP_PROTO_OK || maj != 5u) {
        return FP_PROTO_ERR_FORMAT;
    }
    for (uint64_t i = 0; i < pairs; i++) {
        uint8_t kmaj = 0; uint64_t key = 0;
        if (cbor_get_head(cbor, cbor_len, &pos, &kmaj, &key) != FP_PROTO_OK) return FP_PROTO_ERR_FORMAT;
        if (kmaj == 0u && key == 6u) {
            uint8_t vmaj = 0; uint64_t vlen = 0;
            if (cbor_get_head(cbor, cbor_len, &pos, &vmaj, &vlen) != FP_PROTO_OK ||
                vmaj != 2u || vlen > (uint64_t)(cbor_len - pos)) {
                return FP_PROTO_ERR_FORMAT;
            }
            if (vlen > (uint64_t)handle_cap) return FP_PROTO_ERR_SIZE;
            memcpy(handle_out, cbor + pos, (size_t)vlen);
            *handle_len_out = (size_t)vlen;
            return FP_PROTO_OK;
        }
        if (cbor_skip_item(cbor, cbor_len, &pos, 0) != FP_PROTO_OK) return FP_PROTO_ERR_FORMAT;
    }
    return FP_PROTO_ERR_FORMAT;
}

int FpKmBuildGkVerify(uint8_t *req, size_t req_cap, uint32_t uid, uint64_t challenge,
                      const uint8_t *handle, size_t handle_len,
                      const uint8_t *password, size_t password_len, size_t *req_len_out) {
    if (!req || !handle || handle_len == 0u || !password || password_len == 0u || !req_len_out) {
        return FP_PROTO_ERR_INVALID;
    }
    if (req_cap < 48u + handle_len + password_len) return FP_PROTO_ERR_SIZE;
    wr32(req, FP_GK_CMD_VERIFY);
    size_t pos = 4u;
    if (cbor_put_head(req, req_cap, &pos, 5u, 4ULL) != FP_PROTO_OK) return FP_PROTO_ERR_SIZE;
    if (cbor_put_head(req, req_cap, &pos, 0u, 3ULL) != FP_PROTO_OK) return FP_PROTO_ERR_SIZE;
    if (cbor_put_head(req, req_cap, &pos, 0u, (uint64_t)uid) != FP_PROTO_OK) return FP_PROTO_ERR_SIZE;
    if (cbor_put_head(req, req_cap, &pos, 0u, 4ULL) != FP_PROTO_OK) return FP_PROTO_ERR_SIZE;
    if (cbor_put_head(req, req_cap, &pos, 0u, challenge) != FP_PROTO_OK) return FP_PROTO_ERR_SIZE;
    if (cbor_put_head(req, req_cap, &pos, 0u, 6ULL) != FP_PROTO_OK) return FP_PROTO_ERR_SIZE;
    if (cbor_put_bstr(req, req_cap, &pos, handle, handle_len) != FP_PROTO_OK) return FP_PROTO_ERR_SIZE;
    if (cbor_put_head(req, req_cap, &pos, 0u, 9ULL) != FP_PROTO_OK) return FP_PROTO_ERR_SIZE;
    if (cbor_put_bstr(req, req_cap, &pos, password, password_len) != FP_PROTO_OK) return FP_PROTO_ERR_SIZE;
    *req_len_out = pos;
    return FP_PROTO_OK;
}

int FpKmParseGkVerify(const uint8_t *rsp, size_t rsp_len, int32_t *gk_status_out,
                      uint8_t auth_token_80_out[80]) {
    if (!rsp || !gk_status_out || !auth_token_80_out) return FP_PROTO_ERR_INVALID;
    if (rsp_len < 8u) return FP_PROTO_ERR_SIZE;
    memset(auth_token_80_out, 0, 80u);
    *gk_status_out = rds32(rsp + 0u);
    uint32_t cbor_len = rd32(rsp + 4u);
    if (*gk_status_out != 0) return FP_PROTO_OK;
    if (cbor_len == 0u || (size_t)cbor_len > rsp_len - 8u) return FP_PROTO_ERR_SIZE;

    const uint8_t *cbor = rsp + 8u;
    size_t pos = 0u;
    uint8_t maj = 0; uint64_t pairs = 0;
    if (cbor_get_head(cbor, cbor_len, &pos, &maj, &pairs) != FP_PROTO_OK || maj != 5u) {
        return FP_PROTO_ERR_FORMAT;
    }
    uint32_t seen = 0u;
    for (uint64_t i = 0; i < pairs; i++) {
        uint8_t kmaj = 0; uint64_t key = 0;
        if (cbor_get_head(cbor, cbor_len, &pos, &kmaj, &key) != FP_PROTO_OK) return FP_PROTO_ERR_FORMAT;
        if (kmaj == 0u && key == 0x10u) {
            uint8_t vmaj = 0; uint64_t vlen = 0;
            if (cbor_get_head(cbor, cbor_len, &pos, &vmaj, &vlen) != FP_PROTO_OK ||
                vmaj != 2u || vlen > (uint64_t)(cbor_len - pos)) {
                return FP_PROTO_ERR_FORMAT;
            }
            size_t cp = (vlen > 32u) ? 32u : (size_t)vlen;
            memcpy(auth_token_80_out + 48u, cbor + pos, cp);
            pos += (size_t)vlen;
            seen |= (1u << 6);
        } else if (kmaj == 0u && (key == 0xBu || key == 0x4u || key == 0xCu ||
                                  key == 0xDu || key == 0xEu || key == 0xFu)) {
            uint8_t vmaj = 0; uint64_t val = 0;
            if (cbor_get_head(cbor, cbor_len, &pos, &vmaj, &val) != FP_PROTO_OK) {
                return FP_PROTO_ERR_FORMAT;
            }
            if (vmaj == 1u) val = ~val; /* CBOR negative int -> two's complement u64 */
            else if (vmaj != 0u) return FP_PROTO_ERR_FORMAT;
            if (key == 0xBu) { auth_token_80_out[0] = (uint8_t)val; seen |= (1u << 0); }
            else if (key == 0x4u) { wr64(auth_token_80_out + 8u, val); seen |= (1u << 1); }
            else if (key == 0xCu) { wr64(auth_token_80_out + 16u, val); seen |= (1u << 2); }
            else if (key == 0xDu) { wr64(auth_token_80_out + 24u, val); seen |= (1u << 3); }
            else if (key == 0xEu) { wr32(auth_token_80_out + 32u, (uint32_t)val); seen |= (1u << 4); }
            else if (key == 0xFu) { wr64(auth_token_80_out + 40u, val); seen |= (1u << 5); }
        } else {
            if (cbor_skip_item(cbor, cbor_len, &pos, 0) != FP_PROTO_OK) return FP_PROTO_ERR_FORMAT;
        }
    }
    return (seen == 0x7Fu) ? FP_PROTO_OK : FP_PROTO_ERR_FORMAT;
}

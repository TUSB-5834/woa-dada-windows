/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Host ASan/UBSan black-box acceptance & regression tests for Xiaomi 15
 * (dada, SM8750-AB) fingerprint Qfp codecs, split-ELF reassembler, WBDI
 * payload codecs, and power/QTEE/capture state machine.
 */
#include "../dada_fp_abi.h"
#include "../fp_proto.h"
#include "../fp_state.h"
#include "../fp_wbdi_codec.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint16_t rd16le(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t rd32le(const uint8_t *p) {
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static int32_t rds32le(const uint8_t *p) {
    return (int32_t)rd32le(p);
}

static uint64_t rd64le(const uint8_t *p) {
    return (uint64_t)rd32le(p) | ((uint64_t)rd32le(p + 4) << 32);
}

static void wr16le(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void wr32le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void wr64le(uint8_t *p, uint64_t v) {
    wr32le(p, (uint32_t)(v & 0xFFFFFFFFULL));
    wr32le(p + 4, (uint32_t)(v >> 32));
}

static void build_elf32_mdt(
    uint8_t *mdt,
    size_t mdt_len,
    uint32_t e_phoff,
    uint16_t e_phentsize,
    uint16_t e_phnum,
    const uint32_t *p_offsets)
{
    memset(mdt, 0, mdt_len);
    mdt[0] = 0x7Fu;
    mdt[1] = 'E';
    mdt[2] = 'L';
    mdt[3] = 'F';
    mdt[4] = 1u; /* ELFCLASS32 */
    mdt[5] = 1u; /* ELFDATA2LSB */
    mdt[6] = 1u; /* EV_CURRENT */
    wr32le(mdt + 0x1Cu, e_phoff);
    wr16le(mdt + 0x2Au, e_phentsize);
    wr16le(mdt + 0x2Cu, e_phnum);
    if (p_offsets && (uint64_t)e_phoff + (uint64_t)e_phnum * (uint64_t)e_phentsize <= mdt_len) {
        for (uint16_t i = 0; i < e_phnum; i++) {
            uint8_t *ph = mdt + e_phoff + (size_t)i * e_phentsize;
            wr32le(ph + 0x00u, 1u); /* PT_LOAD */
            wr32le(ph + 0x04u, p_offsets[i]);
        }
    }
}

static void build_elf64_mdt(
    uint8_t *mdt,
    size_t mdt_len,
    uint64_t e_phoff,
    uint16_t e_phentsize,
    uint16_t e_phnum,
    const uint64_t *p_offsets)
{
    memset(mdt, 0, mdt_len);
    mdt[0] = 0x7Fu;
    mdt[1] = 'E';
    mdt[2] = 'L';
    mdt[3] = 'F';
    mdt[4] = 2u; /* ELFCLASS64 */
    mdt[5] = 1u; /* ELFDATA2LSB */
    mdt[6] = 1u; /* EV_CURRENT */
    wr64le(mdt + 0x20u, e_phoff);
    wr16le(mdt + 0x36u, e_phentsize);
    wr16le(mdt + 0x38u, e_phnum);
    if (p_offsets && e_phoff <= mdt_len &&
        (uint64_t)e_phnum * (uint64_t)e_phentsize <= mdt_len - e_phoff) {
        for (uint16_t i = 0; i < e_phnum; i++) {
            uint8_t *ph = mdt + (size_t)e_phoff + (size_t)i * e_phentsize;
            wr32le(ph + 0x00u, 1u); /* PT_LOAD */
            wr64le(ph + 0x08u, p_offsets[i]);
        }
    }
}

static void test_split_elf(void) {
    /* 1. Valid ELF32 multi-segment with non-contiguous p_offset + gaps */
    uint8_t mdt32[52 + 4 * 32];
    const uint32_t off32[4] = { 0x000u, 0x200u, 0x180u, 0x350u };
    build_elf32_mdt(mdt32, sizeof(mdt32), 52u, 32u, 4u, off32);
    mdt32[16] = 0xABu; /* sentinel in ELF header */

    const uint8_t b01_32[17] = "SEG1_PAYLOAD_DATA";
    const uint8_t b02_32[9]  = "SEG2_EARL";
    const uint8_t b03_32[12] = "SEG3_TRAILER";
    FP_ELF_SEGMENT segs32[4] = {
        { NULL, 0u },
        { b01_32, sizeof(b01_32) },
        { b02_32, sizeof(b02_32) },
        { b03_32, sizeof(b03_32) },
    };

    size_t out_sz = 0u;
    assert(FpProtoReassembleSplitElf(mdt32, sizeof(mdt32), segs32, 4u, NULL, 0u, &out_sz) == FP_PROTO_OK);
    assert(out_sz == 0x350u + sizeof(b03_32));

    uint8_t out32[1024];
    memset(out32, 0xCC, sizeof(out32));
    assert(FpProtoReassembleSplitElf(mdt32, sizeof(mdt32), segs32, 4u, out32, out_sz - 1u, &out_sz) == FP_PROTO_ERR_SIZE);
    assert(FpProtoReassembleSplitElf(mdt32, sizeof(mdt32), segs32, 4u, out32, sizeof(out32), &out_sz) == FP_PROTO_OK);
    assert(memcmp(out32, mdt32, sizeof(mdt32)) == 0);
    assert(memcmp(out32 + 0x180u, b02_32, sizeof(b02_32)) == 0);
    assert(memcmp(out32 + 0x200u, b01_32, sizeof(b01_32)) == 0);
    assert(memcmp(out32 + 0x350u, b03_32, sizeof(b03_32)) == 0);
    /* Verify zero-padded gaps */
    for (size_t i = sizeof(mdt32); i < 0x180u; i++) assert(out32[i] == 0u);
    for (size_t i = 0x180u + sizeof(b02_32); i < 0x200u; i++) assert(out32[i] == 0u);
    for (size_t i = 0x200u + sizeof(b01_32); i < 0x350u; i++) assert(out32[i] == 0u);

    /* 2. Valid ELF64 9-segment (.b00 + .b01..b08) resembling fpapp */
    uint8_t mdt64[64 + 9 * 56];
    const uint64_t off64[9] = {
        0x0000u, 0x1000u, 0x1400u, 0x1600u, 0x1900u, 0x1C00u, 0x2000u, 0x2400u, 0x2800u
    };
    build_elf64_mdt(mdt64, sizeof(mdt64), 64u, 56u, 9u, off64);
    uint8_t seg_storage[9][64];
    FP_ELF_SEGMENT segs64[9];
    for (size_t i = 0; i < 9u; i++) {
        memset(seg_storage[i], (int)(0xA0u + i), sizeof(seg_storage[i]));
        segs64[i].data = seg_storage[i];
        segs64[i].len = (i == 0u) ? 0u : (16u + i * 3u);
    }
    /* Explicitly provide .b00 too (non-zero) */
    segs64[0].data = mdt64;
    segs64[0].len = sizeof(mdt64);

    uint8_t out64[16384];
    size_t out64_sz = 0u;
    assert(FpProtoReassembleSplitElf(mdt64, sizeof(mdt64), segs64, 9u, out64, sizeof(out64), &out64_sz) == FP_PROTO_OK);
    assert(out64_sz == off64[8] + segs64[8].len);
    for (size_t i = 1; i < 9u; i++) {
        assert(memcmp(out64 + off64[i], segs64[i].data, segs64[i].len) == 0);
        for (size_t g = off64[i - 1u] + segs64[i - 1u].len; g < off64[i]; g++) {
            assert(out64[g] == 0u);
        }
    }

    /* 3. Adversarial / malformed inputs */
    assert(FpProtoReassembleSplitElf(NULL, sizeof(mdt64), segs64, 9u, out64, sizeof(out64), &out64_sz) == FP_PROTO_ERR_INVALID);
    assert(FpProtoReassembleSplitElf(mdt64, 51u, segs64, 9u, out64, sizeof(out64), &out64_sz) == FP_PROTO_ERR_INVALID);
    assert(FpProtoReassembleSplitElf(mdt64, sizeof(mdt64), NULL, 9u, out64, sizeof(out64), &out64_sz) == FP_PROTO_ERR_INVALID);
    assert(FpProtoReassembleSplitElf(mdt64, sizeof(mdt64), segs64, 9u, out64, sizeof(out64), NULL) == FP_PROTO_ERR_INVALID);

    uint8_t bad_magic[64];
    memcpy(bad_magic, mdt64, 64u);
    bad_magic[0] = 0x00u;
    assert(FpProtoReassembleSplitElf(bad_magic, sizeof(bad_magic), segs64, 9u, out64, sizeof(out64), &out64_sz) == FP_PROTO_ERR_FORMAT);

    uint8_t bad_class[64];
    memcpy(bad_class, mdt64, 64u);
    bad_class[4] = 3u;
    assert(FpProtoReassembleSplitElf(bad_class, sizeof(bad_class), segs64, 9u, out64, sizeof(out64), &out64_sz) == FP_PROTO_ERR_FORMAT);

    uint8_t zero_phnum[128];
    build_elf64_mdt(zero_phnum, sizeof(zero_phnum), 64u, 56u, 0u, NULL);
    assert(FpProtoReassembleSplitElf(zero_phnum, sizeof(zero_phnum), segs64, 9u, out64, sizeof(out64), &out64_sz) == FP_PROTO_ERR_FORMAT);

    uint8_t oob_phoff[128];
    build_elf64_mdt(oob_phoff, sizeof(oob_phoff), 200u, 56u, 1u, NULL);
    assert(FpProtoReassembleSplitElf(oob_phoff, sizeof(oob_phoff), segs64, 1u, out64, sizeof(out64), &out64_sz) == FP_PROTO_ERR_RANGE);

    /* Segment count mismatch (< e_phnum) */
    assert(FpProtoReassembleSplitElf(mdt64, sizeof(mdt64), segs64, 8u, out64, sizeof(out64), &out64_sz) == FP_PROTO_ERR_INVALID);

    /* Integer overflow in p_offset + seg_len */
    uint8_t ovf_mdt[64 + 2 * 56];
    const uint64_t ovf_off[2] = { 0u, UINT64_MAX - 15ULL };
    build_elf64_mdt(ovf_mdt, sizeof(ovf_mdt), 64u, 56u, 2u, ovf_off);
    FP_ELF_SEGMENT ovf_segs[2] = {
        { NULL, 0u },
        { seg_storage[1], 32u },
    };
    assert(FpProtoReassembleSplitElf(ovf_mdt, sizeof(ovf_mdt), ovf_segs, 2u, out64, sizeof(out64), &out64_sz) == FP_PROTO_ERR_OVERFLOW);

    /* Non-zero segment with NULL data pointer */
    FP_ELF_SEGMENT null_data[2] = { { NULL, 0u }, { NULL, 16u } };
    uint8_t mdt2[64 + 2 * 56];
    const uint64_t off2[2] = { 0u, 0x100u };
    build_elf64_mdt(mdt2, sizeof(mdt2), 64u, 56u, 2u, off2);
    assert(FpProtoReassembleSplitElf(mdt2, sizeof(mdt2), null_data, 2u, out64, sizeof(out64), &out64_sz) == FP_PROTO_ERR_INVALID);
}

static void test_qfp_codecs(void) {
    /* 1. CheckSensorID_QCOM (56B req/rsp) */
    uint8_t probe_req[FP_QFP_SENSOR_ID_REQ_SIZE];
    assert(FpProtoBuildSensorIdProbe(probe_req, FP_QFP_SENSOR_ID_REQ_SIZE - 1u) == FP_PROTO_ERR_SIZE);
    assert(FpProtoBuildSensorIdProbe(probe_req, sizeof(probe_req)) == FP_PROTO_OK);
    assert(rd64le(probe_req + 0x08u) == 4ULL);
    assert(rd32le(probe_req + 0x10u) == 1u);

    uint8_t probe_rsp[FP_QFP_SENSOR_ID_RSP_SIZE];
    memset(probe_rsp, 0, sizeof(probe_rsp));
    wr64le(probe_rsp + 0x18u, FP_QFS4008_CHIP_ID);
    uint64_t chip_id = 0ULL;
    assert(FpProtoParseSensorIdProbe(probe_rsp, sizeof(probe_rsp) - 1u, &chip_id) == FP_PROTO_ERR_SIZE);
    assert(FpProtoParseSensorIdProbe(probe_rsp, sizeof(probe_rsp), &chip_id) == FP_PROTO_OK);
    assert(chip_id == 0x02400100ULL);
    wr64le(probe_rsp + 0x18u, 0x024001FFULL);
    assert(FpProtoParseSensorIdProbe(probe_rsp, sizeof(probe_rsp), &chip_id) == FP_PROTO_OK);
    assert(chip_id != FP_QFS4008_CHIP_ID);

    /* 2. calibAndTestV2 (335, ctrl=21, field=100, 70B/50B) */
    uint8_t uid_req[FP_QFP_CALIB_MFG_REQ_SIZE];
    assert(FpProtoBuildCalibFieldMfgGet(uid_req, sizeof(uid_req) - 1u, 0x1234ULL) == FP_PROTO_ERR_SIZE);
    assert(FpProtoBuildCalibFieldMfgGet(uid_req, sizeof(uid_req), 0x1122334455667788ULL) == FP_PROTO_OK);
    assert(rd32le(uid_req + 0x00u) == 335u);
    assert(rd32le(uid_req + 0x04u) == 2u);
    assert(rd32le(uid_req + 0x08u) == 1u);
    assert(rd32le(uid_req + 0x0Cu) == 21u);
    assert(rd32le(uid_req + 0x10u) == 38u);
    assert(rd64le(uid_req + 0x18u) == 0x1122334455667788ULL);
    assert(rd16le(uid_req + 0x20u) == 11u);
    assert(rd16le(uid_req + 0x22u) == 0u);
    assert(rd16le(uid_req + 0x24u) == 100u);

    uint8_t uid_rsp[FP_QFP_CALIB_MFG_RSP_SIZE];
    memset(uid_rsp, 0, sizeof(uid_rsp));
    wr32le(uid_rsp + 0x00u, 0u);
    wr32le(uid_rsp + 0x04u, 2u);
    wr32le(uid_rsp + 0x08u, 38u);
    memcpy(uid_rsp + 0x12u, "1420301000002A4BD0B497", 23u);
    int32_t uid_status = -1;
    uint8_t uid_out[32];
    assert(FpProtoParseCalibFieldMfgGet(uid_rsp, sizeof(uid_rsp) - 1u, &uid_status, uid_out) == FP_PROTO_ERR_SIZE);
    assert(FpProtoParseCalibFieldMfgGet(uid_rsp, sizeof(uid_rsp), &uid_status, uid_out) == FP_PROTO_OK);
    assert(uid_status == 0);
    assert(strcmp((const char *)uid_out, "1420301000002A4BD0B497") == 0);

    /* Non-NUL-terminated 32-byte UID must be clamped cleanly */
    memset(uid_rsp + 0x12u, 'Z', 32u);
    assert(FpProtoParseCalibFieldMfgGet(uid_rsp, sizeof(uid_rsp), &uid_status, uid_out) == FP_PROTO_OK);
    assert(uid_out[31] == '\0');
    assert(strlen((const char *)uid_out) == 31u);

    /* 3. openFrameworkV2 (379, 40B/160B) - exact offsets +0x18 retry_counter req & +0x08/+0x94/+0x98 rsp */
    uint8_t fw_req[FP_QFP_OPEN_FW_REQ_SIZE];
    assert(FpProtoBuildOpenFramework(fw_req, sizeof(fw_req) - 1u, 1u, 3, 99ULL) == FP_PROTO_ERR_SIZE);
    assert(FpProtoBuildOpenFramework(fw_req, sizeof(fw_req), 1u, -2, 0xCAFEULL) == FP_PROTO_OK);
    assert(rd32le(fw_req + 0x00u) == 379u);
    assert(rd32le(fw_req + 0x04u) == 2u);
    assert(rd32le(fw_req + 0x08u) == 1u);
    assert(rd64le(fw_req + 0x10u) == 0ULL);
    assert(rds32le(fw_req + 0x18u) == -2);
    assert(rd32le(fw_req + 0x1Cu) == 0u);
    assert(rd64le(fw_req + 0x20u) == 0xCAFEULL);

    assert(FpProtoBuildOpenFramework(fw_req, sizeof(fw_req), 2u, 7, 0x1234ULL) == FP_PROTO_OK);
    assert(rd32le(fw_req + 0x08u) == 2u);
    assert(rd64le(fw_req + 0x10u) == 0ULL);
    assert(rds32le(fw_req + 0x18u) == 7);
    assert(rd32le(fw_req + 0x1Cu) == 0u);
    assert(rd64le(fw_req + 0x20u) == 0x1234ULL);

    uint8_t fw_rsp[FP_QFP_OPEN_FW_RSP_SIZE];
    memset(fw_rsp, 0, sizeof(fw_rsp));
    wr32le(fw_rsp + 0x00u, (uint32_t)-5);
    wr32le(fw_rsp + 0x04u, 2u);
    fw_rsp[0x08u] = 15u;
    fw_rsp[0x09u] = 3u;
    fw_rsp[0x0Au] = 0u;
    fw_rsp[0x0Bu] = 6u;
    fw_rsp[0x93u] = 0x5Au; /* last byte of framework_info[140] */
    wr32le(fw_rsp + 0x94u, 2u);            /* next_stage @ +0x94 */
    wr32le(fw_rsp + 0x98u, (uint32_t)-1);  /* retry_counter @ +0x98 */
    wr32le(fw_rsp + 0x9Cu, 0x12345678u);   /* reserved @ +0x9C */

    FP_QFP_OPEN_FW_RSP fw_parsed;
    assert(FpProtoParseOpenFramework(fw_rsp, sizeof(fw_rsp) - 1u, &fw_parsed) == FP_PROTO_ERR_SIZE);
    assert(FpProtoParseOpenFramework(fw_rsp, sizeof(fw_rsp), &fw_parsed) == FP_PROTO_OK);
    assert(fw_parsed.status == -5);
    assert(fw_parsed.supported_ver == 2u);
    assert(fw_parsed.framework_info[0] == 15u);
    assert(fw_parsed.framework_info[1] == 3u);
    assert(fw_parsed.framework_info[2] == 0u);
    assert(fw_parsed.framework_info[3] == 6u);
    assert(fw_parsed.framework_info[139] == 0x5Au);
    assert(fw_parsed.next_stage == 2u);
    assert(fw_parsed.retry_counter == -1);
    assert(fw_parsed.reserved == 0x12345678u);

    /* 4. getSensorPropsV3 (308, 16B/492B) */
    uint8_t props_req[FP_QFP_SENSOR_PROPS_REQ_SIZE];
    assert(FpProtoBuildGetSensorProps(props_req, sizeof(props_req), 0x42ULL) == FP_PROTO_OK);
    assert(rd32le(props_req + 0x00u) == 308u);
    assert(rd32le(props_req + 0x04u) == 3u);
    assert(rd64le(props_req + 0x08u) == 0x42ULL);

    uint8_t props_rsp[FP_QFP_SENSOR_PROPS_RSP_SIZE];
    memset(props_rsp, 0, sizeof(props_rsp));
    wr32le(props_rsp + 0x00u, 0u);
    wr32le(props_rsp + 0x04u, 3u);
    wr32le(props_rsp + 0x08u, 0x02400100u);
    memcpy(props_rsp + 0x0Cu, "1420301000002A4BD0B497", 23u);
    wr32le(props_rsp + 0x54u, 5u);
    wr32le(props_rsp + 0x1D8u, 518u);
    wr32le(props_rsp + 0x1DCu, 1954u);
    wr32le(props_rsp + 0x1E0u, 164u);
    wr32le(props_rsp + 0x1E4u, 164u);
    wr32le(props_rsp + 0x1E8u, 1u);
    FP_QFP_SENSOR_PROPS_RSP props_out;
    assert(FpProtoParseGetSensorProps(props_rsp, sizeof(props_rsp) - 1u, &props_out) == FP_PROTO_ERR_SIZE);
    assert(FpProtoParseGetSensorProps(props_rsp, sizeof(props_rsp), &props_out) == FP_PROTO_OK);
    assert(props_out.chip_id == 0x02400100u);
    assert(props_out.max_enrollments == 5u);
    assert(props_out.loc_x == 518 && props_out.loc_y == 1954 && props_out.loc_w == 164u && props_out.loc_h == 164u);

    /* 5. retrieveIPCV2 (348, 16B/1292B) */
    uint8_t ipc_req[FP_QFP_RETRIEVE_IPC_REQ_SIZE];
    assert(FpProtoBuildRetrieveIpc(ipc_req, sizeof(ipc_req), 7ULL) == FP_PROTO_OK);
    assert(rd32le(ipc_req + 0x00u) == 348u);
    assert(rd32le(ipc_req + 0x04u) == 2u);
    uint8_t ipc_rsp[FP_QFP_RETRIEVE_IPC_RSP_SIZE];
    memset(ipc_rsp, 0, sizeof(ipc_rsp));
    wr32le(ipc_rsp + 0x08u, 2u);
    ipc_rsp[0x0Cu] = 0x33u;
    ipc_rsp[0x50Bu] = 0x44u;
    FP_QFP_RETRIEVE_IPC_RSP ipc_out;
    assert(FpProtoParseRetrieveIpc(ipc_rsp, sizeof(ipc_rsp) - 1u, &ipc_out) == FP_PROTO_ERR_SIZE);
    assert(FpProtoParseRetrieveIpc(ipc_rsp, sizeof(ipc_rsp), &ipc_out) == FP_PROTO_OK);
    assert(ipc_out.num_msg == 2u);
    assert(ipc_out.msg_buf[0] == 0x33u && ipc_out.msg_buf[1279] == 0x44u);

    /* 6. identifyCaptureV4 (300, 232B/1032B) */
    uint8_t touch40[40];
    assert(FpProtoBuildTouchInfo(touch40, 0u, 1u, 679u, 2488u, 123456ULL) == FP_PROTO_ERR_RANGE);
    assert(FpProtoBuildTouchInfo(touch40, 1u, 1u, 679u, 2488u, 123456ULL) == FP_PROTO_OK);
    assert(rd32le(touch40 + 0x04u) == 1u && rd32le(touch40 + 0x08u) == 1u &&
           rd32le(touch40 + 0x0Cu) == 679u && rd32le(touch40 + 0x10u) == 2488u &&
           rd64le(touch40 + 0x20u) == 123456ULL);
    uint8_t enrollee37[37];
    memset(enrollee37, 0, sizeof(enrollee37));
    memcpy(enrollee37, "user-0001", 10u);
    uint8_t id_req[FP_QFP_IDENTIFY_REQ_SIZE];
    assert(FpProtoBuildIdentifyCapture(id_req, sizeof(id_req), 0x10u, touch40, enrollee37, 0xABCDULL) == FP_PROTO_OK);
    assert(rd32le(id_req + 0x00u) == 300u);
    assert(rd32le(id_req + 0x04u) == 4u);
    assert(rd32le(id_req + 0x08u) == 0x10u);
    assert(memcmp(id_req + 0x50u, enrollee37, 37u) == 0);
    assert(memcmp(id_req + 0x88u, touch40, 40u) == 0);
    assert(rd32le(id_req + 0xD8u) == 1u);
    assert(rd64le(id_req + 0xE0u) == 0xABCDULL);

    uint8_t id_rsp[FP_QFP_IDENTIFY_RSP_SIZE];
    memset(id_rsp, 0, sizeof(id_rsp));
    wr32le(id_rsp + 0x08u, 1u);
    memcpy(id_rsp + 0x0Cu, "user-0001", 10u);
    memcpy(id_rsp + 0x31u, "finger-01", 10u);
    wr32le(id_rsp + 0x3F0u, 3u);
    wr32le(id_rsp + 0x3F4u, 7u);
    wr32le(id_rsp + 0x3F8u, 2u);
    wr64le(id_rsp + 0x400u, 30000ULL);
    FP_QFP_IDENTIFY_RSP id_out;
    assert(FpProtoParseIdentifyCapture(id_rsp, sizeof(id_rsp) - 1u, &id_out) == FP_PROTO_ERR_SIZE);
    assert(FpProtoParseIdentifyCapture(id_rsp, sizeof(id_rsp), &id_out) == FP_PROTO_OK);
    assert(id_out.matched == 1u);
    assert(strcmp((const char *)id_out.enrollee_id, "user-0001") == 0);
    assert(strcmp((const char *)id_out.finger_id, "finger-01") == 0);
    assert(id_out.identify_type == 3u && id_out.tz_h2fm_state == 7u &&
           id_out.lockout_type == 2u && id_out.lockout_remaining_ms == 30000ULL);

    /* 7. enrollBeginV3 / CaptureV3 / CommitV2 / CancelV2 (301/322/323/324) */
    uint8_t finger_ids[5][16];
    memset(finger_ids, 0, sizeof(finger_ids));
    memcpy(finger_ids[0], "f0", 3u);
    memcpy(finger_ids[4], "f4", 3u);
    uint8_t eb_req[FP_QFP_ENROLL_BEGIN_REQ_SIZE];
    assert(FpProtoBuildEnrollBegin(eb_req, sizeof(eb_req), 1u, 6u, enrollee37, finger_ids, 1ULL) == FP_PROTO_ERR_RANGE);
    assert(FpProtoBuildEnrollBegin(eb_req, sizeof(eb_req), 2u, 5u, enrollee37, finger_ids, 0x55ULL) == FP_PROTO_OK);
    assert(rd32le(eb_req + 0x00u) == 301u && rd32le(eb_req + 0x04u) == 3u);
    assert(rd32le(eb_req + 0x0Cu) == 5u && rd64le(eb_req + 0x88u) == 0x55ULL);

    uint8_t eb_rsp[FP_QFP_ENROLL_BEGIN_RSP_SIZE];
    memset(eb_rsp, 0, sizeof(eb_rsp));
    eb_rsp[0x08u] = 0x77u;
    FP_QFP_ENROLL_BEGIN_RSP eb_out;
    assert(FpProtoParseEnrollBegin(eb_rsp, sizeof(eb_rsp) - 1u, &eb_out) == FP_PROTO_ERR_SIZE);
    assert(FpProtoParseEnrollBegin(eb_rsp, sizeof(eb_rsp), &eb_out) == FP_PROTO_OK);
    assert(eb_out.data[0] == 0x77u);

    uint8_t ec_req[FP_QFP_ENROLL_CAPTURE_REQ_SIZE];
    assert(FpProtoBuildEnrollCapture(ec_req, sizeof(ec_req), 4u, touch40, 0x66ULL) == FP_PROTO_OK);
    assert(rd32le(ec_req + 0x00u) == 322u && rd64le(ec_req + 0x38u) == 0x66ULL);
    uint8_t ec_rsp[FP_QFP_ENROLL_CAPTURE_RSP_SIZE];
    memset(ec_rsp, 0, sizeof(ec_rsp));
    ec_rsp[0x08u] = 0x88u;
    FP_QFP_ENROLL_CAPTURE_RSP ec_out;
    assert(FpProtoParseEnrollCapture(ec_rsp, sizeof(ec_rsp) - 1u, &ec_out) == FP_PROTO_ERR_SIZE);
    assert(FpProtoParseEnrollCapture(ec_rsp, sizeof(ec_rsp), &ec_out) == FP_PROTO_OK);
    assert(ec_out.enroll_result[0] == 0x88u);

    uint8_t commit_req[FP_QFP_ENROLL_COMMIT_REQ_SIZE];
    assert(FpProtoBuildEnrollCommit(commit_req, sizeof(commit_req), 0x1FULL, 0x77ULL) == FP_PROTO_OK);
    assert(rd32le(commit_req + 0x00u) == 323u && rd64le(commit_req + 0x08u) == 0x1FULL);
    uint8_t cancel_req[FP_QFP_ENROLL_CANCEL_REQ_SIZE];
    assert(FpProtoBuildEnrollCancel(cancel_req, sizeof(cancel_req), 0x88ULL) == FP_PROTO_OK);
    assert(rd32le(cancel_req + 0x00u) == 324u && rd64le(cancel_req + 0x08u) == 0x88ULL);

    uint8_t st_rsp[FP_QFP_ENROLL_COMMIT_RSP_SIZE];
    wr32le(st_rsp + 0x00u, 0u);
    wr32le(st_rsp + 0x04u, 2u);
    FP_QFP_STATUS_RSP st_out;
    assert(FpProtoParseStatusRsp(st_rsp, sizeof(st_rsp) - 1u, &st_out) == FP_PROTO_ERR_SIZE);
    assert(FpProtoParseStatusRsp(st_rsp, sizeof(st_rsp), &st_out) == FP_PROTO_OK);
    assert(st_out.status == 0 && st_out.supported_ver == 2u);

    /* 8. scanV1 (1101, 16B/262144B) valid + adversarial bounds (32B image_v1 + 28B scan_touch_s) */
    uint8_t scan_req[FP_QFP_SCAN_V1_REQ_SIZE];
    assert(FpProtoBuildScanV1(scan_req, sizeof(scan_req), 1u, 2u) == FP_PROTO_OK);
    assert(rd32le(scan_req + 0x00u) == 1101u && rd32le(scan_req + 0x04u) == 1u);

    uint8_t *scan_rsp = (uint8_t *)calloc(1u, FP_QFP_SCAN_V1_RSP_SIZE);
    assert(scan_rsp != NULL);
    wr32le(scan_rsp + 0x00u, 0u);
    wr32le(scan_rsp + 0x04u, 1u);
    wr32le(scan_rsp + 0x08u, 3u);
    /* Image 0..2 descriptors (32B stride at +0x0C: frame_id@+0x04, data_len@+0x0C, data_offset@+0x10 u64) */
    wr32le(scan_rsp + 0x0Cu + 0u * 32u + 0x00u, 0x11u);
    wr32le(scan_rsp + 0x0Cu + 0u * 32u + 0x04u, 100u);
    wr32le(scan_rsp + 0x0Cu + 0u * 32u + 0x0Cu, 1024u);
    wr64le(scan_rsp + 0x0Cu + 0u * 32u + 0x10u, 0x264ULL);

    wr32le(scan_rsp + 0x0Cu + 1u * 32u + 0x04u, 101u);
    wr32le(scan_rsp + 0x0Cu + 1u * 32u + 0x0Cu, 26896u);
    wr64le(scan_rsp + 0x0Cu + 1u * 32u + 0x10u, 0x1000ULL);

    wr32le(scan_rsp + 0x0Cu + 2u * 32u + 0x04u, 102u);
    wr32le(scan_rsp + 0x0Cu + 2u * 32u + 0x0Cu, 0x20000u);
    wr64le(scan_rsp + 0x0Cu + 2u * 32u + 0x10u, 0x20000ULL);
    scan_rsp[0x14Cu + 28u * 9u + 27u] = 0x9Au;

    FP_QFP_SCAN_V1_RSP scan_out;
    assert(FpProtoParseScanV1(scan_rsp, FP_QFP_SCAN_V1_HDR_SIZE - 1u, &scan_out) == FP_PROTO_ERR_SIZE);
    assert(FpProtoParseScanV1(scan_rsp, FP_QFP_SCAN_V1_RSP_SIZE, &scan_out) == FP_PROTO_OK);
    assert(scan_out.image_count == 3u);
    assert(scan_out.images[0].meta0 == 0x11u && scan_out.images[0].frame_id == 100u);
    assert(scan_out.images[0].data_offset == 0x264ULL && scan_out.images[0].data_len == 1024u);
    assert(scan_out.images[1].frame_id == 101u && scan_out.images[1].data_offset == 0x1000ULL);
    assert(scan_out.images[2].data_offset == 0x20000ULL && scan_out.images[2].data_len == 0x20000u);
    assert(scan_out.scan_touch_s[9][27] == 0x9Au);

    /* Adversarial: image_count > 10 */
    wr32le(scan_rsp + 0x08u, 11u);
    assert(FpProtoParseScanV1(scan_rsp, FP_QFP_SCAN_V1_RSP_SIZE, &scan_out) == FP_PROTO_ERR_RANGE);

    /* Adversarial: data_offset < 0x264 */
    wr32le(scan_rsp + 0x08u, 1u);
    wr64le(scan_rsp + 0x0Cu + 0x10u, 0x263ULL);
    assert(FpProtoParseScanV1(scan_rsp, FP_QFP_SCAN_V1_RSP_SIZE, &scan_out) == FP_PROTO_ERR_RANGE);

    /* Adversarial: uint64_t overflow (0xFFFFFFFFFFFFFF00 + 0x200) */
    wr64le(scan_rsp + 0x0Cu + 0x10u, 0xFFFFFFFFFFFFFF00ULL);
    wr32le(scan_rsp + 0x0Cu + 0x0Cu, 0x00000200u);
    assert(FpProtoParseScanV1(scan_rsp, FP_QFP_SCAN_V1_RSP_SIZE, &scan_out) == FP_PROTO_ERR_OVERFLOW);

    /* Adversarial: data_offset + data_len == rsp_len + 1 */
    wr64le(scan_rsp + 0x0Cu + 0x10u, 0x264ULL);
    wr32le(scan_rsp + 0x0Cu + 0x0Cu, FP_QFP_SCAN_V1_RSP_SIZE - 0x263u);
    assert(FpProtoParseScanV1(scan_rsp, FP_QFP_SCAN_V1_RSP_SIZE, &scan_out) == FP_PROTO_ERR_OVERFLOW);
    free(scan_rsp);

    /* 9. airImageCaptureV2 (318) exact byte-for-byte live Android trace vector */
    static const uint8_t kLiveTraceFlags0[24] = {
        0x3e, 0x01, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x23, 0x65, 0x4f, 0x00, 0x00, 0x00, 0x00, 0x00
    };
    static const uint8_t kLiveTraceFlags10[24] = {
        0x3e, 0x01, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00,
        0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x23, 0x65, 0x4f, 0x00, 0x00, 0x00, 0x00, 0x00
    };
    uint8_t air_req[FP_QFP_AIR_CAPTURE_REQ_SIZE];
    assert(FpProtoBuildAirImageCapture(air_req, sizeof(air_req), 0u, 0x004F6523ULL) == FP_PROTO_OK);
    assert(memcmp(air_req, kLiveTraceFlags0, sizeof(air_req)) == 0);
    assert(FpProtoBuildAirImageCapture(air_req, sizeof(air_req), 0x10u, 0x004F6523ULL) == FP_PROTO_OK);
    assert(memcmp(air_req, kLiveTraceFlags10, sizeof(air_req)) == 0);

    uint8_t air_rsp[FP_QFP_AIR_CAPTURE_RSP_SIZE];
    memset(air_rsp, 0, sizeof(air_rsp));
    wr32le(air_rsp + 0x04u, 2u);
    air_rsp[0x08u + 259u] = 0xFEu;
    FP_QFP_AIR_CAPTURE_RSP air_out;
    assert(FpProtoParseAirImageCapture(air_rsp, sizeof(air_rsp) - 1u, &air_out) == FP_PROTO_ERR_SIZE);
    assert(FpProtoParseAirImageCapture(air_rsp, sizeof(air_rsp), &air_out) == FP_PROTO_OK);
    assert(air_out.supported_ver == 2u && air_out.payload[259] == 0xFEu);

    /* 10. updateTovfs / updateFromvfs (313) exact 0x158 header + bounds checks */
    FP_QFP_VFS_META meta;
    memset(&meta, 0, sizeof(meta));
    meta.file_id = 7u;
    meta.file_id_dup = 7u;
    meta.total_size = 8192u;
    meta.vfs_mode = 1u;
    meta.vfs_state = 1u;
    memcpy(meta.file_name, "vfs_calib.dat", 14u);
    memcpy(meta.file_path, "/mnt/vendor/persist/fingerprint/vfs_calib.dat", 46u);
    meta.file_size = 8192u;
    meta.offset = 4096u;
    meta.buffer_size = 4096u;
    meta.tail_flag = 1ULL;

    uint8_t vfs_buf[FP_QFP_VFS_HDR_SIZE + 4096u];
    memset(vfs_buf, 0, sizeof(vfs_buf));
    assert(FpProtoBuildVfsHeader(vfs_buf, sizeof(vfs_buf), &meta) == FP_PROTO_OK);
    assert(rd32le(vfs_buf + 0x00u) == 313u);
    assert(rd32le(vfs_buf + 0x04u) == 7u);
    assert(rd32le(vfs_buf + 0x08u) == 7u);
    assert(rd32le(vfs_buf + 0x0Cu) == 8192u);
    assert(rd32le(vfs_buf + 0x10u) == 1u);
    assert(rd32le(vfs_buf + 0x14u) == 1u);
    assert(strcmp((const char *)(vfs_buf + 0x20u), "vfs_calib.dat") == 0);
    assert(strcmp((const char *)(vfs_buf + 0x40u), "/mnt/vendor/persist/fingerprint/vfs_calib.dat") == 0);
    assert(rd32le(vfs_buf + 0x140u) == 8192u);
    assert(rd32le(vfs_buf + 0x148u) == 4096u);
    assert(rd32le(vfs_buf + 0x14Cu) == 4096u);
    assert(rd64le(vfs_buf + 0x150u) == 1ULL);

    /* Simulate response status=0 at +0x00 */
    wr32le(vfs_buf + 0x00u, 0u);
    FP_QFP_VFS_META meta_out;
    assert(FpProtoValidateVfsRsp(vfs_buf, FP_QFP_VFS_HDR_SIZE + 4096u, &meta_out) == FP_PROTO_OK);
    assert(meta_out.status == 0 && meta_out.file_id == 7u && meta_out.file_size == 8192u &&
           meta_out.offset == 4096u && meta_out.buffer_size == 4096u && meta_out.tail_flag == 1ULL);
    assert(FpProtoValidateVfsRsp(vfs_buf, FP_QFP_VFS_HDR_SIZE + 4095u, &meta_out) == FP_PROTO_ERR_SIZE);

    /* Adversarial VFS checks */
    FP_QFP_VFS_META bad = meta;
    bad.file_size = FP_QFP_VFS_MAX_FILE_SIZE + 1u;
    assert(FpProtoBuildVfsHeader(vfs_buf, sizeof(vfs_buf), &bad) == FP_PROTO_ERR_RANGE);

    bad = meta;
    bad.offset = 5000u;
    bad.buffer_size = 4000u; /* 5000 + 4000 > 8192 */
    assert(FpProtoBuildVfsHeader(vfs_buf, sizeof(vfs_buf), &bad) == FP_PROTO_ERR_OVERFLOW);

    /* Request side permits tail_flag == 0ULL (updateFromvfs read request), while Rsp requires non-zero */
    FP_QFP_VFS_META req_zero_tail = meta;
    req_zero_tail.tail_flag = 0ULL;
    assert(FpProtoBuildVfsHeader(vfs_buf, sizeof(vfs_buf), &req_zero_tail) == FP_PROTO_OK);
    assert(rd64le(vfs_buf + 0x150u) == 0ULL);

    bad = meta;
    bad.file_size = 16384u;
    bad.offset = 0u;
    bad.buffer_size = FP_QFP_VFS_STAGE2_CHUNK_MAX + 1u;
    assert(FpProtoBuildVfsHeader(vfs_buf, sizeof(vfs_buf), &bad) == FP_PROTO_ERR_RANGE);

    /* ValidateVfsRsp bounds rejections */
    wr64le(vfs_buf + 0x150u, 0ULL); /* tail_flag = 0 */
    assert(FpProtoValidateVfsRsp(vfs_buf, sizeof(vfs_buf), &meta_out) == FP_PROTO_ERR_FORMAT);
    wr64le(vfs_buf + 0x150u, 1ULL);
    wr32le(vfs_buf + 0x14Cu, 4097u); /* chunk > 4096 */
    assert(FpProtoValidateVfsRsp(vfs_buf, sizeof(vfs_buf), &meta_out) == FP_PROTO_ERR_RANGE);
    wr32le(vfs_buf + 0x14Cu, 100u);
    wr32le(vfs_buf + 0x140u, FP_QFP_VFS_MAX_FILE_SIZE + 1u);
    assert(FpProtoValidateVfsRsp(vfs_buf, sizeof(vfs_buf), &meta_out) == FP_PROTO_ERR_RANGE);
    wr32le(vfs_buf + 0x140u, 1000u);
    wr32le(vfs_buf + 0x148u, 950u); /* 950 + 100 > 1000 */
    assert(FpProtoValidateVfsRsp(vfs_buf, sizeof(vfs_buf), &meta_out) == FP_PROTO_ERR_OVERFLOW);
}

static void test_wbdi_codecs(void) {
    /* 1. Exact ARM64 Windows 11 struct sizes */
    assert(sizeof(FP_WBDI_SENSOR_ATTRIBUTES) == 1580u);
    assert(sizeof(FP_WBDI_CAPTURE_PARAMETERS) == 32u);
    assert(sizeof(FP_WBDI_CAPTURE_DATA) == 24u);
    assert(sizeof(FP_WBDI_BIR) == 32u);
    assert(sizeof(FP_WBDI_BIR_HEADER) == 48u);
    assert(sizeof(FP_WBDI_BDB_ANSI_381_HEADER) == 40u);
    assert(sizeof(FP_WBDI_BDB_ANSI_381_RECORD) == 16u);

    /* 2. IOCTL_BIOMETRIC_GET_ATTRIBUTES + two-step PayloadSize probing */
    FP_WBDI_SENSOR_ATTRIBUTES attr;
    FpWbdiBuildAttributes(&attr, "1420301000002A4BD0B497", 15u, 3u, 0u);
    assert(attr.PayloadSize == 1580u);
    assert(attr.WinBioHresult == FP_WINBIO_S_OK);
    assert(attr.SensorType == FP_WINBIO_TYPE_FINGERPRINT);
    assert(attr.SensorSubType == FP_WINBIO_SUBTYPE_TOUCH);
    assert(attr.Capabilities == FP_WINBIO_CAPABILITY_SENSOR);
    assert(attr.SupportedFormatEntries >= 1u);
    assert(attr.SupportedFormat[0].Owner == 0x001Bu);
    assert(attr.SupportedFormat[0].Type == 0x0401u);
    assert(attr.FirmwareVersion.MajorVersion == 15u && attr.FirmwareVersion.MinorVersion == 3u);
    assert(attr.ManufacturerName[0] == (uint16_t)'Q');
    assert(attr.ModelName[0] == (uint16_t)'Q');
    assert(attr.SerialNumber[0] == (uint16_t)'1');
    assert(attr.SerialNumber[21] == (uint16_t)'7');
    assert(attr.SerialNumber[22] == 0u);

    uint8_t probe_buf[2048];
    size_t written = 999u;
    assert(FpWbdiPackOutput(probe_buf, 0u, &attr, sizeof(attr), &written) == FP_WBDI_ERR_BUFFER_TOO_SMALL);
    assert(written == 0u);
    assert(FpWbdiPackOutput(probe_buf, 3u, &attr, sizeof(attr), &written) == FP_WBDI_ERR_BUFFER_TOO_SMALL);
    assert(written == 0u);
    assert(FpWbdiPackOutput(probe_buf, 4u, &attr, sizeof(attr), &written) == FP_WBDI_PROBE_SIZE);
    assert(written == 4u);
    assert(rd32le(probe_buf) == sizeof(attr));
    assert(FpWbdiPackOutput(probe_buf, sizeof(attr) - 1u, &attr, sizeof(attr), &written) == FP_WBDI_PROBE_SIZE);
    assert(written == 4u);
    assert(rd32le(probe_buf) == sizeof(attr));
    assert(FpWbdiPackOutput(probe_buf, sizeof(probe_buf), &attr, sizeof(attr), &written) == FP_WBDI_OK);
    assert(written == sizeof(attr));
    assert(memcmp(probe_buf, &attr, sizeof(attr)) == 0);

    /* 3. Blank / Calibration / Diagnostics helpers */
    FP_WBDI_BLANK_PAYLOAD blank;
    FpWbdiBuildBlank(&blank, FP_WINBIO_S_OK);
    assert(blank.PayloadSize == 8u && blank.WinBioHresult == FP_WINBIO_S_OK);
    FP_WBDI_CALIBRATION_INFO cal;
    FpWbdiBuildCalibration(&cal, FP_WINBIO_S_OK);
    assert(cal.PayloadSize == 16u && cal.CalibrationData.Size == 0u);
    FP_WBDI_DIAGNOSTICS diag;
    FpWbdiBuildDiagnostics(&diag, FP_WINBIO_S_OK, FP_WINBIO_SENSOR_READY);
    assert(diag.PayloadSize == 20u && diag.SensorStatus == FP_WINBIO_SENSOR_READY);

    /* 4. WINBIO_CAPTURE_PARAMETERS validation */
    FP_WBDI_CAPTURE_PARAMETERS cp;
    memset(&cp, 0, sizeof(cp));
    cp.PayloadSize = sizeof(cp);
    cp.Purpose = FP_WINBIO_PURPOSE_IDENTIFY;
    cp.Flags = FP_WINBIO_DATA_FLAG_RAW;
    cp.Format.Owner = FP_WINBIO_ANSI_381_OWNER;
    cp.Format.Type = FP_WINBIO_ANSI_381_TYPE;

    int32_t hr = -1;
    assert(FpWbdiValidateCaptureParams(&cp, sizeof(cp), &hr) == FP_WBDI_OK && hr == FP_WINBIO_S_OK);
    assert(FpWbdiValidateCaptureParams(&cp, sizeof(cp) - 1u, &hr) == FP_WBDI_ERR_BAD_PARAMS);

    cp.Purpose = 0u;
    assert(FpWbdiValidateCaptureParams(&cp, sizeof(cp), &hr) == FP_WBDI_ERR_BAD_PARAMS);
    assert(hr == FP_WINBIO_E_UNSUPPORTED_PURPOSE);

    cp.Purpose = FP_WINBIO_PURPOSE_VERIFY;
    cp.Flags = 0u;
    assert(FpWbdiValidateCaptureParams(&cp, sizeof(cp), &hr) == FP_WBDI_ERR_BAD_PARAMS);
    assert(hr == FP_WINBIO_E_UNSUPPORTED_DATA_TYPE);

    cp.Flags = FP_WINBIO_DATA_FLAG_PROCESSED;
    cp.Format.Owner = 0x1234u;
    assert(FpWbdiValidateCaptureParams(&cp, sizeof(cp), &hr) == FP_WBDI_ERR_BAD_PARAMS);
    assert(hr == FP_WINBIO_E_UNSUPPORTED_DATA_FORMAT);

    cp.Format.Owner = FP_WINBIO_VENDOR_OWNER;
    cp.Format.Type = FP_WINBIO_VENDOR_TYPE_QFS4008;
    assert(FpWbdiValidateCaptureParams(&cp, sizeof(cp), &hr) == FP_WBDI_OK && hr == FP_WINBIO_S_OK);

    /* 5. VendorDataBlock BIR builder (8-byte alignment + short-buffer / overflow) */
    const uint8_t vendor_payload[13] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13 };
    size_t vendor_total = 0u;
    assert(FpWbdiBuildCaptureVendorBir(
               NULL, 0u, FP_WINBIO_S_OK, FP_WINBIO_SENSOR_ACCEPT, 0u,
               FP_WINBIO_PURPOSE_IDENTIFY, FP_WINBIO_DATA_FLAG_PROCESSED, 95,
               vendor_payload, sizeof(vendor_payload), &vendor_total) == FP_WBDI_OK);
    /* 20 (CD hdr) + 32 (BIR) + 48 (BIR_HDR) + align8(13)=16 = 116 */
    assert(vendor_total == 116u);

    uint8_t vendor_out[256];
    assert(FpWbdiBuildCaptureVendorBir(
               vendor_out, vendor_total - 1u, FP_WINBIO_S_OK, FP_WINBIO_SENSOR_ACCEPT, 0u,
               FP_WINBIO_PURPOSE_IDENTIFY, FP_WINBIO_DATA_FLAG_PROCESSED, 95,
               vendor_payload, sizeof(vendor_payload), &vendor_total) == FP_WBDI_ERR_BUFFER_TOO_SMALL);
    assert(FpWbdiBuildCaptureVendorBir(
               vendor_out, sizeof(vendor_out), FP_WINBIO_S_OK, FP_WINBIO_SENSOR_ACCEPT, 0u,
               FP_WINBIO_PURPOSE_IDENTIFY, FP_WINBIO_DATA_FLAG_PROCESSED, 95,
               vendor_payload, 2u * 1024u * 1024u, &vendor_total) == FP_WBDI_ERR_OVERFLOW);

    assert(FpWbdiBuildCaptureVendorBir(
               vendor_out, sizeof(vendor_out), FP_WINBIO_S_OK, FP_WINBIO_SENSOR_ACCEPT, 0u,
               FP_WINBIO_PURPOSE_IDENTIFY, FP_WINBIO_DATA_FLAG_PROCESSED, 95,
               vendor_payload, sizeof(vendor_payload), &vendor_total) == FP_WBDI_OK);
    FP_WBDI_CAPTURE_DATA cd;
    memcpy(&cd, vendor_out, sizeof(cd));
    assert(cd.PayloadSize == (uint32_t)vendor_total);
    assert((cd.CaptureData.Size % FP_WINBIO_BIR_ALIGN) == 0u);
    FP_WBDI_BIR bir;
    memcpy(&bir, vendor_out + 20u, sizeof(bir));
    assert(bir.HeaderBlock.Offset == 32u && bir.HeaderBlock.Size == 48u);
    assert(bir.VendorDataBlock.Offset == 80u && bir.VendorDataBlock.Size == 13u);
    assert(memcmp(vendor_out + 20u + 80u, vendor_payload, sizeof(vendor_payload)) == 0);

    /* Misaligned output buffers (out + 1 and out + 3) must remain UBSan-clean */
    uint8_t vendor_unaligned[256];
    assert(FpWbdiBuildCaptureVendorBir(
               vendor_unaligned + 1u, sizeof(vendor_unaligned) - 1u, FP_WINBIO_S_OK,
               FP_WINBIO_SENSOR_ACCEPT, 0u, FP_WINBIO_PURPOSE_IDENTIFY,
               FP_WINBIO_DATA_FLAG_PROCESSED, 95, vendor_payload, sizeof(vendor_payload),
               &vendor_total) == FP_WBDI_OK);
    assert(memcmp(vendor_unaligned + 1u, vendor_out, vendor_total) == 0);
    assert(FpWbdiBuildCaptureVendorBir(
               vendor_unaligned + 3u, sizeof(vendor_unaligned) - 3u, FP_WINBIO_S_OK,
               FP_WINBIO_SENSOR_ACCEPT, 0u, FP_WINBIO_PURPOSE_IDENTIFY,
               FP_WINBIO_DATA_FLAG_PROCESSED, 95, vendor_payload, sizeof(vendor_payload),
               &vendor_total) == FP_WBDI_OK);
    assert(memcmp(vendor_unaligned + 3u, vendor_out, vendor_total) == 0);

    /* 6. ANSI-381 StandardDataBlock BIR builder */
    uint8_t pixels[164u * 164u];
    for (size_t i = 0; i < sizeof(pixels); i++) {
        pixels[i] = (uint8_t)(i & 0xFFu);
    }
    size_t ansi_total = 0u;
    assert(FpWbdiBuildCaptureAnsi381Bir(
               NULL, 0u, FP_WINBIO_S_OK, FP_WINBIO_SENSOR_ACCEPT, 0u,
               FP_WINBIO_PURPOSE_IDENTIFY, FP_WINBIO_DATA_FLAG_RAW, 90,
               0u, 164u, 500u, pixels, sizeof(pixels), &ansi_total) == FP_WBDI_ERR_BAD_PARAMS);
    assert(FpWbdiBuildCaptureAnsi381Bir(
               NULL, 0u, FP_WINBIO_S_OK, FP_WINBIO_SENSOR_ACCEPT, 0u,
               FP_WINBIO_PURPOSE_IDENTIFY, FP_WINBIO_DATA_FLAG_RAW, 90,
               164u, 164u, 500u, pixels, sizeof(pixels) - 1u, &ansi_total) == FP_WBDI_ERR_OVERFLOW);
    assert(FpWbdiBuildCaptureAnsi381Bir(
               NULL, 0u, FP_WINBIO_S_OK, FP_WINBIO_SENSOR_ACCEPT, 0u,
               FP_WINBIO_PURPOSE_IDENTIFY, FP_WINBIO_DATA_FLAG_RAW, 90,
               164u, 164u, 500u, pixels, sizeof(pixels), &ansi_total) == FP_WBDI_OK);

    uint8_t *ansi_out = (uint8_t *)malloc(ansi_total + 4u);
    assert(ansi_out != NULL);
    assert(FpWbdiBuildCaptureAnsi381Bir(
               ansi_out, ansi_total - 1u, FP_WINBIO_S_OK, FP_WINBIO_SENSOR_ACCEPT, 0u,
               FP_WINBIO_PURPOSE_IDENTIFY, FP_WINBIO_DATA_FLAG_RAW, 90,
               164u, 164u, 500u, pixels, sizeof(pixels), &ansi_total) == FP_WBDI_ERR_BUFFER_TOO_SMALL);
    assert(FpWbdiBuildCaptureAnsi381Bir(
               ansi_out + 1u, ansi_total, FP_WINBIO_S_OK, FP_WINBIO_SENSOR_ACCEPT, 0u,
               FP_WINBIO_PURPOSE_IDENTIFY, FP_WINBIO_DATA_FLAG_RAW, 90,
               164u, 164u, 500u, pixels, sizeof(pixels), &ansi_total) == FP_WBDI_OK);
    assert(FpWbdiBuildCaptureAnsi381Bir(
               ansi_out + 3u, ansi_total, FP_WINBIO_S_OK, FP_WINBIO_SENSOR_ACCEPT, 0u,
               FP_WINBIO_PURPOSE_IDENTIFY, FP_WINBIO_DATA_FLAG_RAW, 90,
               164u, 164u, 500u, pixels, sizeof(pixels), &ansi_total) == FP_WBDI_OK);
    assert(FpWbdiBuildCaptureAnsi381Bir(
               ansi_out, ansi_total, FP_WINBIO_S_OK, FP_WINBIO_SENSOR_ACCEPT, 0u,
               FP_WINBIO_PURPOSE_IDENTIFY, FP_WINBIO_DATA_FLAG_RAW, 90,
               164u, 164u, 500u, pixels, sizeof(pixels), &ansi_total) == FP_WBDI_OK);

    memcpy(&cd, ansi_out, sizeof(cd));
    assert(cd.PayloadSize == (uint32_t)ansi_total);
    assert((cd.CaptureData.Size % FP_WINBIO_BIR_ALIGN) == 0u);
    memcpy(&bir, ansi_out + 20u, sizeof(bir));
    assert(bir.StandardDataBlock.Offset == 80u);
    assert(bir.StandardDataBlock.Size == 40u + 16u + sizeof(pixels));
    FP_WBDI_BDB_ANSI_381_HEADER ah;
    memcpy(&ah, ansi_out + 20u + 80u, sizeof(ah));
    assert(ah.FormatIdentifier == 0x46495200u);
    assert(ah.HorizontalScanResolution == 500u && ah.PixelDepth == 8u);
    assert(memcmp(ansi_out + 20u + 80u + 56u, pixels, sizeof(pixels)) == 0);
    free(ansi_out);
}

static void test_fp_state(void) {
    FP_STATE_MACHINE sm;
    FpStateInit(&sm);
    assert(sm.power == FP_PWR_OFF);
    assert(sm.qtee == FP_QTEE_UNINIT);
    assert(sm.capture == FP_CAP_IDLE);

    /* Power FSM */
    FpStateSetPower(&sm, FP_PWR_ON);
    assert(sm.power == FP_PWR_ON);
    FpStateSetQtee(&sm, FP_QTEE_FRAMEWORK_OPEN);
    assert(sm.qtee == FP_QTEE_FRAMEWORK_OPEN);

    /* Normal capture lifecycle: Idle -> Armed -> InProgress -> Completed */
    uint64_t cid1 = 0ULL;
    uint64_t cid2 = 0ULL;
    assert(FpStateStartCapture(&sm, &cid1) == FP_STATE_OK && cid1 != 0ULL);
    assert(sm.capture == FP_CAP_ARMED);
    assert(FpStateStartCapture(&sm, &cid2) == FP_STATE_ERR_BUSY);
    assert(FpStateBeginProcessing(&sm, cid1) == FP_STATE_OK);
    assert(sm.capture == FP_CAP_IN_PROGRESS);
    assert(FpStateCompleteCapture(&sm, cid1) == FP_STATE_OK);
    assert(sm.capture == FP_CAP_COMPLETED && sm.active_capture_id == 0ULL);
    assert(FpStateCompleteCapture(&sm, cid1) == FP_STATE_ERR_NOT_READY);

    /* Cancellation prevents double-completion */
    assert(FpStateStartCapture(&sm, &cid2) == FP_STATE_OK && cid2 != cid1);
    assert(FpStateCancelCapture(&sm, cid2 + 1ULL) == FP_STATE_ERR_INVALID);
    assert(FpStateCancelCapture(&sm, cid2) == FP_STATE_OK);
    assert(sm.capture == FP_CAP_CANCELED && sm.active_capture_id == 0ULL);
    assert(FpStateBeginProcessing(&sm, cid2) == FP_STATE_ERR_CANCELED);
    assert(FpStateCompleteCapture(&sm, cid2) == FP_STATE_ERR_CANCELED);
    assert(FpStateCancelCapture(&sm, cid2) == FP_STATE_ERR_EMPTY);

    /* D0Exit / PowerOff during active capture aborts it cleanly */
    uint64_t cid3 = 0ULL;
    assert(FpStateStartCapture(&sm, &cid3) == FP_STATE_OK);
    assert(FpStateBeginProcessing(&sm, cid3) == FP_STATE_OK);
    FpStateSetPower(&sm, FP_PWR_OFF);
    assert(sm.capture == FP_CAP_ABORTED && sm.active_capture_id == 0ULL);
    assert(FpStateCompleteCapture(&sm, cid3) == FP_STATE_ERR_CANCELED);

    /* Fault rejects StartCapture */
    FpStateSetPower(&sm, FP_PWR_FAULT);
    assert(FpStateStartCapture(&sm, &cid3) == FP_STATE_ERR_NOT_READY);
    FpStateSetPower(&sm, FP_PWR_ON);

    /* Reset transitions completed/canceled to IDLE and active to ABORTED */
    FpStateReset(&sm);
    assert(sm.capture == FP_CAP_IDLE);
    assert(FpStateStartCapture(&sm, &cid3) == FP_STATE_OK);
    FpStateReset(&sm);
    assert(sm.capture == FP_CAP_ABORTED);

    /* 16-entry finger event ring wrap-around & drain */
    for (uint32_t i = 1u; i <= 20u; i++) {
        assert(FpStatePushFinger(&sm, i % 3u, 500u + i, 1950u + i, i) == FP_STATE_OK);
    }
    assert(sm.q_count == FP_FINGER_QUEUE_CAP);

    FP_FINGER_EVENT ev;
    for (uint32_t expected_id = 5u; expected_id <= 20u; expected_id++) {
        assert(FpStatePopFinger(&sm, &ev) == FP_STATE_OK);
        assert(ev.id == expected_id);
        assert(ev.x == 500u + expected_id);
        assert(ev.y == 1950u + expected_id);
        assert(ev.seq == (uint64_t)expected_id);
    }
    assert(FpStatePopFinger(&sm, &ev) == FP_STATE_ERR_EMPTY);

    /* ABI CTL code sanity */
    assert(DADA_FP_DIAG_SNAPSHOT_IOCTL == 0x00222000u);
    assert(DADA_FP_DIAG_SHM_WRITE_IOCTL == 0x00222034u);
}

static void test_km_gk_cbor_and_auth_codecs(void) {
    /* 1. QFP auth & management codecs (309, 327, 336, 338, 342) */
    uint8_t pre_req[FP_QFP_PRE_ENROLL_REQ_SIZE];
    assert(FpProtoBuildPreEnroll(pre_req, sizeof(pre_req)) == FP_PROTO_OK);
    assert(rd32le(pre_req + 0u) == FP_QFP_CMD_PRE_ENROLL && rd32le(pre_req + 4u) == 1u);

    uint8_t gen_req[FP_QFP_GEN_CHALLENGE_REQ_SIZE];
    assert(FpProtoBuildGenerateChallenge(gen_req, sizeof(gen_req), 0x11223344ULL) == FP_PROTO_OK);
    assert(rd32le(gen_req + 0u) == FP_QFP_CMD_GENERATE_CHALLENGE && rd32le(gen_req + 4u) == 2u);
    assert(rd64le(gen_req + 8u) == 0x11223344ULL);

    uint8_t ch_rsp[FP_QFP_PRE_ENROLL_RSP_SIZE];
    memset(ch_rsp, 0, sizeof(ch_rsp));
    wr32le(ch_rsp + 0u, 0u);
    wr32le(ch_rsp + 4u, 2u);
    wr64le(ch_rsp + 8u, 0xCAFEBABE12345678ULL);
    int32_t st = -1;
    uint32_t ver = 0u;
    uint64_t ch = 0ULL;
    assert(FpProtoParseChallengeRsp(ch_rsp, sizeof(ch_rsp), &st, &ver, &ch) == FP_PROTO_OK);
    assert(st == 0 && ver == 2u && ch == 0xCAFEBABE12345678ULL);

    uint8_t hat[80];
    for (size_t i = 0; i < sizeof(hat); i++) hat[i] = (uint8_t)(i + 1u);
    uint8_t ve_req[FP_QFP_VERIFY_ENROLL_REQ_SIZE];
    assert(FpProtoBuildVerifyEnroll(ve_req, sizeof(ve_req), hat, 0x99ULL) == FP_PROTO_OK);
    assert(rd32le(ve_req + 0u) == FP_QFP_CMD_VERIFY_ENROLL && rd32le(ve_req + 4u) == 2u);
    assert(memcmp(ve_req + 8u, hat, 80u) == 0 && rd64le(ve_req + 0x58u) == 0x99ULL);

    uint8_t key[152];
    memset(key, 0xA5, sizeof(key));
    uint8_t ek_req[FP_QFP_SET_ENCAP_KEY_REQ_SIZE];
    assert(FpProtoBuildSetEncapsulatedKey(ek_req, sizeof(ek_req), key, sizeof(key), 0x77ULL) == FP_PROTO_OK);
    assert(rd32le(ek_req + 0u) == FP_QFP_CMD_SET_ENCAP_KEY && rd32le(ek_req + 8u) == 152u);
    assert(memcmp(ek_req + 12u, key, sizeof(key)) == 0 && rd64le(ek_req + 0x410u) == 0x77ULL);

    uint8_t del_req[FP_QFP_DELETE_FINGER_REQ_SIZE];
    assert(FpProtoBuildDeleteFinger(del_req, sizeof(del_req), "0", "96206716", 0x55ULL) == FP_PROTO_OK);
    assert(rd32le(del_req + 0u) == FP_QFP_CMD_DELETE_FINGER && strcmp((const char *)(del_req + 0x08u), "0") == 0);
    assert(strcmp((const char *)(del_req + 0x2Du), "96206716") == 0 && rd64le(del_req + 0x40u) == 0x55ULL);

    /* 2. KeyMint 3.0 CBOR codecs (0x220e, 0x220f) */
    uint8_t km_req[256];
    size_t km_len = 0u;
    assert(FpKmBuildGetHmacParams(km_req, sizeof(km_req), &km_len) == FP_PROTO_OK);
    assert(km_len == 4u && rd32le(km_req) == FP_KM_CMD_GET_HMAC_PARAMS);

    /* Build synthetic 0x220e response: [i32 st=0][u32 cbor_len][map(2){0x29: bstr(32), 0x2a: bstr(32)}] */
    uint8_t km_rsp[128];
    memset(km_rsp, 0, sizeof(km_rsp));
    uint8_t *p = km_rsp + 8u;
    *p++ = 0xA2u; /* map(2) */
    *p++ = 0x18u; *p++ = 0x29u; *p++ = 0x58u; *p++ = 32u;
    for (int i = 0; i < 32; i++) *p++ = (uint8_t)(0x10 + i);
    *p++ = 0x18u; *p++ = 0x2Au; *p++ = 0x58u; *p++ = 32u;
    for (int i = 0; i < 32; i++) *p++ = (uint8_t)(0x50 + i);
    uint32_t cbor_len = (uint32_t)(p - (km_rsp + 8u));
    wr32le(km_rsp + 0u, 0u);
    wr32le(km_rsp + 4u, cbor_len);

    int32_t km_st = -1;
    uint8_t seed[32], nonce[32];
    assert(FpKmParseGetHmacParams(km_rsp, 8u + cbor_len, &km_st, seed, nonce) == FP_PROTO_OK);
    assert(km_st == 0 && seed[0] == 0x10u && seed[31] == 0x2Fu && nonce[0] == 0x50u && nonce[31] == 0x6Fu);

    assert(FpKmBuildComputeSharedHmac(km_req, sizeof(km_req), seed, nonce, &km_len) == FP_PROTO_OK);
    assert(km_len > 76u && rd32le(km_req) == FP_KM_CMD_COMPUTE_SHARED_HMAC);

    /* 3. Gatekeeper CBOR codecs (0x21001, 0x21002) */
    const uint8_t pw[] = "DadaWoA-Test";
    assert(FpKmBuildGkEnroll(km_req, sizeof(km_req), 0x57494E00u, pw, sizeof(pw) - 1u, &km_len) == FP_PROTO_OK);
    assert(rd32le(km_req) == FP_GK_CMD_ENROLL && km_len > 20u);

    uint8_t gk_rsp[128];
    memset(gk_rsp, 0, sizeof(gk_rsp));
    p = gk_rsp + 8u;
    *p++ = 0xA1u; *p++ = 0x06u; *p++ = 0x44u; *p++ = 0xDEu; *p++ = 0xADu; *p++ = 0xBEu; *p++ = 0xEFu;
    wr32le(gk_rsp + 0u, 0u);
    wr32le(gk_rsp + 4u, (uint32_t)(p - (gk_rsp + 8u)));
    uint8_t hbuf[32];
    size_t hlen = 0u;
    int32_t gk_st = -1;
    assert(FpKmParseGkEnroll(gk_rsp, (size_t)(p - gk_rsp), &gk_st, hbuf, sizeof(hbuf), &hlen) == FP_PROTO_OK);
    assert(gk_st == 0 && hlen == 4u && hbuf[0] == 0xDEu && hbuf[3] == 0xEFu);

    assert(FpKmBuildGkVerify(km_req, sizeof(km_req), 0x57494E00u, 0x123456789ABCDEF0ULL,
                             hbuf, hlen, pw, sizeof(pw) - 1u, &km_len) == FP_PROTO_OK);
    assert(rd32le(km_req) == FP_GK_CMD_VERIFY && km_len > 32u);
}

int main(void) {
    test_split_elf();
    test_qfp_codecs();
    test_km_gk_cbor_and_auth_codecs();
    test_wbdi_codecs();
    test_fp_state();
    printf("dada_fp host tests passed (split-ELF, Qfp codecs, KM/GK CBOR, WBDI, state machine)\n");
    return 0;
}

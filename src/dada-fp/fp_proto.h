/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * OS-independent C17 Qfp wire codecs & split-ELF reassembler for Xiaomi 15
 * (dada, SM8750-AB, Qualcomm QFS4008 / fpapp).
 */
#ifndef DADA_FP_PROTO_H
#define DADA_FP_PROTO_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FP_PROTO_OK                     0
#define FP_PROTO_ERR_INVALID            -1
#define FP_PROTO_ERR_OVERFLOW           -2
#define FP_PROTO_ERR_RANGE              -3
#define FP_PROTO_ERR_FORMAT             -4
#define FP_PROTO_ERR_SIZE               -5

#define FP_QFS4008_CHIP_ID              0x02400100ULL

/* Qfp command IDs */
#define FP_QFP_CMD_IDENTIFY_CAPTURE     300u
#define FP_QFP_CMD_ENROLL_BEGIN         301u
#define FP_QFP_CMD_GET_SENSOR_PROPS     308u
#define FP_QFP_CMD_GENERATE_CHALLENGE   309u
#define FP_QFP_CMD_VFS                  313u
#define FP_QFP_CMD_AIR_IMAGE_CAPTURE    318u
#define FP_QFP_CMD_ENROLL_CAPTURE       322u
#define FP_QFP_CMD_ENROLL_COMMIT        323u
#define FP_QFP_CMD_ENROLL_CANCEL        324u
#define FP_QFP_CMD_DELETE_FINGER        327u
#define FP_QFP_CMD_CALIB_MFG_GET        335u
#define FP_QFP_CMD_PRE_ENROLL           336u
#define FP_QFP_CMD_VERIFY_ENROLL        338u
#define FP_QFP_CMD_POST_ENROLL          339u
#define FP_QFP_CMD_SET_STORAGE_PATH     340u
#define FP_QFP_CMD_SET_ENCAP_KEY        342u
#define FP_QFP_CMD_RETRIEVE_IPC         348u
#define FP_QFP_CMD_OPEN_FRAMEWORK       379u
#define FP_QFP_CMD_SCAN_V1              1101u

/* Exact request / response wire sizes */
#define FP_QFP_SENSOR_ID_REQ_SIZE       56u
#define FP_QFP_SENSOR_ID_RSP_SIZE       56u
#define FP_QFP_CALIB_MFG_REQ_SIZE       70u
#define FP_QFP_CALIB_MFG_RSP_SIZE       50u
#define FP_QFP_OPEN_FW_REQ_SIZE         40u
#define FP_QFP_OPEN_FW_RSP_SIZE         160u
#define FP_QFP_SENSOR_PROPS_REQ_SIZE    16u
#define FP_QFP_SENSOR_PROPS_RSP_SIZE    492u
#define FP_QFP_RETRIEVE_IPC_REQ_SIZE    16u
#define FP_QFP_RETRIEVE_IPC_RSP_SIZE    1292u
#define FP_QFP_IDENTIFY_REQ_SIZE        232u
#define FP_QFP_IDENTIFY_RSP_SIZE        1032u
#define FP_QFP_ENROLL_BEGIN_REQ_SIZE    144u
#define FP_QFP_ENROLL_BEGIN_RSP_SIZE    96u
#define FP_QFP_ENROLL_CAPTURE_REQ_SIZE  64u
#define FP_QFP_ENROLL_CAPTURE_RSP_SIZE  276u
#define FP_QFP_ENROLL_COMMIT_REQ_SIZE   24u
#define FP_QFP_ENROLL_COMMIT_RSP_SIZE   8u
#define FP_QFP_ENROLL_CANCEL_REQ_SIZE   16u
#define FP_QFP_ENROLL_CANCEL_RSP_SIZE   8u
#define FP_QFP_DELETE_FINGER_REQ_SIZE   72u
#define FP_QFP_DELETE_FINGER_RSP_SIZE   8u
#define FP_QFP_SET_STORAGE_REQ_SIZE     312u
#define FP_QFP_SET_STORAGE_RSP_SIZE     8u
#define FP_QFP_PRE_ENROLL_REQ_SIZE      8u
#define FP_QFP_PRE_ENROLL_RSP_SIZE      16u
#define FP_QFP_POST_ENROLL_REQ_SIZE     8u
#define FP_QFP_POST_ENROLL_RSP_SIZE     8u
#define FP_QFP_GEN_CHALLENGE_REQ_SIZE   16u
#define FP_QFP_GEN_CHALLENGE_RSP_SIZE   16u
#define FP_QFP_VERIFY_ENROLL_REQ_SIZE   96u
#define FP_QFP_VERIFY_ENROLL_RSP_SIZE   8u
#define FP_QFP_SET_ENCAP_KEY_REQ_SIZE   1048u
#define FP_QFP_SET_ENCAP_KEY_RSP_SIZE   8u
#define FP_QFP_SCAN_V1_REQ_SIZE         16u
#define FP_QFP_SCAN_V1_HDR_SIZE         0x264u /* 612 B */
#define FP_QFP_SCAN_V1_RSP_SIZE         262144u
#define FP_QFP_SCAN_V1_MAX_IMAGES       10u
#define FP_QFP_AIR_CAPTURE_REQ_SIZE     24u
#define FP_QFP_AIR_CAPTURE_RSP_SIZE     268u
#define FP_QFP_VFS_HDR_SIZE             0x158u /* 344 B */
#define FP_QFP_VFS_MAX_FILE_SIZE        0x708000u
#define FP_QFP_VFS_STAGE2_CHUNK_MAX     4096u

typedef struct {
    const uint8_t *data;
    size_t len;
} FP_ELF_SEGMENT;

typedef struct {
    int32_t  status;
    uint32_t supported_ver;
    uint8_t  framework_info[140];
    uint32_t next_stage;
    int32_t  retry_counter;
    uint32_t reserved;
} FP_QFP_OPEN_FW_RSP;

typedef struct {
    int32_t  status;
    uint32_t supported_ver;
    uint32_t chip_id;
    uint8_t  serial_no[32];
    uint8_t  otp_serial[32];
    uint32_t strength;
    uint32_t nav_gestures;
    uint32_t max_enrollments;
    uint8_t  hw_ver[64];
    uint8_t  fw_ver[64];
    uint8_t  sw_ver[256];
    int32_t  loc_x;
    int32_t  loc_y;
    uint32_t loc_w;
    uint32_t loc_h;
    uint32_t shape;
} FP_QFP_SENSOR_PROPS_RSP;

typedef struct {
    int32_t  status;
    uint32_t supported_ver;
    uint32_t num_msg;
    uint8_t  msg_buf[1280];
} FP_QFP_RETRIEVE_IPC_RSP;

typedef struct {
    int32_t  status;
    uint32_t supported_ver;
    uint32_t matched;
    uint8_t  enrollee_id[37];
    uint8_t  finger_id[16];
    uint32_t identify_type;
    uint32_t tz_h2fm_state;
    uint32_t lockout_type;
    uint64_t lockout_remaining_ms;
} FP_QFP_IDENTIFY_RSP;

typedef struct {
    int32_t  status;
    uint32_t supported_ver;
    uint8_t  data[88];
} FP_QFP_ENROLL_BEGIN_RSP;

typedef struct {
    int32_t  status;
    uint32_t supported_ver;
    uint8_t  enroll_result[268];
} FP_QFP_ENROLL_CAPTURE_RSP;

typedef struct {
    int32_t  status;
    uint32_t supported_ver;
} FP_QFP_STATUS_RSP;

typedef struct {
    uint32_t meta0;
    uint32_t frame_id;
    uint32_t meta2;
    uint32_t data_len;
    uint64_t data_offset;
    uint32_t meta3;
    uint32_t meta4;
} FP_QFP_SCAN_IMG_DESC;

typedef struct {
    int32_t  status;
    uint32_t supported_ver;
    uint32_t image_count;
    FP_QFP_SCAN_IMG_DESC images[FP_QFP_SCAN_V1_MAX_IMAGES];
    uint8_t  scan_touch_s[FP_QFP_SCAN_V1_MAX_IMAGES][28];
} FP_QFP_SCAN_V1_RSP;

typedef struct {
    int32_t  status;
    uint32_t supported_ver;
    uint8_t  payload[260];
} FP_QFP_AIR_CAPTURE_RSP;

typedef struct {
    int32_t  status;
    uint32_t file_id;
    uint32_t file_id_dup;
    uint32_t total_size;
    uint32_t vfs_mode;
    uint32_t vfs_state;
    uint8_t  file_name[32];
    uint8_t  file_path[256];
    uint32_t file_size;
    uint32_t offset;
    uint32_t buffer_size;
    uint64_t tail_flag;
} FP_QFP_VFS_META;

int FpProtoReassembleSplitElf(
    const uint8_t *mdt_data,
    size_t mdt_len,
    const FP_ELF_SEGMENT *segments,
    size_t segment_count,
    uint8_t *out_buf,
    size_t out_cap,
    size_t *out_size);

int FpProtoBuildSensorIdProbe(uint8_t *req, size_t req_cap);
int FpProtoParseSensorIdProbe(const uint8_t *rsp, size_t rsp_len, uint64_t *chip_id_out);

int FpProtoBuildCalibFieldMfgGet(uint8_t *req, size_t req_cap, uint64_t request_id);
int FpProtoParseCalibFieldMfgGet(const uint8_t *rsp, size_t rsp_len, int32_t *status_out, uint8_t uid_out[32]);

int FpProtoBuildOpenFramework(uint8_t *req, size_t req_cap, uint32_t stage, int32_t retry_counter, uint64_t request_id);
int FpProtoParseOpenFramework(const uint8_t *rsp, size_t rsp_len, FP_QFP_OPEN_FW_RSP *out);

int FpProtoBuildGetSensorProps(uint8_t *req, size_t req_cap, uint64_t request_id);
int FpProtoParseGetSensorProps(const uint8_t *rsp, size_t rsp_len, FP_QFP_SENSOR_PROPS_RSP *out);

int FpProtoBuildRetrieveIpc(uint8_t *req, size_t req_cap, uint64_t request_id);
int FpProtoParseRetrieveIpc(const uint8_t *rsp, size_t rsp_len, FP_QFP_RETRIEVE_IPC_RSP *out);

int FpProtoBuildTouchInfo(
    uint8_t out[40],
    uint32_t touch_id,
    uint32_t touch_state,
    uint32_t x,
    uint32_t y,
    uint64_t timestamp_ms);

int FpProtoBuildIdentifyCapture(
    uint8_t *req,
    size_t req_cap,
    uint32_t flags,
    const uint8_t touch_info[40],
    const uint8_t enrollee_id[37],
    uint64_t request_id);
int FpProtoParseIdentifyCapture(const uint8_t *rsp, size_t rsp_len, FP_QFP_IDENTIFY_RSP *out);

int FpProtoBuildEnrollBegin(
    uint8_t *req,
    size_t req_cap,
    uint32_t session_mode,
    uint32_t num_fingers,
    const uint8_t enrollee_id[37],
    const uint8_t finger_ids[5][16],
    uint64_t request_id);
int FpProtoParseEnrollBegin(const uint8_t *rsp, size_t rsp_len, FP_QFP_ENROLL_BEGIN_RSP *out);

int FpProtoBuildEnrollCapture(
    uint8_t *req,
    size_t req_cap,
    uint32_t flags,
    const uint8_t touch_info[40],
    uint64_t request_id);
int FpProtoParseEnrollCapture(const uint8_t *rsp, size_t rsp_len, FP_QFP_ENROLL_CAPTURE_RSP *out);

int FpProtoBuildEnrollCommit(uint8_t *req, size_t req_cap, uint64_t slot_mask, uint64_t request_id);
int FpProtoBuildEnrollCancel(uint8_t *req, size_t req_cap, uint64_t request_id);
int FpProtoBuildSetStoragePath(uint8_t *req, size_t req_cap, const char *enrollee_id, const char *storage_path, uint64_t request_id);
int FpProtoBuildDeleteFinger(uint8_t *req, size_t req_cap, const char *enrollee_id, const char *finger_id, uint64_t request_id);
int FpProtoBuildPreEnroll(uint8_t *req, size_t req_cap);
int FpProtoBuildPostEnroll(uint8_t *req, size_t req_cap);
int FpProtoBuildGenerateChallenge(uint8_t *req, size_t req_cap, uint64_t request_id);
int FpProtoParseChallengeRsp(const uint8_t *rsp, size_t rsp_len, int32_t *status_out, uint32_t *ver_out, uint64_t *challenge_out);
int FpProtoBuildVerifyEnroll(uint8_t *req, size_t req_cap, const uint8_t auth_token[80], uint64_t request_id);
int FpProtoBuildSetEncapsulatedKey(uint8_t *req, size_t req_cap, const uint8_t *key, uint32_t key_len, uint64_t request_id);
int FpProtoParseStatusRsp(const uint8_t *rsp, size_t rsp_len, FP_QFP_STATUS_RSP *out);

int FpProtoBuildScanV1(uint8_t *req, size_t req_cap, uint32_t arg1, uint32_t arg2);
int FpProtoParseScanV1(const uint8_t *rsp, size_t rsp_len, FP_QFP_SCAN_V1_RSP *out);

int FpProtoBuildAirImageCapture(uint8_t *req, size_t req_cap, uint32_t flags, uint64_t request_id);
int FpProtoParseAirImageCapture(const uint8_t *rsp, size_t rsp_len, FP_QFP_AIR_CAPTURE_RSP *out);

int FpProtoBuildVfsHeader(uint8_t *req, size_t req_cap, const FP_QFP_VFS_META *meta);
int FpProtoValidateVfsRsp(const uint8_t *rsp, size_t rsp_len, FP_QFP_VFS_META *meta_out);

/* KeyMint 3.0 / Gatekeeper CBOR codecs over keymaster64 Mink IKeymasterService (UID 150) */
#define FP_KM_CMD_GET_HMAC_PARAMS       0x0000220Eu
#define FP_KM_CMD_COMPUTE_SHARED_HMAC   0x0000220Fu
#define FP_GK_CMD_ENROLL                0x00021001u
#define FP_GK_CMD_VERIFY                0x00021002u

int FpKmBuildGetHmacParams(uint8_t *req, size_t req_cap, size_t *req_len_out);
int FpKmParseGetHmacParams(const uint8_t *rsp, size_t rsp_len, int32_t *km_status_out,
                           uint8_t seed_out[32], uint8_t nonce_out[32]);
int FpKmBuildComputeSharedHmac(uint8_t *req, size_t req_cap,
                               const uint8_t seed[32], const uint8_t nonce[32],
                               size_t *req_len_out);
int FpKmBuildGkEnroll(uint8_t *req, size_t req_cap, uint32_t uid,
                      const uint8_t *password, size_t password_len, size_t *req_len_out);
int FpKmParseGkEnroll(const uint8_t *rsp, size_t rsp_len, int32_t *gk_status_out,
                      uint8_t *handle_out, size_t handle_cap, size_t *handle_len_out);
int FpKmBuildGkVerify(uint8_t *req, size_t req_cap, uint32_t uid, uint64_t challenge,
                      const uint8_t *handle, size_t handle_len,
                      const uint8_t *password, size_t password_len, size_t *req_len_out);
int FpKmParseGkVerify(const uint8_t *rsp, size_t rsp_len, int32_t *gk_status_out,
                      uint8_t auth_token_80_out[80]);

#ifdef __cplusplus
}
#endif

#endif /* DADA_FP_PROTO_H */

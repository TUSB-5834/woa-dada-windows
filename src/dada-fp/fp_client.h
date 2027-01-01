/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Shared user-mode QFS4008 / fingerpr_da / KeyMint / Gatekeeper client library
 * for dada_fp WinBio Adapter DLLs (sensor, engine, storage).
 */
#ifndef DADA_FP_CLIENT_H
#define DADA_FP_CLIENT_H

#define NOMINMAX
#include <windows.h>
#include <stdint.h>
#include <stddef.h>
#include "dada_fp_abi.h"
#include "fp_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DADA_FP_SAMPLE_MAGIC        0x46505331u /* "FPS1" */
#define DADA_FP_SAMPLE_PURPOSE_ENROLL   1u
#define DADA_FP_SAMPLE_PURPOSE_IDENTIFY 2u

#define DADA_FP_GK_WIN_UID          0x57494E00u /* Dedicated Windows-only GK UID */

typedef struct {
    uint32_t Magic;
    uint32_t Purpose;       /* DADA_FP_SAMPLE_PURPOSE_* */
    int32_t  QfpStatus;
    int32_t  ResSt;         /* enroll_result[0] (int8_t) */
    int32_t  ResInfo;       /* enroll_result[1] (int8_t) */
    uint32_t Progress;      /* enroll_result[2] (0..100) */
    uint32_t Coverage;      /* enroll_result[3] (0..100) */
    int32_t  Matched;       /* identify match_status (1=match, 0=reject, -16=empty) */
    char     EnrolleeId[37];
    char     FingerId[16];
    uint8_t  Pad[3];
} DADA_FP_SAMPLE_PAYLOAD;

void FpClientLog(const char *tag, const char *fmt, ...);
void FpSha256(const uint8_t *data, size_t len, uint8_t out[32]);
uint64_t FpNowUnixMs(void);

int FpClientSnapshot(DADA_FP_SNAPSHOT *snap);
int FpClientSetIntr2(int high);
int FpClientPowerOn(void);
int FpClientEnsureReady(void);
int FpClientPrepareEnrollSession(void);
int FpClientSetStoragePath(const char *enrollee_id, const char *path);
int FpClientAuthVerify(void);
uint64_t FpClientGetLastHatUserId(void);
int FpClientPostEnroll(void);
int FpClientAirCapture(void);

int FpClientEnrollBegin(const char *enrollee_id, char finger_id_out[16]);
int FpClientEnrollCaptureOnce(DADA_FP_SAMPLE_PAYLOAD *out);
int FpClientEnrollCommit(uint64_t slot_mask);
int FpClientEnrollCancel(void);

int FpClientIdentifyOnce(const char *enrollee_id, DADA_FP_SAMPLE_PAYLOAD *out);
int FpClientDeleteFinger(const char *enrollee_id, const char *finger_id);
int FpClientSetOverlay(uint32_t mode, uint32_t progress);
int FpClientGetOverlay(DADA_FP_OVERLAY_STATE *out);
/* Returns 1 if dada_touch live contacts IOCTL is supported (sets *in_fod_out = 0/1),
 * or 0 if unavailable so caller can fall back to ultrasonic polling. */
int FpClientTouchInFod(int *in_fod_out);

#ifdef __cplusplus
}
#endif

#endif /* DADA_FP_CLIENT_H */

/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * OS-independent C17 power/QTEE/capture state machine & finger event queue.
 */
#ifndef DADA_FP_STATE_H
#define DADA_FP_STATE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FP_STATE_OK                 0
#define FP_STATE_ERR_INVALID        -1
#define FP_STATE_ERR_BUSY           -2
#define FP_STATE_ERR_NOT_READY      -3
#define FP_STATE_ERR_CANCELED       -4
#define FP_STATE_ERR_EMPTY          -5

#define FP_FINGER_QUEUE_CAP         16u

typedef enum {
    FP_PWR_OFF = 0,
    FP_PWR_ON = 1,
    FP_PWR_FAULT = 2,
} FP_POWER_STATE;

typedef enum {
    FP_QTEE_UNINIT = 0,
    FP_QTEE_READY = 1,
    FP_QTEE_TA_LOADED = 2,
    FP_QTEE_FRAMEWORK_OPEN = 3,
} FP_QTEE_STATE;

typedef enum {
    FP_CAP_IDLE = 0,
    FP_CAP_ARMED = 1,
    FP_CAP_IN_PROGRESS = 2,
    FP_CAP_COMPLETED = 3,
    FP_CAP_CANCELED = 4,
    FP_CAP_ABORTED = 5,
} FP_CAPTURE_STATE;

typedef struct {
    uint32_t state; /* 0 = up, 1 = down, 2 = tap */
    uint32_t x;
    uint32_t y;
    uint32_t id;
    uint64_t seq;
} FP_FINGER_EVENT;

typedef struct {
    FP_POWER_STATE   power;
    FP_QTEE_STATE    qtee;
    FP_CAPTURE_STATE capture;
    uint64_t         active_capture_id;
    uint64_t         next_capture_id;
    uint64_t         next_finger_seq;
    uint32_t         q_head;
    uint32_t         q_count;
    FP_FINGER_EVENT  queue[FP_FINGER_QUEUE_CAP];
} FP_STATE_MACHINE;

void FpStateInit(FP_STATE_MACHINE *sm);
void FpStateSetPower(FP_STATE_MACHINE *sm, FP_POWER_STATE power);
void FpStateSetQtee(FP_STATE_MACHINE *sm, FP_QTEE_STATE qtee);

int FpStateStartCapture(FP_STATE_MACHINE *sm, uint64_t *capture_id_out);
int FpStateBeginProcessing(FP_STATE_MACHINE *sm, uint64_t capture_id);
int FpStateCompleteCapture(FP_STATE_MACHINE *sm, uint64_t capture_id);
int FpStateCancelCapture(FP_STATE_MACHINE *sm, uint64_t capture_id);
void FpStateReset(FP_STATE_MACHINE *sm);

int FpStatePushFinger(FP_STATE_MACHINE *sm, uint32_t state, uint32_t x, uint32_t y, uint32_t id);
int FpStatePopFinger(FP_STATE_MACHINE *sm, FP_FINGER_EVENT *out);
void FpStateClearFingers(FP_STATE_MACHINE *sm);

#ifdef __cplusplus
}
#endif

#endif /* DADA_FP_STATE_H */

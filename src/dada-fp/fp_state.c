/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * OS-independent C17 power/QTEE/capture state machine & finger event queue.
 */
#include "fp_state.h"
#include <string.h>

void FpStateInit(FP_STATE_MACHINE *sm) {
    if (!sm) return;
    memset(sm, 0, sizeof(*sm));
    sm->power = FP_PWR_OFF;
    sm->qtee = FP_QTEE_UNINIT;
    sm->capture = FP_CAP_IDLE;
    sm->next_capture_id = 1ULL;
    sm->next_finger_seq = 1ULL;
}

void FpStateSetPower(FP_STATE_MACHINE *sm, FP_POWER_STATE power) {
    if (!sm) return;
    sm->power = power;
    if (power != FP_PWR_ON &&
        (sm->capture == FP_CAP_ARMED || sm->capture == FP_CAP_IN_PROGRESS)) {
        sm->capture = FP_CAP_ABORTED;
        sm->active_capture_id = 0ULL;
    }
}

void FpStateSetQtee(FP_STATE_MACHINE *sm, FP_QTEE_STATE qtee) {
    if (!sm) return;
    sm->qtee = qtee;
}

int FpStateStartCapture(FP_STATE_MACHINE *sm, uint64_t *capture_id_out) {
    if (!sm || !capture_id_out) return FP_STATE_ERR_INVALID;
    if (sm->power == FP_PWR_FAULT) return FP_STATE_ERR_NOT_READY;
    if (sm->capture == FP_CAP_ARMED || sm->capture == FP_CAP_IN_PROGRESS) {
        return FP_STATE_ERR_BUSY;
    }
    uint64_t cid = sm->next_capture_id++;
    if (cid == 0ULL) cid = sm->next_capture_id++;
    sm->active_capture_id = cid;
    sm->capture = FP_CAP_ARMED;
    *capture_id_out = cid;
    return FP_STATE_OK;
}

int FpStateBeginProcessing(FP_STATE_MACHINE *sm, uint64_t capture_id) {
    if (!sm || capture_id == 0ULL) return FP_STATE_ERR_INVALID;
    if (sm->capture == FP_CAP_CANCELED || sm->capture == FP_CAP_ABORTED) {
        return FP_STATE_ERR_CANCELED;
    }
    if (sm->capture != FP_CAP_ARMED || sm->active_capture_id != capture_id) {
        return FP_STATE_ERR_NOT_READY;
    }
    sm->capture = FP_CAP_IN_PROGRESS;
    return FP_STATE_OK;
}

int FpStateCompleteCapture(FP_STATE_MACHINE *sm, uint64_t capture_id) {
    if (!sm || capture_id == 0ULL) return FP_STATE_ERR_INVALID;
    if (sm->capture == FP_CAP_CANCELED || sm->capture == FP_CAP_ABORTED) {
        return FP_STATE_ERR_CANCELED;
    }
    if ((sm->capture != FP_CAP_ARMED && sm->capture != FP_CAP_IN_PROGRESS) ||
        sm->active_capture_id != capture_id) {
        return FP_STATE_ERR_NOT_READY;
    }
    sm->capture = FP_CAP_COMPLETED;
    sm->active_capture_id = 0ULL;
    return FP_STATE_OK;
}

int FpStateCancelCapture(FP_STATE_MACHINE *sm, uint64_t capture_id) {
    if (!sm) return FP_STATE_ERR_INVALID;
    if (sm->capture != FP_CAP_ARMED && sm->capture != FP_CAP_IN_PROGRESS) {
        return FP_STATE_ERR_EMPTY;
    }
    if (capture_id != 0ULL && sm->active_capture_id != capture_id) {
        return FP_STATE_ERR_INVALID;
    }
    sm->capture = FP_CAP_CANCELED;
    sm->active_capture_id = 0ULL;
    return FP_STATE_OK;
}

void FpStateReset(FP_STATE_MACHINE *sm) {
    if (!sm) return;
    if (sm->capture == FP_CAP_ARMED || sm->capture == FP_CAP_IN_PROGRESS) {
        sm->capture = FP_CAP_ABORTED;
    } else {
        sm->capture = FP_CAP_IDLE;
    }
    sm->active_capture_id = 0ULL;
    FpStateClearFingers(sm);
}

int FpStatePushFinger(FP_STATE_MACHINE *sm, uint32_t state, uint32_t x, uint32_t y, uint32_t id) {
    if (!sm) return FP_STATE_ERR_INVALID;
    if (sm->q_count == FP_FINGER_QUEUE_CAP) {
        /* Overwrite oldest entry to avoid unbounded queue stalls */
        sm->q_head = (sm->q_head + 1u) % FP_FINGER_QUEUE_CAP;
        sm->q_count--;
    }
    uint32_t tail = (sm->q_head + sm->q_count) % FP_FINGER_QUEUE_CAP;
    sm->queue[tail].state = state;
    sm->queue[tail].x = x;
    sm->queue[tail].y = y;
    sm->queue[tail].id = id;
    sm->queue[tail].seq = sm->next_finger_seq++;
    sm->q_count++;
    return FP_STATE_OK;
}

int FpStatePopFinger(FP_STATE_MACHINE *sm, FP_FINGER_EVENT *out) {
    if (!sm || !out) return FP_STATE_ERR_INVALID;
    if (sm->q_count == 0u) return FP_STATE_ERR_EMPTY;
    *out = sm->queue[sm->q_head];
    sm->q_head = (sm->q_head + 1u) % FP_FINGER_QUEUE_CAP;
    sm->q_count--;
    return FP_STATE_OK;
}

void FpStateClearFingers(FP_STATE_MACHINE *sm) {
    if (!sm) return;
    sm->q_head = 0u;
    sm->q_count = 0u;
    memset(sm->queue, 0, sizeof(sm->queue));
}

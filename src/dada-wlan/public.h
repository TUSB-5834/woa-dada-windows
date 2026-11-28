/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_WLAN_PUBLIC_H
#define DADA_WLAN_PUBLIC_H
#include <stdint.h>
#include "../qcom-wlan/connect-reason.h"
#include "../dada-touch/drv/smmu_snapshot.h"
#define DADA_WLAN_SNAPSHOT_IOCTL 0x00222004u
#define DADA_WLAN_SNAPSHOT_VERSION 1u
typedef struct {
    uint32_t size, version, stage, last_status, interrupts, worker_ticks;
    uint32_t mhi_ready, mission_mode, execution_environment, system_error;
    uint32_t qmi_step, qmi_failed, board_id, wmi_ready, scan_state, ap_count;
    uint32_t runtime_ready, runtime_errors, join_state, join_failed, dma_guard_reason;
    uint32_t qmi_message, qmi_result, qmi_error;
    DSS_SNAPSHOT smmu;
} DADA_WLAN_SNAPSHOT;

typedef struct {
    uint32_t scan_requests, scan_live_requests, scan_live_batches, scan_first_live_ms;
    uint32_t connect_requests, connect_deferred, connect_evaluated, connect_status;
} DADA_WLAN_SCAN_TELEMETRY;

typedef struct {
    DADA_WLAN_SNAPSHOT base;
    DADA_WLAN_SCAN_TELEMETRY scan;
} DADA_WLAN_EXTENDED_SNAPSHOT;

typedef struct {
    DADA_WLAN_EXTENDED_SNAPSHOT previous;
    WCN_CONNECT_EVALUATION last, last_failed;
} DADA_WLAN_CONNECT_SNAPSHOT;

typedef struct {
    DADA_WLAN_CONNECT_SNAPSHOT connect;
    uint32_t tkip_selected, tkip_keys_parsed, tkip_keys_sent, tkip_keys_ready;
    uint32_t tkip_rx, tkip_mic_failures, station_group_tkip, station_authorized;
} DADA_WLAN_GROUP_SNAPSHOT;
#ifdef __cplusplus
static_assert(sizeof(DADA_WLAN_SNAPSHOT) == 232, "WLAN diagnostic ABI changed");
static_assert(sizeof(DADA_WLAN_EXTENDED_SNAPSHOT) == 264, "Extended WLAN diagnostic ABI changed");
static_assert(sizeof(DADA_WLAN_CONNECT_SNAPSHOT) == 1320, "Connect snapshot ABI changed");
static_assert(sizeof(DADA_WLAN_GROUP_SNAPSHOT) == 1352, "Group key snapshot ABI changed");
#else
_Static_assert(sizeof(DADA_WLAN_SNAPSHOT) == 232, "WLAN diagnostic ABI changed");
_Static_assert(sizeof(DADA_WLAN_EXTENDED_SNAPSHOT) == 264, "Extended WLAN diagnostic ABI changed");
_Static_assert(sizeof(DADA_WLAN_CONNECT_SNAPSHOT) == 1320, "Connect snapshot ABI changed");
_Static_assert(sizeof(DADA_WLAN_GROUP_SNAPSHOT) == 1352, "Group key snapshot ABI changed");
#endif
#endif

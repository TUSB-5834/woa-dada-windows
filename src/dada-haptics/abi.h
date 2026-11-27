/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_HAPTICS_ABI_H
#define DADA_HAPTICS_ABI_H

#include <stdint.h>

#ifndef CTL_CODE
#define FILE_DEVICE_UNKNOWN 0x00000022u
#define METHOD_BUFFERED     0u
#define FILE_ANY_ACCESS     0u
#define FILE_READ_ACCESS    0x0001u
#define FILE_WRITE_ACCESS   0x0002u
#define FILE_READ_DATA      FILE_READ_ACCESS
#define FILE_WRITE_DATA     FILE_WRITE_ACCESS
#define CTL_CODE(DeviceType, Function, Method, Access) \
    (((uint32_t)(DeviceType) << 16) | ((uint32_t)(Access) << 14) | ((uint32_t)(Function) << 2) | (uint32_t)(Method))
#endif

/* Ace 5 Pro compatible kernel/user pulse & audio-volume limit IOCTLs */
#define QH_PULSE  CTL_CODE(FILE_DEVICE_UNKNOWN, 0x830, METHOD_BUFFERED, FILE_WRITE_DATA)
#define QH_VOLUME CTL_CODE(FILE_DEVICE_UNKNOWN, 0x832, METHOD_BUFFERED, FILE_READ_DATA)
#define QH_VOLUME_MIN   1u
#define QH_VOLUME_MAX   2u
#define QH_VOLUME_READY 4u

/* Xiaomi 15 (dada) extended haptics control & diagnostic IOCTLs */
#define DADA_HAPTICS_SNAPSHOT_IOCTL CTL_CODE(FILE_DEVICE_UNKNOWN, 0x834, METHOD_BUFFERED, FILE_READ_ACCESS)
#define DADA_HAPTICS_PLAY_IOCTL     CTL_CODE(FILE_DEVICE_UNKNOWN, 0x835, METHOD_BUFFERED, FILE_WRITE_ACCESS)
#define DADA_HAPTICS_STOP_IOCTL     CTL_CODE(FILE_DEVICE_UNKNOWN, 0x836, METHOD_BUFFERED, FILE_WRITE_ACCESS)
#define DADA_HAPTICS_CONFIG_IOCTL   CTL_CODE(FILE_DEVICE_UNKNOWN, 0x837, METHOD_BUFFERED, FILE_WRITE_ACCESS)

#define DADA_HAPTICS_SNAPSHOT_VERSION 1u

/* Runtime feedback source enable mask */
#define DADA_HAPTICS_FB_TOUCH_TAP    (1u << 0)
#define DADA_HAPTICS_FB_TOUCH_HOLD   (1u << 1)
#define DADA_HAPTICS_FB_KEYS         (1u << 2)
#define DADA_HAPTICS_FB_VOLUME_LIMIT (1u << 3)
#define DADA_HAPTICS_FB_HID_OS       (1u << 4)
#define DADA_HAPTICS_FB_ALL          0x1fu

/* Play request flags */
#define DADA_HAPTICS_PLAY_ALLOW_DISPLAY_OFF (1u << 0)
#define DADA_HAPTICS_PLAY_SRC_USER          (0u << 8)
#define DADA_HAPTICS_PLAY_SRC_TOUCH_TAP     (1u << 8)
#define DADA_HAPTICS_PLAY_SRC_TOUCH_HOLD    (2u << 8)
#define DADA_HAPTICS_PLAY_SRC_KEYS          (3u << 8)
#define DADA_HAPTICS_PLAY_SRC_VOLUME_LIMIT  (4u << 8)
#define DADA_HAPTICS_PLAY_SRC_HID           (5u << 8)
#define DADA_HAPTICS_PLAY_SRC_MASK          (0xffu << 8)

typedef struct {
    uint32_t size;
    uint32_t amplitude;    /* 0..255 (0 stops active playback) */
    uint32_t duration_ms;  /* 0..2000 ms (0 stops active playback) */
    uint32_t repeat_count; /* 0..15 additional pulses */
    uint32_t gap_ms;       /* 10..1000 ms gap between pulses (0 -> default 27 ms) */
    uint32_t flags;
} DADA_HAPTICS_PLAY_REQ;

typedef struct {
    uint32_t size;
    uint32_t feedback_mask;     /* subset of DADA_HAPTICS_FB_ALL */
    uint32_t intensity_percent; /* 10..100 */
} DADA_HAPTICS_CONFIG_REQ;

typedef struct {
    uint32_t size;
    uint32_t version;
    uint32_t status;
    uint32_t online;
    uint32_t display_on;
    uint32_t running;
    uint32_t phase;
    uint32_t spmi_version;
    uint32_t cfg_apid;
    uint32_t ptn_apid;
    uint32_t cfg_irq_owner;
    uint32_t ptn_irq_owner;
    uint32_t cfg_rev_minor;
    uint32_t cfg_rev_major;
    uint32_t cfg_type;
    uint32_t cfg_subtype;
    uint32_t cfg_hw_config;
    uint32_t ptn_rev_minor;
    uint32_t ptn_rev_major;
    uint32_t ptn_type;
    uint32_t ptn_subtype;
    uint32_t vmax_mv;
    uint32_t lra_period_us;
    uint32_t initial_tlra_us;
    uint32_t feedback_mask;
    uint32_t intensity_percent;
    uint32_t last_amplitude;
    uint32_t last_duration_ms;
    uint32_t last_hpwr_status;
    uint32_t last_fault_status;
    uint32_t play_count;
    uint32_t stop_count;
    uint32_t pulse_requests;
    uint32_t touch_pulses;
    uint32_t key_pulses;
    uint32_t hid_triggers;
    uint32_t busy_drops;
    uint32_t suppressed_off;
    uint32_t error_count;
    uint32_t reserved;
} DADA_HAPTICS_SNAPSHOT;

#ifdef __cplusplus
static_assert(sizeof(DADA_HAPTICS_PLAY_REQ) == 24, "DADA_HAPTICS_PLAY_REQ size mismatch");
static_assert(sizeof(DADA_HAPTICS_CONFIG_REQ) == 12, "DADA_HAPTICS_CONFIG_REQ size mismatch");
static_assert(sizeof(DADA_HAPTICS_SNAPSHOT) == 160, "DADA_HAPTICS_SNAPSHOT size mismatch");
#else
_Static_assert(sizeof(DADA_HAPTICS_PLAY_REQ) == 24, "DADA_HAPTICS_PLAY_REQ size mismatch");
_Static_assert(sizeof(DADA_HAPTICS_CONFIG_REQ) == 12, "DADA_HAPTICS_CONFIG_REQ size mismatch");
_Static_assert(sizeof(DADA_HAPTICS_SNAPSHOT) == 160, "DADA_HAPTICS_SNAPSHOT size mismatch");
#endif

#endif

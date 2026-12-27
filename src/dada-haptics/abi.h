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
#define DADA_HAPTICS_SNAPSHOT_IOCTL     CTL_CODE(FILE_DEVICE_UNKNOWN, 0x834, METHOD_BUFFERED, FILE_READ_ACCESS)
#define DADA_HAPTICS_PLAY_IOCTL         CTL_CODE(FILE_DEVICE_UNKNOWN, 0x835, METHOD_BUFFERED, FILE_WRITE_ACCESS)
#define DADA_HAPTICS_STOP_IOCTL         CTL_CODE(FILE_DEVICE_UNKNOWN, 0x836, METHOD_BUFFERED, FILE_WRITE_ACCESS)
#define DADA_HAPTICS_CONFIG_IOCTL       CTL_CODE(FILE_DEVICE_UNKNOWN, 0x837, METHOD_BUFFERED, FILE_WRITE_ACCESS)
#define DADA_HAPTICS_FIFO_IOCTL         CTL_CODE(FILE_DEVICE_UNKNOWN, 0x838, METHOD_BUFFERED, FILE_WRITE_ACCESS)
#define DADA_HAPTICS_CALIBRATE_IOCTL    CTL_CODE(FILE_DEVICE_UNKNOWN, 0x839, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)
#define DADA_HAPTICS_EXT_SNAPSHOT_IOCTL CTL_CODE(FILE_DEVICE_UNKNOWN, 0x83A, METHOD_BUFFERED, FILE_READ_ACCESS)

#define DADA_HAPTICS_SNAPSHOT_VERSION     2u
#define DADA_HAPTICS_EXT_SNAPSHOT_VERSION 1u

/* Runtime feedback source enable mask */
#define DADA_HAPTICS_FB_TOUCH_TAP    (1u << 0)
#define DADA_HAPTICS_FB_TOUCH_HOLD   (1u << 1)
#define DADA_HAPTICS_FB_KEYS         (1u << 2)
#define DADA_HAPTICS_FB_VOLUME_LIMIT (1u << 3)
#define DADA_HAPTICS_FB_HID_OS       (1u << 4)
#define DADA_HAPTICS_FB_ALL          0x1fu
#define DADA_HAPTICS_FB_DEFAULT      (DADA_HAPTICS_FB_ALL & ~DADA_HAPTICS_FB_TOUCH_TAP)

/* Play request flags */
#define DADA_HAPTICS_PLAY_ALLOW_DISPLAY_OFF (1u << 0)
#define DADA_HAPTICS_PLAY_FORCE_DIRECT      (1u << 1)
#define DADA_HAPTICS_PLAY_SRC_USER          (0u << 8)
#define DADA_HAPTICS_PLAY_SRC_TOUCH_TAP     (1u << 8)
#define DADA_HAPTICS_PLAY_SRC_TOUCH_HOLD    (2u << 8)
#define DADA_HAPTICS_PLAY_SRC_KEYS          (3u << 8)
#define DADA_HAPTICS_PLAY_SRC_VOLUME_LIMIT  (4u << 8)
#define DADA_HAPTICS_PLAY_SRC_HID           (5u << 8)
#define DADA_HAPTICS_PLAY_SRC_MASK          (0xffu << 8)

/* Hardware FIFO waveform playback limits & sample periods (HAP530 enum s_period) */
#define DADA_HAPTICS_MAX_FIFO_SAMPLES 128u

#define DADA_HAPTICS_PERIOD_TLRA      0u /* 1.0   * T_LRA (~5.88 ms/sample) */
#define DADA_HAPTICS_PERIOD_TLRA_DIV2 1u /* 0.5   * T_LRA (~2.94 ms/sample) */
#define DADA_HAPTICS_PERIOD_TLRA_DIV4 2u /* 0.25  * T_LRA (~1.47 ms/sample) */
#define DADA_HAPTICS_PERIOD_TLRA_DIV8 3u /* 0.125 * T_LRA (~0.74 ms/sample) */
#define DADA_HAPTICS_PERIOD_TLRA_X2   4u /* 2.0   * T_LRA (~11.8 ms/sample) */
#define DADA_HAPTICS_PERIOD_TLRA_X4   5u /* 4.0   * T_LRA (~23.5 ms/sample) */
#define DADA_HAPTICS_PERIOD_TLRA_X8   6u /* 8.0   * T_LRA (~47.0 ms/sample) */
#define DADA_HAPTICS_PERIOD_8KHZ      8u /* 8 kHz (125 us/sample, manual RC clk cal) */

/* Built-in crisp linear actuator (LRA) FIFO waveform presets */
#define DADA_HAPTICS_EFFECT_CUSTOM       0u
#define DADA_HAPTICS_EFFECT_TICK         1u  /* 6.0 ms ultra-dry 8 kHz deadbeat detent tick */
#define DADA_HAPTICS_EFFECT_LIGHT_CLICK  2u  /* 6.0 ms crisp 8 kHz deadbeat tap */
#define DADA_HAPTICS_EFFECT_CLICK        3u  /* 11.9 ms punchy 8 kHz deadbeat key click */
#define DADA_HAPTICS_EFFECT_HEAVY_CLICK  4u  /* 14.9 ms weighty 8 kHz deadbeat long-press click */
#define DADA_HAPTICS_EFFECT_DOUBLE_CLICK 5u  /* 16.0 ms atomic 8 kHz deadbeat double-tap */
#define DADA_HAPTICS_EFFECT_PRESS        6u  /* 6.0 ms tight 8 kHz switch press */
#define DADA_HAPTICS_EFFECT_RELEASE      7u  /* 6.0 ms crisp 8 kHz switch rebound */
#define DADA_HAPTICS_EFFECT_POP          8u  /* 9.0 ms dry 8 kHz elastic pop */
#define DADA_HAPTICS_EFFECT_THUD         9u  /* 11.9 ms firm 8 kHz deadbeat error click */
#define DADA_HAPTICS_EFFECT_RAMP_UP      10u /* ~32.2 ms smooth WF_SINE linear ramp-up */
#define DADA_HAPTICS_EFFECT_RAMP_DOWN    11u /* ~29.3 ms smooth WF_SINE linear ramp-down */
#define DADA_HAPTICS_EFFECT_STOCK_DT     12u /* ~11.7 ms stock live.dtb effect_2 [7f,7f] */
#define DADA_HAPTICS_EFFECT_MAX          12u

/* TLRA source codes reported in DADA_HAPTICS_EXT_SNAPSHOT & DADA_HAPTICS_CAL_RESULT */
#define DADA_HAPTICS_TLRA_SRC_NOMINAL  0u
#define DADA_HAPTICS_TLRA_SRC_PMIC_OL  1u
#define DADA_HAPTICS_TLRA_SRC_SDAM     2u
#define DADA_HAPTICS_TLRA_SRC_AUTORES  3u
#define DADA_HAPTICS_TLRA_SRC_REGISTRY 4u

typedef struct {
    uint32_t size;
    uint32_t amplitude;    /* 0..255 (0 stops active playback) */
    uint32_t duration_ms;  /* 0..2000 ms (0 stops active playback) */
    uint32_t repeat_count; /* 0..15 additional pulses */
    uint32_t gap_ms;       /* 10..1000 ms gap between pulses (0 -> default 27 ms) */
    uint32_t flags;
} DADA_HAPTICS_PLAY_REQ;

typedef struct {
    uint32_t size;          /* sizeof(DADA_HAPTICS_FIFO_REQ) == 160 */
    uint32_t effect_id;     /* 0 = custom samples[], 1..12 = built-in linear preset */
    uint32_t vmax_mv;       /* 0 = preset default (or 3400 mV for custom), else 500..3600 mV */
    uint32_t period_code;   /* for custom: DADA_HAPTICS_PERIOD_* */
    uint32_t sample_count;  /* for custom: 1..128 signed 8-bit samples */
    uint32_t repeat_count;  /* 0..15 additional repeats */
    uint32_t gap_ms;        /* 10..1000 ms gap between repeats (0 -> default 18 ms) */
    uint32_t flags;         /* DADA_HAPTICS_PLAY_* flags */
    int8_t   samples[DADA_HAPTICS_MAX_FIFO_SAMPLES];
} DADA_HAPTICS_FIFO_REQ;

typedef struct {
    uint32_t size;
    uint32_t feedback_mask;     /* subset of DADA_HAPTICS_FB_ALL */
    uint32_t intensity_percent; /* 10..100 */
} DADA_HAPTICS_CONFIG_REQ;

typedef struct {
    uint32_t status;           /* 0 on success, else negative DH_ERR_* cast to uint32 */
    uint32_t lra_period_us;    /* calibrated open-loop LRA period in microseconds */
    uint32_t lra_freq_mhz;     /* calibrated resonant frequency in milliHertz (e.g. 168634) */
    uint32_t rc_clk_cal_count; /* manual RC clock calibration count for 8 kHz FIFO mode */
    uint32_t tlra_source;      /* DADA_HAPTICS_TLRA_SRC_* */
    uint32_t sdam_nominal_ohm; /* nominal LRA impedance from SDAM (0 if unavailable) */
} DADA_HAPTICS_CAL_RESULT;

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
    uint32_t fifo_play_count;
} DADA_HAPTICS_SNAPSHOT;

typedef struct {
    uint32_t size;
    uint32_t version;
    uint32_t active_mode;       /* 0 = DIRECT_PLAY, 1 = FIFO */
    uint32_t hboost_present;
    uint32_t hboost_clamp_5v;
    uint32_t sdam_present;
    uint32_t sdam_nominal_ohm;
    uint32_t sdam_tlra_us;
    uint32_t tlra_source;
    uint32_t cl_tlra_us;
    uint32_t rc_clk_cal_count;
    uint32_t cal_count;
    uint32_t last_cal_status;
    uint32_t hw_vmax_mv;
    uint32_t hw_hdrm_mv;
    uint32_t last_effect_id;
    uint32_t last_fifo_samples;
    uint32_t last_fifo_period;
    uint32_t fifo_play_count;
    uint32_t direct_play_count;
    uint32_t fifo_drain_timeouts;
    uint32_t hboost_apid;
    uint32_t sdam_apid;
    uint32_t last_fifo_loaded_fill;
} DADA_HAPTICS_EXT_SNAPSHOT;

#ifdef __cplusplus
static_assert(sizeof(DADA_HAPTICS_PLAY_REQ) == 24, "DADA_HAPTICS_PLAY_REQ size mismatch");
static_assert(sizeof(DADA_HAPTICS_FIFO_REQ) == 160, "DADA_HAPTICS_FIFO_REQ size mismatch");
static_assert(sizeof(DADA_HAPTICS_CONFIG_REQ) == 12, "DADA_HAPTICS_CONFIG_REQ size mismatch");
static_assert(sizeof(DADA_HAPTICS_CAL_RESULT) == 24, "DADA_HAPTICS_CAL_RESULT size mismatch");
static_assert(sizeof(DADA_HAPTICS_SNAPSHOT) == 160, "DADA_HAPTICS_SNAPSHOT size mismatch");
static_assert(sizeof(DADA_HAPTICS_EXT_SNAPSHOT) == 96, "DADA_HAPTICS_EXT_SNAPSHOT size mismatch");
#else
_Static_assert(sizeof(DADA_HAPTICS_PLAY_REQ) == 24, "DADA_HAPTICS_PLAY_REQ size mismatch");
_Static_assert(sizeof(DADA_HAPTICS_FIFO_REQ) == 160, "DADA_HAPTICS_FIFO_REQ size mismatch");
_Static_assert(sizeof(DADA_HAPTICS_CONFIG_REQ) == 12, "DADA_HAPTICS_CONFIG_REQ size mismatch");
_Static_assert(sizeof(DADA_HAPTICS_CAL_RESULT) == 24, "DADA_HAPTICS_CAL_RESULT size mismatch");
_Static_assert(sizeof(DADA_HAPTICS_SNAPSHOT) == 160, "DADA_HAPTICS_SNAPSHOT size mismatch");
_Static_assert(sizeof(DADA_HAPTICS_EXT_SNAPSHOT) == 96, "DADA_HAPTICS_EXT_SNAPSHOT size mismatch");
#endif

#endif

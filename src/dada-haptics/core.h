/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_HAPTICS_CORE_H
#define DADA_HAPTICS_CORE_H

#include <stddef.h>
#include <stdint.h>
#include "abi.h"

/* Qualcomm PMIH0108 HAP530 register definitions (SID 7: cfg=0xf000, ptn=0xf100) */
#define DH_MOD_CFG 0u
#define DH_MOD_PTN 1u

#define DH_PPID_CFG 0x7f0u
#define DH_PPID_PTN 0x7f1u

#define HAP_REVISION_REG          0x00u
#define HAP_REVISION2_REG         0x01u
#define HAP_PERIPH_TYPE_REG       0x04u
#define HAP_PERIPH_SUBTYPE_REG    0x05u
#define HAP_PERIPH_TYPE           0x15u
#define HAP_CFG_SUBTYPE           0x0au
#define HAP_PTN_SUBTYPE           0x0bu
#define HAP530_MAJOR_REV          0x05u

#define HAP_CFG_HPWR_INTF_REG     0x0bu
#define HAP_HPWR_STATUS_MASK      0x03u
#define HAP_HPWR_DISABLED         0x00u
#define HAP_HPWR_READY            0x03u

#define HAP_CFG_FAULT_STATUS_REG  0x0cu
#define HAP_CFG_HW_CONFIG_REG     0x0du
#define HAP_HV_DRIVER_BIT         0x02u
#define HAP_CFG_INT_EN_CLR_REG    0x16u
#define HAP_FIFO_EMPTY_BIT        0x02u

#define HAP_CFG_EN_CTL_REG        0x46u
#define HAP_EN_BIT                0x80u
#define HAP_CFG_VMAX_REG          0x48u
#define HAP_VMAX_STEP_MV          50u
#define HAP_CFG_DRV_WF_SEL_REG    0x49u
#define HAP_DRV_WF_FMT_BIT        0x10u
#define HAP_DRV_WF_SEL_MASK       0x03u
#define HAP_WF_SINE               0x01u
#define HAP_CFG_AUTO_SHUTDOWN_REG 0x4au
#define HAP_WFHOLD_FIFO_BIT       0x04u
#define HAP_CFG_SPMI_PLAY_REG     0x4cu
#define HAP_PLAY_EN_BIT           0x80u
#define HAP_DIRECT_PLAY           0x01u
#define HAP_CFG_BRAKE_MODE_REG    0x50u
#define HAP_BRAKE_MODE_MASK       0xc0u
#define HAP_BRAKE_CL_SHIFT        6u
#define HAP_BRAKE_CL              0x01u
#define HAP_BRAKE_SINE_GAIN_MASK  0x0cu
#define HAP_BRAKE_WF_MASK         0x03u
#define HAP_CFG_TLRA_OL_HI_REG    0x5cu
#define HAP_CFG_TLRA_OL_LO_REG    0x5du
#define HAP_TLRA_STEP_US          5u
#define HAP_CFG_AUTORES_REG       0x63u
#define HAP_AUTORES_EN_BIT        0x80u
#define HAP_AUTORES_DELAY_MASK    0x3cu
#define HAP_AUTORES_DELAY_SHIFT   2u
#define HAP_AUTORES_DELAY_7_CYC   14u
#define HAP_AUTORES_ERR_MASK      0x03u
#define HAP_AUTORES_ERR_25_PCT    0x01u
#define HAP_CFG_FAULT_CLR_REG     0x66u
#define HAP_FAULT_CLR_MASK        0x17u
#define HAP_CFG_VMAX_HDRM_REG     0x67u
#define HAP_CFG_ZX_SYNC_REG       0x6fu
#define HAP_PDN_ZX_TO_FAULT_BIT   0x04u
#define HAP_CFG_CAL_EN_REG        0x72u
#define HAP_RC_CLK_CAL_MASK       0x0cu
#define HAP_RC_CLK_CAL_AUTO       0x04u

#define HAP_PTN_DIRECT_PLAY_REG   0x26u
#define HAP_PTN_CL_VDRIVE_REG     0x4au
#define HAP_CL_VDRIVE_EN_BIT      0x80u
#define HAP_PTN_BRAKE_AMP_REG     0x70u
#define HAP_BRAKE_SAMPLES         8u

/* Stock Xiaomi 15 (dada) verified board limits */
#define DH_STOCK_VMAX_MV          2050u
#define DH_STOCK_HDRM_MV          500u
#define DH_NOMINAL_TLRA_US        5880u
#define DH_MIN_FACTORY_TLRA_US    5555u /* 180 Hz */
#define DH_MAX_FACTORY_TLRA_US    6250u /* 160 Hz */
#define DH_DEFAULT_PULSE_MS       18u
#define DH_DEFAULT_GAP_MS         27u
#define DH_MAX_DURATION_MS        2000u
#define DH_MAX_REPEATS            15u
#define DH_BRAKE_TIMEOUT_MS       30u
#define DH_BRAKE_POLL_MS          2u

/* Playback phases */
#define DH_PHASE_IDLE    0u
#define DH_PHASE_START   1u
#define DH_PHASE_PLAYING 2u
#define DH_PHASE_BRAKING 3u
#define DH_PHASE_GAP     4u

/* Return codes */
#define DH_OK           0
#define DH_ERR_INVALID -1
#define DH_ERR_IO      -2
#define DH_ERR_UNSUP   -3
#define DH_ERR_BUSY    -4
#define DH_ERR_OFF     -5
#define DH_ERR_TIMEOUT -6

/* HID SimpleHapticsController report IDs and ordinals (HUTRR63b / Page 0x0E) */
#define DH_HID_REPORT_CAPABILITIES 1u
#define DH_HID_REPORT_AUTOTRIGGER  2u
#define DH_HID_REPORT_MANUAL       3u

#define DH_HID_ORDINAL_NONE    1u
#define DH_HID_ORDINAL_STOP    2u
#define DH_HID_ORDINAL_CLICK   3u
#define DH_HID_ORDINAL_BUZZ    4u
#define DH_HID_ORDINAL_RUMBLE  5u
#define DH_HID_ORDINAL_PRESS   6u
#define DH_HID_ORDINAL_RELEASE 7u
#define DH_HID_ORDINAL_MAX     7u
#define DH_HID_WAVEFORM_COUNT  5u

typedef struct {
    void *cookie;
    int (*read_reg)(void *cookie, unsigned module, uint8_t reg, uint8_t *val);
    int (*write_reg)(void *cookie, unsigned module, uint8_t reg, uint8_t val);
    void (*stall_us)(void *cookie, unsigned us);
} DH_IO;

typedef struct {
    DH_IO io;
    uint8_t initialized;
    uint8_t online;
    uint8_t display_on;
    uint8_t running;
    uint8_t phase;
    uint8_t cfg_rev_minor, cfg_rev_major, cfg_type, cfg_subtype, cfg_hw_config;
    uint8_t ptn_rev_minor, ptn_rev_major, ptn_type, ptn_subtype;
    uint32_t vmax_mv;
    uint32_t lra_period_us;
    uint32_t initial_tlra_us;
    uint32_t feedback_mask;
    uint32_t intensity_percent;

    /* Queued / active playback state */
    uint8_t active_amplitude;
    uint8_t repeats_remaining;
    uint8_t preempt_rearm;
    uint32_t active_duration_ms;
    uint32_t active_gap_ms;
    uint64_t phase_deadline_ms;
    uint64_t cooldown_until_ms;

    /* HID AutoTrigger state */
    uint8_t hid_auto_trigger;
    uint32_t hid_auto_associated_control;

    /* Diagnostics & telemetry */
    int last_error;
    uint8_t last_amplitude;
    uint32_t last_duration_ms;
    uint8_t last_hpwr_status;
    uint8_t last_fault_status;
    uint32_t play_count;
    uint32_t stop_count;
    uint32_t pulse_requests;
    uint32_t touch_pulses;
    uint32_t key_pulses;
    uint32_t hid_triggers;
    uint32_t busy_drops;
    uint32_t suppressed_off;
    uint32_t error_count;
} DH_CORE;

extern const uint8_t g_dh_hid_report_descriptor[];
extern const size_t g_dh_hid_report_descriptor_size;

void dh_core_defaults(DH_CORE *c);
int dh_probe_and_init(DH_CORE *c, const DH_IO *io);
int dh_stop_sync(DH_CORE *c);
int dh_set_config(DH_CORE *c, uint32_t feedback_mask, uint32_t intensity_percent);
int dh_set_display(DH_CORE *c, int display_on, uint64_t now_ms, uint32_t *next_delay_ms);
uint8_t dh_voltage_to_amplitude(uint32_t voltage_mv);
int dh_play(DH_CORE *c, const DADA_HAPTICS_PLAY_REQ *req, uint64_t now_ms, uint32_t *next_delay_ms);
int dh_pulse_mv(DH_CORE *c, uint32_t voltage_mv, uint32_t pulses, uint32_t src_flag,
                uint64_t now_ms, uint32_t *next_delay_ms);
int dh_request_stop(DH_CORE *c, uint64_t now_ms, uint32_t *next_delay_ms);
int dh_tick(DH_CORE *c, uint64_t now_ms, uint32_t *next_delay_ms);
void dh_fill_snapshot(const DH_CORE *c, DADA_HAPTICS_SNAPSHOT *out);

/* HID SimpleHapticsController report handlers */
int dh_hid_get_feature(const DH_CORE *c, uint8_t report_id, uint8_t *buf, size_t buf_len, size_t *bytes_out);
int dh_hid_set_feature(DH_CORE *c, uint8_t report_id, const uint8_t *buf, size_t buf_len,
                       uint64_t now_ms, uint32_t *next_delay_ms);
int dh_hid_write_report(DH_CORE *c, uint8_t report_id, const uint8_t *buf, size_t buf_len,
                        uint64_t now_ms, uint32_t *next_delay_ms);

#endif

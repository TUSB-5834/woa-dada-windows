/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_HAPTICS_CORE_H
#define DADA_HAPTICS_CORE_H

#include <stddef.h>
#include <stdint.h>
#include "abi.h"

/* Qualcomm PMIH0108 HAP530 SPMI modules (SID 7: cfg/ptn/hboost; SID 0: pmk8550 sdam@9d00) */
#define DH_MOD_CFG    0u
#define DH_MOD_PTN    1u
#define DH_MOD_HBOOST 2u
#define DH_MOD_SDAM   3u
#define DH_MOD_COUNT  4u

#define DH_PPID_CFG    0x7f0u
#define DH_PPID_PTN    0x7f1u
#define DH_PPID_HBOOST 0x7f2u
#define DH_PPID_SDAM   0x09du

/* Common peripheral identification registers */
#define HAP_REVISION_REG          0x00u
#define HAP_REVISION2_REG         0x01u
#define HAP_PERIPH_TYPE_REG       0x04u
#define HAP_PERIPH_SUBTYPE_REG    0x05u
#define HAP_PERIPH_TYPE           0x15u
#define HAP_CFG_SUBTYPE           0x0au
#define HAP_PTN_SUBTYPE           0x0bu
#define HAP530_MAJOR_REV          0x05u

/* HAPTICS_CFG (0xf000) status & control registers */
#define HAP_CFG_STATUS_DATA_MSB_REG 0x09u
#define HAP_CFG_STATUS_DATA_LSB_REG 0x0au
#define HAP_AUTORES_CAL_DONE_BIT    0x20u
#define HAP_TLRA_CL_MSB_MASK        0x1fu
#define HAP_FIFO_EMPTY_FLAG_BIT     0x40u
#define HAP_FIFO_FULL_FLAG_BIT      0x20u
#define HAP_FIFO_FILL_MSB_MASK_V5   0x1fu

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
#define HAP_WF_NO_MODULATION      0x02u
#define HAP_CFG_AUTO_SHUTDOWN_REG 0x4au
#define HAP_WFHOLD_FIFO_BIT       0x04u
#define HAP_CFG_TRIG_PRIORITY_REG 0x4bu
#define HAP_SWR_IGNORE_BIT        0x10u
#define HAP_CFG_SPMI_PLAY_REG     0x4cu
#define HAP_PLAY_EN_BIT           0x80u
#define HAP_FIFO_PLAY             0x00u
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
#define HAP_CFG_RC_CLK_CAL_HI_REG 0x5eu
#define HAP_CFG_RC_CLK_CAL_LO_REG 0x5fu
#define HAP_RC_CLK_CAL_HI_MASK    0x03u
#define HAP_CFG_DRV_DUTY_CFG_REG  0x60u
#define HAP_DRV_DUTY_CAL_VAL      0x16u /* DRV_DUTY 62.5% (2<<3) | BRK_DUTY 75% (6), ADT disabled */
#define HAP_CFG_AUTORES_REG       0x63u
#define HAP_AUTORES_EN_BIT        0x80u
#define HAP_AUTORES_DELAY_MASK    0x7cu /* HAP530_HV GENMASK(6, 2) */
#define HAP_AUTORES_DELAY_SHIFT   2u
#define HAP_AUTORES_DELAY_7_CYC   14u
#define HAP_AUTORES_ERR_MASK      0x03u
#define HAP_AUTORES_ERR_25_PCT    0x01u
#define HAP_CFG_FAULT_CLR_REG     0x66u
#define HAP_FAULT_CLR_MASK        0x17u
#define HAP_CFG_VMAX_HDRM_REG     0x67u
#define HAP_CFG_ZX_SYNC_REG       0x6fu
#define HAP_PDN_ZX_TO_FAULT_BIT   0x04u
#define HAP_CFG_MOD_STATUS_SEL_REG 0x70u
#define HAP_CFG_MOD_STATUS_XT_REG  0x71u
#define HAP_CFG_CAL_EN_REG        0x72u
#define HAP_RC_CLK_CAL_MASK       0x0cu
#define HAP_RC_CLK_CAL_DISABLED   0x00u
#define HAP_RC_CLK_CAL_AUTO       0x04u
#define HAP_RC_CLK_CAL_MANUAL     0x08u

/* MOD_STATUS_SEL / MOD_STATUS_XT codes */
#define HAP_STS_CAL_TLRA_CL       0x0000u
#define HAP_STS_LAST_GOOD_TLRA_CL 0x0003u
#define HAP_STS_TLRA_CL_ERR       0x0004u
#define HAP_STS_FIFO_REAL_TIME    0x8005u

/* HAPTICS_PATTERN (0xf100) registers */
#define HAP_PTN_FIFO_READY_STS_REG 0x08u
#define HAP_FIFO_READY_BIT         0x01u
#define HAP_PTN_FIFO_PLAY_RATE_REG 0x24u
#define HAP_FIFO_PLAY_RATE_MASK    0x0fu
#define HAP_PTN_DIRECT_PLAY_REG    0x26u
#define HAP_PTN_FIFO_EMPTY_CFG_REG 0x2au
#define HAP_PTN_FIFO_DIN_1B_REG    0x2cu
#define HAP_PTN_MEM_OP_ACCESS_REG  0x2du
#define HAP_MEM_FLUSH_RELOAD_BIT   0x01u
#define HAP_PTN_CL_VDRIVE_REG      0x4au
#define HAP_CL_VDRIVE_EN_BIT       0x80u
#define HAP_PTN_BRAKE_AMP_REG      0x70u
#define HAP_BRAKE_SAMPLES          8u
#define HAP_PTN_MMAP_FIFO_REG      0xa0u
#define HAP_MMAP_FIFO_FULL_8K      0xffu /* MMAP_FIFO_EXIST_BIT (0x80) | 127 (128 * 64 = 8192 B) */

/* HBOOST (0xf200) read-only clamp status */
#define HAP_BOOST_CLAMP_REG       0x70u
#define HAP_BOOST_CLAMP_5V_BIT    0x01u

/* PMK8550 SDAM (0x9d00) read-only factory/calibration parameters */
#define HAP_SDAM_TLRA_LSB_REG     0x64u
#define HAP_SDAM_TLRA_MSB_REG     0x65u
#define HAP_SDAM_NOMINAL_OHM_REG  0x75u
#define HAP_SDAM_OHM_LSB_MOHM     250u

/* Stock Xiaomi 15 (dada) verified board limits from live.dtb */
#define DH_STOCK_VMAX_MV          2050u /* Continuous DIRECT_PLAY max (qcom,vmax-mv = 0x802) */
#define DH_STOCK_F0_CAL_VMAX_MV   2100u /* F0 auto-res calibration drive (qcom,f0-vmax-mv = 0x834) */
#define DH_FIFO_MIN_VMAX_MV       500u
#define DH_FIFO_DEFAULT_VMAX_MV   6800u
#define DH_FIFO_LONG_MAX_VMAX_MV  3600u /* Long FIFO (>45 ms) safe cap (stock wf-vmax-mv = 0xe10) */
#define DH_FIFO_MAX_VMAX_MV       8200u /* Short transient FIFO (<=45 ms) cap (live.dtb custom_vmax_mv = 0x2008) */
#define DH_FIFO_HV_MAX_MS         45u   /* Max duration allowed above DH_FIFO_LONG_MAX_VMAX_MV */
#define DH_STOCK_HDRM_MV          500u
#define DH_FIFO_HV_HDRM_MV        1000u /* Used when vmax > 3500 mV and LRA < 15 ohm */
#define DH_FIFO_UHV_HDRM_MV       1500u /* Used when vmax > 7000 mV and LRA < 15 ohm */
#define DH_NOMINAL_TLRA_US        5880u /* 170 Hz (live.dtb qcom,lra-period-us = 5882 us) */
#define DH_STOCK_REV_TLRA_US      70u   /* live.dtb qcom,rev_t_lra_us = 0x46 */
#define DH_STOCK_RC_CLK_CAL_COUNT 0x23au /* live.dtb qcom,lra-f0-cal-count = 570 */
#define DH_MIN_FACTORY_TLRA_US    5555u /* 180 Hz (live.dtb qcom,lra-f0-max = 0xb4) */
#define DH_MAX_FACTORY_TLRA_US    6250u /* 160 Hz (live.dtb qcom,lra-f0-min = 0xa0) */
#define DH_DEFAULT_PULSE_MS       18u
#define DH_DEFAULT_GAP_MS         27u
#define DH_FIFO_DEFAULT_GAP_MS    15u
#define DH_MAX_DURATION_MS        2000u
#define DH_MAX_REPEATS            15u
#define DH_BRAKE_TIMEOUT_MS       30u
#define DH_FIFO_DRAIN_MARGIN_MS   30u
#define DH_BRAKE_POLL_MS          2u

/* Playback modes */
#define DH_MODE_DIRECT 0u
#define DH_MODE_FIFO   1u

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
#define DH_HID_ORDINAL_HOVER   8u
#define DH_HID_ORDINAL_SUCCESS 9u
#define DH_HID_ORDINAL_ERROR   10u
#define DH_HID_ORDINAL_MAX     10u
#define DH_HID_WAVEFORM_COUNT  8u

typedef struct {
    void *cookie;
    int (*read_reg)(void *cookie, unsigned module, uint8_t reg, uint8_t *val);
    int (*write_reg)(void *cookie, unsigned module, uint8_t reg, uint8_t val);
    void (*stall_us)(void *cookie, unsigned us);
    void (*sleep_ms)(void *cookie, unsigned ms);
} DH_IO;

typedef struct {
    uint8_t mode;
    uint8_t direct_amplitude;
    uint8_t fifo_period;
    uint8_t fifo_count;
    uint8_t repeats_remaining;
    uint32_t vmax_mv;
    uint32_t duration_ms;
    uint32_t gap_ms;
    uint32_t effect_id;
    int8_t fifo_samples[DADA_HAPTICS_MAX_FIFO_SAMPLES];
} DH_PLAY_STATE;

typedef struct {
    DH_IO io;
    uint8_t initialized;
    uint8_t online;
    uint8_t display_on;
    uint8_t running;
    uint8_t phase;
    uint8_t cfg_rev_minor, cfg_rev_major, cfg_type, cfg_subtype, cfg_hw_config;
    uint8_t ptn_rev_minor, ptn_rev_major, ptn_type, ptn_subtype;

    /* Optional peripheral telemetry (hBoost & PMK8550 SDAM) */
    uint8_t hboost_present;
    uint8_t hboost_clamp_5v;
    uint8_t sdam_present;
    uint32_t sdam_nominal_ohm;
    uint32_t sdam_tlra_us;

    /* Calibrated & active hardware config */
    uint32_t vmax_mv;
    uint32_t hw_vmax_mv;
    uint32_t hw_hdrm_mv;
    uint32_t lra_period_us;
    uint32_t initial_tlra_us;
    uint32_t cl_tlra_us;
    uint32_t reg_tlra_us;
    uint32_t rc_clk_cal_count;
    uint32_t tlra_source;
    uint32_t feedback_mask;
    uint32_t intensity_percent;

    /* Active & pending (preempt) playback state */
    DH_PLAY_STATE active;
    DH_PLAY_STATE pending;
    uint8_t preempt_rearm;
    uint64_t phase_deadline_ms;
    uint64_t fifo_drain_deadline_ms;
    uint64_t cooldown_until_ms;

    /* HID AutoTrigger state */
    uint8_t hid_auto_trigger;
    uint32_t hid_auto_associated_control;

    /* Diagnostics & telemetry */
    int last_error;
    int last_cal_status;
    uint8_t last_amplitude;
    uint32_t last_duration_ms;
    uint32_t last_effect_id;
    uint32_t last_fifo_samples;
    uint32_t last_fifo_period;
    uint32_t last_fifo_loaded_fill;
    uint8_t last_hpwr_status;
    uint8_t last_fault_status;
    uint32_t play_count;
    uint32_t direct_play_count;
    uint32_t fifo_play_count;
    uint32_t stop_count;
    uint32_t pulse_requests;
    uint32_t touch_pulses;
    uint32_t key_pulses;
    uint32_t hid_triggers;
    uint32_t busy_drops;
    uint32_t suppressed_off;
    uint32_t error_count;
    uint32_t cal_count;
    uint32_t fifo_drain_timeouts;
} DH_CORE;

extern const uint8_t g_dh_hid_report_descriptor[];
extern const size_t g_dh_hid_report_descriptor_size;

void dh_core_defaults(DH_CORE *c);
void dh_seed_calibration(DH_CORE *c, uint32_t tlra_us, uint32_t rc_clk_cal_count);
int dh_probe_and_init(DH_CORE *c, const DH_IO *io);
int dh_stop_sync(DH_CORE *c);
int dh_set_config(DH_CORE *c, uint32_t feedback_mask, uint32_t intensity_percent);
int dh_set_display(DH_CORE *c, int display_on, uint64_t now_ms, uint32_t *next_delay_ms);
uint8_t dh_voltage_to_amplitude(uint32_t voltage_mv);
uint32_t dh_fifo_duration_us(uint32_t lra_period_us, uint32_t period_code,
                             const int8_t *samples, uint32_t count);
int dh_play(DH_CORE *c, const DADA_HAPTICS_PLAY_REQ *req, uint64_t now_ms, uint32_t *next_delay_ms);
int dh_play_fifo(DH_CORE *c, const DADA_HAPTICS_FIFO_REQ *req, uint64_t now_ms, uint32_t *next_delay_ms);
int dh_pulse_mv(DH_CORE *c, uint32_t voltage_mv, uint32_t pulses, uint32_t src_flag,
                uint64_t now_ms, uint32_t *next_delay_ms);
int dh_calibrate_f0(DH_CORE *c, uint32_t flags, DADA_HAPTICS_CAL_RESULT *out);
int dh_request_stop(DH_CORE *c, uint64_t now_ms, uint32_t *next_delay_ms);
int dh_tick(DH_CORE *c, uint64_t now_ms, uint32_t *next_delay_ms);
void dh_fill_snapshot(const DH_CORE *c, DADA_HAPTICS_SNAPSHOT *out);
void dh_fill_ext_snapshot(const DH_CORE *c, DADA_HAPTICS_EXT_SNAPSHOT *out);

/* HID SimpleHapticsController report handlers */
int dh_hid_get_feature(const DH_CORE *c, uint8_t report_id, uint8_t *buf, size_t buf_len, size_t *bytes_out);
int dh_hid_set_feature(DH_CORE *c, uint8_t report_id, const uint8_t *buf, size_t buf_len,
                       uint64_t now_ms, uint32_t *next_delay_ms);
int dh_hid_write_report(DH_CORE *c, uint8_t report_id, const uint8_t *buf, size_t buf_len,
                        uint64_t now_ms, uint32_t *next_delay_ms);

#endif

/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Kernel-mode VCM (AK7316 / GT9764V), OIS (BU24619 Apps-direct / AK7323 SSC boundary),
 * and PM8550 SPMI Flash (0x1EE, SID 1, 0xEE00) module for Xiaomi 15 (dada).
 *
 * Portable hardware limits & DadaFlashClampParams() are exposed outside _KERNEL_MODE
 * so host ASan/UBSan tests can directly validate safety clamping.
 */
#pragma once

#include <stdint.h>
#include "aaa_ctrl.h"

#ifdef _KERNEL_MODE
#include <ntddk.h>
#include <wdf.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ---- VCM Definitions ---- */
#define DADA_VCM_NONE                 0u
#define DADA_VCM_AK7316               1u /* Wide   (CCI0 M1, 7-bit 0x0C, 12-bit 0..4095) */
#define DADA_VCM_GT9764V              2u /* Tele3x (CCI1 M0, 7-bit 0x0C, 10-bit 0..1023) */

/* ---- OIS Definitions ---- */
#define DADA_OIS_NONE                 0u
#define DADA_OIS_AK7323_SSC           1u /* Wide: SSC/ADSP-owned APOIS (NEVER touch QUPv3_1 0xA8C000!) */
#define DADA_OIS_BU24619              2u /* Tele3x: Apps-direct on CCI1 M0 (7-bit 0x3C) */

#define DADA_OIS_MODE_OFF             0u
#define DADA_OIS_MODE_CENTERING       1u
#define DADA_OIS_MODE_STILL           2u
#define DADA_OIS_MODE_MOVIE           3u
#define DADA_OIS_MODE_FALLBACK_BYPASS 4u /* Blobs absent: non-fatal bypass */
#define DADA_OIS_MODE_SSC_MANAGED     5u /* Wide AK7323 managed by SSC/ADSP */

#define DADA_OIS_FW_BIT_PROG          (1u << 0)
#define DADA_OIS_FW_BIT_COEFF         (1u << 1)
#define DADA_OIS_FW_BIT_MEM           (1u << 2)
#define DADA_OIS_FW_ALL_MASK          (DADA_OIS_FW_BIT_PROG | DADA_OIS_FW_BIT_COEFF | DADA_OIS_FW_BIT_MEM)

/* ---- PM8550 SPMI Flash (0x1EE, SID 1, 0xEE00) Definitions ---- */
#define DADA_SPMI_CORE_PHYS           0x0C400000ULL
#define DADA_SPMI_CORE_SIZE           0x00003000u
#define DADA_SPMI_CNFG_PHYS           0x0C42D000ULL
#define DADA_SPMI_CNFG_SIZE           0x00004000u
#define DADA_SPMI_OBSRVR_PHYS         0x0C440000ULL
#define DADA_SPMI_CHNLS_PHYS          0x0C500000ULL

#define DADA_FLASH_PPID               0x01EEu /* SID 1, base 0xEE00 */
#define DADA_FLASH_MAX_CHANNELS       4u

#define DADA_FLASH_MODE_OFF           0u
#define DADA_FLASH_MODE_TORCH         1u
#define DADA_FLASH_MODE_FLASH         2u

/* Hard hardware safety limits verified against dada.dtb qcom,flash_led@ee00 */
#define DADA_FLASH_CH01_MAX_FLASH_MA  850u
#define DADA_FLASH_CH23_MAX_FLASH_MA  1500u
#define DADA_FLASH_CH01_MAX_TORCH_MA  100u
#define DADA_FLASH_CH23_MAX_TORCH_MA  500u
#define DADA_FLASH_CH01_MAX_MS        300u
#define DADA_FLASH_CH23_MAX_MS        1280u
#define DADA_FLASH_MIN_MS             10u

/*
 * Portable PM8550 Flash safety cap & step quantizer (12.5 mA / 10 ms resolution).
 * Returns 0 on success, -1 on invalid channel (>= 4) or mode (> DADA_FLASH_MODE_FLASH).
 */
static inline int DadaFlashClampParams(uint32_t channel, uint32_t mode,
                                       uint32_t current_ma, uint32_t duration_ms,
                                       uint32_t *out_current_ma, uint32_t *out_duration_ms) {
    if (channel >= DADA_FLASH_MAX_CHANNELS || mode > DADA_FLASH_MODE_FLASH) {
        return -1;
    }

    if (mode == DADA_FLASH_MODE_OFF) {
        if (out_current_ma) *out_current_ma = 0u;
        if (out_duration_ms) *out_duration_ms = 0u;
        return 0;
    }

    const uint32_t is_flash = (mode == DADA_FLASH_MODE_FLASH) ? 1u : 0u;
    const uint32_t max_ma = (channel < 2u)
                                ? (is_flash ? DADA_FLASH_CH01_MAX_FLASH_MA : DADA_FLASH_CH01_MAX_TORCH_MA)
                                : (is_flash ? DADA_FLASH_CH23_MAX_FLASH_MA : DADA_FLASH_CH23_MAX_TORCH_MA);
    const uint32_t max_ms = (channel < 2u) ? DADA_FLASH_CH01_MAX_MS : DADA_FLASH_CH23_MAX_MS;

    uint32_t ma = current_ma ? current_ma : (is_flash ? max_ma : (max_ma / 2u));
    if (ma > max_ma) ma = max_ma;

    uint32_t itarg_steps = (uint32_t)(((uint64_t)ma * 10ULL) / 125ULL);
    if (itarg_steps == 0u) itarg_steps = 1u;
    if (itarg_steps > 0x7Fu) itarg_steps = 0x7Fu;
    const uint32_t eff_ma = (itarg_steps * 125u) / 10u;

    uint32_t eff_ms = 0u;
    if (is_flash || duration_ms > 0u) {
        uint32_t ms = duration_ms ? duration_ms : max_ms;
        if (ms < DADA_FLASH_MIN_MS) ms = DADA_FLASH_MIN_MS;
        if (ms > max_ms) ms = max_ms;
        uint32_t tmr_steps = ms / 10u;
        if (tmr_steps == 0u) tmr_steps = 1u;
        if (tmr_steps > 128u) tmr_steps = 128u;
        eff_ms = tmr_steps * 10u;
    }

    if (out_current_ma) *out_current_ma = eff_ma;
    if (out_duration_ms) *out_duration_ms = eff_ms;
    return 0;
}

#ifdef _KERNEL_MODE

typedef struct _DADA_VCM_STATUS {
    ULONG    LensId;
    ULONG    Model;
    ULONG    Supported;
    ULONG    Initialized;
    UCHAR    SlaveAddress7Bit;
    UCHAR    Reserved[3];
    ULONG    MinDac;
    ULONG    MaxDac;
    ULONG    CurrentDac;
    ULONG    CciVersion;
    ULONG    CciIrq;
    NTSTATUS NtStatus;
} DADA_VCM_STATUS;

typedef struct _DADA_OIS_STATUS {
    ULONG    LensId;
    ULONG    Model;
    ULONG    Supported;
    ULONG    AppsDirect;
    ULONG    SscApoisManaged;
    ULONG    FwFoundMask;
    ULONG    FwLoaded;
    ULONG    FallbackActive;
    ULONG    Mode;
    UCHAR    SlaveAddress7Bit;
    UCHAR    Reserved[3];
    ULONG    ProgBytes;
    ULONG    CoeffBytes;
    ULONG    MemBytes;
    ULONG    CciVersion;
    ULONG    CciIrq;
    NTSTATUS NtStatus;
} DADA_OIS_STATUS;

typedef struct _DADA_FLASH_REQ {
    ULONG Mode;         /* DADA_FLASH_MODE_{OFF,TORCH,FLASH} */
    ULONG ChannelMask;  /* Bitmask bits [3:0] for flash_0..flash_3 (default 0x03 for switch_2) */
    ULONG CurrentMa;    /* Requested current per channel in mA (clamped to hard cap) */
    ULONG DurationMs;   /* Requested safety timer in ms (clamped to hard cap; 0=continuous torch) */
} DADA_FLASH_REQ;

typedef struct _DADA_FLASH_STATUS {
    ULONG    Initialized;
    ULONG    OwnershipOk;
    ULONG    SpmiOwner;
    ULONG    SpmiVersion;
    ULONG    Apid;
    UCHAR    PeriphType;
    UCHAR    PeriphSubtype;
    UCHAR    Status1;
    UCHAR    Status2;
    UCHAR    Status3;
    UCHAR    ActiveMask;
    UCHAR    SafetyClamped;
    UCHAR    Reserved;
    ULONG    Mode;
    ULONG    AppliedCurrentMa[DADA_FLASH_MAX_CHANNELS];
    ULONG    AppliedDurationMs[DADA_FLASH_MAX_CHANNELS];
    NTSTATUS NtStatus;
} DADA_FLASH_STATUS;

/* Lifecycle */
NTSTATUS DadaHwDevicesInit(_In_opt_ WDFDEVICE device);
VOID     DadaHwDevicesPowerDown(VOID);
VOID     DadaHwDevicesCleanup(VOID);

/* VCM API */
NTSTATUS DadaVcmProbeAndInit(_In_ ULONG lens_id, _Out_opt_ DADA_VCM_STATUS *out_status);
NTSTATUS DadaVcmSetPosition(_In_ ULONG lens_id, _In_ ULONG dac_pos, _Out_opt_ DADA_VCM_STATUS *out_status);
NTSTATUS DadaVcmParkAndStandby(_In_ ULONG lens_id);
VOID     DadaVcmGetStatus(_In_ ULONG lens_id, _Out_ DADA_VCM_STATUS *out_status);

/* OIS API */
NTSTATUS DadaOisInit(_In_ ULONG lens_id, _In_ BOOLEAN load_fw, _Out_opt_ DADA_OIS_STATUS *out_status);
NTSTATUS DadaOisSetMode(_In_ ULONG lens_id, _In_ ULONG mode, _Out_opt_ DADA_OIS_STATUS *out_status);
NTSTATUS DadaOisShutdown(_In_ ULONG lens_id);
VOID     DadaOisGetStatus(_In_ ULONG lens_id, _Out_ DADA_OIS_STATUS *out_status);

/* PM8550 SPMI Flash API */
NTSTATUS DadaFlashInit(_Out_opt_ DADA_FLASH_STATUS *out_status);
NTSTATUS DadaFlashSet(_In_ const DADA_FLASH_REQ *req, _Out_opt_ DADA_FLASH_STATUS *out_status);
NTSTATUS DadaFlashForceOff(VOID);
NTSTATUS DadaFlashGetStatus(_Out_ DADA_FLASH_STATUS *out_status);

#endif /* _KERNEL_MODE */

#ifdef __cplusplus
}
#endif

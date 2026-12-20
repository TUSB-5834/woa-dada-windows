/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once

#include <ntddk.h>
#include <wdf.h>
#include "abi.h"
#include "hfi_proto.h"

/* Xiaomi 15 (dada, SM8750) hardware ISP physical addresses (verified against live.dtb & v4l2-media.txt) */
#define DADA_GCC_PHYS                 0x00100000ULL
#define DADA_GCC_SIZE                 0x00100000u
#define DADA_CAMCC_PHYS               0x0ADE0000ULL
#define DADA_CAMCC_SIZE               0x00020000u
#define DADA_CAM_MCLKCC_PHYS          0x01760000ULL
#define DADA_CAM_MCLKCC_SIZE          0x00006000u
#define DADA_CPAS_PHYS                0x0AC04000ULL
#define DADA_CPAS_SIZE                0x00001000u
#define DADA_CAMNOC_NRT_PHYS          0x0AC62000ULL
#define DADA_CAMNOC_NRT_SIZE          0x00010000u
#define DADA_CAMNOC_RT_PHYS           0x0AD90000ULL
#define DADA_CAMNOC_RT_SIZE           0x00009000u
#define DADA_ICP0_CSR_PHYS            0x0AC06000ULL
#define DADA_ICP0_CSR_SIZE            0x00001000u
#define DADA_ICP0_IRQ_PHYS            0x0AC08000ULL
#define DADA_ICP0_IRQ_SIZE            0x00001000u
#define DADA_ICP1_CSR_PHYS            0x0AC16000ULL
#define DADA_ICP1_CSR_SIZE            0x00001000u
#define DADA_ICP1_IRQ_PHYS            0x0AC18000ULL
#define DADA_ICP1_IRQ_SIZE            0x00001000u
#define DADA_CCI0_PHYS                0x0AC7B000ULL
#define DADA_CCI0_SIZE                0x00001000u
#define DADA_CCI1_PHYS                0x0AC7C000ULL
#define DADA_CCI1_SIZE                0x00001000u
#define DADA_CSIPHY3_PHYS             0x0ADAF000ULL
#define DADA_CSIPHY3_SIZE             0x00002000u
#define DADA_CSID0_PHYS               0x0AD27000ULL
#define DADA_CSID0_SIZE               0x00003000u
#define DADA_TFE0_PHYS                0x0AC86000ULL
#define DADA_TFE0_SIZE                0x00010000u
#define DADA_MNOC_PHYS                0x01780000ULL
#define DADA_MNOC_SIZE                0x0005B800u
#define DADA_CAM_SF_TBU_PHYS          0x017D1000ULL
#define DADA_CAM_HF_TBU_PHYS          0x017D2000ULL
#define DADA_TBU_SIZE                 0x00001000u
#define DADA_CAM_CRM_PHYS             0x0ADCB000ULL
#define DADA_CAM_CRM_SIZE             0x00005000u
#define DADA_TLMM_PHYS                0x0F100000ULL
#define DADA_TLMM_SIZE                0x00100000u
#define DADA_APPS_SMMU_PHYS           0x15000000ULL
#define DADA_APPS_SMMU_SIZE           0x00002000u
#define DADA_RSC_DRV2_PHYS            0x16520000ULL
#define DADA_RSC_DRV2_SIZE            0x00003000u
#define DADA_CMD_DB_PHYS              0x81C60000ULL
#define DADA_CMD_DB_SIZE              0x00020000u

/* Dual ICP PAS & reserved firmware carveouts (inside UEFI Dada_Reserved_5) */
#define DADA_ICP0_PAS_ID              0x21u
#define DADA_ICP0_MEM_PHYS            0x9B300000ULL
#define DADA_ICP0_MEM_SIZE            0x00800000u

#define DADA_ICP1_PAS_ID              0x32u
#define DADA_ICP1_MEM_PHYS            0x9BB00000ULL
#define DADA_ICP1_MEM_SIZE            0x00800000u

/* CAMCC GDSC offsets relative to 0x0ADE0000 */
#define DADA_CAMCC_TITAN_TOP_GDSC     0x1134Cu
#define DADA_CAMCC_TFE0_GDSC          0x11004u
#define DADA_CAMCC_IPE0_GDSC          0x1017Cu
#define DADA_CAMCC_OFE_GDSC           0x100C8u

/* DADA_ISP_STREAM_FRAME_REPLY.Reserved HW ISP execution telemetry flags */
#define DADA_ISP_FRAME_HW_USE_OFE         0x00000001u
#define DADA_ISP_FRAME_HW_USE_IPE         0x00000002u
#define DADA_ISP_FRAME_HW_OFE_EXECUTED    0x00000004u
#define DADA_ISP_FRAME_HW_IPE_EXECUTED    0x00000008u
#define DADA_ISP_FRAME_HW_FLASH_SYNCED    0x00000010u
#define DADA_ISP_FRAME_HW_OIS_ACTIVE      0x00000020u

/* Ref-counted shared SM8750 top power & ICP/CAMNOC bus ownership (synchronized with sensor_bus) */
NTSTATUS DadaIspTopPowerAcquire(VOID);
VOID     DadaIspTopPowerRelease(VOID);
NTSTATUS DadaIspIcpBusAcquire(VOID);
VOID     DadaIspIcpBusRelease(VOID);

/* Kernel-side ISP operations */
VOID     DadaIspSetDevice(_In_opt_ WDFDEVICE device);
VOID     DadaIspFillSnapshot(_Out_ DADA_ISP_SNAPSHOT *out);
NTSTATUS DadaIspBootIcp(_In_ ULONG core_mask, _Out_ DADA_ISP_BOOT_REPLY *reply);
NTSTATUS DadaIspHfiPing(_In_ const DADA_ISP_PING_REQ *req, _Out_ DADA_ISP_PING_REPLY *reply);
NTSTATUS DadaIspShutdownIcp(_In_ ULONG core_mask, _Out_ DADA_ISP_BOOT_REPLY *reply);
NTSTATUS DadaIspProbeSensor(_In_ const DADA_ISP_SENSOR_REQ *req, _Out_ DADA_ISP_SENSOR_REPLY *reply);
NTSTATUS DadaIspCreateHandle(_In_ const DADA_ISP_HANDLE_REQ *req, _Out_ DADA_ISP_HANDLE_REPLY *reply);
NTSTATUS DadaIspCaptureRaw(_In_ const DADA_ISP_CAPTURE_REQ *req, _Out_ DADA_ISP_CAPTURE_REPLY *reply);
NTSTATUS DadaIspOfeConfig(_In_ const DADA_ISP_OFE_CONFIG_REQ *req, _Out_ DADA_ISP_OFE_CONFIG_REPLY *reply);
NTSTATUS DadaIspOfeFrame(_In_ const DADA_ISP_OFE_FRAME_REQ *req, _Out_ DADA_ISP_OFE_FRAME_REPLY *reply);
NTSTATUS DadaIspIpeFrame(_In_ const DADA_ISP_IPE_FRAME_REQ *req, _Out_ DADA_ISP_IPE_FRAME_REPLY *reply);
NTSTATUS DadaIspActuator(_In_ const DADA_ISP_ACTUATOR_REQ *req, _Out_ DADA_ISP_ACTUATOR_REPLY *reply);
NTSTATUS DadaIspFlash(_In_ const DADA_ISP_FLASH_REQ *req, _Out_ DADA_ISP_FLASH_REPLY *reply);
NTSTATUS DadaIsp3aCtrl(_In_ const DADA_ISP_3A_REQ *req, _Out_ DADA_ISP_3A_REPLY *reply);
NTSTATUS DadaIspStreamOpen(_In_opt_ WDFFILEOBJECT file_obj,
                           _In_ const DADA_ISP_STREAM_OPEN_REQ *req,
                           _Out_ DADA_ISP_STREAM_OPEN_REPLY *reply);
NTSTATUS DadaIspStreamFrame(_In_ const DADA_ISP_STREAM_FRAME_REQ *req,
                            _Out_writes_bytes_(out_bytes) PVOID out_buf,
                            _In_ ULONG out_bytes,
                            _Out_ ULONG *out_written);
NTSTATUS DadaIspStreamClose(_In_ const DADA_ISP_STREAM_CLOSE_REQ *req,
                            _Out_ DADA_ISP_STREAM_CLOSE_REPLY *reply);
VOID     DadaIspOnFileClose(_In_opt_ WDFFILEOBJECT file_obj);
VOID     DadaIspPowerDown(VOID);
VOID     DadaIspCleanupAll(VOID);

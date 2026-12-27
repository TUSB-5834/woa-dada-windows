/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Portable Qualcomm SM8750 (Titan 980 / ICP v2.1) HFI, CSR, ELF PAS validation,
 * and Xiaomi 15 sensor CCI packet core.
 *
 * Every CSR offset and HFI struct layout below is verified directly against
 * Xiaomi 15 stock CAMERA_ICP.elf (CICP.FW.8.0-00002) and CAMERA_ICP_1.elf
 * (CICP.FW.8.0-00002.2) DWARF debug info and Xtensa L32R literal pools.
 */
#pragma once

#include <stdint.h>
#include <stddef.h>

/* ---- ICP v2.1 Host CSR offsets (relative to 0x0AC06000 / 0x0AC16000) ---- */
#define ICP_CSR_CORE_CFG              0x000u  /* Power-resume core config (0x10) */
#define ICP_CSR_STANDBY_CTL           0x004u  /* Power-resume standby/wakeup ctrl (0x200) */
#define ICP_CSR_CORE_STATUS           0x00Cu  /* Core idle/WFI status (bit 7 = 0x80) */
#define ICP_CSR_NOC_QOS               0x010u  /* DT qos-val (0x808) */
#define ICP_CSR_HFI_VERSION           0x024u  /* Firmware writes 0x01000100 */
#define ICP_CSR_HOST_INIT_REQ         0x028u  /* Host writes 1 after setting shared mem/qtbl */
#define ICP_CSR_ICP_INIT_RESP         0x02Cu  /* Firmware writes non-zero when HFI ready */
#define ICP_CSR_SHARED_MEM_ADDR       0x030u  /* 32-bit IOVA of HFI shared region */
#define ICP_CSR_SHARED_MEM_SIZE       0x034u  /* Byte size of HFI shared region */
#define ICP_CSR_QTBL_OFFSET           0x038u  /* Offset of HFI_QUEUE_TABLE_HEADER_TYPE */
#define ICP_CSR_UNCACHED_MEM_ADDR     0x03Cu
#define ICP_CSR_UNCACHED_MEM_SIZE     0x040u
#define ICP_CSR_API_VERSION           0x044u  /* Firmware writes 0x03000016 */
#define ICP_CSR_SFR_BUF_ADDR          0x048u  /* 32-bit IOVA of HFI_SFR_STRUCT_TYPE */
#define ICP_CSR_QDSS_ADDR             0x04Cu
#define ICP_CSR_QDSS_SIZE             0x050u
#define ICP_CSR_UNCACHED_COMB_ADDR    0x064u
#define ICP_CSR_UNCACHED_COMB_SIZE    0x068u
#define ICP_CSR_DEVICE_COMB_ADDR      0x06Cu
#define ICP_CSR_DEVICE_COMB_SIZE      0x070u
#define ICP_CSR_OB_IRQ_MASK           0x200u  /* ICP v2.1 (SM8750) outbound IRQ mask (0x14 = WDT_BITE_WS0 | ICP2HOSTINT) */
#define ICP_CSR_OB_IRQ_CLEAR          0x204u
#define ICP_CSR_OB_IRQ_SET            0x208u
#define ICP_CSR_OB_IRQ_STATUS         0x20Cu
#define ICP_CSR_OB_IRQ_CMD            0x210u
#define ICP_CSR_HOST2ICPINT           0x300u  /* ICP v2.1 (SM8750) Host -> ICP doorbell (write 1) */
#define ICP_CSR_PFAULT_INFO           0x400u  /* ICP v2.1 page-fault diagnostic */
#define ICP_CSR_HOST_INT_EN           ICP_CSR_OB_IRQ_MASK

#define ICP_V2_1_OB_IRQ_ENABLE_BITS   0x14u   /* ICP_V2_WDT_BITE_WS0 (1<<4) | ICP_V2_ICP2HOSTINT (1<<2) */
#define ICP_V2_1_IRQ_CLEAR_CMD        0x02u

#define ICP_EXPECTED_HFI_VERSION      0x01000100u
#define ICP_EXPECTED_API_VERSION      0x03000016u

/* ---- HFI Queue Constants (verified against SM8750 hfi.c & hfi_reg.h) ---- */
#define DADA_HFI_QTBL_VERSION         0xFFFFFFFFu
#define DADA_HFI_NUM_QUEUES           3u      /* 0: Host->ICP Cmd, 1: ICP->Host Msg, 2: Debug */
#define DADA_HFI_Q_CMD_INDEX          0u
#define DADA_HFI_Q_MSG_INDEX          1u
#define DADA_HFI_Q_DBG_INDEX          2u
#define DADA_HFI_Q_STATUS_ACTIVE      1u

#define DADA_HFI_QTYPE_CMD            0x00000000u /* Q_CMD = 0 */
#define DADA_HFI_QTYPE_MSG            0x00000001u /* Q_MSG = 1 */
#define DADA_HFI_QTYPE_DBG            0x00000002u /* Q_DBG = 2 */

#define DADA_HFI_CMD_Q_BYTES          0x4000u  /* 16 KiB ring */
#define DADA_HFI_MSG_Q_BYTES          0x4000u  /* 16 KiB ring */
#define DADA_HFI_DBG_Q_BYTES          0x19000u /* 100 KiB ring (ICP_DBG_Q_SIZE_IN_BYTES) */
#define DADA_HFI_SFR_BYTES            0x1000u  /* 4 KiB SFR buffer */
#define DADA_HFI_SEC_HEAP_BYTES       0x100000u /* 1 MiB secondary heap (ICP_SEC_HEAP_SIZE_IN_BYTES) */

/* ---- HFI Packet Types (verified against CAMERA_ICP.elf literal pools & live ICP0/ICP1) ---- */
/* Domain 0 (ICP System): CMD = 0x00010000 + n, MSG = 0x00020000 + n */
#define DADA_HFI_CMD_SYS_INIT                 0x00010001u
#define DADA_HFI_CMD_SYS_PC_PREP              0x00010002u
#define DADA_HFI_CMD_SYS_SET_PROPERTY         0x00010003u
#define DADA_HFI_CMD_SYS_GET_PROPERTY         0x00010004u
#define DADA_HFI_CMD_SYS_PING                 0x00010005u
#define DADA_HFI_CMD_SYS_RESET                0x00010006u
#define DADA_HFI_CMD_SYS_IDLE                 0x00010007u

/* Domain 1 (IPE/BPS on ICP0): CMD = 0x01010000 + n, MSG = 0x01020000 + n */
#define DADA_HFI_CMD_IPEBPS_CREATE_HANDLE     0x01010008u
#define DADA_HFI_CMD_IPEBPS_ASYNC_CMD_DIRECT  0x0101000Au
#define DADA_HFI_CMD_IPEBPS_ASYNC_CMD_INDIRECT 0x0101000Eu

/* Domain 4 (OFE on ICP1): CMD = 0x04010000 + n, MSG = 0x04020000 + n */
#define DADA_HFI_CMD_OFE_CREATE_HANDLE        0x04010008u
#define DADA_HFI_CMD_OFE_ASYNC_CMD_DIRECT     0x0401000Au
#define DADA_HFI_CMD_OFE_ASYNC_CMD_INDIRECT   0x0401000Eu

/* Domain 1 (IPE/BPS on ICP0) Handle Types (verified against SM8750 hfi_session_defs.h) */
#define DADA_HFI_HANDLE_TYPE_BPS              0x00000001u
#define DADA_HFI_HANDLE_TYPE_RT               0x00000002u /* IPE_RT */
#define DADA_HFI_HANDLE_TYPE_NRT              0x00000003u /* IPE_NON_RT */
#define DADA_HFI_HANDLE_TYPE_SRT              0x00000004u /* IPE_SEMI_RT */
#define DADA_HFI_HANDLE_TYPE_BPS_RT           0x00000005u
#define DADA_HFI_HANDLE_TYPE_BPS_SRT          0x00000006u

/* Domain 4 (OFE on ICP1) Handle Types (verified against SM8750 hfi_session_defs.h & CAMERA_ICP_1) */
#define DADA_HFI_OFE_HANDLE_TYPE_RT           0x00000001u /* OFE_RT */
#define DADA_HFI_OFE_HANDLE_TYPE_NRT          0x00000002u /* OFE_NON_RT */
#define DADA_HFI_OFE_HANDLE_TYPE_SRT          0x00000003u /* OFE_SEMI_RT */

/* Domain 4 (OFE) Async Command Opcodes */
#define DADA_HFI_OFE_OPCODE_CONFIG_IO         0x00000001u
#define DADA_HFI_OFE_OPCODE_FRAME_PROCESS     0x00000002u
#define DADA_HFI_OFE_OPCODE_ABORT             0x00000003u
#define DADA_HFI_OFE_OPCODE_DESTROY           0x00000004u

/* System Property IDs & Debug Levels (verified against SM8750 hfi_sys_defs.h & CAMERA_ICP*.elf) */
#define DADA_HFI_PROP_SYS_DEBUG_CFG           0x00000001u
#define DADA_HFI_PROP_SYS_UBWC_CONFIG         0x00000002u
#define DADA_HFI_PROP_SYS_IPE_BPS_PC          0x00000005u
#define DADA_HFI_PROP_SYS_UBWC_CONFIG_EX      0x00000009u
#define DADA_HFI_PROP_SYS_OFE_PC              0x0000000Cu
#define DADA_HFI_PROP_SYS_MEM_REGIONS         0x0000000Eu /* HFI_PROPERTY_SYSTEM_MEM_REGIONS */
/* Run 19: SYS_PING client_data tag used as a FIFO barrier after the SET_PROPERTY batch
 * ("DADAPRO" in the upper 7 bytes, core index in the low byte). */
#define DADA_HFI_PROP_BARRIER_TAG             0x4441444150524F00ULL
#define DADA_HFI_MEM_REGION_ID_SYNX_HWMUTEX   1u
#define DADA_HFI_MEM_REGION_ID_ATOMIC_HWMUTEX 2u
#define DADA_HFI_MEM_REGION_ID_GLOBAL_COUNTER 3u
#define DADA_HFI_MEM_REGION_ID_LLCC_REGISTER  4u
#define DADA_HFI_MEM_REGION_TYPE_DEVICE       2u
#define DADA_HFI_DEBUG_LVL_ALL                0x0000003Fu /* LOW|MED|HIGH|ERR|FATAL|PERF */
#define DADA_HFI_DEBUG_MODE_QUEUE             0x00000001u

/* Domain 1 (BPS & IPE on ICP0) Async Command Opcodes (verified against CAMERA_ICP.elf
 * ProcessAsyncCommand jump table at .rodata 0x005694: 1..4 = BPS, 5..8 = IPE) */
#define DADA_HFI_BPS_OPCODE_CONFIG_IO         0x00000001u
#define DADA_HFI_BPS_OPCODE_FRAME_PROCESS     0x00000002u
#define DADA_HFI_BPS_OPCODE_ABORT             0x00000003u
#define DADA_HFI_BPS_OPCODE_DESTROY           0x00000004u

#define DADA_HFI_IPE_OPCODE_CONFIG_IO         0x00000005u
#define DADA_HFI_IPE_OPCODE_FRAME_PROCESS     0x00000006u
#define DADA_HFI_IPE_OPCODE_ABORT             0x00000007u
#define DADA_HFI_IPE_OPCODE_DESTROY           0x00000008u

#define DADA_IPE_MAX_IMAGES                   73u
#define DADA_IPE_MAX_BATCH                    16u
#define DADA_IPE_MAX_PASSES                   7u
#define DADA_IPE_SLOUT_MAX_PORTS              43u
#define DADA_IPE_IMG_IN_FULL                  0u  /* IPE_INPUT_IMAGE_FULL */
#define DADA_IPE_IMG_IN_DS_4                  1u  /* OUTSIDE_INPUT_DS_4 */
#define DADA_IPE_IMG_IN_DS_16                 2u  /* OUTSIDE_INPUT_DS_16 */
#define DADA_IPE_IMG_IN_DS_64                 3u  /* OUTSIDE_INPUT_DS_64 */
#define DADA_IPE_IMG_IN_REF                   4u  /* OUTSIDE_INPUT_REF */
#define DADA_IPE_IMG_IN_REF_DS_4              5u  /* OUTSIDE_INPUT_REF_DS_4 */
#define DADA_IPE_IMG_IN_REF_DS_16             6u  /* OUTSIDE_INPUT_REF_DS_16 */
#define DADA_IPE_IMG_IN_REF_DS_64             7u  /* OUTSIDE_INPUT_REF_DS_64 */
#define DADA_IPE_IMG_OUT_DISPLAY              8u  /* IPE_OUTPUT_IMAGE_DISPLAY */
#define DADA_IPE_IMG_OUT_VIDEO                9u  /* IPE_OUTPUT_IMAGE_VIDEO */
#define DADA_IPE_IMG_OUT_REF                  10u /* IPE_OUTPUT_IMAGE_FULL_REF */
#define DADA_IPE_IMG_OUT_REF_DS_4             11u /* IPE_OUTPUT_REF_DS_4 */
#define DADA_IPE_IMG_OUT_REF_DS_16            12u /* IPE_OUTPUT_REF_DS_16 */
#define DADA_IPE_IMG_OUT_REF_DS_64            13u /* IPE_OUTPUT_REF_DS_64 */
#define DADA_IPE_IMG_SCRATCH                  16u /* IPE_INPUT_OUTPUT_SCRATCHBUFFER */
#define DADA_IPE_STRIPE_PORT_MAIN_FETCH       0u  /* IPE_MAIN_FETCH */
#define DADA_IPE_STRIPE_PORT_DISP_OUT         21u /* IPE_DISP_OUT */
#define DADA_IPE_STRIPE_PORT_VIDEO_OUT        22u /* IPE_VIDEO_OUT */
#define DADA_IPE_SLOUT_FMT_IDX_VIDEO          0u  /* IPE_OUTPUT_VIDEO */
#define DADA_IPE_SLOUT_FMT_IDX_DISPLAY        1u  /* IPE_OUTPUT_DISPLAY */
#define DADA_IPE_OPMODE_RT                    0u
#define DADA_IPE_OPMODE_NRT                   1u
#define DADA_IPE_OPMODE_SRT                   2u
#define DADA_IPE_TOPOLOGY_DEFAULT             0u
#define DADA_IPE_TOPOLOGY_NO_NPS_LTM          3u  /* CAMERA_ICP.elf _IpeTopologyType enum: 3 (NO_NPS_LTM) */
#define DADA_IPE_TOPOLOGY_NPS_ONLY            5u  /* CAMERA_ICP.elf _IpeTopologyType enum: 5 (MAX=9) */
#define DADA_IPE_TOPOLOGY_MAX                 9u
#define DADA_IPE_IQ_SETTINGS_BYTES            0x1BACu
#define DADA_IPE_ICA_GEO_PARAMS_BYTES         0x0260u

/* Image formats (shared IPE/OFE HFI enum IDs verified against CAMERA_ICP.mdt 0x4fb8 / 0x103d4400) */
#define DADA_OFE_FMT_MIPI_10                  2u
#define DADA_OFE_FMT_PD_10                    10u
#define DADA_OFE_FMT_LINEAR_PLAIN_8           11u
#define DADA_OFE_FMT_UBWC_TP_10               14u
#define DADA_OFE_FMT_UBWC_NV_12               15u
#define DADA_OFE_FMT_UBWC_NV12_4R             16u
#define DADA_OFE_FMT_UBWC_P010                17u
#define DADA_OFE_FMT_LINEAR_TP_10             18u
#define DADA_OFE_FMT_LINEAR_P010              19u
#define DADA_OFE_FMT_LINEAR_NV12              20u
#define DADA_OFE_FMT_LINEAR_PLAIN_16          21u
#define DADA_OFE_FMT_ARGB_16_16_16_16         28u /* 0x1c: required by CAMERA_ICP 0x527cf for IPE_OUTPUT_REF_DS_4/16/64 */

/* Default SM8750 dada.dtb UBWC static config values for IPE0 (ICP0) and OFE (ICP1) */
#define DADA_SM8750_UBWC_FETCH_CFG            0x0003F083u
#define DADA_SM8750_UBWC_WRITE_CFG            0x0001620Fu

/* Titan980 (SM8750) CAMERA_ICP.elf & CAMERA_ICP_1.elf both set chipInfo.addressExtnEnabled (+0x8C) = 1:
 * Every image/scratch FrameBufferPtr (buf_ptr[]) is encoded as PA >> 8 (256-byte granularity), while
 * CPU/CDM addresses (strip_lib_out_addr, iq_settings_addr, aux1_addr, cdm_buf_addr) remain unshifted. */
#define DADA_HFI_ADDR_EXTN_SHIFT              8u
#define DADA_HFI_ADDR_EXTN_ALIGN              (1u << DADA_HFI_ADDR_EXTN_SHIFT)

/* OFE Image Formats & Ports (verified against CAMERA_ICP_1.b08 .rodata tables 0x4418..0x4570) */
#define DADA_OFE_MAX_PASSES                   10u
#define DADA_OFE_MAX_BATCH                    16u
#define DADA_OFE_MAX_IN_PORTS                 14u
#define DADA_OFE_MAX_OUT_PORTS                23u
#define DADA_OFE_MAX_PLANES                   3u
#define DADA_OFE_IN_PORT_FE0                  0u
#define DADA_OFE_OUT_PORT_VIDEO_FULL          0u
#define DADA_OFE_OUT_PORT_DISPLAY_FULL        1u
#define DADA_OFE_OPMODE_RT                    0u  /* OFE_REAL_TIME_STREAM */
#define DADA_OFE_OPMODE_SRT                   1u  /* OFE_SEMI_REAL_TIME_STREAM */
#define DADA_OFE_OPMODE_NRT                   2u  /* OFE_NON_REAL_TIME_STREAM */

/* SHARED_MEM sub-allocations inside 704 KiB [0x140000..0x1F0000)
 * Note: cdm_buf (>= 512 KiB) is allocated in a dedicated <4 GiB contiguous DMA buffer
 * outside SHARED_MEM so HangDump (107 KiB) + CDM BL never overflow and 0x50000..0x90000 is free. */
#define DADA_OFE_SHMEM_CONFIG_IO_OFF          0x00000u /* 41,456 B (64 KiB slot) */
#define DADA_OFE_SHMEM_FRAME_PROC_OFF         0x10000u /* 255,144 B (256 KiB slot -> ends 0x4E4A8) */
#define DADA_OFE_SHMEM_SLOUT_OFF              0x90000u /* 64 KiB Striping Library output */
#define DADA_OFE_SHMEM_SLOUT_BYTES            0x10000u
#define DADA_OFE_SHMEM_AUX_OFF                0xA0000u /* 64 KiB aux / CDM program array */
#define DADA_OFE_SHMEM_AUX_BYTES              0x10000u

#define DADA_HW_MAX_STRIPE_WIDTH              4096u
#define DADA_OFE_MAX_STRIPE_WIDTH             448u   /* CAMERA_ICP_1.elf OfeCoreInfo980v1.lineBufferSize (0x1C0) */
#define DADA_IPE_MIN_STRIPE_WIDTH             30u    /* CAMERA_ICP.elf ipeicaconfigurator.c:687..690 */
#define DADA_IPE_MAX_STRIPE_WIDTH             336u   /* CAMERA_ICP.elf ipeicaconfigurator.c:693..695 & IpeCoreInfo980v1 (0x150) */
#define DADA_OFE_SLOUT_HEADER_BYTES           1500u  /* 0x05DC (_OFE_StripingLibOutput) */
#define DADA_OFE_SLOUT_STRIPE_OFFSET          1500u  /* +0x5DC */
#define DADA_OFE_SLOUT_STRIPE_STRIDE          1752u  /* 0x06D8 (_Ofe_StripingLibOutPerStripe, CAMERA_ICP_1.elf DWARF) */
#define DADA_OFE_SLOUT_MAX_STRIPES            32u    /* 1500 + 32*1752 = 57,564 B < 64 KiB (covers up to 14,336 px) */
#define DADA_IPE_SLOUT_MAX_STRIPES            32u    /* covers up to 10,752 px (8K=23 stripes, 50MP=25 stripes) */

#define DADA_OFE_SHMEM_IQ_OFF                 DADA_OFE_SHMEM_AUX_OFF /* 0xA0000: 64 KiB _OfePassIQSettings slot */
#define DADA_OFE_IQ_SETTINGS_BYTES            0x0290u /* 656 B (_OfePassIQSettings, CAMERA_ICP_1.elf DWARF) */
/* Host external CDM staging sub-region inside the unused upper slice of the 64 KiB IQ/AUX slot
 * ([0x0000..0x028F] holds _OfePassIQSettings; [0x1000..0x2000) holds _CDMProgramArray + CDM 1.1 stream). */
#define DADA_OFE_HOST_CDM_IN_IQ_OFF           0x1000u
#define DADA_OFE_HOST_CDM_PAYLOAD_OFF         0x0040u /* 64-byte aligned CDM command payload offset */
#define DADA_OFE_HOST_CDM_TOTAL_BYTES         0x1000u /* 4 KiB host CDM sub-region */

/* Titan CDM 1.1 command IDs (CAMERA_ICP_1.elf DWARF cdmpayload.h CDM_CMD_ID) */
#define DADA_CDM_CMD_DMI                      1u
#define DADA_CDM_CMD_REG_CONT                 3u
#define DADA_CDM_CMD_REG_RANDOM               4u
#define DADA_CDM_CMD_BUF_INDIRECT             5u
#define DADA_CDM_CMD_GEN_IRQ                  6u
#define DADA_CDM_CMD_WAIT_EVENT               7u
#define DADA_CDM_CMD_CHANGE_BASE              8u
#define DADA_CDM_CMD_WAIT_COMP_EVENT          12u
#define DADA_CDM_CMD_CLEAR_COMP_EVENT         13u

/* _OfeProgramType values (CAMERA_ICP_1.elf DWARF ofe_data.h:140 & AddBLs @ 0x0002bd9c) */
#define DADA_HFI_CDM_PROG_TYPE_CONV21_LUT     0u
#define DADA_HFI_CDM_PROG_TYPE_GENERIC        24u     /* PROGRAM_TYPE_GENERIC (non-LUT register writes) */
#define DADA_HFI_CDM_PROG_TYPE_SKIP           255u    /* PROGRAM_TYPE_SKIP */

/* Titan980 OFE MAIN / ANCHOR hardware register bases (CAMERA_ICP_1.elf ClcListOfe, instBaseAddrs_Crc, ofeSwiOffsets) */
#define DADA_OFE_REG_MAIN_DEMUX_BASE          0x003C60u /* +0x00 cfg, +0x08..+0x0C (2 regs) */
#define DADA_OFE_REG_MAIN_COLOR_XFORM_BASE    0x004F60u /* +0x00 cfg, +0x08..+0x4C (18 regs) */
#define DADA_OFE_REG_CRC_VID_FULL_Y_BASE      0x005F60u /* instBaseAddrs_Crc[14] (OFE_CRC_VID_FULL_Y) */
#define DADA_OFE_REG_CRC_VID_FULL_C_BASE      0x006160u /* instBaseAddrs_Crc[15] (OFE_CRC_VID_FULL_C) */
#define DADA_OFE_REG_CRC_DISP_FULL_Y_BASE     0x006B60u /* instBaseAddrs_Crc[16] (OFE_CRC_DISP_FULL_Y) */
#define DADA_OFE_REG_CRC_DISP_FULL_C_BASE     0x006D60u /* instBaseAddrs_Crc[17] (OFE_CRC_DISP_FULL_C) */
#define DADA_OFE_REG_MAIN_CONV21_BASE         0x009A60u /* +0x00 cfg, +0x08..+0x10 (3 regs) */
#define DADA_OFE_REG_ANCHOR_WB_GAIN_BASE      0x00D860u /* +0x00 cfg, +0x08..+0x28 (9 regs) */
#define DADA_OFE_REG_ANCHOR_DEMOSAIC_BASE     0x00DC60u /* +0x00 cfg, +0x08, +0x10..+0x14 */
#define DADA_OFE_REG_HDR_CSTR2Y_BASE          0x011E60u /* HDR_Anchor_CSTR2Y: +0x00 cfg, +0x08..+0x4C (18 regs) */
#define DADA_OFE_REG_HDR_CSTY2R_BASE          0x013860u /* HDR_Anchor_CSTY2R: +0x00 cfg, +0x08..+0x4C (18 regs) */

/* OFE CRCv13 per-instance register offsets (decoded from CrcAddPassParamsV13 @ 0x04400228) */
#define DADA_OFE_CRC_OFF_MODULE_CFG           0x00u
#define DADA_OFE_CRC_OFF_CH0_ROUND_CFG        0x10u
#define DADA_OFE_CRC_OFF_CH0_CLAMP_MIN        0x14u
#define DADA_OFE_CRC_OFF_CH1_ROUND_CFG        0x18u
#define DADA_OFE_CRC_OFF_CH1_CLAMP_MIN        0x1Cu
#define DADA_OFE_CRC_OFF_CH2_ROUND_CFG        0x20u
#define DADA_OFE_CRC_OFF_CH2_CLAMP_MIN        0x24u
#define DADA_OFE_CRC_OFF_CH0_CLAMP_MAX        0x28u
#define DADA_OFE_CRC_OFF_CH1_CLAMP_MAX        0x2Cu
#define DADA_OFE_CRC_OFF_CH2_CLAMP_MAX        0x30u
/* OFE_OFE_0_TOP_CORE_CFG_0 (0x0005A8) FE0_UNPACK_MODE[4:0] top-level pipeline input class
 * (verified against libcamxofehwl.so GetTopCoreConfig0_980 @ 0x6CC28..0x6D0C4):
 *   0 = RAW / Bayer (MIPI_10 / PD_10 / PLAIN_16 / PLAIN_8 — FE0 DMA unpacker 0x9E8 is set by FW from CONFIG_IO)
 *   1 = YUV (NV12 / P010 / TP10)
 *   2 = RGB
 *   8 = ARGB */
#define DADA_OFE_TOP_FE0_MODE_RAW             0u
#define DADA_OFE_TOP_FE0_MODE_YUV             1u
#define DADA_OFE_TOP_FE0_MODE_RGB             2u
#define DADA_OFE_TOP_FE0_MODE_ARGB            8u
#define DADA_OFE_UNPACK_PLAIN_8               1u
#define DADA_OFE_UNPACK_PLAIN_16_10           2u
#define DADA_OFE_UNPACK_TP_10                 11u
#define DADA_OFE_UNPACK_MIPI_8                12u
#define DADA_OFE_UNPACK_MIPI_10               13u /* UNPACKER_MODE_MIPI_10 (FE0 DMA 0x9E8, set by FW) */
#define DADA_OFE_UNPACK_MIPI_12               14u
#define DADA_OFE_UNPACK_MIPI_14               15u
#define DADA_OFE_UNPACK_PLAIN_16_16           16u
#define DADA_OFE_TOP_CFG0_MUX_RGB_OUT         (1u << 13)
#define DADA_OFE_TOP_CFG0_MUX_ANR_SRC_SEL     (1u << 14)
#define DADA_OFE_TOP_CFG0_DISP_DS4_R2PD_DIS   (1u << 17)
#define DADA_OFE_TOP_CFG0_VID_DS4_R2PD_DIS    (1u << 18)

/* IPE0 (ICP0) SHARED_MEM sub-allocations inside 704 KiB [0x140000..0x1F0000) */
#define DADA_IPE_SHMEM_CONFIG_IO_OFF          0x00000u /* 14,264 B (64 KiB slot) */
#define DADA_IPE_SHMEM_FRAME_PROC_OFF         0x10000u /* 69,592 B (128 KiB slot) */
#define DADA_IPE_SHMEM_SLOUT_OFF              0x30000u /* 128 KiB MultiFrame + up to 32 stripes (89,880 B) */
#define DADA_IPE_SHMEM_SLOUT_BYTES            0x20000u
#define DADA_IPE_SHMEM_IQ_OFF                 0x50000u /* 7,084 B IpeIQSettings (64 KiB slot -> ends 0x60000 <= 0xB0000) */
#define DADA_IPE_SHMEM_IQ_BYTES               0x10000u
#define DADA_ISP_CDM_BUF_BYTES                0x100000u  /* Default dedicated 1 MiB <4 GiB CDM + HangDump DMA buffer (OFE CONFIG_IO requests 1 MiB) */
#define DADA_ISP_CDM_BUF_MAX_BYTES            0x400000u  /* 4 MiB upper cap for dynamically sized CDM buffers */
#define DADA_IPE_SCRATCH_MIN_BYTES            0x10000u   /* 64 KiB floor when IPE_CONFIG_IO reports 0 */
#define DADA_IPE_SCRATCH_MAX_BYTES            0x8000000u /* 128 MiB upper cap for dedicated IPE scratch DMA buffer */

#define DADA_HFI_MSG_SYS_INIT_DONE            0x00020001u
#define DADA_HFI_MSG_SYS_PC_PREP_DONE         0x00020002u
#define DADA_HFI_MSG_SYS_DEBUG                0x00020003u
#define DADA_HFI_MSG_SYS_IDLE                 0x00020004u
#define DADA_HFI_MSG_SYS_PROPERTY_INFO        0x00020005u
#define DADA_HFI_MSG_SYS_PING_ACK             0x00020006u
#define DADA_HFI_MSG_SYS_RESET_ACK            0x00020007u
#define DADA_HFI_MSG_SYS_EVENT_NOTIFY         0x00020008u

#define DADA_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK      0x01020008u
#define DADA_HFI_MSG_IPEBPS_ASYNC_CMD_ACK          0x0102000Au
#define DADA_HFI_MSG_IPEBPS_ASYNC_CMD_INDIRECT_ACK 0x0102000Eu
#define DADA_HFI_MSG_OFE_CREATE_HANDLE_ACK         0x04020008u
#define DADA_HFI_MSG_OFE_ASYNC_CMD_ACK             0x0402000Au
#define DADA_HFI_MSG_OFE_ASYNC_CMD_INDIRECT_ACK    0x0402000Eu

#pragma pack(push, 1)

/* Exact match to CAMERA_ICP.elf DWARF: HFI_QUEUE_TABLE_HEADER_TYPE (size = 0x18) */
typedef struct _DADA_HFI_QTBL_HDR {
    uint32_t qtbl_version;
    uint32_t qtbl_size;
    uint32_t qtbl_qhdr0_offset;
    uint32_t qtbl_qhdr_size;
    uint32_t qtbl_num_q;
    uint32_t qtbl_num_active_q;
} DADA_HFI_QTBL_HDR;

/* Exact match to CAMERA_ICP.elf DWARF: HFI_QUEUE_HEADER_TYPE (size = 0x03BC, 64B cache-line padded) */
typedef struct _DADA_HFI_Q_HDR {
    uint32_t padding0[15];
    uint32_t qhdr_status;        /* +0x003C */
    uint32_t padding1[15];
    uint32_t qhdr_start_addr;    /* +0x007C */
    uint32_t padding2[15];
    uint32_t qhdr_type;          /* +0x00BC */
    uint32_t padding3[15];
    uint32_t qhdr_q_size;        /* +0x00FC */
    uint32_t padding4[15];
    uint32_t qhdr_pkt_size;      /* +0x013C (0 = variable-size packets) */
    uint32_t padding5[15];
    uint32_t qhdr_pkt_drop_cnt;  /* +0x017C */
    uint32_t padding6[15];
    uint32_t qhdr_rx_wm;         /* +0x01BC */
    uint32_t padding7[15];
    uint32_t qhdr_tx_wm;         /* +0x01FC */
    uint32_t padding8[15];
    uint32_t qhdr_rx_req;        /* +0x023C */
    uint32_t padding9[15];
    uint32_t qhdr_tx_req;        /* +0x027C */
    uint32_t padding10[15];
    uint32_t qhdr_rx_irq_status; /* +0x02BC */
    uint32_t padding11[15];
    uint32_t qhdr_tx_irq_status; /* +0x02FC */
    uint32_t padding12[15];
    uint32_t qhdr_read_idx;      /* +0x033C (in 32-bit words) */
    uint32_t padding13[15];
    uint32_t qhdr_write_idx;     /* +0x037C (in 32-bit words) */
    uint32_t padding14[15];
} DADA_HFI_Q_HDR;

typedef struct _DADA_HFI_PKT_SYS_INIT {
    uint32_t size;
    uint32_t packet_type;
} DADA_HFI_PKT_SYS_INIT;

typedef struct _DADA_HFI_PKT_SYS_INIT_DONE {
    uint32_t size;
    uint32_t packet_type;
    uint32_t error_type;
    uint32_t num_properties;
    uint32_t property_data[1];
} DADA_HFI_PKT_SYS_INIT_DONE;

typedef struct _DADA_HFI_PKT_SYS_PING {
    uint32_t size;
    uint32_t packet_type;
    uint64_t client_data;
} DADA_HFI_PKT_SYS_PING;

typedef struct _DADA_HFI_PKT_SYS_PING_ACK {
    uint32_t size;
    uint32_t packet_type;
    uint64_t client_data;
} DADA_HFI_PKT_SYS_PING_ACK;

typedef struct _DADA_HFI_PKT_SYS_RESET {
    uint32_t size;
    uint32_t packet_type;
    uint64_t client_data;
} DADA_HFI_PKT_SYS_RESET;

typedef struct _DADA_HFI_PKT_SET_DEBUG_CFG {
    uint32_t size;
    uint32_t packet_type;
    uint32_t num_prop;
    uint32_t prop_id;
    uint32_t debug_lvl;
    uint32_t debug_mode;
} DADA_HFI_PKT_SET_DEBUG_CFG;

/* Verified against CAMERA_ICP_1.elf DWARF: HFI_UBWC_CONFIG_TYPE_EX (24 B payload, 40 B total packet) */
typedef struct _DADA_HFI_PKT_SET_UBWC_CFG_EX {
    uint32_t size;
    uint32_t packet_type;
    uint32_t num_prop;
    uint32_t prop_id;
    uint32_t bps_fetch_cfg;
    uint32_t bps_write_cfg;
    uint32_t ipe_fetch_cfg;
    uint32_t ipe_write_cfg;
    uint32_t ofe_fetch_cfg;
    uint32_t ofe_write_cfg;
} DADA_HFI_PKT_SET_UBWC_CFG_EX;

/* Verified against SM8750 camera.ko cam_icp_mgr_send_memory_region_info (0x131134) &
 * CAMERA_ICP_1.elf DWARF FwMemRegion (<0x17c50>, 20 B each) + HFI_PROPERTY_CONFIG_MEM_REGIONS (<0x6448f>):
 * 16 B HFI header + 4 B num_valid_regions + 4 * 20 B regions = 100 B (0x64). */
typedef struct _DADA_HFI_FW_MEM_REGION {
    uint32_t id;
    uint32_t type;
    uint32_t v_addr_lo;
    uint32_t v_addr_hi;
    uint32_t size;
} DADA_HFI_FW_MEM_REGION;

typedef struct _DADA_HFI_PKT_SET_MEM_REGIONS {
    uint32_t size;
    uint32_t packet_type;
    uint32_t num_prop;
    uint32_t prop_id;
    uint32_t num_valid_regions;
    DADA_HFI_FW_MEM_REGION regions[4];
} DADA_HFI_PKT_SET_MEM_REGIONS;

_Static_assert(sizeof(DADA_HFI_FW_MEM_REGION) == 20u, "DADA_HFI_FW_MEM_REGION size mismatch");
_Static_assert(sizeof(DADA_HFI_PKT_SET_MEM_REGIONS) == 100u, "DADA_HFI_PKT_SET_MEM_REGIONS size mismatch");

typedef struct _DADA_HFI_PKT_CREATE_HANDLE {
    uint32_t size;
    uint32_t packet_type;
    uint32_t handle_type;
    uint64_t user_arg1;
    uint64_t user_arg2;
} DADA_HFI_PKT_CREATE_HANDLE;

typedef struct _DADA_HFI_PKT_CREATE_HANDLE_ACK {
    uint32_t size;
    uint32_t packet_type;
    uint32_t error_type;
    uint32_t handle;
    uint64_t user_arg1;
    uint64_t user_arg2;
} DADA_HFI_PKT_CREATE_HANDLE_ACK;

/* Exact match to SM8750 struct hfi_cmd_dev_async (1 fw_handle, indirect IOVA payload = 40 B) */
typedef struct _DADA_HFI_PKT_DEV_ASYNC_INDIRECT {
    uint32_t size;
    uint32_t packet_type;
    uint32_t opcode;
    uint64_t user_data1;
    uint64_t user_data2;
    uint32_t num_fw_handles;
    uint32_t fw_handle;
    uint32_t indirect_iova;
} DADA_HFI_PKT_DEV_ASYNC_INDIRECT;

/* Exact match to SM8750 struct hfi_cmd_dev_async + struct hfi_cmd_destroy (44 B) */
typedef struct _DADA_HFI_PKT_DEV_ASYNC_DESTROY {
    uint32_t size;
    uint32_t packet_type;
    uint32_t opcode;
    uint64_t user_data1;
    uint64_t user_data2;
    uint32_t num_fw_handles;
    uint32_t fw_handle;
    uint64_t destroy_user_data;
} DADA_HFI_PKT_DEV_ASYNC_DESTROY;

/* Exact match to SM8750 struct hfi_msg_dev_async_ack header (32 B + msg_data[]) */
typedef struct _DADA_HFI_PKT_DEV_ASYNC_ACK_HDR {
    uint32_t size;
    uint32_t packet_type;
    uint32_t opcode;
    uint64_t user_data1;
    uint64_t user_data2;
    uint32_t error_type;
} DADA_HFI_PKT_DEV_ASYNC_ACK_HDR;

/* Verified against CAMERA_ICP_1.elf DWARF _OfeConfigIoDone (0x10 B, ofe_data.h:310) */
typedef struct _DADA_OFE_CONFIG_IO_DONE {
    uint32_t rc;              /* +0x00 FWSTATUS */
    uint32_t cdm_buffer_size; /* +0x04 _OfeConfigIoResult.cdmBufferSize */
    uint64_t user_arg;        /* +0x08 FWUSERARG */
} DADA_OFE_CONFIG_IO_DONE;

/* Verified against CAMERA_ICP.elf DWARF _IpeConfigIoDone (0x98 B, ipe_data.h:2038)
 * and _IpeConfigIoResult (0x88 B, ipe_data.h:354): leading 12 bytes carry rc,
 * scratchMemSize, and cdmBufferSize immediately after DADA_HFI_PKT_DEV_ASYNC_ACK_HDR. */
typedef struct _DADA_IPE_CONFIG_IO_DONE_HDR {
    uint32_t rc;               /* +0x00 FWSTATUS */
    uint32_t scratch_mem_size; /* +0x04 _IpeConfigIoResult.scratchMemSize */
    uint32_t cdm_buffer_size;  /* +0x08 _IpeConfigIoResult.cdmBufferSize */
} DADA_IPE_CONFIG_IO_DONE_HDR;

typedef struct _DADA_OFE_BUF_LAYOUT {
    uint32_t stride;
    uint32_t slice_height;
} DADA_OFE_BUF_LAYOUT;

/* Verified against CAMERA_ICP_1.b08 & b17 (FE_PASS 0x4400c48..0x4400d0d, WE_PASS 0x4401c4d..0x4401d99): 112 (0x70) B */
typedef struct _DADA_OFE_IMAGE_DESC {
    uint32_t format;                               /* +0x00 */
    uint32_t width;                                /* +0x04 */
    uint32_t height;                               /* +0x08 */
    uint32_t bayer_order;                          /* +0x0C (0=R,1=GR,2=B,3=GB) */
    uint32_t pix_align;                            /* +0x10 (0=LSB,1=MSB) */
    uint32_t yuv422_order;                         /* +0x14 */
    uint32_t byte_swap;                            /* +0x18 */
    uint32_t reserved_1c[9];                       /* +0x1C..+0x3F (36 B; [0]=ubwcVersion, [1]=ubwcLossyMode, [2]=ubwcBwLimit) */
    DADA_OFE_BUF_LAYOUT buf_layout[DADA_OFE_MAX_PLANES];      /* +0x40 (24 B: FE0 [0x9e4] & WE [0x1e14] stride!) */
    DADA_OFE_BUF_LAYOUT meta_buf_layout[DADA_OFE_MAX_PLANES]; /* +0x58 (24 B) */
} DADA_OFE_IMAGE_DESC;

/* Verified against CAMERA_ICP_1.b08 (ofedomain.c 0x29ce8/0x29d4e & ofetopology.c 0x2703b): 0xA1F0 (41456 B) */
typedef struct _DADA_OFE_CONFIG_IO {
    DADA_OFE_IMAGE_DESC in_images[DADA_OFE_MAX_PASSES][DADA_OFE_MAX_IN_PORTS];   /* +0x0000 (15680 B) */
    DADA_OFE_IMAGE_DESC out_images[DADA_OFE_MAX_PASSES][DADA_OFE_MAX_OUT_PORTS]; /* +0x3D40 (25760 B) */
    uint32_t max_batch_size;                                                     /* +0xA1E0 (_OfeConfigIoData.maxBatchSize) */
    uint32_t num_passes;                                                         /* +0xA1E4 */
    uint64_t user_data;                                                          /* +0xA1E8 */
} DADA_OFE_CONFIG_IO;

/* Verified against CAMERA_ICP_1.b08 (ofedomain.c 0x2a64e..0x2a780): 36 (0x24) bytes per port */
typedef struct _DADA_OFE_FRAME_BUF {
    uint32_t buf_ptr[DADA_OFE_MAX_PLANES];      /* +0x00 */
    uint32_t meta_buf_ptr[DADA_OFE_MAX_PLANES]; /* +0x0C */
    uint32_t fence_or_aux[DADA_OFE_MAX_PLANES]; /* +0x18 */
} DADA_OFE_FRAME_BUF;

/* Verified against CAMERA_ICP_1.b08 (0x2a2c1..0x2a78d) & b17 (0x44004f8..0x44005c8):
 * Each pass is 0x5370 (21360 B) with Structure-of-Arrays layout:
 *   +0x0000 .. +0x002B (44 B): pass_hdr[11] (CDM external/internal program metadata)
 *   +0x002C .. +0x1FAB (8064 B = 0x1F80): in_bufs[16][14]  (pass 0 starts at +0x0030)
 *   +0x1FAC .. +0x536B (13248 B = 0x33C0): out_bufs[16][23] (pass 0 starts at +0x1FB0 = 0x1FB<<4)
 *   +0x536C .. +0x536F (4 B): skip_pass (0 = run pass, 1 = skip pass; pass 0 at +0x5370) */
typedef struct _DADA_OFE_PASS_DATA {
    uint32_t pass_hdr[11];
    DADA_OFE_FRAME_BUF in_bufs[DADA_OFE_MAX_BATCH][DADA_OFE_MAX_IN_PORTS];
    DADA_OFE_FRAME_BUF out_bufs[DADA_OFE_MAX_BATCH][DADA_OFE_MAX_OUT_PORTS];
    uint32_t skip_pass;
} DADA_OFE_PASS_DATA;

/* Verified against CAMERA_ICP_1.b08 (0x2a031..0x2a78d) & b17 (PassManager_FrameProcess 0x4402ec9..0x4403190): 0x3E4A8 (255144 B) */
typedef struct _DADA_OFE_FRAME_PROCESS {
    uint32_t num_passes;                              /* +0x00000 (checked at b08 0x2a612, 0x2a770 & b17 0x44004f8) */
    DADA_OFE_PASS_DATA passes[DADA_OFE_MAX_PASSES];   /* +0x00004 .. +0x34263 (10 * 0x5370 = 0x34260 B) */
    uint32_t hdr_34264;                               /* +0x34264 (targetCompletionTimeInNs) */
    uint32_t max_num_cores;                           /* +0x34268 (domainId = 0, non-secure) */
    uint32_t request_id;                              /* +0x3426C */
    uint32_t hdr_34270;                               /* +0x34270 (timestamp lo) */
    uint32_t hdr_34274;                               /* +0x34274 (timestamp hi) */
    uint32_t frame_op_mode;                           /* +0x34278 (_OfeOperationMode: 0=RT, 1=SRT, 2=NRT) */
    uint32_t frames_in_batch;                         /* +0x3427C */
    uint32_t reconfig_io_flag;                        /* +0x34280 (0 = skip inline re-configIO) */
    uint8_t  reconfig_io[0xA1E8u];                    /* +0x34284 (41448 B inline OfeConfigIo) */
    uint32_t aux0_addr;                               /* +0x3E46C */
    uint32_t aux0_size;                               /* +0x3E470 */
    uint32_t aux0_flags;                              /* +0x3E474 */
    uint32_t reserved_3e478;                          /* +0x3E478 */
    uint32_t strip_lib_out_addr;                      /* +0x3E47C (slout; slout+180 = int16 numStripes) */
    uint32_t strip_lib_out_size;                      /* +0x3E480 */
    uint32_t aux1_addr;                               /* +0x3E484 */
    uint32_t aux1_size;                               /* +0x3E488 */
    uint32_t field_3e48c;                             /* +0x3E48C */
    uint32_t field_3e490;                             /* +0x3E490 */
    uint32_t cdm_buf_addr;                            /* +0x3E494 */
    uint32_t cdm_buf_size;                            /* +0x3E498 */
    uint32_t field_3e49c;                             /* +0x3E49C */
    uint32_t field_3e4a0;                             /* +0x3E4A0 */
    uint32_t field_3e4a4;                             /* +0x3E4A4 */
} DADA_OFE_FRAME_PROCESS;

/* Verified against CAMERA_ICP.elf DWARF: _IpeConfigIoData (0x37AC B) + _IpeConfigIo (0x37B8 B) */
typedef struct _DADA_IPE_CONFIG_IO_DATA {
    DADA_OFE_IMAGE_DESC images[DADA_IPE_MAX_IMAGES]; /* +0x0000 (73 * 0x70 = 0x1FF0) */
    uint32_t stab_margin_w;                           /* +0x1FF0 */
    uint32_t stab_margin_h;                           /* +0x1FF4 */
    uint32_t secure_mode;                             /* +0x1FF8 */
    uint32_t ica_max_upscaling_q16;                   /* +0x1FFC */
    uint32_t max_batch_size;                          /* +0x2000 */
    uint32_t mux_mode;                                /* +0x2004 */
    uint32_t topology_type;                           /* +0x2008 */
    uint32_t num_extra_passes;                        /* +0x200C */
    uint8_t  extra_pass_cfg[0x1618u];                 /* +0x2010 */
    uint8_t  scratch_offset_size[0x180u];             /* +0x3628 */
    uint32_t demo_src_sel;                            /* +0x37A8 */
} DADA_IPE_CONFIG_IO_DATA;

typedef struct _DADA_IPE_CONFIG_IO {
    DADA_IPE_CONFIG_IO_DATA cmd_data;                 /* +0x0000 */
    uint32_t                pad_37ac;                 /* +0x37AC (align FWUSERARG to 8B) */
    uint64_t                user_arg;                 /* +0x37B0 */
} DADA_IPE_CONFIG_IO;

/* Verified against CAMERA_ICP.elf DWARF: _FrameSet (0x0CAC B) & _IpeFrameProcessData (0x10FD0 B) */
typedef struct _DADA_IPE_FRAME_SET {
    DADA_OFE_FRAME_BUF buffers[DADA_IPE_MAX_IMAGES];  /* +0x0000 (73 * 0x24 = 0x0A44) */
    uint32_t cdm_prog_ica1;                           /* +0x0A44 */
    uint32_t cdm_prog_ica2;                           /* +0x0A48 */
    uint8_t  ica_geo_params[0x260u];                  /* +0x0A4C */
} DADA_IPE_FRAME_SET;

typedef struct _DADA_IPE_FRAME_PROCESS_DATA {
    uint32_t striping_lib_out_addr;                   /* +0x00000 */
    uint32_t iq_settings_addr;                        /* +0x00004 */
    uint32_t ubwc_stats_addr;                         /* +0x00008 */
    uint32_t ubwc_stats_size;                         /* +0x0000C */
    uint32_t cdm_buf_addr;                            /* +0x00010 */
    uint32_t cdm_buf_size;                            /* +0x00014 */
    uint32_t max_num_cores;                           /* +0x00018 */
    uint32_t target_completion_ns;                    /* +0x0001C */
    uint32_t cdm_program_array[34];                   /* +0x00020 .. +0x000A4 */
    uint32_t request_id;                              /* +0x000A8 */
    uint64_t timestamp;                               /* +0x000AC */
    uint32_t frame_op_mode;                           /* +0x000B4 */
    uint32_t num_framesets;                           /* +0x000B8 */
    DADA_IPE_FRAME_SET frame_sets[DADA_IPE_MAX_BATCH];/* +0x000BC .. +0x0CB7B */
    uint32_t reconfig_io_valid;                       /* +0x0CB7C */
    DADA_IPE_CONFIG_IO_DATA reconfig_io;              /* +0x0CB80 .. +0x1032B */
    uint32_t extra_pass_run_mask;                     /* +0x1032C */
    uint32_t domain_id;                               /* +0x10330 */
    uint8_t  extra_pass_params[0xB7Cu];               /* +0x10334 .. +0x10EAF */
    uint8_t  scratch_sc_params[0x120u];               /* +0x10EB0 .. +0x10FCF */
} DADA_IPE_FRAME_PROCESS_DATA;

typedef struct _DADA_IPE_FRAME_PROCESS {
    DADA_IPE_FRAME_PROCESS_DATA cmd_data;             /* +0x00000 */
    uint64_t                    user_arg;             /* +0x10FD0 */
} DADA_IPE_FRAME_PROCESS;

/* Verified against CAMERA_ICP.elf DWARF: _IpeStripingLibOutPass (0x05AC B),
 * _IpeStripingLibOutFrame (0x27B8 B), _IpeStripingLibOutMultiFrame (0x3418 B),
 * and _IpeStripingLibOutStripe (0x0958 B) */
typedef struct _DADA_IPE_SLOUT_PASS {
    uint8_t  raw_0000[0x29Cu];                        /* +0x0000 */
    uint16_t line_range[DADA_IPE_SLOUT_MAX_PORTS][2]; /* +0x029C */
    uint8_t  raw_0348[0x254u];                        /* +0x0348 */
    uint32_t formats_array_offset;                    /* +0x059C */
    uint16_t num_stripes;                             /* +0x05A0 */
    int16_t  right_stripe_count;                      /* +0x05A2 */
    uint32_t stripes_array_offset;                    /* +0x05A4 */
    uint32_t tf_ds4_addr_offset;                      /* +0x05A8 */
} DADA_IPE_SLOUT_PASS;

typedef struct _DADA_IPE_SLOUT_FRAME {
    uint32_t           num_passes_used;               /* +0x0000 */
    DADA_IPE_SLOUT_PASS passes[DADA_IPE_MAX_PASSES];  /* +0x0004 */
} DADA_IPE_SLOUT_FRAME;

typedef struct _DADA_IPE_SLOUT_MULTI_FRAME {
    uint8_t              recalculate;                 /* +0x0000 */
    uint8_t              pad_01;                      /* +0x0001 */
    int16_t              formats[27];                 /* +0x0002 */
    uint16_t             num_stripes_used;            /* +0x0038 */
    uint16_t             num_stripes_max;             /* +0x003A */
    uint32_t             total_size;                  /* +0x003C */
    DADA_IPE_SLOUT_FRAME frame;                       /* +0x0040 */
    uint8_t              tail_27f8[0xBE4u];           /* +0x27F8 .. +0x33DB */
    uint32_t             multi_frame_offset;          /* +0x33DC */
    uint32_t             striping_out_size;           /* +0x33E0 */
    uint32_t             striping_out_offset[4];      /* +0x33E4 */
    uint8_t              tail_33f4[0x24u];            /* +0x33F4 .. +0x3417 */
} DADA_IPE_SLOUT_MULTI_FRAME;

typedef struct _DADA_IPE_SLOUT_STRIPE {
    uint16_t pixel_range[DADA_IPE_SLOUT_MAX_PORTS][2];/* +0x0000 */
    uint8_t  stripe[2][2];                            /* +0x00AC */
    uint8_t  rest[0x8A8u];                            /* +0x00B0 .. +0x0957 */
} DADA_IPE_SLOUT_STRIPE;

typedef struct _DADA_HFI_SFR_HDR {
    uint32_t buf_size;
    uint8_t  data[1];
} DADA_HFI_SFR_HDR;

/* Exact match to CAMERA_ICP_1.elf DWARF: _CdmProgram (fwdefs.h:112, 0x18 B)
 * and CDM_BASE_LENGHT / _cdm_base_length (cdmpayload.h:197, 0x08 B):
 *   base             = unshifted 32-bit PA of CDM command buffer
 *   len_and_reserved = ((payload_bytes - 1u) << 12u) | 0u (verified in cdmtools.c & blpairaccumulator.c) */
typedef struct _DADA_HFI_CDM_PROGRAM {
    uint32_t base;                     /* +0x00 */
    uint32_t len_and_reserved;         /* +0x04: bits [31:12] = LEN (bytes - 1), [11:0] = RESERVED */
    uint32_t program_type;             /* +0x08: _OfeProgramType (24 = PROGRAM_TYPE_GENERIC) */
    uint32_t uid;                      /* +0x0C */
    uint32_t has_single_reg;           /* +0x10 */
    uint32_t buf_alloc_internally;     /* +0x14: 0 = external host buffer */
} DADA_HFI_CDM_PROGRAM;

/* Exact match to CAMERA_ICP_1.elf DWARF: _CDMProgramArray (fwdefs.h:133, 0x20 B for 1 program) */
typedef struct _DADA_HFI_CDM_PROGRAM_ARRAY {
    uint32_t             allocator;    /* +0x00: 0 = external */
    uint32_t             num_programs; /* +0x04 */
    DADA_HFI_CDM_PROGRAM programs[1];  /* +0x08 */
} DADA_HFI_CDM_PROGRAM_ARRAY;

typedef struct _DADA_CDM_REG_PAIR {
    uint32_t reg_offset;               /* 24-bit HW register offset (4-byte aligned) */
    uint32_t value;
} DADA_CDM_REG_PAIR;

typedef struct _DADA_ICP_ELF32_EHDR {
    uint8_t  ident[16];
    uint16_t type;
    uint16_t machine;
    uint32_t version;
    uint32_t entry;
    uint32_t phoff;
    uint32_t shoff;
    uint32_t flags;
    uint16_t ehsize;
    uint16_t phentsize;
    uint16_t phnum;
    uint16_t shentsize;
    uint16_t shnum;
    uint16_t shstrndx;
} DADA_ICP_ELF32_EHDR;

typedef struct _DADA_ICP_ELF32_PHDR {
    uint32_t type;
    uint32_t offset;
    uint32_t vaddr;
    uint32_t paddr;
    uint32_t filesz;
    uint32_t memsz;
    uint32_t flags;
    uint32_t align;
} DADA_ICP_ELF32_PHDR;

#pragma pack(pop)

/* Compile-time ABI assertions verified against CAMERA_ICP.elf DWARF */
_Static_assert(sizeof(DADA_HFI_QTBL_HDR) == 0x18u, "HFI_QUEUE_TABLE_HEADER_TYPE size mismatch");
_Static_assert(sizeof(DADA_HFI_Q_HDR) == 0x03BCu, "HFI_QUEUE_HEADER_TYPE size mismatch");
_Static_assert(offsetof(DADA_HFI_Q_HDR, qhdr_status) == 0x3Cu, "qhdr_status offset mismatch");
_Static_assert(offsetof(DADA_HFI_Q_HDR, qhdr_start_addr) == 0x7Cu, "qhdr_start_addr offset mismatch");
_Static_assert(offsetof(DADA_HFI_Q_HDR, qhdr_read_idx) == 0x33Cu, "qhdr_read_idx offset mismatch");
_Static_assert(offsetof(DADA_HFI_Q_HDR, qhdr_write_idx) == 0x37Cu, "qhdr_write_idx offset mismatch");
_Static_assert(sizeof(DADA_HFI_PKT_SYS_INIT) == 0x08u, "HFI_CMD_SYS_INIT size mismatch");
_Static_assert(sizeof(DADA_HFI_PKT_SYS_PING) == 0x10u, "HFI_CMD_SYS_PING size mismatch");
_Static_assert(sizeof(DADA_HFI_PKT_SYS_INIT_DONE) == 0x14u, "HFI_MSG_SYS_INIT_DONE size mismatch");
_Static_assert(sizeof(DADA_HFI_PKT_SYS_PING_ACK) == 0x10u, "HFI_MSG_SYS_PING_ACK size mismatch");
_Static_assert(sizeof(DADA_HFI_PKT_CREATE_HANDLE) == 0x1Cu, "CREATE_HANDLE size mismatch");
_Static_assert(sizeof(DADA_HFI_PKT_CREATE_HANDLE_ACK) == 0x20u, "CREATE_HANDLE_ACK size mismatch");
_Static_assert(sizeof(DADA_HFI_PKT_DEV_ASYNC_INDIRECT) == 0x28u, "DEV_ASYNC_INDIRECT size mismatch");
_Static_assert(sizeof(DADA_HFI_PKT_DEV_ASYNC_DESTROY) == 0x2Cu, "DEV_ASYNC_DESTROY size mismatch");
_Static_assert(sizeof(DADA_HFI_PKT_DEV_ASYNC_ACK_HDR) == 0x20u, "DEV_ASYNC_ACK_HDR size mismatch");
_Static_assert(sizeof(DADA_OFE_CONFIG_IO_DONE) == 0x10u, "OFE_CONFIG_IO_DONE size mismatch");
_Static_assert(offsetof(DADA_OFE_CONFIG_IO_DONE, cdm_buffer_size) == 0x04u, "OFE cdm_buffer_size offset mismatch");
_Static_assert(sizeof(DADA_IPE_CONFIG_IO_DONE_HDR) == 0x0Cu, "IPE_CONFIG_IO_DONE_HDR size mismatch");
_Static_assert(offsetof(DADA_IPE_CONFIG_IO_DONE_HDR, scratch_mem_size) == 0x04u, "IPE scratch_mem_size offset mismatch");
_Static_assert(offsetof(DADA_IPE_CONFIG_IO_DONE_HDR, cdm_buffer_size) == 0x08u, "IPE cdm_buffer_size offset mismatch");
_Static_assert(sizeof(DADA_OFE_IMAGE_DESC) == 0x70u, "OFE_IMAGE_DESC size mismatch");
_Static_assert(offsetof(DADA_OFE_CONFIG_IO, out_images) == 0x3D40u, "OFE_CONFIG_IO out_images offset mismatch");
_Static_assert(offsetof(DADA_OFE_CONFIG_IO, num_passes) == 0xA1E4u, "OFE_CONFIG_IO num_passes offset mismatch");
_Static_assert(sizeof(DADA_OFE_CONFIG_IO) == 0xA1F0u, "OFE_CONFIG_IO size mismatch");
_Static_assert(sizeof(DADA_HFI_PKT_SET_DEBUG_CFG) == 0x18u, "SET_DEBUG_CFG size mismatch");
_Static_assert(sizeof(DADA_HFI_PKT_SET_UBWC_CFG_EX) == 0x28u, "SET_UBWC_CFG_EX size mismatch");
_Static_assert(sizeof(DADA_OFE_FRAME_BUF) == 0x24u, "OFE_FRAME_BUF size mismatch");
_Static_assert(sizeof(DADA_OFE_PASS_DATA) == 0x5370u, "OFE_PASS_DATA size mismatch");
_Static_assert(offsetof(DADA_OFE_FRAME_PROCESS, num_passes) == 0x00000u, "FP num_passes offset mismatch");
_Static_assert(offsetof(DADA_OFE_FRAME_PROCESS, passes) == 0x00004u, "FP passes offset mismatch");
_Static_assert(offsetof(DADA_OFE_FRAME_PROCESS, passes[0].in_bufs[0][0]) == 0x00030u, "FP in_bufs offset mismatch");
_Static_assert(offsetof(DADA_OFE_FRAME_PROCESS, passes[0].out_bufs[0][0]) == 0x01FB0u, "FP out_bufs offset mismatch");
_Static_assert(offsetof(DADA_OFE_FRAME_PROCESS, passes[0].skip_pass) == 0x05370u, "FP skip_pass offset mismatch");
_Static_assert(offsetof(DADA_OFE_FRAME_PROCESS, hdr_34264) == 0x34264u, "FP hdr_34264 offset mismatch");
_Static_assert(offsetof(DADA_OFE_FRAME_PROCESS, request_id) == 0x3426Cu, "FP request_id offset mismatch");
_Static_assert(offsetof(DADA_OFE_FRAME_PROCESS, frames_in_batch) == 0x3427Cu, "FP frames_in_batch offset mismatch");
_Static_assert(offsetof(DADA_OFE_FRAME_PROCESS, reconfig_io_flag) == 0x34280u, "FP reconfig_io_flag offset mismatch");
_Static_assert(offsetof(DADA_OFE_FRAME_PROCESS, aux0_addr) == 0x3E46Cu, "FP cdmProgramAddr offset mismatch");
_Static_assert(offsetof(DADA_OFE_FRAME_PROCESS, aux0_size) == 0x3E470u, "FP cdmProgramTotalSize offset mismatch");
_Static_assert(offsetof(DADA_OFE_FRAME_PROCESS, strip_lib_out_addr) == 0x3E47Cu, "FP slout offset mismatch");
_Static_assert(offsetof(DADA_OFE_FRAME_PROCESS, cdm_buf_addr) == 0x3E494u, "FP cdm_buf_addr offset mismatch");
_Static_assert(sizeof(DADA_OFE_FRAME_PROCESS) == 0x3E4A8u, "OFE_FRAME_PROCESS size mismatch");
_Static_assert(sizeof(DADA_HFI_CDM_PROGRAM) == 0x18u, "DADA_HFI_CDM_PROGRAM size mismatch");
_Static_assert(offsetof(DADA_HFI_CDM_PROGRAM, program_type) == 0x08u, "CDM_PROGRAM program_type offset mismatch");
_Static_assert(offsetof(DADA_HFI_CDM_PROGRAM_ARRAY, programs) == 0x08u, "CDM_PROGRAM_ARRAY programs offset mismatch");
_Static_assert(sizeof(DADA_HFI_CDM_PROGRAM_ARRAY) == 0x20u, "DADA_HFI_CDM_PROGRAM_ARRAY size mismatch");

_Static_assert(sizeof(DADA_IPE_CONFIG_IO_DATA) == 0x37ACu, "IPE_CONFIG_IO_DATA size mismatch");
_Static_assert(offsetof(DADA_IPE_CONFIG_IO_DATA, mux_mode) == 0x2004u, "IPE mux_mode offset mismatch");
_Static_assert(offsetof(DADA_IPE_CONFIG_IO, user_arg) == 0x37B0u, "IPE_CONFIG_IO user_arg offset mismatch");
_Static_assert(sizeof(DADA_IPE_CONFIG_IO) == 0x37B8u, "IPE_CONFIG_IO size mismatch");
_Static_assert(sizeof(DADA_IPE_FRAME_SET) == 0x0CACu, "IPE_FRAME_SET size mismatch");
_Static_assert(offsetof(DADA_IPE_FRAME_PROCESS_DATA, frame_sets) == 0x000BCu, "IPE frame_sets offset mismatch");
_Static_assert(offsetof(DADA_IPE_FRAME_PROCESS_DATA, reconfig_io_valid) == 0x0CB7Cu, "IPE reconfig_io_valid offset mismatch");
_Static_assert(sizeof(DADA_IPE_FRAME_PROCESS_DATA) == 0x10FD0u, "IPE_FRAME_PROCESS_DATA size mismatch");
_Static_assert(sizeof(DADA_IPE_FRAME_PROCESS) == 0x10FD8u, "IPE_FRAME_PROCESS size mismatch");
_Static_assert(sizeof(DADA_IPE_SLOUT_PASS) == 0x05ACu, "IPE_SLOUT_PASS size mismatch");
_Static_assert(sizeof(DADA_IPE_SLOUT_FRAME) == 0x27B8u, "IPE_SLOUT_FRAME size mismatch");
_Static_assert(sizeof(DADA_IPE_SLOUT_MULTI_FRAME) == 0x3418u, "IPE_SLOUT_MULTI_FRAME size mismatch");
_Static_assert(sizeof(DADA_IPE_SLOUT_STRIPE) == 0x0958u, "IPE_SLOUT_STRIPE size mismatch");

/* Shared HFI + Uncached region layout (2 MiB total, 4 KiB aligned, <4 GiB physical)
 * Strictly 4 non-overlapping MPU regions for Xtensa LX7 vSYS_MemMap / xthal_mpu_set_region_attribute:
 *  [0x000000 .. 0x040000) : FWUNCACHED_REGION (256 KiB: QTBL + SFR + CMD/MSG/DBG rings)
 *  [0x040000 .. 0x140000) : SEC_HEAP / UNCACHED_MEM (1 MiB: mapped by mMapICPHostUncachedHeap)
 *  [0x140000 .. 0x1F0000) : SHARED_MEM_REGION (704 KiB: mapped by mMapICPHostSharedMemory)
 *  [0x1F0000 .. 0x200000) : QDSS_REGION (64 KiB: mapped by ICPHalInitQDSS) */
#define DADA_HFI_SHARED_TOTAL_BYTES   0x200000u
#define DADA_HFI_FW_UNCACHED_BYTES    0x040000u
#define DADA_HFI_SEC_HEAP_OFFSET      0x040000u
#define DADA_HFI_SHARED_MEM_OFFSET    0x140000u
#define DADA_HFI_SHARED_MEM_BYTES     0x0B0000u
#define DADA_HFI_QDSS_OFFSET          0x1F0000u
#define DADA_HFI_QDSS_BYTES           0x010000u
#define DADA_HFI_QTBL_OFFSET          0x000000u
#define DADA_HFI_QHDR0_OFFSET         0x000018u /* Exact offsetof(struct hfi_qtbl, q_hdr) */
#define DADA_HFI_SFR_OFFSET           0x001000u
#define DADA_HFI_CMD_RING_OFFSET      0x002000u
#define DADA_HFI_MSG_RING_OFFSET      0x006000u
#define DADA_HFI_DBG_RING_OFFSET      0x00A000u

typedef struct _DADA_HFI_REGION_LAYOUT {
    uint32_t base_iova;
    uint32_t total_bytes;
    uint32_t qtbl_offset;
    uint32_t sfr_iova;
    uint32_t cmd_ring_offset;
    uint32_t msg_ring_offset;
    uint32_t dbg_ring_offset;
    uint32_t sec_heap_iova;
    uint32_t sec_heap_bytes;
    uint32_t fw_uncached_iova;
    uint32_t fw_uncached_bytes;
    uint32_t shared_mem_iova;
    uint32_t shared_mem_bytes;
    uint32_t qdss_iova;
    uint32_t qdss_bytes;
} DADA_HFI_REGION_LAYOUT;

typedef struct _DADA_ICP_ELF_SUMMARY {
    uint16_t machine;
    uint16_t phnum;
    uint32_t load_segments;
    uint32_t min_paddr;
    uint32_t max_end_paddr;
    uint32_t total_filesz;
    uint32_t relocatable;
} DADA_ICP_ELF_SUMMARY;

/* Portable HFI queue & packet operations (0 = OK, negative = error) */
int DadaHfiInitSharedRegion(uint8_t *shared_va, uint32_t shared_bytes, uint32_t base_iova,
                            DADA_HFI_REGION_LAYOUT *out_layout);
DADA_HFI_Q_HDR *DadaHfiGetQueueHeader(uint8_t *shared_va, uint32_t queue_index);
int DadaHfiQueueWrite(uint8_t *shared_va, uint32_t queue_index, const void *packet, uint32_t packet_bytes);
int DadaHfiQueueRead(uint8_t *shared_va, uint32_t queue_index, void *out_buf, uint32_t buf_cap, uint32_t *out_bytes);

void DadaHfiBuildSysInit(DADA_HFI_PKT_SYS_INIT *pkt);
void DadaHfiBuildSysPing(DADA_HFI_PKT_SYS_PING *pkt, uint64_t client_data);
void DadaHfiBuildSysReset(DADA_HFI_PKT_SYS_RESET *pkt, uint64_t client_data);
void DadaHfiBuildSetDebugCfg(DADA_HFI_PKT_SET_DEBUG_CFG *pkt, uint32_t debug_lvl, uint32_t debug_mode);
void DadaHfiBuildSetCorePc(DADA_HFI_PKT_SET_DEBUG_CFG *pkt, uint32_t prop_id,
                           uint32_t pc_enable, uint32_t core_info);
void DadaHfiBuildSetUbwcCfgEx(DADA_HFI_PKT_SET_UBWC_CFG_EX *pkt,
                              uint32_t bps_fetch, uint32_t bps_write,
                              uint32_t ipe_fetch, uint32_t ipe_write,
                              uint32_t ofe_fetch, uint32_t ofe_write);
void DadaHfiBuildSetMemRegions(DADA_HFI_PKT_SET_MEM_REGIONS *pkt);
void DadaHfiBuildCreateHandle(DADA_HFI_PKT_CREATE_HANDLE *pkt, uint32_t packet_type,
                              uint32_t handle_type, uint64_t user_arg1, uint64_t user_arg2);
void DadaHfiBuildDevAsyncIndirect(DADA_HFI_PKT_DEV_ASYNC_INDIRECT *pkt, uint32_t packet_type,
                                  uint32_t opcode, uint32_t fw_handle, uint32_t indirect_iova,
                                  uint64_t user_data1, uint64_t user_data2);
void DadaHfiBuildDevAsyncDestroy(DADA_HFI_PKT_DEV_ASYNC_DESTROY *pkt, uint32_t packet_type,
                                 uint32_t opcode, uint32_t fw_handle,
                                 uint64_t user_data1, uint64_t user_data2, uint64_t destroy_user_data);
int  DadaHfiParseOfeConfigIoAck(const void *pkt, uint32_t pkt_bytes,
                                uint32_t *out_err_type, uint32_t *out_rc,
                                uint32_t *out_cdm_buf_size);
int  DadaHfiParseIpeConfigIoAck(const void *pkt, uint32_t pkt_bytes,
                                uint32_t *out_err_type, uint32_t *out_rc,
                                uint32_t *out_scratch_mem_size, uint32_t *out_cdm_buf_size);
static inline uint32_t DadaHfiNv12DmaStride(uint32_t width) {
    /* Titan980 addressExtnEnabled == 1 shifts FrameBufferPtr by 8 bits (256-byte units).
     * Aligning LINEAR_NV12 DMA row stride to 256 bytes guarantees uv_iova = y_iova + stride*height
     * stays 256-byte aligned for every even sensor/output width (e.g. Front 3264x1836, Ultra 3456x2160)
     * while leaving 256-multiple widths (2560, 3840, 4096, 7680, 8192) unchanged. */
    if (width == 0u || width > 0xFFFF0000u) return 0u;
    return (width + (DADA_HFI_ADDR_EXTN_ALIGN - 1u)) & ~(DADA_HFI_ADDR_EXTN_ALIGN - 1u);
}

int  DadaHfiBuildOfeConfigIo(DADA_OFE_CONFIG_IO *cfg, uint32_t width, uint32_t height,
                             uint32_t in_port, uint32_t in_format, uint32_t in_bayer_order,
                             uint32_t out_port, uint32_t out_format, uint64_t user_data);
int  DadaHfiBuildOfeSlout(uint8_t *slout_va, uint32_t slout_bytes,
                          uint32_t width, uint32_t height, uint32_t out_port, uint32_t skip_flags);
int  DadaHfiBuildOfeIqSettings(uint8_t *iq_va, uint32_t iq_bytes,
                               uint32_t in_format, uint32_t out_port, uint32_t out_format);
/* Diagnostic-only: clear selected module enables in an already built OFE IQ block. */
void DadaHfiApplyOfeIqDiag(uint8_t *iq_va, uint32_t flags);
int  DadaHfiSetOfeIqSettings(DADA_OFE_FRAME_PROCESS *fp, uint32_t iq_iova, uint32_t iq_bytes);
/* The timeout case can modify both planes. Never publish it as a completed frame.
 * A valid black frame can contain a completely zero luma plane. */
/* Diagnostic counts only. A byte equal to the sentinel cannot prove an absent write. */
typedef struct {
    uint32_t changed, nonzero, rows;
} DADA_PLANE_STATS;

static inline DADA_PLANE_STATS DadaHfiPlaneStats(const uint8_t *data, uint32_t bytes, uint32_t stride) {
    DADA_PLANE_STATS stats = {0u, 0u, 0u};
    if (!data || !stride || bytes % stride) return stats;
    for (uint32_t row = 0u; row < bytes; row += stride) {
        const uint32_t before = stats.changed;
        for (uint32_t x = 0u; x < stride; ++x) {
            const uint8_t value = data[row + x];
            if (value == 0xAAu) continue;
            ++stats.changed;
            if (value) ++stats.nonzero;
        }
        if (stats.changed != before) ++stats.rows;
    }
    return stats;
}

static inline int DadaHfiNv12Ready(uint32_t ack, uint32_t err, uint32_t result,
                                  uint32_t changed_y, uint32_t changed_uv) {
    return (ack == DADA_HFI_MSG_OFE_ASYNC_CMD_INDIRECT_ACK ||
            ack == DADA_HFI_MSG_IPEBPS_ASYNC_CMD_INDIRECT_ACK) &&
           !err && !result && changed_y && changed_uv;
}

uint32_t DadaHfiEncodeCdmBaseLength(uint32_t payload_bytes);
int  DadaHfiBuildCdmRegRandomProgram(uint8_t *cdm_prog_va, uint32_t cdm_prog_bytes,
                                     uint32_t cdm_prog_iova, uint32_t program_type,
                                     const DADA_CDM_REG_PAIR *pairs, uint32_t num_pairs,
                                     uint32_t *out_array_bytes, uint32_t *out_total_bytes);
int  DadaHfiBuildOfeHostCdmDiag(uint8_t *cdm_prog_va, uint32_t cdm_prog_bytes,
                                uint32_t cdm_prog_iova, uint32_t out_port, uint32_t out_format,
                                uint32_t diag_flags,
                                uint32_t *out_array_bytes, uint32_t *out_total_bytes);
int  DadaHfiBuildOfeHostCdm(uint8_t *cdm_prog_va, uint32_t cdm_prog_bytes,
                            uint32_t cdm_prog_iova, uint32_t out_port, uint32_t out_format,
                            uint32_t *out_array_bytes, uint32_t *out_total_bytes);
int  DadaHfiSetOfeHostCdm(DADA_OFE_FRAME_PROCESS *fp, uint32_t cdm_prog_iova,
                          uint32_t array_bytes, uint32_t total_bytes);
int  DadaHfiSetIpeHostCdm(DADA_IPE_FRAME_PROCESS *fp, uint32_t cdm_prog_base_iova,
                          uint32_t pre_ltm_offset, uint32_t post_ltm_offset);
int  DadaHfiBuildOfeFrameProcess(DADA_OFE_FRAME_PROCESS *fp, uint32_t request_id,
                                 uint32_t in_port, uint32_t in_iova,
                                 uint32_t out_port, uint32_t out_y_iova, uint32_t out_uv_iova,
                                 uint32_t slout_iova, uint32_t slout_size,
                                 uint32_t cdm_buf_iova, uint32_t cdm_buf_size);
int  DadaHfiValidateOfeFrame(const DADA_OFE_CONFIG_IO *cfg,
                             const uint8_t *slout_va, uint32_t slout_bytes,
                             const DADA_OFE_FRAME_PROCESS *fp,
                             uint32_t in_port, uint32_t out_port,
                             uint32_t require_pa8_align);
int  DadaHfiFormatIsTwoPlane(uint32_t fmt);
int  DadaHfiFormatIsUbwc(uint32_t fmt);
int  DadaHfiIpeDsFormatSupported(uint32_t fmt);
int  DadaHfiConfigureIpeRefImages(DADA_IPE_CONFIG_IO *cfg, uint32_t width, uint32_t height,
                                  uint32_t ds_fmt, uint32_t ref_flags);
#define DADA_IPE_IQ_3A_META_OFF       0x8000u /* Safe trailing 3A IQ metadata inside 64 KiB IQ slot (past 7,084 B IpeIQSettings) */
#define DADA_IPE_IQ_3A_META_MAGIC     0x51494133u /* '3AIQ' */

typedef struct _DADA_HFI_IQ_3A_CFG {
    uint32_t gain_r_q8;
    uint32_t gain_g_q8;
    uint32_t gain_b_q8;
    uint32_t digital_gain_q8;
    int32_t  ccm_q10[9];
    uint32_t color_temp_k;
} DADA_HFI_IQ_3A_CFG;

typedef struct _DADA_HFI_IPE_3A_META {
    uint32_t magic;
    uint32_t version;
    DADA_HFI_IQ_3A_CFG cfg;
} DADA_HFI_IPE_3A_META;

int  DadaHfiBuildIpeIqSettings(uint8_t *iq_va, uint32_t iq_bytes,
                               uint32_t in_w, uint32_t in_h,
                               uint32_t out_w, uint32_t out_h);
int  DadaHfiBuildIpeIqSettingsWith3a(uint8_t *iq_va, uint32_t iq_bytes,
                                     uint32_t in_w, uint32_t in_h,
                                     uint32_t out_w, uint32_t out_h,
                                     const DADA_HFI_IQ_3A_CFG *iq3a);
void DadaHfiComputeOfeColorXformMatrix(const DADA_HFI_IQ_3A_CFG *iq3a, int16_t out_m[3][3]);
int  DadaHfiBuildOfeHostCdmWith3a(uint8_t *cdm_prog_va, uint32_t cdm_prog_bytes,
                                  uint32_t cdm_prog_iova, uint32_t out_port, uint32_t out_format,
                                  const DADA_HFI_IQ_3A_CFG *iq3a,
                                  uint32_t *out_array_bytes, uint32_t *out_total_bytes);
int  DadaHfiSetIpeIcaGeo(DADA_IPE_FRAME_PROCESS *fp,
                         uint32_t in_w, uint32_t in_h,
                         uint32_t crop_x, uint32_t crop_y, uint32_t crop_w, uint32_t crop_h,
                         uint32_t out_w, uint32_t out_h);
void DadaHfiComputeAspectCrop(uint32_t in_w, uint32_t in_h,
                              uint32_t out_w, uint32_t out_h,
                              uint32_t *out_cx, uint32_t *out_cy,
                              uint32_t *out_cw, uint32_t *out_ch);
int  DadaHfiBuildIpeConfigIo(DADA_IPE_CONFIG_IO *cfg, uint32_t width, uint32_t height,
                             uint32_t out_image_id, uint32_t mux_mode, uint64_t user_arg);
int  DadaHfiBuildIpeConfigIoScaled(DADA_IPE_CONFIG_IO *cfg,
                                   uint32_t in_w, uint32_t in_h,
                                   uint32_t out_w, uint32_t out_h,
                                   uint32_t out_image_id, uint32_t mux_mode, uint64_t user_arg);
int  DadaHfiBuildIpeSlout(uint8_t *slout_va, uint32_t slout_bytes,
                          uint32_t width, uint32_t height, uint32_t out_stripe_port);
int  DadaHfiBuildIpeSloutScaled(uint8_t *slout_va, uint32_t slout_bytes,
                                uint32_t in_w, uint32_t in_h,
                                uint32_t out_w, uint32_t out_h,
                                uint32_t out_stripe_port);
int  DadaHfiBuildIpeFrameProcess(DADA_IPE_FRAME_PROCESS *fp, uint32_t request_id,
                                 uint32_t in_y_iova, uint32_t in_uv_iova,
                                 uint32_t out_image_id, uint32_t out_y_iova, uint32_t out_uv_iova,
                                 uint32_t slout_iova, uint32_t iq_iova,
                                 uint32_t cdm_buf_iova, uint32_t cdm_buf_size,
                                 uint64_t user_arg);
int  DadaHfiSetIpeScratchBuffer(DADA_IPE_FRAME_PROCESS *fp, uint32_t scratch_iova);
int  DadaHfiSetIpeRefDs64Buffer(DADA_IPE_FRAME_PROCESS *fp, uint32_t ds64_iova);
int  DadaHfiSetIpeRefBuffers(DADA_IPE_FRAME_PROCESS *fp,
                             uint32_t ref_y_iova, uint32_t ref_uv_iova,
                             uint32_t ds4_y_iova, uint32_t ds4_uv_iova,
                             uint32_t ds16_y_iova, uint32_t ds16_uv_iova,
                             uint32_t ds64_y_iova, uint32_t ds64_uv_iova);
int  DadaHfiSetIpeInDsBuffers(DADA_IPE_FRAME_PROCESS *fp,
                              uint32_t ds4_y_iova, uint32_t ds4_uv_iova,
                              uint32_t ds16_y_iova, uint32_t ds16_uv_iova,
                              uint32_t ds64_y_iova, uint32_t ds64_uv_iova);
int  DadaHfiSetIpeInRefBuffers(DADA_IPE_FRAME_PROCESS *fp,
                               uint32_t ref_y_iova, uint32_t ref_uv_iova,
                               uint32_t ds4_y_iova, uint32_t ds4_uv_iova,
                               uint32_t ds16_y_iova, uint32_t ds16_uv_iova,
                               uint32_t ds64_y_iova, uint32_t ds64_uv_iova);

/* Portable ELF32/MDT validator for CAMERA_ICP (PAS 0x21) and CAMERA_ICP_1 (PAS 0x32) */
int DadaIspValidateElfHeader(const uint8_t *mdt, uint32_t mdt_bytes,
                             uint32_t carveout_size, DADA_ICP_ELF_SUMMARY *out);

/* Portable CCI word-stream encoders (OVX9100 0x300A / S5KJN5 0x0000) */
uint32_t DadaCciEncodeRead16(uint8_t slave7, uint16_t reg_addr, uint32_t read_bytes, uint32_t out_words[5]);
uint32_t DadaCciEncodeWrite16x8(uint8_t slave7, uint16_t reg_addr, uint8_t value, uint32_t out_words[5]);

/* Compact binary sensor register table staged locally (never committed to git) */
#define DADA_SENSOR_REG_BIN_MAGIC     0x47525344u /* 'DSRG' */

#pragma pack(push, 1)
typedef struct _DADA_SENSOR_REG_BIN_HDR {
    uint32_t magic;
    uint16_t width;
    uint16_t height;
    uint32_t stride;
    uint32_t data_rate_mbps;
    uint32_t settle_cnt;
    uint16_t init_count;
    uint16_t mode_count;
    uint16_t on_count;
    uint16_t off_count;
} DADA_SENSOR_REG_BIN_HDR;

typedef struct _DADA_SENSOR_REG_ENTRY {
    uint16_t addr;
    uint8_t  val;
    uint8_t  delay_ms;
} DADA_SENSOR_REG_ENTRY;
#pragma pack(pop)

_Static_assert(sizeof(DADA_SENSOR_REG_BIN_HDR) == 28u, "DADA_SENSOR_REG_BIN_HDR size mismatch");
_Static_assert(sizeof(DADA_SENSOR_REG_ENTRY) == 4u, "DADA_SENSOR_REG_ENTRY size mismatch");

/* Bounded post-IPE NV12 chroma white-balance pass using Q8 (R,G,B) gains.
 * Returns 1 if chroma was modified, 0 if neutral/no-op, <0 on invalid arguments. */
int DadaHfiApplyNv12ChromaAwb(uint8_t *nv12_va, uint32_t width, uint32_t height, uint32_t stride,
                              uint32_t gain_r_q8, uint32_t gain_g_q8, uint32_t gain_b_q8);

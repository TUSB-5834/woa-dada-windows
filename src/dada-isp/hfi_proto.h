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

/* Domain 1/4 Handle Types (verified against Qualcomm hfi_session_defs.h) */
#define DADA_HFI_HANDLE_TYPE_BPS              0x00000001u
#define DADA_HFI_HANDLE_TYPE_RT               0x00000002u /* IPE_RT / OFE_RT */
#define DADA_HFI_HANDLE_TYPE_NRT              0x00000003u /* IPE_NON_RT / OFE_NON_RT */
#define DADA_HFI_HANDLE_TYPE_SRT              0x00000004u /* IPE_SEMI_RT / OFE_SEMI_RT */

#define DADA_HFI_MSG_SYS_INIT_DONE            0x00020001u
#define DADA_HFI_MSG_SYS_PC_PREP_DONE         0x00020002u
#define DADA_HFI_MSG_SYS_PROPERTY_INFO        0x00020003u
#define DADA_HFI_MSG_SYS_IDLE                 0x00020004u
#define DADA_HFI_MSG_SYS_EVENT_NOTIFY         0x00020005u
#define DADA_HFI_MSG_SYS_PING_ACK             0x00020006u
#define DADA_HFI_MSG_SYS_RESET_ACK            0x00020007u
#define DADA_HFI_MSG_SYS_DEBUG                0x00020008u

#define DADA_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK 0x01020008u
#define DADA_HFI_MSG_IPEBPS_ASYNC_CMD_ACK     0x0102000Au
#define DADA_HFI_MSG_OFE_CREATE_HANDLE_ACK    0x04020008u
#define DADA_HFI_MSG_OFE_ASYNC_CMD_ACK        0x0402000Au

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

typedef struct _DADA_HFI_SFR_HDR {
    uint32_t buf_size;
    uint8_t  data[1];
} DADA_HFI_SFR_HDR;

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
void DadaHfiBuildCreateHandle(DADA_HFI_PKT_CREATE_HANDLE *pkt, uint32_t packet_type,
                              uint32_t handle_type, uint64_t user_arg1, uint64_t user_arg2);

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

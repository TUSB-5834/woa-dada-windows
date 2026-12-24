/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "hfi_proto.h"
#include "abi.h"

#ifdef _KERNEL_MODE
#include <ntddk.h>
#define HFI_MEMSET(p, v, n) RtlFillMemory((p), (n), (UCHAR)(v))
#define HFI_MEMCPY(d, s, n) RtlCopyMemory((d), (s), (n))
#define HFI_BARRIER()       KeMemoryBarrier()
#else
#include <string.h>
#define HFI_MEMSET(p, v, n) memset((p), (v), (n))
#define HFI_MEMCPY(d, s, n) memcpy((d), (s), (n))
#define HFI_BARRIER()       __sync_synchronize()
#endif

static uint32_t QueueRingOffset(uint32_t queue_index) {
    if (queue_index == DADA_HFI_Q_CMD_INDEX) return DADA_HFI_CMD_RING_OFFSET;
    if (queue_index == DADA_HFI_Q_MSG_INDEX) return DADA_HFI_MSG_RING_OFFSET;
    if (queue_index == DADA_HFI_Q_DBG_INDEX) return DADA_HFI_DBG_RING_OFFSET;
    return 0u;
}

static uint32_t QueueRingBytes(uint32_t queue_index) {
    if (queue_index == DADA_HFI_Q_CMD_INDEX) return DADA_HFI_CMD_Q_BYTES;
    if (queue_index == DADA_HFI_Q_MSG_INDEX) return DADA_HFI_MSG_Q_BYTES;
    if (queue_index == DADA_HFI_Q_DBG_INDEX) return DADA_HFI_DBG_Q_BYTES;
    return 0u;
}

DADA_HFI_Q_HDR *DadaHfiGetQueueHeader(uint8_t *shared_va, uint32_t queue_index) {
    if (!shared_va || queue_index >= DADA_HFI_NUM_QUEUES) return NULL;
    return (DADA_HFI_Q_HDR *)(shared_va + DADA_HFI_QHDR0_OFFSET +
                              (size_t)queue_index * sizeof(DADA_HFI_Q_HDR));
}

int DadaHfiInitSharedRegion(uint8_t *shared_va, uint32_t shared_bytes, uint32_t base_iova,
                            DADA_HFI_REGION_LAYOUT *out_layout) {
    if (!shared_va || shared_bytes < DADA_HFI_SHARED_TOTAL_BYTES) return -1;
    if (!base_iova || (base_iova & 0xFFFu) != 0u) return -2;
    if ((uint64_t)base_iova + shared_bytes > 0x100000000ULL) return -3;

    /* Verify 4-slot struct hfi_qtbl fits strictly before SFR buffer at 0x1000 */
    const uint32_t qtbl_total = DADA_HFI_QHDR0_OFFSET +
                                4u * (uint32_t)sizeof(DADA_HFI_Q_HDR);
    if (qtbl_total > DADA_HFI_SFR_OFFSET) return -4;

    HFI_MEMSET(shared_va, 0, shared_bytes);

    DADA_HFI_QTBL_HDR *qtbl = (DADA_HFI_QTBL_HDR *)(shared_va + DADA_HFI_QTBL_OFFSET);
    qtbl->qtbl_version = DADA_HFI_QTBL_VERSION;
    qtbl->qtbl_size = qtbl_total;
    qtbl->qtbl_qhdr0_offset = DADA_HFI_QHDR0_OFFSET;
    qtbl->qtbl_qhdr_size = (uint32_t)sizeof(DADA_HFI_Q_HDR);
    qtbl->qtbl_num_q = DADA_HFI_NUM_QUEUES;
    qtbl->qtbl_num_active_q = DADA_HFI_NUM_QUEUES;

    static const uint32_t kTypes[DADA_HFI_NUM_QUEUES] = {
        DADA_HFI_QTYPE_CMD,
        DADA_HFI_QTYPE_MSG,
        DADA_HFI_QTYPE_DBG,
    };

    for (uint32_t i = 0; i < DADA_HFI_NUM_QUEUES; i++) {
        DADA_HFI_Q_HDR *qh = DadaHfiGetQueueHeader(shared_va, i);
        qh->qhdr_status = DADA_HFI_Q_STATUS_ACTIVE;
        qh->qhdr_start_addr = base_iova + QueueRingOffset(i);
        qh->qhdr_type = kTypes[i];
        qh->qhdr_q_size = QueueRingBytes(i) >> 2; /* HFI queue size is in 32-bit words */
        qh->qhdr_pkt_size = 0u;                   /* Variable-size packets */
        qh->qhdr_pkt_drop_cnt = 0u;
        qh->qhdr_rx_wm = 1u;
        qh->qhdr_tx_wm = (i == DADA_HFI_Q_DBG_INDEX) ? 1024u : 1u;
        qh->qhdr_rx_req = (i == DADA_HFI_Q_DBG_INDEX) ? 0u : 1u;
        qh->qhdr_tx_req = 0u;
        qh->qhdr_rx_irq_status = 0u;
        qh->qhdr_tx_irq_status = 0u;
        qh->qhdr_read_idx = 0u;
        qh->qhdr_write_idx = 0u;
    }

    DADA_HFI_SFR_HDR *sfr = (DADA_HFI_SFR_HDR *)(shared_va + DADA_HFI_SFR_OFFSET);
    sfr->buf_size = DADA_HFI_SFR_BYTES;

    HFI_BARRIER();

    if (out_layout) {
        out_layout->base_iova = base_iova;
        out_layout->total_bytes = shared_bytes;
        out_layout->qtbl_offset = DADA_HFI_QTBL_OFFSET;
        out_layout->sfr_iova = base_iova + DADA_HFI_SFR_OFFSET;
        out_layout->cmd_ring_offset = DADA_HFI_CMD_RING_OFFSET;
        out_layout->msg_ring_offset = DADA_HFI_MSG_RING_OFFSET;
        out_layout->dbg_ring_offset = DADA_HFI_DBG_RING_OFFSET;
        out_layout->sec_heap_iova = base_iova + DADA_HFI_SEC_HEAP_OFFSET;
        out_layout->sec_heap_bytes = DADA_HFI_SEC_HEAP_BYTES;
        out_layout->fw_uncached_iova = base_iova;
        out_layout->fw_uncached_bytes = DADA_HFI_FW_UNCACHED_BYTES;
        out_layout->shared_mem_iova = base_iova + DADA_HFI_SHARED_MEM_OFFSET;
        out_layout->shared_mem_bytes = DADA_HFI_SHARED_MEM_BYTES;
        out_layout->qdss_iova = base_iova + DADA_HFI_QDSS_OFFSET;
        out_layout->qdss_bytes = DADA_HFI_QDSS_BYTES;
    }
    return 0;
}

int DadaHfiQueueWrite(uint8_t *shared_va, uint32_t queue_index, const void *packet, uint32_t packet_bytes) {
    if (!shared_va || !packet || packet_bytes < 8u || (packet_bytes & 3u) != 0u) return -1;
    DADA_HFI_Q_HDR *qh = DadaHfiGetQueueHeader(shared_va, queue_index);
    if (!qh || qh->qhdr_status != DADA_HFI_Q_STATUS_ACTIVE) return -2;

    const uint32_t q_words = qh->qhdr_q_size;
    const uint32_t pkt_words = packet_bytes >> 2;
    const uint32_t expected_words = QueueRingBytes(queue_index) >> 2;
    if (q_words == 0u || q_words > expected_words || pkt_words >= q_words) return -3;

    const uint32_t r_idx = qh->qhdr_read_idx;
    const uint32_t w_idx = qh->qhdr_write_idx;
    if (r_idx >= q_words || w_idx >= q_words) return -4;

    /* Available empty space in words (leave 1 word sentinel so empty != full) */
    uint32_t empty_words;
    if (w_idx >= r_idx) {
        empty_words = (q_words - (w_idx - r_idx)) - 1u;
    } else {
        empty_words = (r_idx - w_idx) - 1u;
    }
    if (pkt_words > empty_words) return -5;

    uint32_t *ring = (uint32_t *)(shared_va + QueueRingOffset(queue_index));
    const uint32_t *src = (const uint32_t *)packet;
    const uint32_t tail_words = q_words - w_idx;
    if (pkt_words <= tail_words) {
        HFI_MEMCPY(&ring[w_idx], src, (size_t)pkt_words * 4u);
    } else {
        HFI_MEMCPY(&ring[w_idx], src, (size_t)tail_words * 4u);
        HFI_MEMCPY(&ring[0], src + tail_words, (size_t)(pkt_words - tail_words) * 4u);
    }
    HFI_BARRIER();
    qh->qhdr_write_idx = (w_idx + pkt_words) % q_words;
    HFI_BARRIER();
    return 0;
}

int DadaHfiQueueRead(uint8_t *shared_va, uint32_t queue_index, void *out_buf, uint32_t buf_cap, uint32_t *out_bytes) {
    if (out_bytes) *out_bytes = 0u;
    if (!shared_va || !out_buf || buf_cap < 8u) return -1;
    DADA_HFI_Q_HDR *qh = DadaHfiGetQueueHeader(shared_va, queue_index);
    if (!qh || qh->qhdr_status != DADA_HFI_Q_STATUS_ACTIVE) return -2;

    const uint32_t q_words = qh->qhdr_q_size;
    const uint32_t expected_words = QueueRingBytes(queue_index) >> 2;
    if (q_words == 0u || q_words > expected_words) return -3;

    HFI_BARRIER();
    const uint32_t r_idx = qh->qhdr_read_idx;
    const uint32_t w_idx = qh->qhdr_write_idx;
    if (r_idx >= q_words || w_idx >= q_words) return -4;
    if (r_idx == w_idx) return 1; /* Queue empty */

    uint32_t avail_words = (w_idx >= r_idx) ? (w_idx - r_idx) : (q_words - r_idx + w_idx);
    uint32_t *ring = (uint32_t *)(shared_va + QueueRingOffset(queue_index));
    const uint32_t pkt_bytes = ring[r_idx];
    if (pkt_bytes < 8u || (pkt_bytes & 3u) != 0u) return -5;
    const uint32_t pkt_words = pkt_bytes >> 2;
    if (pkt_words > avail_words) return -6;
    if (pkt_bytes > buf_cap) return -7;

    uint32_t *dst = (uint32_t *)out_buf;
    const uint32_t tail_words = q_words - r_idx;
    if (pkt_words <= tail_words) {
        HFI_MEMCPY(dst, &ring[r_idx], (size_t)pkt_words * 4u);
    } else {
        HFI_MEMCPY(dst, &ring[r_idx], (size_t)tail_words * 4u);
        HFI_MEMCPY(dst + tail_words, &ring[0], (size_t)(pkt_words - tail_words) * 4u);
    }
    HFI_BARRIER();
    qh->qhdr_read_idx = (r_idx + pkt_words) % q_words;
    HFI_BARRIER();
    if (out_bytes) *out_bytes = pkt_bytes;
    return 0;
}

void DadaHfiBuildSysInit(DADA_HFI_PKT_SYS_INIT *pkt) {
    pkt->size = (uint32_t)sizeof(*pkt);
    pkt->packet_type = DADA_HFI_CMD_SYS_INIT;
}

void DadaHfiBuildSysPing(DADA_HFI_PKT_SYS_PING *pkt, uint64_t client_data) {
    pkt->size = (uint32_t)sizeof(*pkt);
    pkt->packet_type = DADA_HFI_CMD_SYS_PING;
    pkt->client_data = client_data;
}

void DadaHfiBuildSysReset(DADA_HFI_PKT_SYS_RESET *pkt, uint64_t client_data) {
    pkt->size = (uint32_t)sizeof(*pkt);
    pkt->packet_type = DADA_HFI_CMD_SYS_RESET;
    pkt->client_data = client_data;
}

void DadaHfiBuildSetDebugCfg(DADA_HFI_PKT_SET_DEBUG_CFG *pkt, uint32_t debug_lvl, uint32_t debug_mode) {
    pkt->size = (uint32_t)sizeof(*pkt);
    pkt->packet_type = DADA_HFI_CMD_SYS_SET_PROPERTY;
    pkt->num_prop = 1u;
    pkt->prop_id = DADA_HFI_PROP_SYS_DEBUG_CFG;
    pkt->debug_lvl = debug_lvl;
    pkt->debug_mode = debug_mode;
}

void DadaHfiBuildSetCorePc(DADA_HFI_PKT_SET_DEBUG_CFG *pkt, uint32_t prop_id,
                           uint32_t pc_enable, uint32_t core_info) {
    /* Verified against SM8750 camera.ko cam_icp_mgr_device_resume (0x12d1f8..0x12d244):
     * 24-byte HFI_CMD_SYS_SET_PROPERTY { size=24, type=0x10003, num_prop=1, prop_id, pc_enable, core_info }. */
    pkt->size = (uint32_t)sizeof(*pkt);
    pkt->packet_type = DADA_HFI_CMD_SYS_SET_PROPERTY;
    pkt->num_prop = 1u;
    pkt->prop_id = prop_id;
    pkt->debug_lvl = pc_enable;
    pkt->debug_mode = core_info;
}

void DadaHfiBuildSetUbwcCfgEx(DADA_HFI_PKT_SET_UBWC_CFG_EX *pkt,
                              uint32_t bps_fetch, uint32_t bps_write,
                              uint32_t ipe_fetch, uint32_t ipe_write,
                              uint32_t ofe_fetch, uint32_t ofe_write) {
    pkt->size = (uint32_t)sizeof(*pkt);
    pkt->packet_type = DADA_HFI_CMD_SYS_SET_PROPERTY;
    pkt->num_prop = 1u;
    pkt->prop_id = DADA_HFI_PROP_SYS_UBWC_CONFIG_EX;
    pkt->bps_fetch_cfg = bps_fetch;
    pkt->bps_write_cfg = bps_write;
    pkt->ipe_fetch_cfg = ipe_fetch;
    pkt->ipe_write_cfg = ipe_write;
    pkt->ofe_fetch_cfg = ofe_fetch;
    pkt->ofe_write_cfg = ofe_write;
}

void DadaHfiBuildSetMemRegions(DADA_HFI_PKT_SET_MEM_REGIONS *pkt) {
    /* Verified against SM8750 DT /soc/qcom,cam_smmu/msm_cam_smmu_icp/iova-mem-map/iova-mem-device-region
     * and camera.ko cam_icp_mgr_send_memory_region_info (0x131134).
     * Under Windows 1:1 SMMU bypass (CB0), default firmware IOVA 0x80100000..0x80303000 aliases
     * XPU-protected gunyah_hyp_region@80000000; pass real SM8750 hardware physical addresses instead. */
    HFI_MEMSET(pkt, 0, sizeof(*pkt));
    pkt->size = (uint32_t)sizeof(*pkt);
    pkt->packet_type = DADA_HFI_CMD_SYS_SET_PROPERTY;
    pkt->num_prop = 1u;
    pkt->prop_id = DADA_HFI_PROP_SYS_MEM_REGIONS;
    pkt->num_valid_regions = 4u;

    pkt->regions[0].id        = DADA_HFI_MEM_REGION_ID_SYNX_HWMUTEX;
    pkt->regions[0].type      = DADA_HFI_MEM_REGION_TYPE_DEVICE;
    pkt->regions[0].v_addr_lo = 0x01F4A000u;
    pkt->regions[0].v_addr_hi = 0u;
    pkt->regions[0].size      = 0x00001000u;

    pkt->regions[1].id        = DADA_HFI_MEM_REGION_ID_ATOMIC_HWMUTEX;
    pkt->regions[1].type      = DADA_HFI_MEM_REGION_TYPE_DEVICE;
    pkt->regions[1].v_addr_lo = 0x01F4B000u;
    pkt->regions[1].v_addr_hi = 0u;
    pkt->regions[1].size      = 0x00001000u;

    pkt->regions[2].id        = DADA_HFI_MEM_REGION_ID_GLOBAL_COUNTER;
    pkt->regions[2].type      = DADA_HFI_MEM_REGION_TYPE_DEVICE;
    pkt->regions[2].v_addr_lo = 0x0C220000u;
    pkt->regions[2].v_addr_hi = 0u;
    pkt->regions[2].size      = 0x00001000u;

    pkt->regions[3].id        = DADA_HFI_MEM_REGION_ID_LLCC_REGISTER;
    pkt->regions[3].type      = DADA_HFI_MEM_REGION_TYPE_DEVICE;
    pkt->regions[3].v_addr_lo = 0x26C00000u;
    pkt->regions[3].v_addr_hi = 0u;
    pkt->regions[3].size      = 0x00200000u;
}

void DadaHfiBuildCreateHandle(DADA_HFI_PKT_CREATE_HANDLE *pkt, uint32_t packet_type,
                              uint32_t handle_type, uint64_t user_arg1, uint64_t user_arg2) {
    pkt->size = (uint32_t)sizeof(*pkt);
    pkt->packet_type = packet_type;
    pkt->handle_type = handle_type;
    pkt->user_arg1 = user_arg1;
    pkt->user_arg2 = user_arg2;
}

void DadaHfiBuildDevAsyncIndirect(DADA_HFI_PKT_DEV_ASYNC_INDIRECT *pkt, uint32_t packet_type,
                                  uint32_t opcode, uint32_t fw_handle, uint32_t indirect_iova,
                                  uint64_t user_data1, uint64_t user_data2) {
    pkt->size = (uint32_t)sizeof(*pkt);
    pkt->packet_type = packet_type;
    pkt->opcode = opcode;
    pkt->user_data1 = user_data1;
    pkt->user_data2 = user_data2;
    pkt->num_fw_handles = 1u;
    pkt->fw_handle = fw_handle;
    pkt->indirect_iova = indirect_iova;
}

void DadaHfiBuildDevAsyncDestroy(DADA_HFI_PKT_DEV_ASYNC_DESTROY *pkt, uint32_t packet_type,
                                 uint32_t opcode, uint32_t fw_handle,
                                 uint64_t user_data1, uint64_t user_data2, uint64_t destroy_user_data) {
    pkt->size = (uint32_t)sizeof(*pkt);
    pkt->packet_type = packet_type;
    pkt->opcode = opcode;
    pkt->user_data1 = user_data1;
    pkt->user_data2 = user_data2;
    pkt->num_fw_handles = 1u;
    pkt->fw_handle = fw_handle;
    pkt->destroy_user_data = destroy_user_data;
}

int DadaHfiFormatIsTwoPlane(uint32_t fmt) {
    switch (fmt) {
        case DADA_OFE_FMT_UBWC_NV_12:
        case DADA_OFE_FMT_UBWC_NV12_4R:
        case DADA_OFE_FMT_UBWC_P010:
        case DADA_OFE_FMT_LINEAR_P010:
        case DADA_OFE_FMT_LINEAR_NV12:
            return 1;
        default:
            return 0;
    }
}

int DadaHfiFormatIsUbwc(uint32_t fmt) {
    switch (fmt) {
        case DADA_OFE_FMT_UBWC_TP_10:
        case DADA_OFE_FMT_UBWC_NV_12:
        case DADA_OFE_FMT_UBWC_NV12_4R:
        case DADA_OFE_FMT_UBWC_P010:
            return 1;
        default:
            return 0;
    }
}

int DadaHfiIpeDsFormatSupported(uint32_t fmt) {
    /* Matches CAMERA_ICP.mdt 0x4fb8 port validator mask 0x103D4400 for OUTSIDE_INPUT_DS_* */
    switch (fmt) {
        case DADA_OFE_FMT_PD_10:
        case DADA_OFE_FMT_UBWC_TP_10:
        case DADA_OFE_FMT_LINEAR_TP_10:
        case DADA_OFE_FMT_LINEAR_P010:
        case DADA_OFE_FMT_LINEAR_NV12:
        case DADA_OFE_FMT_LINEAR_PLAIN_16:
        case DADA_OFE_FMT_ARGB_16_16_16_16:
            return 1;
        default:
            return 0;
    }
}

static void HfiFillImageDesc(DADA_OFE_IMAGE_DESC *desc, uint32_t fmt, uint32_t width, uint32_t height, uint32_t align_bytes) {
    uint64_t raw_stride;
    if (fmt == DADA_OFE_FMT_MIPI_10 || fmt == DADA_OFE_FMT_PD_10 ||
        fmt == DADA_OFE_FMT_LINEAR_TP_10 || fmt == DADA_OFE_FMT_UBWC_TP_10) {
        raw_stride = ((uint64_t)width * 5ULL + 3ULL) / 4ULL;
    } else if (fmt == DADA_OFE_FMT_LINEAR_P010 || fmt == DADA_OFE_FMT_UBWC_P010 ||
               fmt == DADA_OFE_FMT_LINEAR_PLAIN_16) {
        raw_stride = (uint64_t)width * 2ULL;
    } else if (fmt == DADA_OFE_FMT_ARGB_16_16_16_16) {
        raw_stride = (uint64_t)width * 8ULL;
    } else {
        raw_stride = (uint64_t)width;
    }
    uint32_t stride = (uint32_t)raw_stride;
    if (align_bytes > 1u) {
        stride = (stride + (align_bytes - 1u)) & ~(align_bytes - 1u);
    }

    HFI_MEMSET(desc, 0, sizeof(*desc));
    desc->format = fmt;
    desc->width = width;
    desc->height = height;
    /* CAMERA_ICP.elf DWARF _ImageInfo: +0x1C (reserved_1c[0]) = ubwcVersion, +0x24 (reserved_1c[2]) = ubwcBwLimit */
    desc->reserved_1c[0] = DadaHfiFormatIsUbwc(fmt) ? 4u : 0u;
    desc->buf_layout[0].stride = stride;
    desc->buf_layout[0].slice_height = height;
    if (DadaHfiFormatIsTwoPlane(fmt)) {
        desc->buf_layout[1].stride = stride;
        desc->buf_layout[1].slice_height = height / 2u;
    }
}

int DadaHfiBuildOfeConfigIo(DADA_OFE_CONFIG_IO *cfg, uint32_t width, uint32_t height,
                            uint32_t in_port, uint32_t in_format, uint32_t in_bayer_order,
                            uint32_t out_port, uint32_t out_format, uint64_t user_data) {
    if (!cfg || width < 64u || height < 64u || width > 16384u || height > 16384u ||
        (width & 1u) != 0u || (height & 1u) != 0u) return -1;
    if (in_port >= DADA_OFE_MAX_IN_PORTS || out_port >= DADA_OFE_MAX_OUT_PORTS) return -2;
    if (in_format == 0u || out_format == 0u) return -3;

    HFI_MEMSET(cfg, 0, sizeof(*cfg));

    DADA_OFE_IMAGE_DESC *in_d = &cfg->in_images[0][in_port];
    HfiFillImageDesc(in_d, in_format, width, height,
                     (in_format == DADA_OFE_FMT_MIPI_10) ? 16u : 1u);
    in_d->bayer_order = in_bayer_order;
    in_d->pix_align = 0u; /* LSB */

    DADA_OFE_IMAGE_DESC *out_d = &cfg->out_images[0][out_port];
    HfiFillImageDesc(out_d, out_format, width, height, 1u);

    cfg->max_batch_size = 1u;
    cfg->num_passes = 1u;
    cfg->user_data = user_data;
    return 0;
}

static void SloutWriteU16(uint8_t *base, uint32_t off, uint16_t val) {
    HFI_MEMCPY(base + off, &val, sizeof(val));
}

static void SloutWriteU32(uint8_t *base, uint32_t off, uint32_t val) {
    HFI_MEMCPY(base + off, &val, sizeof(val));
}

static void SloutWriteI16(uint8_t *base, uint32_t off, int16_t val) {
    HFI_MEMCPY(base + off, &val, sizeof(val));
}

static void SloutWriteI32(uint8_t *base, uint32_t off, int32_t val) {
    HFI_MEMCPY(base + off, &val, sizeof(val));
}

static void OfeWriteCrc1d(uint8_t *base, uint32_t off, uint16_t input_size, uint16_t first_out, uint16_t last_out) {
    /* SL_V2_CRC1DParams { uint16_t inputSize, cropEnable, firstOut, lastOut } */
    SloutWriteU16(base, off + 0u, input_size);
    SloutWriteU16(base, off + 2u, 0u);
    SloutWriteU16(base, off + 4u, first_out);
    SloutWriteU16(base, off + 6u, last_out);
}

static uint16_t OfeDeriveMndsInterpReso(uint32_t phase_step) {
    /* Matches CAMERA_ICP_1.elf DeriveMNDSResolution (0x20768): scale = phase_step >> 21 (Q21) */
    const uint32_t scale = phase_step >> 21;
    if (scale < 4u) return 3u;
    if (scale < 8u) return 2u;
    if (scale < 16u) return 1u;
    return 0u;
}

static void OfeWriteMnds1d(uint8_t *base, uint32_t off, uint32_t phase_step,
                           uint16_t en, uint16_t in_len, uint16_t out_len) {
    /* SL_V2_MNScaleDownv23Striping1dOutputParams (0x20 B) */
    SloutWriteU32(base, off + 0x00u, 0u);                                  /* phase_init */
    SloutWriteU32(base, off + 0x04u, phase_step);                          /* phase_step */
    SloutWriteU16(base, off + 0x08u, en);                                  /* en */
    SloutWriteU16(base, off + 0x0Au, in_len);                              /* input_l */
    SloutWriteU16(base, off + 0x0Cu, out_len);                             /* output_l */
    SloutWriteU16(base, off + 0x0Eu, 0u);                                  /* pixel_offset */
    SloutWriteU16(base, off + 0x10u, OfeDeriveMndsInterpReso(phase_step)); /* interp_reso */
}

static void OfeWriteRange1d(uint8_t *base, uint32_t off, uint32_t first_px, uint32_t last_px) {
    SloutWriteI16(base, off + 0u, (int16_t)first_px);
    SloutWriteI16(base, off + 2u, (int16_t)last_px);
}

static void OfeFillCropBlock(uint8_t *crop_base, uint32_t luma_sz, uint32_t chroma_sz) {
    const uint16_t l_sz = (uint16_t)luma_sz;
    const uint16_t l_last = (uint16_t)(luma_sz - 1u);
    const uint16_t c_sz = (uint16_t)chroma_sz;
    const uint16_t c_last = (uint16_t)(chroma_sz - 1u);
    static const uint16_t kLumaCropOffs[] = {
        0x000u, /* preRemosaic */
        0x008u, /* prePdpcBpcGic */
        0x010u, /* preLsc */
        0x028u, /* idealRawOut */
        0x030u, /* preX2Upscalar */
        0x050u, /* chromaDownY */
        0x060u, /* postAnrChromaUpY */
        0x070u, /* preAnrChromaUpY */
        0x080u, /* mainInChromaUpY */
        0x0A8u, /* ChromaUpForYUV422ToYUV444Y */
        0x0B8u, /* preVsrUpscalar */
        0x0C0u, /* preMndsVideoY */
        0x0D0u, /* preMndsDispY */
        0x110u, /* videoFullOutY */
        0x130u, /* dispFullOutY */
    };
    static const uint16_t kChromaCropOffs[] = {
        0x058u, /* chromaDownC */
        0x0B0u, /* ChromaUpForYUV422ToYUV444C */
        0x0C8u, /* preMndsVideoC */
        0x0D8u, /* preMndsDispC */
        0x118u, /* videoFullOutC */
        0x138u, /* dispFullOutC */
    };
    for (uint32_t i = 0u; i < (uint32_t)(sizeof(kLumaCropOffs) / sizeof(kLumaCropOffs[0])); i++) {
        OfeWriteCrc1d(crop_base, kLumaCropOffs[i], l_sz, 0u, l_last);
    }
    for (uint32_t i = 0u; i < (uint32_t)(sizeof(kChromaCropOffs) / sizeof(kChromaCropOffs[0])); i++) {
        OfeWriteCrc1d(crop_base, kChromaCropOffs[i], c_sz, 0u, c_last);
    }
}

static void OfeFillScalarBlock(uint8_t *scalar_base, uint32_t luma_sz,
                               uint32_t chroma_in_sz, uint32_t chroma_out_sz,
                               uint16_t vid_chroma_ds_en, uint16_t disp_chroma_ds_en) {
    /* CAMERA_ICP_1.elf instBaseAddrs_Mnds & _MNDSInstanceOfe:
     *   +0x078 chromaDown : OFE_DOWNSCALE_MN_C_POST_BICA_1 (HDR/BICA domain — MUST be disabled in MAIN-only mode)
     *   +0x0D4 mndsVideoY : OFE_DOWNSCALE_MN_VID_OUT_Y (MAIN Video luma)
     *   +0x0F4 mndsVideoC : OFE_DOWNSCALE_MN_VID_OUT_C (MAIN Video chroma — 2:1 vertical decimation for NV12)
     *   +0x114 mndsDispY  : OFE_DOWNSCALE_MN_DISP_OUT_Y (MAIN Display luma)
     *   +0x134 mndsDispC  : OFE_DOWNSCALE_MN_DISP_OUT_C (MAIN Display chroma — 2:1 vertical decimation for NV12)
     * GetMNDSStepQ21 + MNDSAddStripeParamsV23 expect Q21 phase_step (1.0 = 0x200000, 2.0 = 0x400000). */
    const uint16_t vc_en   = (vid_chroma_ds_en && chroma_in_sz > chroma_out_sz) ? 1u : 0u;
    const uint32_t vc_step = vc_en ? 0x00400000u : 0x00200000u;
    const uint16_t vc_in   = vc_en ? (uint16_t)chroma_in_sz : (uint16_t)chroma_out_sz;
    const uint16_t dc_en   = (disp_chroma_ds_en && chroma_in_sz > chroma_out_sz) ? 1u : 0u;
    const uint32_t dc_step = dc_en ? 0x00400000u : 0x00200000u;
    const uint16_t dc_in   = dc_en ? (uint16_t)chroma_in_sz : (uint16_t)chroma_out_sz;
    OfeWriteMnds1d(scalar_base, 0x078u, 0x00200000u, 0u,    (uint16_t)chroma_out_sz, (uint16_t)chroma_out_sz);
    OfeWriteMnds1d(scalar_base, 0x0D4u, 0x00200000u, 0u,    (uint16_t)luma_sz,       (uint16_t)luma_sz);
    OfeWriteMnds1d(scalar_base, 0x0F4u, vc_step,     vc_en, vc_in,                   (uint16_t)chroma_out_sz);
    OfeWriteMnds1d(scalar_base, 0x114u, 0x00200000u, 0u,    (uint16_t)luma_sz,       (uint16_t)luma_sz);
    OfeWriteMnds1d(scalar_base, 0x134u, dc_step,     dc_en, dc_in,                   (uint16_t)chroma_out_sz);
}

static void OfeFillRangeBlock(uint8_t *range_base, uint32_t l0, uint32_t l1, uint32_t c0, uint32_t c1) {
    static const uint16_t kLumaRangeOffs[] = {
        0x000u, /* univPDPCBPC_In */
        0x004u, /* univRemo_In */
        0x008u, /* pdpcBpcGic_In */
        0x00Cu, /* abfBinCor_In */
        0x010u, /* lsc_In */
        0x018u, /* lcac_In */
        0x01Cu, /* demosaic_In */
        0x098u, /* us_preCrop_In */
        0x09Cu, /* us_preCrop_Out */
        0x0A0u, /* us_Out */
        0x0A4u, /* conv21_In */
        0x0A8u, /* videoDSLumaPreCrop_In */
        0x0ACu, /* videoDSLumaPreCrop_Out */
        0x0B0u, /* videoDSLuma_Out */
        0x0D8u, /* dispDSLumaPreCrop_In */
        0x0DCu, /* dispDSLumaPreCrop_Out */
        0x0E0u, /* dispDSLuma_Out */
    };
    static const uint16_t kChromaRangeOffs[] = {
        0x0B4u, /* videoDSChromaPreCrop_In */
        0x0B8u, /* videoDSChromaPreCrop_Out */
        0x0BCu, /* videoDSChroma_Out */
        0x0E4u, /* dispDSChromaPreCrop_In */
        0x0E8u, /* dispDSChromaPreCrop_Out */
        0x0ECu, /* dispDSChroma_Out */
    };
    for (uint32_t i = 0u; i < (uint32_t)(sizeof(kLumaRangeOffs) / sizeof(kLumaRangeOffs[0])); i++) {
        OfeWriteRange1d(range_base, kLumaRangeOffs[i], l0, l1);
    }
    for (uint32_t i = 0u; i < (uint32_t)(sizeof(kChromaRangeOffs) / sizeof(kChromaRangeOffs[0])); i++) {
        OfeWriteRange1d(range_base, kChromaRangeOffs[i], c0, c1);
    }
}

int DadaHfiBuildOfeSlout(uint8_t *slout_va, uint32_t slout_bytes,
                         uint32_t width, uint32_t height, uint32_t out_port, uint32_t skip_flags) {
    if (!slout_va || slout_bytes < DADA_OFE_SHMEM_SLOUT_BYTES) return -1;
    if (width < 64u || height < 64u || width > 0x10000u || height > 0x10000u ||
        (width & 1u) != 0u || (height & 1u) != 0u) return -2;
    if (out_port >= DADA_OFE_MAX_OUT_PORTS) return -3;

    /* Titan980 (SM8750) OFE hardware line buffer width is 448 pixels (CAMERA_ICP_1.elf
     * OfeCoreInfo980v1.lineBufferSize = 0x1C0). Exceeding 448 px per stripe immediately
     * overflows MAIN line buffers and triggers MAIN violationStatus = 0x2c on line 0. */
    const uint32_t stripe_limit = (skip_flags & DADA_ISP_OFE_FLAG_STRIPE256)
                                      ? 256u : DADA_OFE_MAX_STRIPE_WIDTH;
    const uint32_t num_stripes = (width > stripe_limit)
                                     ? ((width + stripe_limit - 1u) / stripe_limit)
                                     : 1u;
    if (num_stripes == 0u || num_stripes > DADA_OFE_SLOUT_MAX_STRIPES) return -4;
    if (DADA_OFE_SLOUT_STRIPE_OFFSET + num_stripes * DADA_OFE_SLOUT_STRIPE_STRIDE > slout_bytes) return -5;

    HFI_MEMSET(slout_va, 0, DADA_OFE_SHMEM_SLOUT_BYTES);
    /* Verified against CAMERA_ICP_1.elf DWARF (_OFE_StripingLibOutput 0x05DC & _Ofe_StripingLibOutPerStripe 0x06D8):
     *   +0x000         : int16_t structSize = 0x05DC (1500)
     *   +0x004         : OFE_PASS passID = 0 (OFE_FULL)
     *   +0x008..+0x057 : vCoordinate (FE0 +0x008, videoOut +0x030, dispOut +0x038)
     *   +0x058..+0x1B7 : vCrop (_Ofe_StripingLibOut1DCrop, 0x160 B)
     *   +0x1B8..+0x35F : vScalar (_Ofe_StripingLibOut1DScalar, 0x1A8 B)
     *   +0x360..+0x493 : vRange (_Ofe_StripingRanges, 0x134 B)
     *   +0x5B4 (1460)  : int16_t numStripes
     *   +0x5DC (1500)  : stripe[s] (_Ofe_StripingLibOutPerStripe, stride = 0x06D8 = 1752 B)
     *     +0x000         : int16_t structSize = 0x06D8 (1752)
     *     +0x004..+0x053 : hCoordinate (FE0 +0x004, videoOut +0x02C, dispOut +0x034)
     *     +0x054..+0x1B3 : hCrop (0x160 B)
     *     +0x1B4..+0x35B : hScalar (0x1A8 B)
     *     +0x35C..+0x48F : hRange (0x134 B)
     *     +0x490/+0x494  : leftStripe / rightStripe */
    /* HOST_CDM changes the auxiliary program only. All passes need a striping header. */
    SloutWriteI16(slout_va, 0x000u, (int16_t)DADA_OFE_SLOUT_HEADER_BYTES);
    SloutWriteU32(slout_va, 0x004u, 0u); /* OFE_FULL passID */
    SloutWriteU32(slout_va, 0x008u, 0u);
    SloutWriteU32(slout_va, 0x00Cu, height - 1u);
    const uint16_t disp_active = (out_port == DADA_OFE_OUT_PORT_DISPLAY_FULL) ? 1u : 0u;
    const uint16_t vid_active  = disp_active ? 0u : 1u;
    if (disp_active) {
        SloutWriteU32(slout_va, 0x038u, 0u);
        SloutWriteU32(slout_va, 0x03Cu, height - 1u);
    } else {
        SloutWriteU32(slout_va, 0x030u, 0u);
        SloutWriteU32(slout_va, 0x034u, height - 1u);
    }
    OfeFillCropBlock(slout_va + 0x058u, height, height / 2u);
    /* Conv21 performs horizontal-only 4:4:4 -> 4:2:2 decimation, so vertical chroma entering
     * preMndsVideoC (+0x0C8) / preMndsDispC (+0x0D8) is still full height; the active output
     * port's MNDS (mndsVideoC +0x0F4 or mndsDispC +0x134) performs 2:1 vertical decimation
     * (height -> height/2) while HDR-domain vScalar.chromaDown (+0x078) stays disabled. */
    OfeWriteCrc1d(slout_va + 0x058u, 0x0C8u, (uint16_t)height, 0u, (uint16_t)(height - 1u)); /* preMndsVideoC */
    OfeWriteCrc1d(slout_va + 0x058u, 0x0D8u, (uint16_t)height, 0u, (uint16_t)(height - 1u)); /* preMndsDispC */
    OfeFillScalarBlock(slout_va + 0x1B8u, height, height, height / 2u, vid_active, disp_active);
    OfeFillRangeBlock(slout_va + 0x360u, 0u, height - 1u, 0u, (height / 2u) - 1u);
    /* Vertical chroma pre-crop ranges match vCrop.preMnds{Video,Disp}C (0..height-1) before 2:1 MNDS */
    OfeWriteRange1d(slout_va + 0x360u, 0x0B4u, 0u, height - 1u); /* videoDSChromaPreCrop_In */
    OfeWriteRange1d(slout_va + 0x360u, 0x0B8u, 0u, height - 1u); /* videoDSChromaPreCrop_Out */
    OfeWriteRange1d(slout_va + 0x360u, 0x0E4u, 0u, height - 1u); /* dispDSChromaPreCrop_In */
    OfeWriteRange1d(slout_va + 0x360u, 0x0E8u, 0u, height - 1u); /* dispDSChromaPreCrop_Out */
    SloutWriteI16(slout_va, 1460u, (int16_t)num_stripes);

    uint32_t x_start = 0u;
    for (uint32_t s = 0u; s < num_stripes; s++) {
        const uint32_t rem_stripes = num_stripes - s;
        const uint32_t rem_w = width - x_start;
        uint32_t w_s;
        if (rem_stripes == 1u) {
            w_s = rem_w;
        } else {
            /* Prefer 64px interior boundaries (80 B MIPI_10 = 16-byte bus aligned) within <= 448 px */
            const uint32_t avg = (rem_w + rem_stripes - 1u) / rem_stripes;
            w_s = (avg + 63u) & ~63u;
            if (w_s > stripe_limit) w_s = stripe_limit;
            const uint32_t min_for_this = (rem_w > (rem_stripes - 1u) * stripe_limit)
                                              ? (rem_w - (rem_stripes - 1u) * stripe_limit)
                                              : 16u;
            const uint32_t max_for_this = (rem_w > (rem_stripes - 1u) * 16u)
                                              ? (rem_w - (rem_stripes - 1u) * 16u)
                                              : (rem_w - (rem_stripes - 1u) * 2u);
            if (w_s > max_for_this) {
                w_s = max_for_this & ~15u;
                if (w_s == 0u || w_s > max_for_this) w_s = max_for_this & ~1u;
            }
            if (w_s < min_for_this) {
                w_s = (min_for_this + 1u) & ~1u;
            }
        }
        const uint32_t x_end = x_start + w_s - 1u;
        const uint32_t base = DADA_OFE_SLOUT_STRIPE_OFFSET + s * DADA_OFE_SLOUT_STRIPE_STRIDE;

        SloutWriteI16(slout_va, base + 0x000u, (int16_t)DADA_OFE_SLOUT_STRIPE_STRIDE);
        if (!(skip_flags & DADA_ISP_OFE_FLAG_DIAG_NOFE)) {
            SloutWriteU32(slout_va, base + 0x004u, x_start);
            SloutWriteU32(slout_va, base + 0x008u, x_end);
        }
        if (!(skip_flags & DADA_ISP_OFE_FLAG_DIAG_NOWE)) {
            if (disp_active) {
                SloutWriteU32(slout_va, base + 0x034u, x_start);
                SloutWriteU32(slout_va, base + 0x038u, x_end);
            } else {
                SloutWriteU32(slout_va, base + 0x02Cu, x_start);
                SloutWriteU32(slout_va, base + 0x030u, x_end);
            }
        }
        OfeFillCropBlock(slout_va + base + 0x054u, w_s, w_s / 2u);
        /* Conv21 halves horizontal chroma. Keep Q21 unity on that axis.
         * Run 21 had V phase 0x400000 but stripe MODULE_CFG 0 on video C.
         * Enable the active stripe instance for the vertical 2:1 operation. */
        OfeFillScalarBlock(slout_va + base + 0x1B4u, w_s, w_s / 2u, w_s / 2u, 0u, 0u);
        if (out_port == DADA_OFE_OUT_PORT_VIDEO_FULL || disp_active) {
            const uint32_t chroma = disp_active ? 0x134u : 0x0F4u;
            SloutWriteU16(slout_va, base + 0x1B4u + chroma + 0x08u, 1u);
        }
        OfeFillRangeBlock(slout_va + base + 0x35Cu, x_start, x_end, x_start / 2u, ((x_start + w_s) / 2u) - 1u);
        SloutWriteI32(slout_va, base + 0x490u, (s == 0u) ? 1 : 0);
        SloutWriteI32(slout_va, base + 0x494u, (s + 1u == num_stripes) ? 1 : 0);
        SloutWriteU16(slout_va, base + 0x508u, 1u);  /* SL_V2_Demosaicv39OutputParams.enable */
        SloutWriteU32(slout_va, base + 0x674u, w_s); /* SL_V2_Conv21StripingOutputParams.input_image_line_width */
        x_start += w_s;
    }
    return 0;
}

int DadaHfiBuildOfeIqSettings(uint8_t *iq_va, uint32_t iq_bytes,
                              uint32_t in_format, uint32_t out_port, uint32_t out_format) {
    if (!iq_va || iq_bytes < DADA_OFE_IQ_SETTINGS_BYTES) return -1;
    if (in_format == 0u || out_format == 0u || out_port >= DADA_OFE_MAX_OUT_PORTS) return -2;

    HFI_MEMSET(iq_va, 0, DADA_OFE_IQ_SETTINGS_BYTES);
    uint32_t unpack_mode = DADA_OFE_UNPACK_MIPI_10;
    switch (in_format) {
        case DADA_OFE_FMT_MIPI_10:        unpack_mode = DADA_OFE_UNPACK_MIPI_10; break;
        case DADA_OFE_FMT_PD_10:          unpack_mode = DADA_OFE_UNPACK_PLAIN_16_10; break;
        case DADA_OFE_FMT_LINEAR_TP_10:
        case DADA_OFE_FMT_UBWC_TP_10:     unpack_mode = DADA_OFE_UNPACK_TP_10; break;
        case DADA_OFE_FMT_LINEAR_PLAIN_8: unpack_mode = DADA_OFE_UNPACK_PLAIN_8; break;
        case DADA_OFE_FMT_LINEAR_P010:    unpack_mode = DADA_OFE_UNPACK_PLAIN_16_10; break;
        case DADA_OFE_FMT_LINEAR_PLAIN_16:unpack_mode = DADA_OFE_UNPACK_PLAIN_16_16; break;
        default:                          unpack_mode = DADA_OFE_UNPACK_MIPI_10; break;
    }
    /* _OfePassIQSettings (0x0290 B, CAMERA_ICP_1.elf DWARF):
     *   +0x000 topConfig0: FE0_UNPACK_MODE[4:0], plus DISP/VID_DS4_R2PD_DISABLE (bits 17..18)
     *          when DS4 write clients are unused (masked by configTopCore 0x8fff7200).
     *   +0x008 mainDemuxParameters: left 0 (bypass) — ANCHOR_CLC_DEMOSAIC already converts
     *          Bayer RAW -> RGB before MAIN, and MAIN_PP_CLC_DEMUX gains are unprogrammed without CDM.
     *   +0x01C mainColorTransformParameters: MUST stay 0 (bypass) when cdmProgramAddr == 0 —
     *          _OFEColorTransformParameters is 4 B (moduleCfg only) while the 3x3 matrix coeffs
     *          live in CDM; enabling EN=1 with power-on-reset zero matrix multiplies all pixels by 0!
     *   +0x074 mainConv21Parameters: EN=1 (bit 0) for 4:4:4->4:2:2 horizontal chroma
     *   +0x0DC anchorDemosaicParameters: EN=1 (bit 0) for Bayer RAW -> RGB before MAIN
     *   +0x140/+0x158 video/displayRoundAndClampParameters: [0..255] for 8-bit NV12 */
    uint32_t top_cfg0 = (unpack_mode & 0x1Fu);
    if (out_port == DADA_OFE_OUT_PORT_VIDEO_FULL || out_port == DADA_OFE_OUT_PORT_DISPLAY_FULL) {
        top_cfg0 |= DADA_OFE_TOP_CFG0_DISP_DS4_R2PD_DIS | DADA_OFE_TOP_CFG0_VID_DS4_R2PD_DIS;
    }
    SloutWriteU32(iq_va, 0x000u, top_cfg0);
    if (in_format == DADA_OFE_FMT_MIPI_10 || in_format == DADA_OFE_FMT_PD_10 ||
        in_format == DADA_OFE_FMT_LINEAR_PLAIN_16) {
        SloutWriteU32(iq_va, 0x0DCu, 1u); /* OFE_OFE_0_ANCHOR_CLC_DEMOSAIC_MODULE_CFG.EN */
    }
    if (DadaHfiFormatIsTwoPlane(out_format)) {
        SloutWriteU32(iq_va, 0x074u, 1u);
    }
    const uint32_t clamp_max = (out_format == DADA_OFE_FMT_LINEAR_P010 || out_format == DADA_OFE_FMT_UBWC_P010 ||
                                out_format == DADA_OFE_FMT_LINEAR_TP_10 || out_format == DADA_OFE_FMT_UBWC_TP_10)
                                   ? 1023u : 255u;
    /* Populate both video (+0x140) and display (+0x158) RoundAndClamp ranges [0..clamp_max] */
    static const uint32_t kRcOffs[2] = { 0x140u, 0x158u };
    for (uint32_t i = 0u; i < 2u; i++) {
        const uint32_t rc_off = kRcOffs[i];
        SloutWriteU32(iq_va, rc_off + 0x00u, 0u);        /* lumaClampParameters.clampMin */
        SloutWriteU32(iq_va, rc_off + 0x04u, clamp_max); /* lumaClampParameters.clampMax */
        SloutWriteU32(iq_va, rc_off + 0x08u, 0u);        /* chromaClampParameters.clampMin */
        SloutWriteU32(iq_va, rc_off + 0x0Cu, clamp_max); /* chromaClampParameters.clampMax */
    }
    return 0;
}

void DadaHfiApplyOfeIqDiag(uint8_t *iq_va, uint32_t flags) {
    if (!iq_va) return;
    if (flags & DADA_ISP_OFE_FLAG_DIAG_NO_DEMOSAIC) {
        SloutWriteU32(iq_va, 0x0DCu, 0u); /* OFE_OFE_0_ANCHOR_CLC_DEMOSAIC_MODULE_CFG.EN */
    }
    if (flags & DADA_ISP_OFE_FLAG_DIAG_NO_CONV21) {
        SloutWriteU32(iq_va, 0x074u, 0u); /* OFE_OFE_0_MAIN_PP_CLC_CONV21_MODULE_CFG.EN */
    }
}

int DadaHfiSetOfeIqSettings(DADA_OFE_FRAME_PROCESS *fp, uint32_t iq_iova, uint32_t iq_bytes) {
    if (!fp || iq_iova == 0u || iq_bytes < DADA_OFE_IQ_SETTINGS_BYTES) return -1;
    fp->aux1_addr = iq_iova;
    fp->aux1_size = iq_bytes;
    fp->passes[0].pass_hdr[6] = 0u;       /* iqSettingOffset within iqSettingsAddr */
    fp->passes[0].pass_hdr[7] = iq_bytes; /* iqSettingSize */
    return 0;
}

uint32_t DadaHfiEncodeCdmBaseLength(uint32_t payload_bytes) {
    /* CAMERA_ICP_1.elf cdmpayload.h _cdm_base_length & cdmtools.c (0x0001c601 addmi -4096):
     * bits [31:12] = LEN = payload_bytes - 1 (20-bit byte count minus 1), bits [11:0] = RESERVED (0). */
    if (payload_bytes < 4u || (payload_bytes & 3u) != 0u || payload_bytes > 0x100000u) return 0u;
    return ((payload_bytes - 1u) << 12u);
}

int DadaHfiBuildCdmRegRandomProgram(uint8_t *cdm_prog_va, uint32_t cdm_prog_bytes,
                                    uint32_t cdm_prog_iova, uint32_t program_type,
                                    const DADA_CDM_REG_PAIR *pairs, uint32_t num_pairs,
                                    uint32_t *out_array_bytes, uint32_t *out_total_bytes) {
    if (!cdm_prog_va || !pairs || num_pairs == 0u || num_pairs > 0xFFFFu) return -1;
    if (cdm_prog_iova == 0u || (cdm_prog_iova & 3u) != 0u) return -2;

    const uint64_t payload_bytes64 = 4ULL + (uint64_t)num_pairs * 8ULL;
    const uint64_t total_bytes64 = (uint64_t)DADA_OFE_HOST_CDM_PAYLOAD_OFF + payload_bytes64;
    if (payload_bytes64 > 0x100000ULL || total_bytes64 > (uint64_t)cdm_prog_bytes) return -3;
    if ((uint64_t)cdm_prog_iova + total_bytes64 > 0x100000000ULL) return -4;

    for (uint32_t i = 0u; i < num_pairs; i++) {
        if ((pairs[i].reg_offset & 3u) != 0u || pairs[i].reg_offset > 0x00FFFFFFu) return -5;
    }

    const uint32_t payload_bytes = (uint32_t)payload_bytes64;
    const uint32_t total_bytes = (uint32_t)total_bytes64;
    const uint32_t array_bytes = (uint32_t)sizeof(DADA_HFI_CDM_PROGRAM_ARRAY);
    const uint32_t len_field = DadaHfiEncodeCdmBaseLength(payload_bytes);
    if (len_field == 0u) return -6;

    HFI_MEMSET(cdm_prog_va, 0, total_bytes);

    /* Populate _CDMProgramArray at +0x0000 (0x20 B) */
    DADA_HFI_CDM_PROGRAM_ARRAY hdr;
    HFI_MEMSET(&hdr, 0, sizeof(hdr));
    hdr.allocator = 0u;
    hdr.num_programs = 1u;
    hdr.programs[0].base = cdm_prog_iova + DADA_OFE_HOST_CDM_PAYLOAD_OFF;
    hdr.programs[0].len_and_reserved = len_field;
    hdr.programs[0].program_type = program_type;
    hdr.programs[0].uid = 0u;
    hdr.programs[0].has_single_reg = 0u;
    hdr.programs[0].buf_alloc_internally = 0u;
    HFI_MEMCPY(cdm_prog_va, &hdr, sizeof(hdr));

    /* Emit Titan CDM 1.1 CDM_REG_RANDOM_CMD (0x04) stream at +0x0040 */
    uint8_t *p = cdm_prog_va + DADA_OFE_HOST_CDM_PAYLOAD_OFF;
    const uint32_t cmd_hdr = (DADA_CDM_CMD_REG_RANDOM << 24u) | (num_pairs & 0xFFFFu);
    SloutWriteU32(p, 0u, cmd_hdr);
    for (uint32_t i = 0u; i < num_pairs; i++) {
        SloutWriteU32(p, 4u + i * 8u, pairs[i].reg_offset & 0x00FFFFFFu);
        SloutWriteU32(p, 8u + i * 8u, pairs[i].value);
    }

    if (out_array_bytes) *out_array_bytes = array_bytes;
    if (out_total_bytes) *out_total_bytes = total_bytes;
    return 0;
}

int DadaHfiBuildOfeHostCdm(uint8_t *cdm_prog_va, uint32_t cdm_prog_bytes,
                           uint32_t cdm_prog_iova, uint32_t out_port, uint32_t out_format,
                           uint32_t *out_array_bytes, uint32_t *out_total_bytes) {
    if (!cdm_prog_va || out_port >= DADA_OFE_MAX_OUT_PORTS || out_format == 0u) return -1;

    /* Titan980 chipInfoTitan980v1.isCrcMSBalignment (+0x9C) == 1:
     * Touch ONLY the active output port's CRC instances (never write disabled DISP_FULL CRC
     * when OutPort == VIDEO_FULL, or vice versa) plus explicit MAIN_COLOR_XFORM bypass (0x004F60 = 0).
     * Every register offset is verified against CAMERA_ICP_1.elf ofeSwiOffsets & CrcAddPassParamsV13. */
    const uint32_t clamp_max_msb = (out_format == DADA_OFE_FMT_LINEAR_P010 || out_format == DADA_OFE_FMT_UBWC_P010 ||
                                    out_format == DADA_OFE_FMT_LINEAR_TP_10 || out_format == DADA_OFE_FMT_UBWC_TP_10)
                                       ? (1023u << 4u)
                                       : (255u << 6u);
    const uint32_t crc_bases[2] = {
        (out_port == DADA_OFE_OUT_PORT_DISPLAY_FULL) ? DADA_OFE_REG_CRC_DISP_FULL_Y_BASE
                                                     : DADA_OFE_REG_CRC_VID_FULL_Y_BASE,
        (out_port == DADA_OFE_OUT_PORT_DISPLAY_FULL) ? DADA_OFE_REG_CRC_DISP_FULL_C_BASE
                                                     : DADA_OFE_REG_CRC_VID_FULL_C_BASE,
    };

    DADA_CDM_REG_PAIR pairs[13];
    uint32_t n = 0u;
    pairs[n].reg_offset = DADA_OFE_REG_MAIN_COLOR_XFORM_BASE; pairs[n].value = 0u; n++;
    for (uint32_t c = 0u; c < 2u; c++) {
        const uint32_t base = crc_bases[c];
        pairs[n].reg_offset = base + DADA_OFE_CRC_OFF_CH0_CLAMP_MIN; pairs[n].value = 0u;            n++;
        pairs[n].reg_offset = base + DADA_OFE_CRC_OFF_CH1_CLAMP_MIN; pairs[n].value = 0u;            n++;
        pairs[n].reg_offset = base + DADA_OFE_CRC_OFF_CH2_CLAMP_MIN; pairs[n].value = 0u;            n++;
        pairs[n].reg_offset = base + DADA_OFE_CRC_OFF_CH0_CLAMP_MAX; pairs[n].value = clamp_max_msb; n++;
        pairs[n].reg_offset = base + DADA_OFE_CRC_OFF_CH1_CLAMP_MAX; pairs[n].value = clamp_max_msb; n++;
        pairs[n].reg_offset = base + DADA_OFE_CRC_OFF_CH2_CLAMP_MAX; pairs[n].value = clamp_max_msb; n++;
    }

    return DadaHfiBuildCdmRegRandomProgram(cdm_prog_va, cdm_prog_bytes, cdm_prog_iova,
                                           DADA_HFI_CDM_PROG_TYPE_GENERIC, pairs, n,
                                           out_array_bytes, out_total_bytes);
}

int DadaHfiSetOfeHostCdm(DADA_OFE_FRAME_PROCESS *fp, uint32_t cdm_prog_iova,
                         uint32_t array_bytes, uint32_t total_bytes) {
    if (!fp) return -1;
    if (cdm_prog_iova == 0u && array_bytes == 0u && total_bytes == 0u) {
        fp->aux0_addr = 0u;
        fp->aux0_size = 0u;
        fp->passes[0].pass_hdr[0] = 0u;
        fp->passes[0].pass_hdr[1] = 0u;
        return 0;
    }
    if (cdm_prog_iova == 0u || (cdm_prog_iova & 3u) != 0u) return -2;
    if (array_bytes < (uint32_t)sizeof(DADA_HFI_CDM_PROGRAM_ARRAY) || total_bytes < array_bytes) return -3;
    if ((uint64_t)cdm_prog_iova + (uint64_t)total_bytes > 0x100000000ULL) return -4;

    fp->aux0_addr = cdm_prog_iova;        /* +0x3E46C cdmProgramAddr (unshifted PA) */
    fp->aux0_size = total_bytes;          /* +0x3E470 cdmProgramTotalSize */
    fp->passes[0].pass_hdr[0] = 0u;       /* cdmProgramArrayOffset (PatchOfeFrameProcess adds cdmProgramAddr) */
    fp->passes[0].pass_hdr[1] = array_bytes; /* cdmProgramArraySize */
    return 0;
}

int DadaHfiSetIpeHostCdm(DADA_IPE_FRAME_PROCESS *fp, uint32_t cdm_prog_base_iova,
                         uint32_t pre_ltm_offset, uint32_t post_ltm_offset) {
    if (!fp) return -1;
    if (cdm_prog_base_iova == 0u && pre_ltm_offset == 0u && post_ltm_offset == 0u) {
        fp->cmd_data.cdm_program_array[0] = 0u;
        fp->cmd_data.cdm_program_array[1] = 0u;
        fp->cmd_data.cdm_program_array[2] = 0u;
        return 0;
    }
    if (cdm_prog_base_iova == 0u || (cdm_prog_base_iova & 3u) != 0u ||
        (pre_ltm_offset & 3u) != 0u || (post_ltm_offset & 3u) != 0u) return -2;
    fp->cmd_data.cdm_program_array[0] = cdm_prog_base_iova; /* +0x20 cdmProgramArrayBase */
    fp->cmd_data.cdm_program_array[1] = pre_ltm_offset;     /* +0x24 cdmProgramArrayPreLtmAddr */
    fp->cmd_data.cdm_program_array[2] = post_ltm_offset;    /* +0x28 cdmProgramArrayPostLtmAddr */
    return 0;
}

static int HfiIsValidFrameBufIova(uint32_t iova, int allow_zero) {
    if (iova == 0u) return allow_zero ? 1 : 0;
    if ((iova & (DADA_HFI_ADDR_EXTN_ALIGN - 1u)) != 0u) return 0;
    return (iova >> DADA_HFI_ADDR_EXTN_SHIFT) != 0u;
}

static uint32_t HfiEncodeFrameBufPtr(uint32_t iova) {
    /* Titan980 (SM8750) CAMERA_ICP.elf & CAMERA_ICP_1.elf both have chipInfo.addressExtnEnabled (+0x8C) == 1:
     * FillFetchEnginePassRegisters, FillFetchEngineStripeRegisters, OfeFillWriteEngineStripeRegisters,
     * AddWriteClientRegistersToPass, addOffsetToImgAddress, getAddressInScratch, and getTFRAddressInScratch
     * ALL treat FrameBufferPtr (buf_ptr[]) as PA >> 8 (256-byte units), while strip_lib_out_addr,
     * iq_settings_addr, aux1_addr, and cdm_buf_addr remain unshifted 32-bit CPU/CDM byte addresses. */
    return iova >> DADA_HFI_ADDR_EXTN_SHIFT;
}

int DadaHfiBuildOfeFrameProcess(DADA_OFE_FRAME_PROCESS *fp, uint32_t request_id,
                                uint32_t in_port, uint32_t in_iova,
                                uint32_t out_port, uint32_t out_y_iova, uint32_t out_uv_iova,
                                uint32_t slout_iova, uint32_t slout_size,
                                uint32_t cdm_buf_iova, uint32_t cdm_buf_size) {
    if (!fp || !slout_iova || !cdm_buf_iova || !cdm_buf_size) return -1;
    if (!HfiIsValidFrameBufIova(in_iova, 0) ||
        !HfiIsValidFrameBufIova(out_y_iova, 0) ||
        !HfiIsValidFrameBufIova(out_uv_iova, 1)) return -1;
    if (in_port >= DADA_OFE_MAX_IN_PORTS || out_port >= DADA_OFE_MAX_OUT_PORTS) return -2;

    HFI_MEMSET(fp, 0, sizeof(*fp));

    fp->num_passes = 1u;
    fp->passes[0].pass_hdr[2] = 0u;          /* stripingLibOutOffset */
    fp->passes[0].pass_hdr[3] = slout_size;  /* stripingLibOutSize */
    fp->passes[0].in_bufs[0][in_port].buf_ptr[0] = HfiEncodeFrameBufPtr(in_iova);
    fp->passes[0].out_bufs[0][out_port].buf_ptr[0] = HfiEncodeFrameBufPtr(out_y_iova);
    fp->passes[0].out_bufs[0][out_port].buf_ptr[1] = HfiEncodeFrameBufPtr(out_uv_iova);
    fp->passes[0].skip_pass = 0u; /* 0 = run pass, 1 = skip pass */

    fp->max_num_cores = 0u; /* domainId = 0 (non-secure; matches SM8750 DT domain-id & IPE0) */
    fp->request_id = request_id;
    fp->frame_op_mode = DADA_OFE_OPMODE_NRT;
    fp->frames_in_batch = 1u;
    fp->reconfig_io_flag = 0u;
    fp->strip_lib_out_addr = slout_iova;
    fp->strip_lib_out_size = slout_size;
    fp->cdm_buf_addr = cdm_buf_iova;
    fp->cdm_buf_size = cdm_buf_size;
    return 0;
}

static uint32_t HfiReadU32(const uint8_t *base, uint32_t off) {
    uint32_t v = 0u;
    HFI_MEMCPY(&v, base + off, sizeof(v));
    return v;
}

static int16_t HfiReadI16(const uint8_t *base, uint32_t off) {
    int16_t v = 0;
    HFI_MEMCPY(&v, base + off, sizeof(v));
    return v;
}

int DadaHfiValidateOfeFrame(const DADA_OFE_CONFIG_IO *cfg,
                            const uint8_t *slout_va, uint32_t slout_bytes,
                            const DADA_OFE_FRAME_PROCESS *fp,
                            uint32_t in_port, uint32_t out_port,
                            uint32_t require_pa8_align) {
    if (!cfg || !slout_va || slout_bytes < DADA_OFE_SHMEM_SLOUT_BYTES || !fp) return -1;
    if (in_port >= DADA_OFE_MAX_IN_PORTS || out_port >= DADA_OFE_MAX_OUT_PORTS) return -2;

    const DADA_OFE_IMAGE_DESC *in_d = &cfg->in_images[0][in_port];
    const DADA_OFE_IMAGE_DESC *out_d = &cfg->out_images[0][out_port];
    if (in_d->format == 0u || in_d->width < 64u || in_d->height < 64u || in_d->buf_layout[0].stride == 0u) return -3;
    if (out_d->format == 0u || out_d->width < 64u || out_d->height < 64u || out_d->buf_layout[0].stride == 0u) return -4;
    if (in_d->reserved_1c[0] != (uint32_t)(DadaHfiFormatIsUbwc(in_d->format) ? 4u : 0u) ||
        in_d->reserved_1c[2] != 0u) return -5;
    if (out_d->reserved_1c[0] != (uint32_t)(DadaHfiFormatIsUbwc(out_d->format) ? 4u : 0u) ||
        out_d->reserved_1c[2] != 0u) return -6;

    /* This builder populates and validates exactly one pass and one batch slot. */
    if (cfg->num_passes != 1u || fp->num_passes != 1u || fp->frames_in_batch != 1u ||
        fp->passes[0].skip_pass != 0u) return -7;
    if (fp->strip_lib_out_addr == 0u || fp->strip_lib_out_size < DADA_OFE_SHMEM_SLOUT_BYTES) return -8;
    if (fp->cdm_buf_addr == 0u || fp->cdm_buf_size < 0x10000u) return -9;
    if (fp->aux0_addr != 0u) {
        if ((fp->aux0_addr & 3u) != 0u ||
            fp->aux0_size < (uint32_t)sizeof(DADA_HFI_CDM_PROGRAM_ARRAY) ||
            fp->passes[0].pass_hdr[1] < (uint32_t)sizeof(DADA_HFI_CDM_PROGRAM_ARRAY) ||
            (uint64_t)fp->passes[0].pass_hdr[0] + (uint64_t)fp->passes[0].pass_hdr[1] > (uint64_t)fp->aux0_size) {
            return -9;
        }
    }

    const uint32_t in_iova = fp->passes[0].in_bufs[0][in_port].buf_ptr[0];
    const uint32_t out_y = fp->passes[0].out_bufs[0][out_port].buf_ptr[0];
    const uint32_t out_uv = fp->passes[0].out_bufs[0][out_port].buf_ptr[1];
    if (in_iova == 0u || out_y == 0u) return -10;
    if (DadaHfiFormatIsTwoPlane(out_d->format) && out_uv == 0u) return -11;
    if (require_pa8_align) {
        /* For <4 GiB DDR with Titan980 addressExtnEnabled == 1, FrameBufferPtr is PA >> 8 (top byte == 0),
         * while CPU/CDM pointers (strip_lib_out_addr, cdm_buf_addr) are unshifted and 256B-aligned. */
        if ((in_iova & 0xFF000000u) != 0u || (out_y & 0xFF000000u) != 0u ||
            (DadaHfiFormatIsTwoPlane(out_d->format) && (out_uv & 0xFF000000u) != 0u) ||
            (fp->strip_lib_out_addr & 0xFFu) != 0u || (fp->cdm_buf_addr & 0xFFu) != 0u) {
            return -12;
        }
    }

    const int16_t hdr_size = HfiReadI16(slout_va, 0x000u);
    if (hdr_size != (int16_t)DADA_OFE_SLOUT_HEADER_BYTES) return -13;
    const int16_t num_stripes = HfiReadI16(slout_va, 1460u);
    if (num_stripes < 1 || (uint32_t)num_stripes > DADA_OFE_SLOUT_MAX_STRIPES) return -13;
    if ((uint64_t)DADA_OFE_SLOUT_STRIPE_OFFSET + (uint64_t)(uint32_t)num_stripes * DADA_OFE_SLOUT_STRIPE_STRIDE >
        (uint64_t)slout_bytes ||
        (uint64_t)DADA_OFE_SLOUT_STRIPE_OFFSET + (uint64_t)(uint32_t)num_stripes * DADA_OFE_SLOUT_STRIPE_STRIDE >
        (uint64_t)fp->strip_lib_out_size) {
        return -13;
    }
    if (in_d->width > DADA_OFE_MAX_STRIPE_WIDTH && num_stripes < 2) return -13;

    if (in_port == DADA_OFE_IN_PORT_FE0) {
        const uint32_t fe_v0 = HfiReadU32(slout_va, 0x008u);
        const uint32_t fe_v1 = HfiReadU32(slout_va, 0x00Cu);
        if (fe_v1 <= fe_v0 || fe_v1 >= in_d->height) return -14;
    }
    const uint32_t we_voff = (out_port == DADA_OFE_OUT_PORT_DISPLAY_FULL) ? 0x038u : 0x030u;
    const uint32_t we_hoff = (out_port == DADA_OFE_OUT_PORT_DISPLAY_FULL) ? 0x034u : 0x02Cu;
    const uint32_t we_v0 = HfiReadU32(slout_va, we_voff);
    const uint32_t we_v1 = HfiReadU32(slout_va, we_voff + 4u);
    if (we_v1 <= we_v0 || we_v1 >= out_d->height) return -15;

    uint32_t next_fe_x = 0u;
    uint32_t next_we_x = 0u;
    for (uint32_t s = 0u; s < (uint32_t)num_stripes; s++) {
        const uint32_t base = DADA_OFE_SLOUT_STRIPE_OFFSET + s * DADA_OFE_SLOUT_STRIPE_STRIDE;
        if (HfiReadI16(slout_va, base + 0x000u) != (int16_t)DADA_OFE_SLOUT_STRIPE_STRIDE) {
            return -13;
        }
        const uint32_t ls = HfiReadU32(slout_va, base + 0x490u);
        const uint32_t rs = HfiReadU32(slout_va, base + 0x494u);
        if (ls != ((s == 0u) ? 1u : 0u) || rs != ((s + 1u == (uint32_t)num_stripes) ? 1u : 0u)) {
            return -13;
        }
        if (in_port == DADA_OFE_IN_PORT_FE0) {
            const uint32_t fe_h0 = HfiReadU32(slout_va, base + 0x004u);
            const uint32_t fe_h1 = HfiReadU32(slout_va, base + 0x008u);
            if (fe_h0 != next_fe_x || fe_h1 <= fe_h0 || fe_h1 >= in_d->width ||
                (fe_h1 - fe_h0 + 1u) > DADA_OFE_MAX_STRIPE_WIDTH) {
                return -14;
            }
            next_fe_x = fe_h1 + 1u;
        }
        const uint32_t we_h0 = HfiReadU32(slout_va, base + we_hoff);
        const uint32_t we_h1 = HfiReadU32(slout_va, base + we_hoff + 4u);
        if (we_h0 != next_we_x || we_h1 <= we_h0 || we_h1 >= out_d->width ||
            (we_h1 - we_h0 + 1u) > DADA_OFE_MAX_STRIPE_WIDTH) {
            return -15;
        }
        next_we_x = we_h1 + 1u;
    }
    if (in_port == DADA_OFE_IN_PORT_FE0 && next_fe_x != in_d->width) return -14;
    if (next_we_x != out_d->width) return -15;
    return 0;
}

static void HfiWriteU16(uint8_t *base, uint32_t off, uint16_t val) {
    HFI_MEMCPY(base + off, &val, sizeof(val));
}

static void HfiWriteU32(uint8_t *base, uint32_t off, uint32_t val) {
    HFI_MEMCPY(base + off, &val, sizeof(val));
}

int DadaHfiConfigureIpeRefImages(DADA_IPE_CONFIG_IO *cfg, uint32_t width, uint32_t height,
                                 uint32_t ds_fmt, uint32_t ref_flags) {
    if (!cfg || width < 64u || height < 64u || width > 16384u || height > 16384u ||
        (width & 1u) != 0u || (height & 1u) != 0u) return -1;
    if (!DadaHfiIpeDsFormatSupported(ds_fmt)) return -2;

    if (ref_flags & 0x0040u) {
        const uint32_t divs[4] = { 1u, 4u, 16u, 64u };
        for (uint32_t k = 0u; k < 4u; k++) {
            uint32_t rw = (width / divs[k]) & ~1u;
            uint32_t rh = (height / divs[k]) & ~1u;
            if (rw < 8u) rw = 8u;
            if (rh < 8u) rh = 8u;
            uint32_t fmt = (k == 0u) ? DADA_OFE_FMT_LINEAR_NV12 : ds_fmt;
            HfiFillImageDesc(&cfg->cmd_data.images[10u + k], fmt, rw, rh, 64u);
        }
    }
    if (ref_flags & 0x0020u) {
        const uint32_t divs[3] = { 4u, 16u, 64u };
        for (uint32_t k = 0u; k < 3u; k++) {
            uint32_t rw = (width / divs[k]) & ~1u;
            uint32_t rh = (height / divs[k]) & ~1u;
            if (rw < 8u) rw = 8u;
            if (rh < 8u) rh = 8u;
            HfiFillImageDesc(&cfg->cmd_data.images[1u + k], ds_fmt, rw, rh, 64u);
        }
    }
    if (ref_flags & 0x0010u) {
        const uint32_t divs[4] = { 1u, 4u, 16u, 64u };
        for (uint32_t k = 0u; k < 4u; k++) {
            uint32_t rw = (width / divs[k]) & ~1u;
            uint32_t rh = (height / divs[k]) & ~1u;
            if (rw < 8u) rw = 8u;
            if (rh < 8u) rh = 8u;
            uint32_t fmt = (k == 0u) ? DADA_OFE_FMT_LINEAR_NV12 : ds_fmt;
            HfiFillImageDesc(&cfg->cmd_data.images[4u + k], fmt, rw, rh, 64u);
        }
    }
    if (ref_flags & 0x0100u) {
        /* Main_Tf1_Tf4 minimal reference loop: OUT_REF + OUT_REF_DS_4 + IN_REF + IN_REF_DS_4 (no DS_16/DS_64) */
        const uint32_t w4 = ((width / 4u) & ~1u) >= 8u ? ((width / 4u) & ~1u) : 8u;
        const uint32_t h4 = ((height / 4u) & ~1u) >= 8u ? ((height / 4u) & ~1u) : 8u;
        HfiFillImageDesc(&cfg->cmd_data.images[DADA_IPE_IMG_OUT_REF],      DADA_OFE_FMT_LINEAR_NV12, width, height, 64u);
        HfiFillImageDesc(&cfg->cmd_data.images[DADA_IPE_IMG_OUT_REF_DS_4], ds_fmt, w4, h4, 64u);
        HfiFillImageDesc(&cfg->cmd_data.images[DADA_IPE_IMG_IN_REF],       DADA_OFE_FMT_LINEAR_NV12, width, height, 64u);
        HfiFillImageDesc(&cfg->cmd_data.images[DADA_IPE_IMG_IN_REF_DS_4],  ds_fmt, w4, h4, 64u);
    }
    if (ref_flags & 0x0200u) {
        /* SM8750 TOPOLOGY_TYPE_DEFAULT NRT (Snapshot passes): OUT_REF + OUT_REF_DS_4 + OUT_REF_DS_64 (no OUT_REF_DS_16) */
        const uint32_t divs[3] = { 1u, 4u, 64u };
        const uint32_t ids[3]  = { DADA_IPE_IMG_OUT_REF, DADA_IPE_IMG_OUT_REF_DS_4, DADA_IPE_IMG_OUT_REF_DS_64 };
        for (uint32_t k = 0u; k < 3u; k++) {
            uint32_t rw = (width / divs[k]) & ~1u;
            uint32_t rh = (height / divs[k]) & ~1u;
            if (rw < 8u) rw = 8u;
            if (rh < 8u) rh = 8u;
            uint32_t fmt = (k == 0u) ? DADA_OFE_FMT_LINEAR_NV12 : ds_fmt;
            HfiFillImageDesc(&cfg->cmd_data.images[ids[k]], fmt, rw, rh, 64u);
        }
    }
    if (ref_flags & 0x0370u) {
        cfg->cmd_data.topology_type = DADA_IPE_TOPOLOGY_DEFAULT;
    }
    return 0;
}

void DadaHfiComputeAspectCrop(uint32_t in_w, uint32_t in_h,
                              uint32_t out_w, uint32_t out_h,
                              uint32_t *out_cx, uint32_t *out_cy,
                              uint32_t *out_cw, uint32_t *out_ch) {
    uint32_t cx = 0u, cy = 0u, cw = in_w, ch = in_h;
    if (in_w >= 64u && in_h >= 64u && out_w >= 16u && out_h >= 16u) {
        const uint64_t lhs = (uint64_t)in_w * (uint64_t)out_h;
        const uint64_t rhs = (uint64_t)out_w * (uint64_t)in_h;
        if (lhs > rhs) {
            cw = (uint32_t)(((uint64_t)in_h * (uint64_t)out_w) / (uint64_t)out_h) & ~1u;
            if (cw < 64u) cw = (in_w >= 64u) ? 64u : in_w;
            if (cw > in_w) cw = in_w;
            cx = ((in_w - cw) / 2u) & ~1u;
        } else if (lhs < rhs) {
            ch = (uint32_t)(((uint64_t)in_w * (uint64_t)out_h) / (uint64_t)out_w) & ~1u;
            if (ch < 64u) ch = (in_h >= 64u) ? 64u : in_h;
            if (ch > in_h) ch = in_h;
            cy = ((in_h - ch) / 2u) & ~1u;
        }
    }
    if (out_cx) *out_cx = cx;
    if (out_cy) *out_cy = cy;
    if (out_cw) *out_cw = cw;
    if (out_ch) *out_ch = ch;
}

static void IpeWriteWindowRegion(uint8_t *base, uint32_t off,
                                 uint32_t full_w, uint32_t full_h,
                                 int32_t win_left, int32_t win_top,
                                 uint32_t win_w, uint32_t win_h,
                                 uint32_t scaling_mode) {
    /* CAMERA_ICP.elf DWARF _WindowRegion (0x1C B) */
    HfiWriteU32(base, off + 0x00u, full_w);
    HfiWriteU32(base, off + 0x04u, full_h);
    SloutWriteI32(base, off + 0x08u, win_left);
    SloutWriteI32(base, off + 0x0Cu, win_top);
    HfiWriteU32(base, off + 0x10u, win_w);
    HfiWriteU32(base, off + 0x14u, win_h);
    HfiWriteU32(base, off + 0x18u, scaling_mode); /* 0 = REGULAR_SCALE_MODE */
}

static void IpeWriteIcaParams(uint8_t *base, uint32_t off,
                              uint32_t in_w, uint32_t in_h,
                              uint32_t cx, uint32_t cy, uint32_t cw, uint32_t ch) {
    /* CAMERA_ICP.elf DWARF _IcaParameters (0x270 B):
     *   +0x00 zoomWindow (_WindowRegion)
     *   +0x1C ifeZoomWindow (_WindowRegion)
     *   +0x38 virtualMarginWindow (_WindowRegion)
     *   +0x54 yInterpolationMode (1 = BILINEAR_INTERPOLATION_TYPE; avoids zeroed LUT0/1/2)
     *   +0xD4 isGridEnable = 0, +0xD8 isPerspectiveEnable = 0, +0xE8 forceWarpOn = 0 */
    IpeWriteWindowRegion(base, off + 0x00u, in_w, in_h, (int32_t)cx, (int32_t)cy, cw, ch, 0u);
    IpeWriteWindowRegion(base, off + 0x1Cu, in_w, in_h, 0, 0, in_w, in_h, 0u);
    IpeWriteWindowRegion(base, off + 0x38u, in_w, in_h, 0, 0, in_w, in_h, 0u);
    HfiWriteU32(base, off + 0x54u, 1u); /* BILINEAR_INTERPOLATION_TYPE */
}

int DadaHfiBuildIpeIqSettings(uint8_t *iq_va, uint32_t iq_bytes,
                              uint32_t in_w, uint32_t in_h,
                              uint32_t out_w, uint32_t out_h) {
    if (!iq_va || iq_bytes < DADA_IPE_IQ_SETTINGS_BYTES) return -1;
    if (in_w < 64u || in_h < 64u || out_w < 64u || out_h < 64u ||
        in_w > 16384u || in_h > 16384u || out_w > 16384u || out_h > 16384u) return -2;

    HFI_MEMSET(iq_va, 0, DADA_IPE_IQ_SETTINGS_BYTES);
    /* Verified against CAMERA_ICP.elf DWARF _IpeIQSettings (0x1BAC B):
     *   +0x0000 ica1Parameters (_IcaParameters, 0x270 B)
     *   +0x0270 ica2Parameters (_IcaParameters, 0x270 B)
     *   +0x0D3C colorTransformParameters (moduleCfg.EN = 0: safe bypass; coeffs live in CDM)
     *   +0x0D9C colorCorrectParameters   (moduleCfg.EN = 0: safe bypass; coeffs live in CDM)
     *   +0x0F00 videoClampParameters     (_IpeClampParameters: luma [0..255], chroma [0..255])
     *   +0x0F10 displayClampParameters   (_IpeClampParameters: luma [0..255], chroma [0..255])
     *   +0x12A8 useGeoLibOutput          (0 = IcaConfigurator derives exact CTC regs from zoomWindow) */
    uint32_t cx = 0u, cy = 0u, cw = in_w, ch = in_h;
    DadaHfiComputeAspectCrop(in_w, in_h, out_w, out_h, &cx, &cy, &cw, &ch);
    IpeWriteIcaParams(iq_va, 0x0000u, in_w, in_h, cx, cy, cw, ch);
    IpeWriteIcaParams(iq_va, 0x0270u, in_w, in_h, cx, cy, cw, ch);

    /* 8-bit NV12 output clamp ranges (avoid zero clampMax turning output solid black) */
    HfiWriteU32(iq_va, 0x0F00u, 0u);   /* videoClampParameters.lumaClamp.clampMin */
    HfiWriteU32(iq_va, 0x0F04u, 255u); /* videoClampParameters.lumaClamp.clampMax */
    HfiWriteU32(iq_va, 0x0F08u, 0u);   /* videoClampParameters.chromaClamp.clampMin */
    HfiWriteU32(iq_va, 0x0F0Cu, 255u); /* videoClampParameters.chromaClamp.clampMax */
    HfiWriteU32(iq_va, 0x0F10u, 0u);   /* displayClampParameters.lumaClamp.clampMin */
    HfiWriteU32(iq_va, 0x0F14u, 255u); /* displayClampParameters.lumaClamp.clampMax */
    HfiWriteU32(iq_va, 0x0F18u, 0u);   /* displayClampParameters.chromaClamp.clampMin */
    HfiWriteU32(iq_va, 0x0F1Cu, 255u); /* displayClampParameters.chromaClamp.clampMax */
    return 0;
}

int DadaHfiBuildIpeIqSettingsWith3a(uint8_t *iq_va, uint32_t iq_bytes,
                                    uint32_t in_w, uint32_t in_h,
                                    uint32_t out_w, uint32_t out_h,
                                    const DADA_HFI_IQ_3A_CFG *iq3a) {
    int rc = DadaHfiBuildIpeIqSettings(iq_va, iq_bytes, in_w, in_h, out_w, out_h);
    if (rc != 0) return rc;

    if (iq3a && iq_bytes >= DADA_IPE_IQ_3A_META_OFF + (uint32_t)sizeof(DADA_HFI_IPE_3A_META)) {
        DADA_HFI_IPE_3A_META meta;
        HFI_MEMSET(&meta, 0, sizeof(meta));
        meta.magic = DADA_IPE_IQ_3A_META_MAGIC;
        meta.version = 1u;
        meta.cfg = *iq3a;
        HFI_MEMCPY(iq_va + DADA_IPE_IQ_3A_META_OFF, &meta, sizeof(meta));
    }
    return 0;
}

int DadaHfiSetIpeIcaGeo(DADA_IPE_FRAME_PROCESS *fp,
                        uint32_t in_w, uint32_t in_h,
                        uint32_t crop_x, uint32_t crop_y, uint32_t crop_w, uint32_t crop_h,
                        uint32_t out_w, uint32_t out_h) {
    if (!fp) return -1;
    if (in_w < 64u || in_h < 64u || crop_w < 64u || crop_h < 64u || out_w < 64u || out_h < 64u) return -2;
    if ((uint64_t)crop_x + (uint64_t)crop_w > (uint64_t)in_w ||
        (uint64_t)crop_y + (uint64_t)crop_h > (uint64_t)in_h) return -3;

    uint8_t *geo = fp->cmd_data.frame_sets[0].ica_geo_params;
    HFI_MEMSET(geo, 0, sizeof(fp->cmd_data.frame_sets[0].ica_geo_params));

    /* Verified against CAMERA_ICP.elf DWARF _GeoIcaParameters (0x260 B = ica1[4] + ica2[4])
     * and _IcaPassParameters (0x4C B per pass). Populate ica1[0] (+0x000..+0x048) only;
     * do not touch ica1[1..3] or ica2[0..3]. */
    const uint32_t o2v_scale_x = (uint32_t)(((uint64_t)crop_w << 16) / out_w);
    const uint32_t o2v_scale_y = (uint32_t)(((uint64_t)crop_h << 16) / out_h);
    const uint32_t v2i_inv_x   = (uint32_t)(((uint64_t)out_w << 16) / crop_w);
    const uint32_t v2i_inv_y   = (uint32_t)(((uint64_t)out_h << 16) / crop_h);
    HfiWriteU32(geo, 0x000u, in_w - 1u);  /* INPUT_FRAME_WIDTH_MINUS_1 */
    HfiWriteU32(geo, 0x004u, in_h - 1u);  /* INPUT_FRAME_HEIGHT_MINUS_1 */
    HfiWriteU32(geo, 0x008u, out_h - 1u); /* OUTPUT_STRIP_HEIGHT_MINUS_1 */
    HfiWriteU32(geo, 0x00Cu, out_w - 1u); /* CONTROLLER_VALID_WIDTH_MINUS_1 */
    HfiWriteU32(geo, 0x010u, out_h - 1u); /* CONTROLLER_VALID_HEIGHT_MINUS_1 */
    HfiWriteU32(geo, 0x014u, out_w / 2u); /* CTC_HALF_OUTPUT_FRAME_WIDTH */
    HfiWriteU32(geo, 0x018u, out_h / 2u); /* CTC_HALF_OUTPUT_FRAME_HEIGHT */
    HfiWriteU32(geo, 0x01Cu, o2v_scale_x);/* CTC_O2V_SCALE_FACTOR_X */
    HfiWriteU32(geo, 0x020u, o2v_scale_y);/* CTC_O2V_SCALE_FACTOR_Y */
    HfiWriteU32(geo, 0x024u, crop_x);     /* CTC_O2V_OFFSET_X */
    HfiWriteU32(geo, 0x028u, crop_y);     /* CTC_O2V_OFFSET_Y */
    HfiWriteU32(geo, 0x02Cu, v2i_inv_x);  /* CTC_V2I_INV_SCALE_FACTOR_X */
    HfiWriteU32(geo, 0x030u, v2i_inv_y);  /* CTC_V2I_INV_SCALE_FACTOR_Y */
    HfiWriteU32(geo, 0x034u, 0u);         /* CTC_V2I_OFFSET_X */
    HfiWriteU32(geo, 0x038u, 0u);         /* CTC_V2I_OFFSET_Y */
    HfiWriteU32(geo, 0x03Cu, 0u);         /* CTC_INPUT_COORD_PRECISION */
    HfiWriteU32(geo, 0x040u, out_w);      /* outputWidthPixels */
    HfiWriteU32(geo, 0x044u, out_h);      /* outputHeightPixels */
    HfiWriteU32(geo, 0x048u, 0u);         /* forceWarpOn */
    return 0;
}

int DadaHfiBuildIpeConfigIoScaled(DADA_IPE_CONFIG_IO *cfg,
                                  uint32_t in_w, uint32_t in_h,
                                  uint32_t out_w, uint32_t out_h,
                                  uint32_t out_image_id, uint32_t mux_mode, uint64_t user_arg) {
    if (!cfg || in_w < 64u || in_h < 64u || in_w > 16384u || in_h > 16384u ||
        (in_w & 1u) != 0u || (in_h & 1u) != 0u ||
        out_w < 64u || out_h < 64u || out_w > 16384u || out_h > 16384u ||
        (out_w & 1u) != 0u || (out_h & 1u) != 0u) return -1;
    if (out_image_id != DADA_IPE_IMG_OUT_DISPLAY && out_image_id != DADA_IPE_IMG_OUT_VIDEO) return -2;

    HFI_MEMSET(cfg, 0, sizeof(*cfg));

    HfiFillImageDesc(&cfg->cmd_data.images[DADA_IPE_IMG_IN_FULL], DADA_OFE_FMT_LINEAR_NV12, in_w, in_h, 1u);
    HfiFillImageDesc(&cfg->cmd_data.images[out_image_id], DADA_OFE_FMT_LINEAR_NV12, out_w, out_h, 1u);

    uint32_t up_q16 = 0x10000u;
    if (out_w > in_w) {
        const uint32_t q = (uint32_t)((((uint64_t)out_w << 16) + in_w - 1ULL) / in_w);
        if (q > up_q16) up_q16 = q;
    }
    if (out_h > in_h) {
        const uint32_t q = (uint32_t)((((uint64_t)out_h << 16) + in_h - 1ULL) / in_h);
        if (q > up_q16) up_q16 = q;
    }
    cfg->cmd_data.ica_max_upscaling_q16 = up_q16;
    cfg->cmd_data.max_batch_size = 1u;
    /* Titan980 (SM8750) hasIcaMux == 0 (CAMERA_ICP.elf chipInfoTitan980v1+0x30):
     * PassManager_ConfigInput executes `ill` whenever mux_mode != 0.
     * In NRT without explicit DS4/16/64 external inputs, TOPOLOGY_TYPE_DEFAULT (0) builds
     * the downscaler chain automatically while TOPOLOGY_TYPE_NPS_ONLY (5) fails ipetopology.c:3277.
     * DadaHfiConfigureIpeRefImages still populates images[10..13] on TOPOLOGY_TYPE_DEFAULT when requested. */
    (void)mux_mode;
    cfg->cmd_data.mux_mode = 0u;
    cfg->cmd_data.topology_type = DADA_IPE_TOPOLOGY_DEFAULT;
    cfg->cmd_data.num_extra_passes = 0u;
    cfg->user_arg = user_arg;
    return 0;
}

int DadaHfiBuildIpeConfigIo(DADA_IPE_CONFIG_IO *cfg, uint32_t width, uint32_t height,
                            uint32_t out_image_id, uint32_t mux_mode, uint64_t user_arg) {
    return DadaHfiBuildIpeConfigIoScaled(cfg, width, height, width, height, out_image_id, mux_mode, user_arg);
}

static void IpeWriteCrcV10(uint8_t *base, uint32_t off, int32_t enable, int16_t first_out, int16_t last_out) {
    /* CAMERA_ICP.elf DWARF _CRCv10SLibParams (0x08 B) */
    SloutWriteI32(base, off + 0x00u, enable);
    SloutWriteI16(base, off + 0x04u, first_out);
    SloutWriteI16(base, off + 0x06u, last_out);
}

static void IpeWriteMndsV21Passthrough(uint8_t *base, uint32_t off, uint16_t len) {
    /* CAMERA_ICP.elf DWARF _MNDSv21SLibParams (0x2C B = CRCv10 0x08 B + MNScaleDownInStruct_V20_1D 0x24 B) */
    IpeWriteCrcV10(base, off + 0x00u, 0, 0, (int16_t)(len - 1u));
    SloutWriteI32(base, off + 0x08u, 0);                                    /* phase_init */
    HfiWriteU32(base, off + 0x0Cu, 0x00200000u);                            /* phase_step = Q21 1.0 */
    HfiWriteU16(base, off + 0x10u, 0u);                                     /* en = 0 (passthrough) */
    HfiWriteU16(base, off + 0x12u, len);                                    /* input_l */
    HfiWriteU16(base, off + 0x14u, len);                                    /* output_l */
    HfiWriteU16(base, off + 0x16u, 0u);                                     /* pixel_offset */
    HfiWriteU16(base, off + 0x18u, OfeDeriveMndsInterpReso(0x00200000u));   /* interp_reso = 3 */
}

int DadaHfiBuildIpeSloutScaled(uint8_t *slout_va, uint32_t slout_bytes,
                               uint32_t in_w, uint32_t in_h,
                               uint32_t out_w, uint32_t out_h,
                               uint32_t out_stripe_port) {
    if (!slout_va || slout_bytes < (uint32_t)(sizeof(DADA_IPE_SLOUT_MULTI_FRAME) + sizeof(DADA_IPE_SLOUT_STRIPE))) {
        return -1;
    }
    if (in_w < 64u || in_h < 64u || in_w > 0x10000u || in_h > 0x10000u ||
        (in_w & 1u) != 0u || (in_h & 1u) != 0u ||
        out_w < 64u || out_h < 64u || out_w > 0x10000u || out_h > 0x10000u ||
        (out_w & 1u) != 0u || (out_h & 1u) != 0u) return -2;
    if (out_stripe_port != DADA_IPE_STRIPE_PORT_DISP_OUT && out_stripe_port != DADA_IPE_STRIPE_PORT_VIDEO_OUT) {
        return -3;
    }

    /* Titan980 (SM8750) IPE0 ICA stripe limits (CAMERA_ICP.elf ipeicaconfigurator.c:687..695
     * & IpeCoreInfo980v1.lineBufferSize = 0x150): every ICA output strip (pixel_range[MAIN_FETCH])
     * must satisfy 30 <= width <= 336 pixels. */
    const uint32_t num_stripes = (out_w > DADA_IPE_MAX_STRIPE_WIDTH)
                                     ? ((out_w + DADA_IPE_MAX_STRIPE_WIDTH - 1u) / DADA_IPE_MAX_STRIPE_WIDTH)
                                     : 1u;
    if (num_stripes == 0u || num_stripes > DADA_IPE_SLOUT_MAX_STRIPES || in_w > 16384u || out_w > 16384u) {
        return -4;
    }
    const uint32_t total_bytes = (uint32_t)(sizeof(DADA_IPE_SLOUT_MULTI_FRAME) +
                                            (size_t)num_stripes * sizeof(DADA_IPE_SLOUT_STRIPE));
    if (slout_bytes < total_bytes) {
        return -1;
    }

    HFI_MEMSET(slout_va, 0, total_bytes);
    DADA_IPE_SLOUT_MULTI_FRAME *mf = (DADA_IPE_SLOUT_MULTI_FRAME *)slout_va;
    DADA_IPE_SLOUT_STRIPE *stripes = (DADA_IPE_SLOUT_STRIPE *)(slout_va + sizeof(DADA_IPE_SLOUT_MULTI_FRAME));

    mf->recalculate = 0u;
    if (out_stripe_port == DADA_IPE_STRIPE_PORT_VIDEO_OUT) {
        mf->formats[DADA_IPE_SLOUT_FMT_IDX_VIDEO] = (int16_t)DADA_OFE_FMT_LINEAR_NV12;
    } else {
        mf->formats[DADA_IPE_SLOUT_FMT_IDX_DISPLAY] = (int16_t)DADA_OFE_FMT_LINEAR_NV12;
    }
    mf->num_stripes_used = (uint16_t)num_stripes;
    mf->num_stripes_max = (uint16_t)num_stripes;
    mf->total_size = total_bytes;
    mf->striping_out_size = 0u;
    mf->frame.num_passes_used = 1u;

    uint32_t cx = 0u, cy = 0u, cw = in_w, ch = in_h;
    DadaHfiComputeAspectCrop(in_w, in_h, out_w, out_h, &cx, &cy, &cw, &ch);
    const int16_t is_zoom = (cx != 0u || cy != 0u || cw != in_w || ch != in_h ||
                             out_w != in_w || out_h != in_h) ? 1 : 0;

    DADA_IPE_SLOUT_PASS *p0 = &mf->frame.passes[0];
    uint8_t *p0_raw = (uint8_t *)p0;
    /* _IpeStripingLibOutPass DWARF layout (0x05AC B):
     *   +0x000 module1d.upscalar (Upscalev20SLibParams: input_l +0x00, output_l +0x02, enable +0x20=0)
     *   +0x258 zoomWindow[0] (_IpeStripingLibraryOutputPassZoomWindow: startX, startY, sizeX, sizeY, isZoomEnable)
     *   +0x29C lineRange[43][2]
     *   +0x364 cropPass[22] (_CRCv10SLibParams[4..7]: POST_DOWNSCALE_MN_{VIDEO,DISP}_{Y,C})
     *   +0x434 mndsPass[8]  (_MNDSv21SLibParams[0..3]: {VIDEO,DISPLAY}_{Y,C})
     *   +0x59C formatsArrayOffset = &passes[0] - &formats[0] (0x42; FW subtracts from p0!)
     *   +0x5A4 stripesArrayOffset = &stripes[0] - &passes[0] (0x33D4; FW adds to p0!) */
    HfiWriteU16(p0_raw, 0x000u, (uint16_t)out_h); /* module1d.upscalar.paramsV20.input_l */
    HfiWriteU16(p0_raw, 0x002u, (uint16_t)out_h); /* module1d.upscalar.paramsV20.output_l */
    SloutWriteI32(p0_raw, 0x020u, 0);             /* module1d.upscalar.enable = 0 */

    SloutWriteI16(p0_raw, 0x258u + 0x00u, (int16_t)cx);
    SloutWriteI16(p0_raw, 0x258u + 0x02u, (int16_t)cy);
    SloutWriteI16(p0_raw, 0x258u + 0x04u, (int16_t)cw);
    SloutWriteI16(p0_raw, 0x258u + 0x06u, (int16_t)ch);
    SloutWriteI16(p0_raw, 0x258u + 0x08u, is_zoom);

    p0->line_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][0] = 0u;
    p0->line_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][1] = (uint16_t)(out_h - 1u);
    p0->line_range[out_stripe_port][0] = 0u;
    p0->line_range[out_stripe_port][1] = (uint16_t)(out_h - 1u);

    IpeWriteCrcV10(p0_raw, 0x364u + 4u * 0x08u, 0, 0, (int16_t)(out_h - 1u));
    IpeWriteCrcV10(p0_raw, 0x364u + 5u * 0x08u, 0, 0, (int16_t)((out_h / 2u) - 1u));
    IpeWriteCrcV10(p0_raw, 0x364u + 6u * 0x08u, 0, 0, (int16_t)(out_h - 1u));
    IpeWriteCrcV10(p0_raw, 0x364u + 7u * 0x08u, 0, 0, (int16_t)((out_h / 2u) - 1u));

    IpeWriteMndsV21Passthrough(p0_raw, 0x434u + 0u * 0x2Cu, (uint16_t)out_h);
    IpeWriteMndsV21Passthrough(p0_raw, 0x434u + 1u * 0x2Cu, (uint16_t)(out_h / 2u));
    IpeWriteMndsV21Passthrough(p0_raw, 0x434u + 2u * 0x2Cu, (uint16_t)out_h);
    IpeWriteMndsV21Passthrough(p0_raw, 0x434u + 3u * 0x2Cu, (uint16_t)(out_h / 2u));

    /* Both offsets are relative to &mf->frame.passes[0] (verified in CAMERA_ICP.elf CreateIcaPasses,
     * AddStripingPassDataFeWe, AddReadClientRegistersToPass, and AddWriteClientRegistersToPass):
     *   formats  = (int16_t *)((uint8_t *)p0 - p0->formatsArrayOffset)  => 0x44 - 0x02 = 0x42
     *   stripes  = (Stripe  *)((uint8_t *)p0 + p0->stripesArrayOffset)  => 0x3418 - 0x44 = 0x33D4 */
    p0->formats_array_offset = (uint32_t)(offsetof(DADA_IPE_SLOUT_MULTI_FRAME, frame.passes[0]) -
                                          offsetof(DADA_IPE_SLOUT_MULTI_FRAME, formats));
    p0->num_stripes = (uint16_t)num_stripes;
    p0->right_stripe_count = (int16_t)(num_stripes - 1u);
    p0->stripes_array_offset = (uint32_t)(sizeof(DADA_IPE_SLOUT_MULTI_FRAME) -
                                          offsetof(DADA_IPE_SLOUT_MULTI_FRAME, frame.passes[0]));

    uint32_t ox_start = 0u;
    for (uint32_t s = 0u; s < num_stripes; s++) {
        const uint32_t rem_stripes = num_stripes - s;
        const uint32_t rem_ow = out_w - ox_start;
        uint32_t ow_s;
        if (rem_stripes == 1u) {
            ow_s = rem_ow;
        } else {
            const uint32_t avg = (rem_ow + rem_stripes - 1u) / rem_stripes;
            ow_s = (avg + 15u) & ~15u;
            if (ow_s > DADA_IPE_MAX_STRIPE_WIDTH) ow_s = DADA_IPE_MAX_STRIPE_WIDTH;
            const uint32_t min_for_this = (rem_ow > (rem_stripes - 1u) * DADA_IPE_MAX_STRIPE_WIDTH)
                                              ? (rem_ow - (rem_stripes - 1u) * DADA_IPE_MAX_STRIPE_WIDTH)
                                              : DADA_IPE_MIN_STRIPE_WIDTH;
            const uint32_t max_for_this = rem_ow - (rem_stripes - 1u) * DADA_IPE_MIN_STRIPE_WIDTH;
            if (ow_s > max_for_this) {
                ow_s = max_for_this & ~15u;
                if (ow_s < min_for_this || ow_s > max_for_this) ow_s = max_for_this & ~1u;
            }
            if (ow_s < min_for_this) {
                ow_s = (min_for_this + 1u) & ~1u;
            }
        }
        const uint32_t ox_end = ox_start + ow_s - 1u;

        uint8_t *st_raw = (uint8_t *)&stripes[s];
        /* CreateIcaPasses reads pixel_range[IPE_MAIN_FETCH (0)] as ICA1 output strip range [ox_start, ox_end] */
        stripes[s].pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][0] = (uint16_t)ox_start;
        stripes[s].pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][1] = (uint16_t)ox_end;
        stripes[s].pixel_range[out_stripe_port][0] = (uint16_t)ox_start;
        stripes[s].pixel_range[out_stripe_port][1] = (uint16_t)ox_end;

        /* _IpeStripingLibraryOutputStripeFlag [MAIN=0, TFI=1] x [IPE_LEFT=0, IPE_RIGHT=1] */
        const uint8_t is_left  = (s == 0u) ? 1u : 0u;
        const uint8_t is_right = (s + 1u == num_stripes) ? 1u : 0u;
        stripes[s].stripe[0][0] = is_left;
        stripes[s].stripe[0][1] = is_right;
        stripes[s].stripe[1][0] = is_left;
        stripes[s].stripe[1][1] = is_right;

        /* _IpeStripingLibOutStripe DWARF layout (0x0958 B):
         *   +0x0B0 module1d.upscalar (input_l +0x00, output_l +0x02, enable +0x20=0)
         *   +0x58C cropStripe[22]    (_CRCv10SLibParams[4..7]: POST_DOWNSCALE_MN_{VIDEO,DISP}_{Y,C})
         *   +0x65C mndsStripe[8]     (_MNDSv21SLibParams[0..3]: {VIDEO,DISPLAY}_{Y,C}) */
        HfiWriteU16(st_raw, 0x0B0u + 0x00u, (uint16_t)ow_s);
        HfiWriteU16(st_raw, 0x0B0u + 0x02u, (uint16_t)ow_s);
        SloutWriteI32(st_raw, 0x0B0u + 0x20u, 0);

        IpeWriteCrcV10(st_raw, 0x58Cu + 4u * 0x08u, 0, 0, (int16_t)(ow_s - 1u));
        IpeWriteCrcV10(st_raw, 0x58Cu + 5u * 0x08u, 0, 0, (int16_t)((ow_s / 2u) - 1u));
        IpeWriteCrcV10(st_raw, 0x58Cu + 6u * 0x08u, 0, 0, (int16_t)(ow_s - 1u));
        IpeWriteCrcV10(st_raw, 0x58Cu + 7u * 0x08u, 0, 0, (int16_t)((ow_s / 2u) - 1u));

        IpeWriteMndsV21Passthrough(st_raw, 0x65Cu + 0u * 0x2Cu, (uint16_t)ow_s);
        IpeWriteMndsV21Passthrough(st_raw, 0x65Cu + 1u * 0x2Cu, (uint16_t)(ow_s / 2u));
        IpeWriteMndsV21Passthrough(st_raw, 0x65Cu + 2u * 0x2Cu, (uint16_t)ow_s);
        IpeWriteMndsV21Passthrough(st_raw, 0x65Cu + 3u * 0x2Cu, (uint16_t)(ow_s / 2u));

        ox_start += ow_s;
    }
    return 0;
}

int DadaHfiBuildIpeSlout(uint8_t *slout_va, uint32_t slout_bytes,
                         uint32_t width, uint32_t height, uint32_t out_stripe_port) {
    return DadaHfiBuildIpeSloutScaled(slout_va, slout_bytes, width, height, width, height, out_stripe_port);
}

int DadaHfiBuildIpeFrameProcess(DADA_IPE_FRAME_PROCESS *fp, uint32_t request_id,
                                uint32_t in_y_iova, uint32_t in_uv_iova,
                                uint32_t out_image_id, uint32_t out_y_iova, uint32_t out_uv_iova,
                                uint32_t slout_iova, uint32_t iq_iova,
                                uint32_t cdm_buf_iova, uint32_t cdm_buf_size,
                                uint64_t user_arg) {
    if (!fp || !slout_iova || !iq_iova || !cdm_buf_iova || !cdm_buf_size) return -1;
    if (!HfiIsValidFrameBufIova(in_y_iova, 0) ||
        !HfiIsValidFrameBufIova(in_uv_iova, 1) ||
        !HfiIsValidFrameBufIova(out_y_iova, 0) ||
        !HfiIsValidFrameBufIova(out_uv_iova, 1)) return -1;
    if (out_image_id != DADA_IPE_IMG_OUT_DISPLAY && out_image_id != DADA_IPE_IMG_OUT_VIDEO) return -2;

    HFI_MEMSET(fp, 0, sizeof(*fp));

    fp->cmd_data.striping_lib_out_addr = slout_iova;
    fp->cmd_data.iq_settings_addr = iq_iova;
    fp->cmd_data.cdm_buf_addr = cdm_buf_iova;
    fp->cmd_data.cdm_buf_size = cdm_buf_size;
    fp->cmd_data.max_num_cores = 1u;
    fp->cmd_data.request_id = request_id;
    fp->cmd_data.frame_op_mode = DADA_IPE_OPMODE_NRT;
    fp->cmd_data.num_framesets = 1u;
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_FULL].buf_ptr[0] = HfiEncodeFrameBufPtr(in_y_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_FULL].buf_ptr[1] = HfiEncodeFrameBufPtr(in_uv_iova);
    fp->cmd_data.frame_sets[0].buffers[out_image_id].buf_ptr[0] = HfiEncodeFrameBufPtr(out_y_iova);
    fp->cmd_data.frame_sets[0].buffers[out_image_id].buf_ptr[1] = HfiEncodeFrameBufPtr(out_uv_iova);
    /* CAMERA_ICP.elf CalculateScratchBufSize unconditionally computes non-zero
     * topology->totalBufferSize for TOPOLOGY_TYPE_DEFAULT (even when single-pass
     * Pass Full leaves all scratch output offsets = 0xffffffff), and
     * ipeframedatacollator.c:2363 rejects buffers[IPE_INPUT_OUTPUT_SCRATCHBUFFER (16)] == 0
     * with CAMERAICP_EBADPARM (0x000A0001). Both getAddressInScratch and getTFRAddressInScratch
     * expect buffers[16] in PA >> 8 units (Titan980 addressExtnEnabled == 1). Default to the
     * upper 64 KiB of the mapped CDM DMA buffer (override via DadaHfiSetIpeScratchBuffer). */
    const uint64_t cdm_end = (uint64_t)cdm_buf_iova + (uint64_t)cdm_buf_size;
    const uint32_t default_scratch = (cdm_buf_size >= 0x20000u && cdm_end <= 0x100000000ULL)
                                         ? ((uint32_t)(cdm_end - 0x10000ULL) & ~0xFFu)
                                         : (cdm_buf_iova & ~0xFFu);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_SCRATCH].buf_ptr[0] = HfiEncodeFrameBufPtr(default_scratch);
    fp->cmd_data.reconfig_io_valid = 0u;
    fp->cmd_data.domain_id = 1u;
    fp->user_arg = user_arg;
    return 0;
}

int DadaHfiSetIpeScratchBuffer(DADA_IPE_FRAME_PROCESS *fp, uint32_t scratch_iova) {
    if (!fp || !HfiIsValidFrameBufIova(scratch_iova, 0)) return -1;
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_SCRATCH].buf_ptr[0] = HfiEncodeFrameBufPtr(scratch_iova);
    return 0;
}

int DadaHfiSetIpeRefDs64Buffer(DADA_IPE_FRAME_PROCESS *fp, uint32_t ds64_iova) {
    if (!fp || !HfiIsValidFrameBufIova(ds64_iova, 0)) return -1;
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_REF_DS_64].buf_ptr[0] = HfiEncodeFrameBufPtr(ds64_iova);
    return 0;
}

int DadaHfiSetIpeRefBuffers(DADA_IPE_FRAME_PROCESS *fp,
                            uint32_t ref_y_iova, uint32_t ref_uv_iova,
                            uint32_t ds4_y_iova, uint32_t ds4_uv_iova,
                            uint32_t ds16_y_iova, uint32_t ds16_uv_iova,
                            uint32_t ds64_y_iova, uint32_t ds64_uv_iova) {
    if (!fp) return -1;
    if (ref_y_iova == 0u || ds4_y_iova == 0u || ds16_y_iova == 0u || ds64_y_iova == 0u) return -2;
    if (!HfiIsValidFrameBufIova(ref_y_iova, 0) || !HfiIsValidFrameBufIova(ref_uv_iova, 1) ||
        !HfiIsValidFrameBufIova(ds4_y_iova, 0) || !HfiIsValidFrameBufIova(ds4_uv_iova, 1) ||
        !HfiIsValidFrameBufIova(ds16_y_iova, 0) || !HfiIsValidFrameBufIova(ds16_uv_iova, 1) ||
        !HfiIsValidFrameBufIova(ds64_y_iova, 0) || !HfiIsValidFrameBufIova(ds64_uv_iova, 1)) {
        return -3;
    }
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_REF].buf_ptr[0] = HfiEncodeFrameBufPtr(ref_y_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_REF].buf_ptr[1] = HfiEncodeFrameBufPtr(ref_uv_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_REF_DS_4].buf_ptr[0] = HfiEncodeFrameBufPtr(ds4_y_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_REF_DS_4].buf_ptr[1] = HfiEncodeFrameBufPtr(ds4_uv_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_REF_DS_16].buf_ptr[0] = HfiEncodeFrameBufPtr(ds16_y_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_REF_DS_16].buf_ptr[1] = HfiEncodeFrameBufPtr(ds16_uv_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_REF_DS_64].buf_ptr[0] = HfiEncodeFrameBufPtr(ds64_y_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_REF_DS_64].buf_ptr[1] = HfiEncodeFrameBufPtr(ds64_uv_iova);
    return 0;
}

int DadaHfiSetIpeInDsBuffers(DADA_IPE_FRAME_PROCESS *fp,
                             uint32_t ds4_y_iova, uint32_t ds4_uv_iova,
                             uint32_t ds16_y_iova, uint32_t ds16_uv_iova,
                             uint32_t ds64_y_iova, uint32_t ds64_uv_iova) {
    if (!fp) return -1;
    if (ds4_y_iova == 0u || ds16_y_iova == 0u || ds64_y_iova == 0u) return -2;
    if (!HfiIsValidFrameBufIova(ds4_y_iova, 0) || !HfiIsValidFrameBufIova(ds4_uv_iova, 1) ||
        !HfiIsValidFrameBufIova(ds16_y_iova, 0) || !HfiIsValidFrameBufIova(ds16_uv_iova, 1) ||
        !HfiIsValidFrameBufIova(ds64_y_iova, 0) || !HfiIsValidFrameBufIova(ds64_uv_iova, 1)) {
        return -3;
    }
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_DS_4].buf_ptr[0] = HfiEncodeFrameBufPtr(ds4_y_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_DS_4].buf_ptr[1] = HfiEncodeFrameBufPtr(ds4_uv_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_DS_16].buf_ptr[0] = HfiEncodeFrameBufPtr(ds16_y_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_DS_16].buf_ptr[1] = HfiEncodeFrameBufPtr(ds16_uv_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_DS_64].buf_ptr[0] = HfiEncodeFrameBufPtr(ds64_y_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_DS_64].buf_ptr[1] = HfiEncodeFrameBufPtr(ds64_uv_iova);
    return 0;
}

int DadaHfiSetIpeInRefBuffers(DADA_IPE_FRAME_PROCESS *fp,
                              uint32_t ref_y_iova, uint32_t ref_uv_iova,
                              uint32_t ds4_y_iova, uint32_t ds4_uv_iova,
                              uint32_t ds16_y_iova, uint32_t ds16_uv_iova,
                              uint32_t ds64_y_iova, uint32_t ds64_uv_iova) {
    if (!fp) return -1;
    if (ref_y_iova == 0u || ds4_y_iova == 0u || ds16_y_iova == 0u || ds64_y_iova == 0u) return -2;
    if (!HfiIsValidFrameBufIova(ref_y_iova, 0) || !HfiIsValidFrameBufIova(ref_uv_iova, 1) ||
        !HfiIsValidFrameBufIova(ds4_y_iova, 0) || !HfiIsValidFrameBufIova(ds4_uv_iova, 1) ||
        !HfiIsValidFrameBufIova(ds16_y_iova, 0) || !HfiIsValidFrameBufIova(ds16_uv_iova, 1) ||
        !HfiIsValidFrameBufIova(ds64_y_iova, 0) || !HfiIsValidFrameBufIova(ds64_uv_iova, 1)) {
        return -3;
    }
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_REF].buf_ptr[0] = HfiEncodeFrameBufPtr(ref_y_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_REF].buf_ptr[1] = HfiEncodeFrameBufPtr(ref_uv_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_REF_DS_4].buf_ptr[0] = HfiEncodeFrameBufPtr(ds4_y_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_REF_DS_4].buf_ptr[1] = HfiEncodeFrameBufPtr(ds4_uv_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_REF_DS_16].buf_ptr[0] = HfiEncodeFrameBufPtr(ds16_y_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_REF_DS_16].buf_ptr[1] = HfiEncodeFrameBufPtr(ds16_uv_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_REF_DS_64].buf_ptr[0] = HfiEncodeFrameBufPtr(ds64_y_iova);
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_REF_DS_64].buf_ptr[1] = HfiEncodeFrameBufPtr(ds64_uv_iova);
    return 0;
}

int DadaIspValidateElfHeader(const uint8_t *mdt, uint32_t mdt_bytes,
                             uint32_t carveout_size, DADA_ICP_ELF_SUMMARY *out) {
    if (!mdt || mdt_bytes < sizeof(DADA_ICP_ELF32_EHDR) || !carveout_size) return -1;
    const DADA_ICP_ELF32_EHDR *eh = (const DADA_ICP_ELF32_EHDR *)mdt;
    if (eh->ident[0] != 0x7Fu || eh->ident[1] != 'E' || eh->ident[2] != 'L' || eh->ident[3] != 'F') return -2;
    if (eh->ident[4] != 1u || eh->ident[5] != 1u) return -3; /* Must be ELF32 little-endian */
    if (eh->machine != 0x5Eu) return -4;                     /* Tensilica Xtensa LX7 */
    if (eh->phentsize != sizeof(DADA_ICP_ELF32_PHDR) || eh->phnum == 0u || eh->phnum > 64u) return -5;
    if ((uint64_t)eh->phoff + (uint64_t)eh->phnum * eh->phentsize > mdt_bytes) return -6;

    uint32_t min_pa = 0xFFFFFFFFu;
    uint32_t max_end = 0u;
    uint32_t load_cnt = 0u;
    uint32_t total_filesz = 0u;
    uint32_t reloc = 0u;

    for (uint16_t i = 0; i < eh->phnum; i++) {
        const DADA_ICP_ELF32_PHDR *ph = (const DADA_ICP_ELF32_PHDR *)(mdt + eh->phoff + i * eh->phentsize);
        if (ph->type != 1u || ph->memsz == 0u) continue;
        /* Skip Qualcomm hash segment if flagged as MDT_TYPE_HASH (2 << 24) */
        if (((ph->flags >> 24) & 7u) == 2u) continue;
        if (ph->flags & (1u << 27)) reloc = 1u;
        if (ph->filesz > ph->memsz) return -7;
        uint64_t seg_end = (uint64_t)ph->paddr + ph->memsz;
        if (seg_end > 0xFFFFFFFFULL) return -8;
        if (ph->paddr < min_pa) min_pa = ph->paddr;
        if ((uint32_t)seg_end > max_end) max_end = (uint32_t)seg_end;
        load_cnt++;
        total_filesz += ph->filesz;
    }

    if (load_cnt == 0u || max_end <= min_pa) return -9;
    if ((max_end - min_pa) > carveout_size) return -10;

    if (out) {
        out->machine = eh->machine;
        out->phnum = eh->phnum;
        out->load_segments = load_cnt;
        out->min_paddr = min_pa;
        out->max_end_paddr = max_end;
        out->total_filesz = total_filesz;
        out->relocatable = reloc;
    }
    return 0;
}

uint32_t DadaCciEncodeRead16(uint8_t slave7, uint16_t reg_addr, uint32_t read_bytes, uint32_t out_words[5]) {
    if (!out_words || slave7 > 0x7Fu || read_bytes == 0u || read_bytes > 32u) return 0u;
    /* Exact Qualcomm CCI v1/v2 command FIFO sequence (matching qcom-cam/cci.c) */
    out_words[0] = 6u; /* LOCK */
    out_words[1] = 1u | ((uint32_t)slave7 << 4) | (3u << 16); /* SET_PARAM: slave + Fast+ */
    out_words[2] = 0x2Bu | ((uint32_t)(reg_addr >> 8) << 8) | ((uint32_t)(reg_addr & 0xFFu) << 16);
    out_words[3] = 10u | (read_bytes << 4); /* I2C_READ */
    out_words[4] = 7u; /* UNLOCK */
    return 5u;
}

uint32_t DadaCciEncodeWrite16x8(uint8_t slave7, uint16_t reg_addr, uint8_t value, uint32_t out_words[5]) {
    if (!out_words || slave7 > 0x7Fu) return 0u;
    /* 1-byte write to 16-bit reg address + REPORT_ID (triggers M1_Q0_REPORT_DONE 0x10000) */
    out_words[0] = 6u; /* LOCK */
    out_words[1] = 1u | ((uint32_t)slave7 << 4) | (3u << 16); /* SET_PARAM: slave + Fast+ */
    out_words[2] = 0x39u | ((uint32_t)(reg_addr >> 8) << 8) | ((uint32_t)(reg_addr & 0xFFu) << 16) | ((uint32_t)value << 24);
    out_words[3] = 7u; /* UNLOCK */
    out_words[4] = 0x308u; /* REPORT */
    return 5u;
}

static int32_t HfiClampI32(int32_t v, int32_t lo, int32_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

int DadaHfiApplyNv12ChromaAwb(uint8_t *nv12_va, uint32_t width, uint32_t height, uint32_t stride,
                              uint32_t gain_r_q8, uint32_t gain_g_q8, uint32_t gain_b_q8) {
    if (!nv12_va || width < 2u || height < 2u || stride < width ||
        (width & 1u) != 0u || (height & 1u) != 0u) {
        return -1;
    }

    uint32_t gr = gain_r_q8 ? gain_r_q8 : 256u;
    uint32_t gg = gain_g_q8 ? gain_g_q8 : 256u;
    uint32_t gb = gain_b_q8 ? gain_b_q8 : 256u;
    if (gr < 64u) gr = 64u; else if (gr > 1024u) gr = 1024u;
    if (gg < 64u) gg = 64u; else if (gg > 1024u) gg = 1024u;
    if (gb < 64u) gb = 64u; else if (gb > 1024u) gb = 1024u;

    if (gr == 256u && gg == 256u && gb == 256u) {
        return 0;
    }

    uint8_t *y_plane = nv12_va;
    uint8_t *uv_plane = nv12_va + (size_t)stride * (size_t)height;
    const uint32_t uv_h = height >> 1;

    for (uint32_t cy = 0u; cy < uv_h; cy++) {
        const uint8_t *y0 = y_plane + (size_t)(cy * 2u) * (size_t)stride;
        const uint8_t *y1 = y0 + stride;
        uint8_t *uv = uv_plane + (size_t)cy * (size_t)stride;

        for (uint32_t x = 0u; x < width; x += 2u) {
            const int32_t yy = ((int32_t)y0[x] + (int32_t)y0[x + 1u] +
                                (int32_t)y1[x] + (int32_t)y1[x + 1u] + 2) >> 2;
            if (yy < 8) {
                continue;
            }
            const int32_t d = (int32_t)uv[x] - 128;
            const int32_t e = (int32_t)uv[x + 1u] - 128;
            const int32_t r = HfiClampI32(yy + ((359 * e) >> 8), 0, 255);
            const int32_t g = HfiClampI32(yy - ((88 * d + 183 * e) >> 8), 0, 255);
            const int32_t b = HfiClampI32(yy + ((454 * d) >> 8), 0, 255);

            const int32_t r2 = HfiClampI32((r * (int32_t)gr + 128) >> 8, 0, 255);
            const int32_t g2 = HfiClampI32((g * (int32_t)gg + 128) >> 8, 0, 255);
            const int32_t b2 = HfiClampI32((b * (int32_t)gb + 128) >> 8, 0, 255);

            const int32_t u2 = HfiClampI32(((-43 * r2 - 85 * g2 + 128 * b2 + 128) >> 8) + 128, 0, 255);
            const int32_t v2 = HfiClampI32(((128 * r2 - 107 * g2 - 21 * b2 + 128) >> 8) + 128, 0, 255);
            uv[x]      = (uint8_t)u2;
            uv[x + 1u] = (uint8_t)v2;
        }
    }
    return 1;
}

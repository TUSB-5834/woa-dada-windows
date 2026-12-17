/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "hfi_proto.h"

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
    desc->reserved_1c[2] = DadaHfiFormatIsUbwc(fmt) ? 4u : 0u; /* UBWCversion (0 for linear, 4 for UBWCv4) */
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

static void SloutWriteU32(uint8_t *base, uint32_t off, uint32_t val) {
    HFI_MEMCPY(base + off, &val, sizeof(val));
}

static void SloutWriteI16(uint8_t *base, uint32_t off, int16_t val) {
    HFI_MEMCPY(base + off, &val, sizeof(val));
}

int DadaHfiBuildOfeSlout(uint8_t *slout_va, uint32_t slout_bytes,
                         uint32_t width, uint32_t height, uint32_t out_port, uint32_t skip_flags) {
    if (!slout_va || slout_bytes < DADA_OFE_SHMEM_SLOUT_BYTES) return -1;
    if (width < 64u || height < 64u || width > 0x10000u || height > 0x10000u ||
        (width & 1u) != 0u || (height & 1u) != 0u) return -2;
    if (out_port >= DADA_OFE_MAX_OUT_PORTS) return -3;

    const uint32_t num_stripes = (width > DADA_HW_MAX_STRIPE_WIDTH)
                                     ? ((width + DADA_HW_MAX_STRIPE_WIDTH - 1u) / DADA_HW_MAX_STRIPE_WIDTH)
                                     : 1u;
    if (num_stripes == 0u || num_stripes > DADA_OFE_SLOUT_MAX_STRIPES) return -4;
    if (DADA_OFE_SLOUT_STRIPE_OFFSET + num_stripes * DADA_OFE_SLOUT_STRIPE_STRIDE > slout_bytes) return -5;

    HFI_MEMSET(slout_va, 0, DADA_OFE_SHMEM_SLOUT_BYTES);
    /* Verified against CAMERA_ICP_1.elf DWARF (_OFE_StripingLibOutput & 0x440142e / 0x440171d):
     *   +0x000..+0x007 : frameDimensions (pass-level output header)
     *   +0x008..+0x057 : vCoordinate (_Ofe_StripingLibOut1DRWCoordinates, vertical lines 0..height-1)
     *     +0x008/+0x00C: FE0 vCoordinate firstLine / lastLine
     *     +0x030/+0x034: VIDEO_FULL vCoordinate firstLine / lastLine
     *     +0x038/+0x03C: DISPLAY_FULL vCoordinate firstLine / lastLine
     *   +0x5B4 (1460)  : int16 numStripes
     *   +0x5DC (1500)  : stripe[s] (_Ofe_StripingLibOutPerStripe, stride = 244 (0xF4) B)
     *     +0x004/+0x008: FE0 hCoordinate firstPixel / lastPixel
     *     +0x02C/+0x030: VIDEO_FULL hCoordinate firstPixel / lastPixel
     *     +0x034/+0x038: DISPLAY_FULL hCoordinate firstPixel / lastPixel */
    if (!(skip_flags & 0x40u)) {
        SloutWriteU32(slout_va, 0x000u, width);
        SloutWriteU32(slout_va, 0x004u, height);
    }
    SloutWriteU32(slout_va, 0x008u, 0u);
    SloutWriteU32(slout_va, 0x00Cu, height - 1u);
    if (out_port == DADA_OFE_OUT_PORT_DISPLAY_FULL) {
        SloutWriteU32(slout_va, 0x038u, 0u);
        SloutWriteU32(slout_va, 0x03Cu, height - 1u);
    } else {
        SloutWriteU32(slout_va, 0x030u, 0u);
        SloutWriteU32(slout_va, 0x034u, height - 1u);
    }
    SloutWriteI16(slout_va, 1460u, (int16_t)num_stripes);

    uint32_t x_start = 0u;
    for (uint32_t s = 0u; s < num_stripes; s++) {
        const uint32_t rem_stripes = num_stripes - s;
        const uint32_t rem_w = width - x_start;
        uint32_t w_s;
        if (rem_stripes == 1u) {
            w_s = rem_w;
        } else {
            w_s = ((rem_w / rem_stripes) + 15u) & ~15u;
            if (w_s > DADA_HW_MAX_STRIPE_WIDTH) w_s = DADA_HW_MAX_STRIPE_WIDTH;
            if (w_s == 0u || w_s >= rem_w) w_s = (rem_w > 16u) ? (rem_w - 16u) : (rem_w / 2u);
        }
        const uint32_t x_end = x_start + w_s - 1u;
        const uint32_t base = DADA_OFE_SLOUT_STRIPE_OFFSET + s * DADA_OFE_SLOUT_STRIPE_STRIDE;

        if (!(skip_flags & 0x10u)) {
            SloutWriteU32(slout_va, base + 0x004u, x_start);
            SloutWriteU32(slout_va, base + 0x008u, x_end);
        }
        if (!(skip_flags & 0x20u)) {
            if (out_port == DADA_OFE_OUT_PORT_DISPLAY_FULL) {
                SloutWriteU32(slout_va, base + 0x034u, x_start);
                SloutWriteU32(slout_va, base + 0x038u, x_end);
            } else {
                SloutWriteU32(slout_va, base + 0x02Cu, x_start);
                SloutWriteU32(slout_va, base + 0x030u, x_end);
            }
        }
        x_start += w_s;
    }
    return 0;
}

int DadaHfiBuildOfeFrameProcess(DADA_OFE_FRAME_PROCESS *fp, uint32_t request_id,
                                uint32_t in_port, uint32_t in_iova,
                                uint32_t out_port, uint32_t out_y_iova, uint32_t out_uv_iova,
                                uint32_t slout_iova, uint32_t slout_size,
                                uint32_t cdm_buf_iova, uint32_t cdm_buf_size) {
    if (!fp || !in_iova || !out_y_iova || !slout_iova || !cdm_buf_iova || !cdm_buf_size) return -1;
    if (in_port >= DADA_OFE_MAX_IN_PORTS || out_port >= DADA_OFE_MAX_OUT_PORTS) return -2;

    HFI_MEMSET(fp, 0, sizeof(*fp));

    fp->num_passes = 1u;
    fp->passes[0].in_bufs[0][in_port].buf_ptr[0] = in_iova;
    fp->passes[0].out_bufs[0][out_port].buf_ptr[0] = out_y_iova;
    fp->passes[0].out_bufs[0][out_port].buf_ptr[1] = out_uv_iova;
    fp->passes[0].skip_pass = 0u; /* 0 = run pass, 1 = skip pass */

    fp->max_num_cores = 1u; /* domainId */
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
    if (in_d->reserved_1c[2] != (uint32_t)(DadaHfiFormatIsUbwc(in_d->format) ? 4u : 0u)) return -5;
    if (out_d->reserved_1c[2] != (uint32_t)(DadaHfiFormatIsUbwc(out_d->format) ? 4u : 0u)) return -6;

    if (fp->num_passes == 0u || fp->num_passes > DADA_OFE_MAX_PASSES || fp->frames_in_batch == 0u) return -7;
    if (fp->strip_lib_out_addr == 0u || fp->strip_lib_out_size < DADA_OFE_SHMEM_SLOUT_BYTES) return -8;
    if (fp->cdm_buf_addr == 0u || fp->cdm_buf_size < 0x10000u) return -9;

    const uint32_t in_iova = fp->passes[0].in_bufs[0][in_port].buf_ptr[0];
    const uint32_t out_y = fp->passes[0].out_bufs[0][out_port].buf_ptr[0];
    const uint32_t out_uv = fp->passes[0].out_bufs[0][out_port].buf_ptr[1];
    if (in_iova == 0u || out_y == 0u) return -10;
    if (DadaHfiFormatIsTwoPlane(out_d->format) && out_uv == 0u) return -11;
    if (require_pa8_align) {
        if ((in_iova & 0xFFu) != 0u || (out_y & 0xFFu) != 0u ||
            (DadaHfiFormatIsTwoPlane(out_d->format) && (out_uv & 0xFFu) != 0u) ||
            (fp->strip_lib_out_addr & 0xFFu) != 0u || (fp->cdm_buf_addr & 0xFFu) != 0u) {
            return -12;
        }
    }

    const int16_t num_stripes = HfiReadI16(slout_va, 1460u);
    if (num_stripes < 1 || (uint32_t)num_stripes > DADA_OFE_SLOUT_MAX_STRIPES) return -13;
    if ((uint64_t)DADA_OFE_SLOUT_STRIPE_OFFSET + (uint64_t)(uint32_t)num_stripes * DADA_OFE_SLOUT_STRIPE_STRIDE >
        (uint64_t)slout_bytes ||
        (uint64_t)DADA_OFE_SLOUT_STRIPE_OFFSET + (uint64_t)(uint32_t)num_stripes * DADA_OFE_SLOUT_STRIPE_STRIDE >
        (uint64_t)fp->strip_lib_out_size) {
        return -13;
    }
    if (in_d->width > DADA_HW_MAX_STRIPE_WIDTH && num_stripes < 2) return -13;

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

    for (uint32_t s = 0u; s < (uint32_t)num_stripes; s++) {
        const uint32_t base = DADA_OFE_SLOUT_STRIPE_OFFSET + s * DADA_OFE_SLOUT_STRIPE_STRIDE;
        if (in_port == DADA_OFE_IN_PORT_FE0) {
            const uint32_t fe_h0 = HfiReadU32(slout_va, base + 0x004u);
            const uint32_t fe_h1 = HfiReadU32(slout_va, base + 0x008u);
            if (fe_h1 <= fe_h0 || fe_h1 >= in_d->width ||
                (fe_h1 - fe_h0 + 1u) > DADA_HW_MAX_STRIPE_WIDTH) {
                return -14;
            }
        }
        const uint32_t we_h0 = HfiReadU32(slout_va, base + we_hoff);
        const uint32_t we_h1 = HfiReadU32(slout_va, base + we_hoff + 4u);
        if (we_h1 <= we_h0 || we_h1 >= out_d->width ||
            (we_h1 - we_h0 + 1u) > DADA_HW_MAX_STRIPE_WIDTH) {
            return -15;
        }
    }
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
    if (ref_flags & 0x0070u) {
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

int DadaHfiBuildIpeIqSettings(uint8_t *iq_va, uint32_t iq_bytes,
                              uint32_t in_w, uint32_t in_h,
                              uint32_t out_w, uint32_t out_h) {
    if (!iq_va || iq_bytes < DADA_IPE_IQ_SETTINGS_BYTES) return -1;
    if (in_w < 64u || in_h < 64u || out_w < 64u || out_h < 64u ||
        in_w > 16384u || in_h > 16384u || out_w > 16384u || out_h > 16384u) return -2;

    HFI_MEMSET(iq_va, 0, DADA_IPE_IQ_SETTINGS_BYTES);
    /* Populate valid IpeIQSettings / IcaParameters baseline (CAMERA_ICP.mdt 0x04405d55 / 0x00048ac8):
     *   - isPerspectiveEnable (+12) = 0, isGridEnable (+13) = 0 (SM8750 single-ICA safety)
     *   - Translation-only / 1:1 bypass when out == in (zoomEN=0, scaleEN=0);
     *     enable scale/output dims (+436/+438 int16, +440/+444 uint32) for bypass or crop/scale.
     *   - Set ICA output geometry valid non-zero dimensions so Invalid ICA output height: 0 never fires. */
    uint32_t cx = 0u, cy = 0u, cw = in_w, ch = in_h;
    DadaHfiComputeAspectCrop(in_w, in_h, out_w, out_h, &cx, &cy, &cw, &ch);
    const uint32_t scale_en = (in_w != out_w || in_h != out_h || cw != in_w || ch != in_h) ? 1u : 0u;
    const uint32_t scale_q16 = scale_en ? (uint32_t)(((uint64_t)cw << 16) / out_w) : 0x10000u;
    HfiWriteU32(iq_va, 0x000u, 1u);                 /* version / valid flag */
    iq_va[0x00Eu] = (uint8_t)(scale_en ? 1u : 0u);  /* translation-only when 0, scaled when 1 */
    HfiWriteU16(iq_va, 0x1B4u, (uint16_t)out_w);    /* 436: ICA output width (int16) */
    HfiWriteU16(iq_va, 0x1B6u, (uint16_t)out_h);    /* 438: ICA output height (int16) */
    HfiWriteU32(iq_va, 0x1B8u, out_w);              /* 440: outW */
    HfiWriteU32(iq_va, 0x1BCu, out_h);              /* 444: outH */
    HfiWriteU16(iq_va, 0x1DCu, (uint16_t)in_w);     /* 476: ICA input width (int16) */
    HfiWriteU16(iq_va, 0x1DEu, (uint16_t)in_h);     /* 478: ICA input height (uint16) */
    HfiWriteU32(iq_va, 0x298u, 1u);                 /* 664: ICA1 enable/config valid */
    HfiWriteU32(iq_va, 0x2A0u, scale_q16);          /* 672: Q16 scale factor (0x10000 = 1.0x) */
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

    /* Populate per-frame ICA geometric transform parameters (0x260 B):
     * supports both 1:1 bypass (crop == in == out) and crop/scale (Q16 ratios & out dims). */
    const uint32_t scale_x_q16 = (uint32_t)(((uint64_t)crop_w << 16) / out_w);
    const uint32_t scale_y_q16 = (uint32_t)(((uint64_t)crop_h << 16) / out_h);
    HfiWriteU32(geo, 0x000u, in_w);
    HfiWriteU32(geo, 0x004u, in_h);
    HfiWriteU32(geo, 0x008u, crop_x);
    HfiWriteU32(geo, 0x00Cu, crop_y);
    HfiWriteU32(geo, 0x010u, crop_w);
    HfiWriteU32(geo, 0x014u, crop_h);
    HfiWriteU32(geo, 0x018u, out_w);
    HfiWriteU32(geo, 0x01Cu, out_h);
    HfiWriteU32(geo, 0x020u, scale_x_q16);
    HfiWriteU32(geo, 0x024u, scale_y_q16);
    HfiWriteU16(geo, 0x1B4u, (uint16_t)out_w);
    HfiWriteU16(geo, 0x1B6u, (uint16_t)out_h);
    HfiWriteU32(geo, 0x1B8u, out_w);
    HfiWriteU32(geo, 0x1BCu, out_h);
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
    /* Keep mux_mode valid; when mux_mode==1 without ref images, use NPS_ONLY (topology_type=13 -> 0x52c54).
     * CAMERA_ICP.elf CreatePass13 (0x547f4) builds ONLY the FULL pass (OUTSIDE_INPUT_FULL -> DISPLAY/VIDEO/APP)
     * and never emits IPE_OUTPUT_REF_DS_64 (seen[5]==0); 0x522ee errors ("Output IPE_OUTPUT_REF_DS_64 is disabled
     * in current stream at ipetopology.c:1446") whenever images[13].format != 0 and seen[5] == 0.
     * For single-pass NPS_ONLY (numOfPasses==1, totalBufferSize==0), 0x52425 skips the multi-pass scratch assert.
     * DadaHfiConfigureIpeRefImages enables images[10..13] & switches topology_type=0 when ref_flags & 0x0070u. */
    cfg->cmd_data.mux_mode = (mux_mode <= 1u) ? mux_mode : 1u;
    cfg->cmd_data.topology_type = (cfg->cmd_data.mux_mode == 0u) ? DADA_IPE_TOPOLOGY_DEFAULT : DADA_IPE_TOPOLOGY_NPS_ONLY;
    cfg->cmd_data.num_extra_passes = 0u;
    cfg->user_arg = user_arg;
    return 0;
}

int DadaHfiBuildIpeConfigIo(DADA_IPE_CONFIG_IO *cfg, uint32_t width, uint32_t height,
                            uint32_t out_image_id, uint32_t mux_mode, uint64_t user_arg) {
    return DadaHfiBuildIpeConfigIoScaled(cfg, width, height, width, height, out_image_id, mux_mode, user_arg);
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

    const uint32_t max_w = (in_w > out_w) ? in_w : out_w;
    const uint32_t num_stripes = (max_w > DADA_HW_MAX_STRIPE_WIDTH)
                                     ? ((max_w + DADA_HW_MAX_STRIPE_WIDTH - 1u) / DADA_HW_MAX_STRIPE_WIDTH)
                                     : 1u;
    const uint32_t total_bytes = (uint32_t)(sizeof(DADA_IPE_SLOUT_MULTI_FRAME) +
                                            (size_t)num_stripes * sizeof(DADA_IPE_SLOUT_STRIPE));
    if (num_stripes == 0u || num_stripes > DADA_OFE_SLOUT_MAX_STRIPES || slout_bytes < total_bytes) {
        return -1;
    }
    if (num_stripes > 1u &&
        (in_w < num_stripes * 16u || out_w < num_stripes * 16u)) {
        return -4;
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
    mf->striping_out_size = (num_stripes > 1u) ? total_bytes : 0u;
    if (num_stripes > 1u) {
        mf->striping_out_offset[0] = (uint32_t)sizeof(DADA_IPE_SLOUT_MULTI_FRAME);
    }
    mf->frame.num_passes_used = 1u;

    DADA_IPE_SLOUT_PASS *p0 = &mf->frame.passes[0];
    p0->line_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][0] = 0u;
    p0->line_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][1] = (uint16_t)(in_h - 1u);
    p0->line_range[out_stripe_port][0] = 0u;
    p0->line_range[out_stripe_port][1] = (uint16_t)(out_h - 1u);
    p0->formats_array_offset = (uint32_t)offsetof(DADA_IPE_SLOUT_MULTI_FRAME, formats);
    p0->num_stripes = (uint16_t)num_stripes;
    p0->right_stripe_count = (int16_t)(num_stripes - 1u);
    p0->stripes_array_offset = (uint32_t)sizeof(DADA_IPE_SLOUT_MULTI_FRAME);

    uint32_t ox_start = 0u;
    uint32_t ix_start = 0u;
    for (uint32_t s = 0u; s < num_stripes; s++) {
        const uint32_t rem_stripes = num_stripes - s;
        const uint32_t rem_ow = out_w - ox_start;
        uint32_t ow_s;
        if (rem_stripes == 1u) {
            ow_s = rem_ow;
        } else {
            const uint32_t max_ow = rem_ow - (rem_stripes - 1u) * 16u;
            ow_s = ((rem_ow / rem_stripes) + 15u) & ~15u;
            if (ow_s > DADA_HW_MAX_STRIPE_WIDTH) ow_s = DADA_HW_MAX_STRIPE_WIDTH;
            if (ow_s > max_ow) ow_s = max_ow & ~15u;
            if (ow_s == 0u) ow_s = 16u;
        }
        const uint32_t ox_end = ox_start + ow_s - 1u;

        const uint32_t rem_iw = in_w - ix_start;
        uint32_t iw_s;
        if (rem_stripes == 1u) {
            iw_s = rem_iw;
        } else {
            const uint32_t max_iw = rem_iw - (rem_stripes - 1u) * 16u;
            iw_s = ((rem_iw / rem_stripes) + 15u) & ~15u;
            if (iw_s > DADA_HW_MAX_STRIPE_WIDTH) iw_s = DADA_HW_MAX_STRIPE_WIDTH;
            if (iw_s > max_iw) iw_s = max_iw & ~15u;
            if (iw_s == 0u) iw_s = 16u;
        }
        const uint32_t ix_end = ix_start + iw_s - 1u;

        stripes[s].pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][0] = (uint16_t)ix_start;
        stripes[s].pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][1] = (uint16_t)ix_end;
        stripes[s].pixel_range[out_stripe_port][0] = (uint16_t)ox_start;
        stripes[s].pixel_range[out_stripe_port][1] = (uint16_t)ox_end;
        if (num_stripes > 1u) {
            stripes[s].stripe[0][0] = (uint8_t)s;
        }
        ox_start += ow_s;
        ix_start += iw_s;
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
    if (!fp || !in_y_iova || !out_y_iova || !slout_iova || !iq_iova || !cdm_buf_iova || !cdm_buf_size) return -1;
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
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_FULL].buf_ptr[0] = in_y_iova;
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_FULL].buf_ptr[1] = in_uv_iova;
    fp->cmd_data.frame_sets[0].buffers[out_image_id].buf_ptr[0] = out_y_iova;
    fp->cmd_data.frame_sets[0].buffers[out_image_id].buf_ptr[1] = out_uv_iova;
    fp->cmd_data.reconfig_io_valid = 0u;
    fp->cmd_data.domain_id = 1u;
    fp->user_arg = user_arg;
    return 0;
}

int DadaHfiSetIpeRefDs64Buffer(DADA_IPE_FRAME_PROCESS *fp, uint32_t ds64_iova) {
    if (!fp || ds64_iova == 0u || (ds64_iova & 0x3Fu) != 0u) return -1;
    fp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_REF_DS_64].buf_ptr[0] = ds64_iova;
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

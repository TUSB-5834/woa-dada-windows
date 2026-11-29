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

void DadaHfiBuildCreateHandle(DADA_HFI_PKT_CREATE_HANDLE *pkt, uint32_t packet_type,
                              uint32_t handle_type, uint64_t user_arg1, uint64_t user_arg2) {
    pkt->size = (uint32_t)sizeof(*pkt);
    pkt->packet_type = packet_type;
    pkt->handle_type = handle_type;
    pkt->user_arg1 = user_arg1;
    pkt->user_arg2 = user_arg2;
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

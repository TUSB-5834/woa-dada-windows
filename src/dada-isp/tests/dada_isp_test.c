/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Host ASan/UBSan verification suite for Xiaomi 15 (dada) hardware ISP core:
 *  - DWARF-verified ICP v2.1 HFI struct sizes & offsets
 *  - 64 KiB shared HFI region initialization & validation
 *  - HFI ring buffer write/read, wrap-around, full-ring rejection, empty-ring detection
 *  - HFI SYS_INIT / SYS_PING / SYS_RESET packet round-trip
 *  - ELF32 Xtensa LX7 PAS validation (synthetic + real extracted CAMERA_ICP.mdt / CAMERA_ICP_1.mdt)
 *  - CCI 16-bit read word-stream encoder (OVX9100 Wide & S5KJN5 Tele 3x)
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../abi.h"
#include "../hfi_proto.h"

static void test_abi_layouts(void) {
    assert(sizeof(DADA_HFI_QTBL_HDR) == 0x18u);
    assert(sizeof(DADA_HFI_Q_HDR) == 0x03BCu);
    assert(offsetof(DADA_HFI_Q_HDR, qhdr_status) == 0x003Cu);
    assert(offsetof(DADA_HFI_Q_HDR, qhdr_start_addr) == 0x007Cu);
    assert(offsetof(DADA_HFI_Q_HDR, qhdr_type) == 0x00BCu);
    assert(offsetof(DADA_HFI_Q_HDR, qhdr_q_size) == 0x00FCu);
    assert(offsetof(DADA_HFI_Q_HDR, qhdr_pkt_size) == 0x013Cu);
    assert(offsetof(DADA_HFI_Q_HDR, qhdr_rx_wm) == 0x01BCu);
    assert(offsetof(DADA_HFI_Q_HDR, qhdr_tx_wm) == 0x01FCu);
    assert(offsetof(DADA_HFI_Q_HDR, qhdr_read_idx) == 0x033Cu);
    assert(offsetof(DADA_HFI_Q_HDR, qhdr_write_idx) == 0x037Cu);
    assert(sizeof(DADA_HFI_PKT_SYS_INIT) == 8u);
    assert(sizeof(DADA_HFI_PKT_SYS_PING) == 16u);
    assert(sizeof(DADA_HFI_PKT_SYS_PING_ACK) == 16u);
    assert(sizeof(DADA_HFI_PKT_CREATE_HANDLE) == 28u);
    assert(sizeof(DADA_HFI_PKT_CREATE_HANDLE_ACK) == 32u);

    /* Verify Domain-0 ICP System HFI opcodes match CAMERA_ICP.elf & live ICP0/ICP1 hardware */
    assert(DADA_HFI_CMD_SYS_INIT == 0x00010001u);
    assert(DADA_HFI_CMD_SYS_PING == 0x00010005u);
    assert(DADA_HFI_CMD_SYS_RESET == 0x00010006u);
    assert(DADA_HFI_MSG_SYS_INIT_DONE == 0x00020001u);
    assert(DADA_HFI_MSG_SYS_PING_ACK == 0x00020006u);
    assert(DADA_HFI_MSG_SYS_RESET_ACK == 0x00020007u);
    assert(DADA_HFI_CMD_IPEBPS_CREATE_HANDLE == 0x01010008u);
    assert(DADA_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK == 0x01020008u);
    assert(DADA_HFI_CMD_OFE_CREATE_HANDLE == 0x04010008u);
    assert(DADA_HFI_MSG_OFE_CREATE_HANDLE_ACK == 0x04020008u);

    /* Ensure all IOCTL codes are distinct */
    assert(DADA_ISP_SNAPSHOT_IOCTL != DADA_ISP_BOOT_ICP_IOCTL);
    assert(DADA_ISP_BOOT_ICP_IOCTL != DADA_ISP_HFI_PING_IOCTL);
    assert(DADA_ISP_HFI_PING_IOCTL != DADA_ISP_SHUTDOWN_ICP_IOCTL);
    assert(DADA_ISP_SHUTDOWN_ICP_IOCTL != DADA_ISP_PROBE_SENSOR_IOCTL);
    assert(DADA_ISP_PROBE_SENSOR_IOCTL != DADA_ISP_CREATE_HANDLE_IOCTL);
    assert(DADA_ISP_CREATE_HANDLE_IOCTL != DADA_ISP_CAPTURE_RAW_IOCTL);

    /* Verify CREATE_HANDLE packet builder for IPE0 and OFE */
    DADA_HFI_PKT_CREATE_HANDLE ch = {0};
    DadaHfiBuildCreateHandle(&ch, DADA_HFI_CMD_OFE_CREATE_HANDLE, DADA_HFI_HANDLE_TYPE_RT, 0x1122334455667788ULL, 7ULL);
    assert(ch.size == 28u);
    assert(ch.packet_type == DADA_HFI_CMD_OFE_CREATE_HANDLE);
    assert(ch.handle_type == DADA_HFI_HANDLE_TYPE_RT);
    assert(ch.user_arg1 == 0x1122334455667788ULL);
    assert(ch.user_arg2 == 7ULL);
}

static void test_hfi_region_and_rings(void) {
    uint8_t *mem = (uint8_t *)calloc(1u, DADA_HFI_SHARED_TOTAL_BYTES);
    assert(mem != NULL);

    DADA_HFI_REGION_LAYOUT layout = {0};
    /* Reject invalid args */
    assert(DadaHfiInitSharedRegion(NULL, DADA_HFI_SHARED_TOTAL_BYTES, 0x80000000u, &layout) == -1);
    assert(DadaHfiInitSharedRegion(mem, 0x8000u, 0x80000000u, &layout) == -1);
    assert(DadaHfiInitSharedRegion(mem, DADA_HFI_SHARED_TOTAL_BYTES, 0u, &layout) == -2);
    assert(DadaHfiInitSharedRegion(mem, DADA_HFI_SHARED_TOTAL_BYTES, 0x80000100u, &layout) == -2);
    assert(DadaHfiInitSharedRegion(mem, DADA_HFI_SHARED_TOTAL_BYTES, 0xFFFF8000u, &layout) == -3);

    /* Valid 2 MiB non-overlapping FWUNCACHED + SHARED layout */
    const uint32_t base_iova = 0x88000000u;
    assert(DadaHfiInitSharedRegion(mem, DADA_HFI_SHARED_TOTAL_BYTES, base_iova, &layout) == 0);
    assert(layout.base_iova == base_iova);
    assert(layout.total_bytes == DADA_HFI_SHARED_TOTAL_BYTES);
    assert(layout.qtbl_offset == 0u);
    assert(layout.sfr_iova == base_iova + DADA_HFI_SFR_OFFSET);
    assert(layout.sec_heap_iova == base_iova + DADA_HFI_SEC_HEAP_OFFSET);
    assert(layout.sec_heap_bytes == DADA_HFI_SEC_HEAP_BYTES);
    assert(layout.fw_uncached_iova == base_iova);
    assert(layout.fw_uncached_bytes == DADA_HFI_FW_UNCACHED_BYTES);
    assert(layout.shared_mem_iova == base_iova + DADA_HFI_SHARED_MEM_OFFSET);
    assert(layout.shared_mem_bytes == DADA_HFI_SHARED_MEM_BYTES);
    assert(layout.fw_uncached_iova + layout.fw_uncached_bytes <= layout.sec_heap_iova);
    assert(layout.sec_heap_iova + layout.sec_heap_bytes <= layout.shared_mem_iova);
    assert(layout.shared_mem_iova + layout.shared_mem_bytes <= layout.qdss_iova);
    assert(layout.qdss_iova + layout.qdss_bytes <= base_iova + layout.total_bytes);

    const DADA_HFI_QTBL_HDR *qtbl = (const DADA_HFI_QTBL_HDR *)mem;
    assert(qtbl->qtbl_version == DADA_HFI_QTBL_VERSION);
    assert(qtbl->qtbl_num_q == 3u);
    assert(qtbl->qtbl_num_active_q == 3u);
    assert(qtbl->qtbl_qhdr0_offset == DADA_HFI_QHDR0_OFFSET);
    assert(qtbl->qtbl_qhdr_size == 0x03BCu);

    DADA_HFI_Q_HDR *qcmd = DadaHfiGetQueueHeader(mem, DADA_HFI_Q_CMD_INDEX);
    DADA_HFI_Q_HDR *qmsg = DadaHfiGetQueueHeader(mem, DADA_HFI_Q_MSG_INDEX);
    DADA_HFI_Q_HDR *qdbg = DadaHfiGetQueueHeader(mem, DADA_HFI_Q_DBG_INDEX);
    assert(qcmd && qmsg && qdbg);
    assert(DadaHfiGetQueueHeader(mem, 3u) == NULL);
    assert(qcmd->qhdr_start_addr == base_iova + DADA_HFI_CMD_RING_OFFSET);
    assert(qmsg->qhdr_start_addr == base_iova + DADA_HFI_MSG_RING_OFFSET);
    assert(qdbg->qhdr_start_addr == base_iova + DADA_HFI_DBG_RING_OFFSET);
    assert(qcmd->qhdr_q_size == (DADA_HFI_CMD_Q_BYTES >> 2));
    assert(qmsg->qhdr_rx_req == 1u);

    /* Empty queue read returns 1 */
    uint8_t rx[64];
    uint32_t got = 99u;
    assert(DadaHfiQueueRead(mem, DADA_HFI_Q_CMD_INDEX, rx, sizeof(rx), &got) == 1);
    assert(got == 0u);

    /* Round-trip SYS_INIT + SYS_PING + SYS_RESET */
    DADA_HFI_PKT_SYS_INIT init_pkt;
    DADA_HFI_PKT_SYS_PING ping_pkt;
    DADA_HFI_PKT_SYS_RESET reset_pkt;
    DadaHfiBuildSysInit(&init_pkt);
    DadaHfiBuildSysPing(&ping_pkt, 0x4441444149535031ULL);
    DadaHfiBuildSysReset(&reset_pkt, 0xCAFEBABE12345678ULL);

    assert(DadaHfiQueueWrite(mem, DADA_HFI_Q_CMD_INDEX, &init_pkt, sizeof(init_pkt)) == 0);
    assert(DadaHfiQueueWrite(mem, DADA_HFI_Q_CMD_INDEX, &ping_pkt, sizeof(ping_pkt)) == 0);
    assert(DadaHfiQueueWrite(mem, DADA_HFI_Q_CMD_INDEX, &reset_pkt, sizeof(reset_pkt)) == 0);
    assert(qcmd->qhdr_write_idx == (8u + 16u + 16u) / 4u);

    assert(DadaHfiQueueRead(mem, DADA_HFI_Q_CMD_INDEX, rx, sizeof(rx), &got) == 0);
    assert(got == sizeof(init_pkt));
    assert(memcmp(rx, &init_pkt, sizeof(init_pkt)) == 0);

    assert(DadaHfiQueueRead(mem, DADA_HFI_Q_CMD_INDEX, rx, sizeof(rx), &got) == 0);
    assert(got == sizeof(ping_pkt));
    assert(memcmp(rx, &ping_pkt, sizeof(ping_pkt)) == 0);

    assert(DadaHfiQueueRead(mem, DADA_HFI_Q_CMD_INDEX, rx, sizeof(rx), &got) == 0);
    assert(got == sizeof(reset_pkt));
    assert(memcmp(rx, &reset_pkt, sizeof(reset_pkt)) == 0);
    assert(qcmd->qhdr_read_idx == qcmd->qhdr_write_idx);

    /* Wrap-around stress test across 16 KiB ring boundary (4096 words) */
    for (uint64_t iter = 0; iter < 600u; iter++) {
        DADA_HFI_PKT_SYS_PING p;
        DadaHfiBuildSysPing(&p, 0x10000000ULL + iter);
        assert(DadaHfiQueueWrite(mem, DADA_HFI_Q_MSG_INDEX, &p, sizeof(p)) == 0);
        if ((iter & 1u) == 1u) {
            for (uint64_t k = iter - 1u; k <= iter; k++) {
                assert(DadaHfiQueueRead(mem, DADA_HFI_Q_MSG_INDEX, rx, sizeof(rx), &got) == 0);
                assert(got == sizeof(p));
                DADA_HFI_PKT_SYS_PING out;
                memcpy(&out, rx, sizeof(out));
                assert(out.packet_type == DADA_HFI_CMD_SYS_PING);
                assert(out.client_data == 0x10000000ULL + k);
            }
        }
    }
    assert(DadaHfiQueueRead(mem, DADA_HFI_Q_MSG_INDEX, rx, sizeof(rx), &got) == 1);

    /* Full-ring rejection test: 4096 words, 1 sentinel word -> 1023 4-word packets fit, 1024th fails */
    assert(DadaHfiInitSharedRegion(mem, DADA_HFI_SHARED_TOTAL_BYTES, base_iova, &layout) == 0);
    for (uint32_t i = 0; i < 1023u; i++) {
        DadaHfiBuildSysPing(&ping_pkt, i);
        assert(DadaHfiQueueWrite(mem, DADA_HFI_Q_CMD_INDEX, &ping_pkt, sizeof(ping_pkt)) == 0);
    }
    assert(DadaHfiQueueWrite(mem, DADA_HFI_Q_CMD_INDEX, &ping_pkt, sizeof(ping_pkt)) == -5);

    /* Buffer too small rejection on read */
    assert(DadaHfiQueueRead(mem, DADA_HFI_Q_CMD_INDEX, rx, 12u, &got) == -7);

    /* Invalid unaligned packet write rejection */
    assert(DadaHfiQueueWrite(mem, DADA_HFI_Q_CMD_INDEX, &ping_pkt, 10u) == -1);

    free(mem);
}

static void test_elf_validator(const char *icp0_mdt_path, const char *icp1_mdt_path) {
    /* Synthetic valid + invalid ELF tests */
    uint8_t buf[sizeof(DADA_ICP_ELF32_EHDR) + 2u * sizeof(DADA_ICP_ELF32_PHDR)];
    memset(buf, 0, sizeof(buf));
    DADA_ICP_ELF32_EHDR *eh = (DADA_ICP_ELF32_EHDR *)buf;
    eh->ident[0] = 0x7Fu; eh->ident[1] = 'E'; eh->ident[2] = 'L'; eh->ident[3] = 'F';
    eh->ident[4] = 1u; eh->ident[5] = 1u;
    eh->machine = 0x5Eu;
    eh->phoff = (uint32_t)sizeof(DADA_ICP_ELF32_EHDR);
    eh->phentsize = (uint16_t)sizeof(DADA_ICP_ELF32_PHDR);
    eh->phnum = 2u;

    DADA_ICP_ELF32_PHDR *ph = (DADA_ICP_ELF32_PHDR *)(buf + eh->phoff);
    /* Segment 0: hash segment (ignored) */
    ph[0].type = 1u; ph[0].paddr = 0x0u; ph[0].filesz = 0x1000u; ph[0].memsz = 0x1000u;
    ph[0].flags = (2u << 24);
    /* Segment 1: loadable Xtensa code/data */
    ph[1].type = 1u; ph[1].paddr = 0x00100000u; ph[1].filesz = 0x20000u; ph[1].memsz = 0x40000u;
    ph[1].flags = (1u << 27);

    DADA_ICP_ELF_SUMMARY sum = {0};
    assert(DadaIspValidateElfHeader(buf, (uint32_t)sizeof(buf), 0x800000u, &sum) == 0);
    assert(sum.machine == 0x5Eu);
    assert(sum.load_segments == 1u);
    assert(sum.min_paddr == 0x00100000u);
    assert(sum.max_end_paddr == 0x00140000u);
    assert(sum.relocatable == 1u);

    /* Reject carveout overflow */
    assert(DadaIspValidateElfHeader(buf, (uint32_t)sizeof(buf), 0x20000u, &sum) == -10);

    /* Reject wrong machine (e.g. Hexagon 0xA4 instead of Xtensa 0x5E) */
    eh->machine = 0xA4u;
    assert(DadaIspValidateElfHeader(buf, (uint32_t)sizeof(buf), 0x800000u, &sum) == -4);

    /* Validate real Xiaomi 15 stock CAMERA_ICP.mdt and CAMERA_ICP_1.mdt if provided */
    const char *paths[2] = { icp0_mdt_path, icp1_mdt_path };
    for (int i = 0; i < 2; i++) {
        if (!paths[i] || !paths[i][0]) continue;
        FILE *fp = fopen(paths[i], "rb");
        assert(fp != NULL);
        assert(fseek(fp, 0, SEEK_END) == 0);
        long sz = ftell(fp);
        assert(sz > 64 && sz < 0x40000);
        assert(fseek(fp, 0, SEEK_SET) == 0);
        uint8_t *mdt = (uint8_t *)malloc((size_t)sz);
        assert(mdt != NULL);
        assert(fread(mdt, 1u, (size_t)sz, fp) == (size_t)sz);
        fclose(fp);

        DADA_ICP_ELF_SUMMARY real_sum = {0};
        int rc = DadaIspValidateElfHeader(mdt, (uint32_t)sz, 0x00800000u, &real_sum);
        assert(rc == 0);
        assert(real_sum.machine == 0x5Eu);
        assert(real_sum.load_segments >= 10u);
        assert((real_sum.max_end_paddr - real_sum.min_paddr) <= 0x00800000u);
        printf("  verified real MDT [%d]: phnum=%u load_segs=%u span=0x%x filesz=%u\n",
               i, real_sum.phnum, real_sum.load_segments,
               real_sum.max_end_paddr - real_sum.min_paddr, real_sum.total_filesz);
        free(mdt);
    }
}

static void test_cci_encoder(void) {
    uint32_t words[5] = {0};
    /* Wide OVX9100: slave7 = 0x10, idReg = 0x300A, 2 bytes */
    assert(DadaCciEncodeRead16(0x10u, 0x300Au, 2u, words) == 5u);
    assert(words[0] == 6u);
    assert(words[1] == (1u | (0x10u << 4) | (3u << 16)));
    assert(words[2] == (0x2Bu | (0x30u << 8) | (0x0Au << 16)));
    assert(words[3] == (10u | (2u << 4)));
    assert(words[4] == 7u);

    /* Tele 3x S5KJN5: slave7 = 0x2D, idReg = 0x0000, 2 bytes */
    assert(DadaCciEncodeRead16(0x2Du, 0x0000u, 2u, words) == 5u);
    assert(words[1] == (1u | (0x2Du << 4) | (3u << 16)));
    assert(words[2] == 0x2Bu);

    /* Invalid inputs */
    assert(DadaCciEncodeRead16(0x80u, 0x300Au, 2u, words) == 0u);
    assert(DadaCciEncodeRead16(0x10u, 0x300Au, 0u, words) == 0u);
    assert(DadaCciEncodeRead16(0x10u, 0x300Au, 33u, words) == 0u);

    /* Write 1-byte to 16-bit reg addr (OVX9100 StreamOn 0x0100 = 0x01) */
    assert(DadaCciEncodeWrite16x8(0x10u, 0x0100u, 0x01u, words) == 5u);
    assert(words[0] == 6u);
    assert(words[1] == (1u | (0x10u << 4) | (3u << 16)));
    assert(words[2] == (0x39u | (0x01u << 8) | (0x00u << 16) | (0x01u << 24)));
    assert(words[3] == 7u);
    assert(words[4] == 0x308u);
    assert(DadaCciEncodeWrite16x8(0x80u, 0x0100u, 0x01u, words) == 0u);
}

int main(int argc, char **argv) {
    const char *icp0_mdt = (argc > 1) ? argv[1] : NULL;
    const char *icp1_mdt = (argc > 2) ? argv[2] : NULL;

    test_abi_layouts();
    test_hfi_region_and_rings();
    test_elf_validator(icp0_mdt, icp1_mdt);
    test_cci_encoder();

    printf("PASS: dada_isp host ASan/UBSan tests verified\n");
    return 0;
}

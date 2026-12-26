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
#include "../titan980.h"
/* Include aaa_ctrl.h BEFORE sensor_desc.h to verify include-order independence in Base & Extended builds */
#include "../aaa_ctrl.h"
#include "../sensor_desc.h"

#ifdef DADA_ISP_TEST_EXTENDED
#include "../actuator_ois_flash.h"
#endif

static int is_known_dsr2_blob(const char *name) {
    static const char *const k_blobs[17] = {
        "ovx9100_mode24.bin",
        "ovx9100_4096x2304_30fps.bin",
        "ovx9100_4096x2304_60fps.bin",
        "ovx9100_4096x2560_60fps.bin",
        "ovx9100_8192x6144_30fps.bin",
        "ovx9100_8192x6144_12fps.bin",
        "s5kjn5_tele3x.bin",
        "s5kjn5_4096x3072_30fps.bin",
        "s5kjn5_4096x2560_60fps.bin",
        "s5kjn5_8192x6144_15fps.bin",
        "s5kjn1_ultra.bin",
        "s5kjn1_3456x2160_60fps.bin",
        "s5kjn1_8160x6144_10fps.bin",
        "ov32b40_front.bin",
        "ov32b40_3264x1836_60fps.bin",
        "ov32b40_6528x4896_15fps.bin",
        "ov32b40_1632x1224_10fps.bin",
    };
    if (!name) return 0;
    for (size_t i = 0; i < sizeof(k_blobs) / sizeof(k_blobs[0]); i++) {
        if (strcmp(name, k_blobs[i]) == 0) return 1;
    }
    return 0;
}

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

    /* Verify Domain-1 BPS (1..4) vs IPE (5..8) and Domain-4 OFE (1..4) async opcodes */
    assert(DADA_HFI_BPS_OPCODE_CONFIG_IO == 1u);
    assert(DADA_HFI_BPS_OPCODE_FRAME_PROCESS == 2u);
    assert(DADA_HFI_BPS_OPCODE_ABORT == 3u);
    assert(DADA_HFI_BPS_OPCODE_DESTROY == 4u);
    assert(DADA_HFI_IPE_OPCODE_CONFIG_IO == 5u);
    assert(DADA_HFI_IPE_OPCODE_FRAME_PROCESS == 6u);
    assert(DADA_HFI_IPE_OPCODE_ABORT == 7u);
    assert(DADA_HFI_IPE_OPCODE_DESTROY == 8u);
    assert(DADA_HFI_OFE_OPCODE_CONFIG_IO == 1u);
    assert(DADA_HFI_OFE_OPCODE_FRAME_PROCESS == 2u);
    assert(DADA_HFI_OFE_OPCODE_ABORT == 3u);
    assert(DADA_HFI_OFE_OPCODE_DESTROY == 4u);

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

static void test_ofe_async_and_config_io(void) {
    /* Recorded 2560x1920 timeout wrote two Y rows and one UV row of stripe 0. */
    const uint8_t partial[] = {0,0,0xAA,0xAA, 0xAA,0xAA,0xAA,0xAA, 0,3,0xAA,0xAA};
    DADA_PLANE_STATS stats = DadaHfiPlaneStats(partial, sizeof(partial), 4u);
    assert(stats.changed == 4u && stats.nonzero == 1u && stats.rows == 2u);
    assert(DadaHfiPlaneStats(partial, sizeof(partial), 0u).rows == 0u);
    assert(DadaHfiPlaneStats(partial, sizeof(partial)-1u, 4u).rows == 0u);
    assert(DadaHfiPlaneStats(NULL, sizeof(partial), 4u).rows == 0u);
    assert(!DadaHfiNv12Ready(0x0402000eu, 9u, 0xa0007u, 896u, 448u));
    assert(!DadaHfiNv12Ready(0x0402000eu, 0u, 0xa0007u, 896u, 448u));
    assert(!DadaHfiNv12Ready(0x0402000eu, 9u, 0u, 896u, 448u));
    assert(!DadaHfiNv12Ready(0x0402000eu, 0u, 0u, 896u, 0u));
    assert(!DadaHfiNv12Ready(0u, 0u, 0u, 896u, 448u));
    assert(DadaHfiNv12Ready(0x0402000eu, 0u, 0u, 4915200u, 2457600u));
    assert(DadaHfiNv12Ready(0x0102000eu, 0u, 0u, 4915200u, 2457600u));

    DADA_HFI_PKT_DEV_ASYNC_INDIRECT ind = {0};
    DadaHfiBuildDevAsyncIndirect(&ind, DADA_HFI_CMD_OFE_ASYNC_CMD_INDIRECT,
                                 DADA_HFI_OFE_OPCODE_CONFIG_IO, 0x10000001u, 0x90140000u,
                                 0x1122334455667788ULL, 42ULL);
    assert(ind.size == 0x28u);
    assert(ind.packet_type == 0x0401000Eu);
    assert(ind.opcode == 1u);
    assert(ind.num_fw_handles == 1u);
    assert(ind.fw_handle == 0x10000001u);
    assert(ind.indirect_iova == 0x90140000u);
    assert(ind.user_data1 == 0x1122334455667788ULL);
    assert(ind.user_data2 == 42ULL);

    DADA_HFI_PKT_DEV_ASYNC_DESTROY dst = {0};
    DadaHfiBuildDevAsyncDestroy(&dst, DADA_HFI_CMD_OFE_ASYNC_CMD_DIRECT,
                                DADA_HFI_OFE_OPCODE_DESTROY, 0x10000001u,
                                0xAABBCCDDEEFF0011ULL, 99ULL, 0xCAFEBABEULL);
    assert(dst.size == 0x2Cu);
    assert(dst.packet_type == 0x0401000Au);
    assert(dst.opcode == 4u);
    assert(dst.num_fw_handles == 1u);
    assert(dst.fw_handle == 0x10000001u);
    assert(dst.destroy_user_data == 0xCAFEBABEULL);

    DADA_OFE_CONFIG_IO *cfg = (DADA_OFE_CONFIG_IO *)malloc(sizeof(*cfg));
    assert(cfg != NULL);
    assert(DadaHfiBuildOfeConfigIo(cfg, 2560u, 1920u,
                                   DADA_OFE_IN_PORT_FE0, DADA_OFE_FMT_MIPI_10, 0u,
                                   DADA_OFE_OUT_PORT_VIDEO_FULL, DADA_OFE_FMT_LINEAR_NV12,
                                   0x4F46454346473031ULL) == 0);
    assert(cfg->max_batch_size == 1u);
    assert(offsetof(DADA_OFE_CONFIG_IO, max_batch_size) == 0xA1E0u);
    assert(cfg->num_passes == 1u);
    assert(cfg->user_data == 0x4F46454346473031ULL);
    assert(cfg->in_images[0][0].format == DADA_OFE_FMT_MIPI_10);
    assert(cfg->in_images[0][0].width == 2560u);
    assert(cfg->in_images[0][0].height == 1920u);
    assert(cfg->in_images[0][0].buf_layout[0].stride == 3200u);
    assert(cfg->in_images[0][0].buf_layout[0].slice_height == 1920u);
    assert(cfg->out_images[0][0].format == DADA_OFE_FMT_LINEAR_NV12);
    assert(cfg->out_images[0][0].width == 2560u);
    assert(cfg->out_images[0][0].height == 1920u);
    assert(cfg->out_images[0][0].buf_layout[0].stride == 2560u);
    assert(cfg->out_images[0][0].buf_layout[0].slice_height == 1920u);
    assert(cfg->out_images[0][0].buf_layout[1].stride == 2560u);
    assert(cfg->out_images[0][0].buf_layout[1].slice_height == 960u);
    /* Reject invalid dimensions (including >16384 / stride uint32 overflow) or ports */
    assert(DadaHfiBuildOfeConfigIo(cfg, 32u, 1920u, 0u, 2u, 0u, 0u, 20u, 0ULL) == -1);
    assert(DadaHfiBuildOfeConfigIo(cfg, 0x40000000u, 1920u, 0u, 2u, 0u, 0u, 20u, 0ULL) == -1);
    assert(DadaHfiBuildOfeConfigIo(cfg, 16386u, 1920u, 0u, 2u, 0u, 0u, 20u, 0ULL) == -1);
    assert(DadaHfiBuildOfeConfigIo(cfg, 2560u, 16386u, 0u, 2u, 0u, 0u, 20u, 0ULL) == -1);
    assert(DadaHfiBuildOfeConfigIo(cfg, 2560u, 1920u, 14u, 2u, 0u, 0u, 20u, 0ULL) == -2);
    assert(DadaHfiBuildOfeConfigIo(cfg, 2560u, 1920u, 0u, 2u, 0u, 23u, 20u, 0ULL) == -2);
    free(cfg);

    DADA_HFI_PKT_SET_DEBUG_CFG dbg = {0};
    DadaHfiBuildSetDebugCfg(&dbg, DADA_HFI_DEBUG_LVL_ALL, DADA_HFI_DEBUG_MODE_QUEUE);
    assert(dbg.size == 0x18u);
    assert(dbg.packet_type == DADA_HFI_CMD_SYS_SET_PROPERTY);
    assert(dbg.num_prop == 1u);
    assert(dbg.prop_id == DADA_HFI_PROP_SYS_DEBUG_CFG);
    assert(dbg.debug_lvl == 0x3Fu);
    assert(dbg.debug_mode == 1u);

    DADA_OFE_FRAME_PROCESS *fp = (DADA_OFE_FRAME_PROCESS *)malloc(sizeof(*fp));
    assert(fp != NULL);
    assert(DadaHfiBuildOfeFrameProcess(fp, 7u,
                                       DADA_OFE_IN_PORT_FE0, 0xF2AE6000u,
                                       DADA_OFE_OUT_PORT_VIDEO_FULL, 0xF23CE000u, 0xF287E000u,
                                       0x901A0000u, 0x10000u, 0x90190000u, 0x10000u) == 0);
    assert(fp->num_passes == 1u);
    /* Titan980 (SM8750) addressExtnEnabled == 1: FrameBufferPtr fields are PA >> 8,
     * while strip_lib_out_addr / cdm_buf_addr remain unshifted 32-bit CPU/CDM addresses. */
    assert(fp->passes[0].in_bufs[0][0].buf_ptr[0] == (0xF2AE6000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(fp->passes[0].out_bufs[0][0].buf_ptr[0] == (0xF23CE000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(fp->passes[0].out_bufs[0][0].buf_ptr[1] == (0xF287E000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(fp->passes[0].skip_pass == 0u);
    assert(*(const uint32_t *)((const uint8_t *)fp + 0x00000u) == 1u);
    assert(*(const uint32_t *)((const uint8_t *)fp + 0x00030u) == 0x00F2AE60u);
    assert(*(const uint32_t *)((const uint8_t *)fp + 0x01FB0u) == 0x00F23CE0u);
    assert(*(const uint32_t *)((const uint8_t *)fp + 0x01FB4u) == 0x00F287E0u);
    assert(*(const uint32_t *)((const uint8_t *)fp + 0x05370u) == 0u);
    assert(fp->request_id == 7u);
    assert(fp->frame_op_mode == DADA_OFE_OPMODE_NRT);
    assert(offsetof(DADA_OFE_FRAME_PROCESS, frame_op_mode) == 0x34278u);
    assert(*(const uint32_t *)((const uint8_t *)fp + 0x34278u) == 2u);
    assert(fp->frames_in_batch == 1u);
    assert(fp->reconfig_io_flag == 0u);
    assert(fp->strip_lib_out_addr == 0x901A0000u);
    assert(fp->cdm_buf_addr == 0x90190000u);
    assert(fp->cdm_buf_size == 0x10000u);
    assert(DadaHfiBuildOfeFrameProcess(fp, 1u, 0u, 0u, 0u, 0x81000000u, 0u, 0x901A0000u, 0x10000u, 0x90190000u, 0x10000u) == -1);
    assert(DadaHfiBuildOfeFrameProcess(fp, 1u, 0u, 0x80000080u, 0u, 0x81000000u, 0u, 0x901A0000u, 0x10000u, 0x90190000u, 0x10000u) == -1);
    assert(DadaHfiBuildOfeFrameProcess(fp, 1u, 0u, 0x80000000u, 0u, 0x81000040u, 0u, 0x901A0000u, 0x10000u, 0x90190000u, 0x10000u) == -1);
    assert(DadaHfiBuildOfeFrameProcess(fp, 1u, 0u, 0x80000000u, 0u, 0x81000000u, 0x81000080u, 0x901A0000u, 0x10000u, 0x90190000u, 0x10000u) == -1);
    free(fp);
}

static void test_m1_ubwc_slout_and_ipe(void) {
    assert(DADA_ISP_SENSOR_MAX_COUNT == 4u);
    assert(DADA_ISP_IPE_FRAME_IOCTL != DADA_ISP_OFE_FRAME_IOCTL);
    assert(DADA_ISP_3A_CTRL_IOCTL != DADA_ISP_STREAM_CLOSE_IOCTL);

    /* 1. HFI_PROPERTY_SYS_UBWC_CONFIG_EX */
    DADA_HFI_PKT_SET_UBWC_CFG_EX ubwc = {0};
    DadaHfiBuildSetUbwcCfgEx(&ubwc, 0u, 0u,
                             DADA_SM8750_UBWC_FETCH_CFG, DADA_SM8750_UBWC_WRITE_CFG,
                             DADA_SM8750_UBWC_FETCH_CFG, DADA_SM8750_UBWC_WRITE_CFG);
    assert(ubwc.size == 40u);
    assert(ubwc.packet_type == DADA_HFI_CMD_SYS_SET_PROPERTY);
    assert(ubwc.num_prop == 1u);
    assert(ubwc.prop_id == DADA_HFI_PROP_SYS_UBWC_CONFIG_EX);
    assert(ubwc.ipe_fetch_cfg == 0x0003F083u);
    assert(ubwc.ipe_write_cfg == 0x0001620Fu);
    assert(ubwc.ofe_fetch_cfg == 0x0003F083u);
    assert(ubwc.ofe_write_cfg == 0x0001620Fu);

    /* 2. OFE slout: verify non-square 2560x1920 uses 448px lineBufferSize striping (6 stripes) */
    uint8_t *ofe_slout = (uint8_t *)malloc(DADA_OFE_SHMEM_SLOUT_BYTES);
    assert(ofe_slout != NULL);
    assert(DadaHfiBuildOfeSlout(ofe_slout, DADA_OFE_SHMEM_SLOUT_BYTES,
                                2560u, 1920u, DADA_OFE_OUT_PORT_VIDEO_FULL, 0u) == 0);
    uint32_t v0 = 0, v1 = 0, vo0 = 0, vo1 = 0, h0 = 0, h1 = 0, ho0 = 0, ho1 = 0;
    int16_t nstripes = 0;
    memcpy(&v0,  ofe_slout + 0x008u, 4u);
    memcpy(&v1,  ofe_slout + 0x00Cu, 4u);
    memcpy(&vo0, ofe_slout + 0x030u, 4u);
    memcpy(&vo1, ofe_slout + 0x034u, 4u);
    memcpy(&nstripes, ofe_slout + 1460u, 2u);
    memcpy(&h0,  ofe_slout + 1500u + 0x004u, 4u);
    memcpy(&h1,  ofe_slout + 1500u + 0x008u, 4u);
    memcpy(&ho0, ofe_slout + 1500u + 0x02Cu, 4u);
    memcpy(&ho1, ofe_slout + 1500u + 0x030u, 4u);
    assert(v0 == 0u && v1 == 1919u);
    assert(vo0 == 0u && vo1 == 1919u);
    assert(nstripes == 6); /* ceil(2560 / 432) = 6 (matches libofestriping.so Titan980 apollo) */
    assert(ho0 == 0u && ho1 == 427u);
    assert(h0 == 0u && h1 == 435u); /* +4px postAnrChromaUp + +4px Demosaic = +8px right overlap */
    {
        int16_t hdr_sz = 0, st_sz = 0;
        int32_t ls = -1, rs = -1, ls_last = -1, rs_last = -1;
        uint16_t vid_yc_sz = 99u, vid_cc_sz = 99u, pre_vid_y_en = 0u, pre_vid_c_en = 0u, pre_disp_c_en = 99u, cu422_c = 99u;
        uint16_t vcd_en = 99u, hcd_en = 99u, hcd_in = 99u;
        uint16_t vm_vy_en = 0u, vm_vc_en = 0u, vm_vc_in = 0u, vm_vc_out = 0u, vm_vc_ir = 0u;
        uint16_t vm_dc_en = 99u, vm_dc_in = 99u, vm_dc_out = 99u, vm_dc_ir = 99u;
        uint16_t hm_vy_en = 0u, hm_vc_en = 0u, hm_vc_in = 0u, hm_vc_out = 0u, hm_dc_en = 99u, hm_vc_ir = 0u;
        uint16_t hpre_vid_c_en = 0u, vvid_y_en = 0u, vvid_c_en = 0u, vdisp_y_en = 99u, hvid_y_en = 0u, hvid_c_en = 0u;
        int16_t vr_vc_pre[2] = {0}, vr_vc_out[2] = {0}, vr_dc_pre[2] = {99, 99}, vr_dc_out[2] = {99, 99};
        int16_t hr_vc_pre[2] = {0}, hr_vc_out[2] = {0}, hr_dem_in[2] = {0};
        uint32_t vcd_step = 99u, hcd_step = 99u;
        uint32_t vm_vy = 0u, vm_vc = 0u, vm_dy = 99u, vm_dc = 99u;
        uint32_t hm_vy = 0u, hm_vc = 0u, hm_dy = 99u, hm_dc = 99u;
        const uint32_t last_base = DADA_OFE_SLOUT_STRIPE_OFFSET + 5u * DADA_OFE_SLOUT_STRIPE_STRIDE;
        memcpy(&hdr_sz, ofe_slout + 0x000u, 2u);
        memcpy(&st_sz,  ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x000u, 2u);
        memcpy(&ls,      ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x490u, 4u);
        memcpy(&rs,      ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x494u, 4u);
        memcpy(&ls_last, ofe_slout + last_base + 0x490u, 4u);
        memcpy(&rs_last, ofe_slout + last_base + 0x494u, 4u);
        memcpy(&cu422_c,       ofe_slout + 0x058u + 0x0B0u, 2u); /* unused -> 0 */
        memcpy(&pre_vid_y_en,  ofe_slout + 0x058u + 0x0C2u, 2u); /* vCrop.preMndsVideoY.cropEnable */
        memcpy(&pre_vid_c_en,  ofe_slout + 0x058u + 0x0CAu, 2u); /* vCrop.preMndsVideoC.cropEnable */
        memcpy(&pre_disp_c_en, ofe_slout + 0x058u + 0x0DAu, 2u); /* unused -> 0 */
        memcpy(&vid_yc_sz,     ofe_slout + 0x058u + 0x110u, 2u); /* inputSize=0 (matches libofestriping) */
        memcpy(&vvid_y_en,     ofe_slout + 0x058u + 0x112u, 2u); /* vCrop.videoFullOutY.cropEnable */
        memcpy(&vid_cc_sz,     ofe_slout + 0x058u + 0x118u, 2u); /* inputSize=0 (matches libofestriping) */
        memcpy(&vvid_c_en,     ofe_slout + 0x058u + 0x11Au, 2u); /* vCrop.videoFullOutC.cropEnable */
        memcpy(&vdisp_y_en,    ofe_slout + 0x058u + 0x132u, 2u); /* unused -> 0 */
        memcpy(&vcd_step,   ofe_slout + 0x1B8u + 0x078u + 0x04u, 4u); /* unused -> 0 */
        memcpy(&vcd_en,     ofe_slout + 0x1B8u + 0x078u + 0x08u, 2u);
        memcpy(&vm_vy,      ofe_slout + 0x1B8u + 0x0D4u + 0x04u, 4u); /* vScalar.mndsVideoY.phase_step */
        memcpy(&vm_vy_en,   ofe_slout + 0x1B8u + 0x0D4u + 0x08u, 2u);
        memcpy(&vm_vc,      ofe_slout + 0x1B8u + 0x0F4u + 0x04u, 4u); /* vScalar.mndsVideoC.phase_step */
        memcpy(&vm_vc_en,   ofe_slout + 0x1B8u + 0x0F4u + 0x08u, 2u);
        memcpy(&vm_vc_in,   ofe_slout + 0x1B8u + 0x0F4u + 0x0Au, 2u);
        memcpy(&vm_vc_out,  ofe_slout + 0x1B8u + 0x0F4u + 0x0Cu, 2u);
        memcpy(&vm_vc_ir,   ofe_slout + 0x1B8u + 0x0F4u + 0x10u, 2u);
        memcpy(&vm_dy,      ofe_slout + 0x1B8u + 0x114u + 0x04u, 4u); /* unused -> 0 */
        memcpy(&vm_dc,      ofe_slout + 0x1B8u + 0x134u + 0x04u, 4u);
        memcpy(&vm_dc_en,   ofe_slout + 0x1B8u + 0x134u + 0x08u, 2u);
        memcpy(&vm_dc_in,   ofe_slout + 0x1B8u + 0x134u + 0x0Au, 2u);
        memcpy(&vm_dc_out,  ofe_slout + 0x1B8u + 0x134u + 0x0Cu, 2u);
        memcpy(&vm_dc_ir,   ofe_slout + 0x1B8u + 0x134u + 0x10u, 2u);
        memcpy(vr_vc_pre,   ofe_slout + 0x360u + 0x0B4u, 4u);
        memcpy(vr_vc_out,   ofe_slout + 0x360u + 0x0BCu, 4u);
        memcpy(vr_dc_pre,   ofe_slout + 0x360u + 0x0E4u, 4u);
        memcpy(vr_dc_out,   ofe_slout + 0x360u + 0x0ECu, 4u);
        memcpy(&hpre_vid_c_en, ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x054u + 0x0CAu, 2u);
        memcpy(&hvid_y_en,  ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x054u + 0x112u, 2u);
        memcpy(&hvid_c_en,  ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x054u + 0x11Au, 2u);
        memcpy(&hcd_step,   ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x1B4u + 0x078u + 0x04u, 4u);
        memcpy(&hcd_en,     ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x1B4u + 0x078u + 0x08u, 2u);
        memcpy(&hcd_in,     ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x1B4u + 0x078u + 0x0Au, 2u);
        memcpy(&hm_vy,      ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x1B4u + 0x0D4u + 0x04u, 4u);
        memcpy(&hm_vy_en,   ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x1B4u + 0x0D4u + 0x08u, 2u);
        memcpy(&hm_vc,      ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x1B4u + 0x0F4u + 0x04u, 4u);
        memcpy(&hm_vc_en,   ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x1B4u + 0x0F4u + 0x08u, 2u);
        memcpy(&hm_vc_in,   ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x1B4u + 0x0F4u + 0x0Au, 2u);
        memcpy(&hm_vc_out,  ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x1B4u + 0x0F4u + 0x0Cu, 2u);
        memcpy(&hm_vc_ir,   ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x1B4u + 0x0F4u + 0x10u, 2u);
        memcpy(&hm_dy,      ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x1B4u + 0x114u + 0x04u, 4u);
        memcpy(&hm_dc,      ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x1B4u + 0x134u + 0x04u, 4u);
        memcpy(&hm_dc_en,   ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x1B4u + 0x134u + 0x08u, 2u);
        memcpy(hr_dem_in,   ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x35Cu + 0x01Cu, 4u);
        memcpy(hr_vc_pre,   ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x35Cu + 0x0B4u, 4u);
        memcpy(hr_vc_out,   ofe_slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x35Cu + 0x0BCu, 4u);
        assert(hdr_sz == (int16_t)DADA_OFE_SLOUT_HEADER_BYTES && hdr_sz == 0x05DC);
        assert(st_sz == (int16_t)DADA_OFE_SLOUT_STRIPE_STRIDE && st_sz == 0x06D8);
        assert(ls == 1 && rs == 0 && ls_last == 0 && rs_last == 1);
        assert(cu422_c == 0u && pre_vid_y_en == 1u && pre_vid_c_en == 1u && pre_disp_c_en == 0u);
        assert(vid_yc_sz == 0u && vid_cc_sz == 0u);
        assert(vvid_y_en == 1u && vvid_c_en == 1u && vdisp_y_en == 0u);
        assert(hpre_vid_c_en == 1u && hvid_y_en == 1u && hvid_c_en == 1u);
        assert(vcd_en == 1u && vcd_step == 0x00400000u);
        /* Active VIDEO_FULL enables mndsVideoY (1:1) & mndsVideoC (2:1) on H and V; inactive blocks stay 0 */
        assert(vm_vy_en == 1u && vm_vy == 0x00200000u);
        assert(vm_vc_en == 1u && vm_vc == 0x00400000u && vm_vc_in == 1920u && vm_vc_out == 960u && vm_vc_ir == 3u);
        assert(vm_dy == 0u && vm_dc_en == 0u && vm_dc == 0u && vm_dc_in == 0u && vm_dc_out == 0u && vm_dc_ir == 0u);
        assert(vr_vc_pre[0] == 0 && vr_vc_pre[1] == 959 && vr_vc_out[0] == 0 && vr_vc_out[1] == 959);
        assert(vr_dc_pre[0] == 0 && vr_dc_pre[1] == 0 && vr_dc_out[0] == 0 && vr_dc_out[1] == 0);
        assert(hr_dem_in[0] == 0 && hr_dem_in[1] == 435);
        assert(hr_vc_pre[0] == 0 && hr_vc_pre[1] == 213 && hr_vc_out[0] == 0 && hr_vc_out[1] == 213);
        assert(hcd_en == 1u && hcd_step == 0x00400000u && hcd_in == 432u);
        assert(hm_vy_en == 1u && hm_vy == 0x00200000u && hm_vc == 0x00400000u && hm_dy == 0u && hm_dc == 0u);
        assert(hm_vc_en == 1u && hm_vc_in == 428u && hm_vc_out == 214u && hm_dc_en == 0u && hm_vc_ir == 3u);
        assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_WIDE, 8192u, 6144u, 30u),
                      "ovx9100_8192x6144_30fps.bin") == 0);
        assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_WIDE, 4096u, 2304u, 30u),
                      "ovx9100_4096x2304_30fps.bin") == 0);
    }
    free(ofe_slout);

    {
        uint8_t ofe_iq[DADA_OFE_IQ_SETTINGS_BYTES];
        assert(DadaHfiBuildOfeIqSettings(ofe_iq, sizeof(ofe_iq), DADA_OFE_FMT_MIPI_10,
                                         DADA_OFE_OUT_PORT_VIDEO_FULL, DADA_OFE_FMT_LINEAR_NV12) == 0);
        uint32_t top0 = 0u, demux = 99u, xform = 99u, conv21 = 0u, demosaic = 0u;
        uint32_t vid_y_max = 0u, vid_c_max = 0u, disp_y_max = 0u, disp_c_max = 0u;
        memcpy(&top0, ofe_iq + 0x000u, 4u);
        memcpy(&demux, ofe_iq + 0x008u, 4u);
        memcpy(&xform, ofe_iq + 0x01Cu, 4u);
        memcpy(&conv21, ofe_iq + 0x074u, 4u);
        memcpy(&demosaic, ofe_iq + 0x0DCu, 4u);
        memcpy(&vid_y_max, ofe_iq + 0x144u, 4u);
        memcpy(&vid_c_max, ofe_iq + 0x14Cu, 4u);
        memcpy(&disp_y_max, ofe_iq + 0x15Cu, 4u);
        memcpy(&disp_c_max, ofe_iq + 0x164u, 4u);
        assert((top0 & 0x1Fu) == DADA_OFE_TOP_FE0_MODE_RAW);
        assert((top0 & DADA_OFE_TOP_CFG0_MUX_ANR_SRC_SEL) == DADA_OFE_TOP_CFG0_MUX_ANR_SRC_SEL);
        assert((top0 & (DADA_OFE_TOP_CFG0_DISP_DS4_R2PD_DIS | DADA_OFE_TOP_CFG0_VID_DS4_R2PD_DIS)) ==
               (DADA_OFE_TOP_CFG0_DISP_DS4_R2PD_DIS | DADA_OFE_TOP_CFG0_VID_DS4_R2PD_DIS));
        assert(demux == 0u && demosaic == 0x00004001u && xform == 1u && conv21 == 0u);
        assert(vid_y_max == 1023u && vid_c_max == 1023u && disp_y_max == 1023u && disp_c_max == 1023u);

        /* Diagnostic module toggles only clear/set their own bits. */
        DadaHfiApplyOfeIqDiag(ofe_iq, 0u);
        memcpy(&demosaic, ofe_iq + 0x0DCu, 4u);
        memcpy(&conv21, ofe_iq + 0x074u, 4u);
        assert(demosaic == 0x00004001u && conv21 == 0u);
        DadaHfiApplyOfeIqDiag(ofe_iq, DADA_ISP_OFE_FLAG_DIAG_NO_DEMOSAIC |
                                      DADA_ISP_OFE_FLAG_DIAG_MUX_RGB |
                                      DADA_ISP_OFE_FLAG_DIAG_NO_XFORM |
                                      DADA_ISP_OFE_FLAG_DIAG_CLAMP14);
        memcpy(&top0, ofe_iq + 0x000u, 4u);
        memcpy(&xform, ofe_iq + 0x01Cu, 4u);
        memcpy(&demosaic, ofe_iq + 0x0DCu, 4u);
        memcpy(&conv21, ofe_iq + 0x074u, 4u);
        memcpy(&vid_y_max, ofe_iq + 0x144u, 4u);
        memcpy(&vid_c_max, ofe_iq + 0x14Cu, 4u);
        assert((top0 & DADA_OFE_TOP_CFG0_MUX_RGB_OUT) == DADA_OFE_TOP_CFG0_MUX_RGB_OUT);
        assert(demosaic == 0u && xform == 0u && conv21 == 0u);
        assert(vid_y_max == (255u << 6u) && vid_c_max == (255u << 6u));
        assert(DadaHfiBuildOfeIqSettings(ofe_iq, sizeof(ofe_iq), DADA_OFE_FMT_MIPI_10,
                                         DADA_OFE_OUT_PORT_VIDEO_FULL, DADA_OFE_FMT_LINEAR_NV12) == 0);
        DadaHfiApplyOfeIqDiag(ofe_iq, DADA_ISP_OFE_FLAG_DIAG_NO_CONV21 | DADA_ISP_OFE_FLAG_DIAG_COSITED);
        memcpy(&demosaic, ofe_iq + 0x0DCu, 4u);
        memcpy(&conv21, ofe_iq + 0x074u, 4u);
        assert(demosaic == 0x00004401u && conv21 == 0u);
        DadaHfiApplyOfeIqDiag(NULL, DADA_ISP_OFE_FLAG_DIAG_NO_DEMOSAIC);
    }
    {
        DADA_IPE_CONFIG_IO *rcfg = (DADA_IPE_CONFIG_IO *)malloc(sizeof(*rcfg));
        assert(rcfg != NULL);
        assert(DadaHfiBuildIpeConfigIo(rcfg, 2560u, 1920u, DADA_IPE_IMG_OUT_DISPLAY, 0u, 0xCAFEULL) == 0);
        assert(DadaHfiConfigureIpeRefImages(rcfg, 2560u, 1920u, DADA_OFE_FMT_ARGB_16_16_16_16, 0x0100u) == 0);
        assert(rcfg->cmd_data.images[DADA_IPE_IMG_OUT_REF].format == DADA_OFE_FMT_LINEAR_NV12);
        assert(rcfg->cmd_data.images[DADA_IPE_IMG_OUT_REF_DS_4].format == DADA_OFE_FMT_ARGB_16_16_16_16);
        assert(rcfg->cmd_data.images[DADA_IPE_IMG_OUT_REF_DS_16].format == 0u);
        assert(rcfg->cmd_data.images[DADA_IPE_IMG_OUT_REF_DS_64].format == 0u);
        assert(rcfg->cmd_data.images[DADA_IPE_IMG_IN_REF].format == DADA_OFE_FMT_LINEAR_NV12);
        assert(rcfg->cmd_data.images[DADA_IPE_IMG_IN_REF_DS_4].format == DADA_OFE_FMT_ARGB_16_16_16_16);
        free(rcfg);
    }

    /* 3. IPE0 CONFIG_IO, SLOUT, and FRAME_PROCESS */
    assert(sizeof(DADA_IPE_CONFIG_IO) == 0x37B8u);
    assert(sizeof(DADA_IPE_FRAME_PROCESS) == 0x10FD8u);
    assert(sizeof(DADA_IPE_SLOUT_MULTI_FRAME) == 0x3418u);
    assert(sizeof(DADA_IPE_SLOUT_STRIPE) == 0x0958u);

    DADA_IPE_CONFIG_IO *icfg = (DADA_IPE_CONFIG_IO *)malloc(sizeof(*icfg));
    assert(icfg != NULL);
    assert(DadaHfiBuildIpeConfigIo(icfg, 2560u, 1920u, DADA_IPE_IMG_OUT_DISPLAY, 1u, 0x1234ULL) == 0);
    assert(icfg->cmd_data.images[DADA_IPE_IMG_IN_FULL].format == DADA_OFE_FMT_LINEAR_NV12);
    assert(icfg->cmd_data.images[DADA_IPE_IMG_IN_FULL].width == 2560u);
    assert(icfg->cmd_data.images[DADA_IPE_IMG_IN_FULL].height == 1920u);
    assert(icfg->cmd_data.images[DADA_IPE_IMG_IN_FULL].buf_layout[0].stride == 2560u);
    assert(icfg->cmd_data.images[DADA_IPE_IMG_IN_FULL].buf_layout[1].slice_height == 960u);
    assert(icfg->cmd_data.images[DADA_IPE_IMG_OUT_DISPLAY].format == DADA_OFE_FMT_LINEAR_NV12);
    assert(icfg->cmd_data.max_batch_size == 1u);
    assert(icfg->cmd_data.mux_mode == 0u);
    assert(icfg->cmd_data.topology_type == DADA_IPE_TOPOLOGY_DEFAULT);
    assert(DADA_IPE_TOPOLOGY_NPS_ONLY == 5u);
    assert(icfg->user_arg == 0x1234ULL);
    free(icfg);

    uint8_t *ipe_slout = (uint8_t *)malloc(DADA_IPE_SHMEM_SLOUT_BYTES);
    assert(ipe_slout != NULL);
    /* Reject 16-bit truncation overflow (> 0x10000) */
    assert(DadaHfiBuildIpeSlout(ipe_slout, DADA_IPE_SHMEM_SLOUT_BYTES,
                                0x10002u, 1920u, DADA_IPE_STRIPE_PORT_DISP_OUT) == -2);
    assert(DadaHfiBuildIpeSlout(ipe_slout, DADA_IPE_SHMEM_SLOUT_BYTES,
                                2560u, 0x10002u, DADA_IPE_STRIPE_PORT_DISP_OUT) == -2);
    assert(DadaHfiBuildIpeSlout(ipe_slout, DADA_IPE_SHMEM_SLOUT_BYTES,
                                2560u, 1920u, DADA_IPE_STRIPE_PORT_VIDEO_OUT) == 0);
    {
        const DADA_IPE_SLOUT_MULTI_FRAME *mfv = (const DADA_IPE_SLOUT_MULTI_FRAME *)ipe_slout;
        assert(mfv->formats[DADA_IPE_SLOUT_FMT_IDX_VIDEO] == (int16_t)DADA_OFE_FMT_LINEAR_NV12);
    }
    assert(DadaHfiBuildIpeSlout(ipe_slout, DADA_IPE_SHMEM_SLOUT_BYTES,
                                2560u, 1920u, DADA_IPE_STRIPE_PORT_DISP_OUT) == 0);
    const DADA_IPE_SLOUT_MULTI_FRAME *mf = (const DADA_IPE_SLOUT_MULTI_FRAME *)ipe_slout;
    const DADA_IPE_SLOUT_STRIPE *st0 = (const DADA_IPE_SLOUT_STRIPE *)(ipe_slout + sizeof(DADA_IPE_SLOUT_MULTI_FRAME));
    const uint8_t *p0_ptr = (const uint8_t *)&mf->frame.passes[0];
    assert(mf->formats[DADA_IPE_SLOUT_FMT_IDX_DISPLAY] == (int16_t)DADA_OFE_FMT_LINEAR_NV12);
    assert(mf->num_stripes_used == 8u); /* ceil(2560 / 336) = 8 stripes of 320 px */
    assert(mf->frame.num_passes_used == 1u);
    assert(mf->frame.passes[0].line_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][1] == 1919u);
    assert(mf->frame.passes[0].line_range[DADA_IPE_STRIPE_PORT_DISP_OUT][1] == 1919u);
    assert(mf->frame.passes[0].num_stripes == 8u);
    assert(mf->frame.passes[0].formats_array_offset == 0x42u);
    assert(mf->frame.passes[0].stripes_array_offset == 0x33D4u);
    assert((p0_ptr - mf->frame.passes[0].formats_array_offset) == (const uint8_t *)&mf->formats[0]);
    assert((p0_ptr + mf->frame.passes[0].stripes_array_offset) == (const uint8_t *)st0);
    assert(st0[0].pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][0] == 0u);
    assert(st0[0].pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][1] == 323u); /* 319 + 4px ChromaUp right overlap */
    assert(st0[0].pixel_range[DADA_IPE_STRIPE_PORT_DISP_OUT][1] == 319u);
    assert(st0[7].pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][0] == 2236u); /* 2240 - 4px ChromaUp left overlap */
    assert(st0[7].pixel_range[DADA_IPE_STRIPE_PORT_DISP_OUT][1] == 2559u);
    free(ipe_slout);

    DADA_IPE_FRAME_PROCESS *ifp = (DADA_IPE_FRAME_PROCESS *)malloc(sizeof(*ifp));
    assert(ifp != NULL);
    /* Reject zero slout_iova / iq_iova / cdm_buf_iova */
    assert(DadaHfiBuildIpeFrameProcess(ifp, 9u,
                                       0x82000000u, 0x824B0000u,
                                       DADA_IPE_IMG_OUT_DISPLAY, 0x83000000u, 0x834B0000u,
                                       0u, 0x90180000u,
                                       0x84000000u, DADA_ISP_CDM_BUF_BYTES, 0xABCDULL) == -1);
    assert(DadaHfiBuildIpeFrameProcess(ifp, 9u,
                                       0x82000000u, 0x824B0000u,
                                       DADA_IPE_IMG_OUT_DISPLAY, 0x83000000u, 0x834B0000u,
                                       0x90170000u, 0u,
                                       0x84000000u, DADA_ISP_CDM_BUF_BYTES, 0xABCDULL) == -1);
    assert(DadaHfiBuildIpeFrameProcess(ifp, 9u,
                                       0x82000080u, 0x824B0000u,
                                       DADA_IPE_IMG_OUT_DISPLAY, 0x83000000u, 0x834B0000u,
                                       0x90170000u, 0x90180000u,
                                       0x84000000u, DADA_ISP_CDM_BUF_BYTES, 0xABCDULL) == -1);
    assert(DadaHfiBuildIpeFrameProcess(ifp, 9u,
                                       0x82000000u, 0x824B0000u,
                                       DADA_IPE_IMG_OUT_DISPLAY, 0x83000000u, 0x834B0000u,
                                       0x90170000u, 0x90180000u,
                                       0x84000000u, DADA_ISP_CDM_BUF_BYTES, 0xABCDULL) == 0);
    assert(ifp->cmd_data.striping_lib_out_addr == 0x90170000u);
    assert(ifp->cmd_data.iq_settings_addr == 0x90180000u);
    assert(ifp->cmd_data.cdm_buf_addr == 0x84000000u);
    assert(ifp->cmd_data.cdm_buf_size == DADA_ISP_CDM_BUF_BYTES);
    assert(ifp->cmd_data.num_framesets == 1u);
    /* Titan980 (SM8750) addressExtnEnabled == 1: all IPE FrameBufferPtr fields are PA >> 8 */
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_FULL].buf_ptr[0] == (0x82000000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_FULL].buf_ptr[1] == (0x824B0000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_DISPLAY].buf_ptr[0] == (0x83000000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_DISPLAY].buf_ptr[1] == (0x834B0000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    /* Verify IPE_INPUT_OUTPUT_SCRATCHBUFFER (buffers[16] at cmd_data+0x2FC) default & setter (PA >> 8) */
    assert(DADA_IPE_IMG_SCRATCH == 16u);
    assert(offsetof(DADA_IPE_FRAME_PROCESS_DATA, frame_sets) +
           16u * sizeof(DADA_OFE_FRAME_BUF) == 0x2FCu);
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_SCRATCH].buf_ptr[0] ==
           ((0x84000000u + DADA_ISP_CDM_BUF_BYTES - 0x10000u) >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(DadaHfiSetIpeScratchBuffer(ifp, 0u) == -1);
    assert(DadaHfiSetIpeScratchBuffer(ifp, 0x88000040u) == -1);
    assert(DadaHfiSetIpeScratchBuffer(ifp, 0x88000000u) == 0);
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_SCRATCH].buf_ptr[0] == (0x88000000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(ifp->cmd_data.domain_id == 0u);
    assert(ifp->user_arg == 0xABCDULL);

    /* M2.1: verify TOPOLOGY_TYPE_NO_NPS_LTM (3) & IPE OUT_REF + DS4/DS16/DS64 buffers[10..13] */
    assert(DADA_IPE_TOPOLOGY_NO_NPS_LTM == 3u);
    assert(DADA_IPE_IMG_OUT_REF == 10u && DADA_IPE_IMG_OUT_REF_DS_4 == 11u &&
           DADA_IPE_IMG_OUT_REF_DS_16 == 12u && DADA_IPE_IMG_OUT_REF_DS_64 == 13u);
    assert(DadaHfiSetIpeRefBuffers(ifp, 0u, 0x85100000u, 0x85200000u, 0x85300000u,
                                   0x85400000u, 0x85500000u, 0x85600000u, 0x85700000u) == -2);
    assert(DadaHfiSetIpeRefBuffers(ifp, 0x85000040u, 0x85100000u, 0x85200000u, 0x85300000u,
                                   0x85400000u, 0x85500000u, 0x85600000u, 0x85700000u) == -3);
    assert(DadaHfiSetIpeRefBuffers(ifp, 0x85000000u, 0x85100000u, 0x85200000u, 0x85300000u,
                                   0x85400000u, 0x85500000u, 0x85600000u, 0x85700000u) == 0);
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_REF].buf_ptr[0] == (0x85000000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_REF].buf_ptr[1] == (0x85100000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_REF_DS_4].buf_ptr[0] == (0x85200000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_REF_DS_4].buf_ptr[1] == (0x85300000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_REF_DS_16].buf_ptr[0] == (0x85400000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_REF_DS_16].buf_ptr[1] == (0x85500000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_REF_DS_64].buf_ptr[0] == (0x85600000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_REF_DS_64].buf_ptr[1] == (0x85700000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(DadaHfiSetIpeRefDs64Buffer(ifp, 0x85800040u) == -1);
    assert(DadaHfiSetIpeRefDs64Buffer(ifp, 0x85800000u) == 0);
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_REF_DS_64].buf_ptr[0] == (0x85800000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    /* M2.5: verify IN_DS (images[1..3]) and IN_REF (images[4..7]) helpers (256B-aligned PA >> 8) */
    assert(DadaHfiSetIpeInDsBuffers(ifp, 0u, 0u, 0x86100000u, 0u, 0x86200000u, 0u) == -2);
    assert(DadaHfiSetIpeInDsBuffers(ifp, 0x86000040u, 0u, 0x86100000u, 0u, 0x86200000u, 0u) == -3);
    assert(DadaHfiSetIpeInDsBuffers(ifp, 0x86000100u, 0u, 0x86100000u, 0u, 0x86200000u, 0u) == 0);
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_DS_4].buf_ptr[0] == (0x86000100u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_DS_16].buf_ptr[0] == (0x86100000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_DS_64].buf_ptr[0] == (0x86200000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(DadaHfiSetIpeInRefBuffers(ifp, 0x86300000u, 0x86340000u,
                                     0x86400000u, 0u, 0x86500000u, 0u, 0x86600000u, 0u) == 0);
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_REF].buf_ptr[0] == (0x86300000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_REF].buf_ptr[1] == (0x86340000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_REF_DS_64].buf_ptr[0] == (0x86600000u >> DADA_HFI_ADDR_EXTN_SHIFT));
    free(ifp);
}

static void test_m2_m3_m4_abi(void) {
    assert(DADA_ISP_ABI_VERSION == 3u);

    /* Exact abi.h CTL_CODE invariants (0x960..0x96F) */
    static const struct {
        uint32_t ioctl_code;
        uint32_t expected_hex;
    } k_ioctls[] = {
        { DADA_ISP_SNAPSHOT_IOCTL,      0x00226580u },
        { DADA_ISP_BOOT_ICP_IOCTL,      0x0022E584u },
        { DADA_ISP_HFI_PING_IOCTL,      0x0022E588u },
        { DADA_ISP_SHUTDOWN_ICP_IOCTL,  0x0022E58Cu },
        { DADA_ISP_PROBE_SENSOR_IOCTL,  0x0022E590u },
        { DADA_ISP_CREATE_HANDLE_IOCTL, 0x0022E594u },
        { DADA_ISP_CAPTURE_RAW_IOCTL,   0x0022E598u },
        { DADA_ISP_OFE_CONFIG_IOCTL,    0x0022E59Cu },
        { DADA_ISP_OFE_FRAME_IOCTL,     0x0022E5A0u },
        { DADA_ISP_IPE_FRAME_IOCTL,     0x0022E5A4u },
        { DADA_ISP_ACTUATOR_IOCTL,      0x0022E5A8u },
        { DADA_ISP_FLASH_IOCTL,         0x0022E5ACu },
        { DADA_ISP_STREAM_OPEN_IOCTL,   0x0022E5B0u },
        { DADA_ISP_STREAM_FRAME_IOCTL,  0x0022E5B6u },
        { DADA_ISP_STREAM_CLOSE_IOCTL,  0x0022E5B8u },
        { DADA_ISP_3A_CTRL_IOCTL,       0x0022E5BCu },
    };
    for (size_t i = 0; i < sizeof(k_ioctls) / sizeof(k_ioctls[0]); i++) {
        assert(k_ioctls[i].ioctl_code == k_ioctls[i].expected_hex);
        for (size_t j = i + 1; j < sizeof(k_ioctls) / sizeof(k_ioctls[0]); j++) {
            assert(k_ioctls[i].ioctl_code != k_ioctls[j].ioctl_code);
        }
    }

    assert((DADA_ISP_PROBE_SENSOR_IOCTL & 3u) == METHOD_BUFFERED);
    assert((DADA_ISP_STREAM_OPEN_IOCTL & 3u) == METHOD_BUFFERED);
    assert((DADA_ISP_STREAM_FRAME_IOCTL & 3u) == METHOD_OUT_DIRECT);
    assert((DADA_ISP_STREAM_CLOSE_IOCTL & 3u) == METHOD_BUFFERED);
    assert((DADA_ISP_ACTUATOR_IOCTL & 3u) == METHOD_BUFFERED);
    assert((DADA_ISP_FLASH_IOCTL & 3u) == METHOD_BUFFERED);
    assert((DADA_ISP_3A_CTRL_IOCTL & 3u) == METHOD_BUFFERED);

    /* Struct size invariants for abi.h request/reply structs */
    assert(sizeof(DADA_ISP_CORE_REQ) == 16u);
    assert(sizeof(DADA_ISP_CORE_STATE) == 600u);
    assert(sizeof(DADA_ISP_SNAPSHOT) == 1264u);
    assert(sizeof(DADA_ISP_BOOT_REPLY) == 1216u);
    assert(sizeof(DADA_ISP_PING_REQ) == 24u);
    assert(sizeof(DADA_ISP_PING_REPLY) == 56u);
    assert(sizeof(DADA_ISP_SENSOR_REQ) == 16u);
    assert(sizeof(DADA_ISP_SENSOR_REPLY) == 48u);
    assert(sizeof(DADA_ISP_HANDLE_REQ) == 40u);
    assert(sizeof(DADA_ISP_HANDLE_REPLY) == 64u);
    assert(sizeof(DADA_ISP_CAPTURE_REQ) == 24u);
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_TELE3X, 4096u, 3072u, 30u), "s5kjn5_4096x3072_30fps.bin") == 0);
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_TELE3X, 8192u, 6144u, 15u), "s5kjn5_8192x6144_15fps.bin") == 0);
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_TELE3X, 4096u, 2560u, 60u), "s5kjn5_4096x2560_60fps.bin") == 0);
    assert(sizeof(DADA_ISP_CAPTURE_REPLY) == 168u);
    assert(sizeof(DADA_ISP_OFE_CONFIG_REQ) == 40u);
    assert(sizeof(DADA_ISP_OFE_CONFIG_REPLY) == 584u);
    assert(sizeof(DADA_ISP_OFE_FRAME_REQ) == 32u);
    assert(sizeof(DADA_ISP_OFE_FRAME_REPLY) == 600u);
    assert(sizeof(DADA_ISP_IPE_FRAME_REQ) == 32u);
    assert(sizeof(DADA_ISP_IPE_FRAME_REPLY) == 608u);
    assert(sizeof(DADA_ISP_ACTUATOR_REQ) == 24u);
    assert(sizeof(DADA_ISP_ACTUATOR_REPLY) == 88u);
    assert(sizeof(DADA_ISP_FLASH_REQ) == 24u);
    assert(sizeof(DADA_ISP_FLASH_REPLY) == 76u);
    assert(sizeof(DADA_ISP_STREAM_OPEN_REQ) == 40u);
    assert(sizeof(DADA_ISP_STREAM_OPEN_REPLY) == 72u);
    assert(sizeof(DADA_ISP_STREAM_FRAME_REQ) == 24u);
    assert(sizeof(DADA_ISP_STREAM_FRAME_REPLY) == 120u);
    assert(sizeof(DADA_ISP_STREAM_CLOSE_REQ) == 16u);
    assert(sizeof(DADA_ISP_STREAM_CLOSE_REPLY) == 24u);
    assert(sizeof(DADA_ISP_3A_REQ) == 56u);
    assert(sizeof(DADA_ISP_3A_REPLY) == 88u);

    /* M0 stream flag invariants: existing 0x01..0x20 preserved + STILL/FLASH_SYNC/GRAY_L8 */
    static const uint32_t k_stream_flags[] = {
        DADA_ISP_STREAM_FLAG_RAW_ONLY,
        DADA_ISP_STREAM_FLAG_USE_IPE,
        DADA_ISP_STREAM_FLAG_DISABLE_3A,
        DADA_ISP_STREAM_FLAG_ENABLE_OIS,
        DADA_ISP_STREAM_FLAG_SYNTHETIC,
        DADA_ISP_STREAM_FLAG_USE_OFE,
        DADA_ISP_STREAM_FLAG_STILL,
        DADA_ISP_STREAM_FLAG_FLASH_SYNC,
        DADA_ISP_STREAM_FLAG_GRAY_L8,
    };
    assert(DADA_ISP_STREAM_FLAG_RAW_ONLY == 0x00000001u);
    assert(DADA_ISP_STREAM_FLAG_USE_IPE == 0x00000002u);
    assert(DADA_ISP_STREAM_FLAG_DISABLE_3A == 0x00000004u);
    assert(DADA_ISP_STREAM_FLAG_ENABLE_OIS == 0x00000008u);
    assert(DADA_ISP_STREAM_FLAG_SYNTHETIC == 0x00000010u);
    assert(DADA_ISP_STREAM_FLAG_USE_OFE == 0x00000020u);
    assert(DADA_ISP_STREAM_FLAG_STILL == 0x00000040u);
    assert(DADA_ISP_STREAM_FLAG_FLASH_SYNC == 0x00000080u);
    assert(DADA_ISP_STREAM_FLAG_GRAY_L8 == 0x00000100u);
    uint32_t flags_union = 0u;
    for (size_t i = 0; i < sizeof(k_stream_flags) / sizeof(k_stream_flags[0]); i++) {
        assert(k_stream_flags[i] == (1u << i));
        assert((flags_union & k_stream_flags[i]) == 0u);
        flags_union |= k_stream_flags[i];
    }
    assert(flags_union == 0x01FFu);

    assert(DADA_ISP_3A_FLAG_SET_AE == 0x0001u);
    assert(DADA_ISP_3A_FLAG_SET_AWB == 0x0002u);
    assert(DADA_ISP_3A_FLAG_SET_AF == 0x0004u);
    assert(DADA_ISP_IPE_FLAG_OPMODE_RT == 0x10000000u);
    assert((DADA_ISP_IPE_FLAG_OPMODE_RT & (DADA_ISP_IPE_FLAG_SYNTHETIC | DADA_ISP_IPE_FLAG_PA8_CROSS | DADA_ISP_IPE_FLAG_CFG_ONLY)) == 0u);
    /* CAPTURE_REQ.Flags mode_hint [7:4] must not collide with rx_only[0], dt[13:8], vc[20:16], lens[27:24] */
    assert((0x000000F0u & (0x00000001u | 0x00003F00u | 0x001F0000u | 0x0F000000u)) == 0u);
    assert(sizeof(DADA_ISP_STREAM_FRAME_REPLY) >= 120u);
    assert((DADA_ISP_STREAM_FLAG_USE_OFE | DADA_ISP_STREAM_FLAG_USE_IPE) == 0x00000022u);

    /* Consolidated DADA_ISP_FRAME_HW_* telemetry flags in abi.h */
    static const uint32_t k_hw_flags[] = {
        DADA_ISP_FRAME_HW_USE_OFE,
        DADA_ISP_FRAME_HW_USE_IPE,
        DADA_ISP_FRAME_HW_OFE_EXECUTED,
        DADA_ISP_FRAME_HW_IPE_EXECUTED,
        DADA_ISP_FRAME_HW_FLASH_SYNCED,
        DADA_ISP_FRAME_HW_OIS_ACTIVE,
        DADA_ISP_FRAME_HW_BLOB_FALLBACK,
        DADA_ISP_FRAME_HW_AWB_APPLIED,
    };
    uint32_t hw_union = 0u;
    for (size_t i = 0; i < sizeof(k_hw_flags) / sizeof(k_hw_flags[0]); i++) {
        assert(k_hw_flags[i] == (1u << i));
        assert((hw_union & k_hw_flags[i]) == 0u);
        hw_union |= k_hw_flags[i];
    }
    assert(hw_union == 0xFFu);
    assert(DADA_ISP_FRAME_HW_COUNT_SHIFT == 16u);
    assert(offsetof(DADA_ISP_STREAM_OPEN_REPLY, NativeWidth) == 32u);
    assert(offsetof(DADA_ISP_STREAM_OPEN_REPLY, NativeHeight) == 36u);
    assert(offsetof(DADA_ISP_STREAM_OPEN_REPLY, OutputWidth) == 40u);
    assert(offsetof(DADA_ISP_STREAM_OPEN_REPLY, OutputHeight) == 44u);
    assert(offsetof(DADA_ISP_STREAM_FRAME_REPLY, Reserved) == 96u);
    assert(offsetof(DADA_ISP_STREAM_FRAME_REPLY, Sharpness) == 104u);
    assert(offsetof(DADA_ISP_3A_REPLY, GainRQ8) == 36u);
    assert(offsetof(DADA_ISP_3A_REPLY, AfBestDac) == 56u);
    assert(offsetof(DADA_ISP_3A_REPLY, MeanLumaQ8) == 76u);
    assert(offsetof(DADA_ISP_3A_REPLY, Sharpness) == 80u);

    /* M2 collector.c icaUpscaled / strictNativePassed classification invariants across 4 lenses */
    static const struct {
        uint32_t native_w, native_h, out_w, out_h;
        uint32_t is_fallback;
        uint32_t exp_ica_upscaled, exp_strict_native;
    } k_native_cases[] = {
        { 7680u, 4320u, 7680u, 4320u, 0u, 0u, 1u }, /* Wide 8K30 native */
        { 4096u, 2304u, 3840u, 2160u, 0u, 0u, 1u }, /* Wide 4K60 downscaled */
        { 4096u, 2560u, 3840u, 2160u, 0u, 0u, 1u }, /* Tele 4K60 cropped/downscaled */
        { 4080u, 3072u, 3840u, 2160u, 0u, 0u, 1u }, /* Ultra 4K30 from 4080x3072 */
        { 3456u, 2160u, 3456u, 2160u, 0u, 0u, 1u }, /* Ultra 3456x2160@60 native */
        { 3456u, 2160u, 3840u, 2160u, 0u, 1u, 0u }, /* Ultra 4K60 IPE0 ICA 1.111x upscale */
        { 3264u, 1836u, 3264u, 1836u, 0u, 0u, 1u }, /* Front 3264x1836@60 native */
        { 3264u, 1836u, 3840u, 2160u, 0u, 1u, 0u }, /* Front 4K60 IPE0 ICA 1.176x upscale */
        { 4096u, 2304u, 3840u, 2160u, 1u, 0u, 0u }, /* Fallback stream fails strict-native */
    };
    for (size_t i = 0; i < sizeof(k_native_cases) / sizeof(k_native_cases[0]); i++) {
        uint32_t ica_up = (k_native_cases[i].out_w > k_native_cases[i].native_w ||
                           k_native_cases[i].out_h > k_native_cases[i].native_h) ? 1u : 0u;
        uint32_t strict_ok = (k_native_cases[i].is_fallback == 0u &&
                              k_native_cases[i].native_w >= k_native_cases[i].out_w &&
                              k_native_cases[i].native_h >= k_native_cases[i].out_h) ? 1u : 0u;
        assert(ica_up == k_native_cases[i].exp_ica_upscaled);
        assert(strict_ok == k_native_cases[i].exp_strict_native);
    }
}

#ifdef DADA_ISP_TEST_EXTENDED
static void test_extended_sensor_desc(void) {
    assert(DadaSensorValidateAllDescs() == 0);

    const DADA_LENS_DESC *wide  = DadaSensorGetLensDesc(DADA_ISP_SENSOR_WIDE_OVX9100);
    const DADA_LENS_DESC *tele  = DadaSensorGetLensDesc(DADA_ISP_SENSOR_TELE_S5KJN5);
    const DADA_LENS_DESC *ultra = DadaSensorGetLensDesc(DADA_ISP_SENSOR_ULTRA_S5KJN1);
    const DADA_LENS_DESC *front = DadaSensorGetLensDesc(DADA_ISP_SENSOR_FRONT_OV32B40);
    assert(wide && tele && ultra && front);
    assert(DadaSensorGetLensDesc(4u) == NULL);

    assert(strcmp(wide->sensor_model, "OVX9100") == 0);
    assert(wide->ctrl_mmio_phys == 0x0AC7B000ULL && wide->panel == DADA_LENS_PANEL_BACK && wide->sensor_orientation_deg == 90u);
    assert(wide->exp_reg == 0x0202u && wide->gain_reg == 0x0204u);
    assert(strcmp(tele->sensor_model, "S5KJN5") == 0);
    assert(tele->ctrl_mmio_phys == 0x0AC7C000ULL && tele->ois_type == DADA_OIS_APPS_BU24619);
    assert(tele->exp_reg == 0x0226u && tele->gain_reg == 0x0206u);
    assert(strcmp(ultra->sensor_model, "S5KJN1") == 0);
    assert(ultra->ctrl_mmio_phys == 0x00880000ULL && ultra->panel == DADA_LENS_PANEL_BACK);
    assert(ultra->exp_reg == 0x0202u && ultra->gain_reg == 0x0204u);
    assert(strcmp(front->sensor_model, "OV32B40") == 0);
    assert(front->ctrl_mmio_phys == 0x00884000ULL && front->panel == DADA_LENS_PANEL_FRONT && front->sensor_orientation_deg == 270u);
    assert(front->exp_reg == 0x0202u && front->gain_reg == 0x0204u);

    /* Verify DadaSensorGetRegBlobName defaults & out-of-range lens rejection */
    static const char *const k_default_blobs[DADA_LENS_COUNT] = {
        "ovx9100_mode24.bin",
        "s5kjn5_tele3x.bin",
        "s5kjn1_ultra.bin",
        "ov32b40_front.bin",
    };
    for (uint32_t i = 0u; i < DADA_LENS_COUNT; i++) {
        const DADA_LENS_DESC *d = DadaSensorGetLensDesc(i);
        assert(d != NULL);
        assert(strcmp(d->reg_blob_name, k_default_blobs[i]) == 0);
        const char *b0 = DadaSensorGetRegBlobName(i, 0u, 0u, 0u);
        const char *bd = DadaSensorGetRegBlobName(i, d->default_width, d->default_height, 30u);
        assert(b0 != NULL && strcmp(b0, k_default_blobs[i]) == 0);
        assert(bd != NULL && strcmp(bd, k_default_blobs[i]) == 0);
    }
    assert(DadaSensorGetRegBlobName(DADA_LENS_COUNT, 0u, 0u, 0u) == NULL);
    assert(DadaSensorGetRegBlobName(UINT32_MAX, 1920u, 1080u, 30u) == NULL);

    for (uint32_t i = 0u; i < 4u; i++) {
        DADA_PARSED_REG_BLOB fb = {0};
        assert(DadaSensorGetBuiltinFallback(i, &fb) == 0);
        assert(fb.mode.is_fallback == 1u);
        assert(fb.mode.width > 0u && fb.mode.height > 0u);
    }

    /* Validate 'DSR2' parser (16-bit write capable) */
    uint8_t dsr2_buf[sizeof(DADA_SENSOR_REG_V2_HDR) + 2u * sizeof(DADA_SENSOR_REG_V2_ENTRY)];
    memset(dsr2_buf, 0, sizeof(dsr2_buf));
    DADA_SENSOR_REG_V2_HDR *vh = (DADA_SENSOR_REG_V2_HDR *)dsr2_buf;
    vh->magic = DADA_SENSOR_REG_BIN_V2_MAGIC;
    vh->version = DADA_SENSOR_REG_BIN_V2_VERSION;
    vh->flags = DADA_DSR2_FLAG_16BIT_VAL;
    vh->val_width = DADA_REG_VAL_WIDTH_16;
    vh->phy_type = 0u;
    vh->lanes = 4u;
    vh->width = 4096u;
    vh->height = 3072u;
    vh->stride = 5120u;
    vh->data_rate_mbps = 1500u;
    vh->init_count = 1u;
    vh->on_count = 1u;
    DADA_SENSOR_REG_V2_ENTRY *ve = (DADA_SENSOR_REG_V2_ENTRY *)(dsr2_buf + sizeof(*vh));
    ve[0].addr = 0x6028u; ve[0].val = 0x2000u; ve[0].val_bytes = 2u; ve[0].delay_ms = 1u;
    ve[1].addr = 0x0100u; ve[1].val = 0x01u;   ve[1].val_bytes = 1u; ve[1].delay_ms = 0u;

    DADA_PARSED_REG_BLOB parsed = {0};
    assert(DadaSensorParseRegBlob(dsr2_buf, (uint32_t)sizeof(dsr2_buf), tele, &parsed) == 0);
    assert(parsed.magic == DADA_SENSOR_REG_BIN_V2_MAGIC);
    DADA_SENSOR_REG_OP op0 = {0}, op1 = {0};
    assert(DadaSensorGetRegOp(&parsed, DADA_REG_SEC_INIT, 0u, &op0) == 0);
    assert(op0.addr == 0x6028u && op0.val == 0x2000u && op0.val_bytes == 2u);
    assert(DadaSensorGetRegOp(&parsed, DADA_REG_SEC_ON, 0u, &op1) == 0);
    assert(op1.addr == 0x0100u && op1.val == 0x01u && op1.val_bytes == 1u);

    /* Out-of-range section and index */
    assert(DadaSensorGetRegOp(&parsed, (DADA_REG_SECTION)99u, 0u, &op0) == -2);
    assert(DadaSensorGetRegOp(&parsed, DADA_REG_SEC_INIT, 1u, &op0) == -3);
    assert(DadaSensorGetRegOp(NULL, DADA_REG_SEC_INIT, 0u, &op0) == -1);

    /* Negative / fuzz DSRG & DSR2 validation */
    assert(DadaSensorParseRegBlob(NULL, 40u, tele, &parsed) == -1);
    assert(DadaSensorParseRegBlob(dsr2_buf, 3u, tele, &parsed) == -1);
    assert(DadaSensorParseRegBlob(dsr2_buf, (uint32_t)(sizeof(DADA_SENSOR_REG_V2_HDR) - 1u), tele, &parsed) == -2);
    assert(DadaSensorParseRegBlob(dsr2_buf, (uint32_t)(sizeof(dsr2_buf) - 1u), tele, &parsed) == -5);
    {
        uint8_t bad_dsr2[sizeof(DADA_SENSOR_REG_V2_HDR)];
        memcpy(bad_dsr2, dsr2_buf, sizeof(bad_dsr2));
        DADA_SENSOR_REG_V2_HDR *bh = (DADA_SENSOR_REG_V2_HDR *)bad_dsr2;

        bh->magic = 0xDEADBEEFu;
        assert(DadaSensorParseRegBlob(bad_dsr2, (uint32_t)sizeof(bad_dsr2), tele, &parsed) == -13);
        bh->magic = DADA_SENSOR_REG_BIN_V2_MAGIC;

        bh->version = 2u;
        assert(DadaSensorParseRegBlob(bad_dsr2, (uint32_t)sizeof(bad_dsr2), tele, &parsed) == -6);
        bh->version = DADA_SENSOR_REG_BIN_V2_VERSION;

        bh->val_width = 3u;
        assert(DadaSensorParseRegBlob(bad_dsr2, (uint32_t)sizeof(bad_dsr2), tele, &parsed) == -7);
        bh->val_width = DADA_REG_VAL_WIDTH_16;

        bh->bayer_order = 4u;
        assert(DadaSensorParseRegBlob(bad_dsr2, (uint32_t)sizeof(bad_dsr2), tele, &parsed) == -8);
        bh->bayer_order = DADA_BAYER_GRBG;

        bh->phy_type = DADA_PHY_CPHY;
        bh->lanes = 4u; /* C-PHY max 3 trios */
        assert(DadaSensorParseRegBlob(bad_dsr2, (uint32_t)sizeof(bad_dsr2), tele, &parsed) == -10);
        bh->phy_type = DADA_PHY_DPHY;

        bh->mipi_vc = 32u;
        assert(DadaSensorParseRegBlob(bad_dsr2, (uint32_t)sizeof(bad_dsr2), tele, &parsed) == -11);
        bh->mipi_vc = 0u;

        bh->init_count = 0xFFFFu;
        bh->mode_count = 0xFFFFu;
        bh->on_count = 0xFFFFu;
        bh->off_count = 0xFFFFu; /* > DADA_SENSOR_MAX_REG_ENTRIES (65536) */
        assert(DadaSensorParseRegBlob(bad_dsr2, (uint32_t)sizeof(bad_dsr2), tele, &parsed) == -4);
    }
    {
        uint8_t dsrg_bad[sizeof(DADA_SENSOR_REG_BIN_HDR)];
        memset(dsrg_bad, 0, sizeof(dsrg_bad));
        DADA_SENSOR_REG_BIN_HDR *gh = (DADA_SENSOR_REG_BIN_HDR *)dsrg_bad;
        gh->magic = DADA_SENSOR_REG_BIN_MAGIC;
        gh->width = 2560u;
        gh->height = 1920u;
        gh->stride = 3200u;
        gh->init_count = 0xFFFFu;
        gh->mode_count = 0xFFFFu;
        assert(DadaSensorParseRegBlob(dsrg_bad, (uint32_t)sizeof(dsrg_bad), wide, &parsed) == -4);
        gh->init_count = 1u;
        gh->mode_count = 0u;
        assert(DadaSensorParseRegBlob(dsrg_bad, (uint32_t)sizeof(dsrg_bad), wide, &parsed) == -5);
        gh->stride = 3204u; /* Not 16-byte aligned */
        assert(DadaSensorParseRegBlob(dsrg_bad, (uint32_t)sizeof(dsrg_bad), wide, &parsed) == -3);
        assert(DadaSensorParseRegBlob(dsrg_bad, (uint32_t)(sizeof(dsrg_bad) - 1u), wide, &parsed) == -2);
    }

    /* CCI 16x16, Burst16, & CSIPHY / CSID helpers */
    {
        uint32_t w16[6] = {0};
        assert(DadaCciEncodeWrite16x16(0x2Du, 0x6028u, 0x2000u, w16) == 6u);
        assert(w16[0] == 6u);
        assert(w16[1] == (1u | (0x2Du << 4) | (3u << 16)));
        assert(w16[2] == (0x49u | (0x60u << 8) | (0x28u << 16) | (0x20u << 24)));
        assert(w16[3] == 0x00u);
        assert(w16[4] == 7u && w16[5] == 0x308u);
        assert(DadaCciEncodeWrite16x16(0x80u, 0x6028u, 0x2000u, w16) == 0u);
        assert(DadaCciEncodeWrite16x16(0x2Du, 0x6028u, 0x2000u, NULL) == 0u);

        /* M2: DadaCciEncodeWriteBurst16 for 1..4 words & invalid inputs */
        static const uint16_t burst_vals[4] = { 0x535Au, 0x0100u, 0x1606u, 0x5A00u };
        static const uint32_t exp_word_counts[4] = { 6u, 6u, 7u, 7u };
        for (uint32_t cnt = 1u; cnt <= 4u; cnt++) {
            uint32_t bw[7] = {0};
            uint32_t wc = DadaCciEncodeWriteBurst16(0x2Du, 0x0000u, burst_vals, cnt, bw);
            assert(wc == exp_word_counts[cnt - 1u]);
            assert(bw[0] == 6u);
            assert(bw[1] == (1u | (0x2Du << 4) | (3u << 16)));
            const uint32_t i2c_bytes = 2u + 2u * cnt;
            assert((bw[2] & 0xFFu) == (0x09u | (i2c_bytes << 4)));
            assert(((bw[2] >> 8) & 0xFFu) == 0x00u);
            assert(((bw[2] >> 16) & 0xFFu) == 0x00u);
            assert(((bw[2] >> 24) & 0xFFu) == (uint32_t)(burst_vals[0] >> 8));
            assert(bw[wc - 2u] == 7u && bw[wc - 1u] == 0x308u);
        }
        uint32_t bad_bw[7] = {0};
        assert(DadaCciEncodeWriteBurst16(0x2Du, 0x0000u, burst_vals, 0u, bad_bw) == 0u);
        assert(DadaCciEncodeWriteBurst16(0x2Du, 0x0000u, burst_vals, 5u, bad_bw) == 0u);
        assert(DadaCciEncodeWriteBurst16(0x80u, 0x0000u, burst_vals, 2u, bad_bw) == 0u);
        assert(DadaCciEncodeWriteBurst16(0x2Du, 0x0000u, NULL, 2u, bad_bw) == 0u);
        assert(DadaCciEncodeWriteBurst16(0x2Du, 0x0000u, burst_vals, 2u, NULL) == 0u);

        /* M2: Tele 3x S5KJN5 stock power-up rail order & avdd GPIO insert index */
        assert(tele->rail_count == 4u);
        assert(strcmp(tele->rails[0].name, "bobb2") == 0);
        assert(strcmp(tele->rails[1].name, "ldob10") == 0);
        assert(strcmp(tele->rails[2].name, "ldom7") == 0);
        assert(strcmp(tele->rails[3].name, "ldob11") == 0);
        assert(tele->has_avdd_gpio == 1u && tele->avdd_gpio == 129u && tele->avdd_rail_insert_idx == 3u);

        /* M4: DadaSensorGetRegBlobName mode matrix across all 4 lenses */
        static const struct {
            uint32_t lens;
            uint32_t w;
            uint32_t h;
            uint32_t fps;
            const char *expected;
        } k_blob_cases[] = {
            { DADA_LENS_WIDE,   2560u, 1920u, 30u, "ovx9100_mode24.bin" },
            { DADA_LENS_WIDE,   4096u, 2304u, 30u, "ovx9100_4096x2304_30fps.bin" },
            { DADA_LENS_WIDE,   4096u, 2304u, 60u, "ovx9100_4096x2304_60fps.bin" },
            { DADA_LENS_WIDE,   4096u, 2560u, 60u, "ovx9100_4096x2560_60fps.bin" },
            { DADA_LENS_WIDE,   8192u, 6144u, 30u, "ovx9100_8192x6144_30fps.bin" },
            { DADA_LENS_WIDE,   8192u, 6144u, 12u, "ovx9100_8192x6144_12fps.bin" },
            { DADA_LENS_TELE3X, 4096u, 3072u, 30u, "s5kjn5_4096x3072_30fps.bin" },
            { DADA_LENS_TELE3X, 1920u, 1080u, 30u, "s5kjn5_tele3x.bin" },
            { DADA_LENS_TELE3X, 3840u, 2160u, 30u, "s5kjn5_tele3x.bin" },
            { DADA_LENS_TELE3X, 4096u, 2560u, 60u, "s5kjn5_4096x2560_60fps.bin" },
            { DADA_LENS_TELE3X, 8192u, 6144u, 15u, "s5kjn5_8192x6144_15fps.bin" },
            { DADA_LENS_ULTRA,  2560u, 1920u, 30u, "s5kjn1_ultra.bin" },
            { DADA_LENS_ULTRA,  4080u, 3072u, 30u, "s5kjn1_ultra.bin" },
            { DADA_LENS_ULTRA,  3840u, 2160u, 30u, "s5kjn1_ultra.bin" },
            { DADA_LENS_ULTRA,  3456u, 2160u, 30u, "s5kjn1_3456x2160_60fps.bin" },
            { DADA_LENS_ULTRA,  3456u, 2160u, 60u, "s5kjn1_3456x2160_60fps.bin" },
            { DADA_LENS_ULTRA,  3840u, 2160u, 60u, "s5kjn1_3456x2160_60fps.bin" },
            { DADA_LENS_ULTRA,  8160u, 6144u, 10u, "s5kjn1_8160x6144_10fps.bin" },
            { DADA_LENS_FRONT,  3264u, 2448u, 30u, "ov32b40_front.bin" },
            { DADA_LENS_FRONT,  3264u, 1836u, 60u, "ov32b40_3264x1836_60fps.bin" },
            { DADA_LENS_FRONT,  6528u, 4896u, 15u, "ov32b40_6528x4896_15fps.bin" },
            { DADA_LENS_FRONT,  1632u, 1224u, 10u, "ov32b40_1632x1224_10fps.bin" },
        };
        for (size_t i = 0; i < sizeof(k_blob_cases) / sizeof(k_blob_cases[0]); i++) {
            const char *got = DadaSensorGetRegBlobName(k_blob_cases[i].lens, k_blob_cases[i].w,
                                                      k_blob_cases[i].h, k_blob_cases[i].fps);
            assert(got != NULL && strcmp(got, k_blob_cases[i].expected) == 0);
        }

        assert(DadaSensorDphyLaneEnableMask(0u) == 0u);
        assert(DadaSensorDphyLaneEnableMask(4u) == ((1u << 7) | (1u << 0) | (1u << 2) | (1u << 4) | (1u << 6)));
        assert(DadaSensorDphyLaneEnableMask(5u) == 0u);

        assert(DadaSensorBuildCsidRxCfg0(&wide->csiphy) == ((1u << 24) | (4u << 20) | (0x0210u << 4) | 2u));
        assert(DadaSensorBuildCsidRxCfg1(&wide->csiphy) == 0x00000141u);
        assert(DadaSensorBuildCsidRxCfg0(&tele->csiphy) == ((2u << 20) | (0x3210u << 4) | 3u));
        assert(DadaSensorBuildCsidRxCfg1(&tele->csiphy) == 0x00000041u);
        assert(DadaSensorBuildCsidCaptureCtrl(&wide->csiphy, 0u, 0x2Bu) != 0u);
        assert(DadaSensorBuildCsidCaptureCtrl(&tele->csiphy, 0u, 0x2Bu) != 0u);
        assert(DadaSensorBuildCsidRdiCfg0(0u, 0x2Au) != DadaSensorBuildCsidRdiCfg0(0u, 0x2Bu));
        assert(DadaSensorBuildCsidRdiCfg0(0u, 0x2Cu) != DadaSensorBuildCsidRdiCfg0(0u, 0x2Bu));
    }
}

static void test_extended_aaa_ctrl(void) {
    /* 1. ASan OOB regression test: exact 5*4 Y + 5*2 UV heap buffers must fail validation cleanly */
    {
        uint8_t *y_odd = (uint8_t *)malloc(5u * 4u);
        uint8_t *uv_odd = (uint8_t *)malloc(5u * 2u);
        assert(y_odd != NULL && uv_odd != NULL);
        memset(y_odd, 128, 5u * 4u);
        memset(uv_odd, 128, 5u * 2u);
        DADA_3A_STATS bad_st = {0};
        assert(Dada3aAnalyzeNv12(y_odd, 5u, uv_odd, 5u, 5u, 4u, 240u, &bad_st) == -1);
        assert(Dada3aAnalyzeNv12(y_odd, 5u, uv_odd, 5u, 4u, 5u, 240u, &bad_st) == -1);
        assert(Dada3aAnalyzeNv12(y_odd, 3u, uv_odd, 4u, 4u, 4u, 240u, &bad_st) == -2);
        assert(Dada3aAnalyzeNv12(y_odd, 4u, uv_odd, 3u, 4u, 4u, 240u, &bad_st) == -3);
        assert(Dada3aAnalyzeNv12(y_odd, 4u, uv_odd, 4u, 2u, 4u, 240u, &bad_st) == -1);
        free(y_odd);
        free(uv_odd);
    }

    /* 2. Arithmetic overflow regression test: golden_rg_q8=0x01000001u, rg_ratio_q8=1u must clamp to 1024 (not wrap to 256) */
    {
        DADA_3A_CONTEXT ovf_ctx = {0};
        DADA_3A_EEPROM_CAL ovf_cal = {0};
        ovf_cal.valid = 1u;
        ovf_cal.golden_rg_q8 = 0x01000001u;
        ovf_cal.rg_ratio_q8 = 1u;
        ovf_cal.golden_bg_q8 = 0x01000001u;
        ovf_cal.bg_ratio_q8 = 1u;
        assert(Dada3aInit(&ovf_ctx, DADA_LENS_WIDE, NULL, &ovf_cal) == 0);
        assert(ovf_ctx.out.gain_r_q8 == 1024u);
        assert(ovf_ctx.out.gain_b_q8 == 1024u);

        /* Extreme opt_caps + UINT64_MAX sharpness in StepAf / EnterFineScan */
        DADA_3A_LENS_CAPS ext_caps = {0};
        assert(Dada3aGetDefaultLensCaps(DADA_LENS_WIDE, &ext_caps) == 0);
        ext_caps.vcm_dac_min = 0u;
        ext_caps.vcm_dac_max = UINT32_MAX;
        ext_caps.vcm_dac_inf = UINT32_MAX - 10u;
        ext_caps.vcm_dac_macro = UINT32_MAX;
        ext_caps.vcm_dac_step_coarse = 100u;
        ext_caps.vcm_dac_step_fine = 20u;
        assert(Dada3aInit(&ovf_ctx, DADA_LENS_WIDE, &ext_caps, NULL) == 0);

        DADA_3A_STATS max_st = {0};
        max_st.mean_luma_q8 = 118u << 8;
        max_st.roi_luma_q8 = 118u << 8;
        max_st.center_sharpness = UINT64_MAX;
        max_st.avg_r_q8 = 118u << 8;
        max_st.avg_g_q8 = 118u << 8;
        max_st.avg_b_q8 = 118u << 8;
        max_st.valid_pixels = 1000u;
        DADA_3A_OUTPUT ext_out = {0};
        for (uint32_t k = 0u; k < 5u; k++) {
            assert(Dada3aStep(&ovf_ctx, &max_st, &ext_out) == 0);
            max_st.center_sharpness = UINT64_MAX / 2ULL;
        }
        assert(ext_out.vcm_dac >= ext_caps.vcm_dac_inf);
    }

    /* 3. Real 3A convergence with AF peak inside [vcm_dac_inf=512, vcm_dac_macro=3328] at DAC 1500 */
    const uint32_t w = 64u, h = 64u;
    uint8_t *nv12 = (uint8_t *)malloc(w * h + (w * h) / 2u);
    assert(nv12 != NULL);

    DADA_3A_CONTEXT ctx = {0};
    assert(Dada3aInit(&ctx, DADA_LENS_WIDE, NULL, NULL) == 0);
    assert(ctx.caps.has_af == 1u);

    DADA_3A_OUTPUT out = {0};
    for (uint32_t step = 0u; step < 60u; step++) {
        uint64_t ev = (uint64_t)ctx.out.exp_lines * (uint64_t)ctx.out.gain_q8;
        uint32_t target_ev = (uint32_t)ctx.caps.exp_lines_default * ctx.caps.gain_q8_default;
        uint32_t y_val = (uint32_t)((ev * 118ULL) / (target_ev ? target_ev : 1u));
        if (y_val > 235u) y_val = 235u;
        uint32_t dist = (ctx.out.vcm_dac > 1500u) ? (ctx.out.vcm_dac - 1500u) : (1500u - ctx.out.vcm_dac);
        uint32_t edge = (dist < 400u) ? (80u - (dist / 6u)) : 8u;
        for (uint32_t yy = 0u; yy < h; yy++) {
            for (uint32_t xx = 0u; xx < w; xx++) {
                uint32_t v = y_val;
                if (yy >= 16u && yy < 48u && xx >= 16u && xx < 48u && ((xx ^ yy) & 4u)) {
                    v = (v + edge <= 250u) ? (v + edge) : 250u;
                }
                nv12[yy * w + xx] = (uint8_t)v;
            }
        }
        memset(nv12 + w * h, 0x80, (w * h) / 2u);

        DADA_3A_STATS st = {0};
        assert(Dada3aAnalyzeNv12(nv12, w, nv12 + w * h, w, w, h, 240u, &st) == 0);
        assert(Dada3aStep(&ctx, &st, &out) == 0);
    }
    assert(out.ae_converged == 1u);
    assert(out.awb_converged == 1u);
    assert(out.af_state == DADA_AF_STATE_LOCKED && out.af_converged == 1u);
    assert(abs((int)out.af_best_dac - 1500) <= 128);

    /* Trigger AF restarts coarse scan */
    assert(Dada3aTriggerAf(&ctx) == 0);
    assert(ctx.out.af_state == DADA_AF_STATE_COARSE_SCAN && ctx.out.af_converged == 0u);

    /* 4. Colored-scene AWB (reddish vs bluish), EEPROM calibration, saturation guard, manual overrides, AnalyzeLuma */
    {
        DADA_3A_CONTEXT awb_ctx = {0};
        DADA_3A_EEPROM_CAL cal = { 1u, 128u, 128u, 144u, 112u, 520u, 3000u };
        assert(Dada3aInit(&awb_ctx, DADA_LENS_WIDE, NULL, &cal) == 0);
        assert(awb_ctx.caps.vcm_dac_inf == 520u && awb_ctx.caps.vcm_dac_macro == 3000u);

        /* Reddish scene: Cr(V) high = 176, Cb(U) low = 96 -> gain_b_q8 rises above gain_r_q8 */
        memset(nv12, 118, w * h);
        for (size_t i = 0; i < (w * h) / 2u; i += 2u) {
            nv12[w * h + i] = 96u;
            nv12[w * h + i + 1u] = 176u;
        }
        DADA_3A_STATS red_st = {0};
        assert(Dada3aAnalyzeNv12(nv12, w, nv12 + w * h, w, w, h, 240u, &red_st) == 0);
        assert(red_st.avg_r_q8 > red_st.avg_b_q8);
        for (uint32_t s = 0u; s < 30u; s++) {
            assert(Dada3aStep(&awb_ctx, &red_st, &out) == 0);
        }
        assert(out.gain_b_q8 > out.gain_r_q8);

        /* Saturation guard: >85% saturated holds previous WB gains unchanged */
        const uint32_t saved_r = out.gain_r_q8;
        const uint32_t saved_b = out.gain_b_q8;
        memset(nv12, 250, w * h);
        DADA_3A_STATS sat_st = {0};
        assert(Dada3aAnalyzeNv12(nv12, w, nv12 + w * h, w, w, h, 240u, &sat_st) == 0);
        assert(sat_st.saturated_pct_q8 > (85u << 8));
        assert(Dada3aStep(&awb_ctx, &sat_st, &out) == 0);
        assert(out.gain_r_q8 == saved_r && out.gain_b_q8 == saved_b && out.wb_changed == 0u);

        /* Bluish scene: Cb(U) high = 176, Cr(V) low = 96 -> gain_r_q8 rises above gain_b_q8 */
        memset(nv12, 118, w * h);
        for (size_t i = 0; i < (w * h) / 2u; i += 2u) {
            nv12[w * h + i] = 176u;
            nv12[w * h + i + 1u] = 96u;
        }
        DADA_3A_STATS blue_st = {0};
        assert(Dada3aAnalyzeNv12(nv12, w, nv12 + w * h, w, w, h, 240u, &blue_st) == 0);
        assert(blue_st.avg_b_q8 > blue_st.avg_r_q8);
        for (uint32_t s = 0u; s < 30u; s++) {
            assert(Dada3aStep(&awb_ctx, &blue_st, &out) == 0);
        }
        assert(out.gain_r_q8 > out.gain_b_q8);

        /* Manual override & Dada3aAnalyzeLuma */
        DADA_3A_MANUAL_CTRL man = {0};
        man.ae_mode = DADA_3A_MODE_MANUAL;
        man.awb_mode = DADA_3A_MODE_MANUAL;
        man.af_mode = DADA_3A_MODE_MANUAL;
        man.manual_exp_lines = 1234u;
        man.manual_gain_q8 = 512u;
        man.manual_gain_r_q8 = 300u;
        man.manual_gain_g_q8 = 256u;
        man.manual_gain_b_q8 = 400u;
        man.manual_vcm_dac = 2000u;
        assert(Dada3aSetManual(&awb_ctx, &man) == 0);
        DADA_3A_STATS luma_st = {0};
        assert(Dada3aAnalyzeLuma(nv12, w, w, h, 240u, &luma_st) == 0);
        assert(luma_st.avg_r_q8 == luma_st.avg_g_q8 && luma_st.avg_g_q8 == luma_st.avg_b_q8);
        assert(Dada3aStep(&awb_ctx, &luma_st, &out) == 0);
        assert(out.exp_lines == 1234u && out.gain_q8 == 512u);
        assert(out.gain_r_q8 == 300u && out.gain_g_q8 == 256u && out.gain_b_q8 == 400u);
        assert(out.vcm_dac == 2000u && out.af_state == DADA_AF_STATE_MANUAL);
    }

    DADA_3A_CONTEXT ultra_ctx = {0};
    assert(Dada3aInit(&ultra_ctx, DADA_LENS_ULTRA, NULL, NULL) == 0);
    assert(ultra_ctx.caps.has_af == 0u);
    assert(ultra_ctx.out.af_state == DADA_AF_STATE_FIXED_FOCUS);

    free(nv12);
}

static void test_extended_flash_caps(void) {
    uint32_t ma = 999u, ms = 999u;

    /* Invalid channel or mode */
    assert(DadaFlashClampParams(4u, DADA_FLASH_MODE_FLASH, 500u, 100u, &ma, &ms) == -1);
    assert(DadaFlashClampParams(0u, 3u, 500u, 100u, &ma, &ms) == -1);

    /* OFF mode zeroes current & duration */
    assert(DadaFlashClampParams(0u, DADA_FLASH_MODE_OFF, 850u, 300u, &ma, &ms) == 0);
    assert(ma == 0u && ms == 0u);

    /* flash_0/1: <= 850 mA, <= 300 ms flash; <= 100 mA torch */
    assert(DadaFlashClampParams(0u, DADA_FLASH_MODE_FLASH, 5000u, 5000u, &ma, &ms) == 0);
    assert(ma <= DADA_FLASH_CH01_MAX_FLASH_MA && ma == 850u);
    assert(ms <= DADA_FLASH_CH01_MAX_MS && ms == 300u);
    assert(DadaFlashClampParams(1u, DADA_FLASH_MODE_FLASH, 100u, 1u, &ma, &ms) == 0);
    assert(ma == 100u && ms == DADA_FLASH_MIN_MS);
    assert(DadaFlashClampParams(1u, DADA_FLASH_MODE_TORCH, 500u, 0u, &ma, &ms) == 0);
    assert(ma <= DADA_FLASH_CH01_MAX_TORCH_MA && ma == 100u && ms == 0u);

    /* flash_2/3: <= 1500 mA, <= 1280 ms flash; <= 500 mA torch */
    assert(DadaFlashClampParams(2u, DADA_FLASH_MODE_FLASH, 9999u, 9999u, &ma, &ms) == 0);
    assert(ma <= DADA_FLASH_CH23_MAX_FLASH_MA && ma == 1500u);
    assert(ms <= DADA_FLASH_CH23_MAX_MS && ms == 1280u);
    assert(DadaFlashClampParams(3u, DADA_FLASH_MODE_TORCH, 2000u, 0u, &ma, &ms) == 0);
    assert(ma <= DADA_FLASH_CH23_MAX_TORCH_MA && ma == 500u && ms == 0u);

    /* Default (0) current/duration uses safe channel defaults */
    assert(DadaFlashClampParams(0u, DADA_FLASH_MODE_TORCH, 0u, 0u, &ma, &ms) == 0);
    assert(ma == 50u && ms == 0u);
    assert(DadaFlashClampParams(2u, DADA_FLASH_MODE_FLASH, 0u, 0u, &ma, &ms) == 0);
    assert(ma == 1500u && ms == 1280u);
}

static void test_extended_m3_m4_isp_striping(void) {
    /* 1. M3: DadaHfiValidateOfeFrame (single-stripe + >4096 multi-stripe + negative checks) */
    DADA_OFE_CONFIG_IO *cfg = (DADA_OFE_CONFIG_IO *)malloc(sizeof(*cfg));
    DADA_OFE_FRAME_PROCESS *fp = (DADA_OFE_FRAME_PROCESS *)malloc(sizeof(*fp));
    uint8_t *slout = (uint8_t *)malloc(DADA_OFE_SHMEM_SLOUT_BYTES);
    assert(cfg && fp && slout);

    assert(DadaHfiBuildOfeConfigIo(cfg, 2560u, 1920u,
                                   DADA_OFE_IN_PORT_FE0, DADA_OFE_FMT_MIPI_10, 0u,
                                   DADA_OFE_OUT_PORT_VIDEO_FULL, DADA_OFE_FMT_LINEAR_NV12, 1ULL) == 0);
    assert(DadaHfiBuildOfeSlout(slout, DADA_OFE_SHMEM_SLOUT_BYTES, 2560u, 1920u, DADA_OFE_OUT_PORT_VIDEO_FULL, 0u) == 0);
    assert(DadaHfiBuildOfeFrameProcess(fp, 1u,
                                       DADA_OFE_IN_PORT_FE0, 0x80000000u,
                                       DADA_OFE_OUT_PORT_VIDEO_FULL, 0x81000000u, 0x81500000u,
                                       0x901A0000u, DADA_OFE_SHMEM_SLOUT_BYTES,
                                       0x90200000u, DADA_ISP_CDM_BUF_BYTES) == 0);
    assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                   DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == 0);

    /* At 2560 with Demosaic(4px) + postAnrChromaUp(4px) = 8px overlap, STRIPE256 (max_out_w = 240)
     * uses ceil(2560/240) = 11 stripes, each FE0 <= 256px. */
    assert(DadaHfiBuildOfeSlout(slout, DADA_OFE_SHMEM_SLOUT_BYTES, 2560u, 1920u,
                                DADA_OFE_OUT_PORT_VIDEO_FULL, DADA_ISP_OFE_FLAG_STRIPE256) == 0);
    uint16_t narrow_count = 0;
    memcpy(&narrow_count, slout + 1460u, sizeof(narrow_count));
    assert(narrow_count == 11u);
    uint32_t narrow_next = 0u;
    for (uint32_t k = 0; k < narrow_count; k++) {
        uint32_t fe_c[2], we_c[2];
        const uint32_t base = DADA_OFE_SLOUT_STRIPE_OFFSET + k * DADA_OFE_SLOUT_STRIPE_STRIDE;
        memcpy(fe_c, slout + base + 4u, sizeof(fe_c));
        memcpy(we_c, slout + base + 0x2cu, sizeof(we_c));
        assert(we_c[0] == narrow_next && we_c[1] > we_c[0]);
        assert(fe_c[0] == ((k == 0u) ? 0u : (we_c[0] - 8u)));
        assert(fe_c[1] == ((k + 1u == narrow_count) ? 2559u : (we_c[1] + 8u)));
        assert((fe_c[1] - fe_c[0] + 1u) <= 256u);
        narrow_next = we_c[1] + 1u;
    }
    assert(narrow_next == 2560u);
    assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                   DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == 0);
    assert(DadaHfiBuildOfeSlout(slout, DADA_OFE_SHMEM_SLOUT_BYTES, 2560u, 1920u,
                                DADA_OFE_OUT_PORT_VIDEO_FULL, 0u) == 0);
    /* Run 19 OfeDryrun repro: skipping the sole pass must fail locally. */
    uint32_t *invalid_fields[] = { &fp->passes[0].skip_pass, &fp->num_passes,
                                   &cfg->num_passes, &fp->frames_in_batch };
    for (size_t i = 0; i < sizeof(invalid_fields) / sizeof(invalid_fields[0]); ++i) {
        ++*invalid_fields[i];
        assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                      DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == -7);
        --*invalid_fields[i];
    }
    /* Reject zero IOVA, accidentally unshifted <4 GiB PA (top byte != 0), and unaligned CDM addr */
    fp->passes[0].in_bufs[0][DADA_OFE_IN_PORT_FE0].buf_ptr[0] = 0u;
    assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                   DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == -10);
    fp->passes[0].in_bufs[0][DADA_OFE_IN_PORT_FE0].buf_ptr[0] = 0xF2AE6000u; /* unshifted PA! */
    assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                   DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == -12);
    fp->passes[0].in_bufs[0][DADA_OFE_IN_PORT_FE0].buf_ptr[0] = 0xF2AE6000u >> DADA_HFI_ADDR_EXTN_SHIFT;
    fp->cdm_buf_addr = 0x90200080u;
    assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                   DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == -12);
    fp->cdm_buf_addr = 0x90200000u;
    assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                   DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == 0);

    /* M4/M3: >448px multi-stripe OFE slout across 7680x4320 (18), 8192x6144 (19), 8160x6144 (19), 6528x4896 (16) */
    static const struct { uint32_t w, h, exp_stripes; } k_ms_modes[] = {
        { 7680u, 4320u, 18u }, { 8192u, 6144u, 19u }, { 8160u, 6144u, 19u }, { 6528u, 4896u, 16u }
    };
    for (size_t i = 0; i < sizeof(k_ms_modes) / sizeof(k_ms_modes[0]); i++) {
        const uint32_t w = k_ms_modes[i].w, h = k_ms_modes[i].h;
        const uint32_t exp_ns = k_ms_modes[i].exp_stripes;
        assert(DadaHfiBuildOfeConfigIo(cfg, w, h,
                                       DADA_OFE_IN_PORT_FE0, DADA_OFE_FMT_MIPI_10, 0u,
                                       DADA_OFE_OUT_PORT_VIDEO_FULL, DADA_OFE_FMT_LINEAR_NV12, 2ULL) == 0);
        assert(DadaHfiBuildOfeSlout(slout, DADA_OFE_SHMEM_SLOUT_BYTES, w, h, DADA_OFE_OUT_PORT_VIDEO_FULL, 0u) == 0);
        int16_t ns = 0;
        memcpy(&ns, slout + 1460u, 2u);
        assert((uint32_t)ns == exp_ns);
        uint32_t next_x = 0u;
        for (uint32_t s = 0u; s < exp_ns; s++) {
            const uint32_t base = DADA_OFE_SLOUT_STRIPE_OFFSET + s * DADA_OFE_SLOUT_STRIPE_STRIDE;
            int16_t st_sz = 0;
            int32_t ls = -1, rs = -1;
            uint32_t fe0 = 0u, fe1 = 0u, we0 = 0u, we1 = 0u;
            memcpy(&st_sz, slout + base + 0x000u, 2u);
            memcpy(&fe0, slout + base + 0x004u, 4u);
            memcpy(&fe1, slout + base + 0x008u, 4u);
            memcpy(&we0, slout + base + 0x02Cu, 4u);
            memcpy(&we1, slout + base + 0x030u, 4u);
            memcpy(&ls, slout + base + 0x490u, 4u);
            memcpy(&rs, slout + base + 0x494u, 4u);
            assert(st_sz == 0x06D8);
            assert(ls == ((s == 0u) ? 1 : 0) && rs == ((s + 1u == exp_ns) ? 1 : 0));
            assert(we0 == next_x && we1 > we0);
            const uint32_t ws = we1 - we0 + 1u;
            const uint32_t fe_ws = fe1 - fe0 + 1u;
            assert(fe0 == ((s == 0u) ? 0u : (we0 - 8u)));
            assert(fe1 == ((s + 1u == exp_ns) ? (w - 1u) : (we1 + 8u)));
            assert(fe_ws <= DADA_OFE_MAX_STRIPE_WIDTH && (ws & 1u) == 0u);
            /* Verify postAnrChromaUp ±4px overlap crop & exact phase index_offset (-1 left, +1 interior) */
            uint16_t cu_y_first = 99u, cu_y_last = 0u, cd_in = 0u;
            int16_t cu_idx_off = 0;
            memcpy(&cu_y_first, slout + base + 0x054u + 0x060u + 4u, 2u);
            memcpy(&cu_y_last,  slout + base + 0x054u + 0x060u + 6u, 2u);
            memcpy(&cd_in,      slout + base + 0x1B4u + 0x078u + 10u, 2u);
            memcpy(&cu_idx_off, slout + base + 0x1B4u + 0x098u + 4u, 2u);
            const uint32_t exp_lpad = (s == 0u) ? 0u : 4u;
            const uint32_t exp_rpad = (s + 1u == exp_ns) ? 0u : 4u;
            assert(cd_in == (uint16_t)(ws + exp_lpad + exp_rpad));
            assert(cu_y_first == (uint16_t)exp_lpad && cu_y_last == (uint16_t)(exp_lpad + ws - 1u));
            assert(cu_idx_off == (int16_t)((s == 0u) ? -1 : 1));
            next_x += ws;
        }
        assert(next_x == w);
        assert(DadaHfiSetOfeIqSettings(fp, 0x901B0000u, DADA_OFE_IQ_SETTINGS_BYTES) == 0);
        assert(fp->passes[0].pass_hdr[2] == 0u && fp->passes[0].pass_hdr[3] == DADA_OFE_SHMEM_SLOUT_BYTES);
        assert(fp->passes[0].pass_hdr[6] == 0u && fp->passes[0].pass_hdr[7] == DADA_OFE_IQ_SETTINGS_BYTES);
        assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                       DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == 0);

        /* Reject 1-stripe slout on width > 448 & reject non-contiguous stripe boundary / bad rightStripe flag */
        uint32_t saved_h0 = 0u;
        memcpy(&saved_h0, slout + DADA_OFE_SLOUT_STRIPE_OFFSET + DADA_OFE_SLOUT_STRIPE_STRIDE + 0x004u, 4u);
        uint32_t bad_h0 = saved_h0 + 16u;
        memcpy(slout + DADA_OFE_SLOUT_STRIPE_OFFSET + DADA_OFE_SLOUT_STRIPE_STRIDE + 0x004u, &bad_h0, 4u);
        assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                       DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == -14);
        memcpy(slout + DADA_OFE_SLOUT_STRIPE_OFFSET + DADA_OFE_SLOUT_STRIPE_STRIDE + 0x004u, &saved_h0, 4u);
        int32_t bad_rs = 1;
        memcpy(slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x494u, &bad_rs, 4u);
        assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                       DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == -13);
        int16_t bad_ns = 1;
        memcpy(slout + 1460u, &bad_ns, 2u);
        assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                       DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == -13);
    }
    free(cfg);
    free(fp);
    free(slout);

    /* 2. M3/M4: IPE0 topology transitions, aspect crop, scaled ConfigIO & scaled Slout */
    DADA_IPE_CONFIG_IO *icfg = (DADA_IPE_CONFIG_IO *)malloc(sizeof(*icfg));
    uint8_t *ipe_slout = (uint8_t *)malloc(DADA_IPE_SHMEM_SLOUT_BYTES);
    assert(icfg && ipe_slout);
    assert(DADA_IPE_SHMEM_SLOUT_BYTES == 0x20000u);
    assert(DADA_IPE_SHMEM_SLOUT_OFF + DADA_IPE_SHMEM_SLOUT_BYTES == DADA_IPE_SHMEM_IQ_OFF);
    assert(DADA_IPE_SHMEM_IQ_OFF == 0x50000u && DADA_IPE_SHMEM_IQ_OFF + DADA_IPE_SHMEM_IQ_BYTES <= 0xB0000u);

    assert(DadaHfiBuildIpeConfigIo(icfg, 2560u, 1920u, DADA_IPE_IMG_OUT_DISPLAY, 0u, 10ULL) == 0);
    assert(icfg->cmd_data.mux_mode == 0u && icfg->cmd_data.topology_type == DADA_IPE_TOPOLOGY_DEFAULT);
    assert(DadaHfiConfigureIpeRefImages(icfg, 2560u, 1920u, 24u /* YUV422_8 */, 0x0040u) == -2);
    assert(DadaHfiConfigureIpeRefImages(icfg, 2560u, 1920u, DADA_OFE_FMT_PD_10, 0x0040u) == 0);
    assert(icfg->cmd_data.topology_type == DADA_IPE_TOPOLOGY_DEFAULT);
    assert(icfg->cmd_data.images[10].format == DADA_OFE_FMT_LINEAR_NV12);
    assert(icfg->cmd_data.images[13].format == DADA_OFE_FMT_PD_10);

    assert(DadaHfiBuildIpeConfigIo(icfg, 2560u, 1920u, DADA_IPE_IMG_OUT_DISPLAY, 0u, 11ULL) == 0);
    assert(icfg->cmd_data.mux_mode == 0u && icfg->cmd_data.topology_type == DADA_IPE_TOPOLOGY_DEFAULT);

    uint32_t cx = 99u, cy = 99u, cw = 0u, ch = 0u;
    DadaHfiComputeAspectCrop(4096u, 2560u, 1920u, 1080u, &cx, &cy, &cw, &ch); /* 16:10 -> 16:9 */
    assert(cx == 0u && cw == 4096u && cy > 0u && ch == 2304u);
    DadaHfiComputeAspectCrop(4096u, 2304u, 2560u, 1920u, &cx, &cy, &cw, &ch); /* 16:9 -> 4:3 */
    assert(cy == 0u && ch == 2304u && cx > 0u && cw == 3072u);
    DadaHfiComputeAspectCrop(2560u, 1920u, 2560u, 1920u, &cx, &cy, &cw, &ch); /* 1:1 */
    assert(cx == 0u && cy == 0u && cw == 2560u && ch == 1920u);

    assert(DadaHfiBuildIpeConfigIoScaled(icfg, 4096u, 2560u, 3840u, 2160u, DADA_IPE_IMG_OUT_VIDEO, 1u, 12ULL) == 0);
    assert(icfg->cmd_data.images[DADA_IPE_IMG_IN_FULL].width == 4096u);
    assert(icfg->cmd_data.images[DADA_IPE_IMG_OUT_VIDEO].width == 3840u);
    assert(icfg->cmd_data.images[DADA_IPE_IMG_OUT_VIDEO].height == 2160u);
    assert(DadaHfiBuildIpeSloutScaled(ipe_slout, DADA_IPE_SHMEM_SLOUT_BYTES,
                                      4096u, 2560u, 3840u, 2160u, DADA_IPE_STRIPE_PORT_VIDEO_OUT) == 0);
    {
        const DADA_IPE_SLOUT_MULTI_FRAME *mf = (const DADA_IPE_SLOUT_MULTI_FRAME *)ipe_slout;
        const DADA_IPE_SLOUT_STRIPE *st = (const DADA_IPE_SLOUT_STRIPE *)(ipe_slout + sizeof(*mf));
        assert(mf->num_stripes_used == 12u); /* ceil(3840 / 328) = 12 stripes of 320 px */
        assert(st[0].pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][1] == 323u);
        assert(st[0].pixel_range[DADA_IPE_STRIPE_PORT_VIDEO_OUT][1] == 319u);
        assert(st[11].pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][1] == 3839u);
        assert(st[11].pixel_range[DADA_IPE_STRIPE_PORT_VIDEO_OUT][1] == 3839u);
    }
    assert(DadaHfiBuildIpeSloutScaled(ipe_slout, DADA_IPE_SHMEM_SLOUT_BYTES,
                                      8192u, 6144u, 8192u, 6144u, DADA_IPE_STRIPE_PORT_DISP_OUT) == 0);
    {
        const DADA_IPE_SLOUT_MULTI_FRAME *mf = (const DADA_IPE_SLOUT_MULTI_FRAME *)ipe_slout;
        const DADA_IPE_SLOUT_STRIPE *st = (const DADA_IPE_SLOUT_STRIPE *)(ipe_slout + sizeof(*mf));
        assert(mf->num_stripes_used == 25u && mf->frame.passes[0].right_stripe_count == 24);
        assert(st[0].pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][0] == 0u);
        for (uint32_t s = 1u; s < 25u; s++) {
            assert(st[s].pixel_range[DADA_IPE_STRIPE_PORT_DISP_OUT][0] ==
                   st[s - 1u].pixel_range[DADA_IPE_STRIPE_PORT_DISP_OUT][1] + 1u);
            assert(st[s].pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][0] ==
                   st[s].pixel_range[DADA_IPE_STRIPE_PORT_DISP_OUT][0] - 4u);
        }
        assert(st[24].pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][1] == 8191u);
        assert(st[24].pixel_range[DADA_IPE_STRIPE_PORT_DISP_OUT][1] == 8191u);
    }

    /* Gate 2 regression: >16384 / >32-stripe widths return -4; valid 8192->64 & 4096->3840 succeed */
    assert(DadaHfiBuildIpeSloutScaled(ipe_slout, DADA_IPE_SHMEM_SLOUT_BYTES,
                                      64u, 64u, 32770u, 64u, DADA_IPE_STRIPE_PORT_VIDEO_OUT) == -4);
    assert(DadaHfiBuildIpeSloutScaled(ipe_slout, DADA_IPE_SHMEM_SLOUT_BYTES,
                                      32770u, 64u, 64u, 64u, DADA_IPE_STRIPE_PORT_VIDEO_OUT) == -4);
    assert(DadaHfiBuildIpeSloutScaled(ipe_slout, DADA_IPE_SHMEM_SLOUT_BYTES,
                                      8192u, 6144u, 64u, 64u, DADA_IPE_STRIPE_PORT_DISP_OUT) == 0);
    assert(DadaHfiBuildIpeSloutScaled(ipe_slout, DADA_IPE_SHMEM_SLOUT_BYTES,
                                      4096u, 2304u, 3840u, 2160u, DADA_IPE_STRIPE_PORT_VIDEO_OUT) == 0);

    /* Gate 2 regression: DadaHfiSetIpeIcaGeo uint32_t crop overflow returns -3 */
    DADA_IPE_FRAME_PROCESS *geo_fp = (DADA_IPE_FRAME_PROCESS *)malloc(sizeof(*geo_fp));
    assert(geo_fp != NULL);
    assert(DadaHfiSetIpeIcaGeo(geo_fp, 4096u, 3072u, 0xFFFFFFFCu, 0u, 64u, 64u, 3840u, 2160u) == -3);
    assert(DadaHfiSetIpeIcaGeo(geo_fp, 4096u, 3072u, 0u, 0xFFFFFFFCu, 64u, 64u, 3840u, 2160u) == -3);
    assert(DadaHfiSetIpeIcaGeo(geo_fp, 4096u, 3072u, 0u, 0u, 4096u, 2304u, 3840u, 2160u) == 0);
    free(geo_fp);

    free(icfg);
    free(ipe_slout);
}

static void test_extended_m5_m6_3a_iq_and_l8(void) {
    /* 1. M5: Dada3aConfigureFps caps (60fps < 30fps < 15fps) & EV-preserving clamp */
    DADA_3A_CONTEXT ctx = {0};
    assert(Dada3aInit(&ctx, DADA_LENS_WIDE, NULL, NULL) == 0);
    assert(Dada3aConfigureFps(&ctx, 15u) == 0);
    const uint32_t max15 = ctx.caps.exp_lines_max;
    assert(Dada3aConfigureFps(&ctx, 30u) == 0);
    const uint32_t max30 = ctx.caps.exp_lines_max;
    assert(Dada3aConfigureFps(&ctx, 60u) == 0);
    const uint32_t max60 = ctx.caps.exp_lines_max;
    assert(max60 < max30 && max30 < max15);

    DADA_3A_MANUAL_CTRL man = { DADA_3A_MODE_MANUAL, DADA_3A_MODE_AUTO, DADA_3A_MODE_AUTO,
                                 max30, 256u, 256u, 256u, 256u, 1000u, 0u };
    assert(Dada3aConfigureFps(&ctx, 30u) == 0);
    assert(Dada3aSetManual(&ctx, &man) == 0);
    DADA_3A_STATS neutral_st = { 98u << 8, 98u << 8, 5000ULL, 98u << 8, 98u << 8, 98u << 8, 1000u, 0u };
    assert(Dada3aStep(&ctx, &neutral_st, NULL) == 0);
    assert(ctx.out.exp_lines == max30 && ctx.out.gain_q8 == 256u);
    assert(Dada3aConfigureFps(&ctx, 60u) == 0);
    assert(ctx.out.exp_lines == max60 && ctx.out.gain_q8 > 256u);

    /* 2. M5: AE hysteresis + highlight pullback + closed-loop AWB + unity-sum CCM + telemetry + HW IQ */
    assert(Dada3aInit(&ctx, DADA_LENS_WIDE, NULL, NULL) == 0);
    assert(Dada3aSetClosedLoopAwb(&ctx, 1u) == 0);
    DADA_3A_OUTPUT out = {0};
    assert(Dada3aStep(&ctx, &neutral_st, &out) == 0);
    assert(out.ae_converged == 1u);
    /* Inside 1.5x deadband (target 98, deadband 8 -> +10 = 108) holds converged for 2 frames */
    DADA_3A_STATS hyst_st = neutral_st;
    hyst_st.mean_luma_q8 = 108u << 8;
    hyst_st.roi_luma_q8 = 108u << 8;
    assert(Dada3aStep(&ctx, &hyst_st, &out) == 0);
    assert(out.ae_converged == 1u);
    assert(Dada3aStep(&ctx, &hyst_st, &out) == 0);
    assert(out.ae_converged == 1u);
    assert(Dada3aStep(&ctx, &hyst_st, &out) == 0);
    assert(out.ae_converged == 0u);

    /* Highlight-clip protection pulls EV down when >=10% pixels are saturated even in dim room */
    {
        const uint64_t ev_before = (uint64_t)ctx.out.exp_lines * (uint64_t)ctx.out.gain_q8;
        DADA_3A_STATS clip_st = neutral_st;
        clip_st.mean_luma_q8 = 55u << 8;
        clip_st.roi_luma_q8 = 55u << 8;
        clip_st.saturated_pct_q8 = 15u << 8;
        assert(Dada3aStep(&ctx, &clip_st, &out) == 0);
        assert((uint64_t)out.exp_lines * (uint64_t)out.gain_q8 < ev_before);
    }

    /* Closed-loop AWB tracks persistent warm bias incrementally across frames & CCM row sums == 1024 */
    DADA_3A_STATS warm_st = { 98u << 8, 98u << 8, 5000ULL, 120u << 8, 98u << 8, 76u << 8, 1000u, 0u };
    for (uint32_t k = 0; k < 10u; k++) {
        assert(Dada3aStep(&ctx, &warm_st, &out) == 0);
    }
    assert(out.gain_b_q8 > out.gain_r_q8);
    for (int r = 0; r < 3; r++) {
        int32_t row_sum = out.ccm_q10[r * 3 + 0] + out.ccm_q10[r * 3 + 1] + out.ccm_q10[r * 3 + 2];
        assert(row_sum == DADA_3A_Q10_ONE);
    }

    uint32_t last_luma = 0u;
    uint64_t last_sharp = 0ULL;
    Dada3aGetLastTelemetry(&ctx, &last_luma, &last_sharp);
    assert(last_luma == (98u << 8) && last_sharp == 5000ULL);

    DADA_3A_HW_IQ_PARAMS iq_params = {0};
    assert(Dada3aBuildHwIqParams(&ctx, &iq_params) == 0);
    assert(iq_params.gain_r_q8 == out.gain_r_q8 && iq_params.gain_b_q8 == out.gain_b_q8);

    uint8_t *iq_buf = (uint8_t *)malloc(DADA_IPE_SHMEM_IQ_BYTES);
    assert(iq_buf != NULL);
    DADA_HFI_IQ_3A_CFG iq3a = {0};
    iq3a.gain_r_q8 = iq_params.gain_r_q8;
    iq3a.gain_g_q8 = iq_params.gain_g_q8;
    iq3a.gain_b_q8 = iq_params.gain_b_q8;
    iq3a.digital_gain_q8 = iq_params.digital_gain_q8;
    memcpy(iq3a.ccm_q10, iq_params.ccm_q10, sizeof(iq3a.ccm_q10));
    iq3a.color_temp_k = iq_params.color_temp_k;
    assert(DadaHfiBuildIpeIqSettingsWith3a(iq_buf, DADA_IPE_SHMEM_IQ_BYTES,
                                           4096u, 2560u, 3840u, 2160u, &iq3a) == 0);
    {
        /* Verify exact CAMERA_ICP.elf DWARF _IpeIQSettings offsets for 4096x2560 -> 3840x2160 */
        uint32_t zw_fw = 0u, zw_fh = 0u, zw_ww = 0u, zw_wh = 0u, y_interp = 0u;
        int32_t zw_left = -1, zw_top = -1;
        uint32_t xform_cfg = 99u, cc_cfg = 99u, vid_cmax = 0u, disp_cmax = 0u, use_geo = 99u;
        memcpy(&zw_fw,     iq_buf + 0x0000u, 4u);
        memcpy(&zw_fh,     iq_buf + 0x0004u, 4u);
        memcpy(&zw_left,   iq_buf + 0x0008u, 4u);
        memcpy(&zw_top,    iq_buf + 0x000Cu, 4u);
        memcpy(&zw_ww,     iq_buf + 0x0010u, 4u);
        memcpy(&zw_wh,     iq_buf + 0x0014u, 4u);
        memcpy(&y_interp,  iq_buf + 0x0054u, 4u);
        memcpy(&xform_cfg, iq_buf + 0x0D3Cu, 4u);
        memcpy(&cc_cfg,    iq_buf + 0x0D9Cu, 4u);
        memcpy(&vid_cmax,  iq_buf + 0x0F04u, 4u);
        memcpy(&disp_cmax, iq_buf + 0x0F14u, 4u);
        memcpy(&use_geo,   iq_buf + 0x12A8u, 4u);
        assert(zw_fw == 4096u && zw_fh == 2560u);
        assert(zw_left == 0 && zw_top == 0 && zw_ww == 4096u && zw_wh == 2560u);
        assert(memcmp(iq_buf + 0x0000u, iq_buf + 0x001Cu, 0x1Cu) == 0);
        assert(y_interp == 1u && xform_cfg == 0u && cc_cfg == 0u);
        assert(vid_cmax == 255u && disp_cmax == 255u && use_geo == 0u);
    }
    DADA_HFI_IPE_3A_META meta = {0};
    memcpy(&meta, iq_buf + DADA_IPE_IQ_3A_META_OFF, sizeof(meta));
    assert(meta.magic == DADA_IPE_IQ_3A_META_MAGIC && meta.version == 1u);
    assert(meta.cfg.gain_r_q8 == iq3a.gain_r_q8 && meta.cfg.gain_b_q8 == iq3a.gain_b_q8);
    free(iq_buf);

    /* 3. M5: MANUAL->AUTO AF restart + dark-frame AWB guard + CAF MeanLumaQ8 re-trigger */
    DADA_3A_MANUAL_CTRL af_man = { DADA_3A_MODE_AUTO, DADA_3A_MODE_AUTO, DADA_3A_MODE_MANUAL,
                                    0u, 0u, 0u, 0u, 0u, 1500u, 0u };
    assert(Dada3aSetManual(&ctx, &af_man) == 0);
    assert(Dada3aStep(&ctx, &neutral_st, &out) == 0);
    assert(out.af_state == DADA_AF_STATE_MANUAL && out.vcm_dac == 1500u);
    af_man.af_mode = DADA_3A_MODE_AUTO;
    assert(Dada3aSetManual(&ctx, &af_man) == 0);
    assert(ctx.out.af_state == DADA_AF_STATE_COARSE_SCAN && ctx.out.af_converged == 0u);

    /* Dark frame guard holds WB gains unchanged */
    const uint32_t dark_saved_r = ctx.out.gain_r_q8, dark_saved_b = ctx.out.gain_b_q8;
    DADA_3A_STATS dark_st = { 2u << 8, 2u << 8, 10ULL, 0u, 0u, 0u, 0u, 0u };
    assert(Dada3aStep(&ctx, &dark_st, &out) == 0);
    assert(out.gain_r_q8 == dark_saved_r && out.gain_b_q8 == dark_saved_b && out.wb_changed == 0u);

    /* CAF MeanLumaQ8 scene-change re-trigger after 6 sustained frames */
    ctx.out.af_state = DADA_AF_STATE_LOCKED;
    ctx.out.af_converged = 1u;
    ctx.af_lock_sharpness = 5000ULL;
    ctx.af_lock_luma_q8 = 108u << 8;
    ctx.af_scene_change_count = 0u;
    ctx.af_settle_skip = 0u;
    DADA_3A_STATS bright_st = neutral_st;
    bright_st.mean_luma_q8 = 180u << 8;
    for (uint32_t k = 0; k < 5u; k++) {
        assert(Dada3aStep(&ctx, &bright_st, &out) == 0);
        assert(out.af_state == DADA_AF_STATE_LOCKED);
    }
    assert(Dada3aStep(&ctx, &bright_st, &out) == 0);
    assert(out.af_state == DADA_AF_STATE_COARSE_SCAN && out.af_converged == 0u);

    /* Decoupled Dada3aStepEx holdoff flags: Tele 3x AF advances while AE/AWB is held off, and vice versa */
    {
        DADA_3A_CONTEXT tctx = {0};
        DADA_3A_OUTPUT tout = {0};
        assert(Dada3aInit(&tctx, DADA_LENS_TELE3X, NULL, NULL) == 0);
        const uint32_t init_exp = tctx.out.exp_lines;
        const uint32_t init_dac = tctx.out.vcm_dac;
        DADA_3A_STATS dim_st = { 30u << 8, 30u << 8, 1200ULL, 30u << 8, 30u << 8, 30u << 8, 1000u, 0u };
        assert(Dada3aStepEx(&tctx, &dim_st, DADA_3A_STEP_HOLDOFF_AE_AWB, &tout) == 0);
        assert(tout.exposure_changed == 0u && tout.exp_lines == init_exp && tout.vcm_changed == 1u && tout.vcm_dac > init_dac);
        const uint32_t next_dac = tout.vcm_dac;
        assert(Dada3aStepEx(&tctx, &dim_st, DADA_3A_STEP_HOLDOFF_AF, &tout) == 0);
        assert(tout.vcm_changed == 0u && tout.vcm_dac == next_dac && tout.exposure_changed == 1u);
    }

    /* 4. M6: L8 grayscale luma/sharpness analysis & DADA_ISP_STREAM_FLAG_GRAY_L8 */
    assert(DADA_ISP_STREAM_FLAG_GRAY_L8 == 0x00000100u);
    uint8_t *l8 = (uint8_t *)malloc(64u * 64u);
    assert(l8 != NULL);
    memset(l8, 100, 64u * 64u);
    DADA_3A_STATS flat_l8 = {0}, tex_l8 = {0};
    assert(Dada3aAnalyzeLuma(l8, 64u, 64u, 64u, 240u, &flat_l8) == 0);
    assert(flat_l8.mean_luma_q8 == (100u << 8) && flat_l8.center_sharpness == 0ULL);
    for (uint32_t y = 0; y < 64u; y++) {
        for (uint32_t x = 0; x < 64u; x++) {
            l8[y * 64u + x] = ((x ^ y) & 4u) ? 160u : 80u;
        }
    }
    assert(Dada3aAnalyzeLuma(l8, 64u, 64u, 64u, 240u, &tex_l8) == 0);
    assert(tex_l8.mean_luma_q8 == (120u << 8) && tex_l8.center_sharpness > 0ULL);
    assert(tex_l8.avg_r_q8 == tex_l8.avg_g_q8 && tex_l8.avg_g_q8 == tex_l8.avg_b_q8);
    free(l8);

    /* 5. Gate 2 regression: StepAwb 64-bit EEPROM clamp & StepAe extreme UINT32_MAX caps */
    {
        DADA_3A_CONTEXT g2_ctx = {0};
        DADA_3A_LENS_CAPS g2_caps = {0};
        assert(Dada3aGetDefaultLensCaps(DADA_LENS_WIDE, &g2_caps) == 0);
        g2_caps.exp_lines_max = UINT32_MAX;
        g2_caps.gain_q8_max = UINT32_MAX;
        g2_caps.exp_lines_default = UINT32_MAX;
        g2_caps.gain_q8_default = UINT32_MAX;
        g2_caps.awb_damp_q8 = 256u;

        DADA_3A_EEPROM_CAL g2_cal = { 1u, 1u, 1u, 0x01000001u, 0x01000001u, 0u, 0u };
        assert(Dada3aInit(&g2_ctx, DADA_LENS_WIDE, &g2_caps, &g2_cal) == 0);
        assert(g2_ctx.caps.exp_lines_max == 1048576u && g2_ctx.caps.gain_q8_max == 262144u);

        DADA_3A_OUTPUT g2_out = {0};
        DADA_3A_STATS g2_dark = { 10u << 8, 10u << 8, 100ULL, 118u << 8, 118u << 8, 118u << 8, 1000u, 0u };
        assert(Dada3aStep(&g2_ctx, &g2_dark, &g2_out) == 0);
        assert(g2_out.gain_r_q8 == 1024u && g2_out.gain_b_q8 == 1024u);
        assert(g2_out.exp_lines == 1048576u && g2_out.gain_q8 == 262144u);

        DADA_3A_STATS g2_bright = { 230u << 8, 230u << 8, 100ULL, 118u << 8, 118u << 8, 118u << 8, 1000u, 0u };
        assert(Dada3aStep(&g2_ctx, &g2_bright, &g2_out) == 0);
        assert(g2_out.gain_r_q8 == 1024u && g2_out.gain_b_q8 == 1024u);
        assert(g2_out.exp_lines <= 1048576u && g2_out.gain_q8 < 262144u && g2_out.gain_q8 >= g2_caps.gain_q8_min);
    }
}

static void test_extended_m2_milestone(void) {
    /* 1. OVX9100 50MP@12/30fps & 8K@30fps fallback-free blob routing */
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_WIDE, 7680u, 4320u, 30u), "ovx9100_8192x6144_30fps.bin") == 0);
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_WIDE, 7680u, 4320u, 0u),  "ovx9100_8192x6144_30fps.bin") == 0);
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_WIDE, 8192u, 6144u, 30u), "ovx9100_8192x6144_30fps.bin") == 0);
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_WIDE, 8192u, 6144u, 12u), "ovx9100_8192x6144_12fps.bin") == 0);
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_WIDE, 8192u, 4608u, 30u), "ovx9100_8192x6144_30fps.bin") == 0);

    /* 2. OV32B40 4K@60fps / 3264x1836@60fps vs 6528x4896@15fps routing + chip ID invariants */
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_FRONT, 3840u, 2160u, 60u), "ov32b40_3264x1836_60fps.bin") == 0);
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_FRONT, 3264u, 1836u, 60u), "ov32b40_3264x1836_60fps.bin") == 0);
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_FRONT, 3840u, 2160u, 30u), "ov32b40_front.bin") == 0);
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_FRONT, 6528u, 4896u, 15u), "ov32b40_6528x4896_15fps.bin") == 0);
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_FRONT, 6528u, 4896u, 60u), "ov32b40_6528x4896_15fps.bin") == 0);
    const DADA_LENS_DESC *front = DadaSensorGetLensDesc(DADA_LENS_FRONT);
    assert(front && front->chip_id_reg == 0x300Au && front->expected_chip_id == 0x3242u && front->alt_chip_id == 0x5632u);

    /* 2b. S5KJN1 (Ultra) DSR2 blob routing (4080x3072@30, 3840x2160@30, 3456x2160@30/60, 8160x6144@10) */
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_ULTRA, 2560u, 1920u, 30u), "s5kjn1_ultra.bin") == 0);
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_ULTRA, 4080u, 3072u, 30u), "s5kjn1_ultra.bin") == 0);
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_ULTRA, 3840u, 2160u, 30u), "s5kjn1_ultra.bin") == 0);
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_ULTRA, 3456u, 2160u, 30u), "s5kjn1_3456x2160_60fps.bin") == 0);
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_ULTRA, 3456u, 2160u, 60u), "s5kjn1_3456x2160_60fps.bin") == 0);
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_ULTRA, 3840u, 2160u, 60u), "s5kjn1_3456x2160_60fps.bin") == 0);
    assert(strcmp(DadaSensorGetRegBlobName(DADA_LENS_ULTRA, 8160u, 6144u, 10u), "s5kjn1_8160x6144_10fps.bin") == 0);

    /* 3. Mixed-width DSR2 parsing with DADA_DSR2_FLAG_16BIT_VAL set */
    {
        uint8_t dsr2_buf[sizeof(DADA_SENSOR_REG_V2_HDR) + 3u * sizeof(DADA_SENSOR_REG_V2_ENTRY)];
        memset(dsr2_buf, 0, sizeof(dsr2_buf));
        DADA_SENSOR_REG_V2_HDR *hdr = (DADA_SENSOR_REG_V2_HDR *)dsr2_buf;
        hdr->magic = DADA_SENSOR_REG_BIN_V2_MAGIC;
        hdr->version = DADA_SENSOR_REG_BIN_V2_VERSION;
        hdr->width = 4096u;
        hdr->height = 3072u;
        hdr->stride = 5120u;
        hdr->data_rate_mbps = 1500u;
        hdr->settle_cnt = 0x19u;
        hdr->bayer_order = DADA_BAYER_GRBG;
        hdr->phy_type = DADA_PHY_DPHY;
        hdr->lanes = 4u;
        hdr->val_width = DADA_REG_VAL_WIDTH_16;
        hdr->mipi_dt = 0x2Bu;
        hdr->flags = DADA_DSR2_FLAG_16BIT_VAL;
        hdr->init_count = 1u;
        hdr->mode_count = 2u;

        DADA_SENSOR_REG_V2_ENTRY *ents = (DADA_SENSOR_REG_V2_ENTRY *)(dsr2_buf + sizeof(*hdr));
        ents[0].addr = 0xFCFCu; ents[0].val = 0x4000u; ents[0].val_bytes = 0u;
        ents[1].addr = 0x0100u; ents[1].val = 0xAA01u; ents[1].val_bytes = DADA_REG_VAL_WIDTH_8;
        ents[2].addr = 0x0202u; ents[2].val = 0x1234u; ents[2].val_bytes = DADA_REG_VAL_WIDTH_16;

        DADA_PARSED_REG_BLOB parsed = {0};
        const DADA_LENS_DESC *ultra = DadaSensorGetLensDesc(DADA_LENS_ULTRA);
        assert(DadaSensorParseRegBlob(dsr2_buf, (uint32_t)sizeof(dsr2_buf), ultra, &parsed) == 0);
        DADA_SENSOR_REG_OP op = {0};
        assert(DadaSensorGetRegOp(&parsed, DADA_REG_SEC_INIT, 0u, &op) == 0);
        assert(op.addr == 0xFCFCu && op.val == 0x4000u && op.val_bytes == DADA_REG_VAL_WIDTH_16);
        assert(DadaSensorGetRegOp(&parsed, DADA_REG_SEC_MODE, 0u, &op) == 0);
        assert(op.addr == 0x0100u && op.val == 0x0001u && op.val_bytes == DADA_REG_VAL_WIDTH_8);
        assert(DadaSensorGetRegOp(&parsed, DADA_REG_SEC_MODE, 1u, &op) == 0);
        assert(op.addr == 0x0202u && op.val == 0x1234u && op.val_bytes == DADA_REG_VAL_WIDTH_16);
    }

    /* 4. 8K (7680x4320), 50MP (8192x6144 & 8160x6144), 32MP (6528x4896) multi-stripe OFE (<=448px) + IPE0 (<=336px) & ICA upscaling */
    {
        static const uint32_t hi_dims[4][3] = {
            { 7680u, 4320u, 24u }, { 8192u, 6144u, 25u }, { 8160u, 6144u, 25u }, { 6528u, 4896u, 20u }
        };
        uint8_t *ofe_sl = (uint8_t *)malloc(DADA_OFE_SHMEM_SLOUT_BYTES);
        uint8_t *ipe_sl = (uint8_t *)malloc(DADA_IPE_SHMEM_SLOUT_BYTES);
        DADA_OFE_CONFIG_IO *ofe_cfg = (DADA_OFE_CONFIG_IO *)malloc(sizeof(*ofe_cfg));
        DADA_OFE_FRAME_PROCESS *ofe_fp = (DADA_OFE_FRAME_PROCESS *)malloc(sizeof(*ofe_fp));
        DADA_IPE_CONFIG_IO *ipe_cfg = (DADA_IPE_CONFIG_IO *)malloc(sizeof(*ipe_cfg));
        DADA_IPE_FRAME_PROCESS *ipe_fp = (DADA_IPE_FRAME_PROCESS *)malloc(sizeof(*ipe_fp));
        assert(ofe_sl && ipe_sl && ofe_cfg && ofe_fp && ipe_cfg && ipe_fp);

        for (size_t i = 0; i < 4u; i++) {
            const uint32_t w = hi_dims[i][0], h = hi_dims[i][1], exp_ipe_s = hi_dims[i][2];
            assert(DadaHfiBuildOfeConfigIo(ofe_cfg, w, h,
                                           DADA_OFE_IN_PORT_FE0, DADA_OFE_FMT_MIPI_10, 0u,
                                           DADA_OFE_OUT_PORT_DISPLAY_FULL, DADA_OFE_FMT_LINEAR_NV12, 1ULL) == 0);
            assert(DadaHfiBuildOfeSlout(ofe_sl, DADA_OFE_SHMEM_SLOUT_BYTES,
                                        w, h, DADA_OFE_OUT_PORT_DISPLAY_FULL, 0u) == 0);
            assert(DadaHfiBuildOfeFrameProcess(ofe_fp, 1u, DADA_OFE_IN_PORT_FE0, 0x80001000u,
                                               DADA_OFE_OUT_PORT_DISPLAY_FULL, 0x84001000u, 0x87001000u,
                                               0x9B310000u, DADA_OFE_SHMEM_SLOUT_BYTES,
                                               0x9B320000u, DADA_ISP_CDM_BUF_BYTES) == 0);
            assert(DadaHfiValidateOfeFrame(ofe_cfg, ofe_sl, DADA_OFE_SHMEM_SLOUT_BYTES, ofe_fp,
                                           DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_DISPLAY_FULL, 1u) == 0);

            assert(DadaHfiBuildIpeConfigIoScaled(ipe_cfg, w, h, w, h, DADA_IPE_IMG_OUT_DISPLAY, 1u, 1ULL) == 0);
            assert(DadaHfiBuildIpeSloutScaled(ipe_sl, DADA_IPE_SHMEM_SLOUT_BYTES, w, h, w, h, DADA_IPE_STRIPE_PORT_DISP_OUT) == 0);
            const DADA_IPE_SLOUT_MULTI_FRAME *mf = (const DADA_IPE_SLOUT_MULTI_FRAME *)ipe_sl;
            assert(mf->num_stripes_used == exp_ipe_s && mf->frame.passes[0].num_stripes == exp_ipe_s);
        }

        /* 4K60 ICA upscale verification: S5KJN1 (3456x2160 -> 3840x2160) & OV32B40 (3264x1836 -> 3840x2160) */
        const uint32_t up_cases[2][2] = { { 3456u, 2160u }, { 3264u, 1836u } };
        for (size_t i = 0; i < 2u; i++) {
            const uint32_t sw = up_cases[i][0], sh = up_cases[i][1];
            uint32_t cx = 0u, cy = 0u, cw = 0u, ch = 0u;
            DadaHfiComputeAspectCrop(sw, sh, 3840u, 2160u, &cx, &cy, &cw, &ch);
            assert(cw == sw && ch <= sh && cw * 2160u == 3840u * ch);
            assert(DadaHfiBuildIpeConfigIoScaled(ipe_cfg, sw, sh, 3840u, 2160u, DADA_IPE_IMG_OUT_DISPLAY, 1u, 1ULL) == 0);
            assert(ipe_cfg->cmd_data.ica_max_upscaling_q16 > 0x10000u);
            assert(DadaHfiBuildIpeSloutScaled(ipe_sl, DADA_IPE_SHMEM_SLOUT_BYTES, sw, sh, 3840u, 2160u, DADA_IPE_STRIPE_PORT_DISP_OUT) == 0);
            const DADA_IPE_SLOUT_MULTI_FRAME *mf = (const DADA_IPE_SLOUT_MULTI_FRAME *)ipe_sl;
            assert(mf->num_stripes_used == 12u); /* ceil(3840 / 336) = 12 */
            assert(DadaHfiBuildIpeFrameProcess(ipe_fp, 1u, 0x84001000u, 0x85001000u,
                                               DADA_IPE_IMG_OUT_DISPLAY, 0x86001000u, 0x87001000u,
                                               0x9B310000u, 0x9B320000u, 0x9B330000u, DADA_ISP_CDM_BUF_BYTES, 1ULL) == 0);
            assert(DadaHfiSetIpeIcaGeo(ipe_fp, sw, sh, cx, cy, cw, ch, 3840u, 2160u) == 0);
        }
        /* Ultra 4K30 IPE0 4:3 -> 16:9 crop+downscale: S5KJN1 (4080x3072 -> 3840x2160) */
        {
            uint32_t cx = 0u, cy = 0u, cw = 0u, ch = 0u;
            DadaHfiComputeAspectCrop(4080u, 3072u, 3840u, 2160u, &cx, &cy, &cw, &ch);
            assert(cw == 4080u && ch == 2294u && cy == 388u);
            assert(DadaHfiBuildIpeConfigIoScaled(ipe_cfg, 4080u, 3072u, 3840u, 2160u, DADA_IPE_IMG_OUT_DISPLAY, 1u, 1ULL) == 0);
            assert(ipe_cfg->cmd_data.ica_max_upscaling_q16 == 0x10000u);
            assert(DadaHfiBuildIpeSloutScaled(ipe_sl, DADA_IPE_SHMEM_SLOUT_BYTES, 4080u, 3072u, 3840u, 2160u, DADA_IPE_STRIPE_PORT_DISP_OUT) == 0);
            const DADA_IPE_SLOUT_MULTI_FRAME *mf = (const DADA_IPE_SLOUT_MULTI_FRAME *)ipe_sl;
            assert(mf->num_stripes_used == 12u);
            assert(DadaHfiBuildIpeFrameProcess(ipe_fp, 1u, 0x84001000u, 0x85001000u,
                                               DADA_IPE_IMG_OUT_DISPLAY, 0x86001000u, 0x87001000u,
                                               0x9B310000u, 0x9B320000u, 0x9B330000u, DADA_ISP_CDM_BUF_BYTES, 1ULL) == 0);
            assert(DadaHfiSetIpeIcaGeo(ipe_fp, 4080u, 3072u, cx, cy, cw, ch, 3840u, 2160u) == 0);
        }
        free(ofe_sl);
        free(ipe_sl);
        free(ofe_cfg);
        free(ofe_fp);
        free(ipe_cfg);
        free(ipe_fp);
    }

    /* 5. AE register scaling across all 4 sensors (including OV32B40 0x0800 = 1.0x) */
    {
        uint16_t er = 0u, ev = 0u, gr = 0u, gv = 0u;
        uint8_t vw = 0u;
        assert(DadaSensorComputeAeRegValues(DADA_LENS_WIDE,   200u, 0x100u, &er, &ev, &gr, &gv, &vw) == 0);
        assert(er == 0x3501u && ev == 200u && gr == 0x3508u && gv == 0x0100u && vw == 1u);
        assert(DadaSensorComputeAeRegValues(DADA_LENS_FRONT,  200u, 0x100u, &er, &ev, &gr, &gv, &vw) == 0);
        assert(er == 0x3501u && ev == 200u && gr == 0x3508u && gv == 0x0800u && vw == 1u);
        assert(DadaSensorComputeAeRegValues(DADA_LENS_FRONT,  200u, 0x200u, &er, &ev, &gr, &gv, &vw) == 0);
        assert(gr == 0x3508u && gv == 0x1000u);
        assert(DadaSensorComputeAeRegValues(DADA_LENS_ULTRA,  200u, 0x100u, &er, &ev, &gr, &gv, &vw) == 0);
        assert(er == 0x0202u && ev == 200u && gr == 0x0204u && gv == 32u && vw == 2u);
        assert(DadaSensorComputeAeRegValues(DADA_LENS_TELE3X, 200u, 0x100u, &er, &ev, &gr, &gv, &vw) == 0);
        assert(er == 0x0226u && ev == 200u && gr == 0x0206u && gv == 32u && vw == 2u);

        /* Gate 2 regression: OV32B40 Q11 shift (gain_q8 << 3) must not wrap 32-bit uint on high gain_q8 */
        assert(DadaSensorComputeAeRegValues(DADA_LENS_FRONT, 200u, 0x1FFFFFFFu, &er, &ev, &gr, &gv, &vw) == 0);
        assert(gv == 0x7C00u);
        assert(DadaSensorComputeAeRegValues(DADA_LENS_FRONT, 200u, 0x20000000u, &er, &ev, &gr, &gv, &vw) == 0);
        assert(gv == 0x7C00u);
        assert(DadaSensorComputeAeRegValues(DADA_LENS_FRONT, 200u, 0x20000200u, &er, &ev, &gr, &gv, &vw) == 0);
        assert(gv == 0x7C00u);
        assert(DadaSensorComputeAeRegValues(DADA_LENS_FRONT, 200u, UINT32_MAX, &er, &ev, &gr, &gv, &vw) == 0);
        assert(gv == 0x7C00u);
    }

    /* 6. Post-IPE NV12 Chroma AWB balance + Closed-Loop convergence */
    {
        uint8_t *nv12 = (uint8_t *)malloc(64u * 64u * 3u / 2u);
        assert(nv12 != NULL);
        DADA_3A_CONTEXT cl_ctx = {0};
        DADA_3A_LENS_CAPS cl_caps = {0};
        assert(Dada3aGetDefaultLensCaps(DADA_LENS_WIDE, &cl_caps) == 0);
        cl_caps.awb_damp_q8 = 192u;
        assert(Dada3aInit(&cl_ctx, DADA_LENS_WIDE, &cl_caps, NULL) == 0);
        assert(Dada3aSetClosedLoopAwb(&cl_ctx, 1u) == 0);

        /* Neutral gains -> exact no-op */
        memset(nv12, 120u, 64u * 64u);
        memset(nv12 + 64u * 64u, 128u, 64u * 32u);
        assert(DadaHfiApplyNv12ChromaAwb(nv12, 64u, 64u, 64u, 256u, 256u, 256u) == 0);

        /* Simulate 12 HW frames with initial green tint (U=108, V=108) */
        DADA_3A_OUTPUT out = cl_ctx.out;
        for (uint32_t f = 0u; f < 12u; f++) {
            memset(nv12, 120u, 64u * 64u);
            memset(nv12 + 64u * 64u, 108u, 64u * 32u);
            (void)DadaHfiApplyNv12ChromaAwb(nv12, 64u, 64u, 64u, out.gain_r_q8, out.gain_g_q8, out.gain_b_q8);
            DADA_3A_STATS st = {0};
            assert(Dada3aAnalyzeNv12(nv12, 64u, nv12 + 64u * 64u, 64u, 64u, 64u, 240u, &st) == 0);
            assert(Dada3aStep(&cl_ctx, &st, &out) == 0);
        }
        assert(out.gain_r_q8 > 290u && out.gain_b_q8 > 290u);
        assert(out.awb_converged == 1u);
        free(nv12);
    }
}

static void test_extended_regblob_files(int argc, char **argv) {
    const DADA_LENS_DESC *ultra = DadaSensorGetLensDesc(DADA_LENS_ULTRA);
    assert(ultra != NULL);

    for (int i = 3; i < argc; i++) {
        const char *path = argv[i];
        if (!path || !path[0]) continue;

        FILE *fp = fopen(path, "rb");
        assert(fp != NULL);
        assert(fseek(fp, 0, SEEK_END) == 0);
        long sz = ftell(fp);
        assert(sz >= (long)sizeof(DADA_SENSOR_REG_V2_HDR) && sz <= (long)DADA_SENSOR_MAX_REG_BLOB_BYTES);
        assert(fseek(fp, 0, SEEK_SET) == 0);
        uint8_t *blob = (uint8_t *)malloc((size_t)sz);
        assert(blob != NULL);
        assert(fread(blob, 1u, (size_t)sz, fp) == (size_t)sz);
        fclose(fp);

        const DADA_LENS_DESC *lens = ultra;
        if (strstr(path, "ovx9100_") != NULL) lens = DadaSensorGetLensDesc(DADA_LENS_WIDE);
        else if (strstr(path, "s5kjn5_") != NULL) lens = DadaSensorGetLensDesc(DADA_LENS_TELE3X);
        else if (strstr(path, "ov32b40_") != NULL) lens = DadaSensorGetLensDesc(DADA_LENS_FRONT);
        assert(lens != NULL);

        DADA_PARSED_REG_BLOB parsed = {0};
        assert(DadaSensorParseRegBlob(blob, (uint32_t)sz, lens, &parsed) == 0);
        assert(parsed.magic == DADA_SENSOR_REG_BIN_V2_MAGIC);
        assert(parsed.mode.is_fallback == 0u);
        assert(parsed.mode.width > 0u && parsed.mode.height > 0u);

        if (strstr(path, "s5kjn1_4080x3072_30fps.bin") != NULL) {
            assert(parsed.mode.width == 4080u && parsed.mode.height == 3072u && parsed.mode.stride == 5104u);
        } else if (strstr(path, "s5kjn1_3456x2160_30fps.bin") != NULL) {
            assert(parsed.mode.width == 3456u && parsed.mode.height == 2160u && parsed.mode.stride == 4320u);
        }

        const uint32_t sec_counts[4] = {
            parsed.init_count, parsed.mode_count, parsed.on_count, parsed.off_count
        };
        const DADA_REG_SECTION secs[4] = {
            DADA_REG_SEC_INIT, DADA_REG_SEC_MODE, DADA_REG_SEC_ON, DADA_REG_SEC_OFF
        };
        for (size_t s = 0; s < 4u; s++) {
            for (uint32_t idx = 0u; idx < sec_counts[s]; idx++) {
                DADA_SENSOR_REG_OP op = {0};
                assert(DadaSensorGetRegOp(&parsed, secs[s], idx, &op) == 0);
                assert(op.val_bytes == DADA_REG_VAL_WIDTH_8 || op.val_bytes == DADA_REG_VAL_WIDTH_16);
            }
        }
        printf("  verified real DSR2 [%d]: %s (%ux%u stride=%u init=%u mode=%u on=%u off=%u)\n",
               i - 3, path, parsed.mode.width, parsed.mode.height, parsed.mode.stride,
               parsed.init_count, parsed.mode_count, parsed.on_count, parsed.off_count);
        free(blob);
    }
}
#endif

static void test_m1a_dwarf_ipe_and_ofe(void) {
    /* 1. IPE0 HFI opcodes 5..8 vs BPS 1..4 packet verification */
    {
        DADA_HFI_PKT_DEV_ASYNC_INDIRECT ipe_cfg = {0}, ipe_fp = {0};
        DADA_HFI_PKT_DEV_ASYNC_DESTROY ipe_ab = {0}, ipe_ds = {0};
        DadaHfiBuildDevAsyncIndirect(&ipe_cfg, DADA_HFI_CMD_IPEBPS_ASYNC_CMD_INDIRECT,
                                     DADA_HFI_IPE_OPCODE_CONFIG_IO, 0x20000001u, 0x90140000u, 1ULL, 2ULL);
        DadaHfiBuildDevAsyncIndirect(&ipe_fp, DADA_HFI_CMD_IPEBPS_ASYNC_CMD_INDIRECT,
                                     DADA_HFI_IPE_OPCODE_FRAME_PROCESS, 0x20000001u, 0x90150000u, 3ULL, 4ULL);
        DadaHfiBuildDevAsyncDestroy(&ipe_ab, DADA_HFI_CMD_IPEBPS_ASYNC_CMD_DIRECT,
                                    DADA_HFI_IPE_OPCODE_ABORT, 0x20000001u, 5ULL, 6ULL, 0ULL);
        DadaHfiBuildDevAsyncDestroy(&ipe_ds, DADA_HFI_CMD_IPEBPS_ASYNC_CMD_DIRECT,
                                    DADA_HFI_IPE_OPCODE_DESTROY, 0x20000001u, 7ULL, 8ULL, 9ULL);
        assert(ipe_cfg.opcode == 5u && ipe_fp.opcode == 6u && ipe_ab.opcode == 7u && ipe_ds.opcode == 8u);
        assert(DADA_HFI_BPS_OPCODE_CONFIG_IO == 1u && DADA_HFI_BPS_OPCODE_DESTROY == 4u);

        /* SM8750 camera.ko cam_icp_mgr_device_resume: IPE_BPS_PC uses bit 16 (0x10000) for IPE0,
         * never bit 0 (BPS, numBps==0 on SM8750 -> Exception 29); OFE_PC uses bit 0 (0x1). */
        DADA_HFI_PKT_SET_DEBUG_CFG pc_ipe = {0}, pc_ofe = {0};
        DadaHfiBuildSetCorePc(&pc_ipe, DADA_HFI_PROP_SYS_IPE_BPS_PC, 0u, 0x00010000u);
        DadaHfiBuildSetCorePc(&pc_ofe, DADA_HFI_PROP_SYS_OFE_PC, 0u, 0x00000001u);
        assert(pc_ipe.size == 24u && pc_ipe.packet_type == DADA_HFI_CMD_SYS_SET_PROPERTY &&
               pc_ipe.num_prop == 1u && pc_ipe.prop_id == DADA_HFI_PROP_SYS_IPE_BPS_PC &&
               pc_ipe.debug_lvl == 0u && pc_ipe.debug_mode == 0x00010000u);
        assert(pc_ofe.size == 24u && pc_ofe.packet_type == DADA_HFI_CMD_SYS_SET_PROPERTY &&
               pc_ofe.num_prop == 1u && pc_ofe.prop_id == DADA_HFI_PROP_SYS_OFE_PC &&
               pc_ofe.debug_lvl == 0u && pc_ofe.debug_mode == 0x00000001u);

        /* SM8750 HFI_PROPERTY_SYSTEM_MEM_REGIONS (prop_id 0x0E): real HW PAs (never 0x8010xxxx Gunyah XPU) */
        DADA_HFI_PKT_SET_MEM_REGIONS mem_pkt = {0};
        DadaHfiBuildSetMemRegions(&mem_pkt);
        assert(mem_pkt.size == 100u && mem_pkt.packet_type == DADA_HFI_CMD_SYS_SET_PROPERTY &&
               mem_pkt.num_prop == 1u && mem_pkt.prop_id == DADA_HFI_PROP_SYS_MEM_REGIONS &&
               mem_pkt.num_valid_regions == 4u);
        assert(mem_pkt.regions[0].id == 1u && mem_pkt.regions[0].v_addr_lo == 0x01F4A000u && mem_pkt.regions[0].size == 0x1000u);
        assert(mem_pkt.regions[1].id == 2u && mem_pkt.regions[1].v_addr_lo == 0x01F4B000u && mem_pkt.regions[1].size == 0x1000u);
        assert(mem_pkt.regions[2].id == 3u && mem_pkt.regions[2].v_addr_lo == 0x0C220000u && mem_pkt.regions[2].size == 0x1000u);
        assert(mem_pkt.regions[3].id == 4u && mem_pkt.regions[3].v_addr_lo == 0x26C00000u && mem_pkt.regions[3].size == 0x200000u);

        /* Run 19: no region may alias gunyah_hyp_region@80000000..0x82600000 or global_sync_region@82600000,
         * and ID 0 (IPCLITE_SHARED_MEM) must never be sent (Windows has no ipclite / IPCC owner). */
        for (uint32_t r = 0u; r < mem_pkt.num_valid_regions; r++) {
            const uint64_t lo = mem_pkt.regions[r].v_addr_lo | ((uint64_t)mem_pkt.regions[r].v_addr_hi << 32);
            const uint64_t hi = lo + mem_pkt.regions[r].size;
            assert(mem_pkt.regions[r].id != 0u);
            assert(hi <= 0x80000000ULL || lo >= 0x82700000ULL);
        }

        /* Run 19: SET_PROPERTY FIFO barrier ping (client_data tag + core index, echoed in PING_ACK) */
        DADA_HFI_PKT_SYS_PING bar0 = {0}, bar1 = {0};
        DadaHfiBuildSysPing(&bar0, DADA_HFI_PROP_BARRIER_TAG | 0u);
        DadaHfiBuildSysPing(&bar1, DADA_HFI_PROP_BARRIER_TAG | 1u);
        assert(bar0.packet_type == DADA_HFI_CMD_SYS_PING && bar0.size == sizeof(bar0) && (bar0.size & 3u) == 0u);
        assert(bar0.client_data != bar1.client_data && (bar1.client_data & 0xFFu) == 1u);
        assert((DADA_HFI_PROP_BARRIER_TAG & 0xFFu) == 0u);

        /* Run 19: the full property batch + barrier must fit in an empty CMD queue in one go */
        {
            uint8_t *shm = (uint8_t *)aligned_alloc(4096u, DADA_HFI_SHARED_TOTAL_BYTES);
            assert(shm);
            assert(DadaHfiInitSharedRegion(shm, DADA_HFI_SHARED_TOTAL_BYTES, 0xA0000000u, NULL) == 0);
            DADA_HFI_PKT_SET_DEBUG_CFG dbgp = {0};
            DADA_HFI_PKT_SET_UBWC_CFG_EX ub = {0};
            DadaHfiBuildSetDebugCfg(&dbgp, DADA_HFI_DEBUG_LVL_ALL, DADA_HFI_DEBUG_MODE_QUEUE);
            DadaHfiBuildSetUbwcCfgEx(&ub, 0u, 0u, 1u, 2u, 3u, 4u);
            assert(DadaHfiQueueWrite(shm, DADA_HFI_Q_CMD_INDEX, &dbgp, sizeof(dbgp)) == 0);
            assert(DadaHfiQueueWrite(shm, DADA_HFI_Q_CMD_INDEX, &mem_pkt, sizeof(mem_pkt)) == 0);
            assert(DadaHfiQueueWrite(shm, DADA_HFI_Q_CMD_INDEX, &pc_ipe, sizeof(pc_ipe)) == 0);
            assert(DadaHfiQueueWrite(shm, DADA_HFI_Q_CMD_INDEX, &ub, sizeof(ub)) == 0);
            assert(DadaHfiQueueWrite(shm, DADA_HFI_Q_CMD_INDEX, &bar0, sizeof(bar0)) == 0);
            /* Barrier must be the last packet: read back in FIFO order */
            uint8_t rb[256];
            uint32_t got = 0u, last_type = 0u, n = 0u;
            while (DadaHfiQueueRead(shm, DADA_HFI_Q_CMD_INDEX, rb, sizeof(rb), &got) == 0) {
                last_type = *(const uint32_t *)(rb + 4u);
                n++;
            }
            assert(n == 5u && last_type == DADA_HFI_CMD_SYS_PING);
            free(shm);
        }
    }

    /* 2. _ImageInfo.ubwcVersion at +0x1C (reserved_1c[0]) & ubwcBwLimit (+0x24 = reserved_1c[2]) == 0 */
    {
        DADA_OFE_CONFIG_IO *cfg = (DADA_OFE_CONFIG_IO *)malloc(sizeof(*cfg));
        DADA_OFE_FRAME_PROCESS *fp = (DADA_OFE_FRAME_PROCESS *)malloc(sizeof(*fp));
        uint8_t *slout = (uint8_t *)malloc(DADA_OFE_SHMEM_SLOUT_BYTES);
        assert(cfg && fp && slout);

        /* Linear formats -> ubwcVersion = 0, ubwcBwLimit = 0 */
        assert(DadaHfiBuildOfeConfigIo(cfg, 2560u, 1920u,
                                       DADA_OFE_IN_PORT_FE0, DADA_OFE_FMT_MIPI_10, 0u,
                                       DADA_OFE_OUT_PORT_VIDEO_FULL, DADA_OFE_FMT_LINEAR_NV12, 1ULL) == 0);
        assert(cfg->in_images[0][0].reserved_1c[0] == 0u && cfg->in_images[0][0].reserved_1c[2] == 0u);
        assert(cfg->out_images[0][0].reserved_1c[0] == 0u && cfg->out_images[0][0].reserved_1c[2] == 0u);

        /* UBWC formats -> ubwcVersion = 4 at reserved_1c[0] (+0x1C), ubwcBwLimit = 0 at reserved_1c[2] (+0x24) */
        assert(DadaHfiBuildOfeConfigIo(cfg, 2560u, 1920u,
                                       DADA_OFE_IN_PORT_FE0, DADA_OFE_FMT_UBWC_TP_10, 0u,
                                       DADA_OFE_OUT_PORT_VIDEO_FULL, DADA_OFE_FMT_UBWC_NV_12, 2ULL) == 0);
        assert(cfg->in_images[0][0].reserved_1c[0] == 4u && cfg->in_images[0][0].reserved_1c[2] == 0u);
        assert(cfg->out_images[0][0].reserved_1c[0] == 4u && cfg->out_images[0][0].reserved_1c[2] == 0u);
        assert(DadaHfiBuildOfeSlout(slout, DADA_OFE_SHMEM_SLOUT_BYTES, 2560u, 1920u,
                                    DADA_OFE_OUT_PORT_VIDEO_FULL, 0u) == 0);
        assert(DadaHfiBuildOfeFrameProcess(fp, 1u, DADA_OFE_IN_PORT_FE0, 0x80000000u,
                                           DADA_OFE_OUT_PORT_VIDEO_FULL, 0x81000000u, 0x81500000u,
                                           0x901A0000u, DADA_OFE_SHMEM_SLOUT_BYTES,
                                           0x90200000u, DADA_ISP_CDM_BUF_BYTES) == 0);
        assert(fp->max_num_cores == 0u); /* domainId = 0 (non-secure) */
        assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                       DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == 0);
        /* Corrupting reserved_1c[0] or reserved_1c[2] must be caught by validator */
        cfg->in_images[0][0].reserved_1c[0] = 0u;
        assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                       DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == -5);
        cfg->in_images[0][0].reserved_1c[0] = 4u;
        cfg->out_images[0][0].reserved_1c[2] = 4u;
        assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                       DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == -6);
        free(cfg);
        free(fp);
        free(slout);
    }

    /* 3. DWARF-verified IPE0 IQ, Geo (_IcaPassParameters), and SLOUT (30..336px lineBufferSize + p0-relative offsets) */
    {
        static const struct {
            uint32_t in_w, in_h, out_w, out_h;
            uint32_t exp_stripes;
            int16_t  exp_zoom;
        } k_ipe_cases[] = {
            {   64u,   64u,   64u,   64u,  1u, 0 }, /* Min 1-stripe */
            {  336u,  240u,  336u,  240u,  1u, 0 }, /* Max 1-stripe (exact lineBufferSize) */
            {  338u,  240u,  338u,  240u,  2u, 0 }, /* Min 2-stripe boundary */
            { 2560u, 1920u, 2560u, 1920u,  8u, 0 }, /* 1:1 Wide preview */
            { 3264u, 2448u, 3264u, 2448u, 10u, 0 }, /* 1:1 Front preview */
            { 3840u, 2160u, 3840u, 2160u, 12u, 0 }, /* 1:1 4K */
            { 3456u, 2160u, 3840u, 2160u, 12u, 1 }, /* 4K60 ICA upscale (Ultra S5KJN1) */
            { 3264u, 1836u, 3840u, 2160u, 12u, 1 }, /* 4K60 ICA upscale (Front OV32B40) */
            { 4096u, 2560u, 3840u, 2160u, 12u, 1 }, /* 4K60 ICA downscale (Wide/Tele) */
            { 6528u, 4896u, 6528u, 4896u, 20u, 0 }, /* 32MP Front multi-stripe (< 64 KiB) */
            { 7680u, 4320u, 7680u, 4320u, 24u, 0 }, /* 8K30 Wide multi-stripe (ceil(7680/328) = 24) */
            { 8160u, 6144u, 8160u, 6144u, 25u, 0 }, /* 50MP Ultra multi-stripe */
            { 8192u, 6144u, 8192u, 6144u, 25u, 0 }, /* 50MP Wide/Tele multi-stripe */
        };
        uint8_t *iq = (uint8_t *)malloc(DADA_IPE_SHMEM_IQ_BYTES);
        uint8_t *sl = (uint8_t *)malloc(DADA_IPE_SHMEM_SLOUT_BYTES);
        DADA_IPE_FRAME_PROCESS *fp = (DADA_IPE_FRAME_PROCESS *)malloc(sizeof(*fp));
        DADA_IPE_CONFIG_IO *cfg = (DADA_IPE_CONFIG_IO *)malloc(sizeof(*cfg));
        assert(iq && sl && fp && cfg);

        for (size_t i = 0; i < sizeof(k_ipe_cases) / sizeof(k_ipe_cases[0]); i++) {
            const uint32_t iw = k_ipe_cases[i].in_w, ih = k_ipe_cases[i].in_h;
            const uint32_t ow = k_ipe_cases[i].out_w, oh = k_ipe_cases[i].out_h;
            uint32_t cx = 0u, cy = 0u, cw = 0u, ch = 0u;
            DadaHfiComputeAspectCrop(iw, ih, ow, oh, &cx, &cy, &cw, &ch);

            assert(DadaHfiBuildIpeConfigIoScaled(cfg, iw, ih, ow, oh, DADA_IPE_IMG_OUT_DISPLAY, 1u, 0x55ULL) == 0);
            assert(cfg->cmd_data.mux_mode == 0u);
            assert(cfg->cmd_data.images[DADA_IPE_IMG_IN_FULL].reserved_1c[0] == 0u);
            assert(cfg->cmd_data.images[DADA_IPE_IMG_IN_FULL].reserved_1c[2] == 0u);

            assert(DadaHfiBuildIpeIqSettings(iq, DADA_IPE_SHMEM_IQ_BYTES, iw, ih, ow, oh) == 0);
            /* Verify _IcaParameters.zoomWindow / ifeZoomWindow / virtualMarginWindow / clamp / useGeoLibOutput */
            uint32_t zw_fw = 0u, zw_fh = 0u, zw_ww = 0u, zw_wh = 0u, y_im = 0u;
            int32_t zw_l = -1, zw_t = -1;
            uint32_t ife_fw = 0u, vm_fw = 0u, lmc_probe = 99u;
            uint32_t v_cmax = 0u, d_cmax = 0u, use_geo = 99u;
            memcpy(&zw_fw, iq + 0x000u, 4u); memcpy(&zw_fh, iq + 0x004u, 4u);
            memcpy(&zw_l,  iq + 0x008u, 4u); memcpy(&zw_t,  iq + 0x00Cu, 4u);
            memcpy(&zw_ww, iq + 0x010u, 4u); memcpy(&zw_wh, iq + 0x014u, 4u);
            memcpy(&ife_fw, iq + 0x01Cu, 4u); memcpy(&vm_fw, iq + 0x038u, 4u);
            memcpy(&y_im, iq + 0x054u, 4u);
            memcpy(&lmc_probe, iq + 0x1B4u, 4u); /* MUST NOT clobber ica1Parameters.lmcPass[0] */
            memcpy(&v_cmax, iq + 0x0F04u, 4u); memcpy(&d_cmax, iq + 0x0F14u, 4u);
            memcpy(&use_geo, iq + 0x12A8u, 4u);
            assert(zw_fw == iw && zw_fh == ih && zw_l == 0 && zw_t == 0);
            assert(zw_ww == iw && zw_wh == ih && ife_fw == iw && vm_fw == iw);
            assert(memcmp(iq + 0x000u, iq + 0x01Cu, 0x1Cu) == 0);
            assert(y_im == 1u && lmc_probe == 0u && v_cmax == 255u && d_cmax == 255u && use_geo == 0u);

            assert(DadaHfiBuildIpeFrameProcess(fp, 1u, 0x80000000u, 0x81000000u,
                                               DADA_IPE_IMG_OUT_DISPLAY, 0x82000000u, 0x83000000u,
                                               0x90170000u, 0x90180000u, 0x84000000u, DADA_ISP_CDM_BUF_BYTES, 1ULL) == 0);
            assert(DadaHfiSetIpeIcaGeo(fp, iw, ih, cx, cy, cw, ch, ow, oh) == 0);
            const uint8_t *geo = fp->cmd_data.frame_sets[0].ica_geo_params;
            uint32_t g_in_w = 0u, g_in_h = 0u, g_sh = 0u, g_vw = 0u, g_vh = 0u;
            uint32_t g_o2vx = 0u, g_v2ix = 0u, g_out_w = 0u, g_out_h = 0u;
            memcpy(&g_in_w,  geo + 0x000u, 4u);
            memcpy(&g_in_h,  geo + 0x004u, 4u);
            memcpy(&g_sh,    geo + 0x008u, 4u);
            memcpy(&g_vw,    geo + 0x00Cu, 4u);
            memcpy(&g_vh,    geo + 0x010u, 4u);
            memcpy(&g_o2vx,  geo + 0x01Cu, 4u);
            memcpy(&g_v2ix,  geo + 0x02Cu, 4u);
            memcpy(&g_out_w, geo + 0x040u, 4u);
            memcpy(&g_out_h, geo + 0x044u, 4u);
            assert(g_in_w == iw - 1u && g_in_h == ih - 1u);
            assert(g_sh == oh - 1u && g_vw == ow - 1u && g_vh == oh - 1u);
            assert(g_out_w == ow && g_out_h == oh);
            if (cw == ow) {
                assert(g_o2vx == 0x10000u && g_v2ix == 0x10000u);
            } else if (ow > cw) {
                assert(g_o2vx < 0x10000u && g_v2ix > 0x10000u);
            } else {
                assert(g_o2vx > 0x10000u && g_v2ix < 0x10000u);
            }
            /* Verify bytes past ica1[0] (+0x4C..+0x25F) remain cleanly zeroed (no ica2[1] clobber!) */
            for (uint32_t b = 0x4Cu; b < DADA_IPE_ICA_GEO_PARAMS_BYTES; b++) {
                assert(geo[b] == 0u);
            }

            assert(DadaHfiBuildIpeSloutScaled(sl, DADA_IPE_SHMEM_SLOUT_BYTES,
                                              iw, ih, ow, oh, DADA_IPE_STRIPE_PORT_DISP_OUT) == 0);
            const DADA_IPE_SLOUT_MULTI_FRAME *mf = (const DADA_IPE_SLOUT_MULTI_FRAME *)sl;
            const uint8_t *p0_raw = (const uint8_t *)&mf->frame.passes[0];
            const DADA_IPE_SLOUT_STRIPE *st = (const DADA_IPE_SLOUT_STRIPE *)(sl + sizeof(*mf));
            assert(mf->num_stripes_used == k_ipe_cases[i].exp_stripes);
            assert(mf->frame.passes[0].num_stripes == k_ipe_cases[i].exp_stripes);
            assert(mf->frame.passes[0].formats_array_offset == 0x42u);
            assert(mf->frame.passes[0].stripes_array_offset == 0x33D4u);
            assert((p0_raw - mf->frame.passes[0].formats_array_offset) == (const uint8_t *)&mf->formats[0]);
            assert((p0_raw + mf->frame.passes[0].stripes_array_offset) == (const uint8_t *)st);
            assert(mf->frame.passes[0].line_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][1] == oh - 1u);
            /* Verify pass.zoomWindow[0] (+0x258) */
            int16_t p_zx = -1, p_zy = -1, p_zw = 0, p_zh = 0, p_zen = -1;
            memcpy(&p_zx,  p0_raw + 0x258u + 0u, 2u);
            memcpy(&p_zy,  p0_raw + 0x258u + 2u, 2u);
            memcpy(&p_zw,  p0_raw + 0x258u + 4u, 2u);
            memcpy(&p_zh,  p0_raw + 0x258u + 6u, 2u);
            memcpy(&p_zen, p0_raw + 0x258u + 8u, 2u);
            assert(p_zx == (int16_t)cx && p_zy == (int16_t)cy && p_zw == (int16_t)cw &&
                   p_zh == (int16_t)ch && p_zen == k_ipe_cases[i].exp_zoom);
            /* Verify pass.mndsPass[0] (+0x434) passthrough, chromaUp[0] (+0x34) enabled,
             * and mndsPass[3/4] (DISP_Y passthrough / DISP_C 2x downscale). */
            uint32_t pm_step = 0u, cu_ph = 0u, dc_step = 0u;
            uint16_t pm_en = 99u, pm_ir = 0u, cu_en = 0u, cu_out = 0u, dc_en = 0u;
            memcpy(&pm_step, p0_raw + 0x434u + 0x0Cu, 4u);
            memcpy(&pm_en,   p0_raw + 0x434u + 0x10u, 2u);
            memcpy(&pm_ir,   p0_raw + 0x434u + 0x18u, 2u);
            memcpy(&cu_en,   p0_raw + 0x034u + 0x00u, 2u);
            memcpy(&cu_out,  p0_raw + 0x034u + 0x02u, 2u);
            memcpy(&cu_ph,   p0_raw + 0x034u + 0x08u, 4u);
            memcpy(&dc_step, p0_raw + 0x434u + 4u * 0x2Cu + 0x0Cu, 4u);
            memcpy(&dc_en,   p0_raw + 0x434u + 4u * 0x2Cu + 0x10u, 2u);
            assert(pm_step == 0x00200000u && pm_en == 0u && pm_ir == 3u);
            assert(cu_en == 1u && cu_out == (uint16_t)(oh - 1u) && cu_ph == 0x00180000u);
            assert(dc_step == 0x00400000u && dc_en == 1u);

            /* Verify stripe[s].stripe[MAIN][LEFT/RIGHT], ±4px ChromaUp overlap on MAIN_FETCH,
             * contiguous DISP_OUT ranges, and ChromaUp index_offset/crops within [30, 336]. */
            const uint32_t ns = k_ipe_cases[i].exp_stripes;
            const uint32_t cu_ov = (ns > 1u) ? 4u : 0u;
            uint32_t next_ox = 0u;
            for (uint32_t s = 0u; s < ns; s++) {
                assert(st[s].stripe[0][0] == ((s == 0u) ? 1u : 0u));
                assert(st[s].stripe[0][1] == ((s + 1u == ns) ? 1u : 0u));
                assert(st[s].pixel_range[DADA_IPE_STRIPE_PORT_DISP_OUT][0] == next_ox);
                const uint32_t ox_end = (uint32_t)st[s].pixel_range[DADA_IPE_STRIPE_PORT_DISP_OUT][1];
                const uint32_t ow_s = ox_end - next_ox + 1u;
                const uint32_t exp_mf0 = (s == 0u) ? 0u : (next_ox - cu_ov);
                const uint32_t exp_mf1 = (s + 1u == ns) ? (ow - 1u) : (ox_end + cu_ov);
                const uint32_t mf_w = exp_mf1 - exp_mf0 + 1u;
                assert(st[s].pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][0] == exp_mf0);
                assert(st[s].pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][1] == exp_mf1);
                assert(mf_w >= DADA_IPE_MIN_STRIPE_WIDTH && mf_w <= DADA_IPE_MAX_STRIPE_WIDTH);
                assert(ow_s >= DADA_IPE_MIN_STRIPE_WIDTH && (ow_s & 1u) == 0u);
                const uint8_t *st_raw = (const uint8_t *)&st[s];
                int16_t idx_off = 0, cy_f = -1, cy_l = -1, cc_l = -1;
                memcpy(&idx_off, st_raw + 0x0B0u + 0x34u + 0x04u, 2u);
                memcpy(&cy_f,    st_raw + 0x0B0u + 0x34u + 0x0Cu + 0x04u, 2u);
                memcpy(&cy_l,    st_raw + 0x0B0u + 0x34u + 0x0Cu + 0x06u, 2u);
                memcpy(&cc_l,    st_raw + 0x0B0u + 0x34u + 0x14u + 0x06u, 2u);
                const uint32_t left_pad = next_ox - exp_mf0;
                assert(idx_off == (left_pad != 0u ? 1 : -1));
                assert(cy_f == (int16_t)left_pad && cy_l == (int16_t)(left_pad + ow_s - 1u));
                assert(cc_l == (int16_t)((mf_w / 2u) - 1u));
                next_ox += ow_s;
            }
            assert(next_ox == ow);
        }
        free(iq);
        free(sl);
        free(fp);
        free(cfg);
    }

    /* 4. OFE 448px lineBufferSize striping + active-port vertical chroma MNDS across all key widths */
    {
        static const uint32_t k_ofe_cases[][3] = {
            {   64u,   64u,  1u }, {  448u,  336u,  1u }, {  450u,  336u,  2u },
            { 2560u, 1920u,  6u }, { 3264u, 2448u,  8u }, { 3840u, 2160u,  9u },
            { 4096u, 3072u, 10u }, { 6528u, 4896u, 16u }, { 7680u, 4320u, 18u },
            { 8160u, 6144u, 19u }, { 8192u, 6144u, 19u },
        };
        static const uint32_t k_ports[2] = { DADA_OFE_OUT_PORT_VIDEO_FULL, DADA_OFE_OUT_PORT_DISPLAY_FULL };
        uint8_t *sl = (uint8_t *)malloc(DADA_OFE_SHMEM_SLOUT_BYTES);
        assert(sl != NULL);
        for (size_t i = 0; i < sizeof(k_ofe_cases) / sizeof(k_ofe_cases[0]); i++) {
            const uint32_t w = k_ofe_cases[i][0], h = k_ofe_cases[i][1], exp_ns = k_ofe_cases[i][2];
            for (size_t p = 0; p < 2u; p++) {
                const uint32_t port = k_ports[p];
                const int is_disp = (port == DADA_OFE_OUT_PORT_DISPLAY_FULL);
                assert(DadaHfiBuildOfeSlout(sl, DADA_OFE_SHMEM_SLOUT_BYTES, w, h, port, 0u) == 0);
                int16_t ns = 0;
                uint16_t vcd_en = 99u, pre_vc_en = 0u, pre_dc_en = 0u;
                uint32_t vm_vc_step = 0u, vm_dc_step = 0u;
                uint16_t vm_vc_en = 99u, vm_vc_in = 0u, vm_vc_out = 0u, vm_vc_ir = 0u;
                uint16_t vm_dc_en = 99u, vm_dc_in = 0u, vm_dc_out = 0u, vm_dc_ir = 0u;
                memcpy(&ns,         sl + 1460u, 2u);
                memcpy(&pre_vc_en,  sl + 0x058u + 0x0CAu, 2u);
                memcpy(&pre_dc_en,  sl + 0x058u + 0x0DAu, 2u);
                memcpy(&vcd_en,     sl + 0x1B8u + 0x078u + 0x08u, 2u);
                memcpy(&vm_vc_step, sl + 0x1B8u + 0x0F4u + 0x04u, 4u);
                memcpy(&vm_vc_en,   sl + 0x1B8u + 0x0F4u + 0x08u, 2u);
                memcpy(&vm_vc_in,   sl + 0x1B8u + 0x0F4u + 0x0Au, 2u);
                memcpy(&vm_vc_out,  sl + 0x1B8u + 0x0F4u + 0x0Cu, 2u);
                memcpy(&vm_vc_ir,   sl + 0x1B8u + 0x0F4u + 0x10u, 2u);
                memcpy(&vm_dc_step, sl + 0x1B8u + 0x134u + 0x04u, 4u);
                memcpy(&vm_dc_en,   sl + 0x1B8u + 0x134u + 0x08u, 2u);
                memcpy(&vm_dc_in,   sl + 0x1B8u + 0x134u + 0x0Au, 2u);
                memcpy(&vm_dc_out,  sl + 0x1B8u + 0x134u + 0x0Cu, 2u);
                memcpy(&vm_dc_ir,   sl + 0x1B8u + 0x134u + 0x10u, 2u);
                assert((uint32_t)ns == exp_ns);
                assert(vcd_en == 1u);
                uint16_t vcu_en = 0u, vcu_out = 0u;
                int16_t vcu_idx = 0;
                memcpy(&vcu_en,  sl + 0x1B8u + 0x098u + 0x00u, 2u);
                memcpy(&vcu_out, sl + 0x1B8u + 0x098u + 0x02u, 2u);
                memcpy(&vcu_idx, sl + 0x1B8u + 0x098u + 0x04u, 2u);
                assert(vcu_en == 1u && vcu_out == (uint16_t)(h - 1u) && vcu_idx == -1);
                if (is_disp) {
                    assert(pre_vc_en == 0u && pre_dc_en == 1u);
                    assert(vm_vc_en == 0u && vm_vc_step == 0u && vm_vc_in == 0u && vm_vc_out == 0u);
                    assert(vm_dc_en == 1u && vm_dc_step == 0x00400000u && vm_dc_in == h && vm_dc_out == h / 2u && vm_dc_ir == 3u);
                } else {
                    assert(pre_vc_en == 1u && pre_dc_en == 0u);
                    assert(vm_vc_en == 1u && vm_vc_step == 0x00400000u && vm_vc_in == h && vm_vc_out == h / 2u && vm_vc_ir == 3u);
                    assert(vm_dc_en == 0u && vm_dc_step == 0u && vm_dc_in == 0u && vm_dc_out == 0u);
                }
                const uint32_t we_off = is_disp ? 0x034u : 0x02Cu;
                uint32_t next_x = 0u;
                for (uint32_t s = 0u; s < exp_ns; s++) {
                    const uint32_t base = DADA_OFE_SLOUT_STRIPE_OFFSET + s * DADA_OFE_SLOUT_STRIPE_STRIDE;
                    uint32_t fe0 = 0u, fe1 = 0u, we0 = 0u, we1 = 0u;
                    uint16_t hc_en = 99u, hm_in = 0u, hm_out = 0u;
                    memcpy(&fe0, sl + base + 0x004u, 4u);
                    memcpy(&fe1, sl + base + 0x008u, 4u);
                    memcpy(&we0, sl + base + we_off, 4u);
                    memcpy(&we1, sl + base + we_off + 4u, 4u);
                    assert(we0 == next_x && we1 > we0);
                    const uint32_t ws = we1 - we0 + 1u;
                    const uint32_t fe_ws = fe1 - fe0 + 1u;
                    const uint32_t ov = (exp_ns > 1u) ? 8u : 0u;
                    assert(fe0 == ((s == 0u) ? 0u : (we0 - ov)));
                    assert(fe1 == ((s + 1u == exp_ns) ? (w - 1u) : (we1 + ov)));
                    assert(fe_ws <= DADA_OFE_MAX_STRIPE_WIDTH && (ws & 1u) == 0u);
                    memcpy(&hc_en,  sl + base + 0x1B4u + 0x0F4u + 0x08u, 2u);
                    memcpy(&hm_in,  sl + base + 0x1B4u + 0x0F4u + 0x0Au, 2u);
                    memcpy(&hm_out, sl + base + 0x1B4u + 0x0F4u + 0x0Cu, 2u);
                    assert(hc_en == !is_disp && hm_in == (is_disp ? 0u : ws) && hm_out == (is_disp ? 0u : ws / 2u));
                    uint16_t disp_en = 0u, disp_in = 0u, disp_out = 0u;
                    uint32_t active_phase = 0u, inactive_phase = 0u;
                    memcpy(&disp_en,  sl + base + 0x1B4u + 0x134u + 0x08u, 2u);
                    memcpy(&disp_in,  sl + base + 0x1B4u + 0x134u + 0x0Au, 2u);
                    memcpy(&disp_out, sl + base + 0x1B4u + 0x134u + 0x0Cu, 2u);
                    memcpy(&active_phase,   sl + base + 0x1B4u + (is_disp ? 0x134u : 0x0F4u) + 4u, 4u);
                    memcpy(&inactive_phase, sl + base + 0x1B4u + (is_disp ? 0x0F4u : 0x134u) + 4u, 4u);
                    assert(disp_en == is_disp && disp_in == (is_disp ? ws : 0u) && disp_out == (is_disp ? ws / 2u : 0u));
                    assert(active_phase == 0x00400000u && inactive_phase == 0u);
                    next_x += ws;
                }
                assert(next_x == w);
            }
        }
        free(sl);
    }
}

static void test_host_cdm_program(void) {
    /* 1. Exact CDM_BASE_LENGHT LEN encoding ((payload_bytes - 1) << 12) */
    assert(DadaHfiEncodeCdmBaseLength(0u) == 0u);
    assert(DadaHfiEncodeCdmBaseLength(3u) == 0u);
    assert(DadaHfiEncodeCdmBaseLength(5u) == 0u);
    assert(DadaHfiEncodeCdmBaseLength(0x100004u) == 0u);
    assert(DadaHfiEncodeCdmBaseLength(36u) == ((36u - 1u) << 12u)); /* matches ofe_bl.bin 0x05000023 */
    assert(DadaHfiEncodeCdmBaseLength(220u) == ((220u - 1u) << 12u));

    /* 2. Stage OFE IQSettings [0x0000..0x028F] + host CDM [0x1000..0x2000) in single 64 KiB AUX slot */
    uint8_t *aux = (uint8_t *)calloc(1u, DADA_OFE_SHMEM_AUX_BYTES);
    uint8_t *slout = (uint8_t *)calloc(1u, DADA_OFE_SHMEM_SLOUT_BYTES);
    DADA_OFE_CONFIG_IO *cfg = (DADA_OFE_CONFIG_IO *)calloc(1u, sizeof(*cfg));
    DADA_OFE_FRAME_PROCESS *fp = (DADA_OFE_FRAME_PROCESS *)calloc(1u, sizeof(*fp));
    assert(aux != NULL && slout != NULL && cfg != NULL && fp != NULL);

    const uint32_t iq_iova = 0x901B0000u;
    const uint32_t cdm_prog_iova = iq_iova + DADA_OFE_HOST_CDM_IN_IQ_OFF;

    static const struct {
        uint32_t out_fmt;
        uint32_t exp_clamp_iq;
        uint32_t exp_clamp_msb;
    } k_fmts[2] = {
        { DADA_OFE_FMT_LINEAR_NV12, 1023u, 255u << 6u },
        { DADA_OFE_FMT_LINEAR_P010, 1023u, 1023u << 4u },
    };

    for (size_t k = 0; k < 2u; k++) {
        assert(DadaHfiBuildOfeConfigIo(cfg, 320u, 240u,
                                       DADA_OFE_IN_PORT_FE0, DADA_OFE_FMT_MIPI_10, 0u,
                                       DADA_OFE_OUT_PORT_VIDEO_FULL, k_fmts[k].out_fmt, 0x77ULL) == 0);
        assert(DadaHfiBuildOfeSlout(slout, DADA_OFE_SHMEM_SLOUT_BYTES, 320u, 240u,
                                    DADA_OFE_OUT_PORT_VIDEO_FULL, DADA_ISP_OFE_FLAG_SYNTHETIC |
                                    DADA_ISP_OFE_FLAG_HOST_CDM) == 0);
        assert(DadaHfiBuildOfeIqSettings(aux, DADA_OFE_SHMEM_AUX_BYTES,
                                         DADA_OFE_FMT_MIPI_10, DADA_OFE_OUT_PORT_VIDEO_FULL,
                                         k_fmts[k].out_fmt) == 0);

        uint32_t arr_bytes = 0u, tot_bytes = 0u;
        assert(DadaHfiBuildOfeHostCdm(aux + DADA_OFE_HOST_CDM_IN_IQ_OFF,
                                      DADA_OFE_HOST_CDM_TOTAL_BYTES,
                                      cdm_prog_iova,
                                      DADA_OFE_OUT_PORT_VIDEO_FULL,
                                      k_fmts[k].out_fmt,
                                      &arr_bytes, &tot_bytes) == 0);
        assert(arr_bytes == sizeof(DADA_HFI_CDM_PROGRAM_ARRAY));
        assert(tot_bytes == DADA_OFE_HOST_CDM_PAYLOAD_OFF + 4u + 21u * 8u);

        /* Verify IQSettings at +0x0000..+0x028F has MUX_ANR_SRC_SEL + Demosaic + YUV_CSTR2Y enabled */
        uint32_t top0 = 0u, xform = 99u, demosaic = 0u, hdr_r2y = 99u, hdr_y2r = 99u, luma_max = 0u;
        memcpy(&top0,     aux + 0x000u, 4u);
        memcpy(&xform,    aux + 0x01Cu, 4u);
        memcpy(&demosaic, aux + 0x0DCu, 4u);
        memcpy(&hdr_r2y,  aux + 0x0FCu, 4u);
        memcpy(&hdr_y2r,  aux + 0x108u, 4u);
        memcpy(&luma_max, aux + 0x144u, 4u);
        assert((top0 & 0x1Fu) == DADA_OFE_TOP_FE0_MODE_RAW);
        assert((top0 & DADA_OFE_TOP_CFG0_MUX_ANR_SRC_SEL) == DADA_OFE_TOP_CFG0_MUX_ANR_SRC_SEL);
        assert(xform == 1u && demosaic == 0x00004001u && hdr_r2y == 0u && hdr_y2r == 0u &&
               luma_max == k_fmts[k].exp_clamp_iq);
        DadaHfiApplyOfeIqDiag(aux, DADA_ISP_OFE_FLAG_HOST_CDM);
        memcpy(&xform, aux + 0x01Cu, 4u);
        assert(xform == 1u);

        /* Verify _CDMProgramArray at +0x1000 */
        DADA_HFI_CDM_PROGRAM_ARRAY arr;
        memcpy(&arr, aux + DADA_OFE_HOST_CDM_IN_IQ_OFF, sizeof(arr));
        assert(arr.allocator == 0u);
        assert(arr.num_programs == 1u);
        assert(arr.programs[0].base == cdm_prog_iova + DADA_OFE_HOST_CDM_PAYLOAD_OFF);
        assert(arr.programs[0].len_and_reserved == (((4u + 21u * 8u) - 1u) << 12u));
        assert(arr.programs[0].program_type == DADA_HFI_CDM_PROG_TYPE_GENERIC);
        assert(arr.programs[0].uid == 0u);
        assert(arr.programs[0].has_single_reg == 0u);
        assert(arr.programs[0].buf_alloc_internally == 0u);

        /* Verify CDM 1.1 REG_RANDOM packet at +0x1040 (18 YUV_CSTR2Y + 3 Demosaic) */
        const uint8_t *pkt = aux + DADA_OFE_HOST_CDM_IN_IQ_OFF + DADA_OFE_HOST_CDM_PAYLOAD_OFF;
        uint32_t hdr_w = 0u;
        memcpy(&hdr_w, pkt, 4u);
        assert(hdr_w == ((DADA_CDM_CMD_REG_RANDOM << 24u) | 21u));

        uint32_t r0 = 0u, v0 = 0u, r_last = 0u, v_last = 0u, r_cboff = 0u, v_cboff = 0u, r_cbin = 0u, v_cbin = 0u;
        uint32_t r_dem0 = 0u, v_dem0 = 0u, r_dem2 = 0u, v_dem2 = 0u;
        memcpy(&r0,      pkt + 4u, 4u);             memcpy(&v0,      pkt + 8u, 4u);
        memcpy(&r_cboff, pkt + 4u + 8u * 8u, 4u);   memcpy(&v_cboff, pkt + 8u + 8u * 8u, 4u);
        memcpy(&r_cbin,  pkt + 4u + 9u * 8u, 4u);   memcpy(&v_cbin,  pkt + 8u + 9u * 8u, 4u);
        memcpy(&r_last,  pkt + 4u + 17u * 8u, 4u);  memcpy(&v_last,  pkt + 8u + 17u * 8u, 4u);
        memcpy(&r_dem0,  pkt + 4u + 18u * 8u, 4u);  memcpy(&v_dem0,  pkt + 8u + 18u * 8u, 4u);
        memcpy(&r_dem2,  pkt + 4u + 20u * 8u, 4u);  memcpy(&v_dem2,  pkt + 8u + 20u * 8u, 4u);
        assert(r0 == DADA_OFE_REG_MAIN_COLOR_XFORM_BASE + 0x08u && v0 == (601u | (117u << 16u)));
        assert(r_cboff == DADA_OFE_REG_MAIN_COLOR_XFORM_BASE + 0x28u && v_cboff == 2048u);
        assert(r_cbin == DADA_OFE_REG_MAIN_COLOR_XFORM_BASE + 0x2Cu && v_cbin == 0u);
        assert(r_last == DADA_OFE_REG_MAIN_COLOR_XFORM_BASE + 0x4Cu && v_last == 4095u);
        assert(r_dem0 == DADA_OFE_REG_ANCHOR_DEMOSAIC_BASE + 0x08u && v_dem0 == 0x80u);
        assert(r_dem2 == DADA_OFE_REG_ANCHOR_DEMOSAIC_BASE + 0x14u && v_dem2 == 0x66u);

        /* Verify DISPLAY_FULL also builds the 21-dword Host CDM program */
        uint32_t disp_arr = 0u, disp_tot = 0u;
        uint8_t disp_cdm[512] = {0};
        assert(DadaHfiBuildOfeHostCdm(disp_cdm, sizeof(disp_cdm), cdm_prog_iova,
                                      DADA_OFE_OUT_PORT_DISPLAY_FULL, k_fmts[k].out_fmt,
                                      &disp_arr, &disp_tot) == 0);
        assert(disp_arr == sizeof(DADA_HFI_CDM_PROGRAM_ARRAY) &&
               disp_tot == DADA_OFE_HOST_CDM_PAYLOAD_OFF + 4u + 21u * 8u);

        /* Wire into DADA_OFE_FRAME_PROCESS and validate */
        assert(DadaHfiBuildOfeFrameProcess(fp, 1u,
                                           DADA_OFE_IN_PORT_FE0, 0xF2000000u,
                                           DADA_OFE_OUT_PORT_VIDEO_FULL, 0xF2100000u, 0xF2120000u,
                                           0x901A0000u, DADA_OFE_SHMEM_SLOUT_BYTES,
                                           0xF2200000u, DADA_ISP_CDM_BUF_BYTES) == 0);
        assert(DadaHfiSetOfeIqSettings(fp, iq_iova, DADA_OFE_IQ_SETTINGS_BYTES) == 0);
        assert(DadaHfiSetOfeHostCdm(fp, cdm_prog_iova, arr_bytes, tot_bytes) == 0);
        assert(fp->aux0_addr == cdm_prog_iova);
        assert(fp->aux0_size == tot_bytes);
        assert(fp->passes[0].pass_hdr[0] == 0u);
        assert(fp->passes[0].pass_hdr[1] == arr_bytes);
        assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                       DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == 0);

        /* Corrupted host CDM metadata must be rejected by DadaHfiValidateOfeFrame */
        fp->passes[0].pass_hdr[1] = 0x10u;
        assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                       DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == -9);
        assert(DadaHfiSetOfeHostCdm(fp, 0u, 0u, 0u) == 0);
        assert(fp->aux0_addr == 0u && fp->aux0_size == 0u && fp->passes[0].pass_hdr[1] == 0u);
        assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                       DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == 0);
    }

    /* 3. Negative bounds / alignment checks for generic builder & setters */
    DADA_CDM_REG_PAIR bad_pair = { 0x004F62u, 0u }; /* unaligned reg offset */
    DADA_CDM_REG_PAIR good_pair = { DADA_OFE_REG_MAIN_COLOR_XFORM_BASE, 0u };
    uint8_t tiny[32] = {0};
    assert(DadaHfiBuildCdmRegRandomProgram(aux, DADA_OFE_HOST_CDM_TOTAL_BYTES, cdm_prog_iova,
                                           DADA_HFI_CDM_PROG_TYPE_GENERIC, &bad_pair, 1u, NULL, NULL) == -5);
    assert(DadaHfiBuildCdmRegRandomProgram(tiny, sizeof(tiny), cdm_prog_iova,
                                           DADA_HFI_CDM_PROG_TYPE_GENERIC, &good_pair, 1u, NULL, NULL) == -3);
    assert(DadaHfiBuildCdmRegRandomProgram(aux, DADA_OFE_HOST_CDM_TOTAL_BYTES, cdm_prog_iova | 2u,
                                           DADA_HFI_CDM_PROG_TYPE_GENERIC, &good_pair, 1u, NULL, NULL) == -2);
    assert(DadaHfiSetOfeHostCdm(fp, cdm_prog_iova | 1u, 0x20u, 0x100u) == -2);
    assert(DadaHfiSetOfeHostCdm(fp, cdm_prog_iova, 0x10u, 0x100u) == -3);

    /* 4. IPE0 host CDM setter & clear */
    DADA_IPE_FRAME_PROCESS *ipe_fp = (DADA_IPE_FRAME_PROCESS *)calloc(1u, sizeof(*ipe_fp));
    assert(ipe_fp != NULL);
    assert(DadaHfiSetIpeHostCdm(ipe_fp, 0x90151000u, 0x00u, 0x80u) == 0);
    assert(ipe_fp->cmd_data.cdm_program_array[0] == 0x90151000u);
    assert(ipe_fp->cmd_data.cdm_program_array[1] == 0x00u);
    assert(ipe_fp->cmd_data.cdm_program_array[2] == 0x80u);
    assert(DadaHfiSetIpeHostCdm(ipe_fp, 0x90151002u, 0x00u, 0x80u) == -2);
    assert(DadaHfiSetIpeHostCdm(ipe_fp, 0u, 0u, 0u) == 0);
    assert(ipe_fp->cmd_data.cdm_program_array[0] == 0u && ipe_fp->cmd_data.cdm_program_array[2] == 0u);

    free(ipe_fp);
    free(fp);
    free(cfg);
    free(slout);
    free(aux);
}

static void test_dsr2_blob_manifest_coverage(void) {
    /* Verify every standard mode across all 4 lenses maps strictly to the 17-blob DSR2 set */
    static const struct {
        uint32_t lens;
        uint32_t w;
        uint32_t h;
        uint32_t fps;
        const char *prefix;
    } k_standard_modes[] = {
        /* 0: Wide (OVX9100) */
        { DADA_LENS_WIDE,   0u,    0u,    0u,  "ovx9100_" },
        { DADA_LENS_WIDE,   2560u, 1920u, 30u, "ovx9100_" },
        { DADA_LENS_WIDE,   3840u, 2160u, 30u, "ovx9100_" },
        { DADA_LENS_WIDE,   4096u, 2304u, 30u, "ovx9100_" },
        { DADA_LENS_WIDE,   3840u, 2160u, 60u, "ovx9100_" },
        { DADA_LENS_WIDE,   4096u, 2304u, 60u, "ovx9100_" },
        { DADA_LENS_WIDE,   4096u, 2560u, 60u, "ovx9100_" },
        { DADA_LENS_WIDE,   7680u, 4320u, 30u, "ovx9100_" },
        { DADA_LENS_WIDE,   8192u, 6144u, 30u, "ovx9100_" },
        { DADA_LENS_WIDE,   8192u, 6144u, 12u, "ovx9100_" },
        /* 1: Tele 3x (S5KJN5) */
        { DADA_LENS_TELE3X, 0u,    0u,    0u,  "s5kjn5_" },
        { DADA_LENS_TELE3X, 2048u, 1536u, 30u, "s5kjn5_" },
        { DADA_LENS_TELE3X, 3840u, 2160u, 30u, "s5kjn5_" },
        { DADA_LENS_TELE3X, 3840u, 2160u, 60u, "s5kjn5_" },
        { DADA_LENS_TELE3X, 4096u, 2560u, 60u, "s5kjn5_" },
        { DADA_LENS_TELE3X, 4096u, 3072u, 30u, "s5kjn5_" },
        { DADA_LENS_TELE3X, 8192u, 6144u, 15u, "s5kjn5_" },
        /* 2: Ultra (S5KJN1) */
        { DADA_LENS_ULTRA,  0u,    0u,    0u,  "s5kjn1_" },
        { DADA_LENS_ULTRA,  2048u, 1536u, 30u, "s5kjn1_" },
        { DADA_LENS_ULTRA,  2560u, 1920u, 30u, "s5kjn1_" },
        { DADA_LENS_ULTRA,  4080u, 3072u, 30u, "s5kjn1_" },
        { DADA_LENS_ULTRA,  3840u, 2160u, 30u, "s5kjn1_" },
        { DADA_LENS_ULTRA,  3456u, 2160u, 30u, "s5kjn1_" },
        { DADA_LENS_ULTRA,  3456u, 2160u, 60u, "s5kjn1_" },
        { DADA_LENS_ULTRA,  3840u, 2160u, 60u, "s5kjn1_" },
        { DADA_LENS_ULTRA,  8160u, 6144u, 10u, "s5kjn1_" },
        /* 3: Front (OV32B40) */
        { DADA_LENS_FRONT,  0u,    0u,    0u,  "ov32b40_" },
        { DADA_LENS_FRONT,  1632u, 1224u, 30u, "ov32b40_" },
        { DADA_LENS_FRONT,  1632u, 1224u, 10u, "ov32b40_" },
        { DADA_LENS_FRONT,  3264u, 2448u, 30u, "ov32b40_" },
        { DADA_LENS_FRONT,  3840u, 2160u, 30u, "ov32b40_" },
        { DADA_LENS_FRONT,  3264u, 1836u, 60u, "ov32b40_" },
        { DADA_LENS_FRONT,  3840u, 2160u, 60u, "ov32b40_" },
        { DADA_LENS_FRONT,  6528u, 4896u, 15u, "ov32b40_" },
    };
    for (size_t i = 0; i < sizeof(k_standard_modes) / sizeof(k_standard_modes[0]); i++) {
        const char *got = DadaSensorGetRegBlobName(k_standard_modes[i].lens, k_standard_modes[i].w,
                                                  k_standard_modes[i].h, k_standard_modes[i].fps);
        if (!got || !is_known_dsr2_blob(got) ||
            strncmp(got, k_standard_modes[i].prefix, strlen(k_standard_modes[i].prefix)) != 0) {
            fprintf(stderr, "FAIL: non-existent or mismatched DSR2 blob for lens=%u %ux%u@%u -> %s\n",
                    k_standard_modes[i].lens, k_standard_modes[i].w, k_standard_modes[i].h,
                    k_standard_modes[i].fps, got ? got : "(null)");
            assert(0);
        }
    }
}

static void test_aaa_ctrl_fps_caps_regression(void) {
    /* 1. All 4 lenses: fps=55..60 must never exceed fps=60 ceiling, and fps=61..120 must be monotonically non-increasing */
    for (uint32_t lens = 0u; lens < DADA_LENS_COUNT; lens++) {
        DADA_3A_LENS_CAPS caps60 = {0};
        assert(Dada3aGetLensCapsForFps(lens, 60u, &caps60) == 0);
        assert(caps60.exp_lines_min <= caps60.exp_lines_max);
        assert(caps60.exp_lines_max <= 1048576u);

        for (uint32_t fps = 55u; fps <= 60u; fps++) {
            DADA_3A_LENS_CAPS caps = {0};
            assert(Dada3aGetLensCapsForFps(lens, fps, &caps) == 0);
            assert(caps.exp_lines_min <= caps.exp_lines_max);
            assert(caps.exp_lines_max <= caps60.exp_lines_max);
        }

        uint32_t prev_max = caps60.exp_lines_max;
        for (uint32_t fps = 61u; fps <= 120u; fps++) {
            DADA_3A_LENS_CAPS caps = {0};
            assert(Dada3aGetLensCapsForFps(lens, fps, &caps) == 0);
            assert(caps.exp_lines_min <= caps.exp_lines_max);
            assert(caps.exp_lines_max <= caps60.exp_lines_max);
            assert(caps.exp_lines_max <= prev_max);
            prev_max = caps.exp_lines_max;
        }
    }

    /* 2. Custom opt_caps with exp_lines_min > 65535u: preserve exp_lines_min <= exp_lines_max across Dada3aConfigureFps */
    DADA_3A_LENS_CAPS opt_caps = {0};
    assert(Dada3aGetDefaultLensCaps(DADA_LENS_WIDE, &opt_caps) == 0);
    opt_caps.exp_lines_min = 100000u;
    opt_caps.exp_lines_max = 200000u;
    opt_caps.exp_lines_default = 150000u;

    DADA_3A_CONTEXT ctx = {0};
    assert(Dada3aInit(&ctx, DADA_LENS_WIDE, &opt_caps, NULL) == 0);
    assert(ctx.caps.exp_lines_min >= 100000u && ctx.caps.exp_lines_min <= ctx.caps.exp_lines_max);
    assert(ctx.caps.exp_lines_max <= 1048576u);

    static const uint32_t k_fps_list[] = { 15u, 30u, 55u, 60u, 120u };
    for (size_t i = 0; i < sizeof(k_fps_list) / sizeof(k_fps_list[0]); i++) {
        assert(Dada3aConfigureFps(&ctx, k_fps_list[i]) == 0);
        assert(ctx.caps.exp_lines_min >= 100000u);
        assert(ctx.caps.exp_lines_max <= 1048576u);
        assert(ctx.caps.exp_lines_min <= ctx.caps.exp_lines_max);
        assert(ctx.caps.exp_lines_default >= ctx.caps.exp_lines_min);
        assert(ctx.caps.exp_lines_default <= ctx.caps.exp_lines_max);
        assert(ctx.out.exp_lines >= ctx.caps.exp_lines_min);
        assert(ctx.out.exp_lines <= ctx.caps.exp_lines_max);
    }
}

static void test_titan980_bus(void) {
    assert(DadaIcpDmaFits(0xA0000000ULL, 0x40000000ULL));
    assert(DadaIcpDmaFits(0xDFE00000ULL, DADA_HFI_SHARED_TOTAL_BYTES));
    assert(!DadaIcpDmaFits(0xDFE00001ULL, DADA_HFI_SHARED_TOTAL_BYTES));
    assert(!DadaIcpDmaFits(0x9FFFFFFFULL, 1));
    assert(!DadaIcpDmaFits(0xE0000000ULL, 1));
    assert(!DadaIcpDmaFits(0xF2000000ULL, DADA_ISP_CDM_BUF_BYTES));
    assert(!DadaIcpDmaFits(0xA0000000ULL, 0));
    assert(!DadaIcpDmaFits(UINT64_MAX, 2));
    assert(!DadaIcpDmaFits(0xA0000000ULL, UINT64_MAX));

    uint32_t perf_mask = 0;
    for (size_t i = 0; i < sizeof(kPerfDomains)/sizeof(kPerfDomains[0]); ++i) {
        uint32_t d = kPerfDomains[i];
        assert(d < DADA_CESTA_BW_DOMAIN && !(perf_mask & (1u << d)));
        perf_mask |= 1u << d;
        assert(DADA_CESTA_VCD_STATUS(d) < 0x5000u);
    }
    assert(perf_mask == 0xC7u && DADA_CESTA_VCD_STATUS(8) == 0x36ECu);
    assert(sizeof(kIcp1AddrTrans)/sizeof(kIcp1AddrTrans[0]) == 8);
    assert(kIcp1AddrTrans[0].Offset == 0x5508 && kIcp1AddrTrans[0].Value == 1);
    for (size_t i = 1; i < 8; ++i)
        assert(kIcp1AddrTrans[i].Offset == 0x5510u + 8u * i);
    assert(sizeof(kNrtQosReference)/sizeof(kNrtQosReference[0]) == 15);
    for (size_t i = 0; i < 15; ++i) {
        uint32_t off = kNrtQosReference[i].Offset;
        assert((off & 3u) == 0 && off < 0x9200u);
        for (size_t j = 0; j < i; ++j) assert(kNrtQosReference[j].Offset != off);
        for (size_t j = 0; j < 8; ++j) assert(kIcp1AddrTrans[j].Offset != off);
    }
}

static void test_r26_config_io_ack_and_nv12_stride_align(void) {
    /* 1. OFE CONFIG_IO ACK parser (0x20 header + _OfeConfigIoDone 0x10) */
    uint8_t ofe_pkt[sizeof(DADA_HFI_PKT_DEV_ASYNC_ACK_HDR) + sizeof(DADA_OFE_CONFIG_IO_DONE)];
    memset(ofe_pkt, 0, sizeof(ofe_pkt));
    DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *ohdr = (DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *)ofe_pkt;
    ohdr->size = (uint32_t)sizeof(ofe_pkt);
    ohdr->packet_type = DADA_HFI_MSG_OFE_ASYNC_CMD_INDIRECT_ACK;
    ohdr->error_type = 0u;
    DADA_OFE_CONFIG_IO_DONE *odone = (DADA_OFE_CONFIG_IO_DONE *)(ofe_pkt + sizeof(*ohdr));
    odone->rc = 0u;
    odone->cdm_buffer_size = 0xC0000u;

    uint32_t err = 99u, rc = 99u, scr = 99u, cdm = 99u;
    assert(DadaHfiParseOfeConfigIoAck(NULL, sizeof(ofe_pkt), &err, &rc, &cdm) == -1);
    assert(DadaHfiParseOfeConfigIoAck(ofe_pkt, (uint32_t)sizeof(*ohdr) - 1u, &err, &rc, &cdm) == -1);
    assert(DadaHfiParseOfeConfigIoAck(ofe_pkt, (uint32_t)sizeof(*ohdr), &err, &rc, &cdm) == 0);
    assert(err == 0u && rc == 0u && cdm == 0u);
    assert(DadaHfiParseOfeConfigIoAck(ofe_pkt, (uint32_t)sizeof(ofe_pkt), &err, &rc, &cdm) == 0);
    assert(err == 0u && rc == 0u && cdm == 0xC0000u);
    ohdr->error_type = 4u;
    odone->rc = 0x000A0001u;
    assert(DadaHfiParseOfeConfigIoAck(ofe_pkt, (uint32_t)sizeof(ofe_pkt), &err, &rc, &cdm) == 0);
    assert(err == 4u && rc == 0x000A0001u && cdm == 0xC0000u);

    /* 2. IPE CONFIG_IO ACK parser (0x20 header + _IpeConfigIoDone header 0x0C) */
    uint8_t ipe_pkt[sizeof(DADA_HFI_PKT_DEV_ASYNC_ACK_HDR) + sizeof(DADA_IPE_CONFIG_IO_DONE_HDR)];
    memset(ipe_pkt, 0, sizeof(ipe_pkt));
    DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *ihdr = (DADA_HFI_PKT_DEV_ASYNC_ACK_HDR *)ipe_pkt;
    ihdr->size = (uint32_t)sizeof(ipe_pkt);
    ihdr->packet_type = DADA_HFI_MSG_IPEBPS_ASYNC_CMD_INDIRECT_ACK;
    ihdr->error_type = 0u;
    DADA_IPE_CONFIG_IO_DONE_HDR *idone = (DADA_IPE_CONFIG_IO_DONE_HDR *)(ipe_pkt + sizeof(*ihdr));
    idone->rc = 0u;
    idone->scratch_mem_size = 0x480000u;
    idone->cdm_buffer_size = 0x120000u;

    assert(DadaHfiParseIpeConfigIoAck(NULL, sizeof(ipe_pkt), &err, &rc, &scr, &cdm) == -1);
    assert(DadaHfiParseIpeConfigIoAck(ipe_pkt, (uint32_t)sizeof(*ihdr) - 1u, &err, &rc, &scr, &cdm) == -1);
    assert(DadaHfiParseIpeConfigIoAck(ipe_pkt, (uint32_t)sizeof(*ihdr) + 4u, &err, &rc, &scr, &cdm) == 0);
    assert(err == 0u && rc == 0u && scr == 0u && cdm == 0u);
    assert(DadaHfiParseIpeConfigIoAck(ipe_pkt, (uint32_t)sizeof(ipe_pkt), &err, &rc, &scr, &cdm) == 0);
    assert(err == 0u && rc == 0u && scr == 0x480000u && cdm == 0x120000u);

    /* 3. LINEAR_NV12 256-byte DMA stride alignment across all non-256-multiple & 256-multiple sensor modes */
    static const struct {
        uint32_t w, h, exp_stride;
    } k_modes[] = {
        { 2560u, 1920u, 2560u }, /* Wide default */
        { 3840u, 2160u, 3840u }, /* 4K */
        { 4096u, 2304u, 4096u }, /* Wide 4K60 native */
        { 7680u, 4320u, 7680u }, /* 8K */
        { 8192u, 6144u, 8192u }, /* Wide/Tele 50MP */
        { 3264u, 1836u, 3328u }, /* Front 4K60 native (1836 % 256 != 0, 3264 % 256 != 0!) */
        { 3264u, 2448u, 3328u }, /* Front 8MP binned */
        { 6528u, 4896u, 6656u }, /* Front 32MP */
        { 1632u, 1224u, 1792u }, /* Front 2MP */
        { 3456u, 2160u, 3584u }, /* Ultra 4K60 native */
        { 8160u, 6144u, 8192u }, /* Ultra 50MP */
        { 1920u, 1080u, 2048u }, /* 1080p */
    };
    assert(DadaHfiNv12DmaStride(0u) == 0u);
    assert(DadaHfiNv12DmaStride(0xFFFF0001u) == 0u);

    DADA_OFE_CONFIG_IO *ocfg = (DADA_OFE_CONFIG_IO *)malloc(sizeof(*ocfg));
    DADA_OFE_FRAME_PROCESS *ofp = (DADA_OFE_FRAME_PROCESS *)malloc(sizeof(*ofp));
    uint8_t *oslout = (uint8_t *)malloc(DADA_OFE_SHMEM_SLOUT_BYTES);
    DADA_IPE_CONFIG_IO *icfg = (DADA_IPE_CONFIG_IO *)malloc(sizeof(*icfg));
    DADA_IPE_FRAME_PROCESS *ifp = (DADA_IPE_FRAME_PROCESS *)malloc(sizeof(*ifp));
    assert(ocfg && ofp && oslout && icfg && ifp);

    for (size_t i = 0; i < sizeof(k_modes) / sizeof(k_modes[0]); i++) {
        const uint32_t w = k_modes[i].w;
        const uint32_t h = k_modes[i].h;
        const uint32_t s = DadaHfiNv12DmaStride(w);
        assert(s == k_modes[i].exp_stride);
        assert((s & (DADA_HFI_ADDR_EXTN_ALIGN - 1u)) == 0u);
        const uint32_t y_bytes = s * h;
        assert((y_bytes & (DADA_HFI_ADDR_EXTN_ALIGN - 1u)) == 0u);

        assert(DadaHfiBuildOfeConfigIo(ocfg, w, h, DADA_OFE_IN_PORT_FE0, DADA_OFE_FMT_MIPI_10, 0u,
                                       DADA_OFE_OUT_PORT_VIDEO_FULL, DADA_OFE_FMT_LINEAR_NV12, 1ULL) == 0);
        assert(ocfg->out_images[0][DADA_OFE_OUT_PORT_VIDEO_FULL].width == w);
        assert(ocfg->out_images[0][DADA_OFE_OUT_PORT_VIDEO_FULL].buf_layout[0].stride == s);
        assert(ocfg->out_images[0][DADA_OFE_OUT_PORT_VIDEO_FULL].buf_layout[1].stride == s);
        assert(DadaHfiBuildOfeSlout(oslout, DADA_OFE_SHMEM_SLOUT_BYTES, w, h,
                                    DADA_OFE_OUT_PORT_VIDEO_FULL, 0u) == 0);
        assert(DadaHfiBuildOfeFrameProcess(ofp, 1u, DADA_OFE_IN_PORT_FE0, 0xA0000000u,
                                           DADA_OFE_OUT_PORT_VIDEO_FULL, 0xA4000000u, 0xA4000000u + y_bytes,
                                           0xB0000000u, DADA_OFE_SHMEM_SLOUT_BYTES,
                                           0xB1000000u, DADA_ISP_CDM_BUF_BYTES) == 0);
        assert(DadaHfiValidateOfeFrame(ocfg, oslout, DADA_OFE_SHMEM_SLOUT_BYTES, ofp,
                                       DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == 0);

        assert(DadaHfiBuildIpeConfigIoScaled(icfg, w, h, 3840u, 2160u,
                                             DADA_IPE_IMG_OUT_DISPLAY, 0u, 2ULL) == 0);
        assert(icfg->cmd_data.images[DADA_IPE_IMG_IN_FULL].buf_layout[0].stride == s);
        assert(icfg->cmd_data.images[DADA_IPE_IMG_IN_FULL].buf_layout[1].stride == s);
        assert(icfg->cmd_data.images[DADA_IPE_IMG_OUT_DISPLAY].buf_layout[0].stride == 3840u);
        assert(DadaHfiConfigureIpeRefImages(icfg, w, h, DADA_OFE_FMT_ARGB_16_16_16_16, 0x0100u) == 0);
        assert(icfg->cmd_data.images[DADA_IPE_IMG_OUT_REF].buf_layout[0].stride == s);
        assert(icfg->cmd_data.images[DADA_IPE_IMG_IN_REF].buf_layout[0].stride == s);
        assert(DadaHfiBuildIpeFrameProcess(ifp, 1u, 0xA4000000u, 0xA4000000u + y_bytes,
                                           DADA_IPE_IMG_OUT_DISPLAY, 0xA8000000u, 0xA8000000u + 3840u * 2160u,
                                           0xB0000000u, 0xB0080000u, 0xB1000000u, DADA_ISP_CDM_BUF_BYTES, 3ULL) == 0);
        assert(ifp->cmd_data.domain_id == 0u);
    }

    free(ifp);
    free(icfg);
    free(oslout);
    free(ofp);
    free(ocfg);
}

static void test_r43_d65_and_ofe_color_xform(void) {
    /* 1. Per-lens calibrated D65 starting WB gains */
    for (uint32_t lens = 0u; lens < DADA_LENS_COUNT; lens++) {
        uint32_t gr = 0u, gg = 0u, gb = 0u;
        assert(Dada3aGetDefaultD65Gains(lens, &gr, &gg, &gb) == 0);
        assert(gr >= 350u && gr <= 550u);
        assert(gg == DADA_3A_Q8_ONE);
        assert(gb >= 350u && gb <= 550u);
    }
    assert(Dada3aGetDefaultD65Gains(DADA_LENS_COUNT, NULL, NULL, NULL) < 0);

    /* 2. Dada3aSeedState seeds AE/AWB/CCM/VCM cleanly and clamps to FPS caps */
    DADA_3A_CONTEXT ctx = {0};
    assert(Dada3aInit(&ctx, DADA_LENS_FRONT, NULL, NULL) == 0);
    assert(Dada3aConfigureFps(&ctx, 60u) == 0);
    uint32_t d65_r = 0u, d65_g = 0u, d65_b = 0u;
    assert(Dada3aGetDefaultD65Gains(DADA_LENS_FRONT, &d65_r, &d65_g, &d65_b) == 0);
    assert(Dada3aSeedState(&ctx, 1800u, 512u, d65_r, d65_g, d65_b, 0u) == 0);
    assert(ctx.out.exp_lines == 1800u && ctx.out.gain_q8 == 512u);
    assert(ctx.out.gain_r_q8 == d65_r && ctx.out.gain_g_q8 == d65_g && ctx.out.gain_b_q8 == d65_b);
    for (int r = 0; r < 3; r++) {
        int32_t row_sum = ctx.out.ccm_q10[r * 3 + 0] + ctx.out.ccm_q10[r * 3 + 1] + ctx.out.ccm_q10[r * 3 + 2];
        assert(row_sum == DADA_3A_Q10_ONE);
    }

    /* 3. Hardware OFE MAIN_COLOR_XFORM: NULL & neutral identity == exact kBt601Gbr */
    int16_t m_null[3][3] = {{0}}, m_id[3][3] = {{0}};
    DadaHfiComputeOfeColorXformMatrix(NULL, m_null);
    assert(m_null[0][0] == 601 && m_null[0][1] == 117 && m_null[0][2] == 306);
    assert(m_null[1][0] == -338 && m_null[1][1] == 510 && m_null[1][2] == -172);
    assert(m_null[2][0] == -427 && m_null[2][1] == -83 && m_null[2][2] == 510);

    DADA_HFI_IQ_3A_CFG id_cfg = {0};
    id_cfg.gain_r_q8 = 256u; id_cfg.gain_g_q8 = 256u; id_cfg.gain_b_q8 = 256u;
    id_cfg.ccm_q10[0] = 1024; id_cfg.ccm_q10[4] = 1024; id_cfg.ccm_q10[8] = 1024;
    DadaHfiComputeOfeColorXformMatrix(&id_cfg, m_id);
    assert(memcmp(m_null, m_id, sizeof(m_null)) == 0);

    /* 4. Calibrated WB + CCM maps Bayer-green raw gray to neutral YUV (Cb ~ 2048, Cr ~ 2048) */
    DADA_3A_HW_IQ_PARAMS hw_iq = {0};
    DADA_HFI_IQ_3A_CFG hfi_iq = {0};
    assert(Dada3aBuildHwIqParams(&ctx, &hw_iq) == 0);
    hfi_iq.gain_r_q8 = hw_iq.gain_r_q8;
    hfi_iq.gain_g_q8 = hw_iq.gain_g_q8;
    hfi_iq.gain_b_q8 = hw_iq.gain_b_q8;
    memcpy(hfi_iq.ccm_q10, hw_iq.ccm_q10, sizeof(hfi_iq.ccm_q10));

    int16_t m_cal[3][3] = {{0}};
    DadaHfiComputeOfeColorXformMatrix(&hfi_iq, m_cal);
    const int64_t raw_g = 2000;
    const int64_t raw_r = (raw_g * 256 + (int64_t)d65_r / 2) / (int64_t)d65_r;
    const int64_t raw_b = (raw_g * 256 + (int64_t)d65_b / 2) / (int64_t)d65_b;
    const int64_t y12  = (m_cal[0][0] * raw_g + m_cal[0][1] * raw_b + m_cal[0][2] * raw_r) / 1024;
    const int64_t cb12 = (m_cal[1][0] * raw_g + m_cal[1][1] * raw_b + m_cal[1][2] * raw_r) / 1024 + 2048;
    const int64_t cr12 = (m_cal[2][0] * raw_g + m_cal[2][1] * raw_b + m_cal[2][2] * raw_r) / 1024 + 2048;
    assert(y12 >= 1990 && y12 <= 2010);
    assert(cb12 >= 2042 && cb12 <= 2054);
    assert(cr12 >= 2042 && cr12 <= 2054);

    /* 5. Extreme gains (4.0x) and hardware digital gain (2.0x) stay within 13-bit signed [-4096..+4095] */
    DADA_HFI_IQ_3A_CFG dg_iq = id_cfg;
    dg_iq.digital_gain_q8 = 512u; /* 2.0x hardware digital gain */
    int16_t m_dg[3][3] = {{0}};
    DadaHfiComputeOfeColorXformMatrix(&dg_iq, m_dg);
    assert(m_dg[0][0] == m_id[0][0] * 2 && m_dg[0][1] == m_id[0][1] * 2 && m_dg[0][2] == m_id[0][2] * 2);

    DADA_HFI_IQ_3A_CFG ext_iq = hfi_iq;
    ext_iq.gain_r_q8 = 1024u;
    ext_iq.gain_g_q8 = 1024u;
    ext_iq.gain_b_q8 = 1024u;
    int16_t m_ext[3][3] = {{0}};
    DadaHfiComputeOfeColorXformMatrix(&ext_iq, m_ext);
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) {
            assert(m_ext[r][c] >= -4096 && m_ext[r][c] <= 4095);
        }
    }

    /* 6. DadaHfiBuildOfeHostCdmWith3a emits valid 21-pair CDM packet with composed coefficients */
    uint8_t cdm_buf[DADA_OFE_HOST_CDM_TOTAL_BYTES];
    uint32_t arr_b = 0u, tot_b = 0u;
    assert(DadaHfiBuildOfeHostCdmWith3a(cdm_buf, sizeof(cdm_buf), 0xB0001000u,
                                        DADA_OFE_OUT_PORT_VIDEO_FULL, DADA_OFE_FMT_LINEAR_NV12,
                                        &hfi_iq, &arr_b, &tot_b) == 0);
    assert(tot_b == DADA_OFE_HOST_CDM_PAYLOAD_OFF + 4u + 21u * 8u);
    uint32_t reg0 = 0u, val0 = 0u;
    memcpy(&reg0, cdm_buf + DADA_OFE_HOST_CDM_PAYLOAD_OFF + 4u, 4u);
    memcpy(&val0, cdm_buf + DADA_OFE_HOST_CDM_PAYLOAD_OFF + 8u, 4u);
    assert(reg0 == DADA_OFE_REG_MAIN_COLOR_XFORM_BASE + 0x08u);
    assert(val0 == ((((uint32_t)(int32_t)m_cal[0][0]) & 0x1FFFu) |
                    ((((uint32_t)(int32_t)m_cal[0][1]) & 0x1FFFu) << 16u)));

    /* 7. Black-pedestal out_offset[1..2] maps pure black (G=B=R=256) to neutral Cb=2048, Cr=2048 */
    uint32_t cb_off_reg = 0u, cb_off_val = 0u, cr_off_reg = 0u, cr_off_val = 0u;
    memcpy(&cb_off_reg, cdm_buf + DADA_OFE_HOST_CDM_PAYLOAD_OFF + 4u + 8u * 8u, 4u);
    memcpy(&cb_off_val, cdm_buf + DADA_OFE_HOST_CDM_PAYLOAD_OFF + 8u + 8u * 8u, 4u);
    memcpy(&cr_off_reg, cdm_buf + DADA_OFE_HOST_CDM_PAYLOAD_OFF + 4u + 14u * 8u, 4u);
    memcpy(&cr_off_val, cdm_buf + DADA_OFE_HOST_CDM_PAYLOAD_OFF + 8u + 14u * 8u, 4u);
    assert(cb_off_reg == DADA_OFE_REG_MAIN_COLOR_XFORM_BASE + 0x28u && cb_off_val <= 4095u);
    assert(cr_off_reg == DADA_OFE_REG_MAIN_COLOR_XFORM_BASE + 0x40u && cr_off_val <= 4095u);
    const int64_t blk_cb = ((int64_t)(m_cal[1][0] + m_cal[1][1] + m_cal[1][2]) * 256LL) / 1024LL + (int64_t)cb_off_val;
    const int64_t blk_cr = ((int64_t)(m_cal[2][0] + m_cal[2][1] + m_cal[2][2]) * 256LL) / 1024LL + (int64_t)cr_off_val;
    assert(blk_cb >= 2046 && blk_cb <= 2050);
    assert(blk_cr >= 2046 && blk_cr <= 2050);
}

int main(int argc, char **argv) {
    const char *icp0_mdt = (argc > 1) ? argv[1] : NULL;
    const char *icp1_mdt = (argc > 2) ? argv[2] : NULL;

    test_titan980_bus();
    test_abi_layouts();
    test_hfi_region_and_rings();
    test_elf_validator(icp0_mdt, icp1_mdt);
    test_cci_encoder();
    test_ofe_async_and_config_io();
    test_m1_ubwc_slout_and_ipe();
    test_m1a_dwarf_ipe_and_ofe();
    test_host_cdm_program();
    test_r26_config_io_ack_and_nv12_stride_align();
    test_m2_m3_m4_abi();
    test_dsr2_blob_manifest_coverage();
    test_aaa_ctrl_fps_caps_regression();
    test_r43_d65_and_ofe_color_xform();
#ifdef DADA_ISP_TEST_EXTENDED
    test_extended_sensor_desc();
    test_extended_aaa_ctrl();
    test_extended_flash_caps();
    test_extended_m3_m4_isp_striping();
    test_extended_m5_m6_3a_iq_and_l8();
    test_extended_m2_milestone();
    test_extended_regblob_files(argc, argv);
#endif

    printf("PASS: dada_isp host ASan/UBSan tests verified\n");
    return 0;
}

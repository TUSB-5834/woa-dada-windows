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

#ifdef DADA_ISP_TEST_EXTENDED
/* Include aaa_ctrl.h BEFORE sensor_desc.h to prove include-order independence */
#include "../aaa_ctrl.h"
#include "../sensor_desc.h"
#include "../actuator_ois_flash.h"
#endif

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

static void test_ofe_async_and_config_io(void) {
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
                                       DADA_OFE_IN_PORT_FE0, 0x80000000u,
                                       DADA_OFE_OUT_PORT_VIDEO_FULL, 0x81000000u, 0x814B0000u,
                                       0x901A0000u, 0x10000u, 0x90190000u, 0x10000u) == 0);
    assert(fp->num_passes == 1u);
    assert(fp->passes[0].in_bufs[0][0].buf_ptr[0] == 0x80000000u);
    assert(fp->passes[0].out_bufs[0][0].buf_ptr[0] == 0x81000000u);
    assert(fp->passes[0].out_bufs[0][0].buf_ptr[1] == 0x814B0000u);
    assert(fp->passes[0].skip_pass == 0u);
    assert(*(const uint32_t *)((const uint8_t *)fp + 0x00000u) == 1u);
    assert(*(const uint32_t *)((const uint8_t *)fp + 0x00030u) == 0x80000000u);
    assert(*(const uint32_t *)((const uint8_t *)fp + 0x01FB0u) == 0x81000000u);
    assert(*(const uint32_t *)((const uint8_t *)fp + 0x01FB4u) == 0x814B0000u);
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

    /* 2. OFE slout: verify non-square 2560x1920 sets vCoordinate to 0..1919 and hCoordinate to 0..2559 */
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
    assert(nstripes == 1);
    assert(h0 == 0u && h1 == 2559u);
    assert(ho0 == 0u && ho1 == 2559u);
    free(ofe_slout);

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
    assert(icfg->cmd_data.mux_mode == 1u);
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
    assert(mf->formats[DADA_IPE_SLOUT_FMT_IDX_DISPLAY] == (int16_t)DADA_OFE_FMT_LINEAR_NV12);
    assert(mf->num_stripes_used == 1u);
    assert(mf->frame.num_passes_used == 1u);
    assert(mf->frame.passes[0].line_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][1] == 1919u);
    assert(mf->frame.passes[0].line_range[DADA_IPE_STRIPE_PORT_DISP_OUT][1] == 1919u);
    assert(mf->frame.passes[0].num_stripes == 1u);
    assert(mf->frame.passes[0].stripes_array_offset == sizeof(DADA_IPE_SLOUT_MULTI_FRAME));
    assert(st0->pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][1] == 2559u);
    assert(st0->pixel_range[DADA_IPE_STRIPE_PORT_DISP_OUT][1] == 2559u);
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
                                       0x82000000u, 0x824B0000u,
                                       DADA_IPE_IMG_OUT_DISPLAY, 0x83000000u, 0x834B0000u,
                                       0x90170000u, 0x90180000u,
                                       0x84000000u, DADA_ISP_CDM_BUF_BYTES, 0xABCDULL) == 0);
    assert(ifp->cmd_data.striping_lib_out_addr == 0x90170000u);
    assert(ifp->cmd_data.iq_settings_addr == 0x90180000u);
    assert(ifp->cmd_data.cdm_buf_addr == 0x84000000u);
    assert(ifp->cmd_data.cdm_buf_size == 0x80000u);
    assert(ifp->cmd_data.num_framesets == 1u);
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_IN_FULL].buf_ptr[0] == 0x82000000u);
    assert(ifp->cmd_data.frame_sets[0].buffers[DADA_IPE_IMG_OUT_DISPLAY].buf_ptr[1] == 0x834B0000u);
    assert(ifp->user_arg == 0xABCDULL);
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
    assert(sizeof(DADA_ISP_STREAM_FRAME_REPLY) >= 120u);
    assert((DADA_ISP_STREAM_FLAG_USE_OFE | DADA_ISP_STREAM_FLAG_USE_IPE) == 0x00000022u);
    assert(offsetof(DADA_ISP_STREAM_FRAME_REPLY, Reserved) == 96u);
    assert(offsetof(DADA_ISP_STREAM_FRAME_REPLY, Sharpness) == 104u);
    assert(offsetof(DADA_ISP_3A_REPLY, GainRQ8) == 36u);
    assert(offsetof(DADA_ISP_3A_REPLY, AfBestDac) == 56u);
    assert(offsetof(DADA_ISP_3A_REPLY, MeanLumaQ8) == 76u);
    assert(offsetof(DADA_ISP_3A_REPLY, Sharpness) == 80u);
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
            { DADA_LENS_TELE3X, 4096u, 2560u, 60u, "s5kjn5_4096x2560_60fps.bin" },
            { DADA_LENS_TELE3X, 8192u, 6144u, 15u, "s5kjn5_8192x6144_15fps.bin" },
            { DADA_LENS_ULTRA,  4080u, 3072u, 30u, "s5kjn1_ultra.bin" },
            { DADA_LENS_ULTRA,  3456u, 2160u, 60u, "s5kjn1_3456x2160_60fps.bin" },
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

    /* Reject zero IOVA and unaligned PA[8] */
    fp->passes[0].in_bufs[0][DADA_OFE_IN_PORT_FE0].buf_ptr[0] = 0u;
    assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                   DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == -10);
    fp->passes[0].in_bufs[0][DADA_OFE_IN_PORT_FE0].buf_ptr[0] = 0x80000080u;
    assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                   DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == -12);
    fp->passes[0].in_bufs[0][DADA_OFE_IN_PORT_FE0].buf_ptr[0] = 0x80000000u;

    /* M4/M3: >4096 multi-stripe OFE slout across 8192x6144, 8160x6144, 6528x4896 */
    static const struct { uint32_t w, h; } k_ms_modes[] = {
        { 8192u, 6144u }, { 8160u, 6144u }, { 6528u, 4896u }
    };
    for (size_t i = 0; i < sizeof(k_ms_modes) / sizeof(k_ms_modes[0]); i++) {
        const uint32_t w = k_ms_modes[i].w, h = k_ms_modes[i].h;
        assert(DadaHfiBuildOfeConfigIo(cfg, w, h,
                                       DADA_OFE_IN_PORT_FE0, DADA_OFE_FMT_MIPI_10, 0u,
                                       DADA_OFE_OUT_PORT_VIDEO_FULL, DADA_OFE_FMT_LINEAR_NV12, 2ULL) == 0);
        assert(DadaHfiBuildOfeSlout(slout, DADA_OFE_SHMEM_SLOUT_BYTES, w, h, DADA_OFE_OUT_PORT_VIDEO_FULL, 0u) == 0);
        int16_t ns = 0;
        memcpy(&ns, slout + 1460u, 2u);
        assert(ns == 2);
        uint32_t s0_h0 = 0, s0_h1 = 0, s1_h0 = 0, s1_h1 = 0;
        memcpy(&s0_h0, slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x004u, 4u);
        memcpy(&s0_h1, slout + DADA_OFE_SLOUT_STRIPE_OFFSET + 0x008u, 4u);
        memcpy(&s1_h0, slout + DADA_OFE_SLOUT_STRIPE_OFFSET + DADA_OFE_SLOUT_STRIPE_STRIDE + 0x004u, 4u);
        memcpy(&s1_h1, slout + DADA_OFE_SLOUT_STRIPE_OFFSET + DADA_OFE_SLOUT_STRIPE_STRIDE + 0x008u, 4u);
        assert(s0_h0 == 0u && s1_h0 == s0_h1 + 1u && s1_h1 == w - 1u);
        assert((s0_h1 - s0_h0 + 1u) <= DADA_HW_MAX_STRIPE_WIDTH && (s1_h1 - s1_h0 + 1u) <= DADA_HW_MAX_STRIPE_WIDTH);
        assert(DadaHfiValidateOfeFrame(cfg, slout, DADA_OFE_SHMEM_SLOUT_BYTES, fp,
                                       DADA_OFE_IN_PORT_FE0, DADA_OFE_OUT_PORT_VIDEO_FULL, 1u) == 0);

        /* Reject 1-stripe slout on width > 4096 */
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

    assert(DadaHfiBuildIpeConfigIo(icfg, 2560u, 1920u, DADA_IPE_IMG_OUT_DISPLAY, 1u, 10ULL) == 0);
    assert(icfg->cmd_data.topology_type == DADA_IPE_TOPOLOGY_NPS_ONLY);
    assert(DadaHfiConfigureIpeRefImages(icfg, 2560u, 1920u, 24u /* YUV422_8 */, 0x0040u) == -2);
    assert(DadaHfiConfigureIpeRefImages(icfg, 2560u, 1920u, DADA_OFE_FMT_PD_10, 0x0040u) == 0);
    assert(icfg->cmd_data.topology_type == DADA_IPE_TOPOLOGY_DEFAULT);
    assert(icfg->cmd_data.images[10].format == DADA_OFE_FMT_LINEAR_NV12);
    assert(icfg->cmd_data.images[13].format == DADA_OFE_FMT_PD_10);

    assert(DadaHfiBuildIpeConfigIo(icfg, 2560u, 1920u, DADA_IPE_IMG_OUT_DISPLAY, 0u, 11ULL) == 0);
    assert(icfg->cmd_data.topology_type == DADA_IPE_TOPOLOGY_DEFAULT);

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
        assert(mf->num_stripes_used == 1u);
        assert(st->pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][1] == 4095u);
        assert(st->pixel_range[DADA_IPE_STRIPE_PORT_VIDEO_OUT][1] == 3839u);
    }
    assert(DadaHfiBuildIpeSloutScaled(ipe_slout, DADA_IPE_SHMEM_SLOUT_BYTES,
                                      8192u, 6144u, 8192u, 6144u, DADA_IPE_STRIPE_PORT_DISP_OUT) == 0);
    {
        const DADA_IPE_SLOUT_MULTI_FRAME *mf = (const DADA_IPE_SLOUT_MULTI_FRAME *)ipe_slout;
        const DADA_IPE_SLOUT_STRIPE *st = (const DADA_IPE_SLOUT_STRIPE *)(ipe_slout + sizeof(*mf));
        assert(mf->num_stripes_used == 2u && mf->frame.passes[0].right_stripe_count == 1);
        assert(st[0].pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][0] == 0u);
        assert(st[1].pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][0] ==
               st[0].pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][1] + 1u);
        assert(st[1].pixel_range[DADA_IPE_STRIPE_PORT_MAIN_FETCH][1] == 8191u);
    }

    /* Gate 2 regression: extreme asymmetric multi-stripe must return -4; valid 8192->64 succeeds */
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
    DADA_3A_STATS neutral_st = { 118u << 8, 118u << 8, 5000ULL, 118u << 8, 118u << 8, 118u << 8, 1000u, 0u };
    assert(Dada3aStep(&ctx, &neutral_st, NULL) == 0);
    assert(ctx.out.exp_lines == max30 && ctx.out.gain_q8 == 256u);
    assert(Dada3aConfigureFps(&ctx, 60u) == 0);
    assert(ctx.out.exp_lines == max60 && ctx.out.gain_q8 > 256u);

    /* 2. M5: AE hysteresis + closed-loop AWB + unity-sum CCM + telemetry + HW IQ */
    assert(Dada3aInit(&ctx, DADA_LENS_WIDE, NULL, NULL) == 0);
    assert(Dada3aSetClosedLoopAwb(&ctx, 1u) == 0);
    DADA_3A_OUTPUT out = {0};
    assert(Dada3aStep(&ctx, &neutral_st, &out) == 0);
    assert(out.ae_converged == 1u);
    /* Inside 1.5x deadband (target 118, deadband 8 -> +10 = 128) holds converged for 2 frames */
    DADA_3A_STATS hyst_st = neutral_st;
    hyst_st.mean_luma_q8 = 128u << 8;
    hyst_st.roi_luma_q8 = 128u << 8;
    assert(Dada3aStep(&ctx, &hyst_st, &out) == 0);
    assert(out.ae_converged == 1u);
    assert(Dada3aStep(&ctx, &hyst_st, &out) == 0);
    assert(out.ae_converged == 1u);
    assert(Dada3aStep(&ctx, &hyst_st, &out) == 0);
    assert(out.ae_converged == 0u);

    /* Closed-loop AWB tracks persistent warm bias incrementally across frames & CCM row sums == 1024 */
    DADA_3A_STATS warm_st = { 118u << 8, 118u << 8, 5000ULL, 140u << 8, 118u << 8, 96u << 8, 1000u, 0u };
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
    assert(last_luma == (118u << 8) && last_sharp == 5000ULL);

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
    assert(iq_buf[0x00Eu] == 1u);
    uint32_t ica_out_w = 0u, ica_out_h = 0u, ica1_en = 0u;
    memcpy(&ica_out_w, iq_buf + 0x1B8u, 4u);
    memcpy(&ica_out_h, iq_buf + 0x1BCu, 4u);
    memcpy(&ica1_en, iq_buf + 0x298u, 4u);
    assert(ica_out_w == 3840u && ica_out_h == 2160u && ica1_en == 1u);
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

    /* CAF MeanLumaQ8 scene-change re-trigger after 3 frames */
    ctx.out.af_state = DADA_AF_STATE_LOCKED;
    ctx.out.af_converged = 1u;
    ctx.af_lock_sharpness = 5000ULL;
    ctx.af_lock_luma_q8 = 118u << 8;
    ctx.af_scene_change_count = 0u;
    DADA_3A_STATS bright_st = neutral_st;
    bright_st.mean_luma_q8 = 180u << 8;
    assert(Dada3aStep(&ctx, &bright_st, &out) == 0);
    assert(out.af_state == DADA_AF_STATE_LOCKED);
    assert(Dada3aStep(&ctx, &bright_st, &out) == 0);
    assert(out.af_state == DADA_AF_STATE_LOCKED);
    assert(Dada3aStep(&ctx, &bright_st, &out) == 0);
    assert(out.af_state == DADA_AF_STATE_COARSE_SCAN && out.af_converged == 0u);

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
#endif

int main(int argc, char **argv) {
    const char *icp0_mdt = (argc > 1) ? argv[1] : NULL;
    const char *icp1_mdt = (argc > 2) ? argv[2] : NULL;

    test_abi_layouts();
    test_hfi_region_and_rings();
    test_elf_validator(icp0_mdt, icp1_mdt);
    test_cci_encoder();
    test_ofe_async_and_config_io();
    test_m1_ubwc_slout_and_ipe();
    test_m2_m3_m4_abi();
#ifdef DADA_ISP_TEST_EXTENDED
    test_extended_sensor_desc();
    test_extended_aaa_ctrl();
    test_extended_flash_caps();
    test_extended_m3_m4_isp_striping();
    test_extended_m5_m6_3a_iq_and_l8();
#endif

    printf("PASS: dada_isp host ASan/UBSan tests verified\n");
    return 0;
}

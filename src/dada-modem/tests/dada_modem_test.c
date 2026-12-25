/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../proto.h"
#include "../qtee_proto.h"
#include "../mbim.h"
#include "../ims_dcm.h"
#include "../wms.h"
#include "../voice.h"
#include "../phone_ipc_proto.h"
#include "../voice_audio_proto.h"

/* ---------------- Fake in-memory CoW EFS + 4 MiB RMTFS shmem ---------------- */
typedef struct {
    dm_u8 PartModemst1[8192];
    dm_u8 PartFsg[8192];
    dm_u8 Shmem[65536];
    int SyncCalls;
} FAKE_RMTFS;

static dm_u8 *fake_part(FAKE_RMTFS *f, const char *name) {
    if (strcmp(name, "modemst1") == 0) return f->PartModemst1;
    if (strcmp(name, "fsg") == 0) return f->PartFsg;
    return NULL;
}

static int fake_read_part(void *ctx, const char *part, dm_u64 off, dm_u8 *dst, dm_u32 len) {
    FAKE_RMTFS *f = (FAKE_RMTFS *)ctx;
    dm_u8 *p = fake_part(f, part);
    if (!p || off + len > 8192u) return 0;
    memcpy(dst, p + off, len);
    return 1;
}

static int fake_write_part(void *ctx, const char *part, dm_u64 off, const dm_u8 *src, dm_u32 len) {
    FAKE_RMTFS *f = (FAKE_RMTFS *)ctx;
    dm_u8 *p = fake_part(f, part);
    if (!p || off + len > 8192u) return 0;
    memcpy(p + off, src, len);
    return 1;
}

static int fake_sync_part(void *ctx, const char *part) {
    (void)part;
    ((FAKE_RMTFS *)ctx)->SyncCalls++;
    return 1;
}

static int fake_read_shmem(void *ctx, dm_u32 off, dm_u8 *dst, dm_u32 len) {
    FAKE_RMTFS *f = (FAKE_RMTFS *)ctx;
    if (off + len > sizeof(f->Shmem)) return 0;
    memcpy(dst, f->Shmem + off, len);
    return 1;
}

static int fake_write_shmem(void *ctx, dm_u32 off, const dm_u8 *src, dm_u32 len) {
    FAKE_RMTFS *f = (FAKE_RMTFS *)ctx;
    if (off + len > sizeof(f->Shmem)) return 0;
    memcpy(f->Shmem + off, src, len);
    return 1;
}

static void test_qrtr(void) {
    dm_u8 buf[128];
    const dm_u8 payload[5] = { 1, 2, 3, 4, 5 };
    dm_u32 n = DadaQrtrPackV1(buf, sizeof(buf), DADA_QRTR_TYPE_DATA, 1u, 0x4010u, 0u, 0x1234u, payload, 5u);
    assert(n == 40u); /* 32 + padded(5->8) */

    DADA_QRTR_PACKET pkt;
    assert(DadaQrtrUnpack(buf, n, &pkt) == 1);
    assert(pkt.Version == DADA_QRTR_VER_1);
    assert(pkt.Type == DADA_QRTR_TYPE_DATA);
    assert(pkt.SrcNode == 1u && pkt.SrcPort == 0x4010u);
    assert(pkt.DstNode == 0u && pkt.DstPort == 0x1234u);
    assert(pkt.Size == 5u && memcmp(pkt.Payload, payload, 5u) == 0);

    /* Truncated packet must be rejected */
    assert(DadaQrtrUnpack(buf, 31u, &pkt) == 0);
    assert(DadaQrtrUnpack(buf, 35u, &pkt) == 0);

    /* NEW_SERVER packet */
    dm_u32 ns = DadaQrtrPackNewServer(buf, sizeof(buf), DADA_QMI_SVC_RMTFS, 1u, 1u, DADA_MODEM_PORT_RMTFS, 0u);
    assert(ns == 52u);
    assert(DadaQrtrUnpack(buf, ns, &pkt) == 1);
    assert(pkt.Type == DADA_QRTR_TYPE_NEW_SERVER && pkt.Size == 20u);

    /* QRTR v2 packet */
    dm_u8 v2[20] = { 3, DADA_QRTR_TYPE_DATA, 1, 0, 4, 0, 0, 0, 0, 0, 0x10, 0x40, 1, 0, 0xFF, 0xFF, 0xAA, 0xBB, 0xCC, 0xDD };
    assert(DadaQrtrUnpack(v2, sizeof(v2), &pkt) == 1);
    assert(pkt.Version == DADA_QRTR_VER_2 && pkt.ConfirmRx == 1u);
    assert(pkt.SrcPort == 0x4010u && pkt.DstPort == DADA_QRTR_PORT_CTRL);
    assert(pkt.Size == 4u && pkt.Payload[0] == 0xAAu);
}

static void test_rmtfs(void) {
    assert(strcmp(DadaRmtfsMapPath("/boot/modem_fs1"), "modemst1") == 0);
    assert(strcmp(DadaRmtfsMapPath("/boot/modem_fs2"), "modemst2") == 0);
    assert(strcmp(DadaRmtfsMapPath("/boot/modem_fsg"), "fsg") == 0);
    assert(strcmp(DadaRmtfsMapPath("/boot/modem_fsc"), "fsc") == 0);
    assert(DadaRmtfsMapPath("/boot/../etc/passwd") == NULL);
    assert(DadaRmtfsMapPath("/dev/block/sde7") == NULL);

    FAKE_RMTFS fake;
    memset(&fake, 0, sizeof(fake));
    memset(fake.PartModemst1 + 1024, 0x5Au, 1024);

    DADA_RMTFS_OPS ops = { fake_read_part, fake_write_part, fake_sync_part, fake_read_shmem, fake_write_shmem };
    DADA_RMTFS_SERVER srv;
    DadaRmtfsInit(&srv, 0x90000000ULL, sizeof(fake.Shmem), &ops, &fake);

    dm_u8 req[128], resp[128];
    dm_u32 rlen;
    DADA_QMI_MSG q;
    DADA_QMI_TLV tlv;

    /* 1. Reject traversal OPEN */
    dm_u32 p = DadaQmiBegin(req, sizeof(req), DADA_QMI_REQUEST, 1u, DADA_RMTFS_OPEN);
    p = DadaQmiAddTlv(req, sizeof(req), p, 0x01u, "/boot/../modem_fs1", 18u);
    DadaQmiFinish(req, p);
    rlen = DadaRmtfsHandleQmi(&srv, req, p, resp, sizeof(resp));
    assert(rlen > 0 && DadaQmiDecode(resp, rlen, &q));
    dm_u32 cur = 0;
    assert(DadaQmiTlvNext(q.Tlvs, q.TlvLen, &cur, &tlv) && tlv.Type == 0x02u && tlv.Val[0] == 1u);

    /* 2. Valid OPEN /boot/modem_fs1 */
    p = DadaQmiBegin(req, sizeof(req), DADA_QMI_REQUEST, 2u, DADA_RMTFS_OPEN);
    p = DadaQmiAddTlv(req, sizeof(req), p, 0x01u, "/boot/modem_fs1", 15u);
    DadaQmiFinish(req, p);
    rlen = DadaRmtfsHandleQmi(&srv, req, p, resp, sizeof(resp));
    assert(rlen > 0 && DadaQmiDecode(resp, rlen, &q));
    dm_u32 caller_id = 0;
    cur = 0;
    while (DadaQmiTlvNext(q.Tlvs, q.TlvLen, &cur, &tlv)) {
        if (tlv.Type == 0x02u) assert(tlv.Val[0] == 0u);
        if (tlv.Type == 0x10u) caller_id = (dm_u32)tlv.Val[0] | ((dm_u32)tlv.Val[1] << 8);
    }
    assert(caller_id == 1u);

    /* 3. ALLOC_BUFF */
    p = DadaQmiBegin(req, sizeof(req), DADA_QMI_REQUEST, 3u, DADA_RMTFS_ALLOC_BUFF);
    dm_u8 cid_le[4] = { 1, 0, 0, 0 };
    dm_u8 sz_le[4] = { 0, 0x10, 0, 0 }; /* 4096 */
    p = DadaQmiAddTlv(req, sizeof(req), p, 0x01u, cid_le, 4u);
    p = DadaQmiAddTlv(req, sizeof(req), p, 0x02u, sz_le, 4u);
    DadaQmiFinish(req, p);
    rlen = DadaRmtfsHandleQmi(&srv, req, p, resp, sizeof(resp));
    assert(rlen > 0 && DadaQmiDecode(resp, rlen, &q));
    int saw_addr = 0;
    cur = 0;
    while (DadaQmiTlvNext(q.Tlvs, q.TlvLen, &cur, &tlv)) {
        if (tlv.Type == 0x10u && tlv.Len == 8u) {
            dm_u64 a = (dm_u64)tlv.Val[0] | ((dm_u64)tlv.Val[1] << 8) | ((dm_u64)tlv.Val[2] << 16) | ((dm_u64)tlv.Val[3] << 24);
            assert(a == 0x90000000ULL);
            saw_addr = 1;
        }
    }
    assert(saw_addr);

    /* 4. RW_IOVEC read 2 sectors at sector 2 (offset 1024) into shmem offset 512 */
    p = DadaQmiBegin(req, sizeof(req), DADA_QMI_REQUEST, 4u, DADA_RMTFS_RW_IOVEC);
    dm_u8 dir = 0u;
    dm_u8 iov[1 + 12] = { 1,  2, 0, 0, 0,  0, 2, 0, 0,  2, 0, 0, 0 };
    p = DadaQmiAddTlv(req, sizeof(req), p, 0x01u, cid_le, 4u);
    p = DadaQmiAddTlv(req, sizeof(req), p, 0x02u, &dir, 1u);
    p = DadaQmiAddTlv(req, sizeof(req), p, 0x03u, iov, sizeof(iov));
    DadaQmiFinish(req, p);
    rlen = DadaRmtfsHandleQmi(&srv, req, p, resp, sizeof(resp));
    assert(rlen > 0 && srv.ReadSectors == 2u);
    assert(fake.Shmem[512] == 0x5Au && fake.Shmem[1535] == 0x5Au);

    /* 4b. RW_IOVEC read using absolute physical address (ShmemPhys + 0x200) */
    memset(fake.Shmem, 0, sizeof(fake.Shmem));
    p = DadaQmiBegin(req, sizeof(req), DADA_QMI_REQUEST, 44u, DADA_RMTFS_RW_IOVEC);
    dir = 0u;
    dm_u8 iov_phys[1 + 12] = { 1,  2, 0, 0, 0,  0x00, 0x02, 0x00, 0x90,  2, 0, 0, 0 };
    p = DadaQmiAddTlv(req, sizeof(req), p, 0x01u, cid_le, 4u);
    p = DadaQmiAddTlv(req, sizeof(req), p, 0x02u, &dir, 1u);
    p = DadaQmiAddTlv(req, sizeof(req), p, 0x03u, iov_phys, sizeof(iov_phys));
    DadaQmiFinish(req, p);
    rlen = DadaRmtfsHandleQmi(&srv, req, p, resp, sizeof(resp));
    assert(rlen > 0 && srv.ReadSectors == 4u);
    assert(fake.Shmem[512] == 0x5Au && fake.Shmem[1535] == 0x5Au);

    /* 5. RW_IOVEC write 1 sector from shmem offset 0 -> sector 0 with force_sync */
    memset(fake.Shmem, 0xA5u, 512);
    p = DadaQmiBegin(req, sizeof(req), DADA_QMI_REQUEST, 5u, DADA_RMTFS_RW_IOVEC);
    dir = 1u;
    dm_u8 fsync = 1u;
    dm_u8 iov_w[1 + 12] = { 1,  0, 0, 0, 0,  0, 0, 0, 0,  1, 0, 0, 0 };
    p = DadaQmiAddTlv(req, sizeof(req), p, 0x01u, cid_le, 4u);
    p = DadaQmiAddTlv(req, sizeof(req), p, 0x02u, &dir, 1u);
    p = DadaQmiAddTlv(req, sizeof(req), p, 0x03u, iov_w, sizeof(iov_w));
    p = DadaQmiAddTlv(req, sizeof(req), p, 0x04u, &fsync, 1u);
    DadaQmiFinish(req, p);
    rlen = DadaRmtfsHandleQmi(&srv, req, p, resp, sizeof(resp));
    assert(rlen > 0 && srv.WriteSectors == 1u && fake.SyncCalls == 1);
    assert(fake.PartModemst1[0] == 0xA5u && fake.PartModemst1[511] == 0xA5u);

    /* 6. Out-of-bounds shmem offset rejected cleanly */
    p = DadaQmiBegin(req, sizeof(req), DADA_QMI_REQUEST, 6u, DADA_RMTFS_RW_IOVEC);
    dm_u8 iov_oob[1 + 12] = { 1,  0, 0, 0, 0,  0xFF, 0xFF, 0x00, 0x00,  2, 0, 0, 0 };
    p = DadaQmiAddTlv(req, sizeof(req), p, 0x01u, cid_le, 4u);
    p = DadaQmiAddTlv(req, sizeof(req), p, 0x02u, &dir, 1u);
    p = DadaQmiAddTlv(req, sizeof(req), p, 0x03u, iov_oob, sizeof(iov_oob));
    DadaQmiFinish(req, p);
    rlen = DadaRmtfsHandleQmi(&srv, req, p, resp, sizeof(resp));
    assert(rlen > 0 && DadaQmiDecode(resp, rlen, &q));
    cur = 0;
    assert(DadaQmiTlvNext(q.Tlvs, q.TlvLen, &cur, &tlv) && tlv.Type == 0x02u && tlv.Val[0] == 1u);
}

static void test_pdmap(void) {
    static const char kJson[] =
        "{\n"
        "  \"sr_version\": { \"major\": 1, \"minor\": 1, \"patch\": 1 },\n"
        "  \"sr_domain\": {\n"
        "    \"soc\": \"msm\", \"domain\": \"modem\", \"subdomain\": \"root_pd\",\n"
        "    \"qmi-instance-id\": 0, \"service_data_valid\": 1, \"service_data\": 42\n"
        "  },\n"
        "  \"sr_service\": [\n"
        "    { \"provider\": \"tms\", \"service\": \"servreg\" },\n"
        "    { \"provider\": \"wlan\", \"service\": \"fw\" }\n"
        "  ]\n"
        "}\n";
    static const char kJson2[] =
        "{\n"
        "  \"sr_version\": { \"major\": 1, \"minor\": 1, \"patch\": 1 },\n"
        "  \"sr_domain\": {\n"
        "    \"soc\": \"msm\", \"domain\": \"modem\", \"subdomain\": \"oem_pd\",\n"
        "    \"qmi_instance_id\": 180\n"
        "  },\n"
        "  \"sr_service\": [\n"
        "    { \"provider\": \"oempd\", \"service\": \"srv1\" }\n"
        "  ]\n"
        "}\n";
    DADA_PDMAP_DB db;
    DadaPdMapInit(&db);
    assert(DadaPdMapLoadJson(&db, kJson, (dm_u32)strlen(kJson)) == 1);
    assert(DadaPdMapLoadJson(&db, kJson2, (dm_u32)strlen(kJson2)) == 1);
    assert(db.DomainCount == 2u && db.ServiceCount == 3u);
    assert(strcmp(db.Domains[0].Name, "msm/modem/root_pd") == 0);
    assert(db.Domains[0].ServiceData == 42u);
    assert(strcmp(db.Domains[1].Name, "msm/modem/oem_pd") == 0);
    assert(db.Domains[1].Instance == 180u);

    dm_u8 req[128], resp[512];
    assert(DADA_SERVREG_IND_REGISTER == 0x20u && DADA_SERVREG_GET_DOMAIN_LIST == 0x21u);
    dm_u32 p = DadaQmiBegin(req, sizeof(req), DADA_QMI_REQUEST, 10u, DADA_SERVREG_GET_DOMAIN_LIST);
    p = DadaQmiAddTlv(req, sizeof(req), p, 0x01u, "tms/servreg", 11u);
    DadaQmiFinish(req, p);
    dm_u32 rlen = DadaPdMapHandleQmi(&db, req, p, resp, sizeof(resp));
    assert(rlen > 0);
    DADA_QMI_MSG q;
    assert(DadaQmiDecode(resp, rlen, &q));
    int saw_list = 0;
    dm_u32 cur = 0;
    DADA_QMI_TLV tlv;
    while (DadaQmiTlvNext(q.Tlvs, q.TlvLen, &cur, &tlv)) {
        if (tlv.Type == 0x12u) {
            assert(tlv.Val[0] == 1u);
            assert(tlv.Val[1] == 17u);
            assert(memcmp(tlv.Val + 2, "msm/modem/root_pd", 17u) == 0);
            saw_list = 1;
        }
    }
    assert(saw_list);
}

static dm_u8 gFakeTftpWriteBuf[64];
static dm_u32 gFakeTftpWriteLen = 0;
static int gFakeTftpDeleted = 0;

static int fake_tftp_stat(void *ctx, const DADA_TQFTP_PATH *p, dm_u32 *sz) {
    (void)ctx;
    if (p->Domain == DADA_TQFTP_DOMAIN_RO && strcmp(p->RelPath, "vendor/mbn/mcfg.mbn") == 0) {
        *sz = 10u;
        return 1;
    }
    if ((p->Domain == DADA_TQFTP_DOMAIN_RW || p->Domain == DADA_TQFTP_DOMAIN_SHARED) &&
        strcmp(p->RelPath, "mcfg.tmp") == 0 && gFakeTftpWriteLen > 0) {
        *sz = gFakeTftpWriteLen;
        return 1;
    }
    return 0;
}

static int fake_tftp_read(void *ctx, const DADA_TQFTP_PATH *p, dm_u32 off, dm_u8 *dst, dm_u32 len, dm_u32 *got) {
    (void)ctx;
    if ((p->Domain == DADA_TQFTP_DOMAIN_RW || p->Domain == DADA_TQFTP_DOMAIN_SHARED) &&
        strcmp(p->RelPath, "mcfg.tmp") == 0) {
        if (off >= gFakeTftpWriteLen) { *got = 0; return 1; }
        dm_u32 n = (gFakeTftpWriteLen - off < len) ? (gFakeTftpWriteLen - off) : len;
        memcpy(dst, gFakeTftpWriteBuf + off, n);
        *got = n;
        return 1;
    }
    static const char kData[10] = "0123456789";
    if (off >= 10u) { *got = 0; return 1; }
    dm_u32 n = (10u - off < len) ? (10u - off) : len;
    memcpy(dst, kData + off, n);
    *got = n;
    return 1;
}

static int fake_tftp_write(void *ctx, const DADA_TQFTP_PATH *p, dm_u32 off, const dm_u8 *src, dm_u32 len, int trunc) {
    (void)ctx;
    if (p->Domain != DADA_TQFTP_DOMAIN_RW) return 0;
    if (trunc) {
        memset(gFakeTftpWriteBuf, 0, sizeof(gFakeTftpWriteBuf));
        gFakeTftpWriteLen = 0;
    }
    if (len > 0 && src) {
        if (off + len > sizeof(gFakeTftpWriteBuf)) return 0;
        memcpy(gFakeTftpWriteBuf + off, src, len);
        if (off + len > gFakeTftpWriteLen) gFakeTftpWriteLen = off + len;
    }
    return 1;
}

static int fake_tftp_delete(void *ctx, const DADA_TQFTP_PATH *p) {
    (void)ctx;
    if (p->Domain != DADA_TQFTP_DOMAIN_RW) return 0;
    gFakeTftpWriteLen = 0;
    gFakeTftpDeleted++;
    return 1;
}

static void test_tqftp(void) {
    DADA_TQFTP_PATH tp;
    assert(DadaTqftpResolvePath("/readonly/vendor/mbn/mcfg.mbn", 0, &tp) == 1);
    assert(tp.Domain == DADA_TQFTP_DOMAIN_RO && strcmp(tp.RelPath, "vendor/mbn/mcfg.mbn") == 0);
    assert(DadaTqftpResolvePath("/readonly/vendor/mbn/mcfg.mbn", 1, &tp) == 0);
    assert(DadaTqftpResolvePath("/shared/server_info.txt", 0, &tp) == 1);
    assert(tp.Domain == DADA_TQFTP_DOMAIN_SHARED && strcmp(tp.RelPath, "server_info.txt") == 0);
    assert(DadaTqftpResolvePath("/shared/mcfg.tmp", 1, &tp) == 1);
    assert(tp.Domain == DADA_TQFTP_DOMAIN_RW && strcmp(tp.RelPath, "mcfg.tmp") == 0);
    assert(DadaTqftpResolvePath("/readonly/../../windows/system32", 0, &tp) == 0);
    assert(DadaTqftpResolvePath("C:\\Windows\\win.ini", 0, &tp) == 0);

    DADA_TQFTP_SERVER srv;
    DadaTqftpServerInit(&srv);
    DADA_TQFTP_OPS ops = { fake_tftp_stat, fake_tftp_read, fake_tftp_write, fake_tftp_delete };

    /* 1. Interleaved multi-session test: RRQ on port 99 + WRQ with wsize/tsize/timeoutms on port 100 */
    dm_u8 rrq[] = {
        0, 1,
        '/', 'r', 'e', 'a', 'd', 'o', 'n', 'l', 'y', '/', 'v', 'e', 'n', 'd', 'o', 'r', '/', 'm', 'b', 'n', '/', 'm', 'c', 'f', 'g', '.', 'm', 'b', 'n', 0,
        'o', 'c', 't', 'e', 't', 0,
        'b', 'l', 'k', 's', 'i', 'z', 'e', 0, '8', 0,
        't', 's', 'i', 'z', 'e', 0, '0', 0,
        'w', 's', 'i', 'z', 'e', 0, '4', 0,
        't', 'i', 'm', 'e', 'o', 'u', 't', 'm', 's', 0, '1', '0', '0', '0', 0
    };
    dm_u8 resp[1024];
    dm_u32 rlen = DadaTqftpServerHandlePacket(&srv, &ops, NULL, 0u, 99u, rrq, sizeof(rrq), resp, sizeof(resp));
    assert(rlen > 4u && resp[0] == 0 && resp[1] == DADA_TFTP_OP_OACK);

    /* Concurrent WRQ to /readwrite/mcfg.tmp with tsize/wsize/timeoutms on port 100 must NOT clobber port 99 */
    dm_u8 wrq_opts[] = {
        0, 2,
        '/', 'r', 'e', 'a', 'd', 'w', 'r', 'i', 't', 'e', '/', 'm', 'c', 'f', 'g', '.', 't', 'm', 'p', 0,
        'o', 'c', 't', 'e', 't', 0,
        't', 's', 'i', 'z', 'e', 0, '5', 0,
        'w', 's', 'i', 'z', 'e', 0, '8', 0,
        't', 'i', 'm', 'e', 'o', 'u', 't', 'm', 's', 0, '5', '0', '0', 0
    };
    rlen = DadaTqftpServerHandlePacket(&srv, &ops, NULL, 0u, 100u, wrq_opts, sizeof(wrq_opts), resp, sizeof(resp));
    assert(rlen > 4u && resp[0] == 0 && resp[1] == DADA_TFTP_OP_OACK);

    /* Port 99 ACK(0) still serves DATA block 1 ("01234567") */
    dm_u8 ack0[4] = { 0, 4, 0, 0 };
    rlen = DadaTqftpServerHandlePacket(&srv, &ops, NULL, 0u, 99u, ack0, sizeof(ack0), resp, sizeof(resp));
    assert(rlen == 12u && resp[1] == DADA_TFTP_OP_DATA && resp[3] == 1u && memcmp(resp + 4, "01234567", 8u) == 0);

    /* Port 100 DATA("hello") writes mcfg.tmp cleanly while port 99 is still open */
    dm_u8 data1[] = { 0, 3, 0, 1, 'h', 'e', 'l', 'l', 'o' };
    rlen = DadaTqftpServerHandlePacket(&srv, &ops, NULL, 0u, 100u, data1, sizeof(data1), resp, sizeof(resp));
    assert(rlen == 4u && resp[1] == DADA_TFTP_OP_ACK && resp[3] == 1u);
    assert(gFakeTftpWriteLen == 5u && memcmp(gFakeTftpWriteBuf, "hello", 5u) == 0);

    /* Port 99 ACK(1) -> DATA(2) ("89"), then final ACK(2) completes cleanly */
    dm_u8 ack1[4] = { 0, 4, 0, 1 };
    rlen = DadaTqftpServerHandlePacket(&srv, &ops, NULL, 0u, 99u, ack1, sizeof(ack1), resp, sizeof(resp));
    assert(rlen == 6u && resp[1] == DADA_TFTP_OP_DATA && resp[3] == 2u && memcmp(resp + 4, "89", 2u) == 0);
    dm_u8 ack2[4] = { 0, 4, 0, 2 };
    rlen = DadaTqftpServerHandlePacket(&srv, &ops, NULL, 0u, 99u, ack2, sizeof(ack2), resp, sizeof(resp));
    assert(rlen == 0u);

    /* 2. RRQ with seek=2 and rsize=4 on /readonly/vendor/mbn/mcfg.mbn -> returns only "2345" */
    dm_u8 rrq_rsize[] = {
        0, 1,
        '/', 'r', 'e', 'a', 'd', 'o', 'n', 'l', 'y', '/', 'v', 'e', 'n', 'd', 'o', 'r', '/', 'm', 'b', 'n', '/', 'm', 'c', 'f', 'g', '.', 'm', 'b', 'n', 0,
        'o', 'c', 't', 'e', 't', 0,
        's', 'e', 'e', 'k', 0, '2', 0,
        'r', 's', 'i', 'z', 'e', 0, '4', 0
    };
    rlen = DadaTqftpServerHandlePacket(&srv, &ops, NULL, 0u, 102u, rrq_rsize, sizeof(rrq_rsize), resp, sizeof(resp));
    assert(rlen > 4u && resp[1] == DADA_TFTP_OP_OACK);
    rlen = DadaTqftpServerHandlePacket(&srv, &ops, NULL, 0u, 102u, ack0, sizeof(ack0), resp, sizeof(resp));
    assert(rlen == 8u && resp[1] == DADA_TFTP_OP_DATA && memcmp(resp + 4, "2345", 4u) == 0);

    /* 3. WRQ with append=1 appends "!" to mcfg.tmp -> "hello!" */
    dm_u8 wrq_app[] = {
        0, 2,
        '/', 'r', 'e', 'a', 'd', 'w', 'r', 'i', 't', 'e', '/', 'm', 'c', 'f', 'g', '.', 't', 'm', 'p', 0,
        'o', 'c', 't', 'e', 't', 0,
        'a', 'p', 'p', 'e', 'n', 'd', 0, '1', 0
    };
    rlen = DadaTqftpServerHandlePacket(&srv, &ops, NULL, 0u, 103u, wrq_app, sizeof(wrq_app), resp, sizeof(resp));
    assert(rlen > 4u && resp[1] == DADA_TFTP_OP_OACK);
    dm_u8 data_bang[] = { 0, 3, 0, 1, '!' };
    rlen = DadaTqftpServerHandlePacket(&srv, &ops, NULL, 0u, 103u, data_bang, sizeof(data_bang), resp, sizeof(resp));
    assert(rlen == 4u && resp[1] == DADA_TFTP_OP_ACK && gFakeTftpWriteLen == 6u && memcmp(gFakeTftpWriteBuf, "hello!", 6u) == 0);

    /* 4. WRQ with unlink=0 (Qualcomm style) deletes mcfg.tmp */
    dm_u8 wrq_del[] = {
        0, 2,
        '/', 'r', 'e', 'a', 'd', 'w', 'r', 'i', 't', 'e', '/', 'm', 'c', 'f', 'g', '.', 't', 'm', 'p', 0,
        'o', 'c', 't', 'e', 't', 0,
        'u', 'n', 'l', 'i', 'n', 'k', 0, '0', 0
    };
    rlen = DadaTqftpServerHandlePacket(&srv, &ops, NULL, 0u, 104u, wrq_del, sizeof(wrq_del), resp, sizeof(resp));
    assert(rlen > 4u && resp[1] == DADA_TFTP_OP_OACK && gFakeTftpDeleted == 1 && gFakeTftpWriteLen == 0u);

    /* WRQ to /readonly/... must be rejected */
    dm_u8 wrq_ro[] = { 0, 2, '/', 'r', 'e', 'a', 'd', 'o', 'n', 'l', 'y', '/', 'x', 0, 'o', 'c', 't', 'e', 't', 0 };
    rlen = DadaTqftpServerHandlePacket(&srv, &ops, NULL, 0u, 101u, wrq_ro, sizeof(wrq_ro), resp, sizeof(resp));
    assert(rlen > 4u && resp[1] == DADA_TFTP_OP_ERROR);
}

static void test_qmi_clients(void) {
    dm_u8 buf[256];

    /* DMS GetRev response */
    dm_u32 p = DadaQmiBegin(buf, sizeof(buf), DADA_QMI_RESPONSE, 1u, DADA_DMS_GET_REV);
    p = DadaQmiAddResult(buf, sizeof(buf), p, 0u, 0u);
    p = DadaQmiAddTlv(buf, sizeof(buf), p, 0x01u, "MPSS.DE.7.0-CN", 14u);
    DadaQmiFinish(buf, p);
    DADA_DMS_INFO dms;
    assert(DadaDmsDecodeStringResp(buf, p, DADA_DMS_GET_REV, &dms) == 1);
    assert(dms.QmiResult == 0u && strcmp(dms.Text, "MPSS.DE.7.0-CN") == 0);

    /* UIM GetCardStatus response (1 slot present, USIM app) */
    p = DadaQmiBegin(buf, sizeof(buf), DADA_QMI_RESPONSE, 2u, DADA_UIM_GET_CARD_STATUS);
    p = DadaQmiAddResult(buf, sizeof(buf), p, 0u, 0u);
    dm_u8 uim_tlv[8 + 1 + 6 + 7 + 2 + 7] = {
        0, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, /* indices */
        1,                                        /* num_slot = 1 */
        1, 2, 3, 10, 0, 1,                        /* card_state=1 (Present), upin=2, num_app=1 */
        2, 7, 0, 0, 0, 0, 2,                      /* app_type=2 (USIM), aid_len=2 */
        0xA0, 0x00,                               /* AID */
        0, 2, 3, 10, 0, 0, 0                      /* pin fields */
    };
    p = DadaQmiAddTlv(buf, sizeof(buf), p, 0x10u, uim_tlv, sizeof(uim_tlv));
    DadaQmiFinish(buf, p);
    DADA_UIM_CARD_STATUS uim;
    assert(DadaUimDecodeCardStatus(buf, p, &uim) == 1);
    assert(uim.SlotCount == 1u && uim.CardState[0] == 1u && uim.PrimaryAppType[0] == 2u);

    /* NAS ServingSystem + SignalInfo */
    p = DadaQmiBegin(buf, sizeof(buf), DADA_QMI_RESPONSE, 3u, DADA_NAS_GET_SERVING_SYSTEM);
    p = DadaQmiAddResult(buf, sizeof(buf), p, 0u, 0u);
    dm_u8 ss_tlv[6] = { 1, 1, 1, 2, 1, 12 }; /* Registered, CS+PS, NR5G(12) */
    dm_u8 plmn_tlv[15] = { 0xCC, 0x01, 0x00, 0x00, 10, 'C','h','i','n','a','M','o','b','i','l' }; /* MCC 460, MNC 0 */
    p = DadaQmiAddTlv(buf, sizeof(buf), p, 0x01u, ss_tlv, sizeof(ss_tlv));
    p = DadaQmiAddTlv(buf, sizeof(buf), p, 0x12u, plmn_tlv, sizeof(plmn_tlv));
    DadaQmiFinish(buf, p);
    DADA_NAS_SERVING_SYSTEM ss;
    assert(DadaNasDecodeServingSystem(buf, p, &ss) == 1);
    assert(ss.RegState == 1u && ss.Mcc == 460u && ss.Mnc == 0u && ss.RadioIf[0] == 12u);
    assert(strcmp(ss.OperatorName, "ChinaMobil") == 0);

    p = DadaQmiBegin(buf, sizeof(buf), DADA_QMI_RESPONSE, 4u, DADA_NAS_GET_SIGNAL_INFO);
    p = DadaQmiAddResult(buf, sizeof(buf), p, 0u, 0u);
    dm_u8 nr_tlv[6] = { 0xA6, 0xFF, 0x96, 0x00, 0xF5, 0xFF }; /* RSRP=-90, SNR=150, RSRQ=-11 */
    p = DadaQmiAddTlv(buf, sizeof(buf), p, 0x17u, nr_tlv, sizeof(nr_tlv));
    DadaQmiFinish(buf, p);
    DADA_NAS_SIGNAL_INFO sig;
    assert(DadaNasDecodeSignalInfo(buf, p, &sig) == 1);
    assert(sig.HasNr5g == 1u && sig.Nr5gRsrp == -90 && sig.Nr5gSnr == 150 && sig.Nr5gRsrq == -11);
}

static void test_phase3_ipa_wds_qmap(void) {
    /* 1. QMI_IPA INIT_DRIVER request encoding & server handshake state machine */
    dm_u8 req[256], resp[128], ind[64];
    dm_u32 n = DadaIpaBuildInitDriverReq(req, sizeof(req), 7u, 0x0100u, 0u);
    assert(n > 60u && n <= 220u);
    DADA_QMI_MSG q;
    assert(DadaQmiDecode(req, n, &q) && q.MsgId == DADA_IPA_QMI_INIT_DRIVER && q.TxnId == 7u);
    dm_u32 cur = 0, seen_mask = 0;
    DADA_QMI_TLV tlv;
    while (DadaQmiTlvNext(q.Tlvs, q.TlvLen, &cur, &tlv)) {
        if (tlv.Type >= 0x10u && tlv.Type <= 0x24u) seen_mask |= (1u << (tlv.Type - 0x10u));
        if (tlv.Type == 0x17u) {
            assert(tlv.Len == 4u && tlv.Val[0] == 24u); /* AP_MODEM_RX ep 24 */
        }
        if (tlv.Type == 0x23u) {
            assert(tlv.Len == 10u && tlv.Val[8] == 128u && tlv.Val[9] == 195u);
        }
    }
    assert((seen_mask & 0x001FBBFFu) == 0x001FBBFFu);

    DADA_IPA_QMI_SERVER srv;
    DadaIpaQmiServerInit(&srv);
    dm_u8 ireg[32], idrv[32], irsp[32];
    dm_u32 rlen = DadaQmiBuildEmptyReq(ireg, sizeof(ireg), 1u, DADA_IPA_QMI_IND_REGISTER);
    int send_ind = 0;
    dm_u32 olen = DadaIpaHandleServerQmi(&srv, 0u, 30u, ireg, rlen, resp, sizeof(resp), &send_ind);
    assert(olen > 0u && !send_ind && srv.IndRegistered && !srv.UcReady);
    rlen = DadaQmiBuildEmptyReq(idrv, sizeof(idrv), 2u, DADA_IPA_QMI_DRIVER_INIT_DONE);
    olen = DadaIpaHandleServerQmi(&srv, 0u, 30u, idrv, rlen, resp, sizeof(resp), &send_ind);
    assert(olen > 0u && !send_ind && srv.UcReady && !srv.ModemReady);
    dm_u32 rpos = DadaQmiBegin(irsp, sizeof(irsp), DADA_QMI_RESPONSE, 1u, DADA_IPA_QMI_INIT_DRIVER);
    rpos = DadaQmiAddResult(irsp, sizeof(irsp), rpos, 0u, 0u);
    DadaQmiFinish(irsp, rpos);
    dm_u16 ires = 0xFFFFu, ierr = 0xFFFFu;
    assert(DadaIpaHandleClientResp(&srv, irsp, rpos, &ires, &ierr, &send_ind) && ires == 0u && ierr == 0u && send_ind);
    dm_u32 ilen = DadaIpaBuildInitCompleteInd(ind, sizeof(ind), 1u);
    assert(ilen > 0u && DadaQmiDecode(ind, ilen, &q) && q.Flags == DADA_QMI_INDICATION && q.MsgId == DADA_IPA_QMI_INIT_COMPLETE);
    /* Verify CONFIG_REQ (0x27) & INSTALL_FILTER_RULE (0x23) receive QMI_RESULT_SUCCESS */
    rlen = DadaQmiBuildEmptyReq(ireg, sizeof(ireg), 3u, 0x0027u);
    olen = DadaIpaHandleServerQmi(&srv, 0u, 33u, ireg, rlen, resp, sizeof(resp), &send_ind);
    assert(olen == 14u && !send_ind && DadaQmiDecode(resp, olen, &q) && q.Flags == DADA_QMI_RESPONSE && q.MsgId == 0x0027u);

    /* 2. DPM, WDA & WDS builders and decoders */
    assert(DADA_WDA_EP_TYPE_EMBEDDED == 4u);
    n = DadaDpmBuildOpenPort(req, sizeof(req), 9u, DADA_WDA_EP_TYPE_EMBEDDED, 1u, 2u, 24u);
    assert(n == 7u + 3u + 17u && DadaQmiDecode(req, n, &q) && q.MsgId == DADA_DPM_OPEN_PORT);
    n = DadaWdaBuildSetDataFormat(req, sizeof(req), 10u, DADA_WDA_AGGR_QMAPV5, 7168u, 1u);
    assert(n > 0u && DadaQmiDecode(req, n, &q) && q.MsgId == DADA_WDA_SET_DATA_FORMAT);
    n = DadaWdsBuildBindMux(req, sizeof(req), 11u, 1u, 1u);
    assert(n > 0u && DadaQmiDecode(req, n, &q) && q.MsgId == DADA_WDS_BIND_MUX_DATA_PORT);
    n = DadaWdsBuildStartNet(req, sizeof(req), 12u, "ctnet", 4u);
    assert(n > 0u && DadaQmiDecode(req, n, &q) && q.MsgId == DADA_WDS_START_NET);

    /* Synthetic WDS GET_CURRENT_SETTINGS response */
    dm_u32 p = DadaQmiBegin(resp, sizeof(resp), DADA_QMI_RESPONSE, 13u, DADA_WDS_GET_SETTINGS);
    p = DadaQmiAddResult(resp, sizeof(resp), p, 0u, 0u);
    dm_u8 ip[4] = { 4u, 3u, 2u, 10u }; /* 10.2.3.4 LE u32 */
    dm_u8 dns[4] = { 5u, 5u, 5u, 223u }; /* 223.5.5.5 */
    dm_u8 mtu[4] = { 0xD4u, 0x05u, 0u, 0u }; /* 1492 */
    p = DadaQmiAddTlv(resp, sizeof(resp), p, 0x1Eu, ip, 4u);
    p = DadaQmiAddTlv(resp, sizeof(resp), p, 0x15u, dns, 4u);
    p = DadaQmiAddTlv(resp, sizeof(resp), p, 0x29u, mtu, 4u);
    DadaQmiFinish(resp, p);
    DADA_WDS_SETTINGS ws;
    assert(DadaWdsDecodeSettings(resp, p, &ws) && ws.HasIpv4);
    assert(ws.Ipv4Addr == 0x0A020304u && ws.Dns1 == 0xDF050505u && ws.Mtu == 1492u);

    /* 3. QMAP v5 pack + multi-frame aggregated unpack + IPv4/ICMP checksum */
    dm_u8 ip1[128], ip2[128], aggr[512];
    dm_u32 l1 = DadaBuildIpv4IcmpEcho(ip1, sizeof(ip1), 0x0A020304u, 0xDF050505u, 0xDA15u, 1u, 32u);
    assert(l1 == 60u);
    assert(DadaInetChecksum(ip1, 20u) == 0u);
    assert(DadaInetChecksum(ip1 + 20u, 40u) == 0u);
    memcpy(ip2, ip1, l1);
    ip2[20] = 0u; ip2[22] = 0u; ip2[23] = 0u;
    dm_u16 cs = DadaInetChecksum(ip2 + 20u, 40u);
    ip2[22] = (dm_u8)(cs >> 8); ip2[23] = (dm_u8)(cs & 0xFFu);

    dm_u32 f1 = DadaQmapV5Pack(aggr, sizeof(aggr), 1u, ip1, l1);
    dm_u32 f2 = DadaQmapV5Pack(aggr + f1, sizeof(aggr) - f1, 1u, ip2, l1);
    assert(f1 == 68u && f2 == 68u);
    {
        dm_u8 v1buf[128];
        dm_u32 v1len = DadaQmapV1Pack(v1buf, sizeof(v1buf), 1u, ip1, l1);
        dm_u32 v1cur = 0;
        DADA_QMAP_FRAME v1f;
        assert(v1len == 64u && DadaQmapNextFrame(v1buf, v1len, &v1cur, &v1f) && v1f.PayloadLen == 60u && !v1f.HasNextHdr);
    }

    dm_u32 qcur = 0;
    DADA_QMAP_FRAME qf;
    assert(DadaQmapNextFrame(aggr, f1 + f2, &qcur, &qf) && qf.MuxId == 1u && qf.PayloadLen == 60u && !qf.IsCmd);
    assert(DadaQmapNextFrame(aggr, f1 + f2, &qcur, &qf) && qf.MuxId == 1u && qf.PayloadLen == 60u);
    dm_u32 rsrc = 0, rdst = 0; dm_u8 ttl = 0; dm_u16 rid = 0, rseq = 0;
    assert(DadaParseIpv4IcmpReply(aggr + qf.PayloadOff, qf.PayloadLen, &rsrc, &rdst, &ttl, &rid, &rseq));
    assert(rsrc == 0x0A020304u && rdst == 0xDF050505u && ttl == 64u && rid == 0xDA15u && rseq == 1u);
    assert(!DadaQmapNextFrame(aggr, f1 + f2, &qcur, &qf));

    /* 4. Phase 3B WWAN subnet calculation + ARP responder + Ethernet <-> QMAP v5 bridge */
    {
        dm_u32 mask = 0, gw = 0; dm_u8 pref = 0;
        DadaWwanComputeSubnet(0x0A05AEB1u /* 10.5.174.177 */, &mask, &gw, &pref);
        assert(pref == 30u && mask == 0xFFFFFFFCu && gw == 0x0A05AEB2u);
        DadaWwanComputeSubnet(0x0A05AE00u /* .0 */, &mask, &gw, &pref);
        assert(pref == 16u && gw != 0x0A05AE00u && (gw & mask) == (0x0A05AE00u & mask));
        DadaWwanComputeSubnet(0x0A05AE03u /* .3 */, &mask, &gw, &pref);
        assert(pref == 29u && mask == 0xFFFFFFF8u && gw == 0x0A05AE01u);

        static const dm_u8 lmac[6] = { 0x02, 0xDA, 0xDA, 0x56, 0x00, 0x01 };
        static const dm_u8 gmac[6] = { 0x02, 0xDA, 0xDA, 0x56, 0x00, 0xFE };
        dm_u8 arp_req[42] = { 0 };
        memset(arp_req, 0xFF, 6u);
        memcpy(arp_req + 6u, lmac, 6u);
        arp_req[12] = 0x08; arp_req[13] = 0x06;
        arp_req[15] = 1; arp_req[16] = 0x08; arp_req[18] = 6; arp_req[19] = 4; arp_req[21] = 1;
        memcpy(arp_req + 22u, lmac, 6u);
        arp_req[28] = 10; arp_req[29] = 5; arp_req[30] = 174; arp_req[31] = 177;
        arp_req[38] = 10; arp_req[39] = 5; arp_req[40] = 174; arp_req[41] = 178;

        dm_u8 qbuf[160], arp_rep[64];
        dm_u32 qlen = 0, alen = 0;
        assert(DadaWwanHandleTxEth(arp_req, sizeof(arp_req), lmac, gmac, 0x0A05AEB1u, 0x0A05AEB2u, 1u, DADA_WDA_AGGR_QMAPV5,
                                   qbuf, sizeof(qbuf), &qlen, arp_rep, sizeof(arp_rep), &alen) == 2);
        assert(alen == 42u && qlen == 0u && arp_rep[21] == 2u && memcmp(arp_rep + 22u, gmac, 6u) == 0);
        assert(arp_rep[28] == 10 && arp_rep[31] == 178 && arp_rep[38] == 10 && arp_rep[41] == 177);

        /* DAD probe for own IP must be ignored */
        arp_req[41] = 177;
        assert(DadaWwanHandleTxEth(arp_req, sizeof(arp_req), lmac, gmac, 0x0A05AEB1u, 0x0A05AEB2u, 1u, DADA_WDA_AGGR_QMAPV5,
                                   qbuf, sizeof(qbuf), &qlen, arp_rep, sizeof(arp_rep), &alen) == 0);

        /* IPv4 Ethernet TX (with trailing Ethernet pad) -> stripped QMAP v5 -> RX wrapped Ethernet */
        dm_u8 eth_tx[80] = { 0 };
        memcpy(eth_tx, gmac, 6u);
        memcpy(eth_tx + 6u, lmac, 6u);
        eth_tx[12] = 0x08; eth_tx[13] = 0x00;
        memcpy(eth_tx + 14u, ip1, l1);
        assert(DadaWwanHandleTxEth(eth_tx, 14u + l1 + 6u /* extra pad */, lmac, gmac, 0x0A05AEB1u, 0x0A05AEB2u, 1u,
                                   DADA_WDA_AGGR_QMAPV5, qbuf, sizeof(qbuf), &qlen, arp_rep, sizeof(arp_rep), &alen) == 1);
        assert(qlen == 8u + l1 && alen == 0u);
        dm_u32 c2 = 0; DADA_QMAP_FRAME f3;
        assert(DadaQmapNextFrame(qbuf, qlen, &c2, &f3) && f3.MuxId == 1u && f3.PayloadLen == l1);
        dm_u8 eth_rx[128];
        dm_u32 elen = DadaWwanWrapRxIpv4(qbuf + f3.PayloadOff, f3.PayloadLen, lmac, gmac, eth_rx, sizeof(eth_rx));
        assert(elen == 14u + l1 && memcmp(eth_rx, lmac, 6u) == 0 && memcmp(eth_rx + 6u, gmac, 6u) == 0 && eth_rx[12] == 0x08);
    }
}

static int gMockRpmbCalls = 0;
static int mock_rpmb_io(void *ctx, const dm_u8 *req_frame512, dm_u8 *resp_buf, dm_u32 resp_frames) {
    (void)ctx;
    assert(DadaRpmbFrameIsReadOnly(req_frame512) == 1);
    gMockRpmbCalls++;
    for (dm_u32 i = 0; i < resp_frames; i++) {
        memset(resp_buf + i * 512u, (int)(0xA0u + i), 512u);
        resp_buf[i * 512u + 510u] = 0x00;
        resp_buf[i * 512u + 511u] = 0x04;
    }
    return 0;
}

static void test_qtee_proto(void) {
    /* 1. RPMB frame validator: ONLY 0x0002/0x0004/0x0005 allowed; 0x0001/0x0003 MUST be rejected */
    dm_u8 frame[512];
    memset(frame, 0, sizeof(frame));
    frame[510] = 0; frame[511] = 0x01; assert(DadaRpmbFrameIsReadOnly(frame) == 0);
    frame[510] = 0; frame[511] = 0x02; assert(DadaRpmbFrameIsReadOnly(frame) == 1);
    frame[510] = 0; frame[511] = 0x03; assert(DadaRpmbFrameIsReadOnly(frame) == 0);
    frame[510] = 0; frame[511] = 0x04; assert(DadaRpmbFrameIsReadOnly(frame) == 1);
    frame[510] = 0; frame[511] = 0x05; assert(DadaRpmbFrameIsReadOnly(frame) == 1);
    frame[510] = 0; frame[511] = 0x99; assert(DadaRpmbFrameIsReadOnly(frame) == 0);

    /* 2. RPMB dispatcher: INIT v2, READ (allowed), READ carrying AUTH_WRITE (rejected), WRITE cmd (rejected) */
    static dm_u8 shm[DADA_QTEE_SHM_SIZE_RPMB];
    DADA_RPMB_INFO rinfo = { 32768u, 32u, DADA_RPMB_DEV_TYPE_UFS, 0u };
    DADA_RPMB_STATS rstats;
    memset(&rstats, 0, sizeof(rstats));

    memset(shm, 0, sizeof(shm));
    *(dm_u32 *)(shm + 0) = DADA_RPMB_CMD_INIT;
    *(dm_u32 *)(shm + 4) = 2u;
    assert(DadaRpmbDispatch(shm, sizeof(shm), &rinfo, mock_rpmb_io, NULL, &rstats) == 0);
    assert(*(dm_u32 *)(shm + 8) == 0u && *(dm_u32 *)(shm + 12) == 32768u &&
           *(dm_u32 *)(shm + 16) == 32u && *(dm_u32 *)(shm + 20) == DADA_RPMB_DEV_TYPE_UFS);

    /* READ 2 frames with AUTH_READ (0x0004) */
    gMockRpmbCalls = 0;
    memset(shm, 0, sizeof(shm));
    *(dm_u32 *)(shm + 0) = DADA_RPMB_CMD_READ;
    *(dm_u32 *)(shm + 4) = 2u;
    *(dm_u32 *)(shm + 8) = 512u;
    *(dm_u32 *)(shm + 12) = 24u;
    *(dm_u32 *)(shm + 16) = 2u;
    shm[24 + 510] = 0x00; shm[24 + 511] = 0x04;
    assert(DadaRpmbDispatch(shm, sizeof(shm), &rinfo, mock_rpmb_io, NULL, &rstats) == 0);
    assert(gMockRpmbCalls == 1 && *(dm_i32 *)(shm + 4) == 0 && *(dm_u32 *)(shm + 8) == 1024u && shm[20] == 0xA0 && shm[20 + 512] == 0xA1);

    /* READ smuggling AUTH_WRITE (0x0003) MUST be rejected with ZERO IO calls */
    gMockRpmbCalls = 0;
    memset(shm, 0, sizeof(shm));
    *(dm_u32 *)(shm + 0) = DADA_RPMB_CMD_READ;
    *(dm_u32 *)(shm + 4) = 1u;
    *(dm_u32 *)(shm + 8) = 512u;
    *(dm_u32 *)(shm + 12) = 24u;
    *(dm_u32 *)(shm + 16) = 2u;
    shm[24 + 510] = 0x00; shm[24 + 511] = 0x03;
    assert(DadaRpmbDispatch(shm, sizeof(shm), &rinfo, mock_rpmb_io, NULL, &rstats) == 0);
    assert(gMockRpmbCalls == 0 && *(dm_i32 *)(shm + 4) == -1 && rstats.RejectedWrites == 1u);

    /* Direct WRITE command (0x103) MUST be rejected */
    memset(shm, 0, sizeof(shm));
    *(dm_u32 *)(shm + 0) = DADA_RPMB_CMD_WRITE;
    assert(DadaRpmbDispatch(shm, sizeof(shm), &rinfo, mock_rpmb_io, NULL, &rstats) == 0);
    assert(*(dm_i32 *)(shm + 4) == -1 && rstats.RejectedWrites == 2u);

    /* 3. Memory-only SecureFS (10) & GPFS (28672) */
    DADA_MEMFS mfs;
    DadaMemfsInit(&mfs);
    static const dm_u8 store0_data[16] = "PFM_STORE0_TEST!";
    assert(DadaMemfsAddFile(&mfs, "store_0", store0_data, 16u) == 0);
    assert(DadaMemfsFindFile(&mfs, "/mnt/vendor/persist/data/pfm/licenses/store_0") == 0);
    assert(DadaMemfsFindFile(&mfs, "/persist/data/../pfm/licenses/store_0") == -1); /* traversal blocked */
    assert(DadaMemfsIsDirPath("/mnt/vendor/persist/data/pfm/licenses") == 1);

    /* FS OPEN -> READ -> FSTAT -> CLOSE -> WRITE rejected */
    memset(shm, 0, sizeof(shm));
    *(dm_u32 *)(shm + 0) = 0x202u; /* OPEN */
    strcpy((char *)(shm + 4), "/persist/data/pfm/licenses/store_0");
    assert(DadaFsDispatch(&mfs, shm, sizeof(shm)) == 0);
    dm_i32 fd = *(dm_i32 *)(shm + 4);
    assert(fd >= 10);

    memset(shm, 0, sizeof(shm));
    *(dm_u32 *)(shm + 0) = 0x207u; /* READ */
    *(dm_i32 *)(shm + 4) = fd;
    *(dm_u32 *)(shm + 8) = 100u;
    assert(DadaFsDispatch(&mfs, shm, sizeof(shm)) == 0);
    assert(*(dm_i32 *)(shm + 4 + 20000) == 16 && memcmp(shm + 4, store0_data, 16u) == 0);

    memset(shm, 0, sizeof(shm));
    *(dm_u32 *)(shm + 0) = 0x208u; /* WRITE -> EROFS */
    assert(DadaFsDispatch(&mfs, shm, sizeof(shm)) == 0);
    assert(*(dm_i32 *)(shm + 4) == -1 && mfs.RejectedWrites == 1u);

    memset(shm, 0, sizeof(shm));
    *(dm_u32 *)(shm + 0) = 0x209u; /* CLOSE */
    *(dm_i32 *)(shm + 4) = fd;
    assert(DadaFsDispatch(&mfs, shm, sizeof(shm)) == 0 && *(dm_i32 *)(shm + 4) == 0);

    /* GPFS VERSION + PERSIST_FILE_READ + WRITE rejected */
    static dm_u8 gp_shm[DADA_QTEE_SHM_SIZE_GPFS];
    memset(gp_shm, 0, 1024u);
    *(dm_u32 *)(gp_shm + 0) = 0x0Cu; /* VERSION */
    assert(DadaGpfsDispatch(&mfs, gp_shm, sizeof(gp_shm)) == 0);
    assert(*(dm_u32 *)(gp_shm + 4) == 2u && *(dm_i32 *)(gp_shm + 8) == 0);

    memset(gp_shm, 0, 1024u);
    *(dm_u32 *)(gp_shm + 0) = 0x08u; /* PERSIST_FILE_READ */
    strcpy((char *)(gp_shm + 4), "pfm/licenses/store_0");
    *(dm_i32 *)(gp_shm + 4 + 256) = 4;
    *(dm_u32 *)(gp_shm + 8 + 256) = 6u;
    assert(DadaGpfsDispatch(&mfs, gp_shm, sizeof(gp_shm)) == 0);
    assert(*(dm_i32 *)(gp_shm + 4) == 0 && *(dm_u32 *)(gp_shm + 8) == 6u && memcmp(gp_shm + 12, "STORE0", 6u) == 0);

    /* 4. lxcom (MINK-over-QRTR 5013) */
    dm_u8 lx_req[40];
    memset(lx_req, 0, sizeof(lx_req));
    *(dm_u32 *)(lx_req + 0) = 40u;
    *(dm_u32 *)(lx_req + 4) = DADA_LXCOM_REQUEST;
    *(dm_u32 *)(lx_req + 8) = 7u;   /* invoke_id */
    *(dm_i32 *)(lx_req + 12) = 0;   /* handle */
    *(dm_i32 *)(lx_req + 16) = 0;   /* op = OPEN */
    *(dm_i32 *)(lx_req + 20) = 0x1001; /* 1 IB, 1 OO */
    *(dm_u32 *)(lx_req + 24) = 4u;  /* ib0 len */
    *(dm_u32 *)(lx_req + 32) = 124u; /* uid=124 */
    DADA_LXCOM_REQ parsed;
    assert(DadaLxcomParseReq(lx_req, sizeof(lx_req), &parsed) == 1);
    assert(parsed.InvokeId == 7u && parsed.Op == 0 && parsed.NumIb == 1u && parsed.NumOo == 1u &&
           parsed.Ib0Len == 4u && *(const dm_u32 *)parsed.Ib0 == 124u);
    dm_u8 lx_rsp[32];
    assert(DadaLxcomBuildSuccObj(lx_rsp, sizeof(lx_rsp), 7u, 2u, 1u) == 16u);

    /* 5. QTEELS (1059) symmetric 4-TLV request decode & indication build (incl. 1052B max boundary) */
    {
        dm_u8 qteels_req[168];
        memset(qteels_req, 0, sizeof(qteels_req));
        /* Exact captured header from live Xiaomi 15 MPSS QTEELS request (len=168, msg=0x20, txn=1) */
        static const dm_u8 hdr[] = {
            0x00, 0x01, 0x00, 0x20, 0x00, 0xA1, 0x00,
            0x01, 0x04, 0x00, 0x01, 0x00, 0x00, 0x00,
            0x02, 0x02, 0x00, 0x01, 0x00,
            0x03, 0x01, 0x00, 0x01,
            0x04, 0x8E, 0x00, 0x8C, 0x00,
            0x01, 0x00, 0x05, 0x00, 0x01, 0x00, 0x02, 0x01
        };
        memcpy(qteels_req, hdr, sizeof(hdr));
        DADA_QTEELS_REQ qr;
        assert(DadaQteelsParseReq(qteels_req, sizeof(qteels_req), &qr) == 1);
        assert(qr.QmiTxn == 1u && qr.MsgId == 0x20u && qr.Field0 == 1u);
        assert(qr.HasTransaction == 1u && qr.Transaction == 1u);
        assert(qr.HasSecure == 1u && qr.Secure == 1u);
        assert(qr.BlobTag == 0x04u && qr.PayloadLen == 140u && qr.Payload[0] == 0x01u && qr.Payload[2] == 0x05u);

        /* Non-secure request (t=3 == 0) */
        qteels_req[22] = 0u;
        assert(DadaQteelsParseReq(qteels_req, sizeof(qteels_req), &qr) == 1 && qr.Secure == 0u);

        /* Indication encoding & round-trip check + exact 1052B (0x41c) max length */
        static dm_u8 max_payload[DADA_QTEELS_MAX_PAYLOAD];
        static dm_u8 ind_buf[DADA_QTEELS_MAX_IND_LEN + 16u];
        memset(max_payload, 0xA5, sizeof(max_payload));
        dm_u32 ilen = DadaQteelsBuildInd(ind_buf, sizeof(ind_buf), 1u, 0x20u, 0u, 1u, 1u, max_payload, DADA_QTEELS_MAX_PAYLOAD);
        assert(ilen == DADA_QTEELS_MAX_IND_LEN); /* 1052 == 0x41c */
        DADA_QTEELS_REQ ind_parsed;
        assert(DadaQteelsParseReq(ind_buf, ilen, &ind_parsed) == 1);
        assert(ind_parsed.Field0 == 0u && ind_parsed.Transaction == 1u && ind_parsed.Secure == 1u);
        assert(ind_parsed.BlobTag == 0x04u && ind_parsed.PayloadLen == DADA_QTEELS_MAX_PAYLOAD && ind_parsed.Payload[0] == 0xA5u);
        assert(DadaQteelsBuildInd(ind_buf, sizeof(ind_buf), 1u, 0x20u, 0u, 1u, 1u, max_payload, DADA_QTEELS_MAX_PAYLOAD + 1u) == 0u);
    }
}

static dm_u32 make_mbim_cmd(dm_u8 *buf, dm_u32 txn, const dm_u8 uuid[16], dm_u32 cid, dm_u32 ctype, const dm_u8 *info, dm_u32 ilen) {
    memset(buf, 0, 48u);
    *(dm_u32 *)(buf + 0) = DADA_MBIM_COMMAND_MSG;
    *(dm_u32 *)(buf + 4) = 48u + ilen;
    *(dm_u32 *)(buf + 8) = txn;
    *(dm_u32 *)(buf + 12) = 1u;
    *(dm_u32 *)(buf + 16) = 0u;
    memcpy(buf + 20, uuid, 16u);
    *(dm_u32 *)(buf + 36) = cid;
    *(dm_u32 *)(buf + 40) = ctype;
    *(dm_u32 *)(buf + 44) = ilen;
    if (info && ilen) memcpy(buf + 48, info, ilen);
    return 48u + ilen;
}

static int mock_mbim_set_radio(void *ctx, dm_u32 on, DADA_MBIM_STATE *st) {
    *(dm_u32 *)ctx = on + 10u;
    st->SwRadioState = on;
    return 1;
}

static int mock_mbim_connect(void *ctx, dm_u32 sid, dm_u32 act, const char *apn, dm_u32 ipt, DADA_MBIM_STATE *st) {
    (void)sid;
    strcpy((char *)ctx, apn);
    st->ActivationState = act ? DADA_MBIM_ACT_ACTIVATED : DADA_MBIM_ACT_DEACTIVATED;
    st->IpType = ipt;
    st->Ipv4HostOrder = 0x0A1772E5u; /* 10.23.114.229 */
    st->Ipv4PrefixLen = 30u;
    st->Ipv4GwHostOrder = 0x0A1772E6u;
    st->Ipv4Dns1HostOrder = 0xCA608056u; /* 202.96.128.86 */
    st->Ipv4Dns2HostOrder = 0xCA608685u;
    st->Mtu = 1500u;
    return 1;
}

static int mock_mbim_switch_slot(void *ctx, dm_u32 slot, DADA_MBIM_STATE *st) {
    *(dm_u32 *)ctx = slot + 100u;
    st->ActiveSlot = slot;
    return 1;
}

static void test_mbim_ex2(void) {
    DADA_MBIM_STATE st;
    DadaMbimStateInit(&st);
    strcpy(st.DeviceId, "861234567890123");
    strcpy(st.SubscriberId, "460110123456789");
    strcpy(st.SimIccId, "89861124000000000001");
    st.ReadyState = DADA_MBIM_READY_INITIALIZED;
    st.SlotStates[0] = DADA_MBIM_SLOT_ACTIVE;
    st.SlotStates[1] = DADA_MBIM_SLOT_OFF_EMPTY;
    st.SwRadioState = 1u;
    st.RegisterState = DADA_MBIM_REG_HOME;
    st.DataClass = DADA_MBIM_DC_5G_SA;
    st.PacketState = DADA_MBIM_PS_ATTACHED;
    st.FrequencyRange = 1u;
    strcpy(st.ProviderId, "46011");
    strcpy(st.ProviderName, "China Telecom");
    st.RsrpDbm = -89;
    st.SnrTenthDb = 215;
    st.Rssi = DadaMbimRsrpToRssi(st.RsrpDbm);
    assert(st.Rssi >= 15u && st.Rssi <= 25u);

    dm_u32 radio_hook = 0, slot_hook = 0;
    char apn_hook[64] = "";
    DADA_MBIM_OPS ops = { mock_mbim_set_radio, mock_mbim_connect, mock_mbim_switch_slot, NULL, NULL, NULL, NULL };
    dm_u8 req[256], rsp[1024];

    /* 1. OPEN_MSG */
    memset(req, 0, 16u);
    *(dm_u32 *)(req + 0) = DADA_MBIM_OPEN_MSG;
    *(dm_u32 *)(req + 4) = 16u;
    *(dm_u32 *)(req + 8) = 1u;
    *(dm_u32 *)(req + 12) = 4096u;
    dm_u32 rlen = DadaMbimHandleMessage(&st, &ops, &radio_hook, req, 16u, rsp, sizeof(rsp));
    assert(rlen == 16u && *(dm_u32 *)(rsp + 0) == DADA_MBIM_OPEN_DONE && *(dm_u32 *)(rsp + 12) == 0u && st.Opened == 1u);

    /* 2. DEVICE_CAPS (64B fixed header + UTF-16LE strings capped per MBIM 1.0 Table 10-7) */
    strcpy(st.FirmwareInfo, "MPSS.DE.7.0.c5-00042-PAKALA_GEN_PACK-1.119719.115  1  [Sep 16 2026]");
    dm_u32 qlen = make_mbim_cmd(req, 2u, DADA_MBIM_UUID_BASIC_CONNECT, DADA_MBIM_CID_DEVICE_CAPS, DADA_MBIM_CMD_QUERY, NULL, 0u);
    rlen = DadaMbimHandleMessage(&st, &ops, &radio_hook, req, qlen, rsp, sizeof(rsp));
    assert(rlen > 48u + 64u && *(dm_u32 *)(rsp + 40) == 0u);
    assert(*(dm_u32 *)(rsp + 48 + 16) == (DADA_MBIM_DC_LTE | DADA_MBIM_DC_5G));
    assert(*(dm_u32 *)(rsp + 48 + 40) == 64u && *(dm_u32 *)(rsp + 48 + 44) == 30u); /* 15-digit IMEI * 2 */
    assert(*(dm_u32 *)(rsp + 48 + 52) == 60u); /* FirmwareInfo strictly capped at 30 chars (60B) */

    /* 3. SUBSCRIBER_READY_STATUS */
    qlen = make_mbim_cmd(req, 3u, DADA_MBIM_UUID_BASIC_CONNECT, DADA_MBIM_CID_SUBSCRIBER_READY, DADA_MBIM_CMD_QUERY, NULL, 0u);
    rlen = DadaMbimHandleMessage(&st, &ops, &radio_hook, req, qlen, rsp, sizeof(rsp));
    assert(rlen > 48u + 28u && *(dm_u32 *)(rsp + 48 + 0) == DADA_MBIM_READY_INITIALIZED);
    assert(*(dm_u32 *)(rsp + 48 + 8) == 30u && *(dm_u32 *)(rsp + 48 + 16) == 40u);

    /* 4. REGISTER_STATE_V2 (52B hdr + PreferredDataClasses), PACKET_SERVICE_V2 (32B), SIGNAL_STATE_V2 (52B) */
    qlen = make_mbim_cmd(req, 40u, DADA_MBIM_UUID_BASIC_CONNECT, DADA_MBIM_CID_REGISTER_STATE, DADA_MBIM_CMD_QUERY, NULL, 0u);
    rlen = DadaMbimHandleMessage(&st, &ops, &radio_hook, req, qlen, rsp, sizeof(rsp));
    assert(rlen > 48u + 52u && *(dm_u32 *)(rsp + 48 + 4) == DADA_MBIM_REG_HOME &&
           *(dm_u32 *)(rsp + 48 + 12) == (DADA_MBIM_DC_LTE | DADA_MBIM_DC_5G) &&
           *(dm_u32 *)(rsp + 48 + 20) == 52u &&
           *(dm_u32 *)(rsp + 48 + 44) == 2u &&
           *(dm_u32 *)(rsp + 48 + 48) == (DADA_MBIM_DC_LTE | DADA_MBIM_DC_5G));

    qlen = make_mbim_cmd(req, 4u, DADA_MBIM_UUID_BASIC_CONNECT, DADA_MBIM_CID_PACKET_SERVICE, DADA_MBIM_CMD_QUERY, NULL, 0u);
    rlen = DadaMbimHandleMessage(&st, &ops, &radio_hook, req, qlen, rsp, sizeof(rsp));
    assert(rlen == 48u + 32u && *(dm_u32 *)(rsp + 48 + 4) == DADA_MBIM_PS_ATTACHED &&
           *(dm_u32 *)(rsp + 48 + 8) == DADA_MBIM_DC_5G_SA && *(dm_u32 *)(rsp + 48 + 28) == 1u);

    qlen = make_mbim_cmd(req, 5u, DADA_MBIM_UUID_BASIC_CONNECT, DADA_MBIM_CID_SIGNAL_STATE, DADA_MBIM_CMD_QUERY, NULL, 0u);
    rlen = DadaMbimHandleMessage(&st, &ops, &radio_hook, req, qlen, rsp, sizeof(rsp));
    /* MBIM_RSRP_SNR_INFO layout: [32]=RSRP(-89+157=68), [36]=SNR(215/5+46=89), [40]=RsrpThr(0xFFFFFFFF), [44]=SnrThr, [48]=SystemType */
    assert(rlen == 48u + 52u && *(dm_u32 *)(rsp + 48 + 20) == 28u && *(dm_u32 *)(rsp + 48 + 24) == 24u &&
           *(dm_u32 *)(rsp + 48 + 28) == 1u &&
           *(dm_u32 *)(rsp + 48 + 32) == 68u &&
           *(dm_u32 *)(rsp + 48 + 36) == 89u &&
           *(dm_u32 *)(rsp + 48 + 40) == 0xFFFFFFFFu &&
           *(dm_u32 *)(rsp + 48 + 44) == 0xFFFFFFFFu &&
           *(dm_u32 *)(rsp + 48 + 48) == DADA_MBIM_DC_5G_SA);

    qlen = make_mbim_cmd(req, 51u, DADA_MBIM_UUID_BASIC_CONNECT, DADA_MBIM_CID_EMERGENCY_MODE, DADA_MBIM_CMD_QUERY, NULL, 0u);
    rlen = DadaMbimHandleMessage(&st, &ops, &radio_hook, req, qlen, rsp, sizeof(rsp));
    assert(rlen == 48u + 4u && *(dm_u32 *)(rsp + 40) == 0u && *(dm_u32 *)(rsp + 48 + 0) == 0u);

    /* 5. CONNECT (SET with UTF-16LE "ctnet") -> IP_CONFIGURATION (BE IPv4) */
    dm_u8 conn_in[80];
    memset(conn_in, 0, sizeof(conn_in));
    *(dm_u32 *)(conn_in + 0) = 0u;  /* SessionId */
    *(dm_u32 *)(conn_in + 4) = 1u;  /* Activate */
    *(dm_u32 *)(conn_in + 8) = 60u; /* AccessStringOffset */
    *(dm_u32 *)(conn_in + 12) = 10u;/* "ctnet" = 10 bytes UTF-16LE */
    *(dm_u32 *)(conn_in + 40) = 1u; /* IPv4 */
    conn_in[60] = 'c'; conn_in[62] = 't'; conn_in[64] = 'n'; conn_in[66] = 'e'; conn_in[68] = 't';
    qlen = make_mbim_cmd(req, 6u, DADA_MBIM_UUID_BASIC_CONNECT, DADA_MBIM_CID_CONNECT, DADA_MBIM_CMD_SET, conn_in, 72u);
    rlen = DadaMbimHandleMessage(&st, &ops, apn_hook, req, qlen, rsp, sizeof(rsp));
    assert(rlen == 48u + 36u && *(dm_u32 *)(rsp + 40) == 0u && *(dm_u32 *)(rsp + 48 + 4) == DADA_MBIM_ACT_ACTIVATED);
    assert(strcmp(apn_hook, "ctnet") == 0);

    dm_u32 sid0 = 0u;
    qlen = make_mbim_cmd(req, 7u, DADA_MBIM_UUID_BASIC_CONNECT, DADA_MBIM_CID_IP_CONFIGURATION, DADA_MBIM_CMD_QUERY, (const dm_u8 *)&sid0, 4u);
    rlen = DadaMbimHandleMessage(&st, &ops, apn_hook, req, qlen, rsp, sizeof(rsp));
    assert(rlen == 48u + 80u && *(dm_u32 *)(rsp + 48 + 4) == 0x0Fu && *(dm_u32 *)(rsp + 48 + 52) == 1500u);
    assert(rsp[48 + 64] == 10u && rsp[48 + 65] == 23u && rsp[48 + 66] == 114u && rsp[48 + 67] == 229u); /* Big-Endian IPv4 */

    /* 6. MS Basic Connect Extensions: SYS_CAPS (20B), SLOT_MAPPINGS (16B + SET), VERSION (4B) */
    qlen = make_mbim_cmd(req, 8u, DADA_MBIM_UUID_MS_BC_EXT, DADA_MBIM_CID_MS_SYS_CAPS, DADA_MBIM_CMD_QUERY, NULL, 0u);
    rlen = DadaMbimHandleMessage(&st, &ops, &slot_hook, req, qlen, rsp, sizeof(rsp));
    assert(rlen == 48u + 20u && *(dm_u32 *)(rsp + 48 + 0) == 1u && *(dm_u32 *)(rsp + 48 + 4) == 2u);

    dm_u8 slot_set[16];
    *(dm_u32 *)(slot_set + 0) = 1u;  /* MapCount */
    *(dm_u32 *)(slot_set + 4) = 12u; /* Offset */
    *(dm_u32 *)(slot_set + 8) = 4u;  /* Size */
    *(dm_u32 *)(slot_set + 12) = 1u; /* Switch to slot 1 */
    qlen = make_mbim_cmd(req, 9u, DADA_MBIM_UUID_MS_BC_EXT, DADA_MBIM_CID_MS_SLOT_MAPPINGS, DADA_MBIM_CMD_SET, slot_set, 16u);
    rlen = DadaMbimHandleMessage(&st, &ops, &slot_hook, req, qlen, rsp, sizeof(rsp));
    assert(rlen == 48u + 16u && slot_hook == 101u && *(dm_u32 *)(rsp + 48 + 12) == 1u);

    /* 6b. SMS_CONFIGURATION exact 24B header (48+24=72) */
    qlen = make_mbim_cmd(req, 10u, DADA_MBIM_UUID_SMS, DADA_MBIM_CID_SMS_CONFIG, DADA_MBIM_CMD_QUERY, NULL, 0u);
    rlen = DadaMbimHandleMessage(&st, &ops, &slot_hook, req, qlen, rsp, sizeof(rsp));
    assert(rlen == 48u + 24u && *(dm_u32 *)(rsp + 40) == 0u && *(dm_u32 *)(rsp + 48 + 0) == 1u);

    /* 7. Indications & SIM BCD decoders */
    assert(DadaMbimBuildIndSubscriberReady(&st, rsp, sizeof(rsp)) > 44u + 28u && *(dm_u32 *)(rsp + 0) == DADA_MBIM_INDICATE_STATUS_MSG);
    assert(DadaMbimBuildIndIpConfig(&st, 0u, rsp, sizeof(rsp)) == 44u + 80u);
    {
        static const dm_u8 iccid_bcd[10] = { 0x98, 0x68, 0x11, 0x42, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10 };
        char out[32];
        DadaUimDecodeIccidBcd(iccid_bcd, 10u, out, sizeof(out));
        assert(strcmp(out, "89861124000000000001") == 0);
        static const dm_u8 imsi_bcd[9] = { 0x08, 0x49, 0x06, 0x11, 0x10, 0x32, 0x54, 0x76, 0x98 };
        DadaUimDecodeImsiBcd(imsi_bcd, 9u, out, sizeof(out));
        assert(strcmp(out, "460110123456789") == 0);
    }
}

static int mock_sms_send_hook(void *ctx, const dm_u8 *pdu, dm_u16 pdu_len, dm_u32 *msg_ref_out, DADA_MBIM_STATE *st) {
    (void)st;
    dm_u32 *last_len = (dm_u32 *)ctx;
    *last_len = pdu_len;
    assert(pdu_len > 5u && pdu[0] == 0x00u);
    *msg_ref_out = 42u;
    return 1;
}

static void test_ims_dcm(void) {
    /* 1. IPv6 RFC 5952 formatting & link-local/unspecified rejection */
    static const dm_u8 v6_good[16] = { 0x24, 0x0e, 0x03, 0xb4, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x12, 0x34, 0x00, 0x01 };
    static const dm_u8 v6_ll[16]   = { 0xfe, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01 };
    static const dm_u8 v6_zero[16] = { 0 };
    char ip[64];
    assert(DadaImsFormatIpv6(v6_good, ip, sizeof(ip)) == 1);
    assert(strcmp(ip, "240e:3b4::1234:1") == 0);
    assert(DadaImsFormatIpv6(v6_ll, ip, sizeof(ip)) == 0);
    assert(DadaImsFormatIpv6(v6_zero, ip, sizeof(ip)) == 0);
    assert(DadaImsFormatIpv4(0x0A1772E5u, ip, sizeof(ip)) == 1);
    assert(strcmp(ip, "10.23.114.229") == 0);
    assert(DadaImsFormatIpv4(0xA9FE0102u, ip, sizeof(ip)) == 0);

    /* 2. QMI_IMSDCM 0x20 PDP_ACTIVATE parse + response + indication */
    dm_u8 req[128], rsp[256];
    dm_u32 pos = DadaQmiBegin(req, sizeof(req), DADA_QMI_REQUEST, 7u, DADA_IMSDCM_PDP_ACTIVATE);
    dm_u8 t1[1 + 3 + 16];
    memset(t1, 0, sizeof(t1));
    t1[0] = 3u; t1[1] = 'i'; t1[2] = 'm'; t1[3] = 's';
    t1[4 + 4] = 2u;    /* rat = 2 */
    t1[4 + 8] = 1u;    /* family = 1 (IPv6) */
    t1[4 + 12] = 2u;   /* profile = 2 */
    t1[4 + 14] = 0xFFu; t1[4 + 15] = 0xFFu; /* profile_3gpp2 = 0xffff */
    pos = DadaQmiAddTlv(req, sizeof(req), pos, 0x01u, t1, sizeof(t1));
    dm_u32 seq = 11u, sub = 0u, slot = 1u, inst = 99u;
    pos = DadaQmiAddTlv(req, sizeof(req), pos, 0x10u, &seq, 4u);
    pos = DadaQmiAddTlv(req, sizeof(req), pos, 0x11u, &sub, 4u);
    pos = DadaQmiAddTlv(req, sizeof(req), pos, 0x12u, &slot, 4u);
    pos = DadaQmiAddTlv(req, sizeof(req), pos, 0x13u, &inst, 4u);
    DadaQmiFinish(req, pos);

    DADA_IMSDCM_ACTIVATE_REQ areq;
    dm_u16 txn = 0;
    assert(DadaImsDcmParseActivate(req, pos, &txn, &areq) == 1);
    assert(txn == 7u && strcmp(areq.Apn, "ims") == 0 && areq.Family == 1u && areq.Profile == 2u && areq.Slot == 1u);

    dm_u32 rlen = DadaImsDcmBuildActivateResp(rsp, sizeof(rsp), txn, &areq, 1u);
    DADA_QMI_MSG q;
    assert(rlen > 7u && DadaQmiDecode(rsp, rlen, &q) && q.Flags == DADA_QMI_RESPONSE && q.MsgId == DADA_IMSDCM_PDP_ACTIVATE);

    rlen = DadaImsDcmBuildActivateInd(rsp, sizeof(rsp), 1u, &areq, 1u, "240e:3b4::1234:1", 0u);
    assert(rlen > 7u && DadaQmiDecode(rsp, rlen, &q) && q.Flags == DADA_QMI_INDICATION && q.MsgId == DADA_IMSDCM_PDP_ACTIVATE);
    int found_addr = 0;
    dm_u32 cur = 0;
    DADA_QMI_TLV tlv;
    while (DadaQmiTlvNext(q.Tlvs, q.TlvLen, &cur, &tlv)) {
        if (tlv.Type == 0x11u) {
            assert(tlv.Len == 5u + 16u && tlv.Val[0] == 1u && tlv.Val[4] == 16u);
            assert(memcmp(tlv.Val + 5u, "240e:3b4::1234:1", 16u) == 0);
            found_addr = 1;
        }
    }
    assert(found_addr == 1);

    /* 3. WDS IMS helpers & IPv6 TLV 0x25 settings decode */
    dm_u32 wlen = DadaWdsBuildStartNetIms(req, sizeof(req), 12u, "ims", 6u, 2u, 1u);
    assert(wlen > 7u && DadaQmiDecode(req, wlen, &q) && q.MsgId == DADA_WDS_START_NET);
    pos = DadaQmiBegin(rsp, sizeof(rsp), DADA_QMI_RESPONSE, 13u, DADA_WDS_GET_SETTINGS);
    pos = DadaQmiAddResult(rsp, sizeof(rsp), pos, 0u, 0u);
    dm_u8 v6_tlv[17];
    memcpy(v6_tlv, v6_good, 16u);
    v6_tlv[16] = 64u;
    pos = DadaQmiAddTlv(rsp, sizeof(rsp), pos, 0x25u, v6_tlv, 17u);
    DadaQmiFinish(rsp, pos);
    DADA_WDS_SETTINGS ws;
    assert(DadaWdsDecodeSettings(rsp, pos, &ws) == 1 && ws.HasIpv6 == 1u && ws.Ipv6Prefix == 64u);
    assert(DadaImsFormatIpv6(ws.Ipv6Addr, ip, sizeof(ip)) == 1 && strcmp(ip, "240e:3b4::1234:1") == 0);

    /* 4. IMSA registration & services decode */
    pos = DadaQmiBegin(rsp, sizeof(rsp), DADA_QMI_RESPONSE, 14u, DADA_IMSA_GET_REG_STATUS);
    pos = DadaQmiAddResult(rsp, sizeof(rsp), pos, 0u, 0u);
    dm_u8 reg_v = 2u;
    pos = DadaQmiAddTlv(rsp, sizeof(rsp), pos, 0x12u, &reg_v, 1u);
    DadaQmiFinish(rsp, pos);
    DADA_IMSA_REG_STATUS ir;
    assert(DadaImsaDecodeRegStatus(rsp, pos, &ir) == 1 && ir.HasRegStatus && ir.RegStatus == 2u);
}

static void test_wms_and_mbim_sms(void) {
    /* 1. QMI_WMS builders & transfer-route indication */
    dm_u8 buf[512];
    dm_u32 n = DadaWmsBuildBindSub(buf, sizeof(buf), 1u, 0u);
    DADA_QMI_MSG q;
    assert(n == 7u + 4u && DadaQmiDecode(buf, n, &q) && q.MsgId == DADA_WMS_BIND_SUBSCRIPTION);
    n = DadaWmsBuildSendAck(buf, sizeof(buf), 2u, 0x12345678u, DADA_WMS_PROTO_WCDMA, 1u);
    assert(n == 7u + 9u && DadaQmiDecode(buf, n, &q) && q.MsgId == DADA_WMS_SEND_ACK);

    /* 2. 3GPP SMS-SUBMIT encode (GSM-7 & UCS-2 Chinese) */
    dm_u8 pdu[180];
    dm_u16 pdu_len = 0;
    assert(DadaSmsEncodeSubmitPdu("+8610001", "Hello 5G!", pdu, sizeof(pdu), &pdu_len) == 1);
    assert(pdu[0] == 0x00u && pdu[1] == 0x11u && pdu_len > 15u);

    dm_u8 pdu_cn[180];
    dm_u16 pdu_cn_len = 0;
    assert(DadaSmsEncodeSubmitPdu("10001", "\xE4\xBD\xA0\xE5\xA5\xBD" "15", pdu_cn, sizeof(pdu_cn), &pdu_cn_len) == 1);
    assert(pdu_cn[0] == 0x00u && pdu_cn_len > 16u);

    /* 3. 3GPP SMS-DELIVER decode (UCS-2 Chinese "你好") */
    static const dm_u8 deliver_cn[] = {
        0x00,                   /* SCA len = 0 */
        0x04,                   /* TP-MTI = SMS-DELIVER */
        0x05, 0x81, 0x01, 0x00, 0xF1, /* OA = "10001" */
        0x00,                   /* PID */
        0x08,                   /* DCS = UCS-2 */
        0x62, 0x11, 0x92, 0x91, 0x03, 0x54, 0x23, /* SCTS: 26-11-29 19:30:45 */
        0x04,                   /* UDL = 4 bytes */
        0x4F, 0x60, 0x59, 0x7D  /* U+4F60 U+597D ("你好") */
    };
    DADA_SMS_DECODED dec;
    assert(DadaSmsDecodeDeliverPdu(deliver_cn, sizeof(deliver_cn), &dec) == 1);
    assert(strcmp(dec.Sender, "10001") == 0);
    assert(strcmp(dec.Timestamp, "26-11-29 19:30:45") == 0);
    assert(strcmp(dec.Text, "\xE4\xBD\xA0\xE5\xA5\xBD") == 0);

    /* 3b. Normalize raw TPDU without SCA header (IMS transfer-route MT SMS) -> prepends 0x00 */
    {
        dm_u8 norm[180];
        dm_u16 norm_len = 0u;
        assert(DadaSmsNormalizeDeliverPdu(deliver_cn + 1u, (dm_u16)(sizeof(deliver_cn) - 1u),
                                          norm, sizeof(norm), &norm_len) == 1);
        assert(norm_len == sizeof(deliver_cn) && norm[0] == 0x00u);
        assert(DadaSmsDecodeDeliverPdu(norm, norm_len, &dec) == 1);
        assert(strcmp(dec.Sender, "10001") == 0 && strcmp(dec.Text, "\xE4\xBD\xA0\xE5\xA5\xBD") == 0);
    }

    /* 4. QMI_WMS EVENT_REPORT_IND (TLV 0x11 transfer-route) */
    dm_u32 pos = DadaQmiBegin(buf, sizeof(buf), DADA_QMI_INDICATION, 9u, DADA_WMS_EVENT_REPORT_IND);
    dm_u8 tr[8 + sizeof(deliver_cn)];
    tr[0] = 0u; /* ack_indicator = SEND_ACK */
    tr[1] = 0x78u; tr[2] = 0x56u; tr[3] = 0x34u; tr[4] = 0x12u;
    tr[5] = DADA_WMS_FORMAT_GW_PP;
    tr[6] = (dm_u8)sizeof(deliver_cn); tr[7] = 0u;
    memcpy(tr + 8u, deliver_cn, sizeof(deliver_cn));
    pos = DadaQmiAddTlv(buf, sizeof(buf), pos, 0x11u, tr, sizeof(tr));
    dm_u8 ims_flag = 1u;
    pos = DadaQmiAddTlv(buf, sizeof(buf), pos, 0x19u, &ims_flag, 1u);
    DadaQmiFinish(buf, pos);

    DADA_WMS_EVENT_IND ev;
    assert(DadaWmsDecodeEventInd(buf, pos, &ev) == 1);
    assert(ev.Kind == 2u && ev.AckRequired == 1u && ev.TransactionId == 0x12345678u && ev.SmsOnIms == 1u);
    assert(ev.PduLen == sizeof(deliver_cn) && memcmp(ev.Pdu, deliver_cn, sizeof(deliver_cn)) == 0);

    /* 5. MBIM UUID_SMS full 5 CIDs + Indications */
    DADA_MBIM_STATE st;
    DadaMbimStateInit(&st);
    strcpy(st.SmsScAddress, "+8613800100500");
    dm_u32 idx = DadaMbimSmsStoreAdd(&st, DADA_MBIM_SMS_STATUS_NEW, DADA_WMS_STORAGE_NONE, 0u,
                                     deliver_cn, sizeof(deliver_cn));
    assert(idx == 1u);

    dm_u32 sent_pdu_len = 0u;
    DADA_MBIM_OPS ops;
    memset(&ops, 0, sizeof(ops));
    ops.OnSmsSend = mock_sms_send_hook;

    dm_u8 req[512], rsp[1024];
    /* 5a. SMS_CONFIG includes UTF-16LE ScAddress */
    dm_u32 qlen = make_mbim_cmd(req, 100u, DADA_MBIM_UUID_SMS, DADA_MBIM_CID_SMS_CONFIG, DADA_MBIM_CMD_QUERY, NULL, 0u);
    dm_u32 rlen = DadaMbimHandleMessage(&st, &ops, &sent_pdu_len, req, qlen, rsp, sizeof(rsp));
    assert(rlen > 48u + 24u && *(dm_u32 *)(rsp + 40) == 0u && *(dm_u32 *)(rsp + 48 + 20) == 28u);

    /* 5b. SMS_READ ALL returns ElementCount=1 with exact PDU */
    dm_u32 read_req[3] = { 0u, DADA_MBIM_SMS_FLAG_ALL, 0u };
    qlen = make_mbim_cmd(req, 101u, DADA_MBIM_UUID_SMS, DADA_MBIM_CID_SMS_READ, DADA_MBIM_CMD_QUERY,
                         (const dm_u8 *)read_req, sizeof(read_req));
    rlen = DadaMbimHandleMessage(&st, &ops, &sent_pdu_len, req, qlen, rsp, sizeof(rsp));
    assert(rlen > 48u + 32u && *(dm_u32 *)(rsp + 40) == 0u && *(dm_u32 *)(rsp + 48 + 4) == 1u);
    dm_u32 rec_off = *(dm_u32 *)(rsp + 48 + 8);
    assert(*(dm_u32 *)(rsp + 48 + rec_off + 0) == 1u); /* MessageIndex */
    assert(*(dm_u32 *)(rsp + 48 + rec_off + 8) == 16u); /* PduDataOffset */
    assert(*(dm_u32 *)(rsp + 48 + rec_off + 12) == sizeof(deliver_cn));
    assert(memcmp(rsp + 48 + rec_off + 16u, deliver_cn, sizeof(deliver_cn)) == 0);

    /* 5c. SMS_SEND SET passes PDU to OnSmsSend and returns MessageReference=42 */
    dm_u8 send_in[256];
    memset(send_in, 0, sizeof(send_in));
    *(dm_u32 *)(send_in + 0) = 0u;      /* Format = PDU */
    *(dm_u32 *)(send_in + 4) = 8u;      /* PduDataOffset relative to MBIM_SMS_SEND_PDU */
    *(dm_u32 *)(send_in + 8) = pdu_len; /* PduDataSize */
    memcpy(send_in + 12u, pdu, pdu_len);
    qlen = make_mbim_cmd(req, 102u, DADA_MBIM_UUID_SMS, DADA_MBIM_CID_SMS_SEND, DADA_MBIM_CMD_SET,
                         send_in, 12u + pdu_len);
    rlen = DadaMbimHandleMessage(&st, &ops, &sent_pdu_len, req, qlen, rsp, sizeof(rsp));
    assert(rlen == 48u + 4u && *(dm_u32 *)(rsp + 40) == 0u && *(dm_u32 *)(rsp + 48) == 42u);
    assert(sent_pdu_len == pdu_len);

    /* 5d. SMS_STORE_STATUS reports NewMessage idx=1 */
    qlen = make_mbim_cmd(req, 103u, DADA_MBIM_UUID_SMS, DADA_MBIM_CID_SMS_STORE_STATUS, DADA_MBIM_CMD_QUERY, NULL, 0u);
    rlen = DadaMbimHandleMessage(&st, &ops, &sent_pdu_len, req, qlen, rsp, sizeof(rsp));
    assert(rlen == 48u + 8u && *(dm_u32 *)(rsp + 48) == 2u && *(dm_u32 *)(rsp + 52) == 1u);

    /* 5e. Indications */
    assert(DadaMbimBuildIndSmsRead(&st, 1u, rsp, sizeof(rsp)) > 44u + 32u);
    assert(DadaMbimBuildIndSmsStatus(&st, 2u, 1u, rsp, sizeof(rsp)) == 44u + 8u);

    /* 5f. SMS_DELETE removes message 1 */
    dm_u32 del_in[2] = { DADA_MBIM_SMS_FLAG_INDEX, 1u };
    qlen = make_mbim_cmd(req, 104u, DADA_MBIM_UUID_SMS, DADA_MBIM_CID_SMS_DELETE, DADA_MBIM_CMD_SET,
                         (const dm_u8 *)del_in, sizeof(del_in));
    rlen = DadaMbimHandleMessage(&st, &ops, &sent_pdu_len, req, qlen, rsp, sizeof(rsp));
    assert(rlen == 48u && *(dm_u32 *)(rsp + 40) == 0u);
    qlen = make_mbim_cmd(req, 105u, DADA_MBIM_UUID_SMS, DADA_MBIM_CID_SMS_READ, DADA_MBIM_CMD_QUERY,
                         (const dm_u8 *)read_req, sizeof(read_req));
    rlen = DadaMbimHandleMessage(&st, &ops, &sent_pdu_len, req, qlen, rsp, sizeof(rsp));
    assert(rlen == 48u + 8u && *(dm_u32 *)(rsp + 48 + 4) == 0u);
}

static void test_voice_and_phone_ipc(void) {
    /* 1. QMI_VOICE builders & response/indication decoders */
    dm_u8 buf[256];
    DADA_QMI_MSG q;
    dm_u32 n = DadaVoiceBuildIndRegister(buf, sizeof(buf), 10u);
    assert(n > 7u && DadaQmiDecode(buf, n, &q) && q.MsgId == DADA_VOICE_IND_REGISTER);

    n = DadaVoiceBuildDialCall(buf, sizeof(buf), 11u, "+86 10001", 0xFFu);
    assert(n > 7u && DadaQmiDecode(buf, n, &q) && q.MsgId == DADA_VOICE_DIAL_CALL);

    n = DadaVoiceBuildEndCall(buf, sizeof(buf), 12u, 1u);
    assert(n > 7u && DadaQmiDecode(buf, n, &q) && q.MsgId == DADA_VOICE_END_CALL);

    n = DadaVoiceBuildAnswerCall(buf, sizeof(buf), 13u, 1u);
    assert(n > 7u && DadaQmiDecode(buf, n, &q) && q.MsgId == DADA_VOICE_ANSWER_CALL);

    n = DadaVoiceBuildBurstDtmf(buf, sizeof(buf), 14u, 1u, "123#*");
    assert(n > 7u && DadaQmiDecode(buf, n, &q) && q.MsgId == DADA_VOICE_BURST_DTMF);

    /* Mock DIAL_CALL response with CallId=2 */
    dm_u32 pos = DadaQmiBegin(buf, sizeof(buf), DADA_QMI_RESPONSE, 11u, DADA_VOICE_DIAL_CALL);
    pos = DadaQmiAddResult(buf, sizeof(buf), pos, 0u, 0u);
    dm_u8 cid = 2u;
    pos = DadaQmiAddTlv(buf, sizeof(buf), pos, 0x10u, &cid, 1u);
    DadaQmiFinish(buf, pos);
    DADA_VOICE_CALL_RESP vr;
    assert(DadaVoiceDecodeCallResp(buf, pos, DADA_VOICE_DIAL_CALL, &vr) == 1);
    assert(vr.QmiResult == 0u && vr.HasCallId == 1u && vr.CallId == 2u);

    /* Mock ALL_CALL_STATUS_IND (0x002E) with 1 incoming VoNR call from 13800138000 */
    pos = DadaQmiBegin(buf, sizeof(buf), DADA_QMI_INDICATION, 1u, DADA_VOICE_ALL_CALL_STATUS_IND);
    dm_u8 cinfo[1 + 7] = { 1u, 2u, DADA_VOICE_STATE_INCOMING, DADA_VOICE_TYPE_VOICE, DADA_VOICE_DIR_MT, DADA_VOICE_MODE_NR5G, 0u, 0u };
    pos = DadaQmiAddTlv(buf, sizeof(buf), pos, 0x01u, cinfo, sizeof(cinfo));
    dm_u8 rnum[1 + 3 + 11] = { 1u, 2u, 0u, 11u, '1','3','8','0','0','1','3','8','0','0','0' };
    pos = DadaQmiAddTlv(buf, sizeof(buf), pos, 0x10u, rnum, sizeof(rnum));
    DadaQmiFinish(buf, pos);
    DADA_VOICE_ALL_CALLS ac;
    assert(DadaVoiceDecodeAllCallStatus(buf, pos, &ac) == 1);
    assert(ac.Count == 1u && ac.Calls[0].CallId == 2u && ac.Calls[0].State == DADA_VOICE_STATE_INCOMING);
    assert(strcmp(ac.Calls[0].Number, "13800138000") == 0);
    assert(strcmp(DadaVoiceModeName(ac.Calls[0].Mode), "VoNR") == 0);

    /* 2. Multipart SMS encoder (Chinese > 70 chars -> 2 UDH parts) & UDH concat parser */
    const char *long_cn = "你好小米十五一二三四五六七八九十你好小米十五一二三四五六七八九十你好小米十五一二三四五六七八九十你好小米十五一二三四五六七八九十你好小米十五一二三四五六七八九十";
    dm_u8 pdus[4][DADA_SMS_MAX_PDU_BYTES];
    dm_u16 lens[4];
    dm_u32 pcnt = 0;
    assert(DadaSmsEncodeSubmitMultipart("10001", long_cn, 0x5Au, pdus, lens, 4u, &pcnt) == 1);
    assert(pcnt == 2u && lens[0] > 20u && lens[1] > 10u);
    assert((pdus[0][1] & 0x40u) == 0x40u); /* UDHI set */

    /* Verify UDH concat metadata extraction on SMS-DELIVER */
    static const dm_u8 udh_deliver[] = {
        0x00, 0x44, 0x05, 0x81, 0x01, 0x00, 0xF1, 0x00, 0x08,
        0x62, 0x11, 0x92, 0x02, 0x00, 0x00, 0x23,
        0x0A, 0x05, 0x00, 0x03, 0x7F, 0x02, 0x01, 0x4F, 0x60, 0x59, 0x7D
    };
    DADA_SMS_DECODED dec;
    assert(DadaSmsDecodeDeliverPdu(udh_deliver, sizeof(udh_deliver), &dec) == 1);
    assert(dec.HasUdh == 1u && dec.ConcatRef == 0x7Fu && dec.ConcatTotal == 2u && dec.ConcatSeq == 1u);
    assert(strcmp(dec.Text, "你好") == 0);

    /* 3. Phone IPC NDJSON parser & formatter (with UTF-8 / \uXXXX escapes) */
    const char *req_json = "{\"id\":42,\"cmd\":\"send_sms\",\"slot\":1,\"to\":\"+8610001\",\"text\":\"\\u4f60\\u597d\\n102\"}";
    DADA_PHONE_REQ pr;
    assert(DadaPhoneParseReq(req_json, (dm_u32)strlen(req_json), &pr) == 1);
    assert(pr.Id == 42u && pr.Cmd == DADA_PHONE_CMD_SEND_SMS && pr.Slot == 1u);
    assert(strcmp(pr.Number, "+8610001") == 0 && strcmp(pr.Text, "你好\n102") == 0);

    char jout[2048];
    dm_u32 jn = DadaPhoneFormatCallEvent(jout, sizeof(jout), 0u, ac.Calls, ac.Count);
    assert(jn > 30u && strstr(jout, "\"event\":\"call_status\"") != NULL && strstr(jout, "\"13800138000\"") != NULL);

    jn = DadaPhoneFormatSmsEvent(jout, sizeof(jout), 0u, "898603", "10001", "你好\"测试\"", "26-11-29 21:00:00", 1, 0x7Fu, 1u, 2u);
    assert(jn > 40u && strstr(jout, "\"event\":\"sms_received\"") != NULL && strstr(jout, "\"concat_ref\":127") != NULL);

    DADA_PHONE_STATE_SNAPSHOT snap;
    memset(&snap, 0, sizeof(snap));
    snap.ActiveSlot = 0u;
    snap.VoiceReady = 1u;
    snap.SmsReady = 1u;
    snap.Sims[0].Slot = 0u; snap.Sims[0].Active = 1u; snap.Sims[0].Present = 1u; snap.Sims[0].Ready = 1u;
    strcpy(snap.Sims[0].Carrier, "China Telecom");
    snap.Sims[1].Slot = 1u;
    jn = DadaPhoneFormatState(jout, sizeof(jout), 0, 7u, &snap);
    assert(jn > 60u && strstr(jout, "\"id\":7") != NULL && strstr(jout, "\"China Telecom\"") != NULL);
}

static void put_le32(dm_u8 *p, dm_u32 v) {
    p[0] = (dm_u8)(v & 0xFFu);
    p[1] = (dm_u8)((v >> 8) & 0xFFu);
    p[2] = (dm_u8)((v >> 16) & 0xFFu);
    p[3] = (dm_u8)((v >> 24) & 0xFFu);
}

static void test_voice_audio_proto(void) {
    /* 1. Build synthetic voice-rx / voice-tx graph blobs matching Xiaomi 15 format */
    dm_u8 rx_spf[32];
    memset(rx_spf, 0, sizeof(rx_spf));
    put_le32(rx_spf + 0, 1u);
    put_le32(rx_spf + 4, 0x08001001u);
    put_le32(rx_spf + 8, 12u);
    put_le32(rx_spf + 16, 1u);          /* count = 1 */
    put_le32(rx_spf + 20, 0xB000016Au); /* sg_id */
    put_le32(rx_spf + 24, 0u);          /* props = 0 */

    dm_u8 tx_spf[80];
    memset(tx_spf, 0, sizeof(tx_spf));
    /* Param 1: SG_CFG (32B) */
    put_le32(tx_spf + 0, 1u);
    put_le32(tx_spf + 4, 0x08001001u);
    put_le32(tx_spf + 8, 12u);
    put_le32(tx_spf + 16, 1u);
    put_le32(tx_spf + 20, 0xB000003Fu);
    put_le32(tx_spf + 24, 0u);
    /* Param 2: MODULES_LIST with 2 VOL_CTRL instances (48B) */
    put_le32(tx_spf + 32, 1u);
    put_le32(tx_spf + 36, 0x08001002u);
    put_le32(tx_spf + 40, 32u);
    put_le32(tx_spf + 48, 1u);          /* list count = 1 */
    put_le32(tx_spf + 52, 0xB000003Fu); /* sg */
    put_le32(tx_spf + 56, 0xC0000001u); /* container */
    put_le32(tx_spf + 60, 2u);          /* 2 modules */
    put_le32(tx_spf + 64, 0x0700101Bu); put_le32(tx_spf + 68, 0x41AAu);
    put_le32(tx_spf + 72, 0x0700101Bu); put_le32(tx_spf + 76, 0x455Eu);

    dm_u8 conn_param[24];
    memset(conn_param, 0, sizeof(conn_param));
    put_le32(conn_param + 0, 1u);
    put_le32(conn_param + 4, 0x08001004u);
    put_le32(conn_param + 8, 4u);

    dm_u8 cal_param[24];
    memset(cal_param, 0, sizeof(cal_param));
    put_le32(cal_param + 0, 4u);
    put_le32(cal_param + 4, 0x08001163u);
    put_le32(cal_param + 8, 4u);

    dm_u8 rx_persist[8 + 24];
    memset(rx_persist, 0, sizeof(rx_persist));
    put_le32(rx_persist + 0, 0xB000016Au);
    put_le32(rx_persist + 4, 24u);
    memcpy(rx_persist + 8, cal_param, 24u);

    dm_u8 tx_persist[8 + 24];
    memset(tx_persist, 0, sizeof(tx_persist));
    put_le32(tx_persist + 0, 0xB000003Fu);
    put_le32(tx_persist + 4, 24u);
    memcpy(tx_persist + 8, cal_param, 24u);

    DADA_VOICE_GRAPH_FILES files;
    memset(&files, 0, sizeof(files));
    files.RxSpf = rx_spf; files.RxSpfLen = sizeof(rx_spf);
    files.RxConn = conn_param; files.RxConnLen = sizeof(conn_param);
    files.RxCal = cal_param; files.RxCalLen = sizeof(cal_param);
    files.RxPersist = rx_persist; files.RxPersistLen = sizeof(rx_persist);
    files.TxSpf = tx_spf; files.TxSpfLen = sizeof(tx_spf);
    files.TxConn = conn_param; files.TxConnLen = sizeof(conn_param);
    files.TxCal = cal_param; files.TxCalLen = sizeof(cal_param);
    files.TxPersist = tx_persist; files.TxPersistLen = sizeof(tx_persist);

    dm_u8 packed[1024];
    dm_u32 plen = DadaVoiceAudioPackStartReq(
        &files, DADA_VOICE_VSID_SIM1, DADA_VOICE_FLAG_PROBE_ONLY,
        DADA_VOICE_ROUTE_SPEAKER, 1u, 0u, 3u, packed, sizeof(packed)
    );
    assert(plen == sizeof(DADA_AUDIO_VOICE_START_REQ) + (32u + 80u + 24u + 24u) + (24u + 24u) + (24u + 24u));
    DADA_AUDIO_VOICE_START_REQ req;
    memcpy(&req, packed, sizeof(req));
    assert(req.Size == sizeof(req) && req.Version == DADA_AUDIO_VOICE_ABI_VERSION);
    assert(req.Vsid == DADA_VOICE_VSID_SIM1 && req.Flags == DADA_VOICE_FLAG_PROBE_ONLY);
    assert(req.Route == DADA_VOICE_ROUTE_SPEAKER && req.MicMuted == 1u);
    assert(req.SubgraphCount == 2u && req.Subgraphs[0] == 0xB000016Au && req.Subgraphs[1] == 0xB000003Fu);
    assert(req.TxVolCount == 2u && req.TxVolIids[0] == 0x41AAu && req.TxVolIids[1] == 0x455Eu);
    assert(req.PersistBlockCount == 2u && req.PersistBlockSizes[0] == 24u && req.PersistBlockSizes[1] == 24u);
    assert(req.PersistTotalBytes == 48u);

    /* Preserve Bluetooth Host-PCM and Host-Duplex routes in packed start request */
    assert(DadaVoiceAudioPackStartReq(
        &files, DADA_VOICE_VSID_SIM1, DADA_VOICE_FLAG_HOST_RX,
        DADA_VOICE_ROUTE_HOST_PCM, 0u, 0u, 3u, packed, sizeof(packed)
    ) == plen);
    memcpy(&req, packed, sizeof(req));
    assert(req.Route == DADA_VOICE_ROUTE_HOST_PCM);

    assert(DadaVoiceAudioPackStartReq(
        &files, DADA_VOICE_VSID_SIM1, DADA_VOICE_FLAG_HOST_RX | DADA_VOICE_FLAG_HOST_TX,
        DADA_VOICE_ROUTE_HOST_DUPLEX, 0u, 0u, 3u, packed, sizeof(packed)
    ) == plen);
    memcpy(&req, packed, sizeof(req));
    assert(req.Route == DADA_VOICE_ROUTE_HOST_DUPLEX);

    /* Reject persist block referencing an unknown subgraph */
    put_le32(tx_persist + 0, 0xB0009999u);
    assert(DadaVoiceAudioPackStartReq(&files, DADA_VOICE_VSID_SIM1, 0u, 0u, 0u, 0u, 3u, packed, sizeof(packed)) == 0u);

    /* 2. Connected-call state machine rules: ONLY start on CONVERSATION */
    DADA_VOICE_ALL_CALLS calls;
    memset(&calls, 0, sizeof(calls));
    calls.Count = 1u;
    calls.Calls[0].CallId = 1u;
    dm_u32 vsid = 0u;
    dm_u8 cid = 0u;

    calls.Calls[0].State = DADA_VOICE_STATE_ORIGINATION;
    assert(DadaVoiceAudioSelectAction(&calls, 0u, 0, 0u, &vsid, &cid) == DADA_VOICE_AUDIO_ACT_NONE);
    calls.Calls[0].State = DADA_VOICE_STATE_ALERTING;
    assert(DadaVoiceAudioSelectAction(&calls, 0u, 0, 0u, &vsid, &cid) == DADA_VOICE_AUDIO_ACT_NONE);
    calls.Calls[0].State = DADA_VOICE_STATE_INCOMING;
    assert(DadaVoiceAudioSelectAction(&calls, 0u, 0, 0u, &vsid, &cid) == DADA_VOICE_AUDIO_ACT_NONE);
    calls.Calls[0].State = DADA_VOICE_STATE_HOLD;
    assert(DadaVoiceAudioSelectAction(&calls, 0u, 0, 0u, &vsid, &cid) == DADA_VOICE_AUDIO_ACT_NONE);

    calls.Calls[0].State = DADA_VOICE_STATE_CONVERSATION;
    assert(DadaVoiceAudioSelectAction(&calls, 0u, 0, 0u, &vsid, &cid) == DADA_VOICE_AUDIO_ACT_START);
    assert(vsid == DADA_VOICE_VSID_SIM1 && cid == 1u);
    assert(DadaVoiceAudioSelectAction(&calls, 1u, 0, 0u, &vsid, &cid) == DADA_VOICE_AUDIO_ACT_START);
    assert(vsid == DADA_VOICE_VSID_SIM2 && cid == 1u);
    assert(DadaVoiceAudioSelectAction(&calls, 0u, 1, 1u, &vsid, &cid) == DADA_VOICE_AUDIO_ACT_NONE);

    calls.Calls[0].State = DADA_VOICE_STATE_DISCONNECTING;
    assert(DadaVoiceAudioSelectAction(&calls, 0u, 1, 1u, &vsid, &cid) == DADA_VOICE_AUDIO_ACT_STOP);
    calls.Calls[0].State = DADA_VOICE_STATE_END;
    assert(DadaVoiceAudioSelectAction(&calls, 0u, 1, 1u, &vsid, &cid) == DADA_VOICE_AUDIO_ACT_STOP);
    assert(DadaVoiceAudioSelectAction(&calls, 0u, 0, 0u, &vsid, &cid) == DADA_VOICE_AUDIO_ACT_NONE);
}

int main(void) {
    test_qrtr();
    test_rmtfs();
    test_pdmap();
    test_tqftp();
    test_qmi_clients();
    test_phase3_ipa_wds_qmap();
    test_qtee_proto();
    test_mbim_ex2();
    test_ims_dcm();
    test_wms_and_mbim_sms();
    test_voice_and_phone_ipc();
    test_voice_audio_proto();
    printf("dada_modem host tests passed (QRTR, RMTFS, PD-Mapper, TQFTP, DMS/UIM/NAS, IPA/WDA/WDS/QMAP, QTEE, MBIMEx2, IMS-DCM, WMS/SMS, VOICE/PhoneIPC, VoiceAudio)\n");
    return 0;
}

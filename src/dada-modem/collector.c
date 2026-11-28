/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Freestanding Win32 diagnostic & Phase 2 QMI probe CLI (dada_modem_collector.exe).
 *
 * Usage:
 *   dada_modem_collector.exe [--snapshot]
 *   dada_modem_collector.exe --boot
 *   dada_modem_collector.exe --shutdown
 *   dada_modem_collector.exe --probe-qmi
 *   dada_modem_collector.exe --at ATI
 */
#include <windows.h>
#include <winioctl.h>
#include <string.h>
#include "abi.h"
#include "proto.h"

static HANDLE gOut = NULL;

static void puts_raw(const char *s) {
    DWORD wr = 0;
    WriteFile(gOut, s, (DWORD)strlen(s), &wr, NULL);
}

static void put_u64(dm_u64 v) {
    char tmp[32];
    int n = 0;
    if (v == 0) tmp[n++] = '0';
    else while (v > 0) { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    char rev[32];
    for (int i = 0; i < n; i++) rev[i] = tmp[n - 1 - i];
    rev[n] = '\0';
    puts_raw(rev);
}

static void put_i32(dm_i32 v) {
    if (v < 0) {
        puts_raw("-");
        put_u64((dm_u64)(-(dm_i64)v));
    } else {
        put_u64((dm_u64)v);
    }
}

static void put_hex64(dm_u64 v) {
    static const char hex[] = "0123456789abcdef";
    char buf[20];
    buf[0] = '"'; buf[1] = '0'; buf[2] = 'x';
    int pos = 3;
    int started = 0;
    for (int shift = 60; shift >= 0; shift -= 4) {
        dm_u8 d = (dm_u8)((v >> shift) & 0xFu);
        if (d || started || shift == 0) {
            buf[pos++] = hex[d];
            started = 1;
        }
    }
    buf[pos++] = '"';
    buf[pos] = '\0';
    puts_raw(buf);
}

static void put_json_str(const char *s) {
    puts_raw("\"");
    for (size_t i = 0; s[i]; i++) {
        char c = s[i];
        if (c == '"' || c == '\\') puts_raw("\\");
        char ch[2] = { (c >= 0x20 && c < 0x7F) ? c : ' ', '\0' };
        puts_raw(ch);
    }
    puts_raw("\"");
}

static void print_snapshot(const DADA_MODEM_SNAPSHOT *s) {
    puts_raw("{\n");
    puts_raw("  \"version\": "); put_u64(s->Version); puts_raw(",\n");
    puts_raw("  \"mpssBooted\": "); put_u64(s->MpssBooted); puts_raw(",\n");
    puts_raw("  \"mpssAlive\": "); put_u64(s->MpssAlive); puts_raw(",\n");
    puts_raw("  \"dsmAssigned\": "); put_u64(s->DsmAssigned); puts_raw(",\n");
    puts_raw("  \"rmtfsAssigned\": "); put_u64(s->RmtfsAssigned); puts_raw(",\n");
    puts_raw("  \"rmtfsPhys\": "); put_hex64(s->RmtfsPhys); puts_raw(",\n");
    puts_raw("  \"rmtfsSize\": "); put_u64(s->RmtfsSize); puts_raw(",\n");
    puts_raw("  \"rmtfsVmCount\": "); put_u64(s->RmtfsVmCount); puts_raw(",\n");
    puts_raw("  \"smemPartitionOff\": "); put_hex64(s->SmemPartitionOff); puts_raw(",\n");
    puts_raw("  \"smemPartitionSize\": "); put_u64(s->SmemPartitionSize); puts_raw(",\n");
    puts_raw("  \"smp2pInValid\": "); put_u64(s->Smp2pInValid); puts_raw(",\n");
    puts_raw("  \"smp2pInEntries\": "); put_u64(s->Smp2pInEntries); puts_raw(",\n");
    puts_raw("  \"smp2pSlaveBits\": "); put_hex64(s->Smp2pSlaveBits); puts_raw(",\n");
    puts_raw("  \"smp2pIpaBits\": "); put_hex64(s->Smp2pIpaBits); puts_raw(",\n");
    puts_raw("  \"glinkVersionReady\": "); put_u64(s->GlinkVersionReady); puts_raw(",\n");
    puts_raw("  \"linkStatus\": "); put_hex64((dm_u32)s->LinkStatus); puts_raw(",\n");
    puts_raw("  \"ipcrtrOpen\": "); put_u64(s->IpcrtrOpen); puts_raw(",\n");
    puts_raw("  \"ipcrtrRcid\": "); put_u64(s->IpcrtrRcid); puts_raw(",\n");
    puts_raw("  \"dsOpen\": "); put_u64(s->DsOpen); puts_raw(",\n");
    puts_raw("  \"dsRcid\": "); put_u64(s->DsRcid); puts_raw(",\n");
    puts_raw("  \"qrtrTxPackets\": "); put_u64(s->QrtrTxPackets); puts_raw(",\n");
    puts_raw("  \"qrtrRxPackets\": "); put_u64(s->QrtrRxPackets); puts_raw(",\n");
    puts_raw("  \"qrtrRxQueued\": "); put_u64(s->QrtrRxQueued); puts_raw(",\n");
    puts_raw("  \"qrtrRxDropped\": "); put_u64(s->QrtrRxDropped); puts_raw(",\n");
    puts_raw("  \"crashReason\": "); put_json_str(s->CrashReason); puts_raw(",\n");
    puts_raw("  \"serverCount\": "); put_u64(s->ServerCount); puts_raw(",\n");
    puts_raw("  \"servers\": [\n");
    for (dm_u32 i = 0; i < s->ServerCount; i++) {
        puts_raw("    {\"service\": "); put_u64(s->Servers[i].Service);
        puts_raw(", \"instance\": "); put_u64(s->Servers[i].Instance);
        puts_raw(", \"node\": "); put_u64(s->Servers[i].Node);
        puts_raw(", \"port\": "); put_u64(s->Servers[i].Port);
        puts_raw(i + 1u < s->ServerCount ? "},\n" : "}\n");
    }
    puts_raw("  ]\n}\n");
}

static void print_boot_reply(const DADA_MODEM_BOOT_REPLY *b) {
    puts_raw("{\n");
    puts_raw("  \"step\": "); put_u64(b->Step); puts_raw(",\n");
    puts_raw("  \"ntStatus\": "); put_hex64((dm_u32)b->NtStatus); puts_raw(",\n");
    puts_raw("  \"scmRet\": "); put_i32(b->ScmRet); puts_raw(",\n");
    puts_raw("  \"scmRes0\": "); put_hex64(b->ScmRes0); puts_raw(",\n");
    puts_raw("  \"waitqSleeps\": "); put_u64(b->WaitqSleeps); puts_raw(",\n");
    puts_raw("  \"interruptedRetries\": "); put_u64(b->InterruptedRetries); puts_raw(",\n");
    puts_raw("  \"dtbCrc32\": "); put_hex64(b->DtbCrc32); puts_raw(",\n");
    puts_raw("  \"modemCrc32\": "); put_hex64(b->ModemCrc32); puts_raw(",\n");
    puts_raw("  \"dsmAssigned\": "); put_u64(b->DsmAssigned); puts_raw(",\n");
    puts_raw("  \"rmtfsAssigned\": "); put_u64(b->RmtfsAssigned); puts_raw(",\n");
    puts_raw("  \"rmtfsPhys\": "); put_hex64(b->RmtfsPhys); puts_raw(",\n");
    puts_raw("  \"smp2pSlaveBits\": "); put_hex64(b->Smp2pSlaveBits); puts_raw(",\n");
    puts_raw("  \"glinkVersionReady\": "); put_u64(b->GlinkVersionReady); puts_raw("\n}\n");
}

static int find_server(const DADA_MODEM_SNAPSHOT *s, dm_u32 svc, dm_u32 *node, dm_u32 *port) {
    for (dm_u32 i = 0; i < s->ServerCount; i++) {
        if (s->Servers[i].Service == svc) {
            *node = s->Servers[i].Node;
            *port = s->Servers[i].Port;
            return 1;
        }
    }
    return 0;
}

static int qmi_transact(HANDLE dev, dm_u32 dst_node, dm_u32 dst_port, dm_u16 txn_id, dm_u16 msg_id,
                        const dm_u8 *qmi_req, dm_u32 qmi_len, dm_u8 *resp_out, dm_u32 resp_cap, dm_u32 *resp_len) {
    static dm_u8 tx_pkt[256];
    static DADA_MODEM_QRTR_RX_REP rx_rep;
    dm_u32 qlen = DadaQrtrPackV1(tx_pkt, sizeof(tx_pkt), DADA_QRTR_TYPE_DATA,
                                 DADA_QRTR_LOCAL_NODE, DADA_MODEM_PORT_QMI_CLIENT,
                                 dst_node, dst_port, qmi_req, qmi_len);
    DWORD ret = 0;
    if (!qlen || !DeviceIoControl(dev, DADA_MODEM_QRTR_TX_IOCTL, tx_pkt, qlen, NULL, 0, &ret, NULL)) {
        return 0;
    }
    for (int tries = 0; tries < 10; tries++) {
        DADA_MODEM_RX_REQ req = { 250u, DADA_MODEM_PORT_QMI_CLIENT };
        if (!DeviceIoControl(dev, DADA_MODEM_QRTR_RX_IOCTL, &req, sizeof(req), &rx_rep, sizeof(rx_rep), &ret, NULL)) {
            continue;
        }
        DADA_QRTR_PACKET pkt;
        if (!DadaQrtrUnpack(rx_rep.Data, rx_rep.Bytes, &pkt)) continue;
        if (pkt.Type != DADA_QRTR_TYPE_DATA || pkt.DstPort != DADA_MODEM_PORT_QMI_CLIENT) continue;
        DADA_QMI_MSG q;
        if (!DadaQmiDecode(pkt.Payload, pkt.Size, &q)) continue;
        if (q.Flags == DADA_QMI_RESPONSE && q.TxnId == txn_id && q.MsgId == msg_id) {
            dm_u32 n = pkt.Size < resp_cap ? pkt.Size : resp_cap;
            memcpy(resp_out, pkt.Payload, n);
            *resp_len = n;
            return 1;
        }
    }
    return 0;
}

static void run_qmi_probe(HANDLE dev, const DADA_MODEM_SNAPSHOT *snap) {
    dm_u8 req[32], resp[2048];
    dm_u32 rlen = 0, node = 0, port = 0;
    dm_u16 txn = 1u;

    puts_raw("{\n");
    if (find_server(snap, DADA_QMI_SVC_DMS, &node, &port)) {
        DADA_DMS_INFO rev = { 0 }, opm = { 0 };
        dm_u32 n = DadaQmiBuildEmptyReq(req, sizeof(req), txn, DADA_DMS_GET_REV);
        if (qmi_transact(dev, node, port, txn++, DADA_DMS_GET_REV, req, n, resp, sizeof(resp), &rlen)) {
            DadaDmsDecodeStringResp(resp, rlen, DADA_DMS_GET_REV, &rev);
        }
        n = DadaQmiBuildEmptyReq(req, sizeof(req), txn, DADA_DMS_GET_OP_MODE);
        if (qmi_transact(dev, node, port, txn++, DADA_DMS_GET_OP_MODE, req, n, resp, sizeof(resp), &rlen)) {
            DadaDmsDecodeOpModeResp(resp, rlen, &opm);
        }
        puts_raw("  \"dmsFound\": true, \"dmsRev\": "); put_json_str(rev.Text);
        puts_raw(", \"operatingMode\": "); put_u64(opm.OperatingMode); puts_raw(",\n");
    } else {
        puts_raw("  \"dmsFound\": false,\n");
    }

    if (find_server(snap, DADA_QMI_SVC_UIM, &node, &port)) {
        DADA_UIM_CARD_STATUS uim = { 0 };
        dm_u32 n = DadaQmiBuildEmptyReq(req, sizeof(req), txn, DADA_UIM_GET_CARD_STATUS);
        if (qmi_transact(dev, node, port, txn++, DADA_UIM_GET_CARD_STATUS, req, n, resp, sizeof(resp), &rlen)) {
            DadaUimDecodeCardStatus(resp, rlen, &uim);
        }
        puts_raw("  \"uimFound\": true, \"simSlots\": "); put_u64(uim.SlotCount);
        puts_raw(", \"slot0State\": "); put_u64(uim.CardState[0]);
        puts_raw(", \"slot1State\": "); put_u64(uim.CardState[1]); puts_raw(",\n");
    } else {
        puts_raw("  \"uimFound\": false,\n");
    }

    if (find_server(snap, DADA_QMI_SVC_NAS, &node, &port)) {
        DADA_NAS_SERVING_SYSTEM ss = { 0 };
        DADA_NAS_SIGNAL_INFO sig = { 0 };
        dm_u32 n = DadaQmiBuildEmptyReq(req, sizeof(req), txn, DADA_NAS_GET_SERVING_SYSTEM);
        if (qmi_transact(dev, node, port, txn++, DADA_NAS_GET_SERVING_SYSTEM, req, n, resp, sizeof(resp), &rlen)) {
            DadaNasDecodeServingSystem(resp, rlen, &ss);
        }
        n = DadaQmiBuildEmptyReq(req, sizeof(req), txn, DADA_NAS_GET_SIGNAL_INFO);
        if (qmi_transact(dev, node, port, txn++, DADA_NAS_GET_SIGNAL_INFO, req, n, resp, sizeof(resp), &rlen)) {
            DadaNasDecodeSignalInfo(resp, rlen, &sig);
        }
        puts_raw("  \"nasFound\": true, \"regState\": "); put_u64(ss.RegState);
        puts_raw(", \"mcc\": "); put_u64(ss.Mcc);
        puts_raw(", \"mnc\": "); put_u64(ss.Mnc);
        puts_raw(", \"operator\": "); put_json_str(ss.OperatorName);
        puts_raw(", \"lteRsrp\": "); put_i32(sig.LteRsrp);
        puts_raw(", \"nr5gRsrp\": "); put_i32(sig.Nr5gRsrp); puts_raw("\n");
    } else {
        puts_raw("  \"nasFound\": false\n");
    }
    puts_raw("}\n");
}

static void put_hex_bytes(const dm_u8 *buf, dm_u32 len) {
    static const char hex[] = "0123456789abcdef";
    puts_raw("\"");
    for (dm_u32 i = 0; i < len; i++) {
        char s[3] = { hex[buf[i] >> 4], hex[buf[i] & 0xFu], '\0' };
        puts_raw(s);
    }
    puts_raw("\"");
}

static void print_smem_dump(const DADA_MODEM_SMEM_DUMP *d) {
    puts_raw("{\n");
    puts_raw("  \"partitionOff\": "); put_hex64(d->PartitionOff); puts_raw(",\n");
    puts_raw("  \"partitionSize\": "); put_u64(d->PartitionSize); puts_raw(",\n");
    puts_raw("  \"descLen\": "); put_u64(d->DescLen); puts_raw(",\n");
    puts_raw("  \"descHex\": "); put_hex_bytes(d->Desc, d->DescLen < 32u ? d->DescLen : 32u); puts_raw(",\n");
    puts_raw("  \"txLen\": "); put_u64(d->TxLen); puts_raw(",\n");
    puts_raw("  \"txHeadHex\": "); put_hex_bytes(d->TxHead, d->TxLen < 2048u ? d->TxLen : 2048u); puts_raw(",\n");
    puts_raw("  \"rxLen\": "); put_u64(d->RxLen); puts_raw(",\n");
    puts_raw("  \"rxHeadHex\": "); put_hex_bytes(d->RxHead, d->RxLen < 2048u ? d->RxLen : 2048u); puts_raw(",\n");
    puts_raw("  \"smp2pInLen\": "); put_u64(d->Smp2pInLen); puts_raw(",\n");
    puts_raw("  \"smp2pInHex\": "); put_hex_bytes(d->Smp2pIn, d->Smp2pInLen < 128u ? d->Smp2pInLen : 128u); puts_raw(",\n");
    puts_raw("  \"smp2pOutLen\": "); put_u64(d->Smp2pOutLen); puts_raw(",\n");
    puts_raw("  \"smp2pOutHex\": "); put_hex_bytes(d->Smp2pOut, d->Smp2pOutLen < 128u ? d->Smp2pOutLen : 128u); puts_raw("\n}\n");
}

void mainCRTStartup(void) {
    gOut = GetStdHandle(STD_OUTPUT_HANDLE);
    LPWSTR cmd = GetCommandLineW();
    int mode = 0; /* 0=snapshot, 1=boot, 2=shutdown, 3=probe-qmi, 4=at */
    char at_cmd[128] = "ATI\r";

    if (cmd) {
        for (size_t i = 0; cmd[i]; i++) {
            if (cmd[i] == L'-' && cmd[i + 1] == L'-') {
                if (cmd[i + 2] == L'b') mode = 1;
                else if (cmd[i + 2] == L's' && cmd[i + 3] == L'h') mode = 2;
                else if (cmd[i + 2] == L'p') mode = 3;
                else if (cmd[i + 2] == L'd') mode = 5;
                else if (cmd[i + 2] == L'a' && cmd[i + 3] == L't') {
                    mode = 4;
                    size_t j = i + 4;
                    while (cmd[j] == L' ') j++;
                    size_t k = 0;
                    while (cmd[j] && cmd[j] != L' ' && k + 2 < sizeof(at_cmd)) {
                        at_cmd[k++] = (char)(cmd[j++] & 0x7Fu);
                    }
                    if (k > 0) { at_cmd[k++] = '\r'; at_cmd[k] = '\0'; }
                }
            }
        }
    }

    HANDLE dev = CreateFileW(L"\\\\.\\DadaModem", GENERIC_READ | GENERIC_WRITE,
                             FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (dev == INVALID_HANDLE_VALUE) {
        puts_raw("{\"error\": \"failed to open \\\\\\\\.\\\\DadaModem\", \"win32Error\": ");
        put_u64(GetLastError());
        puts_raw("}\n");
        ExitProcess(2);
    }

    DWORD ret = 0;
    if (mode == 1) {
        DADA_MODEM_BOOT_REPLY rep;
        memset(&rep, 0, sizeof(rep));
        DeviceIoControl(dev, DADA_MODEM_BOOT_MPSS_IOCTL, NULL, 0, &rep, sizeof(rep), &ret, NULL);
        print_boot_reply(&rep);
    } else if (mode == 2) {
        DADA_MODEM_BOOT_REPLY rep;
        memset(&rep, 0, sizeof(rep));
        DeviceIoControl(dev, DADA_MODEM_SHUTDOWN_MPSS_IOCTL, NULL, 0, &rep, sizeof(rep), &ret, NULL);
        print_boot_reply(&rep);
    } else if (mode == 3) {
        static DADA_MODEM_SNAPSHOT snap;
        memset(&snap, 0, sizeof(snap));
        DeviceIoControl(dev, DADA_MODEM_SNAPSHOT_IOCTL, NULL, 0, &snap, sizeof(snap), &ret, NULL);
        run_qmi_probe(dev, &snap);
    } else if (mode == 4) {
        static DADA_MODEM_AT_RX_REP rep;
        DADA_MODEM_RX_REQ rx_req = { 1000u, 0u };
        DeviceIoControl(dev, DADA_MODEM_AT_TX_IOCTL, at_cmd, (DWORD)strlen(at_cmd), NULL, 0, &ret, NULL);
        memset(&rep, 0, sizeof(rep));
        DeviceIoControl(dev, DADA_MODEM_AT_RX_IOCTL, &rx_req, sizeof(rx_req), &rep, sizeof(rep), &ret, NULL);
        if (rep.Bytes < sizeof(rep.Data)) rep.Data[rep.Bytes] = '\0';
        else rep.Data[sizeof(rep.Data) - 1] = '\0';
        puts_raw("{\"atBytes\": "); put_u64(rep.Bytes);
        puts_raw(", \"atResponse\": "); put_json_str((const char *)rep.Data); puts_raw("}\n");
    } else if (mode == 5) {
        static DADA_MODEM_SMEM_DUMP dump;
        memset(&dump, 0, sizeof(dump));
        DeviceIoControl(dev, DADA_MODEM_DUMP_SMEM_IOCTL, NULL, 0, &dump, sizeof(dump), &ret, NULL);
        print_smem_dump(&dump);
    } else {
        static DADA_MODEM_SNAPSHOT snap;
        memset(&snap, 0, sizeof(snap));
        DeviceIoControl(dev, DADA_MODEM_SNAPSHOT_IOCTL, NULL, 0, &snap, sizeof(snap), &ret, NULL);
        print_snapshot(&snap);
    }

    CloseHandle(dev);
    ExitProcess(0);
}

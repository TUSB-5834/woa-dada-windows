/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Freestanding Win32 service + console daemon for Xiaomi 15 (dada) MPSS modem.
 *
 * Responsibilities:
 *  - Isolates all EFS writes into Copy-on-Write files under %ProgramData%\Dada\Modem\rw\efs
 *    seeded from read-only snapshots under %ProgramData%\Dada\Modem\ro\efs (NEVER touches UFS LUNs).
 *  - Loads PD-Mapper *.jsn definitions from %ProgramData%\Dada\Modem\ro\pd.
 *  - Triggers PASSIVE_LEVEL MPSS PAS boot via \\.\DadaModem (unless --no-boot).
 *  - Publishes RMTFS (14), PD-Mapper (66), and TQFTP (4096) on QRTR and services MPSS requests.
 */
#include <windows.h>
#include <winioctl.h>
#include <string.h>
#include "abi.h"
#include "proto.h"

static HANDLE gStopEvent = NULL;
static HANDLE gDev = INVALID_HANDLE_VALUE;
static SERVICE_STATUS_HANDLE gSvcStatusHandle = NULL;
static SERVICE_STATUS gSvcStatus = { SERVICE_WIN32_OWN_PROCESS, 0, 0, 0, 0, 0, 0 };

typedef struct {
    WCHAR RoRoot[MAX_PATH];
    WCHAR RwRoot[MAX_PATH];
    HANDLE Dev;
} MODEM_SVC_CTX;

static size_t w_len(const WCHAR *s) {
    size_t n = 0;
    while (s[n]) n++;
    return n;
}

static int join_path_ascii(const WCHAR *root, const char *rel, WCHAR *out, size_t cap) {
    size_t rlen = w_len(root);
    if (rlen + 2 >= cap) return 0;
    for (size_t i = 0; i < rlen; i++) out[i] = root[i];
    size_t pos = rlen;
    if (rel && rel[0]) {
        if (pos > 0 && out[pos - 1] != L'\\') out[pos++] = L'\\';
        for (size_t i = 0; rel[i]; i++) {
            if (pos + 1 >= cap) return 0;
            out[pos++] = (rel[i] == '/') ? L'\\' : (WCHAR)(unsigned char)rel[i];
        }
    }
    out[pos] = 0;
    return 1;
}

static void ensure_dirs_for_file(const WCHAR *full) {
    WCHAR tmp[MAX_PATH];
    size_t n = w_len(full);
    if (n >= MAX_PATH) return;
    for (size_t i = 0; i <= n; i++) tmp[i] = full[i];
    for (size_t i = 3; i < n; i++) {
        if (tmp[i] == L'\\') {
            tmp[i] = 0;
            CreateDirectoryW(tmp, NULL);
            tmp[i] = L'\\';
        }
    }
}

static void log_line(const char *msg) {
    HANDLE h = CreateFileW(L"C:\\ProgramData\\Dada\\Modem\\service-log.txt",
                           FILE_APPEND_DATA, FILE_SHARE_READ | FILE_SHARE_WRITE,
                           NULL, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h != INVALID_HANDLE_VALUE) {
        DWORD wr = 0;
        WriteFile(h, msg, (DWORD)strlen(msg), &wr, NULL);
        WriteFile(h, "\r\n", 2, &wr, NULL);
        CloseHandle(h);
    }
}

typedef struct {
    char Buf[512];
    size_t Len;
} LOG_BUF;

static void lb_str(LOG_BUF *b, const char *s) {
    if (!s) return;
    while (*s && b->Len + 1 < sizeof(b->Buf)) {
        char c = *s++;
        b->Buf[b->Len++] = (c >= 0x20 && c < 0x7F) ? c : '.';
    }
    b->Buf[b->Len] = '\0';
}

static void lb_u32(LOG_BUF *b, dm_u32 v) {
    char tmp[16];
    int n = 0;
    if (v == 0) tmp[n++] = '0';
    else while (v > 0 && n < 16) { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (n > 0 && b->Len + 1 < sizeof(b->Buf)) b->Buf[b->Len++] = tmp[--n];
    b->Buf[b->Len] = '\0';
}

static void lb_hex(LOG_BUF *b, const dm_u8 *data, dm_u32 len, dm_u32 max_bytes) {
    static const char kHex[] = "0123456789abcdef";
    dm_u32 n = len < max_bytes ? len : max_bytes;
    for (dm_u32 i = 0; i < n && b->Len + 2 < sizeof(b->Buf); i++) {
        b->Buf[b->Len++] = kHex[data[i] >> 4];
        b->Buf[b->Len++] = kHex[data[i] & 0xFu];
    }
    b->Buf[b->Len] = '\0';
}

static void log_tqftp_event(dm_u32 src_port, const dm_u8 *req, dm_u32 req_len,
                            const dm_u8 *resp, dm_u32 resp_len) {
    if (req_len < 2u) return;
    dm_u16 op = (dm_u16)(((dm_u16)req[0] << 8) | req[1]);
    dm_u16 rop = (resp_len >= 2u) ? (dm_u16)(((dm_u16)resp[0] << 8) | resp[1]) : 0u;

    /* Avoid spamming logs on middle DATA/ACK blocks of large MBN transfers. */
    if (op == DADA_TFTP_OP_ACK && resp_len > 0 && rop == DADA_TFTP_OP_DATA) {
        dm_u16 ack_blk = (req_len >= 4u) ? (dm_u16)(((dm_u16)req[2] << 8) | req[3]) : 0u;
        if (ack_blk != 0u && resp_len >= 516u) return;
    }
    if (op == DADA_TFTP_OP_DATA && resp_len > 0 && rop == DADA_TFTP_OP_ACK) {
        dm_u16 blk = (req_len >= 4u) ? (dm_u16)(((dm_u16)req[2] << 8) | req[3]) : 0u;
        if (blk > 1u && req_len >= 516u) return;
    }

    LOG_BUF lb = { { 0 }, 0 };
    lb_str(&lb, "TQFTP p="); lb_u32(&lb, src_port);
    if (op == DADA_TFTP_OP_RRQ || op == DADA_TFTP_OP_WRQ) {
        lb_str(&lb, op == DADA_TFTP_OP_RRQ ? " RRQ " : " WRQ ");
        const char *p = (const char *)(req + 2);
        const char *end = (const char *)(req + req_len);
        const char *z = (const char *)memchr(p, '\0', (size_t)(end - p));
        if (z) {
            lb_str(&lb, p);
            p = z + 1;
            z = (const char *)memchr(p, '\0', (size_t)(end - p));
            if (z) p = z + 1;
            lb_str(&lb, " [");
            int first = 1;
            while (p < end) {
                const char *kz = (const char *)memchr(p, '\0', (size_t)(end - p));
                if (!kz) break;
                const char *k = p;
                p = kz + 1;
                if (p >= end) break;
                const char *vz = (const char *)memchr(p, '\0', (size_t)(end - p));
                if (!vz) break;
                if (!first) lb_str(&lb, ",");
                first = 0;
                lb_str(&lb, k); lb_str(&lb, "="); lb_str(&lb, p);
                p = vz + 1;
            }
            lb_str(&lb, "]");
        }
    } else if (op == DADA_TFTP_OP_DATA) {
        dm_u16 blk = (req_len >= 4u) ? (dm_u16)(((dm_u16)req[2] << 8) | req[3]) : 0u;
        lb_str(&lb, " DATA blk="); lb_u32(&lb, blk);
        lb_str(&lb, " dlen="); lb_u32(&lb, req_len >= 4u ? req_len - 4u : 0u);
    } else if (op == DADA_TFTP_OP_ACK) {
        dm_u16 blk = (req_len >= 4u) ? (dm_u16)(((dm_u16)req[2] << 8) | req[3]) : 0u;
        lb_str(&lb, " ACK blk="); lb_u32(&lb, blk);
    } else {
        lb_str(&lb, " OP="); lb_u32(&lb, op);
        lb_str(&lb, " len="); lb_u32(&lb, req_len);
        lb_str(&lb, " hex="); lb_hex(&lb, req, req_len, 24u);
    }

    lb_str(&lb, " -> ");
    if (resp_len == 0u) {
        lb_str(&lb, "NONE");
    } else if (rop == DADA_TFTP_OP_OACK) {
        lb_str(&lb, "OACK("); lb_u32(&lb, resp_len); lb_str(&lb, ")");
    } else if (rop == DADA_TFTP_OP_DATA) {
        dm_u16 rblk = (resp_len >= 4u) ? (dm_u16)(((dm_u16)resp[2] << 8) | resp[3]) : 0u;
        lb_str(&lb, "DATA blk="); lb_u32(&lb, rblk);
        lb_str(&lb, " dlen="); lb_u32(&lb, resp_len >= 4u ? resp_len - 4u : 0u);
    } else if (rop == DADA_TFTP_OP_ACK) {
        dm_u16 rblk = (resp_len >= 4u) ? (dm_u16)(((dm_u16)resp[2] << 8) | resp[3]) : 0u;
        lb_str(&lb, "ACK blk="); lb_u32(&lb, rblk);
    } else if (rop == DADA_TFTP_OP_ERROR) {
        dm_u16 ec = (resp_len >= 4u) ? (dm_u16)(((dm_u16)resp[2] << 8) | resp[3]) : 0u;
        lb_str(&lb, "ERR("); lb_u32(&lb, ec); lb_str(&lb, "):");
        if (resp_len > 4u) lb_str(&lb, (const char *)(resp + 4));
    } else {
        lb_str(&lb, "OP="); lb_u32(&lb, rop);
    }
    log_line(lb.Buf);
}

static void log_qmi_event(const char *tag, dm_u32 src_port, const dm_u8 *req, dm_u32 req_len,
                          const dm_u8 *resp, dm_u32 resp_len) {
    DADA_QMI_MSG q;
    LOG_BUF lb = { { 0 }, 0 };
    lb_str(&lb, tag); lb_str(&lb, " p="); lb_u32(&lb, src_port);
    if (DadaQmiDecode(req, req_len, &q)) {
        lb_str(&lb, " msg="); lb_u32(&lb, q.MsgId);
        lb_str(&lb, " txn="); lb_u32(&lb, q.TxnId);
        dm_u32 cur = 0;
        DADA_QMI_TLV tlv;
        while (DadaQmiTlvNext(q.Tlvs, q.TlvLen, &cur, &tlv)) {
            if (tlv.Type == 0x01u && tlv.Len > 0 && tlv.Len < 64u &&
                ((q.MsgId == DADA_RMTFS_OPEN && tag[0] == 'R') ||
                 (q.MsgId == DADA_SERVREG_GET_DOMAIN_LIST && tag[0] == 'P'))) {
                char tmp[65];
                memcpy(tmp, tlv.Val, tlv.Len);
                tmp[tlv.Len] = '\0';
                lb_str(&lb, " arg="); lb_str(&lb, tmp);
            } else if (tag[0] == 'R' && q.MsgId == DADA_RMTFS_RW_IOVEC) {
                if (tlv.Type == 0x01u && tlv.Len == 4u) {
                    dm_u32 cid = (dm_u32)tlv.Val[0] | ((dm_u32)tlv.Val[1] << 8) | ((dm_u32)tlv.Val[2] << 16) | ((dm_u32)tlv.Val[3] << 24);
                    lb_str(&lb, " cid="); lb_u32(&lb, cid);
                } else if (tlv.Type == 0x02u && tlv.Len == 1u) {
                    lb_str(&lb, " dir="); lb_u32(&lb, tlv.Val[0]);
                } else if (tlv.Type == 0x03u && tlv.Len >= 13u) {
                    dm_u32 sec = (dm_u32)tlv.Val[1] | ((dm_u32)tlv.Val[2] << 8) | ((dm_u32)tlv.Val[3] << 16) | ((dm_u32)tlv.Val[4] << 24);
                    dm_u32 nsec = (dm_u32)tlv.Val[9] | ((dm_u32)tlv.Val[10] << 8) | ((dm_u32)tlv.Val[11] << 16) | ((dm_u32)tlv.Val[12] << 24);
                    lb_str(&lb, " cnt="); lb_u32(&lb, tlv.Val[0]);
                    lb_str(&lb, " sec="); lb_u32(&lb, sec);
                    lb_str(&lb, " nsec="); lb_u32(&lb, nsec);
                }
            }
        }
    }
    lb_str(&lb, " -> rlen="); lb_u32(&lb, resp_len);
    DADA_QMI_MSG rq;
    if (resp_len > 0 && DadaQmiDecode(resp, resp_len, &rq)) {
        dm_u32 cur = 0;
        DADA_QMI_TLV tlv;
        while (DadaQmiTlvNext(rq.Tlvs, rq.TlvLen, &cur, &tlv)) {
            if (tlv.Type == 0x02u && tlv.Len == 4u) {
                dm_u16 res = (dm_u16)((dm_u16)tlv.Val[0] | ((dm_u16)tlv.Val[1] << 8));
                dm_u16 err = (dm_u16)((dm_u16)tlv.Val[2] | ((dm_u16)tlv.Val[3] << 8));
                lb_str(&lb, " res="); lb_u32(&lb, res);
                lb_str(&lb, " err="); lb_u32(&lb, err);
                break;
            }
        }
    }
    log_line(lb.Buf);
}

static void seed_cow_efs(MODEM_SVC_CTX *ctx) {
    static const char *const kParts[] = { "modemst1", "modemst2", "fsg", "fsc" };
    for (size_t i = 0; i < 4; i++) {
        char rel[32];
        memcpy(rel, "efs\\", 4);
        size_t nl = strlen(kParts[i]);
        memcpy(rel + 4, kParts[i], nl + 1);

        WCHAR ro_p[MAX_PATH], rw_p[MAX_PATH];
        if (!join_path_ascii(ctx->RoRoot, rel, ro_p, MAX_PATH) ||
            !join_path_ascii(ctx->RwRoot, rel, rw_p, MAX_PATH)) {
            continue;
        }
        ensure_dirs_for_file(rw_p);
        if (GetFileAttributesW(rw_p) == INVALID_FILE_ATTRIBUTES &&
            GetFileAttributesW(ro_p) != INVALID_FILE_ATTRIBUTES) {
            CopyFileW(ro_p, rw_p, TRUE);
        }
    }
}

static int svc_efs_path(MODEM_SVC_CTX *ctx, const char *part_name, WCHAR *out, size_t cap) {
    char rel[32];
    memcpy(rel, "efs\\", 4);
    size_t nl = strlen(part_name);
    if (nl + 5 >= sizeof(rel)) return 0;
    memcpy(rel + 4, part_name, nl + 1);
    return join_path_ascii(ctx->RwRoot, rel, out, cap);
}

static int rmtfs_read_part(void *cookie, const char *part_name, dm_u64 off, dm_u8 *dst, dm_u32 len) {
    MODEM_SVC_CTX *ctx = (MODEM_SVC_CTX *)cookie;
    WCHAR path[MAX_PATH];
    if (!svc_efs_path(ctx, part_name, path, MAX_PATH)) return 0;
    HANDLE h = CreateFileW(path, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE,
                           NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h == INVALID_HANDLE_VALUE) {
        memset(dst, 0, len);
        return 1;
    }
    LARGE_INTEGER li;
    li.QuadPart = (LONGLONG)off;
    DWORD got = 0;
    int ok = SetFilePointerEx(h, li, NULL, FILE_BEGIN) && ReadFile(h, dst, len, &got, NULL);
    CloseHandle(h);
    if (!ok) return 0;
    if (got < len) memset(dst + got, 0, len - got);
    return 1;
}

static int rmtfs_write_part(void *cookie, const char *part_name, dm_u64 off, const dm_u8 *src, dm_u32 len) {
    MODEM_SVC_CTX *ctx = (MODEM_SVC_CTX *)cookie;
    WCHAR path[MAX_PATH];
    if (!svc_efs_path(ctx, part_name, path, MAX_PATH)) return 0;
    ensure_dirs_for_file(path);
    HANDLE h = CreateFileW(path, GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE,
                           NULL, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h == INVALID_HANDLE_VALUE) return 0;
    LARGE_INTEGER li;
    li.QuadPart = (LONGLONG)off;
    DWORD wr = 0;
    int ok = SetFilePointerEx(h, li, NULL, FILE_BEGIN) && WriteFile(h, src, len, &wr, NULL) && wr == len;
    CloseHandle(h);
    return ok;
}

static int rmtfs_sync_part(void *cookie, const char *part_name) {
    MODEM_SVC_CTX *ctx = (MODEM_SVC_CTX *)cookie;
    WCHAR path[MAX_PATH];
    if (!svc_efs_path(ctx, part_name, path, MAX_PATH)) return 0;
    HANDLE h = CreateFileW(path, GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE,
                           NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h != INVALID_HANDLE_VALUE) {
        FlushFileBuffers(h);
        CloseHandle(h);
    }
    return 1;
}

static int rmtfs_read_shmem(void *cookie, dm_u32 shmem_off, dm_u8 *dst, dm_u32 len) {
    MODEM_SVC_CTX *ctx = (MODEM_SVC_CTX *)cookie;
    DADA_MODEM_RMTFS_READ_REQ req = { shmem_off, len };
    DWORD ret = 0;
    return DeviceIoControl(ctx->Dev, DADA_MODEM_RMTFS_READ_IOCTL, &req, sizeof(req), dst, len, &ret, NULL) && ret == len;
}

static int rmtfs_write_shmem(void *cookie, dm_u32 shmem_off, const dm_u8 *src, dm_u32 len) {
    MODEM_SVC_CTX *ctx = (MODEM_SVC_CTX *)cookie;
    static dm_u8 io_buf[8 + 4096];
    if (len > 4096u) return 0;
    DADA_MODEM_RMTFS_WRITE_REQ *req = (DADA_MODEM_RMTFS_WRITE_REQ *)io_buf;
    req->Offset = shmem_off;
    req->Length = len;
    memcpy(req->Data, src, len);
    DWORD ret = 0;
    return DeviceIoControl(ctx->Dev, DADA_MODEM_RMTFS_WRITE_IOCTL, io_buf, 8u + len, NULL, 0, &ret, NULL) != 0;
}

static int tqftp_build_win_path_root(const WCHAR *root, const DADA_TQFTP_PATH *tp, WCHAR *out, size_t cap) {
    char rel[160];
    memcpy(rel, "rfs\\", 4);
    size_t rl = strlen(tp->RelPath);
    if (rl + 5 >= sizeof(rel)) return 0;
    memcpy(rel + 4, tp->RelPath, rl + 1);
    return join_path_ascii(root, rel, out, cap);
}

static int tqftp_build_win_path(MODEM_SVC_CTX *ctx, const DADA_TQFTP_PATH *tp, WCHAR *out, size_t cap) {
    const WCHAR *root = (tp->Domain == DADA_TQFTP_DOMAIN_RO) ? ctx->RoRoot : ctx->RwRoot;
    return tqftp_build_win_path_root(root, tp, out, cap);
}

static int tqftp_stat(void *cookie, const DADA_TQFTP_PATH *tp, dm_u32 *size_out) {
    MODEM_SVC_CTX *ctx = (MODEM_SVC_CTX *)cookie;
    WCHAR path[MAX_PATH];
    WIN32_FILE_ATTRIBUTE_DATA fad;
    if (tqftp_build_win_path(ctx, tp, path, MAX_PATH) &&
        GetFileAttributesExW(path, GetFileExInfoStandard, &fad) &&
        !(fad.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) {
        *size_out = fad.nFileSizeLow;
        return 1;
    }
    if ((tp->Domain == DADA_TQFTP_DOMAIN_RW || tp->Domain == DADA_TQFTP_DOMAIN_SHARED) &&
        tqftp_build_win_path_root(ctx->RoRoot, tp, path, MAX_PATH) &&
        GetFileAttributesExW(path, GetFileExInfoStandard, &fad) &&
        !(fad.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) {
        *size_out = fad.nFileSizeLow;
        return 1;
    }
    return 0;
}

static int tqftp_read_at(void *cookie, const DADA_TQFTP_PATH *tp, dm_u32 offset,
                         dm_u8 *dst, dm_u32 len, dm_u32 *got_out) {
    MODEM_SVC_CTX *ctx = (MODEM_SVC_CTX *)cookie;
    WCHAR path[MAX_PATH];
    HANDLE h = INVALID_HANDLE_VALUE;
    if (tqftp_build_win_path(ctx, tp, path, MAX_PATH)) {
        h = CreateFileW(path, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE,
                        NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    }
    if (h == INVALID_HANDLE_VALUE &&
        (tp->Domain == DADA_TQFTP_DOMAIN_RW || tp->Domain == DADA_TQFTP_DOMAIN_SHARED) &&
        tqftp_build_win_path_root(ctx->RoRoot, tp, path, MAX_PATH)) {
        h = CreateFileW(path, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE,
                        NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    }
    if (h == INVALID_HANDLE_VALUE) return 0;
    LARGE_INTEGER li;
    li.QuadPart = (LONGLONG)offset;
    DWORD got = 0;
    int ok = SetFilePointerEx(h, li, NULL, FILE_BEGIN) && ReadFile(h, dst, len, &got, NULL);
    CloseHandle(h);
    if (!ok) return 0;
    *got_out = (dm_u32)got;
    return 1;
}

static int tqftp_write_at(void *cookie, const DADA_TQFTP_PATH *tp, dm_u32 offset,
                          const dm_u8 *src, dm_u32 len, int truncate) {
    MODEM_SVC_CTX *ctx = (MODEM_SVC_CTX *)cookie;
    if (tp->Domain != DADA_TQFTP_DOMAIN_RW) return 0;
    WCHAR path[MAX_PATH];
    if (!tqftp_build_win_path(ctx, tp, path, MAX_PATH)) return 0;
    ensure_dirs_for_file(path);
    HANDLE h = CreateFileW(path, GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE,
                           NULL, truncate ? CREATE_ALWAYS : OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h == INVALID_HANDLE_VALUE) return 0;
    int ok = 1;
    if (len > 0 && src) {
        LARGE_INTEGER li;
        li.QuadPart = (LONGLONG)offset;
        DWORD wr = 0;
        ok = SetFilePointerEx(h, li, NULL, FILE_BEGIN) && WriteFile(h, src, len, &wr, NULL) && wr == len;
    }
    CloseHandle(h);
    return ok;
}

static int tqftp_delete(void *cookie, const DADA_TQFTP_PATH *tp) {
    MODEM_SVC_CTX *ctx = (MODEM_SVC_CTX *)cookie;
    if (tp->Domain != DADA_TQFTP_DOMAIN_RW) return 0;
    WCHAR path[MAX_PATH];
    if (!tqftp_build_win_path(ctx, tp, path, MAX_PATH)) return 0;
    if (DeleteFileW(path)) return 1;
    DWORD err = GetLastError();
    return (err == ERROR_FILE_NOT_FOUND || err == ERROR_PATH_NOT_FOUND) ? 1 : 0;
}

static void load_pd_jsons(MODEM_SVC_CTX *ctx, DADA_PDMAP_DB *db) {
    WCHAR pattern[MAX_PATH];
    if (!join_path_ascii(ctx->RoRoot, "pd\\*.jsn", pattern, MAX_PATH)) return;
    WIN32_FIND_DATAW fd;
    HANDLE fh = FindFirstFileW(pattern, &fd);
    if (fh == INVALID_HANDLE_VALUE) return;
    static char json_buf[32768];
    do {
        if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) continue;
        WCHAR full[MAX_PATH];
        if (!join_path_ascii(ctx->RoRoot, "pd", full, MAX_PATH)) continue;
        size_t n = w_len(full);
        size_t fl = w_len(fd.cFileName);
        if (n + 1 + fl >= MAX_PATH) continue;
        full[n++] = L'\\';
        for (size_t i = 0; i <= fl; i++) full[n + i] = fd.cFileName[i];

        HANDLE h = CreateFileW(full, GENERIC_READ, FILE_SHARE_READ, NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
        if (h != INVALID_HANDLE_VALUE) {
            DWORD got = 0;
            if (ReadFile(h, json_buf, sizeof(json_buf) - 1, &got, NULL) && got > 0) {
                json_buf[got] = '\0';
                DadaPdMapLoadJson(db, json_buf, (dm_u32)got);
            }
            CloseHandle(h);
        }
    } while (FindNextFileW(fh, &fd));
    FindClose(fh);
}

static void send_qrtr(HANDLE dev, const dm_u8 *pkt, dm_u32 len) {
    if (!len) return;
    DWORD ret = 0;
    if (!DeviceIoControl(dev, DADA_MODEM_QRTR_TX_IOCTL, (LPVOID)pkt, len, NULL, 0, &ret, NULL)) {
        LOG_BUF lb = { { 0 }, 0 };
        lb_str(&lb, "QRTR_TX_FAIL len="); lb_u32(&lb, len);
        lb_str(&lb, " err="); lb_u32(&lb, GetLastError());
        log_line(lb.Buf);
    }
}

static void publish_local_services(HANDLE dev, dm_u32 mpss_node, int include_ipa) {
    dm_u8 pkt[64];
    dm_u32 n;
    n = DadaQrtrPackNewServer(pkt, sizeof(pkt), DADA_QMI_SVC_RMTFS, 1u, DADA_QRTR_LOCAL_NODE, DADA_MODEM_PORT_RMTFS, mpss_node);
    send_qrtr(dev, pkt, n);
    n = DadaQrtrPackNewServer(pkt, sizeof(pkt), DADA_QMI_SVC_SERVREG_LOC, 0x0101u, DADA_QRTR_LOCAL_NODE, DADA_MODEM_PORT_PDMAP, mpss_node);
    send_qrtr(dev, pkt, n);
    n = DadaQrtrPackNewServer(pkt, sizeof(pkt), DADA_QRTR_SVC_TQFTP, 1u, DADA_QRTR_LOCAL_NODE, DADA_MODEM_PORT_TQFTP, mpss_node);
    send_qrtr(dev, pkt, n);
    if (include_ipa) {
        /* QMI_IPA host service: svc=0x31(49), instance=0x0101 (vers=1, inst=1) */
        n = DadaQrtrPackNewServer(pkt, sizeof(pkt), DADA_QMI_SVC_IPA, 0x0101u, DADA_QRTR_LOCAL_NODE, DADA_MODEM_PORT_IPA, mpss_node);
        send_qrtr(dev, pkt, n);
    }
}

static void maybe_finish_ipa_handshake(HANDLE dev, DADA_IPA_QMI_SERVER *ipaqmi, int send_ind) {
    if (!send_ind || ipaqmi->InitCompleteSent) return;
    dm_u8 ind_qmi[32], ind_qrtr[96];
    dm_u32 ilen = DadaIpaBuildInitCompleteInd(ind_qmi, sizeof(ind_qmi), ipaqmi->NextIndTxn++);
    dm_u32 qlen = DadaQrtrPackV1(ind_qrtr, sizeof(ind_qrtr), DADA_QRTR_TYPE_DATA,
                                 DADA_QRTR_LOCAL_NODE, DADA_MODEM_PORT_IPA,
                                 ipaqmi->ModemClientNode, ipaqmi->ModemClientPort, ind_qmi, ilen);
    send_qrtr(dev, ind_qrtr, qlen);
    ipaqmi->InitCompleteSent = 1;
    DADA_MODEM_IPA_STATUS ist;
    DWORD iret = 0;
    memset(&ist, 0, sizeof(ist));
    DeviceIoControl(dev, DADA_MODEM_IPA_ENABLE_DATA_IOCTL, NULL, 0, &ist, sizeof(ist), &iret, NULL);
    LOG_BUF lb = { { 0 }, 0 };
    lb_str(&lb, "IPA_HANDSHAKE_COMPLETE dataEnabled="); lb_u32(&lb, ist.DataEnabled);
    lb_str(&lb, " chTx="); lb_u32(&lb, ist.ChStateModemTx);
    lb_str(&lb, " chRx="); lb_u32(&lb, ist.ChStateModemRx);
    lb_str(&lb, " ucResp="); lb_u32(&lb, ist.UcRespWord & 0xFFu);
    log_line(lb.Buf);
}

static void maybe_send_ipa_init_driver(HANDLE dev, DADA_IPA_QMI_SERVER *ipaqmi, dm_u32 mem_offset,
                                       dm_u32 dst_node, dm_u32 dst_port) {
    if (ipaqmi->InitDriverSent) return;
    dm_u8 qmi_req[256], qrtr_pkt[320];
    dm_u32 qmilen = DadaIpaBuildInitDriverReq(qmi_req, sizeof(qmi_req), ipaqmi->NextCliTxn++, mem_offset, 0u);
    dm_u32 qlen = DadaQrtrPackV1(qrtr_pkt, sizeof(qrtr_pkt), DADA_QRTR_TYPE_DATA,
                                 DADA_QRTR_LOCAL_NODE, DADA_MODEM_PORT_IPA_CLIENT,
                                 dst_node, dst_port, qmi_req, qmilen);
    if (qlen) {
        send_qrtr(dev, qrtr_pkt, qlen);
        ipaqmi->InitDriverSent = 1;
        LOG_BUF lb = { { 0 }, 0 };
        lb_str(&lb, "IPA_CLI sent INIT_DRIVER to "); lb_u32(&lb, dst_node);
        lb_str(&lb, ":"); lb_u32(&lb, dst_port);
        lb_str(&lb, " memOff="); lb_u32(&lb, mem_offset);
        lb_str(&lb, " qmiLen="); lb_u32(&lb, qmilen);
        log_line(lb.Buf);
    }
}

static void run_modem_loop(int no_boot) {
    static MODEM_SVC_CTX ctx;
    static DADA_RMTFS_SERVER rmtfs;
    static DADA_PDMAP_DB pdmap;
    static DADA_TQFTP_SERVER tqftp;
    static DADA_IPA_QMI_SERVER ipaqmi;
    static DADA_MODEM_QRTR_RX_REP rx_rep;
    static dm_u8 resp_qmi[12288];
    static dm_u8 resp_qrtr[12384];

    memset(&ctx, 0, sizeof(ctx));
    const WCHAR *ro = L"C:\\ProgramData\\Dada\\Modem\\ro";
    const WCHAR *rw = L"C:\\ProgramData\\Dada\\Modem\\rw";
    memcpy(ctx.RoRoot, ro, (w_len(ro) + 1) * sizeof(WCHAR));
    memcpy(ctx.RwRoot, rw, (w_len(rw) + 1) * sizeof(WCHAR));
    CreateDirectoryW(L"C:\\ProgramData\\Dada", NULL);
    CreateDirectoryW(L"C:\\ProgramData\\Dada\\Modem", NULL);
    CreateDirectoryW(ctx.RoRoot, NULL);
    CreateDirectoryW(ctx.RwRoot, NULL);

    seed_cow_efs(&ctx);
    DadaPdMapInit(&pdmap);
    load_pd_jsons(&ctx, &pdmap);
    DadaTqftpServerInit(&tqftp);
    DadaIpaQmiServerInit(&ipaqmi);

    log_line("dada_modem_service starting (v13 IPA-first + QMI_IPA full ack + QRTR lookup trace)");

    while (WaitForSingleObject(gStopEvent, 0) != WAIT_OBJECT_0) {
        gDev = CreateFileW(L"\\\\.\\DadaModem", GENERIC_READ | GENERIC_WRITE,
                           FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
        if (gDev == INVALID_HANDLE_VALUE) {
            Sleep(500);
            continue;
        }
        ctx.Dev = gDev;

        int ipa_started = 0;
        dm_u32 ipa_mem_off = 0;
        if (!no_boot) {
            /* Match Linux ipa_probe -> remoteproc_mpss order: bring up IPA/SMMU/SMEM497/GSI BEFORE booting MPSS. */
            DADA_MODEM_IPA_STATUS ipa_st;
            DWORD iret = 0;
            memset(&ipa_st, 0, sizeof(ipa_st));
            if (DeviceIoControl(gDev, DADA_MODEM_IPA_START_IOCTL, NULL, 0, &ipa_st, sizeof(ipa_st), &iret, NULL)) {
                ipa_started = ipa_st.Started ? 1 : 0;
                ipa_mem_off = ipa_st.MemOffset;
                LOG_BUF lb = { { 0 }, 0 };
                lb_str(&lb, "IPA_START started="); lb_u32(&lb, ipa_st.Started);
                lb_str(&lb, " step="); lb_u32(&lb, ipa_st.Step);
                lb_str(&lb, " smmu="); lb_u32(&lb, ipa_st.SmmuReady);
                lb_str(&lb, " s2cr="); lb_u32(&lb, ipa_st.SmmuS2cr);
                lb_str(&lb, " gsi="); lb_u32(&lb, ipa_st.GsiStatus);
                log_line(lb.Buf);
            }

            DADA_MODEM_BOOT_REPLY boot_rep;
            DWORD ret = 0;
            if (DeviceIoControl(gDev, DADA_MODEM_BOOT_MPSS_IOCTL, NULL, 0, &boot_rep, sizeof(boot_rep), &ret, NULL)) {
                log_line(boot_rep.NtStatus == 0 ? "MPSS boot IOCTL succeeded" : "MPSS boot IOCTL returned error (see mpss-boot-trace.txt)");
            }
        } else {
            DADA_MODEM_IPA_STATUS ipa_st;
            DWORD iret = 0;
            memset(&ipa_st, 0, sizeof(ipa_st));
            if (DeviceIoControl(gDev, DADA_MODEM_IPA_STATUS_IOCTL, NULL, 0, &ipa_st, sizeof(ipa_st), &iret, NULL)) {
                ipa_started = ipa_st.Started ? 1 : 0;
                ipa_mem_off = ipa_st.MemOffset;
            }
        }

        DADA_MODEM_RMTFS_INFO rinfo;
        DWORD rret = 0;
        memset(&rinfo, 0, sizeof(rinfo));
        DeviceIoControl(gDev, DADA_MODEM_RMTFS_INFO_IOCTL, NULL, 0, &rinfo, sizeof(rinfo), &rret, NULL);

        static const DADA_RMTFS_OPS kRmtfsOps = {
            rmtfs_read_part, rmtfs_write_part, rmtfs_sync_part, rmtfs_read_shmem, rmtfs_write_shmem
        };
        static const DADA_TQFTP_OPS kTqftpOps = { tqftp_stat, tqftp_read_at, tqftp_write_at, tqftp_delete };
        DadaRmtfsInit(&rmtfs, rinfo.PhysAddr, rinfo.BufferSize, &kRmtfsOps, &ctx);

        int published = 0;
        int broadcast_sent = 0;
        while (WaitForSingleObject(gStopEvent, 0) != WAIT_OBJECT_0) {
            if (!broadcast_sent || (ipa_started && !ipaqmi.InitDriverSent)) {
                DADA_MODEM_SNAPSHOT snap;
                DWORD sret = 0;
                memset(&snap, 0, sizeof(snap));
                if (DeviceIoControl(gDev, DADA_MODEM_SNAPSHOT_IOCTL, NULL, 0, &snap, sizeof(snap), &sret, NULL)) {
                    if (!broadcast_sent && snap.IpcrtrOpen) {
                        publish_local_services(gDev, 0xFFFFFFFFu, ipa_started);
                        broadcast_sent = 1;
                        log_line("Broadcasted local QRTR services on IPCRTR open");
                    }
                    if (ipa_started && !ipaqmi.InitDriverSent) {
                        for (dm_u32 i = 0; i < snap.ServerCount; i++) {
                            if (snap.Servers[i].Service == DADA_QMI_SVC_IPA &&
                                snap.Servers[i].Node != DADA_QRTR_LOCAL_NODE) {
                                maybe_send_ipa_init_driver(gDev, &ipaqmi, ipa_mem_off,
                                                           snap.Servers[i].Node, snap.Servers[i].Port);
                                break;
                            }
                        }
                    }
                }
            }
            DADA_MODEM_RX_REQ rx_req = { 100u, 0u };
            DWORD got = 0;
            if (!DeviceIoControl(gDev, DADA_MODEM_QRTR_RX_IOCTL, &rx_req, sizeof(rx_req),
                                 &rx_rep, sizeof(rx_rep), &got, NULL)) {
                DWORD err = GetLastError();
                if (err == ERROR_SEM_TIMEOUT || err == WAIT_TIMEOUT) continue;
                Sleep(50);
                continue;
            }
            DADA_QRTR_PACKET pkt;
            if (!DadaQrtrUnpack(rx_rep.Data, rx_rep.Bytes, &pkt)) continue;

            if (pkt.Type == DADA_QRTR_TYPE_HELLO || (!published && pkt.SrcNode != DADA_QRTR_LOCAL_NODE)) {
                publish_local_services(gDev, pkt.SrcNode, ipa_started);
                published = 1;
                log_line("Published local QRTR services to MPSS");
                if (pkt.Type == DADA_QRTR_TYPE_HELLO) continue;
            }
            if (pkt.Type == DADA_QRTR_TYPE_NEW_SERVER && ipa_started && !ipaqmi.InitDriverSent && pkt.Size >= 20u) {
                dm_u32 svc = (dm_u32)pkt.Payload[4] | ((dm_u32)pkt.Payload[5] << 8) |
                             ((dm_u32)pkt.Payload[6] << 16) | ((dm_u32)pkt.Payload[7] << 24);
                dm_u32 node = (dm_u32)pkt.Payload[12] | ((dm_u32)pkt.Payload[13] << 8) |
                              ((dm_u32)pkt.Payload[14] << 16) | ((dm_u32)pkt.Payload[15] << 24);
                dm_u32 port = (dm_u32)pkt.Payload[16] | ((dm_u32)pkt.Payload[17] << 8) |
                              ((dm_u32)pkt.Payload[18] << 16) | ((dm_u32)pkt.Payload[19] << 24);
                if (svc == DADA_QMI_SVC_IPA && node != DADA_QRTR_LOCAL_NODE) {
                    maybe_send_ipa_init_driver(gDev, &ipaqmi, ipa_mem_off, node, port);
                }
                continue;
            }
            if (pkt.Type == DADA_QRTR_TYPE_NEW_LOOKUP && pkt.Size >= 20u) {
                dm_u32 svc = (dm_u32)pkt.Payload[4] | ((dm_u32)pkt.Payload[5] << 8) |
                             ((dm_u32)pkt.Payload[6] << 16) | ((dm_u32)pkt.Payload[7] << 24);
                dm_u32 inst = (dm_u32)pkt.Payload[8] | ((dm_u32)pkt.Payload[9] << 8) |
                              ((dm_u32)pkt.Payload[10] << 16) | ((dm_u32)pkt.Payload[11] << 24);
                dm_u32 node = (dm_u32)pkt.Payload[12] | ((dm_u32)pkt.Payload[13] << 8) |
                              ((dm_u32)pkt.Payload[14] << 16) | ((dm_u32)pkt.Payload[15] << 24);
                dm_u32 port = (dm_u32)pkt.Payload[16] | ((dm_u32)pkt.Payload[17] << 8) |
                              ((dm_u32)pkt.Payload[18] << 16) | ((dm_u32)pkt.Payload[19] << 24);
                LOG_BUF lb = { { 0 }, 0 };
                lb_str(&lb, "QRTR_LOOKUP svc="); lb_u32(&lb, svc);
                lb_str(&lb, " inst="); lb_u32(&lb, inst);
                lb_str(&lb, " from="); lb_u32(&lb, node);
                lb_str(&lb, ":"); lb_u32(&lb, port);
                log_line(lb.Buf);
                continue;
            }
            if (pkt.Type != DADA_QRTR_TYPE_DATA) continue;

            dm_u32 rlen = 0;
            if (pkt.DstPort == DADA_MODEM_PORT_RMTFS) {
                rlen = DadaRmtfsHandleQmi(&rmtfs, pkt.Payload, pkt.Size, resp_qmi, sizeof(resp_qmi));
                log_qmi_event("RMTFS", pkt.SrcPort, pkt.Payload, pkt.Size, resp_qmi, rlen);
            } else if (pkt.DstPort == DADA_MODEM_PORT_PDMAP) {
                rlen = DadaPdMapHandleQmi(&pdmap, pkt.Payload, pkt.Size, resp_qmi, sizeof(resp_qmi));
                log_qmi_event("PDMAP", pkt.SrcPort, pkt.Payload, pkt.Size, resp_qmi, rlen);
            } else if (pkt.DstPort == DADA_MODEM_PORT_TQFTP) {
                rlen = DadaTqftpServerHandlePacket(&tqftp, &kTqftpOps, &ctx, pkt.SrcNode, pkt.SrcPort,
                                                   pkt.Payload, pkt.Size, resp_qmi, sizeof(resp_qmi));
                log_tqftp_event(pkt.SrcPort, pkt.Payload, pkt.Size, resp_qmi, rlen);
            } else if (pkt.DstPort == DADA_MODEM_PORT_IPA) {
                int send_ind = 0;
                rlen = DadaIpaHandleServerQmi(&ipaqmi, pkt.SrcNode, pkt.SrcPort,
                                              pkt.Payload, pkt.Size, resp_qmi, sizeof(resp_qmi), &send_ind);
                log_qmi_event("IPA_SRV", pkt.SrcPort, pkt.Payload, pkt.Size, resp_qmi, rlen);
                if (rlen > 0) {
                    dm_u32 qlen = DadaQrtrPackV1(resp_qrtr, sizeof(resp_qrtr), DADA_QRTR_TYPE_DATA,
                                                 DADA_QRTR_LOCAL_NODE, pkt.DstPort,
                                                 pkt.SrcNode, pkt.SrcPort, resp_qmi, rlen);
                    send_qrtr(gDev, resp_qrtr, qlen);
                    rlen = 0u;
                }
                maybe_finish_ipa_handshake(gDev, &ipaqmi, send_ind);
            } else if (pkt.DstPort == DADA_MODEM_PORT_IPA_CLIENT) {
                dm_u16 qres = 0xFFFFu, qerr = 0xFFFFu;
                int send_ind = 0;
                if (DadaIpaHandleClientResp(&ipaqmi, pkt.Payload, pkt.Size, &qres, &qerr, &send_ind)) {
                    LOG_BUF lb = { { 0 }, 0 };
                    lb_str(&lb, "IPA_CLI INIT_DRIVER_RSP res="); lb_u32(&lb, qres);
                    lb_str(&lb, " err="); lb_u32(&lb, qerr);
                    lb_str(&lb, " modemReady="); lb_u32(&lb, (dm_u32)ipaqmi.ModemReady);
                    lb_str(&lb, " ucReady="); lb_u32(&lb, (dm_u32)ipaqmi.UcReady);
                    lb_str(&lb, " indReg="); lb_u32(&lb, (dm_u32)ipaqmi.IndRegistered);
                    log_line(lb.Buf);
                    maybe_finish_ipa_handshake(gDev, &ipaqmi, send_ind);
                }
            } else {
                LOG_BUF lb = { { 0 }, 0 };
                lb_str(&lb, "QRTR_OTHER src="); lb_u32(&lb, pkt.SrcNode);
                lb_str(&lb, ":"); lb_u32(&lb, pkt.SrcPort);
                lb_str(&lb, " dst="); lb_u32(&lb, pkt.DstPort);
                lb_str(&lb, " len="); lb_u32(&lb, pkt.Size);
                log_line(lb.Buf);
            }
            if (rlen > 0) {
                dm_u32 qlen = DadaQrtrPackV1(resp_qrtr, sizeof(resp_qrtr), DADA_QRTR_TYPE_DATA,
                                             DADA_QRTR_LOCAL_NODE, pkt.DstPort,
                                             pkt.SrcNode, pkt.SrcPort, resp_qmi, rlen);
                send_qrtr(gDev, resp_qrtr, qlen);
            }
        }
        CloseHandle(gDev);
        gDev = INVALID_HANDLE_VALUE;
    }
}

static void WINAPI svc_ctrl_handler(DWORD ctrl) {
    if (ctrl == SERVICE_CONTROL_STOP || ctrl == SERVICE_CONTROL_SHUTDOWN) {
        gSvcStatus.dwCurrentState = SERVICE_STOP_PENDING;
        SetServiceStatus(gSvcStatusHandle, &gSvcStatus);
        if (gStopEvent) SetEvent(gStopEvent);
    }
}

static void WINAPI svc_main(DWORD argc, LPWSTR *argv) {
    (void)argc; (void)argv;
    gSvcStatusHandle = RegisterServiceCtrlHandlerW(L"dada_modem_service", svc_ctrl_handler);
    if (!gSvcStatusHandle) return;
    gSvcStatus.dwCurrentState = SERVICE_RUNNING;
    gSvcStatus.dwControlsAccepted = SERVICE_ACCEPT_STOP | SERVICE_ACCEPT_SHUTDOWN;
    SetServiceStatus(gSvcStatusHandle, &gSvcStatus);
    run_modem_loop(0);
    gSvcStatus.dwCurrentState = SERVICE_STOPPED;
    SetServiceStatus(gSvcStatusHandle, &gSvcStatus);
}

void mainCRTStartup(void) {
    gStopEvent = CreateEventW(NULL, TRUE, FALSE, NULL);
    LPWSTR cmd = GetCommandLineW();
    int console = 0, no_boot = 0;
    if (cmd) {
        for (size_t i = 0; cmd[i]; i++) {
            if (cmd[i] == L'-' && cmd[i + 1] == L'-') {
                if (cmd[i + 2] == L'c') console = 1;
                if (cmd[i + 2] == L'n') no_boot = 1;
            }
        }
    }
    if (console) {
        run_modem_loop(no_boot);
    } else {
        SERVICE_TABLE_ENTRYW tbl[2] = {
            { (LPWSTR)L"dada_modem_service", svc_main },
            { NULL, NULL }
        };
        if (!StartServiceCtrlDispatcherW(tbl)) {
            run_modem_loop(no_boot);
        }
    }
    ExitProcess(0);
}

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
#include "qtee_svc.h"
#include "mbim_bridge.h"
#include "ims_dcm_svc.h"
#include "../platform/fw_dir_um.h"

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
        WIN32_FILE_ATTRIBUTE_DATA ro_ad, rw_ad;
        if (GetFileAttributesExW(ro_p, GetFileExInfoStandard, &ro_ad) &&
            !(ro_ad.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) {
            int need_copy = 0;
            if (!GetFileAttributesExW(rw_p, GetFileExInfoStandard, &rw_ad)) {
                need_copy = 1;
            } else if (rw_ad.nFileSizeHigh < ro_ad.nFileSizeHigh ||
                       (rw_ad.nFileSizeHigh == ro_ad.nFileSizeHigh && rw_ad.nFileSizeLow < ro_ad.nFileSizeLow)) {
                /* Re-seed if an earlier boot left a truncated/corrupt EFS file (e.g. 4 MiB vs 8 MiB). */
                need_copy = 1;
            }
            if (need_copy) {
                CopyFileW(ro_p, rw_p, FALSE);
            }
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

static dm_u32 tqftp_fnv1a32_rel(const char *rel_path) {
    dm_u32 h = 2166136261u;
    for (const char *p = rel_path; *p; p++) {
        unsigned char c = (unsigned char)*p;
        if (c == '\\') c = '/';
        else if (c >= 'A' && c <= 'Z') c = (unsigned char)(c - 'A' + 'a');
        h ^= (dm_u32)c;
        h *= 16777619u;
    }
    return h;
}

static int tqftp_build_win_path_root_ex(const WCHAR *root, const char *rel_path, WCHAR *out, size_t cap) {
    char rel[220];
    memcpy(rel, "rfs\\", 4);
    size_t rl = strlen(rel_path);
    if (rl + 5 >= sizeof(rel)) return 0;
    memcpy(rel + 4, rel_path, rl + 1);
    return join_path_ascii(root, rel, out, cap);
}

/* Duplicate basenames in INF [SourceDisksFiles] (e.g. mcfg_sw.mbn, mcfg_hw.mbn,
 * qdsp6m.qdb, modemuo.jsn) are packaged in-place as <stem>_<fnv1a32><ext> so both
 * pnputil and offline libwintool.so installs share the exact same layout. */
static int tqftp_build_hashed_win_path_root_ex(const WCHAR *root, const char *rel_path, WCHAR *out, size_t cap) {
    static const char kHex[] = "0123456789abcdef";
    size_t rl = strlen(rel_path);
    if (rl == 0 || rl + 16 >= 220) return 0;

    size_t last_sep = 0;
    int has_sep = 0;
    size_t last_dot = rl;
    for (size_t i = 0; i < rl; i++) {
        if (rel_path[i] == '/' || rel_path[i] == '\\') {
            last_sep = i;
            has_sep = 1;
            last_dot = rl;
        } else if (rel_path[i] == '.') {
            last_dot = i;
        }
    }
    (void)has_sep;
    (void)last_sep;

    dm_u32 h = tqftp_fnv1a32_rel(rel_path);
    char alt[220];
    size_t pos = 0;
    memcpy(alt, rel_path, last_dot);
    pos = last_dot;
    alt[pos++] = '_';
    for (int shift = 28; shift >= 0; shift -= 4) {
        alt[pos++] = kHex[(h >> shift) & 0xFu];
    }
    size_t ext_len = rl - last_dot;
    memcpy(alt + pos, rel_path + last_dot, ext_len + 1u);
    return tqftp_build_win_path_root_ex(root, alt, out, cap);
}

static int tqftp_build_win_path_root(const WCHAR *root, const DADA_TQFTP_PATH *tp, WCHAR *out, size_t cap) {
    return tqftp_build_win_path_root_ex(root, tp->RelPath, out, cap);
}

/* rfs\mbnconfig\image\modem_pr\mcfg is byte-identical to rfs\firmware\image\modem_pr\mcfg;
 * alias mbnconfig\... -> firmware\... so packages do not duplicate 35 MB of MBNs. */
static int tqftp_make_mbnconfig_alias_rel(const DADA_TQFTP_PATH *tp, char *alt, size_t alt_cap) {
    const char *rp = tp->RelPath;
    if (strncmp(rp, "mbnconfig\\", 10) != 0 && strncmp(rp, "mbnconfig/", 10) != 0) return 0;
    size_t tail_len = strlen(rp + 9);
    if (8u + tail_len + 1u >= alt_cap) return 0;
    memcpy(alt, "firmware", 8);
    memcpy(alt + 8, rp + 9, tail_len + 1u);
    return 1;
}

static int tqftp_build_win_path(MODEM_SVC_CTX *ctx, const DADA_TQFTP_PATH *tp, WCHAR *out, size_t cap) {
    const WCHAR *root = (tp->Domain == DADA_TQFTP_DOMAIN_RO) ? ctx->RoRoot : ctx->RwRoot;
    return tqftp_build_win_path_root(root, tp, out, cap);
}

static int tqftp_try_stat_path(const WCHAR *path, dm_u32 *size_out) {
    WIN32_FILE_ATTRIBUTE_DATA fad;
    if (GetFileAttributesExW(path, GetFileExInfoStandard, &fad) &&
        !(fad.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) {
        *size_out = fad.nFileSizeLow;
        return 1;
    }
    return 0;
}

static int tqftp_stat(void *cookie, const DADA_TQFTP_PATH *tp, dm_u32 *size_out) {
    MODEM_SVC_CTX *ctx = (MODEM_SVC_CTX *)cookie;
    WCHAR path[320];
    if (tqftp_build_win_path(ctx, tp, path, RTL_NUMBER_OF(path)) &&
        tqftp_try_stat_path(path, size_out)) {
        return 1;
    }
    if ((tp->Domain == DADA_TQFTP_DOMAIN_RW || tp->Domain == DADA_TQFTP_DOMAIN_SHARED) &&
        tqftp_build_win_path_root(ctx->RoRoot, tp, path, RTL_NUMBER_OF(path)) &&
        tqftp_try_stat_path(path, size_out)) {
        return 1;
    }
    if (tqftp_build_hashed_win_path_root_ex(ctx->RoRoot, tp->RelPath, path, RTL_NUMBER_OF(path)) &&
        tqftp_try_stat_path(path, size_out)) {
        return 1;
    }
    char alias_rel[220];
    if (tqftp_make_mbnconfig_alias_rel(tp, alias_rel, sizeof(alias_rel))) {
        if (tqftp_build_win_path_root_ex(ctx->RoRoot, alias_rel, path, RTL_NUMBER_OF(path)) &&
            tqftp_try_stat_path(path, size_out)) {
            return 1;
        }
        if (tqftp_build_hashed_win_path_root_ex(ctx->RoRoot, alias_rel, path, RTL_NUMBER_OF(path)) &&
            tqftp_try_stat_path(path, size_out)) {
            return 1;
        }
    }
    return 0;
}

static HANDLE tqftp_try_open_ro(const WCHAR *path) {
    return CreateFileW(path, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE,
                       NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
}

static int tqftp_read_at(void *cookie, const DADA_TQFTP_PATH *tp, dm_u32 offset,
                         dm_u8 *dst, dm_u32 len, dm_u32 *got_out) {
    MODEM_SVC_CTX *ctx = (MODEM_SVC_CTX *)cookie;
    WCHAR path[320];
    HANDLE h = INVALID_HANDLE_VALUE;
    if (tqftp_build_win_path(ctx, tp, path, RTL_NUMBER_OF(path))) {
        h = tqftp_try_open_ro(path);
    }
    if (h == INVALID_HANDLE_VALUE &&
        (tp->Domain == DADA_TQFTP_DOMAIN_RW || tp->Domain == DADA_TQFTP_DOMAIN_SHARED) &&
        tqftp_build_win_path_root(ctx->RoRoot, tp, path, RTL_NUMBER_OF(path))) {
        h = tqftp_try_open_ro(path);
    }
    if (h == INVALID_HANDLE_VALUE &&
        tqftp_build_hashed_win_path_root_ex(ctx->RoRoot, tp->RelPath, path, RTL_NUMBER_OF(path))) {
        h = tqftp_try_open_ro(path);
    }
    if (h == INVALID_HANDLE_VALUE) {
        char alias_rel[220];
        if (tqftp_make_mbnconfig_alias_rel(tp, alias_rel, sizeof(alias_rel))) {
            if (tqftp_build_win_path_root_ex(ctx->RoRoot, alias_rel, path, RTL_NUMBER_OF(path))) {
                h = tqftp_try_open_ro(path);
            }
            if (h == INVALID_HANDLE_VALUE &&
                tqftp_build_hashed_win_path_root_ex(ctx->RoRoot, alias_rel, path, RTL_NUMBER_OF(path))) {
                h = tqftp_try_open_ro(path);
            }
        }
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
    /* QTEE / MINK modem services: 5013 (MINK Modem Opener) and 1059 (QTEELS) */
    n = DadaQrtrPackNewServer(pkt, sizeof(pkt), DADA_QRTR_SVC_MINK_MODEM, 1u, DADA_QRTR_LOCAL_NODE, DADA_MODEM_PORT_MINK, mpss_node);
    send_qrtr(dev, pkt, n);
    n = DadaQrtrPackNewServer(pkt, sizeof(pkt), DADA_QRTR_SVC_QTEELS, 1u, DADA_QRTR_LOCAL_NODE, DADA_MODEM_PORT_QTEELS, mpss_node);
    send_qrtr(dev, pkt, n);
}

#define MINK_MAX_HANDLES 32u
typedef struct {
    dm_u32 QteeObjId[MINK_MAX_HANDLES];
} MINK_BRIDGE_STATE;

static dm_u32 handle_mink_5013(DADA_QTEE_SVC *qtee, MINK_BRIDGE_STATE *mb,
                               dm_u32 src_node, dm_u32 src_port,
                               const dm_u8 *req_buf, dm_u32 req_len,
                               dm_u8 *resp_buf, dm_u32 resp_cap) {
    DADA_LXCOM_REQ lr;
    LOG_BUF lb = { { 0 }, 0 };
    lb_str(&lb, "MINK5013 src="); lb_u32(&lb, src_node); lb_str(&lb, ":"); lb_u32(&lb, src_port);
    lb_str(&lb, " len="); lb_u32(&lb, req_len);
    if (!DadaLxcomParseReq(req_buf, req_len, &lr)) {
        lb_str(&lb, " parse=FAIL hex="); lb_hex(&lb, req_buf, req_len, 32u);
        log_line(lb.Buf);
        return 0u;
    }
    lb_str(&lb, " type="); lb_u32(&lb, lr.Type);
    lb_str(&lb, " inv="); lb_u32(&lb, lr.InvokeId);
    lb_str(&lb, " h="); lb_u32(&lb, (dm_u32)lr.Handle);
    lb_str(&lb, " op="); lb_u32(&lb, (dm_u32)lr.Op);
    lb_str(&lb, " cnt="); lb_u32(&lb, (dm_u32)lr.Counts);

    if (lr.Type == DADA_LXCOM_CLOSE) {
        if (lr.Handle > 0 && (dm_u32)lr.Handle < MINK_MAX_HANDLES && mb->QteeObjId[lr.Handle]) {
            DadaQteeSvcReleaseObj(qtee, mb->QteeObjId[lr.Handle]);
            mb->QteeObjId[lr.Handle] = 0u;
        }
        log_line(lb.Buf);
        return 0u;
    }
    if (lr.Type != DADA_LXCOM_REQUEST) {
        log_line(lb.Buf);
        return 0u;
    }

    if (lr.Handle == 0 && lr.Op == 0 && lr.Ib0 && lr.Ib0Len == 4u) {
        dm_u32 uid = (dm_u32)lr.Ib0[0] | ((dm_u32)lr.Ib0[1] << 8) |
                     ((dm_u32)lr.Ib0[2] << 16) | ((dm_u32)lr.Ib0[3] << 24);
        dm_u32 qobj = 0;
        dm_i32 qres = -1;
        int ok = DadaQteeSvcOpenUid(qtee, uid, &qobj, &qres);
        lb_str(&lb, " MODEM_OPEN uid="); lb_u32(&lb, uid);
        lb_str(&lb, " ok="); lb_u32(&lb, (dm_u32)ok);
        lb_str(&lb, " obj="); lb_u32(&lb, qobj);
        lb_str(&lb, " res="); lb_u32(&lb, (dm_u32)qres);
        if (ok && qobj != 0) {
            dm_u16 slot = 0;
            for (dm_u16 i = 1; i < MINK_MAX_HANDLES; i++) {
                if (mb->QteeObjId[i] == 0u) {
                    mb->QteeObjId[i] = qobj;
                    slot = i;
                    break;
                }
            }
            if (slot != 0) {
                lb_str(&lb, " slot="); lb_u32(&lb, slot);
                log_line(lb.Buf);
                return DadaLxcomBuildSuccObj(resp_buf, resp_cap, lr.InvokeId, 0u, slot);
            }
            DadaQteeSvcReleaseObj(qtee, qobj);
            log_line(lb.Buf);
            return DadaLxcomBuildErr(resp_buf, resp_cap, lr.InvokeId, -93);
        }
        log_line(lb.Buf);
        return DadaLxcomBuildErr(resp_buf, resp_cap, lr.InvokeId, qres ? qres : 1);
    }

    if (lr.Handle > 0 && (dm_u32)lr.Handle < MINK_MAX_HANDLES && mb->QteeObjId[lr.Handle]) {
        dm_u32 qobj = mb->QteeObjId[lr.Handle];
        dm_u32 op = (dm_u32)lr.Op & 0xFFFFu;
        if (op == 0xFFFFu) {
            DadaQteeSvcReleaseObj(qtee, qobj);
            mb->QteeObjId[lr.Handle] = 0u;
            lb_str(&lb, " RELEASE=0");
            log_line(lb.Buf);
            return DadaLxcomBuildSuccBuf(resp_buf, resp_cap, lr.InvokeId, NULL, 0u);
        }
        static dm_u8 out_tmp[4096];
        dm_u32 out_cap = lr.Ob0Max <= sizeof(out_tmp) ? lr.Ob0Max : sizeof(out_tmp);
        dm_u32 out_len = 0;
        dm_i32 qres = -1;
        int ok = DadaQteeSvcInvokeObj(qtee, qobj, op, lr.Ib0, lr.Ib0Len,
                                      out_cap ? out_tmp : NULL, out_cap, &out_len, &qres);
        lb_str(&lb, " FWD ok="); lb_u32(&lb, (dm_u32)ok);
        lb_str(&lb, " res="); lb_u32(&lb, (dm_u32)qres);
        lb_str(&lb, " out="); lb_u32(&lb, out_len);
        log_line(lb.Buf);
        if (ok && qres == 0) {
            return DadaLxcomBuildSuccBuf(resp_buf, resp_cap, lr.InvokeId, out_cap ? out_tmp : NULL, out_len);
        }
        return DadaLxcomBuildErr(resp_buf, resp_cap, lr.InvokeId, qres ? qres : 1);
    }

    lb_str(&lb, " UNHANDLED hex="); lb_hex(&lb, req_buf, req_len, 32u);
    log_line(lb.Buf);
    return DadaLxcomBuildErr(resp_buf, resp_cap, lr.InvokeId, 2);
}

static void handle_qteels_1059(HANDLE dev, DADA_QTEE_SVC *qtee,
                               dm_u32 src_node, dm_u32 src_port,
                               const dm_u8 *req_buf, dm_u32 req_len) {
    LOG_BUF lb = { { 0 }, 0 };
    lb_str(&lb, "QTEELS_RX src="); lb_u32(&lb, src_node); lb_str(&lb, ":"); lb_u32(&lb, src_port);
    lb_str(&lb, " len="); lb_u32(&lb, req_len);
    lb_str(&lb, " hex="); lb_hex(&lb, req_buf, req_len, 48u);
    log_line(lb.Buf);

    DADA_QTEELS_REQ qr;
    if (!DadaQteelsParseReq(req_buf, req_len, &qr)) {
        log_line("QTEELS_RX not QMI");
        return;
    }

    LOG_BUF tlb = { { 0 }, 0 };
    lb_str(&tlb, "QTEELS_PARSED msg="); lb_u32(&tlb, qr.MsgId);
    lb_str(&tlb, " qmiTxn="); lb_u32(&tlb, qr.QmiTxn);
    lb_str(&tlb, " f0="); lb_u32(&tlb, qr.Field0);
    lb_str(&tlb, " txn="); lb_u32(&tlb, qr.Transaction);
    lb_str(&tlb, " sec="); lb_u32(&tlb, qr.Secure);
    lb_str(&tlb, " tag="); lb_u32(&tlb, qr.BlobTag);
    lb_str(&tlb, " inLen="); lb_u32(&tlb, qr.PayloadLen);
    log_line(tlb.Buf);

    /* Step 1: Send immediate QTEELS ACK response */
    dm_u8 ack_qmi[64], qrtr_pkt[1400];
    dm_u32 apos = DadaQmiBegin(ack_qmi, sizeof(ack_qmi), DADA_QMI_RESPONSE, qr.QmiTxn, qr.MsgId);
    apos = DadaQmiAddResult(ack_qmi, sizeof(ack_qmi), apos, 0u, 0u);
    DadaQmiFinish(ack_qmi, apos);
    dm_u32 qlen = DadaQrtrPackV1(qrtr_pkt, sizeof(qrtr_pkt), DADA_QRTR_TYPE_DATA,
                                 DADA_QRTR_LOCAL_NODE, DADA_MODEM_PORT_QTEELS,
                                 src_node, src_port, ack_qmi, apos);
    send_qrtr(dev, qrtr_pkt, qlen);

    /* Step 2: Invoke IPFM uid=119 op=4 (secure) or op=7 (non-secure) */
    if (qr.Payload && qr.PayloadLen > 0 && qtee->Started) {
        static dm_u8 pfm_out[DADA_QTEELS_MAX_PAYLOAD];
        dm_u32 pfm_out_len = 0;
        dm_i32 pfm_res = -1;
        dm_u32 pfm_op = qr.Secure ? 4u : 7u;
        int ok = DadaQteeSvcInvokePfm(qtee, pfm_op, qr.Payload, qr.PayloadLen,
                                      pfm_out, sizeof(pfm_out), &pfm_out_len, &pfm_res);

        /* Step 3: Send symmetric 4-TLV QTEELS indication (t=1 status, t=2 txn, t=3 sec, t=4 len+payload) */
        static dm_u8 ind_qmi[DADA_QTEELS_MAX_IND_LEN + 16u];
        dm_u32 status_val = (ok && pfm_res == 0) ? 0u : 6u;
        dm_u32 ipos = DadaQteelsBuildInd(ind_qmi, sizeof(ind_qmi), qr.QmiTxn, qr.MsgId,
                                         status_val, qr.Transaction, qr.Secure,
                                         (ok && pfm_res == 0) ? pfm_out : NULL,
                                         (ok && pfm_res == 0) ? pfm_out_len : 0u);
        LOG_BUF plb = { { 0 }, 0 };
        lb_str(&plb, "QTEELS_PFM op="); lb_u32(&plb, pfm_op);
        lb_str(&plb, " ok="); lb_u32(&plb, (dm_u32)ok);
        lb_str(&plb, " res="); lb_u32(&plb, (dm_u32)pfm_res);
        lb_str(&plb, " in="); lb_u32(&plb, qr.PayloadLen);
        lb_str(&plb, " out="); lb_u32(&plb, pfm_out_len);
        lb_str(&plb, " indLen="); lb_u32(&plb, ipos);
        log_line(plb.Buf);
        if (ipos > 0) {
            qlen = DadaQrtrPackV1(qrtr_pkt, sizeof(qrtr_pkt), DADA_QRTR_TYPE_DATA,
                                  DADA_QRTR_LOCAL_NODE, DADA_MODEM_PORT_QTEELS,
                                  src_node, src_port, ind_qmi, ipos);
            send_qrtr(dev, qrtr_pkt, qlen);
        }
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
                                       dm_u8 skip_uc_load, dm_u32 dst_node, dm_u32 dst_port) {
    if (ipaqmi->InitDriverSent) return;
    dm_u8 qmi_req[256], qrtr_pkt[320];
    dm_u32 qmilen = DadaIpaBuildInitDriverReq(qmi_req, sizeof(qmi_req), ipaqmi->NextCliTxn++, mem_offset, skip_uc_load);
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
        lb_str(&lb, " skipUc="); lb_u32(&lb, skip_uc_load);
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
    static DADA_QTEE_SVC qtee_svc;
    static MINK_BRIDGE_STATE mink_bridge;
    static DADA_MBIM_BRIDGE mbim_bridge;
    static DADA_IMSDCM_SVC ims_dcm;
    static DADA_MODEM_QRTR_RX_REP rx_rep;
    static dm_u8 resp_qmi[12288];
    static dm_u8 resp_qrtr[12384];

    memset(&ctx, 0, sizeof(ctx));
    memset(&qtee_svc, 0, sizeof(qtee_svc));
    memset(&mink_bridge, 0, sizeof(mink_bridge));
    /* Search order: external (C:\ProgramData\Dada\Modem\ro) -> DadaFirmware (%13%\modem\ro) -> own %13%\ro.
     * On first boot (OOBE), PnP may finish applying dada_firmware.inf a couple seconds after SCM starts
     * dada_modem_service. Wait up to 60s so we NEVER boot MPSS or create empty EFS before firmware is ready. */
    const WCHAR *ro = L"C:\\ProgramData\\Dada\\Modem\\ro";
    const WCHAR *rw = L"C:\\ProgramData\\Dada\\Modem\\rw";
    WCHAR pkg_ro[MAX_PATH] = {0}, pkg_probe[MAX_PATH] = {0}, pkg_pfm[MAX_PATH] = {0};
    for (int wait_i = 0; wait_i < 240; wait_i++) {
        if (GetFileAttributesW(L"C:\\ProgramData\\Dada\\Modem\\ro\\pd") != INVALID_FILE_ATTRIBUTES) {
            ro = L"C:\\ProgramData\\Dada\\Modem\\ro";
            break;
        }
        if (DadaFwUmBuildPath(L"modem\\ro\\pd", pkg_probe, MAX_PATH) &&
            GetFileAttributesW(pkg_probe) != INVALID_FILE_ATTRIBUTES &&
            DadaFwUmBuildPath(L"modem\\ro", pkg_ro, MAX_PATH)) {
            (void)DadaFwUmBuildPath(L"modem\\ro\\pfm\\licenses", pkg_pfm, MAX_PATH);
            ro = pkg_ro;
            break;
        }
        WCHAR exe_path[MAX_PATH] = {0};
        DWORD en = GetModuleFileNameW(NULL, exe_path, MAX_PATH);
        if (en > 0 && en < MAX_PATH) {
            while (en > 0 && exe_path[en - 1] != L'\\' && exe_path[en - 1] != L'/') en--;
            if (en > 0 && en + 16 < MAX_PATH) {
                exe_path[en] = L'\0';
                const WCHAR *sro = L"ro";
                const WCHAR *spd = L"ro\\pd";
                const WCHAR *spfm = L"ro\\pfm\\licenses";
                size_t p = 0;
                while (p < en) { pkg_ro[p] = exe_path[p]; pkg_probe[p] = exe_path[p]; pkg_pfm[p] = exe_path[p]; p++; }
                size_t q = 0;
                while (sro[q] && p + q + 1 < MAX_PATH) { pkg_ro[p + q] = sro[q]; q++; }
                pkg_ro[p + q] = L'\0';
                q = 0;
                while (spd[q] && p + q + 1 < MAX_PATH) { pkg_probe[p + q] = spd[q]; q++; }
                pkg_probe[p + q] = L'\0';
                q = 0;
                while (spfm[q] && p + q + 1 < MAX_PATH) { pkg_pfm[p + q] = spfm[q]; q++; }
                pkg_pfm[p + q] = L'\0';
                if (GetFileAttributesW(pkg_probe) != INVALID_FILE_ATTRIBUTES) {
                    ro = pkg_ro;
                    break;
                }
            }
        }
        if (gStopEvent && WaitForSingleObject(gStopEvent, 250) == WAIT_OBJECT_0) break;
        if (!gStopEvent) Sleep(250);
    }
    memcpy(ctx.RoRoot, ro, (w_len(ro) + 1) * sizeof(WCHAR));
    memcpy(ctx.RwRoot, rw, (w_len(rw) + 1) * sizeof(WCHAR));
    CreateDirectoryW(L"C:\\ProgramData\\Dada", NULL);
    CreateDirectoryW(L"C:\\ProgramData\\Dada\\Modem", NULL);
    if (ro != pkg_ro) CreateDirectoryW(ctx.RoRoot, NULL);
    CreateDirectoryW(ctx.RwRoot, NULL);

    seed_cow_efs(&ctx);
    DadaPdMapInit(&pdmap);
    load_pd_jsons(&ctx, &pdmap);
    DadaTqftpServerInit(&tqftp);
    DadaIpaQmiServerInit(&ipaqmi);

    log_line("dada_modem_service starting (v39 SIM-first + WDS profile/sub + VoNR/VoLTE + SMS + DadaPhone IPC)");

    while (WaitForSingleObject(gStopEvent, 0) != WAIT_OBJECT_0) {
        gDev = CreateFileW(L"\\\\.\\DadaModem", GENERIC_READ | GENERIC_WRITE,
                           FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
        if (gDev == INVALID_HANDLE_VALUE) {
            Sleep(500);
            continue;
        }
        ctx.Dev = gDev;

        /* Auto-detect already-running MPSS so service restarts attach cleanly without re-booting MPSS */
        int effective_no_boot = no_boot;
        if (!effective_no_boot) {
            static DADA_MODEM_SNAPSHOT pre_snap;
            DWORD pret = 0;
            memset(&pre_snap, 0, sizeof(pre_snap));
            if (DeviceIoControl(gDev, DADA_MODEM_SNAPSHOT_IOCTL, NULL, 0, &pre_snap, sizeof(pre_snap), &pret, NULL) &&
                pre_snap.MpssAlive && pre_snap.IpcrtrOpen) {
                effective_no_boot = 1;
                log_line("Detected live MPSS (mpssAlive=1, ipcrtrOpen=1); attaching without re-booting");
            }
        }

        /* Start QTEE read-only listeners (8192 RPMB, 10 FS, 28672 GPFS) + IPFM warm-up BEFORE MPSS boot */
        if (!qtee_svc.Started) {
            const WCHAR *pfm_dir = (ro == pkg_ro && pkg_pfm[0]) ? pkg_pfm : L"C:\\ProgramData\\Dada\\Modem\\ro\\pfm\\licenses";
            (void)DadaQteeSvcStart(&qtee_svc, pfm_dir, gStopEvent, log_line);
        }

        int ipa_started = 0;
        dm_u32 ipa_mem_off = 0;
        dm_u8 ipa_skip_uc_load = 0u;
        if (!effective_no_boot) {
            /* Match Linux ipa_probe -> remoteproc_mpss order: bring up IPA/SMMU/SMEM497/GSI BEFORE booting MPSS. */
            DADA_MODEM_IPA_STATUS ipa_st;
            DWORD iret = 0;
            memset(&ipa_st, 0, sizeof(ipa_st));
            if (DeviceIoControl(gDev, DADA_MODEM_IPA_START_IOCTL, NULL, 0, &ipa_st, sizeof(ipa_st), &iret, NULL)) {
                ipa_started = ipa_st.Started ? 1 : 0;
                ipa_mem_off = ipa_st.MemOffset;
                /* If IPA uC (HWP) is already booted (e.g. from Android before AuxiliaryOS kexec),
                 * tell MPSS is_ssr_bootup=1 (TLV 0x18) and mark UcReady=1 so MPSS skips cold-booting HWP. */
                ipa_skip_uc_load = (ipa_st.UcVerWord != 0u || ipa_st.UcRespWord != 0u) ? 1u : 0u;
                if (ipa_skip_uc_load) {
                    ipaqmi.UcReady = 1;
                }
                LOG_BUF lb = { { 0 }, 0 };
                lb_str(&lb, "IPA_START started="); lb_u32(&lb, ipa_st.Started);
                lb_str(&lb, " step="); lb_u32(&lb, ipa_st.Step);
                lb_str(&lb, " smmu="); lb_u32(&lb, ipa_st.SmmuReady);
                lb_str(&lb, " s2cr="); lb_u32(&lb, ipa_st.SmmuS2cr);
                lb_str(&lb, " gsi="); lb_u32(&lb, ipa_st.GsiStatus);
                lb_str(&lb, " ucVer="); lb_u32(&lb, ipa_st.UcVerWord);
                lb_str(&lb, " skipUc="); lb_u32(&lb, ipa_skip_uc_load);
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
                ipa_skip_uc_load = (ipa_st.UcVerWord != 0u || ipa_st.UcRespWord != 0u) ? 1u : 0u;
                if (ipa_skip_uc_load) {
                    ipaqmi.UcReady = 1;
                }
                if (ipa_st.DataEnabled) {
                    ipaqmi.InitDriverSent = 1;
                    ipaqmi.InitCompleteSent = 1;
                }
            }
        }

        /* Start IMS DCM relay (0x0302/0x0101) & native Windows 11 MBBCx/MBIMEx 2.0 + SMS bridge */
        (void)DadaImsDcmSvcStart(&ims_dcm, gStopEvent, log_line);
        (void)DadaMbimBridgeStart(&mbim_bridge, gDev, gStopEvent, log_line);
        DadaMbimBridgeSetImsDcm(&mbim_bridge, &ims_dcm);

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
                                maybe_send_ipa_init_driver(gDev, &ipaqmi, ipa_mem_off, ipa_skip_uc_load,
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
            if (pkt.Type == DADA_QRTR_TYPE_NEW_SERVER && pkt.Size >= 20u) {
                dm_u32 svc = (dm_u32)pkt.Payload[4] | ((dm_u32)pkt.Payload[5] << 8) |
                             ((dm_u32)pkt.Payload[6] << 16) | ((dm_u32)pkt.Payload[7] << 24);
                dm_u32 node = (dm_u32)pkt.Payload[12] | ((dm_u32)pkt.Payload[13] << 8) |
                              ((dm_u32)pkt.Payload[14] << 16) | ((dm_u32)pkt.Payload[15] << 24);
                dm_u32 port = (dm_u32)pkt.Payload[16] | ((dm_u32)pkt.Payload[17] << 8) |
                              ((dm_u32)pkt.Payload[18] << 16) | ((dm_u32)pkt.Payload[19] << 24);
                if (svc == DADA_QMI_SVC_IPA && ipa_started && !ipaqmi.InitDriverSent && node != DADA_QRTR_LOCAL_NODE) {
                    maybe_send_ipa_init_driver(gDev, &ipaqmi, ipa_mem_off, ipa_skip_uc_load, node, port);
                } else if (svc == DADA_QRTR_SVC_QWESC && node != DADA_QRTR_LOCAL_NODE) {
                    dm_u32 obj102 = 0;
                    dm_i32 res102 = -1;
                    int ok102 = DadaQteeSvcOpenUid(&qtee_svc, DADA_QTEE_UID_QWESC_SVC102, &obj102, &res102);
                    LOG_BUF qlb = { { 0 }, 0 };
                    lb_str(&qlb, "QWESC_NEW_SERVER node="); lb_u32(&qlb, node);
                    lb_str(&qlb, " port="); lb_u32(&qlb, port);
                    lb_str(&qlb, " svc102_ok="); lb_u32(&qlb, (dm_u32)ok102);
                    lb_str(&qlb, " obj102="); lb_u32(&qlb, obj102);
                    lb_str(&qlb, " res102="); lb_u32(&qlb, (dm_u32)res102);
                    log_line(qlb.Buf);
                    if (ok102 && obj102) DadaQteeSvcReleaseObj(&qtee_svc, obj102);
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
            } else if (pkt.DstPort == DADA_MODEM_PORT_MINK) {
                rlen = handle_mink_5013(&qtee_svc, &mink_bridge, pkt.SrcNode, pkt.SrcPort,
                                        pkt.Payload, pkt.Size, resp_qmi, sizeof(resp_qmi));
            } else if (pkt.DstPort == DADA_MODEM_PORT_QTEELS) {
                handle_qteels_1059(gDev, &qtee_svc, pkt.SrcNode, pkt.SrcPort, pkt.Payload, pkt.Size);
            } else if (pkt.DstPort == DADA_MODEM_PORT_IMSDCM) {
                DadaImsDcmSvcDeliverDcm(&ims_dcm, pkt.SrcNode, pkt.SrcPort, pkt.Payload, pkt.Size);
            } else if (pkt.DstPort == DADA_MODEM_PORT_IMS_WDS) {
                DadaImsDcmSvcDeliverWds(&ims_dcm, pkt.SrcNode, pkt.SrcPort, pkt.Payload, pkt.Size);
            } else if (pkt.DstPort == DADA_MODEM_PORT_MBIM_CLI) {
                DadaMbimBridgeDeliverQrtr(&mbim_bridge, pkt.SrcNode, pkt.SrcPort, pkt.Payload, pkt.Size);
            } else if (pkt.DstPort == DADA_MODEM_PORT_WMS_CLI) {
                DadaMbimBridgeDeliverWms(&mbim_bridge, pkt.SrcNode, pkt.SrcPort, pkt.Payload, pkt.Size);
            } else if (pkt.DstPort == DADA_MODEM_PORT_VOICE_CLI) {
                DadaMbimBridgeDeliverVoice(&mbim_bridge, pkt.SrcNode, pkt.SrcPort, pkt.Payload, pkt.Size);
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
        DadaMbimBridgeStop(&mbim_bridge);
        DadaImsDcmSvcStop(&ims_dcm);
        DadaQteeSvcStop(&qtee_svc);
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
    int console = 0, no_boot = 0, probe_voice = 0, probe_be = 0, probe_host_rx = 0, probe_host_tx = 0;
    if (cmd) {
        for (size_t i = 0; cmd[i]; i++) {
            if (cmd[i] == L'-' && cmd[i + 1] == L'-') {
                if (cmd[i + 2] == L'c') console = 1;
                if (cmd[i + 2] == L'n') no_boot = 1;
                if (cmd[i + 2] == L'p') probe_voice = 1;
                if (cmd[i + 2] == L'b') probe_be = 1;
                if (cmd[i + 2] == L'h') probe_host_rx = 1;
                if (cmd[i + 2] == L'd') probe_host_tx = 1;
            }
        }
    }
    if (probe_voice) {
        int ok = DadaVoiceAudioRunProbe(probe_be, probe_host_rx, probe_host_tx, log_line);
        ExitProcess(ok ? 0u : 1u);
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

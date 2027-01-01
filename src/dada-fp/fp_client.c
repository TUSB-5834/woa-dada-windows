/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Shared user-mode QFS4008 / fingerpr_da / KeyMint 3.0 / Gatekeeper client
 * library for dada_fp WinBio Adapter DLLs.
 */
#include "fp_client.h"
#include <stdarg.h>
#include <string.h>
#include "../platform/fw_dir_um.h"

static void fmt_append_ch(char *dst, size_t cap, size_t *pos, char c) {
    if (*pos + 1u < cap) dst[(*pos)++] = c;
}

static void fmt_append_str(char *dst, size_t cap, size_t *pos, const char *s) {
    if (!s) s = "(null)";
    while (*s && *pos + 1u < cap) dst[(*pos)++] = *s++;
}

static void fmt_append_u64(char *dst, size_t cap, size_t *pos, uint64_t v, unsigned base, int width) {
    static const char kHex[] = "0123456789abcdef";
    char tmp[32];
    int n = 0;
    if (v == 0ULL) {
        tmp[n++] = '0';
    } else {
        while (v != 0ULL && n < 30) {
            tmp[n++] = kHex[v % base];
            v /= base;
        }
    }
    while (n < width && n < 30) tmp[n++] = '0';
    while (n > 0) fmt_append_ch(dst, cap, pos, tmp[--n]);
}

static size_t fp_vfmt(char *dst, size_t cap, const char *fmt, va_list ap) {
    size_t pos = 0u;
    if (!dst || cap == 0u) return 0u;
    for (; fmt && *fmt && pos + 1u < cap; fmt++) {
        if (*fmt != '%') {
            dst[pos++] = *fmt;
            continue;
        }
        fmt++;
        int width = 0;
        if (*fmt == '0') fmt++;
        while (*fmt >= '0' && *fmt <= '9') {
            width = width * 10 + (*fmt - '0');
            fmt++;
        }
        int is_long = 0;
        if (*fmt == 'l') {
            is_long = 1; fmt++;
            if (*fmt == 'l') { is_long = 2; fmt++; }
        } else if (*fmt == 'z') {
            is_long = 2; fmt++;
        }
        if (*fmt == 's') {
            fmt_append_str(dst, cap, &pos, va_arg(ap, const char *));
        } else if (*fmt == 'd') {
            int64_t v = (is_long == 2) ? va_arg(ap, int64_t) : (int64_t)va_arg(ap, int);
            if (v < 0) {
                fmt_append_ch(dst, cap, &pos, '-');
                fmt_append_u64(dst, cap, &pos, (uint64_t)(-(v + 1)) + 1ULL, 10u, width);
            } else {
                fmt_append_u64(dst, cap, &pos, (uint64_t)v, 10u, width);
            }
        } else if (*fmt == 'u') {
            uint64_t v = (is_long == 2) ? va_arg(ap, uint64_t) : (uint64_t)va_arg(ap, unsigned int);
            fmt_append_u64(dst, cap, &pos, v, 10u, width);
        } else if (*fmt == 'x' || *fmt == 'X') {
            uint64_t v = (is_long == 2) ? va_arg(ap, uint64_t) : (uint64_t)va_arg(ap, unsigned int);
            fmt_append_u64(dst, cap, &pos, v, 16u, width);
        } else if (*fmt == '%') {
            fmt_append_ch(dst, cap, &pos, '%');
        } else if (*fmt) {
            fmt_append_ch(dst, cap, &pos, *fmt);
        } else {
            break;
        }
    }
    dst[pos] = '\0';
    return pos;
}

static const WCHAR kDiagPath[] = L"\\\\.\\DadaFpDiag";
static const WCHAR kTaMdtPath[] = L"C:\\ProgramData\\Dada\\Fp\\firmware\\fingerpr_da.mdt";
static const WCHAR kLegacyTaMdtPath[] = L"C:\\Dada\\fp\\firmware\\fingerpr_da.mdt";
static const WCHAR kGkHandlePath[] = L"C:\\ProgramData\\Dada\\Fp\\gk_handle.bin";
static const WCHAR kLegacyGkHandlePath[] = L"C:\\Dada\\fp\\storage\\gk_handle.bin";
static const WCHAR kLogDir1[] = L"C:\\ProgramData\\Dada";
static const WCHAR kLogDir2[] = L"C:\\ProgramData\\Dada\\Fp";
static const WCHAR kLogPath[] = L"C:\\ProgramData\\Dada\\Fp\\adapter-log.txt";
static const uint8_t kWinGkPassword[] = "dada-winhello-gk-v1";

static volatile LONG gBootstrapLock = 0;
static volatile LONG gOpenFwDone = 0;
static volatile LONG gAuthInited = 0;
static uint64_t gLastHatUserId = 1ULL;

static void acquire_spin(volatile LONG *lk) {
    while (InterlockedCompareExchange(lk, 1, 0) != 0) {
        Sleep(5);
    }
}

static void release_spin(volatile LONG *lk) {
    InterlockedExchange(lk, 0);
}

void FpClientLog(const char *tag, const char *fmt, ...) {
    CreateDirectoryW(kLogDir1, NULL);
    CreateDirectoryW(kLogDir2, NULL);
    HANDLE hf = CreateFileW(kLogPath, FILE_APPEND_DATA,
                            FILE_SHARE_READ | FILE_SHARE_WRITE,
                            NULL, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
    if (hf == INVALID_HANDLE_VALUE) return;

    char body[384];
    va_list ap;
    va_start(ap, fmt);
    (void)fp_vfmt(body, sizeof(body), fmt, ap);
    va_end(ap);

    char line[512];
    size_t pos = 0u;
    fmt_append_ch(line, sizeof(line), &pos, '[');
    fmt_append_u64(line, sizeof(line), &pos, GetTickCount64(), 10u, 0);
    fmt_append_str(line, sizeof(line), &pos, "] [");
    fmt_append_str(line, sizeof(line), &pos, tag ? tag : "fp");
    fmt_append_str(line, sizeof(line), &pos, "] ");
    fmt_append_str(line, sizeof(line), &pos, body);
    fmt_append_str(line, sizeof(line), &pos, "\r\n");
    DWORD wr = 0;
    WriteFile(hf, line, (DWORD)pos, &wr, NULL);
    CloseHandle(hf);
}

/* FIPS 180-4 SHA-256 */
static uint32_t rotr32(uint32_t x, uint32_t n) {
    return (x >> n) | (x << (32u - n));
}

void FpSha256(const uint8_t *data, size_t len, uint8_t out[32]) {
    static const uint32_t K[64] = {
        0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
        0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
        0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
        0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
        0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
        0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
        0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
        0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u
    };
    uint32_t H[8] = {
        0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
        0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u
    };
    uint8_t blk[64];
    size_t pos = 0u;
    int done_pad = 0;
    uint64_t bit_len = (uint64_t)len * 8ULL;

    while (!done_pad) {
        size_t rem = (pos < len) ? (len - pos) : 0u;
        if (rem >= 64u) {
            memcpy(blk, data + pos, 64u);
            pos += 64u;
        } else {
            memset(blk, 0, sizeof(blk));
            if (rem > 0u) memcpy(blk, data + pos, rem);
            pos = len;
            if (rem < 56u) {
                blk[rem] = 0x80u;
                for (int i = 0; i < 8; i++) {
                    blk[56 + i] = (uint8_t)(bit_len >> (56 - i * 8));
                }
                done_pad = 1;
            } else {
                blk[rem] = 0x80u;
                /* process this block, then one final zero+len block */
                uint32_t w[64];
                for (int i = 0; i < 16; i++) {
                    w[i] = ((uint32_t)blk[i * 4] << 24) | ((uint32_t)blk[i * 4 + 1] << 16) |
                           ((uint32_t)blk[i * 4 + 2] << 8) | (uint32_t)blk[i * 4 + 3];
                }
                for (int i = 16; i < 64; i++) {
                    uint32_t s0 = rotr32(w[i - 15], 7u) ^ rotr32(w[i - 15], 18u) ^ (w[i - 15] >> 3);
                    uint32_t s1 = rotr32(w[i - 2], 17u) ^ rotr32(w[i - 2], 19u) ^ (w[i - 2] >> 10);
                    w[i] = w[i - 16] + s0 + w[i - 7] + s1;
                }
                uint32_t a = H[0], b = H[1], c = H[2], d = H[3], e = H[4], f = H[5], g = H[6], h = H[7];
                for (int i = 0; i < 64; i++) {
                    uint32_t S1 = rotr32(e, 6u) ^ rotr32(e, 11u) ^ rotr32(e, 25u);
                    uint32_t ch = (e & f) ^ ((~e) & g);
                    uint32_t t1 = h + S1 + ch + K[i] + w[i];
                    uint32_t S0 = rotr32(a, 2u) ^ rotr32(a, 13u) ^ rotr32(a, 22u);
                    uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
                    uint32_t t2 = S0 + maj;
                    h = g; g = f; f = e; e = d + t1;
                    d = c; c = b; b = a; a = t1 + t2;
                }
                H[0] += a; H[1] += b; H[2] += c; H[3] += d;
                H[4] += e; H[5] += f; H[6] += g; H[7] += h;
                memset(blk, 0, sizeof(blk));
                for (int i = 0; i < 8; i++) {
                    blk[56 + i] = (uint8_t)(bit_len >> (56 - i * 8));
                }
                done_pad = 1;
            }
        }
        uint32_t w[64];
        for (int i = 0; i < 16; i++) {
            w[i] = ((uint32_t)blk[i * 4] << 24) | ((uint32_t)blk[i * 4 + 1] << 16) |
                   ((uint32_t)blk[i * 4 + 2] << 8) | (uint32_t)blk[i * 4 + 3];
        }
        for (int i = 16; i < 64; i++) {
            uint32_t s0 = rotr32(w[i - 15], 7u) ^ rotr32(w[i - 15], 18u) ^ (w[i - 15] >> 3);
            uint32_t s1 = rotr32(w[i - 2], 17u) ^ rotr32(w[i - 2], 19u) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a = H[0], b = H[1], c = H[2], d = H[3], e = H[4], f = H[5], g = H[6], h = H[7];
        for (int i = 0; i < 64; i++) {
            uint32_t S1 = rotr32(e, 6u) ^ rotr32(e, 11u) ^ rotr32(e, 25u);
            uint32_t ch = (e & f) ^ ((~e) & g);
            uint32_t t1 = h + S1 + ch + K[i] + w[i];
            uint32_t S0 = rotr32(a, 2u) ^ rotr32(a, 13u) ^ rotr32(a, 22u);
            uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            uint32_t t2 = S0 + maj;
            h = g; g = f; f = e; e = d + t1;
            d = c; c = b; b = a; a = t1 + t2;
        }
        H[0] += a; H[1] += b; H[2] += c; H[3] += d;
        H[4] += e; H[5] += f; H[6] += g; H[7] += h;
    }

    for (int i = 0; i < 8; i++) {
        out[i * 4 + 0] = (uint8_t)(H[i] >> 24);
        out[i * 4 + 1] = (uint8_t)(H[i] >> 16);
        out[i * 4 + 2] = (uint8_t)(H[i] >> 8);
        out[i * 4 + 3] = (uint8_t)(H[i]);
    }
}

uint64_t FpNowUnixMs(void) {
    FILETIME ft;
    GetSystemTimeAsFileTime(&ft);
    uint64_t t = ((uint64_t)ft.dwHighDateTime << 32) | (uint64_t)ft.dwLowDateTime;
    const uint64_t EPOCH_DIFF = 116444736000000000ULL;
    return (t > EPOCH_DIFF) ? ((t - EPOCH_DIFF) / 10000ULL) : 0ULL;
}

static HANDLE open_diag(void) {
    return CreateFileW(kDiagPath, GENERIC_READ | GENERIC_WRITE,
                       FILE_SHARE_READ | FILE_SHARE_WRITE,
                       NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
}

static uint8_t *read_file_all(const WCHAR *path, size_t *len_out) {
    if (len_out) *len_out = 0u;
    HANDLE hf = CreateFileW(path, GENERIC_READ, FILE_SHARE_READ, NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    if (hf == INVALID_HANDLE_VALUE) return NULL;
    LARGE_INTEGER sz;
    if (!GetFileSizeEx(hf, &sz) || sz.QuadPart <= 0 || sz.QuadPart > (LONGLONG)DADA_FP_MAX_TA_ELF_SIZE) {
        CloseHandle(hf);
        return NULL;
    }
    size_t len = (size_t)sz.QuadPart;
    uint8_t *buf = (uint8_t *)HeapAlloc(GetProcessHeap(), 0, len);
    if (!buf) { CloseHandle(hf); return NULL; }
    DWORD got = 0;
    BOOL ok = ReadFile(hf, buf, (DWORD)len, &got, NULL);
    CloseHandle(hf);
    if (!ok || got != (DWORD)len) {
        HeapFree(GetProcessHeap(), 0, buf);
        return NULL;
    }
    if (len_out) *len_out = len;
    return buf;
}

static int send_qfp_cmd(const uint8_t *req_data, uint32_t req_len,
                        uint8_t *rsp_data, uint32_t rsp_len,
                        int32_t *nt_out, int32_t *qtee_out) {
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) return 0;
    size_t req_hdr = offsetof(DADA_FP_SEND_CMD_REQ, Data);
    size_t rep_hdr = offsetof(DADA_FP_SEND_CMD_REP, Data);
    DADA_FP_SEND_CMD_REQ *req = (DADA_FP_SEND_CMD_REQ *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, req_hdr + req_len);
    DADA_FP_SEND_CMD_REP *rep = (DADA_FP_SEND_CMD_REP *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, rep_hdr + rsp_len);
    if (!req || !rep) {
        if (req) HeapFree(GetProcessHeap(), 0, req);
        if (rep) HeapFree(GetProcessHeap(), 0, rep);
        CloseHandle(h);
        return 0;
    }
    req->ReqLen = req_len;
    req->RspLen = rsp_len;
    memcpy(req->Data, req_data, req_len);
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_SEND_CMD_IOCTL,
                              req, (DWORD)(req_hdr + req_len),
                              rep, (DWORD)(rep_hdr + rsp_len), &got, NULL);
    CloseHandle(h);
    if (ok) {
        if (nt_out) *nt_out = rep->NtStatus;
        if (qtee_out) *qtee_out = rep->QteeResult;
        if (rsp_data && rsp_len > 0u) memcpy(rsp_data, rep->Data, rsp_len);
    }
    HeapFree(GetProcessHeap(), 0, req);
    HeapFree(GetProcessHeap(), 0, rep);
    return ok ? 1 : 0;
}

static int send_aux_cmd(const uint8_t *req_data, uint32_t req_len,
                        uint8_t *rsp_data, uint32_t rsp_len,
                        int32_t *nt_out, int32_t *qtee_out) {
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) return 0;
    size_t req_hdr = offsetof(DADA_FP_SEND_CMD_REQ, Data);
    size_t rep_hdr = offsetof(DADA_FP_SEND_CMD_REP, Data);
    DADA_FP_SEND_CMD_REQ *req = (DADA_FP_SEND_CMD_REQ *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, req_hdr + req_len);
    DADA_FP_SEND_CMD_REP *rep = (DADA_FP_SEND_CMD_REP *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, rep_hdr + rsp_len);
    if (!req || !rep) {
        if (req) HeapFree(GetProcessHeap(), 0, req);
        if (rep) HeapFree(GetProcessHeap(), 0, rep);
        CloseHandle(h);
        return 0;
    }
    req->ReqLen = req_len;
    req->RspLen = rsp_len;
    memcpy(req->Data, req_data, req_len);
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_AUX_SEND_CMD_IOCTL,
                              req, (DWORD)(req_hdr + req_len),
                              rep, (DWORD)(rep_hdr + rsp_len), &got, NULL);
    CloseHandle(h);
    if (ok) {
        if (nt_out) *nt_out = rep->NtStatus;
        if (qtee_out) *qtee_out = rep->QteeResult;
        if (rsp_data && rsp_len > 0u) memcpy(rsp_data, rep->Data, rsp_len);
    }
    HeapFree(GetProcessHeap(), 0, req);
    HeapFree(GetProcessHeap(), 0, rep);
    return ok ? 1 : 0;
}

static int send_km_cmd(const uint8_t *req_data, uint32_t req_len,
                       uint8_t *rsp_data, uint32_t rsp_cap,
                       uint32_t *actual_out, int32_t *nt_out, int32_t *qtee_out) {
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) return 0;
    size_t req_hdr = offsetof(DADA_FP_SEND_CMD_REQ, Data);
    size_t rep_hdr = offsetof(DADA_FP_SEND_CMD_REP, Data);
    DADA_FP_SEND_CMD_REQ *req = (DADA_FP_SEND_CMD_REQ *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, req_hdr + req_len);
    DADA_FP_SEND_CMD_REP *rep = (DADA_FP_SEND_CMD_REP *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, rep_hdr + rsp_cap);
    if (!req || !rep) {
        if (req) HeapFree(GetProcessHeap(), 0, req);
        if (rep) HeapFree(GetProcessHeap(), 0, rep);
        CloseHandle(h);
        return 0;
    }
    req->ReqLen = req_len;
    req->RspLen = rsp_cap;
    memcpy(req->Data, req_data, req_len);
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_KM_CMD_IOCTL,
                              req, (DWORD)(req_hdr + req_len),
                              rep, (DWORD)(rep_hdr + rsp_cap), &got, NULL);
    CloseHandle(h);
    if (ok) {
        if (nt_out) *nt_out = rep->NtStatus;
        if (qtee_out) *qtee_out = rep->QteeResult;
        if (actual_out) *actual_out = rep->RspLen;
        if (rsp_data && rsp_cap > 0u) {
            uint32_t copy_n = (rep->RspLen < rsp_cap) ? rep->RspLen : rsp_cap;
            memcpy(rsp_data, rep->Data, copy_n);
        }
    }
    HeapFree(GetProcessHeap(), 0, req);
    HeapFree(GetProcessHeap(), 0, rep);
    return ok ? 1 : 0;
}

int FpClientSnapshot(DADA_FP_SNAPSHOT *snap) {
    if (!snap) return 0;
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) return 0;
    memset(snap, 0, sizeof(*snap));
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_SNAPSHOT_IOCTL, NULL, 0, snap, sizeof(*snap), &got, NULL);
    CloseHandle(h);
    return ok ? 1 : 0;
}

int FpClientSetIntr2(int high) {
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) return 0;
    DADA_FP_POWER_REQ req;
    DADA_FP_POWER_REP rep;
    memset(&req, 0, sizeof(req));
    memset(&rep, 0, sizeof(rep));
    req.Intr2Mode = high ? 2u : 1u;
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_POWER_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &got, NULL);
    CloseHandle(h);
    return (ok && rep.NtStatus == 0) ? 1 : 0;
}

int FpClientPowerOn(void) {
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) return 0;
    DADA_FP_POWER_REQ req;
    DADA_FP_POWER_REP rep;
    memset(&req, 0, sizeof(req));
    memset(&rep, 0, sizeof(rep));
    req.Enable = 1u;
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_POWER_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &got, NULL);
    CloseHandle(h);
    return (ok && rep.NtStatus == 0) ? 1 : 0;
}

static int build_service_pkg_ta_mdt_path(const WCHAR *svc_subkey, WCHAR *out, size_t cap) {
    HKEY hkey = NULL;
    if (RegOpenKeyExW(HKEY_LOCAL_MACHINE, svc_subkey, 0u, KEY_READ, &hkey) != ERROR_SUCCESS) {
        return 0;
    }
    WCHAR raw[260];
    DWORD cb = sizeof(raw) - sizeof(WCHAR);
    DWORD type = 0u;
    LONG rc = RegQueryValueExW(hkey, L"ImagePath", NULL, &type, (LPBYTE)raw, &cb);
    RegCloseKey(hkey);
    if (rc != ERROR_SUCCESS || (type != REG_SZ && type != REG_EXPAND_SZ) || cb < sizeof(WCHAR)) {
        return 0;
    }
    size_t n = cb / sizeof(WCHAR);
    raw[n] = L'\0';
    while (n > 0u && raw[n - 1u] == L'\0') n--;

    /* Strip optional surrounding quotes */
    const WCHAR *src = raw;
    if (n > 0u && src[0] == L'"') {
        src++;
        n--;
        for (size_t i = 0u; i < n; i++) {
            if (src[i] == L'"') { n = i; break; }
        }
    }

    WCHAR norm[260];
    size_t pos = 0u;
    static const WCHAR kSysRoot[] = L"\\SystemRoot\\";
    static const WCHAR kSys32[] = L"System32\\";
    static const WCHAR kWinPrefix[] = L"C:\\Windows\\";
    int starts_sysroot = 1;
    for (size_t i = 0u; kSysRoot[i]; i++) {
        WCHAR a = (i < n) ? src[i] : 0;
        WCHAR b = kSysRoot[i];
        if (a >= L'A' && a <= L'Z') a = (WCHAR)(a - L'A' + L'a');
        if (b >= L'A' && b <= L'Z') b = (WCHAR)(b - L'A' + L'a');
        if (a != b) { starts_sysroot = 0; break; }
    }
    int starts_sys32 = 1;
    for (size_t i = 0u; kSys32[i]; i++) {
        WCHAR a = (i < n) ? src[i] : 0;
        WCHAR b = kSys32[i];
        if (a >= L'A' && a <= L'Z') a = (WCHAR)(a - L'A' + L'a');
        if (b >= L'A' && b <= L'Z') b = (WCHAR)(b - L'A' + L'a');
        if (a != b) { starts_sys32 = 0; break; }
    }
    if (starts_sysroot) {
        size_t pfx_len = 11u; /* "C:\Windows\" */
        size_t skip = 12u;    /* "\SystemRoot\" */
        if (pfx_len + (n - skip) >= 256u) return 0;
        memcpy(norm, kWinPrefix, pfx_len * sizeof(WCHAR));
        memcpy(norm + pfx_len, src + skip, (n - skip) * sizeof(WCHAR));
        pos = pfx_len + (n - skip);
    } else if (starts_sys32) {
        size_t pfx_len = 11u;
        if (pfx_len + n >= 256u) return 0;
        memcpy(norm, kWinPrefix, pfx_len * sizeof(WCHAR));
        memcpy(norm + pfx_len, src, n * sizeof(WCHAR));
        pos = pfx_len + n;
    } else {
        if (n >= 256u) return 0;
        memcpy(norm, src, n * sizeof(WCHAR));
        pos = n;
    }
    norm[pos] = L'\0';

    while (pos > 0u && norm[pos - 1u] != L'\\' && norm[pos - 1u] != L'/') pos--;
    if (pos == 0u) return 0;
    const WCHAR *suffix = L"firmware\\fingerpr_da.mdt";
    size_t slen = 0u;
    while (suffix[slen]) slen++;
    if (pos + slen + 1u > cap) return 0;
    memcpy(out, norm, pos * sizeof(WCHAR));
    memcpy(out + pos, suffix, (slen + 1u) * sizeof(WCHAR));
    return 1;
}

static int build_pkg_ta_mdt_path(WCHAR *out, size_t cap) {
    HMODULE self = NULL;
    if (!GetModuleHandleExW(
            GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
            (LPCWSTR)(uintptr_t)&build_pkg_ta_mdt_path, &self)) {
        return 0;
    }
    WCHAR mod[260];
    DWORD n = GetModuleFileNameW(self, mod, 255u);
    if (n == 0u || n >= 255u) return 0;
    while (n > 0u && mod[n - 1u] != L'\\' && mod[n - 1u] != L'/') n--;
    if (n == 0u) return 0;
    const WCHAR *suffix = L"firmware\\fingerpr_da.mdt";
    size_t slen = 0u;
    while (suffix[slen]) slen++;
    if ((size_t)n + slen + 1u > cap) return 0;
    memcpy(out, mod, (size_t)n * sizeof(WCHAR));
    memcpy(out + n, suffix, (slen + 1u) * sizeof(WCHAR));
    return 1;
}

static int load_fingerpr_da_ta(void) {
    size_t mdt_len = 0;
    WCHAR pkg_mdt_path[260];
    const WCHAR *used_mdt_path = kTaMdtPath;
    uint8_t *mdt = NULL;
    /* Search order: external -> legacy -> DadaFirmware (%13%\fp\firmware\) -> own %13%\firmware\. */
    mdt = read_file_all(kTaMdtPath, &mdt_len);
    if (!mdt) {
        used_mdt_path = kLegacyTaMdtPath;
        mdt = read_file_all(kLegacyTaMdtPath, &mdt_len);
    }
    if (!mdt && DadaFwUmBuildPath(L"fp\\firmware\\fingerpr_da.mdt", pkg_mdt_path, 260u)) {
        mdt = read_file_all(pkg_mdt_path, &mdt_len);
        if (mdt) used_mdt_path = pkg_mdt_path;
    }
    if (!mdt && build_service_pkg_ta_mdt_path(L"SYSTEM\\CurrentControlSet\\Services\\DadaFpOverlay", pkg_mdt_path, 260u)) {
        mdt = read_file_all(pkg_mdt_path, &mdt_len);
        if (mdt) used_mdt_path = pkg_mdt_path;
    }
    if (!mdt && build_service_pkg_ta_mdt_path(L"SYSTEM\\CurrentControlSet\\Services\\dada_fp", pkg_mdt_path, 260u)) {
        mdt = read_file_all(pkg_mdt_path, &mdt_len);
        if (mdt) used_mdt_path = pkg_mdt_path;
    }
    if (!mdt && build_pkg_ta_mdt_path(pkg_mdt_path, 260u)) {
        mdt = read_file_all(pkg_mdt_path, &mdt_len);
        if (mdt) used_mdt_path = pkg_mdt_path;
    }
    if (!mdt) {
        FpClientLog("client", "load_ta: failed to read fingerpr_da.mdt");
        return 0;
    }

    WCHAR base[260];
    size_t base_len = 0;
    while (used_mdt_path[base_len] && base_len < 250u) {
        base[base_len] = used_mdt_path[base_len];
        base_len++;
    }
    base[base_len] = L'\0';
    if (base_len > 4u && base[base_len - 4u] == L'.') {
        base_len -= 4u;
        base[base_len] = L'\0';
    }

    FP_ELF_SEGMENT segs[32];
    uint8_t *seg_ptrs[32];
    size_t seg_count = 0u;
    memset(segs, 0, sizeof(segs));
    memset(seg_ptrs, 0, sizeof(seg_ptrs));

    for (uint32_t i = 0u; i < 32u; i++) {
        WCHAR spath[272];
        memcpy(spath, base, base_len * sizeof(WCHAR));
        spath[base_len + 0u] = L'.';
        spath[base_len + 1u] = L'b';
        spath[base_len + 2u] = (WCHAR)(L'0' + (i / 10u));
        spath[base_len + 3u] = (WCHAR)(L'0' + (i % 10u));
        spath[base_len + 4u] = L'\0';
        size_t slen = 0u;
        uint8_t *sbuf = read_file_all(spath, &slen);
        if (!sbuf) continue;
        seg_ptrs[i] = sbuf;
        segs[i].data = sbuf;
        segs[i].len = slen;
        seg_count = (size_t)i + 1u;
    }

    size_t elf_size = 0u;
    int rc = FpProtoReassembleSplitElf(mdt, mdt_len, segs, seg_count, NULL, 0u, &elf_size);
    if (rc != FP_PROTO_OK || elf_size == 0u || elf_size > DADA_FP_MAX_TA_ELF_SIZE) {
        FpClientLog("client", "load_ta: reassemble probe failed rc=%d sz=%zu", rc, elf_size);
        HeapFree(GetProcessHeap(), 0, mdt);
        for (size_t i = 0; i < 32u; i++) if (seg_ptrs[i]) HeapFree(GetProcessHeap(), 0, seg_ptrs[i]);
        return 0;
    }

    size_t req_hdr = offsetof(DADA_FP_LOAD_TA_REQ, ElfData);
    DADA_FP_LOAD_TA_REQ *req = (DADA_FP_LOAD_TA_REQ *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, req_hdr + elf_size);
    if (!req) {
        HeapFree(GetProcessHeap(), 0, mdt);
        for (size_t i = 0; i < 32u; i++) if (seg_ptrs[i]) HeapFree(GetProcessHeap(), 0, seg_ptrs[i]);
        return 0;
    }

    rc = FpProtoReassembleSplitElf(mdt, mdt_len, segs, seg_count, req->ElfData, elf_size, &elf_size);
    HeapFree(GetProcessHeap(), 0, mdt);
    for (size_t i = 0; i < 32u; i++) if (seg_ptrs[i]) HeapFree(GetProcessHeap(), 0, seg_ptrs[i]);
    if (rc != FP_PROTO_OK) {
        HeapFree(GetProcessHeap(), 0, req);
        return 0;
    }

    memcpy(req->Name, "fingerpr_da", 12u);
    req->ElfSize = (df_u32)elf_size;

    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) {
        HeapFree(GetProcessHeap(), 0, req);
        return 0;
    }
    DADA_FP_LOAD_TA_REP rep;
    memset(&rep, 0, sizeof(rep));
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_LOAD_TA_IOCTL,
                              req, (DWORD)(req_hdr + elf_size),
                              &rep, sizeof(rep), &got, NULL);
    CloseHandle(h);
    HeapFree(GetProcessHeap(), 0, req);
    FpClientLog("client", "load_ta: ok=%d nt=0x%x qtee=%d appObj=0x%x",
                ok ? 1 : 0, (unsigned)rep.NtStatus, rep.QteeResult, (unsigned)rep.AppObjId);
    return (ok && rep.NtStatus == 0 && rep.QteeResult == 0 && rep.AppObjId != 0u) ? 1 : 0;
}

static int run_open_fw(void) {
    uint32_t stage = 1u;
    int32_t retry = 0;
    for (uint32_t iter = 0; iter < 16u; iter++) {
        uint8_t req[FP_QFP_OPEN_FW_REQ_SIZE];
        uint8_t rsp[FP_QFP_OPEN_FW_RSP_SIZE];
        memset(rsp, 0, sizeof(rsp));
        FpProtoBuildOpenFramework(req, sizeof(req), stage, retry, (uint64_t)(iter + 1u));
        int32_t nt = 0, qtee = 0;
        if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &qtee)) return 0;
        FP_QFP_OPEN_FW_RSP out;
        FpProtoParseOpenFramework(rsp, sizeof(rsp), &out);
        if (nt != 0 || qtee != 0 || out.status != 0) {
            FpClientLog("client", "open_fw[%u] stage=%u failed nt=0x%x qtee=%d st=%d",
                        iter, stage, (unsigned)nt, qtee, out.status);
            return 0;
        }
        if (out.next_stage == 0u || out.next_stage == 5u) {
            FpClientLog("client", "open_fw ready tzVer=%u.%u.%u.%u",
                        out.framework_info[0], out.framework_info[1],
                        out.framework_info[2], out.framework_info[3]);
            return 1;
        }
        if (out.next_stage == stage) {
            if (out.retry_counter <= 0) return 1;
            retry = out.retry_counter;
        } else {
            stage = out.next_stage;
            retry = 0;
        }
    }
    return 0;
}

static int aux_lookup_keymaster(void) {
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) return 0;
    DADA_FP_LOAD_TA_REQ req;
    DADA_FP_LOAD_TA_REP rep;
    memset(&req, 0, sizeof(req));
    memset(&rep, 0, sizeof(rep));
    memcpy(req.Name, "keymaster64", 12u);
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_AUX_LOAD_TA_IOCTL,
                              &req, sizeof(req), &rep, sizeof(rep), &got, NULL);
    CloseHandle(h);
    return (ok && rep.NtStatus == 0 && rep.QteeResult == 0) ? 1 : 0;
}

static int try_km_get_key(uint8_t key_out[512], uint32_t *key_len_out) {
    if (!aux_lookup_keymaster()) return 0;
    uint8_t km_req[8], km_rsp[1024];
    memset(km_req, 0, sizeof(km_req));
    memset(km_rsp, 0, sizeof(km_rsp));
    /* keymaster64 cmd=0x205 (KEYMASTER_GET_AUTH_TOKEN_KEY), ver=2 */
    km_req[0] = 0x05u; km_req[1] = 0x02u;
    km_req[4] = 0x02u;
    int32_t nt = 0, qtee = 0;
    if (!send_aux_cmd(km_req, sizeof(km_req), km_rsp, sizeof(km_rsp), &nt, &qtee)) return 0;
    int32_t km_st = (int32_t)((uint32_t)km_rsp[0] | ((uint32_t)km_rsp[1] << 8) |
                              ((uint32_t)km_rsp[2] << 16) | ((uint32_t)km_rsp[3] << 24));
    uint32_t off = (uint32_t)km_rsp[4] | ((uint32_t)km_rsp[5] << 8) |
                   ((uint32_t)km_rsp[6] << 16) | ((uint32_t)km_rsp[7] << 24);
    uint32_t len = (uint32_t)km_rsp[8] | ((uint32_t)km_rsp[9] << 8) |
                   ((uint32_t)km_rsp[10] << 16) | ((uint32_t)km_rsp[11] << 24);
    if (nt != 0 || qtee != 0 || km_st != 0 || len == 0u || len > 512u || off + len > sizeof(km_rsp)) {
        return 0;
    }
    memcpy(key_out, km_rsp + off, len);
    *key_len_out = len;
    return 1;
}

static int run_auth_init(void) {
    uint8_t key_buf[512];
    uint32_t key_len = 0u;
    /* Try 0x205 first so we don't repeat one-shot computeSharedHmac in the same boot */
    if (!try_km_get_key(key_buf, &key_len)) {
        uint8_t req1[64], rsp1[1024];
        size_t req1_len = 0u;
        uint32_t actual = 0u;
        int32_t nt = 0, qtee = 0, km_st = -1;
        uint8_t seed[32], nonce[32];
        FpKmBuildGetHmacParams(req1, sizeof(req1), &req1_len);
        memset(rsp1, 0, sizeof(rsp1));
        if (send_km_cmd(req1, (uint32_t)req1_len, rsp1, sizeof(rsp1), &actual, &nt, &qtee) &&
            nt == 0 && qtee == 0 &&
            FpKmParseGetHmacParams(rsp1, actual, &km_st, seed, nonce) == FP_PROTO_OK && km_st == 0) {
            uint8_t req2[128], rsp2[1024];
            size_t req2_len = 0u;
            FpKmBuildComputeSharedHmac(req2, sizeof(req2), seed, nonce, &req2_len);
            memset(rsp2, 0, sizeof(rsp2));
            actual = 0u;
            (void)send_km_cmd(req2, (uint32_t)req2_len, rsp2, sizeof(rsp2), &actual, &nt, &qtee);
        }
        if (!try_km_get_key(key_buf, &key_len)) {
            FpClientLog("client", "auth_init: km-get-key failed even after computeSharedHmac");
            return 0;
        }
    }

    uint8_t qreq[FP_QFP_SET_ENCAP_KEY_REQ_SIZE];
    uint8_t qrsp[FP_QFP_SET_ENCAP_KEY_RSP_SIZE];
    memset(qrsp, 0, sizeof(qrsp));
    FpProtoBuildSetEncapsulatedKey(qreq, sizeof(qreq), key_buf, key_len, FpNowUnixMs());
    int32_t nt = 0, qtee = 0;
    if (!send_qfp_cmd(qreq, sizeof(qreq), qrsp, sizeof(qrsp), &nt, &qtee)) return 0;
    FP_QFP_STATUS_RSP out;
    FpProtoParseStatusRsp(qrsp, sizeof(qrsp), &out);
    FpClientLog("client", "auth_init: set-encap-key len=%u nt=0x%x qtee=%d st=%d",
                key_len, (unsigned)nt, qtee, out.status);
    return (nt == 0 && qtee == 0 && out.status == 0) ? 1 : 0;
}

int FpClientSetStoragePath(const char *enrollee_id, const char *path) {
    uint8_t req[FP_QFP_SET_STORAGE_REQ_SIZE];
    uint8_t rsp[FP_QFP_SET_STORAGE_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    FpProtoBuildSetStoragePath(req, sizeof(req),
                               enrollee_id ? enrollee_id : "0",
                               path ? path : "/data/vendor/misc/qti_fp/templates/",
                               FpNowUnixMs());
    int32_t nt = 0, qtee = 0;
    if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &qtee)) return 0;
    FP_QFP_STATUS_RSP out;
    FpProtoParseStatusRsp(rsp, sizeof(rsp), &out);
    FpClientLog("client", "SetStoragePath: nt=0x%x qtee=%d st=%d", (unsigned)nt, qtee, out.status);
    /* -300 means contents.dat doesn't exist yet (first enrollment), path IS still registered! */
    return (nt == 0 && qtee == 0 && (out.status == 0 || out.status == -300)) ? 1 : 0;
}

int FpClientAirCapture(void) {
    uint8_t req[FP_QFP_AIR_CAPTURE_REQ_SIZE];
    uint8_t rsp[FP_QFP_AIR_CAPTURE_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    FpProtoBuildAirImageCapture(req, sizeof(req), 0u, FpNowUnixMs());
    int32_t nt = 0, qtee = 0;
    if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &qtee)) return 0;
    FP_QFP_AIR_CAPTURE_RSP out;
    FpProtoParseAirImageCapture(rsp, sizeof(rsp), &out);
    return (nt == 0 && qtee == 0 && out.status == 0) ? 1 : 0;
}

int FpClientEnsureReady(void) {
    acquire_spin(&gBootstrapLock);

    DADA_FP_SNAPSHOT snap;
    if (!FpClientSnapshot(&snap)) {
        release_spin(&gBootstrapLock);
        return 0;
    }

    if (snap.PowerState == 1u && snap.QteeReady == 1u && snap.AppObjId != 0u &&
        snap.Uid[0] != '\0' &&
        InterlockedCompareExchange(&gOpenFwDone, 0, 0) != 0 &&
        InterlockedCompareExchange(&gAuthInited, 0, 0) != 0) {
        release_spin(&gBootstrapLock);
        return 1;
    }

    FpClientLog("client", "EnsureReady: pwr=%u qtee=%u appObj=0x%x uid=%d fw=%ld auth=%ld -> bootstrapping",
                snap.PowerState, snap.QteeReady, (unsigned)snap.AppObjId,
                snap.Uid[0] ? 1 : 0, (long)gOpenFwDone, (long)gAuthInited);

    /* Ensure \\.\DadaModem QTEE CBO bridge device exists before loading TA on early boot */
    for (int mtry = 0; mtry < 20; mtry++) {
        HANDLE hm = CreateFileW(L"\\\\.\\DadaModem", GENERIC_READ | GENERIC_WRITE,
                                FILE_SHARE_READ | FILE_SHARE_WRITE, NULL,
                                OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
        if (hm != INVALID_HANDLE_VALUE) {
            CloseHandle(hm);
            break;
        }
        Sleep(250);
    }

    if (snap.PowerState != 1u) {
        if (!FpClientPowerOn()) {
            FpClientLog("client", "EnsureReady: PowerOn failed");
            release_spin(&gBootstrapLock);
            return 0;
        }
    }

    if (snap.QteeReady == 0u) {
        HANDLE h = open_diag();
        if (h == INVALID_HANDLE_VALUE) {
            release_spin(&gBootstrapLock);
            return 0;
        }
        DADA_FP_QTEE_INFO info;
        memset(&info, 0, sizeof(info));
        DWORD got = 0;
        BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_QTEE_INIT_IOCTL, NULL, 0, &info, sizeof(info), &got, NULL);
        CloseHandle(h);
        if (!ok || !info.Ready) {
            FpClientLog("client", "EnsureReady: QteeInit failed ok=%d ready=%u", ok ? 1 : 0, info.Ready);
            release_spin(&gBootstrapLock);
            return 0;
        }
    }

    if (snap.AppObjId == 0u) {
        InterlockedExchange(&gOpenFwDone, 0);
        InterlockedExchange(&gAuthInited, 0);
        if (!load_fingerpr_da_ta()) {
            release_spin(&gBootstrapLock);
            return 0;
        }
    }

    if (snap.Uid[0] == '\0' || InterlockedCompareExchange(&gOpenFwDone, 0, 0) == 0) {
        if (!run_open_fw()) {
            release_spin(&gBootstrapLock);
            return 0;
        }
        /* Populate UID in kernel driver so WBDI GET_ATTRIBUTES returns real serial */
        HANDLE h = open_diag();
        if (h != INVALID_HANDLE_VALUE) {
            DADA_FP_READ_UID_REP urep;
            memset(&urep, 0, sizeof(urep));
            DWORD got = 0;
            (void)DeviceIoControl(h, DADA_FP_DIAG_READ_UID_IOCTL, NULL, 0, &urep, sizeof(urep), &got, NULL);
            CloseHandle(h);
        }
        (void)FpClientAirCapture();
        InterlockedExchange(&gOpenFwDone, 1);
        InterlockedExchange(&gAuthInited, 0);
    }

    if (InterlockedCompareExchange(&gAuthInited, 0, 0) == 0) {
        (void)FpClientSetStoragePath("0", "/data/vendor/misc/qti_fp/templates/");
        if (!run_auth_init()) {
            FpClientLog("client", "EnsureReady: auth_init failed");
            release_spin(&gBootstrapLock);
            return 0;
        }
        InterlockedExchange(&gAuthInited, 1);
    }

    FpClientLog("client", "EnsureReady: READY");
    release_spin(&gBootstrapLock);
    return 1;
}

int FpClientPrepareEnrollSession(void) {
    /* Refresh open_fw / air-capture / SetStoragePath / set-encap-key before every
     * enrollment so back-to-back multi-finger enrollments in the same WbioSrvc process
     * never leave fingerpr_da in a stale post-commit state (EnrollBegin -160 / EnrollCommit st=4). */
    InterlockedExchange(&gOpenFwDone, 0);
    InterlockedExchange(&gAuthInited, 0);
    return FpClientEnsureReady();
}

int FpClientAuthVerify(void) {
    /* 1. pre-enroll (336) */
    uint8_t pre_req[FP_QFP_PRE_ENROLL_REQ_SIZE];
    uint8_t pre_rsp[FP_QFP_PRE_ENROLL_RSP_SIZE];
    memset(pre_rsp, 0, sizeof(pre_rsp));
    FpProtoBuildPreEnroll(pre_req, sizeof(pre_req));
    int32_t nt = 0, qtee = 0, st = -1;
    uint32_t ver = 0u;
    uint64_t ch = 0ULL;
    if (!send_qfp_cmd(pre_req, sizeof(pre_req), pre_rsp, sizeof(pre_rsp), &nt, &qtee)) return 0;
    FpProtoParseChallengeRsp(pre_rsp, sizeof(pre_rsp), &st, &ver, &ch);
    if (nt != 0 || qtee != 0 || st != 0) {
        FpClientLog("client", "AuthVerify: pre-enroll failed st=%d", st);
        return 0;
    }

    /* 2. Load saved Windows Gatekeeper handle (or enroll once on Windows-only UID) */
    uint8_t gk_handle[256];
    size_t gk_handle_len = 0u;
    int gk_migrated = 0;
    uint8_t *saved = read_file_all(kGkHandlePath, &gk_handle_len);
    if (!saved) {
        saved = read_file_all(kLegacyGkHandlePath, &gk_handle_len);
        if (saved) gk_migrated = 1;
    }
    if (saved && gk_handle_len > 0u && gk_handle_len <= sizeof(gk_handle)) {
        memcpy(gk_handle, saved, gk_handle_len);
        HeapFree(GetProcessHeap(), 0, saved);
        if (gk_migrated) {
            CreateDirectoryW(kLogDir1, NULL);
            CreateDirectoryW(kLogDir2, NULL);
            HANDLE hf = CreateFileW(kGkHandlePath, GENERIC_WRITE, 0, NULL, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
            if (hf != INVALID_HANDLE_VALUE) {
                DWORD wr = 0;
                WriteFile(hf, gk_handle, (DWORD)gk_handle_len, &wr, NULL);
                CloseHandle(hf);
            }
        }
    } else {
        if (saved) HeapFree(GetProcessHeap(), 0, saved);
        gk_handle_len = 0u;
        uint8_t ge_req[256], ge_rsp[1024];
        size_t ge_req_len = 0u;
        uint32_t actual = 0u;
        int32_t gk_st = -1;
        FpKmBuildGkEnroll(ge_req, sizeof(ge_req), DADA_FP_GK_WIN_UID,
                          kWinGkPassword, sizeof(kWinGkPassword) - 1u, &ge_req_len);
        memset(ge_rsp, 0, sizeof(ge_rsp));
        if (!send_km_cmd(ge_req, (uint32_t)ge_req_len, ge_rsp, sizeof(ge_rsp), &actual, &nt, &qtee) ||
            nt != 0 || qtee != 0 ||
            FpKmParseGkEnroll(ge_rsp, actual, &gk_st, gk_handle, sizeof(gk_handle), &gk_handle_len) != FP_PROTO_OK ||
            gk_st != 0 || gk_handle_len == 0u) {
            FpClientLog("client", "AuthVerify: gk-enroll failed gk_st=%d", gk_st);
            return 0;
        }
        CreateDirectoryW(kLogDir1, NULL);
        CreateDirectoryW(kLogDir2, NULL);
        HANDLE hf = CreateFileW(kGkHandlePath, GENERIC_WRITE, 0, NULL, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
        if (hf != INVALID_HANDLE_VALUE) {
            DWORD wr = 0;
            WriteFile(hf, gk_handle, (DWORD)gk_handle_len, &wr, NULL);
            CloseHandle(hf);
        }
    }

    /* 3. gk-verify (0x21002) -> genuine 80B HardwareAuthToken */
    uint8_t gv_req[512], gv_rsp[1024];
    size_t gv_req_len = 0u;
    uint32_t actual = 0u;
    int32_t gk_st = -1;
    uint8_t hat[80];
    memset(hat, 0, sizeof(hat));
    FpKmBuildGkVerify(gv_req, sizeof(gv_req), DADA_FP_GK_WIN_UID, ch,
                      gk_handle, gk_handle_len,
                      kWinGkPassword, sizeof(kWinGkPassword) - 1u, &gv_req_len);
    memset(gv_rsp, 0, sizeof(gv_rsp));
    if (!send_km_cmd(gv_req, (uint32_t)gv_req_len, gv_rsp, sizeof(gv_rsp), &actual, &nt, &qtee) ||
        nt != 0 || qtee != 0 ||
        FpKmParseGkVerify(gv_rsp, actual, &gk_st, hat) != FP_PROTO_OK || gk_st != 0) {
        FpClientLog("client", "AuthVerify: gk-verify failed gk_st=%d", gk_st);
        return 0;
    }

    /* Save HAT user_id (+0x10) so EnrollCommit passes the exact same user_id as libqc_hal.so */
    uint64_t hat_uid = 0ULL;
    for (int i = 0; i < 8; i++) {
        hat_uid |= ((uint64_t)hat[16 + i]) << (i * 8);
    }
    gLastHatUserId = (hat_uid != 0ULL) ? hat_uid : 1ULL;

    /* 4. verify-enroll (338) */
    uint8_t ve_req[FP_QFP_VERIFY_ENROLL_REQ_SIZE];
    uint8_t ve_rsp[FP_QFP_VERIFY_ENROLL_RSP_SIZE];
    memset(ve_rsp, 0, sizeof(ve_rsp));
    FpProtoBuildVerifyEnroll(ve_req, sizeof(ve_req), hat, FpNowUnixMs());
    if (!send_qfp_cmd(ve_req, sizeof(ve_req), ve_rsp, sizeof(ve_rsp), &nt, &qtee)) return 0;
    FP_QFP_STATUS_RSP vout;
    FpProtoParseStatusRsp(ve_rsp, sizeof(ve_rsp), &vout);
    FpClientLog("client", "AuthVerify: verify-enroll st=%d uid=0x%llx",
                vout.status, (unsigned long long)gLastHatUserId);
    return (nt == 0 && qtee == 0 && vout.status == 0) ? 1 : 0;
}

uint64_t FpClientGetLastHatUserId(void) {
    return gLastHatUserId ? gLastHatUserId : 1ULL;
}

int FpClientPostEnroll(void) {
    uint8_t req[FP_QFP_POST_ENROLL_REQ_SIZE];
    uint8_t rsp[FP_QFP_POST_ENROLL_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    FpProtoBuildPostEnroll(req, sizeof(req));
    int32_t nt = 0, qtee = 0;
    if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &qtee)) return 0;
    FP_QFP_STATUS_RSP out;
    FpProtoParseStatusRsp(rsp, sizeof(rsp), &out);
    FpClientLog("client", "PostEnroll: st=%d", out.status);
    return (nt == 0 && qtee == 0 && out.status == 0) ? 1 : 0;
}

int FpClientEnrollBegin(const char *enrollee_id, char finger_id_out[16]) {
    if (finger_id_out) memset(finger_id_out, 0, 16u);
    uint8_t eid[37];
    memset(eid, 0, sizeof(eid));
    if (enrollee_id) {
        size_t n = strlen(enrollee_id);
        if (n > 36u) n = 36u;
        memcpy(eid, enrollee_id, n);
    } else {
        eid[0] = '0';
    }
    uint8_t req[FP_QFP_ENROLL_BEGIN_REQ_SIZE];
    uint8_t rsp[FP_QFP_ENROLL_BEGIN_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    FpProtoBuildEnrollBegin(req, sizeof(req), 1u, 0u, eid, NULL, FpNowUnixMs());
    int32_t nt = 0, qtee = 0;
    if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &qtee)) return 0;
    FP_QFP_ENROLL_BEGIN_RSP out;
    FpProtoParseEnrollBegin(rsp, sizeof(rsp), &out);
    if (finger_id_out && out.status == 0) {
        memcpy(finger_id_out, out.data + 4u, 15u);
        finger_id_out[15] = '\0';
    }
    FpClientLog("client", "EnrollBegin: st=%d fid=%s", out.status, finger_id_out ? finger_id_out : "");
    return (nt == 0 && qtee == 0 && out.status == 0) ? 1 : 0;
}

int FpClientEnrollCaptureOnce(DADA_FP_SAMPLE_PAYLOAD *out) {
    if (!out) return 0;
    memset(out, 0, sizeof(*out));
    out->Magic = DADA_FP_SAMPLE_MAGIC;
    out->Purpose = DADA_FP_SAMPLE_PURPOSE_ENROLL;

    uint8_t req[FP_QFP_ENROLL_CAPTURE_REQ_SIZE];
    uint8_t rsp[FP_QFP_ENROLL_CAPTURE_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    uint8_t touch[40];
    uint64_t ts_ms = FpNowUnixMs();
    FpProtoBuildTouchInfo(touch, 1u, 1u, 679u, 2488u, ts_ms);
    FpProtoBuildEnrollCapture(req, sizeof(req), 1u, touch, ts_ms);
    int32_t nt = 0, qtee = 0;
    if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &qtee) || nt != 0 || qtee != 0) {
        out->QfpStatus = -1;
        return 0;
    }
    FP_QFP_ENROLL_CAPTURE_RSP er;
    FpProtoParseEnrollCapture(rsp, sizeof(rsp), &er);
    out->QfpStatus = er.status;
    out->ResSt = (int32_t)(int8_t)er.enroll_result[0];
    out->ResInfo = (int32_t)(int8_t)er.enroll_result[1];
    out->Progress = (uint32_t)er.enroll_result[2];
    out->Coverage = (uint32_t)er.enroll_result[3];
    return 1;
}

int FpClientEnrollCommit(uint64_t slot_mask) {
    uint8_t req[FP_QFP_ENROLL_COMMIT_REQ_SIZE];
    uint8_t rsp[FP_QFP_ENROLL_COMMIT_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    FpProtoBuildEnrollCommit(req, sizeof(req), slot_mask, FpNowUnixMs());
    int32_t nt = 0, qtee = 0;
    if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &qtee)) return 0;
    FP_QFP_STATUS_RSP out;
    FpProtoParseStatusRsp(rsp, sizeof(rsp), &out);
    FpClientLog("client", "EnrollCommit: mask=0x%llx st=%d", (unsigned long long)slot_mask, out.status);
    return (nt == 0 && qtee == 0 && out.status == 0) ? 1 : 0;
}

int FpClientEnrollCancel(void) {
    uint8_t req[FP_QFP_ENROLL_CANCEL_REQ_SIZE];
    uint8_t rsp[FP_QFP_ENROLL_CANCEL_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    FpProtoBuildEnrollCancel(req, sizeof(req), FpNowUnixMs());
    int32_t nt = 0, qtee = 0;
    if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &qtee)) return 0;
    FP_QFP_STATUS_RSP out;
    FpProtoParseStatusRsp(rsp, sizeof(rsp), &out);
    FpClientLog("client", "EnrollCancel: st=%d", out.status);
    return (nt == 0 && qtee == 0 && out.status == 0) ? 1 : 0;
}

int FpClientIdentifyOnce(const char *enrollee_id, DADA_FP_SAMPLE_PAYLOAD *out) {
    if (!out) return 0;
    memset(out, 0, sizeof(*out));
    out->Magic = DADA_FP_SAMPLE_MAGIC;
    out->Purpose = DADA_FP_SAMPLE_PURPOSE_IDENTIFY;

    uint8_t eid[37];
    memset(eid, 0, sizeof(eid));
    if (enrollee_id) {
        size_t n = strlen(enrollee_id);
        if (n > 36u) n = 36u;
        memcpy(eid, enrollee_id, n);
    } else {
        eid[0] = '0';
    }

    uint8_t req[FP_QFP_IDENTIFY_REQ_SIZE];
    uint8_t rsp[FP_QFP_IDENTIFY_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    uint8_t touch[40];
    uint64_t ts_ms = FpNowUnixMs();
    FpClientSetIntr2(1);
    Sleep(10);
    FpProtoBuildTouchInfo(touch, 1u, 1u, 679u, 2488u, ts_ms);
    FpProtoBuildIdentifyCapture(req, sizeof(req), 0u, touch, eid, ts_ms);
    int32_t nt = 0, qtee = 0;
    int ok = send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &qtee);
    FpClientSetIntr2(0);
    if (!ok || nt != 0 || qtee != 0) {
        out->QfpStatus = -1;
        return 0;
    }

    FP_QFP_IDENTIFY_RSP id;
    FpProtoParseIdentifyCapture(rsp, sizeof(rsp), &id);
    out->QfpStatus = id.status;
    out->Matched = (int32_t)id.matched;
    memcpy(out->EnrolleeId, id.enrollee_id, 36u);
    out->EnrolleeId[36] = '\0';
    memcpy(out->FingerId, id.finger_id, 15u);
    out->FingerId[15] = '\0';
    return 1;
}

int FpClientDeleteFinger(const char *enrollee_id, const char *finger_id) {
    if (!finger_id || finger_id[0] == '\0') return 0;
    uint8_t req[FP_QFP_DELETE_FINGER_REQ_SIZE];
    uint8_t rsp[FP_QFP_DELETE_FINGER_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    FpProtoBuildDeleteFinger(req, sizeof(req), enrollee_id ? enrollee_id : "0", finger_id, FpNowUnixMs());
    int32_t nt = 0, qtee = 0;
    if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &qtee)) return 0;
    FP_QFP_STATUS_RSP out;
    FpProtoParseStatusRsp(rsp, sizeof(rsp), &out);
    FpClientLog("client", "DeleteFinger: fid=%s st=%d", finger_id, out.status);
    return (nt == 0 && qtee == 0 && out.status == 0) ? 1 : 0;
}

int FpClientSetOverlay(uint32_t mode, uint32_t progress) {
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) return 0;
    DADA_FP_OVERLAY_STATE in_st, out_st;
    memset(&in_st, 0, sizeof(in_st));
    memset(&out_st, 0, sizeof(out_st));
    in_st.Mode = mode;
    in_st.Progress = progress;
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_OVERLAY_IOCTL,
                              &in_st, sizeof(in_st), &out_st, sizeof(out_st), &got, NULL);
    CloseHandle(h);
    return ok ? 1 : 0;
}

int FpClientGetOverlay(DADA_FP_OVERLAY_STATE *out) {
    if (!out) return 0;
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) return 0;
    memset(out, 0, sizeof(*out));
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_OVERLAY_IOCTL,
                              NULL, 0, out, sizeof(*out), &got, NULL);
    CloseHandle(h);
    return (ok && got >= sizeof(*out)) ? 1 : 0;
}

typedef struct {
    uint32_t size, version, active_mask, max_contacts;
    uint16_t x[10], y[10];
} DADA_FP_TOUCH_CONTACTS;

int FpClientTouchInFod(int *in_fod_out) {
    if (!in_fod_out) return 0;
    *in_fod_out = 0;
    HANDLE h = CreateFileW(L"\\\\.\\DadaTouchDiag", GENERIC_READ,
                           FILE_SHARE_READ | FILE_SHARE_WRITE,
                           NULL, OPEN_EXISTING, 0, NULL);
    if (h == INVALID_HANDLE_VALUE) return 0;
    DADA_FP_TOUCH_CONTACTS c;
    memset(&c, 0, sizeof(c));
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, 0x00222004u /* DADA_TOUCH_CONTACTS_IOCTL */,
                              NULL, 0, &c, sizeof(c), &got, NULL);
    CloseHandle(h);
    if (!ok || got < sizeof(c) || c.size != sizeof(c) || c.version != 1u) {
        return 0;
    }
    /* Xiaomi 15 native portrait 1200x2670, QFS4008 center (600, 2036), generous 190px radius */
    for (uint32_t i = 0; i < 10u; i++) {
        if (!(c.active_mask & (1u << i))) continue;
        int32_t px = (int32_t)(((uint32_t)c.x[i] * 1200u) / 32767u);
        int32_t py = (int32_t)(((uint32_t)c.y[i] * 2670u) / 32767u);
        int32_t dx = px - 600;
        int32_t dy = py - 2036;
        if (dx * dx + dy * dy <= 190 * 190) {
            *in_fod_out = 1;
            break;
        }
    }
    return 1;
}

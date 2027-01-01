/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Windows 11 ARM64 user-mode QTEE Listener Runtime (read-only RPMB 8192 via
 * IOCTL_STORAGE_RPMB_COMMAND, memory-only SecureFS 10 & GPFS 28672) and
 * IPFM (uid=119) warm-up / runtime invocation helper.
 */
#include "qtee_svc.h"
#include <winioctl.h>
#include <string.h>
#include "../platform/fw_dir_um.h"

#ifndef IOCTL_STORAGE_RPMB_COMMAND
#define IOCTL_STORAGE_RPMB_COMMAND 0x002D1C98u
#endif

#ifndef IOCTL_STORAGE_QUERY_PROPERTY
#define IOCTL_STORAGE_QUERY_PROPERTY 0x002D1400u
#endif

typedef struct {
    dm_u32 PropertyId;
    dm_u32 QueryType;
    dm_u8 AdditionalParameters[4];
} QSVC_STORAGE_PROPERTY_QUERY;

typedef struct {
    dm_u32 Version;
    dm_u32 Size;
    dm_u32 SizeInBytes;
    dm_u32 MaxReliableWriteSizeInBytes;
    dm_u32 FrameFormat;
} QSVC_STORAGE_RPMB_DESC;

static size_t qs_wlen(const WCHAR *s) {
    size_t n = 0;
    while (s[n]) n++;
    return n;
}

static void qs_log(DADA_QTEE_SVC *svc, const char *s) {
    if (svc && svc->LogFn && s) svc->LogFn(s);
}

static void qs_append_str(char *buf, size_t cap, size_t *pos, const char *s) {
    while (*s && *pos + 1 < cap) buf[(*pos)++] = *s++;
    buf[*pos] = '\0';
}

static void qs_append_u32(char *buf, size_t cap, size_t *pos, dm_u32 v) {
    char tmp[16];
    int n = 0;
    if (v == 0) tmp[n++] = '0';
    else while (v > 0 && n < 16) { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (n > 0 && *pos + 1 < cap) buf[(*pos)++] = tmp[--n];
    buf[*pos] = '\0';
}

static void qs_append_i32(char *buf, size_t cap, size_t *pos, dm_i32 v) {
    if (v < 0) {
        qs_append_str(buf, cap, pos, "-");
        qs_append_u32(buf, cap, pos, (dm_u32)(-(dm_i64)v));
    } else {
        qs_append_u32(buf, cap, pos, (dm_u32)v);
    }
}

static void qs_append_hex32(char *buf, size_t cap, size_t *pos, dm_u32 v) {
    static const char kHex[] = "0123456789abcdef";
    qs_append_str(buf, cap, pos, "0x");
    for (int i = 7; i >= 0; i--) {
        if (*pos + 1 < cap) buf[(*pos)++] = kHex[(v >> (i * 4)) & 0xFu];
    }
    buf[*pos] = '\0';
}

static int qs_shm_read_all(HANDLE dev, dm_u32 slot, dm_u32 off, dm_u8 *dst, dm_u32 len) {
    dm_u32 done = 0;
    while (done < len) {
        dm_u32 chunk = len - done;
        if (chunk > DADA_MODEM_QTEE_MAX_SHM_IO) chunk = DADA_MODEM_QTEE_MAX_SHM_IO;
        DADA_MODEM_QTEE_SHM_READ_REQ req = { slot, off + done, chunk, 0u };
        DWORD got = 0;
        if (!DeviceIoControl(dev, DADA_MODEM_QTEE_SHM_READ_IOCTL,
                             &req, sizeof(req), dst + done, chunk, &got, NULL) || got != chunk) {
            return 0;
        }
        done += chunk;
    }
    return 1;
}

static int qs_shm_write_all(HANDLE dev, dm_u32 slot, dm_u32 off, const dm_u8 *src, dm_u32 len) {
    static dm_u8 wbuf[16u + DADA_MODEM_QTEE_MAX_SHM_IO];
    dm_u32 done = 0;
    while (done < len) {
        dm_u32 chunk = len - done;
        if (chunk > DADA_MODEM_QTEE_MAX_SHM_IO) chunk = DADA_MODEM_QTEE_MAX_SHM_IO;
        DADA_MODEM_QTEE_SHM_WRITE_REQ *req = (DADA_MODEM_QTEE_SHM_WRITE_REQ *)wbuf;
        req->ShmSlot = slot;
        req->Offset = off + done;
        req->Length = chunk;
        req->Reserved = 0u;
        memcpy(req->Data, src + done, chunk);
        DWORD got = 0;
        if (!DeviceIoControl(dev, DADA_MODEM_QTEE_SHM_WRITE_IOCTL,
                             wbuf, 16u + chunk, NULL, 0, &got, NULL)) {
            return 0;
        }
        done += chunk;
    }
    return 1;
}

/* Double-locked read-only Windows 11 storufs IOCTL_STORAGE_RPMB_COMMAND wrapper */
static int win32_rpmb_io(void *ctx, const dm_u8 *req_frame512, dm_u8 *resp_buf, dm_u32 resp_frames) {
    DADA_QTEE_SVC *svc = (DADA_QTEE_SVC *)ctx;
    if (!svc || svc->DiskDev == INVALID_HANDLE_VALUE || !req_frame512 || !resp_buf || resp_frames == 0) {
        return -1;
    }
    /* Second independent hard guard right before Win32 storage IOCTL */
    if (!DadaRpmbFrameIsReadOnly(req_frame512)) {
        svc->RpmbStats.RejectedWrites++;
        return -1;
    }
    dm_u8 in_frame[DADA_RPMB_FRAME_SIZE];
    memcpy(in_frame, req_frame512, DADA_RPMB_FRAME_SIZE);
    DWORD out_len = resp_frames * DADA_RPMB_FRAME_SIZE;
    DWORD got = 0;
    if (!DeviceIoControl(svc->DiskDev, IOCTL_STORAGE_RPMB_COMMAND,
                         in_frame, DADA_RPMB_FRAME_SIZE,
                         resp_buf, out_len, &got, NULL)) {
        char line[128];
        size_t p = 0;
        qs_append_str(line, sizeof(line), &p, "QTEE_RPMB_IOCTL_FAIL frames=");
        qs_append_u32(line, sizeof(line), &p, resp_frames);
        qs_append_str(line, sizeof(line), &p, " err=");
        qs_append_u32(line, sizeof(line), &p, GetLastError());
        qs_log(svc, line);
        return -1;
    }
    if (got < out_len) {
        return -1;
    }
    return 0;
}

/* Gated Win32 storufs IOCTL_STORAGE_RPMB_COMMAND for TZ-signed 0x0003 AUTH_DATA_WRITE only */
static int win32_rpmb_write_io(void *ctx, const dm_u8 *req_frames_buf, dm_u32 req_frames, dm_u8 *resp_frame512) {
    DADA_QTEE_SVC *svc = (DADA_QTEE_SVC *)ctx;
    if (!svc || svc->DiskDev == INVALID_HANDLE_VALUE || !req_frames_buf || !resp_frame512 ||
        req_frames == 0 || req_frames > 16u) {
        return -1;
    }
    for (dm_u32 i = 0; i < req_frames; i++) {
        if (!DadaRpmbFrameIsAuthWrite(req_frames_buf + i * DADA_RPMB_FRAME_SIZE)) {
            svc->RpmbStats.RejectedWrites++;
            return -1;
        }
    }
    dm_u32 in_len = req_frames * DADA_RPMB_FRAME_SIZE;
    dm_u8 in_buf[16u * DADA_RPMB_FRAME_SIZE];
    memcpy(in_buf, req_frames_buf, in_len);
    dm_u16 blk_addr = ((dm_u16)in_buf[504u] << 8) | (dm_u16)in_buf[505u];
    dm_u16 blk_cnt  = ((dm_u16)in_buf[506u] << 8) | (dm_u16)in_buf[507u];
    DWORD got = 0;
    BOOL ok = DeviceIoControl(svc->DiskDev, IOCTL_STORAGE_RPMB_COMMAND,
                              in_buf, in_len,
                              resp_frame512, DADA_RPMB_FRAME_SIZE, &got, NULL);
    dm_u16 res_code = ok && got >= DADA_RPMB_FRAME_SIZE
                      ? (dm_u16)(((dm_u16)resp_frame512[508u] << 8) | (dm_u16)resp_frame512[509u])
                      : 0xFFFFu;
    {
        char line[160];
        size_t p = 0;
        qs_append_str(line, sizeof(line), &p, "QTEE_RPMB_WR frames="); qs_append_u32(line, sizeof(line), &p, req_frames);
        qs_append_str(line, sizeof(line), &p, " addr="); qs_append_u32(line, sizeof(line), &p, blk_addr);
        qs_append_str(line, sizeof(line), &p, " cnt="); qs_append_u32(line, sizeof(line), &p, blk_cnt);
        qs_append_str(line, sizeof(line), &p, " ok="); qs_append_u32(line, sizeof(line), &p, (dm_u32)ok);
        qs_append_str(line, sizeof(line), &p, " got="); qs_append_u32(line, sizeof(line), &p, got);
        qs_append_str(line, sizeof(line), &p, " res="); qs_append_hex32(line, sizeof(line), &p, res_code);
        if (!ok) {
            qs_append_str(line, sizeof(line), &p, " err="); qs_append_u32(line, sizeof(line), &p, GetLastError());
        }
        qs_log(svc, line);
    }
    return (ok && got >= DADA_RPMB_FRAME_SIZE) ? 0 : -1;
}

static int qs_load_pfm_dir(DADA_QTEE_SVC *svc, const WCHAR *pfm_dir) {
    DadaMemfsInit(&svc->MemFs);
    dm_u32 arena_cap = 2u * 1024u * 1024u;
    svc->MemFsArena = (dm_u8 *)VirtualAlloc(NULL, arena_cap, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    if (!svc->MemFsArena) return 0;
    svc->MemFsArenaSize = arena_cap;

    WCHAR pattern[MAX_PATH];
    size_t dlen = qs_wlen(pfm_dir);
    if (dlen + 4 >= MAX_PATH) return 0;
    for (size_t i = 0; i < dlen; i++) pattern[i] = pfm_dir[i];
    pattern[dlen] = L'\\';
    pattern[dlen + 1] = L'*';
    pattern[dlen + 2] = 0;

    WIN32_FIND_DATAW fd;
    HANDLE fh = FindFirstFileW(pattern, &fd);
    if (fh == INVALID_HANDLE_VALUE) return 0;

    dm_u32 used = 0;
    do {
        if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) continue;
        size_t flen = qs_wlen(fd.cFileName);
        if (flen == 0 || flen >= DADA_MEMFS_NAME_MAX || dlen + 1 + flen >= MAX_PATH) continue;

        WCHAR full[MAX_PATH];
        for (size_t i = 0; i < dlen; i++) full[i] = pfm_dir[i];
        full[dlen] = L'\\';
        for (size_t i = 0; i <= flen; i++) full[dlen + 1 + i] = fd.cFileName[i];

        char ascii_name[DADA_MEMFS_NAME_MAX];
        for (size_t i = 0; i <= flen; i++) ascii_name[i] = (char)(fd.cFileName[i] & 0x7Fu);

        dm_u32 fsz = fd.nFileSizeLow;
        if (fd.nFileSizeHigh != 0 || fsz > arena_cap - used) continue;

        HANDLE h = CreateFileW(full, GENERIC_READ, FILE_SHARE_READ, NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
        if (h == INVALID_HANDLE_VALUE) continue;
        dm_u8 *dst = svc->MemFsArena + used;
        DWORD got = 0;
        int ok = (fsz == 0) ? 1 : (ReadFile(h, dst, fsz, &got, NULL) && got == fsz);
        CloseHandle(h);
        if (ok) {
            DadaMemfsAddFile(&svc->MemFs, ascii_name, dst, fsz);
            used += (fsz + 15u) & ~15u;
        }
    } while (FindNextFileW(fh, &fd));
    FindClose(fh);
    return (svc->MemFs.FileCount > 0) ? 1 : 0;
}

static int qs_try_rpmb_path(DADA_QTEE_SVC *svc, const WCHAR *path, const char *label) {
    HANDLE h = CreateFileW(path,
                           GENERIC_READ | GENERIC_WRITE,
                           FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (h == INVALID_HANDLE_VALUE) {
        return 0;
    }
    QSVC_STORAGE_PROPERTY_QUERY q = { 16u /* StorageAdapterRpmbProperty */, 0u, { 0 } };
    QSVC_STORAGE_RPMB_DESC desc;
    memset(&desc, 0, sizeof(desc));
    DWORD got = 0;
    if (!DeviceIoControl(h, IOCTL_STORAGE_QUERY_PROPERTY,
                         &q, sizeof(q), &desc, sizeof(desc), &got, NULL) ||
        desc.SizeInBytes == 0) {
        CloseHandle(h);
        return 0;
    }
    svc->DiskDev = h;
    svc->RpmbInfo.NumSectors = desc.SizeInBytes / DADA_RPMB_FRAME_SIZE;
    svc->RpmbInfo.RelWrCount = desc.MaxReliableWriteSizeInBytes / DADA_RPMB_FRAME_SIZE;
    if (svc->RpmbInfo.RelWrCount == 0) svc->RpmbInfo.RelWrCount = 1u;
    svc->RpmbInfo.DevType = DADA_RPMB_DEV_TYPE_UFS;
    svc->RpmbInfo.AllowAuthWrite = 1u;
    {
        char rline[160];
        size_t rp = 0;
        qs_append_str(rline, sizeof(rline), &rp, "QTEE_RPMB_OPEN dev=");
        qs_append_str(rline, sizeof(rline), &rp, label);
        qs_append_str(rline, sizeof(rline), &rp, " sectors=");
        qs_append_u32(rline, sizeof(rline), &rp, svc->RpmbInfo.NumSectors);
        qs_append_str(rline, sizeof(rline), &rp, " relWr=");
        qs_append_u32(rline, sizeof(rline), &rp, svc->RpmbInfo.RelWrCount);
        qs_log(svc, rline);
    }
    return 1;
}

static int qs_open_rpmb_disk(DADA_QTEE_SVC *svc) {
    static const struct {
        const WCHAR *Path;
        const char *Label;
    } kCandidates[] = {
        { L"\\\\?\\ACPI#QCOM24A5#0#{27447c21-bcc3-4d07-a05b-a3395bb4eee7}", "ACPI#QCOM24A5#0" },
        { L"\\\\?\\ACPI#CLFN0011#0#{27447c21-bcc3-4d07-a05b-a3395bb4eee7}", "ACPI#CLFN0011#0" },
        { L"\\\\?\\ACPI#VEN_CLFN&DEV_0011#0#{27447c21-bcc3-4d07-a05b-a3395bb4eee7}", "ACPI#VEN_CLFN&DEV_0011#0" },
        { L"\\\\.\\Scsi0:", "Scsi0:" },
        { L"\\\\.\\Scsi1:", "Scsi1:" },
        { L"\\\\.\\Scsi2:", "Scsi2:" },
        { L"\\\\.\\Scsi3:", "Scsi3:" },
        { L"\\\\.\\Scsi4:", "Scsi4:" },
        { L"\\\\.\\Scsi5:", "Scsi5:" },
        { L"\\\\.\\Scsi6:", "Scsi6:" },
        { L"\\\\.\\Scsi7:", "Scsi7:" },
    };
    for (size_t i = 0; i < sizeof(kCandidates) / sizeof(kCandidates[0]); ++i) {
        if (qs_try_rpmb_path(svc, kCandidates[i].Path, kCandidates[i].Label)) {
            return 1;
        }
    }
    return 0;
}

/* ==================== Win32 FP-Sandbox SecureFS(10) / GPFS(28672) / Time(11) ==================== */

#define QS_FP_FD_BASE          100
#define QS_FP_MAX_FDS          32
#define QS_FP_DIR_BASE         100
#define QS_FP_MAX_DIRS         8
#define QS_TZ_MAX_NAME         256u
#define QS_TZ_MAX_DATA         20000u
#define QS_TZ_GPFS_MAX_DATA    (500u * 1024u)

typedef struct {
    int Used;
    int Append;
    HANDLE Handle;
} QS_FP_FD;

typedef struct {
    int Used;
    int FirstPending;
    HANDLE FindHandle;
    WIN32_FIND_DATAW FirstData;
} QS_FP_DIR;

static QS_FP_FD gQsFpFds[QS_FP_MAX_FDS];
static QS_FP_DIR gQsFpDirs[QS_FP_MAX_DIRS];
static dm_i32 gQsFpLastErrno = 0;
static int gQsFpLastActive = 0;

static dm_u32 qs_rd32(const dm_u8 *p) {
    return (dm_u32)p[0] | ((dm_u32)p[1] << 8) | ((dm_u32)p[2] << 16) | ((dm_u32)p[3] << 24);
}
static dm_u64 qs_rd64(const dm_u8 *p) {
    return (dm_u64)qs_rd32(p) | ((dm_u64)qs_rd32(p + 4) << 32);
}
static void qs_wr16(dm_u8 *p, dm_u16 v) {
    p[0] = (dm_u8)(v & 0xFFu);
    p[1] = (dm_u8)((v >> 8) & 0xFFu);
}
static void qs_wr32(dm_u8 *p, dm_u32 v) {
    p[0] = (dm_u8)(v & 0xFFu);
    p[1] = (dm_u8)((v >> 8) & 0xFFu);
    p[2] = (dm_u8)((v >> 16) & 0xFFu);
    p[3] = (dm_u8)((v >> 24) & 0xFFu);
}
static void qs_wr64(dm_u8 *p, dm_u64 v) {
    qs_wr32(p, (dm_u32)(v & 0xFFFFFFFFu));
    qs_wr32(p + 4, (dm_u32)(v >> 32));
}

static int qs_starts_with(const char *s, const char *pfx) {
    while (*pfx) {
        if (*s++ != *pfx++) return 0;
    }
    return 1;
}

static int qs_str_contains(const char *s, const char *sub) {
    size_t slen = strlen(sub);
    if (slen == 0) return 0;
    for (size_t i = 0; s[i]; i++) {
        size_t j = 0;
        while (j < slen && s[i + j] == sub[j]) j++;
        if (j == slen) return 1;
    }
    return 0;
}

static dm_i32 qs_winerr_to_errno(DWORD err) {
    switch (err) {
    case ERROR_FILE_NOT_FOUND:
    case ERROR_PATH_NOT_FOUND:
        return 2;  /* ENOENT */
    case ERROR_ACCESS_DENIED:
        return 13; /* EACCES */
    case ERROR_FILE_EXISTS:
    case ERROR_ALREADY_EXISTS:
        return 17; /* EEXIST */
    case ERROR_DIR_NOT_EMPTY:
        return 39; /* ENOTEMPTY */
    case ERROR_INVALID_HANDLE:
        return 9;  /* EBADF */
    default:
        return 5;  /* EIO */
    }
}

static void qs_ensure_dir_tree(const WCHAR *dir_path) {
    WCHAR tmp[MAX_PATH];
    size_t n = qs_wlen(dir_path);
    if (n == 0 || n >= MAX_PATH) return;
    for (size_t i = 0; i <= n; i++) tmp[i] = dir_path[i];
    for (size_t i = 3; i < n; i++) {
        if (tmp[i] == L'\\') {
            tmp[i] = 0;
            CreateDirectoryW(tmp, NULL);
            tmp[i] = L'\\';
        }
    }
    CreateDirectoryW(tmp, NULL);
}

static void qs_ensure_parent_dirs(const WCHAR *file_path) {
    WCHAR tmp[MAX_PATH];
    size_t n = qs_wlen(file_path);
    if (n == 0 || n >= MAX_PATH) return;
    size_t last_sep = 0;
    for (size_t i = 0; i < n; i++) {
        tmp[i] = file_path[i];
        if (tmp[i] == L'\\') last_sep = i;
    }
    if (last_sep > 2) {
        tmp[last_sep] = 0;
        qs_ensure_dir_tree(tmp);
    }
}

static int qs_append_rel_w(WCHAR *dst, size_t cap, const WCHAR *base, const char *rel) {
    size_t pos = 0;
    while (base[pos] && pos + 1 < cap) { dst[pos] = base[pos]; pos++; }
    while (*rel == '/' || *rel == '\\') rel++;
    if (*rel && pos > 0 && dst[pos - 1] != L'\\' && pos + 1 < cap) {
        dst[pos++] = L'\\';
    }
    while (*rel && pos + 1 < cap) {
        char c = *rel++;
        if (c == '/') c = '\\';
        if (c == '\\' && pos > 0 && dst[pos - 1] == L'\\') continue;
        dst[pos++] = (WCHAR)(unsigned char)c;
    }
    while (pos > 3 && dst[pos - 1] == L'\\') pos--;
    dst[pos] = 0;
    return (*rel == '\0') ? 1 : 0;
}

static int qs_dir_exists(const WCHAR *path) {
    DWORD attr = GetFileAttributesW(path);
    return (attr != INVALID_FILE_ATTRIBUTES && (attr & FILE_ATTRIBUTE_DIRECTORY)) ? 1 : 0;
}

static int qs_query_service_dir(const WCHAR *subkey, WCHAR *out_dir, size_t cap) {
    HKEY hk = NULL;
    if (RegOpenKeyExW(HKEY_LOCAL_MACHINE, subkey, 0, KEY_READ, &hk) != ERROR_SUCCESS) {
        return 0;
    }
    WCHAR raw[260];
    DWORD type = 0;
    DWORD cb = sizeof(raw) - sizeof(WCHAR);
    memset(raw, 0, sizeof(raw));
    LONG rc = RegQueryValueExW(hk, L"ImagePath", NULL, &type, (LPBYTE)raw, &cb);
    RegCloseKey(hk);
    if (rc != ERROR_SUCCESS || (type != REG_SZ && type != REG_EXPAND_SZ)) return 0;

    const WCHAR *src = raw;
    if (src[0] == L'"') src++;
    size_t n = qs_wlen(src);
    while (n > 0 && (src[n - 1] == L'"' || src[n - 1] == L' ')) n--;

    WCHAR norm[260];
    size_t pos = 0;
    if (n >= 4 && src[0] == L'\\' && src[1] == L'?' && src[2] == L'?' && src[3] == L'\\') {
        src += 4;
        n -= 4;
    }
    if (n >= 12 &&
        (src[0] == L'\\') &&
        (src[1] == L'S' || src[1] == L's') && (src[2] == L'y' || src[2] == L'Y') &&
        (src[3] == L's' || src[3] == L'S') && (src[4] == L't' || src[4] == L'T') &&
        (src[5] == L'e' || src[5] == L'E') && (src[6] == L'm' || src[6] == L'M') &&
        (src[7] == L'R' || src[7] == L'r') && (src[8] == L'o' || src[8] == L'O') &&
        (src[9] == L'o' || src[9] == L'O') && (src[10] == L't' || src[10] == L'T') &&
        (src[11] == L'\\' || src[11] == L'/')) {
        const WCHAR pfx[] = L"C:\\Windows\\";
        size_t plen = 11u;
        src += 12;
        n -= 12;
        if (plen + n >= 260u) return 0;
        memcpy(norm, pfx, plen * sizeof(WCHAR));
        memcpy(norm + plen, src, n * sizeof(WCHAR));
        pos = plen + n;
    } else {
        if (n >= 260u) return 0;
        memcpy(norm, src, n * sizeof(WCHAR));
        pos = n;
    }
    norm[pos] = 0;
    while (pos > 0 && norm[pos - 1] != L'\\' && norm[pos - 1] != L'/') pos--;
    while (pos > 3 && (norm[pos - 1] == L'\\' || norm[pos - 1] == L'/')) pos--;
    if (pos == 0 || pos + 1 > cap) return 0;
    memcpy(out_dir, norm, pos * sizeof(WCHAR));
    out_dir[pos] = 0;
    return 1;
}

static dm_u32 qs_seed_tree_if_missing(const WCHAR *src_dir, const WCHAR *dst_dir, int depth) {
    if (depth > 4 || !qs_dir_exists(src_dir)) return 0;
    qs_ensure_dir_tree(dst_dir);
    WCHAR pat[MAX_PATH];
    size_t sl = qs_wlen(src_dir);
    if (sl + 3 >= MAX_PATH) return 0;
    memcpy(pat, src_dir, sl * sizeof(WCHAR));
    pat[sl] = L'\\'; pat[sl + 1] = L'*'; pat[sl + 2] = 0;

    WIN32_FIND_DATAW fd;
    HANDLE h = FindFirstFileW(pat, &fd);
    if (h == INVALID_HANDLE_VALUE) return 0;
    dm_u32 copied = 0;
    do {
        if ((fd.cFileName[0] == L'.' && fd.cFileName[1] == 0) ||
            (fd.cFileName[0] == L'.' && fd.cFileName[1] == L'.' && fd.cFileName[2] == 0)) {
            continue;
        }
        size_t fl = qs_wlen(fd.cFileName);
        size_t dl = qs_wlen(dst_dir);
        if (sl + 1 + fl + 1 >= MAX_PATH || dl + 1 + fl + 1 >= MAX_PATH) continue;
        WCHAR sp[MAX_PATH], dp[MAX_PATH];
        memcpy(sp, src_dir, sl * sizeof(WCHAR)); sp[sl] = L'\\';
        memcpy(sp + sl + 1, fd.cFileName, (fl + 1) * sizeof(WCHAR));
        memcpy(dp, dst_dir, dl * sizeof(WCHAR)); dp[dl] = L'\\';
        memcpy(dp + dl + 1, fd.cFileName, (fl + 1) * sizeof(WCHAR));
        if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) {
            copied += qs_seed_tree_if_missing(sp, dp, depth + 1);
        } else {
            if (CopyFileW(sp, dp, TRUE)) copied++;
        }
    } while (FindNextFileW(h, &fd));
    FindClose(h);
    return copied;
}

static void qs_seed_fp_persist_from_pkg(DADA_QTEE_SVC *svc) {
    WCHAR src_dir[MAX_PATH];
    src_dir[0] = 0;
    /* 1. Prefer DadaFirmware extension INF (%13%\fp\persist\fingerprint) */
    if (!DadaFwUmBuildPath(L"fp\\persist\\fingerprint", src_dir, MAX_PATH) || !qs_dir_exists(src_dir)) {
        src_dir[0] = 0;
        /* 2. Fallback to dada_fp DriverStore (%13%\persist\fingerprint) */
        WCHAR pkg_dir[260];
        if ((qs_query_service_dir(L"SYSTEM\\CurrentControlSet\\Services\\DadaFpOverlay", pkg_dir, 260u) ||
             qs_query_service_dir(L"SYSTEM\\CurrentControlSet\\Services\\dada_fp", pkg_dir, 260u)) &&
            qs_append_rel_w(src_dir, MAX_PATH, pkg_dir, "persist/fingerprint") &&
            !qs_dir_exists(src_dir)) {
            src_dir[0] = 0;
        }
    }
    if (!src_dir[0]) return;

    const WCHAR *dst_dir = L"C:\\ProgramData\\Dada\\Fp\\persist\\fingerprint";
    if (!qs_dir_exists(dst_dir) && qs_dir_exists(L"C:\\Dada\\fp\\persist\\fingerprint")) {
        dst_dir = L"C:\\Dada\\fp\\persist\\fingerprint";
    }
    dm_u32 copied = qs_seed_tree_if_missing(src_dir, dst_dir, 0);
    if (copied > 0) {
        char line[96];
        size_t p = 0;
        qs_append_str(line, sizeof(line), &p, "FP_PERSIST_SEED copied=");
        qs_append_u32(line, sizeof(line), &p, copied);
        qs_log(svc, line);
    }
}

/*
 * Map an Android TZ path into the isolated Windows FP sandbox
 * (prefer C:\ProgramData\Dada\Fp\..., fall back to legacy C:\Dada\fp\...).
 * Returns 0 if the path belongs to modem PFM MemFs or is unsafe.
 */
static int qs_fp_map_path(const DADA_MEMFS *memfs, const char *raw_path, int allow_any_non_pfm,
                          WCHAR *out_w, size_t out_cap, WCHAR *fallback_w, size_t fallback_cap) {
    if (fallback_w && fallback_cap > 0) fallback_w[0] = 0;
    if (!raw_path || raw_path[0] == '\0') return 0;
    if (qs_str_contains(raw_path, "..") || qs_str_contains(raw_path, ":")) return 0;

    /* Never intercept files present in modem MemFs or modem PFM directories */
    if (memfs && DadaMemfsFindFile(memfs, raw_path) >= 0) return 0;
    if (qs_str_contains(raw_path, "licenses") || qs_str_contains(raw_path, ".pfm") ||
        qs_str_contains(raw_path, "/pfm") || qs_str_contains(raw_path, "/qwes")) {
        return 0;
    }

    const int use_std_persist = qs_dir_exists(L"C:\\ProgramData\\Dada\\Fp\\persist\\fingerprint");
    const int use_std_storage = use_std_persist || qs_dir_exists(L"C:\\ProgramData\\Dada\\Fp\\storage");
    const WCHAR *persist_fp = use_std_persist ? L"C:\\ProgramData\\Dada\\Fp\\persist\\fingerprint"
                                              : L"C:\\Dada\\fp\\persist\\fingerprint";
    const WCHAR *persist_qti = use_std_persist ? L"C:\\ProgramData\\Dada\\Fp\\persist\\qti_fp"
                                               : L"C:\\Dada\\fp\\persist\\qti_fp";
    const WCHAR *storage_root = use_std_storage ? L"C:\\ProgramData\\Dada\\Fp\\storage"
                                                : L"C:\\Dada\\fp\\storage";

    const char *p = raw_path;
    while (*p == '/' || *p == '\\') p++;

    if (qs_starts_with(p, "mnt/vendor/persist/fingerprint")) {
        const char *sub = p + 30;
        if (*sub == '\0' || *sub == '/') {
            return qs_append_rel_w(out_w, out_cap, persist_fp, sub);
        }
    }
    if (qs_starts_with(p, "persist/fingerprint")) {
        const char *sub = p + 19;
        if (*sub == '\0' || *sub == '/') {
            return qs_append_rel_w(out_w, out_cap, persist_fp, sub);
        }
    }
    if (qs_starts_with(p, "mnt/vendor/persist/qti_fp")) {
        const char *sub = p + 25;
        if (*sub == '\0' || *sub == '/') {
            if (fallback_w && fallback_cap > 0) {
                qs_append_rel_w(fallback_w, fallback_cap, persist_fp, sub);
            }
            return qs_append_rel_w(out_w, out_cap, persist_qti, sub);
        }
    }
    if (qs_starts_with(p, "persist/qti_fp")) {
        const char *sub = p + 14;
        if (*sub == '\0' || *sub == '/') {
            if (fallback_w && fallback_cap > 0) {
                qs_append_rel_w(fallback_w, fallback_cap, persist_fp, sub);
            }
            return qs_append_rel_w(out_w, out_cap, persist_qti, sub);
        }
    }

    if (allow_any_non_pfm ||
        qs_str_contains(p, "qti_fp") || qs_str_contains(p, "fingerprint") ||
        qs_str_contains(p, "qfp") || qs_str_contains(p, "fpc") ||
        qs_str_contains(p, "tzstorage") || qs_str_contains(p, "fpdata") ||
        qs_str_contains(p, "sfs") || qs_str_contains(p, "bge") ||
        qs_starts_with(p, "data/vendor") || qs_starts_with(p, "data/misc") ||
        qs_starts_with(p, "persist/data") || qs_starts_with(p, "mnt/vendor/persist/data")) {
        return qs_append_rel_w(out_w, out_cap, storage_root, p);
    }
    return 0;
}

static void qs_fill_tz_stat_win(dm_u8 *dst, dm_u64 size, dm_u32 mode, dm_u64 ino) {
    /* Verified from SM8750 libdrmfs.so (0xa71c..0xa774): sizeof(tz_stat) == 96 (0x60), ret at +0x60 */
    memset(dst, 0, 96u);
    qs_wr64(dst + 0x00u, 1u);                         /* st_dev */
    qs_wr32(dst + 0x10u, mode);                       /* st_mode */
    qs_wr32(dst + 0x14u, 1u);                         /* st_nlink */
    qs_wr64(dst + 0x2Cu, size);                       /* st_size */
    qs_wr32(dst + 0x34u, 4096u);                      /* st_blksize */
    qs_wr64(dst + 0x38u, (size + 511u) / 512u);       /* st_blocks */
    qs_wr64(dst + 0x58u, ino);                        /* st_ino */
}

static void qs_log_fs_op(DADA_QTEE_SVC *svc, const char *tag, dm_u32 cmd, const char *path, dm_i32 ret, dm_i32 err) {
    char line[320];
    size_t pos = 0;
    qs_append_str(line, sizeof(line), &pos, tag);
    qs_append_str(line, sizeof(line), &pos, " cmd="); qs_append_hex32(line, sizeof(line), &pos, cmd);
    if (path && path[0]) {
        qs_append_str(line, sizeof(line), &pos, " path=");
        for (size_t i = 0; i < 160 && path[i] && pos + 1 < sizeof(line); i++) {
            char c = path[i];
            line[pos++] = (c >= 0x20 && c < 0x7F) ? c : '?';
        }
        line[pos] = '\0';
    }
    qs_append_str(line, sizeof(line), &pos, " ret="); qs_append_i32(line, sizeof(line), &pos, ret);
    qs_append_str(line, sizeof(line), &pos, " err="); qs_append_i32(line, sizeof(line), &pos, err);
    qs_log(svc, line);
}

/* Returns 1 if handled by Win32 FP sandbox, 0 to fall back to MemFs. */
static int qs_fp_fs_try_dispatch(DADA_QTEE_SVC *svc, dm_u8 *buf, dm_u32 buf_len) {
    if (!buf || buf_len < 20040u) return 0;
    dm_u32 cmd = qs_rd32(buf + 0u);

    /* Fast dispatch for already-open FP file descriptors */
    if (cmd == 0x207u /* READ */ || cmd == 0x208u /* WRITE */ ||
        cmd == 0x209u /* CLOSE */ || cmd == 0x20Au /* LSEEK */ ||
        cmd == 0x20Eu /* FSTAT */) {
        dm_i32 fd = (dm_i32)qs_rd32(buf + 4u);
        if (fd < QS_FP_FD_BASE || fd >= QS_FP_FD_BASE + QS_FP_MAX_FDS) return 0;
        QS_FP_FD *f = &gQsFpFds[fd - QS_FP_FD_BASE];
        gQsFpLastActive = 1;

        if (!f->Used || f->Handle == INVALID_HANDLE_VALUE) {
            gQsFpLastErrno = 9; /* EBADF */
            qs_wr32(buf + 0u, cmd);
            if (cmd == 0x207u) qs_wr32(buf + 4u + QS_TZ_MAX_DATA, (dm_u32)-1);
            else if (cmd == 0x20Eu) qs_wr32(buf + 4u + 96u, (dm_u32)-1);
            else qs_wr32(buf + 4u, (dm_u32)-1);
            return 1;
        }

        if (cmd == 0x207u) { /* READ */
            dm_u32 count = qs_rd32(buf + 8u);
            if (count > QS_TZ_MAX_DATA) count = QS_TZ_MAX_DATA;
            DWORD got = 0;
            BOOL ok = (count == 0) ? TRUE : ReadFile(f->Handle, buf + 4u, count, &got, NULL);
            qs_wr32(buf + 0u, cmd);
            if (!ok) {
                gQsFpLastErrno = qs_winerr_to_errno(GetLastError());
                qs_wr32(buf + 4u + QS_TZ_MAX_DATA, (dm_u32)-1);
            } else {
                gQsFpLastErrno = 0;
                qs_wr32(buf + 4u + QS_TZ_MAX_DATA, (dm_u32)got);
            }
            return 1;
        }
        if (cmd == 0x208u) { /* WRITE */
            dm_u32 count = qs_rd32(buf + 8u + QS_TZ_MAX_DATA);
            if (count > QS_TZ_MAX_DATA) count = QS_TZ_MAX_DATA;
            if (f->Append) {
                SetFilePointer(f->Handle, 0, NULL, FILE_END);
            }
            DWORD wrote = 0;
            BOOL ok = (count == 0) ? TRUE : WriteFile(f->Handle, buf + 8u, count, &wrote, NULL);
            qs_wr32(buf + 0u, cmd);
            if (!ok) {
                gQsFpLastErrno = qs_winerr_to_errno(GetLastError());
                qs_wr32(buf + 4u, (dm_u32)-1);
            } else {
                gQsFpLastErrno = 0;
                qs_wr32(buf + 4u, (dm_u32)wrote);
            }
            return 1;
        }
        if (cmd == 0x209u) { /* CLOSE */
            CloseHandle(f->Handle);
            f->Handle = INVALID_HANDLE_VALUE;
            f->Used = 0;
            f->Append = 0;
            gQsFpLastErrno = 0;
            qs_wr32(buf + 0u, cmd);
            qs_wr32(buf + 4u, 0u);
            return 1;
        }
        if (cmd == 0x20Au) { /* LSEEK */
            dm_i32 off = (dm_i32)qs_rd32(buf + 8u);
            dm_i32 whence = (dm_i32)qs_rd32(buf + 12u);
            DWORD method = (whence == 0) ? FILE_BEGIN : (whence == 1 ? FILE_CURRENT : (whence == 2 ? FILE_END : 0xFFFFFFFFu));
            qs_wr32(buf + 0u, cmd);
            if (method == 0xFFFFFFFFu) {
                gQsFpLastErrno = 22;
                qs_wr32(buf + 4u, (dm_u32)-1);
                return 1;
            }
            LONG hi = (off < 0) ? -1 : 0;
            DWORD npos = SetFilePointer(f->Handle, (LONG)off, &hi, method);
            if (npos == INVALID_SET_FILE_POINTER && GetLastError() != NO_ERROR) {
                gQsFpLastErrno = qs_winerr_to_errno(GetLastError());
                qs_wr32(buf + 4u, (dm_u32)-1);
            } else {
                gQsFpLastErrno = 0;
                qs_wr32(buf + 4u, (dm_u32)npos);
            }
            return 1;
        }
        if (cmd == 0x20Eu) { /* FSTAT */
            LARGE_INTEGER sz;
            sz.QuadPart = 0;
            BOOL ok = GetFileSizeEx(f->Handle, &sz);
            qs_wr32(buf + 0u, cmd);
            if (!ok) {
                gQsFpLastErrno = qs_winerr_to_errno(GetLastError());
                memset(buf + 4u, 0, 96u);
                qs_wr32(buf + 4u + 96u, (dm_u32)-1);
            } else {
                gQsFpLastErrno = 0;
                qs_fill_tz_stat_win(buf + 4u, (dm_u64)sz.QuadPart, 0100644u, (dm_u64)fd);
                qs_wr32(buf + 4u + 96u, 0u);
            }
            return 1;
        }
    }

    if (cmd == 0x21Au /* DIR_READ */ || cmd == 0x21Bu /* DIR_CLOSE */) {
        dm_u64 h = qs_rd64(buf + 4u);
        if (h < QS_FP_DIR_BASE || h >= QS_FP_DIR_BASE + QS_FP_MAX_DIRS) return 0;
        QS_FP_DIR *d = &gQsFpDirs[h - QS_FP_DIR_BASE];
        gQsFpLastActive = 1;
        if (cmd == 0x21Bu) {
            if (d->Used && d->FindHandle != INVALID_HANDLE_VALUE) FindClose(d->FindHandle);
            d->Used = 0;
            d->FindHandle = INVALID_HANDLE_VALUE;
            gQsFpLastErrno = 0;
            qs_wr32(buf + 0u, cmd);
            qs_wr32(buf + 4u, 0u);
            return 1;
        }
        /* DIR_READ */
        qs_wr32(buf + 0u, cmd);
        memset(buf + 4u, 0, 275u);
        if (!d->Used || d->FindHandle == INVALID_HANDLE_VALUE) {
            gQsFpLastErrno = 9;
            qs_wr32(buf + 4u + 275u, (dm_u32)-1);
            return 1;
        }
        WIN32_FIND_DATAW entry;
        int have = 0;
        while (1) {
            if (d->FirstPending) {
                entry = d->FirstData;
                d->FirstPending = 0;
                have = 1;
            } else if (FindNextFileW(d->FindHandle, &entry)) {
                have = 1;
            } else {
                have = 0;
                break;
            }
            if ((entry.cFileName[0] == L'.' && entry.cFileName[1] == 0) ||
                (entry.cFileName[0] == L'.' && entry.cFileName[1] == L'.' && entry.cFileName[2] == 0)) {
                continue;
            }
            break;
        }
        if (!have) {
            gQsFpLastErrno = 0;
            qs_wr32(buf + 4u + 275u, (dm_u32)-1);
            return 1;
        }
        qs_wr64(buf + 4u + 0u, 200u);
        qs_wr64(buf + 4u + 8u, 1u);
        qs_wr16(buf + 4u + 16u, 275u);
        buf[4u + 18u] = (entry.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) ? 4u : 8u;
        size_t i = 0;
        for (; i < 255 && entry.cFileName[i]; i++) {
            buf[4u + 19u + i] = (dm_u8)(entry.cFileName[i] & 0x7Fu);
        }
        buf[4u + 19u + i] = 0;
        qs_wr32(buf + 4u + 275u, 0u);
        gQsFpLastErrno = 0;
        return 1;
    }

    if (cmd == 0x21Cu /* GET_ERRNO */) {
        if (!gQsFpLastActive) return 0;
        qs_wr32(buf + 0u, cmd);
        qs_wr32(buf + 4u, (dm_u32)gQsFpLastErrno);
        return 1;
    }

    if (cmd == 0x214u /* CHOWN_CHMOD */) {
        char path[QS_TZ_MAX_NAME];
        memcpy(path, buf + 4u, QS_TZ_MAX_NAME);
        path[QS_TZ_MAX_NAME - 1u] = '\0';
        WCHAR wp[MAX_PATH], fb[MAX_PATH];
        if (!qs_fp_map_path(&svc->MemFs, path, 1, wp, MAX_PATH, fb, MAX_PATH)) return 0;
        gQsFpLastActive = 1;
        gQsFpLastErrno = 0;
        qs_wr32(buf + 0u, cmd);
        qs_wr32(buf + 4u, 0u);
        qs_log_fs_op(svc, "FP_FS", cmd, path, 0, 0);
        return 1;
    }

    if (cmd == 0x202u /* OPEN */ || cmd == 0x203u /* OPENAT */ || cmd == 0x206u /* CREAT */) {
        dm_u32 poff = (cmd == 0x203u) ? 8u : 4u;
        char path[QS_TZ_MAX_NAME];
        memcpy(path, buf + poff, QS_TZ_MAX_NAME);
        path[QS_TZ_MAX_NAME - 1u] = '\0';
        dm_u32 flags = (cmd == 0x206u) ? (0x01u | 0x40u | 0x200u) : qs_rd32(buf + poff + QS_TZ_MAX_NAME);

        WCHAR wp[MAX_PATH], fb[MAX_PATH];
        if (!qs_fp_map_path(&svc->MemFs, path, 1, wp, MAX_PATH, fb, MAX_PATH)) return 0;
        gQsFpLastActive = 1;

        DWORD access = GENERIC_READ;
        dm_u32 acc = flags & 3u;
        if (acc == 1u) access = GENERIC_WRITE;
        else if (acc == 2u) access = GENERIC_READ | GENERIC_WRITE;

        DWORD disp = OPEN_EXISTING;
        if (flags & 0x40u) { /* O_CREAT */
            qs_ensure_parent_dirs(wp);
            if (flags & 0x80u) disp = CREATE_NEW;
            else if (flags & 0x200u) disp = CREATE_ALWAYS;
            else disp = OPEN_ALWAYS;
        } else if (flags & 0x200u) {
            disp = TRUNCATE_EXISTING;
        }

        HANDLE h = CreateFileW(wp, access, FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, disp, FILE_ATTRIBUTE_NORMAL, NULL);
        if (h == INVALID_HANDLE_VALUE && fb[0] != 0 && disp == OPEN_EXISTING && access == GENERIC_READ) {
            h = CreateFileW(fb, access, FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
        }
        int fd = -1;
        if (h == INVALID_HANDLE_VALUE) {
            gQsFpLastErrno = qs_winerr_to_errno(GetLastError());
        } else {
            for (int i = 0; i < QS_FP_MAX_FDS; i++) {
                if (!gQsFpFds[i].Used) {
                    gQsFpFds[i].Used = 1;
                    gQsFpFds[i].Append = (flags & 0x400u) ? 1 : 0;
                    gQsFpFds[i].Handle = h;
                    fd = QS_FP_FD_BASE + i;
                    break;
                }
            }
            if (fd < 0) {
                CloseHandle(h);
                gQsFpLastErrno = 24; /* EMFILE */
            } else {
                gQsFpLastErrno = 0;
            }
        }
        qs_wr32(buf + 0u, cmd);
        qs_wr32(buf + 4u, (dm_u32)fd);
        qs_log_fs_op(svc, "FP_FS", cmd, path, fd, gQsFpLastErrno);
        return 1;
    }

    if (cmd == 0x20Fu /* LSTAT */) {
        char path[QS_TZ_MAX_NAME];
        memcpy(path, buf + 4u, QS_TZ_MAX_NAME);
        path[QS_TZ_MAX_NAME - 1u] = '\0';
        WCHAR wp[MAX_PATH], fb[MAX_PATH];
        if (!qs_fp_map_path(&svc->MemFs, path, 1, wp, MAX_PATH, fb, MAX_PATH)) return 0;
        gQsFpLastActive = 1;

        WIN32_FILE_ATTRIBUTE_DATA fad;
        BOOL ok = GetFileAttributesExW(wp, GetFileExInfoStandard, &fad);
        if (!ok && fb[0] != 0) ok = GetFileAttributesExW(fb, GetFileExInfoStandard, &fad);
        qs_wr32(buf + 0u, cmd);
        dm_i32 ret = -1;
        if (!ok) {
            memset(buf + 4u, 0, 96u);
            qs_wr32(buf + 4u + 96u, (dm_u32)-1);
            gQsFpLastErrno = qs_winerr_to_errno(GetLastError());
        } else {
            dm_u64 sz = ((dm_u64)fad.nFileSizeHigh << 32) | (dm_u64)fad.nFileSizeLow;
            dm_u32 mode = (fad.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) ? 0040755u : 0100644u;
            if (fad.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) sz = 4096u;
            qs_fill_tz_stat_win(buf + 4u, sz, mode, 100u);
            qs_wr32(buf + 4u + 96u, 0u);
            gQsFpLastErrno = 0;
            ret = 0;
        }
        qs_log_fs_op(svc, "FP_FS", cmd, path, ret, gQsFpLastErrno);
        return 1;
    }

    if (cmd == 0x211u /* TESTDIR */ || cmd == 0x210u /* MKDIR */ ||
        cmd == 0x20Cu /* UNLINK */ || cmd == 0x20Du /* RMDIR */ || cmd == 0x213u /* REMOVE */) {
        char path[QS_TZ_MAX_NAME];
        memcpy(path, buf + 4u, QS_TZ_MAX_NAME);
        path[QS_TZ_MAX_NAME - 1u] = '\0';
        WCHAR wp[MAX_PATH], fb[MAX_PATH];
        if (!qs_fp_map_path(&svc->MemFs, path, 1, wp, MAX_PATH, fb, MAX_PATH)) return 0;
        gQsFpLastActive = 1;

        dm_i32 ret = -1;
        if (cmd == 0x211u) {
            DWORD attr = GetFileAttributesW(wp);
            if (attr == INVALID_FILE_ATTRIBUTES && fb[0] != 0) attr = GetFileAttributesW(fb);
            if (attr != INVALID_FILE_ATTRIBUTES && (attr & FILE_ATTRIBUTE_DIRECTORY)) {
                ret = 0; gQsFpLastErrno = 0;
            } else {
                gQsFpLastErrno = 2; /* ENOENT */
            }
        } else if (cmd == 0x210u) {
            qs_ensure_dir_tree(wp);
            DWORD attr = GetFileAttributesW(wp);
            if (attr != INVALID_FILE_ATTRIBUTES && (attr & FILE_ATTRIBUTE_DIRECTORY)) {
                ret = 0; gQsFpLastErrno = 0;
            } else {
                gQsFpLastErrno = qs_winerr_to_errno(GetLastError());
            }
        } else if (cmd == 0x20Du) {
            if (RemoveDirectoryW(wp)) { ret = 0; gQsFpLastErrno = 0; }
            else gQsFpLastErrno = qs_winerr_to_errno(GetLastError());
        } else {
            if (DeleteFileW(wp) || RemoveDirectoryW(wp)) { ret = 0; gQsFpLastErrno = 0; }
            else gQsFpLastErrno = qs_winerr_to_errno(GetLastError());
        }
        qs_wr32(buf + 0u, cmd);
        qs_wr32(buf + 4u, (dm_u32)ret);
        qs_log_fs_op(svc, "FP_FS", cmd, path, ret, gQsFpLastErrno);
        return 1;
    }

    if (cmd == 0x217u /* RENAME */) {
        char p1[QS_TZ_MAX_NAME], p2[QS_TZ_MAX_NAME];
        memcpy(p1, buf + 4u, QS_TZ_MAX_NAME); p1[QS_TZ_MAX_NAME - 1u] = '\0';
        memcpy(p2, buf + 4u + QS_TZ_MAX_NAME, QS_TZ_MAX_NAME); p2[QS_TZ_MAX_NAME - 1u] = '\0';
        WCHAR w1[MAX_PATH], w2[MAX_PATH], fb1[MAX_PATH], fb2[MAX_PATH];
        if (!qs_fp_map_path(&svc->MemFs, p1, 1, w1, MAX_PATH, fb1, MAX_PATH) ||
            !qs_fp_map_path(&svc->MemFs, p2, 1, w2, MAX_PATH, fb2, MAX_PATH)) return 0;
        gQsFpLastActive = 1;
        qs_ensure_parent_dirs(w2);
        dm_i32 ret = MoveFileExW(w1, w2, MOVEFILE_REPLACE_EXISTING) ? 0 : -1;
        gQsFpLastErrno = (ret == 0) ? 0 : qs_winerr_to_errno(GetLastError());
        qs_wr32(buf + 0u, cmd);
        qs_wr32(buf + 4u, (dm_u32)ret);
        qs_log_fs_op(svc, "FP_FS", cmd, p2, ret, gQsFpLastErrno);
        return 1;
    }

    if (cmd == 0x219u /* DIR_OPEN */) {
        char path[QS_TZ_MAX_NAME];
        memcpy(path, buf + 4u, QS_TZ_MAX_NAME);
        path[QS_TZ_MAX_NAME - 1u] = '\0';
        WCHAR wp[MAX_PATH], fb[MAX_PATH];
        if (!qs_fp_map_path(&svc->MemFs, path, 1, wp, MAX_PATH, fb, MAX_PATH)) return 0;
        gQsFpLastActive = 1;

        WCHAR pat[MAX_PATH];
        size_t n = qs_wlen(wp);
        if (n + 3 >= MAX_PATH) {
            qs_wr32(buf + 0u, cmd); qs_wr64(buf + 4u, 0u); qs_wr32(buf + 12u, (dm_u32)-1);
            gQsFpLastErrno = 22;
            return 1;
        }
        for (size_t i = 0; i < n; i++) pat[i] = wp[i];
        pat[n] = L'\\'; pat[n + 1] = L'*'; pat[n + 2] = 0;

        WIN32_FIND_DATAW fd;
        HANDLE fh = FindFirstFileW(pat, &fd);
        if (fh == INVALID_HANDLE_VALUE && fb[0] != 0) {
            size_t fn = qs_wlen(fb);
            if (fn + 3 < MAX_PATH) {
                for (size_t i = 0; i < fn; i++) pat[i] = fb[i];
                pat[fn] = L'\\'; pat[fn + 1] = L'*'; pat[fn + 2] = 0;
                fh = FindFirstFileW(pat, &fd);
            }
        }
        dm_u64 handle = 0;
        dm_i32 ret = -1;
        if (fh == INVALID_HANDLE_VALUE) {
            gQsFpLastErrno = qs_winerr_to_errno(GetLastError());
        } else {
            for (int i = 0; i < QS_FP_MAX_DIRS; i++) {
                if (!gQsFpDirs[i].Used) {
                    gQsFpDirs[i].Used = 1;
                    gQsFpDirs[i].FirstPending = 1;
                    gQsFpDirs[i].FindHandle = fh;
                    gQsFpDirs[i].FirstData = fd;
                    handle = (dm_u64)(QS_FP_DIR_BASE + i);
                    ret = 0;
                    gQsFpLastErrno = 0;
                    break;
                }
            }
            if (ret != 0) { FindClose(fh); gQsFpLastErrno = 24; }
        }
        qs_wr32(buf + 0u, cmd);
        qs_wr64(buf + 4u, handle);
        qs_wr32(buf + 12u, (dm_u32)ret);
        qs_log_fs_op(svc, "FP_FS", cmd, path, ret, gQsFpLastErrno);
        return 1;
    }

    return 0;
}

static int qs_fp_gpfs_try_dispatch(DADA_QTEE_SVC *svc, dm_u8 *buf, dm_u32 buf_len, dm_u32 *wlen_out) {
    if (!buf || buf_len < DADA_QTEE_SHM_SIZE_GPFS) return 0;
    dm_u32 cmd = qs_rd32(buf + 0u);
    if (cmd == 0x0Cu /* VERSION */) return 0;

    char path[QS_TZ_MAX_NAME];
    memcpy(path, buf + 4u, QS_TZ_MAX_NAME);
    path[QS_TZ_MAX_NAME - 1u] = '\0';
    WCHAR wp[MAX_PATH], fb[MAX_PATH];
    if (!qs_fp_map_path(&svc->MemFs, path, 1, wp, MAX_PATH, fb, MAX_PATH)) return 0;

    if (cmd == 0x04u /* DATA_READ */ || cmd == 0x08u /* PERSIST_READ */) {
        dm_i32 off = (dm_i32)qs_rd32(buf + 4u + QS_TZ_MAX_NAME);
        dm_u32 count = qs_rd32(buf + 8u + QS_TZ_MAX_NAME);
        if (count > QS_TZ_GPFS_MAX_DATA) count = QS_TZ_GPFS_MAX_DATA;
        if (off < 0 || 12u + count > buf_len) {
            qs_wr32(buf + 0u, cmd);
            qs_wr32(buf + 4u, 22u); /* EINVAL */
            qs_wr32(buf + 8u, 0u);
            *wlen_out = 16u;
            qs_log_fs_op(svc, "FP_GPFS", cmd, path, -1, 22);
            return 1;
        }
        HANDLE h = CreateFileW(wp, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
        if (h == INVALID_HANDLE_VALUE && fb[0] != 0) {
            h = CreateFileW(fb, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
        }
        qs_wr32(buf + 0u, cmd);
        if (h == INVALID_HANDLE_VALUE) {
            dm_i32 err = qs_winerr_to_errno(GetLastError());
            qs_wr32(buf + 4u, (dm_u32)err);
            qs_wr32(buf + 8u, 0u);
            *wlen_out = 16u;
            qs_log_fs_op(svc, "FP_GPFS", cmd, path, -1, err);
            return 1;
        }
        if (off > 0) SetFilePointer(h, (LONG)off, NULL, FILE_BEGIN);
        DWORD got = 0;
        BOOL ok = (count == 0) ? TRUE : ReadFile(h, buf + 12u, count, &got, NULL);
        CloseHandle(h);
        dm_i32 err = ok ? 0 : qs_winerr_to_errno(GetLastError());
        qs_wr32(buf + 4u, (dm_u32)err);
        qs_wr32(buf + 8u, ok ? (dm_u32)got : 0u);
        *wlen_out = ok ? (12u + (dm_u32)got) : 16u;
        qs_log_fs_op(svc, "FP_GPFS", cmd, path, ok ? (dm_i32)got : -1, err);
        return 1;
    }

    if (cmd == 0x05u /* DATA_WRITE */ || cmd == 0x09u /* PERSIST_WRITE */) {
        dm_i32 off = (dm_i32)qs_rd32(buf + 4u + QS_TZ_MAX_NAME);
        dm_u32 count = qs_rd32(buf + 8u + QS_TZ_MAX_NAME);
        if (count > QS_TZ_GPFS_MAX_DATA) count = QS_TZ_GPFS_MAX_DATA;
        if (off < 0 || 12u + QS_TZ_MAX_NAME + count > buf_len) {
            qs_wr32(buf + 0u, cmd);
            qs_wr32(buf + 4u, 22u); /* EINVAL */
            qs_wr32(buf + 8u, 0u);
            *wlen_out = 16u;
            qs_log_fs_op(svc, "FP_GPFS", cmd, path, -1, 22);
            return 1;
        }
        qs_ensure_parent_dirs(wp);
        HANDLE h = CreateFileW(wp, GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE,
                               NULL, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
        qs_wr32(buf + 0u, cmd);
        if (h == INVALID_HANDLE_VALUE) {
            dm_i32 err = qs_winerr_to_errno(GetLastError());
            qs_wr32(buf + 4u, (dm_u32)err);
            qs_wr32(buf + 8u, 0u);
            *wlen_out = 16u;
            qs_log_fs_op(svc, "FP_GPFS", cmd, path, -1, err);
            return 1;
        }
        if (off >= 0) SetFilePointer(h, (LONG)off, NULL, FILE_BEGIN);
        DWORD wrote = 0;
        BOOL ok = (count == 0) ? TRUE : WriteFile(h, buf + 12u + QS_TZ_MAX_NAME, count, &wrote, NULL);
        CloseHandle(h);
        dm_i32 err = ok ? 0 : qs_winerr_to_errno(GetLastError());
        qs_wr32(buf + 4u, (dm_u32)err);
        qs_wr32(buf + 8u, ok ? (dm_u32)wrote : 0u);
        *wlen_out = 16u;
        qs_log_fs_op(svc, "FP_GPFS", cmd, path, ok ? (dm_i32)wrote : -1, err);
        return 1;
    }

    if (cmd == 0x06u /* DATA_REMOVE */ || cmd == 0x0Au /* PERSIST_REMOVE */) {
        BOOL ok = DeleteFileW(wp);
        dm_i32 err = ok ? 0 : qs_winerr_to_errno(GetLastError());
        qs_wr32(buf + 0u, cmd);
        qs_wr32(buf + 4u, (dm_u32)err);
        *wlen_out = 16u;
        qs_log_fs_op(svc, "FP_GPFS", cmd, path, ok ? 0 : -1, err);
        return 1;
    }

    if (cmd == 0x07u /* DATA_RENAME */ || cmd == 0x0Bu /* PERSIST_RENAME */) {
        char path2[QS_TZ_MAX_NAME];
        memcpy(path2, buf + 4u + QS_TZ_MAX_NAME, QS_TZ_MAX_NAME);
        path2[QS_TZ_MAX_NAME - 1u] = '\0';
        WCHAR wp2[MAX_PATH], fb2[MAX_PATH];
        if (!qs_fp_map_path(&svc->MemFs, path2, 1, wp2, MAX_PATH, fb2, MAX_PATH)) return 0;
        qs_ensure_parent_dirs(wp2);
        BOOL ok = MoveFileExW(wp, wp2, MOVEFILE_REPLACE_EXISTING);
        dm_i32 err = ok ? 0 : qs_winerr_to_errno(GetLastError());
        qs_wr32(buf + 0u, cmd);
        qs_wr32(buf + 4u, (dm_u32)err);
        *wlen_out = 16u;
        qs_log_fs_op(svc, "FP_GPFS", cmd, path2, ok ? 0 : -1, err);
        return 1;
    }
    return 0;
}

static int qs_time_dispatch(DADA_QTEE_SVC *svc, dm_u8 *buf, dm_u32 buf_len) {
    if (!buf || buf_len < 64u) return -1;
    dm_u32 cmd = qs_rd32(buf + 0u);
    FILETIME ft;
    GetSystemTimeAsFileTime(&ft);
    dm_u64 ft100 = ((dm_u64)ft.dwHighDateTime << 32) | (dm_u64)ft.dwLowDateTime;
    const dm_u64 kEpochDiff = 116444736000000000ULL;
    dm_u64 unix100 = (ft100 > kEpochDiff) ? (ft100 - kEpochDiff) : 0ULL;
    dm_u32 tv_sec = (dm_u32)(unix100 / 10000000ULL);
    dm_u32 tv_nsec = (dm_u32)((unix100 % 10000000ULL) * 100ULL);

    if (cmd == 0x302u) { /* TZ_TIME_GET_UTC_SEC */
        qs_wr32(buf + 0u, 0u);
        qs_wr32(buf + 4u, tv_sec);
        qs_wr32(buf + 8u, tv_nsec);
    } else if (cmd == 0x303u) { /* TZ_TIME_GET_SYSTIME */
        SYSTEMTIME st;
        GetSystemTime(&st);
        memset(buf, 0, 44u);
        qs_wr32(buf + 0u, 0u);
        qs_wr32(buf + 4u, st.wSecond);
        qs_wr32(buf + 8u, st.wMinute);
        qs_wr32(buf + 12u, st.wHour);
        qs_wr32(buf + 16u, st.wDay);
        qs_wr32(buf + 20u, (st.wMonth > 0) ? (st.wMonth - 1u) : 0u);
        qs_wr32(buf + 24u, (st.wYear >= 1900) ? (st.wYear - 1900u) : 0u);
        qs_wr32(buf + 28u, st.wDayOfWeek);
        qs_wr32(buf + 32u, 0u);
        qs_wr32(buf + 36u, 0u);
    } else if (cmd == 0x304u) { /* TZ_TIME_GET_TIME_MS */
        dm_u64 ms = (dm_u64)tv_sec * 1000ULL + (dm_u64)(tv_nsec / 1000000u);
        qs_wr32(buf + 0u, 0u);
        qs_wr64(buf + 4u, ms);
    } else if (cmd == 0x305u) { /* TZ_TIME_GET_HLOS_UTC */
        qs_wr32(buf + 0u, 0u);
        qs_wr32(buf + 4u, tv_sec);
        qs_wr32(buf + 8u, tv_nsec);
        qs_wr32(buf + 12u, 0u);
    } else if (cmd == 0x306u) { /* TZ_TIME_GET_MODEM_TIME */
        qs_wr32(buf + 0u, 0u);
        qs_wr32(buf + 4u, 0u);
    } else {
        qs_wr32(buf + 0u, (dm_u32)-1);
    }
    qs_log_fs_op(svc, "FP_TIME", cmd, NULL, 0, 0);
    return 0;
}

static DWORD WINAPI qtee_listener_thread(LPVOID param) {
    DADA_QTEE_SVC *svc = (DADA_QTEE_SVC *)param;
    dm_u8 *work = (dm_u8 *)VirtualAlloc(NULL, DADA_QTEE_SHM_SIZE_GPFS, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    if (!work) return 1;

    while (WaitForSingleObject(svc->StopEvent, 0) != WAIT_OBJECT_0) {
        DADA_MODEM_RX_REQ wreq = { 250u, 0u };
        DADA_MODEM_QTEE_CB_EVENT ev;
        memset(&ev, 0, sizeof(ev));
        DWORD got = 0;
        if (!DeviceIoControl(svc->CbDev, DADA_MODEM_QTEE_CB_WAIT_IOCTL,
                             &wreq, sizeof(wreq), &ev, sizeof(ev), &got, NULL)) {
            continue;
        }
        svc->CbTotal++;
        dm_i32 qres = 1; /* Object_ERROR */
        dm_u32 cmd_id = 0;
        int disp_rc = -1;

        if (ev.ListenerId == DADA_QTEE_LISTENER_RPMB && ev.ShmSize >= 20040u && ev.ShmSize <= DADA_QTEE_SHM_SIZE_GPFS) {
            if (qs_shm_read_all(svc->CbDev, ev.ShmSlot, 0u, work, ev.ShmSize)) {
                cmd_id = (dm_u32)work[0] | ((dm_u32)work[1] << 8) | ((dm_u32)work[2] << 16) | ((dm_u32)work[3] << 24);
                dm_u32 r_w1 = qs_rd32(work + 4u);
                dm_u32 r_w2 = qs_rd32(work + 8u);
                dm_u32 r_w3 = qs_rd32(work + 12u);
                disp_rc = DadaRpmbDispatchEx(work, ev.ShmSize, &svc->RpmbInfo, win32_rpmb_io, win32_rpmb_write_io, svc, &svc->RpmbStats);
                dm_i32 r_st = (dm_i32)qs_rd32(work + 4u);
                {
                    char rline[160];
                    size_t rp = 0;
                    qs_append_str(rline, sizeof(rline), &rp, "QTEE_RPMB cmd="); qs_append_hex32(rline, sizeof(rline), &rp, cmd_id);
                    qs_append_str(rline, sizeof(rline), &rp, " a1="); qs_append_u32(rline, sizeof(rline), &rp, r_w1);
                    qs_append_str(rline, sizeof(rline), &rp, " a2="); qs_append_u32(rline, sizeof(rline), &rp, r_w2);
                    qs_append_str(rline, sizeof(rline), &rp, " a3="); qs_append_u32(rline, sizeof(rline), &rp, r_w3);
                    qs_append_str(rline, sizeof(rline), &rp, " disp="); qs_append_i32(rline, sizeof(rline), &rp, (dm_i32)disp_rc);
                    qs_append_str(rline, sizeof(rline), &rp, " st="); qs_append_i32(rline, sizeof(rline), &rp, r_st);
                    qs_log(svc, rline);
                }
                if (disp_rc == 0 && qs_shm_write_all(svc->CbDev, ev.ShmSlot, 0u, work, ev.ShmSize)) {
                    qres = 0;
                }
            }
        } else if (ev.ListenerId == DADA_QTEE_LISTENER_FS && ev.ShmSize >= 20040u && ev.ShmSize <= DADA_QTEE_SHM_SIZE_GPFS) {
            if (qs_shm_read_all(svc->CbDev, ev.ShmSlot, 0u, work, ev.ShmSize)) {
                cmd_id = (dm_u32)work[0] | ((dm_u32)work[1] << 8) | ((dm_u32)work[2] << 16) | ((dm_u32)work[3] << 24);
                if (qs_fp_fs_try_dispatch(svc, work, ev.ShmSize)) {
                    disp_rc = 0;
                } else {
                    gQsFpLastActive = 0;
                    disp_rc = DadaFsDispatch(&svc->MemFs, work, ev.ShmSize);
                    if (cmd_id != 0x219u && cmd_id != 0x21Au && cmd_id != 0x21Bu && cmd_id != 0x207u && cmd_id != 0x209u && cmd_id != 0x202u) {
                        qs_log_fs_op(svc, "MEMFS_FB", cmd_id, NULL, (dm_i32)qs_rd32(work + 4u), svc->MemFs.LastErrno);
                    }
                }
                if (disp_rc == 0 && qs_shm_write_all(svc->CbDev, ev.ShmSlot, 0u, work, ev.ShmSize)) {
                    qres = 0;
                }
            }
        } else if (ev.ListenerId == DADA_QTEE_LISTENER_TIME && ev.ShmSize >= 64u && ev.ShmSize <= DADA_QTEE_SHM_SIZE_GPFS) {
            if (qs_shm_read_all(svc->CbDev, ev.ShmSlot, 0u, work, 64u)) {
                cmd_id = qs_rd32(work);
                disp_rc = qs_time_dispatch(svc, work, ev.ShmSize);
                if (disp_rc == 0 && qs_shm_write_all(svc->CbDev, ev.ShmSlot, 0u, work, 64u)) {
                    qres = 0;
                }
            }
        } else if (ev.ListenerId == DADA_QTEE_LISTENER_GPFS && ev.ShmSize >= DADA_QTEE_SHM_SIZE_GPFS) {
            /* Fast path: read 1024B header first; read full payload if WRITE exceeds 1024B */
            if (qs_shm_read_all(svc->CbDev, ev.ShmSlot, 0u, work, 1024u)) {
                cmd_id = (dm_u32)work[0] | ((dm_u32)work[1] << 8) | ((dm_u32)work[2] << 16) | ((dm_u32)work[3] << 24);
                int read_ok = 1;
                if (cmd_id == 0x05u || cmd_id == 0x09u) {
                    dm_u32 wcnt = qs_rd32(work + 8u + QS_TZ_MAX_NAME);
                    if (wcnt > QS_TZ_GPFS_MAX_DATA) wcnt = QS_TZ_GPFS_MAX_DATA;
                    dm_u32 need = 12u + QS_TZ_MAX_NAME + wcnt;
                    if (need > 1024u && need <= ev.ShmSize) {
                        read_ok = qs_shm_read_all(svc->CbDev, ev.ShmSlot, 1024u, work + 1024u, need - 1024u);
                    }
                }
                dm_u32 wlen = 64u;
                if (read_ok) {
                    if (qs_fp_gpfs_try_dispatch(svc, work, ev.ShmSize, &wlen)) {
                        disp_rc = 0;
                    } else {
                        disp_rc = DadaGpfsDispatch(&svc->MemFs, work, ev.ShmSize);
                        if (disp_rc == 0 && (cmd_id == 0x04u || cmd_id == 0x08u)) {
                            dm_u32 nread = qs_rd32(work + 8u);
                            if (nread <= 500u * 1024u) wlen = 12u + nread;
                        }
                    }
                    if (disp_rc == 0 && qs_shm_write_all(svc->CbDev, ev.ShmSlot, 0u, work, wlen)) {
                        qres = 0;
                    }
                }
            }
        }

        if (svc->CbTotal <= 200u) {
            char cline[160];
            size_t cp = 0;
            qs_append_str(cline, sizeof(cline), &cp, "QTEE_CB #"); qs_append_u32(cline, sizeof(cline), &cp, svc->CbTotal);
            qs_append_str(cline, sizeof(cline), &cp, " lid="); qs_append_u32(cline, sizeof(cline), &cp, ev.ListenerId);
            qs_append_str(cline, sizeof(cline), &cp, " cmd="); qs_append_hex32(cline, sizeof(cline), &cp, cmd_id);
            qs_append_str(cline, sizeof(cline), &cp, " rc="); qs_append_i32(cline, sizeof(cline), &cp, (dm_i32)disp_rc);
            qs_append_str(cline, sizeof(cline), &cp, " qres="); qs_append_i32(cline, sizeof(cline), &cp, qres);
            qs_log(svc, cline);
        }

        DADA_MODEM_QTEE_CB_REPLY rep = { ev.CbId, qres };
        DeviceIoControl(svc->CbDev, DADA_MODEM_QTEE_CB_REPLY_IOCTL, &rep, sizeof(rep), NULL, 0, &got, NULL);
    }

    for (int i = 0; i < QS_FP_MAX_FDS; i++) {
        if (gQsFpFds[i].Used && gQsFpFds[i].Handle != INVALID_HANDLE_VALUE) {
            CloseHandle(gQsFpFds[i].Handle);
        }
        gQsFpFds[i].Used = 0;
        gQsFpFds[i].Append = 0;
        gQsFpFds[i].Handle = INVALID_HANDLE_VALUE;
    }
    for (int i = 0; i < QS_FP_MAX_DIRS; i++) {
        if (gQsFpDirs[i].Used && gQsFpDirs[i].FindHandle != INVALID_HANDLE_VALUE) {
            FindClose(gQsFpDirs[i].FindHandle);
        }
        gQsFpDirs[i].Used = 0;
        gQsFpDirs[i].FirstPending = 0;
        gQsFpDirs[i].FindHandle = INVALID_HANDLE_VALUE;
    }
    VirtualFree(work, 0, MEM_RELEASE);
    return 0;
}

static int qs_invoke(DADA_QTEE_SVC *svc, const DADA_MODEM_QTEE_INVOKE_REQ *req, DADA_MODEM_QTEE_INVOKE_REP *rep) {
    EnterCriticalSection(&svc->CallLock);
    memset(rep, 0, sizeof(*rep));
    DWORD got = 0;
    BOOL ok = DeviceIoControl(svc->CallDev, DADA_MODEM_QTEE_INVOKE_IOCTL,
                              (LPVOID)req, sizeof(*req), rep, sizeof(*rep), &got, NULL);
    LeaveCriticalSection(&svc->CallLock);
    return (ok && rep->NtStatus == 0) ? 1 : 0;
}

int DadaQteeSvcOpenUid(DADA_QTEE_SVC *svc, dm_u32 uid, dm_u32 *obj_id_out, dm_i32 *qtee_res) {
    if (obj_id_out) *obj_id_out = 0;
    if (qtee_res) *qtee_res = -1;
    if (!svc || !svc->ClientEnvId) return 0;

    static DADA_MODEM_QTEE_INVOKE_REQ req;
    static DADA_MODEM_QTEE_INVOKE_REP rep;
    EnterCriticalSection(&svc->CallLock);
    memset(&req, 0, sizeof(req));
    req.ObjId = svc->ClientEnvId;
    req.Op = 0u; /* IClientEnv::open */
    req.NumIb = 1u;
    req.IbLen[0] = 4u;
    memcpy(req.Data, &uid, 4u);
    req.NumOo = 1u;
    DWORD got = 0;
    memset(&rep, 0, sizeof(rep));
    BOOL ok = DeviceIoControl(svc->CallDev, DADA_MODEM_QTEE_INVOKE_IOCTL,
                              &req, sizeof(req), &rep, sizeof(rep), &got, NULL);
    DWORD werr = ok ? 0u : GetLastError();
    dm_i32 qr = rep.QteeResult;
    dm_u32 oid = rep.OutObj[0];
    dm_i32 nt = rep.NtStatus;
    dm_i32 scm = rep.ScmRet;
    dm_u32 rtype = rep.ResponseType;
    dm_u32 cbs = rep.CbCount;
    dm_u32 lcxt = rep.LastCbCxt;
    dm_u32 lop = rep.LastCbOp;
    dm_u32 diag = rep.Reserved;
    LeaveCriticalSection(&svc->CallLock);

    if (!ok || nt != 0 || qr != 0 || oid == 0) {
        char line[256];
        size_t p = 0;
        qs_append_str(line, sizeof(line), &p, "QTEE_OPEN uid="); qs_append_u32(line, sizeof(line), &p, uid);
        qs_append_str(line, sizeof(line), &p, " ok="); qs_append_u32(line, sizeof(line), &p, (dm_u32)ok);
        qs_append_str(line, sizeof(line), &p, " werr="); qs_append_u32(line, sizeof(line), &p, werr);
        qs_append_str(line, sizeof(line), &p, " nt="); qs_append_hex32(line, sizeof(line), &p, (dm_u32)nt);
        qs_append_str(line, sizeof(line), &p, " scm="); qs_append_hex32(line, sizeof(line), &p, (dm_u32)scm);
        qs_append_str(line, sizeof(line), &p, " diag="); qs_append_hex32(line, sizeof(line), &p, diag);
        qs_append_str(line, sizeof(line), &p, " rtype="); qs_append_u32(line, sizeof(line), &p, rtype);
        qs_append_str(line, sizeof(line), &p, " qres="); qs_append_i32(line, sizeof(line), &p, qr);
        qs_append_str(line, sizeof(line), &p, " cbs="); qs_append_u32(line, sizeof(line), &p, cbs);
        qs_append_str(line, sizeof(line), &p, " lc=("); qs_append_hex32(line, sizeof(line), &p, lcxt);
        qs_append_str(line, sizeof(line), &p, ","); qs_append_hex32(line, sizeof(line), &p, lop);
        qs_append_str(line, sizeof(line), &p, ")");
        qs_log(svc, line);
    }

    if (qtee_res) *qtee_res = qr;
    if (obj_id_out) *obj_id_out = oid;
    return (ok && nt == 0 && qr == 0 && oid != 0) ? 1 : 0;
}

void DadaQteeSvcReleaseObj(DADA_QTEE_SVC *svc, dm_u32 obj_id) {
    if (!svc || !obj_id) return;
    DADA_MODEM_QTEE_INVOKE_REQ *req = (DADA_MODEM_QTEE_INVOKE_REQ *)
        VirtualAlloc(NULL, sizeof(*req) + sizeof(DADA_MODEM_QTEE_INVOKE_REP), MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    if (!req) return;
    DADA_MODEM_QTEE_INVOKE_REP *rep = (DADA_MODEM_QTEE_INVOKE_REP *)(req + 1);
    req->ObjId = obj_id;
    req->Op = 0xFFFFu; /* RELEASE */
    (void)qs_invoke(svc, req, rep);
    VirtualFree(req, 0, MEM_RELEASE);
}

int DadaQteeSvcInvokeObj(
    DADA_QTEE_SVC *svc,
    dm_u32 obj_id,
    dm_u32 op,
    const dm_u8 *in_data,
    dm_u32 in_len,
    dm_u8 *out_data,
    dm_u32 out_cap,
    dm_u32 *out_len,
    dm_i32 *qtee_res)
{
    if (out_len) *out_len = 0;
    if (qtee_res) *qtee_res = -1;
    if (!svc || !obj_id) return 0;
    if (in_len > DADA_MODEM_QTEE_MAX_DATA || out_cap > DADA_MODEM_QTEE_MAX_DATA) return 0;

    DADA_MODEM_QTEE_INVOKE_REQ *req = (DADA_MODEM_QTEE_INVOKE_REQ *)
        VirtualAlloc(NULL, sizeof(*req) + sizeof(DADA_MODEM_QTEE_INVOKE_REP), MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    if (!req) return 0;
    DADA_MODEM_QTEE_INVOKE_REP *rep = (DADA_MODEM_QTEE_INVOKE_REP *)(req + 1);
    req->ObjId = obj_id;
    req->Op = op;
    if (in_data && in_len > 0) {
        req->NumIb = 1u;
        req->IbLen[0] = in_len;
        memcpy(req->Data, in_data, in_len);
    }
    if (out_data && out_cap > 0) {
        req->NumOb = 1u;
        req->ObMaxLen[0] = out_cap;
    }

    int ok = qs_invoke(svc, req, rep);
    dm_i32 qr = rep->QteeResult;
    dm_u32 ob0 = rep->ObLen[0];
    if (ok && qr == 0 && out_data && ob0 > 0) {
        if (ob0 > out_cap) ob0 = out_cap;
        memcpy(out_data, rep->Data, ob0);
    }
    VirtualFree(req, 0, MEM_RELEASE);
    if (qtee_res) *qtee_res = qr;
    if (out_len) *out_len = (ok && qr == 0) ? ob0 : 0u;
    return (ok && qr == 0) ? 1 : 0;
}

int DadaQteeSvcInvokePfm(
    DADA_QTEE_SVC *svc,
    dm_u32 op,
    const dm_u8 *in_data,
    dm_u32 in_len,
    dm_u8 *out_data,
    dm_u32 out_cap,
    dm_u32 *out_len,
    dm_i32 *qtee_res)
{
    if (out_len) *out_len = 0;
    if (qtee_res) *qtee_res = -1;
    if (!svc || !svc->Started) return 0;
    if (in_len > DADA_MODEM_QTEE_MAX_DATA || out_cap > DADA_MODEM_QTEE_MAX_DATA) return 0;

    dm_u32 pfm_obj = 0;
    dm_i32 open_res = 0;
    if (!DadaQteeSvcOpenUid(svc, DADA_QTEE_UID_PFM, &pfm_obj, &open_res)) {
        char oline[128];
        size_t op_pos = 0;
        qs_append_str(oline, sizeof(oline), &op_pos, "QTEE_OPEN119_FAIL res=");
        qs_append_i32(oline, sizeof(oline), &op_pos, open_res);
        qs_log(svc, oline);
        if (qtee_res) *qtee_res = open_res;
        return 0;
    }

    DADA_MODEM_QTEE_INVOKE_REQ *req = (DADA_MODEM_QTEE_INVOKE_REQ *)
        VirtualAlloc(NULL, sizeof(*req) + sizeof(DADA_MODEM_QTEE_INVOKE_REP), MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    if (!req) {
        DadaQteeSvcReleaseObj(svc, pfm_obj);
        return 0;
    }
    DADA_MODEM_QTEE_INVOKE_REP *rep = (DADA_MODEM_QTEE_INVOKE_REP *)(req + 1);
    req->ObjId = pfm_obj;
    req->Op = op;
    if (in_data && in_len > 0) {
        req->NumIb = 1u;
        req->IbLen[0] = in_len;
        memcpy(req->Data, in_data, in_len);
    }
    if (out_data && out_cap > 0) {
        req->NumOb = 1u;
        req->ObMaxLen[0] = out_cap;
    }

    int ok = qs_invoke(svc, req, rep);
    dm_i32 qr = rep->QteeResult;
    dm_u32 ob0 = rep->ObLen[0];
    {
        char line[256];
        size_t p = 0;
        qs_append_str(line, sizeof(line), &p, "QTEE_PFM op="); qs_append_u32(line, sizeof(line), &p, op);
        qs_append_str(line, sizeof(line), &p, " obj="); qs_append_u32(line, sizeof(line), &p, pfm_obj);
        qs_append_str(line, sizeof(line), &p, " ok="); qs_append_u32(line, sizeof(line), &p, (dm_u32)ok);
        qs_append_str(line, sizeof(line), &p, " scm="); qs_append_hex32(line, sizeof(line), &p, (dm_u32)rep->ScmRet);
        qs_append_str(line, sizeof(line), &p, " diag="); qs_append_hex32(line, sizeof(line), &p, rep->Reserved);
        qs_append_str(line, sizeof(line), &p, " rtype="); qs_append_u32(line, sizeof(line), &p, rep->ResponseType);
        qs_append_str(line, sizeof(line), &p, " qres="); qs_append_i32(line, sizeof(line), &p, qr);
        qs_append_str(line, sizeof(line), &p, " ob0="); qs_append_u32(line, sizeof(line), &p, ob0);
        qs_append_str(line, sizeof(line), &p, " cbs="); qs_append_u32(line, sizeof(line), &p, rep->CbCount);
        qs_append_str(line, sizeof(line), &p, " lastCb=("); qs_append_hex32(line, sizeof(line), &p, rep->LastCbCxt);
        qs_append_str(line, sizeof(line), &p, ","); qs_append_hex32(line, sizeof(line), &p, rep->LastCbOp);
        qs_append_str(line, sizeof(line), &p, ","); qs_append_hex32(line, sizeof(line), &p, rep->LastCbCounts);
        qs_append_str(line, sizeof(line), &p, ","); qs_append_i32(line, sizeof(line), &p, rep->LastCbResult);
        qs_append_str(line, sizeof(line), &p, ")");
        qs_log(svc, line);
    }
    if (ok && qr == 0 && out_data && ob0 > 0) {
        if (ob0 > out_cap) ob0 = out_cap;
        memcpy(out_data, rep->Data, ob0);
    }
    VirtualFree(req, 0, MEM_RELEASE);
    DadaQteeSvcReleaseObj(svc, pfm_obj);

    if (qtee_res) *qtee_res = qr;
    if (out_len) *out_len = (ok && qr == 0) ? ob0 : 0u;
    return (ok && qr == 0) ? 1 : 0;
}

static dm_u32 qs_register_one_listener(DADA_QTEE_SVC *svc, dm_u32 reg_obj, dm_u32 listener_id, dm_u32 shm_size, dm_u32 *slot_out) {
    DADA_MODEM_QTEE_LISTENER_REQ lreq = { listener_id, shm_size };
    DADA_MODEM_QTEE_LISTENER_REP lrep;
    memset(&lrep, 0, sizeof(lrep));
    DWORD got = 0;
    if (!DeviceIoControl(svc->CallDev, DADA_MODEM_QTEE_LISTENER_IOCTL,
                         &lreq, sizeof(lreq), &lrep, sizeof(lrep), &got, NULL) ||
        lrep.NtStatus != 0) {
        return 0xFFFFFFFFu;
    }
    if (slot_out) *slot_out = lrep.ShmSlot;
    if (lrep.Reserved == 1u) {
        char rline[128];
        size_t rp = 0;
        qs_append_str(rline, sizeof(rline), &rp, "QTEE_REG lid="); qs_append_u32(rline, sizeof(rline), &rp, listener_id);
        qs_append_str(rline, sizeof(rline), &rp, " reused=1 slot="); qs_append_u32(rline, sizeof(rline), &rp, lrep.ShmSlot);
        qs_log(svc, rline);
        return 0u;
    }

    DADA_MODEM_QTEE_INVOKE_REQ *req = (DADA_MODEM_QTEE_INVOKE_REQ *)
        VirtualAlloc(NULL, sizeof(*req) + sizeof(DADA_MODEM_QTEE_INVOKE_REP), MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    if (!req) return 0xFFFFFFFEu;
    DADA_MODEM_QTEE_INVOKE_REP *rep = (DADA_MODEM_QTEE_INVOKE_REP *)(req + 1);
    req->ObjId = reg_obj;
    req->Op = 0u; /* IRegisterListenerCBO::register */
    req->NumIb = 1u;
    req->IbLen[0] = 4u;
    memcpy(req->Data, &listener_id, 4u);
    req->NumIo = 2u;
    req->InObj[0] = lrep.CboObjId;
    req->InObj[1] = lrep.MemObjId;

    int ok = qs_invoke(svc, req, rep);
    dm_u32 res = ok ? (dm_u32)rep->QteeResult : 0xFFFFFFFDu;

    char line[256];
    size_t p = 0;
    qs_append_str(line, sizeof(line), &p, "QTEE_REG lid="); qs_append_u32(line, sizeof(line), &p, listener_id);
    qs_append_str(line, sizeof(line), &p, " cbo="); qs_append_hex32(line, sizeof(line), &p, lrep.CboObjId);
    qs_append_str(line, sizeof(line), &p, " mem="); qs_append_hex32(line, sizeof(line), &p, lrep.MemObjId);
    qs_append_str(line, sizeof(line), &p, " scm="); qs_append_hex32(line, sizeof(line), &p, (dm_u32)rep->ScmRet);
    qs_append_str(line, sizeof(line), &p, " diag="); qs_append_hex32(line, sizeof(line), &p, rep->Reserved);
    qs_append_str(line, sizeof(line), &p, " res="); qs_append_i32(line, sizeof(line), &p, (dm_i32)res);
    qs_append_str(line, sizeof(line), &p, " cbs="); qs_append_u32(line, sizeof(line), &p, rep->CbCount);
    qs_append_str(line, sizeof(line), &p, " lastCb=("); qs_append_hex32(line, sizeof(line), &p, rep->LastCbCxt);
    qs_append_str(line, sizeof(line), &p, ","); qs_append_hex32(line, sizeof(line), &p, rep->LastCbOp);
    qs_append_str(line, sizeof(line), &p, ","); qs_append_hex32(line, sizeof(line), &p, rep->LastCbCounts);
    qs_append_str(line, sizeof(line), &p, ","); qs_append_i32(line, sizeof(line), &p, rep->LastCbResult);
    qs_append_str(line, sizeof(line), &p, ")");
    qs_log(svc, line);

    VirtualFree(req, 0, MEM_RELEASE);
    return res;
}

int DadaQteeSvcStart(DADA_QTEE_SVC *svc, const WCHAR *pfm_dir, HANDLE stop_event, DADA_QTEE_LOG_FN log_fn) {
    memset(svc, 0, sizeof(*svc));
    svc->CallDev = INVALID_HANDLE_VALUE;
    svc->CbDev = INVALID_HANDLE_VALUE;
    svc->DiskDev = INVALID_HANDLE_VALUE;
    svc->StopEvent = stop_event;
    svc->LogFn = log_fn;
    InitializeCriticalSection(&svc->CallLock);
    svc->LockInit = 1;

    svc->CallDev = CreateFileW(L"\\\\.\\DadaModem", GENERIC_READ | GENERIC_WRITE,
                               FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    svc->CbDev = CreateFileW(L"\\\\.\\DadaModem", GENERIC_READ | GENERIC_WRITE,
                             FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (svc->CallDev == INVALID_HANDLE_VALUE || svc->CbDev == INVALID_HANDLE_VALUE) {
        qs_log(svc, "QTEE_SVC failed to open \\\\.\\DadaModem");
        return 0;
    }

    int disk_ok = qs_open_rpmb_disk(svc);
    int pfm_ok = qs_load_pfm_dir(svc, pfm_dir);
    qs_seed_fp_persist_from_pkg(svc);

    DADA_MODEM_QTEE_INFO qi;
    memset(&qi, 0, sizeof(qi));
    DWORD got = 0;
    if (!DeviceIoControl(svc->CallDev, DADA_MODEM_QTEE_INIT_IOCTL, NULL, 0, &qi, sizeof(qi), &got, NULL) || !qi.Ready) {
        char iline[256];
        size_t ip = 0;
        qs_append_str(iline, sizeof(iline), &ip, "QTEE_INIT_FAIL step="); qs_append_u32(iline, sizeof(iline), &ip, qi.LastStep);
        qs_append_str(iline, sizeof(iline), &ip, " nt="); qs_append_hex32(iline, sizeof(iline), &ip, (dm_u32)qi.LastNtStatus);
        qs_append_str(iline, sizeof(iline), &ip, " scm="); qs_append_hex32(iline, sizeof(iline), &ip, (dm_u32)qi.LastScmRet);
        qs_append_str(iline, sizeof(iline), &ip, " qres="); qs_append_i32(iline, sizeof(iline), &ip, qi.LastQteeResult);
        qs_append_str(iline, sizeof(iline), &ip, " diag="); qs_append_hex32(iline, sizeof(iline), &ip, qi.Reserved);
        qs_log(svc, iline);
        return 0;
    }
    svc->ClientEnvId = qi.ClientEnvId;
    svc->QteeVersion = qi.QteeVersion;
    svc->ShmBridgeEnabled = qi.ShmBridgeEnabled;

    /* Start listener worker thread BEFORE registering listeners so any callback is serviced immediately */
    svc->Thread = CreateThread(NULL, 0, qtee_listener_thread, svc, 0, NULL);
    if (!svc->Thread) {
        qs_log(svc, "QTEE_SVC CreateThread failed");
        return 0;
    }

    dm_u32 reg_obj = 0;
    dm_i32 open_res = 0;
    int open87_ok = DadaQteeSvcOpenUid(svc, DADA_QTEE_UID_REG_LISTENER_CBO, &reg_obj, &open_res);
    {
        char oline[128];
        size_t op = 0;
        qs_append_str(oline, sizeof(oline), &op, "QTEE_OPEN87 ok="); qs_append_u32(oline, sizeof(oline), &op, (dm_u32)open87_ok);
        qs_append_str(oline, sizeof(oline), &op, " obj="); qs_append_u32(oline, sizeof(oline), &op, reg_obj);
        qs_append_str(oline, sizeof(oline), &op, " res="); qs_append_i32(oline, sizeof(oline), &op, open_res);
        qs_log(svc, oline);
    }
    if (open87_ok) {
        /* Keep reg_obj alive! Releasing CRegisterListenerCBO immediately unregisters all listeners in QTEE. */
        svc->RegFsRes = qs_register_one_listener(svc, reg_obj, DADA_QTEE_LISTENER_FS, DADA_QTEE_SHM_SIZE_FS, &svc->SlotFs);
        svc->RegGpfsRes = qs_register_one_listener(svc, reg_obj, DADA_QTEE_LISTENER_GPFS, DADA_QTEE_SHM_SIZE_GPFS, &svc->SlotGpfs);
        svc->RegRpmbRes = qs_register_one_listener(svc, reg_obj, DADA_QTEE_LISTENER_RPMB, DADA_QTEE_SHM_SIZE_RPMB, &svc->SlotRpmb);
        svc->RegTimeRes = qs_register_one_listener(svc, reg_obj, DADA_QTEE_LISTENER_TIME, DADA_QTEE_SHM_SIZE_TIME, &svc->SlotTime);
    } else {
        svc->RegRpmbRes = (dm_u32)open_res;
        svc->RegFsRes = (dm_u32)open_res;
        svc->RegGpfsRes = (dm_u32)open_res;
        svc->RegTimeRes = (dm_u32)open_res;
    }

    svc->Started = 1;

    /* Warm-up IPFM (uid=119) once RPMB (8192) & FS (10) are registered */
    static dm_u8 pfm_buf[2048];
    if (svc->RegRpmbRes == 0u && svc->RegFsRes == 0u) {
        (void)DadaQteeSvcInvokePfm(svc, 5u, NULL, 0u, pfm_buf, 1024u, &svc->WarmupOp5Bytes, &svc->WarmupOp5Res);
        (void)DadaQteeSvcInvokePfm(svc, 6u, NULL, 0u, pfm_buf, 1024u, &svc->WarmupOp6Bytes, &svc->WarmupOp6Res);
    } else {
        svc->WarmupOp5Res = -96;
        svc->WarmupOp6Res = -96;
        qs_log(svc, "QTEE_PFM_SKIPPED listeners not all registered");
    }

    /* Extract first CBOR byte-string serial from op=6 array if present (major type 4 array, then major type 2 bstr) */
    if (svc->WarmupOp6Res == 0 && svc->WarmupOp6Bytes >= 4u && (pfm_buf[0] & 0xE0u) == 0x80u) {
        dm_u32 off = 1u;
        if ((pfm_buf[0] & 0x1Fu) == 24u) off = 2u;
        if (off < svc->WarmupOp6Bytes && (pfm_buf[off] & 0xE0u) == 0x40u) {
            dm_u32 slen = pfm_buf[off] & 0x1Fu;
            off++;
            if (slen == 24u && off < svc->WarmupOp6Bytes) { slen = pfm_buf[off++]; }
            if (slen > 0 && slen <= 64u && off + slen <= svc->WarmupOp6Bytes) {
                dm_u8 serial_in[64];
                memcpy(serial_in, pfm_buf + off, slen);
                (void)DadaQteeSvcInvokePfm(svc, 2u, serial_in, slen, pfm_buf, 2048u, &svc->WarmupOp2Bytes, &svc->WarmupOp2Res);
            }
        }
    }

    char line[256];
    size_t p = 0;
    qs_append_str(line, sizeof(line), &p, "QTEE_READY disk="); qs_append_u32(line, sizeof(line), &p, (dm_u32)disk_ok);
    qs_append_str(line, sizeof(line), &p, " pfmFiles="); qs_append_u32(line, sizeof(line), &p, svc->MemFs.FileCount);
    qs_append_str(line, sizeof(line), &p, " pfmOk="); qs_append_u32(line, sizeof(line), &p, (dm_u32)pfm_ok);
    qs_append_str(line, sizeof(line), &p, " reg=(");
    qs_append_u32(line, sizeof(line), &p, svc->RegRpmbRes); qs_append_str(line, sizeof(line), &p, ",");
    qs_append_u32(line, sizeof(line), &p, svc->RegFsRes); qs_append_str(line, sizeof(line), &p, ",");
    qs_append_u32(line, sizeof(line), &p, svc->RegGpfsRes); qs_append_str(line, sizeof(line), &p, ")");
    qs_append_str(line, sizeof(line), &p, " op5=("); qs_append_i32(line, sizeof(line), &p, svc->WarmupOp5Res);
    qs_append_str(line, sizeof(line), &p, ","); qs_append_u32(line, sizeof(line), &p, svc->WarmupOp5Bytes);
    qs_append_str(line, sizeof(line), &p, ") op6=("); qs_append_i32(line, sizeof(line), &p, svc->WarmupOp6Res);
    qs_append_str(line, sizeof(line), &p, ","); qs_append_u32(line, sizeof(line), &p, svc->WarmupOp6Bytes);
    qs_append_str(line, sizeof(line), &p, ") op2=("); qs_append_i32(line, sizeof(line), &p, svc->WarmupOp2Res);
    qs_append_str(line, sizeof(line), &p, ","); qs_append_u32(line, sizeof(line), &p, svc->WarmupOp2Bytes);
    qs_append_str(line, sizeof(line), &p, ") cbs="); qs_append_u32(line, sizeof(line), &p, svc->CbTotal);
    qs_append_str(line, sizeof(line), &p, " rpmbRd="); qs_append_u32(line, sizeof(line), &p, svc->RpmbStats.ReadCalls);
    qs_append_str(line, sizeof(line), &p, " fs="); qs_append_u32(line, sizeof(line), &p, svc->MemFs.FsCalls);
    qs_append_str(line, sizeof(line), &p, " gpfs="); qs_append_u32(line, sizeof(line), &p, svc->MemFs.GpfsCalls);
    qs_log(svc, line);
    return 1;
}

void DadaQteeSvcStop(DADA_QTEE_SVC *svc) {
    if (!svc) return;
    svc->Started = 0;
    if (svc->Thread) {
        WaitForSingleObject(svc->Thread, 3000);
        CloseHandle(svc->Thread);
        svc->Thread = NULL;
    }
    if (svc->DiskDev != INVALID_HANDLE_VALUE) { CloseHandle(svc->DiskDev); svc->DiskDev = INVALID_HANDLE_VALUE; }
    if (svc->CbDev != INVALID_HANDLE_VALUE) { CloseHandle(svc->CbDev); svc->CbDev = INVALID_HANDLE_VALUE; }
    if (svc->CallDev != INVALID_HANDLE_VALUE) { CloseHandle(svc->CallDev); svc->CallDev = INVALID_HANDLE_VALUE; }
    if (svc->MemFsArena) { VirtualFree(svc->MemFsArena, 0, MEM_RELEASE); svc->MemFsArena = NULL; }
}

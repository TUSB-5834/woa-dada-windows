/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <windows.h>
#include <winioctl.h>
#include <string.h>
#include "abi.h"
#include "als_cal.h"
#include "vfs_core.h"

/* Freestanding C17 Win32 service + console daemon for Xiaomi 15 ADSP FastRPC sensor VFS.
 * Serves read-only sensor configs from %ProgramData%\Dada\Sensors\ro and confines all
 * DSP registry writes (/mnt/vendor/persist/sensors, /persist/sensors) to %ProgramData%\Dada\Sensors\rw. */

typedef struct {
    int Used;
    int IsSynthetic;
    const char *SynthData;
    ds_u32 SynthLen;
    ds_u32 SynthPos;
    ds_u32 SynthStatSize;
    HANDLE Handle;
} WIN_FILE_SLOT;

typedef struct {
    int Used;
    HANDLE Find;
    WIN32_FIND_DATAW Entry;
    int Valid;
} WIN_DIR_SLOT;

typedef struct {
    WCHAR RoRoot[MAX_PATH];
    WCHAR RwRoot[MAX_PATH];
    WIN_FILE_SLOT Files[DADA_VFS_MAX_FILES];
    WIN_DIR_SLOT Dirs[DADA_VFS_MAX_DIRS];
} WIN_VFS_STATE;

static HANDLE gStopEvent = NULL;
static HANDLE gDeviceHandle = INVALID_HANDLE_VALUE;
static HANDLE gAudioDevHandle = INVALID_HANDLE_VALUE;
static SERVICE_STATUS_HANDLE gSvcStatusHandle = NULL;
static SERVICE_STATUS gSvcStatus = { SERVICE_WIN32_OWN_PROCESS, 0, 0, 0, 0, 0, 0 };

static void audiopd_log(const char *msg) {
    HANDLE h = CreateFileW(L"C:\\ProgramData\\Dada\\Sensors\\rw\\audiopd-log.txt",
                           FILE_APPEND_DATA, FILE_SHARE_READ | FILE_SHARE_WRITE,
                           NULL, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h != INVALID_HANDLE_VALUE) {
        DWORD wr = 0;
        WriteFile(h, msg, (DWORD)strlen(msg), &wr, NULL);
        WriteFile(h, "\r\n", 2, &wr, NULL);
        CloseHandle(h);
    }
}

static void audiopd_log_kv(const char *tag, LONG v0, LONG v1, ULONG v2) {
    char buf[192];
    size_t n = 0;
    const char *p = tag;
    while (*p && n + 1 < sizeof(buf)) buf[n++] = *p++;
    const LONG vals[3] = { v0, v1, (LONG)v2 };
    const char *labels[3] = { " v0=", " v1=", " v2=" };
    for (int k = 0; k < 3; k++) {
        p = labels[k];
        while (*p && n + 1 < sizeof(buf)) buf[n++] = *p++;
        LONG x = vals[k];
        if (x < 0 && n + 1 < sizeof(buf)) { buf[n++] = '-'; x = -x; }
        char tmp[16];
        int tn = 0;
        ULONG u = (ULONG)x;
        if (u == 0u) tmp[tn++] = '0';
        else while (u > 0u) { tmp[tn++] = (char)('0' + (u % 10u)); u /= 10u; }
        while (tn > 0 && n + 1 < sizeof(buf)) buf[n++] = tmp[--tn];
    }
    buf[n] = '\0';
    audiopd_log(buf);
}

static size_t c_strlen(const char *s) {
    size_t n = 0;
    while (s[n]) n++;
    return n;
}

static size_t w_strlen(const WCHAR *s) {
    size_t n = 0;
    while (s[n]) n++;
    return n;
}

static int w_equals(const WCHAR *a, const WCHAR *b) {
    while (*a && *a == *b) { a++; b++; }
    return *a == *b;
}

static int build_win_path(const WCHAR *root, const char *rel, WCHAR *out, size_t cap) {
    size_t rlen = w_strlen(root);
    if (rlen + 2 >= cap) return DADA_VFS_ERANGE;
    for (size_t i = 0; i < rlen; i++) out[i] = root[i];
    size_t pos = rlen;
    if (rel[0] != '\0') {
        if (pos > 0 && out[pos - 1] != L'\\') out[pos++] = L'\\';
        for (size_t i = 0; rel[i] != '\0'; i++) {
            if (pos + 1 >= cap) return DADA_VFS_ERANGE;
            out[pos++] = rel[i] == '/' ? L'\\' : (WCHAR)(unsigned char)rel[i];
        }
    }
    out[pos] = 0;
    return DADA_VFS_OK;
}

static void ensure_parent_dirs(const WCHAR *full_path) {
    WCHAR tmp[MAX_PATH];
    size_t n = w_strlen(full_path);
    if (n >= MAX_PATH) return;
    for (size_t i = 0; i <= n; i++) tmp[i] = full_path[i];
    for (size_t i = 3; i < n; i++) {
        if (tmp[i] == L'\\') {
            tmp[i] = 0;
            CreateDirectoryW(tmp, NULL);
            tmp[i] = L'\\';
        }
    }
}

static void ensure_dir_tree(const WCHAR *dir_path) {
    WCHAR tmp[MAX_PATH];
    size_t n = w_strlen(dir_path);
    if (n + 2 >= MAX_PATH) return;
    for (size_t i = 0; i < n; i++) tmp[i] = dir_path[i];
    tmp[n] = L'\\';
    tmp[n + 1] = L'x';
    tmp[n + 2] = 0;
    ensure_parent_dirs(tmp);
}

static int copy_seed_if_missing(const WCHAR *ro_seed, const WCHAR *rw_target) {
    if (GetFileAttributesW(rw_target) != INVALID_FILE_ATTRIBUTES) return 1;
    DWORD attr = GetFileAttributesW(ro_seed);
    if (attr == INVALID_FILE_ATTRIBUTES || (attr & FILE_ATTRIBUTE_DIRECTORY)) return 0;
    ensure_parent_dirs(rw_target);
    return CopyFileW(ro_seed, rw_target, TRUE) != FALSE;
}

static int win_open(void *cookie, const char *dsp_path, const char *mode, ds_u32 *fd_out) {
    WIN_VFS_STATE *st = (WIN_VFS_STATE *)cookie;
    if (!mode || !mode[0]) return DADA_VFS_EINVAL;
    int plus = 0;
    for (size_t i = 0; mode[i]; i++) if (mode[i] == '+') plus = 1;
    int write_req = (mode[0] == 'w' || mode[0] == 'a' || plus);

    DADA_VFS_RESOLVED res;
    int rc = DadaVfsResolvePath(dsp_path, write_req, &res);
    if (rc != DADA_VFS_OK) return rc;

    ds_u32 slot = 0;
    for (ds_u32 i = 1; i < DADA_VFS_MAX_FILES; i++) {
        if (!st->Files[i].Used) { slot = i; break; }
    }
    if (!slot) return DADA_VFS_EMFILE;

    WCHAR full[MAX_PATH];
    if (res.Domain == DADA_VFS_DOMAIN_RW) {
        if (build_win_path(st->RwRoot, res.RelPath, full, MAX_PATH) != DADA_VFS_OK) return DADA_VFS_ERANGE;
        if (mode[0] == 'r') {
            /* Seed from ro/mnt/vendor/<RelPath> if not yet written to rw/. */
            WCHAR seed_rel[MAX_PATH + 16];
            char ro_rel[DADA_VFS_MAX_PATH];
            const char *pfx = "mnt/vendor/";
            size_t pl = c_strlen(pfx), rl = c_strlen(res.RelPath);
            if (pl + rl < sizeof(ro_rel)) {
                memcpy(ro_rel, pfx, pl);
                memcpy(ro_rel + pl, res.RelPath, rl + 1);
                if (build_win_path(st->RoRoot, ro_rel, seed_rel, MAX_PATH) == DADA_VFS_OK) {
                    if (plus) copy_seed_if_missing(seed_rel, full);
                    else if (GetFileAttributesW(full) == INVALID_FILE_ATTRIBUTES &&
                             GetFileAttributesW(seed_rel) != INVALID_FILE_ATTRIBUTES) {
                        for (size_t i = 0; i <= w_strlen(seed_rel); i++) full[i] = seed_rel[i];
                    }
                }
            }
        } else {
            ensure_parent_dirs(full);
        }
    } else {
        if (build_win_path(st->RoRoot, res.RelPath, full, MAX_PATH) != DADA_VFS_OK) return DADA_VFS_ERANGE;
        if (res.Domain == DADA_VFS_DOMAIN_SYS && GetFileAttributesW(full) == INVALID_FILE_ATTRIBUTES) {
            const char *synth = NULL;
            ds_u32 slen = 0, sstat = 0;
            if (DadaVfsLookupSyntheticSysfs(res.RelPath, &synth, &slen, &sstat) == DADA_VFS_OK) {
                st->Files[slot].Used = 1;
                st->Files[slot].IsSynthetic = 1;
                st->Files[slot].SynthData = synth;
                st->Files[slot].SynthLen = slen;
                st->Files[slot].SynthPos = 0;
                st->Files[slot].SynthStatSize = sstat;
                st->Files[slot].Handle = INVALID_HANDLE_VALUE;
                *fd_out = slot;
                return DADA_VFS_OK;
            }
        }
    }

    DWORD access = GENERIC_READ;
    DWORD disp = OPEN_EXISTING;
    if (mode[0] == 'r') {
        access = plus ? (GENERIC_READ | GENERIC_WRITE) : GENERIC_READ;
        disp = OPEN_EXISTING;
    } else if (mode[0] == 'w') {
        access = plus ? (GENERIC_READ | GENERIC_WRITE) : GENERIC_WRITE;
        disp = CREATE_ALWAYS;
    } else if (mode[0] == 'a') {
        access = plus ? (GENERIC_READ | GENERIC_WRITE) : GENERIC_WRITE;
        disp = OPEN_ALWAYS;
    } else {
        return DADA_VFS_EINVAL;
    }

    HANDLE h = CreateFileW(full, access, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                           NULL, disp, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h == INVALID_HANDLE_VALUE) {
        DWORD err = GetLastError();
        return (err == ERROR_FILE_NOT_FOUND || err == ERROR_PATH_NOT_FOUND) ? DADA_VFS_ENOENT : DADA_VFS_EACCES;
    }
    if (mode[0] == 'a') {
        LARGE_INTEGER zero = { .QuadPart = 0 };
        SetFilePointerEx(h, zero, NULL, FILE_END);
    }
    st->Files[slot].Used = 1;
    st->Files[slot].IsSynthetic = 0;
    st->Files[slot].Handle = h;
    *fd_out = slot;
    return DADA_VFS_OK;
}

static int win_close(void *cookie, ds_u32 fd) {
    WIN_VFS_STATE *st = (WIN_VFS_STATE *)cookie;
    if (!fd || fd >= DADA_VFS_MAX_FILES || !st->Files[fd].Used) return DADA_VFS_EBADF;
    if (!st->Files[fd].IsSynthetic && st->Files[fd].Handle != INVALID_HANDLE_VALUE) {
        CloseHandle(st->Files[fd].Handle);
    }
    memset(&st->Files[fd], 0, sizeof(st->Files[fd]));
    st->Files[fd].Handle = INVALID_HANDLE_VALUE;
    return DADA_VFS_OK;
}

static int win_flush(void *cookie, ds_u32 fd) {
    WIN_VFS_STATE *st = (WIN_VFS_STATE *)cookie;
    if (!fd || fd >= DADA_VFS_MAX_FILES || !st->Files[fd].Used) return DADA_VFS_EBADF;
    if (!st->Files[fd].IsSynthetic) FlushFileBuffers(st->Files[fd].Handle);
    return DADA_VFS_OK;
}

static int win_read(void *cookie, ds_u32 fd, ds_u8 *buf, ds_u32 len, ds_u32 *read_out, ds_u32 *eof_out) {
    WIN_VFS_STATE *st = (WIN_VFS_STATE *)cookie;
    if (!fd || fd >= DADA_VFS_MAX_FILES || !st->Files[fd].Used) return DADA_VFS_EBADF;
    WIN_FILE_SLOT *f = &st->Files[fd];
    if (f->IsSynthetic) {
        ds_u32 rem = f->SynthPos < f->SynthLen ? (f->SynthLen - f->SynthPos) : 0;
        ds_u32 n = len < rem ? len : rem;
        if (n) memcpy(buf, f->SynthData + f->SynthPos, n);
        f->SynthPos += n;
        *read_out = n;
        *eof_out = f->SynthPos >= f->SynthLen ? 1u : 0u;
        return DADA_VFS_OK;
    }
    DWORD got = 0;
    if (!ReadFile(f->Handle, buf, len, &got, NULL)) return DADA_VFS_EIO;
    *read_out = got;
    *eof_out = (len > 0 && got < len) ? 1u : 0u;
    return DADA_VFS_OK;
}

static int win_write(void *cookie, ds_u32 fd, const ds_u8 *buf, ds_u32 len, ds_u32 *written_out) {
    WIN_VFS_STATE *st = (WIN_VFS_STATE *)cookie;
    if (!fd || fd >= DADA_VFS_MAX_FILES || !st->Files[fd].Used) return DADA_VFS_EBADF;
    WIN_FILE_SLOT *f = &st->Files[fd];
    if (f->IsSynthetic) return DADA_VFS_EROFS;
    DWORD done = 0;
    if (!WriteFile(f->Handle, buf, len, &done, NULL)) return DADA_VFS_EIO;
    *written_out = done;
    return DADA_VFS_OK;
}

static int win_seek(void *cookie, ds_u32 fd, ds_i64 offset, int whence) {
    WIN_VFS_STATE *st = (WIN_VFS_STATE *)cookie;
    if (!fd || fd >= DADA_VFS_MAX_FILES || !st->Files[fd].Used) return DADA_VFS_EBADF;
    WIN_FILE_SLOT *f = &st->Files[fd];
    if (f->IsSynthetic) {
        ds_i64 base = whence == 0 ? 0 : whence == 1 ? (ds_i64)f->SynthPos : (ds_i64)f->SynthLen;
        ds_i64 next = base + offset;
        if (next < 0 || next > 0x7fffffffLL) return DADA_VFS_EINVAL;
        f->SynthPos = (ds_u32)next;
        return DADA_VFS_OK;
    }
    DWORD move = whence == 0 ? FILE_BEGIN : whence == 1 ? FILE_CURRENT : whence == 2 ? FILE_END : 0xffffffffu;
    if (move == 0xffffffffu) return DADA_VFS_EINVAL;
    LARGE_INTEGER dist;
    dist.QuadPart = offset;
    return SetFilePointerEx(f->Handle, dist, NULL, move) ? DADA_VFS_OK : DADA_VFS_EINVAL;
}

static int win_tell(void *cookie, ds_u32 fd, ds_i64 *pos_out) {
    WIN_VFS_STATE *st = (WIN_VFS_STATE *)cookie;
    if (!fd || fd >= DADA_VFS_MAX_FILES || !st->Files[fd].Used) return DADA_VFS_EBADF;
    WIN_FILE_SLOT *f = &st->Files[fd];
    if (f->IsSynthetic) { *pos_out = f->SynthPos; return DADA_VFS_OK; }
    LARGE_INTEGER zero = { .QuadPart = 0 }, cur = { .QuadPart = 0 };
    if (!SetFilePointerEx(f->Handle, zero, &cur, FILE_CURRENT)) return DADA_VFS_EIO;
    *pos_out = cur.QuadPart;
    return DADA_VFS_OK;
}

static int win_size(void *cookie, ds_u32 fd, ds_u64 *size_out) {
    WIN_VFS_STATE *st = (WIN_VFS_STATE *)cookie;
    if (!fd || fd >= DADA_VFS_MAX_FILES || !st->Files[fd].Used) return DADA_VFS_EBADF;
    WIN_FILE_SLOT *f = &st->Files[fd];
    if (f->IsSynthetic) { *size_out = f->SynthLen; return DADA_VFS_OK; }
    LARGE_INTEGER sz = { .QuadPart = 0 };
    if (!GetFileSizeEx(f->Handle, &sz)) return DADA_VFS_EIO;
    *size_out = (ds_u64)sz.QuadPart;
    return DADA_VFS_OK;
}

static int resolve_existing_win_path(WIN_VFS_STATE *st, const DADA_VFS_RESOLVED *res, WCHAR *full) {
    if (res->Domain == DADA_VFS_DOMAIN_RW) {
        if (build_win_path(st->RwRoot, res->RelPath, full, MAX_PATH) != DADA_VFS_OK) return DADA_VFS_ERANGE;
        if (GetFileAttributesW(full) != INVALID_FILE_ATTRIBUTES) return DADA_VFS_OK;
        char ro_rel[DADA_VFS_MAX_PATH];
        const char *pfx = "mnt/vendor/";
        size_t pl = c_strlen(pfx), rl = c_strlen(res->RelPath);
        if (pl + rl < sizeof(ro_rel)) {
            memcpy(ro_rel, pfx, pl);
            memcpy(ro_rel + pl, res->RelPath, rl + 1);
            WCHAR seed[MAX_PATH];
            if (build_win_path(st->RoRoot, ro_rel, seed, MAX_PATH) == DADA_VFS_OK &&
                GetFileAttributesW(seed) != INVALID_FILE_ATTRIBUTES) {
                for (size_t i = 0; i <= w_strlen(seed); i++) full[i] = seed[i];
                return DADA_VFS_OK;
            }
        }
        return DADA_VFS_ENOENT;
    }
    if (build_win_path(st->RoRoot, res->RelPath, full, MAX_PATH) != DADA_VFS_OK) return DADA_VFS_ERANGE;
    return GetFileAttributesW(full) != INVALID_FILE_ATTRIBUTES ? DADA_VFS_OK : DADA_VFS_ENOENT;
}

static int win_stat(void *cookie, const char *dsp_path, ds_u32 *mode_out, ds_u64 *size_out, ds_i64 *mtime_out) {
    WIN_VFS_STATE *st = (WIN_VFS_STATE *)cookie;
    DADA_VFS_RESOLVED res;
    int rc = DadaVfsResolvePath(dsp_path, 0, &res);
    if (rc != DADA_VFS_OK) return rc;
    WCHAR full[MAX_PATH];
    if (resolve_existing_win_path(st, &res, full) == DADA_VFS_OK) {
        WIN32_FILE_ATTRIBUTE_DATA info;
        if (!GetFileAttributesExW(full, GetFileExInfoStandard, &info)) return DADA_VFS_ENOENT;
        *mode_out = (info.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) ? 0040755u : 0100644u;
        *size_out = ((ds_u64)info.nFileSizeHigh << 32) | info.nFileSizeLow;
        ULARGE_INTEGER ft;
        ft.LowPart = info.ftLastWriteTime.dwLowDateTime;
        ft.HighPart = info.ftLastWriteTime.dwHighDateTime;
        *mtime_out = ft.QuadPart > 116444736000000000ULL
                     ? (ds_i64)((ft.QuadPart - 116444736000000000ULL) / 10000000ULL) : 0;
        return DADA_VFS_OK;
    }
    if (res.Domain == DADA_VFS_DOMAIN_SYS) {
        ds_u32 sstat = 0;
        if (DadaVfsLookupSyntheticSysfs(res.RelPath, NULL, NULL, &sstat) == DADA_VFS_OK) {
            *mode_out = 0100444u;
            *size_out = sstat;
            *mtime_out = 0;
            return DADA_VFS_OK;
        }
    }
    return DADA_VFS_ENOENT;
}

static int win_exists(void *cookie, const char *dsp_path, ds_u8 *exists_out) {
    ds_u32 m = 0; ds_u64 s = 0; ds_i64 t = 0;
    *exists_out = win_stat(cookie, dsp_path, &m, &s, &t) == DADA_VFS_OK ? 1u : 0u;
    return DADA_VFS_OK;
}

static int win_remove(void *cookie, const char *dsp_path) {
    WIN_VFS_STATE *st = (WIN_VFS_STATE *)cookie;
    DADA_VFS_RESOLVED res;
    int rc = DadaVfsResolvePath(dsp_path, 1, &res);
    if (rc != DADA_VFS_OK) return rc;
    WCHAR full[MAX_PATH];
    if (build_win_path(st->RwRoot, res.RelPath, full, MAX_PATH) != DADA_VFS_OK) return DADA_VFS_ERANGE;
    DWORD attr = GetFileAttributesW(full);
    if (attr == INVALID_FILE_ATTRIBUTES) return DADA_VFS_OK;
    if (attr & FILE_ATTRIBUTE_DIRECTORY) return RemoveDirectoryW(full) ? DADA_VFS_OK : DADA_VFS_EIO;
    return DeleteFileW(full) ? DADA_VFS_OK : DADA_VFS_EIO;
}

static int win_rename(void *cookie, const char *old_path, const char *new_path) {
    WIN_VFS_STATE *st = (WIN_VFS_STATE *)cookie;
    DADA_VFS_RESOLVED r1, r2;
    int rc = DadaVfsResolvePath(old_path, 1, &r1);
    if (rc != DADA_VFS_OK) return rc;
    rc = DadaVfsResolvePath(new_path, 1, &r2);
    if (rc != DADA_VFS_OK) return rc;
    WCHAR src[MAX_PATH], dst[MAX_PATH];
    if (build_win_path(st->RwRoot, r1.RelPath, src, MAX_PATH) != DADA_VFS_OK ||
        build_win_path(st->RwRoot, r2.RelPath, dst, MAX_PATH) != DADA_VFS_OK) return DADA_VFS_ERANGE;
    ensure_parent_dirs(dst);
    return MoveFileExW(src, dst, MOVEFILE_REPLACE_EXISTING | MOVEFILE_COPY_ALLOWED) ? DADA_VFS_OK : DADA_VFS_EIO;
}

static int win_mkdir(void *cookie, const char *dsp_path) {
    WIN_VFS_STATE *st = (WIN_VFS_STATE *)cookie;
    DADA_VFS_RESOLVED res;
    int rc = DadaVfsResolvePath(dsp_path, 1, &res);
    if (rc != DADA_VFS_OK) return rc;
    WCHAR full[MAX_PATH];
    if (build_win_path(st->RwRoot, res.RelPath, full, MAX_PATH) != DADA_VFS_OK) return DADA_VFS_ERANGE;
    ensure_dir_tree(full);
    return DADA_VFS_OK;
}

static int win_opendir(void *cookie, const char *dsp_path, ds_u64 *dir_out) {
    WIN_VFS_STATE *st = (WIN_VFS_STATE *)cookie;
    DADA_VFS_RESOLVED res;
    int rc = DadaVfsResolvePath(dsp_path, 0, &res);
    if (rc != DADA_VFS_OK) return rc;
    WCHAR full[MAX_PATH];
    if (resolve_existing_win_path(st, &res, full) != DADA_VFS_OK) return DADA_VFS_ENOENT;
    DWORD attr = GetFileAttributesW(full);
    if (attr == INVALID_FILE_ATTRIBUTES || !(attr & FILE_ATTRIBUTE_DIRECTORY)) return DADA_VFS_ENOENT;

    size_t n = w_strlen(full);
    if (n + 3 >= MAX_PATH) return DADA_VFS_ERANGE;
    if (full[n - 1] != L'\\') full[n++] = L'\\';
    full[n++] = L'*';
    full[n] = 0;

    for (ds_u32 i = 0; i < DADA_VFS_MAX_DIRS; i++) {
        if (!st->Dirs[i].Used) {
            WIN_DIR_SLOT *d = &st->Dirs[i];
            d->Find = FindFirstFileW(full, &d->Entry);
            d->Valid = d->Find != INVALID_HANDLE_VALUE;
            d->Used = 1;
            *dir_out = (ds_u64)(i + 1u);
            return DADA_VFS_OK;
        }
    }
    return DADA_VFS_EMFILE;
}

static int win_closedir(void *cookie, ds_u64 dh) {
    WIN_VFS_STATE *st = (WIN_VFS_STATE *)cookie;
    if (!dh || dh > DADA_VFS_MAX_DIRS || !st->Dirs[dh - 1].Used) return DADA_VFS_EBADF;
    WIN_DIR_SLOT *d = &st->Dirs[dh - 1];
    if (d->Find != INVALID_HANDLE_VALUE) FindClose(d->Find);
    memset(d, 0, sizeof(*d));
    d->Find = INVALID_HANDLE_VALUE;
    return DADA_VFS_OK;
}

static int win_readdir(void *cookie, ds_u64 dh, char *name_out, ds_u32 max_name, int *eof_out) {
    WIN_VFS_STATE *st = (WIN_VFS_STATE *)cookie;
    if (!dh || dh > DADA_VFS_MAX_DIRS || !st->Dirs[dh - 1].Used) return DADA_VFS_EBADF;
    WIN_DIR_SLOT *d = &st->Dirs[dh - 1];
    while (d->Valid && (w_equals(d->Entry.cFileName, L".") || w_equals(d->Entry.cFileName, L".."))) {
        d->Valid = FindNextFileW(d->Find, &d->Entry) != FALSE;
    }
    if (!d->Valid) {
        *eof_out = 1;
        return DADA_VFS_OK;
    }
    *eof_out = 0;
    size_t pos = 0;
    for (size_t i = 0; d->Entry.cFileName[i] != 0; i++) {
        if (pos + 1 >= max_name) return DADA_VFS_ERANGE;
        name_out[pos++] = (char)(d->Entry.cFileName[i] & 0x7f);
    }
    name_out[pos] = '\0';
    d->Valid = FindNextFileW(d->Find, &d->Entry) != FALSE;
    return DADA_VFS_OK;
}

static void close_all_vfs(WIN_VFS_STATE *st) {
    for (ds_u32 i = 1; i < DADA_VFS_MAX_FILES; i++) {
        if (st->Files[i].Used) win_close(st, i);
    }
    for (ds_u32 i = 0; i < DADA_VFS_MAX_DIRS; i++) {
        if (st->Dirs[i].Used) win_closedir(st, i + 1u);
    }
}

/* Recursively seed rw/persist/sensors from ro/mnt/vendor/persist/sensors on first boot if absent. */
static void seed_persist_tree_recursive(const WCHAR *src_dir, const WCHAR *dst_dir) {
    DWORD attr = GetFileAttributesW(src_dir);
    if (attr == INVALID_FILE_ATTRIBUTES || !(attr & FILE_ATTRIBUTE_DIRECTORY)) return;
    ensure_dir_tree(dst_dir);

    WCHAR pattern[MAX_PATH];
    size_t slen = w_strlen(src_dir);
    if (slen + 3 >= MAX_PATH) return;
    for (size_t i = 0; i < slen; i++) pattern[i] = src_dir[i];
    pattern[slen] = L'\\';
    pattern[slen + 1] = L'*';
    pattern[slen + 2] = 0;

    WIN32_FIND_DATAW fd;
    HANDLE h = FindFirstFileW(pattern, &fd);
    if (h == INVALID_HANDLE_VALUE) return;
    do {
        if (w_equals(fd.cFileName, L".") || w_equals(fd.cFileName, L"..")) continue;
        size_t nlen = w_strlen(fd.cFileName), dlen = w_strlen(dst_dir);
        if (slen + 1 + nlen >= MAX_PATH || dlen + 1 + nlen >= MAX_PATH) continue;
        WCHAR ssub[MAX_PATH], dsub[MAX_PATH];
        for (size_t i = 0; i < slen; i++) ssub[i] = src_dir[i];
        ssub[slen] = L'\\';
        for (size_t i = 0; i <= nlen; i++) ssub[slen + 1 + i] = fd.cFileName[i];

        for (size_t i = 0; i < dlen; i++) dsub[i] = dst_dir[i];
        dsub[dlen] = L'\\';
        for (size_t i = 0; i <= nlen; i++) dsub[dlen + 1 + i] = fd.cFileName[i];

        if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) {
            seed_persist_tree_recursive(ssub, dsub);
        } else if (GetFileAttributesW(dsub) == INVALID_FILE_ATTRIBUTES) {
            CopyFileW(ssub, dsub, TRUE);
        }
    } while (FindNextFileW(h, &fd));
    FindClose(h);
}

typedef struct {
    UCHAR *Data;
    ULONG Size;
} RPC_SPAN;

static LONG RpcInvokeSlot(HANDLE dev, ULONG pool_slot, ULONG handle, ULONG scalar, const RPC_SPAN *args, ULONG count) {
    static UCHAR ScratchPoolSmall[3][0x10000];
    static UCHAR ScratchPoolAudio[0x4C0000];
    ULONG cap = (pool_slot == 3u) ? (ULONG)sizeof(ScratchPoolAudio) : 0x10000u;
    UCHAR *buf = (pool_slot == 3u) ? ScratchPoolAudio : ScratchPoolSmall[pool_slot % 3u];
    ULONG in_cnt = (scalar >> 16) & 255u;
    ULONG base = FIELD_OFFSET(DADA_RPC_PACKET, Data);
    ULONG total = base;
    if (count > 16u) return DADA_VFS_EINVAL;
    for (ULONG i = 0; i < count; i++) {
        if (args[i].Size > cap - total) return DADA_VFS_ERANGE;
        total += args[i].Size;
    }
    memset(buf, 0, base);
    DADA_RPC_PACKET *pkt = (DADA_RPC_PACKET *)buf;
    pkt->Handle = handle;
    pkt->Scalar = scalar;
    pkt->Count = count;
    ULONG off = base;
    for (ULONG i = 0; i < count; i++) {
        pkt->Arg[i].Offset = off;
        pkt->Arg[i].Length = args[i].Size;
        if (i < in_cnt && args[i].Size) memcpy(buf + off, args[i].Data, args[i].Size);
        else if (args[i].Size) memset(buf + off, 0, args[i].Size);
        off += args[i].Size;
    }
    OVERLAPPED ov;
    memset(&ov, 0, sizeof(ov));
    ov.hEvent = CreateEventW(NULL, TRUE, FALSE, NULL);
    if (!ov.hEvent) return (LONG)GetLastError();
    DWORD returned = 0;
    BOOL ok = DeviceIoControl(dev, DADA_RPC_INVOKE, buf, total, buf, total, &returned, &ov);
    if (!ok && GetLastError() == ERROR_IO_PENDING) {
        ok = GetOverlappedResult(dev, &ov, &returned, TRUE);
    }
    LONG res = ok ? (LONG)pkt->Result : (LONG)GetLastError();
    CloseHandle(ov.hEvent);
    if (res == 0) {
        for (ULONG i = in_cnt; i < count; i++) {
            if (args[i].Size) memcpy(args[i].Data, buf + pkt->Arg[i].Offset, args[i].Size);
        }
    }
    return res;
}

static LONG RpcInvoke(HANDLE dev, ULONG handle, ULONG scalar, const RPC_SPAN *args, ULONG count) {
    ULONG slot = (handle == 7u && scalar == 0x06020200u) ? 1u : 0u;
    return RpcInvokeSlot(dev, slot, handle, scalar, args, count);
}

typedef struct {
    HANDLE Device;
    HANDLE Ready;
    DADA_VFS_OPS *Ops;
    LONG Error;
    ULONG Slot;     /* 0 = sensorspd, 1 = audiopd */
    ULONG PoolSlot; /* 1 = sensorspd listener, 3 = audiopd listener */
} LISTENER_CTX;

static DWORD WINAPI ListenerThread(PVOID param) {
    LISTENER_CTX *ctx = (LISTENER_CTX *)param;
    ctx->Error = RpcInvokeSlot(ctx->Device, ctx->PoolSlot, 7u, 0x05000000u, NULL, 0);
    SetEvent(ctx->Ready);
    if (ctx->Error) return 1;

    static UCHAR ReqPool[2][0x4000];
    static UCHAR RespPoolSensors[0x10000];
    static UCHAR RespPoolAudio[0x480000];
    UCHAR *req_buf = ReqPool[ctx->Slot & 1u];
    UCHAR *resp_buf = (ctx->Slot == 1u) ? RespPoolAudio : RespPoolSensors;
    ds_u32 resp_cap = (ctx->Slot == 1u) ? (ds_u32)sizeof(RespPoolAudio) : (ds_u32)sizeof(RespPoolSensors);
    ULONG prev_ctx = 0;
    LONG last_res = -1;
    ds_u32 resp_len = 0;
    ULONG log_budget = (ctx->Slot == 1u) ? 200u : 0u;

    while (WaitForSingleObject(gStopEvent, 0) != WAIT_OBJECT_0) {
        ULONG in_hdr[4] = { prev_ctx, (ULONG)last_res, resp_len, 0x4000u };
        ULONG out_hdr[4] = { 0, 0, 0, 0 };
        RPC_SPAN spans[4] = {
            { (UCHAR *)in_hdr, sizeof(in_hdr) },
            { resp_buf, resp_len },
            { (UCHAR *)out_hdr, sizeof(out_hdr) },
            { req_buf, 0x4000u }
        };
        LONG err = RpcInvokeSlot(ctx->Device, ctx->PoolSlot, 7u, 0x06020200u, spans, 4);
        if (err) {
            if (ctx->Slot == 1u) audiopd_log_kv("AUDIOPD listener_exit", err, (LONG)prev_ctx, 0);
            return 1;
        }
        prev_ctx = out_hdr[0];
        resp_len = 0;
        if (out_hdr[3] <= 0x4000u) {
            last_res = DadaVfsHandleReverseRpc(ctx->Ops, out_hdr[1], out_hdr[2], req_buf, out_hdr[3],
                                               resp_buf, resp_cap, &resp_len);
        } else {
            last_res = DADA_VFS_ERANGE;
        }
        if (log_budget > 0u) {
            log_budget--;
            audiopd_log_kv("AUDIOPD rev_rpc", (LONG)out_hdr[1], (LONG)last_res, out_hdr[2]);
            if (out_hdr[1] == 0u && out_hdr[3] >= 12u) {
                /* Log module URI requested on handle 0 */
                char tmp[160];
                size_t k = 0;
                const char *pfx = "AUDIOPD mod_req: ";
                while (*pfx && k + 1 < sizeof(tmp)) tmp[k++] = *pfx++;
                for (ULONG j = 0; j < out_hdr[3] && k + 1 < sizeof(tmp); j++) {
                    UCHAR ch = req_buf[j];
                    if (ch >= 0x20 && ch < 0x7F) tmp[k++] = (char)ch;
                }
                tmp[k] = '\0';
                audiopd_log(tmp);
            } else if (out_hdr[1] == 1u && last_res != 0 && out_hdr[3] >= 12u) {
                ULONG in0_len = 0, sub_id = 0, sub_p1 = 0;
                memcpy(&in0_len, req_buf, 4);
                if (in0_len >= 4u && out_hdr[3] >= 12u) memcpy(&sub_id, req_buf + 8, 4);
                if (in0_len >= 8u && out_hdr[3] >= 16u) memcpy(&sub_p1, req_buf + 12, 4);
                audiopd_log_kv("AUDIOPD apps_std_fail", (LONG)in0_len, (LONG)sub_id, sub_p1);
                char tmp[220];
                size_t k = 0;
                const char *pfx = "AUDIOPD apps_std_ascii: ";
                while (*pfx && k + 1 < sizeof(tmp)) tmp[k++] = *pfx++;
                for (ULONG j = 0; j < out_hdr[3] && k + 1 < sizeof(tmp); j++) {
                    UCHAR ch = req_buf[j];
                    if (ch >= 0x20 && ch < 0x7F) tmp[k++] = (char)ch;
                    else if (k > 24 && tmp[k - 1] != '|') tmp[k++] = '|';
                }
                tmp[k] = '\0';
                audiopd_log(tmp);
            }
        }
        if (last_res != 0) resp_len = 0;
    }
    return 0;
}

static int audiopd_open_traced(void *cookie, const char *dsp_path, const char *mode, ds_u32 *fd_out) {
    int orig_rc = win_open(cookie, dsp_path, mode, fd_out);
    static ULONG open_logs = 0u;
    if (open_logs < 80u) {
        open_logs++;
        int rc = orig_rc;
        char line[220];
        size_t n = 0;
        const char *pfx = "AUDIOPD open ";
        while (*pfx && n + 1 < sizeof(line)) line[n++] = *pfx++;
        for (size_t i = 0; dsp_path && dsp_path[i] && n + 20 < sizeof(line); i++) line[n++] = dsp_path[i];
        const char *m = " rc=";
        while (*m && n + 1 < sizeof(line)) line[n++] = *m++;
        if (rc < 0 && n + 1 < sizeof(line)) { line[n++] = '-'; rc = -rc; }
        char tmp[16]; int tn = 0; ULONG u = (ULONG)rc;
        if (u == 0u) tmp[tn++] = '0';
        else while (u > 0u) { tmp[tn++] = (char)('0' + (u % 10u)); u /= 10u; }
        while (tn > 0 && n + 1 < sizeof(line)) line[n++] = tmp[--tn];
        line[n] = '\0';
        audiopd_log(line);
    }
    return orig_rc;
}

typedef struct {
    WCHAR RoRoot[MAX_PATH];
    WCHAR RwRoot[MAX_PATH];
} AUDIOPD_ARGS;

static DWORD WINAPI AudiopdThread(PVOID param) {
    const AUDIOPD_ARGS *a = (const AUDIOPD_ARGS *)param;
    static WIN_VFS_STATE avfs;
    memset(&avfs, 0, sizeof(avfs));
    for (ds_u32 i = 0; i < DADA_VFS_MAX_FILES; i++) avfs.Files[i].Handle = INVALID_HANDLE_VALUE;
    for (ds_u32 i = 0; i < DADA_VFS_MAX_DIRS; i++) avfs.Dirs[i].Find = INVALID_HANDLE_VALUE;
    memcpy(avfs.RoRoot, a->RoRoot, sizeof(avfs.RoRoot));
    memcpy(avfs.RwRoot, a->RwRoot, sizeof(avfs.RwRoot));

    DADA_VFS_OPS aops = {
        &avfs, audiopd_open_traced, win_close, win_flush, win_read, win_write,
        win_seek, win_tell, win_size, win_stat, win_exists,
        win_remove, win_rename, win_mkdir, win_opendir, win_closedir, win_readdir
    };

    HANDLE adev = CreateFileW(L"\\\\.\\DadaSensorsRpc", GENERIC_READ | GENERIC_WRITE,
                              FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING,
                              FILE_FLAG_OVERLAPPED, NULL);
    if (adev == INVALID_HANDLE_VALUE) {
        audiopd_log_kv("AUDIOPD open_dev failed", (LONG)GetLastError(), 0, 0);
        return 1;
    }
    gAudioDevHandle = adev;

    /* Attach static audiopd PD via FASTRPC_RMID_INIT_CREATE_STATIC (rmid=8, 3 in, 0 out -> 0x08030000).
     * Use an independent client_id (pid + 0x20000) so sensorspd & audiopd never collide on ADSP. */
    static const char kAudioPdName[] = "audiopd";
    ULONG apid = (GetCurrentProcessId() & 0xFFFFu) + 0x20000u;
    ULONG init_hdr[3] = { apid, sizeof(kAudioPdName), 0u };
    ULONGLONG pages_placeholder[2] = { 0ULL, 0ULL };
    RPC_SPAN init_spans[3] = {
        { (UCHAR *)init_hdr, sizeof(init_hdr) },
        { (UCHAR *)kAudioPdName, sizeof(kAudioPdName) },
        { (UCHAR *)pages_placeholder, sizeof(pages_placeholder) }
    };
    LONG err = RpcInvokeSlot(adev, 2u, 1u, 0x08030000u, init_spans, 3);
    audiopd_log_kv("AUDIOPD init_create_static", err, (LONG)apid, sizeof(kAudioPdName));

    LISTENER_CTX lctx = { adev, CreateEventW(NULL, TRUE, FALSE, NULL), &aops, 0, 1u, 3u };
    HANDLE lthread = NULL;
    if (!err && lctx.Ready) {
        lthread = CreateThread(NULL, 0, ListenerThread, &lctx, 0, NULL);
        if (lthread) {
            HANDLE ready_waits[2] = { gStopEvent, lctx.Ready };
            DWORD w = WaitForMultipleObjects(2, ready_waits, FALSE, 30000);
            audiopd_log_kv("AUDIOPD listener_ready", (LONG)w, lctx.Error, 0);
            if (w == WAIT_OBJECT_0 + 1 && !lctx.Error) {
                static const char kMod[] =
                    "file:///libadsp_default_listener1_skel.so?adsp_default_listener1_skel_handle_invoke&_modver=1.0";
                ULONG in_mod[2] = { sizeof(kMod), 128 };
                ULONG out_mod[2] = { 0, 0 };
                UCHAR err_str[128] = { 0 };
                RPC_SPAN open_spans[4] = {
                    { (UCHAR *)in_mod, sizeof(in_mod) },
                    { (UCHAR *)kMod, sizeof(kMod) },
                    { (UCHAR *)out_mod, sizeof(out_mod) },
                    { err_str, sizeof(err_str) }
                };
                err = RpcInvokeSlot(adev, 2u, 0u, 0x00020200u, open_spans, 4);
                audiopd_log_kv("AUDIOPD open_listener", err, (LONG)out_mod[1], out_mod[0]);
                if (!err && !out_mod[1]) {
                    err = RpcInvokeSlot(adev, 2u, out_mod[0], 0x02000000u, NULL, 0);
                    audiopd_log_kv("AUDIOPD register_listener", err, 0, out_mod[0]);
                }
                if (!err && !out_mod[1]) {
                    HANDLE live_waits[2] = { gStopEvent, lthread };
                    WaitForMultipleObjects(2, live_waits, FALSE, INFINITE);
                }
            }
        }
    }

    CancelIoEx(adev, NULL);
    if (lthread) {
        WaitForSingleObject(lthread, 5000);
        CloseHandle(lthread);
    }
    if (lctx.Ready) CloseHandle(lctx.Ready);
    CloseHandle(adev);
    gAudioDevHandle = INVALID_HANDLE_VALUE;
    close_all_vfs(&avfs);
    return 0;
}

#define DADA_IOCTL_VIDEO_QUERY_DISPLAY_BRIGHTNESS 0x00230498u

static BOOL ControlIoctlSync(HANDLE dev, DWORD code, PVOID in_buf, DWORD in_len, PVOID out_buf, DWORD out_len) {
    OVERLAPPED ov;
    memset(&ov, 0, sizeof(ov));
    ov.hEvent = CreateEventW(NULL, TRUE, FALSE, NULL);
    if (!ov.hEvent) return FALSE;
    DWORD returned = 0;
    BOOL ok = DeviceIoControl(dev, code, in_buf, in_len, out_buf, out_len, &returned, &ov);
    if (!ok && GetLastError() == ERROR_IO_PENDING) {
        ok = GetOverlappedResult(dev, &ov, &returned, TRUE);
    }
    CloseHandle(ov.hEvent);
    return ok;
}

static ds_u32 ReadVfsFileIntoBuffer(const WCHAR *root, const char *rel, char *buf, ds_u32 cap) {
    WCHAR full[MAX_PATH];
    if (build_win_path(root, rel, full, MAX_PATH) != DADA_VFS_OK) return 0;
    HANDLE h = CreateFileW(full, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                           NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h == INVALID_HANDLE_VALUE) return 0;
    LARGE_INTEGER sz = { .QuadPart = 0 };
    DWORD got = 0;
    if (!GetFileSizeEx(h, &sz) || sz.QuadPart <= 0 || sz.QuadPart >= (LONGLONG)cap ||
        !ReadFile(h, buf, (DWORD)sz.QuadPart, &got, NULL) || got == 0) {
        CloseHandle(h);
        return 0;
    }
    CloseHandle(h);
    buf[got] = '\0';
    return got;
}

static void LoadAndPushAlsCalibration(const WIN_VFS_STATE *vfs, HANDLE dev) {
    static char sAlsJsonBuf[65536];
    static DADA_ALS_CAL_DATA sAlsCal;
    DadaAlsInitDefaultCal(&sAlsCal);

    ds_u32 coef_len = ReadVfsFileIntoBuffer(
        vfs->RoRoot, "odm/etc/sensors/config/sm8750_tcs3720_fb.json", sAlsJsonBuf, sizeof(sAlsJsonBuf));
    if (coef_len > 0) {
        (void)DadaAlsParseCoefJson(sAlsJsonBuf, coef_len, &sAlsCal);
    }

    int parsed = 0;
    ds_u32 cali_len = ReadVfsFileIntoBuffer(
        vfs->RwRoot, "persist/sensors/lightSensorCali.json", sAlsJsonBuf, sizeof(sAlsJsonBuf));
    if (cali_len > 0) {
        parsed = DadaAlsParseCaliJson(sAlsJsonBuf, cali_len, &sAlsCal);
    }
    if (!parsed) {
        cali_len = ReadVfsFileIntoBuffer(
            vfs->RoRoot, "mnt/vendor/persist/sensors/lightSensorCali.json", sAlsJsonBuf, sizeof(sAlsJsonBuf));
        if (cali_len > 0) {
            parsed = DadaAlsParseCaliJson(sAlsJsonBuf, cali_len, &sAlsCal);
        }
    }
    if (!parsed) {
        cali_len = ReadVfsFileIntoBuffer(
            vfs->RoRoot, "odm/etc/sensors/config/lightSensorConfig.json", sAlsJsonBuf, sizeof(sAlsJsonBuf));
        if (cali_len > 0) {
            parsed = DadaAlsParseCaliJson(sAlsJsonBuf, cali_len, &sAlsCal);
        }
    }
    if (parsed) {
        (void)ControlIoctlSync(dev, DADA_SENSORS_SET_ALS_CAL_IOCTL, &sAlsCal, sizeof(sAlsCal), NULL, 0);
    }
}

static void SyncDisplayBrightness(HANDLE dev, HANDLE *lcd_io, ds_u32 *last_pct, ds_u32 force) {
    if (*lcd_io == INVALID_HANDLE_VALUE) {
        *lcd_io = CreateFileW(L"\\\\.\\LCD", GENERIC_READ | GENERIC_WRITE,
                              FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
        if (*lcd_io == INVALID_HANDLE_VALUE) return;
    }
    UCHAR b[3] = { 0, 0, 0 };
    DWORD ret = 0;
    if (!DeviceIoControl(*lcd_io, DADA_IOCTL_VIDEO_QUERY_DISPLAY_BRIGHTNESS, NULL, 0, b, sizeof(b), &ret, NULL) ||
        ret < 3u) {
        CloseHandle(*lcd_io);
        *lcd_io = INVALID_HANDLE_VALUE;
        return;
    }
    ds_u32 pct = (b[0] == 1u) ? (ds_u32)b[1] : (ds_u32)b[2];
    if (pct > 100u) pct = 100u;
    if (!force && pct == *last_pct) return;
    *last_pct = pct;

    DADA_DISPLAY_STATE st;
    st.Size = sizeof(st);
    st.DisplayOn = 1u; /* Kernel PoRegisterPowerSettingCallback tracks console on/off state when available. */
    st.BrightnessPercent = pct;
    st.Dbv = DadaAlsBrightnessToDbv(pct, 1u);
    (void)ControlIoctlSync(dev, DADA_SENSORS_SET_DISPLAY_STATE_IOCTL, &st, sizeof(st), NULL, 0);
}

static void BootAdspIfNeeded(HANDLE dev) {
    static DADA_ADSP_BOOT_REPLY rep;
    memset(&rep, 0, sizeof(rep));
    (void)ControlIoctlSync(dev, DADA_SENSORS_BOOT_ADSP_IOCTL, NULL, 0, &rep, sizeof(rep));
}

static void RunDaemonLoop(void) {
    static WIN_VFS_STATE vfs;
    memset(&vfs, 0, sizeof(vfs));
    for (ds_u32 i = 0; i < DADA_VFS_MAX_FILES; i++) vfs.Files[i].Handle = INVALID_HANDLE_VALUE;
    for (ds_u32 i = 0; i < DADA_VFS_MAX_DIRS; i++) vfs.Dirs[i].Find = INVALID_HANDLE_VALUE;

    WCHAR prog_data[MAX_PATH] = L"C:\\ProgramData";
    GetEnvironmentVariableW(L"ProgramData", prog_data, MAX_PATH);
    build_win_path(prog_data, "Dada/Sensors/ro", vfs.RoRoot, MAX_PATH);
    build_win_path(prog_data, "Dada/Sensors/rw", vfs.RwRoot, MAX_PATH);

    WCHAR rw_reg[MAX_PATH], ro_seed[MAX_PATH], rw_persist[MAX_PATH];
    build_win_path(vfs.RwRoot, "persist/sensors/registry/registry", rw_reg, MAX_PATH);
    ensure_dir_tree(rw_reg);
    build_win_path(vfs.RoRoot, "mnt/vendor/persist/sensors", ro_seed, MAX_PATH);
    build_win_path(vfs.RwRoot, "persist/sensors", rw_persist, MAX_PATH);
    seed_persist_tree_recursive(ro_seed, rw_persist);

    DADA_VFS_OPS ops = {
        &vfs, win_open, win_close, win_flush, win_read, win_write,
        win_seek, win_tell, win_size, win_stat, win_exists,
        win_remove, win_rename, win_mkdir, win_opendir, win_closedir, win_readdir
    };

    while (WaitForSingleObject(gStopEvent, 0) != WAIT_OBJECT_0) {
        HANDLE dev = CreateFileW(L"\\\\.\\DadaSensorsRpc", GENERIC_READ | GENERIC_WRITE,
                                 FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING,
                                 FILE_FLAG_OVERLAPPED, NULL);
        gDeviceHandle = dev;
        if (dev == INVALID_HANDLE_VALUE) {
            WaitForSingleObject(gStopEvent, 1000);
            continue;
        }
        HANDLE lcd = INVALID_HANDLE_VALUE;
        ds_u32 last_pct = 0xffffffffu;
        LoadAndPushAlsCalibration(&vfs, dev);
        SyncDisplayBrightness(dev, &lcd, &last_pct, 1u);
        BootAdspIfNeeded(dev);
        ULONG pid = GetCurrentProcessId();
        RPC_SPAN attach_span = { (UCHAR *)&pid, sizeof(pid) };
        LONG err = RpcInvoke(dev, 1u, 0x00010000u, &attach_span, 1);

        LISTENER_CTX lctx = { dev, CreateEventW(NULL, TRUE, FALSE, NULL), &ops, 0, 0u, 1u };
        static AUDIOPD_ARGS audio_args;
        static int audiopd_attempted = 0;
        HANDLE audiopd_thread = NULL;
        HANDLE thread = NULL;
        if (!err && lctx.Ready) {
            thread = CreateThread(NULL, 0, ListenerThread, &lctx, 0, NULL);
            if (thread) {
                HANDLE ready_waits[2] = { gStopEvent, lctx.Ready };
                DWORD w = WaitForMultipleObjects(2, ready_waits, FALSE, 30000);
                if (w == WAIT_OBJECT_0 + 1 && !lctx.Error) {
                    static const char kMod[] =
                        "file:///libadsp_default_listener1_skel.so?adsp_default_listener1_skel_handle_invoke&_modver=1.0";
                    ULONG in_mod[2] = { sizeof(kMod), 128 };
                    ULONG out_mod[2] = { 0, 0 };
                    UCHAR err_str[128] = { 0 };
                    RPC_SPAN open_spans[4] = {
                        { (UCHAR *)in_mod, sizeof(in_mod) },
                        { (UCHAR *)kMod, sizeof(kMod) },
                        { (UCHAR *)out_mod, sizeof(out_mod) },
                        { err_str, sizeof(err_str) }
                    };
                    err = RpcInvoke(dev, 0u, 0x00020200u, open_spans, 4);
                    if (!err && !out_mod[1]) {
                        err = RpcInvoke(dev, out_mod[0], 0x02000000u, NULL, 0);
                    }
                    if (!err && !out_mod[1]) {
                        if (!audiopd_attempted) {
                            audiopd_attempted = 1;
                            memcpy(audio_args.RoRoot, vfs.RoRoot, sizeof(audio_args.RoRoot));
                            memcpy(audio_args.RwRoot, vfs.RwRoot, sizeof(audio_args.RwRoot));
                            audiopd_thread = CreateThread(NULL, 0, AudiopdThread, &audio_args, 0, NULL);
                        }
                        HANDLE live_waits[2] = { gStopEvent, thread };
                        ds_u32 ticks = 0;
                        while (WaitForMultipleObjects(2, live_waits, FALSE, 100) == WAIT_TIMEOUT) {
                            ticks++;
                            SyncDisplayBrightness(dev, &lcd, &last_pct, (ticks % 20u) == 0u ? 1u : 0u);
                        }
                    }
                }
            }
        }
        if (gAudioDevHandle != INVALID_HANDLE_VALUE) CancelIoEx(gAudioDevHandle, NULL);
        if (audiopd_thread) {
            WaitForSingleObject(audiopd_thread, 5000);
            CloseHandle(audiopd_thread);
        }
        if (lcd != INVALID_HANDLE_VALUE) CloseHandle(lcd);
        CancelIoEx(dev, NULL);
        if (thread) {
            WaitForSingleObject(thread, INFINITE);
            CloseHandle(thread);
        }
        if (lctx.Ready) CloseHandle(lctx.Ready);
        CloseHandle(dev);
        gDeviceHandle = INVALID_HANDLE_VALUE;
        close_all_vfs(&vfs);
        WaitForSingleObject(gStopEvent, 1000);
    }
}

static void SetSvcState(DWORD state, DWORD win32_err) {
    gSvcStatus.dwCurrentState = state;
    gSvcStatus.dwControlsAccepted = (state == SERVICE_RUNNING) ? (SERVICE_ACCEPT_STOP | SERVICE_ACCEPT_SHUTDOWN) : 0;
    gSvcStatus.dwWin32ExitCode = win32_err;
    if (gSvcStatusHandle) SetServiceStatus(gSvcStatusHandle, &gSvcStatus);
}

static void WINAPI SvcCtrlHandler(DWORD ctrl) {
    if (ctrl == SERVICE_CONTROL_STOP || ctrl == SERVICE_CONTROL_SHUTDOWN) {
        SetSvcState(SERVICE_STOP_PENDING, 0);
        if (gStopEvent) SetEvent(gStopEvent);
        if (gDeviceHandle != INVALID_HANDLE_VALUE) CancelIoEx(gDeviceHandle, NULL);
        if (gAudioDevHandle != INVALID_HANDLE_VALUE) CancelIoEx(gAudioDevHandle, NULL);
    }
}

static void WINAPI SvcMain(DWORD argc, LPWSTR *argv) {
    (void)argc;
    (void)argv;
    gSvcStatusHandle = RegisterServiceCtrlHandlerW(L"dada_sensors_service", SvcCtrlHandler);
    if (!gSvcStatusHandle) return;
    gStopEvent = CreateEventW(NULL, TRUE, FALSE, NULL);
    if (!gStopEvent) {
        SetSvcState(SERVICE_STOPPED, GetLastError());
        return;
    }
    SetSvcState(SERVICE_RUNNING, 0);
    RunDaemonLoop();
    CloseHandle(gStopEvent);
    gStopEvent = NULL;
    SetSvcState(SERVICE_STOPPED, 0);
}

void mainCRTStartup(void) {
    const WCHAR *cmd = GetCommandLineW();
    int console_mode = 0;
    if (cmd) {
        for (size_t i = 0; cmd[i]; i++) {
            if (cmd[i] == L'-' && cmd[i + 1] == L'-' && cmd[i + 2] == L'c') {
                console_mode = 1;
                break;
            }
        }
    }
    if (console_mode) {
        gStopEvent = CreateEventW(NULL, TRUE, FALSE, NULL);
        if (gStopEvent) RunDaemonLoop();
        ExitProcess(0);
    }
    static WCHAR kSvcName[] = L"dada_sensors_service";
    SERVICE_TABLE_ENTRYW table[2] = { { kSvcName, SvcMain }, { NULL, NULL } };
    StartServiceCtrlDispatcherW(table);
    ExitProcess(GetLastError());
}

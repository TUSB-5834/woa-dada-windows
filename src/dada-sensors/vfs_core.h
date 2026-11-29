/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef DADA_SENSORS_VFS_CORE_H
#define DADA_SENSORS_VFS_CORE_H

#include "abi.h"

#define DADA_VFS_MAX_PATH  512u
#define DADA_VFS_MAX_FILES 64u
#define DADA_VFS_MAX_DIRS  32u

enum DadaVfsError {
    DADA_VFS_OK     = 0,
    DADA_VFS_ENOENT = 2,
    DADA_VFS_EIO    = 5,
    DADA_VFS_EBADF  = 9,
    DADA_VFS_EACCES = 13,
    DADA_VFS_EEXIST = 17,
    DADA_VFS_EUNSUPPORTED = 20, /* AEE_EUNSUPPORTED: lets ADSP fall back from fopen_*_fd to fopen_with_env */
    DADA_VFS_EISDIR = 21,
    DADA_VFS_EINVAL = 22,
    DADA_VFS_EMFILE = 24,
    DADA_VFS_EROFS  = 30,
    DADA_VFS_ERANGE = 34,
    DADA_VFS_ENOSYS = 38
};

enum DadaVfsDomain {
    DADA_VFS_DOMAIN_RO  = 1,
    DADA_VFS_DOMAIN_RW  = 2,
    DADA_VFS_DOMAIN_SYS = 3
};

typedef struct {
    ds_u32 Domain;
    int WritableAllowed;
    char RelPath[DADA_VFS_MAX_PATH];
} DADA_VFS_RESOLVED;

/* Normalize and confine a DSP virtual path for Xiaomi 15:
 * - Rejects empty paths, NUL-less inputs, '..', colons, backslashes, or relative escapes.
 * - Maps '/mnt/vendor/persist/sensors/...' and '/persist/sensors/...' to RW 'persist/sensors/...'.
 * - Maps '/sys/...' to RO first, with built-in Xiaomi 15 synthetic fallback for panel_info and soc0.
 * - Maps '/odm/etc/sensors/...', '/vendor/etc/sensors/...', '/vendor/dsp/...', '/vendor/lib/rfsa/adsp/...' to RO. */
int DadaVfsResolvePath(const char *dsp_path, int for_write, DADA_VFS_RESOLVED *out);

/* Built-in synthetic sysfs fallback for Xiaomi 15 (panel_info + soc0), used when no disk override exists. */
int DadaVfsLookupSyntheticSysfs(const char *rel_path, const char **content, ds_u32 *len, ds_u32 *stat_size);

/* Reverse-FastRPC request parser/serializer over an abstract VFS ops table (shared by Win32 service & host tests). */
typedef struct DadaVfsOps {
    void *Cookie;
    int (*Open)(void *cookie, const char *dsp_path, const char *mode, ds_u32 *fd_out);
    int (*Close)(void *cookie, ds_u32 fd);
    int (*Flush)(void *cookie, ds_u32 fd);
    int (*Read)(void *cookie, ds_u32 fd, ds_u8 *buf, ds_u32 len, ds_u32 *read_out, ds_u32 *eof_out);
    int (*Write)(void *cookie, ds_u32 fd, const ds_u8 *buf, ds_u32 len, ds_u32 *written_out);
    int (*Seek)(void *cookie, ds_u32 fd, ds_i64 offset, int whence);
    int (*Tell)(void *cookie, ds_u32 fd, ds_i64 *pos_out);
    int (*Size)(void *cookie, ds_u32 fd, ds_u64 *size_out);
    int (*Stat)(void *cookie, const char *dsp_path, ds_u32 *mode_out, ds_u64 *size_out, ds_i64 *mtime_out);
    int (*Exists)(void *cookie, const char *dsp_path, ds_u8 *exists_out);
    int (*Remove)(void *cookie, const char *dsp_path);
    int (*Rename)(void *cookie, const char *old_path, const char *new_path);
    int (*Mkdir)(void *cookie, const char *dsp_path);
    int (*OpenDir)(void *cookie, const char *dsp_path, ds_u64 *dir_out);
    int (*CloseDir)(void *cookie, ds_u64 dir_handle);
    int (*ReadDir)(void *cookie, ds_u64 dir_handle, char *name_out, ds_u32 max_name, int *eof_out);
} DADA_VFS_OPS;

ds_i32 DadaVfsHandleReverseRpc(
    DADA_VFS_OPS *ops,
    ds_u32 handle,
    ds_u32 scalar,
    const ds_u8 *data,
    ds_u32 size,
    ds_u8 *resp_buf,
    ds_u32 resp_cap,
    ds_u32 *resp_len_out);

#endif

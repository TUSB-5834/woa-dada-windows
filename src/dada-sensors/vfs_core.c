/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "vfs_core.h"
#include <string.h>

static int starts_with(const char *s, const char *prefix, const char **rest) {
    size_t n = strlen(prefix);
    if (strncmp(s, prefix, n) != 0) return 0;
    if (s[n] != '\0' && s[n] != '/') return 0;
    if (rest) *rest = s[n] == '/' ? s + n + 1 : s + n;
    return 1;
}

static int sanitize_relative(const char *in, char *out, size_t cap) {
    size_t pos = 0;
    const char *p = in;
    while (*p == '/') p++;
    while (*p != '\0') {
        const char *seg = p;
        while (*p != '\0' && *p != '/') {
            unsigned char c = (unsigned char)*p;
            if (c < 0x20 || c == ':' || c == '\\' || c == '*' || c == '?' || c == '"' || c == '<' || c == '>' || c == '|') {
                return DADA_VFS_EINVAL;
            }
            p++;
        }
        size_t len = (size_t)(p - seg);
        while (*p == '/') p++;
        if (len == 0 || (len == 1 && seg[0] == '.')) continue;
        if (len == 2 && seg[0] == '.' && seg[1] == '.') return DADA_VFS_EINVAL;
        if (pos != 0) {
            if (pos + 1 >= cap) return DADA_VFS_ERANGE;
            out[pos++] = '/';
        }
        if (pos + len >= cap) return DADA_VFS_ERANGE;
        memcpy(out + pos, seg, len);
        pos += len;
    }
    out[pos] = '\0';
    return DADA_VFS_OK;
}

int DadaVfsResolvePath(const char *dsp_path, int for_write, DADA_VFS_RESOLVED *out) {
    if (!dsp_path || !out || dsp_path[0] == '\0') return DADA_VFS_EINVAL;
    memset(out, 0, sizeof(*out));
    if (dsp_path[0] != '/') return DADA_VFS_EINVAL;

    const char *rest = NULL;
    char clean[DADA_VFS_MAX_PATH];
    if (starts_with(dsp_path, "/mnt/vendor/persist/sensors", &rest) ||
        starts_with(dsp_path, "/persist/sensors", &rest)) {
        int rc = sanitize_relative(rest, clean, sizeof(clean));
        if (rc != DADA_VFS_OK) return rc;
        out->Domain = DADA_VFS_DOMAIN_RW;
        out->WritableAllowed = 1;
        const char *prefix = "persist/sensors";
        size_t plen = strlen(prefix), clen = strlen(clean);
        if (plen + (clen ? 1 + clen : 0) >= sizeof(out->RelPath)) return DADA_VFS_ERANGE;
        memcpy(out->RelPath, prefix, plen);
        if (clen) {
            out->RelPath[plen] = '/';
            memcpy(out->RelPath + plen + 1, clean, clen + 1);
        } else {
            out->RelPath[plen] = '\0';
        }
        return DADA_VFS_OK;
    }

    int rc = sanitize_relative(dsp_path, clean, sizeof(clean));
    if (rc != DADA_VFS_OK || clean[0] == '\0') return DADA_VFS_EINVAL;
    if (for_write) return DADA_VFS_EROFS;

    if (strncmp(clean, "sys/", 4) == 0 || strcmp(clean, "sys") == 0) {
        out->Domain = DADA_VFS_DOMAIN_SYS;
    } else if (strncmp(clean, "vendor/lib/rfsa/adsp/", 21) == 0 ||
               strncmp(clean, "dsp/adsp/", 9) == 0) {
        /* Map Android RFSA/DSP paths onto our staged ro/vendor/dsp/adsp/ library tree. */
        const char *tail = (clean[0] == 'v') ? (clean + 21) : (clean + 9);
        const char *pfx = "vendor/dsp/adsp/";
        size_t pl = strlen(pfx), tl = strlen(tail);
        if (pl + tl >= sizeof(out->RelPath)) return DADA_VFS_ERANGE;
        out->Domain = DADA_VFS_DOMAIN_RO;
        memcpy(out->RelPath, pfx, pl);
        memcpy(out->RelPath + pl, tail, tl + 1);
        return DADA_VFS_OK;
    } else if (strncmp(clean, "odm/etc/sensors", 15) == 0 ||
               strncmp(clean, "vendor/etc/sensors", 18) == 0 ||
               strncmp(clean, "vendor/etc/acdbdata", 19) == 0 ||
               strncmp(clean, "vendor/dsp", 10) == 0 ||
               strncmp(clean, "vendor/lib/rfsa/adsp", 20) == 0) {
        out->Domain = DADA_VFS_DOMAIN_RO;
    } else {
        return DADA_VFS_ENOENT;
    }
    memcpy(out->RelPath, clean, strlen(clean) + 1);
    return DADA_VFS_OK;
}

int DadaVfsLookupSyntheticSysfs(const char *rel_path, const char **content, ds_u32 *len, ds_u32 *stat_size) {
    static const struct {
        const char *path;
        const char *value;
    } table[] = {
        /* Verified from Xiaomi 15 (dada) stock Android /sys/class/mi_display/disp-DSI-0/panel_info
         * and /sys/devices/soc0 (SM8750 soc_id=618). */
        { "sys/class/mi_display/disp-DSI-0/panel_info", "panel_name=mdss_dsi_o3_42_0d_0a_dsc_cmd\n" },
        { "sys/devices/soc0/soc_id", "618\n" },
        { "sys/devices/soc0/family", "Snapdragon\n" },
        { "sys/devices/soc0/machine", "SM8750\n" },
        { "sys/devices/soc0/revision", "2.0\n" },
        { "sys/devices/soc0/platform_subtype_id", "0\n" },
        { "sys/devices/soc0/soc_version", "1\n" }
    };
    if (!rel_path) return DADA_VFS_EINVAL;
    for (size_t i = 0; i < sizeof(table) / sizeof(table[0]); i++) {
        if (strcmp(rel_path, table[i].path) == 0) {
            if (content) *content = table[i].value;
            if (len) *len = (ds_u32)strlen(table[i].value);
            if (stat_size) *stat_size = 256u;
            return DADA_VFS_OK;
        }
    }
    return DADA_VFS_ENOENT;
}

typedef struct {
    ds_u8 *Data;
    ds_u32 Size;
} VFS_SPAN;

static ds_u32 span_u32(VFS_SPAN s, ds_u32 offset) {
    ds_u32 v = 0;
    if (offset <= s.Size && 4u <= s.Size - offset) memcpy(&v, s.Data + offset, 4);
    return v;
}

static int span_put(VFS_SPAN s, const void *src, ds_u32 len, ds_u32 offset) {
    if (offset > s.Size || len > s.Size - offset) return DADA_VFS_EINVAL;
    if (len) memcpy(s.Data + offset, src, len);
    return DADA_VFS_OK;
}

static int span_put_u32(VFS_SPAN s, ds_u32 v, ds_u32 offset) {
    return span_put(s, &v, 4, offset);
}

static int span_text(VFS_SPAN s, char *out, size_t cap) {
    if (!s.Size || s.Data[s.Size - 1] != 0 || s.Size > cap) return DADA_VFS_EINVAL;
    if (memchr(s.Data, 0, s.Size - 1) != NULL) return DADA_VFS_EINVAL;
    memcpy(out, s.Data, s.Size);
    return DADA_VFS_OK;
}

static int open_with_search(DADA_VFS_OPS *ops, const char *name, const char *mode, ds_u32 *fd_out) {
    while (name[0] == '.' && name[1] == '/') name += 2;
    if (name[0] == '/') return ops->Open(ops->Cookie, name, mode, fd_out);
    static const char *const prefixes[] = {
        "/vendor/dsp/adsp/",
        "/vendor/lib/rfsa/adsp/",
        "/odm/etc/sensors/config/",
        "/odm/etc/sensors/",
        "/vendor/etc/sensors/config/",
        "/vendor/etc/sensors/"
    };
    for (size_t i = 0; i < sizeof(prefixes) / sizeof(prefixes[0]); i++) {
        char full[DADA_VFS_MAX_PATH];
        size_t p = strlen(prefixes[i]), n = strlen(name);
        if (p + n >= sizeof(full)) continue;
        memcpy(full, prefixes[i], p);
        memcpy(full + p, name, n + 1);
        int rc = ops->Open(ops->Cookie, full, mode, fd_out);
        if (rc == DADA_VFS_OK) return DADA_VFS_OK;
        if (rc != DADA_VFS_ENOENT) return rc;
    }
    return DADA_VFS_ENOENT;
}

static int handle_apps_std(DADA_VFS_OPS *ops, ds_u32 method, const VFS_SPAN *in, ds_u32 nin, const VFS_SPAN *out, ds_u32 nout) {
    if (nin < 1) return DADA_VFS_EINVAL;
    ds_u32 id = span_u32(in[0], 0);
    char path1[DADA_VFS_MAX_PATH], path2[DADA_VFS_MAX_PATH], mode[16];

    switch (method) {
    case 0: /* fopen */
        if (nin < 3 || nout < 1 || out[0].Size < 4) return DADA_VFS_EINVAL;
        if (span_text(in[1], path1, sizeof(path1)) || span_text(in[2], mode, sizeof(mode))) return DADA_VFS_EINVAL;
        {
            ds_u32 fd = 0;
            int rc = ops->Open(ops->Cookie, path1, mode, &fd);
            if (rc != DADA_VFS_OK) return rc;
            return span_put_u32(out[0], fd, 0);
        }
    case 1: /* freopen */
        if (nin < 3 || nout < 1 || out[0].Size < 4) return DADA_VFS_EINVAL;
        if (span_text(in[1], path1, sizeof(path1)) || span_text(in[2], mode, sizeof(mode))) return DADA_VFS_EINVAL;
        {
            int rc = ops->Close(ops->Cookie, id);
            if (rc != DADA_VFS_OK) return rc;
            ds_u32 fd = 0;
            rc = ops->Open(ops->Cookie, path1, mode, &fd);
            if (rc != DADA_VFS_OK) return rc;
            return span_put_u32(out[0], fd, 0);
        }
    case 2:  /* fflush */
    case 23: /* fsync */
        return ops->Flush(ops->Cookie, id);
    case 3:  /* fclose */
        return ops->Close(ops->Cookie, id);
    case 4:  /* fread */
        if (nout < 2 || out[0].Size < 8) return DADA_VFS_EINVAL;
        {
            ds_u32 req_len = in[0].Size >= 8 ? span_u32(in[0], 4) : out[1].Size;
            if (req_len > out[1].Size) req_len = out[1].Size;
            ds_u32 got = 0, eof = 0;
            int rc = ops->Read(ops->Cookie, id, out[1].Data, req_len, &got, &eof);
            if (rc != DADA_VFS_OK) return rc;
            span_put_u32(out[0], got, 0);
            return span_put_u32(out[0], eof, 4);
        }
    case 5:  /* fwrite */
        if (nin < 2 || nout < 1 || out[0].Size < 8) return DADA_VFS_EINVAL;
        {
            ds_u32 req_len = in[0].Size >= 8 ? span_u32(in[0], 4) : in[1].Size;
            if (req_len > in[1].Size) return DADA_VFS_EINVAL;
            ds_u32 written = 0;
            int rc = ops->Write(ops->Cookie, id, in[1].Data, req_len, &written);
            if (rc != DADA_VFS_OK) return rc;
            span_put_u32(out[0], written, 0);
            return span_put_u32(out[0], 0, 4);
        }
    case 6:  /* fgetpos */
        if (nout < 2 || out[0].Size < 4 || out[1].Size < 8) return DADA_VFS_ERANGE;
        {
            ds_i64 pos = 0;
            int rc = ops->Tell(ops->Cookie, id, &pos);
            if (rc != DADA_VFS_OK) return rc;
            span_put_u32(out[0], 8, 0);
            return span_put(out[1], &pos, 8, 0);
        }
    case 7:  /* fsetpos */
        if (nin < 2 || in[1].Size < 8) return DADA_VFS_EINVAL;
        {
            ds_i64 pos = 0;
            memcpy(&pos, in[1].Data, 8);
            return ops->Seek(ops->Cookie, id, pos, 0);
        }
    case 8:  /* ftell */
        if (nout < 1 || out[0].Size < 4) return DADA_VFS_EINVAL;
        {
            ds_i64 pos = 0;
            int rc = ops->Tell(ops->Cookie, id, &pos);
            if (rc != DADA_VFS_OK) return rc;
            return span_put_u32(out[0], (ds_u32)pos, 0);
        }
    case 9:  /* fseek */
        if (in[0].Size < 12) return DADA_VFS_EINVAL;
        return ops->Seek(ops->Cookie, id, (ds_i32)span_u32(in[0], 4), (int)span_u32(in[0], 8));
    case 10: /* flen */
        if (nout < 1 || out[0].Size < 8) return DADA_VFS_EINVAL;
        {
            ds_u64 sz = 0;
            int rc = ops->Size(ops->Cookie, id, &sz);
            if (rc != DADA_VFS_OK) return rc;
            return span_put(out[0], &sz, 8, 0);
        }
    case 11: /* rewind */
        return ops->Seek(ops->Cookie, id, 0, 0);
    case 12: /* feof */
    case 13: /* ferror */
        if (nout < 1 || out[0].Size < 4) return DADA_VFS_EINVAL;
        return span_put_u32(out[0], 0, 0);
    case 14: /* clearerr */
    case 15: /* setenv */
    case 17: /* unsetenv */
    case 18:
        return DADA_VFS_OK;
    case 16: /* getenv */
        if (nin < 2 || nout < 2 || out[0].Size < 4) return DADA_VFS_EINVAL;
        if (span_text(in[1], path1, sizeof(path1))) return DADA_VFS_EINVAL;
        {
            static const char adsp_env[] =
                "/vendor/dsp/adsp;/odm/etc/sensors/config;/vendor/etc/sensors/config;/odm/etc/sensors;/vendor/etc/sensors";
            const char *val = strcmp(path1, "ADSP_LIBRARY_PATH") == 0 ? adsp_env : "";
            ds_u32 n = (ds_u32)strlen(val) + 1u;
            span_put_u32(out[0], n, 0);
            if (out[1].Size < n) return DADA_VFS_ERANGE;
            return span_put(out[1], val, n, 0);
        }
    case 19: /* fopen_with_env */
        if (nin < 5 || nout < 1 || out[0].Size < 4) return DADA_VFS_EINVAL;
        if (span_text(in[3], path1, sizeof(path1)) || span_text(in[4], mode, sizeof(mode))) return DADA_VFS_EINVAL;
        {
            ds_u32 fd = 0;
            int rc = open_with_search(ops, path1, mode, &fd);
            if (rc != DADA_VFS_OK) return rc;
            return span_put_u32(out[0], fd, 0);
        }
    case 22: /* fileExists */
        if (nin < 2 || nout < 1 || out[0].Size < 1) return DADA_VFS_EINVAL;
        if (span_text(in[1], path1, sizeof(path1))) return DADA_VFS_EINVAL;
        {
            ds_u8 ex = 0;
            int rc = ops->Exists(ops->Cookie, path1, &ex);
            if (rc != DADA_VFS_OK) return rc;
            return span_put(out[0], &ex, 1, 0);
        }
    case 24: /* fremove */
    case 30: /* rmdir */
        if (nin < 2) return DADA_VFS_EINVAL;
        if (span_text(in[1], path1, sizeof(path1))) return DADA_VFS_EINVAL;
        return ops->Remove(ops->Cookie, path1);
    case 26: /* opendir */
        if (nin < 2 || nout < 1 || out[0].Size < 8) return DADA_VFS_EINVAL;
        if (span_text(in[1], path1, sizeof(path1))) return DADA_VFS_EINVAL;
        {
            ds_u64 dh = 0;
            int rc = ops->OpenDir(ops->Cookie, path1, &dh);
            if (rc != DADA_VFS_OK) return rc;
            return span_put(out[0], &dh, 8, 0);
        }
    case 27: /* closedir */
        if (in[0].Size < 8) return DADA_VFS_EINVAL;
        {
            ds_u64 dh = 0;
            memcpy(&dh, in[0].Data, 8);
            return ops->CloseDir(ops->Cookie, dh);
        }
    case 28: /* readdir */
        if (in[0].Size < 8 || nout < 1 || out[0].Size < 264) return DADA_VFS_EINVAL;
        {
            ds_u64 dh = 0;
            memcpy(&dh, in[0].Data, 8);
            char entry[256] = { 0 };
            int eof = 0;
            int rc = ops->ReadDir(ops->Cookie, dh, entry, sizeof(entry), &eof);
            if (rc != DADA_VFS_OK) return rc;
            memset(out[0].Data, 0, out[0].Size);
            if (eof) return span_put_u32(out[0], 1, 260);
            span_put_u32(out[0], (ds_u32)dh, 0);
            return span_put(out[0], entry, (ds_u32)strlen(entry) + 1u, 4);
        }
    case 29: /* mkdir */
        if (nin < 2) return DADA_VFS_EINVAL;
        if (span_text(in[1], path1, sizeof(path1))) return DADA_VFS_EINVAL;
        return ops->Mkdir(ops->Cookie, path1);
    case 31: /* QAIC overflow dispatcher: id == 31 (stat), id == 33 (frename); 34..36 (*_fd) -> AEE_EUNSUPPORTED */
        if (id == 33) {
            if (nin < 3) return DADA_VFS_EINVAL;
            if (span_text(in[1], path1, sizeof(path1)) || span_text(in[2], path2, sizeof(path2))) return DADA_VFS_EINVAL;
            return ops->Rename(ops->Cookie, path1, path2);
        }
        if (id == 31) {
            if (nin < 2 || nout < 1) return DADA_VFS_EINVAL;
            if (span_text(in[1], path1, sizeof(path1))) return DADA_VFS_EINVAL;
            ds_u32 fmode = 0;
            ds_u64 fsize = 0;
            ds_i64 mtime = 0;
            const char *sp = path1;
            while (sp[0] == '.' && sp[1] == '/') sp += 2;
            int rc = DADA_VFS_ENOENT;
            if (sp[0] == '/') {
                rc = ops->Stat(ops->Cookie, sp, &fmode, &fsize, &mtime);
            } else {
                const char *pfx = "/vendor/dsp/adsp/";
                size_t pl = strlen(pfx), sl = strlen(sp);
                if (pl + sl < sizeof(path2)) {
                    memcpy(path2, pfx, pl);
                    memcpy(path2 + pl, sp, sl + 1);
                    rc = ops->Stat(ops->Cookie, path2, &fmode, &fsize, &mtime);
                }
            }
            if (rc != DADA_VFS_OK) return rc;
            struct {
                ds_u64 SizeOf, Device, Inode;
                ds_u32 Mode, Links;
                ds_u64 Rdev, Size;
                ds_i64 Atime, AtimeNs, Mtime, MtimeNs, Ctime, CtimeNs;
            } st;
            memset(&st, 0, sizeof(st));
            st.SizeOf = sizeof(st);
            st.Mode = fmode;
            st.Links = 1;
            st.Size = fsize;
            st.Atime = st.Mtime = st.Ctime = mtime;
            if (out[0].Size < sizeof(st)) return DADA_VFS_ERANGE;
            return span_put(out[0], &st, sizeof(st), 0);
        }
        return DADA_VFS_EUNSUPPORTED;
    default:
        return DADA_VFS_EUNSUPPORTED;
    }
}

ds_i32 DadaVfsHandleReverseRpc(
    DADA_VFS_OPS *ops,
    ds_u32 handle,
    ds_u32 scalar,
    const ds_u8 *data,
    ds_u32 size,
    ds_u8 *resp_buf,
    ds_u32 resp_cap,
    ds_u32 *resp_len_out)
{
    if (!ops || !resp_len_out) return DADA_VFS_EINVAL;
    *resp_len_out = 0;
    ds_u32 inputs = (scalar >> 16) & 255u;
    ds_u32 outputs = (scalar >> 8) & 255u;
    if ((scalar & 255u) || inputs + outputs > 16u) return DADA_VFS_EINVAL;

    VFS_SPAN in[16], out[16];
    ds_u32 at = 0;
    for (ds_u32 i = 0; i < inputs; i++) {
        if (at > size || size - at < 4u) return DADA_VFS_EINVAL;
        ds_u32 n = 0;
        memcpy(&n, data + at, 4);
        at += 4;
        if (n) at = (at + 7u) & ~7u;
        if (at > size || n > size - at) return DADA_VFS_EINVAL;
        in[i].Data = (ds_u8 *)(data + at);
        in[i].Size = n;
        at += n;
    }

    ds_u32 lengths[16], offsets[16];
    ds_u32 total = 0;
    for (ds_u32 i = 0; i < outputs; i++) {
        if (at > size || size - at < 4u) return DADA_VFS_EINVAL;
        memcpy(&lengths[i], data + at, 4);
        at += 4;
        total += 4;
        if (lengths[i]) total = (total + 7u) & ~7u;
        if (total > resp_cap || lengths[i] > resp_cap - total) return DADA_VFS_EINVAL;
        offsets[i] = total;
        total += lengths[i];
    }
    if (total && !resp_buf) return DADA_VFS_EINVAL;
    if (total) memset(resp_buf, 0, total);
    ds_u32 cursor = 0;
    for (ds_u32 i = 0; i < outputs; i++) {
        memcpy(resp_buf + cursor, &lengths[i], 4);
        out[i].Data = resp_buf + offsets[i];
        out[i].Size = lengths[i];
        cursor = offsets[i] + lengths[i];
    }

    ds_u32 method = (scalar >> 24) & 31u;
    int rc = DADA_VFS_EUNSUPPORTED;
    if (handle == 1u) {
        rc = handle_apps_std(ops, method, in, inputs, out, outputs);
    } else if (handle == 0u && method == 0u && inputs == 2u && outputs == 2u) {
        char mod[DADA_VFS_MAX_PATH];
        if (span_text(in[1], mod, sizeof(mod))) return DADA_VFS_EINVAL;
        ds_u32 mod_id = strstr(mod, "apps_std") != NULL     ? 1u
                      : strstr(mod, "sns_registry") != NULL ? 4u
                                                            : 0u;
        if (!mod_id) return DADA_VFS_ENOENT;
        if (out[0].Size < 8u) return DADA_VFS_EINVAL;
        span_put_u32(out[0], mod_id, 0);
        span_put_u32(out[0], 0u, 4);
        rc = DADA_VFS_OK;
    } else if (handle == 0u && method == 1u) {
        rc = DADA_VFS_OK;
    } else if (handle == 4u && method == 0u && inputs == 2u && in[0].Size >= 8u && outputs == 1u) {
        char reg_name[DADA_VFS_MAX_PATH];
        if (span_text(in[1], reg_name, sizeof(reg_name))) return DADA_VFS_EINVAL;
        rc = DADA_VFS_OK;
    }
    if (rc == DADA_VFS_OK) *resp_len_out = total;
    return rc;
}

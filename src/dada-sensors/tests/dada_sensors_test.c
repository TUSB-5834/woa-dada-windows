/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../abi.h"
#include "../proto.h"
#include "../vfs_core.h"

/* In-memory mock VFS backend to exercise DadaVfsHandleReverseRpc end-to-end under ASan/UBSan. */
typedef struct {
    int Used;
    char Path[DADA_VFS_MAX_PATH];
    ds_u8 Data[512];
    ds_u32 Len;
    int Writable;
} MEM_FILE;

typedef struct {
    int Used;
    int FileIdx;
    ds_u32 Pos;
    int Writable;
} MEM_FD;

typedef struct {
    MEM_FILE Files[16];
    MEM_FD Fds[DADA_VFS_MAX_FILES];
} MEM_FS;

static int mem_find(MEM_FS *fs, const char *rel) {
    for (int i = 0; i < 16; i++) {
        if (fs->Files[i].Used && strcmp(fs->Files[i].Path, rel) == 0) return i;
    }
    return -1;
}

static int mem_open(void *cookie, const char *dsp_path, const char *mode, ds_u32 *fd_out) {
    MEM_FS *fs = (MEM_FS *)cookie;
    int plus = strchr(mode, '+') != NULL;
    int wreq = (mode[0] == 'w' || mode[0] == 'a' || plus);
    DADA_VFS_RESOLVED res;
    int rc = DadaVfsResolvePath(dsp_path, wreq, &res);
    if (rc != DADA_VFS_OK) return rc;

    int idx = mem_find(fs, res.RelPath);
    if (idx < 0 && res.Domain == DADA_VFS_DOMAIN_SYS) {
        const char *synth = NULL;
        ds_u32 slen = 0;
        if (DadaVfsLookupSyntheticSysfs(res.RelPath, &synth, &slen, NULL) == DADA_VFS_OK) {
            for (int i = 0; i < 16; i++) {
                if (!fs->Files[i].Used) {
                    fs->Files[i].Used = 1;
                    strcpy(fs->Files[i].Path, res.RelPath);
                    memcpy(fs->Files[i].Data, synth, slen);
                    fs->Files[i].Len = slen;
                    fs->Files[i].Writable = 0;
                    idx = i;
                    break;
                }
            }
        }
    }
    if (idx < 0) {
        if (mode[0] == 'r') return DADA_VFS_ENOENT;
        for (int i = 0; i < 16; i++) {
            if (!fs->Files[i].Used) {
                fs->Files[i].Used = 1;
                strcpy(fs->Files[i].Path, res.RelPath);
                fs->Files[i].Len = 0;
                fs->Files[i].Writable = 1;
                idx = i;
                break;
            }
        }
        if (idx < 0) return DADA_VFS_EMFILE;
    } else if (mode[0] == 'w') {
        fs->Files[idx].Len = 0;
    }
    for (ds_u32 f = 1; f < DADA_VFS_MAX_FILES; f++) {
        if (!fs->Fds[f].Used) {
            fs->Fds[f].Used = 1;
            fs->Fds[f].FileIdx = idx;
            fs->Fds[f].Pos = mode[0] == 'a' ? fs->Files[idx].Len : 0;
            fs->Fds[f].Writable = wreq;
            *fd_out = f;
            return DADA_VFS_OK;
        }
    }
    return DADA_VFS_EMFILE;
}

static int mem_close(void *cookie, ds_u32 fd) {
    MEM_FS *fs = (MEM_FS *)cookie;
    if (!fd || fd >= DADA_VFS_MAX_FILES || !fs->Fds[fd].Used) return DADA_VFS_EBADF;
    fs->Fds[fd].Used = 0;
    return DADA_VFS_OK;
}

static int mem_flush(void *cookie, ds_u32 fd) {
    MEM_FS *fs = (MEM_FS *)cookie;
    return (!fd || fd >= DADA_VFS_MAX_FILES || !fs->Fds[fd].Used) ? DADA_VFS_EBADF : DADA_VFS_OK;
}

static int mem_read(void *cookie, ds_u32 fd, ds_u8 *buf, ds_u32 len, ds_u32 *read_out, ds_u32 *eof_out) {
    MEM_FS *fs = (MEM_FS *)cookie;
    if (!fd || fd >= DADA_VFS_MAX_FILES || !fs->Fds[fd].Used) return DADA_VFS_EBADF;
    MEM_FILE *mf = &fs->Files[fs->Fds[fd].FileIdx];
    ds_u32 rem = fs->Fds[fd].Pos < mf->Len ? (mf->Len - fs->Fds[fd].Pos) : 0;
    ds_u32 n = len < rem ? len : rem;
    if (n) memcpy(buf, mf->Data + fs->Fds[fd].Pos, n);
    fs->Fds[fd].Pos += n;
    *read_out = n;
    *eof_out = fs->Fds[fd].Pos >= mf->Len ? 1u : 0u;
    return DADA_VFS_OK;
}

static int mem_write(void *cookie, ds_u32 fd, const ds_u8 *buf, ds_u32 len, ds_u32 *written_out) {
    MEM_FS *fs = (MEM_FS *)cookie;
    if (!fd || fd >= DADA_VFS_MAX_FILES || !fs->Fds[fd].Used) return DADA_VFS_EBADF;
    if (!fs->Fds[fd].Writable) return DADA_VFS_EROFS;
    MEM_FILE *mf = &fs->Files[fs->Fds[fd].FileIdx];
    if (fs->Fds[fd].Pos + len > sizeof(mf->Data)) return DADA_VFS_ERANGE;
    memcpy(mf->Data + fs->Fds[fd].Pos, buf, len);
    fs->Fds[fd].Pos += len;
    if (fs->Fds[fd].Pos > mf->Len) mf->Len = fs->Fds[fd].Pos;
    *written_out = len;
    return DADA_VFS_OK;
}

static int mem_seek(void *cookie, ds_u32 fd, ds_i64 offset, int whence) {
    MEM_FS *fs = (MEM_FS *)cookie;
    if (!fd || fd >= DADA_VFS_MAX_FILES || !fs->Fds[fd].Used) return DADA_VFS_EBADF;
    MEM_FILE *mf = &fs->Files[fs->Fds[fd].FileIdx];
    ds_i64 base = whence == 0 ? 0 : whence == 1 ? (ds_i64)fs->Fds[fd].Pos : (ds_i64)mf->Len;
    if (base + offset < 0 || base + offset > (ds_i64)sizeof(mf->Data)) return DADA_VFS_EINVAL;
    fs->Fds[fd].Pos = (ds_u32)(base + offset);
    return DADA_VFS_OK;
}

static int mem_tell(void *cookie, ds_u32 fd, ds_i64 *pos_out) {
    MEM_FS *fs = (MEM_FS *)cookie;
    if (!fd || fd >= DADA_VFS_MAX_FILES || !fs->Fds[fd].Used) return DADA_VFS_EBADF;
    *pos_out = fs->Fds[fd].Pos;
    return DADA_VFS_OK;
}

static int mem_size(void *cookie, ds_u32 fd, ds_u64 *size_out) {
    MEM_FS *fs = (MEM_FS *)cookie;
    if (!fd || fd >= DADA_VFS_MAX_FILES || !fs->Fds[fd].Used) return DADA_VFS_EBADF;
    *size_out = fs->Files[fs->Fds[fd].FileIdx].Len;
    return DADA_VFS_OK;
}

static int mem_stat(void *cookie, const char *dsp_path, ds_u32 *mode_out, ds_u64 *size_out, ds_i64 *mtime_out) {
    MEM_FS *fs = (MEM_FS *)cookie;
    DADA_VFS_RESOLVED res;
    int rc = DadaVfsResolvePath(dsp_path, 0, &res);
    if (rc != DADA_VFS_OK) return rc;
    int idx = mem_find(fs, res.RelPath);
    if (idx >= 0) {
        *mode_out = 0100644u;
        *size_out = fs->Files[idx].Len;
        *mtime_out = 1700000000LL;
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

static int mem_exists(void *cookie, const char *dsp_path, ds_u8 *exists_out) {
    ds_u32 m = 0; ds_u64 s = 0; ds_i64 t = 0;
    *exists_out = mem_stat(cookie, dsp_path, &m, &s, &t) == DADA_VFS_OK ? 1u : 0u;
    return DADA_VFS_OK;
}

static int mem_remove(void *cookie, const char *dsp_path) {
    MEM_FS *fs = (MEM_FS *)cookie;
    DADA_VFS_RESOLVED res;
    int rc = DadaVfsResolvePath(dsp_path, 1, &res);
    if (rc != DADA_VFS_OK) return rc;
    int idx = mem_find(fs, res.RelPath);
    if (idx >= 0) fs->Files[idx].Used = 0;
    return DADA_VFS_OK;
}

static int mem_rename(void *cookie, const char *old_path, const char *new_path) {
    MEM_FS *fs = (MEM_FS *)cookie;
    DADA_VFS_RESOLVED r1, r2;
    int rc = DadaVfsResolvePath(old_path, 1, &r1);
    if (rc != DADA_VFS_OK) return rc;
    rc = DadaVfsResolvePath(new_path, 1, &r2);
    if (rc != DADA_VFS_OK) return rc;
    int src = mem_find(fs, r1.RelPath);
    if (src < 0) return DADA_VFS_ENOENT;
    int dst = mem_find(fs, r2.RelPath);
    if (dst >= 0 && dst != src) fs->Files[dst].Used = 0;
    strcpy(fs->Files[src].Path, r2.RelPath);
    return DADA_VFS_OK;
}

static int mem_mkdir(void *cookie, const char *dsp_path) {
    (void)cookie;
    DADA_VFS_RESOLVED res;
    return DadaVfsResolvePath(dsp_path, 1, &res);
}

static int mem_opendir(void *c, const char *p, ds_u64 *d) { (void)c; (void)p; *d = 1; return DADA_VFS_OK; }
static int mem_closedir(void *c, ds_u64 d) { (void)c; return d == 1 ? DADA_VFS_OK : DADA_VFS_EBADF; }
static int mem_readdir(void *c, ds_u64 d, char *n, ds_u32 m, int *eof) {
    (void)c; (void)n; (void)m;
    if (d != 1) return DADA_VFS_EBADF;
    *eof = 1;
    return DADA_VFS_OK;
}

static ds_u32 pack_rpc_req(ds_u8 *buf, const void **ins, const ds_u32 *in_lens, ds_u32 nin, const ds_u32 *out_lens, ds_u32 nout) {
    ds_u32 at = 0;
    for (ds_u32 i = 0; i < nin; i++) {
        memcpy(buf + at, &in_lens[i], 4);
        at += 4;
        if (in_lens[i]) {
            while (at & 7u) buf[at++] = 0;
            memcpy(buf + at, ins[i], in_lens[i]);
            at += in_lens[i];
        }
    }
    for (ds_u32 i = 0; i < nout; i++) {
        memcpy(buf + at, &out_lens[i], 4);
        at += 4;
    }
    return at;
}

static void test_fastrpc_and_proto(void) {
    /* 1. Xiaomi 15 FastRPC cb@3 IOVA encoding (SID=3 at bit 32). */
    assert(DADA_FASTRPC_SID_OFFSET == 0x300000000ULL);
    assert(DadaFastrpcEncodePageAddr(0xbd980000ULL, 0x1280u) == 0x3bd981000ULL);

    /* 2. Xiaomi 15 accelerometer orientation mapping (verified against sensor-fix.md P1/P3/P5). */
    /* P1 portrait upright: (0, +9.72, 0) -> 0x411b851f -> NotRotated (0) */
    const ds_u32 p1[3] = { 0x00000000u, 0x411b851fu, 0x3f000000u };
    assert(DadaSeeSimpleOrientationFromAccel(p1) == 0);
    assert(DadaSeeScaled(p1[1], 6682812u, 16000u) == 991); /* ~0.991g in millig */

    /* P3 landscape left-edge up: (-9.78, 0, 0) -> 0xc11c7ae1 -> Rotated270CCW (3) */
    const ds_u32 p3[3] = { 0xc11c7ae1u, 0x00000000u, 0x3f800000u };
    assert(DadaSeeSimpleOrientationFromAccel(p3) == 3);

    /* P5 flat face-up: (0, 0, +9.71) -> 0x411b5c29 -> Faceup (4) */
    const ds_u32 p5[3] = { 0x00000000u, 0x00000000u, 0x411b5c29u };
    assert(DadaSeeSimpleOrientationFromAccel(p5) == 4);

    /* 3. Ambient light decoding & Xiaomi 15 sns_tcs3720_fb 64-byte ALS / OEM_CONFIG protocol:
     *    - Accept standard 2-float sns_ambient_light_event (lux=125.5f, raw=400.0f).
     *    - Reject pre-BACKLIGHT=0 BOLED-gated zero placeholder (64B: [0.0f, 0.0f, 255.0f, 0.0f, ...]).
     *    - Accept post-BACKLIGHT=0 64-byte hardware ALS events (both lit 185.5f lux and dark 0.0f lux).
     *    - Verify DadaSeeEncodeOemBacklight(0) encodes exact Xiaomi 15 sns_oem_config bytes 08 05 48 00. */
    const ds_u8 light_ok[] = { 0x0a, 0x08, 0x00, 0x00, 0xfb, 0x42, 0x00, 0x00, 0xc8, 0x43, 0x10, 0x03 };
    DADA_SEE_MEASUREMENT m;
    assert(DadaSeeMeasurement((DADA_SEE_PB){ light_ok, light_ok + sizeof(light_ok) }, DADA_SEE_FORMAT_LIGHT, 1, 1, &m) == 1);
    assert(DadaSeeScaled(m.Bits[0], 65536000u, 1000000000u) == 125500); /* 125.5 lux in millilux */

    /* Pre-BACKLIGHT=0 gated frame: float[0]=0.0f, float[2]=255.0f (0x437f0000), float[3]=0.0f, float[4]=1.001672f */
    ds_u8 boled_gated[68] = { 0x0a, 0x40 };
    const ds_u32 bk_255 = 0x437f0000u, scale_ch0 = 0x3f8036caU;
    memcpy(boled_gated + 2 + 8, &bk_255, 4);
    memcpy(boled_gated + 2 + 16, &scale_ch0, 4);
    boled_gated[66] = 0x10; boled_gated[67] = 0x03;
    assert(DadaSeeMeasurement((DADA_SEE_PB){ boled_gated, boled_gated + sizeof(boled_gated) }, DADA_SEE_FORMAT_LIGHT, 1, 1, &m) == 0);

    /* Post-BACKLIGHT=0 hardware ALS frame in dark room: float[0]=0.0f, float[2]=0.0f */
    ds_u8 tcs_dark[68] = { 0x0a, 0x40 };
    memcpy(tcs_dark + 2 + 16, &scale_ch0, 4);
    tcs_dark[66] = 0x10; tcs_dark[67] = 0x03;
    assert(DadaSeeMeasurement((DADA_SEE_PB){ tcs_dark, tcs_dark + sizeof(tcs_dark) }, DADA_SEE_FORMAT_LIGHT, 1, 1, &m) == 1);
    assert(DadaSeeScaled(m.Bits[0], 65536000u, 1000000000u) == 0);

    /* Post-BACKLIGHT=0 hardware ALS frame in lit room: float[0]=185.5f (0x43398000), float[2]=0.0f */
    ds_u8 tcs_lit[68] = { 0x0a, 0x40 };
    const ds_u32 lux_185_5 = 0x43398000u;
    memcpy(tcs_lit + 2 + 0, &lux_185_5, 4);
    memcpy(tcs_lit + 2 + 4, &lux_185_5, 4);
    memcpy(tcs_lit + 2 + 16, &scale_ch0, 4);
    tcs_lit[66] = 0x10; tcs_lit[67] = 0x03;
    assert(DadaSeeMeasurement((DADA_SEE_PB){ tcs_lit, tcs_lit + sizeof(tcs_lit) }, DADA_SEE_FORMAT_LIGHT, 1, 1, &m) == 1);
    assert(DadaSeeScaled(m.Bits[0], 65536000u, 1000000000u) == 185500);

    ds_u8 oem_buf[8] = { 0 };
    assert(DadaSeeEncodeOemBacklight(0u, oem_buf, sizeof(oem_buf)) == 4u);
    assert(oem_buf[0] == 0x08u && oem_buf[1] == 0x05u && oem_buf[2] == 0x48u && oem_buf[3] == 0x00u);

    /* 4. Unit quaternion validation (identity [0, 0, 0, 1.0f]). */
    const ds_u32 quat_in[4] = { 0, 0, 0, 0x3f800000u };
    ds_i32 quat_out[4] = { 0 };
    assert(DadaSeeQuaternion(quat_in, quat_out) == 1);
    assert(quat_out[0] == 1000000 && quat_out[1] == 0 && quat_out[2] == 0 && quat_out[3] == 0);
}

static void test_vfs_confinement_and_rpc(void) {
    DADA_VFS_RESOLVED res;
    /* Reject path traversal, Windows drive letters, backslashes, relative paths, and RO writes. */
    assert(DadaVfsResolvePath("../etc/passwd", 0, &res) == DADA_VFS_EINVAL);
    assert(DadaVfsResolvePath("/odm/etc/sensors/../../etc/passwd", 0, &res) == DADA_VFS_EINVAL);
    assert(DadaVfsResolvePath("/mnt/vendor/persist/sensors/../../../Windows/win.ini", 1, &res) == DADA_VFS_EINVAL);
    assert(DadaVfsResolvePath("/odm/etc/sensors/C:/boot.ini", 0, &res) == DADA_VFS_EINVAL);
    assert(DadaVfsResolvePath("/odm/etc/sensors\\json.lst", 0, &res) == DADA_VFS_EINVAL);
    assert(DadaVfsResolvePath("/odm/etc/sensors/config/json.lst", 1, &res) == DADA_VFS_EROFS);
    assert(DadaVfsResolvePath("/sys/class/mi_display/disp-DSI-0/panel_info", 1, &res) == DADA_VFS_EROFS);

    /* Alias both /mnt/vendor/persist/sensors and /persist/sensors to writable persist/sensors. */
    assert(DadaVfsResolvePath("/mnt/vendor/persist/sensors/registry/registry/foo", 1, &res) == DADA_VFS_OK);
    assert(res.Domain == DADA_VFS_DOMAIN_RW && strcmp(res.RelPath, "persist/sensors/registry/registry/foo") == 0);
    assert(DadaVfsResolvePath("/persist/sensors/registry/registry/foo", 1, &res) == DADA_VFS_OK);
    assert(res.Domain == DADA_VFS_DOMAIN_RW && strcmp(res.RelPath, "persist/sensors/registry/registry/foo") == 0);

    /* Exercise reverse-FastRPC dispatcher on ODM config, synthetic panel_info, and writable registry rename. */
    MEM_FS fs;
    memset(&fs, 0, sizeof(fs));
    fs.Files[0].Used = 1;
    strcpy(fs.Files[0].Path, "odm/etc/sensors/config/sm8750_lsm6dsv_0.json");
    strcpy((char *)fs.Files[0].Data, "{\"lsm6dsv\":true}");
    fs.Files[0].Len = 16;

    DADA_VFS_OPS ops = {
        &fs, mem_open, mem_close, mem_flush, mem_read, mem_write,
        mem_seek, mem_tell, mem_size, mem_stat, mem_exists,
        mem_remove, mem_rename, mem_mkdir, mem_opendir, mem_closedir, mem_readdir
    };

    ds_u8 req[512], resp[512];
    ds_u32 resp_len = 0;

    /* Stat synthetic /sys/class/mi_display/disp-DSI-0/panel_info (method 31, id 31). */
    ds_u32 stat_id = 31;
    const char panel_path[] = "/sys/class/mi_display/disp-DSI-0/panel_info";
    const void *stat_ins[2] = { &stat_id, panel_path };
    const ds_u32 stat_in_lens[2] = { 4, sizeof(panel_path) };
    const ds_u32 stat_out_lens[1] = { 96 };
    ds_u32 req_len = pack_rpc_req(req, stat_ins, stat_in_lens, 2, stat_out_lens, 1);
    assert(DadaVfsHandleReverseRpc(&ops, 1u, (31u << 24) | 0x00020100u, req, req_len, resp, sizeof(resp), &resp_len) == 0);
    ds_u64 reported_size = 0;
    memcpy(&reported_size, resp + 8 + 40, 8);
    assert(reported_size == 256u);

    /* fopen_with_env (method 19) finds relative "sm8750_lsm6dsv_0.json" in /odm/etc/sensors/config/! */
    ds_u32 env_hdr[3] = { 0, 0, 0 };
    const char env_name[] = "ADSP_LIBRARY_PATH";
    const char delim[] = ";";
    const char rel_json[] = "sm8750_lsm6dsv_0.json";
    const char rmode[] = "r";
    const void *open_ins[5] = { env_hdr, env_name, delim, rel_json, rmode };
    const ds_u32 open_in_lens[5] = { sizeof(env_hdr), sizeof(env_name), sizeof(delim), sizeof(rel_json), sizeof(rmode) };
    const ds_u32 open_out_lens[1] = { 4 };
    req_len = pack_rpc_req(req, open_ins, open_in_lens, 5, open_out_lens, 1);
    assert(DadaVfsHandleReverseRpc(&ops, 1u, (19u << 24) | 0x00050100u, req, req_len, resp, sizeof(resp), &resp_len) == 0);
    ds_u32 opened_fd = 0;
    memcpy(&opened_fd, resp + 8, 4);
    assert(opened_fd == 1u);

    /* Write + atomic rename in /persist/sensors/registry/registry (method 0, 5, 3, and 31/33). */
    ds_u32 dummy = 0;
    const char tmp_reg[] = "/persist/sensors/registry/registry/cal.tmp";
    const char dst_reg[] = "/mnt/vendor/persist/sensors/registry/registry/cal";
    const char wmode[] = "w";
    const void *wopen_ins[3] = { &dummy, tmp_reg, wmode };
    const ds_u32 wopen_lens[3] = { 4, sizeof(tmp_reg), sizeof(wmode) };
    req_len = pack_rpc_req(req, wopen_ins, wopen_lens, 3, open_out_lens, 1);
    assert(DadaVfsHandleReverseRpc(&ops, 1u, (0u << 24) | 0x00030100u, req, req_len, resp, sizeof(resp), &resp_len) == 0);
    ds_u32 wfd = 0;
    memcpy(&wfd, resp + 8, 4);

    ds_u32 whdr[2] = { wfd, 6 };
    const char payload[] = "CAL_OK";
    const void *wr_ins[2] = { whdr, payload };
    const ds_u32 wr_in_lens[2] = { 8, 6 };
    const ds_u32 wr_out_lens[1] = { 8 };
    req_len = pack_rpc_req(req, wr_ins, wr_in_lens, 2, wr_out_lens, 1);
    assert(DadaVfsHandleReverseRpc(&ops, 1u, (5u << 24) | 0x00020100u, req, req_len, resp, sizeof(resp), &resp_len) == 0);

    ds_u32 ren_id = 33;
    const void *ren_ins[3] = { &ren_id, tmp_reg, dst_reg };
    const ds_u32 ren_lens[3] = { 4, sizeof(tmp_reg), sizeof(dst_reg) };
    req_len = pack_rpc_req(req, ren_ins, ren_lens, 3, NULL, 0);
    assert(DadaVfsHandleReverseRpc(&ops, 1u, (31u << 24) | 0x00030000u, req, req_len, resp, sizeof(resp), &resp_len) == 0);
    assert(mem_find(&fs, "persist/sensors/registry/registry/cal") >= 0);
}

int main(void) {
    test_fastrpc_and_proto();
    test_vfs_confinement_and_rpc();
    puts("Dada sensors host unit tests passed: FastRPC cb@3 IOVA, SEE protobuf/orientation/light, and VFS confinement");
    return 0;
}

/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Freestanding ARM64 console diagnostic CLI for Xiaomi 15 (dada_fp):
 *   - \\.\DadaFpDiag (diag IOCTLs 0x800..0x80D)
 *   - GUID_DEVINTERFACE_BIOMETRIC_READER (WBDI IOCTLs 0x00440004..0x00440014)
 *   - winbio.dll (WinBioEnumBiometricUnits / WinBioEnumDatabases)
 */
#define NOMINMAX
#include <initguid.h>
#include <windows.h>
#include <cfgmgr32.h>
#include <winbio_ioctl.h>
#include <WinBio.h>
#include <string.h>

#include "dada_fp_abi.h"
#include "fp_proto.h"
#include "fp_wbdi_codec.h"

#ifndef CM_GET_DEVICE_INTERFACE_LIST_PRESENT
#define CM_GET_DEVICE_INTERFACE_LIST_PRESENT 0x00000000u
#endif

static HANDLE gOut;

static void ps(const char *s) {
    if (!s) return;
    DWORD w = 0;
    WriteFile(gOut, s, (DWORD)strlen(s), &w, NULL);
}

static void pw(const WCHAR *ws) {
    if (!ws) return;
    char buf[256];
    size_t i = 0;
    while (ws[i] && i + 1u < sizeof(buf)) {
        WCHAR ch = ws[i];
        buf[i] = (ch >= 0x20 && ch < 0x7F) ? (char)ch : '?';
        i++;
    }
    buf[i] = '\0';
    ps(buf);
}

static void pu32(uint32_t v) {
    char b[16], r[16];
    int n = 0, k = 0;
    if (v == 0u) b[n++] = '0';
    else {
        while (v > 0u) { r[k++] = (char)('0' + (v % 10u)); v /= 10u; }
        while (k > 0) b[n++] = r[--k];
    }
    b[n] = '\0';
    ps(b);
}

static void pi32(int32_t v) {
    if (v < 0) { ps("-"); pu32((uint32_t)(-(int64_t)v)); }
    else pu32((uint32_t)v);
}

static void px32(uint32_t v) {
    static const char h[] = "0123456789abcdef";
    char b[11];
    b[0] = '0'; b[1] = 'x';
    for (int i = 0; i < 8; i++) b[2 + i] = h[(v >> (28 - i * 4)) & 0xFu];
    b[10] = '\0';
    ps(b);
}

static void px8(uint8_t v) {
    static const char h[] = "0123456789abcdef";
    char b[3] = { h[v >> 4], h[v & 0xFu], '\0' };
    ps(b);
}

static int parse_args_w(WCHAR *buf, size_t cap, WCHAR *argv[], int max_argv) {
    const WCHAR *cmd = GetCommandLineW();
    if (!cmd) return 0;
    size_t pos = 0;
    int argc = 0;
    while (*cmd && argc < max_argv) {
        while (*cmd == L' ' || *cmd == L'\t') cmd++;
        if (!*cmd) break;
        if (pos + 1u >= cap) break;
        argv[argc++] = &buf[pos];
        BOOL in_quote = FALSE;
        while (*cmd) {
            if (*cmd == L'"') {
                in_quote = !in_quote;
                cmd++;
                continue;
            }
            if (!in_quote && (*cmd == L' ' || *cmd == L'\t')) break;
            if (pos + 1u < cap) buf[pos++] = *cmd;
            cmd++;
        }
        buf[pos++] = L'\0';
    }
    return argc;
}

static int w_eq_ascii(const WCHAR *w, const char *a) {
    if (!w || !a) return 0;
    while (*w && *a) {
        WCHAR wc = *w;
        if (wc >= L'A' && wc <= L'Z') wc = (WCHAR)(wc + 32);
        char ac = *a;
        if (ac >= 'A' && ac <= 'Z') ac = (char)(ac + 32);
        if (wc != (WCHAR)(uint8_t)ac) return 0;
        w++; a++;
    }
    return (*w == 0 && *a == 0);
}

static uint32_t parse_wu32(const WCHAR *w, uint32_t def) {
    if (!w || !*w) return def;
    uint32_t base = 10u;
    if (w[0] == L'0' && (w[1] == L'x' || w[1] == L'X')) {
        base = 16u;
        w += 2;
    }
    uint32_t v = 0u;
    while (*w) {
        uint32_t d;
        if (*w >= L'0' && *w <= L'9') d = (uint32_t)(*w - L'0');
        else if (base == 16u && *w >= L'a' && *w <= L'f') d = (uint32_t)(*w - L'a' + 10);
        else if (base == 16u && *w >= L'A' && *w <= L'F') d = (uint32_t)(*w - L'A' + 10);
        else break;
        v = v * base + d;
        w++;
    }
    return v;
}

static HANDLE open_diag(void) {
    return CreateFileW(L"\\\\.\\DadaFpDiag", GENERIC_READ | GENERIC_WRITE,
                       FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
}

static HANDLE open_wbdi(void) {
    ULONG list_len = 0u;
    GUID guid = GUID_DEVINTERFACE_BIOMETRIC_READER;
    CONFIGRET cr = CM_Get_Device_Interface_List_SizeW(
        &list_len, &guid, NULL, CM_GET_DEVICE_INTERFACE_LIST_PRESENT);
    if (cr != CR_SUCCESS || list_len <= 1u) {
        ps("ERROR: no present GUID_DEVINTERFACE_BIOMETRIC_READER interface, cr=");
        px32((uint32_t)cr);
        ps("\n");
        return INVALID_HANDLE_VALUE;
    }
    WCHAR *list = (WCHAR *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, list_len * sizeof(WCHAR));
    if (!list) return INVALID_HANDLE_VALUE;
    cr = CM_Get_Device_Interface_ListW(
        &guid, NULL, list, list_len, CM_GET_DEVICE_INTERFACE_LIST_PRESENT);
    HANDLE h = INVALID_HANDLE_VALUE;
    if (cr == CR_SUCCESS && list[0] != 0) {
        h = CreateFileW(list, GENERIC_READ | GENERIC_WRITE,
                        FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    }
    HeapFree(GetProcessHeap(), 0, list);
    return h;
}

static int read_entire_file(const WCHAR *path, uint8_t **data_out, size_t *len_out) {
    *data_out = NULL;
    *len_out = 0u;
    HANDLE hf = CreateFileW(path, GENERIC_READ, FILE_SHARE_READ, NULL, OPEN_EXISTING, 0, NULL);
    if (hf == INVALID_HANDLE_VALUE) return 0;
    LARGE_INTEGER sz;
    if (!GetFileSizeEx(hf, &sz) || sz.QuadPart <= 0 || sz.QuadPart > (LONGLONG)DADA_FP_MAX_TA_ELF_SIZE) {
        CloseHandle(hf);
        return 0;
    }
    uint8_t *buf = (uint8_t *)HeapAlloc(GetProcessHeap(), 0, (SIZE_T)sz.QuadPart);
    if (!buf) { CloseHandle(hf); return 0; }
    DWORD got = 0;
    BOOL ok = ReadFile(hf, buf, (DWORD)sz.QuadPart, &got, NULL);
    CloseHandle(hf);
    if (!ok || got != (DWORD)sz.QuadPart) {
        HeapFree(GetProcessHeap(), 0, buf);
        return 0;
    }
    *data_out = buf;
    *len_out = (size_t)got;
    return 1;
}

static int cmd_snapshot(void) {
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) {
        ps("ERROR: open \\\\.\\DadaFpDiag failed err="); pu32(GetLastError()); ps("\n");
        return 1;
    }
    DADA_FP_SNAPSHOT *s = (DADA_FP_SNAPSHOT *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, sizeof(*s));
    if (!s) { CloseHandle(h); return 1; }
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_SNAPSHOT_IOCTL, NULL, 0, s, sizeof(*s), &got, NULL);
    CloseHandle(h);
    if (!ok) {
        ps("ERROR: SNAPSHOT_IOCTL failed err="); pu32(GetLastError()); ps("\n");
        HeapFree(GetProcessHeap(), 0, s);
        return 1;
    }
    ps("=== DADA_FP SNAPSHOT (abi="); pu32(s->AbiVersion); ps(") ===\n");
    ps("  state: pwr="); pu32(s->PowerState); ps(" qtee="); pu32(s->QteeState);
    ps(" cap="); pu32(s->CaptureState); ps(" pending="); pu32(s->PendingCaptures);
    ps(" fingerQ="); pu32(s->FingerQueueDepth); ps("\n");
    ps("  gpio: 76_out="); pu32(s->Gpio76Out); ps(" 111_out="); pu32(s->Gpio111Out);
    ps(" 85_in="); pu32(s->Gpio85In); ps(" 85_intr="); px32(s->Gpio85IntrStatus); ps("\n");
    ps("  qtee: ready="); pu32(s->QteeReady); ps(" shmBridge="); pu32(s->ShmBridgeEnabled);
    ps(" clientEnv="); px32(s->ClientEnvId); ps(" appLoader="); px32(s->AppLoaderId);
    ps(" appObj="); px32(s->AppObjId); ps(" memSlots="); pu32(s->ActiveMemSlots); ps("\n");
    ps("  sensor: chipId="); px32(s->ChipId); ps(" uid=");
    s->Uid[31] = 0; ps((const char *)s->Uid); ps("\n");
    ps("  cbo: listeners="); pu32(s->ListenerRingCount); ps(" traces="); pu32(s->CbTraceCount); ps("\n");
    for (uint32_t i = 0; i < s->CbTraceCount && i < DADA_FP_CB_TRACE_CAP; i++) {
        ps("    cb["); pu32(i); ps("] cxt="); px32(s->CbTraces[i].Cxt);
        ps(" op="); px32(s->CbTraces[i].Op); ps(" cnt="); px32(s->CbTraces[i].Counts);
        ps(" lid="); pu32(s->CbTraces[i].ListenerId); ps(" cmd="); pu32(s->CbTraces[i].CmdId);
        ps(" res="); pi32(s->CbTraces[i].Result); ps("\n");
    }
    HeapFree(GetProcessHeap(), 0, s);
    return 0;
}

static int cmd_power(const WCHAR *mode) {
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) {
        ps("ERROR: open \\\\.\\DadaFpDiag failed err="); pu32(GetLastError()); ps("\n");
        return 1;
    }
    DADA_FP_POWER_REQ req = { 0u, 0u, 0u, 0u };
    if (w_eq_ascii(mode, "on")) req.Enable = 1u;
    else if (w_eq_ascii(mode, "off")) req.Enable = 0u;
    else if (w_eq_ascii(mode, "cycle")) req.PowerCycle = 1u;
    else if (w_eq_ascii(mode, "reset")) req.ResetPulse = 1u;
    else {
        ps("Usage: dada_fp_cli power <on|off|cycle|reset>\n");
        CloseHandle(h);
        return 1;
    }
    DADA_FP_POWER_REP rep;
    memset(&rep, 0, sizeof(rep));
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_POWER_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &got, NULL);
    CloseHandle(h);
    if (!ok) {
        ps("ERROR: POWER_IOCTL failed err="); pu32(GetLastError()); ps("\n");
        return 1;
    }
    ps("power: nt="); px32((uint32_t)rep.NtStatus); ps(" ldob9="); px32((uint32_t)rep.Ldob9Status);
    ps(" gpio76="); pu32(rep.Gpio76Out); ps(" gpio111="); pu32(rep.Gpio111Out); ps("\n");
    return (rep.NtStatus == 0) ? 0 : 1;
}

static int cmd_qtee_init(void) {
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) return 1;
    DADA_FP_QTEE_INFO rep;
    memset(&rep, 0, sizeof(rep));
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_QTEE_INIT_IOCTL, NULL, 0, &rep, sizeof(rep), &got, NULL);
    CloseHandle(h);
    if (!ok) {
        ps("ERROR: QTEE_INIT_IOCTL failed err="); pu32(GetLastError()); ps("\n");
        return 1;
    }
    ps("qtee-init: ready="); pu32(rep.Ready); ps(" shmBridge="); pu32(rep.ShmBridgeEnabled);
    ps(" clientEnv="); px32(rep.ClientEnvId); ps(" appLoader="); px32(rep.AppLoaderId);
    ps(" ver="); px32(rep.QteeVersion); ps(" nt="); px32((uint32_t)rep.NtStatus);
    ps(" scm="); pi32(rep.ScmRet); ps(" qtee="); pi32(rep.QteeResult); ps("\n");
    return rep.Ready ? 0 : 1;
}

static int load_ta_common(DWORD ioctl_code, const char *label, const WCHAR *mdt_path, const WCHAR *ta_name_w) {
    uint8_t *elf_buf = NULL;
    size_t elf_size = 0u;

    if (mdt_path && mdt_path[0]) {
        uint8_t *mdt = NULL;
        size_t mdt_len = 0u;
        if (!read_entire_file(mdt_path, &mdt, &mdt_len)) {
            ps("ERROR: failed to read mdt file\n");
            return 1;
        }
        /* Replace .mdt with .bXX to collect split-ELF segments */
        size_t plen = 0u;
        while (mdt_path[plen]) plen++;
        size_t base_len = plen;
        if (plen >= 4u && mdt_path[plen - 4u] == L'.') base_len = plen - 4u;

        FP_ELF_SEGMENT segs[32];
        uint8_t *seg_ptrs[32];
        memset(segs, 0, sizeof(segs));
        memset(seg_ptrs, 0, sizeof(seg_ptrs));
        size_t seg_count = 0u;

        WCHAR *seg_path = (WCHAR *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, (base_len + 16u) * sizeof(WCHAR));
        if (!seg_path) { HeapFree(GetProcessHeap(), 0, mdt); return 1; }
        for (size_t i = 0; i < 32u; i++) {
            for (size_t k = 0; k < base_len; k++) seg_path[k] = mdt_path[k];
            seg_path[base_len] = L'.';
            seg_path[base_len + 1u] = L'b';
            seg_path[base_len + 2u] = (WCHAR)(L'0' + (i / 10u));
            seg_path[base_len + 3u] = (WCHAR)(L'0' + (i % 10u));
            seg_path[base_len + 4u] = L'\0';
            uint8_t *sd = NULL;
            size_t sl = 0u;
            if (read_entire_file(seg_path, &sd, &sl)) {
                seg_ptrs[i] = sd;
                segs[i].data = sd;
                segs[i].len = sl;
                seg_count = i + 1u;
            }
        }
        HeapFree(GetProcessHeap(), 0, seg_path);

        if (seg_count == 0u) {
            /* Single-file ELF */
            elf_buf = mdt;
            elf_size = mdt_len;
        } else {
            size_t needed = 0u;
            int prc = FpProtoReassembleSplitElf(mdt, mdt_len, segs, seg_count, NULL, 0u, &needed);
            if (prc == FP_PROTO_OK && needed > 0u && needed <= DADA_FP_MAX_TA_ELF_SIZE) {
                elf_buf = (uint8_t *)HeapAlloc(GetProcessHeap(), 0, needed);
                if (elf_buf) {
                    prc = FpProtoReassembleSplitElf(mdt, mdt_len, segs, seg_count, elf_buf, needed, &elf_size);
                }
            }
            for (size_t i = 0; i < 32u; i++) {
                if (seg_ptrs[i]) HeapFree(GetProcessHeap(), 0, seg_ptrs[i]);
            }
            HeapFree(GetProcessHeap(), 0, mdt);
            if (prc != FP_PROTO_OK || !elf_buf) {
                if (elf_buf) HeapFree(GetProcessHeap(), 0, elf_buf);
                ps("ERROR: split-ELF reassembly failed rc="); pi32(prc); ps("\n");
                return 1;
            }
        }
    }

    size_t hdr_off = offsetof(DADA_FP_LOAD_TA_REQ, ElfData);
    size_t req_sz = hdr_off + elf_size;
    DADA_FP_LOAD_TA_REQ *req = (DADA_FP_LOAD_TA_REQ *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, req_sz);
    if (!req) {
        if (elf_buf) HeapFree(GetProcessHeap(), 0, elf_buf);
        return 1;
    }
    const char *def_name = "fpapp";
    if (ta_name_w && ta_name_w[0]) {
        for (size_t i = 0; i < 31u && ta_name_w[i]; i++) req->Name[i] = (uint8_t)ta_name_w[i];
    } else {
        memcpy(req->Name, def_name, 5u);
    }
    req->ElfSize = (df_u32)elf_size;
    if (elf_size > 0u && elf_buf) {
        memcpy(req->ElfData, elf_buf, elf_size);
    }
    if (elf_buf) HeapFree(GetProcessHeap(), 0, elf_buf);

    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) { HeapFree(GetProcessHeap(), 0, req); return 1; }
    DADA_FP_LOAD_TA_REP rep;
    memset(&rep, 0, sizeof(rep));
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, ioctl_code, req, (DWORD)req_sz, &rep, sizeof(rep), &got, NULL);
    CloseHandle(h);
    HeapFree(GetProcessHeap(), 0, req);
    if (!ok) {
        ps("ERROR: "); ps(label); ps(" IOCTL failed err="); pu32(GetLastError()); ps("\n");
        return 1;
    }
    ps(label); ps(": nt="); px32((uint32_t)rep.NtStatus); ps(" qtee="); pi32(rep.QteeResult);
    ps(" lookup="); pu32(rep.LookupState); ps(" appObj="); px32(rep.AppObjId);
    ps(" slot="); pu32(rep.TaMemSlot); ps("\n");
    return (rep.NtStatus == 0 && rep.QteeResult == 0) ? 0 : 1;
}

static int cmd_load_ta(const WCHAR *mdt_path, const WCHAR *ta_name_w) {
    return load_ta_common(DADA_FP_DIAG_LOAD_TA_IOCTL, "load-ta", mdt_path, ta_name_w);
}

static int cmd_aux_load(const WCHAR *mdt_path, const WCHAR *ta_name_w) {
    return load_ta_common(DADA_FP_DIAG_AUX_LOAD_TA_IOCTL, "aux-load", mdt_path, ta_name_w);
}

static int cmd_probe(void) {
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) return 1;
    DADA_FP_PROBE_ID_REP rep;
    memset(&rep, 0, sizeof(rep));
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_PROBE_ID_IOCTL, NULL, 0, &rep, sizeof(rep), &got, NULL);
    CloseHandle(h);
    if (!ok) {
        ps("ERROR: PROBE_ID_IOCTL failed err="); pu32(GetLastError()); ps("\n");
        return 1;
    }
    ps("probe: nt="); px32((uint32_t)rep.NtStatus); ps(" qtee="); pi32(rep.QteeResult);
    ps(" chipId="); px32(rep.ChipId); ps(" matched="); pu32(rep.Matched); ps("\n");
    return rep.Matched ? 0 : 1;
}

static int send_qfp_cmd(const uint8_t *req_data, uint32_t req_len, uint8_t *rsp_data, uint32_t rsp_len,
                        int32_t *nt_out, int32_t *scm_out, int32_t *qtee_out) {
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
        if (scm_out) *scm_out = rep->ScmRet;
        if (qtee_out) *qtee_out = rep->QteeResult;
        if (rsp_data && rsp_len > 0u) memcpy(rsp_data, rep->Data, rsp_len);
    }
    HeapFree(GetProcessHeap(), 0, req);
    HeapFree(GetProcessHeap(), 0, rep);
    return ok ? 1 : 0;
}

static void phex(const uint8_t *buf, size_t len) {
    for (size_t i = 0; i < len; i++) {
        if (i && (i % 16u) == 0u) ps("\n    ");
        else if (i) ps(" ");
        px8(buf[i]);
    }
}

static int cmd_open_fw(void) {
    uint32_t stage = 1u;
    int32_t retry = 0;
    for (uint32_t iter = 0; iter < 16u; iter++) {
        uint8_t req[FP_QFP_OPEN_FW_REQ_SIZE];
        uint8_t rsp[FP_QFP_OPEN_FW_RSP_SIZE];
        memset(rsp, 0, sizeof(rsp));
        FpProtoBuildOpenFramework(req, sizeof(req), stage, retry, (uint64_t)(iter + 1u));
        int32_t nt = 0, scm = 0, qtee = 0;
        if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &scm, &qtee)) {
            ps("open-fw: IOCTL failed\n");
            return 1;
        }
        FP_QFP_OPEN_FW_RSP out;
        FpProtoParseOpenFramework(rsp, sizeof(rsp), &out);
        ps("open-fw["); pu32(iter); ps("] reqStage="); pu32(stage);
        ps(" nt="); px32((uint32_t)nt); ps(" scm="); pi32(scm); ps(" qtee="); pi32(qtee);
        ps(" status="); pi32(out.status); ps(" ver="); pu32(out.supported_ver);
        ps(" tzVer="); pu32(out.framework_info[0]); ps("."); pu32(out.framework_info[1]);
        ps("."); pu32(out.framework_info[2]); ps("."); pu32(out.framework_info[3]);
        ps(" nextStage="); pu32(out.next_stage); ps(" retry="); pi32(out.retry_counter); ps("\n");
        if (nt != 0 || qtee != 0 || out.status != 0) return 1;
        if (out.next_stage == 0u || out.next_stage == 5u) return 0;
        if (out.next_stage == stage) {
            if (out.retry_counter <= 0) return 0;
            retry = out.retry_counter;
        } else { stage = out.next_stage; retry = 0; }
    }
    return 0;
}

static int cmd_props(void) {
    uint8_t req[FP_QFP_SENSOR_PROPS_REQ_SIZE];
    uint8_t rsp[FP_QFP_SENSOR_PROPS_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    FpProtoBuildGetSensorProps(req, sizeof(req), 2ULL);
    int32_t nt = 0, scm = 0, qtee = 0;
    if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &scm, &qtee)) {
        ps("props: IOCTL failed\n");
        return 1;
    }
    FP_QFP_SENSOR_PROPS_RSP out;
    FpProtoParseGetSensorProps(rsp, sizeof(rsp), &out);
    out.serial_no[31] = 0; out.otp_serial[31] = 0;
    out.hw_ver[63] = 0; out.fw_ver[63] = 0; out.sw_ver[255] = 0;
    ps("props: nt="); px32((uint32_t)nt); ps(" qtee="); pi32(qtee);
    ps(" status="); pi32(out.status); ps(" ver="); pu32(out.supported_ver);
    ps(" chipId="); px32(out.chip_id); ps(" maxEnroll="); pu32(out.max_enrollments); ps("\n");
    ps("  serial="); ps((const char *)out.serial_no);
    ps(" otp="); ps((const char *)out.otp_serial); ps("\n");
    ps("  hw="); ps((const char *)out.hw_ver);
    ps(" fw="); ps((const char *)out.fw_ver); ps("\n");
    ps("  sw="); ps((const char *)out.sw_ver); ps("\n");
    ps("  loc=("); pi32(out.loc_x); ps(","); pi32(out.loc_y);
    ps(") size="); pu32(out.loc_w); ps("x"); pu32(out.loc_h);
    ps(" shape="); pu32(out.shape); ps("\n");
    return (nt == 0 && qtee == 0 && out.status == 0) ? 0 : 1;
}

static int cmd_uid_raw(void) {
    uint8_t req[FP_QFP_CALIB_MFG_REQ_SIZE];
    uint8_t rsp[FP_QFP_CALIB_MFG_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    FpProtoBuildCalibFieldMfgGet(req, sizeof(req), 3ULL);
    int32_t nt = 0, scm = 0, qtee = 0;
    if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &scm, &qtee)) {
        ps("uid-raw: IOCTL failed\n");
        return 1;
    }
    ps("uid-raw: nt="); px32((uint32_t)nt); ps(" qtee="); pi32(qtee); ps("\n    ");
    phex(rsp, sizeof(rsp)); ps("\n");
    return 0;
}

static int cmd_air_cap(uint32_t flags) {
    uint8_t req[FP_QFP_AIR_CAPTURE_REQ_SIZE];
    uint8_t rsp[FP_QFP_AIR_CAPTURE_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    FpProtoBuildAirImageCapture(req, sizeof(req), flags, 4ULL);
    int32_t nt = 0, scm = 0, qtee = 0;
    if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &scm, &qtee)) {
        ps("air-cap: IOCTL failed\n");
        return 1;
    }
    FP_QFP_AIR_CAPTURE_RSP out;
    FpProtoParseAirImageCapture(rsp, sizeof(rsp), &out);
    ps("air-cap: flags="); px32(flags); ps(" nt="); px32((uint32_t)nt);
    ps(" qtee="); pi32(qtee); ps(" status="); pi32(out.status);
    ps(" ver="); pu32(out.supported_ver); ps("\n    ");
    phex(rsp, 64u); ps("\n");
    return (nt == 0 && qtee == 0 && out.status == 0) ? 0 : 1;
}

static void w_to_ascii(const WCHAR *w, char *dst, size_t cap) {
    size_t i = 0;
    if (w) {
        while (i + 1u < cap && w[i]) {
            dst[i] = (char)(w[i] & 0x7Fu);
            i++;
        }
    }
    dst[i] = '\0';
}

static int cmd_set_storage(const WCHAR *enrollee_w, const WCHAR *path_w) {
    char enrollee[37], path[256];
    w_to_ascii(enrollee_w ? enrollee_w : L"0", enrollee, sizeof(enrollee));
    w_to_ascii(path_w ? path_w : L"/data/vendor/misc/qti_fp/templates/", path, sizeof(path));
    uint8_t req[FP_QFP_SET_STORAGE_REQ_SIZE];
    uint8_t rsp[FP_QFP_SET_STORAGE_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    FpProtoBuildSetStoragePath(req, sizeof(req), enrollee, path, 10ULL);
    int32_t nt = 0, scm = 0, qtee = 0;
    if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &scm, &qtee)) {
        ps("set-storage: IOCTL failed\n");
        return 1;
    }
    FP_QFP_STATUS_RSP out;
    FpProtoParseStatusRsp(rsp, sizeof(rsp), &out);
    ps("set-storage: enrollee="); ps(enrollee); ps(" path="); ps(path);
    ps(" nt="); px32((uint32_t)nt); ps(" qtee="); pi32(qtee);
    ps(" status="); pi32(out.status); ps(" ver="); pu32(out.supported_ver); ps("\n");
    return (nt == 0 && qtee == 0 && out.status == 0) ? 0 : 1;
}

static int cmd_enroll_begin(const WCHAR *enrollee_w, uint32_t mode) {
    char enrollee[37];
    memset(enrollee, 0, sizeof(enrollee));
    w_to_ascii(enrollee_w ? enrollee_w : L"0", enrollee, sizeof(enrollee));
    uint8_t req[FP_QFP_ENROLL_BEGIN_REQ_SIZE];
    uint8_t rsp[FP_QFP_ENROLL_BEGIN_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    FpProtoBuildEnrollBegin(req, sizeof(req), mode, 0u, (const uint8_t *)enrollee, NULL, 11ULL);
    int32_t nt = 0, scm = 0, qtee = 0;
    if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &scm, &qtee)) {
        ps("enroll-begin: IOCTL failed\n");
        return 1;
    }
    FP_QFP_ENROLL_BEGIN_RSP out;
    FpProtoParseEnrollBegin(rsp, sizeof(rsp), &out);
    uint32_t nf = (uint32_t)out.data[0] | ((uint32_t)out.data[1] << 8) |
                  ((uint32_t)out.data[2] << 16) | ((uint32_t)out.data[3] << 24);
    char fid0[17];
    memcpy(fid0, out.data + 4u, 16u);
    fid0[16] = '\0';
    ps("enroll-begin: nt="); px32((uint32_t)nt); ps(" qtee="); pi32(qtee);
    ps(" status="); pi32(out.status); ps(" ver="); pu32(out.supported_ver);
    ps(" numFingers="); pu32(nf); ps(" fid0="); ps(fid0); ps("\n    ");
    phex(out.data, 48u); ps("\n");
    return (nt == 0 && qtee == 0 && out.status == 0) ? 0 : 1;
}

static int set_intr2(int high) {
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

static int cmd_intr2(uint32_t high) {
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) return 1;
    DADA_FP_POWER_REQ req;
    DADA_FP_POWER_REP rep;
    memset(&req, 0, sizeof(req));
    memset(&rep, 0, sizeof(rep));
    req.Intr2Mode = high ? 2u : 1u;
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_POWER_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &got, NULL);
    CloseHandle(h);
    if (!ok) { ps("intr2: IOCTL failed\n"); return 1; }
    ps("intr2: req="); pu32(high ? 1u : 0u); ps(" nt="); px32((uint32_t)rep.NtStatus);
    ps(" gpio76="); pu32(rep.Gpio76Out); ps(" gpio111="); pu32(rep.Gpio111Out); ps("\n");
    return (rep.NtStatus == 0) ? 0 : 1;
}

static uint64_t now_unix_ms(void) {
    FILETIME ft;
    GetSystemTimeAsFileTime(&ft);
    uint64_t t = ((uint64_t)ft.dwHighDateTime << 32) | (uint64_t)ft.dwLowDateTime;
    const uint64_t EPOCH_DIFF_100NS = 116444736000000000ULL;
    return (t > EPOCH_DIFF_100NS) ? ((t - EPOCH_DIFF_100NS) / 10000ULL) : 0ULL;
}

static int cmd_enroll_cap(uint32_t flags) {
    uint8_t req[FP_QFP_ENROLL_CAPTURE_REQ_SIZE];
    uint8_t rsp[FP_QFP_ENROLL_CAPTURE_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    uint8_t touch[40];
    uint64_t ts_ms = now_unix_ms();
    uint32_t touch_state = (flags == 2u) ? 0u : 1u; /* 1=DOWN, 0=UP */
    if (touch_state == 1u) { set_intr2(1); Sleep(10); }
    FpProtoBuildTouchInfo(touch, 1u, touch_state, 679u, 2488u, ts_ms);
    FpProtoBuildEnrollCapture(req, sizeof(req), 1u, touch, ts_ms);
    int32_t nt = 0, scm = 0, qtee = 0;
    int ok = send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &scm, &qtee);
    if (touch_state == 1u) { set_intr2(0); }
    if (!ok) {
        ps("enroll-cap: IOCTL failed\n");
        return 1;
    }
    FP_QFP_ENROLL_CAPTURE_RSP out;
    FpProtoParseEnrollCapture(rsp, sizeof(rsp), &out);
    int32_t res_st = (int32_t)(int8_t)out.enroll_result[0];
    int32_t res_info = (int32_t)(int8_t)out.enroll_result[1];
    uint32_t prog = (uint32_t)out.enroll_result[2];
    uint32_t cov = (uint32_t)out.enroll_result[3];
    ps("enroll-cap: nt="); px32((uint32_t)nt); ps(" qtee="); pi32(qtee);
    ps(" status="); pi32(out.status); ps(" ver="); pu32(out.supported_ver);
    ps(" resSt="); pi32(res_st); ps(" info="); pi32(res_info);
    ps(" prog="); pu32(prog); ps(" cov="); pu32(cov); ps("\n    ");
    phex(out.enroll_result, 32u); ps("\n");
    return (nt == 0 && qtee == 0 && out.status == 0) ? 0 : 1;
}

static int cmd_set_touch(uint32_t touch_state) {
    /* QFP cmd 358 (0x166), ver 1: setTouchInfoEventV1 (req 5136B, rsp 16B) */
    uint8_t *req = (uint8_t *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, 5136u);
    if (!req) return 1;
    uint8_t rsp[16];
    memset(rsp, 0, sizeof(rsp));
    uint64_t ts_ms = now_unix_ms();
    req[0] = 0x66u; req[1] = 0x01u; /* 358 */
    req[4] = 1u;                    /* ver = 1 */
    req[8] = 0u;                    /* mode = 0 */
    req[12] = 1u;                   /* num_touch_info = 1 */
    FpProtoBuildTouchInfo(req + 16u, 1u, touch_state, 679u, 2488u, ts_ms);
    int32_t nt = 0, scm = 0, qtee = 0;
    int ok = send_qfp_cmd(req, 5136u, rsp, sizeof(rsp), &nt, &scm, &qtee);
    HeapFree(GetProcessHeap(), 0, req);
    if (!ok) { ps("set-touch: IOCTL failed\n"); return 1; }
    int32_t st = (int32_t)((uint32_t)rsp[0] | ((uint32_t)rsp[1] << 8) |
                           ((uint32_t)rsp[2] << 16) | ((uint32_t)rsp[3] << 24));
    uint32_t ver = (uint32_t)rsp[4] | ((uint32_t)rsp[5] << 8) |
                   ((uint32_t)rsp[6] << 16) | ((uint32_t)rsp[7] << 24);
    uint32_t fstate = (uint32_t)rsp[12] | ((uint32_t)rsp[13] << 8) |
                      ((uint32_t)rsp[14] << 16) | ((uint32_t)rsp[15] << 24);
    ps("set-touch: state="); pu32(touch_state); ps(" nt="); px32((uint32_t)nt);
    ps(" qtee="); pi32(qtee); ps(" status="); pi32(st);
    ps(" ver="); pu32(ver); ps(" fingerState="); pu32(fstate); ps("\n    ");
    phex(rsp, sizeof(rsp)); ps("\n");
    return (nt == 0 && qtee == 0 && st == 0) ? 0 : 1;
}

static int cmd_set_fd(uint32_t mode) {
    /* QFP cmd 350 (0x15e), ver 2: setFingerDetectModeV2 (req 24B, rsp 8B) */
    uint8_t req[24], rsp[8];
    memset(req, 0, sizeof(req));
    memset(rsp, 0, sizeof(rsp));
    req[0] = 0x5Eu; req[1] = 0x01u; /* 350 */
    req[4] = 2u;                    /* ver = 2 */
    req[8] = (uint8_t)(mode & 0xFFu);
    req[9] = (uint8_t)((mode >> 8) & 0xFFu);
    req[10] = (uint8_t)((mode >> 16) & 0xFFu);
    req[11] = (uint8_t)((mode >> 24) & 0xFFu);
    uint64_t ts_ms = now_unix_ms();
    memcpy(req + 16u, &ts_ms, 8u);
    int32_t nt = 0, scm = 0, qtee = 0;
    if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &scm, &qtee)) {
        ps("set-fd: IOCTL failed\n");
        return 1;
    }
    FP_QFP_STATUS_RSP out;
    FpProtoParseStatusRsp(rsp, sizeof(rsp), &out);
    ps("set-fd: mode="); pu32(mode); ps(" nt="); px32((uint32_t)nt);
    ps(" qtee="); pi32(qtee); ps(" status="); pi32(out.status);
    ps(" ver="); pu32(out.supported_ver); ps("\n");
    return (nt == 0 && qtee == 0 && out.status == 0) ? 0 : 1;
}

static int cmd_enroll_loop(uint32_t max_secs) {
    if (max_secs == 0u || max_secs > 120u) max_secs = 30u;
    uint32_t max_iters = max_secs * 4u;
    int32_t last_st = -9999;
    uint32_t last_prog = 999u;
    set_intr2(1);
    Sleep(15);
    for (uint32_t i = 0; i < max_iters; i++) {
        uint8_t req[FP_QFP_ENROLL_CAPTURE_REQ_SIZE];
        uint8_t rsp[FP_QFP_ENROLL_CAPTURE_RSP_SIZE];
        memset(rsp, 0, sizeof(rsp));
        uint8_t touch[40];
        uint64_t ts_ms = now_unix_ms();
        FpProtoBuildTouchInfo(touch, 1u, 1u, 679u, 2488u, ts_ms);
        FpProtoBuildEnrollCapture(req, sizeof(req), 1u, touch, ts_ms);
        int32_t nt = 0, scm = 0, qtee = 0;
        if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &scm, &qtee)) {
            set_intr2(0);
            ps("enroll-loop: IOCTL failed\n");
            return 1;
        }
        FP_QFP_ENROLL_CAPTURE_RSP out;
        FpProtoParseEnrollCapture(rsp, sizeof(rsp), &out);
        int32_t res_st = (int32_t)(int8_t)out.enroll_result[0];
        int32_t res_info = (int32_t)(int8_t)out.enroll_result[1];
        uint32_t prog = (uint32_t)out.enroll_result[2];
        uint32_t cov = (uint32_t)out.enroll_result[3];
        if (i == 0u || res_st != last_st || prog != last_prog || (i % 12u) == 0u) {
            ps("  ["); pu32(i); ps("] status="); pi32(out.status);
            ps(" resSt="); pi32(res_st); ps(" info="); pi32(res_info);
            ps(" prog="); pu32(prog); ps(" cov="); pu32(cov); ps("\n");
            last_st = res_st;
            last_prog = prog;
        }
        if (out.status == 0 && prog >= 100u) {
            set_intr2(0);
            ps("enroll-loop: COMPLETE prog=100!\n");
            return 0;
        }
        Sleep(250);
    }
    set_intr2(0);
    ps("enroll-loop: timeout\n");
    return 1;
}

static int cmd_enroll_commit(uint32_t slot_mask) {
    uint8_t req[FP_QFP_ENROLL_COMMIT_REQ_SIZE];
    uint8_t rsp[FP_QFP_ENROLL_COMMIT_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    FpProtoBuildEnrollCommit(req, sizeof(req), (uint64_t)slot_mask, 13ULL);
    int32_t nt = 0, scm = 0, qtee = 0;
    if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &scm, &qtee)) {
        ps("enroll-commit: IOCTL failed\n");
        return 1;
    }
    FP_QFP_STATUS_RSP out;
    FpProtoParseStatusRsp(rsp, sizeof(rsp), &out);
    ps("enroll-commit: mask="); px32(slot_mask); ps(" nt="); px32((uint32_t)nt);
    ps(" qtee="); pi32(qtee); ps(" status="); pi32(out.status); ps(" ver="); pu32(out.supported_ver); ps("\n");
    return (nt == 0 && qtee == 0 && out.status == 0) ? 0 : 1;
}

static int cmd_enroll_cancel(void) {
    uint8_t req[FP_QFP_ENROLL_CANCEL_REQ_SIZE];
    uint8_t rsp[FP_QFP_ENROLL_CANCEL_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    FpProtoBuildEnrollCancel(req, sizeof(req), 14ULL);
    int32_t nt = 0, scm = 0, qtee = 0;
    if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &scm, &qtee)) {
        ps("enroll-cancel: IOCTL failed\n");
        return 1;
    }
    FP_QFP_STATUS_RSP out;
    FpProtoParseStatusRsp(rsp, sizeof(rsp), &out);
    ps("enroll-cancel: nt="); px32((uint32_t)nt); ps(" qtee="); pi32(qtee);
    ps(" status="); pi32(out.status); ps(" ver="); pu32(out.supported_ver); ps("\n");
    return (nt == 0 && qtee == 0 && out.status == 0) ? 0 : 1;
}

static int cmd_identify(const WCHAR *enrollee_w, uint32_t flags) {
    char enrollee[37];
    memset(enrollee, 0, sizeof(enrollee));
    w_to_ascii(enrollee_w ? enrollee_w : L"0", enrollee, sizeof(enrollee));
    uint8_t req[FP_QFP_IDENTIFY_REQ_SIZE];
    uint8_t rsp[FP_QFP_IDENTIFY_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    uint8_t touch[40];
    uint64_t ts_ms = now_unix_ms();
    set_intr2(1);
    Sleep(10);
    FpProtoBuildTouchInfo(touch, 1u, 1u, 679u, 2488u, ts_ms);
    FpProtoBuildIdentifyCapture(req, sizeof(req), flags, touch, (const uint8_t *)enrollee, ts_ms);
    int32_t nt = 0, scm = 0, qtee = 0;
    int ok = send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &scm, &qtee);
    set_intr2(0);
    if (!ok) {
        ps("identify: IOCTL failed\n");
        return 1;
    }
    FP_QFP_IDENTIFY_RSP out;
    FpProtoParseIdentifyCapture(rsp, sizeof(rsp), &out);
    char eid[38], fid[17];
    memcpy(eid, out.enrollee_id, 37u); eid[37] = '\0';
    memcpy(fid, out.finger_id, 16u); fid[16] = '\0';
    ps("identify: nt="); px32((uint32_t)nt); ps(" qtee="); pi32(qtee);
    ps(" status="); pi32(out.status); ps(" ver="); pu32(out.supported_ver);
    ps(" matched="); pu32(out.matched); ps(" enrollee="); ps(eid);
    ps(" finger="); ps(fid); ps(" type="); pu32(out.identify_type);
    ps(" lockout="); pu32(out.lockout_type); ps("\n    ");
    phex(rsp + 8u, 64u); ps("\n");
    return (nt == 0 && qtee == 0 && out.status == 0) ? 0 : 1;
}

static int cmd_delete_finger(const WCHAR *enrollee_w, const WCHAR *finger_w) {
    char enrollee[37], finger[16];
    w_to_ascii(enrollee_w ? enrollee_w : L"0", enrollee, sizeof(enrollee));
    w_to_ascii(finger_w ? finger_w : L"", finger, sizeof(finger));
    uint8_t req[FP_QFP_DELETE_FINGER_REQ_SIZE];
    uint8_t rsp[FP_QFP_DELETE_FINGER_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    FpProtoBuildDeleteFinger(req, sizeof(req), enrollee, finger, 16ULL);
    int32_t nt = 0, scm = 0, qtee = 0;
    if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &scm, &qtee)) {
        ps("delete-finger: IOCTL failed\n");
        return 1;
    }
    FP_QFP_STATUS_RSP out;
    FpProtoParseStatusRsp(rsp, sizeof(rsp), &out);
    ps("delete-finger: nt="); px32((uint32_t)nt); ps(" qtee="); pi32(qtee);
    ps(" status="); pi32(out.status); ps(" ver="); pu32(out.supported_ver); ps("\n");
    return (nt == 0 && qtee == 0 && out.status == 0) ? 0 : 1;
}

static int cmd_aux_lookup(const WCHAR *name_w) {
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) return 1;
    DADA_FP_LOAD_TA_REQ req;
    DADA_FP_LOAD_TA_REP rep;
    memset(&req, 0, sizeof(req));
    memset(&rep, 0, sizeof(rep));
    w_to_ascii(name_w ? name_w : L"keymaster64", (char *)req.Name, sizeof(req.Name));
    req.ElfSize = 0u;
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_AUX_LOAD_TA_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &got, NULL);
    CloseHandle(h);
    if (!ok) { ps("aux-lookup: IOCTL failed\n"); return 1; }
    ps("aux-lookup "); ps((const char *)req.Name); ps(": nt="); px32((uint32_t)rep.NtStatus);
    ps(" qtee="); pi32(rep.QteeResult); ps(" lookup="); pu32(rep.LookupState);
    ps(" appObj="); px32(rep.AppObjId); ps("\n");
    return (rep.NtStatus == 0 && rep.QteeResult == 0) ? 0 : 1;
}

static int cmd_pre_enroll(void) {
    uint8_t req[FP_QFP_PRE_ENROLL_REQ_SIZE];
    uint8_t rsp[FP_QFP_PRE_ENROLL_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    FpProtoBuildPreEnroll(req, sizeof(req));
    int32_t nt = 0, scm = 0, qtee = 0;
    if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &scm, &qtee)) { ps("pre-enroll: IOCTL failed\n"); return 1; }
    int32_t st = 0; uint32_t ver = 0; uint64_t ch = 0;
    FpProtoParseChallengeRsp(rsp, sizeof(rsp), &st, &ver, &ch);
    ps("pre-enroll: nt="); px32((uint32_t)nt); ps(" qtee="); pi32(qtee);
    ps(" status="); pi32(st); ps(" ver="); pu32(ver);
    ps(" challenge="); px32((uint32_t)(ch >> 32)); px32((uint32_t)ch); ps("\n");
    return (nt == 0 && qtee == 0 && st == 0) ? 0 : 1;
}

static int cmd_gen_challenge(void) {
    uint8_t req[FP_QFP_GEN_CHALLENGE_REQ_SIZE];
    uint8_t rsp[FP_QFP_GEN_CHALLENGE_RSP_SIZE];
    memset(rsp, 0, sizeof(rsp));
    FpProtoBuildGenerateChallenge(req, sizeof(req), 20ULL);
    int32_t nt = 0, scm = 0, qtee = 0;
    if (!send_qfp_cmd(req, sizeof(req), rsp, sizeof(rsp), &nt, &scm, &qtee)) { ps("gen-challenge: IOCTL failed\n"); return 1; }
    int32_t st = 0; uint32_t ver = 0; uint64_t ch = 0;
    FpProtoParseChallengeRsp(rsp, sizeof(rsp), &st, &ver, &ch);
    ps("gen-challenge: nt="); px32((uint32_t)nt); ps(" qtee="); pi32(qtee);
    ps(" status="); pi32(st); ps(" ver="); pu32(ver);
    ps(" challenge="); px32((uint32_t)(ch >> 32)); px32((uint32_t)ch); ps("\n");
    return (nt == 0 && qtee == 0 && st == 0) ? 0 : 1;
}

static int send_aux_cmd(const uint8_t *req_data, uint32_t req_len,
                        uint8_t *rsp_data, uint32_t rsp_len,
                        int32_t *nt_out, int32_t *scm_out, int32_t *qtee_out) {
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) return 0;
    size_t req_sz = offsetof(DADA_FP_SEND_CMD_REQ, Data) + req_len;
    size_t rep_sz = offsetof(DADA_FP_SEND_CMD_REP, Data) + rsp_len;
    DADA_FP_SEND_CMD_REQ *req = (DADA_FP_SEND_CMD_REQ *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, req_sz);
    DADA_FP_SEND_CMD_REP *rep = (DADA_FP_SEND_CMD_REP *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, rep_sz);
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
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_AUX_SEND_CMD_IOCTL, req, (DWORD)req_sz, rep, (DWORD)rep_sz, &got, NULL);
    CloseHandle(h);
    if (ok) {
        if (nt_out) *nt_out = rep->NtStatus;
        if (scm_out) *scm_out = rep->ScmRet;
        if (qtee_out) *qtee_out = rep->QteeResult;
        if (rsp_data && rsp_len > 0u) memcpy(rsp_data, rep->Data, rsp_len);
    }
    HeapFree(GetProcessHeap(), 0, req);
    HeapFree(GetProcessHeap(), 0, rep);
    return ok ? 1 : 0;
}

static int cmd_km_sync_key(void) {
    if (cmd_aux_lookup(L"keymaster64") != 0) return 1;
    uint8_t km_req[8];
    uint8_t km_rsp[1024];
    memset(km_rsp, 0, sizeof(km_rsp));
    /* keymaster64 cmd=0x205 (KEYMASTER_GET_AUTH_TOKEN_KEY), ver=2 */
    km_req[0] = 0x05; km_req[1] = 0x02; km_req[2] = 0x00; km_req[3] = 0x00;
    km_req[4] = 0x02; km_req[5] = 0x00; km_req[6] = 0x00; km_req[7] = 0x00;
    int32_t nt = 0, scm = 0, qtee = 0;
    if (!send_aux_cmd(km_req, sizeof(km_req), km_rsp, sizeof(km_rsp), &nt, &scm, &qtee)) {
        ps("km-sync-key: aux cmd IOCTL failed\n");
        return 1;
    }
    int32_t km_st = (int32_t)((uint32_t)km_rsp[0] | ((uint32_t)km_rsp[1] << 8) |
                              ((uint32_t)km_rsp[2] << 16) | ((uint32_t)km_rsp[3] << 24));
    uint32_t off = (uint32_t)km_rsp[4] | ((uint32_t)km_rsp[5] << 8) |
                   ((uint32_t)km_rsp[6] << 16) | ((uint32_t)km_rsp[7] << 24);
    uint32_t len = (uint32_t)km_rsp[8] | ((uint32_t)km_rsp[9] << 8) |
                   ((uint32_t)km_rsp[10] << 16) | ((uint32_t)km_rsp[11] << 24);
    ps("km-get-key: nt="); px32((uint32_t)nt); ps(" qtee="); pi32(qtee);
    ps(" km_st="); pi32(km_st); ps(" off="); pu32(off); ps(" len="); pu32(len); ps("\n    ");
    phex(km_rsp, 48u); ps("\n");
    if (nt != 0 || qtee != 0 || km_st != 0 || len == 0 || off + len > sizeof(km_rsp)) {
        return 1;
    }

    uint8_t fp_req[FP_QFP_SET_ENCAP_KEY_REQ_SIZE];
    uint8_t fp_rsp[FP_QFP_SET_ENCAP_KEY_RSP_SIZE];
    memset(fp_rsp, 0, sizeof(fp_rsp));
    FpProtoBuildSetEncapsulatedKey(fp_req, sizeof(fp_req), km_rsp + off, len, 21ULL);
    if (!send_qfp_cmd(fp_req, sizeof(fp_req), fp_rsp, sizeof(fp_rsp), &nt, &scm, &qtee)) {
        ps("set-encap-key: IOCTL failed\n");
        return 1;
    }
    FP_QFP_STATUS_RSP out;
    FpProtoParseStatusRsp(fp_rsp, sizeof(fp_rsp), &out);
    ps("set-encap-key: nt="); px32((uint32_t)nt); ps(" qtee="); pi32(qtee);
    ps(" status="); pi32(out.status); ps(" ver="); pu32(out.supported_ver); ps("\n");
    return (nt == 0 && qtee == 0 && out.status == 0) ? 0 : 1;
}

static void put_u32_le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint32_t get_u32_le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int send_km_svc_cmd(const uint8_t *req_data, uint32_t req_len,
                           uint8_t *rsp_data, uint32_t rsp_len,
                           uint32_t *actual_rsp_out,
                           int32_t *nt_out, int32_t *scm_out, int32_t *qtee_out) {
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) return 0;
    size_t req_sz = offsetof(DADA_FP_SEND_CMD_REQ, Data) + req_len;
    size_t rep_sz = offsetof(DADA_FP_SEND_CMD_REP, Data) + rsp_len;
    DADA_FP_SEND_CMD_REQ *req = (DADA_FP_SEND_CMD_REQ *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, req_sz);
    DADA_FP_SEND_CMD_REP *rep = (DADA_FP_SEND_CMD_REP *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, rep_sz);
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
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_KM_CMD_IOCTL, req, (DWORD)req_sz, rep, (DWORD)rep_sz, &got, NULL);
    CloseHandle(h);
    if (ok) {
        if (nt_out) *nt_out = rep->NtStatus;
        if (scm_out) *scm_out = rep->ScmRet;
        if (qtee_out) *qtee_out = rep->QteeResult;
        if (actual_rsp_out) *actual_rsp_out = rep->RspLen;
        if (rsp_data && rsp_len > 0u) memcpy(rsp_data, rep->Data, rsp_len);
    }
    HeapFree(GetProcessHeap(), 0, req);
    HeapFree(GetProcessHeap(), 0, rep);
    return ok ? 1 : 0;
}

static int cmd_auth_init(void) {
    uint8_t req[256], rsp[1024];
    size_t req_len = 0u;
    uint32_t actual = 0u;
    int32_t nt = 0, scm = 0, qtee = 0;

    /* 1. KeyMint 3.0 0x220e GET_HMAC_SHARING_PARAMETERS */
    FpKmBuildGetHmacParams(req, sizeof(req), &req_len);
    memset(rsp, 0, sizeof(rsp));
    if (!send_km_svc_cmd(req, (uint32_t)req_len, rsp, sizeof(rsp), &actual, &nt, &scm, &qtee)) {
        ps("auth-init: 0x220e IOCTL failed\n");
        return 1;
    }
    int32_t km_st = -1;
    uint8_t seed[32], nonce[32];
    int prc = FpKmParseGetHmacParams(rsp, actual ? actual : sizeof(rsp), &km_st, seed, nonce);
    ps("km-get-hmac(0x220e): nt="); px32((uint32_t)nt); ps(" qtee="); pi32(qtee);
    ps(" actual="); pu32(actual); ps(" km_st="); pi32(km_st); ps(" parse="); pi32(prc); ps("\n");
    if (nt != 0 || qtee != 0 || km_st != 0 || prc != FP_PROTO_OK) {
        ps("    "); phex(rsp, 64u); ps("\n");
        return 1;
    }

    /* 2. KeyMint 3.0 0x220f COMPUTE_SHARED_HMAC */
    FpKmBuildComputeSharedHmac(req, sizeof(req), seed, nonce, &req_len);
    memset(rsp, 0, sizeof(rsp));
    if (!send_km_svc_cmd(req, (uint32_t)req_len, rsp, sizeof(rsp), &actual, &nt, &scm, &qtee)) {
        ps("auth-init: 0x220f IOCTL failed\n");
        return 1;
    }
    km_st = (int32_t)get_u32_le(rsp);
    uint32_t cbor_len = get_u32_le(rsp + 4);
    ps("km-compute-hmac(0x220f): nt="); px32((uint32_t)nt); ps(" qtee="); pi32(qtee);
    ps(" km_st="); pi32(km_st); ps(" cborLen="); pu32(cbor_len); ps("\n    ");
    phex(rsp, 64u); ps("\n");
    if (nt != 0 || qtee != 0 || km_st != 0) return 1;

    /* 3. Sync encapsulated auth-token key from keymaster64 (0x205) -> fingerpr_da (342) */
    return cmd_km_sync_key();
}

static int cmd_auth_verify(void) {
    /* 1. fingerpr_da preEnroll (336) -> challenge */
    uint8_t pe_req[FP_QFP_PRE_ENROLL_REQ_SIZE];
    uint8_t pe_rsp[FP_QFP_PRE_ENROLL_RSP_SIZE];
    memset(pe_rsp, 0, sizeof(pe_rsp));
    FpProtoBuildPreEnroll(pe_req, sizeof(pe_req));
    int32_t nt = 0, scm = 0, qtee = 0;
    if (!send_qfp_cmd(pe_req, sizeof(pe_req), pe_rsp, sizeof(pe_rsp), &nt, &scm, &qtee)) {
        ps("auth-verify: pre-enroll IOCTL failed\n");
        return 1;
    }
    int32_t pe_st = 0; uint32_t pe_ver = 0; uint64_t challenge = 0ULL;
    FpProtoParseChallengeRsp(pe_rsp, sizeof(pe_rsp), &pe_st, &pe_ver, &challenge);
    ps("pre-enroll: st="); pi32(pe_st); ps(" ch="); px32((uint32_t)(challenge >> 32)); px32((uint32_t)challenge); ps("\n");
    if (nt != 0 || qtee != 0 || pe_st != 0) return 1;

    /* 2. Reuse saved Windows-only Gatekeeper handle if present, else enroll once (dedicated Windows UID) */
    static const uint32_t kWinGkUid = 0x57494E00u;
    static const uint8_t pw[] = "dada-winhello-gk-v1";
    static const WCHAR kGkHandlePath[] = L"C:\\ProgramData\\Dada\\Fp\\gk_handle.bin";
    uint8_t km_req[512], km_rsp[1024];
    size_t km_req_len = 0u;
    uint32_t actual = 0u;
    int32_t gk_st = -1;
    uint8_t handle[256];
    size_t handle_len = 0u;
    int prc = FP_PROTO_OK;

    {
        uint8_t *saved = NULL;
        size_t saved_len = 0u;
        if (read_entire_file(kGkHandlePath, &saved, &saved_len) && saved_len > 0u && saved_len <= sizeof(handle)) {
            memcpy(handle, saved, saved_len);
            handle_len = saved_len;
            HeapFree(GetProcessHeap(), 0, saved);
            ps("gk-handle: reused saved handleLen="); pu32((uint32_t)handle_len); ps("\n");
        } else if (saved) {
            HeapFree(GetProcessHeap(), 0, saved);
        }
    }

    if (handle_len == 0u) {
        FpKmBuildGkEnroll(km_req, sizeof(km_req), kWinGkUid, pw, sizeof(pw) - 1u, &km_req_len);
        memset(km_rsp, 0, sizeof(km_rsp));
        if (!send_km_svc_cmd(km_req, (uint32_t)km_req_len, km_rsp, sizeof(km_rsp), &actual, &nt, &scm, &qtee)) {
            ps("auth-verify: gk-enroll IOCTL failed\n");
            return 1;
        }
        prc = FpKmParseGkEnroll(km_rsp, actual ? actual : sizeof(km_rsp), &gk_st, handle, sizeof(handle), &handle_len);
        ps("gk-enroll(0x21001): nt="); px32((uint32_t)nt); ps(" qtee="); pi32(qtee);
        ps(" gk_st="); pi32(gk_st); ps(" parse="); pi32(prc); ps(" handleLen="); pu32((uint32_t)handle_len); ps("\n");
        if (nt != 0 || qtee != 0 || gk_st != 0 || prc != FP_PROTO_OK || handle_len == 0u) {
            ps("    "); phex(km_rsp, 64u); ps("\n");
            return 1;
        }
        HANDLE hf = CreateFileW(kGkHandlePath, GENERIC_WRITE, 0, NULL, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
        if (hf != INVALID_HANDLE_VALUE) {
            DWORD wr = 0;
            WriteFile(hf, handle, (DWORD)handle_len, &wr, NULL);
            CloseHandle(hf);
        }
    }

    /* 3. Gatekeeper Verify (0x00021002) -> HardwareAuthToken[80] */
    FpKmBuildGkVerify(km_req, sizeof(km_req), kWinGkUid, challenge, handle, handle_len, pw, sizeof(pw) - 1u, &km_req_len);
    memset(km_rsp, 0, sizeof(km_rsp));
    if (!send_km_svc_cmd(km_req, (uint32_t)km_req_len, km_rsp, sizeof(km_rsp), &actual, &nt, &scm, &qtee)) {
        ps("auth-verify: gk-verify IOCTL failed\n");
        return 1;
    }
    uint8_t hat[80];
    prc = FpKmParseGkVerify(km_rsp, actual ? actual : sizeof(km_rsp), &gk_st, hat);
    ps("gk-verify(0x21002): nt="); px32((uint32_t)nt); ps(" qtee="); pi32(qtee);
    ps(" gk_st="); pi32(gk_st); ps(" parse="); pi32(prc); ps("\n    ");
    phex(hat, 80u); ps("\n");
    if (nt != 0 || qtee != 0 || gk_st != 0 || prc != FP_PROTO_OK) {
        ps("  raw: "); phex(km_rsp, 64u); ps("\n");
        return 1;
    }

    /* 4. fingerpr_da verifyEnrollV2 (338) */
    uint8_t ve_req[FP_QFP_VERIFY_ENROLL_REQ_SIZE];
    uint8_t ve_rsp[FP_QFP_VERIFY_ENROLL_RSP_SIZE];
    memset(ve_rsp, 0, sizeof(ve_rsp));
    FpProtoBuildVerifyEnroll(ve_req, sizeof(ve_req), hat, 22ULL);
    if (!send_qfp_cmd(ve_req, sizeof(ve_req), ve_rsp, sizeof(ve_rsp), &nt, &scm, &qtee)) {
        ps("auth-verify: verifyEnroll IOCTL failed\n");
        return 1;
    }
    FP_QFP_STATUS_RSP out;
    FpProtoParseStatusRsp(ve_rsp, sizeof(ve_rsp), &out);
    ps("verify-enroll(338): nt="); px32((uint32_t)nt); ps(" qtee="); pi32(qtee);
    ps(" status="); pi32(out.status); ps(" ver="); pu32(out.supported_ver); ps("\n");
    return (nt == 0 && qtee == 0 && out.status == 0) ? 0 : 1;
}

static int cmd_km_hmac(void) {
    if (cmd_aux_lookup(L"keymaster64") != 0) return 1;
    uint8_t req[256], rsp[256];
    int32_t nt = 0, scm = 0, qtee = 0;

    /* 1. 0x219 GET_HMAC_SHARING_PARAMETERS */
    memset(req, 0, sizeof(req));
    memset(rsp, 0, sizeof(rsp));
    put_u32_le(req + 0, 0x219u);
    put_u32_le(req + 4, 2u);
    if (!send_aux_cmd(req, 8u, rsp, 128u, &nt, &scm, &qtee)) {
        ps("km-hmac: 0x219 IOCTL failed\n");
        return 1;
    }
    int32_t st = (int32_t)get_u32_le(rsp + 0);
    uint32_t seed_len = get_u32_le(rsp + 4);
    uint32_t nonce_len = get_u32_le(rsp + 8);
    ps("0x219: st="); pi32(st); ps(" seedLen="); pu32(seed_len); ps(" nonceLen="); pu32(nonce_len); ps("\n");
    if (st != 0 || seed_len > 64u || nonce_len != 32u) return 1;
    uint8_t seed[64], nonce[32];
    memcpy(seed, rsp + 12, seed_len);
    memcpy(nonce, rsp + 12 + seed_len, 32u);

    /* Try QTI 0x21a COMPUTE_SHARED_HMAC request layouts */
    /* Layout A: [cmd, ver, offset=16, len=4+4+4+seed_len+32] -> [count=1, seed_len, nonce_len, seed, nonce] */
    memset(req, 0, sizeof(req));
    memset(rsp, 0, sizeof(rsp));
    put_u32_le(req + 0, 0x21au);
    put_u32_le(req + 4, 2u);
    put_u32_le(req + 8, 16u);
    put_u32_le(req + 12, 12u + seed_len + 32u);
    put_u32_le(req + 16, 1u);
    put_u32_le(req + 20, seed_len);
    put_u32_le(req + 24, 32u);
    memcpy(req + 28, seed, seed_len);
    memcpy(req + 28 + seed_len, nonce, 32u);
    send_aux_cmd(req, 28u + seed_len + 32u, rsp, 128u, &nt, &scm, &qtee);
    ps("0x21a[A]: st="); pi32((int32_t)get_u32_le(rsp)); ps("\n    "); phex(rsp, 48u); ps("\n");

    if ((int32_t)get_u32_le(rsp) != 0) {
        /* Layout B: [cmd, ver, count=1, seed_len, nonce_len, seed, nonce] */
        memset(req, 0, sizeof(req));
        memset(rsp, 0, sizeof(rsp));
        put_u32_le(req + 0, 0x21au);
        put_u32_le(req + 4, 2u);
        put_u32_le(req + 8, 1u);
        put_u32_le(req + 12, seed_len);
        put_u32_le(req + 16, 32u);
        memcpy(req + 20, seed, seed_len);
        memcpy(req + 20 + seed_len, nonce, 32u);
        send_aux_cmd(req, 20u + seed_len + 32u, rsp, 128u, &nt, &scm, &qtee);
        ps("0x21a[B]: st="); pi32((int32_t)get_u32_le(rsp)); ps("\n    "); phex(rsp, 48u); ps("\n");
    }

    if ((int32_t)get_u32_le(rsp) != 0) {
        /* Layout C: [cmd, ver, params_offset=16, params_count=1] + [seed_len, seed[32], nonce_len, nonce[32]] */
        memset(req, 0, sizeof(req));
        memset(rsp, 0, sizeof(rsp));
        put_u32_le(req + 0, 0x21au);
        put_u32_le(req + 4, 2u);
        put_u32_le(req + 8, 16u);
        put_u32_le(req + 12, 1u);
        put_u32_le(req + 16, seed_len);
        memcpy(req + 20, seed, seed_len);
        put_u32_le(req + 20 + seed_len, 32u);
        memcpy(req + 24 + seed_len, nonce, 32u);
        send_aux_cmd(req, 24u + seed_len + 32u, rsp, 128u, &nt, &scm, &qtee);
        ps("0x21a[C]: st="); pi32((int32_t)get_u32_le(rsp)); ps("\n    "); phex(rsp, 48u); ps("\n");
    }

    if ((int32_t)get_u32_le(rsp) != 0) {
        /* Layout D: [cmd, ver, count=1, offset=16, len=72] + [seed_len, nonce_len, seed, nonce] */
        memset(req, 0, sizeof(req));
        memset(rsp, 0, sizeof(rsp));
        put_u32_le(req + 0, 0x21au);
        put_u32_le(req + 4, 2u);
        put_u32_le(req + 8, 1u);
        put_u32_le(req + 12, 20u);
        put_u32_le(req + 16, 8u + seed_len + 32u);
        put_u32_le(req + 20, seed_len);
        put_u32_le(req + 24, 32u);
        memcpy(req + 28, seed, seed_len);
        memcpy(req + 28 + seed_len, nonce, 32u);
        send_aux_cmd(req, 28u + seed_len + 32u, rsp, 128u, &nt, &scm, &qtee);
        ps("0x21a[D]: st="); pi32((int32_t)get_u32_le(rsp)); ps("\n    "); phex(rsp, 48u); ps("\n");
    }

    if ((int32_t)get_u32_le(rsp) != 0) {
        /* Layout E: [cmd, ver, offset=16, len=72, seed_len, nonce_len, seed, nonce] */
        memset(req, 0, sizeof(req));
        memset(rsp, 0, sizeof(rsp));
        put_u32_le(req + 0, 0x21au);
        put_u32_le(req + 4, 2u);
        put_u32_le(req + 8, 16u);
        put_u32_le(req + 12, 8u + seed_len + 32u);
        put_u32_le(req + 16, seed_len);
        put_u32_le(req + 20, 32u);
        memcpy(req + 24, seed, seed_len);
        memcpy(req + 24 + seed_len, nonce, 32u);
        send_aux_cmd(req, 24u + seed_len + 32u, rsp, 128u, &nt, &scm, &qtee);
        ps("0x21a[E]: st="); pi32((int32_t)get_u32_le(rsp)); ps("\n    "); phex(rsp, 48u); ps("\n");
    }

    return 0;
}

static int cmd_aux_cmd(int argc, WCHAR *argv[]) {
    if (argc < 4) {
        ps("Usage: aux-cmd <rsp_len> <u32_0> [u32_1 ...]\n");
        return 1;
    }
    uint32_t rsp_len = parse_wu32(argv[2], 64u);
    if (rsp_len == 0u || rsp_len > 4096u) rsp_len = 64u;
    uint32_t nwords = (uint32_t)(argc - 3);
    if (nwords > 12u) nwords = 12u;
    uint8_t req[64];
    memset(req, 0, sizeof(req));
    for (uint32_t i = 0; i < nwords; i++) {
        uint32_t w = parse_wu32(argv[3 + (int)i], 0u);
        req[i * 4u + 0u] = (uint8_t)(w & 0xFFu);
        req[i * 4u + 1u] = (uint8_t)((w >> 8) & 0xFFu);
        req[i * 4u + 2u] = (uint8_t)((w >> 16) & 0xFFu);
        req[i * 4u + 3u] = (uint8_t)((w >> 24) & 0xFFu);
    }
    uint8_t *rsp = (uint8_t *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, rsp_len);
    if (!rsp) return 1;
    int32_t nt = 0, scm = 0, qtee = 0;
    int ok = send_aux_cmd(req, nwords * 4u, rsp, rsp_len, &nt, &scm, &qtee);
    if (!ok) {
        ps("aux-cmd: IOCTL failed\n");
        HeapFree(GetProcessHeap(), 0, rsp);
        return 1;
    }
    int32_t st0 = (int32_t)((uint32_t)rsp[0] | ((uint32_t)rsp[1] << 8) |
                            ((uint32_t)rsp[2] << 16) | ((uint32_t)rsp[3] << 24));
    ps("aux-cmd: nt="); px32((uint32_t)nt); ps(" scm="); pi32(scm); ps(" qtee="); pi32(qtee);
    ps(" w0="); pi32(st0); ps(" ("); px32((uint32_t)st0); ps(")\n    ");
    phex(rsp, rsp_len > 96u ? 96u : rsp_len); ps("\n");
    HeapFree(GetProcessHeap(), 0, rsp);
    return (nt == 0 && qtee == 0) ? 0 : 1;
}

static int cmd_uid(void) {
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) return 1;
    DADA_FP_READ_UID_REP rep;
    memset(&rep, 0, sizeof(rep));
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_READ_UID_IOCTL, NULL, 0, &rep, sizeof(rep), &got, NULL);
    CloseHandle(h);
    if (!ok) {
        ps("ERROR: READ_UID_IOCTL failed err="); pu32(GetLastError()); ps("\n");
        return 1;
    }
    rep.Uid[31] = 0;
    ps("uid: nt="); px32((uint32_t)rep.NtStatus); ps(" qtee="); pi32(rep.QteeResult);
    ps(" status="); pi32(rep.Status); ps(" uid="); ps((const char *)rep.Uid); ps("\n");
    return (rep.NtStatus == 0 && rep.QteeResult == 0 && rep.Status == 0) ? 0 : 1;
}

static int cmd_scan_probe(uint32_t arg1, uint32_t arg2) {
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) return 1;
    DADA_FP_SCAN_REQ req = { arg1, arg2 };
    DADA_FP_SCAN_REP rep;
    memset(&rep, 0, sizeof(rep));
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_SCAN_PROBE_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &got, NULL);
    CloseHandle(h);
    if (!ok) {
        ps("ERROR: SCAN_PROBE_IOCTL failed err="); pu32(GetLastError()); ps("\n");
        return 1;
    }
    ps("scan-probe: nt="); px32((uint32_t)rep.NtStatus); ps(" qtee="); pi32(rep.QteeResult);
    ps(" status="); pi32(rep.Status); ps(" images="); pu32(rep.ImageCount);
    ps(" totalBytes="); pu32(rep.TotalBytes); ps(" head=");
    for (uint32_t i = 0; i < 16u; i++) px8(rep.FirstBytes[i]);
    ps("\n");
    return (rep.NtStatus == 0 && rep.QteeResult == 0) ? 0 : 1;
}

static int cmd_finger(uint32_t st, uint32_t x, uint32_t y, uint32_t id) {
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) return 1;
    DADA_FP_FINGER_REQ req = { st, x, y, id };
    DADA_FP_BLANK_REP rep;
    memset(&rep, 0, sizeof(rep));
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_TRIGGER_FINGER_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &got, NULL);
    CloseHandle(h);
    if (!ok) {
        ps("ERROR: TRIGGER_FINGER_IOCTL failed err="); pu32(GetLastError()); ps("\n");
        return 1;
    }
    ps("finger: state="); pu32(st); ps(" x="); pu32(x); ps(" y="); pu32(y);
    ps(" nt="); px32((uint32_t)rep.NtStatus); ps("\n");
    return 0;
}

static int cmd_listener(uint32_t lid, uint32_t shm_size) {
    HANDLE h = open_diag();
    if (h == INVALID_HANDLE_VALUE) return 1;
    DADA_FP_LISTENER_REQ req = { lid, shm_size ? shm_size : 20480u };
    DADA_FP_LISTENER_REP rep;
    memset(&rep, 0, sizeof(rep));
    DWORD got = 0;
    BOOL ok = DeviceIoControl(h, DADA_FP_DIAG_LISTENER_CREATE_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &got, NULL);
    CloseHandle(h);
    if (!ok) {
        ps("ERROR: LISTENER_CREATE_IOCTL failed err="); pu32(GetLastError()); ps("\n");
        return 1;
    }
    ps("listener: lid="); pu32(lid); ps(" nt="); px32((uint32_t)rep.NtStatus);
    ps(" qtee="); pi32(rep.QteeResult); ps(" slot="); pu32(rep.ShmSlot);
    ps(" cbo="); px32(rep.CboObjId); ps(" mem="); px32(rep.MemObjId);
    ps(" sz="); pu32(rep.ShmSize); ps(" reused="); pu32(rep.Reused); ps("\n");
    return 0;
}

static int cmd_wbdi_attrs(void) {
    HANDLE h = open_wbdi();
    if (h == INVALID_HANDLE_VALUE) return 1;
    DWORD need = 0, got = 0;
    BOOL ok = DeviceIoControl(h, IOCTL_BIOMETRIC_GET_ATTRIBUTES, NULL, 0, &need, sizeof(need), &got, NULL);
    if (!ok || need < sizeof(WINBIO_SENSOR_ATTRIBUTES)) {
        ps("ERROR: GET_ATTRIBUTES probe failed err="); pu32(GetLastError()); ps("\n");
        CloseHandle(h);
        return 1;
    }
    WINBIO_SENSOR_ATTRIBUTES *attrs = (WINBIO_SENSOR_ATTRIBUTES *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, need);
    if (!attrs) { CloseHandle(h); return 1; }
    ok = DeviceIoControl(h, IOCTL_BIOMETRIC_GET_ATTRIBUTES, NULL, 0, attrs, need, &got, NULL);
    CloseHandle(h);
    if (!ok) {
        ps("ERROR: GET_ATTRIBUTES read failed err="); pu32(GetLastError()); ps("\n");
        HeapFree(GetProcessHeap(), 0, attrs);
        return 1;
    }
    ps("wbdi-attrs: payload="); pu32(attrs->PayloadSize); ps(" hr="); px32((uint32_t)attrs->WinBioHresult);
    ps(" type="); pu32(attrs->SensorType); ps(" sub="); pu32(attrs->SensorSubType);
    ps(" caps="); px32(attrs->Capabilities); ps(" fmts="); pu32(attrs->SupportedFormatEntries); ps("\n");
    ps("  mfg="); pw(attrs->ManufacturerName); ps(" model="); pw(attrs->ModelName);
    ps(" serial="); pw(attrs->SerialNumber); ps("\n");
    HeapFree(GetProcessHeap(), 0, attrs);
    return 0;
}

static int cmd_wbdi_status(void) {
    HANDLE h = open_wbdi();
    if (h == INVALID_HANDLE_VALUE) return 1;
    WINBIO_DIAGNOSTICS diag;
    WINBIO_CALIBRATION_INFO cal;
    WINBIO_BLANK_PAYLOAD rst;
    DWORD got = 0;
    memset(&diag, 0, sizeof(diag));
    memset(&cal, 0, sizeof(cal));
    memset(&rst, 0, sizeof(rst));

    BOOL ok1 = DeviceIoControl(h, IOCTL_BIOMETRIC_GET_SENSOR_STATUS, NULL, 0, &diag, sizeof(diag), &got, NULL);
    BOOL ok2 = DeviceIoControl(h, IOCTL_BIOMETRIC_CALIBRATE, NULL, 0, &cal, sizeof(cal), &got, NULL);
    BOOL ok3 = DeviceIoControl(h, IOCTL_BIOMETRIC_RESET, NULL, 0, &rst, sizeof(rst), &got, NULL);
    CloseHandle(h);

    ps("wbdi-status: status_ok="); pu32(ok1 ? 1u : 0u); ps(" sensorSt="); pu32(diag.SensorStatus);
    ps(" hr="); px32((uint32_t)diag.WinBioHresult); ps(" cal_ok="); pu32(ok2 ? 1u : 0u);
    ps(" rst_ok="); pu32(ok3 ? 1u : 0u); ps("\n");
    return (ok1 && ok2 && ok3) ? 0 : 1;
}

static int cmd_capture(void) {
    HANDLE h = open_wbdi();
    if (h == INVALID_HANDLE_VALUE) return 1;

    WINBIO_CAPTURE_PARAMETERS params;
    memset(&params, 0, sizeof(params));
    params.PayloadSize = sizeof(params);
    params.Purpose = WINBIO_PURPOSE_IDENTIFY;
    params.Format.Owner = WINBIO_ANSI_381_FORMAT_OWNER;
    params.Format.Type = WINBIO_ANSI_381_FORMAT_TYPE;
    params.Flags = WINBIO_DATA_FLAG_PROCESSED;

    DWORD need = 0, got = 0;
    BOOL ok = DeviceIoControl(h, IOCTL_BIOMETRIC_CAPTURE_DATA, &params, sizeof(params), &need, sizeof(need), &got, NULL);
    if (!ok || need < sizeof(WINBIO_CAPTURE_DATA)) {
        ps("ERROR: CAPTURE_DATA probe failed err="); pu32(GetLastError()); ps("\n");
        CloseHandle(h);
        return 1;
    }

    uint8_t *buf = (uint8_t *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, need);
    if (!buf) { CloseHandle(h); return 1; }
    ok = DeviceIoControl(h, IOCTL_BIOMETRIC_CAPTURE_DATA, &params, sizeof(params), buf, need, &got, NULL);
    CloseHandle(h);
    if (!ok) {
        ps("ERROR: CAPTURE_DATA failed err="); pu32(GetLastError()); ps("\n");
        HeapFree(GetProcessHeap(), 0, buf);
        return 1;
    }

    WINBIO_CAPTURE_DATA *cd = (WINBIO_CAPTURE_DATA *)buf;
    ps("capture: bytes="); pu32(got); ps(" hr="); px32((uint32_t)cd->WinBioHresult);
    ps(" sensorSt="); pu32(cd->SensorStatus); ps(" reject="); pu32(cd->RejectDetail);
    ps(" birSz="); pu32(cd->CaptureData.Size); ps("\n");
    HeapFree(GetProcessHeap(), 0, buf);
    return 0;
}

static int cmd_winbio_enum(void) {
    PWINBIO_UNIT_SCHEMA units = NULL;
    SIZE_T unit_cnt = 0;
    HRESULT hr = WinBioEnumBiometricUnits(WINBIO_TYPE_FINGERPRINT, &units, &unit_cnt);
    ps("winbio-enum: units hr="); px32((uint32_t)hr); ps(" count="); pu32((uint32_t)unit_cnt); ps("\n");
    if (SUCCEEDED(hr) && units) {
        for (SIZE_T i = 0; i < unit_cnt; i++) {
            ps("  unit["); pu32((uint32_t)i); ps("] id="); pu32(units[i].UnitId);
            ps(" pool="); pu32(units[i].PoolType); ps(" model="); pw(units[i].Model);
            ps(" serial="); pw(units[i].SerialNumber); ps("\n");
        }
        WinBioFree(units);
    }

    PWINBIO_STORAGE_SCHEMA dbs = NULL;
    SIZE_T db_cnt = 0;
    HRESULT hr2 = WinBioEnumDatabases(WINBIO_TYPE_FINGERPRINT, &dbs, &db_cnt);
    ps("winbio-enum: dbs hr="); px32((uint32_t)hr2); ps(" count="); pu32((uint32_t)db_cnt); ps("\n");
    if (SUCCEEDED(hr2) && dbs) {
        WinBioFree(dbs);
    }
    return SUCCEEDED(hr) ? 0 : 1;
}

void mainCRTStartup(void) {
    gOut = GetStdHandle(STD_OUTPUT_HANDLE);

    WCHAR *cmd_buf = (WCHAR *)HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, 2048u * sizeof(WCHAR));
    if (!cmd_buf) ExitProcess(1);
    WCHAR *argv[16];
    int argc = parse_args_w(cmd_buf, 2048u, argv, 16);

    int rc = 0;
    if (argc < 2 || w_eq_ascii(argv[1], "snapshot")) {
        rc = cmd_snapshot();
    } else if (w_eq_ascii(argv[1], "power")) {
        rc = cmd_power(argc >= 3 ? argv[2] : L"");
    } else if (w_eq_ascii(argv[1], "intr2")) {
        rc = cmd_intr2(argc >= 3 ? parse_wu32(argv[2], 1u) : 1u);
    } else if (w_eq_ascii(argv[1], "qtee-init")) {
        rc = cmd_qtee_init();
    } else if (w_eq_ascii(argv[1], "load-ta")) {
        rc = cmd_load_ta(argc >= 3 ? argv[2] : NULL, argc >= 4 ? argv[3] : NULL);
    } else if (w_eq_ascii(argv[1], "probe")) {
        rc = cmd_probe();
    } else if (w_eq_ascii(argv[1], "uid")) {
        rc = cmd_uid();
    } else if (w_eq_ascii(argv[1], "uid-raw")) {
        rc = cmd_uid_raw();
    } else if (w_eq_ascii(argv[1], "open-fw")) {
        rc = cmd_open_fw();
    } else if (w_eq_ascii(argv[1], "props")) {
        rc = cmd_props();
    } else if (w_eq_ascii(argv[1], "air-cap")) {
        rc = cmd_air_cap(argc >= 3 ? parse_wu32(argv[2], 0u) : 0u);
    } else if (w_eq_ascii(argv[1], "set-storage")) {
        rc = cmd_set_storage(argc >= 3 ? argv[2] : NULL, argc >= 4 ? argv[3] : NULL);
    } else if (w_eq_ascii(argv[1], "enroll-begin")) {
        rc = cmd_enroll_begin(argc >= 3 ? argv[2] : NULL, argc >= 4 ? parse_wu32(argv[3], 1u) : 1u);
    } else if (w_eq_ascii(argv[1], "enroll-cap")) {
        rc = cmd_enroll_cap(argc >= 3 ? parse_wu32(argv[2], 0u) : 0u);
    } else if (w_eq_ascii(argv[1], "enroll-loop")) {
        rc = cmd_enroll_loop(argc >= 3 ? parse_wu32(argv[2], 30u) : 30u);
    } else if (w_eq_ascii(argv[1], "set-touch")) {
        rc = cmd_set_touch(argc >= 3 ? parse_wu32(argv[2], 1u) : 1u);
    } else if (w_eq_ascii(argv[1], "set-fd")) {
        rc = cmd_set_fd(argc >= 3 ? parse_wu32(argv[2], 1u) : 1u);
    } else if (w_eq_ascii(argv[1], "enroll-commit")) {
        rc = cmd_enroll_commit(argc >= 3 ? parse_wu32(argv[2], 1u) : 1u);
    } else if (w_eq_ascii(argv[1], "enroll-cancel")) {
        rc = cmd_enroll_cancel();
    } else if (w_eq_ascii(argv[1], "identify")) {
        rc = cmd_identify(argc >= 3 ? argv[2] : NULL, argc >= 4 ? parse_wu32(argv[3], 0u) : 0u);
    } else if (w_eq_ascii(argv[1], "delete-finger")) {
        rc = cmd_delete_finger(argc >= 3 ? argv[2] : NULL, argc >= 4 ? argv[3] : NULL);
    } else if (w_eq_ascii(argv[1], "aux-lookup")) {
        rc = cmd_aux_lookup(argc >= 3 ? argv[2] : L"keymaster64");
    } else if (w_eq_ascii(argv[1], "aux-load")) {
        rc = cmd_aux_load(argc >= 3 ? argv[2] : NULL, argc >= 4 ? argv[3] : L"gatekeeper");
    } else if (w_eq_ascii(argv[1], "aux-cmd")) {
        rc = cmd_aux_cmd(argc, argv);
    } else if (w_eq_ascii(argv[1], "pre-enroll")) {
        rc = cmd_pre_enroll();
    } else if (w_eq_ascii(argv[1], "gen-challenge")) {
        rc = cmd_gen_challenge();
    } else if (w_eq_ascii(argv[1], "km-sync-key")) {
        rc = cmd_km_sync_key();
    } else if (w_eq_ascii(argv[1], "km-hmac")) {
        rc = cmd_km_hmac();
    } else if (w_eq_ascii(argv[1], "auth-init")) {
        rc = cmd_auth_init();
    } else if (w_eq_ascii(argv[1], "auth-verify")) {
        rc = cmd_auth_verify();
    } else if (w_eq_ascii(argv[1], "scan-probe")) {
        rc = cmd_scan_probe(argc >= 3 ? parse_wu32(argv[2], 0u) : 0u,
                            argc >= 4 ? parse_wu32(argv[3], 0u) : 0u);
    } else if (w_eq_ascii(argv[1], "capture")) {
        rc = cmd_capture();
    } else if (w_eq_ascii(argv[1], "finger")) {
        rc = cmd_finger(argc >= 3 ? parse_wu32(argv[2], 1u) : 1u,
                        argc >= 4 ? parse_wu32(argv[3], 540u) : 540u,
                        argc >= 5 ? parse_wu32(argv[4], 1900u) : 1900u,
                        argc >= 6 ? parse_wu32(argv[5], 1u) : 1u);
    } else if (w_eq_ascii(argv[1], "listener")) {
        rc = cmd_listener(argc >= 3 ? parse_wu32(argv[2], 8192u) : 8192u,
                          argc >= 4 ? parse_wu32(argv[3], 20480u) : 20480u);
    } else if (w_eq_ascii(argv[1], "wbdi-attrs")) {
        rc = cmd_wbdi_attrs();
    } else if (w_eq_ascii(argv[1], "wbdi-status")) {
        rc = cmd_wbdi_status();
    } else if (w_eq_ascii(argv[1], "winbio-enum")) {
        rc = cmd_winbio_enum();
    } else {
        ps("Commands: snapshot | power <on|off|cycle|reset> | qtee-init | load-ta [mdt] [name] | probe | uid | scan-probe | capture | finger <state> [x] [y] [id] | listener <id> [sz] | wbdi-attrs | wbdi-status | winbio-enum\n");
        rc = 1;
    }

    HeapFree(GetProcessHeap(), 0, cmd_buf);
    ExitProcess((UINT)rc);
}

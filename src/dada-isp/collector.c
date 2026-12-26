/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Freestanding ARM64 user-mode CLI collector for \\.\DadaIsp (ROOT\DADAISP).
 * Usage:
 *   dada_isp_collector snapshot
 *   dada_isp_collector boot-icp [0|1|both]
 *   dada_isp_collector ping [0|1]
 *   dada_isp_collector shutdown [0|1|both]
 *   dada_isp_collector probe-sensor [wide|tele|ultra|front]
 *   dada_isp_collector ofe-frame [wide|tele|ultra|front] [disp] [cfgonly] [dryrun] [stripe256] [nodemosaic] [noconv21] [noiq] [hostcdm] [pa8] [w=N] [h=N] [timeout=N]
 *   dada_isp_collector ipe-frame|isp-chain [wide|tele|ultra|front] [video] [cfgonly] [pa8] [opmode=rt] [mux0] [mux=N] [topo=N] [dsfmt=N] [refds[=0|1|0x40|0x70]] [inds[=0|1]] [inref[=0|1]] [w=N] [h=N] [timeout=N]
 *   dada_isp_collector stream-test [wide|tele|ultra|front] [ofe] [ipe] [isp|hw] [still] [flash] [l8] [ois] [w=N] [h=N] [fps=N] [slots=N] [frames=N] [dump=PATH]
 *   dada_isp_collector 3a [wide|tele|ultra|front] [set|af] [ae=N] [awb=N] [afmode=N] [exp=N] [gain=N] [rgain=N] [ggain=N] [bgain=N] [dac=N]
 */
#include <stdint.h>
#include <stddef.h>
#include "abi.h"
#include "hfi_proto.h"
#include "../dada-smmu/abi.h"

#define DADA_SMMU_DOS_NAME_WIN32 L"\\\\.\\DadaSmmu"

typedef void *HANDLE;
typedef int BOOL;
typedef uint16_t WCHAR;
#define INVALID_HANDLE_VALUE ((HANDLE)(intptr_t)-1)
#define STD_OUTPUT_HANDLE    ((uint32_t)-11)
#define GENERIC_READ         0x80000000u
#define GENERIC_WRITE        0x40000000u
#define CREATE_ALWAYS        2u
#define OPEN_EXISTING        3u
#define FILE_ATTRIBUTE_NORMAL 0x80u

__declspec(dllimport) HANDLE   __stdcall GetStdHandle(uint32_t nStdHandle);
__declspec(dllimport) BOOL     __stdcall WriteFile(HANDLE h, const void *buf, uint32_t n, uint32_t *w, void *ov);
__declspec(dllimport) HANDLE   __stdcall CreateFileW(const WCHAR *name, uint32_t acc, uint32_t share, void *sa, uint32_t disp, uint32_t fl, HANDLE tmpl);
__declspec(dllimport) BOOL     __stdcall CloseHandle(HANDLE h);
__declspec(dllimport) uint32_t __stdcall GetLastError(void);
__declspec(dllimport) BOOL     __stdcall DeviceIoControl(HANDLE h, uint32_t code, void *inb, uint32_t inl, void *outb, uint32_t outl, uint32_t *ret, void *ov);
__declspec(dllimport) const WCHAR *__stdcall GetCommandLineW(void);
__declspec(dllimport) void     __stdcall ExitProcess(uint32_t code);
__declspec(dllimport) void    *__stdcall VirtualAlloc(void *addr, size_t size, uint32_t type, uint32_t prot);
__declspec(dllimport) BOOL     __stdcall VirtualFree(void *addr, size_t size, uint32_t type);

#define MEM_COMMIT           0x00001000u
#define MEM_RESERVE          0x00002000u
#define MEM_RELEASE          0x00008000u
#define PAGE_READWRITE       0x04u

static char gOut[32768];
static size_t gPos = 0;

static void PutStr(const char *s) {
    while (*s && gPos + 1u < sizeof(gOut)) gOut[gPos++] = *s++;
}
static void PutHex(uint64_t v, unsigned digits) {
    static const char hx[] = "0123456789abcdef";
    PutStr("0x");
    for (unsigned i = 0; i < digits; i++) {
        unsigned shift = (digits - 1u - i) * 4u;
        char c = hx[(v >> shift) & 0xFu];
        if (gPos + 1u < sizeof(gOut)) gOut[gPos++] = c;
    }
}
static void PutU32(uint32_t v) {
    char tmp[16];
    unsigned n = 0;
    if (!v) { PutStr("0"); return; }
    while (v && n < sizeof(tmp)) { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (n) { if (gPos + 1u < sizeof(gOut)) gOut[gPos++] = tmp[--n]; }
}
static void PutU64(uint64_t v) {
    char tmp[24];
    unsigned n = 0;
    if (!v) { PutStr("0"); return; }
    while (v && n < sizeof(tmp)) { tmp[n++] = (char)('0' + (unsigned)(v % 10ULL)); v /= 10ULL; }
    while (n) { if (gPos + 1u < sizeof(gOut)) gOut[gPos++] = tmp[--n]; }
}
static void PutFpsX100(uint64_t fps_x100) {
    uint32_t whole = (uint32_t)(fps_x100 / 100ULL);
    uint32_t frac  = (uint32_t)(fps_x100 % 100ULL);
    PutU32(whole);
    PutStr(".");
    if (frac < 10u) PutStr("0");
    PutU32(frac);
}
static uint64_t ReadInterruptTime100Ns(void) {
    const volatile uint32_t *low = (const volatile uint32_t *)(uintptr_t)0x7FFE0008ULL;
    const volatile int32_t  *hi1 = (const volatile int32_t *)(uintptr_t)0x7FFE000CULL;
    const volatile int32_t  *hi2 = (const volatile int32_t *)(uintptr_t)0x7FFE0010ULL;
    int32_t h1, h2;
    uint32_t lo;
    do {
        h1 = *hi1;
        lo = *low;
        h2 = *hi2;
    } while (h1 != h2);
    return ((uint64_t)(uint32_t)h1 << 32) | (uint64_t)lo;
}
static void FlushOut(void) {
    uint32_t w = 0;
    WriteFile(GetStdHandle(STD_OUTPUT_HANDLE), gOut, (uint32_t)gPos, &w, NULL);
    gPos = 0;
}

static int WstrContains(const WCHAR *hay, const char *needle) {
    for (size_t i = 0; hay[i]; i++) {
        size_t j = 0;
        while (needle[j] && hay[i + j] == (WCHAR)(unsigned char)needle[j]) j++;
        if (!needle[j]) return 1;
    }
    return 0;
}

static int WstrHasToken(const WCHAR *hay, const char *tok) {
    for (size_t i = 0; hay[i]; i++) {
        if (i > 0u && hay[i - 1u] != L' ' && hay[i - 1u] != L'\t') {
            continue;
        }
        size_t j = 0;
        while (tok[j] && hay[i + j] == (WCHAR)(unsigned char)tok[j]) j++;
        if (!tok[j]) {
            WCHAR next = hay[i + j];
            if (next == 0 || next == L' ' || next == L'\t' || next == L'\r' || next == L'\n') {
                return 1;
            }
        }
    }
    return 0;
}

static int ParseU32Param(const WCHAR *hay, const char *key, uint32_t *out) {
    for (size_t i = 0; hay[i]; i++) {
        if (i > 0u && hay[i - 1u] != L' ' && hay[i - 1u] != L'\t' && hay[i - 1u] != L'-') {
            continue;
        }
        size_t j = 0;
        while (key[j] && hay[i + j] == (WCHAR)(unsigned char)key[j]) j++;
        if (!key[j] && hay[i + j] == L'=') {
            uint32_t v = 0;
            const WCHAR *q = hay + i + j + 1;
            if (*q == L'0' && (q[1] == L'x' || q[1] == L'X')) {
                q += 2;
                int digits = 0;
                while (*q) {
                    uint32_t d;
                    if (*q >= L'0' && *q <= L'9') d = (uint32_t)(*q - L'0');
                    else if (*q >= L'a' && *q <= L'f') d = 10u + (uint32_t)(*q - L'a');
                    else if (*q >= L'A' && *q <= L'F') d = 10u + (uint32_t)(*q - L'A');
                    else break;
                    v = (v << 4) | d;
                    digits++;
                    q++;
                }
                if (!digits) return 0;
                *out = v;
                return 1;
            }
            if (*q < L'0' || *q > L'9') return 0;
            while (*q >= L'0' && *q <= L'9') {
                v = v * 10u + (uint32_t)(*q - L'0');
                q++;
            }
            *out = v;
            return 1;
        }
    }
    return 0;
}

static int FindU32AfterTag(const UCHAR *buf, size_t max_len, const char *tag, uint32_t *out) {
    if (!buf || !tag || !out) return 0;
    for (size_t i = 0; i < max_len && buf[i]; i++) {
        size_t j = 0;
        while (tag[j] && (i + j) < max_len && buf[i + j] == (UCHAR)tag[j]) j++;
        if (!tag[j]) {
            size_t k = i + j;
            uint32_t v = 0u;
            int digits = 0;
            if (k + 1u < max_len && buf[k] == '0' && (buf[k + 1u] == 'x' || buf[k + 1u] == 'X')) {
                k += 2u;
                while (k < max_len) {
                    UCHAR c = buf[k];
                    uint32_t d;
                    if (c >= '0' && c <= '9') d = (uint32_t)(c - '0');
                    else if (c >= 'a' && c <= 'f') d = 10u + (uint32_t)(c - 'a');
                    else if (c >= 'A' && c <= 'F') d = 10u + (uint32_t)(c - 'A');
                    else break;
                    v = (v << 4) | d;
                    digits++;
                    k++;
                }
            } else {
                while (k < max_len && buf[k] >= '0' && buf[k] <= '9') {
                    v = v * 10u + (uint32_t)(buf[k] - '0');
                    digits++;
                    k++;
                }
            }
            if (digits > 0) {
                *out = v;
                return 1;
            }
        }
    }
    return 0;
}

static int ParseWstrParam(const WCHAR *hay, const char *key, WCHAR *out, size_t max_chars) {
    if (!out || max_chars == 0u) return 0;
    out[0] = 0;
    for (size_t i = 0; hay[i]; i++) {
        if (i > 0u && hay[i - 1u] != L' ' && hay[i - 1u] != L'\t') {
            continue;
        }
        size_t j = 0;
        while (key[j] && hay[i + j] == (WCHAR)(unsigned char)key[j]) j++;
        if (!key[j] && hay[i + j] == L'=') {
            const WCHAR *q = hay + i + j + 1;
            int quoted = (*q == L'"') ? 1 : 0;
            if (quoted) q++;
            size_t k = 0;
            while (*q && k + 1u < max_chars) {
                if (quoted) {
                    if (*q == L'"') break;
                } else if (*q == L' ' || *q == L'\t' || *q == L'\r' || *q == L'\n') {
                    break;
                }
                out[k++] = *q++;
            }
            out[k] = 0;
            return (k > 0u) ? 1 : 0;
        }
    }
    return 0;
}

static int WriteBytesToFileW(const WCHAR *path, const uint8_t *buf, uint32_t len) {
    if (!path || !path[0] || !buf || len == 0u) return 0;
    HANDLE fh = CreateFileW(path, GENERIC_WRITE, 0u, NULL, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
    if (fh == INVALID_HANDLE_VALUE) return 0;
    uint32_t off = 0u;
    int ok = 1;
    while (off < len) {
        uint32_t chunk = len - off;
        if (chunk > 0x01000000u) chunk = 0x01000000u;
        uint32_t wr = 0u;
        if (!WriteFile(fh, buf + off, chunk, &wr, NULL) || wr == 0u) {
            ok = 0;
            break;
        }
        off += wr;
    }
    CloseHandle(fh);
    return ok;
}

static uint32_t ParseLensId(const WCHAR *cmd) {
    uint32_t lens = 0u;
    if (ParseU32Param(cmd, "lens", &lens)) return lens;
    if (WstrContains(cmd, "tele")) return DADA_ISP_SENSOR_TELE_S5KJN5;
    if (WstrContains(cmd, "ultra")) return DADA_ISP_SENSOR_ULTRA_S5KJN1;
    if (WstrContains(cmd, "front")) return DADA_ISP_SENSOR_FRONT_OV32B40;
    return DADA_ISP_SENSOR_WIDE_OVX9100;
}

static void PutJsonStr(const UCHAR *s, size_t max_len) {
    for (size_t i = 0; i < max_len && s[i]; i++) {
        char c = (char)s[i];
        if (c == '"' || c == '\\') {
            if (gPos + 2u < sizeof(gOut)) { gOut[gPos++] = '\\'; gOut[gPos++] = c; }
        } else if (c == '\n') {
            if (gPos + 2u < sizeof(gOut)) { gOut[gPos++] = '\\'; gOut[gPos++] = 'n'; }
        } else if (c == '\t') {
            if (gPos + 2u < sizeof(gOut)) { gOut[gPos++] = '\\'; gOut[gPos++] = 't'; }
        } else if ((unsigned char)c >= 0x20u && (unsigned char)c <= 0x7Eu) {
            if (gPos + 1u < sizeof(gOut)) gOut[gPos++] = c;
        }
    }
}

static void EmitQupDiagJson(uint32_t diag_word, uint32_t gpi_word,
                            uint32_t errl_full, int has_errl_full,
                            uint32_t clk_word, int has_clk_word) {
    uint32_t if_dis    = (diag_word >> 24) & 0xFu;
    uint32_t gsi_ev    = (diag_word >> 20) & 0xFu;
    uint32_t dma_mode  = (diag_word >> 19) & 1u;
    uint32_t dma_if    = (diag_word >> 18) & 1u;
    uint32_t gpi_mode  = (diag_word >> 17) & 1u;
    uint32_t smmu_ok   = (diag_word >> 16) & 1u;
    uint32_t stage     = (diag_word >> 12) & 0xFu;
    uint32_t errl_val  = has_errl_full ? errl_full : (diag_word & 0xFFFu);
    uint32_t top_byte  = (gpi_word >> 24) & 0xFFu;
    int decode_gpi_st  = (gpi_mode != 0u && top_byte != 0x40u && top_byte != 0x50u && top_byte != 0x80u);

    PutStr(",\n  \"qupDiag\": {\n");
    PutStr("    \"failStage\": "); PutU32(stage);
    PutStr(",\n    \"ifDisableRo\": \""); PutHex(if_dis, 2);
    PutStr("\",\n    \"fifoIfDisable\": "); PutU32(if_dis & 1u);
    PutStr(",\n    \"dmaIfDisable\": "); PutU32((if_dis >> 1) & 1u);
    PutStr(",\n    \"dmaModeEn\": "); PutU32(dma_mode);
    PutStr(",\n    \"gsiEventEn\": \""); PutHex(gsi_ev, 2);
    PutStr("\",\n    \"dmaIfEn\": "); PutU32(dma_if);
    PutStr(",\n    \"gpiMode\": "); PutU32(gpi_mode);
    PutStr(",\n    \"smmuOk\": "); PutU32(smmu_ok);
    if (decode_gpi_st) {
        PutStr(",\n    \"gpii\": "); PutU32((gpi_word >> 16) & 0xFu);
        PutStr(",\n    \"ch0St\": "); PutU32((gpi_word >> 28) & 0xFu);
        PutStr(",\n    \"txDelta\": "); PutU32((gpi_word >> 24) & 0xFu);
        PutStr(",\n    \"evDelta\": "); PutU32((gpi_word >> 20) & 0xFu);
        PutStr(",\n    \"dmaIfEnWord\": "); PutU32((gpi_word >> 12) & 0xFu);
        PutStr(",\n    \"seSt\": \""); PutHex((gpi_word >> 4) & 0xFFu, 2);
        PutStr("\",\n    \"ios\": \""); PutHex(gpi_word & 0xFu, 1); PutStr("\"");
    }
    if (has_clk_word) {
        PutStr(",\n    \"clkSel\": \""); PutHex((clk_word >> 16) & 0xFFFFu, 4);
        PutStr("\",\n    \"serMClkCfg\": \""); PutHex(clk_word & 0xFFFFu, 4); PutStr("\"");
    }
    PutStr(",\n    \"errl\": \""); PutHex(errl_val, has_errl_full ? 8u : 4u);
    PutStr("\"\n  }");
}

static void EmitCoreJson(const char *name, const DADA_ISP_CORE_STATE *c, int comma) {
    PutStr("    \""); PutStr(name); PutStr("\": {\n");
    PutStr("      \"booted\": "); PutU32(c->Booted); PutStr(",\n");
    PutStr("      \"pasId\": \""); PutHex(c->PasId, 2); PutStr("\",\n");
    PutStr("      \"step\": "); PutU32(c->Step); PutStr(",\n");
    PutStr("      \"ntStatus\": \""); PutHex((uint32_t)c->NtStatus, 8); PutStr("\",\n");
    PutStr("      \"scmStatus\": \""); PutHex((uint32_t)c->ScmStatus, 8); PutStr("\",\n");
    PutStr("      \"scmServiceResult\": \""); PutHex(c->ScmServiceResult, 8); PutStr("\",\n");
    PutStr("      \"scmCalls\": "); PutU32(c->ScmCalls); PutStr(",\n");
    PutStr("      \"scmInterrupted\": "); PutU32(c->ScmInterrupted); PutStr(",\n");
    PutStr("      \"hfiVersion\": \""); PutHex(c->HfiVersion, 8); PutStr("\",\n");
    PutStr("      \"apiVersion\": \""); PutHex(c->ApiVersion, 8); PutStr("\",\n");
    PutStr("      \"icpInitResp\": \""); PutHex(c->IcpInitResp, 8); PutStr("\",\n");
    PutStr("      \"sharedMemIova\": \""); PutHex(c->SharedMemIova, 8); PutStr("\",\n");
    PutStr("      \"qtblIova\": \""); PutHex(c->QtblOffset, 8); PutStr("\",\n");
    PutStr("      \"pfaultInfo\": \""); PutHex(c->Reserved, 8); PutStr("\",\n");
    PutStr("      \"carveoutPhys\": \""); PutHex(c->CarveoutPhys, 16); PutStr("\",\n");
    PutStr("      \"carveoutReservedOk\": "); PutU32(c->CarveoutReservedOk); PutStr(",\n");
    PutStr("      \"loadedSegments\": "); PutU32(c->LoadedSegments); PutStr(",\n");
    PutStr("      \"loadedBytes\": "); PutU32(c->LoadedBytes); PutStr(",\n");
    PutStr("      \"sfrMessage\": \""); PutJsonStr(c->SfrMessage, sizeof(c->SfrMessage)); PutStr("\"\n");
    PutStr(comma ? "    },\n" : "    }\n");
}

void mainCRTStartup(void) {
    const WCHAR *cmd = GetCommandLineW();
    HANDLE h = CreateFileW(DADA_ISP_DOS_NAME_WIN32, GENERIC_READ | GENERIC_WRITE,
                           0, NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h == INVALID_HANDLE_VALUE) {
        PutStr("{\"error\":\"open_failed\",\"win32\":");
        PutU32(GetLastError());
        PutStr("}\n");
        FlushOut();
        ExitProcess(1u);
    }

    uint32_t ret = 0;
    if (WstrContains(cmd, "boot-icp")) {
        DADA_ISP_CORE_REQ req = { sizeof(req), DADA_ISP_ABI_VERSION, DADA_ISP_CORE_BOTH, 0 };
        if (WstrContains(cmd, " 0")) req.CoreMask = DADA_ISP_CORE_ICP0;
        else if (WstrContains(cmd, " 1")) req.CoreMask = DADA_ISP_CORE_ICP1;
        if (WstrContains(cmd, " remstate")) req.CoreMask |= 0x80000000u;
        DADA_ISP_BOOT_REPLY rep = {0};
        if (!DeviceIoControl(h, DADA_ISP_BOOT_ICP_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &ret, NULL)) {
            PutStr("{\"error\":\"ioctl_failed\",\"win32\":"); PutU32(GetLastError()); PutStr("}\n");
            FlushOut(); CloseHandle(h); ExitProcess(2u);
        }
        PutStr("{\n  \"op\": \"boot-icp\",\n  \"overallStatus\": \"");
        PutHex((uint32_t)rep.OverallStatus, 8); PutStr("\",\n  \"cores\": {\n");
        EmitCoreJson("icp0", &rep.Core[0], 1);
        EmitCoreJson("icp1", &rep.Core[1], 0);
        PutStr("  }\n}\n");
    } else if (WstrContains(cmd, "ping")) {
        DADA_ISP_PING_REQ req = { sizeof(req), DADA_ISP_ABI_VERSION, 0u, 1500u, 0x4441444149535031ULL };
        if (WstrContains(cmd, " 1")) req.CoreIndex = 1u;
        DADA_ISP_PING_REPLY rep = {0};
        if (!DeviceIoControl(h, DADA_ISP_HFI_PING_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &ret, NULL)) {
            PutStr("{\"error\":\"ioctl_failed\",\"win32\":"); PutU32(GetLastError()); PutStr("}\n");
            FlushOut(); CloseHandle(h); ExitProcess(2u);
        }
        PutStr("{\n  \"op\": \"ping\",\n  \"core\": "); PutU32(rep.CoreIndex);
        PutStr(",\n  \"step\": "); PutU32(rep.Step);
        PutStr(",\n  \"ntStatus\": \""); PutHex((uint32_t)rep.NtStatus, 8);
        PutStr("\",\n  \"initDoneError\": \""); PutHex(rep.InitDoneError, 8);
        PutStr("\",\n  \"pingReplyType\": \""); PutHex(rep.PingReplyType, 8);
        PutStr("\",\n  \"echoClientData\": \""); PutHex(rep.EchoClientData, 16);
        PutStr("\",\n  \"cmdWriteIdx\": "); PutU32(rep.CmdWriteIdx);
        PutStr(",\n  \"cmdReadIdx\": "); PutU32(rep.CmdReadIdx);
        PutStr(",\n  \"msgWriteIdx\": "); PutU32(rep.MsgWriteIdx);
        PutStr(",\n  \"msgReadIdx\": "); PutU32(rep.MsgReadIdx);
        PutStr("\n}\n");
    } else if (WstrContains(cmd, "shutdown")) {
        DADA_ISP_CORE_REQ req = { sizeof(req), DADA_ISP_ABI_VERSION, DADA_ISP_CORE_BOTH, 0 };
        if (WstrContains(cmd, " 0")) req.CoreMask = DADA_ISP_CORE_ICP0;
        else if (WstrContains(cmd, " 1")) req.CoreMask = DADA_ISP_CORE_ICP1;
        if (WstrContains(cmd, " remstate")) req.CoreMask |= 0x80000000u;
        DADA_ISP_BOOT_REPLY rep = {0};
        if (!DeviceIoControl(h, DADA_ISP_SHUTDOWN_ICP_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &ret, NULL)) {
            PutStr("{\"error\":\"ioctl_failed\",\"win32\":"); PutU32(GetLastError()); PutStr("}\n");
            FlushOut(); CloseHandle(h); ExitProcess(2u);
        }
        PutStr("{\n  \"op\": \"shutdown\",\n  \"overallStatus\": \"");
        PutHex((uint32_t)rep.OverallStatus, 8); PutStr("\"\n}\n");
    } else if (WstrContains(cmd, "probe-sensor")) {
        DADA_ISP_SENSOR_REQ req = { sizeof(req), DADA_ISP_ABI_VERSION, ParseLensId(cmd), 0 };
        DADA_ISP_SENSOR_REPLY rep = {0};
        if (!DeviceIoControl(h, DADA_ISP_PROBE_SENSOR_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &ret, NULL)) {
            PutStr("{\"error\":\"ioctl_failed\",\"win32\":"); PutU32(GetLastError()); PutStr("}\n");
            FlushOut(); CloseHandle(h); ExitProcess(2u);
        }
        PutStr("{\n  \"op\": \"probe-sensor\",\n  \"sensorIndex\": "); PutU32(rep.SensorIndex);
        PutStr(",\n  \"step\": "); PutU32(rep.Step);
        PutStr(",\n  \"ntStatus\": \""); PutHex((uint32_t)rep.NtStatus, 8);
        PutStr("\",\n  \"cciVersion\": \""); PutHex(rep.CciVersion, 8);
        PutStr("\",\n  \"cciIrq\": \""); PutHex(rep.CciIrq, 8);
        PutStr("\",\n  \"slave7\": \""); PutHex(rep.SlaveAddress7Bit, 2);
        PutStr("\",\n  \"idReg\": \""); PutHex(rep.IdRegister, 4);
        PutStr("\",\n  \"expectedChipId\": \""); PutHex(rep.ExpectedChipId, 4);
        PutStr("\",\n  \"observedChipId\": \""); PutHex(rep.ObservedChipId, (rep.ObservedChipId > 0xFFFFu) ? 8u : 4u);
        PutStr("\",\n  \"matched\": "); PutU32(rep.ChipIdMatched);
        if ((rep.SensorIndex == DADA_ISP_SENSOR_ULTRA_S5KJN1 || rep.SensorIndex == DADA_ISP_SENSOR_FRONT_OV32B40) &&
            rep.NtStatus != 0 && ((rep.ObservedChipId >> 28) == 0xDu)) {
            EmitQupDiagJson(rep.ObservedChipId, rep.CciIrq, 0u, 0, 0u, 0);
        }
        PutStr("\n}\n");
    } else if (WstrContains(cmd, "create-handle")) {
        DADA_ISP_HANDLE_REQ req = {
            sizeof(req), DADA_ISP_ABI_VERSION, 0u, 2u, 1500u, 0u,
            0x4441444149504530ULL, 1ULL
        };
        if (WstrContains(cmd, " 1")) {
            req.CoreIndex = 1u;
            req.HandleType = 1u; /* OFE_RT */
            req.UserArg1 = 0x444144414F464531ULL;
        }
        if (req.CoreIndex == 1u) {
            if (WstrContains(cmd, "nrt")) req.HandleType = 2u;      /* OFE_NON_RT */
            else if (WstrContains(cmd, "srt")) req.HandleType = 3u; /* OFE_SEMI_RT */
        } else {
            if (WstrContains(cmd, "nrt")) req.HandleType = 3u;      /* IPE_NON_RT */
            else if (WstrContains(cmd, "srt")) req.HandleType = 4u; /* IPE_SEMI_RT */
            else if (WstrContains(cmd, "bps")) req.HandleType = 1u; /* BPS_NON_RT */
        }
        DADA_ISP_HANDLE_REPLY rep = {0};
        if (!DeviceIoControl(h, DADA_ISP_CREATE_HANDLE_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &ret, NULL)) {
            PutStr("{\"error\":\"ioctl_failed\",\"win32\":"); PutU32(GetLastError()); PutStr("}\n");
            FlushOut(); CloseHandle(h); ExitProcess(2u);
        }
        PutStr("{\n  \"op\": \"create-handle\",\n  \"core\": "); PutU32(rep.CoreIndex);
        PutStr(",\n  \"step\": "); PutU32(rep.Step);
        PutStr(",\n  \"ntStatus\": \""); PutHex((uint32_t)rep.NtStatus, 8);
        PutStr("\",\n  \"replyPacketType\": \""); PutHex(rep.ReplyPacketType, 8);
        PutStr("\",\n  \"errorType\": \""); PutHex(rep.ErrorType, 8);
        PutStr("\",\n  \"handle\": \""); PutHex(rep.Handle, 8);
        PutStr("\",\n  \"echoUserArg1\": \""); PutHex(rep.EchoUserArg1, 16);
        PutStr("\",\n  \"echoUserArg2\": \""); PutHex(rep.EchoUserArg2, 16);
        PutStr("\",\n  \"cmdWriteIdx\": "); PutU32(rep.CmdWriteIdx);
        PutStr(",\n  \"cmdReadIdx\": "); PutU32(rep.CmdReadIdx);
        PutStr(",\n  \"msgWriteIdx\": "); PutU32(rep.MsgWriteIdx);
        PutStr(",\n  \"msgReadIdx\": "); PutU32(rep.MsgReadIdx);
        PutStr("\n}\n");
    } else if (WstrContains(cmd, "ofe-config")) {
        DADA_ISP_OFE_CONFIG_REQ req = {
            sizeof(req), DADA_ISP_ABI_VERSION,
            2u,     /* OFE_NON_RT */
            2560u,  /* Width */
            1920u,  /* Height */
            2u,     /* MIPI_10 */
            20u,    /* LINEAR_NV12 */
            0u,     /* VIDEO_FULL */
            0u,     /* Flags */
            1500u   /* TimeoutMs */
        };
        if (WstrContains(cmd, " rt")) req.HandleType = 1u;
        else if (WstrContains(cmd, " srt")) req.HandleType = 3u;
        if (WstrContains(cmd, " keep")) req.Flags |= 1u;
        if (WstrContains(cmd, " disp")) req.OutPort = 1u;
        for (const WCHAR *p = cmd; *p; p++) {
            if (p[0] == L'w' && p[1] == L'=') {
                ULONG v = 0; const WCHAR *q = p + 2;
                while (*q >= L'0' && *q <= L'9') { v = v * 10u + (ULONG)(*q - L'0'); q++; }
                if (v) req.Width = v;
            } else if (p[0] == L'h' && p[1] == L'=') {
                ULONG v = 0; const WCHAR *q = p + 2;
                while (*q >= L'0' && *q <= L'9') { v = v * 10u + (ULONG)(*q - L'0'); q++; }
                if (v) req.Height = v;
            }
        }
        DADA_ISP_OFE_CONFIG_REPLY rep = {0};
        if (!DeviceIoControl(h, DADA_ISP_OFE_CONFIG_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &ret, NULL)) {
            PutStr("{\"error\":\"ioctl_failed\",\"win32\":"); PutU32(GetLastError()); PutStr("}\n");
            FlushOut(); CloseHandle(h); ExitProcess(2u);
        }
        PutStr("{\n  \"op\": \"ofe-config\",\n  \"step\": "); PutU32(rep.Step);
        PutStr(",\n  \"ntStatus\": \""); PutHex((uint32_t)rep.NtStatus, 8);
        PutStr("\",\n  \"initDoneError\": \""); PutHex(rep.InitDoneError, 8);
        PutStr("\",\n  \"handle\": \""); PutHex(rep.Handle, 8);
        PutStr("\",\n  \"handleErrType\": \""); PutHex(rep.HandleErrType, 8);
        PutStr("\",\n  \"configAckType\": \""); PutHex(rep.ConfigAckType, 8);
        PutStr("\",\n  \"configErrType\": \""); PutHex(rep.ConfigErrType, 8);
        PutStr("\",\n  \"configRc\": \""); PutHex(rep.ConfigRc, 8);
        PutStr("\",\n  \"destroyAckType\": \""); PutHex(rep.DestroyAckType, 8);
        PutStr("\",\n  \"destroyErrType\": \""); PutHex(rep.DestroyErrType, 8);
        PutStr("\",\n  \"destroyStatus\": \""); PutHex(rep.DestroyStatus, 8);
        PutStr("\",\n  \"configIova\": \""); PutHex(rep.ConfigIova, 8);
        PutStr("\",\n  \"cmdWriteIdx\": "); PutU32(rep.CmdWriteIdx);
        PutStr(",\n  \"cmdReadIdx\": "); PutU32(rep.CmdReadIdx);
        PutStr(",\n  \"msgWriteIdx\": "); PutU32(rep.MsgWriteIdx);
        PutStr(",\n  \"msgReadIdx\": "); PutU32(rep.MsgReadIdx);
        PutStr(",\n  \"debugLog\": \""); PutJsonStr(rep.DebugLog, sizeof(rep.DebugLog));
        PutStr("\"\n}\n");
    } else if (WstrContains(cmd, "ofe-frame")) {
        DADA_ISP_OFE_FRAME_REQ req = {
            sizeof(req), DADA_ISP_ABI_VERSION,
            2560u, 1920u, 0u, 1500u, 0u, 0u
        };
        if (WstrHasToken(cmd, "disp")) req.OutPort = 1u;
        if (WstrHasToken(cmd, "cfgonly")) req.Flags |= DADA_ISP_OFE_FLAG_CFG_ONLY;
        /* CFG_ONLY also stops older drivers before any frame is enqueued. */
        if (WstrHasToken(cmd, "dryrun")) req.Flags |= DADA_ISP_OFE_FLAG_CFG_ONLY | DADA_ISP_OFE_FLAG_DRYRUN;
        /* Preserve existing preflight flags on non-submitting commands only. */
        if (req.Flags & DADA_ISP_OFE_FLAG_CFG_ONLY) req.Flags |= DADA_ISP_OFE_FLAG_SYNTHETIC;
        if (WstrHasToken(cmd, "pa8")) req.Flags |= DADA_ISP_OFE_FLAG_PA8_CROSS;
        if (WstrHasToken(cmd, "stripe256")) req.Flags |= DADA_ISP_OFE_FLAG_STRIPE256;
        if (WstrHasToken(cmd, "nofe")) req.Flags |= DADA_ISP_OFE_FLAG_DIAG_NOFE;
        if (WstrHasToken(cmd, "nowe")) req.Flags |= DADA_ISP_OFE_FLAG_DIAG_NOWE;
        if (WstrHasToken(cmd, "noncached")) req.Flags |= DADA_ISP_OFE_FLAG_DIAG_NONCACHED;
        if (WstrHasToken(cmd, "rawpa")) req.Flags |= DADA_ISP_OFE_FLAG_DIAG_RAWPA;
        if (WstrHasToken(cmd, "noiq")) req.Flags |= DADA_ISP_OFE_FLAG_DIAG_NOIQ;
        if (WstrHasToken(cmd, "hostcdm")) req.Flags |= DADA_ISP_OFE_FLAG_HOST_CDM;
        if (WstrHasToken(cmd, "synthetic")) req.Flags |= DADA_ISP_OFE_FLAG_SYNTHETIC;
        if (WstrHasToken(cmd, "nodemosaic")) req.Flags |= DADA_ISP_OFE_FLAG_DIAG_NO_DEMOSAIC;
        if (WstrHasToken(cmd, "noconv21")) req.Flags |= DADA_ISP_OFE_FLAG_DIAG_NO_CONV21;
        if (WstrHasToken(cmd, "muxrgb")) req.Flags |= DADA_ISP_OFE_FLAG_DIAG_MUX_RGB;
        if (WstrHasToken(cmd, "clamp14")) req.Flags |= DADA_ISP_OFE_FLAG_DIAG_CLAMP14;
        if (WstrHasToken(cmd, "muxanr")) req.Flags |= DADA_ISP_OFE_FLAG_DIAG_MUX_ANR;
        if (WstrHasToken(cmd, "topgbr")) req.Flags |= DADA_ISP_OFE_FLAG_DIAG_TOP_GBR;
        if (WstrHasToken(cmd, "demux")) req.Flags |= DADA_ISP_OFE_FLAG_DIAG_DEMUX;
        if (WstrHasToken(cmd, "topyuv")) req.Flags |= DADA_ISP_OFE_FLAG_DIAG_TOP_YUV;
        if (WstrHasToken(cmd, "noxform")) req.Flags |= DADA_ISP_OFE_FLAG_DIAG_NO_XFORM;
        if (WstrHasToken(cmd, "cosited")) req.Flags |= DADA_ISP_OFE_FLAG_DIAG_COSITED;
        req.Flags |= (ParseLensId(cmd) & 0xFu) << 24;
        {
            uint32_t v = 0u;
            if (ParseU32Param(cmd, "width", &v) && v) req.Width = v;
            if (ParseU32Param(cmd, "height", &v) && v) req.Height = v;
            if (ParseU32Param(cmd, "w", &v) && v) req.Width = v;
            if (ParseU32Param(cmd, "h", &v) && v) req.Height = v;
            if (ParseU32Param(cmd, "timeout", &v) && v) req.TimeoutMs = v;
        }
        DADA_ISP_OFE_FRAME_REPLY rep = {0};
        if (!DeviceIoControl(h, DADA_ISP_OFE_FRAME_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &ret, NULL)) {
            PutStr("{\"error\":\"ioctl_failed\",\"win32\":"); PutU32(GetLastError()); PutStr("}\n");
            FlushOut(); CloseHandle(h); ExitProcess(2u);
        }
        uint32_t violation_st = 0u;
        int has_violation = FindU32AfterTag(rep.DebugLog, sizeof(rep.DebugLog), "violationStatus=", &violation_st);
        PutStr("{\n  \"op\": \"ofe-frame\",\n  \"width\": "); PutU32(req.Width);
        PutStr(",\n  \"height\": "); PutU32(req.Height);
        PutStr(",\n  \"outPort\": "); PutU32(req.OutPort);
        PutStr(",\n  \"reqFlags\": \""); PutHex(req.Flags, 8);
        PutStr("\",\n  \"step\": "); PutU32(rep.Step);
        PutStr(",\n  \"ntStatus\": \""); PutHex((uint32_t)rep.NtStatus, 8);
        PutStr("\",\n  \"handle\": \""); PutHex(rep.Handle, 8);
        PutStr("\",\n  \"configErrType\": \""); PutHex(rep.ConfigErrType, 8);
        PutStr("\",\n  \"configRc\": \""); PutHex(rep.ConfigRc, 8);
        PutStr("\",\n  \"frameAckType\": \""); PutHex(rep.FrameAckType, 8);
        PutStr("\",\n  \"frameErrType\": \""); PutHex(rep.FrameErrType, 8);
        PutStr("\",\n  \"frameResult\": \""); PutHex(rep.FrameResult, 8);
        if (has_violation) {
            PutStr("\",\n  \"violationStatus\": \""); PutHex(violation_st, 8);
        }
        PutStr("\",\n  \"destroyAckType\": \""); PutHex(rep.DestroyAckType, 8);
        PutStr("\",\n  \"destroyErrType\": \""); PutHex(rep.DestroyErrType, 8);
        PutStr("\",\n  \"hostValidated\": ");
        PutU32((req.Flags & DADA_ISP_OFE_FLAG_DRYRUN) && rep.Step == 5u && rep.NtStatus == 0 &&
               rep.FrameAckType == 0u && rep.DestroyAckType == DADA_HFI_MSG_OFE_ASYNC_CMD_ACK && !rep.DestroyErrType);
        PutStr(",\n  \"rawLoadedOk\": "); PutU32(rep.RawLoadedOk);
        PutStr(",\n  \"nonZeroY\": "); PutU32(rep.NonZeroY);
        PutStr(",\n  \"nonZeroUV\": "); PutU32(rep.NonZeroUV);
        PutStr(",\n  \"nv12SavedOk\": "); PutU32(rep.Nv12SavedOk);
        PutStr(",\n  \"logSavedOk\": "); PutU32(rep.LogSavedOk);
        PutStr(",\n  \"dbgBytesTotal\": "); PutU32(rep.DbgBytesTotal);
        PutStr(",\n  \"rawPhys\": \""); PutHex(rep.RawPhys, 16);
        PutStr("\",\n  \"nv12Phys\": \""); PutHex(rep.Nv12Phys, 16);
        PutStr("\",\n  \"debugLog\": \""); PutJsonStr(rep.DebugLog, sizeof(rep.DebugLog));
        PutStr("\"\n}\n");
    } else if (WstrContains(cmd, "ipe-frame") || WstrContains(cmd, "isp-chain")) {
        const ULONG is_chain = WstrContains(cmd, "isp-chain") ? DADA_ISP_IPE_FLAG_CHAIN_OFE : 0u;
        DADA_ISP_IPE_FRAME_REQ req = {
            sizeof(req), DADA_ISP_ABI_VERSION,
            2560u, 1920u, 0u, 3000u,
            is_chain ? is_chain : DADA_ISP_IPE_FLAG_SYNTHETIC, 0u
        };
        if (WstrHasToken(cmd, "video")) req.OutPort = 1u;
        if (WstrHasToken(cmd, "synthetic")) req.Flags |= DADA_ISP_IPE_FLAG_SYNTHETIC;
        if (WstrHasToken(cmd, "pa8")) req.Flags |= DADA_ISP_IPE_FLAG_PA8_CROSS;
        if (WstrHasToken(cmd, "cfgonly")) req.Flags |= DADA_ISP_IPE_FLAG_CFG_ONLY;
        if (WstrContains(cmd, " opmode=rt")) req.Flags |= DADA_ISP_IPE_FLAG_OPMODE_RT;
        if (WstrHasToken(cmd, "mux0")) req.Flags |= 0x0080u;
        {
            uint32_t v = 0u;
            if (ParseU32Param(cmd, "refds", &v)) {
                req.Flags &= ~0x0070u;
                if (v == 1u) req.Flags |= 0x0040u;
                else if (v != 0u) req.Flags |= (v & 0x0070u);
            } else if (WstrHasToken(cmd, "refds")) {
                req.Flags |= 0x0040u;
            }
            if (ParseU32Param(cmd, "inds", &v)) {
                if (v) req.Flags |= 0x0020u;
                else req.Flags &= ~0x0020u;
            } else if (WstrHasToken(cmd, "inds")) {
                req.Flags |= 0x0020u;
            }
            if (ParseU32Param(cmd, "inref", &v)) {
                if (v) req.Flags |= 0x0010u;
                else req.Flags &= ~0x0010u;
            } else if (WstrHasToken(cmd, "inref")) {
                req.Flags |= 0x0010u;
            }
            if (ParseU32Param(cmd, "topo", &v)) {
                req.Flags = (req.Flags & ~0x0000FF00u) | ((v & 0xFFu) << 8);
            }
            if (ParseU32Param(cmd, "dsfmt", &v)) {
                req.Flags = (req.Flags & ~0x003F0000u) | ((v & 0x3Fu) << 16);
            }
            if (ParseU32Param(cmd, "width", &v) && v) req.Width = v;
            if (ParseU32Param(cmd, "height", &v) && v) req.Height = v;
            if (ParseU32Param(cmd, "w", &v) && v) req.Width = v;
            if (ParseU32Param(cmd, "h", &v) && v) req.Height = v;
            if (ParseU32Param(cmd, "mux", &v)) req.MuxMode = v;
            if (ParseU32Param(cmd, "timeout", &v) && v) req.TimeoutMs = v;
        }
        req.Flags |= (ParseLensId(cmd) & 0xFu) << 24;
        DADA_ISP_IPE_FRAME_REPLY rep = {0};
        if (!DeviceIoControl(h, DADA_ISP_IPE_FRAME_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &ret, NULL)) {
            PutStr("{\"error\":\"ioctl_failed\",\"win32\":"); PutU32(GetLastError()); PutStr("}\n");
            FlushOut(); CloseHandle(h); ExitProcess(2u);
        }
        uint32_t violation_st = 0u;
        int has_violation = FindU32AfterTag(rep.DebugLog, sizeof(rep.DebugLog), "violationStatus=", &violation_st);
        PutStr("{\n  \"op\": \""); PutStr(is_chain ? "isp-chain" : "ipe-frame");
        PutStr("\",\n  \"width\": "); PutU32(req.Width);
        PutStr(",\n  \"height\": "); PutU32(req.Height);
        PutStr(",\n  \"outPort\": "); PutU32(req.OutPort);
        PutStr(",\n  \"reqFlags\": \""); PutHex(req.Flags, 8);
        PutStr("\",\n  \"step\": "); PutU32(rep.Step);
        PutStr(",\n  \"ntStatus\": \""); PutHex((uint32_t)rep.NtStatus, 8);
        PutStr("\",\n  \"ofeHandle\": \""); PutHex(rep.OfeHandle, 8);
        PutStr("\",\n  \"ipeHandle\": \""); PutHex(rep.IpeHandle, 8);
        PutStr("\",\n  \"configErrType\": \""); PutHex(rep.ConfigErrType, 8);
        PutStr("\",\n  \"configRc\": \""); PutHex(rep.ConfigRc, 8);
        PutStr("\",\n  \"frameAckType\": \""); PutHex(rep.FrameAckType, 8);
        PutStr("\",\n  \"frameErrType\": \""); PutHex(rep.FrameErrType, 8);
        PutStr("\",\n  \"frameResult\": \""); PutHex(rep.FrameResult, 8);
        if (has_violation) {
            PutStr("\",\n  \"violationStatus\": \""); PutHex(violation_st, 8);
        }
        PutStr("\",\n  \"destroyAckType\": \""); PutHex(rep.DestroyAckType, 8);
        PutStr("\",\n  \"destroyErrType\": \""); PutHex(rep.DestroyErrType, 8);
        PutStr("\",\n  \"ofeNonZeroY\": "); PutU32(rep.OfeNonZeroY);
        PutStr(",\n  \"ofeNonZeroUV\": "); PutU32(rep.OfeNonZeroUV);
        PutStr(",\n  \"nonZeroY\": "); PutU32(rep.NonZeroY);
        PutStr(",\n  \"nonZeroUV\": "); PutU32(rep.NonZeroUV);
        PutStr(",\n  \"nv12SavedOk\": "); PutU32(rep.Nv12SavedOk);
        PutStr(",\n  \"logSavedOk\": "); PutU32(rep.LogSavedOk);
        PutStr(",\n  \"dbgBytesTotal\": "); PutU32(rep.DbgBytesTotal);
        PutStr(",\n  \"inPhys\": \""); PutHex(rep.InPhys, 16);
        PutStr("\",\n  \"outPhys\": \""); PutHex(rep.OutPhys, 16);
        PutStr("\",\n  \"debugLog\": \""); PutJsonStr(rep.DebugLog, sizeof(rep.DebugLog));
        PutStr("\"\n}\n");
    } else if (WstrContains(cmd, "capture-raw")) {
        const uint32_t lens_id = ParseLensId(cmd);
        DADA_ISP_CAPTURE_REQ req = { sizeof(req), DADA_ISP_ABI_VERSION, (lens_id & 0xFu) << 24, 0u, 1200u, 0u };
        if (WstrContains(cmd, " rx")) req.Flags |= 1u;
        /* Parse optional w=<dec>, h=<dec>, fps=<dec>, rate=<dec>, settle=<dec>, dt=<dec>, vc=<dec>, timeout=<dec> */
        uint32_t cap_w = 0u, cap_h = 0u, cap_fps = 0u;
        for (const wchar_t *p = cmd; *p; p++) {
            if (p[0] == L'w' && p[1] == L'=' && (p == cmd || p[-1] == L' ')) {
                ULONG v = 0; const wchar_t *q = p + 2;
                while (*q >= L'0' && *q <= L'9') { v = v * 10u + (ULONG)(*q - L'0'); q++; }
                cap_w = v;
            } else if (p[0] == L'h' && p[1] == L'=' && (p == cmd || p[-1] == L' ')) {
                ULONG v = 0; const wchar_t *q = p + 2;
                while (*q >= L'0' && *q <= L'9') { v = v * 10u + (ULONG)(*q - L'0'); q++; }
                cap_h = v;
            } else if (p[0] == L'f' && p[1] == L'p' && p[2] == L's' && p[3] == L'=' && (p == cmd || p[-1] == L' ')) {
                ULONG v = 0; const wchar_t *q = p + 4;
                while (*q >= L'0' && *q <= L'9') { v = v * 10u + (ULONG)(*q - L'0'); q++; }
                cap_fps = v;
            } else if (p[0] == L'r' && p[1] == L'a' && p[2] == L't' && p[3] == L'e' && p[4] == L'=') {
                ULONG v = 0; const wchar_t *q = p + 5;
                while (*q >= L'0' && *q <= L'9') { v = v * 10u + (ULONG)(*q - L'0'); q++; }
                req.DataRateMbps = v;
            } else if (p[0] == L's' && p[1] == L'e' && p[2] == L't' && p[3] == L't' && p[4] == L'l' && p[5] == L'e' && p[6] == L'=') {
                ULONG v = 0; const wchar_t *q = p + 7;
                while (*q >= L'0' && *q <= L'9') { v = v * 10u + (ULONG)(*q - L'0'); q++; }
                req.SettleCount = v;
            } else if (p[0] == L'd' && p[1] == L't' && p[2] == L'=') {
                ULONG v = 0; const wchar_t *q = p + 3;
                while (*q >= L'0' && *q <= L'9') { v = v * 10u + (ULONG)(*q - L'0'); q++; }
                req.Flags = (req.Flags & ~0x3F00u) | ((v & 0x3Fu) << 8);
            } else if (p[0] == L'v' && p[1] == L'c' && p[2] == L'=') {
                ULONG v = 0; const wchar_t *q = p + 3;
                while (*q >= L'0' && *q <= L'9') { v = v * 10u + (ULONG)(*q - L'0'); q++; }
                req.Flags = (req.Flags & ~0x1F0000u) | ((v & 0x1Fu) << 16);
            } else if (p[0] == L't' && p[1] == L'i' && p[2] == L'm' && p[3] == L'e' && p[4] == L'o' && p[5] == L'u' && p[6] == L't' && p[7] == L'=') {
                ULONG v = 0; const wchar_t *q = p + 8;
                while (*q >= L'0' && *q <= L'9') { v = v * 10u + (ULONG)(*q - L'0'); q++; }
                req.TimeoutMs = v;
            }
        }
        {
            uint32_t mode_hint = 0u;
            if (cap_w == 7680u && cap_h == 4320u) mode_hint = 5u;
            else if (cap_w > 4096u || cap_h > 4096u) mode_hint = 2u;
            else if (cap_fps >= 45u) mode_hint = 3u;
            else if ((cap_w >= 3840u && cap_h >= 2800u)) mode_hint = 1u;
            else if (cap_w == 4096u && cap_h == 2560u) mode_hint = 4u;
            else if (cap_w == 3456u && cap_h == 2160u) mode_hint = 6u;
            else if (cap_w == 3840u && cap_h == 2160u) mode_hint = 7u;
            if (mode_hint != 0u) {
                req.Flags = (req.Flags & ~0xF0u) | ((mode_hint & 0xFu) << 4);
            }
        }
        DADA_ISP_CAPTURE_REPLY rep = {0};
        if (!DeviceIoControl(h, DADA_ISP_CAPTURE_RAW_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &ret, NULL)) {
            PutStr("{\"error\":\"ioctl_failed\",\"win32\":"); PutU32(GetLastError()); PutStr("}\n");
            FlushOut(); CloseHandle(h); ExitProcess(2u);
        }
        PutStr("{\n  \"op\": \"capture-raw\",\n  \"lensId\": "); PutU32(lens_id);
        PutStr(",\n  \"step\": "); PutU32(rep.Step);
        PutStr(",\n  \"ntStatus\": \""); PutHex((uint32_t)rep.NtStatus, 8);
        PutStr("\",\n  \"width\": "); PutU32(rep.Width);
        PutStr(",\n  \"height\": "); PutU32(rep.Height);
        PutStr(",\n  \"stride\": "); PutU32(rep.Stride);
        PutStr(",\n  \"frameBytes\": "); PutU32(rep.FrameBytes);
        PutStr(",\n  \"sensorChipId\": \""); PutHex(rep.SensorChipId, 4);
        PutStr("\",\n  \"regsWritten\": "); PutU32(rep.RegsWritten);
        PutStr(",\n  \"phyRateIndex\": "); PutU32(rep.PhyRateIndex);
        PutStr(",\n  \"cpasRtStatus\": \""); PutHex(rep.CpasRtStatus, 8);
        PutStr("\",\n  \"cpasNrtStatus\": \""); PutHex(rep.CpasNrtStatus, 8);
        PutStr("\",\n  \"csidVersion\": \""); PutHex(rep.CsidVersion, 8);
        PutStr("\",\n  \"tfeVersion\": \""); PutHex(rep.TfeVersion, 8);
        PutStr("\",\n  \"csidIrq\": \""); PutHex(rep.CsidIrq, 8);
        PutStr("\",\n  \"csidRxIrq\": \""); PutHex(rep.CsidRxIrq, 8);
        PutStr("\",\n  \"csidRdi0Irq\": \""); PutHex(rep.CsidRdi0Irq, 8);
        PutStr("\",\n  \"csidRdi1Irq\": \""); PutHex(rep.CsidRdi1Irq, 8);
        PutStr("\",\n  \"csidRdi0Status\": \""); PutHex(rep.CsidRdi0Status, 8);
        PutStr("\",\n  \"csidShortPkt\": \""); PutHex(rep.CsidShortPkt, 8);
        PutStr("\",\n  \"csidLongPkt\": \""); PutHex(rep.CsidLongPkt, 8);
        PutStr("\",\n  \"tfeIrq\": \""); PutHex(rep.TfeIrq, 8);
        PutStr("\",\n  \"tfeBusIrq\": \""); PutHex(rep.TfeBusIrq, 8);
        PutStr("\",\n  \"tfeWmConsumed\": \""); PutHex(rep.TfeWmConsumed, 8);
        PutStr("\",\n  \"tfeWmClient\": \""); PutHex(rep.TfeWmClient, 8);
        PutStr("\",\n  \"tfeTopSplitter\": \""); PutHex(rep.TfeTopSplitter, 8);
        PutStr("\",\n  \"packets\": "); PutU32(rep.Packets);
        PutStr(",\n  \"measuredSize\": \""); PutHex(rep.MeasuredSize, 8);
        PutStr("\",\n  \"pairedMatch\": "); PutU32(rep.PairedMatch);
        PutStr(",\n  \"rdi0EvenSectors\": "); PutU32(rep.Rdi0EvenSectors);
        PutStr(",\n  \"rdi1OddSectors\": "); PutU32(rep.Rdi1OddSectors);
        PutStr(",\n  \"nonZeroBytes\": "); PutU32(rep.NonZeroBytes);
        PutStr(",\n  \"even256NonZero\": "); PutU32(rep.Even256NonZero);
        PutStr(",\n  \"odd256NonZero\": "); PutU32(rep.Odd256NonZero);
        PutStr(",\n  \"firstNonZeroOff\": \""); PutHex(rep.FirstNonZeroOff, 8);
        PutStr("\",\n  \"lastNonZeroOff\": \""); PutHex(rep.LastNonZeroOff, 8);
        PutStr("\",\n  \"firstWord0\": \""); PutHex(rep.FirstWord0, 8);
        PutStr("\",\n  \"firstWord1\": \""); PutHex(rep.FirstWord1, 8);
        PutStr("\",\n  \"frameSavedOk\": "); PutU32(rep.FrameSavedOk);
        PutStr(",\n  \"framePhys\": \""); PutHex(rep.FramePhys, 16); PutStr("\"");
        if ((lens_id == DADA_ISP_SENSOR_ULTRA_S5KJN1 || lens_id == DADA_ISP_SENSOR_FRONT_OV32B40) &&
            rep.NtStatus != 0 && rep.Step == 1u && ((rep.CsidRxIrq >> 28) == 0xDu)) {
            EmitQupDiagJson(rep.CsidRxIrq, rep.CsidIrq, rep.CsidRdi0Irq, 1, rep.CsidRdi1Irq, 1);
        }
        PutStr("\n}\n");
    } else if (WstrContains(cmd, "stream-test")) {
        DADA_ISP_STREAM_OPEN_REQ oreq = { sizeof(oreq), DADA_ISP_ABI_VERSION, ParseLensId(cmd), 0u, 0u, 30u, 0u, 3u, 2000u, 0u };
        uint32_t frames = 5u;
        uint32_t hdr_only = WstrHasToken(cmd, "hdr") ? 1u : 0u;
        uint32_t strict_native = (WstrContains(cmd, "strict-native") || WstrContains(cmd, "strict_native")) ? 1u : 0u;
        if (WstrHasToken(cmd, "raw")) oreq.Flags |= DADA_ISP_STREAM_FLAG_RAW_ONLY;
        if (WstrHasToken(cmd, "ofe")) oreq.Flags |= DADA_ISP_STREAM_FLAG_USE_OFE;
        if (WstrHasToken(cmd, "ipe")) oreq.Flags |= DADA_ISP_STREAM_FLAG_USE_IPE;
        if (WstrHasToken(cmd, "isp") || WstrHasToken(cmd, "hw")) {
            oreq.Flags |= DADA_ISP_STREAM_FLAG_USE_OFE | DADA_ISP_STREAM_FLAG_USE_IPE;
        }
        if (WstrHasToken(cmd, "no3a")) oreq.Flags |= DADA_ISP_STREAM_FLAG_DISABLE_3A;
        if (WstrHasToken(cmd, "ois")) oreq.Flags |= DADA_ISP_STREAM_FLAG_ENABLE_OIS;
        if (WstrHasToken(cmd, "synth")) oreq.Flags |= DADA_ISP_STREAM_FLAG_SYNTHETIC;
        if (WstrHasToken(cmd, "still")) oreq.Flags |= DADA_ISP_STREAM_FLAG_STILL;
        if (WstrHasToken(cmd, "flash")) oreq.Flags |= DADA_ISP_STREAM_FLAG_FLASH_SYNC;
        if (WstrHasToken(cmd, "l8")) oreq.Flags |= DADA_ISP_STREAM_FLAG_GRAY_L8;
        (void)ParseU32Param(cmd, "width", &oreq.Width);
        (void)ParseU32Param(cmd, "height", &oreq.Height);
        (void)ParseU32Param(cmd, "w", &oreq.Width);
        (void)ParseU32Param(cmd, "h", &oreq.Height);
        (void)ParseU32Param(cmd, "fps", &oreq.Fps);
        (void)ParseU32Param(cmd, "slots", &oreq.SlotCount);
        (void)ParseU32Param(cmd, "timeout", &oreq.TimeoutMs);
        (void)ParseU32Param(cmd, "frames", &frames);
        WCHAR dump_path[260];
        int has_dump = ParseWstrParam(cmd, "dump", dump_path, sizeof(dump_path) / sizeof(dump_path[0]));
        DADA_ISP_STREAM_OPEN_REPLY orep = {0};
        if (!DeviceIoControl(h, DADA_ISP_STREAM_OPEN_IOCTL, &oreq, sizeof(oreq), &orep, sizeof(orep), &ret, NULL)) {
            PutStr("{\"error\":\"stream_open_failed\",\"win32\":"); PutU32(GetLastError()); PutStr("}\n");
            FlushOut(); CloseHandle(h); ExitProcess(2u);
        }
        uint32_t ok_frames = 0u, last_nz = 0u, last_nz_y = 0u, last_nz_uv = 0u;
        uint32_t last_valid_offset = 0u, last_valid_bytes = 0u, dump_saved_ok = 0u;
        DADA_ISP_STREAM_FRAME_REPLY last_rep = {0};
        uint64_t t0_100ns = ReadInterruptTime100Ns();
        uint64_t t1_100ns = t0_100ns;
        uint64_t total_bytes64 = (uint64_t)sizeof(DADA_ISP_STREAM_FRAME_REPLY) + (hdr_only ? 0ULL : (uint64_t)orep.OutputFrameBytes);
        uint32_t buf_bytes = (total_bytes64 <= 0x40000000ULL) ? (uint32_t)total_bytes64 : 0u;
        uint8_t *fbuf = (buf_bytes >= sizeof(DADA_ISP_STREAM_FRAME_REPLY))
                            ? (uint8_t *)VirtualAlloc(NULL, buf_bytes, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE)
                            : NULL;
        if (orep.NtStatus == 0 && fbuf != NULL) {
            DADA_ISP_STREAM_FRAME_REQ freq = { sizeof(freq), DADA_ISP_ABI_VERSION, orep.StreamHandle, oreq.TimeoutMs, hdr_only, 0u };
            t0_100ns = ReadInterruptTime100Ns();
            for (uint32_t i = 0u; i < frames; i++) {
                if (DeviceIoControl(h, DADA_ISP_STREAM_FRAME_IOCTL, &freq, sizeof(freq), fbuf, buf_bytes, &ret, NULL)) {
                    const DADA_ISP_STREAM_FRAME_REPLY *fr = (const DADA_ISP_STREAM_FRAME_REPLY *)fbuf;
                    last_rep = *fr;
                    if (fr->NtStatus == 0) {
                        ok_frames++;
                        if (fr->FrameOffset != 0u && fr->FrameOffset + fr->FrameBytes <= ret) {
                            uint32_t nz = 0u, nz_y = 0u, nz_uv = 0u;
                            const uint8_t *pix = fbuf + fr->FrameOffset;
                            uint32_t step = (fr->FrameBytes > 4096u) ? (fr->FrameBytes / 1024u) : 1u;
                            uint64_t y_bytes64 = (uint64_t)fr->Stride * (uint64_t)fr->Height;
                            uint32_t y_bytes = ((oreq.Flags & DADA_ISP_STREAM_FLAG_RAW_ONLY) == 0u && y_bytes64 <= fr->FrameBytes)
                                                   ? (uint32_t)y_bytes64
                                                   : fr->FrameBytes;
                            for (uint32_t k = 0u; k < fr->FrameBytes; k += step) {
                                if (pix[k] != 0u) {
                                    nz++;
                                    if (k < y_bytes) nz_y++;
                                    else nz_uv++;
                                }
                            }
                            last_nz = nz;
                            last_nz_y = nz_y;
                            last_nz_uv = nz_uv;
                            last_valid_offset = fr->FrameOffset;
                            last_valid_bytes = fr->FrameBytes;
                        }
                    }
                }
            }
            t1_100ns = ReadInterruptTime100Ns();
        }
        if (has_dump && fbuf != NULL && last_valid_offset != 0u && last_valid_bytes > 0u) {
            dump_saved_ok = (uint32_t)WriteBytesToFileW(dump_path, fbuf + last_valid_offset, last_valid_bytes);
        }
        if (fbuf) VirtualFree(fbuf, 0, MEM_RELEASE);
        DADA_ISP_STREAM_CLOSE_REQ creq = { sizeof(creq), DADA_ISP_ABI_VERSION, orep.StreamHandle, 0u };
        DADA_ISP_STREAM_CLOSE_REPLY crep = {0};
        if (orep.StreamHandle != 0u) {
            (void)DeviceIoControl(h, DADA_ISP_STREAM_CLOSE_IOCTL, &creq, sizeof(creq), &crep, sizeof(crep), &ret, NULL);
        }
        uint64_t elapsed_100ns = (t1_100ns >= t0_100ns) ? (t1_100ns - t0_100ns) : 0ULL;
        uint32_t elapsed_ms = (uint32_t)(elapsed_100ns / 10000ULL);
        uint64_t fps_x100 = (elapsed_100ns > 0ULL && ok_frames > 0u)
                                ? (((uint64_t)ok_frames * 1000000000ULL) / elapsed_100ns)
                                : 0ULL;
        uint32_t ofe_exec     = ((last_rep.Reserved & DADA_ISP_FRAME_HW_OFE_EXECUTED) != 0u) ? 1u : 0u;
        uint32_t ipe_exec     = ((last_rep.Reserved & DADA_ISP_FRAME_HW_IPE_EXECUTED) != 0u) ? 1u : 0u;
        uint32_t flash_synced = ((last_rep.Reserved & DADA_ISP_FRAME_HW_FLASH_SYNCED) != 0u) ? 1u : 0u;
        uint32_t ois_active   = ((last_rep.Reserved & DADA_ISP_FRAME_HW_OIS_ACTIVE) != 0u) ? 1u : 0u;
        uint32_t is_fallback  = ((last_rep.Reserved & DADA_ISP_FRAME_HW_BLOB_FALLBACK) != 0u) ? 1u : 0u;
        uint32_t awb_applied  = ((last_rep.Reserved & DADA_ISP_FRAME_HW_AWB_APPLIED) != 0u) ? 1u : 0u;
        uint32_t hw_exec_cnt  = (last_rep.Reserved >> DADA_ISP_FRAME_HW_COUNT_SHIFT) & 0xFFFFu;
        uint32_t ica_upscaled = (orep.OutputWidth > orep.NativeWidth || orep.OutputHeight > orep.NativeHeight) ? 1u : 0u;
        uint32_t strict_native_ok = (is_fallback == 0u && ok_frames > 0u && orep.NtStatus == 0 &&
                                     orep.NativeWidth >= orep.OutputWidth &&
                                     orep.NativeHeight >= orep.OutputHeight) ? 1u : 0u;
        PutStr("{\n  \"op\": \"stream-test\",\n  \"lensId\": "); PutU32(orep.LensId);
        PutStr(",\n  \"openStatus\": \""); PutHex((uint32_t)orep.NtStatus, 8);
        PutStr("\",\n  \"openStep\": "); PutU32(orep.Step);
        PutStr(",\n  \"handle\": "); PutU32(orep.StreamHandle);
        PutStr(",\n  \"flags\": \""); PutHex(oreq.Flags, 8);
        PutStr("\",\n  \"requestedFps\": "); PutU32(oreq.Fps);
        PutStr(",\n  \"nativeWidth\": "); PutU32(orep.NativeWidth);
        PutStr(",\n  \"nativeHeight\": "); PutU32(orep.NativeHeight);
        PutStr(",\n  \"oisMode\": "); PutU32(orep.OisMode);
        PutStr(",\n  \"ofeExecuted\": "); PutU32(ofe_exec);
        PutStr(",\n  \"ipeExecuted\": "); PutU32(ipe_exec);
        PutStr(",\n  \"flashSynced\": "); PutU32(flash_synced);
        PutStr(",\n  \"oisActive\": "); PutU32(ois_active);
        PutStr(",\n  \"hwFramesExecuted\": "); PutU32(hw_exec_cnt);
        PutStr(",\n  \"isFallback\": "); PutU32(is_fallback);
        PutStr(",\n  \"icaUpscaled\": "); PutU32(ica_upscaled);
        PutStr(",\n  \"strictNativePassed\": "); PutU32(strict_native_ok);
        PutStr(",\n  \"awbApplied\": "); PutU32(awb_applied);
        PutStr(",\n  \"outputWidth\": "); PutU32(orep.OutputWidth);
        PutStr(",\n  \"outputHeight\": "); PutU32(orep.OutputHeight);
        PutStr(",\n  \"outputStride\": "); PutU32(orep.OutputStride);
        PutStr(",\n  \"outputFrameBytes\": "); PutU32(orep.OutputFrameBytes);
        PutStr(",\n  \"requestedFrames\": "); PutU32(frames);
        PutStr(",\n  \"okFrames\": "); PutU32(ok_frames);
        PutStr(",\n  \"elapsedMs\": "); PutU32(elapsed_ms);
        PutStr(",\n  \"achievedFps\": "); PutFpsX100(fps_x100);
        PutStr(",\n  \"sampleNonZero\": "); PutU32(last_nz);
        PutStr(",\n  \"sampleNonZeroY\": "); PutU32(last_nz_y);
        PutStr(",\n  \"sampleNonZeroUV\": "); PutU32(last_nz_uv);
        PutStr(",\n  \"lastFrameStatus\": \""); PutHex((uint32_t)last_rep.NtStatus, 8);
        PutStr("\",\n  \"lastFrameStep\": "); PutU32(last_rep.Step);
        PutStr(",\n  \"sensorPackets\": "); PutU32(last_rep.SensorPackets);
        PutStr(",\n  \"pairedMatch\": "); PutU32(last_rep.PairedMatch);
        PutStr(",\n  \"expLines\": "); PutU32(last_rep.ExpLines);
        PutStr(",\n  \"gainQ8\": "); PutU32(last_rep.GainQ8);
        PutStr(",\n  \"gainRQ8\": "); PutU32(last_rep.GainRQ8);
        PutStr(",\n  \"gainGQ8\": "); PutU32(last_rep.GainGQ8);
        PutStr(",\n  \"gainBQ8\": "); PutU32(last_rep.GainBQ8);
        PutStr(",\n  \"vcmDac\": "); PutU32(last_rep.VcmDac);
        PutStr(",\n  \"afState\": "); PutU32(last_rep.AfState);
        PutStr(",\n  \"meanLumaQ8\": "); PutU32(last_rep.MeanLumaQ8);
        PutStr(",\n  \"sharpness\": "); PutU64(last_rep.Sharpness);
        PutStr(",\n  \"aeConverged\": "); PutU32(last_rep.AeConverged);
        PutStr(",\n  \"awbConverged\": "); PutU32(last_rep.AwbConverged);
        PutStr(",\n  \"afConverged\": "); PutU32(last_rep.AfConverged);
        PutStr(",\n  \"replyReserved\": \""); PutHex(last_rep.Reserved, 8);
        PutStr("\",\n  \"closeStatus\": \""); PutHex((uint32_t)crep.NtStatus, 8);
        PutStr("\",\n  \"framesDelivered\": "); PutU32(crep.FramesDelivered);
        PutStr(",\n  \"droppedFrames\": "); PutU32(crep.DroppedFrames);
        if (has_dump) {
            PutStr(",\n  \"dumpSavedOk\": "); PutU32(dump_saved_ok);
            PutStr(",\n  \"dumpBytes\": "); PutU32(last_valid_bytes);
        }
        PutStr("\n}\n");
        if (strict_native &&
            (is_fallback != 0u || ok_frames == 0u || orep.NtStatus != 0 ||
             (oreq.Width != 0u && orep.NativeWidth < oreq.Width) ||
             (oreq.Height != 0u && orep.NativeHeight < oreq.Height))) {
            FlushOut(); CloseHandle(h); ExitProcess(3u);
        }
    } else if (WstrContains(cmd, " vcm")) {
        DADA_ISP_ACTUATOR_REQ req = { sizeof(req), DADA_ISP_ABI_VERSION, ParseLensId(cmd), DADA_ISP_ACTUATOR_OP_VCM_STATUS, 0u, 0u };
        if (WstrContains(cmd, " init")) req.Op = DADA_ISP_ACTUATOR_OP_VCM_INIT;
        else if (WstrContains(cmd, " set")) req.Op = DADA_ISP_ACTUATOR_OP_VCM_SET;
        else if (WstrContains(cmd, " park")) req.Op = DADA_ISP_ACTUATOR_OP_VCM_PARK;
        (void)ParseU32Param(cmd, "dac", &req.Value);
        DADA_ISP_ACTUATOR_REPLY rep = {0};
        if (!DeviceIoControl(h, DADA_ISP_ACTUATOR_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &ret, NULL)) {
            PutStr("{\"error\":\"ioctl_failed\",\"win32\":"); PutU32(GetLastError()); PutStr("}\n");
            FlushOut(); CloseHandle(h); ExitProcess(2u);
        }
        PutStr("{\n  \"op\": \"vcm\",\n  \"lensId\": "); PutU32(rep.LensId);
        PutStr(",\n  \"actOp\": "); PutU32(rep.Op);
        PutStr(",\n  \"ntStatus\": \""); PutHex((uint32_t)rep.NtStatus, 8);
        PutStr("\",\n  \"model\": "); PutU32(rep.Model);
        PutStr(",\n  \"supported\": "); PutU32(rep.Supported);
        PutStr(",\n  \"initialized\": "); PutU32(rep.Initialized);
        PutStr(",\n  \"currentDac\": "); PutU32(rep.CurrentVal);
        PutStr(",\n  \"minDac\": "); PutU32(rep.MinVal);
        PutStr(",\n  \"maxDac\": "); PutU32(rep.MaxVal);
        PutStr(",\n  \"slave7\": \""); PutHex(rep.SlaveAddress7Bit, 2);
        PutStr("\",\n  \"cciVersion\": \""); PutHex(rep.CciVersion, 8);
        PutStr("\",\n  \"cciIrq\": \""); PutHex(rep.CciIrq, 8);
        PutStr("\"\n}\n");
    } else if (WstrContains(cmd, " ois")) {
        DADA_ISP_ACTUATOR_REQ req = { sizeof(req), DADA_ISP_ABI_VERSION, ParseLensId(cmd), DADA_ISP_ACTUATOR_OP_OIS_STATUS, 0u, DADA_ISP_ACTUATOR_FLAG_LOAD_FW };
        if (WstrContains(cmd, " init")) req.Op = DADA_ISP_ACTUATOR_OP_OIS_INIT;
        else if (WstrContains(cmd, " mode")) req.Op = DADA_ISP_ACTUATOR_OP_OIS_SET_MODE;
        else if (WstrContains(cmd, " off")) req.Op = DADA_ISP_ACTUATOR_OP_OIS_SHUTDOWN;
        if (WstrContains(cmd, " nofw")) req.Flags &= ~DADA_ISP_ACTUATOR_FLAG_LOAD_FW;
        (void)ParseU32Param(cmd, "val", &req.Value);
        DADA_ISP_ACTUATOR_REPLY rep = {0};
        if (!DeviceIoControl(h, DADA_ISP_ACTUATOR_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &ret, NULL)) {
            PutStr("{\"error\":\"ioctl_failed\",\"win32\":"); PutU32(GetLastError()); PutStr("}\n");
            FlushOut(); CloseHandle(h); ExitProcess(2u);
        }
        PutStr("{\n  \"op\": \"ois\",\n  \"lensId\": "); PutU32(rep.LensId);
        PutStr(",\n  \"actOp\": "); PutU32(rep.Op);
        PutStr(",\n  \"ntStatus\": \""); PutHex((uint32_t)rep.NtStatus, 8);
        PutStr("\",\n  \"model\": "); PutU32(rep.Model);
        PutStr(",\n  \"supported\": "); PutU32(rep.Supported);
        PutStr(",\n  \"mode\": "); PutU32(rep.CurrentVal);
        PutStr(",\n  \"appsDirect\": "); PutU32(rep.AppsDirect);
        PutStr(",\n  \"sscApoisManaged\": "); PutU32(rep.SscApoisManaged);
        PutStr(",\n  \"fwFoundMask\": \""); PutHex(rep.FwFoundMask, 2);
        PutStr("\",\n  \"fwLoaded\": "); PutU32(rep.FwLoaded);
        PutStr(",\n  \"fallbackActive\": "); PutU32(rep.FallbackActive);
        PutStr(",\n  \"cciVersion\": \""); PutHex(rep.CciVersion, 8);
        PutStr("\",\n  \"cciIrq\": \""); PutHex(rep.CciIrq, 8);
        PutStr("\",\n  \"failStep\": "); PutU32(rep.Reserved[0]);
        PutStr(",\n  \"lastRegU8\": \""); PutHex(rep.Reserved[1], 2);
        PutStr("\",\n  \"obsSumLow8\": \""); PutHex(rep.Reserved[2], 2);
        PutStr("\"\n}\n");
    } else if (WstrContains(cmd, " flash")) {
        DADA_ISP_FLASH_REQ req = { sizeof(req), DADA_ISP_ABI_VERSION, DADA_ISP_FLASH_OP_STATUS, 0u, 0u, 0u };
        uint32_t has_ma = ParseU32Param(cmd, "ma", &req.CurrentMa);
        uint32_t has_ms = ParseU32Param(cmd, "ms", &req.DurationMs);
        (void)ParseU32Param(cmd, "ch", &req.ChannelMask);
        if (WstrContains(cmd, " off")) req.Mode = DADA_ISP_FLASH_OP_OFF;
        else if (WstrContains(cmd, " torch")) req.Mode = DADA_ISP_FLASH_OP_TORCH;
        else if (WstrContains(cmd, " status")) req.Mode = DADA_ISP_FLASH_OP_STATUS;
        else if (WstrContains(cmd, " flash flash") || WstrContains(cmd, " strobe") || has_ma || has_ms) req.Mode = DADA_ISP_FLASH_OP_FLASH;
        DADA_ISP_FLASH_REPLY rep = {0};
        if (!DeviceIoControl(h, DADA_ISP_FLASH_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &ret, NULL)) {
            PutStr("{\"error\":\"ioctl_failed\",\"win32\":"); PutU32(GetLastError()); PutStr("}\n");
            FlushOut(); CloseHandle(h); ExitProcess(2u);
        }
        PutStr("{\n  \"op\": \"flash\",\n  \"ntStatus\": \""); PutHex((uint32_t)rep.NtStatus, 8);
        PutStr("\",\n  \"initialized\": "); PutU32(rep.Initialized);
        PutStr(",\n  \"ownershipOk\": "); PutU32(rep.OwnershipOk);
        PutStr(",\n  \"spmiOwner\": "); PutU32(rep.SpmiOwner);
        PutStr(",\n  \"apid\": \""); PutHex(rep.Apid, 4);
        PutStr("\",\n  \"mode\": "); PutU32(rep.Mode);
        PutStr(",\n  \"activeMask\": \""); PutHex(rep.ActiveMask, 2);
        PutStr("\",\n  \"safetyClamped\": "); PutU32(rep.SafetyClamped);
        PutStr(",\n  \"ch0Ma\": "); PutU32(rep.AppliedCurrentMa[0]);
        PutStr(",\n  \"ch1Ma\": "); PutU32(rep.AppliedCurrentMa[1]);
        PutStr("\n}\n");
    } else if (WstrContains(cmd, " 3a")) {
        DADA_ISP_3A_REQ req = { sizeof(req), DADA_ISP_ABI_VERSION, ParseLensId(cmd), DADA_ISP_3A_OP_GET_STATUS, 1u, 1u, 1u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u };
        if (WstrHasToken(cmd, "set")) req.Op = DADA_ISP_3A_OP_SET_CTRL;
        else if (WstrHasToken(cmd, "af")) req.Op = DADA_ISP_3A_OP_TRIGGER_AF;
        if (ParseU32Param(cmd, "ae", &req.AeMode)) req.Flags |= DADA_ISP_3A_FLAG_SET_AE;
        int has_awb_mode = ParseU32Param(cmd, "awb", &req.AwbMode);
        if (has_awb_mode) req.Flags |= DADA_ISP_3A_FLAG_SET_AWB;
        if (ParseU32Param(cmd, "afmode", &req.AfMode)) req.Flags |= DADA_ISP_3A_FLAG_SET_AF;
        if (ParseU32Param(cmd, "exp", &req.ManualExpLines)) req.Flags |= DADA_ISP_3A_FLAG_SET_AE;
        if (ParseU32Param(cmd, "gain", &req.ManualGainQ8)) req.Flags |= DADA_ISP_3A_FLAG_SET_AE;
        int has_rgain = ParseU32Param(cmd, "rgain", &req.ManualGainRQ8);
        int has_ggain = ParseU32Param(cmd, "ggain", &req.ManualGainGQ8);
        int has_bgain = ParseU32Param(cmd, "bgain", &req.ManualGainBQ8);
        if (has_rgain || has_ggain || has_bgain) {
            req.Flags |= DADA_ISP_3A_FLAG_SET_AWB;
            if (!has_awb_mode) req.AwbMode = 2u; /* DADA_3A_MODE_MANUAL */
        }
        if (ParseU32Param(cmd, "dac", &req.ManualVcmDac)) req.Flags |= DADA_ISP_3A_FLAG_SET_AF;
        if (req.Op == DADA_ISP_3A_OP_GET_STATUS && req.Flags != 0u) {
            req.Op = DADA_ISP_3A_OP_SET_CTRL;
        }
        DADA_ISP_3A_REPLY rep = {0};
        if (!DeviceIoControl(h, DADA_ISP_3A_CTRL_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &ret, NULL)) {
            PutStr("{\"error\":\"ioctl_failed\",\"win32\":"); PutU32(GetLastError()); PutStr("}\n");
            FlushOut(); CloseHandle(h); ExitProcess(2u);
        }
        PutStr("{\n  \"op\": \"3a\",\n  \"lensId\": "); PutU32(rep.LensId);
        PutStr(",\n  \"ntStatus\": \""); PutHex((uint32_t)rep.NtStatus, 8);
        PutStr("\",\n  \"aeMode\": "); PutU32(rep.AeMode);
        PutStr(",\n  \"awbMode\": "); PutU32(rep.AwbMode);
        PutStr(",\n  \"afMode\": "); PutU32(rep.AfMode);
        PutStr(",\n  \"expLines\": "); PutU32(rep.ExpLines);
        PutStr(",\n  \"gainQ8\": "); PutU32(rep.GainQ8);
        PutStr(",\n  \"gainRQ8\": "); PutU32(rep.GainRQ8);
        PutStr(",\n  \"gainGQ8\": "); PutU32(rep.GainGQ8);
        PutStr(",\n  \"gainBQ8\": "); PutU32(rep.GainBQ8);
        if (has_rgain || has_ggain || has_bgain) {
            PutStr(",\n  \"manualGainRQ8\": "); PutU32(req.ManualGainRQ8);
            PutStr(",\n  \"manualGainGQ8\": "); PutU32(req.ManualGainGQ8);
            PutStr(",\n  \"manualGainBQ8\": "); PutU32(req.ManualGainBQ8);
        }
        PutStr(",\n  \"vcmDac\": "); PutU32(rep.VcmDac);
        PutStr(",\n  \"afState\": "); PutU32(rep.AfState);
        PutStr(",\n  \"afBestDac\": "); PutU32(rep.AfBestDac);
        PutStr(",\n  \"aeConverged\": "); PutU32(rep.AeConverged);
        PutStr(",\n  \"awbConverged\": "); PutU32(rep.AwbConverged);
        PutStr(",\n  \"afConverged\": "); PutU32(rep.AfConverged);
        PutStr(",\n  \"frameCount\": "); PutU32(rep.FrameCount);
        PutStr(",\n  \"meanLumaQ8\": "); PutU32(rep.MeanLumaQ8);
        PutStr(",\n  \"sharpness\": "); PutU64(rep.Sharpness);
        PutStr("\n}\n");
    } else {
        DADA_ISP_SNAPSHOT snap = {0};
        if (!DeviceIoControl(h, DADA_ISP_SNAPSHOT_IOCTL, NULL, 0, &snap, sizeof(snap), &ret, NULL)) {
            PutStr("{\"error\":\"ioctl_failed\",\"win32\":"); PutU32(GetLastError()); PutStr("}\n");
            FlushOut(); CloseHandle(h); ExitProcess(2u);
        }
        DADA_SMMU_SNAPSHOT ssnap = {0};
        uint32_t smmu_ok = 0u;
        HANDLE sh = CreateFileW(DADA_SMMU_DOS_NAME_WIN32, GENERIC_READ, 3u, NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
        if (sh != INVALID_HANDLE_VALUE) {
            uint32_t sret = 0u;
            if (DeviceIoControl(sh, DADA_SMMU_SNAPSHOT_IOCTL, NULL, 0, &ssnap, sizeof(ssnap), &sret, NULL) &&
                sret >= sizeof(ssnap)) {
                smmu_ok = 1u;
            }
            CloseHandle(sh);
        }
        PutStr("{\n  \"op\": \"snapshot\",\n");
        PutStr("  \"titanTopGdsc\": \""); PutHex(snap.TitanTopGdsc, 8); PutStr("\",\n");
        PutStr("  \"ipe0Gdsc\": \""); PutHex(snap.Ipe0Gdsc, 8); PutStr("\",\n");
        PutStr("  \"ofeGdsc\": \""); PutHex(snap.OfeGdsc, 8); PutStr("\",\n");
        PutStr("  \"cpasHwVersion\": \""); PutHex(snap.CpasHwVersion, 8); PutStr("\",\n");
        PutStr("  \"crmVersion\": \""); PutHex(snap.CrmVersion, 8); PutStr("\",\n");
        PutStr("  \"csid0Version\": \""); PutHex(snap.Csid0Version, 8); PutStr("\",\n");
        PutStr("  \"tfe0Version\": \""); PutHex(snap.Tfe0Version, 8); PutStr("\",\n");
        PutStr("  \"cci0Version\": \""); PutHex(snap.Cci0Version, 8); PutStr("\",\n");
        PutStr("  \"smmuId0\": \""); PutHex(snap.SmmuId0, 8); PutStr("\",\n");
        PutStr("  \"smmuId1\": \""); PutHex(snap.SmmuId1, 8); PutStr("\",\n");
        PutStr("  \"smmuIcpRouteFound\": "); PutU32(snap.SmmuIcpRouteFound); PutStr(",\n");
        PutStr("  \"smmuIfeRouteFound\": "); PutU32(snap.SmmuIfeRouteFound); PutStr(",\n");
        PutStr("  \"dadaSmmu\": {\n");
        PutStr("    \"available\": "); PutU32(smmu_ok); PutStr(",\n");
        PutStr("    \"ready\": "); PutU32(smmu_ok ? ssnap.ready : 0u); PutStr(",\n");
        PutStr("    \"hardwareStatus\": \""); PutHex(smmu_ok ? (uint32_t)ssnap.hardware_status : 0u, 8); PutStr("\",\n");
        PutStr("    \"lastError\": \""); PutHex(smmu_ok ? (uint32_t)ssnap.last_error : 0u, 8); PutStr("\",\n");
        PutStr("    \"totalRequests\": "); PutU32(smmu_ok ? ssnap.total_requests : 0u); PutStr(",\n");
        PutStr("    \"totalWrites\": "); PutU32(smmu_ok ? ssnap.total_writes : 0u); PutStr(",\n");
        PutStr("    \"errorCount\": "); PutU32(smmu_ok ? ssnap.error_count : 0u); PutStr(",\n");
        PutStr("    \"activeClients\": "); PutU32(smmu_ok ? ssnap.active_clients : 0u); PutStr(",\n");
        PutStr("    \"freeSlots\": "); PutU32(smmu_ok ? ssnap.smmu.free_slots : 0u); PutStr(",\n");
        PutStr("    \"ufsDmaPath\": "); PutU32(smmu_ok ? ssnap.smmu.stream[0].dma_path : 0u); PutStr(",\n");
        PutStr("    \"clients\": [");
        if (smmu_ok) {
            uint32_t cnt = ssnap.active_clients;
            if (cnt > DADA_SMMU_MAX_AUDIT_CLIENTS) cnt = DADA_SMMU_MAX_AUDIT_CLIENTS;
            for (uint32_t ci = 0; ci < cnt; ci++) {
                const DADA_SMMU_AUDIT_ENTRY *ce = &ssnap.clients[ci];
                UCHAR tag_ascii[5];
                for (uint32_t b = 0; b < 4u; b++) {
                    UCHAR ch = (UCHAR)((ce->client_tag >> (b * 8u)) & 0xFFu);
                    tag_ascii[b] = (ch >= 0x20u && ch <= 0x7Eu) ? ch : '.';
                }
                tag_ascii[4] = 0;
                uint32_t scnt = ce->count;
                if (scnt > DADA_SMMU_MAX_REQ_STREAMS) scnt = DADA_SMMU_MAX_REQ_STREAMS;
                PutStr(ci == 0 ? "\n" : ",\n");
                PutStr("      {\"tag\": \""); PutJsonStr(tag_ascii, 4);
                PutStr("\", \"tagHex\": \""); PutHex(ce->client_tag, 8);
                PutStr("\", \"count\": "); PutU32(scnt);
                PutStr(", \"hits\": "); PutU32(ce->hits);
                PutStr(", \"slots\": [");
                for (uint32_t si = 0; si < scnt; si++) {
                    if (si > 0) PutStr(", ");
                    PutU32(ce->slots[si]);
                }
                PutStr("], \"smrs\": [");
                for (uint32_t si = 0; si < scnt; si++) {
                    if (si > 0) PutStr(", ");
                    PutStr("\""); PutHex(ce->smrs[si], 8); PutStr("\"");
                }
                PutStr("]}");
            }
            if (cnt > 0u) PutStr("\n    ");
        }
        PutStr("]\n  },\n");
        PutStr("  \"cores\": {\n");
        EmitCoreJson("icp0", &snap.Core[0], 1);
        EmitCoreJson("icp1", &snap.Core[1], 0);
        PutStr("  }\n}\n");
    }

    FlushOut();
    CloseHandle(h);
    ExitProcess(0u);
}

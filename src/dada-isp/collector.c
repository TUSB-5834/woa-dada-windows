/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Freestanding ARM64 user-mode CLI collector for \\.\DadaIsp (ROOT\DADAISP).
 * Usage:
 *   dada_isp_collector snapshot
 *   dada_isp_collector boot-icp [0|1|both]
 *   dada_isp_collector ping [0|1]
 *   dada_isp_collector shutdown [0|1|both]
 *   dada_isp_collector probe-sensor [wide|tele]
 */
#include <stdint.h>
#include <stddef.h>
#include "abi.h"

typedef void *HANDLE;
typedef int BOOL;
typedef uint16_t WCHAR;
#define INVALID_HANDLE_VALUE ((HANDLE)(intptr_t)-1)
#define STD_OUTPUT_HANDLE    ((uint32_t)-11)
#define GENERIC_READ         0x80000000u
#define GENERIC_WRITE        0x40000000u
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

static void PutJsonStr(const UCHAR *s, size_t max_len) {
    for (size_t i = 0; i < max_len && s[i]; i++) {
        char c = (char)s[i];
        if (c == '"' || c == '\\') {
            if (gPos + 2u < sizeof(gOut)) { gOut[gPos++] = '\\'; gOut[gPos++] = c; }
        } else if ((unsigned char)c >= 0x20u && (unsigned char)c <= 0x7Eu) {
            if (gPos + 1u < sizeof(gOut)) gOut[gPos++] = c;
        }
    }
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
    PutStr("      \"carveoutPhys\": \""); PutHex(c->CarveoutPhys, 8); PutStr("\",\n");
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
        DADA_ISP_SENSOR_REQ req = { sizeof(req), DADA_ISP_ABI_VERSION, DADA_ISP_SENSOR_WIDE_OVX9100, 0 };
        if (WstrContains(cmd, "tele")) req.SensorIndex = DADA_ISP_SENSOR_TELE_S5KJN5;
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
        PutStr("\",\n  \"observedChipId\": \""); PutHex(rep.ObservedChipId, 4);
        PutStr("\",\n  \"matched\": "); PutU32(rep.ChipIdMatched);
        PutStr("\n}\n");
    } else if (WstrContains(cmd, "create-handle")) {
        DADA_ISP_HANDLE_REQ req = {
            sizeof(req), DADA_ISP_ABI_VERSION, 0u, 2u, 1500u, 0u,
            0x4441444149504530ULL, 1ULL
        };
        if (WstrContains(cmd, " 1")) {
            req.CoreIndex = 1u;
            req.UserArg1 = 0x444144414F464531ULL;
        }
        if (WstrContains(cmd, "nrt")) req.HandleType = 3u;
        else if (WstrContains(cmd, "srt")) req.HandleType = 4u;
        else if (WstrContains(cmd, "bps")) req.HandleType = 1u;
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
    } else if (WstrContains(cmd, "capture-raw")) {
        DADA_ISP_CAPTURE_REQ req = { sizeof(req), DADA_ISP_ABI_VERSION, 0u, 0u, 1200u, 0u, 0u, 0u };
        if (WstrContains(cmd, " rx")) req.Flags |= 1u;
        if (WstrContains(cmd, " frame")) req.Flags |= 2u;
        if (WstrContains(cmd, " prime")) req.Flags |= 4u;
        if (WstrContains(cmd, " qos") || WstrContains(cmd, " scmqos")) req.Flags |= 8u;
        if (WstrContains(cmd, " force2b")) req.Flags |= 0x10u;
        if (WstrContains(cmd, " crmorder")) req.Flags |= 0x20u;
        if (WstrContains(cmd, " cached")) req.Flags |= 0x40u;
        if (WstrContains(cmd, " nopixstore")) req.Flags |= 0x80u;
        if (WstrContains(cmd, " rdiqos")) req.Flags |= 0x4000u;
        if (WstrContains(cmd, " prefetch")) req.Flags |= 0x8000u;
        if (WstrContains(cmd, " shift256")) req.Flags |= 0x200000u;
        if (WstrContains(cmd, " ubwc0")) req.Flags |= 0x400000u;
        if (WstrContains(cmd, " forcehf")) req.Flags |= 0x800000u;
        if (WstrContains(cmd, " nocread")) req.Flags |= 0x1000000u;
        if (WstrContains(cmd, " tbu64")) req.Flags |= 0x2000000u;
        if (WstrContains(cmd, " lowpa")) req.Flags |= 0x4000000u;
        if (WstrContains(cmd, " evenonly")) req.Flags |= 0x8000000u;
        if (WstrContains(cmd, " tbuatos")) req.Flags |= 0x10000000u;
        if (WstrContains(cmd, " rton")) req.Flags |= 0x20000000u;
        if (WstrContains(cmd, " shdrm")) req.Flags |= 0x40000000u;
        if (WstrContains(cmd, " vcrop16")) req.Flags |= 0x80000000u;
        if (WstrContains(cmd, " mnocpre")) req.ExtraFlags |= 1u;
        if (WstrContains(cmd, " capfe")) req.ExtraFlags |= 2u;
        if (WstrContains(cmd, " payfmt")) req.ExtraFlags |= 4u;
        if (WstrContains(cmd, " rdionly")) req.ExtraFlags |= 8u;
        if (WstrContains(cmd, " hcropinv")) req.ExtraFlags |= 0x10u;
        if (WstrContains(cmd, " epd")) req.ExtraFlags |= 0x20u;
        if (WstrContains(cmd, " vcmode")) req.ExtraFlags |= 0x40u;
        if (WstrContains(cmd, " eotp")) req.ExtraFlags |= 0x80u;
        if (WstrContains(cmd, " init4680")) req.ExtraFlags |= 0x100u;
        if (WstrContains(cmd, " stride256")) req.ExtraFlags |= 0x200u;
        if (WstrContains(cmd, " vcrop ")) req.ExtraFlags |= 0x400u;
        if (WstrContains(cmd, " vcrop") && !WstrContains(cmd, " vcrop16")) req.ExtraFlags |= 0x400u;
        if (WstrContains(cmd, " ctxt1")) req.ExtraFlags |= 0x800u;
        if (WstrContains(cmd, " shift512")) req.ExtraFlags |= 0x1000u;
        if (WstrContains(cmd, " highpa")) req.ExtraFlags |= 0x2000u;
        if (WstrContains(cmd, " tightpoll")) req.ExtraFlags |= 0x4000u;
        if (WstrContains(cmd, " ubwc1026")) req.ExtraFlags |= 0x8000u;
        if (WstrContains(cmd, " skipmnoc")) req.ExtraFlags |= 0x10000u;
        if (WstrContains(cmd, " acv")) req.ExtraFlags |= 0x20000u;
        if (WstrContains(cmd, " crmhi")) req.ExtraFlags |= 0x40000u;
        if (WstrContains(cmd, " tfe1")) req.ExtraFlags |= 0x80000u;
        if (WstrContains(cmd, " altcb")) req.ExtraFlags |= 0x100000u;
        if (WstrContains(cmd, " throtread")) req.ExtraFlags |= 0x200000u;
        if (WstrContains(cmd, " throtsync")) req.ExtraFlags |= 0x400000u;
        if (WstrContains(cmd, " mnocbyp")) req.ExtraFlags |= 0x800000u;
        if (WstrContains(cmd, " s1pt")) req.ExtraFlags |= 0x01000000u;
        if (WstrContains(cmd, " s1nc")) req.ExtraFlags |= 0x02000000u;
        if (WstrContains(cmd, " s1mask3")) req.ExtraFlags |= 0x04000000u;
        if (WstrContains(cmd, " tfe2")) req.ExtraFlags |= 0x08000000u;
        if (WstrContains(cmd, " qtbvote")) req.ExtraFlags |= 0x10000000u;
        if (WstrContains(cmd, " waitsafe")) req.ExtraFlags |= 0x20000000u;
        if (WstrContains(cmd, " s1id")) req.ExtraFlags |= 0x40000000u;
        if (WstrContains(cmd, " sbmclr")) req.ExtraFlags |= 0x80000000u;
        if (WstrContains(cmd, " qtbinit")) req.QtbFlags |= 1u;
        if (WstrContains(cmd, " qtb18mdp")) req.QtbFlags |= 2u;
        if (WstrContains(cmd, " qtb1p")) req.QtbFlags |= 4u;
        if (WstrContains(cmd, " qtbrestore")) req.QtbFlags |= 8u;
        if (WstrContains(cmd, " noqmip")) req.QtbFlags |= 0x10u;
        if (WstrContains(cmd, " gemread")) req.QtbFlags |= 0x20u;
        if (WstrContains(cmd, " gemsync")) req.QtbFlags |= 0x40u;
        if (WstrContains(cmd, " crmhw")) req.QtbFlags |= 0x80u;
        if (WstrContains(cmd, " noscid")) req.QtbFlags |= 0x100u;
        if (WstrContains(cmd, " mnocerr")) req.QtbFlags |= 0x200u;
        if (WstrContains(cmd, " mm1bw")) req.QtbFlags |= 0x400u;
        /* Parse optional rate=<dec>, settle=<dec>, dt=<dec>, vc=<dec> */
        for (const wchar_t *p = cmd; *p; p++) {
            if (p[0] == L'r' && p[1] == L'a' && p[2] == L't' && p[3] == L'e' && p[4] == L'=') {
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
            }
        }
        static DADA_ISP_CAPTURE_REPLY rep;
        for (size_t z = 0; z < sizeof(rep); z++) ((unsigned char *)&rep)[z] = 0u;
        if (!DeviceIoControl(h, DADA_ISP_CAPTURE_RAW_IOCTL, &req, sizeof(req), &rep, sizeof(rep), &ret, NULL)) {
            PutStr("{\"error\":\"ioctl_failed\",\"win32\":"); PutU32(GetLastError()); PutStr("}\n");
            FlushOut(); CloseHandle(h); ExitProcess(2u);
        }
        PutStr("{\n  \"op\": \"capture-raw\",\n  \"step\": "); PutU32(rep.Step);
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
        PutStr("\",\n  \"csidRdi0Status\": \""); PutHex(rep.CsidRdi0Status, 8);
        PutStr("\",\n  \"csidShortPkt\": \""); PutHex(rep.CsidShortPkt, 8);
        PutStr("\",\n  \"csidLongPkt\": \""); PutHex(rep.CsidLongPkt, 8);
        PutStr("\",\n  \"csidLongPkt1\": \""); PutHex(rep.CsidLongPkt1, 8);
        PutStr("\",\n  \"csidCphyPkt\": \""); PutHex(rep.CsidCphyPkt, 8);
        PutStr("\",\n  \"csidRdi0Err\": \""); PutHex(rep.CsidRdi0Err, 8);
        PutStr("\",\n  \"csidRdi0Cfg0\": \""); PutHex(rep.CsidRdi0Cfg0, 8);
        PutStr("\",\n  \"tfeIrq\": \""); PutHex(rep.TfeIrq, 8);
        PutStr("\",\n  \"tfeBusIrq\": \""); PutHex(rep.TfeBusIrq, 8);
        PutStr("\",\n  \"tfeBusIrq1\": \""); PutHex(rep.TfeBusIrq1, 8);
        PutStr("\",\n  \"tfeViolation\": \""); PutHex(rep.TfeViolation, 8);
        PutStr("\",\n  \"tfeWmStatus0\": \""); PutHex(rep.TfeWmStatus0, 8);
        PutStr("\",\n  \"tfeWmStatus1\": \""); PutHex(rep.TfeWmStatus1, 8);
        PutStr("\",\n  \"tfeOverflow\": \""); PutHex(rep.TfeOverflow, 8);
        PutStr("\",\n  \"tfeSizeErr\": \""); PutHex(rep.TfeSizeErr, 8);
        PutStr("\",\n  \"tfeWmConsumed\": \""); PutHex(rep.TfeWmConsumed, 8);
        PutStr("\",\n  \"tfeWmFrame\": \""); PutHex(rep.TfeWmFrame, 8);
        PutStr("\",\n  \"tfeWmFifo\": \""); PutHex(rep.TfeWmFifo, 8);
        PutStr("\",\n  \"tfeWmClient\": \""); PutHex(rep.TfeWmClient, 8);
        PutStr("\",\n  \"tfeTopSplitter\": \""); PutHex(rep.TfeTopSplitter, 8);
        PutStr("\",\n  \"camNocRdiFill\": \""); PutHex(rep.CamNocRdiFill, 8);
        PutStr("\",\n  \"hfTbuOtLow\": \""); PutHex(rep.HfTbuOtLow, 8);
        PutStr("\",\n  \"smmuIfeS2cr\": \""); PutHex(rep.SmmuIfeS2cr, 8);
        PutStr("\",\n  \"smmuCbCbar\": \""); PutHex(rep.SmmuCbCbar, 8);
        PutStr("\",\n  \"smmuCbSctlr\": \""); PutHex(rep.SmmuCbSctlr, 8);
        PutStr("\",\n  \"smmuCbFsr\": \""); PutHex(rep.SmmuCbFsr, 8);
        PutStr("\",\n  \"smmuGfsr\": \""); PutHex(rep.SmmuGfsr, 8);
        PutStr("\",\n  \"smmuGfsynr0\": \""); PutHex(rep.SmmuGfsynr0, 8);
        PutStr("\",\n  \"smmuGfsynr1\": \""); PutHex(rep.SmmuGfsynr1, 8);
        PutStr("\",\n  \"scmQosRet\": \""); PutHex(rep.ScmQosRet, 8);
        PutStr("\",\n  \"scmRdiQosRet\": \""); PutHex(rep.ScmRdiQosRet, 8);
        PutStr("\",\n  \"mnocHf0Qos\": \""); PutHex(rep.MnocHf0Qos, 8);
        PutStr("\",\n  \"mnocHf1Qos\": \""); PutHex(rep.MnocHf1Qos, 8);
        PutStr("\",\n  \"smmuCbFarLo\": \""); PutHex(rep.SmmuCbFarLo, 8);
        PutStr("\",\n  \"smmuCbFsynr0\": \""); PutHex(rep.SmmuCbFsynr0, 8);
        PutStr("\",\n  \"smmuCr0\": \""); PutHex(rep.SmmuCr0, 8);
        PutStr("\",\n  \"gccHfAxiCbcr\": \""); PutHex(rep.GccHfAxiCbcr, 8);
        PutStr("\",\n  \"camccRtAxiCbcr\": \""); PutHex(rep.CamccRtAxiCbcr, 8);
        PutStr("\",\n  \"camRpmhFeDdr\": \""); PutHex(rep.CamRpmh[0], 8);
        PutStr("\",\n  \"camRpmhFeMnoc\": \""); PutHex(rep.CamRpmh[1], 8);
        PutStr("\",\n  \"camRpmhBeDdr\": \""); PutHex(rep.CamRpmh[2], 8);
        PutStr("\",\n  \"camRpmhBeMnoc\": \""); PutHex(rep.CamRpmh[3], 8);
        PutStr("\",\n  \"camRpmhShub\": \""); PutHex(rep.CamRpmh[4], 8);
        PutStr("\",\n  \"scmIoStatus\": \""); PutHex(rep.ScmIoStatus, 8);
        PutStr("\",\n  \"nocRtErrVld\": \""); PutHex(rep.NocRtErrVld, 8);
        PutStr("\",\n  \"nocRtErrLog0\": \""); PutHex(rep.NocRtErrLog0, 8);
        PutStr("\",\n  \"nocRtErrLog0Hi\": \""); PutHex(rep.NocRtErrLog0Hi, 8);
        PutStr("\",\n  \"nocRtErrLog1\": \""); PutHex(rep.NocRtErrLog1, 8);
        PutStr("\",\n  \"nocRtErrLog1Hi\": \""); PutHex(rep.NocRtErrLog1Hi, 8);
        PutStr("\",\n  \"nocRtErrLog2Lo\": \""); PutHex(rep.NocRtErrLog2Lo, 8);
        PutStr("\",\n  \"nocRtErrLog2Hi\": \""); PutHex(rep.NocRtErrLog2Hi, 8);
        PutStr("\",\n  \"nocRtErrLog3Lo\": \""); PutHex(rep.NocRtErrLog3Lo, 8);
        PutStr("\",\n  \"nocRtErrLog3Hi\": \""); PutHex(rep.NocRtErrLog3Hi, 8);
        PutStr("\",\n  \"nocRtMainCtl\": \""); PutHex(rep.NocRtMainCtl, 8);
        PutStr("\",\n  \"nocRtErrVldBefore\": \""); PutHex(rep.NocRtErrVldBefore, 8);
        PutStr("\",\n  \"nocRt4MaxWrBefore\": \""); PutHex(rep.NocRt4MaxWrBefore, 8);
        PutStr("\",\n  \"nocRt4MaxWrAfterStop\": \""); PutHex(rep.NocRt4MaxWrAfterStop, 8);
        PutStr("\",\n  \"hfTbuPort0Peak\": \""); PutHex(rep.HfTbuPort0Peak, 16);
        PutStr("\",\n  \"hfTbuPort1Peak\": \""); PutHex(rep.HfTbuPort1Peak, 16);
        PutStr("\",\n  \"mdpTbuStat0\": \""); PutHex(rep.MdpTbuStat0, 8);
        PutStr("\",\n  \"mdpTbuStat1\": \""); PutHex(rep.MdpTbuStat1, 8);
        PutStr("\",\n  \"tfePwrIso\": \""); PutHex(rep.TfePwrIso, 8);
        PutStr("\",\n  \"tfeWmBwLimit\": \""); PutHex(rep.TfeWmBwLimit, 8);
        PutStr("\",\n  \"nocRtSbmStatBefore\": \""); PutHex(rep.NocRtSbmStatBefore, 8);
        PutStr("\",\n  \"nocRtSenseBefore\": \""); PutHex(rep.NocRtSenseBefore, 8);
        PutStr("\",\n  \"nocRtSenseAfter\": \""); PutHex(rep.NocRtSenseAfter, 8);
        PutStr("\",\n  \"nocRt4Regs\": \"");
        for (ULONG i = 0; i < 8u; i++) { if (i) PutStr(","); PutHex(rep.NocRt4Regs[i], 8); }
        PutStr("\",\n  \"nocRt4DynAttr\": \""); PutHex(rep.NocRt4DynAttr, 8);
        PutStr("\",\n  \"nocNrtErrVld\": \""); PutHex(rep.NocNrtErrVld, 8);
        PutStr("\",\n  \"hfTbuId\": \""); PutHex(rep.HfTbuId, 8);
        PutStr("\",\n  \"mdpTbuId\": \""); PutHex(rep.MdpTbuId, 8);
        PutStr("\",\n  \"sfTbuId\": \""); PutHex(rep.SfTbuId, 8);
        PutStr("\",\n  \"sfTbuStat0\": \""); PutHex(rep.SfTbuStat0, 8);
        PutStr("\",\n  \"sfTbuStat1\": \""); PutHex(rep.SfTbuStat1, 8);
        PutStr("\",\n  \"hfTbuAtosStatus\": \""); PutHex(rep.HfTbuAtosStatus, 8);
        PutStr("\",\n  \"hfTbuAtosPar\": \""); PutHex(rep.HfTbuAtosPar, 16);
        PutStr("\",\n  \"smmuCbActlr\": \""); PutHex(rep.SmmuCbActlr, 8);
        PutStr("\",\n  \"smmuMdpActlr\": \""); PutHex(rep.SmmuMdpActlr, 8);
        PutStr("\",\n  \"smmuAnyFaultBank\": \""); PutHex(rep.SmmuAnyFaultBank, 8);
        PutStr("\",\n  \"smmuAnyFaultFsr\": \""); PutHex(rep.SmmuAnyFaultFsr, 8);
        PutStr("\",\n  \"smmuAnyFaultFarLo\": \""); PutHex(rep.SmmuAnyFaultFarLo, 8);
        PutStr("\",\n  \"smmuAnyFaultFsynr0\": \""); PutHex(rep.SmmuAnyFaultFsynr0, 8);
        PutStr("\",\n  \"cpasCaps\": \""); PutHex(rep.CpasCaps[0], 8); PutStr(","); PutHex(rep.CpasCaps[1], 8);
        PutStr("\",\n  \"gccRegs\": \"");
        for (ULONG i = 0; i < 9u; i++) { if (i) PutStr(","); PutHex(rep.GccRegs[i], 8); }
        PutStr("\",\n  \"camccRegs\": \"");
        for (ULONG i = 0; i < 16u; i++) { if (i) PutStr(","); PutHex(rep.CamccRegs[i], 8); }
        PutStr("\",\n  \"mnocSfRegs\": \"");
        for (ULONG i = 0; i < 5u; i++) { if (i) PutStr(","); PutHex(rep.MnocSfRegs[i], 8); }
        PutStr("\",\n  \"hfTbuTrace\": \"");
        for (ULONG i = 0; i < 8u; i++) { if (i) PutStr(","); PutHex(rep.HfTbuTrace[i], 16); }
        PutStr("\",\n  \"mdpTbuTrace\": \"");
        for (ULONG i = 0; i < 8u; i++) { if (i) PutStr(","); PutHex(rep.MdpTbuTrace[i], 16); }
        PutStr("\",\n  \"nocRt4MaxWrAfterBusOff\": \""); PutHex(rep.NocRt4MaxWrAfterBusOff, 8);
        PutStr("\",\n  \"smmuDumpCount\": "); PutU32(rep.SmmuDumpCount);
        PutStr(",\n  \"smmuDump\": \"");
        for (ULONG i = 0; i < rep.SmmuDumpCount && i < 16u; i++) {
            if (i) PutStr(";");
            PutU32(rep.SmmuDump[i][0]); PutStr(":");
            PutHex(rep.SmmuDump[i][1], 8); PutStr(":");
            PutHex(rep.SmmuDump[i][2], 8); PutStr(":");
            PutHex(rep.SmmuDump[i][3], 8); PutStr(":");
            PutHex(rep.SmmuDump[i][4], 8);
        }
        PutStr("\",\n  \"csidRdi0Camif1\": \""); PutHex(rep.CsidRdi0Camif1, 8);
        PutStr("\",\n  \"csidRdi0RupAup\": \""); PutHex(rep.CsidRdi0RupAup, 8);
        PutStr("\",\n  \"csidRdi0FrameId\": \""); PutHex(rep.CsidRdi0FrameId, 8);
        PutStr("\",\n  \"csidRdi0Measure1\": \""); PutHex(rep.CsidRdi0Measure1, 8);
        PutStr("\",\n  \"csidDebugViol\": \""); PutHex(rep.CsidDebugViol, 8);
        PutStr("\",\n  \"csidRdi0BytesPong\": "); PutU32(rep.CsidRdi0BytesPong);
        PutStr(",\n  \"csidRdi0Cfg1\": \""); PutHex(rep.CsidRdi0Cfg1, 8);
        PutStr("\",\n  \"csidRxIrq2\": \""); PutHex(rep.CsidRxIrq2, 8);
        PutStr("\",\n  \"csidRxIrqMid\": \""); PutHex(rep.CsidRxIrqMid, 8);
        PutStr("\",\n  \"csidUnmapLong0\": \""); PutHex(rep.CsidUnmapLong0, 8);
        PutStr("\",\n  \"csidShortPkt1\": \""); PutHex(rep.CsidShortPkt1, 8);
        PutStr("\",\n  \"crmCheck\": \"");
        for (ULONG i = 0; i < 7u; i++) { if (i) PutStr(","); PutHex(rep.CrmCheck[i], 8); }
        PutStr("\",\n  \"hfTbuStat1And\": \""); PutHex(rep.HfTbuStat1And, 8);
        PutStr("\",\n  \"hfTbuStat1Or\": \""); PutHex(rep.HfTbuStat1Or, 8);
        PutStr("\",\n  \"gcc26Extra\": \"");
        for (ULONG i = 0; i < 8u; i++) { if (i) PutStr(","); PutHex(rep.Gcc26Extra[i], 8); }
        PutStr("\",\n  \"cpasExtra\": \"");
        for (ULONG i = 0; i < 8u; i++) { if (i) PutStr(","); PutHex(rep.CpasExtra[i], 8); }
        PutStr("\",\n  \"smmuSacr\": \""); PutHex(rep.SmmuSacr, 8);
        PutStr("\",\n  \"smmuRouteStatus\": \""); PutHex(rep.SmmuRouteStatus, 8);
        PutStr("\",\n  \"gcc7dBefore\": \"");
        for (ULONG i = 0; i < 10u; i++) { if (i) PutStr(","); PutHex(rep.Gcc7dBefore[i], 8); }
        PutStr("\",\n  \"gcc7dAfter\": \"");
        for (ULONG i = 0; i < 10u; i++) { if (i) PutStr(","); PutHex(rep.Gcc7dAfter[i], 8); }
        PutStr("\",\n  \"throttleRt0\": \"");
        for (ULONG i = 0; i < 8u; i++) { if (i) PutStr(","); PutHex(rep.ThrottleRt0[i], 8); }
        PutStr("\",\n  \"throttleRt1\": \"");
        for (ULONG i = 0; i < 8u; i++) { if (i) PutStr(","); PutHex(rep.ThrottleRt1[i], 8); }
        PutStr("\",\n  \"nocRtSbmExtra\": \"");
        for (ULONG i = 0; i < 4u; i++) { if (i) PutStr(","); PutHex(rep.NocRtSbmExtra[i], 8); }
        PutStr("\",\n  \"smmuS1Bank\": \""); PutHex(rep.SmmuS1Bank, 8);
        PutStr("\",\n  \"smmuS1CbOff\": \""); PutHex(rep.SmmuS1CbOff, 8);
        PutStr("\",\n  \"smmuS1FsrAfter\": \""); PutHex(rep.SmmuS1FsrAfter, 8);
        PutStr("\",\n  \"smmuS1FarLo\": \""); PutHex(rep.SmmuS1FarLo, 8);
        PutStr("\",\n  \"smmuS1Fsynr0\": \""); PutHex(rep.SmmuS1Fsynr0, 8);
        PutStr("\",\n  \"smmuCb4Regs\": \"");
        for (ULONG i = 0; i < 4u; i++) { if (i) PutStr(","); PutHex(rep.SmmuCb4Regs[i], 8); }
        PutStr("\",\n  \"smmuS1Ttbr0Pa\": \""); PutHex(rep.SmmuS1Ttbr0Pa, 16);
        PutStr("\",\n  \"smmuS1Iova\": \""); PutHex(rep.SmmuS1Iova, 16);
        PutStr("\",\n  \"qtbCfgBefore\": \"");
        for (ULONG i = 0; i < 6u; i++) { if (i) PutStr(","); PutHex(rep.QtbCfgBefore[i], 8); }
        PutStr("\",\n  \"qtbCfgAfter\": \"");
        for (ULONG i = 0; i < 4u; i++) { if (i) PutStr(","); PutHex(rep.QtbCfgAfter[i], 8); }
        PutStr("\",\n  \"nocRtSenseAfterQch\": \""); PutHex(rep.NocRtSenseAfterQch, 8);
        PutStr("\",\n  \"nocRtSenseAfterSensor\": \""); PutHex(rep.NocRtSenseAfterSensor, 8);
        PutStr("\",\n  \"nocRtSenseAfterWm\": \""); PutHex(rep.NocRtSenseAfterWm, 8);
        PutStr("\",\n  \"nocRtSampleCount\": \""); PutHex(rep.NocRtSampleCount, 8);
        PutStr("\",\n  \"nocRtErrFirstSample\": \""); PutHex(rep.NocRtErrFirstSample, 8);
        PutStr("\",\n  \"nocRtTimeline\": \"");
        for (ULONG i = 0; i < rep.NocRtSampleCount && i < 16u; i++) {
            if (i) PutStr(";");
            PutHex(rep.NocRtSenseSamples[i], 8); PutStr(":");
            PutHex(rep.NocRtErrVldSamples[i], 8); PutStr(":");
            PutHex(rep.NocRt4MaxWrSamples[i], 8); PutStr(":");
            PutHex(rep.NocRtSbmSamples[i], 8); PutStr(":");
            PutHex(rep.TfeWmStatusSamples[i], 8);
        }
        PutStr("\",\n  \"nocRtSbmStat\": \""); PutHex(rep.NocRtSbmStat, 8);
        PutStr("\",\n  \"nocRt4MaxWr\": \""); PutHex(rep.NocRt4MaxWr, 8);
        PutStr("\",\n  \"nocRt0MaxWr\": \""); PutHex(rep.NocRt0MaxWr, 8);
        PutStr("\",\n  \"nocRt1MaxWr\": \""); PutHex(rep.NocRt1MaxWr, 8);
        PutStr("\",\n  \"nocRt2MaxWr\": \""); PutHex(rep.NocRt2MaxWr, 8);
        PutStr("\",\n  \"hfTbuStat0\": \""); PutHex(rep.HfTbuStat0, 8);
        PutStr("\",\n  \"hfTbuStat1\": \""); PutHex(rep.HfTbuStat1, 8);
        PutStr("\",\n  \"hfTbuPort0Ot\": \""); PutHex(rep.HfTbuPort0Ot, 16);
        PutStr("\",\n  \"hfTbuPort1Ot\": \""); PutHex(rep.HfTbuPort1Ot, 16);
        PutStr("\",\n  \"smmuMdpS2cr\": \""); PutHex(rep.SmmuMdpS2cr, 8);
        PutStr("\",\n  \"smmuMdpSctlr\": \""); PutHex(rep.SmmuMdpSctlr, 8);
        PutStr("\",\n  \"smmuAltIdCount\": "); PutU32(rep.SmmuAltIdCount);
        PutStr(",\n  \"smmuAltIdBank\": \""); PutHex(rep.SmmuAltIdBank, 8);
        PutStr("\",\n  \"smmuAltIdSctlr\": \""); PutHex(rep.SmmuAltIdSctlr, 8);
        PutStr("\",\n  \"smmu1cMatches\": "); PutU32(rep.Smmu1cMatches);
        PutStr(",\n  \"mnocHf0Regs\": \""); PutHex(rep.MnocHf0Regs[0], 8); PutStr(","); PutHex(rep.MnocHf0Regs[1], 8); PutStr(","); PutHex(rep.MnocHf0Regs[2], 8); PutStr(","); PutHex(rep.MnocHf0Regs[3], 8);
        PutStr("\",\n  \"mnocHf1Regs\": \""); PutHex(rep.MnocHf1Regs[0], 8); PutStr(","); PutHex(rep.MnocHf1Regs[1], 8); PutStr(","); PutHex(rep.MnocHf1Regs[2], 8); PutStr(","); PutHex(rep.MnocHf1Regs[3], 8);
        PutStr("\",\n  \"gemHf0Regs\": \"");
        for (ULONG i = 0; i < 5u; i++) { if (i) PutStr(","); PutHex(rep.GemHf0Regs[i], 8); }
        PutStr("\",\n  \"gemHf1Regs\": \"");
        for (ULONG i = 0; i < 5u; i++) { if (i) PutStr(","); PutHex(rep.GemHf1Regs[i], 8); }
        PutStr("\",\n  \"mnocHf0Ext\": \"");
        for (ULONG i = 0; i < 5u; i++) { if (i) PutStr(","); PutHex(rep.MnocHf0Ext[i], 8); }
        PutStr("\",\n  \"mnocHf1Ext\": \"");
        for (ULONG i = 0; i < 5u; i++) { if (i) PutStr(","); PutHex(rep.MnocHf1Ext[i], 8); }
        PutStr("\",\n  \"gemHf0Ext\": \"");
        for (ULONG i = 0; i < 5u; i++) { if (i) PutStr(","); PutHex(rep.GemHf0Ext[i], 8); }
        PutStr("\",\n  \"gemHf1Ext\": \"");
        for (ULONG i = 0; i < 5u; i++) { if (i) PutStr(","); PutHex(rep.GemHf1Ext[i], 8); }
        PutStr("\",\n  \"mnocErrRegs\": \"");
        for (ULONG i = 0; i < 18u; i++) { if (i) PutStr(","); PutHex(rep.MnocErrRegs[i], 8); }
        PutStr("\",\n  \"csidRdi0Bytes\": "); PutU32(rep.CsidRdi0Bytes);
        PutStr(",\n  \"tfeDebugTop\": \""); PutHex(rep.TfeDebugTop, 8);
        PutStr("\",\n  \"packets\": "); PutU32(rep.Packets);
        PutStr(",\n  \"measuredSize\": \""); PutHex(rep.MeasuredSize, 8);
        PutStr("\",\n  \"nonZeroBytes\": "); PutU32(rep.NonZeroBytes);
        PutStr(",\n  \"even256NonZero\": "); PutU32(rep.Even256NonZero);
        PutStr(",\n  \"odd256NonZero\": "); PutU32(rep.Odd256NonZero);
        PutStr(",\n  \"firstNonZeroOff\": \""); PutHex(rep.FirstNonZeroOff, 8);
        PutStr("\",\n  \"lastNonZeroOff\": \""); PutHex(rep.LastNonZeroOff, 8);
        PutStr("\",\n  \"firstWord0\": \""); PutHex(rep.FirstWord0, 8);
        PutStr("\",\n  \"firstWord1\": \""); PutHex(rep.FirstWord1, 8);
        PutStr("\",\n  \"frameSavedOk\": "); PutU32(rep.FrameSavedOk);
        PutStr(",\n  \"framePhys\": \""); PutHex(rep.FramePhys, 16);
        PutStr("\"\n}\n");
    } else {
        DADA_ISP_SNAPSHOT snap = {0};
        if (!DeviceIoControl(h, DADA_ISP_SNAPSHOT_IOCTL, NULL, 0, &snap, sizeof(snap), &ret, NULL)) {
            PutStr("{\"error\":\"ioctl_failed\",\"win32\":"); PutU32(GetLastError()); PutStr("}\n");
            FlushOut(); CloseHandle(h); ExitProcess(2u);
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
        PutStr("  \"smmuIcpRouteFound\": "); PutU32(snap.SmmuIcpRouteFound); PutStr(",\n");
        PutStr("  \"smmuIfeRouteFound\": "); PutU32(snap.SmmuIfeRouteFound); PutStr(",\n");
        PutStr("  \"cores\": {\n");
        EmitCoreJson("icp0", &snap.Core[0], 1);
        EmitCoreJson("icp1", &snap.Core[1], 0);
        PutStr("  }\n}\n");
    }

    FlushOut();
    CloseHandle(h);
    ExitProcess(0u);
}

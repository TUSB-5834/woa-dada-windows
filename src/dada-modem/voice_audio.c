/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "voice_audio.h"
#include <mmsystem.h>
#include <string.h>

#define DADA_VOICE_GRAPH_ROOT_W  L"C:\\ProgramData\\Dada\\Modem\\ro\\voice-graph"
#define DADA_AUDIO_DIAG_PATH_W   L"\\\\.\\DadaAudioDiag"
#define DADA_VOICE_PACK_CAP      (192u * 1024u)
#define DADA_DRVM_MAPPER_PREFERRED_GET 0x2015u
#define DADA_HOST_RX_SLOTS       6u
#define DADA_HOST_RX_BUF_BYTES   3840u /* 20 ms @ 48 kHz 16-bit stereo */

typedef struct {
    char Buf[384];
    dm_u32 Len;
} VALOG;

static void vl_str(VALOG *l, const char *s) {
    while (s && *s && l->Len + 1u < sizeof(l->Buf)) l->Buf[l->Len++] = *s++;
    l->Buf[l->Len] = '\0';
}

static void vl_u32(VALOG *l, dm_u32 v) {
    char tmp[16];
    dm_u32 n = 0u;
    if (v == 0u) tmp[n++] = '0';
    else while (v > 0u) { tmp[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (n > 0u && l->Len + 1u < sizeof(l->Buf)) l->Buf[l->Len++] = tmp[--n];
    l->Buf[l->Len] = '\0';
}

static void vl_hex32(VALOG *l, dm_u32 v) {
    static const char kHex[] = "0123456789abcdef";
    vl_str(l, "0x");
    for (int sh = 28; sh >= 0; sh -= 4) {
        if (l->Len + 1u < sizeof(l->Buf)) l->Buf[l->Len++] = kHex[(v >> sh) & 0xFu];
    }
    l->Buf[l->Len] = '\0';
}

static void va_log(DADA_VOICE_AUDIO_LOG_FN fn, const char *s) {
    if (fn && s) fn(s);
}

static dm_u8 *read_file_alloc(const WCHAR *path, dm_u32 max_bytes, dm_u32 *len_out) {
    *len_out = 0u;
    HANDLE h = CreateFileW(path, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE,
                           NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h == INVALID_HANDLE_VALUE) return NULL;

    WIN32_FILE_ATTRIBUTE_DATA info;
    memset(&info, 0, sizeof(info));
    if (!GetFileAttributesExW(path, GetFileExInfoStandard, &info) ||
        info.nFileSizeHigh != 0u || info.nFileSizeLow == 0u || info.nFileSizeLow > max_bytes) {
        CloseHandle(h);
        return NULL;
    }

    dm_u32 sz = info.nFileSizeLow;
    dm_u8 *buf = (dm_u8 *)VirtualAlloc(NULL, sz, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    if (!buf) {
        CloseHandle(h);
        return NULL;
    }

    dm_u32 total = 0u;
    while (total < sz) {
        DWORD got = 0u;
        if (!ReadFile(h, buf + total, sz - total, &got, NULL) || got == 0u) {
            VirtualFree(buf, 0, MEM_RELEASE);
            CloseHandle(h);
            return NULL;
        }
        total += got;
    }
    CloseHandle(h);
    *len_out = total;
    return buf;
}

static dm_u32 load_and_pack_voice_graph(
    dm_u32 vsid,
    dm_u32 flags,
    dm_u32 route,
    dm_u32 mic_muted,
    dm_u32 rx_muted,
    dm_u8 **packed_out,
    DADA_VOICE_AUDIO_LOG_FN log_fn
) {
    *packed_out = NULL;
    dm_u8 *rx_spf = NULL, *rx_conn = NULL, *rx_cal = NULL, *rx_per = NULL;
    dm_u8 *tx_spf = NULL, *tx_conn = NULL, *tx_cal = NULL, *tx_per = NULL;
    dm_u32 rx_spf_n = 0, rx_conn_n = 0, rx_cal_n = 0, rx_per_n = 0;
    dm_u32 tx_spf_n = 0, tx_conn_n = 0, tx_cal_n = 0, tx_per_n = 0;
    dm_u32 packed_len = 0u;

    rx_spf  = read_file_alloc(DADA_VOICE_GRAPH_ROOT_W L"\\voice-rx\\spf.bin", 16384u, &rx_spf_n);
    rx_conn = read_file_alloc(DADA_VOICE_GRAPH_ROOT_W L"\\voice-rx\\connections.bin", 8192u, &rx_conn_n);
    rx_cal  = read_file_alloc(DADA_VOICE_GRAPH_ROOT_W L"\\voice-rx\\calibration.bin", 16384u, &rx_cal_n);
    rx_per  = read_file_alloc(DADA_VOICE_GRAPH_ROOT_W L"\\voice-rx\\persist-calibration.bin", 114688u, &rx_per_n);
    tx_spf  = read_file_alloc(DADA_VOICE_GRAPH_ROOT_W L"\\voice-tx\\spf.bin", 16384u, &tx_spf_n);
    tx_conn = read_file_alloc(DADA_VOICE_GRAPH_ROOT_W L"\\voice-tx\\connections.bin", 8192u, &tx_conn_n);
    tx_cal  = read_file_alloc(DADA_VOICE_GRAPH_ROOT_W L"\\voice-tx\\calibration.bin", 16384u, &tx_cal_n);
    tx_per  = read_file_alloc(DADA_VOICE_GRAPH_ROOT_W L"\\voice-tx\\persist-calibration.bin", 114688u, &tx_per_n);

    if (!rx_spf || !rx_conn || !rx_cal || !rx_per || !tx_spf || !tx_conn || !tx_cal || !tx_per) {
        va_log(log_fn, "VOICE_AUDIO missing voice-graph asset under C:\\ProgramData\\Dada\\Modem\\ro\\voice-graph");
        goto done;
    }

    DADA_VOICE_GRAPH_FILES files;
    memset(&files, 0, sizeof(files));
    files.RxSpf = rx_spf;   files.RxSpfLen = rx_spf_n;
    files.RxConn = rx_conn; files.RxConnLen = rx_conn_n;
    files.RxCal = rx_cal;   files.RxCalLen = rx_cal_n;
    files.RxPersist = rx_per; files.RxPersistLen = rx_per_n;
    files.TxSpf = tx_spf;   files.TxSpfLen = tx_spf_n;
    files.TxConn = tx_conn; files.TxConnLen = tx_conn_n;
    files.TxCal = tx_cal;   files.TxCalLen = tx_cal_n;
    files.TxPersist = tx_per; files.TxPersistLen = tx_per_n;

    dm_u8 *buf = (dm_u8 *)VirtualAlloc(NULL, DADA_VOICE_PACK_CAP, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    if (!buf) goto done;

    packed_len = DadaVoiceAudioPackStartReq(
        &files, vsid, flags, route, mic_muted, rx_muted,
        DADA_VOICE_DEFAULT_VOLUME_INDEX, buf, DADA_VOICE_PACK_CAP
    );
    if (packed_len == 0u) {
        VirtualFree(buf, 0, MEM_RELEASE);
        va_log(log_fn, "VOICE_AUDIO pack_start_req failed (invalid graph assets)");
    } else {
        *packed_out = buf;
    }

done:
    if (rx_spf)  VirtualFree(rx_spf, 0, MEM_RELEASE);
    if (rx_conn) VirtualFree(rx_conn, 0, MEM_RELEASE);
    if (rx_cal)  VirtualFree(rx_cal, 0, MEM_RELEASE);
    if (rx_per)  VirtualFree(rx_per, 0, MEM_RELEASE);
    if (tx_spf)  VirtualFree(tx_spf, 0, MEM_RELEASE);
    if (tx_conn) VirtualFree(tx_conn, 0, MEM_RELEASE);
    if (tx_cal)  VirtualFree(tx_cal, 0, MEM_RELEASE);
    if (tx_per)  VirtualFree(tx_per, 0, MEM_RELEASE);
    return packed_len;
}

static void enable_load_driver_privilege(void) {
    /* LocalSystem services hold SeLoadDriverPrivilege (LUID {10, 0}) disabled by default;
     * enable it so SeSinglePrivilegeCheck on \\.\DadaAudioDiag succeeds. */
    HANDLE tok = NULL;
    if (!OpenProcessToken(GetCurrentProcess(), TOKEN_ADJUST_PRIVILEGES | TOKEN_QUERY, &tok)) {
        return;
    }
    TOKEN_PRIVILEGES tp;
    memset(&tp, 0, sizeof(tp));
    tp.PrivilegeCount = 1u;
    tp.Privileges[0].Luid.LowPart = 10u; /* SE_LOAD_DRIVER_PRIVILEGE */
    tp.Privileges[0].Luid.HighPart = 0;
    tp.Privileges[0].Attributes = SE_PRIVILEGE_ENABLED;
    (void)AdjustTokenPrivileges(tok, FALSE, &tp, 0u, NULL, NULL);
    CloseHandle(tok);
}

static int send_audio_ioctl(DWORD code, const void *in_buf, DWORD in_len, DADA_AUDIO_VOICE_REPLY *rep) {
    memset(rep, 0, sizeof(*rep));
    enable_load_driver_privilege();
    HANDLE h = CreateFileW(DADA_AUDIO_DIAG_PATH_W, GENERIC_READ | GENERIC_WRITE,
                           FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (h == INVALID_HANDLE_VALUE) {
        DWORD err = GetLastError();
        rep->Status = (err == ERROR_ACCESS_DENIED) ? (da_i32)0xC0000022u : (da_i32)0xC000000Eu;
        rep->FailStep = err;
        return 0;
    }
    DWORD got = 0u;
    BOOL ok = DeviceIoControl(h, code, (LPVOID)in_buf, in_len, rep, sizeof(*rep), &got, NULL);
    if (!ok) {
        rep->FailStep = GetLastError();
    }
    CloseHandle(h);
    return (ok && got >= sizeof(*rep)) ? 1 : 0;
}

static void log_voice_reply(DADA_VOICE_AUDIO_LOG_FN log_fn, const char *tag, int io_ok, const DADA_AUDIO_VOICE_REPLY *rep) {
    VALOG lb = { { 0 }, 0 };
    vl_str(&lb, tag);
    vl_str(&lb, " ioOk="); vl_u32(&lb, (dm_u32)io_ok);
    vl_str(&lb, " st="); vl_hex32(&lb, (dm_u32)rep->Status);
    vl_str(&lb, " active="); vl_u32(&lb, rep->VoiceActive);
    vl_str(&lb, " failStep="); vl_hex32(&lb, rep->FailStep);
    vl_str(&lb, " lastOp="); vl_hex32(&lb, rep->LastGprOpcode);
    vl_str(&lb, " lastSt="); vl_hex32(&lb, rep->LastGprStatus);
    vl_str(&lb, " route="); vl_u32(&lb, rep->Route);
    vl_str(&lb, " micMute="); vl_u32(&lb, rep->MicMuted);
    vl_str(&lb, " persist="); vl_u32(&lb, rep->PersistRegistered);
    vl_str(&lb, " spf="); vl_u32(&lb, rep->SpfState);
    va_log(log_fn, lb.Buf);
}

static int wstr_contains_ascii(const WCHAR *hay, const char *needle) {
    if (!hay || !needle || !needle[0]) return 0;
    for (size_t i = 0; hay[i] != 0; i++) {
        size_t j = 0;
        while (needle[j] != '\0' && hay[i + j] != 0) {
            WCHAR a = hay[i + j];
            WCHAR b = (WCHAR)(unsigned char)needle[j];
            if (a >= L'A' && a <= L'Z') a = (WCHAR)(a + 32);
            if (b >= L'A' && b <= L'Z') b = (WCHAR)(b + 32);
            if (a != b) break;
            j++;
        }
        if (needle[j] == '\0') return 1;
    }
    return 0;
}

static void wstr_to_ascii_safe(const WCHAR *src, char *dst, dm_u32 cap) {
    if (!dst || cap == 0u) return;
    dm_u32 n = 0u;
    for (size_t i = 0; src && src[i] != 0 && n + 1u < cap; i++) {
        WCHAR c = src[i];
        dst[n++] = (c >= 0x20u && c < 0x7Fu) ? (char)c : '?';
    }
    dst[n] = '\0';
}

/* Detect whether Windows' current default render device is an external endpoint
 * (e.g. Bluetooth A2DP/HFP headphones or USB-C headset) rather than built-in AudioReach speakers. */
static int detect_default_external_waveout(UINT *dev_id_out, char *name_out, dm_u32 name_cap) {
    if (dev_id_out) *dev_id_out = WAVE_MAPPER;
    if (name_out && name_cap > 0u) name_out[0] = '\0';

    UINT cnt = waveOutGetNumDevs();
    if (cnt == 0u) return 0;

    DWORD pref_id = 0xFFFFFFFFu;
    DWORD pref_flags = 0u;
    MMRESULT mr = waveOutMessage(
        (HWAVEOUT)(UINT_PTR)WAVE_MAPPER, DADA_DRVM_MAPPER_PREFERRED_GET,
        (DWORD_PTR)&pref_id, (DWORD_PTR)&pref_flags
    );
    UINT id = (mr == MMSYSERR_NOERROR && pref_id < cnt) ? (UINT)pref_id : 0u;

    WAVEOUTCAPSW caps;
    memset(&caps, 0, sizeof(caps));
    if (waveOutGetDevCapsW(id, &caps, sizeof(caps)) != MMSYSERR_NOERROR) {
        return 0;
    }
    if (name_out && name_cap > 0u) {
        wstr_to_ascii_safe(caps.szPname, name_out, name_cap);
    }
    if (wstr_contains_ascii(caps.szPname, "AudioReach")) {
        return 0;
    }
    if (dev_id_out) *dev_id_out = id;
    return 1;
}

static DWORD WINAPI voice_host_rx_bridge_thread(LPVOID param) {
    DADA_VOICE_AUDIO *va = (DADA_VOICE_AUDIO *)param;
    enable_load_driver_privilege();

    HANDLE hdiag = CreateFileW(DADA_AUDIO_DIAG_PATH_W, GENERIC_READ | GENERIC_WRITE,
                               FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
    if (hdiag == INVALID_HANDLE_VALUE) {
        VALOG lb = { { 0 }, 0 };
        vl_str(&lb, "VOICE_HOST_RX open diag failed err="); vl_u32(&lb, GetLastError());
        va_log(va->LogFn, lb.Buf);
        return 1u;
    }

    HANDLE wo_evt = CreateEventW(NULL, FALSE, FALSE, NULL);
    if (!wo_evt) {
        CloseHandle(hdiag);
        return 1u;
    }

    WAVEFORMATEX wfx;
    memset(&wfx, 0, sizeof(wfx));
    wfx.wFormatTag = WAVE_FORMAT_PCM;
    wfx.nChannels = 2u;
    wfx.nSamplesPerSec = 48000u;
    wfx.wBitsPerSample = 16u;
    wfx.nBlockAlign = 4u;
    wfx.nAvgBytesPerSec = 48000u * 4u;

    HWAVEOUT hwo = NULL;
    MMRESULT mr = waveOutOpen(&hwo, va->BridgeDevId, &wfx, (DWORD_PTR)wo_evt, 0u, CALLBACK_EVENT);
    if (mr != MMSYSERR_NOERROR) {
        mr = waveOutOpen(&hwo, WAVE_MAPPER, &wfx, (DWORD_PTR)wo_evt, 0u, CALLBACK_EVENT);
    }
    if (mr != MMSYSERR_NOERROR || !hwo) {
        VALOG lb = { { 0 }, 0 };
        vl_str(&lb, "VOICE_HOST_RX waveOutOpen failed mr="); vl_u32(&lb, (dm_u32)mr);
        vl_str(&lb, " devId="); vl_u32(&lb, (dm_u32)va->BridgeDevId);
        va_log(va->LogFn, lb.Buf);
        CloseHandle(wo_evt);
        CloseHandle(hdiag);
        return 1u;
    }

    dm_u8 *pool = (dm_u8 *)VirtualAlloc(NULL, DADA_HOST_RX_SLOTS * DADA_HOST_RX_BUF_BYTES,
                                        MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
    if (!pool) {
        waveOutClose(hwo);
        CloseHandle(wo_evt);
        CloseHandle(hdiag);
        return 1u;
    }

    WAVEHDR hdrs[DADA_HOST_RX_SLOTS];
    memset(hdrs, 0, sizeof(hdrs));
    for (dm_u32 i = 0; i < DADA_HOST_RX_SLOTS; i++) {
        hdrs[i].lpData = (LPSTR)(pool + i * DADA_HOST_RX_BUF_BYTES);
        hdrs[i].dwBufferLength = DADA_HOST_RX_BUF_BYTES;
        (void)waveOutPrepareHeader(hwo, &hdrs[i], sizeof(WAVEHDR));
    }

    dm_u32 frames_sent = 0u;
    dm_u32 next_slot = 0u;
    while (WaitForSingleObject(va->BridgeStopEvent, 0u) != WAIT_OBJECT_0 &&
           WaitForSingleObject(va->StopEvent, 0u) != WAIT_OBJECT_0) {
        dm_u32 slot = DADA_HOST_RX_SLOTS;
        for (dm_u32 k = 0; k < DADA_HOST_RX_SLOTS; k++) {
            dm_u32 idx = (next_slot + k) % DADA_HOST_RX_SLOTS;
            if ((hdrs[idx].dwFlags & WHDR_INQUEUE) == 0u) {
                slot = idx;
                next_slot = (idx + 1u) % DADA_HOST_RX_SLOTS;
                break;
            }
        }
        if (slot == DADA_HOST_RX_SLOTS) {
            HANDLE waits[2] = { va->BridgeStopEvent, wo_evt };
            WaitForMultipleObjects(2u, waits, FALSE, 25u);
            continue;
        }

        DADA_AUDIO_VOICE_RX_READ_REQ rreq;
        rreq.TimeoutMs = 25u;
        rreq.Reserved = 0u;
        DWORD got = 0u;
        BOOL ok = DeviceIoControl(
            hdiag, DADA_AUDIO_VOICE_RX_READ_IOCTL,
            &rreq, sizeof(rreq),
            pool + slot * DADA_HOST_RX_BUF_BYTES, DADA_HOST_RX_BUF_BYTES,
            &got, NULL
        );
        if (!ok) {
            DWORD err = GetLastError();
            if (err == ERROR_HANDLE_EOF || err == ERROR_DEVICE_NOT_CONNECTED) {
                break;
            }
            Sleep(5u);
            continue;
        }
        if (got < 4u) continue;
        if (InterlockedCompareExchange(&va->BridgeMuted, 0, 0) != 0) {
            continue;
        }
        hdrs[slot].dwBufferLength = got & ~3u;
        if (waveOutWrite(hwo, &hdrs[slot], sizeof(WAVEHDR)) == MMSYSERR_NOERROR) {
            frames_sent++;
        }
    }

    (void)waveOutReset(hwo);
    for (dm_u32 i = 0; i < DADA_HOST_RX_SLOTS; i++) {
        (void)waveOutUnprepareHeader(hwo, &hdrs[i], sizeof(WAVEHDR));
    }
    (void)waveOutClose(hwo);
    VirtualFree(pool, 0, MEM_RELEASE);
    CloseHandle(wo_evt);
    CloseHandle(hdiag);

    VALOG lb = { { 0 }, 0 };
    vl_str(&lb, "VOICE_HOST_RX bridge stopped frames="); vl_u32(&lb, frames_sent);
    va_log(va->LogFn, lb.Buf);
    return 0u;
}

static void stop_host_rx_bridge(DADA_VOICE_AUDIO *va) {
    if (va->BridgeStopEvent) SetEvent(va->BridgeStopEvent);
    if (va->BridgeThread) {
        WaitForSingleObject(va->BridgeThread, 3000u);
        CloseHandle(va->BridgeThread);
        va->BridgeThread = NULL;
    }
    if (va->BridgeStopEvent) {
        CloseHandle(va->BridgeStopEvent);
        va->BridgeStopEvent = NULL;
    }
    va->HostRxSession = 0;
    InterlockedExchange(&va->BridgeMuted, 0);
}

static void start_host_rx_bridge(DADA_VOICE_AUDIO *va, UINT dev_id, const char *dev_name) {
    stop_host_rx_bridge(va);
    va->BridgeDevId = dev_id;
    va->HostRxSession = 1;
    InterlockedExchange(&va->BridgeMuted, 0);
    va->BridgeStopEvent = CreateEventW(NULL, TRUE, FALSE, NULL);
    if (!va->BridgeStopEvent) return;
    va->BridgeThread = CreateThread(NULL, 0, voice_host_rx_bridge_thread, va, 0, NULL);
    if (va->BridgeThread) {
        VALOG lb = { { 0 }, 0 };
        vl_str(&lb, "VOICE_HOST_RX bridge started devId="); vl_u32(&lb, (dm_u32)dev_id);
        vl_str(&lb, " name="); vl_str(&lb, dev_name ? dev_name : "");
        va_log(va->LogFn, lb.Buf);
    }
}

static DWORD WINAPI voice_audio_thread_fn(LPVOID param) {
    DADA_VOICE_AUDIO *va = (DADA_VOICE_AUDIO *)param;
    HANDLE waits[2] = { va->StopEvent, va->WakeEvent };

    va_log(va->LogFn, "VOICE_AUDIO worker thread started");
    {
        DADA_AUDIO_VOICE_REPLY ready_rep;
        int ready_ok = send_audio_ioctl(DADA_AUDIO_VOICE_STATUS_IOCTL, NULL, 0u, &ready_rep);
        log_voice_reply(va->LogFn, "VOICE_AUDIO_READY", ready_ok, &ready_rep);
    }
    while (WaitForMultipleObjects(2u, waits, FALSE, INFINITE) == WAIT_OBJECT_0 + 1u) {
        DADA_VOICE_ALL_CALLS calls;
        dm_u32 slot = 0u, route = 0u, mic_muted = 0u;
        EnterCriticalSection(&va->Lock);
        calls = va->PendingCalls;
        slot = va->PendingSlot;
        route = va->DesiredRoute;
        mic_muted = va->DesiredMicMuted;
        LeaveCriticalSection(&va->Lock);

        dm_u32 vsid = DADA_VOICE_VSID_SIM1;
        dm_u8 target_cid = 0u;
        DADA_VOICE_AUDIO_ACTION act = DadaVoiceAudioSelectAction(
            &calls, slot, va->Active, va->ActiveCallId, &vsid, &target_cid
        );

        if (target_cid == 0u) {
            va->FailedCallId = 0u;
        }

        if (act == DADA_VOICE_AUDIO_ACT_STOP) {
            stop_host_rx_bridge(va);
            DADA_AUDIO_VOICE_REPLY rep;
            int ok = send_audio_ioctl(DADA_AUDIO_VOICE_STOP_IOCTL, NULL, 0u, &rep);
            log_voice_reply(va->LogFn, "VOICE_AUDIO_STOP", ok, &rep);
            va->Active = 0;
            va->ActiveCallId = 0u;
            EnterCriticalSection(&va->Lock);
            if (va->DesiredRoute == DADA_VOICE_ROUTE_HOST_PCM) {
                va->DesiredRoute = DADA_VOICE_ROUTE_EARPIECE;
            }
            LeaveCriticalSection(&va->Lock);
            continue;
        }

        if (act == DADA_VOICE_AUDIO_ACT_START && target_cid != va->FailedCallId) {
            UINT ext_id = WAVE_MAPPER;
            char ext_name[64] = { 0 };
            int has_ext = detect_default_external_waveout(&ext_id, ext_name, sizeof(ext_name));
            dm_u32 start_flags = 0u;
            dm_u32 start_route = route;
            if (has_ext && route != DADA_VOICE_ROUTE_SPEAKER) {
                start_flags = DADA_VOICE_FLAG_HOST_RX;
                start_route = DADA_VOICE_ROUTE_HOST_PCM;
            } else if (route == DADA_VOICE_ROUTE_HOST_PCM && !has_ext) {
                start_route = DADA_VOICE_ROUTE_EARPIECE;
            }

            dm_u8 *packed = NULL;
            dm_u32 packed_len = load_and_pack_voice_graph(
                vsid, start_flags, start_route, mic_muted, 0u, &packed, va->LogFn
            );
            if (packed && packed_len > 0u) {
                DADA_AUDIO_VOICE_REPLY rep;
                int ok = send_audio_ioctl(DADA_AUDIO_VOICE_START_IOCTL, packed, packed_len, &rep);
                VirtualFree(packed, 0, MEM_RELEASE);
                log_voice_reply(va->LogFn, "VOICE_AUDIO_START", ok, &rep);
                if (ok && rep.Status == 0 && rep.VoiceActive) {
                    va->Active = 1;
                    va->ActiveCallId = target_cid;
                    va->AppliedRoute = rep.Route;
                    va->AppliedMicMuted = rep.MicMuted;
                    EnterCriticalSection(&va->Lock);
                    va->DesiredRoute = rep.Route;
                    LeaveCriticalSection(&va->Lock);
                    if (start_flags & DADA_VOICE_FLAG_HOST_RX) {
                        start_host_rx_bridge(va, ext_id, ext_name);
                    }
                } else {
                    va->Active = 0;
                    va->ActiveCallId = 0u;
                    va->FailedCallId = target_cid;
                }
            } else {
                va->FailedCallId = target_cid;
            }
            continue;
        }

        if (va->Active && (route != va->AppliedRoute || mic_muted != va->AppliedMicMuted)) {
            if (va->HostRxSession) {
                InterlockedExchange(&va->BridgeMuted, (route == DADA_VOICE_ROUTE_HOST_PCM) ? 0L : 1L);
            }
            DADA_AUDIO_VOICE_CONTROL_REQ ctrl;
            memset(&ctrl, 0, sizeof(ctrl));
            ctrl.Size = sizeof(ctrl);
            ctrl.Version = DADA_AUDIO_VOICE_ABI_VERSION;
            ctrl.Route = route;
            ctrl.MicMuted = mic_muted;
            ctrl.RxMuted = 0u;
            DADA_AUDIO_VOICE_REPLY rep;
            int ok = send_audio_ioctl(DADA_AUDIO_VOICE_CONTROL_IOCTL, &ctrl, sizeof(ctrl), &rep);
            log_voice_reply(va->LogFn, "VOICE_AUDIO_CTRL", ok, &rep);
            if (ok && rep.Status == 0) {
                va->AppliedRoute = rep.Route;
                va->AppliedMicMuted = rep.MicMuted;
            }
        }
    }

    if (va->Active) {
        stop_host_rx_bridge(va);
        DADA_AUDIO_VOICE_REPLY rep;
        int ok = send_audio_ioctl(DADA_AUDIO_VOICE_STOP_IOCTL, NULL, 0u, &rep);
        log_voice_reply(va->LogFn, "VOICE_AUDIO_STOP_EXIT", ok, &rep);
        va->Active = 0;
        va->ActiveCallId = 0u;
    }
    va_log(va->LogFn, "VOICE_AUDIO worker thread exiting");
    return 0;
}

int DadaVoiceAudioStart(DADA_VOICE_AUDIO *va, HANDLE stop_event, DADA_VOICE_AUDIO_LOG_FN log_fn) {
    if (!va) return 0;
    memset(va, 0, sizeof(*va));
    va->StopEvent = stop_event;
    va->LogFn = log_fn;
    va->DesiredRoute = DADA_VOICE_ROUTE_EARPIECE;
    va->WakeEvent = CreateEventW(NULL, FALSE, FALSE, NULL);
    if (!va->WakeEvent) return 0;
    InitializeCriticalSection(&va->Lock);
    va->Started = 1;
    va->Thread = CreateThread(NULL, 0, voice_audio_thread_fn, va, 0, NULL);
    return va->Thread != NULL ? 1 : 0;
}

void DadaVoiceAudioSyncCalls(DADA_VOICE_AUDIO *va, const DADA_VOICE_ALL_CALLS *calls, dm_u32 active_slot) {
    if (!va || !va->Started || !calls) return;
    EnterCriticalSection(&va->Lock);
    va->PendingCalls = *calls;
    va->PendingSlot = active_slot;
    LeaveCriticalSection(&va->Lock);
    SetEvent(va->WakeEvent);
}

void DadaVoiceAudioSetControl(DADA_VOICE_AUDIO *va, const char *route, dm_u8 mic_muted) {
    if (!va || !va->Started) return;
    dm_u32 r = DADA_VOICE_ROUTE_EARPIECE;
    if (route && strcmp(route, "speaker") == 0) {
        r = DADA_VOICE_ROUTE_SPEAKER;
    } else if (route && (strcmp(route, "bluetooth") == 0 || strcmp(route, "host") == 0)) {
        r = DADA_VOICE_ROUTE_HOST_PCM;
    } else if (va->HostRxSession) {
        /* When a Bluetooth/USB Host-RX call is active, turning off Speaker returns to the headset. */
        r = DADA_VOICE_ROUTE_HOST_PCM;
    }
    EnterCriticalSection(&va->Lock);
    va->DesiredRoute = r;
    va->DesiredMicMuted = mic_muted ? 1u : 0u;
    LeaveCriticalSection(&va->Lock);
    SetEvent(va->WakeEvent);
}

void DadaVoiceAudioStop(DADA_VOICE_AUDIO *va) {
    if (!va || !va->Started) return;
    va->Started = 0;
    if (va->BridgeStopEvent) SetEvent(va->BridgeStopEvent);
    if (va->WakeEvent) SetEvent(va->WakeEvent);
    if (va->Thread) {
        WaitForSingleObject(va->Thread, 5000u);
        CloseHandle(va->Thread);
        va->Thread = NULL;
    }
    stop_host_rx_bridge(va);
    if (va->WakeEvent) {
        CloseHandle(va->WakeEvent);
        va->WakeEvent = NULL;
    }
    DeleteCriticalSection(&va->Lock);
}

int DadaVoiceAudioRunProbe(int with_backends, int with_host_rx, DADA_VOICE_AUDIO_LOG_FN log_fn) {
    UINT ext_id = WAVE_MAPPER;
    char ext_name[64] = { 0 };
    int has_ext = detect_default_external_waveout(&ext_id, ext_name, sizeof(ext_name));
    {
        VALOG lb = { { 0 }, 0 };
        vl_str(&lb, "VOICE_PROBE_WAVEOUT ext="); vl_u32(&lb, (dm_u32)has_ext);
        vl_str(&lb, " devId="); vl_u32(&lb, (dm_u32)ext_id);
        vl_str(&lb, " name="); vl_str(&lb, ext_name);
        va_log(log_fn, lb.Buf);
    }

    dm_u8 *packed = NULL;
    dm_u32 flags = DADA_VOICE_FLAG_PROBE_ONLY
                 | (with_backends ? DADA_VOICE_FLAG_PROBE_WITH_BE : 0u)
                 | (with_host_rx ? DADA_VOICE_FLAG_HOST_RX : 0u);
    dm_u32 route = with_host_rx ? DADA_VOICE_ROUTE_HOST_PCM : DADA_VOICE_ROUTE_EARPIECE;
    dm_u32 packed_len = load_and_pack_voice_graph(
        DADA_VOICE_VSID_SIM1, flags, route, 0u, 0u, &packed, log_fn
    );
    if (!packed || packed_len == 0u) {
        return 0;
    }
    DADA_AUDIO_VOICE_REPLY rep;
    int ok = send_audio_ioctl(DADA_AUDIO_VOICE_START_IOCTL, packed, packed_len, &rep);
    VirtualFree(packed, 0, MEM_RELEASE);
    log_voice_reply(log_fn, with_host_rx ? "VOICE_PROBE_HOSTRX" : "VOICE_PROBE", ok, &rep);
    return (ok && rep.Status == 0) ? 1 : 0;
}

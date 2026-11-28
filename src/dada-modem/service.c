/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Freestanding Win32 service + console daemon for Xiaomi 15 (dada) MPSS modem.
 *
 * Responsibilities:
 *  - Isolates all EFS writes into Copy-on-Write files under %ProgramData%\Dada\Modem\rw\efs
 *    seeded from read-only snapshots under %ProgramData%\Dada\Modem\ro\efs (NEVER touches UFS LUNs).
 *  - Loads PD-Mapper *.jsn definitions from %ProgramData%\Dada\Modem\ro\pd.
 *  - Triggers PASSIVE_LEVEL MPSS PAS boot via \\.\DadaModem (unless --no-boot).
 *  - Publishes RMTFS (14), PD-Mapper (66), and TQFTP (4096) on QRTR and services MPSS requests.
 */
#include <windows.h>
#include <winioctl.h>
#include <string.h>
#include "abi.h"
#include "proto.h"

static HANDLE gStopEvent = NULL;
static HANDLE gDev = INVALID_HANDLE_VALUE;
static SERVICE_STATUS_HANDLE gSvcStatusHandle = NULL;
static SERVICE_STATUS gSvcStatus = { SERVICE_WIN32_OWN_PROCESS, 0, 0, 0, 0, 0, 0 };

typedef struct {
    WCHAR RoRoot[MAX_PATH];
    WCHAR RwRoot[MAX_PATH];
    HANDLE Dev;
} MODEM_SVC_CTX;

static size_t w_len(const WCHAR *s) {
    size_t n = 0;
    while (s[n]) n++;
    return n;
}

static int join_path_ascii(const WCHAR *root, const char *rel, WCHAR *out, size_t cap) {
    size_t rlen = w_len(root);
    if (rlen + 2 >= cap) return 0;
    for (size_t i = 0; i < rlen; i++) out[i] = root[i];
    size_t pos = rlen;
    if (rel && rel[0]) {
        if (pos > 0 && out[pos - 1] != L'\\') out[pos++] = L'\\';
        for (size_t i = 0; rel[i]; i++) {
            if (pos + 1 >= cap) return 0;
            out[pos++] = (rel[i] == '/') ? L'\\' : (WCHAR)(unsigned char)rel[i];
        }
    }
    out[pos] = 0;
    return 1;
}

static void ensure_dirs_for_file(const WCHAR *full) {
    WCHAR tmp[MAX_PATH];
    size_t n = w_len(full);
    if (n >= MAX_PATH) return;
    for (size_t i = 0; i <= n; i++) tmp[i] = full[i];
    for (size_t i = 3; i < n; i++) {
        if (tmp[i] == L'\\') {
            tmp[i] = 0;
            CreateDirectoryW(tmp, NULL);
            tmp[i] = L'\\';
        }
    }
}

static void log_line(const char *msg) {
    HANDLE h = CreateFileW(L"C:\\ProgramData\\Dada\\Modem\\service-log.txt",
                           FILE_APPEND_DATA, FILE_SHARE_READ | FILE_SHARE_WRITE,
                           NULL, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h != INVALID_HANDLE_VALUE) {
        DWORD wr = 0;
        WriteFile(h, msg, (DWORD)strlen(msg), &wr, NULL);
        WriteFile(h, "\r\n", 2, &wr, NULL);
        CloseHandle(h);
    }
}

static void seed_cow_efs(MODEM_SVC_CTX *ctx) {
    static const char *const kParts[] = { "modemst1", "modemst2", "fsg", "fsc" };
    for (size_t i = 0; i < 4; i++) {
        char rel[32];
        memcpy(rel, "efs\\", 4);
        size_t nl = strlen(kParts[i]);
        memcpy(rel + 4, kParts[i], nl + 1);

        WCHAR ro_p[MAX_PATH], rw_p[MAX_PATH];
        if (!join_path_ascii(ctx->RoRoot, rel, ro_p, MAX_PATH) ||
            !join_path_ascii(ctx->RwRoot, rel, rw_p, MAX_PATH)) {
            continue;
        }
        ensure_dirs_for_file(rw_p);
        if (GetFileAttributesW(rw_p) == INVALID_FILE_ATTRIBUTES &&
            GetFileAttributesW(ro_p) != INVALID_FILE_ATTRIBUTES) {
            CopyFileW(ro_p, rw_p, TRUE);
        }
    }
}

static int svc_efs_path(MODEM_SVC_CTX *ctx, const char *part_name, WCHAR *out, size_t cap) {
    char rel[32];
    memcpy(rel, "efs\\", 4);
    size_t nl = strlen(part_name);
    if (nl + 5 >= sizeof(rel)) return 0;
    memcpy(rel + 4, part_name, nl + 1);
    return join_path_ascii(ctx->RwRoot, rel, out, cap);
}

static int rmtfs_read_part(void *cookie, const char *part_name, dm_u64 off, dm_u8 *dst, dm_u32 len) {
    MODEM_SVC_CTX *ctx = (MODEM_SVC_CTX *)cookie;
    WCHAR path[MAX_PATH];
    if (!svc_efs_path(ctx, part_name, path, MAX_PATH)) return 0;
    HANDLE h = CreateFileW(path, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE,
                           NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h == INVALID_HANDLE_VALUE) {
        memset(dst, 0, len);
        return 1;
    }
    LARGE_INTEGER li;
    li.QuadPart = (LONGLONG)off;
    DWORD got = 0;
    int ok = SetFilePointerEx(h, li, NULL, FILE_BEGIN) && ReadFile(h, dst, len, &got, NULL);
    CloseHandle(h);
    if (!ok) return 0;
    if (got < len) memset(dst + got, 0, len - got);
    return 1;
}

static int rmtfs_write_part(void *cookie, const char *part_name, dm_u64 off, const dm_u8 *src, dm_u32 len) {
    MODEM_SVC_CTX *ctx = (MODEM_SVC_CTX *)cookie;
    WCHAR path[MAX_PATH];
    if (!svc_efs_path(ctx, part_name, path, MAX_PATH)) return 0;
    ensure_dirs_for_file(path);
    HANDLE h = CreateFileW(path, GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE,
                           NULL, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h == INVALID_HANDLE_VALUE) return 0;
    LARGE_INTEGER li;
    li.QuadPart = (LONGLONG)off;
    DWORD wr = 0;
    int ok = SetFilePointerEx(h, li, NULL, FILE_BEGIN) && WriteFile(h, src, len, &wr, NULL) && wr == len;
    CloseHandle(h);
    return ok;
}

static int rmtfs_sync_part(void *cookie, const char *part_name) {
    MODEM_SVC_CTX *ctx = (MODEM_SVC_CTX *)cookie;
    WCHAR path[MAX_PATH];
    if (!svc_efs_path(ctx, part_name, path, MAX_PATH)) return 0;
    HANDLE h = CreateFileW(path, GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE,
                           NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h != INVALID_HANDLE_VALUE) {
        FlushFileBuffers(h);
        CloseHandle(h);
    }
    return 1;
}

static int rmtfs_read_shmem(void *cookie, dm_u32 shmem_off, dm_u8 *dst, dm_u32 len) {
    MODEM_SVC_CTX *ctx = (MODEM_SVC_CTX *)cookie;
    DADA_MODEM_RMTFS_READ_REQ req = { shmem_off, len };
    DWORD ret = 0;
    return DeviceIoControl(ctx->Dev, DADA_MODEM_RMTFS_READ_IOCTL, &req, sizeof(req), dst, len, &ret, NULL) && ret == len;
}

static int rmtfs_write_shmem(void *cookie, dm_u32 shmem_off, const dm_u8 *src, dm_u32 len) {
    MODEM_SVC_CTX *ctx = (MODEM_SVC_CTX *)cookie;
    static dm_u8 io_buf[8 + 4096];
    if (len > 4096u) return 0;
    DADA_MODEM_RMTFS_WRITE_REQ *req = (DADA_MODEM_RMTFS_WRITE_REQ *)io_buf;
    req->Offset = shmem_off;
    req->Length = len;
    memcpy(req->Data, src, len);
    DWORD ret = 0;
    return DeviceIoControl(ctx->Dev, DADA_MODEM_RMTFS_WRITE_IOCTL, io_buf, 8u + len, NULL, 0, &ret, NULL) != 0;
}

static int tqftp_build_win_path_root(const WCHAR *root, const DADA_TQFTP_PATH *tp, WCHAR *out, size_t cap) {
    char rel[160];
    memcpy(rel, "rfs\\", 4);
    size_t rl = strlen(tp->RelPath);
    if (rl + 5 >= sizeof(rel)) return 0;
    memcpy(rel + 4, tp->RelPath, rl + 1);
    return join_path_ascii(root, rel, out, cap);
}

static int tqftp_build_win_path(MODEM_SVC_CTX *ctx, const DADA_TQFTP_PATH *tp, WCHAR *out, size_t cap) {
    const WCHAR *root = (tp->Domain == DADA_TQFTP_DOMAIN_RW) ? ctx->RwRoot : ctx->RoRoot;
    return tqftp_build_win_path_root(root, tp, out, cap);
}

static int tqftp_stat(void *cookie, const DADA_TQFTP_PATH *tp, dm_u32 *size_out) {
    MODEM_SVC_CTX *ctx = (MODEM_SVC_CTX *)cookie;
    WCHAR path[MAX_PATH];
    WIN32_FILE_ATTRIBUTE_DATA fad;
    if (tqftp_build_win_path(ctx, tp, path, MAX_PATH) &&
        GetFileAttributesExW(path, GetFileExInfoStandard, &fad) &&
        !(fad.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) {
        *size_out = fad.nFileSizeLow;
        return 1;
    }
    if (tp->Domain == DADA_TQFTP_DOMAIN_RW &&
        tqftp_build_win_path_root(ctx->RoRoot, tp, path, MAX_PATH) &&
        GetFileAttributesExW(path, GetFileExInfoStandard, &fad) &&
        !(fad.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) {
        *size_out = fad.nFileSizeLow;
        return 1;
    }
    return 0;
}

static int tqftp_read_at(void *cookie, const DADA_TQFTP_PATH *tp, dm_u32 offset,
                         dm_u8 *dst, dm_u32 len, dm_u32 *got_out) {
    MODEM_SVC_CTX *ctx = (MODEM_SVC_CTX *)cookie;
    WCHAR path[MAX_PATH];
    HANDLE h = INVALID_HANDLE_VALUE;
    if (tqftp_build_win_path(ctx, tp, path, MAX_PATH)) {
        h = CreateFileW(path, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE,
                        NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    }
    if (h == INVALID_HANDLE_VALUE && tp->Domain == DADA_TQFTP_DOMAIN_RW &&
        tqftp_build_win_path_root(ctx->RoRoot, tp, path, MAX_PATH)) {
        h = CreateFileW(path, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE,
                        NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    }
    if (h == INVALID_HANDLE_VALUE) return 0;
    LARGE_INTEGER li;
    li.QuadPart = (LONGLONG)offset;
    DWORD got = 0;
    int ok = SetFilePointerEx(h, li, NULL, FILE_BEGIN) && ReadFile(h, dst, len, &got, NULL);
    CloseHandle(h);
    if (!ok) return 0;
    *got_out = (dm_u32)got;
    return 1;
}

static int tqftp_write_at(void *cookie, const DADA_TQFTP_PATH *tp, dm_u32 offset,
                          const dm_u8 *src, dm_u32 len, int truncate) {
    MODEM_SVC_CTX *ctx = (MODEM_SVC_CTX *)cookie;
    if (tp->Domain != DADA_TQFTP_DOMAIN_RW) return 0;
    WCHAR path[MAX_PATH];
    if (!tqftp_build_win_path(ctx, tp, path, MAX_PATH)) return 0;
    ensure_dirs_for_file(path);
    HANDLE h = CreateFileW(path, GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE,
                           NULL, truncate ? CREATE_ALWAYS : OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h == INVALID_HANDLE_VALUE) return 0;
    int ok = 1;
    if (len > 0 && src) {
        LARGE_INTEGER li;
        li.QuadPart = (LONGLONG)offset;
        DWORD wr = 0;
        ok = SetFilePointerEx(h, li, NULL, FILE_BEGIN) && WriteFile(h, src, len, &wr, NULL) && wr == len;
    }
    CloseHandle(h);
    return ok;
}

static void load_pd_jsons(MODEM_SVC_CTX *ctx, DADA_PDMAP_DB *db) {
    WCHAR pattern[MAX_PATH];
    if (!join_path_ascii(ctx->RoRoot, "pd\\*.jsn", pattern, MAX_PATH)) return;
    WIN32_FIND_DATAW fd;
    HANDLE fh = FindFirstFileW(pattern, &fd);
    if (fh == INVALID_HANDLE_VALUE) return;
    static char json_buf[32768];
    do {
        if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) continue;
        WCHAR full[MAX_PATH];
        if (!join_path_ascii(ctx->RoRoot, "pd", full, MAX_PATH)) continue;
        size_t n = w_len(full);
        size_t fl = w_len(fd.cFileName);
        if (n + 1 + fl >= MAX_PATH) continue;
        full[n++] = L'\\';
        for (size_t i = 0; i <= fl; i++) full[n + i] = fd.cFileName[i];

        HANDLE h = CreateFileW(full, GENERIC_READ, FILE_SHARE_READ, NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
        if (h != INVALID_HANDLE_VALUE) {
            DWORD got = 0;
            if (ReadFile(h, json_buf, sizeof(json_buf) - 1, &got, NULL) && got > 0) {
                json_buf[got] = '\0';
                DadaPdMapLoadJson(db, json_buf, (dm_u32)got);
            }
            CloseHandle(h);
        }
    } while (FindNextFileW(fh, &fd));
    FindClose(fh);
}

static void send_qrtr(HANDLE dev, const dm_u8 *pkt, dm_u32 len) {
    if (!len) return;
    DWORD ret = 0;
    DeviceIoControl(dev, DADA_MODEM_QRTR_TX_IOCTL, (LPVOID)pkt, len, NULL, 0, &ret, NULL);
}

static void publish_local_services(HANDLE dev, dm_u32 mpss_node) {
    dm_u8 pkt[64];
    dm_u32 n;
    n = DadaQrtrPackNewServer(pkt, sizeof(pkt), DADA_QMI_SVC_RMTFS, 1u, DADA_QRTR_LOCAL_NODE, DADA_MODEM_PORT_RMTFS, mpss_node);
    send_qrtr(dev, pkt, n);
    n = DadaQrtrPackNewServer(pkt, sizeof(pkt), DADA_QMI_SVC_SERVREG_LOC, 0x0101u, DADA_QRTR_LOCAL_NODE, DADA_MODEM_PORT_PDMAP, mpss_node);
    send_qrtr(dev, pkt, n);
    n = DadaQrtrPackNewServer(pkt, sizeof(pkt), DADA_QRTR_SVC_TQFTP, 1u, DADA_QRTR_LOCAL_NODE, DADA_MODEM_PORT_TQFTP, mpss_node);
    send_qrtr(dev, pkt, n);
}

static void run_modem_loop(int no_boot) {
    static MODEM_SVC_CTX ctx;
    static DADA_RMTFS_SERVER rmtfs;
    static DADA_PDMAP_DB pdmap;
    static DADA_TQFTP_SESSION tqftp;
    static DADA_MODEM_QRTR_RX_REP rx_rep;
    static dm_u8 resp_qmi[12288];
    static dm_u8 resp_qrtr[12384];

    memset(&ctx, 0, sizeof(ctx));
    const WCHAR *ro = L"C:\\ProgramData\\Dada\\Modem\\ro";
    const WCHAR *rw = L"C:\\ProgramData\\Dada\\Modem\\rw";
    memcpy(ctx.RoRoot, ro, (w_len(ro) + 1) * sizeof(WCHAR));
    memcpy(ctx.RwRoot, rw, (w_len(rw) + 1) * sizeof(WCHAR));
    CreateDirectoryW(L"C:\\ProgramData\\Dada", NULL);
    CreateDirectoryW(L"C:\\ProgramData\\Dada\\Modem", NULL);
    CreateDirectoryW(ctx.RoRoot, NULL);
    CreateDirectoryW(ctx.RwRoot, NULL);

    seed_cow_efs(&ctx);
    DadaPdMapInit(&pdmap);
    load_pd_jsons(&ctx, &pdmap);
    memset(&tqftp, 0, sizeof(tqftp));

    log_line("dada_modem_service starting");

    while (WaitForSingleObject(gStopEvent, 0) != WAIT_OBJECT_0) {
        gDev = CreateFileW(L"\\\\.\\DadaModem", GENERIC_READ | GENERIC_WRITE,
                           FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, 0, NULL);
        if (gDev == INVALID_HANDLE_VALUE) {
            Sleep(500);
            continue;
        }
        ctx.Dev = gDev;

        if (!no_boot) {
            DADA_MODEM_BOOT_REPLY boot_rep;
            DWORD ret = 0;
            if (DeviceIoControl(gDev, DADA_MODEM_BOOT_MPSS_IOCTL, NULL, 0, &boot_rep, sizeof(boot_rep), &ret, NULL)) {
                log_line(boot_rep.NtStatus == 0 ? "MPSS boot IOCTL succeeded" : "MPSS boot IOCTL returned error (see mpss-boot-trace.txt)");
            }
        }

        DADA_MODEM_RMTFS_INFO rinfo;
        DWORD rret = 0;
        memset(&rinfo, 0, sizeof(rinfo));
        DeviceIoControl(gDev, DADA_MODEM_RMTFS_INFO_IOCTL, NULL, 0, &rinfo, sizeof(rinfo), &rret, NULL);

        static const DADA_RMTFS_OPS kRmtfsOps = {
            rmtfs_read_part, rmtfs_write_part, rmtfs_sync_part, rmtfs_read_shmem, rmtfs_write_shmem
        };
        static const DADA_TQFTP_OPS kTqftpOps = { tqftp_stat, tqftp_read_at, tqftp_write_at };
        DadaRmtfsInit(&rmtfs, rinfo.PhysAddr, rinfo.BufferSize, &kRmtfsOps, &ctx);

        int published = 0;
        int broadcast_sent = 0;
        while (WaitForSingleObject(gStopEvent, 0) != WAIT_OBJECT_0) {
            if (!broadcast_sent) {
                DADA_MODEM_SNAPSHOT snap;
                DWORD sret = 0;
                memset(&snap, 0, sizeof(snap));
                if (DeviceIoControl(gDev, DADA_MODEM_SNAPSHOT_IOCTL, NULL, 0, &snap, sizeof(snap), &sret, NULL) &&
                    snap.IpcrtrOpen) {
                    publish_local_services(gDev, 0xFFFFFFFFu);
                    broadcast_sent = 1;
                    log_line("Broadcasted RMTFS(14) + PD-Mapper(64) + TQFTP(4096) on IPCRTR open");
                }
            }
            DADA_MODEM_RX_REQ rx_req = { 250u, 0u };
            DWORD got = 0;
            if (!DeviceIoControl(gDev, DADA_MODEM_QRTR_RX_IOCTL, &rx_req, sizeof(rx_req),
                                 &rx_rep, sizeof(rx_rep), &got, NULL)) {
                DWORD err = GetLastError();
                if (err == ERROR_SEM_TIMEOUT || err == WAIT_TIMEOUT) continue;
                Sleep(100);
                continue;
            }
            DADA_QRTR_PACKET pkt;
            if (!DadaQrtrUnpack(rx_rep.Data, rx_rep.Bytes, &pkt)) continue;

            if (pkt.Type == DADA_QRTR_TYPE_HELLO || (!published && pkt.SrcNode != DADA_QRTR_LOCAL_NODE)) {
                publish_local_services(gDev, pkt.SrcNode);
                published = 1;
                log_line("Published RMTFS(14) + PD-Mapper(64) + TQFTP(4096) to MPSS");
                if (pkt.Type == DADA_QRTR_TYPE_HELLO) continue;
            }
            if (pkt.Type != DADA_QRTR_TYPE_DATA) continue;

            dm_u32 rlen = 0;
            if (pkt.DstPort == DADA_MODEM_PORT_RMTFS) {
                rlen = DadaRmtfsHandleQmi(&rmtfs, pkt.Payload, pkt.Size, resp_qmi, sizeof(resp_qmi));
                log_line(rlen ? "Served RMTFS QMI request" : "Ignored RMTFS packet");
            } else if (pkt.DstPort == DADA_MODEM_PORT_PDMAP) {
                rlen = DadaPdMapHandleQmi(&pdmap, pkt.Payload, pkt.Size, resp_qmi, sizeof(resp_qmi));
                log_line(rlen ? "Served PD-Mapper QMI request" : "Ignored PD-Mapper packet");
            } else if (pkt.DstPort == DADA_MODEM_PORT_TQFTP) {
                rlen = DadaTqftpHandlePacket(&tqftp, &kTqftpOps, &ctx, pkt.SrcNode, pkt.SrcPort,
                                             pkt.Payload, pkt.Size, resp_qmi, sizeof(resp_qmi));
                log_line(rlen ? "Served TQFTP packet" : "Ignored TQFTP packet");
            }
            if (rlen > 0) {
                dm_u32 qlen = DadaQrtrPackV1(resp_qrtr, sizeof(resp_qrtr), DADA_QRTR_TYPE_DATA,
                                             DADA_QRTR_LOCAL_NODE, pkt.DstPort,
                                             pkt.SrcNode, pkt.SrcPort, resp_qmi, rlen);
                send_qrtr(gDev, resp_qrtr, qlen);
            }
        }
        CloseHandle(gDev);
        gDev = INVALID_HANDLE_VALUE;
    }
}

static void WINAPI svc_ctrl_handler(DWORD ctrl) {
    if (ctrl == SERVICE_CONTROL_STOP || ctrl == SERVICE_CONTROL_SHUTDOWN) {
        gSvcStatus.dwCurrentState = SERVICE_STOP_PENDING;
        SetServiceStatus(gSvcStatusHandle, &gSvcStatus);
        if (gStopEvent) SetEvent(gStopEvent);
    }
}

static void WINAPI svc_main(DWORD argc, LPWSTR *argv) {
    (void)argc; (void)argv;
    gSvcStatusHandle = RegisterServiceCtrlHandlerW(L"dada_modem_service", svc_ctrl_handler);
    if (!gSvcStatusHandle) return;
    gSvcStatus.dwCurrentState = SERVICE_RUNNING;
    gSvcStatus.dwControlsAccepted = SERVICE_ACCEPT_STOP | SERVICE_ACCEPT_SHUTDOWN;
    SetServiceStatus(gSvcStatusHandle, &gSvcStatus);
    run_modem_loop(0);
    gSvcStatus.dwCurrentState = SERVICE_STOPPED;
    SetServiceStatus(gSvcStatusHandle, &gSvcStatus);
}

void mainCRTStartup(void) {
    gStopEvent = CreateEventW(NULL, TRUE, FALSE, NULL);
    LPWSTR cmd = GetCommandLineW();
    int console = 0, no_boot = 0;
    if (cmd) {
        for (size_t i = 0; cmd[i]; i++) {
            if (cmd[i] == L'-' && cmd[i + 1] == L'-') {
                if (cmd[i + 2] == L'c') console = 1;
                if (cmd[i + 2] == L'n') no_boot = 1;
            }
        }
    }
    if (console) {
        run_modem_loop(no_boot);
    } else {
        SERVICE_TABLE_ENTRYW tbl[2] = {
            { (LPWSTR)L"dada_modem_service", svc_main },
            { NULL, NULL }
        };
        if (!StartServiceCtrlDispatcherW(tbl)) {
            run_modem_loop(no_boot);
        }
    }
    ExitProcess(0);
}

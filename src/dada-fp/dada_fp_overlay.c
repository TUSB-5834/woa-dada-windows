/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Native ARM64 Under-Display Fingerprint (FOD) Visual Indicator Overlay
 * for Xiaomi 15 (dada, 1200x2670 panel, QFS4008 center (600, 2036)).
 *
 * Modes:
 *   dada_fp_overlay.exe --service   (SYSTEM service spawning UI on Default + Winlogon)
 *   dada_fp_overlay.exe --ui        (click-through layered topmost FOD ring)
 *   dada_fp_overlay.exe --preview   (show 6-second alignment preview on current desktop)
 */
#define NOMINMAX
#include <windows.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "dada_fp_abi.h"
#include "fp_client.h"

/* Xiaomi 15 (dada) native portrait panel & ultrasonic FOD coordinates */
#define DADA_PANEL_W            1200.0f
#define DADA_PANEL_H            2670.0f
#define DADA_FOD_CENTER_X       600.0f   /* 518 + 164/2 = 600 */
#define DADA_FOD_CENTER_Y       2036.0f  /* 1954 + 164/2 = 2036 */
#define DADA_FOD_DIAM_PHYS      216.0f   /* ring + soft halo diameter */

#define OVERLAY_TIMER_ID        1u
#define OVERLAY_WND_CLASS       L"DadaFpFodOverlayWnd"
#define OVERLAY_SVC_NAME        L"DadaFpOverlay"

typedef BOOL (WINAPI *PFN_SET_PROCESS_DPI_AWARENESS_CONTEXT)(HANDLE);

/* Minimal math helpers (no libm dependency!) */
static float fp_sqrtf(float x) {
    if (x <= 0.0f) return 0.0f;
    float r = x;
    /* Newton-Raphson */
    union { float f; uint32_t i; } u = { x };
    u.i = (u.i >> 1) + 0x1fc00000u;
    r = u.f;
    r = 0.5f * (r + x / r);
    r = 0.5f * (r + x / r);
    r = 0.5f * (r + x / r);
    return r;
}

static float fp_atan2_norm(float y, float x) {
    /* Returns angle in [0, 1) starting at 12-o'clock (0, -1) going clockwise! */
    /* Rotate so (0, -1) -> angle 0, (1, 0) -> 0.25, (0, 1) -> 0.5, (-1, 0) -> 0.75 */
    float ax = (x < 0.0f) ? -x : x;
    float ay = (y < 0.0f) ? -y : y;
    float a = (ax < ay) ? (ax / (ay + 1e-6f)) : (ay / (ax + 1e-6f));
    /* Octant minimax: atan(a) / (2*pi) for a in [0, 1] */
    float s = a * a;
    float rad = a * (0.999866f + s * (-0.330299f + s * (0.180141f - 0.085133f * s)));
    float q = rad * 0.15915494f; /* rad / (2*pi), in [0, 0.125] */
    if (ax > ay) q = 0.25f - q;
    /* Now q is angle from +Y/-Y axis in [0, 0.25] */
    if (x >= 0.0f && y <= 0.0f) return q;              /* top-right: 0.00..0.25 */
    if (x >= 0.0f && y > 0.0f)  return 0.50f - q;      /* bot-right: 0.25..0.50 */
    if (x < 0.0f  && y > 0.0f)  return 0.50f + q;      /* bot-left:  0.50..0.75 */
    return 1.00f - q;                                  /* top-left:  0.75..1.00 */
}

static float clamp01(float v) {
    if (v < 0.0f) return 0.0f;
    if (v > 1.0f) return 1.0f;
    return v;
}

static float smoothstep(float e0, float e1, float x) {
    float t = clamp01((x - e0) / (e1 - e0));
    return t * t * (3.0f - 2.0f * t);
}

static uint32_t premul_argb(float a, float r, float g, float b) {
    a = clamp01(a);
    uint32_t ia = (uint32_t)(a * 255.0f + 0.5f);
    uint32_t ir = (uint32_t)(clamp01(r) * a * 255.0f + 0.5f);
    uint32_t ig = (uint32_t)(clamp01(g) * a * 255.0f + 0.5f);
    uint32_t ib = (uint32_t)(clamp01(b) * a * 255.0f + 0.5f);
    return (ia << 24) | (ir << 16) | (ig << 8) | ib;
}

static uint32_t blend_over(uint32_t dst, uint32_t src) {
    uint32_t sa = (src >> 24) & 0xFFu;
    if (sa == 0u) return dst;
    if (sa == 255u) return src;
    uint32_t inv = 255u - sa;
    uint32_t da = (dst >> 24) & 0xFFu;
    uint32_t dr = (dst >> 16) & 0xFFu;
    uint32_t dg = (dst >> 8)  & 0xFFu;
    uint32_t db =  dst        & 0xFFu;
    uint32_t sr = (src >> 16) & 0xFFu;
    uint32_t sg = (src >> 8)  & 0xFFu;
    uint32_t sb =  src        & 0xFFu;
    uint32_t oa = sa + ((da * inv + 127u) / 255u);
    uint32_t or_ = sr + ((dr * inv + 127u) / 255u);
    uint32_t og = sg + ((dg * inv + 127u) / 255u);
    uint32_t ob = sb + ((db * inv + 127u) / 255u);
    if (oa > 255u) oa = 255u;
    if (or_ > 255u) or_ = 255u;
    if (og > 255u) og = 255u;
    if (ob > 255u) ob = 255u;
    return (oa << 24) | (or_ << 16) | (og << 8) | ob;
}

/* Compute exact screen pixel center & diameter for Xiaomi 15 FOD across all 4 rotations */
static void ComputeFodScreenRect(int *x_out, int *y_out, int *diam_out, int *w_out, int *h_out, DWORD *orient_out) {
    DEVMODEW dm;
    memset(&dm, 0, sizeof(dm));
    dm.dmSize = sizeof(dm);
    int w = 1200, h = 2670;
    DWORD orient = DMDO_DEFAULT;
    if (EnumDisplaySettingsW(NULL, ENUM_CURRENT_SETTINGS, &dm) && dm.dmPelsWidth > 0 && dm.dmPelsHeight > 0) {
        w = (int)dm.dmPelsWidth;
        h = (int)dm.dmPelsHeight;
        orient = dm.dmDisplayOrientation;
    }

    float nx = DADA_FOD_CENTER_X / DADA_PANEL_W; /* 0.5000 */
    float ny = DADA_FOD_CENTER_Y / DADA_PANEL_H; /* 0.7625 */
    float sx, sy;
    if (orient == DMDO_90) {
        /* Windows DMDO_90: panel top (camera, ny=0) is at screen right (sx=W),
         * panel bottom (USB-C / FOD, ny=1) is at screen left (sx=0). */
        sx = (1.0f - ny) * (float)w;
        sy = nx * (float)h;
    } else if (orient == DMDO_180) {
        sx = (1.0f - nx) * (float)w;
        sy = (1.0f - ny) * (float)h;
    } else if (orient == DMDO_270) {
        /* Windows DMDO_270: panel top (camera, ny=0) is at screen left (sx=0),
         * panel bottom (USB-C / FOD, ny=1) is at screen right (sx=W). */
        sx = ny * (float)w;
        sy = (1.0f - nx) * (float)h;
    } else {
        sx = nx * (float)w;
        sy = ny * (float)h;
    }

    int short_side = (w < h) ? w : h;
    int diam = (int)(DADA_FOD_DIAM_PHYS * (float)short_side / DADA_PANEL_W + 0.5f);
    if (diam < 96) diam = 96;
    if (diam > 420) diam = 420;
    *diam_out = diam;
    *x_out = (int)(sx + 0.5f) - (diam / 2);
    *y_out = (int)(sy + 0.5f) - (diam / 2);
    if (w_out) *w_out = w;
    if (h_out) *h_out = h;
    if (orient_out) *orient_out = orient;
}

static void RenderFodBitmap(uint32_t *px, int size, uint32_t mode, uint32_t progress, uint32_t tick_ms) {
    float half = 0.5f * (float)size;
    float inv_r = 1.0f / half;

    /* Breathing factor in [0.75, 1.0] (1.8s triangle wave) */
    uint32_t phase_ms = tick_ms % 1800u;
    float p = (phase_ms < 900u) ? ((float)phase_ms / 900.0f) : ((float)(1800u - phase_ms) / 900.0f);
    float breath = 0.72f + 0.28f * (p * p * (3.0f - 2.0f * p));

    /* Accent RGB by mode */
    float ar = 0.35f, ag = 0.85f, ab = 1.00f; /* Identify: crisp cool cyan-white */
    if (mode == DADA_FP_OVERLAY_ENROLL) {
        ar = 0.18f; ag = 0.78f; ab = 1.00f;   /* Enroll: bright Windows Hello cyan */
    } else if (mode == DADA_FP_OVERLAY_MATCHED) {
        ar = 0.16f; ag = 0.92f; ab = 0.56f;   /* Matched: emerald green */
        breath = 1.0f;
    } else if (mode == DADA_FP_OVERLAY_REJECTED) {
        ar = 1.00f; ag = 0.28f; ab = 0.34f;   /* Rejected: coral red */
        breath = 1.0f;
    }

    float prog_frac = (progress <= 100u) ? ((float)progress / 100.0f) : 1.0f;

    for (int y = 0; y < size; y++) {
        float dy = ((float)y + 0.5f - half) * inv_r;
        for (int x = 0; x < size; x++) {
            float dx = ((float)x + 0.5f - half) * inv_r;
            float r = fp_sqrtf(dx * dx + dy * dy);
            uint32_t col = 0u;

            /* 1. Soft dark translucent disc so ring is readable on both white Settings and dark Lock Screen */
            if (r < 0.86f) {
                float disc_a = (1.0f - smoothstep(0.76f, 0.84f, r)) * 0.42f;
                col = premul_argb(disc_a, 0.04f, 0.08f, 0.14f);
            }

            /* 2. Soft outer glow halo around ring */
            if (r > 0.66f && r < 0.99f) {
                float d_ring = (r > 0.78f) ? (r - 0.78f) : (0.78f - r);
                float glow = (1.0f - smoothstep(0.0f, 0.20f, d_ring));
                glow = glow * glow * 0.45f * breath;
                col = blend_over(col, premul_argb(glow, ar, ag, ab));
            }

            /* 3. Crisp outer track ring (r in 0.745..0.815) */
            float track_in = smoothstep(0.735f, 0.755f, r);
            float track_out = 1.0f - smoothstep(0.805f, 0.825f, r);
            float track = track_in * track_out;
            if (track > 0.001f) {
                if (mode == DADA_FP_OVERLAY_ENROLL) {
                    /* Dim track + bright progress arc */
                    col = blend_over(col, premul_argb(track * 0.32f, 0.85f, 0.93f, 1.0f));
                    float ang = fp_atan2_norm(dy, dx);
                    if (prog_frac > 0.001f && ang <= prog_frac) {
                        col = blend_over(col, premul_argb(track * 0.98f, ar, ag, ab));
                    }
                } else {
                    col = blend_over(col, premul_argb(track * (0.78f + 0.22f * breath), ar, ag, ab));
                }
            }

            /* 4. Stylised concentric fingerprint ridge arcs inside (vertical ellipse) */
            float ex = dx * 1.18f;
            float ey = dy * 0.92f;
            float er = fp_sqrtf(ex * ex + ey * ey);
            if (er < 0.56f && er > 0.08f) {
                static const float kRidges[4] = { 0.15f, 0.27f, 0.39f, 0.50f };
                float ang = fp_atan2_norm(ey, ex);
                for (int k = 0; k < 4; k++) {
                    float dr = er - kRidges[k];
                    if (dr < 0.0f) dr = -dr;
                    float line = 1.0f - smoothstep(0.018f, 0.036f, dr);
                    if (line > 0.001f) {
                        /* Break arcs subtly so it clearly reads as a fingerprint glyph */
                        int gap = 0;
                        if (k == 0 && ang > 0.42f && ang < 0.58f) gap = 1;
                        if (k == 1 && ((ang > 0.22f && ang < 0.30f) || (ang > 0.72f && ang < 0.80f))) gap = 1;
                        if (k == 2 && ((ang > 0.06f && ang < 0.13f) || (ang > 0.50f && ang < 0.62f))) gap = 1;
                        if (k == 3 && ((ang > 0.35f && ang < 0.46f) || (ang > 0.85f && ang < 0.95f))) gap = 1;
                        if (!gap) {
                            float a = line * (0.65f + 0.30f * breath);
                            col = blend_over(col, premul_argb(a, 0.90f * ar + 0.10f, 0.90f * ag + 0.10f, 0.90f * ab + 0.10f));
                        }
                    }
                }
            }

            px[y * size + x] = col;
        }
    }
}

typedef struct {
    HWND     Hwnd;
    HDC      MemDc;
    HBITMAP  Bmp;
    uint32_t *Pixels;
    int      BmpSize;
    BOOL     Visible;
    BOOL     PreviewMode;
    uint64_t PreviewEndMs;
    uint32_t LastMode;
    uint32_t LastSeq;
    uint64_t ModeStartMs;
} OVERLAY_UI_STATE;

static OVERLAY_UI_STATE gUi;

static void EnsureBitmap(OVERLAY_UI_STATE *ui, int size) {
    if (ui->Bmp && ui->BmpSize == size) return;
    if (ui->Bmp) { DeleteObject(ui->Bmp); ui->Bmp = NULL; }
    if (!ui->MemDc) {
        HDC scr = GetDC(NULL);
        ui->MemDc = CreateCompatibleDC(scr);
        ReleaseDC(NULL, scr);
    }
    BITMAPINFO bmi;
    memset(&bmi, 0, sizeof(bmi));
    bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bmi.bmiHeader.biWidth = size;
    bmi.bmiHeader.biHeight = -size; /* top-down */
    bmi.bmiHeader.biPlanes = 1;
    bmi.bmiHeader.biBitCount = 32;
    bmi.bmiHeader.biCompression = BI_RGB;
    void *bits = NULL;
    ui->Bmp = CreateDIBSection(ui->MemDc, &bmi, DIB_RGB_COLORS, &bits, NULL, 0);
    if (ui->Bmp && bits) {
        SelectObject(ui->MemDc, ui->Bmp);
        ui->Pixels = (uint32_t *)bits;
        ui->BmpSize = size;
    }
}

static void OverlayTick(OVERLAY_UI_STATE *ui) {
    uint64_t now = GetTickCount64();
    DADA_FP_OVERLAY_STATE st;
    memset(&st, 0, sizeof(st));

    if (ui->PreviewMode) {
        if (now >= ui->PreviewEndMs) {
            PostQuitMessage(0);
            return;
        }
        uint64_t rem = ui->PreviewEndMs - now;
        st.Mode = DADA_FP_OVERLAY_ENROLL;
        st.Progress = (uint32_t)(((6000ULL - (rem > 6000ULL ? 6000ULL : rem)) * 100ULL) / 6000ULL);
    } else {
        if (!FpClientGetOverlay(&st)) {
            st.Mode = DADA_FP_OVERLAY_HIDDEN;
        }
        if (st.Mode != ui->LastMode || st.Seq != ui->LastSeq) {
            ui->LastMode = st.Mode;
            ui->LastSeq = st.Seq;
            ui->ModeStartMs = now;
        }
        /* Auto-hide transient MATCHED / REJECTED flash so overlay never lingers after unlock */
        if (st.Mode == DADA_FP_OVERLAY_MATCHED && (now - ui->ModeStartMs) > 380ULL) {
            st.Mode = DADA_FP_OVERLAY_HIDDEN;
        } else if (st.Mode == DADA_FP_OVERLAY_REJECTED && (now - ui->ModeStartMs) > 520ULL) {
            st.Mode = DADA_FP_OVERLAY_HIDDEN;
        }
    }

    if (st.Mode == DADA_FP_OVERLAY_HIDDEN) {
        if (ui->Visible) {
            ShowWindow(ui->Hwnd, SW_HIDE);
            ui->Visible = FALSE;
            SetTimer(ui->Hwnd, OVERLAY_TIMER_ID, 120u, NULL);
        }
        return;
    }

    int x = 0, y = 0, diam = 200, disp_w = 0, disp_h = 0;
    DWORD orient = 0u;
    ComputeFodScreenRect(&x, &y, &diam, &disp_w, &disp_h, &orient);
    if (!ui->Visible) {
        FpClientLog("overlay-ui", "SHOW mode=%u prog=%u disp=%dx%d orient=%u rect=(%d,%d,%d)",
                    st.Mode, st.Progress, disp_w, disp_h, (unsigned)orient, x, y, diam);
    }
    EnsureBitmap(ui, diam);
    if (!ui->Pixels) return;

    RenderFodBitmap(ui->Pixels, diam, st.Mode, st.Progress, (uint32_t)now);

    POINT pt_dst = { x, y };
    POINT pt_src = { 0, 0 };
    SIZE sz = { diam, diam };
    BLENDFUNCTION bf;
    bf.BlendOp = AC_SRC_OVER;
    bf.BlendFlags = 0;
    bf.SourceConstantAlpha = 255;
    bf.AlphaFormat = AC_SRC_ALPHA;

    HDC scr = GetDC(NULL);
    UpdateLayeredWindow(ui->Hwnd, scr, &pt_dst, &sz, ui->MemDc, &pt_src, 0, &bf, ULW_ALPHA);
    ReleaseDC(NULL, scr);

    SetWindowPos(ui->Hwnd, HWND_TOPMOST, x, y, diam, diam,
                 SWP_NOACTIVATE | SWP_SHOWWINDOW | SWP_NOMOVE | SWP_NOSIZE);
    if (!ui->Visible) {
        ui->Visible = TRUE;
        SetTimer(ui->Hwnd, OVERLAY_TIMER_ID, 40u, NULL);
    }
}

static LRESULT CALLBACK OverlayWndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    if (msg == WM_TIMER && wp == OVERLAY_TIMER_ID) {
        OverlayTick(&gUi);
        return 0;
    }
    if (msg == WM_NCHITTEST) {
        return HTTRANSPARENT;
    }
    if (msg == WM_DESTROY) {
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}

static int RunOverlayUi(int preview_mode) {
    /* Raw physical pixels regardless of Windows DPI scaling */
    HMODULE u32 = GetModuleHandleW(L"user32.dll");
    if (u32) {
        PFN_SET_PROCESS_DPI_AWARENESS_CONTEXT pfn =
            (PFN_SET_PROCESS_DPI_AWARENESS_CONTEXT)GetProcAddress(u32, "SetProcessDpiAwarenessContext");
        if (pfn) pfn((HANDLE)(intptr_t)-4); /* DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2 */
    }

    memset(&gUi, 0, sizeof(gUi));
    gUi.PreviewMode = preview_mode ? TRUE : FALSE;
    if (preview_mode) {
        gUi.PreviewEndMs = GetTickCount64() + 6000ULL;
    }

    WNDCLASSEXW wc;
    memset(&wc, 0, sizeof(wc));
    wc.cbSize = sizeof(wc);
    wc.lpfnWndProc = OverlayWndProc;
    wc.hInstance = GetModuleHandleW(NULL);
    wc.lpszClassName = OVERLAY_WND_CLASS;
    RegisterClassExW(&wc);

    DWORD ex = WS_EX_LAYERED | WS_EX_TRANSPARENT | WS_EX_TOPMOST | WS_EX_NOACTIVATE | WS_EX_TOOLWINDOW;
    gUi.Hwnd = CreateWindowExW(ex, OVERLAY_WND_CLASS, L"", WS_POPUP,
                               0, 0, 200, 200, NULL, NULL, wc.hInstance, NULL);
    if (!gUi.Hwnd) return 1;

    SetTimer(gUi.Hwnd, OVERLAY_TIMER_ID, preview_mode ? 40u : 120u, NULL);
    OverlayTick(&gUi);

    MSG m;
    while (GetMessageW(&m, NULL, 0, 0) > 0) {
        TranslateMessage(&m);
        DispatchMessageW(&m);
    }

    if (gUi.Bmp) DeleteObject(gUi.Bmp);
    if (gUi.MemDc) DeleteDC(gUi.MemDc);
    return 0;
}

/* =========================================================================
 * Windows Service Mode (--service): launches --ui on BOTH Default & Winlogon
 * ========================================================================= */
static SERVICE_STATUS_HANDLE gSvcHandle = NULL;
static HANDLE gSvcStopEvent = NULL;

static void ReportSvcStatus(DWORD state) {
    if (!gSvcHandle) return;
    SERVICE_STATUS ss;
    memset(&ss, 0, sizeof(ss));
    ss.dwServiceType = SERVICE_WIN32_OWN_PROCESS;
    ss.dwCurrentState = state;
    ss.dwControlsAccepted = (state == SERVICE_RUNNING) ? (SERVICE_ACCEPT_STOP | SERVICE_ACCEPT_SHUTDOWN) : 0u;
    SetServiceStatus(gSvcHandle, &ss);
}

static void WINAPI SvcCtrlHandler(DWORD ctrl) {
    if (ctrl == SERVICE_CONTROL_STOP || ctrl == SERVICE_CONTROL_SHUTDOWN) {
        ReportSvcStatus(SERVICE_STOP_PENDING);
        if (gSvcStopEvent) SetEvent(gSvcStopEvent);
    }
}

static HANDLE SpawnUiOnDesktop(DWORD session_id, WCHAR *desktop_name, const char *label) {
    HANDLE self_tok = NULL, dup_tok = NULL;
    if (!OpenProcessToken(GetCurrentProcess(), TOKEN_ALL_ACCESS, &self_tok)) return NULL;
    BOOL ok = DuplicateTokenEx(self_tok, MAXIMUM_ALLOWED, NULL, SecurityIdentification, TokenPrimary, &dup_tok);
    CloseHandle(self_tok);
    if (!ok || !dup_tok) return NULL;

    if (!SetTokenInformation(dup_tok, TokenSessionId, &session_id, sizeof(session_id))) {
        CloseHandle(dup_tok);
        return NULL;
    }

    WCHAR exe_path[260];
    DWORD n = GetModuleFileNameW(NULL, exe_path, 255u);
    if (n == 0u || n >= 255u) {
        CloseHandle(dup_tok);
        return NULL;
    }

    WCHAR cmdline[320];
    size_t pos = 0u;
    cmdline[pos++] = L'"';
    for (DWORD i = 0; i < n && pos < 300u; i++) cmdline[pos++] = exe_path[i];
    const WCHAR suffix[] = L"\" --ui";
    for (size_t i = 0; suffix[i] && pos < 318u; i++) cmdline[pos++] = suffix[i];
    cmdline[pos] = L'\0';

    STARTUPINFOW si;
    PROCESS_INFORMATION pi;
    memset(&si, 0, sizeof(si));
    memset(&pi, 0, sizeof(pi));
    si.cb = sizeof(si);
    si.lpDesktop = desktop_name;

    ok = CreateProcessAsUserW(dup_tok, exe_path, cmdline, NULL, NULL, FALSE,
                              CREATE_NO_WINDOW, NULL, NULL, &si, &pi);
    CloseHandle(dup_tok);
    if (!ok) {
        FpClientLog("overlay-svc", "SpawnUi(%s) sess=%u failed err=%u",
                    label, (unsigned)session_id, (unsigned)GetLastError());
        return NULL;
    }
    CloseHandle(pi.hThread);
    FpClientLog("overlay-svc", "SpawnUi(%s) sess=%u pid=%u",
                label, (unsigned)session_id, (unsigned)pi.dwProcessId);
    return pi.hProcess;
}

static int IsProcAlive(HANDLE hp) {
    if (!hp) return 0;
    return (WaitForSingleObject(hp, 0) == WAIT_TIMEOUT) ? 1 : 0;
}

static void KillProc(HANDLE *hp) {
    if (hp && *hp) {
        TerminateProcess(*hp, 0);
        WaitForSingleObject(*hp, 1000);
        CloseHandle(*hp);
        *hp = NULL;
    }
}

static void WINAPI SvcMain(DWORD argc, LPWSTR *argv) {
    (void)argc; (void)argv;
    gSvcHandle = RegisterServiceCtrlHandlerW(OVERLAY_SVC_NAME, SvcCtrlHandler);
    if (!gSvcHandle) return;
    ReportSvcStatus(SERVICE_START_PENDING);

    gSvcStopEvent = CreateEventW(NULL, TRUE, FALSE, NULL);
    if (!gSvcStopEvent) {
        ReportSvcStatus(SERVICE_STOPPED);
        return;
    }
    ReportSvcStatus(SERVICE_RUNNING);

    HANDLE h_default = NULL;
    HANDLE h_winlogon = NULL;
    DWORD last_sess = 0xFFFFFFFFu;
    WCHAR desk_def[] = L"winsta0\\default";
    WCHAR desk_wl[] = L"winsta0\\winlogon";

    while (WaitForSingleObject(gSvcStopEvent, 1000) == WAIT_TIMEOUT) {
        DWORD sess = WTSGetActiveConsoleSessionId();
        if (sess == 0xFFFFFFFFu) continue;
        if (sess != last_sess) {
            KillProc(&h_default);
            KillProc(&h_winlogon);
            last_sess = sess;
        }
        if (!IsProcAlive(h_default)) {
            if (h_default) { CloseHandle(h_default); h_default = NULL; }
            h_default = SpawnUiOnDesktop(sess, desk_def, "default");
        }
        if (!IsProcAlive(h_winlogon)) {
            if (h_winlogon) { CloseHandle(h_winlogon); h_winlogon = NULL; }
            h_winlogon = SpawnUiOnDesktop(sess, desk_wl, "winlogon");
        }
    }

    KillProc(&h_default);
    KillProc(&h_winlogon);
    CloseHandle(gSvcStopEvent);
    gSvcStopEvent = NULL;
    ReportSvcStatus(SERVICE_STOPPED);
}

static int w_contains(const WCHAR *s, const WCHAR *sub) {
    if (!s || !sub) return 0;
    for (; *s; s++) {
        size_t i = 0u;
        while (sub[i] && s[i] == sub[i]) i++;
        if (sub[i] == L'\0') return 1;
    }
    return 0;
}

void WinMainCRTStartup(void) {
    const WCHAR *cmd = GetCommandLineW();
    if (w_contains(cmd, L"--ui")) {
        ExitProcess((UINT)RunOverlayUi(0));
    } else if (w_contains(cmd, L"--preview")) {
        ExitProcess((UINT)RunOverlayUi(1));
    } else {
        /* Default to Windows SCM service mode (supports both INF "%13%\dada_fp_overlay.exe"
         * and explicit "--service"), falling back to interactive UI if not launched by SCM. */
        SERVICE_TABLE_ENTRYW tbl[2];
        memset(tbl, 0, sizeof(tbl));
        tbl[0].lpServiceName = (LPWSTR)OVERLAY_SVC_NAME;
        tbl[0].lpServiceProc = SvcMain;
        if (!StartServiceCtrlDispatcherW(tbl) && !w_contains(cmd, L"--service")) {
            ExitProcess((UINT)RunOverlayUi(0));
        }
        ExitProcess(0);
    }
}

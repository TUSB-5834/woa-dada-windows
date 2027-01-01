/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Native ARM64 WinBio Adapters for Xiaomi 15 (dada, QFS4008 + fingerpr_da):
 *   -DDADA_FP_ADAPTER_ROLE=1 -> dada_fp_sensor.dll  (WbioQuerySensorInterface)
 *   -DDADA_FP_ADAPTER_ROLE=2 -> dada_fp_engine.dll  (WbioQueryEngineInterface)
 *   -DDADA_FP_ADAPTER_ROLE=3 -> dada_fp_storage.dll (WbioQueryStorageInterface)
 */
#define NOMINMAX
#include <windows.h>
#include <winbio_adapter.h>
#include <winbio_ioctl.h>
#include <string.h>
#include "fp_wbdi_codec.h"
#include "fp_client.h"

#ifndef DADA_FP_ADAPTER_ROLE
#define DADA_FP_ADAPTER_ROLE 1
#endif

_Static_assert(sizeof(WINBIO_PIPELINE) == 80u, "WINBIO_PIPELINE size");
_Static_assert(sizeof(WINBIO_SENSOR_INTERFACE) == 280u, "WINBIO_SENSOR_INTERFACE size");
_Static_assert(sizeof(WINBIO_ENGINE_INTERFACE) == 360u, "WINBIO_ENGINE_INTERFACE size");
_Static_assert(sizeof(WINBIO_STORAGE_INTERFACE) == 272u, "WINBIO_STORAGE_INTERFACE size");

#if DADA_FP_ADAPTER_ROLE == 2 || DADA_FP_ADAPTER_ROLE == 3
/* {7F2B4D11-8A54-4C9E-B1D3-90E1C2D4F5A0} matches Format in dada_fp.inf */
static const GUID gDadaFpFormatGuid = {
    0x7F2B4D11u, 0x8A54u, 0x4C9Eu, { 0xB1u, 0xD3u, 0x90u, 0xE1u, 0xC2u, 0xD4u, 0xF5u, 0xA0u }
};
#endif

static PVOID AdapterAlloc(SIZE_T Bytes) {
    return HeapAlloc(GetProcessHeap(), HEAP_ZERO_MEMORY, Bytes ? Bytes : 1u);
}

static VOID AdapterFree(PVOID Ptr) {
    if (Ptr) HeapFree(GetProcessHeap(), 0, Ptr);
}

BOOL WINAPI _DllMainCRTStartup(HINSTANCE Inst, DWORD Reason, LPVOID Reserved) {
    (void)Inst;
    (void)Reason;
    (void)Reserved;
    return TRUE;
}

#if DADA_FP_ADAPTER_ROLE == 1
/* =========================================================================
 * Sensor Adapter (dada_fp_sensor.dll)
 * ========================================================================= */
/* Power notification types (dynamically loaded from powrprof.dll) */
#ifndef DEVICE_NOTIFY_CALLBACK
#define DEVICE_NOTIFY_CALLBACK 2u
#endif
#ifndef PBT_APMSUSPEND
#define PBT_APMSUSPEND 0x0004u
#endif
#ifndef PBT_APMRESUMESUSPEND
#define PBT_APMRESUMESUSPEND 0x0007u
#endif
#ifndef PBT_APMRESUMEAUTOMATIC
#define PBT_APMRESUMEAUTOMATIC 0x0012u
#endif
#ifndef PBT_POWERSETTINGCHANGE
#define PBT_POWERSETTINGCHANGE 0x8013u
#endif

typedef ULONG (CALLBACK *PFN_DADA_POWER_NOTIFY_CB)(PVOID Context, ULONG Type, PVOID Setting);
typedef struct {
    PFN_DADA_POWER_NOTIFY_CB Callback;
    PVOID                    Context;
} DADA_DEVICE_NOTIFY_SUBSCRIBE_PARAMETERS;
typedef DWORD (WINAPI *PFN_POWER_SETTING_REG)(LPCGUID, DWORD, HANDLE, PVOID *);
typedef DWORD (WINAPI *PFN_POWER_SETTING_UNREG)(PVOID);
typedef DWORD (WINAPI *PFN_POWER_SR_REG)(DWORD, HANDLE, PVOID *);
typedef DWORD (WINAPI *PFN_POWER_SR_UNREG)(PVOID);

/* GUID_CONSOLE_DISPLAY_STATE {6FE69556-704A-47A0-8F24-C28D936FDA47} */
static const GUID kGuidConsoleDisplayState = {
    0x6FE69556u, 0x704Au, 0x47A0u, { 0x8Fu, 0x24u, 0xC2u, 0x8Du, 0x93u, 0x6Fu, 0xDAu, 0x47u }
};

typedef struct _WINIBIO_SENSOR_CONTEXT {
    WINBIO_SENSOR_MODE  Mode;
    OVERLAPPED          CaptureOvl;
    HANDLE              CancelEvent;
    HANDLE              PowerResumeEvent;
    HANDLE              WorkerThread;
    PBYTE               CaptureBuf;
    SIZE_T              CaptureBufSize;
    BOOL                CaptureActive;
    WINBIO_BIR_PURPOSE  CapturePurpose;
    HRESULT             CaptureHr;
    WINBIO_REJECT_DETAIL CaptureReject;
    uint32_t            LastEnrollProgress;
    volatile LONG       DisplayOff;
    volatile LONG       Suspended;
    HMODULE             PowrProfMod;
    PFN_POWER_SETTING_UNREG PfnSettingUnreg;
    PFN_POWER_SR_UNREG  PfnSrUnreg;
    PVOID               DisplayNotifyHandle;
    PVOID               SrNotifyHandle;
    DADA_DEVICE_NOTIFY_SUBSCRIBE_PARAMETERS DisplaySubParams;
    DADA_DEVICE_NOTIFY_SUBSCRIBE_PARAMETERS SrSubParams;
} DADA_SENSOR_CTX;

static BOOL IsSensorPaused(DADA_SENSOR_CTX *ctx) {
    if (!ctx) return FALSE;
    if (ctx->Mode == WINBIO_SENSOR_SLEEP_MODE) return TRUE;
    if (InterlockedCompareExchange(&ctx->DisplayOff, 0, 0) != 0) return TRUE;
    if (InterlockedCompareExchange(&ctx->Suspended, 0, 0) != 0) return TRUE;
    return FALSE;
}

static void SensorUpdatePowerEvent(DADA_SENSOR_CTX *ctx) {
    if (!ctx || !ctx->PowerResumeEvent) return;
    if (IsSensorPaused(ctx)) {
        ResetEvent(ctx->PowerResumeEvent);
        FpClientSetOverlay(DADA_FP_OVERLAY_HIDDEN, 0u);
    } else {
        SetEvent(ctx->PowerResumeEvent);
    }
}

static ULONG CALLBACK SensorDisplayPowerCb(PVOID Context, ULONG Type, PVOID Setting) {
    DADA_SENSOR_CTX *ctx = (DADA_SENSOR_CTX *)Context;
    if (!ctx || Type != PBT_POWERSETTINGCHANGE || !Setting) return ERROR_SUCCESS;
    const POWERBROADCAST_SETTING *pbs = (const POWERBROADCAST_SETTING *)Setting;
    if (pbs->DataLength >= sizeof(DWORD) &&
        memcmp(&pbs->PowerSetting, &kGuidConsoleDisplayState, sizeof(GUID)) == 0) {
        DWORD state = 1u;
        memcpy(&state, pbs->Data, sizeof(DWORD));
        LONG off = (state == 0u) ? 1 : 0;
        LONG prev = InterlockedExchange(&ctx->DisplayOff, off);
        if (prev != off) {
            FpClientLog("sensor", "Power: ConsoleDisplayState=%u -> %s",
                        (unsigned)state, off ? "PAUSED" : "ACTIVE");
        }
        SensorUpdatePowerEvent(ctx);
    }
    return ERROR_SUCCESS;
}

static ULONG CALLBACK SensorSuspendResumeCb(PVOID Context, ULONG Type, PVOID Setting) {
    (void)Setting;
    DADA_SENSOR_CTX *ctx = (DADA_SENSOR_CTX *)Context;
    if (!ctx) return ERROR_SUCCESS;
    if (Type == PBT_APMSUSPEND) {
        LONG prev = InterlockedExchange(&ctx->Suspended, 1);
        if (prev == 0) {
            FpClientLog("sensor", "Power: PBT_APMSUSPEND -> PAUSED");
        }
        SensorUpdatePowerEvent(ctx);
    } else if (Type == PBT_APMRESUMEAUTOMATIC || Type == PBT_APMRESUMESUSPEND) {
        LONG prev = InterlockedExchange(&ctx->Suspended, 0);
        if (prev != 0) {
            FpClientLog("sensor", "Power: PBT_APMRESUME(%u) -> dispOff=%ld",
                        (unsigned)Type, (long)InterlockedCompareExchange(&ctx->DisplayOff, 0, 0));
        }
        SensorUpdatePowerEvent(ctx);
    }
    return ERROR_SUCCESS;
}

static void SensorRegisterPowerNotifications(DADA_SENSOR_CTX *ctx) {
    HMODULE mod = LoadLibraryW(L"powrprof.dll");
    if (!mod) return;
    ctx->PowrProfMod = mod;
    PFN_POWER_SETTING_REG pSetReg = (PFN_POWER_SETTING_REG)GetProcAddress(mod, "PowerSettingRegisterNotification");
    ctx->PfnSettingUnreg = (PFN_POWER_SETTING_UNREG)GetProcAddress(mod, "PowerSettingUnregisterNotification");
    PFN_POWER_SR_REG pSrReg = (PFN_POWER_SR_REG)GetProcAddress(mod, "PowerRegisterSuspendResumeNotification");
    ctx->PfnSrUnreg = (PFN_POWER_SR_UNREG)GetProcAddress(mod, "PowerUnregisterSuspendResumeNotification");

    if (pSetReg && ctx->PfnSettingUnreg) {
        ctx->DisplaySubParams.Callback = SensorDisplayPowerCb;
        ctx->DisplaySubParams.Context = ctx;
        DWORD rc = pSetReg(&kGuidConsoleDisplayState, DEVICE_NOTIFY_CALLBACK,
                           (HANDLE)&ctx->DisplaySubParams, &ctx->DisplayNotifyHandle);
        FpClientLog("sensor", "Power: DisplayState notify reg rc=%u dispOff=%ld",
                    (unsigned)rc, (long)InterlockedCompareExchange(&ctx->DisplayOff, 0, 0));
    }
    if (pSrReg && ctx->PfnSrUnreg) {
        ctx->SrSubParams.Callback = SensorSuspendResumeCb;
        ctx->SrSubParams.Context = ctx;
        DWORD rc = pSrReg(DEVICE_NOTIFY_CALLBACK, (HANDLE)&ctx->SrSubParams, &ctx->SrNotifyHandle);
        FpClientLog("sensor", "Power: SuspendResume notify reg rc=%u", (unsigned)rc);
    }
}

static void SensorUnregisterPowerNotifications(DADA_SENSOR_CTX *ctx) {
    if (!ctx) return;
    if (ctx->DisplayNotifyHandle && ctx->PfnSettingUnreg) {
        ctx->PfnSettingUnreg(ctx->DisplayNotifyHandle);
        ctx->DisplayNotifyHandle = NULL;
    }
    if (ctx->SrNotifyHandle && ctx->PfnSrUnreg) {
        ctx->PfnSrUnreg(ctx->SrNotifyHandle);
        ctx->SrNotifyHandle = NULL;
    }
    if (ctx->PowrProfMod) {
        FreeLibrary(ctx->PowrProfMod);
        ctx->PowrProfMod = NULL;
    }
}

static BOOL WaitWhilePaused(DADA_SENSOR_CTX *ctx) {
    if (!IsSensorPaused(ctx)) return TRUE;
    FpClientSetIntr2(0);
    FpClientSetOverlay(DADA_FP_OVERLAY_HIDDEN, 0u);
    FpClientLog("sensor", "CaptureWorker: paused (dispOff=%ld susp=%ld mode=%u)",
                (long)InterlockedCompareExchange(&ctx->DisplayOff, 0, 0),
                (long)InterlockedCompareExchange(&ctx->Suspended, 0, 0),
                (unsigned)ctx->Mode);
    HANDLE waits[2] = { ctx->CancelEvent, ctx->PowerResumeEvent };
    while (IsSensorPaused(ctx)) {
        DWORD wr = WaitForMultipleObjects(2u, waits, FALSE, INFINITE);
        if (wr == WAIT_OBJECT_0 || wr == WAIT_FAILED) {
            return FALSE;
        }
        /* Brief settle after display turns back on so OLED transition doesn't skew QFS4008 */
        if (WaitForSingleObject(ctx->CancelEvent, 120u) == WAIT_OBJECT_0) {
            return FALSE;
        }
    }
    FpClientLog("sensor", "CaptureWorker: resumed (dispOff=%ld susp=%ld mode=%u)",
                (long)InterlockedCompareExchange(&ctx->DisplayOff, 0, 0),
                (long)InterlockedCompareExchange(&ctx->Suspended, 0, 0),
                (unsigned)ctx->Mode);
    return TRUE;
}

static BOOL IsEnrollPurpose(WINBIO_BIR_PURPOSE p) {
    return (p == WINBIO_PURPOSE_ENROLL ||
            p == WINBIO_PURPOSE_ENROLL_FOR_VERIFICATION ||
            p == WINBIO_PURPOSE_ENROLL_FOR_IDENTIFICATION) ? TRUE : FALSE;
}

static int PackSampleToCaptureBuf(DADA_SENSOR_CTX *ctx, const DADA_FP_SAMPLE_PAYLOAD *sample) {
    size_t needed = 0u;
    (void)FpWbdiBuildCaptureVendorBir(NULL, 0u, FP_WINBIO_S_OK, WINBIO_SENSOR_ACCEPT, 0u,
                                      (uint8_t)ctx->CapturePurpose, WINBIO_DATA_FLAG_PROCESSED,
                                      90, (const uint8_t *)sample, sizeof(*sample), &needed);
    if (needed == 0u || needed > ctx->CaptureBufSize) return 0;
    memset(ctx->CaptureBuf, 0, ctx->CaptureBufSize);
    int rc = FpWbdiBuildCaptureVendorBir(ctx->CaptureBuf, ctx->CaptureBufSize,
                                         FP_WINBIO_S_OK, WINBIO_SENSOR_ACCEPT, 0u,
                                         (uint8_t)ctx->CapturePurpose, WINBIO_DATA_FLAG_PROCESSED,
                                         90, (const uint8_t *)sample, sizeof(*sample), &needed);
    return (rc == FP_WBDI_OK) ? 1 : 0;
}

static DWORD WINAPI SensorCaptureWorker(LPVOID Param) {
    DADA_SENSOR_CTX *ctx = (DADA_SENSOR_CTX *)Param;
    ctx->CaptureHr = WINBIO_E_CANCELED;
    ctx->CaptureReject = 0u;

    /* Ensure QFS4008 + fingerpr_da + KeyMint auth are ready (retry if modem svc booting) */
    int ready = 0;
    for (int tries = 0; tries < 30; tries++) {
        if (WaitForSingleObject(ctx->CancelEvent, 0) == WAIT_OBJECT_0) {
            goto done;
        }
        if (FpClientEnsureReady()) {
            ready = 1;
            break;
        }
        if (WaitForSingleObject(ctx->CancelEvent, 1000) == WAIT_OBJECT_0) {
            goto done;
        }
    }
    if (!ready) {
        FpClientLog("sensor", "CaptureWorker: EnsureReady failed");
        ctx->CaptureHr = WINBIO_E_INVALID_DEVICE_STATE;
        goto done;
    }

    if (IsEnrollPurpose(ctx->CapturePurpose)) {
        if (ctx->LastEnrollProgress >= 100u) {
            ctx->LastEnrollProgress = 0u;
        }
        FpClientLog("sensor", "CaptureWorker: ENROLL start (prev_prog=%u)", ctx->LastEnrollProgress);
        FpClientSetOverlay(DADA_FP_OVERLAY_ENROLL, ctx->LastEnrollProgress);
        FpClientSetIntr2(1);
        if (WaitForSingleObject(ctx->CancelEvent, 15) == WAIT_OBJECT_0) {
            FpClientSetIntr2(0);
            FpClientSetOverlay(DADA_FP_OVERLAY_HIDDEN, 0u);
            goto done;
        }

        while (WaitForSingleObject(ctx->CancelEvent, 0) != WAIT_OBJECT_0) {
            if (IsSensorPaused(ctx)) {
                if (!WaitWhilePaused(ctx)) break;
                FpClientSetOverlay(DADA_FP_OVERLAY_ENROLL, ctx->LastEnrollProgress);
                FpClientSetIntr2(1);
                if (WaitForSingleObject(ctx->CancelEvent, 15) == WAIT_OBJECT_0) break;
            }
            DADA_FP_SAMPLE_PAYLOAD sample;
            if (!FpClientEnrollCaptureOnce(&sample)) {
                FpClientLog("sensor", "CaptureWorker: enroll-cap IOCTL fail");
                if (WaitForSingleObject(ctx->CancelEvent, 200) == WAIT_OBJECT_0) break;
                continue;
            }
            if (IsSensorPaused(ctx)) {
                continue;
            }
            if (sample.QfpStatus != 0) {
                FpClientLog("sensor", "CaptureWorker: enroll-cap qfp st=%d", sample.QfpStatus);
                if (WaitForSingleObject(ctx->CancelEvent, 200) == WAIT_OBJECT_0) break;
                continue;
            }
            if (sample.ResSt == 1 || sample.ResSt == 2) {
                FpClientSetIntr2(0);
                ctx->LastEnrollProgress = sample.Progress;
                FpClientLog("sensor", "CaptureWorker: enroll sample resSt=%d info=%d prog=%u cov=%u",
                            sample.ResSt, sample.ResInfo, sample.Progress, sample.Coverage);
                if (sample.ResSt == 1 || sample.Progress >= 100u) {
                    FpClientSetOverlay(DADA_FP_OVERLAY_MATCHED, 100u);
                } else {
                    FpClientSetOverlay(DADA_FP_OVERLAY_ENROLL, sample.Progress);
                }
                if (PackSampleToCaptureBuf(ctx, &sample)) {
                    ctx->CaptureHr = S_OK;
                    ctx->CaptureReject = 0u;
                } else {
                    ctx->CaptureHr = WINBIO_E_BAD_CAPTURE;
                }
                /* Brief debounce so user can reposition slightly before next capture */
                if (sample.ResSt == 2 && sample.Progress < 100u) {
                    (void)WaitForSingleObject(ctx->CancelEvent, 350);
                }
                break;
            }
            if (sample.ResSt == -100) {
                FpClientSetIntr2(1);
                if (WaitForSingleObject(ctx->CancelEvent, 80) == WAIT_OBJECT_0) break;
                continue;
            }
            /* Idle / empty glass (-2) or transient retry */
            if (WaitForSingleObject(ctx->CancelEvent, 120) == WAIT_OBJECT_0) break;
        }
        FpClientSetIntr2(0);
        if (ctx->CaptureHr != S_OK) {
            FpClientSetOverlay(DADA_FP_OVERLAY_HIDDEN, 0u);
        }
    } else {
        FpClientLog("sensor", "CaptureWorker: IDENTIFY/VERIFY start (purpose=%u)", (unsigned)ctx->CapturePurpose);
        ctx->LastEnrollProgress = 0u;
        int overlay_shown = 0;
        int non_match_count = 0;
        ULONGLONG last_non_match_tick = 0ULL;
        static volatile LONG gWaitFodLift = 0;
        while (WaitForSingleObject(ctx->CancelEvent, 0) != WAIT_OBJECT_0) {
            if (IsSensorPaused(ctx)) {
                overlay_shown = 0;
                non_match_count = 0;
                last_non_match_tick = 0ULL;
                InterlockedExchange(&gWaitFodLift, 0);
                if (!WaitWhilePaused(ctx)) break;
            }
            if (!overlay_shown) {
                FpClientSetOverlay(DADA_FP_OVERLAY_IDENTIFY, 0u);
                overlay_shown = 1;
            }
            /* Gate ultrasonic identify on physical touch inside the FOD area when
             * dada_touch exposes live contacts (eliminates empty-glass false rejections). */
            int in_fod = 0;
            int touch_gated = FpClientTouchInFod(&in_fod);
            if (touch_gated) {
                if (!in_fod) {
                    InterlockedExchange(&gWaitFodLift, 0);
                    non_match_count = 0;
                    last_non_match_tick = 0ULL;
                    if (WaitForSingleObject(ctx->CancelEvent, 30) == WAIT_OBJECT_0) break;
                    continue;
                }
                if (InterlockedCompareExchange(&gWaitFodLift, 0, 0) != 0) {
                    if (WaitForSingleObject(ctx->CancelEvent, 40) == WAIT_OBJECT_0) break;
                    continue;
                }
            }
            DADA_FP_SAMPLE_PAYLOAD sample;
            if (!FpClientIdentifyOnce("0", &sample)) {
                non_match_count = 0;
                last_non_match_tick = 0ULL;
                FpClientLog("sensor", "CaptureWorker: identify IOCTL fail");
                (void)FpClientEnsureReady();
                if (WaitForSingleObject(ctx->CancelEvent, 300) == WAIT_OBJECT_0) break;
                continue;
            }
            /* If screen turned off / standby started mid-capture, discard sample and pause */
            if (IsSensorPaused(ctx)) {
                overlay_shown = 0;
                non_match_count = 0;
                last_non_match_tick = 0ULL;
                continue;
            }
            if (sample.QfpStatus != 0) {
                non_match_count = 0;
                last_non_match_tick = 0ULL;
                FpClientLog("sensor", "CaptureWorker: identify qfp st=%d", sample.QfpStatus);
                (void)FpClientEnsureReady();
                if (WaitForSingleObject(ctx->CancelEvent, 300) == WAIT_OBJECT_0) break;
                continue;
            }
            if (sample.Matched == 1) {
                non_match_count = 0;
                last_non_match_tick = 0ULL;
                InterlockedExchange(&gWaitFodLift, 0);
                FpClientLog("sensor", "CaptureWorker: identify MATCH fid=%s", sample.FingerId);
                FpClientSetOverlay(DADA_FP_OVERLAY_MATCHED, 100u);
                if (PackSampleToCaptureBuf(ctx, &sample)) {
                    ctx->CaptureHr = S_OK;
                    ctx->CaptureReject = 0u;
                } else {
                    ctx->CaptureHr = WINBIO_E_BAD_CAPTURE;
                }
                break;
            }
            if (sample.Matched == 0 || sample.Matched == -1 || sample.Matched == -12) {
                if (touch_gated) {
                    /* Finger is physically on FOD: give 1 quick retry (30ms) in case finger
                     * was still settling, then confirm non-match immediately. */
                    if (non_match_count == 0) {
                        non_match_count = 1;
                        if (WaitForSingleObject(ctx->CancelEvent, 30) == WAIT_OBJECT_0) break;
                        continue;
                    }
                    InterlockedExchange(&gWaitFodLift, 1);
                } else {
                    /* Fallback when touch gating is unavailable: 2.0s sliding window */
                    ULONGLONG now = GetTickCount64();
                    if (last_non_match_tick != 0ULL && (now - last_non_match_tick) <= 2000ULL) {
                        non_match_count++;
                    } else {
                        non_match_count = 1;
                    }
                    last_non_match_tick = now;
                    if (non_match_count < 2) {
                        FpClientLog("sensor", "CaptureWorker: transient non-match matched=%d (count=%d), rechecking",
                                    sample.Matched, non_match_count);
                        if (WaitForSingleObject(ctx->CancelEvent, 80) == WAIT_OBJECT_0) break;
                        continue;
                    }
                }
                FpClientLog("sensor", "CaptureWorker: identify NON-MATCH matched=%d (confirmed, touchGated=%d)",
                            sample.Matched, touch_gated);
                FpClientSetOverlay(DADA_FP_OVERLAY_REJECTED, 0u);
                sample.Matched = 0;
                sample.FingerId[0] = '\0';
                if (PackSampleToCaptureBuf(ctx, &sample)) {
                    ctx->CaptureHr = S_OK;
                    ctx->CaptureReject = 0u;
                } else {
                    ctx->CaptureHr = WINBIO_E_BAD_CAPTURE;
                }
                (void)WaitForSingleObject(ctx->CancelEvent, 400);
                break;
            }
            if (touch_gated) {
                if (WaitForSingleObject(ctx->CancelEvent, 40) == WAIT_OBJECT_0) break;
            } else {
                if (last_non_match_tick != 0ULL && (GetTickCount64() - last_non_match_tick) > 2000ULL) {
                    non_match_count = 0;
                    last_non_match_tick = 0ULL;
                }
                if (WaitForSingleObject(ctx->CancelEvent, 180) == WAIT_OBJECT_0) break;
            }
            continue;
        }
        if (ctx->CaptureHr != S_OK) {
            FpClientSetOverlay(DADA_FP_OVERLAY_HIDDEN, 0u);
        }
    }

done:
    SetEvent(ctx->CaptureOvl.hEvent);
    return 0;
}

static void StopWorkerLocked(DADA_SENSOR_CTX *ctx) {
    if (!ctx) return;
    if (ctx->CancelEvent) SetEvent(ctx->CancelEvent);
    if (ctx->WorkerThread) {
        WaitForSingleObject(ctx->WorkerThread, 5000);
        CloseHandle(ctx->WorkerThread);
        ctx->WorkerThread = NULL;
    }
    ctx->CaptureActive = FALSE;
    FpClientSetOverlay(DADA_FP_OVERLAY_HIDDEN, 0u);
}

static HRESULT WINAPI SensorAttach(PWINBIO_PIPELINE Pipeline) {
    if (!Pipeline) return E_POINTER;
    DADA_SENSOR_CTX *ctx = (DADA_SENSOR_CTX *)AdapterAlloc(sizeof(*ctx));
    if (!ctx) return E_OUTOFMEMORY;
    ctx->Mode = WINBIO_SENSOR_ADVANCED_MODE;
    ctx->CancelEvent = CreateEventW(NULL, TRUE, FALSE, NULL);
    ctx->PowerResumeEvent = CreateEventW(NULL, TRUE, TRUE, NULL);
    ctx->CaptureOvl.hEvent = CreateEventW(NULL, TRUE, FALSE, NULL);
    if (!ctx->CancelEvent || !ctx->PowerResumeEvent || !ctx->CaptureOvl.hEvent) {
        if (ctx->CancelEvent) CloseHandle(ctx->CancelEvent);
        if (ctx->PowerResumeEvent) CloseHandle(ctx->PowerResumeEvent);
        if (ctx->CaptureOvl.hEvent) CloseHandle(ctx->CaptureOvl.hEvent);
        AdapterFree(ctx);
        return E_OUTOFMEMORY;
    }
    SensorRegisterPowerNotifications(ctx);
    Pipeline->SensorContext = (PWINIBIO_SENSOR_CONTEXT)ctx;
    FpClientLog("sensor", "SensorAttach: ready=%d", FpClientEnsureReady());
    return S_OK;
}

static HRESULT WINAPI SensorDetach(PWINBIO_PIPELINE Pipeline) {
    if (!Pipeline) return E_POINTER;
    DADA_SENSOR_CTX *ctx = (DADA_SENSOR_CTX *)Pipeline->SensorContext;
    if (ctx) {
        StopWorkerLocked(ctx);
        SensorUnregisterPowerNotifications(ctx);
        if (ctx->CancelEvent) CloseHandle(ctx->CancelEvent);
        if (ctx->PowerResumeEvent) CloseHandle(ctx->PowerResumeEvent);
        if (ctx->CaptureOvl.hEvent) CloseHandle(ctx->CaptureOvl.hEvent);
        AdapterFree(ctx->CaptureBuf);
        AdapterFree(ctx);
        Pipeline->SensorContext = NULL;
    }
    return S_OK;
}

static HRESULT WINAPI SensorClearContext(PWINBIO_PIPELINE Pipeline) {
    if (!Pipeline || !Pipeline->SensorContext) return E_POINTER;
    DADA_SENSOR_CTX *ctx = (DADA_SENSOR_CTX *)Pipeline->SensorContext;
    StopWorkerLocked(ctx);
    if (ctx->CaptureBuf) memset(ctx->CaptureBuf, 0, ctx->CaptureBufSize);
    return S_OK;
}

static HRESULT WINAPI SensorQueryStatus(PWINBIO_PIPELINE Pipeline, PWINBIO_SENSOR_STATUS Status) {
    if (!Pipeline || !Status) return E_POINTER;
    WINBIO_DIAGNOSTICS diag;
    DWORD got = 0;
    memset(&diag, 0, sizeof(diag));
    if (!DeviceIoControl(Pipeline->SensorHandle, IOCTL_BIOMETRIC_GET_SENSOR_STATUS,
                         NULL, 0, &diag, sizeof(diag), &got, NULL)) {
        return HRESULT_FROM_WIN32(GetLastError());
    }
    *Status = diag.SensorStatus;
    return diag.WinBioHresult;
}

static HRESULT WINAPI SensorReset(PWINBIO_PIPELINE Pipeline) {
    if (!Pipeline || !Pipeline->SensorContext) return E_POINTER;
    DADA_SENSOR_CTX *ctx = (DADA_SENSOR_CTX *)Pipeline->SensorContext;
    StopWorkerLocked(ctx);
    FpClientSetIntr2(0);
    WINBIO_BLANK_PAYLOAD blank;
    DWORD got = 0;
    memset(&blank, 0, sizeof(blank));
    if (!DeviceIoControl(Pipeline->SensorHandle, IOCTL_BIOMETRIC_RESET,
                         NULL, 0, &blank, sizeof(blank), &got, NULL)) {
        return HRESULT_FROM_WIN32(GetLastError());
    }
    return blank.WinBioHresult;
}

static HRESULT WINAPI SensorSetMode(PWINBIO_PIPELINE Pipeline, WINBIO_SENSOR_MODE Mode) {
    if (!Pipeline || !Pipeline->SensorContext) return E_POINTER;
    DADA_SENSOR_CTX *ctx = (DADA_SENSOR_CTX *)Pipeline->SensorContext;
    if (Mode != WINBIO_SENSOR_BASIC_MODE && Mode != WINBIO_SENSOR_ADVANCED_MODE &&
        Mode != WINBIO_SENSOR_SLEEP_MODE) {
        return WINBIO_E_INVALID_SENSOR_MODE;
    }
    ctx->Mode = Mode;
    SensorUpdatePowerEvent(ctx);
    return S_OK;
}

static HRESULT WINAPI SensorSetIndicatorStatus(PWINBIO_PIPELINE Pipeline, WINBIO_INDICATOR_STATUS IndicatorStatus) {
    (void)Pipeline;
    (void)IndicatorStatus;
    return E_NOTIMPL;
}

static HRESULT WINAPI SensorGetIndicatorStatus(PWINBIO_PIPELINE Pipeline, PWINBIO_INDICATOR_STATUS IndicatorStatus) {
    (void)Pipeline;
    if (!IndicatorStatus) return E_POINTER;
    *IndicatorStatus = WINBIO_INDICATOR_OFF;
    return E_NOTIMPL;
}

static HRESULT WINAPI SensorStartCapture(PWINBIO_PIPELINE Pipeline, WINBIO_BIR_PURPOSE Purpose, LPOVERLAPPED *Overlapped) {
    if (!Pipeline || !Pipeline->SensorContext || !Overlapped) return E_POINTER;
    DADA_SENSOR_CTX *ctx = (DADA_SENSOR_CTX *)Pipeline->SensorContext;
    if (ctx->CaptureActive) return WINBIO_E_DATA_COLLECTION_IN_PROGRESS;

    SIZE_T buf_sz = 4096u;
    if (!ctx->CaptureBuf || ctx->CaptureBufSize < buf_sz) {
        AdapterFree(ctx->CaptureBuf);
        ctx->CaptureBuf = (PBYTE)AdapterAlloc(buf_sz);
        if (!ctx->CaptureBuf) return E_OUTOFMEMORY;
        ctx->CaptureBufSize = buf_sz;
    }

    ResetEvent(ctx->CancelEvent);
    ResetEvent(ctx->CaptureOvl.hEvent);
    ctx->CapturePurpose = Purpose;
    ctx->CaptureHr = WINBIO_E_CANCELED;
    ctx->CaptureReject = 0u;

    ctx->WorkerThread = CreateThread(NULL, 0, SensorCaptureWorker, ctx, 0, NULL);
    if (!ctx->WorkerThread) {
        return HRESULT_FROM_WIN32(GetLastError());
    }
    ctx->CaptureActive = TRUE;
    *Overlapped = &ctx->CaptureOvl;
    return S_OK;
}

static HRESULT WINAPI SensorFinishCapture(PWINBIO_PIPELINE Pipeline, PWINBIO_REJECT_DETAIL RejectDetail) {
    if (!Pipeline || !Pipeline->SensorContext || !RejectDetail) return E_POINTER;
    DADA_SENSOR_CTX *ctx = (DADA_SENSOR_CTX *)Pipeline->SensorContext;
    *RejectDetail = 0u;
    if (!ctx->CaptureActive) return WINBIO_E_NO_CAPTURE_DATA;

    if (ctx->WorkerThread) {
        WaitForSingleObject(ctx->WorkerThread, INFINITE);
        CloseHandle(ctx->WorkerThread);
        ctx->WorkerThread = NULL;
    }
    ctx->CaptureActive = FALSE;
    *RejectDetail = ctx->CaptureReject;
    return ctx->CaptureHr;
}

static HRESULT WINAPI SensorExportSensorData(PWINBIO_PIPELINE Pipeline, PWINBIO_BIR *SampleBuffer, PSIZE_T SampleSize) {
    if (!Pipeline || !Pipeline->SensorContext || !SampleBuffer || !SampleSize) return E_POINTER;
    DADA_SENSOR_CTX *ctx = (DADA_SENSOR_CTX *)Pipeline->SensorContext;
    if (!ctx->CaptureBuf || ctx->CaptureBufSize < sizeof(WINBIO_CAPTURE_DATA)) return WINBIO_E_NO_CAPTURE_DATA;
    PWINBIO_CAPTURE_DATA cd = (PWINBIO_CAPTURE_DATA)ctx->CaptureBuf;
    if (cd->CaptureData.Size == 0u ||
        cd->CaptureData.Size > ctx->CaptureBufSize - offsetof(WINBIO_CAPTURE_DATA, CaptureData.Data)) {
        return WINBIO_E_NO_CAPTURE_DATA;
    }

    PWINBIO_BIR out_bir = (PWINBIO_BIR)AdapterAlloc(cd->CaptureData.Size);
    if (!out_bir) return E_OUTOFMEMORY;
    memcpy(out_bir, cd->CaptureData.Data, cd->CaptureData.Size);
    *SampleBuffer = out_bir;
    *SampleSize = cd->CaptureData.Size;
    return S_OK;
}

static HRESULT WINAPI SensorCancel(PWINBIO_PIPELINE Pipeline) {
    if (!Pipeline || !Pipeline->SensorContext) return E_POINTER;
    DADA_SENSOR_CTX *ctx = (DADA_SENSOR_CTX *)Pipeline->SensorContext;
    if (ctx->CancelEvent) SetEvent(ctx->CancelEvent);
    FpClientSetOverlay(DADA_FP_OVERLAY_HIDDEN, 0u);
    return S_OK;
}

static HRESULT WINAPI SensorPushDataToEngine(
    PWINBIO_PIPELINE Pipeline,
    WINBIO_BIR_PURPOSE Purpose,
    WINBIO_BIR_DATA_FLAGS Flags,
    PWINBIO_REJECT_DETAIL RejectDetail)
{
    (void)Flags;
    if (!Pipeline || !Pipeline->EngineInterface || !RejectDetail) return E_POINTER;
    PWINBIO_BIR bir = NULL;
    SIZE_T bir_sz = 0;
    HRESULT hr = SensorExportSensorData(Pipeline, &bir, &bir_sz);
    if (FAILED(hr)) {
        FpClientLog("sensor", "PushDataToEngine: ExportSensorData failed hr=0x%08x", (unsigned)hr);
        return hr;
    }
    hr = Pipeline->EngineInterface->AcceptSampleData(Pipeline, bir, bir_sz, Purpose, RejectDetail);
    FpClientLog("sensor", "PushDataToEngine: purpose=%u birSz=%zu AcceptSampleData hr=0x%08x",
                (unsigned)Purpose, bir_sz, (unsigned)hr);
    AdapterFree(bir);
    return hr;
}

static HRESULT WINAPI SensorControlUnit(
    PWINBIO_PIPELINE Pipeline, ULONG ControlCode,
    PUCHAR SendBuffer, SIZE_T SendBufferSize,
    PUCHAR ReceiveBuffer, SIZE_T ReceiveBufferSize,
    PSIZE_T ReceiveDataSize, PULONG OperationStatus)
{
    (void)Pipeline; (void)ControlCode; (void)SendBuffer; (void)SendBufferSize;
    (void)ReceiveBuffer; (void)ReceiveBufferSize;
    if (ReceiveDataSize) *ReceiveDataSize = 0u;
    if (OperationStatus) *OperationStatus = 0u;
    return WINBIO_E_INVALID_CONTROL_CODE;
}

static WINBIO_SENSOR_INTERFACE gSensorInterface = {
    .Version = WINBIO_SENSOR_INTERFACE_VERSION_1,
    .Type = WINBIO_ADAPTER_TYPE_SENSOR,
    .Size = sizeof(WINBIO_SENSOR_INTERFACE),
    .AdapterId = { 0x7F2B4D20u, 0x8A54u, 0x4C9Eu, { 0xB1u, 0xD3u, 0x90u, 0xE1u, 0xC2u, 0xD4u, 0xF5u, 0xA1u } },
    .Attach = SensorAttach,
    .Detach = SensorDetach,
    .ClearContext = SensorClearContext,
    .QueryStatus = SensorQueryStatus,
    .Reset = SensorReset,
    .SetMode = SensorSetMode,
    .SetIndicatorStatus = SensorSetIndicatorStatus,
    .GetIndicatorStatus = SensorGetIndicatorStatus,
    .StartCapture = SensorStartCapture,
    .FinishCapture = SensorFinishCapture,
    .ExportSensorData = SensorExportSensorData,
    .Cancel = SensorCancel,
    .PushDataToEngine = SensorPushDataToEngine,
    .ControlUnit = SensorControlUnit,
    .ControlUnitPrivileged = SensorControlUnit,
};

HRESULT WINAPI WbioQuerySensorInterface(PWINBIO_SENSOR_INTERFACE *SensorInterface) {
    if (!SensorInterface) return E_POINTER;
    *SensorInterface = &gSensorInterface;
    return S_OK;
}

#elif DADA_FP_ADAPTER_ROLE == 2
/* =========================================================================
 * Engine Adapter (dada_fp_engine.dll)
 * ========================================================================= */
typedef struct _WINIBIO_ENGINE_CONTEXT {
    BOOL                   HasSample;
    DADA_FP_SAMPLE_PAYLOAD LastSample;
    BOOL                   EnrollmentOpen;
    BOOL                   EnrollmentComplete;
    char                   PendingFingerId[16];
    UCHAR                  EnrollHash[32];
    UCHAR                  LastHash[32];
    PUCHAR                 LastPayload;
    SIZE_T                 LastPayloadSize;
} DADA_ENGINE_CTX;

static const UCHAR gSha256OidMultiSz[] = "2.16.840.1.101.3.4.2.1\0";

static void ComputeFingerHash(const char *fid, UCHAR out[32]) {
    size_t len = fid ? strlen(fid) : 0u;
    FpSha256((const uint8_t *)(fid ? fid : ""), len, out);
}

static HRESULT WINAPI EngineAttach(PWINBIO_PIPELINE Pipeline) {
    if (!Pipeline) return E_POINTER;
    DADA_ENGINE_CTX *ctx = (DADA_ENGINE_CTX *)AdapterAlloc(sizeof(*ctx));
    if (!ctx) return E_OUTOFMEMORY;
    Pipeline->EngineContext = (PWINIBIO_ENGINE_CONTEXT)ctx;
    FpClientLog("engine", "EngineAttach");
    return S_OK;
}

static HRESULT WINAPI EngineDetach(PWINBIO_PIPELINE Pipeline) {
    if (!Pipeline) return E_POINTER;
    DADA_ENGINE_CTX *ctx = (DADA_ENGINE_CTX *)Pipeline->EngineContext;
    if (ctx) {
        if (ctx->EnrollmentOpen) {
            (void)FpClientEnrollCancel();
            (void)FpClientPostEnroll();
            FpClientSetOverlay(DADA_FP_OVERLAY_HIDDEN, 0u);
        }
        AdapterFree(ctx->LastPayload);
        AdapterFree(ctx);
        Pipeline->EngineContext = NULL;
    }
    return S_OK;
}

static HRESULT WINAPI EngineClearContext(PWINBIO_PIPELINE Pipeline) {
    if (!Pipeline || !Pipeline->EngineContext) return E_POINTER;
    DADA_ENGINE_CTX *ctx = (DADA_ENGINE_CTX *)Pipeline->EngineContext;
    if (ctx->EnrollmentOpen) {
        (void)FpClientEnrollCancel();
        (void)FpClientPostEnroll();
        FpClientSetOverlay(DADA_FP_OVERLAY_HIDDEN, 0u);
    }
    AdapterFree(ctx->LastPayload);
    memset(ctx, 0, sizeof(*ctx));
    return S_OK;
}

static HRESULT WINAPI EngineQueryPreferredFormat(
    PWINBIO_PIPELINE Pipeline,
    PWINBIO_REGISTERED_FORMAT StandardFormat,
    PWINBIO_UUID VendorFormat)
{
    (void)Pipeline;
    if (!StandardFormat || !VendorFormat) return E_POINTER;
    StandardFormat->Owner = WINBIO_ANSI_381_FORMAT_OWNER;
    StandardFormat->Type = WINBIO_ANSI_381_FORMAT_TYPE;
    *VendorFormat = gDadaFpFormatGuid;
    return S_OK;
}

static HRESULT WINAPI EngineQueryIndexVectorSize(PWINBIO_PIPELINE Pipeline, PSIZE_T IndexElementCount) {
    (void)Pipeline;
    if (!IndexElementCount) return E_POINTER;
    *IndexElementCount = 1u;
    return S_OK;
}

static HRESULT WINAPI EngineQueryHashAlgorithms(
    PWINBIO_PIPELINE Pipeline,
    PSIZE_T AlgorithmCount,
    PSIZE_T AlgorithmBufferSize,
    PUCHAR *AlgorithmBuffer)
{
    (void)Pipeline;
    if (!AlgorithmCount || !AlgorithmBufferSize || !AlgorithmBuffer) return E_POINTER;
    *AlgorithmCount = 1u;
    *AlgorithmBufferSize = sizeof(gSha256OidMultiSz);
    *AlgorithmBuffer = (PUCHAR)gSha256OidMultiSz;
    return S_OK;
}

static HRESULT WINAPI EngineSetHashAlgorithm(PWINBIO_PIPELINE Pipeline, SIZE_T AlgorithmBufferSize, PUCHAR AlgorithmBuffer) {
    (void)Pipeline; (void)AlgorithmBufferSize; (void)AlgorithmBuffer;
    return S_OK;
}

static HRESULT WINAPI EngineQuerySampleHint(PWINBIO_PIPELINE Pipeline, PSIZE_T SampleHint) {
    (void)Pipeline;
    if (!SampleHint) return E_POINTER;
    *SampleHint = 10u;
    return S_OK;
}

static HRESULT WINAPI EngineAcceptSampleData(
    PWINBIO_PIPELINE Pipeline,
    PWINBIO_BIR SampleBuffer,
    SIZE_T SampleSize,
    WINBIO_BIR_PURPOSE Purpose,
    PWINBIO_REJECT_DETAIL RejectDetail)
{
    (void)Purpose;
    if (!Pipeline || !Pipeline->EngineContext || !SampleBuffer || !RejectDetail) return E_POINTER;
    *RejectDetail = 0u;
    if (SampleSize < sizeof(WINBIO_BIR)) return WINBIO_E_BAD_CAPTURE;

    DWORD off = SampleBuffer->VendorDataBlock.Offset;
    DWORD sz = SampleBuffer->VendorDataBlock.Size;
    if (sz < sizeof(DADA_FP_SAMPLE_PAYLOAD)) {
        off = SampleBuffer->StandardDataBlock.Offset;
        sz = SampleBuffer->StandardDataBlock.Size;
    }
    if (sz < sizeof(DADA_FP_SAMPLE_PAYLOAD) ||
        (SIZE_T)off > SampleSize ||
        (SIZE_T)sz > SampleSize - (SIZE_T)off) {
        FpClientLog("engine", "AcceptSampleData: BAD_CAPTURE sampleSz=%zu vOff=%u vSz=%u sOff=%u sSz=%u",
                    SampleSize,
                    (unsigned)SampleBuffer->VendorDataBlock.Offset,
                    (unsigned)SampleBuffer->VendorDataBlock.Size,
                    (unsigned)SampleBuffer->StandardDataBlock.Offset,
                    (unsigned)SampleBuffer->StandardDataBlock.Size);
        return WINBIO_E_BAD_CAPTURE;
    }

    DADA_FP_SAMPLE_PAYLOAD payload;
    memcpy(&payload, (const uint8_t *)SampleBuffer + off, sizeof(payload));
    if (payload.Magic != DADA_FP_SAMPLE_MAGIC) {
        FpClientLog("engine", "AcceptSampleData: bad magic=0x%08x", payload.Magic);
        return WINBIO_E_BAD_CAPTURE;
    }

    DADA_ENGINE_CTX *ctx = (DADA_ENGINE_CTX *)Pipeline->EngineContext;
    ctx->LastSample = payload;
    ctx->HasSample = TRUE;
    FpClientLog("engine", "AcceptSampleData: OK purpose=%u matched=%d resSt=%d prog=%u fid=%s",
                payload.Purpose, payload.Matched, payload.ResSt, payload.Progress, payload.FingerId);
    return S_OK;
}

static HRESULT WINAPI EngineExportEngineData(
    PWINBIO_PIPELINE Pipeline,
    WINBIO_BIR_DATA_FLAGS Flags,
    PWINBIO_BIR *SampleBuffer,
    PSIZE_T SampleSize)
{
    (void)Pipeline; (void)Flags; (void)SampleBuffer; (void)SampleSize;
    return WINBIO_E_NO_CAPTURE_DATA;
}

static HRESULT FindMatchingRecordInStorage(
    PWINBIO_PIPELINE Pipeline,
    PWINBIO_IDENTITY QueryIdentity,
    WINBIO_BIOMETRIC_SUBTYPE QuerySubFactor,
    const char *FingerId,
    PWINBIO_IDENTITY MatchedIdentityOut,
    PWINBIO_BIOMETRIC_SUBTYPE MatchedSubFactorOut,
    DADA_ENGINE_CTX *Ctx)
{
    if (!Pipeline || !Pipeline->StorageInterface || !FingerId || FingerId[0] == '\0') {
        return WINBIO_E_UNKNOWN_ID;
    }
    HRESULT hr = Pipeline->StorageInterface->QueryBySubject(Pipeline, QueryIdentity, QuerySubFactor);
    if (FAILED(hr)) return WINBIO_E_UNKNOWN_ID;

    hr = Pipeline->StorageInterface->FirstRecord(Pipeline);
    while (SUCCEEDED(hr)) {
        WINBIO_STORAGE_RECORD rec;
        memset(&rec, 0, sizeof(rec));
        if (SUCCEEDED(Pipeline->StorageInterface->GetCurrentRecord(Pipeline, &rec)) &&
            rec.TemplateBlob && rec.TemplateBlobSize > 0u) {
            char stored_fid[16];
            memset(stored_fid, 0, sizeof(stored_fid));
            SIZE_T n = rec.TemplateBlobSize;
            if (n > 15u) n = 15u;
            memcpy(stored_fid, rec.TemplateBlob, n);
            stored_fid[15] = '\0';
            if (strcmp(stored_fid, FingerId) == 0) {
                if (MatchedIdentityOut && rec.Identity) *MatchedIdentityOut = *rec.Identity;
                if (MatchedSubFactorOut) *MatchedSubFactorOut = rec.SubFactor;
                AdapterFree(Ctx->LastPayload);
                Ctx->LastPayload = NULL;
                Ctx->LastPayloadSize = 0u;
                if (rec.PayloadBlob && rec.PayloadBlobSize > 0u) {
                    Ctx->LastPayload = (PUCHAR)AdapterAlloc(rec.PayloadBlobSize);
                    if (Ctx->LastPayload) {
                        memcpy(Ctx->LastPayload, rec.PayloadBlob, rec.PayloadBlobSize);
                        Ctx->LastPayloadSize = rec.PayloadBlobSize;
                    }
                }
                ComputeFingerHash(stored_fid, Ctx->LastHash);
                return S_OK;
            }
        }
        hr = Pipeline->StorageInterface->NextRecord(Pipeline);
    }
    return WINBIO_E_UNKNOWN_ID;
}

static HRESULT WINAPI EngineVerifyFeatureSet(
    PWINBIO_PIPELINE Pipeline, PWINBIO_IDENTITY Identity, WINBIO_BIOMETRIC_SUBTYPE SubFactor,
    PBOOLEAN Match, PUCHAR *PayloadBlob, PSIZE_T PayloadBlobSize,
    PUCHAR *HashValue, PSIZE_T HashSize, PWINBIO_REJECT_DETAIL RejectDetail)
{
    if (Match) *Match = FALSE;
    if (PayloadBlob) *PayloadBlob = NULL;
    if (PayloadBlobSize) *PayloadBlobSize = 0u;
    if (HashValue) *HashValue = NULL;
    if (HashSize) *HashSize = 0u;
    if (RejectDetail) *RejectDetail = 0u;
    if (!Pipeline || !Pipeline->EngineContext || !Identity) return E_POINTER;

    DADA_ENGINE_CTX *ctx = (DADA_ENGINE_CTX *)Pipeline->EngineContext;
    if (!ctx->HasSample || ctx->LastSample.Matched != 1 || ctx->LastSample.FingerId[0] == '\0') {
        FpClientLog("engine", "VerifyFeatureSet: NO_MATCH (has=%d matched=%d)",
                    ctx->HasSample ? 1 : 0, ctx->LastSample.Matched);
        return WINBIO_E_NO_MATCH;
    }

    HRESULT hr = FindMatchingRecordInStorage(Pipeline, Identity, SubFactor,
                                             ctx->LastSample.FingerId, NULL, NULL, ctx);
    if (FAILED(hr)) {
        FpClientLog("engine", "VerifyFeatureSet: fid=%s not owned by subject", ctx->LastSample.FingerId);
        return WINBIO_E_NO_MATCH;
    }

    if (Match) *Match = TRUE;
    if (PayloadBlob) *PayloadBlob = ctx->LastPayload;
    if (PayloadBlobSize) *PayloadBlobSize = ctx->LastPayloadSize;
    if (HashValue) *HashValue = ctx->LastHash;
    if (HashSize) *HashSize = sizeof(ctx->LastHash);
    FpClientLog("engine", "VerifyFeatureSet: MATCH fid=%s", ctx->LastSample.FingerId);
    return S_OK;
}

static HRESULT WINAPI EngineIdentifyFeatureSet(
    PWINBIO_PIPELINE Pipeline, PWINBIO_IDENTITY Identity, PWINBIO_BIOMETRIC_SUBTYPE SubFactor,
    PUCHAR *PayloadBlob, PSIZE_T PayloadBlobSize,
    PUCHAR *HashValue, PSIZE_T HashSize, PWINBIO_REJECT_DETAIL RejectDetail)
{
    if (Identity) memset(Identity, 0, sizeof(*Identity));
    if (SubFactor) *SubFactor = WINBIO_SUBTYPE_NO_INFORMATION;
    if (PayloadBlob) *PayloadBlob = NULL;
    if (PayloadBlobSize) *PayloadBlobSize = 0u;
    if (HashValue) *HashValue = NULL;
    if (HashSize) *HashSize = 0u;
    if (RejectDetail) *RejectDetail = 0u;
    if (!Pipeline || !Pipeline->EngineContext) return E_POINTER;

    DADA_ENGINE_CTX *ctx = (DADA_ENGINE_CTX *)Pipeline->EngineContext;
    if (!ctx->HasSample || ctx->LastSample.Matched != 1 || ctx->LastSample.FingerId[0] == '\0') {
        FpClientLog("engine", "IdentifyFeatureSet: UNKNOWN_ID (has=%d matched=%d)",
                    ctx->HasSample ? 1 : 0, ctx->LastSample.Matched);
        return WINBIO_E_UNKNOWN_ID;
    }

    WINBIO_IDENTITY wild;
    memset(&wild, 0, sizeof(wild));
    wild.Type = WINBIO_ID_TYPE_WILDCARD;
    wild.Value.Wildcard = WINBIO_IDENTITY_WILDCARD;

    HRESULT hr = FindMatchingRecordInStorage(Pipeline, &wild, WINBIO_SUBTYPE_ANY,
                                             ctx->LastSample.FingerId, Identity, SubFactor, ctx);
    if (FAILED(hr)) {
        FpClientLog("engine", "IdentifyFeatureSet: fid=%s missing from storage", ctx->LastSample.FingerId);
        return WINBIO_E_UNKNOWN_ID;
    }

    if (PayloadBlob) *PayloadBlob = ctx->LastPayload;
    if (PayloadBlobSize) *PayloadBlobSize = ctx->LastPayloadSize;
    if (HashValue) *HashValue = ctx->LastHash;
    if (HashSize) *HashSize = sizeof(ctx->LastHash);
    FpClientLog("engine", "IdentifyFeatureSet: MATCH fid=%s subfactor=%u",
                ctx->LastSample.FingerId, SubFactor ? (unsigned)*SubFactor : 0u);
    return S_OK;
}

static HRESULT WINAPI EngineCreateEnrollment(PWINBIO_PIPELINE Pipeline) {
    if (!Pipeline || !Pipeline->EngineContext) return E_POINTER;
    DADA_ENGINE_CTX *ctx = (DADA_ENGINE_CTX *)Pipeline->EngineContext;
    if (ctx->EnrollmentOpen) {
        (void)FpClientEnrollCancel();
        (void)FpClientPostEnroll();
        ctx->EnrollmentOpen = FALSE;
    }

    if (!FpClientPrepareEnrollSession()) {
        FpClientLog("engine", "CreateEnrollment: PrepareEnrollSession failed");
        return WINBIO_E_INVALID_DEVICE_STATE;
    }

    int begun = 0;
    for (int attempt = 0; attempt < 3; attempt++) {
        if (!FpClientAuthVerify()) {
            FpClientLog("engine", "CreateEnrollment: AuthVerify failed (try=%d)", attempt);
            return WINBIO_E_INVALID_DEVICE_STATE;
        }
        memset(ctx->PendingFingerId, 0, sizeof(ctx->PendingFingerId));
        if (FpClientEnrollBegin("0", ctx->PendingFingerId)) {
            begun = 1;
            break;
        }
        FpClientLog("engine", "CreateEnrollment: EnrollBegin failed (try=%d), resetting session", attempt);
        (void)FpClientEnrollCancel();
        (void)FpClientPostEnroll();
        Sleep(60);
    }
    if (!begun) {
        FpClientLog("engine", "CreateEnrollment: EnrollBegin failed after retries");
        return WINBIO_E_INVALID_DEVICE_STATE;
    }
    ComputeFingerHash(ctx->PendingFingerId, ctx->EnrollHash);
    ctx->EnrollmentOpen = TRUE;
    ctx->EnrollmentComplete = FALSE;
    ctx->HasSample = FALSE;
    FpClientSetOverlay(DADA_FP_OVERLAY_ENROLL, 0u);
    FpClientLog("engine", "CreateEnrollment: OK fid=%s", ctx->PendingFingerId);
    return S_OK;
}

static HRESULT WINAPI EngineUpdateEnrollment(PWINBIO_PIPELINE Pipeline, PWINBIO_REJECT_DETAIL RejectDetail) {
    if (!Pipeline || !Pipeline->EngineContext || !RejectDetail) return E_POINTER;
    DADA_ENGINE_CTX *ctx = (DADA_ENGINE_CTX *)Pipeline->EngineContext;
    *RejectDetail = 0u;
    if (!ctx->EnrollmentOpen) return WINBIO_E_INVALID_OPERATION;
    if (!ctx->HasSample) return WINBIO_E_NO_CAPTURE_DATA;

    if (ctx->LastSample.ResSt == 1 || ctx->LastSample.Progress >= 100u) {
        ctx->EnrollmentComplete = TRUE;
        FpClientLog("engine", "UpdateEnrollment: COMPLETE prog=%u", ctx->LastSample.Progress);
        return S_OK;
    }
    if (ctx->LastSample.ResSt == 2) {
        FpClientLog("engine", "UpdateEnrollment: MORE_DATA prog=%u cov=%u",
                    ctx->LastSample.Progress, ctx->LastSample.Coverage);
        return WINBIO_I_MORE_DATA;
    }
    *RejectDetail = WINBIO_FP_POOR_QUALITY;
    return WINBIO_E_BAD_CAPTURE;
}

static HRESULT WINAPI EngineGetEnrollmentStatus(PWINBIO_PIPELINE Pipeline, PWINBIO_REJECT_DETAIL RejectDetail) {
    if (!Pipeline || !Pipeline->EngineContext || !RejectDetail) return E_POINTER;
    DADA_ENGINE_CTX *ctx = (DADA_ENGINE_CTX *)Pipeline->EngineContext;
    *RejectDetail = 0u;
    return ctx->EnrollmentComplete ? S_OK : WINBIO_I_MORE_DATA;
}

static HRESULT WINAPI EngineGetEnrollmentHash(PWINBIO_PIPELINE Pipeline, PUCHAR *HashValue, PSIZE_T HashSize) {
    if (!Pipeline || !Pipeline->EngineContext || !HashValue || !HashSize) return E_POINTER;
    DADA_ENGINE_CTX *ctx = (DADA_ENGINE_CTX *)Pipeline->EngineContext;
    *HashValue = ctx->EnrollHash;
    *HashSize = sizeof(ctx->EnrollHash);
    return S_OK;
}

static HRESULT WINAPI EngineCheckForDuplicate(
    PWINBIO_PIPELINE Pipeline, PWINBIO_IDENTITY Identity, PWINBIO_BIOMETRIC_SUBTYPE SubFactor, PBOOLEAN Duplicate)
{
    (void)Pipeline;
    if (Identity) memset(Identity, 0, sizeof(*Identity));
    if (SubFactor) *SubFactor = WINBIO_SUBTYPE_NO_INFORMATION;
    if (Duplicate) *Duplicate = FALSE;
    return S_OK;
}

static HRESULT WINAPI EngineCommitEnrollment(
    PWINBIO_PIPELINE Pipeline, PWINBIO_IDENTITY Identity, WINBIO_BIOMETRIC_SUBTYPE SubFactor,
    PUCHAR PayloadBlob, SIZE_T PayloadBlobSize)
{
    if (!Pipeline || !Pipeline->EngineContext || !Pipeline->StorageInterface || !Identity) return E_POINTER;
    DADA_ENGINE_CTX *ctx = (DADA_ENGINE_CTX *)Pipeline->EngineContext;
    if (!ctx->EnrollmentOpen) return WINBIO_E_INVALID_OPERATION;

    if (!FpClientEnrollCommit(FpClientGetLastHatUserId())) {
        FpClientLog("engine", "CommitEnrollment: TZ EnrollCommit failed");
        (void)FpClientEnrollCancel();
        (void)FpClientPostEnroll();
        ctx->EnrollmentOpen = FALSE;
        ctx->EnrollmentComplete = FALSE;
        FpClientSetOverlay(DADA_FP_OVERLAY_HIDDEN, 0u);
        return WINBIO_E_INVALID_DEVICE_STATE;
    }
    (void)FpClientPostEnroll();

    ULONG idx = 0u;
    WINBIO_STORAGE_RECORD rec;
    memset(&rec, 0, sizeof(rec));
    rec.Identity = Identity;
    rec.SubFactor = SubFactor;
    rec.IndexVector = &idx;
    rec.IndexElementCount = 1u;
    rec.TemplateBlob = (PUCHAR)ctx->PendingFingerId;
    rec.TemplateBlobSize = strlen(ctx->PendingFingerId) + 1u;
    rec.PayloadBlob = PayloadBlob;
    rec.PayloadBlobSize = PayloadBlobSize;

    HRESULT hr = Pipeline->StorageInterface->AddRecord(Pipeline, &rec);
    FpClientLog("engine", "CommitEnrollment: fid=%s subfactor=%u AddRecord hr=0x%08x",
                ctx->PendingFingerId, (unsigned)SubFactor, (unsigned)hr);
    ctx->EnrollmentOpen = FALSE;
    ctx->EnrollmentComplete = FALSE;
    FpClientSetOverlay(DADA_FP_OVERLAY_HIDDEN, 0u);
    return hr;
}

static HRESULT WINAPI EngineDiscardEnrollment(PWINBIO_PIPELINE Pipeline) {
    if (!Pipeline || !Pipeline->EngineContext) return E_POINTER;
    DADA_ENGINE_CTX *ctx = (DADA_ENGINE_CTX *)Pipeline->EngineContext;
    if (ctx->EnrollmentOpen) {
        (void)FpClientEnrollCancel();
        (void)FpClientPostEnroll();
    }
    ctx->EnrollmentOpen = FALSE;
    ctx->EnrollmentComplete = FALSE;
    FpClientSetOverlay(DADA_FP_OVERLAY_HIDDEN, 0u);
    return S_OK;
}

static HRESULT WINAPI EngineControlUnit(
    PWINBIO_PIPELINE Pipeline, ULONG ControlCode,
    PUCHAR SendBuffer, SIZE_T SendBufferSize,
    PUCHAR ReceiveBuffer, SIZE_T ReceiveBufferSize,
    PSIZE_T ReceiveDataSize, PULONG OperationStatus)
{
    (void)Pipeline; (void)ControlCode; (void)SendBuffer; (void)SendBufferSize;
    (void)ReceiveBuffer; (void)ReceiveBufferSize;
    if (ReceiveDataSize) *ReceiveDataSize = 0u;
    if (OperationStatus) *OperationStatus = 0u;
    return WINBIO_E_INVALID_CONTROL_CODE;
}

static WINBIO_ENGINE_INTERFACE gEngineInterface = {
    .Version = WINBIO_ENGINE_INTERFACE_VERSION_1,
    .Type = WINBIO_ADAPTER_TYPE_ENGINE,
    .Size = sizeof(WINBIO_ENGINE_INTERFACE),
    .AdapterId = { 0x7F2B4D21u, 0x8A54u, 0x4C9Eu, { 0xB1u, 0xD3u, 0x90u, 0xE1u, 0xC2u, 0xD4u, 0xF5u, 0xA2u } },
    .Attach = EngineAttach,
    .Detach = EngineDetach,
    .ClearContext = EngineClearContext,
    .QueryPreferredFormat = EngineQueryPreferredFormat,
    .QueryIndexVectorSize = EngineQueryIndexVectorSize,
    .QueryHashAlgorithms = EngineQueryHashAlgorithms,
    .SetHashAlgorithm = EngineSetHashAlgorithm,
    .QuerySampleHint = EngineQuerySampleHint,
    .AcceptSampleData = EngineAcceptSampleData,
    .ExportEngineData = EngineExportEngineData,
    .VerifyFeatureSet = EngineVerifyFeatureSet,
    .IdentifyFeatureSet = EngineIdentifyFeatureSet,
    .CreateEnrollment = EngineCreateEnrollment,
    .UpdateEnrollment = EngineUpdateEnrollment,
    .GetEnrollmentStatus = EngineGetEnrollmentStatus,
    .GetEnrollmentHash = EngineGetEnrollmentHash,
    .CheckForDuplicate = EngineCheckForDuplicate,
    .CommitEnrollment = EngineCommitEnrollment,
    .DiscardEnrollment = EngineDiscardEnrollment,
    .ControlUnit = EngineControlUnit,
    .ControlUnitPrivileged = EngineControlUnit,
};

HRESULT WINAPI WbioQueryEngineInterface(PWINBIO_ENGINE_INTERFACE *EngineInterface) {
    if (!EngineInterface) return E_POINTER;
    *EngineInterface = &gEngineInterface;
    return S_OK;
}

#elif DADA_FP_ADAPTER_ROLE == 3
/* =========================================================================
 * Storage Adapter (dada_fp_storage.dll) — Persistent WinBio DB + TZ sync
 * ========================================================================= */
#define DADA_MAX_STORAGE_RECORDS 32u
#define DADA_DB_MAGIC            0x44424650u /* "FPBD" */
#define DADA_DB_VERSION          1u

static const WCHAR kLegacyDbPath[] = L"C:\\Dada\\fp\\storage\\winbio_db.bin";
static const WCHAR kDefaultDbRel[] = L"\\System32\\WinBioDatabase\\{7F2B4D10-8A54-4C9E-B1D3-90E1C2D4F5A0}.DAT";

typedef struct {
    BOOL                     Used;
    WINBIO_IDENTITY          Identity;
    WINBIO_BIOMETRIC_SUBTYPE SubFactor;
    ULONG                    IndexValue;
    PUCHAR                   TemplateBlob;
    SIZE_T                   TemplateBlobSize;
    PUCHAR                   PayloadBlob;
    SIZE_T                   PayloadBlobSize;
} DADA_STORED_RECORD;

typedef struct _WINIBIO_STORAGE_CONTEXT {
    BOOL               Open;
    WCHAR              DbPath[MAX_PATH];
    SIZE_T             ResultIndices[DADA_MAX_STORAGE_RECORDS];
    SIZE_T             ResultCount;
    SIZE_T             ResultPos;
    DADA_STORED_RECORD Records[DADA_MAX_STORAGE_RECORDS];
} DADA_STORAGE_CTX;

typedef struct {
    uint32_t Magic;
    uint32_t Version;
    uint32_t Count;
    uint32_t Reserved;
} DADA_DB_HDR;

typedef struct {
    WINBIO_IDENTITY          Identity;
    WINBIO_BIOMETRIC_SUBTYPE SubFactor;
    uint8_t                  Pad[3];
    uint32_t                 IndexValue;
    uint32_t                 TemplateLen;
    uint32_t                 PayloadLen;
} DADA_DB_REC_HDR;

static BOOL IdentitiesMatch(const WINBIO_IDENTITY *a, const WINBIO_IDENTITY *b) {
    if (!a || !b) return FALSE;
    if (b->Type == WINBIO_ID_TYPE_WILDCARD || a->Type == WINBIO_ID_TYPE_WILDCARD) return TRUE;
    if (a->Type != b->Type) return FALSE;
    if (a->Type == WINBIO_ID_TYPE_SID) {
        if (a->Value.AccountSid.Size != b->Value.AccountSid.Size) return FALSE;
        if (a->Value.AccountSid.Size > SECURITY_MAX_SID_SIZE) return FALSE;
        return memcmp(a->Value.AccountSid.Data, b->Value.AccountSid.Data, a->Value.AccountSid.Size) == 0;
    }
    if (a->Type == WINBIO_ID_TYPE_GUID) {
        return memcmp(&a->Value.TemplateGuid, &b->Value.TemplateGuid, sizeof(GUID)) == 0;
    }
    return memcmp(a, b, sizeof(*a)) == 0;
}

static void ClearRecordsMem(DADA_STORAGE_CTX *ctx) {
    for (SIZE_T i = 0; i < DADA_MAX_STORAGE_RECORDS; i++) {
        AdapterFree(ctx->Records[i].TemplateBlob);
        AdapterFree(ctx->Records[i].PayloadBlob);
        memset(&ctx->Records[i], 0, sizeof(ctx->Records[i]));
    }
    ctx->ResultCount = 0u;
    ctx->ResultPos = 0u;
}

static void EnsureParentDirsW(const WCHAR *file_path) {
    if (!file_path || !file_path[0]) return;
    WCHAR tmp[MAX_PATH];
    size_t len = 0u;
    while (file_path[len] && len + 1u < MAX_PATH) {
        tmp[len] = file_path[len];
        len++;
    }
    tmp[len] = L'\0';
    for (size_t i = 3u; i < len; i++) {
        if (tmp[i] == L'\\' || tmp[i] == L'/') {
            WCHAR saved = tmp[i];
            tmp[i] = L'\0';
            CreateDirectoryW(tmp, NULL);
            tmp[i] = saved;
        }
    }
}

static void ResolveDbPath(DADA_STORAGE_CTX *ctx, LPCWSTR file_path) {
    if (!ctx) return;
    if (file_path && file_path[0]) {
        size_t i = 0u;
        while (file_path[i] && i + 1u < MAX_PATH) {
            ctx->DbPath[i] = file_path[i];
            i++;
        }
        ctx->DbPath[i] = L'\0';
        return;
    }
    if (ctx->DbPath[0]) return;
    WCHAR win_dir[MAX_PATH];
    DWORD n = GetEnvironmentVariableW(L"SystemRoot", win_dir, MAX_PATH);
    if (n == 0u || n >= MAX_PATH - 96u) {
        const WCHAR *fb = L"C:\\Windows\\System32\\WinBioDatabase\\{7F2B4D10-8A54-4C9E-B1D3-90E1C2D4F5A0}.DAT";
        size_t i = 0u;
        while (fb[i] && i + 1u < MAX_PATH) { ctx->DbPath[i] = fb[i]; i++; }
        ctx->DbPath[i] = L'\0';
        return;
    }
    while (n > 0u && win_dir[n - 1u] == L'\\') n--;
    size_t pos = 0u;
    for (UINT i = 0u; i < n && pos + 1u < MAX_PATH; i++) ctx->DbPath[pos++] = win_dir[i];
    for (size_t i = 0u; kDefaultDbRel[i] && pos + 1u < MAX_PATH; i++) ctx->DbPath[pos++] = kDefaultDbRel[i];
    ctx->DbPath[pos] = L'\0';
}

static void SaveDbToDisk(const DADA_STORAGE_CTX *ctx) {
    const WCHAR *path = (ctx && ctx->DbPath[0]) ? ctx->DbPath : kLegacyDbPath;
    EnsureParentDirsW(path);

    HANDLE hf = CreateFileW(path, GENERIC_WRITE, 0, NULL, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
    if (hf == INVALID_HANDLE_VALUE) {
        FpClientLog("storage", "SaveDbToDisk: open failed err=%lu", (unsigned long)GetLastError());
        return;
    }

    DADA_DB_HDR hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.Magic = DADA_DB_MAGIC;
    hdr.Version = DADA_DB_VERSION;
    for (SIZE_T i = 0; i < DADA_MAX_STORAGE_RECORDS; i++) {
        if (ctx->Records[i].Used) hdr.Count++;
    }
    DWORD wr = 0;
    WriteFile(hf, &hdr, sizeof(hdr), &wr, NULL);

    for (SIZE_T i = 0; i < DADA_MAX_STORAGE_RECORDS; i++) {
        if (!ctx->Records[i].Used) continue;
        DADA_DB_REC_HDR rh;
        memset(&rh, 0, sizeof(rh));
        rh.Identity = ctx->Records[i].Identity;
        rh.SubFactor = ctx->Records[i].SubFactor;
        rh.IndexValue = (uint32_t)ctx->Records[i].IndexValue;
        rh.TemplateLen = (uint32_t)ctx->Records[i].TemplateBlobSize;
        rh.PayloadLen = (uint32_t)ctx->Records[i].PayloadBlobSize;
        WriteFile(hf, &rh, sizeof(rh), &wr, NULL);
        if (rh.TemplateLen > 0u && ctx->Records[i].TemplateBlob) {
            WriteFile(hf, ctx->Records[i].TemplateBlob, rh.TemplateLen, &wr, NULL);
        }
        if (rh.PayloadLen > 0u && ctx->Records[i].PayloadBlob) {
            WriteFile(hf, ctx->Records[i].PayloadBlob, rh.PayloadLen, &wr, NULL);
        }
    }
    FlushFileBuffers(hf);
    CloseHandle(hf);
    FpClientLog("storage", "SaveDbToDisk: saved %u records", hdr.Count);
}

static void LoadDbFromDisk(DADA_STORAGE_CTX *ctx) {
    ClearRecordsMem(ctx);
    ResolveDbPath(ctx, NULL);
    BOOL migrated_from_legacy = FALSE;
    HANDLE hf = CreateFileW(ctx->DbPath, GENERIC_READ, FILE_SHARE_READ, NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    if (hf == INVALID_HANDLE_VALUE) {
        hf = CreateFileW(kLegacyDbPath, GENERIC_READ, FILE_SHARE_READ, NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
        if (hf == INVALID_HANDLE_VALUE) return;
        migrated_from_legacy = TRUE;
    }

    DADA_DB_HDR hdr;
    DWORD rd = 0;
    if (!ReadFile(hf, &hdr, sizeof(hdr), &rd, NULL) || rd != sizeof(hdr) ||
        hdr.Magic != DADA_DB_MAGIC || hdr.Version != DADA_DB_VERSION) {
        CloseHandle(hf);
        return;
    }

    uint32_t max_r = (hdr.Count <= DADA_MAX_STORAGE_RECORDS) ? hdr.Count : DADA_MAX_STORAGE_RECORDS;
    uint32_t loaded = 0u;
    for (uint32_t i = 0; i < max_r; i++) {
        DADA_DB_REC_HDR rh;
        if (!ReadFile(hf, &rh, sizeof(rh), &rd, NULL) || rd != sizeof(rh)) break;
        if (rh.TemplateLen > 4096u || rh.PayloadLen > 65536u) break;

        PUCHAR tpl = NULL, pay = NULL;
        if (rh.TemplateLen > 0u) {
            tpl = (PUCHAR)AdapterAlloc(rh.TemplateLen);
            if (!tpl || !ReadFile(hf, tpl, rh.TemplateLen, &rd, NULL) || rd != rh.TemplateLen) {
                AdapterFree(tpl);
                break;
            }
        }
        if (rh.PayloadLen > 0u) {
            pay = (PUCHAR)AdapterAlloc(rh.PayloadLen);
            if (!pay || !ReadFile(hf, pay, rh.PayloadLen, &rd, NULL) || rd != rh.PayloadLen) {
                AdapterFree(tpl);
                AdapterFree(pay);
                break;
            }
        }

        ctx->Records[loaded].Used = TRUE;
        ctx->Records[loaded].Identity = rh.Identity;
        ctx->Records[loaded].SubFactor = rh.SubFactor;
        ctx->Records[loaded].IndexValue = rh.IndexValue;
        ctx->Records[loaded].TemplateBlob = tpl;
        ctx->Records[loaded].TemplateBlobSize = rh.TemplateLen;
        ctx->Records[loaded].PayloadBlob = pay;
        ctx->Records[loaded].PayloadBlobSize = rh.PayloadLen;
        loaded++;
    }
    CloseHandle(hf);
    FpClientLog("storage", "LoadDbFromDisk: loaded %u records%s", loaded,
                migrated_from_legacy ? " (migrated from legacy)" : "");
    if (migrated_from_legacy) {
        SaveDbToDisk(ctx);
    }
}

static HRESULT WINAPI StorageAttach(PWINBIO_PIPELINE Pipeline) {
    if (!Pipeline) return E_POINTER;
    DADA_STORAGE_CTX *ctx = (DADA_STORAGE_CTX *)AdapterAlloc(sizeof(*ctx));
    if (!ctx) return E_OUTOFMEMORY;
    Pipeline->StorageContext = (PWINIBIO_STORAGE_CONTEXT)ctx;
    return S_OK;
}

static HRESULT WINAPI StorageDetach(PWINBIO_PIPELINE Pipeline) {
    if (!Pipeline) return E_POINTER;
    DADA_STORAGE_CTX *ctx = (DADA_STORAGE_CTX *)Pipeline->StorageContext;
    if (ctx) {
        ClearRecordsMem(ctx);
        AdapterFree(ctx);
        Pipeline->StorageContext = NULL;
    }
    return S_OK;
}

static HRESULT WINAPI StorageClearContext(PWINBIO_PIPELINE Pipeline) {
    if (!Pipeline || !Pipeline->StorageContext) return E_POINTER;
    DADA_STORAGE_CTX *ctx = (DADA_STORAGE_CTX *)Pipeline->StorageContext;
    ctx->ResultCount = 0u;
    ctx->ResultPos = 0u;
    return S_OK;
}

static HRESULT WINAPI StorageCreateDatabase(
    PWINBIO_PIPELINE Pipeline, PWINBIO_UUID DatabaseId, WINBIO_BIOMETRIC_TYPE Factor,
    PWINBIO_UUID Format, LPCWSTR FilePath, LPCWSTR ConnectString,
    SIZE_T IndexElementCount, SIZE_T InitialSize)
{
    (void)DatabaseId; (void)Factor; (void)Format;
    (void)ConnectString; (void)IndexElementCount; (void)InitialSize;
    if (!Pipeline || !Pipeline->StorageContext) return E_POINTER;
    DADA_STORAGE_CTX *ctx = (DADA_STORAGE_CTX *)Pipeline->StorageContext;
    ResolveDbPath(ctx, FilePath);
    LoadDbFromDisk(ctx);
    ctx->Open = TRUE;
    return S_OK;
}

static HRESULT WINAPI StorageEraseDatabase(
    PWINBIO_PIPELINE Pipeline, PWINBIO_UUID DatabaseId, LPCWSTR FilePath, LPCWSTR ConnectString)
{
    (void)DatabaseId; (void)ConnectString;
    if (!Pipeline || !Pipeline->StorageContext) return E_POINTER;
    DADA_STORAGE_CTX *ctx = (DADA_STORAGE_CTX *)Pipeline->StorageContext;
    ResolveDbPath(ctx, FilePath);
    if (FpClientEnsureReady()) {
        for (SIZE_T i = 0; i < DADA_MAX_STORAGE_RECORDS; i++) {
            if (ctx->Records[i].Used && ctx->Records[i].TemplateBlob && ctx->Records[i].TemplateBlobSize > 0u) {
                char fid[16];
                memset(fid, 0, sizeof(fid));
                SIZE_T n = ctx->Records[i].TemplateBlobSize;
                if (n > 15u) n = 15u;
                memcpy(fid, ctx->Records[i].TemplateBlob, n);
                (void)FpClientDeleteFinger("0", fid);
            }
        }
    }
    ClearRecordsMem(ctx);
    SaveDbToDisk(ctx);
    return S_OK;
}

static HRESULT WINAPI StorageOpenDatabase(
    PWINBIO_PIPELINE Pipeline, PWINBIO_UUID DatabaseId, LPCWSTR FilePath, LPCWSTR ConnectString)
{
    (void)DatabaseId; (void)ConnectString;
    if (!Pipeline || !Pipeline->StorageContext) return E_POINTER;
    DADA_STORAGE_CTX *ctx = (DADA_STORAGE_CTX *)Pipeline->StorageContext;
    ResolveDbPath(ctx, FilePath);
    LoadDbFromDisk(ctx);
    ctx->Open = TRUE;
    return S_OK;
}

static HRESULT WINAPI StorageCloseDatabase(PWINBIO_PIPELINE Pipeline) {
    if (!Pipeline || !Pipeline->StorageContext) return E_POINTER;
    ((DADA_STORAGE_CTX *)Pipeline->StorageContext)->Open = FALSE;
    return S_OK;
}

static HRESULT WINAPI StorageGetDataFormat(
    PWINBIO_PIPELINE Pipeline, PWINBIO_UUID Format, PWINBIO_VERSION Version)
{
    (void)Pipeline;
    if (!Format || !Version) return E_POINTER;
    *Format = gDadaFpFormatGuid;
    Version->MajorVersion = 1u;
    Version->MinorVersion = 0u;
    return S_OK;
}

static HRESULT WINAPI StorageGetDatabaseSize(
    PWINBIO_PIPELINE Pipeline, PSIZE_T AvailableRecordCount, PSIZE_T TotalRecordCount)
{
    if (!Pipeline || !Pipeline->StorageContext || !AvailableRecordCount || !TotalRecordCount) return E_POINTER;
    DADA_STORAGE_CTX *ctx = (DADA_STORAGE_CTX *)Pipeline->StorageContext;
    SIZE_T used = 0u;
    for (SIZE_T i = 0; i < DADA_MAX_STORAGE_RECORDS; i++) {
        if (ctx->Records[i].Used) used++;
    }
    *AvailableRecordCount = DADA_MAX_STORAGE_RECORDS - used;
    *TotalRecordCount = DADA_MAX_STORAGE_RECORDS;
    return S_OK;
}

static HRESULT WINAPI StorageAddRecord(PWINBIO_PIPELINE Pipeline, PWINBIO_STORAGE_RECORD RecordContents) {
    if (!Pipeline || !Pipeline->StorageContext || !RecordContents || !RecordContents->Identity) return E_POINTER;
    DADA_STORAGE_CTX *ctx = (DADA_STORAGE_CTX *)Pipeline->StorageContext;
    for (SIZE_T i = 0; i < DADA_MAX_STORAGE_RECORDS; i++) {
        if (!ctx->Records[i].Used) {
            ctx->Records[i].Used = TRUE;
            ctx->Records[i].Identity = *RecordContents->Identity;
            ctx->Records[i].SubFactor = RecordContents->SubFactor;
            ctx->Records[i].IndexValue = (RecordContents->IndexVector && RecordContents->IndexElementCount > 0u)
                                         ? RecordContents->IndexVector[0] : 0u;
            if (RecordContents->TemplateBlob && RecordContents->TemplateBlobSize > 0u) {
                ctx->Records[i].TemplateBlob = (PUCHAR)AdapterAlloc(RecordContents->TemplateBlobSize);
                if (!ctx->Records[i].TemplateBlob) {
                    ctx->Records[i].Used = FALSE;
                    return E_OUTOFMEMORY;
                }
                memcpy(ctx->Records[i].TemplateBlob, RecordContents->TemplateBlob, RecordContents->TemplateBlobSize);
                ctx->Records[i].TemplateBlobSize = RecordContents->TemplateBlobSize;
            }
            if (RecordContents->PayloadBlob && RecordContents->PayloadBlobSize > 0u) {
                ctx->Records[i].PayloadBlob = (PUCHAR)AdapterAlloc(RecordContents->PayloadBlobSize);
                if (!ctx->Records[i].PayloadBlob) {
                    AdapterFree(ctx->Records[i].TemplateBlob);
                    memset(&ctx->Records[i], 0, sizeof(ctx->Records[i]));
                    return E_OUTOFMEMORY;
                }
                memcpy(ctx->Records[i].PayloadBlob, RecordContents->PayloadBlob, RecordContents->PayloadBlobSize);
                ctx->Records[i].PayloadBlobSize = RecordContents->PayloadBlobSize;
            }
            SaveDbToDisk(ctx);
            return S_OK;
        }
    }
    return WINBIO_E_DATABASE_FULL;
}

static HRESULT WINAPI StorageDeleteRecord(
    PWINBIO_PIPELINE Pipeline, PWINBIO_IDENTITY Identity, WINBIO_BIOMETRIC_SUBTYPE SubFactor)
{
    if (!Pipeline || !Pipeline->StorageContext || !Identity) return E_POINTER;
    DADA_STORAGE_CTX *ctx = (DADA_STORAGE_CTX *)Pipeline->StorageContext;
    SIZE_T deleted = 0u;
    for (SIZE_T i = 0; i < DADA_MAX_STORAGE_RECORDS; i++) {
        if (!ctx->Records[i].Used) continue;
        BOOL id_match = IdentitiesMatch(&ctx->Records[i].Identity, Identity);
        BOOL sf_match = (SubFactor == WINBIO_SUBTYPE_ANY) || (ctx->Records[i].SubFactor == SubFactor);
        if (id_match && sf_match) {
            if (ctx->Records[i].TemplateBlob && ctx->Records[i].TemplateBlobSize > 0u && FpClientEnsureReady()) {
                char fid[16];
                memset(fid, 0, sizeof(fid));
                SIZE_T n = ctx->Records[i].TemplateBlobSize;
                if (n > 15u) n = 15u;
                memcpy(fid, ctx->Records[i].TemplateBlob, n);
                (void)FpClientDeleteFinger("0", fid);
            }
            AdapterFree(ctx->Records[i].TemplateBlob);
            AdapterFree(ctx->Records[i].PayloadBlob);
            memset(&ctx->Records[i], 0, sizeof(ctx->Records[i]));
            deleted++;
        }
    }
    if (deleted > 0u) {
        ctx->ResultCount = 0u;
        ctx->ResultPos = 0u;
        SaveDbToDisk(ctx);
        return S_OK;
    }
    return WINBIO_E_DATABASE_NO_SUCH_RECORD;
}

static HRESULT WINAPI StorageQueryBySubject(
    PWINBIO_PIPELINE Pipeline, PWINBIO_IDENTITY Identity, WINBIO_BIOMETRIC_SUBTYPE SubFactor)
{
    if (!Pipeline || !Pipeline->StorageContext || !Identity) return E_POINTER;
    DADA_STORAGE_CTX *ctx = (DADA_STORAGE_CTX *)Pipeline->StorageContext;
    ctx->ResultCount = 0u;
    ctx->ResultPos = 0u;
    for (SIZE_T i = 0; i < DADA_MAX_STORAGE_RECORDS; i++) {
        if (!ctx->Records[i].Used) continue;
        BOOL id_match = IdentitiesMatch(&ctx->Records[i].Identity, Identity);
        BOOL sf_match = (SubFactor == WINBIO_SUBTYPE_ANY) || (ctx->Records[i].SubFactor == SubFactor);
        if (id_match && sf_match) {
            ctx->ResultIndices[ctx->ResultCount++] = i;
        }
    }
    FpClientLog("storage", "QueryBySubject: type=%u sub=%u -> count=%zu",
                (unsigned)Identity->Type, (unsigned)SubFactor, ctx->ResultCount);
    return (ctx->ResultCount > 0u) ? S_OK : WINBIO_E_DATABASE_NO_RESULTS;
}

static HRESULT WINAPI StorageQueryByContent(
    PWINBIO_PIPELINE Pipeline, WINBIO_BIOMETRIC_SUBTYPE SubFactor, ULONG IndexVector[], SIZE_T IndexElementCount)
{
    (void)IndexVector; (void)IndexElementCount;
    if (!Pipeline || !Pipeline->StorageContext) return E_POINTER;
    DADA_STORAGE_CTX *ctx = (DADA_STORAGE_CTX *)Pipeline->StorageContext;
    ctx->ResultCount = 0u;
    ctx->ResultPos = 0u;
    for (SIZE_T i = 0; i < DADA_MAX_STORAGE_RECORDS; i++) {
        if (!ctx->Records[i].Used) continue;
        if (SubFactor == WINBIO_SUBTYPE_ANY || ctx->Records[i].SubFactor == SubFactor) {
            ctx->ResultIndices[ctx->ResultCount++] = i;
        }
    }
    return (ctx->ResultCount > 0u) ? S_OK : WINBIO_E_DATABASE_NO_RESULTS;
}

static HRESULT WINAPI StorageGetRecordCount(PWINBIO_PIPELINE Pipeline, PSIZE_T RecordCount) {
    if (!Pipeline || !Pipeline->StorageContext || !RecordCount) return E_POINTER;
    DADA_STORAGE_CTX *ctx = (DADA_STORAGE_CTX *)Pipeline->StorageContext;
    *RecordCount = ctx->ResultCount;
    return S_OK;
}

static HRESULT WINAPI StorageFirstRecord(PWINBIO_PIPELINE Pipeline) {
    if (!Pipeline || !Pipeline->StorageContext) return E_POINTER;
    DADA_STORAGE_CTX *ctx = (DADA_STORAGE_CTX *)Pipeline->StorageContext;
    if (ctx->ResultCount == 0u) return WINBIO_E_DATABASE_NO_MORE_RECORDS;
    ctx->ResultPos = 0u;
    return S_OK;
}

static HRESULT WINAPI StorageNextRecord(PWINBIO_PIPELINE Pipeline) {
    if (!Pipeline || !Pipeline->StorageContext) return E_POINTER;
    DADA_STORAGE_CTX *ctx = (DADA_STORAGE_CTX *)Pipeline->StorageContext;
    if (ctx->ResultPos + 1u >= ctx->ResultCount) return WINBIO_E_DATABASE_NO_MORE_RECORDS;
    ctx->ResultPos++;
    return S_OK;
}

static HRESULT WINAPI StorageGetCurrentRecord(PWINBIO_PIPELINE Pipeline, PWINBIO_STORAGE_RECORD RecordContents) {
    if (!Pipeline || !Pipeline->StorageContext || !RecordContents) return E_POINTER;
    DADA_STORAGE_CTX *ctx = (DADA_STORAGE_CTX *)Pipeline->StorageContext;
    if (ctx->ResultPos >= ctx->ResultCount) return WINBIO_E_DATABASE_NO_SUCH_RECORD;
    SIZE_T idx = ctx->ResultIndices[ctx->ResultPos];
    if (idx >= DADA_MAX_STORAGE_RECORDS || !ctx->Records[idx].Used) {
        return WINBIO_E_DATABASE_NO_SUCH_RECORD;
    }
    DADA_STORED_RECORD *r = &ctx->Records[idx];
    RecordContents->Identity = &r->Identity;
    RecordContents->SubFactor = r->SubFactor;
    RecordContents->IndexVector = &r->IndexValue;
    RecordContents->IndexElementCount = 1u;
    RecordContents->TemplateBlob = r->TemplateBlob;
    RecordContents->TemplateBlobSize = r->TemplateBlobSize;
    RecordContents->PayloadBlob = r->PayloadBlob;
    RecordContents->PayloadBlobSize = r->PayloadBlobSize;
    return S_OK;
}

static HRESULT WINAPI StorageControlUnit(
    PWINBIO_PIPELINE Pipeline, ULONG ControlCode,
    PUCHAR SendBuffer, SIZE_T SendBufferSize,
    PUCHAR ReceiveBuffer, SIZE_T ReceiveBufferSize,
    PSIZE_T ReceiveDataSize, PULONG OperationStatus)
{
    (void)Pipeline; (void)ControlCode; (void)SendBuffer; (void)SendBufferSize;
    (void)ReceiveBuffer; (void)ReceiveBufferSize;
    if (ReceiveDataSize) *ReceiveDataSize = 0u;
    if (OperationStatus) *OperationStatus = 0u;
    return WINBIO_E_INVALID_CONTROL_CODE;
}

static WINBIO_STORAGE_INTERFACE gStorageInterface = {
    .Version = WINBIO_STORAGE_INTERFACE_VERSION_1,
    .Type = WINBIO_ADAPTER_TYPE_STORAGE,
    .Size = sizeof(WINBIO_STORAGE_INTERFACE),
    .AdapterId = { 0x7F2B4D22u, 0x8A54u, 0x4C9Eu, { 0xB1u, 0xD3u, 0x90u, 0xE1u, 0xC2u, 0xD4u, 0xF5u, 0xA3u } },
    .Attach = StorageAttach,
    .Detach = StorageDetach,
    .ClearContext = StorageClearContext,
    .CreateDatabase = StorageCreateDatabase,
    .EraseDatabase = StorageEraseDatabase,
    .OpenDatabase = StorageOpenDatabase,
    .CloseDatabase = StorageCloseDatabase,
    .GetDataFormat = StorageGetDataFormat,
    .GetDatabaseSize = StorageGetDatabaseSize,
    .AddRecord = StorageAddRecord,
    .DeleteRecord = StorageDeleteRecord,
    .QueryBySubject = StorageQueryBySubject,
    .QueryByContent = StorageQueryByContent,
    .GetRecordCount = StorageGetRecordCount,
    .FirstRecord = StorageFirstRecord,
    .NextRecord = StorageNextRecord,
    .GetCurrentRecord = StorageGetCurrentRecord,
    .ControlUnit = StorageControlUnit,
    .ControlUnitPrivileged = StorageControlUnit,
};

HRESULT WINAPI WbioQueryStorageInterface(PWINBIO_STORAGE_INTERFACE *StorageInterface) {
    if (!StorageInterface) return E_POINTER;
    *StorageInterface = &gStorageInterface;
    return S_OK;
}
#endif
